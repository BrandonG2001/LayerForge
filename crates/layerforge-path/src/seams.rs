//! Seam placement: where each closed wall loop starts and ends.
//!
//! A loop's seam is the spot where the nozzle starts and finishes the loop,
//! which leaves a small mark. Each mode picks a target for the outer walls
//! (the back of the part, the seam on the layer below, the nozzle, or a
//! random spot) and moves the seam to a nearby corner when one is close,
//! because a seam in a corner hides best. Inner walls start next to the
//! wall outside them, optionally shifted along so the seams of the walls
//! do not stack. Placing a seam rotates the loop's points so the loop
//! starts there; the path itself does not change.

use std::str::FromStr;

use layerforge_core::{Coord, Point2, Polygon, UNITS_PER_MM};
use rayon::prelude::*;

use crate::{PathError, Walls};

/// Millimetres of distance a seam moves for each radian of corner it can
/// hide in: a 90 degree concave corner is worth about 3 mm.
const CORNER_WEIGHT_MM: f64 = 2.0;
/// The same for [`SeamPosition::Nearest`], which values corners more than
/// distance: a 90 degree concave corner is worth about 16 mm.
const NEAREST_CORNER_WEIGHT_MM: f64 = 10.0;
/// How well a convex corner hides a seam compared with a concave one.
const CONVEX_HIDING: f64 = 0.5;
/// Seams farther than this from a loop's bounding box, in mm, are not
/// followed by it.
const FOLLOW_RADIUS_MM: f64 = 2.0;
/// How far each inner wall's seam moves along its loop per wall of depth
/// when staggered, in line widths.
const STAGGER_WIDTHS: f64 = 2.0;

/// Where the seams of the outer walls go.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub enum SeamPosition {
    /// The corner nearest to where the nozzle is, favouring corners
    /// strongly over distance.
    Nearest,
    /// Close to the seam on the layer below, so seams form one line up the
    /// part. The first layer's seam goes at the back.
    #[default]
    Aligned,
    /// At the back of the part (largest Y).
    Rear,
    /// A pseudo-random spot on every loop, the same on every run.
    Random,
}

impl FromStr for SeamPosition {
    type Err = PathError;

    /// Parse a seam position by the name a project file uses for it.
    ///
    /// # Errors
    ///
    /// Returns [`PathError::UnknownSeamPosition`] for any name but
    /// `nearest`, `aligned`, `back` (or `rear`) and `random`.
    ///
    /// # Examples
    ///
    /// ```
    /// use layerforge_path::SeamPosition;
    ///
    /// assert_eq!("back".parse::<SeamPosition>()?, SeamPosition::Rear);
    /// assert!("front".parse::<SeamPosition>().is_err());
    /// # Ok::<(), layerforge_path::PathError>(())
    /// ```
    fn from_str(name: &str) -> Result<Self, Self::Err> {
        match name.trim() {
            "nearest" => Ok(Self::Nearest),
            "aligned" => Ok(Self::Aligned),
            "back" | "rear" => Ok(Self::Rear),
            "random" => Ok(Self::Random),
            other => Err(PathError::UnknownSeamPosition {
                name: other.to_owned(),
            }),
        }
    }
}

/// How seams are placed.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct SeamSettings {
    /// Where the outer walls' seams go.
    pub position: SeamPosition,
    /// Shift each inner wall's seam along its loop, two line widths per
    /// wall of depth, so the seams of neighbouring walls do not stack.
    pub staggered_inner: bool,
}

/// Place the seams of every layer's walls, bottom layer first.
///
/// Each wall loop is rotated so that its first point is its seam, the spot
/// where printing it starts and ends; a point is added where the seam falls
/// part way along an edge. Seams are the same on every run.
///
/// # Arguments
///
/// * `layers` - The walls of each layer, bottom up, as generated.
/// * `settings` - Where the seams go.
///
/// # Examples
///
/// ```
/// use layerforge_core::{Coord, Point2, Polygon, union};
/// use layerforge_path::{
///     Flow, SeamPosition, SeamSettings, ThinSettings, WallGenerator, WallSettings, generate_walls,
///     place_layer_seams,
/// };
///
/// let mm = |value| Coord::from_mm(value).expect("in range");
/// let corner = |x, y| Point2::from_mm(x, y).expect("in range");
/// let square = union(&[Polygon::new(vec![
///     corner(0.0, 0.0), corner(10.0, 0.0), corner(10.0, 10.0), corner(0.0, 10.0),
/// ])]);
/// let flow = Flow::new(mm(0.4), mm(0.2))?;
/// let walls = WallSettings {
///     generator: WallGenerator::Classic,
///     loops: 1,
///     outer: flow,
///     inner: flow,
///     thin: ThinSettings::default(),
/// };
/// let mut layers = vec![generate_walls(&square, &walls)];
///
/// let seams = SeamSettings { position: SeamPosition::Rear, staggered_inner: false };
/// place_layer_seams(&mut layers, &seams);
///
/// // The seam sits on the back edge, half a line width inside the square.
/// let seam = layers[0].loops[0].seam().expect("the loop has points");
/// assert_eq!(seam.y, mm(9.8));
/// # Ok::<(), layerforge_path::PathError>(())
/// ```
pub fn place_layer_seams(layers: &mut [Walls], settings: &SeamSettings) {
    let settings = *settings;
    match settings.position {
        // Rear and random seams do not depend on the layer below, so each
        // layer is done start to finish in parallel.
        SeamPosition::Rear | SeamPosition::Random => {
            layers
                .par_iter_mut()
                .enumerate()
                .for_each(|(index, walls)| {
                    let hiding = layer_hiding_scores(walls);
                    let seams =
                        choose_seams(walls, &hiding, settings, index, &mut SeamMemory::default());
                    apply_seams(walls, &seams, settings.staggered_inner);
                });
        }
        // Each layer's seams depend on the layer below. Only choosing them
        // has to go layer by layer: scoring corners before, and rotating
        // the loops after, run in parallel.
        SeamPosition::Nearest | SeamPosition::Aligned => {
            let hiding: Vec<Vec<Vec<f32>>> = layers.par_iter().map(layer_hiding_scores).collect();
            let mut memory = SeamMemory::default();
            let seams: Vec<Vec<SeamPoint>> = layers
                .iter()
                .zip(&hiding)
                .enumerate()
                .map(|(index, (walls, hiding))| {
                    choose_seams(walls, hiding, settings, index, &mut memory)
                })
                .collect();
            layers
                .par_iter_mut()
                .zip(&seams)
                .for_each(|(walls, seams)| apply_seams(walls, seams, settings.staggered_inner));
        }
    }
}

/// What one layer's seams pass on to the next.
#[derive(Debug, Default)]
struct SeamMemory {
    /// Seams of the outer walls on the layer below.
    below: Vec<Point2>,
    /// The last seam placed, where the nozzle was.
    nozzle: Option<Point2>,
}

/// Where a loop starts: at `vertex`, or at `split` on the edge from
/// `vertex` to the next point.
#[derive(Debug, Clone, Copy, PartialEq)]
struct SeamPoint {
    vertex: usize,
    split: Option<Point2>,
}

impl SeamPoint {
    /// A seam on a vertex.
    fn at(vertex: usize) -> Self {
        Self {
            vertex,
            split: None,
        }
    }
}

/// What a seam aims for.
#[derive(Debug, Clone, Copy)]
enum Target {
    /// The back of the part.
    Rear,
    /// A point, such as the seam below.
    Point(Point2),
}

/// The hiding scores of every loop of one layer.
fn layer_hiding_scores(walls: &Walls) -> Vec<Vec<f32>> {
    walls
        .loops
        .iter()
        .map(|wall| hiding_scores(wall.path.points(), wall.flow.width().to_mm()))
        .collect()
}

/// Choose the seams of one layer's loops, which come outermost first.
/// Inner seams are not yet staggered: [`apply_seams`] does that.
fn choose_seams(
    walls: &Walls,
    hiding: &[Vec<f32>],
    settings: SeamSettings,
    layer_index: usize,
    memory: &mut SeamMemory,
) -> Vec<SeamPoint> {
    let corner_weight = match settings.position {
        SeamPosition::Nearest => NEAREST_CORNER_WEIGHT_MM,
        SeamPosition::Aligned | SeamPosition::Rear | SeamPosition::Random => CORNER_WEIGHT_MM,
    };
    // Seams of the walls one step further out than the current depth, of
    // the current depth so far, and of the outer walls.
    let mut outside: Vec<Point2> = Vec::new();
    let mut current: Vec<Point2> = Vec::new();
    let mut outer_seams: Vec<Point2> = Vec::new();
    let mut depth = 0;
    let mut seams = Vec::with_capacity(walls.loops.len());
    for (loop_index, (wall, hiding)) in walls.loops.iter().zip(hiding).enumerate() {
        if wall.depth != depth {
            outside = std::mem::take(&mut current);
            depth = wall.depth;
        }
        let points = wall.path.points();
        if points.len() < 3 {
            seams.push(SeamPoint::at(0));
            continue;
        }
        let seam = if depth == 0 && settings.position == SeamPosition::Random {
            let distance = random_fraction(layer_index, loop_index) * loop_length(points);
            walk(points, 0, distance)
        } else {
            // Inner walls follow the wall outside them; outer walls aim
            // where their mode says. With nothing to aim at, seams go to
            // the back.
            let target = if depth > 0 {
                follow(points, &outside)
            } else {
                match settings.position {
                    SeamPosition::Aligned => follow(points, &memory.below),
                    SeamPosition::Nearest => memory.nozzle,
                    SeamPosition::Rear | SeamPosition::Random => None,
                }
            };
            let target = target.map_or(Target::Rear, Target::Point);
            SeamPoint::at(best_vertex(points, hiding, target, corner_weight))
        };
        let start = seam.split.unwrap_or(points[seam.vertex]);
        current.push(start);
        if depth == 0 {
            outer_seams.push(start);
        }
        memory.nozzle = Some(start);
        seams.push(seam);
    }
    memory.below = outer_seams;
    seams
}

/// Rotate each loop of a layer to start at its seam, first moving the
/// seams of inner walls along when they are staggered.
fn apply_seams(walls: &mut Walls, seams: &[SeamPoint], staggered_inner: bool) {
    for (wall, &seam) in walls.loops.iter_mut().zip(seams) {
        let seam = if staggered_inner && wall.depth > 0 {
            #[allow(clippy::cast_precision_loss)] // Wall depths are tiny.
            let shift = wall.depth as f64 * STAGGER_WIDTHS * wall.flow.width().to_mm();
            walk(wall.path.points(), seam.vertex, shift)
        } else {
            seam
        };
        // `mem::take` moves the path out, leaving an empty one, so its
        // points can be rotated in place without copying them.
        let mut points = std::mem::take(&mut wall.path).into_points();
        if !wall.widths.is_empty() {
            let width = seam
                .split
                .map(|split| split_width(&points, &wall.widths, seam.vertex, split));
            rotate(&mut wall.widths, seam.vertex, width);
        }
        start_at(&mut points, seam);
        wall.path = Polygon::new(points);
    }
}

/// A point's position in millimetres, for scoring.
fn mm(point: Point2) -> (f64, f64) {
    (point.x.to_mm(), point.y.to_mm())
}

/// Distance between two points in mm.
fn distance(from: Point2, to: Point2) -> f64 {
    let ((x0, y0), (x1, y1)) = (mm(from), mm(to));
    // `sqrt` of the sum is several times faster than `hypot`, which also
    // guards against overflow that millimetre values cannot reach.
    ((x1 - x0).powi(2) + (y1 - y0).powi(2)).sqrt()
}

/// Length of a closed loop in mm.
fn loop_length(points: &[Point2]) -> f64 {
    points
        .iter()
        .zip(points.iter().cycle().skip(1))
        .map(|(&from, &to)| distance(from, to))
        .sum()
}

/// How well each point of a loop hides a seam: the angle in radians the
/// loop turns through there, measured between the points about `window_mm`
/// before and after it so that rounded corners made of many short edges
/// count as corners. Concave corners (where the loop turns away from the
/// material on its left) score their full angle, convex ones half of it.
fn hiding_scores(points: &[Point2], window_mm: f64) -> Vec<f32> {
    let count = points.len();
    if count < 3 {
        return vec![0.0; count];
    }
    // Nanometre units as floats: converting to millimetres would cost a
    // division per point.
    #[allow(clippy::cast_precision_loss)]
    let positions: Vec<(f64, f64)> = points
        .iter()
        .map(|point| (point.x.units() as f64, point.y.units() as f64))
        .collect();
    #[allow(clippy::cast_precision_loss)]
    let window = window_mm * UNITS_PER_MM as f64;
    // `arc_lengths[i]` is the distance along the loop from point 0 to
    // point i; the last entry is the whole loop.
    let mut arc_lengths = Vec::with_capacity(count + 1);
    arc_lengths.push(0.0);
    let mut total = 0.0;
    for (index, &(x0, y0)) in positions.iter().enumerate() {
        let (x1, y1) = positions[if index + 1 == count { 0 } else { index + 1 }];
        total += ((x1 - x0).powi(2) + (y1 - y0).powi(2)).sqrt();
        arc_lengths.push(total);
    }
    // Indices below run over the loop gone round twice, so they wrap by
    // one subtraction rather than a slower `%`.
    let wrap = |index: usize| if index >= count { index - count } else { index };
    let arc = |index: usize| {
        if index >= count {
            arc_lengths[index - count] + total
        } else {
            arc_lengths[index]
        }
    };
    let short_loop = total < 2.0 * window;
    // For point i, `ahead` and `behind` lie in (i, i + count), where
    // i + count is point i again: `ahead` the first point at least a
    // window further on, `behind` the last point at least a window before
    // it. Both only move forwards as i does, so the pass is linear.
    let mut ahead = 1;
    let mut behind = 1;
    (0..count)
        .map(|index| {
            if short_loop {
                ahead = index + 1;
                behind = index + count - 1;
            } else {
                ahead = ahead.max(index + 1);
                while ahead < index + count - 1 && arc(ahead) - arc(index) < window {
                    ahead += 1;
                }
                behind = behind.max(index + 1);
                while behind + 1 < index + count && arc(index + count) - arc(behind + 1) >= window {
                    behind += 1;
                }
            }
            let (back_x, back_y) = positions[wrap(behind)];
            let (x, y) = positions[index];
            let (next_x, next_y) = positions[wrap(ahead)];
            let (in_x, in_y) = (x - back_x, y - back_y);
            let (out_x, out_y) = (next_x - x, next_y - y);
            // Signed turn: positive for a left (convex) turn.
            let turn = (in_x * out_y - in_y * out_x).atan2(in_x * out_x + in_y * out_y);
            let hiding = if turn < 0.0 {
                -turn
            } else {
                turn * CONVEX_HIDING
            };
            // Scores need little precision; f32 halves their memory.
            #[allow(clippy::cast_possible_truncation)]
            let hiding = hiding as f32;
            hiding
        })
        .collect()
}

/// The vertex where a seam costs least: its distance from the target less
/// `corner_weight_mm` mm per unit of hiding score.
fn best_vertex(points: &[Point2], hiding: &[f32], target: Target, corner_weight_mm: f64) -> usize {
    // Work in nanometre units as floats, which saves converting every
    // point to millimetres.
    #[allow(clippy::cast_precision_loss)]
    let weight = corner_weight_mm * UNITS_PER_MM as f64;
    #[allow(clippy::cast_precision_loss)]
    let units = |coord: Coord| coord.units() as f64;
    let mut best = (0, f64::INFINITY);
    match target {
        Target::Rear => {
            for (index, (point, &hiding)) in points.iter().zip(hiding).enumerate() {
                // Lower is better, so the back of the part (largest Y) wins.
                let cost = -units(point.y) - weight * f64::from(hiding);
                if cost < best.1 {
                    best = (index, cost);
                }
            }
        }
        Target::Point(aim) => {
            // No vertex can beat the best so far by more than the largest
            // corner bonus, so those farther away than that skip the
            // square root.
            let bonus = weight * f64::from(hiding.iter().copied().fold(0.0, f32::max));
            for (index, (point, &hiding)) in points.iter().zip(hiding).enumerate() {
                let (dx, dy) = (units(point.x) - units(aim.x), units(point.y) - units(aim.y));
                let squared = dx * dx + dy * dy;
                let reach = best.1 + bonus;
                if squared > reach * reach {
                    continue;
                }
                let cost = squared.sqrt() - weight * f64::from(hiding);
                if cost < best.1 {
                    best = (index, cost);
                }
            }
        }
    }
    best.0
}

/// The seam among `seams` nearest to a loop, if any lies within
/// [`FOLLOW_RADIUS_MM`] of its bounding box.
fn follow(points: &[Point2], seams: &[Point2]) -> Option<Point2> {
    let radius = Coord::from_mm(FOLLOW_RADIUS_MM)
        .expect("the follow radius is a small constant")
        .units();
    let (min_x, min_y, max_x, max_y) = points.iter().fold(
        (i64::MAX, i64::MAX, i64::MIN, i64::MIN),
        |(x0, y0, x1, y1), point| {
            let (x, y) = (point.x.units(), point.y.units());
            (x0.min(x), y0.min(y), x1.max(x), y1.max(y))
        },
    );
    let mut near = seams.iter().copied().filter(|seam| {
        let (x, y) = (seam.x.units(), seam.y.units());
        min_x - radius <= x && x <= max_x + radius && min_y - radius <= y && y <= max_y + radius
    });
    let first = near.next()?;
    // Usually one seam is near; only when there are more is each one's
    // distance to the loop needed to choose.
    let gap = |seam: Point2| {
        points
            .iter()
            .map(|&point| {
                let (dx, dy) = (
                    i128::from(point.x.units() - seam.x.units()),
                    i128::from(point.y.units() - seam.y.units()),
                );
                dx * dx + dy * dy
            })
            .min()
    };
    let Some(second) = near.next() else {
        return Some(first);
    };
    [first, second]
        .into_iter()
        .chain(near)
        .min_by_key(|&seam| gap(seam))
}

/// The spot `distance_mm` along a loop from vertex `start`, going round
/// more than once if the loop is shorter.
fn walk(points: &[Point2], start: usize, distance_mm: f64) -> SeamPoint {
    let count = points.len();
    let length = loop_length(points);
    if length <= 0.0 {
        return SeamPoint::at(start);
    }
    let mut remaining = distance_mm.rem_euclid(length);
    for step in 0..count {
        let from = (start + step) % count;
        let to = (from + 1) % count;
        let edge = distance(points[from], points[to]);
        if remaining < edge {
            let fraction = remaining / edge;
            let along = |a: Coord, b: Coord| {
                #[allow(clippy::cast_possible_truncation, clippy::cast_precision_loss)]
                let offset = ((b.units() - a.units()) as f64 * fraction).round() as i64;
                Coord::from_units(a.units() + offset)
            };
            let split = Point2::new(
                along(points[from].x, points[to].x),
                along(points[from].y, points[to].y),
            );
            return if split == points[from] {
                SeamPoint::at(from)
            } else if split == points[to] {
                SeamPoint::at(to)
            } else {
                SeamPoint {
                    vertex: from,
                    split: Some(split),
                }
            };
        }
        remaining -= edge;
    }
    SeamPoint::at(start)
}

/// Rotate a loop's points so it starts at `seam`, adding the seam as a
/// point when it falls part way along an edge.
fn start_at(points: &mut Vec<Point2>, seam: SeamPoint) {
    rotate(points, seam.vertex, seam.split);
}

/// Rotate a loop's values to start at `vertex`, or, with an `inserted`
/// value for a point just after it, to start there.
fn rotate<T>(values: &mut Vec<T>, vertex: usize, inserted: Option<T>) {
    match inserted {
        Some(value) => {
            values.rotate_left(vertex + 1);
            values.insert(0, value);
        }
        None => values.rotate_left(vertex),
    }
}

/// The width at `split`, on the edge from `vertex` to the next point,
/// between the widths at its ends.
fn split_width(points: &[Point2], widths: &[Coord], vertex: usize, split: Point2) -> Coord {
    let next = (vertex + 1) % points.len();
    let (edge, part) = (
        distance(points[vertex], points[next]),
        distance(points[vertex], split),
    );
    let fraction = if edge > 0.0 { part / edge } else { 0.0 };
    #[allow(clippy::cast_possible_truncation, clippy::cast_precision_loss)]
    let change = ((widths[next].units() - widths[vertex].units()) as f64 * fraction).round() as i64;
    Coord::from_units(widths[vertex].units() + change)
}

/// A number in [0, 1) that depends only on a layer and a loop, from the
/// `SplitMix64` generator (Steele, Lea and Flood, 2014).
fn random_fraction(layer_index: usize, loop_index: usize) -> f64 {
    let seed = (layer_index as u64)
        .wrapping_mul(0x9E37_79B9_7F4A_7C15)
        .wrapping_add(loop_index as u64);
    let mut mixed = seed.wrapping_add(0x9E37_79B9_7F4A_7C15);
    mixed = (mixed ^ (mixed >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
    mixed = (mixed ^ (mixed >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
    mixed ^= mixed >> 31;
    // The top 53 bits fill an f64's mantissa exactly.
    #[allow(clippy::cast_precision_loss)]
    let fraction = (mixed >> 11) as f64 / (1_u64 << 53) as f64;
    fraction
}

#[cfg(test)]
mod tests {
    use std::f32::consts::FRAC_PI_2;
    use std::f64::consts::TAU;

    use layerforge_core::{ExPolygon, union};

    use super::*;
    use crate::{Flow, ThinSettings, WallGenerator, WallSettings, generate_walls};

    fn point(x: f64, y: f64) -> Point2 {
        Point2::from_mm(x, y).expect("in range")
    }

    fn shape(corners: &[(f64, f64)]) -> Vec<ExPolygon> {
        union(&[Polygon::new(
            corners.iter().map(|&(x, y)| point(x, y)).collect(),
        )])
    }

    fn square() -> Vec<ExPolygon> {
        shape(&[(0.0, 0.0), (10.0, 0.0), (10.0, 10.0), (0.0, 10.0)])
    }

    /// An L whose inner, concave corner is at (4, 4).
    fn l_shape() -> Vec<ExPolygon> {
        shape(&[
            (0.0, 0.0),
            (10.0, 0.0),
            (10.0, 4.0),
            (4.0, 4.0),
            (4.0, 10.0),
            (0.0, 10.0),
        ])
    }

    /// A circle round (5, 5) through the corners of [`square`].
    fn circle() -> Vec<ExPolygon> {
        let radius = 50.0_f64.sqrt();
        #[allow(clippy::cast_precision_loss)]
        let points: Vec<(f64, f64)> = (0..400)
            .map(|index| {
                let angle = TAU * f64::from(index) / 400.0;
                (5.0 + radius * angle.cos(), 5.0 + radius * angle.sin())
            })
            .collect();
        shape(&points)
    }

    fn walls_settings(loops: usize) -> WallSettings {
        let mm = |value| Coord::from_mm(value).expect("in range");
        WallSettings {
            generator: WallGenerator::Classic,
            loops,
            outer: Flow::new(mm(0.42), mm(0.2)).expect("valid"),
            inner: Flow::new(mm(0.45), mm(0.2)).expect("valid"),
            thin: ThinSettings::default(),
        }
    }

    fn walls(area: &[ExPolygon], loops: usize) -> Walls {
        generate_walls(area, &walls_settings(loops))
    }

    fn seams(position: SeamPosition, staggered_inner: bool) -> SeamSettings {
        SeamSettings {
            position,
            staggered_inner,
        }
    }

    fn seam(walls: &Walls, index: usize) -> (f64, f64) {
        mm(walls.loops[index].seam().expect("the loop has points"))
    }

    #[test]
    fn seams_carry_the_widths_of_arachne_walls_along() {
        // A strip narrowing from 0.9 to 0.5 mm, so its beads narrow too.
        let strip = shape(&[(0.0, 0.0), (10.0, 0.0), (10.0, 0.5), (0.0, 0.9)]);
        let settings = WallSettings {
            generator: WallGenerator::Arachne,
            thin: ThinSettings {
                min_width: Coord::from_mm(0.1).expect("in range"),
                ..ThinSettings::default()
            },
            ..walls_settings(2)
        };
        let original = generate_walls(&strip, &settings);
        assert!(
            original
                .loops
                .iter()
                .any(|wall| { wall.widths.windows(2).any(|pair| pair[0] != pair[1]) })
        );
        let mut layers: Vec<Walls> = (0..5).map(|_| original.clone()).collect();

        place_layer_seams(&mut layers, &seams(SeamPosition::Random, false));

        for walls in &layers {
            for (wall, before) in walls.loops.iter().zip(&original.loops) {
                let points = wall.path.points();
                assert_eq!(wall.widths.len(), points.len());
                // Each point keeps its width, and a point added on an
                // edge gets one between the narrowest and widest.
                let narrowest = before.widths.iter().min().expect("the loop has points");
                let widest = before.widths.iter().max().expect("the loop has points");
                for (point, width) in points.iter().zip(&wall.widths) {
                    if let Some(at) = before.path.points().iter().position(|old| old == point) {
                        assert_eq!(*width, before.widths[at]);
                    } else {
                        assert!((narrowest..=widest).contains(&width), "{width:?}");
                    }
                }
            }
        }
    }

    #[test]
    fn corners_hide_seams_and_straight_edges_do_not() {
        // A square with an extra point half way along its bottom edge.
        let points: Vec<Point2> = [
            (0.0, 0.0),
            (5.0, 0.0),
            (10.0, 0.0),
            (10.0, 10.0),
            (0.0, 10.0),
        ]
        .iter()
        .map(|&(x, y)| point(x, y))
        .collect();
        let concave: Vec<Point2> = l_shape()[0].contour.points().to_vec();

        let square_scores = hiding_scores(&points, 0.4);
        let l_scores = hiding_scores(&concave, 0.4);

        let convex = FRAC_PI_2 * 0.5;
        assert!(square_scores[1].abs() < 1e-6);
        assert!((square_scores[0] - convex).abs() < 1e-6);
        // The L's best hiding place is its concave corner.
        let best = l_scores
            .iter()
            .enumerate()
            .max_by(|(_, a), (_, b)| a.total_cmp(b))
            .map(|(index, _)| concave[index]);
        assert_eq!(best, Some(point(4.0, 4.0)));
        assert!((l_scores.iter().copied().fold(0.0, f32::max) - FRAC_PI_2).abs() < 1e-6);
    }

    #[test]
    fn rear_seams_go_to_the_back() {
        let mut layers = vec![walls(&circle(), 1)];

        place_layer_seams(&mut layers, &seams(SeamPosition::Rear, false));

        let top = layers[0].loops[0]
            .path
            .points()
            .iter()
            .map(|point| point.y.to_mm())
            .fold(f64::NEG_INFINITY, f64::max);
        assert!((seam(&layers[0], 0).1 - top).abs() < 1e-9);
    }

    #[test]
    fn nearest_seams_find_the_concave_corner() {
        let mut layers = vec![walls(&l_shape(), 1)];

        place_layer_seams(&mut layers, &seams(SeamPosition::Nearest, false));

        // The wall runs 0.21 mm inside the L, so its concave corner is at
        // (3.79, 3.79).
        let (x, y) = seam(&layers[0], 0);
        assert!(
            (x - 3.79).abs() < 1e-6 && (y - 3.79).abs() < 1e-6,
            "{x}, {y}"
        );
    }

    #[test]
    fn aligned_seams_stay_over_the_seam_below() {
        // A square, then circles through its corners: rear seams would
        // jump to the top of the circle, aligned ones stay at the corner.
        let mut layers = vec![walls(&square(), 1)];
        layers.extend((0..5).map(|_| walls(&circle(), 1)));
        let mut rear = layers.clone();

        place_layer_seams(&mut layers, &seams(SeamPosition::Aligned, false));
        place_layer_seams(&mut rear, &seams(SeamPosition::Rear, false));

        let first = seam(&layers[0], 0);
        for walls in &layers[1..] {
            let (x, y) = seam(walls, 0);
            assert!(
                (x - first.0).hypot(y - first.1) < 0.5,
                "{first:?} to {x}, {y}"
            );
        }
        assert!(seam(&rear[1], 0).1 > 11.5);
    }

    #[test]
    fn random_seams_move_but_repeat_between_runs() {
        let original = walls(&circle(), 1);
        let mut layers = vec![original.clone(); 8];
        let mut again = layers.clone();

        place_layer_seams(&mut layers, &seams(SeamPosition::Random, false));
        place_layer_seams(&mut again, &seams(SeamPosition::Random, false));

        assert_eq!(layers, again);
        let mut starts: Vec<(i64, i64)> = layers
            .iter()
            .map(|walls| {
                let start = walls.loops[0].seam().expect("the loop has points");
                (start.x.units(), start.y.units())
            })
            .collect();
        starts.sort_unstable();
        starts.dedup();
        assert_eq!(starts.len(), 8);
        // Seams only rotate the loop, adding at most one point on an edge.
        let path = &original.loops[0].path;
        for walls in &layers {
            let rotated = &walls.loops[0].path;
            assert!((rotated.length_mm() - path.length_mm()).abs() < 1e-6);
            assert!((rotated.signed_area_mm2() - path.signed_area_mm2()).abs() < 1e-6);
            assert!(rotated.points().len() <= path.points().len() + 1);
        }
    }

    #[test]
    fn inner_seams_follow_the_outer_one_and_can_stagger() {
        let mut lined_up = vec![walls(&square(), 3)];
        let mut staggered = lined_up.clone();

        place_layer_seams(&mut lined_up, &seams(SeamPosition::Rear, false));
        place_layer_seams(&mut staggered, &seams(SeamPosition::Rear, true));

        // Lined up, each inner seam is at the same corner as the outer one.
        let outer = seam(&lined_up[0], 0);
        for index in 1..3 {
            let (x, y) = seam(&lined_up[0], index);
            assert!((x - outer.0).abs() < 1.0 && (y - outer.1).abs() < 1.0);
        }
        // Staggered, the seam of the wall at depth d moves 2 * d widths on.
        for (index, expected) in [(1, 0.9), (2, 1.8)] {
            let (x, y) = seam(&lined_up[0], index);
            let (moved_x, moved_y) = seam(&staggered[0], index);
            assert!(((moved_x - x).hypot(moved_y - y) - expected).abs() < 1e-6);
        }
        assert_eq!(seam(&staggered[0], 0), outer);
    }

    #[test]
    fn seam_positions_parse_by_name() {
        let parsed: Vec<SeamPosition> = ["nearest", "aligned", "back", "rear", " random "]
            .iter()
            .map(|name| name.parse().expect("known name"))
            .collect();

        assert_eq!(
            parsed,
            [
                SeamPosition::Nearest,
                SeamPosition::Aligned,
                SeamPosition::Rear,
                SeamPosition::Rear,
                SeamPosition::Random,
            ]
        );
        assert_eq!(
            "front".parse::<SeamPosition>(),
            Err(PathError::UnknownSeamPosition {
                name: "front".to_owned()
            })
        );
    }
}
