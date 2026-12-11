//! Walls: classic closed loops of constant width, each an inward offset of
//! the one outside it, or Arachne's lines of varying width (see the
//! `arachne` module).

use layerforge_core::{
    Coord, ExPolygon, LayerSurfaces, OffsetJoin, Point2, Polygon, difference, offset,
};
use rayon::prelude::*;

use crate::Flow;
use crate::arachne::arachne_walls;
use crate::medial::{Limits, VariableWidthLine, centre_lines};

/// How walls are laid out.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub enum WallGenerator {
    /// Loops of constant width, each one spacing inside the last; what
    /// does not fit is left to [`ThinSettings`].
    #[default]
    Classic,
    /// Lines whose number and width follow the part's thickness, filling
    /// narrow parts exactly. Only [`ThinSettings::min_width`] applies.
    Arachne,
}

/// How many walls to print and with which flows.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct WallSettings {
    /// How the walls are laid out.
    pub generator: WallGenerator,
    /// Number of walls, counting the outer one. Zero prints none.
    pub loops: usize,
    /// Flow of the outer wall, the one seen on the finished part.
    pub outer: Flow,
    /// Flow of every wall inside it.
    pub inner: Flow,
    /// What to print where walls do not fit.
    pub thin: ThinSettings,
}

/// What to print in parts too narrow for a wall, as lines whose width
/// follows the part's.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct ThinSettings {
    /// Print parts too narrow for the outer wall as one line down their
    /// middle.
    pub thin_walls: bool,
    /// Fill the gaps between walls that are too narrow for another wall.
    pub gap_fill: bool,
    /// Narrowest line printed: narrower parts stay empty.
    pub min_width: Coord,
    /// Shortest gap fill line printed.
    pub min_gap_length: Coord,
}

/// One closed wall line.
#[derive(Debug, Clone, PartialEq)]
pub struct WallLoop {
    /// The line the nozzle follows: counter-clockwise around an outline,
    /// clockwise around a hole. Once seams are placed it starts at the
    /// seam.
    pub path: Polygon,
    /// How many walls lie outside this one: 0 for the outer wall.
    pub depth: usize,
    /// The bead laid along the path.
    pub flow: Flow,
    /// The bead's width at each point of the path, changing evenly
    /// between points; empty where it is the flow's width throughout.
    pub widths: Vec<Coord>,
}

impl WallLoop {
    /// Where printing the loop starts and ends: its first point.
    ///
    /// # Returns
    ///
    /// The first point of the path, or `None` for an empty path.
    #[must_use]
    pub fn seam(&self) -> Option<Point2> {
        self.path.points().first().copied()
    }
}

/// The walls of a region and the area they leave inside for infill.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct Walls {
    /// Every wall loop, outermost first.
    pub loops: Vec<WallLoop>,
    /// The area inside the innermost wall's bead.
    pub infill_area: Vec<ExPolygon>,
    /// Open wall lines: classic walls' lines down the middle of parts too
    /// narrow for the outer wall, and Arachne's beads that end.
    pub open_walls: Vec<WallLine>,
    /// Lines filling the gaps between walls.
    pub gap_fill: Vec<VariableWidthLine>,
}

/// An open wall line, its width following the part's.
#[derive(Debug, Clone, PartialEq)]
pub struct WallLine {
    /// The line and its widths.
    pub line: VariableWidthLine,
    /// How many walls lie outside this one: 0 for an outer wall.
    pub depth: usize,
}

/// Generate the walls of one region of one layer.
///
/// The outer wall's bead touches the region's outline; each further wall
/// is one spacing further in. Parts too narrow for a wall get none, and
/// walls stop early where the region runs out of room.
///
/// With [`ThinSettings::thin_walls`], parts the outer wall cannot reach
/// get a line down their middle as wide as they are. With
/// [`ThinSettings::gap_fill`], so do the gaps left between neighbouring
/// walls where the next wall does not fit, and a part with no room for the
/// next wall at all is filled that way instead of with infill.
///
/// # Arguments
///
/// * `area` - The region, as sliced.
/// * `settings` - Wall count and flows.
///
/// # Returns
///
/// The wall loops and the infill area inside them.
///
/// # Examples
///
/// ```
/// use layerforge_core::{Coord, Point2, Polygon, union};
/// use layerforge_path::{Flow, ThinSettings, WallGenerator, WallSettings, generate_walls};
///
/// let mm = |value| Coord::from_mm(value).expect("in range");
/// let corner = |x, y| Point2::from_mm(x, y).expect("in range");
/// let square = union(&[Polygon::new(vec![
///     corner(0.0, 0.0), corner(10.0, 0.0), corner(10.0, 10.0), corner(0.0, 10.0),
/// ])]);
/// let flow = Flow::new(mm(0.4), mm(0.2))?;
/// let settings = WallSettings {
///     generator: WallGenerator::Classic,
///     loops: 2,
///     outer: flow,
///     inner: flow,
///     thin: ThinSettings::default(),
/// };
///
/// let walls = generate_walls(&square, &settings);
///
/// assert_eq!(walls.loops.len(), 2);
/// // The outer wall runs half a line width inside the 10 mm square.
/// assert!((walls.loops[0].path.length_mm() - 4.0 * 9.6).abs() < 1e-6);
/// # Ok::<(), layerforge_path::PathError>(())
/// ```
#[must_use]
pub fn generate_walls(area: &[ExPolygon], settings: &WallSettings) -> Walls {
    if settings.loops == 0 {
        return Walls {
            infill_area: area.to_vec(),
            ..Walls::default()
        };
    }
    if settings.generator == WallGenerator::Arachne {
        return arachne_walls(area, settings);
    }
    let thin = settings.thin;
    let limits = |min_length: Coord| Limits {
        min_width: thin.min_width.units().max(1),
        min_length: min_length.units(),
        step: half(settings.outer.width()).units(),
    };
    let mut walls = Walls::default();
    let mut flow = settings.outer;
    // The centre line of the current wall: the outer wall's bead edge
    // touches the outline.
    let mut centre = inset(area, half(flow.width()));
    if thin.thin_walls {
        // Whatever the outer wall's bead does not reach. Lines shorter
        // than a width are only crumbs from sharp corners.
        let reach = half(flow.width());
        if !kept_everything(area, &centre, reach, thin.min_width) {
            let unreached = uncovered(area, &grow(&centre, reach), thin.min_width);
            walls.open_walls = centre_lines(&unreached, limits(flow.width()))
                .into_iter()
                .map(|line| WallLine { line, depth: 0 })
                .collect();
        }
    }
    let mut gaps = Vec::new();
    for depth in 0..settings.loops {
        if centre.is_empty() {
            break;
        }
        walls.loops.extend(centre.iter().flat_map(|region| {
            // `move` copies `depth` and `flow` (both `Copy`) into the closure.
            std::iter::once(&region.contour)
                .chain(&region.holes)
                .map(move |path| WallLoop {
                    path: path.clone(),
                    depth,
                    flow,
                    widths: Vec::new(),
                })
        }));
        // Neighbouring walls sit half of each one's spacing apart.
        let more = depth + 1 < settings.loops;
        let inner_half = half(settings.inner.spacing());
        let step = Coord::from_units(half(flow.spacing()).units() + inner_half.units());
        let next = if more {
            inset(&centre, step)
        } else {
            Vec::new()
        };
        if thin.gap_fill && more {
            // Gaps are what the next wall's bead (and everything inside
            // it) leaves of the area inside this one: all of it, with no
            // infill, if no wall fits. Usually the step loses nothing and
            // there are none.
            if !kept_everything(&centre, &next, step, thin.min_width) {
                let inside = inset(&centre, half(flow.spacing()));
                gaps.extend(uncovered(&inside, &grow(&next, inner_half), thin.min_width));
            }
        } else if next.is_empty() {
            // Infill starts at the inner edge of the innermost bead.
            walls.infill_area = inset(&centre, half(flow.spacing()));
            break;
        }
        centre = next;
        flow = settings.inner;
    }
    if !gaps.is_empty() {
        walls.gap_fill = centre_lines(&gaps, limits(thin.min_gap_length));
    }
    walls
}

/// Generate the walls of every layer in parallel.
///
/// # Arguments
///
/// * `areas` - The area of each layer, bottom up.
/// * `settings` - Wall settings of each layer, whose flows match its
///   height. Layers past the end of `settings` get no walls.
///
/// # Returns
///
/// The walls of each layer, in layer order.
#[must_use]
pub fn generate_layer_walls(areas: &[Vec<ExPolygon>], settings: &[WallSettings]) -> Vec<Walls> {
    areas
        .par_iter()
        .zip(settings)
        .map(|(area, settings)| generate_walls(area, settings))
        .collect()
}

/// Keep only the gap fill in exposed surfaces: top surfaces, bottom ones
/// on the bed and bridges. Gaps inside the part, hidden by the layers
/// around them, are left empty, which saves the many short moves gap fill
/// takes.
///
/// A line is kept when its middle point lies in such a surface of any
/// region.
///
/// # Arguments
///
/// * `walls` - The walls of each layer, bottom up; their gap fill is
///   filtered in place.
/// * `surfaces` - Each layer's surfaces, one per region, as
///   [`layerforge_core::classify_regions`] makes them. Layers past its end
///   lose all their gap fill.
pub fn keep_exposed_gap_fill(walls: &mut [Walls], surfaces: &[Vec<LayerSurfaces>]) {
    // `par_iter_mut` hands each layer to a rayon worker thread; every
    // layer is filtered on its own.
    walls.par_iter_mut().enumerate().for_each(|(index, walls)| {
        let regions = surfaces.get(index).map_or(&[][..], Vec::as_slice);
        walls.gap_fill.retain(|line| {
            line.points
                .get(line.points.len() / 2)
                .is_some_and(|&middle| {
                    regions
                        .iter()
                        .flat_map(|region| {
                            region
                                .top
                                .iter()
                                .chain(&region.bottom)
                                .chain(&region.bridge)
                        })
                        .any(|area| area.contains(middle))
                })
        });
    });
}

/// Shrink regions by `distance`, keeping sharp corners.
pub(crate) fn inset(regions: &[ExPolygon], distance: Coord) -> Vec<ExPolygon> {
    offset(
        regions,
        Coord::from_units(-distance.units()),
        OffsetJoin::Miter,
    )
}

/// Whether shrinking `regions` by `distance` into `shrunk` lost no part
/// narrower than twice the distance, judged by loop count and area.
///
/// A loop that vanishes or splits in two changes the count. Otherwise,
/// while nothing is lost, each loop's signed area shrinks to exactly
/// `area - perimeter * distance + distance^2 * sum(tan(turn / 2))` over
/// its corners' turning angles (the offset's mitred corners included). A
/// shortfall of more than a square of `min_width` means something went;
/// so may a corner too sharp to mitre, in which case the caller simply
/// checks properly.
fn kept_everything(
    regions: &[ExPolygon],
    shrunk: &[ExPolygon],
    distance: Coord,
    min_width: Coord,
) -> bool {
    let loops = |regions: &[ExPolygon]| {
        regions
            .iter()
            .map(|region| 1 + region.holes.len())
            .sum::<usize>()
    };
    if loops(regions) != loops(shrunk) {
        return false;
    }
    let distance = distance.to_mm();
    let expected: f64 = regions
        .iter()
        .flat_map(|region| std::iter::once(&region.contour).chain(&region.holes))
        .map(|polygon| {
            let points = polygon.points();
            let count = points.len();
            let corner_sum: f64 = (0..count)
                .map(|index| {
                    let [before, here, after] =
                        [count + index - 1, index, index + 1].map(|at| points[at % count]);
                    let incoming = (
                        here.x.to_mm() - before.x.to_mm(),
                        here.y.to_mm() - before.y.to_mm(),
                    );
                    let outgoing = (
                        after.x.to_mm() - here.x.to_mm(),
                        after.y.to_mm() - here.y.to_mm(),
                    );
                    // Half the signed turn from one edge to the next:
                    // tan(turn / 2) = sin / (1 + cos) = cross / (|a||b| + dot).
                    let cross = incoming.0 * outgoing.1 - incoming.1 * outgoing.0;
                    let dot = incoming.0 * outgoing.0 + incoming.1 * outgoing.1;
                    // |a||b| with one square root. A hairpin turn or a
                    // repeated point divides by zero, which never matches
                    // and so falls back to the full check.
                    let lengths = ((incoming.0 * incoming.0 + incoming.1 * incoming.1)
                        * (outgoing.0 * outgoing.0 + outgoing.1 * outgoing.1))
                        .sqrt();
                    cross / (lengths + dot)
                })
                .sum();
            polygon.signed_area_mm2() - polygon.length_mm() * distance
                + distance * distance * corner_sum
        })
        .sum();
    let actual: f64 = shrunk.iter().map(ExPolygon::area_mm2).sum();
    let width = min_width.to_mm();
    // `NaN` compares false, so an undefined turn means "check properly".
    (expected - actual).abs() <= width * width
}

/// Regions without their parts narrower than twice `distance`: shrunk by
/// it and grown back (a morphological opening). When shrinking loses
/// nothing, which [`kept_everything`] tells cheaply, the regions come back
/// unchanged and the second, costly offset is skipped.
pub(crate) fn opened(regions: Vec<ExPolygon>, distance: Coord) -> Vec<ExPolygon> {
    if regions.is_empty() || distance.units() <= 0 {
        return regions;
    }
    let shrunk = inset(&regions, distance);
    if kept_everything(&regions, &shrunk, distance, distance) {
        return regions;
    }
    grow(&shrunk, distance)
}

/// What `cover`, which lies inside `regions`, leaves of them.
///
/// Subtracting two nearly equal outlines is slow, and usually leaves
/// nothing but slivers. If the two areas differ by less than a square of
/// `min_width`, nothing printable is left and the subtraction is skipped.
fn uncovered(regions: &[ExPolygon], cover: &[ExPolygon], min_width: Coord) -> Vec<ExPolygon> {
    let area = |regions: &[ExPolygon]| regions.iter().map(ExPolygon::area_mm2).sum::<f64>();
    let width = min_width.to_mm();
    if area(regions) - area(cover) <= width * width {
        return Vec::new();
    }
    difference(regions, cover)
}

/// Grow regions by `distance`, keeping sharp corners.
fn grow(regions: &[ExPolygon], distance: Coord) -> Vec<ExPolygon> {
    offset(regions, distance, OffsetJoin::Miter)
}

/// Half of a length, rounded towards zero.
fn half(length: Coord) -> Coord {
    Coord::from_units(length.units() / 2)
}

#[cfg(test)]
mod tests {
    use layerforge_core::{Point2, union};

    use super::*;

    fn mm(value: f64) -> Coord {
        Coord::from_mm(value).expect("in range")
    }

    fn rectangle(width: f64, height: f64) -> Vec<ExPolygon> {
        let corner = |x, y| Point2::from_mm(x, y).expect("in range");
        union(&[Polygon::new(vec![
            corner(0.0, 0.0),
            corner(width, 0.0),
            corner(width, height),
            corner(0.0, height),
        ])])
    }

    fn settings(loops: usize) -> WallSettings {
        WallSettings {
            generator: WallGenerator::Classic,
            loops,
            outer: Flow::new(mm(0.42), mm(0.2)).expect("valid"),
            inner: Flow::new(mm(0.45), mm(0.2)).expect("valid"),
            thin: ThinSettings::default(),
        }
    }

    fn area(regions: &[ExPolygon]) -> f64 {
        regions.iter().map(ExPolygon::area_mm2).sum()
    }

    #[test]
    fn walls_step_inwards_by_their_spacing() {
        let walls = generate_walls(&rectangle(10.0, 10.0), &settings(3));
        let walls_settings = settings(3);
        let (outer, inner) = (
            walls_settings.outer.spacing().to_mm(),
            walls_settings.inner.spacing().to_mm(),
        );

        let sides: Vec<f64> = walls
            .loops
            .iter()
            .map(|wall| wall.path.length_mm() / 4.0)
            .collect();
        let depths: Vec<usize> = walls.loops.iter().map(|wall| wall.depth).collect();

        assert_eq!(depths, [0, 1, 2]);
        assert!((sides[0] - (10.0 - 0.42)).abs() < 1e-5);
        assert!((sides[1] - (sides[0] - (outer + inner))).abs() < 1e-5);
        assert!((sides[2] - (sides[1] - 2.0 * inner)).abs() < 1e-5);
        assert_eq!(walls.loops[0].flow, walls_settings.outer);
        assert_eq!(walls.loops[2].flow, walls_settings.inner);
        // Infill starts half an inner spacing inside the last wall.
        let infill_side = sides[2] - inner;
        assert!((area(&walls.infill_area) - infill_side * infill_side).abs() < 1e-4);
    }

    #[test]
    fn holes_get_walls_too() {
        let mut ring = rectangle(10.0, 10.0);
        let corner = |x, y| Point2::from_mm(x, y).expect("in range");
        ring[0].holes.push(Polygon::new(vec![
            corner(3.0, 3.0),
            corner(3.0, 7.0),
            corner(7.0, 7.0),
            corner(7.0, 3.0),
        ]));

        let walls = generate_walls(&ring, &settings(1));

        assert_eq!(walls.loops.len(), 2);
        assert!(walls.loops[0].path.signed_area_mm2() > 0.0);
        // The wall round the hole runs clockwise, half a width outside it.
        assert!(walls.loops[1].path.signed_area_mm2() < 0.0);
        assert!((walls.loops[1].path.length_mm() - 4.0 * 4.42).abs() < 1e-5);
    }

    #[test]
    fn narrow_parts_get_fewer_walls() {
        // Two walls need 0.42 + 2 * 0.392 = 1.204 mm; 1.3 mm leaves no room
        // for a third wall or for infill.
        let walls = generate_walls(&rectangle(1.3, 10.0), &settings(3));

        assert_eq!(walls.loops.len(), 2);
        assert_eq!(walls.infill_area, Vec::<ExPolygon>::new());
    }

    #[test]
    fn too_narrow_for_any_wall() {
        let walls = generate_walls(&rectangle(0.3, 10.0), &settings(2));

        assert_eq!(walls, Walls::default());
    }

    #[test]
    fn layers_get_their_own_settings() {
        let layers = vec![rectangle(10.0, 10.0), rectangle(5.0, 5.0)];

        let walls = generate_layer_walls(&layers, &[settings(1), settings(2)]);

        assert_eq!(walls.len(), 2);
        assert_eq!(walls[0].loops.len(), 1);
        assert_eq!(walls[1].loops.len(), 2);
        assert_eq!(walls[1], generate_walls(&layers[1], &settings(2)));
    }

    fn thin(thin_walls: bool, gap_fill: bool) -> ThinSettings {
        ThinSettings {
            thin_walls,
            gap_fill,
            min_width: mm(0.1),
            min_gap_length: Coord::default(),
        }
    }

    fn length(lines: &[VariableWidthLine]) -> f64 {
        lines.iter().map(VariableWidthLine::length_mm).sum()
    }

    #[test]
    fn thin_parts_get_a_line_of_their_own_width() {
        // A 0.3 mm fin, too thin for the 0.42 mm outer wall, standing 5 mm
        // off a square.
        let corner = |x, y| Point2::from_mm(x, y).expect("in range");
        let shape = union(&[
            rectangle(10.0, 10.0)[0].contour.clone(),
            Polygon::new(vec![
                corner(4.85, 9.0),
                corner(5.15, 9.0),
                corner(5.15, 15.0),
                corner(4.85, 15.0),
            ]),
        ]);
        let mut with_thin = settings(2);
        with_thin.thin = thin(true, false);

        let plain = generate_walls(&shape, &settings(2));
        let walls = generate_walls(&shape, &with_thin);

        assert_eq!(plain.open_walls, []);
        assert_eq!(walls.loops, plain.loops);
        // The fin's line runs from the outer wall's bead to 0.15 mm short
        // of its tip.
        let lines: Vec<VariableWidthLine> = walls
            .open_walls
            .iter()
            .map(|wall| wall.line.clone())
            .collect();
        assert!(walls.open_walls.iter().all(|wall| wall.depth == 0));
        assert!((length(&lines) - 4.85).abs() < 0.3, "{}", length(&lines));
        for width in lines.iter().flat_map(|line| &line.widths) {
            assert!(width.to_mm() <= 0.31, "{width:?}");
        }
    }

    #[test]
    fn gaps_too_narrow_for_the_next_wall_are_filled() {
        // 1 mm leaves a 0.2 mm strip inside the outer wall: too narrow for
        // an inner wall.
        let strip = rectangle(1.0, 10.0);
        let mut with_gaps = settings(3);
        with_gaps.thin = thin(false, true);

        let plain = generate_walls(&strip, &settings(3));
        let walls = generate_walls(&strip, &with_gaps);

        assert_eq!(plain.gap_fill, []);
        assert_ne!(plain.infill_area, []);
        // The gap is filled instead of left for infill.
        assert_eq!(walls.infill_area, []);
        assert_eq!(walls.gap_fill.len(), 1);
        let line = &walls.gap_fill[0];
        assert!((line.length_mm() - 9.0).abs() < 0.3, "{}", line.length_mm());
        let gap = 1.0 - 0.42 - settings(3).outer.spacing().to_mm();
        for width in &line.widths {
            assert!((width.to_mm() - gap).abs() < 0.02, "{width:?}");
        }
    }

    #[test]
    fn area_tells_whether_shrinking_lost_anything() {
        let square = rectangle(10.0, 10.0);
        let mut holed = rectangle(10.0, 10.0);
        let corner = |x, y| Point2::from_mm(x, y).expect("in range");
        holed[0].holes.push(Polygon::new(vec![
            corner(3.0, 3.0),
            corner(3.0, 7.0),
            corner(7.0, 7.0),
            corner(7.0, 3.0),
        ]));
        let strip = rectangle(0.5, 10.0);
        let check = |regions: &[ExPolygon], by: f64| {
            kept_everything(regions, &inset(regions, mm(by)), mm(by), mm(0.1))
        };

        assert!(check(&square, 1.0));
        assert!(check(&holed, 1.0));
        // Shrinking a 0.5 mm strip by 0.3 mm loses all of it.
        assert!(!check(&strip, 0.3));
        // A square standing for what is left after losing a 1 mm bump.
        assert!(!kept_everything(
            &square,
            &inset(&rectangle(10.0, 9.0), mm(1.0)),
            mm(1.0),
            mm(0.1)
        ));
    }

    #[test]
    fn no_walls_leaves_the_whole_area_for_infill() {
        let square = rectangle(5.0, 5.0);

        let walls = generate_walls(&square, &settings(0));

        assert_eq!(walls.loops, Vec::<WallLoop>::new());
        assert_eq!(walls.infill_area, square);
    }

    #[test]
    fn only_exposed_gap_fill_is_kept() {
        let line = |x: f64| VariableWidthLine {
            points: vec![
                Point2::from_mm(x, 0.0).expect("in range"),
                Point2::from_mm(x, 1.0).expect("in range"),
                Point2::from_mm(x, 2.0).expect("in range"),
            ],
            widths: vec![mm(0.2); 3],
        };
        let layer = || Walls {
            gap_fill: vec![line(1.0), line(5.0)],
            ..Walls::default()
        };
        let mut walls = vec![layer(), layer(), layer()];
        let top = LayerSurfaces {
            top: rectangle(3.0, 3.0),
            ..LayerSurfaces::default()
        };

        keep_exposed_gap_fill(&mut walls, &[vec![LayerSurfaces::default()], vec![top]]);

        assert_eq!(walls[0].gap_fill, []);
        assert_eq!(walls[1].gap_fill, [line(1.0)]);
        // No surfaces given for the last layer.
        assert_eq!(walls[2].gap_fill, []);
    }
}
