//! Infill: straight lines across the area inside the walls, sparse or
//! solid.
//!
//! Lines are found by turning the area so the lines run along X and
//! sweeping it with horizontal scanlines: each scanline crosses the
//! outline an even number of times, and the stretches between the first
//! and second crossing, the third and fourth, and so on are inside. The
//! segments are then turned back.

use std::f64::consts::FRAC_PI_2;
use std::str::FromStr;

use layerforge_core::{Coord, ExPolygon, LayerSurfaces, OffsetJoin, Point2, intersection, offset};
use rayon::prelude::*;

use crate::{Flow, PathError, Walls};

/// How lines are laid across an area.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub enum InfillPattern {
    /// Parallel lines, printed back and forth.
    #[default]
    Rectilinear,
    /// Two sets of parallel lines crossing at right angles on every layer.
    Grid,
    /// Parallel lines all printed in the same direction, each beside the
    /// last, so neighbouring lines shrink alike and top surfaces look even.
    Monotonic,
}

impl FromStr for InfillPattern {
    type Err = PathError;

    /// Parse a pattern by the name a project file uses for it.
    ///
    /// # Errors
    ///
    /// Returns [`PathError::UnknownInfillPattern`] for any name but
    /// `rectilinear`, `grid` and `monotonic`.
    ///
    /// # Examples
    ///
    /// ```
    /// use layerforge_path::InfillPattern;
    ///
    /// assert_eq!("monotonic".parse::<InfillPattern>()?, InfillPattern::Monotonic);
    /// assert!("gyroid".parse::<InfillPattern>().is_err());
    /// # Ok::<(), layerforge_path::PathError>(())
    /// ```
    fn from_str(name: &str) -> Result<Self, Self::Err> {
        match name.trim() {
            "rectilinear" => Ok(Self::Rectilinear),
            "grid" => Ok(Self::Grid),
            "monotonic" => Ok(Self::Monotonic),
            other => Err(PathError::UnknownInfillPattern {
                name: other.to_owned(),
            }),
        }
    }
}

/// What an infill line fills.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub enum InfillRole {
    /// Sparse infill inside the part.
    Sparse,
    /// Solid infill inside the top and bottom shells.
    InternalSolid,
    /// The underside of the first layer.
    Bottom,
    /// Solid infill printed over air or sparse infill.
    Bridge,
    /// The exposed top of the part.
    Top,
}

/// One open extrusion line.
#[derive(Debug, Clone, PartialEq)]
pub struct ExtrusionPath {
    /// The points the nozzle passes through, in printing order.
    pub points: Vec<Point2>,
    /// The bead laid along the path.
    pub flow: Flow,
    /// What the path fills.
    pub role: InfillRole,
}

impl ExtrusionPath {
    /// Length of the path in mm.
    #[must_use]
    pub fn length_mm(&self) -> f64 {
        self.points
            .windows(2)
            .map(|pair| {
                let (dx, dy) = (
                    pair[1].x.to_mm() - pair[0].x.to_mm(),
                    pair[1].y.to_mm() - pair[0].y.to_mm(),
                );
                (dx * dx + dy * dy).sqrt()
            })
            .sum()
    }
}

/// How to fill one kind of surface.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct InfillSettings {
    /// How the lines are laid.
    pub pattern: InfillPattern,
    /// Fraction of the area covered, from 0 (no infill) to 1 (solid).
    /// Values above 1 count as 1.
    pub density: f64,
    /// Direction of the lines in degrees, anticlockwise from +X.
    pub angle_deg: f64,
    /// Turn the lines by 90 degrees on every other layer.
    pub alternate: bool,
    /// The bead laid along each line.
    pub flow: Flow,
    /// How far the lines reach into the innermost wall, as a fraction of
    /// their width, so infill and walls bond.
    pub wall_overlap: f64,
}

/// Infill settings for every kind of surface in a region.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SurfaceFill {
    /// For sparse surfaces.
    pub sparse: InfillSettings,
    /// For solid surfaces inside the shells, and for bridges.
    pub internal_solid: InfillSettings,
    /// For the bottom surface on the bed.
    pub bottom: InfillSettings,
    /// For exposed top surfaces.
    pub top: InfillSettings,
}

/// Fill an area with lines.
///
/// Sparse fills (density below 1) keep their lines on one grid on every
/// layer, so the lines of neighbouring layers stack. Solid fills fit their
/// lines to each island instead, with the first and last line on its edges,
/// so no gap is left beside the walls; their lines may then sit slightly
/// closer than the flow's spacing.
///
/// # Arguments
///
/// * `area` - Where the lines' centres may go.
/// * `settings` - Pattern, density, direction and flow.
/// * `layer_index` - The layer, counted from 0, for alternating
///   directions.
/// * `role` - What the lines fill.
///
/// # Returns
///
/// The lines in printing order.
///
/// # Examples
///
/// ```
/// use layerforge_core::{Coord, Point2, Polygon, union};
/// use layerforge_path::{Flow, InfillPattern, InfillRole, InfillSettings, fill_lines};
///
/// let mm = |value| Coord::from_mm(value).expect("in range");
/// let corner = |x, y| Point2::from_mm(x, y).expect("in range");
/// let square = union(&[Polygon::new(vec![
///     corner(0.0, 0.0), corner(10.0, 0.0), corner(10.0, 10.0), corner(0.0, 10.0),
/// ])]);
/// let settings = InfillSettings {
///     pattern: InfillPattern::Monotonic,
///     density: 1.0,
///     angle_deg: 0.0,
///     alternate: false,
///     flow: Flow::new(mm(0.5), mm(0.2))?,
///     wall_overlap: 0.0,
/// };
///
/// let lines = fill_lines(&square, &settings, 0, InfillRole::Top);
///
/// // Lines at most 0.457 mm apart span 10 mm in 22 gaps, so 23 lines.
/// assert_eq!(lines.len(), 23);
/// # Ok::<(), layerforge_path::PathError>(())
/// ```
#[must_use]
pub fn fill_lines(
    area: &[ExPolygon],
    settings: &InfillSettings,
    layer_index: usize,
    role: InfillRole,
) -> Vec<ExtrusionPath> {
    if settings.density <= 0.0 || area.is_empty() {
        return Vec::new();
    }
    let solid = settings.density >= 1.0;
    let turn = if settings.alternate && layer_index % 2 == 1 {
        FRAC_PI_2
    } else {
        0.0
    };
    let angle = settings.angle_deg.to_radians() + turn;
    // Grids lay two sets of lines, each half as dense.
    let (angles, sets): (&[f64], f64) = match settings.pattern {
        InfillPattern::Rectilinear | InfillPattern::Monotonic => (&[angle], 1.0),
        InfillPattern::Grid => (&[angle, angle + FRAC_PI_2], 2.0),
    };
    #[allow(clippy::cast_possible_truncation, clippy::cast_precision_loss)]
    let spacing = ((settings.flow.spacing().units() as f64 * sets / settings.density.min(1.0))
        .round() as i64)
        .max(1);
    let monotonic = settings.pattern == InfillPattern::Monotonic;
    angles
        .iter()
        .flat_map(|&angle| {
            let frame = Frame::new(angle);
            let rows = scan_rows(area, &frame, spacing, solid);
            order_rows(&rows, &frame, monotonic, settings.flow, role)
        })
        .collect()
}

/// Fill the surfaces of one layer.
///
/// Each surface is clipped to the area inside the walls, grown into the
/// innermost wall by its settings' overlap, and filled with its own
/// settings. Overhangs are not filled separately: they are part of the
/// other surfaces.
///
/// # Arguments
///
/// * `infill_area` - The area inside the walls.
/// * `surfaces` - The surfaces of each setting region.
/// * `fills` - The infill settings of each region, in the same order.
/// * `layer_index` - The layer, counted from 0.
///
/// # Returns
///
/// The infill lines of the layer: sparse, then internal solid, bridge,
/// bottom and top.
#[must_use]
pub fn fill_surfaces(
    infill_area: &[ExPolygon],
    surfaces: &[LayerSurfaces],
    fills: &[SurfaceFill],
    layer_index: usize,
) -> Vec<ExtrusionPath> {
    if infill_area.is_empty() {
        return Vec::new();
    }
    let mut jobs: Vec<_> = surfaces
        .iter()
        .zip(fills)
        .flat_map(|(layer, fill)| surface_jobs(layer, fill))
        .filter(|(_, surface, _)| !surface.is_empty())
        .collect();
    // `sort_by_key` is stable, so regions keep their order within a role.
    jobs.sort_by_key(|(role, _, _)| *role);
    jobs.into_iter()
        .flat_map(|(role, surface, settings)| {
            // Line centres stay half a width inside the walls' inner edge,
            // less the overlap.
            let width = settings.flow.width().units();
            #[allow(clippy::cast_possible_truncation, clippy::cast_precision_loss)]
            let grow = (width as f64 * settings.wall_overlap).round() as i64 - width / 2;
            let reach = offset(infill_area, Coord::from_units(grow), OffsetJoin::Miter);
            let area = intersection(surface, &reach);
            fill_lines(&area, &settings, layer_index, role)
        })
        .collect()
}

/// Each surface of a region with its role and settings. Bridges use the
/// internal solid settings until they get their own.
fn surface_jobs<'a>(
    layer: &'a LayerSurfaces,
    fill: &SurfaceFill,
) -> [(InfillRole, &'a [ExPolygon], InfillSettings); 5] {
    [
        (InfillRole::Sparse, &layer.sparse, fill.sparse),
        (
            InfillRole::InternalSolid,
            &layer.internal_solid,
            fill.internal_solid,
        ),
        (InfillRole::Bridge, &layer.bridge, fill.internal_solid),
        (InfillRole::Bottom, &layer.bottom, fill.bottom),
        (InfillRole::Top, &layer.top, fill.top),
    ]
}

/// Fill the surfaces of every layer in parallel.
///
/// # Arguments
///
/// * `walls` - The walls of each layer, whose infill areas are filled.
/// * `surfaces` - The surfaces of each region on each layer,
///   `[layer][region]`.
/// * `fills` - The infill settings of each region on each layer,
///   `[layer][region]`.
///
/// # Returns
///
/// The infill lines of each layer, as [`fill_surfaces`] gives them. The
/// result stops at the shortest of the three inputs.
#[must_use]
pub fn generate_layer_infill(
    walls: &[Walls],
    surfaces: &[Vec<LayerSurfaces>],
    fills: &[Vec<SurfaceFill>],
) -> Vec<Vec<ExtrusionPath>> {
    walls
        .par_iter()
        .zip(surfaces)
        .zip(fills)
        .enumerate()
        .map(|(index, ((walls, surfaces), fills))| {
            fill_surfaces(&walls.infill_area, surfaces, fills, index)
        })
        .collect()
}

/// A frame turned so that lines at `angle` run along its X axis.
struct Frame {
    sin: f64,
    cos: f64,
}

impl Frame {
    fn new(angle: f64) -> Self {
        let (sin, cos) = angle.sin_cos();
        Self { sin, cos }
    }

    /// A point's position in the frame, in units.
    #[allow(clippy::cast_possible_truncation, clippy::cast_precision_loss)]
    fn turn(&self, point: Point2) -> (i64, i64) {
        let (x, y) = (point.x.units() as f64, point.y.units() as f64);
        (
            (x * self.cos + y * self.sin).round() as i64,
            (y * self.cos - x * self.sin).round() as i64,
        )
    }

    /// The point at a position in the frame.
    #[allow(clippy::cast_possible_truncation, clippy::cast_precision_loss)]
    fn turn_back(&self, x: i64, y: i64) -> Point2 {
        let (x, y) = (x as f64, y as f64);
        Point2::new(
            Coord::from_units((x * self.cos - y * self.sin).round() as i64),
            Coord::from_units((x * self.sin + y * self.cos).round() as i64),
        )
    }
}

/// One scanline: its Y in the frame and the stretches of it inside the
/// area, as `(start x, end x)` from left to right.
type Row = (i64, Vec<(i64, i64)>);

/// Sweep an area with scanlines in a frame.
///
/// Sparse fills use scanlines at multiples of `spacing`, the same on every
/// layer. Solid fills sweep each island on its own, fitting scanlines from
/// its lowest to its highest point no more than `spacing` apart.
fn scan_rows(area: &[ExPolygon], frame: &Frame, spacing: i64, solid: bool) -> Vec<Row> {
    // Every outline of every island, turned into the frame.
    let islands: Vec<Vec<Vec<(i64, i64)>>> = area
        .iter()
        .map(|island| {
            std::iter::once(&island.contour)
                .chain(&island.holes)
                .map(|polygon| {
                    polygon
                        .points()
                        .iter()
                        .map(|&point| frame.turn(point))
                        .collect()
                })
                .collect()
        })
        .collect();
    let y_range = |loops: &[Vec<(i64, i64)>]| {
        loops
            .iter()
            .flatten()
            .fold((i64::MAX, i64::MIN), |(low, high), &(_, y)| {
                (low.min(y), high.max(y))
            })
    };
    if solid {
        islands
            .iter()
            .flat_map(|loops| {
                let (low, high) = y_range(loops);
                scan(loops, &fitted_scanlines(low, high, spacing))
            })
            .collect()
    } else {
        let all: Vec<Vec<(i64, i64)>> = islands.into_iter().flatten().collect();
        let (low, high) = y_range(&all);
        // Multiples of `spacing` in [low, high]: the first is low rounded
        // up, by Euclidean division so negative positions round right.
        let first = -(-low).div_euclid(spacing);
        let last = high.div_euclid(spacing);
        let scanlines: Vec<i64> = (first..=last).map(|index| index * spacing).collect();
        scan(&all, &scanlines)
    }
}

/// Scanlines from `low` to `high` at most `spacing` apart, the first and
/// last one unit inside so that they still cross the outline.
fn fitted_scanlines(low: i64, high: i64, spacing: i64) -> Vec<i64> {
    let span = high - low;
    if span <= 2 {
        return vec![low + span / 2];
    }
    let inner = span - 2;
    // The number of gaps between scanlines, rounded up.
    let gaps = (inner + spacing - 1) / spacing;
    (0..=gaps)
        .map(|index| {
            let along = i128::from(inner) * i128::from(index) / i128::from(gaps);
            #[allow(clippy::cast_possible_truncation)] // At most `inner`.
            let along = along as i64;
            low + 1 + along
        })
        .collect()
}

/// The stretches of each scanline inside some closed loops.
///
/// Each edge counts as crossing the scanlines in `[lower y, upper y)`, so a
/// scanline through a vertex counts it once, and every scanline crosses
/// the loops an even number of times.
fn scan(loops: &[Vec<(i64, i64)>], scanlines: &[i64]) -> Vec<Row> {
    let mut crossings: Vec<(usize, i64)> = Vec::new();
    for points in loops {
        // Each point paired with the next, the last with the first.
        for (&start, &end) in points.iter().zip(points.iter().cycle().skip(1)) {
            if start.1 == end.1 {
                continue;
            }
            let (low, high) = if start.1 < end.1 {
                (start, end)
            } else {
                (end, start)
            };
            // `partition_point` is a binary search for the first scanline
            // at or above each end.
            let first = scanlines.partition_point(|&y| y < low.1);
            let stop = scanlines.partition_point(|&y| y < high.1);
            for (index, &y) in scanlines.iter().enumerate().take(stop).skip(first) {
                // Where the edge meets the scanline, exactly in i128.
                let along =
                    i128::from(y - low.1) * i128::from(high.0 - low.0) / i128::from(high.1 - low.1);
                #[allow(clippy::cast_possible_truncation)] // Between the ends.
                let x = low.0 + along as i64;
                crossings.push((index, x));
            }
        }
    }
    crossings.sort_unstable();
    crossings
        .chunk_by(|a, b| a.0 == b.0)
        .filter_map(|row| {
            let stretches: Vec<(i64, i64)> = row
                .chunks_exact(2)
                .filter(|pair| pair[1].1 > pair[0].1)
                .map(|pair| (pair[0].1, pair[1].1))
                .collect();
            (!stretches.is_empty()).then(|| (scanlines[row[0].0], stretches))
        })
        .collect()
}

/// Turn scanline stretches into paths in printing order: back and forth,
/// or all left to right when `monotonic`.
fn order_rows(
    rows: &[Row],
    frame: &Frame,
    monotonic: bool,
    flow: Flow,
    role: InfillRole,
) -> Vec<ExtrusionPath> {
    let mut paths = Vec::with_capacity(rows.iter().map(|(_, row)| row.len()).sum());
    for (index, (y, stretches)) in rows.iter().enumerate() {
        let backwards = !monotonic && index % 2 == 1;
        let line = |&(start, end): &(i64, i64)| {
            let (from, to) = if backwards {
                (end, start)
            } else {
                (start, end)
            };
            ExtrusionPath {
                points: vec![frame.turn_back(from, *y), frame.turn_back(to, *y)],
                flow,
                role,
            }
        };
        if backwards {
            paths.extend(stretches.iter().rev().map(line));
        } else {
            paths.extend(stretches.iter().map(line));
        }
    }
    paths
}

#[cfg(test)]
mod tests {
    use layerforge_core::{Polygon, union};

    use super::*;

    fn mm(value: f64) -> Coord {
        Coord::from_mm(value).expect("in range")
    }

    fn rectangle(x0: f64, y0: f64, x1: f64, y1: f64) -> Vec<ExPolygon> {
        let corner = |x, y| Point2::from_mm(x, y).expect("in range");
        union(&[Polygon::new(vec![
            corner(x0, y0),
            corner(x1, y0),
            corner(x1, y1),
            corner(x0, y1),
        ])])
    }

    fn settings(pattern: InfillPattern, density: f64, angle_deg: f64) -> InfillSettings {
        InfillSettings {
            pattern,
            density,
            angle_deg,
            alternate: false,
            flow: Flow::new(mm(0.45), mm(0.2)).expect("valid"),
            wall_overlap: 0.0,
        }
    }

    fn total_length(paths: &[ExtrusionPath]) -> f64 {
        paths.iter().map(ExtrusionPath::length_mm).sum()
    }

    /// Y of each horizontal line, sorted.
    fn line_heights(paths: &[ExtrusionPath]) -> Vec<f64> {
        let mut heights: Vec<f64> = paths
            .iter()
            .map(|path| {
                assert_eq!(path.points[0].y, path.points[1].y);
                path.points[0].y.to_mm()
            })
            .collect();
        heights.sort_by(f64::total_cmp);
        heights
    }

    #[test]
    fn solid_lines_cover_the_area_edge_to_edge() {
        let square = rectangle(0.0, 0.0, 10.0, 10.0);
        let solid = settings(InfillPattern::Monotonic, 1.0, 0.0);

        let lines = fill_lines(&square, &solid, 0, InfillRole::Top);

        let heights = line_heights(&lines);
        let spacing = solid.flow.spacing().to_mm();
        // First and last lines on the edges (one nanometre in), and no two
        // lines further apart than the spacing: the beads leave no gap.
        assert!(heights[0] < 1e-5 && heights[heights.len() - 1] > 10.0 - 1e-5);
        for pair in heights.windows(2) {
            assert!(pair[1] - pair[0] <= spacing + 1e-6);
            assert!(pair[1] - pair[0] > spacing * 0.95);
        }
        // Monotonic lines all run the same way, across the whole square.
        for line in &lines {
            assert!(line.points[0].x < line.points[1].x);
            assert!((line.length_mm() - 10.0).abs() < 1e-5);
        }
    }

    #[test]
    fn sparse_lines_follow_the_density_and_stack_between_layers() {
        let square = rectangle(0.0, 0.0, 20.0, 20.0);
        let sparse = settings(InfillPattern::Rectilinear, 0.2, 0.0);
        let shifted = rectangle(0.3, 0.3, 20.3, 20.3);

        let lines = fill_lines(&square, &sparse, 0, InfillRole::Sparse);
        let other = fill_lines(&shifted, &sparse, 2, InfillRole::Sparse);

        // Line spacing is the flow's spacing over the density.
        let pitch = sparse.flow.spacing().to_mm() / 0.2;
        let heights = line_heights(&lines);
        for pair in heights.windows(2) {
            assert!((pair[1] - pair[0] - pitch).abs() < 1e-5);
        }
        // Coverage matches the density within one line's worth.
        let covered = total_length(&lines) * sparse.flow.spacing().to_mm();
        assert!((covered / 400.0 - 0.2).abs() < 0.02);
        // Lines sit on the same grid on every layer.
        let other_heights = line_heights(&other);
        assert!(other_heights.iter().all(|height| {
            let steps = height / pitch;
            (steps - steps.round()).abs() < 1e-4
        }));
        // Back and forth: neighbouring lines run opposite ways.
        assert!(lines[0].points[0].x < lines[0].points[1].x);
        assert!(lines[1].points[0].x > lines[1].points[1].x);
    }

    #[test]
    fn lines_turn_with_the_angle_and_alternate() {
        let square = rectangle(0.0, 0.0, 10.0, 10.0);
        let mut diagonal = settings(InfillPattern::Rectilinear, 1.0, 45.0);
        diagonal.alternate = true;

        let even = fill_lines(&square, &diagonal, 0, InfillRole::InternalSolid);
        let odd = fill_lines(&square, &diagonal, 1, InfillRole::InternalSolid);

        let direction = |path: &ExtrusionPath| {
            let (dx, dy) = (
                path.points[1].x.to_mm() - path.points[0].x.to_mm(),
                path.points[1].y.to_mm() - path.points[0].y.to_mm(),
            );
            (dy / dx).abs()
        };
        let long = |path: &&ExtrusionPath| path.length_mm() > 1.0;
        assert!(
            even.iter()
                .filter(long)
                .all(|path| (direction(path) - 1.0).abs() < 1e-3)
        );
        // On odd layers the lines run at 135 degrees: still slope 1 in
        // size, but the other way.
        let signed = |path: &ExtrusionPath| {
            (path.points[1].x.units() - path.points[0].x.units()).signum()
                * (path.points[1].y.units() - path.points[0].y.units()).signum()
        };
        assert!(even.iter().filter(long).all(|path| signed(path) > 0));
        assert!(odd.iter().filter(long).all(|path| signed(path) < 0));
        // A solid diagonal fill of a square still covers its area.
        let covered = total_length(&even) * diagonal.flow.spacing().to_mm();
        assert!((covered - 100.0).abs() < 2.0);
    }

    #[test]
    fn grids_cross_and_holes_stay_empty() {
        let mut ring = rectangle(0.0, 0.0, 20.0, 20.0);
        let corner = |x, y| Point2::from_mm(x, y).expect("in range");
        ring[0].holes.push(Polygon::new(vec![
            corner(5.0, 5.0),
            corner(5.0, 15.0),
            corner(15.0, 15.0),
            corner(15.0, 5.0),
        ]));
        let grid = settings(InfillPattern::Grid, 0.3, 0.0);

        let lines = fill_lines(&ring, &grid, 0, InfillRole::Sparse);

        let horizontal = lines
            .iter()
            .filter(|path| path.points[0].y == path.points[1].y)
            .count();
        assert!(horizontal > 0 && horizontal < lines.len());
        // No line passes through the hole.
        let inside_hole = |point: &Point2| {
            let (x, y) = (point.x.to_mm(), point.y.to_mm());
            x > 5.0 + 1e-6 && x < 15.0 - 1e-6 && y > 5.0 + 1e-6 && y < 15.0 - 1e-6
        };
        for path in &lines {
            let middle = Point2::new(
                Coord::from_units((path.points[0].x.units() + path.points[1].x.units()) / 2),
                Coord::from_units((path.points[0].y.units() + path.points[1].y.units()) / 2),
            );
            assert!(!inside_hole(&middle));
        }
        // Each set is half as dense: the two sets cover the density.
        let covered = total_length(&lines) * grid.flow.spacing().to_mm();
        assert!((covered / 300.0 - 0.3).abs() < 0.03);
    }

    #[test]
    fn no_density_or_no_area_gives_no_lines() {
        let square = rectangle(0.0, 0.0, 10.0, 10.0);

        assert_eq!(
            fill_lines(
                &square,
                &settings(InfillPattern::Grid, 0.0, 0.0),
                0,
                InfillRole::Sparse
            ),
            Vec::<ExtrusionPath>::new()
        );
        assert_eq!(
            fill_lines(
                &[],
                &settings(InfillPattern::Grid, 0.5, 0.0),
                0,
                InfillRole::Sparse
            ),
            Vec::<ExtrusionPath>::new()
        );
    }

    #[test]
    fn surfaces_get_their_own_fills_and_reach_into_the_walls() {
        // Left half sparse, right half top, inside walls whose inner edge
        // is the 10 mm square.
        let infill_area = rectangle(0.0, 0.0, 10.0, 10.0);
        let surfaces = LayerSurfaces {
            sparse: rectangle(-1.0, -1.0, 5.0, 11.0),
            top: rectangle(5.0, -1.0, 11.0, 11.0),
            ..LayerSurfaces::default()
        };
        let mut top = settings(InfillPattern::Monotonic, 1.0, 0.0);
        top.wall_overlap = 0.25;
        let fill = SurfaceFill {
            sparse: settings(InfillPattern::Rectilinear, 0.2, 90.0),
            internal_solid: top,
            bottom: top,
            top,
        };

        let lines = fill_surfaces(&infill_area, &[surfaces], &[fill], 0);

        let first_top = lines
            .iter()
            .position(|path| path.role == InfillRole::Top)
            .expect("top lines");
        assert!(
            lines[..first_top]
                .iter()
                .all(|path| path.role == InfillRole::Sparse)
        );
        assert!(
            lines[first_top..]
                .iter()
                .all(|path| path.role == InfillRole::Top)
        );
        // Top lines run from x = 5 to the wall, whose inner edge they cross
        // by a quarter width less half a width: they end at 10 - 0.1125.
        let right = lines[first_top..]
            .iter()
            .flat_map(|path| &path.points)
            .map(|point| point.x.to_mm())
            .fold(f64::NEG_INFINITY, f64::max);
        assert!((right - (10.0 - 0.1125)).abs() < 1e-5);
    }

    #[test]
    fn patterns_parse_by_name() {
        assert_eq!("rectilinear".parse(), Ok(InfillPattern::Rectilinear));
        assert_eq!(" grid".parse(), Ok(InfillPattern::Grid));
        assert_eq!(
            "zig-zag".parse::<InfillPattern>(),
            Err(PathError::UnknownInfillPattern {
                name: "zig-zag".to_owned()
            })
        );
    }
}
