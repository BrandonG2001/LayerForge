//! Closed 2D polygons, polygons with holes, and boolean operations on them.
//!
//! Boolean operations run on the `clipper2-rust` engine (a pure-Rust port of
//! Clipper2) in the same integer nanometre units as [`Coord`], so no
//! rounding happens between LayerForge and the clipper.

use clipper2_rust::{
    ClipType, Clipper64, ClipperOffset, EndType, FillRule, JoinType, Path64, Paths64, Point64,
    PolyTree64, boolean_op_tree_64, poly_tree_to_faces64,
};
use rayon::prelude::*;

use crate::{Coord, Point2};

/// Square nanometres per square millimetre.
const UNITS2_PER_MM2: f64 = 1e12;

/// A closed polygon: the last point connects back to the first.
///
/// Outer boundaries run counter-clockwise (seen from above, +Z) and holes
/// clockwise, so the signed area of a hole is negative.
#[derive(Debug, Clone, Default, PartialEq, Eq)]
pub struct Polygon {
    points: Vec<Point2>,
}

impl Polygon {
    /// Wrap a list of points as a closed polygon.
    ///
    /// # Arguments
    ///
    /// * `points` - Vertices in order; the closing edge is implied.
    ///
    /// # Returns
    ///
    /// The polygon.
    #[must_use]
    pub fn new(points: Vec<Point2>) -> Self {
        Self { points }
    }

    /// The vertices in order.
    #[must_use]
    pub fn points(&self) -> &[Point2] {
        &self.points
    }

    /// Take the vertices out of the polygon, without copying them.
    #[must_use]
    pub fn into_points(self) -> Vec<Point2> {
        self.points
    }

    /// Length of the closed outline in mm, closing edge included.
    ///
    /// # Examples
    ///
    /// ```
    /// use layerforge_core::{Point2, Polygon};
    ///
    /// let square = Polygon::new(vec![
    ///     Point2::from_mm(0.0, 0.0)?,
    ///     Point2::from_mm(2.0, 0.0)?,
    ///     Point2::from_mm(2.0, 2.0)?,
    ///     Point2::from_mm(0.0, 2.0)?,
    /// ]);
    /// assert_eq!(square.length_mm(), 8.0);
    /// # Ok::<(), layerforge_core::CoreError>(())
    /// ```
    #[must_use]
    pub fn length_mm(&self) -> f64 {
        let Some(last) = self.points.last() else {
            return 0.0;
        };
        // Pair each point with the one before it; the first point pairs
        // with the last, which is the closing edge.
        std::iter::once(last)
            .chain(&self.points)
            .zip(&self.points)
            .map(|(from, to)| (to.x.to_mm() - from.x.to_mm()).hypot(to.y.to_mm() - from.y.to_mm()))
            .sum()
    }

    /// Signed area in mm^2: positive when counter-clockwise.
    ///
    /// # Examples
    ///
    /// ```
    /// use layerforge_core::{Point2, Polygon};
    ///
    /// let square = Polygon::new(vec![
    ///     Point2::from_mm(0.0, 0.0)?,
    ///     Point2::from_mm(2.0, 0.0)?,
    ///     Point2::from_mm(2.0, 2.0)?,
    ///     Point2::from_mm(0.0, 2.0)?,
    /// ]);
    /// assert_eq!(square.signed_area_mm2(), 4.0);
    /// # Ok::<(), layerforge_core::CoreError>(())
    /// ```
    #[must_use]
    pub fn signed_area_mm2(&self) -> f64 {
        // Shoelace formula in i128: products of nanometre coordinates
        // overflow i64 for large parts.
        let twice_area: i128 = self
            .points
            .iter()
            .zip(self.points.iter().cycle().skip(1))
            .map(|(a, b)| {
                i128::from(a.x.units()) * i128::from(b.y.units())
                    - i128::from(b.x.units()) * i128::from(a.y.units())
            })
            .sum();
        #[allow(clippy::cast_precision_loss)] // area in mm^2 needs no more than f64 precision
        let area = twice_area as f64 / (2.0 * UNITS2_PER_MM2);
        area
    }

    /// Whether `point` lies inside the polygon, whichever way it runs.
    ///
    /// Counts the edges a ray from the point towards +X crosses: an odd
    /// number means inside. An edge counts its lower end and not its upper
    /// one, so a ray through a corner counts once. Points on the outline
    /// may come out either way.
    ///
    /// # Examples
    ///
    /// ```
    /// use layerforge_core::{Point2, Polygon};
    ///
    /// let square = Polygon::new(vec![
    ///     Point2::from_mm(0.0, 0.0)?,
    ///     Point2::from_mm(2.0, 0.0)?,
    ///     Point2::from_mm(2.0, 2.0)?,
    ///     Point2::from_mm(0.0, 2.0)?,
    /// ]);
    /// assert!(square.contains(Point2::from_mm(1.0, 1.0)?));
    /// assert!(!square.contains(Point2::from_mm(3.0, 1.0)?));
    /// # Ok::<(), layerforge_core::CoreError>(())
    /// ```
    #[must_use]
    pub fn contains(&self, point: Point2) -> bool {
        let (x, y) = (i128::from(point.x.units()), i128::from(point.y.units()));
        self.points
            .iter()
            .zip(self.points.iter().cycle().skip(1))
            .fold(false, |inside, (a, b)| {
                let (ax, ay) = (i128::from(a.x.units()), i128::from(a.y.units()));
                let (bx, by) = (i128::from(b.x.units()), i128::from(b.y.units()));
                if (ay > y) == (by > y) {
                    return inside;
                }
                // The crossing is right of the point when
                // ax + (y - ay) (bx - ax) / (by - ay) > x; multiplying out
                // the division keeps it exact, flipping for a downward edge.
                let side = (x - ax) * (by - ay) - (y - ay) * (bx - ax);
                inside ^ if by > ay { side < 0 } else { side > 0 }
            })
    }

    /// A copy with every point removed that the outline can do without:
    /// no part of it moves by more than `tolerance`. Uses the
    /// Douglas-Peucker method (Douglas and Peucker, 1973), started from two
    /// far-apart points so the closed outline splits into two chains.
    ///
    /// # Arguments
    ///
    /// * `tolerance` - Largest distance the outline may move. Zero or less
    ///   keeps every point.
    ///
    /// # Returns
    ///
    /// The simplified polygon. A sliver narrower than `tolerance` can come
    /// back with fewer than three points.
    ///
    /// # Examples
    ///
    /// ```
    /// use layerforge_core::{Coord, Point2, Polygon};
    ///
    /// // A square with an extra point in the middle of each side.
    /// let corners = [(0.0, 0.0), (1.0, 0.0), (2.0, 0.0), (2.0, 1.0), (2.0, 2.0),
    ///     (1.0, 2.0), (0.0, 2.0), (0.0, 1.0)];
    /// let square = Polygon::new(
    ///     corners.iter().map(|&(x, y)| Point2::from_mm(x, y)).collect::<Result<_, _>>()?,
    /// );
    ///
    /// let simple = square.simplified(Coord::from_mm(0.01)?);
    ///
    /// assert_eq!(simple.points().len(), 4);
    /// assert_eq!(simple.signed_area_mm2(), 4.0);
    /// # Ok::<(), layerforge_core::CoreError>(())
    /// ```
    #[must_use]
    pub fn simplified(&self, tolerance: Coord) -> Self {
        let count = self.points.len();
        if count < 4 || tolerance.units() <= 0 {
            return self.clone();
        }
        // Indices past the end wrap round, so the second chain can run from
        // the far point back to the first.
        let point = |index: usize| self.points[index % count];
        #[allow(clippy::cast_precision_loss)] // compared, not stored
        let tolerance_squared = (tolerance.units() as f64).powi(2);
        let far = (1..count)
            .max_by(|&a, &b| {
                segment_distance_squared(point(a), point(0), point(0))
                    .total_cmp(&segment_distance_squared(point(b), point(0), point(0)))
            })
            .unwrap_or(0);
        let mut keep = vec![false; count];
        keep[0] = true;
        keep[far] = true;
        // An explicit stack instead of recursion, so long chains cannot
        // overflow the call stack.
        let mut pending = vec![(0, far), (far, count)];
        while let Some((from, to)) = pending.pop() {
            let (start, end) = (point(from), point(to));
            let farthest = (from + 1..to)
                .map(|index| (index, segment_distance_squared(point(index), start, end)))
                .max_by(|a, b| a.1.total_cmp(&b.1));
            if let Some((index, distance_squared)) = farthest {
                if distance_squared > tolerance_squared {
                    keep[index % count] = true;
                    pending.push((from, index));
                    pending.push((index, to));
                }
            }
        }
        Self::new(
            self.points
                .iter()
                .zip(&keep)
                .filter(|&(_, &kept)| kept)
                .map(|(point, _)| *point)
                .collect(),
        )
    }

    fn to_path(&self) -> Path64 {
        self.points
            .iter()
            .map(|point| Point64::new(point.x.units(), point.y.units()))
            .collect()
    }

    fn from_path(path: &Path64) -> Self {
        Self::new(
            path.iter()
                .map(|point| Point2::new(Coord::from_units(point.x), Coord::from_units(point.y)))
                .collect(),
        )
    }
}

/// A region of one layer: an outer boundary with zero or more holes.
#[derive(Debug, Clone, Default, PartialEq, Eq)]
pub struct ExPolygon {
    /// Outer boundary, counter-clockwise.
    pub contour: Polygon,
    /// Holes, clockwise, each inside the contour.
    pub holes: Vec<Polygon>,
}

impl ExPolygon {
    /// Enclosed area in mm^2: the contour's area minus its holes'.
    #[must_use]
    pub fn area_mm2(&self) -> f64 {
        self.contour.signed_area_mm2()
            + self.holes.iter().map(Polygon::signed_area_mm2).sum::<f64>()
    }

    /// Whether `point` lies inside the region: inside the contour and
    /// outside every hole.
    ///
    /// # Arguments
    ///
    /// * `point` - The point to test.
    ///
    /// # Returns
    ///
    /// `true` if the point is in the region's material.
    ///
    /// # Examples
    ///
    /// ```
    /// use layerforge_core::{ExPolygon, Point2, Polygon};
    ///
    /// // Corners anticlockwise, or clockwise for a hole.
    /// let square = |low: f64, high: f64, clockwise: bool| {
    ///     let mut corners = vec![
    ///         Point2::from_mm(low, low).expect("in range"),
    ///         Point2::from_mm(high, low).expect("in range"),
    ///         Point2::from_mm(high, high).expect("in range"),
    ///         Point2::from_mm(low, high).expect("in range"),
    ///     ];
    ///     if clockwise {
    ///         corners.reverse();
    ///     }
    ///     Polygon::new(corners)
    /// };
    /// // A frame: a 10 mm square with a 6 mm hole.
    /// let frame = ExPolygon {
    ///     contour: square(0.0, 10.0, false),
    ///     holes: vec![square(2.0, 8.0, true)],
    /// };
    ///
    /// assert!(frame.contains(Point2::from_mm(1.0, 5.0)?));
    /// assert!(!frame.contains(Point2::from_mm(5.0, 5.0)?));
    /// # Ok::<(), layerforge_core::CoreError>(())
    /// ```
    #[must_use]
    pub fn contains(&self, point: Point2) -> bool {
        self.contour.contains(point) && !self.holes.iter().any(|hole| hole.contains(point))
    }
}

/// Merge closed loops into regions using the non-zero winding rule: a point
/// is inside if the loops around it wind a net non-zero number of times.
///
/// This resolves overlapping shells and self-intersecting loops into clean
/// regions, so it is how slicing repairs meshes that intersect themselves.
///
/// # Arguments
///
/// * `loops` - Closed loops, outer boundaries counter-clockwise and holes
///   clockwise.
///
/// # Returns
///
/// Non-overlapping regions with counter-clockwise contours and clockwise
/// holes. An island inside a hole is its own region.
#[must_use]
pub fn union(loops: &[Polygon]) -> Vec<ExPolygon> {
    boolean(ClipType::Union, &paths(loops), &Paths64::new())
}

/// Subtract `clip` from `subject`.
///
/// # Arguments
///
/// * `subject` - Regions to keep.
/// * `clip` - Regions to remove.
///
/// # Returns
///
/// What remains of `subject`, as non-overlapping regions.
#[must_use]
pub fn difference(subject: &[ExPolygon], clip: &[ExPolygon]) -> Vec<ExPolygon> {
    if clip.is_empty() {
        return subject.to_vec();
    }
    boolean(
        ClipType::Difference,
        &expolygon_paths(subject),
        &expolygon_paths(clip),
    )
}

/// Overlap of `subject` and `clip`.
///
/// # Arguments
///
/// * `subject` - First set of regions.
/// * `clip` - Second set of regions.
///
/// # Returns
///
/// The area inside both, as non-overlapping regions.
#[must_use]
pub fn intersection(subject: &[ExPolygon], clip: &[ExPolygon]) -> Vec<ExPolygon> {
    if subject.is_empty() || clip.is_empty() {
        return Vec::new();
    }
    boolean(
        ClipType::Intersection,
        &expolygon_paths(subject),
        &expolygon_paths(clip),
    )
}

/// Everything inside either of two sets of regions.
///
/// # Arguments
///
/// * `subject` - First set of regions.
/// * `clip` - Second set of regions.
///
/// # Returns
///
/// The area inside either, as non-overlapping regions.
///
/// # Examples
///
/// ```
/// use layerforge_core::{Point2, Polygon, union, union_regions};
///
/// let p = |x, y| Point2::from_mm(x, y).expect("in range");
/// let square = |x0: f64| union(&[Polygon::new(vec![
///     p(x0, 0.0), p(x0 + 2.0, 0.0), p(x0 + 2.0, 2.0), p(x0, 2.0),
/// ])]);
///
/// let both = union_regions(&square(0.0), &square(1.0));
///
/// assert_eq!(both.len(), 1);
/// assert!((both[0].area_mm2() - 6.0).abs() < 1e-9);
/// ```
#[must_use]
pub fn union_regions(subject: &[ExPolygon], clip: &[ExPolygon]) -> Vec<ExPolygon> {
    boolean(
        ClipType::Union,
        &expolygon_paths(subject),
        &expolygon_paths(clip),
    )
}

/// The parts of open lines that lie inside some regions.
///
/// # Arguments
///
/// * `lines` - Open polylines, each a list of points in order.
/// * `regions` - Where the lines may go.
///
/// # Returns
///
/// The pieces of the lines inside the regions, each in the direction of
/// the line it came from. A line that leaves and comes back gives several
/// pieces.
///
/// # Examples
///
/// ```
/// use layerforge_core::{Point2, Polygon, clip_polylines, union};
///
/// let point = |x, y| Point2::from_mm(x, y).expect("in range");
/// let square = union(&[Polygon::new(vec![
///     point(0.0, 0.0), point(10.0, 0.0), point(10.0, 10.0), point(0.0, 10.0),
/// ])]);
///
/// let pieces = clip_polylines(&[vec![point(-5.0, 5.0), point(15.0, 5.0)]], &square);
///
/// assert_eq!(pieces.len(), 1);
/// assert_eq!(pieces[0].len(), 2);
/// assert_eq!(pieces[0][0].x.to_mm().min(pieces[0][1].x.to_mm()), 0.0);
/// ```
#[must_use]
pub fn clip_polylines(lines: &[Vec<Point2>], regions: &[ExPolygon]) -> Vec<Vec<Point2>> {
    if lines.is_empty() || regions.is_empty() {
        return Vec::new();
    }
    let open: Paths64 = lines
        .iter()
        .map(|line| {
            line.iter()
                .map(|point| Point64::new(point.x.units(), point.y.units()))
                .collect()
        })
        .collect();
    let mut clipper = Clipper64::new();
    clipper.add_open_subject(&open);
    clipper.add_clip(&expolygon_paths(regions));
    // Open subjects come back in the open solution; nothing is closed.
    let mut closed = Paths64::new();
    let mut pieces = Paths64::new();
    clipper.execute(
        ClipType::Intersection,
        FillRule::NonZero,
        &mut closed,
        Some(&mut pieces),
    );
    pieces
        .iter()
        .map(|piece| {
            piece
                .iter()
                .map(|point| Point2::new(Coord::from_units(point.x), Coord::from_units(point.y)))
                .collect()
        })
        .collect()
}

/// How corners are joined when [`offset`] moves an outline.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum OffsetJoin {
    /// Sharp corners, cut off where the point would reach more than twice
    /// the offset distance away.
    Miter,
    /// Rounded corners, keeping within 0.5 um of a true arc.
    Round,
}

/// Grow (positive `delta`) or shrink (negative `delta`) regions: every
/// outline moves outwards by `delta` and every hole shrinks by it.
///
/// Shrinking drops parts narrower than twice the distance; growing merges
/// regions that come within twice the distance of each other.
///
/// # Arguments
///
/// * `regions` - Regions to offset.
/// * `delta` - Distance to move each outline; negative shrinks.
/// * `join` - Corner style.
///
/// # Returns
///
/// The offset regions, non-overlapping.
///
/// # Examples
///
/// ```
/// use layerforge_core::{Coord, OffsetJoin, Point2, Polygon, offset, union};
///
/// let p = |x, y| Point2::from_mm(x, y).expect("in range");
/// let square = union(&[Polygon::new(vec![p(0.0, 0.0), p(4.0, 0.0), p(4.0, 4.0), p(0.0, 4.0)])]);
/// let inset = offset(&square, Coord::from_mm(-1.0)?, OffsetJoin::Miter);
/// assert!((inset[0].area_mm2() - 4.0).abs() < 1e-9);
/// # Ok::<(), layerforge_core::CoreError>(())
/// ```
#[must_use]
pub fn offset(regions: &[ExPolygon], delta: Coord, join: OffsetJoin) -> Vec<ExPolygon> {
    if regions.is_empty() {
        return Vec::new();
    }
    let (join_type, arc_tolerance) = match join {
        OffsetJoin::Miter => (JoinType::Miter, 0.0),
        OffsetJoin::Round => (JoinType::Round, ARC_TOLERANCE_UNITS),
    };
    let mut offsetter = ClipperOffset::new(MITER_LIMIT, arc_tolerance, false, false);
    offsetter.add_paths(&expolygon_paths(regions), join_type, EndType::Polygon);
    #[allow(clippy::cast_precision_loss)] // offsets are far below 2^52 nm
    let distance = delta.units() as f64;
    let mut tree = PolyTree64::new();
    offsetter.execute_tree(distance, &mut tree);
    faces(&tree)
}

/// Miter corners reach at most this many offset distances from the outline.
const MITER_LIMIT: f64 = 2.0;
/// Largest gap between a rounded corner and a true arc, in nanometres.
const ARC_TOLERANCE_UNITS: f64 = 500.0;

/// [`union`] for many independent loop sets at once, such as every layer of
/// a model, in parallel.
///
/// # Arguments
///
/// * `layers` - One set of loops per layer.
///
/// # Returns
///
/// The regions of each layer, in the same order.
#[must_use]
pub fn union_each(layers: &[Vec<Polygon>]) -> Vec<Vec<ExPolygon>> {
    layers.par_iter().map(|loops| union(loops)).collect()
}

fn paths(polygons: &[Polygon]) -> Paths64 {
    polygons.iter().map(Polygon::to_path).collect()
}

fn expolygon_paths(regions: &[ExPolygon]) -> Paths64 {
    regions
        .iter()
        .flat_map(|region| std::iter::once(&region.contour).chain(&region.holes))
        .map(Polygon::to_path)
        .collect()
}

fn boolean(clip_type: ClipType, subject: &Paths64, clip: &Paths64) -> Vec<ExPolygon> {
    let mut tree = PolyTree64::new();
    boolean_op_tree_64(clip_type, FillRule::NonZero, subject, clip, &mut tree);
    faces(&tree)
}

/// Squared distance in square nanometres from `point` to the segment from
/// `start` to `end`.
fn segment_distance_squared(point: Point2, start: Point2, end: Point2) -> f64 {
    // i128 keeps products of nanometre coordinates exact.
    let delta = |from: Point2, to: Point2| {
        (
            i128::from(to.x.units()) - i128::from(from.x.units()),
            i128::from(to.y.units()) - i128::from(from.y.units()),
        )
    };
    let (along_x, along_y) = delta(start, end);
    let (offset_x, offset_y) = delta(start, point);
    let length_squared = along_x * along_x + along_y * along_y;
    let projection = offset_x * along_x + offset_y * along_y;
    #[allow(clippy::cast_precision_loss)] // compared, not stored
    let squared = if length_squared == 0 || projection <= 0 {
        (offset_x * offset_x + offset_y * offset_y) as f64
    } else if projection >= length_squared {
        let (past_x, past_y) = delta(end, point);
        (past_x * past_x + past_y * past_y) as f64
    } else {
        // Beside the segment: the cross product over the length.
        let cross = (along_x * offset_y - along_y * offset_x) as f64;
        cross * cross / length_squared as f64
    };
    squared
}

/// Regions of a clipper result tree.
fn faces(tree: &PolyTree64) -> Vec<ExPolygon> {
    poly_tree_to_faces64(tree)
        .iter()
        .map(|face| ExPolygon {
            contour: Polygon::from_path(&face.outer),
            holes: face.holes.iter().map(Polygon::from_path).collect(),
        })
        .collect()
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Axis-aligned square from `(x, y)` with side `size` mm, counter-clockwise
    /// unless `clockwise`.
    fn square(x: f64, y: f64, size: f64, clockwise: bool) -> Polygon {
        let mut points: Vec<Point2> = [(0.0, 0.0), (1.0, 0.0), (1.0, 1.0), (0.0, 1.0)]
            .iter()
            .map(|(u, v)| Point2::from_mm(x + u * size, y + v * size).expect("in range"))
            .collect();
        if clockwise {
            points.reverse();
        }
        Polygon::new(points)
    }

    #[test]
    fn signed_area_follows_orientation() {
        assert!((square(0.0, 0.0, 3.0, false).signed_area_mm2() - 9.0).abs() < 1e-12);
        assert!((square(0.0, 0.0, 3.0, true).signed_area_mm2() + 9.0).abs() < 1e-12);
        assert_eq!(Polygon::default().signed_area_mm2(), 0.0);
    }

    #[test]
    fn signed_area_does_not_overflow_on_large_parts() {
        // 1 m squares: 1e9 nm sides, so coordinate products reach 1e18.
        let big = square(-500.0, -500.0, 1000.0, false);

        assert!((big.signed_area_mm2() - 1e6).abs() < 1e-6);
    }

    #[test]
    fn union_merges_overlaps_and_keeps_holes() {
        let loops = [
            square(0.0, 0.0, 10.0, false),
            square(5.0, 0.0, 10.0, false),
            square(2.0, 2.0, 2.0, true),
        ];

        let regions = union(&loops);

        assert_eq!(regions.len(), 1);
        assert_eq!(regions[0].holes.len(), 1);
        assert!((regions[0].area_mm2() - (150.0 - 4.0)).abs() < 1e-9);
        assert!(regions[0].contour.signed_area_mm2() > 0.0);
        assert!(regions[0].holes[0].signed_area_mm2() < 0.0);
    }

    #[test]
    fn union_keeps_island_inside_hole_separate() {
        let loops = [
            square(0.0, 0.0, 10.0, false),
            square(2.0, 2.0, 6.0, true),
            square(4.0, 4.0, 2.0, false),
        ];

        let mut areas: Vec<f64> = union(&loops).iter().map(ExPolygon::area_mm2).collect();
        areas.sort_by(f64::total_cmp);

        assert_eq!(areas.len(), 2);
        assert!((areas[0] - 4.0).abs() < 1e-9);
        assert!((areas[1] - 64.0).abs() < 1e-9);
    }

    #[test]
    fn union_resolves_self_intersection() {
        // A bow tie: two triangles meeting at (1, 1), each 1 mm^2.
        let bow_tie = Polygon::new(
            [(0.0, 0.0), (2.0, 2.0), (2.0, 0.0), (0.0, 2.0)]
                .iter()
                .map(|(x, y)| Point2::from_mm(*x, *y).expect("in range"))
                .collect(),
        );

        let regions = union(&[bow_tie]);

        assert_eq!(regions.len(), 2);
        let total: f64 = regions.iter().map(ExPolygon::area_mm2).sum();
        assert!((total - 2.0).abs() < 1e-9);
    }

    #[test]
    fn difference_cuts_a_hole() {
        let block = union(&[square(0.0, 0.0, 10.0, false)]);
        let cutter = union(&[square(3.0, 3.0, 2.0, false)]);

        let result = difference(&block, &cutter);

        assert_eq!(result.len(), 1);
        assert_eq!(result[0].holes.len(), 1);
        assert!((result[0].area_mm2() - 96.0).abs() < 1e-9);
        assert_eq!(difference(&block, &[]), block);
    }

    /// A circle of `count` points and radius `radius` mm round (50, 50).
    fn circle(count: usize, radius: f64) -> Polygon {
        #[allow(clippy::cast_precision_loss)]
        let points = (0..count).map(|index| {
            let angle = std::f64::consts::TAU * index as f64 / count as f64;
            Point2::from_mm(50.0 + radius * angle.cos(), 50.0 + radius * angle.sin())
                .expect("in range")
        });
        Polygon::new(points.collect())
    }

    #[test]
    fn simplified_outline_stays_within_tolerance() {
        let fine = circle(4000, 20.0);
        let tolerance = Coord::from_mm(0.012).expect("in range");

        let simple = fine.simplified(tolerance);

        // A chord of a 20 mm circle bulges 0.012 mm at about 1.4 mm long.
        assert!(simple.points().len() < 200, "{}", simple.points().len());
        assert!(simple.points().len() > 50);
        let worst = fine
            .points()
            .iter()
            .map(|&point| {
                let points = simple.points();
                (0..points.len())
                    .map(|index| {
                        let next = points[(index + 1) % points.len()];
                        segment_distance_squared(point, points[index], next).sqrt() / 1e6
                    })
                    .fold(f64::INFINITY, f64::min)
            })
            .fold(0.0, f64::max);
        assert!(worst <= 0.012 + 1e-9, "{worst}");
        // Chords cut inside a convex curve, losing at most about 2/3 of the
        // tolerance times the perimeter: 1.0 mm^2 here.
        let lost = fine.signed_area_mm2() - simple.signed_area_mm2();
        assert!((0.0..1.01).contains(&lost), "{lost}");
    }

    #[test]
    fn simplifying_keeps_small_or_untouched_polygons() {
        let triangle = circle(3, 5.0);
        let fine = circle(100, 5.0);

        assert_eq!(
            triangle.simplified(Coord::from_mm(1.0).expect("in range")),
            triangle
        );
        assert_eq!(fine.simplified(Coord::default()), fine);
        // Every point of a 100-gon is needed at a 1 nm tolerance.
        assert_eq!(fine.simplified(Coord::from_units(1)), fine);
    }

    #[test]
    fn union_each_keeps_layer_order() {
        let layers = vec![
            vec![square(0.0, 0.0, 1.0, false)],
            Vec::new(),
            vec![square(0.0, 0.0, 2.0, false)],
        ];

        let regions = union_each(&layers);

        let areas: Vec<f64> = regions
            .iter()
            .map(|layer| layer.iter().map(ExPolygon::area_mm2).sum())
            .collect();
        assert_eq!(areas, [1.0, 0.0, 4.0]);
    }

    fn mm(value: f64) -> Coord {
        Coord::from_mm(value).expect("in range")
    }

    #[test]
    fn intersection_keeps_the_overlap() {
        let a = union(&[square(0.0, 0.0, 10.0, false)]);
        let b = union(&[square(5.0, 5.0, 10.0, false)]);

        assert!((intersection(&a, &b)[0].area_mm2() - 25.0).abs() < 1e-9);
        assert_eq!(intersection(&a, &[]), Vec::new());
    }

    #[test]
    fn offset_grows_outlines_and_shrinks_holes() {
        let frame = union(&[square(0.0, 0.0, 10.0, false), square(3.0, 3.0, 4.0, true)]);

        let grown = offset(&frame, mm(1.0), OffsetJoin::Miter);

        // 12 x 12 outline around a 2 x 2 hole.
        assert_eq!(grown.len(), 1);
        assert!((grown[0].area_mm2() - (144.0 - 4.0)).abs() < 1e-6);
    }

    #[test]
    fn round_offset_rounds_corners() {
        let unit = union(&[square(0.0, 0.0, 2.0, false)]);

        let grown = offset(&unit, mm(1.0), OffsetJoin::Round);

        // 2 x 2 square, four 2 x 1 sides and four quarter circles.
        let expected = 4.0 + 8.0 + std::f64::consts::PI;
        let area = grown[0].area_mm2();
        // Chords lie inside the arcs, losing at most about 2/3 x perimeter x
        // tolerance.
        assert!(area < expected && expected - area < 5e-3, "{area}");
    }

    #[test]
    fn shrinking_removes_thin_parts() {
        let strip = union(&[Polygon::new(
            [(0.0, 0.0), (10.0, 0.0), (10.0, 0.5), (0.0, 0.5)]
                .iter()
                .map(|(x, y)| Point2::from_mm(*x, *y).expect("in range"))
                .collect(),
        )]);

        assert_eq!(offset(&strip, mm(-0.3), OffsetJoin::Miter), Vec::new());
        assert_eq!(offset(&[], mm(1.0), OffsetJoin::Round), Vec::new());
    }
}
