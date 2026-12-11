//! Overhanging walls: the stretches of a wall line over area the layer
//! below does not hold up, split off so they can be cooled harder.

use layerforge_core::{Coord, ExPolygon, Point2};

use crate::{Extrusion, Feature};

/// Halvings of a segment when finding where it crosses into unsupported
/// area: 2^-12 of the segment, well under a micrometre for most lines.
const CROSSING_STEPS: usize = 12;

/// The unsupported area of one layer, each region with its bounding box
/// so most points are ruled out without walking the outline.
pub(crate) struct Unsupported<'a> {
    regions: Vec<([i64; 4], &'a ExPolygon)>,
}

impl<'a> Unsupported<'a> {
    /// Index the regions of `area`.
    pub(crate) fn new(area: &'a [ExPolygon]) -> Self {
        let regions = area
            .iter()
            .map(|region| {
                let bounds = region.contour.points().iter().fold(
                    [i64::MAX, i64::MIN, i64::MAX, i64::MIN],
                    |[low_x, high_x, low_y, high_y], point| {
                        let (x, y) = (point.x.units(), point.y.units());
                        [low_x.min(x), high_x.max(x), low_y.min(y), high_y.max(y)]
                    },
                );
                (bounds, region)
            })
            .collect();
        Self { regions }
    }

    /// Whether there is no unsupported area at all.
    pub(crate) fn is_empty(&self) -> bool {
        self.regions.is_empty()
    }

    /// Whether `point` lies over unsupported area.
    fn holds(&self, point: Point2) -> bool {
        let (x, y) = (point.x.units(), point.y.units());
        self.regions
            .iter()
            .any(|&([low_x, high_x, low_y, high_y], region)| {
                (low_x..=high_x).contains(&x)
                    && (low_y..=high_y).contains(&y)
                    && region.contains(point)
            })
    }
}

/// One point of a line with everything that varies along it.
#[derive(Debug, Clone, Copy)]
struct Vertex {
    point: Point2,
    width: Coord,
    height: Coord,
    lowered: Coord,
}

impl Vertex {
    /// Point `index` of `line`.
    fn at(line: &Extrusion, index: usize) -> Self {
        Self {
            point: line.points[index],
            width: line.width_at(index),
            height: line.height_at(index),
            lowered: line.lowered_at(index),
        }
    }

    /// The point `share` of the way from point `index` of `line` to the
    /// next, everything changing evenly between them.
    fn between(line: &Extrusion, index: usize, share: f64) -> Self {
        let (from, to) = (Self::at(line, index), Self::at(line, index + 1));
        #[allow(clippy::cast_possible_truncation, clippy::cast_precision_loss)]
        let blend = |a: Coord, b: Coord| {
            Coord::from_units(a.units() + ((b.units() - a.units()) as f64 * share).round() as i64)
        };
        Self {
            point: Point2::new(
                blend(from.point.x, to.point.x),
                blend(from.point.y, to.point.y),
            ),
            width: blend(from.width, to.width),
            height: blend(from.height, to.height),
            lowered: blend(from.lowered, to.lowered),
        }
    }
}

/// Split a wall line where it passes into or out of unsupported area; the
/// pieces over it are marked [`Extrusion::overhang`]. Other lines, and
/// walls wholly held up, come back as they were.
///
/// A segment whose ends are both over unsupported area, or both not,
/// counts as wholly so; one whose ends differ is cut where it crosses.
///
/// # Arguments
///
/// * `line` - The line, in printing order.
/// * `unsupported` - The layer's unsupported area.
///
/// # Returns
///
/// The pieces, in printing order, each ending where the next starts.
pub(crate) fn split_overhangs(line: Extrusion, unsupported: &Unsupported) -> Vec<Extrusion> {
    if !matches!(line.feature, Feature::OuterWall | Feature::InnerWall) || line.points.len() < 2 {
        return vec![line];
    }
    let over: Vec<bool> = line
        .points
        .iter()
        .map(|&point| unsupported.holds(point))
        .collect();
    if !over.contains(&true) {
        return vec![line];
    }
    if !over.contains(&false) {
        return vec![Extrusion {
            overhang: true,
            ..line
        }];
    }
    let mut pieces = Vec::new();
    let mut piece = vec![Vertex::at(&line, 0)];
    for index in 0..line.points.len() - 1 {
        if over[index] != over[index + 1] {
            let cut = Vertex::between(&line, index, crossing(&line, index, unsupported));
            piece.push(cut);
            pieces.push(assemble(&line, &piece, over[index]));
            piece = vec![cut];
        }
        piece.push(Vertex::at(&line, index + 1));
    }
    let last = over[over.len() - 1];
    pieces.push(assemble(&line, &piece, last));
    pieces
}

/// How far along the segment from point `index` of `line` it crosses the
/// edge of the unsupported area, as a share of its length, found by
/// halving.
fn crossing(line: &Extrusion, index: usize, unsupported: &Unsupported) -> f64 {
    let start_over = unsupported.holds(line.points[index]);
    let (mut low, mut high) = (0.0, 1.0);
    for _ in 0..CROSSING_STEPS {
        let middle = f64::midpoint(low, high);
        if unsupported.holds(Vertex::between(line, index, middle).point) == start_over {
            low = middle;
        } else {
            high = middle;
        }
    }
    f64::midpoint(low, high)
}

/// A piece of `line` through `vertices`, keeping only what `line` itself
/// varies.
fn assemble(line: &Extrusion, vertices: &[Vertex], overhang: bool) -> Extrusion {
    // An attribute is listed per point only if the whole line lists it.
    let per_point = |listed: bool, value: fn(&Vertex) -> Coord| {
        if listed {
            vertices.iter().map(value).collect()
        } else {
            Vec::new()
        }
    };
    Extrusion {
        points: vertices.iter().map(|vertex| vertex.point).collect(),
        widths: per_point(!line.widths.is_empty(), |vertex| vertex.width),
        heights: per_point(!line.heights.is_empty(), |vertex| vertex.height),
        lowered: per_point(!line.lowered.is_empty(), |vertex| vertex.lowered),
        overhang,
        ..line.clone()
    }
}

#[cfg(test)]
mod tests {
    use layerforge_core::{Polygon, union};

    use super::*;

    fn mm(value: f64) -> Coord {
        Coord::from_mm(value).expect("in range")
    }

    fn at(x: f64, y: f64) -> Point2 {
        Point2::from_mm(x, y).expect("in range")
    }

    /// A wall along the X axis from 0 to 10 mm, its width growing.
    fn wall() -> Extrusion {
        Extrusion {
            points: vec![at(0.0, 0.0), at(4.0, 0.0), at(10.0, 0.0)],
            width: mm(0.4),
            widths: vec![mm(0.4), mm(0.4), mm(0.6)],
            height: mm(0.2),
            heights: Vec::new(),
            lowered: Vec::new(),
            feature: Feature::OuterWall,
            flow_ratio: 1.0,
            overhang: false,
        }
    }

    /// Unsupported area from x = 6 mm on.
    fn right_half() -> Vec<ExPolygon> {
        union(&[Polygon::new(vec![
            at(6.0, -1.0),
            at(20.0, -1.0),
            at(20.0, 1.0),
            at(6.0, 1.0),
        ])])
    }

    #[test]
    fn walls_are_cut_where_they_leave_the_support() {
        let area = right_half();
        let unsupported = Unsupported::new(&area);

        let pieces = split_overhangs(wall(), &unsupported);

        assert_eq!(pieces.len(), 2);
        assert!(!pieces[0].overhang && pieces[1].overhang);
        let cut = pieces[0].end();
        assert_eq!(cut, pieces[1].start());
        assert!((cut.x.to_mm() - 6.0).abs() < 0.01);
        // The width at the cut is a third of the way from 0.4 to 0.6 mm.
        let width = pieces[1].widths[0].to_mm();
        assert!((width - 0.4667).abs() < 0.001, "{width}");
        assert_eq!(pieces[0].heights, Vec::<Coord>::new());
    }

    #[test]
    fn held_up_walls_and_infill_stay_whole() {
        let area = right_half();
        let unsupported = Unsupported::new(&area);
        let mut short = wall();
        short.points.truncate(2);
        short.widths.truncate(2);
        let mut infill = wall();
        infill.feature = Feature::Sparse;

        assert_eq!(split_overhangs(short.clone(), &unsupported), [short]);
        assert_eq!(split_overhangs(infill.clone(), &unsupported), [infill]);
        assert!(Unsupported::new(&[]).is_empty());
    }
}
