//! Overhanging walls: the stretches of a wall line over area the layer
//! below does not hold up, split off by how far they hang out so they
//! can be cooled harder and printed slower.

use layerforge_core::{Coord, ExPolygon, Point2};

use crate::{Extrusion, Feature};

/// Halvings of a segment when finding where it crosses into a band: 2^-12
/// of the segment, well under a micrometre for most lines.
const CROSSING_STEPS: usize = 12;

/// Most cuts made in one segment, for a segment crossing several bands.
const MAX_CUTS: usize = 8;

/// Where a layer's walls hang out by more than `share` of their width.
///
/// A layer's bands are listed from the smallest share up; each lies
/// inside the ones before it.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct OverhangBand {
    /// Least share of a wall's width hanging past the layer below, from 0
    /// to 1.
    pub share: f64,
    /// The area where a wall's centre hangs out that much.
    pub area: Vec<ExPolygon>,
}

/// One band's regions, each with its bounding box so most points are
/// ruled out without walking the outline.
struct Indexed<'a> {
    share: f64,
    regions: Vec<([i64; 4], &'a ExPolygon)>,
}

impl Indexed<'_> {
    /// Whether `point` lies in the band.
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

/// A layer's overhang bands, ready to sort points into.
pub(crate) struct Bands<'a> {
    bands: Vec<Indexed<'a>>,
}

impl<'a> Bands<'a> {
    /// Index `bands`, smallest share first; empty bands are left out.
    pub(crate) fn new(bands: &'a [OverhangBand]) -> Self {
        let bands = bands
            .iter()
            .filter(|band| !band.area.is_empty())
            .map(|band| Indexed {
                share: band.share,
                regions: band
                    .area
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
                    .collect(),
            })
            .collect();
        Self { bands }
    }

    /// Whether no wall overhangs at all.
    pub(crate) fn is_empty(&self) -> bool {
        self.bands.is_empty()
    }

    /// The band `point` hangs out into furthest, if any.
    fn level(&self, point: Point2) -> Option<usize> {
        self.bands.iter().rposition(|band| band.holds(point))
    }

    /// The least share of a wall's width hanging out at `point`, if any.
    pub(crate) fn share_at(&self, point: Point2) -> Option<f64> {
        self.share(self.level(point))
    }

    /// The share of a level.
    fn share(&self, level: Option<usize>) -> Option<f64> {
        level.map(|index| self.bands[index].share)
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

/// Split a wall line wherever it passes from one overhang band into
/// another; each piece is marked with its band's share in
/// [`Extrusion::overhang`]. Other lines, and walls wholly in one band,
/// come back whole.
///
/// A segment whose ends lie in the same band counts as wholly in it; one
/// whose ends differ is cut where it crosses, once per band crossed.
///
/// # Arguments
///
/// * `line` - The line, in printing order.
/// * `bands` - The layer's overhang bands.
///
/// # Returns
///
/// The pieces, in printing order, each ending where the next starts.
pub(crate) fn split_overhangs(line: Extrusion, bands: &Bands) -> Vec<Extrusion> {
    if !matches!(line.feature, Feature::OuterWall | Feature::InnerWall) || line.points.len() < 2 {
        return vec![line];
    }
    let levels: Vec<Option<usize>> = line
        .points
        .iter()
        .map(|&point| bands.level(point))
        .collect();
    if levels.iter().all(|&level| level == levels[0]) {
        return vec![Extrusion {
            overhang: bands.share(levels[0]),
            ..line
        }];
    }
    let mut pieces = Vec::new();
    let mut piece = vec![Vertex::at(&line, 0)];
    let mut level = levels[0];
    for index in 0..line.points.len() - 1 {
        let mut from = 0.0;
        for _ in 0..MAX_CUTS {
            if level == levels[index + 1] {
                break;
            }
            let (cut, next) = crossing(&line, index, from, level, bands);
            let vertex = Vertex::between(&line, index, cut);
            piece.push(vertex);
            pieces.push(assemble(&line, &piece, bands.share(level)));
            piece = vec![vertex];
            (from, level) = (cut, next);
        }
        // Past the cuts allowed, the rest of the segment joins the band
        // its end is in.
        level = levels[index + 1];
        piece.push(Vertex::at(&line, index + 1));
    }
    pieces.push(assemble(&line, &piece, bands.share(level)));
    pieces.retain(|piece| piece.points.windows(2).any(|pair| pair[0] != pair[1]));
    pieces
}

/// Where the segment from point `index` of `line`, from `from` of the way
/// along it, first leaves band `level`, as a share of its length found by
/// halving, and the band it enters there.
fn crossing(
    line: &Extrusion,
    index: usize,
    from: f64,
    level: Option<usize>,
    bands: &Bands,
) -> (f64, Option<usize>) {
    let at = |share| bands.level(Vertex::between(line, index, share).point);
    let (mut low, mut high) = (from, 1.0);
    for _ in 0..CROSSING_STEPS {
        let middle = f64::midpoint(low, high);
        if at(middle) == level {
            low = middle;
        } else {
            high = middle;
        }
    }
    (high, at(high))
}

/// A piece of `line` through `vertices`, keeping only what `line` itself
/// varies.
fn assemble(line: &Extrusion, vertices: &[Vertex], overhang: Option<f64>) -> Extrusion {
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
            overhang: None,
            filament: 0,
            flushable: false,
        }
    }

    /// A band of `share` from x = `from` mm on.
    fn band(share: f64, from: f64) -> OverhangBand {
        OverhangBand {
            share,
            area: union(&[Polygon::new(vec![
                at(from, -1.0),
                at(20.0, -1.0),
                at(20.0, 1.0),
                at(from, 1.0),
            ])]),
        }
    }

    #[test]
    fn walls_are_cut_where_they_leave_the_support() {
        let bands = [band(0.25, 6.0)];
        let bands = Bands::new(&bands);

        let pieces = split_overhangs(wall(), &bands);

        assert_eq!(pieces.len(), 2);
        assert_eq!((pieces[0].overhang, pieces[1].overhang), (None, Some(0.25)));
        let cut = pieces[0].end();
        assert_eq!(cut, pieces[1].start());
        assert!((cut.x.to_mm() - 6.0).abs() < 0.01);
        // The width at the cut is a third of the way from 0.4 to 0.6 mm.
        let width = pieces[1].widths[0].to_mm();
        assert!((width - 0.4667).abs() < 0.001, "{width}");
        assert_eq!(pieces[0].heights, Vec::<Coord>::new());
    }

    #[test]
    fn one_segment_crossing_several_bands_is_cut_at_each() {
        let bands = [band(0.0, 5.0), band(0.5, 7.0), band(0.75, 9.0)];
        let bands = Bands::new(&bands);
        let mut line = wall();
        line.points = vec![at(0.0, 0.0), at(10.0, 0.0)];
        line.widths.clear();

        let pieces = split_overhangs(line, &bands);

        let shares: Vec<Option<f64>> = pieces.iter().map(|piece| piece.overhang).collect();
        assert_eq!(shares, [None, Some(0.0), Some(0.5), Some(0.75)]);
        let cuts: Vec<f64> = pieces[1..]
            .iter()
            .map(|piece| piece.start().x.to_mm())
            .collect();
        for (cut, expected) in cuts.iter().zip([5.0, 7.0, 9.0]) {
            assert!((cut - expected).abs() < 0.01, "{cuts:?}");
        }
    }

    #[test]
    fn held_up_walls_and_infill_stay_whole() {
        let bands = [band(0.25, 6.0)];
        let bands = Bands::new(&bands);
        let mut short = wall();
        short.points.truncate(2);
        short.widths.truncate(2);
        let mut infill = wall();
        infill.feature = Feature::Sparse;

        assert_eq!(split_overhangs(short.clone(), &bands), [short]);
        assert_eq!(split_overhangs(infill.clone(), &bands), [infill]);
        assert!(Bands::new(&[OverhangBand::default()]).is_empty());
    }
}
