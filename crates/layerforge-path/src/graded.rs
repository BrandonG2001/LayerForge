//! Graded cubic infill: where adaptive and support cubic draw the finer
//! levels of their lattice.
//!
//! Level `k` of the lattice has cells `2^k` times the finest, and is
//! needed within one of its own cells of a surface. That is a distance in
//! three dimensions, approximated by a stack of flat offsets: the surfaces
//! of every layer within reach above (and, for adaptive, below), merged
//! and then offset sideways.
//!
//! Merging the layers of every window one by one would cost the window's
//! length per layer. A range table instead merges each run of `2^m`
//! layers once, so any window is the merge of two overlapping runs.

use std::borrow::Cow;

use layerforge_core::{
    Coord, ExPolygon, Layer, OffsetJoin, difference, intersection, offset, union_regions,
};
use rayon::prelude::*;

use crate::infill::COARSEST_CELL;

/// Which surfaces call for the finer lattices.
pub(crate) enum Grading<'a> {
    /// Every surface of the part: the edges of the sparse areas on this
    /// layer and the layers above and below.
    Adaptive {
        /// The graded sparse areas of each layer.
        areas: &'a [Vec<ExPolygon>],
    },
    /// Only solid surfaces above, which the infill must hold up.
    Support {
        /// The graded sparse areas of each layer.
        areas: &'a [Vec<ExPolygon>],
        /// Everything filled solid on each layer.
        solid: &'a [Vec<ExPolygon>],
    },
}

/// Where each finer level of a graded lattice is drawn, on every layer.
///
/// # Arguments
///
/// * `grading` - Which surfaces call for the finer levels.
/// * `layers` - The layers, bottom up, one per area.
/// * `pitch` - The finest line pitch, in units.
///
/// # Returns
///
/// For each layer, the region of each finer level, finest first; nothing
/// for layers with no graded area.
pub(crate) fn dense_regions(
    grading: &Grading<'_>,
    layers: &[Layer],
    pitch: i64,
) -> Vec<Vec<Vec<ExPolygon>>> {
    let (areas, sources, combine, below): (_, _, Combine, _) = match *grading {
        Grading::Adaptive { areas } => (areas, areas, intersection, true),
        Grading::Support { areas, solid } => (areas, solid, union_regions, false),
    };
    let count = layers.len().min(areas.len()).min(sources.len());
    if count == 0 {
        return Vec::new();
    }
    let tops: Vec<i64> = layers[..count]
        .iter()
        .map(|layer| layer.top.units())
        .collect();
    let (bottom, top) = (layers[0].bottom.units(), tops[count - 1]);
    // The reach of each finer level: one of its cells.
    let levels = COARSEST_CELL.trailing_zeros();
    let reaches: Vec<i64> = (0..levels)
        .map(|level| pitch.saturating_mul(3) << level)
        .collect();
    // The layers within `reach` of layer `index`, first to last.
    let window = |index: usize, reach: i64| {
        let first = if below {
            tops.partition_point(|&top| top < tops[index] - reach)
        } else {
            index
        };
        let last = tops.partition_point(|&top| top <= tops[index] + reach) - 1;
        (first, last)
    };
    let widest = reaches.last().copied().unwrap_or_default();
    let longest = (0..count)
        .map(|index| {
            let (first, last) = window(index, widest);
            last + 1 - first
        })
        .max()
        .unwrap_or(1);
    // Detail much finer than a cell does not matter to where the cells go,
    // and simpler outlines make every merge cheaper.
    let tolerance = Coord::from_units(pitch / 4);
    let base = sources[..count]
        .par_iter()
        .map(|regions| simplified(regions, tolerance))
        .collect();
    let table = RangeTable::new(base, longest, combine);
    (0..count)
        .into_par_iter()
        .map(|index| {
            if areas[index].is_empty() {
                return Vec::new();
            }
            reaches
                .iter()
                .map(|&reach| {
                    // The part's own underside and top are surfaces too.
                    let height = tops[index];
                    if below && (height - reach < bottom || height + reach > top) {
                        return areas[index].clone();
                    }
                    let (first, last) = window(index, reach);
                    let merged = table.query(first, last);
                    if below {
                        // Adaptive: dense except in the core, the points
                        // more than `reach` from every edge.
                        let core = offset(&merged, Coord::from_units(-reach), OffsetJoin::Miter);
                        difference(&areas[index], &core)
                    } else {
                        offset(&merged, Coord::from_units(reach), OffsetJoin::Miter)
                    }
                })
                .collect()
        })
        .collect()
}

/// A way to merge two sets of regions: union or intersection.
type Combine = fn(&[ExPolygon], &[ExPolygon]) -> Vec<ExPolygon>;

/// Regions with their outlines simplified.
fn simplified(regions: &[ExPolygon], tolerance: Coord) -> Vec<ExPolygon> {
    regions
        .iter()
        .map(|region| ExPolygon {
            contour: region.contour.simplified(tolerance),
            holes: region
                .holes
                .iter()
                .map(|hole| hole.simplified(tolerance))
                .collect(),
        })
        .filter(|region| region.contour.points().len() >= 3)
        .collect()
}

/// Every run of `2^m` consecutive layers merged, for each `m` up to the
/// longest window, so any window merges just two runs.
struct RangeTable {
    /// `runs[m][i]` merges layers `i` to `i + 2^m - 1`.
    runs: Vec<Vec<Vec<ExPolygon>>>,
    combine: Combine,
}

impl RangeTable {
    /// Merge the runs of `base` up to `longest` layers long.
    fn new(base: Vec<Vec<ExPolygon>>, longest: usize, combine: Combine) -> Self {
        let mut runs = vec![base];
        let mut span = 1;
        while span * 2 <= longest {
            let previous = runs.last().expect("the table starts with the base");
            // Two runs of `span` side by side make one twice as long.
            let next = (0..previous.len().saturating_sub(span))
                .into_par_iter()
                .map(|start| combine(&previous[start], &previous[start + span]))
                .collect();
            runs.push(next);
            span *= 2;
        }
        Self { runs, combine }
    }

    /// The merge of layers `first` to `last`, both included. A window that
    /// is exactly one run is borrowed (`Cow` holds either a borrowed or an
    /// owned value) rather than copied.
    fn query(&self, first: usize, last: usize) -> Cow<'_, [ExPolygon]> {
        let length = last + 1 - first;
        let level = (length.ilog2() as usize).min(self.runs.len() - 1);
        let span = 1 << level;
        let runs = &self.runs[level];
        if span == length {
            return Cow::Borrowed(&runs[first]);
        }
        // Two runs that overlap in the middle cover the window exactly.
        Cow::Owned((self.combine)(&runs[first], &runs[last + 1 - span]))
    }
}

#[cfg(test)]
mod tests {
    use layerforge_core::{Point2, Polygon, fixed_layers, union};

    use super::*;

    fn mm(value: f64) -> Coord {
        Coord::from_mm(value).expect("in range")
    }

    fn square(size: f64) -> Vec<ExPolygon> {
        let corner = |x, y| Point2::from_mm(x, y).expect("in range");
        union(&[Polygon::new(vec![
            corner(0.0, 0.0),
            corner(size, 0.0),
            corner(size, size),
            corner(0.0, size),
        ])])
    }

    fn area(regions: &[ExPolygon]) -> f64 {
        regions.iter().map(ExPolygon::area_mm2).sum()
    }

    #[test]
    fn range_queries_match_merging_layer_by_layer() {
        // Squares 1 mm apart growing by 1 mm per layer.
        let base: Vec<Vec<ExPolygon>> = (1..=9).map(|size| square(f64::from(size))).collect();
        let table = RangeTable::new(base.clone(), 9, union_regions);

        for (first, last) in [(0, 0), (2, 4), (1, 8), (0, 8), (3, 6)] {
            let expected = base[first..=last]
                .iter()
                .fold(Vec::new(), |merged, regions| {
                    union_regions(&merged, regions)
                });

            let merged = table.query(first, last);

            assert!((area(&merged) - area(&expected)).abs() < 1e-6);
        }
    }

    #[test]
    fn support_is_dense_only_below_solid_surfaces() {
        // 50 layers of a 60 mm square, solid on the top two.
        let layers = fixed_layers(mm(10.0), mm(0.2), mm(0.2)).expect("valid");
        let count = layers.len();
        let areas: Vec<Vec<ExPolygon>> = (0..count)
            .map(|index| {
                if index + 2 < count {
                    square(60.0)
                } else {
                    Vec::new()
                }
            })
            .collect();
        let solid: Vec<Vec<ExPolygon>> = (0..count)
            .map(|index| {
                if index + 2 < count {
                    Vec::new()
                } else {
                    square(60.0)
                }
            })
            .collect();
        let pitch = mm(2.0).units();

        let dense = dense_regions(
            &Grading::Support {
                areas: &areas,
                solid: &solid,
            },
            &layers,
            pitch,
        );

        // Finest cells are 6 mm: dense within 6 mm below the top, 30
        // layers, and the next level within 12 mm, all the way down.
        let top_sparse = count - 3;
        assert!(area(&dense[top_sparse][0]) >= 3600.0 - 1e-6);
        assert_eq!(dense[top_sparse - 31][0], []);
        assert!(area(&dense[0][1]) >= 3600.0 - 1e-6);
        // Each finer region lies inside the next coarser one.
        for layer in &dense {
            if let [finer, coarser] = layer.as_slice() {
                assert!(area(&difference(finer, coarser)) < 1e-6);
            }
        }
        assert_eq!(dense[count - 1], Vec::<Vec<ExPolygon>>::new());
    }

    #[test]
    fn adaptive_is_coarse_in_the_core() {
        // A 100 mm square, 30 mm tall, all sparse.
        let layers = fixed_layers(mm(30.0), mm(0.2), mm(0.2)).expect("valid");
        let areas = vec![square(100.0); layers.len()];
        let pitch = mm(2.0).units();

        let dense = dense_regions(&Grading::Adaptive { areas: &areas }, &layers, pitch);

        // Halfway up, the finest level reaches 6 mm in from the sides and
        // the next 12 mm: everything but a 88 or 76 mm wide core.
        let middle = &dense[layers.len() / 2];
        assert!((area(&middle[0]) - (10_000.0 - 88.0 * 88.0)).abs() < 1.0);
        assert!((area(&middle[1]) - (10_000.0 - 76.0 * 76.0)).abs() < 1.0);
        // Near the bed and the top, the whole layer is dense.
        assert!((area(&dense[0][0]) - 10_000.0).abs() < 1.0);
        assert!((area(&dense[layers.len() - 1][0]) - 10_000.0).abs() < 1.0);
    }
}
