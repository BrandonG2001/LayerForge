//! The prime tower: a block beside the objects where each filament is
//! purged after a change, so the nozzle reaches the part with clean
//! plastic.
//!
//! Every layer up to the last with a change prints the tower's wall (and
//! on the first layer a brim round it), then sparse rows over the part of
//! the tower no purge fills that layer, so the next layer's purges have
//! something to lie on. After each change the new filament purges its
//! flush volume as rows back and forth across the tower, band after band
//! from the front. The tower is as deep as the layer purging most needs.

use layerforge_core::{Coord, Point2};
use rayon::prelude::*;

use crate::writer::bead_area;
use crate::{Extrusion, Feature, PlannedLayer};

/// Sparse rows lie on every this many rows of the tower.
const SPARSE_STEP: i64 = 4;

/// How much plastic, in mm^3, a change from one filament to another
/// purges.
#[derive(Debug, Clone, PartialEq)]
pub enum FlushVolumes {
    /// The same volume for every change.
    Uniform(f64),
    /// A square matrix by rows: from filament `from` to `to` purges entry
    /// `from * count + to`.
    Matrix {
        /// Filaments, the matrix's side.
        count: usize,
        /// The volumes, row by row.
        volumes: Vec<f64>,
    },
}

impl FlushVolumes {
    /// A matrix of flush volumes, row by row.
    ///
    /// # Arguments
    ///
    /// * `volumes` - The volumes in mm^3, `from * count + to`.
    ///
    /// # Returns
    ///
    /// The matrix, or `None` if `volumes` is not a square of at least
    /// one entry.
    ///
    /// # Examples
    ///
    /// ```
    /// use layerforge_gcode::FlushVolumes;
    ///
    /// let flush = FlushVolumes::matrix(vec![0.0, 120.0, 300.0, 0.0]).expect("square");
    ///
    /// assert!((flush.volume(0, 1) - 120.0).abs() < 1e-12);
    /// assert!((flush.volume(1, 0) - 300.0).abs() < 1e-12);
    /// assert!(FlushVolumes::matrix(vec![1.0, 2.0]).is_none());
    /// ```
    #[must_use]
    pub fn matrix(volumes: Vec<f64>) -> Option<Self> {
        // Matrices are small, so the square root is exact as `f64`.
        #[allow(
            clippy::cast_possible_truncation,
            clippy::cast_sign_loss,
            clippy::cast_precision_loss
        )]
        let count = (volumes.len() as f64).sqrt().round() as usize;
        (count > 0 && count * count == volumes.len()).then_some(Self::Matrix { count, volumes })
    }

    /// The volume a change purges.
    ///
    /// # Arguments
    ///
    /// * `from` - The filament unloaded, from 0.
    /// * `to` - The filament loaded.
    ///
    /// # Returns
    ///
    /// The volume in mm^3: none when the filament stays, and for a
    /// filament past the matrix's side, its largest volume.
    #[must_use]
    pub fn volume(&self, from: usize, to: usize) -> f64 {
        if from == to {
            return 0.0;
        }
        match self {
            Self::Uniform(volume) => *volume,
            Self::Matrix { count, volumes } => {
                if from < *count && to < *count {
                    volumes[from * count + to]
                } else {
                    volumes.iter().copied().fold(0.0, f64::max)
                }
            }
        }
    }
}

/// Where the prime tower stands and how its lines are laid.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct PrimeTower {
    /// Its front left corner.
    pub corner: Point2,
    /// Its size along X.
    pub width: Coord,
    /// The width of its lines.
    pub line_width: Coord,
    /// How far the brim round its first layer reaches; zero for none.
    pub brim_width: Coord,
}

/// A change of filament within a layer.
#[derive(Debug, Clone, Copy)]
struct Change {
    /// The index of the layer's first line in the new filament.
    at: usize,
    /// The filament unloaded.
    from: usize,
    /// The filament loaded.
    to: usize,
}

/// One layer's changes, and the filament loaded as it starts.
struct LayerChanges {
    start: usize,
    changes: Vec<Change>,
}

/// Each layer's filament changes.
fn changes(layers: &[PlannedLayer]) -> Vec<LayerChanges> {
    let mut loaded = layers
        .iter()
        .find_map(|layer| layer.extrusions.first())
        .map_or(0, |line| line.filament);
    layers
        .iter()
        .map(|layer| {
            let start = loaded;
            let mut changes = Vec::new();
            for (index, line) in layer.extrusions.iter().enumerate() {
                if line.filament != loaded {
                    changes.push(Change {
                        at: index,
                        from: loaded,
                        to: line.filament,
                    });
                    loaded = line.filament;
                }
            }
            LayerChanges { start, changes }
        })
        .collect()
}

/// Rows a purge of `volume` mm^3 fills, at a line width of `width` and
/// height of `height` mm, `row` mm long with the step to the next.
fn purge_rows(volume: f64, width: f64, height: f64, row: f64) -> i64 {
    let area = bead_area(width, height);
    if volume <= 0.0 || area <= 0.0 || row <= 0.0 {
        return 0;
    }
    // Purges are small, so the row count fits.
    #[allow(clippy::cast_possible_truncation)]
    let rows = (volume / area / row).ceil() as i64;
    rows
}

impl PrimeTower {
    /// Rows across the tower, from just inside its wall, in units: their
    /// left and right ends.
    fn row_span(&self) -> (i64, i64) {
        let width = self.line_width.units();
        let left = self.corner.x.units() + width * 3 / 2;
        (left, left + (self.width.units() - 3 * width).max(0))
    }

    /// Length of a row with the step to the next, in mm.
    fn row_length(&self) -> f64 {
        let (left, right) = self.row_span();
        Coord::from_units(right - left + self.line_width.units()).to_mm()
    }

    /// The rows each layer's purges fill.
    fn layer_rows(
        &self,
        layers: &[PlannedLayer],
        changes: &[LayerChanges],
        flush: &FlushVolumes,
    ) -> Vec<i64> {
        let width = self.line_width.to_mm();
        let row = self.row_length();
        layers
            .iter()
            .zip(changes)
            .map(|(layer, LayerChanges { changes, .. })| {
                changes
                    .iter()
                    .map(|&Change { from, to, .. }| {
                        purge_rows(flush.volume(from, to), width, layer.height.to_mm(), row)
                    })
                    .sum()
            })
            .collect()
    }

    /// How deep the tower must be to hold every layer's purges.
    ///
    /// # Arguments
    ///
    /// * `layers` - The planned layers, whose lines name their filaments.
    /// * `flush` - What each change purges.
    ///
    /// # Returns
    ///
    /// The depth along Y, or `None` when no layer changes filament.
    #[must_use]
    pub fn depth(&self, layers: &[PlannedLayer], flush: &FlushVolumes) -> Option<Coord> {
        let changes = changes(layers);
        let rows = self.layer_rows(layers, &changes, flush).into_iter().max()?;
        let has_changes = changes.iter().any(|layer| !layer.changes.is_empty());
        has_changes.then(|| Coord::from_units((rows.max(1) + 2) * self.line_width.units()))
    }

    /// Add the tower to the layers: its wall, brim and sparse rows first
    /// on each layer, with the filament loaded, and each change's purge
    /// just after the change, up to the last layer that changes.
    ///
    /// # Arguments
    ///
    /// * `layers` - The planned layers, changed in place.
    /// * `depth` - The tower's depth along Y, from [`PrimeTower::depth`].
    /// * `flush` - What each change purges.
    ///
    /// # Examples
    ///
    /// ```
    /// use layerforge_core::{Coord, Point2};
    /// use layerforge_gcode::{Extrusion, Feature, FlushVolumes, PlannedLayer, PrimeTower};
    ///
    /// let mm = |value| Coord::from_mm(value).expect("in range");
    /// let at = |x| Point2::from_mm(x, 0.0).expect("in range");
    /// let line = |filament| Extrusion {
    ///     points: vec![at(0.0), at(10.0)],
    ///     width: mm(0.4),
    ///     widths: Vec::new(),
    ///     height: mm(0.2),
    ///     heights: Vec::new(),
    ///     lowered: Vec::new(),
    ///     feature: Feature::Sparse,
    ///     flow_ratio: 1.0,
    ///     overhang: None,
    ///     filament,
    /// };
    /// let mut layers = vec![PlannedLayer {
    ///     z: mm(0.2),
    ///     height: mm(0.2),
    ///     extrusions: vec![line(0), line(1)],
    ///     ..PlannedLayer::default()
    /// }];
    /// let tower = PrimeTower {
    ///     corner: Point2::from_mm(50.0, 50.0).expect("in range"),
    ///     width: mm(20.0),
    ///     line_width: mm(0.4),
    ///     brim_width: Coord::default(),
    /// };
    /// let flush = FlushVolumes::Uniform(30.0);
    ///
    /// let depth = tower.depth(&layers, &flush).expect("one change");
    /// tower.add_to(&mut layers, depth, &flush);
    ///
    /// // Wall and sparse rows, the first line, then the purge.
    /// let features: Vec<Feature> = layers[0].extrusions.iter().map(|line| line.feature).collect();
    /// assert_eq!(features[0], Feature::PrimeTower);
    /// assert_eq!(features[features.len() - 3..], [Feature::Sparse, Feature::PrimeTower, Feature::Sparse]);
    /// ```
    pub fn add_to(&self, layers: &mut [PlannedLayer], depth: Coord, flush: &FlushVolumes) {
        let changes = changes(layers);
        let rows = self.layer_rows(layers, &changes, flush);
        let Some(last) = changes.iter().rposition(|layer| !layer.changes.is_empty()) else {
            return;
        };
        let width = self.line_width.units();
        let all_rows = (depth.units() / width - 2).max(0);
        // Each layer's tower depends only on its own changes, so the
        // layers are laid out in parallel.
        layers[..=last]
            .par_iter_mut()
            .zip(changes)
            .zip(rows)
            .enumerate()
            .for_each(
                |(number, ((layer, LayerChanges { start, changes }), used))| {
                    let line = |points: Vec<[i64; 2]>, filament| Extrusion {
                        points: points
                            .into_iter()
                            .map(|[x, y]| Point2::new(Coord::from_units(x), Coord::from_units(y)))
                            .collect(),
                        width: self.line_width,
                        widths: Vec::new(),
                        height: layer.height,
                        heights: Vec::new(),
                        lowered: Vec::new(),
                        feature: Feature::PrimeTower,
                        flow_ratio: 1.0,
                        overhang: None,
                        filament,
                    };
                    let brim_loops = if number == 0 {
                        (self.brim_width.units() + width - 1) / width
                    } else {
                        0
                    };
                    let mut tower: Vec<Extrusion> = (1..=brim_loops)
                        .rev()
                        .map(|ring| line(self.ring(depth, -ring * width + width / 2), start))
                        .collect();
                    tower.push(line(self.ring(depth, width / 2), start));
                    let sparse: Vec<i64> = (used..all_rows)
                        .filter(|row| row % SPARSE_STEP == 0)
                        .collect();
                    if !sparse.is_empty() {
                        tower.push(line(self.serpentine(&sparse), start));
                    }
                    let row_length = self.row_length();
                    let mut next_row = 0;
                    let mut changes = changes.into_iter().peekable();
                    let old = std::mem::take(&mut layer.extrusions);
                    let mut extrusions = Vec::with_capacity(old.len() + tower.len() + 4);
                    extrusions.append(&mut tower);
                    for (index, extrusion) in old.into_iter().enumerate() {
                        if let Some(Change { from, to, .. }) =
                            changes.next_if(|change| change.at == index)
                        {
                            let count = purge_rows(
                                flush.volume(from, to),
                                self.line_width.to_mm(),
                                layer.height.to_mm(),
                                row_length,
                            );
                            if count > 0 {
                                let band: Vec<i64> = (next_row..next_row + count).collect();
                                next_row += count;
                                extrusions.push(line(self.serpentine(&band), to));
                            }
                        }
                        extrusions.push(extrusion);
                    }
                    layer.extrusions = extrusions;
                },
            );
    }

    /// A loop round the tower whose middle is `inset` in from its edge
    /// (negative for outside), closed back at its start.
    fn ring(&self, depth: Coord, inset: i64) -> Vec<[i64; 2]> {
        let (x0, y0) = (self.corner.x.units(), self.corner.y.units());
        let (low_x, low_y) = (x0 + inset, y0 + inset);
        let (high_x, high_y) = (x0 + self.width.units() - inset, y0 + depth.units() - inset);
        vec![
            [low_x, low_y],
            [high_x, low_y],
            [high_x, high_y],
            [low_x, high_y],
            [low_x, low_y],
        ]
    }

    /// One line back and forth along the given rows, counted from the
    /// front inside the wall, stepping up the side between them.
    fn serpentine(&self, rows: &[i64]) -> Vec<[i64; 2]> {
        let width = self.line_width.units();
        let (left, right) = self.row_span();
        let y0 = self.corner.y.units() + width + width / 2;
        let mut points = Vec::with_capacity(rows.len() * 2);
        for (index, &row) in rows.iter().enumerate() {
            let y = y0 + row * width;
            let (from, to) = if index % 2 == 0 {
                (left, right)
            } else {
                (right, left)
            };
            points.push([from, y]);
            points.push([to, y]);
        }
        points
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn mm(value: f64) -> Coord {
        Coord::from_mm(value).expect("in range")
    }

    fn line(x: f64, filament: usize) -> Extrusion {
        let at = |x| Point2::from_mm(x, 0.0).expect("in range");
        Extrusion {
            points: vec![at(x), at(x + 10.0)],
            width: mm(0.4),
            widths: Vec::new(),
            height: mm(0.2),
            heights: Vec::new(),
            lowered: Vec::new(),
            feature: Feature::Sparse,
            flow_ratio: 1.0,
            overhang: None,
            filament,
        }
    }

    fn layer(number: usize, filaments: &[usize]) -> PlannedLayer {
        #[allow(clippy::cast_precision_loss)]
        let z = 0.2 * (number + 1) as f64;
        PlannedLayer {
            z: mm(z),
            height: mm(0.2),
            extrusions: filaments
                .iter()
                .map(|&filament| line(0.0, filament))
                .collect(),
            ..PlannedLayer::default()
        }
    }

    fn tower() -> PrimeTower {
        PrimeTower {
            corner: Point2::from_mm(100.0, 100.0).expect("in range"),
            width: mm(30.0),
            line_width: mm(0.5),
            brim_width: mm(1.0),
        }
    }

    /// Volume a layer's tower lines lay, in mm^3.
    fn volume(lines: &[Extrusion]) -> f64 {
        lines
            .iter()
            .map(|line| {
                let length: f64 = line
                    .points
                    .windows(2)
                    .map(|pair| {
                        (pair[1].x.to_mm() - pair[0].x.to_mm())
                            .hypot(pair[1].y.to_mm() - pair[0].y.to_mm())
                    })
                    .sum();
                length * bead_area(line.width.to_mm(), line.height.to_mm())
            })
            .sum()
    }

    #[test]
    fn flush_volumes_come_from_the_matrix_by_rows() {
        let flush = FlushVolumes::matrix(vec![0.0, 1.0, 2.0, 3.0, 0.0, 5.0, 6.0, 7.0, 0.0])
            .expect("square");

        assert!((flush.volume(0, 2) - 2.0).abs() < 1e-12);
        assert!((flush.volume(2, 1) - 7.0).abs() < 1e-12);
        assert!(flush.volume(1, 1).abs() < 1e-12);
        // Past the matrix: its largest.
        assert!((flush.volume(4, 0) - 7.0).abs() < 1e-12);
        assert!((FlushVolumes::Uniform(9.0).volume(3, 0) - 9.0).abs() < 1e-12);
        assert_eq!(FlushVolumes::matrix(Vec::new()), None);
    }

    #[test]
    fn no_changes_need_no_tower() {
        let layers = [layer(0, &[0, 0]), layer(1, &[0])];

        assert_eq!(tower().depth(&layers, &FlushVolumes::Uniform(100.0)), None);
    }

    #[test]
    fn each_change_purges_its_volume_after_the_change() {
        let flush = FlushVolumes::matrix(vec![0.0, 60.0, 20.0, 0.0]).expect("square");
        let mut layers = vec![layer(0, &[0, 1]), layer(1, &[1, 0]), layer(2, &[0])];
        let tower = tower();

        let depth = tower.depth(&layers, &flush).expect("changes");
        tower.add_to(&mut layers, depth, &flush);

        // The first layer purges most: 60 mm^3 at 0.5 x 0.2 mm is about
        // 667 mm of row 29 mm long, 23 rows, behind the wall each side.
        assert_eq!(depth, mm(0.5 * 25.0));
        let purge = |layer: &PlannedLayer| -> Vec<Extrusion> {
            let first_object = layer
                .extrusions
                .iter()
                .position(|line| line.feature != Feature::PrimeTower)
                .unwrap_or_default();
            layer.extrusions[first_object..]
                .iter()
                .filter(|line| line.feature == Feature::PrimeTower)
                .cloned()
                .collect()
        };
        let first = purge(&layers[0]);
        assert_eq!(first.len(), 1);
        assert_eq!(first[0].filament, 1);
        assert!(volume(&first) >= 60.0 && volume(&first) < 60.0 + 0.1 * 30.0);
        let features: Vec<Feature> = layers[1].extrusions.iter().map(|l| l.feature).collect();
        assert_eq!(
            features,
            [
                Feature::PrimeTower,
                Feature::PrimeTower,
                Feature::Sparse,
                Feature::PrimeTower,
                Feature::Sparse
            ]
        );
        assert_eq!(layers[1].extrusions[3].filament, 0);
        assert!(volume(&purge(&layers[1])) >= 20.0);
        // The tower stops after the last change.
        assert_eq!(layers[2].extrusions.len(), 1);
    }

    #[test]
    fn the_first_layer_gets_a_brim_and_every_layer_a_wall_and_sparse_rows() {
        let flush = FlushVolumes::matrix(vec![0.0, 30.0, 10.0, 0.0]).expect("square");
        let mut layers = vec![layer(0, &[0, 1]), layer(1, &[1, 0])];
        let tower = tower();

        let depth = tower.depth(&layers, &flush).expect("changes");
        tower.add_to(&mut layers, depth, &flush);

        // Two brim loops and the wall, with filament 0; the purge fills
        // the whole tower, so no sparse rows.
        let start: Vec<&Extrusion> = layers[0]
            .extrusions
            .iter()
            .take_while(|line| line.feature == Feature::PrimeTower)
            .collect();
        assert_eq!(start.len(), 3);
        assert!(start.iter().all(|line| line.filament == 0));
        assert_eq!(
            start[0].points[0],
            Point2::from_mm(99.25, 99.25).expect("in range")
        );
        assert_eq!(
            start[2].points[0],
            Point2::from_mm(100.25, 100.25).expect("in range")
        );
        // The second layer's sparse rows leave the purged rows free.
        let sparse = &layers[1].extrusions[1];
        let purge = &layers[1].extrusions[3];
        let lowest = |line: &Extrusion| line.points.iter().map(|point| point.y).min();
        let highest = |line: &Extrusion| line.points.iter().map(|point| point.y).max();
        assert!(lowest(sparse) > highest(purge));
    }
}
