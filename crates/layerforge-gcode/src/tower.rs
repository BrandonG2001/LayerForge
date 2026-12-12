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
//!
//! Part of each purge can go into the print instead ([`Purges::absorb`]):
//! lines that may take it (see [`crate::FlushInto`]) print first after
//! the change, in the new filament, and the tower purges only the rest.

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

/// What each filament change still has to purge, in mm^3: for every
/// layer, one volume per change in the order they come.
#[derive(Debug, Clone, PartialEq)]
pub struct Purges {
    volumes: Vec<Vec<f64>>,
}

impl Purges {
    /// The full flush volume of every change in the layers.
    ///
    /// # Arguments
    ///
    /// * `layers` - The planned layers, whose lines name their filaments.
    /// * `flush` - What each change purges.
    ///
    /// # Returns
    ///
    /// The volumes, each layer's changes in order.
    #[must_use]
    pub fn new(layers: &[PlannedLayer], flush: &FlushVolumes) -> Self {
        Self {
            volumes: changes(layers)
                .into_iter()
                .map(|layer| {
                    layer
                        .changes
                        .iter()
                        .map(|change| flush.volume(change.from, change.to))
                        .collect()
                })
                .collect(),
        }
    }

    /// The volume all changes still purge, in mm^3.
    #[must_use]
    pub fn total(&self) -> f64 {
        self.volumes.iter().flatten().sum()
    }

    /// Purge into the print: after each change, the lines of the new
    /// filament's stretch that may take purges ([`Extrusion::flushable`])
    /// print first, and for a layer's first change so may support printed
    /// before it, all in the new filament, until they hold the change's
    /// volume. What they hold comes off the volume left for the tower.
    ///
    /// # Arguments
    ///
    /// * `layers` - The planned layers, the ones [`Purges::new`] was
    ///   given, reordered in place.
    ///
    /// # Examples
    ///
    /// ```
    /// use layerforge_core::{Coord, Point2};
    /// use layerforge_gcode::{Extrusion, Feature, FlushVolumes, PlannedLayer, Purges};
    ///
    /// let mm = |value| Coord::from_mm(value).expect("in range");
    /// let at = |x| Point2::from_mm(x, 0.0).expect("in range");
    /// let line = |feature, filament| Extrusion {
    ///     points: vec![at(0.0), at(100.0)],
    ///     width: mm(0.4),
    ///     widths: Vec::new(),
    ///     height: mm(0.2),
    ///     heights: Vec::new(),
    ///     lowered: Vec::new(),
    ///     feature,
    ///     flow_ratio: 1.0,
    ///     overhang: None,
    ///     filament,
    ///     flushable: feature == Feature::Sparse,
    /// };
    /// let mut layers = vec![PlannedLayer {
    ///     z: mm(0.2),
    ///     height: mm(0.2),
    ///     extrusions: vec![
    ///         line(Feature::OuterWall, 0),
    ///         line(Feature::OuterWall, 1),
    ///         line(Feature::Sparse, 1),
    ///     ],
    ///     ..PlannedLayer::default()
    /// }];
    /// let mut purges = Purges::new(&layers, &FlushVolumes::Uniform(10.0));
    ///
    /// purges.absorb(&mut layers);
    ///
    /// // 100 mm of infill holds about 7.14 mm^3 and prints first.
    /// assert_eq!(layers[0].extrusions[1].feature, Feature::Sparse);
    /// assert!((purges.total() - 2.86).abs() < 0.01);
    /// ```
    pub fn absorb(&mut self, layers: &mut [PlannedLayer]) {
        let changes = changes(layers);
        layers
            .par_iter_mut()
            .zip(changes)
            .zip(&mut self.volumes)
            .for_each(|((layer, LayerChanges { changes, .. }), volumes)| {
                absorb_layer(layer, &changes, volumes);
            });
    }
}

/// Plastic a line lays, in mm^3.
fn line_volume(line: &Extrusion) -> f64 {
    let height = line.height.to_mm();
    (0..line.points.len().saturating_sub(1))
        .map(|index| {
            let (from, to) = (line.points[index], line.points[index + 1]);
            let length = (to.x.to_mm() - from.x.to_mm()).hypot(to.y.to_mm() - from.y.to_mm());
            let width = f64::midpoint(
                line.width_at(index).to_mm(),
                line.width_at(index + 1).to_mm(),
            );
            length * bead_area(width, height)
        })
        .sum::<f64>()
        * line.flow_ratio
}

/// [`Purges::absorb`] on one layer, its changes and their volumes left.
fn absorb_layer(layer: &mut PlannedLayer, changes: &[Change], volumes: &mut [f64]) {
    if changes.is_empty() {
        return;
    }
    let lines = &layer.extrusions;
    let mut taken = vec![false; lines.len()];
    let mut picks: Vec<Vec<usize>> = vec![Vec::new(); changes.len()];
    for (number, change) in changes.iter().enumerate() {
        let end = changes.get(number + 1).map_or(lines.len(), |next| next.at);
        let before = if number == 0 { 0..change.at } else { 0..0 };
        let candidates = before
            .filter(|&index| lines[index].feature == Feature::Support)
            .chain(change.at..end);
        for index in candidates {
            if volumes[number] <= 0.0 {
                break;
            }
            if lines[index].flushable && !taken[index] {
                taken[index] = true;
                volumes[number] -= line_volume(&lines[index]);
                picks[number].push(index);
            }
        }
        volumes[number] = volumes[number].max(0.0);
    }
    // `Option` lets each line be moved out once, in any order.
    let mut slots: Vec<Option<Extrusion>> = std::mem::take(&mut layer.extrusions)
        .into_iter()
        .map(Some)
        .collect();
    let mut ordered = Vec::with_capacity(slots.len());
    let mut changes = changes.iter().zip(&picks).peekable();
    for index in 0..slots.len() {
        if let Some((change, picked)) = changes.next_if(|(change, _)| change.at == index) {
            for &pick in picked {
                if let Some(mut line) = slots[pick].take() {
                    line.filament = change.to;
                    ordered.push(line);
                }
            }
        }
        if !taken[index] {
            ordered.extend(slots[index].take());
        }
    }
    layer.extrusions = ordered;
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

    /// The rows a purge of `volume` fills on a layer `height` thick.
    fn rows_for(&self, volume: f64, height: Coord) -> i64 {
        purge_rows(
            volume,
            self.line_width.to_mm(),
            height.to_mm(),
            self.row_length(),
        )
    }

    /// The rows each layer's purges fill.
    fn layer_rows(&self, layers: &[PlannedLayer], purges: &Purges) -> Vec<i64> {
        layers
            .iter()
            .zip(&purges.volumes)
            .map(|(layer, volumes)| {
                volumes
                    .iter()
                    .map(|&volume| self.rows_for(volume, layer.height))
                    .sum()
            })
            .collect()
    }

    /// How deep the tower must be to hold every layer's purges.
    ///
    /// # Arguments
    ///
    /// * `layers` - The planned layers, whose lines name their filaments.
    /// * `purges` - What each change still purges.
    ///
    /// # Returns
    ///
    /// The depth along Y, or `None` when nothing is left to purge.
    #[must_use]
    pub fn depth(&self, layers: &[PlannedLayer], purges: &Purges) -> Option<Coord> {
        let rows = self.layer_rows(layers, purges).into_iter().max()?;
        (rows > 0).then(|| Coord::from_units((rows + 2) * self.line_width.units()))
    }

    /// Add the tower to the layers: its wall, brim and sparse rows first
    /// on each layer, with the filament loaded, and each change's purge
    /// just after the change, up to the last layer that purges.
    ///
    /// # Arguments
    ///
    /// * `layers` - The planned layers, changed in place.
    /// * `depth` - The tower's depth along Y, from [`PrimeTower::depth`].
    /// * `purges` - What each change still purges.
    ///
    /// # Examples
    ///
    /// ```
    /// use layerforge_core::{Coord, Point2};
    /// use layerforge_gcode::{
    ///     Extrusion, Feature, FlushVolumes, PlannedLayer, PrimeTower, Purges,
    /// };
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
    ///     flushable: false,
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
    /// let purges = Purges::new(&layers, &FlushVolumes::Uniform(30.0));
    ///
    /// let depth = tower.depth(&layers, &purges).expect("one change");
    /// tower.add_to(&mut layers, depth, &purges);
    ///
    /// // Wall and sparse rows, the first line, then the purge.
    /// let features: Vec<Feature> = layers[0].extrusions.iter().map(|line| line.feature).collect();
    /// assert_eq!(features[0], Feature::PrimeTower);
    /// assert_eq!(features[features.len() - 3..], [Feature::Sparse, Feature::PrimeTower, Feature::Sparse]);
    /// ```
    pub fn add_to(&self, layers: &mut [PlannedLayer], depth: Coord, purges: &Purges) {
        let changes = changes(layers);
        let rows = self.layer_rows(layers, purges);
        let Some(last) = rows.iter().rposition(|&rows| rows > 0) else {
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
            .zip(&purges.volumes)
            .enumerate()
            .for_each(
                |(number, (((layer, LayerChanges { start, changes }), used), volumes))| {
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
                        flushable: false,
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
                    let mut next_row = 0;
                    let mut changes = changes.into_iter().zip(volumes).peekable();
                    let old = std::mem::take(&mut layer.extrusions);
                    let mut extrusions = Vec::with_capacity(old.len() + tower.len() + 4);
                    extrusions.append(&mut tower);
                    for (index, extrusion) in old.into_iter().enumerate() {
                        if let Some((Change { to, .. }, &volume)) =
                            changes.next_if(|(change, _)| change.at == index)
                        {
                            let count = self.rows_for(volume, layer.height);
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
            flushable: false,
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

        assert_eq!(
            tower().depth(
                &layers,
                &Purges::new(&layers, &FlushVolumes::Uniform(100.0))
            ),
            None
        );
    }

    #[test]
    fn each_change_purges_its_volume_after_the_change() {
        let flush = FlushVolumes::matrix(vec![0.0, 60.0, 20.0, 0.0]).expect("square");
        let mut layers = vec![layer(0, &[0, 1]), layer(1, &[1, 0]), layer(2, &[0])];
        let tower = tower();

        let purges = Purges::new(&layers, &flush);

        let depth = tower.depth(&layers, &purges).expect("changes");
        tower.add_to(&mut layers, depth, &purges);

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

        let purges = Purges::new(&layers, &flush);

        let depth = tower.depth(&layers, &purges).expect("changes");
        tower.add_to(&mut layers, depth, &purges);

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

    /// A flushable 10 mm line: about 0.714 mm^3.
    fn flushable(x: f64, feature: Feature, filament: usize) -> Extrusion {
        Extrusion {
            feature,
            flushable: true,
            ..line(x, filament)
        }
    }

    #[test]
    fn purges_go_into_flushable_lines_of_the_new_filament_first() {
        let mut layers = vec![PlannedLayer {
            extrusions: vec![
                flushable(0.0, Feature::Support, 0),
                line(10.0, 0),
                line(20.0, 1),
                flushable(30.0, Feature::Sparse, 1),
                flushable(40.0, Feature::Sparse, 1),
                flushable(50.0, Feature::Sparse, 2),
            ],
            ..layer(0, &[])
        }];
        let flush = FlushVolumes::Uniform(1.0);
        let mut purges = Purges::new(&layers, &flush);

        purges.absorb(&mut layers);

        // The support before the change, then one infill line, hold 1 mm^3;
        // the second infill line and filament 2's stay where they were.
        let order: Vec<(f64, usize)> = layers[0]
            .extrusions
            .iter()
            .map(|line| (line.points[0].x.to_mm(), line.filament))
            .collect();
        assert_eq!(
            order,
            [
                (10.0, 0),
                (0.0, 1),
                (30.0, 1),
                (20.0, 1),
                (40.0, 1),
                (50.0, 2)
            ]
        );
        // The change to filament 2 put part of its purge into filament
        // 2's own infill line.
        let line_volume = 10.0 * bead_area(0.4, 0.2);
        assert!((purges.total() - (1.0 - line_volume)).abs() < 1e-9);
    }

    #[test]
    fn a_tower_is_left_out_when_the_print_takes_every_purge() {
        let mut layers = vec![PlannedLayer {
            extrusions: vec![
                line(0.0, 0),
                flushable(10.0, Feature::Sparse, 1),
                flushable(20.0, Feature::Sparse, 1),
            ],
            ..layer(0, &[])
        }];
        let flush = FlushVolumes::Uniform(1.0);
        let mut purges = Purges::new(&layers, &flush);
        assert!(tower().depth(&layers, &purges).is_some());

        purges.absorb(&mut layers);

        assert!(purges.total().abs() < 1e-12);
        assert_eq!(tower().depth(&layers, &purges), None);
    }

    #[test]
    fn a_partly_absorbed_purge_needs_fewer_tower_rows() {
        let build = |flushable_infill: bool| {
            let mut layers = vec![PlannedLayer {
                extrusions: vec![
                    line(0.0, 0),
                    // 200 mm of infill: about 14 mm^3.
                    Extrusion {
                        points: vec![
                            Point2::from_mm(0.0, 0.0).expect("in range"),
                            Point2::from_mm(200.0, 0.0).expect("in range"),
                        ],
                        flushable: flushable_infill,
                        ..line(10.0, 1)
                    },
                ],
                ..layer(0, &[])
            }];
            let mut purges = Purges::new(&layers, &FlushVolumes::Uniform(20.0));
            purges.absorb(&mut layers);
            tower().depth(&layers, &purges).expect("purges left")
        };

        assert!(build(true) < build(false));
    }
}
