//! Gyroid infill: the curves where a layer's plane cuts the gyroid, the
//! triply periodic surface `sin x cos y + sin y cos z + sin z cos x = 0`
//! (Schoen, 1970).
//!
//! The surface's value is sampled on a square grid over the area and its
//! zero line traced with marching squares (Lorensen and Cline, 1987, in two
//! dimensions): each grid edge whose ends have opposite signs holds one
//! point of the curve, placed by linear interpolation, and each cell joins
//! its two (or, at a saddle, four) such points into segments. Segments that
//! share an edge point are chained into polylines. The grid sits at fixed
//! positions on the bed, so neighbouring layers line up.

use std::f64::consts::TAU;

use layerforge_core::{Coord, ExPolygon, Point2};

/// Grid cells per period of the gyroid. Sixteen keeps the traced curve
/// within about 0.3% of a period of the true one.
const CELLS_PER_PERIOD: i64 = 16;

/// No segment, in the table of segments at each grid edge.
const NONE: u32 = u32::MAX;

/// The gyroid's curves on one layer, over the bounding box of `area`.
///
/// # Arguments
///
/// * `area` - Only its bounding box is used: the curves still need
///   clipping to it.
/// * `period` - Length in units of one period of the gyroid.
/// * `z` - Height of the layer.
///
/// # Returns
///
/// Open polylines; a closed curve comes back with its first point
/// repeated at the end.
pub(crate) fn gyroid_curves(area: &[ExPolygon], period: i64, z: Coord) -> Vec<Vec<Point2>> {
    let Some(grid) = Grid::new(area, period, z) else {
        return Vec::new();
    };
    grid.curves()
}

/// Samples of the gyroid on a grid over an area.
struct Grid {
    /// Grid spacing in units.
    step: i64,
    /// Grid index of the first column and row: node `(i, j)` is at
    /// `((first_column + i) * step, (first_row + j) * step)`.
    first_column: i64,
    first_row: i64,
    /// Cells across and up; nodes are one more each way.
    columns: usize,
    rows: usize,
    /// The surface's value at each node, row by row.
    values: Vec<f64>,
}

impl Grid {
    /// Sample the gyroid at height `z` over the bounding box of `area`,
    /// one cell beyond it on every side.
    fn new(area: &[ExPolygon], period: i64, z: Coord) -> Option<Self> {
        let step = (period / CELLS_PER_PERIOD).max(1);
        let (low_x, low_y, high_x, high_y) =
            area.iter().flat_map(|region| region.contour.points()).fold(
                (i64::MAX, i64::MAX, i64::MIN, i64::MIN),
                |(x0, y0, x1, y1), point| {
                    let (x, y) = (point.x.units(), point.y.units());
                    (x0.min(x), y0.min(y), x1.max(x), y1.max(y))
                },
            );
        if low_x > high_x {
            return None;
        }
        let first_column = low_x.div_euclid(step) - 1;
        let first_row = low_y.div_euclid(step) - 1;
        let columns = usize::try_from(high_x.div_euclid(step) + 2 - first_column).ok()?;
        let rows = usize::try_from(high_y.div_euclid(step) + 2 - first_row).ok()?;
        // Radians per unit of length.
        #[allow(clippy::cast_precision_loss)]
        let scale = TAU / period as f64;
        // `sin x cos y + sin y cos z + sin z cos x` splits into terms of one
        // axis each, so sines and cosines are found once per column and
        // row, not once per node.
        #[allow(clippy::cast_precision_loss)]
        let angles = |first: i64, count: usize| -> Vec<(f64, f64)> {
            (0..=count)
                .map(|index| {
                    let index = i64::try_from(index).expect("grid indices fit in i64");
                    ((first + index) * step) as f64 * scale
                })
                .map(f64::sin_cos)
                .collect()
        };
        let across = angles(first_column, columns);
        let up = angles(first_row, rows);
        #[allow(clippy::cast_precision_loss)]
        let (sin_z, cos_z) = (z.units() as f64 * scale).sin_cos();
        let mut values = Vec::with_capacity((columns + 1) * (rows + 1));
        for &(sin_y, cos_y) in &up {
            values.extend(
                across
                    .iter()
                    .map(|&(sin_x, cos_x)| sin_x * cos_y + sin_y * cos_z + sin_z * cos_x),
            );
        }
        Some(Self {
            step,
            first_column,
            first_row,
            columns,
            rows,
            values,
        })
    }

    /// The value at node `(column, row)`.
    fn value(&self, column: usize, row: usize) -> f64 {
        self.values[row * (self.columns + 1) + column]
    }

    /// Index of the horizontal edge from node `(column, row)` to the right.
    fn across_edge(&self, column: usize, row: usize) -> usize {
        row * self.columns + column
    }

    /// Index of the vertical edge from node `(column, row)` upwards.
    fn up_edge(&self, column: usize, row: usize) -> usize {
        self.columns * (self.rows + 1) + row * (self.columns + 1) + column
    }

    /// Where the curve crosses an edge, by linear interpolation.
    fn crossing(&self, edge: usize) -> Point2 {
        let across_edges = self.columns * (self.rows + 1);
        // The edge's start node, and whether it runs across (else up).
        let (column, row, across) = if edge < across_edges {
            (edge % self.columns, edge / self.columns, true)
        } else {
            let edge = edge - across_edges;
            (edge % (self.columns + 1), edge / (self.columns + 1), false)
        };
        let (to_column, to_row) = if across {
            (column + 1, row)
        } else {
            (column, row + 1)
        };
        let (start, end) = (self.value(column, row), self.value(to_column, to_row));
        // How far along the edge the value passes zero, in units.
        #[allow(clippy::cast_possible_truncation, clippy::cast_precision_loss)]
        let shift = (start / (start - end) * self.step as f64).round() as i64;
        let position = |first: i64, index: usize, moves: bool| {
            let index = i64::try_from(index).expect("grid indices fit in i64");
            Coord::from_units((first + index) * self.step + if moves { shift } else { 0 })
        };
        Point2::new(
            position(self.first_column, column, across),
            position(self.first_row, row, !across),
        )
    }

    /// Trace the zero line into polylines.
    fn curves(&self) -> Vec<Vec<Point2>> {
        let edge_count = self.columns * (self.rows + 1) + self.rows * (self.columns + 1);
        // The segments of each cell, as the two edges they join.
        let mut segments: Vec<(usize, usize)> = Vec::new();
        for row in 0..self.rows {
            for column in 0..self.columns {
                self.cell_segments(column, row, &mut segments);
            }
        }
        // The (at most two) segments at each edge.
        let mut at_edge = vec![[NONE; 2]; edge_count];
        for (index, &(a, b)) in segments.iter().enumerate() {
            let index = u32::try_from(index).expect("fewer than 4 billion segments per layer");
            for edge in [a, b] {
                let slot = usize::from(at_edge[edge][0] != NONE);
                at_edge[edge][slot] = index;
            }
        }
        let mut used = vec![false; segments.len()];
        let mut curves = Vec::new();
        // Open curves first, from their ends at the grid's border, then
        // the closed ones that remain.
        let ends =
            (0..edge_count).filter(|&edge| at_edge[edge][0] != NONE && at_edge[edge][1] == NONE);
        let starts: Vec<(usize, usize)> = ends
            .map(|edge| (edge, at_edge[edge][0] as usize))
            .chain(
                segments
                    .iter()
                    .enumerate()
                    .map(|(index, &(a, _))| (a, index)),
            )
            .collect();
        for (edge, segment) in starts {
            if used[segment] {
                continue;
            }
            let mut points = vec![self.crossing(edge)];
            let (mut edge, mut segment) = (edge, segment);
            loop {
                used[segment] = true;
                let (a, b) = segments[segment];
                edge = if a == edge { b } else { a };
                points.push(self.crossing(edge));
                let next = at_edge[edge]
                    .iter()
                    .map(|&index| index as usize)
                    .find(|&index| index != NONE as usize && !used[index]);
                match next {
                    Some(index) => segment = index,
                    None => break,
                }
            }
            curves.push(points);
        }
        curves
    }

    /// Add the segments of cell `(column, row)` to `segments`.
    fn cell_segments(&self, column: usize, row: usize, segments: &mut Vec<(usize, usize)>) {
        let corners = [
            self.value(column, row),
            self.value(column + 1, row),
            self.value(column + 1, row + 1),
            self.value(column, row + 1),
        ];
        let positive = corners.map(|value| value >= 0.0);
        // Most cells hold no curve: skip them before finding edge indices.
        if positive.iter().all(|&sign| sign == positive[0]) {
            return;
        }
        // The cell's edges in order round it, each between two corners:
        // bottom, right, top, left.
        let edges = [
            self.across_edge(column, row),
            self.up_edge(column + 1, row),
            self.across_edge(column, row + 1),
            self.up_edge(column, row),
        ];
        // The sides the curve crosses, in a fixed array to avoid allocating.
        let mut crossed = [0; 4];
        let mut count = 0;
        for side in 0..4 {
            if positive[side] != positive[(side + 1) % 4] {
                crossed[count] = side;
                count += 1;
            }
        }
        match crossed[..count] {
            [a, b] => segments.push((edges[a], edges[b])),
            [_, _, _, _] => {
                // A saddle: the curve passes either side of the centre. If
                // the centre has the bottom left corner's sign, the curves
                // cut off the bottom right and top left corners.
                let centre = corners.iter().sum::<f64>() / 4.0;
                if (centre >= 0.0) == positive[0] {
                    segments.push((edges[0], edges[1]));
                    segments.push((edges[2], edges[3]));
                } else {
                    segments.push((edges[3], edges[0]));
                    segments.push((edges[1], edges[2]));
                }
            }
            _ => {}
        }
    }
}

#[cfg(test)]
mod tests {
    use layerforge_core::{Polygon, union};

    use super::*;

    fn square(size: f64) -> Vec<ExPolygon> {
        let corner = |x, y| Point2::from_mm(x, y).expect("in range");
        union(&[Polygon::new(vec![
            corner(0.0, 0.0),
            corner(size, 0.0),
            corner(size, size),
            corner(0.0, size),
        ])])
    }

    fn gyroid(x: f64, y: f64, z: f64, period: f64) -> f64 {
        let scale = TAU / period;
        let (x, y, z) = (x * scale, y * scale, z * scale);
        x.sin() * y.cos() + y.sin() * z.cos() + z.sin() * x.cos()
    }

    #[test]
    fn curves_lie_on_the_gyroid() {
        let period = Coord::from_mm(5.0).expect("in range");

        for z in [0.0, 0.7, 1.9, 3.3] {
            let curves = gyroid_curves(
                &square(20.0),
                period.units(),
                Coord::from_mm(z).expect("in range"),
            );

            assert_ne!(curves, Vec::<Vec<Point2>>::new());
            // The gyroid's slope is at most about 2 per radian, so a point
            // 1% of a period off the curve gives a value of about 0.1.
            for point in curves.iter().flatten() {
                let value = gyroid(point.x.to_mm(), point.y.to_mm(), z, 5.0);
                assert!(value.abs() < 0.03, "{value} at z = {z}");
            }
        }
    }

    #[test]
    fn curves_are_continuous() {
        let period = Coord::from_mm(5.0).expect("in range");

        let curves = gyroid_curves(
            &square(20.0),
            period.units(),
            Coord::from_mm(1.2).expect("in range"),
        );

        // Consecutive points are at most a cell's diagonal apart.
        let step = 5.0 / 16.0;
        for curve in &curves {
            assert!(curve.len() >= 2);
            for pair in curve.windows(2) {
                let gap = (pair[1].x.to_mm() - pair[0].x.to_mm())
                    .hypot(pair[1].y.to_mm() - pair[0].y.to_mm());
                assert!(gap <= step * 2.0_f64.sqrt() + 1e-6);
            }
        }
    }

    #[test]
    fn nothing_to_fill_gives_no_curves() {
        assert_eq!(
            gyroid_curves(&[], 1_000_000, Coord::default()),
            Vec::<Vec<Point2>>::new()
        );
    }
}
