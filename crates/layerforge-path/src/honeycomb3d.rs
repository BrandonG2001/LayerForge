//! 3D honeycomb infill: the walls of a stack of truncated octahedra, the
//! cells that fill space round the points of a body-centred cubic lattice,
//! cut by each layer's plane.
//!
//! The lattice has points at the corners of cubes `a` across and at their
//! centres. A cell is everything nearer its point than any other. A layer
//! at height `z` sees two square grids of points: the corners, on the
//! nearest plane of corners, and the centres, offset half a cube each way,
//! on the nearest plane of centres. Measured in the layer, a point's
//! distance gains the square of its height from the layer, so the cells in
//! the layer are those of the two grids with that added weight.
//!
//! Corner cells and centre cells then meet along the diagonals
//! `|x| + |y| = c` round each corner point, with
//! `c = a/2 + (w_centre - w_corner) / a`; corner cells meet each other
//! along the half-way lines between corners where `c > a/2`, and centre
//! cells meet each other where `c < a/2`. As `z` rises, `c` swings between
//! `a/4` and `3a/4`: octagons with small diamonds between, an even grid of
//! diamonds, then the octagons round the centres.

use std::collections::HashMap;

use layerforge_core::{Coord, ExPolygon, Point2};

use crate::curves::bounds;
use crate::infill::Frame;

/// Cube size per line pitch. A diamond grid of cell `a` lays `2 sqrt 2 / a`
/// of line per unit area; the octagon layers lay about 85% of that, so
/// this keeps the average at one line per pitch.
pub(crate) const CELL_PER_PITCH: f64 = 2.6;

/// One straight wall between two cells, in frame units.
type Segment = [[i64; 2]; 2];

/// The cell walls at height `z` over the area's bounding box, turned by
/// the frame's angle, as long polylines.
///
/// # Arguments
///
/// * `area` - The area to cover; the lines are clipped to it later.
/// * `frame` - The direction the cubes are turned to.
/// * `pitch` - Distance between lines the density asks for, in units.
/// * `z` - The layer's height.
///
/// # Returns
///
/// Open polylines; walls meeting at a point are joined where they can be.
pub(crate) fn honeycomb_3d(
    area: &[ExPolygon],
    frame: &Frame,
    pitch: i64,
    z: Coord,
) -> Vec<Vec<Point2>> {
    let Some([low_x, low_y, high_x, high_y]) = bounds(area, frame) else {
        return Vec::new();
    };
    // An even cube size keeps every corner of the walls on whole units, so
    // walls from neighbouring cubes meet exactly.
    #[allow(clippy::cast_possible_truncation, clippy::cast_precision_loss)]
    let cell = (((pitch.max(1) as f64 * CELL_PER_PITCH) / 2.0).round() as i64).max(1) * 2;
    let reach = diagonal_reach(cell, z.units());
    let tiles = |low: i64, high: i64| low.div_euclid(cell) - 1..=high.div_euclid(cell) + 1;
    let mut segments = Vec::new();
    for column in tiles(low_x, high_x) {
        for row in tiles(low_y, high_y) {
            tile_walls(cell, reach, [column * cell, row * cell], &mut segments);
        }
    }
    chain(&segments)
        .into_iter()
        .map(|trail| {
            trail
                .into_iter()
                .map(|[x, y]| frame.turn_back(x, y))
                .collect()
        })
        .collect()
}

/// Where corner and centre cells meet at height `z`: the `c` of
/// `|x| + |y| = c` round each corner, from `a/4` to `3a/4`.
fn diagonal_reach(cell: i64, z: i64) -> i64 {
    #[allow(clippy::cast_precision_loss)]
    let (cell, z) = (cell as f64, z as f64);
    let corner_plane = (z / cell).round() * cell;
    let centre_plane = (z / cell - 0.5).round() * cell + cell / 2.0;
    let corner_weight = (z - corner_plane).powi(2);
    let centre_weight = (z - centre_plane).powi(2);
    #[allow(clippy::cast_possible_truncation)]
    let reach = (cell / 2.0 + (centre_weight - corner_weight) / cell).round() as i64;
    reach
}

/// The walls belonging to the cube whose corner point is at `corner`: the
/// four diagonals round it, the walls it shares with the corner cells to
/// its right and above, and those the centre cell up and to its right
/// shares with the centre cells to its right and above.
fn tile_walls(cell: i64, reach: i64, corner: [i64; 2], segments: &mut Vec<Segment>) {
    let half = cell / 2;
    let [x0, y0] = corner;
    // The diagonals, from the axis or the cube's edge to the edge or axis.
    let (near, far) = ((reach - half).max(0), reach.min(half));
    if near < far {
        for (sign_x, sign_y) in [(1, 1), (-1, 1), (-1, -1), (1, -1)] {
            segments.push([
                [x0 + sign_x * near, y0 + sign_y * (reach - near)],
                [x0 + sign_x * far, y0 + sign_y * (reach - far)],
            ]);
        }
    }
    // Corner cells meeting half-way between corners.
    let corner_wall = reach - half;
    if corner_wall > 0 {
        segments.push([[x0 + half, y0 - corner_wall], [x0 + half, y0 + corner_wall]]);
        segments.push([[x0 - corner_wall, y0 + half], [x0 + corner_wall, y0 + half]]);
    }
    // Centre cells meeting along the lines through the corners.
    let centre_wall = half - reach;
    if centre_wall > 0 {
        let (centre_x, centre_y) = (x0 + half, y0 + half);
        segments.push([
            [x0 + cell, centre_y - centre_wall],
            [x0 + cell, centre_y + centre_wall],
        ]);
        segments.push([
            [centre_x - centre_wall, y0 + cell],
            [centre_x + centre_wall, y0 + cell],
        ]);
    }
}

/// Join segments that share ends into trails, each segment used once.
fn chain(segments: &[Segment]) -> Vec<Vec<[i64; 2]>> {
    // Which segments end at each point.
    let mut ends: HashMap<[i64; 2], Vec<usize>> = HashMap::with_capacity(segments.len() * 2);
    for (index, segment) in segments.iter().enumerate() {
        for &end in segment {
            ends.entry(end).or_default().push(index);
        }
    }
    let mut used = vec![false; segments.len()];
    // The next unused segment at `point`, and its other end.
    let step = |point: [i64; 2], used: &mut [bool]| {
        let index = *ends.get(&point)?.iter().find(|&&index| !used[index])?;
        used[index] = true;
        let [a, b] = segments[index];
        Some(if a == point { b } else { a })
    };
    let mut trails = Vec::new();
    for start in 0..segments.len() {
        if used[start] {
            continue;
        }
        used[start] = true;
        let [first, second] = segments[start];
        let mut forward = vec![first, second];
        while let Some(next) = step(forward[forward.len() - 1], &mut used) {
            forward.push(next);
        }
        let mut backward = vec![first];
        while let Some(next) = step(backward[backward.len() - 1], &mut used) {
            backward.push(next);
        }
        backward.reverse();
        backward.extend_from_slice(&forward[1..]);
        trails.push(backward);
    }
    trails
}

#[cfg(test)]
mod tests {
    use layerforge_core::{Polygon, union};

    use super::*;

    fn mm(value: f64) -> Coord {
        Coord::from_mm(value).expect("in range")
    }

    fn square(side: f64) -> Vec<ExPolygon> {
        let corner = |x, y| Point2::from_mm(x, y).expect("in range");
        union(&[Polygon::new(vec![
            corner(0.0, 0.0),
            corner(side, 0.0),
            corner(side, side),
            corner(0.0, side),
        ])])
    }

    fn length(lines: &[Vec<Point2>]) -> f64 {
        lines
            .iter()
            .flat_map(|line| line.windows(2))
            .map(|pair| {
                (pair[1].x.to_mm() - pair[0].x.to_mm()).hypot(pair[1].y.to_mm() - pair[0].y.to_mm())
            })
            .sum()
    }

    #[test]
    fn the_diagonals_swing_through_a_cube() {
        let cell = 4_000_000;

        let reaches: Vec<i64> = [0, 1, 2, 3, 4]
            .map(|quarter| diagonal_reach(cell, quarter * cell / 4))
            .to_vec();

        // Octagons round the corners, diamonds, octagons round the
        // centres, diamonds, and round again.
        assert_eq!(
            reaches,
            [3_000_000, 2_000_000, 1_000_000, 2_000_000, 3_000_000]
        );
    }

    #[test]
    fn walls_join_into_long_lines_of_about_the_density() {
        let area = square(40.0);
        let pitch = mm(2.0).units();

        for z in [0.0, 1.3, 2.6, 3.9] {
            let lines = honeycomb_3d(&area, &Frame::new(0.0), pitch, mm(z));

            // About one line per pitch over the bounding box's tiles,
            // which reach a cube past it on every side.
            let cell: f64 = 5.2;
            let tiles_side = (40.0 / cell).floor() + 3.0;
            let covered = length(&lines) * 2.0 / (tiles_side * cell).powi(2);
            assert!((0.8..1.1).contains(&covered), "{z} {covered}");
            // Few lines: walls meeting end to end are one line. Where three
            // walls meet at every octagon corner, a tile's six walls need
            // at least two lines; past the edges, a few more.
            let segments: usize = lines.iter().map(|line| line.len() - 1).sum();
            assert!(lines.len() * 5 < segments * 2, "{} {segments}", lines.len());
        }
    }

    #[test]
    fn the_pattern_changes_with_height_and_repeats_each_cube() {
        let area = square(20.0);
        let pitch = mm(2.0).units();
        let at = |z| honeycomb_3d(&area, &Frame::new(0.0), pitch, mm(z));

        assert_ne!(at(0.0), at(1.3));
        // The cube is 5.2 mm tall.
        assert_eq!(at(0.4), at(5.6));
    }
}
