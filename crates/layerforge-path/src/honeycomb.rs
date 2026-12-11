//! Honeycomb infill: hexagonal cells drawn as pairs of wavy lines.
//!
//! The cells are hexagons with a point up and down, in rows `1.5 a` apart
//! for side `a`, each row shifted half a cell across from the last. Each
//! wavy line runs up the pattern, climbing one cell's upright wall in every
//! row and slanting across to the next. Two lines meet at every upright
//! wall, one on each side of it and a line spacing apart, so they lie side
//! by side instead of on top of each other; the slanted walls are drawn
//! once.

use layerforge_core::{ExPolygon, Point2};

use crate::infill::Frame;

/// The honeycomb's lines over the bounding box of `area`, in a frame.
///
/// # Arguments
///
/// * `area` - Only its bounding box is used: the lines still need
///   clipping to it.
/// * `frame` - The frame whose Y axis the cells' upright walls follow.
/// * `side` - Side of a cell, in units.
/// * `gap` - Distance between the two lines along an upright wall, in
///   units.
///
/// # Returns
///
/// Open polylines, every other one running downwards so that neighbours
/// can be printed back and forth.
pub(crate) fn honeycomb_lines(
    area: &[ExPolygon],
    frame: &Frame,
    side: f64,
    gap: f64,
) -> Vec<Vec<Point2>> {
    #[allow(clippy::cast_precision_loss)]
    let (low_x, low_y, high_x, high_y) = area
        .iter()
        .flat_map(|region| region.contour.points())
        .map(|&point| frame.turn(point))
        .fold(
            (
                f64::INFINITY,
                f64::INFINITY,
                f64::NEG_INFINITY,
                f64::NEG_INFINITY,
            ),
            |(x0, y0, x1, y1), (x, y)| {
                let (x, y) = (x as f64, y as f64);
                (x0.min(x), y0.min(y), x1.max(x), y1.max(y))
            },
        );
    if low_x > high_x || side <= 0.0 {
        return Vec::new();
    }
    // Cell width, half of it, and the distance between rows.
    let width = 3.0_f64.sqrt() * side;
    let half = width / 2.0;
    let row_pitch = 1.5 * side;
    // Whole cells and rows covering the box, with one to spare each side.
    #[allow(clippy::cast_possible_truncation)]
    let span = |low: f64, high: f64, pitch: f64| {
        ((low / pitch).floor() as i64 - 1)..=((high / pitch).ceil() as i64 + 1)
    };
    let rows = span(low_y, high_y, row_pitch);
    let mut lines = Vec::new();
    for column in span(low_x, high_x, width) {
        #[allow(clippy::cast_precision_loss)]
        let base = column as f64 * width;
        // The line on the left of a cell, then the one on its right. On
        // even rows they meet at the cell's middle column, on odd rows each
        // meets the neighbouring cell's line at the cell's edge.
        for right in [false, true] {
            let mut points = Vec::new();
            for row in rows.clone() {
                let x = match (right, row.rem_euclid(2) == 0) {
                    (false, true) => base + half - gap / 2.0,
                    (false, false) => base + gap / 2.0,
                    (true, true) => base + half + gap / 2.0,
                    (true, false) => base + width - gap / 2.0,
                };
                #[allow(clippy::cast_precision_loss)]
                let middle = row as f64 * row_pitch;
                for y in [middle - side / 2.0, middle + side / 2.0] {
                    #[allow(clippy::cast_possible_truncation)]
                    points.push(frame.turn_back(x.round() as i64, y.round() as i64));
                }
            }
            if lines.len() % 2 == 1 {
                points.reverse();
            }
            lines.push(points);
        }
    }
    lines
}

#[cfg(test)]
mod tests {
    use layerforge_core::{Polygon, union};

    use super::*;

    #[test]
    fn neighbouring_lines_meet_a_gap_apart_and_cells_are_hexagons() {
        let corner = |x, y| Point2::from_mm(x, y).expect("in range");
        let square = union(&[Polygon::new(vec![
            corner(0.0, 0.0),
            corner(20.0, 0.0),
            corner(20.0, 20.0),
            corner(0.0, 20.0),
        ])]);
        let (side, gap) = (3e6, 4e5);

        let lines = honeycomb_lines(&square, &Frame::new(0.0), side, gap);

        assert!(lines.len() >= 4);
        // Every line climbs one upright wall of length `side` per row, and
        // slants between rows by `1.5 side - side` up and about half a
        // cell across.
        let upright = |line: &Vec<Point2>| {
            line.windows(2)
                .filter(|pair| pair[0].x == pair[1].x)
                .map(|pair| (pair[1].y.units() - pair[0].y.units()).abs())
                .collect::<Vec<i64>>()
        };
        #[allow(clippy::cast_possible_truncation)]
        let side_units = side as i64;
        assert!(
            upright(&lines[0])
                .iter()
                .all(|&length| (length - side_units).abs() <= 1)
        );
        // The left and right lines of a cell meet a gap apart on even rows.
        let gaps: Vec<i64> = lines[0]
            .iter()
            .zip(lines[1].iter().rev())
            .filter(|(left, right)| left.y == right.y)
            .map(|(left, right)| right.x.units() - left.x.units())
            .collect();
        #[allow(clippy::cast_possible_truncation)]
        let gap_units = gap as i64;
        assert!(gaps.iter().any(|&apart| (apart - gap_units).abs() <= 1));
    }

    #[test]
    fn nothing_to_fill_gives_no_lines() {
        assert_eq!(
            honeycomb_lines(&[], &Frame::new(0.0), 1e6, 1e5),
            Vec::<Vec<Point2>>::new()
        );
    }
}
