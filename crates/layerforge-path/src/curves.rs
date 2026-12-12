//! Curve infill: a Hilbert curve, which fills the plane in one unbroken
//! line, and spirals that wind outwards from the middle of an area, round
//! as Archimedes' or star-shaped like an octagram.

use std::f64::consts::{PI, TAU};

use layerforge_core::{Coord, ExPolygon, Point2};

use crate::infill::Frame;

/// The Hilbert curve's square spans at least this many units (2 m) each
/// way from the origin, more than any bed, so its cells line up on every
/// layer however large the area.
const HILBERT_REACH: i64 = 2_000_000_000;

/// Farthest a spiral's chords stray from the true curve, in units
/// (0.01 mm).
const SPIRAL_TOLERANCE: f64 = 10_000.0;

/// The octagram's inner corners lie this far out, as a share of its
/// outer ones.
const OCTAGRAM_INNER: f64 = 0.75;

/// The bounding box of an area's outlines as `[low x, low y, high x, high
/// y]` in the frame, or `None` for no area.
pub(crate) fn bounds(area: &[ExPolygon], frame: &Frame) -> Option<[i64; 4]> {
    let corners = area
        .iter()
        .flat_map(|region| region.contour.points())
        .map(|&point| frame.turn(point))
        .fold(
            [i64::MAX, i64::MAX, i64::MIN, i64::MIN],
            |[low_x, low_y, high_x, high_y], (x, y)| {
                [low_x.min(x), low_y.min(y), high_x.max(x), high_y.max(y)]
            },
        );
    (corners[0] <= corners[2]).then_some(corners)
}

/// The Hilbert curve through cells `pitch` units across, turned by the
/// frame's angle, over the area's bounding box.
///
/// The curve is the one on a fixed square round the origin, so its cells
/// stay put from layer to layer; only the part over the area is made.
/// Where the curve leaves the bounding box and comes back, the line
/// breaks.
///
/// # Arguments
///
/// * `area` - The area to cover; the lines are clipped to it later.
/// * `frame` - The direction the curve's grid is turned to.
/// * `pitch` - Distance between neighbouring lines, in units.
///
/// # Returns
///
/// Open polylines through the centres of the cells, in curve order.
pub(crate) fn hilbert_curve(area: &[ExPolygon], frame: &Frame, pitch: i64) -> Vec<Vec<Point2>> {
    let Some(target) = bounds(area, frame) else {
        return Vec::new();
    };
    let pitch = pitch.max(1);
    // An even order keeps the curve's corner square the same way round
    // whatever the order, so a finer pitch does not flip it.
    let mut order = 0_u32;
    while pitch.saturating_mul(1 << order) < 2 * HILBERT_REACH {
        order += 1;
    }
    order += order % 2;
    let side = pitch.saturating_mul(1 << order);
    let mut walk = HilbertWalk {
        target,
        frame,
        lines: Vec::new(),
        current: Vec::new(),
    };
    walk.square([-side / 2, -side / 2], [side, 0], [0, side], order);
    walk.finish()
}

/// The Hilbert curve being walked, square by square.
struct HilbertWalk<'a> {
    /// The box to cover, in the frame.
    target: [i64; 4],
    frame: &'a Frame,
    lines: Vec<Vec<Point2>>,
    /// The line being drawn, in the frame.
    current: Vec<[i64; 2]>,
}

impl HilbertWalk<'_> {
    /// Walk the square at `corner` spanned by `across` and `up`, `order`
    /// halvings above a single cell. The curve enters at `corner` and
    /// leaves at `corner + across`; each quarter is a smaller copy turned
    /// so the four join end to end.
    fn square(&mut self, corner: [i64; 2], across: [i64; 2], up: [i64; 2], order: u32) {
        let far = [corner[0] + across[0] + up[0], corner[1] + across[1] + up[1]];
        let [low_x, low_y, high_x, high_y] = self.target;
        let outside = corner[0].max(far[0]) < low_x
            || corner[0].min(far[0]) > high_x
            || corner[1].max(far[1]) < low_y
            || corner[1].min(far[1]) > high_y;
        if outside {
            self.break_line();
            return;
        }
        if order == 0 {
            let centre = [
                corner[0] + (across[0] + up[0]) / 2,
                corner[1] + (across[1] + up[1]) / 2,
            ];
            // A cell straight on from the last two replaces the last, so
            // straight runs are one segment.
            if let [.., before, last] = self.current.as_slice() {
                if (before[0] == last[0] && last[0] == centre[0])
                    || (before[1] == last[1] && last[1] == centre[1])
                {
                    self.current.pop();
                }
            }
            self.current.push(centre);
            return;
        }
        let half = |vector: [i64; 2]| [vector[0] / 2, vector[1] / 2];
        let (across, up) = (half(across), half(up));
        let add = |a: [i64; 2], b: [i64; 2]| [a[0] + b[0], a[1] + b[1]];
        let flip = |vector: [i64; 2]| [-vector[0], -vector[1]];
        self.square(corner, up, across, order - 1);
        self.square(add(corner, up), across, up, order - 1);
        self.square(add(add(corner, up), across), across, up, order - 1);
        self.square(
            add(add(corner, add(across, across)), up),
            flip(up),
            flip(across),
            order - 1,
        );
    }

    /// End the line being drawn, keeping it if it has a length.
    fn break_line(&mut self) {
        if self.current.len() > 1 {
            self.lines.push(
                self.current
                    .iter()
                    .map(|&[x, y]| self.frame.turn_back(x, y))
                    .collect(),
            );
        }
        self.current.clear();
    }

    fn finish(mut self) -> Vec<Vec<Point2>> {
        self.break_line();
        self.lines
    }
}

/// A spiral winding outwards from the middle of the area's bounding box
/// until it covers the box, drawn as chords that stray at most
/// [`SPIRAL_TOLERANCE`] from it.
///
/// # Arguments
///
/// * `area` - The area to cover; the line is clipped to it later.
/// * `pitch` - Distance between neighbouring turns, in units.
/// * `star` - Wind along an eight-pointed star rather than a circle.
///
/// # Returns
///
/// The spiral as one open polyline, or none for no area.
pub(crate) fn spiral(area: &[ExPolygon], pitch: i64, star: bool) -> Vec<Vec<Point2>> {
    let Some([low_x, low_y, high_x, high_y]) = bounds(area, &Frame::new(0.0)) else {
        return Vec::new();
    };
    #[allow(clippy::cast_precision_loss)]
    let (centre_x, centre_y, reach) = (
        f64::midpoint(low_x as f64, high_x as f64),
        f64::midpoint(low_y as f64, high_y as f64),
        (high_x as f64 - low_x as f64).hypot(high_y as f64 - low_y as f64) / 2.0,
    );
    #[allow(clippy::cast_precision_loss)]
    let pitch = pitch.max(1) as f64;
    let point = |radius: f64, angle: f64| {
        let (sin, cos) = angle.sin_cos();
        #[allow(clippy::cast_possible_truncation)]
        Point2::new(
            Coord::from_units((centre_x + radius * cos).round() as i64),
            Coord::from_units((centre_y + radius * sin).round() as i64),
        )
    };
    let mut points = vec![point(0.0, 0.0)];
    if star {
        // Sixteen corners a turn, outer and inner by turns. The turns
        // grow so the spacing averages `pitch` between the two.
        let growth = pitch * 2.0 / (1.0 + OCTAGRAM_INNER);
        let step = PI / 8.0;
        let mut corner = 1_u32;
        loop {
            let angle = f64::from(corner) * step;
            let outer = growth * angle / TAU;
            let radius = if corner % 2 == 0 {
                outer
            } else {
                outer * OCTAGRAM_INNER
            };
            points.push(point(radius, angle));
            // Done once even the inner corners lie past the box.
            if outer * OCTAGRAM_INNER > reach {
                break;
            }
            corner += 1;
        }
    } else {
        // A chord across angle `d` of a circle of radius `r` strays
        // `r * d^2 / 8` from it.
        let mut angle = 0.0_f64;
        loop {
            let radius = pitch * angle / TAU;
            let step = (8.0 * SPIRAL_TOLERANCE / radius.max(pitch))
                .sqrt()
                .min(PI / 4.0);
            angle += step;
            points.push(point(pitch * angle / TAU, angle));
            if pitch * angle / TAU > reach {
                break;
            }
        }
    }
    vec![points]
}

#[cfg(test)]
mod tests {
    use layerforge_core::{Polygon, union};

    use super::*;

    fn square(low: f64, high: f64) -> Vec<ExPolygon> {
        let corner = |x, y| Point2::from_mm(x, y).expect("in range");
        union(&[Polygon::new(vec![
            corner(low, low),
            corner(high, low),
            corner(high, high),
            corner(low, high),
        ])])
    }

    fn mm(value: f64) -> i64 {
        Coord::from_mm(value).expect("in range").units()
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
    fn hilbert_steps_one_cell_at_a_time_and_covers_the_box() {
        let area = square(10.0, 20.0);

        let lines = hilbert_curve(&area, &Frame::new(0.0), mm(1.0));

        // Each step runs straight along the grid, a whole number of
        // cells, and turns at every point.
        for line in &lines {
            for pair in line.windows(2) {
                let (dx, dy) = (
                    (pair[1].x.to_mm() - pair[0].x.to_mm()).abs(),
                    (pair[1].y.to_mm() - pair[0].y.to_mm()).abs(),
                );
                let cells = dx + dy;
                assert!(dx * dy < 1e-9 && (cells - cells.round()).abs() < 1e-6);
                assert!(cells >= 1.0 - 1e-6, "{dx} {dy}");
            }
            for three in line.windows(3) {
                let turns = (three[0].x == three[1].x) != (three[1].x == three[2].x);
                assert!(turns);
            }
        }
        // Every 1 mm cell of the 10 mm box is visited: about 1 mm of line
        // per square mm.
        assert!(length(&lines) >= 90.0);
    }

    #[test]
    fn hilbert_cells_stay_put_from_layer_to_layer() {
        let frame = Frame::new(0.3);
        let small: Vec<Point2> = hilbert_curve(&square(10.0, 12.0), &frame, mm(0.5)).concat();

        assert_ne!(small, Vec::<Point2>::new());
        // Every point of the small curve lies on the large one's lines,
        // which run along the grid.
        let on = |point: &Point2, pair: &[Point2]| {
            let between = |value: i64, a: i64, b: i64| a.min(b) <= value && value <= a.max(b);
            let (x, y) = (point.x.units(), point.y.units());
            let (a, b) = (pair[0], pair[1]);
            between(x, a.x.units(), b.x.units()) && between(y, a.y.units(), b.y.units())
        };
        let large: Vec<Vec<Point2>> = hilbert_curve(&square(0.0, 30.0), &frame, mm(0.5));
        assert!(small.iter().all(|point| {
            large
                .iter()
                .flat_map(|line| line.windows(2))
                .any(|pair| on(point, pair))
        }));
    }

    #[test]
    fn spirals_wind_out_past_the_box_at_the_pitch() {
        let area = square(0.0, 10.0);

        for star in [false, true] {
            let lines = spiral(&area, mm(1.0), star);

            assert_eq!(lines.len(), 1);
            let far = lines[0]
                .iter()
                .map(|point| (point.x.to_mm() - 5.0).hypot(point.y.to_mm() - 5.0))
                .fold(0.0, f64::max);
            assert!(far >= 50.0_f64.sqrt(), "{far}");
            // Turns 1 mm apart over a circle of radius r: about
            // pi r^2 / 1 mm of line.
            let expected = PI * far * far;
            let ratio = length(&lines) / expected;
            assert!((0.7..1.4).contains(&ratio), "{star} {ratio}");
        }
        assert_eq!(spiral(&[], mm(1.0), false), Vec::<Vec<Point2>>::new());
    }
}
