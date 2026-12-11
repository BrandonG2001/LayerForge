//! Fitting circular arcs to printed lines, so curves can be written as
//! `G2`/`G3` moves instead of many short straight ones.
//!
//! From a point on a line, the longest run of points that a circle passes
//! within the tolerance of is found by galloping (trying 4, 8, 16, ...
//! points) and then bisecting, so a run of `k` points costs `O(k log k)`.
//! The circle is the one through the run's first, middle and last points;
//! every point must lie on it, and every chord between them must sag from
//! it, within the tolerance.

use std::f64::consts::PI;

use layerforge_core::Point2;

/// Fewest straight segments an arc replaces.
const MIN_SEGMENTS: usize = 3;
/// Largest radius in mm written as an arc; flatter curves stay straight,
/// where rounding the centre would move the arc more than it saves.
const MAX_RADIUS: f64 = 500.0;
/// Largest sweep in radians: short of a full turn, whose start and end
/// would meet and leave the firmware no way to tell the arc's length.
const MAX_SWEEP: f64 = 1.5 * PI;

/// An arc through `points[start..=end]` of a line.
#[derive(Debug, Clone, Copy, PartialEq)]
pub(crate) struct Arc {
    /// Index of the arc's last point.
    pub end: usize,
    /// Centre in mm.
    pub centre: [f64; 2],
    /// Whether it turns clockwise (`G2`); otherwise counter-clockwise
    /// (`G3`).
    pub clockwise: bool,
}

/// The longest arc starting at `points[start]`, if one replaces at least
/// [`MIN_SEGMENTS`] segments.
///
/// # Arguments
///
/// * `points` - The line's points.
/// * `start` - Where the arc starts.
/// * `tolerance` - How far in mm the arc may stray from the points and
///   the straight segments between them.
pub(crate) fn fit_arc(points: &[Point2], start: usize, tolerance: f64) -> Option<Arc> {
    let last = points.len().checked_sub(1)?;
    // Too short a line fails here, its end being too close to `start`.
    let shortest = start + MIN_SEGMENTS;
    let mut good = fit(points, start, shortest.min(last), tolerance)?;
    // Gallop: double the run until it fails or the line ends.
    let mut span = MIN_SEGMENTS;
    let mut failed = None;
    while good.end < last {
        span *= 2;
        let end = (start + span).min(last);
        let Some(arc) = fit(points, start, end, tolerance) else {
            failed = Some(end);
            break;
        };
        good = arc;
    }
    // Bisect between the longest good run and the shortest failed one.
    if let Some(mut bad) = failed {
        while bad - good.end > 1 {
            let middle = good.end + (bad - good.end) / 2;
            match fit(points, start, middle, tolerance) {
                Some(arc) => good = arc,
                None => bad = middle,
            }
        }
    }
    Some(good)
}

/// The arc through `points[start..=end]`, if they all follow one within
/// `tolerance`.
fn fit(points: &[Point2], start: usize, end: usize, tolerance: f64) -> Option<Arc> {
    if end < start + MIN_SEGMENTS {
        return None;
    }
    let mm = |index: usize| {
        let point = points[index];
        [point.x.to_mm(), point.y.to_mm()]
    };
    let centre = circumcentre(mm(start), mm(usize::midpoint(start, end)), mm(end))?;
    let offset = |point: [f64; 2]| [point[0] - centre[0], point[1] - centre[1]];
    let first = offset(mm(start));
    let radius = first[0].hypot(first[1]);
    if radius > MAX_RADIUS {
        return None;
    }
    let mut sweep = 0.0;
    let mut previous = first;
    for index in start + 1..=end {
        let here = offset(mm(index));
        if (here[0].hypot(here[1]) - radius).abs() > tolerance {
            return None;
        }
        // The signed angle turned from the previous point; every step must
        // turn the same way.
        let cross = previous[0] * here[1] - previous[1] * here[0];
        let dot = previous[0] * here[0] + previous[1] * here[1];
        let step = cross.atan2(dot);
        if step.abs() < 1e-12 || step * sweep < 0.0 {
            return None;
        }
        // The chord sags from the arc by its sagitta.
        let half_chord = (here[0] - previous[0]).hypot(here[1] - previous[1]) / 2.0;
        let sagitta = radius - (radius * radius - half_chord * half_chord).max(0.0).sqrt();
        if sagitta > tolerance {
            return None;
        }
        sweep += step;
        previous = here;
    }
    (sweep.abs() <= MAX_SWEEP).then_some(Arc {
        end,
        centre,
        clockwise: sweep < 0.0,
    })
}

/// Centre of the circle through three points, or `None` when they lie on
/// a line.
fn circumcentre(a: [f64; 2], b: [f64; 2], c: [f64; 2]) -> Option<[f64; 2]> {
    // Work relative to `a` to keep the numbers small.
    let (bx, by) = (b[0] - a[0], b[1] - a[1]);
    let (cx, cy) = (c[0] - a[0], c[1] - a[1]);
    let determinant = 2.0 * (bx * cy - by * cx);
    if determinant.abs() < 1e-12 {
        return None;
    }
    let b2 = bx * bx + by * by;
    let c2 = cx * cx + cy * cy;
    Some([
        a[0] + (cy * b2 - by * c2) / determinant,
        a[1] + (bx * c2 - cx * b2) / determinant,
    ])
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Points on a circle of `radius` round (10, 10), from `from` turning
    /// by `step` radians each.
    fn circle(radius: f64, from: f64, step: f64, count: usize) -> Vec<Point2> {
        (0..count)
            .map(|index| {
                // `as` turns the count into a float exactly here.
                #[expect(clippy::cast_precision_loss)]
                let angle = from + step * index as f64;
                Point2::from_mm(10.0 + radius * angle.cos(), 10.0 + radius * angle.sin())
                    .expect("in range")
            })
            .collect()
    }

    #[test]
    fn a_curve_is_one_arc() {
        let points = circle(5.0, 0.0, 0.1, 30);

        let arc = fit_arc(&points, 0, 0.01).expect("an arc");

        assert_eq!(arc.end, 29);
        assert!(!arc.clockwise);
        assert!((arc.centre[0] - 10.0).abs() < 1e-3 && (arc.centre[1] - 10.0).abs() < 1e-3);
        let reversed: Vec<Point2> = points.iter().rev().copied().collect();
        assert!(fit_arc(&reversed, 0, 0.01).expect("an arc").clockwise);
    }

    #[test]
    fn the_arc_stops_where_the_curve_does() {
        let mut points = circle(5.0, 0.0, 0.1, 20);
        let end = points[19];
        points.extend((1..10).map(|step| {
            Point2::from_mm(end.x.to_mm() + f64::from(step), end.y.to_mm()).expect("in range")
        }));

        let arc = fit_arc(&points, 0, 0.01).expect("an arc");

        assert_eq!(arc.end, 19);
    }

    #[test]
    fn straight_lines_and_short_runs_are_not_arcs() {
        let line: Vec<Point2> = (0..10)
            .map(|x| Point2::from_mm(f64::from(x), 0.0).expect("in range"))
            .collect();
        let short = circle(5.0, 0.0, 0.1, 3);

        assert_eq!(fit_arc(&line, 0, 0.01), None);
        assert_eq!(fit_arc(&short, 0, 0.01), None);
    }

    #[test]
    fn coarse_chords_and_full_turns_are_refused() {
        // 0.5 rad chords on a 5 mm circle sag 0.156 mm.
        let coarse = circle(5.0, 0.0, 0.5, 8);
        let full = circle(5.0, 0.0, 0.1, 70);

        assert_eq!(fit_arc(&coarse, 0, 0.01), None);
        let arc = fit_arc(&full, 0, 0.01).expect("an arc");
        // At most three quarters of a turn: 0.1 rad steps, 47 of them.
        assert_eq!(arc.end, 47);
    }

    #[test]
    fn the_circle_through_three_points() {
        let centre = circumcentre([0.0, 0.0], [1.0, 1.0], [2.0, 0.0]).expect("a circle");

        assert!((centre[0] - 1.0).abs() < 1e-12 && centre[1].abs() < 1e-12);
        assert_eq!(circumcentre([0.0, 0.0], [1.0, 0.0], [2.0, 0.0]), None);
    }
}
