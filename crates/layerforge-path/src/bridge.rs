//! Which way bridges run: across the gap, so each line starts and ends on
//! something printed below.

use layerforge_core::{Coord, ExPolygon, OffsetJoin, intersection, offset};

use crate::infill::{Frame, Row, sweeps};

/// Directions tried, in degrees apart over half a turn.
const ANGLE_STEP_DEG: f64 = 5.0;

/// Scanlines across the widest bridge, at most, when scoring a direction.
const SCORE_LINES: i64 = 64;

/// Two directions whose share of anchored lines differs by less than this
/// count as equal, and the one with shorter lines wins. Lengths are
/// compared by their median, which the few lines cut short where the
/// bridge's own corners clip them do not drag down.
const SHARE_TIE: f64 = 0.02;

/// The direction, in degrees anticlockwise from +X, in which lines over a
/// bridge best rest on `support` at both ends: the one with the largest
/// share of lines anchored at both ends, and, among those about as good,
/// the shortest lines.
///
/// # Arguments
///
/// * `bridge` - One bridge island.
/// * `support` - What the layer below prints solid.
/// * `width` - The bridge lines' width: a line's end is anchored if the
///   support lies within a width past it.
///
/// # Returns
///
/// The direction, or `None` if nothing below touches the bridge.
pub(crate) fn bridge_angle(bridge: &ExPolygon, support: &[ExPolygon], width: Coord) -> Option<f64> {
    let reach = Coord::from_units(2 * width.units());
    let near = offset(std::slice::from_ref(bridge), reach, OffsetJoin::Miter);
    let anchors = intersection(&near, support);
    if anchors.is_empty() {
        return None;
    }
    let spacing = score_spacing(bridge, width);
    let margin = width.units();
    let mut best: Option<(f64, f64, f64)> = None;
    #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
    let steps = (180.0 / ANGLE_STEP_DEG).round() as u32;
    for step in 0..steps {
        let degrees = f64::from(step) * ANGLE_STEP_DEG;
        let frame = Frame::new(degrees.to_radians());
        let lines = rows(std::slice::from_ref(bridge), &frame, spacing);
        let held = rows(&anchors, &frame, spacing);
        let Some((share, median)) = score(&lines, &held, margin) else {
            continue;
        };
        let better = best.is_none_or(|(best_share, best_median, _)| {
            share > best_share + SHARE_TIE
                || (share > best_share - SHARE_TIE && median < best_median)
        });
        if better {
            best = Some((share, median, degrees));
        }
    }
    best.and_then(|(share, _, degrees)| (share > 0.0).then_some(degrees))
}

/// Scanline spacing for scoring: the line width, or wider on a large
/// bridge so it gets no more than [`SCORE_LINES`] lines.
fn score_spacing(bridge: &ExPolygon, width: Coord) -> i64 {
    let (low, high) = bridge.contour.points().iter().fold(
        ((i64::MAX, i64::MAX), (i64::MIN, i64::MIN)),
        |(low, high), point| {
            let (x, y) = (point.x.units(), point.y.units());
            ((low.0.min(x), low.1.min(y)), (high.0.max(x), high.1.max(y)))
        },
    );
    let size = (high.0 - low.0).max(high.1 - low.1);
    (size / SCORE_LINES).max(width.units()).max(1)
}

/// The stretches of an area along scanlines at multiples of `spacing` in
/// a frame, so two areas' rows line up.
fn rows(area: &[ExPolygon], frame: &Frame, spacing: i64) -> Vec<Row> {
    sweeps(area, frame, spacing, 0, false)
        .iter()
        .flat_map(|sweep| sweep.rows(&sweep.crossings()))
        .collect()
}

/// The share of `lines` with both ends within `margin` of `held`, and the
/// median length of those that are; `None` with no lines.
fn score(lines: &[Row], held: &[Row], margin: i64) -> Option<(f64, f64)> {
    let mut count = 0_u32;
    let mut anchored: Vec<i64> = Vec::new();
    for (y, stretches) in lines {
        // `binary_search_by_key` finds the anchors' row at the same height,
        // as both are sorted by it.
        let support = held
            .binary_search_by_key(y, |(row_y, _)| *row_y)
            .map_or(&[][..], |index| held[index].1.as_slice());
        let holds = |x: i64| {
            support
                .iter()
                .any(|&(start, end)| start - margin <= x && x <= end + margin)
        };
        for &(start, end) in stretches {
            count += 1;
            if holds(start) && holds(end) {
                anchored.push(end - start);
            }
        }
    }
    if count == 0 {
        return None;
    }
    let middle = anchored.len() / 2;
    #[allow(clippy::cast_precision_loss)]
    let median = if anchored.is_empty() {
        f64::INFINITY
    } else {
        // Partly sorts, just enough to put the middle length in place.
        *anchored.select_nth_unstable(middle).1 as f64
    };
    #[allow(clippy::cast_precision_loss)] // Line counts are small.
    let share = anchored.len() as f64 / f64::from(count);
    Some((share, median))
}

#[cfg(test)]
mod tests {
    use layerforge_core::{Point2, Polygon, union};

    use super::*;

    fn rectangle(x0: f64, y0: f64, x1: f64, y1: f64) -> Vec<ExPolygon> {
        let corner = |x, y| Point2::from_mm(x, y).expect("in range");
        union(&[Polygon::new(vec![
            corner(x0, y0),
            corner(x1, y0),
            corner(x1, y1),
            corner(x0, y1),
        ])])
    }

    fn width() -> Coord {
        Coord::from_mm(0.45).expect("in range")
    }

    fn pillars(left: Vec<ExPolygon>, right: Vec<ExPolygon>) -> Vec<ExPolygon> {
        union(
            &left
                .into_iter()
                .chain(right)
                .map(|island| island.contour)
                .collect::<Vec<_>>(),
        )
    }

    #[test]
    fn a_bridge_between_two_pillars_runs_from_one_to_the_other() {
        // A 10 by 4 mm bridge between pillars at its left and right ends.
        let bridge = &rectangle(0.0, 0.0, 10.0, 4.0)[0];
        let support = pillars(
            rectangle(-3.0, -1.0, 0.0, 5.0),
            rectangle(10.0, -1.0, 13.0, 5.0),
        );

        assert_eq!(bridge_angle(bridge, &support, width()), Some(0.0));
    }

    #[test]
    fn the_short_way_across_wins_when_held_all_round() {
        // A long slot held on every side: across its 3 mm, not its 20 mm.
        let bridge = &rectangle(0.0, 0.0, 3.0, 20.0)[0];
        let support = layerforge_core::difference(
            &rectangle(-2.0, -2.0, 5.0, 22.0),
            &rectangle(0.0, 0.0, 3.0, 20.0),
        );

        assert_eq!(bridge_angle(bridge, &support, width()), Some(0.0));
    }

    #[test]
    fn a_bridge_on_a_diagonal_follows_it() {
        // Pillars at the lower left and upper right of a square bridge.
        let bridge = &rectangle(0.0, 0.0, 6.0, 6.0)[0];
        let support = pillars(
            rectangle(-3.0, -3.0, 1.0, 1.0),
            rectangle(5.0, 5.0, 9.0, 9.0),
        );

        let angle = bridge_angle(bridge, &support, width()).expect("held");

        assert!((angle - 45.0).abs() <= 10.0, "{angle}");
    }

    #[test]
    fn nothing_below_gives_no_direction() {
        let bridge = &rectangle(0.0, 0.0, 10.0, 4.0)[0];

        assert_eq!(
            bridge_angle(bridge, &rectangle(20.0, 0.0, 30.0, 4.0), width()),
            None
        );
        assert_eq!(bridge_angle(bridge, &[], width()), None);
    }
}
