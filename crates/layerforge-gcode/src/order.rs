//! Putting pieces of a layer in an order that keeps the travel between
//! them short: nearest neighbour first, then 2-opt (Croes, 1958) to undo
//! the crossings greedy choice leaves.
//!
//! A piece runs from a start to an end. A reversible piece, such as an
//! infill line, may be printed either way; a closed loop starts and ends
//! at its seam.

use std::ops::Range;

use layerforge_core::Point2;

/// Most pieces 2-opt improves: it compares every pair, so its time grows
/// with the square of the count.
const TWO_OPT_LIMIT: usize = 400;

/// Most passes 2-opt makes over the pieces.
const TWO_OPT_PASSES: usize = 4;

/// Shortest saving, in coordinate units, 2-opt acts on, so rounding never
/// makes it swap back and forth.
const MIN_SAVING: f64 = 1.0;

/// Something printed in one go.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Piece {
    /// Where printing it starts.
    pub start: Point2,
    /// Where printing it ends.
    pub end: Point2,
    /// Whether it may be printed from its end to its start.
    pub reversible: bool,
}

/// One piece's turn in an order.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Visit {
    /// The piece's index in the list ordered.
    pub index: usize,
    /// Printed from its end to its start.
    pub reversed: bool,
}

/// Order pieces to keep the travel between them short.
///
/// Each step goes to the nearest unprinted start (or end, for reversible
/// pieces). Up to 400 pieces, 2-opt then reverses runs of pieces wherever
/// that shortens the travel, as long as every piece in the run can be
/// printed backwards or is a closed loop.
///
/// # Arguments
///
/// * `pieces` - The pieces to print.
/// * `from` - Where the nozzle is before the first one.
///
/// # Returns
///
/// Every piece once, in printing order.
///
/// # Examples
///
/// ```
/// use layerforge_core::Point2;
/// use layerforge_gcode::{Piece, order_pieces};
///
/// let at = |x| Point2::from_mm(x, 0.0).expect("in range");
/// let line = |a, b| Piece { start: at(a), end: at(b), reversible: true };
/// let pieces = [line(20.0, 30.0), line(0.0, 10.0)];
///
/// let order = order_pieces(&pieces, at(0.0));
///
/// assert_eq!(order[0].index, 1);
/// assert!(!order[1].reversed);
/// ```
#[must_use]
pub fn order_pieces(pieces: &[Piece], from: Point2) -> Vec<Visit> {
    let mut visits = nearest_neighbour(pieces, from);
    if visits.len() <= TWO_OPT_LIMIT {
        two_opt(pieces, from, &mut visits);
    }
    visits
}

/// Where a visit starts and ends.
fn ends(pieces: &[Piece], visit: Visit) -> (Point2, Point2) {
    let piece = pieces[visit.index];
    if visit.reversed {
        (piece.end, piece.start)
    } else {
        (piece.start, piece.end)
    }
}

/// Straight-line distance between two points, in coordinate units.
fn distance(a: Point2, b: Point2) -> f64 {
    #[allow(clippy::cast_precision_loss)]
    let (dx, dy) = (
        (a.x.units() - b.x.units()) as f64,
        (a.y.units() - b.y.units()) as f64,
    );
    dx.hypot(dy)
}

/// Visit the nearest unprinted piece each time.
fn nearest_neighbour(pieces: &[Piece], from: Point2) -> Vec<Visit> {
    let grid = EndGrid::new(pieces, from);
    let mut done = vec![false; pieces.len()];
    let mut at = from;
    let mut visits = Vec::with_capacity(pieces.len());
    while let Some(visit) = grid.nearest(at, &done) {
        done[visit.index] = true;
        at = ends(pieces, visit).1;
        visits.push(visit);
    }
    visits
}

/// Reverse runs of visits wherever that shortens the travel.
fn two_opt(pieces: &[Piece], from: Point2, visits: &mut [Visit]) {
    // A run can be reversed if each piece in it can: reversible pieces
    // swap ends, and closed loops start and end at the same place.
    let flippable = |visit: Visit| {
        let piece = pieces[visit.index];
        piece.reversible || piece.start == piece.end
    };
    for _ in 0..TWO_OPT_PASSES {
        let mut improved = false;
        for first in 0..visits.len() {
            let before = match first.checked_sub(1) {
                Some(previous) => ends(pieces, visits[previous]).1,
                None => from,
            };
            for last in first..visits.len() {
                if !flippable(visits[last]) {
                    break;
                }
                let (start, end) = (ends(pieces, visits[first]).0, ends(pieces, visits[last]).1);
                let after = visits.get(last + 1).map(|&next| ends(pieces, next).0);
                let old = distance(before, start) + after.map_or(0.0, |next| distance(end, next));
                let new = distance(before, end) + after.map_or(0.0, |next| distance(start, next));
                if new + MIN_SAVING < old {
                    reverse(pieces, &mut visits[first..=last]);
                    improved = true;
                }
            }
        }
        if !improved {
            break;
        }
    }
}

/// Print a run of visits in the opposite order, each piece backwards.
fn reverse(pieces: &[Piece], run: &mut [Visit]) {
    run.reverse();
    for visit in run {
        visit.reversed ^= pieces[visit.index].reversible;
    }
}

/// The places pieces can be started from, sorted into a grid of square
/// cells so the nearest is found without looking at them all.
struct EndGrid {
    /// Each place: where it is, and the visit that starts there.
    entries: Vec<(Point2, Visit)>,
    origin: [i64; 2],
    cell: i64,
    size: [usize; 2],
    /// Where each cell's entries start in `order`, row by row, with the
    /// end of the last one at the end.
    starts: Vec<usize>,
    order: Vec<usize>,
}

impl EndGrid {
    /// The grid of every piece's start, and end where it is reversible.
    /// It covers `from` too, so every point searched from lies inside.
    fn new(pieces: &[Piece], from: Point2) -> Self {
        let entries: Vec<(Point2, Visit)> = pieces
            .iter()
            .enumerate()
            .flat_map(|(index, piece)| {
                let forward = Visit {
                    index,
                    reversed: false,
                };
                let backward = (piece.reversible && piece.end != piece.start).then_some((
                    piece.end,
                    Visit {
                        index,
                        reversed: true,
                    },
                ));
                std::iter::once((piece.start, forward)).chain(backward)
            })
            .collect();
        let corners = entries.iter().map(|(point, _)| *point).chain([from]);
        let (low, high) = corners.fold(([i64::MAX; 2], [i64::MIN; 2]), |(low, high), point| {
            let at = [point.x.units(), point.y.units()];
            (
                [low[0].min(at[0]), low[1].min(at[1])],
                [high[0].max(at[0]), high[1].max(at[1])],
            )
        });
        // About one entry a cell.
        #[allow(clippy::cast_possible_truncation, clippy::cast_precision_loss)]
        let across = ((entries.len() as f64).sqrt().ceil() as i64).clamp(1, 1024);
        let cell = ((high[0] - low[0]).max(high[1] - low[1]) / across).max(1);
        let cells = |axis: usize| usize::try_from((high[axis] - low[axis]) / cell + 1).unwrap_or(1);
        let size = [cells(0), cells(1)];
        let mut grid = Self {
            entries,
            origin: low,
            cell,
            size,
            starts: vec![0; size[0] * size[1] + 1],
            order: Vec::new(),
        };
        // Count each cell's entries, add the counts up into start
        // positions, then put each entry in place.
        let slots: Vec<usize> = grid
            .entries
            .iter()
            .map(|(point, _)| grid.slot(*point))
            .collect();
        for &slot in &slots {
            grid.starts[slot + 1] += 1;
        }
        for index in 1..grid.starts.len() {
            grid.starts[index] += grid.starts[index - 1];
        }
        let mut next = grid.starts.clone();
        grid.order = vec![0; slots.len()];
        for (entry, &slot) in slots.iter().enumerate() {
            grid.order[next[slot]] = entry;
            next[slot] += 1;
        }
        grid
    }

    /// The cell a point inside the grid lies in, along each axis.
    fn cell_of(&self, point: Point2) -> [usize; 2] {
        let at = [point.x.units(), point.y.units()];
        [0, 1].map(|axis| {
            let cell = usize::try_from((at[axis] - self.origin[axis]) / self.cell).unwrap_or(0);
            cell.min(self.size[axis] - 1)
        })
    }

    /// The index of a point's cell in `starts`.
    fn slot(&self, point: Point2) -> usize {
        let [column, row] = self.cell_of(point);
        row * self.size[0] + column
    }

    /// The cells `ring` steps from `centre` along one axis, clamped to the
    /// grid.
    fn band(&self, centre: usize, ring: usize, axis: usize) -> Range<usize> {
        centre.saturating_sub(ring)..(centre + ring + 1).min(self.size[axis])
    }

    /// The nearest place to start a piece not yet `done`, searching rings
    /// of cells outwards until no nearer one can be left.
    fn nearest(&self, at: Point2, done: &[bool]) -> Option<Visit> {
        let [column, row] = self.cell_of(at);
        let mut best: Option<(f64, Visit)> = None;
        let rings = self.size[0].max(self.size[1]);
        for ring in 0..=rings {
            for y in self.band(row, ring, 1) {
                for x in self.band(column, ring, 0) {
                    // Only the cells on the ring's edge are new.
                    if x.abs_diff(column) != ring && y.abs_diff(row) != ring {
                        continue;
                    }
                    let slot = y * self.size[0] + x;
                    for &entry in &self.order[self.starts[slot]..self.starts[slot + 1]] {
                        let (point, visit) = self.entries[entry];
                        if done[visit.index] {
                            continue;
                        }
                        let gap = distance(at, point);
                        if best.is_none_or(|(least, _)| gap < least) {
                            best = Some((gap, visit));
                        }
                    }
                }
            }
            // Anything past this ring is at least `ring` cells away.
            #[allow(clippy::cast_precision_loss)]
            let reach = (ring as f64) * self.cell as f64;
            if best.is_some_and(|(least, _)| least <= reach) {
                break;
            }
        }
        best.map(|(_, visit)| visit)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn at(x: f64, y: f64) -> Point2 {
        Point2::from_mm(x, y).expect("in range")
    }

    fn line(from: Point2, to: Point2) -> Piece {
        Piece {
            start: from,
            end: to,
            reversible: true,
        }
    }

    /// Total travel of an order from `from`.
    fn travel(pieces: &[Piece], from: Point2, visits: &[Visit]) -> f64 {
        let mut at = from;
        visits
            .iter()
            .map(|&visit| {
                let (start, end) = ends(pieces, visit);
                let gap = distance(at, start);
                at = end;
                gap
            })
            .sum()
    }

    #[test]
    fn every_piece_is_visited_once() {
        let pieces: Vec<Piece> = (0..50)
            .map(|index| {
                let x = f64::from(index * 7 % 50);
                line(at(x, 0.0), at(x, 10.0))
            })
            .collect();

        let mut visited: Vec<usize> = order_pieces(&pieces, at(0.0, 0.0))
            .iter()
            .map(|visit| visit.index)
            .collect();

        visited.sort_unstable();
        assert_eq!(visited, (0..50).collect::<Vec<_>>());
    }

    #[test]
    fn parallel_lines_are_printed_back_and_forth() {
        let pieces: Vec<Piece> = [3.0, 0.0, 2.0, 1.0]
            .map(|x| line(at(x, 0.0), at(x, 10.0)))
            .to_vec();

        let order = order_pieces(&pieces, at(0.0, 0.0));

        let indices: Vec<usize> = order.iter().map(|visit| visit.index).collect();
        assert_eq!(indices, [1, 3, 2, 0]);
        let reversed: Vec<bool> = order.iter().map(|visit| visit.reversed).collect();
        assert_eq!(reversed, [false, true, false, true]);
        // Only the 1 mm steps between lines.
        assert!((travel(&pieces, at(0.0, 0.0), &order) - 3e6).abs() < 1.0);
    }

    #[test]
    fn fixed_pieces_keep_their_direction() {
        let pieces = [Piece {
            start: at(10.0, 0.0),
            end: at(0.0, 0.0),
            reversible: false,
        }];

        assert_eq!(
            order_pieces(&pieces, at(0.0, 0.0)),
            [Visit {
                index: 0,
                reversed: false
            }]
        );
    }

    #[test]
    fn two_opt_shortens_the_greedy_tour() {
        // Scattered dots, from a fixed linear congruential sequence.
        let mut seed: u64 = 12_345;
        let mut next = || {
            seed = seed.wrapping_mul(6_364_136_223_846_793_005).wrapping_add(1);
            f64::from(u32::try_from(seed >> 40).expect("24 bits")) / f64::from(1_u32 << 24) * 100.0
        };
        let pieces: Vec<Piece> = (0..80)
            .map(|_| {
                let dot = at(next(), next());
                line(dot, dot)
            })
            .collect();
        let from = at(0.0, 0.0);
        let greedy = nearest_neighbour(&pieces, from);

        let improved = order_pieces(&pieces, from);

        let (before, after) = (
            travel(&pieces, from, &greedy),
            travel(&pieces, from, &improved),
        );
        assert!(after < before * 0.97, "{before} -> {after}");
    }

    #[test]
    fn nothing_to_order_gives_nothing() {
        assert_eq!(order_pieces(&[], at(0.0, 0.0)), []);
    }
}
