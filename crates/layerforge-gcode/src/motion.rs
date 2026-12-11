//! Acceleration, cornering and pressure advance, and how long moves take.
//!
//! The time of a layer is worked out the way a printer's motion planner
//! moves: each move speeds up at its acceleration, cruises, and slows down
//! (a trapezoid of speed over time). Corners are taken at the speed that
//! junction deviation allows for the corner's angle, and a look-ahead over
//! the layer's moves makes sure the head can always slow down in time,
//! ending the layer at rest. Each layer is estimated on its own, so layers
//! are estimated in parallel; layer changes stop the head anyway.

use std::f64::consts::SQRT_2;

use crate::{Feature, Flavor, PerFeature};

/// The printer's limits, which cap every acceleration, speed and corner
/// speed the G-code asks for.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct MachineLimits {
    /// Highest acceleration in mm/s^2.
    pub acceleration: f64,
    /// Highest speed in mm/s.
    pub speed: f64,
    /// Highest jerk (square corner velocity) in mm/s.
    pub jerk: f64,
}

impl Default for MachineLimits {
    /// Limits of a fast `CoreXY` printer.
    fn default() -> Self {
        Self {
            acceleration: 20_000.0,
            speed: 800.0,
            jerk: 12.0,
        }
    }
}

/// How the head accelerates and corners, and pressure advance.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct MotionSettings {
    /// Acceleration in mm/s^2 for each feature and for travel, set as each
    /// starts; `None` leaves the firmware's own.
    pub accelerations: Option<PerFeature>,
    /// Jerk in mm/s (Klipper's square corner velocity) for each feature
    /// and for travel; `None` leaves the firmware's own.
    pub jerks: Option<PerFeature>,
    /// Pressure advance set at the start, if any.
    pub pressure_advance: Option<f64>,
    /// Klipper's `ACCEL_TO_DECEL` as a share of each acceleration set, if
    /// it is written: the acceleration a move may use to reach its top
    /// speed.
    pub accel_to_decel: Option<f64>,
    /// The printer's limits; also the acceleration and jerk assumed when
    /// the G-code does not set them.
    pub limits: MachineLimits,
}

impl MotionSettings {
    /// The acceleration and jerk the G-code sets for `feature` (`None` for
    /// travel), each `None` when it is left to the firmware.
    pub(crate) fn commanded(&self, feature: Option<Feature>, first_layer: bool) -> Commanded {
        let pick = |table: &PerFeature| {
            feature.map_or(table.travel, |feature| table.of(feature, first_layer))
        };
        Commanded {
            acceleration: self.accelerations.as_ref().map(pick),
            jerk: self.jerks.as_ref().map(pick),
        }
    }

    /// The share of the acceleration moves use to reach their top speed:
    /// Klipper's `ACCEL_TO_DECEL` share, by default half; Marlin all of it.
    pub(crate) fn peak_share(&self, flavor: Flavor) -> f64 {
        match flavor {
            Flavor::Marlin => 1.0,
            Flavor::Klipper => self.accel_to_decel.unwrap_or(0.5).clamp(0.01, 1.0),
        }
    }

    /// The acceleration and jerk the printer moves with when `commanded`
    /// is set, within its limits.
    pub(crate) fn dynamics(&self, commanded: Commanded) -> Dynamics {
        let limits = self.limits;
        Dynamics {
            acceleration: commanded
                .acceleration
                .map_or(limits.acceleration, |value| value.min(limits.acceleration)),
            jerk: commanded
                .jerk
                .map_or(limits.jerk, |value| value.min(limits.jerk)),
        }
    }
}

/// The acceleration and jerk the G-code sets, each `None` when left to the
/// firmware.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub(crate) struct Commanded {
    /// Acceleration in mm/s^2.
    pub acceleration: Option<f64>,
    /// Jerk in mm/s.
    pub jerk: Option<f64>,
}

/// The acceleration and corner speed moves are planned with.
#[derive(Debug, Clone, Copy, PartialEq)]
pub(crate) struct Dynamics {
    /// Acceleration in mm/s^2.
    pub acceleration: f64,
    /// Square corner velocity in mm/s: the speed a right-angle corner is
    /// taken at.
    pub jerk: f64,
}

/// One straight move as planned.
#[derive(Debug, Clone, Copy)]
struct Move {
    /// Length in mm.
    length: f64,
    /// Acceleration in mm/s^2.
    acceleration: f64,
    /// The move's own speed, squared.
    cruise_v2: f64,
    /// Highest speed, squared, the move may start at: the corner with the
    /// move before it allows no more.
    corner_v2: f64,
    /// Highest speed, squared, it may end at, from the look-ahead.
    exit_v2: f64,
}

/// Collects one layer's moves and works out how long they take.
#[derive(Debug, Clone)]
pub(crate) struct Planner {
    /// Where the head is, in mm.
    position: [f64; 3],
    /// Direction of the last move, or `None` when the head has stopped.
    direction: Option<[f64; 3]>,
    moves: Vec<Move>,
    /// Time of extruder-only moves, which stop the head, in seconds.
    paused: f64,
    /// Share of the acceleration used to reach a move's top speed.
    peak_share: f64,
}

impl Planner {
    /// Start at `position` with room for `capacity` moves, reaching top
    /// speeds with `peak_share` of the acceleration.
    pub(crate) fn new(position: [f64; 3], capacity: usize, peak_share: f64) -> Self {
        Self {
            position,
            direction: None,
            moves: Vec::with_capacity(capacity),
            paused: 0.0,
            peak_share,
        }
    }

    /// Where the head is, in mm.
    pub(crate) fn position(&self) -> [f64; 3] {
        self.position
    }

    /// Move in a straight line to `to` (in mm) at `speed` in mm/s.
    pub(crate) fn move_to(&mut self, to: [f64; 3], speed: f64, dynamics: Dynamics) {
        let delta = [
            to[0] - self.position[0],
            to[1] - self.position[1],
            to[2] - self.position[2],
        ];
        let length = delta.iter().map(|value| value * value).sum::<f64>().sqrt();
        self.position = to;
        if length <= 1e-9 || speed <= 0.0 {
            return;
        }
        // `map` on a fixed-size array keeps it on the stack.
        let unit = delta.map(|value| value / length);
        let cruise_v2 = speed * speed;
        let corner_v2 = self.direction.map_or(0.0, |previous| {
            corner_v2(previous, unit, dynamics.jerk)
                .min(cruise_v2)
                .min(self.moves.last().map_or(0.0, |last| last.cruise_v2))
        });
        self.moves.push(Move {
            length,
            acceleration: dynamics.acceleration.max(1.0),
            cruise_v2,
            corner_v2,
            exit_v2: 0.0,
        });
        self.direction = Some(unit);
    }

    /// Move the extruder alone by `length` mm at `speed` mm/s; the head
    /// stops for it.
    pub(crate) fn extrude_only(&mut self, length: f64, speed: f64) {
        if speed > 0.0 {
            self.paused += length.abs() / speed;
        }
        self.direction = None;
    }

    /// How long the moves take in seconds, starting and ending at rest.
    pub(crate) fn finish(mut self) -> f64 {
        // Backward: the fastest each move may end at, so every later move
        // can still slow down for its corners and the final stop.
        let mut next_start_v2 = 0.0;
        for step in self.moves.iter_mut().rev() {
            step.exit_v2 = next_start_v2;
            next_start_v2 = step
                .corner_v2
                .min(step.exit_v2 + 2.0 * step.acceleration * step.length);
        }
        // Forward: how fast each move actually starts, ends and peaks.
        let mut start_v2: f64 = 0.0;
        let mut time = self.paused;
        for step in &self.moves {
            let reach = 2.0 * step.acceleration * step.length;
            let entry_v2 = start_v2.min(step.corner_v2).min(step.exit_v2 + reach);
            let exit_v2 = step.exit_v2.min(entry_v2 + reach);
            let peak_v2 = step
                .cruise_v2
                .min(
                    f64::midpoint(entry_v2, exit_v2)
                        + self.peak_share * step.acceleration * step.length,
                )
                .max(entry_v2.max(exit_v2));
            time += trapezoid(step, entry_v2, peak_v2, exit_v2);
            start_v2 = exit_v2;
        }
        time
    }
}

/// The fastest a corner from direction `from` to `to` (unit vectors) may
/// be taken, squared, by junction deviation: a right angle at the square
/// corner velocity `jerk`, straight on at any speed, a reversal from rest.
fn corner_v2(from: [f64; 3], to: [f64; 3], jerk: f64) -> f64 {
    let dot: f64 = from.iter().zip(&to).map(|(a, b)| a * b).sum();
    // Sine of half the angle between the two paths: 1 straight on, 0 when
    // the head turns right back.
    let sin_half = f64::midpoint(1.0, dot).clamp(0.0, 1.0).sqrt();
    if sin_half > 0.999_999 {
        return f64::INFINITY;
    }
    // The deviation that makes a right angle take `jerk` exactly; the
    // acceleration cancels out.
    jerk * jerk * (SQRT_2 - 1.0) * sin_half / (1.0 - sin_half)
}

/// Seconds a move takes speeding up from `entry_v2` to `peak_v2`,
/// cruising, and slowing to `exit_v2` (speeds squared).
fn trapezoid(step: &Move, entry_v2: f64, peak_v2: f64, exit_v2: f64) -> f64 {
    let acceleration = step.acceleration;
    let (entry, peak, exit) = (entry_v2.sqrt(), peak_v2.sqrt(), exit_v2.sqrt());
    let ramps = (peak_v2 - entry_v2 + peak_v2 - exit_v2) / (2.0 * acceleration);
    let cruise = (step.length - ramps).max(0.0);
    (peak - entry + peak - exit) / acceleration + cruise / peak.max(1e-9)
}

#[cfg(test)]
mod tests {
    use super::*;

    const FAST: Dynamics = Dynamics {
        acceleration: 1000.0,
        jerk: 10.0,
    };

    fn planner(flavor: Flavor) -> Planner {
        Planner::new([0.0; 3], 8, MotionSettings::default().peak_share(flavor))
    }

    #[test]
    fn a_long_move_ramps_up_cruises_and_ramps_down() {
        let mut moves = planner(Flavor::Marlin);

        moves.move_to([100.0, 0.0, 0.0], 100.0, FAST);

        // 0.1 s up over 5 mm, 90 mm at 100 mm/s, 0.1 s down: 1.1 s.
        assert!((moves.finish() - 1.1).abs() < 1e-9);
    }

    #[test]
    fn a_short_move_never_reaches_its_speed() {
        let mut marlin = planner(Flavor::Marlin);
        let mut klipper = planner(Flavor::Klipper);

        marlin.move_to([1.0, 0.0, 0.0], 100.0, FAST);
        klipper.move_to([1.0, 0.0, 0.0], 100.0, FAST);

        // Up to sqrt(1000) mm/s over half the move and down again.
        let peak = 1000.0_f64.sqrt();
        assert!((marlin.finish() - 2.0 * peak / 1000.0).abs() < 1e-9);
        // Klipper peaks lower, so it takes longer.
        assert!(klipper.finish() > 2.0 * peak / 1000.0);
    }

    #[test]
    fn straight_moves_join_without_slowing() {
        let mut split = planner(Flavor::Marlin);
        split.move_to([50.0, 0.0, 0.0], 100.0, FAST);
        split.move_to([100.0, 0.0, 0.0], 100.0, FAST);

        assert!((split.finish() - 1.1).abs() < 1e-9);
    }

    #[test]
    fn corners_and_stops_cost_time() {
        let mut corner = planner(Flavor::Marlin);
        corner.move_to([50.0, 0.0, 0.0], 100.0, FAST);
        corner.move_to([50.0, 50.0, 0.0], 100.0, FAST);
        let mut reversal = planner(Flavor::Marlin);
        reversal.move_to([50.0, 0.0, 0.0], 100.0, FAST);
        reversal.move_to([0.0, 0.0, 0.0], 100.0, FAST);

        let corner = corner.finish();
        let reversal = reversal.finish();

        // The corner is taken at 10 mm/s, the reversal from rest.
        assert!(corner > 1.1 && corner < reversal, "{corner} {reversal}");
        assert!((reversal - 1.2).abs() < 1e-9);
    }

    #[test]
    fn the_right_angle_corner_runs_at_the_jerk() {
        let corner = corner_v2([1.0, 0.0, 0.0], [0.0, 1.0, 0.0], 10.0);

        assert!((corner - 100.0).abs() < 1e-9);
        assert!(corner_v2([1.0, 0.0, 0.0], [1.0, 0.0, 0.0], 10.0).is_infinite());
        assert!(corner_v2([1.0, 0.0, 0.0], [-1.0, 0.0, 0.0], 10.0) < 1e-9);
    }

    #[test]
    fn extruder_moves_pause_the_head() {
        let mut moves = planner(Flavor::Marlin);
        moves.move_to([50.0, 0.0, 0.0], 100.0, FAST);
        moves.extrude_only(-0.8, 40.0);
        moves.move_to([100.0, 0.0, 0.0], 100.0, FAST);

        // Two 50 mm moves from rest (0.6 s each) and 0.02 s retracting.
        assert!((moves.finish() - 1.22).abs() < 1e-9);
    }

    #[test]
    fn commanded_values_are_capped_by_the_printer() {
        let mut table = PerFeature::uniform(5000.0);
        table.outer_wall = 50_000.0;
        let settings = MotionSettings {
            accelerations: Some(table),
            ..MotionSettings::default()
        };

        let outer = settings.commanded(Some(Feature::OuterWall), false);
        let travel = settings.commanded(None, false);

        assert_eq!(outer.acceleration, Some(50_000.0));
        assert_eq!(outer.jerk, None);
        assert!((settings.dynamics(outer).acceleration - 20_000.0).abs() < 1e-9);
        assert!((settings.dynamics(travel).acceleration - 5000.0).abs() < 1e-9);
        assert!((settings.dynamics(travel).jerk - 12.0).abs() < 1e-9);
    }
}
