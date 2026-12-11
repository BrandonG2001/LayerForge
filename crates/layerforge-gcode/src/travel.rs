//! What the nozzle does between lines: pull the filament back so it does
//! not ooze, wipe along the line just printed, lift clear of the print,
//! move, then come down and push the filament back.

use layerforge_core::{Coord, Point2};

/// How the nozzle lifts for a travel move.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub enum ZHop {
    /// Straight up, then across, then straight down.
    #[default]
    Normal,
    /// Up along a ramp at the start of the move, so the nozzle never
    /// stops over the print; then across, then straight down.
    Slope,
    /// Up a small helix where the move starts, as steep as the slope's
    /// ramp; then across, then straight down. Needs firmware that takes
    /// arcs.
    Spiral,
}

/// Retraction, wipe and lift between lines. Lengths are in mm and speeds
/// in mm/s.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct RetractionSettings {
    /// Filament pulled back before a travel; zero turns retraction off.
    pub length: f64,
    /// How fast the filament is pulled back.
    pub speed: f64,
    /// How fast it is pushed back again.
    pub deretraction_speed: f64,
    /// Shortest travel that retracts.
    pub minimum_travel: f64,
    /// Retract before every layer change, however short the travel.
    pub on_layer_change: bool,
    /// Extra filament pushed back after a travel, to make up for ooze.
    pub restart_extra: f64,
    /// How high the nozzle lifts while travelling after a retraction;
    /// zero never lifts.
    pub lift: f64,
    /// How the nozzle lifts.
    pub lift_type: ZHop,
    /// Lift only on layers whose top is at least this high.
    pub lift_above: f64,
    /// Lift only on layers whose top is at most this high; zero has no
    /// limit.
    pub lift_below: f64,
    /// Steepness of a sloped lift's ramp, in degrees from horizontal.
    pub lift_slope_deg: f64,
    /// How fast the nozzle moves up and down.
    pub lift_speed: f64,
    /// Move back along the line just printed while retracting.
    pub wipe: bool,
    /// How far to wipe.
    pub wipe_distance: f64,
    /// Share of the retraction done before the wipe; the rest is done
    /// during it.
    pub retract_before_wipe: f64,
    /// How fast to wipe.
    pub wipe_speed: f64,
    /// Leave out retracting on travels from infill to infill that stay
    /// inside the infill area, where oozing does not show.
    pub reduce_infill_retraction: bool,
    /// How the filament is pulled back.
    pub method: RetractionMethod,
}

/// How the filament is pulled back and pushed in again.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub enum RetractionMethod {
    /// By moving the extruder (`G1 E`), by the settings' length and speeds.
    #[default]
    Extruder,
    /// By the firmware's `G10` and `G11`, with its own length and speed.
    Firmware,
}

impl Default for RetractionSettings {
    /// Creality Print's defaults for a direct-drive printer: 0.8 mm at
    /// 30 mm/s for travels of 2 mm or more and at layer changes, a 0.2 mm
    /// sloped lift, and a 1 mm wipe with 70% retracted first.
    fn default() -> Self {
        Self {
            length: 0.8,
            speed: 30.0,
            deretraction_speed: 30.0,
            minimum_travel: 2.0,
            on_layer_change: true,
            restart_extra: 0.0,
            lift: 0.2,
            lift_type: ZHop::Slope,
            lift_above: 0.0,
            lift_below: 0.0,
            lift_slope_deg: 3.0,
            lift_speed: 10.0,
            wipe: true,
            wipe_distance: 1.0,
            retract_before_wipe: 0.7,
            wipe_speed: 240.0,
            reduce_infill_retraction: false,
            method: RetractionMethod::Extruder,
        }
    }
}

impl RetractionSettings {
    /// Whether a travel of `distance` mm retracts; `layer_change` when it
    /// starts a new layer.
    pub(crate) fn retracts(&self, distance: f64, layer_change: bool) -> bool {
        self.length > 0.0
            && (distance >= self.minimum_travel || (layer_change && self.on_layer_change))
    }

    /// Whether the nozzle lifts on a layer whose top is at `z` mm.
    pub(crate) fn lifts_at(&self, z: f64) -> bool {
        self.lift > 0.0 && z >= self.lift_above && (self.lift_below <= 0.0 || z <= self.lift_below)
    }
}

/// The points a wipe passes through: back along `line` from its end, for
/// at most `distance` mm, the first point being where the line ends.
pub(crate) fn wipe_path(line: &[Point2], distance: f64) -> Vec<Point2> {
    let mut path: Vec<Point2> = line.last().copied().into_iter().collect();
    let mut left = distance;
    for pair in line.windows(2).rev() {
        if left <= 0.0 {
            break;
        }
        let (to, from) = (pair[0], pair[1]);
        let step = length(from, to);
        if step >= left {
            path.push(between(from, to, left / step));
            break;
        }
        if step > 0.0 {
            path.push(to);
            left -= step;
        }
    }
    path
}

/// The point `share` of the way from `from` to `to`.
pub(crate) fn between(from: Point2, to: Point2, share: f64) -> Point2 {
    #[allow(clippy::cast_possible_truncation, clippy::cast_precision_loss)]
    let along = |a: i64, b: i64| a + ((b - a) as f64 * share).round() as i64;
    Point2::new(
        Coord::from_units(along(from.x.units(), to.x.units())),
        Coord::from_units(along(from.y.units(), to.y.units())),
    )
}

/// Distance between two points in mm.
pub(crate) fn length(from: Point2, to: Point2) -> f64 {
    (to.x.to_mm() - from.x.to_mm()).hypot(to.y.to_mm() - from.y.to_mm())
}

#[cfg(test)]
mod tests {
    use super::*;

    fn at(x: f64, y: f64) -> Point2 {
        Point2::from_mm(x, y).expect("in range")
    }

    #[test]
    fn wipes_go_back_along_the_line_as_far_as_asked() {
        let line = [at(0.0, 0.0), at(0.0, 5.0), at(0.5, 5.0)];

        let path = wipe_path(&line, 1.0);

        assert_eq!(path, [at(0.5, 5.0), at(0.0, 5.0), at(0.0, 4.5)]);
        // A short line is wiped end to end.
        assert_eq!(wipe_path(&line[1..], 1.0), [at(0.5, 5.0), at(0.0, 5.0)]);
    }

    #[test]
    fn short_travels_keep_the_filament_in_except_at_layer_changes() {
        let settings = RetractionSettings::default();

        assert!(!settings.retracts(1.0, false));
        assert!(settings.retracts(1.0, true));
        assert!(settings.retracts(2.0, false));
        let off = RetractionSettings {
            length: 0.0,
            ..settings
        };
        assert!(!off.retracts(50.0, true));
    }

    #[test]
    fn lifts_stay_within_their_heights() {
        let settings = RetractionSettings {
            lift_above: 1.0,
            lift_below: 5.0,
            ..RetractionSettings::default()
        };

        assert!(!settings.lifts_at(0.5));
        assert!(settings.lifts_at(3.0));
        assert!(!settings.lifts_at(6.0));
    }
}
