//! Cooling: the part-cooling fan's speed on each layer, and slowing down
//! layers too quick to cool before the next one lands on them.
//!
//! A layer's time is estimated from its line and travel lengths at their
//! speeds, ignoring acceleration. The shorter it is, the harder the fan
//! blows: the minimum speed at the fan's layer time or longer, the
//! maximum at the slow-down time or shorter, and in between in
//! proportion. Layers under the slow-down time print slower until they
//! take that long, though never below the slowest speed allowed.

use crate::travel::length;
use crate::{Extrusion, Feature};

/// How the part-cooling fan runs and when layers slow down. Fan speeds
/// are in percent, times in seconds and speeds in mm/s.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct CoolingSettings {
    /// Fan speed for layers taking the fan's layer time or longer.
    pub fan_min_speed: f64,
    /// Fan speed for layers taking the slow-down time or less.
    pub fan_max_speed: f64,
    /// Layers quicker than this get more than the minimum fan speed.
    pub fan_layer_time: f64,
    /// Layers with the fan off, from the first.
    pub fan_off_layers: usize,
    /// The layer the fan reaches its full speed by, rising evenly from
    /// the last layer with it off; zero or no later than that layer
    /// turns it straight on.
    pub full_fan_layer: usize,
    /// Fan speed while printing bridges, if they get their own.
    pub bridge_fan_speed: Option<f64>,
    /// Fan speed while printing walls over unsupported area, if they get
    /// their own.
    pub overhang_fan_speed: Option<f64>,
    /// Least share of a wall's width hanging out, from 0 to 1, for the
    /// overhang fan to come on.
    pub overhang_fan_threshold: f64,
    /// Fan speed while printing support interfaces, if they get their
    /// own.
    pub support_interface_fan_speed: Option<f64>,
    /// Slow down layers quicker than the slow-down time.
    pub slow_down: bool,
    /// The shortest time a layer may take.
    pub slow_down_layer_time: f64,
    /// The slowest a line may be slowed down to.
    pub slow_down_min_speed: f64,
    /// Keep the outer wall at its own speed when slowing down.
    pub keep_outer_wall_speed: bool,
    /// The auxiliary fan's speed in percent once the part-cooling fan may
    /// run, if there is one.
    pub auxiliary_fan_speed: Option<f64>,
}

impl Default for CoolingSettings {
    /// Creality Print's PLA cooling: the fan at full speed from the
    /// second layer and on bridges, and layers slowed to take at least
    /// 5 seconds, no slower than 10 mm/s.
    fn default() -> Self {
        Self {
            fan_min_speed: 100.0,
            fan_max_speed: 100.0,
            fan_layer_time: 100.0,
            fan_off_layers: 1,
            full_fan_layer: 0,
            bridge_fan_speed: Some(100.0),
            overhang_fan_speed: Some(100.0),
            overhang_fan_threshold: 0.25,
            support_interface_fan_speed: None,
            slow_down: true,
            slow_down_layer_time: 5.0,
            slow_down_min_speed: 10.0,
            keep_outer_wall_speed: false,
            auxiliary_fan_speed: None,
        }
    }
}

/// How one layer is cooled.
#[derive(Debug, Clone, Copy, PartialEq)]
pub(crate) struct LayerCooling {
    /// The fan's speed for the layer, in percent.
    pub fan: f64,
    /// What the print speeds are multiplied by: 1 unless slowed down.
    pub speed_factor: f64,
}

impl CoolingSettings {
    /// How layer `number` (from 0) of `lines` is cooled, each feature
    /// printing at `speed` of it and travel at `travel_speed`.
    pub(crate) fn layer(
        &self,
        number: usize,
        lines: &[Extrusion],
        speed: impl Fn(&Extrusion) -> f64,
        travel_speed: f64,
    ) -> LayerCooling {
        let (mut printing, mut fixed, mut travel) = (0.0, 0.0, 0.0);
        let mut at = None;
        for line in lines {
            if let Some(end) = at {
                travel += length(end, line.start());
            }
            let time = line_length(line) / speed(line);
            if self.keep_outer_wall_speed && line.feature == Feature::OuterWall {
                fixed += time;
            } else {
                printing += time;
            }
            at = Some(line.end());
        }
        let time = printing + fixed + travel / travel_speed;
        let speed_factor = if self.slow_down && time < self.slow_down_layer_time && printing > 0.0 {
            // The printing that may slow down takes up the rest.
            let wanted = (self.slow_down_layer_time - (time - printing)).max(printing);
            printing / wanted
        } else {
            1.0
        };
        LayerCooling {
            fan: self.fan_speed(number, time),
            speed_factor,
        }
    }

    /// The fan's speed for layer `number` taking `time` seconds.
    fn fan_speed(&self, number: usize, time: f64) -> f64 {
        if number < self.fan_off_layers {
            return 0.0;
        }
        let speed = if time >= self.fan_layer_time {
            self.fan_min_speed
        } else if time <= self.slow_down_layer_time {
            self.fan_max_speed
        } else {
            let span = (self.fan_layer_time - self.slow_down_layer_time).max(f64::EPSILON);
            let share = (self.fan_layer_time - time) / span;
            self.fan_min_speed + (self.fan_max_speed - self.fan_min_speed) * share
        };
        // The fan rises from nothing on the last layer it is off.
        let last_off = self.fan_off_layers.saturating_sub(1);
        if self.full_fan_layer > last_off && number < self.full_fan_layer {
            #[allow(clippy::cast_precision_loss)]
            let share = (number - last_off) as f64 / (self.full_fan_layer - last_off) as f64;
            speed * share
        } else {
            speed
        }
    }

    /// The fan's speed while printing `line` on a layer cooled at
    /// `layer_fan`, unless that is not on yet.
    pub(crate) fn feature_fan(&self, line: &Extrusion, layer_fan: f64, number: usize) -> f64 {
        if number < self.fan_off_layers {
            return layer_fan;
        }
        // Shares come from the thresholds themselves, so a hair under
        // still counts.
        let hangs_out = line
            .overhang
            .is_some_and(|share| share >= self.overhang_fan_threshold - 1e-9);
        if hangs_out {
            return self.overhang_fan_speed.unwrap_or(layer_fan);
        }
        match line.feature {
            Feature::Bridge => self.bridge_fan_speed.unwrap_or(layer_fan),
            Feature::SupportInterface => self.support_interface_fan_speed.unwrap_or(layer_fan),
            _ => layer_fan,
        }
    }
}

/// A line's length in mm.
fn line_length(line: &Extrusion) -> f64 {
    line.points
        .windows(2)
        .map(|pair| length(pair[0], pair[1]))
        .sum()
}

#[cfg(test)]
mod tests {
    use layerforge_core::{Coord, Point2};

    use super::*;
    use crate::PerFeature;

    const SPEEDS: PerFeature = PerFeature::default_speeds();

    fn line(length_mm: f64, feature: Feature) -> Extrusion {
        let at = |x| Point2::from_mm(x, 0.0).expect("in range");
        let mm = |value| Coord::from_mm(value).expect("in range");
        Extrusion {
            points: vec![at(0.0), at(length_mm)],
            width: mm(0.4),
            widths: Vec::new(),
            height: mm(0.2),
            heights: Vec::new(),
            lowered: Vec::new(),
            feature,
            flow_ratio: 1.0,
            overhang: None,
            filament: 0,
            flushable: false,
        }
    }

    #[test]
    fn quick_layers_slow_down_to_the_shortest_time() {
        let settings = CoolingSettings::default();
        // 270 mm of sparse infill at 270 mm/s: one second.
        let lines = [line(270.0, Feature::Sparse)];

        let cooling = settings.layer(
            5,
            &lines,
            |line| SPEEDS.of(line.feature, false),
            SPEEDS.travel,
        );

        assert!((cooling.speed_factor - 0.2).abs() < 1e-9);
        assert!((cooling.fan - 100.0).abs() < 1e-9);
    }

    #[test]
    fn kept_outer_walls_leave_the_rest_to_slow_down() {
        let settings = CoolingSettings {
            keep_outer_wall_speed: true,
            ..CoolingSettings::default()
        };
        // One second of outer wall and one of infill.
        let lines = [
            line(200.0, Feature::OuterWall),
            line(270.0, Feature::Sparse),
        ];

        let cooling = settings.layer(
            5,
            &lines,
            |line| SPEEDS.of(line.feature, false),
            SPEEDS.travel,
        );

        // With 0.4 s of travel back to the infill's start, the infill
        // takes the other 3.6 seconds.
        assert!((cooling.speed_factor - 1.0 / 3.6).abs() < 1e-9);
    }

    #[test]
    fn the_fan_follows_the_layer_time() {
        let settings = CoolingSettings {
            fan_min_speed: 30.0,
            fan_max_speed: 90.0,
            fan_layer_time: 65.0,
            ..CoolingSettings::default()
        };

        assert!((settings.fan_speed(3, 100.0) - 30.0).abs() < 1e-9);
        assert!((settings.fan_speed(3, 35.0) - 60.0).abs() < 1e-9);
        assert!((settings.fan_speed(3, 2.0) - 90.0).abs() < 1e-9);
        assert!(settings.fan_speed(0, 2.0).abs() < 1e-9);
    }

    #[test]
    fn the_fan_ramps_up_to_its_full_layer() {
        let settings = CoolingSettings {
            fan_off_layers: 1,
            full_fan_layer: 4,
            ..CoolingSettings::default()
        };

        let speeds: Vec<f64> = (0..6)
            .map(|number| settings.fan_speed(number, 200.0))
            .collect();

        assert_eq!(speeds, [0.0, 25.0, 50.0, 75.0, 100.0, 100.0]);
    }

    #[test]
    fn bridges_and_overhangs_get_their_own_fan_once_it_is_on() {
        let settings = CoolingSettings {
            bridge_fan_speed: Some(80.0),
            overhang_fan_speed: Some(90.0),
            ..CoolingSettings::default()
        };
        let bridge = line(1.0, Feature::Bridge);
        let overhang = Extrusion {
            overhang: Some(0.5),
            ..line(1.0, Feature::OuterWall)
        };

        assert!((settings.feature_fan(&bridge, 40.0, 3) - 80.0).abs() < 1e-9);
        assert!((settings.feature_fan(&overhang, 40.0, 3) - 90.0).abs() < 1e-9);
        let sparse = line(1.0, Feature::Sparse);
        assert!((settings.feature_fan(&sparse, 40.0, 3) - 40.0).abs() < 1e-9);
        assert!(settings.feature_fan(&bridge, 0.0, 0).abs() < 1e-9);
        let held_up = CoolingSettings {
            overhang_fan_speed: None,
            ..settings
        };
        assert!((held_up.feature_fan(&overhang, 40.0, 3) - 40.0).abs() < 1e-9);
    }
}
