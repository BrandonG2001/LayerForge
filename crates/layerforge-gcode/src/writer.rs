//! Writing planned layers out as G-code.
//!
//! Positions are absolute (`G90`) and extrusion relative (`M83`), so each
//! layer's text depends only on where the layer before it ended. That lets
//! a batch of layers be formatted in parallel, then written in order
//! through a buffer, so the whole file is never held in memory.

use std::f64::consts::PI;
use std::fmt::Write as _;
use std::io::{BufWriter, Write};

use layerforge_core::{Coord, Point2};
use rayon::prelude::*;

use crate::cooling::{CoolingSettings, LayerCooling};
use crate::template::{GcodeTemplates, fill_template};
use crate::travel::{RetractionSettings, ZHop, between, length, wipe_path};
use crate::{Extrusion, Feature, GcodeError};

/// Layers formatted at once before being written.
const BATCH: usize = 64;

/// Print speeds in mm/s.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct FeatureSpeeds {
    /// The outer wall.
    pub outer_wall: f64,
    /// Walls inside the outer one.
    pub inner_wall: f64,
    /// Gap fill between walls.
    pub gap_fill: f64,
    /// Sparse infill.
    pub sparse: f64,
    /// Solid infill inside the part, and bottom surfaces.
    pub internal_solid: f64,
    /// Top surfaces.
    pub top: f64,
    /// Bridges.
    pub bridge: f64,
    /// Ironing passes.
    pub ironing: f64,
    /// The support body.
    pub support: f64,
    /// Support interface layers.
    pub support_interface: f64,
    /// Everything on the first layer.
    pub first_layer: f64,
    /// Moves without printing.
    pub travel: f64,
}

impl Default for FeatureSpeeds {
    /// Creality Print's speeds for a K1-class printer.
    fn default() -> Self {
        Self {
            outer_wall: 200.0,
            inner_wall: 300.0,
            gap_fill: 250.0,
            sparse: 270.0,
            internal_solid: 250.0,
            top: 200.0,
            bridge: 50.0,
            ironing: 30.0,
            support: 150.0,
            support_interface: 80.0,
            first_layer: 50.0,
            travel: 500.0,
        }
    }
}

impl FeatureSpeeds {
    /// The speed a feature prints at, in mm/s.
    ///
    /// # Arguments
    ///
    /// * `feature` - What is printed.
    /// * `first_layer` - Whether it is on the first layer, where
    ///   everything goes at the first layer's speed.
    ///
    /// # Returns
    ///
    /// The speed in mm/s.
    #[must_use]
    pub fn of(&self, feature: Feature, first_layer: bool) -> f64 {
        if first_layer {
            return self.first_layer;
        }
        match feature {
            Feature::OuterWall => self.outer_wall,
            Feature::InnerWall => self.inner_wall,
            Feature::GapFill => self.gap_fill,
            Feature::Sparse => self.sparse,
            Feature::InternalSolid | Feature::Bottom => self.internal_solid,
            Feature::Top => self.top,
            Feature::Bridge => self.bridge,
            Feature::Ironing => self.ironing,
            Feature::Support => self.support,
            Feature::SupportInterface => self.support_interface,
            Feature::Brim | Feature::Skirt => self.first_layer,
        }
    }
}

/// The firmware the G-code is written for.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub enum Flavor {
    /// Marlin and firmware that reads G-code like it.
    #[default]
    Marlin,
    /// Klipper, which is also told the layer count and current layer so
    /// it can show progress.
    Klipper,
}

/// Nozzle and bed temperatures in degrees Celsius; zero leaves a heater
/// off.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Temperatures {
    /// The nozzle on the first layer.
    pub nozzle_first_layer: f64,
    /// The nozzle from the second layer on.
    pub nozzle: f64,
    /// The bed on the first layer.
    pub bed_first_layer: f64,
    /// The bed from the second layer on.
    pub bed: f64,
}

impl Default for Temperatures {
    /// Creality Print's PLA temperatures on a high-temperature plate.
    fn default() -> Self {
        Self {
            nozzle_first_layer: 220.0,
            nozzle: 220.0,
            bed_first_layer: 50.0,
            bed: 50.0,
        }
    }
}

/// How plastic is fed and how fast the nozzle moves.
#[derive(Debug, Clone, PartialEq)]
pub struct GcodeSettings {
    /// Filament diameter in mm.
    pub filament_diameter: f64,
    /// Scales every extrusion, to calibrate a filament's flow.
    pub extrusion_multiplier: f64,
    /// Print and travel speeds.
    pub speeds: FeatureSpeeds,
    /// Retraction, wipe and lift between lines.
    pub retraction: RetractionSettings,
    /// The part-cooling fan and slowing down quick layers.
    pub cooling: CoolingSettings,
    /// The firmware written for.
    pub flavor: Flavor,
    /// Nozzle and bed temperatures.
    pub temperatures: Temperatures,
    /// Custom G-code, with the settings' placeholders filled in; each
    /// layer's `[layer_num]` (from 0) and `[layer_z]` are filled in here.
    pub templates: GcodeTemplates,
}

impl Default for GcodeSettings {
    /// 1.75 mm filament fed as calculated, at the default speeds and
    /// retraction.
    fn default() -> Self {
        Self {
            filament_diameter: 1.75,
            extrusion_multiplier: 1.0,
            speeds: FeatureSpeeds::default(),
            retraction: RetractionSettings::default(),
            cooling: CoolingSettings::default(),
            flavor: Flavor::default(),
            temperatures: Temperatures::default(),
            templates: GcodeTemplates::default(),
        }
    }
}

/// One layer ready to write.
#[derive(Debug, Clone, PartialEq)]
pub struct PlannedLayer {
    /// Height of the layer's top, where the nozzle prints it.
    pub z: Coord,
    /// The layer's thickness.
    pub height: Coord,
    /// What it prints, in order.
    pub extrusions: Vec<Extrusion>,
}

/// Totals over a written G-code file.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct GcodeSummary {
    /// Layers written.
    pub layers: usize,
    /// Filament fed in mm.
    pub filament_mm: f64,
    /// Length of the printed lines in mm.
    pub extruded_mm: f64,
    /// Length of the moves between them in mm.
    pub travel_mm: f64,
}

impl GcodeSummary {
    /// Add another part's totals to these.
    fn add(&mut self, other: Self) {
        self.layers += other.layers;
        self.filament_mm += other.filament_mm;
        self.extruded_mm += other.extruded_mm;
        self.travel_mm += other.travel_mm;
    }
}

/// Write layers as G-code.
///
/// The file sets absolute positions and relative extrusion, then for each
/// layer marks the change (`;LAYER_CHANGE`, `;Z:`, `;HEIGHT:`), moves up,
/// and prints its lines, naming each feature with `;TYPE:` as it starts.
/// Totals go in comments at the end. Start and end G-code are left to the
/// caller.
///
/// # Arguments
///
/// * `out` - Where the G-code goes; it is buffered here.
/// * `layers` - The layers, bottom up.
/// * `settings` - Filament and speeds.
///
/// # Returns
///
/// The totals over every layer.
///
/// # Errors
///
/// Returns [`GcodeError::Io`] if writing fails.
///
/// # Examples
///
/// ```
/// use layerforge_core::{Coord, Point2};
/// use layerforge_gcode::{Extrusion, Feature, GcodeSettings, PlannedLayer, write_gcode};
///
/// let mm = |value| Coord::from_mm(value).expect("in range");
/// let at = |x| Point2::from_mm(x, 0.0).expect("in range");
/// let line = Extrusion {
///     points: vec![at(0.0), at(10.0)],
///     width: mm(0.4),
///     widths: Vec::new(),
///     height: mm(0.2),
///     feature: Feature::Skirt,
///     flow_ratio: 1.0,
/// };
/// let layers = [PlannedLayer { z: mm(0.2), height: mm(0.2), extrusions: vec![line] }];
///
/// let mut out = Vec::new();
/// let summary = write_gcode(&mut out, &layers, &GcodeSettings::default())?;
///
/// assert!(String::from_utf8_lossy(&out).contains(";TYPE:Skirt"));
/// assert!((summary.extruded_mm - 10.0).abs() < 1e-9);
/// # Ok::<(), layerforge_gcode::GcodeError>(())
/// ```
pub fn write_gcode<W: Write>(
    out: W,
    layers: &[PlannedLayer],
    settings: &GcodeSettings,
) -> Result<GcodeSummary, GcodeError> {
    let mut out = BufWriter::new(out);
    out.write_all(prelude(layers.len(), settings).as_bytes())?;
    // How each layer is cooled, from its own lines alone.
    let coolings: Vec<LayerCooling> = layers
        .par_iter()
        .enumerate()
        .map(|(number, layer)| {
            settings
                .cooling
                .layer(number, &layer.extrusions, &settings.speeds)
        })
        .collect();
    // Where each layer starts: the line printed last before it, whose end
    // the nozzle is at and which it wipes back along, and the fan speed
    // the layer before left.
    let mut line = None;
    let mut fan = None;
    let entries: Vec<Entry> = layers
        .iter()
        .zip(&coolings)
        .enumerate()
        .map(|(number, (layer, cooling))| {
            let entry = Entry {
                line,
                fan,
                cooling: *cooling,
            };
            line = layer.extrusions.last().or(line);
            fan = Some(layer.extrusions.last().map_or(cooling.fan, |last| {
                settings
                    .cooling
                    .feature_fan(last.feature, cooling.fan, number)
            }));
            entry
        })
        .collect();
    let mut summary = GcodeSummary::default();
    for (batch, starts) in layers.chunks(BATCH).zip(entries.chunks(BATCH)) {
        let first = summary.layers;
        let texts: Vec<(String, GcodeSummary)> = batch
            .par_iter()
            .zip(starts)
            .enumerate()
            .map(|(offset, (layer, entry))| format_layer(layer, first + offset, entry, settings))
            .collect();
        for (text, totals) in texts {
            out.write_all(text.as_bytes())?;
            summary.add(totals);
        }
    }
    out.write_all(line_block(&settings.templates.end).as_bytes())?;
    writeln!(
        out,
        "; filament used [mm] = {:.2}\n; extruded [mm] = {:.2}\n; travel [mm] = {:.2}",
        summary.filament_mm, summary.extruded_mm, summary.travel_mm
    )?;
    out.flush()?;
    Ok(summary)
}

/// Everything before the first layer: a header, the layer count for
/// Klipper, heating unless the start G-code heats, the start G-code, then
/// absolute positions and relative extrusion.
fn prelude(layer_count: usize, settings: &GcodeSettings) -> String {
    let mut text = format!("; generated by LayerForge {}\n", env!("CARGO_PKG_VERSION"));
    if settings.flavor == Flavor::Klipper {
        let _ = writeln!(text, "SET_PRINT_STATS_INFO TOTAL_LAYER={layer_count}");
    }
    let start = &settings.templates.start;
    let heated = ["M104", "M109", "M140", "M190", "START_PRINT", "PRINT_START"]
        .iter()
        .any(|command| start.contains(command));
    if !heated {
        let temperatures = settings.temperatures;
        for (command, value, note) in [
            ("M140", temperatures.bed_first_layer, "set bed temperature"),
            (
                "M104",
                temperatures.nozzle_first_layer,
                "set nozzle temperature",
            ),
            (
                "M190",
                temperatures.bed_first_layer,
                "wait for bed temperature",
            ),
            (
                "M109",
                temperatures.nozzle_first_layer,
                "wait for nozzle temperature",
            ),
        ] {
            if value > 0.0 {
                let _ = writeln!(text, "{command} S{value:.0} ; {note}");
            }
        }
    }
    text.push_str(&line_block(start));
    text.push_str("G90 ; absolute positions\nM83 ; relative extrusion\n");
    text
}

/// A block of custom G-code ending with a line break, or nothing.
fn line_block(block: &str) -> String {
    let block = block.trim_end();
    if block.is_empty() {
        String::new()
    } else {
        format!("{block}\n")
    }
}

/// A number as short as it can be written: `0.2`, not `0.200`.
fn short_number(value: f64) -> String {
    let text = format!("{value:.3}");
    text.trim_end_matches('0').trim_end_matches('.').to_owned()
}

/// Area of a bead's cross-section in mm^2: a rectangle with half-round
/// ends, like [`layerforge_path::Flow::cross_section_mm2`], or an ellipse
/// for a bead narrower than it is tall.
fn bead_area(width: f64, height: f64) -> f64 {
    if width >= height {
        (width - height) * height + PI * height * height / 4.0
    } else {
        PI * width * height / 4.0
    }
}

/// How the nozzle comes to a layer.
#[derive(Debug, Clone, Copy)]
struct Entry<'a> {
    /// The line printed just before the layer, if any.
    line: Option<&'a Extrusion>,
    /// The fan speed before the layer, if set.
    fan: Option<f64>,
    /// How the layer is cooled.
    cooling: LayerCooling,
}

/// The text of one layer and its totals. `number` counts layers from 0.
fn format_layer(
    layer: &PlannedLayer,
    number: usize,
    entry: &Entry,
    settings: &GcodeSettings,
) -> (String, GcodeSummary) {
    let points: usize = layer.extrusions.iter().map(|line| line.points.len()).sum();
    let mut head = Head {
        // About 30 bytes a move.
        text: String::with_capacity(200 + 30 * points),
        settings,
        totals: GcodeSummary {
            layers: 1,
            ..GcodeSummary::default()
        },
        feedrate: None,
        z: layer.z.to_mm(),
        first_layer: number == 0,
        cooling: entry.cooling,
        fan: entry.fan,
    };
    let templates = &settings.templates;
    let fill = |template: &str| {
        line_block(&fill_template(template, |name, _| match name {
            "layer_num" => Some(number.to_string()),
            "layer_z" => Some(short_number(layer.z.to_mm())),
            _ => None,
        }))
    };
    head.text.push_str(&fill(&templates.before_layer_change));
    // Writing to a `String` cannot fail, so its results are dropped.
    let _ = writeln!(
        head.text,
        ";LAYER_CHANGE\n;Z:{z:.3}\n;HEIGHT:{height:.3}",
        z = head.z,
        height = layer.height.to_mm(),
    );
    head.text.push_str(&fill(&templates.layer_change));
    if settings.flavor == Flavor::Klipper {
        let _ = writeln!(
            head.text,
            "SET_PRINT_STATS_INFO CURRENT_LAYER={}",
            number + 1
        );
    }
    if number == 1 {
        // The second layer goes to the ordinary temperatures.
        let temperatures = settings.temperatures;
        for (command, first, later) in [
            ("M104", temperatures.nozzle_first_layer, temperatures.nozzle),
            ("M140", temperatures.bed_first_layer, temperatures.bed),
        ] {
            if later > 0.0 && (later - first).abs() > f64::EPSILON {
                let _ = writeln!(head.text, "{command} S{later:.0}");
            }
        }
    }
    let layer_fan = head.cooling.fan;
    head.set_fan(layer_fan);
    let mut previous = entry.line;
    let mut feature = None;
    for line in &layer.extrusions {
        // The layer's first line moves the nozzle to the layer's height.
        head.travel(previous, line.start(), feature.is_none());
        if feature != Some(line.feature) {
            feature = Some(line.feature);
            let _ = writeln!(head.text, ";TYPE:{}", line.feature.label());
            head.set_fan(
                settings
                    .cooling
                    .feature_fan(line.feature, layer_fan, number),
            );
        }
        head.extrude(line);
        previous = Some(line);
    }
    (head.text, head.totals)
}

/// The nozzle while one layer is written: the text so far, its totals,
/// and the feedrate last set.
struct Head<'a> {
    text: String,
    settings: &'a GcodeSettings,
    totals: GcodeSummary,
    feedrate: Option<f64>,
    /// The layer's height in mm, where it prints.
    z: f64,
    first_layer: bool,
    /// How the layer is cooled.
    cooling: LayerCooling,
    /// The fan speed last set, in percent.
    fan: Option<f64>,
}

impl Head<'_> {
    /// End the move being written, adding an `F` word if the feedrate
    /// changes.
    fn end_move(&mut self, speed: f64) {
        let feedrate = speed * 60.0;
        if self.feedrate != Some(feedrate) {
            self.feedrate = Some(feedrate);
            let _ = write!(self.text, " F{feedrate:.0}");
        }
        self.text.push('\n');
    }

    /// Move from the end of the `previous` line, if any, to `to`. At a
    /// `layer_change` the nozzle also moves to the layer's height. Long
    /// travels, and layer changes if set, retract (wiping back along the
    /// previous line), lift, move, come down and push the filament back.
    fn travel(&mut self, previous: Option<&Extrusion>, to: Point2, layer_change: bool) {
        let retraction = self.settings.retraction;
        let from = previous.map(Extrusion::end);
        let distance = from.map_or(0.0, |from| length(from, to));
        let retract = previous.is_some() && retraction.retracts(distance, layer_change);
        let mut at = from;
        if retract {
            at = Some(self.retract(previous));
        }
        let lift = if retract && retraction.lifts_at(self.z) {
            retraction.lift
        } else {
            0.0
        };
        let travel_speed = self.settings.speeds.travel;
        let sloped = lift > 0.0 && retraction.lift_type == ZHop::Slope && !layer_change;
        if let (true, Some(start)) = (sloped, at) {
            // Up a ramp at the start of the move; a move shorter than the
            // ramp rises only part of the way.
            let span = length(start, to);
            let ramp = lift / retraction.lift_slope_deg.to_radians().tan().max(1e-6);
            let share = if span > 0.0 {
                (ramp / span).min(1.0)
            } else {
                1.0
            };
            let top = between(start, to, share);
            let _ = write!(
                self.text,
                "G1 X{:.3} Y{:.3} Z{:.3}",
                top.x.to_mm(),
                top.y.to_mm(),
                self.z + lift * (span / ramp).min(1.0),
            );
            self.end_move(travel_speed);
            self.totals.travel_mm += length(start, top);
            at = Some(top);
        } else if layer_change || lift > 0.0 {
            let _ = write!(self.text, "G1 Z{:.3}", self.z + lift);
            self.end_move(retraction.lift_speed);
        }
        if at != Some(to) {
            if let Some(start) = at {
                self.totals.travel_mm += length(start, to);
            }
            let _ = write!(self.text, "G0 X{:.3} Y{:.3}", to.x.to_mm(), to.y.to_mm());
            self.end_move(travel_speed);
        }
        if lift > 0.0 {
            let _ = write!(self.text, "G1 Z{:.3}", self.z);
            self.end_move(retraction.lift_speed);
        }
        if retract {
            let feed = retraction.length + retraction.restart_extra;
            self.totals.filament_mm += retraction.restart_extra;
            let _ = write!(self.text, "G1 E{feed:.5}");
            self.end_move(retraction.deretraction_speed);
        }
    }

    /// Pull the filament back, wiping back along `previous` while the
    /// last part of it goes if wiping is on.
    ///
    /// Returns where the nozzle ends.
    fn retract(&mut self, previous: Option<&Extrusion>) -> Point2 {
        let retraction = self.settings.retraction;
        let end = previous.map_or_else(Point2::default, Extrusion::end);
        let path = match previous {
            Some(line) if retraction.wipe && retraction.wipe_distance > 0.0 => {
                wipe_path(&line.points, retraction.wipe_distance)
            }
            _ => Vec::new(),
        };
        let wiped: f64 = path.windows(2).map(|pair| length(pair[0], pair[1])).sum();
        let before = if wiped > 0.0 {
            retraction.length * retraction.retract_before_wipe.clamp(0.0, 1.0)
        } else {
            retraction.length
        };
        if before > 0.0 {
            let _ = write!(self.text, "G1 E{:.5}", -before);
            self.end_move(retraction.speed);
        }
        let during = retraction.length - before;
        for pair in path.windows(2) {
            let feed = during * length(pair[0], pair[1]) / wiped;
            let _ = write!(
                self.text,
                "G1 X{:.3} Y{:.3} E{:.5}",
                pair[1].x.to_mm(),
                pair[1].y.to_mm(),
                -feed
            );
            self.end_move(retraction.wipe_speed);
        }
        path.last().copied().unwrap_or(end)
    }

    /// Set the part-cooling fan to `percent`, if it is not already.
    fn set_fan(&mut self, percent: f64) {
        if self.fan == Some(percent) {
            return;
        }
        self.fan = Some(percent);
        if percent > 0.0 {
            let _ = writeln!(self.text, "M106 S{:.0}", percent.min(100.0) * 2.55);
        } else {
            self.text.push_str("M107\n");
        }
    }

    /// Print a line, which starts where the nozzle is.
    fn extrude(&mut self, line: &Extrusion) {
        let settings = self.settings;
        let filament_area = PI * settings.filament_diameter * settings.filament_diameter / 4.0;
        let feed_per_volume = settings.extrusion_multiplier / filament_area;
        let cooling = settings.cooling;
        let full_speed = settings.speeds.of(line.feature, self.first_layer);
        let speed = if cooling.keep_outer_wall_speed && line.feature == Feature::OuterWall {
            full_speed
        } else {
            // Slowed down, but never below the slowest allowed, nor
            // above the line's own speed.
            (full_speed * self.cooling.speed_factor)
                .max(cooling.slow_down_min_speed.min(full_speed))
        };
        let height = line.height.to_mm();
        for (index, pair) in line.points.windows(2).enumerate() {
            let distance = length(pair[0], pair[1]);
            if distance <= 0.0 {
                continue;
            }
            let width = f64::midpoint(
                line.width_at(index).to_mm(),
                line.width_at(index + 1).to_mm(),
            );
            let feed = bead_area(width, height) * distance * line.flow_ratio * feed_per_volume;
            self.totals.extruded_mm += distance;
            self.totals.filament_mm += feed;
            let _ = write!(
                self.text,
                "G1 X{:.3} Y{:.3} E{feed:.5}",
                pair[1].x.to_mm(),
                pair[1].y.to_mm()
            );
            self.end_move(speed);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn mm(value: f64) -> Coord {
        Coord::from_mm(value).expect("in range")
    }

    fn at(x: f64, y: f64) -> Point2 {
        Point2::from_mm(x, y).expect("in range")
    }

    fn line(points: Vec<Point2>, feature: Feature) -> Extrusion {
        Extrusion {
            points,
            width: mm(0.4),
            widths: Vec::new(),
            height: mm(0.2),
            feature,
            flow_ratio: 1.0,
        }
    }

    fn layer(z: f64, extrusions: Vec<Extrusion>) -> PlannedLayer {
        PlannedLayer {
            z: mm(z),
            height: mm(0.2),
            extrusions,
        }
    }

    /// G-code without retraction or slowing down.
    fn gcode(layers: &[PlannedLayer]) -> (String, GcodeSummary) {
        let settings = GcodeSettings {
            retraction: RetractionSettings {
                length: 0.0,
                ..RetractionSettings::default()
            },
            cooling: CoolingSettings {
                slow_down: false,
                ..CoolingSettings::default()
            },
            ..GcodeSettings::default()
        };
        with(layers, &settings)
    }

    fn with(layers: &[PlannedLayer], settings: &GcodeSettings) -> (String, GcodeSummary) {
        let mut out = Vec::new();
        let summary = write_gcode(&mut out, layers, settings).expect("writes");
        (String::from_utf8(out).expect("ASCII"), summary)
    }

    #[test]
    fn extrusion_follows_the_bead_and_filament() {
        let layers = [layer(
            0.2,
            vec![line(vec![at(0.0, 0.0), at(10.0, 0.0)], Feature::Skirt)],
        )];

        let (text, summary) = gcode(&layers);

        // (0.4 - 0.2) x 0.2 + pi x 0.01 = 0.0714 mm^2 over 10 mm, through
        // 1.75 mm filament (2.405 mm^2): 0.29691 mm.
        assert!(text.contains("G1 X10.000 Y0.000 E0.29691 F3000"), "{text}");
        assert!((summary.filament_mm - 0.29691).abs() < 1e-5);
        assert!(text.contains(";LAYER_CHANGE\n;Z:0.200\n;HEIGHT:0.200\nM107\nG1 Z0.200"));
    }

    #[test]
    fn travel_and_features_are_marked_only_when_they_change() {
        let walls = vec![
            line(vec![at(0.0, 0.0), at(5.0, 0.0)], Feature::OuterWall),
            line(vec![at(5.0, 0.0), at(5.0, 5.0)], Feature::OuterWall),
            line(vec![at(0.0, 5.0), at(5.0, 5.0)], Feature::Sparse),
        ];
        let layers = [layer(0.2, Vec::new()), layer(0.4, walls)];

        let (text, summary) = gcode(&layers);

        assert_eq!(text.matches(";TYPE:").count(), 2);
        // One move to the start, one between the second and third lines.
        assert_eq!(text.matches("G0 ").count(), 2);
        assert!((summary.travel_mm - 5.0).abs() < 1e-9);
        // Sparse infill at 270 mm/s after the outer wall's 200.
        assert!(text.contains("F12000") && text.contains("F16200"));
        assert_eq!(summary.layers, 2);
    }

    #[test]
    fn layers_after_a_batch_continue_from_where_the_last_ended() {
        let layers: Vec<PlannedLayer> = (1..=BATCH + 2)
            .map(|index| {
                #[allow(clippy::cast_precision_loss)]
                let z = 0.2 * index as f64;
                layer(
                    z,
                    vec![line(vec![at(0.0, 0.0), at(10.0, 0.0)], Feature::Sparse)],
                )
            })
            .collect();

        let (_, summary) = gcode(&layers);

        // Each layer goes back 10 mm to its start, except the first.
        #[allow(clippy::cast_precision_loss)]
        let expected = 10.0 * (layers.len() - 1) as f64;
        assert!((summary.travel_mm - expected).abs() < 1e-6);
    }

    /// Two 10 mm lines along X, 20 mm apart, on one layer.
    fn apart() -> [PlannedLayer; 1] {
        [layer(
            0.2,
            vec![
                line(vec![at(0.0, 0.0), at(10.0, 0.0)], Feature::Sparse),
                line(vec![at(30.0, 0.0), at(40.0, 0.0)], Feature::Sparse),
            ],
        )]
    }

    #[test]
    fn long_travels_retract_wipe_lift_and_come_back() {
        let settings = GcodeSettings {
            retraction: RetractionSettings {
                lift_type: ZHop::Normal,
                restart_extra: 0.1,
                ..RetractionSettings::default()
            },
            ..GcodeSettings::default()
        };

        let (text, summary) = with(&apart(), &settings);

        let travel: Vec<&str> = text
            .lines()
            .skip_while(|line| !line.starts_with("G1 X10.000"))
            .skip(1)
            .take(6)
            .collect();
        assert_eq!(
            travel,
            [
                // 70% of 0.8 mm first, the rest over a 1 mm wipe back.
                "G1 E-0.56000 F1800",
                "G1 X9.000 Y0.000 E-0.24000 F14400",
                "G1 Z0.400 F600",
                "G0 X30.000 Y0.000 F30000",
                "G1 Z0.200 F600",
                "G1 E0.90000 F1800",
            ]
        );
        // The travel starts where the wipe ended.
        assert!((summary.travel_mm - 21.0).abs() < 1e-9);
    }

    #[test]
    fn sloped_lifts_rise_along_the_travel() {
        let (text, _) = with(&apart(), &GcodeSettings::default());

        // 0.2 mm up at 3 degrees takes 3.816 mm of the move.
        assert!(text.contains("G1 X12.816 Y0.000 Z0.400"), "{text}");
        assert!(text.contains("G0 X30.000 Y0.000"));
    }

    #[test]
    fn layer_changes_retract_and_move_up() {
        let mut layers = vec![layer(
            0.2,
            vec![line(vec![at(0.0, 0.0), at(10.0, 0.0)], Feature::Sparse)],
        )];
        layers.push(layer(
            0.4,
            vec![line(vec![at(10.0, 0.0), at(0.0, 0.0)], Feature::Sparse)],
        ));

        let (text, _) = with(&layers, &GcodeSettings::default());

        let second = &text[text.rfind(";LAYER_CHANGE").expect("two layers")..];
        let lines: Vec<&str> = second.lines().take(10).collect();
        assert!(lines.contains(&"G1 E-0.56000 F1800"));
        assert!(lines.contains(&"G1 Z0.600 F600"));
        assert!(lines.iter().any(|line| line.starts_with("G1 Z0.400 ")));
        assert!(lines.contains(&"G1 E0.80000 F1800"));
    }

    #[test]
    fn short_travels_go_straight() {
        let layers = [layer(
            0.2,
            vec![
                line(vec![at(0.0, 0.0), at(10.0, 0.0)], Feature::Sparse),
                line(vec![at(10.0, 1.0), at(0.0, 1.0)], Feature::Sparse),
            ],
        )];

        let (text, _) = with(&layers, &GcodeSettings::default());

        assert!(!text.contains("E-"));
    }

    #[test]
    fn templates_frame_the_print_and_each_layer() {
        let settings = GcodeSettings {
            flavor: Flavor::Klipper,
            temperatures: Temperatures {
                nozzle: 210.0,
                ..Temperatures::default()
            },
            templates: GcodeTemplates {
                start: "START_PRINT".to_owned(),
                end: "END_PRINT\n\n".to_owned(),
                before_layer_change: ";BEFORE [layer_num] [layer_z] [other]".to_owned(),
                layer_change: String::new(),
            },
            ..GcodeSettings::default()
        };
        let layers = [layer(0.2, Vec::new()), layer(0.4, Vec::new())];

        let (text, _) = with(&layers, &settings);

        let lines: Vec<&str> = text.lines().collect();
        assert_eq!(
            lines[1..6],
            [
                "SET_PRINT_STATS_INFO TOTAL_LAYER=2",
                "START_PRINT",
                "G90 ; absolute positions",
                "M83 ; relative extrusion",
                ";BEFORE 0 0.2 [other]",
            ]
        );
        assert!(text.contains(";BEFORE 1 0.4 [other]\n;LAYER_CHANGE"));
        assert!(text.contains("SET_PRINT_STATS_INFO CURRENT_LAYER=2\nM104 S210\n"));
        assert!(text.contains("END_PRINT\n; filament used"));
        // The start G-code heats, so no heating is added.
        assert!(!text.contains("M109"));
    }

    #[test]
    fn heating_comes_first_when_the_start_gcode_does_not_heat() {
        let (text, _) = with(&[], &GcodeSettings::default());

        assert!(text.contains("M140 S50 ; set bed temperature\nM104 S220"));
        assert!(text.contains("M190 S50 ; wait for bed temperature\nM109 S220"));
    }

    #[test]
    fn the_fan_comes_on_after_the_first_layer_and_quick_layers_slow_down() {
        // A 10 mm line takes far less than 5 seconds.
        let layers: Vec<PlannedLayer> = [0.2, 0.4]
            .map(|z| {
                layer(
                    z,
                    vec![line(vec![at(0.0, 0.0), at(10.0, 0.0)], Feature::Bridge)],
                )
            })
            .to_vec();
        let settings = GcodeSettings {
            cooling: CoolingSettings {
                fan_min_speed: 40.0,
                fan_max_speed: 60.0,
                bridge_fan_speed: Some(80.0),
                ..CoolingSettings::default()
            },
            ..GcodeSettings::default()
        };

        let (text, _) = with(&layers, &settings);

        let second = &text[text.rfind(";LAYER_CHANGE").expect("two layers")..];
        // The fan stays off on the first layer, bridge or not.
        assert!(text.contains(";HEIGHT:0.200\nM107\n"));
        assert_eq!(text.matches("M107").count(), 1);
        // The layer's fan, then the bridge's.
        assert!(second.contains("M106 S153\n"));
        assert!(second.contains(";TYPE:Bridge\nM106 S204\n"));
        // Slowed to the 10 mm/s floor: 10 mm in at most 1 s is far too
        // quick for the 5 seconds a layer takes.
        assert!(second.contains("E0.29691 F600"), "{second}");
    }

    #[test]
    fn thin_beads_are_elliptical() {
        assert!((bead_area(0.1, 0.2) - PI * 0.02 / 4.0).abs() < 1e-12);
        assert!((bead_area(0.2, 0.2) - PI * 0.04 / 4.0).abs() < 1e-12);
    }
}
