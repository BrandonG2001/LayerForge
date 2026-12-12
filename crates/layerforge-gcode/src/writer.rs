//! Writing planned layers out as G-code.
//!
//! Positions are absolute (`G90`) and extrusion relative (`M83`), so each
//! layer's text depends only on where the layer before it ended. That lets
//! a batch of layers be formatted in parallel, then written in order
//! through a buffer, so the whole file is never held in memory.

use std::f64::consts::PI;
use std::fmt::Write as _;
use std::io::{BufWriter, Write};

use layerforge_core::{Coord, Point2, Polygon};
use rayon::prelude::*;

use crate::arc::{Arc, fit_arc};
use crate::avoid::{Boundaries, DetourLimit};
use crate::cooling::{CoolingSettings, LayerCooling};
use crate::motion::{Commanded, Dynamics, MotionSettings, Planner};
use crate::scarf::ScarfSpeed;
use crate::template::{GcodeTemplates, fill_template};
use crate::thumbnail::{Thumbnail, thumbnail_block};
use crate::travel::{RetractionMethod, RetractionSettings, ZHop, between, length, wipe_path};
use crate::{Extrusion, Feature, GcodeError};

/// Layers formatted at once before being written.
const BATCH: usize = 64;

/// A value for each feature and for travel: speeds in mm/s, accelerations
/// in mm/s^2 or jerks in mm/s.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct PerFeature {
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

impl PerFeature {
    /// Creality Print's speeds for a K1-class printer, in mm/s.
    #[must_use]
    pub const fn default_speeds() -> Self {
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

    /// The same value for everything.
    ///
    /// # Arguments
    ///
    /// * `value` - The value for every feature and for travel.
    ///
    /// # Returns
    ///
    /// The table.
    #[must_use]
    pub const fn uniform(value: f64) -> Self {
        Self {
            outer_wall: value,
            inner_wall: value,
            gap_fill: value,
            sparse: value,
            internal_solid: value,
            top: value,
            bridge: value,
            ironing: value,
            support: value,
            support_interface: value,
            first_layer: value,
            travel: value,
        }
    }

    /// The value for a feature.
    ///
    /// # Arguments
    ///
    /// * `feature` - What is printed.
    /// * `first_layer` - Whether it is on the first layer, where
    ///   everything takes the first layer's value.
    ///
    /// # Returns
    ///
    /// The feature's value.
    #[must_use]
    pub fn of(&self, feature: Feature, first_layer: bool) -> f64 {
        if first_layer {
            return self.first_layer;
        }
        match feature {
            Feature::OuterWall => self.outer_wall,
            Feature::InnerWall => self.inner_wall,
            Feature::GapFill => self.gap_fill,
            Feature::Sparse | Feature::PrimeTower => self.sparse,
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

/// Bed temperatures in degrees Celsius; zero leaves the heater off.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Temperatures {
    /// The bed on the first layer.
    pub bed_first_layer: f64,
    /// The bed from the second layer on.
    pub bed: f64,
}

impl Default for Temperatures {
    /// Creality Print's PLA temperatures on a high-temperature plate.
    fn default() -> Self {
        Self {
            bed_first_layer: 50.0,
            bed: 50.0,
        }
    }
}

/// One filament the printer can load.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Filament {
    /// Its diameter in mm.
    pub diameter: f64,
    /// Scales every extrusion, to calibrate its flow.
    pub extrusion_multiplier: f64,
    /// Its density in g/cm^3, to weigh what is used.
    pub density: f64,
    /// The nozzle's temperature for it on the first layer, in degrees
    /// Celsius; zero leaves the heater as it is.
    pub nozzle_first_layer: f64,
    /// The nozzle's temperature for it from the second layer on.
    pub nozzle: f64,
}

impl Filament {
    /// 1.75 mm PLA at Creality Print's temperatures, fed as calculated.
    pub const PLA: Self = Self {
        diameter: 1.75,
        extrusion_multiplier: 1.0,
        density: 1.24,
        nozzle_first_layer: 220.0,
        nozzle: 220.0,
    };

    /// Cross-section in mm^2.
    fn area(&self) -> f64 {
        PI * self.diameter * self.diameter / 4.0
    }

    /// Grams in each mm fed.
    fn grams_per_mm(&self) -> f64 {
        self.area() * self.density / 1000.0
    }

    /// The nozzle's temperature for it, on the first layer or later.
    fn nozzle_on(&self, first_layer: bool) -> f64 {
        if first_layer {
            self.nozzle_first_layer
        } else {
            self.nozzle
        }
    }
}

impl Default for Filament {
    /// [`Filament::PLA`].
    fn default() -> Self {
        Self::PLA
    }
}

/// How plastic is fed and how fast the nozzle moves.
#[derive(Debug, Clone, PartialEq)]
pub struct GcodeSettings {
    /// The filaments lines print with, by [`Extrusion::filament`]; a
    /// filament past the end is taken to be the first, and with none,
    /// [`Filament::PLA`].
    pub filaments: Vec<Filament>,
    /// Print and travel speeds in mm/s.
    pub speeds: PerFeature,
    /// Acceleration, jerk and pressure advance, and the printer's limits.
    pub motion: MotionSettings,
    /// How far in mm arcs may stray from curved lines, which are then
    /// written as `G2`/`G3` arcs; `None` writes straight moves only.
    /// Klipper needs `[gcode_arcs]` in its config to accept arcs.
    pub arc_tolerance: Option<f64>,
    /// Pictures of the plate written at the top of the file.
    pub thumbnails: Vec<Thumbnail>,
    /// Route travel along the outer walls rather than across them, going
    /// out of the way at most as far as the limit allows; `None` travels
    /// straight.
    pub avoid_crossing_walls: Option<DetourLimit>,
    /// Layers over which print speeds rise evenly from the first layer's
    /// to their own; 0 or 1 for full speed from the second layer.
    pub slow_down_layers: usize,
    /// Speeds in mm/s of walls hanging out by up to a quarter, a half,
    /// three quarters and all of their width, if overhangs slow down;
    /// zero keeps a quarter at the wall's own speed.
    pub overhang_speeds: Option<[f64; 4]>,
    /// How fast the sloped parts of scarf seams print.
    pub scarf_speed: ScarfSpeed,
    /// The fastest the prime tower prints, in mm/s; otherwise it prints
    /// like sparse infill.
    pub purge_speed: f64,
    /// Retraction, wipe and lift between lines.
    pub retraction: RetractionSettings,
    /// The part-cooling fan and slowing down quick layers.
    pub cooling: CoolingSettings,
    /// The firmware written for.
    pub flavor: Flavor,
    /// Bed temperatures.
    pub temperatures: Temperatures,
    /// Custom G-code, with the settings' placeholders filled in; each
    /// layer's `[layer_num]` (from 0) and `[layer_z]` are filled in here.
    pub templates: GcodeTemplates,
}

impl Default for GcodeSettings {
    /// 1.75 mm PLA fed as calculated, at the default speeds and
    /// retraction, leaving acceleration and jerk to the firmware.
    fn default() -> Self {
        Self {
            filaments: vec![Filament::PLA],
            speeds: PerFeature::default_speeds(),
            motion: MotionSettings::default(),
            arc_tolerance: None,
            thumbnails: Vec::new(),
            avoid_crossing_walls: None,
            slow_down_layers: 0,
            overhang_speeds: None,
            scarf_speed: ScarfSpeed::default(),
            purge_speed: 90.0,
            retraction: RetractionSettings::default(),
            cooling: CoolingSettings::default(),
            flavor: Flavor::default(),
            temperatures: Temperatures::default(),
            templates: GcodeTemplates::default(),
        }
    }
}

impl GcodeSettings {
    /// The filament numbered `index` (from 0).
    ///
    /// # Arguments
    ///
    /// * `index` - The filament's number, as in [`Extrusion::filament`].
    ///
    /// # Returns
    ///
    /// The filament, the first one if there is no such filament, or
    /// [`Filament::PLA`] if there are none.
    #[must_use]
    pub fn filament(&self, index: usize) -> &Filament {
        self.filaments
            .get(index)
            .or_else(|| self.filaments.first())
            .unwrap_or(&Filament::PLA)
    }

    /// The speed `feature` prints at on layer `number` (from 0) in mm/s:
    /// the first layer's speed on the first layer, rising evenly to the
    /// feature's own over [`Self::slow_down_layers`].
    pub(crate) fn print_speed(&self, feature: Feature, number: usize) -> f64 {
        let first = self.speeds.of(feature, true);
        let full = self.speeds.of(feature, false);
        if number >= self.slow_down_layers.max(1) {
            return full;
        }
        // Layer counts are small, so they are exact as `f64`.
        #[expect(clippy::cast_precision_loss)]
        let share = number as f64 / self.slow_down_layers.max(1) as f64;
        first + (full - first) * share
    }

    /// The speed `line` prints at on layer `number` (from 0) in mm/s: its
    /// feature's, or for an overhanging wall the speed of the quarter of
    /// its width hanging out, when [`Self::overhang_speeds`] gives one;
    /// the prime tower no faster than [`Self::purge_speed`].
    pub(crate) fn line_speed(&self, line: &Extrusion, number: usize) -> f64 {
        let speed = self.print_speed(line.feature, number);
        if line.feature == Feature::PrimeTower {
            return speed.min(self.purge_speed);
        }
        match (line.overhang, self.overhang_speeds) {
            (Some(share), Some(speeds)) => {
                // `share` is the least hanging out, so a quarter's own
                // threshold falls in that quarter.
                #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
                let quarter = ((share * 4.0 + 1e-9).floor().max(0.0) as usize).min(3);
                Some(speeds[quarter])
                    .filter(|&overhang| overhang > 0.0)
                    .unwrap_or(speed)
            }
            _ => speed,
        }
    }
}

/// One layer ready to write.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct PlannedLayer {
    /// Height of the layer's top, where the nozzle prints it.
    pub z: Coord,
    /// The layer's thickness.
    pub height: Coord,
    /// What it prints, in order.
    pub extrusions: Vec<Extrusion>,
    /// The outer walls' lines, counter-clockwise round the part and
    /// clockwise round holes, which travel keeps from crossing when
    /// [`GcodeSettings::avoid_crossing_walls`] is set.
    pub outer_walls: Vec<Polygon>,
    /// The outlines of the areas inside the innermost walls, oriented the
    /// same way, for [`RetractionSettings::reduce_infill_retraction`].
    pub infill_areas: Vec<Polygon>,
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
    /// Weight of the filament fed in grams.
    pub filament_g: f64,
    /// Estimated printing time in seconds, from the first layer to the
    /// last; the start and end G-code (heating, homing) are not counted.
    pub time_s: f64,
}

impl GcodeSummary {
    /// The estimated printing time as hours, minutes and seconds, such as
    /// `1h 2m 3s`, `4m 5s` or `6s`.
    ///
    /// # Returns
    ///
    /// The time as text.
    ///
    /// # Examples
    ///
    /// ```
    /// use layerforge_gcode::GcodeSummary;
    ///
    /// let summary = GcodeSummary { time_s: 3723.4, ..GcodeSummary::default() };
    /// assert_eq!(summary.print_time(), "1h 2m 3s");
    /// ```
    #[must_use]
    pub fn print_time(&self) -> String {
        // `as` from a float saturates and rounds toward zero; the value is
        // rounded and never negative here.
        #[expect(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
        let total = self.time_s.max(0.0).round() as u64;
        let (hours, minutes, seconds) = (total / 3600, total / 60 % 60, total % 60);
        match (hours, minutes) {
            (0, 0) => format!("{seconds}s"),
            (0, _) => format!("{minutes}m {seconds}s"),
            _ => format!("{hours}h {minutes}m {seconds}s"),
        }
    }

    /// Add another part's totals to these.
    fn add(&mut self, other: Self) {
        self.layers += other.layers;
        self.filament_mm += other.filament_mm;
        self.extruded_mm += other.extruded_mm;
        self.travel_mm += other.travel_mm;
        self.filament_g += other.filament_g;
        self.time_s += other.time_s;
    }
}

/// Write layers as G-code.
///
/// The file starts with heating (unless the start G-code heats), the
/// start G-code and pressure advance, and sets absolute positions and
/// relative extrusion. Each layer then marks the change (`;LAYER_CHANGE`,
/// `;Z:`, `;HEIGHT:`), moves up, and prints its lines, naming each feature
/// with `;TYPE:` as it starts and setting its fan, acceleration and jerk
/// when they change. The end G-code follows, then the totals and the
/// estimated printing time in comments.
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
///     heights: Vec::new(),
///     lowered: Vec::new(),
///     feature: Feature::Skirt,
///     flow_ratio: 1.0,
///     overhang: None,
///     filament: 0,
///     flushable: false,
/// };
/// let layers = [PlannedLayer {
///     z: mm(0.2),
///     height: mm(0.2),
///     extrusions: vec![line],
///     ..PlannedLayer::default()
/// }];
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
    // The filament loaded at the start: the first one printed with.
    let mut filament = layers
        .iter()
        .find_map(|layer| layer.extrusions.first())
        .map_or(0, |line| line.filament);
    out.write_all(prelude(layers.len(), settings, filament).as_bytes())?;
    // How each layer is cooled, from its own lines alone.
    let coolings: Vec<LayerCooling> = layers
        .par_iter()
        .enumerate()
        .map(|(number, layer)| {
            settings.cooling.layer(
                number,
                &layer.extrusions,
                |line| settings.line_speed(line, number),
                settings.speeds.travel,
            )
        })
        .collect();
    // Where each layer starts: the line printed last before it, whose end
    // the nozzle is at and which it wipes back along, the height it was
    // printed at, the filament loaded, and the fan speed and acceleration
    // the layer before left.
    let mut line = None;
    let mut z = layers.first().map_or(0.0, |layer| layer.z.to_mm());
    let mut fan = None;
    let mut commanded = Commanded::default();
    let entries: Vec<Entry> = layers
        .iter()
        .zip(&coolings)
        .enumerate()
        .map(|(number, (layer, cooling))| {
            let entry = Entry {
                line,
                z,
                filament,
                fan,
                commanded,
                cooling: *cooling,
            };
            if let Some(last) = layer.extrusions.last() {
                line = Some(last);
                z = layer.z.to_mm();
                filament = last.filament;
                fan = Some(settings.cooling.feature_fan(last, cooling.fan, number));
                commanded = settings.motion.commanded(Some(last.feature), number == 0);
            } else {
                fan = Some(cooling.fan);
            }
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
        "; filament used [mm] = {:.2}\n; filament used [g] = {:.2}\n; extruded [mm] = {:.2}\n\
         ; travel [mm] = {:.2}\n; estimated printing time = {}",
        summary.filament_mm,
        summary.filament_g,
        summary.extruded_mm,
        summary.travel_mm,
        summary.print_time(),
    )?;
    out.flush()?;
    Ok(summary)
}

/// Everything before the first layer: a header, the thumbnails, the layer
/// count for Klipper, heating (for the `filament` loaded first) unless the
/// start G-code heats, the start G-code, pressure advance, then absolute
/// positions and relative extrusion.
fn prelude(layer_count: usize, settings: &GcodeSettings, filament: usize) -> String {
    let mut text = format!("; generated by LayerForge {}\n", env!("CARGO_PKG_VERSION"));
    for thumbnail in &settings.thumbnails {
        text.push_str(&thumbnail_block(thumbnail));
    }
    if settings.flavor == Flavor::Klipper {
        let _ = writeln!(text, "SET_PRINT_STATS_INFO TOTAL_LAYER={layer_count}");
    }
    let start = &settings.templates.start;
    let heated = ["M104", "M109", "M140", "M190", "START_PRINT", "PRINT_START"]
        .iter()
        .any(|command| start.contains(command));
    if !heated {
        let temperatures = settings.temperatures;
        let nozzle = settings.filament(filament).nozzle_first_layer;
        for (command, value, note) in [
            ("M140", temperatures.bed_first_layer, "set bed temperature"),
            ("M104", nozzle, "set nozzle temperature"),
            (
                "M190",
                temperatures.bed_first_layer,
                "wait for bed temperature",
            ),
            ("M109", nozzle, "wait for nozzle temperature"),
        ] {
            if value > 0.0 {
                let _ = writeln!(text, "{command} S{value:.0} ; {note}");
            }
        }
    }
    text.push_str(&line_block(start));
    if let Some(advance) = settings.motion.pressure_advance {
        let _ = match settings.flavor {
            Flavor::Marlin => writeln!(text, "M900 K{advance} ; pressure advance"),
            Flavor::Klipper => writeln!(text, "SET_PRESSURE_ADVANCE ADVANCE={advance}"),
        };
    }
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
pub(crate) fn bead_area(width: f64, height: f64) -> f64 {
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
    /// The height in mm that line was printed at.
    z: f64,
    /// The filament loaded.
    filament: usize,
    /// The fan speed before the layer, if set.
    fan: Option<f64>,
    /// The acceleration and jerk set before the layer.
    commanded: Commanded,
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
    let start = entry
        .line
        .map(Extrusion::end)
        .or_else(|| layer.extrusions.first().map(Extrusion::start))
        .unwrap_or_default();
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
        number,
        filament: entry.filament,
        cooling: entry.cooling,
        fan: entry.fan,
        commanded: entry.commanded,
        dynamics: settings.motion.dynamics(entry.commanded),
        walls: settings
            .avoid_crossing_walls
            .map(|_| Boundaries::new(&layer.outer_walls)),
        infill: settings
            .retraction
            .reduce_infill_retraction
            .then(|| Boundaries::new(&layer.infill_areas)),
        // Each line and travel is about one move a point, plus a few for
        // retracting and lifting.
        planner: Planner::new(
            [start.x.to_mm(), start.y.to_mm(), entry.z],
            points + 8 * layer.extrusions.len(),
            settings.motion.peak_share(settings.flavor),
        ),
    };
    let templates = &settings.templates;
    let [before, after] = [&templates.before_layer_change, &templates.layer_change]
        .map(|template| line_block(&head.fill(template, &[])));
    head.text.push_str(&before);
    // Writing to a `String` cannot fail, so its results are dropped.
    let _ = writeln!(
        head.text,
        ";LAYER_CHANGE\n;Z:{z:.3}\n;HEIGHT:{height:.3}",
        z = head.z,
        height = layer.height.to_mm(),
    );
    head.text.push_str(&after);
    if settings.flavor == Flavor::Klipper {
        let _ = writeln!(
            head.text,
            "SET_PRINT_STATS_INFO CURRENT_LAYER={}",
            number + 1
        );
    }
    if number == 1 {
        head.leave_first_layer_temperatures();
    }
    let layer_fan = head.cooling.fan;
    head.set_fan(layer_fan);
    if let Some(auxiliary) = settings.cooling.auxiliary_fan_speed {
        if number == settings.cooling.fan_off_layers {
            let _ = writeln!(
                head.text,
                "M106 P2 S{:.0} ; auxiliary fan",
                auxiliary.clamp(0.0, 100.0) * 2.55
            );
        }
    }
    let mut previous = entry.line;
    let mut label = None;
    for line in &layer.extrusions {
        // After loading another filament the nozzle travels from wherever
        // the change left it, and pushes the filament back.
        let mut pulled_back = false;
        if line.filament != head.filament {
            pulled_back = head.change_filament(previous, line);
            previous = None;
        }
        // The layer's first line moves the nozzle to the layer's height.
        head.travel(previous, line, label.is_none());
        if pulled_back {
            head.unretract();
        }
        let line_label = if line.overhang.is_some() {
            "Overhang wall"
        } else {
            line.feature.label()
        };
        if label != Some(line_label) {
            label = Some(line_label);
            let _ = writeln!(head.text, ";TYPE:{line_label}");
        }
        // Overhangs of one label may differ in fan; unchanged speeds are
        // not written again.
        head.set_fan(settings.cooling.feature_fan(line, layer_fan, number));
        head.extrude(line);
        previous = Some(line);
    }
    head.totals.time_s = head.planner.finish();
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
    /// The layer's number, from 0.
    number: usize,
    /// The filament loaded.
    filament: usize,
    /// How the layer is cooled.
    cooling: LayerCooling,
    /// The fan speed last set, in percent.
    fan: Option<f64>,
    /// The acceleration and jerk last set.
    commanded: Commanded,
    /// The acceleration and jerk the printer moves with.
    dynamics: Dynamics,
    /// The layer's moves, timed at the end.
    planner: Planner,
    /// The outer walls travel keeps from crossing, if it does.
    walls: Option<Boundaries>,
    /// The infill areas' outlines, if retraction inside them is left out.
    infill: Option<Boundaries>,
}

impl Head<'_> {
    /// Fill in a template's layer number and height, and the `extra`
    /// placeholders given by name.
    fn fill(&self, template: &str, extra: &[(&str, String)]) -> String {
        fill_template(template, |name, _| match name {
            "layer_num" => Some(self.number.to_string()),
            "layer_z" => Some(short_number(self.z)),
            _ => extra
                .iter()
                .find(|(known, _)| *known == name)
                .map(|(_, value)| value.clone()),
        })
    }

    /// Go from the first layer's temperatures to the ordinary ones, for
    /// the filament loaded.
    fn leave_first_layer_temperatures(&mut self) {
        let temperatures = self.settings.temperatures;
        let filament = self.settings.filament(self.filament);
        for (command, first, later) in [
            ("M104", filament.nozzle_first_layer, filament.nozzle),
            ("M140", temperatures.bed_first_layer, temperatures.bed),
        ] {
            if later > 0.0 && (later - first).abs() > f64::EPSILON {
                let _ = writeln!(self.text, "{command} S{later:.0}");
            }
        }
    }

    /// Load `next`'s filament: retract (wiping back along `previous`),
    /// write the change G-code, and heat the nozzle for the new filament
    /// if it wants another temperature.
    ///
    /// Returns whether the filament was pulled back, to be pushed in again
    /// once the nozzle reaches the next line.
    fn change_filament(&mut self, previous: Option<&Extrusion>, next: &Extrusion) -> bool {
        let settings = self.settings;
        let retraction = settings.retraction;
        let retracts = previous.is_some()
            && (retraction.length > 0.0 || retraction.method == RetractionMethod::Firmware);
        if retracts {
            self.set_motion(None);
            self.retract(previous);
        }
        let template = &settings.templates.change_filament;
        let change = if template.trim().is_empty() {
            format!("T{}", next.filament)
        } else {
            let z = short_number(self.z);
            self.fill(
                template,
                &[
                    ("previous_extruder", self.filament.to_string()),
                    ("next_extruder", next.filament.to_string()),
                    ("toolchange_z", z),
                ],
            )
        };
        let _ = writeln!(
            self.text,
            "; filament change {} to {}",
            self.filament, next.filament
        );
        self.text.push_str(&line_block(&change));
        let wanted = settings.filament(next.filament).nozzle_on(self.first_layer);
        let had = settings.filament(self.filament).nozzle_on(self.first_layer);
        if wanted > 0.0 && (wanted - had).abs() > f64::EPSILON {
            let _ = writeln!(self.text, "M109 S{wanted:.0} ; wait for nozzle temperature");
        }
        self.filament = next.filament;
        retracts
    }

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

    /// Write a move with `command` (`G0` or `G1`) to the given position
    /// (each axis left out stays) and extrusion at `speed`, and add it to
    /// the time estimate.
    fn emit(
        &mut self,
        command: &str,
        xy: Option<Point2>,
        z: Option<f64>,
        e: Option<f64>,
        speed: f64,
    ) {
        self.text.push_str(command);
        if let Some(xy) = xy {
            let _ = write!(self.text, " X{:.3} Y{:.3}", xy.x.to_mm(), xy.y.to_mm());
        }
        if let Some(z) = z {
            let _ = write!(self.text, " Z{z:.3}");
        }
        if let Some(e) = e {
            let _ = write!(self.text, " E{e:.5}");
        }
        self.end_move(speed);
        if xy.is_none() && z.is_none() {
            self.planner.extrude_only(e.unwrap_or_default(), speed);
        } else {
            self.track(xy, z, speed);
        }
    }

    /// Write an arc along `points` (the first being where the nozzle is)
    /// feeding `feed` mm of filament at `speed`, and add its chords to the
    /// time estimate.
    fn emit_arc(&mut self, points: &[Point2], arc: Arc, feed: f64, speed: f64) {
        let (Some(&from), Some(&to)) = (points.first(), points.last()) else {
            return;
        };
        let _ = write!(
            self.text,
            "{} X{:.3} Y{:.3} I{:.3} J{:.3} E{feed:.5}",
            if arc.clockwise { "G2" } else { "G3" },
            to.x.to_mm(),
            to.y.to_mm(),
            arc.centre[0] - from.x.to_mm(),
            arc.centre[1] - from.y.to_mm(),
        );
        self.end_move(speed);
        for &point in &points[1..] {
            self.track(Some(point), None, speed);
        }
    }

    /// Add a move to the given position (each axis left out stays) at
    /// `speed` to the time estimate.
    fn track(&mut self, xy: Option<Point2>, z: Option<f64>, speed: f64) {
        let [x, y, height] = self.planner.position();
        let to = [
            xy.map_or(x, |xy| xy.x.to_mm()),
            xy.map_or(y, |xy| xy.y.to_mm()),
            z.unwrap_or(height),
        ];
        let speed = speed.min(self.settings.motion.limits.speed);
        self.planner.move_to(to, speed, self.dynamics);
    }

    /// Set the acceleration and jerk for `feature` (`None` for travel),
    /// writing only those that change.
    fn set_motion(&mut self, feature: Option<Feature>) {
        let motion = &self.settings.motion;
        let wanted = motion.commanded(feature, self.first_layer);
        let changed = |new: Option<f64>, old: Option<f64>| new.filter(|_| new != old);
        let acceleration = changed(wanted.acceleration, self.commanded.acceleration);
        let jerk = changed(wanted.jerk, self.commanded.jerk).map(short_number);
        self.commanded = wanted;
        self.dynamics = motion.dynamics(wanted);
        if acceleration.is_none() && jerk.is_none() {
            return;
        }
        match self.settings.flavor {
            Flavor::Marlin => {
                if let Some(acceleration) = acceleration {
                    let _ = writeln!(self.text, "M204 S{acceleration:.0}");
                }
                if let Some(jerk) = jerk {
                    let _ = writeln!(self.text, "M205 X{jerk} Y{jerk}");
                }
            }
            Flavor::Klipper => {
                self.text.push_str("SET_VELOCITY_LIMIT");
                if let Some(acceleration) = acceleration {
                    let _ = write!(self.text, " ACCEL={acceleration:.0}");
                    if let Some(share) = motion.accel_to_decel {
                        let _ = write!(self.text, " ACCEL_TO_DECEL={:.0}", acceleration * share);
                    }
                }
                if let Some(jerk) = jerk {
                    let _ = write!(self.text, " SQUARE_CORNER_VELOCITY={jerk}");
                }
                self.text.push('\n');
            }
        }
    }

    /// Move from the end of the `previous` line, if any, to `to`. At a
    /// `layer_change` the nozzle also moves to the layer's height. Long
    /// travels, and layer changes if set, retract (wiping back along the
    /// previous line), lift, move, come down and push the filament back.
    /// Travel goes round the outer walls if set, and travel within the
    /// infill may skip retracting.
    fn travel(&mut self, previous: Option<&Extrusion>, next: &Extrusion, layer_change: bool) {
        let to = next.start();
        let retraction = self.settings.retraction;
        let from = previous.map(Extrusion::end);
        let waypoints = match (from, &self.walls, self.settings.avoid_crossing_walls) {
            (Some(from), Some(walls), Some(limit)) if !layer_change => walls.route(from, to, limit),
            _ => Vec::new(),
        };
        let distance = from.map_or(0.0, |from| {
            std::iter::once(from)
                .chain(waypoints.iter().copied())
                .chain(std::iter::once(to))
                .collect::<Vec<_>>()
                .windows(2)
                .map(|pair| length(pair[0], pair[1]))
                .sum()
        });
        let is_infill =
            |line: &Extrusion| matches!(line.feature, Feature::Sparse | Feature::InternalSolid);
        let within_infill = match (previous, from, &self.infill) {
            (Some(last), Some(from), Some(infill)) => {
                !layer_change && is_infill(last) && is_infill(next) && infill.holds(from, to)
            }
            _ => false,
        };
        let retract =
            previous.is_some() && !within_infill && retraction.retracts(distance, layer_change);
        if !(retract || layer_change || from != Some(to)) {
            return;
        }
        self.set_motion(None);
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
        let spiral = lift > 0.0 && retraction.lift_type == ZHop::Spiral && !layer_change;
        // The first point the travel heads for.
        let aim = waypoints.first().copied().unwrap_or(to);
        if let (true, Some(start)) = (sloped, at) {
            // Up a ramp at the start of the move; a move shorter than the
            // ramp rises only part of the way.
            let span = length(start, aim);
            let ramp = lift / retraction.lift_slope_deg.to_radians().tan().max(1e-6);
            let share = if span > 0.0 {
                (ramp / span).min(1.0)
            } else {
                1.0
            };
            let top = between(start, aim, share);
            let top_z = self.z + lift * (span / ramp).min(1.0);
            self.emit("G1", Some(top), Some(top_z), None, travel_speed);
            self.totals.travel_mm += length(start, top);
            at = Some(top);
        } else if let (true, Some(start)) = (spiral, at) {
            self.helix(start, aim, lift);
        } else if layer_change || lift > 0.0 {
            self.emit("G1", None, Some(self.z + lift), None, retraction.lift_speed);
        }
        for point in waypoints.into_iter().chain(std::iter::once(to)) {
            if at == Some(point) {
                continue;
            }
            if let Some(start) = at {
                self.totals.travel_mm += length(start, point);
            }
            self.emit("G0", Some(point), None, None, travel_speed);
            at = Some(point);
        }
        if lift > 0.0 {
            self.emit("G1", None, Some(self.z), None, retraction.lift_speed);
        }
        if retract {
            self.unretract();
        }
    }

    /// Push the filament back after a retraction, with the extra amount
    /// that makes up for ooze.
    fn unretract(&mut self) {
        let retraction = self.settings.retraction;
        if retraction.method == RetractionMethod::Firmware {
            self.text.push_str("G11 ; unretract\n");
            self.planner
                .extrude_only(retraction.length, retraction.deretraction_speed);
        } else {
            let feed = retraction.length + retraction.restart_extra;
            self.add_feed(retraction.restart_extra);
            self.emit("G1", None, None, Some(feed), retraction.deretraction_speed);
        }
    }

    /// Count `feed` mm of the loaded filament as used.
    fn add_feed(&mut self, feed: f64) {
        self.totals.filament_mm += feed;
        self.totals.filament_g += feed * self.settings.filament(self.filament).grams_per_mm();
    }

    /// Rise `lift` mm up a helix of two half turns from `start`, the first
    /// heading towards `aim`, as steep as the slope's ramp would be.
    fn helix(&mut self, start: Point2, aim: Point2, lift: f64) {
        let retraction = self.settings.retraction;
        let ramp = lift / retraction.lift_slope_deg.to_radians().tan().max(1e-6);
        let radius = (ramp / (2.0 * PI)).clamp(0.1, 2.0);
        let (x, y) = (start.x.to_mm(), start.y.to_mm());
        let (across, up) = (aim.x.to_mm() - x, aim.y.to_mm() - y);
        let span = across.hypot(up);
        let unit = if span > 0.0 {
            [across / span, up / span]
        } else {
            [1.0, 0.0]
        };
        let far = Point2::from_mm(x + 2.0 * radius * unit[0], y + 2.0 * radius * unit[1])
            .unwrap_or(start);
        let speed = self.settings.speeds.travel;
        // Out to the far side round the centre a radius ahead, then back.
        for (to, offset, z) in [
            (far, radius, self.z + lift / 2.0),
            (start, -radius, self.z + lift),
        ] {
            let _ = write!(
                self.text,
                "G2 X{:.3} Y{:.3} I{:.3} J{:.3} Z{z:.3}",
                to.x.to_mm(),
                to.y.to_mm(),
                // Adding 0.0 turns -0.0 into 0.0, which prints without a
                // sign.
                unit[0] * offset + 0.0,
                unit[1] * offset + 0.0,
            );
            self.end_move(speed);
            self.track(Some(to), Some(z), speed);
        }
        self.totals.travel_mm += 2.0 * PI * radius;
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
        if retraction.method == RetractionMethod::Firmware {
            // The firmware retracts by its own length and speed; the wipe
            // then moves without feeding.
            self.text.push_str("G10 ; retract\n");
            self.planner
                .extrude_only(retraction.length, retraction.speed);
            for pair in path.windows(2) {
                self.emit("G1", Some(pair[1]), None, None, retraction.wipe_speed);
            }
            return path.last().copied().unwrap_or(end);
        }
        let wiped: f64 = path.windows(2).map(|pair| length(pair[0], pair[1])).sum();
        let before = if wiped > 0.0 {
            retraction.length * retraction.retract_before_wipe.clamp(0.0, 1.0)
        } else {
            retraction.length
        };
        if before > 0.0 {
            self.emit("G1", None, None, Some(-before), retraction.speed);
        }
        let during = retraction.length - before;
        for pair in path.windows(2) {
            let feed = during * length(pair[0], pair[1]) / wiped;
            self.emit(
                "G1",
                Some(pair[1]),
                None,
                Some(-feed),
                retraction.wipe_speed,
            );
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
        self.set_motion(Some(line.feature));
        let filament = settings.filament(line.filament);
        let feed_per_volume = filament.extrusion_multiplier / filament.area();
        let cooling = settings.cooling;
        let full_speed = settings.line_speed(line, self.number);
        let speed_factor = self.cooling.speed_factor;
        let pace = |full: f64| {
            if cooling.keep_outer_wall_speed && line.feature == Feature::OuterWall {
                full
            } else {
                // Slowed down, but never below the slowest allowed, nor
                // above the line's own speed.
                (full * speed_factor).max(cooling.slow_down_min_speed.min(full))
            }
        };
        let speed = pace(full_speed);
        let scarf_speed = pace(settings.scarf_speed.of(full_speed));
        // A scarf's ramp and the pass over it are where the bead is
        // thinner or the nozzle lower than the rest of the loop.
        let scarfed = |index: usize| {
            line.height_at(index) != line.height || line.lowered_at(index) > Coord::default()
        };
        let points = &line.points;
        // Length and filament of the segment from point `index` to the
        // next.
        let segment = |index: usize| {
            let distance = length(points[index], points[index + 1]);
            let width = f64::midpoint(
                line.width_at(index).to_mm(),
                line.width_at(index + 1).to_mm(),
            );
            // A scarf's thinner bead lays its share of the full one, so the
            // ramp and the pass over it add up to one layer exactly.
            let full = line.height.to_mm();
            let share = if full > 0.0 {
                f64::midpoint(
                    line.height_at(index).to_mm(),
                    line.height_at(index + 1).to_mm(),
                ) / full
            } else {
                1.0
            };
            let feed =
                bead_area(width, full) * share * distance * line.flow_ratio * feed_per_volume;
            (distance, feed)
        };
        // A scarf's ramp moves the nozzle up and down as it goes, starting
        // below the layer's top.
        let sloped = !line.lowered.is_empty();
        // `move` copies the layer's height into the closure, so it does
        // not hold on to `self`, which the moves below change.
        let top = self.z;
        let nozzle_z = move |index: usize| top - line.lowered_at(index).to_mm();
        if sloped && line.lowered_at(0) > Coord::default() {
            self.emit("G1", None, Some(nozzle_z(0)), None, speed);
        }
        let last = points.len().saturating_sub(1);
        let mut start = 0;
        while start < last {
            let arc = settings
                .arc_tolerance
                .filter(|_| !sloped && line.heights.is_empty())
                .and_then(|tolerance| fit_arc(points, start, tolerance));
            let end = arc.map_or(start + 1, |arc| arc.end);
            let (distance, feed) = (start..end)
                .map(segment)
                .fold((0.0, 0.0), |(length, filament), (distance, feed)| {
                    (length + distance, filament + feed)
                });
            if distance > 0.0 {
                self.totals.extruded_mm += distance;
                self.add_feed(feed);
                if let Some(arc) = arc {
                    self.emit_arc(&points[start..=end], arc, feed, speed);
                } else {
                    // Z only where a scarf's ramp changes it.
                    let z = (line.lowered_at(start) != line.lowered_at(end)).then(|| nozzle_z(end));
                    let speed = if scarfed(start) || scarfed(end) {
                        scarf_speed
                    } else {
                        speed
                    };
                    self.emit("G1", Some(points[end]), z, Some(feed), speed);
                }
            }
            start = end;
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{DetourLimit, MachineLimits, ScarfSettings, ScarfSpeed};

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
            heights: Vec::new(),
            lowered: Vec::new(),
            feature,
            flow_ratio: 1.0,
            overhang: None,
            filament: 0,
            flushable: false,
        }
    }

    fn layer(z: f64, extrusions: Vec<Extrusion>) -> PlannedLayer {
        PlannedLayer {
            z: mm(z),
            height: mm(0.2),
            extrusions,
            ..PlannedLayer::default()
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
            filaments: vec![Filament {
                nozzle: 210.0,
                ..Filament::PLA
            }],
            templates: GcodeTemplates {
                start: "START_PRINT".to_owned(),
                end: "END_PRINT\n\n".to_owned(),
                before_layer_change: ";BEFORE [layer_num] [layer_z] [other]".to_owned(),
                ..GcodeTemplates::default()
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
    fn overhanging_walls_are_labelled_slowed_and_get_the_overhang_fan() {
        let wall = |overhang| Extrusion {
            overhang,
            ..line(vec![at(0.0, 0.0), at(10.0, 0.0)], Feature::OuterWall)
        };
        let layers = [
            layer(0.2, vec![wall(None)]),
            layer(
                0.4,
                vec![wall(None), wall(Some(0.1)), wall(Some(0.5)), wall(None)],
            ),
        ];
        let settings = GcodeSettings {
            cooling: CoolingSettings {
                fan_min_speed: 40.0,
                fan_max_speed: 40.0,
                overhang_fan_speed: Some(100.0),
                overhang_fan_threshold: 0.25,
                slow_down: false,
                ..CoolingSettings::default()
            },
            overhang_speeds: Some([0.0, 20.0, 15.0, 10.0]),
            ..GcodeSettings::default()
        };

        let (text, _) = with(&layers, &settings);

        let second = &text[text.rfind(";LAYER_CHANGE").expect("two layers")..];
        // A tenth hanging out: labelled, but under the fan's threshold and
        // in the first quarter, whose speed of zero keeps the wall's.
        // The fan stays as it was, so it is not set again.
        let slight = &second[second.find(";TYPE:Overhang wall").expect("labelled")..];
        assert!(slight.starts_with(";TYPE:Overhang wall\nG1 "), "{slight}");
        assert!(slight.contains(" F12000\n"), "{slight}");
        // Half hanging out: the overhang fan and the third quarter's speed.
        assert!(second.contains("M106 S255\n"), "{second}");
        let half = &second[second.find("M106 S255").expect("fan")..];
        assert!(half.contains(" F900\n"), "{half}");
        // Back to the layer's fan after it.
        let after = &half[half.find(";TYPE:Outer wall").expect("back")..];
        assert!(
            after.starts_with(";TYPE:Outer wall\nM106 S102\n"),
            "{after}"
        );
    }

    /// A skirt on the first layer and two outer walls on the second, with
    /// a travel between them.
    fn two_layers() -> [PlannedLayer; 2] {
        [
            layer(
                0.2,
                vec![line(vec![at(0.0, 0.0), at(10.0, 0.0)], Feature::Skirt)],
            ),
            layer(
                0.4,
                vec![
                    line(vec![at(0.0, 0.0), at(10.0, 0.0)], Feature::OuterWall),
                    line(vec![at(10.0, 1.0), at(0.0, 1.0)], Feature::OuterWall),
                ],
            ),
        ]
    }

    /// Settings without retraction or slowing down, with these motion
    /// settings for `flavor`.
    fn moving(flavor: Flavor, motion: &MotionSettings) -> GcodeSettings {
        GcodeSettings {
            flavor,
            motion: *motion,
            retraction: RetractionSettings {
                length: 0.0,
                ..RetractionSettings::default()
            },
            cooling: CoolingSettings {
                slow_down: false,
                ..CoolingSettings::default()
            },
            ..GcodeSettings::default()
        }
    }

    #[test]
    fn acceleration_and_jerk_follow_each_feature_and_travel() {
        let mut accelerations = PerFeature::uniform(5000.0);
        accelerations.first_layer = 500.0;
        accelerations.outer_wall = 2000.0;
        let motion = MotionSettings {
            accelerations: Some(accelerations),
            jerks: Some(PerFeature::uniform(9.0)),
            ..MotionSettings::default()
        };
        let commands = |flavor, prefixes: &[&str]| {
            let (text, _) = with(&two_layers(), &moving(flavor, &motion));
            text.lines()
                .filter(|line| prefixes.iter().any(|prefix| line.starts_with(prefix)))
                .map(str::to_owned)
                .collect::<Vec<_>>()
        };

        let klipper = commands(Flavor::Klipper, &["SET_VELOCITY_LIMIT"]);
        let marlin = commands(Flavor::Marlin, &["M204", "M205"]);

        // Travel, the first layer, then on the second travel, the wall,
        // travel and the wall again; the jerk never changes.
        let accel = |value| format!("SET_VELOCITY_LIMIT ACCEL={value}");
        assert_eq!(
            klipper,
            [
                "SET_VELOCITY_LIMIT ACCEL=5000 SQUARE_CORNER_VELOCITY=9".to_owned(),
                accel(500),
                accel(5000),
                accel(2000),
                accel(5000),
                accel(2000),
            ]
        );
        assert_eq!(marlin[..3], ["M204 S5000", "M205 X9 Y9", "M204 S500"]);
        assert_eq!(marlin.len(), 7);
    }

    #[test]
    fn pressure_advance_is_set_after_the_start() {
        let motion = MotionSettings {
            pressure_advance: Some(0.04),
            ..MotionSettings::default()
        };
        let layers = two_layers();

        let (marlin, _) = with(&layers, &moving(Flavor::Marlin, &motion));
        let (klipper, _) = with(&layers, &moving(Flavor::Klipper, &motion));

        assert!(marlin.contains("M900 K0.04 ; pressure advance\nG90"));
        assert!(klipper.contains("SET_PRESSURE_ADVANCE ADVANCE=0.04\nG90"));
    }

    #[test]
    fn the_print_is_timed_and_weighed() {
        let layers = [layer(
            0.2,
            vec![line(vec![at(0.0, 0.0), at(100.0, 0.0)], Feature::Skirt)],
        )];
        let motion = MotionSettings {
            limits: MachineLimits {
                acceleration: 1000.0,
                ..MachineLimits::default()
            },
            ..MotionSettings::default()
        };

        let (text, summary) = with(&layers, &moving(Flavor::Marlin, &motion));

        // 50 mm/s reached after 0.05 s and 1.25 mm, then 97.5 mm cruising
        // and 0.05 s slowing down.
        assert!((summary.time_s - 2.05).abs() < 1e-9, "{}", summary.time_s);
        assert!(text.ends_with("; estimated printing time = 2s\n"), "{text}");
        let grams = summary.filament_mm * PI * 1.75 * 1.75 / 4.0 * 1.24 / 1000.0;
        assert!((summary.filament_g - grams).abs() < 1e-12);
    }

    #[test]
    fn durations_read_as_hours_minutes_and_seconds() {
        let time = |time_s| {
            GcodeSummary {
                time_s,
                ..GcodeSummary::default()
            }
            .print_time()
        };

        assert_eq!(time(3723.4), "1h 2m 3s");
        assert_eq!(time(65.0), "1m 5s");
        assert_eq!(time(5.6), "6s");
    }

    #[test]
    fn curves_are_written_as_arcs_feeding_the_same_filament() {
        // A quarter circle of radius 10 round the origin, then straight on.
        let mut points: Vec<Point2> = (0..=20)
            .map(|step| {
                let angle = f64::from(step) * PI / 40.0;
                at(10.0 * angle.cos(), 10.0 * angle.sin())
            })
            .collect();
        points.push(at(-5.0, 10.0));
        let layers = [layer(0.2, vec![line(points, Feature::OuterWall)])];
        let arcs = GcodeSettings {
            arc_tolerance: Some(0.01),
            ..moving(Flavor::Marlin, &MotionSettings::default())
        };

        let (straight, straight_totals) = gcode(&layers);
        let (curved, curved_totals) = with(&layers, &arcs);

        // From (10, 0) round the centre 10 mm to its left.
        assert!(
            curved.contains("G3 X0.000 Y10.000 I-10.000 J0.000 E"),
            "{curved}"
        );
        assert!(curved.contains("G1 X-5.000 Y10.000 E"));
        assert!(!straight.contains("G3"));
        assert!((curved_totals.filament_mm - straight_totals.filament_mm).abs() < 1e-12);
        assert!((curved_totals.time_s - straight_totals.time_s).abs() < 1e-12);
    }

    /// A U shape, counter-clockwise: 30 wide, 20 tall, with a 10 wide
    /// notch from the top down to y = 5.
    fn u_shape() -> Polygon {
        Polygon::new(
            [
                (0.0, 0.0),
                (30.0, 0.0),
                (30.0, 20.0),
                (20.0, 20.0),
                (20.0, 5.0),
                (10.0, 5.0),
                (10.0, 20.0),
                (0.0, 20.0),
            ]
            .iter()
            .map(|&(x, y)| at(x, y))
            .collect(),
        )
    }

    #[test]
    fn travel_goes_round_walls_it_would_cross() {
        let lines = vec![
            line(vec![at(2.0, 15.0), at(5.0, 15.0)], Feature::Sparse),
            line(vec![at(25.0, 15.0), at(28.0, 15.0)], Feature::Sparse),
        ];
        let layers = [PlannedLayer {
            outer_walls: vec![u_shape()],
            ..layer(0.2, lines)
        }];
        let settings = GcodeSettings {
            avoid_crossing_walls: Some(DetourLimit::Unlimited),
            ..moving(Flavor::Marlin, &MotionSettings::default())
        };

        let (straight, _) = gcode(&layers);
        let (routed, totals) = with(&layers, &settings);

        assert!(straight.contains("E0.08907 F3000\nG0 X25.000 Y15.000"));
        assert!(
            routed.contains(
                "G0 X10.000 Y15.000 F30000\nG0 X10.000 Y5.000\nG0 X20.000 Y5.000\n\
                 G0 X20.000 Y15.000\nG0 X25.000 Y15.000\n"
            ),
            "{routed}"
        );
        // 5 along the arm, 10 down, 10 across, 10 up and 5 on.
        assert!((totals.travel_mm - 40.0).abs() < 1e-9);
    }

    #[test]
    fn travel_inside_the_infill_need_not_retract() {
        let lines = vec![
            line(vec![at(2.0, 2.0), at(8.0, 2.0)], Feature::Sparse),
            line(vec![at(18.0, 2.0), at(24.0, 2.0)], Feature::Sparse),
            line(vec![at(25.0, 15.0), at(28.0, 15.0)], Feature::Sparse),
            line(vec![at(5.0, 15.0), at(2.0, 15.0)], Feature::Sparse),
        ];
        let layers = [PlannedLayer {
            infill_areas: vec![u_shape()],
            ..layer(0.2, lines)
        }];
        let reduced = |reduce_infill_retraction| GcodeSettings {
            retraction: RetractionSettings {
                reduce_infill_retraction,
                lift: 0.0,
                wipe: false,
                ..RetractionSettings::default()
            },
            ..GcodeSettings::default()
        };

        let (always, _) = with(&layers, &reduced(false));
        let (reduced, _) = with(&layers, &reduced(true));

        // Three long travels: along the bottom, up the right arm, and back
        // across the notch, which alone leaves the infill.
        assert_eq!(always.matches("G1 E-0.80000").count(), 3);
        assert_eq!(reduced.matches("G1 E-0.80000").count(), 1);
        assert!(reduced.contains("G1 E-0.80000 F1800\nG0 X5.000 Y15.000"));
    }

    #[test]
    fn scarfed_loops_slope_in_and_feed_one_layer() {
        let square = line(
            vec![
                at(0.0, 0.0),
                at(10.0, 0.0),
                at(10.0, 10.0),
                at(0.0, 10.0),
                at(0.0, 0.0),
            ],
            Feature::OuterWall,
        );
        let settings = ScarfSettings {
            length: Some(15.0),
            steps: 3,
            ..ScarfSettings::default()
        };
        let sloped = crate::scarf::scarf(&square, &settings).expect("scarfed");
        let plain = [layer(0.2, Vec::new()), layer(0.4, vec![square])];
        let scarfed = [layer(0.2, Vec::new()), layer(0.4, vec![sloped])];

        let (_, plain_totals) = gcode(&plain);
        let (text, totals) = gcode(&scarfed);

        // Down to the layer below, then up the ramp a third of the layer
        // at a time.
        assert!(
            text.contains("G1 Z0.200 F12000\nG1 X5.000 Y0.000 Z0.267 E"),
            "{text}"
        );
        assert!(text.contains("G1 X10.000 Y5.000 Z0.400 E"));
        assert_eq!(text.matches("Z0.400 E").count(), 1);
        assert!((totals.filament_mm - plain_totals.filament_mm).abs() < 1e-9);
    }

    #[test]
    fn scarf_slopes_print_at_the_scarf_speed() {
        let square = line(
            vec![
                at(0.0, 0.0),
                at(10.0, 0.0),
                at(10.0, 10.0),
                at(0.0, 10.0),
                at(0.0, 0.0),
            ],
            Feature::OuterWall,
        );
        let scarf = ScarfSettings {
            length: Some(15.0),
            steps: 3,
            ..ScarfSettings::default()
        };
        let sloped = crate::scarf::scarf(&square, &scarf).expect("scarfed");
        let layers = [layer(0.2, Vec::new()), layer(0.4, vec![sloped])];
        let settings = GcodeSettings {
            scarf_speed: ScarfSpeed::Fixed(50.0),
            cooling: CoolingSettings {
                slow_down: false,
                ..CoolingSettings::default()
            },
            ..GcodeSettings::default()
        };

        let (text, _) = with(&layers, &settings);

        // Up the ramp at 50 mm/s, then round the loop at the wall's 200.
        let ramp = &text[text.find("G1 X5.000 Y0.000 Z0.267").expect("ramp")..];
        assert!(
            ramp.lines()
                .next()
                .is_some_and(|line| line.ends_with(" F3000")),
            "{ramp}"
        );
        let body = &text[text.find("G1 X10.000 Y10.000").expect("loop")..];
        assert!(
            body.lines()
                .next()
                .is_some_and(|line| line.ends_with(" F12000")),
            "{body}"
        );
        // And back to 50 mm/s for the pass over the ramp.
        assert!(text.matches(" F3000\n").count() >= 2, "{text}");
        assert!((ScarfSpeed::Share(0.5).of(200.0) - 100.0).abs() < 1e-9);
        assert!((ScarfSpeed::Fixed(0.0).of(200.0) - 200.0).abs() < 1e-9);
    }

    #[test]
    fn speeds_rise_over_the_slow_down_layers() {
        let settings = GcodeSettings {
            slow_down_layers: 4,
            ..GcodeSettings::default()
        };

        let speeds: Vec<f64> = (0..6)
            .map(|number| settings.print_speed(Feature::OuterWall, number))
            .collect();

        // From the first layer's 50 mm/s to the outer wall's 200.
        assert_eq!(speeds, [50.0, 87.5, 125.0, 162.5, 200.0, 200.0]);
        assert!((GcodeSettings::default().print_speed(Feature::OuterWall, 1) - 200.0).abs() < 1e-9);
    }

    #[test]
    fn firmware_retraction_and_spiral_lifts() {
        let lines = vec![
            line(vec![at(0.0, 0.0), at(10.0, 0.0)], Feature::OuterWall),
            line(vec![at(10.0, 20.0), at(0.0, 20.0)], Feature::OuterWall),
        ];
        let layers = [layer(0.2, Vec::new()), layer(0.4, lines)];
        let settings = GcodeSettings {
            retraction: RetractionSettings {
                method: RetractionMethod::Firmware,
                lift_type: ZHop::Spiral,
                wipe: false,
                ..RetractionSettings::default()
            },
            ..GcodeSettings::default()
        };

        let (text, _) = with(&layers, &settings);

        assert!(!text.contains("G1 E-"));
        assert!(
            text.contains("G10 ; retract\nG2 X10.000 Y1.215 I0.000 J0.607 Z0.500"),
            "{text}"
        );
        assert!(text.contains("G2 X10.000 Y0.000 I0.000 J-0.607 Z0.600"));
        assert!(text.contains("G1 Z0.400 F600\nG11 ; unretract\n"));
    }

    #[test]
    fn klipper_gets_accel_to_decel_and_the_auxiliary_fan() {
        let motion = MotionSettings {
            accelerations: Some(PerFeature::uniform(4000.0)),
            accel_to_decel: Some(0.25),
            ..MotionSettings::default()
        };
        let mut settings = moving(Flavor::Klipper, &motion);
        settings.cooling.auxiliary_fan_speed = Some(40.0);

        let (text, _) = with(&two_layers(), &settings);

        assert!(text.contains("SET_VELOCITY_LIMIT ACCEL=4000 ACCEL_TO_DECEL=1000\n"));
        // The fan is off for the first layer, so the auxiliary fan starts
        // on the second.
        let second = &text[text.rfind(";LAYER_CHANGE").expect("two layers")..];
        assert_eq!(text.matches("M106 P2").count(), 1);
        assert!(second.contains("M106 P2 S102 ; auxiliary fan"));
    }

    #[test]
    fn thin_beads_are_elliptical() {
        assert!((bead_area(0.1, 0.2) - PI * 0.02 / 4.0).abs() < 1e-12);
        assert!((bead_area(0.2, 0.2) - PI * 0.04 / 4.0).abs() < 1e-12);
    }

    #[test]
    fn another_filament_is_loaded_with_the_change_gcode_and_its_temperature() {
        let second = Extrusion {
            filament: 1,
            ..line(vec![at(20.0, 0.0), at(30.0, 0.0)], Feature::Sparse)
        };
        let layers = [
            layer(
                0.2,
                vec![
                    line(vec![at(0.0, 0.0), at(10.0, 0.0)], Feature::Sparse),
                    second.clone(),
                ],
            ),
            layer(0.4, vec![second]),
        ];
        let settings = GcodeSettings {
            filaments: vec![
                Filament::PLA,
                Filament {
                    density: 2.48,
                    nozzle_first_layer: 240.0,
                    ..Filament::PLA
                },
            ],
            templates: GcodeTemplates {
                change_filament: "CHANGE [previous_extruder] [next_extruder] [toolchange_z]"
                    .to_owned(),
                ..GcodeTemplates::default()
            },
            ..GcodeSettings::default()
        };

        let (text, summary) = with(&layers, &settings);
        let (plain_text, plain) = with(&layers, &GcodeSettings::default());

        // Pulled back (wiping), changed, heated, then pushed back in at
        // the next line's start.
        let change = text.find("CHANGE 0 1 0.2\n").expect("changes once");
        let before = &text[..change];
        let after = &text[change..];
        assert!(before.ends_with("; filament change 0 to 1\n"));
        assert!(before.contains("G1 E-0.56"));
        assert!(after.starts_with("CHANGE 0 1 0.2\nM109 S240"));
        let unretract = after.find("G1 E0.8").expect("pushes back");
        assert!(after[..unretract].contains("G0 X20.000 Y0.000"));
        assert_eq!(text.matches("CHANGE 0").count(), 1);
        // The default writes `T` and changes nothing else.
        assert!(plain_text.contains("; filament change 0 to 1\nT1\nG0"));
        // Two of the three lines are in a filament twice as dense.
        assert!((summary.filament_g / plain.filament_g - 5.0 / 3.0).abs() < 1e-9);
        assert!((summary.filament_mm - plain.filament_mm).abs() < 1e-9);
    }
}
