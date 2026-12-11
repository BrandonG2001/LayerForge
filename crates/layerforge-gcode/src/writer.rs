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

/// How plastic is fed and how fast the nozzle moves.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct GcodeSettings {
    /// Filament diameter in mm.
    pub filament_diameter: f64,
    /// Scales every extrusion, to calibrate a filament's flow.
    pub extrusion_multiplier: f64,
    /// Print and travel speeds.
    pub speeds: FeatureSpeeds,
}

impl Default for GcodeSettings {
    /// 1.75 mm filament fed as calculated, at the default speeds.
    fn default() -> Self {
        Self {
            filament_diameter: 1.75,
            extrusion_multiplier: 1.0,
            speeds: FeatureSpeeds::default(),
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
    writeln!(
        out,
        "; generated by LayerForge {}\nG90 ; absolute positions\nM83 ; relative extrusion",
        env!("CARGO_PKG_VERSION")
    )?;
    // Where the nozzle is when each layer starts: where the last layer
    // with anything on it ended.
    let mut last = None;
    let entries: Vec<Option<Point2>> = layers
        .iter()
        .map(|layer| {
            let entry = last;
            if let Some(line) = layer.extrusions.last() {
                last = Some(line.end());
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
            .map(|(offset, (layer, &entry))| format_layer(layer, first + offset, entry, settings))
            .collect();
        for (text, totals) in texts {
            out.write_all(text.as_bytes())?;
            summary.add(totals);
        }
    }
    writeln!(
        out,
        "; filament used [mm] = {:.2}\n; extruded [mm] = {:.2}\n; travel [mm] = {:.2}",
        summary.filament_mm, summary.extruded_mm, summary.travel_mm
    )?;
    out.flush()?;
    Ok(summary)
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

/// The text of one layer and its totals. `number` counts layers from 0;
/// `entry` is where the nozzle is when it starts, if anywhere yet.
fn format_layer(
    layer: &PlannedLayer,
    number: usize,
    entry: Option<Point2>,
    settings: &GcodeSettings,
) -> (String, GcodeSummary) {
    let first_layer = number == 0;
    let filament_area = PI * settings.filament_diameter * settings.filament_diameter / 4.0;
    let feed_per_volume = settings.extrusion_multiplier / filament_area;
    let travel_feed = settings.speeds.travel * 60.0;
    let points: usize = layer.extrusions.iter().map(|line| line.points.len()).sum();
    // About 30 bytes a move.
    let mut text = String::with_capacity(100 + 30 * points);
    let mut totals = GcodeSummary {
        layers: 1,
        ..GcodeSummary::default()
    };
    // Writing to a `String` cannot fail, so its results are dropped.
    let _ = writeln!(
        text,
        ";LAYER_CHANGE\n;Z:{z:.3}\n;HEIGHT:{height:.3}\nG1 Z{z:.3} F{travel_feed:.0}",
        z = layer.z.to_mm(),
        height = layer.height.to_mm(),
    );
    let mut at = entry;
    let mut feature = None;
    let mut feedrate = None;
    for line in &layer.extrusions {
        let start = line.start();
        if at != Some(start) {
            if let Some(from) = at {
                totals.travel_mm += length(from, start);
            }
            let _ = write!(text, "G0 X{:.3} Y{:.3}", start.x.to_mm(), start.y.to_mm());
            write_feedrate(&mut text, &mut feedrate, travel_feed);
            text.push('\n');
        }
        if feature != Some(line.feature) {
            feature = Some(line.feature);
            let _ = writeln!(text, ";TYPE:{}", line.feature.label());
        }
        let print_feed = settings.speeds.of(line.feature, first_layer) * 60.0;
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
            totals.extruded_mm += distance;
            totals.filament_mm += feed;
            let _ = write!(
                text,
                "G1 X{:.3} Y{:.3} E{feed:.5}",
                pair[1].x.to_mm(),
                pair[1].y.to_mm()
            );
            write_feedrate(&mut text, &mut feedrate, print_feed);
            text.push('\n');
        }
        at = Some(line.end());
    }
    (text, totals)
}

/// Add an `F` word to the move being written when the feedrate changes.
fn write_feedrate(text: &mut String, current: &mut Option<f64>, feedrate: f64) {
    if *current != Some(feedrate) {
        *current = Some(feedrate);
        let _ = write!(text, " F{feedrate:.0}");
    }
}

/// Distance between two points in mm.
fn length(from: Point2, to: Point2) -> f64 {
    (to.x.to_mm() - from.x.to_mm()).hypot(to.y.to_mm() - from.y.to_mm())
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

    fn gcode(layers: &[PlannedLayer]) -> (String, GcodeSummary) {
        let mut out = Vec::new();
        let summary = write_gcode(&mut out, layers, &GcodeSettings::default()).expect("writes");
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
        assert!(text.contains(";LAYER_CHANGE\n;Z:0.200\n;HEIGHT:0.200\nG1 Z0.200"));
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

    #[test]
    fn thin_beads_are_elliptical() {
        assert!((bead_area(0.1, 0.2) - PI * 0.02 / 4.0).abs() < 1e-12);
        assert!((bead_area(0.2, 0.2) - PI * 0.04 / 4.0).abs() < 1e-12);
    }
}
