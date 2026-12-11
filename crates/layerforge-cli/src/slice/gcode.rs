//! G-code for a sliced plate: every object's layers, the raft, brims and
//! skirt merged by height, planned layer by layer and written in one
//! stream.

use std::collections::BTreeMap;
use std::io::Write;

use super::{SlicedPlate, number};
use anyhow::Result;
use layerforge_core::{Coord, Layer, Point2, Settings};
use layerforge_gcode::{
    Extrusion, FeatureSpeeds, GcodeSettings, GcodeSummary, LayerContent, ObjectLayer, PlannedLayer,
    WallOrder, plan_layer, write_gcode,
};

/// Everything printed at one height, and how thick that layer is.
struct Level<'a> {
    height: Coord,
    content: LayerContent<'a>,
}

/// Write a sliced plate as G-code.
///
/// Layers of every object, raft and skirt with the same top height print
/// together, lowest first: the skirt, then brims and raft, then each
/// object's support and islands. Speeds, filament diameter and flow come
/// from the project's settings.
///
/// # Arguments
///
/// * `plate` - The sliced plate.
/// * `settings` - The project's settings.
/// * `out` - Where the G-code goes.
///
/// # Returns
///
/// The totals over the file.
///
/// # Errors
///
/// Returns an error if writing fails.
pub fn write_plate_gcode(
    plate: &SlicedPlate,
    settings: &Settings,
    out: impl Write,
) -> Result<GcodeSummary> {
    let mut levels: BTreeMap<i64, Level> = BTreeMap::new();
    for (layer, loops) in &plate.skirt {
        level(&mut levels, layer).adhesion.push(loops);
    }
    for object in &plate.objects {
        for (layer, raft) in &object.raft {
            level(&mut levels, layer).adhesion.push(&raft.paths);
        }
        if let Some(first) = object.layers.first() {
            level(&mut levels, first).adhesion.push(&object.brim.loops);
        }
        let wall_order = wall_order(&object.settings);
        for (index, ((layer, walls), infill)) in object
            .layers
            .iter()
            .zip(&object.walls)
            .zip(&object.infill)
            .enumerate()
        {
            level(&mut levels, layer).objects.push(ObjectLayer {
                walls,
                infill,
                support: object
                    .supports
                    .get(index)
                    .map_or(&[], |support| support.paths.as_slice()),
                height: layer.height(),
                wall_order,
            });
        }
    }
    // Each layer starts where the one below ended, so they are planned in
    // turn; the writing below runs in parallel.
    let mut at = Point2::default();
    let layers: Vec<PlannedLayer> = levels
        .into_iter()
        .map(|(top, level)| {
            let extrusions = plan_layer(&level.content, at);
            at = extrusions.last().map_or(at, Extrusion::end);
            PlannedLayer {
                z: Coord::from_units(top),
                height: level.height,
                extrusions,
            }
        })
        .collect();
    Ok(write_gcode(out, &layers, &gcode_settings(settings))?)
}

/// What prints at `layer`'s top height, made empty the first time.
fn level<'a, 'b>(
    levels: &'b mut BTreeMap<i64, Level<'a>>,
    layer: &Layer,
) -> &'b mut LayerContent<'a> {
    &mut levels
        .entry(layer.top.units())
        .or_insert_with(|| Level {
            height: layer.height(),
            content: LayerContent::default(),
        })
        .content
}

/// Which walls print first, from `wall_sequence`. Creality's
/// `inner-outer-inner wall` prints inner walls first here.
fn wall_order(settings: &Settings) -> WallOrder {
    match settings.first("wall_sequence").map(str::trim) {
        Some("outer wall/inner wall") => WallOrder::OuterFirst,
        _ => WallOrder::InnerFirst,
    }
}

/// A note for each G-code setting not followed exactly.
///
/// # Arguments
///
/// * `settings` - The project's settings.
///
/// # Returns
///
/// One line per setting, and one for what is not written yet.
pub fn gcode_notes(settings: &Settings) -> Vec<String> {
    let mut notes = vec![
        "start and end G-code, retraction, cooling and temperatures are not written yet".to_owned(),
    ];
    if settings
        .first("wall_sequence")
        .is_some_and(|order| order.trim() == "inner-outer-inner wall")
    {
        notes.push(
            "wall_sequence \"inner-outer-inner wall\" is not supported yet; printing inner walls first"
                .to_owned(),
        );
    }
    notes
}

/// Filament and speeds from `filament_diameter`, `filament_flow_ratio` and
/// the `*_speed` settings, each defaulting to Creality's.
fn gcode_settings(settings: &Settings) -> GcodeSettings {
    let defaults = GcodeSettings::default();
    let speed = defaults.speeds;
    let read = |key, default| number(settings, key).unwrap_or(default);
    GcodeSettings {
        filament_diameter: read("filament_diameter", defaults.filament_diameter),
        extrusion_multiplier: read("filament_flow_ratio", defaults.extrusion_multiplier),
        speeds: FeatureSpeeds {
            outer_wall: read("outer_wall_speed", speed.outer_wall),
            inner_wall: read("inner_wall_speed", speed.inner_wall),
            gap_fill: read("gap_infill_speed", speed.gap_fill),
            sparse: read("sparse_infill_speed", speed.sparse),
            internal_solid: read("internal_solid_infill_speed", speed.internal_solid),
            top: read("top_surface_speed", speed.top),
            bridge: read("bridge_speed", speed.bridge),
            ironing: read("ironing_speed", speed.ironing),
            support: read("support_speed", speed.support),
            support_interface: read("support_interface_speed", speed.support_interface),
            first_layer: read("initial_layer_speed", speed.first_layer),
            travel: read("travel_speed", speed.travel),
        },
    }
}

#[cfg(test)]
mod tests {
    use layerforge_core::SettingValue;

    use super::*;

    #[test]
    fn gcode_settings_come_from_the_project() {
        let mut settings = Settings::default();
        for (key, value) in [
            ("filament_diameter", "2.85"),
            ("outer_wall_speed", "120"),
            ("wall_sequence", "outer wall/inner wall"),
        ] {
            settings.insert(key, SettingValue::Single(value.into()));
        }

        let gcode = gcode_settings(&settings);

        assert!((gcode.filament_diameter - 2.85).abs() < 1e-12);
        assert!((gcode.speeds.outer_wall - 120.0).abs() < 1e-12);
        assert!((gcode.speeds.travel - 500.0).abs() < 1e-12);
        assert_eq!(wall_order(&settings), WallOrder::OuterFirst);
        assert_eq!(gcode_notes(&settings).len(), 1);
    }
}
