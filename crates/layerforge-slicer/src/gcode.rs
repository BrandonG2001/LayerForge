//! G-code for a sliced plate: every object's layers, the raft, brims and
//! skirt merged by height, planned layer by layer and written in one
//! stream.

use std::collections::{BTreeMap, BTreeSet};
use std::io::Write;

use layerforge_core::{
    Coord, Layer, Model, PartKind, Point2, SettingValue, Settings, TriangleMesh, unsupported_areas,
};
use layerforge_gcode::{
    CoolingSettings, DetourLimit, Extrusion, Filament, Flavor, FlushInto, GcodeSettings,
    GcodeSummary, GcodeTemplates, LayerContent, MachineLimits, MotionSettings, ObjectLayer,
    OverhangBand, PerFeature, PlannedLayer, RetractionMethod, RetractionSettings, ScarfSettings,
    ScarfSpeed, Temperatures, Thumbnail, ThumbnailFormat, WallOrder, ZHop, fill_template,
    placeholders, plan_layer, render_thumbnail, write_gcode,
};

use crate::error::Result;
use crate::tower::add_prime_tower;
use crate::{
    DEFAULT_RESOLUTION, ObjectSlices, SLICING_SHARE, SliceMonitor, SlicedPlate, Stage, line_width,
    number,
};

/// The share of a whole slice's progress that planning the layers' moves
/// takes (measured with [`SLICING_SHARE`]); writing them out takes what
/// is left.
const PLANNING_SHARE: f32 = 0.28;

/// Share of an outer wall's width, in percent, that may hang past the
/// layer below before the overhang fan comes on, when the project does
/// not say.
const DEFAULT_OVERHANG_FAN_THRESHOLD: f64 = 25.0;
/// Least share of an outer wall's width that counts as hanging out: less
/// is the noise of slicing and of walls a little narrower than set.
const MIN_OVERHANG_SHARE: f64 = 0.1;
/// Settings with one entry per filament.
const FILAMENT_KEYS: [&str; 6] = [
    "filament_colour",
    "filament_diameter",
    "filament_flow_ratio",
    "filament_density",
    "nozzle_temperature",
    "nozzle_temperature_initial_layer",
];

/// Everything printed at one height, and how thick that layer is.
struct Level<'a> {
    height: Coord,
    content: LayerContent<'a>,
}

/// Write a sliced plate as G-code.
///
/// Layers of every object, raft and skirt with the same top height print
/// together, lowest first: the skirt, then brims and raft, then each
/// object's support and islands, filament by filament (see
/// [`plan_layer`]). The first filament loaded is the lowest the first
/// layer's objects use. Speeds, filament, cooling, motion and
/// custom G-code come from the project's settings, and the thumbnails it
/// asks for are drawn from the model's printed parts.
///
/// # Arguments
///
/// * `plate` - The sliced plate.
/// * `model` - The model sliced, with the project's settings.
/// * `out` - Where the G-code goes.
///
/// # Returns
///
/// The totals over the file.
///
/// # Errors
///
/// Returns an error if drawing a thumbnail or writing fails, or a line
/// width is out of range, and [`crate::SliceError::Cancelled`] once the
/// monitor is cancelled.
pub fn write_plate_gcode(
    plate: &SlicedPlate,
    model: &Model,
    out: impl Write,
    monitor: &SliceMonitor,
) -> Result<GcodeSummary> {
    monitor.reach(Stage::Gcode, SLICING_SHARE)?;
    let settings = &model.settings;
    let mut levels: BTreeMap<i64, Level> = BTreeMap::new();
    for (layer, loops) in &plate.skirt {
        level(&mut levels, layer).adhesion.push(loops);
    }
    let overhangs = plate
        .objects
        .iter()
        .map(overhang_bands)
        .collect::<Result<Vec<_>>>()?;
    for (object_index, object) in plate.objects.iter().enumerate() {
        for (layer, raft) in &object.raft {
            level(&mut levels, layer).adhesion.push(&raft.paths);
        }
        if let Some(first) = object.layers.first() {
            level(&mut levels, first).adhesion.push(&object.brim.loops);
        }
        let wall_order = wall_order(&object.settings);
        let scarf = scarf_settings(&object.settings);
        let flush_into = FlushInto {
            infill: flag(&object.settings, "flush_into_infill"),
            objects: flag(&object.settings, "flush_into_objects"),
            support: flag(&object.settings, "flush_into_support"),
        };
        let overhangs = &overhangs[object_index];
        for (index, layer) in object.layers.iter().enumerate() {
            let support = object
                .supports
                .get(index)
                .map_or(&[][..], |support| support.paths.as_slice());
            for (number, piece) in object.pieces.iter().enumerate() {
                let (Some(walls), Some(infill)) = (piece.walls.get(index), piece.infill.get(index))
                else {
                    continue;
                };
                level(&mut levels, layer).objects.push(ObjectLayer {
                    walls,
                    infill,
                    // The support goes with one piece, to print once.
                    support: if number == 0 { support } else { &[] },
                    height: layer.height(),
                    wall_order,
                    scarf,
                    overhangs: overhangs.get(index).map_or(&[], Vec::as_slice),
                    filament: piece.filament,
                    flush_into,
                });
            }
        }
    }
    let mut layers = plan_levels(levels, settings, monitor)?;
    add_prime_tower(settings, plate, &mut layers)?;
    let initial_filament = layers
        .iter()
        .find_map(|layer| layer.extrusions.first())
        .map_or(0, |line| line.filament);
    let mut gcode = gcode_settings(settings, layers.len(), initial_filament);
    gcode.thumbnails = thumbnails(model)?;
    monitor.reach(Stage::Gcode, SLICING_SHARE + PLANNING_SHARE)?;
    let summary = write_gcode(out, &layers, &gcode)?;
    monitor.reach(Stage::Gcode, 1.0)?;
    Ok(summary)
}

/// Put each layer's moves in printing order, every layer starting where
/// the one below ended, reporting progress as it goes.
fn plan_levels(
    levels: BTreeMap<i64, Level>,
    settings: &Settings,
    monitor: &SliceMonitor,
) -> Result<Vec<PlannedLayer>> {
    // Boundaries are only gathered for the features that use them.
    let avoid_crossing = avoid_crossing_walls(settings).is_some();
    let reduce_infill = flag(settings, "reduce_infill_retraction");
    // Each layer starts where the one below ended, so they are planned in
    // turn; writing them out afterwards runs in parallel.
    let mut at = Point2::default();
    let mut filament = levels
        .values()
        .next()
        .and_then(|level| {
            level
                .content
                .objects
                .iter()
                .map(|object| object.filament)
                .min()
        })
        .unwrap_or(0);
    // Precision is no concern for a progress fraction.
    #[allow(clippy::cast_precision_loss)]
    let level_count = levels.len().max(1) as f32;
    levels
        .into_iter()
        .enumerate()
        .map(|(index, (top, level))| {
            #[allow(clippy::cast_precision_loss)]
            let planned = index as f32 / level_count;
            monitor.reach(Stage::Gcode, SLICING_SHARE + PLANNING_SHARE * planned)?;
            let extrusions = plan_layer(&level.content, at, filament);
            at = extrusions.last().map_or(at, Extrusion::end);
            filament = extrusions.last().map_or(filament, |line| line.filament);
            Ok(PlannedLayer {
                z: Coord::from_units(top),
                height: level.height,
                extrusions,
                outer_walls: if avoid_crossing {
                    level.content.outer_walls()
                } else {
                    Vec::new()
                },
                infill_areas: if reduce_infill {
                    level.content.infill_areas()
                } else {
                    Vec::new()
                },
            })
        })
        .collect()
}

/// Scarf seams from `seam_slope_type` (`external` for loops round the
/// part, `all` for holes too), `seam_slope_min_length` or
/// `seam_slope_entire_loop`, `seam_slope_steps`, `seam_slope_start_height`
/// (in mm, or percent of `layer_height`), `seam_slope_inner_walls`, and
/// with `seam_slope_conditional` on, `scarf_angle_threshold`,
/// `scarf_joint_flow_ratio`, and `scarf_overhang_threshold` (in percent).
fn scarf_settings(settings: &Settings) -> Option<ScarfSettings> {
    let holes = match settings.first("seam_slope_type").map(str::trim) {
        Some("external") => false,
        Some("all") => true,
        _ => return None,
    };
    let defaults = ScarfSettings::default();
    let layer_height = number(settings, "layer_height").unwrap_or(0.2_f64);
    let start_height = settings
        .first("seam_slope_start_height")
        .map(str::trim)
        .and_then(|value| {
            percent(value)
                .map(|share| share / 100.0)
                .or_else(|| value.parse::<f64>().ok().map(|mm| mm / layer_height))
        })
        .unwrap_or(defaults.start_height);
    Some(ScarfSettings {
        length: if flag(settings, "seam_slope_entire_loop") {
            None
        } else {
            Some(number(settings, "seam_slope_min_length").unwrap_or(20.0))
        },
        steps: number(settings, "seam_slope_steps").unwrap_or(defaults.steps),
        start_height,
        holes,
        inner_walls: flag(settings, "seam_slope_inner_walls"),
        min_corner_deg: flag(settings, "seam_slope_conditional")
            .then(|| number(settings, "scarf_angle_threshold").unwrap_or(155.0)),
        flow_ratio: number(settings, "scarf_joint_flow_ratio").unwrap_or(defaults.flow_ratio),
        max_overhang: settings
            .first("scarf_overhang_threshold")
            .and_then(percent)
            .map(|share| share / 100.0),
    })
}

/// The share of a wall's width that must hang out for the overhang fan:
/// `overhang_fan_threshold` in percent, [`DEFAULT_OVERHANG_FAN_THRESHOLD`]
/// when not set.
fn overhang_fan_threshold(settings: &Settings) -> f64 {
    settings
        .first("overhang_fan_threshold")
        .and_then(percent)
        .unwrap_or(DEFAULT_OVERHANG_FAN_THRESHOLD)
        / 100.0
}

/// With `enable_overhang_speed` on, the speeds of walls hanging out by up
/// to a quarter, a half, three quarters and all of their width, from
/// `overhang_1_4_speed` to `overhang_4_4_speed`; zero keeps the wall's.
fn overhang_speeds(settings: &Settings) -> Option<[f64; 4]> {
    flag(settings, "enable_overhang_speed").then(|| {
        ["1_4", "2_4", "3_4", "4_4"]
            .map(|quarter| number(settings, &format!("overhang_{quarter}_speed")).unwrap_or(0.0))
    })
}

/// Where the walls of each layer of `object` hang out past the layer
/// below, by how much: a band at the overhang fan's threshold when
/// `enable_overhang_bridge_fan` is on, and one at each quarter of the
/// outer wall's width with [`overhang_speeds`] (the first only if its
/// speed is set), and one at `scarf_overhang_threshold` for scarf seams.
/// Empty when none of these is on.
///
/// Less than [`MIN_OVERHANG_SHARE`] of the width hanging out counts as
/// held up.
fn overhang_bands(object: &ObjectSlices) -> Result<Vec<Vec<OverhangBand>>> {
    let settings = &object.settings;
    let mut shares = Vec::new();
    if number::<u8>(settings, "enable_overhang_bridge_fan").is_none_or(|value| value != 0) {
        shares.push(overhang_fan_threshold(settings));
    }
    if let Some(speeds) = overhang_speeds(settings) {
        // With no speed of its own, the first quarter prints like a wall
        // that is held up, so it needs no band.
        let first = (speeds[0] > 0.0).then_some(0.0);
        shares.extend(first.into_iter().chain([0.25, 0.5, 0.75]));
    }
    // Scarfs see how far their seams hang out.
    shares.extend(scarf_settings(settings).and_then(|scarf| scarf.max_overhang));
    shares.sort_by(f64::total_cmp);
    shares.dedup_by(|a, b| (*a - *b).abs() < 1e-9);
    let width = line_width(settings, "outer_wall_line_width", false)?.to_mm();
    let mut layers: Vec<Vec<OverhangBand>> = vec![Vec::new(); object.layers.len()];
    for share in shares {
        // A wall's centre more than this past the layer below leaves more
        // than `share` of its width hanging.
        let hanging = f64::max(share, MIN_OVERHANG_SHARE);
        let reach = vec![Coord::from_mm((hanging - 0.5) * width)?; object.layers.len()];
        for (bands, area) in layers
            .iter_mut()
            .zip(unsupported_areas(object.sliced.outline(), &reach))
        {
            bands.push(OverhangBand { share, area });
        }
    }
    Ok(layers)
}

/// How fast scarf slopes print: `scarf_joint_speed` in percent of the
/// wall's speed, or in mm/s.
fn scarf_speed(settings: &Settings) -> ScarfSpeed {
    settings
        .first("scarf_joint_speed")
        .map(str::trim)
        .and_then(|value| {
            percent(value)
                .map(|share| ScarfSpeed::Share(share / 100.0))
                .or_else(|| value.parse().ok().map(ScarfSpeed::Fixed))
        })
        .unwrap_or_default()
}

/// Whether a 0/1 setting is on.
fn flag(settings: &Settings, key: &str) -> bool {
    number::<u8>(settings, key).is_some_and(|value| value != 0)
}

/// How far travel may detour round walls when `reduce_crossing_wall` is
/// on: `max_travel_detour_distance` in mm, or in percent of the travel;
/// zero leaves it unlimited.
fn avoid_crossing_walls(settings: &Settings) -> Option<DetourLimit> {
    if !flag(settings, "reduce_crossing_wall") {
        return None;
    }
    let limit = settings
        .first("max_travel_detour_distance")
        .map(str::trim)
        .and_then(|value| {
            percent(value)
                .map(|share| DetourLimit::Share(share / 100.0))
                .or_else(|| value.parse().ok().map(DetourLimit::Length))
        })
        .filter(|limit| match *limit {
            DetourLimit::Length(value) | DetourLimit::Share(value) => value > 0.0,
            DetourLimit::Unlimited => false,
        })
        .unwrap_or(DetourLimit::Unlimited);
    Some(limit)
}

/// Filament colour of the thumbnails when the project names none.
const DEFAULT_COLOUR: [u8; 3] = [0x00, 0xAE, 0x42];

/// The thumbnails `thumbnails` asks for, drawn from the model's printed
/// parts in `filament_colour`; a format not written yet is written as PNG.
fn thumbnails(model: &Model) -> Result<Vec<Thumbnail>> {
    let settings = &model.settings;
    let meshes: Vec<&TriangleMesh> = model
        .objects
        .iter()
        .flat_map(|object| &object.parts)
        .filter(|part| part.kind == PartKind::Normal)
        .map(|part| &part.mesh)
        .collect();
    let colour = settings
        .first("filament_colour")
        .and_then(hex_colour)
        .unwrap_or(DEFAULT_COLOUR);
    thumbnail_specs(settings)
        .into_iter()
        .map(|(width, height, format)| {
            let format = thumbnail_format(&format).unwrap_or_default();
            Ok(render_thumbnail(&meshes, width, height, colour, format)?)
        })
        .collect()
}

/// The thumbnails asked for as width, height and format name: entries
/// such as `300x300/CR_PNG`, or bare sizes taking `thumbnails_format`.
fn thumbnail_specs(settings: &Settings) -> Vec<(u32, u32, String)> {
    let entries: Vec<&str> = match settings.get("thumbnails") {
        Some(SettingValue::List(values)) => values.iter().map(String::as_str).collect(),
        Some(SettingValue::Single(value)) => value.split(',').collect(),
        None => Vec::new(),
    };
    let fallback = settings.first("thumbnails_format").unwrap_or("PNG").trim();
    entries
        .into_iter()
        .filter_map(|entry| {
            let (size, format) = entry.trim().split_once('/').unwrap_or((entry, fallback));
            let (width, height) = size.trim().split_once('x')?;
            let (width, height) = (width.trim().parse().ok()?, height.trim().parse().ok()?);
            (width > 0 && height > 0).then(|| (width, height, format.trim().to_owned()))
        })
        .collect()
}

/// How a format named in the settings is written, if it is supported.
fn thumbnail_format(name: &str) -> Option<ThumbnailFormat> {
    match name {
        "PNG" => Some(ThumbnailFormat::Png),
        "CR_PNG" => Some(ThumbnailFormat::CrealityPng),
        _ => None,
    }
}

/// A colour written `#RRGGBB` as red, green and blue.
fn hex_colour(text: &str) -> Option<[u8; 3]> {
    let digits = text.trim().strip_prefix('#')?;
    if digits.len() != 6 {
        return None;
    }
    let channel = |index: usize| u8::from_str_radix(digits.get(index..index + 2)?, 16).ok();
    Some([channel(0)?, channel(2)?, channel(4)?])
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

/// Which walls print first, from `wall_sequence`.
fn wall_order(settings: &Settings) -> WallOrder {
    match settings.first("wall_sequence").map(str::trim) {
        Some("outer wall/inner wall") => WallOrder::OuterFirst,
        Some("inner-outer-inner wall") => WallOrder::InnerOuterInner,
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
#[must_use]
pub fn gcode_notes(settings: &Settings) -> Vec<String> {
    let mut notes = Vec::new();
    template_notes(settings, &mut notes);
    motion_notes(settings, &mut notes);
    notes
}

/// Notes on custom G-code placeholders and thumbnail formats.
fn template_notes(settings: &Settings, notes: &mut Vec<String>) {
    let unknown: BTreeSet<String> = [
        "machine_start_gcode",
        "machine_end_gcode",
        "filament_start_gcode",
        "filament_end_gcode",
        "before_layer_change_gcode",
        "layer_change_gcode",
        "change_filament_gcode",
    ]
    .iter()
    .filter_map(|key| settings.first(key))
    .flat_map(placeholders)
    .filter(|name| {
        let facts = PrintFacts {
            temperatures: temperatures(settings),
            layer_count: 0,
            initial_filament: 0,
        };
        !matches!(
            name.as_str(),
            "layer_num" | "layer_z" | "previous_extruder" | "next_extruder" | "toolchange_z"
        ) && placeholder_value(settings, &facts, name, None).is_none()
    })
    .collect();
    if !unknown.is_empty() {
        let names: Vec<String> = unknown.into_iter().collect();
        notes.push(format!(
            "custom G-code placeholders not filled in: {}",
            names.join(", ")
        ));
    }
    let unsupported: BTreeSet<String> = thumbnail_specs(settings)
        .into_iter()
        .map(|(_, _, format)| format)
        .filter(|format| thumbnail_format(format).is_none())
        .collect();
    if !unsupported.is_empty() {
        let names: Vec<String> = unsupported.into_iter().collect();
        notes.push(format!(
            "thumbnail formats not written yet, written as PNG: {}",
            names.join(", ")
        ));
    }
}

/// Notes on retraction and lifting.
fn motion_notes(settings: &Settings, notes: &mut Vec<String>) {
    if retraction_value(settings, "z_hop_types") == Some("Auto Lift") {
        notes
            .push("z_hop_types \"Auto Lift\" is not supported yet; using a sloped lift".to_owned());
    }
    if retraction_value(settings, "retract_lift_enforce")
        .is_some_and(|surfaces| surfaces != "All Surfaces")
    {
        notes.push(
            "retract_lift_enforce is not supported yet; lifting over all surfaces".to_owned(),
        );
    }
}

/// Filaments, speeds, retraction, firmware, temperatures and custom
/// G-code from the project's settings, each defaulting to Creality's;
/// `layer_count` fills in `[total_layer_count]` and `initial_filament`
/// (from 0) `[initial_extruder]`.
fn gcode_settings(
    settings: &Settings,
    layer_count: usize,
    initial_filament: usize,
) -> GcodeSettings {
    let defaults = GcodeSettings::default();
    let speed = defaults.speeds;
    let read = |key, default| number(settings, key).unwrap_or(default);
    let facts = PrintFacts {
        temperatures: temperatures(settings),
        layer_count,
        initial_filament,
    };
    GcodeSettings {
        filaments: filaments(settings),
        slow_down_layers: number(settings, "slow_down_layers").unwrap_or(defaults.slow_down_layers),
        overhang_speeds: overhang_speeds(settings),
        scarf_speed: scarf_speed(settings),
        purge_speed: read("wipe_tower_max_purge_speed", defaults.purge_speed),
        speeds: PerFeature {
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
        retraction: retraction_settings(settings, read("travel_speed", speed.travel)),
        cooling: cooling_settings(settings),
        motion: motion_settings(settings),
        // Arcs stray no further from the lines than simplifying them did.
        arc_tolerance: number::<u8>(settings, "enable_arc_fitting")
            .filter(|&on| on != 0)
            .map(|_| read("resolution", DEFAULT_RESOLUTION)),
        // Drawn from the model by `thumbnails`.
        thumbnails: Vec::new(),
        avoid_crossing_walls: avoid_crossing_walls(settings),
        flavor: flavor(settings),
        temperatures: facts.temperatures,
        templates: templates(settings, &facts),
    }
}

/// Each filament from the lists in [`FILAMENT_KEYS`], one entry a
/// filament: `filament_diameter`, `filament_flow_ratio`,
/// `filament_density`, `nozzle_temperature` and
/// `nozzle_temperature_initial_layer`. A list shorter than the longest
/// gives its first entry, and a missing one Creality's PLA.
fn filaments(settings: &Settings) -> Vec<Filament> {
    let count = FILAMENT_KEYS
        .iter()
        .filter_map(|key| match settings.get(key)? {
            SettingValue::List(values) => Some(values.len()),
            SettingValue::Single(_) => None,
        })
        .max()
        .unwrap_or(1)
        .max(1);
    let read = |key: &str, index: usize, default: f64| {
        let value = match settings.get(key) {
            Some(SettingValue::List(values)) => values.get(index).or_else(|| values.first()),
            Some(SettingValue::Single(value)) => Some(value),
            None => None,
        };
        value
            .and_then(|value| value.trim().parse().ok())
            .unwrap_or(default)
    };
    let pla = Filament::PLA;
    (0..count)
        .map(|index| {
            let nozzle = read("nozzle_temperature", index, pla.nozzle);
            Filament {
                diameter: read("filament_diameter", index, pla.diameter),
                extrusion_multiplier: read("filament_flow_ratio", index, pla.extrusion_multiplier),
                density: read("filament_density", index, pla.density),
                nozzle_first_layer: read("nozzle_temperature_initial_layer", index, nozzle),
                nozzle,
            }
        })
        .collect()
}

/// The firmware `gcode_flavor` names; Marlin unless it is Klipper.
fn flavor(settings: &Settings) -> Flavor {
    match settings.first("gcode_flavor").map(str::trim) {
        Some("klipper") => Flavor::Klipper,
        _ => Flavor::Marlin,
    }
}

/// The part-cooling fan and slowing down from Creality's cooling
/// settings: fan speeds by layer time, the layers with it off, the layer
/// it is full by, bridges' and overhanging walls' fan
/// (`overhang_fan_speed` when `enable_overhang_bridge_fan` is on), support interfaces' fan (none when
/// negative), slowing layers to `slow_down_layer_time`, and the auxiliary
/// fan's `additional_cooling_fan_speed` when `auxiliary_fan` is on.
fn cooling_settings(settings: &Settings) -> CoolingSettings {
    let defaults = CoolingSettings::default();
    let read = |key, default: f64| number(settings, key).unwrap_or(default);
    let flag = |key, default: bool| number::<u8>(settings, key).map_or(default, |value| value != 0);
    let count = |key, default: usize| number(settings, key).unwrap_or(default);
    let overhang_fan =
        flag("enable_overhang_bridge_fan", true).then(|| read("overhang_fan_speed", 100.0));
    CoolingSettings {
        fan_min_speed: read("fan_min_speed", defaults.fan_min_speed),
        fan_max_speed: read("fan_max_speed", defaults.fan_max_speed),
        fan_layer_time: read("fan_cooling_layer_time", defaults.fan_layer_time),
        fan_off_layers: count("close_fan_the_first_x_layers", defaults.fan_off_layers),
        full_fan_layer: count("full_fan_speed_layer", defaults.full_fan_layer),
        bridge_fan_speed: overhang_fan,
        overhang_fan_speed: overhang_fan,
        overhang_fan_threshold: overhang_fan_threshold(settings),
        support_interface_fan_speed: number(settings, "support_material_interface_fan_speed")
            .filter(|&speed: &f64| speed >= 0.0),
        slow_down: flag("slow_down_for_layer_cooling", defaults.slow_down),
        slow_down_layer_time: read("slow_down_layer_time", defaults.slow_down_layer_time),
        slow_down_min_speed: read("slow_down_min_speed", defaults.slow_down_min_speed),
        keep_outer_wall_speed: flag("dont_slow_down_outer_wall", defaults.keep_outer_wall_speed),
        auxiliary_fan_speed: flag("auxiliary_fan", false)
            .then(|| number(settings, "additional_cooling_fan_speed"))
            .flatten(),
    }
}

/// Acceleration and jerk per feature, pressure advance and the printer's
/// limits from Creality's settings.
///
/// Accelerations are written only when `default_acceleration` is set, and
/// jerks only when `default_jerk` is; a feature's value of zero is the
/// default. Accelerations in percent are of `default_acceleration`, except
/// the bridge's, which is of the outer wall's. Infill's jerk is used for
/// sparse and solid infill. The limits are the lower of the X and Y axes'.
/// With `accel_to_decel_enable` on, `accel_to_decel_factor` (in percent)
/// sets Klipper's acceleration to deceleration.
fn motion_settings(settings: &Settings) -> MotionSettings {
    let positive = |key: &str| number::<f64>(settings, key).filter(|&value| value > 0.0);
    // A feature's value: a number, a share of `base` in percent, or the
    // default when missing or zero.
    let value = |key: &str, base: f64, default: f64| {
        settings
            .first(key)
            .map(str::trim)
            .and_then(|text| {
                percent(text)
                    .map(|share| base * share / 100.0)
                    .or_else(|| text.parse().ok())
            })
            .filter(|&value: &f64| value > 0.0)
            .unwrap_or(default)
    };
    let accelerations = positive("default_acceleration").map(|default| {
        let read = |key| value(key, default, default);
        let outer_wall = read("outer_wall_acceleration");
        PerFeature {
            outer_wall,
            inner_wall: read("inner_wall_acceleration"),
            sparse: read("sparse_infill_acceleration"),
            internal_solid: read("internal_solid_infill_acceleration"),
            top: read("top_surface_acceleration"),
            bridge: value("bridge_acceleration", outer_wall, default),
            first_layer: read("initial_layer_acceleration"),
            travel: read("travel_acceleration"),
            ..PerFeature::uniform(default)
        }
    });
    let jerks = positive("default_jerk").map(|default| {
        let read = |key| value(key, default, default);
        let infill = read("infill_jerk");
        PerFeature {
            outer_wall: read("outer_wall_jerk"),
            inner_wall: read("inner_wall_jerk"),
            sparse: infill,
            internal_solid: infill,
            top: read("top_surface_jerk"),
            first_layer: read("initial_layer_jerk"),
            travel: read("travel_jerk"),
            ..PerFeature::uniform(default)
        }
    });
    let defaults = MachineLimits::default();
    let axes = |x: &str, y: &str, default: f64| match (positive(x), positive(y)) {
        (Some(x), Some(y)) => x.min(y),
        (Some(one), None) | (None, Some(one)) => one,
        (None, None) => default,
    };
    MotionSettings {
        accelerations,
        jerks,
        pressure_advance: number::<u8>(settings, "enable_pressure_advance")
            .filter(|&on| on != 0)
            .and_then(|_| number(settings, "pressure_advance")),
        limits: MachineLimits {
            acceleration: axes(
                "machine_max_acceleration_x",
                "machine_max_acceleration_y",
                defaults.acceleration,
            ),
            speed: axes("machine_max_speed_x", "machine_max_speed_y", defaults.speed),
            jerk: axes("machine_max_jerk_x", "machine_max_jerk_y", defaults.jerk),
        },
        accel_to_decel: flag(settings, "accel_to_decel_enable")
            .then(|| settings.first("accel_to_decel_factor").and_then(percent))
            .flatten()
            .map(|share| share / 100.0),
    }
}

/// The setting holding the bed temperature for the plate `curr_bed_type`
/// names; the initial layer's adds `_initial_layer`.
fn plate_key(settings: &Settings) -> &'static str {
    let plate = settings.first("curr_bed_type").unwrap_or_default();
    [
        ("Textured", "textured_plate_temp"),
        ("Cool", "cool_plate_temp"),
        ("Engineering", "eng_plate_temp"),
        ("Epoxy", "epoxy_resin_plate_temp"),
        ("Custom", "customized_plate_temp"),
    ]
    .into_iter()
    .find(|(name, _)| plate.contains(name))
    .map_or("hot_plate_temp", |(_, key)| key)
}

/// Bed temperatures for the plate in use.
fn temperatures(settings: &Settings) -> Temperatures {
    let defaults = Temperatures::default();
    let plate = plate_key(settings);
    let read = |key: &str, default| number(settings, key).unwrap_or(default);
    let bed = read(plate, defaults.bed);
    Temperatures {
        bed_first_layer: read(&format!("{plate}_initial_layer"), bed),
        bed,
    }
}

/// What placeholders know beyond the settings.
struct PrintFacts {
    /// The bed temperatures.
    temperatures: Temperatures,
    /// Layers in the file.
    layer_count: usize,
    /// The filament loaded first, from 0.
    initial_filament: usize,
}

/// The custom G-code from `machine_start_gcode`, `machine_end_gcode`,
/// `before_layer_change_gcode`, `layer_change_gcode` and
/// `change_filament_gcode`, with the
/// filament's `filament_start_gcode` after the start and its
/// `filament_end_gcode` before the end, and Marlin's machine limits
/// ([`machine_limits`]) before them all. Placeholders are filled in from
/// [`placeholder_value`]; each layer's height and number, and the
/// filaments a change goes between, are left for the writer.
fn templates(settings: &Settings, facts: &PrintFacts) -> GcodeTemplates {
    let fill = |keys: &[&str]| {
        keys.iter()
            .filter_map(|key| settings.first(key))
            .map(|template| {
                fill_template(template, |name, index| {
                    placeholder_value(settings, facts, name, index)
                })
            })
            .collect::<Vec<_>>()
            .join("\n")
    };
    GcodeTemplates {
        start: machine_limits(settings)
            .into_iter()
            .chain([fill(&["machine_start_gcode", "filament_start_gcode"])])
            .collect::<Vec<_>>()
            .join("\n"),
        end: fill(&["filament_end_gcode", "machine_end_gcode"]),
        before_layer_change: fill(&["before_layer_change_gcode"]),
        layer_change: fill(&["layer_change_gcode"]),
        change_filament: fill(&["change_filament_gcode"]),
    }
}

/// Marlin commands setting the printer's limits from the `machine_max_*`
/// settings, when `emit_machine_limits_to_gcode` is on and the firmware is
/// not Klipper (whose limits live in its config): accelerations (`M201`),
/// speeds (`M203`), the extruding, retracting and travel accelerations
/// (`M204`) and jerks (`M205`). A setting missing is left out, and so is a
/// command with none.
fn machine_limits(settings: &Settings) -> Option<String> {
    if !flag(settings, "emit_machine_limits_to_gcode") || flavor(settings) == Flavor::Klipper {
        return None;
    }
    // A command with a field per setting present, such as `M204 P5000`.
    let command = |code: &str, comment: &str, fields: Vec<(char, String)>| {
        let values: String = fields
            .into_iter()
            .filter_map(|(letter, key)| {
                let value: f64 = number(settings, &key)?;
                Some(format!(" {letter}{value}"))
            })
            .collect();
        (!values.is_empty()).then(|| format!("{code}{values} ; {comment}"))
    };
    // The X, Y, Z and E fields of `<prefix>_x` and so on.
    let axes = |prefix: &str| {
        [('X', "x"), ('Y', "y"), ('Z', "z"), ('E', "e")]
            .map(|(letter, axis)| (letter, format!("{prefix}_{axis}")))
            .to_vec()
    };
    let extruding = [('P', "extruding"), ('R', "retracting"), ('T', "travel")]
        .map(|(letter, kind)| (letter, format!("machine_max_acceleration_{kind}")))
        .to_vec();
    let lines: Vec<String> = [
        command(
            "M201",
            "maximum accelerations",
            axes("machine_max_acceleration"),
        ),
        command("M203", "maximum speeds", axes("machine_max_speed")),
        command("M204", "default accelerations", extruding),
        command("M205", "maximum jerks", axes("machine_max_jerk")),
    ]
    .into_iter()
    .flatten()
    .collect();
    (!lines.is_empty()).then(|| lines.join("\n"))
}

/// The value of a custom G-code placeholder: a bed temperature as
/// printed, the layer count, the first filament, or any setting by name
/// (with an index into a list setting). Layer heights and numbers,
/// filament changes, and unknown names have none here.
fn placeholder_value(
    settings: &Settings,
    facts: &PrintFacts,
    name: &str,
    index: Option<usize>,
) -> Option<String> {
    let degrees = |value: f64| Some(format!("{value:.0}"));
    let temperatures = facts.temperatures;
    match name {
        "layer_num" | "layer_z" | "previous_extruder" | "next_extruder" | "toolchange_z" => None,
        "bed_temperature" => degrees(temperatures.bed),
        "bed_temperature_initial_layer" | "bed_temperature_initial_layer_single" => {
            degrees(temperatures.bed_first_layer)
        }
        "total_layer_count" => Some(facts.layer_count.to_string()),
        "initial_extruder" | "initial_tool" => Some(facts.initial_filament.to_string()),
        _ => match (settings.get(name)?, index) {
            (SettingValue::List(values), Some(index)) => values.get(index).cloned(),
            (SettingValue::Single(value), Some(0)) => Some(value.clone()),
            (_, Some(_)) => None,
            (_, None) => settings.first(name).map(str::to_owned),
        },
    }
}

/// A retraction setting: the filament's own (`filament_<key>`) unless it
/// is `nil`, else the printer's.
fn retraction_value<'a>(settings: &'a Settings, key: &str) -> Option<&'a str> {
    settings
        .first(&format!("filament_{key}"))
        .map(str::trim)
        .filter(|value| *value != "nil")
        .or_else(|| settings.first(key).map(str::trim))
}

/// A percentage such as `70%` as a number of percent.
fn percent(value: &str) -> Option<f64> {
    value.strip_suffix('%')?.trim().parse().ok()
}

/// Retraction, wipe and lift from Creality's settings, filament values
/// over printer ones. A wipe speed in percent is of `travel_speed`; a
/// lift speed of zero is the printer's fastest Z speed. With
/// `use_firmware_retraction` on, the firmware retracts (`G10`/`G11`).
fn retraction_settings(settings: &Settings, travel_speed: f64) -> RetractionSettings {
    let defaults = RetractionSettings::default();
    let read = |key, default: f64| {
        retraction_value(settings, key)
            .and_then(|value| value.parse().ok())
            .unwrap_or(default)
    };
    let flag = |key, default: bool| {
        retraction_value(settings, key)
            .and_then(|value| value.parse::<u8>().ok())
            .map_or(default, |value| value != 0)
    };
    let speed = read("retraction_speed", defaults.speed);
    let wipe_speed = settings
        .first("wipe_speed")
        .map(str::trim)
        .and_then(|value| {
            percent(value)
                .map(|share| travel_speed * share / 100.0)
                .or_else(|| value.parse().ok())
        });
    let lift_speed = ["travel_speed_z", "machine_max_speed_z"]
        .into_iter()
        .filter_map(|key| number::<f64>(settings, key))
        .find(|&speed| speed > 0.0)
        .unwrap_or(defaults.lift_speed);
    RetractionSettings {
        length: read("retraction_length", defaults.length),
        speed,
        // Zero means as fast as retracting.
        deretraction_speed: Some(read("deretraction_speed", 0.0))
            .filter(|&value| value > 0.0)
            .unwrap_or(speed),
        minimum_travel: read("retraction_minimum_travel", defaults.minimum_travel),
        on_layer_change: flag("retract_when_changing_layer", defaults.on_layer_change),
        restart_extra: read("retract_restart_extra", defaults.restart_extra),
        lift: read("z_hop", defaults.lift),
        lift_type: match retraction_value(settings, "z_hop_types") {
            Some("Normal Lift") => ZHop::Normal,
            Some("Spiral Lift") => ZHop::Spiral,
            Some(_) => ZHop::Slope,
            None => defaults.lift_type,
        },
        lift_above: read("retract_lift_above", defaults.lift_above),
        lift_below: read("retract_lift_below", defaults.lift_below),
        lift_slope_deg: number(settings, "travel_slope").unwrap_or(defaults.lift_slope_deg),
        lift_speed,
        wipe: flag("wipe", defaults.wipe),
        wipe_distance: read("wipe_distance", defaults.wipe_distance),
        retract_before_wipe: retraction_value(settings, "retract_before_wipe")
            .and_then(percent)
            .map_or(defaults.retract_before_wipe, |share| share / 100.0),
        wipe_speed: wipe_speed.unwrap_or(defaults.wipe_speed),
        reduce_infill_retraction: flag(
            "reduce_infill_retraction",
            defaults.reduce_infill_retraction,
        ),
        method: if flag("use_firmware_retraction", false) {
            RetractionMethod::Firmware
        } else {
            RetractionMethod::Extruder
        },
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn custom_gcode_is_filled_in_from_the_project() {
        let mut settings = Settings::default();
        for (key, value) in [
            ("gcode_flavor", "klipper"),
            ("curr_bed_type", "Textured PEI Plate"),
            ("textured_plate_temp", "65"),
            ("textured_plate_temp_initial_layer", "70"),
            ("nozzle_temperature_initial_layer", "230"),
            (
                "machine_start_gcode",
                "START_PRINT EXTRUDER_TEMP=[nozzle_temperature_initial_layer] \
                 BED_TEMP=[bed_temperature_initial_layer_single] LAYERS={total_layer_count} \
                 {mystery}",
            ),
            ("before_layer_change_gcode", ";Z [layer_z]"),
        ] {
            settings.insert(key, SettingValue::Single(value.into()));
        }
        settings.insert(
            "filament_start_gcode",
            SettingValue::List(vec!["; PLA".into()]),
        );

        let gcode = gcode_settings(&settings, 120, 0);

        assert_eq!(gcode.flavor, Flavor::Klipper);
        assert!((gcode.temperatures.bed - 65.0).abs() < 1e-12);
        assert_eq!(
            gcode.templates.start,
            "START_PRINT EXTRUDER_TEMP=230 BED_TEMP=70 LAYERS=120 {mystery}\n; PLA"
        );
        assert_eq!(gcode.templates.before_layer_change, ";Z [layer_z]");
        assert!(
            gcode_notes(&settings)
                .iter()
                .any(|note| note.ends_with("filled in: mystery"))
        );
    }

    #[test]
    fn gcode_settings_come_from_the_project() {
        let mut settings = Settings::default();
        for (key, value) in [
            ("filament_diameter", "2.85"),
            ("outer_wall_speed", "120"),
            ("wall_sequence", "outer wall/inner wall"),
            ("retraction_length", "0.8"),
            ("filament_retraction_length", "1.2"),
            ("filament_wipe_distance", "nil"),
            ("wipe_distance", "2"),
            ("wipe_speed", "50%"),
            ("retract_before_wipe", "40%"),
            ("z_hop_types", "Normal Lift"),
            ("travel_speed_z", "0"),
            ("machine_max_speed_z", "12"),
            ("fan_min_speed", "35"),
            ("close_fan_the_first_x_layers", "3"),
            ("enable_overhang_bridge_fan", "0"),
            ("support_material_interface_fan_speed", "-1"),
            ("dont_slow_down_outer_wall", "1"),
            ("enable_arc_fitting", "1"),
            ("resolution", "0.02"),
        ] {
            settings.insert(key, SettingValue::Single(value.into()));
        }

        let gcode = gcode_settings(&settings, 10, 0);

        assert!((gcode.filaments[0].diameter - 2.85).abs() < 1e-12);
        assert!((gcode.speeds.outer_wall - 120.0).abs() < 1e-12);
        assert!((gcode.speeds.travel - 500.0).abs() < 1e-12);
        assert_eq!(wall_order(&settings), WallOrder::OuterFirst);
        let retraction = gcode.retraction;
        // The filament's length wins; its `nil` wipe distance does not.
        assert!((retraction.length - 1.2).abs() < 1e-12);
        assert!((retraction.wipe_distance - 2.0).abs() < 1e-12);
        assert!((retraction.wipe_speed - 250.0).abs() < 1e-12);
        assert!((retraction.retract_before_wipe - 0.4).abs() < 1e-12);
        assert_eq!(retraction.lift_type, ZHop::Normal);
        assert!((retraction.lift_speed - 12.0).abs() < 1e-12);
        let cooling = gcode.cooling;
        assert!((cooling.fan_min_speed - 35.0).abs() < 1e-12);
        assert_eq!(cooling.fan_off_layers, 3);
        assert_eq!(cooling.bridge_fan_speed, None);
        assert_eq!(cooling.support_interface_fan_speed, None);
        assert!(cooling.keep_outer_wall_speed);
        assert_eq!(gcode.arc_tolerance, Some(0.02));
        assert_eq!(
            gcode_settings(&Settings::default(), 1, 0).arc_tolerance,
            None
        );
        assert_eq!(gcode_notes(&settings), Vec::<String>::new());
    }

    #[test]
    fn scarf_settings_come_from_the_project() {
        let read = |pairs: &[(&str, &str)]| {
            let mut settings = Settings::default();
            for &(key, value) in pairs {
                settings.insert(key, SettingValue::Single(value.into()));
            }
            scarf_settings(&settings)
        };

        assert_eq!(read(&[("seam_slope_type", "none")]), None);
        let external = read(&[
            ("seam_slope_type", "external"),
            ("seam_slope_min_length", "12"),
            ("seam_slope_steps", "6"),
            ("seam_slope_start_height", "0.1"),
            ("layer_height", "0.2"),
            ("seam_slope_conditional", "1"),
            ("scarf_angle_threshold", "150"),
            ("scarf_joint_flow_ratio", "0.9"),
            ("scarf_overhang_threshold", "40%"),
        ])
        .expect("scarfed");
        let all = read(&[
            ("seam_slope_type", "all"),
            ("seam_slope_entire_loop", "1"),
            ("seam_slope_start_height", "25%"),
            ("seam_slope_inner_walls", "1"),
        ])
        .expect("scarfed");

        assert_eq!(
            external,
            ScarfSettings {
                length: Some(12.0),
                steps: 6,
                start_height: 0.5,
                holes: false,
                inner_walls: false,
                min_corner_deg: Some(150.0),
                flow_ratio: 0.9,
                max_overhang: Some(0.4),
            }
        );
        assert_eq!(all.length, None);
        assert_eq!(all.max_overhang, None);
        let speed = |value: &str| {
            let mut settings = Settings::default();
            settings.insert("scarf_joint_speed", SettingValue::Single(value.into()));
            scarf_speed(&settings)
        };
        assert_eq!(speed("80%"), ScarfSpeed::Share(0.8));
        assert_eq!(speed("35"), ScarfSpeed::Fixed(35.0));
        assert_eq!(scarf_speed(&Settings::default()), ScarfSpeed::default());
        assert!(all.holes && all.inner_walls);
        assert!((all.start_height - 0.25).abs() < 1e-12);
    }

    #[test]
    fn avoiding_walls_follows_the_detour_limit() {
        let with = |pairs: &[(&str, &str)]| {
            let mut settings = Settings::default();
            for &(key, value) in pairs {
                settings.insert(key, SettingValue::Single(value.into()));
            }
            avoid_crossing_walls(&settings)
        };

        assert_eq!(with(&[]), None);
        assert_eq!(
            with(&[
                ("reduce_crossing_wall", "1"),
                ("max_travel_detour_distance", "0")
            ]),
            Some(DetourLimit::Unlimited)
        );
        assert_eq!(
            with(&[
                ("reduce_crossing_wall", "1"),
                ("max_travel_detour_distance", "50%")
            ]),
            Some(DetourLimit::Share(0.5))
        );
        assert_eq!(
            with(&[
                ("reduce_crossing_wall", "1"),
                ("max_travel_detour_distance", "12")
            ]),
            Some(DetourLimit::Length(12.0))
        );
    }

    #[test]
    fn thumbnails_are_read_in_both_spellings() {
        let mut settings = Settings::default();
        settings.insert(
            "thumbnails",
            SettingValue::Single("96x96/CR_PNG, 300x300/JPG, bad".into()),
        );
        let mut older = Settings::default();
        older.insert(
            "thumbnails",
            SettingValue::List(vec!["32x24".into(), "16x16".into()]),
        );
        older.insert("thumbnails_format", SettingValue::Single("CR_PNG".into()));

        assert_eq!(
            thumbnail_specs(&settings),
            [(96, 96, "CR_PNG".to_owned()), (300, 300, "JPG".to_owned())]
        );
        assert_eq!(
            thumbnail_specs(&older),
            [(32, 24, "CR_PNG".to_owned()), (16, 16, "CR_PNG".to_owned())]
        );
        assert!(
            gcode_notes(&settings)
                .contains(&"thumbnail formats not written yet, written as PNG: JPG".to_owned())
        );
        assert_eq!(hex_colour("#3ddf56"), Some([0x3d, 0xdf, 0x56]));
        assert_eq!(hex_colour("3ddf56"), None);
    }

    #[test]
    fn motion_settings_come_from_the_project() {
        let mut settings = Settings::default();
        for (key, value) in [
            ("default_acceleration", "5000"),
            ("outer_wall_acceleration", "2000"),
            ("sparse_infill_acceleration", "80%"),
            ("bridge_acceleration", "50%"),
            ("initial_layer_acceleration", "500"),
            ("travel_acceleration", "0"),
            ("default_jerk", "12"),
            ("outer_wall_jerk", "9"),
            ("infill_jerk", "10"),
            ("enable_pressure_advance", "1"),
            ("pressure_advance", "0.048"),
            ("machine_max_acceleration_x", "8000"),
            ("machine_max_acceleration_y", "6000"),
            ("machine_max_speed_x", "500"),
        ] {
            settings.insert(key, SettingValue::Single(value.into()));
        }

        let motion = motion_settings(&settings);

        let accelerations = motion.accelerations.expect("default is set");
        assert!((accelerations.outer_wall - 2000.0).abs() < 1e-12);
        assert!((accelerations.sparse - 4000.0).abs() < 1e-12);
        // The bridge's share is of the outer wall's.
        assert!((accelerations.bridge - 1000.0).abs() < 1e-12);
        assert!((accelerations.first_layer - 500.0).abs() < 1e-12);
        // Zero is the default.
        assert!((accelerations.travel - 5000.0).abs() < 1e-12);
        let jerks = motion.jerks.expect("default is set");
        assert!((jerks.outer_wall - 9.0).abs() < 1e-12);
        assert!((jerks.internal_solid - 10.0).abs() < 1e-12);
        assert!((jerks.travel - 12.0).abs() < 1e-12);
        assert_eq!(motion.pressure_advance, Some(0.048));
        assert!((motion.limits.acceleration - 6000.0).abs() < 1e-12);
        assert!((motion.limits.speed - 500.0).abs() < 1e-12);
        assert!((motion.limits.jerk - MachineLimits::default().jerk).abs() < 1e-12);
        assert_eq!(
            motion_settings(&Settings::default()),
            MotionSettings::default()
        );
    }

    #[test]
    fn noted_settings_are_followed() {
        let with = |pairs: &[(&str, &str)]| {
            let mut settings = Settings::default();
            for &(key, value) in pairs {
                settings.insert(key, SettingValue::Single(value.into()));
            }
            settings
        };
        let settings = with(&[
            ("slow_down_layers", "3"),
            ("use_firmware_retraction", "1"),
            ("z_hop_types", "Spiral Lift"),
            ("accel_to_decel_enable", "1"),
            ("accel_to_decel_factor", "25%"),
            ("auxiliary_fan", "1"),
            ("additional_cooling_fan_speed", "70"),
            ("emit_machine_limits_to_gcode", "1"),
            ("machine_max_acceleration_x", "20000"),
            ("machine_max_acceleration_e", "5000"),
            ("machine_max_acceleration_extruding", "20000"),
            ("machine_max_jerk_x", "9"),
            ("machine_start_gcode", "G28"),
            ("enable_overhang_bridge_fan", "0"),
        ]);

        let gcode = gcode_settings(&settings, 10, 0);

        assert_eq!(gcode.slow_down_layers, 3);
        assert_eq!(gcode.retraction.method, RetractionMethod::Firmware);
        assert_eq!(gcode.retraction.lift_type, ZHop::Spiral);
        assert_eq!(gcode.motion.accel_to_decel, Some(0.25));
        assert_eq!(gcode.cooling.auxiliary_fan_speed, Some(70.0));
        assert_eq!(
            gcode.templates.start,
            "M201 X20000 E5000 ; maximum accelerations\n\
             M204 P20000 ; default accelerations\n\
             M205 X9 ; maximum jerks\n\
             G28"
        );
        assert_eq!(gcode_notes(&settings), Vec::<String>::new());
        // Klipper keeps its limits in its config, and the fan is off
        // without `auxiliary_fan`.
        let klipper = gcode_settings(
            &with(&[
                ("gcode_flavor", "klipper"),
                ("emit_machine_limits_to_gcode", "1"),
                ("machine_max_jerk_x", "9"),
                ("additional_cooling_fan_speed", "70"),
            ]),
            10,
            0,
        );
        assert_eq!(klipper.templates.start, "");
        assert_eq!(klipper.cooling.auxiliary_fan_speed, None);
    }
}
