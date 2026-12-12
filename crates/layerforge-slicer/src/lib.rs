//! Slicing for LayerForge: plan an object's layers, slice it into setting
//! regions, generate walls, infill, supports, brims, rafts and the skirt,
//! summarise the result, draw a layer as SVG and write the plate's G-code.
//!
//! The command line and the desktop window both slice through here.

mod error;
mod gcode;
mod monitor;
mod tower;

use std::collections::BTreeMap;
use std::fmt::Write as _;

use layerforge_core::{
    AdaptiveLayerSettings, Coord, ExPolygon, Layer, LayerSurfaces, Model, ModelObject, PartKind,
    Point2, Polygon, Settings, ShellSettings, SlicedObject, adaptive_layers, classify_regions,
    fixed_layers, slice_object_regions, slice_parts,
};
use layerforge_path::{
    BridgeFill, Brim, BrimSettings, BrimType, ExtrusionPath, Flow, FuzzySkinSettings,
    InfillPattern, InfillRole, InfillSettings, IroningSettings, PathError, RaftSettings,
    SeamSettings, SupportFill, SupportLayer, SupportSettings, SupportStyle, SupportVolumes,
    SurfaceFill, ThinSettings, TreeSettings, VariableWidthLine, WallGenerator, WallLoop,
    WallSettings, Walls, apply_fuzzy_skin, generate_layer_infill, generate_layer_walls,
    generate_raft, generate_supports, keep_exposed_gap_fill, place_layer_seams, plate_brims,
    skirt_loops,
};

/// Layer heights used when neither the command line nor the project sets
/// them, in mm.
const DEFAULT_LAYER_HEIGHT: f64 = 0.2;
const DEFAULT_MIN_LAYER_HEIGHT: f64 = 0.08;
const DEFAULT_MAX_LAYER_HEIGHT: f64 = 0.32;
/// Shell sizes used when the project does not set them (Creality's own
/// defaults): layer counts, and least thicknesses in mm.
const DEFAULT_TOP_SHELL_LAYERS: usize = 4;
const DEFAULT_TOP_SHELL_THICKNESS: f64 = 0.8;
const DEFAULT_BOTTOM_SHELL_LAYERS: usize = 4;
const DEFAULT_BOTTOM_SHELL_THICKNESS: f64 = 0.0;
/// Flattest overhang, in degrees from horizontal, printed without support
/// when the project does not say (Creality's default).
const DEFAULT_SUPPORT_THRESHOLD_ANGLE: f64 = 30.0;
/// Walls and line widths used when the settings do not give them: wall
/// count, nozzle diameter and line width in mm.
const DEFAULT_WALL_LOOPS: usize = 2;
const DEFAULT_NOZZLE_DIAMETER: f64 = 0.4;
const DEFAULT_LINE_WIDTH: f64 = 0.42;
/// Narrowest thin wall or gap fill line, as a fraction of the nozzle.
const DEFAULT_MIN_FEATURE_SIZE: f64 = 0.25;
/// Largest distance in mm a slice outline may move when simplified.
const DEFAULT_RESOLUTION: f64 = 0.012;
/// Infill used when the settings do not give it: sparse density, line
/// direction in degrees, and how far sparse and solid lines reach into the
/// walls, as fractions of their width.
const DEFAULT_SPARSE_DENSITY: f64 = 0.15;
const DEFAULT_INFILL_ANGLE: f64 = 45.0;
const DEFAULT_SPARSE_WALL_OVERLAP: f64 = 0.3;
const DEFAULT_SOLID_WALL_OVERLAP: f64 = 0.25;
/// Ironing used when the settings do not give it: flow as a fraction of
/// the surface's, and line spacing in mm.
const DEFAULT_IRONING_FLOW: f64 = 0.15;
const DEFAULT_IRONING_SPACING: f64 = 0.1;
/// Skirt and brim sizes used when the project does not set them, in mm.
const DEFAULT_SKIRT_DISTANCE: f64 = 2.0;
const DEFAULT_BRIM_WIDTH: f64 = 5.0;
/// With `auto_brim`, an object gets a brim when it stands taller than this
/// many times the typical width of its footprint.
const AUTO_BRIM_SLENDERNESS: f64 = 3.0;
/// Raft sizes used when the project does not set them (Creality's own
/// defaults): gap under the object, growth past it and, for the first
/// layer, further growth in mm and line density.
const DEFAULT_RAFT_CONTACT_DISTANCE: f64 = 0.1;
const DEFAULT_RAFT_EXPANSION: f64 = 1.5;
const DEFAULT_RAFT_FIRST_LAYER_EXPANSION: f64 = 2.0;
const DEFAULT_RAFT_FIRST_LAYER_DENSITY: f64 = 0.9;
/// Settings that name an infill pattern.
const PATTERN_KEYS: [&str; 5] = [
    "sparse_infill_pattern",
    "internal_solid_infill_pattern",
    "bottom_surface_pattern",
    "top_surface_pattern",
    "ironing_pattern",
];

pub use error::{Result, SliceError};
pub use gcode::{gcode_notes, write_plate_gcode};
pub use monitor::{SliceMonitor, Stage};

/// Layer heights that override the project's for one slice; `None` keeps
/// the project's own (or the default when it has none).
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct SliceOptions {
    /// Layer height in mm.
    pub layer_height: Option<f64>,
    /// First layer height in mm.
    pub first_layer_height: Option<f64>,
    /// Adaptive layer heights keeping the stair-step on slopes under this
    /// many mm, within the project's least and greatest layer heights.
    pub adaptive: Option<f64>,
}

/// One object's layers, its setting regions and their surfaces.
pub struct ObjectSlices {
    name: String,
    layers: Vec<Layer>,
    sliced: SlicedObject,
    /// A label for each setting region.
    region_labels: Vec<String>,
    /// Surfaces of each region on each layer, `[layer][region]`.
    surfaces: Vec<Vec<LayerSurfaces>>,
    /// What each filament prints, in filament order; one piece round the
    /// whole object when it uses one filament.
    pieces: Vec<FilamentPiece>,
    /// Support of each layer; empty when supports are off.
    supports: Vec<SupportLayer>,
    /// The brim round the first layer.
    brim: Brim,
    /// The raft's layers under the object, bottom up; empty without one.
    raft: Vec<(Layer, SupportLayer)>,
    /// The object's settings, over the project's.
    settings: Settings,
    /// Settings that could not be followed exactly.
    notes: Vec<String>,
}

impl ObjectSlices {
    /// The walls of every filament on one layer.
    fn walls_on(&self, layer: usize) -> impl Iterator<Item = &Walls> {
        self.pieces
            .iter()
            .filter_map(move |piece| piece.walls.get(layer))
    }

    /// The infill lines of every filament on one layer.
    fn infill_on(&self, layer: usize) -> impl Iterator<Item = &ExtrusionPath> {
        self.pieces
            .iter()
            .filter_map(move |piece| piece.infill.get(layer))
            .flatten()
    }
}

/// What one filament prints of an object: walls round the area its parts
/// cover, and the infill inside them.
struct FilamentPiece {
    /// The filament, from 0.
    filament: usize,
    /// Walls of each layer.
    walls: Vec<Walls>,
    /// Infill lines of each layer.
    infill: Vec<Vec<ExtrusionPath>>,
}

/// Every object on the plate, and the skirt round them.
pub struct SlicedPlate {
    /// Each object, in model order.
    objects: Vec<ObjectSlices>,
    /// The skirt's loops on each layer it reaches, bottom up.
    skirt: Vec<(Layer, Vec<ExtrusionPath>)>,
}

/// The share of a whole slice's progress that slicing the objects takes;
/// the G-code takes the rest. Measured on a detailed boat model: slicing
/// took two thirds of the time.
const SLICING_SHARE: f32 = 0.65;
/// Where each stage of slicing one object starts, as a share of that
/// object's progress, in [`Stage::ALL`] order up to the supports; from
/// the same measurement, where walls and infill took over half.
const STAGE_STARTS: [f32; 4] = [0.0, 0.15, 0.38, 0.9];

/// One object's part of a slice's progress.
struct Watch<'a> {
    monitor: &'a SliceMonitor,
    /// Where the object's progress starts in the whole slice.
    start: f32,
    /// How much of the whole slice the object is.
    share: f32,
}

impl Watch<'_> {
    /// Report that the object has reached a stage; see
    /// [`SliceMonitor::reach`].
    fn reach(&self, stage: Stage) -> Result<()> {
        let within = STAGE_STARTS
            .get(usize::from(stage.index()))
            .copied()
            .unwrap_or(1.0);
        self.monitor.reach(stage, self.start + self.share * within)
    }
}

/// Slice every object in the model, then add brims and the skirt.
///
/// # Arguments
///
/// * `model` - The objects, placed on the bed, and their settings.
/// * `options` - Layer heights that override the settings'.
/// * `monitor` - Receives progress, and stops the slice when cancelled.
///
/// # Returns
///
/// Every object's layers and paths, and the skirt.
///
/// # Errors
///
/// Returns an error for invalid layer heights, geometry outside the
/// supported coordinate range, or an unknown brim type, and
/// [`SliceError::Cancelled`] once the monitor is cancelled.
pub fn slice_model(
    model: &Model,
    options: &SliceOptions,
    monitor: &SliceMonitor,
) -> Result<SlicedPlate> {
    // Objects take time roughly in proportion to their triangles.
    #[allow(clippy::cast_precision_loss)]
    let weights: Vec<f32> = model
        .objects
        .iter()
        .map(|object| {
            object
                .parts
                .iter()
                .map(|part| part.mesh.triangle_count())
                .sum::<usize>() as f32
        })
        .collect();
    let total = weights.iter().sum::<f32>().max(1.0);
    let mut start = 0.0;
    let mut objects = Vec::with_capacity(model.objects.len());
    for (object, weight) in model.objects.iter().zip(&weights) {
        let share = SLICING_SHARE * weight / total;
        let watch = Watch {
            monitor,
            start,
            share,
        };
        objects.push(slice_object(model, object, options, &watch)?);
        start += share;
    }
    add_brims(&mut objects)?;
    let skirt = skirt(&model.settings, &objects)?;
    Ok(SlicedPlate { objects, skirt })
}

/// Slice one object: its layers, surfaces, walls, infill and supports.
fn slice_object(
    model: &Model,
    object: &ModelObject,
    options: &SliceOptions,
    watch: &Watch,
) -> Result<ObjectSlices> {
    watch.reach(Stage::Layers)?;
    let object_settings = object.region_settings(&model.settings, &[]);
    let raft = raft_plan(&object_settings, options)?;
    let mut layers = plan_layers(object, &object_settings, options, raft.is_some())?;
    let resolution =
        Coord::from_mm(number(&object_settings, "resolution").unwrap_or(DEFAULT_RESOLUTION))?;
    let sliced =
        slice_object_regions(object, &layers, resolution).map_err(|source| SliceError::Object {
            name: object.name.clone(),
            source: Box::new(source.into()),
        })?;
    let volumes = support_volumes(object, &object_settings, &layers, resolution)?;
    // Sliced where the object is; printed on top of the raft.
    if let Some(plan) = &raft {
        let lift = plan.layers.last().map_or(0, |layer| layer.top.units()) + plan.contact.units();
        for layer in &mut layers {
            layer.bottom = Coord::from_units(layer.bottom.units() + lift);
            layer.top = Coord::from_units(layer.top.units() + lift);
        }
    }
    // Only an object's first layer off a raft is printed on the bed.
    let on_bed = |index: usize| index == 0 && raft.is_none();
    let region_settings: Vec<Settings> = sliced
        .regions()
        .iter()
        .map(|parts| object.region_settings(&model.settings, parts))
        .collect();
    let shells = region_settings
        .iter()
        .map(shell_settings)
        .collect::<Result<Vec<_>>>()?;
    let overhang_angle = max_overhang_angle(&object_settings);
    watch.reach(Stage::Surfaces)?;
    let surfaces = classify_regions(&layers, &sliced, &shells, overhang_angle)?;
    let region_labels = sliced
        .regions()
        .iter()
        .map(|parts| region_label(object, parts))
        .collect();
    watch.reach(Stage::Paths)?;
    // Walls follow the outline of each filament's area, so they use the
    // object's settings; modifiers do not change them.
    let wall_settings = layers
        .iter()
        .enumerate()
        .map(|(index, layer)| wall_settings(&object_settings, layer, on_bed(index)))
        .collect::<Result<Vec<_>>>()?;
    let fills = layers
        .iter()
        .enumerate()
        .map(|(index, layer)| {
            region_settings
                .iter()
                .map(|settings| surface_fill(settings, layer, on_bed(index)))
                .collect::<Result<Vec<_>>>()
        })
        .collect::<Result<Vec<_>>>()?;
    let region_filaments: Vec<usize> = region_settings
        .iter()
        .map(|settings| filament_of(settings, &object_settings))
        .collect();
    let pieces = filament_pieces(
        &PieceInputs {
            settings: &object_settings,
            layers: &layers,
            wall_settings: &wall_settings,
            surfaces: &surfaces,
            fills: &fills,
        },
        &sliced,
        &region_filaments,
    )?;
    watch.reach(Stage::Supports)?;
    let supports = object_supports(
        &object_settings,
        &layers,
        sliced.outline(),
        on_bed,
        &volumes,
    )?;
    let notes = object_notes(
        &region_settings,
        &object_settings,
        pieces.len(),
        raft.is_some(),
    )?;
    let raft = match raft {
        Some(plan) => build_raft(plan, &object_settings, sliced.outline(), &supports)?,
        None => Vec::new(),
    };
    Ok(ObjectSlices {
        name: object.name.clone(),
        layers,
        sliced,
        region_labels,
        surfaces,
        pieces,
        supports,
        brim: Brim::default(),
        raft,
        settings: object_settings,
        notes,
    })
}

/// The settings of an object that could not be followed exactly, each
/// once, in order.
///
/// `regions` are its setting regions' settings, `settings` its own,
/// `filaments` how many filaments it prints in and `raft` whether it
/// stands on a raft.
fn object_notes(
    regions: &[Settings],
    settings: &Settings,
    filaments: usize,
    raft: bool,
) -> Result<Vec<String>> {
    let mut notes: Vec<String> = regions.iter().flat_map(unsupported_patterns).collect();
    notes.extend(support_notes(settings));
    notes.extend(filament_notes(settings, filaments));
    if raft && brim_settings(settings)?.kind != BrimType::None {
        notes.push("objects on a raft get no brim".to_owned());
    }
    notes.sort_unstable();
    notes.dedup();
    Ok(notes)
}

/// Supports for one object when its settings ask for them, with the
/// support line's flow on each layer; `on_bed` tells which layer is on the
/// bed.
fn object_supports(
    settings: &Settings,
    layers: &[Layer],
    outline: &[Vec<ExPolygon>],
    on_bed: impl Fn(usize) -> bool,
    volumes: &SupportVolumes,
) -> Result<Vec<SupportLayer>> {
    let Some(support) = support_settings(settings)? else {
        return Ok(Vec::new());
    };
    let flows = layers
        .iter()
        .enumerate()
        .map(|(index, layer)| {
            let width = line_width(settings, "support_line_width", on_bed(index))?;
            Ok(Flow::new(width, layer.height())?)
        })
        .collect::<Result<Vec<_>>>()?;
    Ok(generate_supports(
        layers, outline, &support, &flows, volumes,
    )?)
}

/// An object's support blockers and enforcers, sliced on its layers, when
/// supports are on and it has any.
fn support_volumes(
    object: &ModelObject,
    settings: &Settings,
    layers: &[Layer],
    resolution: Coord,
) -> Result<SupportVolumes> {
    if !supports_wanted(settings) {
        return Ok(SupportVolumes::default());
    }
    let slice = |kind| -> Result<Vec<Vec<ExPolygon>>> {
        if object.parts.iter().any(|part| part.kind == kind) {
            Ok(slice_parts(object, layers, kind, resolution)?)
        } else {
            Ok(Vec::new())
        }
    };
    Ok(SupportVolumes {
        blockers: slice(PartKind::SupportBlocker)?,
        enforcers: slice(PartKind::SupportEnforcer)?,
    })
}

/// The raft under one object, carrying its first layer and the supports
/// on it.
fn build_raft(
    plan: RaftPlan,
    settings: &Settings,
    outline: &[Vec<ExPolygon>],
    supports: &[SupportLayer],
) -> Result<Vec<(Layer, SupportLayer)>> {
    let footprint: Vec<ExPolygon> = outline
        .first()
        .into_iter()
        .flatten()
        .chain(
            supports
                .first()
                .into_iter()
                .flat_map(|layer| layer.base.iter().chain(&layer.interface)),
        )
        .cloned()
        .collect();
    let flows = plan
        .layers
        .iter()
        .enumerate()
        .map(|(index, layer)| plain_flow(settings, layer, index == 0))
        .collect::<Result<Vec<_>>>()?;
    let raft = generate_raft(&footprint, &plan.settings, &flows);
    Ok(plan.layers.into_iter().zip(raft).collect())
}

/// The flow of a plain line on one layer of an object: `line_width`, or
/// `initial_layer_line_width` on the first layer.
fn plain_flow(settings: &Settings, layer: &Layer, first_layer: bool) -> Result<Flow> {
    Ok(Flow::new(
        line_width(settings, "line_width", first_layer)?,
        layer.height(),
    )?)
}

/// A brim from `brim_type`, `brim_width`, `brim_object_gap`,
/// `brim_ears_max_angle` and `brim_ears_detection_length`. Creality's
/// `auto_brim` gives none here; [`add_brims`] adds one where an object
/// needs it.
fn brim_settings(settings: &Settings) -> Result<BrimSettings> {
    let defaults = BrimSettings::default();
    let length = |key, default: Coord| -> Result<Coord> {
        Ok(number(settings, key)
            .map(Coord::from_mm)
            .transpose()?
            .unwrap_or(default))
    };
    let kind = match settings.first("brim_type").map(str::trim) {
        None | Some("auto_brim") => BrimType::None,
        Some(name) => name.parse()?,
    };
    // A brim of no width, as `auto_brim` projects save, takes the default.
    let width = length("brim_width", Coord::default())?;
    Ok(BrimSettings {
        kind,
        width: if width.units() > 0 {
            width
        } else {
            Coord::from_mm(DEFAULT_BRIM_WIDTH)?
        },
        object_gap: length("brim_object_gap", defaults.object_gap)?,
        ear_max_angle_deg: number(settings, "brim_ears_max_angle")
            .unwrap_or(defaults.ear_max_angle_deg),
        ear_detection_length: length("brim_ears_detection_length", defaults.ear_detection_length)?,
    })
}

/// Whether `brim_type` is `auto_brim`.
fn auto_brim(settings: &Settings) -> bool {
    settings.first("brim_type").map(str::trim) == Some("auto_brim")
}

/// Whether an object standing on `footprint` could tip or lift: it stands
/// taller than [`AUTO_BRIM_SLENDERNESS`] times its footprint's typical
/// width. That width is four times the area over the outline's length
/// (the hydraulic diameter): a circle's diameter, a square's side, and
/// about twice the thickness of a long thin wall.
fn needs_brim(footprint: &[ExPolygon], height: Coord) -> bool {
    let area: f64 = footprint.iter().map(ExPolygon::area_mm2).sum();
    let outline: f64 = footprint
        .iter()
        .flat_map(|region| std::iter::once(&region.contour).chain(&region.holes))
        .map(Polygon::length_mm)
        .sum();
    // No footprint (an object on a raft) needs no brim.
    outline > 0.0 && height.to_mm() > AUTO_BRIM_SLENDERNESS * 4.0 * area / outline
}

/// Give every object its brim, each kept clear of the other objects. An
/// `auto_brim` object gets an outer brim where [`needs_brim`] says so.
fn add_brims(objects: &mut [ObjectSlices]) -> Result<()> {
    // Objects on a raft have no first layer on the bed to hold down.
    let footprints: Vec<Vec<ExPolygon>> = objects
        .iter()
        .map(|object| match object.raft.as_slice() {
            [] => object.sliced.outline().first().cloned().unwrap_or_default(),
            _ => Vec::new(),
        })
        .collect();
    let settings = objects
        .iter()
        .zip(&footprints)
        .map(|(object, footprint)| {
            let mut brim = brim_settings(&object.settings)?;
            let height = match (object.layers.first(), object.layers.last()) {
                (Some(first), Some(last)) => {
                    Coord::from_units(last.top.units() - first.bottom.units())
                }
                _ => Coord::default(),
            };
            if auto_brim(&object.settings) && needs_brim(footprint, height) {
                brim.kind = BrimType::Outer;
            }
            Ok(brim)
        })
        .collect::<Result<Vec<_>>>()?;
    let first_layer = Layer {
        bottom: Coord::default(),
        top: Coord::from_mm(DEFAULT_LAYER_HEIGHT)?,
    };
    let flows = objects
        .iter()
        .map(|object| {
            let layer = object.layers.first().unwrap_or(&first_layer);
            plain_flow(&object.settings, layer, true)
        })
        .collect::<Result<Vec<_>>>()?;
    for (object, brim) in objects
        .iter_mut()
        .zip(plate_brims(&footprints, &settings, &flows))
    {
        object.brim = brim;
    }
    Ok(())
}

/// The skirt from `skirt_loops`, `skirt_distance`, `skirt_height` (in
/// layers) and `skirt_type`: round all the objects together (`combined`)
/// or each on its own (`perobject`). It goes round each object's first
/// layer, brim and first support layer, on the layers of the tallest
/// object.
fn skirt(
    settings: &Settings,
    objects: &[ObjectSlices],
) -> Result<Vec<(Layer, Vec<ExtrusionPath>)>> {
    let loops: usize = number(settings, "skirt_loops").unwrap_or(0);
    // The plate's layers: the tallest object's, raft and all.
    let Some(tallest) = objects
        .iter()
        .map(|object| {
            object
                .raft
                .iter()
                .map(|(layer, _)| layer)
                .chain(&object.layers)
                .copied()
                .collect::<Vec<Layer>>()
        })
        .max_by_key(Vec::len)
    else {
        return Ok(Vec::new());
    };
    if loops == 0 {
        return Ok(Vec::new());
    }
    let distance =
        Coord::from_mm(number(settings, "skirt_distance").unwrap_or(DEFAULT_SKIRT_DISTANCE))?;
    let height: usize = number(settings, "skirt_height").unwrap_or(1);
    let footprint = |object: &ObjectSlices| -> Vec<ExPolygon> {
        if let Some((_, raft)) = object.raft.first() {
            return raft.base.clone();
        }
        let support = object.supports.first();
        object
            .sliced
            .outline()
            .first()
            .into_iter()
            .flatten()
            .chain(&object.brim.area)
            .chain(
                support
                    .into_iter()
                    .flat_map(|layer| layer.base.iter().chain(&layer.interface)),
            )
            .cloned()
            .collect()
    };
    let groups: Vec<Vec<ExPolygon>> = match settings.first("skirt_type").map(str::trim) {
        Some("perobject") => objects.iter().map(footprint).collect(),
        _ => vec![objects.iter().flat_map(footprint).collect()],
    };
    tallest
        .into_iter()
        .take(height.max(1))
        .enumerate()
        .map(|(index, layer)| {
            let flow = plain_flow(settings, &layer, index == 0)?;
            let paths = groups
                .iter()
                .flat_map(|group| skirt_loops(group, loops, distance, flow))
                .collect();
            Ok((layer, paths))
        })
        .collect()
}

/// Name a setting region by the parts whose settings apply and the keys
/// they set, such as `Modifier 1 (sparse_infill_density)`.
fn region_label(object: &ModelObject, parts: &[usize]) -> String {
    if parts.is_empty() {
        return "object settings".to_owned();
    }
    let parts: Vec<_> = parts
        .iter()
        .filter_map(|&index| object.parts.get(index))
        .collect();
    let names: Vec<&str> = parts.iter().map(|part| part.name.as_str()).collect();
    let mut keys: Vec<&str> = parts
        .iter()
        .flat_map(|part| part.settings.iter().map(|(key, _)| key))
        .collect();
    keys.sort_unstable();
    keys.dedup();
    format!("{} ({})", names.join(" + "), keys.join(", "))
}

/// Parse a setting as a number, ignoring it if it is not one.
fn number<T: std::str::FromStr>(settings: &Settings, key: &str) -> Option<T> {
    settings
        .first(key)
        .and_then(|value| value.trim().parse::<T>().ok())
}

/// What every filament's walls and infill are built from.
struct PieceInputs<'a> {
    /// The object's settings, for walls, seams and fuzzy skin.
    settings: &'a Settings,
    /// The object's layers.
    layers: &'a [Layer],
    /// The walls' settings on each layer.
    wall_settings: &'a [WallSettings],
    /// The surfaces of each region on each layer, `[layer][region]`.
    surfaces: &'a [Vec<LayerSurfaces>],
    /// The infill settings of each region on each layer.
    fills: &'a [Vec<SurfaceFill>],
}

/// Walls and infill for each filament the regions use, in filament
/// order: round the whole outline when there is one, else round the
/// regions of each filament merged.
fn filament_pieces(
    inputs: &PieceInputs,
    sliced: &SlicedObject,
    region_filaments: &[usize],
) -> Result<Vec<FilamentPiece>> {
    let seams = seam_settings(inputs.settings)?;
    let fuzzy = fuzzy_settings(inputs.settings)?;
    let heights: Vec<Coord> = inputs.layers.iter().map(|layer| layer.top).collect();
    let piece = |filament: usize, outline: &[Vec<ExPolygon>]| {
        let mut walls = generate_layer_walls(outline, inputs.wall_settings);
        if gap_fill_exposed_only(inputs.settings) {
            keep_exposed_gap_fill(&mut walls, inputs.surfaces);
        }
        place_layer_seams(&mut walls, &seams);
        apply_fuzzy_skin(&mut walls, &heights, &fuzzy);
        let infill = generate_layer_infill(&walls, inputs.surfaces, inputs.fills, inputs.layers);
        FilamentPiece {
            filament,
            walls,
            infill,
        }
    };
    let mut filaments = region_filaments.to_vec();
    filaments.sort_unstable();
    filaments.dedup();
    Ok(match filaments.as_slice() {
        [filament] => vec![piece(*filament, sliced.outline())],
        _ => filaments
            .iter()
            .map(|&filament| {
                let outline = sliced.merged_areas(|region| region_filaments[region] == filament);
                piece(filament, &outline)
            })
            .collect(),
    })
}

/// The filament a region prints with, from 0: its `extruder` (counted
/// from 1), or where that is 0 or missing, the object's, else the first.
fn filament_of(region: &Settings, object: &Settings) -> usize {
    let extruder = |settings| number::<usize>(settings, "extruder").filter(|&value| value > 0);
    extruder(region)
        .or_else(|| extruder(object))
        .map_or(0, |value| value - 1)
}

/// Notes on filament settings: without a prime tower changing filament
/// purges nothing, and support prints with whichever filament is loaded.
fn filament_notes(settings: &Settings, filament_count: usize) -> Vec<String> {
    let mut notes = Vec::new();
    let tower = number::<u8>(settings, "enable_prime_tower").is_some_and(|on| on != 0);
    if filament_count > 1 && !tower {
        notes.push(
            "filament changes purge nothing without enable_prime_tower; the change G-code must \
             purge"
                .to_owned(),
        );
    }
    if tower && filament_count > 1 {
        for key in ["flush_into_skeleton", "flush_into_solid_skeleton"] {
            if number::<u8>(settings, key).is_some_and(|on| on != 0) {
                notes.push(format!(
                    "{key} is not supported yet; nothing is flushed there"
                ));
            }
        }
    }
    if tower
        && number::<f64>(settings, "wipe_tower_rotation_angle").is_some_and(|angle| angle != 0.0)
    {
        notes.push(
            "wipe_tower_rotation_angle is not supported yet; the prime tower stands square"
                .to_owned(),
        );
    }
    for key in ["support_filament", "support_interface_filament"] {
        if number::<usize>(settings, key).is_some_and(|filament| filament > 0) {
            notes.push(format!(
                "{key} is not supported yet; support prints with the filament loaded"
            ));
        }
    }
    notes
}

/// Shell sizes from the settings, else Creality's defaults.
fn shell_settings(settings: &Settings) -> Result<ShellSettings> {
    Ok(ShellSettings {
        top_layers: number(settings, "top_shell_layers").unwrap_or(DEFAULT_TOP_SHELL_LAYERS),
        top_thickness: Coord::from_mm(
            number(settings, "top_shell_thickness").unwrap_or(DEFAULT_TOP_SHELL_THICKNESS),
        )?,
        bottom_layers: number(settings, "bottom_shell_layers")
            .unwrap_or(DEFAULT_BOTTOM_SHELL_LAYERS),
        bottom_thickness: Coord::from_mm(
            number(settings, "bottom_shell_thickness").unwrap_or(DEFAULT_BOTTOM_SHELL_THICKNESS),
        )?,
    })
}

/// Line width of a feature, such as `outer_wall_line_width`: on the first
/// layer `initial_layer_line_width`, then the feature's own setting, then
/// `line_width`, then the default. Widths are in mm, or a percentage of
/// the nozzle diameter; zero means "not set".
fn line_width(settings: &Settings, key: &str, first_layer: bool) -> Result<Coord> {
    let width_of = |key: &str| width_setting(settings, key).filter(|&width| width > 0.0);
    let width = first_layer
        .then(|| width_of("initial_layer_line_width"))
        .flatten()
        .or_else(|| width_of(key))
        .or_else(|| width_of("line_width"))
        .unwrap_or(DEFAULT_LINE_WIDTH);
    Ok(Coord::from_mm(width)?)
}

/// A width setting in mm, given in mm or as a percentage of the nozzle
/// diameter.
fn width_setting(settings: &Settings, key: &str) -> Option<f64> {
    let value = settings.first(key)?.trim();
    match value.strip_suffix('%') {
        Some(percent) => {
            let nozzle = number(settings, "nozzle_diameter").unwrap_or(DEFAULT_NOZZLE_DIAMETER);
            Some(percent.trim().parse::<f64>().ok()? * nozzle / 100.0)
        }
        None => value.parse().ok(),
    }
}

/// What classic walls print where they do not fit; Arachne walls, the
/// project default, use only the narrowest width.
fn thin_settings(settings: &Settings) -> Result<ThinSettings> {
    let detect = number::<u8>(settings, "detect_thin_wall").is_some_and(|value| value != 0);
    let min_width = width_setting(settings, "min_feature_size").unwrap_or_else(|| {
        DEFAULT_MIN_FEATURE_SIZE
            * number(settings, "nozzle_diameter").unwrap_or(DEFAULT_NOZZLE_DIAMETER)
    });
    Ok(ThinSettings {
        thin_walls: detect,
        gap_fill: settings
            .first("gap_fill_target")
            .is_none_or(|target| target.trim() != "nowhere"),
        min_width: Coord::from_mm(min_width)?,
        min_gap_length: Coord::from_mm(number(settings, "filter_out_gap_fill").unwrap_or(0.0))?,
    })
}

/// Whether `gap_fill_target` is `topbottom`: gaps are filled only in
/// exposed surfaces.
fn gap_fill_exposed_only(settings: &Settings) -> bool {
    settings.first("gap_fill_target").map(str::trim) == Some("topbottom")
}

/// How walls are laid out: Arachne, the project default, unless the
/// project asks for classic walls.
fn wall_generator(settings: &Settings) -> WallGenerator {
    match settings.first("wall_generator").map(str::trim) {
        Some("classic") => WallGenerator::Classic,
        _ => WallGenerator::Arachne,
    }
}

/// Wall count and flows for one layer.
fn wall_settings(settings: &Settings, layer: &Layer, first_layer: bool) -> Result<WallSettings> {
    let flow = |key| -> Result<Flow> {
        Ok(Flow::new(
            line_width(settings, key, first_layer)?,
            layer.height(),
        )?)
    };
    Ok(WallSettings {
        generator: wall_generator(settings),
        loops: number(settings, "wall_loops").unwrap_or(DEFAULT_WALL_LOOPS),
        outer: flow("outer_wall_line_width")?,
        inner: flow("inner_wall_line_width")?,
        thin: thin_settings(settings)?,
    })
}

/// Parse a percentage setting such as `15%` as a fraction (0.15). A bare
/// number counts as a percentage too.
fn fraction(settings: &Settings, key: &str) -> Option<f64> {
    let value = settings.first(key)?.trim();
    let percent = value.strip_suffix('%').unwrap_or(value).trim();
    percent.parse::<f64>().ok().map(|percent| percent / 100.0)
}

/// A pattern this slicer can draw, by name, and whether its lines turn on
/// alternate layers. `alignedrectilinear` is rectilinear without turning.
fn known_pattern(name: &str) -> Option<(InfillPattern, bool)> {
    match name.trim() {
        "alignedrectilinear" => Some((InfillPattern::Rectilinear, false)),
        other => other.parse().ok().map(|pattern| (pattern, true)),
    }
}

/// The pattern a setting names, else `default`. Patterns not supported
/// yet fall back to rectilinear; [`unsupported_patterns`] reports them.
fn fill_pattern(settings: &Settings, key: &str, default: InfillPattern) -> (InfillPattern, bool) {
    settings.first(key).map_or((default, true), |name| {
        known_pattern(name).unwrap_or((InfillPattern::Rectilinear, true))
    })
}

/// A note for each pattern setting that names a pattern not supported yet.
fn unsupported_patterns(settings: &Settings) -> Vec<String> {
    PATTERN_KEYS
        .iter()
        .filter_map(|&key| {
            let name = settings.first(key)?;
            known_pattern(name)
                .is_none()
                .then(|| format!("{key} {name:?} is not supported yet; using rectilinear"))
        })
        .collect()
}

/// Infill settings of every surface kind for one layer of one region.
fn surface_fill(settings: &Settings, layer: &Layer, first_layer: bool) -> Result<SurfaceFill> {
    let flow = |key| -> Result<Flow> {
        Ok(Flow::new(
            line_width(settings, key, first_layer)?,
            layer.height(),
        )?)
    };
    let angle = |key| number(settings, key).unwrap_or(DEFAULT_INFILL_ANGLE);
    // Solid lines turn on alternate layers unless this says not to.
    let rotate_solid =
        number::<u8>(settings, "rotate_solid_infill_direction").is_none_or(|value| value != 0);
    let solid = |pattern_key, width_key| -> Result<InfillSettings> {
        let (pattern, alternate) = fill_pattern(settings, pattern_key, InfillPattern::Monotonic);
        Ok(InfillSettings {
            pattern,
            density: 1.0,
            angle_deg: angle("solid_infill_direction"),
            alternate: alternate && rotate_solid,
            flow: flow(width_key)?,
            wall_overlap: fraction(settings, "top_bottom_infill_wall_overlap")
                .unwrap_or(DEFAULT_SOLID_WALL_OVERLAP),
        })
    };
    let (pattern, alternate) = fill_pattern(
        settings,
        "sparse_infill_pattern",
        InfillPattern::Rectilinear,
    );
    let internal_solid = solid(
        "internal_solid_infill_pattern",
        "internal_solid_infill_line_width",
    )?;
    Ok(SurfaceFill {
        sparse: InfillSettings {
            pattern,
            density: fraction(settings, "sparse_infill_density").unwrap_or(DEFAULT_SPARSE_DENSITY),
            angle_deg: angle("infill_direction"),
            alternate,
            flow: flow("sparse_infill_line_width")?,
            wall_overlap: fraction(settings, "infill_wall_overlap")
                .unwrap_or(DEFAULT_SPARSE_WALL_OVERLAP),
        },
        internal_solid,
        bridge: bridge_fill(settings, internal_solid)?,
        bottom: solid("bottom_surface_pattern", "internal_solid_infill_line_width")?,
        top: solid("top_surface_pattern", "top_surface_line_width")?,
        ironing: ironing_settings(settings)?,
    })
}

/// Bridges like internal solid infill but in one direction: `bridge_angle`
/// if set, else aimed across each gap; `bridge_density` and `bridge_flow`
/// apply. With `thick_bridges` on, each line is a round strand as wide as
/// the nozzle, laid beside the next.
fn bridge_fill(settings: &Settings, internal_solid: InfillSettings) -> Result<BridgeFill> {
    let like = BridgeFill::like(internal_solid);
    let angle: f64 = number(settings, "bridge_angle").unwrap_or(0.0);
    let aim = angle == 0.0;
    let flow = if number::<u8>(settings, "thick_bridges").is_some_and(|value| value != 0) {
        let nozzle = number(settings, "nozzle_diameter").unwrap_or(DEFAULT_NOZZLE_DIAMETER);
        Flow::round(Coord::from_mm(nozzle)?)?
    } else {
        like.settings.flow
    };
    Ok(BridgeFill {
        settings: InfillSettings {
            density: fraction(settings, "bridge_density").unwrap_or(1.0),
            angle_deg: if aim { internal_solid.angle_deg } else { angle },
            flow,
            ..like.settings
        },
        aim,
        flow_ratio: number(settings, "bridge_flow").unwrap_or(1.0),
    })
}

/// Ironing from `ironing_type`, `ironing_pattern`, `ironing_flow`,
/// `ironing_spacing` and `ironing_angle` (negative: follow the surface).
fn ironing_settings(settings: &Settings) -> Result<IroningSettings> {
    let kind = settings
        .first("ironing_type")
        .map(str::parse)
        .transpose()?
        .unwrap_or_default();
    let (pattern, _) = fill_pattern(settings, "ironing_pattern", InfillPattern::Rectilinear);
    let angle: f64 = number(settings, "ironing_angle").unwrap_or(-1.0);
    Ok(IroningSettings {
        kind,
        pattern,
        flow_ratio: fraction(settings, "ironing_flow").unwrap_or(DEFAULT_IRONING_FLOW),
        spacing: Coord::from_mm(
            number(settings, "ironing_spacing").unwrap_or(DEFAULT_IRONING_SPACING),
        )?,
        angle_deg: (angle >= 0.0).then_some(angle),
    })
}

/// Seam placement from `seam_position` (aligned when not set) and
/// `staggered_inner_seams`.
fn seam_settings(settings: &Settings) -> Result<SeamSettings> {
    let position = settings
        .first("seam_position")
        .map(str::parse)
        // `transpose` turns `Option<Result<T>>` into `Result<Option<T>>`,
        // so `?` can report a bad name while a missing one stays `None`.
        .transpose()?
        .unwrap_or_default();
    Ok(SeamSettings {
        position,
        staggered_inner: number::<u8>(settings, "staggered_inner_seams")
            .is_some_and(|value| value != 0),
    })
}

/// Fuzzy skin from the project's settings, off unless `fuzzy_skin` names
/// the walls to jitter.
fn fuzzy_settings(settings: &Settings) -> Result<FuzzySkinSettings> {
    // A named option, or the default when the setting is absent.
    fn option<T: std::str::FromStr<Err = PathError> + Default>(
        settings: &Settings,
        key: &str,
    ) -> Result<T> {
        Ok(settings
            .first(key)
            .map(str::parse)
            .transpose()?
            .unwrap_or_default())
    }
    let defaults = FuzzySkinSettings::default();
    let length = |key, default: Coord| -> Result<Coord> {
        Ok(number(settings, key)
            .map(Coord::from_mm)
            .transpose()?
            .unwrap_or(default))
    };
    Ok(FuzzySkinSettings {
        walls: option(settings, "fuzzy_skin")?,
        mode: option(settings, "fuzzy_skin_mode")?,
        noise: option(settings, "fuzzy_skin_noise_type")?,
        thickness: length("fuzzy_skin_thickness", defaults.thickness)?,
        point_distance: length("fuzzy_skin_point_distance", defaults.point_distance)?,
        first_layer: number::<u8>(settings, "fuzzy_skin_first_layer")
            .is_some_and(|value| value != 0),
        scale: number(settings, "fuzzy_skin_scale").unwrap_or(defaults.scale),
        octaves: number(settings, "fuzzy_skin_octaves").unwrap_or(defaults.octaves),
        persistence: number(settings, "fuzzy_skin_persistence").unwrap_or(defaults.persistence),
    })
}

/// Steepest overhang, in degrees from vertical, printed without support:
/// the complement of `support_threshold_angle`, which counts from
/// horizontal. Zero, like an absent setting, means Creality's default.
fn max_overhang_angle(settings: &Settings) -> f64 {
    let threshold = number(settings, "support_threshold_angle")
        .filter(|&angle: &f64| angle != 0.0)
        .unwrap_or(DEFAULT_SUPPORT_THRESHOLD_ANGLE);
    90.0 - threshold
}

/// Whether `enable_support` is on. With a manual `support_type` only
/// support enforcers place supports.
fn supports_wanted(settings: &Settings) -> bool {
    number::<u8>(settings, "enable_support").is_some_and(|value| value != 0)
}

/// A support pattern this slicer can draw, by name, and whether its lines
/// turn on alternate layers; `None` for patterns not supported yet.
fn support_pattern(name: &str) -> Option<(InfillPattern, bool)> {
    match name.trim() {
        "default" | "auto" | "rectilinear" => Some((InfillPattern::Rectilinear, false)),
        "rectilinear-grid" | "grid" => Some((InfillPattern::Grid, false)),
        "rectilinear_interlaced" => Some((InfillPattern::Rectilinear, true)),
        "honeycomb" => Some((InfillPattern::Honeycomb, false)),
        "concentric" => Some((InfillPattern::Concentric, false)),
        _ => None,
    }
}

/// Supports from the project's settings, or `None` when they are off.
fn support_settings(settings: &Settings) -> Result<Option<SupportSettings>> {
    supports_wanted(settings)
        .then(|| support_config(settings))
        .transpose()
}

/// Every support setting, whether supports are on or not: rafts use the
/// lines. The interface lines cross the base lines. A `support_type` of
/// `tree(auto)` or `tree(manual)` grows branches, from the
/// `tree_support_*` settings.
fn support_config(settings: &Settings) -> Result<SupportSettings> {
    let defaults = SupportSettings::default();
    let length = |key, default: Coord| -> Result<Coord> {
        Ok(number(settings, key)
            .map(Coord::from_mm)
            .transpose()?
            .unwrap_or(default))
    };
    let fill = |pattern_key, spacing_key, angle_deg, default: SupportFill| -> Result<SupportFill> {
        let (pattern, alternate) = settings
            .first(pattern_key)
            .and_then(support_pattern)
            .unwrap_or((default.pattern, default.alternate));
        Ok(SupportFill {
            pattern,
            spacing: length(spacing_key, default.spacing)?,
            angle_deg,
            alternate,
        })
    };
    let angle: f64 = number(settings, "support_angle").unwrap_or(defaults.base.angle_deg);
    let top_interface_layers =
        number(settings, "support_interface_top_layers").unwrap_or(defaults.top_interface_layers);
    // A negative count means "as many as on top".
    let bottom_interface_layers = number::<i64>(settings, "support_interface_bottom_layers")
        .map_or(defaults.bottom_interface_layers, |count| {
            usize::try_from(count).unwrap_or(top_interface_layers)
        });
    let kind = settings.first("support_type").map_or("", str::trim);
    let style = if kind.starts_with("tree") {
        let tree = TreeSettings::default();
        SupportStyle::Tree(TreeSettings {
            branch_angle_deg: number(settings, "tree_support_branch_angle")
                .unwrap_or(tree.branch_angle_deg),
            branch_distance: length("tree_support_branch_distance", tree.branch_distance)?,
            tip_diameter: length("tree_support_tip_diameter", tree.tip_diameter)?,
            diameter_angle_deg: number(settings, "tree_support_branch_diameter_angle")
                .unwrap_or(tree.diameter_angle_deg),
        })
    } else {
        SupportStyle::Normal
    };
    Ok(SupportSettings {
        style,
        automatic: !kind.ends_with("(manual)"),
        max_overhang_angle_deg: max_overhang_angle(settings),
        top_z_distance: length("support_top_z_distance", defaults.top_z_distance)?,
        bottom_z_distance: length("support_bottom_z_distance", defaults.bottom_z_distance)?,
        xy_distance: length("support_object_xy_distance", defaults.xy_distance)?,
        expansion: length("support_expansion", defaults.expansion)?,
        on_build_plate_only: number::<u8>(settings, "support_on_build_plate_only")
            .is_some_and(|value| value != 0),
        top_interface_layers,
        bottom_interface_layers,
        base: fill(
            "support_base_pattern",
            "support_base_pattern_spacing",
            angle,
            defaults.base,
        )?,
        interface: fill(
            "support_interface_pattern",
            "support_interface_spacing",
            angle + 90.0,
            defaults.interface,
        )?,
    })
}

/// A note for each support setting not followed exactly, when supports are
/// on.
fn support_notes(settings: &Settings) -> Vec<String> {
    if number::<u8>(settings, "enable_support").is_none_or(|value| value == 0) {
        return Vec::new();
    }
    ["support_base_pattern", "support_interface_pattern"]
        .into_iter()
        .filter_map(|key| {
            let name = settings
                .first(key)
                .filter(|name| support_pattern(name).is_none())?;
            Some(format!(
                "{key} {:?} is not supported yet; using rectilinear",
                name.trim()
            ))
        })
        .collect()
}

/// A raft's layers, the gap between it and the object, and its lines.
struct RaftPlan {
    layers: Vec<Layer>,
    contact: Coord,
    settings: RaftSettings,
}

/// The raft from `raft_layers` (none when zero), `raft_contact_distance`,
/// `raft_expansion`, `raft_first_layer_expansion` and
/// `raft_first_layer_density`. Its lines are the supports': the base lines
/// crossing on alternate layers, then as many interface layers as
/// supports have on top. Its first layer has the first layer height, the
/// rest the layer height.
fn raft_plan(settings: &Settings, options: &SliceOptions) -> Result<Option<RaftPlan>> {
    let count: usize = number(settings, "raft_layers").unwrap_or(0);
    if count == 0 {
        return Ok(None);
    }
    let (layer_height, first_layer_height) = layer_heights(settings, options);
    let (layer_height, first_layer_height) = (
        Coord::from_mm(layer_height)?,
        Coord::from_mm(first_layer_height)?,
    );
    let mut layers: Vec<Layer> = Vec::with_capacity(count);
    for index in 0..count {
        let bottom = layers.last().map_or(Coord::default(), |layer| layer.top);
        let height = if index == 0 {
            first_layer_height
        } else {
            layer_height
        };
        layers.push(Layer {
            bottom,
            top: Coord::from_units(bottom.units() + height.units()),
        });
    }
    let length = |key, default| -> Result<Coord> {
        Ok(Coord::from_mm(number(settings, key).unwrap_or(default))?)
    };
    let support = support_config(settings)?;
    Ok(Some(RaftPlan {
        layers,
        contact: length("raft_contact_distance", DEFAULT_RAFT_CONTACT_DISTANCE)?,
        settings: RaftSettings {
            expansion: length("raft_expansion", DEFAULT_RAFT_EXPANSION)?,
            first_layer_expansion: length(
                "raft_first_layer_expansion",
                DEFAULT_RAFT_FIRST_LAYER_EXPANSION,
            )?,
            first_layer_density: fraction(settings, "raft_first_layer_density")
                .unwrap_or(DEFAULT_RAFT_FIRST_LAYER_DENSITY),
            interface_layers: support.top_interface_layers,
            base: SupportFill {
                alternate: true,
                ..support.base
            },
            interface: support.interface,
        },
    }))
}

/// Layer height and first layer height in mm: from the command line, then
/// the object's settings (over the project's), then the defaults.
fn layer_heights(settings: &Settings, options: &SliceOptions) -> (f64, f64) {
    let layer_height = options
        .layer_height
        .or_else(|| number(settings, "layer_height"))
        .unwrap_or(DEFAULT_LAYER_HEIGHT);
    let first_layer_height = options
        .first_layer_height
        .or_else(|| number(settings, "initial_layer_print_height"))
        .unwrap_or(layer_height);
    (layer_height, first_layer_height)
}

/// Layers for one object: adaptive when asked for, else fixed, with
/// heights from [`layer_heights`]. On a raft the first layer is an
/// ordinary one: the raft's first layer is the one on the bed.
fn plan_layers(
    object: &ModelObject,
    settings: &Settings,
    options: &SliceOptions,
    on_raft: bool,
) -> Result<Vec<Layer>> {
    let setting = |key| number::<f64>(settings, key);
    let (layer_height, first_layer_height) = layer_heights(settings, options);
    let first_layer_height = if on_raft {
        layer_height
    } else {
        first_layer_height
    };
    let mesh = object.printable_mesh()?;
    let top = mesh
        .bounding_box()
        .map_or(0.0, |bounds| f64::from(bounds.max.z));
    let layers = match options.adaptive {
        Some(max_cusp_mm) => adaptive_layers(
            &mesh,
            &AdaptiveLayerSettings {
                first_layer_height: Coord::from_mm(first_layer_height)?,
                min_height: Coord::from_mm(
                    setting("min_layer_height").unwrap_or(DEFAULT_MIN_LAYER_HEIGHT),
                )?,
                max_height: Coord::from_mm(
                    setting("max_layer_height").unwrap_or(DEFAULT_MAX_LAYER_HEIGHT),
                )?,
                max_cusp_mm,
            },
        )?,
        None => fixed_layers(
            Coord::from_mm(top)?,
            Coord::from_mm(first_layer_height)?,
            Coord::from_mm(layer_height)?,
        )?,
    };
    Ok(layers)
}

/// Summary of each object's layers.
pub fn describe_slices(plate: &SlicedPlate) -> String {
    let mut text = String::new();
    for object in &plate.objects {
        let heights = object.layers.iter().map(|layer| layer.height().to_mm());
        let (thinnest, thickest) = heights.fold((f64::INFINITY, 0.0_f64), |(low, high), height| {
            (low.min(height), high.max(height))
        });
        let outline = object.sliced.outline();
        let regions = outline.iter().map(Vec::len).max().unwrap_or(0);
        let holes = outline
            .iter()
            .map(|layer| layer.iter().map(|region| region.holes.len()).sum::<usize>())
            .max()
            .unwrap_or(0);
        let _ = writeln!(text, "{}", object.name);
        if object.layers.is_empty() {
            text.push_str("  No layers: the object is below the bed\n");
            continue;
        }
        let _ = writeln!(
            text,
            "  Layers:  {} ({thinnest:.3} to {thickest:.3} mm)",
            object.layers.len()
        );
        let _ = writeln!(text, "  Most regions in a layer: {regions}, holes: {holes}");
        // Area times thickness, summed: should match the mesh volume.
        let total = volume(&object.layers, |index| area(&outline[index]));
        let _ = writeln!(text, "  Sliced volume: {total:.3} mm^3");
        if object.region_labels.len() > 1 {
            let _ = writeln!(text, "  Setting regions: {}", object.region_labels.len());
            for (region, label) in object.region_labels.iter().enumerate() {
                let share = volume(&object.layers, |index| {
                    area(object.sliced.area(index, region))
                });
                let _ = writeln!(text, "    {label}: {share:.3} mm^3");
            }
        }
        describe_paths(&mut text, object);
        for note in &object.notes {
            let _ = writeln!(text, "  Note: {note}");
        }
        text.push_str("  Surface area over all layers (mm^2):\n");
        for (kind, _) in SURFACE_KINDS {
            let total: f64 = object
                .surfaces
                .iter()
                .flatten()
                .map(|layer| area(surface(layer, kind)))
                .sum();
            let _ = writeln!(text, "    {:<15}{total:.1}", kind.name());
        }
    }
    if let Some((_, first)) = plate.skirt.first() {
        let length: f64 = plate
            .skirt
            .iter()
            .flat_map(|(_, loops)| loops)
            .map(ExtrusionPath::length_mm)
            .sum();
        let _ = writeln!(
            text,
            "Skirt: {} loops on {} layers, {length:.1} mm of line",
            first.len(),
            plate.skirt.len()
        );
    }
    text
}

/// Append the lengths of an object's walls, thin walls, gap fill, infill
/// and ironing to a summary.
fn describe_paths(text: &mut String, object: &ObjectSlices) {
    let all_walls = || object.pieces.iter().flat_map(|piece| &piece.walls);
    if object.pieces.len() > 1 {
        let filaments: Vec<String> = object
            .pieces
            .iter()
            .map(|piece| (piece.filament + 1).to_string())
            .collect();
        let _ = writeln!(text, "  Filaments: {}", filaments.join(", "));
    }
    let wall_loops = all_walls().flat_map(|walls| &walls.loops);
    let (loop_count, wall_length) = wall_loops.fold((0, 0.0), |(count, length), wall| {
        (count + 1, length + wall.path.length_mm())
    });
    let infill_area: f64 = all_walls().map(|walls| area(&walls.infill_area)).sum();
    let _ = writeln!(
        text,
        "  Walls: {loop_count} loops, {wall_length:.1} mm of line"
    );
    let line_length = |lines: &mut dyn Iterator<Item = &VariableWidthLine>| -> f64 {
        lines.map(VariableWidthLine::length_mm).sum()
    };
    let open_walls = all_walls().flat_map(|walls| &walls.open_walls);
    let gap_fill = all_walls().flat_map(|walls| &walls.gap_fill);
    for (name, length) in [
        (
            "Open walls",
            line_length(&mut open_walls.map(|wall| &wall.line)),
        ),
        ("Gap fill", line_length(&mut gap_fill.into_iter())),
    ] {
        if length > 0.0 {
            let _ = writeln!(text, "  {name}: {length:.1} mm of line");
        }
    }
    let _ = writeln!(
        text,
        "  Area inside the walls over all layers: {infill_area:.1} mm^2"
    );
    let (line_count, line_length, ironing_length) = object
        .pieces
        .iter()
        .flat_map(|piece| piece.infill.iter().flatten())
        .fold((0, 0.0, 0.0), |(count, length, ironing), line| {
            if line.role == InfillRole::Ironing {
                (count, length, ironing + line.length_mm())
            } else {
                (count + 1, length + line.length_mm(), ironing)
            }
        });
    let _ = writeln!(
        text,
        "  Infill: {line_count} lines, {line_length:.1} mm of line"
    );
    if ironing_length > 0.0 {
        let _ = writeln!(text, "  Ironing: {ironing_length:.1} mm of line");
    }
    let support = object.supports.iter().flat_map(|layer| &layer.paths);
    let (base, interface) = support.fold((0.0, 0.0), |(base, interface), line| {
        if line.role == InfillRole::SupportInterface {
            (base, interface + line.length_mm())
        } else {
            (base + line.length_mm(), interface)
        }
    });
    if base + interface > 0.0 {
        let _ = writeln!(
            text,
            "  Support: {base:.1} mm of line, interface {interface:.1} mm"
        );
    }
    if !object.raft.is_empty() {
        let length: f64 = object
            .raft
            .iter()
            .flat_map(|(_, layer)| &layer.paths)
            .map(ExtrusionPath::length_mm)
            .sum();
        let _ = writeln!(
            text,
            "  Raft: {} layers, {length:.1} mm of line",
            object.raft.len()
        );
    }
    let brim = &object.brim.loops;
    if !brim.is_empty() {
        let length: f64 = brim.iter().map(ExtrusionPath::length_mm).sum();
        let _ = writeln!(text, "  Brim: {} loops, {length:.1} mm of line", brim.len());
    }
}

/// Sum of each layer's height times its area, given by `area_of(layer
/// index)`, in mm^3.
fn volume(layers: &[Layer], area_of: impl Fn(usize) -> f64) -> f64 {
    layers
        .iter()
        .enumerate()
        .map(|(index, layer)| layer.height().to_mm() * area_of(index))
        .sum()
}

/// Draw the layer at `z_mm` (default: half the tallest object) of every
/// object as an SVG document, in millimetres with Y pointing up.
///
/// # Errors
///
/// Returns an error if no object has a layer at that height.
pub fn layer_svg(plate: &SlicedPlate, z_mm: Option<f64>) -> Result<String> {
    let slices = &plate.objects;
    let tallest = slices
        .iter()
        .filter_map(|object| object.layers.last())
        .map(|layer| layer.top.to_mm())
        .fold(0.0_f64, f64::max);
    let z = z_mm.unwrap_or(tallest / 2.0);
    // Each object's layer at that height, if it reaches it.
    let picked: Vec<(&ObjectSlices, usize)> = slices
        .iter()
        .filter_map(|object| {
            let index = object
                .layers
                .iter()
                .position(|layer| layer.bottom.to_mm() <= z && z < layer.top.to_mm())?;
            Some((object, index))
        })
        .collect();
    let surfaces: Vec<&LayerSurfaces> = picked
        .iter()
        .flat_map(|&(object, index)| &object.surfaces[index])
        .collect();
    // Every surface but the overhangs, which overlap the others.
    let regions: Vec<&ExPolygon> = surfaces
        .iter()
        .flat_map(|layer| {
            SURFACE_KINDS[..SURFACE_KINDS.len() - 1]
                .iter()
                .flat_map(|&(kind, _)| surface(layer, kind))
        })
        .collect();
    let rafts: Vec<&SupportLayer> = slices
        .iter()
        .flat_map(|object| &object.raft)
        .filter(|(layer, _)| layer.bottom.to_mm() <= z && z < layer.top.to_mm())
        .map(|(_, raft)| raft)
        .collect();
    if regions.is_empty() && rafts.is_empty() {
        return Err(SliceError::NoLayerAt(z));
    }
    let skirt = || {
        plate
            .skirt
            .iter()
            .filter(|(layer, _)| layer.bottom.to_mm() <= z && z < layer.top.to_mm())
            .flat_map(|(_, loops)| loops)
    };
    // Brims and the skirt reach past the objects; the drawing takes them in.
    let brims = picked
        .iter()
        .filter(|&&(_, index)| index == 0)
        .flat_map(|(object, _)| &object.brim.loops);
    let points = regions
        .iter()
        .flat_map(|region| region.contour.points())
        .chain(
            rafts
                .iter()
                .flat_map(|raft| raft.base.iter().chain(&raft.interface))
                .flat_map(|region| region.contour.points()),
        )
        .chain(brims.chain(skirt()).flat_map(|line| &line.points))
        .map(|point| (point.x.to_mm(), point.y.to_mm()));
    let (min_x, max_y, width, height) = view_box(points);
    let mut svg = format!(
        concat!(
            r#"<svg xmlns="http://www.w3.org/2000/svg" width="{w:.3}mm" height="{h:.3}mm" "#,
            r#"viewBox="{x:.3} {y:.3} {w:.3} {h:.3}">"#,
            "\n<title>Layer at {z:.3} mm</title>\n",
            // SVG's Y axis points down; flip it so the drawing matches the bed.
            r#"<g transform="scale(1,-1)" stroke-width="0.05" fill-rule="evenodd">"#,
            "\n"
        ),
        x = min_x,
        y = -max_y,
        w = width,
        h = height,
        z = z,
    );
    for &(kind, style) in &SURFACE_KINDS {
        let regions = surfaces.iter().flat_map(|layer| surface(layer, kind));
        let mut paths = String::new();
        for region in regions {
            for polygon in std::iter::once(&region.contour).chain(&region.holes) {
                push_path(&mut paths, polygon);
            }
        }
        if !paths.is_empty() {
            let _ = writeln!(
                svg,
                "<path class=\"{}\" {style} d=\"{paths}\"/>",
                kind.name()
            );
        }
    }
    let raft_lines = rafts.iter().flat_map(|raft| &raft.paths);
    push_layer_paths(&mut svg, &picked, skirt().chain(raft_lines));
    svg.push_str("</g>\n</svg>\n");
    Ok(svg)
}

/// The drawing's left edge, top edge, width and height in mm: round
/// `points`, with a 1 mm margin.
fn view_box(points: impl Iterator<Item = (f64, f64)>) -> (f64, f64, f64, f64) {
    let margin = 1.0;
    let (min_x, min_y, max_x, max_y) = points.fold(
        (
            f64::INFINITY,
            f64::INFINITY,
            f64::NEG_INFINITY,
            f64::NEG_INFINITY,
        ),
        |(x0, y0, x1, y1), (x, y)| (x0.min(x), y0.min(y), x1.max(x), y1.max(y)),
    );
    (
        min_x - margin,
        max_y + margin,
        max_x - min_x + 2.0 * margin,
        max_y - min_y + 2.0 * margin,
    )
}

/// Append the paths of each picked object's layer to an SVG, with the
/// plate's own lines at that height (skirt and raft): those, brims,
/// support and infill, gap fill and walls whose width changes, then walls
/// of one width on top.
fn push_layer_paths<'a>(
    svg: &mut String,
    picked: &[(&'a ObjectSlices, usize)],
    plate_lines: impl Iterator<Item = &'a ExtrusionPath>,
) {
    let layer_walls = || {
        picked
            .iter()
            .flat_map(|&(object, index)| object.walls_on(index))
    };
    let (walls, varying): (Vec<&WallLoop>, Vec<&WallLoop>) = layer_walls()
        .flat_map(|walls| &walls.loops)
        .partition(|wall| wall.widths.is_empty());
    // Loops whose width changes are drawn as lines back to their start.
    let closed: Vec<VariableWidthLine> = varying
        .iter()
        .map(|wall| {
            let points = wall.path.points();
            VariableWidthLine {
                points: points.iter().chain(points.first()).copied().collect(),
                widths: wall
                    .widths
                    .iter()
                    .chain(wall.widths.first())
                    .copied()
                    .collect(),
            }
        })
        .collect();
    let lines: Vec<&VariableWidthLine> = closed
        .iter()
        .chain(layer_walls().flat_map(|walls| walls.open_walls.iter().map(|wall| &wall.line)))
        .collect();
    let infill: Vec<&ExtrusionPath> = picked
        .iter()
        .flat_map(|&(object, index)| {
            let support = object.supports.get(index).map(|layer| &layer.paths);
            let brim = (index == 0).then_some(&object.brim.loops);
            object
                .infill_on(index)
                .chain(support.into_iter().flatten())
                .chain(brim.into_iter().flatten())
        })
        .chain(plate_lines)
        .collect();
    push_infill(svg, &infill);
    let gap_fill: Vec<&VariableWidthLine> =
        layer_walls().flat_map(|walls| &walls.gap_fill).collect();
    push_variable_width(svg, &gap_fill, "gap-fill", "#0984e3");
    push_variable_width(svg, &lines, "wall", "#2d3436");
    push_walls(svg, &walls);
    push_seams(
        svg,
        walls.iter().chain(&varying).filter_map(|wall| wall.seam()),
    );
}

/// Append infill, support, brim and skirt lines to an SVG, drawn as wide as their
/// beads, and ironing as thin lines over them.
fn push_infill(svg: &mut String, lines: &[&ExtrusionPath]) {
    // Keyed by class and width; a `BTreeMap` keeps the output in a fixed
    // order, unlike a `HashMap`.
    let mut lines_by_width: BTreeMap<(&str, i64), String> = BTreeMap::new();
    let mut ironing = String::new();
    for line in lines {
        let class = match line.role {
            InfillRole::Ironing => {
                push_polyline(&mut ironing, &line.points);
                continue;
            }
            InfillRole::Support | InfillRole::SupportInterface => "support",
            InfillRole::Brim | InfillRole::Skirt => "adhesion",
            InfillRole::Sparse
            | InfillRole::InternalSolid
            | InfillRole::Bottom
            | InfillRole::Bridge
            | InfillRole::Top => "infill",
        };
        let paths = lines_by_width
            .entry((class, line.flow.width().units()))
            .or_default();
        push_polyline(paths, &line.points);
    }
    for ((class, width), paths) in lines_by_width {
        let colour = match class {
            "support" => "#00b894",
            "adhesion" => "#e17055",
            _ => "#636e72",
        };
        let _ = writeln!(
            svg,
            concat!(
                r#"<path class="{}" fill="none" stroke="{}" stroke-opacity="0.5" "#,
                r#"stroke-linecap="round" stroke-width="{:.3}" d="{}"/>"#
            ),
            class,
            colour,
            Coord::from_units(width).to_mm(),
            paths
        );
    }
    if !ironing.is_empty() {
        let _ = writeln!(
            svg,
            concat!(
                r##"<path class="ironing" fill="none" stroke="#fdcb6e" stroke-opacity="0.6" "##,
                r#"stroke-width="0.03" d="{}"/>"#
            ),
            ironing
        );
    }
}

/// Append lines whose width changes to an SVG, each piece drawn as wide as
/// its bead's mean width there, to the nearest 0.01 mm.
fn push_variable_width(svg: &mut String, lines: &[&VariableWidthLine], class: &str, colour: &str) {
    let mut pieces_by_width: BTreeMap<i64, String> = BTreeMap::new();
    for line in lines {
        for (points, widths) in line.points.windows(2).zip(line.widths.windows(2)) {
            let width = (widths[0].units() + widths[1].units()) / 2;
            let rounded = (width + 5_000) / 10_000 * 10_000;
            push_polyline(pieces_by_width.entry(rounded).or_default(), points);
        }
    }
    for (width, pieces) in pieces_by_width {
        let _ = writeln!(
            svg,
            concat!(
                r#"<path class="{}" fill="none" stroke="{}" stroke-opacity="0.6" "#,
                r#"stroke-linecap="round" stroke-width="{:.3}" d="{}"/>"#
            ),
            class,
            colour,
            Coord::from_units(width).to_mm(),
            pieces
        );
    }
}

/// Append wall loops of one width to an SVG, drawn as wide as their
/// beads.
fn push_walls(svg: &mut String, walls: &[&WallLoop]) {
    // Walls drawn as wide as their beads, one path per width.
    let mut walls_by_width: BTreeMap<i64, String> = BTreeMap::new();
    for wall in walls {
        let paths = walls_by_width.entry(wall.flow.width().units()).or_default();
        push_path(paths, &wall.path);
    }
    for (width, paths) in walls_by_width {
        let _ = writeln!(
            svg,
            concat!(
                r##"<path class="wall" fill="none" stroke="#2d3436" stroke-opacity="0.6" "##,
                r#"stroke-width="{:.3}" d="{}"/>"#
            ),
            Coord::from_units(width).to_mm(),
            paths
        );
    }
}

/// Append a dot to an SVG where each wall loop starts and ends.
fn push_seams(svg: &mut String, seams: impl Iterator<Item = Point2>) {
    let mut dots = String::new();
    for seam in seams {
        let _ = write!(
            dots,
            r#"<circle cx="{:.4}" cy="{:.4}" r="0.25"/>"#,
            seam.x.to_mm(),
            seam.y.to_mm()
        );
    }
    if !dots.is_empty() {
        let _ = writeln!(
            svg,
            r##"<g class="seam" fill="#e84393" stroke="none">{dots}</g>"##
        );
    }
}

/// The kinds of surface in [`LayerSurfaces`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum SurfaceKind {
    Bottom,
    Bridge,
    InternalSolid,
    Sparse,
    Top,
    Overhang,
}

impl SurfaceKind {
    /// Name used in the summary and as the SVG class.
    fn name(self) -> &'static str {
        match self {
            Self::Bottom => "bottom",
            Self::Bridge => "bridge",
            Self::InternalSolid => "internal-solid",
            Self::Sparse => "sparse",
            Self::Top => "top",
            Self::Overhang => "overhang",
        }
    }
}

/// Every surface kind with its SVG style, drawn in this order. Overhang is
/// last: it overlaps the others, so it is outlined, not filled.
const SURFACE_KINDS: [(SurfaceKind, &str); 6] = [
    (SurfaceKind::Sparse, r##"fill="#c8d6e5" stroke="#576574""##),
    (
        SurfaceKind::InternalSolid,
        r##"fill="#4a90d9" stroke="#1d3d5c""##,
    ),
    (SurfaceKind::Bottom, r##"fill="#10ac84" stroke="#0a5e48""##),
    (SurfaceKind::Bridge, r##"fill="#f39c12" stroke="#8a5a0a""##),
    (SurfaceKind::Top, r##"fill="#e74c3c" stroke="#7d2318""##),
    (
        SurfaceKind::Overhang,
        r##"fill="none" stroke="#8e44ad" stroke-dasharray="0.3 0.2""##,
    ),
];

/// One kind of surface of a layer.
fn surface(layer: &LayerSurfaces, kind: SurfaceKind) -> &[ExPolygon] {
    match kind {
        SurfaceKind::Bottom => &layer.bottom,
        SurfaceKind::Bridge => &layer.bridge,
        SurfaceKind::InternalSolid => &layer.internal_solid,
        SurfaceKind::Sparse => &layer.sparse,
        SurfaceKind::Top => &layer.top,
        SurfaceKind::Overhang => &layer.overhang,
    }
}

/// Total area of some regions in mm^2.
fn area(regions: &[ExPolygon]) -> f64 {
    // `sum()` of no floats is -0.0, which would print as "-0.0".
    regions
        .iter()
        .map(ExPolygon::area_mm2)
        .fold(0.0, |total, area| total + area)
}

/// Append an open line as SVG path commands.
fn push_polyline(svg: &mut String, points: &[Point2]) {
    for (index, point) in points.iter().enumerate() {
        let command = if index == 0 { 'M' } else { 'L' };
        let _ = write!(
            svg,
            "{command}{:.4} {:.4} ",
            point.x.to_mm(),
            point.y.to_mm()
        );
    }
}

/// Append one closed polygon as SVG path commands.
fn push_path(svg: &mut String, polygon: &Polygon) {
    push_polyline(svg, polygon.points());
    svg.push('Z');
}

#[cfg(test)]
mod tests {
    use layerforge_core::glam::Vec3;
    use layerforge_core::{SettingValue, TriangleMesh};
    use layerforge_path::{FuzzyMode, FuzzyNoise, FuzzyWalls, IroningType};

    use super::*;

    fn options() -> SliceOptions {
        SliceOptions::default()
    }

    /// A one-object model holding `mesh` as an object named `tet`.
    fn model(mesh: TriangleMesh) -> Model {
        Model {
            objects: vec![ModelObject::from_mesh("tet", mesh)],
            ..Model::default()
        }
    }

    /// A one-object model holding a closed 6 mm tetrahedron named `tet`.
    fn tetrahedron_model() -> Model {
        let vertices = vec![Vec3::ZERO, Vec3::X * 6.0, Vec3::Y * 6.0, Vec3::Z * 6.0];
        let triangles = vec![[0, 2, 1], [0, 1, 3], [0, 3, 2], [1, 2, 3]];
        model(TriangleMesh::new(vertices, triangles).expect("valid tetrahedron"))
    }

    /// A one-object model holding a closed 10 mm cube named `cube`.
    fn cube_model() -> Model {
        let size = 10.0;
        let vertices: Vec<Vec3> = [0.0, size]
            .iter()
            .flat_map(|&z| {
                [(0.0, 0.0), (size, 0.0), (size, size), (0.0, size)]
                    .map(|(x, y)| Vec3::new(x, y, z))
            })
            .collect();
        // Two triangles per face, wound anticlockwise seen from outside.
        let triangles = vec![
            [0, 2, 1],
            [0, 3, 2],
            [4, 5, 6],
            [4, 6, 7],
            [0, 1, 5],
            [0, 5, 4],
            [1, 2, 6],
            [1, 6, 5],
            [2, 3, 7],
            [2, 7, 6],
            [3, 0, 4],
            [3, 4, 7],
        ];
        let mut cube = model(TriangleMesh::new(vertices, triangles).expect("valid cube"));
        cube.objects[0].name = "cube".into();
        cube
    }

    #[test]
    fn layer_heights_come_from_arguments_then_project_then_defaults() {
        let mut model = tetrahedron_model();
        let object = &model.objects[0];

        let defaults = plan_layers(object, &model.settings, &options(), false).expect("valid");
        model
            .settings
            .insert("layer_height", SettingValue::Single("0.3".into()));
        let project = plan_layers(object, &model.settings, &options(), false).expect("valid");
        let explicit = SliceOptions {
            layer_height: Some(0.5),
            first_layer_height: Some(0.4),
            ..options()
        };
        let command_line = plan_layers(object, &model.settings, &explicit, false).expect("valid");

        // The tetrahedron is 6 mm tall.
        assert_eq!(defaults.len(), 30);
        assert_eq!(project.len(), 20);
        assert_eq!(command_line[0].height().to_mm(), 0.4);
        assert_eq!(command_line[1].height().to_mm(), 0.5);
    }

    #[test]
    fn adaptive_layers_use_the_cusp_argument() {
        let model = tetrahedron_model();
        let adaptive = SliceOptions {
            adaptive: Some(0.05),
            ..options()
        };

        let layers =
            plan_layers(&model.objects[0], &model.settings, &adaptive, false).expect("valid");

        assert!(
            layers
                .iter()
                .all(|layer| layer.height().to_mm() <= DEFAULT_MAX_LAYER_HEIGHT)
        );
        assert_eq!(layers.last().map(|layer| layer.top.to_mm()), Some(6.0));
    }

    #[test]
    fn invalid_heights_are_reported() {
        let model = tetrahedron_model();
        let zero = SliceOptions {
            layer_height: Some(0.0),
            ..options()
        };

        assert!(slice_model(&model, &zero, &SliceMonitor::default()).is_err());
    }

    #[test]
    fn a_slice_reports_its_progress_to_the_end_and_stops_when_cancelled() {
        let model = cube_model();
        let monitor = SliceMonitor::default();

        let plate = slice_model(&model, &options(), &monitor).expect("valid");
        let sliced = monitor.progress();
        assert_eq!(monitor.stage(), Stage::Supports);
        assert!(sliced > 0.5 && sliced < SLICING_SHARE, "{sliced}");
        write_plate_gcode(&plate, &model, std::io::sink(), &monitor).expect("writes");
        assert_eq!(monitor.progress(), 1.0);
        assert_eq!(monitor.stage(), Stage::Gcode);

        let cancelled = SliceMonitor::default();
        cancelled.cancel();
        assert!(matches!(
            slice_model(&model, &options(), &cancelled),
            Err(SliceError::Cancelled)
        ));
        assert!(matches!(
            write_plate_gcode(&plate, &model, std::io::sink(), &cancelled),
            Err(SliceError::Cancelled)
        ));
    }

    #[test]
    fn slices_are_summarised() {
        let slices =
            slice_model(&tetrahedron_model(), &options(), &SliceMonitor::default()).expect("valid");

        let text = describe_slices(&slices);

        // Slicing each layer at its middle slightly underestimates a shape
        // that narrows upwards: 35.99 against the exact 36 mm^3.
        assert_eq!(
            text,
            "tet\n  Layers:  30 (0.200 to 0.200 mm)\n  Most regions in a layer: 1, holes: 0\n  \
             Sliced volume: 35.990 mm^3\n  Walls: 41 loops, 371.8 mm of line\n  \
             Open walls: 0.4 mm of line\n  \
             Area inside the walls over all layers: 31.4 mm^2\n  \
             Infill: 35 lines, 50.1 mm of line\n  \
             Surface area over all layers (mm^2):\n    \
             sparse         71.0\n    internal-solid 75.3\n    bottom         17.4\n    \
             bridge         0.0\n    top            16.2\n    overhang       0.0\n"
        );
    }

    #[test]
    fn svg_draws_the_middle_layer_with_y_up() {
        let slices =
            slice_model(&tetrahedron_model(), &options(), &SliceMonitor::default()).expect("valid");

        let svg = layer_svg(&slices, None).expect("a layer at 3 mm");

        assert!(svg.starts_with("<svg xmlns=\"http://www.w3.org/2000/svg\""));
        assert!(svg.contains("<title>Layer at 3.000 mm</title>"));
        assert!(svg.contains("scale(1,-1)"));
        // A narrowing shape: sparse inside, solid shell, exposed top ring,
        // and its walls.
        assert_eq!(svg.matches("<path ").count(), 4);
        assert!(svg.contains(r#"class="wall""#));
        assert!(svg.contains(r#"<g class="seam""#));
        for kind in ["sparse", "internal-solid", "top"] {
            assert!(svg.contains(&format!("class=\"{kind}\"")));
        }
    }

    #[test]
    fn modifiers_with_settings_split_the_summary() {
        let mut model = tetrahedron_model();
        let mut dense = Settings::default();
        dense.insert("top_shell_layers", SettingValue::Single("8".into()));
        // The tetrahedron is 6 mm tall; the modifier covers it above 3 mm.
        let mut upper = model.objects[0].parts[0].mesh.clone();
        upper.apply_transform(&layerforge_core::glam::Affine3A::from_translation(
            Vec3::Z * 3.0,
        ));
        model.objects[0].parts.push(layerforge_core::ObjectPart {
            name: "dense".into(),
            kind: layerforge_core::PartKind::Modifier,
            mesh: upper,
            settings: dense,
        });

        let slices = slice_model(&model, &options(), &SliceMonitor::default()).expect("valid");
        let text = describe_slices(&slices);

        assert_eq!(
            slices.objects[0].region_labels,
            ["object settings", "dense (top_shell_layers)"]
        );
        assert!(text.contains(
            "  Setting regions: 2
    object settings: "
        ));
        assert!(text.contains("    dense (top_shell_layers): "));
        // The regions together make up the whole object.
        let whole = volume(&slices.objects[0].layers, |index| {
            area(&slices.objects[0].sliced.outline()[index])
        });
        let parts: f64 = (0..2)
            .map(|region| {
                volume(&slices.objects[0].layers, |index| {
                    area(slices.objects[0].sliced.area(index, region))
                })
            })
            .sum();
        assert!((whole - parts).abs() < 1e-6);
    }

    #[test]
    fn object_settings_override_the_project_layer_height() {
        let mut model = tetrahedron_model();
        model
            .settings
            .insert("layer_height", SettingValue::Single("0.25".into()));
        model.objects[0]
            .settings
            .insert("layer_height", SettingValue::Single("0.3".into()));

        let slices = slice_model(&model, &options(), &SliceMonitor::default()).expect("valid");

        assert_eq!(slices.objects[0].layers.len(), 20);
    }

    #[test]
    fn line_widths_fall_back_and_take_percentages() {
        let mut settings = Settings::default();
        let width = |settings: &Settings, key, first| {
            line_width(settings, key, first).expect("in range").to_mm()
        };
        assert_eq!(width(&settings, "outer_wall_line_width", false), 0.42);

        settings.insert("line_width", SettingValue::List(vec!["0.45".into()]));
        settings.insert("inner_wall_line_width", SettingValue::Single("0".into()));
        settings.insert("outer_wall_line_width", SettingValue::Single("110%".into()));
        settings.insert(
            "initial_layer_line_width",
            SettingValue::Single("0.5".into()),
        );

        // Zero means "not set", so the general width applies.
        assert_eq!(width(&settings, "inner_wall_line_width", false), 0.45);
        assert!((width(&settings, "outer_wall_line_width", false) - 0.44).abs() < 1e-9);
        assert_eq!(width(&settings, "outer_wall_line_width", true), 0.5);
    }

    #[test]
    fn seams_follow_the_settings() {
        let mut model = tetrahedron_model();
        model
            .settings
            .insert("seam_position", SettingValue::Single("back".into()));
        let slices = slice_model(&model, &options(), &SliceMonitor::default()).expect("valid");

        // Every outer wall starts at its back (largest Y).
        for outer in slices.objects[0].pieces[0]
            .walls
            .iter()
            .filter_map(|walls| walls.loops.first())
        {
            let outer = &outer.path;
            let back = outer.points().iter().map(|point| point.y).max();
            assert_eq!(outer.points().first().map(|point| point.y), back);
        }
        model
            .settings
            .insert("seam_position", SettingValue::Single("front".into()));
        assert!(slice_model(&model, &options(), &SliceMonitor::default()).is_err());
    }

    #[test]
    fn infill_follows_the_settings() {
        let mut model = tetrahedron_model();
        let base = slice_model(&model, &options(), &SliceMonitor::default()).expect("valid");
        let length = |slices: &SlicedPlate| -> f64 {
            slices.objects[0].pieces[0]
                .infill
                .iter()
                .flatten()
                .map(ExtrusionPath::length_mm)
                .sum()
        };
        for (key, value) in [
            ("sparse_infill_density", "0%"),
            ("sparse_infill_pattern", "spirograph"),
        ] {
            model
                .settings
                .insert(key, SettingValue::Single(value.into()));
        }

        let slices = slice_model(&model, &options(), &SliceMonitor::default()).expect("valid");

        // No sparse infill: only the solid shells are filled.
        assert!(length(&slices) < length(&base));
        assert!(
            slices.objects[0].pieces[0]
                .infill
                .iter()
                .flatten()
                .all(|line| line.role != InfillRole::Sparse)
        );
        assert!(describe_slices(&slices).contains(
            "Note: sparse_infill_pattern \"spirograph\" is not supported yet; using rectilinear"
        ));
    }

    #[test]
    fn variable_width_lines_are_drawn_piece_by_piece() {
        let point = |x| Point2::from_mm(x, 0.0).expect("in range");
        let width = |mm| Coord::from_mm(mm).expect("in range");
        let line = VariableWidthLine {
            points: vec![point(0.0), point(1.0), point(2.0)],
            widths: vec![width(0.2), width(0.2), width(0.4)],
        };
        let mut svg = String::new();

        push_variable_width(&mut svg, &[&line], "gap-fill", "#0984e3");

        // Two pieces of different mean width: 0.2 and 0.3 mm.
        assert_eq!(svg.matches("<path ").count(), 2);
        assert!(svg.contains(r#"class="gap-fill""#));
        assert!(svg.contains(r#"stroke-width="0.200""#));
        assert!(svg.contains(r#"stroke-width="0.300""#));
    }

    #[test]
    fn thin_wall_settings_come_from_the_project() {
        let mut settings = Settings::default();
        let defaults = thin_settings(&settings).expect("valid");
        assert_eq!(wall_generator(&settings), WallGenerator::Arachne);
        assert!(!defaults.thin_walls && defaults.gap_fill);
        assert!((defaults.min_width.to_mm() - 0.1).abs() < 1e-9);
        for (key, value) in [
            ("wall_generator", "classic"),
            ("gap_fill_target", "nowhere"),
            ("min_feature_size", "50%"),
            ("filter_out_gap_fill", "2"),
        ] {
            settings.insert(key, SettingValue::Single(value.into()));
        }

        let thin = thin_settings(&settings).expect("valid");

        assert_eq!(wall_generator(&settings), WallGenerator::Classic);
        assert!(!thin.thin_walls && !thin.gap_fill);
        assert!((thin.min_width.to_mm() - 0.2).abs() < 1e-9);
        assert!((thin.min_gap_length.to_mm() - 2.0).abs() < 1e-9);
        assert!(!gap_fill_exposed_only(&settings));
        settings.insert("detect_thin_wall", SettingValue::Single("1".into()));
        settings.insert("gap_fill_target", SettingValue::Single("topbottom".into()));
        let thin = thin_settings(&settings).expect("valid");
        assert!(thin.thin_walls && thin.gap_fill);
        assert!(gap_fill_exposed_only(&settings));
    }

    #[test]
    fn fuzzy_skin_settings_come_from_the_project() {
        let mut settings = Settings::default();
        assert_eq!(
            fuzzy_settings(&settings).expect("valid"),
            FuzzySkinSettings::default()
        );
        for (key, value) in [
            ("fuzzy_skin", "allwalls"),
            ("fuzzy_skin_mode", "extrusion"),
            ("fuzzy_skin_noise_type", "perlin"),
            ("fuzzy_skin_thickness", "0.5"),
            ("fuzzy_skin_point_distance", "1.2"),
            ("fuzzy_skin_first_layer", "1"),
            ("fuzzy_skin_scale", "2"),
            ("fuzzy_skin_octaves", "3"),
            ("fuzzy_skin_persistence", "0.25"),
        ] {
            settings.insert(key, SettingValue::Single(value.into()));
        }

        let fuzzy = fuzzy_settings(&settings).expect("valid");

        assert_eq!(
            fuzzy,
            FuzzySkinSettings {
                walls: FuzzyWalls::All,
                mode: FuzzyMode::Extrusion,
                noise: FuzzyNoise::Perlin,
                thickness: Coord::from_mm(0.5).expect("in range"),
                point_distance: Coord::from_mm(1.2).expect("in range"),
                first_layer: true,
                scale: 2.0,
                octaves: 3,
                persistence: 0.25,
            }
        );
        settings.insert("fuzzy_skin", SettingValue::Single("everywhere".into()));
        assert!(fuzzy_settings(&settings).is_err());
    }

    #[test]
    fn bridge_settings_come_from_the_project() {
        let mut settings = Settings::default();
        let solid = InfillSettings {
            pattern: InfillPattern::Concentric,
            density: 1.0,
            angle_deg: 45.0,
            alternate: true,
            flow: Flow::new(
                Coord::from_mm(0.45).expect("in range"),
                Coord::from_mm(0.2).expect("in range"),
            )
            .expect("valid"),
            wall_overlap: 0.15,
        };
        assert_eq!(
            bridge_fill(&settings, solid).expect("valid"),
            BridgeFill::like(solid)
        );
        for (key, value) in [
            ("bridge_angle", "30"),
            ("bridge_density", "90%"),
            ("bridge_flow", "0.95"),
            ("thick_bridges", "1"),
        ] {
            settings.insert(key, SettingValue::Single(value.into()));
        }

        let bridge = bridge_fill(&settings, solid).expect("valid");

        assert!(!bridge.aim);
        assert_eq!(bridge.settings.pattern, InfillPattern::Monotonic);
        assert!(!bridge.settings.alternate);
        assert!((bridge.settings.angle_deg - 30.0).abs() < 1e-12);
        assert!((bridge.settings.density - 0.9).abs() < 1e-12);
        assert!((bridge.flow_ratio - 0.95).abs() < 1e-12);
        // A round strand of the default nozzle's size.
        assert_eq!(
            bridge.settings.flow,
            Flow::round(Coord::from_mm(DEFAULT_NOZZLE_DIAMETER).expect("in range")).expect("valid")
        );
    }

    #[test]
    fn support_settings_come_from_the_project() {
        let mut settings = Settings::default();
        assert_eq!(support_settings(&settings).expect("valid"), None);
        assert!((max_overhang_angle(&settings) - 60.0).abs() < 1e-12);
        let mm = |value| Coord::from_mm(value).expect("in range");
        for (key, value) in [
            ("enable_support", "1"),
            ("support_type", "tree(auto)"),
            ("support_threshold_angle", "40"),
            ("support_top_z_distance", "0.1"),
            ("support_object_xy_distance", "0.5"),
            ("support_on_build_plate_only", "1"),
            ("support_interface_top_layers", "3"),
            ("support_interface_bottom_layers", "-1"),
            ("support_base_pattern", "rectilinear-grid"),
            ("support_base_pattern_spacing", "2"),
            ("support_interface_pattern", "rectilinear_interlaced"),
            ("support_angle", "30"),
            ("tree_support_branch_angle", "35"),
            ("tree_support_branch_distance", "4"),
        ] {
            settings.insert(key, SettingValue::Single(value.into()));
        }

        let support = support_settings(&settings)
            .expect("valid")
            .expect("supports on");

        assert!((support.max_overhang_angle_deg - 50.0).abs() < 1e-12);
        assert_eq!(support.top_z_distance, mm(0.1));
        assert_eq!(support.bottom_z_distance, mm(0.2));
        assert_eq!(support.xy_distance, mm(0.5));
        assert!(support.on_build_plate_only);
        assert_eq!(
            (
                support.top_interface_layers,
                support.bottom_interface_layers
            ),
            (3, 3)
        );
        assert_eq!(support.base.pattern, InfillPattern::Grid);
        assert_eq!(support.base.spacing, mm(2.0));
        assert!(support.interface.alternate);
        assert!((support.interface.angle_deg - 120.0).abs() < 1e-12);
        let SupportStyle::Tree(tree) = support.style else {
            panic!("tree supports, not {:?}", support.style);
        };
        assert!((tree.branch_angle_deg - 35.0).abs() < 1e-12);
        assert_eq!(tree.branch_distance, mm(4.0));
        assert_eq!(tree.tip_diameter, TreeSettings::default().tip_diameter);
        assert_eq!(support_notes(&settings), Vec::<String>::new());
        settings.insert(
            "support_type",
            SettingValue::Single("normal(manual)".into()),
        );
        let manual = support_settings(&settings)
            .expect("valid")
            .expect("supports on");
        assert!(!manual.automatic);
        assert_eq!(manual.style, SupportStyle::Normal);
    }

    #[test]
    fn the_plate_is_written_as_gcode() {
        let mut model = tetrahedron_model();
        model
            .settings
            .insert("thumbnails", SettingValue::Single("32x32/CR_PNG".into()));
        let slices = slice_model(&model, &options(), &SliceMonitor::default()).expect("valid");
        let mut out = Vec::new();

        let summary =
            write_plate_gcode(&slices, &model, &mut out, &SliceMonitor::default()).expect("writes");

        let text = String::from_utf8(out).expect("ASCII");
        assert_eq!(summary.layers, slices.objects[0].layers.len());
        assert_eq!(text.matches(";LAYER_CHANGE").count(), summary.layers);
        assert!(text.contains(";TYPE:Outer wall"));
        assert!(summary.filament_mm > 0.0);
        assert!(text.contains("; png begin 32*32 "));
    }

    /// Two 10 mm blocks side by side, the second in filament 2, with
    /// nozzle temperatures 210 and 240 and an `M600` change.
    fn two_filament_blocks() -> Model {
        let block = |x: f32| {
            box_part(
                PartKind::Normal,
                Vec3::new(x, 0.0, 0.0),
                Vec3::new(x + 10.0, 10.0, 2.0),
            )
        };
        let mut object = ModelObject::from_mesh("pair", block(0.0).mesh);
        let mut second = block(10.0);
        second
            .settings
            .insert("extruder", SettingValue::Single("2".into()));
        object.parts.push(second);
        let mut model = Model {
            objects: vec![object],
            ..Model::default()
        };
        model.settings.insert(
            "nozzle_temperature",
            SettingValue::List(vec!["210".into(), "240".into()]),
        );
        model.settings.insert(
            "change_filament_gcode",
            SettingValue::Single("M600 ; [previous_extruder]>[next_extruder]".into()),
        );
        model
    }

    #[test]
    fn parts_print_with_their_own_filament() {
        let model = two_filament_blocks();

        let slices = slice_model(&model, &options(), &SliceMonitor::default()).expect("valid");
        let mut out = Vec::new();
        let summary =
            write_plate_gcode(&slices, &model, &mut out, &SliceMonitor::default()).expect("writes");

        let pieces = &slices.objects[0].pieces;
        let filaments: Vec<usize> = pieces.iter().map(|piece| piece.filament).collect();
        assert_eq!(filaments, [0, 1]);
        // Each block has its own outer wall.
        assert!(
            pieces
                .iter()
                .all(|piece| piece.walls[0].loops[0].depth == 0)
        );
        assert!(describe_slices(&slices).contains("  Filaments: 1, 2\n"));
        let text = String::from_utf8(out).expect("ASCII");
        // One change a layer: each layer starts with the filament the one
        // below ended with.
        assert_eq!(text.matches("M600 ; ").count(), summary.layers);
        assert!(text.contains("M600 ; 0>1\nM109 S240"));
        assert!(text.contains("M600 ; 1>0\nM109 S210"));
        assert!(describe_slices(&slices).contains("Note: filament changes purge nothing"));
    }

    #[test]
    fn changes_purge_into_a_prime_tower_behind_the_objects() {
        let mut model = two_filament_blocks();
        for (key, value) in [
            ("enable_prime_tower", "1"),
            ("prime_tower_width", "40"),
            ("flush_multiplier", "1"),
        ] {
            model
                .settings
                .insert(key, SettingValue::Single(value.into()));
        }
        model.settings.insert(
            "flush_volumes_matrix",
            SettingValue::List(vec!["0".into(), "50".into(), "80".into(), "0".into()]),
        );
        let slices = slice_model(&model, &options(), &SliceMonitor::default()).expect("valid");
        let mut out = Vec::new();

        write_plate_gcode(&slices, &model, &mut out, &SliceMonitor::default()).expect("writes");

        let text = String::from_utf8(out).expect("ASCII");
        // After every change the next feature is the tower.
        let changes: Vec<&str> = text.split("M600 ; ").skip(1).collect();
        assert_eq!(changes.len(), slices.objects[0].layers.len());
        for after in &changes {
            let next = after.split(";TYPE:").nth(1).expect("a feature follows");
            assert!(next.starts_with("Prime tower"));
        }
        // It stands in the middle at the back of the default 220 mm bed,
        // 40 mm wide, with a 3 mm brim: seven 0.45 mm loops.
        let tower_x: Vec<f64> = text
            .split(";TYPE:Prime tower")
            .skip(1)
            .filter_map(|block| block.split(";TYPE:").next())
            .flat_map(str::lines)
            .filter(|line| line.starts_with("G1 X"))
            .filter_map(|line| line[4..].split(' ').next()?.parse().ok())
            .collect();
        let low = tower_x.iter().copied().fold(f64::MAX, f64::min);
        let high = tower_x.iter().copied().fold(f64::MIN, f64::max);
        assert!((low - 86.85).abs() < 1e-9 && (high - 133.15).abs() < 1e-9);
    }

    #[test]
    fn flushing_into_the_objects_purges_less_on_the_tower() {
        let tower_feed = |flush_into: &str| -> f64 {
            let mut model = two_filament_blocks();
            for (key, value) in [
                ("enable_prime_tower", "1"),
                ("flush_into_objects", flush_into),
            ] {
                model
                    .settings
                    .insert(key, SettingValue::Single(value.into()));
            }
            let slices = slice_model(&model, &options(), &SliceMonitor::default()).expect("valid");
            let mut out = Vec::new();
            write_plate_gcode(&slices, &model, &mut out, &SliceMonitor::default()).expect("writes");
            let text = String::from_utf8(out).expect("ASCII");
            // Filament fed for the tower's lines.
            text.split(";TYPE:Prime tower")
                .skip(1)
                .filter_map(|block| block.split(";TYPE:").next())
                .flat_map(str::lines)
                .filter_map(|line| line.split(" E").nth(1)?.split(' ').next()?.parse().ok())
                .filter(|&feed: &f64| feed > 0.0)
                .sum()
        };

        let full = tower_feed("0");
        let flushed = tower_feed("1");

        // Each block's layer holds about 20 mm^3 of the 140 mm^3 purge.
        assert!(flushed < 0.95 * full, "{flushed} {full}");
        assert!(flushed > 0.5 * full, "{flushed} {full}");
    }

    #[test]
    fn a_prime_tower_that_fits_nowhere_is_an_error() {
        let mut model = two_filament_blocks();
        for (key, value) in [("enable_prime_tower", "1"), ("prime_tower_width", "250")] {
            model
                .settings
                .insert(key, SettingValue::Single(value.into()));
        }
        let slices = slice_model(&model, &options(), &SliceMonitor::default()).expect("valid");

        let error = write_plate_gcode(&slices, &model, Vec::new(), &SliceMonitor::default())
            .expect_err("no room");

        assert!(error.to_string().contains("does not fit"));
    }

    #[test]
    fn overhanging_walls_get_the_overhang_fan() {
        let gcode = |threshold: &str| {
            let model = upside_down_tetrahedron(&[
                ("enable_support", "0"),
                ("overhang_fan_threshold", threshold),
                ("overhang_fan_speed", "80"),
            ]);
            let slices = slice_model(&model, &options(), &SliceMonitor::default()).expect("valid");
            let mut out = Vec::new();
            write_plate_gcode(&slices, &model, &mut out, &SliceMonitor::default()).expect("writes");
            String::from_utf8(out).expect("ASCII")
        };

        // Each layer steps out about 0.14 mm: any overhang at all counts
        // at 0%, but not even half of the outer wall hangs out.
        let any = gcode("0%");
        let most = gcode("50%");

        assert!(any.contains(";TYPE:Overhang wall\nM106 S204\n"), "{any}");
        assert!(!most.contains(";TYPE:Overhang wall"));
    }

    #[test]
    fn overhanging_walls_slow_down_by_the_quarter_hanging_out() {
        let model = upside_down_tetrahedron(&[
            ("enable_support", "0"),
            ("enable_overhang_speed", "1"),
            ("overhang_1_4_speed", "0"),
            ("overhang_2_4_speed", "11"),
            ("overhang_3_4_speed", "13"),
            ("overhang_4_4_speed", "17"),
            // The tiny part's layers would otherwise slow everything down.
            ("slow_down_for_layer_cooling", "0"),
        ]);
        let slices = slice_model(&model, &options(), &SliceMonitor::default()).expect("valid");
        let mut out = Vec::new();

        write_plate_gcode(&slices, &model, &mut out, &SliceMonitor::default()).expect("writes");

        // The outer wall's centre sits about 0.07 mm inside the layer
        // below, so about a third of its 0.42 mm hangs out: the second
        // quarter's speed.
        let text = String::from_utf8(out).expect("ASCII");
        assert!(text.contains(" F660\n"), "{text}");
        assert!(!text.contains(" F1020\n"));
    }

    /// The 6 mm tetrahedron flipped point down: its sloping face leans
    /// 54.7 degrees from horizontal. Supports are on, with `settings`.
    /// The G-code a model slices to.
    fn gcode_of(model: &Model) -> String {
        let plate =
            slice_model(model, &options(), &SliceMonitor::default()).expect("the model slices");
        let mut out = Vec::new();
        write_plate_gcode(&plate, model, &mut out, &SliceMonitor::default())
            .expect("the G-code writes");
        String::from_utf8(out).expect("G-code is text")
    }

    #[test]
    fn the_catalogues_defaults_slice_as_leaving_settings_out_does() {
        // Supports are on in each, under the tetrahedron's slopes at a 60
        // degree threshold; the scenarios turn on the features whose
        // settings would otherwise go unused.
        let scenarios: [&[(&str, &str)]; 8] = [
            &[],
            &[("support_type", "tree(auto)")],
            &[("brim_type", "outer_only"), ("skirt_loops", "2")],
            &[("raft_layers", "2")],
            &[("ironing_type", "top"), ("top_shell_layers", "1")],
            &[("fuzzy_skin", "external")],
            &[("wall_generator", "classic"), ("seam_slope_type", "all")],
            &[
                ("enable_overhang_speed", "1"),
                ("reduce_crossing_wall", "1"),
                ("enable_arc_fitting", "1"),
                ("default_acceleration", "5000"),
            ],
        ];
        let models = scenarios
            .iter()
            .map(|scenario| {
                let steep = [("support_threshold_angle", "60")];
                upside_down_tetrahedron(&[&steep[..], scenario].concat())
            })
            .chain([cube_model()]);
        for model in models {
            let filled = Model {
                settings: layerforge_core::catalogue::with_defaults(&model.settings),
                ..model.clone()
            };

            let (bare, full) = (gcode_of(&model), gcode_of(&filled));

            // The first line that differs, rather than two whole files.
            let difference = bare
                .lines()
                .zip(full.lines())
                .enumerate()
                .find(|(_, (a, b))| a != b);
            assert!(
                bare == full,
                "{:?}: first difference {difference:?}",
                model.settings
            );
        }
    }

    fn upside_down_tetrahedron(settings: &[(&str, &str)]) -> Model {
        let vertices = vec![
            Vec3::new(0.0, 0.0, 6.0),
            Vec3::new(6.0, 0.0, 6.0),
            Vec3::new(0.0, 6.0, 6.0),
            Vec3::ZERO,
        ];
        let triangles = vec![[0, 1, 2], [0, 3, 1], [0, 2, 3], [1, 3, 2]];
        let mut model = Model {
            objects: vec![ModelObject::from_mesh(
                "point",
                layerforge_core::TriangleMesh::new(vertices, triangles).expect("valid"),
            )],
            ..Model::default()
        };
        for &(key, value) in [("enable_support", "1")].iter().chain(settings) {
            model
                .settings
                .insert(key, SettingValue::Single(value.into()));
        }
        model
    }

    /// A box part of the given kind from `min` to `max`.
    fn box_part(kind: PartKind, min: Vec3, max: Vec3) -> layerforge_core::ObjectPart {
        let corner = |x: bool, y: bool, z: bool| {
            Vec3::new(
                if x { max.x } else { min.x },
                if y { max.y } else { min.y },
                if z { max.z } else { min.z },
            )
        };
        let vertices = [false, true]
            .iter()
            .flat_map(|&z| {
                [(false, false), (true, false), (true, true), (false, true)]
                    .map(|(x, y)| corner(x, y, z))
            })
            .collect();
        // The cube's faces, wound anticlockwise seen from outside.
        let triangles = vec![
            [0, 2, 1],
            [0, 3, 2],
            [4, 5, 6],
            [4, 6, 7],
            [0, 1, 5],
            [0, 5, 4],
            [1, 2, 6],
            [1, 6, 5],
            [2, 3, 7],
            [2, 7, 6],
            [3, 0, 4],
            [3, 4, 7],
        ];
        layerforge_core::ObjectPart {
            name: format!("{kind:?}"),
            kind,
            mesh: layerforge_core::TriangleMesh::new(vertices, triangles).expect("valid box"),
            settings: Settings::default(),
        }
    }

    /// Total support area over every layer of the first object.
    fn support_area(plate: &SlicedPlate) -> f64 {
        plate.objects[0]
            .supports
            .iter()
            .map(|layer| area(&layer.base) + area(&layer.interface))
            .sum()
    }

    #[test]
    fn blockers_and_enforcers_steer_the_supports() {
        // Automatic support under the whole slope, then none under a
        // blocker over the whole object.
        let auto = upside_down_tetrahedron(&[("support_threshold_angle", "60")]);
        let everywhere =
            support_area(&slice_model(&auto, &options(), &SliceMonitor::default()).expect("valid"));
        assert!(everywhere > 0.0);
        let mut blocked = auto.clone();
        blocked.objects[0].parts.push(box_part(
            PartKind::SupportBlocker,
            Vec3::splat(-1.0),
            Vec3::splat(7.0),
        ));
        assert!(
            support_area(
                &slice_model(&blocked, &options(), &SliceMonitor::default()).expect("valid")
            ) <= 0.0
        );

        // Manual: nothing at Creality's 30 degrees without enforcers, and
        // support only under the enforcer with one over the half x < 3.
        let mut manual = upside_down_tetrahedron(&[("support_type", "normal(manual)")]);
        assert!(
            support_area(
                &slice_model(&manual, &options(), &SliceMonitor::default()).expect("valid")
            ) <= 0.0
        );
        manual.objects[0].parts.push(box_part(
            PartKind::SupportEnforcer,
            Vec3::new(-1.0, -1.0, -1.0),
            Vec3::new(3.0, 7.0, 7.0),
        ));
        let enforced = slice_model(&manual, &options(), &SliceMonitor::default()).expect("valid");
        let half = support_area(&enforced);
        assert!(half > 0.0 && half < everywhere, "{half} {everywhere}");
        let reach = enforced.objects[0]
            .supports
            .iter()
            .flat_map(|layer| layer.base.iter().chain(&layer.interface))
            .flat_map(|region| region.contour.points())
            .map(|point| point.x.to_mm())
            .fold(f64::NEG_INFINITY, f64::max);
        assert!(reach <= 3.0 + 1e-6, "{reach}");
    }

    #[test]
    fn an_upside_down_tetrahedron_gets_supports() {
        // Under a 60 degree threshold.
        let model = upside_down_tetrahedron(&[("support_threshold_angle", "60")]);

        let slices = slice_model(&model, &options(), &SliceMonitor::default()).expect("slices");

        let supports = &slices.objects[0].supports;
        assert_eq!(supports.len(), slices.objects[0].layers.len());
        assert_ne!(supports[0].paths, []);
        assert!(describe_slices(&slices).contains("  Support: "));
        let svg = layer_svg(&slices, Some(1.0)).expect("a layer at 1 mm");
        assert!(svg.contains(r#"class="support""#));
    }

    #[test]
    fn auto_brim_goes_round_slender_objects() {
        let mm = |value| Coord::from_mm(value).expect("in range");
        let square = |side: f64| {
            let corner = |x, y| Point2::from_mm(x, y).expect("in range");
            layerforge_core::union(&[Polygon::new(vec![
                corner(0.0, 0.0),
                corner(side, 0.0),
                corner(side, side),
                corner(0.0, side),
            ])])
        };
        let wall = {
            let corner = |x, y| Point2::from_mm(x, y).expect("in range");
            layerforge_core::union(&[Polygon::new(vec![
                corner(0.0, 0.0),
                corner(100.0, 0.0),
                corner(100.0, 2.0),
                corner(0.0, 2.0),
            ])])
        };

        // A 20 mm cube stands no taller than its base is wide.
        assert!(!needs_brim(&square(20.0), mm(20.0)));
        assert!(needs_brim(&square(5.0), mm(20.0)));
        // A wall 2 mm thick is narrow, however long.
        assert!(needs_brim(&wall, mm(20.0)));
        assert!(!needs_brim(&[], mm(20.0)));
        let mut settings = Settings::default();
        assert!(!auto_brim(&settings));
        settings.insert("brim_type", SettingValue::Single("auto_brim".into()));
        assert!(auto_brim(&settings));
    }

    #[test]
    fn brim_settings_come_from_the_project() {
        let mm = |value| Coord::from_mm(value).expect("in range");
        let mut settings = Settings::default();
        assert_eq!(
            brim_settings(&settings).expect("valid").kind,
            BrimType::None
        );
        settings.insert("brim_type", SettingValue::Single("auto_brim".into()));
        assert_eq!(
            brim_settings(&settings).expect("valid").kind,
            BrimType::None
        );
        for (key, value) in [
            ("brim_type", "brim_ears"),
            ("brim_width", "3"),
            ("brim_object_gap", "0.2"),
            ("brim_ears_max_angle", "100"),
            ("brim_ears_detection_length", "0.5"),
        ] {
            settings.insert(key, SettingValue::Single(value.into()));
        }

        let brim = brim_settings(&settings).expect("valid");

        assert_eq!(
            brim,
            BrimSettings {
                kind: BrimType::Ears,
                width: mm(3.0),
                object_gap: mm(0.2),
                ear_max_angle_deg: 100.0,
                ear_detection_length: mm(0.5),
            }
        );
        settings.insert("brim_width", SettingValue::Single("0".into()));
        assert_eq!(brim_settings(&settings).expect("valid").width, mm(5.0));
        settings.insert("brim_type", SettingValue::Single("sideways".into()));
        assert!(brim_settings(&settings).is_err());
    }

    #[test]
    fn the_plate_gets_brims_and_a_skirt() {
        let mut model = cube_model();
        for (key, value) in [
            ("brim_type", "outer_only"),
            ("brim_width", "2"),
            ("skirt_loops", "2"),
            ("skirt_height", "3"),
        ] {
            model
                .settings
                .insert(key, SettingValue::Single(value.into()));
        }

        let plate = slice_model(&model, &options(), &SliceMonitor::default()).expect("valid");

        assert_ne!(plate.objects[0].brim.loops, []);
        assert_eq!(plate.skirt.len(), 3);
        assert!(plate.skirt.iter().all(|(_, loops)| loops.len() == 2));
        let text = describe_slices(&plate);
        assert!(text.contains("  Brim: "));
        assert!(text.contains("Skirt: 2 loops on 3 layers"));
        let svg = layer_svg(&plate, Some(0.1)).expect("a first layer");
        assert!(svg.contains(r#"class="adhesion""#));
        // The inner loop goes round the brim, which reaches 2.1 mm out:
        // 2 mm from it, plus half the line.
        let skirt = &plate.skirt[0].1[1];
        let left = skirt
            .points
            .iter()
            .map(|point| point.x.to_mm())
            .fold(f64::INFINITY, f64::min);
        assert!((left + 2.1 + 2.0 + 0.21).abs() < 0.01, "{left}");
    }

    #[test]
    fn objects_on_a_raft_are_lifted_over_it() {
        let mut model = cube_model();
        for (key, value) in [
            ("raft_layers", "3"),
            ("initial_layer_print_height", "0.3"),
            ("brim_type", "outer_only"),
            ("skirt_loops", "1"),
        ] {
            model
                .settings
                .insert(key, SettingValue::Single(value.into()));
        }

        let plate = slice_model(&model, &options(), &SliceMonitor::default()).expect("valid");

        let object = &plate.objects[0];
        // Raft layers of 0.3, 0.2 and 0.2 mm, then a 0.1 mm gap.
        let tops: Vec<f64> = object
            .raft
            .iter()
            .map(|(layer, _)| layer.top.to_mm())
            .collect();
        assert_eq!(tops, [0.3, 0.5, 0.7]);
        assert!((object.layers[0].bottom.to_mm() - 0.8).abs() < 1e-9);
        assert!((object.layers[0].height().to_mm() - 0.2).abs() < 1e-9);
        assert_eq!(object.layers.len(), 50);
        // Base below, interface on top, and no brim on a raft.
        assert_ne!(object.raft[0].1.base, []);
        assert_ne!(object.raft[2].1.interface, []);
        assert_eq!(object.brim.loops, []);
        assert!(
            object
                .notes
                .contains(&"objects on a raft get no brim".to_owned())
        );
        // The skirt goes round the raft's first layer, 3.5 mm out from the
        // cube, on the raft's first layer.
        let (skirt_layer, skirt) = &plate.skirt[0];
        assert!((skirt_layer.top.to_mm() - 0.3).abs() < 1e-9);
        let left = skirt[0]
            .points
            .iter()
            .map(|point| point.x.to_mm())
            .fold(f64::INFINITY, f64::min);
        assert!((left + 3.5 + 2.0 + 0.21).abs() < 0.01, "{left}");
        assert!(describe_slices(&plate).contains("  Raft: 3 layers, "));
        let svg = layer_svg(&plate, Some(0.1)).expect("the raft's first layer");
        assert!(svg.contains(r#"class="support""#));
    }

    #[test]
    fn fill_settings_come_from_the_project() {
        let mut settings = Settings::default();
        for (key, value) in [
            ("sparse_infill_density", "25%"),
            ("sparse_infill_pattern", "grid"),
            ("top_surface_pattern", "alignedrectilinear"),
            ("infill_direction", "30"),
            ("top_bottom_infill_wall_overlap", "10%"),
        ] {
            settings.insert(key, SettingValue::Single(value.into()));
        }
        let layer = Layer {
            bottom: Coord::from_units(0),
            top: Coord::from_mm(0.2).expect("in range"),
        };

        let fill = surface_fill(&settings, &layer, false).expect("valid");

        assert_eq!(fill.sparse.pattern, InfillPattern::Grid);
        assert!((fill.sparse.density - 0.25).abs() < 1e-12);
        assert!((fill.sparse.angle_deg - 30.0).abs() < 1e-12);
        assert!((fill.sparse.wall_overlap - DEFAULT_SPARSE_WALL_OVERLAP).abs() < 1e-12);
        assert_eq!(fill.top.pattern, InfillPattern::Rectilinear);
        assert!(!fill.top.alternate);
        assert_eq!(fill.internal_solid.pattern, InfillPattern::Monotonic);
        assert!(fill.internal_solid.alternate);
        assert!((fill.bottom.wall_overlap - 0.1).abs() < 1e-12);
        assert_eq!(unsupported_patterns(&settings), Vec::<String>::new());
    }

    #[test]
    fn ironing_follows_the_settings() {
        let mut model = cube_model();
        for (key, value) in [
            ("ironing_type", "top"),
            ("ironing_flow", "12%"),
            ("ironing_spacing", "0.15"),
            ("ironing_angle", "-1"),
        ] {
            model
                .settings
                .insert(key, SettingValue::Single(value.into()));
        }

        let ironing = ironing_settings(&model.settings).expect("valid");
        let slices = slice_model(&model, &options(), &SliceMonitor::default()).expect("valid");

        assert_eq!(ironing.kind, IroningType::Top);
        assert!((ironing.flow_ratio - 0.12).abs() < 1e-12);
        assert_eq!(ironing.spacing, Coord::from_mm(0.15).expect("in range"));
        assert_eq!(ironing.angle_deg, None);
        assert!(describe_slices(&slices).contains("  Ironing: "));
        model
            .settings
            .insert("ironing_type", SettingValue::Single("everywhere".into()));
        assert!(slice_model(&model, &options(), &SliceMonitor::default()).is_err());
    }

    #[test]
    fn walls_use_the_object_wall_count() {
        let mut model = tetrahedron_model();
        model.objects[0]
            .settings
            .insert("wall_loops", SettingValue::Single("1".into()));

        let slices = slice_model(&model, &options(), &SliceMonitor::default()).expect("valid");

        assert!(
            slices.objects[0].pieces[0]
                .walls
                .iter()
                .all(|walls| walls.loops.len() <= 1)
        );
        assert_eq!(slices.objects[0].pieces[0].walls[0].loops.len(), 1);
    }

    #[test]
    fn svg_above_every_object_is_an_error() {
        let slices =
            slice_model(&tetrahedron_model(), &options(), &SliceMonitor::default()).expect("valid");

        assert!(layer_svg(&slices, Some(50.0)).is_err());
    }

    #[test]
    fn object_below_the_bed_has_no_layers() {
        let mut model = tetrahedron_model();
        for part in &mut model.objects[0].parts {
            part.mesh
                .apply_transform(&layerforge_core::glam::Affine3A::from_translation(
                    Vec3::Z * -10.0,
                ));
        }

        let slices = slice_model(&model, &options(), &SliceMonitor::default()).expect("valid");

        assert!(describe_slices(&slices).contains("No layers"));
    }
}
