//! The `slice` subcommand: plan layers, slice every object, summarise the
//! result and optionally draw one layer as SVG.

use std::collections::BTreeMap;
use std::fmt::Write as _;
use std::path::PathBuf;

use anyhow::{Context, Result, bail};
use clap::Args;
use layerforge_core::{
    AdaptiveLayerSettings, Coord, ExPolygon, Layer, LayerSurfaces, Model, ModelObject, Polygon,
    Settings, ShellSettings, SlicedObject, adaptive_layers, classify_regions, fixed_layers,
    slice_object_regions,
};
use layerforge_path::{
    Flow, SeamSettings, WallLoop, WallSettings, Walls, generate_layer_walls, place_layer_seams,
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
/// Steepest overhang, in degrees from vertical, printed without support.
const MAX_OVERHANG_ANGLE_DEG: f64 = 45.0;
/// Walls and line widths used when the settings do not give them: wall
/// count, nozzle diameter and line width in mm.
const DEFAULT_WALL_LOOPS: usize = 2;
const DEFAULT_NOZZLE_DIAMETER: f64 = 0.4;
const DEFAULT_LINE_WIDTH: f64 = 0.42;
/// Largest distance in mm a slice outline may move when simplified.
const DEFAULT_RESOLUTION: f64 = 0.012;

/// Options of `layerforge slice`. Doc comments become `--help` text.
#[derive(Debug, Args)]
pub struct SliceArgs {
    /// Model file to slice (.stl, .obj, .3mf or .step).
    pub input: PathBuf,
    /// Layer height in mm [default: the project's, else 0.2].
    #[arg(long)]
    pub layer_height: Option<f64>,
    /// First layer height in mm [default: the project's, else the layer height].
    #[arg(long)]
    pub first_layer_height: Option<f64>,
    /// Use adaptive layer heights, keeping the stair-step on sloped surfaces
    /// under this many mm (for example 0.05). Layers stay within the
    /// project's minimum and maximum layer heights, else 0.08 to 0.32 mm.
    #[arg(long)]
    pub adaptive: Option<f64>,
    /// Draw one layer of every object to this SVG file.
    #[arg(long)]
    pub svg: Option<PathBuf>,
    /// Height in mm of the layer to draw [default: half the tallest object].
    #[arg(long, requires = "svg")]
    pub svg_z: Option<f64>,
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
    /// Walls of each layer, around the whole object.
    walls: Vec<Walls>,
}

/// Slice every object in the model.
///
/// # Errors
///
/// Returns an error for invalid layer heights or geometry outside the
/// supported coordinate range.
pub fn slice_model(model: &Model, args: &SliceArgs) -> Result<Vec<ObjectSlices>> {
    model
        .objects
        .iter()
        .map(|object| {
            let object_settings = object.region_settings(&model.settings, &[]);
            let layers = plan_layers(object, &object_settings, args)?;
            let resolution = Coord::from_mm(
                number(&object_settings, "resolution").unwrap_or(DEFAULT_RESOLUTION),
            )?;
            let sliced = slice_object_regions(object, &layers, resolution)
                .with_context(|| format!("could not slice {}", object.name))?;
            let shells = sliced
                .regions()
                .iter()
                .map(|parts| shell_settings(&object.region_settings(&model.settings, parts)))
                .collect::<Result<Vec<_>>>()?;
            let surfaces = classify_regions(&layers, &sliced, &shells, MAX_OVERHANG_ANGLE_DEG)?;
            let region_labels = sliced
                .regions()
                .iter()
                .map(|parts| region_label(object, parts))
                .collect();
            // Walls follow the object's outline, so they use its settings;
            // modifiers do not change them.
            let wall_settings = layers
                .iter()
                .enumerate()
                .map(|(index, layer)| wall_settings(&object_settings, layer, index == 0))
                .collect::<Result<Vec<_>>>()?;
            let mut walls = generate_layer_walls(sliced.outline(), &wall_settings);
            place_layer_seams(&mut walls, &seam_settings(&object_settings)?);
            Ok(ObjectSlices {
                name: object.name.clone(),
                layers,
                sliced,
                region_labels,
                surfaces,
                walls,
            })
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
    let nozzle = number(settings, "nozzle_diameter").unwrap_or(DEFAULT_NOZZLE_DIAMETER);
    let width_of = |key: &str| {
        let value = settings.first(key)?.trim();
        let width = match value.strip_suffix('%') {
            Some(percent) => percent.trim().parse::<f64>().ok()? * nozzle / 100.0,
            None => value.parse::<f64>().ok()?,
        };
        (width > 0.0).then_some(width)
    };
    let width = first_layer
        .then(|| width_of("initial_layer_line_width"))
        .flatten()
        .or_else(|| width_of(key))
        .or_else(|| width_of("line_width"))
        .unwrap_or(DEFAULT_LINE_WIDTH);
    Ok(Coord::from_mm(width)?)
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
        loops: number(settings, "wall_loops").unwrap_or(DEFAULT_WALL_LOOPS),
        outer: flow("outer_wall_line_width")?,
        inner: flow("inner_wall_line_width")?,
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

/// Layers for one object: adaptive when asked for, else fixed. Heights come
/// from the command line, then the object's settings (over the project's),
/// then the defaults.
fn plan_layers(object: &ModelObject, settings: &Settings, args: &SliceArgs) -> Result<Vec<Layer>> {
    let setting = |key| number::<f64>(settings, key);
    let layer_height = args
        .layer_height
        .or_else(|| setting("layer_height"))
        .unwrap_or(DEFAULT_LAYER_HEIGHT);
    let first_layer_height = args
        .first_layer_height
        .or_else(|| setting("initial_layer_print_height"))
        .unwrap_or(layer_height);
    let mesh = object.printable_mesh()?;
    let top = mesh
        .bounding_box()
        .map_or(0.0, |bounds| f64::from(bounds.max.z));
    let layers = match args.adaptive {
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
pub fn describe_slices(slices: &[ObjectSlices]) -> String {
    let mut text = String::new();
    for object in slices {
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
        let wall_loops = object.walls.iter().flat_map(|walls| &walls.loops);
        let (loop_count, wall_length) = wall_loops.fold((0, 0.0), |(count, length), wall| {
            (count + 1, length + wall.path.length_mm())
        });
        let infill_area: f64 = object
            .walls
            .iter()
            .map(|walls| area(&walls.infill_area))
            .sum();
        let _ = writeln!(
            text,
            "  Walls: {loop_count} loops, {wall_length:.1} mm of line"
        );
        let _ = writeln!(
            text,
            "  Area inside the walls over all layers: {infill_area:.1} mm^2"
        );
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
    text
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
pub fn layer_svg(slices: &[ObjectSlices], z_mm: Option<f64>) -> Result<String> {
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
    if regions.is_empty() {
        bail!("no object has a layer at {z} mm");
    }
    let points = regions
        .iter()
        .flat_map(|region| region.contour.points())
        .map(|point| (point.x.to_mm(), point.y.to_mm()));
    let (min_x, min_y, max_x, max_y) = points.fold(
        (
            f64::INFINITY,
            f64::INFINITY,
            f64::NEG_INFINITY,
            f64::NEG_INFINITY,
        ),
        |(x0, y0, x1, y1), (x, y)| (x0.min(x), y0.min(y), x1.max(x), y1.max(y)),
    );
    let margin = 1.0;
    let (width, height) = (max_x - min_x + 2.0 * margin, max_y - min_y + 2.0 * margin);
    let mut svg = format!(
        concat!(
            r#"<svg xmlns="http://www.w3.org/2000/svg" width="{w:.3}mm" height="{h:.3}mm" "#,
            r#"viewBox="{x:.3} {y:.3} {w:.3} {h:.3}">"#,
            "\n<title>Layer at {z:.3} mm</title>\n",
            // SVG's Y axis points down; flip it so the drawing matches the bed.
            r#"<g transform="scale(1,-1)" stroke-width="0.05" fill-rule="evenodd">"#,
            "\n"
        ),
        x = min_x - margin,
        y = -(max_y + margin),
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
    let walls: Vec<&WallLoop> = picked
        .iter()
        .flat_map(|&(object, index)| &object.walls[index].loops)
        .collect();
    push_walls(&mut svg, &walls);
    svg.push_str("</g>\n</svg>\n");
    Ok(svg)
}

/// Append wall loops to an SVG, drawn as wide as their beads, and a dot at
/// each loop's seam.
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
    // A dot where each wall loop starts and ends.
    let mut seams = String::new();
    for seam in walls.iter().filter_map(|wall| wall.seam()) {
        let _ = write!(
            seams,
            r#"<circle cx="{:.4}" cy="{:.4}" r="0.25"/>"#,
            seam.x.to_mm(),
            seam.y.to_mm()
        );
    }
    if !seams.is_empty() {
        let _ = writeln!(
            svg,
            r##"<g class="seam" fill="#e84393" stroke="none">{seams}</g>"##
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

/// Append one closed polygon as SVG path commands.
fn push_path(svg: &mut String, polygon: &Polygon) {
    for (index, point) in polygon.points().iter().enumerate() {
        let command = if index == 0 { 'M' } else { 'L' };
        let _ = write!(
            svg,
            "{command}{:.4} {:.4} ",
            point.x.to_mm(),
            point.y.to_mm()
        );
    }
    svg.push('Z');
}

#[cfg(test)]
mod tests {
    use layerforge_core::SettingValue;
    use layerforge_core::glam::Vec3;

    use super::*;
    use crate::tests::tetrahedron_model;

    fn args() -> SliceArgs {
        SliceArgs {
            input: PathBuf::new(),
            layer_height: None,
            first_layer_height: None,
            adaptive: None,
            svg: None,
            svg_z: None,
        }
    }

    #[test]
    fn layer_heights_come_from_arguments_then_project_then_defaults() {
        let mut model = tetrahedron_model();
        let object = &model.objects[0];

        let defaults = plan_layers(object, &model.settings, &args()).expect("valid");
        model
            .settings
            .insert("layer_height", SettingValue::Single("0.3".into()));
        let project = plan_layers(object, &model.settings, &args()).expect("valid");
        let explicit = SliceArgs {
            layer_height: Some(0.5),
            first_layer_height: Some(0.4),
            ..args()
        };
        let command_line = plan_layers(object, &model.settings, &explicit).expect("valid");

        // The tetrahedron is 6 mm tall.
        assert_eq!(defaults.len(), 30);
        assert_eq!(project.len(), 20);
        assert_eq!(command_line[0].height().to_mm(), 0.4);
        assert_eq!(command_line[1].height().to_mm(), 0.5);
    }

    #[test]
    fn adaptive_layers_use_the_cusp_argument() {
        let model = tetrahedron_model();
        let adaptive = SliceArgs {
            adaptive: Some(0.05),
            ..args()
        };

        let layers = plan_layers(&model.objects[0], &model.settings, &adaptive).expect("valid");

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
        let zero = SliceArgs {
            layer_height: Some(0.0),
            ..args()
        };

        assert!(slice_model(&model, &zero).is_err());
    }

    #[test]
    fn slices_are_summarised() {
        let slices = slice_model(&tetrahedron_model(), &args()).expect("valid");

        let text = describe_slices(&slices);

        // Slicing each layer at its middle slightly underestimates a shape
        // that narrows upwards: 35.99 against the exact 36 mm^3.
        assert_eq!(
            text,
            "tet\n  Layers:  30 (0.200 to 0.200 mm)\n  Most regions in a layer: 1, holes: 0\n  \
             Sliced volume: 35.990 mm^3\n  Walls: 46 loops, 374.4 mm of line\n  \
             Area inside the walls over all layers: 31.6 mm^2\n  \
             Surface area over all layers (mm^2):\n    \
             sparse         71.0\n    internal-solid 75.3\n    bottom         17.4\n    \
             bridge         0.0\n    top            16.2\n    overhang       0.0\n"
        );
    }

    #[test]
    fn svg_draws_the_middle_layer_with_y_up() {
        let slices = slice_model(&tetrahedron_model(), &args()).expect("valid");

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

        let slices = slice_model(&model, &args()).expect("valid");
        let text = describe_slices(&slices);

        assert_eq!(
            slices[0].region_labels,
            ["object settings", "dense (top_shell_layers)"]
        );
        assert!(text.contains(
            "  Setting regions: 2
    object settings: "
        ));
        assert!(text.contains("    dense (top_shell_layers): "));
        // The regions together make up the whole object.
        let whole = volume(&slices[0].layers, |index| {
            area(&slices[0].sliced.outline()[index])
        });
        let parts: f64 = (0..2)
            .map(|region| {
                volume(&slices[0].layers, |index| {
                    area(slices[0].sliced.area(index, region))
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

        let slices = slice_model(&model, &args()).expect("valid");

        assert_eq!(slices[0].layers.len(), 20);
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
        let slices = slice_model(&model, &args()).expect("valid");

        // Every outer wall starts at its back (largest Y).
        for outer in slices[0]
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
        assert!(slice_model(&model, &args()).is_err());
    }

    #[test]
    fn walls_use_the_object_wall_count() {
        let mut model = tetrahedron_model();
        model.objects[0]
            .settings
            .insert("wall_loops", SettingValue::Single("1".into()));

        let slices = slice_model(&model, &args()).expect("valid");

        assert!(slices[0].walls.iter().all(|walls| walls.loops.len() <= 1));
        assert_eq!(slices[0].walls[0].loops.len(), 1);
    }

    #[test]
    fn svg_above_every_object_is_an_error() {
        let slices = slice_model(&tetrahedron_model(), &args()).expect("valid");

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

        let slices = slice_model(&model, &args()).expect("valid");

        assert!(describe_slices(&slices).contains("No layers"));
    }
}
