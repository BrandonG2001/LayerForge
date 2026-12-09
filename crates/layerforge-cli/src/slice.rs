//! The `slice` subcommand: plan layers, slice every object, summarise the
//! result and optionally draw one layer as SVG.

use std::fmt::Write as _;
use std::path::PathBuf;

use anyhow::{Context, Result, bail};
use clap::Args;
use layerforge_core::{
    AdaptiveLayerSettings, Coord, ExPolygon, Layer, Model, ModelObject, Polygon, Settings,
    adaptive_layers, fixed_layers, slice_object,
};

/// Layer heights used when neither the command line nor the project sets
/// them, in mm.
const DEFAULT_LAYER_HEIGHT: f64 = 0.2;
const DEFAULT_MIN_LAYER_HEIGHT: f64 = 0.08;
const DEFAULT_MAX_LAYER_HEIGHT: f64 = 0.32;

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

/// One object's layers and the regions sliced from each.
pub struct ObjectSlices {
    name: String,
    layers: Vec<Layer>,
    regions: Vec<Vec<ExPolygon>>,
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
            let layers = plan_layers(object, &model.settings, args)?;
            let regions = slice_object(object, &layers)
                .with_context(|| format!("could not slice {}", object.name))?;
            Ok(ObjectSlices {
                name: object.name.clone(),
                layers,
                regions,
            })
        })
        .collect()
}

/// Layers for one object: adaptive when asked for, else fixed. Heights come
/// from the command line, then the project settings, then the defaults.
fn plan_layers(object: &ModelObject, project: &Settings, args: &SliceArgs) -> Result<Vec<Layer>> {
    let setting = |key| {
        project
            .first(key)
            .and_then(|value| value.trim().parse::<f64>().ok())
    };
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
        let regions = object.regions.iter().map(Vec::len).max().unwrap_or(0);
        let holes = object
            .regions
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
        let volume: f64 = object
            .layers
            .iter()
            .zip(&object.regions)
            .map(|(layer, regions)| {
                layer.height().to_mm() * regions.iter().map(ExPolygon::area_mm2).sum::<f64>()
            })
            .sum();
        let _ = writeln!(text, "  Sliced volume: {volume:.3} mm^3");
    }
    text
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
    let regions: Vec<&ExPolygon> = slices
        .iter()
        .filter_map(|object| {
            let index = object
                .layers
                .iter()
                .position(|layer| layer.bottom.to_mm() <= z && z < layer.top.to_mm())?;
            Some(&object.regions[index])
        })
        .flatten()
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
            r##"<g transform="scale(1,-1)" fill="#4a90d9" stroke="#1d3d5c" "##,
            r#"stroke-width="0.05" fill-rule="evenodd">"#,
            "\n"
        ),
        x = min_x - margin,
        y = -(max_y + margin),
        w = width,
        h = height,
        z = z,
    );
    for region in regions {
        svg.push_str("<path d=\"");
        for polygon in std::iter::once(&region.contour).chain(&region.holes) {
            push_path(&mut svg, polygon);
        }
        svg.push_str("\"/>\n");
    }
    svg.push_str("</g>\n</svg>\n");
    Ok(svg)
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
             Sliced volume: 35.990 mm^3\n"
        );
    }

    #[test]
    fn svg_draws_the_middle_layer_with_y_up() {
        let slices = slice_model(&tetrahedron_model(), &args()).expect("valid");

        let svg = layer_svg(&slices, None).expect("a layer at 3 mm");

        assert!(svg.starts_with("<svg xmlns=\"http://www.w3.org/2000/svg\""));
        assert!(svg.contains("<title>Layer at 3.000 mm</title>"));
        assert!(svg.contains("scale(1,-1)"));
        assert_eq!(svg.matches("<path ").count(), 1);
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
