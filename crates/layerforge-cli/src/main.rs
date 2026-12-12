//! `layerforge` command-line entry point.

use std::fmt::Write as _;
use std::fs;
use std::path::{Path, PathBuf};

use anyhow::{Context, Result};
use clap::{Args, Parser, Subcommand};
use layerforge_core::glam::Vec3;
use layerforge_core::{
    Model, ModelObject, ObjectPart, PartKind, Plate, RepairReport, TriangleMesh,
};
use layerforge_slicer::{
    SliceMonitor, SliceOptions, SlicedPlate, describe_slices, gcode_notes, layer_svg, slice_model,
    write_plate_gcode,
};

/// LayerForge 3D print slicer.
#[derive(Debug, Parser)]
#[command(version, about, arg_required_else_help = true)]
struct Cli {
    #[command(subcommand)]
    command: Command,
}

/// Subcommands. Doc comments on variants become `--help` text.
#[derive(Debug, Subcommand)]
enum Command {
    /// Load a model and print each object's size, volume and mesh checks.
    Info {
        /// Model file to inspect (.stl, .obj, .3mf or .step).
        path: PathBuf,
    },
    /// Repair every object (holes, flipped and duplicate triangles) and save
    /// the result.
    Repair {
        /// Model file to repair (.stl, .obj, .3mf or .step).
        input: PathBuf,
        /// Where to save the repaired model (.3mf or .stl).
        output: PathBuf,
    },
    /// Cut every object at a height and save the pieces as separate objects.
    Cut {
        /// Model file to cut (.stl, .obj, .3mf or .step).
        input: PathBuf,
        /// Cut height in millimetres above the bed (Z).
        #[arg(long)]
        height: f32,
        /// Where to save the pieces (.3mf keeps them as separate objects).
        output: PathBuf,
    },
    /// Slice every object into layers, summarise them and optionally draw
    /// one layer as SVG.
    Slice(SliceArgs),
}

/// Options of `layerforge slice`. Doc comments become `--help` text.
#[derive(Debug, Args)]
struct SliceArgs {
    /// Model file to slice (.stl, .obj, .3mf or .step).
    input: PathBuf,
    /// Layer height in mm [default: the project's, else 0.2].
    #[arg(long)]
    layer_height: Option<f64>,
    /// First layer height in mm [default: the project's, else the layer height].
    #[arg(long)]
    first_layer_height: Option<f64>,
    /// Use adaptive layer heights, keeping the stair-step on sloped surfaces
    /// under this many mm (for example 0.05). Layers stay within the
    /// project's minimum and maximum layer heights, else 0.08 to 0.32 mm.
    #[arg(long)]
    adaptive: Option<f64>,
    /// Draw one layer of every object to this SVG file.
    #[arg(long)]
    svg: Option<PathBuf>,
    /// Height in mm of the layer to draw [default: half the tallest object].
    #[arg(long, requires = "svg")]
    svg_z: Option<f64>,
    /// Write G-code for the whole plate to this file.
    #[arg(long)]
    gcode: Option<PathBuf>,
    /// Slice this plate of a project, counting from 1 [default: the first].
    #[arg(long, default_value_t = 1)]
    plate: usize,
}

impl SliceArgs {
    /// The layer heights asked for, as the slicer takes them.
    fn options(&self) -> SliceOptions {
        SliceOptions {
            layer_height: self.layer_height,
            first_layer_height: self.first_layer_height,
            adaptive: self.adaptive,
        }
    }
}

/// Parse the command line and run the chosen subcommand.
///
/// # Errors
///
/// Returns an error, printed by the runtime with its context chain, if the
/// subcommand fails.
fn main() -> Result<()> {
    let report = match Cli::parse().command {
        Command::Info { path } => describe_model(&load(&path)?)?,
        Command::Repair { input, output } => {
            let mut model = load(&input)?;
            let report = repair_model(&mut model);
            save(&output, &model)?;
            report
        }
        Command::Cut {
            input,
            height,
            output,
        } => {
            let model = cut_model(&load(&input)?, height)?;
            save(&output, &model)?;
            format!(
                "Saved {} pieces to {}\n",
                model.objects.len(),
                output.display()
            )
        }
        Command::Slice(args) => {
            let mut model = plate_model(load(&args.input)?, args.plate)?;
            // What the settings panel shows for anything left unset.
            model.settings = layerforge_core::catalogue::with_defaults(&model.settings);
            let slices = slice_model(&model, &args.options(), &SliceMonitor::default())?;
            if let Some(path) = &args.svg {
                fs::write(path, layer_svg(&slices, args.svg_z)?)
                    .with_context(|| format!("could not write {}", path.display()))?;
            }
            let mut report = describe_slices(&slices);
            if let Some(path) = &args.gcode {
                report.push_str(&write_gcode(&slices, &model, path)?);
            }
            report
        }
    };
    print!("{report}");
    Ok(())
}

/// Write a sliced plate's G-code to `path` and describe it: totals, then
/// a note for each setting not followed.
fn write_gcode(slices: &SlicedPlate, model: &Model, path: &Path) -> Result<String> {
    let file =
        fs::File::create(path).with_context(|| format!("could not create {}", path.display()))?;
    let summary = write_plate_gcode(slices, model, file, &SliceMonitor::default())
        .with_context(|| format!("could not write {}", path.display()))?;
    let mut report = format!(
        "G-code: {} layers, about {}, {:.2} m ({:.1} g) of filament, {:.1} m printed, \
         {:.1} m of travel, written to {}\n",
        summary.layers,
        summary.print_time(),
        summary.filament_mm / 1000.0,
        summary.filament_g,
        summary.extruded_mm / 1000.0,
        summary.travel_mm / 1000.0,
        path.display()
    );
    for note in gcode_notes(&model.settings) {
        // Writing to a `String` cannot fail.
        let _ = writeln!(report, "  Note: {note}");
    }
    Ok(report)
}

/// Load a model, adding the path to any error.
fn load(path: &Path) -> Result<Model> {
    layerforge_io::read_model(path).with_context(|| format!("could not load {}", path.display()))
}

/// Save a model, adding the path to any error.
fn save(path: &Path, model: &Model) -> Result<()> {
    layerforge_io::write_model(path, model)
        .with_context(|| format!("could not save {}", path.display()))
}

/// Repair every part in place and describe what changed, one line per part
/// (labelled `object / part` when an object has several).
fn repair_model(model: &mut Model) -> String {
    let mut text = String::new();
    for object in &mut model.objects {
        let several = object.parts.len() > 1;
        for part in &mut object.parts {
            let report = describe_repair(&part.mesh.repair());
            // `write!` into a String cannot fail; `let _ =` discards the `Ok(())`.
            let _ = if several {
                writeln!(text, "{} / {}: {report}", object.name, part.name)
            } else {
                writeln!(text, "{}: {report}", object.name)
            };
        }
    }
    text
}

/// One-line summary of a repair.
fn describe_repair(report: &RepairReport) -> String {
    let changes = [
        (report.degenerate_removed, "degenerate triangles removed"),
        (report.duplicates_removed, "duplicate triangles removed"),
        (report.triangles_flipped, "triangles flipped"),
        (report.holes_filled, "holes filled"),
        (report.inverted_shells_fixed, "inside-out shells fixed"),
    ];
    let mut parts: Vec<String> = changes
        .iter()
        .filter(|(count, _)| *count > 0)
        .map(|(count, what)| format!("{count} {what}"))
        .collect();
    if parts.is_empty() {
        parts.push("no changes needed".to_owned());
    }
    let edges = &report.remaining;
    if !edges.is_watertight() {
        parts.push(format!(
            "still {} open, {} non-manifold, {} flipped edges",
            edges.boundary_edges, edges.non_manifold_edges, edges.misoriented_edges
        ));
    }
    parts.join(", ")
}

/// Cut every object at `height` mm into objects named `<name> (below)` and
/// `<name> (above)`. Each part is cut, keeping its kind and settings; a
/// piece with no printed geometry is dropped. Pieces stay on their object's
/// plate, and project settings are kept.
fn cut_model(model: &Model, height: f32) -> Result<Model> {
    let origin = Vec3::new(0.0, 0.0, height);
    let mut objects = Vec::with_capacity(model.objects.len() * 2);
    // `pieces[i]` lists the new indices of the pieces of object `i`.
    let mut pieces = Vec::with_capacity(model.objects.len());
    for object in &model.objects {
        let mut below = ModelObject {
            name: format!("{} (below)", object.name),
            parts: Vec::new(),
            settings: object.settings.clone(),
        };
        let mut above = ModelObject {
            name: format!("{} (above)", object.name),
            ..below.clone()
        };
        for part in &object.parts {
            let (behind, in_front) = part
                .mesh
                .cut_by_plane(origin, Vec3::Z)
                .with_context(|| format!("could not cut {} / {}", object.name, part.name))?;
            for (piece, mesh) in [(&mut below, behind), (&mut above, in_front)] {
                if !mesh.is_empty() {
                    piece.parts.push(ObjectPart {
                        mesh,
                        ..part.clone()
                    });
                }
            }
        }
        let mut indices = Vec::with_capacity(2);
        for piece in [below, above] {
            if piece.parts.iter().any(|part| part.kind == PartKind::Normal) {
                indices.push(objects.len());
                objects.push(piece);
            }
        }
        pieces.push(indices);
    }
    let plates = model
        .plates
        .iter()
        .map(|plate| Plate {
            objects: plate
                .objects
                .iter()
                .flat_map(|&index| pieces.get(index).into_iter().flatten().copied())
                .collect(),
            ..plate.clone()
        })
        .collect();
    Ok(Model {
        objects,
        plates,
        settings: model.settings.clone(),
    })
}

/// One plate of a project as a model of its own: its objects, in plate
/// order, and the project's settings. A model without plates is one plate.
///
/// # Errors
///
/// Returns an error when the project has no plate `number` (counted from 1).
fn plate_model(mut model: Model, number: usize) -> Result<Model> {
    let count = model.plates.len().max(1);
    let index = number
        .checked_sub(1)
        .filter(|&index| index < count)
        .with_context(|| format!("there is no plate {number}; the project has {count}"))?;
    if model.plates.is_empty() {
        return Ok(model);
    }
    let plate = model.plates.swap_remove(index);
    // `mem::take` moves each object out, leaving an empty one behind, so
    // nothing is copied.
    let objects: Vec<ModelObject> = plate
        .objects
        .iter()
        .filter_map(|&object| model.objects.get_mut(object).map(std::mem::take))
        .collect();
    Ok(Model {
        plates: vec![Plate {
            objects: (0..objects.len()).collect(),
            ..plate
        }],
        objects,
        settings: model.settings,
    })
}

/// Human-readable summary of a model: project settings and plates when
/// present, then each object's printed geometry and its other parts.
fn describe_model(model: &Model) -> Result<String> {
    let mut text = String::new();
    let project = [
        ("Printer", "printer_settings_id"),
        ("Process", "print_settings_id"),
        ("Filament", "filament_settings_id"),
    ];
    for (label, key) in project {
        if let Some(value) = model.settings.first(key) {
            let _ = writeln!(text, "{label}: {value}");
        }
    }
    if !model.plates.is_empty() {
        let _ = writeln!(text, "Plates:  {}", model.plates.len());
    }
    let _ = writeln!(text, "Objects: {}", model.objects.len());
    for (index, object) in model.objects.iter().enumerate() {
        let _ = writeln!(text, "\n[{}] {}", index + 1, object.name);
        text.push_str(&describe_mesh(&object.printable_mesh()?));
        for part in &object.parts {
            if let Some(kind) = special_part_label(part.kind) {
                let _ = writeln!(text, "  {kind}: {}", part.name);
            }
        }
    }
    Ok(text)
}

/// Label for a part that is not printed geometry, or `None` for a normal part.
fn special_part_label(kind: PartKind) -> Option<&'static str> {
    match kind {
        PartKind::Normal => None,
        PartKind::NegativeVolume => Some("Negative volume"),
        PartKind::Modifier => Some("Modifier"),
        PartKind::SupportBlocker => Some("Support blocker"),
        PartKind::SupportEnforcer => Some("Support enforcer"),
    }
}

/// Human-readable summary of one mesh, indented under its object.
fn describe_mesh(mesh: &TriangleMesh) -> String {
    let mut text = format!(
        "  Triangles: {}\n  Vertices:  {}\n",
        mesh.triangle_count(),
        mesh.vertex_count()
    );
    if let Some(bounds) = mesh.bounding_box() {
        let [x, y, z] = bounds.size().to_array();
        let _ = writeln!(text, "  Size:      {x:.3} x {y:.3} x {z:.3} mm");
    }
    let parts = mesh.split_into_parts().len();
    if parts > 1 {
        let _ = writeln!(text, "  Parts:     {parts} separate shells");
    }
    let edges = mesh.edge_report();
    if edges.is_watertight() {
        let _ = writeln!(text, "  Volume:    {:.3} mm^3", mesh.volume());
        let _ = writeln!(text, "  Mesh:      watertight ({} edges)", edges.edge_count);
    } else {
        let _ = writeln!(
            text,
            "  Mesh:      needs repair: {} open, {} non-manifold, {} flipped edges",
            edges.boundary_edges, edges.non_manifold_edges, edges.misoriented_edges
        );
    }
    text
}

#[cfg(test)]
mod tests {
    use clap::CommandFactory;
    use layerforge_core::SettingValue;
    use layerforge_core::glam::Affine3A;

    use super::*;

    const CLOSED: [[u32; 3]; 4] = [[0, 2, 1], [0, 1, 3], [0, 3, 2], [1, 2, 3]];

    fn tetrahedron(triangles: &[[u32; 3]]) -> TriangleMesh {
        let vertices = vec![Vec3::ZERO, Vec3::X * 6.0, Vec3::Y * 6.0, Vec3::Z * 6.0];
        TriangleMesh::new(vertices, triangles.to_vec()).expect("valid tetrahedron")
    }

    fn model(mesh: TriangleMesh) -> Model {
        Model {
            objects: vec![ModelObject::from_mesh("tet", mesh)],
            ..Model::default()
        }
    }

    /// A tetrahedron object with a modifier part, on plate 1 of a project.
    fn project() -> Model {
        let mut project = model(tetrahedron(&CLOSED));
        project.objects[0].parts.push(ObjectPart {
            name: "dense".into(),
            kind: PartKind::Modifier,
            mesh: tetrahedron(&CLOSED),
            ..ObjectPart::default()
        });
        project.plates.push(Plate {
            objects: vec![0],
            ..Plate::default()
        });
        project.settings.insert(
            "printer_settings_id",
            SettingValue::Single("Ender-3 V3 KE".into()),
        );
        project
    }

    #[test]
    fn cli_definition_is_valid() {
        Cli::command().debug_assert();
    }

    #[test]
    fn info_subcommand_takes_a_path() {
        let cli = Cli::try_parse_from(["layerforge", "info", "part.stl"]).expect("valid args");

        assert!(matches!(cli.command, Command::Info { path } if path == Path::new("part.stl")));
    }

    #[test]
    fn cut_subcommand_needs_a_height() {
        let missing = Cli::try_parse_from(["layerforge", "cut", "in.stl", "out.3mf"]);
        let given =
            Cli::try_parse_from(["layerforge", "cut", "in.stl", "--height", "2.5", "out.3mf"])
                .expect("valid args");

        assert!(missing.is_err());
        assert!(
            matches!(given.command, Command::Cut { height, .. } if (height - 2.5).abs() < f32::EPSILON)
        );
    }

    #[test]
    fn describe_watertight_mesh_reports_volume() {
        let text = describe_mesh(&tetrahedron(&CLOSED));

        assert_eq!(
            text,
            "  Triangles: 4\n  Vertices:  4\n  Size:      6.000 x 6.000 x 6.000 mm\n\
             \x20 Volume:    36.000 mm^3\n  Mesh:      watertight (6 edges)\n"
        );
    }

    #[test]
    fn describe_open_mesh_reports_repair_need() {
        let text = describe_mesh(&tetrahedron(&CLOSED[..3]));

        assert!(text.contains("needs repair: 3 open, 0 non-manifold, 0 flipped edges"));
        assert!(!text.contains("Volume"));
    }

    #[test]
    fn describe_reports_separate_shells() {
        let mut mesh = tetrahedron(&CLOSED);
        let mut moved = tetrahedron(&CLOSED);
        moved.apply_transform(&Affine3A::from_translation(Vec3::X * 50.0));
        mesh.append(&moved).expect("small meshes fit");

        let text = describe_mesh(&mesh);

        assert!(text.contains("Parts:     2 separate shells"));
    }

    #[test]
    fn describe_model_lists_each_object() {
        let mut two = model(tetrahedron(&CLOSED));
        two.objects
            .push(ModelObject::from_mesh("right", tetrahedron(&CLOSED)));

        let text = describe_model(&two).expect("small meshes merge");

        assert!(text.starts_with("Objects: 2\n\n[1] tet\n  Triangles: 4\n"));
        assert!(text.contains("\n[2] right\n"));
    }

    #[test]
    fn repair_model_fills_hole_and_reports_it() {
        let mut open = model(tetrahedron(&CLOSED[..3]));

        let text = repair_model(&mut open);

        assert_eq!(text, "tet: 1 holes filled\n");
        assert!(open.objects[0].parts[0].mesh.edge_report().is_watertight());
    }

    #[test]
    fn repair_model_reports_clean_mesh() {
        let text = repair_model(&mut model(tetrahedron(&CLOSED)));

        assert_eq!(text, "tet: no changes needed\n");
    }

    #[test]
    fn cut_model_names_both_pieces() {
        let cut = cut_model(&model(tetrahedron(&CLOSED)), 3.0).expect("valid cut");

        let names: Vec<&str> = cut
            .objects
            .iter()
            .map(|object| object.name.as_str())
            .collect();
        assert_eq!(names, ["tet (below)", "tet (above)"]);
        let total: f64 = cut
            .objects
            .iter()
            .map(|object| object.parts[0].mesh.volume())
            .sum();
        assert!((total - 36.0).abs() < 1e-3);
    }

    #[test]
    fn cut_model_drops_empty_pieces() {
        let cut = cut_model(&model(tetrahedron(&CLOSED)), 100.0).expect("valid cut");

        assert_eq!(cut.objects.len(), 1);
        assert_eq!(cut.objects[0].name, "tet (below)");
    }

    #[test]
    fn load_adds_path_to_errors() {
        let error = load(Path::new("missing.stl")).expect_err("file does not exist");

        assert!(format!("{error:#}").starts_with("could not load missing.stl: failed to read"));
    }

    #[test]
    fn describe_model_shows_project_and_special_parts() {
        let text = describe_model(&project()).expect("small meshes merge");

        assert!(text.starts_with(
            "Printer: Ender-3 V3 KE
Plates:  1
Objects: 1
"
        ));
        // Only the normal part counts towards the printed geometry.
        assert!(text.contains(
            "  Triangles: 4
"
        ));
        assert!(text.ends_with(
            "  Modifier: dense
"
        ));
    }

    #[test]
    fn repair_model_labels_parts_of_multi_part_objects() {
        let text = repair_model(&mut project());

        assert_eq!(
            text,
            "tet / tet: no changes needed
tet / dense: no changes needed
"
        );
    }

    #[test]
    fn a_plate_is_sliced_on_its_own() {
        let object = |name: &str| ModelObject::from_mesh(name, TriangleMesh::default());
        let project = Model {
            objects: vec![object("a"), object("b"), object("c")],
            plates: vec![
                Plate {
                    objects: vec![1],
                    ..Plate::default()
                },
                Plate {
                    name: "second".into(),
                    objects: vec![2, 0],
                    ..Plate::default()
                },
            ],
            ..Model::default()
        };

        let second = plate_model(project.clone(), 2).expect("plate 2 exists");

        let names: Vec<&str> = second.objects.iter().map(|o| o.name.as_str()).collect();
        assert_eq!(names, ["c", "a"]);
        assert_eq!(second.plates[0].objects, [0, 1]);
        assert_eq!(second.plates[0].name, "second");
        assert!(plate_model(project, 3).is_err());
        let loose = Model {
            objects: vec![object("a")],
            ..Model::default()
        };
        assert_eq!(plate_model(loose.clone(), 1).expect("one plate"), loose);
        assert!(plate_model(loose, 0).is_err());
    }

    #[test]
    fn cut_model_keeps_parts_plates_and_settings() {
        let cut = cut_model(&project(), 3.0).expect("valid cut");

        assert_eq!(cut.objects.len(), 2);
        for piece in &cut.objects {
            let kinds: Vec<PartKind> = piece.parts.iter().map(|part| part.kind).collect();
            assert_eq!(kinds, [PartKind::Normal, PartKind::Modifier]);
        }
        assert_eq!(cut.plates[0].objects, [0, 1]);
        assert_eq!(cut.settings, project().settings);
    }
}
