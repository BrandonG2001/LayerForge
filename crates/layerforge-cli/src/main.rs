//! `layerforge` command-line entry point.

use std::fmt::Write as _;
use std::path::{Path, PathBuf};

use anyhow::{Context, Result};
use clap::{Parser, Subcommand};
use layerforge_core::glam::Vec3;
use layerforge_core::{Model, ModelObject, RepairReport, TriangleMesh};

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
}

/// Parse the command line and run the chosen subcommand.
///
/// # Errors
///
/// Returns an error, printed by the runtime with its context chain, if the
/// subcommand fails.
fn main() -> Result<()> {
    let report = match Cli::parse().command {
        Command::Info { path } => describe_model(&load(&path)?),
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
    };
    print!("{report}");
    Ok(())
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

/// Repair every object in place and describe what changed.
fn repair_model(model: &mut Model) -> String {
    let mut text = String::new();
    for object in &mut model.objects {
        let report = object.mesh.repair();
        // `write!` into a String cannot fail; `let _ =` discards the `Ok(())`.
        let _ = writeln!(text, "{}: {}", object.name, describe_repair(&report));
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

/// Cut every object at `height` mm, keeping each non-empty piece as an
/// object named `<name> (below)` or `<name> (above)`.
fn cut_model(model: &Model, height: f32) -> Result<Model> {
    let origin = Vec3::new(0.0, 0.0, height);
    let mut objects = Vec::with_capacity(model.objects.len() * 2);
    for object in &model.objects {
        let (below, above) = object
            .mesh
            .cut_by_plane(origin, Vec3::Z)
            .with_context(|| format!("could not cut {}", object.name))?;
        for (mesh, side) in [(below, "below"), (above, "above")] {
            if !mesh.is_empty() {
                objects.push(ModelObject {
                    name: format!("{} ({side})", object.name),
                    mesh,
                });
            }
        }
    }
    Ok(Model { objects })
}

/// Human-readable summary of every object in a model.
fn describe_model(model: &Model) -> String {
    let mut text = format!("Objects: {}\n", model.objects.len());
    for (index, object) in model.objects.iter().enumerate() {
        let _ = writeln!(text, "\n[{}] {}", index + 1, object.name);
        text.push_str(&describe_mesh(&object.mesh));
    }
    text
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
    use layerforge_core::glam::Affine3A;

    use super::*;

    const CLOSED: [[u32; 3]; 4] = [[0, 2, 1], [0, 1, 3], [0, 3, 2], [1, 2, 3]];

    fn tetrahedron(triangles: &[[u32; 3]]) -> TriangleMesh {
        let vertices = vec![Vec3::ZERO, Vec3::X * 6.0, Vec3::Y * 6.0, Vec3::Z * 6.0];
        TriangleMesh::new(vertices, triangles.to_vec()).expect("valid tetrahedron")
    }

    fn model(mesh: TriangleMesh) -> Model {
        Model {
            objects: vec![ModelObject {
                name: "tet".into(),
                mesh,
            }],
        }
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
        two.objects.push(ModelObject {
            name: "right".into(),
            mesh: tetrahedron(&CLOSED),
        });

        let text = describe_model(&two);

        assert!(text.starts_with("Objects: 2\n\n[1] tet\n  Triangles: 4\n"));
        assert!(text.contains("\n[2] right\n"));
    }

    #[test]
    fn repair_model_fills_hole_and_reports_it() {
        let mut open = model(tetrahedron(&CLOSED[..3]));

        let text = repair_model(&mut open);

        assert_eq!(text, "tet: 1 holes filled\n");
        assert!(open.objects[0].mesh.edge_report().is_watertight());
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
        let total: f64 = cut.objects.iter().map(|object| object.mesh.volume()).sum();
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
}
