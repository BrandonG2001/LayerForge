//! `layerforge` command-line entry point.

use std::fmt::Write as _;
use std::path::{Path, PathBuf};

use anyhow::{Context, Result};
use clap::{Parser, Subcommand};
use layerforge_core::{Model, TriangleMesh};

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
        /// Model file to inspect (.stl, .obj or .3mf).
        path: PathBuf,
    },
}

/// Parse the command line and run the chosen subcommand.
///
/// # Errors
///
/// Returns an error, printed by the runtime with its context chain, if the
/// subcommand fails.
fn main() -> Result<()> {
    match Cli::parse().command {
        Command::Info { path } => print!("{}", info(&path)?),
    }
    Ok(())
}

/// Load `path` and describe it.
fn info(path: &Path) -> Result<String> {
    let model = layerforge_io::read_model(path)
        .with_context(|| format!("could not load {}", path.display()))?;
    Ok(describe_model(&model))
}

/// Human-readable summary of every object in a model.
fn describe_model(model: &Model) -> String {
    let mut text = format!("Objects: {}\n", model.objects.len());
    for (index, object) in model.objects.iter().enumerate() {
        // `write!` into a String cannot fail; `let _ =` discards the `Ok(())`.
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
    use layerforge_core::ModelObject;
    use layerforge_core::glam::{Affine3A, Vec3};

    use super::*;

    const CLOSED: [[u32; 3]; 4] = [[0, 2, 1], [0, 1, 3], [0, 3, 2], [1, 2, 3]];

    fn tetrahedron(triangles: &[[u32; 3]]) -> TriangleMesh {
        let vertices = vec![Vec3::ZERO, Vec3::X * 6.0, Vec3::Y * 6.0, Vec3::Z * 6.0];
        TriangleMesh::new(vertices, triangles.to_vec()).expect("valid tetrahedron")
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
        let model = Model {
            objects: vec![
                ModelObject {
                    name: "left".into(),
                    mesh: tetrahedron(&CLOSED),
                },
                ModelObject {
                    name: "right".into(),
                    mesh: tetrahedron(&CLOSED),
                },
            ],
        };

        let text = describe_model(&model);

        assert!(text.starts_with("Objects: 2\n\n[1] left\n  Triangles: 4\n"));
        assert!(text.contains("\n[2] right\n"));
    }

    #[test]
    fn info_adds_path_to_load_errors() {
        let error = info(Path::new("missing.stl")).expect_err("file does not exist");

        assert!(format!("{error:#}").starts_with("could not load missing.stl: failed to read"));
    }
}
