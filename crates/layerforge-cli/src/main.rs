//! `layerforge` command-line entry point.

use std::fmt::Write as _;
use std::path::{Path, PathBuf};

use anyhow::{Context, Result};
use clap::{Parser, Subcommand};
use layerforge_core::TriangleMesh;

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
    /// Load a model and print its size, volume and mesh checks.
    Info {
        /// Model file to inspect (.stl).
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
    let mesh = layerforge_io::read_model(path)
        .with_context(|| format!("could not load {}", path.display()))?;
    Ok(describe(&mesh))
}

/// Human-readable summary of a mesh.
fn describe(mesh: &TriangleMesh) -> String {
    let mut text = format!(
        "Triangles: {}\nVertices:  {}\n",
        mesh.triangle_count(),
        mesh.vertex_count()
    );
    // `write!` into a String cannot fail; `let _ =` discards the `Ok(())`.
    if let Some(bounds) = mesh.bounding_box() {
        let [x, y, z] = bounds.size().to_array();
        let _ = writeln!(text, "Size:      {x:.3} x {y:.3} x {z:.3} mm");
    }
    let edges = mesh.edge_report();
    if edges.is_watertight() {
        let _ = writeln!(text, "Volume:    {:.3} mm^3", mesh.volume());
        let _ = writeln!(text, "Mesh:      watertight ({} edges)", edges.edge_count);
    } else {
        let _ = writeln!(
            text,
            "Mesh:      needs repair: {} open, {} non-manifold, {} flipped edges",
            edges.boundary_edges, edges.non_manifold_edges, edges.misoriented_edges
        );
    }
    text
}

#[cfg(test)]
mod tests {
    use clap::CommandFactory;
    use layerforge_core::glam::Vec3;

    use super::*;

    fn tetrahedron(triangles: Vec<[u32; 3]>) -> TriangleMesh {
        let vertices = vec![Vec3::ZERO, Vec3::X * 6.0, Vec3::Y * 6.0, Vec3::Z * 6.0];
        TriangleMesh::new(vertices, triangles).expect("valid tetrahedron")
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
        let mesh = tetrahedron(vec![[0, 2, 1], [0, 1, 3], [0, 3, 2], [1, 2, 3]]);

        let text = describe(&mesh);

        assert_eq!(
            text,
            "Triangles: 4\nVertices:  4\nSize:      6.000 x 6.000 x 6.000 mm\n\
             Volume:    36.000 mm^3\nMesh:      watertight (6 edges)\n"
        );
    }

    #[test]
    fn describe_open_mesh_reports_repair_need() {
        let mesh = tetrahedron(vec![[0, 2, 1], [0, 1, 3], [0, 3, 2]]);

        let text = describe(&mesh);

        assert!(text.contains("needs repair: 3 open, 0 non-manifold, 0 flipped edges"));
        assert!(!text.contains("Volume"));
    }

    #[test]
    fn info_adds_path_to_load_errors() {
        let error = info(Path::new("missing.stl")).expect_err("file does not exist");

        assert!(format!("{error:#}").starts_with("could not load missing.stl: failed to read"));
    }
}
