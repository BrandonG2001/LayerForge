//! STEP (ISO 10303-21) import through the `truck` CAD kernel.
//!
//! STEP stores exact surfaces (planes, cylinders, B-splines), so each shell is
//! tessellated to triangles here. The file's length unit is read from its
//! `LENGTH_UNIT` record and converted to millimetres. Assembly placements are
//! not applied: every solid loads where its own definition puts it.

use std::borrow::Cow;
use std::fs;
use std::path::Path;

use layerforge_core::TriangleMesh;
use layerforge_core::glam::Vec3;
use rayon::prelude::*;
use truck_meshalgo::prelude::*;
use truck_stepio::r#in::Table;

use crate::IoError;

/// Largest gap allowed between a curved surface and its triangles, in mm.
/// Well below the smallest feature a nozzle can print.
const CHORD_TOLERANCE_MM: f64 = 0.01;

/// Points of neighbouring faces closer than this, in mm, are the same vertex.
/// Faces are tessellated one by one, so their shared rims match only to
/// rounding error.
const WELD_TOLERANCE_MM: f64 = 1e-6;

/// Read a STEP file from disk.
///
/// # Arguments
///
/// * `path` - Path to the `.step` or `.stp` file.
///
/// # Returns
///
/// Every shell in the file, tessellated and merged into one mesh in mm.
///
/// # Errors
///
/// Returns [`IoError::Read`] if the file cannot be read, and any error from
/// [`parse_step`].
pub fn read_step(path: &Path) -> Result<TriangleMesh, IoError> {
    let bytes = fs::read(path).map_err(|source| IoError::Read {
        path: path.to_path_buf(),
        source,
    })?;
    parse_step(&bytes)
}

/// Parse STEP data and tessellate its shells.
///
/// Shells are tessellated in parallel to within 0.01 mm of the exact surface.
///
/// # Arguments
///
/// * `bytes` - The whole STEP file.
///
/// # Returns
///
/// Every shell merged into one mesh, in millimetres.
///
/// # Errors
///
/// Returns [`IoError::StepSyntax`] if the data is not a STEP exchange file,
/// [`IoError::StepUnit`] for a length unit other than metric, inch or foot,
/// [`IoError::StepShell`] if a shell's geometry cannot be converted, and
/// [`IoError::Mesh`] if the result is not a valid mesh.
///
/// # Examples
///
/// ```
/// let result = layerforge_io::parse_step(b"not a STEP file");
/// assert!(matches!(result, Err(layerforge_io::IoError::StepSyntax)));
/// ```
pub fn parse_step(bytes: &[u8]) -> Result<TriangleMesh, IoError> {
    // STEP is 7-bit text (other characters are `\X\` escapes); lossy decoding
    // only borrows (`Cow::Borrowed`) when the input is valid UTF-8.
    let text: Cow<'_, str> = String::from_utf8_lossy(bytes);
    let scale_to_mm = length_unit_scale(&text)?;
    let table = Table::from_step(&text).ok_or(IoError::StepSyntax)?;

    // `shell` is a HashMap keyed by entity number; sorting makes the triangle
    // order the same on every run.
    let mut shells: Vec<_> = table.shell.iter().collect();
    shells.sort_unstable_by_key(|(id, _)| **id);
    let meshes = shells
        .par_iter()
        .map(|(id, shell)| {
            let exact = table
                .to_compressed_shell(shell)
                .map_err(|error| IoError::StepShell {
                    id: **id,
                    reason: format!("{error:?}"),
                })?;
            let polygon = exact
                .robust_triangulation(CHORD_TOLERANCE_MM / scale_to_mm)
                .to_polygon();
            polygon_to_mesh(polygon, scale_to_mm)
        })
        .collect::<Result<Vec<_>, _>>()?;

    let mut merged = TriangleMesh::default();
    for mesh in &meshes {
        merged.append(mesh)?;
    }
    Ok(merged)
}

/// Convert one tessellated shell to a mesh in millimetres.
fn polygon_to_mesh(mut polygon: PolygonMesh, scale_to_mm: f64) -> Result<TriangleMesh, IoError> {
    polygon
        .put_together_same_attrs(WELD_TOLERANCE_MM / scale_to_mm)
        .remove_degenerate_faces()
        .remove_unused_attrs();
    #[allow(clippy::cast_possible_truncation)] // mm values fit f32 precision for printing
    let vertices = polygon
        .positions()
        .iter()
        .map(|point| {
            Vec3::new(
                (point.x * scale_to_mm) as f32,
                (point.y * scale_to_mm) as f32,
                (point.z * scale_to_mm) as f32,
            )
        })
        .collect();
    // An index past u32::MAX saturates, and `TriangleMesh::new` then rejects
    // it as out of range.
    let triangles = polygon
        .faces()
        .triangle_iter()
        .map(|corners| corners.map(|corner| u32::try_from(corner.pos).unwrap_or(u32::MAX)))
        .collect();
    Ok(TriangleMesh::new(vertices, triangles)?)
}

/// Millimetres per file unit, from the file's `LENGTH_UNIT` record.
///
/// A conversion-based unit (inch, foot) wins over plain SI units, because its
/// definition refers to an SI unit that also carries `LENGTH_UNIT`. A file
/// with no length unit is taken to be in millimetres.
fn length_unit_scale(text: &str) -> Result<f64, IoError> {
    let mut si_scale = None;
    for record in records_containing(text, "LENGTH_UNIT(") {
        if let Some(name) = argument_after(record, "CONVERSION_BASED_UNIT(") {
            let name = name.trim_matches('\'').to_ascii_uppercase();
            return match name.as_str() {
                "INCH" | "IN" => Ok(25.4),
                "FOOT" | "FT" => Ok(304.8),
                "MILLIMETRE" | "MILLIMETER" | "MM" => Ok(1.0),
                _ => Err(IoError::StepUnit { unit: name }),
            };
        }
        if si_scale.is_none() {
            if let Some(prefix) = argument_after(record, "SI_UNIT(") {
                si_scale = Some(match prefix {
                    "$" => 1000.0,
                    ".KILO." => 1e6,
                    ".DECI." => 100.0,
                    ".CENTI." => 10.0,
                    ".MILLI." => 1.0,
                    ".MICRO." => 1e-3,
                    ".NANO." => 1e-6,
                    _ => {
                        return Err(IoError::StepUnit {
                            unit: prefix.to_owned(),
                        });
                    }
                });
            }
        }
    }
    Ok(si_scale.unwrap_or(1.0))
}

/// Every `;`-terminated record of `text` that contains `needle`.
fn records_containing<'a>(text: &'a str, needle: &'a str) -> impl Iterator<Item = &'a str> {
    text.match_indices(needle).map(move |(position, _)| {
        let start = text[..position].rfind(';').map_or(0, |end| end + 1);
        let end = text[position..]
            .find(';')
            .map_or(text.len(), |offset| position + offset);
        &text[start..end]
    })
}

/// The first argument of the call `opening` (e.g. `"SI_UNIT("`) in `record`,
/// trimmed of whitespace.
fn argument_after<'a>(record: &'a str, opening: &str) -> Option<&'a str> {
    let rest = &record[record.find(opening)? + opening.len()..];
    let end = rest.find([',', ')'])?;
    Some(rest[..end].trim())
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A 10 mm cube as written by a CAD program: units, one closed shell of
    /// six planar faces.
    const CUBE_STEP: &str = include_str!("../tests/data/cube.step");

    /// A 40 x 30 x 10 mm block with a 5 mm radius bore and one 2 mm fillet:
    /// cylindrical and toroidal faces. Exact volume 11180.27 mm^3.
    const BLOCK_STEP: &[u8] = include_bytes!("../tests/data/block.step");

    #[test]
    fn cube_loads_closed_with_its_volume() {
        let mesh = parse_step(CUBE_STEP.as_bytes()).expect("valid STEP");

        assert!(mesh.edge_report().is_watertight());
        assert!((mesh.volume() - 1000.0).abs() < 1e-3);
        let size = mesh.bounding_box().expect("not empty").size();
        assert!((size - Vec3::splat(10.0)).abs().max_element() < 1e-4);
    }

    #[test]
    fn curved_faces_stay_within_tolerance() {
        let mesh = parse_step(BLOCK_STEP).expect("valid STEP");

        assert!(mesh.edge_report().is_watertight());
        // Chords cut inside convex curves and outside the concave bore, so
        // the volume lands within a few mm^3 of the exact value.
        assert!((mesh.volume() - 11_180.27).abs() < 5.0, "{}", mesh.volume());
        // Euler characteristic of a closed surface with one through hole is 0,
        // so no vertex is left unused: V = E - F.
        let edges = mesh.edge_report().edge_count;
        assert_eq!(mesh.vertex_count() + mesh.triangle_count(), edges);
    }

    #[test]
    fn inch_files_are_scaled_to_millimetres() {
        let inches = CUBE_STEP.replace(
            "SI_UNIT(.MILLI.,.METRE.)",
            "CONVERSION_BASED_UNIT('INCH',#9999)",
        );

        let mesh = parse_step(inches.as_bytes()).expect("valid STEP");

        assert!((mesh.volume() - 1000.0 * 25.4_f64.powi(3)).abs() < 1.0);
    }

    #[test]
    fn length_unit_scale_reads_si_prefixes() {
        let record =
            |unit: &str| format!("#1=(LENGTH_UNIT()NAMED_UNIT(*)SI_UNIT({unit},.METRE.));");

        assert_eq!(length_unit_scale(&record(".MILLI.")).ok(), Some(1.0));
        assert_eq!(length_unit_scale(&record(" .CENTI. ")).ok(), Some(10.0));
        assert_eq!(length_unit_scale(&record("$")).ok(), Some(1000.0));
        assert!(matches!(
            length_unit_scale(&record(".EXA.")),
            Err(IoError::StepUnit { unit }) if unit == ".EXA."
        ));
    }

    #[test]
    fn length_unit_scale_prefers_conversion_based_units() {
        let text = "#1=(LENGTH_UNIT()NAMED_UNIT(*)SI_UNIT(.MILLI.,.METRE.));\n\
                    #2=(CONVERSION_BASED_UNIT('inch',#3)LENGTH_UNIT()NAMED_UNIT(#4));";

        assert_eq!(length_unit_scale(text).ok(), Some(25.4));
    }

    #[test]
    fn length_unit_scale_rejects_unknown_conversions() {
        let text = "#2=(CONVERSION_BASED_UNIT('FURLONG',#3)LENGTH_UNIT()NAMED_UNIT(#4));";

        assert!(matches!(
            length_unit_scale(text),
            Err(IoError::StepUnit { unit }) if unit == "FURLONG"
        ));
    }

    #[test]
    fn length_unit_defaults_to_millimetres() {
        assert_eq!(
            length_unit_scale("#1=CARTESIAN_POINT('',(0.,0.,0.));").ok(),
            Some(1.0)
        );
    }

    #[test]
    fn garbage_is_a_syntax_error() {
        assert!(matches!(
            parse_step(b"\xff\xfe nonsense"),
            Err(IoError::StepSyntax)
        ));
    }
}
