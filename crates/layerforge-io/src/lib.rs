//! Model file import and export for LayerForge.
//!
//! [`read_model`] and [`write_model`] pick a format from the file extension. Format-specific
//! `parse_*` functions work on in-memory data so they can be tested without
//! touching the file system.

mod error;
mod obj;
mod project;
#[cfg(feature = "step")]
mod step;
mod stl;
mod threemf;

use std::fs::File;
use std::io::{BufWriter, Write};
use std::path::Path;
use std::str::FromStr;

use layerforge_core::{Model, ModelObject, TriangleMesh};

pub use error::IoError;
pub use obj::{parse_obj, read_obj};
#[cfg(feature = "step")]
pub use step::{parse_step, read_step};
pub use stl::{parse_stl, read_stl, write_binary_stl};
pub use threemf::{parse_3mf, read_3mf, write_3mf};

/// Load a model file, choosing the format from its extension.
///
/// Supported extensions (case-insensitive): `stl`, `obj`, `3mf`, and with
/// the `step` feature (on by default) `step` and `stp`. STL, OBJ and STEP
/// files load as one object named after the file.
///
/// # Arguments
///
/// * `path` - Path to the model file.
///
/// # Returns
///
/// The model's objects, in millimetres.
///
/// # Errors
///
/// Returns [`IoError::UnsupportedFormat`] for an unknown or missing extension,
/// and any error from the format's loader.
pub fn read_model(path: &Path) -> Result<Model, IoError> {
    let extension = lowercase_extension(path);
    match extension.as_str() {
        "stl" => Ok(single_object(path, read_stl(path)?)),
        "obj" => Ok(single_object(path, read_obj(path)?)),
        "3mf" => read_3mf(path),
        #[cfg(feature = "step")]
        "step" | "stp" => Ok(single_object(path, read_step(path)?)),
        _ => Err(IoError::UnsupportedFormat { extension }),
    }
}

/// Save a model, choosing the format from the file extension.
///
/// Supported extensions (case-insensitive): `3mf`, which keeps objects,
/// parts, plates and settings as a slicer project, and `stl`, which merges
/// every object's normal parts into one mesh.
///
/// # Arguments
///
/// * `path` - Destination file; it is created or overwritten.
/// * `model` - The model to save.
///
/// # Errors
///
/// Returns [`IoError::UnsupportedFormat`] for an unknown or missing extension
/// (checked before the file is created).
/// Returns [`IoError::Create`] if the file cannot be created, and any error
/// from the format's writer.
pub fn write_model(path: &Path, model: &Model) -> Result<(), IoError> {
    let extension = lowercase_extension(path);
    if !matches!(extension.as_str(), "stl" | "3mf") {
        return Err(IoError::UnsupportedFormat { extension });
    }
    let file = File::create(path).map_err(|source| IoError::Create {
        path: path.to_path_buf(),
        source,
    })?;
    let mut writer = BufWriter::new(file);
    if extension == "3mf" {
        write_3mf(model, &mut writer)?;
    } else {
        let mut merged = TriangleMesh::default();
        for object in &model.objects {
            merged.append(&object.printable_mesh()?)?;
        }
        write_binary_stl(&merged, &mut writer)?;
    }
    writer.flush()?;
    Ok(())
}

/// The path's extension in lower case, or empty if it has none.
fn lowercase_extension(path: &Path) -> String {
    path.extension()
        .and_then(|extension| extension.to_str())
        .map(str::to_ascii_lowercase)
        .unwrap_or_default()
}

/// Wrap a mesh as a one-object model named after the file.
fn single_object(path: &Path, mesh: TriangleMesh) -> Model {
    let name = path
        .file_stem()
        .map(|stem| stem.to_string_lossy().into_owned())
        .unwrap_or_default();
    Model {
        objects: vec![ModelObject::from_mesh(name, mesh)],
        ..Model::default()
    }
}

/// Parse an ASCII number token, as found in text formats.
pub(crate) fn parse_ascii_number<T: FromStr>(token: &[u8]) -> Option<T> {
    std::str::from_utf8(token).ok()?.parse().ok()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn read_model_rejects_unknown_extension() {
        let result = read_model(Path::new("part.xyz"));

        assert!(matches!(
            result,
            Err(IoError::UnsupportedFormat { extension }) if extension == "xyz"
        ));
    }

    #[test]
    fn read_model_rejects_missing_extension() {
        let result = read_model(Path::new("part"));

        assert!(matches!(
            result,
            Err(IoError::UnsupportedFormat { extension }) if extension.is_empty()
        ));
    }

    #[test]
    fn write_model_rejects_unsupported_extension_before_creating() {
        let result = write_model(Path::new("out.obj"), &Model::default());

        assert!(matches!(
            result,
            Err(IoError::UnsupportedFormat { extension }) if extension == "obj"
        ));
    }

    #[test]
    fn write_model_reports_uncreatable_path() {
        for name in ["no/such/dir/out.STL", "no/such/dir/out.3mf"] {
            let result = write_model(Path::new(name), &Model::default());

            assert!(matches!(result, Err(IoError::Create { .. })), "{name}");
        }
    }

    #[test]
    fn read_model_dispatches_each_format_case_insensitively() {
        let names = ["missing.STL", "missing.Obj", "missing.3MF"];
        // `cfg!` is a compile-time bool, so both branches type-check.
        let step_names: &[&str] = if cfg!(feature = "step") {
            &["missing.Step", "missing.stp"]
        } else {
            &[]
        };
        for name in names.iter().chain(step_names) {
            let result = read_model(Path::new(name));

            assert!(matches!(result, Err(IoError::Read { .. })), "{name}");
        }
    }

    #[test]
    fn single_object_is_named_after_file() {
        let model = single_object(Path::new("dir/bracket v2.stl"), TriangleMesh::default());

        assert_eq!(model.objects[0].name, "bracket v2");
    }

    #[test]
    fn parse_ascii_number_rejects_non_numbers() {
        assert_eq!(parse_ascii_number::<f32>(b"2.5e1"), Some(25.0));
        assert_eq!(parse_ascii_number::<i64>(b"-3"), Some(-3));
        assert_eq!(parse_ascii_number::<f32>(b"x"), None);
        assert_eq!(parse_ascii_number::<f32>(&[0xff]), None);
    }
}
