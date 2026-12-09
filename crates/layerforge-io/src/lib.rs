//! Model file import and export for LayerForge.
//!
//! [`read_model`] picks a loader from the file extension. Format-specific
//! `parse_*` functions work on in-memory data so they can be tested without
//! touching the file system.

mod error;
mod obj;
mod stl;
mod threemf;

use std::path::Path;
use std::str::FromStr;

use layerforge_core::{Model, ModelObject, TriangleMesh};

pub use error::IoError;
pub use obj::{parse_obj, read_obj};
pub use stl::{parse_stl, read_stl, write_binary_stl};
pub use threemf::{parse_3mf, read_3mf, write_3mf};

/// Load a model file, choosing the format from its extension.
///
/// Supported extensions (case-insensitive): `stl`, `obj`, `3mf`. STL and OBJ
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
    let extension = path
        .extension()
        .and_then(|extension| extension.to_str())
        .map(str::to_ascii_lowercase)
        .unwrap_or_default();
    match extension.as_str() {
        "stl" => Ok(single_object(path, read_stl(path)?)),
        "obj" => Ok(single_object(path, read_obj(path)?)),
        "3mf" => read_3mf(path),
        _ => Err(IoError::UnsupportedFormat { extension }),
    }
}

/// Wrap a mesh as a one-object model named after the file.
fn single_object(path: &Path, mesh: TriangleMesh) -> Model {
    let name = path
        .file_stem()
        .map(|stem| stem.to_string_lossy().into_owned())
        .unwrap_or_default();
    Model {
        objects: vec![ModelObject { name, mesh }],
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
    fn read_model_dispatches_each_format_case_insensitively() {
        for name in ["missing.STL", "missing.Obj", "missing.3MF"] {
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
