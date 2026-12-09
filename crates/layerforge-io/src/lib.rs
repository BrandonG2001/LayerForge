//! Model file import and export for LayerForge.
//!
//! [`read_model`] picks a loader from the file extension. Format-specific
//! functions work on in-memory bytes so they can be tested without touching
//! the file system.

mod error;
mod stl;

use std::path::Path;

use layerforge_core::TriangleMesh;

pub use error::IoError;
pub use stl::{parse_stl, read_stl, write_binary_stl};

/// Load a model file, choosing the format from its extension.
///
/// Supported extensions (case-insensitive): `stl`.
///
/// # Arguments
///
/// * `path` - Path to the model file.
///
/// # Returns
///
/// The model as a welded triangle mesh.
///
/// # Errors
///
/// Returns [`IoError::UnsupportedFormat`] for an unknown or missing extension,
/// and any error from the format's loader.
pub fn read_model(path: &Path) -> Result<TriangleMesh, IoError> {
    let extension = path
        .extension()
        .and_then(|extension| extension.to_str())
        .map(str::to_ascii_lowercase)
        .unwrap_or_default();
    match extension.as_str() {
        "stl" => read_stl(path),
        _ => Err(IoError::UnsupportedFormat { extension }),
    }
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
    fn read_model_dispatches_stl_case_insensitively() {
        let result = read_model(Path::new("does-not-exist.STL"));

        assert!(matches!(result, Err(IoError::Read { .. })));
    }
}
