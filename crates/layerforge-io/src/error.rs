//! Error type for `layerforge-io`.

use std::io;
use std::path::PathBuf;

use layerforge_core::CoreError;
use thiserror::Error;

/// Errors from reading or writing model files.
#[derive(Debug, Error)]
pub enum IoError {
    /// The file could not be read.
    #[error("failed to read {}", path.display())]
    Read {
        /// The file that failed.
        path: PathBuf,
        /// The underlying operating-system error.
        #[source]
        source: io::Error,
    },
    /// The file or stream could not be written.
    #[error("failed to write model data")]
    Write(#[from] io::Error),
    /// The file extension does not match a supported format.
    #[error("unsupported model format '{extension}'")]
    UnsupportedFormat {
        /// The lowercase extension, empty if the path had none.
        extension: String,
    },
    /// The data is too short to be either kind of STL.
    #[error("file is not an STL: {actual_bytes} bytes is too short")]
    NotStl {
        /// Size of the data.
        actual_bytes: usize,
    },
    /// A binary STL is shorter than its triangle count requires.
    #[error(
        "binary STL declares {triangle_count} triangles ({expected_bytes} bytes) \
         but has only {actual_bytes} bytes"
    )]
    TruncatedStl {
        /// Triangle count from the file header.
        triangle_count: u32,
        /// Size the header implies.
        expected_bytes: u64,
        /// Size of the data.
        actual_bytes: usize,
    },
    /// An ASCII STL facet is malformed.
    #[error("ASCII STL facet {facet}: {reason}")]
    AsciiStl {
        /// Zero-based index of the facet being read.
        facet: usize,
        /// What was wrong.
        reason: &'static str,
    },
    /// A mesh has more triangles than a binary STL can hold.
    #[error(
        "mesh has {triangle_count} triangles; binary STL holds at most {}",
        u32::MAX
    )]
    TooManyTrianglesForStl {
        /// Number of triangles in the mesh.
        triangle_count: usize,
    },
    /// The loaded geometry is invalid.
    #[error(transparent)]
    Mesh(#[from] CoreError),
}
