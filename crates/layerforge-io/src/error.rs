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
    /// The output file could not be created.
    #[error("failed to create {}", path.display())]
    Create {
        /// The file that failed.
        path: PathBuf,
        /// The underlying operating-system error.
        #[source]
        source: io::Error,
    },
    /// A stream or archive entry could not be read or written.
    #[error("I/O error while reading or writing model data")]
    Io(#[from] io::Error),
    /// A 3MF file is not a valid ZIP archive, or an entry could not be
    /// opened.
    #[error("invalid 3MF archive")]
    Zip(#[from] zip::result::ZipError),
    /// A 3MF part is not well-formed XML.
    #[error("malformed XML in 3MF part")]
    Xml(#[from] quick_xml::Error),
    /// A 3MF element is missing a required attribute or has an invalid one.
    #[error("missing or invalid '{attribute}' on 3MF <{element}>")]
    ThreeMfAttribute {
        /// Element name.
        element: &'static str,
        /// Attribute name.
        attribute: &'static str,
    },
    /// A 3MF model declares a unit LayerForge does not know.
    #[error("unknown 3MF unit '{unit}'")]
    ThreeMfUnit {
        /// The declared unit.
        unit: String,
    },
    /// A 3MF part referenced by the package is missing.
    #[error("3MF part '{path}' is missing")]
    ThreeMfMissingPart {
        /// Part path inside the archive.
        path: String,
    },
    /// A 3MF build item or component refers to an object that does not exist.
    #[error("3MF object {id} is missing from part '{part}'")]
    ThreeMfMissingObject {
        /// The referenced object id.
        id: u32,
        /// Part that should hold it.
        part: String,
    },
    /// A 3MF element is never closed.
    #[error("3MF <{element}> is never closed")]
    ThreeMfUnclosed {
        /// Element name.
        element: &'static str,
    },
    /// 3MF components nest too deeply, usually because they form a cycle.
    #[error("3MF components nest more than {max_depth} levels deep (possible cycle)")]
    ThreeMfComponentDepth {
        /// The nesting limit.
        max_depth: usize,
    },
    /// A 3MF part decompresses to more than the supported size.
    #[error("3MF part '{path}' exceeds {max_bytes} bytes")]
    ThreeMfPartTooLarge {
        /// Part path inside the archive.
        path: String,
        /// The size limit.
        max_bytes: u64,
    },
    /// An OBJ line is malformed.
    #[error("OBJ line {line}: {reason}")]
    ObjLine {
        /// One-based line number.
        line: usize,
        /// What was wrong.
        reason: &'static str,
    },
    /// A project's `project_settings.config` is not a JSON object.
    #[error("invalid project settings: {0}")]
    ProjectSettingsJson(#[from] serde_json::Error),
    /// A project setting is neither a string nor a list of strings.
    #[error("project setting '{key}' is not text or a list of text")]
    ProjectSettingValue {
        /// The setting's name.
        key: String,
    },
    /// The data is not a STEP exchange file.
    #[error("not a valid STEP file")]
    StepSyntax,
    /// The STEP file uses a length unit LayerForge does not know.
    #[error("unsupported STEP length unit '{unit}'")]
    StepUnit {
        /// The unit name or SI prefix as written in the file.
        unit: String,
    },
    /// A STEP shell's geometry could not be converted for tessellation.
    #[error("STEP shell #{id} cannot be converted: {reason}")]
    StepShell {
        /// The shell's entity number in the file.
        id: u64,
        /// What the kernel reported.
        reason: String,
    },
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
