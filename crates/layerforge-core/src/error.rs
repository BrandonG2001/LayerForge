//! Error type for `layerforge-core`.

use thiserror::Error;

/// Errors produced by core geometry operations.
///
/// `#[derive(Error)]` from `thiserror` generates the `std::error::Error` and
/// `Display` impls; each `#[error("...")]` string becomes the message.
#[derive(Debug, Clone, PartialEq, Error)]
pub enum CoreError {
    /// A millimetre value was NaN or infinite.
    #[error("coordinate {value_mm} mm is not a finite number")]
    NonFiniteCoordinate {
        /// The rejected value, in millimetres.
        value_mm: f64,
    },
    /// A millimetre value was outside `±MAX_ABS_MM`.
    #[error("coordinate {value_mm} mm is outside the supported range of +/-{max_abs_mm} mm")]
    CoordinateOutOfRange {
        /// The rejected value, in millimetres.
        value_mm: f64,
        /// The largest supported magnitude, in millimetres.
        max_abs_mm: f64,
    },
    /// A mesh vertex had a NaN or infinite component.
    #[error("vertex {index} has a non-finite coordinate")]
    NonFiniteVertex {
        /// Index of the vertex (or triangle corner, for triangle soups).
        index: usize,
    },
    /// A triangle referred to a vertex that does not exist.
    #[error(
        "triangle {triangle} refers to vertex {index}, but the mesh has {vertex_count} vertices"
    )]
    VertexIndexOutOfRange {
        /// Index of the offending triangle.
        triangle: usize,
        /// The out-of-range vertex index.
        index: u32,
        /// Number of vertices in the mesh.
        vertex_count: usize,
    },
    /// A mesh had more corners than 32-bit vertex indices can address.
    #[error(
        "mesh has {corner_count} triangle corners; at most {} are supported",
        u32::MAX
    )]
    MeshTooLarge {
        /// Number of triangle corners in the input.
        corner_count: usize,
    },
    /// A triangle index passed to a mesh operation does not exist.
    #[error("triangle {triangle} does not exist; the mesh has {triangle_count} triangles")]
    TriangleIndexOutOfRange {
        /// The requested triangle index.
        triangle: usize,
        /// Number of triangles in the mesh.
        triangle_count: usize,
    },
    /// A plane or direction was given with a zero-length or non-finite normal.
    #[error("normal vector has zero length or is not finite")]
    ZeroLengthNormal,
    /// A triangle has zero area, so it has no normal.
    #[error("triangle {triangle} has zero area")]
    DegenerateTriangle {
        /// Index of the degenerate triangle.
        triangle: usize,
    },
    /// A layer height (or layer-height limit) is not positive.
    #[error("layer height {value_mm} mm must be greater than zero")]
    InvalidLayerHeight {
        /// The rejected height in millimetres.
        value_mm: f64,
    },
    /// The adaptive-layer cusp height is not a positive finite number.
    #[error("cusp height {value_mm} mm must be a positive finite number")]
    InvalidCuspHeight {
        /// The rejected cusp height in millimetres.
        value_mm: f64,
    },
    /// A different number of shell settings than setting regions was given.
    #[error("{found} shell settings given for {expected} setting regions")]
    RegionCountMismatch {
        /// Number of setting regions.
        expected: usize,
        /// Number of shell settings given.
        found: usize,
    },
    /// The overhang angle is not between 0 and 90 degrees.
    #[error("overhang angle {value_deg} degrees must be between 0 and 90")]
    InvalidOverhangAngle {
        /// The rejected angle in degrees.
        value_deg: f64,
    },
}
