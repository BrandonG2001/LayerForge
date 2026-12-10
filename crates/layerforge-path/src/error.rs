//! Error type for `layerforge-path`.

use thiserror::Error;

/// Errors produced while planning extrusion paths.
#[derive(Debug, Clone, PartialEq, Error)]
pub enum PathError {
    /// An extrusion's width or height is not positive, or it is narrower
    /// than it is tall, which no nozzle can lay down.
    #[error("extrusion {width_mm} mm wide and {height_mm} mm tall is not printable")]
    InvalidFlow {
        /// The rejected width in millimetres.
        width_mm: f64,
        /// The rejected height in millimetres.
        height_mm: f64,
    },
}
