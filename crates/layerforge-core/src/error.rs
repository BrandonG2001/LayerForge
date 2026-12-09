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
}
