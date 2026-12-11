//! Error type for `layerforge-path`.

use layerforge_core::CoreError;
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
    /// A seam position name that is not one of `nearest`, `aligned`,
    /// `back` (or `rear`) and `random`.
    #[error("unknown seam position {name:?}")]
    UnknownSeamPosition {
        /// The rejected name.
        name: String,
    },
    /// An infill pattern name that is not one of `rectilinear`, `grid`
    /// and `monotonic`.
    #[error("unknown infill pattern {name:?}")]
    UnknownInfillPattern {
        /// The rejected name.
        name: String,
    },
    /// An ironing type name that is not one of `no ironing` (or `none`),
    /// `top`, `topmost` and `solid`.
    #[error("unknown ironing type {name:?}")]
    UnknownIroningType {
        /// The rejected name.
        name: String,
    },
    /// A setting given a value that is not one of its options.
    #[error("unknown value {name:?} for {setting}")]
    UnknownSettingValue {
        /// The setting, as project files name it.
        setting: &'static str,
        /// The rejected value.
        name: String,
    },
    /// A geometry operation failed, such as an overhang angle outside 0 to
    /// 90 degrees.
    #[error(transparent)]
    Geometry(#[from] CoreError),
}
