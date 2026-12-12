//! Errors from slicing a model and writing its G-code.

use layerforge_core::CoreError;
use layerforge_gcode::GcodeError;
use layerforge_path::PathError;
use thiserror::Error;

/// Why a model could not be sliced or written as G-code.
#[derive(Debug, Error)]
pub enum SliceError {
    /// Geometry or a setting the core types rejected.
    #[error(transparent)]
    Core(#[from] CoreError),
    /// Walls, infill or supports could not be generated.
    #[error(transparent)]
    Path(#[from] PathError),
    /// The G-code could not be planned.
    #[error(transparent)]
    Gcode(#[from] GcodeError),
    /// Writing the G-code failed.
    #[error("could not write the G-code")]
    Write(#[from] std::io::Error),
    /// One object could not be sliced.
    #[error("could not slice {name}")]
    Object {
        /// The object's name.
        name: String,
        /// What went wrong. Boxed because an enum is as large as its
        /// largest variant, and this one would otherwise hold itself.
        #[source]
        source: Box<SliceError>,
    },
    /// The slice was cancelled through its [`crate::SliceMonitor`].
    #[error("slicing was cancelled")]
    Cancelled,
    /// A layer was asked for at a height no object reaches.
    #[error("no object has a layer at {0} mm")]
    NoLayerAt(f64),
    /// The prime tower has no room on the bed.
    #[error(
        "the {width:.0} x {depth:.0} mm prime tower does not fit on the bed beside the objects; \
         set wipe_tower_x and wipe_tower_y or move the objects"
    )]
    TowerDoesNotFit {
        /// The tower's width with its brim, in mm.
        width: f64,
        /// The tower's depth with its brim, in mm.
        depth: f64,
    },
}

/// The result of a slicing step: `Result<T, SliceError>`.
pub type Result<T> = std::result::Result<T, SliceError>;
