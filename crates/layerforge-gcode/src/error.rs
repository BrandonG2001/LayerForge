//! Error type for `layerforge-gcode`.

use thiserror::Error;

/// Errors produced while writing G-code.
#[derive(Debug, Error)]
pub enum GcodeError {
    /// Writing the G-code failed.
    #[error("could not write G-code: {0}")]
    Io(#[from] std::io::Error),
}
