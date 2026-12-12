//! Slices a plate on a worker thread: its layers, its G-code, and the
//! toolpaths read back from that G-code for the preview.

use eframe::egui::Context;
use layerforge_core::Model;
use layerforge_gcode::{GcodeSummary, Toolpaths, read_toolpaths};
use layerforge_slicer::{SliceError, SliceOptions, gcode_notes, slice_model, write_plate_gcode};

use crate::worker::{Progress, Worker};

/// Filament diameter in mm when the settings give none.
const DEFAULT_FILAMENT_DIAMETER: f64 = 1.75;

/// A sliced plate.
#[derive(Debug, Clone)]
pub struct Sliced {
    /// The G-code, as it would be saved.
    pub gcode: String,
    /// What the G-code prints, layer by layer.
    pub toolpaths: Toolpaths,
    /// Time, filament and lengths over the whole print.
    pub summary: GcodeSummary,
    /// Settings that could not be followed exactly.
    pub notes: Vec<String>,
}

/// Slice a plate's model and read its G-code back.
///
/// # Arguments
///
/// * `model` - The plate's objects, placed on the bed, with every setting
///   filled in.
///
/// # Returns
///
/// The G-code and its toolpaths.
///
/// # Errors
///
/// Returns the [`SliceError`] from slicing or writing the G-code.
pub fn slice(model: &Model) -> Result<Sliced, SliceError> {
    let plate = slice_model(model, &SliceOptions::default())?;
    let mut bytes = Vec::new();
    let summary = write_plate_gcode(&plate, model, &mut bytes)?;
    // The writer writes ASCII, apart from any text a user put into the
    // start or end G-code; that is kept as well as it decodes.
    let gcode = String::from_utf8(bytes)
        .unwrap_or_else(|error| String::from_utf8_lossy(error.as_bytes()).into_owned());
    let filament_diameter = model
        .settings
        .first("filament_diameter")
        .and_then(|diameter| diameter.trim().parse().ok())
        .unwrap_or(DEFAULT_FILAMENT_DIAMETER);
    Ok(Sliced {
        toolpaths: read_toolpaths(&gcode, filament_diameter),
        gcode,
        summary,
        notes: gcode_notes(&model.settings),
    })
}

/// A plate being sliced on a worker thread.
#[derive(Debug)]
pub struct Slicing {
    plate: usize,
    revision: u64,
    worker: Worker<Result<Sliced, SliceError>>,
}

impl Slicing {
    /// Start slicing on a new thread.
    ///
    /// # Arguments
    ///
    /// * `model` - The plate's model, from `Document::plate_model`.
    /// * `plate` - Which plate it is, from 0.
    /// * `revision` - The document's revision it was taken at, to tell
    ///   later whether the preview still matches.
    /// * `ctx` - egui's context, repainted when slicing ends.
    ///
    /// # Returns
    ///
    /// The handle to poll with [`Slicing::poll`].
    #[must_use]
    pub fn start(model: Model, plate: usize, revision: u64, ctx: &Context) -> Self {
        Self {
            plate,
            revision,
            worker: Worker::start(ctx, move || slice(&model)),
        }
    }

    /// The plate being sliced, from 0.
    #[must_use]
    pub fn plate(&self) -> usize {
        self.plate
    }

    /// The document's revision the plate was taken at.
    #[must_use]
    pub fn revision(&self) -> u64 {
        self.revision
    }

    /// The result, once slicing has finished.
    ///
    /// # Returns
    ///
    /// `None` while slicing is still running.
    ///
    /// # Errors
    ///
    /// Returns the [`SliceError`] from slicing, or [`SliceError::Write`]
    /// if the worker stopped without answering.
    #[must_use]
    pub fn poll(&self) -> Option<Result<Sliced, SliceError>> {
        match self.worker.poll() {
            Progress::Running => None,
            Progress::Done(result) => Some(result),
            Progress::Stopped => Some(Err(SliceError::Write(std::io::Error::other(
                "the slicing thread stopped without a result",
            )))),
        }
    }
}
