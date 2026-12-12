//! Slices a plate on a worker thread: its layers, its G-code, and the
//! toolpaths read back from that G-code for the preview. The window
//! follows its progress and can cancel it.

use std::sync::Arc;

use eframe::egui::Context;
use layerforge_core::Model;
use layerforge_gcode::{GcodeSummary, Toolpaths, read_toolpaths};
use layerforge_slicer::{
    SliceError, SliceMonitor, SliceOptions, Stage, gcode_notes, slice_model, write_plate_gcode,
};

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
/// * `monitor` - Receives progress, and stops the slice when cancelled.
///
/// # Returns
///
/// The G-code and its toolpaths.
///
/// # Errors
///
/// Returns the [`SliceError`] from slicing or writing the G-code, and
/// [`SliceError::Cancelled`] once the monitor is cancelled.
pub fn slice(model: &Model, monitor: &SliceMonitor) -> Result<Sliced, SliceError> {
    let plate = slice_model(model, &SliceOptions::default(), monitor)?;
    let mut bytes = Vec::new();
    let summary = write_plate_gcode(&plate, model, &mut bytes, monitor)?;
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
    /// Shared with the worker: `Arc` is a reference-counted pointer, so
    /// both threads hold the same monitor and it lives as long as either.
    monitor: Arc<SliceMonitor>,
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
        let monitor = Arc::new(SliceMonitor::default());
        let watched = Arc::clone(&monitor);
        Self {
            plate,
            revision,
            monitor,
            worker: Worker::start(ctx, move || slice(&model, &watched)),
        }
    }

    /// How much of the slice is done, from 0 to 1.
    #[must_use]
    pub fn progress(&self) -> f32 {
        self.monitor.progress()
    }

    /// What the slice is doing now.
    #[must_use]
    pub fn stage(&self) -> Stage {
        self.monitor.stage()
    }

    /// Ask the worker to stop at its next step. Dropping the handle after
    /// this discards whatever the worker still sends.
    pub fn cancel(&self) {
        self.monitor.cancel();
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

#[cfg(test)]
mod tests {
    use std::time::{Duration, Instant};

    use layerforge_core::glam::Vec3;
    use layerforge_core::{ModelObject, TriangleMesh};

    use super::*;

    /// A model of one 10 mm tetrahedron standing on the bed.
    fn tetrahedron() -> Model {
        let vertices = vec![Vec3::ZERO, Vec3::X * 10.0, Vec3::Y * 10.0, Vec3::Z * 10.0];
        let triangles = vec![[0, 2, 1], [0, 1, 3], [0, 3, 2], [1, 2, 3]];
        let mesh = TriangleMesh::new(vertices, triangles).expect("valid tetrahedron");
        Model {
            objects: vec![ModelObject::from_mesh("tet", mesh)],
            ..Model::default()
        }
    }

    fn wait(slicing: &Slicing) -> Result<Sliced, SliceError> {
        let deadline = Instant::now() + Duration::from_secs(30);
        loop {
            if let Some(result) = slicing.poll() {
                return result;
            }
            assert!(Instant::now() < deadline, "slicing took too long");
            std::thread::yield_now();
        }
    }

    #[test]
    fn a_slice_runs_in_the_background_to_the_end() {
        let slicing = Slicing::start(tetrahedron(), 2, 5, &Context::default());

        let sliced = wait(&slicing).expect("the tetrahedron slices");

        assert_eq!((slicing.plate(), slicing.revision()), (2, 5));
        assert_eq!(slicing.progress(), 1.0);
        assert_eq!(slicing.stage(), Stage::Gcode);
        assert_eq!(sliced.toolpaths.layers.len(), 50);
    }

    #[test]
    fn a_cancelled_slice_stops_with_an_error() {
        let monitor = SliceMonitor::default();
        monitor.cancel();

        assert!(matches!(
            slice(&tetrahedron(), &monitor),
            Err(SliceError::Cancelled)
        ));
    }
}
