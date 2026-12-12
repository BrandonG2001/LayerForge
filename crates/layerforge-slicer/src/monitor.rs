//! Watching a slice from another thread: how far it has got, and a way to
//! stop it.

use std::sync::atomic::{AtomicBool, AtomicU8, AtomicU32, Ordering};

use crate::error::{Result, SliceError};

/// Steps of progress in a whole slice, so a fraction fits an integer the
/// threads can share without a lock.
const PROGRESS_SCALE: f32 = 1_000_000.0;

/// What a slice is doing.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum Stage {
    /// Cutting the objects into layers.
    #[default]
    Layers,
    /// Sorting each layer into top, bottom, bridge and inside areas.
    Surfaces,
    /// Walls, infill and seams.
    Paths,
    /// Supports and rafts.
    Supports,
    /// Ordering the moves and writing the G-code.
    Gcode,
}

impl Stage {
    /// Every stage, in the order a slice goes through them.
    pub const ALL: [Self; 5] = [
        Self::Layers,
        Self::Surfaces,
        Self::Paths,
        Self::Supports,
        Self::Gcode,
    ];

    /// What the stage does, for a progress bar.
    ///
    /// # Returns
    ///
    /// A short description.
    #[must_use]
    pub fn label(self) -> &'static str {
        match self {
            Self::Layers => "Slicing layers",
            Self::Surfaces => "Finding surfaces",
            Self::Paths => "Walls and infill",
            Self::Supports => "Supports",
            Self::Gcode => "Writing G-code",
        }
    }

    /// The stage's place in [`Stage::ALL`].
    pub(crate) fn index(self) -> u8 {
        match self {
            Self::Layers => 0,
            Self::Surfaces => 1,
            Self::Paths => 2,
            Self::Supports => 3,
            Self::Gcode => 4,
        }
    }
}

/// Shared between the thread slicing and anyone watching it: the slice
/// reports its progress here and stops at its next step once cancelled.
///
/// Atomics let both threads read and write it without a lock; wrap it in
/// an `Arc` to share it.
///
/// # Examples
///
/// ```
/// use layerforge_slicer::{SliceMonitor, Stage};
///
/// let monitor = SliceMonitor::default();
/// assert_eq!(monitor.progress(), 0.0);
/// assert_eq!(monitor.stage(), Stage::Layers);
/// monitor.cancel();
/// assert!(monitor.is_cancelled());
/// ```
#[derive(Debug, Default)]
pub struct SliceMonitor {
    cancelled: AtomicBool,
    progress: AtomicU32,
    stage: AtomicU8,
}

impl SliceMonitor {
    /// Ask the slice to stop; it returns [`SliceError::Cancelled`] at its
    /// next step.
    pub fn cancel(&self) {
        self.cancelled.store(true, Ordering::Relaxed);
    }

    /// Whether the slice has been asked to stop.
    #[must_use]
    pub fn is_cancelled(&self) -> bool {
        self.cancelled.load(Ordering::Relaxed)
    }

    /// How much of the slice is done.
    ///
    /// # Returns
    ///
    /// A fraction from 0 to 1, slicing and writing the G-code together.
    #[must_use]
    pub fn progress(&self) -> f32 {
        // At most a million, which f32 holds exactly.
        #[allow(clippy::cast_precision_loss)]
        let done = self.progress.load(Ordering::Relaxed) as f32;
        done / PROGRESS_SCALE
    }

    /// What the slice is doing now.
    #[must_use]
    pub fn stage(&self) -> Stage {
        Stage::ALL[usize::from(self.stage.load(Ordering::Relaxed))]
    }

    /// Record that the slice has reached a point, and stop it there if it
    /// was cancelled.
    ///
    /// # Arguments
    ///
    /// * `stage` - What it is doing.
    /// * `fraction` - How much of the whole slice is done, from 0 to 1.
    ///
    /// # Errors
    ///
    /// Returns [`SliceError::Cancelled`] once [`SliceMonitor::cancel`] has
    /// been called.
    pub(crate) fn reach(&self, stage: Stage, fraction: f32) -> Result<()> {
        // Within 0..=1 million after the clamp.
        #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
        let done = (fraction.clamp(0.0, 1.0) * PROGRESS_SCALE).round() as u32;
        self.progress.store(done, Ordering::Relaxed);
        self.stage.store(stage.index(), Ordering::Relaxed);
        if self.is_cancelled() {
            Err(SliceError::Cancelled)
        } else {
            Ok(())
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn progress_and_stage_are_reported_until_cancelled() {
        let monitor = SliceMonitor::default();

        assert!(monitor.reach(Stage::Paths, 0.25).is_ok());
        assert_eq!(monitor.progress(), 0.25);
        assert_eq!(monitor.stage(), Stage::Paths);
        assert!(monitor.reach(Stage::Gcode, 2.0).is_ok());
        assert_eq!(monitor.progress(), 1.0);

        monitor.cancel();

        assert!(matches!(
            monitor.reach(Stage::Gcode, 1.0),
            Err(SliceError::Cancelled)
        ));
    }

    #[test]
    fn every_stage_sits_at_its_index() {
        for (index, stage) in Stage::ALL.into_iter().enumerate() {
            assert_eq!(usize::from(stage.index()), index);
            assert_ne!(stage.label(), "");
        }
    }
}
