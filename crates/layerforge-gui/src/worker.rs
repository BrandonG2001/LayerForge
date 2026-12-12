//! Runs slow work, such as reading a file or slicing a plate, on its own
//! thread, so the window keeps drawing while it runs.

use std::sync::mpsc::{self, Receiver, TryRecvError};
use std::thread;

use eframe::egui::Context;

/// Where a job on a [`Worker`] has got to.
#[derive(Debug, PartialEq, Eq)]
pub enum Progress<R> {
    /// Still running.
    Running,
    /// Finished, with its result.
    Done(R),
    /// The thread ended without a result: the job panicked.
    Stopped,
}

/// A job running on its own thread.
#[derive(Debug)]
pub struct Worker<R> {
    result: Receiver<R>,
}

impl<R: Send + 'static> Worker<R> {
    /// Start a job on a new thread.
    ///
    /// # Arguments
    ///
    /// * `ctx` - egui's context, asked to repaint when the job ends so the
    ///   result shows without waiting for the next mouse move.
    /// * `job` - The work. `Send + 'static` means it owns what it uses and
    ///   may move to another thread, as a Python thread's target could,
    ///   but checked by the compiler.
    ///
    /// # Returns
    ///
    /// The handle to poll with [`Worker::poll`].
    #[must_use]
    pub fn start(ctx: &Context, job: impl FnOnce() -> R + Send + 'static) -> Self {
        // A channel is a thread-safe queue: the worker sends one result,
        // the interface thread checks for it each frame.
        let (sender, result) = mpsc::channel();
        let ctx = ctx.clone();
        // `move` hands the closure ownership of what it captures, as the
        // thread may outlive this function.
        thread::spawn(move || {
            // The window may have closed, dropping the receiver; then there
            // is no one left to tell.
            let _ = sender.send(job());
            ctx.request_repaint();
        });
        Self { result }
    }

    /// Check on the job without waiting.
    ///
    /// # Returns
    ///
    /// Its progress; [`Progress::Done`] comes once, after which the worker
    /// reports [`Progress::Stopped`] as soon as its thread has ended.
    #[must_use]
    pub fn poll(&self) -> Progress<R> {
        match self.result.try_recv() {
            Ok(result) => Progress::Done(result),
            Err(TryRecvError::Empty) => Progress::Running,
            Err(TryRecvError::Disconnected) => Progress::Stopped,
        }
    }
}

#[cfg(test)]
mod tests {
    use std::time::{Duration, Instant};

    use super::*;

    /// Poll until the job is no longer running.
    fn wait<R: Send + 'static>(worker: &Worker<R>) -> Progress<R> {
        let deadline = Instant::now() + Duration::from_secs(10);
        loop {
            match worker.poll() {
                Progress::Running => {
                    assert!(Instant::now() < deadline, "the job took too long");
                    thread::yield_now();
                }
                ended => return ended,
            }
        }
    }

    #[test]
    fn a_job_hands_back_its_result_once() {
        let worker = Worker::start(&Context::default(), || 6 * 7);

        assert_eq!(wait(&worker), Progress::Done(42));
        // The thread ends just after sending.
        assert_eq!(wait(&worker), Progress::Stopped);
    }

    #[test]
    fn a_job_that_panics_is_reported_as_stopped() {
        let worker: Worker<u8> = Worker::start(&Context::default(), || panic!("job failed"));

        assert_eq!(wait(&worker), Progress::Stopped);
    }
}
