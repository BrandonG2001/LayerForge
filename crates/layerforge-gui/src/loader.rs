//! Opens model files on a worker thread, so a large STEP or 3MF file does
//! not freeze the window while it loads.

use std::path::{Path, PathBuf};
use std::sync::mpsc::{self, Receiver, TryRecvError};
use std::thread;

use eframe::egui::Context;
use layerforge_core::{Aabb, Model, ModelObject, TriangleMesh};
use layerforge_io::{IoError, read_model};

use crate::scene::{MeshVertex, model_bounds, model_vertices};

/// One object of a model, as the object list shows it.
#[derive(Debug, Clone, PartialEq)]
pub struct ObjectSummary {
    /// The object's name.
    pub name: String,
    /// How many parts it has, modifiers included.
    pub parts: usize,
    /// How many triangles its parts have.
    pub triangles: usize,
    /// The box round its parts as loaded, or `None` with no vertices.
    pub bounds: Option<Aabb>,
}

impl ObjectSummary {
    /// Count an object's parts and triangles and measure it.
    ///
    /// # Arguments
    ///
    /// * `object` - The object to describe.
    ///
    /// # Returns
    ///
    /// The summary.
    #[must_use]
    pub fn new(object: &ModelObject) -> Self {
        let meshes = || object.parts.iter().map(|part| &part.mesh);
        Self {
            name: object.name.clone(),
            parts: object.parts.len(),
            triangles: meshes().map(TriangleMesh::triangle_count).sum(),
            bounds: meshes()
                .filter_map(TriangleMesh::bounding_box)
                .reduce(Aabb::union),
        }
    }
}

/// A model read from a file, with its triangles ready for the GPU.
#[derive(Debug)]
pub struct Loaded {
    /// The objects, plates and settings.
    pub model: Model,
    /// One summary per object, in order.
    pub objects: Vec<ObjectSummary>,
    /// The printed parts' triangles, from `scene::model_vertices`.
    pub vertices: Vec<MeshVertex>,
    /// The box round the printed parts.
    pub bounds: Option<Aabb>,
}

/// Read a model and build what the 3D view draws.
///
/// # Arguments
///
/// * `path` - A model or project file, of a type `read_model` knows.
///
/// # Returns
///
/// The model with its triangles and bounds.
///
/// # Errors
///
/// Returns the [`IoError`] from reading or parsing the file.
pub fn load(path: &Path) -> Result<Loaded, IoError> {
    let model = read_model(path)?;
    Ok(Loaded {
        objects: model.objects.iter().map(ObjectSummary::new).collect(),
        vertices: model_vertices(&model, &[]),
        bounds: model_bounds(&model),
        model,
    })
}

/// A file being read on a worker thread.
#[derive(Debug)]
pub struct Loading {
    path: PathBuf,
    result: Receiver<Result<Loaded, IoError>>,
}

impl Loading {
    /// Start reading a file on a new thread.
    ///
    /// # Arguments
    ///
    /// * `path` - The file to read.
    /// * `ctx` - egui's context, asked to repaint when the file is read so
    ///   the result shows without waiting for the next mouse move.
    ///
    /// # Returns
    ///
    /// The handle to poll with [`Loading::poll`].
    #[must_use]
    pub fn start(path: PathBuf, ctx: &Context) -> Self {
        // A channel is a thread-safe queue: the worker sends one result,
        // the interface thread checks for it each frame.
        let (sender, result) = mpsc::channel();
        let (worker_path, ctx) = (path.clone(), ctx.clone());
        // `move` hands the closure ownership of the captured values, as the
        // thread may outlive this function.
        thread::spawn(move || {
            // The window may have closed, dropping the receiver; then there
            // is no one left to tell.
            let _ = sender.send(load(&worker_path));
            ctx.request_repaint();
        });
        Self { path, result }
    }

    /// The file being read.
    #[must_use]
    pub fn path(&self) -> &Path {
        &self.path
    }

    /// The result, once the worker has finished.
    ///
    /// # Returns
    ///
    /// `None` while the file is still being read.
    ///
    /// # Errors
    ///
    /// Returns the [`IoError`] from reading the file, or [`IoError::Io`] if
    /// the worker stopped without answering.
    #[must_use]
    pub fn poll(&self) -> Option<Result<Loaded, IoError>> {
        match self.result.try_recv() {
            Ok(result) => Some(result),
            Err(TryRecvError::Empty) => None,
            Err(TryRecvError::Disconnected) => Some(Err(IoError::Io(std::io::Error::other(
                "the loading thread stopped without a result",
            )))),
        }
    }
}

#[cfg(test)]
mod tests {
    use std::fs;
    use std::time::{Duration, Instant};

    use layerforge_core::glam::Vec3;

    use super::*;

    const TRIANGLE_STL: &str = "solid t\nfacet normal 0 0 1\nouter loop\nvertex 0 0 0\n\
        vertex 10 0 0\nvertex 0 10 0\nendloop\nendfacet\nendsolid t\n";

    fn wait(loading: &Loading) -> Result<Loaded, IoError> {
        let deadline = Instant::now() + Duration::from_secs(10);
        loop {
            if let Some(result) = loading.poll() {
                return result;
            }
            assert!(Instant::now() < deadline, "loading took too long");
            thread::yield_now();
        }
    }

    #[test]
    fn a_file_loads_in_the_background_with_its_triangles() {
        let path = std::env::temp_dir().join("layerforge-gui-loader-triangle.stl");
        fs::write(&path, TRIANGLE_STL).expect("temporary file is writable");

        let loading = Loading::start(path.clone(), &Context::default());
        let loaded = wait(&loading).expect("the STL loads");
        fs::remove_file(&path).expect("temporary file is removable");

        assert_eq!(loading.path(), path);
        assert_eq!(loaded.model.objects.len(), 1);
        assert_eq!(loaded.vertices.len(), 3);
        assert_eq!(loaded.bounds.map(|bounds| bounds.max.x), Some(10.0));
        assert_eq!(loaded.objects[0].triangles, 1);
        assert_eq!(
            loaded.objects[0].bounds.map(|bounds| bounds.size()),
            Some(Vec3::new(10.0, 10.0, 0.0))
        );
    }

    #[test]
    fn a_missing_file_reports_an_error() {
        let path = std::env::temp_dir().join("layerforge-gui-loader-missing.stl");

        let loading = Loading::start(path, &Context::default());

        assert!(wait(&loading).is_err());
    }
}
