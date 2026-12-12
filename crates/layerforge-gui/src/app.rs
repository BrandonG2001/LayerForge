//! The main window: menu bar, object list, status bar and the 3D view.

use std::path::{Path, PathBuf};

use eframe::egui::{
    self, CentralPanel, Color32, Context, Panel, PointerButton, Rect, Sense, Ui, ViewportCommand,
    pos2,
};
use eframe::egui_wgpu::RenderState;
use layerforge_core::glam::Vec2;
use layerforge_core::{Aabb, DEFAULT_BED, Model};

use crate::camera::OrbitCamera;
use crate::gpu::{FrameView, SceneRenderer};
use crate::loader::{Loaded, Loading, ObjectSummary};
use crate::scene::{bed_lines, view_bounds};
use crate::theme::Theme;

/// The smallest and largest interface zoom Ctrl+scroll reaches.
pub const ZOOM_RANGE: (f32, f32) = (0.5, 3.0);
/// File types the open dialog offers, as `read_model` knows them.
const MODEL_EXTENSIONS: [&str; 5] = ["3mf", "stl", "obj", "step", "stp"];

/// The open model file.
#[derive(Debug)]
struct Document {
    path: PathBuf,
    model: Model,
    objects: Vec<ObjectSummary>,
    bounds: Option<Aabb>,
}

/// The application's state between frames.
pub struct LayerForgeApp {
    theme: Theme,
    /// The theme last given to egui, to set its visuals only on a change.
    applied_theme: Option<Theme>,
    camera: OrbitCamera,
    bed: [f64; 4],
    document: Option<Document>,
    loading: Option<Loading>,
    selected: Option<usize>,
    status: String,
    /// The GPU side of the 3D view; `None` without a wgpu device, as in
    /// tests, where the view keeps its input handling but draws a plain
    /// background.
    renderer: Option<SceneRenderer>,
}

impl LayerForgeApp {
    /// A window with an empty bed.
    ///
    /// # Arguments
    ///
    /// * `render_state` - eframe's wgpu state, or `None` to run without
    ///   drawing the 3D view.
    ///
    /// # Returns
    ///
    /// The application, in the dark theme, with nothing loaded.
    #[must_use]
    pub fn new(render_state: Option<&RenderState>) -> Self {
        let mut app = Self {
            theme: Theme::default(),
            applied_theme: None,
            camera: OrbitCamera::default(),
            bed: DEFAULT_BED,
            document: None,
            loading: None,
            selected: None,
            status: "Open a model with File > Open, or drop one on the window.".into(),
            renderer: render_state.map(SceneRenderer::new),
        };
        app.set_bed(DEFAULT_BED);
        app
    }

    /// The current colour theme.
    #[must_use]
    pub fn theme(&self) -> Theme {
        self.theme
    }

    /// The 3D view's camera.
    #[must_use]
    pub fn camera(&self) -> &OrbitCamera {
        &self.camera
    }

    /// The open model, if one has loaded.
    #[must_use]
    pub fn model(&self) -> Option<&Model> {
        self.document.as_ref().map(|document| &document.model)
    }

    /// The index of the selected object.
    #[must_use]
    pub fn selected(&self) -> Option<usize> {
        self.selected
    }

    /// The status bar's message.
    #[must_use]
    pub fn status(&self) -> &str {
        &self.status
    }

    /// Whether a file is being read.
    #[must_use]
    pub fn is_loading(&self) -> bool {
        self.loading.is_some()
    }

    /// Start reading a model or project file in the background; it replaces
    /// the open model once read.
    ///
    /// # Arguments
    ///
    /// * `path` - The file to open.
    /// * `ctx` - egui's context, repainted when the file has been read.
    pub fn open(&mut self, path: PathBuf, ctx: &Context) {
        self.status = format!("Opening {}...", file_name(&path));
        self.loading = Some(Loading::start(path, ctx));
    }

    /// Draw the window and handle its input for one frame.
    ///
    /// # Arguments
    ///
    /// * `ui` - The window's root area.
    pub fn show(&mut self, ui: &mut Ui) {
        let ctx = ui.ctx().clone();
        if self.applied_theme != Some(self.theme) {
            // egui keeps a dark and a light style and may pick between them
            // by the system's setting; pinning the preference keeps ours.
            let visuals = self.theme.visuals();
            let base = if visuals.dark_mode {
                egui::Theme::Dark
            } else {
                egui::Theme::Light
            };
            ctx.set_theme(base);
            ctx.set_visuals_of(base, visuals);
            self.applied_theme = Some(self.theme);
        }
        zoom_interface(&ctx);
        self.receive_dropped_file(&ctx);
        self.receive_loaded(&ctx);

        Panel::top("menu").show(ui, |ui| self.menu_bar(ui));
        Panel::bottom("status").show(ui, |ui| self.status_bar(ui));
        Panel::left("objects")
            .default_size(220.0)
            .show(ui, |ui| self.object_list(ui));
        CentralPanel::default()
            .frame(egui::Frame::NONE)
            .show(ui, |ui| self.viewport(ui));
    }

    /// Open the first file dropped on the window.
    fn receive_dropped_file(&mut self, ctx: &Context) {
        let dropped = ctx.input(|input| {
            input
                .raw
                .dropped_files
                .first()
                .map(|file| file.path().to_path_buf())
        });
        if let Some(path) = dropped {
            self.open(path, ctx);
        }
    }

    /// Take the model from the loading thread once it has finished.
    fn receive_loaded(&mut self, ctx: &Context) {
        let Some(loading) = &self.loading else {
            return;
        };
        let Some(result) = loading.poll() else {
            return;
        };
        let path = loading.path().to_path_buf();
        self.loading = None;
        match result {
            Ok(loaded) => {
                ctx.send_viewport_cmd(ViewportCommand::Title(format!(
                    "LayerForge - {}",
                    file_name(&path)
                )));
                self.show_loaded(path, loaded);
            }
            Err(error) => {
                self.status = format!("Could not open {}: {}", file_name(&path), chain(&error));
            }
        }
    }

    /// Make a freshly read model the open one, and frame it.
    fn show_loaded(&mut self, path: PathBuf, loaded: Loaded) {
        let Loaded {
            model,
            objects,
            vertices,
            bounds,
        } = loaded;
        if let Some(renderer) = &mut self.renderer {
            renderer.set_mesh(&vertices);
        }
        self.set_bed(model.settings.bed_bounds());
        let view = view_bounds(self.bed, bounds);
        self.camera.frame(view.min, view.max);
        self.status = format!(
            "{}: {} objects, {} triangles",
            file_name(&path),
            objects.len(),
            vertices.len() / 3
        );
        self.selected = None;
        self.document = Some(Document {
            path,
            model,
            objects,
            bounds,
        });
    }

    /// Use a new bed size, and draw its grid.
    fn set_bed(&mut self, bed: [f64; 4]) {
        self.bed = bed;
        if let Some(renderer) = &mut self.renderer {
            renderer.set_bed(&bed_lines(bed));
        }
    }

    /// Point the camera at the bed and the model.
    fn frame_view(&mut self) {
        let view = view_bounds(
            self.bed,
            self.document.as_ref().and_then(|document| document.bounds),
        );
        self.camera.frame(view.min, view.max);
    }

    fn menu_bar(&mut self, ui: &mut Ui) {
        egui::MenuBar::new().ui(ui, |ui| {
            ui.menu_button("File", |ui| {
                if ui.button("Open...").clicked() {
                    let picked = rfd::FileDialog::new()
                        .add_filter("Models and projects", &MODEL_EXTENSIONS)
                        .pick_file();
                    if let Some(path) = picked {
                        self.open(path, ui.ctx());
                    }
                }
                if ui.button("Quit").clicked() {
                    ui.ctx().send_viewport_cmd(ViewportCommand::Close);
                }
            });
            ui.menu_button("View", |ui| {
                ui.label("Theme");
                for theme in Theme::ALL {
                    ui.radio_value(&mut self.theme, theme, theme.label());
                }
                ui.separator();
                if ui.button("Frame all").clicked() {
                    self.frame_view();
                }
                if ui.button("Reset zoom").clicked() {
                    ui.ctx().set_zoom_factor(1.0);
                }
            });
        });
    }

    fn status_bar(&self, ui: &mut Ui) {
        ui.horizontal(|ui| {
            if self.loading.is_some() {
                ui.spinner();
            }
            ui.label(&self.status);
            ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                ui.label(format!("Zoom {:.0}%", ui.ctx().zoom_factor() * 100.0));
            });
        });
    }

    fn object_list(&mut self, ui: &mut Ui) {
        ui.heading("Objects");
        let Some(document) = &self.document else {
            ui.label("No model open.");
            return;
        };
        ui.label(file_name(&document.path));
        ui.separator();
        egui::ScrollArea::vertical().show(ui, |ui| {
            for (index, object) in document.objects.iter().enumerate() {
                let selected = self.selected == Some(index);
                if ui.selectable_label(selected, &object.name).clicked() {
                    self.selected = (!selected).then_some(index);
                }
            }
        });
        if let Some(object) = self.selected.and_then(|index| document.objects.get(index)) {
            ui.separator();
            ui.label(format!("Parts: {}", object.parts));
            ui.label(format!("Triangles: {}", object.triangles));
            if let Some(size) = object.size {
                ui.label(format!(
                    "Size: {:.1} x {:.1} x {:.1} mm",
                    size.x, size.y, size.z
                ));
            }
        }
    }

    /// The 3D view: left drag orbits, right or middle drag pans, scrolling
    /// zooms and a double click frames everything.
    fn viewport(&mut self, ui: &mut Ui) {
        let (rect, response) = ui.allocate_exact_size(ui.available_size(), Sense::click_and_drag());
        let drag = response.drag_delta();
        let drag = Vec2::new(drag.x, drag.y);
        if response.dragged_by(PointerButton::Primary) {
            self.camera.orbit(drag);
        }
        if response.dragged_by(PointerButton::Secondary)
            || response.dragged_by(PointerButton::Middle)
        {
            self.camera.pan(drag, rect.height());
        }
        if response.hovered() {
            // With Ctrl held egui turns scrolling into the interface zoom
            // instead, and the scroll delta is zero.
            let scroll = ui.input(|input| input.smooth_scroll_delta.y);
            self.camera.zoom(scroll);
        }
        if response.double_clicked() {
            self.frame_view();
        }
        self.paint_viewport(ui, rect);
    }

    fn paint_viewport(&mut self, ui: &mut Ui, rect: Rect) {
        let Some(renderer) = &mut self.renderer else {
            ui.painter()
                .rect_filled(rect, 0.0, self.theme.viewport_background());
            // Not selectable, so dragging across it still turns the view.
            let note = egui::Label::new(egui::RichText::new("3D view needs a GPU").weak())
                .selectable(false);
            ui.put(
                Rect::from_min_size(rect.min + egui::vec2(8.0, 8.0), egui::vec2(200.0, 20.0)),
                note,
            );
            return;
        };
        let pixels_per_point = ui.ctx().pixels_per_point();
        // Sizes are small positive numbers, so the casts cannot wrap.
        #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
        let size =
            [rect.width(), rect.height()].map(|side| (side * pixels_per_point).round() as u32);
        let texture = renderer.render(&FrameView {
            size,
            view_projection: self.camera.view_projection(rect.aspect_ratio()),
            eye: self.camera.eye(),
            selected: self.selected.and_then(|index| u32::try_from(index).ok()),
            theme: self.theme,
        });
        let whole_texture = Rect::from_min_max(pos2(0.0, 0.0), pos2(1.0, 1.0));
        ui.painter()
            .image(texture, rect, whole_texture, Color32::WHITE);
    }
}

// `impl Trait for Type` is like subclassing an abstract base class: eframe
// calls `ui` once per frame.
impl eframe::App for LayerForgeApp {
    fn ui(&mut self, ui: &mut Ui, _frame: &mut eframe::Frame) {
        self.show(ui);
    }
}

/// Ctrl+scroll (Cmd+scroll on macOS) and pinch zoom the whole interface,
/// within [`ZOOM_RANGE`].
fn zoom_interface(ctx: &Context) {
    let (zoom, command) = ctx.input(|input| (input.zoom_delta(), input.modifiers.command));
    if command && (zoom - 1.0).abs() > f32::EPSILON {
        ctx.set_zoom_factor((ctx.zoom_factor() * zoom).clamp(ZOOM_RANGE.0, ZOOM_RANGE.1));
    }
}

/// The file's name for messages, or the whole path if it has none.
fn file_name(path: &Path) -> String {
    path.file_name()
        .unwrap_or(path.as_os_str())
        .to_string_lossy()
        .into_owned()
}

/// An error and its causes, joined with colons.
fn chain(error: &dyn std::error::Error) -> String {
    let mut message = error.to_string();
    let mut source = error.source();
    while let Some(cause) = source {
        message = format!("{message}: {cause}");
        source = cause.source();
    }
    message
}
