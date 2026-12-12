//! The main window: menus, tool bar, object list, status bar and the 3D
//! view.

use std::path::{Path, PathBuf};

use eframe::egui::{
    self, CentralPanel, Color32, Context, Key, KeyboardShortcut, Modifiers, Panel, PointerButton,
    Pos2, Rect, Sense, Ui, ViewportCommand, pos2,
};
use eframe::egui_wgpu::RenderState;
use layerforge_core::glam::{Mat4, Vec2, Vec3};
use layerforge_core::{DEFAULT_BED, Model};
use layerforge_io::IoError;

use crate::camera::OrbitCamera;
use crate::document::Document;
use crate::gizmo::{Drag, Gizmo, Handle, Tool, to_screen};
use crate::gpu::{FrameView, SceneRenderer};
use crate::loader::{Loaded, Loading};
use crate::pick::{Ray, pick};
use crate::placement::Placement;
use crate::scene::{bed_lines, model_vertices, view_bounds};
use crate::theme::Theme;

/// The smallest and largest interface zoom Ctrl+scroll reaches.
pub const ZOOM_RANGE: (f32, f32) = (0.5, 3.0);
/// File types the open dialog offers, as `read_model` knows them.
const MODEL_EXTENSIONS: [&str; 5] = ["3mf", "stl", "obj", "step", "stp"];
const UNDO: KeyboardShortcut = KeyboardShortcut::new(Modifiers::COMMAND, Key::Z);
const REDO: KeyboardShortcut = KeyboardShortcut::new(Modifiers::COMMAND, Key::Y);
const REDO_SHIFTED: KeyboardShortcut =
    KeyboardShortcut::new(Modifiers::COMMAND.plus(Modifiers::SHIFT), Key::Z);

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
    tool: Tool,
    /// A handle drag under way, with the placement it has reached.
    drag: Option<(Drag, Placement)>,
    /// The handle under the pointer, drawn brighter.
    hovered: Option<Handle>,
    /// Where the 3D view was last drawn, to place the pointer in it.
    view_rect: Rect,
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
            tool: Tool::default(),
            drag: None,
            hovered: None,
            view_rect: Rect::NOTHING,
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

    /// The open model as loaded, before any placement.
    #[must_use]
    pub fn model(&self) -> Option<&Model> {
        self.document.as_ref().map(Document::model)
    }

    /// An object's placement on the bed.
    ///
    /// # Arguments
    ///
    /// * `object` - The object's index.
    ///
    /// # Returns
    ///
    /// The placement, or `None` with no model or no such object.
    #[must_use]
    pub fn placement(&self, object: usize) -> Option<Placement> {
        self.document.as_ref()?.placement(object)
    }

    /// The index of the selected object.
    #[must_use]
    pub fn selected(&self) -> Option<usize> {
        self.selected
    }

    /// The tool the selected object's handles are for.
    #[must_use]
    pub fn tool(&self) -> Tool {
        self.tool
    }

    /// The handles round the selected object, where it stands.
    #[must_use]
    pub fn gizmo(&self) -> Option<Gizmo> {
        let bounds = self.document.as_ref()?.placed_bounds(self.selected?)?;
        Some(Gizmo::new(&bounds))
    }

    /// Where a point in mm shows on screen, as the 3D view was last drawn.
    ///
    /// # Arguments
    ///
    /// * `point` - The point in mm.
    ///
    /// # Returns
    ///
    /// The screen position, or `None` behind the camera or before the view
    /// has been drawn.
    #[must_use]
    pub fn screen_position(&self, point: Vec3) -> Option<Pos2> {
        if !self.view_rect.is_positive() {
            return None;
        }
        let fraction = self.camera.project(point, self.view_rect.aspect_ratio())?;
        Some(to_screen(self.view_rect, fraction))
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

    /// Save the open model with every object where it now stands.
    ///
    /// # Arguments
    ///
    /// * `path` - Where to write: a `3mf` project or an `stl` mesh.
    ///
    /// # Errors
    ///
    /// Returns [`IoError`] from writing, and
    /// [`IoError::UnsupportedFormat`] with an empty extension when no
    /// model is open.
    pub fn save(&mut self, path: &Path) -> Result<(), IoError> {
        let document = self.document.as_ref().ok_or(IoError::UnsupportedFormat {
            extension: String::new(),
        })?;
        let result = document.save(path);
        self.status = match &result {
            Ok(()) => format!("Saved {}", file_name(path)),
            Err(error) => format!("Could not save {}: {}", file_name(path), chain(error)),
        };
        result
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
        self.keyboard(&ctx);
        self.receive_dropped_file(&ctx);
        self.receive_loaded(&ctx);

        Panel::top("menu").show(ui, |ui| self.menu_bar(ui));
        Panel::top("tools").show(ui, |ui| self.tool_bar(ui));
        Panel::bottom("status").show(ui, |ui| self.status_bar(ui));
        Panel::left("objects")
            .default_size(220.0)
            .show(ui, |ui| self.object_list(ui));
        CentralPanel::default()
            .frame(egui::Frame::NONE)
            .show(ui, |ui| self.viewport(ui));
    }

    /// Tool keys (M, R, S), arrange (A), orient (O), and undo and redo
    /// shortcuts.
    fn keyboard(&mut self, ctx: &Context) {
        if ctx.egui_wants_keyboard_input() {
            return;
        }
        // Ctrl+Shift+Z first: Ctrl+Z also matches it with Shift held.
        let (undo, redo, tool, arrange, orient) = ctx.input_mut(|input| {
            let redo = input.consume_shortcut(&REDO_SHIFTED) || input.consume_shortcut(&REDO);
            let undo = input.consume_shortcut(&UNDO);
            let tool = [
                (Key::M, Tool::Move),
                (Key::R, Tool::Rotate),
                (Key::S, Tool::Scale),
            ]
            .into_iter()
            .find(|&(key, _)| input.consume_key(Modifiers::NONE, key))
            .map(|(_, tool)| tool);
            let arrange = input.consume_key(Modifiers::NONE, Key::A);
            let orient = input.consume_key(Modifiers::NONE, Key::O);
            (undo, redo, tool, arrange, orient)
        });
        if undo {
            self.undo();
        }
        if redo {
            self.redo();
        }
        if let Some(tool) = tool {
            self.tool = tool;
        }
        if arrange {
            self.arrange();
        }
        if orient {
            self.orient();
        }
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
        if let Some(renderer) = &mut self.renderer {
            renderer.set_mesh(&loaded.vertices);
        }
        self.set_bed(loaded.model.settings.bed_bounds());
        let view = view_bounds(self.bed, loaded.bounds);
        self.camera.frame(view.min, view.max);
        self.status = format!(
            "{}: {} objects, {} triangles",
            file_name(&path),
            loaded.objects.len(),
            loaded.vertices.len() / 3
        );
        self.selected = None;
        self.drag = None;
        let mut document = Document::new(path, loaded);
        // Loose meshes (an STL in its own coordinates, say) are laid out on
        // the bed; an arranged project is left as it was saved.
        let loose = !document.is_on_bed(self.bed);
        if loose {
            self.status.push_str(if document.settle(self.bed) {
                "; placed on the bed"
            } else {
                "; too big for the bed"
            });
        }
        self.document = Some(document);
        if loose {
            self.refresh_mesh();
            self.frame_view();
        }
    }

    /// Use a new bed size, and draw its grid.
    fn set_bed(&mut self, bed: [f64; 4]) {
        self.bed = bed;
        if let Some(renderer) = &mut self.renderer {
            renderer.set_bed(&bed_lines(bed));
        }
    }

    /// Rebuild the drawn triangles after placements change.
    fn refresh_mesh(&mut self) {
        if let (Some(renderer), Some(document)) = (&mut self.renderer, &self.document) {
            renderer.set_mesh(&model_vertices(document.model(), &document.transforms()));
        }
    }

    fn undo(&mut self) {
        if let Some(object) = self.document.as_mut().and_then(Document::undo) {
            self.selected = Some(object);
            self.refresh_mesh();
        }
    }

    fn redo(&mut self) {
        if let Some(object) = self.document.as_mut().and_then(Document::redo) {
            self.selected = Some(object);
            self.refresh_mesh();
        }
    }

    /// Point the camera at the bed and the model.
    fn frame_view(&mut self) {
        let view = view_bounds(self.bed, self.document.as_ref().and_then(Document::bounds));
        self.camera.frame(view.min, view.max);
    }

    fn menu_bar(&mut self, ui: &mut Ui) {
        egui::MenuBar::new().ui(ui, |ui| {
            ui.menu_button("File", |ui| self.file_menu(ui));
            ui.menu_button("Edit", |ui| {
                let (can_undo, can_redo) =
                    self.document.as_ref().map_or((false, false), |document| {
                        (document.history().can_undo(), document.history().can_redo())
                    });
                let shortcut = |shortcut: &KeyboardShortcut| ui.ctx().format_shortcut(shortcut);
                let undo = egui::Button::new("Undo").shortcut_text(shortcut(&UNDO));
                let redo = egui::Button::new("Redo").shortcut_text(shortcut(&REDO));
                if ui.add_enabled(can_undo, undo).clicked() {
                    self.undo();
                }
                if ui.add_enabled(can_redo, redo).clicked() {
                    self.redo();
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

    fn file_menu(&mut self, ui: &mut Ui) {
        if ui.button("Open...").clicked() {
            let picked = rfd::FileDialog::new()
                .add_filter("Models and projects", &MODEL_EXTENSIONS)
                .pick_file();
            if let Some(path) = picked {
                self.open(path, ui.ctx());
            }
        }
        if ui
            .add_enabled(self.document.is_some(), egui::Button::new("Save as..."))
            .clicked()
        {
            let picked = rfd::FileDialog::new()
                .add_filter("3MF project", &["3mf"])
                .add_filter("STL mesh", &["stl"])
                .set_file_name("plate.3mf")
                .save_file();
            if let Some(path) = picked {
                // The status bar reports the outcome either way.
                let _ = self.save(&path);
            }
        }
        if ui.button("Quit").clicked() {
            ui.ctx().send_viewport_cmd(ViewportCommand::Close);
        }
    }

    fn tool_bar(&mut self, ui: &mut Ui) {
        ui.horizontal(|ui| {
            for tool in Tool::ALL {
                ui.selectable_value(&mut self.tool, tool, tool.label());
            }
            ui.separator();
            let open = self.document.is_some();
            if ui
                .add_enabled(open, egui::Button::new("Arrange (A)"))
                .clicked()
            {
                self.arrange();
            }
            if ui
                .add_enabled(open, egui::Button::new("Orient (O)"))
                .clicked()
            {
                self.orient();
            }
        });
    }

    /// Lay every object out on the bed.
    fn arrange(&mut self) {
        let Some(document) = &mut self.document else {
            return;
        };
        self.status = if document.arrange(self.bed) {
            "Arranged the objects on the bed.".into()
        } else {
            "The objects do not all fit on the bed; some lie past its edges.".into()
        };
        self.refresh_mesh();
    }

    /// Turn the selected object, or every object when none is selected,
    /// the way up that prints best.
    fn orient(&mut self) {
        let Some(document) = &mut self.document else {
            return;
        };
        let objects: Vec<usize> = match self.selected {
            Some(object) => vec![object],
            None => (0..document.objects().len()).collect(),
        };
        let turned = document.orient(&objects);
        self.status = match turned {
            0 => "Already the best way up.".into(),
            1 => "Turned 1 object the best way up.".into(),
            count => format!("Turned {count} objects the best way up."),
        };
        if turned > 0 {
            self.refresh_mesh();
        }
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
        ui.label(file_name(document.path()));
        ui.separator();
        egui::ScrollArea::vertical().show(ui, |ui| {
            for (index, object) in document.objects().iter().enumerate() {
                let selected = self.selected == Some(index);
                if ui.selectable_label(selected, &object.name).clicked() {
                    self.selected = (!selected).then_some(index);
                }
            }
        });
        let Some(index) = self.selected else {
            return;
        };
        let Some(object) = document.objects().get(index) else {
            return;
        };
        ui.separator();
        ui.label(format!("Parts: {}", object.parts));
        ui.label(format!("Triangles: {}", object.triangles));
        if let Some(size) = document.placed_bounds(index).map(|bounds| bounds.size()) {
            ui.label(format!(
                "Size: {:.1} x {:.1} x {:.1} mm",
                size.x, size.y, size.z
            ));
        }
        if let Some(placement) = document.placement(index) {
            ui.label(format!(
                "Turned {:.1} deg, scaled {:.0}%",
                placement.angle.to_degrees(),
                placement.scale * 100.0
            ));
        }
    }

    /// The ray through a screen position in the 3D view.
    fn ray_at(&self, position: Pos2) -> Ray {
        let rect = self.view_rect;
        let fraction = Vec2::new(
            (position.x - rect.min.x) / rect.width(),
            (position.y - rect.min.y) / rect.height(),
        );
        self.camera.ray(fraction, rect.aspect_ratio())
    }

    /// The handle under a screen position, for the selected object.
    fn handle_at(&self, position: Pos2) -> Option<Handle> {
        self.gizmo()?
            .handle_at(self.tool, |point| self.screen_position(point), position)
    }

    /// The 3D view. Left drag moves the object or handle under the pointer
    /// and otherwise orbits; right or middle drag pans; scrolling zooms; a
    /// click selects; a double click frames everything.
    fn viewport(&mut self, ui: &mut Ui) {
        let (rect, response) = ui.allocate_exact_size(ui.available_size(), Sense::click_and_drag());
        self.view_rect = rect;
        if response.drag_started_by(PointerButton::Primary) {
            let press = ui.input(|input| input.pointer.press_origin());
            self.drag = press.and_then(|press| self.start_drag(press));
        }
        let delta = response.drag_delta();
        let delta = Vec2::new(delta.x, delta.y);
        if response.dragged_by(PointerButton::Primary) {
            match (&self.drag, response.interact_pointer_pos()) {
                (Some(_), Some(pointer)) => self.continue_drag(pointer),
                (Some(_), None) => {}
                (None, _) => self.camera.orbit(delta),
            }
        }
        if response.drag_stopped() {
            self.finish_drag();
        }
        if response.dragged_by(PointerButton::Secondary)
            || response.dragged_by(PointerButton::Middle)
        {
            self.camera.pan(delta, rect.height());
        }
        if response.hovered() {
            // With Ctrl held egui turns scrolling into the interface zoom
            // instead, and the scroll delta is zero.
            let scroll = ui.input(|input| input.smooth_scroll_delta.y);
            self.camera.zoom(scroll);
        }
        if response.clicked_by(PointerButton::Primary)
            && let Some(pointer) = response.interact_pointer_pos()
        {
            self.select_at(pointer);
        }
        if response.double_clicked() {
            self.frame_view();
        }
        self.hovered = match &self.drag {
            Some((drag, _)) => Some(drag.handle),
            None => response
                .hover_pos()
                .and_then(|pointer| self.handle_at(pointer)),
        };
        self.paint_viewport(ui, rect);
    }

    /// Select the object under the pointer, or nothing over empty space.
    fn select_at(&mut self, pointer: Pos2) {
        let ray = self.ray_at(pointer);
        self.selected = self
            .document
            .as_ref()
            .and_then(|document| pick(document.model(), &document.transforms(), &ray))
            .map(|(object, _)| object);
    }

    /// Begin dragging a handle of the selected object, or an object itself,
    /// from where the button went down.
    fn start_drag(&mut self, press: Pos2) -> Option<(Drag, Placement)> {
        let document = self.document.as_ref()?;
        let ray = self.ray_at(press);
        // A handle wins over the object behind it.
        let (object, handle, grab, centre) =
            if let (Some(handle), Some(gizmo)) = (self.handle_at(press), self.gizmo()) {
                let object = self.selected?;
                (object, handle, ray.at_height(gizmo.centre.z)?, gizmo.centre)
            } else {
                let (object, t) = pick(document.model(), &document.transforms(), &ray)?;
                let centre = Gizmo::new(&document.placed_bounds(object)?).centre;
                (object, Handle::Body, ray.at(t), centre)
            };
        self.selected = Some(object);
        let start = document.placement(object)?;
        let drag = Drag {
            object,
            handle,
            start,
            grab,
            centre,
        };
        Some((drag, start))
    }

    /// Follow the pointer with the dragged object.
    fn continue_drag(&mut self, pointer: Pos2) {
        let ray = self.ray_at(pointer);
        if let Some((drag, placement)) = &mut self.drag
            && let Some(point) = ray.at_height(drag.height())
        {
            *placement = drag.placement(point);
        }
    }

    /// Keep where the drag left the object, as one edit.
    fn finish_drag(&mut self) {
        let Some((drag, placement)) = self.drag.take() else {
            return;
        };
        if let Some(document) = &mut self.document {
            document.place(drag.object, placement);
        }
        if placement != drag.start {
            self.refresh_mesh();
        }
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
            self.paint_gizmo(ui, rect);
            return;
        };
        // While dragging, the GPU moves the object from where its vertices
        // were built to where the drag has it.
        let moving = self
            .drag
            .as_ref()
            .map_or(Mat4::IDENTITY, |(drag, placement)| {
                Mat4::from(placement.transform() * drag.start.transform().inverse())
            });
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
            moving,
            theme: self.theme,
        });
        let whole_texture = Rect::from_min_max(pos2(0.0, 0.0), pos2(1.0, 1.0));
        ui.painter()
            .image(texture, rect, whole_texture, Color32::WHITE);
        self.paint_gizmo(ui, rect);
    }

    /// Draw the selected object's handles over the 3D view, where the
    /// object is (mid-drag) or stands.
    fn paint_gizmo(&self, ui: &Ui, rect: Rect) {
        let Some(object) = self.selected else {
            return;
        };
        let bounds = match &self.drag {
            Some((drag, placement)) if drag.object == object => placement.bounds(),
            _ => match self
                .document
                .as_ref()
                .and_then(|document| document.placed_bounds(object))
            {
                Some(bounds) => bounds,
                None => return,
            },
        };
        Gizmo::new(&bounds).paint(
            self.tool,
            &ui.painter_at(rect),
            |point| self.screen_position(point),
            self.hovered,
        );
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
