//! The main window: menus, tool bar, object list, status bar and the 3D
//! view, which shows the plates to arrange or, once sliced, the layer
//! preview.

use std::fmt::Write as _;
use std::path::{Path, PathBuf};

use eframe::egui::{
    self, CentralPanel, Color32, Context, Key, KeyboardShortcut, Modifiers, Panel, PointerButton,
    Pos2, Rect, Sense, Ui, ViewportCommand, pos2,
};
use eframe::egui_wgpu::RenderState;
use layerforge_core::glam::{Affine3A, Mat4, Vec2, Vec3};
use layerforge_core::{Aabb, DEFAULT_BED, Model, Plate, Settings};
use layerforge_gcode::LineKind;
use layerforge_io::IoError;

use crate::camera::OrbitCamera;
use crate::document::{Arranged, Document};
use crate::gizmo::{Drag, Gizmo, Handle, Tool, to_screen};
use crate::gpu::{FrameView, SceneRenderer};
use crate::loader::{Loaded, Loading};
use crate::pick::{Ray, pick};
use crate::placement::Placement;
use crate::preview::{ColourScheme, Preview, kind_colour, path_instances, scale_colour};
use crate::scene::{bed_lines, model_vertices, view_bounds};
use crate::settings_panel::SettingsPanel;
use crate::slicing::{Sliced, Slicing};
use crate::theme::Theme;

/// The smallest and largest interface zoom Ctrl+scroll reaches.
pub const ZOOM_RANGE: (f32, f32) = (0.5, 3.0);
/// File types the open dialog offers, as `read_model` knows them.
const MODEL_EXTENSIONS: [&str; 5] = ["3mf", "stl", "obj", "step", "stp"];
/// The object list's least width, in points.
const OBJECT_PANEL_WIDTH: f32 = 220.0;
/// The settings panel's least width, in points.
const SETTINGS_PANEL_WIDTH: f32 = 340.0;
/// Width of the selected object's plate chooser, in points.
const PLATE_CHOOSER_WIDTH: f32 = 110.0;
const UNDO: KeyboardShortcut = KeyboardShortcut::new(Modifiers::COMMAND, Key::Z);
const REDO: KeyboardShortcut = KeyboardShortcut::new(Modifiers::COMMAND, Key::Y);
const REDO_SHIFTED: KeyboardShortcut =
    KeyboardShortcut::new(Modifiers::COMMAND.plus(Modifiers::SHIFT), Key::Z);
const SLICE: KeyboardShortcut = KeyboardShortcut::new(Modifiers::COMMAND, Key::R);
/// Width of the tool bar's slicing progress bar, in points.
const PROGRESS_WIDTH: f32 = 220.0;
/// Width of the preview's legend, in points.
const LEGEND_WIDTH: f32 = 230.0;
/// Room the preview's sliders keep from the 3D view's edges, in points.
const SLIDER_MARGIN: f32 = 16.0;

/// What the 3D view is for.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum Mode {
    /// Arranging objects on the plates.
    #[default]
    Prepare,
    /// Looking through a sliced plate layer by layer.
    Preview,
}

impl Mode {
    /// Both modes, in tab order.
    pub const ALL: [Self; 2] = [Self::Prepare, Self::Preview];

    /// The mode's name for its tab.
    ///
    /// # Returns
    ///
    /// The name.
    #[must_use]
    pub fn label(self) -> &'static str {
        match self {
            Self::Prepare => "Prepare",
            Self::Preview => "Preview",
        }
    }
}

/// The application's state between frames.
pub struct LayerForgeApp {
    theme: Theme,
    /// The theme last given to egui, to set its visuals only on a change.
    applied_theme: Option<Theme>,
    camera: OrbitCamera,
    document: Option<Document>,
    /// The plate arranging and orienting work on.
    plate: usize,
    settings_panel: SettingsPanel,
    mode: Mode,
    /// A plate being sliced in the background.
    slicing: Option<Slicing>,
    /// The last slice, to look through.
    preview: Option<Preview>,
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
            document: None,
            plate: 0,
            settings_panel: SettingsPanel::default(),
            mode: Mode::default(),
            slicing: None,
            preview: None,
            loading: None,
            selected: None,
            tool: Tool::default(),
            drag: None,
            hovered: None,
            view_rect: Rect::NOTHING,
            status: "Open a model with File > Open, or drop one on the window.".into(),
            renderer: render_state.map(SceneRenderer::new),
        };
        app.refresh_beds();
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

    /// The open model's print settings.
    #[must_use]
    pub fn settings(&self) -> Option<&Settings> {
        self.document.as_ref().map(Document::settings)
    }

    /// The open model's plates, each with the objects on it.
    #[must_use]
    pub fn plates(&self) -> &[Plate] {
        self.document.as_ref().map_or(&[], Document::plates)
    }

    /// The index of the plate arranging and orienting work on.
    #[must_use]
    pub fn plate(&self) -> usize {
        self.plate
    }

    /// What the 3D view is for.
    #[must_use]
    pub fn mode(&self) -> Mode {
        self.mode
    }

    /// The last slice, as the layer preview shows it.
    #[must_use]
    pub fn preview(&self) -> Option<&Preview> {
        self.preview.as_ref()
    }

    /// Whether a plate is being sliced.
    #[must_use]
    pub fn is_slicing(&self) -> bool {
        self.slicing.is_some()
    }

    /// Start slicing the active plate in the background; the layer preview
    /// shows it once done.
    ///
    /// # Arguments
    ///
    /// * `ctx` - egui's context, repainted when slicing ends.
    pub fn slice_plate(&mut self, ctx: &Context) {
        let Some(document) = &self.document else {
            return;
        };
        if self.slicing.is_some() {
            return;
        }
        let name = plate_label(self.plate, &document.plates()[self.plate].name);
        let model = document.plate_model(self.plate);
        if model.objects.is_empty() {
            self.status = format!("{name} has nothing to slice.");
            return;
        }
        self.status = format!("Slicing {name}...");
        self.slicing = Some(Slicing::start(model, self.plate, document.revision(), ctx));
    }

    /// Stop slicing, if a plate is being sliced; the last preview stays.
    pub fn cancel_slicing(&mut self) {
        // `take` empties the slot and hands back what was in it; dropping
        // the handle discards whatever the worker still sends.
        if let Some(slicing) = self.slicing.take() {
            slicing.cancel();
            self.status = "Slicing cancelled.".into();
        }
    }

    /// Save the last slice's G-code.
    ///
    /// # Arguments
    ///
    /// * `path` - Where to write it.
    ///
    /// # Errors
    ///
    /// Returns the error from writing, or [`std::io::ErrorKind::NotFound`]
    /// when nothing has been sliced.
    pub fn export_gcode(&mut self, path: &Path) -> std::io::Result<()> {
        let preview = self.preview.as_ref().ok_or_else(|| {
            std::io::Error::new(std::io::ErrorKind::NotFound, "nothing has been sliced")
        })?;
        let result = std::fs::write(path, &preview.sliced().gcode);
        self.status = match &result {
            Ok(()) => format!("Saved {}", file_name(path)),
            Err(error) => format!("Could not save {}: {error}", file_name(path)),
        };
        result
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
        self.receive_sliced();

        Panel::top("menu").show(ui, |ui| self.menu_bar(ui));
        Panel::top("tools").show(ui, |ui| self.tool_bar(ui));
        Panel::bottom("status").show(ui, |ui| self.status_bar(ui));
        // At least as wide as anything the selected object's details hold,
        // so selecting one never widens the panel and shifts the 3D view.
        Panel::left("objects")
            .default_size(OBJECT_PANEL_WIDTH)
            .min_size(OBJECT_PANEL_WIDTH)
            .show(ui, |ui| self.object_list(ui));
        // As wide as its widest editor at least, so editing never widens it
        // and shifts the 3D view.
        let changed = Panel::right("settings")
            .default_size(SETTINGS_PANEL_WIDTH)
            .min_size(SETTINGS_PANEL_WIDTH)
            .show(ui, |ui| {
                self.settings_panel.show(ui, self.document.as_mut())
            })
            .inner;
        if changed {
            // The bed's shape may have changed.
            self.refresh_plates();
        }
        CentralPanel::default()
            .frame(egui::Frame::NONE)
            .show(ui, |ui| self.viewport(ui));
    }

    /// Tool keys (M, R, S), arrange (A), orient (O), undo and redo, and
    /// slicing (Ctrl+R, Escape to cancel); in the preview, the arrow keys
    /// step through layers (up and down) and moves (left and right).
    fn keyboard(&mut self, ctx: &Context) {
        if ctx.egui_wants_keyboard_input() {
            return;
        }
        if ctx.input_mut(|input| input.consume_shortcut(&SLICE)) {
            self.slice_plate(ctx);
        }
        if self.slicing.is_some()
            && ctx.input_mut(|input| input.consume_key(Modifiers::NONE, Key::Escape))
        {
            self.cancel_slicing();
        }
        if self.mode == Mode::Preview {
            self.preview_keys(ctx);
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

    /// Step through the preview's layers and moves with the arrow keys.
    fn preview_keys(&mut self, ctx: &Context) {
        let Some(preview) = &mut self.preview else {
            return;
        };
        let [up, down, left, right] = [
            Key::ArrowUp,
            Key::ArrowDown,
            Key::ArrowLeft,
            Key::ArrowRight,
        ]
        .map(|key| ctx.input_mut(|input| input.consume_key(Modifiers::NONE, key)));
        if up {
            preview.set_layer(preview.layer() + 1);
        }
        if down {
            preview.set_layer(preview.layer().saturating_sub(1));
        }
        if left {
            preview.set_step(preview.step().saturating_sub(1));
        }
        if right {
            preview.set_step(preview.step() + 1);
        }
    }

    /// Take the slice from the slicing thread once it has finished, and
    /// show it in the preview.
    fn receive_sliced(&mut self) {
        let Some(slicing) = &self.slicing else {
            return;
        };
        let Some(result) = slicing.poll() else {
            return;
        };
        let (plate, revision) = (slicing.plate(), slicing.revision());
        self.slicing = None;
        let name = self.document.as_ref().map_or_else(String::new, |document| {
            plate_label(
                plate,
                &document.plates()[plate.min(document.plates().len() - 1)].name,
            )
        });
        match result {
            Ok(sliced) => {
                self.status = slice_report(&name, &sliced);
                self.show_preview(Preview::new(sliced, plate, revision));
            }
            Err(error) => self.status = format!("Could not slice {name}: {}", chain(&error)),
        }
    }

    /// Look through a new slice.
    fn show_preview(&mut self, preview: Preview) {
        if let (Some(renderer), Some(document)) = (&mut self.renderer, &self.document) {
            let moves = &preview.sliced().toolpaths.moves;
            renderer.set_paths(
                &path_instances(moves, document.plate_shift(preview.plate())),
                &preview.colours(),
            );
        }
        self.preview = Some(preview);
        self.mode = Mode::Preview;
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
        // A slice of the old model is no use; its status is replaced below.
        self.cancel_slicing();
        if let Some(renderer) = &mut self.renderer {
            renderer.set_mesh(&loaded.vertices);
        }
        self.status = format!(
            "{}: {} objects, {} triangles",
            file_name(&path),
            loaded.objects.len(),
            loaded.vertices.len() / 3
        );
        self.selected = None;
        self.drag = None;
        self.plate = 0;
        self.mode = Mode::Prepare;
        self.preview = None;
        if let Some(renderer) = &mut self.renderer {
            renderer.clear_paths();
        }
        let mut document = Document::new(path, loaded);
        // Loose meshes (an STL in its own coordinates, say) are laid out on
        // the bed; an arranged project is left as it was saved.
        let settled = document.settle();
        if let Some(fits) = settled {
            self.status.push_str(if fits {
                "; placed on the bed"
            } else {
                "; too big for the bed"
            });
        }
        let plates = document.plates().len();
        if plates > 1 {
            self.status = format!("{} on {plates} plates", self.status);
        }
        self.document = Some(document);
        // The loader drew every object where it loaded, on the first plate.
        if settled.is_some() || plates > 1 {
            self.refresh_mesh();
        }
        self.refresh_beds();
        self.frame_view();
    }

    /// Draw every plate's bed grid.
    fn refresh_beds(&mut self) {
        let Some(renderer) = &mut self.renderer else {
            return;
        };
        let lines = match &self.document {
            Some(document) => (0..document.plates().len())
                .flat_map(|plate| bed_lines(document.plate_bed(plate)))
                .collect(),
            None => bed_lines(DEFAULT_BED),
        };
        renderer.set_bed(&lines);
    }

    /// Redraw the objects and beds after plates change, keeping the
    /// active plate one that exists.
    fn refresh_plates(&mut self) {
        if let Some(document) = &self.document {
            self.plate = self.plate.min(document.plates().len() - 1);
        }
        self.refresh_mesh();
        self.refresh_beds();
    }

    /// Rebuild the drawn triangles after placements change.
    fn refresh_mesh(&mut self) {
        if let (Some(renderer), Some(document)) = (&mut self.renderer, &self.document) {
            renderer.set_mesh(&model_vertices(document.model(), &document.transforms()));
        }
    }

    fn undo(&mut self) {
        let Some(document) = &mut self.document else {
            return;
        };
        let object = document.undo();
        self.show_changed(object);
    }

    fn redo(&mut self) {
        let Some(document) = &mut self.document else {
            return;
        };
        let object = document.redo();
        self.show_changed(object);
    }

    /// Select the object an undo or redo moved, and show its plate.
    fn show_changed(&mut self, object: Option<usize>) {
        if let Some(object) = object {
            self.select(Some(object));
        }
        self.refresh_plates();
    }

    /// Select an object, or nothing, making its plate the active one.
    fn select(&mut self, object: Option<usize>) {
        self.selected = object;
        if let Some(plate) = object
            .zip(self.document.as_ref())
            .and_then(|(object, document)| document.plate_of(object))
        {
            self.plate = plate;
        }
    }

    /// Point the camera at every plate and the objects on them.
    fn frame_view(&mut self) {
        let view = match &self.document {
            Some(document) => {
                // The plates lie in a grid: take the box round every bed.
                let beds = (0..document.plates().len())
                    .map(|plate| document.plate_bed(plate))
                    .fold([f64::MAX, f64::MAX, f64::MIN, f64::MIN], |all, bed| {
                        [
                            all[0].min(bed[0]),
                            all[1].min(bed[1]),
                            all[2].max(bed[2]),
                            all[3].max(bed[3]),
                        ]
                    });
                view_bounds(beds, document.bounds())
            }
            None => view_bounds(DEFAULT_BED, None),
        };
        self.camera.frame(view.min, view.max);
    }

    /// Make a plate the active one and point the camera at it.
    fn show_plate(&mut self, plate: usize) {
        self.plate = plate;
        if let Some(document) = &self.document {
            let view = view_bounds(document.plate_bed(plate), document.plate_bounds(plate));
            self.camera.frame(view.min, view.max);
        }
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
            .add_enabled(
                self.preview.is_some(),
                egui::Button::new("Export G-code..."),
            )
            .clicked()
        {
            let picked = rfd::FileDialog::new()
                .add_filter("G-code", &["gcode"])
                .set_file_name("plate.gcode")
                .save_file();
            if let Some(path) = picked {
                // The status bar reports the outcome either way.
                let _ = self.export_gcode(&path);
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
            for mode in Mode::ALL {
                ui.selectable_value(&mut self.mode, mode, mode.label());
            }
            ui.separator();
            let open = self.document.is_some();
            if self.mode == Mode::Prepare {
                for tool in Tool::ALL {
                    ui.selectable_value(&mut self.tool, tool, tool.label());
                }
                ui.separator();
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
                ui.separator();
            }
            self.plate_bar(ui);
            ui.separator();
            if let Some(slicing) = &self.slicing {
                let progress = slicing.progress();
                ui.add(
                    egui::ProgressBar::new(progress)
                        .desired_width(PROGRESS_WIDTH)
                        .text(format!(
                            "{} {:.0}%",
                            slicing.stage().label(),
                            progress * 100.0
                        )),
                );
                if ui
                    .button("Cancel")
                    .on_hover_text("Stop slicing (Escape)")
                    .clicked()
                {
                    self.cancel_slicing();
                }
            } else {
                let slice = egui::Button::new("Slice plate")
                    .shortcut_text(ui.ctx().format_shortcut(&SLICE));
                if ui.add_enabled(open, slice).clicked() {
                    self.slice_plate(ui.ctx());
                }
            }
        });
    }

    /// Pick the active plate; add, remove and lock plates.
    fn plate_bar(&mut self, ui: &mut Ui) {
        let Some(document) = &self.document else {
            return;
        };
        let mut shown = None;
        for (index, plate) in document.plates().iter().enumerate() {
            if ui
                .selectable_label(self.plate == index, plate_label(index, &plate.name))
                .clicked()
            {
                shown = Some(index);
            }
        }
        let plate = &document.plates()[self.plate];
        let removable = document.plates().len() > 1 && plate.objects.is_empty();
        let mut locked = plate.locked;
        let add = ui.button("Add plate").clicked();
        let remove = ui
            .add_enabled(removable, egui::Button::new("Remove plate"))
            .on_disabled_hover_text("Only an empty plate can be removed, and one must stay.")
            .clicked();
        let lock = ui.checkbox(&mut locked, "Locked").changed();
        let Some(document) = &mut self.document else {
            return;
        };
        if add {
            shown = Some(document.add_plate());
        }
        if remove {
            document.remove_plate(self.plate);
        }
        if lock {
            document.set_locked(self.plate, locked);
        }
        if add || remove {
            self.refresh_plates();
        }
        if let Some(plate) = shown {
            self.selected = None;
            self.show_plate(plate);
        }
    }

    /// Lay the active plate's objects out on the bed, spilling what does
    /// not fit onto new plates.
    fn arrange(&mut self) {
        let Some(document) = &mut self.document else {
            return;
        };
        let name = plate_label(self.plate, &document.plates()[self.plate].name);
        self.status = match document.arrange(self.plate) {
            None => format!("{name} is locked."),
            Some(Arranged { plates, fits }) => {
                let mut status = format!("Arranged {name}");
                match plates {
                    1 => {}
                    2 => status.push_str("; what did not fit went on a new plate"),
                    _ => {
                        let _ = write!(
                            status,
                            "; what did not fit went on {} new plates",
                            plates - 1
                        );
                    }
                }
                if !fits {
                    status.push_str("; some objects are bigger than the bed");
                }
                status.push('.');
                status
            }
        };
        self.refresh_plates();
    }

    /// Turn the selected object, or every object on the active plate when
    /// none is selected, the way up that prints best.
    fn orient(&mut self) {
        let Some(document) = &mut self.document else {
            return;
        };
        let objects: Vec<usize> = match self.selected {
            Some(object) => vec![object],
            None => document.plates()[self.plate].objects.clone(),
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
            if self.loading.is_some() || self.slicing.is_some() {
                ui.spinner();
            }
            ui.label(&self.status);
            ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                ui.label(format!("Zoom {:.0}%", ui.ctx().zoom_factor() * 100.0));
            });
        });
    }

    /// The objects, plate by plate, and the selected one's details.
    fn object_list(&mut self, ui: &mut Ui) {
        ui.heading("Objects");
        let Some(document) = &self.document else {
            ui.label("No model open.");
            return;
        };
        ui.label(file_name(document.path()));
        ui.separator();
        let mut clicked = None;
        egui::ScrollArea::vertical().show(ui, |ui| {
            for (index, plate) in document.plates().iter().enumerate() {
                ui.strong(plate_label(index, &plate.name));
                for &object in &plate.objects {
                    let selected = self.selected == Some(object);
                    let name = &document.objects()[object].name;
                    if ui.selectable_label(selected, name).clicked() {
                        clicked = Some((!selected).then_some(object));
                    }
                }
            }
        });
        let Some(index) = self.selected else {
            if let Some(object) = clicked {
                self.select(object);
            }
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
        let current = document.plate_of(index).unwrap_or(0);
        let mut target = current;
        let plates = document.plates();
        ui.horizontal(|ui| {
            let label = ui.label("Plate");
            // A fixed width inside the panel's: one sized to the room left
            // grows the panel.
            egui::ComboBox::from_id_salt("plate")
                .width(PLATE_CHOOSER_WIDTH)
                .selected_text(plate_label(current, &plates[current].name))
                .show_ui(ui, |ui| {
                    for (plate, details) in plates.iter().enumerate() {
                        ui.selectable_value(&mut target, plate, plate_label(plate, &details.name));
                    }
                    ui.selectable_value(&mut target, plates.len(), "New plate");
                })
                .response
                .labelled_by(label.id);
        });
        if let Some(object) = clicked {
            self.select(object);
        }
        if target != current
            && let Some(document) = &mut self.document
            && document.move_to_plate(index, target)
        {
            self.plate = target;
            self.refresh_plates();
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
        let preparing = self.mode == Mode::Prepare;
        if preparing && response.drag_started_by(PointerButton::Primary) {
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
        if preparing
            && response.clicked_by(PointerButton::Primary)
            && let Some(pointer) = response.interact_pointer_pos()
        {
            self.select_at(pointer);
        }
        if response.double_clicked() {
            self.frame_view();
        }
        self.hovered = match &self.drag {
            Some((drag, _)) => Some(drag.handle),
            None if preparing => response
                .hover_pos()
                .and_then(|pointer| self.handle_at(pointer)),
            None => None,
        };
        self.paint_viewport(ui, rect);
        if self.mode == Mode::Preview {
            self.preview_controls(ui, rect);
        }
    }

    /// The preview's legend, layer and move sliders, and the G-code line
    /// the nozzle has reached, over the 3D view.
    fn preview_controls(&mut self, ui: &mut Ui, rect: Rect) {
        let Some(preview) = &self.preview else {
            let note = if self.slicing.is_some() {
                "Slicing..."
            } else {
                "Slice the plate to see its layers (Slice plate in the tool bar)."
            };
            ui.put(
                Rect::from_center_size(rect.center(), egui::vec2(rect.width(), 24.0)),
                egui::Label::new(egui::RichText::new(note).weak()).selectable(false),
            );
            return;
        };
        let stale = self.document.as_ref().is_none_or(|document| {
            document.revision() != preview.revision() || self.plate != preview.plate()
        });
        let mut changed = PreviewChange::default();
        let legend = Rect::from_min_size(
            rect.min + egui::vec2(8.0, 8.0),
            egui::vec2(LEGEND_WIDTH, rect.height() - 16.0),
        );
        ui.scope_builder(egui::UiBuilder::new().max_rect(legend), |ui| {
            egui::Frame::popup(ui.style()).show(ui, |ui| {
                changed = legend_ui(ui, preview, stale);
            });
        });
        let mut layer = preview.layer() + 1;
        let layer_slider = Rect::from_min_max(
            pos2(rect.max.x - 90.0, rect.min.y + SLIDER_MARGIN),
            pos2(rect.max.x - SLIDER_MARGIN, rect.max.y - 90.0),
        );
        ui.scope_builder(egui::UiBuilder::new().max_rect(layer_slider), |ui| {
            ui.spacing_mut().slider_width = layer_slider.height() - 40.0;
            ui.vertical_centered(|ui| {
                let label = ui.label("Layer");
                let count = preview.layer_count().max(1);
                if ui
                    .add(egui::Slider::new(&mut layer, 1..=count).vertical())
                    .labelled_by(label.id)
                    .changed()
                {
                    changed.layer = Some(layer - 1);
                }
                if let Some(z) = preview.layer_z() {
                    ui.label(format!("{z:.2} mm"));
                }
            });
        });
        let mut step = preview.step();
        let move_slider = Rect::from_min_max(
            pos2(legend.max.x + SLIDER_MARGIN, rect.max.y - 64.0),
            pos2(layer_slider.min.x - SLIDER_MARGIN, rect.max.y - 8.0),
        );
        ui.scope_builder(egui::UiBuilder::new().max_rect(move_slider), |ui| {
            ui.horizontal(|ui| {
                let label = ui.label("Move");
                ui.spacing_mut().slider_width = (ui.available_width() - 80.0).max(40.0);
                if ui
                    .add(egui::Slider::new(&mut step, 0..=preview.steps()))
                    .labelled_by(label.id)
                    .changed()
                {
                    changed.step = Some(step);
                }
            });
            let line = preview.current_line().unwrap_or("");
            ui.add(egui::Label::new(egui::RichText::new(line).monospace()).truncate());
        });
        self.paint_nozzle(ui, rect);
        self.apply_preview_change(changed);
    }

    /// Mark where the nozzle has got to in the preview.
    fn paint_nozzle(&self, ui: &Ui, rect: Rect) {
        let (Some(preview), Some(document)) = (&self.preview, &self.document) else {
            return;
        };
        let Some(point) = preview.current_move().and_then(|printed| {
            self.screen_position(printed.to + document.plate_shift(preview.plate()))
        }) else {
            return;
        };
        let painter = ui.painter_at(rect);
        painter.circle_filled(point, 5.0, Color32::WHITE);
        painter.circle_stroke(point, 5.0, egui::Stroke::new(1.5, Color32::BLACK));
    }

    /// Apply what the preview's controls changed, recolouring the moves
    /// when the colours changed.
    fn apply_preview_change(&mut self, changed: PreviewChange) {
        let Some(preview) = &mut self.preview else {
            return;
        };
        if let Some(layer) = changed.layer {
            preview.set_layer(layer);
        }
        if let Some(step) = changed.step {
            preview.set_step(step);
        }
        if let Some(only_layer) = changed.only_layer {
            preview.set_only_layer(only_layer);
        }
        let mut recolour = false;
        if let Some(scheme) = changed.scheme {
            preview.set_scheme(scheme);
            recolour = true;
        }
        if let Some((kind, hidden)) = changed.hidden {
            preview.set_hidden(kind, hidden);
            recolour = true;
        }
        if recolour && let Some(renderer) = &mut self.renderer {
            renderer.set_path_colours(&preview.colours());
        }
    }

    /// Select the object under the pointer, or nothing over empty space.
    /// Over empty space on a plate's bed, that plate becomes the active one.
    fn select_at(&mut self, pointer: Pos2) {
        let ray = self.ray_at(pointer);
        let Some(document) = &self.document else {
            return;
        };
        let hit = pick(document.model(), &document.transforms(), &ray).map(|(object, _)| object);
        let bed = ray
            .at_height(0.0)
            .and_then(|point| document.plate_at(point));
        self.select(hit);
        if hit.is_none()
            && let Some(plate) = bed
        {
            self.plate = plate;
        }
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
        let start = document.placement(object)?;
        self.select(Some(object));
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
        let paths = self.drawn_paths();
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
        let moving = match (&self.drag, &self.document) {
            (Some((drag, placement)), Some(document)) => {
                // In the view the object also carries its plate's shift.
                let shift = Affine3A::from_translation(document.shift_of(drag.object));
                Mat4::from(
                    shift
                        * placement.transform()
                        * drag.start.transform().inverse()
                        * shift.inverse(),
                )
            }
            _ => Mat4::IDENTITY,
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
            moving,
            theme: self.theme,
            paths,
        });
        let whole_texture = Rect::from_min_max(pos2(0.0, 0.0), pos2(1.0, 1.0));
        ui.painter()
            .image(texture, rect, whole_texture, Color32::WHITE);
        self.paint_gizmo(ui, rect);
    }

    /// The preview's moves to draw, in the preview with a slice.
    fn drawn_paths(&self) -> Option<(u32, u32)> {
        if self.mode != Mode::Preview {
            return None;
        }
        let visible = self.preview.as_ref().map_or(0..0, Preview::visible);
        Some((visible.start, visible.end))
    }

    /// Draw the selected object's handles over the 3D view, where the
    /// object is (mid-drag) or stands.
    fn paint_gizmo(&self, ui: &Ui, rect: Rect) {
        if self.mode != Mode::Prepare {
            return;
        }
        let Some(object) = self.selected else {
            return;
        };
        let Some(document) = &self.document else {
            return;
        };
        let bounds = match &self.drag {
            Some((drag, placement)) if drag.object == object => {
                let bounds = placement.bounds();
                let shift = document.shift_of(object);
                Aabb {
                    min: bounds.min + shift,
                    max: bounds.max + shift,
                }
            }
            _ => match document.placed_bounds(object) {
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

/// What the preview's controls changed in one frame.
#[derive(Debug, Clone, Copy, Default)]
struct PreviewChange {
    layer: Option<usize>,
    step: Option<usize>,
    only_layer: Option<bool>,
    scheme: Option<ColourScheme>,
    hidden: Option<(LineKind, bool)>,
}

/// The preview's legend: what the colours mean, which features show, and
/// the print's totals.
fn legend_ui(ui: &mut Ui, preview: &Preview, stale: bool) -> PreviewChange {
    let mut changed = PreviewChange::default();
    ui.set_width(LEGEND_WIDTH - 16.0);
    if stale {
        ui.colored_label(
            ui.visuals().warn_fg_color,
            "The plate has changed since it was sliced; slice it again.",
        );
    }
    let mut scheme = preview.scheme();
    ui.horizontal(|ui| {
        let label = ui.label("Colour by");
        egui::ComboBox::from_id_salt("colour scheme")
            .selected_text(scheme.label())
            .show_ui(ui, |ui| {
                for option in ColourScheme::ALL {
                    ui.selectable_value(&mut scheme, option, option.label());
                }
            })
            .response
            .labelled_by(label.id);
    });
    if scheme != preview.scheme() {
        changed.scheme = Some(scheme);
    }
    ui.separator();
    for kind in preview.kinds() {
        let mut shown = !preview.is_hidden(kind);
        ui.horizontal(|ui| {
            if preview.scheme() == ColourScheme::Feature {
                let (swatch, _) = ui.allocate_exact_size(egui::vec2(12.0, 12.0), Sense::hover());
                ui.painter().rect_filled(swatch, 2.0, kind_colour(kind));
            }
            if ui.checkbox(&mut shown, kind.label()).changed() {
                changed.hidden = Some((kind, !shown));
            }
        });
    }
    if preview.scheme() != ColourScheme::Feature {
        ui.separator();
        scale_ui(ui, preview);
    }
    ui.separator();
    let mut only_layer = preview.only_layer();
    if ui.checkbox(&mut only_layer, "This layer only").changed() {
        changed.only_layer = Some(only_layer);
    }
    let summary = &preview.sliced().summary;
    ui.label(format!(
        "About {}, {:.2} m ({:.1} g) of filament",
        summary.print_time(),
        summary.filament_mm / 1000.0,
        summary.filament_g
    ));
    let notes = &preview.sliced().notes;
    if !notes.is_empty() {
        egui::CollapsingHeader::new(format!("Settings not followed ({})", notes.len())).show(
            ui,
            |ui| {
                for note in notes {
                    ui.label(note);
                }
            },
        );
    }
    changed
}

/// The colour scale of a speed, flow or width scheme, from its lowest
/// value to its highest.
fn scale_ui(ui: &mut Ui, preview: &Preview) {
    const STEPS: u8 = 24;
    let (low, high) = preview.range();
    let unit = preview.scheme().unit();
    let (bar, _) = ui.allocate_exact_size(egui::vec2(ui.available_width(), 12.0), Sense::hover());
    let width = bar.width() / f32::from(STEPS);
    for step in 0..STEPS {
        let left = bar.min.x + width * f32::from(step);
        ui.painter().rect_filled(
            Rect::from_min_size(pos2(left, bar.min.y), egui::vec2(width + 0.5, bar.height())),
            0.0,
            scale_colour(f32::from(step) / f32::from(STEPS - 1)),
        );
    }
    ui.horizontal(|ui| {
        ui.label(format!("{low:.1} {unit}"));
        ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
            ui.label(format!("{high:.1} {unit}"));
        });
    });
}

/// The status bar's report on a finished slice.
fn slice_report(name: &str, sliced: &Sliced) -> String {
    let summary = &sliced.summary;
    format!(
        "Sliced {name}: {} layers, about {}, {:.2} m ({:.1} g) of filament",
        summary.layers,
        summary.print_time(),
        summary.filament_mm / 1000.0,
        summary.filament_g
    )
}

/// A plate's name for buttons and messages: its own, else "Plate N".
fn plate_label(index: usize, name: &str) -> String {
    if name.is_empty() {
        format!("Plate {}", index + 1)
    } else {
        name.to_owned()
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
