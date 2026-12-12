//! The window driven through `egui_kittest`, as a user would: menus, the
//! object list, the 3D view's mouse controls and Ctrl+scroll zoom. No GPU
//! is needed: without one the 3D view keeps its input but draws no model.

use std::path::PathBuf;
use std::time::{Duration, Instant};

use eframe::egui::{self, Event, Modifiers, MouseWheelSource, MouseWheelUnit, TouchPhase, vec2};
use egui_kittest::Harness;
use egui_kittest::kittest::Queryable;
use layerforge_gui::LayerForgeApp;
use layerforge_gui::app::ZOOM_RANGE;
use layerforge_gui::theme::Theme;

const TWO_TRIANGLES_STL: &str = "solid plate\n\
    facet normal 0 0 1\nouter loop\nvertex 0 0 0\nvertex 30 0 0\nvertex 0 20 0\nendloop\nendfacet\n\
    facet normal 0 0 1\nouter loop\nvertex 30 0 0\nvertex 30 20 5\nvertex 0 20 0\nendloop\nendfacet\n\
    endsolid plate\n";

fn harness() -> Harness<'static, LayerForgeApp> {
    Harness::builder()
        .with_size(vec2(1000.0, 700.0))
        .build_ui_state(
            |ui, app: &mut LayerForgeApp| app.show(ui),
            LayerForgeApp::new(None),
        )
}

/// A model file in the temporary folder, removed when dropped.
struct TemporaryFile(PathBuf);

impl TemporaryFile {
    fn new(name: &str, contents: &str) -> Self {
        let path = std::env::temp_dir().join(name);
        std::fs::write(&path, contents).expect("temporary file is writable");
        Self(path)
    }
}

impl Drop for TemporaryFile {
    fn drop(&mut self) {
        let _ = std::fs::remove_file(&self.0);
    }
}

/// Open a file and step the window until the loading thread has finished.
fn open(harness: &mut Harness<'static, LayerForgeApp>, file: &TemporaryFile) {
    let ctx = harness.ctx.clone();
    harness.state_mut().open(file.0.clone(), &ctx);
    let deadline = Instant::now() + Duration::from_secs(10);
    while harness.state().is_loading() {
        assert!(Instant::now() < deadline, "loading took too long");
        harness.step();
    }
    harness.run();
}

fn wheel(delta: egui::Vec2, modifiers: Modifiers) -> Event {
    Event::MouseWheel {
        unit: MouseWheelUnit::Point,
        delta,
        phase: TouchPhase::Move,
        source: MouseWheelSource::Unknown,
        modifiers,
    }
}

#[test]
fn the_window_starts_dark_and_empty() {
    let mut harness = harness();
    harness.run();

    assert_eq!(harness.state().theme(), Theme::Dark);
    assert!(harness.ctx.global_style().visuals.dark_mode);
    harness.get_by_label("No model open.");
    harness.get_by_label("3D view needs a GPU");
}

#[test]
fn the_view_menu_switches_between_all_four_themes() {
    let mut harness = harness();
    harness.run();

    for theme in [Theme::Light, Theme::DarkBlue, Theme::Gray, Theme::Dark] {
        harness.get_by_label("View").click();
        harness.run();
        harness.get_by_label(theme.label()).click();
        harness.run();

        assert_eq!(harness.state().theme(), theme);
        assert_eq!(
            harness.ctx.global_style().visuals.panel_fill,
            theme.visuals().panel_fill
        );
    }
}

#[test]
fn ctrl_scroll_zooms_the_interface_within_limits() {
    let mut harness = harness();
    harness.run();
    harness.hover_at(egui::pos2(500.0, 350.0));

    harness.event_modifiers(
        wheel(vec2(0.0, 50.0), Modifiers::COMMAND),
        Modifiers::COMMAND,
    );
    harness.run();
    let zoomed_in = harness.ctx.zoom_factor();

    assert!(zoomed_in > 1.0, "zoom stayed at {zoomed_in}");

    for _ in 0..40 {
        harness.event_modifiers(
            wheel(vec2(0.0, -400.0), Modifiers::COMMAND),
            Modifiers::COMMAND,
        );
        harness.run();
    }
    assert!((harness.ctx.zoom_factor() - ZOOM_RANGE.0).abs() < 1e-4);
}

#[test]
fn plain_scrolling_over_the_view_zooms_the_camera_not_the_interface() {
    let mut harness = harness();
    harness.run();
    let distance = harness.state().camera().distance();
    harness.hover_at(egui::pos2(600.0, 350.0));

    harness.event(wheel(vec2(0.0, 120.0), Modifiers::NONE));
    harness.run();

    assert!(harness.state().camera().distance() < distance);
    assert!((harness.ctx.zoom_factor() - 1.0).abs() < f32::EPSILON);
}

#[test]
fn dragging_the_view_orbits_the_camera() {
    let mut harness = harness();
    harness.run();
    let eye = harness.state().camera().eye();

    harness.drag_at(egui::pos2(600.0, 350.0));
    harness.run();
    harness.hover_at(egui::pos2(700.0, 330.0));
    harness.run();
    harness.drop_at(egui::pos2(700.0, 330.0));
    harness.run();

    let moved = harness.state().camera().eye();
    assert!(moved.distance(eye) > 1.0);
    assert!(
        (moved.distance(harness.state().camera().target()) - harness.state().camera().distance())
            .abs()
            < 1e-2
    );
}

#[test]
fn an_opened_model_is_listed_and_its_objects_can_be_selected() {
    let file = TemporaryFile::new("layerforge-gui-ui-plate.stl", TWO_TRIANGLES_STL);
    let mut harness = harness();
    harness.run();

    open(&mut harness, &file);

    assert_eq!(
        harness.state().model().map(|model| model.objects.len()),
        Some(1)
    );
    assert!(
        harness.state().status().contains("2 triangles"),
        "{}",
        harness.state().status()
    );
    let object = harness
        .state()
        .model()
        .map(|model| model.objects[0].name.clone())
        .unwrap_or_default();
    harness.get_by_label(&object).click();
    harness.run();

    assert_eq!(harness.state().selected(), Some(0));
    harness.get_by_label("Triangles: 2");
    harness.get_by_label("Size: 30.0 x 20.0 x 5.0 mm");

    harness.get_by_label(&object).click();
    harness.run();
    assert_eq!(harness.state().selected(), None);
}

#[test]
fn a_file_that_fails_to_load_says_why_and_keeps_the_old_model() {
    let good = TemporaryFile::new("layerforge-gui-ui-good.stl", TWO_TRIANGLES_STL);
    let bad = TemporaryFile::new("layerforge-gui-ui-bad.obj", "f 1 2 3\n");
    let mut harness = harness();
    harness.run();
    open(&mut harness, &good);

    open(&mut harness, &bad);

    assert!(
        harness
            .state()
            .status()
            .starts_with("Could not open layerforge-gui-ui-bad.obj")
    );
    assert!(harness.state().model().is_some());
}
