//! The window driven through `egui_kittest`, as a user would: menus, the
//! object list, the 3D view's mouse controls and Ctrl+scroll zoom. No GPU
//! is needed: without one the 3D view keeps its input but draws no model.

use std::fmt::Write as _;
use std::path::PathBuf;
use std::time::{Duration, Instant};

use eframe::egui::{self, Event, Modifiers, MouseWheelSource, MouseWheelUnit, TouchPhase, vec2};
use egui_kittest::Harness;
use egui_kittest::kittest::Queryable;
use layerforge_core::glam::Vec3;
use layerforge_gui::LayerForgeApp;
use layerforge_gui::app::ZOOM_RANGE;
use layerforge_gui::gizmo::Tool;
use layerforge_gui::theme::Theme;

const TWO_TRIANGLES_STL: &str = "solid plate\n\
    facet normal 0 0 1\nouter loop\nvertex 0 0 0\nvertex 30 0 0\nvertex 0 20 0\nendloop\nendfacet\n\
    facet normal 0 0 1\nouter loop\nvertex 30 0 0\nvertex 30 20 5\nvertex 0 20 0\nendloop\nendfacet\n\
    endsolid plate\n";

/// A 20 mm cube standing in the middle of a 220 mm bed, as ASCII STL.
fn cube_stl() -> String {
    box_stl(Vec3::new(100.0, 100.0, 0.0), Vec3::splat(20.0))
}

/// A box from `low`, `size` across, as ASCII STL.
fn box_stl(low: Vec3, size: Vec3) -> String {
    let corner = |index: usize| {
        let bit = |mask: usize, low: f32, size: f32| {
            if index & mask == 0 { low } else { low + size }
        };
        [
            bit(1, low.x, size.x),
            bit(2, low.y, size.y),
            bit(4, low.z, size.z),
        ]
    };
    let faces = [
        [0, 2, 1],
        [1, 2, 3],
        [4, 5, 6],
        [5, 7, 6],
        [0, 1, 4],
        [1, 5, 4],
        [2, 6, 3],
        [3, 6, 7],
        [0, 4, 2],
        [2, 4, 6],
        [1, 3, 5],
        [3, 7, 5],
    ];
    let mut stl = String::from("solid cube\n");
    for face in faces {
        stl.push_str("facet normal 0 0 0\nouter loop\n");
        for index in face {
            let [x, y, z] = corner(index);
            writeln!(stl, "vertex {x} {y} {z}").expect("writing to a String cannot fail");
        }
        stl.push_str("endloop\nendfacet\n");
    }
    stl.push_str("endsolid cube\n");
    stl
}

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

/// Press over one point of the bed's space, move over another in a few
/// frames, and let go.
fn drag(harness: &mut Harness<'static, LayerForgeApp>, from: Vec3, to: Vec3) {
    let (from, to) = (screen(harness, from), screen(harness, to));
    harness.hover_at(from);
    harness.run();
    harness.drag_at(from);
    harness.run();
    for step in 1..=4 {
        #[allow(clippy::cast_precision_loss)]
        harness.hover_at(from + (to - from) * (step as f32 / 4.0));
        harness.run();
    }
    harness.drop_at(to);
    harness.run();
}

fn screen(harness: &Harness<'static, LayerForgeApp>, point: Vec3) -> egui::Pos2 {
    harness
        .state()
        .screen_position(point)
        .expect("the point is in view")
}

/// Click the first object in the object list.
fn select_first(harness: &mut Harness<'static, LayerForgeApp>) {
    let name = harness
        .state()
        .model()
        .map(|model| model.objects[0].name.clone())
        .unwrap_or_default();
    harness.get_by_label(&name).click();
    harness.run();
}

/// A harness with the cube open and the 3D view drawn once.
fn with_cube(file: &TemporaryFile) -> Harness<'static, LayerForgeApp> {
    let mut harness = harness();
    harness.run();
    open(&mut harness, file);
    harness
}

#[test]
fn clicking_an_object_in_the_view_selects_it_and_clicking_the_bed_clears_it() {
    let file = TemporaryFile::new("layerforge-gui-ui-pick.stl", &cube_stl());
    let mut harness = with_cube(&file);

    let top = screen(&harness, Vec3::new(110.0, 110.0, 20.0));
    harness.hover_at(top);
    harness.run();
    harness.drag_at(top);
    harness.drop_at(top);
    harness.run();
    assert_eq!(harness.state().selected(), Some(0));

    let corner = screen(&harness, Vec3::new(10.0, 200.0, 0.0));
    harness.hover_at(corner);
    harness.run();
    harness.drag_at(corner);
    harness.drop_at(corner);
    harness.run();
    assert_eq!(harness.state().selected(), None);
}

#[test]
fn dragging_an_object_moves_it_across_the_bed_and_undo_puts_it_back() {
    let file = TemporaryFile::new("layerforge-gui-ui-move.stl", &cube_stl());
    let mut harness = with_cube(&file);
    let grab = Vec3::new(110.0, 110.0, 20.0);

    drag(&mut harness, grab, grab + Vec3::new(30.0, -20.0, 0.0));

    let offset = harness
        .state()
        .placement(0)
        .expect("the cube is placed")
        .offset;
    assert!(
        offset.distance(Vec3::new(30.0, -20.0, 0.0)) < 1.0,
        "moved by {offset}"
    );
    assert_eq!(harness.state().selected(), Some(0));

    harness.key_press_modifiers(Modifiers::COMMAND, egui::Key::Z);
    harness.run();
    assert_eq!(
        harness
            .state()
            .placement(0)
            .map(|placement| placement.offset),
        Some(Vec3::ZERO)
    );

    harness.key_press_modifiers(Modifiers::COMMAND, egui::Key::Y);
    harness.run();
    assert_eq!(
        harness
            .state()
            .placement(0)
            .map(|placement| placement.offset),
        Some(offset)
    );
}

#[test]
fn the_x_arrow_moves_along_x_only() {
    let file = TemporaryFile::new("layerforge-gui-ui-arrow.stl", &cube_stl());
    let mut harness = with_cube(&file);
    select_first(&mut harness);
    let gizmo = harness
        .state()
        .gizmo()
        .expect("the selected cube has handles");
    let tip = gizmo.centre + Vec3::X * gizmo.radius * 0.8;

    drag(&mut harness, tip, tip + Vec3::new(15.0, 25.0, 0.0));

    let offset = harness
        .state()
        .placement(0)
        .expect("the cube is placed")
        .offset;
    assert!(
        (offset.x - 15.0).abs() < 1.0 && offset.y == 0.0,
        "moved by {offset}"
    );
}

#[test]
fn the_ring_turns_and_the_corner_scales_the_selected_object() {
    let file = TemporaryFile::new("layerforge-gui-ui-turn.stl", &cube_stl());
    let mut harness = with_cube(&file);
    select_first(&mut harness);
    let gizmo = harness
        .state()
        .gizmo()
        .expect("the selected cube has handles");
    let at =
        |angle: f32, reach: f32| gizmo.centre + reach * Vec3::new(angle.cos(), angle.sin(), 0.0);

    harness.key_press(egui::Key::R);
    harness.run();
    assert_eq!(harness.state().tool(), Tool::Rotate);
    let quarter = std::f32::consts::FRAC_PI_2;
    drag(
        &mut harness,
        at(0.0, gizmo.radius),
        at(quarter, gizmo.radius),
    );
    let angle = harness
        .state()
        .placement(0)
        .expect("the cube is placed")
        .angle;
    assert!((angle - quarter).abs() < 0.05, "turned by {angle}");

    harness.get_by_label(Tool::Scale.label()).click();
    harness.run();
    let corner = -std::f32::consts::FRAC_PI_4;
    let gizmo = harness
        .state()
        .gizmo()
        .expect("the selected cube has handles");
    let at = |reach: f32| gizmo.centre + reach * Vec3::new(corner.cos(), corner.sin(), 0.0);
    drag(&mut harness, at(gizmo.radius), at(gizmo.radius * 1.5));
    let scale = harness
        .state()
        .placement(0)
        .expect("the cube is placed")
        .scale;
    assert!((scale - 1.5).abs() < 0.05, "scaled by {scale}");
}

#[test]
fn saving_writes_the_plate_as_arranged() {
    let file = TemporaryFile::new("layerforge-gui-ui-save.stl", &cube_stl());
    let mut harness = with_cube(&file);
    let grab = Vec3::new(110.0, 110.0, 20.0);
    drag(&mut harness, grab, grab + Vec3::new(-40.0, 0.0, 0.0));
    let saved = TemporaryFile(std::env::temp_dir().join("layerforge-gui-ui-saved.3mf"));

    harness.state_mut().save(&saved.0).expect("the plate saves");

    let model = layerforge_io::read_model(&saved.0).expect("the plate reads back");
    let bounds = model.objects[0].parts[0]
        .mesh
        .bounding_box()
        .expect("the cube has vertices");
    assert!(
        (bounds.min.x - 60.0).abs() < 1.0,
        "saved at {}",
        bounds.min.x
    );
    assert!(harness.state().status().starts_with("Saved"));
}

#[test]
fn a_loose_mesh_is_placed_on_the_bed_when_it_loads() {
    let floating = box_stl(Vec3::new(-300.0, -40.0, 12.0), Vec3::new(30.0, 20.0, 10.0));
    let file = TemporaryFile::new("layerforge-gui-ui-loose.stl", &floating);

    let mut harness = with_cube(&file);

    let bounds = harness.state().placement(0).expect("one object").bounds();
    assert!(bounds.min.z.abs() < 1e-4 && bounds.min.x >= 0.0 && bounds.max.x <= 220.0);
    assert!(
        (bounds.center().x - 110.0).abs() < 1e-3,
        "centred at {}",
        bounds.center()
    );
    assert!(harness.state().status().ends_with("placed on the bed"));
    // Placing on load is part of opening, not an edit to undo.
    harness.key_press_modifiers(Modifiers::COMMAND, egui::Key::Z);
    harness.run();
    assert_eq!(
        harness
            .state()
            .placement(0)
            .map(|placement| placement.bounds()),
        Some(bounds)
    );
}

#[test]
fn arrange_spreads_stacked_objects_and_one_undo_puts_them_back() {
    let cube = |name: &str| {
        let mesh = layerforge_io::parse_stl(cube_stl().as_bytes()).expect("the cube parses");
        layerforge_core::ModelObject::from_mesh(name, mesh)
    };
    let model = layerforge_core::Model {
        objects: vec![cube("a"), cube("b"), cube("c")],
        ..layerforge_core::Model::default()
    };
    let file = TemporaryFile(std::env::temp_dir().join("layerforge-gui-ui-stacked.3mf"));
    layerforge_io::write_model(&file.0, &model).expect("the project saves");
    let mut harness = with_cube(&file);
    let footprint = |harness: &Harness<'static, LayerForgeApp>, object| {
        let bounds = harness
            .state()
            .placement(object)
            .expect("three objects")
            .bounds();
        (bounds.min.x, bounds.min.y)
    };
    assert_eq!(footprint(&harness, 0), footprint(&harness, 1));

    harness.get_by_label("Arrange (A)").click();
    harness.run();

    let spots: Vec<(f32, f32)> = (0..3).map(|object| footprint(&harness, object)).collect();
    assert!(
        spots[0] != spots[1] && spots[1] != spots[2] && spots[0] != spots[2],
        "{spots:?}"
    );
    assert!(harness.state().status().starts_with("Arranged"));

    harness.key_press_modifiers(Modifiers::COMMAND, egui::Key::Z);
    harness.run();
    assert_eq!(footprint(&harness, 0), footprint(&harness, 2));
}

#[test]
fn orient_lays_a_standing_post_down_and_undo_stands_it_up() {
    let post = box_stl(Vec3::new(100.0, 100.0, 0.0), Vec3::new(5.0, 30.0, 40.0));
    let file = TemporaryFile::new("layerforge-gui-ui-post.stl", &post);
    let mut harness = with_cube(&file);
    let height = |harness: &Harness<'static, LayerForgeApp>| {
        harness
            .state()
            .placement(0)
            .expect("one object")
            .bounds()
            .size()
            .z
    };
    assert!((height(&harness) - 40.0).abs() < 1e-3);

    harness.key_press(egui::Key::O);
    harness.run();

    assert!(
        (height(&harness) - 5.0).abs() < 1e-2,
        "now {} tall",
        height(&harness)
    );
    assert_eq!(harness.state().status(), "Turned 1 object the best way up.");

    harness.key_press_modifiers(Modifiers::COMMAND, egui::Key::Z);
    harness.run();
    assert!((height(&harness) - 40.0).abs() < 1e-3);
}

/// Click a point of the 3D view.
fn click(harness: &mut Harness<'static, LayerForgeApp>, point: Vec3) {
    let at = screen(harness, point);
    harness.hover_at(at);
    harness.run();
    harness.drag_at(at);
    harness.drop_at(at);
    harness.run();
}

#[test]
fn plates_sit_side_by_side_and_arrange_works_on_the_active_one() {
    let cube = |name: &str| {
        let mesh = layerforge_io::parse_stl(cube_stl().as_bytes()).expect("the cube parses");
        layerforge_core::ModelObject::from_mesh(name, mesh)
    };
    let plate = |objects: Vec<usize>| layerforge_core::Plate {
        objects,
        ..layerforge_core::Plate::default()
    };
    // "b" and "c" stand in the same spot on plate 2.
    let model = layerforge_core::Model {
        objects: vec![cube("a"), cube("b"), cube("c")],
        plates: vec![plate(vec![0]), plate(vec![1, 2])],
        ..layerforge_core::Model::default()
    };
    let file = TemporaryFile(std::env::temp_dir().join("layerforge-gui-ui-plates.3mf"));
    layerforge_io::write_model(&file.0, &model).expect("the project saves");
    let mut harness = with_cube(&file);
    assert_eq!(harness.state().plates().len(), 2);
    assert!(harness.state().status().ends_with("on 2 plates"));
    // In the plate bar and as a heading in the object list.
    assert_eq!(harness.get_all_by_label("Plate 2").count(), 2);

    // Plate 2's bed starts 264 mm along X (1.2 beds); clicking it there
    // makes it the active plate, and clicking "c" selects it.
    click(&mut harness, Vec3::new(264.0 + 10.0, 200.0, 0.0));
    assert_eq!(harness.state().plate(), 1);
    assert_eq!(harness.state().selected(), None);
    click(&mut harness, Vec3::new(264.0 + 110.0, 110.0, 20.0));
    assert!(harness.state().selected().is_some_and(|object| object > 0));
    harness.key_press(egui::Key::A);
    harness.run();

    let spot = |harness: &Harness<'static, LayerForgeApp>, object| {
        let bounds = harness
            .state()
            .placement(object)
            .expect("three objects")
            .bounds();
        (bounds.min.x, bounds.min.y)
    };
    assert_ne!(spot(&harness, 1), spot(&harness, 2));
    assert_eq!(spot(&harness, 0), (100.0, 100.0));
    assert_eq!(harness.state().status(), "Arranged Plate 2.");

    harness.get_by_label("Add plate").click();
    harness.run();
    assert_eq!(
        (harness.state().plates().len(), harness.state().plate()),
        (3, 2)
    );
    harness.get_by_label("Remove plate").click();
    harness.run();
    assert_eq!(harness.state().plates().len(), 2);
    harness.key_press_modifiers(Modifiers::COMMAND, egui::Key::Z);
    harness.run();
    assert_eq!(harness.state().plates().len(), 3);
}

#[test]
fn the_settings_panel_switches_views_searches_and_undoes_an_edit() {
    use egui::accesskit::Role;

    let file = TemporaryFile::new("layerforge-gui-ui-settings.stl", &cube_stl());
    let mut harness = with_cube(&file);

    // The simple view of the process settings leaves the finer ones out.
    harness.get_by_role_and_label(Role::SpinButton, "Layer height");
    assert!(harness.query_by_label("Resolution").is_none());
    harness.get_by_label("Advanced").click();
    harness.run();
    harness.get_by_role_and_label(Role::SpinButton, "Resolution");

    harness.get_by_label("Printer").click();
    harness.run();
    harness.get_by_role_and_label(Role::SpinButton, "Retraction length");

    // A search spans every section and leaves only what matches.
    // The search box is the first text input, above the settings.
    harness
        .get_all_by_role(Role::TextInput)
        .next()
        .expect("the panel has a search box")
        .click();
    harness.run();
    harness
        .get_all_by_role(Role::TextInput)
        .next()
        .expect("the panel has a search box")
        .type_text("enable_support");
    harness.run();
    assert!(harness.query_by_label("Retraction length").is_none());

    harness
        .get_by_role_and_label(Role::CheckBox, "Supports")
        .click();
    harness.run();
    let enabled = |harness: &Harness<'static, LayerForgeApp>| {
        harness
            .state()
            .settings()
            .and_then(|settings| settings.first("enable_support"))
            .map(str::to_owned)
    };
    assert_eq!(enabled(&harness).as_deref(), Some("1"));

    harness.key_press_modifiers(Modifiers::COMMAND, egui::Key::Z);
    harness.run();
    assert_eq!(enabled(&harness), None);
}

/// Step the window until the plate has been sliced.
fn wait_for_slice(harness: &mut Harness<'static, LayerForgeApp>) {
    // One frame takes in the queued input that starts slicing.
    harness.step();
    let deadline = Instant::now() + Duration::from_secs(60);
    while harness.state().is_slicing() {
        assert!(Instant::now() < deadline, "slicing took too long");
        harness.step();
    }
    harness.run();
}

#[test]
fn slicing_shows_the_layer_preview_to_step_through_and_export() {
    use egui::accesskit::Role;
    use layerforge_gui::app::Mode;
    use layerforge_gui::preview::{ColourScheme, Preview};

    let file = TemporaryFile::new("layerforge-gui-ui-preview.stl", &cube_stl());
    let mut harness = with_cube(&file);

    harness.key_press_modifiers(Modifiers::COMMAND, egui::Key::R);
    wait_for_slice(&mut harness);

    assert_eq!(harness.state().mode(), Mode::Preview);
    assert!(
        harness
            .state()
            .status()
            .starts_with("Sliced Plate 1: 100 layers")
    );
    let preview = harness.state().preview().expect("the plate was sliced");
    // The 20 mm cube in 0.2 mm layers, all of it shown.
    assert_eq!(preview.layer_count(), 100);
    assert_eq!(preview.layer(), 99);
    let all = preview.visible();
    assert_eq!(all.end as usize, preview.sliced().toolpaths.moves.len());
    harness.get_by_role_and_label(Role::CheckBox, "Outer wall");

    // Down a layer, then back one move on it.
    harness.key_press(egui::Key::ArrowDown);
    harness.key_press(egui::Key::ArrowLeft);
    harness.run();
    let preview = harness.state().preview().expect("still sliced");
    assert_eq!(preview.layer(), 98);
    assert_eq!(preview.step(), preview.steps() - 1);
    let line = preview.current_line().expect("a move is shown").to_owned();
    assert!(line.starts_with("G1 "), "{line}");
    harness.get_by_label(&line);

    harness
        .get_by_role_and_label(Role::ComboBox, "Colour by")
        .click();
    harness.run();
    // The settings panel has a Speed group too; the open list is drawn last.
    harness
        .get_all_by_label("Speed")
        .last()
        .expect("the list offers Speed")
        .click();
    harness.run();
    assert_eq!(
        harness.state().preview().map(Preview::scheme),
        Some(ColourScheme::Speed)
    );

    let gcode = std::env::temp_dir().join("layerforge-gui-ui-preview.gcode");
    harness
        .state_mut()
        .export_gcode(&gcode)
        .expect("the G-code saves");
    let saved = std::fs::read_to_string(&gcode).expect("the G-code reads back");
    std::fs::remove_file(&gcode).expect("temporary file is removable");
    assert!(saved.contains(";LAYER_CHANGE"));

    // Back in Prepare, moving the cube leaves the preview out of date.
    harness.get_by_label("Prepare").click();
    harness.run();
    let grab = Vec3::new(110.0, 110.0, 20.0);
    drag(&mut harness, grab, grab + Vec3::new(20.0, 0.0, 0.0));
    harness.get_by_label("Preview").click();
    harness.run();
    harness.get_by_label_contains("slice it again");
}

#[test]
fn slicing_shows_its_progress_and_escape_cancels_it() {
    let file = TemporaryFile::new("layerforge-gui-ui-cancel.stl", &cube_stl());
    let mut harness = with_cube(&file);

    harness.key_press_modifiers(Modifiers::COMMAND, egui::Key::R);
    // The key starts slicing; the tool bar then offers Cancel.
    harness.step();
    assert!(harness.state().is_slicing());
    harness.get_by_label("Cancel");
    // Escape is read before the finished slice would be, so it always
    // cancels.
    harness.key_press(egui::Key::Escape);
    harness.step();

    assert!(!harness.state().is_slicing());
    assert_eq!(harness.state().status(), "Slicing cancelled.");
    assert!(harness.state().preview().is_none());
    harness.get_by_label_contains("Slice plate");
}
