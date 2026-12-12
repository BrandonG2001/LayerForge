//! Benchmarks for the interface's heavy steps: turning a model into GPU
//! vertices, picking, orienting, arranging, and a whole frame of the window.

use std::hint::black_box;

use criterion::{Criterion, criterion_group, criterion_main};
use eframe::egui::vec2;
use egui_kittest::Harness;
use layerforge_core::glam::Affine3A;
use layerforge_core::glam::{Quat, Vec2, Vec3};
use layerforge_core::{Model, ModelObject, TriangleMesh};
use layerforge_gui::LayerForgeApp;
use layerforge_gui::arrange::{SPACING, arrange};
use layerforge_gui::orient::best_tilt;
use layerforge_gui::pick::{Ray, pick};
use layerforge_gui::scene::{bed_lines, model_vertices};

/// A UV sphere of about a million triangles, as big as a detailed print.
fn sphere(rings: u16, segments: u16) -> TriangleMesh {
    let mut vertices = Vec::new();
    for ring in 0..=rings {
        let polar = std::f32::consts::PI * f32::from(ring) / f32::from(rings);
        for segment in 0..segments {
            let azimuth = std::f32::consts::TAU * f32::from(segment) / f32::from(segments);
            vertices.push(
                50.0 * Vec3::new(
                    polar.sin() * azimuth.cos(),
                    polar.sin() * azimuth.sin(),
                    polar.cos(),
                ),
            );
        }
    }
    let (rings, segments) = (u32::from(rings), u32::from(segments));
    let mut triangles = Vec::new();
    for ring in 0..rings {
        for segment in 0..segments {
            let next = (segment + 1) % segments;
            let [a, b] = [ring * segments + segment, ring * segments + next];
            let [c, d] = [a + segments, b + segments];
            triangles.extend([[a, c, b], [b, c, d]]);
        }
    }
    TriangleMesh::new(vertices, triangles).expect("valid sphere")
}

fn bench_scene(criterion: &mut Criterion) {
    let model = Model {
        objects: vec![ModelObject::from_mesh("sphere", sphere(700, 700))],
        ..Model::default()
    };
    criterion.bench_function("model_vertices_1m_triangles", |bencher| {
        bencher.iter(|| model_vertices(black_box(&model), &[]));
    });
    // A ray down through the sphere's middle: every triangle is tested.
    let ray = Ray {
        origin: Vec3::new(0.0, 0.0, 200.0),
        direction: Vec3::NEG_Z,
    };
    criterion.bench_function("pick_1m_triangles", |bencher| {
        bencher.iter(|| pick(black_box(&model), &[Affine3A::IDENTITY], black_box(&ray)));
    });
    let sphere_mesh = &model.objects[0].parts[0].mesh;
    criterion.bench_function("orient_1m_triangles", |bencher| {
        bencher.iter(|| best_tilt(black_box(&[sphere_mesh]), Quat::IDENTITY));
    });
    // A hundred parts of mixed sizes on a 350 mm bed.
    let sizes: Vec<Vec2> = (0..100u8)
        .map(|index| {
            Vec2::new(
                10.0 + f32::from(index % 7) * 4.0,
                8.0 + f32::from(index % 5) * 5.0,
            )
        })
        .collect();
    criterion.bench_function("arrange_100_objects", |bencher| {
        bencher.iter(|| arrange(black_box(&sizes), [0.0, 0.0, 350.0, 350.0], SPACING));
    });
    criterion.bench_function("bed_lines_350mm", |bencher| {
        bencher.iter(|| bed_lines(black_box([0.0, 0.0, 350.0, 350.0])));
    });
}

fn bench_frame(criterion: &mut Criterion) {
    let mut harness = Harness::builder()
        .with_size(vec2(1280.0, 800.0))
        .build_ui_state(
            |ui, app: &mut LayerForgeApp| app.show(ui),
            LayerForgeApp::new(None),
        );
    harness.run();
    criterion.bench_function("window_frame", |bencher| bencher.iter(|| harness.step()));
}

criterion_group!(benches, bench_scene, bench_frame);
criterion_main!(benches);
