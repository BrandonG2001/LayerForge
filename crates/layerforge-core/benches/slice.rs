//! Slicing benchmarks on a closed 1M-triangle model: layer planning, plane
//! intersection and chaining, the union into regions, splitting them by a
//! modifier's settings, and sorting regions into surfaces.

use std::f32::consts::TAU;
use std::hint::black_box;

use criterion::{Criterion, criterion_group, criterion_main};
use layerforge_core::glam::Vec3;
use layerforge_core::{
    AdaptiveLayerSettings, Coord, ModelObject, ObjectPart, PartKind, SettingValue, ShellSettings,
    TriangleMesh, adaptive_layers, classify_layers, classify_regions, fixed_layers, slice_mesh,
    slice_object, slice_object_regions, union_each,
};

/// Segments around the ring and around the tube: 1000 x 500 quads.
const RING_SEGMENTS: u32 = 1000;
const TUBE_SEGMENTS: u32 = 500;

/// A torus standing on its edge on the bed: ring radius 40 mm, tube radius
/// 15 mm, so 110 mm tall.
fn standing_torus() -> TriangleMesh {
    let (ring, tube) = (40.0_f32, 15.0_f32);
    #[allow(clippy::cast_precision_loss)]
    let vertices = (0..RING_SEGMENTS)
        .flat_map(|i| (0..TUBE_SEGMENTS).map(move |j| (i, j)))
        .map(|(i, j)| {
            let u = TAU * i as f32 / RING_SEGMENTS as f32;
            let v = TAU * j as f32 / TUBE_SEGMENTS as f32;
            let radius = ring + tube * v.cos();
            // Ring in the XZ plane, so the torus stands upright.
            Vec3::new(
                110.0 + radius * u.cos(),
                110.0 + tube * v.sin(),
                55.0 + radius * u.sin(),
            )
        })
        .collect();
    let index = |i: u32, j: u32| (i % RING_SEGMENTS) * TUBE_SEGMENTS + j % TUBE_SEGMENTS;
    let triangles = (0..RING_SEGMENTS)
        .flat_map(|i| (0..TUBE_SEGMENTS).map(move |j| (i, j)))
        .flat_map(|(i, j)| {
            let (a, b) = (index(i, j), index(i + 1, j));
            let (c, d) = (index(i, j + 1), index(i + 1, j + 1));
            [[a, c, b], [b, c, d]]
        })
        .collect();
    TriangleMesh::new(vertices, triangles).expect("torus indices are in range")
}

fn bench_slice(criterion: &mut Criterion) {
    let mesh = standing_torus();
    let mm = |value| Coord::from_mm(value).expect("in range");
    let layers = fixed_layers(mm(110.0), mm(0.2), mm(0.2)).expect("valid heights");
    // Creality's default resolution.
    let resolution = mm(0.012);
    // Timing a slice that silently produced nothing would be meaningless.
    let loops = slice_mesh(&mesh, &layers, resolution).expect("in range");
    assert!(mesh.edge_report().is_watertight());
    assert!(loops.iter().skip(1).all(|layer| !layer.is_empty()));
    let object = ModelObject::from_mesh("torus", mesh.clone());
    let adaptive = AdaptiveLayerSettings {
        first_layer_height: mm(0.2),
        min_height: mm(0.08),
        max_height: mm(0.32),
        max_cusp_mm: 0.05,
    };
    let regions = slice_object(&object, &layers, resolution).expect("in range");
    let shells = ShellSettings {
        top_layers: 4,
        top_thickness: mm(0.8),
        bottom_layers: 4,
        bottom_thickness: mm(0.0),
    };
    // The same torus with a modifier over its right half.
    let mut with_modifier = object.clone();
    let mut modifier = ObjectPart {
        name: "modifier".into(),
        kind: PartKind::Modifier,
        mesh: standing_torus(),
        ..ObjectPart::default()
    };
    modifier
        .mesh
        .apply_transform(&layerforge_core::glam::Affine3A::from_translation(
            Vec3::X * 55.0,
        ));
    modifier
        .settings
        .insert("top_shell_layers", SettingValue::Single("6".into()));
    with_modifier.parts.push(modifier);
    let thick_top = ShellSettings {
        top_layers: 6,
        ..shells
    };

    let mut group = criterion.benchmark_group("slice_1m_triangles");
    group.sample_size(10);
    group.bench_function("slice_mesh_550_layers", |bencher| {
        bencher.iter(|| slice_mesh(black_box(&mesh), &layers, resolution));
    });
    group.bench_function("union_550_layers", |bencher| {
        bencher.iter(|| union_each(black_box(&loops)));
    });
    group.bench_function("slice_object_550_layers", |bencher| {
        bencher.iter(|| slice_object(black_box(&object), &layers, resolution));
    });
    group.bench_function("classify_550_layers", |bencher| {
        bencher.iter(|| classify_layers(&layers, black_box(&regions), &shells, 45.0));
    });
    group.bench_function("regions_with_modifier_550_layers", |bencher| {
        bencher.iter(|| {
            let sliced = slice_object_regions(black_box(&with_modifier), &layers, resolution)
                .expect("in range");
            let region_shells: Vec<ShellSettings> = sliced
                .regions()
                .iter()
                .map(|parts| if parts.is_empty() { shells } else { thick_top })
                .collect();
            classify_regions(&layers, &sliced, &region_shells, 45.0)
        });
    });
    group.bench_function("adaptive_layers", |bencher| {
        bencher.iter(|| adaptive_layers(black_box(&mesh), &adaptive));
    });
    group.finish();
}

criterion_group!(benches, bench_slice);
criterion_main!(benches);
