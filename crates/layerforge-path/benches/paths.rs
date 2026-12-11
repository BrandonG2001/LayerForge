//! Wall generation, seam placement and infill over 550 layers of a wavy
//! ring of 2,000 points per outline, layers in parallel.

use std::f64::consts::TAU;
use std::hint::black_box;

use criterion::{BatchSize, Criterion, criterion_group, criterion_main};
use layerforge_core::{Coord, ExPolygon, LayerSurfaces, Point2, Polygon, fixed_layers, union};
use layerforge_path::{
    Flow, InfillPattern, InfillSettings, IroningSettings, SeamPosition, SeamSettings, SurfaceFill,
    WallSettings, generate_layer_infill, generate_layer_walls, generate_walls, place_layer_seams,
};

const LAYERS: usize = 550;
const POINTS: usize = 2000;

/// A ring of radius 30 to 40 mm whose edges wave with the layer index.
fn wavy_ring(layer: usize) -> Vec<ExPolygon> {
    #[allow(clippy::cast_precision_loss)]
    let circle = |radius: f64, clockwise: bool| {
        let points = (0..POINTS).map(|index| {
            let angle = TAU * index as f64 / POINTS as f64;
            let wave = radius + 0.5 * (12.0 * angle + layer as f64 * 0.05).sin();
            Point2::from_mm(100.0 + wave * angle.cos(), 100.0 + wave * angle.sin())
                .expect("in range")
        });
        let mut points: Vec<Point2> = points.collect();
        if clockwise {
            points.reverse();
        }
        Polygon::new(points)
    };
    union(&[circle(40.0, false), circle(30.0, true)])
}

fn bench_paths(criterion: &mut Criterion) {
    let layers: Vec<Vec<ExPolygon>> = (0..LAYERS).map(wavy_ring).collect();
    let mm = |value| Coord::from_mm(value).expect("in range");
    let settings = WallSettings {
        loops: 3,
        outer: Flow::new(mm(0.42), mm(0.2)).expect("valid"),
        inner: Flow::new(mm(0.45), mm(0.2)).expect("valid"),
    };
    // Timing walls that silently came out empty would be meaningless.
    assert_eq!(generate_walls(&layers[0], &settings).loops.len(), 6);

    let mut group = criterion.benchmark_group("paths");
    group.sample_size(10);
    let per_layer = vec![settings; LAYERS];
    group.bench_function("three_walls_550_layers", |bencher| {
        bencher.iter(|| generate_layer_walls(black_box(&layers), &per_layer));
    });
    let walls = generate_layer_walls(&layers, &per_layer);
    for (name, position) in [
        ("aligned_seams_550_layers", SeamPosition::Aligned),
        ("rear_seams_550_layers", SeamPosition::Rear),
    ] {
        let seams = SeamSettings {
            position,
            staggered_inner: true,
        };
        group.bench_function(name, |bencher| {
            bencher.iter_batched_ref(
                || walls.clone(),
                |walls| place_layer_seams(walls, black_box(&seams)),
                BatchSize::LargeInput,
            );
        });
    }
    // Infill inside the walls: sparse on every layer, then solid on every
    // layer as the worst case.
    let lines = |pattern, density| InfillSettings {
        pattern,
        density,
        angle_deg: 45.0,
        alternate: true,
        flow: settings.inner,
        wall_overlap: 0.25,
    };
    let heights = fixed_layers(mm(110.0), mm(0.2), mm(0.2)).expect("valid");
    assert_eq!(heights.len(), LAYERS);
    for (name, sparse_pattern, solid) in [
        ("sparse_grid_infill_550_layers", InfillPattern::Grid, false),
        (
            "sparse_zig_zag_infill_550_layers",
            InfillPattern::ZigZag,
            false,
        ),
        (
            "sparse_gyroid_infill_550_layers",
            InfillPattern::Gyroid,
            false,
        ),
        (
            "sparse_honeycomb_infill_550_layers",
            InfillPattern::Honeycomb,
            false,
        ),
        (
            "sparse_cubic_infill_550_layers",
            InfillPattern::Cubic,
            false,
        ),
        ("solid_infill_550_layers", InfillPattern::Grid, true),
    ] {
        let fill = SurfaceFill {
            sparse: lines(sparse_pattern, 0.15),
            internal_solid: lines(InfillPattern::Monotonic, 1.0),
            bottom: lines(InfillPattern::Monotonic, 1.0),
            top: lines(InfillPattern::Monotonic, 1.0),
            ironing: IroningSettings::default(),
        };
        let fills = vec![vec![fill]; LAYERS];
        let surfaces: Vec<Vec<LayerSurfaces>> = layers
            .iter()
            .map(|area| {
                let mut surfaces = LayerSurfaces::default();
                if solid {
                    surfaces.internal_solid.clone_from(area);
                } else {
                    surfaces.sparse.clone_from(area);
                }
                vec![surfaces]
            })
            .collect();
        // Timing infill that silently came out empty would be meaningless.
        assert_ne!(
            generate_layer_infill(&walls, &surfaces, &fills, &heights)[0],
            []
        );
        group.bench_function(name, |bencher| {
            bencher.iter(|| generate_layer_infill(black_box(&walls), &surfaces, &fills, &heights));
        });
    }
    group.finish();
}

criterion_group!(benches, bench_paths);
criterion_main!(benches);
