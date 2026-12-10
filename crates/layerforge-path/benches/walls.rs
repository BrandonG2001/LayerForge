//! Wall generation over 550 layers of a wavy ring of 2,000 points per
//! outline, layers in parallel.

use std::f64::consts::TAU;
use std::hint::black_box;

use criterion::{Criterion, criterion_group, criterion_main};
use layerforge_core::{Coord, ExPolygon, Point2, Polygon, union};
use layerforge_path::{Flow, WallSettings, generate_layer_walls, generate_walls};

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

fn bench_walls(criterion: &mut Criterion) {
    let layers: Vec<Vec<ExPolygon>> = (0..LAYERS).map(wavy_ring).collect();
    let mm = |value| Coord::from_mm(value).expect("in range");
    let settings = WallSettings {
        loops: 3,
        outer: Flow::new(mm(0.42), mm(0.2)).expect("valid"),
        inner: Flow::new(mm(0.45), mm(0.2)).expect("valid"),
    };
    // Timing walls that silently came out empty would be meaningless.
    assert_eq!(generate_walls(&layers[0], &settings).loops.len(), 6);

    let mut group = criterion.benchmark_group("walls");
    group.sample_size(10);
    group.bench_function("three_walls_550_layers", |bencher| {
        let per_layer = vec![settings; LAYERS];
        bencher.iter(|| generate_layer_walls(black_box(&layers), &per_layer));
    });
    group.finish();
}

criterion_group!(benches, bench_walls);
criterion_main!(benches);
