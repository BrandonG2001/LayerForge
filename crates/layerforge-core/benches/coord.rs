//! Benchmarks for millimetre-to-coordinate conversion, the first step of
//! every mesh load.

use std::hint::black_box;

use criterion::{Criterion, Throughput, criterion_group, criterion_main};
use layerforge_core::Point2;

/// Number of vertices in the benchmark mesh, matching a 1M-triangle model.
const VERTEX_COUNT: usize = 500_000;

fn bench_point_from_mm(criterion: &mut Criterion) {
    // Deterministic vertices spread over a 256 mm build plate.
    #[allow(clippy::cast_precision_loss)]
    let vertices: Vec<(f64, f64)> = (0..VERTEX_COUNT)
        .map(|index| {
            let t = index as f64;
            ((t * 0.731) % 256.0, (t * 0.377) % 256.0)
        })
        .collect();

    let mut group = criterion.benchmark_group("point_from_mm");
    group.throughput(Throughput::Elements(VERTEX_COUNT as u64));
    group.bench_function("500k_vertices", |bencher| {
        bencher.iter(|| {
            // `black_box` stops the optimizer from deleting work whose result
            // is never used.
            black_box(&vertices)
                .iter()
                .map(|&(x_mm, y_mm)| Point2::from_mm(x_mm, y_mm))
                .collect::<Result<Vec<_>, _>>()
        });
    });
    group.finish();
}

criterion_group!(benches, bench_point_from_mm);
criterion_main!(benches);
