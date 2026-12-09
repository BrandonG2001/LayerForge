//! Load-path benchmarks on a 1M-triangle model: binary STL parse and weld,
//! then the mesh checks run on every load.

use std::hint::black_box;

use criterion::{Criterion, Throughput, criterion_group, criterion_main};
use layerforge_core::TriangleMesh;
use layerforge_core::glam::Vec3;
use layerforge_io::{parse_stl, write_binary_stl};

/// Grid of 1000 x 500 quads = 1,000,000 triangles.
const COLUMNS: u32 = 1000;
const ROWS: u32 = 500;

/// A wavy height-field sheet with shared vertices, like a scanned surface.
fn grid_mesh() -> TriangleMesh {
    let vertices = (0..=ROWS)
        .flat_map(|row| (0..=COLUMNS).map(move |column| (row, column)))
        .map(|(row, column)| {
            #[allow(clippy::cast_precision_loss)]
            let (x, y) = (column as f32 * 0.2, row as f32 * 0.2);
            Vec3::new(x, y, (x * 0.3).sin() + (y * 0.2).cos())
        })
        .collect();
    let index = |row: u32, column: u32| row * (COLUMNS + 1) + column;
    let triangles = (0..ROWS)
        .flat_map(|row| (0..COLUMNS).map(move |column| (row, column)))
        .flat_map(|(row, column)| {
            let (a, b) = (index(row, column), index(row, column + 1));
            let (c, d) = (index(row + 1, column), index(row + 1, column + 1));
            [[a, b, d], [a, d, c]]
        })
        .collect();
    TriangleMesh::new(vertices, triangles).expect("grid indices are in range")
}

fn bench_load(criterion: &mut Criterion) {
    let mesh = grid_mesh();
    let mut stl = Vec::new();
    write_binary_stl(&mesh, &mut stl).expect("writing to a Vec cannot fail");
    let triangles = mesh.triangle_count() as u64;

    let mut group = criterion.benchmark_group("1m_triangles");
    group.sample_size(10);
    group.throughput(Throughput::Elements(triangles));
    group.bench_function("parse_binary_stl", |bencher| {
        bencher.iter(|| parse_stl(black_box(&stl)));
    });
    group.bench_function("write_binary_stl", |bencher| {
        bencher.iter(|| {
            let mut out = Vec::new();
            write_binary_stl(black_box(&mesh), &mut out).map(|()| out)
        });
    });
    group.bench_function("volume", |bencher| {
        bencher.iter(|| black_box(&mesh).volume());
    });
    group.bench_function("bounding_box", |bencher| {
        bencher.iter(|| black_box(&mesh).bounding_box());
    });
    group.bench_function("edge_report", |bencher| {
        bencher.iter(|| black_box(&mesh).edge_report());
    });
    group.finish();
}

criterion_group!(benches, bench_load);
criterion_main!(benches);
