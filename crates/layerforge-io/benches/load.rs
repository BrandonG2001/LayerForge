//! Load-path benchmarks on a 1M-triangle model: STL and 3MF read and write,
//! the mesh checks run on every load, and repair and cut. Also STEP
//! tessellation of a small curved part.

use std::hint::black_box;
use std::io::Cursor;

use criterion::{BatchSize, Criterion, Throughput, criterion_group, criterion_main};
use layerforge_core::glam::Vec3;
use layerforge_core::{Model, ModelObject, TriangleMesh};
use layerforge_io::{parse_3mf, parse_stl, write_3mf, write_binary_stl};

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
    let model = Model {
        objects: vec![ModelObject {
            name: "grid".into(),
            mesh: mesh.clone(),
        }],
    };
    let mut three_mf = Cursor::new(Vec::new());
    write_3mf(&model, &mut three_mf).expect("writing to a Vec cannot fail");
    let three_mf = three_mf.into_inner();
    // Timing a parse that fails early would report a meaningless speed-up.
    let stl_mesh = parse_stl(&stl).expect("benchmark STL parses");
    let three_mf_model = parse_3mf(Cursor::new(three_mf.as_slice())).expect("benchmark 3MF parses");
    assert_eq!(stl_mesh.triangle_count(), mesh.triangle_count());
    assert_eq!(three_mf_model, model);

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
    group.bench_function("parse_3mf", |bencher| {
        bencher.iter(|| parse_3mf(Cursor::new(black_box(three_mf.as_slice()))));
    });
    group.bench_function("write_3mf", |bencher| {
        bencher.iter(|| {
            let mut out = Cursor::new(Vec::new());
            write_3mf(black_box(&model), &mut out).map(|()| out)
        });
    });
    group.bench_function("face_adjacency", |bencher| {
        bencher.iter(|| black_box(&mesh).face_adjacency());
    });
    group.bench_function("split_into_parts", |bencher| {
        bencher.iter(|| black_box(&mesh).split_into_parts());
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
    // The sheet's open rim is one 3000-edge hole, so this also times hole filling.
    group.bench_function("repair", |bencher| {
        bencher.iter_batched(
            || mesh.clone(),
            |mut copy| copy.repair(),
            BatchSize::LargeInput,
        );
    });
    group.bench_function("cut_by_plane", |bencher| {
        bencher.iter(|| black_box(&mesh).cut_by_plane(Vec3::new(0.0, 0.0, 1.0), Vec3::Z));
    });
    group.finish();
}

fn bench_step(criterion: &mut Criterion) {
    let block = include_bytes!("../tests/data/block.step");
    assert!(
        layerforge_io::parse_step(block).is_ok(),
        "benchmark STEP parses"
    );
    criterion.bench_function("parse_step_block", |bencher| {
        bencher.iter(|| layerforge_io::parse_step(black_box(block)));
    });
}

criterion_group!(benches, bench_load, bench_step);
criterion_main!(benches);
