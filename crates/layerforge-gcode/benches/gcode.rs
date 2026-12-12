//! Planning and writing 300 layers of 25 square islands, each with three
//! walls and 40 infill lines: about 1,800 lines a layer, also with every
//! island's walls half over unsupported area; and drawing a thumbnail of
//! an 80,000-triangle surface. Writing is also timed with a filament
//! change on every layer.

use std::hint::black_box;
use std::io::sink;

use criterion::measurement::WallTime;
use criterion::{BatchSize, BenchmarkGroup, Criterion, criterion_group, criterion_main};
use layerforge_core::glam::Vec3;
use layerforge_core::{Coord, ExPolygon, Point2, Polygon, TriangleMesh};
use layerforge_gcode::{
    DetourLimit, Feature, Filament, FlushInto, FlushVolumes, GcodeSettings, LayerContent,
    ObjectLayer, OverhangBand, Piece, PlannedLayer, PrimeTower, Purges, RetractionSettings,
    ThumbnailFormat, WallOrder, order_pieces, plan_layer, read_toolpaths, render_thumbnail,
    write_gcode,
};
use layerforge_path::{ExtrusionPath, Flow, InfillRole, WallLoop, Walls};
use rayon::prelude::*;

const LAYERS: usize = 300;

/// A wavy 200 by 200 grid surface: 80,000 triangles.
fn surface() -> TriangleMesh {
    const SIDE: u32 = 201;
    let vertices = (0..SIDE * SIDE)
        .map(|index| {
            // Grid indices are small, so they are exact as `f32`.
            #[expect(clippy::cast_precision_loss)]
            let (x, y) = ((index % SIDE) as f32 * 0.5, (index / SIDE) as f32 * 0.5);
            Vec3::new(x, y, 5.0 + 3.0 * (x * 0.2).sin() * (y * 0.15).cos())
        })
        .collect();
    let triangles = (0..SIDE - 1)
        .flat_map(|row| (0..SIDE - 1).map(move |column| row * SIDE + column))
        .flat_map(|corner| {
            [
                [corner, corner + 1, corner + SIDE],
                [corner + 1, corner + SIDE + 1, corner + SIDE],
            ]
        })
        .collect();
    TriangleMesh::new(vertices, triangles).expect("a valid grid")
}

fn mm(value: f64) -> Coord {
    Coord::from_mm(value).expect("in range")
}

fn at(x: f64, y: f64) -> Point2 {
    Point2::from_mm(x, y).expect("in range")
}

/// The walls and infill of a 5 by 5 grid of 8 mm squares, 12 mm apart.
fn islands(flow: Flow) -> (Walls, Vec<ExtrusionPath>) {
    let corners = (0..25).map(|index| {
        let (column, row) = (f64::from(index % 5), f64::from(index / 5));
        (column * 12.0, row * 12.0)
    });
    let mut walls = Walls::default();
    let mut infill = Vec::new();
    for (x0, y0) in corners {
        for depth in 0..3 {
            let inset = 0.2 + 0.4 * f64::from(depth);
            let (low, high) = (inset, 8.0 - inset);
            walls.loops.push(WallLoop {
                path: Polygon::new(vec![
                    at(x0 + low, y0 + low),
                    at(x0 + high, y0 + low),
                    at(x0 + high, y0 + high),
                    at(x0 + low, y0 + high),
                ]),
                depth: depth.try_into().expect("small"),
                flow,
                widths: Vec::new(),
            });
        }
        walls.infill_area.push(ExPolygon {
            contour: Polygon::new(vec![
                at(x0 + 1.2, y0 + 1.2),
                at(x0 + 6.8, y0 + 1.2),
                at(x0 + 6.8, y0 + 6.8),
                at(x0 + 1.2, y0 + 6.8),
            ]),
            holes: Vec::new(),
        });
        for line in 0..40 {
            let y = y0 + 1.3 + 0.135 * f64::from(line);
            infill.push(ExtrusionPath {
                points: vec![at(x0 + 1.3, y), at(x0 + 6.7, y)],
                flow,
                role: InfillRole::Sparse,
                flow_ratio: 1.0,
            });
        }
    }
    (walls, infill)
}

/// Unsupported area: a stripe down the right half of each column of
/// islands.
fn stripes() -> Vec<ExPolygon> {
    (0..5)
        .map(|column| {
            let x0 = 12.0 * f64::from(column) + 4.0;
            ExPolygon {
                contour: Polygon::new(vec![
                    at(x0, -1.0),
                    at(x0 + 6.0, -1.0),
                    at(x0 + 6.0, 60.0),
                    at(x0, 60.0),
                ]),
                holes: Vec::new(),
            }
        })
        .collect()
}

/// Writing the planned layers plainly, with arcs, avoiding walls, and in
/// two filaments.
fn bench_writes(group: &mut BenchmarkGroup<WallTime>, layers: &[PlannedLayer]) {
    group.bench_function("write_300_layers", |bencher| {
        bencher.iter(|| write_gcode(sink(), black_box(layers), &GcodeSettings::default()));
    });
    let arcs = GcodeSettings {
        arc_tolerance: Some(0.012),
        ..GcodeSettings::default()
    };
    group.bench_function("write_300_layers_with_arcs", |bencher| {
        bencher.iter(|| write_gcode(sink(), black_box(layers), &arcs));
    });
    let avoiding = GcodeSettings {
        avoid_crossing_walls: Some(DetourLimit::Unlimited),
        retraction: RetractionSettings {
            reduce_infill_retraction: true,
            ..RetractionSettings::default()
        },
        ..GcodeSettings::default()
    };
    group.bench_function("write_300_layers_avoiding_walls", |bencher| {
        bencher.iter(|| write_gcode(sink(), black_box(layers), &avoiding));
    });
    let two_filaments = in_two_filaments(layers);
    let changing = GcodeSettings {
        filaments: vec![Filament::PLA; 2],
        ..GcodeSettings::default()
    };
    group.bench_function("write_300_layers_two_filaments", |bencher| {
        bencher.iter(|| write_gcode(sink(), black_box(&two_filaments), &changing));
    });
    let tower = PrimeTower {
        corner: Point2::from_mm(150.0, 150.0).expect("in range"),
        width: mm(40.0),
        line_width: mm(0.45),
        brim_width: mm(3.0),
    };
    let flush = FlushVolumes::Uniform(140.0);
    group.bench_function("prime_tower_300_layers", |bencher| {
        // The copy each run works on is made outside the timing.
        bencher.iter_batched(
            || two_filaments.clone(),
            |mut layers| {
                let purges = Purges::new(&layers, &flush);
                let depth = tower.depth(&layers, &purges).expect("changes");
                tower.add_to(black_box(&mut layers), depth, &purges);
                layers
            },
            BatchSize::LargeInput,
        );
    });
    // Every infill line may take purges.
    let mut flushable = two_filaments.clone();
    for line in flushable.iter_mut().flat_map(|layer| &mut layer.extrusions) {
        line.flushable = line.feature == Feature::Sparse;
    }
    group.bench_function("purge_into_infill_300_layers", |bencher| {
        bencher.iter_batched(
            || flushable.clone(),
            |mut layers| {
                let mut purges = Purges::new(&layers, &flush);
                purges.absorb(black_box(&mut layers));
                (layers, purges)
            },
            BatchSize::LargeInput,
        );
    });
}

/// The layers with the second half of each in another filament: a
/// change a layer.
fn in_two_filaments(layers: &[PlannedLayer]) -> Vec<PlannedLayer> {
    let mut changed = layers.to_vec();
    for layer in &mut changed {
        let half = layer.extrusions.len() / 2;
        for line in &mut layer.extrusions[half..] {
            line.filament = 1;
        }
    }
    changed
}

fn bench_gcode(criterion: &mut Criterion) {
    let flow = Flow::new(mm(0.4), mm(0.2)).expect("valid");
    let (walls, infill) = islands(flow);
    let object = ObjectLayer {
        walls: &walls,
        infill: &infill,
        support: &[],
        height: mm(0.2),
        wall_order: WallOrder::InnerFirst,
        scarf: None,
        overhangs: &[],
        filament: 0,
        flush_into: FlushInto::default(),
    };
    let content = LayerContent {
        adhesion: Vec::new(),
        objects: vec![object],
    };
    let bands = [OverhangBand {
        share: 0.5,
        area: stripes(),
    }];
    let overhanging = LayerContent {
        adhesion: Vec::new(),
        objects: vec![ObjectLayer {
            overhangs: &bands,
            ..object
        }],
    };
    let plan_all = |content: &LayerContent| -> Vec<PlannedLayer> {
        (0..LAYERS)
            .into_par_iter()
            .map(|index| {
                #[allow(clippy::cast_precision_loss)]
                let z = mm(0.2 * (index + 1) as f64);
                PlannedLayer {
                    z,
                    height: mm(0.2),
                    extrusions: plan_layer(black_box(content), Point2::default(), 0),
                    outer_walls: content.outer_walls(),
                    infill_areas: content.infill_areas(),
                }
            })
            .collect()
    };
    let plan = || plan_all(&content);
    let layers = plan();
    let dots: Vec<Piece> = infill
        .iter()
        .map(|path| Piece {
            start: path.points[0],
            end: path.points[1],
            reversible: true,
        })
        .collect();
    let mut group = criterion.benchmark_group("gcode");
    group.sample_size(10);
    group.bench_function("order_1000_lines", |bencher| {
        bencher.iter(|| order_pieces(black_box(&dots), Point2::default()));
    });
    group.bench_function("plan_300_layers", |bencher| bencher.iter(plan));
    group.bench_function("plan_300_layers_with_overhangs", |bencher| {
        bencher.iter(|| plan_all(&overhanging));
    });
    bench_writes(&mut group, &layers);
    let mut written = Vec::new();
    write_gcode(&mut written, &layers, &GcodeSettings::default()).expect("writes to memory");
    let text = String::from_utf8(written).expect("G-code is text");
    group.bench_function("read_back_300_layers", |bencher| {
        bencher.iter(|| read_toolpaths(black_box(&text), 1.75));
    });
    let mesh = surface();
    group.bench_function("thumbnail_300px_80k_triangles", |bencher| {
        bencher.iter(|| {
            render_thumbnail(
                black_box(&[&mesh]),
                300,
                300,
                [0, 174, 66],
                ThumbnailFormat::Png,
            )
        });
    });
    group.finish();
}

criterion_group!(benches, bench_gcode);
criterion_main!(benches);
