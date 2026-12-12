//! Wall generation, seam placement, infill and supports over 550 layers of
//! a wavy ring of 2,000 points per outline, layers in parallel.

use std::f64::consts::TAU;
use std::hint::black_box;

use criterion::measurement::WallTime;
use criterion::{BatchSize, BenchmarkGroup, Criterion, criterion_group, criterion_main};
use layerforge_core::{Coord, ExPolygon, LayerSurfaces, Point2, Polygon, fixed_layers, union};
use layerforge_path::{
    BridgeFill, BrimSettings, BrimType, Flow, FuzzyNoise, FuzzySkinSettings, FuzzyWalls,
    InfillPattern, InfillSettings, IroningSettings, RaftSettings, SeamPosition, SeamSettings,
    SupportFill, SupportSettings, SupportStyle, SupportVolumes, SurfaceFill, ThinSettings,
    TreeSettings, WallGenerator, WallSettings, Walls, apply_fuzzy_skin, generate_layer_infill,
    generate_layer_walls, generate_raft, generate_supports, generate_walls, place_layer_seams,
    plate_brims, skirt_loops,
};

const LAYERS: usize = 550;
const POINTS: usize = 2000;

/// A ring of radius 30 to 40 mm whose edges wave with the layer index.
fn wavy_ring(layer: usize) -> Vec<ExPolygon> {
    ring(layer, 40.0)
}

/// A ring from radius 30 mm to `outer` whose edges wave with the layer
/// index.
fn ring(layer: usize, outer: f64) -> Vec<ExPolygon> {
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
    union(&[circle(outer, false), circle(30.0, true)])
}

fn bench_paths(criterion: &mut Criterion) {
    let layers: Vec<Vec<ExPolygon>> = (0..LAYERS).map(wavy_ring).collect();
    let mm = |value| Coord::from_mm(value).expect("in range");
    let settings = WallSettings {
        generator: WallGenerator::Classic,
        loops: 3,
        outer: Flow::new(mm(0.42), mm(0.2)).expect("valid"),
        inner: Flow::new(mm(0.45), mm(0.2)).expect("valid"),
        thin: ThinSettings::default(),
    };
    // Timing walls that silently came out empty would be meaningless.
    assert_eq!(generate_walls(&layers[0], &settings).loops.len(), 6);

    let mut group = criterion.benchmark_group("paths");
    group.sample_size(10);
    let per_layer = vec![settings; LAYERS];
    group.bench_function("three_walls_550_layers", |bencher| {
        bencher.iter(|| generate_layer_walls(black_box(&layers), &per_layer));
    });
    // The same walls, also looking for thin parts and gaps to fill.
    let thin = WallSettings {
        thin: ThinSettings {
            thin_walls: true,
            gap_fill: true,
            min_width: mm(0.1),
            min_gap_length: Coord::default(),
        },
        ..settings
    };
    let per_layer_thin = vec![thin; LAYERS];
    group.bench_function("three_walls_thin_and_gap_fill_550_layers", |bencher| {
        bencher.iter(|| generate_layer_walls(black_box(&layers), &per_layer_thin));
    });
    // The same walls laid out by Arachne.
    let arachne = WallSettings {
        generator: WallGenerator::Arachne,
        ..thin
    };
    assert_eq!(generate_walls(&layers[0], &arachne).loops.len(), 6);
    let per_layer_arachne = vec![arachne; LAYERS];
    group.bench_function("three_arachne_walls_550_layers", |bencher| {
        bencher.iter(|| generate_layer_walls(black_box(&layers), &per_layer_arachne));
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
    // Fuzzy skin on every wall, the smooth noise being the costlier.
    let heights: Vec<Coord> = (1..=LAYERS)
        .map(|layer| Coord::from_units(200_000 * i64::try_from(layer).expect("few layers")))
        .collect();
    for (name, noise) in [
        ("fuzzy_skin_classic_550_layers", FuzzyNoise::Classic),
        ("fuzzy_skin_perlin_550_layers", FuzzyNoise::Perlin),
    ] {
        let fuzzy = FuzzySkinSettings {
            walls: FuzzyWalls::All,
            noise,
            ..FuzzySkinSettings::default()
        };
        group.bench_function(name, |bencher| {
            bencher.iter_batched_ref(
                || walls.clone(),
                |walls| apply_fuzzy_skin(walls, &heights, black_box(&fuzzy)),
                BatchSize::LargeInput,
            );
        });
    }
    bench_infill(&mut group, &layers, &walls, settings.inner);
    bench_supports(&mut group, settings.inner);
    bench_adhesion(&mut group, &layers[0], settings.outer);
    group.finish();
}

/// Infill inside the walls of every layer.
fn bench_infill(
    group: &mut BenchmarkGroup<'_, WallTime>,
    layers: &[Vec<ExPolygon>],
    walls: &[Walls],
    flow: Flow,
) {
    let mm = |value| Coord::from_mm(value).expect("in range");
    // Infill inside the walls: sparse on every layer, then solid on every
    // layer as the worst case.
    let lines = |pattern, density| InfillSettings {
        pattern,
        density,
        angle_deg: 45.0,
        alternate: true,
        flow,
        wall_overlap: 0.25,
    };
    let heights = fixed_layers(mm(110.0), mm(0.2), mm(0.2)).expect("valid");
    assert_eq!(heights.len(), LAYERS);
    // Solid every `n`th layer: `Some(1)` is solid throughout, and
    // `Some(50)` gives the patterns that hold up solid surfaces something
    // to hold up.
    for (name, sparse_pattern, solid_every) in [
        ("sparse_grid_infill_550_layers", InfillPattern::Grid, None),
        (
            "sparse_zig_zag_infill_550_layers",
            InfillPattern::ZigZag,
            None,
        ),
        (
            "sparse_gyroid_infill_550_layers",
            InfillPattern::Gyroid,
            None,
        ),
        (
            "sparse_honeycomb_infill_550_layers",
            InfillPattern::Honeycomb,
            None,
        ),
        ("sparse_cubic_infill_550_layers", InfillPattern::Cubic, None),
        (
            "sparse_adaptive_cubic_infill_550_layers",
            InfillPattern::AdaptiveCubic,
            Some(50),
        ),
        (
            "sparse_support_cubic_infill_550_layers",
            InfillPattern::SupportCubic,
            Some(50),
        ),
        (
            "sparse_lightning_infill_550_layers",
            InfillPattern::Lightning,
            Some(50),
        ),
        (
            "sparse_tri_hexagon_infill_550_layers",
            InfillPattern::TriHexagon,
            None,
        ),
        (
            "sparse_hilbert_curve_infill_550_layers",
            InfillPattern::HilbertCurve,
            None,
        ),
        (
            "sparse_archimedean_chords_infill_550_layers",
            InfillPattern::ArchimedeanChords,
            None,
        ),
        (
            "sparse_3d_honeycomb_infill_550_layers",
            InfillPattern::Honeycomb3d,
            None,
        ),
        ("solid_infill_550_layers", InfillPattern::Grid, Some(1)),
    ] {
        let fill = SurfaceFill {
            sparse: lines(sparse_pattern, 0.15),
            internal_solid: lines(InfillPattern::Monotonic, 1.0),
            bridge: BridgeFill::like(lines(InfillPattern::Monotonic, 1.0)),
            bottom: lines(InfillPattern::Monotonic, 1.0),
            top: lines(InfillPattern::Monotonic, 1.0),
            ironing: IroningSettings::default(),
        };
        let fills = vec![vec![fill]; LAYERS];
        let surfaces: Vec<Vec<LayerSurfaces>> = layers
            .iter()
            .enumerate()
            .map(|(index, area)| {
                let mut surfaces = LayerSurfaces::default();
                if solid_every.is_some_and(|every| index % every == every - 1) {
                    surfaces.internal_solid.clone_from(area);
                } else {
                    surfaces.sparse.clone_from(area);
                }
                vec![surfaces]
            })
            .collect();
        // Timing infill that silently came out empty would be meaningless.
        assert_ne!(
            generate_layer_infill(walls, &surfaces, &fills, &heights)[0],
            []
        );
        group.bench_function(name, |bencher| {
            bencher.iter(|| generate_layer_infill(black_box(walls), &surfaces, &fills, &heights));
        });
    }
}

/// Supports under a flange: the ring's lower half reaches 35 mm out, its
/// upper half 40 mm, so columns stand under the flange from the bed.
fn bench_supports(group: &mut BenchmarkGroup<'_, WallTime>, flow: Flow) {
    let mm = |value| Coord::from_mm(value).expect("in range");
    let outline: Vec<Vec<ExPolygon>> = (0..LAYERS)
        .map(|layer| ring(layer, if layer < LAYERS / 2 { 35.0 } else { 40.0 }))
        .collect();
    let layers = fixed_layers(mm(110.0), mm(0.2), mm(0.2)).expect("valid");
    let flows = vec![flow; LAYERS];
    let settings = SupportSettings::default();
    let volumes = SupportVolumes::default();
    // Timing supports that silently came out empty would be meaningless.
    assert_ne!(
        generate_supports(&layers, &outline, &settings, &flows, &volumes).expect("valid")[0].paths,
        []
    );
    group.bench_function("normal_supports_550_layers", |bencher| {
        bencher
            .iter(|| generate_supports(&layers, black_box(&outline), &settings, &flows, &volumes));
    });
    let tree = SupportSettings {
        style: SupportStyle::Tree(TreeSettings::default()),
        ..settings
    };
    assert_ne!(
        generate_supports(&layers, &outline, &tree, &flows, &volumes).expect("valid")[0].paths,
        []
    );
    group.bench_function("tree_supports_550_layers", |bencher| {
        bencher.iter(|| generate_supports(&layers, black_box(&outline), &tree, &flows, &volumes));
    });
}

/// A twelve-pointed star 40 mm across its points, each edge cut into
/// short pieces: 2,400 points in all.
fn star() -> Vec<ExPolygon> {
    #[allow(clippy::cast_precision_loss)]
    let corner = |index: usize| {
        let angle = TAU * index as f64 / 24.0;
        let radius = if index % 2 == 0 { 40.0 } else { 25.0 };
        (100.0 + radius * angle.cos(), 100.0 + radius * angle.sin())
    };
    let points = (0..24).flat_map(|index| {
        let ((x0, y0), (x1, y1)) = (corner(index), corner(index + 1));
        (0..100).map(move |step| {
            let along = f64::from(step) / 100.0;
            Point2::from_mm(x0 + (x1 - x0) * along, y0 + (y1 - y0) * along).expect("in range")
        })
    });
    union(&[Polygon::new(points.collect())])
}

/// Brims round the first layer and ears on a star, a three-loop skirt and
/// a four-layer raft.
fn bench_adhesion(group: &mut BenchmarkGroup<'_, WallTime>, first: &[ExPolygon], flow: Flow) {
    for (name, kind, footprint) in [
        (
            "outer_and_inner_brim",
            BrimType::OuterAndInner,
            first.to_vec(),
        ),
        ("brim_ears", BrimType::Ears, star()),
    ] {
        let footprints = [footprint];
        let settings = [BrimSettings {
            kind,
            ..BrimSettings::default()
        }];
        assert_ne!(plate_brims(&footprints, &settings, &[flow])[0].loops, []);
        group.bench_function(name, |bencher| {
            bencher.iter(|| plate_brims(black_box(&footprints), &settings, &[flow]));
        });
    }
    let distance = Coord::from_units(2_000_000);
    group.bench_function("three_loop_skirt", |bencher| {
        bencher.iter(|| skirt_loops(black_box(first), 3, distance, flow));
    });
    let support = SupportSettings::default();
    let raft = RaftSettings {
        expansion: Coord::from_units(1_500_000),
        first_layer_expansion: Coord::from_units(2_000_000),
        first_layer_density: 0.9,
        interface_layers: 2,
        base: SupportFill {
            alternate: true,
            ..support.base
        },
        interface: support.interface,
    };
    let flows = [flow; 4];
    assert_ne!(generate_raft(first, &raft, &flows)[0].paths, []);
    group.bench_function("four_layer_raft", |bencher| {
        bencher.iter(|| generate_raft(black_box(first), &raft, &flows));
    });
}

criterion_group!(benches, bench_paths);
criterion_main!(benches);
