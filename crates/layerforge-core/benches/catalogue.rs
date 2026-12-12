//! Benchmarks for the settings catalogue: the search the settings panel runs
//! on every keystroke, and filling in defaults before every slice.

use std::hint::black_box;

use criterion::{Criterion, criterion_group, criterion_main};
use layerforge_core::Settings;
use layerforge_core::catalogue::{CATALOGUE, with_defaults};

fn bench_catalogue(criterion: &mut Criterion) {
    criterion.bench_function("search_catalogue_two_words", |bencher| {
        bencher.iter(|| {
            CATALOGUE
                .iter()
                .filter(|setting| setting.matches(black_box("infill speed")))
                .count()
        });
    });
    let settings = Settings::default();
    criterion.bench_function("fill_all_defaults", |bencher| {
        bencher.iter(|| with_defaults(black_box(&settings)));
    });
}

criterion_group!(benches, bench_catalogue);
criterion_main!(benches);
