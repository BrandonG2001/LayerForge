# Changelog

All notable changes to this project are documented here. The format follows
[Keep a Changelog](https://keepachangelog.com/en/1.1.0/), and versions follow
[Semantic Versioning](https://semver.org/spec/v2.0.0.html).

## [Unreleased]

### Added

- `layerforge-io` crate: ASCII and binary STL import (parallel binary decode),
  binary STL export, and `read_model` dispatch by file extension.
- `TriangleMesh` in `layerforge-core`: vertex welding from triangle soups,
  bounding box, volume, edge checks (open, non-manifold, flipped edges),
  affine transforms with winding correction for mirrors, place-on-bed and
  lay-flat.
- `layerforge info <file>` prints triangle and vertex counts, size, volume
  and mesh health.
- Benchmarks for loading and checking a 1M-triangle model.
- Cargo workspace with `layerforge-core` and `layerforge-cli` crates.
- `Coord` and `Point2` fixed-point (nanometre) coordinate types with
  checked millimetre conversion.
- `layerforge` executable with `--version` and `--help`.
- Application icon embedded in the Windows executable; Linux desktop entry.
- Criterion benchmark for millimetre-to-coordinate conversion.
- CI for formatting, clippy, tests, docs and benchmark builds on Windows
  x86-64, Linux x86-64 and Linux ARM64.
- Dual MIT / Apache-2.0 licensing.
