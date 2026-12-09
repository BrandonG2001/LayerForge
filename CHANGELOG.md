# Changelog

All notable changes to this project are documented here. The format follows
[Keep a Changelog](https://keepachangelog.com/en/1.1.0/), and versions follow
[Semantic Versioning](https://semver.org/spec/v2.0.0.html).

## [Unreleased]

### Added

- STEP import (`.step`, `.stp`) through the pure-Rust `truck` kernel: shells
  are tessellated in parallel to within 0.01 mm, and metric, inch and foot
  units are converted to millimetres. Assembly placements are not applied
  yet. It sits behind the default `step` feature of `layerforge-io`.
- Mesh repair (`TriangleMesh::repair`): removes degenerate and duplicate
  triangles, makes winding consistent, fills holes (ear clipping, including
  non-planar and nested rims), and turns inside-out shells right way out.
  Self-intersections are left for the slicer, which unions layer outlines.
- Plane cut (`TriangleMesh::cut_by_plane`): splits a mesh into two closed
  halves with capped cut faces, including caps with holes.
- `write_model` saves a model as 3MF (objects kept) or STL (objects merged).
- `layerforge repair <in> <out>` and `layerforge cut <in> --height <mm> <out>`.
- Benchmarks for repair and plane cut.
- 3MF import (core spec plus Production-extension part references, units,
  nested components and transforms; vertex and triangle lists parse in
  parallel) and 3MF export.
- OBJ import (polygons fan-triangulated, relative indices, `v/vt/vn` forms).
- `Model` and `ModelObject` types: `read_model` now returns every object in a
  file; `layerforge info` reports each object and counts separate shells.
- `TriangleMesh::face_adjacency`, `split_into_parts` and `append`.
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

### Changed

- `IoError::Write` is now `IoError::Io` and covers reads too.
- `TriangleMesh::new` rejects meshes with more than `u32::MAX` corners.
- Repository files use LF line endings on every platform (`.gitattributes`).
