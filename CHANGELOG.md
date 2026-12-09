# Changelog

All notable changes to this project are documented here. The format follows
[Keep a Changelog](https://keepachangelog.com/en/1.1.0/), and versions follow
[Semantic Versioning](https://semver.org/spec/v2.0.0.html).

## [Unreleased]

### Added

- Cargo workspace with `layerforge-core` and `layerforge-cli` crates.
- `Coord` and `Point2` fixed-point (nanometre) coordinate types with
  checked millimetre conversion.
- `layerforge` executable with `--version` and `--help`.
- Application icon embedded in the Windows executable; Linux desktop entry.
- Criterion benchmark for millimetre-to-coordinate conversion.
- CI for formatting, clippy, tests, docs and benchmark builds on Windows
  x86-64, Linux x86-64 and Linux ARM64.
- Dual MIT / Apache-2.0 licensing.
