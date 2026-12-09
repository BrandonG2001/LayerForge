# LayerForge: notes for Claude

Rust slicer with features modelled on Creality Print. The roadmap and phase checklist live in a
shared doc: https://claude.ai/artifact/NhPAKYkzruEU42a7NVySnt. Tick items there as they land.

## Rules specific to this repo

- Clean room: never read, port or paraphrase code from Creality Print, OrcaSlicer, Bambu Studio
  or PrusaSlicer (all AGPL/GPL). Work from papers, specs and observed file formats.
- Geometry uses `layerforge_core::Coord` (i64 nanometres), never `f64`, once data leaves the
  file loaders.
- Library crates use `thiserror`; binaries may use `anyhow`.
- `unsafe_code` is forbidden workspace-wide; clippy pedantic is on.
- Before committing: `cargo fmt --all`, `cargo clippy --workspace --all-targets -- -D warnings`,
  `cargo test --workspace`, update `CHANGELOG.md`.

## Next steps

- [x] Phase 0: workspace, licences, README, CHANGELOG, icon, CI, benchmark harness
- [x] Phase 0: CI green on Windows x86-64, Linux x86-64, Linux ARM64
- [x] Phase 1: core math types (glam + Coord), indexed triangle mesh, STL import, transforms
- [ ] Phase 1: face adjacency map (needed by repair), 3MF import/export, OBJ import
- [ ] Phase 1: mesh repair, cut and split, STEP import (evaluate libraries first)
