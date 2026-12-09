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
- [x] Phase 1: face adjacency map, 3MF import/export, OBJ import, split into parts
- [ ] Phase 1: Creality Print 3MF project metadata (needs a 3MF saved by Creality Print itself;
      a CAD-exported 3MF has no project data)
- [x] Phase 1: mesh repair (self-intersections handled at slice time), plane cut
- [x] Phase 1: STEP import (truck; assembly placements not applied yet)
