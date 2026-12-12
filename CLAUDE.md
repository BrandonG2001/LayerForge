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
- [x] Phase 1: Creality Print 3MF project metadata (names, part types, overrides, plates,
      project settings; read and write)
- [x] Phase 1: mesh repair (self-intersections handled at slice time), plane cut
- [x] Phase 1: STEP import (truck; assembly placements not applied yet)
- [x] Phase 2: clipping library chosen (clipper2-rust), ExPolygon, fixed and adaptive layers,
      parallel slicing into regions, negative volumes, `slice` command with SVG preview
- [x] Phase 2: offsetting, region detection (top, bottom, internal, bridges, overhangs)
- [x] Phase 2: modifier meshes and per-region setting overrides
- [x] Phase 3: classic perimeters and Arachne variable-width perimeters
- [x] Phase 3: seam placement (aligned, nearest, rear, random) and scarf seams
- [x] Phase 3: infill patterns (rectilinear, grid, monotonic, zig-zag, gyroid,
      concentric, honeycomb, cubic, adaptive and support cubic, lightning)
- [x] Phase 3: top and bottom solid infill, ironing
- [x] Phase 3: gap fill and thin-wall detection, fuzzy skin
- [x] Phase 4: overhang detection by angle threshold, normal supports with interface layers
- [x] Phase 4: skirt, brim (outer, inner, mouse ears) and raft
- [x] Phase 4: support blockers and enforcers (manual support types)
- [x] Phase 4: tree supports
- [ ] Phase 4: support painting (needs per-triangle paint data from 3MF)
- [x] Phase 5: path ordering (nearest neighbour then 2-opt), streaming G-code writer,
      per-feature speeds
- [x] Phase 5: retraction, wipe, z-hop
- [x] Phase 5: Klipper and Marlin flavours, start/end/layer-change templates, temperatures
- [x] Phase 5: cooling and fan control by layer time
- [x] Phase 5: per-feature acceleration and jerk, pressure advance, time and filament
      estimate
- [x] Phase 5: arc fitting (G2/G3)
- [x] Phase 5: thumbnails (PNG and Creality CR_PNG)
- [x] Phase 5: avoid crossing perimeters, reduced infill retraction
- [x] Simplify slice outlines (Douglas-Peucker at the project's `resolution`)
- [x] Noted G-code settings: slow-down layers, firmware retraction, spiral lift,
      accel-to-decel, auxiliary fan, scarf flow ratio, Marlin machine limits
- [x] Noted slicing settings: auto brim, inner-outer-inner walls, gap fill on
      top/bottom only, thick bridges
- [x] Overhanging walls: find them and give them the overhang fan
- [x] Overhang speeds (`enable_overhang_speed`, by how far a wall hangs out)
- [x] Scarf seam speed and overhang threshold
- [x] More infill patterns: triangles, tri-hexagon, crosshatch, Hilbert curve,
      Archimedean chords, octagram spiral
- [x] 3D honeycomb infill
- [x] Phase 6: filament per object and part, filament changes (`change_filament_gcode`),
      per-filament diameter, flow, density and temperatures
- [ ] Phase 6: per-face colour painting (needs a painted 3MF from Creality Print)
- [ ] Phase 6: tool-change sequences for Creality CFS
- [x] Phase 6: prime tower and flush volume matrix
- [x] Phase 6: flush into infill, objects or support
- [x] Phase 7: eframe/egui shell with a wgpu 3D view, themes (dark, light, dark blue,
      gray), Ctrl+scroll UI zoom, egui_kittest UI tests
- [x] Phase 7: plate view orbit, pan and zoom; object list selection
- [x] Phase 7: pick objects in the view, move/rotate/scale gizmos, save as 3MF or STL
- [x] Phase 7: auto-arrange (place loose imports on the bed), auto-orient
- [x] Phase 7: multiple plates (Creality grid layout, checked with 2 and 4 plates)
- [x] Phase 7: settings panels with search, simple and advanced modes
      (project-wide; per-object and per-part overrides not editable yet)
- [x] Phase 7: layer preview (slider, feature colours, speed and flow, G-code scrubbing)
- [x] Phase 7: background slicing with progress and cancel
- [x] Phase 7: undo and redo (placements and settings edits)
