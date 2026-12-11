# LayerForge

LayerForge is a 3D print slicer written in Rust, with features modelled on Creality Print. It turns STL, 3MF, OBJ and STEP models into G-code for Creality printers.

**Status:** Phase 3 (perimeters and infill). Models load, repair and cut; they slice into layers whose regions are sorted into top, bottom, bridge, solid and sparse surfaces, with overhangs marked, and modifiers and per-part settings split layers into setting regions. Classic walls are generated with thin walls and gap fill, and their seams placed, and surfaces are filled with rectilinear, grid, monotonic, zig-zag, gyroid, honeycomb, cubic, adaptive cubic, support cubic, lightning or concentric lines, and top surfaces can be ironed; G-code is not yet. The [roadmap](https://claude.ai/artifact/NhPAKYkzruEU42a7NVySnt) has the full plan.

## Platforms

| Platform | Status |
| --- | --- |
| Windows x86-64 | Built and tested in CI |
| Linux x86-64 | Built and tested in CI |
| Linux ARM64 | Built and tested in CI |

## Building

You need Rust 1.86 or newer (install it with [rustup](https://rustup.rs)).

```sh
cargo build --release
./target/release/layerforge --version
./target/release/layerforge info model.3mf
./target/release/layerforge repair broken.stl fixed.3mf
./target/release/layerforge cut model.3mf --height 20 pieces.3mf
./target/release/layerforge slice model.3mf --adaptive 0.05 --svg layer.svg
```

On Windows the build embeds `assets/icon.ico` into `layerforge.exe`. That needs the Windows SDK resource compiler (`rc.exe`), which comes with the Visual Studio Build Tools.

## Development

```sh
cargo test --workspace                                   # unit and doc tests
cargo clippy --workspace --all-targets -- -D warnings    # lints
cargo fmt --all                                          # formatting
cargo bench --workspace                                  # Criterion benchmarks
cargo doc --workspace --no-deps --open                   # API docs
```

## Workspace layout

| Crate | Purpose |
| --- | --- |
| `crates/layerforge-core` | Triangle meshes, transforms, mesh checks, repair, plane cut, fixed-point coordinates, polygon clipping and slicing |
| `crates/layerforge-io` | Model import (STL, OBJ, 3MF, STEP) and export (STL, 3MF). STEP support is the default `step` feature; build with `--no-default-features` to leave out its CAD kernel |
| `crates/layerforge-path` | Extrusion paths: line flows and walls (infill to follow) |
| `crates/layerforge-cli` | The `layerforge` executable |

Slicing lives in `layerforge-core`. New crates (`gcode`, `profiles`, `connect`, `gui`) are added when their roadmap phase starts.

## Clean-room policy

Creality Print is licensed under AGPL-3.0. LayerForge contains no code from Creality Print or the slicers it derives from (OrcaSlicer, Bambu Studio, PrusaSlicer). Algorithms come from published papers and documentation, and file formats from their specifications or observed files. Do not paste or port code from those projects.

## License

Dual-licensed under either of these, at your option:

- [Apache License, Version 2.0](LICENSE-APACHE)
- [MIT License](LICENSE-MIT)
