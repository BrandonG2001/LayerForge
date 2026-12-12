# Changelog

All notable changes to this project are documented here. The format follows
[Keep a Changelog](https://keepachangelog.com/en/1.1.0/), and versions follow
[Semantic Versioning](https://semver.org/spec/v2.0.0.html).

## [Unreleased]

### Added

- Background slicing with progress and cancel:
  - **Desktop interface:** while a plate slices, the tool bar shows a
    progress bar with the current stage (slicing layers, finding
    surfaces, walls and infill, supports, writing G-code). Cancel, or
    Escape, stops slicing and keeps the last preview. Opening another
    file also cancels a slice in progress.
  - **Slicer:** `SliceMonitor` is shared between the slicing thread and
    whoever watches it. `slice_model` and `write_plate_gcode` take one.
    They report progress at each stage of each object and at each layer
    planned, and stop with the new `SliceError::Cancelled` once it is
    cancelled. Objects count by triangle count. The stage shares were
    measured on a detailed model: two thirds slicing, a quarter planning
    moves, the rest writing.

- Layer preview:
  - **Desktop interface:** Slice plate (Ctrl+R) slices the active plate in
    the background and opens the new Preview tab. It shows the printed
    lines as shaded tubes, as wide and tall as they print.
    - A layer slider (or Up and Down) picks the top layer. A move slider
      (or Left and Right) steps the nozzle through that layer, showing the
      G-code line it has reached.
    - Lines can be coloured by feature, speed, flow or line width. Each
      feature can be hidden, and "This layer only" leaves out the layers
      below. The legend also gives the print time and filament.
    - File > Export G-code saves the sliced plate. The legend warns when
      the plate has changed since slicing.
  - **G-code:** `layerforge_gcode::read_toolpaths` reads G-code back into
    printed moves by layer. Each move has its width (from the plastic it
    pushes out), speed, flow, feature and source line. It understands
    absolute and relative positions and extrusion, and arcs. It reads a
    56 MB file in about 135 ms.
- **New crate:** `layerforge-slicer` holds the slicing pipeline that was
  inside the command line, so the window can slice too. It has its own
  `SliceError` and takes `SliceOptions` for layer-height overrides.
- Settings panels:
  - **Desktop interface:** a Settings panel on the right shows the
    project's printer, filament and process settings by group.
    - The Simple view lists the everyday settings and Advanced lists all
      of them. Search finds settings in every section by label, key or
      help text.
    - Numbers, percentages, switches, choices and G-code text each get
      their own editor. Changed settings are bold, with a Reset button.
      Settings that follow another one (such as the first layer's height)
      read "Auto" until set.
    - Editing a setting undoes like any other change. A run of edits to
      one setting undoes in one step. Changing the printable area moves
      the beds.
  - **Core:** `layerforge_core::catalogue` describes about a hundred
    settings: label, help, group, Simple or Advanced, kind and default.
    `with_defaults` fills in the unset ones.
  - **Command line:** `slice` fills unset settings from the catalogue, so
    what the panel shows is what gets sliced. A test checks that this
    leaves the G-code unchanged.
- Multiple plates:
  - **Desktop interface:** plates show in the 3D view in the same grid
    as in Creality Print, and the object list groups objects by plate.
    - The tool bar picks the active plate (as does clicking its bed),
      adds a plate, removes an empty one and locks one against arranging.
    - The selected object's Plate box moves it to another plate or a new
      one, standing where it stood on the bed.
    - Arrange (A) and Orient (O) work on the active plate. What does not
      fit spills onto new plates, each centred on its bed.
    - Adding, removing and locking plates and moving objects between
      them all undo.
    - A loaded plate whose objects are off the bed moves onto it as one,
      keeping their layout, and is arranged only if it doesn't fit that
      way.
  - **Project files:** Creality Print saves every plate's objects in one
    space, with the plates in a grid 1.2 beds apart. The grid has
    ceil(sqrt(plate count)) columns along +X, and its rows run down -Y
    (seen in two- and four-plate projects). Reading a 3MF now moves each
    plate's objects onto the bed, and writing puts them back, so the
    model always holds bed coordinates.
    `layerforge_core::plate_origin` gives the shift.
  - **Command line:** `layerforge slice --plate N` slices one plate of a
    project (plate 1 by default), not every object on top of each other.

### Changed

- **Slicer:** `slice_model` and `write_plate_gcode` take a `&SliceMonitor`
  as their last argument; pass `&SliceMonitor::default()` to ignore it.

### Fixed

- Clicking exactly on the edge two triangles share could slip between
  them and pick the face behind. Ray-triangle tests now allow a
  1e-5 margin.

- Laying out the plate in the desktop interface:
  - **Auto-arrange:** Arrange (A) packs every object onto the bed in
    shelves, deepest footprint first, 6 mm apart and centred, keeping
    each object's turn and scale. If they don't all fit, the status bar
    says so. One undo puts them all back.
  - **Auto-orient:** Orient (O) turns the selected object, or all of
    them, the best way up. It tries the directions of the 24 largest
    groups of facing triangles and scores each by overhang area (faces
    steeper than 45 degrees) less half the area flat on the bed, lower
    height breaking ties. An object already as good as the best stays
    as it is, so orienting twice changes nothing. A million triangles
    take about 20 ms.
  - **Loose imports:** a model that doesn't sit on the bed when it
    opens (an STL in its own coordinates, say) is laid out on it. This
    isn't an undoable step; a project already on the bed is untouched.
  - Placements now carry a tilt applied before the move, turn and scale,
    so orienting and the handles combine.

- Arranging objects in the desktop interface:
  - **Picking:** clicking an object in the 3D view selects it, and
    clicking empty space clears the selection. A ray from the camera is
    tested against the printed parts' triangles in parallel; a million
    triangles take under a millisecond.
  - **Handles:**
    - The tool bar (or M, R and S) picks the move arrows, a turning ring
      or a scaling square. They are drawn on the bed round the selected
      object.
    - Dragging an object moves it across the bed.
    - The X and Y arrows move it along one axis.
    - The ring turns it about the vertical.
    - The square scales it evenly about the middle of its bottom, so it
      stays on the bed.
  - **Placements:** each object keeps its mesh as loaded plus a placement
    (move, turn, scale). While dragging, the GPU moves the object with
    one matrix; the vertices are rebuilt only when the drag ends.
  - **Undo and redo:** Edit > Undo and Redo, Ctrl+Z, and Ctrl+Y or
    Ctrl+Shift+Z step through placement changes exactly.
  - **Saving:** File > Save as writes the arranged plate as a 3MF
    project or an STL mesh.
  - The object list shows the selected object's placed size, turn and
    scale.

- Desktop interface (`layerforge-gui`, Phase 7):
  - **Window:** an egui window with a File and View menu, an object
    list, a status bar and a 3D view. Models and projects open from the
    command line, File > Open or by dropping a file on the window, and
    are read on a worker thread so the window stays responsive.
  - **3D view:** drawn with wgpu into a 4x multisampled offscreen
    texture with its own depth buffer: the bed's 10 mm grid from
    `printable_area` and the printed parts, flat-shaded with a
    headlight, the selected object in orange. Left drag orbits (Z up),
    right or middle drag pans, scrolling zooms and a double click frames
    the bed and the model.
  - **Themes:** dark (the default), light, dark blue and gray, from the
    View menu.
  - **Zoom:** Ctrl+scroll zooms the whole interface between 50% and
    300%; View > Reset zoom returns to 100%.
  - **Tests:** `egui_kittest` drives the window through its menus, object
    list, mouse and Ctrl+scroll, with no GPU needed; the shader is
    checked with naga.
  - The window and the executable carry the LayerForge icon, and the
    Linux desktop entry starts `layerforge-gui`.
- Benchmarks build with line tables only instead of full debug info, so
  their fat-LTO link fits in CI runners' memory with the GUI's
  dependencies.
- `Settings::bed_bounds` and `DEFAULT_BED` in `layerforge-core` read the
  bed from `printable_area`, for the prime tower and the 3D view alike;
  `Aabb::union` is public.

- Flushing into the print (`Purges::absorb`, `FlushInto`,
  `ObjectLayer::flush_into`, `Extrusion::flushable`): with the prime
  tower on, an object's `flush_into_infill` (its sparse infill),
  `flush_into_objects` (all of it) and `flush_into_support` (its support
  body) lines take purges. After each change, those of the new
  filament's stretch of the layer print first in the new filament, and
  for a layer's first change so may support printed before it, until
  they hold the change's flush volume; the tower purges only the rest,
  and is left out when nothing is. `flush_into_skeleton` and
  `flush_into_solid_skeleton` are noted as not supported yet.
- Prime tower (`enable_prime_tower`):
  - **Purging:** after each filament change the new filament purges its
    flush volume on the tower (`PrimeTower`, `FlushVolumes`): the
    `flush_volumes_matrix` entry from the old filament to the new, by
    rows, times `flush_multiplier`, or 140 mm^3 when the matrix does not
    cover the filaments. Purges lie as rows back and forth across the
    tower, band after band, printed as `;TYPE:Prime tower` no faster
    than `wipe_tower_max_purge_speed`.
  - **Tower:** every layer up to the last change prints its wall, a
    `prime_tower_brim_width` brim on the first layer, and sparse rows
    over what the purges leave, so the next layer's purges lie on
    something. It is `prime_tower_width` wide and as deep as the layer
    purging most needs.
  - **Placement:** at `wipe_tower_x` and `wipe_tower_y`, or with both 0,
    10 mm clear of the objects and the bed's edge (`printable_area`): at
    the back in the middle, else right of the objects, left of them, or
    at the front. A tower that fits nowhere is an error.
  - **Notes:** `wipe_tower_rotation_angle` is not followed yet.
- Multi-material, by part:
  - **Filament per part:** each object's and part's `extruder` picks its
    filament. An object whose parts use several gets walls and infill
    round each filament's area (`SlicedObject::merged_areas`), and the
    slice summary lists its filaments.
  - **Planning:** `ObjectLayer::filament` and `Extrusion::filament`;
    `plan_layer` takes the filament loaded and prints the skirt, brims,
    raft and support with it, then the objects filament by filament,
    the loaded one first, so each is loaded at most once a layer.
  - **Changes:** the writer retracts (wiping), writes
    `change_filament_gcode` (`GcodeTemplates::change_filament`, with
    `[previous_extruder]`, `[next_extruder]` and `[toolchange_z]`; `T<n>`
    when empty), waits for the new filament's nozzle temperature, travels
    to the next line and pushes the filament back.
    `[initial_extruder]` is the first filament printed.
  - **Per filament** (`Filament`, `GcodeSettings::filaments`): diameter,
    flow ratio, density and nozzle temperatures from the lists of
    `filament_diameter`, `filament_flow_ratio`, `filament_density`,
    `nozzle_temperature` and `nozzle_temperature_initial_layer`; the
    weight used adds up filament by filament.
  - **Notes:** without `enable_prime_tower` changes purge nothing, and
    `support_filament` and `support_interface_filament` are not followed.
- **`3dhoneycomb` infill** (`InfillPattern::Honeycomb3d`): the walls of
  stacked truncated octahedra cut by each layer, so the octagons and
  diamonds grow, shrink and shift with height and repeat every cube
  (2.6 line pitches tall). Walls meeting end to end are joined into long
  lines.
- Scarf seam speed and overhangs:
  - **`scarf_joint_speed`** (`GcodeSettings::scarf_speed`, `ScarfSpeed`):
    the ramp and the pass over it print at this speed, a share of the
    wall's or in mm/s.
  - **`scarf_overhang_threshold`** (`ScarfSettings::max_overhang`): a
    loop whose seam hangs out past the layer below by at least this share
    of the wall's width gets no scarf.
- Overhang speeds:
  - **Settings:** `enable_overhang_speed` with `overhang_1_4_speed` to
    `overhang_4_4_speed` (`GcodeSettings::overhang_speeds`). A wall
    hanging out by up to a quarter, half, three quarters or all of its
    width prints at that quarter's speed; zero keeps the wall's own.
  - **Bands:** walls are now split by nested overhang bands
    (`OverhangBand`, given as `ObjectLayer::overhangs`).
    `Extrusion::overhang` holds the least share hanging out.
  - **Fan:** the fan follows `overhang_fan_threshold`
    (`CoolingSettings::overhang_fan_threshold`) and is checked on every
    line, so a deeper overhang after a slight one switches it on.
  - **Noise:** less than a tenth of the wall's width hanging out counts as
    held up.
- More infill patterns, for sparse infill and surfaces:
  - **`triangles`:** three sets of lines 60 degrees apart meeting at
    common points.
  - **`tri-hexagon`:** the same, one set shifted half a spacing so
    hexagons form between small triangles.
  - **`crosshatch`:** lines turning 90 degrees every block of layers about
    as thick as the lines are apart.
  - **`hilbertcurve`:** a Hilbert curve on a fixed grid round the origin,
    so its cells stack from layer to layer. Only the squares over the area
    are walked, and straight runs are joined into single segments.
  - **`archimedeanchords` and `octagramspiral`:** spirals winding out from
    the middle of the area, round or along an eight-pointed star.
  - **Names:** `line` and `monotonicline` are read as rectilinear and
    monotonic.
  - **Still noted:** `3dhoneycomb`.
- Overhanging walls get the overhang fan:
  - **Where:** a wall overhangs where more than `overhang_fan_threshold`
    of an outer wall's width (25% when not set) would hang past the layer
    below (`unsupported_areas`, given as `ObjectLayer::unsupported`).
  - **How:** wall lines are cut where they cross into that area, at the
    crossing found by halving. The pieces over it are marked
    `Extrusion::overhang`, labelled `;TYPE:Overhang wall` and cooled at
    `overhang_fan_speed` (`CoolingSettings::overhang_fan_speed`).
- Slicing settings the slicer used to note as unsupported:
  - **`brim_type` "auto_brim"**: an object standing taller than three
    times its footprint's typical width (four times its area over its
    outline's length) gets an outer brim.
  - **`wall_sequence` "inner-outer-inner wall"**
    (`WallOrder::InnerOuterInner`): the walls from the third inwards,
    then the outer wall, then the wall next to it.
  - **`gap_fill_target` "topbottom"** (`keep_exposed_gap_fill`): gaps are
    filled only in top, bottom and bridge surfaces.
  - **`thick_bridges`** (`Flow::round`): bridge lines are round strands as
    wide as the nozzle, laid side by side.
- `ExPolygon::contains`.
- Settings the slicer used to note as unsupported:
  - **`slow_down_layers`** (`GcodeSettings::slow_down_layers`): speeds
    rise evenly from the first layer's to full over that many layers.
  - **`use_firmware_retraction`** (`RetractionMethod::Firmware`): the
    firmware retracts with `G10` and `G11`, and wipes move without E.
  - **`z_hop_types` "Spiral Lift"** (`ZHop::Spiral`): the nozzle rises
    along a small helix of two `G2` half-turns, its slope `travel_slope`.
  - **`accel_to_decel_enable` and `accel_to_decel_factor`**
    (`MotionSettings::accel_to_decel`): Klipper's `ACCEL_TO_DECEL`, written
    as a share of each acceleration and used by the time estimate.
  - **`auxiliary_fan` and `additional_cooling_fan_speed`**
    (`CoolingSettings::auxiliary_fan_speed`): `M106 P2` once the fan's
    off layers are past.
  - **`scarf_joint_flow_ratio`** (`ScarfSettings::flow_ratio`): scales the
    scarf's ramp and the pass over it.
  - **`emit_machine_limits_to_gcode`**: for Marlin, `M201`, `M203`, `M204`
    and `M205` from the `machine_max_*` settings start the G-code.
- Scarf seams (`ScarfSettings`):
  - **Shape:** a scarfed wall loop starts with the nozzle low and a thin
    bead, rising in even steps along a ramp to the layer's top. After going
    round, it passes over the ramp again at the top with a bead thinning as
    the ramp's thickens.
  - **Volume:** a thinner bead lays its share of the full one, so the
    ramp and the pass over it feed exactly one layer.
  - **Which loops:** loops round the part, or round holes too; inner walls
    optionally; and, when conditional, only loops whose seam corner is
    smoother than a threshold.
  - **Settings read:** `seam_slope_type`, `seam_slope_min_length` or
    `seam_slope_entire_loop`, `seam_slope_steps`,
    `seam_slope_start_height` (mm or percent), `seam_slope_inner_walls`,
    `seam_slope_conditional` and `scarf_angle_threshold`.
- `Extrusion` gains per-point bead `heights` and nozzle `lowered`, written
  as Z moves.
- `ObjectLayer` gains `scarf`.

- Avoid crossing walls (`GcodeSettings::avoid_crossing_walls`):
  - **Routing:** a travel that would leave the part and come back in, or
    cross a hole, goes along the outer wall it would cross, the shorter
    way round.
  - **Detour limit:** within `max_travel_detour_distance`, in mm or in
    percent of the travel; zero leaves it unlimited.
  - **Settings read:** turned on by `reduce_crossing_wall`.
- Reduced infill retraction (`reduce_infill_retraction`): travel from
  infill to infill that stays inside the area within the innermost walls
  no longer retracts.
- `PlannedLayer` carries the layer's outer walls and infill areas for
  these, and `LayerContent::outer_walls` and `LayerContent::infill_areas`
  gather them.

- Thumbnails:
  - **Rendering:** a small software renderer draws the plate's printed
    parts. It uses an orthographic three-quarter view, shading in
    `filament_colour`, a transparent background and 2x2 supersampling,
    with bands of rows drawn in parallel.
  - **Output:** each picture is encoded as PNG and written at the top of
    the G-code as base64 comment lines.
  - **Formats:** `thumbnails` lists the sizes and formats, as
    `96x96/CR_PNG` or bare sizes taking `thumbnails_format`.
    - `PNG` is written as `; thumbnail begin` blocks.
    - `CR_PNG` is written as Creality's `; png begin W*H length top
      bottom 0` blocks, which also give the first and last drawn rows.
  - **Noted:** other formats, which are written as PNG.
  - **Speed:** a 300 px picture of 80,000 triangles takes 17 ms.
- `write_plate_gcode` takes the model instead of its settings, to draw the
  thumbnails.

- Arcs:
  - **Fitting:** curved lines are written as `G2`/`G3` arcs when
    `enable_arc_fitting` is on. An arc stays within the project's
    `resolution` of every point and every straight segment it replaces.
  - **Search:** each arc is the longest run of points that fits, found by
    galloping then bisecting.
  - **Limits:** an arc replaces at least three segments, sweeps at most
    three quarters of a turn, and has a radius of at most 500 mm.
  - **Unchanged:** filament, totals and the time estimate are the same as
    with straight moves.
  - **Result:** the door hanger's G-code is 35% smaller.
  - **Klipper:** needs `[gcode_arcs]` in its config.

- Acceleration, jerk and pressure advance (`MotionSettings`):
  - **Per feature:** each feature, and travel, can have its own
    acceleration and jerk. Each is written only when it changes, as
    `M204`/`M205` for Marlin or `SET_VELOCITY_LIMIT` for Klipper.
  - **Pressure advance:** set once after the start G-code, as `M900 K`
    or `SET_PRESSURE_ADVANCE`.
  - **Settings read:**
    - `default_acceleration` and each feature's acceleration; a
      percentage is of the default, except the bridge's, which is of the
      outer wall's.
    - `default_jerk` and each feature's jerk.
    - `enable_pressure_advance` and `pressure_advance`.
    - The machine's X and Y limits.
  - **Noted:** `accel_to_decel`, and machine limits for Marlin.
- Print time and filament weight:
  - **Time:** every move is timed by a motion planner. Moves speed up,
    cruise and slow down at their acceleration. Corners are taken at the
    speed junction deviation allows for the jerk. Look-ahead makes sure
    the head can always slow down in time.
  - **Speed:** layers are timed in parallel.
  - **Output:** the time and the filament weight (from
    `filament_density`) go at the end of the file and in the `slice`
    report.
- `PerFeature` replaces `FeatureSpeeds`, holding speeds, accelerations or
  jerks.

- Cooling (`CoolingSettings`):
  - **Layer time:** estimated from line and travel lengths at their
    speeds, without acceleration yet.
  - **Fan speed:** the minimum at the fan's layer time or longer, the
    maximum at the slow-down time or shorter, and in between in
    proportion.
  - **First layers:** the fan stays off for the first layers, then can
    ramp up to full by a set layer.
  - **Bridges and interfaces:** bridges and support interfaces can have
    their own fan speed.
  - **Slowing down:** layers quicker than the slow-down time print slower
    until they take that long, never below the slowest speed allowed. The
    outer wall can keep its speed.
  - **Fewer commands:** each layer's cooling is worked out first, in
    parallel, so a fan command is written only when the speed changes.
  - **Settings read:** `fan_min_speed`, `fan_max_speed`,
    `fan_cooling_layer_time`, `close_fan_the_first_x_layers`,
    `full_fan_speed_layer`, `enable_overhang_bridge_fan`,
    `overhang_fan_speed`, `support_material_interface_fan_speed`,
    `slow_down_for_layer_cooling`, `slow_down_layer_time`,
    `slow_down_min_speed` and `dont_slow_down_outer_wall`.
  - **Noted:** the auxiliary fan, `slow_down_layers`, and overhanging
    walls (the overhang fan is used on bridges only).

- Start, end and layer-change G-code, temperatures and firmware flavours:
  - **Placeholders:** `fill_template` fills `[name]` and `{name}`
    placeholders, the braces form also taking an index
    (`{nozzle_temperature[0]}`). Unknown names stay as written.
    `placeholders` lists the names a template uses.
  - **What gets written:** the start G-code, then absolute positions and
    relative extrusion. Each layer gets its before-layer-change and
    layer-change G-code, with `[layer_num]` (from 0) and `[layer_z]`
    filled in. The end G-code comes last.
  - **Heating:** when the start G-code neither heats nor calls a start
    macro, the bed and nozzle are heated and waited for first. The second
    layer switches to the ordinary nozzle and bed temperatures when they
    differ (`Temperatures`).
  - **Klipper** (`Flavor::Klipper`) is told the layer count and the
    current layer, for its progress display.
  - **CLI templates:** the slice command fills templates from the
    project's settings, including list entries by index. It also knows
    the bed temperatures of the plate in use (from `curr_bed_type`,
    including `bed_temperature_initial_layer_single`),
    `total_layer_count` and `initial_extruder`. The filament's start and
    end G-code go next to the printer's, and placeholders it cannot fill
    are noted.
  - **CLI settings:** `gcode_flavor`, `nozzle_temperature` and
    `nozzle_temperature_initial_layer`.
  - **Result:** G-code from a project saved by Creality Print now heats,
    homes and primes with the printer's own start G-code. Fans are not
    controlled yet.

- Retraction, wipe and z-hop between lines (`RetractionSettings`, `ZHop`):
  - **When:** travels of at least the minimum length retract, and so does
    every layer change if `retract_when_changing_layer` is set.
  - **Wipe:** the nozzle wipes back along the line it just printed. Part
    of the retraction happens before the wipe and the rest during it.
  - **Lift:** the nozzle lifts straight up, or up a ramp at the travel
    slope at the start of the move, then lowers and pushes the filament
    back, plus any restart extra.
  - **Layer changes:** the move to the new layer's height happens during
    that lift.
  - **Settings read:** `retraction_length`, `retraction_speed`,
    `deretraction_speed`, `retraction_minimum_travel`,
    `retract_when_changing_layer`, `retract_restart_extra`, `z_hop`,
    `z_hop_types`, `retract_lift_above`, `retract_lift_below`,
    `travel_slope`, `travel_speed_z` (else `machine_max_speed_z`),
    `wipe`, `wipe_distance`, `retract_before_wipe` and `wipe_speed`. A
    filament's own `filament_*` value wins unless it is `nil`.
  - **Not supported yet, noted when set:** spiral and auto lifts (a
    sloped lift is used), `retract_lift_enforce`,
    `reduce_infill_retraction` and firmware retraction.
  - **Speed:** writing 300 layers now takes 49 ms, up from 40 ms, since
    the benchmark now writes retractions too.

- G-code output, in a new `layerforge-gcode` crate:
  - **Ordering:** `order_pieces` orders pieces by nearest neighbour, then
    improves the order with 2-opt for up to 400 pieces. Reversible pieces
    may print either way; closed loops start at their seam.
  - **Layer plans:** `plan_layer` prints the skirt and brims first as
    given, then supports, then each island of the objects. In each island
    the walls come first in wall order (`WallOrder`, from
    `wall_sequence`), then gap fill, then infill.
  - **Runs:** infill and support lines are kept in runs of neighbouring
    rows. A run may print backwards, so monotonic lines stay monotonic.
  - **Writer:** `write_gcode` uses absolute positions and relative
    extrusion. It adds `;LAYER_CHANGE`, `;Z:`, `;HEIGHT:` and `;TYPE:`
    comments, and works out E from each bead's cross-section, filament
    diameter and flow ratio. It formats 64 layers at a time in parallel
    and streams them through a buffer.
  - **CLI:** `slice --gcode out.gcode` merges every object, raft, brim and
    skirt by layer height. Each layer starts where the last one ended. It
    reads `filament_diameter`, `filament_flow_ratio` and the feature
    speeds (`outer_wall_speed`, `initial_layer_speed`, `travel_speed`
    and others). The skirt and brims print at the first layer's speed.
  - **Not written yet:** start and end G-code, retraction, cooling and
    temperatures. `inner-outer-inner wall` prints inner walls first.
  - **Speed:** planning 300 layers of 25 islands takes 24 ms and writing
    them 40 ms. A Benchy with tree supports slices and writes in 0.43 s.
- `Polygon::contains`, an exact point-in-polygon test. Tree supports now
  use it.

- Tree supports (`SupportStyle::Tree`, `TreeSettings`): the same contact
  areas and top interface layers as normal supports, held up by branches
  instead of columns. Tips sit along the edge of each contact area and on
  a grid inside it; going down, each branch leans towards its neighbours
  by at most the branch angle, steps aside to keep the side gap from the
  part, thickens by the diameter angle, merges with branches it meets and
  ends where it lands on the part. `SupportSettings` gained a `style`
  field. The `slice` command grows trees for `support_type` `tree(auto)`
  and `tree(manual)`, reading `tree_support_branch_angle`,
  `tree_support_branch_distance`, `tree_support_tip_diameter` and
  `tree_support_branch_diameter_angle`; `tree_support_branch_diameter`
  is not read yet. Trees under a 550-layer ring take about 0.42 s, against
  0.60 s for columns.

- Support blockers and enforcers (`SupportVolumes`, `slice_parts`):
  overhangs inside a blocker get no support, and everything unsupported
  inside an enforcer does, however gentle its slope.
  `SupportSettings::automatic` turns angle-based overhangs off, so only
  enforcers place support. The `slice` command slices each object's
  blocker and enforcer parts and follows Creality's manual support types
  instead of noting them. `generate_supports` takes the volumes as a fifth
  argument.

- Rafts (`generate_raft`, `RaftSettings`): layers of support material
  under an object and its supports, grown past them, with a wider first
  layer at its own density, base lines crossing on alternate layers and
  dense interface layers on top. The `slice` command reads `raft_layers`,
  `raft_contact_distance`, `raft_expansion`, `raft_first_layer_expansion`
  and `raft_first_layer_density`, takes the lines from the support
  settings, lifts the object over the raft and the contact gap, prints
  its first layer as an ordinary one, leaves out its brim, runs the skirt
  round the raft, and reports and draws the raft. Four raft layers under
  a 2,000-point ring take 11 ms.

- Brims and skirts (`plate_brims`, `skirt_loops`): a brim fills the band
  from a small gap round each object's first layer out to its width with
  loops, outside the object, inside its holes or both. Mouse ears put a
  disc at each outside corner sharper than a limit, the angle measured
  between points a set length along the outline either side so rounded
  corners count once. Brims keep their object's gap from other objects,
  and overlapping brims go to the earlier object. The skirt runs round
  the convex hull of everything on the first layer (objects, brims and
  supports), together or per object, for a number of layers. The `slice`
  command reads `brim_type` (`auto_brim` is noted as not supported yet),
  `brim_width`, `brim_object_gap`, the `brim_ears_*` settings and the
  `skirt_*` settings, reports and draws both, and `slice_model` returns a
  `SlicedPlate` holding the objects and the skirt. A full brim round a
  2,000-point ring takes 24 ms.

- Normal supports (`generate_supports`, `SupportSettings`): where a layer
  overhangs, its part not over the layer below becomes a contact area on
  the highest layer that leaves the top gap under it, and a column is
  carried straight down from there to the bed, or until it would land on
  the part within the bottom gap. On each layer the column keeps the side
  gap from the part, so under a shallow slope it carries on once the part
  falls away. Columns can be kept to those that reach the bed. The layers
  under each contact and over the part are interface, filled densely
  across the body's lines; the body gets an outline round each island and
  sparse lines. The `slice` command reads `enable_support`, `support_type`
  (tree and manual supports are noted as not supported yet), the gaps,
  expansion, interface layer counts, patterns, spacings and
  `support_angle`, and draws the support in the SVG. Supports under a
  flange 275 layers tall take about 0.6 s. `InfillRole` gains `Support`
  and `SupportInterface`, and `PathError` gains `Geometry`.

- Overhang detection follows `support_threshold_angle`
  (`overhang_areas`, shared by surface sorting and supports).

- Bridges run across their gap (`BridgeFill`): `generate_layer_infill`
  takes what the layer below prints solid (its solid surfaces and walls)
  and, for each bridge island, tries every 5 degrees, choosing the
  direction in which the most lines rest on it at both ends and, among
  those about as good, the shortest. Bridges are straight lines in one
  direction, with their own density and flow ratio. The `slice` command
  reads `bridge_angle` (0 aims), `bridge_density` and `bridge_flow`, and
  notes that `thick_bridges` is not supported yet.

- Fuzzy skin (`apply_fuzzy_skin`, `FuzzySkinSettings`): once seams are
  placed, the chosen walls (outer walls round outlines, round holes too,
  or every wall) gain a point at least every `point_distance`, and each
  point moves in or out along the wall's normal, or its bead's width
  changes, by up to half the thickness. The jitter is classic random
  noise, or Perlin gradient noise (Perlin, 2002) in octaves, its billow
  and ridged foldings, or cellular noise (Worley, 1996); the smooth ones
  are sampled in 3D so neighbouring layers match. The `slice` command reads
  every `fuzzy_skin*` setting. All walls on 550 layers take 50 ms with
  classic noise and 149 ms with Perlin.

- Arachne walls (`WallGenerator::Arachne`, after Kuipers et al., 2020):
  each piece is triangulated with its outline fixed, and the thickness
  across each chord picks how many beads cross it and how wide they are.
  Wide parts get the usual walls at their nominal widths; narrow parts get
  fewer beads, stretched or squeezed to fill them exactly, with a middle
  bead for odd counts. Only chords where the thickness changes slowly pick
  their own count; in corners a chord takes its thicker neighbour's, so
  walls run into corners unchanged, through sharp convex corners and round
  concave ones. Where an even count drops to an odd one the innermost pair
  turns round at the middle bead, and a thin fin's line starts on the
  outer wall. Wall loops carry per-point widths (`WallLoop::widths`), which
  seams keep in step. Three walls on 550 layers take 0.63 s against 0.29 s
  for classic walls; slicing a 382,000-triangle benchy takes 0.15 s.
- The `slice` command uses Arachne walls unless the project sets
  `wall_generator` to `classic`; the SVG preview draws walls whose width
  changes piece by piece, and the summary reports open wall lines.

### Changed

- `Temperatures` holds the bed's temperatures only; the nozzle's moved
  to each `Filament`. `GcodeSettings::filament_diameter`,
  `extrusion_multiplier` and `filament_density` moved there too.
- `Flow::cross_section_mm2` is worked out from the width and height, so
  it also holds for round strands.
- `SurfaceFill` gains `bridge`; bridges no longer use the internal solid
  settings.

- Random seams draw from a shared hash, so their positions differ from
  before.

- `WallSettings` gains `generator`; `Walls::thin_walls` becomes
  `Walls::open_walls`, a list of `WallLine`s that carry their depth.
- Thin walls are on only where the project sets `detect_thin_wall`:
  Arachne walls, the default, print thin parts themselves.
- Infill lines shorter than half their width are dropped: where a line
  grazes a corner, or crosses a hairline solid strip along a sloped wall,
  it lays almost nothing but costs a travel. On a 382,000-triangle benchy
  this removes a quarter of all infill lines (14,189 to 11,106) for 0.3%
  of their length.
- Sparse areas are opened (narrow slivers removed) with one offset instead
  of two whenever the area check shows nothing was lost: sparse grid on
  550 layers takes 1.12 s on one thread instead of 1.57 s.
- `WallSettings` gains `thin: ThinSettings`, and `Walls` gains
  `thin_walls` and `gap_fill`.
- `generate_layer_infill` lays out lightning and graded cubic from every
  layer's surfaces before filling; `fill_lines` and `fill_surfaces`, which
  see one layer only, give lightning no lines and graded cubic its
  sparsest lattice.

### Added

- Thin walls and gap fill (`ThinSettings`): parts too narrow for the outer
  wall, and gaps between walls too narrow for the next one, get a line
  down their middle as wide as they are (`VariableWidthLine`). Centre
  lines come from a constrained Delaunay triangulation (the `spade`
  crate) joining the midpoints of the chords across the area, with stubs
  into corners pruned. An area check (each loop shrinks by exactly
  `area - perimeter d + d^2 sum tan(turn / 2)` while nothing is lost)
  skips the costly outline subtraction on the usual layer with no gaps:
  20% over plain walls on the 550-layer benchmark instead of 8 times.
  `layerforge slice` reads `detect_thin_wall`, `gap_fill_target`,
  `min_feature_size` and `filter_out_gap_fill`, turns thin walls on for
  the default `wall_generator` (Arachne, noted as approximated), reports
  both lengths and draws them in the SVG.
- Lightning infill (`lightning`): trees of lines grown from the walls only
  under the solid surfaces they must hold up. Each layer joins every point
  of the surface above that no tree reaches to the nearest tree, or to the
  walls where those are nearer; going down, branch tips are cut back by
  the layer height (a 45 degree overhang), so the trees thin out below.
- Adaptive cubic (`adaptivecubic`) and support cubic (`supportcubic`)
  infill: a cubic lattice as dense as set near the part's surfaces (any
  surface for adaptive, only solid surfaces above for support), halving
  in density twice further away. The regions come from the surfaces of
  the layers within one cell of each level, merged with a range table so
  every window costs two merges.
- `union_regions` in `layerforge-core`: everything inside either of two
  sets of regions.
- Ironing: `IroningSettings` (type, pattern, flow, spacing, direction) on
  each region's `SurfaceFill` adds a last pass over top surfaces (every
  top, only the topmost layer, or every solid surface) with lines at the
  ironing spacing and `flow_ratio` set to the ironing flow. A missing
  direction follows the ironed surface's lines. `layerforge slice` reads
  `ironing_type`, `ironing_pattern`, `ironing_flow`, `ironing_spacing`
  and `ironing_angle`, reports ironing length and draws it in the SVG.
- `ExtrusionPath::flow_ratio`, `InfillRole::Ironing`, `LayerPlace::last`.
- Honeycomb infill: hexagonal cells drawn as pairs of wavy lines that meet
  side by side along the cells' upright walls, with the cell size that
  gives the density (side = 1.54 line pitches).
- Cubic infill: three sets of lines 60 degrees apart, each sliding by
  z / sqrt(2) with height, so the layers stack into cubes standing on a
  corner.
- Gyroid infill: the curves where each layer cuts the gyroid surface,
  traced with marching squares on a grid fixed to the bed, with the period
  that gives the density on average (period = 2.43 line pitches, from the
  gyroid's surface area per volume). About 280 ms for 550 layers of a
  4,000-point ring, against 165 ms for grid.
- Concentric infill: loops stepping inwards from the outline, one pitch
  apart.
- `clip_polylines` in `layerforge-core`: the pieces of open lines inside
  some regions.
- `LayerPlace` (layer index and height) for patterns that change with
  height.
- Zig-zag infill (`InfillPattern::ZigZag`, `zig-zag` in project files):
  rectilinear lines joined end to end along the outline, where the two
  ends are on neighbouring scanlines with no other crossing between them
  and the link is at most three line pitches long.
- Line infill: `fill_lines` fills an area with rectilinear (back and
  forth), grid (two crossing sets) or monotonic (all one way) lines at a
  density, direction and flow, optionally turning 90 degrees on alternate
  layers. Sparse lines stay on one grid so layers stack; solid lines are
  fitted to each island with lines on its edges, so no gap is left beside
  the walls. `fill_surfaces` fills a layer's sparse, internal solid,
  bridge, bottom and top surfaces with each region's settings, reaching
  into the innermost wall by the wall overlap; `generate_layer_infill`
  does every layer in parallel (about 80 ms for 550 layers of a 4,000-point
  ring). New types: `ExtrusionPath`, `InfillPattern`, `InfillRole`,
  `InfillSettings`, `SurfaceFill`.
- `layerforge slice` fills every layer from the project's infill
  patterns, densities, directions, line widths and wall overlaps, reports
  the infill length, draws the lines in the SVG, and notes patterns that
  are not supported yet (drawn as rectilinear).
- Seam placement: `place_layer_seams` rotates every wall loop to start at
  its seam. `SeamPosition` is aligned (over the seam below), nearest (the
  best corner near the nozzle), rear (largest Y) or random (repeatable).
  Seams favour concave corners, then convex ones, measured over about a
  line width so rounded corners count. Inner walls start next to the wall
  outside them, shifted two line widths per wall when `staggered_inner` is
  on. On 550 layers of 6 loops of about 2,000 points, aligned seams take
  about 64 ms and rear seams 34 ms. `WallLoop::seam` and
  `Polygon::into_points` are new.
- `layerforge slice` places seams from `seam_position` and
  `staggered_inner_seams` and marks them in the SVG.
- Outline simplification: `Polygon::simplified` (Douglas-Peucker) drops
  points while keeping the outline within a tolerance. `slice_mesh`,
  `slice_object` and `slice_object_regions` take a `resolution` and
  simplify every loop as it is sliced; `layerforge slice` uses the
  project's `resolution` (default 0.012 mm). On a 1M-triangle model this
  cuts surface classification from about 205 ms to 33 ms and modifier
  splitting from 406 ms to 132 ms.
- New `layerforge-path` crate. `Flow` models an extruded bead as a
  rectangle with round ends and gives the spacing at which neighbouring
  lines fill a layer without gaps. `generate_walls` makes classic walls,
  each an inward offset of the one outside it, and returns the area left
  inside them for infill. `generate_layer_walls` runs it over every layer
  in parallel: 3 walls on 550 layers of 4,000-point outlines take about
  285 ms.
- `Polygon::length_mm`.
- `layerforge slice` generates walls from `wall_loops` and the outer,
  inner and first-layer line widths (in mm or as a percentage of the
  nozzle), prints their count and length, and draws them in the SVG at
  their real width. Walls follow the object's outline with the object's
  settings; a modifier's own wall count is not applied yet.
- Modifier meshes and per-part settings: `slice_object_regions` splits each
  layer into setting regions. A modifier, or a normal part with settings of
  its own, overrides the object's settings inside its volume. Where several
  overlap, all apply, later ones winning. `ModelObject::region_settings`
  combines project, object and part settings for a region, and
  `classify_regions` gives each region its own shell depth.
- `layerforge slice` takes layer heights and shell settings from each
  object's overrides as well as the project, and lists the setting regions
  with their volumes.

- Region detection: `classify_layers` sorts each layer into top, bottom,
  bridge, internal solid and sparse surfaces in parallel, using the top and
  bottom shell layer counts and thicknesses, and marks overhangs steeper
  than a given angle. 550 layers of a 1M-triangle model take about 210 ms.
- `intersection` and `offset` (miter or round joins) for regions.
- `layerforge slice` reads the project's shell settings (else Creality's
  defaults), prints the area of each surface kind, and colours the SVG by
  surface, with overhangs outlined.
- Slicing (Phase 2): `fixed_layers` and `adaptive_layers` (cusp-height
  method) plan layers; `slice_mesh` intersects each layer's plane with the
  mesh and chains the crossings into closed loops in parallel; `slice_object`
  unions normal parts and subtracts negative volumes. Overlapping and
  self-intersecting geometry is resolved by the union. A 1M-triangle model
  slices into 550 layers of regions in about 28 ms.
- `Polygon` and `ExPolygon` (outline plus holes) with `union`, `union_each`
  and `difference`, on the pure-Rust `clipper2-rust` engine in nanometre
  integer coordinates. It was chosen after benchmarking it against
  `i_overlay` and the C++ Clipper2 bindings.
- `layerforge slice <file>` prints layers, regions and the sliced volume.
  Layer heights come from flags, then the project settings. `--adaptive`
  turns on adaptive layers and `--svg` draws one layer.
- Creality Print project files: 3MF import reads object and part names,
  part types (modifier, negative volume, support blocker and enforcer),
  per-object and per-part setting overrides, plates, and the project's full
  print settings. 3MF export writes the same project layout. Source-file
  paths stored in projects are dropped on load.
- `Model` now has `plates` and `settings`. Objects are made of `ObjectPart`s,
  each with a `PartKind` and its own settings.
- `layerforge info` shows the printer, process, filament and plate count,
  and lists special parts. `repair` and `cut` work part by part and keep
  plates and settings.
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

- `fill_lines` and `fill_surfaces` take a `LayerPlace` instead of a layer
  index, and `generate_layer_infill` takes the layers.
- Sparse infill leaves out parts narrower than a line, which held only
  stubs. On the Creality door hanger this removed a 0.2 mm strip along
  the walls; it costs one more offset per layer.
- The `walls` benchmark is now `paths` and also times seams and infill.
- `slice_mesh`, `slice_object` and `slice_object_regions` take a
  `resolution` argument; pass `Coord::default()` to keep every point.
- The overhang angle is now a parameter of `classify_layers` instead of a
  field of `ShellSettings`.
- `ModelObject` holds `parts` instead of a single `mesh`; use
  `ModelObject::from_mesh` and `ModelObject::printable_mesh`.
- 3MF export uses the Creality/Bambu project layout (one model part per
  object, Production extension).
- `IoError::Write` is now `IoError::Io` and covers reads too.
- `TriangleMesh::new` rejects meshes with more than `u32::MAX` corners.
- Repository files use LF line endings on every platform (`.gitattributes`).
