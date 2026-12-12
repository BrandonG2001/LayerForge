// The 3D view's shaders: shaded model triangles, the bed's grid lines and
// the layer preview's printed lines.

struct Uniforms {
    view_projection: mat4x4<f32>,
    // Extra transform of the selected object while it is dragged; the
    // identity otherwise. A turn and an even scale, so it maps normals
    // too once they are normalised again.
    moving: mat4x4<f32>,
    // Camera position in mm; w is unused.
    eye: vec4<f32>,
    part_colour: vec4<f32>,
    selected_colour: vec4<f32>,
    grid_colour: vec4<f32>,
    // The selected object's index, or 0xffffffff for none.
    selected: u32,
}

@group(0) @binding(0) var<uniform> uniforms: Uniforms;

struct MeshOutput {
    @builtin(position) clip: vec4<f32>,
    @location(0) world: vec3<f32>,
    @location(1) normal: vec3<f32>,
    @location(2) @interpolate(flat) object: u32,
}

@vertex
fn vs_mesh(
    @location(0) position: vec3<f32>,
    @location(1) normal: vec3<f32>,
    @location(2) object: u32,
) -> MeshOutput {
    var world = position;
    var turned = normal;
    if object == uniforms.selected {
        world = (uniforms.moving * vec4<f32>(position, 1.0)).xyz;
        turned = normalize((uniforms.moving * vec4<f32>(normal, 0.0)).xyz);
    }
    var output: MeshOutput;
    output.clip = uniforms.view_projection * vec4<f32>(world, 1.0);
    output.world = world;
    output.normal = turned;
    output.object = object;
    return output;
}

@fragment
fn fs_mesh(input: MeshOutput) -> @location(0) vec4<f32> {
    // A headlight: faces turned to the camera are brightest, and both
    // sides are lit so open meshes still read.
    let to_eye = normalize(uniforms.eye.xyz - input.world);
    let light = abs(dot(input.normal, to_eye));
    let base = select(
        uniforms.part_colour.rgb,
        uniforms.selected_colour.rgb,
        input.object == uniforms.selected,
    );
    return vec4<f32>(base * (0.3 + 0.7 * light), 1.0);
}

@vertex
fn vs_line(@location(0) position: vec3<f32>) -> @builtin(position) vec4<f32> {
    return uniforms.view_projection * vec4<f32>(position, 1.0);
}

@fragment
fn fs_line() -> @location(0) vec4<f32> {
    return uniforms.grid_colour;
}

struct PathOutput {
    @builtin(position) clip: vec4<f32>,
    @location(0) world: vec3<f32>,
    @location(1) normal: vec3<f32>,
    @location(2) colour: vec3<f32>,
}

// One printed move, drawn as a tube of four faces round the line: its
// cross-section is a diamond as wide as the line and as tall as the layer,
// whose top is the nozzle's height. Each instance is one move; its 24
// vertices are the four faces' two triangles each.
@vertex
fn vs_path(
    @builtin(vertex_index) index: u32,
    @location(0) start: vec3<f32>,
    @location(1) width: f32,
    @location(2) finish: vec3<f32>,
    @location(3) height: f32,
    @location(4) colour: vec4<f32>,
) -> PathOutput {
    var output: PathOutput;
    if colour.a == 0.0 {
        // A left-out line: every vertex outside the view, so nothing draws.
        output.clip = vec4<f32>(2.0, 2.0, 2.0, 1.0);
        return output;
    }
    // The diamond's corners clockwise from the top, in half widths across
    // and half heights up; and each face's two triangles as (which of the
    // face's corners, which end of the line).
    var corners = array<vec2<f32>, 4>(
        vec2<f32>(0.0, 1.0),
        vec2<f32>(1.0, 0.0),
        vec2<f32>(0.0, -1.0),
        vec2<f32>(-1.0, 0.0),
    );
    var quad = array<vec2<u32>, 6>(
        vec2<u32>(0u, 0u),
        vec2<u32>(1u, 0u),
        vec2<u32>(0u, 1u),
        vec2<u32>(0u, 1u),
        vec2<u32>(1u, 0u),
        vec2<u32>(1u, 1u),
    );
    let face = index / 6u;
    let pick = quad[index % 6u];
    let half = vec2<f32>(width, height) * 0.5;
    let first = corners[face] * half;
    let second = corners[(face + 1u) % 4u] * half;
    let corner = select(first, second, pick.x == 1u);

    let along = finish - start;
    let direction = along / max(length(along), 1e-6);
    var across = cross(direction, vec3<f32>(0.0, 0.0, 1.0));
    if length(across) < 1e-4 {
        // A vertical move: any horizontal direction will do.
        across = vec3<f32>(1.0, 0.0, 0.0);
    }
    across = normalize(across);
    let up = cross(across, direction);
    // The ends reach half a width past each point, so the joints between
    // moves close up.
    let end = select(start - direction * half.x, finish + direction * half.x, pick.y == 1u);
    let centre = end - up * half.y;
    let world = centre + across * corner.x + up * corner.y;
    // The face's outward normal: its edge turned a quarter turn outwards,
    // as the corners run clockwise.
    let edge = second - first;
    let outward = normalize(vec2<f32>(-edge.y, edge.x));

    output.clip = uniforms.view_projection * vec4<f32>(world, 1.0);
    output.world = world;
    output.normal = across * outward.x + up * outward.y;
    // Colours arrive sRGB-encoded; lighting works in linear light.
    output.colour = pow(colour.rgb, vec3<f32>(2.2));
    return output;
}

@fragment
fn fs_path(input: PathOutput) -> @location(0) vec4<f32> {
    let to_eye = normalize(uniforms.eye.xyz - input.world);
    let light = max(dot(normalize(input.normal), to_eye), 0.0);
    return vec4<f32>(input.colour * (0.35 + 0.65 * light), 1.0);
}
