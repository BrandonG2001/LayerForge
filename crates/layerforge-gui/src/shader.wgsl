// The 3D view's shaders: shaded model triangles and the bed's grid lines.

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
