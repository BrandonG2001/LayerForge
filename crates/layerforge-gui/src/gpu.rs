//! Draws the 3D view with wgpu into an offscreen texture that egui then
//! shows as an image: 4x multisampled with its own depth buffer, apart from
//! egui's render pass.

use eframe::egui::{Rgba, TextureId};
use eframe::egui_wgpu::RenderState;
use eframe::wgpu;
use eframe::wgpu::util::DeviceExt;
use layerforge_core::glam::{Mat4, Vec3};

use crate::preview::PathInstance;
use crate::scene::{LineVertex, MeshVertex};
use crate::theme::Theme;

/// Samples per pixel; WebGPU guarantees 4 for these formats everywhere.
const SAMPLE_COUNT: u32 = 4;
/// The format drawn in: sRGB, so the shaders work in linear colour and the
/// GPU encodes it on writing.
const COLOUR_FORMAT: wgpu::TextureFormat = wgpu::TextureFormat::Rgba8UnormSrgb;
/// The same bytes as egui reads them: egui expects textures that are
/// already gamma-encoded and does no decoding of its own.
const SAMPLED_FORMAT: wgpu::TextureFormat = wgpu::TextureFormat::Rgba8Unorm;
const DEPTH_FORMAT: wgpu::TextureFormat = wgpu::TextureFormat::Depth32Float;
/// The uniform's `selected` when nothing is selected.
const NO_SELECTION: u32 = u32::MAX;
/// Printed parts, linear RGB: a light blue gray.
const PART_COLOUR: [f32; 4] = [0.45, 0.55, 0.68, 1.0];
/// Vertices of one move's tube: four faces of two triangles.
const PATH_VERTICES: u32 = 24;
/// The selected object, linear RGB: orange.
const SELECTED_COLOUR: [f32; 4] = [0.95, 0.42, 0.08, 1.0];

/// The uniform block of `shader.wgsl`, field for field.
#[derive(Debug, Clone, Copy, bytemuck::Pod, bytemuck::Zeroable)]
#[repr(C)]
struct Uniforms {
    view_projection: [[f32; 4]; 4],
    moving: [[f32; 4]; 4],
    eye: [f32; 4],
    part_colour: [f32; 4],
    selected_colour: [f32; 4],
    grid_colour: [f32; 4],
    selected: u32,
    // WGSL rounds a uniform struct up to a multiple of 16 bytes.
    padding: [u32; 3],
}

/// What one frame of the 3D view shows.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct FrameView {
    /// Size in physical pixels.
    pub size: [u32; 2],
    /// World to clip space, from the camera.
    pub view_projection: Mat4,
    /// The camera's position in mm, for lighting.
    pub eye: Vec3,
    /// The highlighted object.
    pub selected: Option<u32>,
    /// Where the selected object is being dragged, from where its
    /// vertices were last built; the identity when it is not.
    pub moving: Mat4,
    /// The interface theme, for the background and grid colours.
    pub theme: Theme,
    /// In the layer preview, the printed moves to draw as the first and
    /// one past the last instance, drawn in place of the model; `None`
    /// draws the model.
    pub paths: Option<(u32, u32)>,
}

/// A vertex buffer and how many vertices it holds.
struct VertexBuffer {
    buffer: wgpu::Buffer,
    count: u32,
}

/// The layer preview's moves: their shapes and colours, one each per
/// instance.
struct PathBuffers {
    shapes: wgpu::Buffer,
    colours: wgpu::Buffer,
    count: u32,
}

/// The textures one frame is drawn into, at one size.
struct Target {
    size: [u32; 2],
    multisampled: wgpu::TextureView,
    /// The single-sample texture egui shows; the samples resolve into it.
    resolved: wgpu::TextureView,
    depth: wgpu::TextureView,
    texture_id: TextureId,
}

/// The 3D view's GPU state: pipelines, buffers and the offscreen target.
pub struct SceneRenderer {
    render_state: RenderState,
    mesh_pipeline: wgpu::RenderPipeline,
    line_pipeline: wgpu::RenderPipeline,
    path_pipeline: wgpu::RenderPipeline,
    uniforms: wgpu::Buffer,
    bind_group: wgpu::BindGroup,
    mesh: Option<VertexBuffer>,
    bed: Option<VertexBuffer>,
    paths: Option<PathBuffers>,
    target: Option<Target>,
}

impl SceneRenderer {
    /// Compile the shaders and build the pipelines on eframe's device.
    ///
    /// # Arguments
    ///
    /// * `render_state` - eframe's wgpu device, queue and egui renderer.
    ///
    /// # Returns
    ///
    /// A renderer with nothing to draw yet.
    #[must_use]
    pub fn new(render_state: &RenderState) -> Self {
        let device = &render_state.device;
        let module = device.create_shader_module(wgpu::include_wgsl!("shader.wgsl"));
        let uniforms = device.create_buffer(&wgpu::BufferDescriptor {
            label: Some("view uniforms"),
            size: std::mem::size_of::<Uniforms>() as u64,
            usage: wgpu::BufferUsages::UNIFORM | wgpu::BufferUsages::COPY_DST,
            mapped_at_creation: false,
        });
        let bind_group_layout = device.create_bind_group_layout(&wgpu::BindGroupLayoutDescriptor {
            label: Some("view uniforms"),
            entries: &[wgpu::BindGroupLayoutEntry {
                binding: 0,
                visibility: wgpu::ShaderStages::VERTEX_FRAGMENT,
                ty: wgpu::BindingType::Buffer {
                    ty: wgpu::BufferBindingType::Uniform,
                    has_dynamic_offset: false,
                    min_binding_size: None,
                },
                count: None,
            }],
        });
        let bind_group = device.create_bind_group(&wgpu::BindGroupDescriptor {
            label: Some("view uniforms"),
            layout: &bind_group_layout,
            entries: &[wgpu::BindGroupEntry {
                binding: 0,
                resource: uniforms.as_entire_binding(),
            }],
        });
        let layout = device.create_pipeline_layout(&wgpu::PipelineLayoutDescriptor {
            label: Some("3D view"),
            bind_group_layouts: &[Some(&bind_group_layout)],
            immediate_size: 0,
        });
        let mesh_layout = wgpu::VertexBufferLayout {
            array_stride: std::mem::size_of::<MeshVertex>() as u64,
            step_mode: wgpu::VertexStepMode::Vertex,
            attributes: &wgpu::vertex_attr_array![0 => Float32x3, 1 => Float32x3, 2 => Uint32],
        };
        let line_layout = wgpu::VertexBufferLayout {
            array_stride: std::mem::size_of::<LineVertex>() as u64,
            step_mode: wgpu::VertexStepMode::Vertex,
            attributes: &wgpu::vertex_attr_array![0 => Float32x3],
        };
        // One step per instance: every vertex of a move's tube reads the
        // same shape and colour.
        let path_shape_layout = wgpu::VertexBufferLayout {
            array_stride: std::mem::size_of::<PathInstance>() as u64,
            step_mode: wgpu::VertexStepMode::Instance,
            attributes: &wgpu::vertex_attr_array![
                0 => Float32x3, 1 => Float32, 2 => Float32x3, 3 => Float32
            ],
        };
        let path_colour_layout = wgpu::VertexBufferLayout {
            array_stride: std::mem::size_of::<[u8; 4]>() as u64,
            step_mode: wgpu::VertexStepMode::Instance,
            attributes: &wgpu::vertex_attr_array![4 => Unorm8x4],
        };
        let triangles = wgpu::PrimitiveTopology::TriangleList;
        let pipeline = |name, layouts: &[Option<wgpu::VertexBufferLayout<'_>>], topology| {
            pipeline(device, &layout, &module, (name, layouts, topology))
        };
        Self {
            mesh_pipeline: pipeline("mesh", &[Some(mesh_layout)], triangles),
            line_pipeline: pipeline(
                "line",
                &[Some(line_layout)],
                wgpu::PrimitiveTopology::LineList,
            ),
            path_pipeline: pipeline(
                "path",
                &[Some(path_shape_layout), Some(path_colour_layout)],
                triangles,
            ),
            render_state: render_state.clone(),
            uniforms,
            bind_group,
            mesh: None,
            bed: None,
            paths: None,
            target: None,
        }
    }

    /// Replace the model's triangles.
    ///
    /// # Arguments
    ///
    /// * `vertices` - Three per triangle, from `scene::model_vertices`.
    pub fn set_mesh(&mut self, vertices: &[MeshVertex]) {
        self.mesh = self.vertex_buffer("model", vertices);
    }

    /// Replace the bed's grid lines.
    ///
    /// # Arguments
    ///
    /// * `vertices` - Two per line, from `scene::bed_lines`.
    pub fn set_bed(&mut self, vertices: &[LineVertex]) {
        self.bed = self.vertex_buffer("bed", vertices);
    }

    /// Replace the layer preview's moves.
    ///
    /// # Arguments
    ///
    /// * `shapes` - One per move, from `preview::path_instances`.
    /// * `colours` - One per move, from `Preview::colours`.
    pub fn set_paths(&mut self, shapes: &[PathInstance], colours: &[[u8; 4]]) {
        self.paths = self
            .vertex_buffer("path shapes", shapes)
            .zip(self.vertex_buffer("path colours", colours))
            .map(|(shapes, colours)| PathBuffers {
                count: shapes.count.min(colours.count),
                shapes: shapes.buffer,
                colours: colours.buffer,
            });
    }

    /// Recolour the layer preview's moves in place.
    ///
    /// # Arguments
    ///
    /// * `colours` - One per move, as many as [`SceneRenderer::set_paths`]
    ///   was given; other counts are ignored.
    pub fn set_path_colours(&mut self, colours: &[[u8; 4]]) {
        if let Some(paths) = &self.paths
            && u32::try_from(colours.len()) == Ok(paths.count)
        {
            self.render_state
                .queue
                .write_buffer(&paths.colours, 0, bytemuck::cast_slice(colours));
        }
    }

    /// Forget the layer preview's moves.
    pub fn clear_paths(&mut self) {
        self.paths = None;
    }

    /// Draw a frame and hand back the texture egui shows it with.
    ///
    /// # Arguments
    ///
    /// * `view` - Size, camera, selection and theme of the frame.
    ///
    /// # Returns
    ///
    /// The egui texture holding the frame; it stays the same until the
    /// size changes.
    pub fn render(&mut self, view: &FrameView) -> TextureId {
        let limit = self.render_state.device.limits().max_texture_dimension_2d;
        let size = view.size.map(|side| side.clamp(1, limit));
        // `take` moves the target out of `self` so it can be kept or
        // replaced without borrowing `self` twice.
        let target = match self.target.take() {
            Some(target) if target.size == size => target,
            old => self.create_target(size, old.map(|old| old.texture_id)),
        };
        let uniforms = uniforms(view);
        let RenderState { device, queue, .. } = &self.render_state;
        queue.write_buffer(&self.uniforms, 0, bytemuck::bytes_of(&uniforms));
        let mut encoder = device.create_command_encoder(&wgpu::CommandEncoderDescriptor {
            label: Some("3D view"),
        });
        {
            let mut pass = encoder.begin_render_pass(&wgpu::RenderPassDescriptor {
                label: Some("3D view"),
                color_attachments: &[Some(wgpu::RenderPassColorAttachment {
                    view: &target.multisampled,
                    depth_slice: None,
                    resolve_target: Some(&target.resolved),
                    ops: wgpu::Operations {
                        load: wgpu::LoadOp::Clear(clear_colour(view.theme)),
                        store: wgpu::StoreOp::Discard,
                    },
                })],
                depth_stencil_attachment: Some(wgpu::RenderPassDepthStencilAttachment {
                    view: &target.depth,
                    depth_ops: Some(wgpu::Operations {
                        load: wgpu::LoadOp::Clear(1.0),
                        store: wgpu::StoreOp::Discard,
                    }),
                    stencil_ops: None,
                }),
                timestamp_writes: None,
                occlusion_query_set: None,
                multiview_mask: None,
            });
            pass.set_bind_group(0, &self.bind_group, &[]);
            let mesh = if view.paths.is_some() {
                None
            } else {
                self.mesh.as_ref()
            };
            for (pipeline, buffer) in [
                (&self.line_pipeline, self.bed.as_ref()),
                (&self.mesh_pipeline, mesh),
            ] {
                if let Some(buffer) = buffer {
                    pass.set_pipeline(pipeline);
                    pass.set_vertex_buffer(0, buffer.buffer.slice(..));
                    pass.draw(0..buffer.count, 0..1);
                }
            }
            if let (Some((first, end)), Some(paths)) = (view.paths, &self.paths) {
                pass.set_pipeline(&self.path_pipeline);
                pass.set_vertex_buffer(0, paths.shapes.slice(..));
                pass.set_vertex_buffer(1, paths.colours.slice(..));
                pass.draw(0..PATH_VERTICES, first..end.min(paths.count));
            }
        }
        queue.submit([encoder.finish()]);
        let texture_id = target.texture_id;
        self.target = Some(target);
        texture_id
    }

    /// Make the textures for a frame size, and point egui's texture at the
    /// new resolved one: the old texture's id when there is one, so egui's
    /// image keeps working, else a newly registered id.
    fn create_target(&self, size: [u32; 2], texture_id: Option<TextureId>) -> Target {
        let device = &self.render_state.device;
        let texture = |label, format, sample_count, usage, view_formats: &[wgpu::TextureFormat]| {
            device.create_texture(&wgpu::TextureDescriptor {
                label: Some(label),
                size: wgpu::Extent3d {
                    width: size[0],
                    height: size[1],
                    depth_or_array_layers: 1,
                },
                mip_level_count: 1,
                sample_count,
                dimension: wgpu::TextureDimension::D2,
                format,
                usage,
                view_formats,
            })
        };
        let attachment = wgpu::TextureUsages::RENDER_ATTACHMENT;
        let view =
            |texture: &wgpu::Texture| texture.create_view(&wgpu::TextureViewDescriptor::default());
        let multisampled = view(&texture(
            "3D view samples",
            COLOUR_FORMAT,
            SAMPLE_COUNT,
            attachment,
            &[],
        ));
        let depth = view(&texture(
            "3D view depth",
            DEPTH_FORMAT,
            SAMPLE_COUNT,
            attachment,
            &[],
        ));
        let resolved_texture = texture(
            "3D view",
            COLOUR_FORMAT,
            1,
            attachment | wgpu::TextureUsages::TEXTURE_BINDING,
            &[SAMPLED_FORMAT],
        );
        let resolved = view(&resolved_texture);
        let sampled = resolved_texture.create_view(&wgpu::TextureViewDescriptor {
            format: Some(SAMPLED_FORMAT),
            ..wgpu::TextureViewDescriptor::default()
        });
        let mut renderer = self.render_state.renderer.write();
        let filter = wgpu::FilterMode::Linear;
        let texture_id = match texture_id {
            Some(texture_id) => {
                renderer
                    .update_egui_texture_from_wgpu_texture(device, &sampled, filter, texture_id);
                texture_id
            }
            None => renderer.register_native_texture(device, &sampled, filter),
        };
        Target {
            size,
            multisampled,
            resolved,
            depth,
            texture_id,
        }
    }

    /// Upload vertices to a new buffer, or `None` when there are none.
    fn vertex_buffer<T: bytemuck::Pod>(&self, label: &str, vertices: &[T]) -> Option<VertexBuffer> {
        let count = u32::try_from(vertices.len())
            .ok()
            .filter(|&count| count > 0)?;
        let buffer =
            self.render_state
                .device
                .create_buffer_init(&wgpu::util::BufferInitDescriptor {
                    label: Some(label),
                    contents: bytemuck::cast_slice(vertices),
                    usage: wgpu::BufferUsages::VERTEX,
                });
        Some(VertexBuffer { buffer, count })
    }
}

/// A depth-tested pipeline drawing `shader.wgsl`'s `vs_<name>` and
/// `fs_<name>` entry points as the given primitives.
fn pipeline(
    device: &wgpu::Device,
    layout: &wgpu::PipelineLayout,
    module: &wgpu::ShaderModule,
    (name, buffers, topology): (
        &str,
        &[Option<wgpu::VertexBufferLayout<'_>>],
        wgpu::PrimitiveTopology,
    ),
) -> wgpu::RenderPipeline {
    let (vertex_entry, fragment_entry) = (format!("vs_{name}"), format!("fs_{name}"));
    device.create_render_pipeline(&wgpu::RenderPipelineDescriptor {
        label: Some(name),
        layout: Some(layout),
        vertex: wgpu::VertexState {
            module,
            entry_point: Some(&vertex_entry),
            compilation_options: wgpu::PipelineCompilationOptions::default(),
            buffers,
        },
        primitive: wgpu::PrimitiveState {
            topology,
            ..wgpu::PrimitiveState::default()
        },
        depth_stencil: Some(wgpu::DepthStencilState {
            format: DEPTH_FORMAT,
            depth_write_enabled: Some(true),
            depth_compare: Some(wgpu::CompareFunction::LessEqual),
            stencil: wgpu::StencilState::default(),
            bias: wgpu::DepthBiasState::default(),
        }),
        multisample: wgpu::MultisampleState {
            count: SAMPLE_COUNT,
            ..Default::default()
        },
        fragment: Some(wgpu::FragmentState {
            module,
            entry_point: Some(&fragment_entry),
            compilation_options: wgpu::PipelineCompilationOptions::default(),
            targets: &[Some(COLOUR_FORMAT.into())],
        }),
        multiview_mask: None,
        cache: None,
    })
}

/// The uniform block for a frame.
fn uniforms(view: &FrameView) -> Uniforms {
    // Grid lines a little apart from the background: lighter on dark
    // themes, darker on the light one.
    let grid = if view.theme.visuals().dark_mode {
        0.12
    } else {
        0.35
    };
    Uniforms {
        view_projection: view.view_projection.to_cols_array_2d(),
        moving: view.moving.to_cols_array_2d(),
        eye: view.eye.extend(1.0).to_array(),
        part_colour: PART_COLOUR,
        selected_colour: SELECTED_COLOUR,
        grid_colour: [grid, grid, grid, 1.0],
        selected: view.selected.unwrap_or(NO_SELECTION),
        padding: [0; 3],
    }
}

/// The theme's view background in linear RGB, as the clear colour.
fn clear_colour(theme: Theme) -> wgpu::Color {
    let linear = Rgba::from(theme.viewport_background());
    wgpu::Color {
        r: f64::from(linear.r()),
        g: f64::from(linear.g()),
        b: f64::from(linear.b()),
        a: 1.0,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_uniform_block_matches_the_shader_layout() {
        // 64 for each matrix, 4 x 16 for the vectors, 16 for the
        // selection rounded up.
        assert_eq!(std::mem::size_of::<Uniforms>(), 208);
    }

    #[test]
    fn the_shader_compiles_with_every_entry_point() {
        let module =
            naga::front::wgsl::parse_str(include_str!("shader.wgsl")).expect("shader.wgsl parses");
        naga::valid::Validator::new(
            naga::valid::ValidationFlags::all(),
            naga::valid::Capabilities::empty(),
        )
        .validate(&module)
        .expect("shader.wgsl is valid");

        let entry_points: Vec<&str> = module
            .entry_points
            .iter()
            .map(|entry| entry.name.as_str())
            .collect();
        for name in [
            "vs_mesh", "fs_mesh", "vs_line", "fs_line", "vs_path", "fs_path",
        ] {
            assert!(entry_points.contains(&name), "{name} missing");
        }
    }

    #[test]
    fn nothing_selected_highlights_no_object() {
        let view = FrameView {
            size: [10, 10],
            view_projection: Mat4::IDENTITY,
            eye: Vec3::ONE,
            selected: None,
            moving: Mat4::IDENTITY,
            theme: Theme::Light,
            paths: None,
        };

        assert_eq!(uniforms(&view).selected, NO_SELECTION);
        assert_eq!(
            uniforms(&FrameView {
                selected: Some(2),
                ..view
            })
            .selected,
            2
        );
        assert!(
            uniforms(&view).grid_colour[0]
                > uniforms(&FrameView {
                    theme: Theme::Dark,
                    ..view
                })
                .grid_colour[0]
        );
    }
}
