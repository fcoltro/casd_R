use std::borrow::Cow;
use std::collections::HashMap;
use std::future::Future;
use std::num::NonZeroU64;
use std::sync::Arc;

use eframe::egui::{self, PaintCallbackInfo};
use eframe::egui_wgpu::{self, CallbackResources, CallbackTrait, ScreenDescriptor, wgpu};
use kernel_math::DVec3;

use crate::camera::{MAT4_IDENTITY, Mat4};
use crate::document::{DisplayCache, SceneBody, StudioDoc};
use crate::exact_surface::{self, ExactSurfaces, Lens, MAX_LEVEL};

const MSAA_SAMPLES: u32 = 4;
const UNIFORM_STRIDE: usize = 256;

/// Snapshot of a single body's mesh/edge/cage/comb/CV buffers queued for GPU upload when `doc_rev` changes.
#[derive(Debug, Clone)]
pub struct BodyUpload {
    pub id: u64,
    pub surface_verts: Vec<u8>,
    pub surface_indices: Vec<u8>,
    pub tri_count: u32,
    pub edge_segs: Vec<u8>,
    pub edge_count: u32,
    pub tan_edge_segs: Vec<u8>,
    pub tan_edge_count: u32,
    pub wire_segs: Vec<u8>,
    pub cage_segs: Vec<u8>,
    pub cage_count: u32,
    pub comb_segs: Vec<u8>,
    pub comb_count: u32,
    pub cv_pts: Vec<u8>,
    pub cv_count: u32,
    /// The surfaces themselves, for graphics cards that can draw them without the triangles.
    pub exact: Option<Arc<ExactSurfaces>>,
}

impl BodyUpload {
    /// `before` is what was made for the bodies the last time. What is still right is used again.
    pub fn of(body: &SceneBody, before: &[Self]) -> Self {
        let mut out = Self::from_cache(body.id, &body.cache);
        let same = before.iter().find(|b| {
            b.id == out.id
                && b.surface_verts == out.surface_verts
                && b.edge_segs == out.edge_segs
                && b.cv_pts == out.cv_pts
        });
        out.exact = match same {
            Some(same) => same.exact.clone(),
            None => ExactSurfaces::of(&body.kind, &body.cache).map(Arc::new),
        };
        out
    }

    pub fn from_cache(id: u64, c: &DisplayCache) -> Self {
        let mut sv = Vec::with_capacity(c.positions.len() * 32);
        for (i, &p) in c.positions.iter().enumerate() {
            let n = c.normals.get(i).copied().unwrap_or(DVec3::Z);
            let (k, h) = c.curvatures_kh.get(i).copied().unwrap_or((0.0, 0.0));
            push_f32(&mut sv, p.x as f32);
            push_f32(&mut sv, p.y as f32);
            push_f32(&mut sv, p.z as f32);
            push_f32(&mut sv, n.x as f32);
            push_f32(&mut sv, n.y as f32);
            push_f32(&mut sv, n.z as f32);
            push_f32(&mut sv, k);
            push_f32(&mut sv, h);
        }
        let mut si = Vec::with_capacity(c.triangles.len() * 12);
        let mut wire = Vec::with_capacity(c.triangles.len() * 72);
        for &[a, b, cc] in &c.triangles {
            si.extend_from_slice(&a.to_le_bytes());
            si.extend_from_slice(&b.to_le_bytes());
            si.extend_from_slice(&cc.to_le_bytes());
            if let (Some(&pa), Some(&pb), Some(&pc)) = (
                c.positions.get(a as usize),
                c.positions.get(b as usize),
                c.positions.get(cc as usize),
            ) {
                push_seg(&mut wire, pa, pb);
                push_seg(&mut wire, pb, pc);
                push_seg(&mut wire, pc, pa);
            }
        }
        let edge_segs = pack_segments(&c.edge_lines);
        let tan_edge_segs = pack_segments(&c.seam_lines);
        let cage_segs = pack_segments(&c.cage_lines);
        let comb_segs = pack_segments(&c.comb_lines);
        let cv_pts = pack_points(&c.cv_points);
        Self {
            id,
            surface_verts: sv,
            surface_indices: si,
            tri_count: (c.triangles.len() * 3) as u32,
            edge_count: c.edge_lines.len() as u32,
            edge_segs,
            tan_edge_count: c.seam_lines.len() as u32,
            tan_edge_segs,
            wire_segs: wire,
            cage_count: c.cage_lines.len() as u32,
            cage_segs,
            comb_count: c.comb_lines.len() as u32,
            comb_segs,
            cv_count: c.cv_points.len() as u32,
            cv_pts,
            exact: None,
        }
    }
}

/// Per-body draw parameters for the current frame.
#[derive(Debug, Clone)]
pub struct BodyDrawCmd {
    pub id: u64,
    pub model: Mat4,
    pub color: [f32; 3],
    pub alpha: f32,
    /// Physically-based Cook-Torrance GGX shading parameters `[metallic, roughness, clearcoat, env_strength]`.
    pub pbr_params: [f32; 4],
    pub sel_state: i32,
    pub is_curve: bool,
    pub is_polygon: bool,
    pub edge_color: [f32; 4],
    pub edge_width: f32,
    pub draw_edges: bool,
    pub tan_edge_color: [f32; 4],
    pub tan_edge_width: f32,
    pub draw_tangent_edges: bool,
    pub draw_wire: bool,
    pub draw_cage: bool,
    pub draw_combs: bool,
    pub draw_cvs: bool,
    pub cv_size: f32,
}

/// Dynamic line batch rendered either depth-tested or as a crisp foreground overlay.
#[derive(Debug, Clone)]
pub struct DynamicLineBatch {
    pub segments: Vec<[DVec3; 2]>,
    pub model: Mat4,
    pub color: [f32; 4],
    pub width_px: f32,
    pub depth_test: bool,
}

/// Dynamic point batch rendered as anti-aliased screen-space circular handles.
#[derive(Debug, Clone)]
pub struct DynamicPointBatch {
    pub points: Vec<DVec3>,
    pub color: [f32; 4],
    pub size_px: f32,
}

/// A triangle with its own colors, for the cut faces of a section.
#[derive(Debug, Clone, Copy)]
pub struct DynamicColorTri {
    pub positions: [DVec3; 3],
    pub normal: DVec3,
    pub colors: [[f32; 4]; 3],
}

/// Marks the id of a body of the live preview.
pub const PREVIEW_ID: u64 = 1 << 63;

/// Complete immutable per-frame render description passed to `egui_wgpu::Callback`.
#[derive(Debug, Clone)]
pub struct ViewportFrame {
    pub doc_rev: u64,
    pub uploads: Option<Arc<Vec<BodyUpload>>>,
    /// Bodies of the live preview with their number. They are drawn by commands whose id has
    /// [`PREVIEW_ID`] set.
    pub preview: Option<(u64, Arc<Vec<BodyUpload>>)>,
    pub vp: Mat4,
    pub eye: [f32; 3],
    pub shader_mode: i32,
    pub rep_mode: bool,
    pub xray: bool,
    pub mat_tint: [f32; 3],
    pub clip_axis: i32,
    pub clip_pos: f32,
    pub clip_sign: f32,
    pub draft_min_deg: f32,
    pub zebra_freq: f32,
    pub zebra_angle_deg: f32,
    pub curv_gain: f32,
    pub isophote_freq: f32,
    pub backdrop_center: [f32; 3],
    pub backdrop_edge: [f32; 3],
    pub grid_color: [f32; 4],
    pub shadow_disk: [f32; 4],
    pub bodies: Vec<BodyDrawCmd>,
    pub dyn_color_tris: Vec<DynamicColorTri>,
    pub dyn_lines: Vec<DynamicLineBatch>,
    pub dyn_points: Vec<DynamicPointBatch>,
}

/// Builds GPU upload snapshots for every body in `doc`.
pub fn build_doc_uploads(doc: &StudioDoc, before: &[BodyUpload]) -> Arc<Vec<BodyUpload>> {
    Arc::new(
        doc.bodies
            .iter()
            .map(|b| BodyUpload::of(b, before))
            .collect(),
    )
}

/// Creates the `egui::PaintCallback` that renders the full 3D CAD viewport via `wgpu`.
pub fn viewport_paint_callback(rect: egui::Rect, frame: ViewportFrame) -> egui::PaintCallback {
    egui_wgpu::Callback::new_paint_callback(rect, ViewportCallback { frame })
}

/// Initializes persistent `wgpu` pipelines & static grid buffers inside `egui_wgpu::CallbackResources`.
pub fn init_viewport_renderer(render_state: &egui_wgpu::RenderState) {
    let device = &render_state.device;
    let queue = &render_state.queue;
    let renderer = CadGpuRenderer::new(device, queue, render_state.target_format);
    render_state
        .renderer
        .write()
        .callback_resources
        .insert(renderer);
}

struct ViewportCallback {
    frame: ViewportFrame,
}

impl CallbackTrait for ViewportCallback {
    fn prepare(
        &self,
        device: &wgpu::Device,
        queue: &wgpu::Queue,
        screen_descriptor: &ScreenDescriptor,
        egui_encoder: &mut wgpu::CommandEncoder,
        callback_resources: &mut CallbackResources,
    ) -> Vec<wgpu::CommandBuffer> {
        let Some(gpu) = callback_resources.get_mut::<CadGpuRenderer>() else {
            return Vec::new();
        };
        let w = screen_descriptor.size_in_pixels[0].max(1);
        let h = screen_descriptor.size_in_pixels[1].max(1);
        gpu.render_offscreen(device, queue, egui_encoder, w, h, &self.frame);
        Vec::new()
    }

    fn paint(
        &self,
        _info: PaintCallbackInfo,
        render_pass: &mut wgpu::RenderPass<'static>,
        callback_resources: &CallbackResources,
    ) {
        if let Some(gpu) = callback_resources.get::<CadGpuRenderer>() {
            gpu.blit_to_egui(render_pass);
        }
    }
}

struct GpuBodyBuffers {
    surf_vb: Option<wgpu::Buffer>,
    surf_ib: Option<wgpu::Buffer>,
    tri_count: u32,
    edge_vb: Option<wgpu::Buffer>,
    edge_count: u32,
    tan_edge_vb: Option<wgpu::Buffer>,
    tan_edge_count: u32,
    wire_vb: Option<wgpu::Buffer>,
    wire_count: u32,
    cage_vb: Option<wgpu::Buffer>,
    cage_count: u32,
    comb_vb: Option<wgpu::Buffer>,
    comb_count: u32,
    cv_vb: Option<wgpu::Buffer>,
    cv_count: u32,
    exact: Option<GpuExact>,
}

impl GpuBodyBuffers {
    /// The part of the triangles that is drawn.
    fn triangles(&self) -> std::ops::Range<u32> {
        self.exact
            .as_ref()
            .map_or(0..self.tri_count, |e| e.rest.clone())
    }
}

/// The exact surfaces of a body on the graphics card.
struct GpuExact {
    surfaces: Arc<ExactSurfaces>,
    group: wgpu::BindGroup,
    /// The triangles that are still drawn.
    rest: std::ops::Range<u32>,
}

/// Cells drawn with the same grid.
struct ExactDraw {
    body: u64,
    slot: u32,
    is_blend: bool,
    level: u32,
    cells: std::ops::Range<u32>,
}

/// What draws exact surfaces. Needs storage buffers, which some old graphics cards do not have.
struct ExactPipelines {
    opaque: wgpu::RenderPipeline,
    blend: wgpu::RenderPipeline,
    layout: wgpu::BindGroupLayout,
    /// Triangles of the grid of each level.
    grids: Vec<(wgpu::Buffer, u32)>,
    instances: wgpu::Buffer,
    cap_bytes: usize,
}

impl ExactPipelines {
    fn draw(
        &self,
        pass: &mut wgpu::RenderPass<'_>,
        draw: &ExactDraw,
        body: &GpuExact,
        uniforms: &wgpu::BindGroup,
    ) {
        let (grid, count) = &self.grids[draw.level as usize];
        pass.set_bind_group(0, uniforms, &[draw.slot * UNIFORM_STRIDE as u32]);
        pass.set_bind_group(1, &body.group, &[]);
        pass.set_vertex_buffer(0, self.instances.slice(..));
        pass.set_index_buffer(grid.slice(..), wgpu::IndexFormat::Uint32);
        pass.draw_indexed(0..*count, 0, draw.cells.clone());
    }
}

struct OffscreenTargets {
    width: u32,
    height: u32,
    msaa_color_view: wgpu::TextureView,
    #[cfg_attr(not(test), expect(dead_code, reason = "tests read it back"))]
    resolved: wgpu::Texture,
    resolved_view: wgpu::TextureView,
    depth_view: wgpu::TextureView,
    blit_bg: wgpu::BindGroup,
}

struct CadGpuRenderer {
    // Pipelines
    backdrop_pipeline: wgpu::RenderPipeline,
    floor_pipeline: wgpu::RenderPipeline,
    surf_opaque_pipeline: wgpu::RenderPipeline,
    surf_blend_pipeline: wgpu::RenderPipeline,
    exact: Option<ExactPipelines>,
    color_mesh_pipeline: wgpu::RenderPipeline,
    line_depth_pipeline: wgpu::RenderPipeline,
    line_overlay_pipeline: wgpu::RenderPipeline,
    point_overlay_pipeline: wgpu::RenderPipeline,
    blit_pipeline: wgpu::RenderPipeline,
    // Shared dynamic uniform layouts & growing staging buffers
    backdrop_ub: wgpu::Buffer,
    backdrop_bg: wgpu::BindGroup,
    floor_ub: wgpu::Buffer,
    floor_bg: wgpu::BindGroup,
    color_mesh_ub: wgpu::Buffer,
    color_mesh_bg: wgpu::BindGroup,
    surf_bgl: wgpu::BindGroupLayout,
    line_bgl: wgpu::BindGroupLayout,
    point_bgl: wgpu::BindGroupLayout,
    blit_bgl: wgpu::BindGroupLayout,
    blit_sampler: wgpu::Sampler,
    surf_ub: wgpu::Buffer,
    surf_bg: wgpu::BindGroup,
    surf_cap_slots: usize,
    line_ub: wgpu::Buffer,
    line_bg: wgpu::BindGroup,
    line_cap_slots: usize,
    point_ub: wgpu::Buffer,
    point_bg: wgpu::BindGroup,
    point_cap_slots: usize,
    // Static vertical Z axis
    axis_z_vb: wgpu::Buffer,
    // Dynamic per-frame color mesh, line & point vertex buffers
    dyn_mesh_vb: wgpu::Buffer,
    dyn_mesh_cap_bytes: usize,
    dyn_line_vb: wgpu::Buffer,
    dyn_line_cap_bytes: usize,
    dyn_point_vb: wgpu::Buffer,
    dyn_point_cap_bytes: usize,
    // Cached scene body GPU buffers
    uploaded_rev: u64,
    /// Number of the live preview in `bodies`, 0 for none.
    uploaded_preview: u64,
    bodies: HashMap<u64, GpuBodyBuffers>,
    targets: Option<OffscreenTargets>,
}

impl CadGpuRenderer {
    fn new(
        device: &wgpu::Device,
        queue: &wgpu::Queue,
        egui_target_format: wgpu::TextureFormat,
    ) -> Self {
        let color_fmt = wgpu::TextureFormat::Rgba8Unorm;
        let depth_fmt = wgpu::TextureFormat::Depth32Float;

        let shader_backdrop = device.create_shader_module(wgpu::ShaderModuleDescriptor {
            label: Some("aether_backdrop_wgsl"),
            source: wgpu::ShaderSource::Wgsl(Cow::Borrowed(WGSL_BACKDROP)),
        });
        let shader_floor = device.create_shader_module(wgpu::ShaderModuleDescriptor {
            label: Some("aether_floor_wgsl"),
            source: wgpu::ShaderSource::Wgsl(Cow::Borrowed(WGSL_FLOOR)),
        });
        let shader_surf = device.create_shader_module(wgpu::ShaderModuleDescriptor {
            label: Some("aether_surface_wgsl"),
            source: wgpu::ShaderSource::Wgsl(Cow::Borrowed(WGSL_SURFACE)),
        });
        let shader_color_mesh = device.create_shader_module(wgpu::ShaderModuleDescriptor {
            label: Some("aether_color_mesh_wgsl"),
            source: wgpu::ShaderSource::Wgsl(Cow::Borrowed(WGSL_COLOR_MESH)),
        });
        let shader_line = device.create_shader_module(wgpu::ShaderModuleDescriptor {
            label: Some("aether_thick_line_wgsl"),
            source: wgpu::ShaderSource::Wgsl(Cow::Borrowed(WGSL_THICK_LINE)),
        });
        let shader_point = device.create_shader_module(wgpu::ShaderModuleDescriptor {
            label: Some("aether_point_wgsl"),
            source: wgpu::ShaderSource::Wgsl(Cow::Borrowed(WGSL_POINT)),
        });
        let shader_blit = device.create_shader_module(wgpu::ShaderModuleDescriptor {
            label: Some("aether_blit_wgsl"),
            source: wgpu::ShaderSource::Wgsl(Cow::Borrowed(WGSL_BLIT)),
        });

        let make_dyn_ub_bgl = |label: &str, min_size: u64| {
            device.create_bind_group_layout(&wgpu::BindGroupLayoutDescriptor {
                label: Some(label),
                entries: &[wgpu::BindGroupLayoutEntry {
                    binding: 0,
                    visibility: wgpu::ShaderStages::VERTEX_FRAGMENT,
                    ty: wgpu::BindingType::Buffer {
                        ty: wgpu::BufferBindingType::Uniform,
                        has_dynamic_offset: true,
                        min_binding_size: NonZeroU64::new(min_size),
                    },
                    count: None,
                }],
            })
        };

        let surf_bgl = make_dyn_ub_bgl("surf_bgl", 224);
        let line_bgl = make_dyn_ub_bgl("line_bgl", 160);
        let point_bgl = make_dyn_ub_bgl("point_bgl", 160);

        let blit_bgl = device.create_bind_group_layout(&wgpu::BindGroupLayoutDescriptor {
            label: Some("blit_bgl"),
            entries: &[
                wgpu::BindGroupLayoutEntry {
                    binding: 0,
                    visibility: wgpu::ShaderStages::FRAGMENT,
                    ty: wgpu::BindingType::Texture {
                        sample_type: wgpu::TextureSampleType::Float { filterable: true },
                        view_dimension: wgpu::TextureViewDimension::D2,
                        multisampled: false,
                    },
                    count: None,
                },
                wgpu::BindGroupLayoutEntry {
                    binding: 1,
                    visibility: wgpu::ShaderStages::FRAGMENT,
                    ty: wgpu::BindingType::Sampler(wgpu::SamplerBindingType::Filtering),
                    count: None,
                },
            ],
        });

        let blit_sampler = device.create_sampler(&wgpu::SamplerDescriptor {
            label: Some("blit_sampler"),
            mag_filter: wgpu::FilterMode::Linear,
            min_filter: wgpu::FilterMode::Linear,
            ..Default::default()
        });

        let msaa = wgpu::MultisampleState {
            count: MSAA_SAMPLES,
            mask: !0,
            alpha_to_coverage_enabled: false,
        };

        // 1. Backdrop radial vignette pipeline (theme-aware center/edge gradient uniform)
        let backdrop_bgl = device.create_bind_group_layout(&wgpu::BindGroupLayoutDescriptor {
            label: Some("backdrop_bgl"),
            entries: &[wgpu::BindGroupLayoutEntry {
                binding: 0,
                visibility: wgpu::ShaderStages::FRAGMENT,
                ty: wgpu::BindingType::Buffer {
                    ty: wgpu::BufferBindingType::Uniform,
                    has_dynamic_offset: false,
                    min_binding_size: NonZeroU64::new(32),
                },
                count: None,
            }],
        });
        let backdrop_ub = device.create_buffer(&wgpu::BufferDescriptor {
            label: Some("backdrop_ub"),
            size: 32,
            usage: wgpu::BufferUsages::UNIFORM | wgpu::BufferUsages::COPY_DST,
            mapped_at_creation: false,
        });
        let backdrop_bg = device.create_bind_group(&wgpu::BindGroupDescriptor {
            label: Some("backdrop_bg"),
            layout: &backdrop_bgl,
            entries: &[wgpu::BindGroupEntry {
                binding: 0,
                resource: backdrop_ub.as_entire_binding(),
            }],
        });
        let backdrop_pl = device.create_pipeline_layout(&wgpu::PipelineLayoutDescriptor {
            label: Some("backdrop_pl"),
            bind_group_layouts: &[Some(&backdrop_bgl)],
            immediate_size: 0,
        });
        let backdrop_pipeline = device.create_render_pipeline(&wgpu::RenderPipelineDescriptor {
            label: Some("backdrop_pipe"),
            layout: Some(&backdrop_pl),
            vertex: wgpu::VertexState {
                module: &shader_backdrop,
                entry_point: Some("vs_main"),
                buffers: &[],
                compilation_options: wgpu::PipelineCompilationOptions::default(),
            },
            primitive: wgpu::PrimitiveState::default(),
            depth_stencil: Some(wgpu::DepthStencilState {
                format: depth_fmt,
                depth_write_enabled: Some(false),
                depth_compare: Some(wgpu::CompareFunction::Always),
                stencil: wgpu::StencilState::default(),
                bias: wgpu::DepthBiasState::default(),
            }),
            multisample: msaa,
            fragment: Some(wgpu::FragmentState {
                module: &shader_backdrop,
                entry_point: Some("fs_main"),
                targets: &[Some(wgpu::ColorTargetState {
                    format: color_fmt,
                    blend: None,
                    write_mask: wgpu::ColorWrites::ALL,
                })],
                compilation_options: wgpu::PipelineCompilationOptions::default(),
            }),
            multiview_mask: None,
            cache: None,
        });

        // 1b. Procedural infinite anti-aliased multi-scale studio floor grid + soft contact shadow
        let floor_bgl = device.create_bind_group_layout(&wgpu::BindGroupLayoutDescriptor {
            label: Some("floor_bgl"),
            entries: &[wgpu::BindGroupLayoutEntry {
                binding: 0,
                visibility: wgpu::ShaderStages::VERTEX_FRAGMENT,
                ty: wgpu::BindingType::Buffer {
                    ty: wgpu::BufferBindingType::Uniform,
                    has_dynamic_offset: false,
                    min_binding_size: NonZeroU64::new(112),
                },
                count: None,
            }],
        });
        let floor_ub = device.create_buffer(&wgpu::BufferDescriptor {
            label: Some("floor_ub"),
            size: 112,
            usage: wgpu::BufferUsages::UNIFORM | wgpu::BufferUsages::COPY_DST,
            mapped_at_creation: false,
        });
        let floor_bg = device.create_bind_group(&wgpu::BindGroupDescriptor {
            label: Some("floor_bg"),
            layout: &floor_bgl,
            entries: &[wgpu::BindGroupEntry {
                binding: 0,
                resource: floor_ub.as_entire_binding(),
            }],
        });
        let floor_pl = device.create_pipeline_layout(&wgpu::PipelineLayoutDescriptor {
            label: Some("floor_pl"),
            bind_group_layouts: &[Some(&floor_bgl)],
            immediate_size: 0,
        });
        let floor_pipeline = device.create_render_pipeline(&wgpu::RenderPipelineDescriptor {
            label: Some("floor_pipe"),
            layout: Some(&floor_pl),
            vertex: wgpu::VertexState {
                module: &shader_floor,
                entry_point: Some("vs_main"),
                buffers: &[],
                compilation_options: wgpu::PipelineCompilationOptions::default(),
            },
            primitive: wgpu::PrimitiveState {
                topology: wgpu::PrimitiveTopology::TriangleList,
                cull_mode: None,
                ..Default::default()
            },
            depth_stencil: Some(wgpu::DepthStencilState {
                format: depth_fmt,
                depth_write_enabled: Some(false),
                depth_compare: Some(wgpu::CompareFunction::LessEqual),
                stencil: wgpu::StencilState::default(),
                // Behind what lies on it. Surfaces have a bias of their own, which is smaller.
                bias: wgpu::DepthBiasState {
                    constant: 16,
                    slope_scale: 4.0,
                    clamp: 0.0,
                },
            }),
            multisample: msaa,
            fragment: Some(wgpu::FragmentState {
                module: &shader_floor,
                entry_point: Some("fs_main"),
                targets: &[Some(wgpu::ColorTargetState {
                    format: color_fmt,
                    blend: Some(wgpu::BlendState::ALPHA_BLENDING),
                    write_mask: wgpu::ColorWrites::ALL,
                })],
                compilation_options: wgpu::PipelineCompilationOptions::default(),
            }),
            multiview_mask: None,
            cache: None,
        });

        // 2. CAD Surface pipelines (Opaque + Alpha-Blended X-Ray/Regions)
        let surf_pl = device.create_pipeline_layout(&wgpu::PipelineLayoutDescriptor {
            label: Some("surf_pl"),
            bind_group_layouts: &[Some(&surf_bgl)],
            immediate_size: 0,
        });
        let surf_attrs = [
            wgpu::VertexAttribute {
                format: wgpu::VertexFormat::Float32x3,
                offset: 0,
                shader_location: 0,
            },
            wgpu::VertexAttribute {
                format: wgpu::VertexFormat::Float32x3,
                offset: 12,
                shader_location: 1,
            },
            wgpu::VertexAttribute {
                format: wgpu::VertexFormat::Float32x2,
                offset: 24,
                shader_location: 2,
            },
        ];
        let surf_vb_layout = wgpu::VertexBufferLayout {
            array_stride: 32,
            step_mode: wgpu::VertexStepMode::Vertex,
            attributes: &surf_attrs,
        };
        let make_surf_pipe = |label: &str,
                              blend: bool,
                              layout: &wgpu::PipelineLayout,
                              module: &wgpu::ShaderModule,
                              (vertex, fragment): (&str, &str),
                              buffer: &wgpu::VertexBufferLayout| {
            device.create_render_pipeline(&wgpu::RenderPipelineDescriptor {
                label: Some(label),
                layout: Some(layout),
                vertex: wgpu::VertexState {
                    module,
                    entry_point: Some(vertex),
                    buffers: &[Some(buffer.clone())],
                    compilation_options: wgpu::PipelineCompilationOptions::default(),
                },
                primitive: wgpu::PrimitiveState {
                    topology: wgpu::PrimitiveTopology::TriangleList,
                    cull_mode: None,
                    ..Default::default()
                },
                depth_stencil: Some(wgpu::DepthStencilState {
                    format: depth_fmt,
                    depth_write_enabled: Some(!blend),
                    depth_compare: Some(wgpu::CompareFunction::LessEqual),
                    stencil: wgpu::StencilState::default(),
                    bias: wgpu::DepthBiasState {
                        constant: 2,
                        slope_scale: 1.5,
                        clamp: 0.0,
                    },
                }),
                multisample: msaa,
                fragment: Some(wgpu::FragmentState {
                    module,
                    entry_point: Some(fragment),
                    targets: &[Some(wgpu::ColorTargetState {
                        format: color_fmt,
                        blend: if blend {
                            Some(wgpu::BlendState::ALPHA_BLENDING)
                        } else {
                            None
                        },
                        write_mask: wgpu::ColorWrites::ALL,
                    })],
                    compilation_options: wgpu::PipelineCompilationOptions::default(),
                }),
                multiview_mask: None,
                cache: None,
            })
        };
        let triangles = |label: &str, blend: bool| {
            make_surf_pipe(
                label,
                blend,
                &surf_pl,
                &shader_surf,
                ("vs_main", "fs_main"),
                &surf_vb_layout,
            )
        };
        let surf_opaque_pipeline = triangles("surf_opaque_pipe", false);
        let surf_blend_pipeline = triangles("surf_blend_pipe", true);

        // 2a. The same surfaces without triangles in between, where the graphics card can do it.
        let exact = (device.limits().max_storage_buffers_per_shader_stage >= 3).then(|| {
            let guard = device.push_error_scope(wgpu::ErrorFilter::Validation);
            let shader = device.create_shader_module(wgpu::ShaderModuleDescriptor {
                label: Some("aether_exact_wgsl"),
                source: wgpu::ShaderSource::Wgsl(Cow::Owned(
                    [WGSL_SURFACE, exact_surface::WGSL].concat(),
                )),
            });
            let entry = |binding: u32| wgpu::BindGroupLayoutEntry {
                binding,
                visibility: wgpu::ShaderStages::VERTEX_FRAGMENT,
                ty: wgpu::BindingType::Buffer {
                    ty: wgpu::BufferBindingType::Storage { read_only: true },
                    has_dynamic_offset: false,
                    min_binding_size: None,
                },
                count: None,
            };
            let layout = device.create_bind_group_layout(&wgpu::BindGroupLayoutDescriptor {
                label: Some("exact_bgl"),
                entries: &[entry(0), entry(1), entry(2)],
            });
            let pipeline_layout = device.create_pipeline_layout(&wgpu::PipelineLayoutDescriptor {
                label: Some("exact_pl"),
                bind_group_layouts: &[Some(&surf_bgl), Some(&layout)],
                immediate_size: 0,
            });
            let attributes = [0, 1, 2].map(|k| wgpu::VertexAttribute {
                format: wgpu::VertexFormat::Uint32,
                offset: u64::from(k) * 4,
                shader_location: k,
            });
            let buffer = wgpu::VertexBufferLayout {
                array_stride: 12,
                step_mode: wgpu::VertexStepMode::Instance,
                attributes: &attributes,
            };
            let pipe = |label: &str, blend: bool| {
                make_surf_pipe(
                    label,
                    blend,
                    &pipeline_layout,
                    &shader,
                    ("vs_exact", "fs_exact"),
                    &buffer,
                )
            };
            let (opaque, blend) = (
                pipe("exact_opaque_pipe", false),
                pipe("exact_blend_pipe", true),
            );
            let grids = (0..=MAX_LEVEL)
                .map(|level| {
                    let indices = exact_surface::grid_indices(level);
                    let bytes: Vec<u8> = indices.iter().flat_map(|i| i.to_le_bytes()).collect();
                    let usage = wgpu::BufferUsages::INDEX;
                    (
                        create_buffer_with_data(device, queue, "exact_grid", usage, &bytes),
                        indices.len() as u32,
                    )
                })
                .collect();
            let instances = create_buffer_with_data(
                device,
                queue,
                "exact_cells",
                wgpu::BufferUsages::VERTEX,
                &[0; 12],
            );
            // A driver that cannot do it gets the triangles. The answer is there at once on desktops.
            let mut error = std::pin::pin!(guard.pop());
            match error
                .as_mut()
                .poll(&mut std::task::Context::from_waker(std::task::Waker::noop()))
            {
                std::task::Poll::Ready(None) => Some(ExactPipelines {
                    opaque,
                    blend,
                    layout,
                    grids,
                    instances,
                    cap_bytes: 12,
                }),
                error => {
                    eprintln!("Surfaces are drawn with triangles: {error:?}");
                    None
                }
            }
        });
        let exact = exact.flatten();

        // 2b. Pipeline for triangles with their own colors
        let color_mesh_bgl = device.create_bind_group_layout(&wgpu::BindGroupLayoutDescriptor {
            label: Some("color_mesh_bgl"),
            entries: &[wgpu::BindGroupLayoutEntry {
                binding: 0,
                visibility: wgpu::ShaderStages::VERTEX_FRAGMENT,
                ty: wgpu::BindingType::Buffer {
                    ty: wgpu::BufferBindingType::Uniform,
                    has_dynamic_offset: false,
                    min_binding_size: NonZeroU64::new(80),
                },
                count: None,
            }],
        });
        let color_mesh_ub = device.create_buffer(&wgpu::BufferDescriptor {
            label: Some("color_mesh_ub"),
            size: 80,
            usage: wgpu::BufferUsages::UNIFORM | wgpu::BufferUsages::COPY_DST,
            mapped_at_creation: false,
        });
        let color_mesh_bg = device.create_bind_group(&wgpu::BindGroupDescriptor {
            label: Some("color_mesh_bg"),
            layout: &color_mesh_bgl,
            entries: &[wgpu::BindGroupEntry {
                binding: 0,
                resource: color_mesh_ub.as_entire_binding(),
            }],
        });
        let color_mesh_pl = device.create_pipeline_layout(&wgpu::PipelineLayoutDescriptor {
            label: Some("color_mesh_pl"),
            bind_group_layouts: &[Some(&color_mesh_bgl)],
            immediate_size: 0,
        });
        let color_mesh_attrs = [
            wgpu::VertexAttribute {
                format: wgpu::VertexFormat::Float32x3,
                offset: 0,
                shader_location: 0,
            },
            wgpu::VertexAttribute {
                format: wgpu::VertexFormat::Float32x3,
                offset: 12,
                shader_location: 1,
            },
            wgpu::VertexAttribute {
                format: wgpu::VertexFormat::Float32x4,
                offset: 24,
                shader_location: 2,
            },
        ];
        let color_mesh_vb_layout = wgpu::VertexBufferLayout {
            array_stride: 40,
            step_mode: wgpu::VertexStepMode::Vertex,
            attributes: &color_mesh_attrs,
        };
        let color_mesh_pipeline = device.create_render_pipeline(&wgpu::RenderPipelineDescriptor {
            label: Some("color_mesh_pipe"),
            layout: Some(&color_mesh_pl),
            vertex: wgpu::VertexState {
                module: &shader_color_mesh,
                entry_point: Some("vs_main"),
                buffers: &[Some(color_mesh_vb_layout)],
                compilation_options: wgpu::PipelineCompilationOptions::default(),
            },
            primitive: wgpu::PrimitiveState {
                topology: wgpu::PrimitiveTopology::TriangleList,
                cull_mode: None,
                ..Default::default()
            },
            depth_stencil: Some(wgpu::DepthStencilState {
                format: depth_fmt,
                depth_write_enabled: Some(true),
                depth_compare: Some(wgpu::CompareFunction::LessEqual),
                stencil: wgpu::StencilState::default(),
                bias: wgpu::DepthBiasState {
                    constant: -2,
                    slope_scale: -1.5,
                    clamp: 0.0,
                },
            }),
            multisample: msaa,
            fragment: Some(wgpu::FragmentState {
                module: &shader_color_mesh,
                entry_point: Some("fs_main"),
                targets: &[Some(wgpu::ColorTargetState {
                    format: color_fmt,
                    blend: Some(wgpu::BlendState::ALPHA_BLENDING),
                    write_mask: wgpu::ColorWrites::ALL,
                })],
                compilation_options: wgpu::PipelineCompilationOptions::default(),
            }),
            multiview_mask: None,
            cache: None,
        });

        // 3. Screen-Space Anti-Aliased Variable-Width Line pipelines (Depth + Overlay)
        let line_pl = device.create_pipeline_layout(&wgpu::PipelineLayoutDescriptor {
            label: Some("line_pl"),
            bind_group_layouts: &[Some(&line_bgl)],
            immediate_size: 0,
        });
        let line_attrs = [
            wgpu::VertexAttribute {
                format: wgpu::VertexFormat::Float32x3,
                offset: 0,
                shader_location: 0,
            },
            wgpu::VertexAttribute {
                format: wgpu::VertexFormat::Float32x3,
                offset: 12,
                shader_location: 1,
            },
        ];
        let line_vb_layout = wgpu::VertexBufferLayout {
            array_stride: 24,
            step_mode: wgpu::VertexStepMode::Instance,
            attributes: &line_attrs,
        };
        let make_line_pipe = |label: &str, depth_test: bool| {
            device.create_render_pipeline(&wgpu::RenderPipelineDescriptor {
                label: Some(label),
                layout: Some(&line_pl),
                vertex: wgpu::VertexState {
                    module: &shader_line,
                    entry_point: Some("vs_main"),
                    buffers: &[Some(line_vb_layout.clone())],
                    compilation_options: wgpu::PipelineCompilationOptions::default(),
                },
                primitive: wgpu::PrimitiveState {
                    topology: wgpu::PrimitiveTopology::TriangleList,
                    cull_mode: None,
                    ..Default::default()
                },
                depth_stencil: Some(wgpu::DepthStencilState {
                    format: depth_fmt,
                    depth_write_enabled: Some(false),
                    depth_compare: Some(if depth_test {
                        wgpu::CompareFunction::LessEqual
                    } else {
                        wgpu::CompareFunction::Always
                    }),
                    stencil: wgpu::StencilState::default(),
                    bias: wgpu::DepthBiasState::default(),
                }),
                multisample: msaa,
                fragment: Some(wgpu::FragmentState {
                    module: &shader_line,
                    entry_point: Some("fs_main"),
                    targets: &[Some(wgpu::ColorTargetState {
                        format: color_fmt,
                        blend: Some(wgpu::BlendState::ALPHA_BLENDING),
                        write_mask: wgpu::ColorWrites::ALL,
                    })],
                    compilation_options: wgpu::PipelineCompilationOptions::default(),
                }),
                multiview_mask: None,
                cache: None,
            })
        };
        let line_depth_pipeline = make_line_pipe("line_depth_pipe", true);
        let line_overlay_pipeline = make_line_pipe("line_overlay_pipe", false);

        // 4. Anti-Aliased Circular Point Overlay pipeline (CV Handles)
        let point_pl = device.create_pipeline_layout(&wgpu::PipelineLayoutDescriptor {
            label: Some("point_pl"),
            bind_group_layouts: &[Some(&point_bgl)],
            immediate_size: 0,
        });
        let pt_attrs = [wgpu::VertexAttribute {
            format: wgpu::VertexFormat::Float32x3,
            offset: 0,
            shader_location: 0,
        }];
        let pt_vb_layout = wgpu::VertexBufferLayout {
            array_stride: 12,
            step_mode: wgpu::VertexStepMode::Instance,
            attributes: &pt_attrs,
        };
        let point_overlay_pipeline =
            device.create_render_pipeline(&wgpu::RenderPipelineDescriptor {
                label: Some("point_overlay_pipe"),
                layout: Some(&point_pl),
                vertex: wgpu::VertexState {
                    module: &shader_point,
                    entry_point: Some("vs_main"),
                    buffers: &[Some(pt_vb_layout)],
                    compilation_options: wgpu::PipelineCompilationOptions::default(),
                },
                primitive: wgpu::PrimitiveState::default(),
                depth_stencil: Some(wgpu::DepthStencilState {
                    format: depth_fmt,
                    depth_write_enabled: Some(false),
                    depth_compare: Some(wgpu::CompareFunction::Always),
                    stencil: wgpu::StencilState::default(),
                    bias: wgpu::DepthBiasState::default(),
                }),
                multisample: msaa,
                fragment: Some(wgpu::FragmentState {
                    module: &shader_point,
                    entry_point: Some("fs_main"),
                    targets: &[Some(wgpu::ColorTargetState {
                        format: color_fmt,
                        blend: Some(wgpu::BlendState::ALPHA_BLENDING),
                        write_mask: wgpu::ColorWrites::ALL,
                    })],
                    compilation_options: wgpu::PipelineCompilationOptions::default(),
                }),
                multiview_mask: None,
                cache: None,
            });

        // 5. Blit pipeline targeting egui's exact swapchain format
        let blit_pl = device.create_pipeline_layout(&wgpu::PipelineLayoutDescriptor {
            label: Some("blit_pl"),
            bind_group_layouts: &[Some(&blit_bgl)],
            immediate_size: 0,
        });
        let blit_fs = if egui_target_format.is_srgb() {
            "fs_to_linear"
        } else {
            "fs_gamma_passthrough"
        };
        let blit_pipeline = device.create_render_pipeline(&wgpu::RenderPipelineDescriptor {
            label: Some("blit_pipe"),
            layout: Some(&blit_pl),
            vertex: wgpu::VertexState {
                module: &shader_blit,
                entry_point: Some("vs_main"),
                buffers: &[],
                compilation_options: wgpu::PipelineCompilationOptions::default(),
            },
            primitive: wgpu::PrimitiveState::default(),
            depth_stencil: None,
            multisample: wgpu::MultisampleState::default(),
            fragment: Some(wgpu::FragmentState {
                module: &shader_blit,
                entry_point: Some(blit_fs),
                targets: &[Some(wgpu::ColorTargetState {
                    format: egui_target_format,
                    blend: None,
                    write_mask: wgpu::ColorWrites::ALL,
                })],
                compilation_options: wgpu::PipelineCompilationOptions::default(),
            }),
            multiview_mask: None,
            cache: None,
        });

        let (surf_ub, surf_bg) = make_dyn_ub(device, &surf_bgl, "surf_ub", 64, 224);
        let (line_ub, line_bg) = make_dyn_ub(device, &line_bgl, "line_ub", 128, 160);
        let (point_ub, point_bg) = make_dyn_ub(device, &point_bgl, "point_ub", 64, 160);

        // Static vertical Z world axis (XY grid + red X / green Y axes are rendered procedurally by WGSL_FLOOR)
        let axis_z_vb = create_buffer_with_data(
            device,
            queue,
            "axis_z_vb",
            wgpu::BufferUsages::VERTEX,
            &pack_segments(&[[DVec3::ZERO, DVec3::new(0.0, 0.0, 5.0)]]),
        );

        let dyn_mesh_cap_bytes = 64 * 1024;
        let dyn_mesh_vb = device.create_buffer(&wgpu::BufferDescriptor {
            label: Some("dyn_mesh_vb"),
            size: dyn_mesh_cap_bytes as u64,
            usage: wgpu::BufferUsages::VERTEX | wgpu::BufferUsages::COPY_DST,
            mapped_at_creation: false,
        });
        let dyn_line_cap_bytes = 64 * 1024;
        let dyn_line_vb = device.create_buffer(&wgpu::BufferDescriptor {
            label: Some("dyn_line_vb"),
            size: dyn_line_cap_bytes as u64,
            usage: wgpu::BufferUsages::VERTEX | wgpu::BufferUsages::COPY_DST,
            mapped_at_creation: false,
        });
        let dyn_point_cap_bytes = 16 * 1024;
        let dyn_point_vb = device.create_buffer(&wgpu::BufferDescriptor {
            label: Some("dyn_point_vb"),
            size: dyn_point_cap_bytes as u64,
            usage: wgpu::BufferUsages::VERTEX | wgpu::BufferUsages::COPY_DST,
            mapped_at_creation: false,
        });

        Self {
            backdrop_pipeline,
            floor_pipeline,
            surf_opaque_pipeline,
            surf_blend_pipeline,
            exact,
            color_mesh_pipeline,
            line_depth_pipeline,
            line_overlay_pipeline,
            point_overlay_pipeline,
            blit_pipeline,
            backdrop_ub,
            backdrop_bg,
            floor_ub,
            floor_bg,
            color_mesh_ub,
            color_mesh_bg,
            surf_bgl,
            line_bgl,
            point_bgl,
            blit_bgl,
            blit_sampler,
            surf_ub,
            surf_bg,
            surf_cap_slots: 64,
            line_ub,
            line_bg,
            line_cap_slots: 128,
            point_ub,
            point_bg,
            point_cap_slots: 64,
            axis_z_vb,
            dyn_mesh_vb,
            dyn_mesh_cap_bytes,
            dyn_line_vb,
            dyn_line_cap_bytes,
            dyn_point_vb,
            dyn_point_cap_bytes,
            uploaded_rev: 0,
            uploaded_preview: 0,
            bodies: HashMap::new(),
            targets: None,
        }
    }

    fn ensure_targets(&mut self, device: &wgpu::Device, width: u32, height: u32) {
        if self
            .targets
            .as_ref()
            .is_some_and(|t| t.width == width && t.height == height)
        {
            return;
        }
        let size = wgpu::Extent3d {
            width,
            height,
            depth_or_array_layers: 1,
        };
        let msaa_color = device.create_texture(&wgpu::TextureDescriptor {
            label: Some("aether_msaa_color"),
            size,
            mip_level_count: 1,
            sample_count: MSAA_SAMPLES,
            dimension: wgpu::TextureDimension::D2,
            format: wgpu::TextureFormat::Rgba8Unorm,
            usage: wgpu::TextureUsages::RENDER_ATTACHMENT,
            view_formats: &[],
        });
        let resolved = device.create_texture(&wgpu::TextureDescriptor {
            label: Some("aether_resolved_color"),
            size,
            mip_level_count: 1,
            sample_count: 1,
            dimension: wgpu::TextureDimension::D2,
            format: wgpu::TextureFormat::Rgba8Unorm,
            usage: wgpu::TextureUsages::RENDER_ATTACHMENT
                | wgpu::TextureUsages::TEXTURE_BINDING
                | wgpu::TextureUsages::COPY_SRC,
            view_formats: &[],
        });
        let depth = device.create_texture(&wgpu::TextureDescriptor {
            label: Some("aether_msaa_depth"),
            size,
            mip_level_count: 1,
            sample_count: MSAA_SAMPLES,
            dimension: wgpu::TextureDimension::D2,
            format: wgpu::TextureFormat::Depth32Float,
            usage: wgpu::TextureUsages::RENDER_ATTACHMENT,
            view_formats: &[],
        });
        let msaa_color_view = msaa_color.create_view(&wgpu::TextureViewDescriptor::default());
        let resolved_view = resolved.create_view(&wgpu::TextureViewDescriptor::default());
        let depth_view = depth.create_view(&wgpu::TextureViewDescriptor::default());
        let blit_bg = device.create_bind_group(&wgpu::BindGroupDescriptor {
            label: Some("aether_blit_bg"),
            layout: &self.blit_bgl,
            entries: &[
                wgpu::BindGroupEntry {
                    binding: 0,
                    resource: wgpu::BindingResource::TextureView(&resolved_view),
                },
                wgpu::BindGroupEntry {
                    binding: 1,
                    resource: wgpu::BindingResource::Sampler(&self.blit_sampler),
                },
            ],
        });
        self.targets = Some(OffscreenTargets {
            width,
            height,
            msaa_color_view,
            resolved,
            resolved_view,
            depth_view,
            blit_bg,
        });
    }

    fn sync_uploads(&mut self, device: &wgpu::Device, queue: &wgpu::Queue, frame: &ViewportFrame) {
        if frame.doc_rev != self.uploaded_rev
            && let Some(uploads) = &frame.uploads
        {
            self.bodies.clear();
            self.upload(device, queue, uploads, 0);
            self.uploaded_rev = frame.doc_rev;
            self.uploaded_preview = 0;
        }
        let serial = frame.preview.as_ref().map_or(0, |p| p.0);
        if serial != self.uploaded_preview {
            self.bodies.retain(|id, _| id & PREVIEW_ID == 0);
            if let Some((_, uploads)) = &frame.preview {
                self.upload(device, queue, uploads, PREVIEW_ID);
            }
            self.uploaded_preview = serial;
        }
    }

    /// Creates the buffers of bodies, under their ids combined with `flag`.
    fn upload(
        &mut self,
        device: &wgpu::Device,
        queue: &wgpu::Queue,
        uploads: &[BodyUpload],
        flag: u64,
    ) {
        for u in uploads {
            let opt_buf = |label: &str, usage: wgpu::BufferUsages, bytes: &[u8]| {
                if bytes.is_empty() {
                    None
                } else {
                    Some(create_buffer_with_data(device, queue, label, usage, bytes))
                }
            };
            let exact = self
                .exact
                .as_ref()
                .zip(u.exact.as_ref())
                .and_then(|(pipes, surfaces)| {
                    let (points, trims) = (floats(&surfaces.points), floats(&surfaces.trims));
                    let cells: Vec<u8> = surfaces
                        .cells
                        .iter()
                        .flatten()
                        .flat_map(|w| w.to_le_bytes())
                        .collect();
                    let most = device.limits().max_storage_buffer_binding_size;
                    if [&points, &trims, &cells]
                        .iter()
                        .any(|b| b.len() as u64 > most)
                    {
                        return None;
                    }
                    // A buffer cannot be empty, and has to hold one value at least.
                    let trims = if trims.is_empty() { vec![0; 16] } else { trims };
                    let buffers = [points, trims, cells].map(|b| {
                        create_buffer_with_data(
                            device,
                            queue,
                            "b_exact",
                            wgpu::BufferUsages::STORAGE,
                            &b,
                        )
                    });
                    let entries: [_; 3] = std::array::from_fn(|k| wgpu::BindGroupEntry {
                        binding: k as u32,
                        resource: buffers[k].as_entire_binding(),
                    });
                    Some(GpuExact {
                        surfaces: surfaces.clone(),
                        group: device.create_bind_group(&wgpu::BindGroupDescriptor {
                            label: Some("b_exact_bg"),
                            layout: &pipes.layout,
                            entries: &entries,
                        }),
                        rest: u.tri_count - 3 * surfaces.rest as u32..u.tri_count,
                    })
                });
            let wires = exact.as_ref().map(|e| {
                let mesh = &u.wire_segs[u.wire_segs.len() - e.surfaces.rest * 72..];
                [pack_segments(&e.surfaces.wires).as_slice(), mesh].concat()
            });
            let wires = wires.as_ref().unwrap_or(&u.wire_segs);
            self.bodies.insert(
                u.id | flag,
                GpuBodyBuffers {
                    surf_vb: opt_buf("b_svb", wgpu::BufferUsages::VERTEX, &u.surface_verts),
                    surf_ib: opt_buf("b_sib", wgpu::BufferUsages::INDEX, &u.surface_indices),
                    tri_count: u.tri_count,
                    edge_vb: opt_buf("b_evb", wgpu::BufferUsages::VERTEX, &u.edge_segs),
                    edge_count: u.edge_count,
                    tan_edge_vb: opt_buf("b_tvb", wgpu::BufferUsages::VERTEX, &u.tan_edge_segs),
                    tan_edge_count: u.tan_edge_count,
                    wire_vb: opt_buf("b_wvb", wgpu::BufferUsages::VERTEX, wires),
                    wire_count: (wires.len() / 24) as u32,
                    cage_vb: opt_buf("b_cvb", wgpu::BufferUsages::VERTEX, &u.cage_segs),
                    cage_count: u.cage_count,
                    comb_vb: opt_buf("b_kvb", wgpu::BufferUsages::VERTEX, &u.comb_segs),
                    comb_count: u.comb_count,
                    cv_vb: opt_buf("b_pvb", wgpu::BufferUsages::VERTEX, &u.cv_pts),
                    cv_count: u.cv_count,
                    exact,
                },
            );
        }
    }

    fn render_offscreen(
        &mut self,
        device: &wgpu::Device,
        queue: &wgpu::Queue,
        encoder: &mut wgpu::CommandEncoder,
        width: u32,
        height: u32,
        frame: &ViewportFrame,
    ) {
        self.ensure_targets(device, width, height);
        self.sync_uploads(device, queue, frame);

        let vp_size = [width as f32, height as f32];

        // 1. Pack all uniform slots for this frame
        let mut surf_u_bytes: Vec<u8> = Vec::new();
        let mut surf_draws: Vec<(u64, u32, bool)> = Vec::new(); // (body_id, slot, is_blend)
        let mut exact_draws: Vec<ExactDraw> = Vec::new();
        let mut instances: Vec<u8> = Vec::new();
        let eff_mode = if frame.rep_mode { 0 } else { frame.shader_mode };

        for b in &frame.bodies {
            let Some(gb) = self.bodies.get(&b.id) else {
                continue;
            };
            if gb.tri_count == 0 {
                continue;
            }
            let slot = (surf_u_bytes.len() / UNIFORM_STRIDE) as u32;
            let is_blend = frame.xray || b.is_curve || b.alpha < 0.99;
            let alpha = if b.is_curve {
                b.alpha
            } else if frame.xray {
                0.40
            } else {
                b.alpha.clamp(0.08, 1.0)
            };
            pack_surface_uniform(
                &mut surf_u_bytes,
                &frame.vp,
                &b.model,
                frame.eye,
                b.color,
                frame.mat_tint,
                alpha,
                eff_mode,
                b.sel_state,
                frame.clip_axis,
                frame.clip_pos,
                frame.clip_sign,
                (frame.draft_min_deg * 10.0).round() as i32,
                [
                    frame.zebra_freq.clamp(2.0, 64.0),
                    frame.zebra_angle_deg.to_radians(),
                    frame.curv_gain.clamp(0.1, 10.0),
                    frame.isophote_freq.clamp(2.0, 48.0),
                ],
                b.pbr_params,
            );
            surf_draws.push((b.id, slot, is_blend));
            if let Some(exact) = &gb.exact {
                let lens = Lens::new(&frame.vp, &b.model, height as f32);
                let mut by_level = vec![Vec::new(); MAX_LEVEL as usize + 1];
                for (k, cell) in exact.surfaces.shapes.iter().enumerate() {
                    if let Some((level, sides)) = cell.levels(&lens) {
                        by_level[level as usize].push([k as u32, level, sides]);
                    }
                }
                for (level, cells) in by_level.iter().enumerate().filter(|(_, c)| !c.is_empty()) {
                    let first = (instances.len() / 12) as u32;
                    instances.extend(cells.iter().flatten().flat_map(|w| w.to_le_bytes()));
                    let cells = first..first + cells.len() as u32;
                    exact_draws.push(ExactDraw {
                        body: b.id,
                        slot,
                        is_blend,
                        level: level as u32,
                        cells,
                    });
                }
            }
        }
        if let Some(pipes) = &mut self.exact
            && !instances.is_empty()
        {
            if instances.len() > pipes.cap_bytes {
                pipes.cap_bytes = instances.len().next_power_of_two().next_multiple_of(12);
                pipes.instances = device.create_buffer(&wgpu::BufferDescriptor {
                    label: Some("exact_cells"),
                    size: pipes.cap_bytes as u64,
                    usage: wgpu::BufferUsages::VERTEX | wgpu::BufferUsages::COPY_DST,
                    mapped_at_creation: false,
                });
            }
            queue.write_buffer(&pipes.instances, 0, &instances);
        }

        // Pack all line uniforms & dynamic line vertices
        let mut line_u_bytes: Vec<u8> = Vec::new();
        let mut dyn_line_bytes: Vec<u8> = Vec::new();

        enum LineSource {
            AxisZ,
            BodyEdges(u64),
            BodyTanEdges(u64),
            BodyWire(u64),
            BodyCage(u64),
            BodyCombs(u64),
            DynRange { start_inst: u32, count: u32 },
        }
        let mut line_draws_depth: Vec<(LineSource, u32)> = Vec::new();
        let mut line_draws_overlay: Vec<(LineSource, u32)> = Vec::new();

        let mut push_line_u = |model: &Mat4, color: [f32; 4], width_px: f32| -> u32 {
            let slot = (line_u_bytes.len() / UNIFORM_STRIDE) as u32;
            pack_line_uniform(
                &mut line_u_bytes,
                &frame.vp,
                model,
                color,
                vp_size,
                width_px,
            );
            slot
        };

        // Vertical world Z axis (XY multi-scale grid & X/Y axes rendered by procedural floor shader)
        let s_az = push_line_u(&MAT4_IDENTITY, [0.26, 0.60, 0.98, 0.72], 1.6);
        line_draws_depth.push((LineSource::AxisZ, s_az));

        // Body edges, wireframe, cages, curvature combs
        for b in &frame.bodies {
            let Some(gb) = self.bodies.get(&b.id) else {
                continue;
            };
            if b.draw_wire && gb.wire_count > 0 && !b.is_curve {
                let wcol = if b.is_polygon {
                    [1.0, 0.52, 0.58, 0.38]
                } else {
                    [1.0, 1.0, 1.0, 0.18]
                };
                let slot = push_line_u(&b.model, wcol, 1.0);
                line_draws_depth.push((LineSource::BodyWire(b.id), slot));
            }
            if b.draw_edges && gb.edge_count > 0 {
                let slot = push_line_u(&b.model, b.edge_color, b.edge_width);
                line_draws_depth.push((LineSource::BodyEdges(b.id), slot));
            }
            if b.draw_tangent_edges && gb.tan_edge_count > 0 {
                let slot = push_line_u(&b.model, b.tan_edge_color, b.tan_edge_width);
                line_draws_depth.push((LineSource::BodyTanEdges(b.id), slot));
            }
            if b.draw_cage && gb.cage_count > 0 {
                let slot = push_line_u(&b.model, [0.96, 0.66, 0.16, 0.80], 1.4);
                line_draws_depth.push((LineSource::BodyCage(b.id), slot));
            }
            if b.draw_combs && gb.comb_count > 0 {
                let slot = push_line_u(&b.model, [0.18, 0.96, 0.68, 0.92], 1.5);
                line_draws_depth.push((LineSource::BodyCombs(b.id), slot));
            }
        }

        // Dynamic line batches (CPlane grid, Picked Face/Edges, Failure Flash, Modal Axis Guidelines, Gizmos)
        for batch in &frame.dyn_lines {
            if batch.segments.is_empty() {
                continue;
            }
            let start_inst = (dyn_line_bytes.len() / 24) as u32;
            for &[a, b] in &batch.segments {
                push_seg(&mut dyn_line_bytes, a, b);
            }
            let count = batch.segments.len() as u32;
            let slot = push_line_u(&batch.model, batch.color, batch.width_px);
            let src = LineSource::DynRange { start_inst, count };
            if batch.depth_test {
                line_draws_depth.push((src, slot));
            } else {
                line_draws_overlay.push((src, slot));
            }
        }

        // Point overlay uniforms & dynamic point vertices
        let mut pt_u_bytes: Vec<u8> = Vec::new();
        let mut dyn_pt_bytes: Vec<u8> = Vec::new();
        enum PtSource {
            BodyCvs(u64),
            DynRange { start_inst: u32, count: u32 },
        }
        let mut pt_draws: Vec<(PtSource, u32)> = Vec::new();
        for b in &frame.bodies {
            let Some(gb) = self.bodies.get(&b.id) else {
                continue;
            };
            if b.draw_cvs && gb.cv_count > 0 {
                let slot = (pt_u_bytes.len() / UNIFORM_STRIDE) as u32;
                pack_line_uniform(
                    &mut pt_u_bytes,
                    &frame.vp,
                    &b.model,
                    [0.78, 0.58, 1.0, 0.95],
                    vp_size,
                    b.cv_size,
                );
                pt_draws.push((PtSource::BodyCvs(b.id), slot));
            }
        }
        for batch in &frame.dyn_points {
            if batch.points.is_empty() {
                continue;
            }
            let start_inst = (dyn_pt_bytes.len() / 12) as u32;
            for &p in &batch.points {
                push_f32(&mut dyn_pt_bytes, p.x as f32);
                push_f32(&mut dyn_pt_bytes, p.y as f32);
                push_f32(&mut dyn_pt_bytes, p.z as f32);
            }
            let slot = (pt_u_bytes.len() / UNIFORM_STRIDE) as u32;
            pack_line_uniform(
                &mut pt_u_bytes,
                &frame.vp,
                &MAT4_IDENTITY,
                batch.color,
                vp_size,
                batch.size_px,
            );
            pt_draws.push((
                PtSource::DynRange {
                    start_inst,
                    count: batch.points.len() as u32,
                },
                slot,
            ));
        }

        // Upload theme-aware studio radial backdrop colors (32 bytes)
        let mut bd_bytes = Vec::with_capacity(32);
        push_f32(&mut bd_bytes, frame.backdrop_center[0]);
        push_f32(&mut bd_bytes, frame.backdrop_center[1]);
        push_f32(&mut bd_bytes, frame.backdrop_center[2]);
        push_f32(&mut bd_bytes, 1.0);
        push_f32(&mut bd_bytes, frame.backdrop_edge[0]);
        push_f32(&mut bd_bytes, frame.backdrop_edge[1]);
        push_f32(&mut bd_bytes, frame.backdrop_edge[2]);
        push_f32(&mut bd_bytes, 1.0);
        queue.write_buffer(&self.backdrop_ub, 0, &bd_bytes);

        // Upload procedural studio floor grid & soft contact shadow uniform (112 bytes)
        let mut fl_bytes = Vec::with_capacity(112);
        push_mat4(&mut fl_bytes, &frame.vp);
        for c in frame.grid_color {
            push_f32(&mut fl_bytes, c);
        }
        for s in frame.shadow_disk {
            push_f32(&mut fl_bytes, s);
        }
        push_f32(&mut fl_bytes, frame.eye[0]);
        push_f32(&mut fl_bytes, frame.eye[1]);
        push_f32(&mut fl_bytes, frame.eye[2]);
        push_f32(&mut fl_bytes, 46.0);
        queue.write_buffer(&self.floor_ub, 0, &fl_bytes);

        // Grow & upload uniform / dynamic buffers cleanly
        let surf_slots = (surf_u_bytes.len() / UNIFORM_STRIDE).max(1);
        if surf_slots > self.surf_cap_slots {
            self.surf_cap_slots = surf_slots.next_power_of_two();
            let (b, bg) = make_dyn_ub(device, &self.surf_bgl, "surf_ub", self.surf_cap_slots, 224);
            self.surf_ub = b;
            self.surf_bg = bg;
        }
        if !surf_u_bytes.is_empty() {
            queue.write_buffer(&self.surf_ub, 0, &surf_u_bytes);
        }

        let line_slots = (line_u_bytes.len() / UNIFORM_STRIDE).max(1);
        if line_slots > self.line_cap_slots {
            self.line_cap_slots = line_slots.next_power_of_two();
            let (b, bg) = make_dyn_ub(device, &self.line_bgl, "line_ub", self.line_cap_slots, 160);
            self.line_ub = b;
            self.line_bg = bg;
        }
        if !line_u_bytes.is_empty() {
            queue.write_buffer(&self.line_ub, 0, &line_u_bytes);
        }

        let pt_slots = (pt_u_bytes.len() / UNIFORM_STRIDE).max(1);
        if pt_slots > self.point_cap_slots {
            self.point_cap_slots = pt_slots.next_power_of_two();
            let (b, bg) = make_dyn_ub(
                device,
                &self.point_bgl,
                "point_ub",
                self.point_cap_slots,
                160,
            );
            self.point_ub = b;
            self.point_bg = bg;
        }
        if !pt_u_bytes.is_empty() {
            queue.write_buffer(&self.point_ub, 0, &pt_u_bytes);
        }

        // Triangles with their own colors
        let mut dyn_mesh_bytes: Vec<u8> = Vec::with_capacity(frame.dyn_color_tris.len() * 120);
        for tri in &frame.dyn_color_tris {
            for k in 0..3 {
                let p = tri.positions[k];
                let c = tri.colors[k];
                push_f32(&mut dyn_mesh_bytes, p.x as f32);
                push_f32(&mut dyn_mesh_bytes, p.y as f32);
                push_f32(&mut dyn_mesh_bytes, p.z as f32);
                push_f32(&mut dyn_mesh_bytes, tri.normal.x as f32);
                push_f32(&mut dyn_mesh_bytes, tri.normal.y as f32);
                push_f32(&mut dyn_mesh_bytes, tri.normal.z as f32);
                push_f32(&mut dyn_mesh_bytes, c[0]);
                push_f32(&mut dyn_mesh_bytes, c[1]);
                push_f32(&mut dyn_mesh_bytes, c[2]);
                push_f32(&mut dyn_mesh_bytes, c[3]);
            }
        }
        let dyn_mesh_vert_count = (frame.dyn_color_tris.len() * 3) as u32;
        if dyn_mesh_vert_count > 0 {
            let mut cm_u = Vec::with_capacity(80);
            push_mat4(&mut cm_u, &frame.vp);
            push_f32(&mut cm_u, frame.eye[0]);
            push_f32(&mut cm_u, frame.eye[1]);
            push_f32(&mut cm_u, frame.eye[2]);
            push_f32(&mut cm_u, 1.0);
            queue.write_buffer(&self.color_mesh_ub, 0, &cm_u);

            if dyn_mesh_bytes.len() > self.dyn_mesh_cap_bytes {
                self.dyn_mesh_cap_bytes = dyn_mesh_bytes.len().next_power_of_two();
                self.dyn_mesh_vb = device.create_buffer(&wgpu::BufferDescriptor {
                    label: Some("dyn_mesh_vb"),
                    size: self.dyn_mesh_cap_bytes as u64,
                    usage: wgpu::BufferUsages::VERTEX | wgpu::BufferUsages::COPY_DST,
                    mapped_at_creation: false,
                });
            }
            queue.write_buffer(&self.dyn_mesh_vb, 0, &dyn_mesh_bytes);
        }

        if dyn_line_bytes.len() > self.dyn_line_cap_bytes {
            self.dyn_line_cap_bytes = dyn_line_bytes.len().next_power_of_two();
            self.dyn_line_vb = device.create_buffer(&wgpu::BufferDescriptor {
                label: Some("dyn_line_vb"),
                size: self.dyn_line_cap_bytes as u64,
                usage: wgpu::BufferUsages::VERTEX | wgpu::BufferUsages::COPY_DST,
                mapped_at_creation: false,
            });
        }
        if !dyn_line_bytes.is_empty() {
            queue.write_buffer(&self.dyn_line_vb, 0, &dyn_line_bytes);
        }

        if dyn_pt_bytes.len() > self.dyn_point_cap_bytes {
            self.dyn_point_cap_bytes = dyn_pt_bytes.len().next_power_of_two();
            self.dyn_point_vb = device.create_buffer(&wgpu::BufferDescriptor {
                label: Some("dyn_point_vb"),
                size: self.dyn_point_cap_bytes as u64,
                usage: wgpu::BufferUsages::VERTEX | wgpu::BufferUsages::COPY_DST,
                mapped_at_creation: false,
            });
        }
        if !dyn_pt_bytes.is_empty() {
            queue.write_buffer(&self.dyn_point_vb, 0, &dyn_pt_bytes);
        }

        // 2. Record the 4x MSAA + Depth32Float Offscreen Render Pass!
        let Some(targets) = &self.targets else {
            return;
        };
        let mut rpass = encoder.begin_render_pass(&wgpu::RenderPassDescriptor {
            label: Some("aether_3d_pass"),
            color_attachments: &[Some(wgpu::RenderPassColorAttachment {
                view: &targets.msaa_color_view,
                depth_slice: None,
                resolve_target: Some(&targets.resolved_view),
                ops: wgpu::Operations {
                    load: wgpu::LoadOp::Clear(wgpu::Color {
                        r: 0.04,
                        g: 0.05,
                        b: 0.08,
                        a: 1.0,
                    }),
                    store: wgpu::StoreOp::Discard,
                },
            })],
            depth_stencil_attachment: Some(wgpu::RenderPassDepthStencilAttachment {
                view: &targets.depth_view,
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

        // Pass 0: Fullscreen studio radial gradient backdrop
        rpass.set_pipeline(&self.backdrop_pipeline);
        rpass.set_bind_group(0, &self.backdrop_bg, &[]);
        rpass.draw(0..3, 0..1);

        // Pass 1: Opaque CAD Surfaces
        rpass.set_pipeline(&self.surf_opaque_pipeline);
        for &(bid, slot, is_blend) in &surf_draws {
            if is_blend {
                continue;
            }
            if let Some(gb) = self.bodies.get(&bid)
                && let (Some(vb), Some(ib)) = (&gb.surf_vb, &gb.surf_ib)
            {
                rpass.set_bind_group(0, &self.surf_bg, &[slot * UNIFORM_STRIDE as u32]);
                rpass.set_vertex_buffer(0, vb.slice(..));
                rpass.set_index_buffer(ib.slice(..), wgpu::IndexFormat::Uint32);
                rpass.draw_indexed(gb.triangles(), 0, 0..1);
            }
        }

        if let Some(pipes) = &self.exact {
            rpass.set_pipeline(&pipes.opaque);
            for draw in exact_draws.iter().filter(|d| !d.is_blend) {
                if let Some(body) = self.bodies.get(&draw.body).and_then(|b| b.exact.as_ref()) {
                    pipes.draw(&mut rpass, draw, body, &self.surf_bg);
                }
            }
        }

        // Pass 1b: Triangles with their own colors
        if dyn_mesh_vert_count > 0 {
            rpass.set_pipeline(&self.color_mesh_pipeline);
            rpass.set_bind_group(0, &self.color_mesh_bg, &[]);
            rpass.set_vertex_buffer(0, self.dyn_mesh_vb.slice(..));
            rpass.draw(0..dyn_mesh_vert_count, 0..1);
        }

        // Pass 1c: Procedural Anti-Aliased Multi-Scale Studio Floor Grid + Soft Contact Shadow
        rpass.set_pipeline(&self.floor_pipeline);
        rpass.set_bind_group(0, &self.floor_bg, &[]);
        rpass.draw(0..6, 0..1);

        // Pass 2: Alpha-blended X-Ray / Translucent Planar Curve Regions
        rpass.set_pipeline(&self.surf_blend_pipeline);
        for &(bid, slot, is_blend) in &surf_draws {
            if !is_blend {
                continue;
            }
            if let Some(gb) = self.bodies.get(&bid)
                && let (Some(vb), Some(ib)) = (&gb.surf_vb, &gb.surf_ib)
            {
                rpass.set_bind_group(0, &self.surf_bg, &[slot * UNIFORM_STRIDE as u32]);
                rpass.set_vertex_buffer(0, vb.slice(..));
                rpass.set_index_buffer(ib.slice(..), wgpu::IndexFormat::Uint32);
                rpass.draw_indexed(gb.triangles(), 0, 0..1);
            }
        }

        if let Some(pipes) = &self.exact {
            rpass.set_pipeline(&pipes.blend);
            for draw in exact_draws.iter().filter(|d| d.is_blend) {
                if let Some(body) = self.bodies.get(&draw.body).and_then(|b| b.exact.as_ref()) {
                    pipes.draw(&mut rpass, draw, body, &self.surf_bg);
                }
            }
        }

        // Pass 3: Depth-tested thick lines (Grid, Axes, CPlane, Edges, 3D Curves, Wire, Cages, Combs)
        rpass.set_pipeline(&self.line_depth_pipeline);
        for (src, slot) in &line_draws_depth {
            rpass.set_bind_group(0, &self.line_bg, &[*slot * UNIFORM_STRIDE as u32]);
            match *src {
                LineSource::AxisZ => {
                    rpass.set_vertex_buffer(0, self.axis_z_vb.slice(..));
                    rpass.draw(0..6, 0..1);
                }
                LineSource::BodyEdges(bid) => {
                    if let Some(gb) = self.bodies.get(&bid)
                        && let Some(vb) = &gb.edge_vb
                    {
                        rpass.set_vertex_buffer(0, vb.slice(..));
                        rpass.draw(0..6, 0..gb.edge_count);
                    }
                }
                LineSource::BodyTanEdges(bid) => {
                    if let Some(gb) = self.bodies.get(&bid)
                        && let Some(vb) = &gb.tan_edge_vb
                    {
                        rpass.set_vertex_buffer(0, vb.slice(..));
                        rpass.draw(0..6, 0..gb.tan_edge_count);
                    }
                }
                LineSource::BodyWire(bid) => {
                    if let Some(gb) = self.bodies.get(&bid)
                        && let Some(vb) = &gb.wire_vb
                    {
                        rpass.set_vertex_buffer(0, vb.slice(..));
                        rpass.draw(0..6, 0..gb.wire_count);
                    }
                }
                LineSource::BodyCage(bid) => {
                    if let Some(gb) = self.bodies.get(&bid)
                        && let Some(vb) = &gb.cage_vb
                    {
                        rpass.set_vertex_buffer(0, vb.slice(..));
                        rpass.draw(0..6, 0..gb.cage_count);
                    }
                }
                LineSource::BodyCombs(bid) => {
                    if let Some(gb) = self.bodies.get(&bid)
                        && let Some(vb) = &gb.comb_vb
                    {
                        rpass.set_vertex_buffer(0, vb.slice(..));
                        rpass.draw(0..6, 0..gb.comb_count);
                    }
                }
                LineSource::DynRange { start_inst, count } => {
                    rpass.set_vertex_buffer(0, self.dyn_line_vb.slice(..));
                    rpass.draw(0..6, start_inst..(start_inst + count));
                }
            }
        }

        // Pass 4: Depth-disabled overlay lines (Picked Face, Picked Edges, Error Flash, Modal Axes, 3D Gizmos)
        rpass.set_pipeline(&self.line_overlay_pipeline);
        for (src, slot) in &line_draws_overlay {
            rpass.set_bind_group(0, &self.line_bg, &[*slot * UNIFORM_STRIDE as u32]);
            if let LineSource::DynRange { start_inst, count } = *src {
                rpass.set_vertex_buffer(0, self.dyn_line_vb.slice(..));
                rpass.draw(0..6, start_inst..(start_inst + count));
            }
        }

        // Pass 5: Depth-disabled circular CV Handles
        if !pt_draws.is_empty() {
            rpass.set_pipeline(&self.point_overlay_pipeline);
            for (src, slot) in &pt_draws {
                rpass.set_bind_group(0, &self.point_bg, &[*slot * UNIFORM_STRIDE as u32]);
                match *src {
                    PtSource::BodyCvs(bid) => {
                        if let Some(gb) = self.bodies.get(&bid)
                            && let Some(vb) = &gb.cv_vb
                        {
                            rpass.set_vertex_buffer(0, vb.slice(..));
                            rpass.draw(0..6, 0..gb.cv_count);
                        }
                    }
                    PtSource::DynRange { start_inst, count } => {
                        rpass.set_vertex_buffer(0, self.dyn_point_vb.slice(..));
                        rpass.draw(0..6, start_inst..(start_inst + count));
                    }
                }
            }
        }
    }

    fn blit_to_egui(&self, render_pass: &mut wgpu::RenderPass<'static>) {
        let Some(targets) = &self.targets else {
            return;
        };
        render_pass.set_pipeline(&self.blit_pipeline);
        render_pass.set_bind_group(0, &targets.blit_bg, &[]);
        render_pass.draw(0..3, 0..1);
    }
}

// ===================== Safe Buffer & Uniform Packing Helpers (Zero Unsafe) =====================

fn create_buffer_with_data(
    device: &wgpu::Device,
    queue: &wgpu::Queue,
    label: &str,
    usage: wgpu::BufferUsages,
    bytes: &[u8],
) -> wgpu::Buffer {
    let size = (bytes.len().max(4) as u64).next_multiple_of(4);
    let buf = device.create_buffer(&wgpu::BufferDescriptor {
        label: Some(label),
        size,
        usage: usage | wgpu::BufferUsages::COPY_DST,
        mapped_at_creation: false,
    });
    if !bytes.is_empty() {
        queue.write_buffer(&buf, 0, bytes);
    }
    buf
}

fn floats(values: &[[f32; 4]]) -> Vec<u8> {
    values
        .iter()
        .flatten()
        .flat_map(|v| v.to_le_bytes())
        .collect()
}

fn make_dyn_ub(
    device: &wgpu::Device,
    bgl: &wgpu::BindGroupLayout,
    label: &str,
    slots: usize,
    bind_size: u64,
) -> (wgpu::Buffer, wgpu::BindGroup) {
    let buf = device.create_buffer(&wgpu::BufferDescriptor {
        label: Some(label),
        size: (slots * UNIFORM_STRIDE) as u64,
        usage: wgpu::BufferUsages::UNIFORM | wgpu::BufferUsages::COPY_DST,
        mapped_at_creation: false,
    });
    let bg = device.create_bind_group(&wgpu::BindGroupDescriptor {
        label: Some(label),
        layout: bgl,
        entries: &[wgpu::BindGroupEntry {
            binding: 0,
            resource: wgpu::BindingResource::Buffer(wgpu::BufferBinding {
                buffer: &buf,
                offset: 0,
                size: NonZeroU64::new(bind_size),
            }),
        }],
    });
    (buf, bg)
}

#[inline]
fn push_f32(out: &mut Vec<u8>, v: f32) {
    out.extend_from_slice(&v.to_le_bytes());
}

#[inline]
fn push_i32(out: &mut Vec<u8>, v: i32) {
    out.extend_from_slice(&v.to_le_bytes());
}

#[inline]
fn push_mat4(out: &mut Vec<u8>, m: &Mat4) {
    for col in m {
        for &v in col {
            push_f32(out, v);
        }
    }
}

#[inline]
fn push_seg(out: &mut Vec<u8>, a: DVec3, b: DVec3) {
    push_f32(out, a.x as f32);
    push_f32(out, a.y as f32);
    push_f32(out, a.z as f32);
    push_f32(out, b.x as f32);
    push_f32(out, b.y as f32);
    push_f32(out, b.z as f32);
}

fn pack_segments(segs: &[[DVec3; 2]]) -> Vec<u8> {
    let mut out = Vec::with_capacity(segs.len() * 24);
    for &[a, b] in segs {
        push_seg(&mut out, a, b);
    }
    out
}

fn pack_points(pts: &[DVec3]) -> Vec<u8> {
    let mut out = Vec::with_capacity(pts.len() * 12);
    for &p in pts {
        push_f32(&mut out, p.x as f32);
        push_f32(&mut out, p.y as f32);
        push_f32(&mut out, p.z as f32);
    }
    out
}

#[allow(clippy::too_many_arguments)]
fn pack_surface_uniform(
    out: &mut Vec<u8>,
    vp: &Mat4,
    model: &Mat4,
    cam_pos: [f32; 3],
    color: [f32; 3],
    tint: [f32; 3],
    alpha: f32,
    mode: i32,
    sel_state: i32,
    clip_axis: i32,
    clip_pos: f32,
    clip_sign: f32,
    draft_min_tenths_deg: i32,
    diag_params: [f32; 4],
    pbr_params: [f32; 4],
) {
    let start = out.len();
    push_mat4(out, vp); // 0..64
    push_mat4(out, model); // 64..128
    push_f32(out, cam_pos[0]);
    push_f32(out, cam_pos[1]);
    push_f32(out, cam_pos[2]);
    push_f32(out, alpha); // 128..144
    push_f32(out, color[0]);
    push_f32(out, color[1]);
    push_f32(out, color[2]);
    push_f32(out, clip_pos); // 144..160
    push_f32(out, tint[0]);
    push_f32(out, tint[1]);
    push_f32(out, tint[2]);
    push_f32(out, clip_sign); // 160..176
    push_i32(out, mode);
    push_i32(out, sel_state);
    push_i32(out, clip_axis);
    push_i32(out, draft_min_tenths_deg); // 176..192
    push_f32(out, diag_params[0]);
    push_f32(out, diag_params[1]);
    push_f32(out, diag_params[2]);
    push_f32(out, diag_params[3]); // 192..208
    push_f32(out, pbr_params[0]);
    push_f32(out, pbr_params[1]);
    push_f32(out, pbr_params[2]);
    push_f32(out, pbr_params[3]); // 208..224
    out.resize(start + UNIFORM_STRIDE, 0);
}

fn pack_line_uniform(
    out: &mut Vec<u8>,
    vp: &Mat4,
    model: &Mat4,
    color: [f32; 4],
    viewport_px: [f32; 2],
    width_px: f32,
) {
    let start = out.len();
    push_mat4(out, vp); // 0..64
    push_mat4(out, model); // 64..128
    for c in color {
        push_f32(out, c);
    } // 128..144
    push_f32(out, viewport_px[0]);
    push_f32(out, viewport_px[1]);
    push_f32(out, width_px);
    push_f32(out, 0.0); // 144..160
    out.resize(start + UNIFORM_STRIDE, 0);
}

// ===================== WGSL Shaders =====================

const WGSL_BACKDROP: &str = r#"
struct BackdropUniform {
    center: vec4<f32>,
    edge: vec4<f32>,
};

@group(0) @binding(0) var<uniform> bd: BackdropUniform;

struct VsOut {
    @builtin(position) pos: vec4<f32>,
    @location(0) uv: vec2<f32>,
};

@vertex
fn vs_main(@builtin(vertex_index) vid: u32) -> VsOut {
    var pts = array<vec2<f32>, 3>(
        vec2<f32>(-1.0, -1.0),
        vec2<f32>(3.0, -1.0),
        vec2<f32>(-1.0, 3.0)
    );
    let p = pts[vid];
    var out: VsOut;
    out.pos = vec4<f32>(p, 0.9999, 1.0);
    out.uv = vec2<f32>(p.x * 0.5 + 0.5, 0.5 - p.y * 0.5);
    return out;
}

@fragment
fn fs_main(in: VsOut) -> @location(0) vec4<f32> {
    let d = length((in.uv - vec2<f32>(0.5, 0.42)) * vec2<f32>(1.15, 1.0));
    let t = smoothstep(0.0, 0.95, d);
    return vec4<f32>(mix(bd.center.rgb, bd.edge.rgb, t), 1.0);
}
"#;

const WGSL_FLOOR: &str = r#"
struct FloorUniform {
    vp: mat4x4<f32>,
    grid_color: vec4<f32>,
    shadow_disk: vec4<f32>, // xy=center, z=radius, w=strength
    eye_fade: vec4<f32>,    // xyz=eye, w=fade_dist
};

@group(0) @binding(0) var<uniform> fl: FloorUniform;

struct VsOut {
    @builtin(position) clip_pos: vec4<f32>,
    @location(0) w_pos: vec3<f32>,
};

@vertex
fn vs_main(@builtin(vertex_index) vid: u32) -> VsOut {
    let e = 85.0;
    var pts = array<vec2<f32>, 6>(
        vec2<f32>(-e, -e), vec2<f32>( e, -e), vec2<f32>( e,  e),
        vec2<f32>(-e, -e), vec2<f32>( e,  e), vec2<f32>(-e,  e),
    );
    let p = pts[vid];
    let wp = vec3<f32>(p.x, p.y, -0.002);
    var out: VsOut;
    out.w_pos = wp;
    out.clip_pos = fl.vp * vec4<f32>(wp, 1.0);
    return out;
}

fn grid_line(coord: vec2<f32>, spacing: f32) -> f32 {
    let c = coord / spacing;
    let d = abs(fract(c - 0.5) - 0.5) / max(fwidth(c), vec2<f32>(1e-4));
    let m = min(d.x, d.y);
    return 1.0 - clamp(m, 0.0, 1.0);
}

@fragment
fn fs_main(in: VsOut) -> @location(0) vec4<f32> {
    let p = in.w_pos.xy;
    let r = length(p);
    let radial_fade = 1.0 - smoothstep(fl.eye_fade.w * 0.35, fl.eye_fade.w, r);
    let v = normalize(fl.eye_fade.xyz - in.w_pos);
    let grazing = smoothstep(0.03, 0.18, abs(v.z));
    let fade = radial_fade * grazing;

    // Multi-scale anti-aliased metric grid (1-unit minor + 5-unit major)
    let minor = grid_line(p, 1.0) * 0.58;
    let major = grid_line(p, 5.0) * 1.0;
    let g_val = max(minor, major);

    // Crisp anti-aliased X (red) and Y (green) world axes on z = 0
    let fw = max(fwidth(p), vec2<f32>(1e-4));
    let ax_x = (1.0 - clamp(abs(p.y) / (fw.y * 1.45), 0.0, 1.0)) * radial_fade;
    let ax_y = (1.0 - clamp(abs(p.x) / (fw.x * 1.45), 0.0, 1.0)) * radial_fade;

    // Dual-lobe studio ambient contact shadow beneath the scene's z = 0 footprint
    // (tight dark contact core directly under the part + smooth wider ambient penumbra)
    let sd = length(p - fl.shadow_disk.xy) / max(fl.shadow_disk.z, 0.5);
    let core_ao = exp(-sd * sd * 3.6) * 0.62;
    let penumbra = exp(-sd * sd * 1.15) * 0.38;
    let shadow_a = clamp((core_ao + penumbra) * fl.shadow_disk.w * 1.18, 0.0, 0.62);

    var col = vec3<f32>(0.015, 0.022, 0.036);
    var alpha = shadow_a;

    let grid_a = g_val * fl.grid_color.a * fade * (0.65 + 0.55 * major);
    if (grid_a > 0.002) {
        let out_a = grid_a + alpha * (1.0 - grid_a);
        col = (fl.grid_color.rgb * grid_a + col * alpha * (1.0 - grid_a)) / max(out_a, 1e-4);
        alpha = out_a;
    }

    if (ax_x > 0.01) {
        let a = ax_x * 0.68;
        let out_a = a + alpha * (1.0 - a);
        col = (vec3<f32>(0.90, 0.30, 0.34) * a + col * alpha * (1.0 - a)) / max(out_a, 1e-4);
        alpha = out_a;
    }
    if (ax_y > 0.01) {
        let a = ax_y * 0.68;
        let out_a = a + alpha * (1.0 - a);
        col = (vec3<f32>(0.22, 0.82, 0.46) * a + col * alpha * (1.0 - a)) / max(out_a, 1e-4);
        alpha = out_a;
    }

    if (alpha < 0.002) {
        discard;
    }
    return vec4<f32>(col, clamp(alpha, 0.0, 0.92));
}
"#;

const WGSL_SURFACE: &str = r#"
struct SurfUniform {
    vp: mat4x4<f32>,
    model: mat4x4<f32>,
    cam_alpha: vec4<f32>,
    color_clip_pos: vec4<f32>,
    tint_clip_sign: vec4<f32>,
    flags: vec4<i32>, // x=mode, y=sel_state, z=clip_axis, w=draft_min_tenths
    diag_params: vec4<f32>, // x=zebra_freq, y=zebra_angle_rad, z=curv_gain, w=isophote_freq
    pbr_params: vec4<f32>, // x=metallic, y=roughness, z=clearcoat, w=env_strength
};

@group(0) @binding(0) var<uniform> u: SurfUniform;

struct VsIn {
    @location(0) pos: vec3<f32>,
    @location(1) nrm: vec3<f32>,
    @location(2) kh: vec2<f32>,
};

struct VsOut {
    @builtin(position) clip_pos: vec4<f32>,
    @location(0) w_pos: vec3<f32>,
    @location(1) w_nrm: vec3<f32>,
    @location(2) kh: vec2<f32>,
};

@vertex
fn vs_main(v: VsIn) -> VsOut {
    let wp = u.model * vec4<f32>(v.pos, 1.0);
    let m3 = mat3x3<f32>(u.model[0].xyz, u.model[1].xyz, u.model[2].xyz);
    var out: VsOut;
    out.w_pos = wp.xyz;
    out.w_nrm = normalize(m3 * v.nrm);
    out.kh = v.kh;
    out.clip_pos = u.vp * wp;
    return out;
}

fn d_ggx(ndh: f32, a: f32) -> f32 {
    let a2 = a * a;
    let denom = ndh * ndh * (a2 - 1.0) + 1.0;
    return a2 / max(3.14159265 * denom * denom, 1e-5);
}

fn v_smith_ggx(ndv: f32, ndl: f32, a: f32) -> f32 {
    let a2 = a * a;
    let gv = ndl * sqrt(ndv * ndv * (1.0 - a2) + a2);
    let gl = ndv * sqrt(ndl * ndl * (1.0 - a2) + a2);
    return 0.5 / max(gv + gl, 1e-4);
}

fn f_schlick(cos_t: f32, f0: vec3<f32>) -> vec3<f32> {
    let x = clamp(1.0 - cos_t, 0.0, 1.0);
    let x2 = x * x;
    return f0 + (vec3<f32>(1.0) - f0) * (x2 * x2 * x);
}

fn sample_studio_env(dir: vec3<f32>, rough: f32) -> vec3<f32> {
    let up = clamp(dir.z, -1.0, 1.0);
    let horizon = smoothstep(-0.14 - rough * 0.22, 0.16 + rough * 0.25, up);
    let ground = mix(vec3<f32>(0.11, 0.13, 0.17), vec3<f32>(0.28, 0.31, 0.37), clamp(up + 1.0, 0.0, 1.0));
    let sky = mix(vec3<f32>(0.84, 0.89, 0.96), vec3<f32>(0.34, 0.46, 0.64), pow(max(up, 0.0), 0.58));
    var env = mix(ground, sky, horizon);
    // Overhead key softbox + cool side fill strip (softened by roughness)
    let sharp = mix(0.92, 0.55, rough);
    let key_box = smoothstep(sharp, min(sharp + 0.12, 0.995), dot(dir, normalize(vec3<f32>(0.44, 0.58, 0.68))));
    let rim_box = smoothstep(sharp - 0.04, min(sharp + 0.14, 0.995), dot(dir, normalize(vec3<f32>(-0.68, -0.36, 0.63))));
    let boost = mix(1.0, 0.26, rough * rough);
    env = env + vec3<f32>(0.82, 0.85, 0.90) * key_box * boost + vec3<f32>(0.36, 0.46, 0.62) * rim_box * boost;
    return env;
}

fn eval_pbr_light(
    n: vec3<f32>,
    v: vec3<f32>,
    l: vec3<f32>,
    radiance: vec3<f32>,
    albedo: vec3<f32>,
    metallic: f32,
    a: f32,
    f0: vec3<f32>,
    clearcoat: f32,
) -> vec3<f32> {
    let ndl = max(dot(n, l), 0.0);
    if (ndl <= 0.0001) {
        return vec3<f32>(0.0);
    }
    let ndv = max(dot(n, v), 0.001);
    let h = normalize(l + v);
    let ndh = max(dot(n, h), 0.0);
    let vdh = max(dot(v, h), 0.0);

    let d = d_ggx(ndh, a);
    let vis = v_smith_ggx(ndv, ndl, a);
    let f = f_schlick(vdh, f0);
    let spec = d * vis * f;
    let kd = (vec3<f32>(1.0) - f) * (1.0 - metallic);
    var contrib = (kd * albedo / 3.14159265 + spec) * radiance * ndl;

    if (clearcoat > 0.01) {
        let cc_a = 0.085;
        let cc_d = d_ggx(ndh, cc_a);
        let cc_v = v_smith_ggx(ndv, ndl, cc_a);
        let cc_f = f_schlick(vdh, vec3<f32>(0.04));
        contrib = contrib + cc_d * cc_v * cc_f * clearcoat * radiance * ndl * 0.72;
    }
    return contrib;
}

fn turbo(v: f32) -> vec3<f32> {
    let t = clamp(v * 0.5 + 0.5, 0.0, 1.0);
    let c0 = vec3<f32>(0.08, 0.25, 0.85);
    let c1 = vec3<f32>(0.05, 0.78, 0.82);
    let c2 = vec3<f32>(0.18, 0.82, 0.35);
    let c3 = vec3<f32>(0.98, 0.82, 0.14);
    let c4 = vec3<f32>(0.90, 0.16, 0.14);
    if (t < 0.25) { return mix(c0, c1, t * 4.0); }
    if (t < 0.50) { return mix(c1, c2, (t - 0.25) * 4.0); }
    if (t < 0.75) { return mix(c2, c3, (t - 0.50) * 4.0); }
    return mix(c3, c4, (t - 0.75) * 4.0);
}

@fragment
fn fs_main(in: VsOut, @builtin(front_facing) is_front: bool) -> @location(0) vec4<f32> {
    return shade(in.w_pos, in.w_nrm, in.kh, is_front);
}

fn shade(w_pos: vec3<f32>, w_nrm: vec3<f32>, kh: vec2<f32>, is_front: bool) -> vec4<f32> {
    let n = normalize(select(-w_nrm, w_nrm, is_front));
    let v = normalize(u.cam_alpha.xyz - w_pos);
    let r = reflect(-v, n);
    let z_freq = max(u.diag_params.x, 2.0);
    let z_ang = u.diag_params.y;
    let c_gain = max(u.diag_params.z, 0.1);
    let iso_freq = max(u.diag_params.w, 2.0);
    let z_axis = normalize(vec3<f32>(sin(z_ang), 0.0, cos(z_ang)));
    let zebra_s = sin(acos(clamp(dot(r, z_axis), -1.0, 1.0)) * z_freq);
    let zebra_aa = max(fwidth(zebra_s), 0.02);
    let l_iso = normalize(vec3<f32>(
        0.55 * cos(z_ang) + 0.45 * sin(z_ang),
        0.52 * sin(z_ang) + 0.30,
        0.78 * cos(z_ang) + 0.22,
    ));
    let iso_s = sin(acos(clamp(dot(n, l_iso), -1.0, 1.0)) * iso_freq);
    let iso_aa = max(fwidth(iso_s), 0.02);

    let clip_axis = u.flags.z;
    if (clip_axis > 0) {
        var coord = w_pos.z;
        if (clip_axis == 1) { coord = w_pos.x; }
        else if (clip_axis == 2) { coord = w_pos.y; }
        if ((coord - u.color_clip_pos.w) * u.tint_clip_sign.w > 0.0) {
            discard;
        }
    }

    let l1 = normalize(vec3<f32>(0.55, 0.72, 0.92));
    let l2 = normalize(vec3<f32>(-0.70, -0.45, 0.45));
    let ndl1 = max(dot(n, l1), 0.0);
    let ndl2 = max(dot(n, l2), 0.0);
    let hemi = 0.5 + 0.5 * n.z;
    let fres = pow(1.0 - max(dot(n, v), 0.0), 3.0);
    let spec = pow(max(dot(n, normalize(l1 + v)), 0.0), 48.0);

    var base = u.color_clip_pos.xyz * u.tint_clip_sign.xyz;
    let sel_state = u.flags.y;
    if (sel_state == 1) {
        base = mix(base, vec3<f32>(0.26, 0.80, 0.99), 0.28);
    } else if (sel_state == 2) {
        base = mix(base, vec3<f32>(0.99, 0.58, 0.20), 0.34);
    }

    if (clip_axis > 0 && !is_front) {
        return vec4<f32>(vec3<f32>(0.96, 0.52, 0.16) * (0.45 + 0.50 * ndl1), 1.0);
    }

    let mode = u.flags.x;
    let alpha = u.cam_alpha.w;
    if (mode == 0) {
        let metallic = clamp(u.pbr_params.x, 0.0, 1.0);
        let rough = clamp(u.pbr_params.y, 0.06, 0.96);
        let clearcoat = clamp(u.pbr_params.z, 0.0, 1.0);
        let env_str = clamp(u.pbr_params.w, 0.1, 1.6);
        let a = max(rough * rough, 0.012);
        let f0 = mix(vec3<f32>(0.04), base, metallic);
        let ndv = max(dot(n, v), 0.001);

        // 3-point studio softbox Cook-Torrance GGX lighting (key + cool fill + warm rim)
        let l3 = normalize(vec3<f32>(0.18, -0.82, 0.54));
        var lo = eval_pbr_light(n, v, l1, vec3<f32>(2.15, 2.10, 2.04), base, metallic, a, f0, clearcoat)
            + eval_pbr_light(n, v, l2, vec3<f32>(0.88, 0.98, 1.16), base, metallic, a, f0, clearcoat)
            + eval_pbr_light(n, v, l3, vec3<f32>(0.58, 0.54, 0.50), base, metallic, a, f0, clearcoat);

        // Studio HDRI-style IBL diffuse + specular + clearcoat reflection
        let f_env = f0 + (max(vec3<f32>(1.0 - rough), f0) - f0) * pow(1.0 - ndv, 5.0);
        let kd_env = (vec3<f32>(1.0) - f_env) * (1.0 - metallic);
        let env_diff = mix(vec3<f32>(0.24, 0.27, 0.33), vec3<f32>(0.68, 0.73, 0.80), hemi);
        let env_spec = sample_studio_env(r, rough) * f_env * env_str;
        var col = kd_env * base * env_diff + env_spec * mix(0.42, 0.88, metallic) + lo;
        if (clearcoat > 0.01) {
            let cc_env = sample_studio_env(r, 0.08) * f_schlick(ndv, vec3<f32>(0.04)) * clearcoat * 0.52;
            col = col + cc_env;
        }
        // Subtle soft-shoulder filmic compression so high-metallic highlights remain crisp
        col = col / (col + vec3<f32>(0.42)) * 1.38;
        let eff_alpha = select(alpha, clamp(alpha + fres * 0.42, alpha, 0.92), alpha < 0.98);
        return vec4<f32>(clamp(col, vec3<f32>(0.0), vec3<f32>(1.0)), eff_alpha);
    } else if (mode == 1) {
        let band = smoothstep(-zebra_aa, zebra_aa, zebra_s);
        let zcol = mix(vec3<f32>(0.06, 0.07, 0.10), vec3<f32>(0.95, 0.97, 1.0), band) * (0.88 + 0.12 * ndl1);
        return vec4<f32>(zcol, alpha);
    } else if (mode == 7) {
        let cc1 = pow(max(dot(n, normalize(l1 + v)), 0.0), 140.0) * 0.95;
        let cc2 = pow(max(dot(n, normalize(l2 + v)), 0.0), 65.0) * 0.40;
        let col = mix(base, vec3<f32>(0.92, 0.94, 0.98) * u.tint_clip_sign.xyz, 0.36) * (0.24 + 0.20 * hemi + 0.62 * ndl1)
            + vec3<f32>(1.0) * (cc1 + cc2)
            + vec3<f32>(0.28, 0.45, 0.68) * fres * 0.65;
        return vec4<f32>(col, alpha);
    } else if (mode == 8) {
        let h = smoothstep(-0.12, 0.14, r.z);
        let ground = mix(vec3<f32>(0.10, 0.12, 0.16), vec3<f32>(0.32, 0.36, 0.42), clamp(r.z + 1.0, 0.0, 1.0));
        let sky = mix(vec3<f32>(0.88, 0.93, 1.0), vec3<f32>(0.24, 0.36, 0.56), pow(max(r.z, 0.0), 0.55));
        let strip = smoothstep(0.86, 0.97, dot(r, normalize(vec3<f32>(0.4, 0.6, 0.7))));
        let env = mix(ground, sky, h) + vec3<f32>(0.9) * strip;
        return vec4<f32>(env * mix(u.tint_clip_sign.xyz, base + vec3<f32>(0.32), 0.24), alpha);
    } else if (mode == 3) {
        return vec4<f32>(turbo(kh.x * 8.0 * c_gain) * (0.68 + 0.32 * ndl1), alpha);
    } else if (mode == 9) {
        return vec4<f32>(turbo(kh.y * 3.5 * c_gain) * (0.68 + 0.32 * ndl1), alpha);
    } else if (mode == 10) {
        let max_k = abs(kh.y) + sqrt(max(0.0, kh.y * kh.y - kh.x));
        return vec4<f32>(turbo(max_k * 2.2 * c_gain - 1.0) * (0.68 + 0.32 * ndl1), alpha);
    } else if (mode == 4) {
        return vec4<f32>(n * 0.5 + vec3<f32>(0.5), alpha);
    } else if (mode == 11) {
        // Real-time GPU Mold Draft-Angle Analysis (+Z pull direction)
        let draft_deg = degrees(asin(clamp(n.z, -1.0, 1.0)));
        let min_d = max(f32(u.flags.w) * 0.1, 0.25);
        var dcol = vec3<f32>(0.96, 0.74, 0.16);
        if (draft_deg >= min_d) {
            dcol = vec3<f32>(0.18, 0.82, 0.46);
        } else if (draft_deg <= -min_d) {
            dcol = vec3<f32>(0.92, 0.24, 0.26);
        }
        return vec4<f32>(dcol * (0.54 + 0.16 * hemi + 0.34 * ndl1), alpha);
    } else if (mode == 12) {
        // Real-time GPU Class-A Isophote Contour Lines (constant N·L angle bands)
        let line_band = 1.0 - smoothstep(0.0, iso_aa * 2.2, abs(iso_s));
        let neutral = vec3<f32>(0.84, 0.87, 0.91) * (0.42 + 0.18 * hemi + 0.42 * ndl1) + vec3<f32>(0.16) * spec;
        let icol = mix(neutral, vec3<f32>(0.06, 0.12, 0.24), line_band * 0.88);
        return vec4<f32>(icol, alpha);
    } else {
        let col = base * (0.35 + 0.55 * ndl1) + vec3<f32>(0.20, 0.50, 0.80) * fres;
        return vec4<f32>(col, 0.40);
    }
}
"#;

const WGSL_COLOR_MESH: &str = r#"
struct ColorMeshUniform {
    vp: mat4x4<f32>,
    eye: vec4<f32>,
};

@group(0) @binding(0) var<uniform> u: ColorMeshUniform;

struct VsIn {
    @location(0) pos: vec3<f32>,
    @location(1) nrm: vec3<f32>,
    @location(2) col: vec4<f32>,
};

struct VsOut {
    @builtin(position) clip_pos: vec4<f32>,
    @location(0) w_pos: vec3<f32>,
    @location(1) w_nrm: vec3<f32>,
    @location(2) col: vec4<f32>,
};

@vertex
fn vs_main(v: VsIn) -> VsOut {
    var out: VsOut;
    out.w_pos = v.pos;
    out.w_nrm = normalize(v.nrm);
    out.col = v.col;
    out.clip_pos = u.vp * vec4<f32>(v.pos, 1.0);
    return out;
}

@fragment
fn fs_main(in: VsOut, @builtin(front_facing) is_front: bool) -> @location(0) vec4<f32> {
    let n = normalize(select(-in.w_nrm, in.w_nrm, is_front));
    let l1 = normalize(vec3<f32>(0.55, 0.72, 0.92));
    let l2 = normalize(vec3<f32>(-0.70, -0.45, 0.45));
    let ndl1 = max(dot(n, l1), 0.0);
    let ndl2 = max(dot(n, l2), 0.0);
    let hemi = 0.5 + 0.5 * n.z;
    let lit = in.col.rgb * (0.50 + 0.16 * hemi + 0.36 * ndl1 + 0.14 * ndl2);
    return vec4<f32>(lit, in.col.a);
}
"#;

const WGSL_THICK_LINE: &str = r#"
struct LineUniform {
    vp: mat4x4<f32>,
    model: mat4x4<f32>,
    color: vec4<f32>,
    vp_width: vec4<f32>, // xy=viewport_px, z=width_px
};

@group(0) @binding(0) var<uniform> u: LineUniform;

struct VsOut {
    @builtin(position) pos: vec4<f32>,
    @location(0) edge: f32,
};

@vertex
fn vs_main(
    @builtin(vertex_index) vid: u32,
    @location(0) a_in: vec3<f32>,
    @location(1) b_in: vec3<f32>,
) -> VsOut {
    let mvp = u.vp * u.model;
    var ca = mvp * vec4<f32>(a_in, 1.0);
    var cb = mvp * vec4<f32>(b_in, 1.0);

    var out: VsOut;
    if (ca.w <= 0.001 && cb.w <= 0.001) {
        out.pos = vec4<f32>(0.0, 0.0, -2.0, 1.0);
        out.edge = 0.0;
        return out;
    }
    // Clip segment cleanly against near plane w = 0.005 so lines never invert behind camera
    let w_near = 0.005;
    if (ca.w < w_near) {
        let t = (w_near - ca.w) / (cb.w - ca.w);
        ca = mix(ca, cb, t);
    } else if (cb.w < w_near) {
        let t = (w_near - cb.w) / (ca.w - cb.w);
        cb = mix(cb, ca, t);
    }

    let vp = max(u.vp_width.xy, vec2<f32>(1.0, 1.0));
    let sa = (ca.xy / ca.w) * vp * 0.5;
    let sb = (cb.xy / cb.w) * vp * 0.5;
    var dir = sb - sa;
    let len = length(dir);
    if (len > 1e-4) {
        dir = dir / len;
    } else {
        dir = vec2<f32>(1.0, 0.0);
    }
    let perp = vec2<f32>(-dir.y, dir.x);

    // 6 vertices forming 2 triangles for this line quad
    var end_idx = array<u32, 6>(0u, 1u, 1u, 0u, 1u, 0u);
    var side_s  = array<f32, 6>(-1.0, -1.0, 1.0, -1.0, 1.0, 1.0);

    let is_b = end_idx[vid] == 1u;
    let s = side_s[vid];
    let c = select(ca, cb, is_b);
    let half_px = max(u.vp_width.z, 1.0) * 0.5 + 0.55;
    let offset_ndc = (perp * s * half_px) * (2.0 / vp);

    out.pos = vec4<f32>(c.xy + offset_ndc * c.w, c.z, c.w);
    out.edge = s;
    return out;
}

@fragment
fn fs_main(in: VsOut) -> @location(0) vec4<f32> {
    let aa = 1.0 - smoothstep(0.58, 1.0, abs(in.edge));
    return vec4<f32>(u.color.rgb, u.color.a * aa);
}
"#;

const WGSL_POINT: &str = r#"
struct PtUniform {
    vp: mat4x4<f32>,
    model: mat4x4<f32>,
    color: vec4<f32>,
    vp_size: vec4<f32>, // xy=viewport_px, z=diameter_px
};

@group(0) @binding(0) var<uniform> u: PtUniform;

struct VsOut {
    @builtin(position) pos: vec4<f32>,
    @location(0) local: vec2<f32>,
};

@vertex
fn vs_main(@builtin(vertex_index) vid: u32, @location(0) pt: vec3<f32>) -> VsOut {
    let c = (u.vp * u.model) * vec4<f32>(pt, 1.0);
    var corners = array<vec2<f32>, 6>(
        vec2<f32>(-1.0, -1.0), vec2<f32>(1.0, -1.0), vec2<f32>(1.0, 1.0),
        vec2<f32>(-1.0, -1.0), vec2<f32>(1.0, 1.0),  vec2<f32>(-1.0, 1.0),
    );
    let loc = corners[vid];
    let vp = max(u.vp_size.xy, vec2<f32>(1.0, 1.0));
    let rad_px = u.vp_size.z * 0.5;
    let off = (loc * rad_px) * (2.0 / vp);
    var out: VsOut;
    out.pos = vec4<f32>(c.xy + off * c.w, c.z, c.w);
    out.local = loc;
    return out;
}

@fragment
fn fs_main(in: VsOut) -> @location(0) vec4<f32> {
    let r = length(in.local);
    if (r > 1.0) { discard; }
    let rim = smoothstep(0.68, 0.94, r);
    let aa = 1.0 - smoothstep(0.86, 1.0, r);
    let col = mix(u.color.rgb, vec3<f32>(0.04, 0.06, 0.10), rim * 0.72);
    return vec4<f32>(col, u.color.a * aa);
}
"#;

const WGSL_BLIT: &str = r#"
@group(0) @binding(0) var src_tex: texture_2d<f32>;
@group(0) @binding(1) var src_smp: sampler;

struct VsOut {
    @builtin(position) pos: vec4<f32>,
    @location(0) uv: vec2<f32>,
};

@vertex
fn vs_main(@builtin(vertex_index) vid: u32) -> VsOut {
    var pts = array<vec2<f32>, 3>(
        vec2<f32>(-1.0, -1.0),
        vec2<f32>(3.0, -1.0),
        vec2<f32>(-1.0, 3.0)
    );
    let p = pts[vid];
    var out: VsOut;
    out.pos = vec4<f32>(p, 0.0, 1.0);
    out.uv = vec2<f32>(p.x * 0.5 + 0.5, 0.5 - p.y * 0.5);
    return out;
}

@fragment
fn fs_gamma_passthrough(in: VsOut) -> @location(0) vec4<f32> {
    return textureSample(src_tex, src_smp, in.uv);
}

fn srgb_to_linear(c: vec3<f32>) -> vec3<f32> {
    let lo = c / 12.92;
    let hi = pow((c + vec3<f32>(0.055)) / 1.055, vec3<f32>(2.4));
    return select(hi, lo, c <= vec3<f32>(0.04045));
}

@fragment
fn fs_to_linear(in: VsOut) -> @location(0) vec4<f32> {
    let s = textureSample(src_tex, src_smp, in.uv);
    return vec4<f32>(srgb_to_linear(s.rgb), s.a);
}
"#;

#[cfg(test)]
mod tests {
    use super::*;
    use crate::camera::Camera;
    use crate::document::BodyKind;

    fn block_on_ready<F: std::future::Future>(fut: F) -> F::Output {
        let mut fut = std::pin::pin!(fut);
        let waker = std::task::Waker::noop();
        let mut cx = std::task::Context::from_waker(waker);
        loop {
            if let std::task::Poll::Ready(out) = fut.as_mut().poll(&mut cx) {
                return out;
            }
            std::thread::yield_now();
        }
    }

    #[test]
    fn build_doc_uploads_and_uniform_packing_match_wgsl_layouts() {
        let mut doc = StudioDoc::new();
        let uploads = build_doc_uploads(&doc, &[]);
        assert!(!uploads.is_empty());
        assert!(uploads.iter().any(|u| u.tri_count > 0 && u.edge_count > 0));

        // Surfacing preset exercises NURBS cages, curvature combs, and CVs
        doc.execute_command(r#"{"op":"preset","preset":"surfacing"}"#)
            .expect("load surfacing preset");
        let surf_uploads = build_doc_uploads(&doc, &[]);
        assert!(
            surf_uploads
                .iter()
                .any(|u| u.cage_count > 0 && u.cv_count > 0)
        );

        // Exact WGSL uniform stride verification (SurfUniform 224B -> 256B, LineUniform 160B -> 256B)
        let mut su = Vec::new();
        pack_surface_uniform(
            &mut su,
            &MAT4_IDENTITY,
            &MAT4_IDENTITY,
            [5.0, 5.0, 5.0],
            [0.6, 0.7, 0.8],
            [1.0, 1.0, 1.0],
            1.0,
            0,
            0,
            0,
            0.0,
            1.0,
            20,
            [16.0, 0.0, 1.0, 14.0],
            [0.88, 0.28, 0.08, 1.05],
        );
        assert_eq!(su.len(), UNIFORM_STRIDE);

        let mut lu = Vec::new();
        pack_line_uniform(
            &mut lu,
            &MAT4_IDENTITY,
            &MAT4_IDENTITY,
            [1.0, 0.8, 0.2, 1.0],
            [1280.0, 720.0],
            2.0,
        );
        assert_eq!(lu.len(), UNIFORM_STRIDE);
    }

    #[test]
    fn headless_wgpu_compiles_all_wgsl_shaders_and_renders_starter_scene() {
        let instance = wgpu::Instance::new(wgpu::InstanceDescriptor::new_without_display_handle());
        let adapter = block_on_ready(instance.request_adapter(&wgpu::RequestAdapterOptions {
            power_preference: wgpu::PowerPreference::LowPower,
            compatible_surface: None,
            force_fallback_adapter: false,
            ..Default::default()
        }))
        .or_else(|_| {
            block_on_ready(instance.request_adapter(&wgpu::RequestAdapterOptions {
                power_preference: wgpu::PowerPreference::LowPower,
                compatible_surface: None,
                force_fallback_adapter: true,
                ..Default::default()
            }))
        });

        let Ok(adapter) = adapter else {
            // Headless CI without GPU or software adapter: skip device execution gracefully.
            return;
        };
        let info = adapter.get_info();
        println!(
            "wgpu headless test adapter: {} ({:?})",
            info.name, info.backend
        );
        let Ok((device, queue)) =
            block_on_ready(adapter.request_device(&wgpu::DeviceDescriptor::default()))
        else {
            return;
        };

        let guard = device.push_error_scope(wgpu::ErrorFilter::Validation);
        let mut renderer =
            CadGpuRenderer::new(&device, &queue, wgpu::TextureFormat::Bgra8UnormSrgb);
        // Not a reason to fail for users, but for us.
        assert_eq!(
            renderer.exact.is_some(),
            device.limits().max_storage_buffers_per_shader_stage >= 3
        );
        // Also verify non-sRGB blit path shader/pipeline creation
        let _linear_renderer =
            CadGpuRenderer::new(&device, &queue, wgpu::TextureFormat::Bgra8Unorm);

        let mut doc = StudioDoc::new();
        doc.execute_command(r#"{"op":"create_curve","kind":"circle","radius":2.0,"z":0.0}"#)
            .expect("add closed curve region");
        let uploads = build_doc_uploads(&doc, &[]);
        let mut cam = Camera::default();
        cam.frame_scene(&doc, &[]);
        let vp = cam.view_proj(640.0 / 480.0);
        let eye = cam.basis().eye;

        let bodies: Vec<BodyDrawCmd> = doc
            .bodies
            .iter()
            .map(|b| BodyDrawCmd {
                id: b.id,
                model: MAT4_IDENTITY,
                color: b.color,
                alpha: if matches!(b.kind, BodyKind::Curve3D { .. }) {
                    0.25
                } else {
                    b.material.alpha()
                },
                pbr_params: b.material.pbr_params(),
                sel_state: 1,
                is_curve: matches!(b.kind, BodyKind::Curve3D { .. }),
                is_polygon: false,
                draw_edges: true,
                edge_color: [0.3, 0.7, 1.0, 0.9],
                edge_width: 1.5,
                draw_tangent_edges: true,
                tan_edge_color: [0.5, 0.7, 0.9, 0.55],
                tan_edge_width: 1.05,
                draw_wire: true,
                draw_cage: true,
                draw_combs: true,
                draw_cvs: true,
                cv_size: 7.0,
            })
            .collect();

        let frame = ViewportFrame {
            doc_rev: 1,
            uploads: Some(uploads),
            preview: None,
            vp,
            eye: [eye.x as f32, eye.y as f32, eye.z as f32],
            shader_mode: 1, // Zebra exercises fwidth() path in WGSL_SURFACE
            rep_mode: false,
            mat_tint: [1.0, 1.0, 1.0],
            xray: false,
            clip_axis: 3,
            clip_pos: 1.5,
            clip_sign: 1.0,
            draft_min_deg: 2.0,
            zebra_freq: 16.0,
            zebra_angle_deg: 22.5,
            curv_gain: 1.0,
            isophote_freq: 14.0,
            backdrop_center: [0.195, 0.222, 0.272],
            backdrop_edge: [0.122, 0.140, 0.178],
            grid_color: [0.30, 0.35, 0.44, 0.34],
            shadow_disk: [0.0, 0.0, 4.0, 0.30],
            bodies,
            dyn_color_tris: vec![DynamicColorTri {
                positions: [
                    DVec3::new(0.0, 0.0, 0.0),
                    DVec3::new(1.0, 0.0, 0.0),
                    DVec3::new(0.0, 1.0, 0.0),
                ],
                normal: DVec3::Z,
                colors: [
                    [0.08, 0.25, 0.85, 0.95],
                    [0.18, 0.82, 0.35, 0.95],
                    [0.90, 0.16, 0.14, 0.95],
                ],
            }],
            dyn_lines: vec![DynamicLineBatch {
                segments: vec![[DVec3::ZERO, DVec3::new(1.0, 1.0, 1.0)]],
                model: MAT4_IDENTITY,
                color: [1.0, 0.8, 0.2, 1.0],
                width_px: 2.5,
                depth_test: false,
            }],
            dyn_points: vec![DynamicPointBatch {
                points: vec![DVec3::new(0.0, 0.0, 1.0)],
                color: [0.2, 0.95, 1.0, 1.0],
                size_px: 10.0,
            }],
        };

        let mut enc = device.create_command_encoder(&wgpu::CommandEncoderDescriptor {
            label: Some("headless_test_enc"),
        });
        renderer.render_offscreen(&device, &queue, &mut enc, 320, 240, &frame);
        // Also verify Daylight Light theme + GPU Mold Draft Analysis (mode 11) on the same pipelines
        let mut light_frame = frame.clone();
        light_frame.shader_mode = 11;
        light_frame.backdrop_center = [0.945, 0.958, 0.976];
        light_frame.backdrop_edge = [0.835, 0.862, 0.902];
        light_frame.grid_color = [0.56, 0.62, 0.70, 0.36];
        renderer.render_offscreen(&device, &queue, &mut enc, 320, 240, &light_frame);
        // Also verify GPU Class-A Isophote Contour Analysis (mode 12)
        let mut iso_frame = frame.clone();
        iso_frame.shader_mode = 12;
        renderer.render_offscreen(&device, &queue, &mut enc, 320, 240, &iso_frame);
        queue.submit(Some(enc.finish()));
        let _ = device.poll(wgpu::PollType::wait_indefinitely());

        let err = block_on_ready(guard.pop());
        assert!(
            err.is_none(),
            "wgpu validation error during CAD rendering: {err:?}"
        );
    }

    /// Draws the surfaces of a document without anything else, and gives the pixels back.
    fn draw(
        doc: &StudioDoc,
        cam: &Camera,
        mode: i32,
        exact: bool,
        (w, h): (u32, u32),
    ) -> Option<Vec<[u8; 4]>> {
        let instance = wgpu::Instance::new(wgpu::InstanceDescriptor::new_without_display_handle());
        let adapter =
            block_on_ready(instance.request_adapter(&wgpu::RequestAdapterOptions::default()))
                .ok()?;
        let (device, queue) =
            block_on_ready(adapter.request_device(&wgpu::DeviceDescriptor::default())).ok()?;
        let guard = device.push_error_scope(wgpu::ErrorFilter::Validation);
        let mut renderer = CadGpuRenderer::new(&device, &queue, wgpu::TextureFormat::Bgra8Unorm);
        renderer.exact.as_ref()?;
        let mut uploads = build_doc_uploads(doc, &[]);
        if !exact {
            Arc::make_mut(&mut uploads)
                .iter_mut()
                .for_each(|u| u.exact = None);
        }
        let eye = cam.basis().eye;
        let command = |b: &SceneBody| BodyDrawCmd {
            id: b.id,
            model: MAT4_IDENTITY,
            color: b.color,
            alpha: 1.0,
            pbr_params: b.material.pbr_params(),
            sel_state: 0,
            is_curve: false,
            is_polygon: false,
            draw_edges: false,
            edge_color: [0.0; 4],
            edge_width: 1.0,
            draw_tangent_edges: false,
            tan_edge_color: [0.0; 4],
            tan_edge_width: 1.0,
            draw_wire: false,
            draw_cage: false,
            draw_combs: false,
            draw_cvs: false,
            cv_size: 1.0,
        };
        let frame = ViewportFrame {
            doc_rev: 1,
            uploads: Some(uploads),
            preview: None,
            vp: cam.view_proj(w as f32 / h as f32),
            eye: [eye.x as f32, eye.y as f32, eye.z as f32],
            shader_mode: mode,
            rep_mode: false,
            mat_tint: [1.0; 3],
            xray: false,
            clip_axis: 0,
            clip_pos: 0.0,
            clip_sign: 1.0,
            draft_min_deg: 2.0,
            zebra_freq: 16.0,
            zebra_angle_deg: 0.0,
            curv_gain: 1.0,
            isophote_freq: 14.0,
            backdrop_center: [0.0; 3],
            backdrop_edge: [0.0; 3],
            grid_color: [0.0; 4],
            shadow_disk: [0.0; 4],
            bodies: doc
                .bodies
                .iter()
                .filter(|b| b.visible)
                .map(command)
                .collect(),
            dyn_color_tris: Vec::new(),
            dyn_lines: Vec::new(),
            dyn_points: Vec::new(),
        };
        let mut encoder = device.create_command_encoder(&wgpu::CommandEncoderDescriptor::default());
        renderer.render_offscreen(&device, &queue, &mut encoder, w, h, &frame);
        let pixels = device.create_buffer(&wgpu::BufferDescriptor {
            label: None,
            size: u64::from(w * h * 4),
            usage: wgpu::BufferUsages::COPY_DST | wgpu::BufferUsages::MAP_READ,
            mapped_at_creation: false,
        });
        encoder.copy_texture_to_buffer(
            renderer.targets.as_ref()?.resolved.as_image_copy(),
            wgpu::TexelCopyBufferInfo {
                buffer: &pixels,
                layout: wgpu::TexelCopyBufferLayout {
                    offset: 0,
                    bytes_per_row: Some(w * 4),
                    rows_per_image: None,
                },
            },
            wgpu::Extent3d {
                width: w,
                height: h,
                depth_or_array_layers: 1,
            },
        );
        queue.submit(Some(encoder.finish()));
        pixels
            .slice(..)
            .map_async(wgpu::MapMode::Read, |r| r.unwrap());
        device.poll(wgpu::PollType::wait_indefinitely()).unwrap();
        let err = block_on_ready(guard.pop());
        assert!(err.is_none(), "{err:?}");
        let out: Vec<[u8; 4]> = pixels
            .slice(..)
            .get_mapped_range()
            .unwrap()
            .as_chunks::<4>()
            .0
            .to_vec();
        if let Ok(dir) = std::env::var("AETHER_SHOTS") {
            let name = std::thread::current()
                .name()
                .unwrap_or("x")
                .replace("::", "_");
            let serial = std::fs::read_dir(&dir).unwrap().count();
            let mut ppm = format!("P6 {w} {h} 255\n").into_bytes();
            ppm.extend(out.iter().flat_map(|p| [p[0], p[1], p[2]]));
            std::fs::write(format!("{dir}/{name}-{serial:02}.ppm"), ppm).unwrap();
        }
        Some(out)
    }

    /// Pixels of `mode` 4 that are off from the normals of a sphere at the origin: those inside of
    /// it that differ by more than a rounding error, and those at the outline that are wrongly
    /// covered.
    fn wrong_on_sphere(
        cam: &Camera,
        radius: f64,
        pixels: &[[u8; 4]],
        (w, h): (u32, u32),
    ) -> (usize, usize) {
        let b = cam.basis();
        let (right, up) = (b.right, b.up);
        let forward = (cam.target - b.eye).normalize();
        let tan = (0.75f64 * 0.5).tan();
        let (mut inner, mut outline) = (0, 0);
        for (k, got) in pixels.iter().enumerate() {
            let (x, y) = ((k as u32 % w) as f64 + 0.5, (k as u32 / w) as f64 + 0.5);
            let (x, y) = (x / f64::from(w) * 2.0 - 1.0, 1.0 - y / f64::from(h) * 2.0);
            let ray = (forward + right * (x * tan * f64::from(w) / f64::from(h)) + up * (y * tan))
                .normalize();
            let along = -b.eye.dot(ray);
            // How far inside of the outline, in pixels.
            let miss = (b.eye + ray * along).length();
            let depth = (radius - miss) / (along * tan * 2.0 / f64::from(h));
            let covered = got.iter().take(3).any(|c| *c > 0);
            // The lines of the axes are always there.
            let close = |axis: DVec3| {
                let across = ray.cross(axis);
                let nearest = b.eye.dot(across.normalize()).abs()
                    / (b.eye.length() * tan * 2.0 / f64::from(h));
                nearest < 4.0
            };
            if depth.abs() < 1.0 || [DVec3::X, DVec3::Y, DVec3::Z].into_iter().any(close) {
                continue;
            }
            if covered != (depth > 0.0) {
                outline += 1;
            } else if covered && depth > 3.0 {
                let n = (b.eye + ray * (along - (radius * radius - miss * miss).sqrt())) / radius;
                let want = [n.x, n.y, n.z].map(|c| (c * 0.5 + 0.5) * 255.0);
                inner += usize::from(
                    want.iter()
                        .zip(got)
                        .any(|(a, b)| (a - f64::from(*b)).abs() > 1.6),
                );
            }
        }
        (inner, outline)
    }

    #[test]
    fn a_sphere_is_drawn_exactly_from_far_and_near() {
        let size = (256, 192);
        let mut doc = StudioDoc::new();
        doc.bodies.clear();
        doc.execute_command(r#"{"op":"create_sphere","r":1.0,"x":0.0,"y":0.0,"z":0.0}"#)
            .unwrap();
        let mut cam = Camera::default();
        cam.target = DVec3::ZERO;
        for (dist, target) in [(4.0, DVec3::ZERO), (1.3, DVec3::new(0.0, 0.0, 0.9))] {
            cam.dist = dist;
            cam.target = target;
            let Some(pixels) = draw(&doc, &cam, 4, true, size) else {
                return; // No graphics card, not even one in software.
            };
            assert!(pixels.iter().any(|p| p[0] > 0));
            assert_eq!(
                wrong_on_sphere(&cam, 1.0, &pixels, size),
                (0, 0),
                "at {dist}"
            );
        }
        // The triangles, which are still there for other cards, are not that good.
        let size = (1024, 768);
        cam.dist = 2.6;
        cam.target = DVec3::ZERO;
        let [exact, triangles] = [true, false]
            .map(|e| wrong_on_sphere(&cam, 1.0, &draw(&doc, &cam, 4, e, size).unwrap(), size));
        // Only the normals tell them apart. Some pixels of the axes count as outline in both.
        assert!(
            exact.0 == 0 && triangles.0 > 1000,
            "{exact:?} {triangles:?}"
        );
    }

    #[test]
    fn a_rational_surface_is_the_same_sphere() {
        let size = (256, 192);
        let mut doc = StudioDoc::new();
        doc.bodies.clear();
        doc.execute_command(r#"{"op":"create_sphere","r":1.0,"x":0.0,"y":0.0,"z":0.0}"#)
            .unwrap();
        let sphere =
            kernel_geom::NurbsSurface::sphere(kernel_geom::Axis3::world(DVec3::ZERO), 1.0).unwrap();
        doc.bodies[0].kind = BodyKind::surface(sphere);
        let mut cam = Camera::default();
        (cam.target, cam.dist) = (DVec3::ZERO, 4.0);
        let Some(pixels) = draw(&doc, &cam, 4, true, size) else {
            return;
        };
        assert_eq!(wrong_on_sphere(&cam, 1.0, &pixels, size), (0, 0));
        // All of its Gaussian curvature is 1, so that map has the colour of it only.
        let map = draw(&doc, &cam, 3, true, size).unwrap();
        let middle = map[(size.1 / 2 * size.0 + size.0 / 2) as usize];
        assert!(middle[0] > middle[2] * 3, "{middle:?}");
    }

    #[test]
    fn surfaces_are_made_again_only_for_changed_bodies() {
        let mut doc = StudioDoc::new();
        doc.bodies.clear();
        doc.execute_command(r#"{"op":"create_sphere","r":1.0,"x":0.0,"y":0.0,"z":0.0}"#)
            .unwrap();
        doc.execute_command(r#"{"op":"create_sphere","r":1.0,"x":5.0,"y":0.0,"z":0.0}"#)
            .unwrap();
        let first = build_doc_uploads(&doc, &[]);
        let moved = doc.bodies[1].id;
        doc.execute_command(&format!(
            r#"{{"op":"translate","id":{moved},"dx":1.0,"dy":0.0,"dz":0.0}}"#
        ))
        .unwrap();
        let second = build_doc_uploads(&doc, &first);
        let same = |k: usize| {
            Arc::ptr_eq(
                first[k].exact.as_ref().unwrap(),
                second[k].exact.as_ref().unwrap(),
            )
        };
        assert!(same(0));
        assert!(!same(1));
    }
}
