//! The renderer: what the graphics card gets, and the order of drawing.

use std::borrow::Cow;
use std::collections::HashMap;
use std::num::NonZeroU64;
use std::sync::Arc;

use eframe::egui_wgpu::wgpu;
use kernel_math::DVec3;

use crate::render::exact::{ExactSurfaces, Lens, MAX_LEVEL};
use crate::render::pack::{
    floats, make_dyn_ub, pack_line_uniform, pack_segments, pack_surface_uniform, push_f32,
    push_mat4, push_seg,
};
use crate::render::shaders::{
    WGSL_BACKDROP, WGSL_BLIT, WGSL_COLOR_MESH, WGSL_FLOOR, WGSL_POINT, WGSL_SURFACE,
    WGSL_THICK_LINE,
};
use crate::render::uploads::{BodyUpload, PREVIEW_ID, ViewportFrame};
use crate::render::{exact, shaders};
use crate::view::matrix::{MAT4_IDENTITY, Mat4};

const MSAA_SAMPLES: u32 = 4;

pub(crate) const UNIFORM_STRIDE: usize = 256;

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

pub(crate) struct CadGpuRenderer {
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
    pub(crate) fn new(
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
                    [WGSL_SURFACE, shaders::WGSL].concat(),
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
                    let indices = exact::grid_indices(level);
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

    pub(crate) fn render_offscreen(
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

    pub(crate) fn blit_to_egui(&self, render_pass: &mut wgpu::RenderPass<'static>) {
        let Some(targets) = &self.targets else {
            return;
        };
        render_pass.set_pipeline(&self.blit_pipeline);
        render_pass.set_bind_group(0, &targets.blit_bg, &[]);
        render_pass.draw(0..3, 0..1);
    }
}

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

#[cfg(test)]
mod tests {
    use super::*;

    use crate::document::state::{SceneBody, StudioDoc};
    use crate::objects::kind::BodyKind;
    use crate::render::uploads::{
        BodyDrawCmd, DynamicColorTri, DynamicLineBatch, DynamicPointBatch, build_doc_uploads,
    };
    use crate::view::camera::Camera;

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
