//! Everything the renderer makes once: shaders, pipelines and buffers.

use std::borrow::Cow;
use std::collections::HashMap;
use std::num::NonZeroU64;

use eframe::egui_wgpu::wgpu;
use kernel_math::DVec3;

use crate::render::exact::MAX_LEVEL;
use crate::render::pack::{make_dyn_ub, pack_segments};
use crate::render::renderer::{CadGpuRenderer, ExactPipelines, MSAA_SAMPLES};
use crate::render::shaders::{
    WGSL_BACKDROP, WGSL_BLIT, WGSL_COLOR_MESH, WGSL_FLOOR, WGSL_POINT, WGSL_SURFACE,
    WGSL_THICK_LINE,
};
use crate::render::{exact, shaders};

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
                    [WGSL_SURFACE, shaders::WGSL_EXACT].concat(),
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
}

pub(crate) fn create_buffer_with_data(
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
