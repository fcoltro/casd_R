//! The renderer: what the graphics card gets, and the order of drawing.

use std::collections::HashMap;
use std::sync::Arc;

use eframe::egui_wgpu::wgpu;

use crate::render::exact::ExactSurfaces;
use crate::render::pack::{floats, pack_segments};
use crate::render::pipelines::create_buffer_with_data;
use crate::render::uploads::{BodyUpload, PREVIEW_ID, ViewportFrame};

pub(crate) const MSAA_SAMPLES: u32 = 4;

pub(crate) const UNIFORM_STRIDE: usize = 256;

pub(crate) struct GpuBodyBuffers {
    /// What the buffers hold.
    from: Arc<BodyUpload>,
    pub(crate) surf_vb: Option<wgpu::Buffer>,
    pub(crate) surf_ib: Option<wgpu::Buffer>,
    pub(crate) tri_count: u32,
    pub(crate) edge_vb: Option<wgpu::Buffer>,
    pub(crate) edge_count: u32,
    pub(crate) tan_edge_vb: Option<wgpu::Buffer>,
    pub(crate) tan_edge_count: u32,
    pub(crate) wire_vb: Option<wgpu::Buffer>,
    pub(crate) wire_count: u32,
    pub(crate) cage_vb: Option<wgpu::Buffer>,
    pub(crate) cage_count: u32,
    pub(crate) comb_vb: Option<wgpu::Buffer>,
    pub(crate) comb_count: u32,
    pub(crate) cv_vb: Option<wgpu::Buffer>,
    pub(crate) cv_count: u32,
    pub(crate) exact: Option<GpuExact>,
}

impl GpuBodyBuffers {
    /// The triangles that are drawn: none of a body with exact surfaces.
    pub(crate) fn triangles(&self) -> std::ops::Range<u32> {
        0..if self.exact.is_some() {
            0
        } else {
            self.tri_count
        }
    }
}

/// The exact surfaces of a body on the graphics card.
pub(crate) struct GpuExact {
    pub(crate) surfaces: Arc<ExactSurfaces>,
    group: wgpu::BindGroup,
}

/// Cells drawn with the same grid.
pub(crate) struct ExactDraw {
    pub(crate) body: u64,
    pub(crate) slot: u32,
    pub(crate) is_blend: bool,
    pub(crate) level: u32,
    pub(crate) cells: std::ops::Range<u32>,
}

/// What draws exact surfaces. Needs storage buffers, which some old graphics cards do not have.
pub(crate) struct ExactPipelines {
    pub(crate) opaque: wgpu::RenderPipeline,
    pub(crate) blend: wgpu::RenderPipeline,
    pub(crate) layout: wgpu::BindGroupLayout,
    /// Triangles of the grid of each level.
    pub(crate) grids: Vec<(wgpu::Buffer, u32)>,
    pub(crate) instances: wgpu::Buffer,
    pub(crate) cap_bytes: usize,
}

impl ExactPipelines {
    pub(crate) fn draw(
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

pub(crate) struct OffscreenTargets {
    width: u32,
    height: u32,
    pub(crate) msaa_color_view: wgpu::TextureView,
    #[cfg_attr(not(test), expect(dead_code, reason = "tests read it back"))]
    resolved: wgpu::Texture,
    pub(crate) resolved_view: wgpu::TextureView,
    pub(crate) depth_view: wgpu::TextureView,
    blit_bg: wgpu::BindGroup,
}

pub(crate) struct CadGpuRenderer {
    // Pipelines
    pub(crate) backdrop_pipeline: wgpu::RenderPipeline,
    pub(crate) floor_pipeline: wgpu::RenderPipeline,
    pub(crate) surf_opaque_pipeline: wgpu::RenderPipeline,
    pub(crate) surf_blend_pipeline: wgpu::RenderPipeline,
    pub(crate) exact: Option<ExactPipelines>,
    pub(crate) color_mesh_pipeline: wgpu::RenderPipeline,
    pub(crate) line_depth_pipeline: wgpu::RenderPipeline,
    pub(crate) line_overlay_pipeline: wgpu::RenderPipeline,
    pub(crate) point_overlay_pipeline: wgpu::RenderPipeline,
    pub(crate) blit_pipeline: wgpu::RenderPipeline,
    // Shared dynamic uniform layouts & growing staging buffers
    pub(crate) backdrop_ub: wgpu::Buffer,
    pub(crate) backdrop_bg: wgpu::BindGroup,
    pub(crate) floor_ub: wgpu::Buffer,
    pub(crate) floor_bg: wgpu::BindGroup,
    pub(crate) color_mesh_ub: wgpu::Buffer,
    pub(crate) color_mesh_bg: wgpu::BindGroup,
    pub(crate) surf_bgl: wgpu::BindGroupLayout,
    pub(crate) line_bgl: wgpu::BindGroupLayout,
    pub(crate) point_bgl: wgpu::BindGroupLayout,
    pub(crate) blit_bgl: wgpu::BindGroupLayout,
    pub(crate) blit_sampler: wgpu::Sampler,
    pub(crate) surf_ub: wgpu::Buffer,
    pub(crate) surf_bg: wgpu::BindGroup,
    pub(crate) surf_cap_slots: usize,
    pub(crate) line_ub: wgpu::Buffer,
    pub(crate) line_bg: wgpu::BindGroup,
    pub(crate) line_cap_slots: usize,
    pub(crate) point_ub: wgpu::Buffer,
    pub(crate) point_bg: wgpu::BindGroup,
    pub(crate) point_cap_slots: usize,
    // Static vertical Z axis
    pub(crate) axis_z_vb: wgpu::Buffer,
    // Dynamic per-frame color mesh, line & point vertex buffers
    pub(crate) dyn_mesh_vb: wgpu::Buffer,
    pub(crate) dyn_mesh_cap_bytes: usize,
    pub(crate) dyn_line_vb: wgpu::Buffer,
    pub(crate) dyn_line_cap_bytes: usize,
    pub(crate) dyn_point_vb: wgpu::Buffer,
    pub(crate) dyn_point_cap_bytes: usize,
    // Cached scene body GPU buffers
    pub(crate) uploaded_rev: u64,
    /// Number of the live preview in `bodies`, 0 for none.
    pub(crate) uploaded_preview: u64,
    pub(crate) bodies: HashMap<u64, GpuBodyBuffers>,
    pub(crate) targets: Option<OffscreenTargets>,
}

impl CadGpuRenderer {
    pub(crate) fn ensure_targets(&mut self, device: &wgpu::Device, width: u32, height: u32) {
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

    pub(crate) fn sync_uploads(
        &mut self,
        device: &wgpu::Device,
        queue: &wgpu::Queue,
        frame: &ViewportFrame,
    ) {
        if frame.doc_rev != self.uploaded_rev
            && let Some(uploads) = &frame.uploads
        {
            let wanted: HashMap<u64, _> = uploads.iter().map(|u| (u.id, u)).collect();
            (self.bodies).retain(|id, b| wanted.get(id).is_some_and(|u| Arc::ptr_eq(u, &b.from)));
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
        uploads: &[Arc<BodyUpload>],
        flag: u64,
    ) {
        for u in uploads {
            if (self.bodies.get(&(u.id | flag))).is_some_and(|b| Arc::ptr_eq(u, &b.from)) {
                continue;
            }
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
                    })
                });
            let wires = exact.as_ref().map(|e| pack_segments(&e.surfaces.wires));
            let wires = wires.as_ref().unwrap_or(&u.wire_segs);
            self.bodies.insert(
                u.id | flag,
                GpuBodyBuffers {
                    from: u.clone(),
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

    pub(crate) fn blit_to_egui(&self, render_pass: &mut wgpu::RenderPass<'static>) {
        let Some(targets) = &self.targets else {
            return;
        };
        render_pass.set_pipeline(&self.blit_pipeline);
        render_pass.set_bind_group(0, &targets.blit_bg, &[]);
        render_pass.draw(0..3, 0..1);
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use kernel_math::DVec3;

    use crate::render::pack::{pack_line_uniform, pack_surface_uniform};
    use crate::view::matrix::MAT4_IDENTITY;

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
        // Also verify the light theme + GPU Mold Draft Analysis (mode 11) on the same pipelines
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
                .for_each(|u| Arc::make_mut(u).exact = None);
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
        let same = |k: usize| Arc::ptr_eq(&first[k], &second[k]);
        assert!(same(0));
        assert!(!same(1));
    }
}
