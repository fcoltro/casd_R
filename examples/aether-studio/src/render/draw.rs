//! Drawing one frame.

use eframe::egui_wgpu::wgpu;

use crate::render::exact::{Lens, MAX_LEVEL};
use crate::render::pack::{
    make_dyn_ub, pack_line_uniform, pack_surface_uniform, push_f32, push_mat4, push_seg,
};
use crate::render::renderer::{CadGpuRenderer, ExactDraw, UNIFORM_STRIDE};
use crate::render::uploads::ViewportFrame;
use crate::view::matrix::{MAT4_IDENTITY, Mat4};

impl CadGpuRenderer {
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
}
