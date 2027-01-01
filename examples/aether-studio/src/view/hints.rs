//! What is marked under the pointer, and the outlines of things not made yet.

use kernel_math::DVec3;

use crate::app::options::CreateTool;
use crate::app::state::StudioApp;
use crate::render::uploads::DynamicLineBatch;
use crate::view::matrix::MAT4_IDENTITY;

impl StudioApp {
    pub(crate) fn append_hover_preselect(&self, dyn_lines: &mut Vec<DynamicLineBatch>) {
        if self.modal.is_some() {
            return;
        }
        if let Some((bid, eidx)) = self.hover_edge
            && let Some(b) = self.doc.bodies.iter().find(|x| x.id == bid)
            && let Some(em) = b.cache.edges_meta.iter().find(|e| e.edge_index == eidx)
        {
            dyn_lines.push(DynamicLineBatch {
                segments: em.segments().collect(),
                model: self.body_model_matrix(bid),
                color: [1.0, 0.90, 0.35, 0.92],
                width_px: 3.0,
                depth_test: false,
            });
            return;
        }
        if let Some((bid, fidx)) = self.hover_face
            && let Some(b) = self.doc.bodies.iter().find(|x| x.id == bid)
            && let Some(fm) = b.cache.faces_meta.iter().find(|f| f.face_index == fidx)
            && !fm.boundary_segments.is_empty()
        {
            dyn_lines.push(DynamicLineBatch {
                segments: fm.boundary_segments.clone(),
                model: self.body_model_matrix(bid),
                color: [0.30, 0.92, 1.0, 0.85],
                width_px: 2.4,
                depth_test: false,
            });
            return;
        }
        if let Some(bid) = self.hover_body_id
            && !self.selected_ids.contains(&bid)
            && let Some(b) = self.doc.bodies.iter().find(|x| x.id == bid)
            && b.visible
        {
            let mn = b.cache.aabb_min;
            let mx = b.cache.aabb_max;
            let d = (mx - mn) * 0.16;
            let mut segs = Vec::with_capacity(24);
            for (cx, sx) in [(mn.x, d.x), (mx.x, -d.x)] {
                for (cy, sy) in [(mn.y, d.y), (mx.y, -d.y)] {
                    for (cz, sz) in [(mn.z, d.z), (mx.z, -d.z)] {
                        let c = DVec3::new(cx, cy, cz);
                        segs.push([c, c + DVec3::new(sx, 0.0, 0.0)]);
                        segs.push([c, c + DVec3::new(0.0, sy, 0.0)]);
                        segs.push([c, c + DVec3::new(0.0, 0.0, sz)]);
                    }
                }
            }
            dyn_lines.push(DynamicLineBatch {
                segments: segs,
                model: self.body_model_matrix(bid),
                color: [0.34, 0.82, 1.0, 0.65],
                width_px: 1.7,
                depth_test: true,
            });
        }
    }

    /// With `exact` the live preview shows the result, and only planes are left to draw.
    pub(crate) fn append_tool_ghost_preview(
        &self,
        dyn_lines: &mut Vec<DynamicLineBatch>,
        exact: bool,
    ) {
        let Some(tool) = self.create_tool else {
            return;
        };
        let ghost_cyan = [0.20, 0.92, 0.96, 0.84];
        let push_box_wire = |segs: &mut Vec<[DVec3; 2]>, mn: DVec3, mx: DVec3| {
            let c = [
                DVec3::new(mn.x, mn.y, mn.z),
                DVec3::new(mx.x, mn.y, mn.z),
                DVec3::new(mx.x, mx.y, mn.z),
                DVec3::new(mn.x, mx.y, mn.z),
                DVec3::new(mn.x, mn.y, mx.z),
                DVec3::new(mx.x, mn.y, mx.z),
                DVec3::new(mx.x, mx.y, mx.z),
                DVec3::new(mn.x, mx.y, mx.z),
            ];
            for (i, j) in [
                (0, 1),
                (1, 2),
                (2, 3),
                (3, 0),
                (4, 5),
                (5, 6),
                (6, 7),
                (7, 4),
                (0, 4),
                (1, 5),
                (2, 6),
                (3, 7),
            ] {
                segs.push([c[i], c[j]]);
            }
        };

        match tool {
            CreateTool::Box if !exact => {
                let mut segs = Vec::with_capacity(12);
                let mn = DVec3::new(
                    self.params.pos_x - self.params.box_w * 0.5,
                    self.params.pos_y - self.params.box_d * 0.5,
                    self.params.pos_z,
                );
                let mx = DVec3::new(
                    self.params.pos_x + self.params.box_w * 0.5,
                    self.params.pos_y + self.params.box_d * 0.5,
                    self.params.pos_z + self.params.box_h,
                );
                push_box_wire(&mut segs, mn, mx);
                dyn_lines.push(DynamicLineBatch {
                    segments: segs,
                    model: MAT4_IDENTITY,
                    color: ghost_cyan,
                    width_px: 2.0,
                    depth_test: true,
                });
            }
            CreateTool::Cylinder if !exact => {
                let mut segs = Vec::with_capacity(56);
                let n = 24usize;
                let r = self.params.cyl_r;
                let h = self.params.cyl_h;
                let (cx, cy, cz) = (self.params.pos_x, self.params.pos_y, self.params.pos_z);
                for k in 0..n {
                    let a0 = std::f64::consts::TAU * (k as f64) / (n as f64);
                    let a1 = std::f64::consts::TAU * ((k + 1) as f64) / (n as f64);
                    let b0 = DVec3::new(cx + r * a0.cos(), cy + r * a0.sin(), cz);
                    let b1 = DVec3::new(cx + r * a1.cos(), cy + r * a1.sin(), cz);
                    let t0 = b0 + DVec3::Z * h;
                    let t1 = b1 + DVec3::Z * h;
                    segs.push([b0, b1]);
                    segs.push([t0, t1]);
                    if k % 6 == 0 {
                        segs.push([b0, t0]);
                    }
                }
                dyn_lines.push(DynamicLineBatch {
                    segments: segs,
                    model: MAT4_IDENTITY,
                    color: ghost_cyan,
                    width_px: 2.0,
                    depth_test: true,
                });
            }
            CreateTool::Sphere if !exact => {
                let mut segs = Vec::with_capacity(96);
                let n = 28usize;
                let r = self.params.sph_r;
                let c = DVec3::new(self.params.pos_x, self.params.pos_y, self.params.pos_z);
                for k in 0..n {
                    let a0 = std::f64::consts::TAU * (k as f64) / (n as f64);
                    let a1 = std::f64::consts::TAU * ((k + 1) as f64) / (n as f64);
                    segs.push([
                        c + DVec3::new(r * a0.cos(), r * a0.sin(), 0.0),
                        c + DVec3::new(r * a1.cos(), r * a1.sin(), 0.0),
                    ]);
                    segs.push([
                        c + DVec3::new(r * a0.cos(), 0.0, r * a0.sin()),
                        c + DVec3::new(r * a1.cos(), 0.0, r * a1.sin()),
                    ]);
                    segs.push([
                        c + DVec3::new(0.0, r * a0.cos(), r * a0.sin()),
                        c + DVec3::new(0.0, r * a1.cos(), r * a1.sin()),
                    ]);
                }
                dyn_lines.push(DynamicLineBatch {
                    segments: segs,
                    model: MAT4_IDENTITY,
                    color: ghost_cyan,
                    width_px: 1.9,
                    depth_test: true,
                });
            }
            CreateTool::Mirror => {
                let (origin, u, v) = match self.params.mirror_plane.as_str() {
                    "xz" => (DVec3::ZERO, DVec3::X, DVec3::Z),
                    "xy" => (DVec3::ZERO, DVec3::X, DVec3::Y),
                    _ => (DVec3::ZERO, DVec3::Y, DVec3::Z),
                };
                let s = 3.2;
                let mut segs = Vec::with_capacity(14);
                for i in -2..=2 {
                    let fi = f64::from(i) * (s * 0.5);
                    segs.push([origin + u * fi - v * s, origin + u * fi + v * s]);
                    segs.push([origin - u * s + v * fi, origin + u * s + v * fi]);
                }
                dyn_lines.push(DynamicLineBatch {
                    segments: segs,
                    model: MAT4_IDENTITY,
                    color: ghost_cyan,
                    width_px: 2.0,
                    depth_test: false,
                });
            }
            CreateTool::Array if !exact => {
                for b in self
                    .doc
                    .bodies
                    .iter()
                    .filter(|b| self.selected_ids.contains(&b.id))
                {
                    let count = self.params.array_count.clamp(2, 24);
                    let mut segs = Vec::new();
                    let mn = b.cache.aabb_min;
                    let mx = b.cache.aabb_max;
                    let cen = (mn + mx) * 0.5;
                    let half = (mx - mn) * 0.5;
                    for k in 1..count {
                        let off = if self.params.array_radial {
                            let total = self.params.array_deg;
                            let parts = if total > 359.999 { count } else { count - 1 };
                            let (sin, cos) =
                                (total.to_radians() * (k as f64) / (parts as f64)).sin_cos();
                            let turn = |a: f64, b: f64| (a * cos - b * sin, a * sin + b * cos);
                            let mut to = cen;
                            match self.params.array_axis.as_str() {
                                "x" => (to.y, to.z) = turn(cen.y, cen.z),
                                "y" => (to.z, to.x) = turn(cen.z, cen.x),
                                _ => (to.x, to.y) = turn(cen.x, cen.y),
                            }
                            to - cen
                        } else {
                            DVec3::new(
                                self.params.array_step,
                                self.params.array_dy,
                                self.params.array_dz,
                            ) * (k as f64)
                        };
                        push_box_wire(&mut segs, cen + off - half, cen + off + half);
                    }
                    if !segs.is_empty() {
                        dyn_lines.push(DynamicLineBatch {
                            segments: segs,
                            model: MAT4_IDENTITY,
                            color: ghost_cyan,
                            width_px: 1.6,
                            depth_test: true,
                        });
                    }
                }
            }
            _ => {}
        }
    }
}
