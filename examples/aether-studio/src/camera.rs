use std::time::Instant;

use eframe::egui::{Pos2, Rect};
use kernel_math::DVec3;

use crate::document::{BodyKind, StudioDoc};

/// Column-major 4×4 matrix matching WGSL `mat4x4<f32>` layout (`m[col][row]`).
pub type Mat4 = [[f32; 4]; 4];

pub const MAT4_IDENTITY: Mat4 = [
    [1.0, 0.0, 0.0, 0.0],
    [0.0, 1.0, 0.0, 0.0],
    [0.0, 0.0, 1.0, 0.0],
    [0.0, 0.0, 0.0, 1.0],
];

/// Active cubic ease-out camera transition.
#[derive(Debug, Clone)]
struct CameraAnim {
    from_yaw: f64,
    from_pitch: f64,
    from_dist: f64,
    from_target: DVec3,
    to_yaw: f64,
    to_pitch: f64,
    to_dist: f64,
    to_target: DVec3,
    started: Instant,
    duration_s: f64,
}

/// Orbiting 3D CAD viewport camera supporting Perspective & Orthographic projection
/// and smooth cubic ease-out view transitions.
#[derive(Debug, Clone)]
pub struct Camera {
    pub yaw: f64,
    pub pitch: f64,
    pub dist: f64,
    pub target: DVec3,
    pub ortho: bool,
    anim: Option<CameraAnim>,
}

impl Default for Camera {
    fn default() -> Self {
        Self {
            yaw: 0.72,
            pitch: 0.48,
            dist: 14.5,
            target: DVec3::new(0.0, 0.0, 1.1),
            ortho: false,
            anim: None,
        }
    }
}

/// Orthonormal camera basis vectors in world space.
#[derive(Debug, Clone, Copy)]
pub struct CameraBasis {
    pub eye: DVec3,
    pub fwd: DVec3,
    pub right: DVec3,
    pub up: DVec3,
}

impl Camera {
    pub fn basis(&self) -> CameraBasis {
        let cp = self.pitch.cos();
        let eye = DVec3::new(
            self.target.x + self.dist * cp * self.yaw.cos(),
            self.target.y + self.dist * cp * self.yaw.sin(),
            self.target.z + self.dist * self.pitch.sin(),
        );
        let fwd = (self.target - eye).normalize();
        let right_raw = DVec3::new(fwd.y, -fwd.x, 0.0);
        let right = if right_raw.length_squared() > 1e-12 {
            right_raw.normalize()
        } else {
            DVec3::X
        };
        let up = right.cross(fwd).normalize();
        CameraBasis {
            eye,
            fwd,
            right,
            up,
        }
    }

    /// Computes the WebGPU (`z ∈ [0, 1]`) View-Projection matrix for a viewport aspect ratio.
    pub fn view_proj(&self, aspect: f32) -> Mat4 {
        let b = self.basis();
        let view = mat4_look_at(b.eye, self.target, DVec3::Z);
        let fovy = 0.75_f32;
        let proj = if self.ortho {
            let half_h = (self.dist as f32) * (fovy * 0.5).tan();
            mat4_ortho_wgpu(half_h, aspect.max(0.05), -180.0, 250.0)
        } else {
            mat4_persp_wgpu(fovy, aspect.max(0.05), 0.1, 250.0)
        };
        mat4_mul(proj, view)
    }

    pub fn snap_view(&mut self, view: &str) {
        self.anim = None;
        if let Some((y, p)) = Self::preset_angles(view) {
            self.yaw = y;
            self.pitch = p;
        }
    }

    fn preset_angles(view: &str) -> Option<(f64, f64)> {
        use std::f64::consts::FRAC_PI_2;
        match view {
            "iso" => Some((0.72, 0.48)),
            "top" => Some((-FRAC_PI_2, 1.52)),
            "bot" => Some((-FRAC_PI_2, -1.52)),
            "front" => Some((-FRAC_PI_2, 0.01)),
            "back" => Some((FRAC_PI_2, 0.01)),
            "right" => Some((0.0, 0.01)),
            "left" => Some((std::f64::consts::PI, 0.01)),
            _ => None,
        }
    }

    /// Starts a smooth cubic ease-out camera transition using shortest-arc yaw interpolation.
    pub fn animate_to(&mut self, yaw: f64, pitch: f64, dist: f64, target: DVec3, duration_s: f64) {
        let mut dyaw = (yaw - self.yaw) % std::f64::consts::TAU;
        if dyaw > std::f64::consts::PI {
            dyaw -= std::f64::consts::TAU;
        } else if dyaw < -std::f64::consts::PI {
            dyaw += std::f64::consts::TAU;
        }
        self.anim = Some(CameraAnim {
            from_yaw: self.yaw,
            from_pitch: self.pitch,
            from_dist: self.dist,
            from_target: self.target,
            to_yaw: self.yaw + dyaw,
            to_pitch: pitch.clamp(-1.53, 1.53),
            to_dist: dist.clamp(1.2, 90.0),
            to_target: target,
            started: Instant::now(),
            duration_s: duration_s.max(0.05),
        });
    }

    /// Smoothly animates to a canonical CAD view (`iso`, `top`, `front`, `right`, etc.).
    pub fn snap_view_animated(&mut self, view: &str) {
        if let Some((y, p)) = Self::preset_angles(view) {
            self.animate_to(y, p, self.dist, self.target, 0.22);
        }
    }

    /// Smoothly animates the camera to frame the scene or selected bodies.
    pub fn frame_scene_animated(&mut self, doc: &StudioDoc, selected_ids: &[u64]) {
        let (target, dist) = Self::compute_frame_target(doc, selected_ids);
        self.animate_to(self.yaw, self.pitch, dist, target, 0.24);
    }

    /// Smoothly rotates camera 180° around Z without altering pitch or zoom.
    pub fn turn_around_animated(&mut self) {
        self.animate_to(
            self.yaw + std::f64::consts::PI,
            self.pitch,
            self.dist,
            self.target,
            0.26,
        );
    }

    /// Advances any active camera transition; returns `true` if still animating.
    pub fn step_animation(&mut self) -> bool {
        let Some(a) = self.anim.clone() else {
            return false;
        };
        let raw_t = (a.started.elapsed().as_secs_f64() / a.duration_s).clamp(0.0, 1.0);
        let ease = 1.0 - (1.0 - raw_t).powi(3);
        self.yaw = a.from_yaw + (a.to_yaw - a.from_yaw) * ease;
        self.pitch = a.from_pitch + (a.to_pitch - a.from_pitch) * ease;
        self.dist = a.from_dist + (a.to_dist - a.from_dist) * ease;
        self.target = a.from_target + (a.to_target - a.from_target) * ease;
        if raw_t >= 1.0 {
            self.anim = None;
            false
        } else {
            true
        }
    }

    /// Returns whether a smooth camera transition is currently in flight.
    pub fn is_animating(&self) -> bool {
        self.anim.is_some()
    }

    /// Computes approximate screen pixels per 1.0 kernel world unit at the focus depth.
    pub fn pixels_per_world_unit(&self, viewport_height_px: f32) -> f64 {
        let half_h_world = self.dist * (0.75_f64 * 0.5).tan();
        if half_h_world <= 1e-6 {
            return 40.0;
        }
        (f64::from(viewport_height_px.max(10.0)) * 0.5) / half_h_world
    }

    fn compute_frame_target(doc: &StudioDoc, selected_ids: &[u64]) -> (DVec3, f64) {
        let mut mn = DVec3::splat(f64::INFINITY);
        let mut mx = DVec3::splat(f64::NEG_INFINITY);
        let mut any = false;
        let use_sel = !selected_ids.is_empty();
        for b in &doc.bodies {
            if !b.visible {
                continue;
            }
            if use_sel && !selected_ids.contains(&b.id) {
                continue;
            }
            if b.cache.positions.is_empty() && b.cache.edge_lines.is_empty() {
                continue;
            }
            any = true;
            mn = DVec3::new(
                mn.x.min(b.cache.aabb_min.x),
                mn.y.min(b.cache.aabb_min.y),
                mn.z.min(b.cache.aabb_min.z),
            );
            mx = DVec3::new(
                mx.x.max(b.cache.aabb_max.x),
                mx.y.max(b.cache.aabb_max.y),
                mx.z.max(b.cache.aabb_max.z),
            );
        }
        if !any {
            return (DVec3::new(0.0, 0.0, 1.0), 12.0);
        }
        let target = (mn + mx) * 0.5;
        let rad = ((mx - mn).length() * 0.5).max(1.5);
        (target, rad * 2.55)
    }

    pub fn frame_scene(&mut self, doc: &StudioDoc, selected_ids: &[u64]) {
        self.anim = None;
        let (target, dist) = Self::compute_frame_target(doc, selected_ids);
        self.target = target;
        self.dist = dist;
    }

    pub fn orbit(&mut self, dx: f32, dy: f32) {
        self.anim = None;
        self.yaw -= f64::from(dx) * 0.0068;
        self.pitch = (self.pitch + f64::from(dy) * 0.0068).clamp(-1.53, 1.53);
    }

    pub fn pan(&mut self, dx: f32, dy: f32) {
        self.anim = None;
        let s = self.dist * 0.0017;
        let b = self.basis();
        self.target -= b.right * (f64::from(dx) * s);
        self.target += b.up * (f64::from(dy) * s);
    }

    pub fn zoom(&mut self, scroll_y: f32) {
        self.anim = None;
        self.dist = (self.dist * (-f64::from(scroll_y) * 0.0015).exp()).clamp(1.2, 90.0);
    }

    /// Computes world-space picking ray `(origin, unit_direction)` for screen point `pos` inside `rect`.
    pub fn ray(&self, rect: Rect, pos: Pos2) -> (DVec3, DVec3) {
        let ndc_x = f64::from(((pos.x - rect.left()) / rect.width().max(1.0)) * 2.0 - 1.0);
        let ndc_y = f64::from(1.0 - ((pos.y - rect.top()) / rect.height().max(1.0)) * 2.0);
        let aspect = f64::from(rect.width() / rect.height().max(1.0));
        let tan_half = (0.75_f64 * 0.5).tan();
        let b = self.basis();
        if self.ortho {
            let half_h = self.dist * tan_half;
            (
                b.eye + b.right * (ndc_x * aspect * half_h) + b.up * (ndc_y * half_h),
                b.fwd,
            )
        } else {
            (
                b.eye,
                (b.fwd + b.right * (ndc_x * aspect * tan_half) + b.up * (ndc_y * tan_half))
                    .normalize(),
            )
        }
    }

    /// Snaps the camera face-on ("Look At") perpendicular to a 3D sketch plane `(origin, normal)`.
    pub fn look_at_plane(&mut self, origin: DVec3, normal: DVec3, dist: Option<f64>) {
        let n = if normal.length_squared() > 1e-12 {
            normal.normalize()
        } else {
            DVec3::Z
        };
        self.target = origin;
        self.pitch = n.z.clamp(-1.0, 1.0).asin().clamp(-1.52, 1.52);
        self.yaw = if n.x.hypot(n.y) > 1e-4 {
            n.y.atan2(n.x)
        } else {
            -std::f64::consts::FRAC_PI_2
        };
        if let Some(d) = dist {
            self.dist = d.clamp(2.5, 60.0);
        }
        self.ortho = true;
    }
}

pub fn mat4_mul(a: Mat4, b: Mat4) -> Mat4 {
    let mut o = [[0.0; 4]; 4];
    for c in 0..4 {
        for r in 0..4 {
            o[c][r] = a[0][r] * b[c][0]
                + a[1][r] * b[c][1]
                + a[2][r] * b[c][2]
                + a[3][r] * b[c][3];
        }
    }
    o
}

/// Right-handed perspective matrix mapped to WebGPU clip space `z ∈ [0, 1]`.
pub fn mat4_persp_wgpu(fovy: f32, aspect: f32, near: f32, far: f32) -> Mat4 {
    let f = 1.0 / (fovy * 0.5).tan();
    let nf = 1.0 / (near - far);
    [
        [f / aspect, 0.0, 0.0, 0.0],
        [0.0, f, 0.0, 0.0],
        [0.0, 0.0, far * nf, -1.0],
        [0.0, 0.0, far * near * nf, 0.0],
    ]
}

/// Right-handed orthographic matrix mapped to WebGPU clip space `z ∈ [0, 1]`.
pub fn mat4_ortho_wgpu(half_h: f32, aspect: f32, near: f32, far: f32) -> Mat4 {
    let half_w = half_h * aspect;
    let nf = 1.0 / (near - far);
    [
        [1.0 / half_w, 0.0, 0.0, 0.0],
        [0.0, 1.0 / half_h, 0.0, 0.0],
        [0.0, 0.0, nf, 0.0],
        [0.0, 0.0, near * nf, 1.0],
    ]
}

pub fn mat4_look_at(eye: DVec3, center: DVec3, up: DVec3) -> Mat4 {
    let z = (eye - center).normalize();
    let x = up.cross(z).normalize();
    let y = z.cross(x);
    [
        [x.x as f32, y.x as f32, z.x as f32, 0.0],
        [x.y as f32, y.y as f32, z.y as f32, 0.0],
        [x.z as f32, y.z as f32, z.z as f32, 0.0],
        [
            -x.dot(eye) as f32,
            -y.dot(eye) as f32,
            -z.dot(eye) as f32,
            1.0,
        ],
    ]
}

pub fn mat4_translate(d: DVec3) -> Mat4 {
    [
        [1.0, 0.0, 0.0, 0.0],
        [0.0, 1.0, 0.0, 0.0],
        [0.0, 0.0, 1.0, 0.0],
        [d.x as f32, d.y as f32, d.z as f32, 1.0],
    ]
}

pub fn mat4_rotate_pivot(pivot: DVec3, axis: DVec3, rad: f64) -> Mat4 {
    let (s, c) = rad.sin_cos();
    let t = 1.0 - c;
    let a = axis.normalize();
    let (x, y, z) = (a.x, a.y, a.z);
    let r00 = t * x * x + c;
    let r01 = t * x * y - s * z;
    let r02 = t * x * z + s * y;
    let r10 = t * x * y + s * z;
    let r11 = t * y * y + c;
    let r12 = t * y * z - s * x;
    let r20 = t * x * z - s * y;
    let r21 = t * y * z + s * x;
    let r22 = t * z * z + c;
    let (px, py, pz) = (pivot.x, pivot.y, pivot.z);
    let tx = px - (r00 * px + r01 * py + r02 * pz);
    let ty = py - (r10 * px + r11 * py + r12 * pz);
    let tz = pz - (r20 * px + r21 * py + r22 * pz);
    [
        [r00 as f32, r10 as f32, r20 as f32, 0.0],
        [r01 as f32, r11 as f32, r21 as f32, 0.0],
        [r02 as f32, r12 as f32, r22 as f32, 0.0],
        [tx as f32, ty as f32, tz as f32, 1.0],
    ]
}

pub fn mat4_scale_pivot(pivot: DVec3, s: DVec3) -> Mat4 {
    [
        [s.x as f32, 0.0, 0.0, 0.0],
        [0.0, s.y as f32, 0.0, 0.0],
        [0.0, 0.0, s.z as f32, 0.0],
        [
            (pivot.x * (1.0 - s.x)) as f32,
            (pivot.y * (1.0 - s.y)) as f32,
            (pivot.z * (1.0 - s.z)) as f32,
            1.0,
        ],
    ]
}

/// Projects a 3D world point to egui logical screen coordinates `(Pos2, clip_depth)`.
pub fn project_to_screen(pt: DVec3, vp: &Mat4, rect: Rect) -> Option<(Pos2, f32)> {
    let (x, y, z) = (pt.x as f32, pt.y as f32, pt.z as f32);
    let cx = vp[0][0] * x + vp[1][0] * y + vp[2][0] * z + vp[3][0];
    let cy = vp[0][1] * x + vp[1][1] * y + vp[2][1] * z + vp[3][1];
    let cz = vp[0][2] * x + vp[1][2] * y + vp[2][2] * z + vp[3][2];
    let cw = vp[0][3] * x + vp[1][3] * y + vp[2][3] * z + vp[3][3];
    if cw <= 1e-4 {
        return None;
    }
    let sx = rect.left() + (cx / cw * 0.5 + 0.5) * rect.width();
    let sy = rect.top() + (1.0 - (cy / cw * 0.5 + 0.5)) * rect.height();
    Some((Pos2::new(sx, sy), cz / cw))
}

/// Active 3D viewport gizmo manipulation mode for selected bodies.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum GizmoMode {
    /// Combined Move arrows + XY/YZ/XZ planar squares + X/Y/Z rotation arcs.
    Universal,
    /// XYZ linear translation arrows + XY/YZ/XZ planar move handles.
    Translate,
    /// X/Y/Z 3D circular rotation rings.
    Rotate,
    /// XYZ directional scale handles + center uniform scale diamond.
    Scale,
    /// Hide body transform gizmos (Face Push/Pull and Edge Bevel handles still work).
    Off,
}

impl GizmoMode {
    pub fn label(self) -> &'static str {
        match self {
            Self::Universal => "All-in-One",
            Self::Translate => "Move",
            Self::Rotate => "Rotate",
            Self::Scale => "Scale",
            Self::Off => "Off",
        }
    }

    pub fn short_label(self) -> &'static str {
        match self {
            Self::Universal => "All",
            Self::Translate => "Move",
            Self::Rotate => "Rot",
            Self::Scale => "Scl",
            Self::Off => "Off",
        }
    }

    pub fn next(self) -> Self {
        match self {
            Self::Universal => Self::Translate,
            Self::Translate => Self::Rotate,
            Self::Rotate => Self::Scale,
            Self::Scale => Self::Off,
            Self::Off => Self::Universal,
        }
    }
}

/// Specific direct-manipulation behavior for an interactive 3D gizmo handle.
#[derive(Debug, Clone, PartialEq)]
pub enum GizmoKind {
    /// Single-axis translation arrow along `handle.axis`.
    TranslateAxis,
    /// Planar 2D translation square spanning `axis_u` and `axis_v` (plane normal = `handle.axis`).
    TranslatePlane { axis_u: DVec3, axis_v: DVec3, offset: f64, size: f64 },
    /// 3D circular rotation ring around `handle.axis` in plane `(axis_u, axis_v)`.
    RotateRing { axis_u: DVec3, axis_v: DVec3, radius: f64 },
    /// Single-axis scale handle along `handle.axis`.
    ScaleAxis,
    /// Uniform 3D center scale diamond.
    ScaleUniform { radius: f64 },
    /// Face Push/Pull normal arrow.
    PushPullFace,
    /// Direct Edge Fillet (+R) / Chamfer (-d) drag handle on picked sharp edge(s).
    EdgeBevel { edge_indices: Vec<usize> },
}

/// Interactive 3D gizmo handle in world space.
#[derive(Debug, Clone)]
pub struct GizmoHandle {
    pub kind: GizmoKind,
    pub body_id: u64,
    pub face_index: usize,
    pub axis_name: &'static str,
    pub origin: DVec3,
    pub axis: DVec3,
    pub tip: DVec3,
    pub color: [f32; 4],
}

impl GizmoHandle {
    pub fn is_push_pull(&self) -> bool {
        matches!(self.kind, GizmoKind::PushPullFace)
    }

    pub fn hover_label(&self) -> String {
        match &self.kind {
            GizmoKind::TranslateAxis => format!("Move {} (Drag · Click to type)", self.axis_name),
            GizmoKind::TranslatePlane { .. } => format!("Move Plane {} (Drag · Click to type)", self.axis_name),
            GizmoKind::RotateRing { .. } => format!("Rotate {} (Drag · Click to type)", self.axis_name),
            GizmoKind::ScaleAxis => format!("Scale {} (Drag · Click to type)", self.axis_name),
            GizmoKind::ScaleUniform { .. } => "Uniform Scale (Drag · Click to type)".into(),
            GizmoKind::PushPullFace => format!("Push/Pull Face #{} (Drag · Click to type)", self.face_index),
            GizmoKind::EdgeBevel { edge_indices } => {
                if edge_indices.len() == 1 {
                    "Fillet (+) / Chamfer (−) Edge (Drag · Click to type)".into()
                } else {
                    format!("Fillet (+) / Chamfer (−) {} Edges (Drag · Click to type)", edge_indices.len())
                }
            }
        }
    }
}

fn dist_point_to_seg_2d(pos: Pos2, pa: Pos2, pb: Pos2, t_min: f32, t_max: f32) -> f32 {
    let v = pb - pa;
    let l2 = v.length_sq();
    let t = if l2 > 1e-6 {
        ((pos - pa).dot(v) / l2).clamp(t_min, t_max)
    } else {
        0.0
    };
    (pos - (pa + v * t)).length()
}

pub fn pick_gizmo(handles: &[GizmoHandle], vp: &Mat4, rect: Rect, pos: Pos2) -> Option<GizmoHandle> {
    let mut best: Option<(f32, GizmoHandle)> = None;
    for h in handles {
        let hit_score: Option<f32> = match &h.kind {
            GizmoKind::ScaleUniform { .. } => {
                project_to_screen(h.origin, vp, rect).and_then(|(pc, _)| {
                    let d = (pos - pc).length();
                    // Priority bonus so center uniform handle is easy to grab
                    (d <= 13.0).then_some(d - 3.5)
                })
            }
            GizmoKind::TranslatePlane { axis_u, axis_v, offset, size } => {
                let p0 = h.origin + *axis_u * *offset + *axis_v * *offset;
                let p1 = p0 + *axis_u * *size;
                let p2 = p1 + *axis_v * *size;
                let p3 = p0 + *axis_v * *size;
                let pc = p0 + (*axis_u + *axis_v) * (*size * 0.5);
                if let (Some((s0, _)), Some((s1, _)), Some((s2, _)), Some((s3, _)), Some((sc, _))) = (
                    project_to_screen(p0, vp, rect),
                    project_to_screen(p1, vp, rect),
                    project_to_screen(p2, vp, rect),
                    project_to_screen(p3, vp, rect),
                    project_to_screen(pc, vp, rect),
                ) {
                    let edge_d = dist_point_to_seg_2d(pos, s0, s1, 0.0, 1.0)
                        .min(dist_point_to_seg_2d(pos, s1, s2, 0.0, 1.0))
                        .min(dist_point_to_seg_2d(pos, s2, s3, 0.0, 1.0))
                        .min(dist_point_to_seg_2d(pos, s3, s0, 0.0, 1.0));
                    let center_d = (pos - sc).length();
                    // Check if inside quad by bounding polygon winding or close to center/edges
                    let min_x = s0.x.min(s1.x).min(s2.x).min(s3.x) - 3.0;
                    let max_x = s0.x.max(s1.x).max(s2.x).max(s3.x) + 3.0;
                    let min_y = s0.y.min(s1.y).min(s2.y).min(s3.y) - 3.0;
                    let max_y = s0.y.max(s1.y).max(s2.y).max(s3.y) + 3.0;
                    let in_box = pos.x >= min_x && pos.x <= max_x && pos.y >= min_y && pos.y <= max_y;
                    let d = center_d.min(edge_d);
                    if (in_box && center_d <= 18.0) || edge_d <= 8.0 {
                        // Slight priority over axis lines so planar squares are effortless to grab
                        Some(d - 2.0)
                    } else {
                        None
                    }
                } else {
                    None
                }
            }
            GizmoKind::RotateRing { axis_u, axis_v, radius } => {
                let segs = 36usize;
                let mut min_d = f32::INFINITY;
                let mut prev: Option<Pos2> = None;
                for k in 0..=segs {
                    let ang = std::f64::consts::TAU * (k as f64) / (segs as f64);
                    let p3 = h.origin + (*axis_u * ang.cos() + *axis_v * ang.sin()) * *radius;
                    let cur = project_to_screen(p3, vp, rect).map(|(p, _)| p);
                    if let (Some(pa), Some(pb)) = (prev, cur) {
                        min_d = min_d.min(dist_point_to_seg_2d(pos, pa, pb, 0.0, 1.0));
                    }
                    prev = cur;
                }
                (min_d <= 11.0).then_some(min_d + 1.0)
            }
            GizmoKind::TranslateAxis
            | GizmoKind::ScaleAxis
            | GizmoKind::PushPullFace
            | GizmoKind::EdgeBevel { .. } => {
                if let (Some((pa, _)), Some((pb, _))) = (
                    project_to_screen(h.origin, vp, rect),
                    project_to_screen(h.tip, vp, rect),
                ) {
                    let d = dist_point_to_seg_2d(pos, pa, pb, 0.10, 1.12);
                    (d <= 15.0).then_some(d)
                } else {
                    None
                }
            }
        };
        if let Some(score) = hit_score
            && best.as_ref().is_none_or(|(bs, _)| score < *bs)
        {
            best = Some((score, h.clone()));
        }
    }
    best.map(|(_, h)| h)
}

pub fn pick_cv(doc: &StudioDoc, vp: &Mat4, rect: Rect, pos: Pos2) -> Option<(u64, usize, DVec3)> {
    let mut best: Option<(f32, u64, usize, DVec3)> = None;
    for b in &doc.bodies {
        if !b.visible || b.locked {
            continue;
        }
        for (i, &pt) in b.cache.cv_points.iter().enumerate() {
            let Some((sp, depth)) = project_to_screen(pt, vp, rect) else {
                continue;
            };
            let d = (pos - sp).length();
            if d <= 15.0 {
                let score = d + depth * 5.0;
                if best.as_ref().is_none_or(|(bs, _, _, _)| score < *bs) {
                    best = Some((score, b.id, i, pt));
                }
            }
        }
    }
    best.map(|(_, bid, idx, pt)| (bid, idx, pt))
}

fn is_point_occluded_by_scene(doc: &StudioDoc, cam: &Camera, pt: DVec3) -> bool {
    let b = cam.basis();
    let (orig, dir, max_t) = if cam.ortho {
        let d = 120.0;
        (pt - b.fwd * d, b.fwd, d - 0.03)
    } else {
        let diff = pt - b.eye;
        let dist = diff.length();
        if dist < 0.05 {
            return false;
        }
        (b.eye, diff / dist, dist - 0.03)
    };
    for body in &doc.bodies {
        if !body.visible || body.cache.triangles.is_empty() {
            continue;
        }
        // Fast AABB slab prune
        let mn = body.cache.aabb_min - DVec3::splat(0.05);
        let mx = body.cache.aabb_max + DVec3::splat(0.05);
        let mut tmin = 0.001_f64;
        let mut tmax = max_t;
        let mut hit_box = true;
        for (o, d, lo, hi) in [
            (orig.x, dir.x, mn.x, mx.x),
            (orig.y, dir.y, mn.y, mx.y),
            (orig.z, dir.z, mn.z, mx.z),
        ] {
            if d.abs() < 1e-12 {
                if o < lo || o > hi {
                    hit_box = false;
                    break;
                }
            } else {
                let mut t1 = (lo - o) / d;
                let mut t2 = (hi - o) / d;
                if t1 > t2 {
                    std::mem::swap(&mut t1, &mut t2);
                }
                tmin = tmin.max(t1);
                tmax = tmax.min(t2);
                if tmin > tmax {
                    hit_box = false;
                    break;
                }
            }
        }
        if !hit_box {
            continue;
        }
        let positions = &body.cache.positions;
        for &[i0, i1, i2] in &body.cache.triangles {
            if let Some(hit_t) = ray_tri(
                orig,
                dir,
                positions[i0 as usize],
                positions[i1 as usize],
                positions[i2 as usize],
            ) && hit_t > 1e-3
                && hit_t < max_t
            {
                return true;
            }
        }
    }
    false
}

pub fn pick_edge(
    doc: &StudioDoc,
    cam: &Camera,
    vp: &Mat4,
    rect: Rect,
    pos: Pos2,
) -> Option<(u64, usize)> {
    let mut best: Option<(f32, u64, usize)> = None;
    for b in &doc.bodies {
        if !b.visible || b.locked || b.cache.edges_meta.is_empty() {
            continue;
        }
        for em in &b.cache.edges_meta {
            let (Some((pa, da)), Some((pb, db))) = (
                project_to_screen(em.start, vp, rect),
                project_to_screen(em.end, vp, rect),
            ) else {
                continue;
            };
            let v = pb - pa;
            let l2 = v.length_sq();
            let t = if l2 > 1e-6 {
                ((pos - pa).dot(v) / l2).clamp(0.0, 1.0)
            } else {
                0.0
            };
            let d = (pos - (pa + v * t)).length();
            if d <= 13.0 {
                let depth = da + t * (db - da);
                let p_world = em.start + (em.end - em.start) * f64::from(t);
                let occ_penalty = if is_point_occluded_by_scene(doc, cam, p_world) {
                    60.0
                } else {
                    0.0
                };
                let score = d + depth * 6.0 + occ_penalty;
                if best.as_ref().is_none_or(|(bs, _, _)| score < *bs) {
                    best = Some((score, b.id, em.edge_index));
                }
            }
        }
    }
    best.map(|(_, bid, ei)| (bid, ei))
}

pub fn pick_curve_body(doc: &StudioDoc, vp: &Mat4, rect: Rect, pos: Pos2) -> Option<u64> {
    let mut best: Option<(f32, u64)> = None;
    for b in &doc.bodies {
        if !b.visible || b.locked || !matches!(b.kind, BodyKind::Curve3D { .. }) {
            continue;
        }
        for &[a, bb] in &b.cache.edge_lines {
            let (Some((pa, da)), Some((pb, db))) = (
                project_to_screen(a, vp, rect),
                project_to_screen(bb, vp, rect),
            ) else {
                continue;
            };
            let v = pb - pa;
            let l2 = v.length_sq();
            let t = if l2 > 1e-6 {
                ((pos - pa).dot(v) / l2).clamp(0.0, 1.0)
            } else {
                0.0
            };
            let d = (pos - (pa + v * t)).length();
            if d <= 13.0 {
                let score = d + (da + t * (db - da)) * 4.0;
                if best.as_ref().is_none_or(|(bs, _)| score < *bs) {
                    best = Some((score, b.id));
                }
            }
        }
    }
    best.map(|(_, bid)| bid)
}

/// Exact Möller–Trumbore ray pick returning `(body_id, tri_face_index)`.
pub fn pick_surface(doc: &StudioDoc, cam: &Camera, rect: Rect, pos: Pos2) -> Option<(u64, i32)> {
    let ndc_x = f64::from(((pos.x - rect.left()) / rect.width().max(1.0)) * 2.0 - 1.0);
    let ndc_y = f64::from(1.0 - ((pos.y - rect.top()) / rect.height().max(1.0)) * 2.0);
    let aspect = f64::from(rect.width() / rect.height().max(1.0));
    let tan_half = (0.75_f64 * 0.5).tan();
    let b = cam.basis();

    let (orig, dir) = if cam.ortho {
        let half_h = cam.dist * tan_half;
        (
            b.eye + b.right * (ndc_x * aspect * half_h) + b.up * (ndc_y * half_h),
            b.fwd,
        )
    } else {
        (
            b.eye,
            (b.fwd + b.right * (ndc_x * aspect * tan_half) + b.up * (ndc_y * tan_half)).normalize(),
        )
    };

    let mut best: Option<(f64, u64, i32)> = None;
    for body in &doc.bodies {
        if !body.visible || body.locked || body.cache.triangles.is_empty() {
            continue;
        }
        let positions = &body.cache.positions;
        for (ti, &[i0, i1, i2]) in body.cache.triangles.iter().enumerate() {
            let v0 = positions[i0 as usize];
            let v1 = positions[i1 as usize];
            let v2 = positions[i2 as usize];
            if let Some(hit_t) = ray_tri(orig, dir, v0, v1, v2)
                && (cam.ortho || hit_t > 1e-4)
                && best.as_ref().is_none_or(|(bt, _, _)| hit_t < *bt)
            {
                let fidx = body.cache.tri_face_idx.get(ti).copied().unwrap_or(-1);
                best = Some((hit_t, body.id, fidx));
            }
        }
    }
    best.map(|(_, bid, fidx)| (bid, fidx))
}

fn ray_tri(orig: DVec3, dir: DVec3, v0: DVec3, v1: DVec3, v2: DVec3) -> Option<f64> {
    let e1 = v1 - v0;
    let e2 = v2 - v0;
    let h = dir.cross(e2);
    let a = e1.dot(h);
    if a.abs() < 1e-8 {
        return None;
    }
    let f = 1.0 / a;
    let s = orig - v0;
    let u = f * s.dot(h);
    if !(0.0..=1.0).contains(&u) {
        return None;
    }
    let q = s.cross(e1);
    let v = f * dir.dot(q);
    if v < 0.0 || u + v > 1.0 {
        return None;
    }
    let t = f * e2.dot(q);
    if t > -50.0 { Some(t) } else { None }
}

/// Builds 3D arrow wireframe segments for interactive axis/normal gizmo rendering.
pub fn build_arrow_segments(origin: DVec3, tip: DVec3, axis: DVec3) -> Vec<[DVec3; 2]> {
    let len = (tip - origin).length().max(0.5);
    let hs = len * 0.22;
    let hr = len * 0.088;
    let base = tip - axis * hs;
    let hint = if axis.x.abs() < 0.85 { DVec3::X } else { DVec3::Y };
    let u = hint.cross(axis).normalize();
    let v = axis.cross(u).normalize();
    let c0 = base + u * hr;
    let c1 = base + v * hr;
    let c2 = base - u * hr;
    let c3 = base - v * hr;
    vec![
        [origin, tip],
        [tip, c0],
        [tip, c1],
        [tip, c2],
        [tip, c3],
        [c0, c1],
        [c1, c2],
        [c2, c3],
        [c3, c0],
    ]
}

/// Builds 3D wireframe square + inner cross-hatch for planar translation handles (XY/YZ/XZ).
pub fn build_plane_quad_segments(
    origin: DVec3,
    u: DVec3,
    v: DVec3,
    offset: f64,
    size: f64,
) -> Vec<[DVec3; 2]> {
    let p0 = origin + u * offset + v * offset;
    let p1 = p0 + u * size;
    let p2 = p1 + v * size;
    let p3 = p0 + v * size;
    let m0 = p0 + u * (size * 0.5);
    let m2 = p3 + u * (size * 0.5);
    let m1 = p0 + v * (size * 0.5);
    let m3 = p1 + v * (size * 0.5);
    vec![[p0, p1], [p1, p2], [p2, p3], [p3, p0], [m0, m2], [m1, m3]]
}

/// Builds a smooth 3D circular rotation ring in plane `(u, v)`.
pub fn build_ring_segments(
    origin: DVec3,
    u: DVec3,
    v: DVec3,
    radius: f64,
    segments: usize,
) -> Vec<[DVec3; 2]> {
    let n = segments.max(12);
    let mut segs = Vec::with_capacity(n);
    for k in 0..n {
        let a0 = std::f64::consts::TAU * (k as f64) / (n as f64);
        let a1 = std::f64::consts::TAU * ((k + 1) as f64) / (n as f64);
        let p0 = origin + (u * a0.cos() + v * a0.sin()) * radius;
        let p1 = origin + (u * a1.cos() + v * a1.sin()) * radius;
        segs.push([p0, p1]);
    }
    segs
}

/// Builds a live swept angle pie-wedge for active 3D rotation feedback.
pub fn build_arc_wedge_segments(
    origin: DVec3,
    u: DVec3,
    v: DVec3,
    radius: f64,
    deg: f64,
) -> Vec<[DVec3; 2]> {
    let rad = deg.to_radians();
    let steps = ((deg.abs() / 6.0).ceil() as usize).clamp(4, 60);
    let mut segs = Vec::with_capacity(steps + 2);
    let p_start = origin + u * radius;
    let p_end = origin + (u * rad.cos() + v * rad.sin()) * radius;
    segs.push([origin, p_start]);
    segs.push([origin, p_end]);
    for k in 0..steps {
        let a0 = rad * (k as f64) / (steps as f64);
        let a1 = rad * ((k + 1) as f64) / (steps as f64);
        let p0 = origin + (u * a0.cos() + v * a0.sin()) * radius;
        let p1 = origin + (u * a1.cos() + v * a1.sin()) * radius;
        segs.push([p0, p1]);
    }
    segs
}

/// Builds a 3D directional scale handle (stem + miniature wireframe cube tip).
pub fn build_scale_handle_segments(origin: DVec3, tip: DVec3, axis: DVec3) -> Vec<[DVec3; 2]> {
    let len = (tip - origin).length().max(0.5);
    let hs = len * 0.085;
    let hint = if axis.x.abs() < 0.85 { DVec3::X } else { DVec3::Y };
    let u = hint.cross(axis).normalize() * hs;
    let v = axis.cross(u.normalize()).normalize() * hs;
    let a = axis * hs;
    let c = [
        tip - a - u - v,
        tip - a + u - v,
        tip - a + u + v,
        tip - a - u + v,
        tip + a - u - v,
        tip + a + u - v,
        tip + a + u + v,
        tip + a - u + v,
    ];
    let mut segs = Vec::with_capacity(13);
    segs.push([origin, tip - a]);
    for (i, j) in [
        (0, 1), (1, 2), (2, 3), (3, 0),
        (4, 5), (5, 6), (6, 7), (7, 4),
        (0, 4), (1, 5), (2, 6), (3, 7),
    ] {
        segs.push([c[i], c[j]]);
    }
    segs
}

/// Builds a compact center octahedron diamond for uniform 3D scaling.
pub fn build_diamond_segments(origin: DVec3, radius: f64) -> Vec<[DVec3; 2]> {
    let px = origin + DVec3::X * radius;
    let nx = origin - DVec3::X * radius;
    let py = origin + DVec3::Y * radius;
    let ny = origin - DVec3::Y * radius;
    let pz = origin + DVec3::Z * radius;
    let nz = origin - DVec3::Z * radius;
    vec![
        [pz, px], [pz, py], [pz, nx], [pz, ny],
        [nz, px], [nz, py], [nz, nx], [nz, ny],
        [px, py], [py, nx], [nx, ny], [ny, px],
    ]
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn camera_projection_and_surface_edge_cv_picking_work() {
        let mut doc = StudioDoc::new();
        let mut cam = Camera::default();
        cam.frame_scene(&doc, &[]);
        assert!(cam.dist > 1.0 && cam.dist.is_finite());

        let rect = Rect::from_min_size(Pos2::ZERO, eframe::egui::Vec2::new(1280.0, 800.0));
        let vp = cam.view_proj(rect.width() / rect.height());

        // Pick a face of the starter B-Rep block by projecting its first face centroid
        let block = doc
            .bodies
            .iter()
            .find(|b| !b.cache.faces_meta.is_empty())
            .expect("starter scene has B-Rep body");
        let face = &block.cache.faces_meta[0];
        let centroid = face.centroid;
        let (pt, depth) = project_to_screen(centroid, &vp, rect).expect("face visible");
        assert!((0.0..=1.0).contains(&depth));
        let hit = pick_surface(&doc, &cam, rect, pt);
        assert!(hit.is_some(), "surface raycast should hit starter body");

        // Pick a sharp edge by projecting its midpoint
        let edge = &block.cache.edges_meta[0];
        let mid = (edge.start + edge.end) * 0.5;
        let (ep, _) = project_to_screen(mid, &vp, rect).expect("edge visible");
        let ehit = pick_edge(&doc, &cam, &vp, rect, ep);
        assert!(ehit.is_some(), "edge picker should hit sharp edge");

        // Create a 3D spline curve and verify both curve-body picking and CV picking
        doc.execute_command(r#"{"op":"create_curve","kind":"spline","z":0.0}"#)
            .expect("create spline");
        let curve = doc.bodies.last().expect("curve body");
        let cv0 = curve.cache.cv_points[0];
        let (cvp, _) = project_to_screen(cv0, &vp, rect).expect("cv visible");
        let cv_hit = pick_cv(&doc, &vp, rect, cvp);
        assert_eq!(cv_hit.map(|(bid, _, _)| bid), Some(curve.id));
        let curve_hit = pick_curve_body(&doc, &vp, rect, cvp);
        assert_eq!(curve_hit, Some(curve.id));

        // Verify Ortho matrix stays finite and valid
        cam.ortho = true;
        let ovp = cam.view_proj(rect.width() / rect.height());
        let (_, od) = project_to_screen(centroid, &ovp, rect).expect("ortho visible");
        assert!((0.0..=1.0).contains(&od));
    }

    #[test]
    fn camera_pan_works_in_top_view_and_pick_edge_prefers_unoccluded_front_edge() {
        // 1. TOP view pan must move along camera screen-up (world Y), NOT stalled Z!
        let mut cam = Camera::default();
        cam.snap_view("top");
        let before = cam.target;
        cam.pan(0.0, 80.0);
        let delta = cam.target - before;
        assert!(
            delta.y.abs() > 0.5,
            "TOP-view vertical pan must shift target along Y, got delta={delta:?}"
        );

        // 2. Occluded back edge behind a solid box must NOT beat a front visible edge!
        let mut doc = StudioDoc::new();
        doc.execute_command(r#"{"op":"preset","preset":"empty"}"#).unwrap();
        doc.execute_command(r#"{"op":"create_box","w":4.0,"d":4.0,"h":4.0,"x":0.0,"y":0.0,"z":0.0}"#)
            .unwrap();
        let cam2 = Camera {
            yaw: 0.72,
            pitch: 0.45,
            target: DVec3::new(0.0, 0.0, 2.0),
            dist: 14.0,
            ..Camera::default()
        };
        let rect = Rect::from_min_size(Pos2::ZERO, eframe::egui::Vec2::new(1280.0, 800.0));
        let vp = cam2.view_proj(rect.width() / rect.height());

        let bx = &doc.bodies[0];
        let front_edge = bx
            .cache
            .edges_meta
            .iter()
            .find(|e| (e.start.x - 2.0).abs() < 0.1 && (e.start.y - 2.0).abs() < 0.1 && (e.end.x - 2.0).abs() < 0.1)
            .expect("front vertical edge");
        let back_edge = bx
            .cache
            .edges_meta
            .iter()
            .find(|e| (e.start.x + 2.0).abs() < 0.1 && (e.start.y + 2.0).abs() < 0.1 && (e.end.x + 2.0).abs() < 0.1)
            .expect("back occluded vertical edge");

        let f_mid = (front_edge.start + front_edge.end) * 0.5;
        let b_mid = (back_edge.start + back_edge.end) * 0.5;
        assert!(!is_point_occluded_by_scene(&doc, &cam2, f_mid), "front edge must not be occluded");
        assert!(is_point_occluded_by_scene(&doc, &cam2, b_mid), "back edge behind box must be occluded");

        let (fp, _) = project_to_screen(f_mid, &vp, rect).unwrap();
        let hit = pick_edge(&doc, &cam2, &vp, rect, fp);
        assert_eq!(hit, Some((bx.id, front_edge.edge_index)));
    }
}
