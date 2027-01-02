//! The camera.

use std::time::Instant;

use eframe::egui::{Pos2, Rect};
use kernel_math::DVec3;

use crate::document::state::StudioDoc;
use crate::view::matrix::{Mat4, mat4_look_at, mat4_mul, mat4_ortho_wgpu, mat4_persp_wgpu};

/// Active cubic ease-out camera transition.
#[derive(Debug, Clone)]
pub(crate) struct CameraAnim {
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
    pub(crate) anim: Option<CameraAnim>,
    /// Where the mouse has turned the camera to while it is held at a view.
    pub(crate) free: Option<(f64, f64)>,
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
            free: None,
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

    #[cfg(test)]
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

    /// Smoothly turns to a point, and comes near if it is far away.
    pub fn look_at_animated(&mut self, at: DVec3) {
        self.animate_to(self.yaw, self.pitch, self.dist.min(6.0), at, 0.24);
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

    /// Computes the exact world-space length at `origin` that projects to `target_px` logical
    /// screen pixels, keeping 3D gizmos sleek and constant-size at any zoom level.
    /// The length of a pixel at `origin`.
    pub fn world_length_of_px(&self, origin: DVec3, viewport_height_px: f32) -> f64 {
        let depth = if self.ortho {
            self.dist
        } else {
            let b = self.basis();
            (origin - b.eye).dot(b.fwd).max(1e-6)
        };
        depth * (0.75_f64 * 0.5).tan() * 2.0 / f64::from(viewport_height_px.max(120.0))
    }

    pub fn world_length_for_px(
        &self,
        origin: DVec3,
        target_px: f64,
        viewport_height_px: f32,
    ) -> f64 {
        let depth = if self.ortho {
            self.dist
        } else {
            let b = self.basis();
            (origin - b.eye).dot(b.fwd).max(0.45)
        };
        let half_h_world = depth * (0.75_f64 * 0.5).tan();
        let px_per_unit = (f64::from(viewport_height_px.max(120.0)) * 0.5) / half_h_world.max(1e-6);
        (target_px / px_per_unit.max(1e-4)).clamp(0.05, 16.0)
    }

    fn compute_frame_target(doc: &StudioDoc, selected_ids: &[u64]) -> (DVec3, f64) {
        let mut mn = DVec3::splat(f64::INFINITY);
        let mut mx = DVec3::splat(f64::NEG_INFINITY);
        let mut any = false;
        let use_sel = !selected_ids.is_empty();
        for b in &doc.bodies {
            if !doc.shown(b) {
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
        self.free = None;
        self.yaw -= f64::from(dx) * 0.0068;
        self.pitch = (self.pitch + f64::from(dy) * 0.0068).clamp(-1.53, 1.53);
    }

    /// Like [`Self::orbit`], but stays at a view along an axis while within 26 degrees of it.
    pub fn orbit_to_views(&mut self, dx: f32, dy: f32) {
        (self.yaw, self.pitch) = self.free.unwrap_or((self.yaw, self.pitch));
        self.orbit(dx, dy);
        let free = (self.yaw, self.pitch);
        let dir = |(yaw, pitch): (f64, f64)| {
            DVec3::new(
                yaw.cos() * pitch.cos(),
                yaw.sin() * pitch.cos(),
                pitch.sin(),
            )
        };
        let view = ["top", "bot", "front", "back", "left", "right"]
            .iter()
            .filter_map(|v| Self::preset_angles(v))
            .map(|v| (dir(v).dot(dir(free)), v))
            .max_by(|a, b| a.0.total_cmp(&b.0));
        if let Some((dot, view)) = view
            && dot > 26f64.to_radians().cos()
        {
            (self.yaw, self.pitch) = view;
        }
        self.free = Some(free);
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
