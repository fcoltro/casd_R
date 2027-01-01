//! Moving, turning, scaling, copying and mirroring objects.

use std::f64::consts::PI;

use kernel_geom::compute_bishop_frames;
use kernel_math::DVec3;

use crate::document::json::{
    json_axis, json_bool, json_f64, json_str, json_u64, json_usize, target_ids_from_json,
};
use crate::document::state::StudioDoc;
use crate::objects::display::build_display_cache;
use crate::objects::kind::{BodyKind, reflected, rotated, scaled};

impl StudioDoc {
    pub(crate) fn run_translate(&mut self, json: &str) -> Result<String, String> {
        let ids = target_ids_from_json(json);
        let delta = DVec3::new(
            json_f64(json, "dx", 0.0),
            json_f64(json, "dy", 0.0),
            json_f64(json, "dz", 0.0),
        );
        if ids.is_empty() {
            return Err("No body id provided for move".into());
        }
        let mut indices = Vec::with_capacity(ids.len());
        for id in &ids {
            indices.push(self.find_idx(*id)?);
        }
        self.push_undo();
        for idx in self.with_inside(indices) {
            self.bodies[idx].kind.translate(delta);
            self.bodies[idx].carry(|p| p + delta);
            self.bodies[idx].cache = build_display_cache(&self.bodies[idx].kind);
        }
        Ok(if ids.len() == 1 {
            format!(
                "Moved #{} by ({:.2}, {:.2}, {:.2})",
                ids[0], delta.x, delta.y, delta.z
            )
        } else {
            format!(
                "Moved {} bodies by ({:.2}, {:.2}, {:.2})",
                ids.len(),
                delta.x,
                delta.y,
                delta.z
            )
        })
    }

    pub(crate) fn run_rotate(&mut self, json: &str) -> Result<String, String> {
        let ids = target_ids_from_json(json);
        let axis_str = json_str(json, "axis", "z");
        let deg = json_f64(json, "deg", 90.0).clamp(-360.0, 360.0);
        let axis = json_axis(&axis_str);
        if ids.is_empty() {
            return Err("No body id provided for rotate".into());
        }
        let mut indices = Vec::with_capacity(ids.len());
        let mut pivot_sum = DVec3::ZERO;
        for id in &ids {
            let idx = self.find_idx(*id)?;
            pivot_sum += (self.bodies[idx].cache.aabb_min + self.bodies[idx].cache.aabb_max) * 0.5;
            indices.push(idx);
        }
        let middle = pivot_sum / (indices.len() as f64);
        let pivot = DVec3::new(
            json_f64(json, "px", middle.x),
            json_f64(json, "py", middle.y),
            json_f64(json, "pz", middle.z),
        );
        self.push_undo();
        for idx in self.with_inside(indices) {
            self.bodies[idx].kind.rotate(pivot, axis, deg.to_radians());
            self.bodies[idx].carry(|p| pivot + rotated(p - pivot, axis, deg.to_radians()));
            self.bodies[idx].cache = build_display_cache(&self.bodies[idx].kind);
        }
        Ok(if ids.len() == 1 {
            format!(
                "Rotated #{} by {deg:+.1}° around {} axis",
                ids[0],
                axis_str.to_uppercase()
            )
        } else {
            format!(
                "Rotated {} bodies by {deg:+.1}° around {}",
                ids.len(),
                axis_str.to_uppercase()
            )
        })
    }

    pub(crate) fn run_scale(&mut self, json: &str) -> Result<String, String> {
        let ids = target_ids_from_json(json);
        let factor = DVec3::new(
            json_f64(json, "sx", 1.0).clamp(0.05, 20.0),
            json_f64(json, "sy", 1.0).clamp(0.05, 20.0),
            json_f64(json, "sz", 1.0).clamp(0.05, 20.0),
        );
        if ids.is_empty() {
            return Err("No body id provided for scale".into());
        }
        let mut indices = Vec::with_capacity(ids.len());
        let mut pivot_sum = DVec3::ZERO;
        for id in &ids {
            let idx = self.find_idx(*id)?;
            pivot_sum += (self.bodies[idx].cache.aabb_min + self.bodies[idx].cache.aabb_max) * 0.5;
            indices.push(idx);
        }
        let middle = pivot_sum / (indices.len() as f64);
        let pivot = DVec3::new(
            json_f64(json, "px", middle.x),
            json_f64(json, "py", middle.y),
            json_f64(json, "pz", middle.z),
        );
        self.push_undo();
        for idx in self.with_inside(indices) {
            self.bodies[idx].kind.scale(pivot, factor);
            self.bodies[idx].carry(|p| scaled(p, pivot, factor));
            self.bodies[idx].cache = build_display_cache(&self.bodies[idx].kind);
        }
        Ok(if ids.len() == 1 {
            format!(
                "Scaled #{} by ({:.2}, {:.2}, {:.2})",
                ids[0], factor.x, factor.y, factor.z
            )
        } else {
            format!(
                "Scaled {} bodies by ({:.2}, {:.2}, {:.2})",
                ids.len(),
                factor.x,
                factor.y,
                factor.z
            )
        })
    }

    pub(crate) fn run_duplicate(&mut self, json: &str) -> Result<String, String> {
        let ids = target_ids_from_json(json);
        let shift = DVec3::new(
            json_f64(json, "dx", 1.2),
            json_f64(json, "dy", 0.0),
            json_f64(json, "dz", 0.0),
        );
        if ids.is_empty() {
            return Err("No body id provided for duplicate".into());
        }
        let mut clones = Vec::with_capacity(ids.len());
        for id in &ids {
            let idx = self.find_idx(*id)?;
            let mut cloned = self.bodies[idx].clone();
            let new_id = self.alloc_id();
            cloned.id = new_id;
            cloned.locked = false;
            cloned.inside = None;
            cloned.name = format!("{} Copy", cloned.name);
            cloned.color = self.next_color();
            cloned.kind.translate(shift);
            cloned.cache = build_display_cache(&cloned.kind);
            clones.push(cloned);
        }
        self.push_undo();
        let n = clones.len();
        let first_new = clones[0].id;
        self.bodies.extend(clones);
        Ok(if n == 1 {
            format!("Duplicated #{} -> #{first_new}", ids[0])
        } else {
            format!("Duplicated {n} bodies")
        })
    }

    pub(crate) fn run_mirror(&mut self, json: &str) -> Result<String, String> {
        let ids = target_ids_from_json(json);
        if ids.is_empty() {
            return Err("Select one or more objects to mirror".into());
        }
        let plane = json_str(json, "plane", "yz");
        let keep = json_bool(json, "keep_original", true);
        let (origin, normal) = match plane.as_str() {
            "xz" | "y" => (DVec3::ZERO, DVec3::Y),
            "xy" | "z" => (DVec3::ZERO, DVec3::Z),
            "custom" => {
                let at = |k: [&str; 3]| {
                    DVec3::new(
                        json_f64(json, k[0], 0.0),
                        json_f64(json, k[1], 0.0),
                        json_f64(json, k[2], 0.0),
                    )
                };
                let n = at(["nx", "ny", "nz"]);
                (
                    at(["ox", "oy", "oz"]),
                    if n.length_squared() > 1e-12 {
                        n.normalize()
                    } else {
                        DVec3::X
                    },
                )
            }
            _ => (DVec3::ZERO, DVec3::X),
        };
        let mut indices = Vec::with_capacity(ids.len());
        for id in &ids {
            indices.push(self.find_idx(*id)?);
        }
        self.push_undo();
        if keep {
            for idx in indices {
                let mut copy = self.bodies[idx].clone();
                copy.kind.mirror(origin, normal);
                copy.id = self.alloc_id();
                copy.locked = false;
                copy.inside = None;
                copy.name = format!("{} Mirror", copy.name);
                copy.color = self.next_color();
                copy.cache = build_display_cache(&copy.kind);
                self.bodies.push(copy);
            }
        } else {
            for idx in self.with_inside(indices) {
                let b = &mut self.bodies[idx];
                b.kind.mirror(origin, normal);
                b.cache = build_display_cache(&b.kind);
                b.carry(|p| origin + reflected(p - origin, normal));
            }
        }
        Ok(format!(
            "Mirrored {} object(s) across {}",
            ids.len(),
            plane.to_uppercase()
        ))
    }

    pub(crate) fn run_array_linear(&mut self, json: &str) -> Result<String, String> {
        let ids = target_ids_from_json(json);
        let count = json_usize(json, "count", 3).clamp(2, 16);
        let step = DVec3::new(
            json_f64(json, "dx", 3.5),
            json_f64(json, "dy", 0.0),
            json_f64(json, "dz", 0.0),
        );
        if ids.is_empty() {
            return Err("Select one or more bodies for Rectangular Array".into());
        }
        let mut src_bodies = Vec::new();
        for id in &ids {
            let idx = self.find_idx(*id)?;
            src_bodies.push(self.bodies[idx].clone());
        }
        self.push_undo();
        let mut created = 0usize;
        for k in 1..count {
            let delta = step * (k as f64);
            for src in &src_bodies {
                let mut c = src.clone();
                c.id = self.alloc_id();
                c.locked = false;
                c.name = format!("{} [{}]", src.name, k + 1);
                c.color = self.next_color();
                c.kind.translate(delta);
                c.cache = build_display_cache(&c.kind);
                self.bodies.push(c);
                created += 1;
            }
        }
        Ok(format!(
            "Rectangular Array: created {created} instance(s) ({count} total, step {:.2},{:.2},{:.2})",
            step.x, step.y, step.z
        ))
    }

    pub(crate) fn run_array_radial(&mut self, json: &str) -> Result<String, String> {
        let ids = target_ids_from_json(json);
        let count = json_usize(json, "count", 6).clamp(2, 24);
        let axis_str = json_str(json, "axis", "z");
        let total_deg = json_f64(json, "total_deg", 360.0).clamp(15.0, 360.0);
        let center = DVec3::new(
            json_f64(json, "cx", 0.0),
            json_f64(json, "cy", 0.0),
            json_f64(json, "cz", 0.0),
        );
        let axis = json_axis(&axis_str);
        if ids.is_empty() {
            return Err("Select one or more bodies for Radial Array".into());
        }
        let mut src_bodies = Vec::new();
        for id in &ids {
            let idx = self.find_idx(*id)?;
            src_bodies.push(self.bodies[idx].clone());
        }
        self.push_undo();
        let step_deg = if (total_deg - 360.0).abs() < 1e-4 {
            360.0 / (count as f64)
        } else {
            total_deg / ((count - 1) as f64)
        };
        let mut created = 0usize;
        for k in 1..count {
            let ang = (step_deg * (k as f64)).to_radians();
            for src in &src_bodies {
                let mut c = src.clone();
                c.id = self.alloc_id();
                c.locked = false;
                c.name = format!("{} [{}]", src.name, k + 1);
                c.color = self.next_color();
                c.kind.rotate(center, axis, ang);
                c.cache = build_display_cache(&c.kind);
                self.bodies.push(c);
                created += 1;
            }
        }
        Ok(format!(
            "Radial Array: created {created} copy(s) ({count} total around {} axis)",
            axis_str.to_uppercase()
        ))
    }

    pub(crate) fn run_array_curve(&mut self, json: &str) -> Result<String, String> {
        let ids = target_ids_from_json(json);
        let count = json_usize(json, "count", 5).clamp(2, 20);
        let (body_id, curve_id) = if ids.len() >= 2 {
            let idx0 = self.find_idx(ids[0])?;
            if matches!(self.bodies[idx0].kind, BodyKind::Curve3D { .. }) {
                (ids[1], ids[0])
            } else {
                (ids[0], ids[1])
            }
        } else {
            (json_u64(json, "id", 0), json_u64(json, "curve_id", 0))
        };
        let b_idx = self.find_idx(body_id)?;
        let c_idx = self.find_idx(curve_id)?;
        let BodyKind::Curve3D { curve, .. } = &self.bodies[c_idx].kind else {
            return Err("Curve Array requires 1 body + 1 3D Curve selected".into());
        };
        let frames =
            compute_bishop_frames(curve, count).map_err(|e| format!("Curve frame error: {e:?}"))?;
        let src = self.bodies[b_idx].clone();
        let src_center = (src.cache.aabb_min + src.cache.aabb_max) * 0.5;
        let f0 = frames[0];
        self.push_undo();
        let mut created = 0usize;
        for (k, fr) in frames.iter().enumerate() {
            let mut c = src.clone();
            c.id = self.alloc_id();
            c.locked = false;
            c.name = format!("{} Path[{}]", src.name, k + 1);
            c.color = self.next_color();
            if let Some((rot_axis, rot_angle)) = axis_angle_between_frames(
                f0.r_axis, f0.s_axis, f0.tangent, fr.r_axis, fr.s_axis, fr.tangent,
            ) {
                c.kind.rotate(src_center, rot_axis, rot_angle);
            }
            c.kind.translate(fr.origin - src_center);
            c.cache = build_display_cache(&c.kind);
            self.bodies.push(c);
            created += 1;
        }
        Ok(format!(
            "Curve Array: placed {created} Bishop-frame oriented instances along Curve #{curve_id}"
        ))
    }
}

/// Computes exact axis-angle `(axis, angle_rad)` rotating right-handed frame `[r0, s0, t0]`
/// onto `[r1, s1, t1]`, used by Bishop-RMF curve path arraying.
fn axis_angle_between_frames(
    r0: DVec3,
    s0: DVec3,
    t0: DVec3,
    r1: DVec3,
    s1: DVec3,
    t1: DVec3,
) -> Option<(DVec3, f64)> {
    // M = F1 * F0^T where columns of Fk are (rk, sk, tk)
    let m00 = r1.x * r0.x + s1.x * s0.x + t1.x * t0.x;
    let m01 = r1.x * r0.y + s1.x * s0.y + t1.x * t0.y;
    let m02 = r1.x * r0.z + s1.x * s0.z + t1.x * t0.z;
    let m10 = r1.y * r0.x + s1.y * s0.x + t1.y * t0.x;
    let m11 = r1.y * r0.y + s1.y * s0.y + t1.y * t0.y;
    let m12 = r1.y * r0.z + s1.y * s0.z + t1.y * t0.z;
    let m20 = r1.z * r0.x + s1.z * s0.x + t1.z * t0.x;
    let m21 = r1.z * r0.y + s1.z * s0.y + t1.z * t0.y;
    let m22 = r1.z * r0.z + s1.z * s0.z + t1.z * t0.z;

    let tr = m00 + m11 + m22;
    let cos_th = ((tr - 1.0) * 0.5).clamp(-1.0, 1.0);
    let theta = cos_th.acos();
    if theta < 1e-6 {
        return None;
    }
    if theta > PI - 1e-4 {
        // 180-degree rotation: pick largest column of M + I
        let c0 = DVec3::new(m00 + 1.0, m10, m20);
        let c1 = DVec3::new(m01, m11 + 1.0, m21);
        let c2 = DVec3::new(m02, m12, m22 + 1.0);
        let best = [c0, c1, c2]
            .into_iter()
            .max_by(|a, b| a.length_squared().total_cmp(&b.length_squared()))
            .unwrap();
        if best.length_squared() > 1e-12 {
            return Some((best.normalize(), PI));
        }
        return None;
    }
    let ax = DVec3::new(m21 - m12, m02 - m20, m10 - m01);
    if ax.length_squared() < 1e-12 {
        None
    } else {
        Some((ax.normalize(), theta))
    }
}
