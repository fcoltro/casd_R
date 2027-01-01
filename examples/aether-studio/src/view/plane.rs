//! The plane that new things lie on, and the plane of the section.

use kernel_math::DVec3;

use crate::app::state::StudioApp;

#[derive(Debug, Clone)]
pub struct ConstructionPlane {
    pub origin: DVec3,
    pub u: DVec3,
    pub v: DVec3,
    pub n: DVec3,
    pub label: String,
}

impl StudioApp {
    pub fn toggle_construction_plane(&mut self) {
        if self.cplane.is_some() && self.picked_face.is_none() {
            self.cplane = None;
            self.set_toast("Construction Plane reset to World XY", false);
            return;
        }
        if let Some(pf) = &self.picked_face
            && let Some(b) = self.doc.bodies.iter().find(|x| x.id == pf.body_id)
            && let Some(fm) = b
                .cache
                .faces_meta
                .iter()
                .find(|f| f.face_index == pf.face_index)
        {
            let n = fm.normal.normalize();
            let hint = if n.x.abs() < 0.9 { DVec3::X } else { DVec3::Y };
            let u = hint.cross(n).normalize();
            let v = n.cross(u).normalize();
            self.cplane = Some(ConstructionPlane {
                origin: fm.centroid,
                u,
                v,
                n,
                label: format!("Face #{}", fm.face_index),
            });
            self.set_toast(
                format!(
                    "Construction Plane aligned to Face #{} (Space resets)",
                    fm.face_index
                ),
                false,
            );
            return;
        }
        if self.selected_ids.len() == 1
            && let Some(b) = self
                .doc
                .bodies
                .iter()
                .find(|x| x.id == self.selected_ids[0])
        {
            let c = DVec3::new(
                0.5 * (b.cache.aabb_min.x + b.cache.aabb_max.x),
                0.5 * (b.cache.aabb_min.y + b.cache.aabb_max.y),
                b.cache.aabb_max.z,
            );
            self.cplane = Some(ConstructionPlane {
                origin: c,
                u: DVec3::X,
                v: DVec3::Y,
                n: DVec3::Z,
                label: format!("{} Top", b.name),
            });
            self.set_toast(
                format!(
                    "Construction Plane placed on top of {} (Z={:.2})",
                    b.name, c.z
                ),
                false,
            );
            return;
        }
        if self.cplane.is_some() {
            self.cplane = None;
            self.set_toast("Construction Plane reset to World XY", false);
        } else {
            self.cplane = Some(ConstructionPlane {
                origin: DVec3::new(0.0, 0.0, 1.5),
                u: DVec3::X,
                v: DVec3::Z,
                n: -DVec3::Y,
                label: "Front XZ".into(),
            });
            self.set_toast("Construction Plane set to Front XZ (Space resets)", false);
        }
    }

    /// Computes the world-space frame `(center, normal, u_axis, v_axis, half_u, half_v)` for the
    /// active 3D Section Cutaway Plane sized comfortably around visible scene bodies.
    pub fn section_plane_frame(&self) -> Option<(DVec3, DVec3, DVec3, DVec3, f64, f64)> {
        if self.section_axis == 0 {
            return None;
        }
        let mut mn = DVec3::splat(f64::INFINITY);
        let mut mx = DVec3::splat(f64::NEG_INFINITY);
        let mut any = false;
        for b in &self.doc.bodies {
            if b.visible && (!b.cache.positions.is_empty() || !b.cache.edge_lines.is_empty()) {
                any = true;
                mn = mn.min(b.cache.aabb_min);
                mx = mx.max(b.cache.aabb_max);
            }
        }
        if !any {
            mn = DVec3::splat(-2.0);
            mx = DVec3::splat(2.0);
        }
        let mid = (mn + mx) * 0.5;
        let ext = (mx - mn) * 0.5;
        let pos = f64::from(self.section_pos);
        let (center, normal, u_ax, v_ax, hu, hv) = match self.section_axis {
            1 => (
                DVec3::new(pos, mid.y, mid.z),
                DVec3::X,
                DVec3::Y,
                DVec3::Z,
                (ext.y + 0.85).max(1.8),
                (ext.z + 0.85).max(1.8),
            ),
            2 => (
                DVec3::new(mid.x, pos, mid.z),
                DVec3::Y,
                DVec3::X,
                DVec3::Z,
                (ext.x + 0.85).max(1.8),
                (ext.z + 0.85).max(1.8),
            ),
            _ => (
                DVec3::new(mid.x, mid.y, pos),
                DVec3::Z,
                DVec3::X,
                DVec3::Y,
                (ext.x + 0.85).max(1.8),
                (ext.y + 0.85).max(1.8),
            ),
        };
        Some((center, normal, u_ax, v_ax, hu, hv))
    }
}
