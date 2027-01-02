//! What is under the pointer.

use eframe::egui::{Pos2, Rect};
use kernel_math::DVec3;

use crate::document::state::{SceneBody, StudioDoc};
use crate::objects::kind::BodyKind;
use crate::view::camera::{Camera, project_to_screen};
use crate::view::matrix::Mat4;

pub(crate) fn dist_point_to_seg_2d(pos: Pos2, pa: Pos2, pb: Pos2, t_min: f32, t_max: f32) -> f32 {
    let v = pb - pa;
    let l2 = v.length_sq();
    let t = if l2 > 1e-6 {
        ((pos - pa).dot(v) / l2).clamp(t_min, t_max)
    } else {
        0.0
    };
    (pos - (pa + v * t)).length()
}

pub fn pick_cv_where(
    doc: &StudioDoc,
    cam: &Camera,
    vp: &Mat4,
    rect: Rect,
    pos: Pos2,
    of: impl Fn(&crate::document::state::SceneBody) -> bool,
) -> Option<(u64, usize, DVec3)> {
    let mut best: Option<(f32, u64, usize, DVec3)> = None;
    for b in &doc.bodies {
        if !doc.pickable(b) || !of(b) {
            continue;
        }
        for (i, &pt) in b.cache.cv_points.iter().enumerate() {
            let Some((sp, depth)) = project_to_screen(pt, vp, rect) else {
                continue;
            };
            let d = (pos - sp).length();
            if d <= 15.0 {
                // One behind a surface has to be meant.
                let hidden = is_point_occluded_by_scene(doc, cam, pt);
                if hidden && d > 7.0 {
                    continue;
                }
                let score = d + depth * 5.0 + if hidden { 20.0 } else { 0.0 };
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
        if !doc.shown(body) || body.cache.triangles.is_empty() {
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

/// The place on a line of points that looks nearest to the cursor: how far it is on the screen, its
/// depth, and where it is.
fn near_line(points: &[DVec3], vp: &Mat4, rect: Rect, pos: Pos2) -> Option<(f32, f32, DVec3)> {
    let near = points.windows(2).filter_map(|w| {
        let ((pa, da), (pb, db)) = (
            project_to_screen(w[0], vp, rect)?,
            project_to_screen(w[1], vp, rect)?,
        );
        let v = pb - pa;
        let t = if v.length_sq() > 1e-6 {
            ((pos - pa).dot(v) / v.length_sq()).clamp(0.0, 1.0)
        } else {
            0.0
        };
        Some((
            pos.distance(pa + v * t),
            da + t * (db - da),
            w[0] + (w[1] - w[0]) * f64::from(t),
        ))
    });
    near.min_by(|a, b| a.0.total_cmp(&b.0))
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
        if !doc.pickable(b) || b.cache.edges_meta.is_empty() {
            continue;
        }
        for em in &b.cache.edges_meta {
            let Some((d, depth, p)) = near_line(&em.points, vp, rect, pos) else {
                continue;
            };
            if d <= 13.0 {
                let hidden = if is_point_occluded_by_scene(doc, cam, p) {
                    60.0
                } else {
                    0.0
                };
                let score = d + depth * 6.0 + hidden;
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
        if !doc.pickable(b) || !matches!(b.kind, BodyKind::Curve3D { .. }) {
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
    pick_surface_hit(doc, cam, rect, pos).map(|(_, body, face)| (body, face))
}

/// The point of the nearest surface under the cursor.
pub fn pick_surface_point(doc: &StudioDoc, cam: &Camera, rect: Rect, pos: Pos2) -> Option<DVec3> {
    pick_surface_hit(doc, cam, rect, pos).map(|(p, _, _)| p)
}

/// The point on the nearest surface under the pointer, its object, and the face of it. The area
/// inside a closed curve counts too.
pub(crate) fn pick_surface_hit(
    doc: &StudioDoc,
    cam: &Camera,
    rect: Rect,
    pos: Pos2,
) -> Option<(DVec3, u64, i32)> {
    pick_hit(doc, cam, rect, pos, |_| true)
}

/// The same without curves, which can lie right on the surface that is meant.
pub(crate) fn pick_face_hit(
    doc: &StudioDoc,
    cam: &Camera,
    rect: Rect,
    pos: Pos2,
) -> Option<(DVec3, u64, i32)> {
    let counts = |b: &SceneBody| !matches!(b.kind, BodyKind::Curve3D { .. });
    pick_hit(doc, cam, rect, pos, counts)
}

fn pick_hit(
    doc: &StudioDoc,
    cam: &Camera,
    rect: Rect,
    pos: Pos2,
    counts: impl Fn(&SceneBody) -> bool,
) -> Option<(DVec3, u64, i32)> {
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
        if !doc.pickable(body) || body.cache.triangles.is_empty() || !counts(body) {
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
    best.map(|(t, bid, fidx)| (orig + dir * t, bid, fidx))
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

        // Pick a face of the starter scene by projecting its first face centroid
        let block = doc
            .bodies
            .iter()
            .find(|b| !b.cache.faces_meta.is_empty())
            .expect("starter scene has a surface");
        let face = &block.cache.faces_meta[0];
        let centroid = face.centroid;
        let (pt, depth) = project_to_screen(centroid, &vp, rect).expect("face visible");
        assert!((0.0..=1.0).contains(&depth));
        let hit = pick_surface(&doc, &cam, rect, pt);
        assert!(hit.is_some(), "surface raycast should hit starter body");

        // Pick a sharp edge by projecting its midpoint
        let edge = &block.cache.edges_meta[0];
        let mid = edge.middle();
        let (ep, _) = project_to_screen(mid, &vp, rect).expect("edge visible");
        let ehit = pick_edge(&doc, &cam, &vp, rect, ep);
        assert!(ehit.is_some(), "edge picker should hit sharp edge");

        // Create a 3D spline curve and verify both curve-body picking and CV picking
        doc.execute_command(r#"{"op":"create_curve","kind":"spline","z":0.0}"#)
            .expect("create spline");
        let curve = doc.bodies.last().expect("curve body");
        let cv0 = curve.cache.cv_points[0];
        let (cvp, _) = project_to_screen(cv0, &vp, rect).expect("cv visible");
        let cv_hit = pick_cv_where(&doc, &cam, &vp, rect, cvp, |_| true);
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

        // 2. Occluded back edge behind a box must NOT beat a front visible edge!
        let mut doc = StudioDoc::new();
        doc.execute_command(r#"{"op":"preset","preset":"empty"}"#)
            .unwrap();
        doc.execute_command(
            r#"{"op":"create_box","w":4.0,"d":4.0,"h":4.0,"x":0.0,"y":0.0,"z":0.0}"#,
        )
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
            .find(|e| {
                (e.start().x - 2.0).abs() < 0.1
                    && (e.start().y - 2.0).abs() < 0.1
                    && (e.end().x - 2.0).abs() < 0.1
            })
            .expect("front vertical edge");
        let back_edge = bx
            .cache
            .edges_meta
            .iter()
            .find(|e| {
                (e.start().x + 2.0).abs() < 0.1
                    && (e.start().y + 2.0).abs() < 0.1
                    && (e.end().x + 2.0).abs() < 0.1
            })
            .expect("back occluded vertical edge");

        let f_mid = (front_edge.start() + front_edge.end()) * 0.5;
        let b_mid = back_edge.middle();
        assert!(
            !is_point_occluded_by_scene(&doc, &cam2, f_mid),
            "front edge must not be occluded"
        );
        assert!(
            is_point_occluded_by_scene(&doc, &cam2, b_mid),
            "back edge behind box must be occluded"
        );

        let (fp, _) = project_to_screen(f_mid, &vp, rect).unwrap();
        let hit = pick_edge(&doc, &cam2, &vp, rect, fp);
        assert_eq!(hit, Some((bx.id, front_edge.edge_index)));
    }
}
