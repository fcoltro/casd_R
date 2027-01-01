//! Selecting with a box.

use eframe::egui::{Pos2, Rect};
use kernel_math::DVec3;

use crate::document::state::StudioDoc;
use crate::view::camera::project_to_screen;
use crate::view::matrix::Mat4;

/// Evaluates Window (Left-to-Right = fully enclosed) or Crossing (Right-to-Left = touching)
/// Marquee Box Selection over all visible unlocked scene bodies!
pub fn select_bodies_in_marquee(
    doc: &StudioDoc,
    vp: &Mat4,
    rect: Rect,
    start: Pos2,
    end: Pos2,
) -> Vec<u64> {
    let mrect = Rect::from_two_pos(start, end);
    if mrect.width() < 4.0 && mrect.height() < 4.0 {
        return Vec::new();
    }
    let crossing = end.x < start.x;
    let mut hits = Vec::new();
    for b in &doc.bodies {
        if !doc.pickable(b) {
            continue;
        }
        let mn = b.cache.aabb_min;
        let mx = b.cache.aabb_max;
        let corners = [
            DVec3::new(mn.x, mn.y, mn.z),
            DVec3::new(mx.x, mn.y, mn.z),
            DVec3::new(mx.x, mx.y, mn.z),
            DVec3::new(mn.x, mx.y, mn.z),
            DVec3::new(mn.x, mn.y, mx.z),
            DVec3::new(mx.x, mn.y, mx.z),
            DVec3::new(mx.x, mx.y, mx.z),
            DVec3::new(mn.x, mx.y, mx.z),
        ];
        let mut min_x = f32::INFINITY;
        let mut max_x = f32::NEG_INFINITY;
        let mut min_y = f32::INFINITY;
        let mut max_y = f32::NEG_INFINITY;
        let mut projected_any = false;
        for c in corners {
            if let Some((sp, _)) = project_to_screen(c, vp, rect) {
                projected_any = true;
                min_x = min_x.min(sp.x);
                max_x = max_x.max(sp.x);
                min_y = min_y.min(sp.y);
                max_y = max_y.max(sp.y);
            }
        }
        if !projected_any {
            continue;
        }
        let body_rect = Rect::from_min_max(Pos2::new(min_x, min_y), Pos2::new(max_x, max_y));
        let matched = if crossing {
            mrect.intersects(body_rect)
        } else {
            mrect.contains_rect(body_rect)
        };
        if matched {
            hits.push(b.id);
        }
    }
    hits
}

/// Exact 2D Liang-Barsky segment-vs-axis-aligned-rect intersection test for Crossing Marquee.
fn seg_intersects_rect_2d(a: Pos2, b: Pos2, r: Rect) -> bool {
    if r.contains(a) || r.contains(b) {
        return true;
    }
    let dx = b.x - a.x;
    let dy = b.y - a.y;
    let mut t0 = 0.0_f32;
    let mut t1 = 1.0_f32;
    for (p, q) in [
        (-dx, a.x - r.min.x),
        (dx, r.max.x - a.x),
        (-dy, a.y - r.min.y),
        (dy, r.max.y - a.y),
    ] {
        if p.abs() < 1e-8 {
            if q < 0.0 {
                return false;
            }
        } else {
            let t = q / p;
            if p < 0.0 {
                if t > t1 {
                    return false;
                }
                if t > t0 {
                    t0 = t;
                }
            } else {
                if t < t0 {
                    return false;
                }
                if t < t1 {
                    t1 = t;
                }
            }
        }
    }
    t0 <= t1
}

/// Evaluates Window (`L -> R`: both endpoints enclosed) or Crossing (`R -> L`: segment intersects box)
/// 3D Marquee Box Selection over sharp topological edges (`SelectMode::Edge`).
/// Returns `(body_id, sorted_edge_indices)` preferring `prefer_body_id` when it has matches.
pub fn select_edges_in_marquee(
    doc: &StudioDoc,
    vp: &Mat4,
    rect: Rect,
    start: Pos2,
    end: Pos2,
    prefer_body_id: Option<u64>,
) -> Option<(u64, Vec<usize>)> {
    let mrect = Rect::from_two_pos(start, end);
    if mrect.width() < 4.0 && mrect.height() < 4.0 {
        return None;
    }
    let crossing = end.x < start.x;
    let mut candidates: Vec<(u64, Vec<usize>, f32)> = Vec::new();
    for b in &doc.bodies {
        if !doc.pickable(b) || b.cache.edges_meta.is_empty() {
            continue;
        }
        let mut matched: Vec<usize> = Vec::new();
        let mut depth_sum = 0.0_f32;
        for em in &b.cache.edges_meta {
            let Some(on): Option<Vec<_>> = em
                .points
                .iter()
                .map(|p| project_to_screen(*p, vp, rect))
                .collect()
            else {
                continue;
            };
            let hit = if crossing {
                on.windows(2)
                    .any(|w| seg_intersects_rect_2d(w[0].0, w[1].0, mrect))
            } else {
                on.iter().all(|(p, _)| mrect.contains(*p))
            };
            if hit {
                matched.push(em.edge_index);
                depth_sum += 0.5 * (on[0].1 + on[on.len() - 1].1);
            }
        }
        if !matched.is_empty() {
            let avg_d = depth_sum / (matched.len() as f32);
            matched.sort_unstable();
            matched.dedup();
            candidates.push((b.id, matched, avg_d));
        }
    }
    if candidates.is_empty() {
        return None;
    }
    if let Some(pref) = prefer_body_id
        && let Some(pos) = candidates.iter().position(|(bid, _, _)| *bid == pref)
    {
        let (bid, edges, _) = candidates.swap_remove(pos);
        return Some((bid, edges));
    }
    candidates.sort_by(|a, b| b.1.len().cmp(&a.1.len()).then_with(|| a.2.total_cmp(&b.2)));
    let (bid, edges, _) = candidates.remove(0);
    Some((bid, edges))
}

/// Evaluates Window (`L -> R`: full boundary enclosed) or Crossing (`R -> L`: centroid or boundary touches box)
/// 3D Marquee Box Selection over faces (`SelectMode::Face`).
/// Returns `(body_id, sorted_face_indices)` preferring `prefer_body_id` when it has matches.
pub fn select_faces_in_marquee(
    doc: &StudioDoc,
    vp: &Mat4,
    rect: Rect,
    start: Pos2,
    end: Pos2,
    prefer_body_id: Option<u64>,
) -> Option<(u64, Vec<usize>)> {
    let mrect = Rect::from_two_pos(start, end);
    if mrect.width() < 4.0 && mrect.height() < 4.0 {
        return None;
    }
    let crossing = end.x < start.x;
    let mut candidates: Vec<(u64, Vec<usize>, f32)> = Vec::new();
    for b in &doc.bodies {
        if !doc.pickable(b) || b.cache.faces_meta.is_empty() {
            continue;
        }
        let mut matched: Vec<usize> = Vec::new();
        let mut depth_sum = 0.0_f32;
        for fm in &b.cache.faces_meta {
            let Some((pc, dc)) = project_to_screen(fm.centroid, vp, rect) else {
                continue;
            };
            let hit = if fm.boundary_segments.is_empty() {
                mrect.contains(pc)
            } else if crossing {
                mrect.contains(pc)
                    || fm.boundary_segments.iter().any(|&[s0, s1]| {
                        match (
                            project_to_screen(s0, vp, rect),
                            project_to_screen(s1, vp, rect),
                        ) {
                            (Some((pa, _)), Some((pb, _))) => seg_intersects_rect_2d(pa, pb, mrect),
                            _ => false,
                        }
                    })
            } else {
                let mut all_in = mrect.contains(pc);
                if all_in {
                    for &[s0, s1] in &fm.boundary_segments {
                        match (
                            project_to_screen(s0, vp, rect),
                            project_to_screen(s1, vp, rect),
                        ) {
                            (Some((pa, _)), Some((pb, _)))
                                if mrect.contains(pa) && mrect.contains(pb) => {}
                            _ => {
                                all_in = false;
                                break;
                            }
                        }
                    }
                }
                all_in
            };
            if hit {
                matched.push(fm.face_index);
                depth_sum += dc;
            }
        }
        if !matched.is_empty() {
            let avg_d = depth_sum / (matched.len() as f32);
            matched.sort_unstable();
            matched.dedup();
            candidates.push((b.id, matched, avg_d));
        }
    }
    if candidates.is_empty() {
        return None;
    }
    if let Some(pref) = prefer_body_id
        && let Some(pos) = candidates.iter().position(|(bid, _, _)| *bid == pref)
    {
        let (bid, faces, _) = candidates.swap_remove(pos);
        return Some((bid, faces));
    }
    candidates.sort_by(|a, b| b.1.len().cmp(&a.1.len()).then_with(|| a.2.total_cmp(&b.2)));
    let (bid, faces, _) = candidates.remove(0);
    Some((bid, faces))
}

/// Evaluates 3D Marquee Box Selection over Control Vertices (`SelectMode::Cv`).
/// Returns `(body_id, Vec<(cv_index, world_pos)>)` preferring `prefer_body_id` when it has matches.
pub fn select_cvs_in_marquee(
    doc: &StudioDoc,
    vp: &Mat4,
    rect: Rect,
    start: Pos2,
    end: Pos2,
    prefer_body_id: Option<u64>,
) -> Option<(u64, Vec<(usize, DVec3)>)> {
    let mrect = Rect::from_two_pos(start, end);
    if mrect.width() < 4.0 && mrect.height() < 4.0 {
        return None;
    }
    type CvMarqueeCandidate = (u64, Vec<(usize, DVec3)>, f32);
    let mut candidates: Vec<CvMarqueeCandidate> = Vec::new();
    let locked = doc.followers();
    for b in &doc.bodies {
        if !doc.pickable(b) || b.cache.cv_points.is_empty() || locked.contains(&b.id) {
            continue;
        }
        let mut matched: Vec<(usize, DVec3)> = Vec::new();
        let mut depth_sum = 0.0_f32;
        for (i, &pt) in b.cache.cv_points.iter().enumerate() {
            if let Some((sp, d)) = project_to_screen(pt, vp, rect)
                && mrect.contains(sp)
            {
                matched.push((i, pt));
                depth_sum += d;
            }
        }
        if !matched.is_empty() {
            let avg_d = depth_sum / (matched.len() as f32);
            candidates.push((b.id, matched, avg_d));
        }
    }
    if candidates.is_empty() {
        return None;
    }
    if let Some(pref) = prefer_body_id
        && let Some(pos) = candidates.iter().position(|(bid, _, _)| *bid == pref)
    {
        let (bid, cvs, _) = candidates.swap_remove(pos);
        return Some((bid, cvs));
    }
    candidates.sort_by(|a, b| b.1.len().cmp(&a.1.len()).then_with(|| a.2.total_cmp(&b.2)));
    let (bid, cvs, _) = candidates.remove(0);
    Some((bid, cvs))
}
