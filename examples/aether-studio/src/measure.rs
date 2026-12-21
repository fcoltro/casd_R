//! Interactive 3D CAD Precision Tools for Aether Studio (`#![forbid(unsafe_code)]`):
//! - **3D Point-to-Point Caliper / Measure Tool (`M`)** with smart 3D snapping to Vertices/CVs,
//!   Edge Endpoints, Edge Midpoints, Face Centroids, Surface Ray Hits & Floor Grid, orthogonal
//!   `ΔX / ΔY / ΔZ` projection legs, and pinnable on-viewport callout labels.
//! - **Live On-Viewport 3D Dimension Callouts** during Modal transforms (`G/R/S/B/E/O/P`),
//!   Gizmo Drags, and Sharp Edge inspection so engineers never look away from the 3D model.
//! - **Window / Crossing Marquee Box Selection** (`Ctrl+LMB Drag` or `V` Box Select mode):
//!   Left-to-Right solid blue = enclosed Window Select; Right-to-Left dashed green = Crossing Select.

use eframe::egui::{
    self, Align2, Color32, CornerRadius, FontId, Painter, Pos2, Rect, Stroke, Vec2,
};
use kernel_math::DVec3;

use crate::app::{ModalKind, StudioApp};
use crate::camera::{Camera, GizmoKind, MAT4_IDENTITY, Mat4, project_to_screen};
use crate::document::StudioDoc;
use crate::theme::{ACCENT, GOLD, GREEN, ORANGE, RED, StudioTheme, TEAL};
use crate::viewport::{DynamicLineBatch, DynamicPointBatch};
use crate::workbenches::LengthUnit;

/// Persistent 3D Object Snap & Precision Increment settings for direct modeling,
/// multi-mode gizmos, modals, and interactive primitive placement.
#[derive(Debug, Clone)]
pub struct SnapSettings {
    pub enabled: bool,
    pub linear_step: f64,
    pub angle_step_deg: f64,
    pub scale_step: f64,
    pub snap_vertex: bool,
    pub snap_midpoint: bool,
    pub snap_center: bool,
    pub snap_grid: bool,
}

impl Default for SnapSettings {
    fn default() -> Self {
        Self {
            enabled: true,
            linear_step: 0.25,
            angle_step_deg: 15.0,
            scale_step: 0.10,
            snap_vertex: true,
            snap_midpoint: true,
            snap_center: true,
            snap_grid: true,
        }
    }
}

impl SnapSettings {
    pub fn quantize_linear(&self, raw: f64, fine: bool) -> f64 {
        if !self.enabled {
            return if fine { (raw * 100.0).round() * 0.01 } else { raw };
        }
        let step = if fine {
            (self.linear_step * 0.2).max(0.01)
        } else {
            self.linear_step.max(0.01)
        };
        (raw / step).round() * step
    }

    pub fn quantize_angle(&self, raw_deg: f64, fine: bool) -> f64 {
        if !self.enabled {
            return if fine { (raw_deg * 2.0).round() * 0.5 } else { raw_deg };
        }
        let step = if fine { 1.0 } else { self.angle_step_deg.max(1.0) };
        (raw_deg / step).round() * step
    }

    pub fn quantize_scale(&self, raw: f64, fine: bool) -> f64 {
        if !self.enabled {
            return raw.clamp(0.1, 10.0);
        }
        let step = if fine { 0.01 } else { self.scale_step.max(0.01) };
        ((raw / step).round() * step).clamp(0.1, 10.0)
    }

    pub fn short_label(&self, unit: LengthUnit) -> String {
        if !self.enabled {
            return "Snap OFF".into();
        }
        format!(
            "Snap {:.2}{}",
            self.linear_step * unit.factor(),
            unit.suffix()
        )
    }
}

/// Smart 3D snap target category for the interactive Caliper / Measure tool.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum MeasureSnapKind {
    Vertex,
    EdgeMidpoint,
    FaceCenter,
    Surface,
    Grid,
}

impl MeasureSnapKind {
    pub fn label(self) -> &'static str {
        match self {
            Self::Vertex => "Vertex",
            Self::EdgeMidpoint => "Midpoint",
            Self::FaceCenter => "Face Center",
            Self::Surface => "Surface",
            Self::Grid => "Grid",
        }
    }

    pub fn short_tag(self) -> &'static str {
        match self {
            Self::Vertex => "VTX",
            Self::EdgeMidpoint => "MID",
            Self::FaceCenter => "CTR",
            Self::Surface => "SRF",
            Self::Grid => "GRD",
        }
    }

    pub fn color(self) -> Color32 {
        match self {
            Self::Vertex => GREEN,
            Self::EdgeMidpoint => TEAL,
            Self::FaceCenter => ORANGE,
            Self::Surface => GOLD,
            Self::Grid => ACCENT,
        }
    }

    pub fn rgba_f32(self) -> [f32; 4] {
        let c = self.color();
        [
            f32::from(c.r()) / 255.0,
            f32::from(c.g()) / 255.0,
            f32::from(c.b()) / 255.0,
            1.0,
        ]
    }
}

/// Snapped 3D measurement endpoint.
#[derive(Debug, Clone, Copy)]
pub struct MeasurePoint {
    pub pos: DVec3,
    pub kind: MeasureSnapKind,
    #[allow(dead_code)]
    pub body_id: Option<u64>,
}

/// A completed (pinned) point-to-point 3D caliper measurement.
#[derive(Debug, Clone)]
pub struct MeasureEntry {
    pub a: MeasurePoint,
    pub b: MeasurePoint,
}

impl MeasureEntry {
    pub fn distance(&self) -> f64 {
        (self.b.pos - self.a.pos).length()
    }

    pub fn delta(&self) -> DVec3 {
        self.b.pos - self.a.pos
    }

    pub fn elevation_angle_deg(&self) -> f64 {
        let d = self.delta();
        let horiz = d.x.hypot(d.y);
        if horiz < 1e-12 && d.z.abs() < 1e-12 {
            0.0
        } else {
            d.z.atan2(horiz).to_degrees()
        }
    }
}

/// Persistent interactive 3D Measure / Caliper tool state.
#[derive(Debug, Clone)]
pub struct MeasureToolState {
    pub active: bool,
    pub first: Option<MeasurePoint>,
    pub hover: Option<MeasurePoint>,
    pub pinned: Vec<MeasureEntry>,
    pub show_components: bool,
}

impl Default for MeasureToolState {
    fn default() -> Self {
        Self {
            active: false,
            first: None,
            hover: None,
            pinned: Vec::new(),
            show_components: true,
        }
    }
}

impl MeasureToolState {
    pub fn toggle(&mut self) {
        self.active = !self.active;
        if !self.active {
            self.first = None;
            self.hover = None;
        }
    }

    pub fn clear_all(&mut self) {
        self.first = None;
        self.pinned.clear();
    }

    /// Commits a clicked point into the caliper: 1st click anchors `first`, 2nd click pins an entry!
    pub fn click_point(&mut self, pt: MeasurePoint) -> Option<MeasureEntry> {
        if let Some(a) = self.first.take() {
            let entry = MeasureEntry { a, b: pt };
            self.pinned.push(entry.clone());
            Some(entry)
        } else {
            self.first = Some(pt);
            None
        }
    }

    /// Emits 3D caliper beams, optional orthogonal `ΔX/ΔY/ΔZ` breakdown legs, and endpoint dots.
    pub fn emit_3d_overlays(
        &self,
        dyn_lines: &mut Vec<DynamicLineBatch>,
        dyn_points: &mut Vec<DynamicPointBatch>,
    ) {
        let mut main_segs = Vec::new();
        let mut dx_segs = Vec::new();
        let mut dy_segs = Vec::new();
        let mut dz_segs = Vec::new();
        let mut end_pts = Vec::new();

        let mut push_pair = |a: DVec3, b: DVec3| {
            main_segs.push([a, b]);
            end_pts.push(a);
            end_pts.push(b);
            if self.show_components {
                let p_x = DVec3::new(b.x, a.y, a.z);
                let p_xy = DVec3::new(b.x, b.y, a.z);
                if (p_x - a).length() > 1e-4 {
                    dx_segs.push([a, p_x]);
                }
                if (p_xy - p_x).length() > 1e-4 {
                    dy_segs.push([p_x, p_xy]);
                }
                if (b - p_xy).length() > 1e-4 {
                    dz_segs.push([p_xy, b]);
                }
            }
        };

        for m in &self.pinned {
            push_pair(m.a.pos, m.b.pos);
        }
        if self.active
            && let Some(a) = self.first
        {
            if let Some(h) = self.hover {
                push_pair(a.pos, h.pos);
            } else {
                end_pts.push(a.pos);
            }
        }

        if !dx_segs.is_empty() {
            dyn_lines.push(DynamicLineBatch {
                segments: dx_segs,
                model: MAT4_IDENTITY,
                color: [0.96, 0.34, 0.38, 0.78],
                width_px: 1.5,
                depth_test: false,
            });
        }
        if !dy_segs.is_empty() {
            dyn_lines.push(DynamicLineBatch {
                segments: dy_segs,
                model: MAT4_IDENTITY,
                color: [0.24, 0.88, 0.50, 0.78],
                width_px: 1.5,
                depth_test: false,
            });
        }
        if !dz_segs.is_empty() {
            dyn_lines.push(DynamicLineBatch {
                segments: dz_segs,
                model: MAT4_IDENTITY,
                color: [0.30, 0.68, 1.0, 0.82],
                width_px: 1.5,
                depth_test: false,
            });
        }
        if !main_segs.is_empty() {
            dyn_lines.push(DynamicLineBatch {
                segments: main_segs,
                model: MAT4_IDENTITY,
                color: [1.0, 0.84, 0.22, 0.98],
                width_px: 2.6,
                depth_test: false,
            });
        }
        if !end_pts.is_empty() {
            dyn_points.push(DynamicPointBatch {
                points: end_pts,
                color: [1.0, 0.86, 0.24, 1.0],
                size_px: 9.5,
            });
        }
        if self.active
            && let Some(h) = self.hover
        {
            dyn_points.push(DynamicPointBatch {
                points: vec![h.pos],
                color: h.kind.rgba_f32(),
                size_px: 11.5,
            });
        }
    }

    /// Paints floating on-viewport caliper distance pills & snap cursor badge.
    pub fn paint_viewport_overlays(
        &self,
        painter: &Painter,
        vp: &Mat4,
        rect: Rect,
        unit: LengthUnit,
        theme: &StudioTheme,
    ) {
        let u_scale = unit.factor();
        let u_lbl = unit.suffix();

        for (idx, m) in self.pinned.iter().enumerate() {
            let mid = (m.a.pos + m.b.pos) * 0.5;
            if let Some((sp, _)) = project_to_screen(mid, vp, rect) {
                let d = m.distance() * u_scale;
                let txt = format!("M{}: {:.2} {u_lbl}", idx + 1, d);
                paint_callout_pill(painter, sp + Vec2::new(0.0, -14.0), &txt, GOLD, theme);
            }
        }

        if self.active {
            if let (Some(a), Some(h)) = (self.first, self.hover) {
                let mid = (a.pos + h.pos) * 0.5;
                if let Some((sp, _)) = project_to_screen(mid, vp, rect) {
                    let dl = (h.pos - a.pos) * u_scale;
                    let dist = dl.length();
                    let txt = format!(
                        "{:.2} {u_lbl}  (ΔX {:+.2}  ΔY {:+.2}  ΔZ {:+.2})",
                        dist, dl.x, dl.y, dl.z
                    );
                    paint_callout_pill(painter, sp + Vec2::new(0.0, -18.0), &txt, TEAL, theme);
                }
            }
            if let Some(h) = self.hover
                && let Some((sp, _)) = project_to_screen(h.pos, vp, rect)
            {
                let col = h.kind.color();
                painter.circle_stroke(sp, 8.5, Stroke::new(1.8, col));
                paint_callout_pill(
                    painter,
                    sp + Vec2::new(42.0, -16.0),
                    h.kind.label(),
                    col,
                    theme,
                );
            }
        }
    }
}

/// Snaps `screen_pos` in the 3D viewport to the highest-priority geometric feature:
/// Vertex/CV -> Sharp Edge Midpoint -> Face Centroid -> Exact Surface Ray Hit -> Floor Grid.
pub fn snap_measure_point(
    doc: &StudioDoc,
    cam: &Camera,
    vp: &Mat4,
    rect: Rect,
    screen_pos: Pos2,
) -> Option<MeasurePoint> {
    let mut best_vtx: Option<(f32, f32, DVec3, u64)> = None; // (px_dist, ndc_z, pos, bid)
    let mut best_mid: Option<(f32, f32, DVec3, u64)> = None;
    let mut best_fc: Option<(f32, f32, DVec3, u64)> = None;

    for b in &doc.bodies {
        if !b.visible {
            continue;
        }
        // 1. Vertices / CVs / Sharp edge endpoints
        for &pt in &b.cache.cv_points {
            if let Some((sp, z)) = project_to_screen(pt, vp, rect) {
                let d = sp.distance(screen_pos);
                if d <= 12.0 && best_vtx.is_none_or(|cur| d < cur.0 - 1.5 || ((d - cur.0).abs() <= 1.5 && z < cur.1)) {
                    best_vtx = Some((d, z, pt, b.id));
                }
            }
        }
        for em in &b.cache.edges_meta {
            for pt in [em.start, em.end] {
                if let Some((sp, z)) = project_to_screen(pt, vp, rect) {
                    let d = sp.distance(screen_pos);
                    if d <= 12.0 && best_vtx.is_none_or(|cur| d < cur.0 - 1.5 || ((d - cur.0).abs() <= 1.5 && z < cur.1)) {
                        best_vtx = Some((d, z, pt, b.id));
                    }
                }
            }
            let mid = (em.start + em.end) * 0.5;
            if let Some((sp, z)) = project_to_screen(mid, vp, rect) {
                let d = sp.distance(screen_pos);
                if d <= 11.0 && best_mid.is_none_or(|cur| d < cur.0 - 1.5 || ((d - cur.0).abs() <= 1.5 && z < cur.1)) {
                    best_mid = Some((d, z, mid, b.id));
                }
            }
        }
        for fm in &b.cache.faces_meta {
            if let Some((sp, z)) = project_to_screen(fm.centroid, vp, rect) {
                let d = sp.distance(screen_pos);
                if d <= 12.0 && best_fc.is_none_or(|cur| d < cur.0 - 1.5 || ((d - cur.0).abs() <= 1.5 && z < cur.1)) {
                    best_fc = Some((d, z, fm.centroid, b.id));
                }
            }
        }
    }

    if let Some((_, _, pos, bid)) = best_vtx {
        return Some(MeasurePoint {
            pos,
            kind: MeasureSnapKind::Vertex,
            body_id: Some(bid),
        });
    }
    if let Some((_, _, pos, bid)) = best_mid {
        return Some(MeasurePoint {
            pos,
            kind: MeasureSnapKind::EdgeMidpoint,
            body_id: Some(bid),
        });
    }
    if let Some((_, _, pos, bid)) = best_fc {
        return Some(MeasurePoint {
            pos,
            kind: MeasureSnapKind::FaceCenter,
            body_id: Some(bid),
        });
    }

    // 2. Exact triangle ray hit on visible surfaces
    let (ro, rd) = cam.ray(rect, screen_pos);
    let mut best_hit: Option<(f64, u64)> = None;
    for b in &doc.bodies {
        if !b.visible || b.cache.triangles.is_empty() {
            continue;
        }
        for &[i0, i1, i2] in &b.cache.triangles {
            let (Some(&v0), Some(&v1), Some(&v2)) = (
                b.cache.positions.get(i0 as usize),
                b.cache.positions.get(i1 as usize),
                b.cache.positions.get(i2 as usize),
            ) else {
                continue;
            };
            if let Some(t) = ray_tri_mt(ro, rd, v0, v1, v2)
                && best_hit.is_none_or(|cur| t < cur.0)
            {
                best_hit = Some((t, b.id));
            }
        }
    }
    if let Some((t, bid)) = best_hit {
        return Some(MeasurePoint {
            pos: ro + rd * t,
            kind: MeasureSnapKind::Surface,
            body_id: Some(bid),
        });
    }

    // 3. Fallback: z = 0 studio floor snapped to 0.5 units
    if rd.z.abs() > 1e-6 {
        let t = -ro.z / rd.z;
        if t > 0.0 && t < 1e4 {
            let p = ro + rd * t;
            let snapped = DVec3::new((p.x * 2.0).round() * 0.5, (p.y * 2.0).round() * 0.5, 0.0);
            return Some(MeasurePoint {
                pos: snapped,
                kind: MeasureSnapKind::Grid,
                body_id: None,
            });
        }
    }
    None
}

/// Configurable 3D Object Snap resolver for direct modeling (Move gizmos, Modal Move,
/// and Click-to-Place primitives). Honors `settings` flags and optionally skips `exclude_body_id`
/// so a dragged body snaps cleanly onto vertices, edge midpoints, or face centers of OTHER bodies.
pub fn snap_3d_object_point(
    doc: &StudioDoc,
    cam: &Camera,
    vp: &Mat4,
    rect: Rect,
    screen_pos: Pos2,
    settings: &SnapSettings,
    exclude_body_id: Option<u64>,
) -> Option<MeasurePoint> {
    if !settings.enabled {
        return None;
    }
    let mut best_vtx: Option<(f32, f32, DVec3, u64)> = None;
    let mut best_mid: Option<(f32, f32, DVec3, u64)> = None;
    let mut best_fc: Option<(f32, f32, DVec3, u64)> = None;

    for b in &doc.bodies {
        if !b.visible || exclude_body_id == Some(b.id) {
            continue;
        }
        if settings.snap_vertex {
            for &pt in &b.cache.cv_points {
                if let Some((sp, z)) = project_to_screen(pt, vp, rect) {
                    let d = sp.distance(screen_pos);
                    if d <= 14.0 && best_vtx.is_none_or(|cur| d < cur.0 - 1.5 || ((d - cur.0).abs() <= 1.5 && z < cur.1)) {
                        best_vtx = Some((d, z, pt, b.id));
                    }
                }
            }
            for em in &b.cache.edges_meta {
                for pt in [em.start, em.end] {
                    if let Some((sp, z)) = project_to_screen(pt, vp, rect) {
                        let d = sp.distance(screen_pos);
                        if d <= 14.0 && best_vtx.is_none_or(|cur| d < cur.0 - 1.5 || ((d - cur.0).abs() <= 1.5 && z < cur.1)) {
                            best_vtx = Some((d, z, pt, b.id));
                        }
                    }
                }
            }
        }
        if settings.snap_midpoint {
            for em in &b.cache.edges_meta {
                let mid = (em.start + em.end) * 0.5;
                if let Some((sp, z)) = project_to_screen(mid, vp, rect) {
                    let d = sp.distance(screen_pos);
                    if d <= 13.0 && best_mid.is_none_or(|cur| d < cur.0 - 1.5 || ((d - cur.0).abs() <= 1.5 && z < cur.1)) {
                        best_mid = Some((d, z, mid, b.id));
                    }
                }
            }
        }
        if settings.snap_center {
            for fm in &b.cache.faces_meta {
                if let Some((sp, z)) = project_to_screen(fm.centroid, vp, rect) {
                    let d = sp.distance(screen_pos);
                    if d <= 13.0 && best_fc.is_none_or(|cur| d < cur.0 - 1.5 || ((d - cur.0).abs() <= 1.5 && z < cur.1)) {
                        best_fc = Some((d, z, fm.centroid, b.id));
                    }
                }
            }
        }
    }

    if let Some((_, _, pos, bid)) = best_vtx {
        return Some(MeasurePoint {
            pos,
            kind: MeasureSnapKind::Vertex,
            body_id: Some(bid),
        });
    }
    if let Some((_, _, pos, bid)) = best_mid {
        return Some(MeasurePoint {
            pos,
            kind: MeasureSnapKind::EdgeMidpoint,
            body_id: Some(bid),
        });
    }
    if let Some((_, _, pos, bid)) = best_fc {
        return Some(MeasurePoint {
            pos,
            kind: MeasureSnapKind::FaceCenter,
            body_id: Some(bid),
        });
    }

    if settings.snap_grid {
        let (ro, rd) = cam.ray(rect, screen_pos);
        if rd.z.abs() > 1e-6 {
            let t = -ro.z / rd.z;
            if t > 0.0 && t < 1e4 {
                let p = ro + rd * t;
                let step = settings.linear_step.max(0.05);
                let snapped = DVec3::new(
                    (p.x / step).round() * step,
                    (p.y / step).round() * step,
                    0.0,
                );
                return Some(MeasurePoint {
                    pos: snapped,
                    kind: MeasureSnapKind::Grid,
                    body_id: None,
                });
            }
        }
    }
    None
}

/// Paints a crisp CAD geometric object-snap marker (`VTX` square, `MID` triangle,
/// `CTR` circle, `GRD` crosshair) + tag directly on the 3D viewport canvas.
pub fn paint_3d_snap_glyph(
    painter: &Painter,
    vp: &Mat4,
    rect: Rect,
    pt: MeasurePoint,
    theme: &StudioTheme,
) {
    let Some((sp, _)) = project_to_screen(pt.pos, vp, rect) else {
        return;
    };
    let col = pt.kind.color();
    let stroke = Stroke::new(1.8, col);
    match pt.kind {
        MeasureSnapKind::Vertex => {
            let sq = Rect::from_center_size(sp, Vec2::splat(11.0));
            painter.rect_stroke(sq, CornerRadius::same(1), stroke, egui::StrokeKind::Middle);
            painter.circle_filled(sp, 2.2, col);
        }
        MeasureSnapKind::EdgeMidpoint => {
            let tri = vec![
                sp + Vec2::new(0.0, -7.0),
                sp + Vec2::new(6.5, 5.0),
                sp + Vec2::new(-6.5, 5.0),
            ];
            painter.add(egui::Shape::closed_line(tri, stroke));
            painter.circle_filled(sp, 2.0, col);
        }
        MeasureSnapKind::FaceCenter => {
            painter.circle_stroke(sp, 6.5, stroke);
            painter.line_segment([sp - Vec2::new(4.0, 0.0), sp + Vec2::new(4.0, 0.0)], Stroke::new(1.2, col));
            painter.line_segment([sp - Vec2::new(0.0, 4.0), sp + Vec2::new(0.0, 4.0)], Stroke::new(1.2, col));
        }
        MeasureSnapKind::Surface | MeasureSnapKind::Grid => {
            painter.line_segment([sp - Vec2::new(6.0, 0.0), sp + Vec2::new(6.0, 0.0)], stroke);
            painter.line_segment([sp - Vec2::new(0.0, 6.0), sp + Vec2::new(0.0, 6.0)], stroke);
            painter.circle_filled(sp, 2.0, col);
        }
    }
    let tag_r = Rect::from_center_size(sp + Vec2::new(22.0, -14.0), Vec2::new(32.0, 15.0));
    painter.rect_filled(tag_r, CornerRadius::same(3), theme.panel_bg);
    painter.rect_stroke(tag_r, CornerRadius::same(3), Stroke::new(1.0, col), egui::StrokeKind::Inside);
    painter.text(
        tag_r.center(),
        Align2::CENTER_CENTER,
        pt.kind.short_tag(),
        FontId::monospace(8.8),
        theme.readable_accent(col),
    );
}

fn dominant_axis_tag(n: DVec3) -> &'static str {
    let (ax, ay, az) = (n.x.abs(), n.y.abs(), n.z.abs());
    if ax >= ay && ax >= az {
        if n.x >= 0.0 { "+X" } else { "−X" }
    } else if ay >= ax && ay >= az {
        if n.y >= 0.0 { "+Y" } else { "−Y" }
    } else if n.z >= 0.0 {
        "+Z"
    } else {
        "−Z"
    }
}

fn face_poly_area(poly: &[[f64; 2]]) -> f64 {
    if poly.len() < 3 {
        return 0.0;
    }
    let mut sum = 0.0;
    for i in 0..poly.len() {
        let a = poly[i];
        let b = poly[(i + 1) % poly.len()];
        sum += a[0] * b[1] - b[0] * a[1];
    }
    0.5 * sum.abs()
}

fn ray_tri_mt(ro: DVec3, rd: DVec3, v0: DVec3, v1: DVec3, v2: DVec3) -> Option<f64> {
    let e1 = v1 - v0;
    let e2 = v2 - v0;
    let p = rd.cross(e2);
    let det = e1.dot(p);
    if det.abs() < 1e-11 {
        return None;
    }
    let inv = 1.0 / det;
    let tvec = ro - v0;
    let u = tvec.dot(p) * inv;
    if !(0.0..=1.0).contains(&u) {
        return None;
    }
    let q = tvec.cross(e1);
    let v = rd.dot(q) * inv;
    if v < 0.0 || u + v > 1.0 {
        return None;
    }
    let t = e2.dot(q) * inv;
    (t > 1e-5).then_some(t)
}

/// Paints a crisp high-contrast CAD callout pill centered at `center`.
pub fn paint_callout_pill(
    painter: &Painter,
    center: Pos2,
    text: &str,
    accent: Color32,
    theme: &StudioTheme,
) {
    let w = (text.len() as f32 * 6.5 + 16.0).max(46.0);
    let r = Rect::from_center_size(center, Vec2::new(w, 20.0));
    painter.rect_filled(r, CornerRadius::same(5), theme.panel_bg);
    painter.rect_stroke(
        r,
        CornerRadius::same(5),
        Stroke::new(1.2, accent),
        egui::StrokeKind::Inside,
    );
    painter.text(
        r.center(),
        Align2::CENTER_CENTER,
        text,
        FontId::monospace(10.2),
        theme.text,
    );
}

/// Paints a sleek, constant-screen-size, anti-aliased modern CAD 3D Gizmo directly onto
/// the viewport canvas using exact 3D-to-2D projection, back-to-front depth sorting,
/// translucent filled planar move tiles, 90° quarter-arc rotation handles (or depth-shaded
/// full rings in Rotate mode), solid dart arrowheads, solid scale blocks, and a clean center hub.
pub fn paint_modern_3d_gizmo(
    app: &StudioApp,
    painter: &Painter,
    vp: &Mat4,
    rect: Rect,
    theme: &StudioTheme,
) {
    let handles = app.active_gizmo_handles();
    if handles.is_empty() {
        return;
    }

    let halo_col = Color32::from_rgba_unmultiplied(10, 14, 22, 138);
    let hot_col = Color32::from_rgb(255, 236, 128);
    let dragging_any = app.gizmo_drag.is_some();

    let shift_for = |body_id: u64| -> DVec3 {
        if let Some(gd) = &app.gizmo_drag
            && gd.handle.body_id == body_id
        {
            match &gd.handle.kind {
                GizmoKind::TranslateAxis | GizmoKind::TranslatePlane { .. } => gd.delta_vec,
                GizmoKind::PushPullFace => gd.handle.axis * gd.value,
                _ => DVec3::ZERO,
            }
        } else {
            DVec3::ZERO
        }
    };

    let rgba_to_col = |c: [f32; 4], alpha_mul: f32| -> Color32 {
        Color32::from_rgba_unmultiplied(
            (c[0].clamp(0.0, 1.0) * 255.0) as u8,
            (c[1].clamp(0.0, 1.0) * 255.0) as u8,
            (c[2].clamp(0.0, 1.0) * 255.0) as u8,
            (c[3].clamp(0.0, 1.0) * alpha_mul.clamp(0.0, 1.0) * 255.0) as u8,
        )
    };

    // Sort handles back-to-front by projected representative depth (farther first, closer on top),
    // with planar tiles subtly underneath axis stems and uniform scale hub cleanly on top.
    let mut order: Vec<(usize, f32, i32)> = handles
        .iter()
        .enumerate()
        .map(|(idx, h)| {
            let sh = shift_for(h.body_id);
            let probe = match &h.kind {
                GizmoKind::TranslatePlane { axis_u, axis_v, offset, size } => {
                    h.origin + sh + (*axis_u + *axis_v) * (*offset + *size * 0.5)
                }
                GizmoKind::RotateRing { axis_u, axis_v, radius, start_rad, end_rad } => {
                    let mid = 0.5 * (*start_rad + *end_rad);
                    h.origin + sh + (*axis_u * mid.cos() + *axis_v * mid.sin()) * *radius
                }
                GizmoKind::ScaleUniform { .. } => h.origin + sh,
                _ => h.tip + sh,
            };
            let depth = project_to_screen(probe, vp, rect).map(|(_, d)| d).unwrap_or(0.5);
            let layer = match &h.kind {
                GizmoKind::SectionPlane { .. } | GizmoKind::TranslatePlane { .. } => 0,
                GizmoKind::RotateRing { .. } => 1,
                GizmoKind::TranslateAxis
                | GizmoKind::ScaleAxis
                | GizmoKind::PushPullFace
                | GizmoKind::EdgeBevel { .. }
                | GizmoKind::ExtrudeCurve
                | GizmoKind::HoleDepth
                | GizmoKind::HoleDiameter => 2,
                GizmoKind::ScaleUniform { .. } => 3,
            };
            (idx, depth, layer)
        })
        .collect();
    order.sort_by(|a, b| {
        a.2.cmp(&b.2)
            .then_with(|| b.1.partial_cmp(&a.1).unwrap_or(std::cmp::Ordering::Equal))
    });

    // Track whether a multi-axis body hub should be drawn cleanly in the center
    let mut body_hub: Option<(Pos2, bool)> = None;

    for (idx, _, _) in order {
        let h = &handles[idx];
        let sh = shift_for(h.body_id);
        let origin = h.origin + sh;
        let tip = h.tip + sh;

        let is_active = app
            .gizmo_drag
            .as_ref()
            .is_some_and(|gd| gd.handle.axis_name == h.axis_name);
        let is_hot = is_active
            || (!dragging_any && app.hovered_gizmo_axis == Some(h.axis_name));
        let alpha_mul = if dragging_any && !is_active { 0.28 } else { 1.0 };
        let fg = if is_hot {
            hot_col
        } else {
            rgba_to_col(h.color, alpha_mul)
        };
        let halo = halo_col.gamma_multiply(alpha_mul);

        let Some((p0, orig_depth)) = project_to_screen(origin, vp, rect) else {
            continue;
        };

        if matches!(
            h.kind,
            GizmoKind::TranslateAxis | GizmoKind::RotateRing { .. } | GizmoKind::ScaleAxis
        ) {
            body_hub = Some((p0, matches!(h.kind, GizmoKind::ScaleAxis)));
        }

        match &h.kind {
            GizmoKind::TranslatePlane { axis_u, axis_v, offset, size } => {
                let q0 = origin + *axis_u * *offset + *axis_v * *offset;
                let q1 = q0 + *axis_u * *size;
                let q2 = q1 + *axis_v * *size;
                let q3 = q0 + *axis_v * *size;
                if let (Some((s0, _)), Some((s1, _)), Some((s2, _)), Some((s3, _))) = (
                    project_to_screen(q0, vp, rect),
                    project_to_screen(q1, vp, rect),
                    project_to_screen(q2, vp, rect),
                    project_to_screen(q3, vp, rect),
                ) {
                    let area2 = ((s1.x - s0.x) * (s3.y - s0.y) - (s1.y - s0.y) * (s3.x - s0.x)).abs();
                    if area2 < 24.0 {
                        continue;
                    }
                    let fill_alpha = if is_hot { 155 } else { (54.0 * alpha_mul) as u8 };
                    let fill = Color32::from_rgba_unmultiplied(fg.r(), fg.g(), fg.b(), fill_alpha);
                    let border_w = if is_hot { 2.0 } else { 1.4 };
                    painter.add(egui::Shape::convex_polygon(
                        vec![s0, s1, s2, s3],
                        fill,
                        Stroke::new(border_w, fg),
                    ));
                }
            }
            GizmoKind::RotateRing { axis_u, axis_v, radius, start_rad, end_rad } => {
                let span = (*end_rad - *start_rad).abs();
                let is_full = span > std::f64::consts::PI * 1.5;
                let segs = if is_full { 56usize } else { 22usize };

                // Active rotation drag: translucent swept pie sector + crisp start/end spokes
                if is_active
                    && let Some(gd) = &app.gizmo_drag
                    && gd.value.abs() > 0.3
                {
                    let sweep = gd.value.to_radians();
                    let wsteps = ((gd.value.abs() / 5.0).ceil() as usize).clamp(6, 48);
                    let mut pts = Vec::with_capacity(wsteps + 2);
                    pts.push(p0);
                    let mut p_start_s = None;
                    let mut p_end_s = None;
                    for k in 0..=wsteps {
                        let a = *start_rad + sweep * (k as f64) / (wsteps as f64);
                        let p3 = origin + (*axis_u * a.cos() + *axis_v * a.sin()) * *radius;
                        if let Some((sp, _)) = project_to_screen(p3, vp, rect) {
                            if k == 0 {
                                p_start_s = Some(sp);
                            }
                            if k == wsteps {
                                p_end_s = Some(sp);
                            }
                            pts.push(sp);
                        }
                    }
                    if pts.len() >= 3 {
                        let sector_fill = Color32::from_rgba_unmultiplied(fg.r(), fg.g(), fg.b(), 64);
                        // Draw triangle fan so even >180° concave sweeps render flawlessly
                        for w in pts[1..].windows(2) {
                            painter.add(egui::Shape::convex_polygon(
                                vec![p0, w[0], w[1]],
                                sector_fill,
                                Stroke::NONE,
                            ));
                        }
                    }
                    if let Some(ps) = p_start_s {
                        painter.line_segment(
                            [p0, ps],
                            Stroke::new(1.4, Color32::from_rgba_unmultiplied(fg.r(), fg.g(), fg.b(), 150)),
                        );
                    }
                    if let Some(pe) = p_end_s {
                        painter.line_segment([p0, pe], Stroke::new(2.0, fg));
                    }
                }

                let mut projected: Vec<(Pos2, f32)> = Vec::with_capacity(segs + 1);
                for k in 0..=segs {
                    let t = (k as f64) / (segs as f64);
                    let ang = *start_rad + (*end_rad - *start_rad) * t;
                    let p3 = origin + (*axis_u * ang.cos() + *axis_v * ang.sin()) * *radius;
                    if let Some(sp) = project_to_screen(p3, vp, rect) {
                        projected.push(sp);
                    }
                }
                if projected.len() >= 2 {
                    let fg_w = if is_hot { 3.1 } else { 2.2 };
                    if is_full {
                        let back_col = Color32::from_rgba_unmultiplied(
                            fg.r(),
                            fg.g(),
                            fg.b(),
                            (68.0 * alpha_mul) as u8,
                        );
                        for w in projected.windows(2) {
                            let avg_d = 0.5 * (w[0].1 + w[1].1);
                            if avg_d <= orig_depth + 0.002 {
                                painter.line_segment([w[0].0, w[1].0], Stroke::new(fg_w + 1.8, halo));
                                painter.line_segment([w[0].0, w[1].0], Stroke::new(fg_w, fg));
                            } else {
                                painter.line_segment([w[0].0, w[1].0], Stroke::new(1.3, back_col));
                            }
                        }
                    } else {
                        let poly: Vec<Pos2> = projected.iter().map(|(p, _)| *p).collect();
                        painter.add(egui::Shape::line(poly.clone(), Stroke::new(fg_w + 2.0, halo)));
                        painter.add(egui::Shape::line(poly.clone(), Stroke::new(fg_w, fg)));
                        // Crisp rounded endcaps on quarter-arc tips
                        if let (Some(&first), Some(&last)) = (poly.first(), poly.last()) {
                            let cap_r = if is_hot { 2.8 } else { 2.1 };
                            painter.circle_filled(first, cap_r + 0.9, halo);
                            painter.circle_filled(first, cap_r, fg);
                            painter.circle_filled(last, cap_r + 0.9, halo);
                            painter.circle_filled(last, cap_r, fg);
                        }
                    }
                }
            }
            GizmoKind::TranslateAxis
            | GizmoKind::PushPullFace
            | GizmoKind::ExtrudeCurve
            | GizmoKind::HoleDepth => {
                let Some((p1, _)) = project_to_screen(tip, vp, rect) else {
                    continue;
                };
                let delta = p1 - p0;
                let slen = delta.length();
                if slen < 10.0 {
                    continue;
                }
                let dir = delta / slen;
                let perp = Vec2::new(-dir.y, dir.x);
                let is_feature_arrow = matches!(
                    h.kind,
                    GizmoKind::PushPullFace | GizmoKind::ExtrudeCurve | GizmoKind::HoleDepth
                );
                let start_off: f32 = if is_feature_arrow { 2.0 } else { 5.2 };
                let head_len: f32 = if is_hot { 12.5 } else { 10.8 };
                let half_w: f32 = if is_hot { 5.0 } else { 4.3 };
                let stem_start = p0 + dir * start_off.min(slen * 0.25);
                let base = p1 - dir * head_len.min(slen * 0.45);
                let notch = base + dir * 2.1;

                let stem_w = if is_hot { 3.2 } else { 2.4 };
                painter.line_segment([stem_start, notch], Stroke::new(stem_w + 2.0, halo));
                painter.line_segment([stem_start, notch], Stroke::new(stem_w, fg));

                // Anchor ring on surface/curve for tactile 3D feature arrows
                if is_feature_arrow {
                    painter.circle_filled(p0, 3.2, halo);
                    painter.circle_filled(p0, 2.2, fg);
                }

                // Modern tapered solid dart/chevron arrowhead
                painter.add(egui::Shape::convex_polygon(
                    vec![p1, base + perp * half_w, notch],
                    fg,
                    Stroke::new(0.8, halo),
                ));
                painter.add(egui::Shape::convex_polygon(
                    vec![p1, notch, base - perp * half_w],
                    fg,
                    Stroke::new(0.8, halo),
                ));
                // Subtle bright specular spine along leading half
                let spec = Color32::from_rgba_unmultiplied(255, 255, 255, if is_hot { 165 } else { 105 });
                painter.line_segment([p1, notch], Stroke::new(1.0, spec));

                // Show crisp compact label cleanly beyond tip when hovered/active or for feature handles
                if is_hot && matches!(h.kind, GizmoKind::TranslateAxis | GizmoKind::ExtrudeCurve | GizmoKind::HoleDepth) {
                    let lbl_pos = p1 + dir * 12.0;
                    painter.text(
                        lbl_pos + Vec2::new(0.8, 0.8),
                        Align2::CENTER_CENTER,
                        h.axis_name,
                        FontId::monospace(10.2),
                        halo,
                    );
                    painter.text(
                        lbl_pos,
                        Align2::CENTER_CENTER,
                        h.axis_name,
                        FontId::monospace(10.2),
                        fg,
                    );
                }
            }
            GizmoKind::ScaleAxis => {
                let Some((p1, _)) = project_to_screen(tip, vp, rect) else {
                    continue;
                };
                let delta = p1 - p0;
                let slen = delta.length();
                if slen < 10.0 {
                    continue;
                }
                let dir = delta / slen;
                let stem_start = p0 + dir * 9.5;
                let stem_end = p1 - dir * 4.5;
                let stem_w = if is_hot { 3.0 } else { 2.2 };
                if (stem_end - stem_start).dot(dir) > 1.0 {
                    painter.line_segment([stem_start, stem_end], Stroke::new(stem_w + 2.0, halo));
                    painter.line_segment([stem_start, stem_end], Stroke::new(stem_w, fg));
                }
                let box_sz = if is_hot { 8.8 } else { 7.4 };
                let r = Rect::from_center_size(p1, Vec2::splat(box_sz));
                painter.rect_filled(r.expand(1.1), CornerRadius::same(2), halo);
                painter.rect_filled(r, CornerRadius::same(2), fg);
                painter.rect_stroke(
                    r,
                    CornerRadius::same(2),
                    Stroke::new(0.9, Color32::from_rgba_unmultiplied(255, 255, 255, 130)),
                    egui::StrokeKind::Inside,
                );
            }
            GizmoKind::ScaleUniform { .. } => {
                let rad = if is_hot { 9.8 } else { 8.4 };
                painter.circle_stroke(p0, rad, Stroke::new(4.2, halo));
                painter.circle_filled(
                    p0,
                    rad - 1.0,
                    Color32::from_rgba_unmultiplied(fg.r(), fg.g(), fg.b(), if is_hot { 95 } else { 36 }),
                );
                painter.circle_stroke(p0, rad, Stroke::new(2.1, fg));
                painter.circle_filled(p0, 2.4, fg);
            }
            GizmoKind::EdgeBevel { .. } | GizmoKind::HoleDiameter => {
                let Some((p1, _)) = project_to_screen(tip, vp, rect) else {
                    continue;
                };
                let delta = p1 - p0;
                let slen = delta.length();
                if slen < 8.0 {
                    continue;
                }
                let dir = delta / slen;
                let stem_w = if is_hot { 2.9 } else { 2.2 };
                painter.line_segment([p0, p1 - dir * 5.0], Stroke::new(stem_w + 2.0, halo));
                painter.line_segment([p0, p1 - dir * 5.0], Stroke::new(stem_w, fg));
                // Sleek modern round bevel / diameter knob at tip
                let knob_r = if is_hot { 6.4 } else { 5.4 };
                painter.circle_filled(p1, knob_r + 1.2, halo);
                painter.circle_filled(p1, knob_r, fg);
                painter.circle_stroke(
                    p1,
                    knob_r - 1.6,
                    Stroke::new(1.1, Color32::from_rgba_unmultiplied(20, 24, 34, 180)),
                );
                // Small anchor dot on the edge / hole rim
                painter.circle_filled(p0, 3.0, halo);
                painter.circle_filled(p0, 2.1, fg);
            }
            GizmoKind::SectionPlane { center, u_axis, v_axis, half_u, half_v, .. } => {
                // Translucent 3D section cutaway frame rectangle
                let c0 = *center - *u_axis * *half_u - *v_axis * *half_v;
                let c1 = *center + *u_axis * *half_u - *v_axis * *half_v;
                let c2 = *center + *u_axis * *half_u + *v_axis * *half_v;
                let c3 = *center - *u_axis * *half_u + *v_axis * *half_v;
                if let (Some((s0, _)), Some((s1, _)), Some((s2, _)), Some((s3, _))) = (
                    project_to_screen(c0, vp, rect),
                    project_to_screen(c1, vp, rect),
                    project_to_screen(c2, vp, rect),
                    project_to_screen(c3, vp, rect),
                ) {
                    let fill_a = if is_hot { 34 } else { 18 };
                    let fill = Color32::from_rgba_unmultiplied(fg.r(), fg.g(), fg.b(), fill_a);
                    let border_col = Color32::from_rgba_unmultiplied(
                        fg.r(),
                        fg.g(),
                        fg.b(),
                        if is_hot { 225 } else { 145 },
                    );
                    painter.add(egui::Shape::convex_polygon(
                        vec![s0, s1, s2, s3],
                        fill,
                        Stroke::new(if is_hot { 2.0 } else { 1.35 }, border_col),
                    ));
                }
                // Glowing directional slider arrow on the section frame edge
                let Some((p1, _)) = project_to_screen(tip, vp, rect) else {
                    continue;
                };
                let delta = p1 - p0;
                let slen = delta.length();
                if slen < 10.0 {
                    continue;
                }
                let dir = delta / slen;
                let perp = Vec2::new(-dir.y, dir.x);
                let head_len: f32 = if is_hot { 13.5 } else { 11.5 };
                let half_w: f32 = if is_hot { 5.4 } else { 4.6 };
                let base = p1 - dir * head_len.min(slen * 0.45);
                let notch = base + dir * 2.2;
                let stem_w = if is_hot { 3.4 } else { 2.6 };
                painter.line_segment([p0, notch], Stroke::new(stem_w + 2.0, halo));
                painter.line_segment([p0, notch], Stroke::new(stem_w, fg));
                // Frame edge grip tab pill
                painter.circle_filled(p0, 4.4, halo);
                painter.circle_filled(p0, 3.2, fg);
                // Solid directional dart arrowhead
                painter.add(egui::Shape::convex_polygon(
                    vec![p1, base + perp * half_w, notch],
                    fg,
                    Stroke::new(0.8, halo),
                ));
                painter.add(egui::Shape::convex_polygon(
                    vec![p1, notch, base - perp * half_w],
                    fg,
                    Stroke::new(0.8, halo),
                ));
                let lbl_pos = p1 + dir * 13.0;
                painter.text(
                    lbl_pos + Vec2::new(0.8, 0.8),
                    Align2::CENTER_CENTER,
                    h.axis_name,
                    FontId::monospace(9.8),
                    halo,
                );
                painter.text(
                    lbl_pos,
                    Align2::CENTER_CENTER,
                    h.axis_name,
                    FontId::monospace(9.8),
                    fg,
                );
            }
        }
    }

    // Modern jewel-like Center Origin Hub for Translate / Universal / Rotate modes
    if let Some((hub_p, is_scale_mode)) = body_hub
        && !is_scale_mode
    {
        let hub_r = 4.5;
        let hub_alpha = if dragging_any { 0.45 } else { 1.0 };
        let hub_ring = match theme.mode {
            crate::theme::ThemeMode::Dark => Color32::from_rgb(236, 242, 250),
            crate::theme::ThemeMode::Light => Color32::from_rgb(36, 44, 58),
        }
        .gamma_multiply(hub_alpha);
        painter.circle_filled(hub_p, hub_r + 1.2, halo_col.gamma_multiply(hub_alpha));
        painter.circle_filled(hub_p, hub_r, theme.panel_bg.gamma_multiply(hub_alpha));
        painter.circle_stroke(hub_p, hub_r, Stroke::new(1.6, hub_ring));
    }
}

/// Paints live on-viewport 3D dimension callouts during Modals, Gizmo drags, Edge selection,
/// modern vector 3D gizmos, and active Marquee Box Selection.
pub fn paint_live_viewport_hud(
    app: &StudioApp,
    painter: &Painter,
    vp: &Mat4,
    rect: Rect,
    theme: &StudioTheme,
) {
    let unit = app.eng.unit;
    let u_scale = unit.factor();
    let u_lbl = unit.suffix();

    // 1. Modern Anti-Aliased Vector 3D Gizmo + Caliper Overlays + Active 3D Object Snap Glyph
    paint_modern_3d_gizmo(app, painter, vp, rect, theme);
    app.measure.paint_viewport_overlays(painter, vp, rect, unit, theme);
    if let Some(snap_pt) = app.active_snap_pt {
        paint_3d_snap_glyph(painter, vp, rect, snap_pt, theme);
    }

    // 2. Live Modal Dimension Callout right beside the active 3D pivot / edge / face!
    if let Some(m) = &app.modal {
        let callout: Option<(DVec3, String, Color32)> = match &m.kind {
            ModalKind::Move { pivot, vec, .. } => Some((
                *pivot + *vec,
                format!(
                    "Δ {:.2} {u_lbl}  ({:+.2}, {:+.2}, {:+.2})",
                    vec.length() * u_scale,
                    vec.x * u_scale,
                    vec.y * u_scale,
                    vec.z * u_scale
                ),
                theme.accent,
            )),
            ModalKind::MoveCv { pivot, vec, .. } => Some((
                *pivot + *vec,
                format!("CV Δ {:.2} {u_lbl}", vec.length() * u_scale),
                TEAL,
            )),
            ModalKind::Rotate { pivot, axis, deg, .. } => {
                Some((*pivot, format!("{} {:+.1}°", axis.label(), deg), GOLD))
            }
            ModalKind::Scale { pivot, axis, factor, .. } => {
                Some((*pivot, format!("{} {:.2}×", axis.label(), factor), theme.accent))
            }
            ModalKind::Bevel { body_id, edges, value, end_value, .. } => app
                .doc
                .bodies
                .iter()
                .find(|b| b.id == *body_id)
                .and_then(|b| {
                    edges
                        .first()
                        .and_then(|&ei| b.cache.edges_meta.iter().find(|e| e.edge_index == ei))
                        .map(|em| {
                            let lbl = if *value >= 0.0 {
                                if let Some(r1) = end_value
                                    && (r1.abs() - *value).abs() > 1e-4
                                {
                                    format!(
                                        "Var Fillet R {:.2}→{:.2} {u_lbl}",
                                        value * u_scale,
                                        r1.abs() * u_scale
                                    )
                                } else {
                                    format!("Fillet R {:.2} {u_lbl}", value * u_scale)
                                }
                            } else {
                                format!("Chamfer {:.2} {u_lbl}", value.abs() * u_scale)
                            };
                            ((em.start + em.end) * 0.5, lbl, GOLD)
                        })
                }),
            ModalKind::PushPull { body_id, face_index, normal, value } => app
                .doc
                .bodies
                .iter()
                .find(|b| b.id == *body_id)
                .and_then(|b| b.cache.faces_meta.iter().find(|f| f.face_index == *face_index))
                .map(|fm| {
                    (
                        fm.centroid + *normal * *value,
                        format!("Push/Pull {:+.2} {u_lbl}", value * u_scale),
                        ORANGE,
                    )
                }),
            ModalKind::Shell { body_id, face_indices, thickness } => app
                .doc
                .bodies
                .iter()
                .find(|b| b.id == *body_id)
                .and_then(|b| {
                    let fi = face_indices.first().copied().unwrap_or(0);
                    b.cache.faces_meta.iter().find(|f| f.face_index == fi)
                })
                .map(|fm| {
                    let lbl = if face_indices.len() > 1 {
                        format!("Shell ({} open) · t = {:.2} {u_lbl}", face_indices.len(), thickness * u_scale)
                    } else {
                        format!("Wall t = {:.2} {u_lbl}", thickness * u_scale)
                    };
                    (fm.centroid, lbl, ORANGE)
                }),
            ModalKind::Draft { body_id, face_index, pull_axis, angle_deg } => app
                .doc
                .bodies
                .iter()
                .find(|b| b.id == *body_id)
                .and_then(|b| b.cache.faces_meta.iter().find(|f| f.face_index == *face_index))
                .map(|fm| {
                    (
                        fm.centroid,
                        format!("Draft {:+.1}° (Pull {})", angle_deg, pull_axis.label()),
                        GOLD,
                    )
                }),
            ModalKind::ExtrudeCurve { body_id, depth, .. } => app
                .doc
                .bodies
                .iter()
                .find(|b| b.id == *body_id)
                .map(|b| {
                    (
                        (b.cache.aabb_min + b.cache.aabb_max) * 0.5 + DVec3::Z * *depth,
                        format!("Extrude {:.2} {u_lbl}", depth * u_scale),
                        ORANGE,
                    )
                }),
            ModalKind::Pipe { body_id, radius } => app
                .doc
                .bodies
                .iter()
                .find(|b| b.id == *body_id)
                .map(|b| {
                    (
                        (b.cache.aabb_min + b.cache.aabb_max) * 0.5,
                        format!("Pipe R {:.2} {u_lbl}", radius * u_scale),
                        TEAL,
                    )
                }),
            ModalKind::OffsetCurve { body_id, distance } => app
                .doc
                .bodies
                .iter()
                .find(|b| b.id == *body_id)
                .map(|b| {
                    (
                        (b.cache.aabb_min + b.cache.aabb_max) * 0.5,
                        format!("Offset {:+.2} {u_lbl}", distance * u_scale),
                        TEAL,
                    )
                }),
        };
        // Live tactile on-canvas 3D feature drag arrow while a 3D feature modal is active!
        paint_active_modal_3d_handle(app, painter, vp, rect, theme);
        if let Some((pt, txt, col)) = callout
            && let Some((sp, _)) = project_to_screen(pt, vp, rect)
        {
            paint_callout_pill(painter, sp + Vec2::new(0.0, -24.0), &txt, col, theme);
        }
    } else if let Some(gd) = &app.gizmo_drag {
        let snap_tag = gd
            .snap_hit
            .map(|s| format!(" [{}]", s.kind.short_tag()))
            .unwrap_or_default();
        let (pt, txt, col) = match &gd.handle.kind {
            GizmoKind::TranslateAxis => (
                gd.handle.origin + gd.delta_vec,
                format!(
                    "Move {} {:+.2} {u_lbl}{snap_tag}",
                    gd.handle.axis_name,
                    gd.value * u_scale
                ),
                GOLD,
            ),
            GizmoKind::TranslatePlane { .. } => (
                gd.handle.origin + gd.delta_vec,
                format!(
                    "Plane {} ({:+.2}, {:+.2}, {:+.2}) {u_lbl}{snap_tag}",
                    gd.handle.axis_name,
                    gd.delta_vec.x * u_scale,
                    gd.delta_vec.y * u_scale,
                    gd.delta_vec.z * u_scale
                ),
                TEAL,
            ),
            GizmoKind::RotateRing { .. } => (
                gd.handle.origin,
                format!("Rotate {} {:+.1}°", gd.handle.axis_name, gd.value),
                GOLD,
            ),
            GizmoKind::ScaleAxis => (
                gd.handle.tip,
                format!("Scale {} {:.2}×", gd.handle.axis_name, gd.value),
                theme.accent,
            ),
            GizmoKind::ScaleUniform { .. } => (
                gd.handle.origin,
                format!("Uniform Scale {:.2}×", gd.value),
                theme.accent,
            ),
            GizmoKind::PushPullFace => (
                gd.handle.origin + gd.handle.axis * gd.value,
                format!(
                    "Push/Pull Face #{} {:+.2} {u_lbl}",
                    gd.handle.face_index,
                    gd.value * u_scale
                ),
                ORANGE,
            ),
            GizmoKind::EdgeBevel { .. } => {
                let tag = if gd.value >= 0.0 { "Fillet R" } else { "Chamfer d" };
                (
                    gd.handle.origin + gd.handle.axis * gd.value.abs().max(0.25),
                    format!("{tag} {:.2} {u_lbl}", gd.value.abs() * u_scale),
                    GOLD,
                )
            }
            GizmoKind::ExtrudeCurve => (
                gd.handle.origin + gd.handle.axis * gd.value.max(0.15),
                format!("Extrude {:.2} {u_lbl}", gd.value.max(0.1) * u_scale),
                ORANGE,
            ),
            GizmoKind::HoleDepth => (
                gd.handle.origin + gd.handle.axis * gd.value.max(0.1),
                format!("Hole Depth {:.2} {u_lbl}", gd.value * u_scale),
                ORANGE,
            ),
            GizmoKind::HoleDiameter => (
                gd.handle.origin + gd.handle.axis * (gd.value * 0.5),
                format!("Hole Ø {:.2} {u_lbl}", gd.value * u_scale),
                GOLD,
            ),
            GizmoKind::SectionPlane { axis, .. } => {
                let ax = match axis {
                    1 => "X",
                    2 => "Y",
                    _ => "Z",
                };
                let pos_disp = f64::from(app.section_pos) * u_scale;
                let area_disp = app.live_section_area * u_scale * u_scale;
                let txt = if app.live_section_area > 1e-6 {
                    format!("Section {ax} = {pos_disp:.2} {u_lbl} · A = {area_disp:.2} {u_lbl}²")
                } else {
                    format!("Section {ax} = {pos_disp:.2} {u_lbl}")
                };
                (gd.handle.tip, txt, ORANGE)
            }
        };
        if let Some((sp, _)) = project_to_screen(pt, vp, rect) {
            paint_callout_pill(painter, sp + Vec2::new(0.0, -24.0), &txt, col, theme);
        }
    } else if let Some(hov_name) = app.hovered_gizmo_axis {
        let handles = app.active_gizmo_handles();
        if let Some(h) = handles.iter().find(|x| x.axis_name == hov_name) {
            let anchor = match &h.kind {
                GizmoKind::TranslatePlane { axis_u, axis_v, offset, size } => {
                    h.origin + (*axis_u + *axis_v) * (*offset + *size * 0.5)
                }
                GizmoKind::RotateRing { axis_u, axis_v, radius, start_rad, end_rad } => {
                    let mid = 0.5 * (*start_rad + *end_rad);
                    h.origin + (*axis_u * mid.cos() + *axis_v * mid.sin()) * *radius
                }
                GizmoKind::ScaleUniform { .. } => h.origin,
                _ => h.tip,
            };
            if let Some((sp, _)) = project_to_screen(anchor, vp, rect) {
                paint_callout_pill(
                    painter,
                    sp + Vec2::new(0.0, -20.0),
                    &h.hover_label(),
                    GOLD,
                    theme,
                );
            }
        }
    } else if let Some((bid, eidx)) = app.hover_edge
        && let Some(b) = app.doc.bodies.iter().find(|x| x.id == bid)
        && let Some(em) = b.cache.edges_meta.iter().find(|e| e.edge_index == eidx)
        && let Some((sp, _)) = project_to_screen((em.start + em.end) * 0.5, vp, rect)
    {
        let conv = if em.is_convex { "Convex" } else { "Concave" };
        let txt = format!(
            "Edge #{eidx} · L {:.2} {u_lbl} · {:.0}° {conv} · 2×Click Bevel",
            em.length * u_scale,
            em.dihedral_deg
        );
        paint_callout_pill(painter, sp + Vec2::new(0.0, -18.0), &txt, GOLD, theme);
    } else if let Some((bid, fidx)) = app.hover_face
        && let Some(b) = app.doc.bodies.iter().find(|x| x.id == bid)
        && let Some(fm) = b.cache.faces_meta.iter().find(|f| f.face_index == fidx)
        && let Some((sp, _)) = project_to_screen(fm.centroid, vp, rect)
    {
        let dir = dominant_axis_tag(fm.normal);
        let area = face_poly_area(&fm.poly_2d) * u_scale * u_scale;
        let txt = if area > 1e-4 {
            format!(
                "{} · Face #{fidx} ({dir}) · A {:.1} {u_lbl}² · 2×Click Push/Pull",
                b.name, area
            )
        } else {
            format!("{} · Face #{fidx} ({dir}) · 2×Click Push/Pull", b.name)
        };
        paint_callout_pill(painter, sp + Vec2::new(0.0, -18.0), &txt, ORANGE, theme);
    } else if let Some(pe) = &app.picked_edges
        && !pe.edge_indices.is_empty()
        && let Some(b) = app.doc.bodies.iter().find(|x| x.id == pe.body_id)
        && let Some(em) = b.cache.edges_meta.iter().find(|e| e.edge_index == pe.edge_indices[0])
    {
        let total_l: f64 = pe
            .edge_indices
            .iter()
            .filter_map(|&ei| b.cache.edges_meta.iter().find(|e| e.edge_index == ei))
            .map(|e| e.length)
            .sum();
        if let Some((sp, _)) = project_to_screen((em.start + em.end) * 0.5, vp, rect) {
            let txt = if pe.edge_indices.len() == 1 {
                format!("L {:.2} {u_lbl} · {:.0}° · Drag Handle or B", total_l * u_scale, em.dihedral_deg)
            } else {
                format!("{} edges · ΣL {:.2} {u_lbl} · Drag Handle or B", pe.edge_indices.len(), total_l * u_scale)
            };
            paint_callout_pill(painter, sp + Vec2::new(0.0, -18.0), &txt, GOLD, theme);
        }
    } else if let Some(bid) = app.hover_body_id
        && !app.selected_ids.contains(&bid)
        && let Some(b) = app.doc.bodies.iter().find(|x| x.id == bid)
        && b.visible
    {
        let top_c = DVec3::new(
            0.5 * (b.cache.aabb_min.x + b.cache.aabb_max.x),
            0.5 * (b.cache.aabb_min.y + b.cache.aabb_max.y),
            b.cache.aabb_max.z,
        );
        if let Some((sp, _)) = project_to_screen(top_c, vp, rect) {
            let txt = format!("{} · {}", b.name, b.kind.rep_info().pill);
            paint_callout_pill(painter, sp + Vec2::new(0.0, -16.0), &txt, TEAL, theme);
        }
    } else if app.selected_ids.len() == 1
        && app.picked_face.is_none()
        && app.picked_cv.is_none()
        && let Some(b) = app.doc.bodies.iter().find(|x| x.id == app.selected_ids[0])
        && b.visible
    {
        let dim = (b.cache.aabb_max - b.cache.aabb_min) * u_scale;
        let top_c = DVec3::new(
            0.5 * (b.cache.aabb_min.x + b.cache.aabb_max.x),
            0.5 * (b.cache.aabb_min.y + b.cache.aabb_max.y),
            b.cache.aabb_max.z,
        );
        if let Some((sp, _)) = project_to_screen(top_c, vp, rect) {
            // Keep the bounding-box dimension pill clear of the Z-axis gizmo arrow tip
            let mut pill_y = sp.y - 20.0;
            if let Some(zh) = app.active_gizmo_handles().iter().find(|h| h.axis_name == "Z" || h.axis_name == "Scale Z")
                && let Some((z_sp, _)) = project_to_screen(zh.tip, vp, rect)
                && (z_sp.x - sp.x).abs() < 64.0
            {
                pill_y = pill_y.min(z_sp.y - 24.0);
            }
            let txt = format!("{:.1} × {:.1} × {:.1} {u_lbl}", dim.x, dim.y, dim.z);
            paint_callout_pill(painter, Pos2::new(sp.x, pill_y), &txt, theme.accent, theme);
        }
    }

    // 3. Active Marquee Box Selection overlay (Blue Window = L->R, Green Crossing = R->L)
    if let Some((a, b)) = app.marquee_drag {
        let mrect = Rect::from_two_pos(a, b);
        let crossing = b.x < a.x;
        let col = if crossing { GREEN } else { ACCENT };
        let fill = Color32::from_rgba_unmultiplied(col.r(), col.g(), col.b(), 28);
        painter.rect_filled(mrect, CornerRadius::same(2), fill);
        if crossing {
            // Crisp dashed border for Crossing Select (Right -> Left)
            paint_dashed_rect(painter, mrect, Stroke::new(1.5, col));
        } else {
            painter.rect_stroke(
                mrect,
                CornerRadius::same(2),
                Stroke::new(1.5, col),
                egui::StrokeKind::Inside,
            );
        }
        let domain_tag = match app.select_mode {
            crate::app::SelectMode::Cv => "CVs",
            crate::app::SelectMode::Edge => "Edges",
            crate::app::SelectMode::Face => "Faces",
            crate::app::SelectMode::Body | crate::app::SelectMode::All => "Bodies",
        };
        let lbl = if crossing {
            format!("Crossing Select · {domain_tag}")
        } else {
            format!("Window Select · {domain_tag}")
        };
        painter.text(
            Pos2::new(mrect.left() + 6.0, mrect.top() - 9.0),
            Align2::LEFT_CENTER,
            lbl,
            FontId::monospace(9.4),
            col,
        );
    }
    let _ = RED;
}

fn paint_active_modal_3d_handle(
    app: &StudioApp,
    painter: &Painter,
    vp: &Mat4,
    rect: Rect,
    theme: &StudioTheme,
) {
    let Some(m) = &app.modal else {
        return;
    };
    let halo = match theme.mode {
        crate::theme::ThemeMode::Dark => Color32::from_rgba_unmultiplied(8, 12, 20, 210),
        crate::theme::ThemeMode::Light => Color32::from_rgba_unmultiplied(255, 255, 255, 220),
    };
    let draw_arrow = |p0_w: DVec3, p1_w: DVec3, col: Color32| {
        let (Some((p0, _)), Some((p1, _))) = (
            project_to_screen(p0_w, vp, rect),
            project_to_screen(p1_w, vp, rect),
        ) else {
            return;
        };
        let d = p1 - p0;
        let len = d.length();
        if len < 8.0 {
            return;
        }
        let dir = d / len;
        let perp = Vec2::new(-dir.y, dir.x);
        let base = p1 - dir * 12.0_f32.min(len * 0.45);
        let notch = base + dir * 2.2;
        painter.line_segment([p0, notch], Stroke::new(5.0, halo));
        painter.line_segment([p0, notch], Stroke::new(3.0, col));
        painter.circle_filled(p0, 3.6, halo);
        painter.circle_filled(p0, 2.5, col);
        painter.add(egui::Shape::convex_polygon(
            vec![p1, base + perp * 5.0, notch],
            col,
            Stroke::new(0.8, halo),
        ));
        painter.add(egui::Shape::convex_polygon(
            vec![p1, notch, base - perp * 5.0],
            col,
            Stroke::new(0.8, halo),
        ));
    };

    match &m.kind {
        ModalKind::PushPull { body_id, face_index, normal, value } => {
            if let Some(b) = app.doc.bodies.iter().find(|x| x.id == *body_id)
                && let Some(fm) = b.cache.faces_meta.iter().find(|f| f.face_index == *face_index)
            {
                let d = if value.abs() < 0.15 {
                    let s = if *value >= 0.0 { 1.0 } else { -1.0 };
                    s * app.cam.world_length_for_px(fm.centroid, 44.0, rect.height().max(240.0))
                } else {
                    *value
                };
                draw_arrow(fm.centroid, fm.centroid + *normal * d, ORANGE);
            }
        }
        ModalKind::ExtrudeCurve { body_id, depth, .. } => {
            if let Some(b) = app.doc.bodies.iter().find(|x| x.id == *body_id) {
                let c = (b.cache.aabb_min + b.cache.aabb_max) * 0.5;
                draw_arrow(c, c + DVec3::Z * depth.max(0.2), ORANGE);
            }
        }
        ModalKind::Shell { body_id, face_indices, thickness } => {
            if let Some(b) = app.doc.bodies.iter().find(|x| x.id == *body_id)
                && let Some(&fi) = face_indices.first()
                && let Some(fm) = b.cache.faces_meta.iter().find(|f| f.face_index == fi)
                && let Some(&[s0, s1]) = fm.boundary_segments.first()
            {
                let edge_mid = (s0 + s1) * 0.5;
                let inward = fm.centroid - edge_mid;
                if inward.length_squared() > 1e-10 {
                    let dir = inward.normalize();
                    let span = (*thickness).max(app.cam.world_length_for_px(edge_mid, 28.0, rect.height().max(240.0)));
                    draw_arrow(edge_mid, edge_mid + dir * span, TEAL);
                }
            }
        }
        ModalKind::Draft { body_id, face_index, angle_deg, .. } => {
            if let Some(b) = app.doc.bodies.iter().find(|x| x.id == *body_id)
                && let Some(fm) = b.cache.faces_meta.iter().find(|f| f.face_index == *face_index)
            {
                let rad = app.cam.world_length_for_px(fm.centroid, 42.0, rect.height().max(240.0));
                let sign = if *angle_deg >= 0.0 { 1.0 } else { -1.0 };
                draw_arrow(fm.centroid, fm.centroid + fm.normal * (rad * sign), GOLD);
            }
        }
        ModalKind::Bevel { body_id, edges, value, .. } => {
            if let Some(b) = app.doc.bodies.iter().find(|x| x.id == *body_id)
                && let Some(&ei) = edges.first()
                && let Some(em) = b.cache.edges_meta.iter().find(|e| e.edge_index == ei)
            {
                let mid = (em.start + em.end) * 0.5;
                let body_c = (b.cache.aabb_min + b.cache.aabb_max) * 0.5;
                let ed_raw = em.end - em.start;
                let ed = if ed_raw.length_squared() > 1e-12 { ed_raw.normalize() } else { DVec3::ZERO };
                let rad_raw = mid - body_c;
                let out_raw = rad_raw - ed * rad_raw.dot(ed);
                let out = if out_raw.length_squared() > 1e-12 { out_raw.normalize() } else { DVec3::ZERO };
                let len = value.abs().max(app.cam.world_length_for_px(mid, 34.0, rect.height().max(240.0)));
                let col = if *value >= 0.0 { TEAL } else { GOLD };
                if out.length_squared() > 0.5 {
                    draw_arrow(mid, mid + out * len, col);
                }
            }
        }
        _ => {}
    }
}

fn paint_dashed_rect(painter: &Painter, r: Rect, stroke: Stroke) {
    let edges = [
        (r.left_top(), r.right_top()),
        (r.right_top(), r.right_bottom()),
        (r.right_bottom(), r.left_bottom()),
        (r.left_bottom(), r.left_top()),
    ];
    for (p0, p1) in edges {
        let len = p0.distance(p1);
        if len < 1.0 {
            continue;
        }
        let dir = (p1 - p0) / len;
        let mut t = 0.0_f32;
        while t < len {
            let t_end = (t + 6.0).min(len);
            painter.line_segment([p0 + dir * t, p0 + dir * t_end], stroke);
            t += 10.0;
        }
    }
}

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
        if !b.visible || b.locked {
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
        if !b.visible || b.locked || b.cache.edges_meta.is_empty() {
            continue;
        }
        let mut matched: Vec<usize> = Vec::new();
        let mut depth_sum = 0.0_f32;
        for em in &b.cache.edges_meta {
            let (Some((pa, da)), Some((pb, db))) = (
                project_to_screen(em.start, vp, rect),
                project_to_screen(em.end, vp, rect),
            ) else {
                continue;
            };
            let hit = if crossing {
                seg_intersects_rect_2d(pa, pb, mrect)
            } else {
                mrect.contains(pa) && mrect.contains(pb)
            };
            if hit {
                matched.push(em.edge_index);
                depth_sum += 0.5 * (da + db);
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
    candidates.sort_by(|a, b| {
        b.1.len()
            .cmp(&a.1.len())
            .then_with(|| a.2.total_cmp(&b.2))
    });
    let (bid, edges, _) = candidates.remove(0);
    Some((bid, edges))
}

/// Evaluates Window (`L -> R`: full boundary enclosed) or Crossing (`R -> L`: centroid or boundary touches box)
/// 3D Marquee Box Selection over planar B-Rep faces (`SelectMode::Face`).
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
        if !b.visible || b.locked || b.cache.faces_meta.is_empty() {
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
                        match (project_to_screen(s0, vp, rect), project_to_screen(s1, vp, rect)) {
                            (Some((pa, _)), Some((pb, _))) => seg_intersects_rect_2d(pa, pb, mrect),
                            _ => false,
                        }
                    })
            } else {
                let mut all_in = mrect.contains(pc);
                if all_in {
                    for &[s0, s1] in &fm.boundary_segments {
                        match (project_to_screen(s0, vp, rect), project_to_screen(s1, vp, rect)) {
                            (Some((pa, _)), Some((pb, _))) if mrect.contains(pa) && mrect.contains(pb) => {}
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
    candidates.sort_by(|a, b| {
        b.1.len()
            .cmp(&a.1.len())
            .then_with(|| a.2.total_cmp(&b.2))
    });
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
    for b in &doc.bodies {
        if !b.visible || b.locked || b.cache.cv_points.is_empty() {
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
    candidates.sort_by(|a, b| {
        b.1.len()
            .cmp(&a.1.len())
            .then_with(|| a.2.total_cmp(&b.2))
    });
    let (bid, cvs, _) = candidates.remove(0);
    Some((bid, cvs))
}
