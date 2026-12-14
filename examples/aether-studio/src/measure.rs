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

/// Paints live on-viewport 3D dimension callouts during Modals, Gizmo drags, Edge selection,
/// and active Marquee Box Selection.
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

    // 1. Caliper / Measure tool overlays + Active 3D Object Snap Glyph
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
            ModalKind::Bevel { body_id, edges, value, .. } => app
                .doc
                .bodies
                .iter()
                .find(|b| b.id == *body_id)
                .and_then(|b| {
                    edges
                        .first()
                        .and_then(|&ei| b.cache.edges_meta.iter().find(|e| e.edge_index == ei))
                        .map(|em| {
                            let tag = if *value >= 0.0 { "Fillet R" } else { "Chamfer" };
                            (
                                (em.start + em.end) * 0.5,
                                format!("{tag} {:.2} {u_lbl}", value.abs() * u_scale),
                                GOLD,
                            )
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
            ModalKind::Shell { body_id, face_index, thickness } => app
                .doc
                .bodies
                .iter()
                .find(|b| b.id == *body_id)
                .and_then(|b| b.cache.faces_meta.iter().find(|f| f.face_index == *face_index))
                .map(|fm| (fm.centroid, format!("Wall t = {:.2} {u_lbl}", thickness * u_scale), ORANGE)),
            ModalKind::ExtrudeCurve { body_id, depth, .. } => app
                .doc
                .bodies
                .iter()
                .find(|b| b.id == *body_id)
                .map(|b| {
                    (
                        (b.cache.aabb_min + b.cache.aabb_max) * 0.5,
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
                GizmoKind::RotateRing { axis_u, radius, .. } => h.origin + *axis_u * *radius,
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
            let txt = format!("{:.1} × {:.1} × {:.1} {u_lbl}", dim.x, dim.y, dim.z);
            paint_callout_pill(painter, sp + Vec2::new(0.0, -18.0), &txt, theme.accent, theme);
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
        let lbl = if crossing { "Crossing Select" } else { "Window Select" };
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
