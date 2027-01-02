//! Snapping to points of objects and to the grid.

use eframe::egui::{
    self, Align2, Color32, CornerRadius, FontId, Painter, Pos2, Rect, Stroke, Vec2,
};
use kernel_math::DVec3;

use crate::app::workbench::LengthUnit;
use crate::document::state::StudioDoc;
use crate::ui::theme::font;
use crate::ui::theme::{ACCENT, GOLD, GREEN, ORANGE, StudioTheme, TEAL};
use crate::view::camera::{Camera, project_to_screen};
use crate::view::matrix::Mat4;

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
            return if fine {
                (raw * 100.0).round() * 0.01
            } else {
                raw
            };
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
            return if fine {
                (raw_deg * 2.0).round() * 0.5
            } else {
                raw_deg
            };
        }
        let step = if fine {
            1.0
        } else {
            self.angle_step_deg.max(1.0)
        };
        (raw_deg / step).round() * step
    }

    pub fn quantize_scale(&self, raw: f64, fine: bool) -> f64 {
        if !self.enabled {
            return raw.clamp(0.1, 10.0);
        }
        let step = if fine {
            0.01
        } else {
            self.scale_step.max(0.01)
        };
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
    let mut best_vtx: Option<(f32, f32, DVec3)> = None; // distance in pixels, depth, position
    let mut best_mid: Option<(f32, f32, DVec3)> = None;
    let mut best_fc: Option<(f32, f32, DVec3)> = None;

    for b in &doc.bodies {
        if !doc.shown(b) {
            continue;
        }
        // 1. Vertices / CVs / Sharp edge endpoints
        for &pt in &b.cache.cv_points {
            if let Some((sp, z)) = project_to_screen(pt, vp, rect) {
                let d = sp.distance(screen_pos);
                if d <= 12.0
                    && best_vtx.is_none_or(|cur| {
                        d < cur.0 - 1.5 || ((d - cur.0).abs() <= 1.5 && z < cur.1)
                    })
                {
                    best_vtx = Some((d, z, pt));
                }
            }
        }
        for em in &b.cache.edges_meta {
            for pt in [em.start(), em.end()] {
                if let Some((sp, z)) = project_to_screen(pt, vp, rect) {
                    let d = sp.distance(screen_pos);
                    if d <= 12.0
                        && best_vtx.is_none_or(|cur| {
                            d < cur.0 - 1.5 || ((d - cur.0).abs() <= 1.5 && z < cur.1)
                        })
                    {
                        best_vtx = Some((d, z, pt));
                    }
                }
            }
            let mid = em.middle();
            if let Some((sp, z)) = project_to_screen(mid, vp, rect) {
                let d = sp.distance(screen_pos);
                if d <= 11.0
                    && best_mid.is_none_or(|cur| {
                        d < cur.0 - 1.5 || ((d - cur.0).abs() <= 1.5 && z < cur.1)
                    })
                {
                    best_mid = Some((d, z, mid));
                }
            }
        }
        for fm in &b.cache.faces_meta {
            if let Some((sp, z)) = project_to_screen(fm.centroid, vp, rect) {
                let d = sp.distance(screen_pos);
                if d <= 12.0
                    && best_fc.is_none_or(|cur| {
                        d < cur.0 - 1.5 || ((d - cur.0).abs() <= 1.5 && z < cur.1)
                    })
                {
                    best_fc = Some((d, z, fm.centroid));
                }
            }
        }
    }

    if let Some((_, _, pos)) = best_vtx {
        return Some(MeasurePoint {
            pos,
            kind: MeasureSnapKind::Vertex,
        });
    }
    if let Some((_, _, pos)) = best_mid {
        return Some(MeasurePoint {
            pos,
            kind: MeasureSnapKind::EdgeMidpoint,
        });
    }
    if let Some((_, _, pos)) = best_fc {
        return Some(MeasurePoint {
            pos,
            kind: MeasureSnapKind::FaceCenter,
        });
    }

    // 2. Exact triangle ray hit on visible surfaces
    let (ro, rd) = cam.ray(rect, screen_pos);
    let mut best_hit: Option<f64> = None;
    for b in &doc.bodies {
        if !doc.shown(b) || b.cache.triangles.is_empty() {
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
                && best_hit.is_none_or(|cur| t < cur)
            {
                best_hit = Some(t);
            }
        }
    }
    if let Some(t) = best_hit {
        return Some(MeasurePoint {
            pos: ro + rd * t,
            kind: MeasureSnapKind::Surface,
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
    let mut best_vtx: Option<(f32, f32, DVec3)> = None;
    let mut best_mid: Option<(f32, f32, DVec3)> = None;
    let mut best_fc: Option<(f32, f32, DVec3)> = None;

    for b in &doc.bodies {
        if !doc.shown(b) || exclude_body_id == Some(b.id) {
            continue;
        }
        if settings.snap_vertex {
            for &pt in &b.cache.cv_points {
                if let Some((sp, z)) = project_to_screen(pt, vp, rect) {
                    let d = sp.distance(screen_pos);
                    if d <= 14.0
                        && best_vtx.is_none_or(|cur| {
                            d < cur.0 - 1.5 || ((d - cur.0).abs() <= 1.5 && z < cur.1)
                        })
                    {
                        best_vtx = Some((d, z, pt));
                    }
                }
            }
            for em in &b.cache.edges_meta {
                for pt in [em.start(), em.end()] {
                    if let Some((sp, z)) = project_to_screen(pt, vp, rect) {
                        let d = sp.distance(screen_pos);
                        if d <= 14.0
                            && best_vtx.is_none_or(|cur| {
                                d < cur.0 - 1.5 || ((d - cur.0).abs() <= 1.5 && z < cur.1)
                            })
                        {
                            best_vtx = Some((d, z, pt));
                        }
                    }
                }
            }
        }
        if settings.snap_midpoint {
            for em in &b.cache.edges_meta {
                let mid = em.middle();
                if let Some((sp, z)) = project_to_screen(mid, vp, rect) {
                    let d = sp.distance(screen_pos);
                    if d <= 13.0
                        && best_mid.is_none_or(|cur| {
                            d < cur.0 - 1.5 || ((d - cur.0).abs() <= 1.5 && z < cur.1)
                        })
                    {
                        best_mid = Some((d, z, mid));
                    }
                }
            }
        }
        if settings.snap_center {
            for fm in &b.cache.faces_meta {
                if let Some((sp, z)) = project_to_screen(fm.centroid, vp, rect) {
                    let d = sp.distance(screen_pos);
                    if d <= 13.0
                        && best_fc.is_none_or(|cur| {
                            d < cur.0 - 1.5 || ((d - cur.0).abs() <= 1.5 && z < cur.1)
                        })
                    {
                        best_fc = Some((d, z, fm.centroid));
                    }
                }
            }
        }
    }

    if let Some((_, _, pos)) = best_vtx {
        return Some(MeasurePoint {
            pos,
            kind: MeasureSnapKind::Vertex,
        });
    }
    if let Some((_, _, pos)) = best_mid {
        return Some(MeasurePoint {
            pos,
            kind: MeasureSnapKind::EdgeMidpoint,
        });
    }
    if let Some((_, _, pos)) = best_fc {
        return Some(MeasurePoint {
            pos,
            kind: MeasureSnapKind::FaceCenter,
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
            painter.line_segment(
                [sp - Vec2::new(4.0, 0.0), sp + Vec2::new(4.0, 0.0)],
                Stroke::new(1.2, col),
            );
            painter.line_segment(
                [sp - Vec2::new(0.0, 4.0), sp + Vec2::new(0.0, 4.0)],
                Stroke::new(1.2, col),
            );
        }
        MeasureSnapKind::Surface | MeasureSnapKind::Grid => {
            painter.line_segment([sp - Vec2::new(6.0, 0.0), sp + Vec2::new(6.0, 0.0)], stroke);
            painter.line_segment([sp - Vec2::new(0.0, 6.0), sp + Vec2::new(0.0, 6.0)], stroke);
            painter.circle_filled(sp, 2.0, col);
        }
    }
    let tag_r = Rect::from_center_size(sp + Vec2::new(22.0, -14.0), Vec2::new(32.0, 15.0));
    painter.rect_filled(tag_r, CornerRadius::same(3), theme.panel_bg);
    painter.rect_stroke(
        tag_r,
        CornerRadius::same(3),
        Stroke::new(1.0, col),
        egui::StrokeKind::Inside,
    );
    painter.text(
        tag_r.center(),
        Align2::CENTER_CENTER,
        pt.kind.short_tag(),
        FontId::monospace(font::SMALL),
        theme.readable_accent(col),
    );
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
