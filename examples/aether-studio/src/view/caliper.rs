//! Measuring between two points in the view.

use eframe::egui::{
    self, Align2, Color32, CornerRadius, FontId, Painter, Pos2, Rect, Stroke, Vec2,
};
use kernel_math::DVec3;

use crate::app::workbench::LengthUnit;
use crate::render::uploads::{DynamicLineBatch, DynamicPointBatch};
use crate::ui::theme::font;
use crate::ui::theme::{GOLD, StudioTheme, TEAL};
use crate::view::camera::project_to_screen;
use crate::view::matrix::{MAT4_IDENTITY, Mat4};
use crate::view::snap::MeasurePoint;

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
        FontId::monospace(font::SMALL),
        theme.text,
    );
}
