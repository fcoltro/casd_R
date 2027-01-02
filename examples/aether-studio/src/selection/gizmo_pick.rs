//! The kinds of handles at the selection, and which one is under the pointer.

use eframe::egui::{Pos2, Rect};
use kernel_math::DVec3;

use crate::selection::pick::dist_point_to_seg_2d;
use crate::view::camera::project_to_screen;
use crate::view::matrix::Mat4;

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
    /// No gizmo.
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
            Self::Rotate => "Rotate",
            Self::Scale => "Scale",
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
    TranslatePlane {
        axis_u: DVec3,
        axis_v: DVec3,
        offset: f64,
        size: f64,
    },
    /// 3D circular rotation arc/ring around `handle.axis` in plane `(axis_u, axis_v)`.
    /// Universal mode uses a sleek 90° quarter-arc (`start_rad..end_rad`); dedicated Rotate mode uses `0..TAU`.
    RotateRing {
        axis_u: DVec3,
        axis_v: DVec3,
        radius: f64,
        start_rad: f64,
        end_rad: f64,
    },
    /// Single-axis scale handle along `handle.axis`.
    ScaleAxis,
    /// Uniform 3D center scale diamond.
    ScaleUniform { radius: f64 },
    /// The arrow that extrudes a curve.
    ExtrudeCurve,
    /// Interactive draggable 3D Section Cutaway Plane frame & directional slider arrow.
    SectionPlane {
        axis: i32,
        center: DVec3,
        u_axis: DVec3,
        v_axis: DVec3,
        half_u: f64,
        half_v: f64,
    },
}

/// Interactive 3D gizmo handle in world space.
#[derive(Debug, Clone)]
pub struct GizmoHandle {
    pub kind: GizmoKind,
    pub body_id: u64,
    pub axis_name: &'static str,
    pub origin: DVec3,
    pub axis: DVec3,
    pub tip: DVec3,
    pub color: [f32; 4],
}

pub fn pick_gizmo(
    handles: &[GizmoHandle],
    vp: &Mat4,
    rect: Rect,
    pos: Pos2,
) -> Option<GizmoHandle> {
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
            GizmoKind::TranslatePlane {
                axis_u,
                axis_v,
                offset,
                size,
            } => {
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
                    // Skip severely foreshortened / edge-on planar tiles
                    let area2 =
                        ((s1.x - s0.x) * (s3.y - s0.y) - (s1.y - s0.y) * (s3.x - s0.x)).abs();
                    if area2 < 24.0 {
                        None
                    } else {
                        let edge_d = dist_point_to_seg_2d(pos, s0, s1, 0.0, 1.0)
                            .min(dist_point_to_seg_2d(pos, s1, s2, 0.0, 1.0))
                            .min(dist_point_to_seg_2d(pos, s2, s3, 0.0, 1.0))
                            .min(dist_point_to_seg_2d(pos, s3, s0, 0.0, 1.0));
                        let center_d = (pos - sc).length();
                        let min_x = s0.x.min(s1.x).min(s2.x).min(s3.x) - 2.5;
                        let max_x = s0.x.max(s1.x).max(s2.x).max(s3.x) + 2.5;
                        let min_y = s0.y.min(s1.y).min(s2.y).min(s3.y) - 2.5;
                        let max_y = s0.y.max(s1.y).max(s2.y).max(s3.y) + 2.5;
                        let in_box =
                            pos.x >= min_x && pos.x <= max_x && pos.y >= min_y && pos.y <= max_y;
                        let d = center_d.min(edge_d);
                        if (in_box && center_d <= 14.0) || edge_d <= 7.0 {
                            Some(d - 2.5)
                        } else {
                            None
                        }
                    }
                } else {
                    None
                }
            }
            GizmoKind::RotateRing {
                axis_u,
                axis_v,
                radius,
                start_rad,
                end_rad,
            } => {
                let span = (*end_rad - *start_rad).abs();
                let segs = ((span / std::f64::consts::TAU * 40.0).ceil() as usize).clamp(12, 40);
                let mut min_d = f32::INFINITY;
                let mut prev: Option<Pos2> = None;
                for k in 0..=segs {
                    let t = (k as f64) / (segs as f64);
                    let ang = *start_rad + (*end_rad - *start_rad) * t;
                    let p3 = h.origin + (*axis_u * ang.cos() + *axis_v * ang.sin()) * *radius;
                    let cur = project_to_screen(p3, vp, rect).map(|(p, _)| p);
                    if let (Some(pa), Some(pb)) = (prev, cur) {
                        min_d = min_d.min(dist_point_to_seg_2d(pos, pa, pb, 0.0, 1.0));
                    }
                    prev = cur;
                }
                (min_d <= 10.0).then_some(min_d + 0.5)
            }
            GizmoKind::TranslateAxis
            | GizmoKind::ScaleAxis
            | GizmoKind::ExtrudeCurve
            | GizmoKind::SectionPlane { .. } => {
                if let (Some((pa, _)), Some((pb, _))) = (
                    project_to_screen(h.origin, vp, rect),
                    project_to_screen(h.tip, vp, rect),
                ) {
                    // Ignore axes pointing almost straight at the camera
                    if (pb - pa).length() < 9.0 {
                        None
                    } else {
                        let d = dist_point_to_seg_2d(pos, pa, pb, 0.14, 1.12);
                        (d <= 12.0).then_some(d)
                    }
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
