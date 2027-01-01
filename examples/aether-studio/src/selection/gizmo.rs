//! The handles at the selection.

use eframe::egui::{Pos2, Vec2};
use kernel_math::DVec3;

use crate::app::state::StudioApp;
use crate::objects::kind::BodyKind;
use crate::selection::gizmo_pick::{GizmoHandle, GizmoKind, GizmoMode};
use crate::selection::modal::{ModalAxis, ModalKind};
use crate::selection::state::SelectMode;
use crate::view::snap::MeasurePoint;

#[derive(Debug, Clone)]
pub struct GizmoDrag {
    pub handle: GizmoHandle,
    pub start_pos: Pos2,
    pub screen_axis: Vec2,
    pub start_angle_rad: f64,
    pub start_value: f64,
    pub value: f64,
    pub delta_vec: DVec3,
    pub snap_hit: Option<MeasurePoint>,
}

impl StudioApp {
    pub fn active_gizmo_handles(&self) -> Vec<GizmoHandle> {
        if self.live_tool().is_some() {
            return Vec::new();
        }
        let mut handles = self.active_selection_gizmo_handles();
        if let Some((center, normal, u_ax, v_ax, half_u, half_v)) = self.section_plane_frame() {
            let vp_h = self.last_viewport_rect.height().max(240.0);
            let dir = normal * if self.section_sign >= 0.0 { 1.0 } else { -1.0 };
            let anchor = center + u_ax * half_u;
            let arrow_len = self.cam.world_length_for_px(anchor, 52.0, vp_h);
            let axis_name = match self.section_axis {
                1 => "Sec X",
                2 => "Sec Y",
                _ => "Sec Z",
            };
            handles.push(GizmoHandle {
                kind: GizmoKind::SectionPlane {
                    axis: self.section_axis,
                    center,
                    u_axis: u_ax,
                    v_axis: v_ax,
                    half_u,
                    half_v,
                },
                body_id: 0,
                axis_name,
                origin: anchor,
                axis: dir,
                tip: anchor + dir * arrow_len,
                color: [1.0, 0.56, 0.16, 1.0],
            });
        }
        handles
    }

    fn active_selection_gizmo_handles(&self) -> Vec<GizmoHandle> {
        let vp_h = self.last_viewport_rect.height().max(240.0);

        // Single object selected: gizmo of constant size on the screen (~56 px arm)
        if self.gizmo_mode != GizmoMode::Off
            && matches!(self.select_mode, SelectMode::Body | SelectMode::All)
            && self.selected_ids.len() == 1
            && self.picked_edges.is_none()
            && self.picked_face.is_none()
            && let Some(b) = self
                .doc
                .bodies
                .iter()
                .find(|x| x.id == self.selected_ids[0])
            && b.visible
            && !b.locked
        {
            let c = (b.cache.aabb_min + b.cache.aabb_max) * 0.5;
            let len = self.cam.world_length_for_px(c, 56.0, vp_h);
            let mut out = Vec::with_capacity(9);
            let col_x = [0.96, 0.29, 0.34, 1.0];
            let col_y = [0.16, 0.83, 0.45, 1.0];
            let col_z = [0.22, 0.55, 1.00, 1.0];

            if matches!(self.gizmo_mode, GizmoMode::Universal | GizmoMode::Translate) {
                for (name, axis, color) in [
                    ("X", DVec3::X, col_x),
                    ("Y", DVec3::Y, col_y),
                    ("Z", DVec3::Z, col_z),
                ] {
                    out.push(GizmoHandle {
                        kind: GizmoKind::TranslateAxis,
                        body_id: b.id,
                        axis_name: name,
                        origin: c,
                        axis,
                        tip: c + axis * len,
                        color,
                    });
                }
                // Sleek compact translucent planar move tiles tucked tightly near origin
                let p_off = len * 0.24;
                let p_sz = len * 0.19;
                for (name, normal, u, v, color) in [
                    ("XY", DVec3::Z, DVec3::X, DVec3::Y, col_z),
                    ("YZ", DVec3::X, DVec3::Y, DVec3::Z, col_x),
                    ("XZ", DVec3::Y, DVec3::X, DVec3::Z, col_y),
                ] {
                    out.push(GizmoHandle {
                        kind: GizmoKind::TranslatePlane {
                            axis_u: u,
                            axis_v: v,
                            offset: p_off,
                            size: p_sz,
                        },
                        body_id: b.id,
                        axis_name: name,
                        origin: c,
                        axis: normal,
                        tip: c + (u + v) * (p_off + p_sz * 0.5),
                        color,
                    });
                }
            }

            if matches!(self.gizmo_mode, GizmoMode::Universal | GizmoMode::Rotate) {
                let is_full = self.gizmo_mode == GizmoMode::Rotate;
                let r = if is_full { len * 0.86 } else { len * 0.64 };
                let (start_rad, end_rad) = if is_full {
                    (0.0, std::f64::consts::TAU)
                } else {
                    (0.28, std::f64::consts::FRAC_PI_2 - 0.28)
                };
                for (name, axis, u, v, color) in [
                    ("Rot X", DVec3::X, DVec3::Y, DVec3::Z, col_x),
                    ("Rot Y", DVec3::Y, DVec3::Z, DVec3::X, col_y),
                    ("Rot Z", DVec3::Z, DVec3::X, DVec3::Y, col_z),
                ] {
                    out.push(GizmoHandle {
                        kind: GizmoKind::RotateRing {
                            axis_u: u,
                            axis_v: v,
                            radius: r,
                            start_rad,
                            end_rad,
                        },
                        body_id: b.id,
                        axis_name: name,
                        origin: c,
                        axis,
                        tip: c + u * r,
                        color,
                    });
                }
            }

            if self.gizmo_mode == GizmoMode::Scale {
                let s_len = len * 0.92;
                for (name, axis, color) in [
                    ("Scale X", DVec3::X, col_x),
                    ("Scale Y", DVec3::Y, col_y),
                    ("Scale Z", DVec3::Z, col_z),
                ] {
                    out.push(GizmoHandle {
                        kind: GizmoKind::ScaleAxis,
                        body_id: b.id,
                        axis_name: name,
                        origin: c,
                        axis,
                        tip: c + axis * s_len,
                        color,
                    });
                }
                out.push(GizmoHandle {
                    kind: GizmoKind::ScaleUniform { radius: len * 0.16 },
                    body_id: b.id,
                    axis_name: "Scale XYZ",
                    origin: c,
                    axis: DVec3::Z,
                    tip: c,
                    color: [0.97, 0.78, 0.19, 1.0],
                });
            }

            // On a selected 3D Curve, also expose an intuitive orange Extrude drag arrow on the curve rim!
            if matches!(b.kind, BodyKind::Curve3D { .. }) {
                let anchor = b
                    .cache
                    .edge_lines
                    .first()
                    .map(|[a, _]| *a)
                    .unwrap_or_else(|| c + DVec3::new(len * 0.55, 0.0, 0.0));
                let ext_len = self.cam.world_length_for_px(anchor, 46.0, vp_h);
                out.push(GizmoHandle {
                    kind: GizmoKind::ExtrudeCurve,
                    body_id: b.id,
                    axis_name: "Extrude",
                    origin: anchor,
                    axis: DVec3::Z,
                    tip: anchor + DVec3::Z * ext_len,
                    color: [1.0, 0.54, 0.17, 1.0],
                });
            }
            return out;
        }
        Vec::new()
    }

    /// Launches a live precision Modal pre-locked to a clicked 3D gizmo handle so users
    /// can either drag freehand OR single-click any gizmo handle to type an exact value.
    pub fn start_modal_from_gizmo_handle(&mut self, gh: &GizmoHandle) {
        match &gh.kind {
            GizmoKind::TranslateAxis => {
                self.start_modal_move();
                if let Some(m) = &mut self.modal {
                    m.focus_num = true;
                    if let ModalKind::Move { axis, .. } = &mut m.kind {
                        *axis = match gh.axis_name {
                            "X" => ModalAxis::X,
                            "Y" => ModalAxis::Y,
                            "Z" => ModalAxis::Z,
                            _ => ModalAxis::Free,
                        };
                    }
                }
            }
            GizmoKind::TranslatePlane { .. } => {
                self.start_modal_move();
                if let Some(m) = &mut self.modal {
                    m.focus_num = true;
                    if let ModalKind::Move { axis, .. } = &mut m.kind {
                        *axis = match gh.axis_name {
                            "XY" => ModalAxis::Xy,
                            "YZ" => ModalAxis::Yz,
                            "XZ" => ModalAxis::Xz,
                            _ => ModalAxis::Free,
                        };
                    }
                }
            }
            GizmoKind::RotateRing { .. } => {
                self.start_modal_rotate();
                if let Some(m) = &mut self.modal {
                    m.focus_num = true;
                    if let ModalKind::Rotate { axis, .. } = &mut m.kind {
                        *axis = match gh.axis_name {
                            "Rot X" => ModalAxis::X,
                            "Rot Y" => ModalAxis::Y,
                            _ => ModalAxis::Z,
                        };
                    }
                }
            }
            GizmoKind::ScaleAxis | GizmoKind::ScaleUniform { .. } => {
                self.start_modal_scale();
                if let Some(m) = &mut self.modal {
                    m.focus_num = true;
                    if let ModalKind::Scale { axis, .. } = &mut m.kind {
                        *axis = match gh.axis_name {
                            "Scale X" => ModalAxis::X,
                            "Scale Y" => ModalAxis::Y,
                            "Scale Z" => ModalAxis::Z,
                            _ => ModalAxis::Xyz,
                        };
                    }
                }
            }
            GizmoKind::ExtrudeCurve => {
                self.start_modal_extrude_curve(gh.body_id);
                if let Some(m) = &mut self.modal {
                    m.focus_num = true;
                }
            }
            GizmoKind::SectionPlane { axis, .. } => {
                self.section_sign *= -1.0;
                let ax = match axis {
                    1 => "X",
                    2 => "Y",
                    _ => "Z",
                };
                self.set_toast(format!("Flipped Section {ax} cutaway direction"), false);
            }
        }
    }
}
