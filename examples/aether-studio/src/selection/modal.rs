//! Moving, turning, scaling and the other changes that follow the pointer.

use eframe::egui::Pos2;
use kernel_math::DVec3;

use crate::app::state::StudioApp;
use crate::view::snap::snap_3d_object_point;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ModalAxis {
    Free,
    X,
    Y,
    Z,
    Xy,
    Xz,
    Yz,
    Xyz,
}

#[derive(Debug, Clone)]
pub enum ModalKind {
    Move {
        ids: Vec<u64>,
        pivot: DVec3,
        axis: ModalAxis,
        vec: DVec3,
        value: f64,
    },
    MoveCv {
        body_id: u64,
        cv_index: usize,
        extra_indices: Vec<usize>,
        pivot: DVec3,
        axis: ModalAxis,
        vec: DVec3,
        value: f64,
    },
    Rotate {
        ids: Vec<u64>,
        pivot: DVec3,
        axis: ModalAxis,
        deg: f64,
    },
    Scale {
        ids: Vec<u64>,
        pivot: DVec3,
        axis: ModalAxis,
        factor: f64,
    },
    ExtrudeCurve {
        body_id: u64,
        depth: f64,
        draft_deg: f64,
        both: bool,
        ends: bool,
    },
    Pipe {
        body_id: u64,
        radius: f64,
        ends: bool,
    },
    OffsetCurve {
        body_id: u64,
        distance: f64,
    },
}

#[derive(Debug, Clone)]
pub struct ModalOp {
    pub kind: ModalKind,
    pub start_pos: Pos2,
    pub focus_num: bool,
    /// The step of the history that is being changed.
    pub feature: Option<u64>,
}

impl StudioApp {
    pub fn start_modal_move(&mut self) {
        let ids = self
            .picked_cv
            .as_ref()
            .map_or_else(|| self.selected_ids.clone(), |cv| vec![cv.body_id]);
        if self.refuses_change(&ids) {
            return;
        }
        if let Some(cv) = self.picked_cv.clone() {
            self.create_tool = None;
            self.insp_collapsed = false;
            let pts = cv.all_points();
            let pivot = pts.iter().copied().fold(DVec3::ZERO, |a, b| a + b) / (pts.len() as f64);
            let extra_indices: Vec<usize> = cv.extra_cvs.iter().map(|&(i, _)| i).collect();
            self.modal = Some(ModalOp {
                kind: ModalKind::MoveCv {
                    body_id: cv.body_id,
                    cv_index: cv.cv_index,
                    extra_indices,
                    pivot,
                    axis: ModalAxis::Free,
                    vec: DVec3::ZERO,
                    value: 0.0,
                },
                start_pos: self.last_pointer,
                focus_num: false,
                feature: None,
            });
            return;
        }
        if self.selected_ids.is_empty() {
            self.set_toast("Select a body or control vertex first", true);
            return;
        }
        self.create_tool = None;
        self.insp_collapsed = false;
        let ids = self.selected_ids.clone();
        let pivot = self.compute_selection_pivot(&ids);
        self.modal = Some(ModalOp {
            kind: ModalKind::Move {
                ids,
                pivot,
                axis: ModalAxis::Free,
                vec: DVec3::ZERO,
                value: 0.0,
            },
            start_pos: self.last_pointer,
            focus_num: false,
            feature: None,
        });
    }

    pub fn start_modal_rotate(&mut self) {
        if self.selected_ids.is_empty() {
            self.set_toast("Select a body first", true);
            return;
        }
        if self.refuses_change(&self.selected_ids.clone()) {
            return;
        }
        self.create_tool = None;
        self.insp_collapsed = false;
        let ids = self.selected_ids.clone();
        let pivot = self.pivot_point(&ids);
        self.modal = Some(ModalOp {
            kind: ModalKind::Rotate {
                ids,
                pivot,
                axis: ModalAxis::Z,
                deg: 0.0,
            },
            start_pos: self.last_pointer,
            focus_num: false,
            feature: None,
        });
    }

    pub fn start_modal_scale(&mut self) {
        if self.selected_ids.is_empty() {
            self.set_toast("Select a body first", true);
            return;
        }
        if self.refuses_change(&self.selected_ids.clone()) {
            return;
        }
        self.create_tool = None;
        self.insp_collapsed = false;
        let ids = self.selected_ids.clone();
        let pivot = self.pivot_point(&ids);
        self.modal = Some(ModalOp {
            kind: ModalKind::Scale {
                ids,
                pivot,
                axis: ModalAxis::Xyz,
                factor: 1.0,
            },
            start_pos: self.last_pointer,
            focus_num: false,
            feature: None,
        });
    }

    pub fn start_modal_extrude_curve(&mut self, body_id: u64) {
        self.create_tool = None;
        self.insp_collapsed = false;
        self.modal = Some(ModalOp {
            kind: ModalKind::ExtrudeCurve {
                body_id,
                depth: 2.0,
                draft_deg: 0.0,
                both: false,
                ends: true,
            },
            start_pos: self.last_pointer,
            focus_num: false,
            feature: None,
        });
    }

    pub fn start_modal_pipe(&mut self, body_id: u64) {
        self.create_tool = None;
        self.insp_collapsed = false;
        self.modal = Some(ModalOp {
            kind: ModalKind::Pipe {
                body_id,
                radius: 0.35,
                ends: true,
            },
            start_pos: self.last_pointer,
            focus_num: false,
            feature: None,
        });
    }

    pub fn start_modal_offset_curve(&mut self, body_id: u64) {
        self.create_tool = None;
        self.insp_collapsed = false;
        self.modal = Some(ModalOp {
            kind: ModalKind::OffsetCurve {
                body_id,
                distance: 0.40,
            },
            start_pos: self.last_pointer,
            focus_num: false,
            feature: None,
        });
    }

    pub fn cancel_modal(&mut self, silent: bool) {
        self.active_snap_pt = None;
        if self.modal.take().is_some() && !silent {
            self.set_toast("Cancelled", false);
        }
    }

    /// Runs the modal command. It stays open if it fails, so that another value can be tried.
    pub fn confirm_modal(&mut self) {
        self.active_snap_pt = None;
        let Some(m) = self.modal.take() else {
            return;
        };
        let Some(json) = self.command_json(&m.kind) else {
            return;
        };
        let done = match m.feature {
            Some(id) => self.change_feature(id, &json),
            None => self.exec_cmd(&json, false),
        };
        if !done {
            self.modal = Some(m);
            return;
        }
        match m.kind {
            _ if m.feature.is_some() => {}
            ModalKind::ExtrudeCurve { .. }
            | ModalKind::Pipe { .. }
            | ModalKind::OffsetCurve { .. } => {
                if let Some(last) = self.doc.bodies.last() {
                    self.select_body(last.id, false);
                }
            }
            _ => {}
        }
    }

    /// The document command of a modal, or `None` if it would change nothing.
    pub fn modal_json(kind: &ModalKind) -> Option<String> {
        let axis_name = |axis: &ModalAxis| match axis {
            ModalAxis::X => "x",
            ModalAxis::Y => "y",
            _ => "z",
        };
        match kind {
            ModalKind::Move { ids, vec, .. } => (vec.length() >= 1e-4).then(|| {
                format!(
                    r#"{{"op":"translate","ids":{},"dx":{:.5},"dy":{:.5},"dz":{:.5}}}"#,
                    Self::ids_json(ids),
                    vec.x,
                    vec.y,
                    vec.z
                )
            }),
            ModalKind::MoveCv { body_id, cv_index, extra_indices, vec, .. } => (vec.length() >= 1e-4).then(|| {
                let mut all_cvs = vec![*cv_index];
                for idx in extra_indices {
                    if !all_cvs.contains(idx) {
                        all_cvs.push(*idx);
                    }
                }
                format!(
                    r#"{{"op":"move_cv","id":{body_id},"cv_index":{cv_index},"cv_indices":{},"dx":{:.5},"dy":{:.5},"dz":{:.5}}}"#,
                    Self::usize_json(&all_cvs),
                    vec.x,
                    vec.y,
                    vec.z
                )
            }),
            ModalKind::Rotate { ids, axis, deg, .. } => (deg.abs() >= 0.05).then(|| {
                format!(
                    r#"{{"op":"rotate","ids":{},"axis":"{}","deg":{deg:.3}}}"#,
                    Self::ids_json(ids),
                    axis_name(axis)
                )
            }),
            ModalKind::Scale { ids, axis, factor, .. } => {
                let s = factor.clamp(0.05, 20.0);
                let on = |a: ModalAxis| if matches!(axis, ModalAxis::Xyz) || *axis == a { s } else { 1.0 };
                let (sx, sy, sz) = (on(ModalAxis::X), on(ModalAxis::Y), on(ModalAxis::Z));
                ((s - 1.0).abs() >= 1e-3).then(|| {
                    format!(
                        r#"{{"op":"scale","ids":{},"sx":{sx:.4},"sy":{sy:.4},"sz":{sz:.4}}}"#,
                        Self::ids_json(ids)
                    )
                })
            }
            ModalKind::ExtrudeCurve { body_id, depth, draft_deg, both, ends } => (depth.abs() >= 0.01).then(|| {
                format!(
                    r#"{{"op":"extrude_curve","id":{body_id},"depth":{depth:.4},"draft_deg":{draft_deg:.2},"symmetric":{both},"solid":{ends}}}"#
                )
            }),
            ModalKind::Pipe { body_id, radius, ends } => {
                Some(format!(r#"{{"op":"pipe","curve_id":{body_id},"radius":{radius:.4},"solid":{ends}}}"#))
            }
            ModalKind::OffsetCurve { body_id, distance } => (distance.abs() >= 0.01)
                .then(|| format!(r#"{{"op":"offset_curve","id":{body_id},"distance":{distance:.4}}}"#)),
        }
    }

    /// Moves, turns or scales with the cursor. The other commands follow it in `live_command`.
    pub(crate) fn drive_modal_with_pointer(&mut self, pos: Pos2, fine: bool) {
        let basis = self.cam.basis();
        let dist = self.cam.dist;
        let mut snap_cfg = self.snap.clone();
        snap_cfg.enabled ^= self.snap_switched;
        // Check 3D object snap when moving body(s) in Modal Move
        let move_exclude = match self.modal.as_ref().map(|m| &m.kind) {
            Some(ModalKind::Move { ids, .. }) if ids.len() == 1 => Some(ids[0]),
            _ => None,
        };
        let move_obj_snap = if matches!(
            self.modal.as_ref().map(|m| &m.kind),
            Some(ModalKind::Move { .. })
        ) && snap_cfg.enabled
        {
            snap_3d_object_point(
                &self.doc,
                &self.cam,
                &self.last_vp,
                self.last_viewport_rect,
                pos,
                &snap_cfg,
                move_exclude,
            )
            .filter(|s| {
                matches!(
                    s.kind,
                    crate::view::snap::MeasureSnapKind::Vertex
                        | crate::view::snap::MeasureSnapKind::EdgeMidpoint
                        | crate::view::snap::MeasureSnapKind::FaceCenter
                )
            })
        } else {
            None
        };
        self.active_snap_pt = None;

        let Some(m) = &mut self.modal else {
            return;
        };
        let dx = f64::from(pos.x - m.start_pos.x);
        let dy = f64::from(pos.y - m.start_pos.y);
        match &mut m.kind {
            ModalKind::Move {
                pivot,
                axis,
                vec,
                value,
                ..
            } => {
                if let Some(sp) = move_obj_snap {
                    let rel = sp.pos - *pivot;
                    match *axis {
                        ModalAxis::X => {
                            *value = rel.x;
                            *vec = DVec3::new(rel.x, 0.0, 0.0);
                        }
                        ModalAxis::Y => {
                            *value = rel.y;
                            *vec = DVec3::new(0.0, rel.y, 0.0);
                        }
                        ModalAxis::Z => {
                            *value = rel.z;
                            *vec = DVec3::new(0.0, 0.0, rel.z);
                        }
                        ModalAxis::Yz => {
                            *vec = DVec3::new(0.0, rel.y, rel.z);
                            *value = vec.length();
                        }
                        ModalAxis::Xz => {
                            *vec = DVec3::new(rel.x, 0.0, rel.z);
                            *value = vec.length();
                        }
                        ModalAxis::Xy => {
                            *vec = DVec3::new(rel.x, rel.y, 0.0);
                            *value = vec.length();
                        }
                        _ => {
                            *vec = rel;
                            *value = vec.length();
                        }
                    }
                    self.active_snap_pt = Some(sp);
                } else {
                    let scale = dist * 0.0022;
                    let w = (basis.right * dx - basis.up * dy) * scale;
                    let q = |v: f64| snap_cfg.quantize_linear(v, fine);
                    match *axis {
                        ModalAxis::X => {
                            *value = q(w.x);
                            *vec = DVec3::new(*value, 0.0, 0.0);
                        }
                        ModalAxis::Y => {
                            *value = q(w.y);
                            *vec = DVec3::new(0.0, *value, 0.0);
                        }
                        ModalAxis::Z => {
                            *value = q(w.z);
                            *vec = DVec3::new(0.0, 0.0, *value);
                        }
                        ModalAxis::Yz => {
                            *vec = DVec3::new(0.0, q(w.y), q(w.z));
                            *value = vec.length();
                        }
                        ModalAxis::Xz => {
                            *vec = DVec3::new(q(w.x), 0.0, q(w.z));
                            *value = vec.length();
                        }
                        ModalAxis::Xy => {
                            *vec = DVec3::new(q(w.x), q(w.y), 0.0);
                            *value = vec.length();
                        }
                        _ => {
                            *vec = DVec3::new(q(w.x), q(w.y), q(w.z));
                            *value = vec.length();
                        }
                    }
                }
            }
            ModalKind::MoveCv {
                axis, vec, value, ..
            } => {
                let scale = dist * 0.0022;
                let w = (basis.right * dx - basis.up * dy) * scale;
                let q = |v: f64| snap_cfg.quantize_linear(v, fine);
                match *axis {
                    ModalAxis::X => {
                        *value = q(w.x);
                        *vec = DVec3::new(*value, 0.0, 0.0);
                    }
                    ModalAxis::Y => {
                        *value = q(w.y);
                        *vec = DVec3::new(0.0, *value, 0.0);
                    }
                    ModalAxis::Z => {
                        *value = q(w.z);
                        *vec = DVec3::new(0.0, 0.0, *value);
                    }
                    ModalAxis::Yz => {
                        *vec = DVec3::new(0.0, q(w.y), q(w.z));
                        *value = vec.length();
                    }
                    ModalAxis::Xz => {
                        *vec = DVec3::new(q(w.x), 0.0, q(w.z));
                        *value = vec.length();
                    }
                    ModalAxis::Xy => {
                        *vec = DVec3::new(q(w.x), q(w.y), 0.0);
                        *value = vec.length();
                    }
                    _ => {
                        *vec = DVec3::new(q(w.x), q(w.y), q(w.z));
                        *value = vec.length();
                    }
                }
            }
            ModalKind::Rotate { deg, .. } => {
                *deg = snap_cfg
                    .quantize_angle(dx * 0.65, fine)
                    .clamp(-360.0, 360.0);
            }
            ModalKind::Scale { factor, .. } => {
                *factor = snap_cfg
                    .quantize_scale(1.0 + dx * 0.006, fine)
                    .clamp(0.1, 8.0);
            }
            _ => {}
        }
    }
}
