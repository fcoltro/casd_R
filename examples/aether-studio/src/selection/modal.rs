//! Moving, turning, scaling and the other changes that follow the pointer.

use std::sync::Arc;

use eframe::egui::Pos2;
use kernel_math::DVec3;

use crate::app::state::StudioApp;
use crate::selection::points::{PointField, Push};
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
    /// Out of the surface, for control points.
    Normal,
    /// Along the rows of control points.
    AlongU,
    AlongV,
}

impl ModalAxis {
    /// The name of a direction that follows the surface.
    pub(crate) fn along(self) -> Option<&'static str> {
        match self {
            Self::Normal => Some("normal"),
            Self::AlongU => Some("u"),
            Self::AlongV => Some("v"),
            _ => None,
        }
    }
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
        soft: usize,
        hold: usize,
        joined: bool,
        /// The points of the object before they move.
        field: Arc<PointField>,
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

impl ModalKind {
    /// How the points move, and which ones are picked.
    pub(crate) fn push(&self) -> Option<(Vec<usize>, Push)> {
        let Self::MoveCv {
            cv_index,
            extra_indices,
            axis,
            vec,
            value,
            soft,
            hold,
            joined,
            ..
        } = self
        else {
            return None;
        };
        let mut picked = vec![*cv_index];
        picked.extend(extra_indices.iter().filter(|i| *i != cv_index));
        let push = Push {
            axis: *axis,
            by: *vec,
            value: *value,
            soft: *soft,
            hold: *hold,
            joined: *joined,
        };
        Some((picked, push))
    }
}

/// Where the cursor has dragged something: `w` in the plane of the screen, as seen along `fwd`.
/// The thing stays under the cursor as well as the axis lets it. Returns also the distance.
fn dragged(
    axis: ModalAxis,
    way: Option<DVec3>,
    w: DVec3,
    fwd: DVec3,
    up: DVec3,
    q: impl Fn(f64) -> f64,
) -> (DVec3, f64) {
    let flat = |d: DVec3| d - fwd * d.dot(fwd);
    let plane = match axis {
        ModalAxis::Xy => Some((DVec3::X, DVec3::Y)),
        ModalAxis::Xz => Some((DVec3::X, DVec3::Z)),
        ModalAxis::Yz => Some((DVec3::Y, DVec3::Z)),
        _ => None,
    };
    if let Some((a, b)) = plane {
        let (fa, fb) = (flat(a), flat(b));
        let det = fa.dot(fa) * fb.dot(fb) - fa.dot(fb).powi(2);
        // A plane seen from the side has no place under the cursor.
        let (x, y) = if det > 0.02 {
            (
                (w.dot(fa) * fb.dot(fb) - w.dot(fb) * fa.dot(fb)) / det,
                (w.dot(fb) * fa.dot(fa) - w.dot(fa) * fa.dot(fb)) / det,
            )
        } else {
            (w.dot(a), w.dot(b))
        };
        let v = a * q(x) + b * q(y);
        return (v, v.length());
    }
    let line = match axis {
        ModalAxis::X => Some(DVec3::X),
        ModalAxis::Y => Some(DVec3::Y),
        ModalAxis::Z => Some(DVec3::Z),
        _ => way,
    };
    let Some(line) = line else {
        let v = DVec3::new(q(w.x), q(w.y), q(w.z));
        return (v, v.length());
    };
    let seen = flat(line);
    let seen2 = seen.dot(seen);
    let value = q(if seen2 > 0.02 {
        w.dot(seen) / seen2
    } else {
        // It points at the viewer: up is towards them.
        -w.dot(up) * line.dot(fwd).signum()
    });
    (line * value, value)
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
            let field = self.point_field(cv.body_id);
            self.modal = Some(ModalOp {
                kind: ModalKind::MoveCv {
                    body_id: cv.body_id,
                    cv_index: cv.cv_index,
                    extra_indices,
                    pivot,
                    axis: ModalAxis::Free,
                    vec: DVec3::ZERO,
                    value: 0.0,
                    soft: self.params.point_soft,
                    hold: self.params.point_hold,
                    joined: self.params.point_joined,
                    field,
                },
                start_pos: self.last_pointer,
                focus_num: false,
                feature: None,
            });
            return;
        }
        if self.selected_ids.is_empty() {
            self.set_toast("Select an object or control points first", true);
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
            self.set_toast("Select an object first", true);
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
            self.set_toast("Select an object first", true);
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
        let json = (self.modal.as_ref()).and_then(|m| self.command_json(&m.kind));
        if json.is_none() && self.changed_feature().is_some() {
            self.set_toast("This step would do nothing. Delete it instead", true);
            return;
        }
        let (Some(m), Some(json)) = (self.modal.take(), json) else {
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
            ModalKind::Move { ids, vec, .. } => (vec.length() >= 1e-7).then(|| {
                format!(
                    r#"{{"op":"translate","ids":{},"dx":{:.8},"dy":{:.8},"dz":{:.8}}}"#,
                    Self::ids_json(ids),
                    vec.x,
                    vec.y,
                    vec.z
                )
            }),
            ModalKind::MoveCv { body_id, cv_index, vec, value, axis, .. } => {
                let far = axis.along().map_or(vec.length(), |_| value.abs());
                let (picked, push) = kind.push()?;
                (far >= 1e-7).then(|| {
                    format!(
                        r#"{{"op":"move_cv","id":{body_id},"cv_index":{cv_index},"cv_indices":{},{}}}"#,
                        Self::usize_json(&picked),
                        push.json()
                    )
                })
            }
            ModalKind::Rotate { ids, axis, deg, .. } => (deg.abs() >= 1e-6).then(|| {
                format!(
                    r#"{{"op":"rotate","ids":{},"axis":"{}","deg":{deg:.7}}}"#,
                    Self::ids_json(ids),
                    axis_name(axis)
                )
            }),
            ModalKind::Scale { ids, axis, factor, .. } => {
                let s = factor.clamp(0.05, 20.0);
                let on = |a: ModalAxis| if matches!(axis, ModalAxis::Xyz) || *axis == a { s } else { 1.0 };
                let (sx, sy, sz) = (on(ModalAxis::X), on(ModalAxis::Y), on(ModalAxis::Z));
                ((s - 1.0).abs() >= 1e-7).then(|| {
                    format!(
                        r#"{{"op":"scale","ids":{},"sx":{sx:.8},"sy":{sy:.8},"sz":{sz:.8}}}"#,
                        Self::ids_json(ids)
                    )
                })
            }
            ModalKind::ExtrudeCurve { body_id, depth, draft_deg, both, ends } => (depth.abs() >= 1e-6).then(|| {
                format!(
                    r#"{{"op":"extrude_curve","id":{body_id},"depth":{depth:.7},"draft_deg":{draft_deg:.5},"symmetric":{both},"solid":{ends}}}"#
                )
            }),
            ModalKind::Pipe { body_id, radius, ends } => {
                Some(format!(r#"{{"op":"pipe","curve_id":{body_id},"radius":{radius:.7},"solid":{ends}}}"#))
            }
            ModalKind::OffsetCurve { body_id, distance } => (distance.abs() >= 1e-6)
                .then(|| format!(r#"{{"op":"offset_curve","id":{body_id},"distance":{distance:.7}}}"#)),
        }
    }

    /// Moves, turns or scales with the cursor. The other commands follow it in `live_command`.
    pub(crate) fn drive_modal_with_pointer(&mut self, pos: Pos2, fine: bool) {
        let basis = self.cam.basis();
        let (cam, height) = (self.cam.clone(), self.last_viewport_rect.height());
        let px = move |at: DVec3| cam.world_length_of_px(at, height);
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
                    let w = (basis.right * dx - basis.up * dy) * px(*pivot);
                    let q = |v: f64| snap_cfg.quantize_linear(v, fine);
                    (*vec, *value) = dragged(*axis, None, w, basis.fwd, basis.up, q);
                }
            }
            ModalKind::MoveCv {
                axis,
                vec,
                value,
                pivot,
                cv_index,
                extra_indices,
                field,
                ..
            } => {
                let w = (basis.right * dx - basis.up * dy) * px(*pivot);
                let q = |v: f64| snap_cfg.quantize_linear(v, fine);
                let mut picked = vec![*cv_index];
                picked.extend_from_slice(extra_indices);
                let way = field.common_way(*axis, &picked);
                (*vec, *value) = dragged(*axis, way, w, basis.fwd, basis.up, q);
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
