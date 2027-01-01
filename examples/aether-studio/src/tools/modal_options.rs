//! The options of the changes that follow the pointer.

use eframe::egui::Key;
use kernel_math::DVec3;

use crate::document::json::{json_bool, json_f64, json_str, json_u64};
use crate::selection::modal::{ModalAxis, ModalKind};
use crate::tools::param::{Kind, Param, Spec};

const AXES: [ModalAxis; 7] = [
    ModalAxis::Free,
    ModalAxis::X,
    ModalAxis::Y,
    ModalAxis::Z,
    ModalAxis::Xy,
    ModalAxis::Yz,
    ModalAxis::Xz,
];

const XYZ: [ModalAxis; 3] = [ModalAxis::X, ModalAxis::Y, ModalAxis::Z];

const SCALE_AXES: [ModalAxis; 4] = [ModalAxis::Xyz, ModalAxis::X, ModalAxis::Y, ModalAxis::Z];

fn axis_param(axes: &[ModalAxis], names: &'static [&'static str], axis: ModalAxis) -> Param {
    let at = axes.iter().position(|a| *a == axis).unwrap_or(0);
    Param::new("axis", "Axis", Key::A, Kind::Choice(names), at as f64)
        .help("X, Y and Z also work directly")
}

/// The displacement of `d` along an axis or in both directions of a plane.
pub(crate) fn along(axis: ModalAxis, d: f64) -> DVec3 {
    match axis {
        ModalAxis::Y => DVec3::new(0.0, d, 0.0),
        ModalAxis::Z => DVec3::new(0.0, 0.0, d),
        ModalAxis::Xy => DVec3::new(d, d, 0.0),
        ModalAxis::Xz => DVec3::new(d, 0.0, d),
        ModalAxis::Yz => DVec3::new(0.0, d, d),
        _ => DVec3::new(d, 0.0, 0.0),
    }
}

/// The modal that makes a command. `None` also if the modal lacks some of its options.
pub(crate) fn modal_from_json(json: &str) -> Option<ModalKind> {
    let body_id = json_u64(json, "id", 0);
    let num = |key: &str| json_f64(json, key, 0.0);
    Some(match json_str(json, "op", "").as_str() {
        "extrude_curve" => ModalKind::ExtrudeCurve {
            body_id,
            depth: num("depth"),
            draft_deg: num("draft_deg"),
            both: json_bool(json, "symmetric", false),
            ends: json_bool(json, "solid", true),
        },
        "pipe" => ModalKind::Pipe {
            body_id: json_u64(json, "curve_id", body_id),
            radius: num("radius"),
            ends: json_bool(json, "solid", true),
        },
        "offset_curve" => ModalKind::OffsetCurve {
            body_id,
            distance: num("distance"),
        },
        _ => return None,
    })
}

impl ModalKind {
    pub(crate) fn spec(&self) -> Spec {
        use Kind::{Angle, Length, Number};
        let (tool, title, hint, apply, params): (_, String, _, _, _) = match self {
            Self::Move { axis, value, .. } | Self::MoveCv { axis, value, .. } => {
                let cv = matches!(self, Self::MoveCv { .. });
                (
                    if cv { "move_cv" } else { "move" },
                    if cv { "Move Control Points" } else { "Move" }.into(),
                    "Follows the cursor. Click places it.",
                    "Move",
                    vec![
                        Param::new("distance", "Distance", Key::D, Length, *value)
                            .quick(&[-1.0, -0.5, 0.5, 1.0, 2.0]),
                        axis_param(&AXES, &["Free", "X", "Y", "Z", "XY", "YZ", "XZ"], *axis),
                    ],
                )
            }
            Self::Rotate { axis, deg, .. } => (
                "rotate",
                "Rotate".into(),
                "Follows the cursor. Click keeps it.",
                "Rotate",
                vec![
                    Param::new("angle", "Angle", Key::D, Angle, *deg)
                        .range(-360.0, 360.0)
                        .quick(&[15.0, 30.0, 45.0, 90.0, 180.0]),
                    axis_param(&XYZ, &["X", "Y", "Z"], *axis),
                ],
            ),
            Self::Scale { axis, factor, .. } => (
                "scale",
                "Scale".into(),
                "Follows the cursor. Click keeps it.",
                "Scale",
                vec![
                    Param::new("factor", "Factor", Key::D, Number, *factor)
                        .range(0.05, 20.0)
                        .quick(&[0.5, 0.75, 1.25, 1.5, 2.0]),
                    axis_param(&SCALE_AXES, &["All", "X", "Y", "Z"], *axis),
                ],
            ),
            Self::ExtrudeCurve {
                depth,
                draft_deg,
                both,
                ends,
                ..
            } => (
                "extrude",
                "Extrude".into(),
                "Drag the yellow dot to set the depth.",
                "Extrude",
                vec![
                    Param::new("depth", "Depth", Key::D, Length, *depth)
                        .range(-1e4, 1e4)
                        .quick(&[0.5, 1.0, 2.0, 4.0]),
                    Param::new("draft", "Taper", Key::A, Angle, *draft_deg)
                        .range(0.0, 80.0)
                        .quick(&[0.0, 2.0, 5.0]),
                    Param::toggle("both", "Both ways", Key::B, *both)
                        .help("Half of the depth to each side"),
                    Param::toggle("ends", "Close ends", Key::E, *ends).help("Closed curves only"),
                ],
            ),
            Self::Pipe { radius, ends, .. } => (
                "pipe",
                "Pipe".into(),
                "A tube along the curve.",
                "Create Pipe",
                vec![
                    Param::new("radius", "Radius", Key::D, Length, *radius)
                        .range(0.001, 1e3)
                        .quick(&[0.15, 0.25, 0.4, 0.75]),
                    Param::toggle("ends", "Close ends", Key::E, *ends),
                ],
            ),
            Self::OffsetCurve { distance, .. } => (
                "offset",
                "Offset Curve".into(),
                "Negative values go to the other side.",
                "Create Offset",
                vec![
                    Param::new("distance", "Distance", Key::D, Length, *distance)
                        .range(-1e4, 1e4)
                        .quick(&[-0.5, -0.25, 0.25, 0.5, 1.0]),
                ],
            ),
        };
        Spec {
            tool,
            title,
            hint,
            apply,
            params,
        }
    }

    pub(crate) fn set(&mut self, id: &str, v: f64) {
        let at = v.max(0.0) as usize;
        match self {
            Self::Move {
                axis, vec, value, ..
            }
            | Self::MoveCv {
                axis, vec, value, ..
            } => {
                if id == "axis" {
                    *axis = AXES.get(at).copied().unwrap_or(ModalAxis::Free);
                } else {
                    *value = v;
                }
                // A free move keeps its direction.
                *vec = if *axis == ModalAxis::Free && vec.length() > 1e-9 {
                    vec.normalize() * *value
                } else {
                    along(*axis, *value)
                };
            }
            Self::Rotate { axis, deg, .. } => match id {
                "axis" => *axis = XYZ.get(at).copied().unwrap_or(ModalAxis::Z),
                _ => *deg = v,
            },
            Self::Scale { axis, factor, .. } => match id {
                "axis" => *axis = SCALE_AXES.get(at).copied().unwrap_or(ModalAxis::Xyz),
                _ => *factor = v,
            },
            Self::ExtrudeCurve {
                depth,
                draft_deg,
                both,
                ends,
                ..
            } => match id {
                "draft" => *draft_deg = v,
                "both" => *both = v > 0.5,
                "ends" => *ends = v > 0.5,
                _ => *depth = v,
            },
            Self::Pipe { radius, ends, .. } => match id {
                "ends" => *ends = v > 0.5,
                _ => *radius = v,
            },
            Self::OffsetCurve { distance, .. } => *distance = v,
        }
    }

    /// Bodies the command works on.
    pub(crate) fn bodies(&self) -> Vec<u64> {
        match self {
            Self::Move { ids, .. } | Self::Rotate { ids, .. } | Self::Scale { ids, .. } => {
                ids.clone()
            }
            Self::MoveCv { body_id, .. }
            | Self::ExtrudeCurve { body_id, .. }
            | Self::Pipe { body_id, .. }
            | Self::OffsetCurve { body_id, .. } => vec![*body_id],
        }
    }
}
