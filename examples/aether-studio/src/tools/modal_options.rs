//! The options of the changes that follow the pointer.

use std::sync::Arc;

use eframe::egui::Key;
use kernel_math::DVec3;

use crate::document::json::{
    json_bool, json_f64, json_str, json_u64, json_usize, json_usize_array, target_ids_from_json,
};
use crate::selection::modal::{ModalAxis, ModalKind};
use crate::selection::points::Push;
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

/// Those of control points. Curves have no second row.
const POINT_AXES: [ModalAxis; 10] = [
    ModalAxis::Free,
    ModalAxis::Normal,
    ModalAxis::AlongU,
    ModalAxis::AlongV,
    ModalAxis::X,
    ModalAxis::Y,
    ModalAxis::Z,
    ModalAxis::Xy,
    ModalAxis::Yz,
    ModalAxis::Xz,
];

fn point_axes(surface: bool) -> (Vec<ModalAxis>, &'static [&'static str]) {
    if surface {
        let names = &["Free", "Normal", "U", "V", "X", "Y", "Z", "XY", "YZ", "XZ"];
        (POINT_AXES.to_vec(), names)
    } else {
        let axes = (POINT_AXES.into_iter())
            .filter(|a| *a != ModalAxis::AlongV)
            .collect();
        let names = &["Free", "Normal", "Along", "X", "Y", "Z", "XY", "YZ", "XZ"];
        (axes, names)
    }
}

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

/// The axis that a vector goes along.
fn main_axis(v: DVec3) -> Option<ModalAxis> {
    let zero = |v: f64| v.abs() < 1e-9;
    match (zero(v.x), zero(v.y), zero(v.z)) {
        (false, true, true) => Some(ModalAxis::X),
        (true, false, true) => Some(ModalAxis::Y),
        (true, true, false) => Some(ModalAxis::Z),
        _ => None,
    }
}

fn length_along(axis: ModalAxis, v: DVec3) -> f64 {
    match axis {
        ModalAxis::X => v.x,
        ModalAxis::Y => v.y,
        ModalAxis::Z => v.z,
        _ => v.length(),
    }
}

/// The part of `v` that an axis or plane allows.
fn within(axis: ModalAxis, v: DVec3) -> DVec3 {
    let on = allowed(axis);
    DVec3::new(
        if on[0] { v.x } else { 0.0 },
        if on[1] { v.y } else { 0.0 },
        if on[2] { v.z } else { 0.0 },
    )
}

/// Which of X, Y and Z it allows.
fn allowed(axis: ModalAxis) -> [bool; 3] {
    match axis {
        ModalAxis::X => [true, false, false],
        ModalAxis::Y => [false, true, false],
        ModalAxis::Z => [false, false, true],
        ModalAxis::Xy => [true, true, false],
        ModalAxis::Yz => [false, true, true],
        ModalAxis::Xz => [true, false, true],
        _ => [true; 3],
    }
}

/// The modal that makes a command. `None` also if the modal lacks some of its options.
pub(crate) fn modal_from_json(json: &str) -> Option<ModalKind> {
    let body_id = json_u64(json, "id", 0);
    let num = |key: &str| json_f64(json, key, 0.0);
    let ids = target_ids_from_json(json);
    Some(match json_str(json, "op", "").as_str() {
        "translate" => {
            let vec = DVec3::new(num("dx"), num("dy"), num("dz"));
            let axis = main_axis(vec).unwrap_or(ModalAxis::Free);
            ModalKind::Move {
                ids,
                pivot: DVec3::ZERO,
                axis,
                vec,
                value: length_along(axis, vec),
            }
        }
        "rotate" => ModalKind::Rotate {
            ids,
            pivot: DVec3::ZERO,
            axis: match json_str(json, "axis", "z").as_str() {
                "x" => ModalAxis::X,
                "y" => ModalAxis::Y,
                "z" => ModalAxis::Z,
                _ => return None,
            },
            deg: json_f64(json, "deg", 90.0),
        },
        "scale" => {
            let by = ["sx", "sy", "sz"].map(|k| json_f64(json, k, 1.0));
            let near = |a: f64, b: f64| (a - b).abs() < 1e-9;
            let (axis, factor) = match by {
                [x, y, z] if near(x, y) && near(y, z) => (ModalAxis::Xyz, x),
                [x, y, z] if near(y, 1.0) && near(z, 1.0) => (ModalAxis::X, x),
                [x, y, z] if near(x, 1.0) && near(z, 1.0) => (ModalAxis::Y, y),
                [x, y, z] if near(x, 1.0) && near(y, 1.0) => (ModalAxis::Z, z),
                _ => return None,
            };
            ModalKind::Scale {
                ids,
                pivot: DVec3::ZERO,
                axis,
                factor,
            }
        }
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
        "move_cv" => {
            let push = Push::read(json);
            let mut picked = json_usize_array(json, "cv_indices");
            let first = json_usize(json, "cv_index", picked.first().copied().unwrap_or(0));
            picked.retain(|i| *i != first);
            let by = push.by;
            let axis = match push.axis {
                ModalAxis::Free => main_axis(by).unwrap_or(ModalAxis::Free),
                axis => axis,
            };
            let value = match axis {
                ModalAxis::Normal | ModalAxis::AlongU | ModalAxis::AlongV => push.value,
                _ => length_along(axis, by),
            };
            ModalKind::MoveCv {
                body_id,
                cv_index: first,
                extra_indices: picked,
                pivot: DVec3::ZERO,
                axis,
                vec: by,
                value,
                soft: push.soft,
                hold: push.hold,
                joined: push.joined,
                field: Arc::default(),
            }
        }
        _ => return None,
    })
}

impl ModalKind {
    pub(crate) fn spec(&self) -> Spec {
        use Kind::{Angle, Length, Number};
        let (tool, title, hint, apply, params): (_, String, _, _, _) = match self {
            Self::Move {
                axis, value, vec, ..
            } => {
                let mut params = vec![
                    Param::new("distance", "Distance", Key::D, Length, *value)
                        .quick(&[-1.0, -0.5, 0.5, 1.0, 2.0]),
                    axis_param(&AXES, &["Free", "X", "Y", "Z", "XY", "YZ", "XZ"], *axis),
                ];
                // More than one direction: each of them exactly.
                let on = allowed(*axis);
                if on.iter().filter(|o| **o).count() > 1 {
                    let parts = [
                        ("x", "Along X", Key::I, vec.x),
                        ("y", "Along Y", Key::J, vec.y),
                        ("z", "Along Z", Key::K, vec.z),
                    ];
                    for ((id, name, key, v), _) in parts.into_iter().zip(on).filter(|p| p.1) {
                        params.push(Param::new(id, name, key, Length, v));
                    }
                }
                (
                    "move",
                    "Move".into(),
                    "Follows the cursor. Click places it.",
                    "Move",
                    params,
                )
            }
            Self::MoveCv {
                axis,
                value,
                soft,
                hold,
                joined,
                field,
                extra_indices,
                ..
            } => {
                let (axes, names) = point_axes(field.is_surface());
                let mut params = vec![
                    Param::new("distance", "Distance", Key::D, Length, *value)
                        .quick(&[-0.1, -0.01, 0.01, 0.1]),
                    axis_param(&axes, names, *axis).help(
                        "N, U, V, X, Y and Z also work directly. Normal is out of the surface",
                    ),
                    Param::new("soft", "Soft", Key::S, Kind::Count, *soft as f64)
                        .range(0.0, 50.0)
                        .quick(&[0.0, 1.0, 2.0, 4.0])
                        .help("So many rows around the points go a part of the way"),
                ];
                if *soft > 0 {
                    let holds = Kind::Choice(&["No", "G0", "G1", "G2"]);
                    params.push(
                        Param::new("hold", "Hold edges", Key::H, holds, *hold as f64)
                            .help("What the points around do not change at the edges"),
                    );
                }
                params.push(
                    Param::toggle("joined", "Stay joined", Key::J, *joined)
                        .help("Edge points at the same place move together, so nothing opens"),
                );
                let many = 1 + extra_indices.len();
                (
                    "move_cv",
                    if many == 1 {
                        "Move Point".into()
                    } else {
                        format!("Move {many} Points")
                    },
                    "Follows the cursor. Click places it. The arrow keys step.",
                    "Move",
                    params,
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
            Self::MoveCv {
                axis,
                vec,
                value,
                soft,
                hold,
                joined,
                field,
                cv_index,
                extra_indices,
                ..
            } => {
                match id {
                    "soft" => *soft = at,
                    "hold" => *hold = at,
                    "joined" => *joined = v > 0.5,
                    "axis" => {
                        let (axes, _) = point_axes(field.is_surface());
                        *axis = axes.get(at).copied().unwrap_or(ModalAxis::Free);
                    }
                    _ => *value = v,
                }
                if !matches!(id, "axis" | "distance") {
                    return;
                }
                let mut picked = vec![*cv_index];
                picked.extend_from_slice(extra_indices);
                *vec = match field.common_way(*axis, &picked) {
                    Some(way) => way * *value,
                    None if *axis == ModalAxis::Free && vec.length() > 1e-9 => {
                        vec.normalize() * *value
                    }
                    None => along(*axis, *value),
                };
            }
            Self::Move {
                axis, vec, value, ..
            } => {
                match id {
                    "x" => vec.x = v,
                    "y" => vec.y = v,
                    "z" => vec.z = v,
                    "axis" => *axis = AXES.get(at).copied().unwrap_or(ModalAxis::Free),
                    _ => *value = v,
                }
                if matches!(id, "x" | "y" | "z") {
                    *value = vec.length();
                    return;
                }
                // The direction stays, as far as the axis or plane allows it.
                let way = within(*axis, *vec);
                let one = allowed(*axis).iter().filter(|o| **o).count() == 1;
                *vec = if !one && way.length() > 1e-9 {
                    way.normalize() * *value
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
