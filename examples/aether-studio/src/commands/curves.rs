//! Drawing and changing curves.

use std::f64::consts::TAU;

use kernel_geom::{
    CurveContinuity, CurveEnd, CurveExtendMode, CurveFilletMode, HelixSpec, NurbsCurve,
    Parameterization, ParametricCurve, extend_curve, join_nurbs_curves, rebuild_curve,
};
use kernel_math::{DVec2, DVec3};

use crate::curves::{edit, offset, shape};
use crate::document::json::{
    cplane_frame_from_json, json_bool, json_f64, json_f64_array, json_points, json_str, json_u64,
    json_u64_array, json_usize, json_usize_array, json_vec2_array, target_ids_from_json,
};
use crate::document::state::StudioDoc;
use crate::objects::display::{EdgeMeta, build_display_cache, edge_curve};
use crate::objects::kind::BodyKind;
use crate::selection::modal::ModalAxis;
use crate::selection::points::{PointField, Push};
use crate::surfaces::tools::off;

impl StudioDoc {
    /// The selected curves of a command, in its order.
    pub(crate) fn curves_of(&self, json: &str) -> Vec<(u64, NurbsCurve)> {
        let curve = |id: u64| match &self.bodies.iter().find(|b| b.id == id)?.kind {
            BodyKind::Curve3D { curve, .. } => Some((id, curve.clone())),
            _ => None,
        };
        target_ids_from_json(json)
            .into_iter()
            .filter_map(curve)
            .collect()
    }

    /// The curve that a command names as `key` or as the first of its bodies.
    pub(crate) fn curve_of(&self, json: &str, key: &str) -> Result<(usize, NurbsCurve), String> {
        let id = target_ids_from_json(json)
            .first()
            .copied()
            .unwrap_or_else(|| json_u64(json, key, 0));
        let idx = self.find_idx(id)?;
        match &self.bodies[idx].kind {
            BodyKind::Curve3D { curve, .. } => Ok((idx, curve.clone())),
            _ => Err(format!("{} is not a curve", self.bodies[idx].name)),
        }
    }

    fn set_curve(&mut self, idx: usize, curve: NurbsCurve) {
        let closed = shape::is_closed(&curve);
        self.bodies[idx].kind = BodyKind::Curve3D { curve, closed };
        self.bodies[idx].cache = build_display_cache(&self.bodies[idx].kind);
    }

    pub(crate) fn run_create_curve(&mut self, json: &str) -> Result<String, String> {
        let kind = json_str(json, "kind", "spline");
        let frame = cplane_frame_from_json(json);
        let failed = |e| format!("Create Curve failed: {e:?}");
        let size = |key: &str, default: f64| json_f64(json, key, default).clamp(1e-3, 1e4);
        let points = json_points(json, "points3");
        let (curve, closed, label) = match kind.as_str() {
            "circle" => {
                let r = size("r", 1.6);
                (
                    NurbsCurve::circle(frame, r).map_err(failed)?,
                    true,
                    "Circle",
                )
            }
            "rect" | "rectangle" => {
                let w = size("w", 3.6);
                let h = size("h", 2.4);
                let corner = json_f64(json, "corner", 0.0).clamp(0.0, 0.5 * w.min(h));
                let c = NurbsCurve::rectangle(frame, w, h, corner).map_err(failed)?;
                (c, true, "Rectangle")
            }
            "polygon" => {
                let sides = json_u64(json, "sides", 6).clamp(3, 64) as usize;
                let mut r = size("r", 1.8);
                if json_str(json, "measure", "corners") == "sides" {
                    r /= (TAU / 2.0 / sides as f64).cos();
                }
                let c = NurbsCurve::polygon(frame, r, sides).map_err(failed)?;
                (c, true, "Polygon")
            }
            "ellipse" => {
                let r = size("r", 1.8);
                let r2 = size("r2", 1.1);
                let c = NurbsCurve::ellipse(frame, r, r2).map_err(failed)?;
                (c, true, "Ellipse")
            }
            "slot" => {
                let len = size("len", 4.2);
                let w = size("w", 1.4).min(len * 0.999);
                (
                    NurbsCurve::rectangle(frame, len, w, 0.5 * w).map_err(failed)?,
                    true,
                    "Slot",
                )
            }
            "line" | "polyline" if points.len() > 1 => {
                let closed = json_bool(json, "closed", false) && points.len() > 2;
                let mut points = points;
                if closed {
                    points.push(points[0]);
                }
                let name = if points.len() > 2 { "Polyline" } else { "Line" };
                (shape::through(&points, 1)?, closed, name)
            }
            "polyline" => return Err("A polyline needs at least two points".into()),
            "spline" if points.len() > 1 => {
                let closed = json_bool(json, "closed", false) && points.len() > 2;
                let curve = if json_str(json, "by", "through") == "control" {
                    let degree = json_u64(json, "degree", 3).clamp(1, 9) as usize;
                    NurbsCurve::controlled_by(&points, degree, closed).map_err(failed)?
                } else if closed {
                    NurbsCurve::closed_through(&points).map_err(failed)?
                } else {
                    shape::through(&points, 3)?
                };
                (curve, closed, "Spline")
            }
            "line" => {
                let pts2 = json_vec2_array(json, "points");
                let c = if pts2.len() >= 2 {
                    let pts3: Vec<DVec3> = pts2
                        .iter()
                        .map(|p| frame.origin + p.x * frame.x_axis + p.y * frame.y_axis)
                        .collect();
                    shape::through(&pts3, 1)?
                } else {
                    let len = size("len", 4.0);
                    NurbsCurve::line(
                        frame.origin - frame.x_axis * (0.5 * len),
                        frame.origin + frame.x_axis * (0.5 * len),
                    )
                    .map_err(failed)?
                };
                (c, false, "Line")
            }
            "arc" => {
                let r = size("r", 2.0);
                let deg = json_f64(json, "sweep_deg", 120.0).clamp(0.1, 359.9);
                let c = NurbsCurve::arc(frame, r, 0.0, deg.to_radians()).map_err(failed)?;
                (c, false, "Arc")
            }
            "helix" => {
                let r = size("r", 1.2);
                let pitch = size("pitch", 1.2);
                let turns = json_f64(json, "turns", 2.0).clamp(0.05, 200.0);
                let spec = HelixSpec {
                    axis: frame,
                    radius_start: r,
                    radius_end: (r + json_f64(json, "widen", 0.0)).max(1e-3),
                    pitch,
                    turns,
                    right_handed: !json_bool(json, "left", false),
                };
                (NurbsCurve::helix(spec).map_err(failed)?, false, "Helix")
            }
            _ => {
                let pts2 = json_vec2_array(json, "points");
                let c = if pts2.len() >= 3 {
                    let pts3: Vec<DVec3> = pts2
                        .iter()
                        .map(|p| frame.origin + p.x * frame.x_axis + p.y * frame.y_axis)
                        .collect();
                    shape::through(&pts3, 3)?
                } else {
                    let span = size("len", 4.6);
                    let amp = json_f64(json, "amp", 0.9).clamp(0.0, 6.0);
                    shape::wave(frame, span, amp)?
                };
                (c, false, "Spline")
            }
        };
        self.push_undo();
        let id = self.add_body(label, BodyKind::Curve3D { curve, closed });
        Ok(format!("Created {label} #{id}"))
    }

    pub(crate) fn run_split_curve(&mut self, json: &str) -> Result<String, String> {
        let (idx, curve) = self.curve_of(json, "id")?;
        let share = json_f64(json, "t", 0.5).clamp(0.001, 0.999);
        let (t0, t1) = curve.domain();
        let (left, right) = curve
            .split(t0 + share * (t1 - t0))
            .map_err(|e| format!("Split failed: {e}"))?;
        let (id, name) = (self.bodies[idx].id, self.bodies[idx].name.clone());
        self.push_undo();
        self.bodies[idx].name = format!("{name} [A]");
        self.set_curve(idx, left);
        let new_id = self.add_body(
            format!("{name} [B]"),
            BodyKind::Curve3D {
                curve: right,
                closed: false,
            },
        );
        Ok(format!(
            "Split Curve #{id} at t={share:.2} -> #{id} & #{new_id}"
        ))
    }

    pub(crate) fn run_trim_curve(&mut self, json: &str) -> Result<String, String> {
        let (idx, curve) = self.curve_of(json, "id")?;
        let id = self.bodies[idx].id;
        let cutters = json_u64_array(json, "by");
        let others: Vec<NurbsCurve> = self
            .bodies
            .iter()
            .filter(|b| b.id != id && cutters.contains(&b.id))
            .filter_map(|b| match &b.kind {
                BodyKind::Curve3D { curve, .. } => Some(curve.clone()),
                _ => None,
            })
            .collect();
        let mut left =
            edit::trim(&curve, &others, json_f64(json, "t", 0.5).clamp(0.0, 1.0))?.into_iter();
        let name = self.bodies[idx].name.clone();
        self.push_undo();
        match left.next() {
            Some(first) => self.set_curve(idx, first),
            None => return Err("Nothing would be left of the curve".into()),
        }
        for curve in left {
            self.add_body(
                format!("{name} [B]"),
                BodyKind::Curve3D {
                    curve,
                    closed: false,
                },
            );
        }
        Ok(format!("Trimmed {name}"))
    }

    pub(crate) fn run_extend_curve(&mut self, json: &str) -> Result<String, String> {
        let (idx, curve) = self.curve_of(json, "id")?;
        if shape::is_closed(&curve) {
            return Err("A closed curve has no ends".into());
        }
        let length = json_f64(json, "length", 1.0).clamp(1e-3, 1e4);
        let mode = match json_str(json, "shape", "natural").as_str() {
            "line" => CurveExtendMode::Linear,
            "arc" => CurveExtendMode::Circular,
            _ => CurveExtendMode::Natural,
        };
        let side = json_str(json, "end", "end");
        let mut longer = curve;
        for (name, end) in [("start", CurveEnd::Start), ("end", CurveEnd::End)] {
            if side == name || side == "both" {
                longer = extend_curve(&longer, end, length, mode)
                    .map_err(|e| format!("Extend failed: {e}"))?;
            }
        }
        self.push_undo();
        self.set_curve(idx, longer);
        Ok(format!("Extended {} by {length:.2}", self.bodies[idx].name))
    }

    pub(crate) fn run_round_curves(&mut self, json: &str) -> Result<String, String> {
        let radius = json_f64(json, "radius", 0.3).clamp(1e-4, 1e4);
        let mode = match json_str(json, "section", "arc").as_str() {
            "g2" => CurveFilletMode::CurvatureG2 {
                radius,
                form_factor: 1.0,
            },
            _ => CurveFilletMode::CircularG1 { radius },
        };
        Ok(match self.curves_of(json).as_slice() {
            [(id, curve)] => {
                let (curve, n) = edit::round_corners(curve, mode)?;
                let idx = self.find_idx(*id)?;
                self.push_undo();
                self.set_curve(idx, curve);
                format!(
                    "Rounded {n} corner(s) of {} (R={radius:.2})",
                    self.bodies[idx].name
                )
            }
            [(ia, a), (ib, b)] => {
                let [a, round, b] = offset::round_between(a, b, mode)?;
                let (i, j) = (self.find_idx(*ia)?, self.find_idx(*ib)?);
                let whole = json_bool(json, "join", true);
                let one = if whole {
                    let c = join_nurbs_curves(&[&a, &round, &b], 1e-5);
                    Some(c.map_err(|e| format!("The curves could not be joined: {e}"))?)
                } else {
                    None
                };
                self.push_undo();
                if let Some(curve) = one {
                    self.set_curve(i, curve);
                    self.bodies.remove(j);
                } else {
                    self.set_curve(i, a);
                    self.set_curve(j, b);
                    let name = "Corner";
                    self.add_body(
                        name,
                        BodyKind::Curve3D {
                            curve: round,
                            closed: false,
                        },
                    );
                }
                format!("Rounded the corner between #{ia} and #{ib} (R={radius:.2})")
            }
            _ => return Err("Select a curve with corners, or two curves that meet".into()),
        })
    }

    pub(crate) fn run_join_curves(&mut self, json: &str) -> Result<String, String> {
        let ids = target_ids_from_json(json);
        let tol = json_f64(json, "tol", 0.15).clamp(1e-4, 2.0);
        let mut curve_indices = Vec::new();
        let mut curves = Vec::new();
        for id in &ids {
            if let Ok(idx) = self.find_idx(*id)
                && let BodyKind::Curve3D { curve, .. } = &self.bodies[idx].kind
            {
                curve_indices.push(*id);
                curves.push(curve.clone());
            }
        }
        if curves.len() < 2 {
            return Err("Select 2 or more touching 3D Curves to join".into());
        }
        let refs: Vec<&NurbsCurve> = curves.iter().collect();
        let joined =
            join_nurbs_curves(&refs, tol).map_err(|e| format!("Join Curves failed: {e:?}"))?;
        let (t0, t1) = joined.domain();
        let is_closed = (joined.evaluate(t0).point - joined.evaluate(t1).point).length() < tol;
        self.push_undo();
        let new_id = self.add_body(
            "Joined Curve",
            BodyKind::Curve3D {
                curve: joined,
                closed: is_closed,
            },
        );
        self.bodies.retain(|b| !curve_indices.contains(&b.id));
        Ok(format!(
            "Joined {} curves -> {} Curve #{new_id}",
            curve_indices.len(),
            if is_closed { "Closed" } else { "Open" }
        ))
    }

    pub(crate) fn run_flip_curve(&mut self, json: &str) -> Result<String, String> {
        let ids = target_ids_from_json(json);
        let mut flipped = 0usize;
        self.push_undo();
        for id in &ids {
            if let Ok(idx) = self.find_idx(*id)
                && let BodyKind::Curve3D { curve, .. } = &mut self.bodies[idx].kind
            {
                *curve = curve.reverse();
                self.bodies[idx].cache = build_display_cache(&self.bodies[idx].kind);
                flipped += 1;
            }
        }
        if flipped == 0 {
            self.undo_stack.pop();
            self.undo_ops.pop();
            return Err("Select one or more 3D Curves to flip direction".into());
        }
        Ok(format!("Reversed direction of {flipped} 3D Curve(s)"))
    }

    pub(crate) fn run_extract_edge_curve(&mut self, json: &str) -> Result<String, String> {
        let idx = self.find_idx(json_u64(json, "id", 0))?;
        let body = &self.bodies[idx];
        let faces = body.kind.faces();
        let edges = json_usize_array(json, "edges");
        // A surface that is followed may not have been drawn yet as it is now.
        let now = json_bool(json, "live", false).then(|| build_display_cache(&body.kind));
        let all = &now.as_ref().unwrap_or(&body.cache).edges_meta;
        // The place on the surface still says which edge it is when the edges are others.
        let place = json_f64_array(json, "at");
        let there = |m: &EdgeMeta| match place[..] {
            [face, u, v] if m.face_index == face as usize => (m.at - DVec2::new(u, v)).length(),
            _ => f64::INFINITY,
        };
        let picked: Vec<&EdgeMeta> = match place.len() {
            3 => (all.iter())
                .min_by(|a, b| there(a).total_cmp(&there(b)))
                .filter(|m| there(m).is_finite())
                .into_iter()
                .collect(),
            _ => (edges.iter())
                .filter_map(|e| all.iter().find(|m| m.edge_index == *e))
                .collect(),
        };
        let curves: Vec<NurbsCurve> = (picked.into_iter())
            .map(|e| edge_curve(&faces, e))
            .collect::<Result<_, _>>()
            .map_err(|e| e.to_string())?;
        if curves.is_empty() {
            return Err("Select one or more edges of a surface".into());
        }
        // Edges that follow one another become one curve.
        let near = (body.cache.aabb_max - body.cache.aabb_min).length() * 1e-4;
        let joined = match curves.as_slice() {
            [one] => Ok(one.clone()),
            _ => join_nurbs_curves(&curves.iter().collect::<Vec<_>>(), near),
        };
        let curves = joined.map_or(curves, |c| vec![c]);
        let name = format!("{} Edge", body.name);
        let n = curves.len();
        self.push_undo();
        for curve in curves {
            let closed = shape::is_closed(&curve);
            self.add_body(name.clone(), BodyKind::Curve3D { curve, closed });
        }
        Ok(format!("Made {n} curve(s) from {} edge(s)", edges.len()))
    }

    pub(crate) fn run_offset_curve(&mut self, json: &str) -> Result<String, String> {
        let (idx, curve) = self.curve_of(json, "id")?;
        let distance = json_f64(json, "distance", 0.4).clamp(-1e4, 1e4);
        if distance.abs() < 1e-6 {
            return Err("The distance must not be zero".into());
        }
        let curve = offset::offset(&curve, distance).map_err(|e| format!("Offset failed: {e}"))?;
        let closed = shape::is_closed(&curve);
        let (id, name) = (
            self.bodies[idx].id,
            format!("{} Offset {distance:+.2}", self.bodies[idx].name),
        );
        self.push_undo();
        let new_id = self.add_body(name, BodyKind::Curve3D { curve, closed });
        Ok(format!(
            "Offset Curve #{id} by {distance:+.2} -> Curve #{new_id}"
        ))
    }

    pub(crate) fn run_bridge_curves(&mut self, json: &str) -> Result<String, String> {
        let [(ia, a), (ib, b)] = &self.curves_of(json)[..] else {
            return Err("Click two curves".into());
        };
        let level = match json_str(json, "continuity", "G2").as_str() {
            "G0" => CurveContinuity::G0,
            "G1" => CurveContinuity::G1,
            "G3" => CurveContinuity::G3,
            _ => CurveContinuity::G2,
        };
        let strength = json_f64(json, "strength", 1.0).clamp(0.1, 5.0);
        let curve =
            edit::bridge(a, b, level, strength).map_err(|e| format!("Bridge failed: {e}"))?;
        let text = format!("between #{ia} and #{ib} ({level:?})");
        self.push_undo();
        let id = self.add_body(
            "Bridge",
            BodyKind::Curve3D {
                curve,
                closed: false,
            },
        );
        Ok(format!("Made Curve #{id} {text}"))
    }

    pub(crate) fn run_rebuild_curve(&mut self, json: &str) -> Result<String, String> {
        let (idx, curve) = self.curve_of(json, "id")?;
        let degree = json_usize(json, "degree", 3).clamp(1, 9);
        let spans = json_usize(json, "spans", 6).clamp(1, 64);
        let r = rebuild_curve(&curve, degree, spans, Parameterization::ChordLength)
            .map_err(|e| format!("Rebuild failed: {e}"))?;
        self.push_undo();
        self.set_curve(idx, r.curve);
        let name = &self.bodies[idx].name;
        Ok(format!(
            "Rebuilt {name} (degree {degree}, {spans} spans, off by {})",
            off(r.max_position_deviation)
        ))
    }

    pub(crate) fn run_move_cv(&mut self, json: &str) -> Result<String, String> {
        let id = json_u64(json, "id", 0);
        let mut cv_indices = json_usize_array(json, "cv_indices");
        if cv_indices.is_empty() {
            cv_indices.push(json_usize(json, "cv_index", 0));
        } else {
            cv_indices.sort_unstable();
            cv_indices.dedup();
        }
        let push = Push::read(json);
        let idx = self.find_idx(id)?;
        let kind = &self.bodies[idx].kind;
        if matches!(kind, BodyKind::PolygonMesh { .. }) {
            return Err("A mesh has no control points".into());
        }
        let field = PointField::of(kind);
        if let Some(none) = cv_indices.iter().find(|i| **i >= field.len()) {
            return Err(format!("There is no control point {none}"));
        }
        if push.axis == ModalAxis::AlongV && !field.is_surface() {
            return Err("A curve has no second direction".into());
        }
        let mut moves = field.moves(&cv_indices, &push);
        let closed = matches!(kind, BodyKind::Curve3D { closed: true, .. });
        if closed {
            // Both ends of a closed curve go with one of them.
            let last = field.len() - 1;
            if moves.iter().any(|m| m.0 == 0) {
                moves.retain(|m| m.0 != last || last == 0);
            }
        }
        self.push_undo();
        for (i, by) in &moves {
            self.bodies[idx].kind.move_cv(*i, *by)?;
        }
        self.bodies[idx].cache = build_display_cache(&self.bodies[idx].kind);
        let far = moves.iter().map(|m| m.1.length()).fold(0.0, f64::max);
        let what = if cv_indices.len() == 1 {
            format!("Moved point {}", cv_indices[0])
        } else {
            format!("Moved {} points", cv_indices.len())
        };
        let with = moves.len().saturating_sub(cv_indices.len());
        Ok(if with > 0 && push.soft > 0 {
            format!("{what} by {far:.3}, {with} around go along")
        } else {
            format!("{what} by {far:.3}")
        })
    }
}
