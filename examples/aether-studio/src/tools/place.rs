//! Placing new things in the view, and the handles to change them.

use eframe::egui::{self, CursorIcon, Modifiers, Pos2, Rect};
use kernel_geom::{
    EdgeSide, NurbsSurface, ParametricCurve, ParametricSurface, TrimmedNurbsSurface,
};
use kernel_math::{DVec2, DVec3};

use crate::app::options::CreateTool;
use crate::app::state::StudioApp;
use crate::document::json::json_f64;
use crate::document::state::SceneBody;
use crate::objects::kind::BodyKind;
use crate::selection::pick::{pick_curve_body, pick_surface_point};
use crate::tools::live_handles::Handle;
use crate::view::camera::project_to_screen;
use crate::view::snap::{MeasurePoint, MeasureSnapKind, snap_3d_object_point};

/// A place on a face that no trim cuts away, near its middle, and the normal there.
fn middle_of(face: &TrimmedNurbsSurface) -> Option<(DVec3, DVec3)> {
    let ((u0, u1), (v0, v1)) = (face.surface.domain_u(), face.surface.domain_v());
    let places = [0.5, 0.35, 0.65, 0.2, 0.8, 0.05, 0.95];
    let at = (places.iter())
        .flat_map(|s| places.map(|t| DVec2::new(u0 + (u1 - u0) * s, v0 + (v1 - v0) * t)))
        .find(|uv| face.contains_uv(uv.x, uv.y))?;
    let e = face.surface.evaluate(at.x, at.y);
    let normal = e.du.cross(e.dv);
    (normal.length() > 1e-12).then(|| (e.point, normal.normalize()))
}

/// The middle of an edge, and the direction in which the surface goes on there.
fn way_out(s: &NurbsSurface, side: EdgeSide) -> Option<(DVec3, DVec3)> {
    let ((u0, u1), (v0, v1)) = (s.domain_u(), s.domain_v());
    let (u, v) = (0.5 * (u0 + u1), 0.5 * (v0 + v1));
    let (at, way) = match side {
        EdgeSide::U0 => (s.evaluate(u0, v), -s.evaluate(u0, v).du),
        EdgeSide::U1 => (s.evaluate(u1, v), s.evaluate(u1, v).du),
        EdgeSide::V0 => (s.evaluate(u, v0), -s.evaluate(u, v0).dv),
        EdgeSide::V1 => (s.evaluate(u, v1), s.evaluate(u, v1).dv),
    };
    (way.length() > 1e-9).then(|| (at.point, way.normalize()))
}

impl StudioApp {
    /// Lets what `tool` makes follow the cursor from the start.
    pub fn start_placing(&mut self, tool: CreateTool) {
        self.place_on_canvas = tool.is_placed();
        if self.place_on_canvas {
            self.place_from = self.cplane.as_ref().map_or(DVec3::ZERO, |cp| cp.origin);
            self.set_pos(Some(tool), self.place_from);
        }
        self.drawn = Default::default();
        self.params.curve_closed = false;
        self.params.trim_at = None;
        self.params.trim_piece = None;
    }

    /// The directions of the plane that a curve is drawn on.
    fn curve_axes(&self) -> [DVec3; 2] {
        match (self.changed_json(), &self.cplane) {
            (Some(json), _) => ["u", "v"].map(|a| {
                let rest = if a == "u" { DVec3::X } else { DVec3::Y };
                let at = |axis: &str, or: f64| json_f64(&json, &format!("{a}{axis}"), or);
                DVec3::new(at("x", rest.x), at("y", rest.y), at("z", rest.z))
            }),
            _ if self.drawn.axes.is_some() => self
                .drawn
                .axes
                .map_or([DVec3::X, DVec3::Y], |[u, v, _]| [u, v]),
            (None, Some(cp)) => [cp.u, cp.v],
            _ => [DVec3::X, DVec3::Y],
        }
    }

    /// The handles of a creation tool that has measures to drag.
    pub fn create_handles(&self, tool: CreateTool) -> Vec<Handle> {
        if self.place_on_canvas || (tool.is_curve() && self.is_by_points()) {
            return Vec::new();
        }
        let (p, at) = (&self.params, self.pos());
        let [u, v] = self.curve_axes();
        // Both ends move, so that the measure grows twice as fast.
        let wide = |id, half: DVec3| Handle::along(id, at + half, half, 2.0);
        let out = |id, tip: DVec3, dir: DVec3| Handle::along(id, tip, dir, 1.0);
        let up = |h: f64| DVec3::Z * h;
        match tool {
            CreateTool::Box => vec![
                Handle::along(
                    "w",
                    at + DVec3::X * (p.box_w * 0.5) + up(p.box_h * 0.5),
                    DVec3::X,
                    2.0,
                ),
                Handle::along(
                    "d",
                    at - DVec3::Y * (p.box_d * 0.5) + up(p.box_h * 0.5),
                    -DVec3::Y,
                    2.0,
                ),
                out("h", at + up(p.box_h), DVec3::Z),
            ],
            CreateTool::Cylinder => vec![
                out("r", at + DVec3::X * p.cyl_r + up(p.cyl_h * 0.5), DVec3::X),
                out("h", at + up(p.cyl_h), DVec3::Z),
            ],
            CreateTool::Sphere => vec![out("r", at + DVec3::X * p.sph_r, DVec3::X)],
            CreateTool::CurveSpline => vec![wide("len", u * (p.curve_len * 0.5))],
            CreateTool::CurveCircle => vec![out("r", at + u * p.curve_r, u)],
            CreateTool::CurveSlot => vec![
                wide("len", u * (p.curve_len * 0.5)),
                wide("w", v * (p.curve_w * 0.5)),
            ],
            CreateTool::CurveLine => match p.curve_subkind.as_str() {
                "arc" | "helix" => vec![out("r", at + u * p.curve_r, u)],
                "ellipse" => vec![
                    out("r", at + u * p.curve_r, u),
                    out("r2", at + v * p.curve_r2, v),
                ],
                "polygon" => {
                    let turn = if p.curve_measure == "sides" {
                        std::f64::consts::PI / p.curve_sides as f64
                    } else {
                        0.0
                    };
                    let dir = u * turn.cos() + v * turn.sin();
                    vec![out("r", at + dir * p.curve_r, dir)]
                }
                "line" => vec![wide("len", u * (p.curve_len * 0.5))],
                _ => vec![
                    wide("w", u * (p.rect_w * 0.5)),
                    wide("h", v * (p.rect_h * 0.5)),
                ],
            },
            CreateTool::Loft | CreateTool::Sweep => {
                let (ends, strength, ids) = match tool {
                    CreateTool::Loft => (
                        &p.loft_ends[..],
                        &p.loft_pull[..],
                        ["start_pull", "end_pull"],
                    ),
                    _ => (
                        &p.sweep_from[..],
                        &p.sweep_pull[..],
                        ["rail_1_pull", "rail_2_pull"],
                    ),
                };
                let middles: Vec<DVec3> = (self.create_ids(tool).iter())
                    .filter_map(|id| match &self.doc.body(*id)?.kind {
                        BodyKind::Curve3D { curve, .. } => {
                            let (a, b) = curve.domain();
                            Some(curve.evaluate(0.5 * (a + b)).point)
                        }
                        _ => None,
                    })
                    .collect();
                let [first, second, before, last] = match middles.as_slice() {
                    // The rails of a sweep.
                    [a, b, _, ..] if tool == CreateTool::Sweep => [*a, *b, *a, *b],
                    _ if tool == CreateTool::Sweep => return Vec::new(),
                    [a, b] => [*a, *b, *a, *b],
                    [a, b, .., c, d] => [*a, *b, *c, *d],
                    [a, b, c] => [*a, *b, *b, *c],
                    _ => return Vec::new(),
                };
                let pull = |k: usize, id, from: DVec3, to: DVec3| {
                    let way = (to - from) / 3.0;
                    let handle = Handle::along(
                        id,
                        from + way * strength[k],
                        way,
                        1.0 / way.length().max(1e-9),
                    );
                    (ends[k] != "free").then_some(Handle {
                        foot: Some(from),
                        ..handle
                    })
                };
                [
                    pull(0, ids[0], first, second),
                    pull(1, ids[1], last, before),
                ]
                .into_iter()
                .flatten()
                .collect()
            }
            CreateTool::SurfaceCurves | CreateTool::DivideSurface => {
                let id = self.create_ids(tool).first().copied();
                let faces = id.and_then(|id| self.doc.body(id)).map(|b| b.kind.faces());
                let face = faces.and_then(|f| f.into_iter().nth(p.face.checked_sub(1)?));
                let Some(s) = face.map(|f| f.surface) else {
                    return Vec::new();
                };
                let ((u0, u1), (v0, v1)) = (s.domain_u(), s.domain_v());
                let [x, y] = p.line_at;
                let on = |x: f64, y: f64| s.evaluate(u0 + (u1 - u0) * x, v0 + (v1 - v0) * y);
                let slide = |id, at: DVec3, way: DVec3| {
                    Handle::along(id, at, way, 1.0 / way.length().max(1e-9))
                };
                // Two lines have their handles beside the place where they cross.
                let beside = |t: f64| match p.line_way == "both" {
                    true if t < 0.5 => t + 0.25,
                    true => t - 0.25,
                    false => t,
                };
                let mut out = Vec::new();
                if p.line_way != "v" {
                    let at = on(beside(x), y);
                    out.push(slide("at_v", at.point, at.dv * (v1 - v0)));
                }
                if p.line_way != "u" {
                    let at = on(x, beside(y));
                    out.push(slide("at_u", at.point, at.du * (u1 - u0)));
                }
                out
            }
            CreateTool::ExtendSurface => {
                let body = self.create_ids(tool).first().copied();
                let body = self.doc.bodies.iter().find(|b| Some(b.id) == body);
                let handle = body.and_then(|b| {
                    let edge = self.edge_to_change(b)?;
                    let faces = b.kind.faces();
                    let face = faces.get(edge.face_index)?;
                    let (u, v) = (face.surface.domain_u(), face.surface.domain_v());
                    let (at, way) = match edge.side {
                        Some(side) => way_out(&face.surface, side)?,
                        None => face.way_out(DVec2::new(
                            u.0 + (u.1 - u.0) * edge.at.x,
                            v.0 + (v.1 - v.0) * edge.at.y,
                        ))?,
                    };
                    Some(Handle {
                        foot: Some(at),
                        ..out("length", at + way * p.grow_len, way)
                    })
                });
                handle.into_iter().collect()
            }
            CreateTool::Thicken | CreateTool::OffsetSurface => {
                let body = self.create_ids(tool).first().copied();
                let faces = body.and_then(|id| Some(self.doc.body(id)?.kind.faces()));
                let middle = faces.and_then(|f| middle_of(f.first()?));
                let handle = middle.map(|(at, normal)| {
                    let (id, value, tip, scale) = match (tool, p.thicken_side.as_str()) {
                        (CreateTool::OffsetSurface, _) => {
                            ("distance", p.offset_by, normal * p.offset_by, 1.0)
                        }
                        (_, "front") => ("thickness", p.thicken_val, normal * p.thicken_val, 1.0),
                        (_, "back") => ("thickness", p.thicken_val, -normal * p.thicken_val, 1.0),
                        // Both sides move, so that the measure grows twice as fast.
                        _ => {
                            let half = normal * (0.5 * p.thicken_val);
                            ("thickness", p.thicken_val, half, 2.0)
                        }
                    };
                    let dir = if value < 0.0 { -tip } else { tip };
                    Handle {
                        foot: Some(at),
                        ..Handle::along(id, at + tip, dir, scale)
                    }
                });
                handle.into_iter().collect()
            }
            CreateTool::Array if !p.array_radial && !self.create_ids(tool).is_empty() => {
                let c = self.compute_selection_pivot(&self.create_ids(tool));
                let step = [
                    ("dx", DVec3::X, p.array_step),
                    ("dy", DVec3::Y, p.array_dy),
                    ("dz", DVec3::Z, p.array_dz),
                ];
                // Each from the end of the one before, so that none lies on another.
                let mut from = c;
                let mut handles = Vec::new();
                for (id, dir, d) in step {
                    if d.abs() > 1e-6 {
                        from += dir * d;
                        handles.push(Handle {
                            foot: Some(from - dir * d),
                            ..out(id, from, dir)
                        });
                    }
                }
                handles
            }
            _ => Vec::new(),
        }
    }

    /// The place on a curve that the cursor is at, from 0 to 1.
    fn curve_under(&self, rect: Rect, pos: Pos2) -> Option<(u64, f64)> {
        let id = pick_curve_body(&self.doc, &self.last_vp, rect, pos)?;
        let BodyKind::Curve3D { curve, .. } = &self.doc.bodies.iter().find(|b| b.id == id)?.kind
        else {
            return None;
        };
        let (from, to) = curve.domain();
        let far = |t: f64| {
            let p = curve.evaluate(from + (to - from) * t).point;
            project_to_screen(p, &self.last_vp, rect)
                .map_or(f32::INFINITY, |(at, _)| at.distance(pos))
        };
        let steps = 40 * curve.control_points_hom().len().max(8);
        let at = (0..=steps)
            .map(|i| i as f64 / steps as f64)
            .min_by(|a, b| far(*a).total_cmp(&far(*b)))?;
        Some((id, at))
    }

    /// Cuts off the piece of a curve that the cursor points at. All other visible curves limit it.
    pub(crate) fn trim_json(&self) -> Option<(Vec<u64>, String)> {
        let (id, at) = self.params.trim_at?;
        let is_curve =
            |b: &&SceneBody| matches!(b.kind, BodyKind::Curve3D { .. }) && self.doc.shown(b);
        let by: Vec<u64> = self
            .doc
            .bodies
            .iter()
            .filter(is_curve)
            .map(|b| b.id)
            .filter(|b| *b != id)
            .collect();
        let json = format!(
            r#"{{"op":"trim_curve","id":{id},"by":{},"t":{at:.6}}}"#,
            Self::ids_json(&by)
        );
        // The preview needs the curves that limit it too.
        Some((std::iter::once(id).chain(by).collect(), json))
    }

    /// Shows what would be cut off under the cursor, and cuts it with a click. Goes on until Esc.
    pub fn trim_with_pointer(
        &mut self,
        ctx: &egui::Context,
        rect: Rect,
        resp: &egui::Response,
        pos: Pos2,
    ) -> bool {
        if resp.dragged() || !resp.hovered() {
            return false;
        }
        ctx.set_cursor_icon(CursorIcon::Crosshair);
        // Where the preview hides the curve it is still found, so that it does not flicker.
        self.params.trim_at = self.curve_under(rect, pos);
        if resp.clicked_by(egui::PointerButton::Primary) {
            match self.trim_json() {
                Some((_, json)) => {
                    self.exec_cmd(&json, false);
                    self.params.trim_at = None;
                }
                None => self.set_toast("Point at a curve", true),
            }
            return true;
        }
        false
    }

    /// The point that the cursor means: a corner or middle nearby, a surface, or else the floor.
    fn point_under(&self, rect: Rect, pos: Pos2) -> Option<MeasurePoint> {
        let mut snap = self.snap.clone();
        snap.enabled ^= self.snap_switched;
        let on_bodies = crate::view::snap::SnapSettings {
            snap_grid: false,
            ..snap.clone()
        };
        if let Some(pt) = snap_3d_object_point(
            &self.doc,
            &self.cam,
            &self.last_vp,
            rect,
            pos,
            &on_bodies,
            None,
        ) {
            return Some(pt);
        }
        if let Some(p) = pick_surface_point(&self.doc, &self.cam, rect, pos) {
            let round = |v: f64| (v * 1e3).round() / 1e3;
            let pos = DVec3::new(round(p.x), round(p.y), round(p.z));
            return Some(MeasurePoint {
                pos,
                kind: MeasureSnapKind::Surface,
            });
        }
        let (o, u, v, n) = self
            .cplane
            .as_ref()
            .map_or((DVec3::ZERO, DVec3::X, DVec3::Y, DVec3::Z), |c| {
                (c.origin, c.u, c.v, c.n)
            });
        let (from, dir) = self.cam.ray(rect, pos);
        let t = (o - from).dot(n) / dir.dot(n);
        (t > 0.0 && t < 1e4).then(|| {
            let d = from + dir * t - o;
            let [a, b] = [u, v].map(|axis| {
                let d = d.dot(axis);
                if snap.snap_grid {
                    snap.quantize_linear(d, false)
                } else {
                    d
                }
            });
            MeasurePoint {
                pos: o + u * a + v * b,
                kind: MeasureSnapKind::Grid,
            }
        })
    }

    /// Lets the new body follow the cursor until a click.
    pub fn place_with_pointer(
        &mut self,
        ctx: &egui::Context,
        rect: Rect,
        resp: &egui::Response,
        pos: Pos2,
        mods: Modifiers,
    ) {
        if !resp.hovered() {
            return;
        }
        ctx.set_cursor_icon(CursorIcon::Crosshair);
        self.active_snap_pt = self.point_under(rect, pos);
        if let Some(pt) = self.active_snap_pt {
            self.set_pos(self.create_tool, pt.pos);
        }
        if resp.clicked_by(egui::PointerButton::Primary) && self.active_snap_pt.take().is_some() {
            let tool = self.create_tool;
            if mods.shift {
                self.confirm_live_command();
                if let Some(tool) = tool.filter(|_| self.create_tool.is_none()) {
                    self.open_tool(tool);
                }
            } else {
                self.place_on_canvas = false;
            }
        }
    }

    /// Puts the body back while the cursor is on its way through the dialog.
    pub fn unplace(&mut self) {
        if self.place_on_canvas {
            self.active_snap_pt = None;
            if !self.is_drawing() {
                self.set_pos(self.create_tool, self.place_from);
            }
        }
    }
}
