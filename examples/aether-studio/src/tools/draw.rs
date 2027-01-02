//! Drawing curves straight into the scene.
//!
//! Each click adds a point and the last one finishes the curve, which is then an object like any
//! other. The tool stays open for the next curve. The points are turned into the same options that
//! the dialog has, so that the number under the cursor can be typed as well.

use eframe::egui::{self, CursorIcon, Modifiers, Pos2, Rect, Vec2};
use kernel_math::DVec3;

use crate::app::options::CreateTool;
use crate::app::state::StudioApp;
use crate::document::json::json_find_val;
use crate::selection::pick::pick_surface_point;
use crate::tools::param::length_text;
use crate::ui::theme::font;
use crate::ui::theme::{GOLD, StudioTheme};
use crate::view::camera::project_to_screen;
use crate::view::snap::{MeasurePoint, MeasureSnapKind, SnapSettings, snap_3d_object_point};

/// The curve that is being drawn.
#[derive(Debug, Clone, Default)]
pub struct Drawn {
    /// The places clicked so far.
    pub points: Vec<DVec3>,
    /// Where the cursor is.
    pub to: Option<DVec3>,
    /// The two directions and the normal of the plane that is drawn on.
    pub on: Option<[DVec3; 3]>,
    /// Those of the curve itself, which may be turned towards the cursor.
    pub axes: Option<[DVec3; 3]>,
    /// Where the last click was.
    click: Option<Pos2>,
}

impl Drawn {
    fn all(&self) -> Vec<DVec3> {
        self.points.iter().copied().chain(self.to).collect()
    }
}

/// How many clicks a curve takes. `None` if it goes on until it is ended.
fn clicks(kind: &str) -> Option<usize> {
    match kind {
        "polyline" | "spline" => None,
        "line" | "circle" | "rect" | "polygon" => Some(2),
        _ => Some(3),
    }
}

impl StudioApp {
    /// The curve that the open tool makes, by its name in the command.
    pub fn curve_kind(&self) -> Option<&str> {
        Some(match self.create_tool? {
            CreateTool::CurveSpline => "spline",
            CreateTool::CurveCircle => "circle",
            CreateTool::CurveSlot => "slot",
            CreateTool::CurveLine => &self.params.curve_subkind,
            _ => return None,
        })
    }

    /// Whether clicks in the view draw a curve.
    pub fn is_drawing(&self) -> bool {
        self.place_on_canvas && self.curve_kind().is_some()
    }

    /// Whether the curve runs through given points, instead of having measures.
    pub fn is_by_points(&self) -> bool {
        matches!(self.curve_kind(), Some("line" | "polyline" | "spline"))
            && match self.changed_json() {
                Some(json) => json_find_val(&json, "points3").is_some(),
                None => self.is_drawing() || !self.drawn.points.is_empty(),
            }
    }

    /// Whether there is enough to show a curve.
    pub fn is_drawn(&self) -> bool {
        let all = self.drawn.all();
        let apart = |a: usize, b: usize| (all[a] - all[b]).length() > 1e-6;
        match self.curve_kind() {
            Some("arc") => all.len() > 2 && apart(0, 1) && apart(1, 2) && apart(0, 2),
            Some(_) => all.len() > 1 && apart(0, 1),
            None => false,
        }
    }

    /// The points of the curve for its command.
    pub fn drawn_points_json(&self) -> Option<String> {
        if !self.is_by_points() || self.changed_json().is_some() {
            return None;
        }
        let mut all = self.drawn.all();
        all.dedup_by(|a, b| (*a - *b).length() < 1e-9);
        let numbers: Vec<_> = all
            .iter()
            .flat_map(|p| [p.x, p.y, p.z])
            .map(|v| format!("{v:?}"))
            .collect();
        (all.len() > 1).then(|| format!("[{}]", numbers.join(",")))
    }

    /// What to do next, for the dialog.
    pub fn draw_hint(&self) -> &'static str {
        let n = self.drawn.points.len();
        match (self.curve_kind().unwrap_or(""), n) {
            ("line", 0) => "Click the start. Esc ends the tool.",
            ("line", _) => "Click the end, or type the length. Shift keeps to 45° steps.",
            ("polyline" | "spline", 0) => "Click point after point. Esc ends the tool.",
            ("polyline" | "spline", 1) => "Click the next point. Shift keeps to 45° steps.",
            ("polyline" | "spline", _) => {
                "Enter or right-click ends it, a click on the first point closes it. Backspace takes one back."
            }
            ("circle" | "polygon" | "ellipse" | "helix", 0) => {
                "Click the middle. Esc ends the tool."
            }
            ("circle", _) => "Click for the radius, or type it.",
            ("polygon", _) => "Click for the radius, or type it. N sets the number of sides.",
            ("ellipse" | "helix", 1) => "Click for the radius.",
            ("ellipse", _) => "Click for the other radius.",
            ("helix", _) => "Click for the height.",
            ("rect", 0) => "Click a corner. Esc ends the tool.",
            ("rect", _) => "Click the opposite corner.",
            ("arc", 0) => "Click the start. Esc ends the tool.",
            ("arc", 1) => "Click the end.",
            ("arc", _) => "Click a point that it runs through.",
            (_, 0) => "Click the middle of one end. Esc ends the tool.",
            (_, 1) => "Click the middle of the other end.",
            _ => "Click for the width.",
        }
    }

    /// The middle and the directions of the plane that new curves are drawn on: the construction
    /// plane, or else the floor. Where that is seen from its edge, the upright plane in view.
    fn draw_plane(&self, rect: Rect) -> (DVec3, [DVec3; 3]) {
        if let Some(c) = &self.cplane {
            return (c.origin, [c.u, c.v, c.n]);
        }
        let (_, dir) = self.cam.ray(rect, rect.center());
        let axes = match dir {
            d if d.z.abs() > 0.15 => [DVec3::X, DVec3::Y, DVec3::Z],
            d if d.x.abs() > d.y.abs() => [DVec3::Y, DVec3::Z, DVec3::X],
            _ => [DVec3::X, DVec3::Z, -DVec3::Y],
        };
        (DVec3::ZERO, axes)
    }

    /// The point that the cursor means for the curve.
    fn draw_point(&self, rect: Rect, pos: Pos2, straight: bool) -> Option<MeasurePoint> {
        let (o, plane) = self.draw_plane(rect);
        let [u, v, n] = self.drawn.on.unwrap_or(plane);
        let (from, dir) = self.cam.ray(rect, pos);
        let mut snap = self.snap.clone();
        snap.enabled ^= self.snap_switched;
        let round = |x: f64| {
            if snap.enabled && snap.snap_grid {
                snap.quantize_linear(x, false)
            } else {
                x
            }
        };
        let last = self.drawn.points.last().copied();

        if let (Some("helix"), [middle, _]) = (self.curve_kind(), &self.drawn.points[..]) {
            // The height: the point of the axis nearest to the line of sight.
            let d = *middle - from;
            let (b, c) = (n.dot(dir), 1.0 - n.dot(dir).powi(2));
            let h = (c > 1e-6).then(|| (b * dir.dot(d) - n.dot(d)) / c)?;
            return Some(MeasurePoint {
                pos: *middle + n * round(h),
                kind: MeasureSnapKind::Grid,
            });
        }
        if !straight {
            let first = self
                .drawn
                .points
                .first()
                .filter(|_| self.closes_at(rect, pos));
            if let Some(p) = first {
                return Some(MeasurePoint {
                    pos: *p,
                    kind: MeasureSnapKind::Vertex,
                });
            }
            let on_bodies = SnapSettings {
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
            // Later points stay on the plane of the first one.
            if last.is_none()
                && let Some(p) = pick_surface_point(&self.doc, &self.cam, rect, pos)
            {
                return Some(MeasurePoint {
                    pos: p,
                    kind: MeasureSnapKind::Surface,
                });
            }
        }
        let o = last.map_or(o, |p| o + n * (p - o).dot(n));
        let t = (o - from).dot(n) / dir.dot(n);
        if !(t > 0.0 && t < 1e4) {
            return None;
        }
        let d = from + dir * t - o;
        let mut p = o + u * round(d.dot(u)) + v * round(d.dot(v));
        if let (true, Some(last)) = (straight, last) {
            let d = from + dir * t - last;
            let step = std::f64::consts::FRAC_PI_4;
            let (s, c) = ((d.dot(v).atan2(d.dot(u)) / step).round() * step).sin_cos();
            let along = u * c + v * s;
            p = last + along * round(d.dot(along));
        }
        Some(MeasurePoint {
            pos: p,
            kind: MeasureSnapKind::Grid,
        })
    }

    /// Whether a click here closes the curve.
    fn closes_at(&self, rect: Rect, pos: Pos2) -> bool {
        matches!(self.curve_kind(), Some("polyline" | "spline"))
            && self.drawn.points.len() > 2
            && project_to_screen(self.drawn.points[0], &self.last_vp, rect)
                .is_some_and(|p| p.0.distance(pos) < 12.0)
    }

    /// Sets the options of the curve from its points.
    fn measure_drawn(&mut self) {
        self.drawn.axes = self.drawn.on;
        let all = self.drawn.all();
        let (Some([u, v, n]), Some(&a)) = (self.drawn.axes, all.first()) else {
            return;
        };
        let kind = self.curve_kind().unwrap_or("").to_owned();
        // Turns the plane so that its first direction goes along `d`.
        let turned = |d: DVec3| {
            let d = d - n * d.dot(n);
            if d.length() < 1e-9 {
                [u, v, n]
            } else {
                [d.normalize(), n.cross(d.normalize()), n]
            }
        };
        let in_plane = |d: DVec3| (d - n * d.dot(n)).length();
        let p = &mut self.params;
        let mut middle = a;
        let Some(&b) = all.get(1) else { return };
        match kind.as_str() {
            "line" | "polyline" => p.curve_len = (all[all.len() - 1] - all[all.len() - 2]).length(),
            "circle" => p.curve_r = in_plane(b - a),
            "polygon" => {
                p.curve_r = in_plane(b - a);
                let axes = turned(b - a);
                let turn = if p.curve_measure == "sides" {
                    std::f64::consts::PI / p.curve_sides as f64
                } else {
                    0.0
                };
                // The cursor is at a corner, or at the middle of a side.
                self.drawn.axes = Some(turned(axes[0] * turn.cos() - axes[1] * turn.sin()));
            }
            "rect" => {
                let d = b - a;
                (p.rect_w, p.rect_h) = (d.dot(u).abs(), d.dot(v).abs());
                p.rect_corner = p.rect_corner.min(0.5 * p.rect_w.min(p.rect_h));
                middle = a + u * (0.5 * d.dot(u)) + v * (0.5 * d.dot(v));
            }
            "ellipse" | "helix" => {
                p.curve_r = in_plane(b - a);
                let axes = turned(b - a);
                self.drawn.axes = Some(axes);
                if kind == "helix" {
                    if let Some(c) = all.get(2) {
                        let h = (*c - a).dot(n);
                        if h < 0.0 {
                            // Downwards it turns the same way.
                            self.drawn.axes = Some([axes[0], -axes[1], -n]);
                        }
                        p.curve_pitch = h.abs().max(1e-3) / p.curve_turns;
                    }
                } else {
                    p.curve_r2 = all
                        .get(2)
                        .map_or(0.5 * p.curve_r, |c| (*c - a).dot(axes[1]).abs().max(1e-3));
                }
            }
            "slot" => {
                let axes = turned(b - a);
                let half = all.get(2).map_or(0.15 * in_plane(b - a), |c| {
                    (*c - a).dot(axes[1]).abs().max(1e-3)
                });
                (p.curve_len, p.curve_w) = (in_plane(b - a) + 2.0 * half, 2.0 * half);
                self.drawn.axes = Some(axes);
                middle = (a + b) * 0.5;
            }
            "arc" => {
                let Some(&c) = all.get(2) else { return };
                let (ab, ac) = (b - a, c - a);
                let cross = ab.cross(ac);
                let size = cross.length_squared();
                if size < 1e-12 * ab.length_squared() * ac.length_squared() {
                    return;
                }
                middle = a
                    + (ac * ab.length_squared() - ab * ac.length_squared()).cross(cross)
                        * (0.5 / size);
                // Seen from this side it runs from `a` over `c` to `b` against the clock.
                let n = -cross.normalize();
                let x = (a - middle).normalize();
                let y = n.cross(x);
                p.curve_r = (a - middle).length();
                let end = b - middle;
                p.curve_sweep = end
                    .dot(y)
                    .atan2(end.dot(x))
                    .rem_euclid(std::f64::consts::TAU)
                    .to_degrees();
                self.drawn.axes = Some([x, y, n]);
            }
            _ => {}
        }
        (p.pos_x, p.pos_y, p.pos_z) = (middle.x, middle.y, middle.z);
    }

    /// One frame of drawing with the cursor at `pos`.
    pub fn draw_with_pointer(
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
        self.active_snap_pt = self.draw_point(rect, pos, mods.shift);
        let Some(pt) = self.active_snap_pt else {
            return;
        };
        self.drawn.to = (!self.drawn.points.is_empty()).then_some(pt.pos);
        self.measure_drawn();
        if !resp.clicked_by(egui::PointerButton::Primary) {
            return;
        }
        let again =
            resp.double_clicked() && self.drawn.click.is_some_and(|c| c.distance(pos) < 6.0);
        if again {
            // The second click of a double-click is no new point.
            if clicks(self.curve_kind().unwrap_or("")).is_none() {
                self.end_drawn();
            }
            return;
        }
        if self.closes_at(rect, pos) && !mods.shift {
            self.params.curve_closed = true;
            self.end_drawn();
        } else {
            let plane = self.draw_plane(rect).1;
            self.add_drawn(pt.pos, plane);
        }
        self.drawn.click = Some(pos);
    }

    /// Takes a clicked point, and ends the curve if it was the last one.
    fn add_drawn(&mut self, p: DVec3, plane: [DVec3; 3]) {
        if self
            .drawn
            .points
            .last()
            .is_some_and(|l| (*l - p).length() < 1e-6)
        {
            return;
        }
        if self.drawn.points.is_empty() {
            self.drawn.on = Some(plane);
        }
        self.drawn.points.push(p);
        self.drawn.to = None;
        if clicks(self.curve_kind().unwrap_or("")) == Some(self.drawn.points.len()) {
            self.measure_drawn();
            if self.is_drawn() {
                self.end_drawn();
            } else {
                self.drawn.points.pop();
            }
        }
    }

    /// Makes the curve from the points clicked, and waits for the next one. With nothing to make,
    /// the tool closes.
    pub fn end_drawn(&mut self) {
        if self.is_by_points() {
            self.drawn.to = None;
        }
        if self.is_drawn() {
            self.make_drawn();
        } else {
            self.create_tool = None;
            self.place_on_canvas = false;
            self.active_snap_pt = None;
            self.drawn = Drawn::default();
        }
    }

    fn make_drawn(&mut self) {
        let Some(tool) = self.create_tool else { return };
        self.place_on_canvas = false;
        self.confirm_live_command();
        if self.create_tool.is_none() {
            self.open_tool(tool);
        }
        self.place_on_canvas = true;
    }

    /// Takes the last point back. `false` if there is none.
    pub fn undo_drawn(&mut self) -> bool {
        self.drawn.to = None;
        self.drawn.points.pop().is_some()
    }

    /// Takes over a number typed while the cursor draws.
    pub fn typed_while_drawing(&mut self, id: &str, v: f64) {
        if id == "len" && self.is_by_points() {
            // The cursor only gives the direction.
            if let (Some(&last), Some(to)) = (self.drawn.points.last(), self.drawn.to)
                && (to - last).length() > 1e-9
                && v > 1e-6
            {
                self.add_drawn(
                    last + (to - last).normalize() * v,
                    [DVec3::X, DVec3::Y, DVec3::Z],
                );
            }
            return;
        }
        self.set_command_value(id, v);
        if !matches!(id, "r" | "r2" | "len" | "w" | "h" | "pitch" | "sweep_deg")
            || self.drawn.points.is_empty()
        {
            return;
        }
        if clicks(self.curve_kind().unwrap_or("")) == Some(2) && id == "r" {
            self.make_drawn();
        } else if self.is_drawn() {
            // The other measures stay as they are too, and can be typed next.
            self.place_on_canvas = false;
            self.active_snap_pt = None;
        }
    }

    /// The points clicked and the measure at the cursor.
    pub fn paint_drawn(&self, painter: &egui::Painter, rect: Rect, theme: &StudioTheme) {
        if !self.is_drawing() {
            return;
        }
        let screen = |p: DVec3| project_to_screen(p, &self.last_vp, rect).map(|p| p.0);
        for p in self.drawn.points.iter().filter_map(|p| screen(*p)) {
            painter.circle_filled(p, 5.0, egui::Color32::from_rgb(8, 12, 20));
            painter.circle_filled(p, 3.4, GOLD);
        }
        let (Some(to), true) = (self.drawn.to.and_then(screen), self.is_drawn()) else {
            return;
        };
        let p = &self.params;
        let len = |v: f64| length_text(v, self.eng.unit);
        let text = match self.curve_kind().unwrap_or("") {
            "rect" => format!("{} × {}", len(p.rect_w), len(p.rect_h)),
            "arc" => format!("R {}  {:.1}°", len(p.curve_r), p.curve_sweep),
            "ellipse" if self.drawn.points.len() > 1 => {
                format!("{} × {}", len(p.curve_r), len(p.curve_r2))
            }
            "helix" if self.drawn.points.len() > 1 => {
                format!("H {}", len(p.curve_pitch * p.curve_turns))
            }
            "slot" if self.drawn.points.len() > 1 => format!("W {}", len(p.curve_w)),
            "circle" | "polygon" | "ellipse" | "helix" => format!("R {}", len(p.curve_r)),
            _ => {
                let from = self.drawn.points[self.drawn.points.len() - 1];
                self.drawn
                    .to
                    .map_or_else(String::new, |t| len((t - from).length()))
            }
        };
        let galley = painter.layout_no_wrap(text, egui::FontId::monospace(font::TEXT), theme.text);
        let chip = Rect::from_min_size(
            to + Vec2::new(16.0, 12.0),
            galley.size() + Vec2::new(14.0, 8.0),
        );
        let edge = egui::Stroke::new(1.2, theme.divider);
        painter.rect(
            chip,
            egui::CornerRadius::same(6),
            theme.panel_bg,
            edge,
            egui::StrokeKind::Inside,
        );
        painter.galley(chip.min + Vec2::new(7.0, 4.0), galley, theme.text);
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::objects::kind::BodyKind;
    use eframe::egui::{Event, Key, PointerButton};
    use kernel_geom::{NurbsCurve, ParametricCurve};

    const VIEW: Rect = Rect {
        min: Pos2::ZERO,
        max: Pos2::new(1000.0, 800.0),
    };

    struct Trial {
        app: StudioApp,
        ctx: egui::Context,
    }

    impl Trial {
        fn new() -> Self {
            let mut app = StudioApp::new_headless();
            app.exec_cmd(r#"{"op":"preset","preset":"empty"}"#, false);
            let mut trial = Self {
                app,
                ctx: egui::Context::default(),
            };
            trial.frame(vec![], Modifiers::NONE);
            trial
        }

        fn frame(&mut self, events: Vec<Event>, modifiers: Modifiers) {
            let events = [vec![Event::ModifiersChanged(modifiers)], events].concat();
            let input = egui::RawInput {
                screen_rect: Some(VIEW),
                events,
                ..Default::default()
            };
            let app = &mut self.app;
            let mut out = self.ctx.run_ui(input, |ui| {
                let resp = ui.allocate_rect(VIEW, egui::Sense::click_and_drag());
                app.live_command_keys(ui.ctx());
                app.live_command_pointer(ui.ctx(), VIEW, &resp);
            });
            out.textures_delta.clear();
            app.build_viewport_frame(VIEW);
        }

        fn open(&mut self, kind: &str) {
            self.app.run_action(&format!("tool_{kind}"));
            assert!(self.app.is_drawing());
        }

        fn at(&self, p: DVec3) -> Pos2 {
            project_to_screen(p, &self.app.last_vp, VIEW).unwrap().0
        }

        fn hover(&mut self, p: [f64; 3]) {
            let pos = self.at(DVec3::new(p[0], p[1], p[2]));
            self.frame(vec![Event::PointerMoved(pos)], Modifiers::NONE);
            self.frame(vec![Event::PointerMoved(pos)], Modifiers::NONE);
        }

        fn click(&mut self, p: [f64; 3]) {
            self.hover(p);
            let pos = self.at(DVec3::new(p[0], p[1], p[2]));
            for pressed in [true, false] {
                let button = PointerButton::Primary;
                self.frame(
                    vec![Event::PointerButton {
                        pos,
                        button,
                        pressed,
                        modifiers: Modifiers::NONE,
                    }],
                    Modifiers::NONE,
                );
            }
        }

        fn keys(&mut self, text: &str, key: Key) {
            let press = Event::Key {
                key,
                physical_key: None,
                pressed: true,
                repeat: false,
                modifiers: Modifiers::NONE,
            };
            self.frame(vec![Event::Text(text.into()), press], Modifiers::NONE);
        }

        fn curves(&self) -> Vec<(&NurbsCurve, bool)> {
            fn curve(k: &BodyKind) -> Option<(&NurbsCurve, bool)> {
                if let BodyKind::Curve3D { curve, closed } = k {
                    Some((curve, *closed))
                } else {
                    None
                }
            }
            self.app
                .doc
                .bodies
                .iter()
                .filter_map(|b| curve(&b.kind))
                .collect()
        }

        /// The last curve, and how far these points are from it at most.
        fn last(&self, through: &[[f64; 3]]) -> (NurbsCurve, bool, f64) {
            let (curve, closed) = *self
                .curves()
                .last()
                .unwrap_or_else(|| panic!("{}", self.app.toast));
            let (a, b) = curve.domain();
            let on: Vec<_> = (0..=20_000)
                .map(|i| curve.evaluate(a + (b - a) * f64::from(i) / 2e4).point)
                .collect();
            let away = |p: &[f64; 3]| {
                on.iter()
                    .map(|q| (*q - DVec3::new(p[0], p[1], p[2])).length())
                    .fold(f64::MAX, f64::min)
            };
            (
                curve.clone(),
                closed,
                through.iter().map(away).fold(0.0, f64::max),
            )
        }
    }

    #[test]
    fn every_curve_is_drawn_by_clicks_and_is_an_object_of_its_own() {
        let (o, x, y) = ([0.0; 3], [2.0, 0.0, 0.0], [0.0, 2.0, 0.0]);
        // The clicks, points that the curve must run through, and whether it is closed.
        type Case<'a> = (&'a str, &'a [[f64; 3]], &'a [[f64; 3]], bool);
        let cases: [Case<'_>; 8] = [
            (
                "line",
                &[o, [2.0, 1.0, 0.0]],
                &[o, [1.0, 0.5, 0.0], [2.0, 1.0, 0.0]],
                false,
            ),
            ("circle", &[o, x], &[x, y, [-2.0, 0.0, 0.0]], true),
            (
                "rect",
                &[[-1.0, -1.0, 0.0], [2.0, 1.0, 0.0]],
                &[[-1.0, 1.0, 0.0], [2.0, -1.0, 0.0], [0.0, 1.0, 0.0]],
                true,
            ),
            ("polygon", &[o, y], &[y, [0.0, -2.0, 0.0]], true),
            (
                "arc",
                &[x, [-2.0, 0.0, 0.0], y],
                &[x, y, [-2.0, 0.0, 0.0]],
                false,
            ),
            (
                "ellipse",
                &[o, x, [0.0, 1.0, 0.0]],
                &[x, [0.0, 1.0, 0.0], [0.0, -1.0, 0.0]],
                true,
            ),
            (
                "slot",
                &[o, x, [1.0, 0.5, 0.0]],
                &[[-0.5, 0.0, 0.0], [2.5, 0.0, 0.0], [1.0, -0.5, 0.0]],
                true,
            ),
            (
                "helix",
                &[o, x, [0.0, 0.0, 3.0]],
                &[x, [2.0, 0.0, 3.0], [-2.0, 0.0, 0.75]],
                false,
            ),
        ];
        let mut t = Trial::new();
        for (i, (kind, clicks, through, closes)) in cases.into_iter().enumerate() {
            t.open(kind);
            for c in clicks {
                assert_eq!(t.curves().len(), i, "{kind} before its last click");
                t.click(*c);
            }
            assert_eq!(t.curves().len(), i + 1, "{kind}: {}", t.app.toast);
            let (_, closed, away) = t.last(through);
            assert!(away < 2e-3 && closed == closes, "{kind}: {away} {closed}");
            assert!(t.app.is_drawing(), "{kind} goes on with the next one");
            // Out of the way of the next one's snapping.
            t.app.doc.bodies.last_mut().unwrap().visible = false;
        }
        t.keys("", Key::Escape);
        t.app.handle_escape_cascade();
        assert!(t.app.create_tool.is_none());
    }

    #[test]
    fn polylines_and_splines_go_on_until_they_are_ended_or_closed() {
        let points = [
            [0.0, 0.0, 0.0],
            [2.0, 0.0, 0.0],
            [2.0, 2.0, 0.0],
            [0.0, 3.0, 0.0],
        ];
        let mut t = Trial::new();
        for (n, kind) in ["polyline", "spline"].into_iter().enumerate() {
            for close in [false, true] {
                t.open(kind);
                points.iter().for_each(|p| t.click(*p));
                // One too many, taken back.
                t.click([-2.0, 1.0, 0.0]);
                t.keys("", Key::Backspace);
                let before = t.curves().len();
                if close {
                    t.click(points[0])
                } else {
                    t.keys("", Key::Enter)
                }
                assert_eq!(
                    t.curves().len(),
                    before + 1,
                    "{kind} {close} {}",
                    t.app.toast
                );
                let (curve, closed, away) = t.last(&points);
                assert!(away < 2e-3 && closed == close, "{kind} {close} {away}");
                let (a, b) = curve.domain();
                let gap = (curve.evaluate(a).point - curve.evaluate(b).point).length();
                assert_eq!(gap < 1e-9, close, "{kind}");
                assert_eq!(t.app.doc.bodies.len(), 2 * n + 1 + usize::from(close));
                t.app.doc.bodies.iter_mut().for_each(|b| b.visible = false);
                // It opens again with its options and keeps its points.
                let step = t.app.doc.features.last().unwrap().id;
                t.app.reopen_feature(step);
                assert!(t.app.create_tool.is_some() && !t.app.is_drawing());
                t.app.set_command_value("closed", 1.0);
                t.app.confirm_live_command();
                assert!(!t.app.toast_err, "{}", t.app.toast);
                assert!(t.last(&points).1 && t.last(&points).2 < 2e-3);
                t.app.doc.bodies.iter_mut().for_each(|b| b.visible = false);
            }
        }
    }

    #[test]
    fn typed_measures_replace_the_cursor() {
        let mut t = Trial::new();
        t.open("circle");
        t.click([1.0, 0.0, 0.0]);
        t.hover([2.0, 0.0, 0.0]);
        t.keys("2.75", Key::Enter);
        assert!(
            t.last(&[[3.75, 0.0, 0.0], [1.0, -2.75, 0.0]]).2 < 2e-3,
            "{}",
            t.app.toast
        );
        t.app.doc.bodies[0].visible = false;
        t.open("line");
        t.click([0.0, 0.0, 0.0]);
        t.hover([0.0, 1.0, 0.0]);
        t.keys("3.2", Key::Enter);
        let (line, ..) = t.last(&[]);
        assert!((line.evaluate(1.0).point - DVec3::new(0.0, 3.2, 0.0)).length() < 1e-9);
        // The number of sides is asked for without losing the middle.
        t.app.doc.bodies[1].visible = false;
        t.open("polygon");
        t.click([0.0, 0.0, 0.0]);
        t.keys("", Key::N);
        t.keys("5", Key::Enter);
        t.click([2.0, 0.0, 0.0]);
        assert_eq!(t.last(&[]).0.control_points_hom().len(), 6);
    }

    #[test]
    fn a_drawn_curve_goes_into_its_surface_and_opens_with_it() {
        let mut t = Trial::new();
        t.open("spline");
        for p in [[-2.0, 0.0, 0.0], [0.0, 1.0, 0.0], [2.0, 0.0, 0.0]] {
            t.click(p);
        }
        t.keys("", Key::Enter);
        t.app.handle_escape_cascade();
        let curve = t.app.doc.bodies[0].id;
        assert!(t.app.exec_cmd(
            &format!(r#"{{"op":"extrude_curve","id":{curve},"depth":2}}"#),
            false
        ));
        let sheet = t.app.doc.bodies.iter().find(|b| b.id != curve).unwrap().id;
        let inside = |t: &Trial| {
            t.app
                .doc
                .bodies
                .iter()
                .find(|b| b.id == curve)
                .unwrap()
                .is_inside(sheet)
        };
        assert!(inside(&t), "the curve is part of the surface");
        let shown = |t: &Trial| {
            t.app
                .doc
                .shown(t.app.doc.bodies.iter().find(|b| b.id == curve).unwrap())
        };
        assert!(!shown(&t));
        t.app.enter_object(sheet);
        assert!(shown(&t));
        let high = |t: &Trial| {
            t.app
                .doc
                .bodies
                .iter()
                .find(|b| b.id == sheet)
                .unwrap()
                .cache
                .aabb_max
        };
        let before = high(&t);
        assert!(
            t.app.exec_cmd(
                &format!(r#"{{"op":"move_cv","id":{curve},"cv_index":1,"dx":0,"dy":3,"dz":0}}"#),
                false
            ),
            "{}",
            t.app.toast
        );
        assert!(
            (high(&t) - before).length() > 0.5,
            "the surface follows its curve"
        );
    }
}
