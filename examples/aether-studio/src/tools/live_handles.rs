//! The handles of a command in the view.

use eframe::egui::{self, Color32, CornerRadius, CursorIcon, FontId, Pos2, Rect, Stroke, Vec2};
use kernel_math::DVec3;

use crate::app::options::CreateTool;
use crate::app::state::StudioApp;
use crate::curves::shape;
use crate::objects::kind::BodyKind;
use crate::selection::modal::ModalKind;
use crate::selection::pick::{pick_curve_body, pick_edge, pick_surface};
use crate::tools::live_keys::Armed;
use crate::tools::param::{Kind, Param, Spec};
use crate::tools::preview::Status;
use crate::ui::theme::font;
use crate::ui::theme::{GOLD, ORANGE, StudioTheme};
use crate::view::camera::project_to_screen;

/// The handle on the model.
#[derive(Debug, Clone)]
pub struct Handle {
    /// The option that it changes.
    pub id: &'static str,
    pub foot: Option<DVec3>,
    pub tip: DVec3,
    /// Direction in which the number grows, by `scale` times the distance moved.
    pub dir: Option<DVec3>,
    pub scale: f64,
}

impl Handle {
    /// A handle that moves along `dir`, which may have any length.
    pub fn along(id: &'static str, tip: DVec3, dir: DVec3, scale: f64) -> Self {
        let dir = (dir.length() > 1e-9).then(|| dir.normalize());
        Self {
            id,
            foot: None,
            tip,
            dir,
            scale,
        }
    }
}

impl StudioApp {
    /// Lets the running command use the pointer in the viewport. Returns whether it did.
    pub fn live_command_pointer(
        &mut self,
        ctx: &egui::Context,
        rect: Rect,
        resp: &egui::Response,
    ) -> bool {
        let Some(spec) = self.sync_live_command() else {
            return false;
        };
        let modal = self.modal.is_some();
        let mods = ctx.input(|i| i.modifiers);
        self.snap_switched = mods.ctrl || mods.command;
        let Some(pos) = ctx.input(|i| i.pointer.interact_pos().or(i.pointer.hover_pos())) else {
            return modal;
        };
        if resp.hovered() && self.live.typing.is_none() && self.handle_at(rect, pos).is_some() {
            ctx.set_cursor_icon(CursorIcon::Grab);
        }

        // Dragging the handle.
        if resp.drag_started_by(egui::PointerButton::Primary)
            && let Some(origin) = ctx.input(|i| i.pointer.press_origin())
            && let Some(p) = self.handle_at(rect, origin).and_then(|h| spec.get(h.id))
        {
            self.live.typing = None;
            self.live.armed = Some(Armed {
                id: p.id,
                from: Some(origin),
                start: p.value,
                first: false,
                held: true,
            });
        }
        if self.live.armed.as_ref().is_some_and(|a| a.held) {
            self.follow_pointer(&spec, pos, mods.shift, rect);
            if resp.drag_stopped() || !ctx.input(|i| i.pointer.any_down()) {
                self.live.armed = None;
            }
            return true;
        }

        if std::mem::take(&mut self.dragging_cv) && modal {
            self.drive_modal_with_pointer(pos, mods.shift);
            if resp.drag_stopped_by(egui::PointerButton::Primary) {
                self.confirm_modal();
                // What the object cannot follow goes back.
                self.cancel_modal(true);
            } else {
                self.dragging_cv = true;
            }
            return true;
        }
        if self.create_tool == Some(CreateTool::TrimCurve) && !modal {
            return self.trim_with_pointer(ctx, rect, resp, pos);
        }
        if self.create_tool == Some(CreateTool::TrimSurface)
            && !modal
            && self.changed_feature().is_none()
        {
            return self.trim_surface_with_pointer(ctx, rect, resp, pos);
        }
        let orbiting = resp.dragged_by(egui::PointerButton::Middle)
            || resp.dragged_by(egui::PointerButton::Secondary);
        if orbiting {
            if !modal {
                return false;
            }
            let d = resp.drag_delta();
            if resp.dragged_by(egui::PointerButton::Secondary) || mods.shift {
                self.cam.pan(d.x, d.y);
            } else {
                if mods.alt {
                    self.cam.orbit_to_views(d.x, d.y);
                } else {
                    self.cam.orbit(d.x, d.y);
                }
            }
            // The value goes on from here.
            let values: Vec<_> = spec.params.iter().map(|p| (p.id, p.value)).collect();
            if let Some(a) = &mut self.live.armed {
                a.from = None;
                a.start = values
                    .iter()
                    .find(|(id, _)| *id == a.id)
                    .map_or(a.start, |(_, v)| *v);
            }
            return true;
        }
        if resp.clicked_by(egui::PointerButton::Secondary) {
            self.confirm_live_command();
            return true;
        }
        // Tools that only make something new have no use for a selection.
        let makes = !modal && self.create_tool.is_some_and(|t| t.is_placed());
        if makes && self.place_on_canvas && self.live.typing.is_none() {
            if self.is_drawing() {
                self.draw_with_pointer(ctx, rect, resp, pos, mods);
            } else {
                self.place_with_pointer(ctx, rect, resp, pos, mods);
            }
            return true;
        }
        if resp.clicked_by(egui::PointerButton::Primary) {
            if self.live.typing.is_some() {
                self.finish_typing();
                return true;
            }
            return match self.live.armed.take() {
                Some(a) if a.first => {
                    self.confirm_live_command();
                    true
                }
                Some(_) => true,
                // A click on nothing finishes, once there is a result to keep.
                None if self.pick_place_on_surface(rect, pos)
                    || self.pick_face_to_blend(rect, pos)
                    || self.pick_edge_to_patch(rect, pos)
                    || self.pick_edge_to_change(rect, pos) =>
                {
                    true
                }
                None if !mods.any()
                    && matches!(self.live_preview.status(), Some(Status::Ready(_)))
                    && (makes || self.nothing_at(rect, pos)) =>
                {
                    self.confirm_live_command();
                    true
                }
                None => modal || makes || self.changed_feature().is_some(),
            };
        }
        if self.live.armed.is_some() && self.live.typing.is_none() {
            if resp.hovered() && ctx.input(|i| i.pointer.delta() != Vec2::ZERO) {
                self.follow_pointer(&spec, pos, mods.shift, rect);
            }
            // Selecting goes on once the value is set.
            return true;
        }
        modal
    }

    fn nothing_at(&self, rect: Rect, pos: Pos2) -> bool {
        pick_surface(&self.doc, &self.cam, rect, pos).is_none()
            && pick_edge(&self.doc, &self.cam, &self.last_vp, rect, pos).is_none()
            && pick_curve_body(&self.doc, &self.last_vp, rect, pos).is_none()
    }

    pub(crate) fn moves_with_pointer(&self) -> bool {
        // A step that is opened again keeps its values until they are changed.
        self.modal.as_ref().is_some_and(|m| {
            m.feature.is_none()
                && matches!(
                    m.kind,
                    ModalKind::Move { .. }
                        | ModalKind::MoveCv { .. }
                        | ModalKind::Rotate { .. }
                        | ModalKind::Scale { .. }
                )
        })
    }

    /// Sets the armed number from the way the cursor has gone.
    pub(crate) fn follow_pointer(&mut self, spec: &Spec, pos: Pos2, fine: bool, rect: Rect) {
        if self.moves_with_pointer() {
            self.drive_modal_with_pointer(pos, fine);
            if let Some(a) = &mut self.live.armed {
                a.from = Some(pos);
            }
            return;
        }
        let Some(armed) = self.live.armed.clone() else {
            return;
        };
        let Some(p) = spec.get(armed.id) else {
            self.live.armed = None;
            return;
        };
        let Some(from) = armed.from else {
            if let Some(a) = &mut self.live.armed {
                a.from = Some(pos);
            }
            return;
        };
        let d = pos - from;
        let handles = self.handles();
        let handle = handles.iter().find(|h| h.id == p.id);
        let at = handle.or(handles.first()).map_or_else(
            || self.compute_selection_pivot(&self.selected_ids),
            |h| h.tip,
        );
        let height = f64::from(rect.height().max(240.0));
        let per_px = self
            .cam
            .world_length_for_px(at, 1.0, rect.height().max(240.0));
        // Right and up make a number larger.
        let plain = f64::from(d.x - d.y);
        let value = match p.kind {
            Kind::Length => {
                let on_axis = handle.and_then(|h| {
                    let dir = h.dir?;
                    let (a, _) = project_to_screen(h.tip, &self.last_vp, rect)?;
                    let (b, _) =
                        project_to_screen(h.tip + dir * (per_px * 50.0), &self.last_vp, rect)?;
                    let v = (b - a) / 50.0;
                    // Seen from its end, an axis gives no measure.
                    if v.length() <= 0.25 {
                        return None;
                    }
                    // Where along the axis the cursor is, so that the handle stays under it.
                    let along = |pos| {
                        let (eye, ray) = self.cam.ray(rect, pos);
                        let (to, b) = (h.tip - eye, dir.dot(ray));
                        (b * ray.dot(to) - dir.dot(to)) / (1.0 - b * b)
                    };
                    Some(h.scale * (along(pos) - along(from)))
                });
                on_axis.unwrap_or(plain * per_px)
            }
            Kind::Angle => plain * 0.25,
            Kind::Count => plain / 16.0,
            _ if p.min.is_finite() && p.max.is_finite() => plain * (p.max - p.min) / (0.5 * height),
            _ => plain * 0.01,
        };
        let value = armed.start + value * if fine { 0.1 } else { 1.0 };
        // Round to a step worth a few pixels.
        let step = match p.kind {
            Kind::Length => 10f64.powf((per_px * 2.0).log10().ceil()),
            Kind::Angle => 0.5,
            Kind::Number => 0.01,
            _ => 1.0,
        };
        let step = match p.kind {
            Kind::Length if self.snap_switched => self.snap.linear_step.max(0.01),
            Kind::Angle if self.snap_switched => self.snap.angle_step_deg.max(1.0),
            Kind::Count => step,
            _ if fine => step * 0.1,
            _ => step,
        };
        self.set_command_value(armed.id, (value / step).round() * step);
    }

    /// The handles of the running command, the main one first.
    pub(crate) fn handles(&self) -> Vec<Handle> {
        if let Some(tool) = self.create_tool.filter(|_| self.modal.is_none()) {
            // Later steps may have moved what this one made.
            let latest = self
                .changed_step()
                .is_none_or(|i| i + 1 == self.doc.features.len());
            let handles = if latest {
                self.create_handles(tool)
            } else {
                Vec::new()
            };
            if !handles.is_empty() || self.place_on_canvas {
                return handles;
            }
        }
        self.handle().into_iter().collect()
    }

    fn handle(&self) -> Option<Handle> {
        let id = match &self.modal {
            Some(m) => m.kind.spec(),
            None => self.live_spec()?,
        }
        .main()?
        .id;
        let scale = 1.0;
        let body = |id: u64| self.doc.bodies.iter().find(|b| b.id == id);
        let middle = |id: u64| body(id).map(|b| (b.cache.aabb_min + b.cache.aabb_max) * 0.5);
        let free = |tip: DVec3| {
            Some(Handle {
                id,
                scale,
                foot: None,
                tip,
                dir: None,
            })
        };
        let shown = || {
            self.live_preview
                .shown(self.doc_rev, self.live_tool()?)
                .and_then(|s| s.1.anchor)
        };
        let Some(m) = &self.modal else {
            return free(shown()?);
        };
        if m.feature.is_some() {
            // The faces and edges it was made on may be gone.
            return free(shown().or_else(|| middle(*m.kind.bodies().first()?))?);
        }
        match &m.kind {
            ModalKind::Move { pivot, vec, .. } | ModalKind::MoveCv { pivot, vec, .. } => {
                free(*pivot + *vec)
            }
            ModalKind::Rotate { pivot, .. } | ModalKind::Scale { pivot, .. } => free(*pivot),
            ModalKind::ExtrudeCurve {
                body_id,
                depth,
                both,
                ..
            } => {
                let BodyKind::Curve3D { curve, .. } = &body(*body_id)?.kind else {
                    return None;
                };
                let (c, way) = (middle(*body_id)?, shape::natural_way(curve));
                let part = if *both { 0.5 } else { 1.0 };
                let tip = c + way * (*depth * part);
                Some(Handle {
                    foot: Some(c),
                    ..Handle::along(id, tip, way, 1.0 / part)
                })
            }
            ModalKind::Pipe { body_id, .. } | ModalKind::OffsetCurve { body_id, .. } => {
                free(shown().or(middle(*body_id))?)
            }
        }
    }

    /// The handle under the cursor.
    fn handle_at(&self, rect: Rect, pos: Pos2) -> Option<Handle> {
        let far = |h: &Handle| {
            project_to_screen(h.tip, &self.last_vp, rect)
                .map_or(f32::INFINITY, |p| p.0.distance(pos))
        };
        self.handles()
            .into_iter()
            .filter(|h| far(h) < 14.0)
            .min_by(|a, b| far(a).total_cmp(&far(b)))
    }

    /// Draws the handle with the value that is being changed.
    pub fn paint_live_command(&self, painter: &egui::Painter, rect: Rect, theme: &StudioTheme) {
        let Some(spec) = self.live_spec() else { return };
        for (at, text) in self.pick_labels() {
            let Some((at, _)) = project_to_screen(at, &self.last_vp, rect) else {
                continue;
            };
            let font = FontId::proportional(font::TEXT);
            let galley = painter.layout_no_wrap(text, font, Color32::BLACK);
            let chip = Rect::from_center_size(at, galley.size() + Vec2::new(12.0, 4.0));
            painter.rect_filled(chip, 9.0, GOLD);
            painter.galley(chip.center() - galley.size() * 0.5, galley, Color32::BLACK);
        }
        let armed = self.live.armed.as_ref().and_then(|a| spec.get(a.id));
        let typing = self.live.typing.as_ref();
        let in_use = typing.and_then(|t| spec.get(t.id)).or(armed);
        let handles = self.handles();
        // A number without a handle of its own is shown at the first one.
        let borrowed = in_use.filter(|p| handles.iter().all(|h| h.id != p.id));
        let mut labels: Vec<Rect> = Vec::new();
        for (i, h) in handles.iter().enumerate() {
            let Some((tip, _)) = project_to_screen(h.tip, &self.last_vp, rect) else {
                continue;
            };
            let foot = h
                .foot
                .and_then(|f| project_to_screen(f, &self.last_vp, rect))
                .map(|f| f.0);
            let Some(shown) = borrowed.filter(|_| i == 0).or_else(|| spec.get(h.id)) else {
                continue;
            };
            let active = in_use.is_some_and(|p| p.id == shown.id);
            self.paint_handle(painter, theme, (tip, foot), shown, active, &mut labels);
        }
    }

    fn paint_handle(
        &self,
        painter: &egui::Painter,
        theme: &StudioTheme,
        (tip, foot): (Pos2, Option<Pos2>),
        shown: &Param,
        active: bool,
        labels: &mut Vec<Rect>,
    ) {
        let typing = self.live.typing.as_ref().filter(|_| active);
        let dark = Color32::from_rgba_unmultiplied(8, 12, 20, 220);
        if let Some(foot) = foot
            && foot.distance(tip) > 4.0
        {
            painter.line_segment([foot, tip], Stroke::new(4.5, dark));
            painter.line_segment([foot, tip], Stroke::new(2.2, GOLD));
            painter.circle_filled(foot, 2.6, GOLD);
        }
        if active {
            painter.circle_stroke(tip, 11.0, Stroke::new(1.5, theme.accent));
        }
        painter.circle_filled(tip, 7.5, dark);
        painter.circle_filled(tip, 5.8, GOLD);
        let text = match typing {
            Some(t) => format!("{}  {}▏", shown.label, t.text),
            None => format!("{}  {}", shown.label, shown.text(self.eng.unit)),
        };
        let color = if typing.is_some_and(|t| t.error) {
            ORANGE
        } else {
            theme.text
        };
        let galley = painter.layout_no_wrap(text, FontId::monospace(font::TEXT), color);
        let mut chip = Rect::from_min_size(
            tip + Vec2::new(16.0, -11.0),
            galley.size() + Vec2::new(14.0, 8.0),
        );
        // Handles can be close to each other, and their labels go below one another then.
        while let Some(other) = labels.iter().find(|l| l.intersects(chip)) {
            chip = chip.translate(Vec2::new(0.0, other.bottom() + 2.0 - chip.top()));
        }
        labels.push(chip);
        let edge = if active { theme.accent } else { theme.divider };
        painter.rect(
            chip,
            CornerRadius::same(6),
            theme.panel_bg,
            Stroke::new(1.2, edge),
            egui::StrokeKind::Inside,
        );
        painter.galley(chip.min + Vec2::new(7.0, 4.0), galley, color);
    }
}
