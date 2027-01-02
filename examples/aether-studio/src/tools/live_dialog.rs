//! The dialog of a command.

use eframe::egui::{
    self, Align2, Color32, CornerRadius, CursorIcon, DragValue, FontId, Margin, Pos2, Rect,
    RichText, Sense, Stroke, StrokeKind, Vec2,
};
use kernel_math::DVec3;

use crate::app::options::CreateTool;
use crate::app::run::with_names;
use crate::app::state::StudioApp;
use crate::app::workbench::LengthUnit;
use crate::selection::modal::ModalKind;
use crate::tools::param::{Kind, Param, Preset, Spec};
use crate::tools::preview::Status;
use crate::ui::controls::{dialog_button, segmented, segments_fit, switch, two_rows};
use crate::ui::icons::simple::{CadIcon, icon_button, paint_icon};
use crate::ui::ribbon::tabs::TOP_CHROME_H;
use crate::ui::theme::{
    CONTROL_H, GOLD, GREEN, ORANGE, StudioTheme, TEAL, VIOLET, font, hairline, kbd_badge,
    soft_button,
};
use crate::view::camera::project_to_screen;

/// Width of the names of the options, and of their keys.
const LABEL_W: f32 = 96.0;
const KEY_W: f32 = 18.0;

/// The control that changes the value of an option.
fn option_control(
    ui: &mut egui::Ui,
    theme: &StudioTheme,
    spec: &Spec,
    p: &Param,
    value: &mut f64,
    unit: LengthUnit,
    size: Vec2,
) {
    match p.kind {
        Kind::Length => {
            let f = unit.factor().max(1e-9);
            let mut shown = *value * f;
            let field = DragValue::new(&mut shown)
                .speed((0.01 * f).max(1e-4))
                .range(p.min * f..=p.max * f)
                .max_decimals(3);
            let field = if p.zero.is_empty() || *value != 0.0 {
                field.suffix(format!(" {}", unit.suffix()))
            } else {
                field.custom_formatter(|_, _| p.zero.into())
            };
            if ui.add_sized(size, field).changed() {
                *value = (shown / f).clamp(p.min, p.max);
            }
        }
        Kind::Number if p.max - p.min <= 20.0 => {
            ui.spacing_mut().slider_width = size.x - 58.0;
            ui.spacing_mut().interact_size.x = 52.0;
            ui.add(egui::Slider::new(value, p.min..=p.max).max_decimals(3));
        }
        Kind::Angle | Kind::Number | Kind::Count => {
            let (speed, digits, suffix) = match p.kind {
                Kind::Angle => (0.25, 2, "°"),
                Kind::Number => (0.01, 6, ""),
                _ => (0.1, 0, ""),
            };
            let zero = p.zero;
            let mut field = DragValue::new(value)
                .speed(speed)
                .range(p.min..=p.max)
                .max_decimals(digits)
                .suffix(suffix);
            if !zero.is_empty() {
                field = field.custom_formatter(move |v, _| {
                    if v == 0.0 {
                        zero.into()
                    } else {
                        format!("{v:.digits$}")
                    }
                });
            }
            ui.add_sized(size, field);
        }
        Kind::Toggle => {
            if switch(ui, theme, *value > 0.5).clicked() {
                *value = 1.0 - *value;
            }
        }
        Kind::Choice(names) if segments_fit(ui, names, size.x) => {
            if let Some(i) = segmented(ui, theme, names, *value as usize, size.x) {
                *value = i as f64;
            }
        }
        Kind::Choice(names) if two_rows(ui, names, size.x).is_some() => {
            let at = two_rows(ui, names, size.x).unwrap_or(names.len());
            ui.vertical(|ui| {
                ui.spacing_mut().item_spacing.y = 3.0;
                let now = *value as usize;
                for (part, from) in [(&names[..at], 0), (&names[at..], at)] {
                    let taken = now.checked_sub(from).unwrap_or(usize::MAX);
                    if let Some(i) = segmented(ui, theme, part, taken, size.x) {
                        *value = (from + i) as f64;
                    }
                }
            });
        }
        Kind::Choice(names) => {
            egui::ComboBox::from_id_salt((spec.tool, p.id))
                .width(size.x)
                .selected_text(p.text(unit))
                .show_ui(ui, |ui| {
                    for (i, name) in names.iter().enumerate() {
                        ui.selectable_value(value, i as f64, *name);
                    }
                });
        }
    }
}

/// The place for a dialog that covers the least, and of those the nearest to what is `used`.
fn free_place(size: Vec2, area: Rect, used: Rect, others: &[Rect]) -> Pos2 {
    const GAP: f32 = 24.0;
    let low = area.min;
    let high = (area.max - size).max(low);
    let (mut xs, mut ys) = (vec![low.x, high.x], vec![low.y, high.y]);
    for r in others.iter().chain(used.is_finite().then_some(&used)) {
        xs.extend([r.right() + GAP, r.left() - GAP - size.x]);
        ys.extend([
            r.top(),
            r.center().y - size.y * 0.5,
            r.bottom() + GAP,
            r.top() - GAP - size.y,
        ]);
    }
    let covered = |at: Pos2, r: &Rect| {
        let both = Rect::from_min_size(at, size).intersect(*r);
        if both.is_positive() { both.area() } else { 0.0 }
    };
    let mut best = (f32::INFINITY, Pos2::new(high.x, low.y));
    for x in &xs {
        for y in &ys {
            let at = Pos2::new(x.clamp(low.x, high.x), y.clamp(low.y, high.y));
            let hidden: f32 = others.iter().map(|r| covered(at, r)).sum();
            let way = if used.is_finite() {
                (at + size * 0.5).distance(used.center())
            } else {
                // Nothing is selected yet: at the right, out of the way.
                (at - Pos2::new(high.x, low.y)).length()
            };
            let cost = covered(at, &used) * 4.0 + hidden + way * 20.0;
            if cost < best.0 {
                best = (cost, at);
            }
        }
    }
    best.1
}

/// Shows the control points of the result or hides them.
fn points_button(ui: &mut egui::Ui, theme: &StudioTheme, on: bool) -> egui::Response {
    let (rect, r) = ui.allocate_exact_size(Vec2::splat(CONTROL_H), Sense::click());
    let (fill, ink) = match (on, r.hovered()) {
        (true, _) => (theme.accent, theme.accent_ink),
        (_, true) => (theme.control_hover_fill, theme.text),
        _ => (Color32::TRANSPARENT, theme.muted),
    };
    let p = ui.painter();
    p.rect_filled(rect, CornerRadius::same(5), fill);
    let at = |x: f32, y: f32| rect.center() + Vec2::new(x, y) * 5.0;
    for k in [-1.0, 0.0, 1.0] {
        let line = egui::Stroke::new(1.0, ink.gamma_multiply(0.6));
        p.line_segment([at(-1.0, k), at(1.0, k)], line);
        p.line_segment([at(k, -1.0), at(k, 1.0)], line);
        for l in [-1.0, 0.0, 1.0] {
            p.circle_filled(at(k, l), 1.6, ink);
        }
    }
    r.on_hover_text("Control points of the result. Few and even ones make it smooth")
}

impl StudioApp {
    /// The part of the window without bars and panels.
    pub(crate) fn free_area(&self, screen: Rect) -> Rect {
        let left = if self.ol_collapsed {
            12.0
        } else {
            self.ol_right + 12.0
        };
        Rect::from_min_max(
            Pos2::new(screen.left() + left, screen.top() + TOP_CHROME_H + 12.0),
            Pos2::new(screen.right() - 12.0, screen.bottom() - 88.0),
        )
    }

    /// A free place close to the objects of the command.
    fn dialog_place(&self, size: Vec2, screen: Rect) -> Pos2 {
        let ids = match (&self.modal, self.create_tool) {
            (Some(m), _) => m.kind.bodies(),
            (_, Some(tool)) if self.params.surf.spec(tool).is_none() => self.create_ids(tool),
            _ => self.selected_ids.clone(),
        };
        let (mut used, mut others) = (Rect::NOTHING, Vec::new());
        for b in self.doc.bodies.iter().filter(|b| b.visible) {
            let (lo, hi) = (b.cache.aabb_min, b.cache.aabb_max);
            let mut seen = Rect::NOTHING;
            for k in 0..8 {
                let pick = |bit: usize, a: f64, b: f64| if k & bit == 0 { a } else { b };
                let p = DVec3::new(
                    pick(1, lo.x, hi.x),
                    pick(2, lo.y, hi.y),
                    pick(4, lo.z, hi.z),
                );
                if let Some((p, _)) = project_to_screen(p, &self.last_vp, self.last_viewport_rect) {
                    seen.extend_with(p);
                }
            }
            if !seen.is_finite() {
                continue;
            }
            if ids.contains(&b.id) {
                used = used.union(seen);
            } else {
                others.push(seen);
            }
        }
        // The cube that turns the view.
        others.push(Rect::from_min_max(
            Pos2::new(screen.right() - 132.0, screen.top()),
            Pos2::new(screen.right(), screen.top() + TOP_CHROME_H + 98.0),
        ));
        free_place(size, self.free_area(screen), used, &others)
    }

    pub fn show_live_command(&mut self, ctx: &egui::Context) {
        let Some(spec) = self.sync_live_command() else {
            return;
        };
        let theme = self.theme();
        let screen = ctx.content_rect();
        const WIDTH: f32 = 292.0;
        // The place is chosen when the command starts, and then stays.
        let pos = match self.live.pos {
            Some((p, _)) => p,
            None if self.prefs.commands.place.is_some() => {
                let [x, y] = self.prefs.commands.place.unwrap_or_default();
                let p = Pos2::new(x, y);
                self.live.pos = Some((p, true));
                p
            }
            None => {
                // Long choices take two rows.
                let long = |p: &&Param| match p.kind {
                    Kind::Choice(names) => names.iter().map(|n| n.len() + 1).sum::<usize>() > 20,
                    _ => false,
                };
                let rows = (spec.params.len() + spec.params.iter().filter(long).count()) as f32;
                let size = Vec2::new(WIDTH + 24.0, 262.0 + 36.0 * rows);
                let p = self.dialog_place(size, screen);
                self.live.pos = Some((p, false));
                p
            }
        };
        let pos = Pos2::new(
            pos.x
                .min(screen.right() - 60.0)
                .max(screen.left() - WIDTH + 60.0),
            pos.y
                .min(screen.bottom() - 60.0)
                .max(screen.top() + TOP_CHROME_H),
        );
        let area = egui::Area::new(egui::Id::unique("aether_live_command"))
            .current_pos(pos)
            .constrain(false)
            .order(egui::Order::Middle)
            .show(ctx, |ui| {
                theme.modal_frame(12).show(ui, |ui| {
                    ui.set_width(WIDTH);
                    ui.spacing_mut().item_spacing = Vec2::new(6.0, 6.0);
                    self.dialog_header(ui, &theme, &spec, pos);
                    if self.live.folded {
                        self.show_preview_status(ui, &theme);
                    } else if self.live.arranging {
                        self.dialog_arrange(ui, &theme, &spec);
                    } else {
                        self.dialog_options(ui, &theme, &spec);
                    }
                });
            });
        // It may have grown, or be higher than thought.
        let low = area.response.rect.bottom() - self.free_area(screen).bottom();
        if let Some((p, false)) = &mut self.live.pos
            && low > 0.5
            && p.y > screen.top() + TOP_CHROME_H
        {
            p.y = (p.y - low).max(screen.top() + TOP_CHROME_H);
            ctx.request_repaint();
        }
        if area.response.contains_pointer() {
            self.unplace();
        }
        // On the way to the dialog the cursor has changed the number, without a click to keep it.
        if area.response.contains_pointer()
            && let Some(a) = self.live.armed.take_if(|a| a.from.is_some() && !a.held)
        {
            self.set_command_value(a.id, a.start);
        }
        if self.live_tool() == Some(spec.tool) {
            self.update_live_preview(spec.tool, ctx);
        }
    }

    fn dialog_header(&mut self, ui: &mut egui::Ui, theme: &StudioTheme, spec: &Spec, pos: Pos2) {
        ui.horizontal(|ui| {
            ui.spacing_mut().item_spacing.x = 2.0;
            let size = Vec2::new(ui.available_width() - 104.0, CONTROL_H);
            let (rect, r) = ui.allocate_exact_size(size, Sense::click_and_drag());
            ui.painter().with_clip_rect(rect).text(
                rect.left_center(),
                Align2::LEFT_CENTER,
                &spec.title,
                FontId::proportional(font::HEADING),
                theme.text,
            );
            let r = r.on_hover_text(
                "Drag to move the dialog, which then always opens there. \
                 Double-click lets it find a free place beside the model again.",
            );
            if r.dragged() {
                let to = pos + r.drag_delta();
                self.live.pos = Some((to, true));
                self.prefs.commands.place = Some([to.x, to.y]);
            }
            if r.drag_stopped() {
                self.persist_prefs();
            }
            if r.double_clicked() {
                self.live.pos = None;
                self.prefs.commands.place = None;
                self.persist_prefs();
            }
            if r.hovered() {
                ui.ctx().set_cursor_icon(CursorIcon::Move);
            }
            let on = self.live_preview.on;
            let eye = if on { CadIcon::Eye } else { CadIcon::EyeOff };
            let tint = on.then_some(theme.accent);
            let tip = if on {
                "The result is shown while you work. Click to switch that off"
            } else {
                "Show the result while you work"
            };
            if icon_button(ui, theme, eye, CONTROL_H - 2.0, tint, false, tip).clicked() {
                self.live_preview.on ^= true;
            }
            let gear = egui::Button::new(RichText::new("⚙").size(font::HEADING))
                .frame(self.live.arranging)
                .min_size(Vec2::splat(CONTROL_H - 2.0));
            let gear = ui.add(gear).on_hover_text(
                "Arrange this dialog: hide and move options, change letters, store values",
            );
            if gear.clicked() {
                self.live.arranging ^= true;
                self.live.rebinding = None;
            }
            let (fold, tip) = if self.live.folded {
                (CadIcon::ChevronRight, "Unfold (Space)")
            } else {
                (CadIcon::ChevronDown, "Fold (Space)")
            };
            if icon_button(ui, theme, fold, CONTROL_H - 2.0, None, false, tip).clicked() {
                self.live.folded ^= true;
            }
            let close = CadIcon::Close;
            if icon_button(
                ui,
                theme,
                close,
                CONTROL_H - 2.0,
                None,
                false,
                "Cancel (Esc)",
            )
            .clicked()
            {
                self.cancel_live_command();
            }
        });
        hairline(ui, theme);
    }

    /// What the command works on, and a way to pick something else. Returns whether it will do.
    pub(crate) fn dialog_selection(&mut self, ui: &mut egui::Ui, theme: &StudioTheme) -> bool {
        let of_surfaces = (self.create_tool).is_some_and(|t| self.params.surf.spec(t).is_some());
        let found = match self.create_tool {
            Some(tool) if !of_surfaces => self.create_selection_text(tool),
            _ => Some(self.selection_text()),
        };
        let Some((text, good)) = found else {
            return true;
        };
        let can_clear = !self.selected_ids.is_empty()
            && (of_surfaces || self.create_tool.is_some_and(CreateTool::picks_bodies));
        let ink = theme.readable_accent(if good { GREEN } else { GOLD });
        egui::Frame::NONE
            .fill(theme.control_fill)
            .stroke(Stroke::new(
                1.0,
                if good { theme.control_border } else { ink },
            ))
            .corner_radius(CornerRadius::same(6))
            .inner_margin(Margin::symmetric(8, 2))
            .show(ui, |ui| {
                ui.horizontal(|ui| {
                    ui.set_min_height(CONTROL_H - 2.0);
                    let (dot, _) = ui.allocate_exact_size(Vec2::splat(10.0), Sense::hover());
                    if good {
                        paint_icon(ui.painter(), dot.expand(2.0), CadIcon::Check, ink, 1.8);
                    } else {
                        ui.painter().circle_filled(dot.center(), 3.5, ink);
                    }
                    let room = ui.available_width() - if can_clear { 26.0 } else { 0.0 };
                    ui.scope(|ui| {
                        ui.set_width(room);
                        let text = RichText::new(text).size(font::TEXT).color(theme.text);
                        ui.add(egui::Label::new(text).wrap());
                    });
                    let tip = "Let go of these and pick others";
                    if can_clear
                        && icon_button(ui, theme, CadIcon::Close, 24.0, None, false, tip).clicked()
                    {
                        self.selected_ids.clear();
                        self.params.surf.edges.clear();
                        self.params.surf.between.clear();
                        self.picked_face = None;
                        self.picked_edges = None;
                        self.picked_cv = None;
                    }
                });
            });
        good
    }

    /// Buttons for stored sets of values.
    fn dialog_presets(&mut self, ui: &mut egui::Ui, theme: &StudioTheme, spec: &Spec) {
        let mut apply: Option<Vec<(String, f64)>> = None;
        let owned =
            |v: &[(&'static str, f64)]| v.iter().map(|(id, v)| ((*id).to_owned(), *v)).collect();
        let changed = (self.live.opened.iter())
            .any(|(id, v)| spec.get(id).is_some_and(|p| (p.value - v).abs() > 1e-12));
        let last = self.live.last.iter().find(|(t, _)| *t == spec.tool);
        let stored = &self.prefs.commands.presets;
        if !changed && last.is_none() && !stored.iter().any(|p| p.tool == spec.tool) {
            return;
        }
        ui.horizontal_wrapped(|ui| {
            let chip = |ui: &mut egui::Ui, text: &str, color| {
                ui.add(
                    egui::Button::new(
                        RichText::new(text)
                            .size(font::SMALL)
                            .color(theme.readable_accent(color)),
                    )
                    .min_size(Vec2::new(0.0, 24.0))
                    .corner_radius(CornerRadius::same(12)),
                )
            };
            if changed
                && chip(ui, "Reset", theme.accent)
                    .on_hover_text("Values from when the command was started")
                    .clicked()
            {
                apply = Some(owned(&self.live.opened));
            }
            if let Some((_, values)) = last
                && chip(ui, "Last used", theme.accent).clicked()
            {
                apply = Some(owned(values));
            }
            for p in self
                .prefs
                .commands
                .presets
                .iter()
                .filter(|p| p.tool == spec.tool)
            {
                if chip(ui, &p.name, VIOLET).clicked() {
                    apply = Some(p.values.clone());
                }
            }
        });
        if let Some(values) = apply {
            self.live.armed = None;
            self.live.typing = None;
            // Twice, because some options only exist once others are set.
            for (id, v) in values.iter().chain(&values) {
                self.set_command_value(id, *v);
            }
        }
    }

    fn dialog_options(&mut self, ui: &mut egui::Ui, theme: &StudioTheme, spec: &Spec) {
        ui.label(
            RichText::new(spec.hint)
                .size(font::SMALL)
                .color(theme.muted),
        );
        let ready = self.modal.is_some()
            || self.changed_feature().is_some()
            || self.dialog_selection(ui, theme);
        self.dialog_presets(ui, theme, spec);
        let hidden = |p: &&Param| self.prefs.commands.is_hidden(spec.tool, p.id);
        let (more, shown): (Vec<&Param>, Vec<&Param>) = spec.params.iter().partition(hidden);
        // In a low window the options scroll, and the buttons stay in sight.
        const BELOW: f32 = 150.0;
        let used = ui.cursor().top() - self.live.pos.map_or(0.0, |p| p.0.y);
        let room = ui.ctx().content_rect().height() - TOP_CHROME_H - BELOW - used;
        egui::ScrollArea::vertical()
            .max_height(room.max(3.0 * CONTROL_H))
            .auto_shrink([false, true])
            .show(ui, |ui| {
                for p in shown {
                    self.option_row(ui, theme, spec, p);
                }
                if !more.is_empty() {
                    let text = if self.live.more {
                        "Fewer options ▴".into()
                    } else {
                        format!("{} more options ▾", more.len())
                    };
                    if ui
                        .add(egui::Button::new(RichText::new(text).size(font::SMALL)).frame(false))
                        .clicked()
                    {
                        self.live.more ^= true;
                    }
                    if self.live.more {
                        for p in more {
                            self.option_row(ui, theme, spec, p);
                        }
                    }
                }
            });
        self.dialog_look(ui, theme);
        hairline(ui, theme);
        let (mut ok, mut cancel) = (false, false);
        ui.horizontal(|ui| {
            let room = ui.available_width() - ui.spacing().item_spacing.x;
            cancel = dialog_button(ui, theme, "Cancel", false, room * 0.36)
                .on_hover_text("Esc")
                .clicked();
            // A click still works before everything is picked, and then says what is missing.
            if !ready {
                ui.multiply_opacity(0.45);
            }
            ok = dialog_button(ui, theme, spec.apply, true, room * 0.64)
                .on_hover_text("Enter or right-click")
                .clicked();
        });
        if ok {
            self.confirm_live_command();
        } else if cancel {
            self.cancel_live_command();
        }
        // Below the buttons, so that they stay in place while the message changes.
        self.show_preview_status(ui, theme);
    }

    /// How the result is shown, so that its quality can be seen while the options change.
    fn dialog_look(&mut self, ui: &mut egui::Ui, theme: &StudioTheme) {
        let curve = match self.modal.as_ref().map(|m| &m.kind) {
            Some(ModalKind::MoveCv { field, .. }) => !field.is_surface(),
            Some(_) => return,
            None => match self.create_tool.filter(|t| t.shapes_surface()) {
                Some(tool) => tool == CreateTool::Smooth && !self.selected_curve_ids().is_empty(),
                None => return,
            },
        };
        hairline(ui, theme);
        ui.horizontal(|ui| {
            let (rect, _) = ui.allocate_exact_size(Vec2::new(LABEL_W, CONTROL_H), Sense::hover());
            ui.painter().text(
                rect.left_center() + Vec2::new(4.0, 0.0),
                Align2::LEFT_CENTER,
                "Show",
                FontId::proportional(font::TEXT),
                theme.muted,
            );
            let width = ui.available_width();
            if curve {
                let now = usize::from(self.show_combs);
                if let Some(at) = segmented(ui, theme, &["Plain", "Comb"], now, width) {
                    self.show_combs = at == 1;
                }
                return;
            }
            const MODES: [i32; 4] = [0, 1, 12, 9];
            let now = MODES.iter().position(|m| *m == self.shader_mode);
            let names = ["Plain", "Zebra", "Lines", "Bend"];
            // A point of the result is moved with its points in view already.
            let points = self.modal.is_none();
            let gap = ui.spacing().item_spacing.x;
            let width = if points {
                width - CONTROL_H - gap
            } else {
                width
            };
            if let Some(at) = segmented(ui, theme, &names, now.unwrap_or(usize::MAX), width) {
                self.shader_mode = MODES[at];
            }
            if points && points_button(ui, theme, self.show_new_points).clicked() {
                self.show_new_points = !self.show_new_points;
            }
        });
    }

    fn option_row(&mut self, ui: &mut egui::Ui, theme: &StudioTheme, spec: &Spec, p: &Param) {
        let armed = self.live.armed.as_ref().is_some_and(|a| a.id == p.id);
        let typing = self.live.typing.as_ref().filter(|t| t.id == p.id).cloned();
        let on = armed || typing.is_some();
        let fill = if on {
            theme.accent.gamma_multiply(0.22)
        } else {
            Color32::TRANSPARENT
        };
        let unit = self.eng.unit;
        let mut value = p.value;
        let mut use_it = false;
        let frame = egui::Frame::NONE
            .fill(fill)
            .corner_radius(CornerRadius::same(5))
            .inner_margin(2.0);
        let row = frame.show(ui, |ui| {
            ui.set_width(ui.available_width());
            ui.horizontal(|ui| {
                let what = if p.kind.is_number() {
                    "then move the cursor, and click to keep the value"
                } else {
                    "to step through the choices"
                };
                let tip = format!(
                    "{}{}Press {} {what}",
                    p.help,
                    if p.help.is_empty() { "" } else { ". " },
                    p.key.name()
                );
                // Name at the left, its key at the right, and all controls between in one column.
                let (rect, r) =
                    ui.allocate_exact_size(Vec2::new(LABEL_W, CONTROL_H), Sense::click());
                let ink = if on || r.hovered() {
                    theme.readable_accent(theme.accent)
                } else {
                    theme.text
                };
                ui.painter().with_clip_rect(rect).text(
                    rect.left_center() + Vec2::new(2.0, 0.0),
                    Align2::LEFT_CENTER,
                    p.label,
                    FontId::proportional(font::TEXT),
                    ink,
                );
                use_it |= r.on_hover_text(&tip).clicked();
                let room = ui.available_width() - KEY_W - ui.spacing().item_spacing.x;
                let full = Vec2::new(room, CONTROL_H);
                let here = ui.cursor().left();
                if let Some(t) = &typing {
                    let color = theme.readable_accent(if t.error { ORANGE } else { theme.accent });
                    let (rect, _) = ui.allocate_exact_size(full, Sense::hover());
                    ui.painter().rect(
                        rect,
                        CornerRadius::same(6),
                        theme.control_fill,
                        Stroke::new(1.5, color),
                        StrokeKind::Inside,
                    );
                    ui.painter().text(
                        rect.center(),
                        Align2::CENTER_CENTER,
                        format!("{}▏", t.text),
                        FontId::proportional(font::TEXT),
                        theme.text,
                    );
                } else {
                    option_control(ui, theme, spec, p, &mut value, unit, full);
                }
                ui.add_space((here + room - ui.cursor().left() + 6.0).max(0.0));
                let key = egui::Button::new(
                    RichText::new(p.key.name())
                        .monospace()
                        .size(font::SMALL)
                        .color(theme.muted),
                )
                .frame(false)
                .min_size(Vec2::new(KEY_W, CONTROL_H));
                use_it |= ui.add(key).on_hover_text(&tip).clicked();
            });
            // The number in use offers its common values.
            let in_use =
                on || (self.live.armed.is_none() && spec.main().is_some_and(|m| m.id == p.id));
            if in_use && !p.quick.is_empty() {
                ui.horizontal(|ui| {
                    ui.add_space(LABEL_W);
                    ui.spacing_mut().item_spacing.x = 2.0;
                    ui.spacing_mut().button_padding.x = 5.0;
                    let scale = if p.kind == Kind::Length {
                        unit.factor()
                    } else {
                        1.0
                    };
                    for &q in p.quick {
                        let text = format!("{}", (q * scale * 1e4).round() / 1e4);
                        let same = (q - p.value).abs() < 1e-6;
                        if ui
                            .selectable_label(
                                same,
                                RichText::new(text).monospace().size(font::SMALL),
                            )
                            .clicked()
                        {
                            value = q;
                        }
                    }
                    if p.min < 0.0
                        && ui
                            .selectable_label(false, RichText::new("±").size(font::SMALL))
                            .clicked()
                    {
                        value = -value;
                    }
                });
            }
        });
        // The wheel changes the number under the cursor.
        if matches!(p.kind, Kind::Length | Kind::Angle | Kind::Number)
            && row.response.contains_pointer()
        {
            let turn = ui.input(|i| f64::from(i.smooth_scroll_delta().y) / 40.0);
            let step = match p.kind {
                Kind::Length => 0.05,
                Kind::Angle => 1.0,
                _ => ((p.max - p.min) / 50.0).min(0.05),
            };
            if turn != 0.0 {
                value += turn * step;
            }
        }
        if value != p.value {
            self.set_command_value(p.id, value);
            self.live.armed = None;
        } else if use_it {
            self.use_param(p, false);
        }
    }

    /// Where the user arranges the dialog.
    fn dialog_arrange(&mut self, ui: &mut egui::Ui, theme: &StudioTheme, spec: &Spec) {
        let note = |ui: &mut egui::Ui, text: &str| {
            ui.label(RichText::new(text).size(font::SMALL).color(theme.muted));
        };
        note(
            ui,
            "Ticked options are always shown, the others under “more”. Click a letter and press a new one.",
        );
        let mut changed = false;
        for (i, p) in spec.params.iter().enumerate() {
            ui.horizontal(|ui| {
                let mut shown = !self.prefs.commands.is_hidden(spec.tool, p.id);
                if ui.checkbox(&mut shown, "").changed() {
                    let it = (spec.tool.to_owned(), p.id.to_owned());
                    self.prefs.commands.hidden.retain(|h| *h != it);
                    if !shown {
                        self.prefs.commands.hidden.push(it);
                    }
                    changed = true;
                }
                let waiting = self.live.rebinding == Some(p.id);
                let key = if waiting { "press…" } else { p.key.name() };
                if ui
                    .selectable_label(waiting, RichText::new(key).monospace().strong())
                    .clicked()
                {
                    self.live.rebinding = (!waiting).then_some(p.id);
                }
                ui.label(RichText::new(p.label).size(font::TEXT).color(theme.text));
                ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                    if i > 0 && ui.button("▲").on_hover_text("Move up").clicked() {
                        self.prefs.commands.move_up(spec, p.id);
                        changed = true;
                    }
                });
            });
        }
        if ui.button("Standard arrangement").clicked() {
            self.prefs.commands.forget(spec.tool);
            changed = true;
        }
        hairline(ui, theme);
        note(ui, "Store the current values under a name:");
        ui.horizontal(|ui| {
            ui.add(
                egui::TextEdit::singleline(&mut self.live.preset_name)
                    .desired_width(168.0)
                    .char_limit(24),
            );
            // These characters separate the parts in the preferences file.
            let name: String = self
                .live
                .preset_name
                .chars()
                .filter(|c| !matches!(c, '/' | '\n' | '\r'))
                .collect::<String>()
                .trim()
                .into();
            if ui
                .add_enabled(!name.is_empty(), egui::Button::new("Store"))
                .clicked()
            {
                let presets = &mut self.prefs.commands.presets;
                presets.retain(|p| !(p.tool == spec.tool && p.name == name));
                let values = spec
                    .params
                    .iter()
                    .filter(|p| !p.place)
                    .map(|p| (p.id.to_owned(), p.value))
                    .collect();
                presets.push(Preset {
                    tool: spec.tool.into(),
                    name,
                    values,
                });
                self.live.preset_name.clear();
                changed = true;
            }
        });
        let names: Vec<String> = self
            .prefs
            .commands
            .presets
            .iter()
            .filter(|p| p.tool == spec.tool)
            .map(|p| p.name.clone())
            .collect();
        for name in names {
            ui.horizontal(|ui| {
                ui.label(
                    RichText::new(&name)
                        .size(font::TEXT)
                        .color(theme.readable_accent(VIOLET)),
                );
                if ui.button("Delete").clicked() {
                    self.prefs
                        .commands
                        .presets
                        .retain(|p| !(p.tool == spec.tool && p.name == name));
                    changed = true;
                }
            });
        }
        hairline(ui, theme);
        let hints = [
            [("Tab", "type"), ("Shift", "fine"), ("Ctrl", "snap")],
            [("Space", "fold"), ("Enter", "finish"), ("Esc", "cancel")],
        ];
        for row in hints {
            ui.horizontal(|ui| {
                for (key, text) in row {
                    kbd_badge(ui, theme, key, None);
                    note(ui, text);
                }
            });
        }
        if soft_button(ui, "Done").clicked() {
            self.live.arranging = false;
            self.live.rebinding = None;
        }
        if changed {
            self.persist_prefs();
        }
    }

    fn show_preview_status(&self, ui: &mut egui::Ui, theme: &StudioTheme) {
        let (text, color) = match self.live_preview.status() {
            // Its line stays, so that the dialog does not jump.
            None => (" ".to_owned(), theme.muted),
            Some(Status::Working) => ("Updating…".to_owned(), theme.muted),
            Some(Status::Ready(message)) => {
                let color = if message.contains("WARNING") {
                    ORANGE
                } else {
                    TEAL
                };
                (
                    // Nothing is there yet.
                    with_names(&message.replacen("Created ", "Makes ", 1), &[&self.doc]),
                    theme.readable_accent(color),
                )
            }
            Some(Status::Failed(message)) => (
                with_names(message, &[&self.doc]),
                theme.readable_accent(ORANGE),
            ),
        };
        ui.add(egui::Label::new(RichText::new(text).size(font::SMALL).color(color)).wrap());
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_dialog_opens_beside_the_objects_and_not_over_them() {
        let area = Rect::from_min_max(Pos2::new(330.0, 150.0), Pos2::new(1470.0, 830.0));
        let size = Vec2::new(316.0, 420.0);
        let box_at = |x: f32, y: f32| Rect::from_min_size(Pos2::new(x, y), Vec2::new(280.0, 250.0));
        // Where the one object is, and where the other one.
        for (x, y) in [
            (620.0, 400.0),
            (340.0, 160.0),
            (1150.0, 500.0),
            (700.0, 160.0),
        ] {
            for (dx, dy) in [(300.0, -100.0), (-300.0, 50.0), (0.0, 260.0)] {
                let (used, other) = (box_at(x, y), box_at(x + dx, y + dy));
                let at = free_place(size, area, used, &[other]);
                let dialog = Rect::from_min_size(at, size);
                assert!(area.contains_rect(dialog), "{dialog:?}");
                assert!(!dialog.intersect(used).is_positive(), "{used:?} {dialog:?}");
                // The other one may be covered only if there is no place clear of both.
                let mut places = (330..=1154).step_by(4).flat_map(|x| {
                    (150..=410)
                        .step_by(4)
                        .map(move |y| Pos2::new(x as f32, y as f32))
                });
                let clear = |at: Pos2| {
                    let dialog = Rect::from_min_size(at, size);
                    !dialog.intersect(used).is_positive() && !dialog.intersect(other).is_positive()
                };
                assert!(clear(at) || !places.any(clear), "{other:?} {dialog:?}");
            }
        }
        // With nothing selected it stays at the right.
        let at = free_place(size, area, Rect::NOTHING, &[box_at(620.0, 400.0)]);
        assert_eq!(at, Pos2::new(1154.0, 150.0));
        // An object that fills the view leaves no free place, but the dialog stays inside.
        let at = free_place(size, area, area, &[]);
        assert!(area.contains_rect(Rect::from_min_size(at, size)));
        // A window smaller than the dialog.
        let tiny = Rect::from_min_size(area.min, Vec2::splat(200.0));
        assert_eq!(free_place(size, tiny, tiny, &[]), tiny.min);
    }
}
