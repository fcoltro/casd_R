//! The dialog of a command.

use eframe::egui::{
    self, Color32, CornerRadius, CursorIcon, DragValue, Pos2, Rect, RichText, Sense, Vec2,
};
use kernel_math::DVec3;

use crate::app::state::StudioApp;
use crate::tools::param::{Kind, Param, Preset, Spec};
use crate::tools::preview::Status;
use crate::ui::theme::{
    GREEN, ORANGE, StudioTheme, TEAL, VIOLET, accent_button, hairline, kbd_badge, soft_button,
    toggle_button, unit_drag,
};
use crate::view::camera::project_to_screen;

impl StudioApp {
    /// A place beside the bodies of the command.
    fn dialog_place(&self, size: Vec2, screen: Rect) -> Pos2 {
        let area = Rect::from_min_max(
            Pos2::new(screen.left() + 306.0, screen.top() + 172.0),
            Pos2::new(screen.right() - 12.0, screen.bottom() - 96.0),
        );
        let ids = match (&self.modal, self.create_tool) {
            (Some(m), _) => m.kind.bodies(),
            (_, Some(tool)) if self.params.surf.spec(tool).is_none() => self.create_ids(tool),
            _ => self.selected_ids.clone(),
        };
        let mut seen = Rect::NOTHING;
        for b in self.doc.bodies.iter().filter(|b| ids.contains(&b.id)) {
            let (lo, hi) = (b.cache.aabb_min, b.cache.aabb_max);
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
        }
        let mut at = if seen.is_finite() && seen.right() + 30.0 + size.x <= area.right() {
            Pos2::new(seen.right() + 30.0, seen.center().y - size.y * 0.5)
        } else if seen.is_finite() && seen.left() - 30.0 - size.x >= area.left() {
            Pos2::new(seen.left() - 30.0 - size.x, seen.center().y - size.y * 0.5)
        } else {
            Pos2::new(area.right() - size.x, area.top())
        };
        at.x =
            at.x.min(area.right() - size.x)
                .max(area.left().min(screen.right() - size.x));
        at.y = at.y.min(area.bottom() - size.y).max(area.top());
        at
    }

    pub fn show_live_command(&mut self, ctx: &egui::Context) {
        let Some(spec) = self.sync_live_command() else {
            return;
        };
        let theme = self.theme();
        let screen = ctx.content_rect();
        const WIDTH: f32 = 268.0;
        // The place is chosen once something is selected and then stays.
        let ready = self.modal.is_some()
            || !self.selected_ids.is_empty()
            || self
                .create_tool
                .is_some_and(|t| self.params.surf.spec(t).is_none());
        let pos = match self.live.pos {
            Some((p, _)) => p,
            None => {
                let p = self.dialog_place(Vec2::new(WIDTH + 20.0, 430.0), screen);
                if ready {
                    self.live.pos = Some((p, false));
                }
                p
            }
        };
        let pos = Pos2::new(
            pos.x
                .min(screen.right() - 60.0)
                .max(screen.left() - WIDTH + 60.0),
            pos.y.min(screen.bottom() - 60.0).max(screen.top()),
        );
        let area = egui::Area::new(egui::Id::unique("aether_live_command"))
            .current_pos(pos)
            .constrain(false)
            .order(egui::Order::Middle)
            .show(ctx, |ui| {
                theme.modal_frame(10).show(ui, |ui| {
                    ui.set_width(WIDTH);
                    ui.spacing_mut().item_spacing = Vec2::new(5.0, 5.0);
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
            let title = egui::Label::new(
                RichText::new(&spec.title)
                    .strong()
                    .size(12.5)
                    .color(theme.text),
            )
            .selectable(false)
            .sense(Sense::click_and_drag());
            let r = ui.add_sized(Vec2::new(ui.available_width() - 90.0, 20.0), title);
            let r = r.on_hover_text(
                "Drag to move the dialog. Double-click puts it back beside the model.",
            );
            if r.dragged() {
                self.live.pos = Some((pos + r.drag_delta(), true));
            }
            if r.double_clicked() {
                self.live.pos = None;
            }
            if r.hovered() {
                ui.ctx().set_cursor_icon(CursorIcon::Move);
            }
            let eye = ui
                .selectable_label(self.live_preview.on, RichText::new("👁").size(12.0))
                .on_hover_text("Live preview");
            if eye.clicked() {
                self.live_preview.on ^= true;
            }
            let gear = ui
                .selectable_label(self.live.arranging, RichText::new("⚙").size(12.0))
                .on_hover_text(
                    "Arrange this dialog: hide and move options, change letters, store values",
                );
            if gear.clicked() {
                self.live.arranging ^= true;
                self.live.rebinding = None;
            }
            let fold = ui
                .selectable_label(
                    false,
                    RichText::new(if self.live.folded { "▸" } else { "▾" }).size(12.0),
                )
                .on_hover_text("Fold the dialog (Space)");
            if fold.clicked() {
                self.live.folded ^= true;
            }
        });
        hairline(ui, theme);
    }

    /// Buttons for stored sets of values.
    fn dialog_presets(&mut self, ui: &mut egui::Ui, theme: &StudioTheme, spec: &Spec) {
        let mut apply: Option<Vec<(String, f64)>> = None;
        let owned =
            |v: &[(&'static str, f64)]| v.iter().map(|(id, v)| ((*id).to_owned(), *v)).collect();
        ui.horizontal_wrapped(|ui| {
            let chip = |ui: &mut egui::Ui, text: &str, color| {
                ui.add(
                    egui::Button::new(
                        RichText::new(text)
                            .size(9.8)
                            .color(theme.readable_accent(color)),
                    )
                    .small(),
                )
            };
            if chip(ui, "Reset", theme.accent)
                .on_hover_text("Values from when the command was started")
                .clicked()
            {
                apply = Some(owned(&self.live.opened));
            }
            if let Some((_, values)) = self.live.last.iter().find(|(t, _)| *t == spec.tool)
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
        ui.label(RichText::new(spec.hint).size(9.8).color(theme.muted));
        if self.modal.is_none() && self.changed_feature().is_none() {
            match self.create_tool {
                Some(tool) if self.params.surf.spec(tool).is_none() => {
                    self.create_selection_line(ui, theme, tool)
                }
                _ => self.selection_line(ui, theme),
            }
        }
        self.dialog_presets(ui, theme, spec);
        let hidden = |p: &&Param| self.prefs.commands.is_hidden(spec.tool, p.id);
        let (more, shown): (Vec<&Param>, Vec<&Param>) = spec.params.iter().partition(hidden);
        for p in shown {
            self.option_row(ui, theme, spec, p);
        }
        if !more.is_empty() {
            let text = if self.live.more {
                "▾ Fewer options".into()
            } else {
                format!("▸ {} more", more.len())
            };
            if ui
                .add(egui::Button::new(RichText::new(text).size(9.8)).frame(false))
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
        hairline(ui, theme);
        let (mut ok, mut cancel) = (false, false);
        ui.columns(2, |c| {
            cancel = c[0]
                .add_sized(
                    [c[0].available_width(), 24.0],
                    egui::Button::new("Cancel (Esc)"),
                )
                .clicked();
            ok = accent_button(
                &mut c[1],
                spec.apply,
                GREEN,
                StudioTheme::contrast_ink(GREEN),
            )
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
                let key = egui::Button::new(
                    RichText::new(p.key.name())
                        .monospace()
                        .strong()
                        .size(9.8)
                        .color(theme.readable_accent(TEAL)),
                )
                .min_size(Vec2::new(20.0, 18.0));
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
                use_it |= ui.add(key).on_hover_text(&tip).clicked();
                let label = egui::Label::new(RichText::new(p.label).size(10.8).color(theme.text))
                    .selectable(false)
                    .sense(Sense::click());
                let size = Vec2::new(78.0, 18.0);
                let label = ui.allocate_ui_with_layout(
                    size,
                    egui::Layout::left_to_right(egui::Align::Center),
                    |ui| {
                        ui.set_min_size(size);
                        ui.add(label)
                    },
                );
                use_it |= label.inner.on_hover_text(&tip).clicked();
                if let Some(t) = &typing {
                    let color = if t.error {
                        theme.readable_accent(ORANGE)
                    } else {
                        theme.text
                    };
                    ui.label(
                        RichText::new(format!("{}▏", t.text))
                            .monospace()
                            .size(12.0)
                            .color(color),
                    );
                    return;
                }
                match p.kind {
                    Kind::Length => {
                        unit_drag(ui, &mut value, 0.01, Some(p.min..=p.max), "", unit, true);
                    }
                    Kind::Angle => {
                        ui.add(
                            DragValue::new(&mut value)
                                .speed(0.25)
                                .range(p.min..=p.max)
                                .max_decimals(2)
                                .suffix("°"),
                        );
                    }
                    Kind::Number if p.max - p.min <= 20.0 => {
                        ui.spacing_mut().slider_width = 92.0;
                        ui.add(egui::Slider::new(&mut value, p.min..=p.max).max_decimals(3));
                    }
                    Kind::Number => {
                        ui.add(
                            DragValue::new(&mut value)
                                .speed(0.01)
                                .range(p.min..=p.max)
                                .max_decimals(6),
                        );
                    }
                    Kind::Count => {
                        ui.add(
                            DragValue::new(&mut value)
                                .speed(0.1)
                                .range(p.min..=p.max)
                                .max_decimals(0),
                        );
                    }
                    Kind::Toggle => {
                        if toggle_button(
                            ui,
                            theme,
                            if value > 0.5 { "On" } else { "Off" },
                            value > 0.5,
                            TEAL,
                        )
                        .clicked()
                        {
                            value = 1.0 - value;
                        }
                    }
                    // Short names fit side by side.
                    Kind::Choice(names)
                        if names.iter().map(|n| n.len() + 2).sum::<usize>() <= 20 =>
                    {
                        ui.spacing_mut().item_spacing.x = 3.0;
                        for (i, name) in names.iter().enumerate() {
                            if ui
                                .selectable_label(
                                    i as f64 == value,
                                    RichText::new(*name).size(10.4),
                                )
                                .clicked()
                            {
                                value = i as f64;
                            }
                        }
                    }
                    Kind::Choice(names) => {
                        egui::ComboBox::from_id_salt((spec.tool, p.id))
                            .width(138.0)
                            .selected_text(p.text(unit))
                            .show_ui(ui, |ui| {
                                for (i, name) in names.iter().enumerate() {
                                    ui.selectable_value(&mut value, i as f64, *name);
                                }
                            });
                    }
                }
            });
            // The number in use offers its common values.
            let in_use =
                on || (self.live.armed.is_none() && spec.main().is_some_and(|m| m.id == p.id));
            if in_use && !p.quick.is_empty() {
                ui.horizontal_wrapped(|ui| {
                    ui.spacing_mut().item_spacing.x = 3.0;
                    let scale = if p.kind == Kind::Length {
                        unit.factor()
                    } else {
                        1.0
                    };
                    for &q in p.quick {
                        let text = format!("{}", (q * scale * 1e4).round() / 1e4);
                        let same = (q - p.value).abs() < 1e-6;
                        if ui
                            .selectable_label(same, RichText::new(text).monospace().size(9.6))
                            .clicked()
                        {
                            value = q;
                        }
                    }
                    if p.min < 0.0
                        && ui
                            .selectable_label(false, RichText::new("±").size(10.0))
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
            ui.label(RichText::new(text).size(9.8).color(theme.muted));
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
                ui.label(RichText::new(p.label).size(10.8).color(theme.text));
                ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                    if i > 0 && ui.small_button("▲").on_hover_text("Move up").clicked() {
                        self.prefs.commands.move_up(spec, p.id);
                        changed = true;
                    }
                });
            });
        }
        if ui.small_button("Standard arrangement").clicked() {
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
                        .size(10.8)
                        .color(theme.readable_accent(VIOLET)),
                );
                if ui.small_button("Delete").clicked() {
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
        if soft_button(ui, "Done", GREEN).clicked() {
            self.live.arranging = false;
            self.live.rebinding = None;
        }
        if changed {
            self.persist_prefs();
        }
    }

    fn show_preview_status(&self, ui: &mut egui::Ui, theme: &StudioTheme) {
        let (text, color) = match self.live_preview.status() {
            None => return,
            Some(Status::Working) => ("Updating…".to_owned(), theme.muted),
            Some(Status::Ready(message)) => {
                (format!("Preview: {message}"), theme.readable_accent(TEAL))
            }
            Some(Status::Failed(message)) => (message.to_owned(), theme.readable_accent(ORANGE)),
        };
        ui.add(egui::Label::new(RichText::new(text).size(9.8).color(color)).wrap());
    }
}
