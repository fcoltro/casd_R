//! The dialog, hotkeys, typing and on-model handle shared by all running commands.
//!
//! A command only lists its options ([`Param`]); everything else follows from that list. Each
//! option has a letter. Pressing it hands a number to the cursor, or steps a switch to its next
//! choice. `Tab` or a digit types an exact value or a formula, and the handle on the model drags
//! the most important number. The user can hide, reorder and re-letter the options and store
//! sets of values; all of that is kept in the preferences ([`CommandPrefs`]).

use eframe::egui::{self, Event, Key, Modifiers, Pos2};

use crate::app::options::CreateTool;
use crate::app::state::StudioApp;
use crate::document::json::{json_str, target_ids_from_json};
use crate::selection::modal::ModalKind;
use crate::tools::param::{Kind, Param, Spec};
use crate::tools::preview::Request;

/// A number that follows the cursor.
#[derive(Debug, Clone)]
pub(crate) struct Armed {
    pub(crate) id: &'static str,
    /// Where the cursor was, and the value there.
    pub(crate) from: Option<Pos2>,
    pub(crate) start: f64,
    /// The command was just started and a click finishes it.
    pub(crate) first: bool,
    /// The handle is held.
    pub(crate) held: bool,
}

#[derive(Debug, Clone)]
pub(crate) struct Typing {
    pub(crate) id: &'static str,
    pub(crate) text: String,
    pub(crate) error: bool,
}

/// State of the running command besides its values.
#[derive(Debug, Default)]
pub struct LiveCommand {
    pub(crate) tool: Option<&'static str>,
    /// Values when the command was started.
    pub(crate) opened: Vec<(&'static str, f64)>,
    pub(crate) armed: Option<Armed>,
    pub(crate) typing: Option<Typing>,
    pub(crate) arranging: bool,
    /// Only the title is shown.
    pub(crate) folded: bool,
    pub(crate) rebinding: Option<&'static str>,
    pub(crate) more: bool,
    pub(crate) preset_name: String,
    /// Place of the dialog, and whether the user put it there.
    pub(crate) pos: Option<(Pos2, bool)>,
    /// Values of the last finished command of each tool.
    pub(crate) last: Vec<(&'static str, Vec<(&'static str, f64)>)>,
}

/// The surface tool that makes a command.
pub(crate) fn surface_tool(json: &str) -> Option<CreateTool> {
    Some(match json_str(json, "op", "").as_str() {
        "surface_fillet" => CreateTool::SurfaceFillet,
        "freeform_blend" => CreateTool::FreeformBlend,
        "tube_offset" => CreateTool::TubeOffset,
        "corner_blend" => CreateTool::CornerBlend,
        "fill_surface" => CreateTool::FillSurface,
        _ => return None,
    })
}

impl StudioApp {
    /// The running command with the user's arrangement, if there is one.
    pub fn live_spec(&self) -> Option<Spec> {
        let mut spec = match (&self.modal, self.create_tool) {
            (Some(m), _) => m.kind.spec(),
            (None, Some(tool)) => self
                .params
                .surf
                .spec(tool)
                .or_else(|| self.create_spec(tool))?,
            _ => return None,
        };
        if matches!(spec.tool, "rotate" | "scale") {
            const PIVOTS: &[&str] = &["Middle", "First", "Last", "Origin", "Picked"];
            let pivot = Param::new(
                "pivot",
                "Pivot",
                Key::P,
                Kind::Choice(PIVOTS),
                self.pivot_mode as f64,
            )
            .help("The point that stays in place");
            spec.params.push(pivot);
        }
        if let Some(step) = self.changed_step() {
            // Counted like in the list of its object.
            let bodies = &self.doc.features[step].effect;
            let body = bodies
                .made
                .iter()
                .chain(&bodies.changed)
                .find(|id| self.doc.bodies.iter().any(|b| b.id == **id));
            let nodes = body.map(|id| self.doc.nodes_of(*id)).unwrap_or_default();
            let n = nodes.iter().position(|n| n.index == step).unwrap_or(step);
            spec.title = format!("{} · node {}", spec.title, n + 1);
            spec.hint = "Changes this step of the history. The later ones follow.";
            spec.apply = "Update";
        }
        self.prefs.commands.arrange(&mut spec);
        Some(spec)
    }

    /// The document command of a modal, turning and scaling around the chosen pivot.
    pub fn command_json(&self, kind: &ModalKind) -> Option<String> {
        let json = Self::modal_json(kind)?;
        Some(match kind {
            ModalKind::Rotate { pivot: p, .. } | ModalKind::Scale { pivot: p, .. }
                if self.pivot_mode != 0 =>
            {
                let rest = json.trim_end_matches('}');
                format!(
                    r#"{rest},"px":{:.6},"py":{:.6},"pz":{:.6}}}"#,
                    p.x, p.y, p.z
                )
            }
            _ => json,
        })
    }

    /// The name of the running command.
    pub fn live_tool(&self) -> Option<&'static str> {
        self.live_spec().map(|s| s.tool)
    }

    pub fn set_command_value(&mut self, id: &str, value: f64) {
        let Some(p) = self.live_spec().and_then(|s| s.get(id).cloned()) else {
            return;
        };
        let value = p.clamp(value);
        if id == "pivot" {
            self.set_pivot_mode(value as usize);
            return;
        }
        match &mut self.modal {
            Some(m) => m.kind.set(id, value),
            None => {
                if let Some(tool) = self.create_tool {
                    if self.params.surf.spec(tool).is_some() {
                        self.params.surf.set(tool, id, value);
                    } else {
                        self.set_create_value(tool, id, value);
                    }
                }
            }
        }
    }

    /// Starts afresh when another command runs than in the last frame.
    pub(crate) fn sync_live_command(&mut self) -> Option<Spec> {
        let spec = self.live_spec();
        let tool = spec.as_ref().map(|s| s.tool);
        if tool != self.live.tool {
            let old = std::mem::take(&mut self.live);
            self.live = LiveCommand {
                tool,
                last: old.last,
                folded: old.folded,
                pos: old.pos.filter(|p| p.1),
                ..Default::default()
            };
            if let Some(spec) = &spec {
                self.live.opened = spec
                    .params
                    .iter()
                    .filter(|p| !p.place)
                    .map(|p| (p.id, p.value))
                    .collect();
                // Moving, turning and scaling follow the cursor at once. Elsewhere that would
                // change the value on the way to the dialog.
                if self.moves_with_pointer()
                    && let Some(p) = spec.main()
                {
                    self.live.armed = Some(Armed {
                        id: p.id,
                        from: None,
                        start: p.value,
                        first: true,
                        held: false,
                    });
                }
            }
        }
        if let Some(m) = &mut self.modal
            && std::mem::take(&mut m.focus_num)
            && let Some(p) = spec.as_ref().and_then(Spec::main)
        {
            self.live.typing = Some(Typing {
                id: p.id,
                text: String::new(),
                error: false,
            });
        }
        spec
    }

    /// Handles the keys of this frame for the running command and returns those it does not use.
    pub fn live_command_keys(&mut self, ctx: &egui::Context) -> Vec<Key> {
        let (events, mods) = ctx.input(|i| (i.events.clone(), i.modifiers));
        let mut rest = Vec::new();
        for event in events {
            if self.sync_live_command().is_none() {
                if let Event::Key {
                    key, pressed: true, ..
                } = event
                {
                    rest.push(key);
                }
                continue;
            }
            match event {
                Event::Text(text) if !mods.ctrl && !mods.command && !mods.alt => {
                    self.live_text(&text)
                }
                Event::Key {
                    key,
                    pressed: true,
                    modifiers,
                    ..
                } => {
                    if !self.live_key(key, modifiers) {
                        rest.push(key);
                    }
                    if key == Key::Tab {
                        // Keep egui from moving the focus to a button.
                        ctx.memory_mut(|m| m.move_focus(egui::FocusDirection::None));
                    }
                }
                _ => {}
            }
        }
        rest
    }

    fn live_text(&mut self, text: &str) {
        if let Some(t) = &mut self.live.typing {
            t.text += text;
            t.error = false;
        } else if self.axis_digits() && matches!(text, "1" | "2" | "3") {
            // These lock an axis.
        } else if self.live.rebinding.is_none()
            && text.starts_with(|c: char| c.is_ascii_digit() || matches!(c, '.' | '-'))
        {
            self.start_typing(text);
        }
    }

    /// Types into the number that follows the cursor, or else into the main one.
    fn start_typing(&mut self, text: &str) {
        let Some(spec) = self.live_spec() else { return };
        let armed = self.live.armed.as_ref().and_then(|a| spec.get(a.id));
        if let Some(p) = armed.or(spec.main()) {
            self.live.typing = Some(Typing {
                id: p.id,
                text: text.into(),
                error: false,
            });
        }
    }

    /// Takes over the typed value. `false` if it cannot be read.
    pub(crate) fn finish_typing(&mut self) -> bool {
        let Some(t) = self.live.typing.take() else {
            return true;
        };
        if t.text.trim().is_empty() {
            return true;
        }
        let length = self
            .live_spec()
            .and_then(|s| s.get(t.id).map(|p| p.kind == Kind::Length));
        match self.eng.formulas.eval_expr(&t.text) {
            Ok(v) => {
                let scale = if length == Some(true) {
                    self.eng.unit.factor()
                } else {
                    1.0
                };
                let v = v / scale;
                if self.is_drawing() {
                    self.typed_while_drawing(t.id, v);
                } else {
                    self.set_command_value(t.id, v);
                }
                // The cursor must not change what was typed.
                self.live.armed = None;
                true
            }
            Err(_) => {
                self.live.typing = Some(Typing { error: true, ..t });
                false
            }
        }
    }

    /// Returns whether the command uses the key.
    fn live_key(&mut self, key: Key, mods: Modifiers) -> bool {
        let Some(spec) = self.live_spec() else {
            return false;
        };
        if let Some(id) = self.live.rebinding {
            self.live.rebinding = None;
            let letter =
                key.name().len() == 1 && key.name().starts_with(|c: char| c.is_ascii_alphabetic());
            if letter {
                self.prefs.commands.rebind(&spec, id, key);
                self.persist_prefs();
            }
            return true;
        }
        if let Some(t) = &mut self.live.typing {
            match key {
                Key::Backspace => {
                    t.text.pop();
                    t.error = false;
                }
                Key::Enter => {
                    self.finish_typing();
                }
                Key::Escape => self.live.typing = None,
                Key::Tab => {
                    // On to the next number.
                    let from = spec.params.iter().position(|p| p.id == t.id).unwrap_or(0);
                    if self.finish_typing() {
                        let n = spec.params.len();
                        let next = (1..=n)
                            .map(|k| &spec.params[(from + k) % n])
                            .find(|p| p.kind.is_number());
                        self.live.typing = next.map(|p| Typing {
                            id: p.id,
                            text: String::new(),
                            error: false,
                        });
                    }
                }
                _ => {}
            }
            return true;
        }
        if mods.ctrl || mods.command || mods.alt {
            return false;
        }
        if self.is_drawing() {
            match key {
                Key::Backspace => {
                    self.undo_drawn();
                    return true;
                }
                Key::Escape if self.undo_drawn() => {
                    self.drawn = Default::default();
                    return true;
                }
                _ => {}
            }
        }
        match key {
            Key::Enter => {
                self.confirm_live_command();
                return true;
            }
            Key::Escape => {
                if let Some(a) = self.live.armed.take_if(|a| !a.first) {
                    self.set_command_value(a.id, a.start);
                    return true;
                }
                // The general handling closes the command.
                return false;
            }
            Key::Tab => {
                self.start_typing("");
                return true;
            }
            Key::Space => {
                self.live.folded ^= true;
                return true;
            }
            Key::Num1 | Key::Num2 | Key::Num3 if self.axis_digits() => {
                self.lock_axis(&spec, key as usize - Key::Num1 as usize, mods.shift);
                return true;
            }
            _ => {}
        }
        if let Some(p) = spec.params.iter().find(|p| p.key == key) {
            self.use_param(p, mods.shift);
            return true;
        }
        if let (Some(Kind::Choice(names)), Key::X | Key::Y | Key::Z) =
            (spec.get("axis").map(|p| p.kind), key)
        {
            let name = match (key, mods.shift) {
                (Key::X, false) => "X",
                (Key::Y, false) => "Y",
                (Key::Z, false) => "Z",
                (Key::X, true) => "YZ",
                (Key::Y, true) => "XZ",
                _ => "XY",
            };
            if let Some(i) = names.iter().position(|n| *n == name) {
                self.set_command_value("axis", i as f64);
            }
            return true;
        }
        false
    }

    /// Whether `1`, `2` and `3` stand for the axes.
    fn axis_digits(&self) -> bool {
        self.prefs.skeema_keys && self.live_spec().is_some_and(|s| s.get("axis").is_some())
    }

    /// Locks to an axis, or frees it again. `more` adds or removes it, so that two make a plane.
    fn lock_axis(&mut self, spec: &Spec, axis: usize, more: bool) {
        let Some(p) = spec.get("axis") else { return };
        let Kind::Choice(names) = p.kind else { return };
        let now = names.get(p.value as usize).copied().unwrap_or("");
        let letter = ["X", "Y", "Z"][axis];
        let next: String = match more {
            true => ["X", "Y", "Z"]
                .into_iter()
                .filter(|l| now.contains(l) != (*l == letter))
                .collect(),
            false if now == letter => String::new(),
            false => letter.into(),
        };
        // All three or none leave it free. Turning always needs one.
        let place = names
            .iter()
            .position(|n| *n == next)
            .or(names[0].ne("X").then_some(0));
        if let Some(i) = place {
            self.set_command_value("axis", i as f64);
        }
    }

    /// Hands a number to the cursor, or steps a switch.
    pub(crate) fn use_param(&mut self, p: &Param, back: bool) {
        if p.kind.is_number() && self.is_drawing() {
            // The cursor is busy with the curve.
            self.live.typing = Some(Typing {
                id: p.id,
                text: String::new(),
                error: false,
            });
        } else if p.kind.is_number() {
            // It stays where it is now, so that the cursor can change something else.
            self.place_on_canvas = false;
            let again = self
                .live
                .armed
                .as_ref()
                .is_some_and(|a| a.id == p.id && !a.first);
            self.live.armed = (!again).then_some(Armed {
                id: p.id,
                from: None,
                start: p.value,
                first: false,
                held: false,
            });
        } else {
            self.set_command_value(p.id, p.step(back));
        }
    }

    /// The command as it would run now. `None` if it would change nothing.
    fn live_json(&self) -> Option<(Vec<u64>, String)> {
        if let Some(m) = &self.modal {
            return Some((m.kind.bodies(), self.command_json(&m.kind)?));
        }
        let tool = self.create_tool?;
        if self.is_drawing() && !self.is_drawn() {
            return None;
        }
        if self.params.surf.spec(tool).is_none() {
            return self.create_json(tool);
        }
        let ids = self.command_ids();
        let json = self.params.surf.json(tool, &Self::ids_json(&ids))?;
        (!ids.is_empty()).then_some((ids, json))
    }

    /// The bodies of the running surface tool: the selection, or those of the step it changes.
    fn command_ids(&self) -> Vec<u64> {
        self.changed_json().map_or_else(
            || self.selected_ids.clone(),
            |json| target_ids_from_json(&json),
        )
    }

    pub fn confirm_live_command(&mut self) {
        let typed = self.live.typing.is_some();
        if !self.finish_typing() {
            return;
        }
        if self.is_drawing() {
            if !typed {
                self.end_drawn();
            }
            return;
        }
        let Some(spec) = self.live_spec() else { return };
        let ok = if self.modal.is_some() {
            self.confirm_modal();
            self.modal.is_none()
        } else {
            let Some((_, json)) = self.live_json() else {
                self.set_toast("Select something for this command first", true);
                return;
            };
            let (step, tool) = (self.changed_feature(), self.create_tool);
            let ok = match step {
                Some(id) => self.change_feature(id, &json),
                None => self.exec_cmd(&json, false),
            };
            if ok {
                self.create_tool = None;
                self.place_on_canvas = false;
                self.active_snap_pt = None;
                self.drawn = Default::default();
            }
            if ok
                && step.is_none()
                && !matches!(
                    tool,
                    Some(
                        CreateTool::Mirror
                            | CreateTool::Array
                            | CreateTool::ExtendCurve
                            | CreateTool::RoundCurves
                    )
                )
                && let Some(last) = self.doc.bodies.last()
            {
                self.select_body(last.id, false);
            }
            ok
        };
        if ok {
            self.live.last.retain(|(t, _)| *t != spec.tool);
            self.live.last.push((
                spec.tool,
                spec.params
                    .iter()
                    .filter(|p| !p.place)
                    .map(|p| (p.id, p.value))
                    .collect(),
            ));
        } else {
            // Stay open, so that another value can be tried, and keep this one until then.
            self.live.armed = None;
        }
    }

    pub(crate) fn cancel_live_command(&mut self) {
        if self.modal.is_some() {
            self.cancel_modal(false);
        } else {
            self.create_tool = None;
            self.place_on_canvas = false;
            self.active_snap_pt = None;
        }
    }

    /// Keeps the live preview up to date.
    pub(crate) fn update_live_preview(&mut self, tool: &'static str, ctx: &egui::Context) {
        // Moving, turning and scaling whole bodies is shown by the bodies themselves.
        let request = self
            .live_json()
            .filter(|(ids, _)| {
                !matches!(tool, "move" | "rotate" | "scale")
                    || self.changes_inside(ids)
                    || self.doc.leads(ids)
            })
            .map(|(ids, json)| Request {
                doc_rev: self.doc_rev,
                tool,
                ids,
                json,
                feature: self.changed_feature(),
            });
        self.live_preview
            .update(&self.doc, &self.eng.formulas, request, ctx);
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use eframe::egui::{Rect, Vec2};
    use kernel_math::DVec3;

    use crate::app::workbench::LengthUnit;
    use crate::document::state::StudioDoc;
    use crate::objects::kind::BodyKind;
    use crate::tools::param::{CommandPrefs, Preset};
    use crate::view::camera::project_to_screen;

    fn key(k: Key) -> Event {
        Event::Key {
            key: k,
            physical_key: None,
            pressed: true,
            repeat: false,
            modifiers: Modifiers::NONE,
        }
    }

    /// Runs one frame of keyboard handling and returns the keys left over.
    fn press(app: &mut StudioApp, events: Vec<Event>) -> Vec<Key> {
        let ctx = egui::Context::default();
        let mut rest = Vec::new();
        let mut out = ctx.run_ui(
            egui::RawInput {
                events,
                ..Default::default()
            },
            |ui| {
                rest = app.live_command_keys(ui.ctx());
            },
        );
        out.textures_delta.clear();
        rest
    }

    fn typed(app: &mut StudioApp, text: &str) {
        press(
            app,
            text.chars().map(|c| Event::Text(c.to_string())).collect(),
        );
    }

    fn value(app: &StudioApp, id: &str) -> f64 {
        app.live_spec()
            .unwrap()
            .get(id)
            .unwrap_or_else(|| panic!("no option {id}"))
            .value
    }

    /// A box, selected.
    fn with_box() -> (StudioApp, u64) {
        let mut app = StudioApp::new_headless();
        app.exec_cmd(r#"{"op":"preset","preset":"empty"}"#, false);
        app.exec_cmd(
            r#"{"op":"create_box","w":4.0,"d":4.0,"h":3.0,"x":0,"y":0,"z":0}"#,
            false,
        );
        let id = app.doc.bodies[0].id;
        app.selected_ids = vec![id];
        (app, id)
    }

    /// A circle that is being extruded.
    fn extruding() -> (StudioApp, u64) {
        let mut app = StudioApp::new_headless();
        app.exec_cmd(r#"{"op":"preset","preset":"empty"}"#, false);
        app.exec_cmd(r#"{"op":"create_curve","kind":"circle","r":1.0}"#, false);
        let id = app.doc.bodies[0].id;
        app.selected_ids = vec![id];
        app.start_modal_extrude_curve(id);
        (app, id)
    }

    #[test]
    fn typing_sets_exact_values_and_formulas() {
        let (mut app, _) = extruding();
        typed(&mut app, "0.4");
        assert_eq!(value(&app, "depth"), 2.0, "not before it is finished");
        assert!(press(&mut app, vec![key(Key::Enter)]).is_empty());
        assert_eq!(value(&app, "depth"), 0.4);
        assert!(app.modal.is_some(), "the first Enter only takes the value");
        press(&mut app, vec![key(Key::Tab)]);
        typed(&mut app, "1/4 + 0.1x");
        press(&mut app, vec![key(Key::Enter)]);
        assert!(app.live.typing.as_ref().unwrap().error);
        press(&mut app, vec![key(Key::Backspace), key(Key::Enter)]);
        assert!((value(&app, "depth") - 0.35).abs() < 1e-9);
        // In the unit of the document.
        app.eng.unit = LengthUnit::Cm;
        typed(&mut app, "0.05");
        press(&mut app, vec![key(Key::Enter)]);
        assert!((value(&app, "depth") - 0.05 / LengthUnit::Cm.factor()).abs() < 1e-9);
        // Escape only leaves the typing.
        typed(&mut app, "9");
        assert!(press(&mut app, vec![key(Key::Escape)]).is_empty());
        assert!(app.live.typing.is_none() && app.modal.is_some());
        app.set_command_value("depth", 0.3);
        press(&mut app, vec![key(Key::Enter)]);
        assert!(app.modal.is_none() && !app.toast_err, "{}", app.toast);
    }

    #[test]
    fn letters_step_choices_and_arm_numbers() {
        let (mut app, _) = extruding();
        press(&mut app, vec![key(Key::B)]);
        assert_eq!(value(&app, "both"), 1.0);
        press(&mut app, vec![key(Key::A)]);
        assert_eq!(app.live.armed.as_ref().unwrap().id, "draft");
        app.set_command_value("draft", 5.0);
        // Leaving a number without a click restores it.
        press(&mut app, vec![key(Key::Escape)]);
        assert!(value(&app, "draft") == 0.0 && app.modal.is_some());
        assert_eq!(press(&mut app, vec![key(Key::Escape)]), [Key::Escape]);
    }

    #[test]
    fn a_number_follows_the_cursor_only_while_armed() {
        let (mut app, _) = extruding();
        let rect = Rect::from_min_size(Pos2::ZERO, Vec2::new(1200.0, 800.0));
        app.build_viewport_frame(rect);
        press(&mut app, vec![]);
        assert!(
            app.live.armed.is_none(),
            "the way to the dialog must not change the depth"
        );
        let go = |app: &mut StudioApp, fine: bool| {
            press(app, vec![key(Key::D)]);
            let spec = app.live_spec().unwrap();
            let handle = app.handles().remove(0);
            let on = |p| project_to_screen(p, &app.last_vp, rect).unwrap().0;
            let (tip, foot) = (on(handle.tip), on(handle.foot.unwrap()));
            let out = (tip - foot).normalized();
            app.follow_pointer(&spec, tip, fine, rect);
            assert_eq!(value(app, "depth"), 2.0, "nothing until the cursor moves");
            app.follow_pointer(&spec, tip + out * 40.0, fine, rect);
            let size = value(app, "depth");
            press(app, vec![key(Key::Escape)]);
            assert_eq!(value(app, "depth"), 2.0);
            size - 2.0
        };
        let (coarse, fine) = (go(&mut app, false), go(&mut app, true));
        assert!(
            coarse > 0.1 && fine > 0.0 && fine < 0.2 * coarse,
            "{coarse} {fine}"
        );
    }

    #[test]
    fn a_step_of_the_history_opens_again_and_later_steps_follow() {
        let (mut app, id) = extruding();
        app.set_command_value("depth", 0.3);
        app.confirm_live_command();
        let made = app.doc.bodies.last().unwrap().id;
        app.exec_cmd(
            &format!(r#"{{"op":"translate","ids":[{made}],"dx":5.0,"dy":0,"dz":0}}"#),
            false,
        );
        let step = app
            .doc
            .features
            .iter()
            .find(|f| f.op == "extrude_curve")
            .unwrap()
            .id;
        assert!(
            app.doc
                .nodes_of(made)
                .iter()
                .any(|n| app.doc.features[n.index].id == step)
        );
        let before = app.doc.bodies.last().unwrap().cache.positions.clone();

        app.reopen_feature(step);
        assert_eq!(value(&app, "depth"), 0.3);
        assert!(app.live_spec().unwrap().title.contains("node 2"));
        app.set_command_value("depth", 0.8);
        app.confirm_live_command();
        assert!(app.modal.is_none() && !app.toast_err, "{}", app.toast);
        assert_eq!(
            app.doc.features.len(),
            3,
            "the step is changed, not repeated"
        );
        assert_ne!(app.doc.bodies.last().unwrap().cache.positions, before);
        assert!(
            app.doc.bodies.last().unwrap().cache.aabb_min.x > 2.9,
            "the move after it still applies"
        );
        app.exec_cmd(r#"{"op":"undo"}"#, false);
        assert_eq!(app.doc.bodies.last().unwrap().cache.positions, before);

        // A new command of the same kind does not change the old step.
        app.reopen_feature(step);
        app.start_modal_extrude_curve(id);
        assert!(app.changed_feature().is_none());
    }

    #[test]
    fn a_surface_step_opens_again_from_the_body_it_made() {
        let mut app = StudioApp::new_headless();
        app.exec_cmd(r#"{"op":"preset","preset":"surface_tools"}"#, false);
        app.open_tool(CreateTool::SurfaceFillet);
        app.selected_ids = app.doc.bodies.iter().take(2).map(|b| b.id).collect();
        app.set_command_value("size", 0.5);
        app.confirm_live_command();
        let made = app.doc.bodies.last().unwrap();
        let (made, before) = (made.id, made.cache.positions.clone());
        let nodes = app.doc.nodes_of(made);
        assert_eq!(nodes.len(), 1);
        let step = app.doc.features[nodes[0].index].id;
        app.params.surf = Default::default();
        app.reopen_feature(step);
        assert_eq!(value(&app, "size"), 0.5);
        app.set_command_value("size", 0.3);
        app.confirm_live_command();
        assert!(!app.toast_err && app.create_tool.is_none(), "{}", app.toast);
        assert_eq!(app.doc.features.len(), 1);
        let after = app
            .doc
            .bodies
            .iter()
            .find(|b| b.id == made)
            .expect("it keeps its number");
        assert_ne!(after.cache.positions, before);
        // The next fillet is a new one.
        app.open_tool(CreateTool::SurfaceFillet);
        assert!(app.changed_feature().is_none());
    }

    #[test]
    fn turning_keeps_the_chosen_pivot_in_place() {
        let (mut app, id) = with_box();
        app.start_modal_rotate();
        app.pivot_custom = Some(DVec3::new(10.0, 0.0, 0.0));
        app.pivot_mode = 4;
        app.start_modal_rotate();
        app.set_command_value("angle", 180.0);
        app.confirm_live_command();
        let b = app.doc.bodies.iter().find(|b| b.id == id).unwrap();
        let middle = (b.cache.aabb_min + b.cache.aabb_max) * 0.5;
        assert!(
            (middle - DVec3::new(20.0, 0.0, 1.5)).length() < 1e-6,
            "{middle:?}"
        );
        // Also when the history is built again.
        app.rebuild_parametric_features();
        let b = app.doc.bodies.iter().find(|b| b.id == id).unwrap();
        assert!((b.cache.aabb_min.x - 18.0).abs() < 1e-6);
    }

    #[test]
    fn digits_lock_axes_with_skeema_keys() {
        let (mut app, _) = with_box();
        app.prefs.skeema_keys = true;
        app.start_modal_move();
        let digit = |app: &mut StudioApp, k: Key, t: &str, modifiers: Modifiers| {
            let e = Event::Key {
                key: k,
                physical_key: None,
                pressed: true,
                repeat: false,
                modifiers,
            };
            press(app, vec![e, Event::Text(t.into())]);
            let p = app.live_spec().unwrap().get("axis").unwrap().clone();
            let Kind::Choice(names) = p.kind else {
                panic!()
            };
            assert!(app.live.typing.is_none());
            names[p.value as usize]
        };
        assert_eq!(digit(&mut app, Key::Num1, "1", Modifiers::NONE), "X");
        assert_eq!(digit(&mut app, Key::Num3, "#", Modifiers::SHIFT), "XZ");
        assert_eq!(digit(&mut app, Key::Num2, "2", Modifiers::NONE), "Y");
        assert_eq!(digit(&mut app, Key::Num2, "2", Modifiers::NONE), "Free");
        press(&mut app, vec![key(Key::Tab)]);
        typed(&mut app, "3");
        press(&mut app, vec![key(Key::Enter)]);
        assert_eq!(value(&app, "distance"), 3.0);
    }

    #[test]
    fn axis_keys_lock_a_move() {
        let (mut app, _) = with_box();
        app.start_modal_move();
        press(&mut app, vec![key(Key::Z)]);
        typed(&mut app, "-1.5");
        press(&mut app, vec![key(Key::Enter)]);
        let ModalKind::Move { vec, .. } = &app.modal.as_ref().unwrap().kind else {
            panic!()
        };
        assert_eq!(*vec, DVec3::new(0.0, 0.0, -1.5));
    }

    #[test]
    fn a_failed_command_stays_open() {
        let (mut app, _) = extruding();
        let curve = |app: &mut StudioApp, id: u64| {
            let Some(ModalKind::ExtrudeCurve { body_id, .. }) =
                app.modal.as_mut().map(|m| &mut m.kind)
            else {
                panic!()
            };
            std::mem::replace(body_id, id)
        };
        let id = curve(&mut app, 9999);
        app.confirm_live_command();
        assert!(app.modal.is_some() && app.toast_err, "{}", app.toast);
        assert!(matches!(app.doc.bodies[0].kind, BodyKind::Curve3D { .. }));
        curve(&mut app, id);
        app.set_command_value("depth", 0.2);
        app.confirm_live_command();
        assert!(app.modal.is_none() && !app.toast_err, "{}", app.toast);
        // The values are offered again.
        assert!(
            app.live
                .last
                .iter()
                .any(|(t, v)| *t == "extrude" && v.contains(&("depth", 0.2)))
        );
    }

    #[test]
    fn every_option_of_every_command_can_be_set() {
        let (mut app, id) = with_box();
        let curve = {
            app.exec_cmd(r#"{"op":"create_curve","kind":"circle","r":1.0}"#, false);
            app.doc.bodies.last().unwrap().id
        };
        let tools = [
            CreateTool::SurfaceFillet,
            CreateTool::FreeformBlend,
            CreateTool::TubeOffset,
            CreateTool::CornerBlend,
            CreateTool::FillSurface,
        ];
        type Start = Box<dyn Fn(&mut StudioApp)>;
        let start: Vec<Start> = vec![
            Box::new(StudioApp::start_modal_move),
            Box::new(StudioApp::start_modal_rotate),
            Box::new(StudioApp::start_modal_scale),
            Box::new(move |a| a.start_modal_extrude_curve(curve)),
            Box::new(move |a| a.start_modal_pipe(curve)),
            Box::new(move |a| a.start_modal_offset_curve(curve)),
        ];
        let start = start
            .into_iter()
            .chain(tools.map(|t| Box::new(move |a: &mut StudioApp| a.open_tool(t)) as _));
        for begin in start {
            app.selected_ids = vec![id];
            begin(&mut app);
            let spec = app.live_spec().expect("the command has a dialog");
            assert!(spec.main().is_some(), "{}", spec.tool);
            for p in &spec.params {
                // Each letter belongs to one option.
                assert_eq!(
                    spec.params.iter().filter(|q| q.key == p.key).count(),
                    1,
                    "{} {}",
                    spec.tool,
                    p.key.name()
                );
                assert!(
                    p.quick.iter().all(|q| p.clamp(*q) == *q),
                    "{} {}",
                    spec.tool,
                    p.id
                );
                let v = match p.kind {
                    Kind::Toggle | Kind::Choice(_) => p.step(false),
                    Kind::Count => p.clamp(p.value + 2.0),
                    _ => p.clamp(if p.max.is_finite() {
                        p.max.min(p.value + 0.05)
                    } else {
                        0.7
                    }),
                };
                app.set_command_value(p.id, v);
                assert!(
                    (value(&app, p.id) - v).abs() < 1e-9,
                    "{} {}",
                    spec.tool,
                    p.id
                );
                app.set_command_value(p.id, p.value);
            }
            app.modal = None;
            app.create_tool = None;
        }
    }

    #[test]
    fn arrangement_survives_the_preferences_file() {
        let (mut app, _) = extruding();
        let spec = app.live_spec().unwrap();
        let prefs = &mut app.prefs.commands;
        prefs.hidden.push(("extrude".into(), "ends".into()));
        prefs.rebind(&spec, "depth", Key::A);
        prefs.move_up(&spec, "draft");
        prefs.presets.push(Preset {
            tool: "extrude".into(),
            name: "Soft = 1".into(),
            values: vec![("depth".into(), 0.75)],
        });
        let read = crate::app::preferences::StudioPrefs::from_text(&app.prefs.to_text());
        assert_eq!(read.commands, app.prefs.commands);
        let spec = app.live_spec().unwrap();
        assert_eq!(spec.params[0].id, "draft");
        // The two options have swapped their letters.
        assert_eq!(
            (
                spec.get("depth").unwrap().key,
                spec.get("draft").unwrap().key
            ),
            (Key::A, Key::D)
        );
        let mut odd = CommandPrefs::default();
        for (k, v) in [
            ("cmd.key", "a/b"),
            ("cmd.key", "a/b/??"),
            ("cmd.preset", "a"),
            ("cmd.what", "x/y"),
        ] {
            odd.read_line(k, v);
        }
        assert_eq!(odd, CommandPrefs::default());
    }

    #[test]
    fn dialog_draws_in_both_modes_for_modals_and_surface_tools() {
        let (mut app, _) = extruding();
        let ctx = egui::Context::default();
        crate::ui::theme::install_studio_fonts(&ctx);
        let screen = Rect::from_min_size(Pos2::ZERO, Vec2::new(1100.0, 700.0));
        app.build_viewport_frame(screen);
        for surface in [false, true] {
            if surface {
                app.doc = StudioDoc::new();
                app.doc.load_preset("surface_tools").unwrap();
                app.sync_doc_changed();
                app.open_tool(CreateTool::SurfaceFillet);
                app.selected_ids = app.doc.bodies.iter().take(2).map(|b| b.id).collect();
            }
            for arranging in [false, true] {
                // The first frame notices the new command.
                let mut out = ctx.run_ui(
                    egui::RawInput {
                        screen_rect: Some(screen),
                        ..Default::default()
                    },
                    |ui| {
                        app.show_live_command(ui.ctx());
                    },
                );
                out.textures_delta.clear();
                app.live.arranging = arranging;
                let mut out = ctx.run_ui(
                    egui::RawInput {
                        screen_rect: Some(screen),
                        ..Default::default()
                    },
                    |ui| {
                        app.show_live_command(ui.ctx());
                        let painter = ui.painter().clone();
                        app.paint_live_command(&painter, screen, &app.theme());
                    },
                );
                out.textures_delta.clear();
                assert!(out.shapes.len() > 20, "{}", out.shapes.len());
                let area = ctx
                    .memory(|m| m.area_rect(egui::Id::unique("aether_live_command")))
                    .unwrap();
                assert!(screen.contains_rect(area), "{area:?}");
            }
        }
    }
}
