//! Keys and typed numbers while a command runs.

use eframe::egui::{self, Event, Key, Modifiers, Pos2};

use crate::app::state::StudioApp;
use crate::tools::param::{Kind, Param, Spec};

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

impl StudioApp {
    /// Handles the keys of this frame for the running command and returns those it does not use.
    pub fn live_command_keys(&mut self, ctx: &egui::Context) -> Vec<(Key, Modifiers)> {
        let (events, mods) = ctx.input(|i| (i.events.clone(), i.modifiers));
        let mut rest = Vec::new();
        for event in events {
            if self.sync_live_command().is_none() {
                if let Event::Key {
                    key,
                    pressed: true,
                    modifiers,
                    ..
                } = event
                {
                    rest.push((key, modifiers));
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
                        rest.push((key, modifiers));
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
            Key::ArrowUp | Key::ArrowDown | Key::ArrowLeft | Key::ArrowRight
                if spec.tool == "move_cv" =>
            {
                self.step_points(key, mods.shift);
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
        // The directions of the surface itself.
        if let (Some(Kind::Choice(names)), Key::N | Key::U | Key::V) =
            (spec.get("axis").map(|p| p.kind), key)
        {
            let own: &[&str] = match key {
                Key::N => &["Normal"],
                Key::U => &["U", "Along"],
                _ => &["V"],
            };
            if let Some(i) = names.iter().position(|n| own.contains(n)) {
                self.set_command_value("axis", i as f64);
                return true;
            }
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

    /// Moves the points by a step of the grid, or a tenth of it: up and down out of the surface,
    /// left and right along it.
    pub(crate) fn step_points(&mut self, key: Key, fine: bool) {
        let Some(spec) = self.live_spec() else { return };
        let Some((axis, value)) = spec.get("axis").zip(spec.get("distance")) else {
            return;
        };
        let (Kind::Choice(names), value) = (axis.kind, value.value) else {
            return;
        };
        let now = names[axis.value as usize];
        let across = matches!(key, Key::ArrowLeft | Key::ArrowRight);
        let wanted = match (across, now) {
            (false, "Free" | "U" | "V" | "Along") => "Normal",
            (true, "Free" | "Normal") if names.contains(&"U") => "U",
            (true, "Free" | "Normal") => "Along",
            (_, now) => now,
        };
        // Another way is another step, and the first one stays.
        let turns = wanted != now;
        if turns && value != 0.0 {
            self.confirm_modal();
            self.start_modal_move();
        }
        let from = if turns { 0.0 } else { value };
        let step = self.snap.linear_step.max(0.01) * if fine { 0.1 } else { 1.0 };
        let sign = if matches!(key, Key::ArrowUp | Key::ArrowRight) {
            1.0
        } else {
            -1.0
        };
        self.live.armed = None;
        if let Some(i) = names.iter().position(|n| *n == wanted) {
            self.set_command_value("axis", i as f64);
        }
        self.set_command_value("distance", from + sign * step);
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
}
