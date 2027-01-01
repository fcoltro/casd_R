//! Pie menus that open while a key is held: hold, point at a slice, let go.
//!
//! A short press without moving keeps the meaning the key has anyway. Shading modes and views
//! are shown while the cursor is on their slice, and go back if nothing is chosen.

use std::time::{Duration, Instant};

use eframe::egui::{self, Event, Key, Modifiers, Pos2, Rect};

use crate::app::state::StudioApp;
use crate::selection::pick::pick_surface_point;
use crate::ui::pie::{PieItem, radial_pie};
use crate::view::camera::Camera;

/// The longest press that still counts as a tap.
const TAP: Duration = Duration::from_millis(220);

/// How far the cursor must go before a slice is chosen.
pub const DEAD_RADIUS: f32 = 22.0;

/// A pie whose key is held.
#[derive(Debug)]
pub struct HeldPie {
    pub key: Key,
    mods: Modifiers,
    pub center: Pos2,
    since: Instant,
    moved: bool,
    shown: Option<&'static str>,
    /// Shading and camera before anything was tried out.
    before: Option<(i32, Camera)>,
}

const fn item(label: &'static str, action: &'static str) -> PieItem {
    PieItem {
        label,
        kbd: "",
        action,
    }
}

/// The slices of a pie, clockwise from the top. An empty action leaves the slot free.
pub fn pie(key: Key) -> Option<(&'static str, &'static [PieItem])> {
    const CURVES: &[PieItem] = &[
        item("Spline", "tool_spline"),
        item("Line", "tool_line"),
        item("Circle", "tool_circle"),
        item("Slot", "tool_slot"),
        item("Bridge", "bridge_curves"),
        item("Offset", "offset_curve"),
        item("Rectangle", "tool_rect"),
        item("From Edge", "extract_edge_curve"),
    ];
    const SURFACES: &[PieItem] = &[
        item("Blend", "tool_blend"),
        item("Fillet", "fillet"),
        item("Sweep", "sweep"),
        item("Fill", "tool_fill"),
        item("Extrude", "extrude_curve"),
        item("Revolve", "revolve_curve"),
        item("Tube Offset", "tool_tube"),
        item("Loft", "loft"),
    ];
    const EDIT: &[PieItem] = &[
        item("Trim", "tool_trim"),
        item("Extend", "tool_extend"),
        item("Round", "tool_round"),
        item("Join", "join"),
        item("Unjoin", "unjoin"),
        item("Thicken", "tool_thicken"),
        item("Mirror", "tool_mirror"),
        item("Array", "tool_array"),
    ];
    const SHADING: &[PieItem] = &[
        item("Studio", "sh_0"),
        item("Ceramic", "sh_7"),
        item("Chrome", "sh_8"),
        item("Zebra", "sh_1"),
        item("X-Ray", "sh_5"),
        item("Curvature", "sh_3"),
        item("Normals", "sh_4"),
        item("By Type", "sh_6"),
    ];
    const VISIBILITY: &[PieItem] = &[
        item("Show All", "show_all"),
        item("Isolate", "isolate"),
        item("Hide", "hide"),
        item("Invert", "invert_visibility"),
        item("Edges", "toggle_wire"),
        item("Combs", "toggle_combs"),
    ];
    const PICK: &[PieItem] = &[
        item("Everything", "mode_all"),
        item("Points", "mode_cv"),
        item("Edges", "mode_edge"),
        item("Faces", "mode_face"),
        item("Bodies", "mode_body"),
    ];
    const PIVOT: &[PieItem] = &[
        item("Middle", "pivot_0"),
        item("First", "pivot_1"),
        item("Last", "pivot_2"),
        item("Origin", "pivot_3"),
        item("Pick Point", "pivot_4"),
    ];
    const CAMERA: &[PieItem] = &[
        item("Top", "view_top"),
        item("Back", "view_back"),
        item("Right", "view_right"),
        item("Selected", "frame_selection"),
        item("Front", "view_front"),
        item("Fit All", "frame_all"),
        item("Left", "view_left"),
        item("3D", "view_iso"),
    ];
    Some(match key {
        Key::A => ("Curves", CURVES),
        Key::S => ("Surfaces", SURFACES),
        Key::D => ("Edit", EDIT),
        Key::Z => ("Shading", SHADING),
        Key::V => ("Visibility", VISIBILITY),
        Key::T => ("Pick", PICK),
        Key::C => ("Pivot", PIVOT),
        Key::Backtick => ("Camera", CAMERA),
        _ => return None,
    })
}

impl StudioApp {
    /// Opens the pie of `key`, if it has one.
    pub fn hold_pie(&mut self, key: Key, mods: Modifiers) -> bool {
        if mods.any() || pie(key).is_none() {
            return false;
        }
        self.held_pie = Some(HeldPie {
            key,
            mods,
            center: self.last_pointer,
            since: Instant::now(),
            moved: false,
            shown: None,
            before: None,
        });
        true
    }

    /// Follows the held pie. Returns whether the keyboard belongs to it.
    pub fn held_pie_keys(&mut self, ctx: &egui::Context) -> bool {
        let Some(pie) = &self.held_pie else {
            return false;
        };
        let key = pie.key;
        let (released, escape, focused) = ctx.input(|i| {
            let up = i
                .events
                .iter()
                .any(|e| matches!(e, Event::Key { key: k, pressed: false, .. } if *k == key));
            (up, i.key_pressed(Key::Escape), i.focused)
        });
        if escape || !focused {
            self.close_pie(None);
        } else if released {
            let (choice, tap) = (pie.shown, !pie.moved && pie.since.elapsed() < TAP);
            let mods = pie.mods;
            self.close_pie(choice);
            if tap {
                self.tap_key(key, mods);
            }
        }
        true
    }

    /// Puts back what was only tried out, and runs the chosen action.
    fn close_pie(&mut self, choice: Option<&'static str>) {
        let Some(pie) = self.held_pie.take() else {
            return;
        };
        self.restore_view(pie.before);
        if let Some(action) = choice {
            self.run_action(action);
        }
    }

    fn restore_view(&mut self, before: Option<(i32, Camera)>) {
        if let Some((mode, cam)) = before {
            self.shader_mode = mode;
            self.cam = cam;
        }
    }

    pub fn show_held_pie(&mut self, ctx: &egui::Context) {
        let Some(held) = &mut self.held_pie else {
            return;
        };
        let Some((title, items)) = pie(held.key) else {
            return;
        };
        let pos = ctx.pointer_hover_pos().unwrap_or(held.center);
        held.moved |= pos.distance(held.center) > DEAD_RADIUS;
        // Not at once, so that a tap does not flash.
        if !held.moved && held.since.elapsed() < TAP {
            ctx.request_repaint_after(TAP);
            return;
        }
        let center = held.center;
        let theme = self.theme();
        let out = radial_pie(ctx, center, items, &theme, Some(title));
        let Some(held) = &mut self.held_pie else {
            return;
        };
        if held.shown != out.hovered {
            held.shown = out.hovered;
            let before = held.before.take();
            self.restore_view(before);
            if let Some(a) = out
                .hovered
                .filter(|a| a.starts_with("sh_") || a.starts_with("view_"))
            {
                let now = (self.shader_mode, self.cam.clone());
                if let Some(held) = &mut self.held_pie {
                    held.before = Some(now);
                }
                self.run_action(a);
            }
        }
        if out.clicked {
            self.close_pie(out.hovered);
        }
    }

    // ------------------------------------------------------------------------------- pivot

    /// The point that turning and scaling keep in place.
    pub fn pivot_point(&self, ids: &[u64]) -> kernel_math::DVec3 {
        let one = |id: Option<&u64>| {
            id.map_or_else(
                || self.compute_selection_pivot(ids),
                |id| self.compute_selection_pivot(&[*id]),
            )
        };
        match self.pivot_mode {
            1 => one(ids.first()),
            2 => one(ids.last()),
            3 => kernel_math::DVec3::ZERO,
            4 => self
                .pivot_custom
                .unwrap_or_else(|| self.compute_selection_pivot(ids)),
            _ => self.compute_selection_pivot(ids),
        }
    }

    /// Chooses the pivot. The last mode lets the next click in the viewport place it.
    pub fn set_pivot_mode(&mut self, mode: usize) {
        self.pivot_mode = mode.min(4);
        self.pivot_picking = self.pivot_mode == 4;
        if self.pivot_picking {
            self.set_toast("Click the point to turn and scale around", false);
        }
        self.update_modal_pivot();
    }

    fn update_modal_pivot(&mut self) {
        use crate::selection::modal::ModalKind;
        let ids = match self.modal.as_ref().map(|m| &m.kind) {
            Some(ModalKind::Rotate { ids, .. } | ModalKind::Scale { ids, .. }) => ids.clone(),
            _ => return,
        };
        let point = self.pivot_point(&ids);
        if let Some(ModalKind::Rotate { pivot, .. } | ModalKind::Scale { pivot, .. }) =
            self.modal.as_mut().map(|m| &mut m.kind)
        {
            *pivot = point;
        }
    }

    /// Places the pivot at a corner, edge or surface under the cursor.
    pub fn pick_pivot(&mut self, rect: Rect, pos: Pos2) {
        let point =
            crate::view::snap::snap_measure_point(&self.doc, &self.cam, &self.last_vp, rect, pos)
                .map(|p| p.pos)
                .or_else(|| pick_surface_point(&self.doc, &self.cam, rect, pos));
        let Some(point) = point else {
            self.set_toast("There is nothing under the cursor", true);
            return;
        };
        self.pivot_custom = Some(point);
        self.pivot_picking = false;
        self.update_modal_pivot();
        self.set_toast("Pivot placed", false);
    }

    // ------------------------------------------------------------------------------- view actions

    /// Runs the actions that only the pies have. Returns whether `action` is one.
    pub fn run_pie_action(&mut self, action: &str) -> bool {
        if let Some(view) = action.strip_prefix("view_") {
            self.cam.snap_view_animated(view);
        } else if let Some(mode) = action.strip_prefix("pivot_").and_then(|m| m.parse().ok()) {
            self.set_pivot_mode(mode);
        } else {
            match action {
                "frame_all" => self.cam.frame_scene_animated(&self.doc, &[]),
                "frame_selection" => self.cam.frame_scene_animated(&self.doc, &self.selected_ids),
                "sh_4" => self.shader_mode = 4,
                "sh_5" => self.shader_mode = 5,
                "sh_6" => self.shader_mode = 6,
                "skeema_keys" => {
                    self.prefs.skeema_keys ^= true;
                    self.persist_prefs();
                    let on = self.prefs.skeema_keys;
                    self.set_toast(
                        if on {
                            "Keys: Q W E move, turn, scale"
                        } else {
                            "Keys: G R S move, turn, scale"
                        },
                        false,
                    );
                }
                "invert_visibility" => self.invert_visibility(),
                _ => return false,
            }
        }
        true
    }

    fn invert_visibility(&mut self) {
        self.doc
            .push_feature_edit_undo("visibility", "Invert visibility");
        for b in &mut self.doc.bodies {
            b.visible = !b.visible;
        }
        self.selected_ids.clear();
        self.picked_face = None;
        self.picked_edges = None;
        self.picked_cv = None;
        self.sync_doc_changed();
    }

    /// The key that does in the standard layout what `key` does in the Skeema layout.
    pub fn standard_key(&self, key: Key, mods: Modifiers) -> Key {
        if !self.prefs.skeema_keys || mods.any() {
            return key;
        }
        match key {
            Key::Q => Key::G,
            Key::W => Key::R,
            Key::E => Key::S,
            other => other,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const KEYS: [Key; 8] = [
        Key::A,
        Key::S,
        Key::D,
        Key::Z,
        Key::V,
        Key::T,
        Key::C,
        Key::Backtick,
    ];

    /// One frame with the cursor at `pos`, in which `key` may go down or up.
    fn frame(app: &mut StudioApp, ctx: &egui::Context, pos: Pos2, key: Option<(Key, bool)>) {
        let mut events = vec![Event::PointerMoved(pos)];
        events.extend(key.map(|(key, pressed)| Event::Key {
            key,
            physical_key: None,
            pressed,
            repeat: false,
            modifiers: Modifiers::NONE,
        }));
        let screen = Rect::from_min_size(Pos2::ZERO, egui::vec2(1000.0, 800.0));
        let input = egui::RawInput {
            screen_rect: Some(screen),
            events,
            focused: true,
            ..Default::default()
        };
        let mut out = ctx.run_ui(input, |ui| {
            if let Some((key, true)) = key {
                app.hold_pie(key, Modifiers::NONE);
            } else {
                app.held_pie_keys(ui.ctx());
            }
            app.show_held_pie(ui.ctx());
        });
        out.textures_delta.clear();
    }

    #[test]
    fn every_slice_does_something() {
        for key in KEYS {
            for slice in pie(key).unwrap().1 {
                let arm = |end| {
                    include_str!("../app/actions.rs")
                        .contains(&format!("\"{}\" {end}", slice.action))
                };
                let known = arm("=>") || arm("|");
                let mut app = StudioApp::new_headless();
                assert!(
                    known || app.run_pie_action(slice.action),
                    "{}",
                    slice.action
                );
            }
        }
    }

    #[test]
    fn letting_go_over_a_slice_chooses_it_and_looking_does_not() {
        let mut app = StudioApp::new_headless();
        let ctx = egui::Context::default();
        crate::ui::theme::install_studio_fonts(&ctx);
        let c = Pos2::new(500.0, 400.0);
        app.last_pointer = c;
        let (right, left) = (c + egui::vec2(80.0, 0.0), c - egui::vec2(80.0, 0.0));
        frame(&mut app, &ctx, c, Some((Key::Z, true)));
        frame(&mut app, &ctx, right, None);
        assert_eq!(app.shader_mode, 8, "shown while the cursor is on it");
        frame(&mut app, &ctx, left, None);
        assert_eq!(app.shader_mode, 4);
        frame(&mut app, &ctx, c, None);
        assert_eq!(app.shader_mode, 0);
        frame(&mut app, &ctx, c, Some((Key::Z, false)));
        assert!(app.held_pie.is_none() && app.shader_mode == 0);

        frame(&mut app, &ctx, c, Some((Key::Z, true)));
        frame(&mut app, &ctx, right, None);
        frame(&mut app, &ctx, right, Some((Key::Z, false)));
        assert_eq!(app.shader_mode, 8);

        // A tap is not a pie.
        app.selected_ids = vec![app.doc.bodies[0].id];
        frame(&mut app, &ctx, c, Some((Key::S, true)));
        frame(&mut app, &ctx, c, Some((Key::S, false)));
        assert!(matches!(
            app.modal.as_ref().unwrap().kind,
            crate::selection::modal::ModalKind::Scale { .. }
        ));
    }

    #[test]
    fn a_camera_held_at_a_view_goes_on_from_the_mouse() {
        let mut cam = Camera::default();
        cam.snap_view_animated("front");
        cam.yaw = -std::f64::consts::FRAC_PI_2;
        cam.pitch = 0.0;
        cam.orbit_to_views(20.0, 10.0);
        assert_eq!(cam.pitch, 0.01, "held at the front view");
        cam.orbit_to_views(80.0, 30.0);
        assert!(cam.pitch > 0.2, "free again beyond 26 degrees");
    }
}
