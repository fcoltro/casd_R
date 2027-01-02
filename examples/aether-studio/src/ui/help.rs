//! The windows with the shortcuts and about the application.

use eframe::egui::{self, RichText, Vec2};
use kernel_math::DVec3;

use crate::app::state::StudioApp;
use crate::ui::theme::font;
use crate::ui::theme::{ACCENT, GOLD, GREEN, ORANGE, TEAL, VIOLET, hairline, kbd_badge};

impl StudioApp {
    /// Computes the live 3D cursor world coordinate by intersecting the pointer ray with the active
    /// Construction Plane (or World XY plane `z = 0`).
    pub fn cursor_world_3d(&self) -> Option<DVec3> {
        let rect = self.last_viewport_rect;
        if rect.width() < 2.0 || rect.height() < 2.0 {
            return None;
        }
        let (ro, rd) = self.cam.ray(rect, self.last_pointer);
        let (plane_o, plane_n) = if let Some(cp) = &self.cplane {
            (cp.origin, cp.n)
        } else {
            (DVec3::ZERO, DVec3::Z)
        };
        let denom = rd.dot(plane_n);
        if denom.abs() < 1e-8 {
            return None;
        }
        let t = (plane_o - ro).dot(plane_n) / denom;
        if t > 0.0 && t < 1e5 {
            Some(ro + rd * t)
        } else {
            None
        }
    }

    /// Renders Keyboard Shortcuts (`F1`) and About Aether Studio desktop modals.
    pub fn show_help_modals(&mut self, ctx: &egui::Context) {
        let theme = self.theme();
        let esc = ctx.input(|i| i.key_pressed(egui::Key::Escape));
        if self.eng.shortcuts_open {
            let mut open = self.eng.shortcuts_open && !esc;
            let modal_w = (ctx.content_rect().width() - 48.0).clamp(440.0, 620.0);
            egui::Window::new("Keys and Mouse (F1)")
                .open(&mut open)
                .collapsible(false)
                .resizable(false)
                .default_width(modal_w)
                .anchor(egui::Align2::CENTER_CENTER, Vec2::ZERO)
                .show(ctx, |ui| {
                    ui.columns(2, |c| {
                        c[0].label(
                            RichText::new("Viewport & Navigation")
                                .size(font::SMALL)
                                .strong()
                                .color(theme.readable_accent(ACCENT)),
                        );
                        c[0].add_space(3.0);
                        for (k, v) in [
                            ("LMB Click / Drag", "Select / Box Select (L→R Win, R→L Cross)"),
                            ("MMB Drag", "Orbit 3D Camera (or Alt+LMB)"),
                            ("RMB / Shift+MMB", "Pan 3D Camera"),
                            ("Scroll Wheel", "Smooth Zoom"),
                            ("/ · Home · Shift+F", "Frame Scene / Selection (or MMB×2)"),
                            ("V", "Box Select Lock (Ignore Gizmos)"),
                            ("M / N", "3D Caliper Measure / Toggle 3D Snaps"),
                            ("2×Click 3D", "Edit the Curves Inside an Object"),
                            ("Click Gizmo", "Type Exact Value (Drag for Freehand)"),
                            ("Space", "Align / Clear CPlane"),
                            ("[  /  ]", "Toggle Browser / Inspector"),
                            ("F / Ctrl+K", "Fuzzy Command Palette"),
                            ("Shift+Q / RMB", "Pie Menu / Context Menu"),
                            ("Hold `  Z  V", "Camera / Shading / Visibility Pie"),
                            ("Alt+MMB Drag", "Orbit, Holding at Straight Views"),
                            ("Esc", "Step-Back Cancel / Clear Selection"),
                        ] {
                            c[0].horizontal(|ui| {
                                kbd_badge(ui, &theme, k, Some(GOLD));
                                ui.label(RichText::new(v).size(font::SMALL).color(theme.text));
                            });
                        }

                        c[1].label(
                            RichText::new("Modeling, Analysis & Project")
                                .size(font::SMALL)
                                .strong()
                                .color(theme.readable_accent(TEAL)),
                        );
                        c[1].add_space(3.0);
                        for (k, v) in [
                            ("1 / 2 / 3 / 4 / 5", "Points / edges / faces / objects / all"),
                            ("E / P / O", "Extrude / Pipe / Offset a Curve"),
                            ("G / R / S", "Modal Move / Rotate / Scale"),
                            ("Hold A  S  D", "Curve / Surface / Edit Tools Pie"),
                            ("Hold T  C", "What a Click Picks / Pivot Pie"),
                            ("B", "Fillet Between Two Surfaces"),
                            ("L / Shift+P", "Loft / Sweep"),
                            ("T / W", "Rep Colors / Wireframe Overlay"),
                            ("F2 / Dbl-Click", "Inline Rename Body"),
                            ("Alt+1 / Alt+2", "Curves & Surfaces / Inspect"),
                            ("Ctrl+T / Ctrl+W", "New Document Tab / Close Tab"),
                            ("Ctrl+S / Ctrl+O", "Save / Open .aetherproj"),
                            ("Ctrl+Z / Ctrl+Y", "Undo / Redo Timeline"),
                        ] {
                            c[1].horizontal(|ui| {
                                kbd_badge(ui, &theme, k, Some(ORANGE));
                                ui.label(RichText::new(v).size(font::SMALL).color(theme.text));
                            });
                        }
                    });
                    hairline(ui, &theme);
                    let mut keys = self.prefs.skeema_keys;
                    if ui.checkbox(&mut keys, "Skeema keys: Q W E move, turn and scale · 1 2 3 lock X Y Z").changed() {
                        self.run_action("skeema_keys");
                    }
                    ui.horizontal(|ui| {
                        ui.label(
                            RichText::new("Tip: Press F or Ctrl+K anytime to search all CAD commands · Press Esc to close.")
                                .size(font::SMALL)
                                .color(theme.muted),
                        );
                    });
                });
            self.eng.shortcuts_open = open;
        }

        if self.eng.about_open {
            let mut open = self.eng.about_open && !esc;
            egui::Window::new("About Aether Studio")
                .open(&mut open)
                .collapsible(false)
                .resizable(false)
                .default_width(452.0)
                .anchor(egui::Align2::CENTER_CENTER, Vec2::ZERO)
                .show(ctx, |ui| {
                    ui.label(
                        RichText::new("Aether Studio · NURBS Curves & Surfaces")
                            .size(font::TITLE)
                            .strong()
                            .color(theme.accent),
                    );
                    ui.label(
                        RichText::new("Powered by aether-kernel (zero-dependency Rust CAD crates · #![forbid(unsafe_code)])")
                            .size(font::TEXT)
                            .color(theme.muted),
                    );
                    hairline(ui, &theme);
                    for (tag, desc, col) in [
                        ("Curves", "Lines, arcs, splines, helices and more as exact NURBS, each one an object of its own", ACCENT),
                        ("Surfaces", "Loft, sweep, revolve, pipe, patches over any number of sides, trims", GREEN),
                        ("Blends", "Fillets between two surfaces: linear, arc, chord, G1, G2 or G3, and corners between them", TEAL),
                        ("Class A", "Single-span Bézier surfaces, matching up to G3, fairing, zebra and isophotes", GOLD),
                        ("History", "Every step can be changed again, and its numbers can follow formulas", ORANGE),
                        ("Files", "STEP, IGES, DXF, SVG, and meshes as OBJ, PLY, STL, 3MF and GLB", VIOLET),
                    ] {
                        ui.horizontal_wrapped(|ui| {
                            ui.label(
                                RichText::new(format!("{tag}:"))
                                    .strong()
                                    .size(font::TEXT)
                                    .color(theme.readable_accent(col)),
                            );
                            ui.label(RichText::new(desc).size(font::SMALL).color(theme.text));
                        });
                    }
                });
            self.eng.about_open = open;
        }
    }
}
