//! Desktop Application Utilities & Help Modals for Aether Studio:
//! - Live 3D Cursor World Coordinate ray-plane intersection (`cursor_world_3d`)
//! - Keyboard Shortcuts Reference Modal (`F1`) & About Aether Studio Modal

use eframe::egui::{self, RichText, Vec2};
use kernel_math::DVec3;

use crate::app::StudioApp;
use crate::theme::{ACCENT, GOLD, GREEN, ORANGE, TEAL, VIOLET, hairline, kbd_badge};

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
            egui::Window::new("Keyboard Shortcuts & Controls (F1)")
                .open(&mut open)
                .collapsible(false)
                .resizable(false)
                .default_width(modal_w)
                .anchor(egui::Align2::CENTER_CENTER, Vec2::ZERO)
                .show(ctx, |ui| {
                    ui.columns(2, |c| {
                        c[0].label(
                            RichText::new("VIEWPORT & NAVIGATION")
                                .size(9.8)
                                .strong()
                                .color(theme.readable_accent(ACCENT)),
                        );
                        c[0].add_space(3.0);
                        for (k, v) in [
                            ("LMB Click / Drag", "Select / Box Select (L→R Win, R→L Cross)"),
                            ("MMB Drag", "Orbit 3D Camera (or Alt+LMB)"),
                            ("RMB / Shift+MMB", "Pan 3D Camera"),
                            ("Scroll Wheel", "Smooth Zoom"),
                            ("/ · Home · ⇧F", "Frame Scene / Selection (or MMB×2)"),
                            ("V", "Box Select Lock (Ignore Gizmos)"),
                            ("M / N", "3D Caliper Measure / Toggle 3D Snaps"),
                            ("2×Click 3D", "Face Push/Pull · Edge Bevel · Body Fit"),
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
                                ui.label(RichText::new(v).size(10.3).color(theme.text));
                            });
                        }

                        c[1].label(
                            RichText::new("MODELING, ANALYSIS & PROJECT")
                                .size(9.8)
                                .strong()
                                .color(theme.readable_accent(TEAL)),
                        );
                        c[1].add_space(3.0);
                        for (k, v) in [
                            ("1 / 2 / 3 / 4 / 5", "CV / Edge / Face / Body / All"),
                            ("K", "2D Parametric Sketch / On Face"),
                            ("G / R / S", "Modal Move / Rotate / Scale"),
                            ("Hold A  S  D", "Curve / Surface / Edit Tools Pie"),
                            ("Hold T  C", "What a Click Picks / Pivot Pie"),
                            ("B / E / O", "Fillet / Push-Pull / Shell"),
                            ("Q / C / L / ⇧P", "Boolean Cut / Split / Loft / Sweep"),
                            ("T / W", "Rep Colors / Wireframe Overlay"),
                            ("F2 / Dbl-Click", "Inline Rename Body"),
                            ("Alt+1 .. Alt+4", "Switch CAD Workbench"),
                            ("Ctrl+T / Ctrl+W", "New Document Tab / Close Tab"),
                            ("Ctrl+S / Ctrl+O", "Save / Open .aetherproj v4"),
                            ("Ctrl+Z / Ctrl+Y", "Undo / Redo Timeline"),
                        ] {
                            c[1].horizontal(|ui| {
                                kbd_badge(ui, &theme, k, Some(ORANGE));
                                ui.label(RichText::new(v).size(10.3).color(theme.text));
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
                                .size(10.0)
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
                        RichText::new("Aether Studio · Pure-Rust Parametric & Direct CAD")
                            .size(14.5)
                            .strong()
                            .color(theme.accent),
                    );
                    ui.label(
                        RichText::new("Powered by aether-kernel (zero-dependency Rust CAD crates · #![forbid(unsafe_code)])")
                            .size(10.6)
                            .color(theme.muted),
                    );
                    hairline(ui, &theme);
                    for (tag, desc, col) in [
                        ("Geometry & B-Rep", "Exact NURBS, Class-A G0–G3 + Isophotes, xNURBS, SubD, SSI, Curved Booleans, Fillets", ACCENT),
                        ("Parametric Sketch", "Live Feature Tree & Replay, 3D Projection, Marquee Select, Patterns, =fx Smart Dimensions", GREEN),
                        ("Sheet Metal", "DIN 6935 Gauge/K-Factor Flange Tree, 2D Flat Pattern Unfold, Multi-Qty Nesting & Bend Tables", TEAL),
                        ("Assembly & Motion", "SE(3) Mates, Gear/Rack-Pinion, Joint Limits, Rigid Sub-Assemblies, 60 FPS BVH Playback", GOLD),
                        ("Inspect & Mesh", "Mass/Inertia, Shortest Distance, Section Slices, Mold Draft/Split, Feature Recognition & QEM", ORANGE),
                        ("Interchange & SDK", "STEP AP242 Sub-Assemblies+PMI, IGES 5.3, 3MF, GLB, STL, OBJ, PLY, .aetherproj v4 & C-ABI", VIOLET),
                    ] {
                        ui.horizontal_wrapped(|ui| {
                            ui.label(
                                RichText::new(format!("{tag}:"))
                                    .strong()
                                    .size(10.4)
                                    .color(theme.readable_accent(col)),
                            );
                            ui.label(RichText::new(desc).size(10.1).color(theme.text));
                        });
                    }
                });
            self.eng.about_open = open;
        }
    }
}
