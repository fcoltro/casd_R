//! Desktop Application Utilities & Help Modals for Aether Studio:
//! - Live 3D Cursor World Coordinate ray-plane intersection (`cursor_world_3d`)
//! - Keyboard Shortcuts Reference Modal (`F1`) & About Aether Studio Modal

use eframe::egui::{self, RichText, Vec2};
use kernel_math::DVec3;

use crate::app::StudioApp;
use crate::theme::{ACCENT, GOLD, ORANGE, RED, TEAL, VIOLET, hairline};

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
        if self.eng.shortcuts_open {
            let mut open = self.eng.shortcuts_open;
            egui::Window::new("Keyboard Shortcuts & Controls (F1)")
                .open(&mut open)
                .collapsible(false)
                .resizable(false)
                .default_width(540.0)
                .anchor(egui::Align2::CENTER_CENTER, Vec2::ZERO)
                .show(ctx, |ui| {
                    ui.columns(2, |c| {
                        c[0].label(RichText::new("VIEWPORT & NAVIGATION").size(10.0).strong().color(ACCENT));
                        for (k, v) in [
                            ("LMB / MMB Drag", "Orbit 3D Camera"),
                            ("RMB / Alt+LMB", "Pan 3D Camera"),
                            ("Ctrl+LMB / V", "Box Select (L→R Win / R→L Cross)"),
                            ("Scroll Wheel", "Smooth Zoom"),
                            ("/", "Frame Scene / Selection"),
                            ("M", "3D Point-to-Point Caliper"),
                            ("Space", "Align / Clear CPlane"),
                            ("[  /  ]", "Toggle Browser / Inspector"),
                            ("F / Ctrl+K", "Fuzzy Command Palette"),
                            ("Shift+Q / RMB", "Pie Menu / Context Menu"),
                        ] {
                            c[0].horizontal(|ui| {
                                ui.label(RichText::new(format!("{k:<15}")).monospace().size(10.3).color(GOLD));
                                ui.label(RichText::new(v).size(10.5).color(theme.text));
                            });
                        }

                        c[1].label(RichText::new("MODELING & WORKBENCHES").size(10.0).strong().color(TEAL));
                        for (k, v) in [
                            ("1 / 2 / 3 / 4 / 5", "CV / Edge / Face / Body / All"),
                            ("K", "Open 2D Sketcher / On Face"),
                            ("G / R / S", "Modal Move / Rotate / Scale"),
                            ("B / E / O", "Fillet / Push-Pull / Shell"),
                            ("Q / C / L", "Boolean Cut / Plane Cut / Loft"),
                            ("F2 / Dbl-Click", "Inline Rename Body"),
                            ("Alt+1 .. Alt+7", "Switch CAD/CAE/CAM Workbench"),
                            ("Ctrl+T / Ctrl+N", "New Tab / Clear Scene"),
                            ("Ctrl+⇧S / ⇧O", "Save / Open .aetherproj"),
                            ("Ctrl+Z / Ctrl+Y", "Undo / Redo History"),
                        ] {
                            c[1].horizontal(|ui| {
                                ui.label(RichText::new(format!("{k:<16}")).monospace().size(10.3).color(ORANGE));
                                ui.label(RichText::new(v).size(10.5).color(theme.text));
                            });
                        }
                    });
                    hairline(ui, &theme);
                    ui.horizontal(|ui| {
                        ui.label(
                            RichText::new("Tip: Press F or Ctrl+K anytime to search all 100+ CAD/CAE/CAM commands.")
                                .size(10.2)
                                .color(theme.muted),
                        );
                    });
                });
            self.eng.shortcuts_open = open;
        }

        if self.eng.about_open {
            let mut open = self.eng.about_open;
            egui::Window::new("About Aether Studio")
                .open(&mut open)
                .collapsible(false)
                .resizable(false)
                .default_width(430.0)
                .anchor(egui::Align2::CENTER_CENTER, Vec2::ZERO)
                .show(ctx, |ui| {
                    ui.label(RichText::new("Aether Studio · Pure-Rust CAD / CAE / CAM").size(14.5).strong().color(theme.accent));
                    ui.label(RichText::new("Powered by aether-kernel (20 zero-dependency Rust crates, #![forbid(unsafe_code)])").size(10.8).color(theme.muted));
                    hairline(ui, &theme);
                    for (tag, desc, col) in [
                        ("Geometry & B-Rep", "Exact NURBS, Class-A G0–G3, xNURBS, SubD, SSI, Curved Booleans, Choi-Ju Fillets", ACCENT),
                        ("Sheet Metal & HLR", "DIN 6935 K-Factor Fold/Unfold, Concave Nesting, BVH Hidden-Line 4-View SVG/DXF", TEAL),
                        ("Assembly & GD&T", "SE(3) Lie-Algebra Mates, Kinematics, BVH Clearance, 10k Monte-Carlo Stack-Up", GOLD),
                        ("CAM & 3D Printing", "2.5D Pocket, 3-Axis & 3+2 5-Axis Gouge-Checked Milling, Gyroid FDM Slicer", ORANGE),
                        ("FEA & Generative", "TET4/TET10 Static & Modal, Fourier Thermal, 3D SIMP Topology Optimization", RED),
                        ("Interchange & SDK", "STEP AP242+PMI, IGES 5.3, 3MF, GLB, STL, OBJ, PLY, .aetherb, JSON-RPC & C-ABI", VIOLET),
                    ] {
                        ui.horizontal_wrapped(|ui| {
                            ui.label(RichText::new(format!("{tag}:")).strong().size(10.5).color(col));
                            ui.label(RichText::new(desc).size(10.2).color(theme.text));
                        });
                    }
                });
            self.eng.about_open = open;
        }
    }
}
