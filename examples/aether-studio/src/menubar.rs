//! Desktop Application Chrome for Aether Studio:
//! - Docked Top Application Menu Bar (`File`, `Edit`, `View`, `Create`, `Modify`, `Workbenches`, `Help`)
//!   with inline Workbench Switcher Pills, `fx` Formula Sheet toggle, Units selector & `F1` help
//! - Docked Bottom Desktop Status Bar (Workbench badge, Selection/Volume readout, live 3D Cursor
//!   Coordinates, Undo/Redo depth, Kernel timing, Modified indicator)
//! - Keyboard Shortcuts Reference Modal (`F1`) & About Aether Studio Modal

use eframe::egui::{self, Color32, CornerRadius, Frame, Margin, RichText, Stroke, Vec2};
use kernel_math::DVec3;

use crate::app::{CreateTool, SelectMode, StudioApp};
use crate::icons::{CadIcon, icon_button};
use crate::theme::{ACCENT, GOLD, GREEN, ORANGE, RED, StudioTheme, TEAL, ThemeMode, VIOLET, hairline};
use crate::workbenches::{ActiveWorkbench, LengthUnit};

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

    /// Renders the docked top desktop menu bar + inline CAD/CAE/CAM Workbench Switcher.
    pub fn show_desktop_menu_bar(&mut self, ctx: &egui::Context) {
        let theme = self.theme();
        let bar_frame = Frame::NONE
            .fill(theme.panel_header)
            .stroke(Stroke::new(1.0, theme.border))
            .inner_margin(Margin::symmetric(8, 3));

        let screen = ctx.content_rect();
        egui::Area::new(egui::Id::unique("aether_desktop_menubar"))
            .fixed_pos(screen.min)
            .order(egui::Order::Middle)
            .show(ctx, |ui| {
                bar_frame.show(ui, |ui| {
                    ui.set_width((screen.width() - 16.0).max(320.0));
                    ui.set_height(24.0);
                    ui.horizontal_centered(|ui| {
                    ui.spacing_mut().item_spacing.x = 6.0;

                    // Brand accent badge
                    let (dot_r, _) = ui.allocate_exact_size(Vec2::splat(9.0), egui::Sense::hover());
                    ui.painter().circle_filled(dot_r.center(), 4.0, theme.accent);

                    // --- File Menu ---
                    ui.menu_button(RichText::new("File").size(11.4).color(theme.text), |ui| {
                        ui.set_min_width(230.0);
                        if ui.button("New Empty Scene                 Ctrl+N").clicked() {
                            self.preset_name = "empty".into();
                            self.exec_cmd(r#"{"op":"preset","preset":"empty"}"#, true);
                            ui.close();
                        }
                        if ui.button("New Starter Mechanical Scene").clicked() {
                            self.preset_name = "starter".into();
                            self.exec_cmd(r#"{"op":"preset","preset":"starter"}"#, true);
                            ui.close();
                        }
                        ui.separator();
                        if ui.button("Open Native Binary (.aetherb)   Ctrl+O").clicked() {
                            self.import_aetherb_dialog();
                            ui.close();
                        }
                        if ui.button("Save Solid Binary (.aetherb)    Ctrl+S").clicked() {
                            self.export_file_dialog("aetherb");
                            ui.close();
                        }
                        ui.separator();
                        ui.label(RichText::new("IMPORT CAD / MESH").size(9.5).color(theme.muted));
                        if ui.button("Import ISO STEP AP242 (.step)").clicked() {
                            self.import_step_dialog();
                            ui.close();
                        }
                        if ui.button("Import IGES 5.3 NURBS (.igs)").clicked() {
                            self.import_iges_dialog();
                            ui.close();
                        }
                        if ui.button("Import Wavefront OBJ (.obj)").clicked() {
                            self.import_obj_dialog();
                            ui.close();
                        }
                        if ui.button("Import Stanford PLY (.ply)").clicked() {
                            self.import_ply_dialog();
                            ui.close();
                        }
                        ui.separator();
                        ui.label(RichText::new("EXPORT EXACT CAD / PRINT / SDK").size(9.5).color(theme.muted));
                        if ui.button("Export ISO STEP AP242 (.step)").clicked() {
                            self.export_file_dialog("step");
                            ui.close();
                        }
                        if ui.button("Export IGES 5.3 NURBS (.igs)").clicked() {
                            self.export_file_dialog("igs");
                            ui.close();
                        }
                        if ui.button("Export 3MF Print Package (.3mf)").clicked() {
                            self.export_file_dialog("3mf");
                            ui.close();
                        }
                        if ui.button("Export glTF 2.0 (.glb)").clicked() {
                            self.export_file_dialog("glb");
                            ui.close();
                        }
                        if ui.button("Export Binary STL (.stl)").clicked() {
                            self.export_file_dialog("stl");
                            ui.close();
                        }
                        if ui.button("Export Wavefront OBJ (.obj)").clicked() {
                            self.export_file_dialog("obj");
                            ui.close();
                        }
                        if ui.button("Export Stanford PLY Binary (.ply)").clicked() {
                            self.export_file_dialog("ply");
                            ui.close();
                        }
                        if ui.button("Export 2D Technical SVG (.svg)").clicked() {
                            self.export_file_dialog("svg");
                            ui.close();
                        }
                        if ui.button("Export C99/C++17 SDK Header (aether_kernel.h)").clicked() {
                            self.export_file_dialog("h");
                            ui.close();
                        }
                    });

                    // --- Edit Menu ---
                    ui.menu_button(RichText::new("Edit").size(11.4).color(theme.text), |ui| {
                        ui.set_min_width(205.0);
                        if ui.button("Undo                          Ctrl+Z").clicked() {
                            self.run_action("undo");
                            ui.close();
                        }
                        if ui.button("Redo                          Ctrl+Y").clicked() {
                            self.run_action("redo");
                            ui.close();
                        }
                        ui.separator();
                        if ui.button("Duplicate Selected            Shift+D").clicked() {
                            self.run_action("duplicate");
                            ui.close();
                        }
                        if ui.button("Delete Selected               X").clicked() {
                            self.run_action("delete");
                            ui.close();
                        }
                        ui.separator();
                        if ui.button("Group Selected                Ctrl+G").clicked() {
                            self.run_action("group");
                            ui.close();
                        }
                        if ui.button("Ungroup Selected              Alt+G").clicked() {
                            self.run_action("ungroup");
                            ui.close();
                        }
                        if ui.button("Unhide All Bodies             Alt+H").clicked() {
                            self.run_action("show_all");
                            ui.close();
                        }
                        ui.separator();
                        if ui.button("Fuzzy Command Palette         F / Ctrl+K").clicked() {
                            self.palette_open = true;
                            self.palette_query.clear();
                            self.palette_sel = 0;
                            ui.close();
                        }
                    });

                    // --- View Menu ---
                    ui.menu_button(RichText::new("View").size(11.4).color(theme.text), |ui| {
                        ui.set_min_width(210.0);
                        if ui.button("Frame Scene / Selection       /").clicked() {
                            self.cam.frame_scene(&self.doc, &self.selected_ids);
                            ui.close();
                        }
                        if ui.button("Isometric Home View").clicked() {
                            self.cam.snap_view("iso");
                            self.cam.frame_scene(&self.doc, &self.selected_ids);
                            ui.close();
                        }
                        if ui.button("Toggle Perspective / Ortho").clicked() {
                            self.run_action("toggle_ortho");
                            ui.close();
                        }
                        ui.separator();
                        if ui.button("Toggle Scene Outliner         [").clicked() {
                            self.ol_collapsed = !self.ol_collapsed;
                            ui.close();
                        }
                        if ui.button("Toggle Right Inspector        ]").clicked() {
                            self.insp_collapsed = !self.insp_collapsed;
                            ui.close();
                        }
                        if ui.button("Toggle Formula Sheet (fx)").clicked() {
                            self.eng.formulas.open = !self.eng.formulas.open;
                            ui.close();
                        }
                        ui.separator();
                        if ui.button("Toggle Wireframe Overlay      W").clicked() {
                            self.run_action("toggle_wire");
                            ui.close();
                        }
                        if ui.button("Toggle Rep Type Colors        T").clicked() {
                            self.run_action("toggle_rep");
                            ui.close();
                        }
                        if ui.button("Toggle Curvature Combs").clicked() {
                            self.run_action("toggle_combs");
                            ui.close();
                        }
                        if ui.button("Switch Dark / Light Theme").clicked() {
                            self.toggle_theme_mode();
                            ui.close();
                        }
                    });

                    // --- Create Menu ---
                    ui.menu_button(RichText::new("Create").size(11.4).color(theme.text), |ui| {
                        ui.set_min_width(205.0);
                        if ui.button("2D Parametric Sketch          K").clicked() {
                            self.open_sketch_context();
                            ui.close();
                        }
                        ui.separator();
                        if ui.button("B-Rep Box Solid").clicked() {
                            self.eng.workbench = ActiveWorkbench::Modeling;
                            self.open_tool(CreateTool::Box);
                            ui.close();
                        }
                        if ui.button("Analytic Cylinder").clicked() {
                            self.eng.workbench = ActiveWorkbench::Modeling;
                            self.open_tool(CreateTool::Cylinder);
                            ui.close();
                        }
                        if ui.button("Analytic Sphere").clicked() {
                            self.eng.workbench = ActiveWorkbench::Modeling;
                            self.open_tool(CreateTool::Sphere);
                            ui.close();
                        }
                        ui.separator();
                        if ui.button("NURBS Loft                    L").clicked() {
                            self.eng.workbench = ActiveWorkbench::Modeling;
                            self.run_action("loft");
                            ui.close();
                        }
                        if ui.button("1/2-Rail Sweep                Shift+P").clicked() {
                            self.eng.workbench = ActiveWorkbench::Modeling;
                            self.run_action("sweep");
                            ui.close();
                        }
                        if ui.button("xNURBS Multi-Sided Patch").clicked() {
                            self.eng.workbench = ActiveWorkbench::Modeling;
                            self.open_tool(CreateTool::Xnurbs);
                            ui.close();
                        }
                        if ui.button("Class-A G3 Fender Pair").clicked() {
                            self.eng.workbench = ActiveWorkbench::Modeling;
                            self.open_tool(CreateTool::ClassA);
                            ui.close();
                        }
                        if ui.button("Catmull-Clark SubD Body").clicked() {
                            self.eng.workbench = ActiveWorkbench::Modeling;
                            self.open_tool(CreateTool::Subd);
                            ui.close();
                        }
                        if ui.button("Implicit SDF Mesh").clicked() {
                            self.eng.workbench = ActiveWorkbench::Modeling;
                            self.open_tool(CreateTool::Sdf);
                            ui.close();
                        }
                    });

                    // --- Workbenches Menu ---
                    ui.menu_button(RichText::new("Workbenches").size(11.4).color(theme.text), |ui| {
                        ui.set_min_width(235.0);
                        for wb in ActiveWorkbench::ALL {
                            let active = self.eng.workbench == wb;
                            let txt = format!(
                                "{} {}  ({})",
                                if active { "●" } else { "○" },
                                wb.title(),
                                wb.shortcut()
                            );
                            if ui
                                .button(RichText::new(txt).color(if active { wb.accent() } else { theme.text }))
                                .clicked()
                            {
                                self.set_workbench(wb);
                                ui.close();
                            }
                        }
                    });

                    // --- Help Menu ---
                    ui.menu_button(RichText::new("Help").size(11.4).color(theme.text), |ui| {
                        ui.set_min_width(200.0);
                        if ui.button("Keyboard Shortcuts            F1").clicked() {
                            self.eng.shortcuts_open = true;
                            ui.close();
                        }
                        if ui.button("About Aether Studio").clicked() {
                            self.eng.about_open = true;
                            ui.close();
                        }
                    });

                    ui.separator();

                    // --- Inline Segmented Workbench Switcher Pills ---
                    for wb in ActiveWorkbench::ALL {
                        let active = self.eng.workbench == wb;
                        let accent = wb.accent();
                        let fill = if active { accent } else { Color32::TRANSPARENT };
                        let fg = if active {
                            StudioTheme::contrast_ink(accent)
                        } else {
                            theme.text
                        };
                        let stroke = if active {
                            Stroke::new(1.0, accent)
                        } else {
                            Stroke::new(1.0, Color32::TRANSPARENT)
                        };
                        let btn = egui::Button::new(RichText::new(wb.label()).size(10.6).strong().color(fg))
                            .fill(fill)
                            .stroke(stroke)
                            .corner_radius(CornerRadius::same(5));
                        if ui
                            .add(btn)
                            .on_hover_cursor(egui::CursorIcon::PointingHand)
                            .on_hover_text(format!("{} ({})", wb.title(), wb.shortcut()))
                            .clicked()
                        {
                            self.set_workbench(wb);
                        }
                    }

                    // --- Right Utilities: fx Formulas, Units, Theme, F1 Help ---
                    ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                        ui.spacing_mut().item_spacing.x = 4.0;
                        if ui
                            .add(
                                egui::Button::new(RichText::new("?").size(10.8).strong().color(theme.text))
                                    .corner_radius(CornerRadius::same(5)),
                            )
                            .on_hover_text("Keyboard Shortcuts & Controls (F1)")
                            .clicked()
                        {
                            self.eng.shortcuts_open = !self.eng.shortcuts_open;
                        }

                        let th_ic = match self.theme_mode {
                            ThemeMode::Dark => CadIcon::Sun,
                            ThemeMode::Light => CadIcon::Moon,
                        };
                        if icon_button(
                            ui,
                            &theme,
                            th_ic,
                            21.0,
                            Some(GOLD),
                            false,
                            "Toggle Dark Slate / Daylight Light Theme",
                        )
                        .clicked()
                        {
                            self.toggle_theme_mode();
                        }

                        // Compact units switcher
                        let mut cur_unit = self.eng.unit;
                        egui::ComboBox::from_id_salt("aether_units_combo")
                            .width(48.0)
                            .selected_text(RichText::new(cur_unit.suffix()).monospace().size(10.2))
                            .show_ui(ui, |ui| {
                                for u in LengthUnit::ALL {
                                    ui.selectable_value(&mut cur_unit, u, u.suffix());
                                }
                            });
                        self.eng.unit = cur_unit;

                        // Symbolic Formula Sheet toggle pill
                        let fx_open = self.eng.formulas.open;
                        let fx_btn = egui::Button::new(
                            RichText::new("fx Params")
                                .size(10.4)
                                .strong()
                                .color(if fx_open { StudioTheme::contrast_ink(TEAL) } else { TEAL }),
                        )
                        .fill(if fx_open { TEAL } else { theme.control_fill })
                        .stroke(Stroke::new(1.0, TEAL))
                        .corner_radius(CornerRadius::same(5));
                        if ui
                            .add(fx_btn)
                            .on_hover_cursor(egui::CursorIcon::PointingHand)
                            .on_hover_text("Open Symbolic Algebraic Formula & Parameter Sheet (ParamSheet)")
                            .clicked()
                        {
                            self.eng.formulas.open = !self.eng.formulas.open;
                        }
                    });
                });
                });
            });
    }

    /// Renders the docked bottom desktop status bar (Workbench, Selection, Live 3D World Coords,
    /// Undo/Redo depth, Kernel timing, and Clean/Modified indicator).
    pub fn show_desktop_status_bar(&mut self, ctx: &egui::Context) {
        let theme = self.theme();
        let bar_frame = Frame::NONE
            .fill(theme.panel_header)
            .stroke(Stroke::new(1.0, theme.border))
            .inner_margin(Margin::symmetric(10, 2));

        let wb = self.eng.workbench;
        let unit = self.eng.unit;
        let u_scale = unit.factor();
        let u_lbl = unit.suffix();
        let cursor_3d = self.cursor_world_3d();

        let sel_summary = if self.sketch.open {
            format!(
                "2D Sketch · {} pts · {} curves · {} profiles",
                self.sketch.sketch.points.len(),
                self.sketch.sketch.lines.len() + self.sketch.sketch.circles.len() + self.sketch.sketch.arcs.len(),
                self.sketch.profiles.len()
            )
        } else if self.selected_ids.is_empty() {
            format!("Ready · {} bodies in scene", self.doc.bodies.len())
        } else if self.selected_ids.len() == 1 {
            if let Some(b) = self.doc.bodies.iter().find(|x| x.id == self.selected_ids[0]) {
                let tris = b.cache.triangles.len();
                format!("Selected: {} ({}) · {} tris", b.name, b.kind.rep_info().pill, tris)
            } else {
                "1 body selected".into()
            }
        } else {
            format!("{} bodies selected", self.selected_ids.len())
        };

        let mode_lbl = match self.select_mode {
            SelectMode::Cv => "CV",
            SelectMode::Edge => "Edge",
            SelectMode::Face => "Face",
            SelectMode::Body => "Body",
            SelectMode::All => "All",
        };

        let screen = ctx.content_rect();
        egui::Area::new(egui::Id::unique("aether_desktop_statusbar"))
            .fixed_pos(egui::Pos2::new(screen.left(), (screen.bottom() - 24.0).max(screen.top())))
            .order(egui::Order::Middle)
            .show(ctx, |ui| {
                bar_frame.show(ui, |ui| {
                    ui.set_width((screen.width() - 20.0).max(320.0));
                    ui.set_height(20.0);
                    ui.horizontal_centered(|ui| {
                    ui.spacing_mut().item_spacing.x = 10.0;
                    // Active workbench indicator dot & title
                    let (d, _) = ui.allocate_exact_size(Vec2::splat(7.0), egui::Sense::hover());
                    ui.painter().circle_filled(d.center(), 3.2, wb.accent());
                    ui.label(RichText::new(wb.title()).size(10.4).strong().color(theme.text));
                    ui.separator();
                    ui.label(RichText::new(sel_summary).size(10.3).color(theme.muted));

                    ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                        ui.spacing_mut().item_spacing.x = 10.0;

                        let dirty = self.doc.undo_depth() > 0;
                        ui.label(
                            RichText::new(if dirty { "● Modified" } else { "● Clean" })
                                .size(10.0)
                                .color(if dirty { GOLD } else { GREEN }),
                        );
                        ui.separator();
                        ui.label(
                            RichText::new(format!("{:.1} ms", self.doc.last_ms))
                                .monospace()
                                .size(10.0)
                                .color(GREEN),
                        );
                        ui.separator();
                        ui.label(
                            RichText::new(format!(
                                "Undo {} / Redo {}",
                                self.doc.undo_depth(),
                                self.doc.redo_depth()
                            ))
                            .monospace()
                            .size(10.0)
                            .color(theme.muted),
                        );
                        ui.separator();
                        ui.label(
                            RichText::new(format!("Mode: {mode_lbl}"))
                                .monospace()
                                .size(10.0)
                                .color(ACCENT),
                        );
                        ui.separator();
                        let coord_txt = if let Some(p) = cursor_3d {
                            format!(
                                "X {:+.2}  Y {:+.2}  Z {:+.2} {u_lbl}",
                                p.x * u_scale,
                                p.y * u_scale,
                                p.z * u_scale
                            )
                        } else {
                            format!("X —  Y —  Z — {u_lbl}")
                        };
                        ui.label(RichText::new(coord_txt).monospace().size(10.0).color(theme.text));
                    });
                });
                });
            });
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
                            ("Scroll Wheel", "Smooth Zoom"),
                            ("/", "Frame Scene / Selection"),
                            ("Space", "Align / Clear CPlane"),
                            ("[  /  ]", "Toggle Outliner / Inspector"),
                            ("F / Ctrl+K", "Fuzzy Command Palette"),
                            ("Shift+Q", "Context Radial Pie Menu"),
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
                            ("Alt+1 .. Alt+7", "Switch CAD/CAE/CAM Workbench"),
                            ("Ctrl+N / O / S", "New / Open / Save .aetherb"),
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
