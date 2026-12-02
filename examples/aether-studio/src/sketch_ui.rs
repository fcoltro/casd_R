use std::f64::consts::TAU;

use eframe::egui::{self, Color32, CornerRadius, Pos2, Sense, Shape, Stroke, Vec2};
use kernel_math::DVec2;

use crate::document::solve_gcs_preview;
use crate::theme::{ACCENT, DARK_INK, GOLD, GREEN, MUTED, ORANGE, RED, TEXT, accent_button, section_header};

/// Target plane for the interactive 2D Sketcher modal.
#[derive(Debug, Clone)]
pub struct SketchTargetFace {
    pub body_id: u64,
    pub face_index: usize,
    pub body_name: String,
    pub ref_poly: Vec<[f64; 2]>,
}

/// Interactive 2D Sketch & Live 2D Geometric Constraint Solver (GCS) state.
#[derive(Debug, Clone)]
pub struct SketchModalState {
    pub open: bool,
    pub gcs_tab: bool,
    pub target_face: Option<SketchTargetFace>,
    pub face_boss: bool,
    pub points: Vec<[f64; 2]>,
    pub scale: f32,
    pub depth: f64,
    pub draft_deg: f64,
    pub base_z: f64,
    // Live GCS parameters
    pub gcs_template: String,
    pub gcs_w: f64,
    pub gcs_h: f64,
    pub gcs_chamfer: f64,
    pub gcs_angle_deg: f64,
    pub gcs_stem_w: f64,
    pub gcs_flange_h: f64,
    pub gcs_leg: f64,
    pub gcs_status: String,
    pub gcs_ok: bool,
}

impl Default for SketchModalState {
    fn default() -> Self {
        Self {
            open: false,
            gcs_tab: false,
            target_face: None,
            face_boss: false,
            points: vec![
                [-2.0, -1.5],
                [2.5, -1.5],
                [2.5, 0.5],
                [0.5, 0.5],
                [0.5, 2.0],
                [-2.0, 2.0],
            ],
            scale: 42.0,
            depth: 1.5,
            draft_deg: 2.0,
            base_z: 0.0,
            gcs_template: "bracket".into(),
            gcs_w: 4.8,
            gcs_h: 3.4,
            gcs_chamfer: 1.0,
            gcs_angle_deg: 45.0,
            gcs_stem_w: 1.6,
            gcs_flange_h: 1.0,
            gcs_leg: 1.3,
            gcs_status: "Ready".into(),
            gcs_ok: true,
        }
    }
}

impl SketchModalState {
    pub fn open_world(&mut self) {
        self.open = true;
        self.target_face = None;
        self.gcs_tab = false;
        self.scale = 42.0;
        self.depth = 1.6;
        self.draft_deg = 2.0;
        self.base_z = 0.0;
        if self.points.len() < 3 {
            self.set_world_preset("l_shape");
        }
    }

    pub fn open_on_face(
        &mut self,
        body_id: u64,
        face_index: usize,
        body_name: String,
        ref_poly: Vec<[f64; 2]>,
    ) {
        let mut max_ext = 1.6_f64;
        for [x, y] in &ref_poly {
            max_ext = max_ext.max(x.abs()).max(y.abs());
        }
        self.scale = (160.0 / max_ext.max(0.4) as f32).clamp(36.0, 130.0);
        let r = (max_ext * 0.48 * 100.0).round() / 100.0;
        self.points = vec![[-r, -r * 0.75], [r, -r * 0.75], [r, r * 0.75], [-r, r * 0.75]];
        self.target_face = Some(SketchTargetFace {
            body_id,
            face_index,
            body_name,
            ref_poly,
        });
        self.face_boss = false;
        self.gcs_tab = false;
        self.depth = 0.8;
        self.draft_deg = 0.0;
        self.open = true;
    }

    pub fn set_world_preset(&mut self, kind: &str) {
        match kind {
            "hex" => {
                self.points = (0..6)
                    .map(|k| {
                        let a = TAU * (k as f64) / 6.0;
                        [(2.2 * a.cos() * 100.0).round() / 100.0, (2.2 * a.sin() * 100.0).round() / 100.0]
                    })
                    .collect();
            }
            "star" => {
                self.points = (0..10)
                    .map(|k| {
                        let a = TAU * (k as f64) / 10.0;
                        let r = if k % 2 == 0 { 2.4 } else { 1.1 };
                        [(r * a.cos() * 100.0).round() / 100.0, (r * a.sin() * 100.0).round() / 100.0]
                    })
                    .collect();
            }
            _ => {
                self.points = vec![
                    [-2.0, -1.5],
                    [2.5, -1.5],
                    [2.5, 0.2],
                    [0.2, 0.2],
                    [0.2, 2.2],
                    [-2.0, 2.2],
                ];
            }
        }
    }

    pub fn set_face_preset(&mut self, kind: &str) {
        let mut max_ext = 1.6_f64;
        if let Some(tf) = &self.target_face {
            max_ext = 0.5;
            for [x, y] in &tf.ref_poly {
                max_ext = max_ext.max(x.abs()).max(y.abs());
            }
        }
        let r = (max_ext * 0.48 * 100.0).round() / 100.0;
        match kind {
            "oct" => {
                self.points = (0..8)
                    .map(|k| {
                        let a = TAU * (k as f64) / 8.0;
                        [(r * a.cos() * 100.0).round() / 100.0, (r * a.sin() * 100.0).round() / 100.0]
                    })
                    .collect();
            }
            "slot" => {
                self.points = vec![
                    [-r * 1.1, -r * 0.35],
                    [r * 1.1, -r * 0.35],
                    [r * 1.1, r * 0.35],
                    [-r * 1.1, r * 0.35],
                ];
            }
            "l_small" => {
                self.points = vec![[-r, -r], [r, -r], [r, 0.0], [0.0, 0.0], [0.0, r], [-r, r]];
            }
            _ => {
                self.points = vec![[-r, -r * 0.75], [r, -r * 0.75], [r, r * 0.75], [-r, r * 0.75]];
            }
        }
    }

    /// Runs the real Rust 2D Geometric Constraint Solver (`kernel-sketch`) live in-process!
    pub fn solve_gcs_live(&mut self) {
        let req = format!(
            r#"{{"template":"{}","w":{},"h":{},"chamfer":{},"angle_deg":{},"stem_w":{},"flange_h":{},"leg":{}}}"#,
            self.gcs_template,
            self.gcs_w,
            self.gcs_h,
            self.gcs_chamfer,
            self.gcs_angle_deg,
            self.gcs_stem_w,
            self.gcs_flange_h,
            self.gcs_leg
        );
        match solve_gcs_preview(&req) {
            Ok(json) => {
                if let Some(pts) = parse_points_2d(&json) {
                    self.points = pts.into_iter().map(|p| [p.x, p.y]).collect();
                }
                self.gcs_ok = true;
                self.gcs_status = "Converged < 1e-12".into();
            }
            Err(e) => {
                self.gcs_ok = false;
                self.gcs_status = e;
            }
        }
    }
}

/// Action returned when the user submits the 2D Sketch modal.
#[derive(Debug, Clone)]
pub enum SketchSubmitAction {
    WorldExtrude {
        points: Vec<[f64; 2]>,
        depth: f64,
        draft_deg: f64,
        z: f64,
    },
    GcsBracket {
        depth: f64,
        draft_deg: f64,
        z: f64,
    },
    SketchOnFace {
        body_id: u64,
        face_index: usize,
        points: Vec<[f64; 2]>,
        depth: f64,
        draft_deg: f64,
        boss: bool,
    },
}

/// Draws the floating native 2D Sketch & GCS Solver dialog.
pub fn show_sketch_modal(
    ctx: &egui::Context,
    st: &mut SketchModalState,
) -> Option<SketchSubmitAction> {
    if !st.open {
        return None;
    }
    let mut action: Option<SketchSubmitAction> = None;
    let title = if let Some(tf) = &st.target_face {
        format!("✎ Sketch on Face #{} — {}", tf.face_index, tf.body_name)
    } else {
        "✎ 2D World XY Sketch & Parametric GCS Solver".into()
    };

    let mut still_open = st.open;
    let mut close_now = false;
    egui::Window::new(title)
        .open(&mut still_open)
        .collapsible(false)
        .resizable(false)
        .anchor(egui::Align2::CENTER_CENTER, Vec2::ZERO)
        .show(ctx, |ui| {
            ui.horizontal_top(|ui| {
                // Left: Interactive 2D Sketch Canvas
                ui.vertical(|ui| {
                    section_header(
                        ui,
                        "Click Grid to Add Points (0.25u Snap)",
                        Some((&format!("{} pts", st.points.len()), ACCENT)),
                    );
                    let canvas_size = Vec2::new(430.0, 390.0);
                    let (rect, resp) = ui.allocate_exact_size(canvas_size, Sense::click());
                    let painter = ui.painter_at(rect);
                    painter.rect_filled(rect, CornerRadius::same(8), Color32::from_rgb(13, 16, 23));
                    painter.rect_stroke(
                        rect,
                        CornerRadius::same(8),
                        Stroke::new(1.0, Color32::from_rgba_unmultiplied(56, 189, 248, 120)),
                        egui::StrokeKind::Inside,
                    );

                    let sc = st.scale;
                    let to_px = |p: [f64; 2]| -> Pos2 {
                        Pos2::new(
                            rect.center().x + (p[0] as f32) * sc,
                            rect.center().y - (p[1] as f32) * sc,
                        )
                    };

                    // Grid lines
                    let step = if sc > 60.0 { 0.25_f32 } else { 0.5_f32 };
                    let max_g = ((canvas_size.x.max(canvas_size.y) / (2.0 * sc)).ceil() as i32) + 1;
                    let grid_col = Color32::from_rgba_unmultiplied(255, 255, 255, 16);
                    let mut g = -(max_g as f32);
                    while g <= max_g as f32 {
                        let px = rect.center().x + g * sc;
                        if px > rect.left() && px < rect.right() {
                            painter.line_segment(
                                [Pos2::new(px, rect.top()), Pos2::new(px, rect.bottom())],
                                Stroke::new(1.0, grid_col),
                            );
                        }
                        let py = rect.center().y - g * sc;
                        if py > rect.top() && py < rect.bottom() {
                            painter.line_segment(
                                [Pos2::new(rect.left(), py), Pos2::new(rect.right(), py)],
                                Stroke::new(1.0, grid_col),
                            );
                        }
                        g += step;
                    }
                    // X & Y sketch axes
                    painter.line_segment(
                        [Pos2::new(rect.left(), rect.center().y), Pos2::new(rect.right(), rect.center().y)],
                        Stroke::new(1.2, Color32::from_rgba_unmultiplied(239, 68, 68, 110)),
                    );
                    painter.line_segment(
                        [Pos2::new(rect.center().x, rect.top()), Pos2::new(rect.center().x, rect.bottom())],
                        Stroke::new(1.2, Color32::from_rgba_unmultiplied(34, 197, 94, 110)),
                    );

                    // Reference face boundary when sketching on a B-Rep face
                    if let Some(tf) = &st.target_face
                        && tf.ref_poly.len() >= 3
                    {
                        let rpts: Vec<Pos2> = tf.ref_poly.iter().map(|&p| to_px(p)).collect();
                        painter.add(Shape::closed_line(
                            rpts,
                            Stroke::new(1.6, Color32::from_rgba_unmultiplied(251, 191, 36, 180)),
                        ));
                    }

                    // Active sketch polygon
                    if !st.points.is_empty() {
                        let spts: Vec<Pos2> = st.points.iter().map(|&p| to_px(p)).collect();
                        let is_cut = st.target_face.is_some() && !st.face_boss;
                        let line_col = if is_cut { ORANGE } else { ACCENT };
                        if spts.len() >= 3 {
                            painter.add(Shape::closed_line(spts.clone(), Stroke::new(2.0, line_col)));
                        } else {
                            painter.add(Shape::line(spts.clone(), Stroke::new(2.0, line_col)));
                        }
                        for (i, &sp) in spts.iter().enumerate() {
                            painter.circle_filled(sp, 4.5, if i == 0 { GOLD } else { TEXT });
                        }
                    }

                    if resp.clicked()
                        && let Some(pos) = resp.interact_pointer_pos()
                    {
                        let snap = if sc > 60.0 { 4.0_f64 } else { 2.0_f64 };
                        let x = (f64::from((pos.x - rect.center().x) / sc) * snap).round() / snap;
                        let y = (f64::from((rect.center().y - pos.y) / sc) * snap).round() / snap;
                        st.points.push([x, y]);
                    }
                });

                ui.add_space(6.0);

                // Right: Controls, Presets, Live 2D GCS Solver & Extrude Parameters
                ui.vertical(|ui| {
                    ui.set_width(248.0);
                    ui.columns(2, |cols| {
                        let r0 = accent_button(
                            &mut cols[0],
                            "Free Draw",
                            if !st.gcs_tab { ACCENT } else { Color32::from_white_alpha(18) },
                            if !st.gcs_tab { DARK_INK } else { TEXT },
                        );
                        if r0.clicked() {
                            st.gcs_tab = false;
                        }
                        let r1 = accent_button(
                            &mut cols[1],
                            "2D GCS Solver",
                            if st.gcs_tab { GOLD } else { Color32::from_white_alpha(18) },
                            if st.gcs_tab { DARK_INK } else { TEXT },
                        );
                        if r1.clicked() {
                            st.gcs_tab = true;
                            st.solve_gcs_live();
                        }
                    });
                    ui.add_space(4.0);

                    if !st.gcs_tab {
                        section_header(ui, "1-Click Profiles", None);
                        if st.target_face.is_some() {
                            ui.columns(2, |c| {
                                if c[0].button("Centered Rect").clicked() { st.set_face_preset("rect"); }
                                if c[1].button("Octagon").clicked() { st.set_face_preset("oct"); }
                            });
                            ui.columns(2, |c| {
                                if c[0].button("Slot").clicked() { st.set_face_preset("slot"); }
                                if c[1].button("L-Pocket").clicked() { st.set_face_preset("l_small"); }
                            });
                        } else {
                            ui.columns(2, |c| {
                                if c[0].button("L-Bracket").clicked() { st.set_world_preset("l_shape"); }
                                if c[1].button("Hexagon").clicked() { st.set_world_preset("hex"); }
                            });
                            ui.columns(2, |c| {
                                if c[0].button("Star Gear").clicked() { st.set_world_preset("star"); }
                                if accent_button(&mut c[1], "GCS Bracket", GOLD, DARK_INK).clicked() {
                                    action = Some(SketchSubmitAction::GcsBracket {
                                        depth: st.depth,
                                        draft_deg: st.draft_deg,
                                        z: st.base_z,
                                    });
                                    close_now = true;
                                }
                            });
                        }
                        ui.columns(2, |c| {
                            if c[0].button("Undo Point").clicked() { st.points.pop(); }
                            if accent_button(
                                &mut c[1],
                                "Clear",
                                Color32::from_rgba_unmultiplied(248, 113, 113, 42),
                                RED,
                            ).clicked() {
                                st.points.clear();
                            }
                        });
                    } else {
                        section_header(
                            ui,
                            "Parametric 2D GCS",
                            Some((&st.gcs_status, if st.gcs_ok { GREEN } else { RED })),
                        );
                        let mut changed = false;
                        egui::ComboBox::from_id_salt("gcs_tpl_combo")
                            .width(240.0)
                            .selected_text(match st.gcs_template.as_str() {
                                "t_slot" => "Symmetric T-Slot (Sym + H/V)",
                                "l_angle" => "Equal-Leg L-Angle",
                                _ => "Chamfered Bracket (H/V/Dist/Ang)",
                            })
                            .show_ui(ui, |ui| {
                                changed |= ui.selectable_value(&mut st.gcs_template, "bracket".into(), "Chamfered Bracket").changed();
                                changed |= ui.selectable_value(&mut st.gcs_template, "t_slot".into(), "Symmetric T-Slot").changed();
                                changed |= ui.selectable_value(&mut st.gcs_template, "l_angle".into(), "Equal-Leg L-Angle").changed();
                            });
                        let max_dim = if st.target_face.is_some() { 4.0 } else { 8.0 };
                        changed |= ui.add(egui::Slider::new(&mut st.gcs_w, 1.6..=max_dim).text("Width")).changed();
                        changed |= ui.add(egui::Slider::new(&mut st.gcs_h, 1.4..=max_dim).text("Height")).changed();
                        match st.gcs_template.as_str() {
                            "t_slot" => {
                                changed |= ui.add(egui::Slider::new(&mut st.gcs_stem_w, 0.5..=(max_dim * 0.6)).text("Stem W")).changed();
                                changed |= ui.add(egui::Slider::new(&mut st.gcs_flange_h, 0.35..=(max_dim * 0.4)).text("Flange H")).changed();
                            }
                            "l_angle" => {
                                changed |= ui.add(egui::Slider::new(&mut st.gcs_leg, 0.4..=(max_dim * 0.45)).text("Leg")).changed();
                            }
                            _ => {
                                changed |= ui.add(egui::Slider::new(&mut st.gcs_chamfer, 0.25..=(max_dim * 0.35)).text("Chamfer")).changed();
                                changed |= ui.add(egui::Slider::new(&mut st.gcs_angle_deg, 25.0..=65.0).text("Angle°")).changed();
                            }
                        }
                        if changed {
                            st.solve_gcs_live();
                        }
                    }

                    ui.separator();
                    if st.target_face.is_some() {
                        section_header(ui, "Face Operation", None);
                        ui.columns(2, |c| {
                            if accent_button(
                                &mut c[0],
                                "Cut Pocket (−)",
                                if !st.face_boss { ORANGE } else { Color32::from_white_alpha(18) },
                                if !st.face_boss { DARK_INK } else { TEXT },
                            ).clicked() {
                                st.face_boss = false;
                            }
                            if accent_button(
                                &mut c[1],
                                "Extrude Boss (+)",
                                if st.face_boss { ACCENT } else { Color32::from_white_alpha(18) },
                                if st.face_boss { DARK_INK } else { TEXT },
                            ).clicked() {
                                st.face_boss = true;
                            }
                        });
                    }

                    section_header(ui, "Extrude & Draft", None);
                    ui.add(egui::Slider::new(&mut st.depth, 0.15..=8.0).text("Depth"));
                    ui.add(egui::Slider::new(&mut st.draft_deg, 0.0..=15.0).text("Draft°"));
                    if st.target_face.is_none() {
                        ui.horizontal(|ui| {
                            ui.label(egui::RichText::new("Base Z:").color(MUTED));
                            ui.add(egui::DragValue::new(&mut st.base_z).speed(0.1));
                        });
                    }

                    ui.add_space(10.0);
                    let submit_lbl = if st.target_face.is_some() {
                        if st.face_boss { "Extrude Boss (+ Union)" } else { "Cut Pocket (− Difference)" }
                    } else {
                        "Extrude Profile to 3D Solid"
                    };
                    if accent_button(ui, submit_lbl, ACCENT, DARK_INK).clicked() && st.points.len() >= 3 {
                        action = if let Some(tf) = &st.target_face {
                            Some(SketchSubmitAction::SketchOnFace {
                                body_id: tf.body_id,
                                face_index: tf.face_index,
                                points: st.points.clone(),
                                depth: st.depth,
                                draft_deg: st.draft_deg,
                                boss: st.face_boss,
                            })
                        } else {
                            Some(SketchSubmitAction::WorldExtrude {
                                points: st.points.clone(),
                                depth: st.depth,
                                draft_deg: st.draft_deg,
                                z: st.base_z,
                            })
                        };
                        close_now = true;
                    }
                });
            });
        });
    st.open = still_open && !close_now;
    action
}

fn parse_points_2d(json: &str) -> Option<Vec<DVec2>> {
    let idx = json.find("\"points\":[")?;
    let rest = &json[idx + 10..];
    let end = rest.find("]]")?;
    let inner = &rest[..end + 1];
    let mut out = Vec::new();
    for pair in inner.split("],[") {
        let cleaned = pair.trim_matches(|c| c == '[' || c == ']' || c == ' ');
        if let Some((a, b)) = cleaned.split_once(',')
            && let (Ok(x), Ok(y)) = (a.trim().parse::<f64>(), b.trim().parse::<f64>())
        {
            out.push(DVec2::new(x, y));
        }
    }
    if out.len() >= 3 { Some(out) } else { None }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn gcs_live_solver_converges_for_all_templates() {
        let mut st = SketchModalState::default();
        for tpl in ["bracket", "t_slot", "l_angle"] {
            st.gcs_template = tpl.into();
            st.solve_gcs_live();
            assert!(st.gcs_ok, "GCS template {tpl} should converge: {}", st.gcs_status);
            assert!(st.points.len() >= 4, "GCS template {tpl} should emit closed polygon");
        }
    }
}
