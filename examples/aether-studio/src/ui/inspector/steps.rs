//! The values of a step of the history.

use std::collections::BTreeMap;

use eframe::egui::{self, Color32, CornerRadius, Margin, RichText, Stroke};

use crate::app::state::StudioApp;
use crate::app::workbench::LengthUnit;
use crate::document::features::FeatureStatus;
use crate::parameters::sheet::FormulaSheetState;
use crate::tools::reopen::can_reopen;
use crate::ui::controls::button_row;
use crate::ui::outliner::steps::number_label;
use crate::ui::theme::font;
use crate::ui::theme::{
    GOLD, GREEN, ORANGE, RED, StudioTheme, TEAL, card_header_band, dialog_footer, hairline,
    main_button, prop_row, section_header, soft_button,
};

impl StudioApp {
    /// Renders the live Edit Feature dialog inside the Right Context Inspector, supporting
    /// parameter sliders/drags, persistent `fx` Formula Sheet expression bindings, Suppress,
    /// Rollback, Delete, and deterministic downstream regeneration.
    pub(crate) fn show_feature_editor_inspector(
        &mut self,
        ui: &mut egui::Ui,
        theme: &StudioTheme,
        feat_id: u64,
    ) {
        let Some(feat_idx) = self.doc.features.iter().position(|f| f.id == feat_id) else {
            self.editing_feature_id = None;
            return;
        };

        let mut draft = self.doc.features[feat_idx].clone();
        let unit = self.eng.unit;
        let formulas = self.eng.formulas.clone();

        let (badge_txt, badge_col) = match &draft.status {
            FeatureStatus::Ok if draft.has_fx_bindings() => ("fx LIVE", TEAL),
            FeatureStatus::Ok => ("ACTIVE", GREEN),
            FeatureStatus::Suppressed => ("SUPPRESSED", ORANGE),
            FeatureStatus::RolledBack => ("ROLLED BACK", GOLD),
            FeatureStatus::Error(_) => ("ERROR", RED),
        };
        card_header_band(
            ui,
            theme,
            draft.recipe.title(),
            Some((badge_txt, badge_col)),
        );

        if let Some(err) = draft.status.error_msg() {
            egui::Frame::NONE
                .fill(Color32::from_rgba_unmultiplied(
                    RED.r(),
                    RED.g(),
                    RED.b(),
                    26,
                ))
                .stroke(Stroke::new(1.0, RED))
                .corner_radius(CornerRadius::same(6))
                .inner_margin(Margin::symmetric(8, 5))
                .show(ui, |ui| {
                    ui.label(
                        RichText::new(format!("⚠ {err}"))
                            .size(font::SMALL)
                            .color(RED),
                    );
                });
            ui.add_space(4.0);
        }

        if can_reopen(&draft) && main_button(ui, "Reopen Tool with Live Preview").clicked() {
            self.reopen_feature(feat_id);
            return;
        }

        let mut dirty_meta = false;
        let mut commit_rebuild = false;
        let mut do_toggle_sup = false;
        let mut do_rollback_here = false;
        let mut do_delete = false;
        let mut do_close = false;

        prop_row(ui, theme, "Feature Name", |ui| {
            let te = ui.add(egui::TextEdit::singleline(&mut draft.name).desired_width(152.0));
            if te.changed() {
                dirty_meta = true;
            }
        });

        hairline(ui, theme);
        section_header(ui, "Parameters & Live fx Bindings", None);

        let salt_base = format!("feat_{feat_id}");
        let numbers = draft.recipe.numbers();
        if numbers.is_empty() {
            ui.label(
                RichText::new("This step has no numbers.")
                    .size(font::SMALL)
                    .color(theme.muted),
            );
        }
        for (name, mut value) in numbers {
            if feature_fx_row(
                ui,
                theme,
                &name,
                &mut value,
                unit,
                &formulas,
                &mut draft.bindings,
                &salt_base,
            ) {
                draft.recipe.set_number(&name, value);
                commit_rebuild = true;
            }
        }

        hairline(ui, theme);
        button_row(ui, 3, |c| {
            let sup_lbl = if draft.suppressed {
                "Unsuppress"
            } else {
                "Suppress"
            };
            if soft_button(&mut c[0], sup_lbl).clicked() {
                do_toggle_sup = true;
            }
            if soft_button(&mut c[1], "Roll Here").clicked() {
                do_rollback_here = true;
            }
            if soft_button(&mut c[2], "Delete").clicked() {
                do_delete = true;
            }
        });

        let (do_rebuild_btn, cancel_btn) = dialog_footer(ui, theme, "Rebuild");
        if cancel_btn {
            do_close = true;
        }

        if commit_rebuild || do_rebuild_btn {
            let fname = draft.name.clone();
            self.doc
                .push_feature_edit_undo("feature_edit", format!("Edit {fname}"));
            self.doc.features[feat_idx] = draft;
            self.rebuild_parametric_features();
        } else if dirty_meta {
            self.doc.features[feat_idx].name = draft.name;
        }

        if do_toggle_sup
            && let Some((_, err)) = self
                .doc
                .toggle_suppress_feature(feat_id, &self.eng.formulas)
        {
            self.sync_doc_changed();
            self.set_toast(self.doc.last_message.clone(), err > 0);
        }
        if do_rollback_here {
            let (_, err) = self
                .doc
                .set_rollback_limit(Some(feat_idx + 1), &self.eng.formulas);
            self.sync_doc_changed();
            self.set_toast(self.doc.last_message.clone(), err > 0);
        }
        if do_delete && let Some((_, err)) = self.doc.delete_feature(feat_id, &self.eng.formulas) {
            self.editing_feature_id = None;
            self.sync_doc_changed();
            self.set_toast(self.doc.last_message.clone(), err > 0);
        }
        if do_close {
            self.editing_feature_id = None;
        }
    }
}

/// A number of a step that can be dragged, typed or bound to a formula. Returns whether it is done
/// changing.
#[allow(clippy::too_many_arguments)]
fn feature_fx_row(
    ui: &mut egui::Ui,
    theme: &StudioTheme,
    name: &str,
    val: &mut f64,
    unit: LengthUnit,
    formulas: &FormulaSheetState,
    bindings: &mut BTreeMap<String, String>,
    salt_base: &str,
) -> bool {
    let (label, length, angle) = number_label(name);
    let id = egui::Id::unique((salt_base, name));
    // While it is dragged the history stays as it is.
    let mut shown = ui.ctx().data(|d| d.get_temp::<f64>(id)).unwrap_or(*val);
    let mut committed = false;
    prop_row(ui, theme, &label, |ui| {
        ui.horizontal(|ui| {
            ui.spacing_mut().item_spacing.x = 3.0;
            let scale = if length { unit.factor() } else { 1.0 };
            let mut v = shown * scale;
            let suffix = if length {
                format!(" {}", unit.suffix())
            } else {
                if angle { "°" } else { "" }.into()
            };
            let speed = if angle { 0.5 } else { 0.02 };
            let r = ui.add(
                egui::DragValue::new(&mut v)
                    .speed(speed)
                    .max_decimals(4)
                    .suffix(suffix),
            );
            if r.changed() {
                shown = v / scale;
                ui.ctx().data_mut(|d| d.insert_temp(id, shown));
            }
            if (r.drag_stopped() || r.lost_focus()) && shown != *val {
                *val = shown;
                bindings.remove(name);
                committed = true;
            }
            if !r.dragged() && !r.has_focus() {
                ui.ctx().data_mut(|d| d.remove_temp::<f64>(id));
            }
            let bound = bindings.contains_key(name);
            let units = length.then_some(unit);
            committed |= feature_fx_bind_popover(
                ui,
                theme,
                name,
                val,
                -1e6..=1e6,
                units,
                formulas,
                bindings,
                &format!("{salt_base}_{name}"),
                bound,
            );
        });
    });
    committed
}

#[allow(clippy::too_many_arguments)]
fn feature_fx_bind_popover(
    ui: &mut egui::Ui,
    theme: &StudioTheme,
    param_key: &str,
    val: &mut f64,
    range: std::ops::RangeInclusive<f64>,
    unit: Option<LengthUnit>,
    formulas: &FormulaSheetState,
    bindings: &mut BTreeMap<String, String>,
    id_salt: &str,
    is_bound: bool,
) -> bool {
    let mut changed = false;
    let expr_id = egui::Id::unique(("aether_feat_fx_expr", id_salt));
    let err_id = egui::Id::unique(("aether_feat_fx_err", id_salt));
    let fx_col = if is_bound { TEAL } else { theme.muted };
    let btn_txt = if is_bound {
        RichText::new("fx●")
            .monospace()
            .strong()
            .size(font::SMALL)
            .color(fx_col)
    } else {
        RichText::new("fx")
            .monospace()
            .strong()
            .size(font::SMALL)
            .color(fx_col)
    };
    let menu_resp = ui.menu_button(btn_txt, |ui| {
        ui.set_min_width(220.0);
        ui.label(
            RichText::new(format!("LIVE fx BINDING FOR '{param_key}'"))
                .size(font::SMALL)
                .strong()
                .color(theme.muted),
        );
        let mut expr_buf: String = ui
            .ctx()
            .data(|d| d.get_temp::<String>(expr_id))
            .unwrap_or_else(|| bindings.get(param_key).cloned().unwrap_or_default());
        let mut err_msg: Option<String> = ui.ctx().data(|d| d.get_temp::<String>(err_id));

        let mut apply_expr = false;
        ui.horizontal(|ui| {
            let te = ui.add(
                egui::TextEdit::singleline(&mut expr_buf)
                    .desired_width(148.0)
                    .hint_text("=base_w / 10"),
            );
            if te.lost_focus() && ui.input(|i| i.key_pressed(egui::Key::Enter)) {
                apply_expr = true;
            }
            if ui.button("Bind").clicked() {
                apply_expr = true;
            }
        });
        if apply_expr {
            let cleaned = expr_buf.trim().trim_start_matches('=').trim().to_string();
            match formulas.eval_expr(&cleaned) {
                Ok(v) => {
                    *val = v.clamp(*range.start(), *range.end());
                    bindings.insert(param_key.to_string(), cleaned.clone());
                    expr_buf = cleaned;
                    err_msg = None;
                    changed = true;
                    ui.close();
                }
                Err(e) => {
                    err_msg = Some(e);
                }
            }
        }
        if is_bound
            && ui
                .button(RichText::new("× Unbind fx").color(ORANGE))
                .clicked()
        {
            bindings.remove(param_key);
            expr_buf.clear();
            err_msg = None;
            changed = true;
            ui.close();
        }
        if let Some(ref e) = err_msg {
            ui.label(RichText::new(e).size(font::SMALL).color(RED));
        }
        ui.ctx().data_mut(|d| {
            d.insert_temp(expr_id, expr_buf);
            if let Some(e) = err_msg {
                d.insert_temp(err_id, e);
            } else {
                d.remove_temp::<String>(err_id);
            }
        });

        if !formulas.rows.is_empty() {
            ui.separator();
            for row in &formulas.rows {
                let name = row.name.trim();
                if let Some(&fv) = formulas.evaluated.get(name) {
                    let lbl = if let Some(u) = unit {
                        format!("{name}  =  {:.2} {}", fv * u.factor(), u.suffix())
                    } else {
                        format!("{name}  =  {fv:.2}")
                    };
                    if ui
                        .button(RichText::new(lbl).monospace().size(font::SMALL))
                        .on_hover_text(format!(
                            "Bind '{param_key} = {name}' ({} = {})",
                            name, row.expr
                        ))
                        .clicked()
                    {
                        *val = fv.clamp(*range.start(), *range.end());
                        bindings.insert(param_key.to_string(), name.to_string());
                        changed = true;
                        ui.close();
                    }
                }
            }
        }
    });
    let hover = match bindings.get(param_key) {
        Some(expr) => {
            format!("Bound to live fx formula: '{param_key} = {expr}'\nClick to edit or unbind")
        }
        None => {
            "Bind this parameter live to an fx Formula Sheet variable or expression".to_string()
        }
    };
    menu_resp.response.on_hover_text(hover);
    changed
}
