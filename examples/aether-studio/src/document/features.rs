//! The steps of the history: the command of each one, its formulas, and how it went.

use std::collections::BTreeMap;

use crate::document::json::{
    json_bool, json_f64, json_fields, json_find_val, json_str, target_ids_from_json,
};
use crate::document::state::SceneBody;
use crate::objects::kind::BodyKind;
use crate::parameters::sheet::FormulaSheetState;

/// How a step went when the history last ran.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum FeatureStatus {
    Ok,
    /// Switched off.
    Suppressed,
    /// Behind the rollback bar.
    RolledBack,
    /// It did not work. The other steps are not affected.
    Error(String),
}

impl FeatureStatus {
    pub fn is_error(&self) -> bool {
        matches!(self, Self::Error(_))
    }

    /// Why it is not in effect.
    pub fn label(&self) -> &str {
        self.error_msg().unwrap_or("switched off")
    }

    pub fn error_msg(&self) -> Option<&str> {
        match self {
            Self::Error(msg) => Some(msg.as_str()),
            _ => None,
        }
    }
}

/// What a step does when it runs.
#[derive(Debug, Clone)]
pub enum FeatureRecipe {
    /// Runs a document command, a JSON object with its name as `op`.
    Command(String),
    /// Puts these objects into the scene.
    SnapshotBodies { bodies: Vec<SceneBody> },
    /// Gives an object another shape.
    ReplaceBodySnapshot {
        body_id: u64,
        kind: Box<BodyKind>,
        label: String,
    },
}

/// A step of the history.
#[derive(Debug, Clone)]
pub struct ParametricFeature {
    pub id: u64,
    pub name: String,
    pub op: String,
    pub suppressed: bool,
    pub recipe: FeatureRecipe,
    /// Formulas for the numbers of the command, by their names.
    pub bindings: BTreeMap<String, String>,
    pub status: FeatureStatus,
    /// What it did to the objects.
    pub effect: crate::document::nodes::StepEffect,
}

impl ParametricFeature {
    /// A nameless step that has not run yet.
    pub fn new(recipe: FeatureRecipe) -> Self {
        Self {
            id: 0,
            name: String::new(),
            op: String::new(),
            suppressed: false,
            recipe,
            bindings: BTreeMap::new(),
            status: FeatureStatus::Ok,
            effect: Default::default(),
        }
    }

    pub fn has_fx_bindings(&self) -> bool {
        !self.bindings.is_empty()
    }

    /// Puts the values of the formulas into the command.
    pub fn apply_formula_bindings(&mut self, formulas: &FormulaSheetState) -> Result<(), String> {
        for (param, expr) in &self.bindings {
            let val = formulas
                .eval_expr(expr)
                .map_err(|e| format!("fx binding '{param} = {expr}': {e}"))?;
            self.recipe.set_number(param, val);
        }
        Ok(())
    }

    /// What it was done with, in a few words.
    pub fn summary_text(&self) -> String {
        let json = match &self.recipe {
            FeatureRecipe::Command(json) => json,
            FeatureRecipe::SnapshotBodies { bodies } => {
                return format!("{} object(s)", bodies.len());
            }
            FeatureRecipe::ReplaceBodySnapshot { body_id, label, .. } => {
                return format!("#{body_id} · {label}");
            }
        };
        let n = |key: &str| json_f64(json, key, 0.0);
        let of = || {
            let ids = crate::document::inside::bodies_in(json);
            ids.iter()
                .map(|id| format!("#{id}"))
                .collect::<Vec<_>>()
                .join(" + ")
        };
        match self.op.as_str() {
            "create_box" => format!("{:.2} × {:.2} × {:.2}", n("w"), n("d"), n("h")),
            "create_cylinder" => format!("R={:.2}, H={:.2}", n("r"), n("h")),
            "create_sphere" => format!("R={:.2}", n("r")),
            "create_curve" => json_str(json, "kind", "curve"),
            "translate" => format!("Δ({:+.2}, {:+.2}, {:+.2})", n("dx"), n("dy"), n("dz")),
            "rotate" => format!(
                "{:+.1}° around {}",
                json_f64(json, "deg", 90.0),
                json_str(json, "axis", "z").to_uppercase()
            ),
            "scale" => {
                let [x, y, z] = ["sx", "sy", "sz"].map(|k| json_f64(json, k, 1.0));
                format!("×({x:.2}, {y:.2}, {z:.2})")
            }
            "mirror" => format!(
                "{} object(s) · {}",
                target_ids_from_json(json).len(),
                json_str(json, "plane", "yz").to_uppercase()
            ),
            "array_linear" => format!(
                "×{} · ({:.1}, {:.1}, {:.1})",
                n("count"),
                n("dx"),
                n("dy"),
                n("dz")
            ),
            "array_radial" => {
                let axis = json_str(json, "axis", "z").to_uppercase();
                format!(
                    "×{} · {:.0}° ({axis})",
                    n("count"),
                    json_f64(json, "total_deg", 360.0)
                )
            }
            "thicken" => format!("{} · t={:.2}", of(), n("thickness")),
            "pipe" => format!("{} · R={:.2}", of(), n("radius")),
            "extrude_curve" => format!("{} · d={:.2}", of(), n("depth")),
            "revolve_curve" => format!("{} · {:.0}°", of(), json_f64(json, "angle_deg", 360.0)),
            _ => {
                let live = if json_bool(json, "live", false) {
                    " · live"
                } else {
                    ""
                };
                format!("{}{live}", of())
            }
        }
    }
}

/// Whether a command changes the model, and is a step of the history.
pub fn is_recordable_feature_op(op: &str) -> bool {
    !matches!(
        op,
        "undo"
            | "redo"
            | "preset"
            | "set_visible"
            | "set_locked"
            | "hide_selected"
            | "show_all"
            | "isolate"
            | "save_asset"
            | "delete_asset"
    )
}

impl FeatureRecipe {
    pub fn command(&self) -> Option<&str> {
        match self {
            Self::Command(json) => Some(json),
            _ => None,
        }
    }

    /// The numbers of the command that can be changed or have a formula, without those of objects.
    pub fn numbers(&self) -> Vec<(String, f64)> {
        let names = |name: &str| {
            !matches!(
                name,
                "id" | "target_id"
                    | "slave_id"
                    | "tool_id"
                    | "curve_id"
                    | "path_id"
                    | "profile_id"
                    | "until"
            )
        };
        let fields = self.command().map(json_fields).unwrap_or_default();
        fields
            .into_iter()
            .filter(|(name, _)| names(name))
            .filter_map(|(name, v)| Some((name.into(), v.parse().ok()?)))
            .collect()
    }

    /// Changes a number of the command, or adds it.
    pub fn set_number(&mut self, name: &str, value: f64) {
        let Self::Command(json) = self else { return };
        if value.is_finite() {
            *json = with_field(json, name, &format!("{value:?}"));
        }
    }

    /// What kind of step it is.
    pub fn title(&self) -> &'static str {
        let op = match self {
            Self::Command(json) => json_str(json, "op", ""),
            Self::SnapshotBodies { .. } => return "Fixed shape",
            Self::ReplaceBodySnapshot { .. } => return "New shape",
        };
        match op.as_str() {
            "create_box" => "Box",
            "create_cylinder" => "Cylinder",
            "create_sphere" => "Sphere",
            "create_curve" => "Curve",
            "mirror" => "Mirror",
            "array_linear" => "Linear pattern",
            "array_radial" => "Radial pattern",
            "array_curve" => "Pattern along a curve",
            "translate" => "Move",
            "rotate" => "Rotate",
            "scale" => "Scale",
            "thicken" => "Thicken",
            "pipe" => "Pipe",
            "extrude_curve" => "Extrude",
            "revolve_curve" => "Revolve",
            "loft" => "Loft",
            "sweep" => "Sweep",
            "square_patch" => "Four-sided patch",
            "network_surface" => "Curve network",
            "extend_surface" => "Extend surface",
            "rebuild_surface" => "Rebuild surface",
            "trim_surface" => "Trim surface",
            "align_symmetry" => "Symmetry",
            "match_surface" => "Match",
            "smooth" => "Smooth",
            "xnurbs_patch" => "Energy patch",
            "surface_fillet" => "Fillet",
            "freeform_blend" => "Blend",
            "tube_offset" => "Tube offset",
            "corner_blend" => "Corner blend",
            "fill_surface" => "Energy patch",
            _ => "Step",
        }
    }
}

/// A command with the value of a field changed, or added at the end. `value` is JSON.
pub fn with_field(json: &str, name: &str, value: &str) -> String {
    if json_find_val(json, name).is_some()
        && let Some((_, old)) = json_fields(json).into_iter().find(|f| f.0 == name)
    {
        // A part of the same text, so that its place follows from its address.
        let at = old.as_ptr() as usize - json.as_ptr() as usize;
        return format!("{}{value}{}", &json[..at], &json[at + old.len()..]);
    }
    let rest = json.trim_end().strip_suffix('}').unwrap_or(json);
    format!(r#"{rest},"{name}":{value}}}"#)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn numbers_of_a_command_can_be_changed_and_added() {
        let mut step = FeatureRecipe::Command(
            r#"{"op":"x","id":3,"text":"r, r:2","r" : 1.5,"p":[1,2]}"#.into(),
        );
        assert_eq!(step.numbers(), [("r".to_string(), 1.5)]);
        step.set_number("r", 2.0);
        step.set_number("h", -1.0);
        assert_eq!(
            step.command().unwrap(),
            r#"{"op":"x","id":3,"text":"r, r:2","r" : 2.0,"p":[1,2],"h":-1.0}"#
        );
    }
}
