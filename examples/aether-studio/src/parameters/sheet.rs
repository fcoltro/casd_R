//! The parameters of a design and their formulas.

use std::collections::HashMap;

use crate::parameters::formula::ParamSheet;

/// One row in the interactive `fx` Symbolic Formula Sheet (`ParamSheet`).
#[derive(Debug, Clone)]
pub struct FormulaRow {
    pub name: String,
    pub expr: String,
}

/// Live symbolic equation table powered by `ParamSheet`.
#[derive(Debug, Clone)]
pub struct FormulaSheetState {
    pub open: bool,
    pub rows: Vec<FormulaRow>,
    pub evaluated: HashMap<String, f64>,
    pub error: Option<String>,
    pub new_name: String,
    pub new_expr: String,
}

impl Default for FormulaSheetState {
    fn default() -> Self {
        let mut s = Self {
            open: false,
            rows: vec![
                FormulaRow {
                    name: "base_w".into(),
                    expr: "40".into(),
                },
                FormulaRow {
                    name: "base_d".into(),
                    expr: "25".into(),
                },
                FormulaRow {
                    name: "wall_t".into(),
                    expr: "2.0".into(),
                },
                FormulaRow {
                    name: "flange_h".into(),
                    expr: "base_w * sin(rad(30))".into(),
                },
                FormulaRow {
                    name: "bolt_r".into(),
                    expr: "min(wall_t * 1.5, 4.0)".into(),
                },
                FormulaRow {
                    name: "total_span".into(),
                    expr: "base_w + 2 * flange_h".into(),
                },
            ],
            evaluated: HashMap::new(),
            error: None,
            new_name: String::new(),
            new_expr: String::new(),
        };
        s.recompute();
        s
    }
}

impl FormulaSheetState {
    pub fn recompute(&mut self) {
        let mut sheet = ParamSheet::new();
        for row in &self.rows {
            let name = row.name.trim();
            let expr = row.expr.trim();
            if name.is_empty() || expr.is_empty() {
                continue;
            }
            if let Ok(v) = expr.parse::<f64>() {
                sheet.set_value(name, v);
            } else {
                sheet.set_formula(name, expr);
            }
        }
        match sheet.evaluate_all() {
            Ok(vals) => {
                self.evaluated = vals;
                self.error = None;
            }
            Err(e) => {
                self.error = Some(e.to_string());
            }
        }
    }

    /// Evaluates an arbitrary algebraic expression (`=base_w * 0.5`, `wall_t + 1.5`, etc.)
    /// against all current `ParamSheet` variables.
    pub fn eval_expr(&self, expr: &str) -> Result<f64, String> {
        let cleaned = expr.trim().trim_start_matches('=').trim();
        if cleaned.is_empty() {
            return Err("Empty expression".into());
        }
        if let Ok(v) = cleaned.parse::<f64>() {
            return Ok(v);
        }
        let mut sheet = ParamSheet::new();
        for row in &self.rows {
            let name = row.name.trim();
            let ex = row.expr.trim();
            if name.is_empty() || ex.is_empty() {
                continue;
            }
            if let Ok(v) = ex.parse::<f64>() {
                sheet.set_value(name, v);
            } else {
                sheet.set_formula(name, ex);
            }
        }
        sheet.set_formula("__eval_tmp", cleaned);
        let vals = sheet.evaluate_all().map_err(|e| e.to_string())?;
        vals.get("__eval_tmp")
            .copied()
            .filter(|v| v.is_finite())
            .ok_or_else(|| "Expression did not evaluate to a finite number".into())
    }
}
