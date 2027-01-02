//! Whole products made step by step with the tools: scenes to look into and to change.

mod fender;
mod mouse;

use crate::document::state::StudioDoc;
use crate::parameters::sheet::FormulaSheetState;

impl StudioDoc {
    /// Runs a step and gives the last object there is afterwards.
    fn step(&mut self, json: &str) -> Result<u64, String> {
        self.run(json, &FormulaSheetState::default())?;
        self.bodies
            .last()
            .map(|b| b.id)
            .ok_or_else(|| "Nothing was made".into())
    }

    fn spline(&mut self, points: &[[f64; 3]], closed: bool) -> Result<u64, String> {
        let points = points.concat();
        self.step(&format!(
            r#"{{"op":"create_curve","kind":"spline","points3":{points:?},"closed":{closed}}}"#
        ))
    }

    /// Names and colours objects, and hides those that have done their work.
    fn finish(&mut self, looks: &[(u64, &str, [f64; 3])], hidden: &[u64]) -> Result<(), String> {
        for b in &mut self.bodies {
            b.visible &= !hidden.contains(&b.id);
        }
        for (id, name, _) in looks {
            self.step(&format!(r#"{{"op":"rename","id":{id},"name":"{name}"}}"#))?;
        }
        for (id, _, [r, g, b]) in looks {
            self.step(&format!(
                r#"{{"op":"set_color","id":{id},"r":{r},"g":{g},"b":{b}}}"#
            ))?;
        }
        Ok(())
    }
}
