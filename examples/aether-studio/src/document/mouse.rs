//! A computer mouse made step by step with the tools: a scene to look into and to change.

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

    /// Makes the mouse with all of its steps.
    pub(super) fn make_mouse(&mut self) -> Result<(), String> {
        // The outline, pulled up into a wall that leans inwards.
        let half = [
            [-5.2, 2.2],
            [-2.5, 3.1],
            [1.0, 2.75],
            [4.0, 2.8],
            [5.7, 2.0],
        ];
        let mut outline = vec![[-6.0, 0.0, 0.0]];
        outline.extend(half.map(|[x, y]| [x, y, 0.0]));
        outline.push([6.0, 0.0, 0.0]);
        outline.extend(half.iter().rev().map(|[x, y]| [*x, -y, 0.0]));
        let outline = self.spline(&outline, true)?;
        let wall = self.step(&format!(
            r#"{{"op":"extrude_curve","id":{outline},"depth":5,"draft_deg":4,"solid":false}}"#
        ))?;
        // The top over four arches, and the soft edge between both.
        let mut arches = Vec::new();
        for (x, middle, side) in [
            (-7.5, 1.4, 0.2),
            (-3.0, 4.0, 2.6),
            (2.0, 3.5, 2.3),
            (7.5, 1.3, 0.8),
        ] {
            let arch = [[x, -4.2, side], [x, 0.0, middle], [x, 4.2, side]];
            arches.push(self.spline(&arch, false)?);
        }
        let top = self.step(&format!(r#"{{"op":"loft","ids":{arches:?}}}"#))?;
        let edge = self.step(&format!(
            r#"{{"op":"surface_fillet","ids":[{top},{wall}],"section":"g2","r_start":0.6,"trim":true,"live":true}}"#
        ))?;
        // The bottom fills the lower edge of the wall.
        let rim = self.step(&format!(
            r#"{{"op":"extract_edge_curve","id":{wall},"edges":[1],"live":true}}"#
        ))?;
        let base = self.step(&format!(
            r#"{{"op":"flat_surface","ids":[{rim}],"live":true,"on":[{wall}]}}"#
        ))?;
        // The wheel in a slot that is cut from above.
        let slot = self.step(
            r#"{"op":"create_curve","kind":"slot","len":1.9,"w":0.7,"x":3.4,"y":0,"z":5,"ux":1,"uy":0,"uz":0}"#,
        )?;
        self.step(&format!(
            r#"{{"op":"trim_surface","id":{top},"face":1,"by":[{slot}],"at":[3.4,0,3.1],"along":"z","keep":"rest","live":true}}"#
        ))?;
        let ring = self.step(
            r#"{"op":"create_curve","kind":"circle","r":0.55,"x":3.4,"y":0,"z":2.55,"nx":0,"ny":1,"nz":0}"#,
        )?;
        let wheel = self.step(&format!(r#"{{"op":"pipe","id":{ring},"radius":0.22}}"#))?;
        // The lines between the buttons and behind them.
        let between = self.spline(&[[4.35, 0.0, 5.0], [5.0, 0.0, 5.0], [7.0, 0.0, 5.0]], false)?;
        let behind = self.spline(&[[0.6, -4.0, 5.0], [1.2, 0.0, 5.0], [0.6, 4.0, 5.0]], false)?;
        self.step(&format!(
            r#"{{"op":"surface_curves","ids":[{top},{between},{behind}],"along":"z","live":true}}"#
        ))?;
        // The curves above it have done their work and only hide it.
        for b in &mut self.bodies {
            b.visible &= ![slot, between, behind, rim].contains(&b.id);
        }
        for (id, name) in [
            (wall, "Side"),
            (top, "Top"),
            (edge, "Soft Edge"),
            (base, "Bottom"),
            (wheel, "Wheel"),
        ] {
            self.step(&format!(r#"{{"op":"rename","id":{id},"name":"{name}"}}"#))?;
        }
        for (id, [r, g, b]) in [
            (wall, [0.20, 0.22, 0.26]),
            (edge, [0.74, 0.77, 0.82]),
            (top, [0.80, 0.83, 0.87]),
            (wheel, [0.15, 0.62, 0.85]),
        ] {
            self.step(&format!(
                r#"{{"op":"set_color","id":{id},"r":{r},"g":{g},"b":{b}}}"#
            ))?;
        }
        Ok(())
    }
}
