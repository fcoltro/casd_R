//! Boxes, cylinders and spheres as groups of surfaces.

use kernel_geom::{Axis3, NurbsCurve, NurbsSurface, box_faces, extrude_faces};
use kernel_math::DVec3;

use crate::document::json::{json_f64, json_position};
use crate::document::state::StudioDoc;
use crate::objects::kind::BodyKind;

impl StudioDoc {
    pub(crate) fn run_create_box(&mut self, json: &str) -> Result<String, String> {
        let [w, d, h] = [("w", 3.0), ("d", 3.0), ("h", 2.0)]
            .map(|(k, v)| json_f64(json, k, v).clamp(1e-3, 1e4));
        let p = json_position(json, 0.0);
        let from = p - DVec3::new(0.5 * w, 0.5 * d, 0.0);
        let faces = box_faces(from, from + DVec3::new(w, d, h)).map_err(|e| e.to_string())?;
        self.push_undo();
        let id = self.add_body(
            format!("Box #{}", self.next_id),
            BodyKind::Surfaces { faces },
        );
        Ok(format!("Created Box #{id} ({w:.1}×{d:.1}×{h:.1})"))
    }

    pub(crate) fn run_create_cylinder(&mut self, json: &str) -> Result<String, String> {
        let [r, h] = [("r", 1.0), ("h", 3.0)].map(|(k, v)| json_f64(json, k, v).clamp(1e-3, 1e4));
        let circle = NurbsCurve::circle(Axis3::world(json_position(json, 0.0)), r)
            .map_err(|e| e.to_string())?;
        let faces = extrude_faces(&circle, DVec3::Z * h, true).map_err(|e| e.to_string())?;
        self.push_undo();
        let id = self.add_body(
            format!("Cylinder #{}", self.next_id),
            BodyKind::Surfaces { faces },
        );
        Ok(format!("Created Cylinder #{id} (R={r:.2}, H={h:.2})"))
    }

    pub(crate) fn run_create_sphere(&mut self, json: &str) -> Result<String, String> {
        let r = json_f64(json, "r", 1.8).clamp(1e-3, 1e4);
        let sphere = NurbsSurface::sphere(Axis3::world(json_position(json, r)), r)
            .map_err(|e| e.to_string())?;
        self.push_undo();
        let id = self.add_body(
            format!("Sphere #{}", self.next_id),
            BodyKind::surface(sphere),
        );
        Ok(format!("Created Sphere #{id} (R={r:.2})"))
    }
}
