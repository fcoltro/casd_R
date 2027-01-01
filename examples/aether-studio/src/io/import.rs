//! Files into the document.

use std::time::Instant;

use kernel_geom::TrimmedNurbsSurface;
use kernel_io::{import_iges_file, import_mesh_obj, import_mesh_ply, import_step_nurbs};

use crate::curves::shape;
use crate::document::features::FeatureRecipe;
use crate::document::state::StudioDoc;
use crate::io::drawing::{curves_from_dxf, curves_from_svg};
use crate::objects::kind::BodyKind;

impl StudioDoc {
    /// Puts the surfaces and curves of a STEP file into the scene. The faces of a solid are one object.
    pub fn import_step(&mut self, filename: &str, step_text: &str) -> Result<String, String> {
        let t0 = Instant::now();
        let imp = import_step_nurbs(step_text).map_err(|e| format!("STEP import failed: {e}"))?;
        let name = imp
            .product_name
            .clone()
            .filter(|n| !n.trim().is_empty())
            .unwrap_or_else(|| filename.to_owned());
        let mut kinds: Vec<BodyKind> = imp
            .bodies
            .into_iter()
            .map(|faces| BodyKind::Surfaces { faces })
            .collect();
        kinds.extend(imp.surfaces.into_iter().map(BodyKind::surface));
        kinds.extend(imp.curves.into_iter().map(|curve| {
            let closed = shape::is_closed(&curve);
            BodyKind::Curve3D { curve, closed }
        }));
        if kinds.is_empty() {
            return Err("The STEP file has no surfaces or curves that can be read".into());
        }
        let mut notes = String::new();
        if (imp.length_scale_to_mm - 1.0).abs() > 1e-6 {
            notes += &format!(" · units {}→mm", imp.unit_name);
        }
        let missing: usize = imp.skipped_faces.values().sum();
        if missing + imp.warnings.len() > 0 {
            notes += &format!(
                " · WARNING: {missing} face(s) are missing, {} other problem(s)",
                imp.warnings.len()
            );
        }
        self.add_imported(&name, kinds, "STEP", notes, t0)
    }

    /// Adds what a file has as one step.
    fn add_imported(
        &mut self,
        name: &str,
        kinds: Vec<BodyKind>,
        format: &str,
        notes: String,
        t0: Instant,
    ) -> Result<String, String> {
        self.push_undo();
        let (first, n) = (self.bodies.len(), kinds.len());
        for (k, kind) in kinds.into_iter().enumerate() {
            self.add_body(
                if n == 1 {
                    name.to_owned()
                } else {
                    format!("{name} {}", k + 1)
                },
                kind,
            );
        }
        let label = format!("{format}: {name}");
        self.stamp_last_op("import", &label);
        let bodies = self.bodies[first..].to_vec();
        self.record_parametric_feature("import", label, FeatureRecipe::SnapshotBodies { bodies });
        self.last_ms = t0.elapsed().as_secs_f64() * 1000.0;
        let msg = format!("Imported {format} '{name}' ({n} object(s)){notes}");
        self.last_message = msg.clone();
        Ok(msg)
    }

    /// Puts the surfaces and curves of an IGES file into the scene.
    pub fn import_iges_text(&mut self, name: &str, text: &str) -> Result<String, String> {
        let t0 = Instant::now();
        let imp = import_iges_file(text).map_err(|e| format!("IGES import failed: {e}"))?;
        let mut kinds = Vec::new();
        let faces: Vec<_> = imp
            .surfaces
            .into_iter()
            .map(TrimmedNurbsSurface::untrimmed)
            .chain(imp.trimmed)
            .collect();
        if !faces.is_empty() {
            kinds.push(BodyKind::Surfaces { faces });
        }
        kinds.extend(imp.curves.into_iter().map(|curve| {
            let closed = shape::is_closed(&curve);
            BodyKind::Curve3D { curve, closed }
        }));
        if kinds.is_empty() {
            return Err("The IGES file has no surfaces (128, 144) or curves (126)".into());
        }
        let problems = imp.warnings.len() + imp.skipped.values().sum::<usize>();
        let notes = if problems > 0 {
            format!(" · WARNING: {problems} item(s) could not be read fully")
        } else {
            String::new()
        };
        self.add_imported(name, kinds, "IGES", notes, t0)
    }

    /// Puts the curves of a DXF or SVG drawing into the XY plane.
    pub fn import_drawing(&mut self, name: &str, text: &str, svg: bool) -> Result<String, String> {
        let t0 = Instant::now();
        let curves = if svg {
            curves_from_svg(text)?
        } else {
            curves_from_dxf(text)?
        };
        let kinds = curves.into_iter().map(|curve| {
            let closed = shape::is_closed(&curve);
            BodyKind::Curve3D { curve, closed }
        });
        self.add_imported(
            name,
            kinds.collect(),
            if svg { "SVG" } else { "DXF" },
            String::new(),
            t0,
        )
    }

    /// Imports an indexed triangle mesh from Wavefront `.obj` text.
    pub fn import_obj_text(&mut self, name: &str, text: &str) -> Result<String, String> {
        let mesh = import_mesh_obj(text);
        if mesh.positions.is_empty() || mesh.triangles.is_empty() {
            return Err("OBJ file contained no valid vertices or faces".into());
        }
        let n_tris = mesh.triangles.len();
        let id = self.insert_polygon_mesh(
            name,
            mesh.positions,
            mesh.normals,
            mesh.triangles,
            "Wavefront OBJ",
        );
        Ok(format!("Imported OBJ '{name}' (#{id}, {n_tris} tris)"))
    }

    /// Imports an indexed triangle mesh from Stanford `.ply` (ASCII or Binary Little-Endian).
    pub fn import_ply_bytes(&mut self, name: &str, bytes: &[u8]) -> Result<String, String> {
        let mesh = import_mesh_ply(bytes).map_err(|e| format!("PLY import failed: {e}"))?;
        if mesh.positions.is_empty() || mesh.triangles.is_empty() {
            return Err("PLY file contained no valid vertices or faces".into());
        }
        let n_tris = mesh.triangles.len();
        let id = self.insert_polygon_mesh(
            name,
            mesh.positions,
            mesh.normals,
            mesh.triangles,
            "Stanford PLY",
        );
        Ok(format!("Imported PLY '{name}' (#{id}, {n_tris} tris)"))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    use kernel_geom::NurbsSurface;
    use kernel_io::{NurbsModelRef, export_nurbs_model_iges};
    use kernel_math::DVec3;

    #[test]
    fn step_import_keeps_each_curved_solid_as_its_own_exact_body() {
        let mut step = String::from("ISO-10303-21;\nHEADER;\nENDSEC;\nDATA;\n");
        for (i, x) in [0.0, 10.0].into_iter().enumerate() {
            let b = i * 20;
            let id = |k: usize| b + k;
            step.push_str(&format!(
                "#{}=CARTESIAN_POINT('',({x:?},0.,0.));\n\
                 #{}=DIRECTION('',(0.,0.,1.));\n\
                 #{}=DIRECTION('',(1.,0.,0.));\n\
                 #{}=AXIS2_PLACEMENT_3D('',#{},#{},#{});\n\
                 #{}=SPHERICAL_SURFACE('',#{},2.);\n\
                 #{}=CARTESIAN_POINT('',({x:?},0.,2.));\n\
                 #{}=VERTEX_POINT('',#{});\n\
                 #{}=VERTEX_LOOP('',#{});\n\
                 #{}=FACE_BOUND('',#{},.T.);\n\
                 #{}=ADVANCED_FACE('',(#{}),#{},.T.);\n\
                 #{}=CLOSED_SHELL('',(#{}));\n\
                 #{}=MANIFOLD_SOLID_BREP('',#{});\n",
                id(1),
                id(2),
                id(3),
                id(4),
                id(1),
                id(2),
                id(3),
                id(5),
                id(4),
                id(6),
                id(7),
                id(6),
                id(8),
                id(7),
                id(9),
                id(8),
                id(10),
                id(9),
                id(5),
                id(11),
                id(10),
                id(12),
                id(11)
            ));
        }
        step.push_str("ENDSEC;\nEND-ISO-10303-21;\n");

        let mut doc = StudioDoc::new();
        let before = doc.bodies.len();
        doc.import_step("two_balls.step", &step)
            .expect("import succeeds");
        let added = &doc.bodies[before..];
        assert_eq!(added.len(), 2);
        for (body, x) in added.iter().zip([0.0, 10.0]) {
            assert!(matches!(&body.kind, BodyKind::Surfaces { faces } if faces.len() == 1));
            let want = 4.0 / 3.0 * std::f64::consts::PI * 8.0;
            let got = doc
                .measure_selection(&[body.id], None)
                .volume
                .expect("it is closed");
            assert!(
                (got - want).abs() < 0.02 * want,
                "got {got}, expected {want}"
            );
            let (lo, hi) = (body.cache.aabb_min, body.cache.aabb_max);
            assert!((lo.x - (x - 2.0)).abs() < 0.05 && (hi.x - (x + 2.0)).abs() < 0.05);
        }
    }

    #[test]
    fn trimmed_iges_opens_and_saves_with_its_trims() {
        let sheet = NurbsSurface::plane(DVec3::ZERO, DVec3::X, DVec3::Y, (0.0, 10.0), (0.0, 6.0));
        let hole = kernel_geom::TrimLoop2D::rectangle((2.0, 4.0), (1.0, 5.0), false).unwrap();
        let mut t = TrimmedNurbsSurface::untrimmed(sheet.unwrap());
        t.add_hole_loop(hole).unwrap();
        let model = NurbsModelRef {
            trimmed: &[&t],
            ..NurbsModelRef::default()
        };
        let mut doc = StudioDoc::new();
        doc.bodies.clear();
        let text = export_nurbs_model_iges("plate", &model);
        doc.import_iges_text("plate", &text).expect("import");
        assert_eq!(doc.bodies.len(), 1);
        let (_, again) = doc.export_iges(Some(doc.bodies[0].id)).expect("export");
        let back = import_iges_file(&again).expect("read back");
        assert_eq!((back.trimmed.len(), back.surfaces.len()), (1, 0));
        assert_eq!(back.trimmed[0].inner_loops, t.inner_loops);
    }
}
