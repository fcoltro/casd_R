//! ISO 10303-21 (STEP) text output that does not depend on the B-Rep crates.

use std::fmt::Write as _;

use kernel_geom::{
    BezierSurface, NurbsCurve, NurbsSurface, ParametricCurve, TrimLoop2D, TrimmedNurbsSurface,
};
use kernel_math::{DVec2, DVec3};

use crate::nurbs_trim::{NurbsModelRef, boundary_curves, split_at_corners};

/// Shortest decimal form that reads back as the same number, with the decimal point that STEP and
/// IGES require.
pub(crate) fn real(x: f64) -> String {
    let s = format!("{x:E}");
    if s.contains('.') { s } else { s.replacen('E', ".0E", 1) }
}

/// Content of a STEP string literal: quotes and backslashes doubled, other characters encoded.
pub(crate) fn step_text(s: &str) -> String {
    let mut out = String::new();
    for c in s.chars() {
        match c {
            '\'' => out.push_str("''"),
            '\\' => out.push_str("\\\\"),
            ' '..='~' => out.push(c),
            _ => {
                let _ = write!(out, "\\X4\\{:08X}\\X0\\", u32::from(c));
            }
        }
    }
    out
}

/// STEP multiplicity and value lists of a knot vector.
pub(crate) fn knot_lists(knots: &[f64]) -> (String, String) {
    let mut vals: Vec<(f64, usize)> = Vec::new();
    for &k in knots {
        match vals.last_mut() {
            Some(last) if (last.0 - k).abs() <= 1e-13 => last.1 += 1,
            _ => vals.push((k, 1)),
        }
    }
    let mults: Vec<String> = vals.iter().map(|(_, m)| m.to_string()).collect();
    let values: Vec<String> = vals.iter().map(|(v, _)| real(*v)).collect();
    (mults.join(", "), values.join(", "))
}

/// Standards-compliant ISO 10303-21 (STEP AP242) Part 21 ASCII writer with full
/// product/unit/geometric representation context so Rhino, SolidWorks, Alias, and FreeCAD
/// import the geometry directly.
#[derive(Debug, Default)]
pub struct StepWriter {
    next_id: usize,
    body: String,
}

impl StepWriter {
    pub fn new() -> Self {
        Self {
            next_id: 1,
            body: String::with_capacity(4096),
        }
    }

    /// Emits a numbered STEP entity `#id = <entity>;` and returns its `#id`.
    pub fn emit(&mut self, entity: &str) -> usize {
        let id = self.next_id;
        self.next_id += 1;
        let _ = writeln!(self.body, "#{id} = {entity};");
        id
    }

    pub fn emit_cartesian_point(&mut self, name: &str, p: DVec3) -> usize {
        let name = step_text(name);
        self.emit(&format!(
            "CARTESIAN_POINT('{name}', ({}, {}, {}))",
            real(p.x),
            real(p.y),
            real(p.z)
        ))
    }

    pub fn emit_direction(&mut self, name: &str, d: DVec3) -> usize {
        let name = step_text(name);
        let u = d.normalize();
        self.emit(&format!(
            "DIRECTION('{name}', ({:.12E}, {:.12E}, {:.12E}))",
            u.x, u.y, u.z
        ))
    }

    /// Emits the mandatory ISO 10303 AP242 product, unit (mm / rad / sr), and 3D context block,
    /// returning `(product_def_shape_id, geom_repr_context_id)`.
    pub fn emit_ap242_product_context(&mut self, model_name: &str) -> (usize, usize) {
        let model_name = step_text(model_name);
        let app_ctx = self.emit("APPLICATION_CONTEXT('automotive_design')");
        self.emit(&format!(
            "APPLICATION_PROTOCOL_DEFINITION('international standard', 'ap242_managed_model_based_3d_engineering', 2014, #{app_ctx})"
        ));
        let prod_ctx = self.emit(&format!(
            "PRODUCT_CONTEXT('', #{app_ctx}, 'mechanical')"
        ));
        let prod = self.emit(&format!(
            "PRODUCT('{model_name}', '{model_name}', '', (#{prod_ctx}))"
        ));
        let pdf = self.emit(&format!(
            "PRODUCT_DEFINITION_FORMATION('1', '', #{prod})"
        ));
        let pd_ctx = self.emit(&format!(
            "PRODUCT_DEFINITION_CONTEXT('part definition', #{app_ctx}, 'design')"
        ));
        let pd = self.emit(&format!(
            "PRODUCT_DEFINITION('design', '', #{pdf}, #{pd_ctx})"
        ));
        let pds = self.emit(&format!(
            "PRODUCT_DEFINITION_SHAPE('', '', #{pd})"
        ));

        let len_unit = self.emit("(LENGTH_UNIT() NAMED_UNIT(*) SI_UNIT(.MILLI., .METRE.))");
        let ang_unit = self.emit("(NAMED_UNIT(*) PLANE_ANGLE_UNIT() SI_UNIT($, .RADIAN.))");
        let sr_unit = self.emit("(NAMED_UNIT(*) SI_UNIT($, .STERADIAN.) SOLID_ANGLE_UNIT())");
        let unc = self.emit(&format!(
            "UNCERTAINTY_MEASURE_WITH_UNIT(LENGTH_MEASURE(1.0E-6), #{len_unit}, 'distance_accuracy_value', 'confusion accuracy')"
        ));
        let geom_ctx = self.emit(&format!(
            "(GEOMETRIC_REPRESENTATION_CONTEXT(3) GLOBAL_UNCERTAINTY_ASSIGNED_CONTEXT((#{unc})) GLOBAL_UNIT_ASSIGNED_CONTEXT((#{len_unit}, #{ang_unit}, #{sr_unit})) REPRESENTATION_CONTEXT('{model_name}', '3D'))"
        ));
        (pds, geom_ctx)
    }

    /// Emits an exact single-span `BezierSurface` as a STEP `B_SPLINE_SURFACE_WITH_KNOTS`.
    pub fn emit_bezier_surface(&mut self, name: &str, surf: &BezierSurface) -> usize {
        let name = step_text(name);
        let du = surf.deg_u();
        let dv = surf.deg_v();
        let mut rows_str = String::new();
        for i in 0..=du {
            if i > 0 {
                rows_str.push_str(", ");
            }
            rows_str.push('(');
            for j in 0..=dv {
                if j > 0 {
                    rows_str.push_str(", ");
                }
                let pt_id = self.emit_cartesian_point("", surf.cp(i, j));
                let _ = write!(rows_str, "#{pt_id}");
            }
            rows_str.push(')');
        }

        let mult_u = du + 1;
        let mult_v = dv + 1;
        self.emit(&format!(
            "B_SPLINE_SURFACE_WITH_KNOTS('{name}', {du}, {dv}, ({rows_str}), .UNSPECIFIED., .F., .F., .F., ({mult_u}, {mult_u}), ({mult_v}, {mult_v}), (0.0, 1.0), (0.0, 1.0), .UNSPECIFIED.)"
        ))
    }

    /// Emits a general rational `NurbsSurface` as a complex STEP entity combining
    /// `B_SPLINE_SURFACE_WITH_KNOTS` and `RATIONAL_B_SPLINE_SURFACE`.
    pub fn emit_nurbs_surface(&mut self, name: &str, surf: &NurbsSurface) -> usize {
        let name = step_text(name);
        let du = surf.deg_u();
        let dv = surf.deg_v();
        let nu = surf.nu();
        let nv = surf.nv();

        let mut rows_str = String::new();
        let mut weights_str = String::new();
        for i in 0..nu {
            if i > 0 {
                rows_str.push_str(", ");
                weights_str.push_str(", ");
            }
            rows_str.push('(');
            weights_str.push('(');
            for j in 0..nv {
                if j > 0 {
                    rows_str.push_str(", ");
                    weights_str.push_str(", ");
                }
                let h = surf.cp_hom(i, j);
                let pt = h.truncate() / h.w;
                let pt_id = self.emit_cartesian_point("", pt);
                let _ = write!(rows_str, "#{pt_id}");
                weights_str.push_str(&real(h.w));
            }
            rows_str.push(')');
            weights_str.push(')');
        }

        let (mu, ku) = knot_lists(surf.knots_u());
        let (mv, kv) = knot_lists(surf.knots_v());

        self.emit(&format!(
            "(BOUNDED_SURFACE() B_SPLINE_SURFACE({du}, {dv}, ({rows_str}), .UNSPECIFIED., .F., .F., .F.) B_SPLINE_SURFACE_WITH_KNOTS(({mu}), ({mv}), ({ku}), ({kv}), .UNSPECIFIED.) GEOMETRIC_REPRESENTATION_ITEM() RATIONAL_B_SPLINE_SURFACE(({weights_str})) REPRESENTATION_ITEM('{name}') SURFACE())"
        ))
    }

    /// Wraps the accumulated entities in a complete ISO 10303-21 AP242 document envelope.
    pub fn finish(self, model_name: &str) -> String {
        let model_name = step_text(model_name);
        let mut doc = String::with_capacity(self.body.len() + 1024);
        doc.push_str("ISO-10303-21;\n");
        doc.push_str("HEADER;\n");
        let _ = writeln!(
            doc,
            "FILE_DESCRIPTION(('Aether Kernel Class-A & B-Rep Export'), '2;1');"
        );
        let _ = writeln!(
            doc,
            "FILE_NAME('{model_name}.step', '2026-11-29T22:00:00', ('Aether Kernel'), ('Aether Open Source'), 'Aether Kernel v0.1', 'Aether Kernel', '');"
        );
        doc.push_str("FILE_SCHEMA(('AP242_MANAGED_MODEL_BASED_3D_ENGINEERING_MIM_LF'));\n");
        doc.push_str("ENDSEC;\n");
        doc.push_str("DATA;\n");
        doc.push_str(&self.body);
        doc.push_str("ENDSEC;\n");
        doc.push_str("END-ISO-10303-21;\n");
        doc
    }
}

/// Exports Class-A `BezierSurface` patches inside a complete AP242 `SHAPE_DEFINITION_REPRESENTATION`.
pub fn export_bezier_surfaces_step(model_name: &str, surfaces: &[&BezierSurface]) -> String {
    let mut w = StepWriter::new();
    let context = w.emit_ap242_product_context(model_name);
    let emit = |(i, s): (usize, &&BezierSurface)| {
        w.emit_bezier_surface(&format!("class_a_patch_{i}"), s)
    };
    let ids: Vec<usize> = surfaces.iter().enumerate().map(emit).collect();
    let rep = w.emit_geometric_set(model_name, &ids, context.1);
    w.emit_shape(model_name, &[rep], context);
    w.finish(model_name)
}

/// Exports rational `NurbsSurface` patches inside a complete AP242 `SHAPE_DEFINITION_REPRESENTATION`.
pub fn export_nurbs_surfaces_step(model_name: &str, surfaces: &[&NurbsSurface]) -> String {
    export_nurbs_model_step(model_name, &NurbsModelRef { surfaces, ..NurbsModelRef::default() })
}

/// Exports a pure NURBS model as STEP AP242 in millimetres. Trimmed surfaces become faces with
/// boundary curves both in 3D and on the surface.
///
/// Numbers are written in full, so control points, weights, knots and trim loops read back exactly.
pub fn export_nurbs_model_step(model_name: &str, model: &NurbsModelRef<'_>) -> String {
    let mut w = StepWriter::new();
    let context = w.emit_ap242_product_context(model_name);
    let mut reps = Vec::new();
    let mut free = Vec::new();
    for (i, s) in model.surfaces.iter().enumerate() {
        free.push(w.emit_nurbs_surface(&format!("nurbs_patch_{i}"), s));
    }
    for (i, c) in model.curves.iter().enumerate() {
        free.push(w.emit_nurbs_curve(&format!("nurbs_curve_{i}"), c));
    }
    if !free.is_empty() || model.trimmed.is_empty() {
        reps.push(w.emit_geometric_set(model_name, &free, context.1));
    }
    if !model.trimmed.is_empty() {
        let uv_space = w.emit(
            "(GEOMETRIC_REPRESENTATION_CONTEXT(2) PARAMETRIC_REPRESENTATION_CONTEXT() REPRESENTATION_CONTEXT('2D SPACE', ''))",
        );
        let faces = model.trimmed.iter().enumerate();
        let faces: Vec<usize> = faces.map(|(i, t)| w.emit_trimmed_face(i, t, uv_space)).collect();
        // The faces need not touch, so each is a shell of its own.
        let shells: Vec<usize> =
            faces.iter().map(|f| w.emit(&format!("OPEN_SHELL('', (#{f}))"))).collect();
        let name = step_text(model_name);
        let sm = w.emit(&format!("SHELL_BASED_SURFACE_MODEL('{name}', ({}))", refs(&shells)));
        reps.push(w.emit(&format!(
            "MANIFOLD_SURFACE_SHAPE_REPRESENTATION('{name}', (#{sm}), #{})",
            context.1
        )));
    }
    w.emit_shape(model_name, &reps, context);
    w.finish(model_name)
}

fn refs(ids: &[usize]) -> String {
    ids.iter().map(|id| format!("#{id}")).collect::<Vec<_>>().join(", ")
}

impl StepWriter {
    /// Emits a rational NURBS curve in 3D.
    pub fn emit_nurbs_curve(&mut self, name: &str, curve: &NurbsCurve) -> usize {
        let hom = curve.control_points_hom();
        let points: Vec<DVec3> = hom.iter().map(|h| h.truncate() / h.w).collect();
        let ids: Vec<usize> = points.iter().map(|&p| self.emit_cartesian_point("", p)).collect();
        let weights: Vec<String> = hom.iter().map(|h| real(h.w)).collect();
        let (mults, knots) = knot_lists(curve.knots());
        self.emit(&format!(
            "(BOUNDED_CURVE() B_SPLINE_CURVE({}, ({}), .UNSPECIFIED., .F., .F.) B_SPLINE_CURVE_WITH_KNOTS(({mults}), ({knots}), .UNSPECIFIED.) CURVE() GEOMETRIC_REPRESENTATION_ITEM() RATIONAL_B_SPLINE_CURVE(({})) REPRESENTATION_ITEM('{}'))",
            curve.degree(),
            refs(&ids),
            weights.join(", "),
            step_text(name),
        ))
    }

    fn emit_geometric_set(&mut self, name: &str, ids: &[usize], context: usize) -> usize {
        let name = step_text(name);
        let set = self.emit(&format!("GEOMETRIC_SET('{name}', ({}))", refs(ids)));
        self.emit(&format!(
            "GEOMETRICALLY_BOUNDED_SURFACE_SHAPE_REPRESENTATION('{name}', (#{set}), #{context})"
        ))
    }

    /// Makes the representations the shape of the product.
    fn emit_shape(&mut self, name: &str, reps: &[usize], (shape, context): (usize, usize)) {
        let main = match reps {
            [one] => *one,
            _ => {
                let name = step_text(name);
                let origin = self.emit_cartesian_point("", DVec3::ZERO);
                let axis = self.emit(&format!("AXIS2_PLACEMENT_3D('', #{origin}, $, $)"));
                let main = self
                    .emit(&format!("SHAPE_REPRESENTATION('{name}', (#{axis}), #{context})"));
                for r in reps {
                    self.emit(&format!(
                        "SHAPE_REPRESENTATION_RELATIONSHIP('', '', #{main}, #{r})"
                    ));
                }
                main
            }
        };
        self.emit(&format!("SHAPE_DEFINITION_REPRESENTATION(#{shape}, #{main})"));
    }

    /// Emits a trimmed surface as an `ADVANCED_FACE`.
    fn emit_trimmed_face(&mut self, i: usize, t: &TrimmedNurbsSurface, uv_space: usize) -> usize {
        let surface = self.emit_nurbs_surface(&format!("nurbs_trimmed_{i}"), &t.surface);
        let mut bounds = vec![self.emit_bound("FACE_OUTER_BOUND", t, &t.outer_loop, surface, uv_space)];
        for l in &t.inner_loops {
            bounds.push(self.emit_bound("FACE_BOUND", t, l, surface, uv_space));
        }
        self.emit(&format!("ADVANCED_FACE('', ({}), #{surface}, .T.)", refs(&bounds)))
    }

    fn emit_bound(
        &mut self,
        kind: &str,
        t: &TrimmedNurbsSurface,
        l: &TrimLoop2D,
        surface: usize,
        uv_space: usize,
    ) -> usize {
        let runs: Vec<Vec<DVec2>> = split_at_corners(&t.surface, l);
        // A side that is a single point in space, such as the pole of a sphere, has no edge.
        let edges: Vec<_> = runs.iter().filter_map(|r| boundary_curves(&t.surface, r)).collect();
        let start = |w: &mut Self, c: &NurbsCurve| {
            let p = w.emit_cartesian_point("", c.evaluate(c.domain().0).point);
            w.emit(&format!("VERTEX_POINT('', #{p})"))
        };
        let vertices: Vec<usize> = edges.iter().map(|e| start(self, &e.space)).collect();
        let mut oriented = Vec::new();
        for (k, e) in edges.iter().enumerate() {
            let space = self.emit_nurbs_curve("", &e.space);
            let points = e.uv.control_points_hom().iter().map(|p| {
                self.emit(&format!("CARTESIAN_POINT('', ({}, {}))", real(p.x), real(p.y)))
            });
            let points = refs(&points.collect::<Vec<_>>());
            let (mults, knots) = knot_lists(e.uv.knots());
            let flat = self.emit(&format!(
                "B_SPLINE_CURVE_WITH_KNOTS('', 1, ({points}), .POLYLINE_FORM., .F., .F., ({mults}), ({knots}), .UNSPECIFIED.)"
            ));
            let rep = self
                .emit(&format!("DEFINITIONAL_REPRESENTATION('', (#{flat}), #{uv_space})"));
            let pcurve = self.emit(&format!("PCURVE('', #{surface}, #{rep})"));
            let curve =
                self.emit(&format!("SURFACE_CURVE('', #{space}, (#{pcurve}), .PCURVE_S1.)"));
            let (a, b) = (vertices[k], vertices[(k + 1) % vertices.len()]);
            let edge = self.emit(&format!("EDGE_CURVE('', #{a}, #{b}, #{curve}, .T.)"));
            oriented.push(self.emit(&format!("ORIENTED_EDGE('', *, *, #{edge}, .T.)")));
        }
        let edge_loop = self.emit(&format!("EDGE_LOOP('', ({}))", refs(&oriented)));
        self.emit(&format!("{kind}('', #{edge_loop}, .T.)"))
    }
}
