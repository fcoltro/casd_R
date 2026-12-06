use std::collections::HashMap;
use std::fmt::Write as _;

use kernel_brep::{BRep, SolidId, SurfaceGeom, TrimmedBRep, TrimmedFaceId, TrimmedSolid};
use kernel_geom::{BezierSurface, NurbsSurface};
use kernel_math::DVec3;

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
        self.emit(&format!(
            "CARTESIAN_POINT('{name}', ({:.12E}, {:.12E}, {:.12E}))",
            p.x, p.y, p.z
        ))
    }

    pub fn emit_direction(&mut self, name: &str, d: DVec3) -> usize {
        let u = d.normalize();
        self.emit(&format!(
            "DIRECTION('{name}', ({:.12E}, {:.12E}, {:.12E}))",
            u.x, u.y, u.z
        ))
    }

    /// Emits the mandatory ISO 10303 AP242 product, unit (mm / rad / sr), and 3D context block,
    /// returning `(product_def_shape_id, geom_repr_context_id)`.
    pub fn emit_ap242_product_context(&mut self, model_name: &str) -> (usize, usize) {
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
                let _ = write!(weights_str, "{:.12E}", h.w);
            }
            rows_str.push(')');
            weights_str.push(')');
        }

        let compress_knots = |knots: &[f64]| -> (String, String) {
            let mut vals: Vec<(f64, usize)> = Vec::new();
            for &k in knots {
                if let Some(last) = vals.last_mut()
                    && (last.0 - k).abs() <= 1e-13
                {
                    last.1 += 1;
                    continue;
                }
                vals.push((k, 1));
            }
            let mults: Vec<String> = vals.iter().map(|(_, m)| m.to_string()).collect();
            let ks: Vec<String> = vals.iter().map(|(v, _)| format!("{v:.12E}")).collect();
            (mults.join(", "), ks.join(", "))
        };
        let (mu, ku) = compress_knots(surf.knots_u());
        let (mv, kv) = compress_knots(surf.knots_v());

        self.emit(&format!(
            "(BOUNDED_SURFACE() B_SPLINE_SURFACE({du}, {dv}, ({rows_str}), .UNSPECIFIED., .F., .F., .F.) B_SPLINE_SURFACE_WITH_KNOTS(({mu}), ({mv}), ({ku}), ({kv}), .UNSPECIFIED.) GEOMETRIC_REPRESENTATION_ITEM() RATIONAL_B_SPLINE_SURFACE(({weights_str})) REPRESENTATION_ITEM('{name}') SURFACE())"
        ))
    }

    /// Wraps the accumulated entities in a complete ISO 10303-21 AP242 document envelope.
    pub fn finish(self, model_name: &str) -> String {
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
    let (pds, geom_ctx) = w.emit_ap242_product_context(model_name);

    let mut surf_ids = Vec::with_capacity(surfaces.len());
    for (idx, s) in surfaces.iter().enumerate() {
        let sid = w.emit_bezier_surface(&format!("class_a_patch_{idx}"), s);
        surf_ids.push(sid);
    }
    let refs: Vec<String> = surf_ids.iter().map(|id| format!("#{id}")).collect();
    let geom_set = w.emit(&format!(
        "GEOMETRIC_SET('{model_name}', ({}))",
        refs.join(", ")
    ));
    let shape_rep = w.emit(&format!(
        "GEOMETRICALLY_BOUNDED_SURFACE_SHAPE_REPRESENTATION('{model_name}', (#{geom_set}), #{geom_ctx})"
    ));
    w.emit(&format!(
        "SHAPE_DEFINITION_REPRESENTATION(#{pds}, #{shape_rep})"
    ));
    w.finish(model_name)
}

/// Exports rational `NurbsSurface` patches inside a complete AP242 `SHAPE_DEFINITION_REPRESENTATION`.
pub fn export_nurbs_surfaces_step(model_name: &str, surfaces: &[&NurbsSurface]) -> String {
    let mut w = StepWriter::new();
    let (pds, geom_ctx) = w.emit_ap242_product_context(model_name);

    let mut surf_ids = Vec::with_capacity(surfaces.len());
    for (idx, s) in surfaces.iter().enumerate() {
        let sid = w.emit_nurbs_surface(&format!("nurbs_patch_{idx}"), s);
        surf_ids.push(sid);
    }
    let refs: Vec<String> = surf_ids.iter().map(|id| format!("#{id}")).collect();
    let geom_set = w.emit(&format!(
        "GEOMETRIC_SET('{model_name}', ({}))",
        refs.join(", ")
    ));
    let shape_rep = w.emit(&format!(
        "GEOMETRICALLY_BOUNDED_SURFACE_SHAPE_REPRESENTATION('{model_name}', (#{geom_set}), #{geom_ctx})"
    ));
    w.emit(&format!(
        "SHAPE_DEFINITION_REPRESENTATION(#{pds}, #{shape_rep})"
    ));
    w.finish(model_name)
}

/// Exports a `BRep` solid into a complete, watertight STEP AP242 `ADVANCED_BREP_SHAPE_REPRESENTATION`
/// with **deduplicated `VERTEX_POINT`s and shared `EDGE_CURVE`s** (exact `.T.` / `.F.` orientations).
pub fn export_brep_solid_step(model_name: &str, brep: &BRep, solid_id: SolidId) -> String {
    let mut w = StepWriter::new();
    let (pds, geom_ctx) = w.emit_ap242_product_context(model_name);

    let Some(solid) = brep.solids.get(solid_id) else {
        return w.finish(model_name);
    };

    type QuantPt = (i64, i64, i64);
    let quant = |p: DVec3| -> QuantPt {
        (
            (p.x * 1e6).round() as i64,
            (p.y * 1e6).round() as i64,
            (p.z * 1e6).round() as i64,
        )
    };

    // Deduplicate VERTEX_POINTs and share EDGE_CURVEs across twin faces!
    let mut vp_cache: HashMap<QuantPt, (usize, DVec3)> = HashMap::new();
    let mut ec_cache: HashMap<(QuantPt, QuantPt), (usize, QuantPt, QuantPt)> = HashMap::new();

    let mut face_ids = Vec::with_capacity(solid.faces.len());
    for (fi, &fid) in solid.faces.iter().enumerate() {
        let Some(face) = brep.faces.get(fid) else {
            continue;
        };
        let m = face.vertices.len();
        if m < 3 {
            continue;
        }

        let mut qpts = Vec::with_capacity(m);
        let mut pts = Vec::with_capacity(m);
        for &vid in &face.vertices {
            let p = brep.vertices.get(vid).unwrap().point;
            let qp = quant(p);
            vp_cache.entry(qp).or_insert_with(|| {
                let cp = w.emit_cartesian_point("", p);
                let vp = w.emit(&format!("VERTEX_POINT('', #{cp})"));
                (vp, p)
            });
            qpts.push(qp);
            pts.push(p);
        }

        let mut oe_ids = Vec::with_capacity(m);
        for k in 0..m {
            let k1 = (k + 1) % m;
            let qa = qpts[k];
            let qb = qpts[k1];
            if qa == qb {
                continue;
            }
            let ukey = if qa < qb { (qa, qb) } else { (qb, qa) };
            let (ec_id, start_q, _) = *ec_cache.entry(ukey).or_insert_with(|| {
                let (vpa, pa) = vp_cache[&qa];
                let (vpb, pb) = vp_cache[&qb];
                let dir_vec = pb - pa;
                let len = dir_vec.length().max(1e-12);
                let cp = w.emit_cartesian_point("", pa);
                let dir = w.emit_direction("", dir_vec);
                let vec_id = w.emit(&format!("VECTOR('', #{dir}, {len:.12E})"));
                let line_id = w.emit(&format!("LINE('', #{cp}, #{vec_id})"));
                let ec = w.emit(&format!("EDGE_CURVE('', #{vpa}, #{vpb}, #{line_id}, .T.)"));
                (ec, qa, qb)
            });
            let sense = if start_q == qa { ".T." } else { ".F." };
            let oe_id = w.emit(&format!("ORIENTED_EDGE('', *, *, #{ec_id}, {sense})"));
            oe_ids.push(oe_id);
        }

        let oe_refs: Vec<String> = oe_ids.iter().map(|id| format!("#{id}")).collect();
        let loop_id = w.emit(&format!("EDGE_LOOP('', ({}))", oe_refs.join(", ")));
        let bound_id = w.emit(&format!("FACE_OUTER_BOUND('', #{loop_id}, .T.)"));

        let origin_cp = w.emit_cartesian_point("", pts[0]);
        let n_dir = w.emit_direction("", face.normal);
        let ref_v = if face.normal.x.abs() < 0.9 {
            DVec3::X
        } else {
            DVec3::Y
        };
        let x_dir = w.emit_direction("", ref_v.cross(face.normal));
        let axis_id = w.emit(&format!(
            "AXIS2_PLACEMENT_3D('', #{origin_cp}, #{n_dir}, #{x_dir})"
        ));
        let plane_id = w.emit(&format!("PLANE('', #{axis_id})"));

        let af_id = w.emit(&format!(
            "ADVANCED_FACE('face_{fi}', (#{bound_id}), #{plane_id}, .T.)"
        ));
        face_ids.push(af_id);
    }

    let face_refs: Vec<String> = face_ids.iter().map(|id| format!("#{id}")).collect();
    let shell_id = w.emit(&format!("CLOSED_SHELL('', ({}))", face_refs.join(", ")));
    let msb_id = w.emit(&format!("MANIFOLD_SOLID_BREP('{model_name}', #{shell_id})"));
    let shape_rep = w.emit(&format!(
        "ADVANCED_BREP_SHAPE_REPRESENTATION('{model_name}', (#{msb_id}), #{geom_ctx})"
    ));
    w.emit(&format!(
        "SHAPE_DEFINITION_REPRESENTATION(#{pds}, #{shape_rep})"
    ));
    w.finish(model_name)
}

/// Emits a closed 3D boundary loop as an exact ISO 10303-21 STEP `EDGE_LOOP`, automatically
/// recognizing exact analytic `CIRCLE` loops and straight polygonal `LINE` loops before falling
/// back to a degree-1 `B_SPLINE_CURVE_WITH_KNOTS` for freeform 3D space curves!
fn emit_polyline_edge_loop(w: &mut StepWriter, pts: &[DVec3]) -> Option<usize> {
    if pts.len() < 3 {
        return None;
    }
    let mut ring: Vec<DVec3> = Vec::with_capacity(pts.len() + 1);
    for &p in pts {
        if ring.last().is_none_or(|&q| (p - q).length() > 1e-10) {
            ring.push(p);
        }
    }
    while ring.len() >= 2 && (ring[0] - *ring.last().unwrap()).length() <= 1e-10 {
        ring.pop();
    }
    if ring.len() < 3 {
        return None;
    }

    // 1. Exact analytic CIRCLE recognition (coplanar, uniform radius around exact 3-pt circumcenter)
    if ring.len() >= 12 {
        let n = ring.len();
        let pa = ring[0];
        let pb = ring[n / 3];
        let pc = ring[(2 * n) / 3];
        let ab = pb - pa;
        let ac = pc - pa;
        let ab_x_ac = ab.cross(ac);
        let denom = 2.0 * ab_x_ac.length_squared();
        if denom > 1e-12 {
            // Exact 3D circumcenter immune to uneven point spacing along SSI loops
            let center = pa
                + (ab_x_ac.cross(ab) * ac.length_squared()
                    + ac.cross(ab_x_ac) * ab.length_squared())
                    / denom;
            let n_unit = ab_x_ac.normalize();
            let radii: Vec<f64> = ring.iter().map(|&p| (p - center).length()).collect();
            let r_avg = radii.iter().sum::<f64>() / (n as f64);
            if r_avg > 1e-5 {
                let max_plane_err = ring
                    .iter()
                    .map(|&p| (p - center).dot(n_unit).abs())
                    .fold(0.0_f64, f64::max);
                let max_rad_err = radii
                    .iter()
                    .map(|&r| (r - r_avg).abs())
                    .fold(0.0_f64, f64::max);
                let x_ax = (ring[0] - center - n_unit * (ring[0] - center).dot(n_unit)).normalize();
                let y_ax = n_unit.cross(x_ax);
                let mut total_ang = 0.0_f64;
                let mut prev_a = 0.0_f64;
                for i in 1..=n {
                    let d = ring[i % n] - center;
                    let a = d.dot(y_ax).atan2(d.dot(x_ax));
                    let mut da = a - prev_a;
                    while da > std::f64::consts::PI {
                        da -= std::f64::consts::TAU;
                    }
                    while da < -std::f64::consts::PI {
                        da += std::f64::consts::TAU;
                    }
                    total_ang += da;
                    prev_a = a;
                }
                if max_plane_err < 5e-4 * r_avg.max(1.0)
                    && max_rad_err < 1e-3 * r_avg
                    && (total_ang.abs() - std::f64::consts::TAU).abs() < 0.15
                {
                    let orig_id = w.emit_cartesian_point("", center);
                    let dir_z = w.emit_direction("", n_unit);
                    let dir_x = w.emit_direction("", x_ax);
                    let ax_id = w.emit(&format!("AXIS2_PLACEMENT_3D('', #{orig_id}, #{dir_z}, #{dir_x})"));
                    let circ_id = w.emit(&format!("CIRCLE('', #{ax_id}, {r_avg:.12E})"));
                    let p0_id = w.emit_cartesian_point("", center + x_ax * r_avg);
                    let vp_id = w.emit(&format!("VERTEX_POINT('', #{p0_id})"));
                    let ec_id = w.emit(&format!(
                        "EDGE_CURVE('', #{vp_id}, #{vp_id}, #{circ_id}, .T.)"
                    ));
                    let oe_sense = if total_ang >= 0.0 { ".T." } else { ".F." };
                    let oe_id = w.emit(&format!("ORIENTED_EDGE('', *, *, #{ec_id}, {oe_sense})"));
                    return Some(w.emit(&format!("EDGE_LOOP('', (#{oe_id}))")));
                }
            }
        }
    }

    // 2. Exact straight polygonal LINE loop recognition (collinear-simplified polygons <= 12 corners)
    let mut corners: Vec<DVec3> = Vec::with_capacity(ring.len());
    let rn = ring.len();
    for i in 0..rn {
        let prev = ring[(i + rn - 1) % rn];
        let curr = ring[i];
        let next = ring[(i + 1) % rn];
        let d1 = (curr - prev).normalize();
        let d2 = (next - curr).normalize();
        if d1.dot(d2) < 1.0 - 1e-7 {
            corners.push(curr);
        }
    }
    if corners.len() >= 3 && corners.len() <= 12 {
        // Verify every original point lies right on the simplified straight edges
        let cn = corners.len();
        let mut max_dev = 0.0_f64;
        for &p in &ring {
            let mut best = f64::INFINITY;
            for k in 0..cn {
                let a = corners[k];
                let b = corners[(k + 1) % cn];
                let ab = b - a;
                let l2 = ab.length_squared();
                let d = if l2 < 1e-24 {
                    (p - a).length()
                } else {
                    let t = ((p - a).dot(ab) / l2).clamp(0.0, 1.0);
                    (p - (a + ab * t)).length()
                };
                best = best.min(d);
            }
            max_dev = max_dev.max(best);
        }
        if max_dev < 1e-5 {
            let vp_ids: Vec<usize> = corners
                .iter()
                .map(|&p| {
                    let cp = w.emit_cartesian_point("", p);
                    w.emit(&format!("VERTEX_POINT('', #{cp})"))
                })
                .collect();
            let mut oe_ids = Vec::with_capacity(cn);
            for k in 0..cn {
                let a = corners[k];
                let b = corners[(k + 1) % cn];
                let dir = b - a;
                let len = dir.length().max(1e-12);
                let p_id = w.emit_cartesian_point("", a);
                let d_id = w.emit_direction("", dir / len);
                let vec_id = w.emit(&format!("VECTOR('', #{d_id}, {len:.12E})"));
                let line_id = w.emit(&format!("LINE('', #{p_id}, #{vec_id})"));
                let ec_id = w.emit(&format!(
                    "EDGE_CURVE('', #{}, #{}, #{line_id}, .T.)",
                    vp_ids[k],
                    vp_ids[(k + 1) % cn]
                ));
                oe_ids.push(w.emit(&format!("ORIENTED_EDGE('', *, *, #{ec_id}, .T.)")));
            }
            let oe_refs: Vec<String> = oe_ids.iter().map(|id| format!("#{id}")).collect();
            return Some(w.emit(&format!("EDGE_LOOP('', ({}))", oe_refs.join(", "))));
        }
    }

    // 3. Freeform 3D space curve fallback: closed degree-1 B_SPLINE_CURVE_WITH_KNOTS
    ring.push(ring[0]);
    let m = ring.len();
    let mut cp_ids = Vec::with_capacity(m);
    for &p in &ring {
        cp_ids.push(w.emit_cartesian_point("", p));
    }
    let vp_start = w.emit(&format!("VERTEX_POINT('', #{})", cp_ids[0]));
    let cp_refs: Vec<String> = cp_ids.iter().map(|id| format!("#{id}")).collect();
    let mut mults = Vec::with_capacity(m);
    let mut knots = Vec::with_capacity(m);
    for i in 0..m {
        mults.push(if i == 0 || i + 1 == m { "2" } else { "1" }.to_string());
        knots.push(format!("{:.12E}", (i as f64) / ((m - 1) as f64)));
    }
    let curve_id = w.emit(&format!(
        "B_SPLINE_CURVE_WITH_KNOTS('', 1, ({}), .UNSPECIFIED., .T., .F., ({}), ({}), .UNSPECIFIED.)",
        cp_refs.join(", "),
        mults.join(", "),
        knots.join(", ")
    ));
    let ec_id = w.emit(&format!(
        "EDGE_CURVE('', #{vp_start}, #{vp_start}, #{curve_id}, .T.)"
    ));
    let oe_id = w.emit(&format!("ORIENTED_EDGE('', *, *, #{ec_id}, .T.)"));
    Some(w.emit(&format!("EDGE_LOOP('', (#{oe_id}))")))
}

/// Emits any `SurfaceGeom` variant as its exact STEP AP242 surface entity.
fn emit_surface_geom(w: &mut StepWriter, name: &str, geom: &SurfaceGeom) -> usize {
    match geom {
        SurfaceGeom::Plane(p) => {
            let orig = w.emit_cartesian_point("", p.origin);
            let n = w.emit_direction("", p.x_axis.cross(p.y_axis));
            let x = w.emit_direction("", p.x_axis);
            let ax = w.emit(&format!("AXIS2_PLACEMENT_3D('', #{orig}, #{n}, #{x})"));
            w.emit(&format!("PLANE('{name}', #{ax})"))
        }
        SurfaceGeom::Cylinder(c) => {
            let orig = w.emit_cartesian_point("", c.frame.origin);
            let z = w.emit_direction("", c.frame.z_axis);
            let x = w.emit_direction("", c.frame.x_axis);
            let ax = w.emit(&format!("AXIS2_PLACEMENT_3D('', #{orig}, #{z}, #{x})"));
            w.emit(&format!(
                "CYLINDRICAL_SURFACE('{name}', #{ax}, {:.12E})",
                c.radius
            ))
        }
        SurfaceGeom::Sphere(s) => {
            let orig = w.emit_cartesian_point("", s.frame.origin);
            let z = w.emit_direction("", s.frame.z_axis);
            let x = w.emit_direction("", s.frame.x_axis);
            let ax = w.emit(&format!("AXIS2_PLACEMENT_3D('', #{orig}, #{z}, #{x})"));
            w.emit(&format!(
                "SPHERICAL_SURFACE('{name}', #{ax}, {:.12E})",
                s.radius
            ))
        }
        SurfaceGeom::Cone(c) => {
            let orig = w.emit_cartesian_point("", c.frame.origin);
            let z = w.emit_direction("", c.frame.z_axis);
            let x = w.emit_direction("", c.frame.x_axis);
            let ax = w.emit(&format!("AXIS2_PLACEMENT_3D('', #{orig}, #{z}, #{x})"));
            // ISO 10303-42 CONICAL_SURFACE(name, position, radius_at_origin, semi_angle_rad)
            w.emit(&format!(
                "CONICAL_SURFACE('{name}', #{ax}, 0.000000000000E+00, {:.12E})",
                c.half_angle
            ))
        }
        SurfaceGeom::Torus(t) => {
            let orig = w.emit_cartesian_point("", t.frame.origin);
            let z = w.emit_direction("", t.frame.z_axis);
            let x = w.emit_direction("", t.frame.x_axis);
            let ax = w.emit(&format!("AXIS2_PLACEMENT_3D('', #{orig}, #{z}, #{x})"));
            w.emit(&format!(
                "TOROIDAL_SURFACE('{name}', #{ax}, {:.12E}, {:.12E})",
                t.major_radius, t.minor_radius
            ))
        }
        SurfaceGeom::Bezier(b) => w.emit_bezier_surface(name, b),
        SurfaceGeom::Nurbs(n) => w.emit_nurbs_surface(name, n),
    }
}

/// Samples a `TrimmedFace`'s `TrimLoop` finely along curved UV segments into an accurate 3D polyline
/// (preventing periodic seam collapse where `(0, v)` and `(2π, v)` evaluate to the same 3D point!).
fn sample_trimmed_loop_3d(
    tbrep: &TrimmedBRep,
    fid: TrimmedFaceId,
    lid: kernel_brep::LoopId,
) -> Vec<DVec3> {
    let Some(face) = tbrep.faces.get(fid) else {
        return Vec::new();
    };
    let uv_poly = tbrep.loop_uv_polygon(lid);
    let n = uv_poly.len();
    if n < 3 {
        return Vec::new();
    }
    let is_curved = !matches!(face.surface, SurfaceGeom::Plane(_));
    if !is_curved {
        return uv_poly
            .iter()
            .map(|uv| face.surface.eval(uv.x, uv.y).point)
            .collect();
    }

    let (u0, u1) = face.surface.domain_u();
    let (v0, v1) = face.surface.domain_v();
    let max_du = ((u1 - u0).abs() / 24.0).max(1e-4);
    let max_dv = ((v1 - v0).abs() / 16.0).max(1e-4);

    let mut out = Vec::with_capacity(n * 4);
    for i in 0..n {
        let a = uv_poly[i];
        let b = uv_poly[(i + 1) % n];
        let su = ((b.x - a.x).abs() / max_du).ceil() as usize;
        let sv = ((b.y - a.y).abs() / max_dv).ceil() as usize;
        let steps = su.max(sv).clamp(1, 32);
        for s in 0..steps {
            let t = (s as f64) / (steps as f64);
            let uv = a + (b - a) * t;
            out.push(face.surface.eval(uv.x, uv.y).point);
        }
    }
    out
}

/// Emits `ADVANCED_FACE` entities for every `TrimmedFaceId` in `faces` (preserving exact analytic
/// planes/cylinders/spheres/cones/tori, Bézier/NURBS surfaces, outer loops, and inner hole loops).
pub(crate) fn emit_trimmed_advanced_faces(
    w: &mut StepWriter,
    tbrep: &TrimmedBRep,
    faces: &[TrimmedFaceId],
) -> Vec<usize> {
    let mut af_ids = Vec::with_capacity(faces.len());
    for (idx, &fid) in faces.iter().enumerate() {
        let Some(face) = tbrep.faces.get(fid) else {
            continue;
        };
        let surf_id = emit_surface_geom(w, &format!("trimmed_surf_{idx}"), &face.surface);

        let mut bound_ids = Vec::new();
        let outer_3d = sample_trimmed_loop_3d(tbrep, fid, face.outer_loop);
        if let Some(loop_id) = emit_polyline_edge_loop(w, &outer_3d) {
            bound_ids.push(w.emit(&format!("FACE_OUTER_BOUND('', #{loop_id}, .T.)")));
        }
        for &inner_lid in &face.inner_loops {
            let inner_3d = sample_trimmed_loop_3d(tbrep, fid, inner_lid);
            if let Some(loop_id) = emit_polyline_edge_loop(w, &inner_3d) {
                bound_ids.push(w.emit(&format!("FACE_BOUND('', #{loop_id}, .F.)")));
            }
        }
        let b_refs: Vec<String> = bound_ids.iter().map(|id| format!("#{id}")).collect();
        let sense = if face.orientation { ".T." } else { ".F." };
        let af_id = w.emit(&format!(
            "ADVANCED_FACE('trimmed_face_{idx}', ({}), #{surf_id}, {sense})",
            b_refs.join(", ")
        ));
        af_ids.push(af_id);
    }
    af_ids
}

/// Exports arbitrary curved `TrimmedFace`s (including outer boundaries AND inner SSI hole `FACE_BOUND`s)
/// as a complete ISO 10303-21 AP242 `MANIFOLD_SURFACE_SHAPE_REPRESENTATION` (`OPEN_SHELL` + `ADVANCED_FACE`).
pub fn export_trimmed_brep_step(
    model_name: &str,
    tbrep: &TrimmedBRep,
    faces: &[TrimmedFaceId],
) -> String {
    let mut w = StepWriter::new();
    let (pds, geom_ctx) = w.emit_ap242_product_context(model_name);

    let af_ids = emit_trimmed_advanced_faces(&mut w, tbrep, faces);
    let af_refs: Vec<String> = af_ids.iter().map(|id| format!("#{id}")).collect();
    let shell_id = w.emit(&format!("OPEN_SHELL('', ({}))", af_refs.join(", ")));
    let sbsm_id = w.emit(&format!(
        "SHELL_BASED_SURFACE_MODEL('{model_name}', (#{shell_id}))"
    ));
    let shape_rep = w.emit(&format!(
        "MANIFOLD_SURFACE_SHAPE_REPRESENTATION('{model_name}', (#{sbsm_id}), #{geom_ctx})"
    ));
    w.emit(&format!(
        "SHAPE_DEFINITION_REPRESENTATION(#{pds}, #{shape_rep})"
    ));
    w.finish(model_name)
}

/// Exports a closed hybrid analytic/NURBS `TrimmedSolid` as a complete ISO 10303-21 AP242
/// `ADVANCED_BREP_SHAPE_REPRESENTATION` (`MANIFOLD_SOLID_BREP` -> `CLOSED_SHELL` -> `ADVANCED_FACE`),
/// preserving exact `PLANE`, `CYLINDRICAL_SURFACE`, `SPHERICAL_SURFACE`, `CONICAL_SURFACE`,
/// `TOROIDAL_SURFACE`, and rational `B_SPLINE_SURFACE` geometry along with outer & inner hole loops.
pub fn export_trimmed_solid_step(
    model_name: &str,
    tbrep: &TrimmedBRep,
    solid: &TrimmedSolid,
) -> String {
    let mut w = StepWriter::new();
    let (pds, geom_ctx) = w.emit_ap242_product_context(model_name);

    let af_ids = emit_trimmed_advanced_faces(&mut w, tbrep, &solid.faces);
    let af_refs: Vec<String> = af_ids.iter().map(|id| format!("#{id}")).collect();
    let shell_id = w.emit(&format!("CLOSED_SHELL('', ({}))", af_refs.join(", ")));
    let msb_id = w.emit(&format!("MANIFOLD_SOLID_BREP('{model_name}', #{shell_id})"));
    let shape_rep = w.emit(&format!(
        "ADVANCED_BREP_SHAPE_REPRESENTATION('{model_name}', (#{msb_id}), #{geom_ctx})"
    ));
    w.emit(&format!(
        "SHAPE_DEFINITION_REPRESENTATION(#{pds}, #{shape_rep})"
    ));
    w.finish(model_name)
}

#[cfg(test)]
mod tests {
    use kernel_brep::FeatureId;

    use super::*;

    #[test]
    fn step_ap242_exports_complete_product_context_and_shared_topology() {
        let mut grid = Vec::new();
        for i in 0..=3 {
            for j in 0..=3 {
                grid.push(DVec3::new(i as f64, j as f64, 0.1 * (i * j) as f64));
            }
        }
        let surf = BezierSurface::new(3, 3, grid).unwrap();
        let step_surf = export_bezier_surfaces_step("test_patch", &[&surf]);
        assert!(step_surf.starts_with("ISO-10303-21;"));
        assert!(step_surf.contains("SHAPE_DEFINITION_REPRESENTATION"));
        assert!(step_surf.contains("GLOBAL_UNIT_ASSIGNED_CONTEXT"));
        assert!(step_surf.contains("B_SPLINE_SURFACE_WITH_KNOTS"));

        // Rational NURBS export check
        let nurbs = surf.to_nurbs();
        let step_nurbs = export_nurbs_surfaces_step("test_nurbs", &[&nurbs]);
        assert!(step_nurbs.contains("RATIONAL_B_SPLINE_SURFACE"));

        // B-Rep box: MUST have exactly 8 shared VERTEX_POINTs and 12 shared EDGE_CURVEs (24 ORIENTED_EDGEs: 12 .T. + 12 .F.)
        let mut brep = BRep::new();
        let b = brep.create_box(DVec3::ZERO, DVec3::new(2.0, 2.0, 2.0), FeatureId(1));
        let step_brep = export_brep_solid_step("unit_box", &brep, b);
        assert!(step_brep.contains("ADVANCED_BREP_SHAPE_REPRESENTATION"));
        assert!(step_brep.contains("SHAPE_DEFINITION_REPRESENTATION"));
        assert_eq!(step_brep.matches("VERTEX_POINT(").count(), 8);
        assert_eq!(step_brep.matches("EDGE_CURVE(").count(), 12);
        assert_eq!(step_brep.matches("ORIENTED_EDGE(").count(), 24);
        assert!(step_brep.contains(", .F.);"));
    }
}
