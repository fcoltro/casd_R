use kernel_brep::{
    FeatureId, ProvenanceOp, SurfaceGeom, TrimmedBRep, TrimmedFaceId, TrimmedSolid,
    split_trimmed_face_by_pcurves,
};
use kernel_geom::{NurbsSurface, ParametricSurface, SurfaceEval};
use kernel_math::{DVec2, DVec3, IntervalBox3};
use kernel_ssi::{SsiConfig, intersect_surfaces};

use crate::rolling_ball::FilletError;

/// Exact analytical offset surface `O(u, v) = S(u, v) + offset * n(u, v)` with exact
/// first derivatives via differentiation of `m = S_u × S_v` (used for Choi & Ju 1989 rolling-ball SSI).
#[derive(Debug, Clone, Copy)]
pub struct OffsetSurface<'a, S: ParametricSurface> {
    pub base: &'a S,
    pub offset: f64,
}

impl<'a, S: ParametricSurface> ParametricSurface for OffsetSurface<'a, S> {
    fn domain_u(&self) -> (f64, f64) {
        self.base.domain_u()
    }
    fn domain_v(&self) -> (f64, f64) {
        self.base.domain_v()
    }
    fn is_periodic_u(&self) -> bool {
        self.base.is_periodic_u()
    }
    fn is_periodic_v(&self) -> bool {
        self.base.is_periodic_v()
    }
    fn bounding_box(&self) -> IntervalBox3 {
        self.base.bounding_box().inflate(self.offset.abs())
    }

    fn evaluate(&self, u: f64, v: f64) -> SurfaceEval {
        let e = self.base.evaluate(u, v);
        let m = e.du.cross(e.dv);
        let m_len = m.length();
        if m_len < 1e-14 {
            return e;
        }
        let n = m / m_len;
        let mu = e.duu.cross(e.dv) + e.du.cross(e.duv);
        let mv = e.duv.cross(e.dv) + e.du.cross(e.dvv);
        let nu = (mu - mu.dot(n) * n) / m_len;
        let nv = (mv - mv.dot(n) * n) / m_len;

        SurfaceEval {
            point: e.point + self.offset * n,
            du: e.du + self.offset * nu,
            dv: e.dv + self.offset * nv,
            duu: e.duu,
            duv: e.duv,
            dvv: e.dvv,
            duuu: DVec3::ZERO,
            duuv: DVec3::ZERO,
            duvv: DVec3::ZERO,
            dvvv: DVec3::ZERO,
        }
    }
}

/// Output of Choi & Ju (1989) curved-surface rolling-ball fillet construction.
#[derive(Debug, Clone)]
pub struct CurvedFilletResult {
    /// Exact rational NURBS rolling-ball blend surface (`u` = circular cross-section, `v` = spine).
    pub surface: NurbsSurface,
    /// Rolling-ball center spine points `O_A ∩ O_B`.
    pub spine: Vec<DVec3>,
    /// Contact curve points on surface A.
    pub contact_a: Vec<DVec3>,
    /// Contact curve points on surface B.
    pub contact_b: Vec<DVec3>,
    /// Synchronized `(u, v)` contact pcurve on surface A (for B-Rep face trimming).
    pub contact_uv_a: Vec<DVec2>,
    /// Synchronized `(u, v)` contact pcurve on surface B (for B-Rep face trimming).
    pub contact_uv_b: Vec<DVec2>,
    /// Whether the rolling-ball fillet spine forms a closed loop.
    pub is_closed: bool,
    /// Maximum rolling-ball radius error across all evaluated fillet points.
    pub max_radius_error: f64,
}

/// Constructs a constant-radius rolling-ball fillet (`NurbsSurface`) between ANY two curved
/// `ParametricSurface`s (`surf_a` and `surf_b`) using Choi & Ju (1989) offset-surface SSI:
///
/// 1. Builds analytical `OffsetSurface`s `O_A = S_A + sign_a * r * n_A` and `O_B = S_B + sign_b * r * n_B`.
/// 2. Intersects `O_A ∩ O_B` via `kernel-ssi` to obtain the exact spine + contact parameters `(u_a, v_a, u_b, v_b)`.
/// 3. Sweeps exact rational quadratic circular cross-sections tangent to both curved surfaces.
pub fn create_curved_rolling_ball_fillet<SA: ParametricSurface, SB: ParametricSurface>(
    surf_a: &SA,
    sign_a: f64,
    surf_b: &SB,
    sign_b: f64,
    radius: f64,
    ssi_cfg: SsiConfig,
) -> Result<CurvedFilletResult, FilletError> {
    if radius <= 0.0 || !radius.is_finite() {
        return Err(FilletError::InvalidRadius);
    }

    let off_a = OffsetSurface {
        base: surf_a,
        offset: sign_a.signum() * radius,
    };
    let off_b = OffsetSurface {
        base: surf_b,
        offset: sign_b.signum() * radius,
    };

    let ssi = intersect_surfaces(&off_a, &off_b, ssi_cfg);
    // Pick the longest intersection spine branch
    let branch = ssi
        .curves
        .into_iter()
        .max_by_key(|c| c.points.len())
        .ok_or(FilletError::DegenerateCorner)?;

    if branch.points.len() < 2 {
        return Err(FilletError::DegenerateCorner);
    }

    let mut stations = branch.points;
    if branch.is_closed {
        stations.push(stations[0]);
    }

    let nv = stations.len();
    let mut spine = Vec::with_capacity(nv);
    let mut contact_a = Vec::with_capacity(nv);
    let mut contact_b = Vec::with_capacity(nv);
    let mut contact_uv_a = Vec::with_capacity(nv);
    let mut contact_uv_b = Vec::with_capacity(nv);

    // Row-major control net: 3 rows in u (rational quadratic arc) x nv columns in v
    let mut points = vec![DVec3::ZERO; 3 * nv];
    let mut weights = vec![1.0; 3 * nv];

    for (j, st) in stations.iter().enumerate() {
        let center = st.point;
        let pa = surf_a.evaluate(st.ua, st.va).point;
        let pb = surf_b.evaluate(st.ub, st.vb).point;

        let ra = (pa - center).normalize();
        let rb = (pb - center).normalize();
        let cos_2a = ra.dot(rb).clamp(-1.0, 1.0);
        let half_angle = 0.5 * cos_2a.acos();
        let cos_a = half_angle.cos().max(1e-3);

        // Exact rational Bézier shoulder point M for circular arc from pa to pb around center:
        // M = center + (r / cos(α)) * normalize(ra + rb)
        let bisector = (ra + rb).normalize();
        let shoulder = center + (radius / cos_a) * bisector;

        spine.push(center);
        contact_a.push(pa);
        contact_b.push(pb);
        contact_uv_a.push(DVec2::new(st.ua, st.va));
        contact_uv_b.push(DVec2::new(st.ub, st.vb));

        points[j] = pa;
        weights[j] = 1.0;
        points[nv + j] = shoulder;
        weights[nv + j] = cos_a;
        points[2 * nv + j] = pb;
        weights[2 * nv + j] = 1.0;
    }

    // Chord-length parameterized clamped knot vector along v (degree 1 piecewise-exact circular sweep)
    let mut chord_params = vec![0.0; nv];
    let mut total_len = 0.0;
    for j in 1..nv {
        total_len += (spine[j] - spine[j - 1]).length().max(1e-9);
        chord_params[j] = total_len;
    }
    if total_len > 1e-12 {
        for p in &mut chord_params {
            *p /= total_len;
        }
    }

    let mut knots_v = Vec::with_capacity(nv + 2);
    knots_v.push(0.0);
    knots_v.extend_from_slice(&chord_params);
    knots_v.push(1.0);

    let surface = NurbsSurface::new(
        2,
        1,
        vec![0.0, 0.0, 0.0, 1.0, 1.0, 1.0],
        knots_v,
        3,
        nv,
        &points,
        &weights,
    )?;

    // Measure worst-case radius error across sampled cross-sections
    let mut max_rad_err = 0.0_f64;
    for (j, &c) in spine.iter().enumerate() {
        let v = chord_params[j];
        for ku in 0..=4 {
            let u = ku as f64 / 4.0;
            let pt = surface.evaluate(u, v).point;
            max_rad_err = max_rad_err.max(((pt - c).length() - radius).abs());
        }
    }

    Ok(CurvedFilletResult {
        surface,
        spine,
        contact_a,
        contact_b,
        contact_uv_a,
        contact_uv_b,
        is_closed: branch.is_closed,
        max_radius_error: max_rad_err,
    })
}

macro_rules! dispatch_curved_fillet_a {
    ($a:expr, $sa:expr, $sb_surf:expr, $sb:expr, $r:expr, $cfg:expr) => {
        match $a {
            SurfaceGeom::Plane(fa) => create_curved_rolling_ball_fillet(fa, $sa, $sb_surf, $sb, $r, $cfg),
            SurfaceGeom::Cylinder(fa) => create_curved_rolling_ball_fillet(fa, $sa, $sb_surf, $sb, $r, $cfg),
            SurfaceGeom::Sphere(fa) => create_curved_rolling_ball_fillet(fa, $sa, $sb_surf, $sb, $r, $cfg),
            SurfaceGeom::Cone(fa) => create_curved_rolling_ball_fillet(fa, $sa, $sb_surf, $sb, $r, $cfg),
            SurfaceGeom::Torus(fa) => create_curved_rolling_ball_fillet(fa, $sa, $sb_surf, $sb, $r, $cfg),
            SurfaceGeom::Bezier(fa) => create_curved_rolling_ball_fillet(fa, $sa, $sb_surf, $sb, $r, $cfg),
            SurfaceGeom::Nurbs(fa) => create_curved_rolling_ball_fillet(fa, $sa, $sb_surf, $sb, $r, $cfg),
        }
    };
}

/// Dispatches `create_curved_rolling_ball_fillet` for any two `SurfaceGeom` variants.
pub fn create_curved_rolling_ball_fillet_geoms(
    surf_a: &SurfaceGeom,
    sign_a: f64,
    surf_b: &SurfaceGeom,
    sign_b: f64,
    radius: f64,
    ssi_cfg: SsiConfig,
) -> Result<CurvedFilletResult, FilletError> {
    match surf_b {
        SurfaceGeom::Plane(fb) => dispatch_curved_fillet_a!(surf_a, sign_a, fb, sign_b, radius, ssi_cfg),
        SurfaceGeom::Cylinder(fb) => dispatch_curved_fillet_a!(surf_a, sign_a, fb, sign_b, radius, ssi_cfg),
        SurfaceGeom::Sphere(fb) => dispatch_curved_fillet_a!(surf_a, sign_a, fb, sign_b, radius, ssi_cfg),
        SurfaceGeom::Cone(fb) => dispatch_curved_fillet_a!(surf_a, sign_a, fb, sign_b, radius, ssi_cfg),
        SurfaceGeom::Torus(fb) => dispatch_curved_fillet_a!(surf_a, sign_a, fb, sign_b, radius, ssi_cfg),
        SurfaceGeom::Bezier(fb) => dispatch_curved_fillet_a!(surf_a, sign_a, fb, sign_b, radius, ssi_cfg),
        SurfaceGeom::Nurbs(fb) => dispatch_curved_fillet_a!(surf_a, sign_a, fb, sign_b, radius, ssi_cfg),
    }
}

/// Applies an exact Choi & Ju (1989) rolling-ball curved fillet directly onto two adjacent
/// faces `(face_a, face_b)` of a `TrimmedSolid`, automatically:
/// 1. Computing the exact rational NURBS rolling-ball blend surface `O_A ∩ O_B`,
/// 2. Trimming BOTH `face_a` and `face_b` cleanly back to `contact_uv_a` and `contact_uv_b`
///    (discarding the sharp-edge corner strips while keeping all remaining face domains),
/// 3. Inserting the oriented rational NURBS fillet face into `TrimmedBRep` with `ProvenanceDag`
///    TNP lineage referencing both parent faces!
///
/// Set `convex = true` to round an outer/bore edge (rolling ball inside solid material), or
/// `convex = false` for an internal concave fillet (rolling ball outside solid material, e.g. boss root).
#[allow(clippy::too_many_arguments)]
pub fn apply_curved_fillet_to_trimmed_solid(
    tbrep: &mut TrimmedBRep,
    solid: &TrimmedSolid,
    face_a: TrimmedFaceId,
    face_b: TrimmedFaceId,
    radius: f64,
    convex: bool,
    ssi_cfg: SsiConfig,
    feature: FeatureId,
) -> Result<(TrimmedSolid, CurvedFilletResult), FilletError> {
    let fa = tbrep
        .faces
        .get(face_a)
        .ok_or(FilletError::DegenerateCorner)?
        .clone();
    let fb = tbrep
        .faces
        .get(face_b)
        .ok_or(FilletError::DegenerateCorner)?
        .clone();

    let sign_a = match (fa.orientation, convex) {
        (true, true) | (false, false) => -1.0,
        (true, false) | (false, true) => 1.0,
    };
    let sign_b = match (fb.orientation, convex) {
        (true, true) | (false, false) => -1.0,
        (true, false) | (false, true) => 1.0,
    };

    let fillet = create_curved_rolling_ball_fillet_geoms(
        &fa.surface,
        sign_a,
        &fb.surface,
        sign_b,
        radius,
        ssi_cfg,
    )?;

    // Helper: trim one parent face along its contact pcurve, discarding the strip on the fillet side
    let trim_parent = |tbrep: &mut TrimmedBRep,
                       fid: TrimmedFaceId,
                       face: &kernel_brep::TrimmedFace,
                       contact_uv_raw: &[DVec2],
                       contact_self: &[DVec3],
                       contact_partner: &[DVec3],
                       label: &'static str|
     -> Vec<TrimmedFaceId> {
        let mut pcurve_uv = contact_uv_raw.to_vec();
        if fillet.is_closed
            && pcurve_uv.len() >= 4
            && (pcurve_uv[0] - *pcurve_uv.last().unwrap()).length() < 1e-6
        {
            pcurve_uv.pop();
        }
        let orig_outer = tbrep.loop_uv_polygon(face.outer_loop);
        let orig_inners: Vec<Vec<DVec2>> = face
            .inner_loops
            .iter()
            .map(|&lid| tbrep.loop_uv_polygon(lid))
            .collect();
        let regions = split_trimmed_face_by_pcurves(
            &face.surface,
            &orig_outer,
            &orig_inners,
            &[(pcurve_uv, fillet.is_closed)],
        );

        let mut kept = Vec::new();
        for reg in regions {
            if !tbrep.point_in_trimmed_face(fid, reg.sample_uv) {
                continue;
            }
            let sample_pt = face.surface.eval(reg.sample_uv.x, reg.sample_uv.y).point;
            // Find closest station on contact_self; keep region iff sample lies AWAY from partner contact
            let mut best_idx = 0usize;
            let mut best_d2 = f64::INFINITY;
            for (k, &qs) in contact_self.iter().enumerate() {
                let d2 = (sample_pt - qs).length_squared();
                if d2 < best_d2 {
                    best_d2 = d2;
                    best_idx = k;
                }
            }
            let qs = contact_self[best_idx];
            let qp = contact_partner[best_idx];
            let toward_fillet = qp - qs;
            if (sample_pt - qs).dot(toward_fillet) < 0.0 {
                let new_fid = tbrep.add_trimmed_face_with_loops(
                    face.surface.clone(),
                    reg.outer_uv,
                    reg.inner_uvs,
                    face.orientation,
                    feature,
                    ProvenanceOp::Split,
                    vec![face.tag],
                    label,
                );
                kept.push(new_fid);
            }
        }
        kept
    };

    let trimmed_a = trim_parent(
        tbrep,
        face_a,
        &fa,
        &fillet.contact_uv_a,
        &fillet.contact_a,
        &fillet.contact_b,
        "curved_fillet_trimmed_a",
    );
    let trimmed_b = trim_parent(
        tbrep,
        face_b,
        &fb,
        &fillet.contact_uv_b,
        &fillet.contact_b,
        &fillet.contact_a,
        "curved_fillet_trimmed_b",
    );
    if trimmed_a.is_empty() || trimmed_b.is_empty() {
        return Err(FilletError::DegenerateCorner);
    }

    // Match fillet surface normal orientation to face_a's outward normal at u = 0
    let mid_v = 0.5;
    let f_eval = fillet.surface.evaluate(0.05, mid_v);
    let f_n = f_eval.normal().unwrap_or(DVec3::Z);
    let mid_station = fillet.contact_uv_a.len() / 2;
    let uv_a0 = fillet.contact_uv_a[mid_station];
    let na_nat = fa.surface.eval(uv_a0.x, uv_a0.y).normal().unwrap_or(DVec3::Z);
    let na_out = na_nat * if fa.orientation { 1.0 } else { -1.0 };
    let fillet_orientation = f_n.dot(na_out) >= 0.0;

    let (fu0, fu1) = fillet.surface.domain_u();
    let (fv0, fv1) = fillet.surface.domain_v();
    let fillet_outer = vec![
        DVec2::new(fu0, fv0),
        DVec2::new(fu1, fv0),
        DVec2::new(fu1, fv1),
        DVec2::new(fu0, fv1),
    ];
    let fillet_fid = tbrep.add_trimmed_face_with_loops(
        SurfaceGeom::Nurbs(fillet.surface.clone()),
        fillet_outer,
        Vec::new(),
        fillet_orientation,
        feature,
        ProvenanceOp::Created,
        vec![fa.tag, fb.tag],
        "curved_rolling_ball_fillet",
    );

    let mut out_faces = Vec::with_capacity(solid.faces.len() + 2);
    for &fid in &solid.faces {
        if fid == face_a {
            out_faces.extend_from_slice(&trimmed_a);
        } else if fid == face_b {
            out_faces.extend_from_slice(&trimmed_b);
        } else {
            out_faces.push(fid);
        }
    }
    out_faces.push(fillet_fid);

    let out_solid = TrimmedSolid {
        faces: out_faces,
        oracle: solid.oracle.clone(),
    };
    Ok((out_solid, fillet))
}

#[cfg(test)]
mod tests {
    use kernel_geom::{Cylinder, Plane};

    use super::*;

    #[test]
    fn curved_rolling_ball_fillet_cylinder_to_plane_exact_toroidal_ring() {
        // Vertical cylinder (R = 1.5, outward normal +radial) meeting horizontal plane z = 0 (+Z normal)
        let cyl = Cylinder::new(DVec3::ZERO, 1.5, 4.0).unwrap();
        let plane = Plane::from_origin_normal(DVec3::ZERO, DVec3::Z)
            .unwrap()
            .with_bounds((-4.0, 4.0), (-4.0, 4.0));

        let r_fillet = 0.4;
        let res = create_curved_rolling_ball_fillet(
            &cyl,
            1.0,
            &plane,
            1.0,
            r_fillet,
            SsiConfig {
                step_size: 0.2,
                ..SsiConfig::default()
            },
        )
        .unwrap();

        // Spine must be an exact circle at radius R + r = 1.9, height z = r = 0.4!
        assert!(res.spine.len() >= 12);
        assert!(
            res.max_radius_error < 1e-10,
            "Rolling-ball cross-section radius error = {}",
            res.max_radius_error
        );
        for &c in &res.spine {
            assert!((c.z - r_fillet).abs() < 1e-9);
            let rho = (c.x * c.x + c.y * c.y).sqrt();
            assert!((rho - (1.5 + r_fillet)).abs() < 1e-9);
        }
    }

    #[test]
    fn apply_curved_fillet_directly_to_drilled_box_bore_matches_pappus_volume() {
        use std::f64::consts::PI;

        use kernel_brep::{
            BooleanOp, create_trimmed_box, create_trimmed_cylinder, curved_boolean_op,
            validate_trimmed_solid,
        };

        let mut tbrep = TrimmedBRep::new();
        let bx = create_trimmed_box(
            &mut tbrep,
            DVec3::new(-2.0, -2.0, 0.0),
            DVec3::new(2.0, 2.0, 2.0),
            FeatureId(1),
        );
        let r_bore = 0.9;
        let cyl = create_trimmed_cylinder(
            &mut tbrep,
            DVec3::new(0.0, 0.0, -1.0),
            r_bore,
            4.0,
            FeatureId(2),
        );
        let drilled = curved_boolean_op(
            &mut tbrep,
            &bx,
            &cyl,
            BooleanOp::Difference,
            SsiConfig::default(),
            FeatureId(3),
        );
        assert_eq!(drilled.faces.len(), 7);

        // Locate box top face (+Z plane with bore hole) and cylindrical bore face
        let top_fid = drilled
            .faces
            .iter()
            .copied()
            .find(|&fid| {
                let f = tbrep.faces.get(fid).unwrap();
                matches!(f.surface, SurfaceGeom::Plane(_))
                    && f.surface.eval(0.5, 0.5).point.z > 1.9
            })
            .expect("top face found");
        let bore_fid = drilled
            .faces
            .iter()
            .copied()
            .find(|&fid| matches!(tbrep.faces.get(fid).unwrap().surface, SurfaceGeom::Cylinder(_)))
            .expect("bore face found");

        let r_fil = 0.25;
        let (filleted, fillet_res) = apply_curved_fillet_to_trimmed_solid(
            &mut tbrep,
            &drilled,
            top_fid,
            bore_fid,
            r_fil,
            true,
            SsiConfig {
                step_size: 0.12,
                ..SsiConfig::default()
            },
            FeatureId(4),
        )
        .expect("applied curved fillet succeeds");

        assert!(fillet_res.is_closed);
        assert!(fillet_res.max_radius_error < 1e-10);
        // 7 original faces + 1 exact rational NURBS toroidal blend face = 8 faces
        assert_eq!(filleted.faces.len(), 8);

        let rep = validate_trimmed_solid(&mut tbrep, &filleted, 20, 20, 0.08);
        // Exact analytical volume via Pappus's Centroid Theorem
        let v_drilled = 4.0 * 4.0 * 2.0 - PI * r_bore * r_bore * 2.0;
        let v_sq = 2.0 * PI * (r_fil * r_fil) * (r_bore + 0.5 * r_fil);
        let v_qcirc = 2.0 * PI * (0.25 * PI * r_fil * r_fil) * (r_bore + r_fil - (4.0 * r_fil) / (3.0 * PI));
        let v_removed = v_sq - v_qcirc;
        let exact_vol = v_drilled - v_removed;

        assert!(
            (rep.signed_volume - exact_vol).abs() / exact_vol < 0.015,
            "Filleted bore volume mismatch: got {:.6}, exact {exact_vol:.6} (drilled={v_drilled:.6}, gap={:.4})",
            rep.signed_volume,
            rep.max_seam_gap
        );
    }
}
