//! Verification suite for Task 5 (`kernel-class-a`):
//! - Native multi-span rational NURBS **Align Curve** (`align_nurbs_curve`, `G0`–`G3`, endpoint &
//!   interior parameter targets, Position Influence, opposite-end lock, tangent scale)
//! - Native multi-span rational NURBS **Align Surface** (`align_nurbs_surface`, `G0`–`G3`,
//!   Partial/Skew `target_range`, `flip_target`, Position Influence, opposite-edge lock)
//! - Alias **Align (Project / Edge-to-CoS)** (`align_surface_to_cos`, `G0`–`G2`) certified with
//!   `measure_cos_seam`
//! - Alias **Symmetry Plane Alignment** (`align_surface_symmetry`, `G0`–`G3`, centerline & oblique
//!   planes) certified with `mirror_nurbs_surface` + `measure_parametric_seam` + `measure_symmetry_seam`
//! - Native multi-span rational NURBS **Fairing** (`nurbs_thin_plate_energy`, `fair_nurbs_surface`,
//!   `nurbs_curve_bending_energy`, `fair_nurbs_curve`, dense Cholesky & sparse `IC(0)`-PCG paths)

use std::f64::consts::PI;

use kernel_class_a::{
    Continuity, NurbsCurveAlignOptions, NurbsCurveFairingOptions, NurbsCurveTarget, NurbsEdgeLock,
    NurbsFairingOptions, NurbsSurfaceAlignOptions, SurfaceCosAlignOptions, SurfaceSymmetryOptions,
    SymmetryPlane, align_nurbs_curve, align_nurbs_surface, align_surface_symmetry,
    align_surface_to_cos, fair_nurbs_curve, fair_nurbs_surface, measure_cos_seam,
    measure_curve_continuity, measure_parametric_seam, measure_symmetry_seam, mirror_nurbs_surface,
    nurbs_curve_bending_energy, nurbs_thin_plate_energy,
};
use kernel_geom::{
    Axis3, CurveEnd, EdgeSide, NurbsCurve, NurbsSurface, ParametricCurve, ParametricSurface,
};
use kernel_math::DVec3;

/// Builds a smooth multi-span rational NURBS surface `(deg_u, deg_v)` over `x ∈ [x0, x1]`, `y ∈ [y0, y1]`.
#[allow(clippy::too_many_arguments)]
fn make_multi_span_rational_surface(
    deg_u: usize,
    deg_v: usize,
    knots_u: Vec<f64>,
    knots_v: Vec<f64>,
    x0: f64,
    x1: f64,
    y0: f64,
    y1: f64,
    z_fn: impl Fn(f64, f64) -> f64,
    w_fn: impl Fn(usize, usize) -> f64,
) -> NurbsSurface {
    let nu = knots_u.len() - deg_u - 1;
    let nv = knots_v.len() - deg_v - 1;
    let mut pts = Vec::with_capacity(nu * nv);
    let mut wts = Vec::with_capacity(nu * nv);
    for i in 0..nu {
        let su = (i as f64) / ((nu - 1) as f64);
        let x = x0 + su * (x1 - x0);
        for j in 0..nv {
            let sv = (j as f64) / ((nv - 1) as f64);
            let y = y0 + sv * (y1 - y0);
            pts.push(DVec3::new(x, y, z_fn(x, y)));
            wts.push(w_fn(i, j));
        }
    }
    NurbsSurface::new(deg_u, deg_v, knots_u, knots_v, nu, nv, &pts, &wts).unwrap()
}

fn uniform_clamped_knots(deg: usize, spans: usize) -> Vec<f64> {
    let mut k = vec![0.0; deg + 1];
    for i in 1..spans {
        k.push((i as f64) / (spans as f64));
    }
    k.extend(std::iter::repeat_n(1.0, deg + 1));
    k
}

// =====================================================================================
// 1. Multi-Span Rational NURBS Curve Alignment (`align_nurbs_curve`)
// =====================================================================================

#[test]
fn align_nurbs_curve_multi_span_rational_g0_to_g3_param_and_position_influence() {
    // Degree-4, 3-span non-uniform rational target curve (7 CVs)
    let target = NurbsCurve::new(
        4,
        vec![0.0, 0.0, 0.0, 0.0, 0.0, 0.3, 0.72, 1.0, 1.0, 1.0, 1.0, 1.0],
        &[
            DVec3::new(0.0, 0.0, 0.0),
            DVec3::new(1.2, 0.8, 0.2),
            DVec3::new(2.6, 1.7, 0.7),
            DVec3::new(4.1, 1.9, 1.1),
            DVec3::new(5.5, 1.3, 0.9),
            DVec3::new(6.8, 0.6, 0.4),
            DVec3::new(8.0, 0.2, 0.0),
        ],
        &[1.0, 1.25, 0.8, 1.15, 0.9, 1.3, 1.0],
    )
    .unwrap();

    // Degree-4, 4-span non-uniform rational source curve (8 CVs)
    let source = NurbsCurve::new(
        4,
        vec![
            0.0, 0.0, 0.0, 0.0, 0.0, 0.22, 0.5, 0.78, 1.0, 1.0, 1.0, 1.0, 1.0,
        ],
        &[
            DVec3::new(8.4, -0.3, 0.3),
            DVec3::new(9.6, -0.9, -0.1),
            DVec3::new(11.0, -1.2, 0.4),
            DVec3::new(12.5, -0.7, 0.9),
            DVec3::new(14.0, 0.1, 0.7),
            DVec3::new(15.4, 0.8, 0.3),
            DVec3::new(16.7, 1.1, 0.1),
            DVec3::new(18.0, 0.9, 0.0),
        ],
        &[1.0, 0.85, 1.35, 0.95, 1.2, 0.8, 1.1, 1.0],
    )
    .unwrap();

    // 1. Exact G0, G1, G2, G3 alignment preserving exact knots & rational weights
    for level in [
        Continuity::G0,
        Continuity::G1,
        Continuity::G2,
        Continuity::G3,
    ] {
        let opts = NurbsCurveAlignOptions {
            continuity: level,
            source_end: CurveEnd::Start,
            target: NurbsCurveTarget::End(CurveEnd::End),
            ..Default::default()
        };
        let res = align_nurbs_curve(&target, &source, &opts).unwrap();
        assert_eq!(res.curve.degree(), source.degree());
        assert_eq!(res.curve.knots(), source.knots());
        for (h0, h1) in source
            .control_points_hom()
            .iter()
            .zip(res.curve.control_points_hom().iter())
        {
            assert_eq!(h0.w, h1.w, "rational weight must be bitwise preserved");
        }
        assert!(
            res.report.satisfies(level),
            "curve align report failed {level:?}: {:?}",
            res.report
        );
        let indep = measure_curve_continuity(&target, CurveEnd::End, &res.curve, CurveEnd::Start);
        assert!(
            indep.satisfies(level),
            "independent measure_curve_continuity failed {level:?}: {indep:?}"
        );
    }

    // 2. Align source End to target Start (reversed endpoints) at G3
    let opts_end = NurbsCurveAlignOptions {
        continuity: Continuity::G3,
        source_end: CurveEnd::End,
        target: NurbsCurveTarget::End(CurveEnd::Start),
        ..Default::default()
    };
    let res_end = align_nurbs_curve(&target, &source, &opts_end).unwrap();
    let indep_end =
        measure_curve_continuity(&target, CurveEnd::Start, &res_end.curve, CurveEnd::End);
    assert!(
        indep_end.satisfies(Continuity::G3),
        "reversed end-to-start G3 failed: {indep_end:?}"
    );

    // 3. Align to an interior parameter `t = 0.42` of target (both forward & reverse flow) at G3
    for reverse_flow in [false, true] {
        let opts_param = NurbsCurveAlignOptions {
            continuity: Continuity::G3,
            source_end: CurveEnd::Start,
            target: NurbsCurveTarget::Parameter {
                t: 0.42,
                reverse_flow,
            },
            tangent_scale: Some(1.4),
            ..Default::default()
        };
        let res_p = align_nurbs_curve(&target, &source, &opts_param).unwrap();
        assert!(
            res_p.report.satisfies(Continuity::G3),
            "interior parameter G3 (reverse={reverse_flow}) failed: {:?}",
            res_p.report
        );
        let p_tgt = target.evaluate(0.42).point;
        assert!((res_p.curve.evaluate(0.0).point - p_tgt).length() < 1e-11);
    }

    // 4. Position Influence (0.0 vs 0.5 vs 1.0) + opposite_lock = G1 (last 2 CVs bitwise untouched!)
    let run_inf = |inf: f64| {
        align_nurbs_curve(
            &target,
            &source,
            &NurbsCurveAlignOptions {
                continuity: Continuity::G2,
                source_end: CurveEnd::Start,
                target: NurbsCurveTarget::End(CurveEnd::End),
                position_influence: inf,
                opposite_lock: Some(Continuity::G1),
                ..Default::default()
            },
        )
        .unwrap()
    };
    let r0 = run_inf(0.0);
    let r5 = run_inf(0.5);
    let r1 = run_inf(1.0);
    assert!(r0.report.satisfies(Continuity::G2));
    assert!(r5.report.satisfies(Continuity::G2));
    assert!(r1.report.satisfies(Continuity::G2));

    let cv_disp = |c: &NurbsCurve, i: usize| {
        let a = source.control_points_hom()[i];
        let b = c.control_points_hom()[i];
        (b.truncate() / b.w - a.truncate() / a.w).length()
    };
    // Interior free CV index 4: 0 displacement at inf=0, strictly larger at 0.5 and 1.0
    assert!(cv_disp(&r0.curve, 4) < 1e-14);
    assert!(cv_disp(&r5.curve, 4) > 1e-4);
    assert!(cv_disp(&r1.curve, 4) > cv_disp(&r5.curve, 4) * 1.9);
    // Opposite G1-locked CVs (6, 7) are bitwise identical to `source`!
    for idx in [6usize, 7] {
        assert_eq!(
            r1.curve.control_points_hom()[idx],
            source.control_points_hom()[idx]
        );
    }

    // 5. Reject insufficient degree or invalid parameters cleanly
    let lin = NurbsCurve::line(DVec3::ZERO, DVec3::X).unwrap();
    assert!(
        align_nurbs_curve(
            &target,
            &lin,
            &NurbsCurveAlignOptions {
                continuity: Continuity::G2,
                ..Default::default()
            },
        )
        .is_err()
    );
    assert!(
        align_nurbs_curve(
            &target,
            &source,
            &NurbsCurveAlignOptions {
                position_influence: 1.5,
                ..Default::default()
            },
        )
        .is_err()
    );
}

// =====================================================================================
// 2. Multi-Span Rational NURBS Surface Edge-to-Edge & Partial/Skew Alignment
// =====================================================================================

#[test]
fn align_nurbs_surface_multi_span_rational_g0_to_g3_partial_and_influence() {
    let ku_t = vec![0.0, 0.0, 0.0, 0.0, 0.0, 0.45, 1.0, 1.0, 1.0, 1.0, 1.0]; // deg 4, 2 spans, nu=6
    let kv_t = vec![0.0, 0.0, 0.0, 0.0, 0.35, 0.7, 1.0, 1.0, 1.0, 1.0]; // deg 3, 3 spans, nv=6
    let ku_s = vec![0.0, 0.0, 0.0, 0.0, 0.0, 0.3, 0.65, 1.0, 1.0, 1.0, 1.0, 1.0]; // deg 4, 3 spans, nu=7

    // Separable rational weights w(i, j) = wu[i] * wv[j]: different wu[i] and knots_u, shared wv[j]
    let wu_t = [1.0, 1.25, 0.85, 1.15, 0.9, 1.0];
    let wu_s = [1.0, 0.8, 1.3, 0.95, 1.2, 0.85, 1.0];
    let wv_shared = [1.0, 1.2, 0.85, 1.15, 0.9, 1.0];

    let target = make_multi_span_rational_surface(
        4,
        3,
        ku_t,
        kv_t.clone(),
        0.0,
        5.0,
        0.0,
        4.0,
        |x, y| 0.45 * (x * 0.4).sin() + 0.25 * (y * 0.7).cos() + 0.03 * x * y,
        |i, j| wu_t[i] * wv_shared[j],
    );
    let source = make_multi_span_rational_surface(
        4,
        3,
        ku_s,
        kv_t,
        5.3,
        10.5,
        0.1,
        4.2,
        |x, y| -0.3 + 0.2 * ((x - 5.0) * 0.5).cos() - 0.15 * (y * 0.6).sin(),
        |i, j| wu_s[i] * wv_shared[j],
    );

    // 1. Exact G0, G1, G2, G3 edge-to-edge alignment on multi-span rational NURBS
    for level in [
        Continuity::G0,
        Continuity::G1,
        Continuity::G2,
        Continuity::G3,
    ] {
        let opts = NurbsSurfaceAlignOptions {
            continuity: level,
            source_edge: EdgeSide::U0,
            target_edge: EdgeSide::U1,
            ..Default::default()
        };
        let res = align_nurbs_surface(&target, &source, &opts).unwrap();
        // Exact Explicit Control structure & rational weights preserved bitwise!
        assert_eq!(res.surface.deg_u(), source.deg_u());
        assert_eq!(res.surface.deg_v(), source.deg_v());
        assert_eq!(res.surface.knots_u(), source.knots_u());
        assert_eq!(res.surface.knots_v(), source.knots_v());
        for (h0, h1) in source
            .control_points_hom()
            .iter()
            .zip(res.surface.control_points_hom().iter())
        {
            assert_eq!(h0.w, h1.w);
        }

        let seam =
            measure_parametric_seam(&target, EdgeSide::U1, &res.surface, EdgeSide::U0, false, 33);
        assert!(
            seam.summary.satisfies(level),
            "rational multi-span surface seam failed {level:?}: {:?}",
            seam.summary
        );
    }

    // 2. Flipped seam orientation & V1 -> V0 edges at G2 (with reversed seam weights!)
    let wu_v = [1.0, 1.2, 0.9, 1.15, 1.0];
    let wv_t2 = [1.0, 0.85, 1.25, 0.9, 1.1, 1.0];
    let wv_s2 = [1.0, 1.15, 0.8, 1.2, 0.95, 1.0];
    let target_v = make_multi_span_rational_surface(
        3,
        4,
        uniform_clamped_knots(3, 2),
        uniform_clamped_knots(4, 2),
        0.0,
        4.0,
        0.0,
        5.0,
        |x, y| 0.3 * (x * 0.5).sin() + 0.2 * (y * 0.4).cos(),
        |i, j| wu_v[i] * wv_t2[j],
    );
    let source_v = make_multi_span_rational_surface(
        3,
        4,
        uniform_clamped_knots(3, 2),
        uniform_clamped_knots(4, 2),
        0.0,
        4.0,
        5.4,
        10.0,
        |x, y| -0.2 + 0.1 * x - 0.1 * (y - 5.0),
        |i, j| wu_v[4 - i] * wv_s2[j],
    );
    let res_flip = align_nurbs_surface(
        &target_v,
        &source_v,
        &NurbsSurfaceAlignOptions {
            continuity: Continuity::G2,
            source_edge: EdgeSide::V0,
            target_edge: EdgeSide::V1,
            flip_target: true,
            ..Default::default()
        },
    )
    .unwrap();
    let seam_flip = measure_parametric_seam(
        &target_v,
        EdgeSide::V1,
        &res_flip.surface,
        EdgeSide::V0,
        true,
        33,
    );
    assert!(
        seam_flip.summary.satisfies(Continuity::G2),
        "flipped V1->V0 G2 failed: {:?}",
        seam_flip.summary
    );

    // 2b. Non-matching cross-rational Explicit Control fit (polynomial patch aligned to rational cylinder edge)
    let cyl_tgt = NurbsSurface::cylinder(Axis3::world(DVec3::ZERO), 2.5, 6.0).unwrap();
    let cyl_quad = cyl_tgt.sub_patch(0.0, 0.25, 0.0, 1.0);
    let poly_ext = make_multi_span_rational_surface(
        3,
        3,
        uniform_clamped_knots(3, 2),
        uniform_clamped_knots(3, 8),
        0.0,
        2.5,
        0.0,
        2.5,
        |_, _| 6.0,
        |_, _| 1.0,
    );
    let res_cross_rat = align_nurbs_surface(
        &cyl_quad,
        &poly_ext,
        &NurbsSurfaceAlignOptions {
            continuity: Continuity::G2,
            source_edge: EdgeSide::U0,
            target_edge: EdgeSide::V1,
            ..Default::default()
        },
    )
    .unwrap();
    assert!(
        res_cross_rat.max_position_gap < 5e-4,
        "cross-rational G2 gap: {:e}",
        res_cross_rat.max_position_gap
    );
    assert!(
        res_cross_rat.max_normal_angle_deg < 2e-2,
        "cross-rational G2 normal deg: {:e}",
        res_cross_rat.max_normal_angle_deg
    );

    // 3. Partial / Skew alignment onto sub-range [0.2, 0.8] of target U1 at G2 & G3
    let poly_target = make_multi_span_rational_surface(
        4,
        3,
        uniform_clamped_knots(4, 1),
        uniform_clamped_knots(3, 1),
        0.0,
        5.0,
        0.0,
        6.0,
        |x, y| 0.08 * x * x - 0.05 * y * y + 0.02 * x * y,
        |_, _| 1.0,
    );
    let poly_source = make_multi_span_rational_surface(
        4,
        3,
        uniform_clamped_knots(4, 2),
        uniform_clamped_knots(3, 1),
        5.2,
        9.0,
        1.0,
        5.0,
        |x, y| 0.1 * (x - 5.0) + 0.05 * y,
        |_, _| 1.0,
    );
    let res_partial = align_nurbs_surface(
        &poly_target,
        &poly_source,
        &NurbsSurfaceAlignOptions {
            continuity: Continuity::G3,
            source_edge: EdgeSide::U0,
            target_edge: EdgeSide::U1,
            target_range: Some((0.2, 0.8)),
            ..Default::default()
        },
    )
    .unwrap();
    assert!(
        res_partial.max_position_gap < 1e-10,
        "partial G3 gap: {:e}",
        res_partial.max_position_gap
    );
    assert!(
        res_partial.max_normal_angle_deg < 1e-7,
        "partial G3 normal deg: {:e}",
        res_partial.max_normal_angle_deg
    );
    assert!(
        res_partial.max_curvature_diff < 1e-6,
        "partial G3 curvature diff: {:e}",
        res_partial.max_curvature_diff
    );
    assert!(
        res_partial.max_curvature_rate_diff < 1e-5,
        "partial G3 curvature-rate diff: {:e}",
        res_partial.max_curvature_rate_diff
    );
    // Endpoints match target at v = 0.2 and v = 0.8 identically
    assert!(
        (res_partial.surface.evaluate(0.0, 0.0).point - poly_target.evaluate(1.0, 0.2).point)
            .length()
            < 1e-11
    );
    assert!(
        (res_partial.surface.evaluate(0.0, 1.0).point - poly_target.evaluate(1.0, 0.8).point)
            .length()
            < 1e-11
    );

    // 4. Position Influence (0.0 vs 0.85) + opposite_lock = G1 (last 2 rows bitwise intact!)
    let r_no_inf = align_nurbs_surface(
        &target,
        &source,
        &NurbsSurfaceAlignOptions {
            continuity: Continuity::G2,
            source_edge: EdgeSide::U0,
            target_edge: EdgeSide::U1,
            position_influence: 0.0,
            opposite_lock: Some(Continuity::G1),
            ..Default::default()
        },
    )
    .unwrap();
    let r_inf = align_nurbs_surface(
        &target,
        &source,
        &NurbsSurfaceAlignOptions {
            continuity: Continuity::G2,
            source_edge: EdgeSide::U0,
            target_edge: EdgeSide::U1,
            position_influence: 0.85,
            opposite_lock: Some(Continuity::G1),
            ..Default::default()
        },
    )
    .unwrap();
    let nu = source.nu();
    let nv = source.nv();
    // Free interior row i = 3 moves under position_influence = 0.85, stays fixed under 0.0
    let mut disp_no_inf = 0.0_f64;
    let mut disp_inf = 0.0_f64;
    for j in 0..nv {
        let p0 = source.cp_hom(3, j);
        let pa = r_no_inf.surface.cp_hom(3, j);
        let pb = r_inf.surface.cp_hom(3, j);
        disp_no_inf = disp_no_inf.max((pa.truncate() / pa.w - p0.truncate() / p0.w).length());
        disp_inf = disp_inf.max((pb.truncate() / pb.w - p0.truncate() / p0.w).length());
    }
    assert!(disp_no_inf < 1e-14);
    assert!(disp_inf > 1e-2);
    // Opposite G1-locked rows (nu-2, nu-1) are bitwise identical to `source`!
    for i in (nu - 2)..nu {
        for j in 0..nv {
            assert_eq!(r_inf.surface.cp_hom(i, j), source.cp_hom(i, j));
        }
    }
}

// =====================================================================================
// 3. Alias Align (Project / Edge-to-CoS) (`align_surface_to_cos` + `measure_cos_seam`)
// =====================================================================================

#[test]
fn align_surface_to_cos_g0_g1_g2_on_cylinder_and_sphere() {
    // 1. Align a multi-span surface onto a sub-range of a cylinder iso-curve CoS at G0, G1, G2
    let cyl = NurbsSurface::cylinder(Axis3::world(DVec3::ZERO), 3.0, 8.0).unwrap();
    let cos_ring = cyl.extract_iso_v(0.5).unwrap(); // circle at z = 4.0

    // Multi-span degree-(3, 3) source patch initially hovering above the cylinder
    let source_cyl = make_multi_span_rational_surface(
        3,
        3,
        uniform_clamped_knots(3, 2),
        uniform_clamped_knots(3, 8),
        3.2,
        3.2,
        0.0,
        1.0,
        |_, _| 4.0,
        |_, _| 1.0,
    );
    // Position source roughly extending upward along +Z from near the first quadrant of `cos_ring`
    let mut pts_src = Vec::new();
    let nu = source_cyl.nu();
    let nv = source_cyl.nv();
    for i in 0..nu {
        let su = (i as f64) / ((nu - 1) as f64);
        for j in 0..nv {
            let sv = (j as f64) / ((nv - 1) as f64);
            let t = 0.04 + 0.18 * sv;
            let p_c = cos_ring.evaluate(t).point;
            pts_src.push(p_c + DVec3::new(0.3 * su, 0.2 * su, 2.5 * su + 0.15));
        }
    }
    let source_cyl = NurbsSurface::new(
        3,
        3,
        source_cyl.knots_u().to_vec(),
        source_cyl.knots_v().to_vec(),
        nu,
        nv,
        &pts_src,
        &vec![1.0; nu * nv],
    )
    .unwrap();

    for level in [Continuity::G0, Continuity::G1, Continuity::G2] {
        let opts = SurfaceCosAlignOptions {
            continuity: level,
            source_edge: EdgeSide::U0,
            cos_range: Some((0.04, 0.22)),
            flip_cos: false,
            flip_cross_dir: false,
            position_influence: 0.4,
            opposite_lock: Some(Continuity::G0),
            tangent_scale: None,
        };
        let res = align_surface_to_cos(&cyl, &cos_ring, &source_cyl, &opts).unwrap();
        let rep = measure_cos_seam(
            &res.surface,
            EdgeSide::U0,
            &cyl,
            &cos_ring,
            Some((0.04, 0.22)),
            false,
            33,
        )
        .unwrap();
        assert!(
            rep.max_position_gap < 1e-4,
            "CoS {level:?} position gap too large: {:e}",
            rep.max_position_gap
        );
        if level >= Continuity::G1 {
            assert!(
                rep.max_normal_angle_deg < 1e-2,
                "CoS {level:?} normal angle too large: {:e} deg",
                rep.max_normal_angle_deg
            );
            assert!(
                rep.max_cross_tangent_angle_deg < 1e-2,
                "CoS {level:?} cross-tangent angle too large: {:e} deg",
                rep.max_cross_tangent_angle_deg
            );
        }
        if level >= Continuity::G2 {
            assert!(
                rep.max_cross_curvature_diff < 5e-3,
                "CoS G2 cross curvature diff too large: {:e}",
                rep.max_cross_curvature_diff
            );
            assert!(
                rep.max_normal_curvature_diff < 5e-3,
                "CoS G2 Dupin normal curvature diff too large: {:e}",
                rep.max_normal_curvature_diff
            );
        }
        // Opposite G0-locked row bitwise preserved!
        for j in 0..nv {
            assert_eq!(res.surface.cp_hom(nu - 1, j), source_cyl.cp_hom(nu - 1, j));
        }
    }

    // 2. Align onto a curved diagonal CoS on a rational sphere (R = 4.0) at G2
    let sphere = NurbsSurface::sphere(Axis3::world(DVec3::ZERO), 4.0).unwrap();
    let cos_pts: Vec<DVec3> = (0..=6)
        .map(|k| {
            let s = (k as f64) / 6.0;
            let u = 0.04 + 0.16 * s;
            let v = 0.58 + 0.14 * s + 0.03 * (PI * s).sin();
            sphere.evaluate(u, v).point
        })
        .collect();
    let cos_sph = NurbsCurve::new(3, uniform_clamped_knots(3, 4), &cos_pts, &[1.0; 7]).unwrap();
    let mut sph_src_pts = Vec::new();
    // The projected CoS has curvature-rate jumps at its own knots, so the cubic edge needs 32 spans
    // (35 CVs) to follow it to the tolerances below. Curvature is the limiting one; 16 spans are
    // already enough for the position and normal tolerances.
    let s_nu = 5;
    let s_nv = 35;
    for i in 0..s_nu {
        let su = (i as f64) / ((s_nu - 1) as f64);
        for j in 0..s_nv {
            let sv = (j as f64) / ((s_nv - 1) as f64);
            let p0 = cos_sph.evaluate(sv).point;
            sph_src_pts.push(p0 + DVec3::new(0.0, 0.0, 1.5 * su + 0.2));
        }
    }
    let sph_src = NurbsSurface::new(
        3,
        3,
        uniform_clamped_knots(3, 2),
        uniform_clamped_knots(3, 32),
        s_nu,
        s_nv,
        &sph_src_pts,
        &vec![1.0; s_nu * s_nv],
    )
    .unwrap();
    let res_sph = align_surface_to_cos(
        &sphere,
        &cos_sph,
        &sph_src,
        &SurfaceCosAlignOptions {
            continuity: Continuity::G2,
            source_edge: EdgeSide::U0,
            flip_cos: true,
            ..Default::default()
        },
    )
    .unwrap();
    let rep_sph = measure_cos_seam(
        &res_sph.surface,
        EdgeSide::U0,
        &sphere,
        &cos_sph,
        None,
        true,
        33,
    )
    .unwrap();
    assert!(
        rep_sph.max_position_gap < 5e-4,
        "sphere CoS G2 gap: {:e}",
        rep_sph.max_position_gap
    );
    assert!(
        rep_sph.max_normal_angle_deg < 5e-2,
        "sphere CoS G2 normal deg: {:e}",
        rep_sph.max_normal_angle_deg
    );
    assert!(
        rep_sph.max_normal_curvature_diff < 5e-3,
        "sphere CoS G2 Dupin curvature diff: {:e}",
        rep_sph.max_normal_curvature_diff
    );

    // 3. Reject G3 cleanly
    assert!(
        align_surface_to_cos(
            &cyl,
            &cos_ring,
            &source_cyl,
            &SurfaceCosAlignOptions {
                continuity: Continuity::G3,
                ..Default::default()
            },
        )
        .is_err()
    );
}

// =====================================================================================
// 4. Alias Symmetry Plane Alignment (`align_surface_symmetry` + `measure_symmetry_seam`)
// =====================================================================================

#[test]
fn align_surface_symmetry_g0_to_g3_rational_centerline_and_oblique_plane() {
    // Multi-span rational automotive hood half initially tilted & offset off Y = 0
    // Separable rational weights w(i, j) = wu[i] * wv[j] vary in BOTH u and v!
    let wu_hood = [1.0, 0.85, 1.25, 0.9, 1.15, 0.95, 1.0];
    let wv_hood = [1.0, 1.2, 0.85, 1.15, 1.0];
    let hood = make_multi_span_rational_surface(
        4,
        3,
        vec![0.0, 0.0, 0.0, 0.0, 0.0, 0.35, 0.72, 1.0, 1.0, 1.0, 1.0, 1.0], // deg 4, 3 spans, nu=7
        vec![0.0, 0.0, 0.0, 0.0, 0.5, 1.0, 1.0, 1.0, 1.0],                  // deg 3, 2 spans, nv=5
        0.15,
        3.5,
        0.0,
        5.0,
        |y, x| 1.2 - 0.12 * y * y + 0.06 * y + 0.03 * y * y * y - 0.04 * x * x,
        |i, j| wu_hood[i] * wv_hood[j],
    );
    // Swap X/Y roles so U0 runs near Y = 0 (origin + Y-normal symmetry plane `SymmetryPlane::xz()`)
    let mut hood_pts = Vec::with_capacity(hood.nu() * hood.nv());
    let mut hood_wts = Vec::with_capacity(hood.nu() * hood.nv());
    for &h in hood.control_points_hom() {
        let p = h.truncate() / h.w;
        // Put the original `x` (0.15..3.5) on the Y axis and original `y` (0..5) on X!
        hood_pts.push(DVec3::new(p.y, p.x, p.z));
        hood_wts.push(h.w);
    }
    let hood = NurbsSurface::new(
        hood.deg_u(),
        hood.deg_v(),
        hood.knots_u().to_vec(),
        hood.knots_v().to_vec(),
        hood.nu(),
        hood.nv(),
        &hood_pts,
        &hood_wts,
    )
    .unwrap();

    // 1. Verify G0, G1, G2, G3 across automotive Y = 0 centerline
    for level in [
        Continuity::G0,
        Continuity::G1,
        Continuity::G2,
        Continuity::G3,
    ] {
        let opts = SurfaceSymmetryOptions {
            continuity: level,
            edge: EdgeSide::U0,
            plane: SymmetryPlane::xz(),
            position_influence: 0.5,
            opposite_lock: Some(Continuity::G1),
            tangent_scale: None,
        };
        let res = align_surface_symmetry(&hood, &opts).unwrap();
        // Exact structure & weights preserved bitwise!
        assert_eq!(res.surface.knots_u(), hood.knots_u());
        assert_eq!(res.surface.knots_v(), hood.knots_v());
        for (h0, h1) in hood
            .control_points_hom()
            .iter()
            .zip(res.surface.control_points_hom().iter())
        {
            assert_eq!(h0.w, h1.w);
        }
        // Opposite G1-locked rows (nu-2, nu-1) bitwise preserved!
        for i in (hood.nu() - 2)..hood.nu() {
            for j in 0..hood.nv() {
                assert_eq!(res.surface.cp_hom(i, j), hood.cp_hom(i, j));
            }
        }
        // Certify independently with `measure_symmetry_seam` AND explicit `mirror_nurbs_surface`!
        let sym_rep =
            measure_symmetry_seam(&res.surface, EdgeSide::U0, DVec3::ZERO, DVec3::Y, 33).unwrap();
        assert!(
            sym_rep.satisfies(level),
            "rational hood symmetry failed {level:?}: {sym_rep:?}"
        );
        let mirrored = mirror_nurbs_surface(&res.surface, SymmetryPlane::xz()).unwrap();
        let seam = measure_parametric_seam(
            &mirrored,
            EdgeSide::U0,
            &res.surface,
            EdgeSide::U0,
            false,
            33,
        );
        assert!(
            seam.summary.satisfies(level),
            "mirrored parametric seam failed {level:?}: {:?}",
            seam.summary
        );
    }

    // 2. Oblique symmetry plane on EdgeSide::V1 at G3!
    let oblique =
        SymmetryPlane::new(DVec3::new(1.0, -2.0, 0.5), DVec3::new(1.0, 2.0, -1.0)).unwrap();
    let wu_v = [1.0, 1.15, 0.9, 1.2, 1.0];
    let wv_v = [1.0, 0.85, 1.2, 0.95, 1.1, 1.0];
    let patch_v = make_multi_span_rational_surface(
        3,
        4,
        uniform_clamped_knots(3, 2),
        uniform_clamped_knots(4, 2),
        0.0,
        4.0,
        0.0,
        3.5,
        |x, y| 0.3 * x - 0.2 * y + 0.08 * y * y - 0.02 * y * y * y,
        |i, j| wu_v[i] * wv_v[j],
    );
    let res_ob = align_surface_symmetry(
        &patch_v,
        &SurfaceSymmetryOptions {
            continuity: Continuity::G3,
            edge: EdgeSide::V1,
            plane: oblique,
            position_influence: 0.3,
            opposite_lock: Some(Continuity::G0),
            tangent_scale: None,
        },
    )
    .unwrap();
    let rep_ob = measure_symmetry_seam(
        &res_ob.surface,
        EdgeSide::V1,
        oblique.origin,
        oblique.normal,
        33,
    )
    .unwrap();
    assert!(
        rep_ob.satisfies(Continuity::G3),
        "oblique symmetry plane G3 failed: {rep_ob:?}"
    );
}

// =====================================================================================
// 5. Multi-Span Rational NURBS Fairing (`fair_nurbs_surface`, `fair_nurbs_curve`)
// =====================================================================================

#[test]
fn fair_nurbs_surface_and_curve_locks_fidelity_and_sparse_solver() {
    // 1. Multi-span rational surface with smooth weights + interior dent -> removes >99% of dent energy
    let deg = 3;
    let ku = uniform_clamped_knots(deg, 5); // nu = 8
    let kv = uniform_clamped_knots(deg, 5); // nv = 8
    let nu = 8;
    let nv = 8;
    let mut pts = Vec::with_capacity(nu * nv);
    let mut pts_clean = Vec::with_capacity(nu * nv);
    let mut wts = Vec::with_capacity(nu * nv);
    for i in 0..nu {
        let u = (i as f64) / ((nu - 1) as f64);
        for j in 0..nv {
            let v = (j as f64) / ((nv - 1) as f64);
            let z_base = 0.2 * u + 0.15 * v;
            let mut z = z_base;
            if (3..=4).contains(&i) && (3..=4).contains(&j) {
                z += if (i + j) % 2 == 0 { 1.4 } else { -1.3 };
            }
            pts.push(DVec3::new(8.0 * u, 6.0 * v, z));
            pts_clean.push(DVec3::new(8.0 * u, 6.0 * v, z_base));
            // Smooth rational weight bump
            let w = 1.0 + 0.15 * (PI * u).sin() * (PI * v).sin();
            wts.push(w);
        }
    }
    let surf = NurbsSurface::new(deg, deg, ku.clone(), kv.clone(), nu, nv, &pts, &wts).unwrap();
    let surf_clean = NurbsSurface::new(deg, deg, ku, kv, nu, nv, &pts_clean, &wts).unwrap();
    let e_clean = nurbs_thin_plate_energy(&surf_clean);

    // All edges locked G2 -> boundary drift = 0, locked layers untouched, removes all dent energy
    let opts_g2 = NurbsFairingOptions {
        lock_u0: NurbsEdgeLock::G2,
        lock_u1: NurbsEdgeLock::G2,
        lock_v0: NurbsEdgeLock::G2,
        lock_v1: NurbsEdgeLock::G2,
        fidelity_weight: 0.0,
        stretch_weight: 0.0,
    };
    let faired = fair_nurbs_surface(&surf, &opts_g2).unwrap();
    assert!(
        faired.energy_after <= e_clean + 1e-6,
        "rational fairing should reach or beat undented energy: before={}, after={}, clean={e_clean}",
        faired.energy_before,
        faired.energy_after
    );
    assert!(faired.energy_before > e_clean + 500.0);
    assert!(faired.max_boundary_drift < 1e-12);
    assert_eq!(faired.surface.knots_u(), surf.knots_u());
    assert_eq!(faired.surface.knots_v(), surf.knots_v());
    // Higher fidelity weight monotonically reduces CV displacement
    let faired_stiff = fair_nurbs_surface(
        &surf,
        &NurbsFairingOptions {
            fidelity_weight: 50.0,
            ..opts_g2
        },
    )
    .unwrap();
    assert!(faired_stiff.max_cv_displacement < faired.max_cv_displacement);
    assert!(faired_stiff.energy_after < faired_stiff.energy_before);
    assert!(faired_stiff.energy_after > faired.energy_after);

    // 2. Large grid (> 300 free CVs -> exercises sparse IC(0)-PCG solver path!)
    let big_n = 22usize; // with G1 locks (2 layers each side), free = 18*18 = 324 > 300!
    let big_k = uniform_clamped_knots(3, big_n - 3);
    let mut big_pts = Vec::with_capacity(big_n * big_n);
    for i in 0..big_n {
        let u = (big_k[i + 1] + big_k[i + 2] + big_k[i + 3]) / 3.0;
        for j in 0..big_n {
            let v = (big_k[j + 1] + big_k[j + 2] + big_k[j + 3]) / 3.0;
            let mut z = 0.3 * u * (1.0 - u) + 0.2 * v * (1.0 - v);
            if i == 10 && j == 11 {
                z += 1.5;
            }
            if i == 11 && j == 10 {
                z -= 1.2;
            }
            big_pts.push(DVec3::new(10.0 * u, 10.0 * v, z));
        }
    }
    let big_surf = NurbsSurface::new(
        3,
        3,
        big_k.clone(),
        big_k,
        big_n,
        big_n,
        &big_pts,
        &vec![1.0; big_n * big_n],
    )
    .unwrap();
    let big_res = fair_nurbs_surface(
        &big_surf,
        &NurbsFairingOptions {
            lock_u0: NurbsEdgeLock::G1,
            lock_u1: NurbsEdgeLock::G1,
            lock_v0: NurbsEdgeLock::G1,
            lock_v1: NurbsEdgeLock::G1,
            fidelity_weight: 1e-4,
            stretch_weight: 0.05,
        },
    )
    .unwrap();
    assert!(
        big_res.energy_after < big_res.energy_before * 0.2,
        "sparse PCG fairing energy drop too small: before={}, after={}",
        big_res.energy_before,
        big_res.energy_after
    );
    assert!(big_res.max_boundary_drift < 1e-12);
    assert!((nurbs_thin_plate_energy(&big_res.surface) - big_res.energy_after).abs() < 1e-9);

    // 3. Multi-span rational NURBS curve fairing (with variation term, independent locks & fidelity)
    let c_knots = uniform_clamped_knots(3, 5); // 8 CVs
    let mut c_pts = Vec::new();
    let mut c_wts = Vec::new();
    for i in 0..8 {
        let s = (i as f64) / 7.0;
        let mut y = 0.5 * s;
        if i == 4 {
            y += 1.8;
        }
        c_pts.push(DVec3::new(7.0 * s, y, 0.2 * s));
        c_wts.push(1.0 + 0.1 * (PI * s).sin());
    }
    let curve = NurbsCurve::new(3, c_knots, &c_pts, &c_wts).unwrap();
    let c_opts = NurbsCurveFairingOptions {
        start_lock: NurbsEdgeLock::G2,
        end_lock: NurbsEdgeLock::G1,
        fidelity_weight: 0.0,
        variation_weight: 0.02,
    };
    let c_res = fair_nurbs_curve(&curve, &c_opts).unwrap();
    // The locked ends and rational weights leave some bending energy in any solution, so compare
    // against the undented curve instead of a fixed fraction of the starting energy.
    let mut clean_pts = c_pts.clone();
    clean_pts[4].y -= 1.8;
    let clean_curve = NurbsCurve::new(3, uniform_clamped_knots(3, 5), &clean_pts, &c_wts).unwrap();
    let c_clean = nurbs_curve_bending_energy(&clean_curve, c_opts.variation_weight);
    assert!(
        c_res.energy_after <= c_clean + 1e-6 && c_res.energy_after < c_res.energy_before,
        "curve fairing should reach or beat undented energy: before={}, after={}, clean={c_clean}",
        c_res.energy_before,
        c_res.energy_after
    );
    assert!(
        (nurbs_curve_bending_energy(&c_res.curve, c_opts.variation_weight) - c_res.energy_after)
            .abs()
            < 1e-9
    );
    // Start G2 (0, 1, 2) and End G1 (6, 7) locked CVs preserved bitwise!
    for idx in [0usize, 1, 2, 6, 7] {
        assert_eq!(
            curve.control_points_hom()[idx],
            c_res.curve.control_points_hom()[idx]
        );
    }
    let c_stiff = fair_nurbs_curve(
        &curve,
        &NurbsCurveFairingOptions {
            fidelity_weight: 25.0,
            ..c_opts
        },
    )
    .unwrap();
    assert!(c_stiff.max_cv_displacement < c_res.max_cv_displacement);
}
