use kernel_geom::{
    BezierSurface, CurveEnd, CurveEval, EdgeSide, GeomError, NurbsCurve, NurbsSurface,
    ParametricCurve, ParametricSurface,
};
use kernel_math::{DVec2, DVec3};

use crate::ClassAError;

/// Geometric continuity order across a curve junction or surface seam.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub enum Continuity {
    /// Positional continuity (watertight join).
    G0,
    /// Tangent continuity (collinear unit tangents / shared tangent plane).
    G1,
    /// Curvature continuity (identical normal curvature vector across seam).
    G2,
    /// Curvature-rate / torsion continuity (identical `dκ/ds` across seam).
    G3,
}

impl Continuity {
    /// Minimum Bézier degree required to satisfy this continuity at one boundary
    /// while leaving at least one unconstrained CV at the opposite boundary.
    pub const fn min_degree_one_end(self) -> usize {
        match self {
            Self::G0 => 1,
            Self::G1 => 2,
            Self::G2 => 3,
            Self::G3 => 4,
        }
    }

    /// Recommended Class-A single-span degree (Alias standard: Deg 5 for G2, Deg 7 for G3)
    /// so both opposite boundaries can be constrained cleanly.
    pub const fn recommended_class_a_degree(self) -> usize {
        match self {
            Self::G0 => 1,
            Self::G1 => 3,
            Self::G2 => 5,
            Self::G3 => 7,
        }
    }

    /// Number of boundary CV rows locked by this continuity order (`k + 1`).
    pub const fn locked_rows(self) -> usize {
        match self {
            Self::G0 => 1,
            Self::G1 => 2,
            Self::G2 => 3,
            Self::G3 => 4,
        }
    }
}

/// Computes exact curvature vector `κ` and arc-length derivative `dκ/ds` (3D G3 invariant)
/// from a `CurveEval`. If `flip_direction` is true, evaluates along reversed parameterization.
pub fn curve_invariants(eval: &CurveEval, flip_direction: bool) -> (DVec3, DVec3, DVec3) {
    let d1 = if flip_direction { -eval.d1 } else { eval.d1 };
    let d2 = eval.d2;
    let d3 = if flip_direction { -eval.d3 } else { eval.d3 };

    let v2 = d1.length_squared();
    if v2 < 1e-28 {
        return (DVec3::ZERO, DVec3::ZERO, DVec3::ZERO);
    }
    let v = v2.sqrt();
    let v3 = v2 * v;
    let v4 = v2 * v2;
    let v5 = v4 * v;
    let v7 = v5 * v2;

    let tangent = d1 / v;
    let d2_dot_d1 = d2.dot(d1);
    let kappa = d2 / v2 - (d2_dot_d1 / v4) * d1;

    let dkappa_ds = d3 / v3
        - (3.0 * d2_dot_d1 / v5) * d2
        + ((4.0 * d2_dot_d1 * d2_dot_d1 - v2 * (d3.dot(d1) + d2.length_squared())) / v7) * d1;

    (tangent, kappa, dkappa_ds)
}

/// Exact geometric continuity report at a curve-to-curve junction.
#[derive(Debug, Clone, Copy)]
pub struct CurveContinuityReport {
    pub position_gap: f64,
    pub tangent_angle_deg: f64,
    pub curvature_diff: f64,
    pub curvature_rate_diff: f64,
}

impl CurveContinuityReport {
    pub fn satisfies(&self, level: Continuity) -> bool {
        match level {
            Continuity::G0 => self.position_gap < 1e-8,
            Continuity::G1 => self.position_gap < 1e-8 && self.tangent_angle_deg < 1e-6,
            Continuity::G2 => {
                self.position_gap < 1e-8
                    && self.tangent_angle_deg < 1e-6
                    && self.curvature_diff < 1e-6
            }
            Continuity::G3 => {
                self.position_gap < 1e-8
                    && self.tangent_angle_deg < 1e-6
                    && self.curvature_diff < 1e-6
                    && self.curvature_rate_diff < 1e-5
            }
        }
    }
}

/// Numerically stable angle in degrees between two unit vectors (avoids `acos` precision loss near 0°).
#[inline]
fn unit_angle_deg(a: DVec3, b: DVec3) -> f64 {
    a.cross(b).length().atan2(a.dot(b)).to_degrees()
}

/// Measures exact G0/G1/G2/G3 continuity between `curve_a` at `end_a` and `curve_b` at `end_b`.
/// Assumes the flow goes *out* of `curve_a` at `end_a` and *into* `curve_b` at `end_b`.
pub fn measure_curve_continuity<C1: ParametricCurve, C2: ParametricCurve>(
    curve_a: &C1,
    end_a: CurveEnd,
    curve_b: &C2,
    end_b: CurveEnd,
) -> CurveContinuityReport {
    let (ta0, ta1) = curve_a.domain();
    let (tb0, tb1) = curve_b.domain();
    let ta = match end_a {
        CurveEnd::Start => ta0,
        CurveEnd::End => ta1,
    };
    let tb = match end_b {
        CurveEnd::Start => tb0,
        CurveEnd::End => tb1,
    };

    let ea = curve_a.evaluate(ta);
    let eb = curve_b.evaluate(tb);

    // Direction leaving A at end_a: forward if End, reversed if Start
    let flip_a = matches!(end_a, CurveEnd::Start);
    // Direction entering B at end_b: forward if Start, reversed if End
    let flip_b = matches!(end_b, CurveEnd::End);

    let (tan_a, kap_a, dkap_a) = curve_invariants(&ea, flip_a);
    let (tan_b, kap_b, dkap_b) = curve_invariants(&eb, flip_b);

    let position_gap = (ea.point - eb.point).length();
    let tangent_angle_deg = unit_angle_deg(tan_a, tan_b);
    let curvature_diff = (kap_a - kap_b).length();
    let curvature_rate_diff = (dkap_a - dkap_b).length();

    CurveContinuityReport {
        position_gap,
        tangent_angle_deg,
        curvature_diff,
        curvature_rate_diff,
    }
}

/// Worst-case continuity report sampled across a surface-to-surface seam.
#[derive(Debug, Clone, Copy)]
pub struct SurfaceSeamReport {
    pub samples: usize,
    pub max_position_gap: f64,
    pub max_normal_angle_deg: f64,
    pub max_cross_tangent_angle_deg: f64,
    pub max_cross_curvature_diff: f64,
    /// Worst-case directional normal-curvature mismatch across all tangent angles (full Dupin indicatrix / S_uv check).
    pub max_normal_curvature_diff: f64,
    pub max_cross_curvature_rate_diff: f64,
}

impl SurfaceSeamReport {
    /// A report over `samples` stations with nothing measured yet.
    pub fn empty(samples: usize) -> Self {
        Self {
            samples,
            max_position_gap: 0.0,
            max_normal_angle_deg: 0.0,
            max_cross_tangent_angle_deg: 0.0,
            max_cross_curvature_diff: 0.0,
            max_normal_curvature_diff: 0.0,
            max_cross_curvature_rate_diff: 0.0,
        }
    }

    /// Raises the maxima to cover one more station.
    pub fn include(&mut self, m: &BoundaryMismatch) {
        let up = |a: &mut f64, b: f64| *a = a.max(b);
        up(&mut self.max_normal_angle_deg, m.normal_angle_deg);
        up(&mut self.max_cross_tangent_angle_deg, m.cross_tangent_angle_deg);
        up(&mut self.max_cross_curvature_diff, m.cross_curvature);
        up(&mut self.max_normal_curvature_diff, m.normal_curvature);
        up(&mut self.max_cross_curvature_rate_diff, m.curvature_rate);
    }

    pub fn satisfies(&self, level: Continuity) -> bool {
        match level {
            Continuity::G0 => self.max_position_gap < 1e-8,
            Continuity::G1 => {
                self.max_position_gap < 1e-8
                    && self.max_normal_angle_deg < 1e-6
                    && self.max_cross_tangent_angle_deg < 1e-6
            }
            Continuity::G2 => {
                self.max_position_gap < 1e-8
                    && self.max_normal_angle_deg < 1e-6
                    && self.max_cross_curvature_diff < 1e-6
                    && self.max_normal_curvature_diff < 1e-5
            }
            Continuity::G3 => {
                self.max_position_gap < 1e-8
                    && self.max_normal_angle_deg < 1e-6
                    && self.max_cross_curvature_diff < 1e-6
                    && self.max_normal_curvature_diff < 1e-5
                    && self.max_cross_curvature_rate_diff < 1e-5
            }
        }
    }
}

/// Evaluates normal curvature `κ_n(dir)` of a surface along unit tangent vector `dir`
/// using the exact First & Second Fundamental Forms (relative to unit normal `n_ref`).
pub fn directional_normal_curvature(
    e: &kernel_geom::SurfaceEval,
    n_ref: DVec3,
    dir: DVec3,
) -> Option<f64> {
    let e1 = e.du.dot(e.du);
    let f1 = e.du.dot(e.dv);
    let g1 = e.dv.dot(e.dv);
    let det = e1 * g1 - f1 * f1;
    if det.abs() < 1e-22 {
        return None;
    }
    let ru = e.du.dot(dir);
    let rv = e.dv.dot(dir);
    let du_c = (g1 * ru - f1 * rv) / det;
    let dv_c = (-f1 * ru + e1 * rv) / det;
    let l = e.duu.dot(n_ref);
    let m = e.duv.dot(n_ref);
    let n2 = e.dvv.dot(n_ref);
    let num = l * du_c * du_c + 2.0 * m * du_c * dv_c + n2 * dv_c * dv_c;
    let den = e1 * du_c * du_c + 2.0 * f1 * du_c * dv_c + g1 * dv_c * dv_c;
    if den > 1e-22 { Some(num / den) } else { None }
}

/// Normal components of the first three derivatives of a path lying on the surface `t`, given the
/// path's own first and second derivatives `s1` and `s2`.
///
/// A surface that crosses the boundary of `t` with derivatives `s1, s2, s3` joins it with `G1`,
/// `G2` or `G3` continuity exactly when `n · sₖ` equals these values up to that order.
pub fn path_normal_derivs(t: &kernel_geom::SurfaceEval, n: DVec3, s1: DVec3, s2: DVec3) -> [f64; 3] {
    let (e, f, g) = (t.du.dot(t.du), t.du.dot(t.dv), t.dv.dot(t.dv));
    let det = e * g - f * f;
    let solve = |x: DVec3| -> (f64, f64) {
        let (a, b) = (x.dot(t.du), x.dot(t.dv));
        ((g * a - f * b) / det, (e * b - f * a) / det)
    };
    let second = |a: (f64, f64), b: (f64, f64)| {
        t.duu * (a.0 * b.0) + t.duv * (a.0 * b.1 + a.1 * b.0) + t.dvv * (a.1 * b.1)
    };
    let q1 = solve(s1);
    let t11 = second(q1, q1);
    let q2 = solve(s2 - t11);
    let third = t.duuu * q1.0.powi(3)
        + t.duuv * (3.0 * q1.0 * q1.0 * q1.1)
        + t.duvv * (3.0 * q1.0 * q1.1 * q1.1)
        + t.dvvv * q1.1.powi(3)
        + second(q1, q2) * 3.0;
    [0.0, n.dot(t11), n.dot(third)]
}

/// How far a surface is from joining a target at one boundary point.
#[derive(Debug, Clone, Copy, Default)]
pub struct BoundaryMismatch {
    /// Angle between the tangent planes.
    pub normal_angle_deg: f64,
    /// Angle between the crossing direction and the target's tangent plane.
    pub cross_tangent_angle_deg: f64,
    /// Normal curvature difference along the crossing direction.
    pub cross_curvature: f64,
    /// Largest normal curvature difference over all directions.
    pub normal_curvature: f64,
    /// Difference in the rate of normal curvature along the crossing direction.
    pub curvature_rate: f64,
}

/// Compares `f`, crossed in its parameter direction `w`, with the target `t` of unit normal `n` at
/// the same point. Unlike a comparison of cross-boundary derivatives, this does not depend on how
/// either surface is parameterized.
pub fn measure_boundary_mismatch(
    f: &kernel_geom::SurfaceEval,
    w: DVec2,
    t: &kernel_geom::SurfaceEval,
    n: DVec3,
) -> BoundaryMismatch {
    let line_angle = |a: DVec3, b: DVec3| a.cross(b).length().atan2(a.dot(b).abs()).to_degrees();
    let mut out = BoundaryMismatch {
        // A surface without a normal is as far from tangent as it can be.
        normal_angle_deg: f.normal().map_or(90.0, |m| line_angle(m, n)),
        ..BoundaryMismatch::default()
    };
    let w = w.normalize();
    let s1 = f.du * w.x + f.dv * w.y;
    let speed = s1.length();
    if !(speed > 1e-9 && w.length() > 0.5) {
        return out;
    }
    let s2 = f.duu * (w.x * w.x) + f.duv * (2.0 * w.x * w.y) + f.dvv * (w.y * w.y);
    let s3 = f.duuu * w.x.powi(3)
        + f.duuv * (3.0 * w.x * w.x * w.y)
        + f.duvv * (3.0 * w.x * w.y * w.y)
        + f.dvvv * w.y.powi(3);
    let want = path_normal_derivs(t, n, s1, s2);
    out.cross_tangent_angle_deg = 90.0 - line_angle(n, s1);
    out.cross_curvature = (n.dot(s2) - want[1]).abs() / speed.powi(2);
    out.curvature_rate = (n.dot(s3) - want[2]).abs() / speed.powi(3);
    out.normal_curvature = out.cross_curvature;
    let t0 = t.du.normalize();
    let t1 = n.cross(t0);
    for a in 0..4 {
        let a = f64::from(a) * std::f64::consts::FRAC_PI_4;
        let dir = t0 * a.cos() + t1 * a.sin();
        if let (Some(x), Some(y)) = (
            directional_normal_curvature(f, n, dir),
            directional_normal_curvature(t, n, dir),
        ) {
            out.normal_curvature = out.normal_curvature.max((x - y).abs());
        }
    }
    out
}

/// Per-station diagnostic sample along a surface-to-surface seam (drives 3D deviation combs & pins).
#[derive(Debug, Clone, Copy)]
pub struct SeamStationSample {
    pub s: f64,
    pub point_a: DVec3,
    pub point_b: DVec3,
    pub normal: DVec3,
    pub position_gap: f64,
    pub normal_angle_deg: f64,
    pub cross_tangent_angle_deg: f64,
    pub cross_curvature_diff: f64,
    pub normal_curvature_diff: f64,
    pub cross_curvature_rate_diff: f64,
}

/// Complete per-station continuity diagnostics report for any parametric surface-to-surface seam.
#[derive(Debug, Clone)]
pub struct DetailedSeamReport {
    pub edge_a: EdgeSide,
    pub edge_b: EdgeSide,
    pub flip_seam_dir: bool,
    pub summary: SurfaceSeamReport,
    pub stations: Vec<SeamStationSample>,
    pub worst_gap_idx: usize,
    pub worst_tangent_idx: usize,
    pub worst_curvature_idx: usize,
    pub worst_g3_idx: usize,
}

impl DetailedSeamReport {
    /// Highest geometric continuity grade achieved within CAD engineering tolerances:
    /// - G0: `gap <= 1e-3`
    /// - G1: `normal_angle <= 0.15°`
    /// - G2: `normal_curvature_diff <= 0.025`
    /// - G3: `cross_curvature_rate_diff <= 0.08`
    pub fn achieved_engineering_grade(&self) -> Option<Continuity> {
        let s = self.summary;
        if s.max_position_gap > 1e-3 {
            return None;
        }
        if s.max_normal_angle_deg > 0.15 {
            return Some(Continuity::G0);
        }
        if s.max_normal_curvature_diff > 0.025 || s.max_cross_curvature_diff > 0.05 {
            return Some(Continuity::G1);
        }
        if s.max_cross_curvature_rate_diff > 0.08 {
            return Some(Continuity::G2);
        }
        Some(Continuity::G3)
    }

    /// Returns whether this seam meets `level` under engineering CAD tolerances.
    pub fn meets_engineering_grade(&self, level: Continuity) -> bool {
        self.achieved_engineering_grade().is_some_and(|g| g >= level)
    }
}

/// Evaluates cross-boundary derivatives leaving any `ParametricSurface` across `edge` at normalized `s in [0, 1]`.
fn eval_parametric_edge_cross<S: ParametricSurface>(
    surf: &S,
    edge: EdgeSide,
    s: f64,
    outgoing: bool,
) -> (CurveEval, kernel_geom::SurfaceEval) {
    let (u0, u1) = surf.domain_u();
    let (v0, v1) = surf.domain_v();
    let sc = s.clamp(0.0, 1.0);
    let (u, v) = match edge {
        EdgeSide::U0 => (u0, v0 + sc * (v1 - v0)),
        EdgeSide::U1 => (u1, v0 + sc * (v1 - v0)),
        EdgeSide::V0 => (u0 + sc * (u1 - u0), v0),
        EdgeSide::V1 => (u0 + sc * (u1 - u0), v1),
    };
    let e = surf.evaluate(u, v);
    let (d1, d2, d3, flip) = match edge {
        EdgeSide::U1 => (e.du, e.duu, e.duuu, !outgoing),
        EdgeSide::U0 => (e.du, e.duu, e.duuu, outgoing),
        EdgeSide::V1 => (e.dv, e.dvv, e.dvvv, !outgoing),
        EdgeSide::V0 => (e.dv, e.dvv, e.dvvv, outgoing),
    };
    let ce = if flip {
        CurveEval {
            point: e.point,
            d1: -d1,
            d2,
            d3: -d3,
        }
    } else {
        CurveEval {
            point: e.point,
            d1,
            d2,
            d3,
        }
    };
    (ce, e)
}

/// Automatically detects the closest boundary edge pair `(edge_a, edge_b, flip_seam_dir, avg_gap)`
/// across all `4 × 4 × 2 = 32` boundary-pairing configurations between two parametric surfaces.
pub fn detect_closest_surface_seam<S1: ParametricSurface, S2: ParametricSurface>(
    surf_a: &S1,
    surf_b: &S2,
) -> (EdgeSide, EdgeSide, bool, f64) {
    const SIDES: [EdgeSide; 4] = [EdgeSide::U0, EdgeSide::U1, EdgeSide::V0, EdgeSide::V1];
    const PROBES: usize = 7;

    let mut pts_a = [[DVec3::ZERO; PROBES]; 4];
    let mut pts_b = [[DVec3::ZERO; PROBES]; 4];
    for (si, &edge) in SIDES.iter().enumerate() {
        for k in 0..PROBES {
            let s = k as f64 / (PROBES - 1) as f64;
            pts_a[si][k] = eval_parametric_edge_cross(surf_a, edge, s, true).0.point;
            pts_b[si][k] = eval_parametric_edge_cross(surf_b, edge, s, false).0.point;
        }
    }

    let mut best = (EdgeSide::U1, EdgeSide::U0, false, f64::INFINITY);
    for (ai, &ea) in SIDES.iter().enumerate() {
        for (bi, &eb) in SIDES.iter().enumerate() {
            for flip in [false, true] {
                let mut sum_d = 0.0;
                for (k, &pa) in pts_a[ai].iter().enumerate() {
                    let kb = if flip { PROBES - 1 - k } else { k };
                    sum_d += (pa - pts_b[bi][kb]).length();
                }
                let avg = sum_d / PROBES as f64;
                if avg < best.3 {
                    best = (ea, eb, flip, avg);
                }
            }
        }
    }
    best
}

/// Measures full per-station G0/G1/G2/G3 continuity across `samples` stations along a seam
/// between any two `ParametricSurface`s (`BezierSurface`, `NurbsSurface`, or mixed), including
/// Dupin-indicatrix directional normal curvature across tangent angles.
pub fn measure_parametric_seam<S1: ParametricSurface, S2: ParametricSurface>(
    surf_a: &S1,
    edge_a: EdgeSide,
    surf_b: &S2,
    edge_b: EdgeSide,
    flip_seam_dir: bool,
    samples: usize,
) -> DetailedSeamReport {
    let samples = samples.max(2);
    let mut max_pos = 0.0_f64;
    let mut max_norm = 0.0_f64;
    let mut max_tan = 0.0_f64;
    let mut max_kap = 0.0_f64;
    let mut max_kn = 0.0_f64;
    let mut max_dkap = 0.0_f64;

    let mut worst_gap_idx = 0usize;
    let mut worst_tangent_idx = 0usize;
    let mut worst_curvature_idx = 0usize;
    let mut worst_g3_idx = 0usize;
    let mut stations = Vec::with_capacity(samples);

    for i in 0..samples {
        let sa = (i as f64) / ((samples - 1) as f64);
        let sb = if flip_seam_dir { 1.0 - sa } else { sa };

        let (ea, sea) = eval_parametric_edge_cross(surf_a, edge_a, sa, true);
        let (eb, seb) = eval_parametric_edge_cross(surf_b, edge_b, sb, false);

        let pos_gap = (ea.point - eb.point).length();
        let mut norm_ang = 0.0_f64;
        let mut kn_diff = 0.0_f64;
        let mut n_ref = DVec3::Z;

        if let (Some(na), Some(nb)) = (sea.normal(), seb.normal()) {
            n_ref = na;
            let aligned_nb = if na.dot(nb) < 0.0 { -nb } else { nb };
            norm_ang = unit_angle_deg(na, aligned_nb);

            let ref_v = if na.x.abs() < 0.9 { DVec3::X } else { DVec3::Y };
            let t0 = ref_v.cross(na).normalize();
            let t1 = na.cross(t0);
            for k in 0..4 {
                let ang = (k as f64) * std::f64::consts::FRAC_PI_4;
                let dir = ang.cos() * t0 + ang.sin() * t1;
                if let (Some(kna), Some(knb)) = (
                    directional_normal_curvature(&sea, na, dir),
                    directional_normal_curvature(&seb, na, dir),
                ) {
                    kn_diff = kn_diff.max((kna - knb).abs());
                }
            }
        } else if let Some(na) = sea.normal() {
            n_ref = na;
        } else if let Some(nb) = seb.normal() {
            n_ref = nb;
        }

        let (ta, ka, dka) = curve_invariants(&ea, false);
        let (tb, kb, dkb) = curve_invariants(&eb, false);

        let tan_ang = unit_angle_deg(ta, tb);
        let kap_diff = (ka - kb).length();
        let dkap_diff = (dka - dkb).length();

        if pos_gap > max_pos {
            max_pos = pos_gap;
            worst_gap_idx = i;
        }
        if norm_ang > max_norm {
            max_norm = norm_ang;
            worst_tangent_idx = i;
        }
        max_tan = max_tan.max(tan_ang);
        max_kap = max_kap.max(kap_diff);
        if kn_diff > max_kn {
            max_kn = kn_diff;
            worst_curvature_idx = i;
        }
        if dkap_diff > max_dkap {
            max_dkap = dkap_diff;
            worst_g3_idx = i;
        }

        stations.push(SeamStationSample {
            s: sa,
            point_a: ea.point,
            point_b: eb.point,
            normal: n_ref,
            position_gap: pos_gap,
            normal_angle_deg: norm_ang,
            cross_tangent_angle_deg: tan_ang,
            cross_curvature_diff: kap_diff,
            normal_curvature_diff: kn_diff,
            cross_curvature_rate_diff: dkap_diff,
        });
    }

    DetailedSeamReport {
        edge_a,
        edge_b,
        flip_seam_dir,
        summary: SurfaceSeamReport {
            samples,
            max_position_gap: max_pos,
            max_normal_angle_deg: max_norm,
            max_cross_tangent_angle_deg: max_tan,
            max_cross_curvature_diff: max_kap,
            max_normal_curvature_diff: max_kn,
            max_cross_curvature_rate_diff: max_dkap,
        },
        stations,
        worst_gap_idx,
        worst_tangent_idx,
        worst_curvature_idx,
        worst_g3_idx,
    }
}

/// Measures G0/G1/G2/G3 continuity across `samples` stations along a seam between two `BezierSurface`s,
/// including full Dupin-indicatrix normal curvature across tangent angles (detecting twist `S_uv` kinks).
pub fn measure_surface_seam(
    surf_a: &BezierSurface,
    edge_a: EdgeSide,
    surf_b: &BezierSurface,
    edge_b: EdgeSide,
    flip_seam_dir: bool,
    samples: usize,
) -> SurfaceSeamReport {
    measure_parametric_seam(surf_a, edge_a, surf_b, edge_b, flip_seam_dir, samples).summary
}

fn robust_surface_normal(surf: &NurbsSurface, u: f64, v: f64) -> Option<DVec3> {
    let e = surf.evaluate(u, v);
    let n = e.du.cross(e.dv);
    let du_len = e.du.length();
    let dv_len = e.dv.length();
    if du_len > 1e-10 * dv_len
        && dv_len > 1e-10 * du_len
        && n.length() > 1e-12 * du_len * dv_len
        && n.length() > 1e-300
    {
        return Some(n.normalize());
    }
    let (u0, u1) = surf.domain_u();
    let (v0, v1) = surf.domain_v();
    if du_len <= 1e-10 * dv_len {
        let sgn = if v - v0 <= v1 - v { 1.0 } else { -1.0 };
        let nl = e.duv.cross(e.dv) * sgn;
        if nl.length() > 1e-12 * e.duv.length() * dv_len && nl.length() > 1e-300 {
            return Some(nl.normalize());
        }
    } else if dv_len <= 1e-10 * du_len {
        let sgn = if u - u0 <= u1 - u { 1.0 } else { -1.0 };
        let nl = e.du.cross(e.duv) * sgn;
        if nl.length() > 1e-12 * e.duv.length() * du_len && nl.length() > 1e-300 {
            return Some(nl.normalize());
        }
    }
    let uc = 0.5 * (u0 + u1);
    let vc = 0.5 * (v0 + v1);
    for eps in [1e-9, 1e-7, 1e-5, 1e-3] {
        if let Some(nn) = surf
            .evaluate(u + (uc - u) * eps, v + (vc - v) * eps)
            .normal()
        {
            return Some(nn);
        }
    }
    None
}

/// Measures `G0`/`G1`/`G2` continuity between `source` along `source_edge` and `target` along a
/// Curve-on-Surface `cos` (projected onto `target`), optionally restricted to parameter sub-range
/// `range = Some((t0, t1))` within `cos.domain()` and optionally reversed via `flip_cos`.
pub fn measure_cos_seam(
    source: &NurbsSurface,
    source_edge: EdgeSide,
    target: &NurbsSurface,
    cos: &NurbsCurve,
    range: Option<(f64, f64)>,
    flip_cos: bool,
    samples: usize,
) -> Result<SurfaceSeamReport, ClassAError> {
    let (c0, c1) = cos.domain();
    let c_span = (c1 - c0).abs().max(1e-300);
    let (t0, t1) = match range {
        None => (c0, c1),
        Some((a, b)) => {
            if !a.is_finite() || !b.is_finite() || b <= a {
                return Err(ClassAError::Geom(GeomError::InvalidParameter(
                    "CoS range must satisfy t0 < t1 and be finite",
                )));
            }
            let tol = 1e-9 * c_span;
            if a < c0 - tol || b > c1 + tol {
                return Err(ClassAError::Geom(GeomError::InvalidParameter(
                    "CoS range lies outside curve domain",
                )));
            }
            (a.clamp(c0, c1), b.clamp(c0, c1))
        }
    };

    let samples = samples.max(2);
    let (su0, su1) = source.domain_u();
    let (sv0, sv1) = source.domain_v();

    let mut max_pos = 0.0_f64;
    let mut max_norm = 0.0_f64;
    let mut max_tan = 0.0_f64;
    let mut max_kap = 0.0_f64;
    let mut max_kn = 0.0_f64;

    for i in 0..samples {
        let s = (i as f64) / ((samples - 1) as f64);
        let t_cos = if flip_cos {
            t1 - s * (t1 - t0)
        } else {
            t0 + s * (t1 - t0)
        };

        let (es_cross, sea) = eval_parametric_edge_cross(source, source_edge, s, false);
        let (su, sv) = match source_edge {
            EdgeSide::U0 => (su0, sv0 + s * (sv1 - sv0)),
            EdgeSide::U1 => (su1, sv0 + s * (sv1 - sv0)),
            EdgeSide::V0 => (su0 + s * (su1 - su0), sv0),
            EdgeSide::V1 => (su0 + s * (su1 - su0), sv1),
        };

        let p_cos = cos.evaluate(t_cos).point;
        let (tu, tv, p_tgt, _) = target.closest_point(p_cos);
        let seb = target.evaluate(tu, tv);

        max_pos = max_pos.max((es_cross.point - p_tgt).length());

        if let (Some(na), Some(nb)) = (
            robust_surface_normal(source, su, sv),
            robust_surface_normal(target, tu, tv),
        ) {
            let aligned_nb = if na.dot(nb) < 0.0 { -nb } else { nb };
            max_norm = max_norm.max(unit_angle_deg(na, aligned_nb));

            if es_cross.d1.length_squared() > 1e-24 {
                let ta = es_cross.d1.normalize();
                let ta_proj = ta - ta.dot(aligned_nb) * aligned_nb;
                let tan_ang = ta
                    .dot(aligned_nb)
                    .abs()
                    .atan2(ta_proj.length())
                    .to_degrees();
                max_tan = max_tan.max(tan_ang);

                if ta_proj.length_squared() > 1e-24 {
                    let dir_cross = ta_proj.normalize();
                    if let (Some(kna), Some(knb)) = (
                        directional_normal_curvature(&sea, na, dir_cross),
                        directional_normal_curvature(&seb, na, dir_cross),
                    ) {
                        max_kap = max_kap.max((kna - knb).abs());
                    }
                }
            }

            let ref_v = if na.x.abs() < 0.9 { DVec3::X } else { DVec3::Y };
            let t_b0 = ref_v.cross(na).normalize();
            let t_b1 = na.cross(t_b0);
            for k in 0..4 {
                let ang = (k as f64) * std::f64::consts::FRAC_PI_4;
                let dir = ang.cos() * t_b0 + ang.sin() * t_b1;
                if let (Some(kna), Some(knb)) = (
                    directional_normal_curvature(&sea, na, dir),
                    directional_normal_curvature(&seb, na, dir),
                ) {
                    max_kn = max_kn.max((kna - knb).abs());
                }
            }
        }
    }

    Ok(SurfaceSeamReport {
        samples,
        max_position_gap: max_pos,
        max_normal_angle_deg: max_norm,
        max_cross_tangent_angle_deg: max_tan,
        max_cross_curvature_diff: max_kap,
        max_normal_curvature_diff: max_kn,
        max_cross_curvature_rate_diff: 0.0,
    })
}

/// Measures `G0`/`G1`/`G2`/`G3` continuity of `surface` along `edge` against its exact mirror
/// reflection across the symmetry plane `(plane_origin, plane_normal)`.
pub fn measure_symmetry_seam(
    surface: &NurbsSurface,
    edge: EdgeSide,
    plane_origin: DVec3,
    plane_normal: DVec3,
    samples: usize,
) -> Result<SurfaceSeamReport, ClassAError> {
    if !(plane_origin.x.is_finite()
        && plane_origin.y.is_finite()
        && plane_origin.z.is_finite()
        && plane_normal.x.is_finite()
        && plane_normal.y.is_finite()
        && plane_normal.z.is_finite())
    {
        return Err(ClassAError::Geom(GeomError::InvalidParameter(
            "symmetry plane origin and normal must be finite",
        )));
    }
    if plane_normal.length_squared() <= 1e-24 {
        return Err(ClassAError::Geom(GeomError::InvalidParameter(
            "symmetry plane normal cannot be zero",
        )));
    }
    let n = plane_normal.normalize();
    let hom = surface.control_points_hom();
    let mut pts = Vec::with_capacity(hom.len());
    let mut wts = Vec::with_capacity(hom.len());
    for &h in hom {
        let p = h.truncate() / h.w;
        let p_mir = p - 2.0 * (p - plane_origin).dot(n) * n;
        pts.push(p_mir);
        wts.push(h.w);
    }
    let mirrored = NurbsSurface::new(
        surface.deg_u(),
        surface.deg_v(),
        surface.knots_u().to_vec(),
        surface.knots_v().to_vec(),
        surface.nu(),
        surface.nv(),
        &pts,
        &wts,
    )?;

    Ok(measure_parametric_seam(&mirrored, edge, surface, edge, false, samples).summary)
}

#[cfg(test)]
mod tests {
    use super::*;
    use kernel_geom::Axis3;

    #[test]
    fn measure_symmetry_seam_distinguishes_g0_g1_g2_and_g3() {
        // 1. Even quadratic arch z = 1 - y^2 with U0 on Y = 0 -> exact G3 symmetry!
        let mut pts_even = Vec::new();
        for i in 0..=3 {
            let u = i as f64 / 3.0;
            // Cubic Bernstein representation of (x=v, y=u, z=1 - u^2):
            // B_0=1, B_1=1, B_2=2/3, B_3=0
            let z = [1.0, 1.0, 2.0 / 3.0, 0.0][i];
            for j in 0..=1 {
                pts_even.push(DVec3::new(j as f64 * 4.0, u * 3.0, z));
            }
        }
        let even_surf = NurbsSurface::new(
            3,
            1,
            vec![0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 1.0],
            vec![0.0, 0.0, 1.0, 1.0],
            4,
            2,
            &pts_even,
            &[1.0; 8],
        )
        .unwrap();
        let rep_even =
            measure_symmetry_seam(&even_surf, EdgeSide::U0, DVec3::ZERO, DVec3::Y, 17).unwrap();
        assert!(
            rep_even.satisfies(Continuity::G3),
            "even arch should be G3 symmetric: {rep_even:?}"
        );

        // 2. Odd cubic z = u^3 has z(0)=z'(0)=z''(0)=0 but z'''(0)=6 != 0 -> G2 passes, G3 fails!
        let mut pts_odd = Vec::new();
        for i in 0..=3 {
            let u = i as f64 / 3.0;
            let z = [0.0, 0.0, 0.0, 1.0][i];
            for j in 0..=1 {
                pts_odd.push(DVec3::new(j as f64 * 4.0, u * 3.0, z));
            }
        }
        let odd_surf = NurbsSurface::new(
            3,
            1,
            vec![0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 1.0],
            vec![0.0, 0.0, 1.0, 1.0],
            4,
            2,
            &pts_odd,
            &[1.0; 8],
        )
        .unwrap();
        let rep_odd =
            measure_symmetry_seam(&odd_surf, EdgeSide::U0, DVec3::ZERO, DVec3::Y, 17).unwrap();
        assert!(rep_odd.satisfies(Continuity::G2));
        assert!(!rep_odd.satisfies(Continuity::G3));
        assert!(rep_odd.max_cross_curvature_rate_diff > 0.1);

        // 3. Tilted 45° roof z = y -> G0 passes, G1 fails with 90° crease!
        let roof = NurbsSurface::plane(
            DVec3::ZERO,
            DVec3::new(0.0, 1.0, 1.0),
            DVec3::X,
            (0.0, 2.0),
            (0.0, 3.0),
        )
        .unwrap();
        let rep_roof =
            measure_symmetry_seam(&roof, EdgeSide::U0, DVec3::ZERO, DVec3::Y, 11).unwrap();
        assert!(rep_roof.satisfies(Continuity::G0));
        assert!((rep_roof.max_normal_angle_deg - 90.0).abs() < 1e-9);
    }

    #[test]
    fn measure_cos_seam_certifies_exact_cylinder_patch_and_detects_tilt() {
        let cyl = NurbsSurface::cylinder(Axis3::world(DVec3::ZERO), 2.5, 6.0).unwrap();
        let cos_ring = cyl.extract_iso_v(0.5).unwrap();
        // Sub-patch [0.05, 0.45] × [0.5, 1.0] meets `cyl` along `cos_ring` on sub-range [0.05, 0.45] with exact G2!
        let sub = cyl.sub_patch(0.05, 0.45, 0.5, 1.0);
        let rep = measure_cos_seam(
            &sub,
            EdgeSide::V0,
            &cyl,
            &cos_ring,
            Some((0.05, 0.45)),
            false,
            21,
        )
        .unwrap();
        assert!(
            rep.satisfies(Continuity::G2),
            "sub-patch on cylinder must satisfy G2 along CoS: {rep:?}"
        );
    }
}

#[cfg(test)]
mod boundary_tests {
    use kernel_geom::Axis3;

    use super::*;

    /// A curve drawn on the target must satisfy the boundary conditions exactly, whatever its
    /// speed. Its derivatives are taken by finite differences, independently of the formula.
    #[test]
    fn path_normal_derivs_match_a_curve_on_the_target() {
        let t = NurbsSurface::torus(Axis3::world(DVec3::ZERO), 3.0, 1.0).unwrap();
        let path = |s: f64| t.evaluate(0.13 + 0.3 * s - 0.2 * s * s, 0.08 + 0.2 * s + 0.4 * s * s);
        let e = path(0.0);
        let n = e.normal().unwrap();
        let h = 2e-3;
        let p: Vec<DVec3> = (-3..=3).map(|k| path(f64::from(k) * h).point).collect();
        let s1 = ((p[4] - p[2]) * 45.0 - (p[5] - p[1]) * 9.0 + (p[6] - p[0])) / (60.0 * h);
        let s2 = ((p[4] + p[2]) * 270.0 - (p[5] + p[1]) * 27.0 + (p[6] + p[0]) * 2.0
            - p[3] * 490.0)
            / (180.0 * h * h);
        let s3 = ((p[2] - p[4]) * 13.0 + (p[5] - p[1]) * 8.0 - (p[6] - p[0])) / (8.0 * h.powi(3));
        let got = path_normal_derivs(&e, n, s1, s2);
        assert!(n.dot(s1).abs() < 1e-8);
        assert!((got[1] - n.dot(s2)).abs() < 1e-6 * n.dot(s2).abs().max(1.0));
        assert!(n.dot(s3).abs() > 1.0, "the check needs a third derivative to compare");
        assert!((got[2] - n.dot(s3)).abs() < 1e-3 * n.dot(s3).abs());
    }
}
