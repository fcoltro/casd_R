use kernel_geom::{BezierSurface, CurveEnd, CurveEval, EdgeSide, ParametricCurve, ParametricSurface};
use kernel_math::DVec3;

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
fn directional_normal_curvature(e: &kernel_geom::SurfaceEval, n_ref: DVec3, dir: DVec3) -> Option<f64> {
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
