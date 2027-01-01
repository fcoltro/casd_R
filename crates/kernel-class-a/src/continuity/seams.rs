//! Continuity along the common edge of two surfaces.

use kernel_geom::numeric::angle_deg;
use kernel_geom::{BezierSurface, CurveEval, EdgeSide, ParametricSurface};
use kernel_math::DVec3;

use crate::continuity::boundary::{BoundaryMismatch, directional_normal_curvature};
use crate::continuity::curves::curve_invariants;
use crate::continuity::order::Continuity;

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
        up(
            &mut self.max_cross_tangent_angle_deg,
            m.cross_tangent_angle_deg,
        );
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
        self.achieved_engineering_grade()
            .is_some_and(|g| g >= level)
    }
}

/// Evaluates cross-boundary derivatives leaving any `ParametricSurface` across `edge` at normalized `s in [0, 1]`.
pub(super) fn eval_parametric_edge_cross<S: ParametricSurface>(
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
            norm_ang = angle_deg(na, aligned_nb);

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

        let tan_ang = angle_deg(ta, tb);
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
