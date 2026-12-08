use std::fmt;

use kernel_class_a::Continuity;
use kernel_geom::{BezierCurve, BezierSurface, EdgeSide, ParametricCurve};
use kernel_math::{DVec2, DVec3};

use crate::domain::PolygonDomain;

#[derive(Debug, Clone, PartialEq)]
pub enum MultiSidedPatchError {
    TooFewSides(usize),
    DisconnectedLoop { side: usize, gap: f64 },
}

impl fmt::Display for MultiSidedPatchError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::TooFewSides(n) => write!(f, "multi-sided patch requires at least 3 sides, got {n}"),
            Self::DisconnectedLoop { side, gap } => {
                write!(f, "boundary loop gap of {gap:.3e} between side {side} and next side")
            }
        }
    }
}

impl std::error::Error for MultiSidedPatchError {}

/// One side of a genuine multi-sided transfinite ribbon patch (Várady, Salvi & Vaitkus).
///
/// Represents boundary position `C(s)` plus optional inward 1st (`D1(s)`) and 2nd (`D2(s)`)
/// cross-boundary derivative ribbons for exact `G1` and `G2` continuity.
#[derive(Debug, Clone)]
pub struct BoundaryRibbon {
    pub position: BezierCurve,
    pub cross_d1: Option<BezierCurve>,
    pub cross_d2: Option<BezierCurve>,
    pub continuity: Continuity,
}

impl BoundaryRibbon {
    /// Creates a `G0`-only boundary ribbon from a curve.
    pub fn from_curve(curve: BezierCurve) -> Self {
        Self {
            position: curve,
            cross_d1: None,
            cross_d2: None,
            continuity: Continuity::G0,
        }
    }

    /// Creates a `G1` boundary ribbon with explicit inward cross-tangent curve.
    pub fn from_curve_g1(position: BezierCurve, cross_d1: BezierCurve) -> Self {
        Self {
            position,
            cross_d1: Some(cross_d1),
            cross_d2: None,
            continuity: Continuity::G1,
        }
    }

    /// Creates a `G2` boundary ribbon with explicit inward 1st and 2nd cross-derivative curves.
    pub fn from_curve_g2(
        position: BezierCurve,
        cross_d1: BezierCurve,
        cross_d2: BezierCurve,
    ) -> Self {
        Self {
            position,
            cross_d1: Some(cross_d1),
            cross_d2: Some(cross_d2),
            continuity: Continuity::G2,
        }
    }

    /// Extracts a `G0`, `G1`, or `G2` boundary ribbon directly from an edge of an adjacent `BezierSurface`,
    /// oriented so the cross-derivatives point *outward* from the adjacent surface (i.e., *inward* into the N-sided hole).
    pub fn from_surface_edge(
        surface: &BezierSurface,
        edge: EdgeSide,
        flip_along_edge: bool,
        continuity: Continuity,
    ) -> Self {
        // Canonicalize so the shared edge is U1 (u = 1), parameterized by v in [0, 1]
        let mut s = match edge {
            EdgeSide::U1 => surface.clone(),
            EdgeSide::U0 => surface.reversed_u(),
            EdgeSide::V1 => surface.transposed(),
            EdgeSide::V0 => surface.transposed().reversed_u(),
        };
        if flip_along_edge {
            s = s.reversed_v();
        }

        let p = s.deg_u();
        let q = s.deg_v();
        let pf = p as f64;

        let pos_pts: Vec<DVec3> = (0..=q).map(|j| s.cp(p, j)).collect();
        let position = BezierCurve::new(pos_pts).expect("valid boundary curve");

        let cross_d1 = if continuity >= Continuity::G1 {
            let d1_pts: Vec<DVec3> = (0..=q)
                .map(|j| pf * (s.cp(p, j) - s.cp(p - 1, j)))
                .collect();
            Some(BezierCurve::new(d1_pts).expect("valid d1 ribbon"))
        } else {
            None
        };

        let cross_d2 = if continuity >= Continuity::G2 && p >= 2 {
            let d2_pts: Vec<DVec3> = (0..=q)
                .map(|j| pf * (pf - 1.0) * (s.cp(p, j) - 2.0 * s.cp(p - 1, j) + s.cp(p - 2, j)))
                .collect();
            Some(BezierCurve::new(d2_pts).expect("valid d2 ribbon"))
        } else {
            None
        };

        Self {
            position,
            cross_d1,
            cross_d2,
            continuity,
        }
    }

    /// Extracts a `G0`/`G1`/`G2` boundary ribbon from an adjacent `BezierSurface` edge,
    /// normalizing the cross-tangent magnitude to `target_chord_scale` times the edge chord length
    /// so multi-sided caps remain invariant to how long the adjacent surface is.
    pub fn from_surface_edge_normalized(
        surface: &BezierSurface,
        edge: EdgeSide,
        flip_along_edge: bool,
        continuity: Continuity,
        target_chord_scale: f64,
    ) -> Self {
        let mut r = Self::from_surface_edge(surface, edge, flip_along_edge, continuity);
        let chord = (r.position.evaluate(1.0).point - r.position.evaluate(0.0).point).length();
        if let Some(d1) = &mut r.cross_d1 {
            let avg_len = d1
                .control_points()
                .iter()
                .map(|v| v.length())
                .sum::<f64>()
                / (d1.control_points().len() as f64);
            if avg_len > 1e-12 && chord > 1e-12 {
                let s = (chord * target_chord_scale) / avg_len;
                for p in d1.control_points_mut() {
                    *p = *p * s;
                }
                if let Some(d2) = &mut r.cross_d2 {
                    for p in d2.control_points_mut() {
                        *p = *p * (s * s);
                    }
                }
            }
        }
        r
    }

    /// Evaluates the Taylor-interpolated ribbon surface `R_i(s, h)` at seam parameter `s`
    /// and inward distance `h in [0, 1]`.
    #[inline]
    pub fn eval_ribbon(&self, s: f64, h: f64, fullness: f64) -> DVec3 {
        let mut p = self.position.evaluate(s).point;
        let hs = h * fullness;
        if let Some(d1) = &self.cross_d1 {
            p += hs * d1.evaluate(s).point;
        }
        if let Some(d2) = &self.cross_d2 {
            p += (0.5 * hs * hs) * d2.evaluate(s).point;
        }
        p
    }
}

/// Genuine `N`-sided transfinite ribbon patch (Várady, Salvi & Vaitkus) with:
/// - Exact `G0`/`G1`/`G2` boundary ribbon interpolation on all `N` sides (`N >= 3`)
/// - Interior sculpting control (`center_point`, `interior_strength`) weighted by a
///   boundary-vanishing bubble function `∏ h_i^3` that preserves boundary continuity identically.
#[derive(Debug, Clone)]
pub struct MultiSidedPatch {
    domain: PolygonDomain,
    ribbons: Vec<BoundaryRibbon>,
    /// Scaling factor for ribbon cross-derivatives (default `0.5`).
    pub fullness: f64,
    /// Interior control point for sculpting / variational fairing.
    pub center_point: DVec3,
    /// Blending weight of the interior bubble function (default `1.0`).
    pub interior_strength: f64,
}

impl MultiSidedPatch {
    /// Builds a genuine `N`-sided patch from a closed loop of `BoundaryRibbon`s (`N >= 3`).
    pub fn new(ribbons: Vec<BoundaryRibbon>, loop_tol: f64) -> Result<Self, MultiSidedPatchError> {
        let n = ribbons.len();
        if n < 3 {
            return Err(MultiSidedPatchError::TooFewSides(n));
        }

        // Verify closed boundary loop
        for i in 0..n {
            let next = (i + 1) % n;
            let p_end = ribbons[i].position.evaluate(1.0).point;
            let p_start = ribbons[next].position.evaluate(0.0).point;
            let gap = (p_end - p_start).length();
            if gap > loop_tol {
                return Err(MultiSidedPatchError::DisconnectedLoop { side: i, gap });
            }
        }

        let domain = PolygonDomain::new(n).expect("n >= 3");

        // Initialize center_point to centroid of boundary midpoints
        let mut centroid = DVec3::ZERO;
        for r in &ribbons {
            centroid += r.position.evaluate(0.5).point;
        }
        centroid = centroid / (n as f64);

        Ok(Self {
            domain,
            ribbons,
            fullness: 0.45,
            center_point: centroid,
            interior_strength: 1.0,
        })
    }

    #[inline]
    pub fn sides(&self) -> usize {
        self.ribbons.len()
    }

    #[inline]
    pub fn domain(&self) -> &PolygonDomain {
        &self.domain
    }

    #[inline]
    pub fn ribbons(&self) -> &[BoundaryRibbon] {
        &self.ribbons
    }

    /// Evaluates the 3D position `S(p)` for any 2D point `p` inside or on the `N`-gon domain.
    pub fn evaluate_point(&self, p: DVec2) -> DVec3 {
        let n = self.ribbons.len();
        let rp = self.domain.ribbon_params(p);

        // Check if on a vertex (two adjacent h_i == 0) or on a single edge (one h_i == 0)
        let mut zero_sides = Vec::new();
        for (i, &(_, h)) in rp.iter().enumerate() {
            if h < 1e-12 {
                zero_sides.push(i);
            }
        }
        if zero_sides.len() == 1 {
            let side = zero_sides[0];
            return self.ribbons[side].position.evaluate(rp[side].0).point;
        }
        if zero_sides.len() >= 2 {
            // Corner vertex: average of the meeting endpoints (identical within loop_tol)
            let mut acc = DVec3::ZERO;
            for &side in &zero_sides {
                acc += self.ribbons[side].position.evaluate(rp[side].0).point;
            }
            return acc / (zero_sides.len() as f64);
        }

        // Order-3 rational blending weights: W_i ∝ ∏_{j != i} h_j^3
        // Vanishes to 3rd order on all non-i boundaries -> exact G0, G1, G2 on every side!
        let mut h3 = Vec::with_capacity(n);
        let mut total_prod = 1.0;
        for &(_, h) in &rp {
            let c = h * h * h;
            h3.push(c);
            total_prod *= c;
        }

        let mut raw_w = Vec::with_capacity(n);
        let mut w_sum = 0.0;
        for &c in &h3 {
            let w = total_prod / c;
            raw_w.push(w);
            w_sum += w;
        }

        // Interior bubble weight: vanishes to 3rd order on ALL boundaries
        // Normalized so at the polygon center (h_i = 1 - 2/N), bubble has smooth O(1) influence
        let h_center = 1.0 - 2.0 / (n as f64);
        let center_prod = h_center.powi(3 * n as i32);
        let w_center = if center_prod > 1e-30 {
            self.interior_strength * (total_prod / center_prod) * (w_sum / (n as f64)) * 0.35
        } else {
            0.0
        };

        let inv_total = 1.0 / (w_sum + w_center);
        let mut pos = DVec3::ZERO;
        for i in 0..n {
            let r_val = self.ribbons[i].eval_ribbon(rp[i].0, rp[i].1, self.fullness);
            pos += (raw_w[i] * inv_total) * r_val;
        }
        pos += (w_center * inv_total) * self.center_point;
        pos
    }

    /// Evaluates position and numerical surface normal at `p` in the `N`-gon domain,
    /// safely pulling boundary stencils strictly inside the polygon's true inradius `cos(π/N)`.
    pub fn evaluate_point_normal(&self, p: DVec2) -> (DVec3, DVec3) {
        let pos = self.evaluate_point(p);
        let rp = self.domain.ribbon_params(p);
        let min_h = rp.iter().map(|&(_, h)| h).fold(1.0_f64, f64::min);
        let inradius = (std::f64::consts::PI / self.sides() as f64).cos();
        let eps = 1e-4 * inradius;

        // Pull strictly inward toward polygon center whenever close to any boundary edge
        let pc = if min_h < 5e-3 {
            DVec2::new(p.x * 0.995, p.y * 0.995)
        } else {
            p
        };
        let px_p = self.evaluate_point(DVec2::new(pc.x + eps, pc.y));
        let px_m = self.evaluate_point(DVec2::new(pc.x - eps, pc.y));
        let py_p = self.evaluate_point(DVec2::new(pc.x, pc.y + eps));
        let py_m = self.evaluate_point(DVec2::new(pc.x, pc.y - eps));
        let du = (px_p - px_m) / (2.0 * eps);
        let dv = (py_p - py_m) / (2.0 * eps);
        let n = du.cross(dv).normalize();
        (pos, if n.length_squared() > 0.5 { n } else { DVec3::Z })
    }

    /// Evaluates the decomposition `S(p) = base(p) + alpha(p) * center_point` for exact linear optimization.
    fn eval_base_and_bubble(&self, p: DVec2) -> (DVec3, f64) {
        let saved = self.center_point;
        let mut zero_patch = self.clone();
        zero_patch.center_point = DVec3::ZERO;
        let base = zero_patch.evaluate_point(p);
        zero_patch.center_point = DVec3::X;
        let alpha = (zero_patch.evaluate_point(p) - base).x;
        let _ = saved;
        (base, alpha)
    }

    /// Variationally optimizes `center_point` by minimizing exact discrete biharmonic Laplacian energy
    /// `min_{P_c} Σ_k ‖ΔS(p_k)‖²` over interior quadrature samples while leaving all boundaries untouched.
    pub fn optimize_interior(&mut self) {
        let n = self.sides();
        let inradius = (std::f64::consts::PI / n as f64).cos();
        let h = 0.08 * inradius;

        let mut samples = vec![DVec2::ZERO];
        for r_frac in [0.35, 0.65] {
            let rad = r_frac * inradius;
            for k in 0..(2 * n) {
                let ang = std::f64::consts::TAU * (k as f64) / ((2 * n) as f64);
                samples.push(DVec2::new(rad * ang.cos(), rad * ang.sin()));
            }
        }

        // Since ΔS(p) = Δbase(p) + Δalpha(p) * P_c, minimizing Σ ‖ΔS‖² has exact closed-form optimum:
        // P_c = - (Σ Δalpha * Δbase) / (Σ Δalpha²)
        let mut num = DVec3::ZERO;
        let mut den = 0.0_f64;
        for p in samples {
            let (b0, a0) = self.eval_base_and_bubble(p);
            let (bxp, axp) = self.eval_base_and_bubble(DVec2::new(p.x + h, p.y));
            let (bxm, axm) = self.eval_base_and_bubble(DVec2::new(p.x - h, p.y));
            let (byp, ayp) = self.eval_base_and_bubble(DVec2::new(p.x, p.y + h));
            let (bym, aym) = self.eval_base_and_bubble(DVec2::new(p.x, p.y - h));

            let lap_b = (bxp + bxm + byp + bym - 4.0 * b0) / (h * h);
            let lap_a = (axp + axm + ayp + aym - 4.0 * a0) / (h * h);
            num -= lap_a * lap_b;
            den += lap_a * lap_a;
        }
        if den > 1e-18 {
            self.center_point = num / den;
        }
    }

    /// Switches boundary continuity order across all `N` ribbons (`G0`, `G1`, or `G2`),
    /// synthesizing smooth inward cross-tangent / cross-curvature ribbons when upgrading from G0/G1.
    pub fn set_continuity_order(&mut self, level: Continuity) {
        let clamped = match level {
            Continuity::G0 => Continuity::G0,
            Continuity::G1 => Continuity::G1,
            Continuity::G2 | Continuity::G3 => Continuity::G2,
        };
        let center = self.center_point;
        for r in &mut self.ribbons {
            r.continuity = clamped;
            if clamped >= Continuity::G1 && r.cross_d1.is_none() {
                let cps = r.position.control_points();
                let d1_pts: Vec<DVec3> = cps.iter().map(|&p| (center - p) * 0.65).collect();
                if let Ok(c) = BezierCurve::new(d1_pts) {
                    r.cross_d1 = Some(c);
                }
            }
            if clamped >= Continuity::G2 && r.cross_d2.is_none() {
                let d2_pts = if let Some(d1) = &r.cross_d1 {
                    d1.control_points().iter().map(|&v| -v * 0.25).collect()
                } else {
                    vec![DVec3::ZERO; 2]
                };
                if let Ok(c) = BezierCurve::new(d2_pts) {
                    r.cross_d2 = Some(c);
                }
            }
        }
    }

    /// Scales inward cross-boundary tangent ribbons globally (`side_idx == None`) or on a single
    /// edge (`Some(i)`), maintaining quadratic `s²` scaling on `cross_d2` for consistent G2 flow.
    pub fn scale_ribbon_tangents(&mut self, side_idx: Option<usize>, factor: f64) {
        let s = factor.clamp(0.15, 3.0);
        for (idx, r) in self.ribbons.iter_mut().enumerate() {
            if let Some(target) = side_idx
                && idx != target
            {
                continue;
            }
            if let Some(d1) = &mut r.cross_d1 {
                for p in d1.control_points_mut() {
                    *p = *p * s;
                }
            }
            if let Some(d2) = &mut r.cross_d2 {
                for p in d2.control_points_mut() {
                    *p = *p * (s * s);
                }
            }
        }
    }

    /// Reports `(sides, max_corner_gap, g1_or_higher_count, g2_count)` across the closed N-gon loop.
    pub fn boundary_loop_report(&self) -> (usize, f64, usize, usize) {
        let n = self.ribbons.len();
        let mut max_gap = 0.0_f64;
        let mut g1_cnt = 0usize;
        let mut g2_cnt = 0usize;
        for i in 0..n {
            let p_end = self.ribbons[i].position.evaluate(1.0).point;
            let p_next = self.ribbons[(i + 1) % n].position.evaluate(0.0).point;
            max_gap = max_gap.max((p_end - p_next).length());
            if self.ribbons[i].continuity >= Continuity::G1 && self.ribbons[i].cross_d1.is_some() {
                g1_cnt += 1;
            }
            if self.ribbons[i].continuity >= Continuity::G2 && self.ribbons[i].cross_d2.is_some() {
                g2_cnt += 1;
            }
        }
        (n, max_gap, g1_cnt, g2_cnt)
    }
}

#[cfg(test)]
mod tests {
    use std::f64::consts::TAU;

    use super::*;

    fn make_pentagonal_hole() -> MultiSidedPatch {
        let n = 5;
        let radius = 4.0;
        let mut ribbons = Vec::new();
        for i in 0..n {
            let a0 = TAU * ((i + n - 1) % n) as f64 / n as f64;
            let a1 = TAU * (i as f64) / n as f64;
            let p0 = DVec3::new(radius * a0.cos(), radius * a0.sin(), 0.2 * (2.0 * a0).sin());
            let p3 = DVec3::new(radius * a1.cos(), radius * a1.sin(), 0.2 * (2.0 * a1).sin());
            let mid = (p0 + p3) * 0.5 + DVec3::new(0.0, 0.0, 0.3);
            let p1 = p0 * 0.67 + mid * 0.33;
            let p2 = p3 * 0.67 + mid * 0.33;
            let pos = BezierCurve::new(vec![p0, p1, p2, p3]).unwrap();

            // Inward cross-tangent pointing slightly upward toward the dome apex
            let d1_0 = -p0.normalize() * 2.0 + DVec3::new(0.0, 0.0, 1.2);
            let d1_1 = -p3.normalize() * 2.0 + DVec3::new(0.0, 0.0, 1.2);
            let d1 = BezierCurve::new(vec![d1_0, d1_1]).unwrap();
            ribbons.push(BoundaryRibbon::from_curve_g1(pos, d1));
        }
        let mut patch = MultiSidedPatch::new(ribbons, 1e-9).unwrap();
        patch.optimize_interior();
        patch
    }

    #[test]
    fn pentagonal_patch_interpolates_all_five_boundaries_exactly() {
        let patch = make_pentagonal_hole();
        for side in 0..5 {
            for k in 0..=10 {
                let s = k as f64 / 10.0;
                let dom_pt = patch.domain().edge_point(side, s);
                let got = patch.evaluate_point(dom_pt);
                let expected = patch.ribbons()[side].position.evaluate(s).point;
                assert!(
                    (got - expected).length() < 1e-11,
                    "Side {side} s={s}: gap = {}",
                    (got - expected).length()
                );
            }
        }
    }

    #[test]
    fn multisided_live_continuity_upgrade_and_tangent_scaling_preserve_boundaries() {
        let mut patch = make_pentagonal_hole();
        patch.set_continuity_order(Continuity::G2);
        let (sides, gap, g1_cnt, g2_cnt) = patch.boundary_loop_report();
        assert_eq!(sides, 5);
        assert!(gap < 1e-10);
        assert_eq!(g1_cnt, 5);
        assert_eq!(g2_cnt, 5);

        let mid_before = patch.evaluate_point(DVec2::new(0.25, 0.15));
        patch.scale_ribbon_tangents(None, 1.35);
        let mid_after = patch.evaluate_point(DVec2::new(0.25, 0.15));
        assert!((mid_before - mid_after).length() > 1e-4, "Ribbon scaling must sculpt interior");

        // Boundaries stay strictly interpolated after scaling & switching to G0
        patch.set_continuity_order(Continuity::G0);
        let (_, _, g1_after, g2_after) = patch.boundary_loop_report();
        assert_eq!(g1_after, 0);
        assert_eq!(g2_after, 0);
        for side in 0..5 {
            let got = patch.evaluate_point(patch.domain().edge_point(side, 0.5));
            let expected = patch.ribbons()[side].position.evaluate(0.5).point;
            assert!((got - expected).length() < 1e-10);
        }
    }
}
