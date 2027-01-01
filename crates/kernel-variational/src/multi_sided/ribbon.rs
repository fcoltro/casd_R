//! The ribbons along the sides of a patch.

use kernel_class_a::Continuity;
use kernel_geom::{BezierCurve, BezierSurface, EdgeSide, ParametricCurve};
use kernel_math::DVec3;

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
            let avg_len = d1.control_points().iter().map(|v| v.length()).sum::<f64>()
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
