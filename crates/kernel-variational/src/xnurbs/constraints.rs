//! What an xNURBS patch goes through: points, curves, tangents and curvatures.

use kernel_geom::{NurbsSurface, ParametricSurface};
use kernel_math::DVec3;

/// Geometric constraint for the adaptive multi-span XNurbs B-spline solver.
#[derive(Debug, Clone, Copy)]
pub enum GeometricConstraint {
    /// Positional `G0` constraint: `S(u, v) = target`.
    Position {
        u: f64,
        v: f64,
        target: DVec3,
        weight: f64,
    },
    /// True geometric `G1` tangent-plane orthogonality constraint:
    /// `S_u(u, v) · normal = 0` AND `S_v(u, v) · normal = 0` (parameterization-independent!).
    TangentPlane {
        u: f64,
        v: f64,
        normal: DVec3,
        weight: f64,
    },
    /// True `G2` Second Fundamental Form curvature constraint (linear in coupled X/Y/Z CVs!):
    /// `S_uu · normal = l_uu`, `S_uv · normal = m_uv`, `S_vv · normal = n_vv`.
    Curvature {
        u: f64,
        v: f64,
        normal: DVec3,
        l_uu: f64,
        m_uv: f64,
        n_vv: f64,
        weight: f64,
    },
}

impl GeometricConstraint {
    /// Extracts synchronized `G0` Position + `G1` TangentPlane + `G2` Second Fundamental Form
    /// constraints directly from an existing `ParametricSurface` `src` at `(u_src, v_src)`
    /// to enforce Class-A `G2` continuity at `(u_dst, v_dst)` on the XNurbs surface.
    #[allow(clippy::too_many_arguments)]
    pub fn g2_from_surface<S: ParametricSurface>(
        src: &S,
        u_src: f64,
        v_src: f64,
        u_dst: f64,
        v_dst: f64,
        pos_weight: f64,
        g1_weight: f64,
        g2_weight: f64,
    ) -> [Self; 3] {
        let e = src.evaluate(u_src, v_src);
        let n = e.normal().unwrap_or(DVec3::Z);
        [
            Self::Position {
                u: u_dst,
                v: v_dst,
                target: e.point,
                weight: pos_weight,
            },
            Self::TangentPlane {
                u: u_dst,
                v: v_dst,
                normal: n,
                weight: g1_weight,
            },
            Self::Curvature {
                u: u_dst,
                v: v_dst,
                normal: n,
                l_uu: e.duu.dot(n),
                m_uv: e.duv.dot(n),
                n_vv: e.dvv.dot(n),
                weight: g2_weight,
            },
        ]
    }
}

/// Evaluates worst-case G0 residual, G1 angle error, G2 curvature error, and all constraint
/// `(u, v, score)` entries for Dörfler adaptive h-refinement marking.
pub(super) fn measure_constraints(
    surf: &NurbsSurface,
    constraints: &[GeometricConstraint],
) -> (f64, f64, f64, Vec<(f64, f64, f64)>) {
    let mut max_pos = 0.0_f64;
    let mut max_g1 = 0.0_f64;
    let mut max_g2 = 0.0_f64;
    let mut scores = Vec::with_capacity(constraints.len());

    for &con in constraints {
        match con {
            GeometricConstraint::Position { u, v, target, .. } => {
                let err = (surf.evaluate(u, v).point - target).length();
                max_pos = max_pos.max(err);
                scores.push((u, v, err));
            }
            GeometricConstraint::TangentPlane { u, v, normal, .. } => {
                let e = surf.evaluate(u, v);
                if let Some(n_surf) = e.normal() {
                    let n_ref = normal.normalize();
                    let aligned = if n_surf.dot(n_ref) < 0.0 {
                        -n_surf
                    } else {
                        n_surf
                    };
                    let deg_err = aligned
                        .cross(n_ref)
                        .length()
                        .atan2(aligned.dot(n_ref))
                        .to_degrees();
                    max_g1 = max_g1.max(deg_err);
                    scores.push((u, v, deg_err * 0.01));
                }
            }
            GeometricConstraint::Curvature {
                u,
                v,
                normal,
                l_uu,
                m_uv,
                n_vv,
                ..
            } => {
                let e = surf.evaluate(u, v);
                let n = normal.normalize();
                let err = (e.duu.dot(n) - l_uu)
                    .abs()
                    .max((e.duv.dot(n) - m_uv).abs())
                    .max((e.dvv.dot(n) - n_vv).abs());
                max_g2 = max_g2.max(err);
                scores.push((u, v, err * 0.02));
            }
        }
    }

    (max_pos, max_g1, max_g2, scores)
}
