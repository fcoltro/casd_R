//! Deflated singular/tangent point isolation and Second Fundamental Form ($\Delta II$)
//! topology classification for Surface-Surface Intersection (SSI).
//!
//! At a singular or tangent point $q^* = (u_a, v_a, u_b, v_b)$, plain Newton on $S_A - S_B = 0$
//! has a rank-deficient Jacobian. Augmenting the system with the two tangency equations
//! $\hat{n}_A \cdot B_u = 0$ and $\hat{n}_A \cdot B_v = 0$ yields a 5-equation deflated
//! Gauss–Newton system that converges quadratically to $q^*$. Once isolated, the difference of
//! Second Fundamental Forms $H = II_A - II_B$ in the common tangent plane classifies the point:
//! - $\det(H) > 0$: [`SingularKind::IsolatedTangent`] (no curve branches leave $q^*$)
//! - $\det(H) < 0$: [`SingularKind::Saddle`] with exact analytical asymptotic branch tangents $v_\pm$
//! - $\det(H) \approx 0, \operatorname{rank}(H) = 1$: [`SingularKind::TangentCurveOrHigherOrder`]
//! - $H \approx 0$: [`SingularKind::Overlap`] (locally coincident patches)

use kernel_geom::ParametricSurface;
use kernel_math::{DVec3, LocalFrame, solve_spd_multi_rhs};

use crate::surfaces::subdivide::OverlapCell;

/// Local differential-geometric classification of a singular or tangent SSI point.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum SingularKind {
    /// Elliptic contact ($\det(\Delta II) > 0$): isolated point of tangency (e.g. sphere touching plane).
    IsolatedTangent,
    /// Hyperbolic saddle crossing ($\det(\Delta II) < 0$): two branches cross with known asymptotic tangents.
    Saddle,
    /// Parabolic / cylindrical tangency or higher-order cusp (e.g. two cylinders tangent along a line).
    TangentCurveOrHigherOrder,
    /// Coincident / overlapping surface region ($\Delta II \approx 0$).
    Overlap,
}

/// An isolated singular or tangent contact point between two surfaces with differential classification.
#[derive(Debug, Clone)]
pub struct SingularPoint {
    pub point: DVec3,
    pub ua: f64,
    pub va: f64,
    pub ub: f64,
    pub vb: f64,
    /// Euclidean residual `||S_A(ua, va) - S_B(ub, vb)||`.
    pub residual: f64,
    /// Tangency residual `||n_A × n_B||`.
    pub normal_cross_norm: f64,
    pub kind: SingularKind,
    /// Analytical unit 3D branch tangents leaving the singularity (2 for `Saddle`, 1 for
    /// `TangentCurveOrHigherOrder`, 0 for `IsolatedTangent` / `Overlap`).
    pub branch_tangents: Vec<DVec3>,
}

#[inline]
fn wrap_or_clamp(x: f64, dom: (f64, f64), periodic: bool) -> f64 {
    if periodic {
        let span = dom.1 - dom.0;
        if span > 0.0 {
            dom.0 + (x - dom.0).rem_euclid(span)
        } else {
            x
        }
    } else {
        x.clamp(dom.0, dom.1)
    }
}

fn tangent_to_uv(du_vec: DVec3, dv_vec: DVec3, dir: DVec3) -> Option<(f64, f64)> {
    let e = du_vec.dot(du_vec);
    let f = du_vec.dot(dv_vec);
    let g = dv_vec.dot(dv_vec);
    let det = e * g - f * f;
    if det.abs() < 1e-22 {
        return None;
    }
    let ru = du_vec.dot(dir);
    let rv = dv_vec.dot(dir);
    Some(((g * ru - f * rv) / det, (-f * ru + e * rv) / det))
}

/// Evaluates the 5-component deflated residual `[S_A - S_B, n_A · B_u_hat, n_A · B_v_hat]`.
fn deflated_residual<SA: ParametricSurface, SB: ParametricSurface>(
    surf_a: &SA,
    surf_b: &SB,
    frame: LocalFrame,
    q: [f64; 4],
) -> Option<[f64; 5]> {
    let ea = surf_a.evaluate(q[0], q[1]);
    let eb = surf_b.evaluate(q[2], q[3]);
    let na = ea.normal()?;
    let pa = frame.to_local(ea.point);
    let pb = frame.to_local(eb.point);
    let r = pa - pb;
    let bu_len = eb.du.length().max(1e-12);
    let bv_len = eb.dv.length().max(1e-12);
    Some([
        r.x,
        r.y,
        r.z,
        na.dot(eb.du / bu_len),
        na.dot(eb.dv / bv_len),
    ])
}

/// Classifies a converged singular point using the exact difference of Second Fundamental Forms
/// $H = II_A - II_B$ projected onto an orthonormal basis `(e1, e2)` of the common tangent plane.
pub fn classify_singular_point<SA: ParametricSurface, SB: ParametricSurface>(
    surf_a: &SA,
    surf_b: &SB,
    ua: f64,
    va: f64,
    ub: f64,
    vb: f64,
) -> (SingularKind, Vec<DVec3>) {
    let ea = surf_a.evaluate(ua, va);
    let eb = surf_b.evaluate(ub, vb);
    let Some(na) = ea.normal() else {
        return (SingularKind::TangentCurveOrHigherOrder, Vec::new());
    };
    let ref_v = if na.x.abs() < 0.9 { DVec3::X } else { DVec3::Y };
    let e1 = ref_v.cross(na).normalize();
    let e2 = na.cross(e1).normalize();

    let (Some((au1, av1)), Some((au2, av2))) = (
        tangent_to_uv(ea.du, ea.dv, e1),
        tangent_to_uv(ea.du, ea.dv, e2),
    ) else {
        return (SingularKind::TangentCurveOrHigherOrder, Vec::new());
    };
    let (Some((bu1, bv1)), Some((bu2, bv2))) = (
        tangent_to_uv(eb.du, eb.dv, e1),
        tangent_to_uv(eb.du, eb.dv, e2),
    ) else {
        return (SingularKind::TangentCurveOrHigherOrder, Vec::new());
    };

    // Dot BOTH surfaces' second derivatives against the SAME unit normal `na` so there is zero
    // orientation sign ambiguity in the signed height difference Δh = 1/2 v^T (II_A - II_B) v.
    let la = ea.duu.dot(na);
    let ma = ea.duv.dot(na);
    let na2 = ea.dvv.dot(na);
    let ii_a = |u1: f64, v1: f64, u2: f64, v2: f64| {
        la * u1 * u2 + ma * (u1 * v2 + v1 * u2) + na2 * v1 * v2
    };

    let lb = eb.duu.dot(na);
    let mb = eb.duv.dot(na);
    let nb2 = eb.dvv.dot(na);
    let ii_b = |u1: f64, v1: f64, u2: f64, v2: f64| {
        lb * u1 * u2 + mb * (u1 * v2 + v1 * u2) + nb2 * v1 * v2
    };

    let h11 = ii_a(au1, av1, au1, av1) - ii_b(bu1, bv1, bu1, bv1);
    let h12 = ii_a(au1, av1, au2, av2) - ii_b(bu1, bv1, bu2, bv2);
    let h22 = ii_a(au2, av2, au2, av2) - ii_b(bu2, bv2, bu2, bv2);

    // Closed-form 2x2 symmetric eigendecomposition of H = [[h11, h12], [h12, h22]]
    let tr = h11 + h22;
    let diff = h11 - h22;
    let disc = (diff * diff + 4.0 * h12 * h12).sqrt();
    let lam1 = 0.5 * (tr + disc);
    let lam2 = 0.5 * (tr - disc);

    let u1_2d = if h12.abs() > 1e-14 {
        let vx = lam1 - h22;
        let vy = h12;
        let len = vx.hypot(vy);
        (vx / len, vy / len)
    } else if h11 >= h22 {
        (1.0, 0.0)
    } else {
        (0.0, 1.0)
    };
    let u2_2d = (-u1_2d.1, u1_2d.0);
    let u1_3d = (u1_2d.0 * e1 + u1_2d.1 * e2).normalize();
    let u2_3d = (u2_2d.0 * e1 + u2_2d.1 * e2).normalize();

    let scale = lam1.abs().max(lam2.abs());
    if scale < 1e-6 {
        return (SingularKind::Overlap, Vec::new());
    }

    let det = lam1 * lam2;
    let eps_det = 1e-8 * scale * scale;
    if det > eps_det {
        (SingularKind::IsolatedTangent, Vec::new())
    } else if det < -eps_det {
        // Hyperbolic saddle: lam1 > 0 > lam2 ==> asymptotic tangents satisfy lam1*a^2 + lam2*b^2 = 0
        let s1 = (-lam2).max(0.0).sqrt();
        let s2 = lam1.max(0.0).sqrt();
        let v_plus = (s1 * u1_3d + s2 * u2_3d).normalize();
        let v_minus = (s1 * u1_3d - s2 * u2_3d).normalize();
        (SingularKind::Saddle, vec![v_plus, v_minus])
    } else {
        // Parabolic / degenerate along the null eigenvector
        let null_dir = if lam1.abs() < lam2.abs() {
            u1_3d
        } else {
            u2_3d
        };
        (SingularKind::TangentCurveOrHigherOrder, vec![null_dir])
    }
}

/// Solves for a singular/tangent point from initial seed `(ua, va, ub, vb)` via deflated
/// 5x4 damped Gauss–Newton inside `frame`.
#[allow(clippy::too_many_arguments)]
pub fn solve_deflated_singular<SA: ParametricSurface, SB: ParametricSurface>(
    surf_a: &SA,
    surf_b: &SB,
    frame: LocalFrame,
    ua0: f64,
    va0: f64,
    ub0: f64,
    vb0: f64,
    tol: f64,
) -> Option<SingularPoint> {
    let dua = surf_a.domain_u();
    let dva = surf_a.domain_v();
    let dub = surf_b.domain_u();
    let dvb = surf_b.domain_v();
    let pua = surf_a.is_periodic_u();
    let pva = surf_a.is_periodic_v();
    let pub_ = surf_b.is_periodic_u();
    let pvb = surf_b.is_periodic_v();

    let spans = [
        (dua.1 - dua.0).max(1e-9),
        (dva.1 - dva.0).max(1e-9),
        (dub.1 - dub.0).max(1e-9),
        (dvb.1 - dvb.0).max(1e-9),
    ];

    let mut q = [ua0, va0, ub0, vb0];
    let mut lambda = 1e-10_f64;

    for _ in 0..32 {
        q[0] = wrap_or_clamp(q[0], dua, pua);
        q[1] = wrap_or_clamp(q[1], dva, pva);
        q[2] = wrap_or_clamp(q[2], dub, pub_);
        q[3] = wrap_or_clamp(q[3], dvb, pvb);

        let r = deflated_residual(surf_a, surf_b, frame, q)?;
        let pos_err = (r[0] * r[0] + r[1] * r[1] + r[2] * r[2]).sqrt();
        let tang_err = r[3].hypot(r[4]);
        if pos_err < tol && tang_err < 1e-8 {
            break;
        }

        // Central-difference 5x4 Jacobian
        let mut jac = [[0.0_f64; 4]; 5];
        for col in 0..4 {
            let h = 1e-6 * spans[col];
            let mut qp = q;
            let mut qm = q;
            qp[col] += h;
            qm[col] -= h;
            let rp = deflated_residual(surf_a, surf_b, frame, qp)?;
            let rm = deflated_residual(surf_a, surf_b, frame, qm)?;
            let inv = 0.5 / h;
            for row in 0..5 {
                jac[row][col] = (rp[row] - rm[row]) * inv;
            }
        }

        // Normal equations (J^T J + λ I) dq = -J^T r
        let mut jtj = [0.0_f64; 16];
        let mut jtr = [0.0_f64; 4];
        for i in 0..4 {
            for row in 0..5 {
                jtr[i] -= jac[row][i] * r[row];
            }
            for j in 0..4 {
                let mut s = 0.0;
                for jac_row in &jac {
                    s += jac_row[i] * jac_row[j];
                }
                jtj[i * 4 + j] = s;
            }
            jtj[i * 4 + i] += lambda;
        }

        let Ok(dq) = solve_spd_multi_rhs(4, 1, &jtj, &jtr) else {
            lambda *= 10.0;
            continue;
        };

        let cur_cost: f64 = r.iter().map(|v| v * v).sum();
        let mut scale = 1.0_f64;
        for c in 0..4 {
            let max_step = 0.2 * spans[c];
            if dq[c].abs() * scale > max_step {
                scale = max_step / dq[c].abs();
            }
        }

        let mut accepted = false;
        for _ in 0..6 {
            let mut cand = q;
            for c in 0..4 {
                cand[c] += scale * dq[c];
            }
            cand[0] = wrap_or_clamp(cand[0], dua, pua);
            cand[1] = wrap_or_clamp(cand[1], dva, pva);
            cand[2] = wrap_or_clamp(cand[2], dub, pub_);
            cand[3] = wrap_or_clamp(cand[3], dvb, pvb);
            if let Some(rc) = deflated_residual(surf_a, surf_b, frame, cand) {
                let new_cost: f64 = rc.iter().map(|v| v * v).sum();
                if new_cost < cur_cost {
                    q = cand;
                    lambda = (lambda * 0.5).max(1e-13);
                    accepted = true;
                    break;
                }
            }
            scale *= 0.5;
        }
        if !accepted {
            lambda *= 10.0;
            if lambda > 1e2 {
                break;
            }
        }
    }

    let ea = surf_a.evaluate(q[0], q[1]);
    let eb = surf_b.evaluate(q[2], q[3]);
    let residual = (ea.point - eb.point).length();
    let (Some(na), Some(nb)) = (ea.normal(), eb.normal()) else {
        return None;
    };
    let normal_cross_norm = na.cross(nb).length();
    if residual > tol * 100.0 || normal_cross_norm > 1e-4 {
        return None;
    }

    let (kind, branch_tangents) = classify_singular_point(surf_a, surf_b, q[0], q[1], q[2], q[3]);
    Some(SingularPoint {
        point: 0.5 * (ea.point + eb.point),
        ua: q[0],
        va: q[1],
        ub: q[2],
        vb: q[3],
        residual,
        normal_cross_norm,
        kind,
        branch_tangents,
    })
}

/// Isolates and deduplicates all singular/tangent points from certified `OverlapCell` candidates.
pub fn isolate_singular_points<SA: ParametricSurface, SB: ParametricSurface>(
    surf_a: &SA,
    surf_b: &SB,
    frame: LocalFrame,
    overlap_cells: &[OverlapCell],
    tol: f64,
    dedup_tol: f64,
) -> Vec<SingularPoint> {
    let mut found: Vec<SingularPoint> = Vec::new();
    for cell in overlap_cells {
        let (ua, va) = cell.cell_a.center();
        let (ub, vb) = cell.cell_b.center();
        if let Some(sp) = solve_deflated_singular(surf_a, surf_b, frame, ua, va, ub, vb, tol) {
            let dup = found
                .iter()
                .any(|prev| (prev.point - sp.point).length() < dedup_tol);
            if !dup {
                found.push(sp);
            }
        }
    }
    found
}
