//! Onto both surfaces at once.

use kernel_geom::ParametricSurface;
use kernel_math::{DVec3, LocalFrame, solve_spd_multi_rhs};

use crate::surfaces::intersect::IntersectionPoint;
use crate::surfaces::march::{param_in_domain, wrap_periodic};

/// Projects `(ua, va, ub, vb)` onto the exact intersection manifold `S_A(ua, va) = S_B(ub, vb)`
/// inside a translation-only `LocalFrame` via damped 4-variable Newton–Raphson,
/// handling periodic parameters seamlessly.
#[allow(clippy::too_many_arguments)]
pub(super) fn newton_project<SA: ParametricSurface, SB: ParametricSurface>(
    surf_a: &SA,
    surf_b: &SB,
    frame: LocalFrame,
    mut ua: f64,
    mut va: f64,
    mut ub: f64,
    mut vb: f64,
    tol: f64,
) -> Option<(IntersectionPoint, f64)> {
    let dua = surf_a.domain_u();
    let dva = surf_a.domain_v();
    let dub = surf_b.domain_u();
    let dvb = surf_b.domain_v();
    let pua = surf_a.is_periodic_u();
    let pva = surf_a.is_periodic_v();
    let pub_ = surf_b.is_periodic_u();
    let pvb = surf_b.is_periodic_v();

    let span_a = (dua.1 - dua.0).max(dva.1 - dva.0);
    let span_b = (dub.1 - dub.0).max(dvb.1 - dvb.0);
    let max_step_a = 0.25 * span_a;
    let max_step_b = 0.25 * span_b;

    for _ in 0..40 {
        ua = wrap_periodic(ua, dua, pua);
        va = wrap_periodic(va, dva, pva);
        ub = wrap_periodic(ub, dub, pub_);
        vb = wrap_periodic(vb, dvb, pvb);

        let ea = surf_a.evaluate(ua, va);
        let eb = surf_b.evaluate(ub, vb);
        let pa = frame.to_local(ea.point);
        let pb = frame.to_local(eb.point);
        let r = pa - pb;
        let err = r.length();
        if err < tol {
            if param_in_domain(ua, dua, pua, 1e-7)
                && param_in_domain(va, dva, pva, 1e-7)
                && param_in_domain(ub, dub, pub_, 1e-7)
                && param_in_domain(vb, dvb, pvb, 1e-7)
            {
                return Some((
                    IntersectionPoint {
                        point: frame.to_world(0.5 * (pa + pb)),
                        ua: if pua { ua } else { ua.clamp(dua.0, dua.1) },
                        va: if pva { va } else { va.clamp(dva.0, dva.1) },
                        ub: if pub_ { ub } else { ub.clamp(dub.0, dub.1) },
                        vb: if pvb { vb } else { vb.clamp(dvb.0, dvb.1) },
                    },
                    err,
                ));
            }
            return None;
        }

        // 3x4 Jacobian columns: [Au, Av, -Bu, -Bv]
        let j = [ea.du, ea.dv, -eb.du, -eb.dv];
        let mut g = [0.0; 9];
        for col in &j {
            let c = [col.x, col.y, col.z];
            for row_i in 0..3 {
                for col_j in 0..3 {
                    g[row_i * 3 + col_j] += c[row_i] * c[col_j];
                }
            }
        }
        g[0] += 1e-12;
        g[4] += 1e-12;
        g[8] += 1e-12;

        let rhs = [r.x, r.y, r.z];
        let lam = solve_spd_multi_rhs(3, 1, &g, &rhs).ok()?;
        let lam_v = DVec3::new(lam[0], lam[1], lam[2]);

        let dq0 = -j[0].dot(lam_v);
        let dq1 = -j[1].dot(lam_v);
        let dq2 = -j[2].dot(lam_v);
        let dq3 = -j[3].dot(lam_v);

        let step_a = (dq0 * dq0 + dq1 * dq1).sqrt();
        let step_b = (dq2 * dq2 + dq3 * dq3).sqrt();
        let scale = (max_step_a / step_a.max(max_step_a)).min(max_step_b / step_b.max(max_step_b));

        ua += dq0 * scale;
        va += dq1 * scale;
        ub += dq2 * scale;
        vb += dq3 * scale;

        if !param_in_domain(ua, dua, pua, 0.5 * span_a)
            || !param_in_domain(va, dva, pva, 0.5 * span_a)
            || !param_in_domain(ub, dub, pub_, 0.5 * span_b)
            || !param_in_domain(vb, dvb, pvb, 0.5 * span_b)
        {
            return None;
        }
    }

    ua = wrap_periodic(ua, dua, pua);
    va = wrap_periodic(va, dva, pva);
    ub = wrap_periodic(ub, dub, pub_);
    vb = wrap_periodic(vb, dvb, pvb);
    let ea = surf_a.evaluate(ua, va);
    let eb = surf_b.evaluate(ub, vb);
    let pa = frame.to_local(ea.point);
    let pb = frame.to_local(eb.point);
    let err = (pa - pb).length();
    if err < tol * 100.0
        && param_in_domain(ua, dua, pua, 1e-6)
        && param_in_domain(va, dva, pva, 1e-6)
        && param_in_domain(ub, dub, pub_, 1e-6)
        && param_in_domain(vb, dvb, pvb, 1e-6)
    {
        Some((
            IntersectionPoint {
                point: frame.to_world(0.5 * (pa + pb)),
                ua: if pua { ua } else { ua.clamp(dua.0, dua.1) },
                va: if pva { va } else { va.clamp(dva.0, dva.1) },
                ub: if pub_ { ub } else { ub.clamp(dub.0, dub.1) },
                vb: if pvb { vb } else { vb.clamp(dvb.0, dvb.1) },
            },
            err,
        ))
    } else {
        None
    }
}
