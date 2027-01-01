//! Longer surfaces: straight on, along arcs, or as the surface itself would go on.

use kernel_math::{DVec3, DVec4, bspline_basis_derivs, find_knot_span};

use crate::fitting::{Collocation, gauss_01, ls_fit_locked, tensor_fit_rect};
use crate::numeric::{bezier_knots, h_from, h_proj, linspace, span_samples, uniform_knots};
use crate::surfaces::bezier::EdgeSide;
use crate::surfaces::curvature::{no_normal, robust_normal};
use crate::surfaces::nurbs::NurbsSurface;
use crate::surfaces::strips::{
    join_strip_u1, shift_u, solve_increasing, surface_from_hom, transpose,
};
use crate::traits::{GeomError, ParametricSurface};

/// Alias **Surface Extend** extrapolation mode.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum SurfaceExtendMode {
    /// Straight ruled extension along the cross-boundary derivative (exact parametric `C1` / `G1`).
    Linear,
    /// Circular arcs of constant normal curvature and exact arc length `distance` (`G2`).
    Circular,
    /// Exact analytic continuation of the boundary span polynomial/rational (`G∞` at the joint).
    Natural,
}

/// Alias **Surface Extend**: extends `surface` beyond `edge` so that the extension iso-curves have
/// (mean) arc length `distance`, and returns the single joined `NurbsSurface` (original parameters
/// are preserved; the extension occupies new parameter range beyond the edge).
///
/// - `Linear`: homogeneous first-order Taylor strip `Hʷ + λ(Hʷ_{n−1} − Hʷ_{n−2})` — straight rulings,
///   exact parametric `C1` (hence `G1`) for rational and polynomial surfaces.
/// - `Circular`: every extension iso-curve is fitted to the circular arc tangent to `S_u` with the
///   surface normal curvature `κ_n = N·S_uu / |S_u|²` and exact arc length `distance` (`G2`).
/// - `Natural`: exact analytic continuation of the boundary span (homogeneous de Casteljau
///   extrapolation), i.e. the same polynomial/rational patch continued (`G∞`).
pub fn extend_surface(
    surface: &NurbsSurface,
    edge: EdgeSide,
    distance: f64,
    mode: SurfaceExtendMode,
) -> Result<NurbsSurface, GeomError> {
    if !(distance > 0.0 && distance.is_finite()) {
        return Err(GeomError::InvalidParameter(
            "extension distance must be positive",
        ));
    }
    let work = match edge {
        EdgeSide::U1 => surface.clone(),
        EdgeSide::U0 => surface.reverse_u(),
        EdgeSide::V1 => transpose(surface)?,
        EdgeSide::V0 => transpose(surface)?.reverse_u(),
    };
    let (w0, w1) = work.domain_u();
    let ext = extend_u1(&work, distance, mode)?;
    let (e0, e1) = ext.domain_u();
    let delta = (e1 - e0) - (w1 - w0);
    match edge {
        EdgeSide::U1 => Ok(ext),
        EdgeSide::U0 => shift_u(&ext.reverse_u(), -delta),
        EdgeSide::V1 => transpose(&ext),
        EdgeSide::V0 => transpose(&shift_u(&ext.reverse_u(), -delta)?),
    }
}

fn extend_u1(
    s: &NurbsSurface,
    dist: f64,
    mode: SurfaceExtendMode,
) -> Result<NurbsSurface, GeomError> {
    let p = s.deg_u();
    let (nu, nv) = (s.nu(), s.nv());
    let ku = s.knots_u();
    let (_, u_max) = s.domain_u();
    if ku[nu..].iter().any(|&k| k != u_max) {
        return Err(GeomError::InvalidParameter(
            "surface extension requires a clamped knot vector at the extended edge",
        ));
    }
    let u_prev = ku[nu - 1];
    let span_len = u_max - u_prev;
    if !span_len.is_finite() || span_len <= 0.0 {
        return Err(GeomError::InvalidParameter(
            "degenerate last knot span at the extended edge",
        ));
    }
    let (v0, v1) = s.domain_v();
    let (deg_v, kv) = (s.deg_v(), s.knots_v());
    let stations = linspace(v0, v1, 33);
    let mean_su = stations
        .iter()
        .map(|&v| s.evaluate(u_max, v).du.length())
        .sum::<f64>()
        / stations.len() as f64;
    if !mean_su.is_finite() || mean_su <= 1e-300 {
        return Err(GeomError::InvalidParameter(
            "cannot extend across a collapsed edge (vanishing cross derivative)",
        ));
    }
    let h = s.control_points_hom();

    match mode {
        SurfaceExtendMode::Linear => {
            // Keep extension weights constant along `t` (`w_{k,j} = w_{last,j}`) so every iso-curve
            // is an exact Euclidean straight line with zero projective horizon or weight pole for
            // any `dist in (0, +inf)`, while matching `S_u(u_max, v)` exactly (C1/G1).
            let h_last: Vec<DVec4> = (0..nv).map(|j| h[(nu - 1) * nv + j]).collect();
            let h_prev: Vec<DVec4> = (0..nv).map(|j| h[(nu - 2) * nv + j]).collect();
            let p0: Vec<DVec3> = h_last.iter().map(|&q| h_proj(q)).collect();
            let w0: Vec<f64> = h_last.iter().map(|q| q.w).collect();

            let c0 = h_prev[0].w / h_last[0].w;
            let separable = h_prev
                .iter()
                .zip(h_last.iter())
                .all(|(hp, hl)| ((hp.w / hl.w) - c0).abs() <= 1e-12 * c0.abs().max(1.0));

            let d_ctrl: Vec<DVec3> = if separable {
                let fac = (p as f64 / span_len) * c0;
                (0..nv).map(|j| (p0[j] - h_proj(h_prev[j])) * fac).collect()
            } else {
                let pv = span_samples(kv, deg_v, nv, 2 * deg_v + 4);
                let bv = Collocation::new(deg_v, kv, nv, &pv, Some(&w0));
                let su_t: Vec<DVec3> = pv.iter().map(|&v| s.evaluate(u_max, v).du).collect();
                let mut locked = vec![None; nv];
                if kv[..=deg_v].iter().all(|&k| k == kv[0]) {
                    locked[0] = Some(su_t[0]);
                }
                if kv[nv..].iter().all(|&k| k == kv[nv + deg_v]) {
                    locked[nv - 1] = Some(su_t[su_t.len() - 1]);
                }
                ls_fit_locked(&bv, &su_t, &locked)?
            };

            let st_basis = Collocation::new(deg_v, kv, nv, &stations, Some(&w0));
            let mean_d = (0..stations.len())
                .map(|k| st_basis.combine(k, &d_ctrl).length())
                .sum::<f64>()
                / stations.len() as f64;
            if !mean_d.is_finite() || mean_d <= 1e-300 {
                return Err(GeomError::InvalidParameter(
                    "cannot extend across a collapsed edge (vanishing cross derivative)",
                ));
            }
            let delta = dist / mean_d;
            let mut rows: Vec<Vec<DVec4>> = (0..=p)
                .map(|k| {
                    let frac = (k as f64) / (p as f64) * delta;
                    (0..nv)
                        .map(|j| h_from(p0[j] + d_ctrl[j] * frac, w0[j]))
                        .collect()
                })
                .collect();
            rows[0] = h_last;
            join_strip_u1(s, &rows, &bezier_knots(p), delta)
        }
        SurfaceExtendMode::Natural => {
            let mult = ku.iter().filter(|&&k| k == u_prev).count();
            let mut bz = s.clone();
            for _ in mult..p {
                bz = bz.insert_knot_u(u_prev)?;
            }
            let nb = bz.nu();
            let hb = bz.control_points_hom();
            let bez: Vec<Vec<DVec4>> = (0..=p)
                .map(|r| (0..nv).map(|j| hb[(nb - 1 - p + r) * nv + j]).collect())
                .collect();
            let ext_rows = |delta: f64| -> Vec<Vec<DVec4>> {
                let tau = 1.0 + delta / span_len;
                let mut rows = vec![vec![DVec4::ZERO; nv]; p + 1];
                for j in 0..nv {
                    let mut tri: Vec<DVec4> = (0..=p).map(|r| bez[r][j]).collect();
                    rows[0][j] = tri[p];
                    for k in 1..=p {
                        for i in 0..=(p - k) {
                            tri[i] = (1.0 - tau) * tri[i] + tau * tri[i + 1];
                        }
                        rows[k][j] = tri[p - k];
                    }
                }
                rows
            };
            let arc = |delta: f64| -> Result<f64, GeomError> {
                let rows = ext_rows(delta);
                if rows
                    .iter()
                    .flatten()
                    .any(|h| !h.w.is_finite() || h.w <= 0.0)
                {
                    // Signal bracket overshoot past a rational weight pole so bisection backs off.
                    return Ok(f64::INFINITY);
                }
                let flat: Vec<DVec4> = rows.concat();
                let strip =
                    surface_from_hom(p, deg_v, bezier_knots(p), kv.to_vec(), p + 1, nv, &flat)?;
                let len = stations
                    .iter()
                    .map(|&v| gauss_01(|t| strip.evaluate(t, v).du.length()))
                    .sum::<f64>()
                    / stations.len() as f64;
                if !len.is_finite() {
                    return Ok(f64::INFINITY);
                }
                Ok(len)
            };
            let delta = solve_increasing(arc, dist, dist / mean_su, f64::INFINITY)?;
            let final_rows = ext_rows(delta);
            if final_rows
                .iter()
                .flatten()
                .any(|h| !h.w.is_finite() || h.w <= 0.0)
            {
                return Err(GeomError::InvalidParameter(
                    "natural extension produces non-positive weights; reduce distance",
                ));
            }
            join_strip_u1(s, &final_rows, &bezier_knots(p), delta)
        }
        SurfaceExtendMode::Circular => extend_u1_circular(s, dist, mean_su),
    }
}

/// Circular-arc point at arc length `s` from `e` with unit tangent `t`, unit normal `n`, curvature `k`.
fn arc_point(e: DVec3, t: DVec3, n: DVec3, k: f64, s: f64) -> DVec3 {
    let ks = k * s;
    let (a, b) = if ks.abs() < 1e-4 {
        let s2 = s * s;
        (
            s - k * k * s2 * s / 6.0,
            0.5 * k * s2 - k * k * k * s2 * s2 / 24.0,
        )
    } else {
        (ks.sin() / k, (1.0 - ks.cos()) / k)
    };
    e + t * a + n * b
}

fn extend_u1_circular(
    s: &NurbsSurface,
    dist: f64,
    mean_su: f64,
) -> Result<NurbsSurface, GeomError> {
    let mut work = s.clone();
    while work.deg_u() < 3 {
        work = work.elevate_u()?;
    }
    let p = work.deg_u();
    let (nu, nv) = (work.nu(), work.nv());
    let (_, u_max) = work.domain_u();
    let (deg_v, kv) = (work.deg_v(), work.knots_v().to_vec());
    let h = work.control_points_hom();
    let q0: Vec<DVec3> = (0..nv).map(|j| h_proj(h[(nu - 1) * nv + j])).collect();
    let wj: Vec<f64> = (0..nv).map(|j| h[(nu - 1) * nv + j].w).collect();

    let pv = span_samples(&kv, deg_v, nv, (2 * deg_v + 4).max(12));
    let bv = Collocation::new(deg_v, &kv, nv, &pv, Some(&wj));
    let c = dist / mean_su;
    struct Station {
        e: DVec3,
        t: DVec3,
        n: DVec3,
        k: f64,
        sigma: f64,
    }
    let mut st = Vec::with_capacity(pv.len());
    let mut kmax = 0.0_f64;
    for &v in &pv {
        let ev = work.evaluate(u_max, v);
        let sl = ev.du.length();
        if !sl.is_finite() || sl <= 1e-300 {
            return Err(GeomError::InvalidParameter(
                "cannot extend across a collapsed edge (vanishing cross derivative)",
            ));
        }
        let n = robust_normal(&work, u_max, v).ok_or_else(no_normal)?;
        let k = n.dot(ev.duu) / (sl * sl);
        kmax = kmax.max(k.abs());
        st.push(Station {
            e: ev.point,
            t: ev.du / sl,
            n,
            k,
            sigma: (c * sl).clamp(0.05 * dist, 1.95 * dist),
        });
    }
    let spans_t = ((kmax * dist / (std::f64::consts::PI / 6.0)).ceil() as usize).clamp(2, 32);
    let n_t = p + spans_t;
    let kt = uniform_knots(p, spans_t, 0.0, 1.0);
    let span0 = find_knot_span(n_t, p, 0.0, &kt);
    let ders = bspline_basis_derivs(span0, 0.0, p, 2, &kt);
    let (b1, b2) = (&ders[1], &ders[2]);

    // Arc parameterization s(t) = σ t + (L − σ) t²: s'(0) = σ (≈ c|S_u|, parametric C1), s(1) = L.
    let mut ctrl = vec![DVec3::ZERO; n_t * nv];
    ctrl[..nv].copy_from_slice(&q0);
    let t1: Vec<DVec3> = st.iter().map(|x| x.t * x.sigma).collect();
    let free = vec![None; nv];
    let z1 = ls_fit_locked(&bv, &t1, &free)?;
    for j in 0..nv {
        ctrl[nv + j] = (z1[j] - q0[j] * b1[0]) / b1[1];
    }
    let t2: Vec<DVec3> = st
        .iter()
        .map(|x| x.t * (2.0 * (dist - x.sigma)) + x.n * (x.sigma * x.sigma * x.k))
        .collect();
    let z2 = ls_fit_locked(&bv, &t2, &free)?;
    for j in 0..nv {
        ctrl[2 * nv + j] = (z2[j] - q0[j] * b2[0] - ctrl[nv + j] * b2[1]) / b2[2];
    }
    let pt = linspace(0.0, 1.0, (8 * n_t).max(32));
    let bt = Collocation::new(p, &kt, n_t, &pt, None);
    let mut targets = Vec::with_capacity(pt.len() * pv.len());
    for &t in &pt {
        for x in &st {
            let sarc = x.sigma * t + (dist - x.sigma) * t * t;
            targets.push(arc_point(x.e, x.t, x.n, x.k, sarc));
        }
    }
    tensor_fit_rect(&bt, &bv, &targets, &mut ctrl, (3, n_t), (0, nv))?;
    let mut rows: Vec<Vec<DVec4>> = (0..n_t)
        .map(|i| (0..nv).map(|j| h_from(ctrl[i * nv + j], wj[j])).collect())
        .collect();
    rows[0] = (0..nv).map(|j| h[(nu - 1) * nv + j]).collect();
    join_strip_u1(&work, &rows, &kt, c)
}
