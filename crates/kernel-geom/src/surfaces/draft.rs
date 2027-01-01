//! Surfaces that leave a curve or an edge at an angle: drafts and flanges.

use kernel_math::DVec3;

use crate::curves::nurbs::NurbsCurve;
use crate::fitting::{Collocation, ls_fit_locked};
use crate::numeric::{bezier_knots, h_proj};
use crate::surfaces::bezier::EdgeSide;
use crate::surfaces::curvature::{no_normal, robust_normal};
use crate::surfaces::nurbs::NurbsSurface;
use crate::surfaces::square::iso_of_edge;
use crate::traits::{CurveEval, GeomError, ParametricCurve, ParametricSurface};

/// Base entity of an Alias **Flange**.
#[derive(Debug, Clone, Copy)]
pub enum FlangeEdge<'a> {
    /// A boundary of the base surface.
    Boundary(EdgeSide),
    /// A 3D curve lying on the base surface.
    CurveOnSurface(&'a NurbsCurve),
}

/// Builds the ruled (`crown == 0`, degree 1 across) or crowned (degree 2 across) strip
/// `S(t, s)` whose `s = 0` row is *exactly* `curve`, whose `s = 1` row follows `C(t) + L·D(t)`,
/// and whose mid-station bulges by `crown · N(t)`. The offset rows share the curve's (knot-refined)
/// rational basis and are fitted by corner-locked least squares until the certified station
/// deviation drops below `1e-9 · max(1, L, |crown|)`.
fn direction_field_strip<F>(
    curve: &NurbsCurve,
    length: f64,
    crown: f64,
    field: F,
) -> Result<NurbsSurface, GeomError>
where
    F: Fn(f64, &CurveEval) -> Result<(DVec3, DVec3), GeomError>,
{
    if !(length > 0.0 && length.is_finite()) || !crown.is_finite() {
        return Err(GeomError::InvalidParameter(
            "length must be positive and crown finite",
        ));
    }
    let tol = 1e-9 * length.max(crown.abs()).max(1.0);
    let crowned = crown != 0.0;
    let mut base = curve.clone();
    let mut best: Option<(NurbsCurve, Vec<DVec3>, Vec<DVec3>, f64)> = None;
    for _level in 0..7 {
        let p = base.degree();
        let knots = base.knots().to_vec();
        let hom = base.control_points_hom().to_vec();
        let n = hom.len();
        let w: Vec<f64> = hom.iter().map(|h| h.w).collect();
        let (d0, d1) = base.domain();
        let spans: Vec<(f64, f64)> = knots[p..=n]
            .windows(2)
            .filter(|s| s[1] > s[0])
            .map(|s| (s[0], s[1]))
            .collect();
        let per = 2 * p + 4;
        let mut params = Vec::with_capacity(spans.len() * per + 1);
        for &(a, b) in &spans {
            for k in 0..per {
                params.push(a + (b - a) * (k as f64) / (per as f64));
            }
        }
        params.push(d1);
        let checks: Vec<f64> = params.windows(2).map(|s| 0.5 * (s[0] + s[1])).collect();

        let targets_at = |t: f64| -> Result<(DVec3, DVec3), GeomError> {
            let e = base.evaluate(t);
            let (dir, nrm) = field(t, &e)?;
            Ok((
                e.point + dir * length,
                e.point + dir * (0.5 * length) + nrm * (2.0 * crown),
            ))
        };
        let mut far_t = Vec::with_capacity(params.len());
        let mut mid_t = Vec::with_capacity(params.len());
        for &t in &params {
            let (f, m) = targets_at(t)?;
            far_t.push(f);
            mid_t.push(m);
        }
        let basis = Collocation::new(p, &knots, n, &params, Some(&w));
        let clamped_start = knots[..=p].iter().all(|&k| k == knots[0]);
        let clamped_end = knots[n..].iter().all(|&k| k == knots[n + p]);
        let lock_for = |tg: &[DVec3]| -> Vec<Option<DVec3>> {
            let mut l = vec![None; n];
            if clamped_start {
                l[0] = Some(tg[0]);
            }
            if clamped_end {
                l[n - 1] = Some(tg[tg.len() - 1]);
            }
            l
        };
        let far = ls_fit_locked(&basis, &far_t, &lock_for(&far_t))?;
        let mid = if crowned {
            ls_fit_locked(&basis, &mid_t, &lock_for(&mid_t))?
        } else {
            Vec::new()
        };
        let check_basis = Collocation::new(p, &knots, n, &checks, Some(&w));
        let mut dev = 0.0_f64;
        for (k, &t) in checks.iter().enumerate() {
            let (f, m) = targets_at(t)?;
            dev = dev.max((check_basis.combine(k, &far) - f).length());
            if crowned {
                dev = dev.max((check_basis.combine(k, &mid) - m).length());
            }
        }
        let _ = d0;
        let better = best.as_ref().is_none_or(|b| dev < b.3);
        if better {
            best = Some((base.clone(), far, mid, dev));
        }
        if dev <= tol || n > 2048 {
            break;
        }
        let mids: Vec<f64> = spans.iter().map(|&(a, b)| 0.5 * (a + b)).collect();
        base = base.refine_knots(&mids)?;
    }
    let (base, far, mid, _) = best.ok_or(GeomError::InvalidParameter("strip fit failed"))?;
    let p = base.degree();
    let hom = base.control_points_hom();
    let n = hom.len();
    let nv = if crowned { 3 } else { 2 };
    let mut pts = Vec::with_capacity(n * nv);
    let mut wts = Vec::with_capacity(n * nv);
    for (i, &h) in hom.iter().enumerate() {
        pts.push(h_proj(h));
        if crowned {
            pts.push(mid[i]);
        }
        pts.push(far[i]);
        wts.extend(std::iter::repeat_n(h.w, nv));
    }
    NurbsSurface::new(
        p,
        nv - 1,
        base.knots().to_vec(),
        bezier_knots(nv - 1),
        n,
        nv,
        &pts,
        &wts,
    )
}

/// Alias **Draft**: sweeps `curve` (parameter `u`) along rulings `D(u)` (parameter `v ∈ [0, 1]`) of
/// length `length`, where every ruling is perpendicular to the curve tangent `T` and the surface
/// tangent plane `span(T, D)` makes *exactly* `draft_angle` (radians, `|θ| < π/2`) with
/// `pull_direction` (positive angles tilt toward `T × ẑ⊥`). `crown` adds a quadratic mid-span bulge
/// along the surface normal. The `v = 0` edge is the exact input curve (including rational weights).
pub fn draft_surface(
    curve: &NurbsCurve,
    pull_direction: DVec3,
    draft_angle: f64,
    length: f64,
    crown: f64,
) -> Result<NurbsSurface, GeomError> {
    let plen = pull_direction.length();
    if !plen.is_finite() || plen <= 1e-300 {
        return Err(GeomError::InvalidParameter("pull_direction cannot be zero"));
    }
    if !(draft_angle.is_finite() && draft_angle.abs() < std::f64::consts::FRAC_PI_2) {
        return Err(GeomError::InvalidParameter(
            "draft_angle must satisfy |angle| < pi/2",
        ));
    }
    let z = pull_direction.normalize();
    let sin_t = draft_angle.sin();
    direction_field_strip(curve, length, crown, |_, e| {
        let sp = e.d1.length();
        if !sp.is_finite() || sp <= 1e-300 {
            return Err(GeomError::InvalidParameter(
                "draft curve has a vanishing tangent",
            ));
        }
        let t = e.d1 / sp;
        let zp = z - t * z.dot(t);
        let zl = zp.length();
        if zl < 1e-9 {
            return Err(GeomError::InvalidParameter(
                "draft curve tangent is parallel to the pull direction",
            ));
        }
        let zh = zp / zl;
        let m = t.cross(zh);
        let sb = sin_t / zl;
        if sb.abs() > 1.0 {
            return Err(GeomError::InvalidParameter(
                "draft angle unreachable for this curve / pull configuration",
            ));
        }
        let cb = (1.0 - sb * sb).sqrt();
        let d = zh * cb + m * sb;
        Ok((d, t.cross(d).normalize()))
    })
}

fn flange_dir(
    nb: DVec3,
    d1: DVec3,
    outward: Option<DVec3>,
    ca: f64,
    sa: f64,
) -> Result<(DVec3, DVec3), GeomError> {
    let sp = d1.length();
    if !sp.is_finite() || sp <= 1e-300 {
        return Err(GeomError::InvalidParameter(
            "flange base curve has a vanishing tangent",
        ));
    }
    let t = d1 / sp;
    let x = nb.cross(t);
    let xlen = x.length();
    if !xlen.is_finite() || xlen <= 1e-12 {
        return Err(GeomError::InvalidParameter(
            "flange base curve is parallel to the surface normal",
        ));
    }
    let mut x = x.normalize();
    if let Some(o) = outward
        && x.dot(o) < 0.0
    {
        x = -x;
    }
    let d = x * ca + nb * sa;
    Ok((d, t.cross(d).normalize()))
}

/// Alias **Flange**: ruled (optionally crowned) surface of `length` leaving `base` along a boundary
/// edge or a curve-on-surface. The ruling `D = cos(angle)·X + sin(angle)·N_b` is perpendicular to
/// the base curve, where `N_b` is the base unit normal (`S_u × S_v`) and `X` the in-surface
/// direction perpendicular to the curve (pointing *out of* the surface for `Boundary`, and
/// `N_b × T` for `CurveOnSurface`). `angle = 0` continues the base tangent plane, `±π/2` is
/// perpendicular (flip side by sign). The `v = 0` edge is the exact base iso-curve / input curve.
pub fn flange_surface(
    base: &NurbsSurface,
    along: FlangeEdge<'_>,
    angle: f64,
    length: f64,
    crown: f64,
) -> Result<NurbsSurface, GeomError> {
    if !(angle.is_finite() && angle.abs() <= std::f64::consts::PI) {
        return Err(GeomError::InvalidParameter(
            "flange angle must lie in [-pi, pi]",
        ));
    }
    let (ca, sa) = (angle.cos(), angle.sin());
    match along {
        FlangeEdge::Boundary(edge) => {
            let (u0, u1) = base.domain_u();
            let (v0, v1) = base.domain_v();
            let curve = iso_of_edge(base, edge)?;
            direction_field_strip(&curve, length, crown, |t, e| {
                let (u, v) = match edge {
                    EdgeSide::U0 => (u0, t),
                    EdgeSide::U1 => (u1, t),
                    EdgeSide::V0 => (t, v0),
                    EdgeSide::V1 => (t, v1),
                };
                let se = base.evaluate(u, v);
                let nb = robust_normal(base, u, v).ok_or_else(no_normal)?;
                let outward = match edge {
                    EdgeSide::U0 => -se.du,
                    EdgeSide::U1 => se.du,
                    EdgeSide::V0 => -se.dv,
                    EdgeSide::V1 => se.dv,
                };
                flange_dir(nb, e.d1, Some(outward), ca, sa)
            })
        }
        FlangeEdge::CurveOnSurface(c) => direction_field_strip(c, length, crown, |_, e| {
            let (u, v, _, _) = base.closest_point(e.point);
            let nb = robust_normal(base, u, v).ok_or_else(no_normal)?;
            flange_dir(nb, e.d1, None, ca, sa)
        }),
    }
}
