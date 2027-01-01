//! Surfaces at a distance.

use kernel_math::{DVec3, DVec4, MAX_BEZIER_DEGREE};

use crate::fitting::{SurfaceExplicitControl, fit_surface_sampler, fit_surface_sampler_knots};
use crate::numeric::{linspace, span_count};
use crate::surfaces::curvature::{min_principal_radius, no_normal, robust_normal};
use crate::surfaces::nurbs::NurbsSurface;
use crate::surfaces::strips::surface_from_hom;
use crate::traits::{GeomError, ParametricSurface};

/// Output of Alias **Surface Offset** (`offset_surface_nurbs`).
#[derive(Debug, Clone)]
pub struct OffsetSurfaceResult {
    pub surface: NurbsSurface,
    /// Worst parametric deviation from the exact offset `S(u, v) + d · N(u, v)`.
    pub max_deviation: f64,
    /// Minimum principal radius of curvature of the input surface (`∞` for a plane).
    pub min_radius_of_curvature: f64,
    /// Conservative validity flag: `|d| >= min_radius_of_curvature` (offset may cusp/self-intersect).
    pub has_self_intersection_risk: bool,
}

/// Builds a clamped knot vector of degree `target_deg` over `orig_knots`'s domain by subdividing
/// each non-degenerate original span `subdiv` times and preserving reduced (`C¹`) continuity at
/// interior breakpoints whose original multiplicity exceeded 1 (e.g., rational circle/sphere seams).
fn offset_knots(
    orig_knots: &[f64],
    orig_deg: usize,
    orig_n: usize,
    target_deg: usize,
    subdiv: usize,
) -> Vec<f64> {
    let subdiv = subdiv.max(1);
    let d0 = orig_knots[orig_deg];
    let d1 = orig_knots[orig_n];
    let tol = 1e-12 * (d1 - d0).abs().max(1e-300);

    let mut breaks: Vec<(f64, usize)> = Vec::new();
    for &k in &orig_knots[orig_deg..=orig_n] {
        if k <= d0 + tol || k >= d1 - tol {
            continue;
        }
        if let Some(last) = breaks.last_mut()
            && (last.0 - k).abs() <= tol
        {
            last.1 += 1;
        } else {
            breaks.push((k, 1));
        }
    }

    let mut out = vec![d0; target_deg + 1];
    let mut prev = d0;
    for &(bk, orig_mult) in &breaks {
        for r in 1..subdiv {
            out.push(prev + (bk - prev) * (r as f64) / (subdiv as f64));
        }
        let mult = if orig_mult >= 2 || orig_deg.saturating_sub(orig_mult) <= 1 {
            target_deg.saturating_sub(1).max(1)
        } else {
            1
        };
        out.extend(std::iter::repeat_n(bk, mult));
        prev = bk;
    }
    for r in 1..subdiv {
        out.push(prev + (d1 - prev) * (r as f64) / (subdiv as f64));
    }
    out.extend(std::iter::repeat_n(d1, target_deg + 1));
    out
}

/// Alias **Surface Offset**: fits a NURBS approximation of the offset `S(u, v) + d·N(u, v)`.
///
/// - Planar inputs are offset *exactly* by translating the (rational) control net.
/// - With `explicit = Some(control)` the offset is fitted at that Explicit Control.
/// - Otherwise degrees `(max(p, 3), max(q, 3))` are used, reduced-continuity (`C¹`) interior
///   breakpoints of `surface` are preserved, and spans are refined selectively per direction (up to
///   64 spans per direction) until the certified deviation is `<= tol`.
///
/// Validity: `R_min` is the minimum principal radius of curvature of the input (First & Second
/// Fundamental Forms); `has_self_intersection_risk = |d| >= R_min`.
pub fn offset_surface_nurbs(
    surface: &NurbsSurface,
    distance: f64,
    tol: f64,
    explicit: Option<SurfaceExplicitControl>,
) -> Result<OffsetSurfaceResult, GeomError> {
    if !distance.is_finite() {
        return Err(GeomError::InvalidParameter(
            "offset distance must be finite",
        ));
    }
    if explicit.is_none() && !(tol > 0.0 && tol.is_finite()) {
        return Err(GeomError::InvalidParameter(
            "offset tolerance must be positive",
        ));
    }
    if let Some(c) = explicit {
        c.validate()?;
    }
    let samples = (8 * surface.nu().max(surface.nv())).clamp(33, 129);
    let r_min = min_principal_radius(surface, samples);
    let risk = distance.abs() >= r_min;
    let du = surface.domain_u();
    let dv = surface.domain_v();
    let exact = |u: f64, v: f64| -> Result<DVec3, GeomError> {
        let p = surface.evaluate(u, v).point;
        let n = robust_normal(surface, u, v).ok_or_else(no_normal)?;
        Ok(p + n * distance)
    };
    let measure_directional =
        |cand: &NurbsSurface, mu: usize, mv: usize| -> Result<(f64, f64, f64), GeomError> {
            let us = linspace(du.0, du.1, mu);
            let vs = linspace(dv.0, dv.1, mv);
            let mut errs = Vec::with_capacity(mu * mv);
            let mut dev = 0.0_f64;
            for &u in &us {
                for &v in &vs {
                    let e = cand.evaluate(u, v).point - exact(u, v)?;
                    dev = dev.max(e.length());
                    errs.push(e);
                }
            }
            let mut err_u = 0.0_f64;
            for iv in 0..mv {
                let mut mean = DVec3::ZERO;
                for iu in 0..mu {
                    mean += errs[iu * mv + iv];
                }
                mean = mean / (mu as f64);
                for iu in 0..mu {
                    err_u = err_u.max((errs[iu * mv + iv] - mean).length());
                }
            }
            let mut err_v = 0.0_f64;
            for iu in 0..mu {
                let mut mean = DVec3::ZERO;
                for iv in 0..mv {
                    mean += errs[iu * mv + iv];
                }
                mean = mean / (mv as f64);
                for iv in 0..mv {
                    err_v = err_v.max((errs[iu * mv + iv] - mean).length());
                }
            }
            Ok((dev, err_u, err_v))
        };

    // Exact planar path.
    let grid = linspace(0.0, 1.0, 17);
    let n0 = robust_normal(surface, du.0, dv.0).ok_or_else(no_normal)?;
    let mut planar = true;
    'outer: for &a in &grid {
        for &b in &grid {
            let n = robust_normal(surface, du.0 + a * (du.1 - du.0), dv.0 + b * (dv.1 - dv.0))
                .ok_or_else(no_normal)?;
            if (n - n0).length() > 1e-13 {
                planar = false;
                break 'outer;
            }
        }
    }
    if planar && explicit.is_none() {
        let hom: Vec<DVec4> = surface
            .control_points_hom()
            .iter()
            .map(|&h| h + h.w * DVec4::new(n0.x * distance, n0.y * distance, n0.z * distance, 0.0))
            .collect();
        let off = surface_from_hom(
            surface.deg_u(),
            surface.deg_v(),
            surface.knots_u().to_vec(),
            surface.knots_v().to_vec(),
            surface.nu(),
            surface.nv(),
            &hom,
        )?;
        let (dev, _, _) = measure_directional(&off, 33, 33)?;
        return Ok(OffsetSurfaceResult {
            surface: off,
            max_deviation: dev,
            min_radius_of_curvature: r_min,
            has_self_intersection_risk: risk,
        });
    }

    let check = |cand: &NurbsSurface| {
        (
            (2 * cand.nu() + 1).clamp(33, 129),
            (2 * cand.nv() + 1).clamp(33, 129),
        )
    };
    if let Some(c) = explicit {
        let off = fit_surface_sampler(exact, du, dv, c)?;
        let (mu, mv) = check(&off);
        let (dev, _, _) = measure_directional(&off, mu, mv)?;
        return Ok(OffsetSurfaceResult {
            surface: off,
            max_deviation: dev,
            min_radius_of_curvature: r_min,
            has_self_intersection_risk: risk,
        });
    }
    const MAX_ADAPTIVE_SPANS: usize = 64;
    let deg_u = surface.deg_u().clamp(3, MAX_BEZIER_DEGREE);
    let deg_v = surface.deg_v().clamp(3, MAX_BEZIER_DEGREE);
    let base_su = span_count(surface.knots_u(), surface.deg_u(), surface.nu());
    let base_sv = span_count(surface.knots_v(), surface.deg_v(), surface.nv());
    let max_sub_u = (MAX_ADAPTIVE_SPANS / base_su).max(1);
    let max_sub_v = (MAX_ADAPTIVE_SPANS / base_sv).max(1);
    let mut sub_u = if base_su == 1 && surface.deg_u() > 1 {
        2
    } else {
        1
    }
    .min(max_sub_u);
    let mut sub_v = if base_sv == 1 && surface.deg_v() > 1 {
        2
    } else {
        1
    }
    .min(max_sub_v);
    let mut best: Option<(NurbsSurface, f64)> = None;
    loop {
        let ku = offset_knots(
            surface.knots_u(),
            surface.deg_u(),
            surface.nu(),
            deg_u,
            sub_u,
        );
        let kv = offset_knots(
            surface.knots_v(),
            surface.deg_v(),
            surface.nv(),
            deg_v,
            sub_v,
        );
        let off = fit_surface_sampler_knots(exact, deg_u, deg_v, ku, kv)?;
        let (mu, mv) = check(&off);
        let (dev, err_u, err_v) = measure_directional(&off, mu, mv)?;
        if best.as_ref().is_none_or(|b| dev < b.1) {
            best = Some((off, dev));
        }
        if dev <= tol {
            break;
        }
        let need_u = err_u > 0.25 * tol || err_v <= 0.25 * tol;
        let need_v = err_v > 0.25 * tol || err_u <= 0.25 * tol;
        let next_u = if need_u {
            (sub_u * 2).min(max_sub_u)
        } else {
            sub_u
        };
        let next_v = if need_v {
            (sub_v * 2).min(max_sub_v)
        } else {
            sub_v
        };
        if next_u == sub_u && next_v == sub_v {
            break;
        }
        sub_u = next_u;
        sub_v = next_v;
    }
    let (off, dev) = best.ok_or(GeomError::InvalidParameter("offset fit failed"))?;
    Ok(OffsetSurfaceResult {
        surface: off,
        max_deviation: dev,
        min_radius_of_curvature: r_min,
        has_self_intersection_risk: risk,
    })
}
