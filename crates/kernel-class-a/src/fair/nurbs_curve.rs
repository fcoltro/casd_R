//! Fairing of NURBS curves.

use kernel_geom::{GeomError, NurbsCurve};
use kernel_math::{DVec3, DVec4, bspline_basis_derivs, find_knot_span};

use crate::ClassAError;
use crate::fair::energy::{is_uniform_weight, knot_spans, nurbs_curve_bending_energy};
use crate::fair::nurbs_surface::{NurbsEdgeLock, solve_fairing_spd_3d};
use crate::fair::quadrature::gl_rule;

/// Configuration for multi-span rational NURBS curve fairing ([`fair_nurbs_curve`]).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct NurbsCurveFairingOptions {
    pub start_lock: NurbsEdgeLock,
    pub end_lock: NurbsEdgeLock,
    /// Soft quadratic attraction `fidelity_weight * Σ ‖P_i − P_i^orig‖²`.
    pub fidelity_weight: f64,
    /// Optional 3rd-derivative variation weight `variation_weight * ∫ ‖C'''(t)‖² dt`.
    pub variation_weight: f64,
}

impl Default for NurbsCurveFairingOptions {
    fn default() -> Self {
        Self {
            start_lock: NurbsEdgeLock::G1,
            end_lock: NurbsEdgeLock::G1,
            fidelity_weight: 1e-6,
            variation_weight: 0.0,
        }
    }
}

/// Output of multi-span rational NURBS curve fairing ([`fair_nurbs_curve`]).
#[derive(Debug, Clone)]
pub struct NurbsCurveFairingResult {
    pub curve: NurbsCurve,
    pub energy_before: f64,
    pub energy_after: f64,
    /// Maximum 3D Euclidean movement of any control point.
    pub max_cv_displacement: f64,
}

/// Variational multi-span rational NURBS curve fairing minimizing bending energy
/// `∫ (‖C''(t)‖² + variation_weight * ‖C'''(t)‖²) dt + fidelity_weight * Σ ‖P_i − P_i^orig‖²`
/// with independent `start_lock` and `end_lock` (`Free`..`G3`), preserving exact degree, knot
/// vector, and rational weights (Explicit Control).
pub fn fair_nurbs_curve(
    curve: &NurbsCurve,
    options: &NurbsCurveFairingOptions,
) -> Result<NurbsCurveFairingResult, ClassAError> {
    if !options.fidelity_weight.is_finite() || options.fidelity_weight < 0.0 {
        return Err(ClassAError::Geom(GeomError::InvalidParameter(
            "fidelity_weight must be finite and non-negative",
        )));
    }
    if !options.variation_weight.is_finite() || options.variation_weight < 0.0 {
        return Err(ClassAError::Geom(GeomError::InvalidParameter(
            "variation_weight must be finite and non-negative",
        )));
    }

    let deg = curve.degree();
    let hom = curve.control_points_hom();
    let n = hom.len();
    let energy_before = nurbs_curve_bending_energy(curve, options.variation_weight);

    let lock_start = options.start_lock.locked_rows();
    let lock_end = options.end_lock.locked_rows();
    let mut slot = vec![usize::MAX; n];
    let mut free_idx = Vec::new();
    for (i, s) in slot.iter_mut().enumerate() {
        if i >= lock_start && i + lock_end < n {
            *s = free_idx.len();
            free_idx.push(i);
        }
    }
    let nf = free_idx.len();
    if nf == 0 || deg < 2 {
        return Ok(NurbsCurveFairingResult {
            curve: curve.clone(),
            energy_before,
            energy_after: energy_before,
            max_cv_displacement: 0.0,
        });
    }

    let mut orig_pts = Vec::with_capacity(n);
    let mut weights = Vec::with_capacity(n);
    let mut centroid = DVec3::ZERO;
    for &h in hom {
        let p = h.truncate() / h.w;
        orig_pts.push(p);
        weights.push(h.w);
        centroid += p;
    }
    centroid = centroid / (n as f64);
    let shifted: Vec<DVec3> = orig_pts.iter().map(|&p| p - centroid).collect();

    let rational = !is_uniform_weight(hom);
    let var_w = options.variation_weight;
    let need_d3 = var_w > 0.0 && deg >= 3;
    let max_d = if need_d3 { 3 } else { 2 };
    let spans = knot_spans(curve.knots(), deg, n);
    let (nodes, wts) = gl_rule(deg, rational);

    let local_n = deg + 1;
    let mut r0 = vec![0.0_f64; local_n];
    let mut r1 = vec![0.0_f64; local_n];
    let mut r2 = vec![0.0_f64; local_n];
    let mut r3 = vec![0.0_f64; local_n];

    let mut rhs = vec![DVec3::ZERO; nf];
    let mut triplets: Vec<(usize, usize, f64)> = Vec::new();
    let mut diag_acc = vec![0.0_f64; nf];

    for &(ta, tb) in &spans {
        let dt = tb - ta;
        let span = find_knot_span(n, deg, 0.5 * (ta + tb), curve.knots());
        let base = span - deg;
        let mut loc_h = vec![0.0_f64; local_n * local_n];

        for (&s, &w) in nodes.iter().zip(wts.iter()) {
            let t = ta + dt * s;
            let wt = dt * w;
            let ders = bspline_basis_derivs(span, t, deg, max_d, curve.knots());

            if !rational {
                for a in 0..local_n {
                    r2[a] = ders[2][a];
                    if need_d3 {
                        r3[a] = ders[3][a];
                    }
                }
            } else {
                let mut w0 = 0.0;
                let mut w1 = 0.0;
                let mut w2 = 0.0;
                let mut w3 = 0.0;
                for a in 0..local_n {
                    let wa = weights[base + a];
                    let p0 = wa * ders[0][a];
                    let p1 = wa * ders[1][a];
                    let p2 = wa * ders[2][a];
                    let p3 = if need_d3 { wa * ders[3][a] } else { 0.0 };
                    r0[a] = p0;
                    r1[a] = p1;
                    r2[a] = p2;
                    r3[a] = p3;
                    w0 += p0;
                    w1 += p1;
                    w2 += p2;
                    w3 += p3;
                }
                let inv_w = 1.0 / w0;
                for a in 0..local_n {
                    let ra0 = r0[a] * inv_w;
                    let ra1 = (r1[a] - ra0 * w1) * inv_w;
                    let ra2 = (r2[a] - 2.0 * ra1 * w1 - ra0 * w2) * inv_w;
                    let ra3 = if need_d3 {
                        (r3[a] - 3.0 * ra2 * w1 - 3.0 * ra1 * w2 - ra0 * w3) * inv_w
                    } else {
                        0.0
                    };
                    r0[a] = ra0;
                    r1[a] = ra1;
                    r2[a] = ra2;
                    r3[a] = ra3;
                }
            }

            for a in 0..local_n {
                for b in a..local_n {
                    let mut c = r2[a] * r2[b];
                    if need_d3 {
                        c += var_w * r3[a] * r3[b];
                    }
                    loc_h[a * local_n + b] += wt * c;
                }
            }
        }

        for a in 0..local_n {
            for b in 0..a {
                loc_h[a * local_n + b] = loc_h[b * local_n + a];
            }
        }

        for a in 0..local_n {
            let ga = base + a;
            let ra = slot[ga];
            if ra == usize::MAX {
                continue;
            }
            let mut grad = DVec3::ZERO;
            for b in 0..local_n {
                let val = loc_h[a * local_n + b];
                if val == 0.0 {
                    continue;
                }
                let gb = base + b;
                grad += val * shifted[gb];
                let cb = slot[gb];
                if cb != usize::MAX {
                    triplets.push((ra, cb, val));
                    if ra == cb {
                        diag_acc[ra] += val;
                    }
                }
            }
            rhs[ra] -= grad;
        }
    }

    let max_diag = diag_acc.iter().copied().fold(0.0_f64, f64::max);
    let diag_add = options.fidelity_weight.max(1e-13 * max_diag.max(1e-300));
    for r in 0..nf {
        triplets.push((r, r, diag_add));
    }

    let delta = solve_fairing_spd_3d(nf, &triplets, &rhs)?;
    let mut faired = curve.clone();
    let dst = faired.control_points_hom_mut();
    let mut max_disp = 0.0_f64;
    for (r, &idx) in free_idx.iter().enumerate() {
        let d = delta[r];
        max_disp = max_disp.max(d.length());
        let w = weights[idx];
        let p = orig_pts[idx] + d;
        dst[idx] = DVec4::new(p.x * w, p.y * w, p.z * w, w);
    }
    let energy_after = nurbs_curve_bending_energy(&faired, options.variation_weight);

    Ok(NurbsCurveFairingResult {
        curve: faired,
        energy_before,
        energy_after,
        max_cv_displacement: max_disp,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn fair_nurbs_curve_multi_span_rational_reduces_energy_and_respects_locks() {
        let deg = 3;
        let knots = vec![0.0, 0.0, 0.0, 0.0, 0.25, 0.5, 0.75, 1.0, 1.0, 1.0, 1.0];
        let mut pts_clean = Vec::new();
        let mut pts = Vec::new();
        let mut wts = Vec::new();
        for i in 0..7 {
            let u = i as f64 / 6.0;
            let x = i as f64;
            let y_clean = 0.2 * x;
            let mut y = y_clean;
            if i == 3 {
                y += 3.0; // sharp kink in middle CV
            }
            pts_clean.push(DVec3::new(x, y_clean, 0.1 * (i as f64)));
            pts.push(DVec3::new(x, y, 0.1 * (i as f64)));
            wts.push(1.0 + 0.3 * (std::f64::consts::PI * u).sin());
        }
        let curve_clean = NurbsCurve::new(deg, knots.clone(), &pts_clean, &wts).unwrap();
        let curve = NurbsCurve::new(deg, knots, &pts, &wts).unwrap();
        let opts = NurbsCurveFairingOptions {
            start_lock: NurbsEdgeLock::G1,
            end_lock: NurbsEdgeLock::G1,
            fidelity_weight: 0.0,
            variation_weight: 0.05,
        };
        let e_clean = nurbs_curve_bending_energy(&curve_clean, opts.variation_weight);
        let res = fair_nurbs_curve(&curve, &opts).unwrap();
        assert!(
            res.energy_after <= e_clean + 1e-6 && res.energy_after < res.energy_before * 0.2,
            "expected curve energy <= undented ({e_clean}) and <20%: before={}, after={}",
            res.energy_before,
            res.energy_after
        );
        assert!(res.max_cv_displacement > 2.0);
        // Locked G1 CVs at start (0, 1) and end (5, 6) preserved identically
        for &idx in &[0usize, 1, 5, 6] {
            assert_eq!(
                curve.control_points_hom()[idx],
                res.curve.control_points_hom()[idx]
            );
        }
        // Weights preserved
        for (h0, h1) in curve
            .control_points_hom()
            .iter()
            .zip(res.curve.control_points_hom().iter())
        {
            assert!((h0.w - h1.w).abs() < 1e-14);
        }
        // Certify exact global optimality on the rational curve (with variation_weight > 0!)
        let eps = 1e-3;
        for idx in 2..=4 {
            for dir in [
                DVec3::X,
                -DVec3::X,
                DVec3::Y,
                -DVec3::Y,
                DVec3::Z,
                -DVec3::Z,
            ] {
                let mut pert = res.curve.clone();
                let h = pert.control_points_hom()[idx];
                let p = h.truncate() / h.w + eps * dir;
                pert.control_points_hom_mut()[idx] =
                    DVec4::new(p.x * h.w, p.y * h.w, p.z * h.w, h.w);
                let e_pert = nurbs_curve_bending_energy(&pert, opts.variation_weight);
                assert!(
                    e_pert > res.energy_after,
                    "rational curve fairing not optimal at {idx} {dir:?}: after={}, pert={}",
                    res.energy_after,
                    e_pert
                );
            }
        }
    }
}
