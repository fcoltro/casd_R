//! Curves at a distance in their plane.

use kernel_math::{DVec3, bspline_basis_derivs, find_knot_span};

use crate::curves::interpolate::Parameterization;
use crate::curves::nurbs::NurbsCurve;
use crate::curves::rebuild::rebuild_curve;
use crate::traits::{GeomError, ParametricCurve};

/// Output of Alias **Offset Curve** (`offset_curve_nurbs`).
#[derive(Debug, Clone)]
pub struct OffsetCurveResult {
    pub curve: NurbsCurve,
    /// Worst-case deviation from the exact analytical offset `C(t) + d * (N × T(t))`.
    pub max_deviation: f64,
    /// Minimum radius of curvature observed along the input curve (`∞` for a line).
    pub min_radius_of_curvature: f64,
    /// `true` if `|distance| >= min_radius_of_curvature` (offset crosses the evolute / may self-intersect).
    pub has_cusp_warning: bool,
}

/// Alias **Offset Curve**: adaptively fits a planar NURBS offset curve within `target_tol`,
/// reporting exact deviation and flagging evolute/cusp curvature violations.
pub fn offset_curve_nurbs(
    curve: &NurbsCurve,
    plane_normal: DVec3,
    distance: f64,
    target_tol: f64,
    explicit_spans: Option<usize>,
) -> Result<OffsetCurveResult, GeomError> {
    if plane_normal.length_squared() < 1e-18 {
        return Err(GeomError::InvalidParameter("plane_normal cannot be zero"));
    }
    let n = plane_normal.normalize();
    let (d0, d1) = curve.domain();

    // Estimate minimum radius of curvature for cusp / evolute warning
    let mut min_r = f64::INFINITY;
    for k in 0..=64 {
        let t = d0 + (d1 - d0) * (k as f64) / 64.0;
        let e = curve.evaluate(t);
        let sp = e.d1.length();
        if sp > 1e-12 {
            let kappa = e.d1.cross(e.d2).length() / (sp * sp * sp);
            if kappa > 1e-12 {
                min_r = min_r.min(1.0 / kappa);
            }
        }
    }
    let has_cusp_warning = distance.abs() >= min_r;

    let measure_dev = |off: &NurbsCurve| -> f64 {
        let mut max_d = 0.0_f64;
        for k in 0..=96 {
            let t = d0 + (d1 - d0) * (k as f64) / 96.0;
            let e = curve.evaluate(t);
            let tang = if e.d1.length_squared() > 1e-18 {
                e.d1.normalize()
            } else {
                continue;
            };
            let side = n.cross(tang);
            if side.length_squared() < 1e-18 {
                continue;
            }
            let exact_pt = e.point + side.normalize() * distance;
            let (_, _, dist) = off.closest_point(exact_pt);
            max_d = max_d.max(dist);
        }
        max_d
    };

    let mut best_curve = curve.offset_planar(n, distance, 16)?;
    let mut best_dev = measure_dev(&best_curve);
    if let Some(spans) = explicit_spans {
        let fine = curve.offset_planar(n, distance, (spans * 4).max(32))?;
        let reb = rebuild_curve(&fine, 3, spans.max(1), Parameterization::ChordLength)?;
        best_curve = reb.curve;
        best_dev = measure_dev(&best_curve);
    } else {
        for samples in [32usize, 64, 128] {
            if best_dev <= target_tol {
                break;
            }
            let cand = curve.offset_planar(n, distance, samples)?;
            let dev = measure_dev(&cand);
            if dev < best_dev {
                best_curve = cand;
                best_dev = dev;
            }
        }
    }

    Ok(OffsetCurveResult {
        curve: best_curve,
        max_deviation: best_dev,
        min_radius_of_curvature: min_r,
        has_cusp_warning,
    })
}

impl NurbsCurve {
    /// Computes a planar offset curve at signed distance `offset` along `normalize(plane_normal × tangent(t))`,
    /// returning a smooth clamped cubic B-spline `NurbsCurve` interpolating `samples` offset stations.
    pub fn offset_planar(
        &self,
        plane_normal: DVec3,
        offset: f64,
        samples: usize,
    ) -> Result<Self, GeomError> {
        if plane_normal.length_squared() < 1e-18 {
            return Err(GeomError::InvalidParameter("plane_normal cannot be zero"));
        }
        let n = plane_normal.normalize();
        let m = samples.max(4);
        let (t0, t1) = self.domain();
        let mut pts = Vec::with_capacity(m);
        for k in 0..m {
            let t = t0 + (t1 - t0) * (k as f64) / ((m - 1) as f64);
            let e = self.evaluate(t);
            let tang = if e.d1.length_squared() > 1e-18 {
                e.d1.normalize()
            } else {
                DVec3::X
            };
            let side = n.cross(tang);
            let dir = if side.length_squared() > 1e-18 {
                side.normalize()
            } else {
                DVec3::Y
            };
            pts.push(e.point + dir * offset);
        }

        let deg = 3.min(m - 1);
        let mut chord = vec![0.0_f64; m];
        for i in 1..m {
            chord[i] = chord[i - 1] + (pts[i] - pts[i - 1]).length().max(1e-9);
        }
        let total = chord[m - 1].max(1e-9);
        for c in &mut chord {
            *c /= total;
        }
        let mut knots = vec![0.0; deg + 1];
        for j in 1..(m - deg) {
            let sum: f64 = chord[j..(j + deg)].iter().sum();
            knots.push(sum / (deg as f64));
        }
        knots.extend(std::iter::repeat_n(1.0, deg + 1));

        let mut mat = vec![0.0_f64; m * m];
        for row in 0..m {
            let u = chord[row];
            let span = find_knot_span(m, deg, u, &knots);
            let basis = bspline_basis_derivs(span, u, deg, 0, &knots);
            for (r, &bval) in basis[0].iter().enumerate().take(deg + 1) {
                let col = span - deg + r;
                mat[row * m + col] = bval;
            }
        }
        let mut rhs_x: Vec<f64> = pts.iter().map(|p| p.x).collect();
        let mut rhs_y: Vec<f64> = pts.iter().map(|p| p.y).collect();
        let mut rhs_z: Vec<f64> = pts.iter().map(|p| p.z).collect();

        for col in 0..m {
            let mut piv = col;
            let mut best = mat[col * m + col].abs();
            for row in (col + 1)..m {
                let v = mat[row * m + col].abs();
                if v > best {
                    best = v;
                    piv = row;
                }
            }
            if best < 1e-14 {
                return Err(GeomError::InvalidParameter(
                    "singular offset interpolation matrix",
                ));
            }
            if piv != col {
                for c in col..m {
                    mat.swap(col * m + c, piv * m + c);
                }
                rhs_x.swap(col, piv);
                rhs_y.swap(col, piv);
                rhs_z.swap(col, piv);
            }
            let diag = mat[col * m + col];
            for row in (col + 1)..m {
                let factor = mat[row * m + col] / diag;
                if factor.abs() < 1e-18 {
                    continue;
                }
                for c in col..m {
                    mat[row * m + c] -= factor * mat[col * m + c];
                }
                rhs_x[row] -= factor * rhs_x[col];
                rhs_y[row] -= factor * rhs_y[col];
                rhs_z[row] -= factor * rhs_z[col];
            }
        }
        let mut cx = vec![0.0; m];
        let mut cy = vec![0.0; m];
        let mut cz = vec![0.0; m];
        for row in (0..m).rev() {
            let mut sx = rhs_x[row];
            let mut sy = rhs_y[row];
            let mut sz = rhs_z[row];
            for c in (row + 1)..m {
                let a = mat[row * m + c];
                sx -= a * cx[c];
                sy -= a * cy[c];
                sz -= a * cz[c];
            }
            let diag = mat[row * m + row];
            cx[row] = sx / diag;
            cy[row] = sy / diag;
            cz[row] = sz / diag;
        }

        let ctrl: Vec<DVec3> = (0..m).map(|i| DVec3::new(cx[i], cy[i], cz[i])).collect();
        let wts = vec![1.0; m];
        Self::new(deg, knots, &ctrl, &wts)
    }
}
