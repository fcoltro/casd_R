//! Aligning a Bézier surface to another one.

use kernel_geom::{BezierSurface, EdgeSide};
use kernel_math::DVec3;

use crate::ClassAError;
use crate::continuity::order::Continuity;
use crate::fair::bezier::{FairingLockMask, fair_bezier_surface};

/// Options controlling Alias-style single-span Bézier surface alignment.
#[derive(Debug, Clone, Copy)]
pub struct SurfaceAlignOptions {
    /// Automatically elevate degrees if needed to match boundary degree & continuity order.
    pub auto_elevate: bool,
    /// Reverse the slave seam parameter direction before matching.
    pub flip_seam_dir: bool,
    /// Optional explicit G1 cross-boundary tangent scale `β₁ > 0`.
    pub beta1: Option<f64>,
    /// G2 cross-boundary shape parameter `β₂` (default `0.0`).
    pub beta2: f64,
    /// G3 cross-boundary shape parameter `β₃` (default `0.0`).
    pub beta3: f64,
    /// Apply thin-plate variational energy fairing to unconstrained interior CVs after alignment.
    pub fair_interior: bool,
    /// Lock the opposite boundary edge during interior fairing so existing joins stay watertight.
    pub lock_opposite_edge: bool,
}

impl Default for SurfaceAlignOptions {
    fn default() -> Self {
        Self {
            auto_elevate: true,
            flip_seam_dir: false,
            beta1: None,
            beta2: 0.0,
            beta3: 0.0,
            fair_interior: true,
            lock_opposite_edge: true,
        }
    }
}

/// Canonicalizes a surface so that `edge` becomes `EdgeSide::U1` (for target) or `EdgeSide::U0` (for slave).
fn to_canonical_u1(surf: &BezierSurface, edge: EdgeSide) -> BezierSurface {
    match edge {
        EdgeSide::U1 => surf.clone(),
        EdgeSide::U0 => surf.reversed_u(),
        EdgeSide::V1 => surf.transposed(),
        EdgeSide::V0 => surf.transposed().reversed_u(),
    }
}

fn to_canonical_u0(surf: &BezierSurface, edge: EdgeSide, flip_seam: bool) -> BezierSurface {
    let s = match edge {
        EdgeSide::U0 => surf.clone(),
        EdgeSide::U1 => surf.reversed_u(),
        EdgeSide::V0 => surf.transposed(),
        EdgeSide::V1 => surf.transposed().reversed_u(),
    };
    if flip_seam { s.reversed_v() } else { s }
}

fn from_canonical_u0(surf: &BezierSurface, edge: EdgeSide, flip_seam: bool) -> BezierSurface {
    let s = if flip_seam {
        surf.reversed_v()
    } else {
        surf.clone()
    };
    match edge {
        EdgeSide::U0 => s,
        EdgeSide::U1 => s.reversed_u(),
        EdgeSide::V0 => s.transposed(),
        EdgeSide::V1 => s.reversed_u().transposed(),
    }
}

/// Aligns `slave` along `slave_edge` to `target` along `target_edge` with exact `G0`, `G1`, `G2`, or `G3`
/// continuity across every parameter `s in [0, 1]` along the seam.
///
/// Optionally applies thin-plate variational energy fairing to the unconstrained interior CVs.
pub fn align_bezier_surface(
    target: &BezierSurface,
    target_edge: EdgeSide,
    slave: &BezierSurface,
    slave_edge: EdgeSide,
    level: Continuity,
    options: SurfaceAlignOptions,
) -> Result<BezierSurface, ClassAError> {
    let mut canon_target = to_canonical_u1(target, target_edge);
    let mut canon_slave = to_canonical_u0(slave, slave_edge, options.flip_seam_dir);

    // Ensure matching degree along the seam direction (v)
    let seam_deg = canon_target.deg_v().max(canon_slave.deg_v());
    if canon_target.deg_v() < seam_deg {
        canon_target = canon_target.elevate_to(canon_target.deg_u(), seam_deg)?;
    }
    if canon_slave.deg_v() < seam_deg {
        if options.auto_elevate {
            canon_slave = canon_slave.elevate_to(canon_slave.deg_u(), seam_deg)?;
        } else {
            return Err(ClassAError::InsufficientDegree {
                continuity: level,
                actual: canon_slave.deg_v(),
                required: seam_deg,
            });
        }
    }

    // Ensure sufficient cross-boundary degree (u) on slave
    let min_u = level.min_degree_one_end();
    if canon_slave.deg_u() < min_u {
        if options.auto_elevate {
            let rec_u = level.recommended_class_a_degree().max(canon_slave.deg_u());
            canon_slave = canon_slave.elevate_to(rec_u, canon_slave.deg_v())?;
        } else {
            return Err(ClassAError::InsufficientDegree {
                continuity: level,
                actual: canon_slave.deg_u(),
                required: min_u,
            });
        }
    }

    let p_a = canon_target.deg_u();
    let p_b = canon_slave.deg_u();
    let q = canon_slave.deg_v();

    let pa_f = p_a as f64;
    let pb_f = p_b as f64;

    // Estimate uniform scalar β₁ across the seam from average cross-tangent speeds
    let beta1 = options.beta1.unwrap_or_else(|| {
        let mut sum_a = 0.0;
        let mut sum_b = 0.0;
        for j in 0..=q {
            let d1_a = pa_f * (canon_target.cp(p_a, j) - canon_target.cp(p_a - 1, j));
            let d1_b = pb_f * (canon_slave.cp(1, j) - canon_slave.cp(0, j));
            sum_a += d1_a.length();
            sum_b += d1_b.length();
        }
        if sum_a > 1e-12 {
            (sum_b / sum_a).max(0.1)
        } else {
            1.0
        }
    });
    let beta2 = options.beta2;
    let beta3 = options.beta3;

    // Apply exact column-wise G0/G1/G2/G3 algebraic constraints for every j in 0..=q
    for j in 0..=q {
        let p_n = canon_target.cp(p_a, j);
        let d1_a = pa_f * (p_n - canon_target.cp(p_a - 1, j));
        let d2_a = if p_a >= 2 {
            pa_f * (pa_f - 1.0)
                * (p_n - 2.0 * canon_target.cp(p_a - 1, j) + canon_target.cp(p_a - 2, j))
        } else {
            DVec3::ZERO
        };
        let d3_a = if p_a >= 3 {
            pa_f * (pa_f - 1.0)
                * (pa_f - 2.0)
                * (p_n - 3.0 * canon_target.cp(p_a - 1, j) + 3.0 * canon_target.cp(p_a - 2, j)
                    - canon_target.cp(p_a - 3, j))
        } else {
            DVec3::ZERO
        };

        // G0
        *canon_slave.cp_mut(0, j) = p_n;

        // G1
        if level >= Continuity::G1 {
            let b1 = beta1 * d1_a;
            let q1 = p_n + b1 / pb_f;
            *canon_slave.cp_mut(1, j) = q1;
        }

        // G2
        if level >= Continuity::G2 {
            let q0 = canon_slave.cp(0, j);
            let q1 = canon_slave.cp(1, j);
            let b2 = (beta1 * beta1) * d2_a + beta2 * d1_a;
            let q2 = 2.0 * q1 - q0 + b2 / (pb_f * (pb_f - 1.0));
            *canon_slave.cp_mut(2, j) = q2;
        }

        // G3
        if level >= Continuity::G3 {
            let q0 = canon_slave.cp(0, j);
            let q1 = canon_slave.cp(1, j);
            let q2 = canon_slave.cp(2, j);
            let b3 = (beta1 * beta1 * beta1) * d3_a + (3.0 * beta1 * beta2) * d2_a + beta3 * d1_a;
            let q3 = 3.0 * q2 - 3.0 * q1 + q0 + b3 / (pb_f * (pb_f - 1.0) * (pb_f - 2.0));
            *canon_slave.cp_mut(3, j) = q3;
        }
    }

    // Optionally fair unconstrained interior rows while strictly locking the aligned rows
    if options.fair_interior {
        let locked_u0 = level.locked_rows();
        let locked_u1 = if options.lock_opposite_edge { 1 } else { 0 };
        if locked_u0 + locked_u1 < p_b + 1 {
            let mask = FairingLockMask {
                lock_u0_rows: locked_u0,
                lock_u1_rows: locked_u1,
                lock_v0_cols: 0,
                lock_v1_cols: 0,
            };
            let faired = fair_bezier_surface(&canon_slave, mask, 1e-10)?;
            canon_slave = faired.surface;
        }
    }

    Ok(from_canonical_u0(
        &canon_slave,
        slave_edge,
        options.flip_seam_dir,
    ))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::continuity::seams::measure_surface_seam;

    fn make_fender_patch(x_offset: f64, deg_u: usize, deg_v: usize, z_bump: f64) -> BezierSurface {
        let mut grid = Vec::new();
        for i in 0..=deg_u {
            let u = i as f64 / deg_u as f64;
            for j in 0..=deg_v {
                let v = j as f64 / deg_v as f64;
                let x = x_offset + 5.0 * u;
                let y = 4.0 * v;
                let z = 0.6 * (u * std::f64::consts::PI * 0.7).sin()
                    + 0.35 * (v * std::f64::consts::PI).sin()
                    + z_bump * u * (1.0 - u) * v * (1.0 - v);
                grid.push(DVec3::new(x, y, z));
            }
        }
        BezierSurface::new(deg_u, deg_v, grid).unwrap()
    }

    #[test]
    fn surface_align_achieves_exact_g2_and_g3_across_entire_seam() {
        let target = make_fender_patch(0.0, 5, 5, 0.2);
        let slave = make_fender_patch(5.3, 7, 5, -0.5);

        for level in [
            Continuity::G0,
            Continuity::G1,
            Continuity::G2,
            Continuity::G3,
        ] {
            let aligned = align_bezier_surface(
                &target,
                EdgeSide::U1,
                &slave,
                EdgeSide::U0,
                level,
                SurfaceAlignOptions::default(),
            )
            .unwrap();
            let report =
                measure_surface_seam(&target, EdgeSide::U1, &aligned, EdgeSide::U0, false, 50);
            assert!(
                report.satisfies(level),
                "Surface seam failed {level:?}: {report:?}"
            );
        }
    }
}
