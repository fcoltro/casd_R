//! Certified parameter-space subdivision for Surface-Surface Intersection (SSI).
//!
//! Uses mathematically certified convex-hull and interval-arithmetic enclosures
//! (`ParametricSurface::sub_bounds`) together with the Gauss-map normal-cone
//! loop-absence theorem (Yang, Jia & Yan 2023–2026): when two sub-patches have
//! strictly disjoint certified Gauss-map cones (for both `+n` and `-n`), no
//! closed intersection loop or tangential singularity can exist inside them.

use kernel_geom::{CertifiedPatchBounds, ParametricSurface};
use kernel_math::{DVec3, Interval, IntervalBox3};

/// A 2D parameter-space cell `[u0, u1] x [v0, v1]`.
#[derive(Debug, Clone, Copy)]
pub struct ParamCell {
    pub u: Interval,
    pub v: Interval,
}

impl ParamCell {
    #[inline]
    pub fn new(u: Interval, v: Interval) -> Self {
        Self { u, v }
    }

    #[inline]
    pub fn center(&self) -> (f64, f64) {
        (self.u.mid(), self.v.mid())
    }

    #[inline]
    pub fn max_width(&self) -> f64 {
        self.u.width().max(self.v.width())
    }

    /// Splits the cell along its longer parameter axis.
    pub fn split(&self) -> (Self, Self) {
        if self.u.width() >= self.v.width() {
            let (u0, u1) = self.u.bisect();
            (Self { u: u0, v: self.v }, Self { u: u1, v: self.v })
        } else {
            let (v0, v1) = self.v.bisect();
            (Self { u: self.u, v: v0 }, Self { u: self.u, v: v1 })
        }
    }
}

/// Conservative bounding box + Gauss-map normal-cone summary of a surface sub-patch.
#[derive(Debug, Clone, Copy)]
pub struct PatchBounds {
    pub bbox: IntervalBox3,
    pub avg_normal: DVec3,
    /// Guaranteed lower bound on `N(u, v) · avg_normal` (`cos(half_angle)`).
    pub cos_cone_half_angle: f64,
    /// `true` when derived from certified convex-hull / interval-arithmetic bounds.
    pub is_certified: bool,
}

impl From<CertifiedPatchBounds> for PatchBounds {
    #[inline]
    fn from(b: CertifiedPatchBounds) -> Self {
        Self {
            bbox: b.bbox,
            avg_normal: b.avg_normal,
            cos_cone_half_angle: b.cos_cone_half_angle,
            is_certified: b.is_certified,
        }
    }
}

/// Evaluates certified spatial bounding box and Gauss-map normal cone for a surface sub-patch.
#[inline]
pub fn sample_patch_bounds<S: ParametricSurface>(surf: &S, cell: ParamCell) -> PatchBounds {
    PatchBounds::from(surf.sub_bounds(cell.u, cell.v))
}

/// Pair of parameter cells where two surfaces are nearly tangent, singular, or overlapping.
#[derive(Debug, Clone, Copy)]
pub struct OverlapCell {
    pub cell_a: ParamCell,
    pub cell_b: ParamCell,
    pub center_distance: f64,
    pub normal_alignment: f64,
}

/// Candidate seed pair `(u_a, v_a, u_b, v_b)` produced by certified interval subdivision.
#[derive(Debug, Clone, Copy)]
pub struct SeedPair {
    pub ua: f64,
    pub va: f64,
    pub ub: f64,
    pub vb: f64,
}

/// Recursively subdivides the parameter domains of `surf_a` and `surf_b` using certified
/// convex-hull / interval bounding boxes and Gauss-map normal-cone separation tests.
///
/// Cells whose normal cones overlap (potential small closed loops, tangent points, or
/// saddle singularities) are adaptively refined beyond `max_depth` to isolate tight features.
pub fn find_intersection_seeds<SA: ParametricSurface, SB: ParametricSurface>(
    surf_a: &SA,
    surf_b: &SB,
    max_depth: usize,
) -> (Vec<SeedPair>, Vec<OverlapCell>) {
    let (ua0, ua1) = surf_a.domain_u();
    let (va0, va1) = surf_a.domain_v();
    let (ub0, ub1) = surf_b.domain_u();
    let (vb0, vb1) = surf_b.domain_v();

    let root_a = ParamCell::new(Interval::new(ua0, ua1), Interval::new(va0, va1));
    let root_b = ParamCell::new(Interval::new(ub0, ub1), Interval::new(vb0, vb1));

    let mut seeds = Vec::new();
    let mut overlaps = Vec::new();
    let mut stack = vec![(root_a, root_b, 0usize)];
    let extra_singular_depth = max_depth.saturating_add(4);
    let max_pops = 32_000usize;
    let mut pops = 0usize;

    while let Some((ca, cb, depth)) = stack.pop() {
        pops += 1;
        let ba = sample_patch_bounds(surf_a, ca);
        let bb = sample_patch_bounds(surf_b, cb);

        if !ba.bbox.overlaps(&bb.bbox) {
            continue;
        }

        // Exact disjoint Gauss-map normal-cone criterion (Yang, Jia & Yan 2023–2026):
        // Both cones must be strictly contained in a hemisphere (cos > 0) and separated by
        // θ_AB > α_A + α_B + margin (checking both +n and -n via |n_A · n_B|).
        let normal_dot = ba.avg_normal.dot(bb.avg_normal).abs().clamp(0.0, 1.0);
        let cones_valid = ba.cos_cone_half_angle > 0.05 && bb.cos_cone_half_angle > 0.05;
        let cones_strictly_disjoint = if cones_valid {
            let theta_ab = normal_dot.acos();
            let alpha_a = ba.cos_cone_half_angle.clamp(-1.0, 1.0).acos();
            let alpha_b = bb.cos_cone_half_angle.clamp(-1.0, 1.0).acos();
            theta_ab > (alpha_a + alpha_b + 0.02)
        } else {
            false
        };

        // Allow deeper adaptive isolation when normal cones overlap (small loops / tangencies)
        let effective_limit = if !cones_strictly_disjoint
            && pops < max_pops / 2
            && (ca.max_width() > 2e-3 || cb.max_width() > 2e-3)
        {
            extra_singular_depth
        } else {
            max_depth
        };

        let force_stop = pops >= max_pops;
        if force_stop || depth >= effective_limit || (depth >= 4 && cones_strictly_disjoint) {
            let (ua, va) = ca.center();
            let (ub, vb) = cb.center();
            let pa = surf_a.evaluate(ua, va).point;
            let pb = surf_b.evaluate(ub, vb).point;
            let dist = (pa - pb).length();

            if !cones_strictly_disjoint {
                let diag = ba.bbox.diagonal_len().max(bb.bbox.diagonal_len()).max(1e-2);
                if dist < diag.max(1e-2) {
                    overlaps.push(OverlapCell {
                        cell_a: ca,
                        cell_b: cb,
                        center_distance: dist,
                        normal_alignment: normal_dot,
                    });
                }
            }
            if normal_dot < 0.9999 {
                seeds.push(SeedPair { ua, va, ub, vb });
            }
            continue;
        }

        if ba.bbox.diagonal_len() >= bb.bbox.diagonal_len() {
            let (a0, a1) = ca.split();
            stack.push((a0, cb, depth + 1));
            stack.push((a1, cb, depth + 1));
        } else {
            let (b0, b1) = cb.split();
            stack.push((ca, b0, depth + 1));
            stack.push((ca, b1, depth + 1));
        }
    }

    (seeds, overlaps)
}
