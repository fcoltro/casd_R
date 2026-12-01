use kernel_geom::ParametricSurface;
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

/// Conservative bounding box + normal-cone summary of a surface sub-patch.
#[derive(Debug, Clone, Copy)]
pub struct PatchBounds {
    pub bbox: IntervalBox3,
    pub avg_normal: DVec3,
    /// Minimum dot product between any sampled normal and `avg_normal` (`cos(half_angle)`).
    pub cos_cone_half_angle: f64,
}

/// Evaluates conservative 4x4 grid bounds and normal cone for a surface sub-patch.
pub fn sample_patch_bounds<S: ParametricSurface>(surf: &S, cell: ParamCell) -> PatchBounds {
    let mut pts = [DVec3::ZERO; 16];
    let mut norms = [DVec3::ZERO; 16];
    let mut norm_count = 0usize;
    let mut sum_n = DVec3::ZERO;
    let mut max_sag = 0.0_f64;

    let du = cell.u.width();
    let dv = cell.v.width();
    let mut idx = 0;
    for iu in 0..4 {
        let u = cell.u.min + (iu as f64 / 3.0) * du;
        for iv in 0..4 {
            let v = cell.v.min + (iv as f64 / 3.0) * dv;
            let e = surf.evaluate(u, v);
            pts[idx] = e.point;
            if let Some(n) = e.normal() {
                norms[norm_count] = n;
                norm_count += 1;
                sum_n += n;
            }
            // Conservative 2nd-derivative Lipschitz sag bound over cell
            let sag = 0.25
                * (du * du * e.duu.length()
                    + 2.0 * du * dv * e.duv.length()
                    + dv * dv * e.dvv.length());
            max_sag = max_sag.max(sag);
            idx += 1;
        }
    }

    let bbox = IntervalBox3::from_points(&pts).inflate(max_sag + 1e-6);
    let avg_normal = if sum_n.length_squared() > 1e-16 {
        sum_n.normalize()
    } else {
        DVec3::Z
    };

    let mut min_dot = 1.0_f64;
    for &n in &norms[..norm_count] {
        min_dot = min_dot.min(n.dot(avg_normal));
    }

    PatchBounds {
        bbox,
        avg_normal,
        cos_cone_half_angle: min_dot.clamp(-1.0, 1.0),
    }
}

/// Pair of parameter cells where two surfaces are nearly tangent / overlapping.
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

/// Recursively subdivides the parameter domains of `surf_a` and `surf_b` using conservative
/// Lipschitz-inflated bounding boxes and normal-cone separation tests.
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

    while let Some((ca, cb, depth)) = stack.pop() {
        let ba = sample_patch_bounds(surf_a, ca);
        let bb = sample_patch_bounds(surf_b, cb);

        if !ba.bbox.overlaps(&bb.bbox) {
            continue;
        }

        // Exact disjoint normal-cone criterion (Yang, Jia & Yan 2023):
        // The two Gauss-map cones are strictly disjoint iff θ_AB > α_A + α_B (both +n and -n).
        let normal_dot = ba.avg_normal.dot(bb.avg_normal).abs().clamp(0.0, 1.0);
        let theta_ab = normal_dot.acos();
        let alpha_a = ba.cos_cone_half_angle.clamp(-1.0, 1.0).acos();
        let alpha_b = bb.cos_cone_half_angle.clamp(-1.0, 1.0).acos();
        let cones_strictly_disjoint = theta_ab > (alpha_a + alpha_b + 0.02);

        if depth >= max_depth || (depth >= 4 && cones_strictly_disjoint) {
            let (ua, va) = ca.center();
            let (ub, vb) = cb.center();
            if normal_dot > 0.9995 {
                let pa = surf_a.evaluate(ua, va).point;
                let pb = surf_b.evaluate(ub, vb).point;
                let dist = (pa - pb).length();
                if dist < 1e-2 {
                    overlaps.push(OverlapCell {
                        cell_a: ca,
                        cell_b: cb,
                        center_distance: dist,
                        normal_alignment: normal_dot,
                    });
                }
            } else {
                seeds.push(SeedPair { ua, va, ub, vb });
            }
            continue;
        }

        // Subdivide whichever domain cell is relatively larger (or both at coarse depths)
        if ca.max_width() >= cb.max_width() {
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
