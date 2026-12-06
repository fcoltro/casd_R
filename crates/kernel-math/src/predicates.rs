use crate::vec::{DVec2, DVec3};

/// Canonical geometric tolerances used across the kernel.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Tolerances {
    /// Linear distance tolerance (default `1e-9`).
    pub linear: f64,
    /// Angular tolerance in radians (default `1e-7`).
    pub angular: f64,
    /// Parametric domain tolerance (default `1e-11`).
    pub parametric: f64,
}

impl Default for Tolerances {
    fn default() -> Self {
        Self {
            linear: 1.0e-9,
            angular: 1.0e-7,
            parametric: 1.0e-11,
        }
    }
}

/// Error-free transformation: `a + b = s + e` exactly (Knuth's TwoSum).
#[inline]
fn two_sum(a: f64, b: f64) -> (f64, f64) {
    let s = a + b;
    let b_virt = s - a;
    let a_virt = s - b_virt;
    let b_err = b - b_virt;
    let a_err = a - a_virt;
    (s, a_err + b_err)
}

/// Error-free transformation: `a - b = s + e` exactly.
#[inline]
fn two_diff(a: f64, b: f64) -> (f64, f64) {
    let s = a - b;
    let b_virt = a - s;
    let a_virt = s + b_virt;
    let b_err = b_virt - b;
    let a_err = a - a_virt;
    (s, a_err + b_err)
}

/// Error-free transformation: `a * b = p + e` exactly using hardware FMA.
#[inline]
fn two_prod(a: f64, b: f64) -> (f64, f64) {
    let p = a * b;
    let e = a.mul_add(b, -p);
    (p, e)
}

/// Zero-eliminated two-component expansion `[low, high]` in strictly increasing magnitude.
#[inline]
fn pair_expansion(hi: f64, lo: f64) -> Vec<f64> {
    match (lo != 0.0, hi != 0.0) {
        (true, true) => vec![lo, hi],
        (true, false) => vec![lo],
        (false, true) => vec![hi],
        (false, false) => Vec::new(),
    }
}

/// Shewchuk's `Grow-Expansion` (zero-eliminated): adds scalar `b` to non-overlapping expansion `e`.
fn grow_expansion(e: &[f64], b: f64) -> Vec<f64> {
    if b == 0.0 {
        return e.to_vec();
    }
    let mut out = Vec::with_capacity(e.len() + 1);
    let mut q = b;
    for &en in e {
        if en == 0.0 {
            continue;
        }
        let (q_new, h) = two_sum(q, en);
        if h != 0.0 {
            out.push(h);
        }
        q = q_new;
    }
    if q != 0.0 {
        out.push(q);
    }
    out
}

/// Shewchuk's `Expansion-Sum` (guaranteed exact & non-overlapping via repeated `Grow-Expansion`).
fn expansion_sum(e1: &[f64], e2: &[f64]) -> Vec<f64> {
    if e1.is_empty() {
        return e2.iter().copied().filter(|&v| v != 0.0).collect();
    }
    let mut acc: Vec<f64> = e1.iter().copied().filter(|&v| v != 0.0).collect();
    for &b in e2 {
        if b != 0.0 {
            acc = grow_expansion(&acc, b);
        }
    }
    acc
}

/// Shewchuk's `Scale-Expansion` (exact multiplication of expansion `e` by scalar `b`).
fn scale_expansion(e: &[f64], b: f64) -> Vec<f64> {
    if b == 0.0 || e.is_empty() {
        return Vec::new();
    }
    let mut out = Vec::with_capacity(e.len() * 2);
    let (mut q, hh) = two_prod(e[0], b);
    if hh != 0.0 {
        out.push(hh);
    }
    for &en in &e[1..] {
        let (t1, t0) = two_prod(en, b);
        let (s1, h1) = two_sum(q, t0);
        if h1 != 0.0 {
            out.push(h1);
        }
        let (s2, h2) = two_sum(t1, s1);
        if h2 != 0.0 {
            out.push(h2);
        }
        q = s2;
    }
    if q != 0.0 {
        out.push(q);
    }
    out
}

/// Exact product of two expansions `e1 * e2`.
fn expansion_mul(e1: &[f64], e2: &[f64]) -> Vec<f64> {
    let mut acc = Vec::new();
    for &b in e2 {
        let term = scale_expansion(e1, b);
        acc = expansion_sum(&acc, &term);
    }
    acc
}

/// Negates an expansion in place.
fn negate_expansion(e: &mut [f64]) {
    for v in e {
        *v = -*v;
    }
}

/// Returns the exact sign-preserving leading estimate of a non-overlapping Shewchuk expansion.
/// By Shewchuk's Theorem 19, the last non-zero limb of a non-overlapping expansion has the EXACT sign!
#[inline]
fn expansion_sign_estimate(e: &[f64]) -> f64 {
    e.last().copied().unwrap_or(0.0)
}

/// Adaptive exact 2D orientation predicate (Shewchuk):
/// returns `> 0` if `(a, b, c)` is counter-clockwise, `< 0` if clockwise, `0` if collinear.
pub fn orient_2d(a: DVec2, b: DVec2, c: DVec2) -> f64 {
    let det_left = (a.x - c.x) * (b.y - c.y);
    let det_right = (a.y - c.y) * (b.x - c.x);
    let det = det_left - det_right;

    let det_sum = det_left.abs() + det_right.abs();
    let err_bound = 3.330_669_073_875_471_6e-16 * det_sum;
    if det.abs() >= err_bound {
        return det;
    }

    // Exact Shewchuk expansion fallback
    let (ax_h, ax_l) = two_diff(a.x, c.x);
    let (by_h, by_l) = two_diff(b.y, c.y);
    let (ay_h, ay_l) = two_diff(a.y, c.y);
    let (bx_h, bx_l) = two_diff(b.x, c.x);

    let ax = pair_expansion(ax_h, ax_l);
    let by = pair_expansion(by_h, by_l);
    let ay = pair_expansion(ay_h, ay_l);
    let bx = pair_expansion(bx_h, bx_l);

    let left = expansion_mul(&ax, &by);
    let mut right = expansion_mul(&ay, &bx);
    negate_expansion(&mut right);

    let total = expansion_sum(&left, &right);
    expansion_sign_estimate(&total)
}

/// Adaptive exact 3D orientation predicate (Shewchuk):
/// returns `> 0` if `d` lies below the oriented plane `(a, b, c)` (`det([a-d, b-d, c-d])`),
/// `< 0` if above, `0` if strictly coplanar.
pub fn orient_3d(a: DVec3, b: DVec3, c: DVec3, d: DVec3) -> f64 {
    let adx = a.x - d.x;
    let bdx = b.x - d.x;
    let cdx = c.x - d.x;
    let ady = a.y - d.y;
    let bdy = b.y - d.y;
    let cdy = c.y - d.y;
    let adz = a.z - d.z;
    let bdz = b.z - d.z;
    let cdz = c.z - d.z;

    let bdxcdy = bdx * cdy;
    let cdxbdy = cdx * bdy;
    let cdxady = cdx * ady;
    let adxcdy = adx * cdy;
    let adxbdy = adx * bdy;
    let bdxady = bdx * ady;

    let det = adz * (bdxcdy - cdxbdy) + bdz * (cdxady - adxcdy) + cdz * (adxbdy - bdxady);
    let permanent = (bdxcdy.abs() + cdxbdy.abs()) * adz.abs()
        + (cdxady.abs() + adxcdy.abs()) * bdz.abs()
        + (adxbdy.abs() + bdxady.abs()) * cdz.abs();
    let err_bound = 7.771_561_172_376_103e-16 * permanent;
    if det.abs() >= err_bound {
        return det;
    }

    // Exact Shewchuk expansion fallback for 3x3 determinant
    let diff = |u: f64, v: f64| {
        let (h, l) = two_diff(u, v);
        pair_expansion(h, l)
    };
    let eax = diff(a.x, d.x);
    let ebx = diff(b.x, d.x);
    let ecx = diff(c.x, d.x);
    let eay = diff(a.y, d.y);
    let eby = diff(b.y, d.y);
    let ecy = diff(c.y, d.y);
    let eaz = diff(a.z, d.z);
    let ebz = diff(b.z, d.z);
    let ecz = diff(c.z, d.z);

    let minor = |u1: &[f64], v2: &[f64], u2: &[f64], v1: &[f64]| {
        let p1 = expansion_mul(u1, v2);
        let mut p2 = expansion_mul(u2, v1);
        negate_expansion(&mut p2);
        expansion_sum(&p1, &p2)
    };

    let t1 = expansion_mul(&eaz, &minor(&ebx, &ecy, &ecx, &eby));
    let t2 = expansion_mul(&ebz, &minor(&ecx, &eay, &eax, &ecy));
    let t3 = expansion_mul(&ecz, &minor(&eax, &eby, &ebx, &eay));

    let total = expansion_sum(&expansion_sum(&t1, &t2), &t3);
    expansion_sign_estimate(&total)
}

/// Adaptive exact 2D incircle predicate (Shewchuk):
/// returns `> 0` if `d` lies strictly inside the CCW circumcircle of `(a, b, c)`, `< 0` outside, `0` cocircular.
pub fn incircle_2d(a: DVec2, b: DVec2, c: DVec2, d: DVec2) -> f64 {
    let adx = a.x - d.x;
    let ady = a.y - d.y;
    let bdx = b.x - d.x;
    let bdy = b.y - d.y;
    let cdx = c.x - d.x;
    let cdy = c.y - d.y;

    let bdxcdy = bdx * cdy;
    let cdxbdy = cdx * bdy;
    let alift = adx * adx + ady * ady;

    let cdxady = cdx * ady;
    let adxcdy = adx * cdy;
    let blift = bdx * bdx + bdy * bdy;

    let adxbdy = adx * bdy;
    let bdxady = bdx * ady;
    let clift = cdx * cdx + cdy * cdy;

    let det = alift * (bdxcdy - cdxbdy) + blift * (cdxady - adxcdy) + clift * (adxbdy - bdxady);
    let permanent = (bdxcdy.abs() + cdxbdy.abs()) * alift
        + (cdxady.abs() + adxcdy.abs()) * blift
        + (adxbdy.abs() + bdxady.abs()) * clift;
    let err_bound = 1.110_223_024_625_156_5e-15 * permanent;
    if det.abs() >= err_bound {
        return det;
    }

    let diff = |u: f64, v: f64| {
        let (h, l) = two_diff(u, v);
        pair_expansion(h, l)
    };
    let eax = diff(a.x, d.x);
    let eay = diff(a.y, d.y);
    let ebx = diff(b.x, d.x);
    let eby = diff(b.y, d.y);
    let ecx = diff(c.x, d.x);
    let ecy = diff(c.y, d.y);

    let lift = |x: &[f64], y: &[f64]| expansion_sum(&expansion_mul(x, x), &expansion_mul(y, y));
    let minor = |u1: &[f64], v2: &[f64], u2: &[f64], v1: &[f64]| {
        let p1 = expansion_mul(u1, v2);
        let mut p2 = expansion_mul(u2, v1);
        negate_expansion(&mut p2);
        expansion_sum(&p1, &p2)
    };

    let t1 = expansion_mul(&lift(&eax, &eay), &minor(&ebx, &ecy, &ecx, &eby));
    let t2 = expansion_mul(&lift(&ebx, &eby), &minor(&ecx, &eay, &eax, &ecy));
    let t3 = expansion_mul(&lift(&ecx, &ecy), &minor(&eax, &eby, &ebx, &eay));
    let total = expansion_sum(&expansion_sum(&t1, &t2), &t3);
    expansion_sign_estimate(&total)
}

/// Adaptive exact 3D insphere predicate (Shewchuk):
/// given positively oriented tetrahedron `(a, b, c, d)` (`orient_3d(a, b, c, d) > 0`),
/// returns `> 0` if `e` lies strictly INSIDE the circumsphere of `(a, b, c, d)`,
/// `< 0` if strictly OUTSIDE, and `0.0` if strictly cospherical.
pub fn insphere_3d(a: DVec3, b: DVec3, c: DVec3, d: DVec3, e: DVec3) -> f64 {
    let aex = a.x - e.x;
    let bex = b.x - e.x;
    let cex = c.x - e.x;
    let dex = d.x - e.x;
    let aey = a.y - e.y;
    let bey = b.y - e.y;
    let cey = c.y - e.y;
    let dey = d.y - e.y;
    let aez = a.z - e.z;
    let bez = b.z - e.z;
    let cez = c.z - e.z;
    let dez = d.z - e.z;

    let ab = aex * bey - bex * aey;
    let bc = bex * cey - cex * bey;
    let cd = cex * dey - dex * cey;
    let da = dex * aey - aex * dey;
    let ac = aex * cey - cex * aey;
    let bd = bex * dey - dex * bey;

    let alift = aex * aex + aey * aey + aez * aez;
    let blift = bex * bex + bey * bey + bez * bez;
    let clift = cex * cex + cey * cey + cez * cez;
    let dlift = dex * dex + dey * dey + dez * dez;

    let cd_zl = cez * dlift - clift * dez;
    let bd_zl = bez * dlift - blift * dez;
    let bc_zl = bez * clift - blift * cez;
    let ad_zl = aez * dlift - alift * dez;
    let ac_zl = aez * clift - alift * cez;
    let ab_zl = aez * blift - alift * bez;

    let det = ab * cd_zl - ac * bd_zl - da * bc_zl + bc * ad_zl - bd * ac_zl + cd * ab_zl;

    // Conservative Shewchuk fast-filter error bound (falls back to exact expansion whenever close to 0)
    let ab_p = (aex * bey).abs() + (bex * aey).abs();
    let bc_p = (bex * cey).abs() + (cex * bey).abs();
    let cd_p = (cex * dey).abs() + (dex * cey).abs();
    let da_p = (dex * aey).abs() + (aex * dey).abs();
    let ac_p = (aex * cey).abs() + (cex * aey).abs();
    let bd_p = (bex * dey).abs() + (dex * bey).abs();

    let permanent = ab_p * ((cez * dlift).abs() + (clift * dez).abs())
        + ac_p * ((bez * dlift).abs() + (blift * dez).abs())
        + da_p * ((bez * clift).abs() + (blift * cez).abs())
        + bc_p * ((aez * dlift).abs() + (alift * dez).abs())
        + bd_p * ((aez * clift).abs() + (alift * cez).abs())
        + cd_p * ((aez * blift).abs() + (alift * bez).abs());
    let err_bound = 1.8e-14 * permanent;
    if det.abs() >= err_bound {
        return det;
    }

    // Full exact Shewchuk expansion Laplace expansion (zero rounding error!)
    let diff = |u: f64, v: f64| {
        let (h, l) = two_diff(u, v);
        pair_expansion(h, l)
    };
    let eax = diff(a.x, e.x);
    let ebx = diff(b.x, e.x);
    let ecx = diff(c.x, e.x);
    let edx = diff(d.x, e.x);
    let eay = diff(a.y, e.y);
    let eby = diff(b.y, e.y);
    let ecy = diff(c.y, e.y);
    let edy = diff(d.y, e.y);
    let eaz = diff(a.z, e.z);
    let ebz = diff(b.z, e.z);
    let ecz = diff(c.z, e.z);
    let edz = diff(d.z, e.z);

    let lift3 = |x: &[f64], y: &[f64], z: &[f64]| {
        expansion_sum(
            &expansion_sum(&expansion_mul(x, x), &expansion_mul(y, y)),
            &expansion_mul(z, z),
        )
    };
    let eal = lift3(&eax, &eay, &eaz);
    let ebl = lift3(&ebx, &eby, &ebz);
    let ecl = lift3(&ecx, &ecy, &ecz);
    let edl = lift3(&edx, &edy, &edz);

    let minor = |u1: &[f64], v2: &[f64], u2: &[f64], v1: &[f64]| {
        let p1 = expansion_mul(u1, v2);
        let mut p2 = expansion_mul(u2, v1);
        negate_expansion(&mut p2);
        expansion_sum(&p1, &p2)
    };

    let t1 = expansion_mul(&minor(&eax, &eby, &ebx, &eay), &minor(&ecz, &edl, &ecl, &edz));
    let mut t2 = expansion_mul(&minor(&eax, &ecy, &ecx, &eay), &minor(&ebz, &edl, &ebl, &edz));
    negate_expansion(&mut t2);
    let t3 = expansion_mul(&minor(&eax, &edy, &edx, &eay), &minor(&ebz, &ecl, &ebl, &ecz));
    let t4 = expansion_mul(&minor(&ebx, &ecy, &ecx, &eby), &minor(&eaz, &edl, &eal, &edz));
    let mut t5 = expansion_mul(&minor(&ebx, &edy, &edx, &eby), &minor(&eaz, &ecl, &eal, &ecz));
    negate_expansion(&mut t5);
    let t6 = expansion_mul(&minor(&ecx, &edy, &edx, &ecy), &minor(&eaz, &ebl, &eal, &ebz));

    let s1 = expansion_sum(&t1, &t2);
    let s2 = expansion_sum(&t3, &t4);
    let s3 = expansion_sum(&t5, &t6);
    let total = expansion_sum(&expansion_sum(&s1, &s2), &s3);
    expansion_sign_estimate(&total)
}

/// Exact point-in-tetrahedron predicate using adaptive [`orient_3d`]: returns `true` iff `p` lies
/// inside or on the boundary of tetrahedron `(a, b, c, d)` (independent of vertex orientation).
pub fn point_in_tet_exact(p: DVec3, a: DVec3, b: DVec3, c: DVec3, d: DVec3) -> bool {
    let base = orient_3d(a, b, c, d);
    if base == 0.0 {
        return false;
    }
    let s = base.signum();
    orient_3d(p, b, c, d) * s >= 0.0
        && orient_3d(a, p, c, d) * s >= 0.0
        && orient_3d(a, b, p, d) * s >= 0.0
        && orient_3d(a, b, c, p) * s >= 0.0
}

/// Exact 2D proper segment intersection test using adaptive [`orient_2d`].
pub fn segments_intersect_2d_exact(a: DVec2, b: DVec2, c: DVec2, d: DVec2) -> bool {
    let o1 = orient_2d(a, b, c);
    let o2 = orient_2d(a, b, d);
    let o3 = orient_2d(c, d, a);
    let o4 = orient_2d(c, d, b);
    (o1 * o2 < 0.0) && (o3 * o4 < 0.0)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn exact_orient_2d_resolves_near_collinear() {
        let a = DVec2::new(0.0, 0.0);
        let b = DVec2::new(1.0, 1.0);
        let c = DVec2::new(2.0, 2.0 + 1.0e-15);
        assert!(orient_2d(a, b, c) > 0.0);
    }

    #[test]
    fn exact_orient_2d_collinear_is_zero() {
        let a = DVec2::new(0.0, 0.0);
        let b = DVec2::new(1.5, 3.0);
        let c = DVec2::new(4.5, 9.0);
        assert_eq!(orient_2d(a, b, c), 0.0);
    }

    #[test]
    fn exact_orient_3d_resolves_near_coplanar_and_exact_coplanar() {
        // Plane x + y + z = 1e6; naive f64 suffers catastrophic cancellation at 1e-10 perturbation
        let big = 1.0e6;
        let a = DVec3::new(big, 0.0, 0.0);
        let b = DVec3::new(0.0, big, 0.0);
        let c = DVec3::new(0.0, 0.0, big);
        let on_plane = DVec3::new(big * 0.25, big * 0.25, big * 0.5);
        assert_eq!(orient_3d(a, b, c, on_plane), 0.0);

        // Perturb slightly below/above plane
        let below = DVec3::new(big * 0.25, big * 0.25, big * 0.5 - 1e-10);
        let above = DVec3::new(big * 0.25, big * 0.25, big * 0.5 + 1e-10);
        assert!(orient_3d(a, b, c, below) > 0.0);
        assert!(orient_3d(a, b, c, above) < 0.0);
    }

    #[test]
    fn exact_incircle_2d_resolves_cocircular_and_perturbed() {
        let a = DVec2::new(1.0, 0.0);
        let b = DVec2::new(0.0, 1.0);
        let c = DVec2::new(-1.0, 0.0);
        assert_eq!(incircle_2d(a, b, c, DVec2::new(0.0, -1.0)), 0.0);
        assert!(incircle_2d(a, b, c, DVec2::new(0.0, -1.0 + 1e-15)) > 0.0);
        assert!(incircle_2d(a, b, c, DVec2::new(0.0, -1.0 - 1e-15)) < 0.0);
    }

    #[test]
    fn exact_insphere_3d_resolves_cospherical_and_1e14_perturbations() {
        let a = DVec3::new(1.0, 0.0, 0.0);
        let b = DVec3::new(0.0, 1.0, 0.0);
        let c = DVec3::new(0.0, 0.0, 1.0);
        let d = DVec3::new(0.0, 0.0, -1.0);
        assert!(orient_3d(a, b, c, d) > 0.0);

        // Exact point on unit sphere (-1, 0, 0) -> strictly 0.0
        assert_eq!(insphere_3d(a, b, c, d, DVec3::new(-1.0, 0.0, 0.0)), 0.0);
        // Perturbed 1e-14 inside vs outside
        assert!(insphere_3d(a, b, c, d, DVec3::new(-1.0 + 1e-14, 0.0, 0.0)) > 0.0);
        assert!(insphere_3d(a, b, c, d, DVec3::new(-1.0 - 1e-14, 0.0, 0.0)) < 0.0);
        // Point inside tetrahedron
        assert!(point_in_tet_exact(DVec3::new(0.1, 0.1, 0.0), a, b, c, d));
        assert!(!point_in_tet_exact(DVec3::new(2.0, 0.0, 0.0), a, b, c, d));
    }
}
