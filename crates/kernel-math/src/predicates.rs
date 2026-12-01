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
}
