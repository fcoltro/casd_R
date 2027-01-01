//! Exact geometric predicates (`orient_2d`, `incircle_2d`)
//! with proven fast-tier range guards and exact arbitrary-precision [`Dyadic`] fallback.
//!
//! # Filter cascade
//!
//! 1. **Non-finite guard:** any `NaN` or `±∞` coordinate immediately returns
//!    `Err(Undecided::NonFinite)` (or `f64::NAN` for the `f64` wrappers).
//! 2. **Proven fast-tier range check:** every coordinate must be `0.0` or satisfy
//!    `2^LO <= |x| < 2^HI`, derived so that neither the floating-point filter nor
//!    Shewchuk's expansion tier can ever overflow or underflow:
//!    - `orient_2d` (degree 2): `LO = -432, HI = 506`
//!    - `incircle_2d` (degree 4): `LO = -190, HI = 252`
//! 3. **In-range fast path:** IEEE-754 static error-bound filter (`|det| > err_bound`),
//!    escalating to Shewchuk expansions when near-degenerate.
//! 4. **Out-of-range exact path:** exact [`Dyadic`] determinant, provably exact for every
//!    finite `f64` including subnormals (`5e-324`) mixed with `1e308`.

use crate::exact::dyadic::{Dyadic, Sign, Undecided};
use crate::vectors::vec::DVec2;

/// Returns `true` iff `x == 0.0` or `2^lo <= |x| < 2^hi` (using biased IEEE-754 exponent).
#[inline]
fn in_safe_range(x: f64, lo_exp: i32, hi_exp: i32) -> bool {
    if x == 0.0 {
        return true;
    }
    let biased = ((x.to_bits() >> 52) & 0x7ff) as i32;
    let exp = biased - 1023;
    biased != 0 && exp >= lo_exp && exp < hi_exp
}

#[inline]
fn all_finite(coords: &[f64]) -> bool {
    coords.iter().all(|c| c.is_finite())
}

#[inline]
fn all_in_range(coords: &[f64], lo_exp: i32, hi_exp: i32) -> bool {
    coords.iter().all(|&c| in_safe_range(c, lo_exp, hi_exp))
}

#[inline]
fn f64_to_sign(v: f64) -> Sign {
    if v > 0.0 {
        Sign::Positive
    } else if v < 0.0 {
        Sign::Negative
    } else {
        Sign::Zero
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

/// Error-free transformation: `a * b = p + e` exactly using FMA.
#[inline]
fn two_prod(a: f64, b: f64) -> (f64, f64) {
    let p = a * b;
    let e = a.mul_add(b, -p);
    (p, e)
}

#[inline]
fn pair_expansion(hi: f64, lo: f64) -> Vec<f64> {
    match (lo != 0.0, hi != 0.0) {
        (true, true) => vec![lo, hi],
        (true, false) => vec![lo],
        (false, true) => vec![hi],
        (false, false) => Vec::new(),
    }
}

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

fn expansion_mul(e1: &[f64], e2: &[f64]) -> Vec<f64> {
    let mut acc = Vec::new();
    for &b in e2 {
        let term = scale_expansion(e1, b);
        acc = expansion_sum(&acc, &term);
    }
    acc
}

fn negate_expansion(e: &mut [f64]) {
    for v in e {
        *v = -*v;
    }
}

#[inline]
fn expansion_sign_estimate(e: &[f64]) -> f64 {
    e.last().copied().unwrap_or(0.0)
}

#[inline]
fn d_from(x: f64) -> Dyadic {
    Dyadic::from_f64(x).expect("finite input checked prior to Dyadic lift")
}

fn orient_2d_dyadic(a: DVec2, b: DVec2, c: DVec2) -> Sign {
    let ax = d_from(a.x).minus(&d_from(c.x));
    let ay = d_from(a.y).minus(&d_from(c.y));
    let bx = d_from(b.x).minus(&d_from(c.x));
    let by = d_from(b.y).minus(&d_from(c.y));
    ax.times(&by).minus(&ay.times(&bx)).sign()
}

fn incircle_2d_dyadic(a: DVec2, b: DVec2, c: DVec2, d: DVec2) -> Sign {
    let dx = d_from(d.x);
    let dy = d_from(d.y);
    let adx = d_from(a.x).minus(&dx);
    let ady = d_from(a.y).minus(&dy);
    let bdx = d_from(b.x).minus(&dx);
    let bdy = d_from(b.y).minus(&dy);
    let cdx = d_from(c.x).minus(&dx);
    let cdy = d_from(c.y).minus(&dy);

    let alift = adx.times(&adx).plus(&ady.times(&ady));
    let blift = bdx.times(&bdx).plus(&bdy.times(&bdy));
    let clift = cdx.times(&cdx).plus(&cdy.times(&cdy));

    let m1 = bdx.times(&cdy).minus(&cdx.times(&bdy));
    let m2 = cdx.times(&ady).minus(&adx.times(&cdy));
    let m3 = adx.times(&bdy).minus(&bdx.times(&ady));

    alift
        .times(&m1)
        .plus(&blift.times(&m2))
        .plus(&clift.times(&m3))
        .sign()
}

/// Exact 2D orientation sign: `Positive` if `(a, b, c)` is CCW, `Negative` if CW, `Zero` if collinear.
/// Provably exact for every finite `f64` input; returns `Err(Undecided::NonFinite)` otherwise.
pub fn orient_2d_sign(a: DVec2, b: DVec2, c: DVec2) -> Result<Sign, Undecided> {
    let coords = [a.x, a.y, b.x, b.y, c.x, c.y];
    if !all_finite(&coords) {
        return Err(Undecided::NonFinite);
    }
    if !all_in_range(&coords, -432, 506) {
        return Ok(orient_2d_dyadic(a, b, c));
    }

    let det_left = (a.x - c.x) * (b.y - c.y);
    let det_right = (a.y - c.y) * (b.x - c.x);
    let det = det_left - det_right;
    let det_sum = det_left.abs() + det_right.abs();
    let err_bound = 3.330_669_073_875_471_6e-16 * det_sum;
    if det.abs() > err_bound {
        return Ok(f64_to_sign(det));
    }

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
    Ok(f64_to_sign(expansion_sign_estimate(&total)))
}

/// Adaptive exact 2D orientation predicate (Shewchuk + exact [`Dyadic`] fallback):
/// returns `> 0` if `(a, b, c)` is CCW, `< 0` if CW, `0.0` if collinear, `NaN` if non-finite.
pub fn orient_2d(a: DVec2, b: DVec2, c: DVec2) -> f64 {
    let coords = [a.x, a.y, b.x, b.y, c.x, c.y];
    if !all_finite(&coords) {
        return f64::NAN;
    }
    if !all_in_range(&coords, -432, 506) {
        return orient_2d_dyadic(a, b, c).to_f64();
    }

    let det_left = (a.x - c.x) * (b.y - c.y);
    let det_right = (a.y - c.y) * (b.x - c.x);
    let det = det_left - det_right;
    let det_sum = det_left.abs() + det_right.abs();
    let err_bound = 3.330_669_073_875_471_6e-16 * det_sum;
    if det.abs() > err_bound {
        return det;
    }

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

/// Exact 2D incircle sign: `Positive` if `d` is inside CCW circle `(a, b, c)`.
/// Provably exact for every finite `f64` input; returns `Err(Undecided::NonFinite)` otherwise.
pub fn incircle_2d_sign(a: DVec2, b: DVec2, c: DVec2, d: DVec2) -> Result<Sign, Undecided> {
    let coords = [a.x, a.y, b.x, b.y, c.x, c.y, d.x, d.y];
    if !all_finite(&coords) {
        return Err(Undecided::NonFinite);
    }
    if !all_in_range(&coords, -190, 252) {
        return Ok(incircle_2d_dyadic(a, b, c, d));
    }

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
    if det.abs() > err_bound {
        return Ok(f64_to_sign(det));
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
    Ok(f64_to_sign(expansion_sign_estimate(&total)))
}

/// Adaptive exact 2D incircle predicate (exact for all finite `f64`).
pub fn incircle_2d(a: DVec2, b: DVec2, c: DVec2, d: DVec2) -> f64 {
    let coords = [a.x, a.y, b.x, b.y, c.x, c.y, d.x, d.y];
    if !all_finite(&coords) {
        return f64::NAN;
    }
    if !all_in_range(&coords, -190, 252) {
        return incircle_2d_dyadic(a, b, c, d).to_f64();
    }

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
    if det.abs() > err_bound {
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
    fn exact_incircle_2d_resolves_cocircular_and_perturbed() {
        let a = DVec2::new(1.0, 0.0);
        let b = DVec2::new(0.0, 1.0);
        let c = DVec2::new(-1.0, 0.0);
        assert_eq!(incircle_2d(a, b, c, DVec2::new(0.0, -1.0)), 0.0);
        assert!(incircle_2d(a, b, c, DVec2::new(0.0, -1.0 + 1e-15)) > 0.0);
        assert!(incircle_2d(a, b, c, DVec2::new(0.0, -1.0 - 1e-15)) < 0.0);
    }

    #[test]
    fn extreme_scale_and_non_finite_predicates_are_exact() {
        // Underflow scale where unguarded Shewchuk expansion returns false Zero (2^-540)
        let s = crate::exact::detmath::ldexp(1.0, -540);
        assert_eq!(
            orient_2d_sign(DVec2::ZERO, DVec2::new(s, 0.0), DVec2::new(0.0, s)),
            Ok(Sign::Positive)
        );
        // Subnormal scale (5e-324)
        let sub = f64::from_bits(1);
        assert_eq!(
            orient_2d_sign(DVec2::ZERO, DVec2::new(sub, 0.0), DVec2::new(0.0, sub)),
            Ok(Sign::Positive)
        );
        // Mixed 1e300 and 1e-300
        assert_eq!(
            orient_2d_sign(
                DVec2::ZERO,
                DVec2::new(1e300, 0.0),
                DVec2::new(1e300, 1e-300)
            ),
            Ok(Sign::Positive)
        );
        // Non-finite input must never produce a sign
        let ux = DVec2::new(1.0, 0.0);
        let uy = DVec2::new(0.0, 1.0);
        assert_eq!(
            orient_2d_sign(DVec2::new(f64::NAN, 0.0), ux, uy),
            Err(Undecided::NonFinite)
        );
        assert!(orient_2d(DVec2::new(f64::INFINITY, 0.0), ux, uy).is_nan());
    }
}
