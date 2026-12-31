//! Exact geometric predicates (`orient_2d`, `orient_3d`, `incircle_2d`, `insphere_3d`)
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
//!    - `orient_3d` (degree 3): `LO = -271, HI = 337`
//!    - `incircle_2d` (degree 4): `LO = -190, HI = 252`
//!    - `insphere_3d` (degree 5): `LO = -141, HI = 200`
//! 3. **In-range fast path:** IEEE-754 static error-bound filter (`|det| > err_bound`),
//!    escalating to Shewchuk expansions when near-degenerate.
//! 4. **Out-of-range exact path:** exact [`Dyadic`] determinant, provably exact for every
//!    finite `f64` including subnormals (`5e-324`) mixed with `1e308`.

use crate::dyadic::{Dyadic, Sign, Undecided};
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

fn orient_3d_dyadic(a: DVec3, b: DVec3, c: DVec3, d: DVec3) -> Sign {
    let dx = d_from(d.x);
    let dy = d_from(d.y);
    let dz = d_from(d.z);
    let adx = d_from(a.x).minus(&dx);
    let bdx = d_from(b.x).minus(&dx);
    let cdx = d_from(c.x).minus(&dx);
    let ady = d_from(a.y).minus(&dy);
    let bdy = d_from(b.y).minus(&dy);
    let cdy = d_from(c.y).minus(&dy);
    let adz = d_from(a.z).minus(&dz);
    let bdz = d_from(b.z).minus(&dz);
    let cdz = d_from(c.z).minus(&dz);

    let m1 = bdx.times(&cdy).minus(&cdx.times(&bdy));
    let m2 = cdx.times(&ady).minus(&adx.times(&cdy));
    let m3 = adx.times(&bdy).minus(&bdx.times(&ady));
    adz.times(&m1)
        .plus(&bdz.times(&m2))
        .plus(&cdz.times(&m3))
        .sign()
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

fn insphere_3d_dyadic(a: DVec3, b: DVec3, c: DVec3, d: DVec3, e: DVec3) -> Sign {
    let ex = d_from(e.x);
    let ey = d_from(e.y);
    let ez = d_from(e.z);

    let aex = d_from(a.x).minus(&ex);
    let bex = d_from(b.x).minus(&ex);
    let cex = d_from(c.x).minus(&ex);
    let dex = d_from(d.x).minus(&ex);

    let aey = d_from(a.y).minus(&ey);
    let bey = d_from(b.y).minus(&ey);
    let cey = d_from(c.y).minus(&ey);
    let dey = d_from(d.y).minus(&ey);

    let aez = d_from(a.z).minus(&ez);
    let bez = d_from(b.z).minus(&ez);
    let cez = d_from(c.z).minus(&ez);
    let dez = d_from(d.z).minus(&ez);

    let lift = |x: &Dyadic, y: &Dyadic, z: &Dyadic| x.times(x).plus(&y.times(y)).plus(&z.times(z));
    let alift = lift(&aex, &aey, &aez);
    let blift = lift(&bex, &bey, &bez);
    let clift = lift(&cex, &cey, &cez);
    let dlift = lift(&dex, &dey, &dez);

    let minor = |u1: &Dyadic, v2: &Dyadic, u2: &Dyadic, v1: &Dyadic| {
        u1.times(v2).minus(&u2.times(v1))
    };

    let t1 = minor(&aex, &bey, &bex, &aey).times(&minor(&cez, &dlift, &clift, &dez));
    let t2 = minor(&aex, &cey, &cex, &aey).times(&minor(&bez, &dlift, &blift, &dez));
    let t3 = minor(&aex, &dey, &dex, &aey).times(&minor(&bez, &clift, &blift, &cez));
    let t4 = minor(&bex, &cey, &cex, &bey).times(&minor(&aez, &dlift, &alift, &dez));
    let t5 = minor(&bex, &dey, &dex, &bey).times(&minor(&aez, &clift, &alift, &cez));
    let t6 = minor(&cex, &dey, &dex, &cey).times(&minor(&aez, &blift, &alift, &bez));

    t1.minus(&t2)
        .plus(&t3)
        .plus(&t4)
        .minus(&t5)
        .plus(&t6)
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

/// Exact 3D orientation sign (`det([a-d, b-d, c-d])`).
/// Provably exact for every finite `f64` input; returns `Err(Undecided::NonFinite)` otherwise.
pub fn orient_3d_sign(a: DVec3, b: DVec3, c: DVec3, d: DVec3) -> Result<Sign, Undecided> {
    let coords = [a.x, a.y, a.z, b.x, b.y, b.z, c.x, c.y, c.z, d.x, d.y, d.z];
    if !all_finite(&coords) {
        return Err(Undecided::NonFinite);
    }
    if !all_in_range(&coords, -271, 337) {
        return Ok(orient_3d_dyadic(a, b, c, d));
    }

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
    if det.abs() > err_bound {
        return Ok(f64_to_sign(det));
    }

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
    Ok(f64_to_sign(expansion_sign_estimate(&total)))
}

/// Adaptive exact 3D orientation predicate (`det([a-d, b-d, c-d])`, exact for all finite `f64`).
pub fn orient_3d(a: DVec3, b: DVec3, c: DVec3, d: DVec3) -> f64 {
    let coords = [a.x, a.y, a.z, b.x, b.y, b.z, c.x, c.y, c.z, d.x, d.y, d.z];
    if !all_finite(&coords) {
        return f64::NAN;
    }
    if !all_in_range(&coords, -271, 337) {
        return orient_3d_dyadic(a, b, c, d).to_f64();
    }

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
    if det.abs() > err_bound {
        return det;
    }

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

/// Exact 3D insphere sign: given `orient_3d(a, b, c, d) > 0`, `Positive` iff `e` lies strictly
/// inside the circumsphere of `(a, b, c, d)`.
/// Provably exact for every finite `f64` input; returns `Err(Undecided::NonFinite)` otherwise.
pub fn insphere_3d_sign(
    a: DVec3,
    b: DVec3,
    c: DVec3,
    d: DVec3,
    e: DVec3,
) -> Result<Sign, Undecided> {
    let coords = [
        a.x, a.y, a.z, b.x, b.y, b.z, c.x, c.y, c.z, d.x, d.y, d.z, e.x, e.y, e.z,
    ];
    if !all_finite(&coords) {
        return Err(Undecided::NonFinite);
    }
    if !all_in_range(&coords, -141, 200) {
        return Ok(insphere_3d_dyadic(a, b, c, d, e));
    }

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
    if det.abs() > err_bound {
        return Ok(f64_to_sign(det));
    }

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
    Ok(f64_to_sign(expansion_sign_estimate(&total)))
}

/// Adaptive exact 3D insphere predicate (exact for all finite `f64`).
pub fn insphere_3d(a: DVec3, b: DVec3, c: DVec3, d: DVec3, e: DVec3) -> f64 {
    let coords = [
        a.x, a.y, a.z, b.x, b.y, b.z, c.x, c.y, c.z, d.x, d.y, d.z, e.x, e.y, e.z,
    ];
    if !all_finite(&coords) {
        return f64::NAN;
    }
    if !all_in_range(&coords, -141, 200) {
        return insphere_3d_dyadic(a, b, c, d, e).to_f64();
    }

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
    if det.abs() > err_bound {
        return det;
    }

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

/// Exact point-in-tetrahedron predicate using adaptive [`orient_3d_sign`]: returns `true` iff `p`
/// lies inside or on the boundary of non-degenerate tetrahedron `(a, b, c, d)`.
pub fn point_in_tet_exact(p: DVec3, a: DVec3, b: DVec3, c: DVec3, d: DVec3) -> bool {
    let Ok(base) = orient_3d_sign(a, b, c, d) else {
        return false;
    };
    if base == Sign::Zero {
        return false;
    }
    let ok_side = |s: Result<Sign, Undecided>| matches!(s, Ok(v) if v == Sign::Zero || v == base);
    ok_side(orient_3d_sign(p, b, c, d))
        && ok_side(orient_3d_sign(a, p, c, d))
        && ok_side(orient_3d_sign(a, b, p, d))
        && ok_side(orient_3d_sign(a, b, c, p))
}

/// Exact 2D proper segment intersection test using adaptive [`orient_2d_sign`].
pub fn segments_intersect_2d_exact(a: DVec2, b: DVec2, c: DVec2, d: DVec2) -> bool {
    let (Ok(o1), Ok(o2), Ok(o3), Ok(o4)) = (
        orient_2d_sign(a, b, c),
        orient_2d_sign(a, b, d),
        orient_2d_sign(c, d, a),
        orient_2d_sign(c, d, b),
    ) else {
        return false;
    };
    let opposite = |u: Sign, v: Sign| {
        matches!(
            (u, v),
            (Sign::Positive, Sign::Negative) | (Sign::Negative, Sign::Positive)
        )
    };
    opposite(o1, o2) && opposite(o3, o4)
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
        let big = 1.0e6;
        let a = DVec3::new(big, 0.0, 0.0);
        let b = DVec3::new(0.0, big, 0.0);
        let c = DVec3::new(0.0, 0.0, big);
        let on_plane = DVec3::new(big * 0.25, big * 0.25, big * 0.5);
        assert_eq!(orient_3d(a, b, c, on_plane), 0.0);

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

        assert_eq!(insphere_3d(a, b, c, d, DVec3::new(-1.0, 0.0, 0.0)), 0.0);
        assert!(insphere_3d(a, b, c, d, DVec3::new(-1.0 + 1e-14, 0.0, 0.0)) > 0.0);
        assert!(insphere_3d(a, b, c, d, DVec3::new(-1.0 - 1e-14, 0.0, 0.0)) < 0.0);
        assert!(point_in_tet_exact(DVec3::new(0.1, 0.1, 0.0), a, b, c, d));
        assert!(!point_in_tet_exact(DVec3::new(2.0, 0.0, 0.0), a, b, c, d));
    }

    #[test]
    fn extreme_scale_and_non_finite_predicates_are_exact() {
        // Underflow scale where unguarded Shewchuk expansion returns false Zero (2^-540)
        let s = crate::detmath::ldexp(1.0, -540);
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
            orient_2d_sign(DVec2::ZERO, DVec2::new(1e300, 0.0), DVec2::new(1e300, 1e-300)),
            Ok(Sign::Positive)
        );
        // 3D and insphere at extreme scales
        let s3 = crate::detmath::ldexp(1.0, -400);
        assert_eq!(
            orient_3d_sign(
                DVec3::new(s3, 0.0, 0.0),
                DVec3::new(0.0, s3, 0.0),
                DVec3::new(0.0, 0.0, s3),
                DVec3::ZERO,
            ),
            Ok(Sign::Positive)
        );
        let s5 = crate::detmath::ldexp(1.0, -300);
        assert_eq!(
            insphere_3d_sign(
                DVec3::new(s5, 0.0, 0.0),
                DVec3::new(0.0, s5, 0.0),
                DVec3::new(0.0, 0.0, s5),
                DVec3::new(0.0, 0.0, -s5),
                DVec3::ZERO,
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
