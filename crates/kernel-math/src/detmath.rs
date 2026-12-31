//! Platform-independent deterministic elementary math and float helpers.
//!
//! Standard-library transcendental functions (`sin`, `cos`, `tan`, `atan`, `atan2`)
//! delegate to the host C runtime (`libm`), which can differ by 1 ULP across Linux,
//! Windows, and macOS. This module implements pure-Rust fdlibm + Payne–Hanek kernels
//! using only IEEE-754 `+ - * /`, `floor`, integer, and bit operations so every
//! target produces bit-identical results.
//!
//! Code ported from fdlibm carries this notice:
//! ```text
//! ====================================================
//! Copyright (C) 1993 by Sun Microsystems, Inc. All rights reserved.
//!
//! Developed at SunSoft, a Sun Microsystems, Inc. business.
//! Permission to use, copy, modify, and distribute this
//! software is freely granted, provided that this notice
//! is preserved.
//! ====================================================
//! ```

#![allow(clippy::excessive_precision)]

use std::f64::consts::{FRAC_2_PI, FRAC_PI_2, FRAC_PI_4, PI};

const SIGN_MASK: u64 = 1 << 63;
const FRACTION_MASK: u64 = (1 << 52) - 1;
const IMPLICIT_BIT: u64 = 1 << 52;
const EXPONENT_SPECIAL: i64 = 0x7ff;
const EXPONENT_HALF: i64 = 1022;

/// Largest `|x|` reduced by Cody–Waite (`rem_pio2_medium`): `2^20 * pi / 2`.
const REDUCE_LIMIT: f64 = 1_647_099.329_165_285_5;

const TWO24: f64 = 16_777_216.0;
const TWON24: f64 = 1.0 / TWO24;

/// First 1584 bits of `2/pi` in 24-bit digits.
const TWO_OVER_PI: [u32; 66] = [
    0xA2F983, 0x6E4E44, 0x1529FC, 0x2757D1, 0xF534DD, 0xC0DB62,
    0x95993C, 0x439041, 0xFE5163, 0xABDEBB, 0xC561B7, 0x246E3A,
    0x424DD2, 0xE00649, 0x2EEA09, 0xD1921C, 0xFE1DEB, 0x1CB129,
    0xA73EE8, 0x8235F5, 0x2EBB44, 0x84E99C, 0x7026B4, 0x5F7E41,
    0x3991D6, 0x398353, 0x39F49C, 0x845F8B, 0xBDF928, 0x3B1FF8,
    0x97FFDE, 0x05980F, 0xEF2F11, 0x8B5A0A, 0x6D1F6D, 0x367ECF,
    0x27CB09, 0xB74F46, 0x3F669E, 0x5FEA2D, 0x7527BA, 0xC7EBE5,
    0xF17B3D, 0x0739F7, 0x8A5292, 0xEA6BFB, 0x5FB11F, 0x8D5D08,
    0x560330, 0x46FC7B, 0x6BABF0, 0xCFBC20, 0x9AF436, 0x1DA9E3,
    0x91615E, 0xE61B08, 0x659985, 0x5F14A0, 0x68408D, 0xFFD880,
    0x4D7327, 0x310606, 0x1556CA, 0x73A8C9, 0x60E27B, 0xC08C6B,
];

const JK: usize = 4;
const PIO2: [f64; JK + 1] = [
    f64::from_bits(0x3FF9_21FB_4000_0000),
    f64::from_bits(0x3E74_442D_0000_0000),
    f64::from_bits(0x3CF8_4698_8000_0000),
    f64::from_bits(0x3B78_CC51_6000_0000),
    f64::from_bits(0x39F0_1B83_8000_0000),
];
const DIGITS: usize = 20;

/// Deterministic `min` (`b` if `b < a`, else `a`); propagates `NaN` in `a`.
#[inline]
pub fn cmin(a: f64, b: f64) -> f64 {
    if b < a { b } else { a }
}

/// Deterministic `max` (`b` if `a < b`, else `a`); propagates `NaN` in `a`.
#[inline]
pub fn cmax(a: f64, b: f64) -> f64 {
    if a < b { b } else { a }
}

/// Deterministic `clamp` (`lo` if `v < lo`, else `hi` if `hi < v`, else `v`).
#[inline]
pub fn cclamp(v: f64, lo: f64, hi: f64) -> f64 {
    if v < lo {
        lo
    } else if hi < v {
        hi
    } else {
        v
    }
}

/// Bit-exact `x * 2^e` with single round-to-nearest-even, including subnormals.
pub fn ldexp(x: f64, e: i32) -> f64 {
    let Some((significand, exponent)) = decompose(x) else {
        return x;
    };
    let sign = x.to_bits() & SIGN_MASK;
    let exponent = exponent + i64::from(e);

    if exponent >= EXPONENT_SPECIAL {
        return f64::from_bits(sign | f64::INFINITY.to_bits());
    }
    if exponent >= 1 {
        return f64::from_bits(sign | ((exponent as u64) << 52) | (significand & FRACTION_MASK));
    }

    let shift = 1 - exponent;
    if shift > 53 {
        return f64::from_bits(sign);
    }
    let half = 1u64 << (shift - 1);
    let dropped = significand & ((1u64 << shift) - 1);
    let mut kept = significand >> shift;
    if dropped > half || (dropped == half && kept & 1 == 1) {
        kept += 1;
    }
    f64::from_bits(sign | kept)
}

/// Splits `x` into `(m, e)` with `x == m * 2^e` and `0.5 <= |m| < 1`.
pub fn frexp(x: f64) -> (f64, i32) {
    let Some((significand, exponent)) = decompose(x) else {
        return (x, 0);
    };
    let sign = x.to_bits() & SIGN_MASK;
    let m = f64::from_bits(sign | ((EXPONENT_HALF as u64) << 52) | (significand & FRACTION_MASK));
    (m, (exponent - EXPONENT_HALF) as i32)
}

fn decompose(x: f64) -> Option<(u64, i64)> {
    let bits = x.to_bits();
    let exponent = ((bits >> 52) as i64) & EXPONENT_SPECIAL;
    let fraction = bits & FRACTION_MASK;
    match exponent {
        EXPONENT_SPECIAL => None,
        0 if fraction == 0 => None,
        0 => {
            let shift = fraction.leading_zeros() - 11;
            Some((fraction << shift, 1 - i64::from(shift)))
        }
        _ => Some((fraction | IMPLICIT_BIT, exponent)),
    }
}

#[inline]
fn high_word(x: f64) -> u32 {
    (x.to_bits() >> 32) as u32
}

#[inline]
fn biased_exponent(x: f64) -> i32 {
    ((x.to_bits() >> 52) & 0x7ff) as i32
}

fn kernel_sin(x: f64, y: f64) -> f64 {
    const S1: f64 = -1.66666666666666324348e-01;
    const S2: f64 = 8.33333333332248946124e-03;
    const S3: f64 = -1.98412698298579493134e-04;
    const S4: f64 = 2.75573137070700676789e-06;
    const S5: f64 = -2.50507602534068634195e-08;
    const S6: f64 = 1.58969099521155010221e-10;
    let z = x * x;
    let v = z * x;
    let r = S2 + z * (S3 + z * (S4 + z * (S5 + z * S6)));
    x - ((z * (0.5 * y - v * r) - y) - v * S1)
}

fn kernel_cos(x: f64, y: f64) -> f64 {
    const C1: f64 = 4.16666666666666019037e-02;
    const C2: f64 = -1.38888888888741095749e-03;
    const C3: f64 = 2.48015872894767294178e-05;
    const C4: f64 = -2.75573143513906633035e-07;
    const C5: f64 = 2.08757232129817482790e-09;
    const C6: f64 = -1.13596475577881948265e-11;
    let z = x * x;
    let w = z * z;
    let r = z * (C1 + z * (C2 + z * C3)) + w * w * (C4 + z * (C5 + z * C6));
    let hz = 0.5 * z;
    let v = 1.0 - hz;
    v + (((1.0 - v) - hz) + (z * r - x * y))
}

fn rem_pio2(x: f64) -> (i32, f64, f64) {
    if x.abs() <= REDUCE_LIMIT {
        rem_pio2_medium(x)
    } else {
        rem_pio2_large(x)
    }
}

fn rem_pio2_medium(x: f64) -> (i32, f64, f64) {
    const PIO2_1: f64 = 1.57079632673412561417e+00;
    const PIO2_1T: f64 = 6.07710050650619224932e-11;
    const PIO2_2: f64 = 6.07710050630396597660e-11;
    const PIO2_2T: f64 = 2.02226624879595063154e-21;
    const PIO2_3: f64 = 2.02226624871116645580e-21;
    const PIO2_3T: f64 = 8.47842766036889956997e-32;
    let t = x * FRAC_2_PI;
    let multiple = (t + if t >= 0.0 { 0.5 } else { -0.5 }) as i64 as f64;
    let n = multiple as i64 as i32;
    let mut r = x - multiple * PIO2_1;
    let mut w = multiple * PIO2_1T;
    let mut y0 = r - w;
    let j = biased_exponent(x);
    if j - biased_exponent(y0) > 16 {
        let mut s = r;
        w = multiple * PIO2_2;
        r = s - w;
        w = multiple * PIO2_2T - ((s - r) - w);
        y0 = r - w;
        if j - biased_exponent(y0) > 49 {
            s = r;
            w = multiple * PIO2_3;
            r = s - w;
            w = multiple * PIO2_3T - ((s - r) - w);
            y0 = r - w;
        }
    }
    let y1 = (r - y0) - w;
    (n, y0, y1)
}

fn rem_pio2_large(x: f64) -> (i32, f64, f64) {
    let e0 = biased_exponent(x) - (1023 + 23);
    let mut z = f64::from_bits((x.to_bits() & FRACTION_MASK) | ((1023 + 23) << 52));
    let mut tx = [0.0; 3];
    for digit in &mut tx[..2] {
        *digit = f64::from(z as i32);
        z = (z - *digit) * TWO24;
    }
    tx[2] = z;
    let mut nx = tx.len();
    while tx[nx - 1] == 0.0 {
        nx -= 1;
    }
    let (n, y0, y1) = kernel_rem_pio2(&tx[..nx], e0);
    if x < 0.0 { (-n, -y0, -y1) } else { (n, y0, y1) }
}

fn kernel_rem_pio2(tx: &[f64], e0: i32) -> (i32, f64, f64) {
    let jx = tx.len() - 1;
    let jv = ((e0 - 3) / 24).max(0);
    let mut q0 = e0 - 24 * (jv + 1);
    let jv = jv as usize;

    let mut f = [0.0; DIGITS];
    for (i, digit) in f.iter_mut().enumerate().take(jx + JK + 1) {
        if jv + i >= jx {
            *digit = f64::from(TWO_OVER_PI[jv + i - jx]);
        }
    }
    let product =
        |f: &[f64; DIGITS], i: usize| (0..=jx).fold(0.0, |sum, j| sum + tx[j] * f[jx + i - j]);
    let mut q = [0.0; DIGITS];
    for (i, digit) in q.iter_mut().enumerate().take(JK + 1) {
        *digit = product(&f, i);
    }

    let mut iq = [0i32; DIGITS];
    let mut jz = JK;
    let (n, half, mut z) = loop {
        let mut z = q[jz];
        for (i, j) in (1..=jz).rev().enumerate() {
            let carried = f64::from((TWON24 * z) as i32);
            iq[i] = (z - TWO24 * carried) as i32;
            z = q[j - 1] + carried;
        }

        z = ldexp(z, q0);
        z -= 8.0 * (z * 0.125).floor();
        let mut n = z as i32;
        z -= f64::from(n);
        let mut half = 0;
        if q0 > 0 {
            let i = iq[jz - 1] >> (24 - q0);
            n += i;
            iq[jz - 1] -= i << (24 - q0);
            half = iq[jz - 1] >> (23 - q0);
        } else if q0 == 0 {
            half = iq[jz - 1] >> 23;
        } else if z >= 0.5 {
            half = 2;
        }

        if half > 0 {
            n += 1;
            let mut borrow = false;
            for digit in &mut iq[..jz] {
                if borrow {
                    *digit = 0xff_ffff - *digit;
                } else if *digit != 0 {
                    borrow = true;
                    *digit = 0x100_0000 - *digit;
                }
            }
            match q0 {
                1 => iq[jz - 1] &= 0x7f_ffff,
                2 => iq[jz - 1] &= 0x3f_ffff,
                _ => {}
            }
            if half == 2 {
                z = 1.0 - z;
                if borrow {
                    z -= ldexp(1.0, q0);
                }
            }
        }

        if z == 0.0 && iq[JK..jz].iter().all(|&digit| digit == 0) {
            let mut more = 1;
            while iq[JK - more] == 0 {
                more += 1;
            }
            for i in jz + 1..=jz + more {
                f[jx + i] = f64::from(TWO_OVER_PI[jv + i]);
                q[i] = product(&f, i);
            }
            jz += more;
            continue;
        }
        break (n, half, z);
    };

    if z == 0.0 {
        jz -= 1;
        q0 -= 24;
        while iq[jz] == 0 {
            jz -= 1;
            q0 -= 24;
        }
    } else {
        z = ldexp(z, -q0);
        if z >= TWO24 {
            let carried = f64::from((TWON24 * z) as i32);
            iq[jz] = (z - TWO24 * carried) as i32;
            jz += 1;
            q0 += 24;
            iq[jz] = carried as i32;
        } else {
            iq[jz] = z as i32;
        }
    }

    let mut weight = ldexp(1.0, q0);
    for i in (0..=jz).rev() {
        q[i] = weight * f64::from(iq[i]);
        weight *= TWON24;
    }
    let mut fq = [0.0; DIGITS];
    for i in (0..=jz).rev() {
        fq[jz - i] = (0..=JK.min(jz - i)).fold(0.0, |sum, k| sum + PIO2[k] * q[i + k]);
    }
    let sum = (0..=jz).rev().fold(0.0, |sum, i| sum + fq[i]);
    let tail = (1..=jz).fold(fq[0] - sum, |tail, i| tail + fq[i]);
    if half == 0 {
        (n & 7, sum, tail)
    } else {
        (n & 7, -sum, -tail)
    }
}

#[allow(clippy::eq_op)]
fn not_finite(x: f64) -> f64 {
    x - x
}

/// Platform-independent `sin(x)` within 1 ULP.
pub fn det_sin(x: f64) -> f64 {
    if !x.is_finite() {
        return not_finite(x);
    }
    if x.abs() <= FRAC_PI_4 {
        return kernel_sin(x, 0.0);
    }
    let (n, y0, y1) = rem_pio2(x);
    match n & 3 {
        0 => kernel_sin(y0, y1),
        1 => kernel_cos(y0, y1),
        2 => -kernel_sin(y0, y1),
        _ => -kernel_cos(y0, y1),
    }
}

/// Platform-independent `cos(x)` within 1 ULP.
pub fn det_cos(x: f64) -> f64 {
    if !x.is_finite() {
        return not_finite(x);
    }
    if x.abs() <= FRAC_PI_4 {
        return kernel_cos(x, 0.0);
    }
    let (n, y0, y1) = rem_pio2(x);
    match n & 3 {
        0 => kernel_cos(y0, y1),
        1 => -kernel_sin(y0, y1),
        2 => -kernel_cos(y0, y1),
        _ => kernel_sin(y0, y1),
    }
}

/// Platform-independent `tan(x)` as `det_sin(x) / det_cos(x)`, within 3 ULP.
pub fn det_tan(x: f64) -> f64 {
    det_sin(x) / det_cos(x)
}

/// Platform-independent `atan(x)` within 1 ULP.
pub fn det_atan(x: f64) -> f64 {
    const ATAN_HI: [f64; 4] = [
        4.63647609000806093515e-01,
        FRAC_PI_4,
        9.82793723247329054082e-01,
        FRAC_PI_2,
    ];
    const ATAN_LO: [f64; 4] = [
        2.26987774529616870924e-17,
        3.06161699786838301793e-17,
        1.39033110312309984516e-17,
        6.12323399573676603587e-17,
    ];
    const AT: [f64; 11] = [
        3.33333333333329318027e-01,
        -1.99999999998764832476e-01,
        1.42857142725034663711e-01,
        -1.11111104054623557880e-01,
        9.09088713343650656196e-02,
        -7.69187620504482999495e-02,
        6.66107313738753120669e-02,
        -5.83357013379057348645e-02,
        4.97687799461593236017e-02,
        -3.65315727442169155270e-02,
        1.62858201153657823623e-02,
    ];
    let hx = high_word(x);
    let ix = hx & 0x7fff_ffff;
    let negative = (hx >> 31) != 0;
    if ix >= 0x4410_0000 {
        if x.is_nan() {
            return x + x;
        }
        let right_angle = ATAN_HI[3] + ATAN_LO[3];
        return if negative { -right_angle } else { right_angle };
    }
    let (id, x) = if ix < 0x3fdc_0000 {
        if ix < 0x3e40_0000 {
            return x;
        }
        (None, x)
    } else {
        let x = x.abs();
        let (id, x) = if ix < 0x3ff3_0000 {
            if ix < 0x3fe6_0000 {
                (0, (2.0 * x - 1.0) / (2.0 + x))
            } else {
                (1, (x - 1.0) / (x + 1.0))
            }
        } else if ix < 0x4003_8000 {
            (2, (x - 1.5) / (1.0 + 1.5 * x))
        } else {
            (3, -1.0 / x)
        };
        (Some(id), x)
    };
    let z = x * x;
    let w = z * z;
    let s1 = z * (AT[0] + w * (AT[2] + w * (AT[4] + w * (AT[6] + w * (AT[8] + w * AT[10])))));
    let s2 = w * (AT[1] + w * (AT[3] + w * (AT[5] + w * (AT[7] + w * AT[9]))));
    let Some(id) = id else {
        return x - x * (s1 + s2);
    };
    let r = ATAN_HI[id] - ((x * (s1 + s2) - ATAN_LO[id]) - x);
    if negative { -r } else { r }
}

/// Platform-independent `atan2(y, x)` within 2 ULP.
pub fn det_atan2(y: f64, x: f64) -> f64 {
    const PI_LO: f64 = 1.2246467991473531772e-16;
    if x.is_nan() || y.is_nan() {
        return x + y;
    }
    if x == 1.0 {
        return det_atan(y);
    }
    let hx = high_word(x);
    let hy = high_word(y);
    let m = ((hy >> 31) & 1) | ((hx >> 30) & 2);
    let y_negative = (hy >> 31) != 0;
    if y == 0.0 {
        return match m {
            0 | 1 => y,
            2 => PI,
            _ => -PI,
        };
    }
    if x == 0.0 {
        return if y_negative { -FRAC_PI_2 } else { FRAC_PI_2 };
    }
    if x.is_infinite() {
        if y.is_infinite() {
            return match m {
                0 => FRAC_PI_4,
                1 => -FRAC_PI_4,
                2 => 3.0 * FRAC_PI_4,
                _ => -3.0 * FRAC_PI_4,
            };
        }
        return match m {
            0 => 0.0,
            1 => -0.0,
            2 => PI,
            _ => -PI,
        };
    }
    if y.is_infinite() {
        return if y_negative { -FRAC_PI_2 } else { FRAC_PI_2 };
    }
    let k = ((hy & 0x7fff_ffff) >> 20) as i32 - ((hx & 0x7fff_ffff) >> 20) as i32;
    let mut quadrant = m;
    let z = if k > 60 {
        quadrant &= 1;
        FRAC_PI_2 + 0.5 * PI_LO
    } else if (hx >> 31) != 0 && k < -60 {
        0.0
    } else {
        det_atan((y / x).abs())
    };
    match quadrant {
        0 => z,
        1 => -z,
        2 => PI - (z - PI_LO),
        _ => (z - PI_LO) - PI,
    }
}

/// Platform-independent integer power `x^n` (handles `n == i32::MIN` without overflow).
pub fn det_ipow(x: f64, n: i32) -> f64 {
    let mut power = x;
    let mut remaining = n.unsigned_abs();
    let mut r = 1.0;
    while remaining > 0 {
        if remaining & 1 != 0 {
            r *= power;
        }
        remaining >>= 1;
        if remaining > 0 {
            power *= power;
        }
    }
    if n < 0 { 1.0 / r } else { r }
}

/// Nearest integer to `log2(x)`, decided exactly; `None` unless `x` is finite and positive.
pub fn det_round_log2(x: f64) -> Option<i32> {
    const BELOW_SQRT_HALF: f64 = 0.70710678118654746;
    let (m, e) = (x > 0.0 && x.is_finite()).then(|| frexp(x))?;
    Some(if m > BELOW_SQRT_HALF { e } else { e - 1 })
}

/// Smallest integer `k` with `2^k >= x`, decided exactly; `None` unless `x` is finite and positive.
pub fn det_ceil_log2(x: f64) -> Option<i32> {
    let (m, e) = (x > 0.0 && x.is_finite()).then(|| frexp(x))?;
    Some(if m == 0.5 { e - 1 } else { e })
}
