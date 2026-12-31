//! Exact arbitrary-precision dyadic numbers (`m * 2^e`) and exact sign types.
//!
//! Every finite `f64` is an exact dyadic number, and sums, differences, and products
//! of dyadic numbers are exact dyadics with zero rounding, overflow, or underflow.
//! This provides an exact mathematical fallback tier for geometric predicates and an
//! exact oracle for verifying outward-rounded interval arithmetic.

use std::cmp::Ordering;
use std::fmt;
use std::ops::{Add, Mul, Neg, Sub};

use crate::interval::Interval;

/// Exact sign of a real number.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum Sign {
    Negative,
    Zero,
    Positive,
}

impl Sign {
    /// Converts the sign to `-1.0`, `0.0`, or `1.0`.
    #[inline]
    pub const fn to_f64(self) -> f64 {
        match self {
            Self::Negative => -1.0,
            Self::Zero => 0.0,
            Self::Positive => 1.0,
        }
    }
}

impl Neg for Sign {
    type Output = Self;

    #[inline]
    fn neg(self) -> Self {
        match self {
            Self::Negative => Self::Positive,
            Self::Zero => Self::Zero,
            Self::Positive => Self::Negative,
        }
    }
}

/// Reason why a geometric predicate could not decide an exact sign.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum Undecided {
    /// At least one input coordinate was `NaN` or `±∞`.
    NonFinite,
}

impl fmt::Display for Undecided {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::NonFinite => f.write_str("undecided: non-finite input"),
        }
    }
}

impl std::error::Error for Undecided {}

/// An exact dyadic number `(-1)^negative * mag * 2^exp`.
///
/// Canonical representation:
/// - `mag` is little-endian 64-bit limbs, strictly odd (lowest bit set) with no zero high limb.
/// - Zero is represented uniquely as `negative = false`, `mag = []`, `exp = 0`.
#[derive(Clone, Debug, PartialEq, Eq, Hash)]
pub struct Dyadic {
    negative: bool,
    mag: Vec<u64>,
    exp: i64,
}

const FRACTION_MASK: u64 = (1 << 52) - 1;

impl Dyadic {
    /// Exact zero.
    #[inline]
    pub const fn zero() -> Self {
        Self {
            negative: false,
            mag: Vec::new(),
            exp: 0,
        }
    }

    /// Exact conversion from any finite `f64`. Returns `None` for `NaN` or `±∞`.
    /// Both `+0.0` and `-0.0` map to canonical unsigned zero.
    pub fn from_f64(x: f64) -> Option<Self> {
        if !x.is_finite() {
            return None;
        }
        let bits = x.to_bits();
        let biased = ((bits >> 52) & 0x7ff) as i64;
        let fraction = bits & FRACTION_MASK;
        let (significand, exp) = if biased == 0 {
            (fraction, -1074)
        } else {
            (fraction | (1 << 52), biased - 1075)
        };
        Some(Self::from_parts(bits >> 63 == 1, vec![significand], exp))
    }

    /// Exact conversion from `i128`.
    pub fn from_i128(v: i128) -> Self {
        let m = v.unsigned_abs();
        Self::from_parts(v < 0, vec![m as u64, (m >> 64) as u64], 0)
    }

    /// Converts to `i128` if the value is an exact integer within `[i128::MIN, i128::MAX]`.
    pub fn to_i128(&self) -> Option<i128> {
        if self.mag.is_empty() {
            return Some(0);
        }
        if self.exp < 0 || i128::from(bit_len(&self.mag)) + i128::from(self.exp) > 128 {
            return None;
        }
        let low = u128::from(self.mag[0]);
        let high = u128::from(self.mag.get(1).copied().unwrap_or(0));
        let m = (low | (high << 64)) << self.exp;
        if self.negative {
            (m <= 1 << 127).then(|| (m as i128).wrapping_neg())
        } else {
            i128::try_from(m).ok()
        }
    }

    /// Exact sign of the value.
    #[inline]
    pub fn sign(&self) -> Sign {
        if self.mag.is_empty() {
            Sign::Zero
        } else if self.negative {
            Sign::Negative
        } else {
            Sign::Positive
        }
    }

    /// Returns `true` iff this value is exact zero.
    #[inline]
    pub fn is_zero(&self) -> bool {
        self.mag.is_empty()
    }

    /// Tightest `f64` [`Interval`] enclosing this exact dyadic value.
    pub fn enclose(&self) -> Interval {
        if self.mag.is_empty() {
            return Interval::point(0.0);
        }
        let exp = i128::from(self.exp);
        let top = exp + i128::from(bit_len(&self.mag)) - 1;
        let (lo, hi) = if top > 1023 {
            (f64::MAX, f64::INFINITY)
        } else if top < -1074 {
            (0.0, f64::from_bits(1))
        } else {
            let q = (top - 52).max(-1074);
            if exp >= q {
                let x = double_from(self.mag[0] << (exp - q), q);
                (x, x)
            } else {
                let x = double_from(bits_from(&self.mag, (q - exp) as usize), q);
                (x, f64::from_bits(x.to_bits() + 1))
            }
        };
        if self.negative {
            Interval::new(-hi, if lo == 0.0 { 0.0 } else { -lo })
        } else {
            Interval::new(lo, hi)
        }
    }

    /// Exact sum `self + other`.
    pub fn plus(&self, other: &Self) -> Self {
        self.add_signed(other, false)
    }

    /// Exact difference `self - other`.
    pub fn minus(&self, other: &Self) -> Self {
        self.add_signed(other, true)
    }

    /// Exact product `self * other`.
    pub fn times(&self, other: &Self) -> Self {
        if self.mag.is_empty() || other.mag.is_empty() {
            return Self::zero();
        }
        let exp = self
            .exp
            .checked_add(other.exp)
            .expect("Dyadic::times: exponent overflow");
        let mut mag = mul_mag(&self.mag, &other.mag);
        trim(&mut mag);
        Self {
            negative: self.negative != other.negative,
            mag,
            exp,
        }
    }

    fn add_signed(&self, other: &Self, negate_other: bool) -> Self {
        let o_negative = other.negative != negate_other;
        if other.mag.is_empty() {
            return self.clone();
        }
        if self.mag.is_empty() {
            return Self {
                negative: o_negative,
                mag: other.mag.clone(),
                exp: other.exp,
            };
        }
        let exp = self.exp.min(other.exp);
        let shifted;
        let (a, b): (&[u64], &[u64]) = if self.exp == other.exp {
            (&self.mag, &other.mag)
        } else if self.exp == exp {
            shifted = shl(&other.mag, align(other.exp, exp));
            (&self.mag, &shifted)
        } else {
            shifted = shl(&self.mag, align(self.exp, exp));
            (&shifted, &other.mag)
        };
        let (negative, mag) = if self.negative == o_negative {
            (self.negative, add_mag(a, b))
        } else {
            match cmp_mag(a, b) {
                Ordering::Equal => return Self::zero(),
                Ordering::Greater => (self.negative, sub_mag(a, b)),
                Ordering::Less => (o_negative, sub_mag(b, a)),
            }
        };
        Self::from_parts(negative, mag, exp)
    }

    fn from_parts(negative: bool, mut mag: Vec<u64>, exp: i64) -> Self {
        trim(&mut mag);
        let Some(zero_limbs) = mag.iter().position(|&w| w != 0) else {
            return Self::zero();
        };
        let tz = zero_limbs * 64 + mag[zero_limbs].trailing_zeros() as usize;
        let exp = i64::try_from(i128::from(exp) + tz as i128).expect("Dyadic: exponent overflow");
        if tz > 0 {
            shr(&mut mag, tz);
        }
        Self { negative, mag, exp }
    }

    fn cmp_abs(&self, other: &Self) -> Ordering {
        let top_a = i128::from(self.exp) + i128::from(bit_len(&self.mag));
        let top_b = i128::from(other.exp) + i128::from(bit_len(&other.mag));
        if top_a != top_b {
            return top_a.cmp(&top_b);
        }
        match self.exp.cmp(&other.exp) {
            Ordering::Equal => cmp_mag(&self.mag, &other.mag),
            Ordering::Greater => cmp_mag(&shl(&self.mag, (self.exp - other.exp) as usize), &other.mag),
            Ordering::Less => cmp_mag(&self.mag, &shl(&other.mag, (other.exp - self.exp) as usize)),
        }
    }
}

impl Ord for Dyadic {
    fn cmp(&self, other: &Self) -> Ordering {
        let rank = |s: Sign| match s {
            Sign::Negative => -1,
            Sign::Zero => 0,
            Sign::Positive => 1,
        };
        let (sa, sb) = (rank(self.sign()), rank(other.sign()));
        if sa != sb || sa == 0 {
            return sa.cmp(&sb);
        }
        let abs = self.cmp_abs(other);
        if self.negative { abs.reverse() } else { abs }
    }
}

impl PartialOrd for Dyadic {
    fn partial_cmp(&self, other: &Self) -> Option<Ordering> {
        Some(self.cmp(other))
    }
}

impl Neg for &Dyadic {
    type Output = Dyadic;

    fn neg(self) -> Dyadic {
        -self.clone()
    }
}

impl Neg for Dyadic {
    type Output = Self;

    fn neg(mut self) -> Self {
        self.negative = !self.negative && !self.mag.is_empty();
        self
    }
}

impl Add for &Dyadic {
    type Output = Dyadic;

    fn add(self, rhs: Self) -> Dyadic {
        self.plus(rhs)
    }
}

impl Sub for &Dyadic {
    type Output = Dyadic;

    fn sub(self, rhs: Self) -> Dyadic {
        self.minus(rhs)
    }
}

impl Mul for &Dyadic {
    type Output = Dyadic;

    fn mul(self, rhs: Self) -> Dyadic {
        self.times(rhs)
    }
}

fn align(from: i64, to: i64) -> usize {
    usize::try_from(i128::from(from) - i128::from(to))
        .expect("Dyadic: exponents too far apart to align")
}

fn double_from(s: u64, q: i128) -> f64 {
    if s < 1 << 52 {
        debug_assert_eq!(q, -1074);
        f64::from_bits(s)
    } else {
        debug_assert!(s < 1 << 53 && (-1074..=971).contains(&q));
        f64::from_bits((((q + 1075) as u64) << 52) | (s & FRACTION_MASK))
    }
}

fn bits_from(mag: &[u64], shift: usize) -> u64 {
    let (limb, bit) = (shift / 64, shift % 64);
    let low = mag.get(limb).copied().unwrap_or(0) >> bit;
    let high = match (bit, mag.get(limb + 1)) {
        (0, _) | (_, None) => 0,
        (_, Some(&w)) => w << (64 - bit),
    };
    low | high
}

fn bit_len(mag: &[u64]) -> i64 {
    match mag.last() {
        None => 0,
        Some(&top) => 64 * (mag.len() as i64 - 1) + i64::from(64 - top.leading_zeros()),
    }
}

fn trim(mag: &mut Vec<u64>) {
    while mag.last() == Some(&0) {
        mag.pop();
    }
}

fn shl(mag: &[u64], n: usize) -> Vec<u64> {
    let (limbs, bits) = (n / 64, n % 64);
    let mut r = Vec::with_capacity(limbs + mag.len() + 1);
    r.resize(limbs, 0);
    if bits == 0 {
        r.extend_from_slice(mag);
    } else {
        let mut carry = 0;
        for &w in mag {
            r.push((w << bits) | carry);
            carry = w >> (64 - bits);
        }
        if carry != 0 {
            r.push(carry);
        }
    }
    r
}

fn shr(mag: &mut Vec<u64>, n: usize) {
    let (limbs, bits) = (n / 64, n % 64);
    mag.drain(..limbs);
    if bits != 0 {
        for i in 0..mag.len() {
            let high = mag.get(i + 1).map_or(0, |&w| w << (64 - bits));
            mag[i] = (mag[i] >> bits) | high;
        }
    }
    trim(mag);
}

fn cmp_mag(a: &[u64], b: &[u64]) -> Ordering {
    a.len()
        .cmp(&b.len())
        .then_with(|| a.iter().rev().cmp(b.iter().rev()))
}

fn add_mag(a: &[u64], b: &[u64]) -> Vec<u64> {
    let (long, short) = if a.len() >= b.len() { (a, b) } else { (b, a) };
    let mut r = Vec::with_capacity(long.len() + 1);
    let mut carry = false;
    for (i, &x) in long.iter().enumerate() {
        let y = short.get(i).copied().unwrap_or(0);
        let (s1, c1) = x.overflowing_add(y);
        let (s2, c2) = s1.overflowing_add(u64::from(carry));
        r.push(s2);
        carry = c1 || c2;
    }
    if carry {
        r.push(1);
    }
    r
}

fn sub_mag(a: &[u64], b: &[u64]) -> Vec<u64> {
    let mut r = Vec::with_capacity(a.len());
    let mut borrow = false;
    for (i, &x) in a.iter().enumerate() {
        let y = b.get(i).copied().unwrap_or(0);
        let (d1, b1) = x.overflowing_sub(y);
        let (d2, b2) = d1.overflowing_sub(u64::from(borrow));
        r.push(d2);
        borrow = b1 || b2;
    }
    debug_assert!(!borrow, "sub_mag needs a >= b");
    trim(&mut r);
    r
}

fn mul_mag(a: &[u64], b: &[u64]) -> Vec<u64> {
    let mut r = vec![0u64; a.len() + b.len()];
    for (i, &x) in a.iter().enumerate() {
        let mut carry = 0u64;
        for (j, &y) in b.iter().enumerate() {
            let t = u128::from(x) * u128::from(y) + u128::from(r[i + j]) + u128::from(carry);
            r[i + j] = t as u64;
            carry = (t >> 64) as u64;
        }
        r[i + b.len()] = carry;
    }
    r
}
