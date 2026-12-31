//! Outward-rounded interval arithmetic and 3D interval bounding boxes.
//!
//! Invariant: an [`Interval`] constructed through its public methods never holds a `NaN`
//! bound. Any `NaN` input or indeterminate operation (`∞ - ∞`, `0 * ∞`, `∞ / ∞`) yields
//! [`Interval::ENTIRE`] (`[-∞, +∞]`), so no query ever reports a false sign or narrow
//! enclosure for an invalid bound.

use std::f64::consts::{FRAC_PI_2, PI, TAU};
use std::ops::{Add, Div, Mul, Neg, Sub};

use crate::detmath::{cmax, cmin, det_cos, det_sin};
use crate::dyadic::Sign;
use crate::vec::DVec3;

/// Conservative closed interval `[min, max]` with outward-rounded IEEE-754 operations.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Interval {
    pub min: f64,
    pub max: f64,
}

#[inline]
fn round_down(x: f64) -> f64 {
    if x.is_nan() {
        f64::NEG_INFINITY
    } else if x == f64::NEG_INFINITY {
        x
    } else {
        x.next_down()
    }
}

#[inline]
fn round_up(x: f64) -> f64 {
    if x.is_nan() {
        f64::INFINITY
    } else if x == f64::INFINITY {
        x
    } else {
        x.next_up()
    }
}

#[inline]
fn sanitize(lo: f64, hi: f64) -> Interval {
    if lo.is_nan() || hi.is_nan() {
        Interval::ENTIRE
    } else if lo <= hi {
        Interval { min: lo, max: hi }
    } else {
        Interval { min: hi, max: lo }
    }
}

/// Checks conservatively whether `[lo, hi]` may contain `offset + k * TAU` for some integer `k`.
fn contains_periodic_point(lo: f64, hi: f64, offset: f64) -> bool {
    let a = (lo - offset) / TAU;
    let b = (hi - offset) / TAU;
    if !a.is_finite() || !b.is_finite() || a.abs() > 1e12 || b.abs() > 1e12 {
        return true;
    }
    let pad = 1e-11 * (1.0 + cmax(a.abs(), b.abs()));
    (a - pad).ceil() <= (b + pad).floor()
}

impl Interval {
    /// The entire extended real line `[-∞, +∞]`.
    pub const ENTIRE: Self = Self {
        min: f64::NEG_INFINITY,
        max: f64::INFINITY,
    };

    /// Constructs `[min(a, b), max(a, b)]`, or [`Interval::ENTIRE`] if either bound is `NaN`.
    #[inline]
    pub fn new(a: f64, b: f64) -> Self {
        sanitize(a, b)
    }

    /// Constructs a degenerate point interval `[v, v]`, or [`Interval::ENTIRE`] if `v` is `NaN`.
    #[inline]
    pub fn point(v: f64) -> Self {
        if v.is_nan() {
            Self::ENTIRE
        } else {
            Self { min: v, max: v }
        }
    }

    /// Returns `true` if both bounds are finite and ordered.
    #[inline]
    pub fn is_bounded(self) -> bool {
        self.min.is_finite() && self.max.is_finite() && self.min <= self.max
    }

    /// Returns `true` if this interval covers `[-∞, +∞]` (or contains a `NaN` bound).
    #[inline]
    pub fn is_entire(self) -> bool {
        self.min.is_nan()
            || self.max.is_nan()
            || (self.min == f64::NEG_INFINITY && self.max == f64::INFINITY)
    }

    #[inline]
    fn normalized(self) -> Self {
        sanitize(self.min, self.max)
    }

    /// Conservative upper bound on the interval width `max - min`.
    #[inline]
    pub fn width(self) -> f64 {
        let s = self.normalized();
        if s.min == f64::NEG_INFINITY || s.max == f64::INFINITY {
            return f64::INFINITY;
        }
        s.max - s.min
    }

    /// Midpoint of the interval (overflow-safe `lo + 0.5 * (hi - lo)` when finite).
    #[inline]
    pub fn mid(self) -> f64 {
        let s = self.normalized();
        if !s.is_bounded() {
            return 0.0;
        }
        let m = 0.5 * s.min + 0.5 * s.max;
        if m.is_finite() {
            m
        } else {
            s.min + 0.5 * (s.max - s.min)
        }
    }

    /// Proven sign of all values in the interval, or `None` if zero is contained or bounds are invalid.
    #[inline]
    pub fn sign(self) -> Option<Sign> {
        if self.min.is_nan() || self.max.is_nan() || self.min > self.max {
            return None;
        }
        if self.min > 0.0 {
            Some(Sign::Positive)
        } else if self.max < 0.0 {
            Some(Sign::Negative)
        } else if self.min == 0.0 && self.max == 0.0 {
            Some(Sign::Zero)
        } else {
            None
        }
    }

    #[inline]
    pub fn contains(self, x: f64) -> bool {
        if x.is_nan() {
            return false;
        }
        let s = self.normalized();
        x >= s.min && x <= s.max
    }

    #[inline]
    pub fn overlaps(self, other: Self) -> bool {
        let a = self.normalized();
        let b = other.normalized();
        a.min <= b.max && b.min <= a.max
    }

    /// Interval hull (smallest closed interval containing both `self` and `other`).
    #[inline]
    pub fn union(self, other: Self) -> Self {
        let a = self.normalized();
        let b = other.normalized();
        Self {
            min: cmin(a.min, b.min),
            max: cmax(a.max, b.max),
        }
    }

    /// Exact intersection of two intervals, or `None` if strictly disjoint.
    #[inline]
    pub fn intersect(self, other: Self) -> Option<Self> {
        let a = self.normalized();
        let b = other.normalized();
        let lo = cmax(a.min, b.min);
        let hi = cmin(a.max, b.max);
        (lo <= hi).then_some(Self { min: lo, max: hi })
    }

    /// Inflates the interval outward by a conservative non-negative safety margin `eps`.
    #[inline]
    pub fn inflate(self, eps: f64) -> Self {
        if eps.is_nan() || eps < 0.0 {
            return Self::ENTIRE;
        }
        let s = self.normalized();
        Self {
            min: round_down(s.min - eps),
            max: round_up(s.max + eps),
        }
    }

    /// Splits the interval at its midpoint.
    #[inline]
    pub fn bisect(self) -> (Self, Self) {
        let s = self.normalized();
        let m = s.mid();
        (Self { min: s.min, max: m }, Self { min: m, max: s.max })
    }

    /// Outward enclosure of `|x|` for `x ∈ self`.
    #[inline]
    pub fn abs(self) -> Self {
        let s = self.normalized();
        if s.min >= 0.0 {
            s
        } else if s.max <= 0.0 {
            Self {
                min: -s.max,
                max: -s.min,
            }
        } else {
            Self {
                min: 0.0,
                max: cmax(-s.min, s.max),
            }
        }
    }

    /// Outward enclosure of `x^2` for `x ∈ self` (tighter than `self * self` when straddling `0`).
    #[inline]
    pub fn sqr(self) -> Self {
        let s = self.normalized();
        if s.min >= 0.0 {
            Self {
                min: round_down(s.min * s.min).max(0.0),
                max: round_up(s.max * s.max),
            }
        } else if s.max <= 0.0 {
            Self {
                min: round_down(s.max * s.max).max(0.0),
                max: round_up(s.min * s.min),
            }
        } else {
            let m = cmax(-s.min, s.max);
            Self {
                min: 0.0,
                max: round_up(m * m),
            }
        }
    }

    /// Outward enclosure of `sqrt(x)` over `x ∈ self ∩ [0, +∞)`.
    /// Returns `[0, +∞]` if the entire interval is invalid/unbounded above, or `None` if strictly `< 0`.
    #[inline]
    pub fn sqrt(self) -> Option<Self> {
        let s = self.normalized();
        if s.max < 0.0 {
            return None;
        }
        let lo = if s.min <= 0.0 {
            0.0
        } else {
            round_down(s.min.sqrt()).max(0.0)
        };
        let hi = if s.max == f64::INFINITY {
            f64::INFINITY
        } else {
            round_up(s.max.sqrt())
        };
        Some(Self { min: lo, max: hi })
    }

    /// Conservative outward enclosure of `sin(x)` for all `x ∈ self` using deterministic `det_sin`.
    pub fn sin(self) -> Self {
        let s = self.normalized();
        if !s.is_bounded() || s.max - s.min >= TAU {
            return Self {
                min: -1.0,
                max: 1.0,
            };
        }
        let s0 = det_sin(s.min);
        let s1 = det_sin(s.max);
        let mut lo = cmin(s0, s1).next_down().next_down();
        let mut hi = cmax(s0, s1).next_up().next_up();
        if contains_periodic_point(s.min, s.max, FRAC_PI_2) {
            hi = 1.0;
        }
        if contains_periodic_point(s.min, s.max, -FRAC_PI_2) {
            lo = -1.0;
        }
        Self {
            min: cmax(lo, -1.0),
            max: cmin(hi, 1.0),
        }
    }

    /// Conservative outward enclosure of `cos(x)` for all `x ∈ self` using deterministic `det_cos`.
    pub fn cos(self) -> Self {
        let s = self.normalized();
        if !s.is_bounded() || s.max - s.min >= TAU {
            return Self {
                min: -1.0,
                max: 1.0,
            };
        }
        let c0 = det_cos(s.min);
        let c1 = det_cos(s.max);
        let mut lo = cmin(c0, c1).next_down().next_down();
        let mut hi = cmax(c0, c1).next_up().next_up();
        if contains_periodic_point(s.min, s.max, 0.0) {
            hi = 1.0;
        }
        if contains_periodic_point(s.min, s.max, PI) {
            lo = -1.0;
        }
        Self {
            min: cmax(lo, -1.0),
            max: cmin(hi, 1.0),
        }
    }
}

impl Neg for Interval {
    type Output = Self;

    #[inline]
    fn neg(self) -> Self {
        let s = self.normalized();
        Self {
            min: -s.max,
            max: -s.min,
        }
    }
}

impl Add for Interval {
    type Output = Self;

    #[inline]
    fn add(self, rhs: Self) -> Self {
        let a = self.normalized();
        let b = rhs.normalized();
        let lo = a.min + b.min;
        let hi = a.max + b.max;
        if lo.is_nan() || hi.is_nan() {
            return Self::ENTIRE;
        }
        Self {
            min: round_down(lo),
            max: round_up(hi),
        }
    }
}

impl Sub for Interval {
    type Output = Self;

    #[inline]
    fn sub(self, rhs: Self) -> Self {
        let a = self.normalized();
        let b = rhs.normalized();
        let lo = a.min - b.max;
        let hi = a.max - b.min;
        if lo.is_nan() || hi.is_nan() {
            return Self::ENTIRE;
        }
        Self {
            min: round_down(lo),
            max: round_up(hi),
        }
    }
}

impl Mul for Interval {
    type Output = Self;

    #[inline]
    fn mul(self, rhs: Self) -> Self {
        let a = self.normalized();
        let b = rhs.normalized();
        let prods = [
            a.min * b.min,
            a.min * b.max,
            a.max * b.min,
            a.max * b.max,
        ];
        if prods.iter().any(|p| p.is_nan()) {
            return Self::ENTIRE;
        }
        let mut lo = prods[0];
        let mut hi = prods[0];
        for &p in &prods[1..] {
            if p < lo {
                lo = p;
            }
            if p > hi {
                hi = p;
            }
        }
        Self {
            min: round_down(lo),
            max: round_up(hi),
        }
    }
}

impl Div for Interval {
    type Output = Self;

    #[inline]
    fn div(self, rhs: Self) -> Self {
        let a = self.normalized();
        let b = rhs.normalized();
        if b.contains(0.0) {
            return Self::ENTIRE;
        }
        let quots = [
            a.min / b.min,
            a.min / b.max,
            a.max / b.min,
            a.max / b.max,
        ];
        if quots.iter().any(|q| q.is_nan()) {
            return Self::ENTIRE;
        }
        let mut lo = quots[0];
        let mut hi = quots[0];
        for &q in &quots[1..] {
            if q < lo {
                lo = q;
            }
            if q > hi {
                hi = q;
            }
        }
        Self {
            min: round_down(lo),
            max: round_up(hi),
        }
    }
}

/// 3D axis-aligned interval bounding box and interval vector enclosure.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct IntervalBox3 {
    pub x: Interval,
    pub y: Interval,
    pub z: Interval,
}

impl IntervalBox3 {
    /// Constructs a 3D box directly from component intervals.
    #[inline]
    pub fn from_intervals(x: Interval, y: Interval, z: Interval) -> Self {
        Self {
            x: x.normalized(),
            y: y.normalized(),
            z: z.normalized(),
        }
    }

    /// Constructs a point box around `p`.
    #[inline]
    pub fn point(p: DVec3) -> Self {
        Self {
            x: Interval::point(p.x),
            y: Interval::point(p.y),
            z: Interval::point(p.z),
        }
    }

    pub fn from_points(points: &[DVec3]) -> Self {
        assert!(!points.is_empty(), "IntervalBox3 requires at least one point");
        let mut x = Interval::point(points[0].x);
        let mut y = Interval::point(points[0].y);
        let mut z = Interval::point(points[0].z);
        for &p in &points[1..] {
            x = x.union(Interval::point(p.x));
            y = y.union(Interval::point(p.y));
            z = z.union(Interval::point(p.z));
        }
        Self { x, y, z }
    }

    #[inline]
    pub fn is_bounded(&self) -> bool {
        self.x.is_bounded() && self.y.is_bounded() && self.z.is_bounded()
    }

    #[inline]
    pub fn min(&self) -> DVec3 {
        DVec3::new(self.x.min, self.y.min, self.z.min)
    }

    #[inline]
    pub fn max(&self) -> DVec3 {
        DVec3::new(self.x.max, self.y.max, self.z.max)
    }

    #[inline]
    pub fn center(&self) -> DVec3 {
        DVec3::new(self.x.mid(), self.y.mid(), self.z.mid())
    }

    #[inline]
    pub fn extents(&self) -> DVec3 {
        DVec3::new(self.x.width(), self.y.width(), self.z.width())
    }

    #[inline]
    pub fn diagonal_len(&self) -> f64 {
        self.extents().length()
    }

    #[inline]
    pub fn overlaps(&self, other: &Self) -> bool {
        self.x.overlaps(other.x) && self.y.overlaps(other.y) && self.z.overlaps(other.z)
    }

    #[inline]
    pub fn contains_point(&self, p: DVec3) -> bool {
        self.x.contains(p.x) && self.y.contains(p.y) && self.z.contains(p.z)
    }

    #[inline]
    pub fn union(&self, other: &Self) -> Self {
        Self {
            x: self.x.union(other.x),
            y: self.y.union(other.y),
            z: self.z.union(other.z),
        }
    }

    #[inline]
    pub fn intersect(&self, other: &Self) -> Option<Self> {
        Some(Self {
            x: self.x.intersect(other.x)?,
            y: self.y.intersect(other.y)?,
            z: self.z.intersect(other.z)?,
        })
    }

    #[inline]
    pub fn inflate(&self, eps: f64) -> Self {
        Self {
            x: self.x.inflate(eps),
            y: self.y.inflate(eps),
            z: self.z.inflate(eps),
        }
    }

    /// Interval vector addition `self + other`.
    #[inline]
    pub fn add_box(&self, other: &Self) -> Self {
        Self {
            x: self.x + other.x,
            y: self.y + other.y,
            z: self.z + other.z,
        }
    }

    /// Interval vector subtraction `self - other`.
    #[inline]
    pub fn sub_box(&self, other: &Self) -> Self {
        Self {
            x: self.x - other.x,
            y: self.y - other.y,
            z: self.z - other.z,
        }
    }

    /// Scales an interval 3D vector by a scalar interval `s`.
    #[inline]
    pub fn scale_interval(&self, s: Interval) -> Self {
        Self {
            x: self.x * s,
            y: self.y * s,
            z: self.z * s,
        }
    }

    /// Interval dot product `self · other`.
    #[inline]
    pub fn dot_box(&self, other: &Self) -> Interval {
        self.x * other.x + self.y * other.y + self.z * other.z
    }

    /// Interval cross product `self × other`.
    #[inline]
    pub fn cross_box(&self, other: &Self) -> Self {
        Self {
            x: self.y * other.z - self.z * other.y,
            y: self.z * other.x - self.x * other.z,
            z: self.x * other.y - self.y * other.x,
        }
    }

    /// Interval squared norm `||self||^2`.
    #[inline]
    pub fn length_squared_interval(&self) -> Interval {
        self.x.sqr() + self.y.sqr() + self.z.sqr()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn interval_arithmetic_bounds() {
        let a = Interval::new(-2.0, 3.0);
        let b = Interval::new(-4.0, 1.0);
        let prod = a * b;
        assert!(prod.min <= -12.0 && prod.min > -12.0 - 1e-13);
        assert!(prod.max >= 8.0 && prod.max < 8.0 + 1e-13);
        assert!(a.overlaps(b));
    }

    #[test]
    fn interval_nan_and_zero_times_inf_become_entire() {
        let nan_iv = Interval::new(f64::NAN, 1.0);
        assert!(nan_iv.is_entire());
        assert_eq!(nan_iv.sign(), None);

        let zero = Interval::point(0.0);
        let inf = Interval::new(1.0, f64::INFINITY);
        let prod = zero * inf;
        assert!(prod.is_entire());

        let div_zero = Interval::new(1.0, 2.0) / Interval::new(-1.0, 1.0);
        assert!(div_zero.is_entire());
    }

    #[test]
    fn interval_sin_cos_enclose_extrema() {
        let iv = Interval::new(1.0, 2.0); // crosses pi/2
        let s = iv.sin();
        assert_eq!(s.max, 1.0);
        assert!(s.min <= det_sin(1.0) && s.min <= det_sin(2.0));

        let c = Interval::new(3.0, 3.3).cos(); // crosses pi
        assert_eq!(c.min, -1.0);
    }
}
