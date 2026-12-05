use std::ops::{Add, Mul, Sub};

use crate::vec::DVec3;

/// Conservative closed interval `[min, max]` for certified bounds and future SSI subdivision.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Interval {
    pub min: f64,
    pub max: f64,
}

impl Interval {
    #[inline]
    pub fn new(a: f64, b: f64) -> Self {
        if a <= b {
            Self { min: a, max: b }
        } else {
            Self { min: b, max: a }
        }
    }

    #[inline]
    pub fn point(v: f64) -> Self {
        Self { min: v, max: v }
    }

    #[inline]
    pub fn width(self) -> f64 {
        self.max - self.min
    }

    #[inline]
    pub fn mid(self) -> f64 {
        0.5 * (self.min + self.max)
    }

    #[inline]
    pub fn contains(self, x: f64) -> bool {
        x >= self.min && x <= self.max
    }

    #[inline]
    pub fn overlaps(self, other: Self) -> bool {
        self.min <= other.max && other.min <= self.max
    }

    #[inline]
    pub fn union(self, other: Self) -> Self {
        Self {
            min: self.min.min(other.min),
            max: self.max.max(other.max),
        }
    }

    /// Inflates the interval outward by a conservative safety margin `eps`.
    #[inline]
    pub fn inflate(self, eps: f64) -> Self {
        Self {
            min: self.min - eps,
            max: self.max + eps,
        }
    }

    /// Splits the interval at its midpoint.
    #[inline]
    pub fn bisect(self) -> (Self, Self) {
        let m = self.mid();
        (Self { min: self.min, max: m }, Self { min: m, max: self.max })
    }
}

impl Add for Interval {
    type Output = Self;
    #[inline]
    fn add(self, rhs: Self) -> Self {
        Self {
            min: (self.min + rhs.min).next_down(),
            max: (self.max + rhs.max).next_up(),
        }
    }
}

impl Sub for Interval {
    type Output = Self;
    #[inline]
    fn sub(self, rhs: Self) -> Self {
        Self {
            min: (self.min - rhs.max).next_down(),
            max: (self.max - rhs.min).next_up(),
        }
    }
}

impl Mul for Interval {
    type Output = Self;
    #[inline]
    fn mul(self, rhs: Self) -> Self {
        let p1 = self.min * rhs.min;
        let p2 = self.min * rhs.max;
        let p3 = self.max * rhs.min;
        let p4 = self.max * rhs.max;
        Self {
            min: p1.min(p2).min(p3).min(p4).next_down(),
            max: p1.max(p2).max(p3).max(p4).next_up(),
        }
    }
}

/// 3D axis-aligned interval bounding box.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct IntervalBox3 {
    pub x: Interval,
    pub y: Interval,
    pub z: Interval,
}

impl IntervalBox3 {
    pub fn from_points(points: &[DVec3]) -> Self {
        assert!(!points.is_empty(), "IntervalBox3 requires at least one point");
        let mut min = points[0];
        let mut max = points[0];
        for &p in &points[1..] {
            min = min.min(p);
            max = max.max(p);
        }
        Self {
            x: Interval::new(min.x, max.x),
            y: Interval::new(min.y, max.y),
            z: Interval::new(min.z, max.z),
        }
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
    pub fn inflate(&self, eps: f64) -> Self {
        Self {
            x: self.x.inflate(eps),
            y: self.y.inflate(eps),
            z: self.z.inflate(eps),
        }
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
        // Directed rounding guarantees strict outward enclosure
        assert!(prod.min <= -12.0 && prod.min > -12.0 - 1e-13);
        assert!(prod.max >= 8.0 && prod.max < 8.0 + 1e-13);
        assert!(a.overlaps(b));
    }
}
