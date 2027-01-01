//! Boxes of intervals in space.

use crate::exact::interval::Interval;
use crate::vectors::vec::DVec3;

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
        assert!(
            !points.is_empty(),
            "IntervalBox3 requires at least one point"
        );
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

    /// Interval cross product `self × other`.
    #[inline]
    pub fn cross_box(&self, other: &Self) -> Self {
        Self {
            x: self.y * other.z - self.z * other.y,
            y: self.z * other.x - self.x * other.z,
            z: self.x * other.y - self.y * other.x,
        }
    }
}
