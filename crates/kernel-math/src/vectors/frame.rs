use crate::vectors::vec::DVec3;

/// Translation-only local coordinate frame used to eliminate catastrophic
/// floating-point cancellation when operating on geometry far from the global origin.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct LocalFrame {
    pub origin: DVec3,
}

impl LocalFrame {
    /// Identity frame at the global origin.
    pub const IDENTITY: Self = Self {
        origin: DVec3::ZERO,
    };

    /// Creates a local frame centered at `origin`.
    #[inline]
    pub const fn new(origin: DVec3) -> Self {
        Self { origin }
    }

    /// Computes a local frame from the centroid of a point slice.
    pub fn from_centroid(points: &[DVec3]) -> Self {
        if points.is_empty() {
            return Self::IDENTITY;
        }
        let inv = 1.0 / (points.len() as f64);
        let sum = points.iter().copied().fold(DVec3::ZERO, |acc, p| acc + p);
        Self { origin: sum * inv }
    }

    /// Transforms a world-space point into the local frame.
    #[inline]
    pub fn to_local(&self, world_pt: DVec3) -> DVec3 {
        world_pt - self.origin
    }

    /// Transforms a local-space point back into world space.
    #[inline]
    pub fn to_world(&self, local_pt: DVec3) -> DVec3 {
        local_pt + self.origin
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn local_frame_preserves_precision_at_large_coordinates() {
        let offset = DVec3::new(1.0e8, -2.5e8, 5.0e7);
        let pts = [
            offset + DVec3::new(0.0, 0.0, 0.0),
            offset + DVec3::new(1.0e-4, 2.0e-4, -3.0e-4),
            offset + DVec3::new(3.0e-4, -1.0e-4, 2.0e-4),
        ];
        let frame = LocalFrame::from_centroid(&pts);
        for p in pts {
            let local = frame.to_local(p);
            let roundtrip = frame.to_world(local);
            assert!((roundtrip - p).length() < 1e-10);
        }
    }
}
