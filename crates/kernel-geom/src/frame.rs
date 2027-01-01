//! A right-handed frame in space.

use kernel_math::{DVec3, Interval, IntervalBox3};

use crate::traits::GeomError;

#[inline]
pub(crate) fn frame_interval_vec(
    frame: &Axis3,
    lx: Interval,
    ly: Interval,
    lz: Interval,
) -> IntervalBox3 {
    IntervalBox3::point(frame.x_axis)
        .scale_interval(lx)
        .add_box(&IntervalBox3::point(frame.y_axis).scale_interval(ly))
        .add_box(&IntervalBox3::point(frame.z_axis).scale_interval(lz))
}

#[inline]
pub(crate) fn frame_interval_point(
    frame: &Axis3,
    lx: Interval,
    ly: Interval,
    lz: Interval,
) -> IntervalBox3 {
    IntervalBox3::point(frame.origin).add_box(&frame_interval_vec(frame, lx, ly, lz))
}

/// Right-handed orthonormal 3D coordinate frame for arbitrary orientation of analytic surfaces.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Axis3 {
    pub origin: DVec3,
    pub x_axis: DVec3,
    pub y_axis: DVec3,
    pub z_axis: DVec3,
}

impl Axis3 {
    /// World-aligned orthonormal frame centered at `origin`.
    #[inline]
    pub const fn world(origin: DVec3) -> Self {
        Self {
            origin,
            x_axis: DVec3::X,
            y_axis: DVec3::Y,
            z_axis: DVec3::Z,
        }
    }

    /// Constructs a right-handed orthonormal frame with `z_axis = normalize(axis_z)`.
    pub fn from_origin_z(origin: DVec3, axis_z: DVec3) -> Result<Self, GeomError> {
        if axis_z.length_squared() < 1e-24 {
            return Err(GeomError::InvalidParameter("axis_z cannot be zero"));
        }
        let z = axis_z.normalize();
        let ref_v = if z.x.abs() < 0.9 { DVec3::X } else { DVec3::Y };
        let x = ref_v.cross(z).normalize();
        let y = z.cross(x);
        Ok(Self {
            origin,
            x_axis: x,
            y_axis: y,
            z_axis: z,
        })
    }

    #[inline]
    pub fn to_world_vec(&self, local: DVec3) -> DVec3 {
        local.x * self.x_axis + local.y * self.y_axis + local.z * self.z_axis
    }

    #[inline]
    pub fn to_world_point(&self, local: DVec3) -> DVec3 {
        self.origin + self.to_world_vec(local)
    }
}

#[inline]
pub(crate) fn is_finite_vec3(v: DVec3) -> bool {
    v.x.is_finite() && v.y.is_finite() && v.z.is_finite()
}

#[inline]
pub(crate) fn is_finite_frame(f: &Axis3) -> bool {
    is_finite_vec3(f.origin)
        && is_finite_vec3(f.x_axis)
        && is_finite_vec3(f.y_axis)
        && is_finite_vec3(f.z_axis)
}
