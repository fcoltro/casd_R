use std::f64::consts::TAU;

use kernel_math::{DVec3, Interval, IntervalBox3};

use crate::traits::{CertifiedPatchBounds, GeomError, ParametricSurface, SurfaceEval};

#[inline]
fn frame_interval_vec(frame: &Axis3, lx: Interval, ly: Interval, lz: Interval) -> IntervalBox3 {
    IntervalBox3::point(frame.x_axis)
        .scale_interval(lx)
        .add_box(&IntervalBox3::point(frame.y_axis).scale_interval(ly))
        .add_box(&IntervalBox3::point(frame.z_axis).scale_interval(lz))
}

#[inline]
fn frame_interval_point(frame: &Axis3, lx: Interval, ly: Interval, lz: Interval) -> IntervalBox3 {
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

/// Exact analytic Plane: `P(u, v) = origin + u * x_axis + v * y_axis`.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Plane {
    pub origin: DVec3,
    pub x_axis: DVec3,
    pub y_axis: DVec3,
    pub u_range: (f64, f64),
    pub v_range: (f64, f64),
}

impl Plane {
    pub fn from_origin_normal(origin: DVec3, normal: DVec3) -> Result<Self, GeomError> {
        let frame = Axis3::from_origin_z(origin, normal)?;
        Ok(Self {
            origin: frame.origin,
            x_axis: frame.x_axis,
            y_axis: frame.y_axis,
            u_range: (-1.0, 1.0),
            v_range: (-1.0, 1.0),
        })
    }

    pub fn with_bounds(mut self, u_range: (f64, f64), v_range: (f64, f64)) -> Self {
        self.u_range = u_range;
        self.v_range = v_range;
        self
    }
}

impl ParametricSurface for Plane {
    fn domain_u(&self) -> (f64, f64) {
        self.u_range
    }
    fn domain_v(&self) -> (f64, f64) {
        self.v_range
    }
    fn evaluate(&self, u: f64, v: f64) -> SurfaceEval {
        SurfaceEval {
            point: self.origin + u * self.x_axis + v * self.y_axis,
            du: self.x_axis,
            dv: self.y_axis,
            duu: DVec3::ZERO,
            duv: DVec3::ZERO,
            dvv: DVec3::ZERO,
            duuu: DVec3::ZERO,
            duuv: DVec3::ZERO,
            duvv: DVec3::ZERO,
            dvvv: DVec3::ZERO,
        }
    }
    fn bounding_box(&self) -> IntervalBox3 {
        let (u0, u1) = self.u_range;
        let (v0, v1) = self.v_range;
        let pts = [
            self.evaluate(u0, v0).point,
            self.evaluate(u1, v0).point,
            self.evaluate(u0, v1).point,
            self.evaluate(u1, v1).point,
        ];
        IntervalBox3::from_points(&pts)
    }

    fn sub_bounds(&self, u: Interval, v: Interval) -> CertifiedPatchBounds {
        let bbox = IntervalBox3::point(self.origin)
            .add_box(&IntervalBox3::point(self.x_axis).scale_interval(u))
            .add_box(&IntervalBox3::point(self.y_axis).scale_interval(v));
        let n = self.x_axis.cross(self.y_axis).normalize();
        let normal_box = IntervalBox3::point(n);
        CertifiedPatchBounds {
            bbox,
            normal_box,
            avg_normal: n,
            cos_cone_half_angle: 1.0,
            is_certified: true,
        }
    }
}

/// Exact analytic Cylinder oriented along arbitrary `Axis3::z_axis`:
/// `P(u, v) = frame.origin + R * (cos(u)*x + sin(u)*y) + v * z`.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Cylinder {
    pub frame: Axis3,
    pub radius: f64,
    pub height: f64,
}

impl Cylinder {
    pub fn new(center: DVec3, radius: f64, height: f64) -> Result<Self, GeomError> {
        Self::with_frame(Axis3::world(center), radius, height)
    }

    pub fn with_frame(frame: Axis3, radius: f64, height: f64) -> Result<Self, GeomError> {
        if radius <= 0.0 || height <= 0.0 {
            return Err(GeomError::InvalidParameter(
                "cylinder radius and height must be positive",
            ));
        }
        Ok(Self {
            frame,
            radius,
            height,
        })
    }
}

impl ParametricSurface for Cylinder {
    fn domain_u(&self) -> (f64, f64) {
        (0.0, TAU)
    }
    fn domain_v(&self) -> (f64, f64) {
        (0.0, self.height)
    }
    fn is_periodic_u(&self) -> bool {
        true
    }
    fn evaluate(&self, u: f64, v: f64) -> SurfaceEval {
        let (su, cu) = u.sin_cos();
        let r = self.radius;
        let radial = cu * self.frame.x_axis + su * self.frame.y_axis;
        let tang = -su * self.frame.x_axis + cu * self.frame.y_axis;
        SurfaceEval {
            point: self.frame.origin + r * radial + v * self.frame.z_axis,
            du: r * tang,
            dv: self.frame.z_axis,
            duu: -r * radial,
            duv: DVec3::ZERO,
            dvv: DVec3::ZERO,
            duuu: -r * tang,
            duuv: DVec3::ZERO,
            duvv: DVec3::ZERO,
            dvvv: DVec3::ZERO,
        }
    }
    fn bounding_box(&self) -> IntervalBox3 {
        let r = self.radius;
        let h = self.height;
        let corners = [
            self.frame.to_world_point(DVec3::new(-r, -r, 0.0)),
            self.frame.to_world_point(DVec3::new(r, -r, 0.0)),
            self.frame.to_world_point(DVec3::new(r, r, 0.0)),
            self.frame.to_world_point(DVec3::new(-r, r, 0.0)),
            self.frame.to_world_point(DVec3::new(-r, -r, h)),
            self.frame.to_world_point(DVec3::new(r, -r, h)),
            self.frame.to_world_point(DVec3::new(r, r, h)),
            self.frame.to_world_point(DVec3::new(-r, r, h)),
        ];
        IntervalBox3::from_points(&corners)
    }

    fn sub_bounds(&self, u: Interval, v: Interval) -> CertifiedPatchBounds {
        let cu = u.cos();
        let su = u.sin();
        let r = Interval::point(self.radius);
        let bbox = frame_interval_point(&self.frame, r * cu, r * su, v);
        let normal_box = frame_interval_vec(&self.frame, cu, su, Interval::point(0.0));
        CertifiedPatchBounds::from_boxes(bbox, normal_box, true)
    }
}

/// Exact analytic Sphere in an arbitrary `Axis3` frame:
/// `u in [0, 2π]` (azimuth), `v in [-π/2, π/2]` (elevation).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Sphere {
    pub frame: Axis3,
    pub radius: f64,
}

impl Sphere {
    pub fn new(center: DVec3, radius: f64) -> Result<Self, GeomError> {
        Self::with_frame(Axis3::world(center), radius)
    }

    pub fn with_frame(frame: Axis3, radius: f64) -> Result<Self, GeomError> {
        if radius <= 0.0 {
            return Err(GeomError::InvalidParameter("sphere radius must be positive"));
        }
        Ok(Self { frame, radius })
    }
}

impl ParametricSurface for Sphere {
    fn domain_u(&self) -> (f64, f64) {
        (0.0, TAU)
    }
    fn domain_v(&self) -> (f64, f64) {
        (-std::f64::consts::FRAC_PI_2, std::f64::consts::FRAC_PI_2)
    }
    fn is_periodic_u(&self) -> bool {
        true
    }
    fn evaluate(&self, u: f64, v: f64) -> SurfaceEval {
        let (su, cu) = u.sin_cos();
        let (sv, cv) = v.sin_cos();
        let r = self.radius;
        let e_r = cu * self.frame.x_axis + su * self.frame.y_axis;
        let e_u = -su * self.frame.x_axis + cu * self.frame.y_axis;
        let dir = cv * e_r + sv * self.frame.z_axis;
        let dir_v = -sv * e_r + cv * self.frame.z_axis;
        SurfaceEval {
            point: self.frame.origin + r * dir,
            du: r * cv * e_u,
            dv: r * dir_v,
            duu: -r * cv * e_r,
            duv: -r * sv * e_u,
            dvv: -r * dir,
            duuu: -r * cv * e_u,
            duuv: r * sv * e_r,
            duvv: -r * cv * e_u,
            dvvv: -r * dir_v,
        }
    }
    fn bounding_box(&self) -> IntervalBox3 {
        let r = self.radius;
        IntervalBox3::from_points(&[
            self.frame.origin - DVec3::splat(r),
            self.frame.origin + DVec3::splat(r),
        ])
    }

    fn sub_bounds(&self, u: Interval, v: Interval) -> CertifiedPatchBounds {
        let cu = u.cos();
        let su = u.sin();
        let cv = v.cos();
        let sv = v.sin();
        let nx = cv * cu;
        let ny = cv * su;
        let nz = sv;
        let r = Interval::point(self.radius);
        let bbox = frame_interval_point(&self.frame, r * nx, r * ny, r * nz);
        let normal_box = frame_interval_vec(&self.frame, nx, ny, nz);
        CertifiedPatchBounds::from_boxes(bbox, normal_box, true)
    }
}

/// Exact analytic Cone with apex at `frame.origin`, opening along `+frame.z_axis`.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Cone {
    pub frame: Axis3,
    pub half_angle: f64,
    pub height: f64,
}

impl Cone {
    pub fn new(apex: DVec3, half_angle: f64, height: f64) -> Result<Self, GeomError> {
        Self::with_frame(Axis3::world(apex), half_angle, height)
    }

    pub fn with_frame(frame: Axis3, half_angle: f64, height: f64) -> Result<Self, GeomError> {
        if half_angle <= 0.0 || half_angle >= std::f64::consts::FRAC_PI_2 || height <= 0.0 {
            return Err(GeomError::InvalidParameter("invalid cone parameters"));
        }
        Ok(Self {
            frame,
            half_angle,
            height,
        })
    }
}

impl ParametricSurface for Cone {
    fn domain_u(&self) -> (f64, f64) {
        (0.0, TAU)
    }
    fn domain_v(&self) -> (f64, f64) {
        (0.0, self.height)
    }
    fn is_periodic_u(&self) -> bool {
        true
    }
    fn evaluate(&self, u: f64, v: f64) -> SurfaceEval {
        let (su, cu) = u.sin_cos();
        let t = self.half_angle.tan();
        let e_r = cu * self.frame.x_axis + su * self.frame.y_axis;
        let e_u = -su * self.frame.x_axis + cu * self.frame.y_axis;
        SurfaceEval {
            point: self.frame.origin + (v * t) * e_r + v * self.frame.z_axis,
            du: (v * t) * e_u,
            dv: t * e_r + self.frame.z_axis,
            duu: -(v * t) * e_r,
            duv: t * e_u,
            dvv: DVec3::ZERO,
            duuu: -(v * t) * e_u,
            duuv: -t * e_r,
            duvv: DVec3::ZERO,
            dvvv: DVec3::ZERO,
        }
    }
    fn bounding_box(&self) -> IntervalBox3 {
        let r = self.height * self.half_angle.tan();
        let h = self.height;
        let corners = [
            self.frame.origin,
            self.frame.to_world_point(DVec3::new(-r, -r, h)),
            self.frame.to_world_point(DVec3::new(r, -r, h)),
            self.frame.to_world_point(DVec3::new(r, r, h)),
            self.frame.to_world_point(DVec3::new(-r, r, h)),
        ];
        IntervalBox3::from_points(&corners)
    }

    fn sub_bounds(&self, u: Interval, v: Interval) -> CertifiedPatchBounds {
        let cu = u.cos();
        let su = u.sin();
        let t = Interval::point(self.half_angle.tan()).inflate(1e-14);
        let ca = Interval::point(self.half_angle.cos()).inflate(1e-14);
        let sa = Interval::point(self.half_angle.sin()).inflate(1e-14);
        let rv = v * t;
        let bbox = frame_interval_point(&self.frame, rv * cu, rv * su, v);
        let normal_box = frame_interval_vec(&self.frame, ca * cu, ca * su, -sa);
        CertifiedPatchBounds::from_boxes(bbox, normal_box, true)
    }
}

/// Exact analytic Torus centered at `frame.origin` in `frame`'s local XY plane.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Torus {
    pub frame: Axis3,
    pub major_radius: f64,
    pub minor_radius: f64,
}

impl Torus {
    pub fn new(center: DVec3, major_radius: f64, minor_radius: f64) -> Result<Self, GeomError> {
        Self::with_frame(Axis3::world(center), major_radius, minor_radius)
    }

    pub fn with_frame(
        frame: Axis3,
        major_radius: f64,
        minor_radius: f64,
    ) -> Result<Self, GeomError> {
        if major_radius <= 0.0 || minor_radius <= 0.0 || minor_radius >= major_radius {
            return Err(GeomError::InvalidParameter(
                "torus requires major_radius > minor_radius > 0",
            ));
        }
        Ok(Self {
            frame,
            major_radius,
            minor_radius,
        })
    }
}

impl ParametricSurface for Torus {
    fn domain_u(&self) -> (f64, f64) {
        (0.0, TAU)
    }
    fn domain_v(&self) -> (f64, f64) {
        (0.0, TAU)
    }
    fn is_periodic_u(&self) -> bool {
        true
    }
    fn is_periodic_v(&self) -> bool {
        true
    }
    fn evaluate(&self, u: f64, v: f64) -> SurfaceEval {
        let (su, cu) = u.sin_cos();
        let (sv, cv) = v.sin_cos();
        let big_r = self.major_radius;
        let r = self.minor_radius;
        let rho = big_r + r * cv;
        let e_r = cu * self.frame.x_axis + su * self.frame.y_axis;
        let e_u = -su * self.frame.x_axis + cu * self.frame.y_axis;
        SurfaceEval {
            point: self.frame.origin + rho * e_r + (r * sv) * self.frame.z_axis,
            du: rho * e_u,
            dv: (-r * sv) * e_r + (r * cv) * self.frame.z_axis,
            duu: -rho * e_r,
            duv: (-r * sv) * e_u,
            dvv: (-r * cv) * e_r + (-r * sv) * self.frame.z_axis,
            duuu: -rho * e_u,
            duuv: (r * sv) * e_r,
            duvv: (-r * cv) * e_u,
            dvvv: (r * sv) * e_r + (-r * cv) * self.frame.z_axis,
        }
    }
    fn bounding_box(&self) -> IntervalBox3 {
        let ext = self.major_radius + self.minor_radius;
        let r = self.minor_radius;
        let corners = [
            self.frame.to_world_point(DVec3::new(-ext, -ext, -r)),
            self.frame.to_world_point(DVec3::new(ext, -ext, -r)),
            self.frame.to_world_point(DVec3::new(ext, ext, -r)),
            self.frame.to_world_point(DVec3::new(-ext, ext, -r)),
            self.frame.to_world_point(DVec3::new(-ext, -ext, r)),
            self.frame.to_world_point(DVec3::new(ext, -ext, r)),
            self.frame.to_world_point(DVec3::new(ext, ext, r)),
            self.frame.to_world_point(DVec3::new(-ext, ext, r)),
        ];
        IntervalBox3::from_points(&corners)
    }

    fn sub_bounds(&self, u: Interval, v: Interval) -> CertifiedPatchBounds {
        let cu = u.cos();
        let su = u.sin();
        let cv = v.cos();
        let sv = v.sin();
        let rho = Interval::point(self.major_radius) + Interval::point(self.minor_radius) * cv;
        let r = Interval::point(self.minor_radius);
        let bbox = frame_interval_point(&self.frame, rho * cu, rho * su, r * sv);
        let normal_box = frame_interval_vec(&self.frame, cv * cu, cv * su, sv);
        CertifiedPatchBounds::from_boxes(bbox, normal_box, true)
    }
}
