//! Planes, cylinders, cones, spheres, tori and turned curves as exact NURBS.

use kernel_math::DVec3;

use crate::curves::nurbs::NurbsCurve;
use crate::curves::shapes::{UNIT_CIRCLE_9, UNIT_CIRCLE_KNOTS};
use crate::frame::{Axis3, is_finite_frame};
use crate::numeric::is_finite_vec3;
use crate::surfaces::nurbs::NurbsSurface;
use crate::traits::GeomError;

impl NurbsSurface {
    /// Exact degree-(1, 1) NURBS planar surface: `S(u, v) = origin + u * x_axis + v * y_axis`
    /// over `u ∈ [u_range.0, u_range.1]`, `v ∈ [v_range.0, v_range.1]`.
    pub fn plane(
        origin: DVec3,
        x_axis: DVec3,
        y_axis: DVec3,
        u_range: (f64, f64),
        v_range: (f64, f64),
    ) -> Result<Self, GeomError> {
        let (u0, u1) = u_range;
        let (v0, v1) = v_range;
        if !(is_finite_vec3(origin) && is_finite_vec3(x_axis) && is_finite_vec3(y_axis)) {
            return Err(GeomError::InvalidParameter(
                "plane origin and axes must be finite",
            ));
        }
        if x_axis.cross(y_axis).length_squared() <= 1e-24 {
            return Err(GeomError::InvalidParameter(
                "plane x_axis and y_axis must be linearly independent",
            ));
        }
        if !(u0.is_finite() && u1.is_finite() && u1 > u0) {
            return Err(GeomError::InvalidParameter(
                "plane u_range must satisfy u0 < u1",
            ));
        }
        if !(v0.is_finite() && v1.is_finite() && v1 > v0) {
            return Err(GeomError::InvalidParameter(
                "plane v_range must satisfy v0 < v1",
            ));
        }
        let pts = [
            origin + u0 * x_axis + v0 * y_axis,
            origin + u0 * x_axis + v1 * y_axis,
            origin + u1 * x_axis + v0 * y_axis,
            origin + u1 * x_axis + v1 * y_axis,
        ];
        Self::new(
            1,
            1,
            vec![u0, u0, u1, u1],
            vec![v0, v0, v1, v1],
            2,
            2,
            &pts,
            &[1.0; 4],
        )
    }

    /// Exact 4-span rational quadratic circular cylinder extruded along `+frame.z_axis`.
    /// Parameter `u ∈ [0, 1]` sweeps `[0, 2π]` around `z_axis`; `v ∈ [0, 1]` runs from `z = 0` to `z = height`.
    pub fn cylinder(frame: Axis3, radius: f64, height: f64) -> Result<Self, GeomError> {
        if !is_finite_frame(&frame) {
            return Err(GeomError::InvalidParameter("cylinder frame must be finite"));
        }
        if !(radius > 0.0 && radius.is_finite() && height > 0.0 && height.is_finite()) {
            return Err(GeomError::InvalidParameter(
                "cylinder radius and height must be positive",
            ));
        }
        let mut pts = Vec::with_capacity(9 * 2);
        let mut wts = Vec::with_capacity(9 * 2);
        for &(cx, cy, wu) in &UNIT_CIRCLE_9 {
            pts.push(frame.to_world_point(DVec3::new(radius * cx, radius * cy, 0.0)));
            wts.push(wu);
            pts.push(frame.to_world_point(DVec3::new(radius * cx, radius * cy, height)));
            wts.push(wu);
        }
        Self::new(
            2,
            1,
            UNIT_CIRCLE_KNOTS.to_vec(),
            vec![0.0, 0.0, 1.0, 1.0],
            9,
            2,
            &pts,
            &wts,
        )
    }

    /// Exact rational biquadratic sphere centered at `frame.origin` with exact radius `radius`.
    /// Parameter `u ∈ [0, 1]` sweeps azimuth `[0, 2π]`; `v ∈ [0, 1]` runs from South Pole (`-R*z`) to North Pole (`+R*z`).
    pub fn sphere(frame: Axis3, radius: f64) -> Result<Self, GeomError> {
        const W: f64 = std::f64::consts::FRAC_1_SQRT_2;
        const MERIDIAN_5: [(f64, f64, f64); 5] = [
            (0.0, -1.0, 1.0),
            (1.0, -1.0, W),
            (1.0, 0.0, 1.0),
            (1.0, 1.0, W),
            (0.0, 1.0, 1.0),
        ];
        const MERIDIAN_KNOTS: [f64; 8] = [0.0, 0.0, 0.0, 0.5, 0.5, 1.0, 1.0, 1.0];

        if !is_finite_frame(&frame) {
            return Err(GeomError::InvalidParameter("sphere frame must be finite"));
        }
        if !(radius > 0.0 && radius.is_finite()) {
            return Err(GeomError::InvalidParameter(
                "sphere radius must be positive",
            ));
        }
        let mut pts = Vec::with_capacity(9 * 5);
        let mut wts = Vec::with_capacity(9 * 5);
        for &(cx, cy, wu) in &UNIT_CIRCLE_9 {
            for &(rf, zf, wv) in &MERIDIAN_5 {
                let r = radius * rf;
                pts.push(frame.to_world_point(DVec3::new(r * cx, r * cy, radius * zf)));
                wts.push(wu * wv);
            }
        }
        Self::new(
            2,
            2,
            UNIT_CIRCLE_KNOTS.to_vec(),
            MERIDIAN_KNOTS.to_vec(),
            9,
            5,
            &pts,
            &wts,
        )
    }

    /// Exact rational quadratic-linear circular cone or frustum along `+frame.z_axis`.
    /// Supports `r_bottom >= 0.0`, `r_top >= 0.0` (not both zero) and `height > 0.0`.
    pub fn cone(frame: Axis3, r_bottom: f64, r_top: f64, height: f64) -> Result<Self, GeomError> {
        if !is_finite_frame(&frame) {
            return Err(GeomError::InvalidParameter("cone frame must be finite"));
        }
        if !(r_bottom.is_finite()
            && r_top.is_finite()
            && height.is_finite()
            && r_bottom >= 0.0
            && r_top >= 0.0
            && (r_bottom > 0.0 || r_top > 0.0)
            && height > 0.0)
        {
            return Err(GeomError::InvalidParameter(
                "cone requires r_bottom >= 0, r_top >= 0 (not both zero), and height > 0",
            ));
        }
        let mut pts = Vec::with_capacity(9 * 2);
        let mut wts = Vec::with_capacity(9 * 2);
        for &(cx, cy, wu) in &UNIT_CIRCLE_9 {
            pts.push(frame.to_world_point(DVec3::new(r_bottom * cx, r_bottom * cy, 0.0)));
            wts.push(wu);
            pts.push(frame.to_world_point(DVec3::new(r_top * cx, r_top * cy, height)));
            wts.push(wu);
        }
        Self::new(
            2,
            1,
            UNIT_CIRCLE_KNOTS.to_vec(),
            vec![0.0, 0.0, 1.0, 1.0],
            9,
            2,
            &pts,
            &wts,
        )
    }

    /// Exact 4×4-span rational biquadratic torus centered at `frame.origin` in `frame`'s XY plane.
    /// Requires `major_radius > minor_radius > 0`.
    pub fn torus(frame: Axis3, major_radius: f64, minor_radius: f64) -> Result<Self, GeomError> {
        if !is_finite_frame(&frame) {
            return Err(GeomError::InvalidParameter("torus frame must be finite"));
        }
        if !(major_radius.is_finite()
            && minor_radius.is_finite()
            && major_radius > 0.0
            && minor_radius > 0.0
            && minor_radius < major_radius)
        {
            return Err(GeomError::InvalidParameter(
                "torus requires major_radius > minor_radius > 0",
            ));
        }
        let mut pts = Vec::with_capacity(9 * 9);
        let mut wts = Vec::with_capacity(9 * 9);
        for &(cx_u, cy_u, wu) in &UNIT_CIRCLE_9 {
            for &(cx_v, cy_v, wv) in &UNIT_CIRCLE_9 {
                let rho = major_radius + minor_radius * cx_v;
                let z = minor_radius * cy_v;
                pts.push(frame.to_world_point(DVec3::new(rho * cx_u, rho * cy_u, z)));
                wts.push(wu * wv);
            }
        }
        Self::new(
            2,
            2,
            UNIT_CIRCLE_KNOTS.to_vec(),
            UNIT_CIRCLE_KNOTS.to_vec(),
            9,
            9,
            &pts,
            &wts,
        )
    }

    /// Exact Piegl & Tiller (Algorithm A8.1) rational NURBS surface of revolution obtained by
    /// revolving `profile` around `(axis_origin, axis_dir)` through `sweep_angle ∈ [-2π, 2π] \ {0}`.
    ///
    /// Parameter `u ∈ [0, 1]` follows the revolution angle (degree 2, 1..=4 rational quadratic spans);
    /// parameter `v` preserves `profile`'s exact degree, knot vector, and rational weights.
    pub fn revolve(
        profile: &NurbsCurve,
        axis_origin: DVec3,
        axis_dir: DVec3,
        sweep_angle: f64,
    ) -> Result<Self, GeomError> {
        use std::f64::consts::{FRAC_PI_2, TAU};

        if !(is_finite_vec3(axis_origin) && is_finite_vec3(axis_dir)) {
            return Err(GeomError::InvalidParameter(
                "revolve axis origin and direction must be finite",
            ));
        }
        if axis_dir.length_squared() <= 1e-24 {
            return Err(GeomError::InvalidParameter(
                "revolve axis_dir cannot be zero",
            ));
        }
        if !(sweep_angle.is_finite()
            && sweep_angle.abs() > 1e-12
            && sweep_angle.abs() <= TAU + 1e-12)
        {
            return Err(GeomError::InvalidParameter(
                "revolve sweep_angle must lie in (0, 2π] in magnitude",
            ));
        }

        let z_axis = axis_dir.normalize();
        let narcs = ((sweep_angle.abs() / FRAC_PI_2).ceil() as usize).clamp(1, 4);
        let dtheta = sweep_angle / (narcs as f64);
        let wm = (0.5 * dtheta).cos();
        let nu = 2 * narcs + 1;
        let nv = profile.control_points_hom().len();

        let mut knots_u = Vec::with_capacity(nu + 3);
        knots_u.extend_from_slice(&[0.0, 0.0, 0.0]);
        for k in 1..narcs {
            let u = (k as f64) / (narcs as f64);
            knots_u.push(u);
            knots_u.push(u);
        }
        knots_u.extend_from_slice(&[1.0, 1.0, 1.0]);

        let is_full_turn = (sweep_angle.abs() - TAU).abs() <= 1e-12;
        let mut arc_steps = Vec::with_capacity(nu);
        for k in 0..narcs {
            let ang0 = (k as f64) * dtheta;
            let (s0, c0) = if k == 0 { (0.0, 1.0) } else { ang0.sin_cos() };
            arc_steps.push((c0, s0, 1.0, 1.0));
            let ang_m = (k as f64 + 0.5) * dtheta;
            let (sm, cm) = ang_m.sin_cos();
            arc_steps.push((cm, sm, 1.0 / wm, wm));
        }
        let (s_end, c_end) = if is_full_turn {
            (0.0, 1.0)
        } else {
            sweep_angle.sin_cos()
        };
        arc_steps.push((c_end, s_end, 1.0, 1.0));

        let mut pts = vec![DVec3::ZERO; nu * nv];
        let mut wts = vec![1.0; nu * nv];
        let mut max_r = 0.0_f64;

        for (j, &h) in profile.control_points_hom().iter().enumerate() {
            let wj = h.w;
            let pj = h.truncate() / wj;
            let rel = pj - axis_origin;
            let oj = axis_origin + rel.dot(z_axis) * z_axis;
            let radial = pj - oj;
            let rj = radial.length();
            max_r = max_r.max(rj);

            if rj <= 1e-14 {
                for (i, &(_, _, _, wu)) in arc_steps.iter().enumerate() {
                    pts[i * nv + j] = oj;
                    wts[i * nv + j] = wu * wj;
                }
            } else {
                let xj = radial / rj;
                let yj = z_axis.cross(xj);
                for (i, &(c, s, scale, wu)) in arc_steps.iter().enumerate() {
                    pts[i * nv + j] = oj + (rj * scale) * (c * xj + s * yj);
                    wts[i * nv + j] = wu * wj;
                }
            }
        }

        if max_r <= 1e-12 {
            return Err(GeomError::InvalidParameter(
                "revolve profile lies entirely on the revolution axis",
            ));
        }

        Self::new(
            2,
            profile.degree(),
            knots_u,
            profile.knots().to_vec(),
            nu,
            nv,
            &pts,
            &wts,
        )
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::traits::ParametricSurface;

    #[test]
    fn nurbs_surface_exact_rational_primitives_plane_cylinder_sphere_cone_torus() {
        let frame =
            Axis3::from_origin_z(DVec3::new(1.5, -2.0, 3.0), DVec3::new(1.0, 2.0, 3.0)).unwrap();

        // 1. Plane
        let plane = NurbsSurface::plane(
            frame.origin,
            frame.x_axis,
            frame.y_axis,
            (-2.0, 5.0),
            (1.0, 4.0),
        )
        .unwrap();
        assert_eq!(plane.domain_u(), (-2.0, 5.0));
        assert_eq!(plane.domain_v(), (1.0, 4.0));
        for iu in 0..=6 {
            let u = -2.0 + 7.0 * (iu as f64) / 6.0;
            for iv in 0..=6 {
                let v = 1.0 + 3.0 * (iv as f64) / 6.0;
                let ev = plane.evaluate(u, v);
                let expected = frame.origin + u * frame.x_axis + v * frame.y_axis;
                assert!((ev.point - expected).length() < 1e-13);
                assert!((ev.normal().unwrap() - frame.z_axis).length() < 1e-13);
            }
        }

        // 2. Cylinder
        let cyl = NurbsSurface::cylinder(frame, 2.5, 6.0).unwrap();
        for iu in 0..=16 {
            let u = (iu as f64) / 16.0;
            for iv in 0..=8 {
                let v = (iv as f64) / 8.0;
                let ev = cyl.evaluate(u, v);
                let rel = ev.point - frame.origin;
                let lx = rel.dot(frame.x_axis);
                let ly = rel.dot(frame.y_axis);
                let lz = rel.dot(frame.z_axis);
                assert!((lx.hypot(ly) - 2.5).abs() < 1e-12);
                assert!((lz - 6.0 * v).abs() < 1e-12);
                let expected_n = (lx * frame.x_axis + ly * frame.y_axis).normalize();
                assert!((ev.normal().unwrap() - expected_n).length() < 1e-11);
            }
        }

        // 3. Sphere (exact radius < 1e-12 everywhere!)
        let sphere = NurbsSurface::sphere(frame, 4.25).unwrap();
        for iu in 0..=16 {
            let u = (iu as f64) / 16.0;
            for iv in 0..=16 {
                let v = (iv as f64) / 16.0;
                let ev = sphere.evaluate(u, v);
                let r = (ev.point - frame.origin).length();
                assert!(
                    (r - 4.25).abs() < 1e-12,
                    "sphere radius error at ({u},{v}): {r}"
                );
                if iv > 0 && iv < 16 {
                    let expected_n = (ev.point - frame.origin).normalize();
                    assert!((ev.normal().unwrap() - expected_n).length() < 1e-11);
                }
            }
        }

        // 4. Cone (frustum, bottom-apex, and top-apex)
        let frustum = NurbsSurface::cone(frame, 3.0, 1.0, 4.0).unwrap();
        let top_apex = NurbsSurface::cone(frame, 2.0, 0.0, 5.0).unwrap();
        let bot_apex = NurbsSurface::cone(frame, 0.0, 2.5, 5.0).unwrap();
        assert!(NurbsSurface::cone(frame, 0.0, 0.0, 5.0).is_err());
        for iu in 0..=12 {
            let u = (iu as f64) / 12.0;
            for iv in 0..=8 {
                let v = (iv as f64) / 8.0;
                for (surf, rb, rt, h) in [
                    (&frustum, 3.0, 1.0, 4.0),
                    (&top_apex, 2.0, 0.0, 5.0),
                    (&bot_apex, 0.0, 2.5, 5.0),
                ] {
                    let p = surf.evaluate(u, v).point - frame.origin;
                    let r_actual = p.dot(frame.x_axis).hypot(p.dot(frame.y_axis));
                    let r_exp = (1.0 - v) * rb + v * rt;
                    assert!((r_actual - r_exp).abs() < 1e-12);
                    assert!((p.dot(frame.z_axis) - v * h).abs() < 1e-12);
                }
            }
        }

        // 5. Torus
        let big_r = 5.0;
        let small_r = 1.5;
        let torus = NurbsSurface::torus(frame, big_r, small_r).unwrap();
        assert!(NurbsSurface::torus(frame, 2.0, 2.0).is_err());
        for iu in 0..=16 {
            let u = (iu as f64) / 16.0;
            for iv in 0..=16 {
                let v = (iv as f64) / 16.0;
                let ev = torus.evaluate(u, v);
                let rel = ev.point - frame.origin;
                let lx = rel.dot(frame.x_axis);
                let ly = rel.dot(frame.y_axis);
                let lz = rel.dot(frame.z_axis);
                let tube_r = (lx.hypot(ly) - big_r).hypot(lz);
                assert!(
                    (tube_r - small_r).abs() < 1e-12,
                    "torus tube radius mismatch: {tube_r}"
                );
            }
        }
    }
}
