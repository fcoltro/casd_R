use std::f64::consts::{PI, TAU};

use kernel_brep::{SurfaceGeom, TrimmedBRep, TrimmedFaceId};
use kernel_geom::ParametricSurface;
use kernel_math::{DVec2, DVec3};

use crate::camera::OrthoCamera;

/// Extracts exact 3D analytic silhouette (contour-generator) polylines where `n(u, v) · view_dir = 0`
/// on a curved `TrimmedFace` (`Cylinder`, `Sphere`, `Cone`, `Torus`, `Bezier`, `Nurbs`), clipped
/// strictly to the face's trimmed UV domain (`point_in_trimmed_face`).
pub fn extract_face_silhouettes(
    tbrep: &TrimmedBRep,
    fid: TrimmedFaceId,
    camera: &OrthoCamera,
) -> Vec<Vec<DVec3>> {
    let Some(face) = tbrep.faces.get(fid) else {
        return Vec::new();
    };
    let v = camera.view_dir;
    let mut curves = Vec::new();

    match &face.surface {
        SurfaceGeom::Plane(_) => {}
        SurfaceGeom::Cylinder(c) => {
            // Silhouette condition: (cos u * x + sin u * y) · v = 0
            let vx = v.dot(c.frame.x_axis);
            let vy = v.dot(c.frame.y_axis);
            if vx.hypot(vy) > 1e-6 {
                let u1 = (-vx).atan2(vy).rem_euclid(TAU);
                let u2 = (u1 + PI).rem_euclid(TAU);
                let (v0, v1) = c.domain_v();
                let n_steps = 32usize;
                for &u_sil in &[u1, u2] {
                    let mut run = Vec::new();
                    for k in 0..=n_steps {
                        let vv = v0 + (v1 - v0) * (k as f64) / (n_steps as f64);
                        if tbrep.point_in_trimmed_face(fid, DVec2::new(u_sil, vv)) {
                            run.push(c.evaluate(u_sil, vv).point);
                        } else if run.len() >= 2 {
                            curves.push(std::mem::take(&mut run));
                        } else {
                            run.clear();
                        }
                    }
                    if run.len() >= 2 {
                        curves.push(run);
                    }
                }
            }
        }
        SurfaceGeom::Cone(c) => {
            // Normal n(u) = cos α (cos u x + sin u y) - sin α z = 0 => cos(u)*vx + sin(u)*vy = tan(α)*vz
            let vx = v.dot(c.frame.x_axis);
            let vy = v.dot(c.frame.y_axis);
            let vz = v.dot(c.frame.z_axis);
            let r_ab = vx.hypot(vy);
            let rhs = c.half_angle.tan() * vz;
            if r_ab > 1e-6 && rhs.abs() < r_ab - 1e-6 {
                let phi0 = vy.atan2(vx);
                let delta = (rhs / r_ab).clamp(-1.0, 1.0).acos();
                let u1 = (phi0 + delta).rem_euclid(TAU);
                let u2 = (phi0 - delta).rem_euclid(TAU);
                let (v0, v1) = c.domain_v();
                let v_lo = v0.max(1e-3);
                let n_steps = 32usize;
                for &u_sil in &[u1, u2] {
                    let mut run = Vec::new();
                    for k in 0..=n_steps {
                        let vv = v_lo + (v1 - v_lo) * (k as f64) / (n_steps as f64);
                        if tbrep.point_in_trimmed_face(fid, DVec2::new(u_sil, vv)) {
                            run.push(c.evaluate(u_sil, vv).point);
                        } else if run.len() >= 2 {
                            curves.push(std::mem::take(&mut run));
                        } else {
                            run.clear();
                        }
                    }
                    if run.len() >= 2 {
                        curves.push(run);
                    }
                }
            }
        }
        SurfaceGeom::Sphere(s) => {
            // Exact great circle orthogonal to `view_dir`
            let e1 = camera.right;
            let e2 = camera.up;
            let n_seg = 48usize;
            let mut run = Vec::new();
            for k in 0..=n_seg {
                let a = TAU * (k as f64) / (n_seg as f64);
                let dir = e1 * a.cos() + e2 * a.sin();
                let pt = s.frame.origin + dir * s.radius;
                let lx = dir.dot(s.frame.x_axis);
                let ly = dir.dot(s.frame.y_axis);
                let lz = dir.dot(s.frame.z_axis);
                let u = ly.atan2(lx).rem_euclid(TAU);
                let lat = lz.clamp(-1.0, 1.0).asin();
                if tbrep.point_in_trimmed_face(fid, DVec2::new(u, lat)) {
                    run.push(pt);
                } else if run.len() >= 2 {
                    curves.push(std::mem::take(&mut run));
                } else {
                    run.clear();
                }
            }
            if run.len() >= 2 {
                curves.push(run);
            }
        }
        SurfaceGeom::Torus(_) | SurfaceGeom::Bezier(_) | SurfaceGeom::Nurbs(_) => {
            // Marching-squares zero-contour of f(u, v) = n(u, v) · view_dir = 0
            let (u0, u1) = face.surface.domain_u();
            let (v0, v1) = face.surface.domain_v();
            let nu = 28usize;
            let nv = 20usize;
            let mut fvals = vec![0.0_f64; (nu + 1) * (nv + 1)];
            for i in 0..=nu {
                let u = u0 + (u1 - u0) * (i as f64) / (nu as f64);
                for j in 0..=nv {
                    let vv = v0 + (v1 - v0) * (j as f64) / (nv as f64);
                    let n = face.surface.eval(u, vv).normal().unwrap_or(DVec3::Z);
                    fvals[i * (nv + 1) + j] = n.dot(v);
                }
            }
            for i in 0..nu {
                let ua = u0 + (u1 - u0) * (i as f64) / (nu as f64);
                let ub = u0 + (u1 - u0) * ((i + 1) as f64) / (nu as f64);
                for j in 0..nv {
                    let va = v0 + (v1 - v0) * (j as f64) / (nv as f64);
                    let vb = v0 + (v1 - v0) * ((j + 1) as f64) / (nv as f64);
                    let f00 = fvals[i * (nv + 1) + j];
                    let f10 = fvals[(i + 1) * (nv + 1) + j];
                    let f11 = fvals[(i + 1) * (nv + 1) + (j + 1)];
                    let f01 = fvals[i * (nv + 1) + (j + 1)];
                    let corners = [
                        (DVec2::new(ua, va), f00),
                        (DVec2::new(ub, va), f10),
                        (DVec2::new(ub, vb), f11),
                        (DVec2::new(ua, vb), f01),
                    ];
                    let mut crossings = Vec::new();
                    for e in 0..4 {
                        let (pa, fa) = corners[e];
                        let (pb, fb) = corners[(e + 1) % 4];
                        if (fa > 0.0 && fb <= 0.0) || (fa <= 0.0 && fb > 0.0) {
                            let t = fa / (fa - fb);
                            crossings.push(pa + (pb - pa) * t);
                        }
                    }
                    if crossings.len() == 2 {
                        let mid = 0.5 * (crossings[0] + crossings[1]);
                        if tbrep.point_in_trimmed_face(fid, mid) {
                            let p0 = face.surface.eval(crossings[0].x, crossings[0].y).point;
                            let p1 = face.surface.eval(crossings[1].x, crossings[1].y).point;
                            curves.push(vec![p0, p1]);
                        }
                    }
                }
            }
        }
    }

    curves
}
