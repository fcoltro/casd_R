//! Surfaces of a curve that moves along one or two others.

use kernel_math::DVec3;

use crate::fitting::{chord_length_params, interpolate_surface_grid};
use crate::surfaces::nurbs::NurbsSurface;
use crate::traits::{GeomError, ParametricCurve};

/// Orthogonal frame `(origin, tangent, r_axis, s_axis)` along a sweep rail curve.
#[derive(Debug, Clone, Copy)]
pub struct BishopFrame {
    pub origin: DVec3,
    pub tangent: DVec3,
    pub r_axis: DVec3,
    pub s_axis: DVec3,
}

/// Computes exact **Double-Reflection Rotation-Minimizing Frames (RMF / Bishop Frames)**
/// along any 3D curve (Wang, Jüttler, Zheng & Liu, ACM TOG 27(1), 2008).
/// Eliminates Frenet-frame 180° flips at inflection points and straight segments.
pub fn compute_bishop_frames<C: ParametricCurve>(
    rail: &C,
    stations: usize,
) -> Result<Vec<BishopFrame>, GeomError> {
    let n = stations.max(2);
    let (t0, t1) = rail.domain();
    let mut pts = Vec::with_capacity(n);
    let mut tangents = Vec::with_capacity(n);
    for k in 0..n {
        let t = t0 + (t1 - t0) * (k as f64) / ((n - 1) as f64);
        let e = rail.evaluate(t);
        let tan = e.d1.normalize();
        if tan.length_squared() < 0.25 {
            return Err(GeomError::InvalidParameter(
                "degenerate zero-tangent rail curve",
            ));
        }
        pts.push(e.point);
        tangents.push(tan);
    }

    // Initial orthonormal reference vector r0 orthogonal to t0
    let t_init = tangents[0];
    let hint = if t_init.z.abs() < 0.9 {
        DVec3::Z
    } else {
        DVec3::X
    };
    let r0 = (hint - hint.dot(t_init) * t_init).normalize();
    let s0 = t_init.cross(r0).normalize();

    let mut frames = Vec::with_capacity(n);
    frames.push(BishopFrame {
        origin: pts[0],
        tangent: t_init,
        r_axis: r0,
        s_axis: s0,
    });

    // Double-reflection method (Wang et al. 2008, Eq. 5-8): 4th-order accurate RMF propagation
    for i in 0..(n - 1) {
        let prev = frames[i];
        let v1 = pts[i + 1] - pts[i];
        let c1 = v1.length_squared();
        let (r_l, t_l) = if c1 > 1e-24 {
            let r_l = prev.r_axis - (2.0 / c1) * v1.dot(prev.r_axis) * v1;
            let t_l = prev.tangent - (2.0 / c1) * v1.dot(prev.tangent) * v1;
            (r_l, t_l)
        } else {
            (prev.r_axis, prev.tangent)
        };

        let v2 = tangents[i + 1] - t_l;
        let c2 = v2.length_squared();
        let r_next_raw = if c2 > 1e-24 {
            r_l - (2.0 / c2) * v2.dot(r_l) * v2
        } else {
            r_l
        };
        let t_next = tangents[i + 1];
        let r_next = (r_next_raw - r_next_raw.dot(t_next) * t_next).normalize();
        let s_next = t_next.cross(r_next).normalize();
        frames.push(BishopFrame {
            origin: pts[i + 1],
            tangent: t_next,
            r_axis: r_next,
            s_axis: s_next,
        });
    }

    Ok(frames)
}

/// **1-Rail Sweep** along `rail` using exact **Rotation-Minimizing Bishop Frames**:
/// maps the 2D profile curve `profile(u) = (x(u), y(u))` (embedded in the XY plane of `profile`)
/// into each station frame `origin + x * r_axis + y * s_axis` and interpolates a smooth `NurbsSurface`.
pub fn sweep_one_rail<R: ParametricCurve, P: ParametricCurve>(
    rail: &R,
    profile: &P,
    u_samples: usize,
    v_stations: usize,
) -> Result<NurbsSurface, GeomError> {
    let nu = u_samples.max(5);
    let nv = v_stations.max(5);
    let frames = compute_bishop_frames(rail, nv)?;

    let (pu0, pu1) = profile.domain();
    let params_u: Vec<f64> = (0..nu).map(|i| i as f64 / (nu - 1) as f64).collect();
    let prof_pts: Vec<DVec3> = params_u
        .iter()
        .map(|&u| profile.evaluate(pu0 + u * (pu1 - pu0)).point)
        .collect();

    let mut grid = vec![DVec3::ZERO; nu * nv];
    for (j, f) in frames.iter().enumerate() {
        for (i, &pp) in prof_pts.iter().enumerate() {
            grid[i * nv + j] = f.origin + pp.x * f.r_axis + pp.y * f.s_axis + pp.z * f.tangent;
        }
    }

    let rail_pts: Vec<DVec3> = frames.iter().map(|f| f.origin).collect();
    let params_v = chord_length_params(&rail_pts);
    interpolate_surface_grid(nu, nv, 3, 3, &params_u, &params_v, &grid)
}

/// **2-Rail Sweep** smoothly scaling and orienting `profile` between `rail_a(v)` (`u = 0`)
/// and `rail_b(v)` (`u = 1`) at every station along `v in [0, 1]`.
pub fn sweep_two_rails<RA: ParametricCurve, RB: ParametricCurve, P: ParametricCurve>(
    rail_a: &RA,
    rail_b: &RB,
    profile: &P,
    u_samples: usize,
    v_stations: usize,
) -> Result<NurbsSurface, GeomError> {
    let nu = u_samples.max(5);
    let nv = v_stations.max(5);
    let (a0, a1) = rail_a.domain();
    let (b0, b1) = rail_b.domain();
    let (p0, p1) = profile.domain();

    let params_u: Vec<f64> = (0..nu).map(|i| i as f64 / (nu - 1) as f64).collect();
    let prof_start = profile.evaluate(p0).point;
    let prof_end = profile.evaluate(p1).point;
    let prof_chord = prof_end - prof_start;
    let prof_len = prof_chord.length();
    if prof_len < 1e-12 {
        return Err(GeomError::InvalidParameter(
            "2-rail profile start and end points coincide",
        ));
    }
    let prof_x = prof_chord / prof_len;
    // Decompose profile into normalized chord coordinate alpha in [0, 1] + transverse offset vector
    let prof_local: Vec<(f64, f64, f64)> = {
        let hint = if prof_x.z.abs() < 0.9 {
            DVec3::Z
        } else {
            DVec3::Y
        };
        let prof_z = (hint - hint.dot(prof_x) * prof_x).normalize();
        let prof_y = prof_z.cross(prof_x).normalize();
        params_u
            .iter()
            .map(|&u| {
                let d = profile.evaluate(p0 + u * (p1 - p0)).point - prof_start;
                (
                    d.dot(prof_x) / prof_len,
                    d.dot(prof_y) / prof_len,
                    d.dot(prof_z) / prof_len,
                )
            })
            .collect()
    };

    let mut grid = vec![DVec3::ZERO; nu * nv];
    let mut mid_spine = Vec::with_capacity(nv);
    let mut prev_up: Option<DVec3> = None;

    for j in 0..nv {
        let s = j as f64 / (nv - 1) as f64;
        let ea = rail_a.evaluate(a0 + s * (a1 - a0));
        let eb = rail_b.evaluate(b0 + s * (b1 - b0));
        let span_vec = eb.point - ea.point;
        let span_len = span_vec.length();
        if span_len < 1e-12 {
            return Err(GeomError::InvalidParameter(
                "2-rail curves intersect/collapse",
            ));
        }
        let x_ax = span_vec / span_len;
        let tan_avg = (ea.d1.normalize() + eb.d1.normalize()).normalize();
        let mut z_ax = x_ax.cross(tan_avg);
        if z_ax.length_squared() < 1e-10 {
            let hint = prev_up.unwrap_or(DVec3::Z);
            z_ax = hint - hint.dot(x_ax) * x_ax;
        }
        z_ax = z_ax.normalize();
        if let Some(pu) = prev_up
            && z_ax.dot(pu) < 0.0
        {
            z_ax = -z_ax;
        }
        prev_up = Some(z_ax);
        let y_ax = z_ax.cross(x_ax).normalize();
        mid_spine.push((ea.point + eb.point) * 0.5);

        for (i, &(lx, ly, lz)) in prof_local.iter().enumerate() {
            grid[i * nv + j] = ea.point + span_len * (lx * x_ax + ly * y_ax + lz * z_ax);
        }
    }

    let params_v = chord_length_params(&mid_spine);
    interpolate_surface_grid(nu, nv, 3, 3, &params_u, &params_v, &grid)
}

#[cfg(test)]
mod tests {

    use super::*;
    use crate::curves::bezier::BezierCurve;
    use crate::traits::ParametricSurface;

    #[test]
    fn bishop_rmf_sweep_has_zero_twist_flip_through_inflection_curve() {
        // S-shaped inflection rail where classical Frenet frame flips 180 degrees at t = 0.5!
        let rail = BezierCurve::new(vec![
            DVec3::new(0.0, 0.0, 0.0),
            DVec3::new(2.0, 2.5, 0.4),
            DVec3::new(4.0, -2.5, 0.4),
            DVec3::new(6.0, 0.0, 0.0),
        ])
        .unwrap();
        let frames = compute_bishop_frames(&rail, 25).unwrap();
        // Verify smooth non-flipping RMF: adjacent r_axis dot products must stay > 0.9!
        for w in frames.windows(2) {
            assert!(
                w[0].r_axis.dot(w[1].r_axis) > 0.9,
                "Bishop RMF unexpectedly twisted: dot={}",
                w[0].r_axis.dot(w[1].r_axis)
            );
        }
        let profile = BezierCurve::new(vec![
            DVec3::new(-0.3, 0.0, 0.0),
            DVec3::new(0.0, 0.4, 0.0),
            DVec3::new(0.3, 0.0, 0.0),
        ])
        .unwrap();
        let swept = sweep_one_rail(&rail, &profile, 7, 15).unwrap();
        assert!(swept.evaluate(0.5, 0.5).normal().is_some());
    }
}
