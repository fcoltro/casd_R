use kernel_geom::{NurbsSurface, ParametricSurface, SurfaceEval};
use kernel_math::{DVec2, DVec3, IntervalBox3};
use kernel_ssi::{SsiConfig, intersect_surfaces};

use crate::rolling_ball::FilletError;

/// Exact analytical offset surface `O(u, v) = S(u, v) + offset * n(u, v)` with exact
/// first derivatives via differentiation of `m = S_u × S_v` (used for Choi & Ju 1989 rolling-ball SSI).
#[derive(Debug, Clone, Copy)]
pub struct OffsetSurface<'a, S: ParametricSurface> {
    pub base: &'a S,
    pub offset: f64,
}

impl<'a, S: ParametricSurface> ParametricSurface for OffsetSurface<'a, S> {
    fn domain_u(&self) -> (f64, f64) {
        self.base.domain_u()
    }
    fn domain_v(&self) -> (f64, f64) {
        self.base.domain_v()
    }
    fn is_periodic_u(&self) -> bool {
        self.base.is_periodic_u()
    }
    fn is_periodic_v(&self) -> bool {
        self.base.is_periodic_v()
    }
    fn bounding_box(&self) -> IntervalBox3 {
        self.base.bounding_box().inflate(self.offset.abs())
    }

    fn evaluate(&self, u: f64, v: f64) -> SurfaceEval {
        let e = self.base.evaluate(u, v);
        let m = e.du.cross(e.dv);
        let m_len = m.length();
        if m_len < 1e-14 {
            return e;
        }
        let n = m / m_len;
        let mu = e.duu.cross(e.dv) + e.du.cross(e.duv);
        let mv = e.duv.cross(e.dv) + e.du.cross(e.dvv);
        let nu = (mu - mu.dot(n) * n) / m_len;
        let nv = (mv - mv.dot(n) * n) / m_len;

        SurfaceEval {
            point: e.point + self.offset * n,
            du: e.du + self.offset * nu,
            dv: e.dv + self.offset * nv,
            duu: e.duu,
            duv: e.duv,
            dvv: e.dvv,
            duuu: DVec3::ZERO,
            duuv: DVec3::ZERO,
            duvv: DVec3::ZERO,
            dvvv: DVec3::ZERO,
        }
    }
}

/// Output of Choi & Ju (1989) curved-surface rolling-ball fillet construction.
#[derive(Debug, Clone)]
pub struct CurvedFilletResult {
    /// Exact rational NURBS rolling-ball blend surface (`u` = circular cross-section, `v` = spine).
    pub surface: NurbsSurface,
    /// Rolling-ball center spine points `O_A ∩ O_B`.
    pub spine: Vec<DVec3>,
    /// Contact curve points on surface A.
    pub contact_a: Vec<DVec3>,
    /// Contact curve points on surface B.
    pub contact_b: Vec<DVec3>,
    /// Synchronized `(u, v)` contact pcurve on surface A (for B-Rep face trimming).
    pub contact_uv_a: Vec<DVec2>,
    /// Synchronized `(u, v)` contact pcurve on surface B (for B-Rep face trimming).
    pub contact_uv_b: Vec<DVec2>,
    /// Whether the rolling-ball fillet spine forms a closed loop.
    pub is_closed: bool,
    /// Maximum rolling-ball radius error across all evaluated fillet points.
    pub max_radius_error: f64,
}

/// Constructs a constant-radius rolling-ball fillet (`NurbsSurface`) between ANY two curved
/// `ParametricSurface`s (`surf_a` and `surf_b`) using Choi & Ju (1989) offset-surface SSI:
///
/// 1. Builds analytical `OffsetSurface`s `O_A = S_A + sign_a * r * n_A` and `O_B = S_B + sign_b * r * n_B`.
/// 2. Intersects `O_A ∩ O_B` via `kernel-ssi` to obtain the exact spine + contact parameters `(u_a, v_a, u_b, v_b)`.
/// 3. Sweeps exact rational quadratic circular cross-sections tangent to both curved surfaces.
pub fn create_curved_rolling_ball_fillet<SA: ParametricSurface, SB: ParametricSurface>(
    surf_a: &SA,
    sign_a: f64,
    surf_b: &SB,
    sign_b: f64,
    radius: f64,
    ssi_cfg: SsiConfig,
) -> Result<CurvedFilletResult, FilletError> {
    if radius <= 0.0 || !radius.is_finite() {
        return Err(FilletError::InvalidRadius);
    }

    let off_a = OffsetSurface {
        base: surf_a,
        offset: sign_a.signum() * radius,
    };
    let off_b = OffsetSurface {
        base: surf_b,
        offset: sign_b.signum() * radius,
    };

    let ssi = intersect_surfaces(&off_a, &off_b, ssi_cfg);
    // Pick the longest intersection spine branch
    let branch = ssi
        .curves
        .into_iter()
        .max_by_key(|c| c.points.len())
        .ok_or(FilletError::DegenerateCorner)?;

    if branch.points.len() < 2 {
        return Err(FilletError::DegenerateCorner);
    }

    let mut stations = branch.points;
    if branch.is_closed {
        stations.push(stations[0]);
    }

    let nv = stations.len();
    let mut spine = Vec::with_capacity(nv);
    let mut contact_a = Vec::with_capacity(nv);
    let mut contact_b = Vec::with_capacity(nv);
    let mut contact_uv_a = Vec::with_capacity(nv);
    let mut contact_uv_b = Vec::with_capacity(nv);

    // Row-major control net: 3 rows in u (rational quadratic arc) x nv columns in v
    let mut points = vec![DVec3::ZERO; 3 * nv];
    let mut weights = vec![1.0; 3 * nv];

    for (j, st) in stations.iter().enumerate() {
        let center = st.point;
        let pa = surf_a.evaluate(st.ua, st.va).point;
        let pb = surf_b.evaluate(st.ub, st.vb).point;

        let ra = (pa - center).normalize();
        let rb = (pb - center).normalize();
        let cos_2a = ra.dot(rb).clamp(-1.0, 1.0);
        let half_angle = 0.5 * cos_2a.acos();
        let cos_a = half_angle.cos().max(1e-3);

        // Exact rational Bézier shoulder point M for circular arc from pa to pb around center:
        // M = center + (r / cos(α)) * normalize(ra + rb)
        let bisector = (ra + rb).normalize();
        let shoulder = center + (radius / cos_a) * bisector;

        spine.push(center);
        contact_a.push(pa);
        contact_b.push(pb);
        contact_uv_a.push(DVec2::new(st.ua, st.va));
        contact_uv_b.push(DVec2::new(st.ub, st.vb));

        points[j] = pa;
        weights[j] = 1.0;
        points[nv + j] = shoulder;
        weights[nv + j] = cos_a;
        points[2 * nv + j] = pb;
        weights[2 * nv + j] = 1.0;
    }

    // Chord-length parameterized clamped knot vector along v (degree 1 piecewise-exact circular sweep)
    let mut chord_params = vec![0.0; nv];
    let mut total_len = 0.0;
    for j in 1..nv {
        total_len += (spine[j] - spine[j - 1]).length().max(1e-9);
        chord_params[j] = total_len;
    }
    if total_len > 1e-12 {
        for p in &mut chord_params {
            *p /= total_len;
        }
    }

    let mut knots_v = Vec::with_capacity(nv + 2);
    knots_v.push(0.0);
    knots_v.extend_from_slice(&chord_params);
    knots_v.push(1.0);

    let surface = NurbsSurface::new(
        2,
        1,
        vec![0.0, 0.0, 0.0, 1.0, 1.0, 1.0],
        knots_v,
        3,
        nv,
        &points,
        &weights,
    )?;

    // Measure worst-case radius error across sampled cross-sections
    let mut max_rad_err = 0.0_f64;
    for (j, &c) in spine.iter().enumerate() {
        let v = chord_params[j];
        for ku in 0..=4 {
            let u = ku as f64 / 4.0;
            let pt = surface.evaluate(u, v).point;
            max_rad_err = max_rad_err.max(((pt - c).length() - radius).abs());
        }
    }

    Ok(CurvedFilletResult {
        surface,
        spine,
        contact_a,
        contact_b,
        contact_uv_a,
        contact_uv_b,
        is_closed: branch.is_closed,
        max_radius_error: max_rad_err,
    })
}

#[cfg(test)]
mod tests {
    use kernel_geom::{Cylinder, Plane};

    use super::*;

    #[test]
    fn curved_rolling_ball_fillet_cylinder_to_plane_exact_toroidal_ring() {
        // Vertical cylinder (R = 1.5, outward normal +radial) meeting horizontal plane z = 0 (+Z normal)
        let cyl = Cylinder::new(DVec3::ZERO, 1.5, 4.0).unwrap();
        let plane = Plane::from_origin_normal(DVec3::ZERO, DVec3::Z)
            .unwrap()
            .with_bounds((-4.0, 4.0), (-4.0, 4.0));

        let r_fillet = 0.4;
        let res = create_curved_rolling_ball_fillet(
            &cyl,
            1.0,
            &plane,
            1.0,
            r_fillet,
            SsiConfig {
                step_size: 0.2,
                ..SsiConfig::default()
            },
        )
        .unwrap();

        // Spine must be an exact circle at radius R + r = 1.9, height z = r = 0.4!
        assert!(res.spine.len() >= 12);
        assert!(
            res.max_radius_error < 1e-10,
            "Rolling-ball cross-section radius error = {}",
            res.max_radius_error
        );
        for &c in &res.spine {
            assert!((c.z - r_fillet).abs() < 1e-9);
            let rho = (c.x * c.x + c.y * c.y).sqrt();
            assert!((rho - (1.5 + r_fillet)).abs() < 1e-9);
        }
    }
}
