//! A surface at a distance from another, exactly.

use kernel_geom::{ParametricSurface, SurfaceEval};
use kernel_math::{DVec3, IntervalBox3};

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
