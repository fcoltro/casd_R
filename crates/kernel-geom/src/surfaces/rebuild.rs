//! The same surface with other degrees and numbers of spans.

use crate::fitting::{SurfaceExplicitControl, fit_surface_sampler};
use crate::numeric::angle_deg;
use crate::numeric::linspace;
use crate::surfaces::curvature::robust_normal;
use crate::surfaces::nurbs::NurbsSurface;
use crate::traits::{GeomError, ParametricSurface};

/// Output of Alias **Explicit Control Surface Rebuild** (`rebuild_surface`).
#[derive(Debug, Clone)]
pub struct RebuildSurfaceResult {
    pub surface: NurbsSurface,
    /// Worst parametric position deviation `|S_new(u, v) − S(u, v)|` (upper-bounds the Hausdorff gap).
    pub max_position_deviation: f64,
    /// Worst normal deviation in degrees.
    pub max_normal_deviation_deg: f64,
}

/// Alias **Explicit Control Surface Rebuild**: refits any `ParametricSurface` to a non-rational
/// B-spline of exact `(deg_u, deg_v, spans_u, spans_v)` over the same parameter domain, with exactly
/// interpolated corners and locked (corner-constrained least-squares) boundary curves. Reports the
/// worst parametric position deviation and normal deviation over a dense validation grid.
pub fn rebuild_surface<S: ParametricSurface + ?Sized>(
    surface: &S,
    control: SurfaceExplicitControl,
) -> Result<RebuildSurfaceResult, GeomError> {
    control.validate()?;
    let du = surface.domain_u();
    let dv = surface.domain_v();
    let rebuilt = fit_surface_sampler(|u, v| Ok(surface.evaluate(u, v).point), du, dv, control)?;
    let mu = (4 * control.nu() + 1).clamp(41, 241);
    let mv = (4 * control.nv() + 1).clamp(41, 241);
    let mut max_pos = 0.0_f64;
    let mut max_ang = 0.0_f64;
    for &u in &linspace(du.0, du.1, mu) {
        for &v in &linspace(dv.0, dv.1, mv) {
            let a = surface.evaluate(u, v).point;
            let b = rebuilt.evaluate(u, v).point;
            max_pos = max_pos.max((a - b).length());
            if let (Some(na), Some(nb)) =
                (robust_normal(surface, u, v), robust_normal(&rebuilt, u, v))
            {
                max_ang = max_ang.max(angle_deg(na, nb));
            }
        }
    }
    Ok(RebuildSurfaceResult {
        surface: rebuilt,
        max_position_deviation: max_pos,
        max_normal_deviation_deg: max_ang,
    })
}
