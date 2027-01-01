//! The smallest radius of surfaces.

use kernel_geom::principal_curvatures;
use kernel_math::DVec2;

use crate::face::EvalFace;
use crate::shape::curves::MinRadius;

/// Tightest bends of a face.
#[derive(Debug, Clone, Copy)]
pub struct SurfaceRadius {
    /// Tightest bend of all, or `None` for a flat face.
    pub min: Option<MinRadius<DVec2>>,
    /// Tightest bend towards the normal `du × dv`.
    pub towards_normal: Option<MinRadius<DVec2>>,
    /// Tightest bend away from the normal.
    pub away_from_normal: Option<MinRadius<DVec2>>,
}

/// Smallest radius of curvature on a face, with `n` stations across each knot span to start from.
pub fn min_surface_radius(face: EvalFace<'_>, n: usize) -> SurfaceRadius {
    let uvs = face.samples(n);
    let flat = 1e-10 / face.size().max(1e-300);
    let tightest = |side: f64| {
        let k = |p| {
            let (a, b) = principal_curvatures(&face.eval(p))?;
            Some((side * a).max(side * b))
        };
        let (at, k) = face.maximize(&uvs, n, (4, 1e-10), &k)?;
        (k > flat).then(|| MinRadius {
            radius: 1.0 / k,
            at,
            point: face.eval(at).point,
        })
    };
    let (towards_normal, away_from_normal) = (tightest(1.0), tightest(-1.0));
    let both = [towards_normal, away_from_normal].into_iter().flatten();
    SurfaceRadius {
        min: both.min_by(|a, b| a.radius.total_cmp(&b.radius)),
        towards_normal,
        away_from_normal,
    }
}
