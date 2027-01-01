//! The surface of a curve that moves along a line.

use kernel_math::DVec3;

use crate::curves::nurbs::NurbsCurve;
use crate::surfaces::nurbs::NurbsSurface;
use crate::traits::GeomError;

/// **Exact Rational NURBS Linear Extrusion** of any open or closed 3D `NurbsCurve` along
/// `direction` by `distance`, producing an exact degree-`(p, 1)` rational `NurbsSurface` sheet
/// that preserves exact curve weights (e.g., exact circular arcs extrude to exact cylindrical sheets).
pub fn extrude_curve_to_nurbs(
    curve: &NurbsCurve,
    direction: DVec3,
    distance: f64,
) -> Result<NurbsSurface, GeomError> {
    if direction.length_squared() < 1e-14 || distance.abs() < 1e-12 {
        return Err(GeomError::InvalidParameter(
            "extrude direction must be non-zero and distance must be non-zero",
        ));
    }
    let delta = direction.normalize() * distance;
    let ctrl = curve.control_points_hom();
    let nu = ctrl.len();
    let mut points = Vec::with_capacity(nu * 2);
    let mut weights = Vec::with_capacity(nu * 2);
    for &h in ctrl {
        let p = h.truncate() / h.w;
        points.push(p);
        weights.push(h.w);
        points.push(p + delta);
        weights.push(h.w);
    }
    NurbsSurface::new(
        curve.degree(),
        1,
        curve.knots().to_vec(),
        vec![0.0, 0.0, 1.0, 1.0],
        nu,
        2,
        &points,
        &weights,
    )
}
