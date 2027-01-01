use std::fmt;

use kernel_geom::{BezierSurface, NurbsSurface};
use kernel_math::DVec3;

#[derive(Debug, Clone, PartialEq)]
pub enum FilletError {
    InvalidRadius,
    DegenerateCorner,
    InvalidParameter(&'static str),
    /// No ball of the requested size touches both surfaces on the chosen sides.
    DoesNotFit,
    /// A rail ends inside the surface, so it does not cut it in two.
    RailDoesNotDivideSurface,
    /// The seam of a closed surface cuts the kept part in several pieces.
    TrimSplitBySeam,
    Fill(kernel_variational::FillError),
    Geom(kernel_geom::GeomError),
}

impl From<kernel_geom::GeomError> for FilletError {
    fn from(e: kernel_geom::GeomError) -> Self {
        Self::Geom(e)
    }
}

impl From<kernel_variational::FillError> for FilletError {
    fn from(e: kernel_variational::FillError) -> Self {
        Self::Fill(e)
    }
}

impl fmt::Display for FilletError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::InvalidRadius => write!(f, "fillet radius must be strictly positive"),
            Self::DegenerateCorner => write!(f, "degenerate or parallel planes cannot be filleted"),
            Self::InvalidParameter(msg) => write!(f, "invalid fillet parameter: {msg}"),
            Self::DoesNotFit => write!(f, "the blend does not fit between the surfaces"),
            Self::RailDoesNotDivideSurface => write!(f, "the rail does not divide the surface"),
            Self::TrimSplitBySeam => write!(f, "the surface's seam divides the trimmed part"),
            Self::Fill(e) => write!(f, "corner fill failed: {e}"),
            Self::Geom(e) => write!(f, "geometry error: {e}"),
        }
    }
}

impl std::error::Error for FilletError {}

/// Constant or linearly-varying rolling-ball fillet radius law along the spine `v in [0, 1]`.
#[derive(Debug, Clone, Copy)]
pub enum FilletRadius {
    Constant(f64),
    Variable { start: f64, end: f64 },
}

impl FilletRadius {
    #[inline]
    pub fn eval(self, v: f64) -> f64 {
        match self {
            Self::Constant(r) => r,
            Self::Variable { start, end } => start * (1.0 - v) + end * v,
        }
    }

    fn is_valid(self) -> bool {
        match self {
            Self::Constant(r) => r > 0.0 && r.is_finite(),
            Self::Variable { start, end } => {
                start > 0.0 && end > 0.0 && start.is_finite() && end.is_finite()
            }
        }
    }
}

/// Builds an exact rational NURBS (`Deg 2 x Deg 1`) G1 circular rolling-ball fillet
/// along a straight edge segment from `edge_start` to `edge_end` where two planes
/// with outward unit normals `normal_a` and `normal_b` meet.
pub fn create_g1_rolling_ball_fillet(
    edge_start: DVec3,
    edge_end: DVec3,
    normal_a: DVec3,
    normal_b: DVec3,
    radius: FilletRadius,
) -> Result<NurbsSurface, FilletError> {
    if !radius.is_valid() {
        return Err(FilletError::InvalidRadius);
    }
    let na = normal_a.normalize();
    let nb = normal_b.normalize();
    let cos_theta = na.dot(nb).clamp(-1.0, 1.0);
    if cos_theta.abs() > 0.9999 {
        return Err(FilletError::DegenerateCorner);
    }

    let edge_vec = edge_end - edge_start;
    if edge_vec.length_squared() < 1e-18 {
        return Err(FilletError::DegenerateCorner);
    }
    let axis = edge_vec.normalize();
    // Inward tangent directions along face A and face B perpendicular to the edge
    let mut ta = axis.cross(na).normalize();
    if ta.dot(nb) > 0.0 {
        ta = -ta;
    }
    let mut tb = axis.cross(nb).normalize();
    if tb.dot(na) > 0.0 {
        tb = -tb;
    }

    // Half-angle α between normals (0 < α < π/2); tangent setback distance = r * tan(α)
    let half_angle = 0.5 * cos_theta.acos();
    let w_mid = half_angle.cos();
    let tan_half = half_angle.tan();

    let mut points = Vec::with_capacity(6);
    let mut weights = Vec::with_capacity(6);

    // u in [0, 1] is the rational quadratic arc (3 CVs), v in [0, 1] is linear along the edge (2 CVs)
    let ends = [(edge_start, radius.eval(0.0)), (edge_end, radius.eval(1.0))];
    for i in 0..3 {
        for &(base, r) in &ends {
            let d = r * tan_half;
            let p = match i {
                0 => base + d * ta,
                1 => base,
                _ => base + d * tb,
            };
            points.push(p);
            weights.push(if i == 1 { w_mid } else { 1.0 });
        }
    }

    let surf = NurbsSurface::new(
        2,
        1,
        vec![0.0, 0.0, 0.0, 1.0, 1.0, 1.0],
        vec![0.0, 0.0, 1.0, 1.0],
        3,
        2,
        &points,
        &weights,
    )?;
    Ok(surf)
}

/// Builds a Class-A single-span **Degree 5 × Degree 1 `BezierSurface`** with exact **G2 curvature
/// continuity** (`κ = 0` at both planar tangent boundaries, smooth bell-shaped curvature profile)
/// along an edge segment where two planes with outward unit normals `normal_a` and `normal_b` meet.
///
/// Matches Autodesk Alias's `Surface Fillet (G2 Curvature, Single-Span Deg 5)` mathematical form.
pub fn create_g2_class_a_fillet(
    edge_start: DVec3,
    edge_end: DVec3,
    normal_a: DVec3,
    normal_b: DVec3,
    radius: FilletRadius,
    fullness: f64,
) -> Result<BezierSurface, FilletError> {
    if !radius.is_valid() {
        return Err(FilletError::InvalidRadius);
    }
    let na = normal_a.normalize();
    let nb = normal_b.normalize();
    let cos_theta = na.dot(nb).clamp(-1.0, 1.0);
    if cos_theta.abs() > 0.9999 {
        return Err(FilletError::DegenerateCorner);
    }
    let edge_vec = edge_end - edge_start;
    if edge_vec.length_squared() < 1e-18 {
        return Err(FilletError::DegenerateCorner);
    }
    let axis = edge_vec.normalize();
    let mut ta = axis.cross(na).normalize();
    if ta.dot(nb) > 0.0 {
        ta = -ta;
    }
    let mut tb = axis.cross(nb).normalize();
    if tb.dot(na) > 0.0 {
        tb = -tb;
    }

    let half_angle = 0.5 * cos_theta.acos();
    let tan_half = half_angle.tan();
    let f = fullness.clamp(0.15, 0.95);

    // For a Degree 5 Bézier curve to have G2 continuity (zero curvature) with a flat plane at u = 0 and u = 1:
    // P0, P1, P2 MUST be collinear along face A's tangent `ta`,
    // and P5, P4, P3 MUST be collinear along face B's tangent `tb`!
    let mut grid = Vec::with_capacity(12);
    let ends = [(edge_start, radius.eval(0.0)), (edge_end, radius.eval(1.0))];

    for i in 0..6 {
        for &(base, r) in &ends {
            let d = r * tan_half;
            let pa0 = base + d * ta;
            let pb0 = base + d * tb;
            let p = match i {
                0 => pa0,
                1 => pa0 - (0.35 * f * d) * ta,
                2 => pa0 - (0.75 * f * d) * ta,
                3 => pb0 - (0.75 * f * d) * tb,
                4 => pb0 - (0.35 * f * d) * tb,
                _ => pb0,
            };
            grid.push(p);
        }
    }

    Ok(BezierSurface::new(5, 1, grid)?)
}

#[cfg(test)]
mod tests {
    use kernel_geom::ParametricSurface;

    use super::*;

    #[test]
    fn g1_rolling_ball_fillet_has_exact_constant_radius() {
        let r = 1.25;
        let fillet = create_g1_rolling_ball_fillet(
            DVec3::ZERO,
            DVec3::new(0.0, 0.0, 5.0),
            DVec3::X,
            DVec3::Y,
            FilletRadius::Constant(r),
        )
        .unwrap();

        // Center of rolling ball at z = 2.5 is (-r, -r, 2.5)
        let center = DVec3::new(-r, -r, 2.5);
        for k in 0..=10 {
            let u = k as f64 / 10.0;
            let pt = fillet.evaluate(u, 0.5).point;
            assert!(((pt - center).length() - r).abs() < 1e-12);
        }
    }

    #[test]
    fn g2_class_a_fillet_has_zero_curvature_at_both_planar_boundaries() {
        let fillet = create_g2_class_a_fillet(
            DVec3::ZERO,
            DVec3::new(0.0, 0.0, 5.0),
            DVec3::X,
            DVec3::Y,
            FilletRadius::Variable {
                start: 0.8,
                end: 1.6,
            },
            0.85,
        )
        .unwrap();

        // Cross-section curve curvature at u = 0 and u = 1 must be identically 0 (G2 with planar walls!)
        for u in [0.0, 1.0] {
            let e = fillet.evaluate(u, 0.5);
            let k_vec = e.du.cross(e.duu);
            assert!(
                k_vec.length() < 1e-12,
                "Expected exact G2 zero curvature at u={u}, got {}",
                k_vec.length()
            );
        }
    }
}
