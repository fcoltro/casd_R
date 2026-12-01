use std::fmt;

use kernel_math::{DVec3, IntervalBox3};

/// Errors returned during geometry construction or modification.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum GeomError {
    InvalidDegree(usize, usize),
    GridMismatch { expected: usize, actual: usize },
    InvalidKnotVectorLength { expected: usize, actual: usize },
    NonMonotonicKnots,
    NonPositiveWeight,
    InvalidParameter(&'static str),
}

impl fmt::Display for GeomError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::InvalidDegree(d, max) => write!(f, "invalid degree {d}: must be in 1..={max}"),
            Self::GridMismatch { expected, actual } => {
                write!(f, "control point grid mismatch: expected {expected} points, got {actual}")
            }
            Self::InvalidKnotVectorLength { expected, actual } => {
                write!(f, "invalid knot vector length: expected {expected}, got {actual}")
            }
            Self::NonMonotonicKnots => write!(f, "knot vector must be non-decreasing"),
            Self::NonPositiveWeight => write!(f, "all NURBS weights must be strictly positive"),
            Self::InvalidParameter(msg) => write!(f, "invalid geometric parameter: {msg}"),
        }
    }
}

impl std::error::Error for GeomError {}

/// Evaluation of a parametric 3D curve up to 3rd derivative (required for G3 continuity & torsion).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct CurveEval {
    pub point: DVec3,
    pub d1: DVec3,
    pub d2: DVec3,
    pub d3: DVec3,
}

/// Evaluation of a parametric 3D surface up to 3rd partial derivatives.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SurfaceEval {
    pub point: DVec3,
    pub du: DVec3,
    pub dv: DVec3,
    pub duu: DVec3,
    pub duv: DVec3,
    pub dvv: DVec3,
    pub duuu: DVec3,
    pub duuv: DVec3,
    pub duvv: DVec3,
    pub dvvv: DVec3,
}

impl SurfaceEval {
    /// Unit surface normal `normalize(du × dv)`. Returns `None` at a singular/degenerate point.
    #[inline]
    pub fn normal(&self) -> Option<DVec3> {
        let n = self.du.cross(self.dv);
        let len = n.length();
        if len > 1e-14 {
            Some(n / len)
        } else {
            None
        }
    }
}

/// Core parametric 3D curve interface.
pub trait ParametricCurve: Send + Sync {
    fn domain(&self) -> (f64, f64);
    fn evaluate(&self, t: f64) -> CurveEval;
    fn bounding_box(&self) -> IntervalBox3;
}

/// Core parametric 3D surface interface.
pub trait ParametricSurface: Send + Sync {
    fn domain_u(&self) -> (f64, f64);
    fn domain_v(&self) -> (f64, f64);
    fn evaluate(&self, u: f64, v: f64) -> SurfaceEval;
    fn bounding_box(&self) -> IntervalBox3;

    /// Returns true if the surface is closed/periodic in `u` (e.g., Cylinder, Sphere, Torus).
    #[inline]
    fn is_periodic_u(&self) -> bool {
        false
    }

    /// Returns true if the surface is closed/periodic in `v` (e.g., Torus).
    #[inline]
    fn is_periodic_v(&self) -> bool {
        false
    }
}
