use std::fmt;

use kernel_math::{DVec3, Interval, IntervalBox3};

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
                write!(
                    f,
                    "control point grid mismatch: expected {expected} points, got {actual}"
                )
            }
            Self::InvalidKnotVectorLength { expected, actual } => {
                write!(
                    f,
                    "invalid knot vector length: expected {expected}, got {actual}"
                )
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
        if len > 1e-14 { Some(n / len) } else { None }
    }
}

/// Conservative 3D spatial enclosure and Gauss-map normal cone of a surface sub-patch.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct CertifiedPatchBounds {
    /// Spatial bounding box enclosing every surface point `S(u, v)` on the sub-patch.
    pub bbox: IntervalBox3,
    /// Interval box enclosing a positively-scaled normal vector `α(u, v) * N(u, v)` (`α > 0`).
    pub normal_box: IntervalBox3,
    /// Unit axis of the enclosing Gauss-map normal cone.
    pub avg_normal: DVec3,
    /// Guaranteed lower bound on `N(u, v) · avg_normal` (`cos(cone_half_angle)`).
    /// `-1.0` indicates the normal cone could span the full sphere (e.g. near a pole/singularity).
    pub cos_cone_half_angle: f64,
    /// `true` when `bbox` and `normal_box` come from a mathematically certified convex-hull or
    /// interval-arithmetic enclosure (not point sampling).
    pub is_certified: bool,
}

impl CertifiedPatchBounds {
    /// Derives a provably conservative Gauss-map normal cone from an interval normal vector box.
    pub fn from_boxes(bbox: IntervalBox3, normal_box: IntervalBox3, is_certified: bool) -> Self {
        if !normal_box.is_bounded() {
            return Self {
                bbox,
                normal_box,
                avg_normal: DVec3::Z,
                cos_cone_half_angle: -1.0,
                is_certified,
            };
        }
        let c = normal_box.center();
        let len = c.length();
        if len <= 1e-18 {
            return Self {
                bbox,
                normal_box,
                avg_normal: DVec3::Z,
                cos_cone_half_angle: -1.0,
                is_certified,
            };
        }
        let avg_normal = c / len;
        // Closed ball centered at `c` with radius `r` strictly contains `normal_box`.
        let r = (0.5 * normal_box.extents().length()).next_up().next_up();
        if !r.is_finite() || r >= len {
            return Self {
                bbox,
                normal_box,
                avg_normal,
                cos_cone_half_angle: -1.0,
                is_certified,
            };
        }
        let sin_alpha = (r / len).next_up().min(1.0);
        let cos_cone_half_angle = (1.0 - sin_alpha * sin_alpha)
            .max(0.0)
            .sqrt()
            .next_down()
            .clamp(-1.0, 1.0);
        Self {
            bbox,
            normal_box,
            avg_normal,
            cos_cone_half_angle,
            is_certified,
        }
    }
}

/// Core parametric 3D curve interface.
pub trait ParametricCurve: Send + Sync {
    fn domain(&self) -> (f64, f64);
    fn evaluate(&self, t: f64) -> CurveEval;
    fn bounding_box(&self) -> IntervalBox3;

    /// Conservative bounding box over the sub-interval `t`.
    /// Concrete curve types override this with exact convex-hull / de Casteljau enclosures.
    fn sub_bounding_box(&self, t: Interval) -> IntervalBox3 {
        let mut pts = [DVec3::ZERO; 5];
        let mut max_sag = 0.0_f64;
        let w = t.width();
        for (k, slot) in pts.iter_mut().enumerate() {
            let param = t.min + w * (k as f64) * 0.25;
            let e = self.evaluate(param);
            *slot = e.point;
            max_sag = max_sag.max(0.25 * w * w * e.d2.length());
        }
        IntervalBox3::from_points(&pts).inflate(max_sag + 1e-6)
    }
}

/// Core parametric 3D surface interface.
pub trait ParametricSurface: Send + Sync {
    fn domain_u(&self) -> (f64, f64);
    fn domain_v(&self) -> (f64, f64);
    fn evaluate(&self, u: f64, v: f64) -> SurfaceEval;
    fn bounding_box(&self) -> IntervalBox3;

    /// Conservative spatial bounding box and Gauss-map normal cone over `[u] × [v]`.
    /// All core analytic, Bézier, and NURBS surfaces override this with mathematically certified
    /// convex-hull / interval-arithmetic enclosures.
    fn sub_bounds(&self, u: Interval, v: Interval) -> CertifiedPatchBounds {
        let mut pts = [DVec3::ZERO; 16];
        let mut norms = [DVec3::ZERO; 16];
        let mut norm_count = 0usize;
        let mut sum_n = DVec3::ZERO;
        let mut max_sag = 0.0_f64;

        let du = u.width();
        let dv = v.width();
        let mut idx = 0;
        for iu in 0..4 {
            let uu = u.min + (iu as f64 / 3.0) * du;
            for iv in 0..4 {
                let vv = v.min + (iv as f64 / 3.0) * dv;
                let e = self.evaluate(uu, vv);
                pts[idx] = e.point;
                if let Some(n) = e.normal() {
                    norms[norm_count] = n;
                    norm_count += 1;
                    sum_n += n;
                }
                let sag = 0.25
                    * (du * du * e.duu.length()
                        + 2.0 * du * dv * e.duv.length()
                        + dv * dv * e.dvv.length());
                max_sag = max_sag.max(sag);
                idx += 1;
            }
        }
        let bbox = IntervalBox3::from_points(&pts).inflate(max_sag + 1e-6);
        let normal_box = if norm_count > 0 {
            IntervalBox3::from_points(&norms[..norm_count])
        } else {
            IntervalBox3::from_intervals(Interval::ENTIRE, Interval::ENTIRE, Interval::ENTIRE)
        };
        let avg_normal = if sum_n.length_squared() > 1e-16 {
            sum_n.normalize()
        } else {
            DVec3::Z
        };
        let mut min_dot = 1.0_f64;
        for &n in &norms[..norm_count] {
            min_dot = min_dot.min(n.dot(avg_normal));
        }
        CertifiedPatchBounds {
            bbox,
            normal_box,
            avg_normal,
            cos_cone_half_angle: if norm_count > 0 {
                min_dot.clamp(-1.0, 1.0)
            } else {
                -1.0
            },
            is_certified: false,
        }
    }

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
