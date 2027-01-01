//! What a fillet can be: its size and its section.

use kernel_class_a::{Continuity, SurfaceSeamReport};
use kernel_geom::NurbsSurface;
use kernel_math::DVec3;

use crate::error::FilletError;
use crate::rail::tolerances::BlendTolerances;
use crate::rail::trim::BlendRail;

/// Size of a blend along its rail, as a function of the rail fraction `0..=1`.
#[derive(Debug, Clone, PartialEq)]
pub enum SizeLaw {
    Constant(f64),
    Linear {
        start: f64,
        end: f64,
    },
    /// `(fraction, size)` in increasing order. Sizes change smoothly (`C²`) between keys and are
    /// level at each key. On a closed rail the first and last sizes must be equal.
    Keys(Vec<(f64, f64)>),
}

impl SizeLaw {
    pub fn eval(&self, t: f64) -> f64 {
        match self {
            Self::Constant(r) => *r,
            Self::Linear { start, end } => start + (end - start) * t,
            Self::Keys(keys) => {
                let i = keys.partition_point(|k| k.0 <= t);
                match (i.checked_sub(1).and_then(|j| keys.get(j)), keys.get(i)) {
                    (Some(a), Some(b)) => {
                        let x = (t - a.0) / (b.0 - a.0);
                        a.1 + (b.1 - a.1) * x * x * x * (10.0 + x * (6.0 * x - 15.0))
                    }
                    (Some(k), None) | (None, Some(k)) => k.1,
                    (None, None) => f64::NAN,
                }
            }
        }
    }

    pub(super) fn validate(&self) -> Result<(), FilletError> {
        let good = |r: f64| r.is_finite() && r > 0.0;
        let ok = match self {
            Self::Constant(r) => good(*r),
            Self::Linear { start, end } => good(*start) && good(*end),
            Self::Keys(k) => {
                !k.is_empty()
                    && k.iter().all(|(t, r)| (0.0..=1.0).contains(t) && good(*r))
                    && k.windows(2).all(|w| w[0].0 < w[1].0)
            }
        };
        if ok {
            Ok(())
        } else {
            Err(FilletError::InvalidRadius)
        }
    }
}

/// Shape of the fillet's cross-section and the meaning of its size.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum FilletSection {
    /// Straight line, which only touches both surfaces (`G0`). The size is the radius of the ball
    /// that sets the contact curves, which at a right angle is the distance to the corner.
    Linear,
    /// Circular arc (`G1`). The size is the radius.
    Circular,
    /// Circular arc (`G1`). The size is the distance between the two contact curves, which gives
    /// a band of even width where the angle between the surfaces changes.
    Chordal,
    /// Conic section (`G1`). The size is the radius of the ball that sets the contact curves. At a
    /// form factor of `1.0` it is the arc; see [`FilletSection::Curvature`] for other values.
    Conic { form_factor: f64 },
    /// Polynomial section joining with `G2` or `G3` continuity. The size is the radius of the ball
    /// that sets the contact curves.
    Curvature {
        continuity: Continuity,
        /// `0.1..=2.0`. At `1.0` the section is close to the arc; larger values pull it into the
        /// corner, smaller ones flatten it.
        form_factor: f64,
    },
}

#[derive(Debug, Clone)]
pub struct SurfaceFilletOptions {
    pub section: FilletSection,
    pub size: SizeLaw,
    /// Put the ball on the side opposite to the normal `S_u × S_v` of the first surface.
    pub flip_a: bool,
    /// The same for the second surface.
    pub flip_b: bool,
    /// When the surfaces meet in several places, fillet the one nearest to this point (default:
    /// the longest).
    pub near: Option<DVec3>,
    pub tolerances: BlendTolerances,
}

impl SurfaceFilletOptions {
    pub fn new(section: FilletSection, size: SizeLaw) -> Self {
        Self {
            section,
            size,
            flip_a: false,
            flip_b: false,
            near: None,
            tolerances: BlendTolerances::default(),
        }
    }
}

#[derive(Debug, Clone)]
pub struct SurfaceFilletResult {
    /// `u` runs from the first surface to the second, `v` along the fillet.
    pub surface: NurbsSurface,
    /// Contact curves, at the same `v` on both surfaces. [`BlendRail::trim`] trims a surface back
    /// to its rail.
    pub rail_a: BlendRail,
    pub rail_b: BlendRail,
    /// Measured continuity to each surface.
    pub seam_a: SurfaceSeamReport,
    pub seam_b: SurfaceSeamReport,
    pub is_closed: bool,
    /// Largest distance from the exact sections, measured between the interpolated ones.
    pub max_section_deviation: f64,
    /// Every tolerance is met. Check this: the best surface is returned even if not.
    pub converged: bool,
}
