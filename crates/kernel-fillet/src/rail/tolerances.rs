//! How close a blend has to be.

use kernel_class_a::{Continuity, SurfaceSeamReport};

use crate::error::FilletError;

/// Accuracy a blend is refined to, and the limit on its size.
#[derive(Debug, Clone, Copy)]
pub struct BlendTolerances {
    /// Distance from the exact sections and from the surfaces the blend joins.
    pub position: f64,
    pub angle_deg: f64,
    /// Curvature error relative to that of a circle as large as the blend, `1 / size`, where the
    /// size is the fillet radius or the distance between the sides of a freeform blend.
    pub curvature: f64,
    /// Error of the curvature's rate of change relative to `1 / size²`.
    pub curvature_rate: f64,
    /// Largest number of spans along the rails.
    pub max_spans: usize,
}

impl Default for BlendTolerances {
    fn default() -> Self {
        Self {
            position: 1e-5,
            angle_deg: 0.05,
            curvature: 1e-2,
            curvature_rate: 5e-2,
            max_spans: 128,
        }
    }
}

impl BlendTolerances {
    pub(crate) fn validate(&self) -> Result<(), FilletError> {
        let all = [
            self.position,
            self.angle_deg,
            self.curvature,
            self.curvature_rate,
        ];
        if all.iter().all(|t| t.is_finite() && *t > 0.0) && self.max_spans > 0 {
            Ok(())
        } else {
            Err(FilletError::InvalidParameter("tolerances must be positive"))
        }
    }

    /// Worst error relative to the tolerances that apply at `level`.
    pub(super) fn score(&self, r: &SurfaceSeamReport, level: Continuity, size: f64) -> f64 {
        let mut s = r.max_position_gap / self.position;
        if level >= Continuity::G1 {
            s = s.max(r.max_normal_angle_deg / self.angle_deg);
        }
        if level >= Continuity::G2 {
            s = s.max(r.max_normal_curvature_diff * size / self.curvature);
        }
        if level >= Continuity::G3 {
            s = s.max(r.max_cross_curvature_rate_diff * size * size / self.curvature_rate);
        }
        s
    }
}
