//! What a continuity check says, and what it allows.

use kernel_class_a::Continuity;
use kernel_math::DVec3;

/// What the locator looks for, and the largest reading that still passes at each level.
#[derive(Debug, Clone, Copy)]
pub struct ContinuityOptions {
    /// Edges further apart than this do not count as meeting.
    pub search_distance: f64,
    /// Stations along each side of a boundary.
    pub stations: usize,
    /// Largest gap for `G0`.
    pub position: f64,
    /// Largest angle between tangents or tangent planes for `G1`, in degrees.
    pub angle_deg: f64,
    /// Largest curvature difference for `G2`, in percent of the larger curvature.
    pub curvature_percent: f64,
    /// Largest difference in curvature rate for `G3`, in percent of the larger rate, or of the
    /// square of the curvature if that is larger.
    pub rate_percent: f64,
    /// Curvature that counts as flat; differences below it are zero percent.
    pub flat_curvature: f64,
}

impl Default for ContinuityOptions {
    fn default() -> Self {
        Self {
            search_distance: 0.1,
            stations: 33,
            position: 1e-3,
            angle_deg: 0.1,
            curvature_percent: 5.0,
            rate_percent: 10.0,
            flat_curvature: 1e-7,
        }
    }
}

/// The largest reading along a joint, and where it is.
#[derive(Debug, Clone, Copy, Default)]
pub struct Worst {
    pub value: f64,
    pub point: DVec3,
}

impl Worst {
    fn include(&mut self, value: f64, point: DVec3) {
        if value > self.value || self.value == 0.0 {
            *self = Self { value, point };
        }
    }
}

/// Worst readings of a joint at every level.
#[derive(Debug, Clone, Copy, Default)]
pub struct ContinuityReadout {
    /// `G0`: gap.
    pub gap: Worst,
    /// `G1`: angle in degrees.
    pub angle_deg: Worst,
    /// `G2`: curvature difference in percent of the larger curvature.
    pub curvature_percent: Worst,
    /// `G2`: curvature difference.
    pub curvature: Worst,
    /// `G3`: difference in the change of curvature per length, in percent.
    pub rate_percent: Worst,
    /// `G3`: difference in the change of curvature per length.
    pub rate: Worst,
}

impl ContinuityReadout {
    /// Highest level at which every reading up to it passes, or `None` if there is a gap.
    pub fn level(&self, o: &ContinuityOptions) -> Option<Continuity> {
        let checks = [
            (self.gap.value <= o.position, Continuity::G0),
            (self.angle_deg.value <= o.angle_deg, Continuity::G1),
            (
                self.curvature_percent.value <= o.curvature_percent,
                Continuity::G2,
            ),
            (self.rate_percent.value <= o.rate_percent, Continuity::G3),
        ];
        checks.iter().take_while(|c| c.0).last().map(|c| c.1)
    }

    pub(super) fn include(&mut self, o: &ContinuityOptions, at: DVec3, r: &Reading) {
        let size = r.curvature.1;
        let flat = o.flat_curvature;
        let share = |diff: f64, of: f64, floor: f64| {
            if diff <= floor {
                0.0
            } else {
                100.0 * diff / of
            }
        };
        self.gap.include(r.gap, at);
        self.angle_deg.include(r.angle_deg, at);
        self.curvature.include(r.curvature.0, at);
        self.curvature_percent
            .include(share(r.curvature.0, size, flat), at);
        self.rate.include(r.rate.0, at);
        // A rate that takes a length of 1000 to build up a flat curvature counts as zero too.
        self.rate_percent
            .include(share(r.rate.0, r.rate.1.max(size * size), 1e-3 * flat), at);
    }
}

/// Readings at one point. Curvature and rate hold the difference and the larger value.
pub(super) struct Reading {
    pub(super) gap: f64,
    pub(super) angle_deg: f64,
    pub(super) curvature: (f64, f64),
    pub(super) rate: (f64, f64),
}
