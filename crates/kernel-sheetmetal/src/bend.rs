use std::f64::consts::PI;

/// Bend fold direction relative to the parent flange's `+Z` normal.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum BendDirection {
    /// Folds upward toward `+Z` of the parent flange.
    Up,
    /// Folds downward toward `-Z` of the parent flange.
    Down,
}

/// Global sheet-metal gauge & bend-table parameters.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SheetMetalParams {
    /// Sheet stock thickness `t` (> 0).
    pub thickness: f64,
    /// Default inside bend radius `R_in` (> 0).
    pub default_bend_radius: f64,
    /// Neutral-axis K-factor in `(0.0, 1.0)` (typical air-bent steel `0.33..0.50`).
    pub k_factor: f64,
    /// Automatic bend-relief slot width for partial-width flanges.
    pub relief_width: f64,
    /// Automatic bend-relief slot depth past the bend tangent line.
    pub relief_depth: f64,
}

impl Default for SheetMetalParams {
    fn default() -> Self {
        Self {
            thickness: 1.5,
            default_bend_radius: 1.5,
            k_factor: 0.44,
            relief_width: 1.5,
            relief_depth: 2.0,
        }
    }
}

/// Exact neutral-axis **Bend Allowance**: arc length of the neutral axis across a bend of
/// `angle_rad` (`0 < angle_rad <= π`), inside radius `r_in`, thickness `t`, and `k_factor`:
/// `BA = θ * (R_in + K * t)`.
#[inline]
pub fn bend_allowance(angle_rad: f64, r_in: f64, thickness: f64, k_factor: f64) -> f64 {
    angle_rad.abs() * (r_in + k_factor * thickness)
}

/// Exact **Outside Setback** from the sharp outside mold-line apex to the bend tangent line:
/// `OSSB = (R_in + t) * tan(θ / 2)` (defined for `0 < θ < π`).
#[inline]
pub fn outside_setback(angle_rad: f64, r_in: f64, thickness: f64) -> f64 {
    (r_in + thickness) * (0.5 * angle_rad.abs()).tan()
}

/// Exact **Bend Deduction** subtracted from the sum of two outside mold-line leg lengths:
/// `BD = 2 * OSSB - BA`.
#[inline]
pub fn bend_deduction(angle_rad: f64, r_in: f64, thickness: f64, k_factor: f64) -> f64 {
    2.0 * outside_setback(angle_rad, r_in, thickness)
        - bend_allowance(angle_rad, r_in, thickness, k_factor)
}

/// DIN 6935 empirical K-factor estimator from inside bend radius `r_in` and `thickness`:
/// smoothly approaches `0.5` as `R/t -> ∞` and `~0.32` for tight `R/t = 0.5` bends.
pub fn din6935_k_factor(r_in: f64, thickness: f64) -> f64 {
    let ratio = (r_in / thickness.max(1e-9)).max(0.1);
    if ratio >= 5.0 {
        0.5
    } else {
        (0.65 + 0.5 * ratio.log10()).clamp(0.28, 0.5) * 0.5
    }
}

/// Exact cross-sectional area of a circular bend arc of inner radius `r_in`, thickness `t`,
/// and angle `angle_rad` (`0.5 * θ * ((r_in + t)^2 - r_in^2) = θ * t * (r_in + 0.5 * t)`).
#[inline]
pub fn bend_arc_cross_section_area(angle_rad: f64, r_in: f64, thickness: f64) -> f64 {
    let r_out = r_in + thickness;
    0.5 * angle_rad.abs() * (r_out * r_out - r_in * r_in)
}

/// Clamps and validates a sheet metal bend angle in radians `(0, π]`.
#[inline]
pub fn is_valid_bend_angle(angle_rad: f64) -> bool {
    angle_rad.is_finite() && angle_rad > 1e-4 && angle_rad <= PI + 1e-9
}
