//! The orders of continuity, `G0` to `G3`.

/// Geometric continuity order across a curve junction or surface seam.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub enum Continuity {
    /// Positional continuity (watertight join).
    G0,
    /// Tangent continuity (collinear unit tangents / shared tangent plane).
    G1,
    /// Curvature continuity (identical normal curvature vector across seam).
    G2,
    /// Curvature-rate / torsion continuity (identical `dκ/ds` across seam).
    G3,
}

impl Continuity {
    /// Minimum Bézier degree required to satisfy this continuity at one boundary
    /// while leaving at least one unconstrained CV at the opposite boundary.
    pub const fn min_degree_one_end(self) -> usize {
        match self {
            Self::G0 => 1,
            Self::G1 => 2,
            Self::G2 => 3,
            Self::G3 => 4,
        }
    }

    /// Recommended Class-A single-span degree (Alias standard: Deg 5 for G2, Deg 7 for G3)
    /// so both opposite boundaries can be constrained cleanly.
    pub const fn recommended_class_a_degree(self) -> usize {
        match self {
            Self::G0 => 1,
            Self::G1 => 3,
            Self::G2 => 5,
            Self::G3 => 7,
        }
    }

    /// Number of boundary CV rows locked by this continuity order (`k + 1`).
    pub const fn locked_rows(self) -> usize {
        match self {
            Self::G0 => 1,
            Self::G1 => 2,
            Self::G2 => 3,
            Self::G3 => 4,
        }
    }
}
