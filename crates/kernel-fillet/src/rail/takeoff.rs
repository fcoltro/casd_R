//! How a section with even curvature leaves a surface.

use kernel_class_a::Continuity;
use kernel_geom::SurfaceEval;
use kernel_math::{DVec3, DVec4};

use crate::rail::space::lift;

/// How a polynomial section leaves one side.
#[derive(Debug, Clone, Copy)]
pub(crate) struct Takeoff<'a> {
    pub point: DVec3,
    /// Surface to follow, with its unit normal.
    pub target: Option<(&'a SurfaceEval, DVec3)>,
    /// Unit direction into the blend, tangent to the surface for `G1` and above.
    pub dir: DVec3,
    /// Length of the first derivative.
    pub speed: f64,
    pub continuity: Continuity,
    /// Shifts the innermost control point of this side along `dir`, in units of the control point
    /// spacing. This changes the fullness of the middle without changing the continuity.
    pub crown: f64,
}

impl Takeoff<'_> {
    /// Control points this side defines besides the end point. Two are kept even below `G2`, which
    /// gives every section a handle to shape its middle.
    fn handles(&self) -> usize {
        if self.continuity == Continuity::G3 {
            3
        } else {
            2
        }
    }

    /// The side's control points for a section of degree `n`, starting with the end point.
    fn control_points(&self, n: usize) -> Vec<DVec3> {
        let m = self.handles();
        let mut d = [self.point, self.dir * self.speed, DVec3::ZERO, DVec3::ZERO];
        if let Some((t, nrm)) = self.target {
            if self.continuity >= Continuity::G2 {
                d[2] = nrm * path_normal(t, nrm, d[1], DVec3::ZERO)[1];
            }
            if self.continuity >= Continuity::G3 {
                d[3] = nrm * path_normal(t, nrm, d[1], d[2])[2];
            }
        }
        // Finite differences of the control points: Δᵏ = d_k (n − k)! / n!.
        let mut scale = 1.0;
        for (k, dk) in d.iter_mut().enumerate().skip(1) {
            scale /= (n + 1 - k) as f64;
            *dk = *dk * scale;
        }
        let choose = [
            [1.0, 0.0, 0.0, 0.0],
            [1.0, 1.0, 0.0, 0.0],
            [1.0, 2.0, 1.0, 0.0],
            [1.0, 3.0, 3.0, 1.0],
        ];
        let mut out: Vec<DVec3> = (0..=m)
            .map(|k| (0..=k).fold(DVec3::ZERO, |acc, j| acc + d[j] * choose[k][j]))
            .collect();
        out[m] += self.dir * (self.crown * self.speed / n as f64);
        out
    }
}

fn path_normal(t: &SurfaceEval, n: DVec3, s1: DVec3, s2: DVec3) -> [f64; 3] {
    kernel_class_a::path_normal_derivs(t, n, s1, s2)
}

/// Single-span polynomial section of the lowest degree (at least 5) that meets both sides.
pub(crate) fn polynomial_section(a: &Takeoff, b: &Takeoff) -> Vec<DVec4> {
    let n = a.handles() + b.handles() + 1;
    let mut rows = a.control_points(n);
    rows.extend(b.control_points(n).into_iter().rev());
    rows.into_iter().map(|p| lift(p, 1.0)).collect()
}
