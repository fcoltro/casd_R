//! Zebra, highlight line and isophote shading of trimmed and untrimmed surfaces.
//!
//! All three follow the surface normal. Stripes that break at a seam show a missing `G1` join,
//! stripes with a corner a missing `G2` join.

use std::f64::consts::TAU;

use kernel_geom::{ParametricSurface, SurfaceEval};
use kernel_math::{DVec2, DVec3};

use crate::differential::surfaces::ZebraConfig;
use crate::face::EvalFace;

#[derive(Debug, Clone, Copy)]
pub enum ShadingMode {
    /// Reflection of a striped environment, seen from a fixed direction.
    Zebra(ZebraConfig),
    /// Reflection of parallel light lines that does not depend on the viewer: a point is lit by the
    /// line that its surface normal points at.
    Highlight {
        /// A point of the plane that holds the lines.
        origin: DVec3,
        /// Normal of that plane.
        plane_normal: DVec3,
        /// Direction of the lines.
        line: DVec3,
        /// Distance from one line to the next.
        spacing: f64,
    },
    /// Bands of equal angle between the normal and a light direction.
    Isophote {
        light: DVec3,
        /// Angle from one band to the next.
        step_deg: f64,
    },
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ShadeValue {
    /// Position across the stripes. It grows by 1 from one stripe to the next.
    pub stripe: f64,
    /// Brightness from -1 to 1, highest at the middle of a stripe.
    pub intensity: f64,
}

/// Shades one point of a surface. `None` where it has no normal, or where the normal misses the
/// plane of the highlight lines.
pub fn shade_point(e: &SurfaceEval, mode: &ShadingMode) -> Option<ShadeValue> {
    let n = e.normal()?;
    let angle = |a: DVec3, b: DVec3| a.cross(b).length().atan2(a.dot(b));
    let stripe = match *mode {
        ShadingMode::Zebra(c) => {
            let v = c.view_dir.normalize();
            let reflected = n * (2.0 * v.dot(n)) - v;
            c.frequency * angle(reflected, c.stripe_axis) / TAU
        }
        ShadingMode::Highlight {
            origin,
            plane_normal,
            line,
            spacing,
        } => {
            let d = plane_normal.normalize();
            let across = d.cross(line).normalize();
            let slope = n.dot(d);
            if slope.abs() < 1e-9 {
                return None;
            }
            let hit = e.point + n * ((origin - e.point).dot(d) / slope);
            (hit - origin).dot(across) / spacing
        }
        ShadingMode::Isophote { light, step_deg } => angle(n, light).to_degrees() / step_deg,
    };
    let intensity = (TAU * stripe).cos();
    stripe
        .is_finite()
        .then_some(ShadeValue { stripe, intensity })
}

/// Shades a face on a regular grid of `nu × nv` points, `v` running fastest. Points off the face
/// are `None`.
pub fn shade_face(
    face: EvalFace<'_>,
    mode: &ShadingMode,
    nu: usize,
    nv: usize,
) -> Vec<Option<ShadeValue>> {
    let (nu, nv) = (nu.max(2), nv.max(2));
    let at = |(a, b): (f64, f64), i: usize, n: usize| a + (b - a) * (i as f64 / (n - 1) as f64);
    let (du, dv) = (face.surface.domain_u(), face.surface.domain_v());
    let point = |i: usize| DVec2::new(at(du, i / nv, nu), at(dv, i % nv, nv));
    let shade = |p: DVec2| {
        face.contains(p)
            .then(|| shade_point(&face.eval(p), mode))
            .flatten()
    };
    (0..nu * nv).map(|i| shade(point(i))).collect()
}
