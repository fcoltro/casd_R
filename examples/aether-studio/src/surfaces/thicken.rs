//! Gives surfaces a thickness: the two offset sides, and walls along the edges that are free.

use kernel_geom::{
    EdgeSide, GeomError, NurbsSurface, ParametricSurface, TrimmedNurbsSurface,
    interpolate_surface_grid, offset_surface_nurbs,
};
use kernel_math::{DVec2, DVec3};

use crate::objects::display::{FaceEdge, face_edges};

/// The place at a share of the length of a line on a surface.
fn along(uv: &[DVec2], share: f64) -> DVec2 {
    let whole: f64 = uv.windows(2).map(|w| (w[1] - w[0]).length()).sum();
    let mut left = whole * share;
    for w in uv.windows(2) {
        let d = (w[1] - w[0]).length();
        if left <= d && d > 0.0 {
            return w[0] + (w[1] - w[0]) * (left / d);
        }
        left -= d;
    }
    uv[uv.len() - 1]
}

/// The side between two offset surfaces, that looks away from the face.
fn wall(edge: &FaceEdge, sides: [&NurbsSurface; 2]) -> Result<NurbsSurface, GeomError> {
    const N: usize = 24;
    let at: Vec<f64> = (0..=N).map(|k| k as f64 / N as f64).collect();
    // All edges go round the face to the left, but for two sides of an untrimmed one.
    let back = matches!(edge.side, Some(EdgeSide::U0 | EdgeSide::V1));
    let points: Vec<DVec3> = at
        .iter()
        .flat_map(|t| {
            let p = along(&edge.uv, if back { 1.0 - t } else { *t });
            sides.map(|s| s.evaluate(p.x, p.y).point)
        })
        .collect();
    interpolate_surface_grid(N + 1, 2, 3, 1, &at, &[0.0, 1.0], &points)
}

/// Puts half of the thickness on both sides of the faces of an object.
pub fn thicken(
    faces: &[TrimmedNurbsSurface],
    thickness: f64,
) -> Result<Vec<TrimmedNurbsSurface>, GeomError> {
    let tolerance = 1e-3 * thickness.abs();
    let edges: Vec<Vec<FaceEdge>> = faces.iter().map(|f| face_edges(f, tolerance)).collect();
    let mut out = Vec::new();
    for (i, f) in faces.iter().enumerate() {
        let side = |d: f64| -> Result<TrimmedNurbsSurface, GeomError> {
            Ok(TrimmedNurbsSurface {
                surface: offset_surface_nurbs(&f.surface, d, tolerance, None)?.surface,
                ..f.clone()
            })
        };
        let (over, under) = (side(0.5 * thickness)?, side(-0.5 * thickness)?);
        for (k, edge) in edges[i].iter().enumerate() {
            let free = edges.iter().enumerate().all(|(j, others)| {
                others
                    .iter()
                    .enumerate()
                    .all(|(l, o)| (i, k) == (j, l) || !edge.meets(o, tolerance))
            });
            if free {
                out.push(TrimmedNurbsSurface::untrimmed(wall(
                    edge,
                    [&under.surface, &over.surface],
                )?));
            }
        }
        out.push(over);
        out.push(under.reversed());
    }
    Ok(out)
}
