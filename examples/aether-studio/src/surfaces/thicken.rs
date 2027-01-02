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

/// The same faces at a distance.
#[derive(Debug)]
pub struct Offset {
    pub faces: Vec<TrimmedNurbsSurface>,
    /// Edges that met before and no longer do.
    pub open_edges: usize,
    /// Whether a surface bends more tightly than the distance somewhere, so that it runs back.
    pub folds: bool,
}

/// Whether the surface at a distance runs backwards somewhere.
fn folds_back(from: &NurbsSurface, to: &NurbsSurface) -> bool {
    const N: usize = 32;
    let (u, v) = (from.domain_u(), from.domain_v());
    let at = |d: (f64, f64), k: usize| d.0 + (d.1 - d.0) * (k as f64 + 0.5) / N as f64;
    (0..N * N).any(|k| {
        let (s, t) = (at(u, k / N), at(v, k % N));
        let (a, b) = (from.evaluate(s, t), to.evaluate(s, t));
        // Where both ways run back, the normal is the same again.
        a.du.cross(a.dv).dot(b.du.cross(b.dv)) < 0.0 || a.du.dot(b.du) < 0.0 && a.dv.dot(b.dv) < 0.0
    })
}

/// The faces of an object at a distance, along their normals.
pub fn offset(faces: &[TrimmedNurbsSurface], distance: f64) -> Result<Offset, GeomError> {
    // A far copy is a large one.
    let far = distance.abs();
    let tolerance = (1e-3 * far).clamp(1e-5, 1e-3).max(1e-5 * far);
    let mut folds = false;
    let moved = faces
        .iter()
        .map(|f| {
            let r = offset_surface_nurbs(&f.surface, distance, tolerance, None)?;
            folds |= folds_back(&f.surface, &r.surface);
            Ok(TrimmedNurbsSurface {
                surface: r.surface,
                ..f.clone()
            })
        })
        .collect::<Result<Vec<_>, GeomError>>()?;
    let near = 10.0 * tolerance;
    let edges = |faces: &[TrimmedNurbsSurface]| -> Vec<Vec<FaceEdge>> {
        faces.iter().map(|f| face_edges(f, tolerance)).collect()
    };
    let (before, after) = (edges(faces), edges(&moved));
    let mut open_edges = 0;
    for (i, mine) in before.iter().enumerate() {
        for (j, others) in before.iter().enumerate().skip(i + 1) {
            for (k, edge) in mine.iter().enumerate() {
                for (l, other) in others.iter().enumerate() {
                    let still = (after[i].get(k).zip(after[j].get(l)))
                        .is_some_and(|(a, b)| a.meets(b, near));
                    open_edges += usize::from(edge.meets(other, near) && !still);
                }
            }
        }
    }
    Ok(Offset {
        faces: moved,
        open_edges,
        folds,
    })
}

/// Gives the faces of an object a thickness, from `low` to `high` along their normals.
pub fn thicken(
    faces: &[TrimmedNurbsSurface],
    low: f64,
    high: f64,
) -> Result<Vec<TrimmedNurbsSurface>, GeomError> {
    let tolerance = 1e-3 * (high - low).abs();
    let edges: Vec<Vec<FaceEdge>> = faces.iter().map(|f| face_edges(f, tolerance)).collect();
    let mut out = Vec::new();
    for (i, f) in faces.iter().enumerate() {
        let side = |d: f64| -> Result<TrimmedNurbsSurface, GeomError> {
            if d == 0.0 {
                return Ok(f.clone());
            }
            Ok(TrimmedNurbsSurface {
                surface: offset_surface_nurbs(&f.surface, d, tolerance, None)?.surface,
                ..f.clone()
            })
        };
        let (over, under) = (side(high)?, side(low)?);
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
