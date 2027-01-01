//! Triangles of trimmed surfaces.

use kernel_math::{DVec2, DVec3};

use crate::mesh::triangulate::constrained_delaunay_2d;
use crate::surfaces::trimmed::{TrimLoop2D, TrimmedNurbsSurface};
use crate::traits::ParametricSurface;

/// Triangles on a surface.
#[derive(Debug, Clone, Default)]
pub struct SurfaceMesh {
    pub positions: Vec<DVec3>,
    pub normals: Vec<DVec3>,
    /// The parameters of each point.
    pub uv: Vec<DVec2>,
    pub triangles: Vec<[u32; 3]>,
}

impl TrimmedNurbsSurface {
    /// Triangles that follow the trims, on a grid of at least this many lines.
    pub fn tessellate(&self, nu: usize, nv: usize) -> SurfaceMesh {
        let (nu, nv) = (nu.max(4), nv.max(4));
        let ((u0, u1), (v0, v1)) = (self.surface.domain_u(), self.surface.domain_v());
        let (su, sv) = ((u1 - u0).max(1e-9), (v1 - v0).max(1e-9));
        let to_unit = |p: &DVec2| DVec2::new((p.x - u0) / su, (p.y - v0) / sv);
        let step = DVec2::new(1.0 / (nu - 1) as f64, 1.0 / (nv - 1) as f64);
        let unit = |l: &TrimLoop2D| l.points_uv.iter().map(to_unit).collect::<Vec<_>>();
        let outer =
            subdivide_loop_max_edge_uv(&unit(&self.outer_loop), step.x * 1.25, step.y * 1.25);
        let holes: Vec<Vec<DVec2>> = self.inner_loops.iter().map(unit).collect();
        let inside: Vec<DVec2> = (1..nu - 1)
            .flat_map(|i| {
                (1..nv - 1).map(move |j| DVec2::new(i as f64 * step.x, j as f64 * step.y))
            })
            .collect();
        let flat = constrained_delaunay_2d(&outer, &holes, &inside, 0.25 * step.x.min(step.y));
        let uv: Vec<DVec2> = flat
            .vertices
            .iter()
            .map(|p| DVec2::new(u0 + p.x * su, v0 + p.y * sv))
            .collect();
        let at: Vec<_> = uv.iter().map(|p| self.surface.evaluate(p.x, p.y)).collect();
        // At a pole the normal is that of a point beside it.
        let middle = DVec2::new(0.5 * (u0 + u1), 0.5 * (v0 + v1));
        let normal = |e: &crate::traits::SurfaceEval, p: DVec2| {
            e.normal().or_else(|| {
                let p = p + (middle - p) * 1e-4;
                self.surface.evaluate(p.x, p.y).normal()
            })
        };
        SurfaceMesh {
            positions: at.iter().map(|e| e.point).collect(),
            normals: at
                .iter()
                .zip(&uv)
                .map(|(e, p)| normal(e, *p).unwrap_or(DVec3::Z))
                .collect(),
            uv,
            triangles: flat.triangles.iter().map(|t| t.map(|i| i as u32)).collect(),
        }
    }
}

fn subdivide_loop_max_edge_uv(poly: &[DVec2], max_du: f64, max_dv: f64) -> Vec<DVec2> {
    let mut clean: Vec<DVec2> = Vec::with_capacity(poly.len());
    for &p in poly {
        if clean
            .last()
            .is_none_or(|&q| (p - q).length_squared() > 1e-18)
        {
            clean.push(p);
        }
    }
    while clean.len() >= 2 && (clean[0] - *clean.last().unwrap()).length_squared() <= 1e-18 {
        clean.pop();
    }
    let n = clean.len();
    if n < 3 || max_du <= 1e-12 || max_dv <= 1e-12 {
        return clean;
    }
    let mut out = Vec::with_capacity(n * 2);
    for i in 0..n {
        let a = clean[i];
        let b = clean[(i + 1) % n];
        let d = b - a;
        let metric = (d.x / max_du).hypot(d.y / max_dv);
        let steps = (metric.ceil() as usize).clamp(1, 256);
        for s in 0..steps {
            let t = (s as f64) / (steps as f64);
            out.push(a + t * d);
        }
    }
    out
}

/// Adds the triangles of faces together.
pub fn tessellate_faces(faces: &[TrimmedNurbsSurface], nu: usize, nv: usize) -> SurfaceMesh {
    let mut all = SurfaceMesh::default();
    for f in faces {
        let m = f.tessellate(nu, nv);
        let first = all.positions.len() as u32;
        all.positions.extend(m.positions);
        all.normals.extend(m.normals);
        all.uv.extend(m.uv);
        all.triangles
            .extend(m.triangles.iter().map(|t| t.map(|i| i + first)));
    }
    all
}
