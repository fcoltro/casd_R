use std::fmt::Write as _;

use kernel_geom::ParametricSurface;
use kernel_math::DVec3;

use crate::differential::{ZebraConfig, analyze_surface_eval};

/// Vertex with exact analytical surface normal and Class-A curvature/Zebra diagnostics.
#[derive(Debug, Clone, Copy)]
pub struct DiagnosticVertex {
    pub position: DVec3,
    pub normal: DVec3,
    pub uv: [f64; 2],
    pub gaussian_k: f64,
    pub mean_h: f64,
    pub kappa_max: f64,
    pub kappa_min: f64,
    pub zebra: f64,
}

/// Watertight triangle mesh with per-vertex Class-A differential diagnostics.
#[derive(Debug, Clone)]
pub struct DiagnosticMesh {
    pub vertices: Vec<DiagnosticVertex>,
    pub triangles: Vec<[u32; 3]>,
}

impl DiagnosticMesh {
    /// Exports the mesh (positions, UVs, and exact analytical normals) to Wavefront `.obj` format.
    pub fn to_obj(&self, object_name: &str) -> String {
        let mut out = String::with_capacity(self.vertices.len() * 80);
        let _ = writeln!(out, "# Aether Kernel Class-A Diagnostic Mesh");
        let _ = writeln!(out, "o {object_name}");
        for v in &self.vertices {
            let _ = writeln!(
                out,
                "v {:.9} {:.9} {:.9}",
                v.position.x, v.position.y, v.position.z
            );
        }
        for v in &self.vertices {
            let _ = writeln!(out, "vt {:.9} {:.9}", v.uv[0], v.uv[1]);
        }
        for v in &self.vertices {
            let _ = writeln!(
                out,
                "vn {:.9} {:.9} {:.9}",
                v.normal.x, v.normal.y, v.normal.z
            );
        }
        for &[a, b, c] in &self.triangles {
            let (i, j, k) = (a + 1, b + 1, c + 1);
            let _ = writeln!(out, "f {i}/{i}/{i} {j}/{j}/{j} {k}/{k}/{k}");
        }
        out
    }
}

/// Parallel (`std::thread::scope`) structured tessellation of any `ParametricSurface`
/// with exact analytical normals, curvatures, and Zebra diagnostics.
pub fn tessellate_surface<S: ParametricSurface>(
    surface: &S,
    nu_steps: usize,
    nv_steps: usize,
    zebra_cfg: ZebraConfig,
) -> DiagnosticMesh {
    let nu = nu_steps.max(2);
    let nv = nv_steps.max(2);
    let (u0, u1) = surface.domain_u();
    let (v0, v1) = surface.domain_v();

    let n_threads = std::thread::available_parallelism()
        .map(|n| n.get())
        .unwrap_or(1)
        .min(nu);
    let rows_per_chunk = nu.div_ceil(n_threads);

    let mut vertices = vec![
        DiagnosticVertex {
            position: DVec3::ZERO,
            normal: DVec3::Z,
            uv: [0.0, 0.0],
            gaussian_k: 0.0,
            mean_h: 0.0,
            kappa_max: 0.0,
            kappa_min: 0.0,
            zebra: 0.0,
        };
        nu * nv
    ];

    std::thread::scope(|scope| {
        for (chunk_idx, chunk) in vertices.chunks_mut(rows_per_chunk * nv).enumerate() {
            let start_row = chunk_idx * rows_per_chunk;
            scope.spawn(move || {
                let rows_in_chunk = chunk.len() / nv;
                for local_i in 0..rows_in_chunk {
                    let i = start_row + local_i;
                    let su = (i as f64) / ((nu - 1) as f64);
                    let u = u0 + (u1 - u0) * su;
                    for j in 0..nv {
                        let sv = (j as f64) / ((nv - 1) as f64);
                        let v = v0 + (v1 - v0) * sv;
                        let dg = analyze_surface_eval(&surface.evaluate(u, v), zebra_cfg);
                        chunk[local_i * nv + j] = DiagnosticVertex {
                            position: dg.point,
                            normal: dg.normal,
                            uv: [su, sv],
                            gaussian_k: dg.gaussian_k,
                            mean_h: dg.mean_h,
                            kappa_max: dg.kappa_max,
                            kappa_min: dg.kappa_min,
                            zebra: dg.zebra,
                        };
                    }
                }
            });
        }
    });

    let mut triangles = Vec::with_capacity((nu - 1) * (nv - 1) * 2);
    for i in 0..(nu - 1) {
        for j in 0..(nv - 1) {
            let a = (i * nv + j) as u32;
            let b = ((i + 1) * nv + j) as u32;
            let c = ((i + 1) * nv + (j + 1)) as u32;
            let d = (i * nv + (j + 1)) as u32;
            triangles.push([a, b, c]);
            triangles.push([a, c, d]);
        }
    }

    DiagnosticMesh {
        vertices,
        triangles,
    }
}
