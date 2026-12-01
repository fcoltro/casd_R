use kernel_math::{DVec3, IntervalBox3, solve_spd_multi_rhs};

use crate::field::SdfField;
use crate::mesh::SdfMesh;

/// Configuration for sharp-feature **Dual Contouring** (Ju et al., SIGGRAPH 2002).
#[derive(Debug, Clone, Copy)]
pub struct DualContourConfig {
    /// Bisection refinement steps on every sign-changing grid edge to locate exact `f(p) = 0`.
    pub edge_bisection_steps: usize,
    /// Relative Tikhonov regularization `λ` stabilizing the `3x3` QEF normal matrix `N^T N + λI`
    /// toward the cell Hermite mass point along unconstrained (planar/edge) null-space directions.
    pub qef_regularization: f64,
}

impl Default for DualContourConfig {
    fn default() -> Self {
        Self {
            edge_bisection_steps: 6,
            qef_regularization: 1e-5,
        }
    }
}

/// The 12 undirected edges of a voxel cube indexed by local corners `0..8`.
/// Corner ordering: `(dx, dy, dz)` with bit 0 = x, bit 1 = y, bit 2 = z.
pub(crate) const CELL_EDGES: [(usize, usize); 12] = [
    // X-edges
    (0, 1),
    (2, 3),
    (4, 5),
    (6, 7),
    // Y-edges
    (0, 2),
    (1, 3),
    (4, 6),
    (5, 7),
    // Z-edges
    (0, 4),
    (1, 5),
    (2, 6),
    (3, 7),
];

/// Refines a sign-changing edge zero-crossing via linear interpolation + bisection.
pub(crate) fn find_zero_crossing<F: SdfField>(
    field: &F,
    mut p0: DVec3,
    mut v0: f64,
    mut p1: DVec3,
    mut v1: f64,
    steps: usize,
) -> DVec3 {
    for _ in 0..steps {
        let mid = (p0 + p1) * 0.5;
        let vm = field.eval(mid);
        if (vm < 0.0) == (v0 < 0.0) {
            p0 = mid;
            v0 = vm;
        } else {
            p1 = mid;
            v1 = vm;
        }
    }
    let denom = v1 - v0;
    let t = if denom.abs() > 1e-14 {
        (-v0 / denom).clamp(0.0, 1.0)
    } else {
        0.5
    };
    p0 + t * (p1 - p0)
}

/// Evaluates the unregularized QEF plane distance sum `Σ (n_i · (x - p_i))^2`.
#[inline]
fn eval_qef(x: DVec3, points: &[DVec3], normals: &[DVec3]) -> f64 {
    points
        .iter()
        .zip(normals.iter())
        .map(|(&p, &n)| {
            let d = n.dot(x - p);
            d * d
        })
        .sum()
}

/// Solves the cell's `3x3` Quadratic Error Function (QEF):
/// `min_x Σ_i (n_i · (x - p_i))^2 + λ ||x - p_avg||^2`
/// using exact Cholesky factorization (`solve_spd_multi_rhs`), clamped safely to `[cell_min, cell_max]`.
pub(crate) fn solve_cell_qef(
    points: &[DVec3],
    normals: &[DVec3],
    cell_min: DVec3,
    cell_max: DVec3,
    regularization: f64,
) -> DVec3 {
    let m = points.len();
    if m == 0 {
        return (cell_min + cell_max) * 0.5;
    }

    let inv_m = 1.0 / (m as f64);
    let mass_pt = points.iter().copied().fold(DVec3::ZERO, |a, b| a + b) * inv_m;

    // Shift origin to mass_pt for well-conditioned 3x3 normal equations:
    // (Σ n_i n_i^T + λ I) y = Σ (n_i · (p_i - mass_pt)) n_i
    let lambda = regularization.max(1e-12) * (m as f64);
    let mut a = [0.0f64; 9];
    let mut b = [0.0f64; 3];
    a[0] = lambda;
    a[4] = lambda;
    a[8] = lambda;

    for (&p, &n) in points.iter().zip(normals.iter()) {
        let nv = [n.x, n.y, n.z];
        let rhs = n.dot(p - mass_pt);
        for r in 0..3 {
            b[r] += rhs * nv[r];
            for c in 0..3 {
                a[r * 3 + c] += nv[r] * nv[c];
            }
        }
    }

    let candidate = match solve_spd_multi_rhs(3, 1, &a, &b) {
        Ok(y) => mass_pt + DVec3::new(y[0], y[1], y[2]),
        Err(_) => mass_pt,
    };

    // Keep vertex strictly inside the voxel cell to guarantee manifold non-foldover topology
    if candidate.x >= cell_min.x
        && candidate.x <= cell_max.x
        && candidate.y >= cell_min.y
        && candidate.y <= cell_max.y
        && candidate.z >= cell_min.z
        && candidate.z <= cell_max.z
    {
        return candidate;
    }

    let clamped = DVec3::new(
        candidate.x.clamp(cell_min.x, cell_max.x),
        candidate.y.clamp(cell_min.y, cell_max.y),
        candidate.z.clamp(cell_min.z, cell_max.z),
    );
    if eval_qef(clamped, points, normals) <= eval_qef(mass_pt, points, normals) {
        clamped
    } else {
        mass_pt
    }
}

/// Splits a CCW quad `[v0, v1, v2, v3]` along its shorter diagonal into two CCW triangles.
#[inline]
pub(crate) fn emit_dual_quad(
    v0: u32,
    v1: u32,
    v2: u32,
    v3: u32,
    positions: &[DVec3],
    triangles: &mut Vec<[u32; 3]>,
) {
    let d02 = (positions[v0 as usize] - positions[v2 as usize]).length_squared();
    let d13 = (positions[v1 as usize] - positions[v3 as usize]).length_squared();
    if d02 <= d13 {
        triangles.push([v0, v1, v2]);
        triangles.push([v0, v2, v3]);
    } else {
        triangles.push([v0, v1, v3]);
        triangles.push([v1, v2, v3]);
    }
}

/// Extracts a sharp-feature-preserving watertight mesh from an SDF using **Dual Contouring**
/// (Ju, Losasso, Schaefer & Warren, SIGGRAPH 2002):
/// - Parallel (`std::thread::scope`) SDF grid evaluation
/// - Bisection-refined Hermite `(p_i, n_i)` edge crossings
/// - Exact `3x3` QEF Cholesky vertex placement inside every sign-changing cell (recovers sharp corners & creases!)
/// - Exact dual quad emission around every sign-changing interior grid edge
pub fn extract_dual_contour<F: SdfField>(
    field: &F,
    bounds: IntervalBox3,
    nx: usize,
    ny: usize,
    nz: usize,
    cfg: DualContourConfig,
) -> SdfMesh {
    let nx = nx.max(2);
    let ny = ny.max(2);
    let nz = nz.max(2);

    let min = bounds.min();
    let max = bounds.max();
    let dx = (max.x - min.x) / (nx as f64);
    let dy = (max.y - min.y) / (ny as f64);
    let dz = (max.z - min.z) / (nz as f64);

    let gx = nx + 1;
    let gy = ny + 1;
    let gz = nz + 1;

    // 1. Parallel SDF grid evaluation
    let n_threads = std::thread::available_parallelism()
        .map(|n| n.get())
        .unwrap_or(1)
        .min(gx);
    let slices_per_chunk = gx.div_ceil(n_threads);
    let mut grid = vec![0.0; gx * gy * gz];

    std::thread::scope(|scope| {
        for (chunk_idx, chunk) in grid.chunks_mut(slices_per_chunk * gy * gz).enumerate() {
            let x_start = chunk_idx * slices_per_chunk;
            scope.spawn(move || {
                let x_len = chunk.len() / (gy * gz);
                for lx in 0..x_len {
                    let ix = x_start + lx;
                    let x = min.x + (ix as f64) * dx;
                    for iy in 0..gy {
                        let y = min.y + (iy as f64) * dy;
                        for iz in 0..gz {
                            let z = min.z + (iz as f64) * dz;
                            chunk[lx * gy * gz + iy * gz + iz] = field.eval(DVec3::new(x, y, z));
                        }
                    }
                }
            });
        }
    });

    let grid_val = |ix: usize, iy: usize, iz: usize| -> f64 { grid[ix * gy * gz + iy * gz + iz] };
    let grid_pos = |ix: usize, iy: usize, iz: usize| -> DVec3 {
        DVec3::new(
            min.x + (ix as f64) * dx,
            min.y + (iy as f64) * dy,
            min.z + (iz as f64) * dz,
        )
    };

    // 2. Solve one QEF vertex per sign-changing voxel cell
    let mut cell_vert: Vec<u32> = vec![u32::MAX; nx * ny * nz];
    let mut positions = Vec::new();
    let mut normals = Vec::new();
    let mut hermite_pts = Vec::with_capacity(12);
    let mut hermite_nrms = Vec::with_capacity(12);

    let cell_idx = |ix: usize, iy: usize, iz: usize| -> usize { ix * ny * nz + iy * nz + iz };

    for ix in 0..nx {
        for iy in 0..ny {
            for iz in 0..nz {
                let mut corner_vals = [0.0f64; 8];
                let mut corner_pos = [DVec3::ZERO; 8];
                let mut has_neg = false;
                let mut has_pos = false;

                for bit in 0..8 {
                    let cx = ix + (bit & 1);
                    let cy = iy + ((bit >> 1) & 1);
                    let cz = iz + ((bit >> 2) & 1);
                    let v = grid_val(cx, cy, cz);
                    corner_vals[bit] = v;
                    corner_pos[bit] = grid_pos(cx, cy, cz);
                    if v < 0.0 {
                        has_neg = true;
                    } else {
                        has_pos = true;
                    }
                }
                if !has_neg || !has_pos {
                    continue;
                }

                hermite_pts.clear();
                hermite_nrms.clear();
                for &(e0, e1) in &CELL_EDGES {
                    let v0 = corner_vals[e0];
                    let v1 = corner_vals[e1];
                    if (v0 < 0.0) != (v1 < 0.0) {
                        let p = find_zero_crossing(
                            field,
                            corner_pos[e0],
                            v0,
                            corner_pos[e1],
                            v1,
                            cfg.edge_bisection_steps,
                        );
                        let n = field.normal(p);
                        if n.length_squared() > 0.25 {
                            hermite_pts.push(p);
                            hermite_nrms.push(n);
                        }
                    }
                }

                let cell_min = corner_pos[0];
                let cell_max = corner_pos[7];
                let v_pos = solve_cell_qef(
                    &hermite_pts,
                    &hermite_nrms,
                    cell_min,
                    cell_max,
                    cfg.qef_regularization,
                );
                let mut v_nrm = field.normal(v_pos);
                if v_nrm.length_squared() < 0.25 {
                    let avg = hermite_nrms
                        .iter()
                        .copied()
                        .fold(DVec3::ZERO, |a, b| a + b);
                    v_nrm = avg.normalize();
                }

                let vid = positions.len() as u32;
                positions.push(v_pos);
                normals.push(v_nrm);
                cell_vert[cell_idx(ix, iy, iz)] = vid;
            }
        }
    }

    // 3. Emit dual quads around every sign-changing interior grid edge
    let mut triangles = Vec::with_capacity(positions.len() * 2);

    // 3a. X-aligned interior edges: (ix, iy, iz) -> (ix + 1, iy, iz)
    for ix in 0..nx {
        for iy in 1..ny {
            for iz in 1..nz {
                let v0 = grid_val(ix, iy, iz) < 0.0;
                let v1 = grid_val(ix + 1, iy, iz) < 0.0;
                if v0 == v1 {
                    continue;
                }
                let c0 = cell_vert[cell_idx(ix, iy - 1, iz - 1)];
                let c1 = cell_vert[cell_idx(ix, iy, iz - 1)];
                let c2 = cell_vert[cell_idx(ix, iy, iz)];
                let c3 = cell_vert[cell_idx(ix, iy - 1, iz)];
                if c0 == u32::MAX || c1 == u32::MAX || c2 == u32::MAX || c3 == u32::MAX {
                    continue;
                }
                if v0 {
                    // Inside at -X, outside at +X -> outward normal +X
                    emit_dual_quad(c0, c1, c2, c3, &positions, &mut triangles);
                } else {
                    emit_dual_quad(c0, c3, c2, c1, &positions, &mut triangles);
                }
            }
        }
    }

    // 3b. Y-aligned interior edges: (ix, iy, iz) -> (ix, iy + 1, iz)
    for ix in 1..nx {
        for iy in 0..ny {
            for iz in 1..nz {
                let v0 = grid_val(ix, iy, iz) < 0.0;
                let v1 = grid_val(ix, iy + 1, iz) < 0.0;
                if v0 == v1 {
                    continue;
                }
                let c0 = cell_vert[cell_idx(ix - 1, iy, iz - 1)];
                let c1 = cell_vert[cell_idx(ix - 1, iy, iz)];
                let c2 = cell_vert[cell_idx(ix, iy, iz)];
                let c3 = cell_vert[cell_idx(ix, iy, iz - 1)];
                if c0 == u32::MAX || c1 == u32::MAX || c2 == u32::MAX || c3 == u32::MAX {
                    continue;
                }
                if v0 {
                    // Inside at -Y, outside at +Y -> outward normal +Y
                    emit_dual_quad(c0, c1, c2, c3, &positions, &mut triangles);
                } else {
                    emit_dual_quad(c0, c3, c2, c1, &positions, &mut triangles);
                }
            }
        }
    }

    // 3c. Z-aligned interior edges: (ix, iy, iz) -> (ix, iy, iz + 1)
    for ix in 1..nx {
        for iy in 1..ny {
            for iz in 0..nz {
                let v0 = grid_val(ix, iy, iz) < 0.0;
                let v1 = grid_val(ix, iy, iz + 1) < 0.0;
                if v0 == v1 {
                    continue;
                }
                let c0 = cell_vert[cell_idx(ix - 1, iy - 1, iz)];
                let c1 = cell_vert[cell_idx(ix, iy - 1, iz)];
                let c2 = cell_vert[cell_idx(ix, iy, iz)];
                let c3 = cell_vert[cell_idx(ix - 1, iy, iz)];
                if c0 == u32::MAX || c1 == u32::MAX || c2 == u32::MAX || c3 == u32::MAX {
                    continue;
                }
                if v0 {
                    // Inside at -Z, outside at +Z -> outward normal +Z
                    emit_dual_quad(c0, c1, c2, c3, &positions, &mut triangles);
                } else {
                    emit_dual_quad(c0, c3, c2, c1, &positions, &mut triangles);
                }
            }
        }
    }

    SdfMesh {
        positions,
        normals,
        triangles,
    }
}

#[cfg(test)]
mod tests {
    use std::collections::HashMap;

    use crate::field::{SdfBox, SdfCylinder, SmoothSubtract};
    use crate::mesh::extract_isosurface;

    use super::*;

    #[test]
    fn dual_contouring_recovers_exact_sharp_box_corners_and_closed_manifold() {
        // Sharp box with zero rounding whose 8 corners lie strictly inside voxel interiors
        let sharp_box = SdfBox {
            center: DVec3::ZERO,
            half_extents: DVec3::new(1.13, 1.13, 1.13),
            rounding: 0.0,
        };
        let bounds = IntervalBox3::from_points(&[DVec3::splat(-2.0), DVec3::splat(2.0)]);

        let dc = extract_dual_contour(&sharp_box, bounds, 16, 16, 16, DualContourConfig::default());
        let mt = extract_isosurface(&sharp_box, bounds, 16, 16, 16);

        assert!(!dc.triangles.is_empty());

        // Check distance to the true sharp corner (1.13, 1.13, 1.13):
        // Dual Contouring QEF snaps right onto the sharp corner, whereas Marching Tetrahedra bevels it!
        let target_corner = DVec3::new(1.13, 1.13, 1.13);
        let dc_corner_err = dc
            .positions
            .iter()
            .map(|&p| (p - target_corner).length())
            .fold(f64::INFINITY, f64::min);
        let mt_corner_err = mt
            .positions
            .iter()
            .map(|&p| (p - target_corner).length())
            .fold(f64::INFINITY, f64::min);

        assert!(
            dc_corner_err < 1e-3,
            "Dual Contouring QEF failed to recover sharp box corner: err={dc_corner_err}"
        );
        assert!(
            dc_corner_err * 20.0 < mt_corner_err,
            "Expected DC corner ({dc_corner_err:.4e}) to be >20x sharper than MT ({mt_corner_err:.4e})"
        );

        // Verify closed oriented 2-manifold: every directed half-edge has an exact opposite twin!
        let mut he_counts: HashMap<(u32, u32), usize> = HashMap::new();
        for &[a, b, c] in &dc.triangles {
            *he_counts.entry((a, b)).or_default() += 1;
            *he_counts.entry((b, c)).or_default() += 1;
            *he_counts.entry((c, a)).or_default() += 1;
        }
        for (&(u, v), &cnt) in &he_counts {
            assert_eq!(cnt, 1, "Duplicate half-edge ({u}, {v})");
            assert_eq!(
                he_counts.get(&(v, u)).copied().unwrap_or(0),
                1,
                "Missing opposite twin half-edge for ({u}, {v})"
            );
        }

        // Verify outward winding via positive signed volume
        let signed_vol: f64 = dc
            .triangles
            .iter()
            .map(|&[a, b, c]| {
                let pa = dc.positions[a as usize];
                let pb = dc.positions[b as usize];
                let pc = dc.positions[c as usize];
                pa.dot(pb.cross(pc)) / 6.0
            })
            .sum();
        let exact_vol = (2.0 * 1.13_f64).powi(3);
        assert!(
            (signed_vol - exact_vol).abs() / exact_vol < 0.01,
            "Dual Contouring sharp box volume mismatch: got {signed_vol}, exact {exact_vol}"
        );
    }

    #[test]
    fn dual_contouring_sharp_boolean_box_minus_cylinder() {
        let sharp_csg = SmoothSubtract {
            a: SdfBox {
                center: DVec3::ZERO,
                half_extents: DVec3::splat(1.3),
                rounding: 0.0,
            },
            b: SdfCylinder {
                center: DVec3::ZERO,
                radius: 0.72,
                half_height: 2.0,
            },
            k: 0.0, // razor-sharp CSG subtraction
        };
        let bounds = IntervalBox3::from_points(&[DVec3::splat(-2.0), DVec3::splat(2.0)]);
        let dc = extract_dual_contour(&sharp_csg, bounds, 20, 20, 20, DualContourConfig::default());
        assert!(dc.triangles.len() > 400);
        // Check outward positive volume
        let signed_vol: f64 = dc
            .triangles
            .iter()
            .map(|&[a, b, c]| {
                dc.positions[a as usize]
                    .dot(dc.positions[b as usize].cross(dc.positions[c as usize]))
                    / 6.0
            })
            .sum();
        let exact_vol = (2.6_f64).powi(3) - std::f64::consts::PI * 0.72 * 0.72 * 2.6;
        assert!(
            (signed_vol - exact_vol).abs() / exact_vol < 0.02,
            "CSG box-minus-cylinder volume mismatch: got {signed_vol}, exact {exact_vol}"
        );
    }
}
