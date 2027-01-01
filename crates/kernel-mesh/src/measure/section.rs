//! Cuts of a mesh with a plane.

use std::collections::HashMap;

use kernel_math::{DVec2, DVec3};

/// Exact planar cross-section slice of a 3D solid, containing ordered closed 3D loops,
/// projected 2D loops in the slice plane basis `(axis_u, axis_v)`, and net enclosed area
/// (outer loops positive, internal hole cavities subtracted automatically).
#[derive(Debug, Clone)]
pub struct SectionSlice {
    pub plane_origin: DVec3,
    pub plane_normal: DVec3,
    pub axis_u: DVec3,
    pub axis_v: DVec3,
    pub loops_3d: Vec<Vec<DVec3>>,
    pub loops_2d: Vec<Vec<DVec2>>,
    pub total_area: f64,
}

fn plane_orthonormal_basis(normal_unit: DVec3) -> (DVec3, DVec3) {
    let ref_axis = if normal_unit.z.abs() < 0.9 {
        DVec3::Z
    } else {
        DVec3::X
    };
    let u = ref_axis.cross(normal_unit).normalize();
    let v = normal_unit.cross(u).normalize();
    (u, v)
}

/// Intersects an indexed closed triangle mesh with an arbitrary 3D plane `(plane_origin, plane_normal)`,
/// chaining oriented cross-section segments into closed 3D & 2D contour loops and computing exact
/// net cross-sectional area (outer loops positive, interior holes subtracted).
pub fn section_slice_mesh(
    positions: &[DVec3],
    triangles: &[[u32; 3]],
    plane_origin: DVec3,
    plane_normal: DVec3,
) -> SectionSlice {
    let n_len = plane_normal.length();
    let n = if n_len > 1e-15 {
        plane_normal / n_len
    } else {
        DVec3::Z
    };
    let (axis_u, axis_v) = plane_orthonormal_basis(n);

    // Collect consistently-oriented 3D cross-section segments using symbolic positive perturbation
    // on exact-plane vertices so every watertight slice yields a clean 1-manifold loop set.
    let mut segments: Vec<(DVec3, DVec3)> = Vec::new();
    const EPS_PERTURB: f64 = 1e-11;

    for &[ia, ib, ic] in triangles {
        let (a, b, c) = (ia as usize, ib as usize, ic as usize);
        if a >= positions.len() || b >= positions.len() || c >= positions.len() {
            continue;
        }
        let pts = [positions[a], positions[b], positions[c]];
        let tn = (pts[1] - pts[0]).cross(pts[2] - pts[0]);
        if tn.length_squared() < 1e-24 {
            continue;
        }

        let mut d = [0.0; 3];
        for k in 0..3 {
            let raw = (pts[k] - plane_origin).dot(n);
            d[k] = if raw.abs() < EPS_PERTURB {
                EPS_PERTURB
            } else {
                raw
            };
        }

        let mut crossings: [DVec3; 2] = [DVec3::ZERO; 2];
        let mut count = 0usize;
        for e in 0..3 {
            let e_next = (e + 1) % 3;
            let da = d[e];
            let db = d[e_next];
            if (da > 0.0 && db < 0.0) || (da < 0.0 && db > 0.0) {
                let t = da / (da - db);
                let p = pts[e] + (pts[e_next] - pts[e]) * t;
                if count < 2 {
                    crossings[count] = p;
                    count += 1;
                }
            }
        }

        if count == 2 {
            let seg = crossings[1] - crossings[0];
            if seg.length_squared() < 1e-20 {
                continue;
            }
            // Orient segment so outer solid boundaries wind CCW in (axis_u, axis_v)
            // and interior cavities/holes wind CW (negative signed shoelace area).
            let desired_dir = n.cross(tn);
            if desired_dir.dot(seg) >= 0.0 {
                segments.push((crossings[0], crossings[1]));
            } else {
                segments.push((crossings[1], crossings[0]));
            }
        }
    }

    // Chain directed segments head-to-tail using quantized spatial lookup + nearest fallback
    let quant = |p: DVec3| -> (i64, i64, i64) {
        (
            (p.x * 1e5).round() as i64,
            (p.y * 1e5).round() as i64,
            (p.z * 1e5).round() as i64,
        )
    };

    let mut start_map: HashMap<(i64, i64, i64), Vec<usize>> = HashMap::new();
    for (idx, &(s, _)) in segments.iter().enumerate() {
        start_map.entry(quant(s)).or_default().push(idx);
    }

    let mut used = vec![false; segments.len()];
    let mut loops_3d: Vec<Vec<DVec3>> = Vec::new();

    for seed in 0..segments.len() {
        if used[seed] {
            continue;
        }
        used[seed] = true;
        let (p_start, mut cur_end) = segments[seed];
        let mut chain = vec![p_start, cur_end];

        loop {
            if (cur_end - p_start).length() < 1e-4 && chain.len() >= 3 {
                chain.pop(); // drop duplicate closing vertex
                break;
            }

            let mut next_seg = None;
            let q = quant(cur_end);
            'search: for dx in -1..=1 {
                for dy in -1..=1 {
                    for dz in -1..=1 {
                        if let Some(cands) = start_map.get(&(q.0 + dx, q.1 + dy, q.2 + dz)) {
                            let mut best_d2 = (2e-4_f64).powi(2);
                            for &ci in cands {
                                if !used[ci] {
                                    let d2 = (segments[ci].0 - cur_end).length_squared();
                                    if d2 < best_d2 {
                                        best_d2 = d2;
                                        next_seg = Some(ci);
                                    }
                                }
                            }
                            if next_seg.is_some() {
                                break 'search;
                            }
                        }
                    }
                }
            }

            let Some(ni) = next_seg else {
                break;
            };
            used[ni] = true;
            cur_end = segments[ni].1;
            chain.push(cur_end);
        }

        if chain.len() >= 3 {
            loops_3d.push(chain);
        }
    }

    let mut loops_2d = Vec::with_capacity(loops_3d.len());
    let mut total_signed_area = 0.0;
    for lp in &loops_3d {
        let pts2: Vec<DVec2> = lp
            .iter()
            .map(|&p| {
                let d = p - plane_origin;
                DVec2::new(d.dot(axis_u), d.dot(axis_v))
            })
            .collect();
        let mut area2 = 0.0;
        for i in 0..pts2.len() {
            let a = pts2[i];
            let b = pts2[(i + 1) % pts2.len()];
            area2 += a.x * b.y - b.x * a.y;
        }
        total_signed_area += 0.5 * area2;
        loops_2d.push(pts2);
    }

    SectionSlice {
        plane_origin,
        plane_normal: n,
        axis_u,
        axis_v,
        loops_3d,
        loops_2d,
        total_area: total_signed_area.abs(),
    }
}
