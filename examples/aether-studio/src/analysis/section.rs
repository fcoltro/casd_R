//! The section through the scene, and its area.

use kernel_geom::{constrained_delaunay_2d, tessellate_faces};
use kernel_math::{DVec2, DVec3};
use kernel_mesh::section_slice_mesh;

use crate::document::state::{SceneBody, StudioDoc};
use crate::objects::kind::BodyKind;
use crate::render::uploads::DynamicColorTri;

/// Complete live 3D cross-section cutaway geometry: contour outline segments, 45° ANSI hatch lines,
/// solid cross-section cap triangles (with true hole/cavity cutouts), and exact total net area.
#[derive(Debug, Clone, Default)]
pub struct LiveSectionData {
    pub contour_segs: Vec<[DVec3; 2]>,
    pub hatch_segs: Vec<[DVec3; 2]>,
    pub cap_tris: Vec<DynamicColorTri>,
    pub total_area: f64,
}

fn signed_area_2d(poly: &[DVec2]) -> f64 {
    let mut a = 0.0;
    for i in 0..poly.len() {
        let p = poly[i];
        let q = poly[(i + 1) % poly.len()];
        a += p.x * q.y - q.x * p.y;
    }
    0.5 * a
}

fn point_in_poly_2d(pt: DVec2, poly: &[DVec2]) -> bool {
    let mut inside = false;
    let n = poly.len();
    for i in 0..n {
        let a = poly[i];
        let b = poly[(i + 1) % n];
        if ((a.y > pt.y) != (b.y > pt.y)) && (pt.x < (b.x - a.x) * (pt.y - a.y) / (b.y - a.y) + a.x)
        {
            inside = !inside;
        }
    }
    inside
}

fn clean_loop_2d(pts: &[DVec2]) -> Vec<DVec2> {
    let mut out: Vec<DVec2> = Vec::with_capacity(pts.len());
    for &p in pts {
        if out.last().is_none_or(|&q| (p - q).length_squared() > 1e-10) {
            out.push(p);
        }
    }
    while out.len() >= 2 && (out[0] - *out.last().unwrap()).length_squared() <= 1e-10 {
        out.pop();
    }
    out
}

/// Fine meshes of curved bodies, so that a cut through them meets the surfaces as they are drawn.
#[derive(Debug, Default)]
pub struct SectionMeshes {
    rev: u64,
    bodies: std::collections::HashMap<u64, (Vec<DVec3>, Vec<[u32; 3]>)>,
}

impl SectionMeshes {
    /// Forgets the meshes when the document is not the same any more.
    pub fn at(&mut self, rev: u64) -> &mut Self {
        if self.rev != rev {
            (self.rev, self.bodies) = (rev, std::collections::HashMap::new());
        }
        self
    }

    fn of<'a>(&'a mut self, body: &'a SceneBody) -> (&'a [DVec3], &'a [[u32; 3]]) {
        let BodyKind::Surfaces { faces } = &body.kind else {
            return (&body.cache.positions, &body.cache.triangles);
        };
        let (positions, triangles) = self.bodies.entry(body.id).or_insert_with(|| {
            let mesh = tessellate_faces(faces, 72, 72);
            (mesh.positions, mesh.triangles)
        });
        (positions, triangles)
    }
}

/// Computes exact 3D cross-section contour segments, solid cross-section cap triangles (with
/// even-odd hole/cavity classification), 45° ANSI section hatch lines, and exact net area.
pub fn compute_live_section_data(
    doc: &StudioDoc,
    meshes: &mut SectionMeshes,
    axis: i32,
    pos: f64,
    sign: f32,
) -> LiveSectionData {
    let (origin, normal) = match axis {
        1 => (DVec3::new(pos, 0.0, 0.0), DVec3::X),
        2 => (DVec3::new(0.0, pos, 0.0), DVec3::Y),
        3 => (DVec3::new(0.0, 0.0, pos), DVec3::Z),
        _ => return LiveSectionData::default(),
    };
    let cap_n = normal * if sign >= 0.0 { 1.0 } else { -1.0 };
    let mut out = LiveSectionData::default();

    for b in &doc.bodies {
        if !b.in_scene()
            || b.cache.triangles.is_empty()
            || matches!(b.kind, BodyKind::Curve3D { .. })
        {
            continue;
        }
        let (positions, triangles) = meshes.of(b);
        let slice = section_slice_mesh(positions, triangles, origin, normal);
        out.total_area += slice.total_area.abs();

        for lp in &slice.loops_3d {
            if lp.len() < 2 {
                continue;
            }
            for k in 0..lp.len() {
                out.contour_segs.push([lp[k], lp[(k + 1) % lp.len()]]);
            }
        }

        // Clean & classify 2D loops by nesting depth (even = outer solid, odd = internal cavity/hole)
        let loops: Vec<(Vec<DVec2>, f64)> = slice
            .loops_2d
            .iter()
            .filter_map(|lp| {
                let c = clean_loop_2d(lp);
                if c.len() < 3 {
                    return None;
                }
                let area = signed_area_2d(&c).abs();
                (area > 1e-7).then_some((c, area))
            })
            .collect();
        if loops.is_empty() {
            continue;
        }

        let mut depths = vec![0usize; loops.len()];
        let mut parent_outer: Vec<Option<usize>> = vec![None; loops.len()];
        for i in 0..loops.len() {
            let probe = loops[i].0[0];
            let mut best_parent: Option<(usize, f64)> = None;
            for j in 0..loops.len() {
                if i == j {
                    continue;
                }
                if loops[j].1 > loops[i].1 && point_in_poly_2d(probe, &loops[j].0) {
                    depths[i] += 1;
                    if best_parent.is_none_or(|(_, ba)| loops[j].1 < ba) {
                        best_parent = Some((j, loops[j].1));
                    }
                }
            }
            parent_outer[i] = best_parent.map(|(j, _)| j);
        }

        // Blend body albedo with warm section-cut orange so multi-body cuts stay distinct
        let cap_col = [
            b.color[0] * 0.42 + 0.94 * 0.58,
            b.color[1] * 0.42 + 0.52 * 0.58,
            b.color[2] * 0.42 + 0.18 * 0.58,
            0.98,
        ];
        let lift_cap = |p2: DVec2| {
            slice.plane_origin + slice.axis_u * p2.x + slice.axis_v * p2.y - cap_n * 0.0018
        };
        let lift_hatch = |p2: DVec2| {
            slice.plane_origin + slice.axis_u * p2.x + slice.axis_v * p2.y - cap_n * 0.0005
        };

        for i in 0..loops.len() {
            if !depths[i].is_multiple_of(2) {
                continue;
            }
            let mut outer = loops[i].0.clone();
            if signed_area_2d(&outer) < 0.0 {
                outer.reverse();
            }
            let mut holes: Vec<Vec<DVec2>> = Vec::new();
            for j in 0..loops.len() {
                if depths[j] % 2 == 1 && parent_outer[j] == Some(i) {
                    let mut h = loops[j].0.clone();
                    if signed_area_2d(&h) > 0.0 {
                        h.reverse();
                    }
                    holes.push(h);
                }
            }

            // Triangulate solid cross-section cap via conforming 2D CDT (preserving all cavities/holes)
            let cdt = constrained_delaunay_2d(&outer, &holes, &[], 1e-6);
            for [ia, ib, ic] in cdt.triangles {
                let mut p0 = lift_cap(cdt.vertices[ia]);
                let mut p1 = lift_cap(cdt.vertices[ib]);
                let mut p2 = lift_cap(cdt.vertices[ic]);
                let tn = (p1 - p0).cross(p2 - p0);
                if tn.length_squared() < 1e-18 {
                    continue;
                }
                if tn.dot(cap_n) < 0.0 {
                    std::mem::swap(&mut p1, &mut p2);
                }
                // Guard against degenerate numeric artifacts
                if p0.x.is_finite() && p1.x.is_finite() && p2.x.is_finite() {
                    let _ = &mut p0;
                    out.cap_tris.push(DynamicColorTri {
                        positions: [p0, p1, p2],
                        normal: cap_n,
                        colors: [cap_col; 3],
                    });
                }
            }

            // 45° ANSI cross-section hatch lines clipped cleanly against outer loop + all holes
            let inv_s2 = std::f64::consts::FRAC_1_SQRT_2;
            let mut t_min = f64::INFINITY;
            let mut t_max = f64::NEG_INFINITY;
            for &p in &outer {
                let t = (-p.x + p.y) * inv_s2;
                t_min = t_min.min(t);
                t_max = t_max.max(t);
            }
            let span = (t_max - t_min).max(0.0);
            if span > 1e-4 {
                let spacing = (span / 16.0).clamp(0.16, 0.85);
                let n_lines = ((span / spacing).ceil() as usize).min(48);
                for k in 1..n_lines {
                    let tk = t_min + spacing * (k as f64);
                    let mut xs: Vec<f64> = Vec::new();
                    let all_rings = std::iter::once(&outer).chain(holes.iter());
                    for ring in all_rings {
                        for e in 0..ring.len() {
                            let a = ring[e];
                            let b = ring[(e + 1) % ring.len()];
                            let ta = (-a.x + a.y) * inv_s2;
                            let tb = (-b.x + b.y) * inv_s2;
                            if (ta <= tk && tb > tk) || (tb <= tk && ta > tk) {
                                let frac = (tk - ta) / (tb - ta);
                                let sa = (a.x + a.y) * inv_s2;
                                let sb = (b.x + b.y) * inv_s2;
                                xs.push(sa + (sb - sa) * frac);
                            }
                        }
                    }
                    xs.sort_by(|a, b| a.partial_cmp(b).unwrap_or(std::cmp::Ordering::Equal));
                    for &[s0, s1] in xs.as_chunks::<2>().0 {
                        if (s1 - s0).abs() > 1e-4 {
                            let pa = DVec2::new((s0 - tk) * inv_s2, (s0 + tk) * inv_s2);
                            let pb = DVec2::new((s1 - tk) * inv_s2, (s1 + tk) * inv_s2);
                            out.hatch_segs.push([lift_hatch(pa), lift_hatch(pb)]);
                        }
                    }
                }
            }
        }
    }
    out
}
