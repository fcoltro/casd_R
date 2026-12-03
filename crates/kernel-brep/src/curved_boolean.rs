use std::f64::consts::{FRAC_PI_2, TAU};

use kernel_geom::{Axis3, Cylinder, ParametricSurface, Plane, Sphere};
use kernel_math::{Bvh3, DVec2, DVec3, IntervalBox3};
use kernel_ssi::{SsiConfig, intersect_surfaces};

use crate::arena::{FeatureId, TrimmedFaceId};
use crate::boolean::BooleanOp;
use crate::cdt::constrained_delaunay_2d;
use crate::provenance::ProvenanceOp;
use crate::topology::SurfaceGeom;
use crate::trimmed::{TrimmedBRep, TrimmedFaceMesh};

/// Exact analytical/CSG point-membership oracle for curved `TrimmedSolid` classification.
#[derive(Debug, Clone)]
pub enum SolidOracle {
    Box {
        min: DVec3,
        max: DVec3,
    },
    Cylinder {
        frame: Axis3,
        radius: f64,
        height: f64,
    },
    Sphere {
        center: DVec3,
        radius: f64,
    },
    Union(Box<SolidOracle>, Box<SolidOracle>),
    Difference(Box<SolidOracle>, Box<SolidOracle>),
    Intersection(Box<SolidOracle>, Box<SolidOracle>),
    Mirrored {
        inner: Box<SolidOracle>,
        plane_pt: DVec3,
        plane_n: DVec3,
    },
}

impl SolidOracle {
    /// Returns a mirrored oracle reflected across the plane `(plane_pt, plane_n)`.
    pub fn mirror(&self, plane_pt: DVec3, plane_n: DVec3) -> Self {
        let n = plane_n.normalize();
        Self::Mirrored {
            inner: Box::new(self.clone()),
            plane_pt,
            plane_n: n,
        }
    }

    /// Returns `true` iff point `p` lies strictly inside the solid (with small tolerance `tol`).
    pub fn contains(&self, p: DVec3, tol: f64) -> bool {
        match self {
            Self::Box { min, max } => {
                p.x > min.x + tol
                    && p.x < max.x - tol
                    && p.y > min.y + tol
                    && p.y < max.y - tol
                    && p.z > min.z + tol
                    && p.z < max.z - tol
            }
            Self::Cylinder {
                frame,
                radius,
                height,
            } => {
                let d = p - frame.origin;
                let lx = d.dot(frame.x_axis);
                let ly = d.dot(frame.y_axis);
                let lz = d.dot(frame.z_axis);
                let r2 = lx * lx + ly * ly;
                r2 < (radius - tol).max(0.0).powi(2) && lz > tol && lz < height - tol
            }
            Self::Sphere { center, radius } => {
                (p - *center).length_squared() < (radius - tol).max(0.0).powi(2)
            }
            Self::Union(a, b) => a.contains(p, tol) || b.contains(p, tol),
            Self::Difference(a, b) => a.contains(p, tol) && !b.contains(p, -tol),
            Self::Intersection(a, b) => a.contains(p, tol) && b.contains(p, tol),
            Self::Mirrored {
                inner,
                plane_pt,
                plane_n,
            } => {
                let d = (p - *plane_pt).dot(*plane_n);
                let p_ref = p - *plane_n * (2.0 * d);
                inner.contains(p_ref, tol)
            }
        }
    }
}

/// Curved trimmed-B-Rep solid composed of `TrimmedFaceId`s inside a `TrimmedBRep` arena.
#[derive(Debug, Clone)]
pub struct TrimmedSolid {
    pub faces: Vec<TrimmedFaceId>,
    pub oracle: SolidOracle,
}

impl SurfaceGeom {
    pub fn is_periodic_u(&self) -> bool {
        match self {
            Self::Plane(s) => s.is_periodic_u(),
            Self::Cylinder(s) => s.is_periodic_u(),
            Self::Sphere(s) => s.is_periodic_u(),
            Self::Bezier(s) => s.is_periodic_u(),
            Self::Nurbs(s) => s.is_periodic_u(),
        }
    }

    pub fn bounding_box(&self) -> IntervalBox3 {
        match self {
            Self::Plane(s) => s.bounding_box(),
            Self::Cylinder(s) => s.bounding_box(),
            Self::Sphere(s) => s.bounding_box(),
            Self::Bezier(s) => s.bounding_box(),
            Self::Nurbs(s) => s.bounding_box(),
        }
    }
}

/// Runs `kernel_ssi::intersect_surfaces` between any two `SurfaceGeom` variants.
fn intersect_surface_geoms(
    a: &SurfaceGeom,
    b: &SurfaceGeom,
    cfg: SsiConfig,
) -> kernel_ssi::SsiResult {
    match b {
        SurfaceGeom::Plane(sb) => match a {
            SurfaceGeom::Plane(sa) => intersect_surfaces(sa, sb, cfg),
            SurfaceGeom::Cylinder(sa) => intersect_surfaces(sa, sb, cfg),
            SurfaceGeom::Sphere(sa) => intersect_surfaces(sa, sb, cfg),
            SurfaceGeom::Bezier(sa) => intersect_surfaces(sa, sb, cfg),
            SurfaceGeom::Nurbs(sa) => intersect_surfaces(sa, sb, cfg),
        },
        SurfaceGeom::Cylinder(sb) => match a {
            SurfaceGeom::Plane(sa) => intersect_surfaces(sa, sb, cfg),
            SurfaceGeom::Cylinder(sa) => intersect_surfaces(sa, sb, cfg),
            SurfaceGeom::Sphere(sa) => intersect_surfaces(sa, sb, cfg),
            SurfaceGeom::Bezier(sa) => intersect_surfaces(sa, sb, cfg),
            SurfaceGeom::Nurbs(sa) => intersect_surfaces(sa, sb, cfg),
        },
        SurfaceGeom::Sphere(sb) => match a {
            SurfaceGeom::Plane(sa) => intersect_surfaces(sa, sb, cfg),
            SurfaceGeom::Cylinder(sa) => intersect_surfaces(sa, sb, cfg),
            SurfaceGeom::Sphere(sa) => intersect_surfaces(sa, sb, cfg),
            SurfaceGeom::Bezier(sa) => intersect_surfaces(sa, sb, cfg),
            SurfaceGeom::Nurbs(sa) => intersect_surfaces(sa, sb, cfg),
        },
        SurfaceGeom::Bezier(sb) => match a {
            SurfaceGeom::Plane(sa) => intersect_surfaces(sa, sb, cfg),
            SurfaceGeom::Cylinder(sa) => intersect_surfaces(sa, sb, cfg),
            SurfaceGeom::Sphere(sa) => intersect_surfaces(sa, sb, cfg),
            SurfaceGeom::Bezier(sa) => intersect_surfaces(sa, sb, cfg),
            SurfaceGeom::Nurbs(sa) => intersect_surfaces(sa, sb, cfg),
        },
        SurfaceGeom::Nurbs(sb) => match a {
            SurfaceGeom::Plane(sa) => intersect_surfaces(sa, sb, cfg),
            SurfaceGeom::Cylinder(sa) => intersect_surfaces(sa, sb, cfg),
            SurfaceGeom::Sphere(sa) => intersect_surfaces(sa, sb, cfg),
            SurfaceGeom::Bezier(sa) => intersect_surfaces(sa, sb, cfg),
            SurfaceGeom::Nurbs(sa) => intersect_surfaces(sa, sb, cfg),
        },
    }
}

/// Creates a 6-face `TrimmedSolid` axis-aligned box with outward-pointing normals.
pub fn create_trimmed_box(
    tbrep: &mut TrimmedBRep,
    min: DVec3,
    max: DVec3,
    feature: FeatureId,
) -> TrimmedSolid {
    let dx = max.x - min.x;
    let dy = max.y - min.y;
    let dz = max.z - min.z;

    // Construct each Plane with explicit orthonormal axes so (x_axis × y_axis) == outward normal!
    let make_plane = |origin: DVec3, x_axis: DVec3, y_axis: DVec3, u_max: f64, v_max: f64| {
        SurfaceGeom::Plane(Plane {
            origin,
            x_axis,
            y_axis,
            u_range: (0.0, u_max),
            v_range: (0.0, v_max),
        })
    };

    let face_specs = [
        (
            make_plane(DVec3::new(min.x, min.y, max.z), DVec3::X, DVec3::Y, dx, dy),
            "box_pos_z",
        ),
        (
            make_plane(DVec3::new(min.x, max.y, min.z), DVec3::X, -DVec3::Y, dx, dy),
            "box_neg_z",
        ),
        (
            make_plane(DVec3::new(max.x, min.y, min.z), DVec3::Y, DVec3::Z, dy, dz),
            "box_pos_x",
        ),
        (
            make_plane(DVec3::new(min.x, max.y, min.z), -DVec3::Y, DVec3::Z, dy, dz),
            "box_neg_x",
        ),
        (
            make_plane(DVec3::new(max.x, max.y, min.z), -DVec3::X, DVec3::Z, dx, dz),
            "box_pos_y",
        ),
        (
            make_plane(DVec3::new(min.x, min.y, min.z), DVec3::X, DVec3::Z, dx, dz),
            "box_neg_y",
        ),
    ];

    let mut faces = Vec::with_capacity(6);
    for (surf, label) in face_specs {
        faces.push(tbrep.add_full_face(surf, feature, label));
    }

    TrimmedSolid {
        faces,
        oracle: SolidOracle::Box { min, max },
    }
}

/// Creates a 3-face `TrimmedSolid` cylinder aligned along an arbitrary `Axis3` frame.
pub fn create_trimmed_cylinder_with_frame(
    tbrep: &mut TrimmedBRep,
    frame: Axis3,
    radius: f64,
    height: f64,
    feature: FeatureId,
) -> TrimmedSolid {
    let cyl = Cylinder::with_frame(frame, radius, height).expect("valid cylinder");
    let wall = tbrep.add_full_face(SurfaceGeom::Cylinder(cyl), feature, "cyl_wall");

    let n_seg = 48;
    let circle_uv = |flip_y: bool| -> Vec<DVec2> {
        (0..n_seg)
            .map(|i| {
                let a = TAU * (i as f64) / (n_seg as f64);
                let (sa, ca) = a.sin_cos();
                if flip_y {
                    DVec2::new(radius * ca, -radius * sa)
                } else {
                    DVec2::new(radius * ca, radius * sa)
                }
            })
            .collect()
    };

    let top_plane = Plane {
        origin: frame.origin + frame.z_axis * height,
        x_axis: frame.x_axis,
        y_axis: frame.y_axis,
        u_range: (-radius, radius),
        v_range: (-radius, radius),
    };
    let bot_plane = Plane {
        origin: frame.origin,
        x_axis: frame.x_axis,
        y_axis: -frame.y_axis,
        u_range: (-radius, radius),
        v_range: (-radius, radius),
    };

    let top_cap = tbrep.add_trimmed_face_with_loops(
        SurfaceGeom::Plane(top_plane),
        circle_uv(false),
        Vec::new(),
        true,
        feature,
        ProvenanceOp::Created,
        Vec::new(),
        "cyl_top_cap",
    );
    let bot_cap = tbrep.add_trimmed_face_with_loops(
        SurfaceGeom::Plane(bot_plane),
        circle_uv(true),
        Vec::new(),
        true,
        feature,
        ProvenanceOp::Created,
        Vec::new(),
        "cyl_bot_cap",
    );

    TrimmedSolid {
        faces: vec![wall, top_cap, bot_cap],
        oracle: SolidOracle::Cylinder {
            frame,
            radius,
            height,
        },
    }
}

/// Creates a 3-face `TrimmedSolid` Z-aligned cylinder (curved lateral wall + circular top/bottom caps).
pub fn create_trimmed_cylinder(
    tbrep: &mut TrimmedBRep,
    center: DVec3,
    radius: f64,
    height: f64,
    feature: FeatureId,
) -> TrimmedSolid {
    create_trimmed_cylinder_with_frame(tbrep, Axis3::world(center), radius, height, feature)
}

/// Creates a `TrimmedSolid` sphere (using pole-safe latitude domain `[-π/2 + ε, π/2 - ε]`).
pub fn create_trimmed_sphere(
    tbrep: &mut TrimmedBRep,
    center: DVec3,
    radius: f64,
    feature: FeatureId,
) -> TrimmedSolid {
    let sph = Sphere::new(center, radius).expect("valid sphere");
    let eps = 1e-3;
    let outer = vec![
        DVec2::new(0.0, -FRAC_PI_2 + eps),
        DVec2::new(TAU, -FRAC_PI_2 + eps),
        DVec2::new(TAU, FRAC_PI_2 - eps),
        DVec2::new(0.0, FRAC_PI_2 - eps),
    ];
    let face = tbrep.add_trimmed_face_with_loops(
        SurfaceGeom::Sphere(sph),
        outer,
        Vec::new(),
        true,
        feature,
        ProvenanceOp::Created,
        Vec::new(),
        "sphere_shell",
    );
    TrimmedSolid {
        faces: vec![face],
        oracle: SolidOracle::Sphere { center, radius },
    }
}

/// Candidate split face region before inside/outside classification.
struct SplitCandidate {
    outer_uv: Vec<DVec2>,
    inner_uvs: Vec<Vec<DVec2>>,
}

/// Finds a guaranteed strictly-interior UV sample point of a candidate face region via CDT.
fn sample_interior_uv(outer: &[DVec2], inners: &[Vec<DVec2>]) -> Option<DVec2> {
    let cdt = constrained_delaunay_2d(outer, inners, &[], 0.0);
    // Pick the largest-area triangle's centroid for maximum distance from boundaries
    let mut best: Option<(f64, DVec2)> = None;
    for &[a, b, c] in &cdt.triangles {
        let pa = cdt.vertices[a];
        let pb = cdt.vertices[b];
        let pc = cdt.vertices[c];
        let area = 0.5 * ((pb.x - pa.x) * (pc.y - pa.y) - (pb.y - pa.y) * (pc.x - pa.x)).abs();
        let cen = (pa + pb + pc) * (1.0 / 3.0);
        if best.is_none_or(|(ba, _)| area > ba) {
            best = Some((area, cen));
        }
    }
    best.map(|(_, uv)| uv)
}

/// Checks if a closed UV curve wraps across a periodic `u in [0, 2π]` domain.
fn is_periodic_u_wrap(pts: &[DVec2], u_span: f64) -> bool {
    if pts.len() < 4 {
        return false;
    }
    // Sum signed wrapped u-deltas; a seam-wrapping curve has |winding| ≈ 2π
    let mut total_du = 0.0;
    for w in pts.windows(2) {
        let mut du = w[1].x - w[0].x;
        if du > 0.5 * u_span {
            du -= u_span;
        } else if du < -0.5 * u_span {
            du += u_span;
        }
        total_du += du;
    }
    // Also close last->first
    let mut du = pts[0].x - pts[pts.len() - 1].x;
    if du > 0.5 * u_span {
        du -= u_span;
    } else if du < -0.5 * u_span {
        du += u_span;
    }
    total_du += du;
    total_du.abs() > 0.75 * u_span
}

/// Builds a monotonic `u in [0, 2π]` polyline `[(0, v0), ..., (2π, v0)]` from a seam-wrapping SSI loop.
fn normalize_u_band_curve(pts: &[DVec2], u0: f64, u1: f64) -> Vec<DVec2> {
    let mut sorted: Vec<DVec2> = pts
        .iter()
        .map(|&p| DVec2::new(p.x.clamp(u0, u1), p.y))
        .collect();
    sorted.sort_by(|a, b| a.x.total_cmp(&b.x));
    let mut dedup: Vec<DVec2> = Vec::with_capacity(sorted.len() + 2);
    for p in sorted {
        if dedup.last().is_none_or(|q| (p.x - q.x).abs() > 1e-4) {
            dedup.push(p);
        }
    }
    if dedup.is_empty() {
        return dedup;
    }
    // Interpolate exact seam value at u0 and u1
    let v_seam = 0.5 * (dedup[0].y + dedup[dedup.len() - 1].y);
    let mut band = Vec::with_capacity(dedup.len() + 2);
    if (dedup[0].x - u0).abs() > 1e-5 {
        band.push(DVec2::new(u0, v_seam));
    }
    band.extend_from_slice(&dedup);
    if (band.last().unwrap().x - u1).abs() > 1e-5 {
        band.push(DVec2::new(u1, v_seam));
    }
    band
}

/// Splits a face into candidate UV regions using all SSI curves from intersecting it with the opposite solid.
fn split_face_by_ssi_curves(
    surf: &SurfaceGeom,
    orig_outer: &[DVec2],
    orig_inners: &[Vec<DVec2>],
    ssi_pcurves: &[Vec<DVec2>],
) -> Vec<SplitCandidate> {
    if ssi_pcurves.is_empty() {
        return vec![SplitCandidate {
            outer_uv: orig_outer.to_vec(),
            inner_uvs: orig_inners.to_vec(),
        }];
    }

    let (u0, u1) = surf.domain_u();
    let u_span = (u1 - u0).abs();
    let periodic_u = surf.is_periodic_u();

    let mut band_curves: Vec<Vec<DVec2>> = Vec::new();
    let mut closed_holes: Vec<Vec<DVec2>> = Vec::new();

    for curve in ssi_pcurves {
        if curve.len() < 3 {
            continue;
        }
        if periodic_u && is_periodic_u_wrap(curve, u_span) {
            let norm = normalize_u_band_curve(curve, u0, u1);
            if norm.len() >= 2 {
                band_curves.push(norm);
            }
        } else {
            closed_holes.push(curve.clone());
        }
    }

    // Case 1: Periodic-u surface sliced into horizontal/curved v-bands
    if !band_curves.is_empty() {
        // Determine v_min and v_max of original outer loop
        let v_lo = orig_outer
            .iter()
            .map(|p| p.y)
            .fold(f64::INFINITY, f64::min);
        let v_hi = orig_outer
            .iter()
            .map(|p| p.y)
            .fold(f64::NEG_INFINITY, f64::max);

        // Sort band curves by mean v and deduplicate nearly-identical v bands
        band_curves.sort_by(|a, b| {
            let ma = a.iter().map(|p| p.y).sum::<f64>() / (a.len() as f64);
            let mb = b.iter().map(|p| p.y).sum::<f64>() / (b.len() as f64);
            ma.total_cmp(&mb)
        });
        let mut unique_bands: Vec<Vec<DVec2>> = Vec::new();
        for bc in band_curves {
            let mean_v = bc.iter().map(|p| p.y).sum::<f64>() / (bc.len() as f64);
            if mean_v <= v_lo + 1e-4 || mean_v >= v_hi - 1e-4 {
                continue;
            }
            let dup = unique_bands.last().is_some_and(|prev| {
                let pm = prev.iter().map(|p| p.y).sum::<f64>() / (prev.len() as f64);
                (pm - mean_v).abs() < 1e-3
            });
            if !dup {
                unique_bands.push(bc);
            }
        }

        if !unique_bands.is_empty() {
            let mut chains: Vec<Vec<DVec2>> = Vec::with_capacity(unique_bands.len() + 2);
            chains.push(vec![DVec2::new(u0, v_lo), DVec2::new(u1, v_lo)]);
            chains.extend(unique_bands);
            chains.push(vec![DVec2::new(u0, v_hi), DVec2::new(u1, v_hi)]);

            let mut out = Vec::with_capacity(chains.len() - 1);
            for w in chains.windows(2) {
                let lower = &w[0];
                let upper = &w[1];
                let mut poly = Vec::with_capacity(lower.len() + upper.len());
                poly.extend_from_slice(lower);
                for &pt in upper.iter().rev() {
                    poly.push(pt);
                }
                out.push(SplitCandidate {
                    outer_uv: poly,
                    inner_uvs: Vec::new(),
                });
            }
            return out;
        }
    }

    // Case 2: Non-wrapping closed SSI loops split face into outer-with-holes + inner islands
    if !closed_holes.is_empty() {
        let mut out = Vec::with_capacity(1 + closed_holes.len());
        let mut all_inners = orig_inners.to_vec();
        all_inners.extend(closed_holes.iter().cloned());
        out.push(SplitCandidate {
            outer_uv: orig_outer.to_vec(),
            inner_uvs: all_inners,
        });
        for hole in closed_holes {
            out.push(SplitCandidate {
                outer_uv: hole,
                inner_uvs: Vec::new(),
            });
        }
        return out;
    }

    vec![SplitCandidate {
        outer_uv: orig_outer.to_vec(),
        inner_uvs: orig_inners.to_vec(),
    }]
}

/// Performs a **curved-surface B-Rep Boolean operation** (`Union`, `Difference`, `Intersection`)
/// between two `TrimmedSolid`s powered by `kernel-ssi`, exact 2D CDT classification, and
/// `ProvenanceDag` TNP lineage tracking.
pub fn curved_boolean_op(
    tbrep: &mut TrimmedBRep,
    solid_a: &TrimmedSolid,
    solid_b: &TrimmedSolid,
    op: BooleanOp,
    ssi_cfg: SsiConfig,
    feature: FeatureId,
) -> TrimmedSolid {
    let mut pcurves_a: Vec<Vec<Vec<DVec2>>> = vec![Vec::new(); solid_a.faces.len()];
    let mut pcurves_b: Vec<Vec<Vec<DVec2>>> = vec![Vec::new(); solid_b.faces.len()];

    // 1. BVH dual-tree broadphase culling + pairwise exact SSI only on overlapping face pairs
    let boxes_a: Vec<(usize, IntervalBox3)> = solid_a
        .faces
        .iter()
        .enumerate()
        .filter_map(|(ia, &fid)| {
            tbrep
                .faces
                .get(fid)
                .map(|f| (ia, f.surface.bounding_box().inflate(1e-5)))
        })
        .collect();
    let boxes_b: Vec<(usize, IntervalBox3)> = solid_b
        .faces
        .iter()
        .enumerate()
        .filter_map(|(ib, &fid)| {
            tbrep
                .faces
                .get(fid)
                .map(|f| (ib, f.surface.bounding_box().inflate(1e-5)))
        })
        .collect();
    let bvh_a = Bvh3::build(&boxes_a);
    let bvh_b = Bvh3::build(&boxes_b);
    let mut candidate_pairs = Vec::new();
    Bvh3::query_tree_pairs(&bvh_a, &bvh_b, &mut candidate_pairs);

    for (ia, ib) in candidate_pairs {
        let Some(fa) = tbrep.faces.get(solid_a.faces[ia]) else {
            continue;
        };
        let Some(fb) = tbrep.faces.get(solid_b.faces[ib]) else {
            continue;
        };
        let surf_a = fa.surface.clone();
        let surf_b = fb.surface.clone();
        let ssi = intersect_surface_geoms(&surf_a, &surf_b, ssi_cfg);
        for curve in ssi.curves {
            if !curve.is_closed || curve.points.len() < 3 {
                continue;
            }
            let uva: Vec<DVec2> = curve.points.iter().map(|p| DVec2::new(p.ua, p.va)).collect();
            let uvb: Vec<DVec2> = curve.points.iter().map(|p| DVec2::new(p.ub, p.vb)).collect();
            pcurves_a[ia].push(uva);
            pcurves_b[ib].push(uvb);
        }
    }

    let mut result_faces = Vec::new();
    let keep_a_inside = matches!(op, BooleanOp::Intersection);
    let keep_b_inside = matches!(op, BooleanOp::Difference | BooleanOp::Intersection);
    let flip_b = matches!(op, BooleanOp::Difference);

    // 2. Split & classify Solid A faces against Solid B
    for (ia, &fa_id) in solid_a.faces.iter().enumerate() {
        let Some(fa) = tbrep.faces.get(fa_id).cloned() else {
            continue;
        };
        let orig_outer = tbrep.loop_uv_polygon(fa.outer_loop);
        let orig_inners: Vec<Vec<DVec2>> = fa
            .inner_loops
            .iter()
            .map(|&lid| tbrep.loop_uv_polygon(lid))
            .collect();
        let candidates = split_face_by_ssi_curves(&fa.surface, &orig_outer, &orig_inners, &pcurves_a[ia]);
        let was_split = candidates.len() > 1;
        for cand in candidates {
            let Some(sample_uv) = sample_interior_uv(&cand.outer_uv, &cand.inner_uvs) else {
                continue;
            };
            let pt = fa.surface.eval(sample_uv.x, sample_uv.y).point;
            let inside_b = solid_b.oracle.contains(pt, 1e-6);
            if inside_b == keep_a_inside {
                let fid = tbrep.add_trimmed_face_with_loops(
                    fa.surface.clone(),
                    cand.outer_uv,
                    cand.inner_uvs,
                    fa.orientation,
                    feature,
                    if was_split {
                        ProvenanceOp::Split
                    } else {
                        ProvenanceOp::Survived
                    },
                    vec![fa.tag],
                    "curved_bool_a",
                );
                result_faces.push(fid);
            }
        }
    }

    // 3. Split & classify Solid B faces against Solid A
    for (ib, &fb_id) in solid_b.faces.iter().enumerate() {
        let Some(fb) = tbrep.faces.get(fb_id).cloned() else {
            continue;
        };
        let orig_outer = tbrep.loop_uv_polygon(fb.outer_loop);
        let orig_inners: Vec<Vec<DVec2>> = fb
            .inner_loops
            .iter()
            .map(|&lid| tbrep.loop_uv_polygon(lid))
            .collect();
        let candidates = split_face_by_ssi_curves(&fb.surface, &orig_outer, &orig_inners, &pcurves_b[ib]);
        let was_split = candidates.len() > 1;
        for cand in candidates {
            let Some(sample_uv) = sample_interior_uv(&cand.outer_uv, &cand.inner_uvs) else {
                continue;
            };
            let pt = fb.surface.eval(sample_uv.x, sample_uv.y).point;
            let inside_a = solid_a.oracle.contains(pt, 1e-6);
            if inside_a == keep_b_inside {
                let fid = tbrep.add_trimmed_face_with_loops(
                    fb.surface.clone(),
                    cand.outer_uv,
                    cand.inner_uvs,
                    if flip_b { !fb.orientation } else { fb.orientation },
                    feature,
                    if was_split {
                        ProvenanceOp::Split
                    } else {
                        ProvenanceOp::Survived
                    },
                    vec![fb.tag],
                    "curved_bool_b",
                );
                result_faces.push(fid);
            }
        }
    }

    let oracle = match op {
        BooleanOp::Union => {
            SolidOracle::Union(Box::new(solid_a.oracle.clone()), Box::new(solid_b.oracle.clone()))
        }
        BooleanOp::Difference => SolidOracle::Difference(
            Box::new(solid_a.oracle.clone()),
            Box::new(solid_b.oracle.clone()),
        ),
        BooleanOp::Intersection => SolidOracle::Intersection(
            Box::new(solid_a.oracle.clone()),
            Box::new(solid_b.oracle.clone()),
        ),
    };

    TrimmedSolid {
        faces: result_faces,
        oracle,
    }
}

/// Tessellates all trimmed curved faces of a `TrimmedSolid` into a single combined `TrimmedFaceMesh`
/// using exact Conforming 2D CDT on every face.
pub fn tessellate_trimmed_solid(
    tbrep: &TrimmedBRep,
    solid: &TrimmedSolid,
    nu_steps: usize,
    nv_steps: usize,
) -> TrimmedFaceMesh {
    let mut positions = Vec::new();
    let mut normals = Vec::new();
    let mut triangles = Vec::new();

    for &fid in &solid.faces {
        let m = tbrep.tessellate_trimmed_face(fid, nu_steps, nv_steps);
        let offset = positions.len() as u32;
        positions.extend_from_slice(&m.positions);
        normals.extend_from_slice(&m.normals);
        for &[a, b, c] in &m.triangles {
            triangles.push([a + offset, b + offset, c + offset]);
        }
    }

    TrimmedFaceMesh {
        positions,
        normals,
        triangles,
    }
}

/// Computes the signed enclosed volume of a tessellated `TrimmedFaceMesh`.
pub fn mesh_signed_volume(mesh: &TrimmedFaceMesh) -> f64 {
    mesh.triangles
        .iter()
        .map(|&[a, b, c]| {
            let pa = mesh.positions[a as usize];
            let pb = mesh.positions[b as usize];
            let pc = mesh.positions[c as usize];
            pa.dot(pb.cross(pc)) / 6.0
        })
        .sum()
}

#[cfg(test)]
mod tests {
    use std::f64::consts::PI;

    use super::*;

    #[test]
    fn curved_boolean_box_minus_cylinder_exact_volume_and_tnp() {
        let mut tbrep = TrimmedBRep::new();
        let box_s = create_trimmed_box(
            &mut tbrep,
            DVec3::new(-2.0, -2.0, 0.0),
            DVec3::new(2.0, 2.0, 2.0),
            FeatureId(1),
        );
        let top_box_tag = tbrep.faces.get(box_s.faces[0]).unwrap().tag;

        let cyl_s = create_trimmed_cylinder(
            &mut tbrep,
            DVec3::new(0.0, 0.0, -1.0),
            0.9,
            4.0,
            FeatureId(2),
        );

        let drilled = curved_boolean_op(
            &mut tbrep,
            &box_s,
            &cyl_s,
            BooleanOp::Difference,
            SsiConfig::default(),
            FeatureId(3),
        );

        // 6 box faces (top & bottom each with 1 exact circular hole) + 1 inward cylinder bore = 7 faces
        assert_eq!(drilled.faces.len(), 7);
        let top_drilled = tbrep.faces.get(drilled.faces[0]).unwrap();
        assert_eq!(top_drilled.inner_loops.len(), 1);

        // TNP lineage check: original box top face resolves to the drilled top face!
        let descendants = tbrep.provenance.descendants_of(top_box_tag);
        assert!(descendants.contains(&top_drilled.tag));

        // Exact volume verification via CDT conforming tessellation
        let mesh = tessellate_trimmed_solid(&tbrep, &drilled, 16, 16);
        let vol = mesh_signed_volume(&mesh);
        let exact_vol = 4.0 * 4.0 * 2.0 - PI * 0.9 * 0.9 * 2.0;
        assert!(
            (vol - exact_vol).abs() / exact_vol < 0.015,
            "Box\\Cyl volume mismatch: got {vol:.6}, exact {exact_vol:.6}"
        );
    }

    #[test]
    fn curved_boolean_sphere_minus_cylinder_matches_archimedes_napkin_ring_theorem() {
        let mut tbrep = TrimmedBRep::new();
        let r_sph = 2.0;
        let r_cyl = 0.85;
        let sph = create_trimmed_sphere(&mut tbrep, DVec3::ZERO, r_sph, FeatureId(10));
        let cyl = create_trimmed_cylinder(
            &mut tbrep,
            DVec3::new(0.0, 0.0, -3.0),
            r_cyl,
            6.0,
            FeatureId(11),
        );

        let ring = curved_boolean_op(
            &mut tbrep,
            &sph,
            &cyl,
            BooleanOp::Difference,
            SsiConfig::default(),
            FeatureId(12),
        );

        // Exact 2 curved faces: equatorial sphere band + inward cylindrical bore
        assert_eq!(ring.faces.len(), 2);

        let mesh = tessellate_trimmed_solid(&tbrep, &ring, 24, 24);
        let vol = mesh_signed_volume(&mesh);
        // Archimedes Napkin-Ring Theorem: V = (4/3) * pi * (R^2 - r^2)^(3/2)
        let half_h = (r_sph * r_sph - r_cyl * r_cyl).sqrt();
        let exact_vol = (4.0 / 3.0) * PI * half_h.powi(3);
        assert!(
            (vol - exact_vol).abs() / exact_vol < 0.02,
            "Sphere\\Cyl napkin-ring volume mismatch: got {vol:.6}, exact {exact_vol:.6}"
        );
    }

    #[test]
    fn curved_boolean_box_minus_horizontal_rotated_cylinder_exact_volume() {
        let mut tbrep = TrimmedBRep::new();
        let bx = create_trimmed_box(
            &mut tbrep,
            DVec3::new(-2.0, -2.0, -1.5),
            DVec3::new(2.0, 2.0, 1.5),
            FeatureId(20),
        );
        // Horizontal cylinder running along +X axis from x = -3.0 to x = +3.0
        let horiz_frame = Axis3 {
            origin: DVec3::new(-3.0, 0.0, 0.0),
            x_axis: DVec3::Y,
            y_axis: DVec3::Z,
            z_axis: DVec3::X,
        };
        let r = 0.75;
        let cyl = create_trimmed_cylinder_with_frame(&mut tbrep, horiz_frame, r, 6.0, FeatureId(21));

        let drilled = curved_boolean_op(
            &mut tbrep,
            &bx,
            &cyl,
            BooleanOp::Difference,
            SsiConfig::default(),
            FeatureId(22),
        );
        assert_eq!(drilled.faces.len(), 7, "horizontal bore through box has 7 trimmed faces");

        let mesh = tessellate_trimmed_solid(&tbrep, &drilled, 20, 20);
        let vol = mesh_signed_volume(&mesh);
        let exact_vol = 4.0 * 4.0 * 3.0 - PI * r * r * 4.0;
        assert!(
            (vol - exact_vol).abs() / exact_vol < 0.02,
            "Box\\HorizontalCyl volume mismatch: got {vol:.6}, exact {exact_vol:.6}"
        );
    }
}
