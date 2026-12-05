use std::f64::consts::{FRAC_PI_2, PI, TAU};

use kernel_geom::{Axis3, Cone, Cylinder, Plane, Sphere, Torus};
use kernel_math::{Bvh3, DVec2, DVec3, IntervalBox3};
use kernel_ssi::{SsiConfig, intersect_surfaces};

use crate::arena::{FeatureId, SolidId, TrimmedFaceId};
use crate::boolean::BooleanOp;
use crate::cdt::{constrained_delaunay_2d, point_in_polygon_2d};
use crate::provenance::ProvenanceOp;
use crate::topology::{BRep, SurfaceGeom};
use crate::trimmed::{TrimmedBRep, TrimmedFaceMesh, TrimmedSolidReport};

/// Exact analytical/CSG/polyhedral point-membership oracle for curved `TrimmedSolid` classification.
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
    Cone {
        frame: Axis3,
        half_angle: f64,
        height: f64,
    },
    Torus {
        frame: Axis3,
        major_radius: f64,
        minor_radius: f64,
    },
    /// Exact generalized-winding-number + Euclidean distance oracle for any closed `BRep` solid.
    Polyhedron {
        triangles: Vec<[DVec3; 3]>,
        bbox: IntervalBox3,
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
    /// Constructs a `SolidOracle::Polyhedron` directly from any closed manifold `BRep` solid.
    pub fn from_brep(brep: &BRep, solid_id: SolidId) -> Option<Self> {
        let (positions, _normals, tris) = brep.tessellate_solid(solid_id);
        if positions.is_empty() || tris.is_empty() {
            return None;
        }
        let triangles: Vec<[DVec3; 3]> = tris
            .into_iter()
            .map(|[a, b, c]| [positions[a as usize], positions[b as usize], positions[c as usize]])
            .collect();
        let bbox = IntervalBox3::from_points(&positions);
        Some(Self::Polyhedron { triangles, bbox })
    }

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
            Self::Cone {
                frame,
                half_angle,
                height,
            } => {
                let d = p - frame.origin;
                let lx = d.dot(frame.x_axis);
                let ly = d.dot(frame.y_axis);
                let lz = d.dot(frame.z_axis);
                if lz <= tol || lz >= height - tol {
                    return false;
                }
                let r_xy = lx.hypot(ly);
                // Exact perpendicular signed clearance inside conical wall
                let wall_clearance = (lz * half_angle.tan() - r_xy) * half_angle.cos();
                wall_clearance > tol
            }
            Self::Torus {
                frame,
                major_radius,
                minor_radius,
            } => {
                let d = p - frame.origin;
                let lx = d.dot(frame.x_axis);
                let ly = d.dot(frame.y_axis);
                let lz = d.dot(frame.z_axis);
                let r_xy = lx.hypot(ly);
                let tube_dist = (r_xy - *major_radius).hypot(lz);
                tube_dist < *minor_radius - tol
            }
            Self::Polyhedron { triangles, bbox } => {
                let pad = tol.abs() + 1e-6;
                if !bbox.inflate(pad).contains_point(p) {
                    return false;
                }
                let (winding, min_d2) = polyhedron_winding_and_dist_sq(p, triangles);
                let dist = min_d2.sqrt();
                let signed_dist = if winding > 0.5 { -dist } else { dist };
                signed_dist < -tol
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

/// Computes exact Van Oosterom–Strackee generalized winding number (`~1.0` inside, `~0.0` outside)
/// and exact squared Euclidean distance to the closest triangle of a closed polyhedron.
fn polyhedron_winding_and_dist_sq(p: DVec3, triangles: &[[DVec3; 3]]) -> (f64, f64) {
    let mut omega = 0.0_f64;
    let mut min_d2 = f64::INFINITY;
    for &[a, b, c] in triangles {
        let d2 = point_to_triangle_dist_sq(p, a, b, c);
        if d2 < min_d2 {
            min_d2 = d2;
        }
        let va = a - p;
        let vb = b - p;
        let vc = c - p;
        let la = va.length();
        let lb = vb.length();
        let lc = vc.length();
        if la < 1e-14 || lb < 1e-14 || lc < 1e-14 {
            continue;
        }
        let num = va.dot(vb.cross(vc));
        let den = la * lb * lc + va.dot(vb) * lc + vb.dot(vc) * la + vc.dot(va) * lb;
        omega += 2.0 * num.atan2(den);
    }
    (omega / (4.0 * PI), min_d2)
}

/// Exact closest-point squared distance from 3D point `p` to triangle `(a, b, c)`.
fn point_to_triangle_dist_sq(p: DVec3, a: DVec3, b: DVec3, c: DVec3) -> f64 {
    let ab = b - a;
    let ac = c - a;
    let ap = p - a;
    let d1 = ab.dot(ap);
    let d2 = ac.dot(ap);
    if d1 <= 0.0 && d2 <= 0.0 {
        return ap.length_squared();
    }
    let bp = p - b;
    let d3 = ab.dot(bp);
    let d4 = ac.dot(bp);
    if d3 >= 0.0 && d4 <= d3 {
        return bp.length_squared();
    }
    let vc = d1 * d4 - d3 * d2;
    if vc <= 0.0 && d1 >= 0.0 && d3 <= 0.0 {
        let v = d1 / (d1 - d3);
        return (p - (a + ab * v)).length_squared();
    }
    let cp = p - c;
    let d5 = ab.dot(cp);
    let d6 = ac.dot(cp);
    if d6 >= 0.0 && d5 <= d6 {
        return cp.length_squared();
    }
    let vb = d5 * d2 - d1 * d6;
    if vb <= 0.0 && d2 >= 0.0 && d6 <= 0.0 {
        let w = d2 / (d2 - d6);
        return (p - (a + ac * w)).length_squared();
    }
    let va = d3 * d6 - d5 * d4;
    if va <= 0.0 && (d4 - d3) >= 0.0 && (d5 - d6) >= 0.0 {
        let w = (d4 - d3) / ((d4 - d3) + (d5 - d6));
        return (p - (b + (c - b) * w)).length_squared();
    }
    let denom = 1.0 / (va + vb + vc);
    let v = vb * denom;
    let w = vc * denom;
    (p - (a + ab * v + ac * w)).length_squared()
}

/// Curved trimmed-B-Rep solid composed of `TrimmedFaceId`s inside a `TrimmedBRep` arena.
#[derive(Debug, Clone)]
pub struct TrimmedSolid {
    pub faces: Vec<TrimmedFaceId>,
    pub oracle: SolidOracle,
}

macro_rules! dispatch_ssi_a {
    ($a:expr, $sb:expr, $cfg:expr) => {
        match $a {
            SurfaceGeom::Plane(sa) => intersect_surfaces(sa, $sb, $cfg),
            SurfaceGeom::Cylinder(sa) => intersect_surfaces(sa, $sb, $cfg),
            SurfaceGeom::Sphere(sa) => intersect_surfaces(sa, $sb, $cfg),
            SurfaceGeom::Cone(sa) => intersect_surfaces(sa, $sb, $cfg),
            SurfaceGeom::Torus(sa) => intersect_surfaces(sa, $sb, $cfg),
            SurfaceGeom::Bezier(sa) => intersect_surfaces(sa, $sb, $cfg),
            SurfaceGeom::Nurbs(sa) => intersect_surfaces(sa, $sb, $cfg),
        }
    };
}

/// Runs `kernel_ssi::intersect_surfaces` between any two `SurfaceGeom` variants.
pub fn intersect_surface_geoms(
    a: &SurfaceGeom,
    b: &SurfaceGeom,
    cfg: SsiConfig,
) -> kernel_ssi::SsiResult {
    match b {
        SurfaceGeom::Plane(sb) => dispatch_ssi_a!(a, sb, cfg),
        SurfaceGeom::Cylinder(sb) => dispatch_ssi_a!(a, sb, cfg),
        SurfaceGeom::Sphere(sb) => dispatch_ssi_a!(a, sb, cfg),
        SurfaceGeom::Cone(sb) => dispatch_ssi_a!(a, sb, cfg),
        SurfaceGeom::Torus(sb) => dispatch_ssi_a!(a, sb, cfg),
        SurfaceGeom::Bezier(sb) => dispatch_ssi_a!(a, sb, cfg),
        SurfaceGeom::Nurbs(sb) => dispatch_ssi_a!(a, sb, cfg),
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

/// Creates a 2-face `TrimmedSolid` cone aligned along an arbitrary `Axis3` frame:
/// apex at `frame.origin`, opening along `+frame.z_axis` to `height` with circular base cap.
pub fn create_trimmed_cone_with_frame(
    tbrep: &mut TrimmedBRep,
    frame: Axis3,
    half_angle: f64,
    height: f64,
    feature: FeatureId,
) -> TrimmedSolid {
    let cone = Cone::with_frame(frame, half_angle, height).expect("valid cone");
    let v_eps = 1e-4_f64.min(height * 0.01);
    let wall_outer = vec![
        DVec2::new(0.0, v_eps),
        DVec2::new(TAU, v_eps),
        DVec2::new(TAU, height),
        DVec2::new(0.0, height),
    ];
    let wall = tbrep.add_trimmed_face_with_loops(
        SurfaceGeom::Cone(cone),
        wall_outer,
        Vec::new(),
        true,
        feature,
        ProvenanceOp::Created,
        Vec::new(),
        "cone_wall",
    );

    let base_r = height * half_angle.tan();
    let n_seg = 48;
    let cap_uv: Vec<DVec2> = (0..n_seg)
        .map(|i| {
            let a = TAU * (i as f64) / (n_seg as f64);
            let (sa, ca) = a.sin_cos();
            DVec2::new(base_r * ca, base_r * sa)
        })
        .collect();
    let cap_plane = Plane {
        origin: frame.origin + frame.z_axis * height,
        x_axis: frame.x_axis,
        y_axis: frame.y_axis,
        u_range: (-base_r, base_r),
        v_range: (-base_r, base_r),
    };
    let cap = tbrep.add_trimmed_face_with_loops(
        SurfaceGeom::Plane(cap_plane),
        cap_uv,
        Vec::new(),
        true,
        feature,
        ProvenanceOp::Created,
        Vec::new(),
        "cone_base_cap",
    );

    TrimmedSolid {
        faces: vec![wall, cap],
        oracle: SolidOracle::Cone {
            frame,
            half_angle,
            height,
        },
    }
}

/// Creates a Z-aligned `TrimmedSolid` cone with apex at `apex`, opening along `+Z`.
pub fn create_trimmed_cone(
    tbrep: &mut TrimmedBRep,
    apex: DVec3,
    half_angle: f64,
    height: f64,
    feature: FeatureId,
) -> TrimmedSolid {
    create_trimmed_cone_with_frame(tbrep, Axis3::world(apex), half_angle, height, feature)
}

/// Creates a single-face closed `TrimmedSolid` torus in an arbitrary `Axis3` frame.
pub fn create_trimmed_torus_with_frame(
    tbrep: &mut TrimmedBRep,
    frame: Axis3,
    major_radius: f64,
    minor_radius: f64,
    feature: FeatureId,
) -> TrimmedSolid {
    let torus = Torus::with_frame(frame, major_radius, minor_radius).expect("valid torus");
    let face = tbrep.add_full_face(SurfaceGeom::Torus(torus), feature, "torus_shell");
    TrimmedSolid {
        faces: vec![face],
        oracle: SolidOracle::Torus {
            frame,
            major_radius,
            minor_radius,
        },
    }
}

/// Creates a Z-axis `TrimmedSolid` torus centered at `center`.
pub fn create_trimmed_torus(
    tbrep: &mut TrimmedBRep,
    center: DVec3,
    major_radius: f64,
    minor_radius: f64,
    feature: FeatureId,
) -> TrimmedSolid {
    create_trimmed_torus_with_frame(tbrep, Axis3::world(center), major_radius, minor_radius, feature)
}

/// Converts any arbitrary closed manifold `BRep` solid (including non-convex L-brackets,
/// revolved parts, drafted extrusions, filleted solids, or shells) into a `TrimmedSolid`
/// with an exact `SolidOracle::Polyhedron`, ready for exact curved SSI Booleans!
pub fn brep_solid_to_trimmed_solid(
    brep: &BRep,
    solid_id: SolidId,
    tbrep: &mut TrimmedBRep,
    feature: FeatureId,
) -> Option<TrimmedSolid> {
    let solid = brep.solids.get(solid_id)?;
    let oracle = SolidOracle::from_brep(brep, solid_id)?;
    let mut faces = Vec::with_capacity(solid.faces.len());

    for &fid in &solid.faces {
        let Some(face) = brep.faces.get(fid) else {
            continue;
        };
        let pts: Vec<DVec3> = face
            .vertices
            .iter()
            .filter_map(|&vid| brep.vertices.get(vid).map(|v| v.point))
            .collect();
        if pts.len() < 3 {
            continue;
        }
        let n = face.normal.normalize();
        let ref_v = if n.x.abs() < 0.9 { DVec3::X } else { DVec3::Y };
        let u_ax = ref_v.cross(n).normalize();
        let v_ax = n.cross(u_ax);
        let origin = pts[0];

        let mut outer_uv = Vec::with_capacity(pts.len());
        let mut u_min = f64::INFINITY;
        let mut u_max = f64::NEG_INFINITY;
        let mut v_min = f64::INFINITY;
        let mut v_max = f64::NEG_INFINITY;
        for &p in &pts {
            let d = p - origin;
            let u = d.dot(u_ax);
            let v = d.dot(v_ax);
            u_min = u_min.min(u);
            u_max = u_max.max(u);
            v_min = v_min.min(v);
            v_max = v_max.max(v);
            outer_uv.push(DVec2::new(u, v));
        }
        if (u_max - u_min) < 1e-10 || (v_max - v_min) < 1e-10 {
            continue;
        }
        let plane = Plane {
            origin,
            x_axis: u_ax,
            y_axis: v_ax,
            u_range: (u_min, u_max),
            v_range: (v_min, v_max),
        };
        let tfid = tbrep.add_trimmed_face_with_loops(
            SurfaceGeom::Plane(plane),
            outer_uv,
            Vec::new(),
            true,
            feature,
            ProvenanceOp::Created,
            Vec::new(),
            "brep_bridged_face",
        );
        faces.push(tfid);
    }

    if faces.is_empty() {
        return None;
    }
    Some(TrimmedSolid { faces, oracle })
}

/// A 2D `(u, v)` intersection curve branch on a face (either closed loop or open curve).
#[derive(Debug, Clone)]
struct SsiPcurve {
    pts: Vec<DVec2>,
    is_closed: bool,
}

/// Public candidate region returned by `split_trimmed_face_by_pcurves`.
#[derive(Debug, Clone)]
pub struct FaceSplitRegion {
    pub outer_uv: Vec<DVec2>,
    pub inner_uvs: Vec<Vec<DVec2>>,
    pub sample_uv: DVec2,
}

/// Splits a trimmed face's `(orig_outer, orig_inners)` by one or more 2D UV pcurves
/// `(pts, is_closed)`, handling periodic `u`-bands, seam-wrapping loops, open boundary chords,
/// and nested inner holes. Used by curved Booleans and applied curved rolling-ball fillets.
pub fn split_trimmed_face_by_pcurves(
    surf: &SurfaceGeom,
    orig_outer: &[DVec2],
    orig_inners: &[Vec<DVec2>],
    pcurves: &[(Vec<DVec2>, bool)],
) -> Vec<FaceSplitRegion> {
    let wrapped: Vec<SsiPcurve> = pcurves
        .iter()
        .map(|(pts, is_closed)| SsiPcurve {
            pts: pts.clone(),
            is_closed: *is_closed,
        })
        .collect();
    split_face_by_ssi_curves(surf, orig_outer, orig_inners, &wrapped)
        .into_iter()
        .filter_map(|c| {
            let sample_uv = sample_interior_uv(&c.outer_uv, &c.inner_uvs)?;
            Some(FaceSplitRegion {
                outer_uv: c.outer_uv,
                inner_uvs: c.inner_uvs,
                sample_uv,
            })
        })
        .collect()
}

/// Candidate split face region before inside/outside classification.
struct SplitCandidate {
    outer_uv: Vec<DVec2>,
    inner_uvs: Vec<Vec<DVec2>>,
}

/// Signed area of a 2D polygon (`> 0` for CCW, `< 0` for CW).
fn polygon_signed_area_2d(poly: &[DVec2]) -> f64 {
    let n = poly.len();
    if n < 3 {
        return 0.0;
    }
    let mut sum = 0.0;
    for i in 0..n {
        let a = poly[i];
        let b = poly[(i + 1) % n];
        sum += a.x * b.y - b.x * a.y;
    }
    0.5 * sum
}

/// Cleans consecutive duplicate vertices and ensures CCW winding (`area > 0`).
fn clean_ccw_polygon_2d(poly: &[DVec2]) -> Vec<DVec2> {
    let mut out: Vec<DVec2> = Vec::with_capacity(poly.len());
    for &p in poly {
        if out.last().is_none_or(|&q| (p - q).length_squared() > 1e-16) {
            out.push(p);
        }
    }
    while out.len() >= 2 && (out[0] - *out.last().unwrap()).length_squared() <= 1e-16 {
        out.pop();
    }
    if polygon_signed_area_2d(&out) < 0.0 {
        out.reverse();
    }
    out
}

/// Minimum Euclidean distance from 2D point `p` to segment `(a, b)`, returning `(dist, t in [0,1])`.
#[inline]
fn point_to_seg_2d(p: DVec2, a: DVec2, b: DVec2) -> (f64, f64) {
    let ab = b - a;
    let l2 = ab.length_squared();
    if l2 < 1e-24 {
        return ((p - a).length(), 0.0);
    }
    let t = ((p - a).dot(ab) / l2).clamp(0.0, 1.0);
    let q = a + ab * t;
    ((p - q).length(), t)
}

/// Closest boundary projection of 2D point `p` onto polygon `poly`: `(dist, edge_idx, t, projected_pt)`.
fn closest_point_on_polygon_boundary(p: DVec2, poly: &[DVec2]) -> Option<(f64, usize, f64, DVec2)> {
    let n = poly.len();
    if n < 2 {
        return None;
    }
    let mut best: Option<(f64, usize, f64, DVec2)> = None;
    for i in 0..n {
        let a = poly[i];
        let b = poly[(i + 1) % n];
        let (d, t) = point_to_seg_2d(p, a, b);
        if best.is_none_or(|(bd, _, _, _)| d < bd) {
            best = Some((d, i, t, a + (b - a) * t));
        }
    }
    best
}

/// Returns `true` iff `uv` lies inside or within `tol` of the trimmed UV domain `(outer, inners)`.
fn uv_inside_trimmed_tol(uv: DVec2, outer: &[DVec2], inners: &[Vec<DVec2>], tol: f64) -> bool {
    let inside_outer = point_in_polygon_2d(uv, outer)
        || closest_point_on_polygon_boundary(uv, outer).is_some_and(|(d, _, _, _)| d <= tol);
    if !inside_outer {
        return false;
    }
    for hole in inners {
        if point_in_polygon_2d(uv, hole)
            && closest_point_on_polygon_boundary(uv, hole).is_none_or(|(d, _, _, _)| d > tol)
        {
            return false;
        }
    }
    true
}

#[inline]
fn wrap_param(v: f64, dom: (f64, f64), periodic: bool) -> f64 {
    if !periodic {
        return v;
    }
    let span = dom.1 - dom.0;
    if span <= 0.0 {
        return v;
    }
    dom.0 + (v - dom.0).rem_euclid(span)
}

#[inline]
fn lerp_uv_periodic(
    a: DVec2,
    b: DVec2,
    t: f64,
    dom_u: (f64, f64),
    dom_v: (f64, f64),
    per_u: bool,
    per_v: bool,
) -> DVec2 {
    let span_u = dom_u.1 - dom_u.0;
    let span_v = dom_v.1 - dom_v.0;
    let mut du = b.x - a.x;
    if per_u && span_u > 0.0 {
        if du > 0.5 * span_u {
            du -= span_u;
        } else if du < -0.5 * span_u {
            du += span_u;
        }
    }
    let mut dv = b.y - a.y;
    if per_v && span_v > 0.0 {
        if dv > 0.5 * span_v {
            dv -= span_v;
        } else if dv < -0.5 * span_v {
            dv += span_v;
        }
    }
    DVec2::new(
        wrap_param(a.x + t * du, dom_u, per_u),
        wrap_param(a.y + t * dv, dom_v, per_v),
    )
}

/// Clips an SSI `IntersectionCurve` simultaneously against BOTH faces' actual trimmed UV regions
/// so phantom cuts outside a non-rectangular trimmed face (e.g. L-bracket or circular cap) are
/// never leaked onto the partner face!
#[allow(clippy::too_many_arguments)]
fn clip_ssi_curve_to_face_pair(
    curve: &kernel_ssi::IntersectionCurve,
    surf_a: &SurfaceGeom,
    outer_a: &[DVec2],
    inners_a: &[Vec<DVec2>],
    surf_b: &SurfaceGeom,
    outer_b: &[DVec2],
    inners_b: &[Vec<DVec2>],
) -> (Vec<SsiPcurve>, Vec<SsiPcurve>) {
    let n = curve.points.len();
    if n < 2 {
        return (Vec::new(), Vec::new());
    }
    let tol = 2e-3;
    let valid_pair = |uva: DVec2, uvb: DVec2| -> bool {
        uv_inside_trimmed_tol(uva, outer_a, inners_a, tol)
            && uv_inside_trimmed_tol(uvb, outer_b, inners_b, tol)
    };

    let pts_a: Vec<DVec2> = curve.points.iter().map(|p| DVec2::new(p.ua, p.va)).collect();
    let pts_b: Vec<DVec2> = curve.points.iter().map(|p| DVec2::new(p.ub, p.vb)).collect();
    let valid_flags: Vec<bool> = (0..n).map(|i| valid_pair(pts_a[i], pts_b[i])).collect();

    // Fast path: closed curve completely valid on both faces
    if curve.is_closed && n >= 3 && valid_flags.iter().all(|&v| v) {
        return (
            vec![SsiPcurve {
                pts: pts_a,
                is_closed: true,
            }],
            vec![SsiPcurve {
                pts: pts_b,
                is_closed: true,
            }],
        );
    }

    // Fast path: open curve completely valid on both faces
    if !curve.is_closed && valid_flags.iter().all(|&v| v) {
        return (
            vec![SsiPcurve {
                pts: pts_a,
                is_closed: false,
            }],
            vec![SsiPcurve {
                pts: pts_b,
                is_closed: false,
            }],
        );
    }

    // If completely outside, discard immediately
    if valid_flags.iter().all(|&v| !v) {
        return (Vec::new(), Vec::new());
    }

    let dua = surf_a.domain_u();
    let dva = surf_a.domain_v();
    let pua = surf_a.is_periodic_u();
    let pva = surf_a.is_periodic_v();
    let dub = surf_b.domain_u();
    let dvb = surf_b.domain_v();
    let pub_ = surf_b.is_periodic_u();
    let pvb = surf_b.is_periodic_v();

    // Rotate closed partially-outside curves so traversal starts at an outside point
    let start_idx = if curve.is_closed {
        valid_flags.iter().position(|&v| !v).unwrap_or(0)
    } else {
        0
    };
    let seg_count = if curve.is_closed { n } else { n - 1 };

    let mut out_a = Vec::new();
    let mut out_b = Vec::new();
    let mut run_a: Vec<DVec2> = Vec::new();
    let mut run_b: Vec<DVec2> = Vec::new();

    let bisect_crossing = |a0: DVec2, a1: DVec2, b0: DVec2, b1: DVec2, v0: bool| -> (DVec2, DVec2) {
        let mut lo = 0.0_f64;
        let mut hi = 1.0_f64;
        for _ in 0..16 {
            let mid = 0.5 * (lo + hi);
            let ma = lerp_uv_periodic(a0, a1, mid, dua, dva, pua, pva);
            let mb = lerp_uv_periodic(b0, b1, mid, dub, dvb, pub_, pvb);
            if valid_pair(ma, mb) == v0 {
                lo = mid;
            } else {
                hi = mid;
            }
        }
        let t = if v0 { lo } else { hi };
        (
            lerp_uv_periodic(a0, a1, t, dua, dva, pua, pva),
            lerp_uv_periodic(b0, b1, t, dub, dvb, pub_, pvb),
        )
    };

    for step in 0..seg_count {
        let i0 = (start_idx + step) % n;
        let i1 = (start_idx + step + 1) % n;
        let v0 = valid_flags[i0];
        let v1 = valid_flags[i1];
        if v0 && v1 {
            if run_a.is_empty() {
                run_a.push(pts_a[i0]);
                run_b.push(pts_b[i0]);
            }
            run_a.push(pts_a[i1]);
            run_b.push(pts_b[i1]);
        } else if v0 && !v1 {
            if run_a.is_empty() {
                run_a.push(pts_a[i0]);
                run_b.push(pts_b[i0]);
            }
            let (ca, cb) = bisect_crossing(pts_a[i0], pts_a[i1], pts_b[i0], pts_b[i1], true);
            run_a.push(ca);
            run_b.push(cb);
            if run_a.len() >= 2 {
                out_a.push(SsiPcurve {
                    pts: std::mem::take(&mut run_a),
                    is_closed: false,
                });
                out_b.push(SsiPcurve {
                    pts: std::mem::take(&mut run_b),
                    is_closed: false,
                });
            } else {
                run_a.clear();
                run_b.clear();
            }
        } else if !v0 && v1 {
            let (ca, cb) = bisect_crossing(pts_a[i0], pts_a[i1], pts_b[i0], pts_b[i1], false);
            run_a.push(ca);
            run_b.push(cb);
            run_a.push(pts_a[i1]);
            run_b.push(pts_b[i1]);
        }
    }

    if run_a.len() >= 2 {
        out_a.push(SsiPcurve {
            pts: run_a,
            is_closed: false,
        });
        out_b.push(SsiPcurve {
            pts: run_b,
            is_closed: false,
        });
    }

    (out_a, out_b)
}

/// Finds a guaranteed strictly-interior UV sample point of a candidate face region via CDT.
fn sample_interior_uv(outer: &[DVec2], inners: &[Vec<DVec2>]) -> Option<DVec2> {
    let cdt = constrained_delaunay_2d(outer, inners, &[], 0.0);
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

/// Checks if a closed UV curve wraps across a periodic `u in [0, 2π]` domain with net winding ±2π.
fn is_periodic_u_wrap(pts: &[DVec2], u_span: f64) -> bool {
    if pts.len() < 4 || u_span <= 0.0 {
        return false;
    }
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
    let mut du = pts[0].x - pts[pts.len() - 1].x;
    if du > 0.5 * u_span {
        du -= u_span;
    } else if du < -0.5 * u_span {
        du += u_span;
    }
    total_du += du;
    total_du.abs() > 0.75 * u_span
}

/// Checks if a closed UV loop jumps across a periodic seam without wrapping all the way around.
fn has_periodic_seam_jump(pts: &[DVec2], is_closed: bool, u_span: f64, per_u: bool, v_span: f64, per_v: bool) -> bool {
    let n = pts.len();
    if n < 2 {
        return false;
    }
    let segs = if is_closed { n } else { n - 1 };
    for i in 0..segs {
        let a = pts[i];
        let b = pts[(i + 1) % n];
        if per_u && u_span > 0.0 && (b.x - a.x).abs() > 0.5 * u_span {
            return true;
        }
        if per_v && v_span > 0.0 && (b.y - a.y).abs() > 0.5 * v_span {
            return true;
        }
    }
    false
}

/// Splits a curve (open or closed) wherever it crosses a periodic `u` or `v` seam,
/// inserting exact interpolated seam endpoints `(u0, v_seam)` and `(u1, v_seam)` so every
/// output piece is continuous inside `[u0, u1] × [v0, v1]`.
fn split_curve_at_periodic_seams(
    pts: &[DVec2],
    is_closed: bool,
    dom_u: (f64, f64),
    per_u: bool,
    dom_v: (f64, f64),
    per_v: bool,
) -> Vec<Vec<DVec2>> {
    let n = pts.len();
    if n < 2 {
        return Vec::new();
    }
    let u_span = dom_u.1 - dom_u.0;
    let v_span = dom_v.1 - dom_v.0;

    // For a closed loop with a seam jump, rotate so we start right AFTER a seam jump
    // so continuous arcs aren't fragmented at index 0.
    let mut ordered = pts.to_vec();
    if is_closed {
        let mut jump_idx = None;
        for i in 0..n {
            let a = ordered[i];
            let b = ordered[(i + 1) % n];
            if (per_u && u_span > 0.0 && (b.x - a.x).abs() > 0.5 * u_span)
                || (per_v && v_span > 0.0 && (b.y - a.y).abs() > 0.5 * v_span)
            {
                jump_idx = Some((i + 1) % n);
                break;
            }
        }
        if let Some(j) = jump_idx {
            ordered.rotate_left(j);
        }
    }

    let seg_count = if is_closed { n } else { n - 1 };
    let mut pieces: Vec<Vec<DVec2>> = Vec::new();
    let mut cur: Vec<DVec2> = vec![ordered[0]];

    for s in 0..seg_count {
        let a = ordered[s];
        let b = ordered[(s + 1) % n];
        let du_raw = b.x - a.x;
        let dv_raw = b.y - a.y;
        let jump_u = per_u && u_span > 0.0 && du_raw.abs() > 0.5 * u_span;
        let jump_v = per_v && v_span > 0.0 && dv_raw.abs() > 0.5 * v_span;

        if jump_u {
            // Unwrap b relative to a across u-seam
            let b_unwrapped_x = if du_raw > 0.0 {
                b.x - u_span
            } else {
                b.x + u_span
            };
            let seam_x_exit = if du_raw > 0.0 { dom_u.0 } else { dom_u.1 };
            let seam_x_enter = if du_raw > 0.0 { dom_u.1 } else { dom_u.0 };
            let denom = b_unwrapped_x - a.x;
            let t = if denom.abs() > 1e-14 {
                ((seam_x_exit - a.x) / denom).clamp(0.0, 1.0)
            } else {
                0.5
            };
            let v_seam = a.y + t * (b.y - a.y);
            cur.push(DVec2::new(seam_x_exit, v_seam));
            if cur.len() >= 2 {
                pieces.push(std::mem::take(&mut cur));
            } else {
                cur.clear();
            }
            cur.push(DVec2::new(seam_x_enter, v_seam));
            cur.push(b);
        } else if jump_v {
            let b_unwrapped_y = if dv_raw > 0.0 {
                b.y - v_span
            } else {
                b.y + v_span
            };
            let seam_y_exit = if dv_raw > 0.0 { dom_v.0 } else { dom_v.1 };
            let seam_y_enter = if dv_raw > 0.0 { dom_v.1 } else { dom_v.0 };
            let denom = b_unwrapped_y - a.y;
            let t = if denom.abs() > 1e-14 {
                ((seam_y_exit - a.y) / denom).clamp(0.0, 1.0)
            } else {
                0.5
            };
            let u_seam = a.x + t * (b.x - a.x);
            cur.push(DVec2::new(u_seam, seam_y_exit));
            if cur.len() >= 2 {
                pieces.push(std::mem::take(&mut cur));
            } else {
                cur.clear();
            }
            cur.push(DVec2::new(u_seam, seam_y_enter));
            cur.push(b);
        } else {
            cur.push(b);
        }
    }
    if cur.len() >= 2 {
        pieces.push(cur);
    }

    // If closed and split into >= 2 pieces, note the very first and last piece might share `ordered[0]`
    if is_closed && pieces.len() >= 2 {
        let first_pt = pieces[0][0];
        let last_end = *pieces.last().unwrap().last().unwrap();
        if (first_pt - last_end).length() < 1e-4 {
            let tail = pieces.pop().unwrap();
            let mut merged = tail;
            merged.extend_from_slice(&pieces[0][1..]);
            pieces[0] = merged;
        }
    }
    pieces
}

/// Chains open SSI pcurves at **strictly-interior** endpoints (endpoints not resting on `orig_outer`)
/// into maximal boundary-to-boundary open chords and newly-closed interior UV loops!
fn chain_open_pcurves(
    mut pieces: Vec<Vec<DVec2>>,
    orig_outer: &[DVec2],
    bnd_tol: f64,
    join_tol: f64,
) -> (Vec<Vec<DVec2>>, Vec<Vec<DVec2>>) {
    let is_on_boundary = |p: DVec2| -> bool {
        closest_point_on_polygon_boundary(p, orig_outer).is_some_and(|(d, _, _, _)| d <= bnd_tol)
    };

    let mut closed_loops = Vec::new();
    let mut open_chords = Vec::new();

    // Remove tiny degenerate pieces
    pieces.retain(|c| c.len() >= 2 && (c[0] - *c.last().unwrap()).length() > 1e-7);

    // Greedily merge chains that share an interior endpoint
    loop {
        let mut merged_any = false;
        let m = pieces.len();
        'outer: for i in 0..m {
            let a_start = pieces[i][0];
            let a_end = *pieces[i].last().unwrap();
            let a_start_int = !is_on_boundary(a_start);
            let a_end_int = !is_on_boundary(a_end);
            if !a_start_int && !a_end_int {
                continue;
            }

            let mut best: Option<(usize, u8, f64)> = None;
            for (j, other) in pieces.iter().enumerate() {
                if j == i {
                    continue;
                }
                let b_start = other[0];
                let b_end = *other.last().unwrap();
                // 4 endpoint pairings (code 0: a_end-b_start, 1: a_end-b_end, 2: a_start-b_end, 3: a_start-b_start)
                let candidates = [
                    (a_end_int, 0u8, (a_end - b_start).length()),
                    (a_end_int, 1u8, (a_end - b_end).length()),
                    (a_start_int, 2u8, (a_start - b_end).length()),
                    (a_start_int, 3u8, (a_start - b_start).length()),
                ];
                for (allowed, code, dist) in candidates {
                    if allowed && dist <= join_tol && best.is_none_or(|(_, _, bd)| dist < bd) {
                        best = Some((j, code, dist));
                    }
                }
            }

            if let Some((j, code, _)) = best {
                let mut other = pieces.remove(j);
                let target_idx = if j < i { i - 1 } else { i };
                let mut base = std::mem::take(&mut pieces[target_idx]);
                match code {
                    0 => {
                        base.extend_from_slice(&other[1..]);
                    }
                    1 => {
                        other.reverse();
                        base.extend_from_slice(&other[1..]);
                    }
                    2 => {
                        other.extend_from_slice(&base[1..]);
                        base = other;
                    }
                    _ => {
                        other.reverse();
                        other.extend_from_slice(&base[1..]);
                        base = other;
                    }
                }
                pieces[target_idx] = base;
                merged_any = true;
                break 'outer;
            }
        }
        if !merged_any {
            break;
        }
    }

    for mut c in pieces {
        if c.len() >= 3 && (c[0] - *c.last().unwrap()).length() <= join_tol {
            // Closed loop formed by chaining open curves!
            if (c[0] - *c.last().unwrap()).length() < 1e-4 {
                c.pop();
            }
            let cleaned = clean_ccw_polygon_2d(&c);
            if cleaned.len() >= 3 && polygon_signed_area_2d(&cleaned) > 1e-8 {
                closed_loops.push(cleaned);
            }
        } else if c.len() >= 2 {
            open_chords.push(c);
        }
    }

    (closed_loops, open_chords)
}

/// 2D segment-segment intersection between `(a0, a1)` and `(b0, b1)`.
/// Returns `Some((u, v, pt))` with `u in [0, 1], v in [0, 1]` when non-parallel segments intersect.
fn intersect_segments_2d(a0: DVec2, a1: DVec2, b0: DVec2, b1: DVec2) -> Option<(f64, f64, DVec2)> {
    let da = a1 - a0;
    let db = b1 - b0;
    let cross = da.x * db.y - da.y * db.x;
    if cross.abs() < 1e-14 {
        return None;
    }
    let ab = b0 - a0;
    let u = (ab.x * db.y - ab.y * db.x) / cross;
    let v = (ab.x * da.y - ab.y * da.x) / cross;
    let eps = 1e-9;
    if u >= -eps && u <= 1.0 + eps && v >= -eps && v <= 1.0 + eps {
        let uc = u.clamp(0.0, 1.0);
        let vc = v.clamp(0.0, 1.0);
        Some((uc, vc, a0 + da * uc))
    } else {
        None
    }
}

/// Walks CCW forward along `poly`'s perimeter from `(e_from, t_from)` to `(e_to, t_to)`,
/// returning the strictly-intermediate polygon vertices.
fn walk_polygon_perimeter_ccw(
    poly: &[DVec2],
    e_from: usize,
    t_from: f64,
    e_to: usize,
    t_to: f64,
) -> Vec<DVec2> {
    let n = poly.len();
    let mut verts = Vec::new();
    if n == 0 || (e_from == e_to && t_to >= t_from) {
        return verts;
    }
    let mut idx = (e_from + 1) % n;
    for _ in 0..n {
        verts.push(poly[idx]);
        if idx == e_to {
            break;
        }
        idx = (idx + 1) % n;
    }
    verts
}

/// Splits a simple CCW 2D polygon `poly` by an open polyline `chord` (which may start/end on or
/// outside `poly`'s boundary). Returns the resulting split sub-polygons (or `[poly]` unchanged).
fn split_polygon_by_open_chord(poly_raw: &[DVec2], chord: &[DVec2]) -> Vec<Vec<DVec2>> {
    let poly = clean_ccw_polygon_2d(poly_raw);
    let n = poly.len();
    if n < 3 || chord.len() < 2 {
        return vec![poly];
    }

    // Collect ordered events along `chord`: `(seg_idx, u_on_seg, edge_idx, t_on_edge, pt)`
    let snap_tol = 3e-2;
    let mut hits: Vec<(usize, f64, usize, f64, DVec2)> = Vec::new();

    // Check if chord start lies on or very close to poly boundary
    if let Some((d, e, t, q)) = closest_point_on_polygon_boundary(chord[0], &poly)
        && d <= snap_tol
    {
        hits.push((0, 0.0, e, t, q));
    }

    // Exact segment-edge crossings
    for seg_i in 0..(chord.len() - 1) {
        let c0 = chord[seg_i];
        let c1 = chord[seg_i + 1];
        for edge_j in 0..n {
            let p0 = poly[edge_j];
            let p1 = poly[(edge_j + 1) % n];
            if let Some((u, t, pt)) = intersect_segments_2d(c0, c1, p0, p1) {
                hits.push((seg_i, u, edge_j, t, pt));
            }
        }
    }

    // Check if chord end lies on or very close to poly boundary
    let last_seg = chord.len() - 2;
    if let Some((d, e, t, q)) = closest_point_on_polygon_boundary(*chord.last().unwrap(), &poly)
        && d <= snap_tol
    {
        hits.push((last_seg, 1.0, e, t, q));
    }

    if hits.len() < 2 {
        return vec![poly];
    }

    // Sort monotonically along chord parameter `(seg_idx + u)` and deduplicate coincident hits
    hits.sort_by(|a, b| (a.0 as f64 + a.1).total_cmp(&(b.0 as f64 + b.1)));
    let mut uniq_hits: Vec<(usize, f64, usize, f64, DVec2)> = Vec::new();
    for h in hits {
        if uniq_hits
            .last()
            .is_none_or(|prev| (prev.4 - h.4).length() > 1e-5)
        {
            uniq_hits.push(h);
        }
    }
    if uniq_hits.len() < 2 {
        return vec![poly];
    }

    // Find the first valid interior sub-chord between consecutive boundary hits and split recursively
    for w in uniq_hits.windows(2) {
        let (s0, u0, e_s, t_s, p_s) = w[0];
        let (s1, u1, e_e, t_e, p_e) = w[1];
        if (p_s - p_e).length() < 1e-5 {
            continue;
        }
        let mut sub = Vec::new();
        sub.push(p_s);
        let first_vert = if u0 >= 1.0 - 1e-9 { s0 + 2 } else { s0 + 1 };
        let last_vert = if u1 <= 1e-9 { s1 } else { s1 + 1 };
        for &v in chord
            .iter()
            .take(last_vert.min(chord.len()))
            .skip(first_vert)
        {
            if (v - *sub.last().unwrap()).length() > 1e-6 && (v - p_e).length() > 1e-6 {
                sub.push(v);
            }
        }
        sub.push(p_e);

        // Verify midpoint of `sub` is strictly inside `poly` (rejects boundary-grazing segments!)
        let mid_pt = if sub.len() == 2 {
            0.5 * (sub[0] + sub[1])
        } else {
            sub[sub.len() / 2]
        };
        let strictly_in = point_in_polygon_2d(mid_pt, &poly)
            && closest_point_on_polygon_boundary(mid_pt, &poly)
                .is_none_or(|(d, _, _, _)| d > 1e-4);
        if !strictly_in {
            continue;
        }

        // Construct the two complementary polygons across `sub`
        let mut poly_a = sub.clone();
        poly_a.extend(walk_polygon_perimeter_ccw(&poly, e_e, t_e, e_s, t_s));
        let poly_a = clean_ccw_polygon_2d(&poly_a);

        let mut poly_b: Vec<DVec2> = sub.iter().rev().copied().collect();
        poly_b.extend(walk_polygon_perimeter_ccw(&poly, e_s, t_s, e_e, t_e));
        let poly_b = clean_ccw_polygon_2d(&poly_b);

        if poly_a.len() >= 3
            && poly_b.len() >= 3
            && polygon_signed_area_2d(&poly_a) > 1e-7
            && polygon_signed_area_2d(&poly_b) > 1e-7
        {
            // Recursively apply remaining chord crossings (for non-convex polygons crossed twice)
            let mut res = Vec::new();
            res.extend(split_polygon_by_open_chord(&poly_a, chord));
            res.extend(split_polygon_by_open_chord(&poly_b, chord));
            return res;
        }
    }

    vec![poly]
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

/// Splits a face into candidate UV regions using ALL closed and open SSI curves, handling:
/// 1. Full periodic `u`-wrapping v-bands (cylinders, spheres, cones, tori)
/// 2. Seam-crossing closed & open curves unwrapped cleanly at periodic seams
/// 3. Interior endpoint chaining of open curves into closed loops or boundary-to-boundary chords
/// 4. Sequential open-chord polygon splitting on arbitrary convex/non-convex UV polygons
/// 5. Closed inner hole loops + island faces assigned to their enclosing regions
fn split_face_by_ssi_curves(
    surf: &SurfaceGeom,
    orig_outer: &[DVec2],
    orig_inners: &[Vec<DVec2>],
    ssi_pcurves: &[SsiPcurve],
) -> Vec<SplitCandidate> {
    if ssi_pcurves.is_empty() {
        return vec![SplitCandidate {
            outer_uv: orig_outer.to_vec(),
            inner_uvs: orig_inners.to_vec(),
        }];
    }

    let (u0, u1) = surf.domain_u();
    let (v0, v1) = surf.domain_v();
    let u_span = (u1 - u0).abs();
    let v_span = (v1 - v0).abs();
    let periodic_u = surf.is_periodic_u();
    let periodic_v = surf.is_periodic_v();

    let orig_u_lo = orig_outer.iter().map(|p| p.x).fold(f64::INFINITY, f64::min);
    let orig_u_hi = orig_outer.iter().map(|p| p.x).fold(f64::NEG_INFINITY, f64::max);
    let covers_full_u = periodic_u && (orig_u_hi - orig_u_lo) >= 0.98 * u_span;

    let mut band_curves: Vec<Vec<DVec2>> = Vec::new();
    let mut closed_loops: Vec<Vec<DVec2>> = Vec::new();
    let mut open_pieces: Vec<Vec<DVec2>> = Vec::new();

    for curve in ssi_pcurves {
        if curve.pts.len() < 2 {
            continue;
        }
        if curve.is_closed && curve.pts.len() >= 3 {
            if covers_full_u && is_periodic_u_wrap(&curve.pts, u_span) {
                let norm = normalize_u_band_curve(&curve.pts, u0, u1);
                if norm.len() >= 2 {
                    band_curves.push(norm);
                }
            } else if has_periodic_seam_jump(&curve.pts, true, u_span, periodic_u, v_span, periodic_v)
            {
                // Closed loop crossing periodic seam back-and-forth (e.g. hole centered at u=0)
                let split =
                    split_curve_at_periodic_seams(&curve.pts, true, (u0, u1), periodic_u, (v0, v1), periodic_v);
                open_pieces.extend(split);
            } else {
                let cleaned = clean_ccw_polygon_2d(&curve.pts);
                if cleaned.len() >= 3 && polygon_signed_area_2d(&cleaned) > 1e-8 {
                    closed_loops.push(cleaned);
                }
            }
        } else {
            let split = if has_periodic_seam_jump(
                &curve.pts,
                false,
                u_span,
                periodic_u,
                v_span,
                periodic_v,
            ) {
                split_curve_at_periodic_seams(
                    &curve.pts,
                    false,
                    (u0, u1),
                    periodic_u,
                    (v0, v1),
                    periodic_v,
                )
            } else {
                vec![curve.pts.clone()]
            };
            open_pieces.extend(split);
        }
    }

    // Chain interior-ending open pieces into closed loops and boundary-to-boundary open chords
    let clean_outer = clean_ccw_polygon_2d(orig_outer);
    let (chained_closed, open_chords) = if !open_pieces.is_empty() {
        chain_open_pcurves(open_pieces, &clean_outer, 3e-2, 0.14)
    } else {
        (Vec::new(), Vec::new())
    };
    closed_loops.extend(chained_closed);

    // Step 1: Initial outer regions (either periodic v-bands or original outer polygon)
    let mut regions: Vec<Vec<DVec2>> = Vec::new();
    if !band_curves.is_empty() {
        let v_lo = orig_outer.iter().map(|p| p.y).fold(f64::INFINITY, f64::min);
        let v_hi = orig_outer
            .iter()
            .map(|p| p.y)
            .fold(f64::NEG_INFINITY, f64::max);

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
            for w in chains.windows(2) {
                let lower = &w[0];
                let upper = &w[1];
                let mut poly = Vec::with_capacity(lower.len() + upper.len());
                poly.extend_from_slice(lower);
                for &pt in upper.iter().rev() {
                    poly.push(pt);
                }
                regions.push(clean_ccw_polygon_2d(&poly));
            }
        }
    }
    if regions.is_empty() {
        regions.push(clean_outer);
    }

    // Step 2: Sequentially split regions along every open boundary-to-boundary chord
    for chord in &open_chords {
        let mut next_regions = Vec::with_capacity(regions.len() + 1);
        for reg in regions {
            next_regions.extend(split_polygon_by_open_chord(&reg, chord));
        }
        regions = next_regions;
    }

    // Step 3: Build exact nesting hierarchy among regions, original holes, and closed SSI loops
    // so concentric/nested loops (e.g. a Torus cutting an annular ring onto a Plane!) emit every
    // annular band with its exact immediate inner holes — while NEVER re-filling pre-existing
    // `orig_inners` holes as solid islands!
    let mut all_closed: Vec<(Vec<DVec2>, f64, DVec2, bool)> = Vec::new();
    for cl in closed_loops {
        let clean = clean_ccw_polygon_2d(&cl);
        let area = polygon_signed_area_2d(&clean);
        if clean.len() >= 3
            && area > 1e-8
            && let Some(sp) = sample_interior_uv(&clean, &[])
        {
            all_closed.push((clean, area, sp, false));
        }
    }
    for hole in orig_inners {
        let clean = clean_ccw_polygon_2d(hole);
        let area = polygon_signed_area_2d(&clean);
        if clean.len() >= 3
            && area > 1e-8
            && let Some(sp) = sample_interior_uv(&clean, &[])
        {
            all_closed.push((clean, area, sp, true));
        }
    }
    // Sort largest area first so parent loops always precede nested child loops
    all_closed.sort_by(|a, b| b.1.total_cmp(&a.1));

    // For each closed loop `i`, find its smallest enclosing closed loop `parent_cl[i]`
    let m_cl = all_closed.len();
    let mut parent_cl: Vec<Option<usize>> = vec![None; m_cl];
    for i in 0..m_cl {
        let sp = all_closed[i].2;
        for p in (0..i).rev() {
            if point_in_polygon_2d(sp, &all_closed[p].0) {
                parent_cl[i] = Some(p);
                break;
            }
        }
    }

    let mut out = Vec::with_capacity(regions.len() + m_cl);
    for reg in regions {
        let mut reg_inners = Vec::new();
        for i in 0..m_cl {
            if parent_cl[i].is_none() && point_in_polygon_2d(all_closed[i].2, &reg) {
                reg_inners.push(all_closed[i].0.clone());
            }
        }
        out.push(SplitCandidate {
            outer_uv: reg,
            inner_uvs: reg_inners,
        });
    }

    for i in 0..m_cl {
        // Pre-existing holes (`is_orig_hole == true`) represent empty void — never emit as solid islands!
        if all_closed[i].3 {
            continue;
        }
        let mut children = Vec::new();
        for j in (i + 1)..m_cl {
            if parent_cl[j] == Some(i) {
                children.push(all_closed[j].0.clone());
            }
        }
        out.push(SplitCandidate {
            outer_uv: all_closed[i].0.clone(),
            inner_uvs: children,
        });
    }

    out
}

/// Classifies a candidate face point `(pt, outward_normal)` against `other_oracle`, handling both
/// strict interior/exterior membership AND exact flush coplanar tie-breaking!
fn keep_face_candidate(
    pt: DVec3,
    outward_normal: DVec3,
    other_oracle: &SolidOracle,
    op: BooleanOp,
    from_solid_a: bool,
) -> bool {
    let strictly_inside = other_oracle.contains(pt, 1e-5);
    let inside_with_bnd = other_oracle.contains(pt, -1e-4);

    if !strictly_inside && inside_with_bnd {
        // Point lies on a flush coplanar/tangent boundary of the opposite solid
        let same_side = other_oracle.contains(pt - outward_normal * 5e-4, 1e-6);
        let opp_side = other_oracle.contains(pt + outward_normal * 5e-4, 1e-6);
        if same_side && !opp_side {
            // Coplanar same-sense (both solids on the -normal side)
            return match op {
                BooleanOp::Union | BooleanOp::Intersection => from_solid_a,
                BooleanOp::Difference => false,
            };
        }
        if opp_side && !same_side {
            // Coplanar opposite-sense (solids meet externally along this face)
            return match op {
                BooleanOp::Difference => from_solid_a,
                BooleanOp::Union | BooleanOp::Intersection => false,
            };
        }
    }

    if from_solid_a {
        let keep_a_inside = matches!(op, BooleanOp::Intersection);
        strictly_inside == keep_a_inside
    } else {
        let keep_b_inside = matches!(op, BooleanOp::Difference | BooleanOp::Intersection);
        strictly_inside == keep_b_inside
    }
}

/// Performs a **curved-surface B-Rep Boolean operation** (`Union`, `Difference`, `Intersection`)
/// between two `TrimmedSolid`s powered by `kernel-ssi` (supporting closed loops, open
/// boundary-to-boundary curves, periodic seam wrapping, partner-face trim clipping, and coplanar
/// tie-breaking), exact 2D CDT classification, and `ProvenanceDag` TNP lineage tracking.
pub fn curved_boolean_op(
    tbrep: &mut TrimmedBRep,
    solid_a: &TrimmedSolid,
    solid_b: &TrimmedSolid,
    op: BooleanOp,
    ssi_cfg: SsiConfig,
    feature: FeatureId,
) -> TrimmedSolid {
    let mut pcurves_a: Vec<Vec<SsiPcurve>> = vec![Vec::new(); solid_a.faces.len()];
    let mut pcurves_b: Vec<Vec<SsiPcurve>> = vec![Vec::new(); solid_b.faces.len()];

    // Pre-fetch trimmed UV loops for partner-face trim clipping
    let loops_a: Vec<(Vec<DVec2>, Vec<Vec<DVec2>>)> = solid_a
        .faces
        .iter()
        .map(|&fid| {
            if let Some(f) = tbrep.faces.get(fid) {
                let outer = tbrep.loop_uv_polygon(f.outer_loop);
                let inners = f
                    .inner_loops
                    .iter()
                    .map(|&lid| tbrep.loop_uv_polygon(lid))
                    .collect();
                (outer, inners)
            } else {
                (Vec::new(), Vec::new())
            }
        })
        .collect();
    let loops_b: Vec<(Vec<DVec2>, Vec<Vec<DVec2>>)> = solid_b
        .faces
        .iter()
        .map(|&fid| {
            if let Some(f) = tbrep.faces.get(fid) {
                let outer = tbrep.loop_uv_polygon(f.outer_loop);
                let inners = f
                    .inner_loops
                    .iter()
                    .map(|&lid| tbrep.loop_uv_polygon(lid))
                    .collect();
                (outer, inners)
            } else {
                (Vec::new(), Vec::new())
            }
        })
        .collect();

    // 1. BVH dual-tree broadphase culling + pairwise exact SSI only on overlapping face pairs
    let boxes_a: Vec<(usize, IntervalBox3)> = solid_a
        .faces
        .iter()
        .enumerate()
        .filter_map(|(ia, &fid)| {
            tbrep
                .faces
                .get(fid)
                .map(|f| (ia, f.surface.bounding_box().inflate(1e-4)))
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
                .map(|f| (ib, f.surface.bounding_box().inflate(1e-4)))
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
        let (outer_a, inners_a) = &loops_a[ia];
        let (outer_b, inners_b) = &loops_b[ib];
        for curve in &ssi.curves {
            if curve.points.len() < 2 {
                continue;
            }
            let (clipped_a, clipped_b) = clip_ssi_curve_to_face_pair(
                curve, &surf_a, outer_a, inners_a, &surf_b, outer_b, inners_b,
            );
            pcurves_a[ia].extend(clipped_a);
            pcurves_b[ib].extend(clipped_b);
        }
    }

    let mut result_faces = Vec::new();
    let flip_b = matches!(op, BooleanOp::Difference);

    // 2. Split & classify Solid A faces against Solid B
    for (ia, &fa_id) in solid_a.faces.iter().enumerate() {
        let Some(fa) = tbrep.faces.get(fa_id).cloned() else {
            continue;
        };
        let (orig_outer, orig_inners) = &loops_a[ia];
        let candidates =
            split_face_by_ssi_curves(&fa.surface, orig_outer, orig_inners, &pcurves_a[ia]);
        let was_split = candidates.len() > 1;
        let n_sign = if fa.orientation { 1.0 } else { -1.0 };
        for cand in candidates {
            let Some(sample_uv) = sample_interior_uv(&cand.outer_uv, &cand.inner_uvs) else {
                continue;
            };
            let ev = fa.surface.eval(sample_uv.x, sample_uv.y);
            let outward_n = ev.normal().unwrap_or(DVec3::Z) * n_sign;
            if keep_face_candidate(ev.point, outward_n, &solid_b.oracle, op, true) {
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
        let (orig_outer, orig_inners) = &loops_b[ib];
        let candidates =
            split_face_by_ssi_curves(&fb.surface, orig_outer, orig_inners, &pcurves_b[ib]);
        let was_split = candidates.len() > 1;
        let n_sign = if fb.orientation { 1.0 } else { -1.0 };
        for cand in candidates {
            let Some(sample_uv) = sample_interior_uv(&cand.outer_uv, &cand.inner_uvs) else {
                continue;
            };
            let ev = fb.surface.eval(sample_uv.x, sample_uv.y);
            let outward_n = ev.normal().unwrap_or(DVec3::Z) * n_sign;
            if keep_face_candidate(ev.point, outward_n, &solid_a.oracle, op, false) {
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

/// Computes the total surface area of a tessellated `TrimmedFaceMesh`.
pub fn mesh_surface_area(mesh: &TrimmedFaceMesh) -> f64 {
    mesh.triangles
        .iter()
        .map(|&[a, b, c]| {
            let pa = mesh.positions[a as usize];
            let pb = mesh.positions[b as usize];
            let pc = mesh.positions[c as usize];
            0.5 * (pb - pa).cross(pc - pa).length()
        })
        .sum()
}

/// Computes the volume-weighted 3D centroid of a closed tessellated `TrimmedFaceMesh`.
pub fn mesh_centroid(mesh: &TrimmedFaceMesh) -> DVec3 {
    let mut vol6 = 0.0_f64;
    let mut sum = DVec3::ZERO;
    for &[a, b, c] in &mesh.triangles {
        let pa = mesh.positions[a as usize];
        let pb = mesh.positions[b as usize];
        let pc = mesh.positions[c as usize];
        let v6 = pa.dot(pb.cross(pc));
        vol6 += v6;
        sum += (pa + pb + pc) * (v6 * 0.25);
    }
    if vol6.abs() > 1e-14 {
        sum / vol6
    } else if !mesh.positions.is_empty() {
        mesh.positions.iter().copied().fold(DVec3::ZERO, |a, b| a + b) / (mesh.positions.len() as f64)
    } else {
        DVec3::ZERO
    }
}

/// Stitches twin co-edges and computes a comprehensive topological & mass-property report
/// (`TrimmedSolidReport`) for a hybrid `TrimmedSolid`.
pub fn validate_trimmed_solid(
    tbrep: &mut TrimmedBRep,
    solid: &TrimmedSolid,
    nu_steps: usize,
    nv_steps: usize,
    stitch_tol: f64,
) -> TrimmedSolidReport {
    let (coedge_count, stitched_coedges, _matched_gap) =
        tbrep.stitch_twins(&solid.faces, stitch_tol);
    let max_seam_gap = tbrep.max_boundary_seam_gap(&solid.faces);
    let mesh = tessellate_trimmed_solid(tbrep, solid, nu_steps, nv_steps);
    let signed_volume = mesh_signed_volume(&mesh);
    let surface_area = mesh_surface_area(&mesh);
    let centroid = mesh_centroid(&mesh);
    let bounding_box = if mesh.positions.is_empty() {
        IntervalBox3::from_points(&[DVec3::ZERO])
    } else {
        IntervalBox3::from_points(&mesh.positions)
    };
    let is_watertight = !solid.faces.is_empty()
        && signed_volume > 0.0
        && max_seam_gap <= stitch_tol;
    TrimmedSolidReport {
        face_count: solid.faces.len(),
        coedge_count,
        stitched_coedges,
        unmatched_coedges: coedge_count.saturating_sub(stitched_coedges),
        max_seam_gap,
        signed_volume,
        surface_area,
        centroid,
        bounding_box,
        is_watertight,
    }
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

    #[test]
    fn curved_boolean_open_ssi_partial_side_notches_including_periodic_seam_wrap() {
        let mut tbrep = TrimmedBRep::new();
        let bx = create_trimmed_box(
            &mut tbrep,
            DVec3::new(-2.0, -2.0, 0.0),
            DVec3::new(2.0, 2.0, 2.0),
            FeatureId(30),
        );
        // Cylinder centered RIGHT ON the +X face -> open semicircular notch!
        let r1 = 0.9;
        let cyl_pos = create_trimmed_cylinder(
            &mut tbrep,
            DVec3::new(2.0, 0.0, -1.0),
            r1,
            4.0,
            FeatureId(31),
        );
        let step1 = curved_boolean_op(
            &mut tbrep,
            &bx,
            &cyl_pos,
            BooleanOp::Difference,
            SsiConfig::default(),
            FeatureId(32),
        );
        let rep1 = validate_trimmed_solid(&mut tbrep, &step1, 16, 16, 0.05);
        let exact1 = 4.0 * 4.0 * 2.0 - 0.5 * PI * r1 * r1 * 2.0;
        assert!(
            (rep1.signed_volume - exact1).abs() / exact1 < 0.02,
            "Open-SSI +X notch volume mismatch: got {:.6}, exact {exact1:.6} (faces={})",
            rep1.signed_volume,
            rep1.face_count
        );

        // Chained second open-SSI notch on the -X face (CROSSING cylinder's u = 0 / 2π seam!)
        let r2 = 0.8;
        let cyl_neg = create_trimmed_cylinder(
            &mut tbrep,
            DVec3::new(-2.0, 0.0, -1.0),
            r2,
            4.0,
            FeatureId(33),
        );
        let step2 = curved_boolean_op(
            &mut tbrep,
            &step1,
            &cyl_neg,
            BooleanOp::Difference,
            SsiConfig::default(),
            FeatureId(34),
        );
        let rep2 = validate_trimmed_solid(&mut tbrep, &step2, 16, 16, 0.05);
        let exact2 = exact1 - 0.5 * PI * r2 * r2 * 2.0;
        assert!(
            (rep2.signed_volume - exact2).abs() / exact2 < 0.025,
            "Chained -X seam-crossing notch volume mismatch: got {:.6}, exact {exact2:.6} (faces={})",
            rep2.signed_volume,
            rep2.face_count
        );
    }

    #[test]
    fn curved_boolean_box_minus_cone_exact_frustum_volume() {
        let mut tbrep = TrimmedBRep::new();
        let bx = create_trimmed_box(
            &mut tbrep,
            DVec3::new(-2.0, -2.0, 0.0),
            DVec3::new(2.0, 2.0, 2.0),
            FeatureId(40),
        );
        let half_ang = 0.35;
        let cone = create_trimmed_cone(
            &mut tbrep,
            DVec3::new(0.0, 0.0, -1.0),
            half_ang,
            4.0,
            FeatureId(41),
        );
        let res = curved_boolean_op(
            &mut tbrep,
            &bx,
            &cone,
            BooleanOp::Difference,
            SsiConfig::default(),
            FeatureId(42),
        );
        let rep = validate_trimmed_solid(&mut tbrep, &res, 20, 20, 0.05);
        let r_bot = 1.0 * half_ang.tan();
        let r_top = 3.0 * half_ang.tan();
        let frustum_vol = (PI * 2.0 / 3.0) * (r_bot * r_bot + r_bot * r_top + r_top * r_top);
        let exact = 4.0 * 4.0 * 2.0 - frustum_vol;
        assert!(
            (rep.signed_volume - exact).abs() / exact < 0.02,
            "Box\\Cone volume mismatch: got {:.6}, exact {exact:.6} (faces={})",
            rep.signed_volume,
            rep.face_count
        );
    }

    #[test]
    fn curved_boolean_torus_sliced_in_half_produces_annular_ring_and_exact_volume() {
        let mut tbrep = TrimmedBRep::new();
        let big_r = 2.0;
        let small_r = 0.6;
        let torus = create_trimmed_torus(&mut tbrep, DVec3::ZERO, big_r, small_r, FeatureId(50));
        let rep_full = validate_trimmed_solid(&mut tbrep, &torus, 36, 28, 0.05);
        let exact_full = 2.0 * PI * PI * big_r * small_r * small_r;
        assert!(
            (rep_full.signed_volume - exact_full).abs() / exact_full < 0.02,
            "Full torus volume mismatch: got {:.6}, exact {exact_full:.6}",
            rep_full.signed_volume
        );

        let cutter = create_trimmed_box(
            &mut tbrep,
            DVec3::new(-4.0, -4.0, 0.0),
            DVec3::new(4.0, 4.0, 2.0),
            FeatureId(51),
        );
        let half_torus = curved_boolean_op(
            &mut tbrep,
            &torus,
            &cutter,
            BooleanOp::Difference,
            SsiConfig::default(),
            FeatureId(52),
        );
        let rep_half = validate_trimmed_solid(&mut tbrep, &half_torus, 36, 28, 0.05);
        let exact_half = 0.5 * exact_full;
        assert!(
            (rep_half.signed_volume - exact_half).abs() / exact_half < 0.025,
            "Half-torus volume mismatch: got {:.6}, exact {exact_half:.6} (faces={})",
            rep_half.signed_volume,
            rep_half.face_count
        );
    }

    #[test]
    fn curved_boolean_arbitrary_brep_l_bracket_minus_analytic_cylinder() {
        // Construct a non-convex L-bracket via planar BRep Boolean
        let mut brep = BRep::new();
        let arm_a = brep.create_box(DVec3::new(0.0, 0.0, 0.0), DVec3::new(4.0, 2.0, 2.0), FeatureId(60));
        let arm_b = brep.create_box(DVec3::new(0.0, 0.0, 0.0), DVec3::new(2.0, 4.0, 2.0), FeatureId(61));
        let l_solid = crate::boolean::boolean_op(&mut brep, arm_a, arm_b, BooleanOp::Union, FeatureId(62))
            .expect("L-bracket union succeeds");
        let l_vol = brep.solid_volume(l_solid);
        assert!((l_vol - 24.0).abs() < 1e-6);

        // Bridge arbitrary non-convex BRep solid into TrimmedBRep with Polyhedron oracle
        let mut tbrep = TrimmedBRep::new();
        let l_trimmed = brep_solid_to_trimmed_solid(&brep, l_solid, &mut tbrep, FeatureId(63))
            .expect("bridge L-bracket to TrimmedSolid");
        // Drill an exact analytic cylinder through the L-bracket arm at (1.0, 3.0)
        let r = 0.55;
        let drill = create_trimmed_cylinder(
            &mut tbrep,
            DVec3::new(1.0, 3.0, -1.0),
            r,
            4.0,
            FeatureId(64),
        );
        let drilled = curved_boolean_op(
            &mut tbrep,
            &l_trimmed,
            &drill,
            BooleanOp::Difference,
            SsiConfig::default(),
            FeatureId(65),
        );
        let rep = validate_trimmed_solid(&mut tbrep, &drilled, 16, 16, 0.05);
        let exact = 24.0 - PI * r * r * 2.0;
        assert!(
            (rep.signed_volume - exact).abs() / exact < 0.02,
            "L-bracket\\Cyl volume mismatch: got {:.6}, exact {exact:.6} (faces={})",
            rep.signed_volume,
            rep.face_count
        );
    }

    #[test]
    fn curved_boolean_flush_blind_cylindrical_pocket_exact_volume() {
        let mut tbrep = TrimmedBRep::new();
        let bx = create_trimmed_box(
            &mut tbrep,
            DVec3::new(-2.0, -2.0, 0.0),
            DVec3::new(2.0, 2.0, 2.0),
            FeatureId(70),
        );
        // Blind pocket from z = 0.5 up to FLUSH z = 2.0
        let r = 0.9;
        let depth = 1.5;
        let pocket_tool = create_trimmed_cylinder(
            &mut tbrep,
            DVec3::new(0.0, 0.0, 0.5),
            r,
            depth,
            FeatureId(71),
        );
        let pocketed = curved_boolean_op(
            &mut tbrep,
            &bx,
            &pocket_tool,
            BooleanOp::Difference,
            SsiConfig::default(),
            FeatureId(72),
        );
        let rep = validate_trimmed_solid(&mut tbrep, &pocketed, 16, 16, 0.05);
        let exact = 4.0 * 4.0 * 2.0 - PI * r * r * depth;
        assert!(
            (rep.signed_volume - exact).abs() / exact < 0.02,
            "Blind pocket volume mismatch: got {:.6}, exact {exact:.6} (faces={})",
            rep.signed_volume,
            rep.face_count
        );
        assert_eq!(rep.face_count, 8, "Blind pocket should have exactly 8 faces");
    }
}
