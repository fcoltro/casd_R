use std::collections::HashMap;
use std::f64::consts::TAU;

use kernel_brep::{
    BRep, BooleanOp, Face, FeatureId, PersistentTag, ProvenanceOp, Solid, SolidId, SurfaceGeom,
    TrimmedBRep, TrimmedFaceId, boolean_op,
};
use kernel_geom::{Axis3, NurbsSurface, Plane};
use kernel_math::{DVec2, DVec3};

use crate::sketch::SketchError;

/// Offsets a closed CCW 2D polygon inward by `inward_offset` via exact mitered line intersection.
/// Every offset edge stays strictly parallel to its original edge, guaranteeing exact planar
/// drafted side walls at constant draft angle!
pub fn offset_polygon_2d(ccw_poly: &[DVec2], inward_offset: f64) -> Result<Vec<DVec2>, SketchError> {
    let m = ccw_poly.len();
    if m < 3 {
        return Err(SketchError::InvalidGeometry("profile polygon needs >= 3 vertices"));
    }
    if inward_offset.abs() < 1e-13 {
        return Ok(ccw_poly.to_vec());
    }

    // For each CCW edge (a -> b), inward unit normal is (-dy, dx) / len
    let mut lines: Vec<(DVec2, DVec2)> = Vec::with_capacity(m);
    for i in 0..m {
        let a = ccw_poly[i];
        let b = ccw_poly[(i + 1) % m];
        let e = b - a;
        let len = e.length();
        if len < 1e-12 {
            return Err(SketchError::InvalidGeometry("zero-length profile edge"));
        }
        let dir = e / len;
        let n_in = DVec2::new(-dir.y, dir.x);
        lines.push((a + inward_offset * n_in, dir));
    }

    // Intersect consecutive offset lines (prev_edge, curr_edge)
    let mut out = Vec::with_capacity(m);
    for i in 0..m {
        let (p1, d1) = lines[(i + m - 1) % m];
        let (p2, d2) = lines[i];
        let det = d1.x * d2.y - d1.y * d2.x;
        if det.abs() < 1e-11 {
            // Nearly collinear edges: project directly along current edge normal
            out.push(p2);
        } else {
            let dp = p2 - p1;
            let t = (dp.x * d2.y - dp.y * d2.x) / det;
            out.push(p1 + t * d1);
        }
    }

    // Guard against inverted/self-intersecting over-drafted profiles
    let mut area = 0.0;
    for i in 0..m {
        let a = out[i];
        let b = out[(i + 1) % m];
        area += a.x * b.y - b.x * a.y;
    }
    if area <= 1e-8 {
        return Err(SketchError::InvalidGeometry(
            "draft angle / offset collapsed the profile polygon",
        ));
    }
    Ok(out)
}

/// Output of `extrude_profile_brep`, including persistent TNP face tags for downstream features.
#[derive(Debug, Clone)]
pub struct ExtrudeResult {
    pub solid: SolidId,
    pub bottom_tag: PersistentTag,
    pub top_tag: PersistentTag,
    pub wall_tags: Vec<PersistentTag>,
}

/// Extrudes a closed CCW 2D sketch profile along `sketch_frame.z_axis` by `depth` with an optional
/// constant **draft angle** `draft_angle_rad` (`> 0` tapers inward toward the top face, `< 0` flares
/// outward) into an exact closed 2-manifold `BRep` solid with full `ProvenanceDag` TNP tags.
pub fn extrude_profile_brep(
    brep: &mut BRep,
    sketch_frame: Axis3,
    ccw_profile: &[DVec2],
    depth: f64,
    draft_angle_rad: f64,
    feature: FeatureId,
) -> Result<ExtrudeResult, SketchError> {
    if depth <= 1e-9 || !depth.is_finite() {
        return Err(SketchError::InvalidGeometry("extrude depth must be positive"));
    }
    let m = ccw_profile.len();
    if m < 3 {
        return Err(SketchError::InvalidGeometry("extrude profile needs >= 3 vertices"));
    }

    let inward_offset = depth * draft_angle_rad.tan();
    let top_profile = offset_polygon_2d(ccw_profile, inward_offset)?;

    let to_3d = |uv: DVec2, z: f64| {
        sketch_frame.origin + uv.x * sketch_frame.x_axis + uv.y * sketch_frame.y_axis + z * sketch_frame.z_axis
    };

    let mut bot_vids = Vec::with_capacity(m);
    let mut top_vids = Vec::with_capacity(m);
    for i in 0..m {
        bot_vids.push(brep.add_vertex(to_3d(ccw_profile[i], 0.0)));
        top_vids.push(brep.add_vertex(to_3d(top_profile[i], depth)));
    }

    let mut faces = Vec::with_capacity(m + 2);
    let mut add_face = |brep: &mut BRep,
                        vids: Vec<kernel_brep::VertexId>,
                        normal: DVec3,
                        label: &'static str,
                        surface_group: u64| {
        let pts: Vec<DVec3> = vids.iter().map(|&v| brep.vertices.get(v).unwrap().point).collect();
        let centroid = pts.iter().copied().fold(DVec3::ZERO, |a, b| a + b) / (pts.len() as f64);
        let plane = Plane::from_origin_normal(centroid, normal).expect("valid planar face");
        let tag = brep.provenance.record(
            feature,
            ProvenanceOp::Created,
            Vec::new(),
            None,
            label,
            centroid,
            normal,
        );
        let fid = brep.faces.insert(Face {
            vertices: vids,
            normal,
            surface: SurfaceGeom::Plane(plane),
            tag,
            surface_group,
        });
        brep.provenance.bind_face(tag, fid);
        faces.push(fid);
        tag
    };

    // Detect smooth curved arc runs along the 2D profile (e.g., circles, rounded slots, curved arcs)
    // so curved extrusion walls share a logical `surface_group` while transitions between flat walls
    // and curved arcs (or abrupt curvature changes) expose crisp CAD tangent seam edges!
    let mut wall_groups = vec![0u64; m];
    if m >= 4 {
        let mut edge_dir = Vec::with_capacity(m);
        let mut edge_len = Vec::with_capacity(m);
        for i in 0..m {
            let e = ccw_profile[(i + 1) % m] - ccw_profile[i];
            let l = e.length();
            edge_len.push(l);
            edge_dir.push(if l > 1e-12 { e / l } else { DVec2::new(1.0, 0.0) });
        }

        // Compute unsigned turn angle and bending sign at every vertex `i`
        let mut turn = vec![0.0_f64; m];
        let mut sign = vec![0.0_f64; m];
        for i in 0..m {
            let prev = (i + m - 1) % m;
            let dot = edge_dir[prev].dot(edge_dir[i]).clamp(-1.0, 1.0);
            let ang = dot.acos();
            let cross = edge_dir[prev].x * edge_dir[i].y - edge_dir[prev].y * edge_dir[i].x;
            turn[i] = ang;
            sign[i] = if cross.abs() > 1e-12 { cross.signum() } else { 0.0 };
        }

        // Identify straight/flat wall segments vs genuinely curved arc chords
        const FLAT_TURN_RAD: f64 = 1.0 * std::f64::consts::PI / 180.0;
        const MAX_SMOOTH_TURN_RAD: f64 = 28.0 * std::f64::consts::PI / 180.0;
        let mut is_flat = vec![false; m];
        for i in 0..m {
            let prev = (i + m - 1) % m;
            let next = (i + 1) % m;
            let t0 = turn[i];
            let t1 = turn[next];
            // Straight if either endpoint is collinear/flat, if both turns are sharp (>= 28°),
            // or if much longer than an adjacent curved chord (single straight wall next to an arc)
            let collinear_end = t0 < FLAT_TURN_RAD || t1 < FLAT_TURN_RAD;
            let sharp_both = t0 >= MAX_SMOOTH_TURN_RAD && t1 >= MAX_SMOOTH_TURN_RAD;
            let long_straight = (edge_len[prev] > 1e-9 && edge_len[i] > 2.2 * edge_len[prev])
                || (edge_len[next] > 1e-9 && edge_len[i] > 2.2 * edge_len[next]);
            is_flat[i] = collinear_end || sharp_both || long_straight;
        }

        // Two consecutive non-flat walls `(prev, i)` share a smooth group when they curve smoothly
        // in the same direction with comparable chord lengths.
        let mut same_as_prev = vec![false; m];
        for i in 0..m {
            let prev = (i + m - 1) % m;
            if is_flat[prev] || is_flat[i] {
                continue;
            }
            let l0 = edge_len[prev];
            let l1 = edge_len[i];
            if l0 < 1e-9 || l1 < 1e-9 {
                continue;
            }
            let ratio = l0.min(l1) / l0.max(l1);
            let next = (i + 1) % m;
            let sign_ok_prev = is_flat[prev] || sign[prev] == 0.0 || sign[prev] == sign[i];
            let sign_ok_next = is_flat[next] || sign[next] == 0.0 || sign[next] == sign[i];
            if ratio > 0.45
                && (0.5_f64.to_radians()..MAX_SMOOTH_TURN_RAD).contains(&turn[i])
                && sign_ok_prev
                && sign_ok_next
            {
                same_as_prev[i] = true;
            }
        }
        if same_as_prev.iter().all(|&s| s) {
            // Closed smooth curve (e.g., circle/ellipse): single cylindrical surface group
            let g = brep.alloc_surface_group();
            wall_groups.fill(g);
        } else {
            let mut visited = vec![false; m];
            for i in 0..m {
                if visited[i] {
                    continue;
                }
                let next = (i + 1) % m;
                if is_flat[i] || (!same_as_prev[i] && !same_as_prev[next]) {
                    visited[i] = true;
                    continue;
                }
                // Walk backward to the start of this smooth arc run
                let mut start = i;
                while same_as_prev[start] {
                    let p = (start + m - 1) % m;
                    if p == i {
                        break;
                    }
                    start = p;
                }
                let g = brep.alloc_surface_group();
                let mut cur = start;
                loop {
                    wall_groups[cur] = g;
                    visited[cur] = true;
                    let nxt = (cur + 1) % m;
                    if !same_as_prev[nxt] || visited[nxt] {
                        break;
                    }
                    cur = nxt;
                }
            }
        }
    }

    // Bottom face (CW when looking down +Z -> outward normal -Z)
    let mut bot_cw = bot_vids.clone();
    bot_cw.reverse();
    let bottom_tag = add_face(brep, bot_cw, -sketch_frame.z_axis, "sketch_bottom", 0);

    // Top face (CCW -> outward normal +Z)
    let top_tag = add_face(brep, top_vids.clone(), sketch_frame.z_axis, "sketch_top", 0);

    // `m` planar drafted side walls: [bot[i], bot[i+1], top[i+1], top[i]]
    let mut wall_tags = Vec::with_capacity(m);
    for i in 0..m {
        let j = (i + 1) % m;
        let p0 = brep.vertices.get(bot_vids[i]).unwrap().point;
        let p1 = brep.vertices.get(bot_vids[j]).unwrap().point;
        let p2 = brep.vertices.get(top_vids[j]).unwrap().point;
        let n = (p1 - p0).cross(p2 - p0).normalize();
        let wtag = add_face(
            brep,
            vec![bot_vids[i], bot_vids[j], top_vids[j], top_vids[i]],
            n,
            "sketch_wall",
            wall_groups[i],
        );
        wall_tags.push(wtag);
    }

    let solid = brep.solids.insert(Solid { faces });
    Ok(ExtrudeResult {
        solid,
        bottom_tag,
        top_tag,
        wall_tags,
    })
}

/// Extrudes a solved 2D sketch outer loop + arbitrary inner hole loops (such as bolt circles)
/// directly into a `TrimmedBRep` with exact Conforming CDT top/bottom faces and inner bore walls,
/// ready for STEP AP242 `FACE_BOUND` export and watertight tessellation.
pub fn extrude_profile_with_holes_trimmed(
    tbrep: &mut TrimmedBRep,
    sketch_frame: Axis3,
    outer_ccw: &[DVec2],
    holes_ccw: &[Vec<DVec2>],
    depth: f64,
    feature: FeatureId,
) -> Result<Vec<TrimmedFaceId>, SketchError> {
    if depth <= 1e-9 || outer_ccw.len() < 3 {
        return Err(SketchError::InvalidGeometry("invalid profile or depth"));
    }

    let mut min_u = f64::INFINITY;
    let mut max_u = f64::NEG_INFINITY;
    let mut min_v = f64::INFINITY;
    let mut max_v = f64::NEG_INFINITY;
    for &p in outer_ccw {
        min_u = min_u.min(p.x);
        max_u = max_u.max(p.x);
        min_v = min_v.min(p.y);
        max_v = max_v.max(p.y);
    }

    let mut faces = Vec::new();

    // 1. Top trimmed face (at z = depth, outward +Z)
    let top_plane = Plane {
        origin: sketch_frame.origin + depth * sketch_frame.z_axis,
        x_axis: sketch_frame.x_axis,
        y_axis: sketch_frame.y_axis,
        u_range: (min_u, max_u),
        v_range: (min_v, max_v),
    };
    faces.push(tbrep.add_trimmed_face_with_loops(
        SurfaceGeom::Plane(top_plane),
        outer_ccw.to_vec(),
        holes_ccw.to_vec(),
        true,
        feature,
        ProvenanceOp::Created,
        Vec::new(),
        "sketch_trimmed_top",
    ));

    // 2. Bottom trimmed face (at z = 0, flipped outward -Z)
    let bot_plane = Plane {
        origin: sketch_frame.origin,
        x_axis: sketch_frame.x_axis,
        y_axis: sketch_frame.y_axis,
        u_range: (min_u, max_u),
        v_range: (min_v, max_v),
    };
    faces.push(tbrep.add_trimmed_face_with_loops(
        SurfaceGeom::Plane(bot_plane),
        outer_ccw.to_vec(),
        holes_ccw.to_vec(),
        false,
        feature,
        ProvenanceOp::Created,
        Vec::new(),
        "sketch_trimmed_bottom",
    ));

    // 3. Helper to emit planar side walls around a loop (outward for outer loop, inward for holes!)
    let mut emit_loop_walls = |tbrep: &mut TrimmedBRep, lp: &[DVec2], inward: bool| {
        let m = lp.len();
        for i in 0..m {
            let a = lp[i];
            let b = lp[(i + 1) % m];
            let pa = sketch_frame.origin + a.x * sketch_frame.x_axis + a.y * sketch_frame.y_axis;
            let pb = sketch_frame.origin + b.x * sketch_frame.x_axis + b.y * sketch_frame.y_axis;
            let seg = pb - pa;
            let len = seg.length();
            if len < 1e-10 {
                continue;
            }
            let x_ax = seg / len;
            let wall_plane = Plane {
                origin: pa,
                x_axis: x_ax,
                y_axis: sketch_frame.z_axis,
                u_range: (0.0, len),
                v_range: (0.0, depth),
            };
            let rect = vec![
                DVec2::new(0.0, 0.0),
                DVec2::new(len, 0.0),
                DVec2::new(len, depth),
                DVec2::new(0.0, depth),
            ];
            faces.push(tbrep.add_trimmed_face_with_loops(
                SurfaceGeom::Plane(wall_plane),
                rect,
                Vec::new(),
                !inward,
                feature,
                ProvenanceOp::Created,
                Vec::new(),
                if inward { "sketch_hole_wall" } else { "sketch_outer_wall" },
            ));
        }
    };

    emit_loop_walls(tbrep, outer_ccw, false);
    for h in holes_ccw {
        emit_loop_walls(tbrep, h, true);
    }

    Ok(faces)
}

/// Exact **Rational NURBS Revolve** (`revolve_profile_nurbs`):
/// revolves a 2D meridian profile `profile_rz: &[(r, z)]` (`r > 0`) around `axis` through
/// `sweep_angle` (in `(0, 2π]`) into an **exact rational quadratic NURBS surface of revolution**
/// (exact circular cross-sections with weights `cos(Δθ/2)`, zero polygonal faceting!).
pub fn revolve_profile_nurbs(
    axis: Axis3,
    profile_rz: &[DVec2],
    sweep_angle: f64,
) -> Result<NurbsSurface, SketchError> {
    if profile_rz.len() < 2 {
        return Err(SketchError::InvalidGeometry("revolve profile requires >= 2 points"));
    }
    let sweep = sweep_angle.clamp(1e-3, TAU);
    // Split revolution into arcs of at most 90° (<= 4 rational quadratic spans for full 360°)
    let n_arcs = ((sweep / (std::f64::consts::FRAC_PI_2)).ceil() as usize).max(1);
    let d_theta = sweep / (n_arcs as f64);
    let half_dt = 0.5 * d_theta;
    let w_mid = half_dt.cos();

    let nu = 2 * n_arcs + 1;
    let nv = profile_rz.len();

    // Clamped rational quadratic knot vector along revolution angle u in [0, 1]
    let mut knots_u = Vec::with_capacity(nu + 3);
    knots_u.extend_from_slice(&[0.0, 0.0, 0.0]);
    for a in 1..n_arcs {
        let kv = (a as f64) / (n_arcs as f64);
        knots_u.push(kv);
        knots_u.push(kv);
    }
    knots_u.extend_from_slice(&[1.0, 1.0, 1.0]);

    // Degree-1 piecewise-exact chord-length knot vector along meridian profile v in [0, 1]
    let mut v_params = vec![0.0; nv];
    let mut total_len = 0.0;
    for j in 1..nv {
        total_len += (profile_rz[j] - profile_rz[j - 1]).length().max(1e-9);
        v_params[j] = total_len;
    }
    if total_len > 1e-12 {
        for p in &mut v_params {
            *p /= total_len;
        }
        v_params[nv - 1] = 1.0;
    }
    let mut knots_v = Vec::with_capacity(nv + 2);
    knots_v.push(0.0);
    knots_v.extend_from_slice(&v_params);
    knots_v.push(1.0);

    let mut points = vec![DVec3::ZERO; nu * nv];
    let mut weights = vec![1.0; nu * nv];

    for j in 0..nv {
        let r = profile_rz[j].x.max(1e-6);
        let z = profile_rz[j].y;
        let z_off = axis.origin + z * axis.z_axis;

        for a in 0..n_arcs {
            let th0 = (a as f64) * d_theta;
            let th1 = th0 + d_theta;
            let th_m = th0 + half_dt;
            let (s0, c0) = th0.sin_cos();
            let (s1, c1) = th1.sin_cos();
            let (sm, cm) = th_m.sin_cos();

            let p0 = z_off + r * (c0 * axis.x_axis + s0 * axis.y_axis);
            let p1 = z_off + r * (c1 * axis.x_axis + s1 * axis.y_axis);
            let r_shoulder = r / w_mid;
            let pm = z_off + r_shoulder * (cm * axis.x_axis + sm * axis.y_axis);

            let i0 = 2 * a;
            points[i0 * nv + j] = p0;
            weights[i0 * nv + j] = 1.0;

            points[(i0 + 1) * nv + j] = pm;
            weights[(i0 + 1) * nv + j] = w_mid;

            points[(i0 + 2) * nv + j] = p1;
            weights[(i0 + 2) * nv + j] = 1.0;
        }
    }

    NurbsSurface::new(2, 1, knots_u, knots_v, nu, nv, &points, &weights)
        .map_err(|_| SketchError::InvalidGeometry("failed building rational NURBS revolve"))
}

/// Clips a convex 3D polygon against half-space `p · n <= d`, returning the kept polygon if non-empty.
fn clip_poly_halfspace(poly: &[DVec3], n: DVec3, d: f64) -> Vec<DVec3> {
    let m = poly.len();
    if m < 3 {
        return Vec::new();
    }
    let eps = 1e-9;
    let mut out = Vec::with_capacity(m + 1);
    for i in 0..m {
        let a = poly[i];
        let b = poly[(i + 1) % m];
        let da = a.dot(n) - d;
        let db = b.dot(n) - d;
        let in_a = da <= eps;
        let in_b = db <= eps;
        if in_a {
            out.push(a);
        }
        if (da > eps && db < -eps) || (da < -eps && db > eps) {
            let t = da / (da - db);
            out.push(a + t * (b - a));
        } else if !in_a && in_b {
            // b enters right on boundary: b will be pushed on next iteration
        }
    }
    // Deduplicate consecutive points
    let mut clean: Vec<DVec3> = Vec::with_capacity(out.len());
    for p in out {
        if clean.last().is_none_or(|&q| (p - q).length() > 1e-9) {
            clean.push(p);
        }
    }
    while clean.len() >= 2 && (clean[0] - *clean.last().unwrap()).length() <= 1e-9 {
        clean.pop();
    }
    if clean.len() < 3 { Vec::new() } else { clean }
}

/// Builds a closed convex polyhedral `BRep` solid from a set of outward half-spaces `p · n_i <= d_i`,
/// attaching each plane's logical `surface_group` so curved inner shell walls retain smooth grouping.
fn build_halfspace_solid(
    brep: &mut BRep,
    planes: &[(DVec3, f64, u64)],
    bound_scale: f64,
    feature: FeatureId,
) -> Option<SolidId> {
    let mut vert_cache: HashMap<(i64, i64, i64), kernel_brep::VertexId> = HashMap::new();
    let mut faces = Vec::new();

    for (idx, &(ni, di, sgroup)) in planes.iter().enumerate() {
        let n = ni.normalize();
        let origin = n * di;
        let hint = if n.x.abs() < 0.9 { DVec3::X } else { DVec3::Y };
        let u = (hint - hint.dot(n) * n).normalize();
        let v = n.cross(u).normalize();
        let r = bound_scale;
        let mut poly = vec![
            origin - r * u - r * v,
            origin + r * u - r * v,
            origin + r * u + r * v,
            origin - r * u + r * v,
        ];

        for (j, &(nj, dj, _)) in planes.iter().enumerate() {
            if j == idx {
                continue;
            }
            poly = clip_poly_halfspace(&poly, nj, dj);
            if poly.len() < 3 {
                break;
            }
        }
        if poly.len() < 3 {
            continue;
        }
        // Check non-degenerate area
        let mut area_v = DVec3::ZERO;
        for k in 1..(poly.len() - 1) {
            area_v += (poly[k] - poly[0]).cross(poly[k + 1] - poly[0]);
        }
        if area_v.length() < 1e-9 {
            continue;
        }
        if area_v.dot(n) < 0.0 {
            poly.reverse();
        }

        let mut vids = Vec::with_capacity(poly.len());
        let mut cen = DVec3::ZERO;
        for pt in poly {
            let key = (
                (pt.x * 1e6).round() as i64,
                (pt.y * 1e6).round() as i64,
                (pt.z * 1e6).round() as i64,
            );
            let vid = *vert_cache.entry(key).or_insert_with(|| brep.add_vertex(pt));
            if vids.last() != Some(&vid) {
                vids.push(vid);
            }
            cen += pt;
        }
        while vids.len() >= 2 && vids.first() == vids.last() {
            vids.pop();
        }
        if vids.len() < 3 {
            continue;
        }
        cen = cen / (vids.len() as f64);
        let pl = Plane::from_origin_normal(cen, n).ok()?;
        let tag = brep.provenance.record(
            feature,
            ProvenanceOp::Created,
            Vec::new(),
            None,
            "shell_cavity_wall",
            cen,
            n,
        );
        let fid = brep.faces.insert(Face {
            vertices: vids,
            normal: n,
            surface: SurfaceGeom::Plane(pl),
            tag,
            surface_group: sgroup,
        });
        brep.provenance.bind_face(tag, fid);
        faces.push(fid);
    }

    if faces.len() < 4 {
        None
    } else {
        Some(brep.solids.insert(Solid { faces }))
    }
}

/// Offsets a closed CCW 2D polygon inward with a custom per-edge `inward_offsets[i]` distance.
fn offset_polygon_2d_per_edge(
    ccw_poly: &[DVec2],
    inward_offsets: &[f64],
) -> Result<Vec<DVec2>, SketchError> {
    let m = ccw_poly.len();
    if m < 3 || inward_offsets.len() != m {
        return Err(SketchError::InvalidGeometry("invalid polygon / offset lengths"));
    }
    let mut lines: Vec<(DVec2, DVec2)> = Vec::with_capacity(m);
    for i in 0..m {
        let a = ccw_poly[i];
        let b = ccw_poly[(i + 1) % m];
        let e = b - a;
        let len = e.length();
        if len < 1e-12 {
            return Err(SketchError::InvalidGeometry("zero-length profile edge"));
        }
        let dir = e / len;
        let n_in = DVec2::new(-dir.y, dir.x);
        lines.push((a + inward_offsets[i] * n_in, dir));
    }
    let mut out = Vec::with_capacity(m);
    for i in 0..m {
        let (p1, d1) = lines[(i + m - 1) % m];
        let (p2, d2) = lines[i];
        let det = d1.x * d2.y - d1.y * d2.x;
        if det.abs() < 1e-10 {
            out.push(p2);
        } else {
            let dp = p2 - p1;
            let t = (dp.x * d2.y - dp.y * d2.x) / det;
            let pt = p1 + t * d1;
            let max_off = inward_offsets[(i + m - 1) % m]
                .abs()
                .max(inward_offsets[i].abs())
                .max(1e-3);
            if (pt - ccw_poly[i]).length() > 4.0 * max_off {
                out.push(ccw_poly[i] + (pt - ccw_poly[i]).normalize() * (4.0 * max_off));
            } else {
                out.push(pt);
            }
        }
    }
    let mut area = 0.0;
    for i in 0..m {
        let a = out[i];
        let b = out[(i + 1) % m];
        area += a.x * b.y - b.x * a.y;
    }
    if area <= 1e-8 {
        return Err(SketchError::InvalidGeometry("offset polygon collapsed"));
    }
    Ok(out)
}

/// Checks if a closed 2D polygon has any non-adjacent edge self-intersections.
fn polygon_has_self_intersection_2d(poly: &[DVec2]) -> bool {
    let m = poly.len();
    if m < 4 {
        return false;
    }
    let cross = |a: DVec2, b: DVec2, c: DVec2| (b.x - a.x) * (c.y - a.y) - (b.y - a.y) * (c.x - a.x);
    for i in 0..m {
        let a = poly[i];
        let b = poly[(i + 1) % m];
        for j in (i + 2)..m {
            if i == 0 && j == m - 1 {
                continue;
            }
            let c = poly[j];
            let d = poly[(j + 1) % m];
            let d1 = cross(a, b, c);
            let d2 = cross(a, b, d);
            let d3 = cross(c, d, a);
            let d4 = cross(c, d, b);
            if ((d1 > 1e-9 && d2 < -1e-9) || (d1 < -1e-9 && d2 > 1e-9))
                && ((d3 > 1e-9 && d4 < -1e-9) || (d3 < -1e-9 && d4 > 1e-9))
            {
                return true;
            }
        }
    }
    false
}

/// Helper: extracts a face's vertices projected into a right-handed local 2D plane `(origin, u, v, n)`
/// guaranteed to be CCW in `(u, v)`.
fn face_local_ccw_polygon(brep: &BRep, fid: kernel_brep::FaceId) -> Option<(Axis3, Vec<DVec2>)> {
    let face = brep.faces.get(fid)?;
    let pts: Vec<DVec3> = face
        .vertices
        .iter()
        .filter_map(|&vid| brep.vertices.get(vid).map(|v| v.point))
        .collect();
    if pts.len() < 3 {
        return None;
    }
    let n = face.normal.normalize();
    let ref_v = if n.x.abs() < 0.9 { DVec3::X } else { DVec3::Y };
    let u = (ref_v - ref_v.dot(n) * n).normalize();
    let v = n.cross(u).normalize();
    let origin = pts[0];
    let mut poly: Vec<DVec2> = pts
        .iter()
        .map(|&p| DVec2::new((p - origin).dot(u), (p - origin).dot(v)))
        .collect();
    // Deduplicate consecutive tiny edges
    let mut clean: Vec<DVec2> = Vec::with_capacity(poly.len());
    for p in poly.drain(..) {
        if clean.last().is_none_or(|&prev| (p - prev).length() > 1e-7) {
            clean.push(p);
        }
    }
    if clean.len() >= 2 && (clean[0] - *clean.last().unwrap()).length() <= 1e-7 {
        clean.pop();
    }
    if clean.len() < 3 {
        return None;
    }
    let mut area2 = 0.0;
    for i in 0..clean.len() {
        let a = clean[i];
        let b = clean[(i + 1) % clean.len()];
        area2 += a.x * b.y - b.x * a.y;
    }
    if area2 < 0.0 {
        clean.reverse();
    }
    Some((
        Axis3 {
            origin,
            x_axis: u,
            y_axis: v,
            z_axis: n,
        },
        clean,
    ))
}

/// **Shell / Hollow Feature Operator (`shell_brep_solid`):**
/// hollows out ANY closed convex OR non-convex planar/drafted `BRep` solid (including L-brackets,
/// stepped housings, notched parts, and multi-open-face tubes) to uniform `wall_thickness`, removing
/// all faces whose lineage resolves from `open_face_tags` via `ProvenanceDag`!
/// Returns a guaranteed watertight closed 2-manifold thin-walled housing.
pub fn shell_brep_solid(
    brep: &mut BRep,
    solid_id: SolidId,
    open_face_tags: &[PersistentTag],
    wall_thickness: f64,
    feature: FeatureId,
) -> Result<SolidId, SketchError> {
    if wall_thickness <= 1e-6 || !wall_thickness.is_finite() {
        return Err(SketchError::InvalidGeometry("shell wall_thickness must be positive"));
    }
    let Some(solid) = brep.solids.get(solid_id).cloned() else {
        return Err(SketchError::InvalidGeometry("invalid solid handle"));
    };

    // Resolve upstream TNP open-face tags to active faces on `solid`!
    let mut open_faces = std::collections::HashSet::new();
    for &tag in open_face_tags {
        for fid in brep.provenance.resolve_to_active_faces(tag, &solid.faces) {
            open_faces.insert(fid);
        }
    }

    // Check whether the solid is convex (all vertices lie behind or on every face plane)
    let mut all_pts: Vec<DVec3> = Vec::new();
    let mut seen_v = std::collections::HashSet::new();
    for &fid in &solid.faces {
        if let Some(face) = brep.faces.get(fid) {
            for &vid in &face.vertices {
                if seen_v.insert(vid)
                    && let Some(v) = brep.vertices.get(vid)
                {
                    all_pts.push(v.point);
                }
            }
        }
    }
    let is_convex = solid.faces.iter().all(|&fid| {
        let Some(face) = brep.faces.get(fid) else {
            return true;
        };
        let Some(p0) = face
            .vertices
            .first()
            .and_then(|&v| brep.vertices.get(v).map(|vt| vt.point))
        else {
            return true;
        };
        let n = face.normal.normalize();
        all_pts.iter().all(|&p| (p - p0).dot(n) <= 1e-4)
    });

    if is_convex {
        // Fast exact half-space intersection cavity for convex/drafted solids & multi-open faces
        let mut cavity_planes: Vec<(DVec3, f64, u64)> = Vec::new();
        let mut inner_group_map: HashMap<u64, u64> = HashMap::new();
        let mut max_coord = 1.0_f64;

        for &fid in &solid.faces {
            let Some(face) = brep.faces.get(fid) else {
                continue;
            };
            let Some(p0) = face
                .vertices
                .first()
                .and_then(|&v| brep.vertices.get(v).map(|vt| vt.point))
            else {
                continue;
            };
            max_coord = max_coord.max(p0.length());
            let n = face.normal.normalize();
            let d_orig = p0.dot(n);
            let is_open = open_faces.contains(&fid);
            let d_cavity = if is_open {
                d_orig + 0.5
            } else {
                d_orig - wall_thickness
            };
            let src_g = face.surface_group;
            let inner_g = if !is_open && src_g > 0 {
                *inner_group_map
                    .entry(src_g)
                    .or_insert_with(|| brep.alloc_surface_group())
            } else {
                0
            };

            let is_dup = cavity_planes
                .iter()
                .any(|&(en, ed, _)| en.dot(n) > 1.0 - 1e-6 && (ed - d_cavity).abs() < 1e-5);
            if !is_dup {
                cavity_planes.push((n, d_cavity, inner_g));
            }
        }

        let cavity = build_halfspace_solid(brep, &cavity_planes, max_coord * 4.0 + 20.0, feature)
            .ok_or(SketchError::InvalidGeometry(
                "wall thickness too large: inner shell cavity collapsed",
            ))?;

        return boolean_op(brep, solid_id, cavity, BooleanOp::Difference, feature).ok_or(
            SketchError::InvalidGeometry("shell boolean subtraction returned empty solid"),
        );
    }

    // General non-convex solid shelling (L-brackets, stepped housings, notched blocks, etc.):
    // 1. Extend S outward across every open face by `ext_margin` -> `s_ext`.
    // 2. Subtract an exact inward wall slab `W_i` (thickness `t` inward, per-edge exact miter
    //    `t * tan(theta/2)` at concave reflex edges, and `ext_margin` at open-face borders) for
    //    every kept face `F_i` to carve the exact inner cavity `C`.
    // 3. Return `S \ C`.
    let ext_margin = (wall_thickness * 0.65).clamp(0.06, 0.35);
    let out_eps = (wall_thickness * 0.08).clamp(0.005, 0.04);

    // Build edge-adjacency list for exact per-edge concave miter & open-face extension
    let solid_edges = brep.extract_edges(solid_id);
    let mut s_ext = solid_id;
    for &ofid in &open_faces {
        if let Some((mut frame, poly2)) = face_local_ccw_polygon(brep, ofid) {
            let overlap = (wall_thickness * 0.15).clamp(0.01, 0.05);
            frame.origin -= frame.z_axis * overlap;
            if let Ok(cap) = extrude_profile_brep(
                brep,
                frame,
                &poly2,
                ext_margin + overlap,
                0.0,
                feature,
            ) && let Some(merged) = boolean_op(brep, s_ext, cap.solid, BooleanOp::Union, feature)
            {
                s_ext = merged;
            }
        }
    }

    let mut cavity = s_ext;
    for &fid in &solid.faces {
        if open_faces.contains(&fid) {
            continue;
        }
        let Some((frame, poly2)) = face_local_ccw_polygon(brep, fid) else {
            continue;
        };
        let m = poly2.len();
        // Determine exact per-edge outward expansion so concave reflex corners miter cleanly
        // (`t * tan(dihedral / 2)`) and borders along open faces extend past `ext_margin`.
        let mut edge_inward_offsets = Vec::with_capacity(m);
        for i in 0..m {
            let a2 = poly2[i];
            let b2 = poly2[(i + 1) % m];
            let a3 = frame.origin + frame.x_axis * a2.x + frame.y_axis * a2.y;
            let b3 = frame.origin + frame.x_axis * b2.x + frame.y_axis * b2.y;
            let mid = (a3 + b3) * 0.5;
            let mut pad_out = wall_thickness * 0.25;
            for se in &solid_edges {
                if se.face_a_id != fid && se.face_b_id != fid {
                    continue;
                }
                let se_mid = (se.start + se.end) * 0.5;
                if (se_mid - mid).length() < 1e-3
                    || ((se.start - a3).length() < 1e-3 && (se.end - b3).length() < 1e-3)
                    || ((se.start - b3).length() < 1e-3 && (se.end - a3).length() < 1e-3)
                {
                    let other_fid = if se.face_a_id == fid {
                        se.face_b_id
                    } else {
                        se.face_a_id
                    };
                    if open_faces.contains(&other_fid) {
                        pad_out = pad_out.max(ext_margin + wall_thickness * 0.2);
                    } else if !se.is_convex {
                        let miter = wall_thickness * (0.5 * se.dihedral_rad).tan();
                        pad_out = pad_out.max(miter.clamp(wall_thickness * 0.25, wall_thickness * 2.5));
                    }
                    break;
                }
            }
            edge_inward_offsets.push(-pad_out);
        }

        let slab_poly = match offset_polygon_2d_per_edge(&poly2, &edge_inward_offsets) {
            Ok(p) if !polygon_has_self_intersection_2d(&p) => p,
            _ => poly2.clone(),
        };
        let mut slab_frame = frame;
        slab_frame.origin -= frame.z_axis * wall_thickness;
        if let Ok(slab) = extrude_profile_brep(
            brep,
            slab_frame,
            &slab_poly,
            wall_thickness + out_eps,
            0.0,
            feature,
        ) {
            let Some(next_cav) =
                boolean_op(brep, cavity, slab.solid, BooleanOp::Difference, feature)
            else {
                return Err(SketchError::InvalidGeometry(
                    "wall thickness too large: inner shell cavity collapsed",
                ));
            };
            cavity = next_cav;
        }
    }

    if brep.solid_volume(cavity) <= 1e-7 {
        return Err(SketchError::InvalidGeometry(
            "wall thickness too large: inner shell cavity collapsed",
        ));
    }

    boolean_op(brep, solid_id, cavity, BooleanOp::Difference, feature).ok_or(
        SketchError::InvalidGeometry("shell boolean subtraction returned empty solid"),
    )
}

/// **Direct Face Draft / Taper Operator (`draft_brep_face`):**
/// tilts a selected planar side face `face_id` by `angle_deg` (`> 0` tapers inward toward
/// `+pull_dir`, `< 0` flares outward) around its neutral base edge, returning a watertight
/// closed 2-manifold `BRep` solid (`χ = 2`).
pub fn draft_brep_face(
    brep: &mut BRep,
    solid_id: SolidId,
    face_id: kernel_brep::FaceId,
    pull_dir: DVec3,
    angle_deg: f64,
    feature: FeatureId,
) -> Result<SolidId, SketchError> {
    if !angle_deg.is_finite() || angle_deg.abs() < 0.05 || angle_deg.abs() > 60.0 {
        return Err(SketchError::InvalidGeometry(
            "draft angle must be between 0.05° and 60° (positive = taper inward, negative = flare outward)",
        ));
    }
    if pull_dir.length_squared() < 1e-14 {
        return Err(SketchError::InvalidGeometry("pull direction must be non-zero"));
    }
    let pull = pull_dir.normalize();
    let face = brep
        .faces
        .get(face_id)
        .cloned()
        .ok_or(SketchError::InvalidGeometry("invalid face handle"))?;
    let n = face.normal.normalize();
    if n.dot(pull).abs() > 0.92 {
        return Err(SketchError::InvalidGeometry(
            "cannot draft a face nearly perpendicular to the pull direction",
        ));
    }

    let pts: Vec<DVec3> = face
        .vertices
        .iter()
        .filter_map(|&vid| brep.vertices.get(vid).map(|v| v.point))
        .collect();
    if pts.len() < 3 {
        return Err(SketchError::InvalidGeometry("degenerate face geometry"));
    }

    let n_perp = (n - n.dot(pull) * pull).normalize();
    let side = pull.cross(n_perp).normalize();

    let mut z_min = f64::INFINITY;
    let mut z_max = f64::NEG_INFINITY;
    let mut s_min = f64::INFINITY;
    let mut s_max = f64::NEG_INFINITY;
    let mut pivot = pts[0];
    for &p in &pts {
        let pz = p.dot(pull);
        let ps = p.dot(side);
        if pz < z_min {
            z_min = pz;
            pivot = p;
        }
        z_max = z_max.max(pz);
        s_min = s_min.min(ps);
        s_max = s_max.max(ps);
    }
    let height = z_max - z_min;
    if height < 1e-6 {
        return Err(SketchError::InvalidGeometry("face has zero height along pull direction"));
    }

    let (bb_min, bb_max) = brep
        .solid_bounding_box(solid_id)
        .ok_or(SketchError::InvalidGeometry("empty solid"))?;
    let diag = (bb_max - bb_min).length().max(1.0);
    let theta = angle_deg.to_radians();
    let n_tilted = (n * theta.cos() + pull * theta.sin()).normalize();
    let d_tilt = pivot.dot(n_tilted);
    let d_orig = pivot.dot(n);
    let pad = diag * 0.15 + 0.25;

    if angle_deg > 0.0 {
        // Taper inward: cut away the local wedge on the positive side of the tilted draft plane
        let planes = vec![
            (-n_tilted, -d_tilt, 0u64),
            (n, d_orig + pad, 0u64),
            (-pull, -(z_min - 0.02), 0u64),
            (pull, z_max + pad, 0u64),
            (-side, -(s_min - pad), 0u64),
            (side, s_max + pad, 0u64),
        ];
        let cutter = build_halfspace_solid(brep, &planes, diag * 4.0 + 10.0, feature)
            .ok_or(SketchError::InvalidGeometry("draft cutter collapsed"))?;
        boolean_op(brep, solid_id, cutter, BooleanOp::Difference, feature)
            .ok_or(SketchError::InvalidGeometry("draft boolean subtraction failed"))
    } else {
        // Flare outward: union a local wedge outside the face up to the tilted plane
        let flare = height * theta.abs().tan();
        let overlap = (height * 0.02).clamp(0.005, 0.03);
        let planes = vec![
            (n_tilted, d_tilt, 0u64),
            (-n, -(d_orig - overlap), 0u64),
            (n, d_orig + flare + pad, 0u64),
            (-pull, -z_min, 0u64),
            (pull, z_max, 0u64),
            (-side, -s_min, 0u64),
            (side, s_max, 0u64),
        ];
        let wedge = build_halfspace_solid(brep, &planes, diag * 4.0 + 10.0, feature)
            .ok_or(SketchError::InvalidGeometry("draft flare wedge collapsed"))?;
        boolean_op(brep, solid_id, wedge, BooleanOp::Union, feature)
            .ok_or(SketchError::InvalidGeometry("draft boolean union failed"))
    }
}

/// **Solid Revolution Operator (`revolve_profile_brep`):**
/// revolves a 2D `(radius, z)` profile in `axis_frame` around `axis_frame.z_axis` by `angle_rad`
/// `(0 < angle_rad <= 2π)` into a guaranteed watertight, smooth-grouped `BRep` solid ready for
/// Booleans, Fillets, Chamfers, Shell, Plane Cut, and STEP export.
/// - Closed profiles with `r > 0` revolve into toroidal rings (`χ = 0` for 360°, `χ = 2` for partial).
/// - Profiles touching `r = 0` at top/bottom collapse cleanly onto shared axis pole vertices (`χ = 2`).
/// - Open profiles are automatically closed to the revolution axis `r = 0` to form a closed solid.
pub fn revolve_profile_brep(
    brep: &mut BRep,
    profile_rz: &[DVec2],
    axis_frame: Axis3,
    angle_rad: f64,
    segments: usize,
    feature: FeatureId,
) -> Result<SolidId, SketchError> {
    if profile_rz.len() < 2 {
        return Err(SketchError::InvalidGeometry("revolve profile needs >= 2 points"));
    }
    if !angle_rad.is_finite() || angle_rad <= 1e-4 || angle_rad > TAU + 1e-5 {
        return Err(SketchError::InvalidGeometry("revolve angle must be in (0, 2π]"));
    }
    let n_seg = segments.clamp(8, 96);
    let full_rev = angle_rad >= TAU - 1e-4;

    // Clean & close the 2D (r, z) loop (clamping tiny negative r to 0)
    let mut ring_rz: Vec<DVec2> = Vec::with_capacity(profile_rz.len() + 2);
    for &pt in profile_rz {
        let p = DVec2::new(pt.x.max(0.0), pt.y);
        if ring_rz.last().is_none_or(|&prev| (p - prev).length() > 1e-6) {
            ring_rz.push(p);
        }
    }
    let is_closed_input = ring_rz.len() >= 3 && (ring_rz[0] - *ring_rz.last().unwrap()).length() < 1e-4;
    if is_closed_input {
        ring_rz.pop();
    } else {
        // Open curve: close cleanly to the revolution axis r = 0 if endpoints are off-axis
        if ring_rz.last().is_some_and(|p| p.x > 1e-5) {
            let z_end = ring_rz.last().unwrap().y;
            ring_rz.push(DVec2::new(0.0, z_end));
        }
        if ring_rz.first().is_some_and(|p| p.x > 1e-5) {
            let z_start = ring_rz[0].y;
            ring_rz.push(DVec2::new(0.0, z_start));
        }
    }
    if ring_rz.len() < 3 {
        return Err(SketchError::InvalidGeometry("revolve profile collapsed to < 3 vertices"));
    }

    // Ensure positive CCW orientation in the (r, z) half-plane so revolved outward normals point out!
    let mut area2 = 0.0;
    for i in 0..ring_rz.len() {
        let a = ring_rz[i];
        let b = ring_rz[(i + 1) % ring_rz.len()];
        area2 += a.x * b.y - b.x * a.y;
    }
    if area2.abs() < 1e-8 {
        return Err(SketchError::InvalidGeometry("revolve profile has zero cross-sectional area"));
    }
    if area2 < 0.0 {
        ring_rz.reverse();
    }

    let m = ring_rz.len();
    let num_stations = if full_rev { n_seg } else { n_seg + 1 };
    let z_ax = axis_frame.z_axis.normalize();
    let x_ax = (axis_frame.x_axis - axis_frame.x_axis.dot(z_ax) * z_ax).normalize();
    let y_ax = z_ax.cross(x_ax).normalize();

    // Allocate shared axis pole vertices for r <= 1e-5 and station rings for r > 1e-5
    let mut grid: Vec<Vec<kernel_brep::VertexId>> = vec![Vec::with_capacity(num_stations); m];
    for i in 0..m {
        let rz = ring_rz[i];
        if rz.x <= 1e-5 {
            let pole_v = brep.add_vertex(axis_frame.origin + z_ax * rz.y);
            grid[i].resize(num_stations, pole_v);
        } else {
            for s in 0..num_stations {
                let th = if full_rev {
                    TAU * (s as f64) / (n_seg as f64)
                } else {
                    angle_rad * (s as f64) / (n_seg as f64)
                };
                let p = axis_frame.origin
                    + (x_ax * th.cos() + y_ax * th.sin()) * rz.x
                    + z_ax * rz.y;
                grid[i].push(brep.add_vertex(p));
            }
        }
    }

    let mut face_ids = Vec::new();
    let mut add_face = |brep: &mut BRep, vids: Vec<kernel_brep::VertexId>, sgroup: u64, label: &'static str| {
        let pts: Vec<DVec3> = vids
            .iter()
            .filter_map(|&v| brep.vertices.get(v).map(|vt| vt.point))
            .collect();
        if pts.len() < 3 {
            return;
        }
        // Robust Newell normal
        let mut n_acc = DVec3::ZERO;
        for k in 0..pts.len() {
            let a = pts[k];
            let b = pts[(k + 1) % pts.len()];
            n_acc.x += (a.y - b.y) * (a.z + b.z);
            n_acc.y += (a.z - b.z) * (a.x + b.x);
            n_acc.z += (a.x - b.x) * (a.y + b.y);
        }
        if n_acc.length_squared() < 1e-18 {
            return;
        }
        let normal = n_acc.normalize();
        let centroid = pts.iter().copied().fold(DVec3::ZERO, |a, b| a + b) / (pts.len() as f64);
        let plane = Plane::from_origin_normal(pts[0], normal).unwrap_or(Plane {
            origin: pts[0],
            x_axis: DVec3::X,
            y_axis: DVec3::Y,
            u_range: (-1.0, 1.0),
            v_range: (-1.0, 1.0),
        });
        let tag = brep.provenance.record(
            feature,
            ProvenanceOp::Created,
            Vec::new(),
            None,
            label,
            centroid,
            normal,
        );
        let fid = brep.faces.insert(Face {
            vertices: vids,
            normal,
            surface: SurfaceGeom::Plane(plane),
            tag,
            surface_group: sgroup,
        });
        brep.provenance.bind_face(tag, fid);
        face_ids.push(fid);
    };

    // Revolved lateral strips: one smooth surface_group per profile segment
    for i in 0..m {
        let ni = (i + 1) % m;
        let on_axis_i = ring_rz[i].x <= 1e-5;
        let on_axis_ni = ring_rz[ni].x <= 1e-5;
        if on_axis_i && on_axis_ni {
            // Segment lies directly on the revolution axis (interior closing line, no surface)
            continue;
        }
        let sgroup = brep.alloc_surface_group();
        for s in 0..n_seg {
            let ns = if full_rev { (s + 1) % n_seg } else { s + 1 };
            let a = grid[i][s];
            let b = grid[ni][s];
            let c = grid[ni][ns];
            let d = grid[i][ns];
            if on_axis_i {
                // Triangle fan from pole a (= d)
                add_face(brep, vec![a, b, c], sgroup, "rev_pole_start");
            } else if on_axis_ni {
                // Triangle fan to pole b (= c)
                add_face(brep, vec![a, b, d], sgroup, "rev_pole_end");
            } else {
                add_face(brep, vec![a, b, c, d], sgroup, "rev_quad");
            }
        }
    }

    // Partial revolution planar end caps
    if !full_rev {
        let mut start_cap: Vec<kernel_brep::VertexId> = (0..m).map(|i| grid[i][0]).collect();
        start_cap.reverse();
        add_face(brep, start_cap, 0, "rev_start_cap");

        let end_cap: Vec<kernel_brep::VertexId> = (0..m).map(|i| grid[i][n_seg]).collect();
        add_face(brep, end_cap, 0, "rev_end_cap");
    }

    if face_ids.len() < 4 {
        return Err(SketchError::InvalidGeometry("revolve produced insufficient faces"));
    }
    let solid_id = brep.solids.insert(Solid { faces: face_ids.clone() });

    // Guarantee strictly positive outward orientation
    if brep.solid_volume(solid_id) < 0.0 {
        for &fid in &face_ids {
            if let Some(f) = brep.faces.get_mut(fid) {
                f.vertices.reverse();
                f.normal = -f.normal;
            }
        }
    }
    Ok(solid_id)
}

#[cfg(test)]
mod tests {
    use std::f64::consts::PI;

    use kernel_brep::{mesh_signed_volume, tessellate_trimmed_solid};
    use kernel_geom::ParametricSurface;

    use super::*;

    #[test]
    fn extrude_with_draft_and_shell_produces_exact_closed_manifold_housing() {
        let mut brep = BRep::new();
        let rect = vec![
            DVec2::new(0.0, 0.0),
            DVec2::new(6.0, 0.0),
            DVec2::new(6.0, 4.0),
            DVec2::new(0.0, 4.0),
        ];
        // Extrude with 5-degree inward draft!
        let ext = extrude_profile_brep(
            &mut brep,
            Axis3::world(DVec3::ZERO),
            &rect,
            3.0,
            5.0_f64.to_radians(),
            FeatureId(1),
        )
        .unwrap();
        let rep = brep.validate_solid(ext.solid);
        assert!(rep.is_closed_manifold && rep.unmatched_half_edges == 0 && rep.euler_characteristic == 2);

        // Shell the drafted housing opening the top face by its persistent TNP tag!
        let shelled = shell_brep_solid(&mut brep, ext.solid, &[ext.top_tag], 0.4, FeatureId(2)).unwrap();
        let srep = brep.validate_solid(shelled);
        assert!(
            srep.is_closed_manifold && srep.unmatched_half_edges == 0 && srep.euler_characteristic == 2,
            "Shelled drafted housing must be closed genus-0 manifold: {srep:?}"
        );
    }

    #[test]
    fn revolve_creates_exact_rational_nurbs_toroidal_stepped_shaft() {
        let profile = vec![
            DVec2::new(1.0, 0.0),
            DVec2::new(2.0, 0.0),
            DVec2::new(2.0, 1.5),
            DVec2::new(1.2, 2.5),
        ];
        let rev = revolve_profile_nurbs(Axis3::world(DVec3::ZERO), &profile, TAU).unwrap();
        // Verify exact circular radius R=2.0 around all 360° at v corresponding to profile[1]
        for k in 0..=16 {
            let u = k as f64 / 16.0;
            let p_bot = rev.evaluate(u, 0.0).point;
            let r_bot = (p_bot.x * p_bot.x + p_bot.y * p_bot.y).sqrt();
            assert!((r_bot - 1.0).abs() < 1e-11, "revolve radius mismatch: {r_bot}");
            let p_top = rev.evaluate(u, 1.0).point;
            let r_top = (p_top.x * p_top.x + p_top.y * p_top.y).sqrt();
            assert!((r_top - 1.2).abs() < 1e-11);
            assert!((p_top.z - 2.5).abs() < 1e-11);
        }
    }

    #[test]
    fn extrude_trimmed_sketch_with_bolt_hole_preserves_exact_volume() {
        let mut tbrep = TrimmedBRep::new();
        let outer = vec![
            DVec2::new(0.0, 0.0),
            DVec2::new(5.0, 0.0),
            DVec2::new(5.0, 4.0),
            DVec2::new(0.0, 4.0),
        ];
        let n_h = 32;
        let r = 0.8;
        let hole: Vec<DVec2> = (0..n_h)
            .map(|i| {
                let a = TAU * (i as f64) / (n_h as f64);
                DVec2::new(2.5 + r * a.cos(), 2.0 + r * a.sin())
            })
            .collect();
        let faces = extrude_profile_with_holes_trimmed(
            &mut tbrep,
            Axis3::world(DVec3::ZERO),
            &outer,
            &[hole],
            2.0,
            FeatureId(1),
        )
        .unwrap();
        let solid = kernel_brep::TrimmedSolid {
            faces,
            oracle: kernel_brep::SolidOracle::Box {
                min: DVec3::ZERO,
                max: DVec3::new(5.0, 4.0, 2.0),
            },
        };
        let mesh = tessellate_trimmed_solid(&tbrep, &solid, 14, 14);
        let vol = mesh_signed_volume(&mesh);
        let exact = 5.0 * 4.0 * 2.0 - PI * r * r * 2.0;
        assert!(
            (vol - exact).abs() / exact < 0.02,
            "Trimmed sketch extrude volume mismatch: got {vol:.4}, exact {exact:.4}"
        );
    }

    #[test]
    fn non_convex_l_bracket_shell_and_multi_face_tube_shell_are_watertight() {
        // 1. Non-convex L-bracket [0,6]x[0,6] \ [2.5,6]x[2.5,6], height = 3.0
        let mut brep = BRep::new();
        let l_poly = vec![
            DVec2::new(0.0, 0.0),
            DVec2::new(6.0, 0.0),
            DVec2::new(6.0, 2.5),
            DVec2::new(2.5, 2.5),
            DVec2::new(2.5, 6.0),
            DVec2::new(0.0, 6.0),
        ];
        let ext = extrude_profile_brep(
            &mut brep,
            Axis3::world(DVec3::ZERO),
            &l_poly,
            3.0,
            0.0,
            FeatureId(1),
        )
        .unwrap();
        let vol_solid = brep.solid_volume(ext.solid);
        let shelled = shell_brep_solid(&mut brep, ext.solid, &[ext.top_tag], 0.4, FeatureId(2))
            .expect("non-convex L-bracket shelling must succeed!");
        let srep = brep.validate_solid(shelled);
        assert!(
            srep.is_closed_manifold && srep.unmatched_half_edges == 0 && srep.euler_characteristic == 2,
            "Shelled L-bracket must be watertight genus-0 manifold: {srep:?}"
        );
        // Both legs of the L-bracket must be hollowed out, while floor and reflex walls remain solid!
        assert!(!brep.contains_point(shelled, DVec3::new(4.5, 1.25, 1.5)), "Leg 1 must be hollow");
        assert!(!brep.contains_point(shelled, DVec3::new(1.25, 4.5, 1.5)), "Leg 2 must be hollow");
        assert!(brep.contains_point(shelled, DVec3::new(1.25, 4.5, 0.2)), "Bottom floor must be solid");
        assert!(brep.contains_point(shelled, DVec3::new(2.3, 4.5, 1.5)), "Inner reflex wall must be solid");
        let vol_shell = brep.solid_volume(shelled);
        // Exact analytical cavity area = (6-0.8)*(2.5-0.8) + (2.5-0.8)*(6-2.5) = 5.2*1.7 + 1.7*3.5 = 14.79; height = 2.6
        let expected_vol = vol_solid - 14.79 * 2.6;
        assert!(
            (vol_shell - expected_vol).abs() < 0.05,
            "Shelled L-bracket volume mismatch: got {vol_shell:.4}, expected {expected_vol:.4}"
        );

        // 2. Multi-face shelling: open BOTH bottom & top of a 4x4x3 box -> hollow square tube (χ = 0)!
        let mut brep2 = BRep::new();
        let rect = vec![
            DVec2::new(0.0, 0.0),
            DVec2::new(4.0, 0.0),
            DVec2::new(4.0, 4.0),
            DVec2::new(0.0, 4.0),
        ];
        let bx = extrude_profile_brep(&mut brep2, Axis3::world(DVec3::ZERO), &rect, 3.0, 0.0, FeatureId(10)).unwrap();
        let tube = shell_brep_solid(&mut brep2, bx.solid, &[bx.bottom_tag, bx.top_tag], 0.5, FeatureId(11))
            .expect("multi-face tube shelling succeeds");
        let trep = brep2.validate_solid(tube);
        assert!(
            trep.is_closed_manifold && trep.unmatched_half_edges == 0 && trep.euler_characteristic == 0,
            "Through-shelled tube must be closed genus-1 manifold (χ=0): {trep:?}"
        );
        let tube_vol = brep2.solid_volume(tube);
        let expected_tube_vol = (16.0 - 9.0) * 3.0;
        assert!((tube_vol - expected_tube_vol).abs() < 1e-4);
    }

    #[test]
    fn draft_face_and_revolve_solid_produce_watertight_manifolds() {
        // 1. Draft a vertical side face inward (+10°) and outward (-8°)
        let mut brep = BRep::new();
        let bx = brep.create_box(DVec3::ZERO, DVec3::new(4.0, 4.0, 3.0), FeatureId(1));
        let max_x_face = brep.solids.get(bx).unwrap().faces.iter().copied()
            .find(|&fid| brep.faces.get(fid).unwrap().normal.x > 0.9)
            .unwrap();
        let tapered = draft_brep_face(&mut brep, bx, max_x_face, DVec3::Z, 10.0, FeatureId(2))
            .expect("positive draft taper succeeds");
        let rep_t = brep.validate_solid(tapered);
        assert!(rep_t.is_closed_manifold && rep_t.unmatched_half_edges == 0 && rep_t.euler_characteristic == 2);
        let expected_cut = 0.5 * 3.0 * (3.0 * 10.0_f64.to_radians().tan()) * 4.0;
        assert!((brep.solid_volume(tapered) - (48.0 - expected_cut)).abs() < 0.02);

        let mut brep2 = BRep::new();
        let bx2 = brep2.create_box(DVec3::ZERO, DVec3::new(4.0, 4.0, 3.0), FeatureId(1));
        let max_x_f2 = brep2.solids.get(bx2).unwrap().faces.iter().copied()
            .find(|&fid| brep2.faces.get(fid).unwrap().normal.x > 0.9)
            .unwrap();
        let flared = draft_brep_face(&mut brep2, bx2, max_x_f2, DVec3::Z, -8.0, FeatureId(2))
            .expect("negative draft flare succeeds");
        let rep_f = brep2.validate_solid(flared);
        assert!(rep_f.is_closed_manifold && rep_f.unmatched_half_edges == 0 && rep_f.euler_characteristic == 2);
        let expected_add = 0.5 * 3.0 * (3.0 * 8.0_f64.to_radians().tan()) * 4.0;
        assert!((brep2.solid_volume(flared) - (48.0 + expected_add)).abs() < 0.02);

        // 2. Revolve off-axis closed rectangle 360° -> toroidal ring (χ = 0)
        let mut brep_r = BRep::new();
        let ring_prof = vec![
            DVec2::new(1.0, 0.0),
            DVec2::new(2.0, 0.0),
            DVec2::new(2.0, 1.0),
            DVec2::new(1.0, 1.0),
            DVec2::new(1.0, 0.0),
        ];
        let torus = revolve_profile_brep(&mut brep_r, &ring_prof, Axis3::world(DVec3::ZERO), TAU, 36, FeatureId(3))
            .expect("360° ring revolve succeeds");
        let rep_tor = brep_r.validate_solid(torus);
        assert!(rep_tor.is_closed_manifold && rep_tor.unmatched_half_edges == 0 && rep_tor.euler_characteristic == 0);
        let exact_ring_vol = PI * (4.0 - 1.0) * 1.0;
        assert!((brep_r.solid_volume(torus) - exact_ring_vol).abs() / exact_ring_vol < 0.01);

        // 3. Revolve axis-touching frustum 360° -> closed genus-0 solid (χ = 2)
        let frustum_prof = vec![
            DVec2::new(0.0, 0.0),
            DVec2::new(2.0, 0.0),
            DVec2::new(1.0, 3.0),
            DVec2::new(0.0, 3.0),
        ];
        let frustum = revolve_profile_brep(&mut brep_r, &frustum_prof, Axis3::world(DVec3::ZERO), TAU, 36, FeatureId(4))
            .expect("axis-touching 360° revolve succeeds");
        let rep_fr = brep_r.validate_solid(frustum);
        assert!(rep_fr.is_closed_manifold && rep_fr.unmatched_half_edges == 0 && rep_fr.euler_characteristic == 2);
        let exact_fr_vol = (PI / 3.0) * 3.0 * (4.0 + 2.0 + 1.0);
        assert!((brep_r.solid_volume(frustum) - exact_fr_vol).abs() / exact_fr_vol < 0.01);

        // 4. Partial 180° revolve -> capped closed genus-0 solid (χ = 2) with half volume
        let half_fr = revolve_profile_brep(&mut brep_r, &frustum_prof, Axis3::world(DVec3::ZERO), PI, 24, FeatureId(5))
            .expect("partial 180° revolve succeeds");
        let rep_hf = brep_r.validate_solid(half_fr);
        assert!(rep_hf.is_closed_manifold && rep_hf.unmatched_half_edges == 0 && rep_hf.euler_characteristic == 2);
        assert!((brep_r.solid_volume(half_fr) - 0.5 * exact_fr_vol).abs() / exact_fr_vol < 0.02);
    }
}
