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

/// **Shell / Hollow Feature Operator (`shell_brep_solid`):**
/// hollows out a closed convex/drafted `BRep` solid to uniform `wall_thickness`, removing all faces
/// whose lineage resolves from `open_face_tags` via `ProvenanceDag`!
/// Returns a guaranteed watertight closed 2-manifold thin-walled housing (`χ = 2`).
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

    // Collect deduplicated unique face planes; inset kept faces by `-wall_thickness`,
    // push open faces outward by `+0.5` so the cavity cuts cleanly through the opening!
    let mut cavity_planes: Vec<(DVec3, f64, u64)> = Vec::new();
    let mut inner_group_map: HashMap<u64, u64> = HashMap::new();
    let mut max_coord = 1.0_f64;

    for &fid in &solid.faces {
        let Some(face) = brep.faces.get(fid) else {
            continue;
        };
        let p0 = brep.vertices.get(face.vertices[0]).unwrap().point;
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

    boolean_op(brep, solid_id, cavity, BooleanOp::Difference, feature).ok_or(
        SketchError::InvalidGeometry("shell boolean subtraction returned empty solid"),
    )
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
}
