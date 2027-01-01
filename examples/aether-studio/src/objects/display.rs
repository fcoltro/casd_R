//! What is drawn and picked of an object.

use std::collections::HashMap;

use kernel_class_a::measure_surface_seam;
use kernel_diag::{ZebraConfig, tessellate_surface};
use kernel_geom::{
    EdgeSide, GeomError, NurbsCurve, NurbsSurface, ParametricCurve, ParametricSurface,
    TrimmedNurbsSurface, constrained_delaunay_2d, principal_curvatures,
};
use kernel_math::{DVec2, DVec3};
use kernel_mesh::compute_mass_properties;
use kernel_variational::{MultiSidedPatch, tessellate_multi_sided};

use crate::objects::combs::{compute_curve_combs, compute_surface_combs, control_net};
use crate::objects::kind::BodyKind;
use crate::render::exact::{follow_curve, smooth_trim, tolerance};

/// A face that can be picked.
#[derive(Debug, Clone)]
pub struct FaceMeta {
    pub face_index: usize,
    /// The normal at `centroid`.
    pub normal: DVec3,
    /// A point on the face, near its middle.
    pub centroid: DVec3,
    pub boundary_segments: Vec<[DVec3; 2]>,
}

/// An edge that can be picked.
#[derive(Debug, Clone)]
pub struct EdgeMeta {
    pub edge_index: usize,
    /// The face that it was found on first.
    pub face_index: usize,
    /// The side of the surface that it is, if it is a whole one.
    pub side: Option<EdgeSide>,
    pub points: Vec<DVec3>,
    pub length: f64,
}

impl EdgeMeta {
    pub fn start(&self) -> DVec3 {
        self.points[0]
    }

    pub fn end(&self) -> DVec3 {
        self.points[self.points.len() - 1]
    }

    /// Short lines that draw it.
    pub fn segments(&self) -> impl Iterator<Item = [DVec3; 2]> + '_ {
        self.points.windows(2).map(|w| [w[0], w[1]])
    }

    /// The point half-way along.
    pub fn middle(&self) -> DVec3 {
        half_way(&self.points, self.length)
    }
}

/// What is drawn and picked of an object.
#[derive(Debug, Clone, Default)]
pub struct DisplayCache {
    pub positions: Vec<DVec3>,
    pub normals: Vec<DVec3>,
    pub curvatures_kh: Vec<(f32, f32)>,
    pub triangles: Vec<[u32; 3]>,
    /// The face of each triangle, or `-1`.
    pub tri_face_idx: Vec<i32>,
    /// The edges of the faces.
    pub edge_lines: Vec<[DVec3; 2]>,
    /// The lines along which a surface meets itself.
    pub seam_lines: Vec<[DVec3; 2]>,
    /// The lines between the control points.
    pub cage_lines: Vec<[DVec3; 2]>,
    /// The curvature combs.
    pub comb_lines: Vec<[DVec3; 2]>,
    /// The control points.
    pub cv_points: Vec<DVec3>,
    pub faces_meta: Vec<FaceMeta>,
    pub edges_meta: Vec<EdgeMeta>,
    pub aabb_min: DVec3,
    pub aabb_max: DVec3,
    pub metrics: Vec<(String, String)>,
    /// Whether the faces close off a volume.
    pub closed: bool,
}

/// Indexed triangle mesh `(positions, normals, triangles)`.
pub type IndexedMeshData = (Vec<DVec3>, Vec<DVec3>, Vec<[u32; 3]>);

/// The corners of a loop, as places in its list of points.
pub(crate) fn corners(surface: &NurbsSurface, uv: &[DVec2], points: &[DVec3]) -> Vec<usize> {
    let n = uv.len();
    let (us, vs) = (surface.domain_u(), surface.domain_v());
    let on = |k: usize| {
        let p = uv[k];
        let near = |x: f64, at: f64, d: (f64, f64)| (x - at).abs() <= 1e-9 * (d.1 - d.0);
        [
            near(p.x, us.0, us),
            near(p.x, us.1, us),
            near(p.y, vs.0, vs),
            near(p.y, vs.1, vs),
        ]
    };
    (0..n)
        .filter(|&k| {
            let (before, after) = ((k + n - 1) % n, (k + 1) % n);
            // Where the loop comes to a side of the surface or leaves it.
            let side = |a: usize, b: usize| (0..4).find(|&s| on(a)[s] && on(b)[s]);
            if side(before, k) != side(k, after) {
                return true;
            }
            let (a, b) = (points[k] - points[before], points[after] - points[k]);
            a.length() > 0.0 && b.length() > 0.0 && a.normalize().dot(b.normalize()) < 0.85
        })
        .collect()
}

/// An edge of one face.
pub(crate) struct FaceEdge {
    /// The side of the surface that it is, if it is a whole one.
    pub side: Option<EdgeSide>,
    pub uv: Vec<DVec2>,
    pub points: Vec<DVec3>,
    pub length: f64,
    pub middle: DVec3,
}

impl FaceEdge {
    fn new(side: Option<EdgeSide>, uv: Vec<DVec2>, points: Vec<DVec3>) -> Self {
        let length = points.windows(2).map(|w| (w[1] - w[0]).length()).sum();
        let middle = half_way(&points, length);
        Self {
            side,
            uv,
            points,
            length,
            middle,
        }
    }

    /// Whether both are the same line in space, in any direction.
    pub fn meets(&self, o: &Self, near: f64) -> bool {
        let (a, b) = (self.points[0], self.points[self.points.len() - 1]);
        let (c, d) = (o.points[0], o.points[o.points.len() - 1]);
        let same = |p: DVec3, q: DVec3| (p - q).length() < near;
        let ends = same(a, c) && same(b, d) || same(a, d) && same(b, c);
        // Lines without ends may start at different points.
        let round = same(a, b) && same(c, d);
        let apart = || {
            let on = |p: DVec3| {
                o.points
                    .windows(2)
                    .map(|w| to_line(p, w[0], w[1]))
                    .fold(f64::INFINITY, f64::min)
            };
            self.points
                .iter()
                .step_by(1 + self.points.len() / 8)
                .map(|p| on(*p))
                .fold(0.0, f64::max)
        };
        (self.length - o.length).abs() < near
            && (ends && same(self.middle, o.middle) || round && apart() < near)
    }
}

fn to_line(p: DVec3, a: DVec3, b: DVec3) -> f64 {
    let d = b - a;
    let t = if d.length_squared() > 0.0 {
        ((p - a).dot(d) / d.length_squared()).clamp(0.0, 1.0)
    } else {
        0.0
    };
    (a + d * t - p).length()
}

fn half_way(points: &[DVec3], length: f64) -> DVec3 {
    let mut left = length * 0.5;
    for w in points.windows(2) {
        let d = (w[1] - w[0]).length();
        if d >= left && d > 0.0 {
            return w[0] + (w[1] - w[0]) * (left / d);
        }
        left -= d;
    }
    points[points.len() - 1]
}

/// The edges of a face, but for sides of the surface that are a point.
pub(crate) fn face_edges(face: &TrimmedNurbsSurface, tolerance: f64) -> Vec<FaceEdge> {
    let mut all = all_face_edges(face, tolerance);
    all.retain(|e| e.length > 1e-9 && e.length > 0.2 * tolerance);
    all
}

fn all_face_edges(face: &TrimmedNurbsSurface, tolerance: f64) -> Vec<FaceEdge> {
    let s = &face.surface;
    let ((u0, u1), (v0, v1)) = (s.domain_u(), s.domain_v());
    if face.is_whole() {
        let sides = [EdgeSide::V0, EdgeSide::U1, EdgeSide::V1, EdgeSide::U0];
        return sides
            .into_iter()
            .map(|side| {
                let (along, d) = match side {
                    EdgeSide::U0 | EdgeSide::U1 => (s.knots_v(), (v0, v1)),
                    EdgeSide::V0 | EdgeSide::V1 => (s.knots_u(), (u0, u1)),
                };
                let at = |t: f64| match side {
                    EdgeSide::U0 => s.evaluate(u0, t).point,
                    EdgeSide::U1 => s.evaluate(u1, t).point,
                    EdgeSide::V0 => s.evaluate(t, v0).point,
                    EdgeSide::V1 => s.evaluate(t, v1).point,
                };
                let mut stops: Vec<f64> = (0..=12)
                    .map(|k| d.0 + (d.1 - d.0) * f64::from(k) / 12.0)
                    .collect();
                stops.extend(along.iter().copied().filter(|k| *k > d.0 && *k < d.1));
                stops.sort_by(f64::total_cmp);
                stops.dedup_by(|a, b| (*a - *b).abs() < 1e-9 * (d.1 - d.0));
                let uv = match side {
                    EdgeSide::U0 => [DVec2::new(u0, v0), DVec2::new(u0, v1)],
                    EdgeSide::U1 => [DVec2::new(u1, v0), DVec2::new(u1, v1)],
                    EdgeSide::V0 => [DVec2::new(u0, v0), DVec2::new(u1, v0)],
                    EdgeSide::V1 => [DVec2::new(u0, v1), DVec2::new(u1, v1)],
                };
                FaceEdge::new(Some(side), uv.to_vec(), follow_curve(at, &stops, tolerance))
            })
            .collect();
    }
    let mut out = Vec::new();
    for l in face.loops() {
        let mut uv = l.points_uv.clone();
        uv.dedup_by(|a, b| (*a - *b).length() < 1e-12);
        if uv.len() > 1 && (uv[0] - uv[uv.len() - 1]).length() < 1e-12 {
            uv.pop();
        }
        if uv.len() < 3 {
            continue;
        }
        let points: Vec<DVec3> = uv.iter().map(|p| s.evaluate(p.x, p.y).point).collect();
        let mut at = corners(s, &uv, &points);
        if at.is_empty() {
            at.push(0);
        }
        for (k, &from) in at.iter().enumerate() {
            let to = at.get(k + 1).copied().unwrap_or(at[0] + uv.len());
            let part: Vec<DVec2> = (from..=to).map(|i| uv[i % uv.len()]).collect();
            let part = smooth_trim(s, &part, tolerance);
            let on = |t: f64| {
                let i = (t as usize).min(part.len() - 2);
                let p = part[i] + (part[i + 1] - part[i]) * (t - i as f64);
                s.evaluate(p.x, p.y).point
            };
            let stops: Vec<f64> = (0..part.len()).map(|i| i as f64).collect();
            let points = follow_curve(on, &stops, tolerance);
            out.push(FaceEdge::new(None, part, points));
        }
    }
    out
}

/// A point near the middle of a face, and the normal there.
fn middle_of(face: &TrimmedNurbsSurface, uv: &[DVec2], triangles: &[[u32; 3]]) -> (DVec3, DVec3) {
    let (lo, hi) = face
        .outer_loop
        .uv_bounds()
        .unwrap_or((DVec2::ZERO, DVec2::ZERO));
    let mut at = (lo + hi) * 0.5;
    if !face.contains_uv(at.x, at.y) {
        let of = |t: &[u32; 3]| t.map(|i| uv[i as usize]);
        let size = |t: &[u32; 3]| {
            let [a, b, c] = of(t);
            ((b.x - a.x) * (c.y - a.y) - (b.y - a.y) * (c.x - a.x)).abs()
        };
        if let Some(t) = triangles.iter().max_by(|a, b| size(a).total_cmp(&size(b))) {
            let [a, b, c] = of(t);
            at = (a + b + c) / 3.0;
        }
    }
    let e = face.surface.evaluate(at.x, at.y);
    (e.point, e.normal().unwrap_or(DVec3::Z))
}

/// Steps along a direction of a surface for the triangles to pick by.
pub(crate) fn steps(degree: usize, points: usize, flat: bool) -> usize {
    match (flat, degree) {
        (true, _) => 1,
        (_, 1) => (points - 1) * 6,
        _ => 48,
    }
}

fn is_flat(s: &NurbsSurface) -> bool {
    if s.deg_u() != 1 || s.deg_v() != 1 || s.nu() != 2 || s.nv() != 2 {
        return false;
    }
    let p = |i, j| {
        let h = s.cp_hom(i, j);
        (h.truncate() / h.w, h.w)
    };
    let (a, b, c, d) = (p(0, 0), p(1, 0), p(0, 1), p(1, 1));
    let even = [b, c, d]
        .iter()
        .all(|q| (q.1 - a.1).abs() < 1e-12 * a.1.abs());
    even && (a.0 + d.0 - b.0 - c.0).length() < 1e-9 * (d.0 - a.0).length()
}

fn faces_cache(faces: &[TrimmedNurbsSurface]) -> DisplayCache {
    let mut c = DisplayCache::default();
    for (index, f) in faces.iter().enumerate() {
        let s = &f.surface;
        let first = c.positions.len() as u32;
        let flat = is_flat(s);
        let (nu, nv) = (
            steps(s.deg_u(), s.nu(), flat),
            steps(s.deg_v(), s.nv(), flat),
        );
        let (uv, triangles): (Vec<DVec2>, Vec<[u32; 3]>) = if f.is_whole() {
            let m = tessellate_surface(s, nu, nv, ZebraConfig::default());
            for v in &m.vertices {
                c.positions.push(v.position);
                c.normals.push(v.normal);
                c.curvatures_kh.push((v.gaussian_k as f32, v.mean_h as f32));
            }
            (Vec::new(), m.triangles)
        } else {
            let m = f.tessellate(nu.min(28), nv.min(28));
            for p in &m.uv {
                let k = if flat {
                    None
                } else {
                    principal_curvatures(&s.evaluate(p.x, p.y))
                };
                c.curvatures_kh.push(k.map_or((0.0, 0.0), |(a, b)| {
                    ((a * b) as f32, (0.5 * (a + b)) as f32)
                }));
            }
            c.positions.extend(m.positions);
            c.normals.extend(m.normals);
            (m.uv, m.triangles)
        };
        let (centroid, normal) = middle_of(f, &uv, &triangles);
        c.triangles
            .extend(triangles.iter().map(|t| t.map(|i| i + first)));
        c.tri_face_idx.resize(c.triangles.len(), index as i32);
        c.faces_meta.push(FaceMeta {
            face_index: index,
            normal,
            centroid,
            boundary_segments: Vec::new(),
        });
        let (points, lines) = control_net(s);
        c.cv_points.extend(points);
        c.cage_lines.extend(lines);
    }
    (c.aabb_min, c.aabb_max) = compute_aabb(&c.positions);
    let size = (c.aabb_max - c.aabb_min).length();
    add_edges(&mut c, faces);
    for f in faces {
        compute_surface_combs(&f.surface, size.max(1.0) * 0.16, &mut c.comb_lines);
    }
    let mass = compute_mass_properties(&c.positions, &c.triangles, 1.0);
    c.metrics = vec![
        ("Surfaces".into(), faces.len().to_string()),
        ("Area".into(), format!("{:.3}", mass.surface_area)),
    ];
    if let [f] = faces {
        let s = &f.surface;
        c.metrics
            .push(("Degree".into(), format!("{} × {}", s.deg_u(), s.deg_v())));
        c.metrics
            .push(("Control points".into(), format!("{} × {}", s.nu(), s.nv())));
    }
    if c.closed {
        c.metrics
            .push(("Volume".into(), format!("{:.3}", mass.volume.abs())));
    }
    c
}

/// Finds the edges. One that two faces share is there once.
fn add_edges(c: &mut DisplayCache, faces: &[TrimmedNurbsSurface]) {
    let near = (c.aabb_max - c.aabb_min).length().max(1e-9) * 1e-3;
    let tol = tolerance(c.aabb_min, c.aabb_max);
    let all: Vec<Vec<FaceEdge>> = faces.iter().map(|f| face_edges(f, tol)).collect();
    // Edges by their length, each with how many faces it has.
    let mut known: HashMap<i64, Vec<(usize, usize, usize)>> = HashMap::new();
    let mut count: Vec<u32> = Vec::new();
    for (index, edges) in all.iter().enumerate() {
        for (k, e) in edges.iter().enumerate() {
            let lines = e.points.windows(2).map(|w| [w[0], w[1]]);
            c.faces_meta[index].boundary_segments.extend(lines.clone());
            if let Some(twin) = (0..edges.len()).find(|j| *j != k && edges[*j].meets(e, near)) {
                if twin > k {
                    c.seam_lines.extend(lines);
                }
                continue;
            }
            let cell = (e.length / near).round() as i64;
            let old = (-1..=1)
                .filter_map(|d| known.get(&(cell + d)))
                .flatten()
                .find(|(_, face, i)| all[*face][*i].meets(e, near));
            if let Some((edge, ..)) = old {
                count[*edge] += 1;
                continue;
            }
            let edge_index = c.edges_meta.len();
            known.entry(cell).or_default().push((edge_index, index, k));
            count.push(1);
            c.edge_lines.extend(lines);
            let (points, length) = (e.points.clone(), e.length);
            c.edges_meta.push(EdgeMeta {
                edge_index,
                face_index: index,
                side: e.side,
                points,
                length,
            });
        }
    }
    c.closed = !faces.is_empty() && count.iter().all(|n| *n == 2);
}

/// The curve along an edge: exact for a side of a surface, or else through its points.
pub(crate) fn edge_curve(
    faces: &[TrimmedNurbsSurface],
    edge: &EdgeMeta,
) -> Result<NurbsCurve, GeomError> {
    if let (Some(side), Some(f)) = (edge.side, faces.get(edge.face_index)) {
        let s = &f.surface;
        return match side {
            EdgeSide::U0 => s.extract_iso_u(s.domain_u().0),
            EdgeSide::U1 => s.extract_iso_u(s.domain_u().1),
            EdgeSide::V0 => s.extract_iso_v(s.domain_v().0),
            EdgeSide::V1 => s.extract_iso_v(s.domain_v().1),
        };
    }
    let straight = edge.points.len() < 3
        || (edge.length - (edge.end() - edge.start()).length()).abs() < 1e-9 * edge.length;
    if straight {
        return NurbsCurve::line(edge.start(), edge.end());
    }
    // As many points as a good curve needs, evenly along it.
    let n = 32usize;
    let mut points = vec![edge.start()];
    let (mut gone, mut next) = (0.0, 1usize);
    for w in edge.points.windows(2) {
        let d = (w[1] - w[0]).length();
        while next < n && edge.length * next as f64 / n as f64 <= gone + d && d > 0.0 {
            points.push(w[0] + (w[1] - w[0]) * ((edge.length * next as f64 / n as f64 - gone) / d));
            next += 1;
        }
        gone += d;
    }
    points.push(edge.end());
    kernel_geom::interpolate_ep_curve(&points, 3, kernel_geom::Parameterization::ChordLength)
}

pub(crate) fn build_display_cache(kind: &BodyKind) -> DisplayCache {
    match kind {
        BodyKind::Curve3D { curve, closed } => build_curve_cache(curve, *closed),
        BodyKind::Surfaces { faces } => faces_cache(faces),
        BodyKind::BezierGroup {
            patches,
            continuity,
        } => {
            let mut c = faces_cache(&kind.faces());
            c.metrics.push(("Continuity".into(), continuity.clone()));
            if let [a, b, ..] = patches.as_slice() {
                let rep = measure_surface_seam(a, EdgeSide::U1, b, EdgeSide::U0, false, 36);
                c.metrics.push((
                    "G1 Angle".into(),
                    format!("{:.2e}°", rep.max_normal_angle_deg),
                ));
                c.metrics.push((
                    "G2 Curv Δ".into(),
                    format!("{:.2e}", rep.max_cross_curvature_diff),
                ));
            }
            c
        }
        BodyKind::MultiSided {
            patch, continuity, ..
        } => build_multisided_cache(patch, continuity),
        BodyKind::PolygonMesh {
            positions,
            normals,
            triangles,
            source,
        } => build_polygon_mesh_cache(positions, normals, triangles, source),
    }
}

fn build_polygon_mesh_cache(
    positions: &[DVec3],
    normals: &[DVec3],
    triangles: &[[u32; 3]],
    source: &str,
) -> DisplayCache {
    let mut nrms = if normals.len() == positions.len() {
        normals.to_vec()
    } else {
        vec![DVec3::ZERO; positions.len()]
    };
    let mut tri_normals = Vec::with_capacity(triangles.len());
    for &[a, b, c] in triangles {
        let (au, bu, cu) = (a as usize, b as usize, c as usize);
        if au < positions.len() && bu < positions.len() && cu < positions.len() {
            let n = (positions[bu] - positions[au]).cross(positions[cu] - positions[au]);
            if normals.len() != positions.len() {
                nrms[au] += n;
                nrms[bu] += n;
                nrms[cu] += n;
            }
            let len = n.length();
            tri_normals.push(if len > 1e-14 { n / len } else { DVec3::Z });
        } else {
            tri_normals.push(DVec3::Z);
        }
    }
    for n in &mut nrms {
        let l = n.length();
        *n = if l > 1e-14 { *n / l } else { DVec3::Z };
    }

    // Extract sharp crease / open boundary edges for crisp CAD wireframe silhouettes
    let mut edge_faces: HashMap<(u32, u32), Vec<usize>> = HashMap::new();
    for (ti, &[a, b, c]) in triangles.iter().enumerate() {
        for (u, v) in [(a, b), (b, c), (c, a)] {
            let k = if u < v { (u, v) } else { (v, u) };
            edge_faces.entry(k).or_default().push(ti);
        }
    }
    let mut edge_lines = Vec::new();
    for (&(u, v), inc) in &edge_faces {
        let is_crease = inc.len() != 2 || tri_normals[inc[0]].dot(tri_normals[inc[1]]) < 0.84;
        if is_crease && (u as usize) < positions.len() && (v as usize) < positions.len() {
            edge_lines.push([positions[u as usize], positions[v as usize]]);
        }
    }

    let (aabb_min, aabb_max) = compute_aabb(positions);
    let mp = compute_mass_properties(positions, triangles, 1.0);
    let metrics = vec![
        ("Source".into(), source.to_string()),
        ("Vertices".into(), positions.len().to_string()),
        ("Triangles".into(), triangles.len().to_string()),
        ("Volume".into(), format!("{:.3}", mp.volume.abs())),
        ("Surface Area".into(), format!("{:.3}", mp.surface_area)),
    ];

    DisplayCache {
        positions: positions.to_vec(),
        normals: nrms,
        curvatures_kh: vec![(0.0, 0.0); positions.len()],
        triangles: triangles.to_vec(),
        tri_face_idx: vec![-1; triangles.len()],
        edge_lines,
        seam_lines: Vec::new(),
        cage_lines: Vec::new(),
        comb_lines: Vec::new(),
        cv_points: Vec::new(),
        faces_meta: Vec::new(),
        edges_meta: Vec::new(),
        aabb_min,
        aabb_max,
        metrics,
        closed: false,
    }
}

fn compute_aabb(pts: &[DVec3]) -> (DVec3, DVec3) {
    if pts.is_empty() {
        return (DVec3::ZERO, DVec3::ZERO);
    }
    let mut mn = DVec3::splat(f64::INFINITY);
    let mut mx = DVec3::splat(f64::NEG_INFINITY);
    for &p in pts {
        mn = DVec3::new(mn.x.min(p.x), mn.y.min(p.y), mn.z.min(p.z));
        mx = DVec3::new(mx.x.max(p.x), mx.y.max(p.y), mx.z.max(p.z));
    }
    (mn, mx)
}

fn build_curve_cache(curve: &NurbsCurve, closed: bool) -> DisplayCache {
    let (t0, t1) = curve.domain();
    let coarse: Vec<f64> = (0..=96)
        .map(|k| t0 + (t1 - t0) * (f64::from(k) / 96.0))
        .collect();
    // The knots are where a curve can have corners.
    let mut stops = coarse.clone();
    stops.extend(curve.knots().iter().copied().filter(|k| *k > t0 && *k < t1));
    stops.sort_by(f64::total_cmp);
    stops.dedup_by(|a, b| (*a - *b).abs() < (t1 - t0) * 1e-9);
    let at = |t: f64| curve.evaluate(t).point;
    let (lo, hi) = compute_aabb(&coarse.iter().map(|t| at(*t)).collect::<Vec<_>>());
    let pts = follow_curve(at, &stops, tolerance(lo, hi));
    let edge_lines: Vec<[DVec3; 2]> = pts.windows(2).map(|w| [w[0], w[1]]).collect();
    let length: f64 = edge_lines.iter().map(|[a, b]| (*b - *a).length()).sum();

    let cv_points: Vec<DVec3> = curve
        .control_points_hom()
        .iter()
        .map(|h| {
            let inv = if h.w.abs() > 1e-12 { 1.0 / h.w } else { 1.0 };
            DVec3::new(h.x * inv, h.y * inv, h.z * inv)
        })
        .collect();
    let mut cage_lines = Vec::with_capacity(cv_points.len().saturating_sub(1));
    for w in cv_points.windows(2) {
        cage_lines.push([w[0], w[1]]);
    }

    let (aabb_min, aabb_max) = compute_aabb(&pts);
    let diag = (aabb_max - aabb_min).length().max(0.8);
    let mut comb_lines = Vec::new();
    compute_curve_combs(curve, diag * 0.22, &mut comb_lines);

    // If closed planar loop, tessellate a translucent clickable region mesh!
    let (mut positions, mut normals, mut triangles): (Vec<DVec3>, Vec<DVec3>, Vec<[u32; 3]>) =
        Default::default();
    if closed && let Some((origin, normal)) = curve.plane() {
        // Seen from above, if the curve lies flat.
        let normal = if normal.z < -0.5 { -normal } else { normal };
        let x = if normal.x.abs() < 0.9 {
            DVec3::X
        } else {
            DVec3::Y
        }
        .cross(normal)
        .normalize();
        let y = normal.cross(x);
        let flat: Vec<DVec2> = curve
            .outline()
            .iter()
            .map(|p| DVec2::new((*p - origin).dot(x), (*p - origin).dot(y)))
            .collect();
        let mesh = constrained_delaunay_2d(&flat, &[], &[], 0.0);
        positions = mesh
            .vertices
            .iter()
            .map(|p| origin + x * p.x + y * p.y)
            .collect();
        normals = vec![normal; positions.len()];
        triangles = mesh.triangles.iter().map(|t| t.map(|i| i as u32)).collect();
    }
    let curvatures_kh = vec![(0.0, 0.0); positions.len()];
    let tri_face_idx = vec![-1; triangles.len()];
    let metrics = vec![
        (
            "Curve Type".into(),
            if closed {
                "Closed Region".into()
            } else {
                "Open 3D NURBS".into()
            },
        ),
        ("Degree".into(), format!("Deg-{}", curve.degree())),
        ("Control Pts".into(), format!("{} CVs", cv_points.len())),
        ("Arc Length".into(), format!("{length:.3}")),
    ];
    DisplayCache {
        positions,
        normals,
        curvatures_kh,
        triangles,
        tri_face_idx,
        edge_lines,
        seam_lines: Vec::new(),
        cage_lines,
        comb_lines,
        cv_points,
        faces_meta: Vec::new(),
        edges_meta: Vec::new(),
        aabb_min,
        aabb_max,
        metrics,
        closed: false,
    }
}

/// Rings of triangles in a patch with many sides.
pub const MULTI_SIDED_RINGS: usize = 40;

fn build_multisided_cache(patch: &MultiSidedPatch, continuity: &str) -> DisplayCache {
    let mut c = faces_cache(&[]);
    let mesh = tessellate_multi_sided(patch, MULTI_SIDED_RINGS);
    debug_assert_eq!(
        mesh.triangles.len(),
        patch.ribbons().len() * MULTI_SIDED_RINGS.pow(2)
    );
    let n_verts = mesh.positions.len();
    // Estimate per-vertex Gaussian & Mean curvature via local neighbor quadratic Weingarten shape approximation
    let mut adj: Vec<Vec<usize>> = vec![Vec::new(); n_verts];
    for &[a, b, c] in &mesh.triangles {
        let (ia, ib, ic) = (a as usize, b as usize, c as usize);
        adj[ia].push(ib);
        adj[ia].push(ic);
        adj[ib].push(ia);
        adj[ib].push(ic);
        adj[ic].push(ia);
        adj[ic].push(ib);
    }
    for i in 0..n_verts {
        let p = mesh.positions[i];
        let n = mesh.normals[i].normalize();
        let mut k_sum = 0.0;
        let mut k_min = f64::INFINITY;
        let mut k_max = f64::NEG_INFINITY;
        let mut cnt = 0usize;
        for &j in &adj[i] {
            let dp = mesh.positions[j] - p;
            let d2 = dp.length_squared();
            if d2 > 1e-10 {
                let dn = mesh.normals[j] - n;
                let kn = dp.dot(dn) / d2;
                k_sum += kn;
                k_min = k_min.min(kn);
                k_max = k_max.max(kn);
                cnt += 1;
            }
        }
        let (gk, mh) = if cnt >= 2 && k_min.is_finite() && k_max.is_finite() {
            ((k_min * k_max) as f32, (k_sum / cnt as f64) as f32)
        } else {
            (0.0, 0.0)
        };
        c.positions.push(p);
        c.normals.push(n);
        c.curvatures_kh.push((gk, mh));
    }
    c.triangles.extend(&mesh.triangles);
    c.tri_face_idx.resize(c.triangles.len(), -1);

    // The only control point is the one in the middle.
    c.cv_points = vec![patch.center_point];
    c.cage_lines.clear();
    for r in patch.ribbons() {
        let points: Vec<DVec3> = (0..=20)
            .map(|k| r.position.evaluate(f64::from(k) / 20.0).point)
            .collect();
        c.edge_lines.extend(points.windows(2).map(|w| [w[0], w[1]]));
        c.cage_lines
            .push([patch.center_point, r.position.evaluate(0.5).point]);
    }
    (c.aabb_min, c.aabb_max) = compute_aabb(&c.positions);
    let size = (c.aabb_max - c.aabb_min).length().max(1.0);
    for r in patch.ribbons() {
        compute_curve_combs(
            &NurbsCurve::from_bezier(&r.position),
            size * 0.14,
            &mut c.comb_lines,
        );
    }
    c.closed = false;
    c.metrics = vec![
        ("Sides".into(), patch.sides().to_string()),
        ("Continuity".into(), continuity.to_string()),
        ("Fullness".into(), format!("{:.2}", patch.fullness)),
    ];
    c
}
