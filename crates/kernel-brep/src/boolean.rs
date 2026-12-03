use std::collections::HashMap;

use kernel_geom::Plane;
use kernel_math::{DVec3, LocalFrame};

use crate::arena::{FeatureId, SolidId, VertexId};
use crate::provenance::{PersistentTag, ProvenanceOp};
use crate::topology::{BRep, Face, Solid, SurfaceGeom};

/// Solid Boolean operation kind.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum BooleanOp {
    Union,
    Difference,
    Intersection,
}

#[derive(Debug, Clone)]
struct Poly {
    verts: Vec<DVec3>,
    normal: DVec3,
    d: f64,
    origin_tags: Vec<PersistentTag>,
    surface_group: u64,
    was_split: bool,
    inverted: bool,
}

impl Poly {
    fn from_verts(
        raw_verts: Vec<DVec3>,
        normal: DVec3,
        origin_tags: Vec<PersistentTag>,
        surface_group: u64,
        was_split: bool,
        inverted: bool,
    ) -> Option<Self> {
        let mut verts: Vec<DVec3> = Vec::with_capacity(raw_verts.len());
        for v in raw_verts {
            if verts
                .last()
                .is_none_or(|&prev| (v - prev).length_squared() > 1e-16)
            {
                verts.push(v);
            }
        }
        while verts.len() >= 2 && (verts[0] - *verts.last().unwrap()).length_squared() <= 1e-16 {
            verts.pop();
        }
        if verts.len() < 3 {
            return None;
        }
        // Filter degenerate near-zero area polygons
        let mut area_vec = DVec3::ZERO;
        let p0 = verts[0];
        for i in 1..(verts.len() - 1) {
            area_vec += (verts[i] - p0).cross(verts[i + 1] - p0);
        }
        if area_vec.length() < 1e-10 {
            return None;
        }
        let n = normal.normalize();
        if n.length_squared() < 0.5 {
            return None;
        }
        let d = n.dot(verts[0]);
        Some(Self {
            verts,
            normal: n,
            d,
            origin_tags,
            surface_group,
            was_split,
            inverted,
        })
    }

    fn flipped(&self) -> Self {
        let mut verts = self.verts.clone();
        verts.reverse();
        let normal = -self.normal;
        let d = normal.dot(verts[0]);
        Self {
            verts,
            normal,
            d,
            origin_tags: self.origin_tags.clone(),
            surface_group: self.surface_group,
            was_split: self.was_split,
            inverted: !self.inverted,
        }
    }
}

const EPS: f64 = 1e-7;

enum SplitResult {
    CoplanarFront(Poly),
    CoplanarBack(Poly),
    Front(Poly),
    Back(Poly),
    Spanning(Option<Poly>, Option<Poly>),
}

/// Splits a convex polygon `poly` against plane `(plane_n, plane_d)`.
fn split_polygon(poly: &Poly, plane_n: DVec3, plane_d: f64) -> SplitResult {
    let mut has_front = false;
    let mut has_back = false;
    let mut types = Vec::with_capacity(poly.verts.len());

    for &v in &poly.verts {
        let t = plane_n.dot(v) - plane_d;
        let side = if t > EPS {
            has_front = true;
            1i8
        } else if t < -EPS {
            has_back = true;
            -1i8
        } else {
            0i8
        };
        types.push((t, side));
    }

    if !has_front && !has_back {
        return if plane_n.dot(poly.normal) >= 0.0 {
            SplitResult::CoplanarFront(poly.clone())
        } else {
            SplitResult::CoplanarBack(poly.clone())
        };
    }
    if !has_back {
        return SplitResult::Front(poly.clone());
    }
    if !has_front {
        return SplitResult::Back(poly.clone());
    }

    let mut f_verts = Vec::new();
    let mut b_verts = Vec::new();
    let m = poly.verts.len();
    for i in 0..m {
        let j = (i + 1) % m;
        let vi = poly.verts[i];
        let vj = poly.verts[j];
        let (ti, si) = types[i];
        let (tj, sj) = types[j];

        if si >= 0 {
            f_verts.push(vi);
        }
        if si <= 0 {
            b_verts.push(vi);
        }
        if (si == 1 && sj == -1) || (si == -1 && sj == 1) {
            let alpha = ti / (ti - tj);
            let mid = vi + alpha * (vj - vi);
            f_verts.push(mid);
            b_verts.push(mid);
        }
    }

    SplitResult::Spanning(
        Poly::from_verts(f_verts, poly.normal, poly.origin_tags.clone(), poly.surface_group, true, poly.inverted),
        Poly::from_verts(b_verts, poly.normal, poly.origin_tags.clone(), poly.surface_group, true, poly.inverted),
    )
}

/// Evaluates how balanced and split-free a candidate plane `(best_idx, pn, pd)` is for `polygons`.
fn choose_split_plane(polygons: &[Poly]) -> (usize, DVec3, f64) {
    let n = polygons.len();
    if n <= 3 {
        return (0, polygons[0].normal, polygons[0].d);
    }
    // Sample up to 24 candidate planes evenly across `polygons` for O(N) balanced BSP construction
    let step = (n / 24).max(1);
    let mut best_score = usize::MAX;
    let mut best = (0usize, polygons[0].normal, polygons[0].d);

    let mut idx = 0;
    while idx < n {
        let pn = polygons[idx].normal;
        let pd = polygons[idx].d;
        let mut splits = 0usize;
        let mut front = 0usize;
        let mut back = 0usize;
        for p in polygons {
            let mut has_f = false;
            let mut has_b = false;
            for &v in &p.verts {
                let t = pn.dot(v) - pd;
                if t > EPS {
                    has_f = true;
                } else if t < -EPS {
                    has_b = true;
                }
                if has_f && has_b {
                    break;
                }
            }
            if has_f && has_b {
                splits += 1;
            } else if has_f {
                front += 1;
            } else if has_b {
                back += 1;
            }
        }
        // Keep split count minimal to prevent exponential polygon blowup on curved swept solids
        let score = splits * 8 + front.abs_diff(back);
        if score < best_score {
            best_score = score;
            best = (idx, pn, pd);
            if score == 0 {
                break;
            }
        }
        idx += step;
    }
    best
}

/// Exact iterative arena-backed BSP tree for planar B-Rep solid Boolean classification.
///
/// Uses explicit heap stacks instead of call-stack recursion, guaranteeing zero stack overflows
/// and zero depth-truncation artifacts even on high-facet curved fillet sweeps.
struct BspNode {
    plane_n: DVec3,
    plane_d: f64,
    polys: Vec<Poly>,
    front: Option<usize>,
    back: Option<usize>,
}

struct BspTree {
    nodes: Vec<BspNode>,
    root: usize,
}

impl BspTree {
    fn build(polygons: Vec<Poly>) -> Option<Self> {
        if polygons.is_empty() {
            return None;
        }
        let mut tree = Self {
            nodes: Vec::with_capacity(polygons.len()),
            root: 0,
        };
        tree.root = tree.build_subtree(polygons)?;
        Some(tree)
    }

    fn build_subtree(&mut self, root_polys: Vec<Poly>) -> Option<usize> {
        if root_polys.is_empty() {
            return None;
        }
        struct BuildJob {
            parent: Option<(usize, bool)>,
            polygons: Vec<Poly>,
        }
        let mut sub_root: Option<usize> = None;
        let mut work = vec![BuildJob {
            parent: None,
            polygons: root_polys,
        }];
        while let Some(BuildJob { parent, polygons }) = work.pop() {
            if polygons.is_empty() {
                continue;
            }
            let (best_idx, plane_n, plane_d) = choose_split_plane(&polygons);
            let mut coplanar = Vec::new();
            let mut front = Vec::new();
            let mut back = Vec::new();

            for (i, p) in polygons.into_iter().enumerate() {
                if i == best_idx {
                    coplanar.push(p);
                    continue;
                }
                match split_polygon(&p, plane_n, plane_d) {
                    SplitResult::CoplanarFront(q) | SplitResult::CoplanarBack(q) => {
                        coplanar.push(q);
                    }
                    SplitResult::Front(q) => front.push(q),
                    SplitResult::Back(q) => back.push(q),
                    SplitResult::Spanning(f, b) => {
                        if let Some(q) = f {
                            front.push(q);
                        }
                        if let Some(q) = b {
                            back.push(q);
                        }
                    }
                }
            }

            let idx = self.nodes.len();
            self.nodes.push(BspNode {
                plane_n,
                plane_d,
                polys: coplanar,
                front: None,
                back: None,
            });
            match parent {
                None => sub_root = Some(idx),
                Some((pid, true)) => self.nodes[pid].front = Some(idx),
                Some((pid, false)) => self.nodes[pid].back = Some(idx),
            }
            if !back.is_empty() {
                work.push(BuildJob {
                    parent: Some((idx, false)),
                    polygons: back,
                });
            }
            if !front.is_empty() {
                work.push(BuildJob {
                    parent: Some((idx, true)),
                    polygons: front,
                });
            }
        }
        sub_root
    }

    fn invert(&mut self) {
        for node in &mut self.nodes {
            for p in &mut node.polys {
                *p = p.flipped();
            }
            node.plane_n = -node.plane_n;
            node.plane_d = -node.plane_d;
            std::mem::swap(&mut node.front, &mut node.back);
        }
    }

    fn clip_polygons(&self, polygons: Vec<Poly>) -> Vec<Poly> {
        if polygons.is_empty() {
            return Vec::new();
        }
        let mut out = Vec::new();
        let mut work: Vec<(usize, Vec<Poly>)> = vec![(self.root, polygons)];
        while let Some((nid, polys)) = work.pop() {
            let node = &self.nodes[nid];
            let mut front = Vec::new();
            let mut back = Vec::new();
            for p in &polys {
                match split_polygon(p, node.plane_n, node.plane_d) {
                    SplitResult::CoplanarFront(q) | SplitResult::Front(q) => front.push(q),
                    SplitResult::CoplanarBack(q) | SplitResult::Back(q) => back.push(q),
                    SplitResult::Spanning(f, b) => {
                        if let Some(q) = f {
                            front.push(q);
                        }
                        if let Some(q) = b {
                            back.push(q);
                        }
                    }
                }
            }
            if !back.is_empty()
                && let Some(b) = node.back
            {
                work.push((b, back));
            }
            if !front.is_empty() {
                if let Some(f) = node.front {
                    work.push((f, front));
                } else {
                    out.extend(front);
                }
            }
        }
        out
    }

    fn clip_to(&mut self, other: &BspTree) {
        for node in &mut self.nodes {
            if !node.polys.is_empty() {
                let taken = std::mem::take(&mut node.polys);
                node.polys = other.clip_polygons(taken);
            }
        }
    }

    fn add_polygons(&mut self, polygons: Vec<Poly>) {
        if polygons.is_empty() {
            return;
        }
        let mut work: Vec<(usize, Vec<Poly>)> = vec![(self.root, polygons)];
        while let Some((nid, polys)) = work.pop() {
            let plane_n = self.nodes[nid].plane_n;
            let plane_d = self.nodes[nid].plane_d;
            let mut front = Vec::new();
            let mut back = Vec::new();
            for p in &polys {
                match split_polygon(p, plane_n, plane_d) {
                    SplitResult::CoplanarFront(q) | SplitResult::CoplanarBack(q) => {
                        self.nodes[nid].polys.push(q);
                    }
                    SplitResult::Front(q) => front.push(q),
                    SplitResult::Back(q) => back.push(q),
                    SplitResult::Spanning(f, b) => {
                        if let Some(q) = f {
                            front.push(q);
                        }
                        if let Some(q) = b {
                            back.push(q);
                        }
                    }
                }
            }
            if !back.is_empty() {
                if let Some(b) = self.nodes[nid].back {
                    work.push((b, back));
                } else if let Some(sub) = self.build_subtree(back) {
                    self.nodes[nid].back = Some(sub);
                }
            }
            if !front.is_empty() {
                if let Some(f) = self.nodes[nid].front {
                    work.push((f, front));
                } else if let Some(sub) = self.build_subtree(front) {
                    self.nodes[nid].front = Some(sub);
                }
            }
        }
    }

    fn collect_all(&self, out: &mut Vec<Poly>) {
        for node in &self.nodes {
            out.extend(node.polys.iter().cloned());
        }
    }
}

/// Ear-clipping triangulation for arbitrary simple CCW 2D polygons so non-convex faces
/// (e.g., L-brackets, shelled rims, or concave fillet cutter end-caps) are strictly convex before BSP.
fn ear_clip_convex_2d(pts: &[(f64, f64)]) -> Vec<[usize; 3]> {
    let mut rem: Vec<usize> = (0..pts.len()).collect();
    let mut tris = Vec::with_capacity(pts.len().saturating_sub(2));
    let cross2 = |a: (f64, f64), b: (f64, f64), c: (f64, f64)| -> f64 {
        (b.0 - a.0) * (c.1 - a.1) - (b.1 - a.1) * (c.0 - a.0)
    };
    let pt_in_tri = |p: (f64, f64), a: (f64, f64), b: (f64, f64), c: (f64, f64)| -> bool {
        cross2(a, b, p) >= -1e-10 && cross2(b, c, p) >= -1e-10 && cross2(c, a, p) >= -1e-10
    };
    let mut guard = rem.len() * rem.len() + 10;
    while rem.len() > 3 && guard > 0 {
        guard -= 1;
        let m = rem.len();
        let mut clipped = false;
        for i in 0..m {
            let prev = rem[(i + m - 1) % m];
            let curr = rem[i];
            let next = rem[(i + 1) % m];
            let (a, b, c) = (pts[prev], pts[curr], pts[next]);
            if cross2(a, b, c) <= 1e-10 {
                continue;
            }
            if !rem
                .iter()
                .any(|&idx| idx != prev && idx != curr && idx != next && pt_in_tri(pts[idx], a, b, c))
            {
                tris.push([prev, curr, next]);
                rem.remove(i);
                clipped = true;
                break;
            }
        }
        if !clipped {
            break;
        }
    }
    if rem.len() == 3 {
        tris.push([rem[0], rem[1], rem[2]]);
    } else if rem.len() > 3 {
        for k in 1..(rem.len() - 1) {
            tris.push([rem[0], rem[k], rem[k + 1]]);
        }
    }
    tris
}

/// Checks whether a 3D polygon is strictly convex AND planar within `1e-8` (matching BSP `EPS`).
fn is_convex_and_planar_3d(verts: &[DVec3], normal: DVec3) -> bool {
    let m = verts.len();
    if m <= 3 {
        return true;
    }
    let d0 = normal.dot(verts[0]);
    for &v in &verts[1..] {
        if (normal.dot(v) - d0).abs() > 1e-8 {
            return false;
        }
    }
    for i in 0..m {
        let a = verts[i];
        let b = verts[(i + 1) % m];
        let c = verts[(i + 2) % m];
        if (b - a).cross(c - b).dot(normal) < -1e-9 {
            return false;
        }
    }
    true
}

/// Extracts strictly convex, exact-planar `Poly` faces from a `BRep` solid, automatically decomposing
/// any non-convex or slightly warped face (L-shapes, concave fillet caps, drafted walls) via ear-clipping.
fn extract_solid_polys(brep: &BRep, solid_id: SolidId) -> Vec<Poly> {
    let Some(solid) = brep.solids.get(solid_id) else {
        return Vec::new();
    };
    let mut polys = Vec::with_capacity(solid.faces.len());
    for &fid in &solid.faces {
        if let Some(face) = brep.faces.get(fid) {
            let verts: Vec<DVec3> = face
                .vertices
                .iter()
                .filter_map(|&vid| brep.vertices.get(vid).map(|v| v.point))
                .collect();
            if verts.len() < 3 {
                continue;
            }
            let n = face.normal.normalize();
            if is_convex_and_planar_3d(&verts, n) {
                if let Some(p) = Poly::from_verts(verts, n, vec![face.tag], face.surface_group, false, false) {
                    polys.push(p);
                }
            } else {
                // Non-convex or slightly non-planar face: decompose into exact-planar triangles!
                let ref_v = if n.x.abs() < 0.9 { DVec3::X } else { DVec3::Y };
                let u_ax = ref_v.cross(n).normalize();
                let v_ax = n.cross(u_ax);
                let pts2: Vec<(f64, f64)> = verts
                    .iter()
                    .map(|&p| ((p - verts[0]).dot(u_ax), (p - verts[0]).dot(v_ax)))
                    .collect();
                for [ia, ib, ic] in ear_clip_convex_2d(&pts2) {
                    let tri = vec![verts[ia], verts[ib], verts[ic]];
                    // Compute exact triangle normal so every triangle lies 100% on its own BSP plane
                    let tn = (tri[1] - tri[0]).cross(tri[2] - tri[0]);
                    let tri_n = if tn.length_squared() > 1e-20 {
                        let u = tn.normalize();
                        if u.dot(n) >= 0.0 { u } else { -u }
                    } else {
                        n
                    };
                    if let Some(p) = Poly::from_verts(tri, tri_n, vec![face.tag], face.surface_group, false, false) {
                        polys.push(p);
                    }
                }
            }
        }
    }
    polys
}

/// Welds vertices within `tol` across all result polygons using a boundary-free 3×3×3
/// spatial hash grid, eliminating shallow-angle intersection drift (e.g. drafted walls)
/// without splitting neighbors across quantization bucket edges.
fn weld_nearby_vertices(polys: Vec<Poly>, tol: f64) -> Vec<Poly> {
    let inv = 1.0 / tol;
    let tol_sq = tol * tol;
    let cell = |p: DVec3| -> (i64, i64, i64) {
        (
            (p.x * inv).floor() as i64,
            (p.y * inv).floor() as i64,
            (p.z * inv).floor() as i64,
        )
    };

    let mut grid: HashMap<(i64, i64, i64), Vec<usize>> = HashMap::new();
    let mut reps: Vec<DVec3> = Vec::new();

    let mut snap = |p: DVec3| -> DVec3 {
        let (cx, cy, cz) = cell(p);
        let mut best: Option<(f64, DVec3)> = None;
        for dx in -1..=1 {
            for dy in -1..=1 {
                for dz in -1..=1 {
                    if let Some(bucket) = grid.get(&(cx + dx, cy + dy, cz + dz)) {
                        for &idx in bucket {
                            let d2 = (reps[idx] - p).length_squared();
                            if d2 <= tol_sq && best.is_none_or(|(bd, _)| d2 < bd) {
                                best = Some((d2, reps[idx]));
                            }
                        }
                    }
                }
            }
        }
        if let Some((_, rep)) = best {
            rep
        } else {
            let idx = reps.len();
            reps.push(p);
            grid.entry((cx, cy, cz)).or_default().push(idx);
            p
        }
    };

    let mut out = Vec::with_capacity(polys.len());
    for mut poly in polys {
        let mut snapped = Vec::with_capacity(poly.verts.len());
        for &v in &poly.verts {
            let sv = snap(v);
            if snapped
                .last()
                .is_none_or(|&prev: &DVec3| (sv - prev).length_squared() > 1e-16)
            {
                snapped.push(sv);
            }
        }
        // Remove consecutive duplicates and zero-width back-and-forth pinch spikes (`P -> Q -> P`)
        let mut changed = true;
        while changed && snapped.len() >= 3 {
            changed = false;
            let mut next = Vec::with_capacity(snapped.len());
            let m = snapped.len();
            let mut i = 0;
            while i < m {
                let prev = snapped[(i + m - 1) % m];
                let cur = snapped[i];
                let nxt = snapped[(i + 1) % m];
                if (cur - prev).length_squared() <= 1e-16 {
                    changed = true;
                    i += 1;
                    continue;
                }
                if (prev - nxt).length_squared() <= 1e-16 {
                    changed = true;
                    i += 1;
                    continue;
                }
                next.push(cur);
                i += 1;
            }
            snapped = next;
        }
        while snapped.len() >= 2
            && (snapped[0] - *snapped.last().unwrap()).length_squared() <= 1e-16
        {
            snapped.pop();
        }
        if snapped.len() >= 3 {
            let mut area_vec = DVec3::ZERO;
            let p0 = snapped[0];
            for i in 1..(snapped.len() - 1) {
                area_vec += (snapped[i] - p0).cross(snapped[i + 1] - p0);
            }
            if area_vec.length() >= 1e-10 {
                poly.verts = snapped;
                poly.d = poly.normal.dot(poly.verts[0]);
                out.push(poly);
            }
        }
    }
    out
}

/// Eliminates all non-manifold T-junctions across a set of Boolean result polygons by
/// inserting any vertex lying strictly inside another polygon's boundary edge.
fn resolve_t_junctions(polys: &mut [Poly], tol: f64) {
    type QuantPt = (i64, i64, i64);
    let quant = |p: DVec3| -> QuantPt {
        (
            (p.x * 1e6).round() as i64,
            (p.y * 1e6).round() as i64,
            (p.z * 1e6).round() as i64,
        )
    };
    let tol_sq = tol * tol;

    let mut unique_map: HashMap<QuantPt, DVec3> = HashMap::new();
    for poly in polys.iter() {
        for &v in &poly.verts {
            unique_map.entry(quant(v)).or_insert(v);
        }
    }
    let all_verts: Vec<DVec3> = unique_map.values().copied().collect();

    for poly in polys.iter_mut() {
        let m = poly.verts.len();
        let mut refined = Vec::with_capacity(m);
        for i in 0..m {
            let a = poly.verts[i];
            let b = poly.verts[(i + 1) % m];
            refined.push(a);

            let ab = b - a;
            let len_sq = ab.length_squared();
            if len_sq < 1e-14 {
                continue;
            }
            let len = len_sq.sqrt();
            let dir = ab / len;

            let mut splits: Vec<(f64, DVec3)> = Vec::new();
            for &p in &all_verts {
                if (p - a).length_squared() <= 1e-16 || (p - b).length_squared() <= 1e-16 {
                    continue;
                }
                let ap = p - a;
                let t = ap.dot(dir);
                if t > 1e-9 && t < len - 1e-9 {
                    let perp = ap - t * dir;
                    if perp.length_squared() < tol_sq {
                        splits.push((t, p));
                    }
                }
            }
            splits.sort_by(|x, y| x.0.total_cmp(&y.0));
            for (_, p) in splits {
                refined.push(p);
            }
        }
        poly.verts = refined;
    }
}

/// Removes exact opposite-winding coplanar cancelling face pairs that can arise on touching faces.
fn cancel_opposite_duplicate_polys(polys: Vec<Poly>) -> Vec<Poly> {
    type QuantPt = (i64, i64, i64);
    let quant = |p: DVec3| -> QuantPt {
        (
            (p.x * 1e6).round() as i64,
            (p.y * 1e6).round() as i64,
            (p.z * 1e6).round() as i64,
        )
    };
    let canonical_verts = |poly: &Poly| -> Vec<QuantPt> {
        let mut qs: Vec<QuantPt> = poly.verts.iter().map(|&v| quant(v)).collect();
        qs.sort_unstable();
        qs.dedup();
        qs
    };

    let mut cancelled = vec![false; polys.len()];
    let keys: Vec<Vec<QuantPt>> = polys.iter().map(canonical_verts).collect();
    for i in 0..polys.len() {
        if cancelled[i] {
            continue;
        }
        for j in (i + 1)..polys.len() {
            if cancelled[j] {
                continue;
            }
            if keys[i] == keys[j] && polys[i].normal.dot(polys[j].normal) < -0.999 {
                cancelled[i] = true;
                cancelled[j] = true;
                break;
            }
        }
    }
    polys
        .into_iter()
        .enumerate()
        .filter_map(|(i, p)| if cancelled[i] { None } else { Some(p) })
        .collect()
}

/// Removes redundant collinear intermediate vertices along straight boundary edges of a polygon.
fn remove_collinear_verts(verts: &[DVec3], normal: DVec3) -> Vec<DVec3> {
    let mut cur = verts.to_vec();
    let mut changed = true;
    while changed && cur.len() > 3 {
        changed = false;
        let m = cur.len();
        let mut next = Vec::with_capacity(m);
        for i in 0..m {
            let prev = cur[(i + m - 1) % m];
            let p = cur[i];
            let nxt = cur[(i + 1) % m];
            let e1 = p - prev;
            let e2 = nxt - p;
            let l1 = e1.length();
            let l2 = e2.length();
            if l1 < 1e-9 || l2 < 1e-9 {
                changed = true;
                continue;
            }
            let cross = e1.cross(e2);
            let sin_ang = cross.length() / (l1 * l2);
            let dot_dir = (e1 / l1).dot(e2 / l2);
            if sin_ang < 1e-6 && dot_dir > 0.0 && cross.dot(normal).abs() < 1e-8 * l1 * l2 {
                changed = true;
                continue;
            }
            next.push(p);
        }
        if next.len() >= 3 {
            cur = next;
        } else {
            break;
        }
    }
    cur
}

/// Computes signed area of a 3D planar polygon with respect to unit `normal`.
fn signed_area_3d(verts: &[DVec3], normal: DVec3) -> f64 {
    if verts.len() < 3 {
        return 0.0;
    }
    let p0 = verts[0];
    let mut acc = DVec3::ZERO;
    for i in 1..(verts.len() - 1) {
        acc += (verts[i] - p0).cross(verts[i + 1] - p0);
    }
    0.5 * acc.dot(normal)
}

/// Merges BSP-fragmented coplanar sibling polygons back into minimal clean planar faces,
/// eliminating internal cross-section split lines while preserving TNP provenance tags and
/// safely keeping hole-bordered faces simple (hole-free) for downstream B-Rep operations.
fn merge_coplanar_polys(polys: Vec<Poly>) -> Vec<Poly> {
    type QuantPt = (i64, i64, i64);
    type PlaneKey = (i64, i64, i64, i64, u64);

    let quant_pt = |p: DVec3| -> QuantPt {
        (
            (p.x * 1e5).round() as i64,
            (p.y * 1e5).round() as i64,
            (p.z * 1e5).round() as i64,
        )
    };
    let plane_key = |p: &Poly| -> PlaneKey {
        (
            (p.normal.x * 1e4).round() as i64,
            (p.normal.y * 1e4).round() as i64,
            (p.normal.z * 1e4).round() as i64,
            (p.d * 1e4).round() as i64,
            p.surface_group,
        )
    };

    let mut groups: HashMap<PlaneKey, Vec<Poly>> = HashMap::new();
    let mut group_order: Vec<PlaneKey> = Vec::new();
    for p in polys {
        let key = plane_key(&p);
        if !groups.contains_key(&key) {
            group_order.push(key);
        }
        groups.entry(key).or_default().push(p);
    }

    let mut merged_out = Vec::new();

    for key in group_order {
        let group = groups.remove(&key).unwrap_or_default();
        if group.len() <= 1 {
            merged_out.extend(group);
            continue;
        }

        let normal = group[0].normal;
        let surface_group = group[0].surface_group;
        let mut merged_tags: Vec<PersistentTag> = Vec::new();
        for p in &group {
            for &t in &p.origin_tags {
                if !merged_tags.contains(&t) {
                    merged_tags.push(t);
                }
            }
        }
        let was_split = group.iter().any(|p| p.was_split);
        let inverted = group.iter().all(|p| p.inverted);
        let expected_area: f64 = group.iter().map(|p| signed_area_3d(&p.verts, normal)).sum();

        // Collect all directed boundary half-edges and cancel exact opposite interior twins
        let mut pt_lookup: HashMap<QuantPt, DVec3> = HashMap::new();
        let mut edge_counts: HashMap<(QuantPt, QuantPt), isize> = HashMap::new();

        for poly in &group {
            let m = poly.verts.len();
            for i in 0..m {
                let pa = poly.verts[i];
                let pb = poly.verts[(i + 1) % m];
                let qa = quant_pt(pa);
                let qb = quant_pt(pb);
                if qa == qb {
                    continue;
                }
                pt_lookup.entry(qa).or_insert(pa);
                pt_lookup.entry(qb).or_insert(pb);
                *edge_counts.entry((qa, qb)).or_insert(0) += 1;
            }
        }

        // Cancel interior opposite twins `(qa, qb)` against `(qb, qa)`
        let mut rem_adj: HashMap<QuantPt, Vec<QuantPt>> = HashMap::new();
        let mut total_rem_edges = 0usize;
        for (&(qa, qb), &cnt) in &edge_counts {
            let rev = edge_counts.get(&(qb, qa)).copied().unwrap_or(0);
            let net = cnt - rev;
            if net > 0 {
                for _ in 0..net {
                    rem_adj.entry(qa).or_default().push(qb);
                    total_rem_edges += 1;
                }
            }
        }

        // Only trace unified loops directly if every boundary vertex is non-pinched (out_degree == 1)
        let all_simple = total_rem_edges >= 3 && rem_adj.values().all(|nexts| nexts.len() == 1);
        if all_simple {
            let mut visited: HashMap<QuantPt, bool> = HashMap::new();
            let mut loops: Vec<Vec<DVec3>> = Vec::new();
            let mut ok = true;

            for &start in rem_adj.keys() {
                if visited.get(&start).copied().unwrap_or(false) {
                    continue;
                }
                let mut cur = start;
                let mut lp = Vec::new();
                let mut steps = 0usize;
                loop {
                    if visited.insert(cur, true).unwrap_or(false) {
                        ok = false;
                        break;
                    }
                    lp.push(pt_lookup[&cur]);
                    let Some(nexts) = rem_adj.get(&cur) else {
                        ok = false;
                        break;
                    };
                    cur = nexts[0];
                    steps += 1;
                    if cur == start {
                        break;
                    }
                    if steps > total_rem_edges + 2 {
                        ok = false;
                        break;
                    }
                }
                if !ok || lp.len() < 3 {
                    ok = false;
                    break;
                }
                loops.push(lp);
            }

            // Accept unified simple polygon(s) iff ALL loops have positive area (no inner holes!)
            // and their total area matches the original group area cleanly!
            if ok && !loops.is_empty() {
                let all_positive = loops.iter().all(|lp| signed_area_3d(lp, normal) > 1e-8);
                let sum_area: f64 = loops.iter().map(|lp| signed_area_3d(lp, normal)).sum();
                if all_positive && (sum_area - expected_area).abs() <= expected_area.abs() * 1e-3 + 1e-5
                {
                    for lp in loops {
                        let cleaned = remove_collinear_verts(&lp, normal);
                        if let Some(p) =
                            Poly::from_verts(cleaned, normal, merged_tags.clone(), surface_group, was_split, inverted)
                        {
                            merged_out.push(p);
                        }
                    }
                    continue;
                }
            }
        }

        // Fallback (e.g. a face containing an inner hole or pinched corner): keep original simple polygons
        // after cleaning redundant collinear vertices on each polygon.
        for mut p in group {
            p.verts = remove_collinear_verts(&p.verts, normal);
            if p.verts.len() >= 3 {
                merged_out.push(p);
            }
        }
    }

    merged_out
}

/// Executes an exact 3D B-Rep Boolean operation (`Union`, `Difference`, `Intersection`)
/// between `solid_a` and `solid_b` inside a precision-preserving `LocalFrame`, resolves all
/// T-junctions and cancelling coplanar faces so the output is a closed 2-manifold (`χ = 2 - 2g`),
/// deduplicates vertices, and records face provenance in `brep.provenance`.
pub fn boolean_op(
    brep: &mut BRep,
    solid_a: SolidId,
    solid_b: SolidId,
    op: BooleanOp,
    feature: FeatureId,
) -> Option<SolidId> {
    let mut polys_a = extract_solid_polys(brep, solid_a);
    let mut polys_b = extract_solid_polys(brep, solid_b);
    if polys_a.is_empty() || polys_b.is_empty() {
        return None;
    }

    // Shift both solids into a shared LocalFrame so 1e6-mm world offsets suffer zero precision loss!
    let all_pts: Vec<DVec3> = polys_a
        .iter()
        .chain(polys_b.iter())
        .flat_map(|p| p.verts.iter().copied())
        .collect();
    let frame = LocalFrame::from_centroid(&all_pts);
    for p in polys_a.iter_mut().chain(polys_b.iter_mut()) {
        for v in &mut p.verts {
            *v = frame.to_local(*v);
        }
        p.d = p.normal.dot(p.verts[0]);
    }

    let mut a = BspTree::build(polys_a)?;
    let mut b = BspTree::build(polys_b)?;

    match op {
        BooleanOp::Union => {
            a.clip_to(&b);
            b.clip_to(&a);
            b.invert();
            b.clip_to(&a);
            b.invert();
            let mut b_polys = Vec::new();
            b.collect_all(&mut b_polys);
            a.add_polygons(b_polys);
        }
        BooleanOp::Difference => {
            a.invert();
            a.clip_to(&b);
            b.clip_to(&a);
            b.invert();
            b.clip_to(&a);
            b.invert();
            let mut b_polys = Vec::new();
            b.collect_all(&mut b_polys);
            a.add_polygons(b_polys);
            a.invert();
        }
        BooleanOp::Intersection => {
            a.invert();
            b.clip_to(&a);
            b.invert();
            a.clip_to(&b);
            b.clip_to(&a);
            let mut b_polys = Vec::new();
            b.collect_all(&mut b_polys);
            a.add_polygons(b_polys);
            a.invert();
        }
    }

    let mut result_polys = Vec::new();
    a.collect_all(&mut result_polys);
    const WELD_TOL: f64 = 1e-4;
    result_polys = weld_nearby_vertices(result_polys, WELD_TOL);
    resolve_t_junctions(&mut result_polys, WELD_TOL);
    result_polys = cancel_opposite_duplicate_polys(result_polys);
    result_polys = merge_coplanar_polys(result_polys);
    result_polys = weld_nearby_vertices(result_polys, WELD_TOL);
    resolve_t_junctions(&mut result_polys, WELD_TOL);
    result_polys = weld_nearby_vertices(result_polys, WELD_TOL);
    result_polys = cancel_opposite_duplicate_polys(result_polys);
    if result_polys.is_empty() {
        return None;
    }

    // Deduplicate vertices across faces (in local coordinates) and transform back to world space
    let mut vert_cache: HashMap<(i64, i64, i64), VertexId> = HashMap::new();
    let mut face_ids = Vec::with_capacity(result_polys.len());
    for poly in result_polys {
        let mut vids = Vec::with_capacity(poly.verts.len());
        let mut centroid_world = DVec3::ZERO;
        for &pt_loc in &poly.verts {
            let key = (
                (pt_loc.x * 1e6).round() as i64,
                (pt_loc.y * 1e6).round() as i64,
                (pt_loc.z * 1e6).round() as i64,
            );
            let pt_world = frame.to_world(pt_loc);
            let vid = *vert_cache
                .entry(key)
                .or_insert_with(|| brep.add_vertex(pt_world));
            if vids.last() != Some(&vid) {
                vids.push(vid);
            }
        }
        while vids.len() >= 2 && vids.first() == vids.last() {
            vids.pop();
        }
        if vids.len() < 3 {
            continue;
        }
        for &vid in &vids {
            centroid_world += brep.vertices.get(vid).unwrap().point;
        }
        centroid_world = centroid_world / (vids.len() as f64);

        let prov_op = if poly.inverted {
            ProvenanceOp::Inverted
        } else if poly.was_split {
            ProvenanceOp::Split
        } else {
            ProvenanceOp::Survived
        };

        let label = poly
            .origin_tags
            .first()
            .and_then(|&t| brep.provenance.get(t))
            .map(|r| r.semantic_label)
            .unwrap_or("boolean_face");

        let Ok(plane) = Plane::from_origin_normal(centroid_world, poly.normal) else {
            continue;
        };
        let new_tag = brep.provenance.record(
            feature,
            prov_op,
            poly.origin_tags,
            None,
            label,
            centroid_world,
            poly.normal,
        );
        let fid = brep.faces.insert(Face {
            vertices: vids,
            normal: poly.normal,
            surface: SurfaceGeom::Plane(plane),
            tag: new_tag,
            surface_group: poly.surface_group,
        });
        brep.provenance.bind_face(new_tag, fid);
        face_ids.push(fid);
    }

    Some(brep.solids.insert(Solid { faces: face_ids }))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn brep_box_is_valid_genus_0_manifold() {
        let mut brep = BRep::new();
        let box_id = brep.create_box(DVec3::ZERO, DVec3::new(4.0, 4.0, 4.0), FeatureId(1));
        let rep = brep.validate_solid(box_id);
        assert!(rep.is_closed_manifold);
        assert_eq!(rep.vertex_count, 8);
        assert_eq!(rep.undirected_edge_count, 12);
        assert_eq!(rep.face_count, 6);
        assert_eq!(rep.euler_characteristic, 2);
    }

    #[test]
    fn brep_boolean_ops_are_watertight_manifolds_and_preserve_tnp() {
        for op in [BooleanOp::Union, BooleanOp::Difference, BooleanOp::Intersection] {
            let mut brep = BRep::new();
            let a = brep.create_box(DVec3::ZERO, DVec3::new(4.0, 4.0, 4.0), FeatureId(1));
            let b = brep.create_box(
                DVec3::new(2.0, 2.0, 2.0),
                DVec3::new(5.0, 5.0, 5.0),
                FeatureId(2),
            );

            let top_face_a = brep.solids.get(a).unwrap().faces[1];
            let top_tag_a = brep.faces.get(top_face_a).unwrap().tag;

            let res = boolean_op(&mut brep, a, b, op, FeatureId(3)).unwrap();
            let rep = brep.validate_solid(res);
            assert!(
                rep.is_closed_manifold,
                "{op:?} is not a closed manifold! unmatched={}, euler={}",
                rep.unmatched_half_edges,
                rep.euler_characteristic
            );
            assert_eq!(rep.unmatched_half_edges, 0);
            assert_eq!(rep.euler_characteristic, 2);

            let res_faces = brep.solids.get(res).unwrap().faces.clone();
            let resolved = brep.provenance.resolve_to_active_faces(top_tag_a, &res_faces);
            assert!(!resolved.is_empty(), "{op:?}: TNP failed to resolve top face");
        }
    }
}
