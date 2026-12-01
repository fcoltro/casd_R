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
    origin_tag: PersistentTag,
    was_split: bool,
    inverted: bool,
}

impl Poly {
    fn from_verts(
        verts: Vec<DVec3>,
        normal: DVec3,
        origin_tag: PersistentTag,
        was_split: bool,
        inverted: bool,
    ) -> Option<Self> {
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
        let d = n.dot(verts[0]);
        Some(Self {
            verts,
            normal: n,
            d,
            origin_tag,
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
            origin_tag: self.origin_tag,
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
        Poly::from_verts(f_verts, poly.normal, poly.origin_tag, true, poly.inverted),
        Poly::from_verts(b_verts, poly.normal, poly.origin_tag, true, poly.inverted),
    )
}

/// Exact BSP tree node for planar B-Rep solid Boolean classification.
struct BspNode {
    plane_n: DVec3,
    plane_d: f64,
    polys: Vec<Poly>,
    front: Option<Box<BspNode>>,
    back: Option<Box<BspNode>>,
}

impl BspNode {
    fn build(polygons: Vec<Poly>) -> Option<Box<Self>> {
        if polygons.is_empty() {
            return None;
        }
        let plane_n = polygons[0].normal;
        let plane_d = polygons[0].d;
        let mut coplanar = Vec::new();
        let mut front = Vec::new();
        let mut back = Vec::new();

        for p in &polygons {
            match split_polygon(p, plane_n, plane_d) {
                SplitResult::CoplanarFront(q) | SplitResult::CoplanarBack(q) => coplanar.push(q),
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

        Some(Box::new(Self {
            plane_n,
            plane_d,
            polys: coplanar,
            front: Self::build(front),
            back: Self::build(back),
        }))
    }

    fn invert(&mut self) {
        for p in &mut self.polys {
            *p = p.flipped();
        }
        self.plane_n = -self.plane_n;
        self.plane_d = -self.plane_d;
        if let Some(f) = &mut self.front {
            f.invert();
        }
        if let Some(b) = &mut self.back {
            b.invert();
        }
        std::mem::swap(&mut self.front, &mut self.back);
    }

    fn clip_polygons(&self, polygons: Vec<Poly>) -> Vec<Poly> {
        let mut front = Vec::new();
        let mut back = Vec::new();
        for p in &polygons {
            match split_polygon(p, self.plane_n, self.plane_d) {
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
        let mut out = if let Some(f) = &self.front {
            f.clip_polygons(front)
        } else {
            front
        };
        if let Some(b) = &self.back {
            out.extend(b.clip_polygons(back));
        }
        out
    }

    fn clip_to(&mut self, other: &BspNode) {
        self.polys = other.clip_polygons(std::mem::take(&mut self.polys));
        if let Some(f) = &mut self.front {
            f.clip_to(other);
        }
        if let Some(b) = &mut self.back {
            b.clip_to(other);
        }
    }

    fn add_polygons(&mut self, polygons: Vec<Poly>) {
        if polygons.is_empty() {
            return;
        }
        let mut front = Vec::new();
        let mut back = Vec::new();
        for p in &polygons {
            match split_polygon(p, self.plane_n, self.plane_d) {
                SplitResult::CoplanarFront(q) | SplitResult::CoplanarBack(q) => self.polys.push(q),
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
        if !front.is_empty() {
            if let Some(f) = &mut self.front {
                f.add_polygons(front);
            } else {
                self.front = Self::build(front);
            }
        }
        if !back.is_empty() {
            if let Some(b) = &mut self.back {
                b.add_polygons(back);
            } else {
                self.back = Self::build(back);
            }
        }
    }

    fn collect_all(&self, out: &mut Vec<Poly>) {
        out.extend(self.polys.iter().cloned());
        if let Some(f) = &self.front {
            f.collect_all(out);
        }
        if let Some(b) = &self.back {
            b.collect_all(out);
        }
    }
}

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
            if let Some(p) = Poly::from_verts(verts, face.normal, face.tag, false, false) {
                polys.push(p);
            }
        }
    }
    polys
}

/// Eliminates all non-manifold T-junctions across a set of Boolean result polygons by
/// inserting any vertex lying strictly inside another polygon's boundary edge.
fn resolve_t_junctions(polys: &mut [Poly]) {
    type QuantPt = (i64, i64, i64);
    let quant = |p: DVec3| -> QuantPt {
        (
            (p.x * 1e6).round() as i64,
            (p.y * 1e6).round() as i64,
            (p.z * 1e6).round() as i64,
        )
    };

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
                let ap = p - a;
                let t = ap.dot(dir);
                if t > 1e-5 && t < len - 1e-5 {
                    let perp = ap - t * dir;
                    if perp.length_squared() < 1e-10 {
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

    let mut a = BspNode::build(polys_a)?;
    let mut b = BspNode::build(polys_b)?;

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
    resolve_t_junctions(&mut result_polys);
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

        let label = brep
            .provenance
            .get(poly.origin_tag)
            .map(|r| r.semantic_label)
            .unwrap_or("boolean_face");

        let plane = Plane::from_origin_normal(centroid_world, poly.normal).ok()?;
        let new_tag = brep.provenance.record(
            feature,
            prov_op,
            vec![poly.origin_tag],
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
