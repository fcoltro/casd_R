use std::collections::{HashMap, HashSet, VecDeque};

use kernel_math::DVec3;

use crate::arena::{FaceId, FeatureId, SolidId};
use crate::topology::BRep;

/// Stable persistent identifier for a topological face across feature rebuilds & Booleans.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub struct PersistentTag(pub u64);

/// How a topological entity was derived from its parent(s).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ProvenanceOp {
    Created,
    Survived,
    Split,
    Inverted,
}

/// Strategy by which a persistent face or edge reference resolved on a rebuilt solid.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ResolutionMethod {
    /// Resolved by exact `PersistentTag` match in `ProvenanceDag`.
    ExactTag,
    /// Resolved through `ProvenanceDag` ancestry across Boolean splits, imprints, or inversions.
    ProvenanceDescendant,
    /// Resolved via semantic label + scale-invariant normalized geometry after upstream regeneration.
    SemanticGeometric,
    /// Legacy feature without captured persistent refs fell back to raw array index.
    FallbackIndex,
    /// Entity no longer exists or fell below geometric confidence threshold.
    Unresolved,
}

impl ResolutionMethod {
    pub fn label(self) -> &'static str {
        match self {
            Self::ExactTag => "Exact DAG",
            Self::ProvenanceDescendant => "DAG Split",
            Self::SemanticGeometric => "Semantic+Geo",
            Self::FallbackIndex => "Legacy Index",
            Self::Unresolved => "Unresolved",
        }
    }

    pub fn is_resolved(self) -> bool {
        !matches!(self, Self::Unresolved)
    }
}

/// Scale-invariant persistent topological reference to a B-Rep face.
#[derive(Debug, Clone, PartialEq)]
pub struct PersistentFaceRef {
    pub origin_tag: PersistentTag,
    pub semantic_label: String,
    pub feature_id: u64,
    pub normal: DVec3,
    /// Centroid normalized into `[0, 1]^3` of the solid's AABB (survives parametric scaling).
    pub rel_centroid: DVec3,
    pub abs_centroid: DVec3,
    pub fallback_index: usize,
}

/// Scale-invariant persistent topological reference to a B-Rep edge, defined canonically as the
/// intersection of its two adjacent persistent faces `{face_a, face_b}` plus normalized midpoint
/// and tangent direction.
#[derive(Debug, Clone, PartialEq)]
pub struct PersistentEdgeRef {
    pub face_a: PersistentFaceRef,
    pub face_b: PersistentFaceRef,
    /// Midpoint normalized into `[0, 1]^3` of the solid's AABB (survives parametric scaling).
    pub rel_midpoint: DVec3,
    pub abs_midpoint: DVec3,
    pub direction: DVec3,
    pub is_convex: bool,
    pub fallback_index: usize,
}

/// Resolution outcome for a `PersistentFaceRef` against a rebuilt solid.
#[derive(Debug, Clone)]
pub struct FaceResolution {
    pub face_index: Option<usize>,
    pub face_id: Option<FaceId>,
    pub method: ResolutionMethod,
    pub confidence: f64,
    /// All surviving face indices when an upstream Boolean/imprint split the face into pieces.
    pub split_indices: Vec<usize>,
}

/// Resolution outcome for a `PersistentEdgeRef` against a rebuilt solid.
#[derive(Debug, Clone)]
pub struct EdgeResolution {
    pub edge_index: Option<usize>,
    pub method: ResolutionMethod,
    pub confidence: f64,
    /// All surviving split edge indices sharing the same adjacent persistent face pair.
    pub matched_indices: Vec<usize>,
}

/// Immutable provenance node recorded in the Topological Naming DAG.
#[derive(Debug, Clone)]
pub struct ProvenanceRecord {
    pub tag: PersistentTag,
    pub feature: FeatureId,
    pub op: ProvenanceOp,
    pub parents: Vec<PersistentTag>,
    pub face_id: Option<FaceId>,
    pub semantic_label: &'static str,
    pub centroid: DVec3,
    pub normal: DVec3,
}

/// Built-in Topological Naming Problem (TNP) Provenance DAG.
///
/// Tracks the complete ancestry of every face across feature creations, Boolean splits,
/// and inversions so downstream references to an upstream `PersistentTag` automatically
/// resolve to all surviving/split descendant `FaceId`s in any newer solid.
#[derive(Debug, Clone, Default)]
pub struct ProvenanceDag {
    next_tag: u64,
    records: HashMap<PersistentTag, ProvenanceRecord>,
    children: HashMap<PersistentTag, Vec<PersistentTag>>,
}

impl ProvenanceDag {
    pub fn new() -> Self {
        Self::default()
    }

    /// Allocates a new `PersistentTag` and records its creation/derivation in the DAG.
    #[allow(clippy::too_many_arguments)]
    pub fn record(
        &mut self,
        feature: FeatureId,
        op: ProvenanceOp,
        parents: Vec<PersistentTag>,
        face_id: Option<FaceId>,
        semantic_label: &'static str,
        centroid: DVec3,
        normal: DVec3,
    ) -> PersistentTag {
        self.next_tag += 1;
        let tag = PersistentTag(self.next_tag);
        for &p in &parents {
            self.children.entry(p).or_default().push(tag);
        }
        self.records.insert(
            tag,
            ProvenanceRecord {
                tag,
                feature,
                op,
                parents,
                face_id,
                semantic_label,
                centroid,
                normal,
            },
        );
        tag
    }

    pub fn get(&self, tag: PersistentTag) -> Option<&ProvenanceRecord> {
        self.records.get(&tag)
    }

    /// Iterates over all provenance records currently stored in the DAG.
    pub fn all_records(&self) -> impl Iterator<Item = &ProvenanceRecord> {
        self.records.values()
    }

    /// Binds a newly allocated `FaceId` directly onto an existing provenance record.
    pub fn bind_face(&mut self, tag: PersistentTag, face_id: FaceId) {
        if let Some(rec) = self.records.get_mut(&tag) {
            rec.face_id = Some(face_id);
        }
    }

    /// Resolves an upstream `PersistentTag` to all descendant `FaceId`s currently present
    /// in `active_faces` (handles unchanged faces, split faces, and multi-step Boolean chains).
    pub fn resolve_to_active_faces(
        &self,
        origin_tag: PersistentTag,
        active_faces: &[FaceId],
    ) -> Vec<FaceId> {
        let active_set: HashSet<FaceId> = active_faces.iter().copied().collect();
        let mut resolved = Vec::new();
        let mut visited = HashSet::new();
        let mut queue = VecDeque::new();
        queue.push_back(origin_tag);

        while let Some(tag) = queue.pop_front() {
            if !visited.insert(tag) {
                continue;
            }
            if let Some(rec) = self.records.get(&tag)
                && let Some(fid) = rec.face_id
                && active_set.contains(&fid)
            {
                resolved.push(fid);
            }
            if let Some(kids) = self.children.get(&tag) {
                for &k in kids {
                    queue.push_back(k);
                }
            }
        }
        resolved
    }

    /// Returns all transitive descendant `PersistentTag`s reachable from `origin_tag` (including itself).
    pub fn descendants_of(&self, origin_tag: PersistentTag) -> Vec<PersistentTag> {
        let mut out = Vec::new();
        let mut visited = HashSet::new();
        let mut queue = VecDeque::new();
        queue.push_back(origin_tag);
        while let Some(tag) = queue.pop_front() {
            if !visited.insert(tag) {
                continue;
            }
            out.push(tag);
            if let Some(kids) = self.children.get(&tag) {
                for &k in kids {
                    queue.push_back(k);
                }
            }
        }
        out
    }
}

fn normalize_in_bbox(pt: DVec3, bbox: Option<(DVec3, DVec3)>) -> DVec3 {
    let Some((mn, mx)) = bbox else {
        return DVec3::new(0.5, 0.5, 0.5);
    };
    let span = mx - mn;
    DVec3::new(
        if span.x.abs() > 1e-9 { (pt.x - mn.x) / span.x } else { 0.5 },
        if span.y.abs() > 1e-9 { (pt.y - mn.y) / span.y } else { 0.5 },
        if span.z.abs() > 1e-9 { (pt.z - mn.z) / span.z } else { 0.5 },
    )
}

impl BRep {
    /// Captures a scale-invariant `PersistentFaceRef` for `face_index` on `solid_id`.
    pub fn capture_face_ref(
        &self,
        solid_id: SolidId,
        face_index: usize,
    ) -> Option<PersistentFaceRef> {
        let solid = self.solids.get(solid_id)?;
        let &fid = solid.faces.get(face_index)?;
        let face = self.faces.get(fid)?;
        let bbox = self.solid_bounding_box(solid_id);
        let abs_centroid = self.face_centroid(fid);
        let rel_centroid = normalize_in_bbox(abs_centroid, bbox);
        let (semantic_label, feature_id) = self
            .provenance
            .get(face.tag)
            .map(|r| (r.semantic_label.to_string(), r.feature.0))
            .unwrap_or_else(|| (String::new(), 0));
        let normal = if face.normal.length() > 1e-12 {
            face.normal.normalize()
        } else {
            DVec3::Z
        };
        Some(PersistentFaceRef {
            origin_tag: face.tag,
            semantic_label,
            feature_id,
            normal,
            rel_centroid,
            abs_centroid,
            fallback_index: face_index,
        })
    }

    /// Resolves `pref` onto `solid_id` using 4-tier Persistent Topological Naming:
    /// 1. Exact `PersistentTag` match
    /// 2. `ProvenanceDag` descendant traversal (surviving splits / Booleans / imprints)
    /// 3. Semantic label + scale-invariant normal & normalized-centroid geometric match
    /// 4. Unresolved (never silently mutates an unrelated perpendicular/opposite face)
    pub fn resolve_face_ref(
        &self,
        solid_id: SolidId,
        pref: &PersistentFaceRef,
    ) -> FaceResolution {
        let Some(solid) = self.solids.get(solid_id) else {
            return FaceResolution {
                face_index: None,
                face_id: None,
                method: ResolutionMethod::Unresolved,
                confidence: 0.0,
                split_indices: Vec::new(),
            };
        };
        let bbox = self.solid_bounding_box(solid_id);
        let pref_n = if pref.normal.length() > 1e-12 {
            pref.normal.normalize()
        } else {
            DVec3::Z
        };

        // Tier 1: Exact PersistentTag match (guarded against sequential tag collisions across
        // fresh B-Rep rebuilds by requiring hemisphere-consistent normal and semantic label).
        if pref.origin_tag.0 != 0 {
            for (idx, &fid) in solid.faces.iter().enumerate() {
                if let Some(f) = self.faces.get(fid)
                    && f.tag == pref.origin_tag
                {
                    let fn_unit = if f.normal.length() > 1e-12 {
                        f.normal.normalize()
                    } else {
                        DVec3::Z
                    };
                    let lbl_ok = pref.semantic_label.is_empty()
                        || self.provenance.get(f.tag).is_none_or(|r| {
                            r.semantic_label.is_empty() || r.semantic_label == pref.semantic_label
                        });
                    if fn_unit.dot(pref_n) >= 0.35 && lbl_ok {
                        return FaceResolution {
                            face_index: Some(idx),
                            face_id: Some(fid),
                            method: ResolutionMethod::ExactTag,
                            confidence: 1.0,
                            split_indices: vec![idx],
                        };
                    }
                }
            }

            // Tier 2: ProvenanceDag descendant traversal across Boolean splits / imprints
            let active_desc = self
                .provenance
                .resolve_to_active_faces(pref.origin_tag, &solid.faces);
            if !active_desc.is_empty() {
                let desc_set: HashSet<FaceId> = active_desc.into_iter().collect();
                let mut split_indices = Vec::new();
                let mut best: Option<(usize, FaceId, f64)> = None;
                for (idx, &fid) in solid.faces.iter().enumerate() {
                    if !desc_set.contains(&fid) {
                        continue;
                    }
                    if let Some(f) = self.faces.get(fid) {
                        let fn_unit = if f.normal.length() > 1e-12 {
                            f.normal.normalize()
                        } else {
                            DVec3::Z
                        };
                        let ndot = fn_unit.dot(pref_n).clamp(-1.0, 1.0);
                        if ndot < 0.35 {
                            continue;
                        }
                        split_indices.push(idx);
                        let rel = normalize_in_bbox(self.face_centroid(fid), bbox);
                        let rel_d = (rel - pref.rel_centroid).length();
                        let score = 0.6 * (ndot * 0.5 + 0.5) + 0.4 * (1.0 / (1.0 + rel_d));
                        if best.is_none_or(|(_, _, bs)| score > bs) {
                            best = Some((idx, fid, score));
                        }
                    }
                }
                if let Some((idx, fid, _)) = best {
                    return FaceResolution {
                        face_index: Some(idx),
                        face_id: Some(fid),
                        method: ResolutionMethod::ProvenanceDescendant,
                        confidence: 0.96,
                        split_indices,
                    };
                }
            }
        }

        // Tier 3: Semantic label + scale-invariant normalized geometric match
        let mut best: Option<(usize, FaceId, f64)> = None;
        for (idx, &fid) in solid.faces.iter().enumerate() {
            let Some(f) = self.faces.get(fid) else {
                continue;
            };
            let fn_unit = if f.normal.length() > 1e-12 {
                f.normal.normalize()
            } else {
                DVec3::Z
            };
            let ndot = fn_unit.dot(pref_n);
            if ndot < 0.65 {
                continue;
            }
            let norm_score = ndot.clamp(0.0, 1.0).powi(2);
            let abs_c = self.face_centroid(fid);
            let rel_c = normalize_in_bbox(abs_c, bbox);
            let rel_dist = (rel_c - pref.rel_centroid).length();
            let rel_score = (1.0 - rel_dist / 1.2).clamp(0.0, 1.0);
            let abs_tie = 1.0 / (1.0 + (abs_c - pref.abs_centroid).length());
            let (lbl_match, feat_match) = self
                .provenance
                .get(f.tag)
                .map(|r| {
                    (
                        !pref.semantic_label.is_empty() && r.semantic_label == pref.semantic_label,
                        pref.feature_id != 0 && r.feature.0 == pref.feature_id,
                    )
                })
                .unwrap_or((false, false));

            let score = 0.46 * norm_score
                + 0.34 * rel_score
                + if lbl_match { 0.16 } else { 0.0 }
                + if feat_match { 0.03 } else { 0.0 }
                + 0.01 * abs_tie;
            if best.is_none_or(|(_, _, bs)| score > bs) {
                best = Some((idx, fid, score));
            }
        }

        if let Some((idx, fid, score)) = best
            && score >= 0.52
        {
            return FaceResolution {
                face_index: Some(idx),
                face_id: Some(fid),
                method: ResolutionMethod::SemanticGeometric,
                confidence: score.clamp(0.0, 0.94),
                split_indices: vec![idx],
            };
        }

        FaceResolution {
            face_index: None,
            face_id: None,
            method: ResolutionMethod::Unresolved,
            confidence: 0.0,
            split_indices: Vec::new(),
        }
    }

    /// Captures a scale-invariant `PersistentEdgeRef` for `edge_index` (in `extract_edges` order).
    pub fn capture_edge_ref(
        &self,
        solid_id: SolidId,
        edge_index: usize,
    ) -> Option<PersistentEdgeRef> {
        let edges = self.extract_edges(solid_id);
        let edge = edges.get(edge_index)?;
        let face_a = self.capture_face_ref(solid_id, edge.face_a)?;
        let face_b = self.capture_face_ref(solid_id, edge.face_b)?;
        let bbox = self.solid_bounding_box(solid_id);
        let abs_midpoint = (edge.start + edge.end) * 0.5;
        let rel_midpoint = normalize_in_bbox(abs_midpoint, bbox);
        let raw_dir = edge.end - edge.start;
        let direction = if raw_dir.length() > 1e-12 {
            raw_dir.normalize()
        } else {
            DVec3::X
        };
        Some(PersistentEdgeRef {
            face_a,
            face_b,
            rel_midpoint,
            abs_midpoint,
            direction,
            is_convex: edge.is_convex,
            fallback_index: edge_index,
        })
    }

    /// Resolves `pref` onto `solid_id`'s `extract_edges` list using 4-tier Persistent Topological Naming:
    /// 1. Exact unordered adjacent face tag pair `{tag_a, tag_b}`
    /// 2. `ProvenanceDag` descendant face pair `{desc(tag_a), desc(tag_b)}` (survives splits & Booleans)
    /// 3. Adjacent face-normal pair + convexity + edge direction + scale-invariant midpoint match
    /// 4. Unresolved
    pub fn resolve_edge_ref(
        &self,
        solid_id: SolidId,
        pref: &PersistentEdgeRef,
    ) -> EdgeResolution {
        let Some(solid) = self.solids.get(solid_id) else {
            return EdgeResolution {
                edge_index: None,
                method: ResolutionMethod::Unresolved,
                confidence: 0.0,
                matched_indices: Vec::new(),
            };
        };
        let edges = self.extract_edges(solid_id);
        if edges.is_empty() {
            return EdgeResolution {
                edge_index: None,
                method: ResolutionMethod::Unresolved,
                confidence: 0.0,
                matched_indices: Vec::new(),
            };
        }
        let bbox = self.solid_bounding_box(solid_id);
        let pref_dir = if pref.direction.length() > 1e-12 {
            pref.direction.normalize()
        } else {
            DVec3::X
        };
        let score_edge_geom = |edge_idx: usize| -> f64 {
            let e = &edges[edge_idx];
            let mid = (e.start + e.end) * 0.5;
            let rel_mid = normalize_in_bbox(mid, bbox);
            let rel_d = (rel_mid - pref.rel_midpoint).length();
            let raw_dir = e.end - e.start;
            let dir_dot = if raw_dir.length() > 1e-12 {
                raw_dir.normalize().dot(pref_dir).abs()
            } else {
                0.0
            };
            0.55 * (1.0 / (1.0 + rel_d)) + 0.35 * dir_dot + if e.is_convex == pref.is_convex { 0.10 } else { 0.0 }
        };

        let na_ref = if pref.face_a.normal.length() > 1e-12 {
            pref.face_a.normal.normalize()
        } else {
            DVec3::Z
        };
        let nb_ref = if pref.face_b.normal.length() > 1e-12 {
            pref.face_b.normal.normalize()
        } else {
            DVec3::X
        };
        let edge_consistent = |e: &crate::SolidEdge| -> bool {
            if e.is_convex != pref.is_convex {
                return false;
            }
            let ea = if e.normal_a.length() > 1e-12 { e.normal_a.normalize() } else { DVec3::Z };
            let eb = if e.normal_b.length() > 1e-12 { e.normal_b.normalize() } else { DVec3::X };
            let direct = ea.dot(na_ref).min(eb.dot(nb_ref));
            let swapped = ea.dot(nb_ref).min(eb.dot(na_ref));
            direct.max(swapped) >= 0.35
        };

        let tag_a = pref.face_a.origin_tag;
        let tag_b = pref.face_b.origin_tag;

        // Tier 1: Exact unordered adjacent-face PersistentTag pair (guarded against sequential tag collisions)
        if tag_a.0 != 0 && tag_b.0 != 0 {
            let mut exact_matches = Vec::new();
            for (idx, e) in edges.iter().enumerate() {
                let ta = self.faces.get(e.face_a_id).map(|f| f.tag);
                let tb = self.faces.get(e.face_b_id).map(|f| f.tag);
                if matches!((ta, tb), (Some(a), Some(b)) if (a == tag_a && b == tag_b) || (a == tag_b && b == tag_a))
                    && edge_consistent(e)
                {
                    exact_matches.push(idx);
                }
            }
            if !exact_matches.is_empty() {
                let best_idx = exact_matches
                    .iter()
                    .copied()
                    .max_by(|&i, &j| {
                        score_edge_geom(i)
                            .partial_cmp(&score_edge_geom(j))
                            .unwrap_or(std::cmp::Ordering::Equal)
                    })
                    .unwrap_or(exact_matches[0]);
                return EdgeResolution {
                    edge_index: Some(best_idx),
                    method: ResolutionMethod::ExactTag,
                    confidence: 1.0,
                    matched_indices: exact_matches,
                };
            }

            // Tier 2: ProvenanceDag descendant face pair
            let desc_a: HashSet<FaceId> = self
                .provenance
                .resolve_to_active_faces(tag_a, &solid.faces)
                .into_iter()
                .collect();
            let desc_b: HashSet<FaceId> = self
                .provenance
                .resolve_to_active_faces(tag_b, &solid.faces)
                .into_iter()
                .collect();
            if !desc_a.is_empty() && !desc_b.is_empty() {
                let mut dag_matches = Vec::new();
                for (idx, e) in edges.iter().enumerate() {
                    let hit = (desc_a.contains(&e.face_a_id) && desc_b.contains(&e.face_b_id))
                        || (desc_b.contains(&e.face_a_id) && desc_a.contains(&e.face_b_id));
                    if hit && edge_consistent(e) {
                        dag_matches.push(idx);
                    }
                }
                if !dag_matches.is_empty() {
                    let best_idx = dag_matches
                        .iter()
                        .copied()
                        .max_by(|&i, &j| {
                            score_edge_geom(i)
                                .partial_cmp(&score_edge_geom(j))
                                .unwrap_or(std::cmp::Ordering::Equal)
                        })
                        .unwrap_or(dag_matches[0]);
                    return EdgeResolution {
                        edge_index: Some(best_idx),
                        method: ResolutionMethod::ProvenanceDescendant,
                        confidence: 0.95,
                        matched_indices: dag_matches,
                    };
                }
            }
        }

        // Tier 3: Semantic adjacent-face normal pair + convexity + direction + normalized midpoint
        let lbl_a_ref = pref.face_a.semantic_label.as_str();
        let lbl_b_ref = pref.face_b.semantic_label.as_str();

        let mut best: Option<(usize, f64)> = None;
        for (idx, e) in edges.iter().enumerate() {
            let ea = if e.normal_a.length() > 1e-12 { e.normal_a.normalize() } else { DVec3::Z };
            let eb = if e.normal_b.length() > 1e-12 { e.normal_b.normalize() } else { DVec3::X };
            let direct_dot = ea.dot(na_ref).min(eb.dot(nb_ref));
            let swap_dot = ea.dot(nb_ref).min(eb.dot(na_ref));
            let pair_dot = direct_dot.max(swap_dot);
            if pair_dot < 0.65 {
                continue;
            }
            let raw_dir = e.end - e.start;
            let dir_dot = if raw_dir.length() > 1e-12 {
                raw_dir.normalize().dot(pref_dir).abs()
            } else {
                0.0
            };
            if dir_dot < 0.55 {
                continue;
            }
            let mid = (e.start + e.end) * 0.5;
            let rel_mid = normalize_in_bbox(mid, bbox);
            let rel_d = (rel_mid - pref.rel_midpoint).length();
            let rel_score = (1.0 - rel_d / 1.2).clamp(0.0, 1.0);

            let lbl_a = self
                .faces
                .get(e.face_a_id)
                .and_then(|f| self.provenance.get(f.tag))
                .map(|r| r.semantic_label)
                .unwrap_or("");
            let lbl_b = self
                .faces
                .get(e.face_b_id)
                .and_then(|f| self.provenance.get(f.tag))
                .map(|r| r.semantic_label)
                .unwrap_or("");
            let lbl_match = !lbl_a_ref.is_empty()
                && !lbl_b_ref.is_empty()
                && ((lbl_a == lbl_a_ref && lbl_b == lbl_b_ref)
                    || (lbl_a == lbl_b_ref && lbl_b == lbl_a_ref));

            let score = 0.34 * pair_dot.clamp(0.0, 1.0)
                + 0.20 * dir_dot.clamp(0.0, 1.0)
                + 0.26 * rel_score
                + if e.is_convex == pref.is_convex { 0.08 } else { 0.0 }
                + if lbl_match { 0.12 } else { 0.0 };
            if best.is_none_or(|(_, bs)| score > bs) {
                best = Some((idx, score));
            }
        }

        if let Some((idx, score)) = best
            && score >= 0.55
        {
            return EdgeResolution {
                edge_index: Some(idx),
                method: ResolutionMethod::SemanticGeometric,
                confidence: score.clamp(0.0, 0.93),
                matched_indices: vec![idx],
            };
        }

        EdgeResolution {
            edge_index: None,
            method: ResolutionMethod::Unresolved,
            confidence: 0.0,
            matched_indices: Vec::new(),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::boolean::{BooleanOp, boolean_op};

    #[test]
    fn persistent_face_and_edge_refs_survive_boolean_split_and_parametric_rescaling() {
        // 1. Capture top face (+Z) and a top convex edge on a base box
        let mut brep = BRep::new();
        let base = brep.create_box(DVec3::new(0.0, 0.0, 0.0), DVec3::new(4.0, 4.0, 2.0), FeatureId(1));
        let top_idx = brep
            .solids
            .get(base)
            .unwrap()
            .faces
            .iter()
            .position(|&fid| brep.faces.get(fid).unwrap().normal.z > 0.9)
            .expect("top face");
        let top_ref = brep.capture_face_ref(base, top_idx).expect("capture top face");
        assert_eq!(top_ref.semantic_label, "max_z");

        let edges = brep.extract_edges(base);
        let top_edge_idx = edges
            .iter()
            .position(|e| {
                let mid = (e.start + e.end) * 0.5;
                (mid.z - 2.0).abs() < 1e-6 && (mid.x - 4.0).abs() < 1e-6
            })
            .expect("top +X edge");
        let edge_ref = brep.capture_edge_ref(base, top_edge_idx).expect("capture top +X edge");

        // Exact tag hit on original solid
        let r_exact = brep.resolve_face_ref(base, &top_ref);
        assert_eq!(r_exact.method, ResolutionMethod::ExactTag);
        assert_eq!(r_exact.face_index, Some(top_idx));
        let e_exact = brep.resolve_edge_ref(base, &edge_ref);
        assert_eq!(e_exact.method, ResolutionMethod::ExactTag);
        assert_eq!(e_exact.edge_index, Some(top_edge_idx));

        // 2. Boolean Difference cuts a central notch into the top face -> splits faces & shifts indices!
        let cutter = brep.create_box(DVec3::new(1.5, 1.5, 1.0), DVec3::new(2.5, 2.5, 3.0), FeatureId(2));
        let cut_solid = boolean_op(&mut brep, base, cutter, BooleanOp::Difference, FeatureId(3))
            .expect("boolean cut");

        let r_split = brep.resolve_face_ref(cut_solid, &top_ref);
        assert_eq!(
            r_split.method,
            ResolutionMethod::ProvenanceDescendant,
            "Top face must resolve through ProvenanceDag after Boolean split"
        );
        assert!(r_split.face_index.is_some());
        assert!(!r_split.split_indices.is_empty());

        let e_split = brep.resolve_edge_ref(cut_solid, &edge_ref);
        assert!(
            matches!(
                e_split.method,
                ResolutionMethod::ExactTag | ResolutionMethod::ProvenanceDescendant
            ),
            "Top +X edge must survive Boolean split via ProvenanceDag: {:?}",
            e_split.method
        );
        let resolved_edge = &brep.extract_edges(cut_solid)[e_split.edge_index.unwrap()];
        let resolved_mid = (resolved_edge.start + resolved_edge.end) * 0.5;
        assert!((resolved_mid.z - 2.0).abs() < 1e-5 && (resolved_mid.x - 4.0).abs() < 1e-5);

        // 3. Scale-invariant Semantic+Geometric resolution on a brand-new 2.5x larger rebuilt box!
        let mut brep_scaled = BRep::new();
        let big_box = brep_scaled.create_box(
            DVec3::new(0.0, 0.0, 0.0),
            DVec3::new(10.0, 10.0, 5.0),
            FeatureId(99),
        );
        // Zero out origin tags to simulate fresh upstream regeneration with unrelated tag IDs
        let mut regened_face_ref = top_ref.clone();
        regened_face_ref.origin_tag = PersistentTag(999_999);
        let r_geo = brep_scaled.resolve_face_ref(big_box, &regened_face_ref);
        assert_eq!(r_geo.method, ResolutionMethod::SemanticGeometric);
        let rf_id = r_geo.face_id.unwrap();
        assert!(brep_scaled.faces.get(rf_id).unwrap().normal.z > 0.99);

        let mut regened_edge_ref = edge_ref.clone();
        regened_edge_ref.face_a.origin_tag = PersistentTag(999_991);
        regened_edge_ref.face_b.origin_tag = PersistentTag(999_992);
        let e_geo = brep_scaled.resolve_edge_ref(big_box, &regened_edge_ref);
        assert_eq!(e_geo.method, ResolutionMethod::SemanticGeometric);
        let re = &brep_scaled.extract_edges(big_box)[e_geo.edge_index.unwrap()];
        let re_mid = (re.start + re.end) * 0.5;
        assert!(
            (re_mid.z - 5.0).abs() < 1e-5 && (re_mid.x - 10.0).abs() < 1e-5,
            "Scaled edge must resolve to (+X, +Z) ridge at (10, _, 5), got {re_mid:?}"
        );
    }
}
