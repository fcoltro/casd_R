use std::collections::{HashMap, HashSet, VecDeque};

use kernel_math::DVec3;

use crate::arena::{FaceId, FeatureId};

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
