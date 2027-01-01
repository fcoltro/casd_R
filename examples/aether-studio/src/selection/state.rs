//! What is selected: objects, faces, edges and control points.

use std::collections::HashSet;

use kernel_math::DVec3;

use crate::app::state::StudioApp;
use crate::objects::kind::BodyKind;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SelectMode {
    Cv,
    Edge,
    Face,
    Body,
    All,
}

#[derive(Debug, Clone)]
pub struct PickedCv {
    pub body_id: u64,
    pub cv_index: usize,
    pub pt: DVec3,
    pub extra_cvs: Vec<(usize, DVec3)>,
}

impl PickedCv {
    pub fn single(body_id: u64, cv_index: usize, pt: DVec3) -> Self {
        Self {
            body_id,
            cv_index,
            pt,
            extra_cvs: Vec::new(),
        }
    }

    pub fn from_list(body_id: u64, list: Vec<(usize, DVec3)>) -> Option<Self> {
        let mut iter = list.into_iter();
        let (first_idx, first_pt) = iter.next()?;
        let mut extra = Vec::new();
        for (i, p) in iter {
            if i != first_idx && !extra.iter().any(|(ei, _)| *ei == i) {
                extra.push((i, p));
            }
        }
        Some(Self {
            body_id,
            cv_index: first_idx,
            pt: first_pt,
            extra_cvs: extra,
        })
    }

    pub fn all_indices(&self) -> Vec<usize> {
        let mut out = Vec::with_capacity(1 + self.extra_cvs.len());
        out.push(self.cv_index);
        for &(i, _) in &self.extra_cvs {
            if !out.contains(&i) {
                out.push(i);
            }
        }
        out
    }

    pub fn all_points(&self) -> Vec<DVec3> {
        let mut out = Vec::with_capacity(1 + self.extra_cvs.len());
        out.push(self.pt);
        for &(_, p) in &self.extra_cvs {
            out.push(p);
        }
        out
    }

    pub fn len(&self) -> usize {
        1 + self.extra_cvs.len()
    }
}

#[derive(Debug, Clone)]
pub struct PickedFace {
    pub body_id: u64,
    pub face_index: usize,
    pub extra_faces: Vec<usize>,
}

impl PickedFace {
    pub fn single(body_id: u64, face_index: usize) -> Self {
        Self {
            body_id,
            face_index,
            extra_faces: Vec::new(),
        }
    }

    pub fn from_indices(body_id: u64, mut indices: Vec<usize>) -> Option<Self> {
        indices.sort_unstable();
        indices.dedup();
        let first = indices.first().copied()?;
        let extra_faces = indices.into_iter().skip(1).collect();
        Some(Self {
            body_id,
            face_index: first,
            extra_faces,
        })
    }

    pub fn all_indices(&self) -> Vec<usize> {
        let mut out = Vec::with_capacity(1 + self.extra_faces.len());
        out.push(self.face_index);
        for &fi in &self.extra_faces {
            if !out.contains(&fi) {
                out.push(fi);
            }
        }
        out
    }

    pub fn len(&self) -> usize {
        1 + self.extra_faces.len()
    }
}

#[derive(Debug, Clone)]
pub struct PickedEdges {
    pub body_id: u64,
    pub edge_indices: Vec<usize>,
}

impl StudioApp {
    pub fn clear_selection(&mut self) {
        self.selected_ids.clear();
        self.picked_cv = None;
        self.picked_face = None;
        self.picked_edges = None;
    }

    /// Selects every visible, unlocked body in the active document (`Ctrl+A`).
    pub fn select_all_bodies(&mut self) {
        self.cancel_modal(true);
        self.create_tool = None;
        self.picked_cv = None;
        self.picked_face = None;
        self.picked_edges = None;
        self.selected_ids = self
            .doc
            .bodies
            .iter()
            .filter(|b| self.doc.pickable(b))
            .map(|b| b.id)
            .collect();
        if self.selected_ids.is_empty() {
            self.set_toast("No selectable bodies in scene", false);
        } else {
            self.set_toast(
                format!("Selected all {} body(s) (Ctrl+A)", self.selected_ids.len()),
                false,
            );
        }
    }

    pub(crate) fn reconcile_selection(&mut self) {
        self.reconcile_edit();
        let live: HashSet<u64> = self
            .doc
            .bodies
            .iter()
            .filter(|b| b.inside.is_none() || self.doc.shown(b))
            .map(|b| b.id)
            .collect();
        self.selected_ids.retain(|id| live.contains(id));
        if let Some(fid) = self.editing_feature_id
            && !self.doc.features.iter().any(|f| f.id == fid)
        {
            self.editing_feature_id = None;
        }
        if self
            .picked_face
            .as_ref()
            .is_some_and(|p| !live.contains(&p.body_id))
        {
            self.picked_face = None;
        }
        if self
            .picked_edges
            .as_ref()
            .is_some_and(|p| !live.contains(&p.body_id))
        {
            self.picked_edges = None;
        }
        if let Some(cv) = &mut self.picked_cv {
            if let Some(body) = self.doc.bodies.iter().find(|b| b.id == cv.body_id)
                && let Some(&pt) = body.cache.cv_points.get(cv.cv_index)
            {
                cv.pt = pt;
                cv.extra_cvs.retain_mut(|(idx, p)| {
                    if let Some(&np) = body.cache.cv_points.get(*idx) {
                        *p = np;
                        true
                    } else {
                        false
                    }
                });
            } else {
                self.picked_cv = None;
            }
        }
    }

    pub fn select_body(&mut self, id: u64, additive: bool) {
        if additive && !self.selected_ids.is_empty() {
            if self.selected_ids.contains(&id) {
                self.selected_ids.retain(|&x| x != id);
            } else {
                self.selected_ids.push(id);
            }
        } else {
            self.selected_ids = vec![id];
        }
        self.picked_face = None;
        self.picked_edges = None;
        self.picked_cv = None;
        self.sync_multisided_sliders();
    }

    pub fn selected_curve_ids(&self) -> Vec<u64> {
        self.selected_ids
            .iter()
            .copied()
            .filter(|id| {
                self.doc
                    .bodies
                    .iter()
                    .any(|b| b.id == *id && matches!(b.kind, BodyKind::Curve3D { .. }))
            })
            .collect()
    }

    pub fn ids_json(ids: &[u64]) -> String {
        let inner: Vec<String> = ids.iter().map(u64::to_string).collect();
        format!("[{}]", inner.join(","))
    }

    pub fn usize_json(vals: &[usize]) -> String {
        let inner: Vec<String> = vals.iter().map(usize::to_string).collect();
        format!("[{}]", inner.join(","))
    }

    pub fn set_select_mode(&mut self, mode: SelectMode) {
        self.select_mode = mode;
        if !matches!(mode, SelectMode::Cv | SelectMode::All) {
            self.picked_cv = None;
        }
        if !matches!(mode, SelectMode::Face | SelectMode::All) {
            self.picked_face = None;
        }
        if !matches!(mode, SelectMode::Edge | SelectMode::All) {
            self.picked_edges = None;
        }
        let msg = match mode {
            SelectMode::Cv => {
                "CV Mode (1): Click a control point of a curve or surface → press G to drag it"
            }
            SelectMode::Edge => {
                "Edge Mode (2): Click an edge → extract it as a curve, or use it for a blend"
            }
            SelectMode::Face => {
                "Face Mode (3): Click a face → put the construction plane on it (Space)"
            }
            SelectMode::Body => {
                "Body Mode (4): Move (G), Rotate (R), Scale (S), Mirror (Alt+X), Fillet (B), Loft (L), Pipe (P)"
            }
            SelectMode::All => "Smart All Mode (5): Picks edges, curves, faces and objects",
        };
        self.set_toast(msg, false);
    }

    pub fn convert_selection(&mut self, target: SelectMode) {
        if target == SelectMode::Edge {
            if let Some(pf) = &self.picked_face
                && let Some(b) = self.doc.bodies.iter().find(|x| x.id == pf.body_id)
                && let edges = b
                    .cache
                    .edges_meta
                    .iter()
                    .filter(|e| e.face_index == pf.face_index)
                && let edges = edges.map(|e| e.edge_index).collect::<Vec<_>>()
                && !edges.is_empty()
            {
                let bid = b.id;
                let fi = pf.face_index;
                self.picked_face = None;
                self.picked_edges = Some(PickedEdges {
                    body_id: bid,
                    edge_indices: edges.clone(),
                });
                self.set_select_mode(SelectMode::Edge);
                self.set_toast(
                    format!("Converted Face #{fi} → {} boundary edge(s)", edges.len()),
                    false,
                );
                return;
            }
            if self.selected_ids.len() == 1
                && let Some(b) = self
                    .doc
                    .bodies
                    .iter()
                    .find(|x| x.id == self.selected_ids[0])
                && !b.cache.edges_meta.is_empty()
            {
                let edges: Vec<usize> = b.cache.edges_meta.iter().map(|e| e.edge_index).collect();
                let bid = b.id;
                self.picked_face = None;
                self.picked_edges = Some(PickedEdges {
                    body_id: bid,
                    edge_indices: edges.clone(),
                });
                self.set_select_mode(SelectMode::Edge);
                self.set_toast(format!("Converted Object → {} edges", edges.len()), false);
                return;
            }
        } else if target == SelectMode::Body {
            let bid = self
                .picked_edges
                .as_ref()
                .map(|p| p.body_id)
                .or_else(|| self.picked_face.as_ref().map(|p| p.body_id))
                .or_else(|| self.picked_cv.as_ref().map(|p| p.body_id))
                .or_else(|| self.selected_ids.first().copied());
            if let Some(id) = bid {
                self.selected_ids = vec![id];
                self.set_select_mode(SelectMode::Body);
                return;
            }
        }
        self.set_select_mode(target);
    }

    pub fn compute_selection_pivot(&self, ids: &[u64]) -> DVec3 {
        let mut mn = DVec3::splat(f64::INFINITY);
        let mut mx = DVec3::splat(f64::NEG_INFINITY);
        let mut any = false;
        for &id in ids {
            if let Some(b) = self.doc.bodies.iter().find(|x| x.id == id) {
                any = true;
                mn = DVec3::new(
                    mn.x.min(b.cache.aabb_min.x),
                    mn.y.min(b.cache.aabb_min.y),
                    mn.z.min(b.cache.aabb_min.z),
                );
                mx = DVec3::new(
                    mx.x.max(b.cache.aabb_max.x),
                    mx.y.max(b.cache.aabb_max.y),
                    mx.z.max(b.cache.aabb_max.z),
                );
            }
        }
        if any { (mn + mx) * 0.5 } else { DVec3::ZERO }
    }
}
