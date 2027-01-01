//! Where the parts of an assembly are.

use std::collections::HashMap;

use kernel_geom::Axis3;
use kernel_math::DVec3;

use crate::step::geometry::resolve_axis3;
use crate::step::parse::{StepEntity, StepVal};

/// Rigid SE(3) placement transform used to position STEP assembly occurrences (`from_axis -> to_axis`).
#[derive(Debug, Clone, Copy)]
pub(crate) struct RigidTf {
    /// Columns of the 3x3 orthogonal rotation matrix.
    pub(crate) rot: [DVec3; 3],
    pub(crate) trans: DVec3,
}

impl RigidTf {
    pub(crate) const IDENTITY: Self = Self {
        rot: [DVec3::X, DVec3::Y, DVec3::Z],
        trans: DVec3::ZERO,
    };

    pub(crate) fn from_axis_to_axis(from: Axis3, to: Axis3) -> Self {
        // World(p) = to.origin + [to.x to.y to.z] * [from.x from.y from.z]^T * (p - from.origin)
        let apply_r = |v: DVec3| {
            to.x_axis * v.dot(from.x_axis)
                + to.y_axis * v.dot(from.y_axis)
                + to.z_axis * v.dot(from.z_axis)
        };
        let r0 = apply_r(DVec3::X);
        let r1 = apply_r(DVec3::Y);
        let r2 = apply_r(DVec3::Z);
        let trans = to.origin - apply_r(from.origin);
        Self {
            rot: [r0, r1, r2],
            trans,
        }
    }

    pub(crate) fn apply_vec(&self, v: DVec3) -> DVec3 {
        self.rot[0] * v.x + self.rot[1] * v.y + self.rot[2] * v.z
    }

    pub(crate) fn apply_point(&self, p: DVec3) -> DVec3 {
        self.apply_vec(p) + self.trans
    }

    pub(crate) fn apply_axis(&self, ax: Axis3) -> Axis3 {
        Axis3 {
            origin: self.apply_point(ax.origin),
            x_axis: self.apply_vec(ax.x_axis).normalize(),
            y_axis: self.apply_vec(ax.y_axis).normalize(),
            z_axis: self.apply_vec(ax.z_axis).normalize(),
        }
    }

    pub(crate) fn compose(self, child: Self) -> Self {
        Self {
            rot: [
                self.apply_vec(child.rot[0]),
                self.apply_vec(child.rot[1]),
                self.apply_vec(child.rot[2]),
            ],
            trans: self.apply_point(child.trans),
        }
    }
}

/// Resolves assembly-level placement transforms (`ITEM_DEFINED_TRANSFORMATION` via
/// `REPRESENTATION_RELATIONSHIP_WITH_TRANSFORMATION`, and `MAPPED_ITEM` -> `REPRESENTATION_MAP`)
/// into a list of `(solid_or_shell_item_id, world_transform)` placements.
pub(crate) fn collect_assembly_item_placements(
    entities: &HashMap<usize, StepEntity>,
    sorted_ids: &[usize],
    scale: f64,
) -> HashMap<usize, Vec<RigidTf>> {
    // 1. Collect shape representations and their direct item lists
    let mut rep_items: HashMap<usize, Vec<usize>> = HashMap::new();
    for &id in sorted_ids {
        let ent = &entities[&id];
        if let Some(args) = ent.shape_representation()
            && let Some(list) = args.get(1).and_then(StepVal::as_list)
        {
            rep_items.insert(id, list.iter().filter_map(StepVal::as_ref).collect());
        }
    }

    // 1b. A plain SHAPE_REPRESENTATION_RELATIONSHIP (no transformation) states that two
    // representations describe the same part in the same frame: exporters place a bare
    // SHAPE_REPRESENTATION and keep the solids in a linked ADVANCED_BREP_SHAPE_REPRESENTATION.
    // Merge such representations under one id.
    let mut alias: HashMap<usize, usize> = HashMap::new();
    fn canonical(alias: &HashMap<usize, usize>, mut id: usize) -> usize {
        while let Some(&next) = alias.get(&id) {
            id = next;
        }
        id
    }
    for &id in sorted_ids {
        let ent = &entities[&id];
        if ent
            .find_part("REPRESENTATION_RELATIONSHIP_WITH_TRANSFORMATION")
            .is_some()
        {
            continue;
        }
        if let Some(srr) = ent.find_part("SHAPE_REPRESENTATION_RELATIONSHIP")
            && let Some(args) = ent.find_part("REPRESENTATION_RELATIONSHIP").or(Some(srr))
            && let Some(a) = args.get(2).and_then(StepVal::as_ref)
            && let Some(b) = args.get(3).and_then(StepVal::as_ref)
        {
            let (a, b) = (canonical(&alias, a), canonical(&alias, b));
            if a != b {
                alias.insert(b, a);
            }
        }
    }
    let mut merged: HashMap<usize, Vec<usize>> = HashMap::new();
    for &id in sorted_ids {
        if let Some(items) = rep_items.get(&id) {
            let into = merged.entry(canonical(&alias, id)).or_default();
            for &item in items {
                if !into.contains(&item) {
                    into.push(item);
                }
            }
        }
    }
    let rep_items = merged;

    // 2. Build directed edges parent_rep -> (child_rep, RigidTf)
    let mut rep_edges: HashMap<usize, Vec<(usize, RigidTf)>> = HashMap::new();
    let mut child_reps = std::collections::HashSet::new();

    // 2a. MAPPED_ITEM(#mapping_source_rep_map, #mapping_target_axis) inside any rep
    for (&rep_id, items) in &rep_items {
        for &item_id in items {
            let Some(mi) = entities
                .get(&item_id)
                .and_then(|e| e.find_part("MAPPED_ITEM"))
            else {
                continue;
            };
            let Some(map_id) = mi.get(1).and_then(StepVal::as_ref) else {
                continue;
            };
            let Some(to_ax_id) = mi.get(2).and_then(StepVal::as_ref) else {
                continue;
            };
            let Some(rm) = entities
                .get(&map_id)
                .and_then(|e| e.find_part("REPRESENTATION_MAP"))
            else {
                continue;
            };
            let Some(from_ax_id) = rm.first().and_then(StepVal::as_ref) else {
                continue;
            };
            let Some(mapped_rep_id) = rm.get(1).and_then(StepVal::as_ref) else {
                continue;
            };
            if let (Some(from_ax), Some(to_ax)) = (
                resolve_axis3(entities, from_ax_id, scale),
                resolve_axis3(entities, to_ax_id, scale),
            ) {
                let tf = RigidTf::from_axis_to_axis(from_ax, to_ax);
                let mapped_rep_id = canonical(&alias, mapped_rep_id);
                rep_edges
                    .entry(rep_id)
                    .or_default()
                    .push((mapped_rep_id, tf));
                child_reps.insert(mapped_rep_id);
            }
        }
    }

    // 2b. REPRESENTATION_RELATIONSHIP + REPRESENTATION_RELATIONSHIP_WITH_TRANSFORMATION -> ITEM_DEFINED_TRANSFORMATION
    for &id in sorted_ids {
        let ent = &entities[&id];
        let rr_opt = ent
            .find_part("REPRESENTATION_RELATIONSHIP")
            .or_else(|| ent.find_part("SHAPE_REPRESENTATION_RELATIONSHIP"));
        let rrt_opt = ent.find_part("REPRESENTATION_RELATIONSHIP_WITH_TRANSFORMATION");
        let (rep_a, rep_b, xform_id) = if let (Some(rr), Some(rrt)) = (rr_opt, rrt_opt) {
            let Some(ra) = rr.get(2).and_then(StepVal::as_ref) else {
                continue;
            };
            let Some(rb) = rr.get(3).and_then(StepVal::as_ref) else {
                continue;
            };
            let Some(xf) = rrt.first().and_then(StepVal::as_ref) else {
                continue;
            };
            (ra, rb, xf)
        } else if let Some(rrt) = rrt_opt
            && rrt.len() >= 5
        {
            let Some(ra) = rrt.get(2).and_then(StepVal::as_ref) else {
                continue;
            };
            let Some(rb) = rrt.get(3).and_then(StepVal::as_ref) else {
                continue;
            };
            let Some(xf) = rrt.get(4).and_then(StepVal::as_ref) else {
                continue;
            };
            (ra, rb, xf)
        } else {
            continue;
        };
        let Some(idt) = entities
            .get(&xform_id)
            .and_then(|e| e.find_part("ITEM_DEFINED_TRANSFORMATION"))
        else {
            continue;
        };
        let Some(from_ax_id) = idt.get(2).and_then(StepVal::as_ref) else {
            continue;
        };
        let Some(to_ax_id) = idt.get(3).and_then(StepVal::as_ref) else {
            continue;
        };
        if let (Some(from_ax), Some(to_ax)) = (
            resolve_axis3(entities, from_ax_id, scale),
            resolve_axis3(entities, to_ax_id, scale),
        ) {
            // In ISO 10303-43, rep_1 is the child/component rep placed into parent/assembly rep_2
            // (transform maps rep_1's from_ax onto rep_2's to_ax).
            let tf = RigidTf::from_axis_to_axis(from_ax, to_ax);
            let (rep_a, rep_b) = (canonical(&alias, rep_a), canonical(&alias, rep_b));
            rep_edges.entry(rep_b).or_default().push((rep_a, tf));
            child_reps.insert(rep_a);
        }
    }

    if rep_edges.is_empty() {
        return HashMap::new();
    }

    // 3. Propagate world transforms from top-level assembly roots down to leaf geometric items
    let mut item_tfs: HashMap<usize, Vec<RigidTf>> = HashMap::new();
    let mut roots: Vec<usize> = rep_edges
        .keys()
        .copied()
        .filter(|r| !child_reps.contains(r))
        .collect();
    roots.sort_unstable();
    if roots.is_empty() {
        roots = rep_edges.keys().copied().collect();
        roots.sort_unstable();
    }

    fn walk_rep(
        rep_id: usize,
        cur_tf: RigidTf,
        depth: usize,
        rep_items: &HashMap<usize, Vec<usize>>,
        rep_edges: &HashMap<usize, Vec<(usize, RigidTf)>>,
        item_tfs: &mut HashMap<usize, Vec<RigidTf>>,
    ) {
        if depth > 16 {
            return;
        }
        if let Some(items) = rep_items.get(&rep_id) {
            for &iid in items {
                item_tfs.entry(iid).or_default().push(cur_tf);
            }
        }
        if let Some(children) = rep_edges.get(&rep_id) {
            for &(child_rep, child_tf) in children {
                let next_tf = cur_tf.compose(child_tf);
                walk_rep(
                    child_rep,
                    next_tf,
                    depth + 1,
                    rep_items,
                    rep_edges,
                    item_tfs,
                );
            }
        }
    }

    for root in roots {
        walk_rep(
            root,
            RigidTf::IDENTITY,
            0,
            &rep_items,
            &rep_edges,
            &mut item_tfs,
        );
    }
    item_tfs
}
