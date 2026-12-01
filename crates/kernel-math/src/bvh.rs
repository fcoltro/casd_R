use crate::interval::IntervalBox3;
use crate::vec::DVec3;

#[derive(Debug, Clone)]
enum BvhNodeKind {
    Leaf { start: usize, len: usize },
    Branch { left: usize, right: usize },
}

#[derive(Debug, Clone)]
struct BvhNode {
    bounds: IntervalBox3,
    kind: BvhNodeKind,
}

/// Cache-friendly flat Axis-Aligned Bounding Volume Hierarchy (`Bvh3`) over `IntervalBox3` items.
/// Provides O(N log N) spatial queries and dual-tree overlap pruning for B-Rep Booleans, SSI,
/// and large assembly queries.
#[derive(Debug, Clone, Default)]
pub struct Bvh3 {
    nodes: Vec<BvhNode>,
    items: Vec<(usize, IntervalBox3)>,
}

const LEAF_CAPACITY: usize = 4;

#[inline]
fn box_centroid(b: &IntervalBox3) -> DVec3 {
    DVec3::new(b.x.mid(), b.y.mid(), b.z.mid())
}

impl Bvh3 {
    /// Builds a balanced `Bvh3` from `(item_id, bounds)` entries.
    pub fn build(entries: &[(usize, IntervalBox3)]) -> Self {
        if entries.is_empty() {
            return Self::default();
        }
        let mut items = entries.to_vec();
        let mut nodes = Vec::with_capacity(entries.len() * 2);
        Self::build_recursive(&mut items, 0, entries.len(), &mut nodes);
        Self { nodes, items }
    }

    #[inline]
    pub fn is_empty(&self) -> bool {
        self.nodes.is_empty()
    }

    fn build_recursive(
        items: &mut [(usize, IntervalBox3)],
        start: usize,
        end: usize,
        nodes: &mut Vec<BvhNode>,
    ) -> usize {
        let mut bounds = items[start].1;
        let mut c_min = box_centroid(&bounds);
        let mut c_max = c_min;
        for &(_, b) in &items[(start + 1)..end] {
            bounds = bounds.union(&b);
            let c = box_centroid(&b);
            c_min = c_min.min(c);
            c_max = c_max.max(c);
        }

        let len = end - start;
        let node_idx = nodes.len();
        if len <= LEAF_CAPACITY {
            nodes.push(BvhNode {
                bounds,
                kind: BvhNodeKind::Leaf { start, len },
            });
            return node_idx;
        }

        // Split along longest centroid extent using O(N) median partition
        let ext = c_max - c_min;
        let axis = if ext.x >= ext.y && ext.x >= ext.z {
            0
        } else if ext.y >= ext.z {
            1
        } else {
            2
        };

        let mid = start + len / 2;
        items[start..end].select_nth_unstable_by(mid - start, |a, b| {
            let ca = box_centroid(&a.1);
            let cb = box_centroid(&b.1);
            let (va, vb) = match axis {
                0 => (ca.x, cb.x),
                1 => (ca.y, cb.y),
                _ => (ca.z, cb.z),
            };
            va.total_cmp(&vb)
        });

        // Reserve placeholder node before recursing
        nodes.push(BvhNode {
            bounds,
            kind: BvhNodeKind::Branch { left: 0, right: 0 },
        });
        let left = Self::build_recursive(items, start, mid, nodes);
        let right = Self::build_recursive(items, mid, end, nodes);
        nodes[node_idx].kind = BvhNodeKind::Branch { left, right };
        node_idx
    }

    /// Appends all item IDs whose bounding boxes overlap `query`.
    pub fn query_box(&self, query: &IntervalBox3, out: &mut Vec<usize>) {
        if self.nodes.is_empty() {
            return;
        }
        let mut stack = vec![0usize];
        while let Some(idx) = stack.pop() {
            let node = &self.nodes[idx];
            if !node.bounds.overlaps(query) {
                continue;
            }
            match node.kind {
                BvhNodeKind::Leaf { start, len } => {
                    for &(id, b) in &self.items[start..(start + len)] {
                        if b.overlaps(query) {
                            out.push(id);
                        }
                    }
                }
                BvhNodeKind::Branch { left, right } => {
                    stack.push(left);
                    stack.push(right);
                }
            }
        }
    }

    /// Dual-tree BVH traversal: collects every overlapping `(id_a, id_b)` pair between `a` and `b`.
    pub fn query_tree_pairs(a: &Self, b: &Self, out: &mut Vec<(usize, usize)>) {
        if a.nodes.is_empty() || b.nodes.is_empty() {
            return;
        }
        let mut stack = vec![(0usize, 0usize)];
        while let Some((ia, ib)) = stack.pop() {
            let na = &a.nodes[ia];
            let nb = &b.nodes[ib];
            if !na.bounds.overlaps(&nb.bounds) {
                continue;
            }
            match (&na.kind, &nb.kind) {
                (
                    BvhNodeKind::Leaf {
                        start: sa,
                        len: la,
                    },
                    BvhNodeKind::Leaf {
                        start: sb,
                        len: lb,
                    },
                ) => {
                    for &(id_a, ba) in &a.items[*sa..(*sa + *la)] {
                        for &(id_b, bb) in &b.items[*sb..(*sb + *lb)] {
                            if ba.overlaps(&bb) {
                                out.push((id_a, id_b));
                            }
                        }
                    }
                }
                (
                    BvhNodeKind::Branch {
                        left: la,
                        right: ra,
                    },
                    BvhNodeKind::Leaf { .. },
                ) => {
                    stack.push((*la, ib));
                    stack.push((*ra, ib));
                }
                (
                    BvhNodeKind::Leaf { .. },
                    BvhNodeKind::Branch {
                        left: lb,
                        right: rb,
                    },
                ) => {
                    stack.push((ia, *lb));
                    stack.push((ia, *rb));
                }
                (
                    BvhNodeKind::Branch {
                        left: la,
                        right: ra,
                    },
                    BvhNodeKind::Branch {
                        left: lb,
                        right: rb,
                    },
                ) => {
                    // Descend into the larger bounding volume
                    let vol_a = na.bounds.x.width() + na.bounds.y.width() + na.bounds.z.width();
                    let vol_b = nb.bounds.x.width() + nb.bounds.y.width() + nb.bounds.z.width();
                    if vol_a >= vol_b {
                        stack.push((*la, ib));
                        stack.push((*ra, ib));
                    } else {
                        stack.push((ia, *lb));
                        stack.push((ia, *rb));
                    }
                }
            }
        }
    }

    /// Collects all unique overlapping pairs `(id_a, id_b)` with `id_a < id_b` within `self`.
    pub fn query_self_pairs(&self, out: &mut Vec<(usize, usize)>) {
        let mut raw = Vec::new();
        Self::query_tree_pairs(self, self, &mut raw);
        for (a, b) in raw {
            if a < b {
                out.push((a, b));
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn bvh3_dual_tree_matches_exact_brute_force_overlaps() {
        let mut boxes_a = Vec::new();
        let mut boxes_b = Vec::new();
        for i in 0..80 {
            let x = (i % 10) as f64 * 1.5;
            let y = (i / 10) as f64 * 1.5;
            let b = IntervalBox3::from_points(&[
                DVec3::new(x, y, 0.0),
                DVec3::new(x + 1.0, y + 1.0, 1.0),
            ]);
            boxes_a.push((i, b));
            let b2 = IntervalBox3::from_points(&[
                DVec3::new(x + 0.6, y + 0.6, 0.2),
                DVec3::new(x + 1.6, y + 1.6, 1.2),
            ]);
            boxes_b.push((i, b2));
        }

        let bvh_a = Bvh3::build(&boxes_a);
        let bvh_b = Bvh3::build(&boxes_b);
        let mut bvh_pairs = Vec::new();
        Bvh3::query_tree_pairs(&bvh_a, &bvh_b, &mut bvh_pairs);
        bvh_pairs.sort_unstable();

        let mut brute_pairs = Vec::new();
        for &(ia, ba) in &boxes_a {
            for &(ib, bb) in &boxes_b {
                if ba.overlaps(&bb) {
                    brute_pairs.push((ia, ib));
                }
            }
        }
        brute_pairs.sort_unstable();

        assert_eq!(bvh_pairs, brute_pairs);
        assert!(!bvh_pairs.is_empty());
    }
}
