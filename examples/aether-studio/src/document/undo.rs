//! Undo and redo.

use std::sync::Arc;

use crate::document::features::ParametricFeature;
use crate::document::state::{SceneBody, StudioDoc};

/// Human-readable operation record stored in lockstep with `StudioDoc`'s undo/redo snapshots.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct HistoryOp {
    pub op: String,
    pub label: String,
}

/// Full undo/redo snapshot capturing both geometry and the parametric feature tree in lockstep.
#[derive(Debug, Clone)]
pub(crate) struct DocSnapshot {
    pub(crate) bodies: Vec<SceneBody>,
    features: Vec<ParametricFeature>,
    feature_seed_bodies: Vec<SceneBody>,
    feature_seed_next_id: u64,
    next_id: u64,
    rollback_limit: Option<usize>,
}

impl StudioDoc {
    #[cfg(test)]
    pub fn undo_depth(&self) -> usize {
        self.undo_stack.len()
    }

    /// Clears all undo/redo snapshots and operation history records.
    pub fn clear_history(&mut self) {
        self.undo_stack.clear();
        self.redo_stack.clear();
        self.undo_ops.clear();
        self.redo_ops.clear();
    }

    /// Returns `(past_ops, future_redo_ops)` in chronological order for timeline scrubbing.
    pub fn history_timeline(&self) -> (Vec<HistoryOp>, Vec<HistoryOp>) {
        let mut future = self.redo_ops.clone();
        future.reverse();
        (self.undo_ops.clone(), future)
    }

    /// Undoes the latest change as if it never was.
    pub(crate) fn take_back(&mut self) {
        self.undo_ops.pop();
        if let Some(before) = self.undo_stack.pop() {
            self.swap_snapshot(before);
        }
    }

    fn take_snapshot(&self) -> DocSnapshot {
        DocSnapshot {
            bodies: self.bodies.clone(),
            features: self.features.clone(),
            feature_seed_bodies: self.feature_seed_bodies.clone(),
            feature_seed_next_id: self.feature_seed_next_id,
            next_id: self.next_id,
            rollback_limit: self.rollback_limit,
        }
    }

    fn swap_snapshot(&mut self, snap: Arc<DocSnapshot>) -> Arc<DocSnapshot> {
        // Another copy of the document may still have it.
        let snap = Arc::unwrap_or_clone(snap);
        Arc::new(DocSnapshot {
            bodies: std::mem::replace(&mut self.bodies, snap.bodies),
            features: std::mem::replace(&mut self.features, snap.features),
            feature_seed_bodies: std::mem::replace(
                &mut self.feature_seed_bodies,
                snap.feature_seed_bodies,
            ),
            feature_seed_next_id: std::mem::replace(
                &mut self.feature_seed_next_id,
                snap.feature_seed_next_id,
            ),
            next_id: std::mem::replace(&mut self.next_id, snap.next_id),
            rollback_limit: std::mem::replace(&mut self.rollback_limit, snap.rollback_limit),
        })
    }

    /// Steps undo/redo forward or backward until `self.undo_depth() == target_undo_depth`.
    /// Returns the number of steps traversed.
    pub fn jump_to_history(&mut self, target_undo_depth: usize) -> usize {
        let max_depth = self.undo_stack.len() + self.redo_stack.len();
        let target = target_undo_depth.min(max_depth);
        let mut steps = 0usize;
        while self.undo_stack.len() > target {
            let Some(prev) = self.undo_stack.pop() else {
                break;
            };
            let op = self.undo_ops.pop().unwrap_or(HistoryOp {
                op: "edit".into(),
                label: "Edit".into(),
            });
            let cur = self.swap_snapshot(prev);
            self.redo_stack.push(cur);
            self.redo_ops.push(op);
            steps += 1;
        }
        while self.undo_stack.len() < target {
            let Some(next) = self.redo_stack.pop() else {
                break;
            };
            let op = self.redo_ops.pop().unwrap_or(HistoryOp {
                op: "edit".into(),
                label: "Edit".into(),
            });
            let cur = self.swap_snapshot(next);
            self.undo_stack.push(cur);
            self.undo_ops.push(op);
            steps += 1;
        }
        if steps > 0 {
            self.last_message = format!(
                "Timeline jumped to step {}/{}",
                self.undo_stack.len(),
                max_depth
            );
        }
        steps
    }

    pub(crate) fn push_undo(&mut self) {
        if self.replaying {
            return;
        }
        self.undo_stack.push(Arc::new(self.take_snapshot()));
        self.fresh_undo = true;
        self.undo_ops.push(HistoryOp {
            op: "edit".into(),
            label: "Edit".into(),
        });
        if self.undo_stack.len() > 32 {
            self.undo_stack.remove(0);
            if !self.undo_ops.is_empty() {
                self.undo_ops.remove(0);
            }
        }
        self.redo_stack.clear();
        self.redo_ops.clear();
    }

    pub(crate) fn run_undo(&mut self) -> Result<String, String> {
        let Some(prev) = self.undo_stack.pop() else {
            return Err("Nothing to undo".into());
        };
        let hist = self.undo_ops.pop().unwrap_or(HistoryOp {
            op: "edit".into(),
            label: "Edit".into(),
        });
        let cur = self.swap_snapshot(prev);
        self.redo_stack.push(cur);
        self.redo_ops.push(hist);
        Ok("Undo applied".into())
    }

    pub(crate) fn run_redo(&mut self) -> Result<String, String> {
        let Some(next) = self.redo_stack.pop() else {
            return Err("Nothing to redo".into());
        };
        let hist = self.redo_ops.pop().unwrap_or(HistoryOp {
            op: "edit".into(),
            label: "Edit".into(),
        });
        let cur = self.swap_snapshot(next);
        self.undo_stack.push(cur);
        self.undo_ops.push(hist);
        Ok("Redo applied".into())
    }
}
