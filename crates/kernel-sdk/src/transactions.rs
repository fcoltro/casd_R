use std::collections::HashMap;

use kernel_brep::{BRep, SolidId};

/// Single immutable state entry stored inside a [`TransactionLog`].
#[derive(Debug, Clone)]
pub struct TransactionEntry<T> {
    pub revision: u64,
    pub label: String,
    pub state: T,
}

/// Snapshot of a `BRep` arena and its currently active solid handle, ready for
/// snapshot-based Undo/Redo in [`TransactionLog`].
#[derive(Debug, Clone)]
pub struct BRepSnapshot {
    pub brep: BRep,
    pub active_solid: Option<SolidId>,
}

/// Convenience alias for an Undo/Redo transaction log storing [`BRepSnapshot`] states.
pub type KernelDocumentLog = TransactionLog<BRepSnapshot>;

/// Pure-Rust snapshot-based Undo / Redo / Named-Checkpoint transaction manager for CAD sessions.
///
/// Supports arbitrary cloneable kernel document states (`BRepSnapshot`, `ParametricPart`,
/// `Assembly`, `SheetMetalPart`, etc.) with automatic redo-branch truncation on new commits,
/// history window capping, and named savepoint checkpoints.
#[derive(Debug, Clone)]
pub struct TransactionLog<T> {
    history: Vec<TransactionEntry<T>>,
    cursor: usize,
    next_revision: u64,
    max_history: usize,
    checkpoints: HashMap<String, usize>,
}

impl<T: Clone> TransactionLog<T> {
    /// Creates a new transaction log seeded with an initial state at revision `1`.
    pub fn new(initial_label: impl Into<String>, initial_state: T) -> Self {
        Self::with_max_history(initial_label, initial_state, 256)
    }

    /// Creates a transaction log with a configurable maximum number of retained states (`>= 2`).
    pub fn with_max_history(
        initial_label: impl Into<String>,
        initial_state: T,
        max_history: usize,
    ) -> Self {
        let cap = max_history.max(2);
        Self {
            history: vec![TransactionEntry {
                revision: 1,
                label: initial_label.into(),
                state: initial_state,
            }],
            cursor: 0,
            next_revision: 2,
            max_history: cap,
            checkpoints: HashMap::new(),
        }
    }

    /// Returns a reference to the currently active document state.
    pub fn current(&self) -> &T {
        &self.history[self.cursor].state
    }

    /// Returns the label of the currently active transaction.
    pub fn current_label(&self) -> &str {
        &self.history[self.cursor].label
    }

    /// Returns the monotonic revision ID of the currently active transaction.
    pub fn revision(&self) -> u64 {
        self.history[self.cursor].revision
    }

    /// Returns the 0-based index of the active transaction inside the retained history.
    pub fn cursor(&self) -> usize {
        self.cursor
    }

    /// Returns the total number of retained snapshots (past + current + redo stack).
    pub fn history_len(&self) -> usize {
        self.history.len()
    }

    /// Returns `true` if [`Self::undo`] can step backward.
    pub fn can_undo(&self) -> bool {
        self.cursor > 0
    }

    /// Returns `true` if [`Self::redo`] can step forward.
    pub fn can_redo(&self) -> bool {
        self.cursor + 1 < self.history.len()
    }

    /// Commits a new state snapshot after the current cursor.
    ///
    /// Any undone future entries beyond the cursor (along with checkpoints pointing into that
    /// discarded branch) are truncated. Returns the newly assigned monotonic revision number.
    pub fn commit(&mut self, label: impl Into<String>, state: T) -> u64 {
        if self.cursor + 1 < self.history.len() {
            self.history.truncate(self.cursor + 1);
            let limit = self.cursor;
            self.checkpoints.retain(|_, &mut idx| idx <= limit);
        }

        let rev = self.next_revision;
        self.next_revision += 1;
        self.history.push(TransactionEntry {
            revision: rev,
            label: label.into(),
            state,
        });
        self.cursor = self.history.len() - 1;

        if self.history.len() > self.max_history {
            let drop_count = self.history.len() - self.max_history;
            self.history.drain(0..drop_count);
            self.cursor = self.cursor.saturating_sub(drop_count);
            self.checkpoints.retain(|_, idx| {
                if *idx < drop_count {
                    false
                } else {
                    *idx -= drop_count;
                    true
                }
            });
        }

        rev
    }

    /// Steps backward one transaction and returns the restored state, or `None` at the root.
    pub fn undo(&mut self) -> Option<&T> {
        if self.cursor == 0 {
            return None;
        }
        self.cursor -= 1;
        Some(&self.history[self.cursor].state)
    }

    /// Steps forward one transaction along the redo stack, or `None` if already at the tip.
    pub fn redo(&mut self) -> Option<&T> {
        if self.cursor + 1 >= self.history.len() {
            return None;
        }
        self.cursor += 1;
        Some(&self.history[self.cursor].state)
    }

    /// Pins the current cursor position under a named checkpoint (overwriting any prior pin of
    /// the same name).
    pub fn set_checkpoint(&mut self, name: impl Into<String>) {
        self.checkpoints.insert(name.into(), self.cursor);
    }

    /// Moves the active cursor directly to a previously pinned named checkpoint.
    ///
    /// Non-destructive: existing history remains accessible via [`Self::redo`] until a new
    /// [`Self::commit`] branches from the rolled-back state.
    pub fn rollback_to_checkpoint(&mut self, name: &str) -> Option<&T> {
        let &idx = self.checkpoints.get(name)?;
        if idx >= self.history.len() {
            return None;
        }
        self.cursor = idx;
        Some(&self.history[self.cursor].state)
    }

    /// Lists `(revision, label)` for every entry currently in the retained history.
    pub fn timeline(&self) -> Vec<(u64, &str)> {
        self.history
            .iter()
            .map(|e| (e.revision, e.label.as_str()))
            .collect()
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use kernel_brep::{BooleanOp, FeatureId, boolean_op};
    use kernel_math::DVec3;

    #[test]
    fn transaction_log_supports_undo_redo_branching_and_checkpoints() {
        let mut brep = BRep::new();
        let box_a = brep.create_box(DVec3::ZERO, DVec3::new(4.0, 4.0, 4.0), FeatureId(1));

        let mut log = KernelDocumentLog::new(
            "init_box",
            BRepSnapshot {
                brep: brep.clone(),
                active_solid: Some(box_a),
            },
        );
        log.set_checkpoint("base_block");
        assert_eq!(log.revision(), 1);
        assert!(!log.can_undo());
        assert!(!log.can_redo());

        // Commit 1: subtract corner
        let mut s1 = log.current().clone();
        let cut1 = s1
            .brep
            .create_box(DVec3::new(2.0, 2.0, 2.0), DVec3::new(5.0, 5.0, 5.0), FeatureId(2));
        let diff1 = boolean_op(
            &mut s1.brep,
            s1.active_solid.unwrap(),
            cut1,
            BooleanOp::Difference,
            FeatureId(3),
        )
        .unwrap();
        s1.active_solid = Some(diff1);
        log.commit("corner_cut", s1);
        log.set_checkpoint("after_cut_1");

        // Commit 2: second notch
        let mut s2 = log.current().clone();
        let cut2 = s2
            .brep
            .create_box(DVec3::new(-1.0, 2.5, 2.5), DVec3::new(1.5, 5.0, 5.0), FeatureId(4));
        let diff2 = boolean_op(
            &mut s2.brep,
            s2.active_solid.unwrap(),
            cut2,
            BooleanOp::Difference,
            FeatureId(5),
        )
        .unwrap();
        s2.active_solid = Some(diff2);
        log.commit("side_notch", s2);

        assert_eq!(log.revision(), 3);
        assert_eq!(log.history_len(), 3);
        assert!(log.can_undo());
        assert!(!log.can_redo());

        // Undo twice back to base box (6 faces)
        log.undo().unwrap();
        assert_eq!(log.current_label(), "corner_cut");
        log.undo().unwrap();
        assert_eq!(log.current_label(), "init_box");
        let rep0 = log
            .current()
            .brep
            .validate_solid(log.current().active_solid.unwrap());
        assert_eq!(rep0.face_count, 6);

        // Redo forward to side_notch
        log.redo().unwrap();
        log.redo().unwrap();
        assert_eq!(log.current_label(), "side_notch");

        // Rollback directly to named checkpoint "base_block" and branch a new edit
        log.rollback_to_checkpoint("base_block").unwrap();
        assert_eq!(log.revision(), 1);
        let mut alt = log.current().clone();
        let alt_box = alt
            .brep
            .create_box(DVec3::new(0.0, 0.0, 0.0), DVec3::new(10.0, 2.0, 2.0), FeatureId(10));
        alt.active_solid = Some(alt_box);
        let rev = log.commit("alt_bar", alt);
        assert_eq!(rev, 4);
        assert_eq!(log.history_len(), 2);
        assert!(!log.can_redo());
        assert!(log.rollback_to_checkpoint("after_cut_1").is_none());
    }
}
