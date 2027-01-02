//! Editing one object on its own: a double-click opens it, fades everything else and shows the
//! curves it is made from.

use std::sync::Arc;

use eframe::egui::{Pos2, Rect};
use kernel_math::DVec3;

use crate::app::state::StudioApp;
use crate::document::state::SceneBody;
use crate::objects::kind::BodyKind;
use crate::selection::pick::{pick_curve_body, pick_cv_where, pick_surface};
use crate::selection::points::{More, PointField};
use crate::selection::state::{PickedCv, SelectMode};

impl StudioApp {
    /// Opens an object, or reports that it is open already.
    pub fn enter_object(&mut self, id: u64) {
        let Some(name) = self
            .doc
            .bodies
            .iter()
            .find(|b| b.id == id)
            .map(|b| b.name.clone())
        else {
            return;
        };
        self.select_body(id, false);
        self.doc.editing = Some(id);
        let curves = self.doc.bodies.iter().filter(|b| b.is_inside(id)).count();
        self.set_toast(
            match curves {
                0 => format!("Editing {name}"),
                1 => format!("Editing {name} and the curve inside. Drag its points, the object follows"),
                n => format!("Editing {name} and the {n} curves inside. Drag their points, the object follows"),
            },
            false,
        );
    }

    /// Goes back to the scene, with the object selected.
    pub fn leave_object(&mut self) {
        let Some(id) = self.doc.editing.take() else {
            return;
        };
        self.cancel_modal(true);
        self.create_tool = None;
        if self.doc.bodies.iter().any(|b| b.id == id) {
            self.select_body(id, false);
        }
        self.reconcile_selection();
    }

    /// The way from the scene to what is edited.
    pub fn edit_path(&self) -> Option<String> {
        let id = self.doc.editing?;
        Some(format!(
            "Scene › {}",
            self.doc.bodies.iter().find(|b| b.id == id)?.name
        ))
    }

    /// Closes an object that is gone, and selects the object instead of a curve that went into it.
    pub(crate) fn reconcile_edit(&mut self) {
        if let Some(id) = self.doc.editing
            && self.doc.bodies.iter().all(|b| b.id != id)
        {
            self.doc.editing = None;
        }
        let hidden = |id: &u64| {
            let b = self.doc.bodies.iter().find(|b| b.id == *id)?;
            b.inside
                .as_ref()
                .filter(|_| !self.doc.shown(b))?
                .owners
                .last()
                .copied()
        };
        let mut ids = Vec::new();
        for id in &self.selected_ids {
            let id = hidden(id).unwrap_or(*id);
            if !ids.contains(&id) {
                ids.push(id);
            }
        }
        self.selected_ids = ids;
    }

    /// Whether these are all curves inside of the edited object.
    pub(crate) fn changes_inside(&self, ids: &[u64]) -> bool {
        let inside = |id: &u64| {
            self.doc
                .bodies
                .iter()
                .any(|b| b.id == *id && b.inside.is_some())
        };
        self.doc.editing.is_some() && !ids.is_empty() && ids.iter().all(inside)
    }

    /// Whether the browser lists the body.
    pub(crate) fn listed(&self, b: &SceneBody) -> bool {
        (b.inside.is_none() || self.doc.shown(b)) && self.doc.in_edit(b)
    }

    pub(crate) fn listed_count(&self) -> usize {
        self.doc.bodies.iter().filter(|b| self.listed(b)).count()
    }

    /// Copies the selection. The copy of a curve inside an object is in the scene, where it was.
    pub(crate) fn duplicate_selected(&mut self) {
        let out = self.changes_inside(&self.selected_ids);
        let (ids, dx) = (
            Self::ids_json(&self.selected_ids),
            if out { 0.0 } else { 1.2 },
        );
        if self.exec_cmd(
            &format!(r#"{{"op":"duplicate","ids":{ids},"dx":{dx:.1}}}"#),
            false,
        ) && out
        {
            self.set_toast("A copy of the curve is in the scene now", false);
        }
    }

    /// Opens the object under the cursor, or closes the open one on empty space. Inside of the
    /// open object a double-click does what it always did.
    pub(crate) fn double_click_edits(&mut self, rect: Rect, pos: Pos2) -> bool {
        if self.modal.is_some() || self.create_tool.is_some() {
            return false;
        }
        let curve = pick_curve_body(&self.doc, &self.last_vp, rect, pos);
        let hit = curve.or_else(|| pick_surface(&self.doc, &self.cam, rect, pos).map(|(id, _)| id));
        match (self.doc.editing, hit) {
            (None, Some(id)) => self.enter_object(id),
            (Some(_), None) => self.leave_object(),
            // The first click has selected the curve.
            (Some(_), Some(id)) => return self.changes_inside(&[id]),
            (None, None) => return false,
        }
        true
    }

    /// The control point of a curve inside of the edited object under the cursor.
    pub(crate) fn inner_cv_at(&self, rect: Rect, pos: Pos2) -> Option<(u64, usize, DVec3)> {
        self.doc.editing?;
        pick_cv_where(&self.doc, &self.cam, &self.last_vp, rect, pos, |b| {
            b.inside.is_some()
        })
    }

    /// The control points of an object, for moving them.
    pub(crate) fn point_field(&self, body: u64) -> Arc<PointField> {
        Arc::new(
            (self.doc.body(body)).map_or_else(PointField::default, |b| PointField::of(&b.kind)),
        )
    }

    /// Whether the picked points lie in rows of two directions.
    pub(crate) fn point_rows_differ(&self) -> bool {
        (self.picked_cv.as_ref())
            .and_then(|cv| self.doc.body(cv.body_id))
            .is_some_and(|b| !matches!(b.kind, BodyKind::Curve3D { .. }))
    }

    /// The control point under the cursor. With something selected, only its points are there.
    pub(crate) fn point_at(&self, rect: Rect, pos: Pos2) -> Option<(u64, usize, DVec3)> {
        let locked = self.doc.followers();
        pick_cv_where(&self.doc, &self.cam, &self.last_vp, rect, pos, |b| {
            !locked.contains(&b.id) && self.shows_points_of(b.id)
        })
    }

    pub(crate) fn shows_points_of(&self, body: u64) -> bool {
        self.selected_ids.is_empty() || self.selected_ids.contains(&body)
    }

    /// Adds points to the picked ones.
    pub fn pick_more_points(&mut self, more: More) {
        let Some(cv) = &self.picked_cv else {
            self.set_toast("Pick a control point first", true);
            return;
        };
        let (body, picked) = (cv.body_id, cv.all_indices());
        let all = self.point_field(body).more(&picked, more);
        let Some(b) = self.doc.body(body) else { return };
        let at = |i: usize| Some((i, *b.cache.cv_points.get(i)?));
        self.picked_cv = PickedCv::from_list(body, all.into_iter().filter_map(at).collect());
    }

    /// Starts to drag a control point. Those of curves inside of the edited object come first.
    pub(crate) fn drag_inner_cv(&mut self, rect: Rect, pos: Pos2) -> bool {
        if self.live_tool().is_some() {
            return false;
        }
        let seen = || {
            (self.select_mode == SelectMode::Cv)
                .then(|| self.point_at(rect, pos))
                .flatten()
        };
        let Some((body, index, at)) = self.inner_cv_at(rect, pos).or_else(seen) else {
            return false;
        };
        let picked = self.picked_cv.as_ref().is_some_and(|c| {
            c.body_id == body
                && (c.cv_index == index || c.extra_cvs.iter().any(|(i, _)| *i == index))
        });
        if !picked {
            self.picked_cv = Some(PickedCv::single(body, index, at));
        }
        self.selected_ids = vec![body];
        self.picked_face = None;
        self.picked_edges = None;
        self.last_pointer = pos;
        self.start_modal_move();
        self.dragging_cv = true;
        true
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::view::camera::project_to_screen;
    use eframe::egui;

    fn opened() -> (StudioApp, u64, u64) {
        let mut app = StudioApp::new_headless();
        app.exec_cmd(r#"{"op":"preset","preset":"empty"}"#, false);
        let curve = r#"{"op":"create_curve","points":[0,0,1,1,2,0,3,1],"closed":false}"#;
        assert!(app.exec_cmd(curve, false), "{}", app.toast);
        let curve = app.doc.bodies[0].id;
        app.select_body(curve, false);
        assert!(app.exec_cmd(
            &format!(r#"{{"op":"extrude_curve","id":{curve},"depth":2}}"#),
            true
        ));
        let sheet = app.doc.bodies[1].id;
        app.exec_cmd(r#"{"op":"create_box","x":20}"#, false);
        (app, curve, sheet)
    }

    #[test]
    fn a_double_click_opens_and_closes_objects() {
        let (mut app, curve, sheet) = opened();
        assert_eq!(
            app.selected_ids,
            [sheet],
            "the object takes the place of its curve"
        );
        let rect = Rect::from_min_size(Pos2::ZERO, egui::vec2(800.0, 600.0));
        app.cam.frame_scene(&app.doc, &[sheet]);
        app.build_viewport_frame(rect);
        let mid = app
            .doc
            .bodies
            .iter()
            .find(|b| b.id == sheet)
            .unwrap()
            .cache
            .positions[0];
        let centre = app
            .doc
            .bodies
            .iter()
            .find(|b| b.id == sheet)
            .unwrap()
            .cache
            .positions
            .iter();
        let n = centre.len() as f64;
        let centre = centre.fold(DVec3::ZERO, |a, p| a + *p) / n;
        let near = app
            .doc
            .bodies
            .iter()
            .find(|b| b.id == sheet)
            .unwrap()
            .cache
            .positions
            .iter();
        let inner = near.fold(mid, |a, p| {
            if (*p - centre).length() < (a - centre).length() {
                *p
            } else {
                a
            }
        });
        let at = project_to_screen(inner, &app.last_vp, rect).unwrap().0;
        assert!(app.double_click_edits(rect, at));
        assert_eq!(
            app.edit_path().unwrap(),
            format!("Scene › {}", app.doc.bodies[1].name)
        );
        let drawn = app.build_viewport_frame(rect).bodies;
        let alpha = |id| drawn.iter().find(|b| b.id == id).unwrap().alpha;
        assert!(alpha(app.doc.bodies[2].id) < 0.2 && alpha(sheet) > 0.9);
        assert!(drawn.iter().any(|b| b.id == curve && b.draw_cvs));
        assert!(app.double_click_edits(rect, egui::pos2(2.0, 2.0)));
        assert!(app.doc.editing.is_none());
        assert!(
            app.build_viewport_frame(rect)
                .bodies
                .iter()
                .all(|b| b.id != curve)
        );
        app.enter_object(sheet);
        app.handle_escape_cascade();
        assert!(app.doc.editing.is_none());
    }

    #[test]
    fn dragging_a_point_of_an_inner_curve_changes_the_object() {
        let (mut app, curve, sheet) = opened();
        let rect = Rect::from_min_size(Pos2::ZERO, egui::vec2(800.0, 600.0));
        app.cam.frame_scene(&app.doc, &[sheet]);
        app.enter_object(sheet);
        app.build_viewport_frame(rect);
        let point = |app: &StudioApp| {
            app.doc
                .bodies
                .iter()
                .find(|b| b.id == curve)
                .unwrap()
                .cache
                .cv_points[0]
        };
        let at = project_to_screen(point(&app), &app.last_vp, rect)
            .unwrap()
            .0;
        assert!(app.drag_inner_cv(rect, at));
        assert_eq!(app.live_tool(), Some("move_cv"));
        app.drive_modal_with_pointer(at + egui::vec2(60.0, 0.0), false);
        let was = (point(&app), app.doc.bodies[1].cache.positions.clone());
        app.confirm_modal();
        assert!((point(&app) - was.0).length() > 0.05, "{}", app.toast);
        assert_ne!(app.doc.bodies[1].cache.positions, was.1);
        assert_eq!(app.doc.editing, Some(sheet));
    }
}
