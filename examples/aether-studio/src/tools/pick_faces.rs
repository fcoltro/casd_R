//! Picking the two surfaces that a fillet goes between.

use eframe::egui::{Pos2, Rect};
use kernel_math::DVec3;

use crate::app::options::CreateTool;
use crate::app::state::StudioApp;
use crate::selection::pick::pick_surface_hit;

/// Distance of `p` from the line between `a` and `b`.
fn distance(p: DVec3, [a, b]: [DVec3; 2]) -> f64 {
    let d = b - a;
    let t = ((p - a).dot(d) / d.length_squared().max(1e-30)).clamp(0.0, 1.0);
    (a + d * t - p).length()
}

impl StudioApp {
    /// The surfaces picked already when the tool opens: two faces, or the two at an edge.
    pub(crate) fn faces_to_start_with(&self) -> Vec<(u64, usize)> {
        if let Some(f) = &self.picked_face {
            let mut faces: Vec<_> = f.all_indices().iter().map(|&i| (f.body_id, i)).collect();
            faces.truncate(2);
            return faces;
        }
        self.faces_at_picked_edge().unwrap_or_default()
    }

    fn faces_at_picked_edge(&self) -> Option<Vec<(u64, usize)>> {
        let picked = self.picked_edges.as_ref()?;
        let body = self.doc.bodies.iter().find(|b| b.id == picked.body_id)?;
        let index = picked.edge_indices.first()?;
        let edge = (body.cache.edges_meta.iter()).find(|e| e.edge_index == *index)?;
        let middle = edge.points[edge.points.len() / 2];
        let (gap, other) = (body.cache.faces_meta.iter())
            .filter(|f| f.face_index != edge.face_index)
            .filter_map(|f| {
                let gaps = f.boundary_segments.iter().map(|&s| distance(middle, s));
                Some((gaps.reduce(f64::min)?, f.face_index))
            })
            .min_by(|a, b| a.0.total_cmp(&b.0))?;
        (gap < 0.01 * edge.length).then(|| vec![(body.id, edge.face_index), (body.id, other)])
    }

    /// The objects of the picked surfaces are what the command works on.
    pub(crate) fn select_picked_faces(&mut self) {
        let between = &self.params.surf.between;
        if !between.is_empty() {
            self.selected_ids.clear();
            for &(id, _) in between {
                if !self.selected_ids.contains(&id) {
                    self.selected_ids.push(id);
                }
            }
        }
    }

    /// A click on a surface picks it, and a second one lets it go. A third surface takes the place
    /// of the one that was picked first. `false` where there is no surface.
    pub(crate) fn pick_face_to_blend(&mut self, rect: Rect, pos: Pos2) -> bool {
        if self.create_tool != Some(CreateTool::SurfaceFillet) || self.changed_feature().is_some() {
            return false;
        }
        let Some((_, id, face)) = pick_surface_hit(&self.doc, &self.cam, rect, pos) else {
            return false;
        };
        let (Ok(face), Some(body)) = (
            usize::try_from(face),
            self.doc.bodies.iter().find(|b| b.id == id),
        ) else {
            return false;
        };
        if body.kind.faces().is_empty() {
            self.set_toast("A mesh has no surfaces to put a fillet on", true);
            return true;
        }
        // Whole objects that were selected before count, if it is clear which surface they mean.
        if self.params.surf.between.is_empty() {
            let single = |id: &u64| {
                let b = self.doc.bodies.iter().find(|b| b.id == *id)?;
                (b.kind.faces().len() == 1).then_some((b.id, 0))
            };
            self.params.surf.between = self
                .selected_ids
                .iter()
                .filter_map(single)
                .take(2)
                .collect();
        }
        let between = &mut self.params.surf.between;
        if let Some(k) = between.iter().position(|f| *f == (id, face)) {
            between.remove(k);
            if between.is_empty() {
                self.selected_ids.clear();
            }
        } else {
            if between.len() == 2 {
                between.remove(0);
            }
            between.push((id, face));
        }
        self.select_picked_faces();
        true
    }
}

#[cfg(test)]
mod tests {
    use eframe::egui;

    use super::*;
    use crate::selection::state::{PickedEdges, PickedFace};
    use crate::view::camera::project_to_screen;

    fn with_box() -> StudioApp {
        let mut app = StudioApp::new_headless();
        app.doc.bodies.clear();
        app.doc
            .execute_command(r#"{"op":"create_box","w":4.0,"d":4.0,"h":4.0}"#)
            .unwrap();
        app
    }

    /// Runs the command that the dialog shows, and gives the middle of the fillet it made.
    fn fillet(app: &mut StudioApp) -> Result<DVec3, String> {
        let ids = StudioApp::ids_json(&app.selected_ids);
        let json = app
            .params
            .surf
            .json(CreateTool::SurfaceFillet, &ids)
            .unwrap();
        app.doc.execute_command(&json)?;
        let cache = &app.doc.bodies.last().unwrap().cache;
        Ok((cache.aabb_min + cache.aabb_max) * 0.5)
    }

    #[test]
    fn a_fillet_goes_between_the_faces_or_at_the_edge_that_was_picked() {
        let app = with_box();
        let body = &app.doc.bodies[0];
        let id = body.id;
        let faces: Vec<(usize, DVec3)> = (body.cache.faces_meta.iter())
            .map(|f| (f.face_index, f.centroid))
            .collect();
        let edges = body.cache.edges_meta.clone();
        assert_eq!(edges.len(), 12);
        for edge in &edges {
            let middle = edge.points[edge.points.len() / 2];
            let mut app = with_box();
            app.selected_ids = vec![id];
            app.picked_edges = Some(PickedEdges {
                body_id: id,
                edge_indices: vec![edge.edge_index],
            });
            app.open_tool(CreateTool::SurfaceFillet);
            assert!((fillet(&mut app).unwrap() - middle).length() < 0.5);

            // The same by the two faces that meet there.
            let mut near = faces.clone();
            near.sort_by(|a, b| {
                let far = |f: &(usize, DVec3)| (f.1 - middle).length();
                far(a).total_cmp(&far(b))
            });
            let mut app = with_box();
            app.selected_ids = vec![id];
            app.picked_face = PickedFace::from_indices(id, vec![near[0].0, near[1].0]);
            app.open_tool(CreateTool::SurfaceFillet);
            assert!((fillet(&mut app).unwrap() - middle).length() < 0.5);
        }
    }

    #[test]
    fn clicks_pick_the_two_surfaces_and_let_them_go() {
        let mut app = with_box();
        let rect = Rect::from_min_size(Pos2::ZERO, egui::vec2(1000.0, 800.0));
        app.build_viewport_frame(rect);
        let eye = app.cam.basis().eye;
        let seen: Vec<Pos2> = (app.doc.bodies[0].cache.faces_meta.iter())
            .filter(|f| f.normal.dot(eye - f.centroid) > 0.0)
            .map(|f| project_to_screen(f.centroid, &app.last_vp, rect).unwrap().0)
            .collect();
        assert_eq!(seen.len(), 3);
        app.open_tool(CreateTool::SurfaceFillet);
        assert!(app.params.surf.between.is_empty());
        assert!(app.pick_face_to_blend(rect, seen[0]));
        assert!(fillet(&mut app).unwrap_err().contains("second"));
        assert!(app.pick_face_to_blend(rect, seen[1]));
        let two = app.params.surf.between.clone();
        assert!(two.len() == 2 && app.selected_ids.len() == 1);
        // A third one goes in for the first, and a second click lets go.
        assert!(app.pick_face_to_blend(rect, seen[2]));
        assert!(app.params.surf.between[0] == two[1] && app.params.surf.between.len() == 2);
        assert!(app.pick_face_to_blend(rect, seen[2]));
        assert_eq!(app.params.surf.between, [two[1]]);
        assert!(!app.pick_face_to_blend(rect, Pos2::new(2.0, 2.0)));
        assert!(app.pick_face_to_blend(rect, seen[0]));
        fillet(&mut app).unwrap();
    }
}
