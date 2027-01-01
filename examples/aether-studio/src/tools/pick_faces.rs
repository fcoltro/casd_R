//! Picking the two surfaces that a fillet goes between, and the edge that a surface is changed at.

use eframe::egui::{Pos2, Rect};
use kernel_geom::EdgeSide;
use kernel_math::DVec3;

use crate::app::options::CreateTool;
use crate::app::state::StudioApp;
use crate::document::state::SceneBody;
use crate::objects::display::EdgeMeta;
use crate::selection::pick::{pick_edge, pick_surface_hit};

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

    /// Starts a tool that changes a surface with what is picked already.
    pub(crate) fn start_changing_surface(&mut self, tool: CreateTool) {
        if !tool.changes_surface() {
            return;
        }
        let extends = tool == CreateTool::ExtendSurface;
        self.params.face = usize::from(extends);
        self.params.side = if extends { "u1" } else { "auto" }.into();
        if let Some(f) = self.picked_face.clone() {
            self.params.face = f.face_index + 1;
            self.selected_ids = vec![f.body_id];
        } else if let Some(e) = self.picked_edges.clone()
            && let Some(index) = e.edge_indices.first()
        {
            self.change_at_edge(e.body_id, *index);
        }
    }

    /// Puts the running tool at an edge, if it is a whole side of a surface.
    fn change_at_edge(&mut self, id: u64, index: usize) -> bool {
        let body = self.doc.bodies.iter().find(|b| b.id == id);
        let edge = body.and_then(|b| b.cache.edges_meta.iter().find(|e| e.edge_index == index));
        let Some((face, side)) = edge.and_then(|e| Some((e.face_index, e.side?))) else {
            return false;
        };
        self.selected_ids = vec![id];
        self.params.face = face + 1;
        self.params.side = match side {
            EdgeSide::U0 => "u0",
            EdgeSide::U1 => "u1",
            EdgeSide::V0 => "v0",
            EdgeSide::V1 => "v1",
        }
        .into();
        true
    }

    /// Whether the running tool changes a surface at one of its edges.
    fn is_at_edge(&self) -> bool {
        let tool = self.create_tool;
        matches!(tool, Some(CreateTool::ExtendSurface | CreateTool::Symmetry))
    }

    /// A click on an edge changes the surface there. `false` where there is no edge.
    pub(crate) fn pick_edge_to_change(&mut self, rect: Rect, pos: Pos2) -> bool {
        if !self.is_at_edge() || self.changed_feature().is_some() {
            return false;
        }
        let Some((id, index)) = pick_edge(&self.doc, &self.cam, &self.last_vp, rect, pos) else {
            return false;
        };
        if !self.change_at_edge(id, index) {
            self.set_toast("A trim cuts this edge off. Choose another one", true);
        }
        true
    }

    /// The edge of this object that the running tool works at, if it is a certain one.
    pub(crate) fn edge_to_change<'a>(&self, body: &'a SceneBody) -> Option<&'a EdgeMeta> {
        if !self.is_at_edge() || self.command_ids().first() != Some(&body.id) {
            return None;
        }
        let side = parse_side(&self.params.side)?;
        let face = self.params.face.checked_sub(1)?;
        let edges = body.cache.edges_meta.iter();
        edges
            .into_iter()
            .find(|e| e.face_index == face && e.side == Some(side))
    }
}

fn parse_side(name: &str) -> Option<EdgeSide> {
    Some(match name {
        "u0" => EdgeSide::U0,
        "u1" => EdgeSide::U1,
        "v0" => EdgeSide::V0,
        "v1" => EdgeSide::V1,
        _ => return None,
    })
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

    #[test]
    fn a_click_on_an_edge_extends_the_surface_there() {
        let mut app = with_box();
        let id = app.doc.bodies[0].id;
        app.selected_ids = vec![id];
        let rect = Rect::from_min_size(Pos2::ZERO, egui::vec2(1000.0, 800.0));
        app.build_viewport_frame(rect);
        app.open_tool(CreateTool::ExtendSurface);
        assert_eq!(app.create_handles(CreateTool::ExtendSurface).len(), 1);
        let eye = app.cam.basis().eye;
        let near = |e: &EdgeMeta| (e.points[e.points.len() / 2] - eye).length();
        let edges = app.doc.bodies[0].cache.edges_meta.clone();
        let edge = (edges.iter())
            .min_by(|a, b| near(a).total_cmp(&near(b)))
            .unwrap();
        let middle = edge.points[edge.points.len() / 2];
        let pos = project_to_screen(middle, &app.last_vp, rect).unwrap().0;
        assert!(app.pick_edge_to_change(rect, pos));
        assert_eq!(app.params.face, edge.face_index + 1);
        let (_, json) = app.create_json(CreateTool::ExtendSurface).unwrap();
        app.doc.execute_command(&json).unwrap();
        let cache = &app.doc.bodies[0].cache;
        assert!((cache.aabb_max - cache.aabb_min).length() > 48.0_f64.sqrt() + 0.1);
    }

    #[test]
    fn an_imported_drawing_is_selected_and_the_project_keeps_its_name() {
        let mut app = with_box();
        app.active_file_path = Some("car.aetherproj".into());
        app.active_tab_title = "car".into();
        let path = std::env::temp_dir().join(format!("aether_drop_{}.svg", std::process::id()));
        std::fs::write(
            &path,
            r#"<svg><circle cx="90" cy="2" r="1"/><rect width="8" height="5"/></svg>"#,
        )
        .unwrap();
        assert!(app.import_file_by_path(&path), "{}", app.toast);
        std::fs::remove_file(&path).unwrap();
        let ids: Vec<u64> = app.doc.bodies[1..].iter().map(|b| b.id).collect();
        assert!(ids.len() == 2 && app.selected_ids == ids);
        assert_eq!(app.active_file_path.as_deref(), Some("car.aetherproj"));
        assert_eq!(app.active_tab_title, "car");
    }
}
