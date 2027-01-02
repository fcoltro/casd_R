//! Picking the two surfaces that a fillet goes between, the edges around a patch, and the edge that
//! a surface is changed at.

use eframe::egui::{Pos2, Rect};
use kernel_geom::EdgeSide;
use kernel_math::{DVec2, DVec3};

use crate::app::options::CreateTool;
use crate::app::state::StudioApp;
use crate::document::state::SceneBody;
use crate::objects::display::EdgeMeta;
use crate::selection::pick::{pick_curve_body, pick_edge, pick_face_hit};
use crate::surfaces::energy::EdgePick;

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
        let Some((_, id, face)) = pick_face_hit(&self.doc, &self.cam, rect, pos) else {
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

    /// An edge to put a patch at, with the continuity of the dialog.
    fn edge_to_patch(&self, body: u64, index: usize) -> Option<EdgePick> {
        let b = self.doc.bodies.iter().find(|b| b.id == body)?;
        let edge = (b.cache.edges_meta.iter()).find(|e| e.edge_index == index)?;
        Some(EdgePick {
            body,
            face: edge.face_index,
            at: edge.at,
            level: self.params.surf.patch_level(),
        })
    }

    fn picks_edges(&self) -> bool {
        self.create_tool.is_some_and(CreateTool::picks_edges)
    }

    /// The edges of two objects that lie closest together, those of the first one first.
    fn nearest_edges(&self) -> Vec<EdgePick> {
        let [a, b] = self.selected_ids[..] else {
            return Vec::new();
        };
        let of = |id: u64| {
            let body = self.doc.bodies.iter().filter(move |b| b.id == id);
            body.flat_map(|b| b.cache.edges_meta.iter())
        };
        let gap = |x: &EdgeMeta, y: &EdgeMeta| {
            let far = |p: DVec3| {
                (y.points.windows(2))
                    .map(|w| distance(p, [w[0], w[1]]))
                    .fold(f64::INFINITY, f64::min)
            };
            [x.start(), x.points[x.points.len() / 2], x.end()]
                .map(far)
                .iter()
                .sum::<f64>()
        };
        // Only a whole side can move.
        let pairs = of(a)
            .filter(|x| x.side.is_some())
            .flat_map(|x| of(b).map(move |y| (gap(x, y), x.edge_index, y.edge_index)));
        pairs
            .min_by(|p, q| p.0.total_cmp(&q.0))
            .and_then(|(_, x, y)| Some(vec![self.edge_to_patch(a, x)?, self.edge_to_patch(b, y)?]))
            .unwrap_or_default()
    }

    /// The edges picked already when the tool opens.
    pub(crate) fn edges_to_start_with(&self, tool: CreateTool) -> Vec<EdgePick> {
        if tool == CreateTool::Match && self.picked_edges.is_none() {
            return self.nearest_edges();
        }
        let picked = self.picked_edges.iter();
        picked
            .filter(|_| tool.picks_edges())
            .flat_map(|p| p.edge_indices.iter().map(|i| (p.body_id, *i)))
            .filter_map(|(body, i)| self.edge_to_patch(body, i))
            .collect()
    }

    /// The objects of the clicked edges, and the curves that were selected, are what the patch is
    /// made of.
    pub(crate) fn select_picked_edges(&mut self) {
        let edges = &self.params.surf.edges;
        if !self.picks_edges() || edges.is_empty() {
            return;
        }
        self.selected_ids = if self.create_tool == Some(CreateTool::Match) {
            Vec::new()
        } else {
            self.selected_curve_ids()
        };
        for e in edges {
            if !self.selected_ids.contains(&e.body) {
                self.selected_ids.push(e.body);
            }
        }
    }

    /// A click on an edge or a curve takes it for the patch, and a second one lets it go. `false`
    /// where there is neither, or only a surface to select as a whole.
    pub(crate) fn pick_edge_to_patch(&mut self, rect: Rect, pos: Pos2) -> bool {
        let matches = self.create_tool == Some(CreateTool::Match);
        if !self.picks_edges() || self.changed_feature().is_some() {
            return false;
        }
        if let Some(id) = pick_curve_body(&self.doc, &self.last_vp, rect, pos).filter(|_| !matches)
        {
            match self.selected_ids.iter().position(|i| *i == id) {
                Some(k) => {
                    self.selected_ids.remove(k);
                }
                None => self.selected_ids.push(id),
            }
            return true;
        }
        let Some(edge) = pick_edge(&self.doc, &self.cam, &self.last_vp, rect, pos)
            .and_then(|(body, index)| self.edge_to_patch(body, index))
        else {
            // A click beside the edges does not lose them.
            return (matches || !self.params.surf.edges.is_empty())
                && pick_face_hit(&self.doc, &self.cam, rect, pos).is_some();
        };
        let surf = &mut self.params.surf;
        let same = |e: &EdgePick| EdgePick { level: 0, ..*e } == EdgePick { level: 0, ..edge };
        if let Some(k) = surf.edges.iter().position(same) {
            surf.edges.remove(k);
        } else {
            // A third edge to match takes the place of the one that the first goes to.
            if matches {
                surf.edges.truncate(1);
            }
            surf.edges.push(edge);
        }
        surf.edge_side = 0;
        if surf.edges.is_empty() {
            self.selected_ids = self.selected_curve_ids();
        }
        self.select_picked_edges();
        true
    }

    /// The edges of this object that the patch goes to, and whether the dialog sets that one.
    pub(crate) fn patch_edges<'a>(&'a self, body: &'a SceneBody) -> Vec<(&'a EdgeMeta, bool)> {
        if !self.picks_edges() {
            return Vec::new();
        }
        let matches = self.create_tool == Some(CreateTool::Match);
        let surf = &self.params.surf;
        (surf.edges.iter().enumerate())
            .filter(|(_, p)| p.body == body.id)
            .filter_map(|(k, p)| {
                let edges = body.cache.edges_meta.iter();
                let edge = (edges.filter(|e| e.face_index == p.face)).min_by(|a, b| {
                    let far = |e: &EdgeMeta| (e.at - p.at).length();
                    far(a).total_cmp(&far(b))
                })?;
                Some((edge, k + 1 == if matches { 1 } else { surf.edge_side }))
            })
            .collect()
    }

    /// Starts a tool that changes a surface with what is picked already.
    pub(crate) fn start_changing_surface(&mut self, tool: CreateTool) {
        if !tool.changes_surface() {
            return;
        }
        let extends = tool == CreateTool::ExtendSurface;
        self.params.face = usize::from(extends);
        self.params.side = if extends { "u1" } else { "auto" }.into();
        self.params.edge_at = None;
        if let Some(f) = self.picked_face.clone() {
            self.params.face = f.face_index + 1;
            self.selected_ids = vec![f.body_id];
        } else if let Some(e) = self.picked_edges.clone()
            && let Some(index) = e.edge_indices.first()
        {
            self.change_at_edge(e.body_id, *index);
        }
        // Trims may have cut that side off.
        if extends
            && let Some(&id) = self.selected_ids.first()
            && let Some(body) = self.doc.bodies.iter().find(|b| b.id == id)
            && self.edge_to_change(body).is_none()
            && let Some(edge) =
                (body.cache.edges_meta.iter()).find(|e| e.face_index + 1 == self.params.face)
        {
            self.change_at_edge(id, edge.edge_index);
        }
    }

    /// Puts the running tool at an edge. Only Extend goes on from one that a trim has cut.
    fn change_at_edge(&mut self, id: u64, index: usize) -> bool {
        let body = self.doc.bodies.iter().find(|b| b.id == id);
        let edge = body.and_then(|b| b.cache.edges_meta.iter().find(|e| e.edge_index == index));
        let Some((face, side, at)) = edge.map(|e| (e.face_index, e.side, e.at)) else {
            return false;
        };
        let name = match side {
            Some(EdgeSide::U0) => "u0",
            Some(EdgeSide::U1) => "u1",
            Some(EdgeSide::V0) => "v0",
            Some(EdgeSide::V1) => "v1",
            None if self.create_tool == Some(CreateTool::ExtendSurface) => "click",
            None => return false,
        };
        self.selected_ids = vec![id];
        self.params.face = face + 1;
        self.params.side = name.into();
        self.params.edge_at = side.is_none().then_some([at.x, at.y]);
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
        let face = self.params.face.checked_sub(1)?;
        let edges = (body.cache.edges_meta.iter()).filter(|e| e.face_index == face);
        if self.params.side == "click" {
            let [x, y] = self.params.edge_at?;
            let far = |e: &EdgeMeta| (e.at.x - x).hypot(e.at.y - y);
            return edges.min_by(|a, b| far(a).total_cmp(&far(b)));
        }
        let side = parse_side(&self.params.side)?;
        let is_on = |e: &&EdgeMeta| e.side.map_or_else(|| lies_on(e.at, side), |s| s == side);
        edges.into_iter().find(is_on)
    }
}

/// Whether a place, given as shares of the parameters, is on a side of the surface.
fn lies_on(at: DVec2, side: EdgeSide) -> bool {
    let far = match side {
        EdgeSide::U0 => at.x,
        EdgeSide::U1 => 1.0 - at.x,
        EdgeSide::V0 => at.y,
        EdgeSide::V1 => 1.0 - at.y,
    };
    far.abs() < 1e-9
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
        assert!(!app.selection_text().1);
        assert!(!app.pick_face_to_blend(rect, Pos2::new(2.0, 2.0)));
        assert!(app.pick_face_to_blend(rect, seen[0]));
        fillet(&mut app).unwrap();
    }

    #[test]
    fn two_surfaces_are_matched_at_their_nearest_edges_and_clicks_change_that() {
        let mut app = StudioApp::new_headless();
        app.doc.load_preset("surface_tools").unwrap();
        app.sync_doc_changed();
        let panels: Vec<u64> = (app.doc.bodies.iter())
            .filter(|b| b.name.starts_with("Panel"))
            .map(|b| b.id)
            .collect();
        app.doc.bodies.retain(|b| panels.contains(&b.id));
        app.sync_doc_changed();
        app.selected_ids = vec![panels[1], panels[0]];
        app.open_tool(CreateTool::Match);
        let edges = app.params.surf.edges.clone();
        assert_eq!(edges.len(), 2);
        assert!(edges[0].body == panels[1] && edges[1].body == panels[0]);
        assert!(app.selection_text().1);
        // The one that moves is marked.
        let marked = |app: &StudioApp, id: u64| {
            let body = app.doc.bodies.iter().find(|b| b.id == id).unwrap();
            app.patch_edges(body)
                .iter()
                .map(|e| e.1)
                .collect::<Vec<_>>()
        };
        assert_eq!(marked(&app, panels[1]), [true]);
        app.set_command_value("swap", 1.0);
        assert_eq!(app.params.surf.edges, [edges[1], edges[0]]);
        assert_eq!(marked(&app, panels[1]), [false]);
        app.set_command_value("swap", 0.0);
        app.confirm_live_command();
        assert!(app.create_tool.is_none() && !app.toast_err, "{}", app.toast);
        assert!(app.toast.starts_with("G2 reached"), "{}", app.toast);

        // The step opens again with the same edges.
        let step = app.doc.features.last().unwrap().id;
        app.reopen_feature(step);
        assert_eq!(app.create_tool, Some(CreateTool::Match));
        assert_eq!(app.params.surf.edges, edges);
        app.set_command_value("continuity", 3.0);
        app.confirm_live_command();
        assert!(!app.toast_err, "{}", app.toast);
        assert_eq!(app.doc.nodes_of(panels[1]).len(), 1);

        // With nothing selected, clicks pick them one by one.
        app.selected_ids.clear();
        app.open_tool(CreateTool::Match);
        assert!(app.params.surf.edges.is_empty() && !app.selection_text().1);
        let rect = Rect::from_min_size(Pos2::ZERO, egui::vec2(1000.0, 800.0));
        app.cam.frame_scene(&app.doc, &[]);
        app.build_viewport_frame(rect);
        let seen = |app: &StudioApp, id: u64, k: usize| {
            let body = app.doc.bodies.iter().find(|b| b.id == id).unwrap();
            let e = &body.cache.edges_meta[k];
            let p = e.points[e.points.len() / 2];
            project_to_screen(p, &app.last_vp, rect).unwrap().0
        };
        for (n, (id, k)) in [(panels[0], 0), (panels[1], 1), (panels[1], 0)]
            .into_iter()
            .enumerate()
        {
            let at = seen(&app, id, k);
            assert!(app.pick_edge_to_patch(rect, at));
            assert_eq!(app.params.surf.edges.len(), (n + 1).min(2));
        }
        assert_eq!(app.params.surf.edges[0].body, panels[0]);
    }

    #[test]
    fn clicks_on_edges_and_curves_make_a_patch() {
        let mut app = with_box();
        let id = app.doc.bodies[0].id;
        let rect = Rect::from_min_size(Pos2::ZERO, egui::vec2(1000.0, 800.0));
        app.build_viewport_frame(rect);
        let cache = app.doc.bodies[0].cache.clone();
        let top = cache.aabb_max.z;
        let middles: Vec<DVec3> = (cache.edges_meta.iter())
            .filter(|e| e.points.iter().all(|p| p.z > top - 1e-6))
            .map(|e| e.points[e.points.len() / 2])
            .collect();
        assert_eq!(middles.len(), 4);
        app.open_tool(CreateTool::EnergyPatch);
        let click = |app: &mut StudioApp, p: DVec3| {
            let pos = project_to_screen(p, &app.last_vp, rect).unwrap().0;
            assert!(app.pick_edge_to_patch(rect, pos));
        };
        for (k, p) in middles.iter().enumerate() {
            click(&mut app, *p);
            assert_eq!(app.params.surf.edges.len(), k + 1);
            assert_eq!(app.selected_ids, [id]);
            // The dialog offers to make it from the third edge on.
            assert_eq!(app.selection_text().1, k >= 2, "{k}");
        }
        // Each can have its own continuity, and a second click lets one go.
        app.set_command_value("continuity", 1.0);
        app.set_command_value("side", 2.0);
        app.set_command_value("continuity", 3.0);
        let levels = |app: &StudioApp| -> Vec<usize> {
            app.params.surf.edges.iter().map(|e| e.level).collect()
        };
        assert_eq!(levels(&app), [1, 3, 1, 1]);
        let body = &app.doc.bodies[0];
        assert_eq!(app.patch_edges(body).iter().filter(|e| e.1).count(), 1);
        click(&mut app, middles[1]);
        assert_eq!(levels(&app), [1, 1, 1]);
        // A curve can be the last side.
        let edge = |p: DVec3| {
            let far = |e: &&EdgeMeta| (e.points[e.points.len() / 2] - p).length();
            let edges = cache.edges_meta.iter();
            edges.min_by(|a, b| far(a).total_cmp(&far(b))).unwrap()
        };
        let (a, b) = (edge(middles[1]).start(), edge(middles[1]).end());
        let line = format!(
            r#"{{"op":"create_curve","kind":"polyline","points3":{:?}}}"#,
            [a.x, a.y, a.z, b.x, b.y, b.z]
        );
        app.doc.execute_command(&line).unwrap();
        app.doc_rev += 1;
        app.build_viewport_frame(rect);
        click(&mut app, middles[1]);
        assert_eq!(app.selected_ids.len(), 2);
        app.set_command_value("continuity", 0.0);
        app.confirm_live_command();
        assert!(!app.toast_err, "{}", app.toast);
        let made = app.doc.bodies.last().unwrap();
        assert!((made.cache.aabb_min.z - top).abs() < 1e-3, "{}", app.toast);
        // Opened again it knows its edges.
        let step = app.doc.features.last().unwrap().id;
        app.reopen_feature(step);
        assert_eq!(app.params.surf.edges.len(), 3);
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
    fn a_click_on_a_cut_edge_extends_the_surface_there() {
        let mut app = StudioApp::new_headless();
        app.doc.load_preset("empty").unwrap();
        for c in [
            r#"{"op":"create_box","w":4,"d":4,"h":1,"z":0}"#,
            r#"{"op":"create_curve","kind":"circle","r":1,"oz":1}"#,
        ] {
            app.doc.execute_command(c).unwrap();
        }
        let (id, ring) = (app.doc.bodies[0].id, app.doc.bodies[1].id);
        let top = (app.doc.bodies[0].cache.faces_meta.iter())
            .find(|f| f.normal.z.abs() > 0.9 && f.centroid.z > 0.9)
            .unwrap()
            .face_index;
        let trim = format!(
            r#"{{"op":"trim_surface","id":{id},"face":{},"by":[{ring}],"at":[0,0,1],"live":true}}"#,
            top + 1
        );
        app.doc.run(&trim, &app.eng.formulas).unwrap();
        app.doc_rev += 1;
        app.doc
            .bodies
            .iter_mut()
            .find(|b| b.id == ring)
            .unwrap()
            .visible = false;
        app.selected_ids = vec![id];
        let rect = Rect::from_min_size(Pos2::ZERO, egui::vec2(1000.0, 800.0));
        app.build_viewport_frame(rect);
        app.open_tool(CreateTool::ExtendSurface);
        let pos = project_to_screen(DVec3::new(0.0, 1.0, 1.0), &app.last_vp, rect);
        assert!(app.pick_edge_to_change(rect, pos.unwrap().0));
        assert_eq!(
            (app.params.face, app.params.side.as_str()),
            (top + 1, "click")
        );
        let body = app.doc.bodies.iter().find(|b| b.id == id).unwrap();
        assert!(app.edge_to_change(body).unwrap().length > 6.0);
        // The dot goes from the edge into the hole.
        let dot = &app.create_handles(CreateTool::ExtendSurface)[0];
        let foot = dot.foot.unwrap();
        assert!((foot.x.hypot(foot.y) - 1.0).abs() < 1e-3);
        app.set_command_value("length", 0.5);
        let (_, json) = app.create_json(CreateTool::ExtendSurface).unwrap();
        app.doc.run(&json, &app.eng.formulas).unwrap();
        let hole = |doc: &crate::document::state::StudioDoc| -> [DVec3; 2] {
            let body = doc.bodies.iter().find(|b| b.id == id).unwrap();
            let f = &body.kind.faces()[top];
            let points = f.inner_loops[0].points_uv.iter();
            let points = points
                .map(|p| kernel_geom::ParametricSurface::evaluate(&f.surface, p.x, p.y).point);
            points.fold(
                [DVec3::splat(f64::MAX), DVec3::splat(f64::MIN)],
                |[l, h], p| [l.min(p), h.max(p)],
            )
        };
        let [low, high] = hole(&app.doc);
        assert!((high.x - 0.5).abs() < 5e-3 && (low.x + 0.5).abs() < 5e-3);
        // It still follows the curve that made the hole.
        let step = format!(r#"{{"op":"translate","ids":[{ring}],"dx":0.5}}"#);
        app.doc.run(&step, &app.eng.formulas).unwrap();
        assert!(app.doc.features.iter().all(|f| !f.status.is_error()));
        let [low, high] = hole(&app.doc);
        assert!(
            (high.x - 1.0).abs() < 5e-3 && low.x.abs() < 5e-3,
            "{low:?} {high:?}"
        );
        // Reopened it knows its edge.
        let step = app
            .doc
            .features
            .iter()
            .find(|f| f.op == "extend_surface")
            .unwrap()
            .id;
        app.reopen_feature(step);
        assert!(app.params.side == "click" && app.params.edge_at.is_some());
        app.set_command_value("length", 0.25);
        app.confirm_live_command();
        assert!(!app.toast_err, "{}", app.toast);
        let [low, high] = hole(&app.doc);
        assert!((high.x - low.x - 1.5).abs() < 1e-2);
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
