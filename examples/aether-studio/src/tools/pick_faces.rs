//! Picking the two surfaces that a fillet goes between, the edges around a patch, and the edge that
//! a surface is changed at.

use eframe::egui::{Pos2, Rect};
use kernel_geom::{EdgeSide, ParametricSurface, nearest_on_surface};
use kernel_math::{DVec2, DVec3};

use crate::app::options::CreateTool;
use crate::app::state::StudioApp;
use crate::commands::lines::lines_in_view;
use crate::document::state::SceneBody;
use crate::objects::display::EdgeMeta;
use crate::selection::pick::{pick_curve_body, pick_edge, pick_face_hit, pick_surface};
use crate::selection::state::SelectMode;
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

    /// The edge that a click takes for the running tool.
    fn edge_under(&self, rect: Rect, pos: Pos2) -> Option<(u64, usize)> {
        pick_edge(&self.doc, &self.cam, &self.last_vp, rect, pos).or_else(|| {
            let two = matches!(
                self.create_tool,
                Some(CreateTool::Match | CreateTool::FreeformBlend)
            );
            let more = two && self.params.surf.edges.len() < 2;
            more.then(|| self.edge_beside(rect, pos)).flatten()
        })
    }

    /// The place on a surface that the line of the running tool goes through after a click: the
    /// object, the number of its surface from 1, and the shares of the parameters.
    fn place_under(&self, rect: Rect, pos: Pos2) -> Option<(u64, usize, [f64; 2])> {
        let tool = self.create_tool.filter(|t| t.takes_place())?;
        if tool == CreateTool::SurfaceCurves
            && pick_curve_body(&self.doc, &self.last_vp, rect, pos).is_some()
        {
            return None;
        }
        let (p, id, face) = pick_face_hit(&self.doc, &self.cam, rect, pos)?;
        let ids = self.create_ids(tool);
        // A second surface is for where the two cross, and a step stays at its surface.
        let free = tool == CreateTool::DivideSurface && self.changed_feature().is_none();
        if !free && !ids.is_empty() && ids != [id] {
            return None;
        }
        let face = usize::try_from(face).ok()?;
        let faces = self.doc.body(id)?.kind.faces();
        let s = &faces.get(face)?.surface;
        let (uv, _) = nearest_on_surface(s, p);
        let share = |x: f64, (a, b): (f64, f64)| {
            (((x - a) / (b - a)).clamp(0.0, 1.0) * 1000.0).round() / 1000.0
        };
        let at = [share(uv.x, s.domain_u()), share(uv.y, s.domain_v())];
        Some((id, face + 1, at))
    }

    /// A click on a surface puts the line of the running tool there.
    pub(crate) fn pick_place_on_surface(&mut self, rect: Rect, pos: Pos2) -> bool {
        let Some((id, face, at)) = self.place_under(rect, pos) else {
            return false;
        };
        if self.changed_feature().is_none() {
            self.selected_ids = vec![id];
        }
        (self.params.face, self.params.line_at) = (face, at);
        true
    }

    /// The object that a click takes for the running tool.
    fn object_under(&self, tool: CreateTool, rect: Rect, pos: Pos2) -> Option<u64> {
        pick_curve_body(&self.doc, &self.last_vp, rect, pos).or_else(|| {
            let hit = pick_surface(&self.doc, &self.cam, rect, pos);
            hit.map(|h| h.0).filter(|_| !tool.picks_curves_only())
        })
    }

    /// A click on an object takes it for the running tool, and a second one lets it go. A click
    /// beside them changes nothing. `false` if no tool collects objects.
    pub(crate) fn pick_object_for_tool(&mut self, rect: Rect, pos: Pos2) -> bool {
        let Some(tool) = self.create_tool.filter(|t| t.picks_bodies()) else {
            return false;
        };
        if self.select_mode != SelectMode::Body
            || self.changed_feature().is_some()
            || tool == CreateTool::TrimSurface
        {
            return false;
        }
        // These take their surfaces and edges themselves, and get here only beside them.
        let own = tool == CreateTool::SurfaceFillet
            || matches!(tool, CreateTool::Match | CreateTool::FreeformBlend);
        let Some(id) = (self.object_under(tool, rect, pos)).filter(|_| !own) else {
            if tool.takes_edges_as_curves() {
                self.pick_edge_as_curve(rect, pos);
            }
            return true;
        };
        if tool.picks_one() {
            self.select_body(id, false);
        } else {
            if tool == CreateTool::RoundCurves && !self.selected_ids.contains(&id) {
                self.selected_ids.truncate(1);
            }
            self.select_body(id, true);
            if self.selected_ids.last() == Some(&id) {
                self.loft_goes_on_from(id);
            }
        }
        true
    }

    /// A loft or a sweep from an edge or to one runs on from the surface there, unless this was chosen.
    fn loft_goes_on_from(&mut self, curve: u64) {
        if self.create_tool == Some(CreateTool::Sweep) {
            // Only with a third curve is it known that the first two are rails.
            if self.selected_ids.len() == 3 {
                for (k, id) in self.selected_ids.iter().take(2).enumerate() {
                    if self.edge_curves.contains(id) && self.params.sweep_from[k] == "free" {
                        self.params.sweep_from[k] = "G1".into();
                    }
                }
            }
            return;
        }
        if self.create_tool != Some(CreateTool::Loft) {
            return;
        }
        let from_edge = self.edge_curves.contains(&curve);
        let end = &mut self.params.loft_ends[usize::from(self.selected_ids.len() > 1)];
        if from_edge && end == "free" {
            *end = "G1".into();
        } else if !from_edge && self.selected_ids.len() > 1 {
            // What was the last curve is one in the middle now.
            *end = "free".into();
        }
    }

    /// Makes a curve from the edge that was clicked, and takes it for the running tool.
    fn pick_edge_as_curve(&mut self, rect: Rect, pos: Pos2) {
        let Some((id, edge)) = pick_edge(&self.doc, &self.cam, &self.last_vp, rect, pos) else {
            return;
        };
        self.take_edge_as_curve(id, edge);
    }

    fn take_edge_as_curve(&mut self, id: u64, edge: usize) {
        let picked = self.selected_ids.clone();
        let meta = (self.doc.body(id))
            .and_then(|b| b.cache.edges_meta.iter().find(|m| m.edge_index == edge));
        let Some((face, at)) = meta.map(|m| (m.face_index, m.at)) else {
            return;
        };
        let json = format!(
            r#"{{"op":"extract_edge_curve","id":{id},"edges":[{edge}],"at":[{face},{:?},{:?}],"live":true}}"#,
            at.x, at.y
        );
        if self.exec_cmd(&json, false)
            && let Some(new) = self.doc.bodies.last().map(|b| b.id)
        {
            self.edge_curves.push(new);
            self.selected_ids = picked;
            self.select_body(new, true);
            self.set_toast("The edge is taken as a curve", false);
            self.loft_goes_on_from(new);
        }
    }

    /// Lights up what a click takes for the running tool. `false` if that is a whole object.
    pub(crate) fn hover_for_tool(&mut self, rect: Rect, pos: Pos2) -> bool {
        if let Some((id, face, at)) = self.place_under(rect, pos)
            && let Some(body) = self.doc.body(id)
            && let Some(f) = body.kind.faces().get(face - 1)
        {
            self.hover_lines = lines_in_view(f, at, &self.params.line_way);
            return true;
        }
        if self.changed_feature().is_some() {
            return false;
        }
        if self.create_tool == Some(CreateTool::SurfaceFillet) {
            let hit = pick_face_hit(&self.doc, &self.cam, rect, pos);
            self.hover_face = hit.and_then(|(_, id, f)| Some((id, usize::try_from(f).ok()?)));
            return true;
        }
        if let Some(tool) = self.create_tool.filter(|t| t.picks_curves_only()) {
            self.hover_body_id = self.object_under(tool, rect, pos);
            if self.hover_body_id.is_none() && tool.takes_edges_as_curves() {
                self.hover_edge = pick_edge(&self.doc, &self.cam, &self.last_vp, rect, pos);
            }
            return true;
        }
        if !self.picks_edges() && !self.is_at_edge() {
            return false;
        }
        let curves = self.picks_edges() && self.create_tool != Some(CreateTool::Match);
        let curve = pick_curve_body(&self.doc, &self.last_vp, rect, pos).filter(|_| curves);
        if curve.is_some() {
            self.hover_body_id = curve;
        } else {
            self.hover_edge = self.edge_under(rect, pos);
        }
        true
    }

    /// The edge next to the place on a surface that was clicked, unless it is taken already.
    fn edge_beside(&self, rect: Rect, pos: Pos2) -> Option<(u64, usize)> {
        let (p, id, face) = pick_face_hit(&self.doc, &self.cam, rect, pos)?;
        let body = self.doc.body(id)?;
        let far = |e: &EdgeMeta| {
            (e.points.windows(2))
                .map(|w| distance(p, [w[0], w[1]]))
                .fold(f64::INFINITY, f64::min)
        };
        let edge = (body.cache.edges_meta.iter())
            .filter(|e| usize::try_from(face) == Ok(e.face_index))
            .min_by(|a, b| far(a).total_cmp(&far(b)))?;
        let pick = self.edge_to_patch(id, edge.edge_index)?;
        let taken = |e: &EdgePick| (e.body, e.face, e.at) == (pick.body, pick.face, pick.at);
        (!self.params.surf.edges.iter().any(taken)).then_some((id, edge.edge_index))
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
        let moves = self.create_tool == Some(CreateTool::Match);
        let pairs = of(a)
            .filter(|x| !moves || x.side.is_some())
            .flat_map(|x| of(b).map(move |y| (gap(x, y), x.edge_index, y.edge_index)));
        pairs
            .min_by(|p, q| p.0.total_cmp(&q.0))
            .and_then(|(_, x, y)| Some(vec![self.edge_to_patch(a, x)?, self.edge_to_patch(b, y)?]))
            .unwrap_or_default()
    }

    /// The edges picked already when the tool opens.
    pub(crate) fn edges_to_start_with(&self, tool: CreateTool) -> Vec<EdgePick> {
        let two = matches!(tool, CreateTool::Match | CreateTool::FreeformBlend);
        if two && self.picked_edges.is_none() {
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
        let blends = self.create_tool == Some(CreateTool::FreeformBlend);
        if !self.picks_edges() || self.changed_feature().is_some() {
            return false;
        }
        if let Some(id) = pick_curve_body(&self.doc, &self.last_vp, rect, pos).filter(|_| !matches)
        {
            match self.selected_ids.iter().position(|i| *i == id) {
                Some(k) => {
                    self.selected_ids.remove(k);
                }
                None if blends => {
                    // It takes the place of the second side.
                    let edges = &mut self.params.surf.edges;
                    edges.truncate(1);
                    let curves = self.selected_curve_ids();
                    let keep = curves.into_iter().take(1 - self.params.surf.edges.len());
                    self.selected_ids = keep.chain([id]).collect();
                    self.params.surf.flip_back();
                    self.select_picked_edges();
                }
                None => self.selected_ids.push(id),
            }
            return true;
        }
        let edge = self.edge_under(rect, pos);
        let edge = edge.and_then(|(body, index)| self.edge_to_patch(body, index));
        let Some(edge) = edge else {
            // A click beside the edges does not lose them.
            return (matches || blends || !self.params.surf.edges.is_empty())
                && pick_face_hit(&self.doc, &self.cam, rect, pos).is_some();
        };
        let mut drops_curves = false;
        let surf = &mut self.params.surf;
        let same = |e: &EdgePick| EdgePick { level: 0, ..*e } == EdgePick { level: 0, ..edge };
        if let Some(k) = surf.edges.iter().position(same) {
            surf.edges.remove(k);
        } else {
            // A third edge to match takes the place of the one that the first goes to.
            if matches || blends {
                surf.edges.truncate(1);
            }
            if blends {
                surf.flip_back();
                if !surf.edges.is_empty() {
                    drops_curves = true;
                }
            }
            surf.edges.push(edge);
        }
        surf.edge_side = 0;
        if surf.edges.is_empty() {
            self.selected_ids = self.selected_curve_ids();
        } else if drops_curves {
            self.selected_ids.clear();
        }
        self.select_picked_edges();
        true
    }

    /// What each pick of the running tool is for, and where in the view to say so.
    pub(crate) fn pick_labels(&self) -> Vec<(DVec3, String)> {
        let Some(tool) = self.create_tool else {
            return Vec::new();
        };
        let count = self.params.surf.edges.len();
        if self.picks_edges() && count > 0 {
            let name = |k: usize| match (tool, k) {
                (CreateTool::Match, 0) => "Moves".into(),
                (CreateTool::Match, _) => "Stays".into(),
                (CreateTool::FreeformBlend, 0) => "First".into(),
                (CreateTool::FreeformBlend, _) => "Second".into(),
                _ => (k + 1).to_string(),
            };
            let place = |p: &EdgePick| {
                let edges = self.doc.body(p.body)?.cache.edges_meta.iter();
                let far = |e: &EdgeMeta| (e.at - p.at).length();
                let edge = (edges.filter(|e| e.face_index == p.face))
                    .min_by(|a, b| far(a).total_cmp(&far(b)))?;
                edge.points.get(edge.points.len() / 2).copied()
            };
            return (self.params.surf.edges.iter().enumerate())
                .filter_map(|(k, p)| Some((place(p)?, name(k))))
                .collect();
        }
        if !matches!(tool, CreateTool::Loft | CreateTool::Sweep) {
            return Vec::new();
        }
        let ids = self.create_ids(tool);
        let name = |k: usize| match (tool, ids.len(), k) {
            (CreateTool::Sweep, 3.., 0 | 1) => format!("Rail {}", k + 1),
            (CreateTool::Sweep, 3.., 2) => "Profile".into(),
            (CreateTool::Sweep, 3.., _) => "Not used".into(),
            (CreateTool::Sweep, _, 0) => "Path".into(),
            (CreateTool::Sweep, _, _) => "Profile".into(),
            _ => (k + 1).to_string(),
        };
        (ids.iter().enumerate())
            .filter_map(|(k, id)| {
                let lines = &self.doc.body(*id)?.cache.edge_lines;
                Some((lines.get(lines.len() / 2)?[0], name(k)))
            })
            .collect()
    }

    /// The edges of this object that the patch goes to, and whether the dialog sets that one.
    pub(crate) fn patch_edges<'a>(&'a self, body: &'a SceneBody) -> Vec<(&'a EdgeMeta, bool)> {
        if !self.picks_edges() {
            return Vec::new();
        }
        let two = matches!(
            self.create_tool,
            Some(CreateTool::Match | CreateTool::FreeformBlend)
        );
        let surf = &self.params.surf;
        (surf.edges.iter().enumerate())
            .filter(|(_, p)| p.body == body.id)
            .filter_map(|(k, p)| {
                let edges = body.cache.edges_meta.iter();
                let edge = (edges.filter(|e| e.face_index == p.face)).min_by(|a, b| {
                    let far = |e: &EdgeMeta| (e.at - p.at).length();
                    far(a).total_cmp(&far(b))
                })?;
                Some((edge, k + 1 == if two { 1 } else { surf.edge_side }))
            })
            .collect()
    }

    /// Starts a tool that changes a surface with what is picked already.
    pub(crate) fn start_changing_surface(&mut self, tool: CreateTool) {
        if !tool.changes_surface() && !tool.takes_place() {
            return;
        }
        let extends = tool == CreateTool::ExtendSurface;
        self.params.face = usize::from(extends || tool.takes_place());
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
    fn a_blend_goes_between_the_clicked_edges() {
        let mut app = StudioApp::new_headless();
        app.doc.load_preset("surface_tools").unwrap();
        let id = |app: &StudioApp, name: &str| {
            let b = app.doc.bodies.iter().find(|b| b.name == name);
            b.unwrap().id
        };
        let [a, b, c] = ["Panel A", "Panel B", "Curve on Panel A"].map(|n| id(&app, n));
        app.doc.bodies.retain(|x| [a, b, c].contains(&x.id));
        app.sync_doc_changed();
        let rect = Rect::from_min_size(Pos2::ZERO, egui::vec2(1000.0, 800.0));
        app.cam.frame_scene(&app.doc, &[]);
        app.build_viewport_frame(rect);
        let click = |app: &mut StudioApp, p: DVec3| {
            let at = project_to_screen(p, &app.last_vp, rect).unwrap().0;
            assert!(app.pick_edge_to_patch(rect, at));
        };
        // Not in the middle, where the curve ends.
        let place = |app: &StudioApp, id: u64, k: usize| {
            let e = &app.doc.body(id).unwrap().cache.edges_meta[k];
            e.points[e.points.len() / 4]
        };

        // What a click takes lights up before.
        app.open_tool(CreateTool::FreeformBlend);
        let p = place(&app, b, 1);
        let at = project_to_screen(p, &app.last_vp, rect).unwrap().0;
        assert!(app.hover_for_tool(rect, at));
        assert_eq!(app.hover_edge, Some((b, 1)));
        app.open_tool(CreateTool::SurfaceFillet);
        app.hover_edge = None;
        assert!(app.hover_for_tool(rect, at) && app.hover_edge.is_none());

        // Two selected surfaces start with the edges that face each other.
        app.selected_ids = vec![a, b];
        app.open_tool(CreateTool::FreeformBlend);
        assert_eq!(app.params.surf.edges.len(), 2);

        // One after the other. The third takes the place of the second.
        app.selected_ids.clear();
        app.open_tool(CreateTool::FreeformBlend);
        for (k, (body, edge)) in [(a, 0), (b, 1), (b, 0)].into_iter().enumerate() {
            let p = place(&app, body, edge);
            click(&mut app, p);
            assert_eq!(app.params.surf.edges.len(), (k + 1).min(2));
            assert_eq!(app.selection_text().1, k > 0);
        }
        // A curve does so as well, and an edge takes its place again.
        let on_curve = app.doc.body(c).unwrap().cache.edge_lines[3][0];
        click(&mut app, on_curve);
        assert_eq!(app.params.surf.edges.len(), 1);
        assert!(app.selected_ids.contains(&c) && app.selection_text().1);
        let p = place(&app, b, 1);
        click(&mut app, p);
        assert_eq!(app.params.surf.edges.len(), 2);
        assert!(!app.selected_ids.contains(&c));

        // A click on a surface means its nearest edge.
        let edges = app.params.surf.edges.clone();
        click(&mut app, p);
        let inside = (p * 9.0 + place(&app, b, 0)) / 10.0;
        click(&mut app, inside);
        assert_eq!(app.params.surf.edges, edges);

        let ends = [place(&app, a, 0), p];
        app.confirm_live_command();
        assert!(!app.toast_err, "{}", app.toast);
        let made = &app.doc.bodies.last().unwrap().cache;
        for end in ends {
            let far = made.edge_lines.iter().map(|&s| distance(end, s));
            assert!(far.fold(f64::INFINITY, f64::min) < 1e-2);
        }
        let step = app.doc.features.last().unwrap().id;
        app.reopen_feature(step);
        assert_eq!(app.params.surf.edges, edges);
    }

    #[test]
    fn clicks_collect_curves_and_a_miss_loses_none() {
        let mut app = StudioApp::new_headless();
        app.doc.load_preset("surface_tools").unwrap();
        app.doc.bodies.retain(|b| b.name.starts_with("Frame"));
        app.sync_doc_changed();
        let ids: Vec<u64> = app.doc.bodies.iter().map(|b| b.id).collect();
        let rect = Rect::from_min_size(Pos2::ZERO, egui::vec2(1000.0, 800.0));
        app.cam.frame_scene(&app.doc, &[]);
        app.build_viewport_frame(rect);
        let at = |app: &StudioApp, k: usize| {
            let lines = &app.doc.bodies[k].cache.edge_lines;
            let p = lines[lines.len() / 2][0];
            project_to_screen(p, &app.last_vp, rect).unwrap().0
        };
        app.open_tool(CreateTool::Sweep);
        let names = |app: &StudioApp| -> Vec<String> {
            app.pick_labels().into_iter().map(|l| l.1).collect()
        };
        for k in [2, 0] {
            app.handle_viewport_click(rect, at(&app, k), false);
        }
        assert_eq!(app.selected_ids, [ids[2], ids[0]]);
        assert_eq!(names(&app), ["Path", "Profile"]);
        app.handle_viewport_click(rect, Pos2::new(3.0, 3.0), false);
        assert_eq!(app.selected_ids.len(), 2);
        app.handle_viewport_click(rect, at(&app, 1), false);
        assert_eq!(names(&app), ["Rail 1", "Rail 2", "Profile"]);
        app.handle_viewport_click(rect, at(&app, 2), false);
        assert_eq!(app.selected_ids, [ids[0], ids[1]]);
        // One that works on a single curve goes over to the next.
        app.open_tool(CreateTool::ExtendCurve);
        app.handle_viewport_click(rect, at(&app, 3), false);
        assert_eq!(app.selected_ids, [ids[3]]);
    }

    #[test]
    fn a_loft_takes_edges_and_runs_on_from_their_surfaces() {
        let mut app = StudioApp::new_headless();
        app.doc.load_preset("surface_tools").unwrap();
        app.sync_doc_changed();
        let rect = Rect::from_min_size(Pos2::ZERO, egui::vec2(1000.0, 800.0));
        app.cam.frame_scene(&app.doc, &[]);
        app.build_viewport_frame(rect);
        // The edges of the two panels that face each other.
        let edges = ["Panel A", "Panel B"].map(|n| {
            let body = app.doc.bodies.iter().find(|b| b.name == n).unwrap();
            (body.id, body.cache.edges_meta.clone())
        });
        let middle = |e: &EdgeMeta| e.points[e.points.len() / 2];
        let pairs = edges[0]
            .1
            .iter()
            .flat_map(|a| edges[1].1.iter().map(move |b| (a, b)));
        let (a, b) = pairs
            .min_by(|p, q| {
                let far = |(a, b): &(&EdgeMeta, &EdgeMeta)| (middle(a) - middle(b)).length();
                far(p).total_cmp(&far(q))
            })
            .unwrap();
        let clicks = [a, b].map(|e| project_to_screen(middle(e), &app.last_vp, rect).unwrap().0);
        let (n, steps) = (app.doc.bodies.len(), app.doc.features.len());
        app.open_tool(CreateTool::Loft);
        for c in clicks {
            app.handle_viewport_click(rect, c, false);
        }
        assert_eq!((app.selected_ids.len(), app.doc.bodies.len()), (2, n + 2));
        // They go again when it is cancelled.
        app.cancel_live_command();
        assert_eq!((app.doc.bodies.len(), app.doc.features.len()), (n, steps));
        app.open_tool(CreateTool::Loft);
        for c in clicks {
            app.handle_viewport_click(rect, c, false);
        }
        assert_eq!(app.params.loft_ends, ["G1", "G1"]);
        app.set_command_value("start", 2.0);
        app.set_command_value("end", 2.0);
        app.confirm_live_command();
        assert!(
            !app.toast_err && !app.toast.contains("WARNING"),
            "{}",
            app.toast
        );
        let loft = app.doc.bodies.last().unwrap();
        assert_eq!(
            app.doc
                .bodies
                .iter()
                .filter(|b| b.is_inside(loft.id))
                .count(),
            2
        );
        let s = loft.kind.faces()[0].surface.clone();
        // One span across, as Class A surfaces have.
        assert_eq!((s.deg_v(), s.nv()), (5, 6));
        // It follows when a panel is moved or reshaped, and still runs on from it.
        let (loft, panel) = (loft.id, edges[1].0);
        for change in [
            r#""op":"translate","dx":0.2,"dy":0.1,"dz":0.7"#,
            r#""op":"move_cv","cv_index":1,"cv_indices":[1],"dx":0,"dy":0,"dz":0.4"#,
            r#""op":"rotate","axis":"z","deg":8"#,
        ] {
            assert!(app.exec_cmd(&format!(r#"{{"id":{panel},{change}}}"#), false));
            assert!(
                app.toast.contains("Loft followed"),
                "{change}: {}",
                app.toast
            );
            let faces = |id| app.doc.body(id).unwrap().kind.faces();
            let (loft, panel) = (&faces(loft)[0].surface, &faces(panel)[0].surface);
            let (u, v) = (loft.domain_u(), loft.domain_v());
            for k in 0..=10 {
                let at = u.0 + (u.1 - u.0) * f64::from(k) / 10.0;
                let gap = |v| panel.closest_point(loft.evaluate(at, v).point);
                let (pu, pv, _, off) = gap(v.1);
                assert!(off < 1e-5, "{change}: {off}");
                let way = loft.evaluate(at, v.1).normal().unwrap();
                let same = way.dot(panel.evaluate(pu, pv).normal().unwrap());
                assert!(same.abs() > 0.99999, "{change}: {same}");
            }
        }
        // Opened again it knows its ends.
        let step = app.doc.features.last().unwrap().id;
        app.reopen_feature(step);
        assert_eq!(app.params.loft_ends, ["G2", "G2"]);
    }

    #[test]
    fn a_sweep_runs_on_from_the_surfaces_at_its_rails_and_follows_them() {
        let mut app = StudioApp::new_headless();
        app.doc.load_preset("surface_tools").unwrap();
        app.sync_doc_changed();
        let panel = |app: &StudioApp, n: &str| {
            let body = app.doc.bodies.iter().find(|b| b.name == n).unwrap();
            (body.id, body.cache.edges_meta.clone())
        };
        let (a, b) = (panel(&app, "Panel A"), panel(&app, "Panel B"));
        let middle = |e: &EdgeMeta| e.points[e.points.len() / 2];
        let pairs = a.1.iter().flat_map(|x| b.1.iter().map(move |y| (x, y)));
        let far = |(x, y): &(&EdgeMeta, &EdgeMeta)| (middle(x) - middle(y)).length();
        let (x, y) = pairs.min_by(|p, q| far(p).total_cmp(&far(q))).unwrap();
        // An arched profile from one to the other, at their ends.
        let (p, q) = (x.start(), y.start());
        let q = if (y.end() - p).length() < (q - p).length() {
            y.end()
        } else {
            q
        };
        let mid = (p + q) * 0.5 + DVec3::Z * 0.4;
        let points = [p, mid, q].map(|p| [p.x, p.y, p.z]).concat();
        let json = format!(r#"{{"op":"create_curve","kind":"spline","points3":{points:?}}}"#);
        assert!(app.exec_cmd(&json, false), "{}", app.toast);
        let profile = app.doc.bodies.last().unwrap().id;
        app.open_tool(CreateTool::Sweep);
        for (id, edge) in [(a.0, x.edge_index), (b.0, y.edge_index)] {
            app.take_edge_as_curve(id, edge);
        }
        app.select_body(profile, true);
        app.loft_goes_on_from(profile);
        assert_eq!(app.params.sweep_from, ["G1", "G1", "free"]);
        for level in [1.0, 2.0] {
            app.set_command_value("rail_1", level);
            app.set_command_value("rail_2", level);
            let (_, json) = app.create_json(CreateTool::Sweep).unwrap();
            let mut doc = app.doc.without_history();
            let said = doc.execute_command(&json).unwrap();
            assert!(!said.contains("WARNING"), "{said}");
        }
        app.confirm_live_command();
        assert!(
            !app.toast_err && !app.toast.contains("WARNING"),
            "{}",
            app.toast
        );
        let json = format!(
            r#"{{"op":"move_cv","id":{},"cv_index":1,"cv_indices":[1],"dz":0.3}}"#,
            b.0
        );
        assert!(app.exec_cmd(&json, false));
        assert!(app.toast.contains("Sweep followed"), "{}", app.toast);
        let step = app
            .doc
            .features
            .iter()
            .find(|f| f.op == "sweep")
            .unwrap()
            .id;
        app.reopen_feature(step);
        assert_eq!(app.params.sweep_from, ["G2", "G2", "free"]);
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
    fn a_click_on_a_surface_puts_the_line_there() {
        let mut app = with_box();
        let id = app.doc.bodies[0].id;
        let rect = Rect::from_min_size(Pos2::ZERO, egui::vec2(1000.0, 800.0));
        app.build_viewport_frame(rect);
        let (low, high) = (
            app.doc.bodies[0].cache.aabb_min,
            app.doc.bodies[0].cache.aabb_max,
        );
        let p = DVec3::new(
            low.x + 0.3 * (high.x - low.x),
            low.y + 0.6 * (high.y - low.y),
            high.z,
        );
        let pos = project_to_screen(p, &app.last_vp, rect).unwrap().0;
        app.selected_ids.clear();
        app.open_tool(CreateTool::SurfaceCurves);
        app.set_command_value("way", 2.0);
        assert!(app.hover_for_tool(rect, pos));
        let near = |lines: &[[DVec3; 2]]| {
            (lines.iter().flatten())
                .map(|q| (*q - p).length())
                .fold(f64::MAX, f64::min)
        };
        assert!(
            near(&app.hover_lines) < 0.1,
            "the line shows before the click"
        );
        assert!(app.pick_place_on_surface(rect, pos));
        assert_eq!(app.selected_ids, [id]);
        let n = app.doc.bodies.len();
        let (_, json) = app.create_json(CreateTool::SurfaceCurves).unwrap();
        app.doc.execute_command(&json).unwrap();
        assert_eq!(app.doc.bodies.len(), n + 2);
        for b in &app.doc.bodies[n..] {
            let c = &b.cache;
            let inside = [p - c.aabb_min, c.aabb_max - p]
                .iter()
                .all(|d| d.x.min(d.y).min(d.z) > -0.01);
            assert!(inside, "both lines go through the clicked place");
        }
        // The tool to split goes over to the next surface that is clicked.
        app.open_tool(CreateTool::DivideSurface);
        assert!(app.pick_place_on_surface(rect, pos));
        app.confirm_live_command();
        assert!(!app.toast_err, "{}", app.toast);
        // The pieces of a joined object stay in it.
        assert_eq!(app.doc.bodies.len(), n + 2);
        assert_eq!(app.doc.body(id).unwrap().kind.faces().len(), 9);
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
