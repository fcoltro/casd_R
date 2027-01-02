//! Pointing at the piece of a surface to cut off.

use std::sync::mpsc::{Receiver, TryRecvError, channel};

use eframe::egui::{self, CursorIcon, Pos2, Rect};
use kernel_geom::{ParametricSurface, nearest_on_surface};
use kernel_math::DVec3;

use crate::app::options::CreateTool;
use crate::app::state::StudioApp;
use crate::objects::kind::BodyKind;
use crate::selection::pick::pick_face_hit;
use crate::surfaces::trimming::{Cut, divide, lies_on};

/// A piece of a surface, and what cuts it.
#[derive(Debug, Clone, PartialEq)]
pub struct TrimPiece {
    pub id: u64,
    /// Counted from 1.
    pub face: usize,
    /// A point in the middle of the piece, as shares of the parameters.
    pub at: [f64; 2],
    /// On which sides of what cuts it lies.
    pub sides: Vec<u64>,
    pub by: Vec<u64>,
    number: usize,
}

/// What the pieces of a surface follow from.
#[derive(Debug, Clone, PartialEq)]
struct Job {
    doc_rev: u64,
    id: u64,
    face: usize,
    by: Vec<u64>,
    /// Only curves on the surface count.
    touching: bool,
    along: String,
}

#[derive(Debug)]
struct Pieces {
    cut: Cut,
    /// The lines around each piece.
    rims: Vec<Vec<[DVec3; 2]>>,
}

type Outcome = Result<Pieces, String>;

/// The pieces of the surface under the cursor. They are found in a thread of their own.
#[derive(Debug, Default)]
pub struct TrimPieces {
    running: Option<(Job, Receiver<Outcome>)>,
    done: Option<(Job, Outcome)>,
    /// What the dialog says about the place under the cursor, and whether it can be cut.
    note: Option<(String, bool)>,
}

impl TrimPieces {
    fn finish(&mut self, wait: bool) {
        let Some((_, result)) = &self.running else {
            return;
        };
        let outcome = match result.try_recv() {
            Err(TryRecvError::Empty) if !wait => return,
            Err(TryRecvError::Empty) => result.recv().map_err(|e| e.to_string()),
            other => other.map_err(|e| e.to_string()),
        };
        let outcome = outcome.unwrap_or_else(|_| Err("This surface could not be cut".into()));
        self.done = self.running.take().map(|(job, _)| (job, outcome));
    }
}

impl StudioApp {
    /// What can cut a surface: the other selected objects, or everything visible without any.
    /// Then curves have to be on the surface, and the second value is `true`.
    fn trim_cutters(&self, id: u64) -> (Vec<u64>, bool) {
        let cuts = |b: &&crate::document::state::SceneBody| {
            b.id != id
                && self.doc.shown(b)
                && (matches!(b.kind, BodyKind::Curve3D { .. }) || !b.kind.faces().is_empty())
        };
        let all: Vec<u64> = (self.doc.bodies.iter())
            .filter(cuts)
            .map(|b| b.id)
            .collect();
        let chosen = |b: &u64| self.selected_ids.contains(b);
        if all.iter().any(chosen) {
            (all.into_iter().filter(chosen).collect(), false)
        } else {
            (all, true)
        }
    }

    /// The pieces of a surface, once they are found.
    fn pieces_of(
        &mut self,
        id: u64,
        face: usize,
        wait: bool,
        ctx: &egui::Context,
    ) -> Option<&Outcome> {
        let (by, touching) = self.trim_cutters(id);
        let job = Job {
            doc_rev: self.doc_rev,
            id,
            face,
            by,
            touching,
            along: self.params.trim_along.clone(),
        };
        self.trim_pieces.finish(wait);
        let is_done = |p: &TrimPieces| p.done.as_ref().is_some_and(|d| d.0 == job);
        if !is_done(&self.trim_pieces) && self.trim_pieces.running.is_none() {
            let body = self.doc.bodies.iter().find(|b| b.id == id)?;
            let surface = body.kind.faces().into_iter().nth(face)?;
            let by: Vec<(u64, BodyKind)> = (self.doc.bodies.iter())
                .filter(|b| job.by.contains(&b.id))
                .map(|b| (b.id, b.kind.clone()))
                .collect();
            let (send, receive) = channel();
            let (along, ctx) = (job.along.clone(), ctx.clone());
            std::thread::spawn(move || {
                let counts = |kind: &BodyKind| match kind {
                    BodyKind::Curve3D { curve, .. } => lies_on(curve, &surface.surface),
                    _ => true,
                };
                let by: Vec<_> = (by.into_iter())
                    .filter(|(_, kind)| !touching || counts(kind))
                    .collect();
                let found = divide(&surface, &by, &along).map(|cut| {
                    let rim = |k: usize| {
                        let faces = cut.pieces.faces(|j| j == k).unwrap_or_default();
                        (faces.iter().flat_map(|f| f.loops()))
                            .flat_map(|l| {
                                let p = &l.points_uv;
                                let on = |i: usize| {
                                    let q = p[i % p.len()];
                                    surface.surface.evaluate(q.x, q.y).point
                                };
                                (0..p.len()).map(|i| [on(i), on(i + 1)]).collect::<Vec<_>>()
                            })
                            .collect()
                    };
                    let rims = (0..cut.pieces.len()).map(rim).collect();
                    Pieces { cut, rims }
                });
                // Nobody listens any more if the window has closed.
                let _ = send.send(found);
                ctx.request_repaint();
            });
            self.trim_pieces.running = Some((job.clone(), receive));
            self.trim_pieces.finish(wait);
        }
        let (of, found) = self.trim_pieces.done.as_ref()?;
        (*of == job).then_some(found)
    }

    /// The piece under the cursor; `Err` says why there is none.
    fn piece_under(
        &mut self,
        rect: Rect,
        pos: Pos2,
        wait: bool,
        ctx: &egui::Context,
    ) -> Result<Option<TrimPiece>, String> {
        let Some((p, id, face)) = pick_face_hit(&self.doc, &self.cam, rect, pos) else {
            return Err("Point at a surface".into());
        };
        let face = usize::try_from(face).unwrap_or(0);
        let body = self.doc.bodies.iter().find(|b| b.id == id);
        let Some(surface) = body.and_then(|b| b.kind.faces().into_iter().nth(face)) else {
            return Err("A mesh cannot be trimmed".into());
        };
        let found = match self.pieces_of(id, face, wait, ctx) {
            None => return Ok(None),
            Some(Err(why)) => return Err(why.clone()),
            Some(Ok(found)) => found,
        };
        if found.cut.pieces.len() < 2 {
            return Err(
                "Nothing cuts this surface. A cut has to go all the way across, or close".into(),
            );
        }
        let uv = nearest_on_surface(&surface.surface, p).0;
        let (u, v) = (surface.surface.domain_u(), surface.surface.domain_v());
        let share = |x: f64, d: (f64, f64)| (x - d.0) / (d.1 - d.0);
        let pieces = &found.cut.pieces;
        let piece = (pieces.piece_at(uv))
            .and_then(|k| Some((k, pieces.point_in(k)?)))
            .map(|(number, q)| TrimPiece {
                id,
                face: face + 1,
                at: [share(q.x, u), share(q.y, v)],
                sides: found.cut.sides_of(number),
                by: found.cut.by.clone(),
                number,
            });
        Ok(piece)
    }

    /// Shows the piece of a surface that would be cut off under the cursor, and cuts it with a
    /// click. Goes on until Esc.
    pub(crate) fn trim_surface_with_pointer(
        &mut self,
        ctx: &egui::Context,
        rect: Rect,
        resp: &egui::Response,
        pos: Pos2,
    ) -> bool {
        if resp.dragged() || !resp.hovered() {
            return false;
        }
        ctx.set_cursor_icon(CursorIcon::Crosshair);
        let click = resp.clicked_by(egui::PointerButton::Primary);
        let found = self.piece_under(rect, pos, click, ctx);
        self.params.trim_piece = found.as_ref().ok().cloned().flatten();
        let name = |id: &u64| {
            let b = self.doc.bodies.iter().find(|b| b.id == *id);
            b.map_or(String::new(), |b| b.name.clone())
        };
        self.trim_pieces.note = match &found {
            Err(why) => Some((why.clone(), false)),
            Ok(None) => None,
            Ok(Some(p)) => {
                let by: Vec<String> = p.by.iter().map(name).collect();
                Some((format!("{}, cut by {}", name(&p.id), by.join(", ")), true))
            }
        };
        if !click {
            return false;
        }
        match found {
            Err(why) => self.set_toast(&why, true),
            Ok(_) => {
                if let Some((_, json)) = self.create_json(CreateTool::TrimSurface) {
                    self.exec_cmd(&json, false);
                    self.params.trim_piece = None;
                }
            }
        }
        true
    }

    /// What the dialog says about the place under the cursor.
    pub(crate) fn trim_note(&self) -> Option<(String, bool)> {
        let note = self.trim_pieces.note.clone();
        note.filter(|_| self.changed_feature().is_none())
    }

    /// The lines around the piece under the cursor.
    pub(crate) fn trim_rim(&self, id: u64) -> Option<&Vec<[DVec3; 2]>> {
        if self.create_tool != Some(CreateTool::TrimSurface) {
            return None;
        }
        let piece = self.params.trim_piece.as_ref().filter(|p| p.id == id)?;
        let (_, Ok(found)) = self.trim_pieces.done.as_ref()? else {
            return None;
        };
        found.rims.get(piece.number)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::view::camera::project_to_screen;

    #[test]
    fn pointing_finds_the_piece_and_what_cuts_it() {
        let ctx = egui::Context::default();
        let mut app = StudioApp::new_headless();
        app.doc.load_preset("empty").unwrap();
        for c in [
            r#"{"op":"create_box","w":4,"d":4,"h":1,"z":0}"#,
            r#"{"op":"create_curve","kind":"circle","r":1,"oz":1}"#,
            r#"{"op":"create_curve","kind":"polyline","points3":[20,0,0,24,0,0]}"#,
        ] {
            app.doc.execute_command(c).unwrap();
        }
        let ids: Vec<u64> = app.doc.bodies.iter().map(|b| b.id).collect();
        app.selected_ids.clear();
        app.open_tool(CreateTool::TrimSurface);
        let rect = Rect::from_min_size(Pos2::ZERO, egui::vec2(1000.0, 800.0));
        app.build_viewport_frame(rect);
        let top = app.doc.bodies[0].cache.aabb_max.z;
        let on = |app: &StudioApp, x: f64, y: f64| {
            let p = DVec3::new(x, y, top);
            project_to_screen(p, &app.last_vp, rect).unwrap().0
        };

        // The circle lies on the box and never gets in the way.
        for k in 0..40 {
            let at = on(&app, 0.02 * f64::from(k) - 0.4, 0.013 * f64::from(k) - 0.2);
            assert!(matches!(app.piece_under(rect, at, true, &ctx), Ok(Some(p)) if p.id == ids[0]));
        }
        let inside = on(&app, 0.2, 0.1);
        let disc = app.piece_under(rect, inside, true, &ctx).unwrap().unwrap();
        assert_eq!((disc.id, &disc.by), (ids[0], &vec![ids[1]]));
        assert!(disc.at.iter().all(|x| (0.25..0.75).contains(x)) && disc.sides.len() == 3);
        // The same piece gives the same command, wherever the cursor is on it.
        let beside = on(&app, -0.4, 0.3);
        let again = app.piece_under(rect, beside, true, &ctx).unwrap();
        assert_eq!(again, Some(disc.clone()));
        let corner = on(&app, 1.8, 0.0);
        let rest = app.piece_under(rect, corner, true, &ctx).unwrap().unwrap();
        assert!(rest != disc);

        app.params.trim_piece = Some(disc);
        assert!(app.trim_rim(ids[0]).is_some_and(|r| r.len() > 20));
        let (bodies, json) = app.create_json(CreateTool::TrimSurface).unwrap();
        assert_eq!(bodies, ids[..2]);
        // The preview only has these objects.
        (app.doc.with_only(&bodies))
            .run(&json, &app.eng.formulas)
            .unwrap();
        app.exec_cmd(&json, false);
        assert!(!app.toast_err, "{}", app.toast);
        let faces = app.doc.bodies[0].kind.faces();
        assert_eq!(faces.iter().map(|f| f.inner_loops.len()).sum::<usize>(), 1);

        // Its step opens again with its values, and can keep the piece instead.
        app.reopen_feature(app.doc.features.last().unwrap().id);
        assert_eq!(app.create_tool, Some(CreateTool::TrimSurface));
        assert!(app.params.trim_live);
        app.set_command_value("keep", 1.0);
        app.confirm_live_command();
        assert!(!app.toast_err, "{}", app.toast);
        let faces = app.doc.bodies[0].kind.faces();
        assert_eq!(faces.iter().map(|f| f.inner_loops.len()).sum::<usize>(), 0);

        // A curve below only cuts when it is selected.
        app.doc
            .execute_command(r#"{"op":"create_curve","kind":"circle","r":0.5,"oz":-3}"#)
            .unwrap();
        app.doc_rev += 1;
        app.selected_ids.clear();
        app.open_tool(CreateTool::TrimSurface);
        let why = app.piece_under(rect, inside, true, &ctx).unwrap_err();
        assert!(why.contains("Nothing cuts"), "{why}");
        app.selected_ids = vec![app.doc.bodies.last().unwrap().id];
        assert!(app.piece_under(rect, inside, true, &ctx).is_ok());

        // With something selected only that counts.
        app.selected_ids = vec![ids[2]];
        app.open_tool(CreateTool::TrimSurface);
        let why = app.piece_under(rect, inside, true, &ctx).unwrap_err();
        assert!(why.contains("Nothing cuts"), "{why}");
    }
}
