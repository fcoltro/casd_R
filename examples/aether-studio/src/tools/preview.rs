//! Live preview of running commands.
//!
//! The command runs on a copy of the bodies it works on, in a thread of its own, so that the
//! dialog stays smooth however long the result takes. Only one runs at a time; when it ends, the
//! next one takes the values of that moment. The result is drawn by the normal renderer, so that
//! zebra stripes and the other shading modes work on it.

use std::collections::HashSet;
use std::panic::{AssertUnwindSafe, catch_unwind};
use std::sync::Arc;
use std::sync::mpsc::{Receiver, TryRecvError, channel};

use eframe::egui;
use kernel_math::DVec3;

use crate::document::state::StudioDoc;
use crate::objects::kind::BodyKind;
use crate::parameters::sheet::FormulaSheetState;
use crate::render::uploads::BodyUpload;

/// What a preview was made from.
#[derive(Debug, Clone, PartialEq)]
pub struct Request {
    pub doc_rev: u64,
    pub tool: &'static str,
    /// Bodies the command works on.
    pub ids: Vec<u64>,
    /// The whole command.
    pub json: String,
    /// The step of the history that gets this command, instead of running it now.
    pub feature: Option<u64>,
}

impl Request {
    /// Whether the other one differs at most in the values set in the dialog.
    fn same_job(&self, other: &Self) -> bool {
        self.doc_rev == other.doc_rev
            && self.tool == other.tool
            && self.ids == other.ids
            && self.feature == other.feature
    }
}

/// The bodies as the command leaves them.
#[derive(Debug)]
pub struct Ghost {
    pub message: String,
    /// Display data of the changed and new bodies.
    pub uploads: Arc<Vec<Arc<BodyUpload>>>,
    /// Bodies shown in place of those with the same id.
    pub changed: Vec<u64>,
    /// New bodies, and whether they are curves.
    pub added: Vec<(u64, bool)>,
    pub removed: Vec<u64>,
    /// Edges that were not there before.
    pub edges: Vec<[DVec3; 2]>,
    /// A point on the new geometry, for the handle.
    pub anchor: Option<DVec3>,
}

type Outcome = Result<Ghost, String>;

#[derive(Debug)]
pub struct LivePreview {
    pub on: bool,
    wanted: Option<Request>,
    running: Option<(Request, Receiver<Outcome>)>,
    done: Option<(Request, Outcome)>,
    /// Counts the finished previews.
    serial: u64,
}

impl Default for LivePreview {
    fn default() -> Self {
        Self {
            on: true,
            wanted: None,
            running: None,
            done: None,
            serial: 0,
        }
    }
}

/// The state of the preview, for the dialog.
#[derive(Debug, PartialEq)]
pub enum Status<'a> {
    Working,
    Ready(&'a str),
    Failed(&'a str),
}

impl LivePreview {
    /// Asks for the preview of `request`; `None` shows nothing. To be called in every frame.
    pub fn update(
        &mut self,
        doc: &StudioDoc,
        formulas: &FormulaSheetState,
        request: Option<Request>,
        ctx: &egui::Context,
    ) {
        self.wanted = request.filter(|_| self.on);
        if let Some((_, result)) = &self.running {
            let outcome = match result.try_recv() {
                Ok(outcome) => outcome,
                Err(TryRecvError::Empty) => return,
                Err(TryRecvError::Disconnected) => Err("The preview stopped unexpectedly".into()),
            };
            self.done = self.running.take().map(|(r, _)| (r, outcome));
            self.serial += 1;
        }
        let Some(wanted) = &self.wanted else { return };
        if self.done.as_ref().is_some_and(|(r, _)| r == wanted) {
            return;
        }
        let copy = match wanted.feature {
            Some(_) => doc.without_history(),
            // It looks for the surfaces beside the fillets by itself.
            None if wanted.tool == "corner_blend" => doc.without_history(),
            // The same for those that its ends lie on.
            None if ["start", "end", "rail_1", "rail_2", "profile"]
                .iter()
                .any(|k| wanted.json.contains(&format!(r#""{k}":"G"#))) =>
            {
                doc.without_history()
            }
            None if doc.editing.is_some() || doc.leads(&wanted.ids) => doc.without_history(),
            None => doc.with_only(&wanted.ids),
        };
        let formulas = formulas.clone();
        let (job, ctx, (send, receive)) = (wanted.clone(), ctx.clone(), channel());
        std::thread::spawn(move || {
            let outcome = catch_unwind(AssertUnwindSafe(|| build(copy, &formulas, &job)))
                .unwrap_or_else(|_| Err("These values are beyond what the tool can do".into()));
            // Nobody listens any more if the window has closed.
            let _ = send.send(outcome);
            ctx.request_repaint();
        });
        self.running = Some((wanted.clone(), receive));
    }

    /// `None` if no preview is wanted.
    pub fn status(&self) -> Option<Status<'_>> {
        let wanted = self.wanted.as_ref()?;
        Some(match &self.done {
            Some((r, Ok(ghost))) if r == wanted => Status::Ready(&ghost.message),
            Some((r, Err(message))) if r == wanted => Status::Failed(message),
            _ => Status::Working,
        })
    }

    /// The finished preview and its number, if it belongs to `tool` and this state of the model.
    /// While a value changes, the last one stays visible.
    pub fn shown(&self, doc_rev: u64, tool: &str) -> Option<(u64, &Ghost)> {
        let (Some(wanted), Some((made, Ok(ghost)))) = (&self.wanted, &self.done) else {
            return None;
        };
        (wanted.doc_rev == doc_rev && wanted.tool == tool && wanted.same_job(made))
            .then_some((self.serial, ghost))
    }
}

/// An edge independent of its direction and of rounding.
fn edge_key(e: &[DVec3; 2]) -> [[i64; 3]; 2] {
    let p = e.map(|p| [p.x, p.y, p.z].map(|c| (c * 1e6).round() as i64));
    if p[0] <= p[1] { p } else { [p[1], p[0]] }
}

fn build(mut doc: StudioDoc, formulas: &FormulaSheetState, request: &Request) -> Outcome {
    let before = doc.bodies.clone();
    let message = match request.feature {
        Some(id) => doc.change_feature(id, &request.json, formulas)?,
        None => doc.run(&request.json, formulas)?,
    };
    let old_edges: HashSet<_> = before
        .iter()
        .flat_map(|b| b.cache.edge_lines.iter().chain(&b.cache.seam_lines))
        .map(edge_key)
        .collect();
    let mut ghost = Ghost {
        message,
        uploads: Arc::default(),
        changed: Vec::new(),
        added: Vec::new(),
        removed: before
            .iter()
            .map(|b| b.id)
            .filter(|id| doc.bodies.iter().all(|b| b.id != *id))
            .collect(),
        edges: Vec::new(),
        anchor: None,
    };
    let mut uploads = Vec::new();
    for body in &doc.bodies {
        match before.iter().find(|b| b.id == body.id) {
            Some(b)
                if b.cache.positions == body.cache.positions
                    && b.cache.edge_lines == body.cache.edge_lines =>
            {
                continue;
            }
            Some(_) => ghost.changed.push(body.id),
            None => ghost
                .added
                .push((body.id, matches!(body.kind, BodyKind::Curve3D { .. }))),
        }
        let cache = &body.cache;
        uploads.push(Arc::new(BodyUpload::of(body)));
        let fresh: Vec<_> = cache
            .edge_lines
            .iter()
            .chain(&cache.seam_lines)
            .filter(|e| !old_edges.contains(&edge_key(e)))
            .copied()
            .collect();
        // The point of the new geometry nearest to its middle.
        let points: Vec<DVec3> =
            if before.iter().any(|b| b.id == body.id) || cache.positions.is_empty() {
                fresh.iter().map(|e| (e[0] + e[1]) * 0.5).collect()
            } else {
                cache.positions.clone()
            };
        let centre = points.iter().fold(DVec3::ZERO, |a, p| a + *p) / points.len().max(1) as f64;
        let anchor = points
            .into_iter()
            .min_by(|a, b| (*a - centre).length().total_cmp(&(*b - centre).length()));
        ghost.anchor = anchor.or(ghost.anchor);
        ghost.edges.extend(fresh);
    }
    ghost.uploads = Arc::new(uploads);
    Ok(ghost)
}

#[cfg(test)]
mod tests {
    use std::time::{Duration, Instant};

    use super::*;
    use crate::app::options::CreateTool;
    use crate::app::state::StudioApp;
    use crate::render::uploads::PREVIEW_ID;

    fn sample() -> (StudioDoc, Vec<u64>) {
        let mut doc = StudioDoc::new();
        doc.load_preset("surface_tools").unwrap();
        let ids = doc
            .bodies
            .iter()
            .filter(|b| b.name.starts_with("Corner"))
            .map(|b| b.id)
            .take(2)
            .collect();
        (doc, ids)
    }

    fn fillet(ids: &[u64], radius: f64) -> Request {
        let json = format!(r#"{{"op":"surface_fillet","ids":{ids:?},"r_start":{radius}}}"#);
        Request {
            doc_rev: 1,
            tool: "surface_fillet",
            ids: ids.to_vec(),
            json,
            feature: None,
        }
    }

    /// Updates until the preview of `r` has ended.
    fn settle(p: &mut LivePreview, doc: &StudioDoc, r: &Request) {
        let start = Instant::now();
        loop {
            p.update(
                doc,
                &FormulaSheetState::default(),
                Some(r.clone()),
                &egui::Context::default(),
            );
            if p.status() != Some(Status::Working) {
                return;
            }
            assert!(
                start.elapsed() < Duration::from_secs(60),
                "the preview does not end"
            );
            std::thread::sleep(Duration::from_millis(5));
        }
    }

    /// Number of triangles and new edges shown.
    fn drawn(p: &LivePreview, doc_rev: u64) -> (u32, usize) {
        p.shown(doc_rev, "surface_fillet").map_or((0, 0), |(_, g)| {
            (
                g.uploads.iter().map(|u| u.tri_count).sum::<u32>() / 3,
                g.edges.len(),
            )
        })
    }

    #[test]
    fn preview_is_the_surface_the_command_makes() {
        let (mut doc, ids) = sample();
        let (bodies, undo) = (doc.bodies.len(), doc.undo_depth());
        let mut p = LivePreview::default();
        let r = fillet(&ids, 0.5);
        settle(&mut p, &doc, &r);
        let Some(Status::Ready(message)) = p.status() else {
            panic!("{:?}", p.status())
        };
        assert!(message.contains("size 0.500"), "{message}");
        assert_eq!((doc.bodies.len(), doc.undo_depth()), (bodies, undo));
        let (tris, lines) = drawn(&p, 1);
        doc.execute_command(&r.json).unwrap();
        let made = doc
            .bodies
            .iter()
            .find(|b| b.name == "Surface Fillet")
            .unwrap();
        let all: usize = doc
            .bodies
            .iter()
            .filter(|b| ids.contains(&b.id) || b.id == made.id)
            .map(|b| b.cache.triangles.len())
            .sum();
        assert_eq!(tris as usize, all);
        assert!(
            lines > made.cache.edge_lines.len(),
            "the trimmed surfaces are outlined too"
        );
        // Another revision of the model is another model.
        assert_eq!(drawn(&p, 2), (0, 0));
    }

    #[test]
    fn last_preview_stays_while_the_next_is_made_but_not_for_another_selection() {
        let (doc, ids) = sample();
        let mut p = LivePreview::default();
        settle(&mut p, &doc, &fillet(&ids, 0.5));
        let ctx = egui::Context::default();
        p.update(
            &doc,
            &FormulaSheetState::default(),
            Some(fillet(&ids, 0.6)),
            &ctx,
        );
        assert_eq!(p.status(), Some(Status::Working));
        assert!(drawn(&p, 1).0 > 0);
        // Only the values of the moment matter, not those passed on the way.
        for k in 0..20 {
            p.update(
                &doc,
                &FormulaSheetState::default(),
                Some(fillet(&ids, 0.6 + 0.001 * f64::from(k))),
                &ctx,
            );
        }
        settle(&mut p, &doc, &fillet(&ids, 0.7));
        assert!(matches!(p.status(), Some(Status::Ready(m)) if m.contains("0.700")));
        p.update(
            &doc,
            &FormulaSheetState::default(),
            Some(fillet(&ids[..1], 0.7)),
            &ctx,
        );
        assert_eq!(drawn(&p, 1), (0, 0));
        p.update(&doc, &FormulaSheetState::default(), None, &ctx);
        assert_eq!((p.status(), drawn(&p, 1)), (None, (0, 0)));
    }

    #[test]
    fn failed_preview_says_why_and_draws_nothing() {
        let (doc, ids) = sample();
        let mut p = LivePreview::default();
        settle(&mut p, &doc, &fillet(&ids, 50.0));
        assert!(matches!(p.status(), Some(Status::Failed(m)) if !m.is_empty()));
        assert_eq!(drawn(&p, 1), (0, 0));
        p.on = false;
        p.update(
            &doc,
            &FormulaSheetState::default(),
            Some(fillet(&ids, 0.5)),
            &egui::Context::default(),
        );
        assert_eq!(p.status(), None);
    }

    #[test]
    fn preview_takes_the_place_of_the_bodies_while_the_command_is_open() {
        let mut app = StudioApp::new_headless();
        let (doc, ids) = sample();
        app.doc = doc;
        app.sync_doc_changed();
        app.open_tool(CreateTool::SurfaceFillet);
        app.selected_ids = ids.clone();
        let mut r = fillet(&ids, 0.5);
        r.doc_rev = app.doc_rev;
        settle(&mut app.live_preview, &app.doc, &r);
        let previewed = |app: &mut StudioApp| {
            let f = app.build_viewport_frame(app.last_viewport_rect);
            (
                f.preview.is_some(),
                f.bodies.iter().filter(|b| b.id & PREVIEW_ID != 0).count(),
                f.bodies.len(),
            )
        };
        let n = app.doc.bodies.len();
        assert_eq!(previewed(&mut app), (true, 3, n + 1));
        app.create_tool = None;
        assert_eq!(previewed(&mut app), (false, 0, n));
    }
}
