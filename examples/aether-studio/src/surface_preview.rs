//! Live preview of the surface tools.
//!
//! The command of the open panel runs on a copy of the selected bodies in a thread of its own, so
//! that the sliders stay smooth however long the surface takes. Only one runs at a time; when it
//! ends, the next one takes the values of that moment.

use std::panic::{AssertUnwindSafe, catch_unwind};
use std::sync::mpsc::{Receiver, TryRecvError, channel};

use eframe::egui;
use kernel_math::DVec3;

use crate::document::StudioDoc;
use crate::camera::MAT4_IDENTITY;
use crate::surface_tools;
use crate::viewport::{DynamicColorTri, DynamicLineBatch};

const FILL: [f32; 4] = [0.16, 0.86, 0.72, 0.62];
const EDGE: [f32; 4] = [0.10, 1.0, 0.82, 1.0];

/// What a preview was made from.
#[derive(Debug, Clone, PartialEq)]
pub struct Request {
    pub doc_rev: u64,
    pub op: &'static str,
    pub ids: Vec<u64>,
    /// The whole command.
    pub json: String,
}

impl Request {
    /// Whether the other one differs at most in the values set in the panel.
    fn same_job(&self, other: &Self) -> bool {
        self.doc_rev == other.doc_rev && self.op == other.op && self.ids == other.ids
    }
}

/// The new surfaces, and the outlines of everything the command changes.
#[derive(Debug)]
struct Ghost {
    message: String,
    tris: Vec<DynamicColorTri>,
    edges: Vec<[DVec3; 2]>,
}

type Outcome = Result<Ghost, String>;

#[derive(Debug)]
pub struct SurfacePreview {
    pub on: bool,
    wanted: Option<Request>,
    running: Option<(Request, Receiver<Outcome>)>,
    done: Option<(Request, Outcome)>,
}

impl Default for SurfacePreview {
    fn default() -> Self {
        Self { on: true, wanted: None, running: None, done: None }
    }
}

/// The state of the preview, for the panel.
#[derive(Debug, PartialEq)]
pub enum Status<'a> {
    Working,
    Ready(&'a str),
    Failed(&'a str),
}

impl SurfacePreview {
    /// Asks for the preview of `request`; `None` shows nothing. To be called in every frame.
    pub fn update(&mut self, doc: &StudioDoc, request: Option<Request>, ctx: &egui::Context) {
        self.wanted = request.filter(|r| self.on && !r.ids.is_empty());
        if let Some((_, result)) = &self.running {
            let outcome = match result.try_recv() {
                Ok(outcome) => outcome,
                Err(TryRecvError::Empty) => return,
                Err(TryRecvError::Disconnected) => Err("The preview stopped unexpectedly".into()),
            };
            self.done = self.running.take().map(|(r, _)| (r, outcome));
        }
        let Some(wanted) = &self.wanted else { return };
        if self.done.as_ref().is_some_and(|(r, _)| r == wanted) {
            return;
        }
        let copy = doc.with_only(&wanted.ids);
        let (job, ctx, (send, receive)) = (wanted.clone(), ctx.clone(), channel());
        std::thread::spawn(move || {
            let outcome = catch_unwind(AssertUnwindSafe(|| build(copy, &job)))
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

    /// Draws the preview. While a slider moves, the last finished one stays visible.
    pub fn emit(&self, doc_rev: u64, tris: &mut Vec<DynamicColorTri>, lines: &mut Vec<DynamicLineBatch>) {
        let (Some(wanted), Some((made, Ok(ghost)))) = (&self.wanted, &self.done) else { return };
        if wanted.doc_rev != doc_rev || !wanted.same_job(made) {
            return;
        }
        tris.extend_from_slice(&ghost.tris);
        lines.push(DynamicLineBatch {
            segments: ghost.edges.clone(),
            model: MAT4_IDENTITY,
            color: EDGE,
            width_px: 2.2,
            depth_test: false,
        });
    }
}

fn build(mut doc: StudioDoc, request: &Request) -> Outcome {
    let before = doc.bodies.clone();
    let message = surface_tools::run(&mut doc, request.op, &request.json)?;
    let mut ghost = Ghost { message, tris: Vec::new(), edges: Vec::new() };
    for body in &doc.bodies {
        let old = before.iter().find(|b| b.id == body.id);
        if old.is_some_and(|b| b.cache.positions == body.cache.positions) {
            continue;
        }
        let cache = &body.cache;
        ghost.edges.extend(cache.edge_lines.iter().chain(&cache.tangent_edge_lines));
        // What is left of a trimmed surface would only cover the surface that is still there.
        if old.is_some() || body.name.ends_with(surface_tools::TRIMMED_SUFFIX) {
            continue;
        }
        for t in &cache.triangles {
            let positions = t.map(|k| cache.positions[k as usize]);
            let normal = (positions[1] - positions[0]).cross(positions[2] - positions[0]);
            if normal.length() > 0.0 {
                ghost.tris.push(DynamicColorTri {
                    positions,
                    normal: normal / normal.length(),
                    colors: [FILL; 3],
                });
            }
        }
    }
    Ok(ghost)
}

#[cfg(test)]
mod tests {
    use std::time::{Duration, Instant};

    use super::*;
    use crate::app::{CreateTool, StudioApp};

    fn sample() -> (StudioDoc, Vec<u64>) {
        let mut doc = StudioDoc::new();
        doc.load_preset("surface_tools").unwrap();
        let ids = doc.bodies.iter().filter(|b| b.name.starts_with("Corner")).map(|b| b.id).take(2).collect();
        (doc, ids)
    }

    fn fillet(ids: &[u64], radius: f64) -> Request {
        let json = format!(r#"{{"op":"surface_fillet","ids":{ids:?},"r_start":{radius}}}"#);
        Request { doc_rev: 1, op: "surface_fillet", ids: ids.to_vec(), json }
    }

    /// Updates until the preview of `r` has ended.
    fn settle(p: &mut SurfacePreview, doc: &StudioDoc, r: &Request) {
        let start = Instant::now();
        loop {
            p.update(doc, Some(r.clone()), &egui::Context::default());
            if p.status() != Some(Status::Working) {
                return;
            }
            assert!(start.elapsed() < Duration::from_secs(60), "the preview does not end");
            std::thread::sleep(Duration::from_millis(5));
        }
    }

    fn drawn(p: &SurfacePreview, doc_rev: u64) -> (usize, usize) {
        let (mut tris, mut lines) = (Vec::new(), Vec::new());
        p.emit(doc_rev, &mut tris, &mut lines);
        (tris.len(), lines.iter().map(|l| l.segments.len()).sum())
    }

    #[test]
    fn preview_is_the_surface_the_command_makes() {
        let (mut doc, ids) = sample();
        let (bodies, undo) = (doc.bodies.len(), doc.undo_depth());
        let mut p = SurfacePreview::default();
        let r = fillet(&ids, 0.5);
        settle(&mut p, &doc, &r);
        let Some(Status::Ready(message)) = p.status() else { panic!("{:?}", p.status()) };
        assert!(message.contains("size 0.500"), "{message}");
        assert_eq!((doc.bodies.len(), doc.undo_depth()), (bodies, undo));
        let (tris, lines) = drawn(&p, 1);
        doc.execute_command(&r.json).unwrap();
        let made = doc.bodies.iter().find(|b| b.name == "Surface Fillet").unwrap();
        assert_eq!(tris, made.cache.triangles.len());
        assert!(lines > made.cache.edge_lines.len(), "the trimmed surfaces are outlined too");
        // Another revision of the model is another model.
        assert_eq!(drawn(&p, 2), (0, 0));
    }

    #[test]
    fn last_preview_stays_while_the_next_is_made_but_not_for_another_selection() {
        let (doc, ids) = sample();
        let mut p = SurfacePreview::default();
        settle(&mut p, &doc, &fillet(&ids, 0.5));
        let ctx = egui::Context::default();
        p.update(&doc, Some(fillet(&ids, 0.6)), &ctx);
        assert_eq!(p.status(), Some(Status::Working));
        assert!(drawn(&p, 1).0 > 0);
        // Only the values of the moment matter, not those passed on the way.
        for k in 0..20 {
            p.update(&doc, Some(fillet(&ids, 0.6 + 0.001 * f64::from(k))), &ctx);
        }
        settle(&mut p, &doc, &fillet(&ids, 0.7));
        assert!(matches!(p.status(), Some(Status::Ready(m)) if m.contains("0.700")));
        p.update(&doc, Some(fillet(&ids[..1], 0.7)), &ctx);
        assert_eq!(drawn(&p, 1), (0, 0));
        p.update(&doc, None, &ctx);
        assert_eq!((p.status(), drawn(&p, 1)), (None, (0, 0)));
    }

    #[test]
    fn failed_preview_says_why_and_draws_nothing() {
        let (doc, ids) = sample();
        let mut p = SurfacePreview::default();
        settle(&mut p, &doc, &fillet(&ids, 50.0));
        assert!(matches!(p.status(), Some(Status::Failed(m)) if !m.is_empty()));
        assert_eq!(drawn(&p, 1), (0, 0));
        p.on = false;
        p.update(&doc, Some(fillet(&ids, 0.5)), &egui::Context::default());
        assert_eq!(p.status(), None);
    }

    #[test]
    fn preview_goes_with_the_panel() {
        let mut app = StudioApp::new_headless();
        let (doc, ids) = sample();
        app.doc = doc;
        app.sync_doc_changed();
        app.open_tool(CreateTool::SurfaceFillet);
        app.selected_ids = ids.clone();
        let mut r = fillet(&ids, 0.5);
        r.doc_rev = app.doc_rev;
        settle(&mut app.surface_preview, &app.doc, &r);
        let tris = |app: &mut StudioApp| app.build_viewport_frame(app.last_viewport_rect).dyn_color_tris.len();
        assert!(tris(&mut app) > 0);
        app.create_tool = None;
        assert_eq!(tris(&mut app), 0);
    }
}
