//! Filling openings between surfaces and curves.

use kernel_class_a::Continuity;
use kernel_geom::ParametricCurve;
use kernel_math::DVec3;
use kernel_variational::{FillBoundary, FillOptions, FillSide, fill_surface};

use crate::document::json::{json_bool, json_f64, json_usize};
use crate::document::state::StudioDoc;
use crate::objects::kind::BodyKind;
use crate::surfaces::edges::{Picked, edges};
use crate::surfaces::tools::{parse_continuity, positive, verdict};

/// One way for a body to take part in a fill loop.
struct Segment {
    boundary: FillBoundary,
    ends: [DVec3; 2],
    mid: DVec3,
    length: f64,
}

impl Segment {
    fn new(boundary: FillBoundary, point: impl Fn(f64) -> DVec3) -> Self {
        let pts: Vec<DVec3> = (0..=16).map(|i| point(f64::from(i) / 16.0)).collect();
        Self {
            boundary,
            ends: [pts[0], pts[16]],
            mid: pts[8],
            length: pts.windows(2).map(|w| (w[1] - w[0]).length()).sum(),
        }
    }

    fn coincides(&self, o: &Self, tol: f64) -> bool {
        let near = |a: DVec3, b: DVec3| (a - b).length() <= tol;
        near(self.mid, o.mid)
            && ((near(self.ends[0], o.ends[0]) && near(self.ends[1], o.ends[1]))
                || (near(self.ends[0], o.ends[1]) && near(self.ends[1], o.ends[0])))
    }
}

/// Closed loops that use every item of `items` exactly once, shortest first. Each loop is a list
/// of `(item, segment)`.
fn closed_loops(items: &[Vec<Segment>], tol: f64) -> Vec<Vec<(usize, usize)>> {
    fn walk(
        items: &[Vec<Segment>],
        tol: f64,
        start: DVec3,
        at: DVec3,
        path: &mut Vec<(usize, usize)>,
        out: &mut Vec<Vec<(usize, usize)>>,
        budget: &mut usize,
    ) {
        if *budget == 0 {
            return;
        }
        *budget -= 1;
        if path.len() == items.len() {
            if (at - start).length() <= tol {
                out.push(path.clone());
            }
            return;
        }
        for (i, segments) in items.iter().enumerate() {
            if path.iter().any(|p| p.0 == i) {
                continue;
            }
            for (k, s) in segments.iter().enumerate() {
                for (here, there) in [(0, 1), (1, 0)] {
                    if (s.ends[here] - at).length() <= tol {
                        path.push((i, k));
                        walk(items, tol, start, s.ends[there], path, out, budget);
                        path.pop();
                    }
                }
            }
        }
    }
    let mut out = Vec::new();
    let mut budget = 200_000;
    for (k, s) in items.first().into_iter().flatten().enumerate() {
        walk(
            items,
            tol,
            s.ends[0],
            s.ends[1],
            &mut vec![(0, k)],
            &mut out,
            &mut budget,
        );
    }
    let length = |l: &[(usize, usize)]| l.iter().map(|&(i, k)| items[i][k].length).sum::<f64>();
    out.sort_by(|a, b| length(a).total_cmp(&length(b)));
    out
}

pub(crate) fn run_fill_surface(
    doc: &mut StudioDoc,
    picks: &[Picked],
    json: &str,
) -> Result<String, String> {
    let tol = positive(json, "tolerance", 1e-3)?;
    let mut items: Vec<Vec<Segment>> = Vec::new();
    for p in picks {
        if let Some(c) = &p.curve {
            let (t0, t1) = c.domain();
            items.push(vec![Segment::new(FillBoundary::Curve(c.clone()), |f| {
                c.evaluate(t0 + (t1 - t0) * f).point
            })]);
        }
        for f in &p.faces {
            let s = &f.surface;
            let segments: Vec<_> = edges(f)
                .into_iter()
                .map(|edge| Segment::new(edge.boundary(s), |t| edge.point(s, t)))
                .collect();
            if segments.is_empty() {
                return Err(format!("All edges of '{}' are trimmed away", p.name));
            }
            items.push(segments);
        }
    }
    if items.len() < 3 {
        return Err(
            "Select at least three curves or surfaces around the opening (Shift+Click)".into(),
        );
    }
    // An edge that two of the surfaces share is a seam between them, not a side of the opening.
    let shared: Vec<Vec<bool>> = items
        .iter()
        .enumerate()
        .map(|(i, segments)| {
            let others = || {
                items
                    .iter()
                    .enumerate()
                    .filter(move |(j, _)| *j != i)
                    .flat_map(|(_, o)| o)
            };
            segments
                .iter()
                .map(|s| segments.len() > 1 && others().any(|o| s.coincides(o, tol)))
                .collect()
        })
        .collect();
    for (segments, shared) in items.iter_mut().zip(shared) {
        let mut shared = shared.into_iter();
        segments.retain(|_| !shared.next().unwrap_or(false));
    }
    let loops = closed_loops(&items, tol);
    if loops.is_empty() {
        return Err(format!(
            "The selected edges do not form one closed loop within {tol}. Select only its sides"
        ));
    }
    let which = json_usize(json, "loop", 0) % loops.len();
    let continuity = parse_continuity(json, "continuity")?;
    let sides: Vec<FillSide> = loops[which]
        .iter()
        .map(|&(i, k)| match &items[i][k].boundary {
            b @ FillBoundary::Curve(_) => FillSide::new(b.clone(), Continuity::G0),
            b => FillSide::new(b.clone(), continuity),
        })
        .collect();
    let options = FillOptions {
        degree: if continuity == Continuity::G3 { 5 } else { 4 },
        bubble: json_f64(json, "bubble", 0.0),
        tension: json_f64(json, "tension", 0.0).max(0.0),
        loop_tol: tol,
        ..Default::default()
    };
    let r = fill_surface(&sides, &options).map_err(|e| format!("Fill Surface failed: {e}"))?;
    let text = verdict(r.converged);
    let kind = if r.is_four_sided {
        BodyKind::surface(r.surface.surface)
    } else if json_bool(json, "patches", false) {
        let p = r
            .to_patches(1e-3)
            .map_err(|e| format!("Fill Surface failed: {e}"))?;
        BodyKind::surfaces(p.patches)
    } else {
        BodyKind::Surfaces {
            faces: vec![r.surface],
        }
    };
    let n = sides.len();
    doc.push_undo();
    let id = doc.add_body("Fill Surface", kind);
    Ok(format!(
        "Fill Surface #{id} ({n} sides, loop {} of {}){text}",
        which + 1,
        loops.len()
    ))
}
