//! The Energy Patch: one smooth surface inside of three or more edges. Of all the surfaces that
//! meet its sides as asked, up to G3, it is the one that bends the least.

use kernel_class_a::Continuity;
use kernel_geom::{EdgeSide, NurbsCurve, NurbsSurface, ParametricCurve, ParametricSurface};
use kernel_math::{DVec2, DVec3};
use kernel_variational::{FillBoundary, FillOptions, FillResult, FillSide, fill_surface};

use crate::curves::shape;
use crate::document::json::{json_bool, json_f64, json_f64_array, json_u64, json_usize};
use crate::document::state::StudioDoc;
use crate::objects::display::{build_display_cache, edge_curve, face_edge_at};
use crate::objects::kind::BodyKind;
use crate::surfaces::edges::{Picked, edges};
use crate::surfaces::tools::{off, parse_continuity, positive, verdict};

const LEVELS: [Continuity; 4] = [
    Continuity::G0,
    Continuity::G1,
    Continuity::G2,
    Continuity::G3,
];

/// An edge that was clicked for the patch.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct EdgePick {
    pub body: u64,
    /// Its surface, by the place in the object.
    pub face: usize,
    /// A place on it, as shares of the parameters of the surface.
    pub at: DVec2,
    /// How smoothly the patch meets it, from G0 to G3.
    pub level: usize,
}

impl EdgePick {
    pub fn write(picks: &[Self]) -> String {
        let each = |p: &Self| {
            let DVec2 { x, y } = p.at;
            format!("{},{},{x:?},{y:?},{}", p.body, p.face, p.level)
        };
        format!("[{}]", picks.iter().map(each).collect::<Vec<_>>().join(","))
    }

    pub fn read(json: &str) -> Vec<Self> {
        (json_f64_array(json, "edges").as_chunks::<5>().0.iter())
            .map(|n| Self {
                body: n[0] as u64,
                face: n[1] as usize,
                at: DVec2::new(n[2], n[3]),
                level: (n[4] as usize).min(3),
            })
            .collect()
    }
}

/// One way for a body to take part in the loop.
struct Segment {
    boundary: FillBoundary,
    /// How smoothly to meet it, if it has a level of its own.
    level: Option<Continuity>,
    ends: [DVec3; 2],
    mid: DVec3,
    length: f64,
}

impl Segment {
    fn new(boundary: FillBoundary, point: impl Fn(f64) -> DVec3) -> Self {
        let pts: Vec<DVec3> = (0..=16).map(|i| point(f64::from(i) / 16.0)).collect();
        Self {
            boundary,
            level: None,
            ends: [pts[0], pts[16]],
            mid: pts[8],
            length: pts.windows(2).map(|w| (w[1] - w[0]).length()).sum(),
        }
    }

    fn curve(c: &NurbsCurve) -> Self {
        let (t0, t1) = c.domain();
        Self::new(FillBoundary::Curve(c.clone()), |f| {
            c.evaluate(t0 + (t1 - t0) * f).point
        })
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

/// The line through places of a surface, on it to `tol`.
fn line_on(s: &NurbsSurface, uv: &[DVec2], tol: f64) -> Result<NurbsCurve, String> {
    let on = |p: DVec2| s.evaluate(p.x, p.y).point;
    let points: Vec<DVec3> = uv.iter().map(|p| on(*p)).collect();
    let mut gone = vec![0.0];
    for w in points.windows(2) {
        gone.push(gone[gone.len() - 1] + (w[1] - w[0]).length());
    }
    let length = gone[gone.len() - 1];
    let at = |d: f64| {
        let i = gone.partition_point(|g| *g <= d).clamp(1, uv.len() - 1);
        let step = (gone[i] - gone[i - 1]).max(1e-300);
        uv[i - 1] + (uv[i] - uv[i - 1]) * ((d - gone[i - 1]) / step).clamp(0.0, 1.0)
    };
    let mut n = 8;
    loop {
        let even: Vec<DVec3> = (0..=n)
            .map(|k| on(at(length * f64::from(k) / f64::from(n))))
            .collect();
        let c = shape::through(&even, 3)?;
        let (a, b) = c.domain();
        let off = (gone.iter().zip(&points))
            .map(|(g, p)| (c.evaluate(a + (b - a) * g / length).point - *p).length())
            .fold(0.0, f64::max);
        if off < 0.2 * tol || n >= 256 {
            return Ok(c);
        }
        n *= 2;
    }
}

/// The edge that was clicked, whether it is a side of the surface, a part of one, or cut by a trim.
fn clicked(doc: &StudioDoc, pick: &EdgePick, tol: f64) -> Result<Segment, String> {
    let segment = edge_at(doc, pick, tol)?;
    if (segment.ends[0] - segment.ends[1]).length() <= tol {
        return Err(format!(
            "An edge of '{}' goes all around by itself. Pick edges that have two ends",
            doc.bodies[doc.find_idx(pick.body)?].name
        ));
    }
    Ok(segment)
}

/// The edge that was clicked, also one that goes all around.
fn edge_at(doc: &StudioDoc, pick: &EdgePick, tol: f64) -> Result<Segment, String> {
    let body = &doc.bodies[doc.find_idx(pick.body)?];
    let faces = body.kind.faces();
    let edge = (faces.get(pick.face))
        .and_then(|f| face_edge_at(f, pick.at, &body.cache))
        .ok_or_else(|| format!("'{}' no longer has that edge", body.name))?;
    let s = &faces[pick.face].surface;
    let ((u0, u1), (v0, v1)) = (s.domain_u(), s.domain_v());
    let on = |x: fn(&DVec2) -> f64, side: f64, size: f64| {
        edge.uv.iter().all(|p| (x(p) - side).abs() < 1e-9 * size)
    };
    let of_u: fn(&DVec2) -> f64 = |p| p.x;
    let of_v: fn(&DVec2) -> f64 = |p| p.y;
    let side = edge.side.or_else(|| {
        [
            (EdgeSide::U0, on(of_u, u0, u1 - u0)),
            (EdgeSide::U1, on(of_u, u1, u1 - u0)),
            (EdgeSide::V0, on(of_v, v0, v1 - v0)),
            (EdgeSide::V1, on(of_v, v1, v1 - v0)),
        ]
        .into_iter()
        .find_map(|(side, on)| on.then_some(side))
    });
    let mut segment = if let Some(side) = side {
        let along = match side {
            EdgeSide::U0 | EdgeSide::U1 => of_v,
            EdgeSide::V0 | EdgeSide::V1 => of_u,
        };
        let (a, b) = (along(&edge.uv[0]), along(&edge.uv[edge.uv.len() - 1]));
        let (a, b) = (a.min(b), a.max(b));
        let boundary = FillBoundary::SurfaceEdge {
            surface: s.clone(),
            edge: side,
            range: Some((a, b)),
        };
        Segment::new(boundary, |f| {
            let t = a + (b - a) * f;
            let (u, v) = match side {
                EdgeSide::U0 => (u0, t),
                EdgeSide::U1 => (u1, t),
                EdgeSide::V0 => (t, v0),
                EdgeSide::V1 => (t, v1),
            };
            s.evaluate(u, v).point
        })
    } else {
        let curve = line_on(s, &edge.uv, tol)?;
        let (a, b) = curve.domain();
        let boundary = FillBoundary::CurveOnSurface {
            surface: s.clone(),
            curve: curve.clone(),
            range: None,
        };
        Segment::new(boundary, |f| curve.evaluate(a + (b - a) * f).point)
    };
    segment.level = Some(LEVELS[pick.level]);
    Ok(segment)
}

/// The edge that was clicked, with the surface beside it.
pub(crate) fn boundary_at(
    doc: &StudioDoc,
    pick: &EdgePick,
    tol: f64,
) -> Result<FillBoundary, String> {
    clicked(doc, pick, tol).map(|s| s.boundary)
}

/// The same for an edge that may go all around.
pub(crate) fn any_boundary_at(
    doc: &StudioDoc,
    pick: &EdgePick,
    tol: f64,
) -> Result<FillBoundary, String> {
    edge_at(doc, pick, tol).map(|s| s.boundary)
}

/// What the selected objects offer: curves, and of each surface one of its edges.
fn offered(picks: &[&Picked], tol: f64) -> Result<Vec<Vec<Segment>>, String> {
    let mut items: Vec<Vec<Segment>> = Vec::new();
    for p in picks {
        if let Some(c) = &p.curve {
            items.push(vec![Segment::curve(c)]);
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
    Ok(items)
}

fn failed(e: impl std::fmt::Display) -> String {
    format!("Energy Patch failed: {e}")
}

fn body_of(r: FillResult, patches: bool) -> Result<BodyKind, String> {
    Ok(if r.is_four_sided {
        BodyKind::surface(r.surface.surface)
    } else if patches {
        BodyKind::surfaces(r.to_patches(1e-3).map_err(failed)?.patches)
    } else {
        BodyKind::Surfaces {
            faces: vec![r.surface],
        }
    })
}

/// The surface of least bending inside of curves, given in any order and direction, and whether it
/// keeps to them. `middle` is a point that it goes through.
pub(crate) fn inside_of(
    curves: &[NurbsCurve],
    bulge: f64,
    tension: f64,
    middle: Option<DVec3>,
) -> Result<(BodyKind, bool), String> {
    if curves.len() < 3 {
        return Err("Select three or more curves around the patch".into());
    }
    let (ring, gap) = shape::around(curves);
    let sizes = ring.iter().map(|c| c.bounding_box().diagonal_len());
    let size = sizes.fold(0.0, f64::max);
    if gap > 1e-2 * size {
        return Err("The curves have to meet at their ends".into());
    }
    let sides: Vec<FillSide> = ring.into_iter().map(FillSide::curve).collect();
    let options = FillOptions {
        bubble: bulge,
        tension,
        loop_tol: (1.01 * gap).max(1e-6 * size),
        guide_points: middle.into_iter().collect(),
        ..Default::default()
    };
    let r = fill_surface(&sides, &options).map_err(failed)?;
    let converged = r.converged;
    Ok((body_of(r, false)?, converged))
}

pub(crate) fn run_energy_patch(
    doc: &mut StudioDoc,
    picks: &[Picked],
    json: &str,
) -> Result<String, String> {
    let tol = positive(json, "tolerance", 1e-3)?;
    let continuity = parse_continuity(json, "continuity")?;
    let chosen = EdgePick::read(json);
    // Of objects with edges that were clicked, only those count.
    let is_clicked = |p: &&Picked| chosen.iter().any(|e| e.body == p.id);
    let rest: Vec<&Picked> = picks.iter().filter(|p| !is_clicked(p)).collect();
    let mut items = offered(&rest, tol)?;
    for pick in &chosen {
        let edge = clicked(doc, pick, tol)?;
        // Two clicks may have been on the same edge, or on both surfaces along it.
        if !items
            .iter()
            .any(|i| i.len() == 1 && i[0].coincides(&edge, tol))
        {
            items.push(vec![edge]);
        }
    }
    if items.len() < 3 {
        return Err(format!(
            "Click three or more edges around the opening, or select the curves and surfaces around \
             it ({} so far)",
            items.len()
        ));
    }
    let loops = closed_loops(&items, tol);
    if loops.is_empty() {
        return Err(format!(
            "The edges do not form one closed loop within {tol}. Pick only the sides of the opening"
        ));
    }
    let which = json_usize(json, "loop", 0) % loops.len();
    let sides: Vec<FillSide> = loops[which]
        .iter()
        .map(|&(i, k)| {
            let s = &items[i][k];
            let level = match &s.boundary {
                FillBoundary::Curve(_) => Continuity::G0,
                _ => s.level.unwrap_or(continuity),
            };
            FillSide::new(s.boundary.clone(), level)
        })
        .collect();
    let most = sides.iter().map(|s| s.continuity).max();
    let options = FillOptions {
        degree: if most == Some(Continuity::G3) { 5 } else { 4 },
        bubble: json_f64(json, "bubble", 0.0),
        tension: json_f64(json, "tension", 0.0).max(0.0),
        loop_tol: tol,
        ..Default::default()
    };
    let r = fill_surface(&sides, &options).map_err(failed)?;
    let corner = r.max_corner_mismatch_deg;
    let text = if corner > 1.0 {
        format!(
            " · WARNING: at a corner its two sides ask for directions {corner:.0}° apart, so it cannot \
             be smooth there. G0 on one of them avoids that"
        )
    } else {
        let angle = (r.sides.iter())
            .filter(|s| s.requested >= Continuity::G1)
            .map(|s| s.seam.max_normal_angle_deg)
            .fold(0.0, f64::max);
        format!(", angle {}°{}", off(angle), verdict(r.converged))
    };
    let gap = (r.sides.iter())
        .map(|s| s.seam.max_position_gap)
        .fold(0.0, f64::max);
    let kind = body_of(r, json_bool(json, "patches", false))?;
    let n = sides.len();
    doc.push_undo();
    let id = doc.add_body("Energy Patch", kind);
    Ok(format!(
        "Energy Patch #{id} ({n} sides, loop {} of {}) · gap {}{text}",
        which + 1,
        loops.len(),
        off(gap)
    ))
}

/// A wavy ring of curves, for showing what the patch does.
pub(crate) fn sample_ring(
    origin: DVec3,
    sides: usize,
    bulge: f64,
) -> Result<Vec<NurbsCurve>, String> {
    let corner = |k: usize| {
        let (a, wave) = (
            std::f64::consts::TAU * (k % sides) as f64 / sides as f64,
            0.22 * ((k % sides) as f64 * 1.7).sin(),
        );
        origin + DVec3::new(2.2 * a.cos(), 2.2 * a.sin(), wave)
    };
    (0..sides)
        .map(|k| {
            let (a, b) = (corner(k), corner(k + 1));
            let out = ((a + b) * 0.5 - origin).normalize() * (0.12 * (b - a).length());
            let lift = out + DVec3::Z * (0.14 * bulge);
            let knots = [[0.0; 4], [1.0; 4]].concat();
            let points = [a, a + (b - a) * 0.33 + lift, a + (b - a) * 0.67 + lift, b];
            NurbsCurve::new(3, knots, &points, &[1.0; 4]).map_err(|e| e.to_string())
        })
        .collect()
}

/// The steps of older files, which made patches with many sides in another way.
impl StudioDoc {
    pub(crate) fn run_older_patch(&mut self, json: &str) -> Result<String, String> {
        let bulge = json_f64(json, "bubble", 0.55).clamp(-2.0, 2.0);
        let mut curves: Vec<NurbsCurve> = self.curves_of(json).into_iter().map(|c| c.1).collect();
        if curves.len() < 3 {
            let at = |key: &str, other: f64| json_f64(json, key, other);
            let origin = DVec3::new(at("x", 0.0), at("y", 0.0), at("z", 0.6));
            let sides = json_usize(json, "sides", 5).clamp(3, 6);
            curves = sample_ring(origin, sides, bulge)?;
        }
        let (kind, converged) = inside_of(&curves, bulge, 0.0, None)?;
        self.push_undo();
        let id = self.add_body("Energy Patch", kind);
        Ok(format!(
            "Energy Patch #{id} ({} sides){}",
            curves.len(),
            verdict(converged)
        ))
    }

    /// Gives such a patch another bulge.
    pub(crate) fn run_older_bulge(&mut self, json: &str) -> Result<String, String> {
        let idx = self.find_idx(json_u64(json, "id", 0))?;
        let body = &self.bodies[idx];
        let faces = body.kind.faces();
        let curves = (body.cache.edges_meta.iter()).map(|e| edge_curve(&faces, e));
        let curves: Vec<NurbsCurve> = curves.collect::<Result<_, _>>().map_err(failed)?;
        let bulge = if json_bool(json, "optimize", false) {
            0.0
        } else {
            json_f64(json, "bubble", 0.0).clamp(-2.5, 2.5)
        };
        let (kind, converged) = inside_of(&curves, bulge, 0.0, None)?;
        self.push_undo();
        self.bodies[idx].cache = build_display_cache(&kind);
        self.bodies[idx].kind = kind;
        Ok(format!("Bulge {bulge:+.2}{}", verdict(converged)))
    }
}
