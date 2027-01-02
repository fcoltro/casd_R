//! The edges and faces that the surface tools work on.

use kernel_diag::EvalFace;
use kernel_fillet::{BlendRail, FilletError};
use kernel_geom::{EdgeSide, NurbsCurve, NurbsSurface, ParametricSurface, TrimmedNurbsSurface};
use kernel_math::{DVec2, DVec3};
use kernel_variational::FillBoundary;

use crate::document::json::{json_str, target_ids_from_json};
use crate::document::state::StudioDoc;
use crate::objects::display::build_display_cache;
use crate::objects::kind::BodyKind;

const EDGES: [EdgeSide; 4] = [EdgeSide::U0, EdgeSide::U1, EdgeSide::V0, EdgeSide::V1];

/// The natural edges of the surface. Where the trim cuts a part of an edge off, the longest
/// remaining part counts.
pub(crate) fn edges(f: &TrimmedNurbsSurface) -> Vec<FaceEdge> {
    const N: u32 = 64;
    let whole = |side| FaceEdge {
        side,
        from: 0.0,
        to: 1.0,
    };
    if f.is_whole() {
        return EDGES.map(whole).to_vec();
    }
    let face = EvalFace::from(f);
    let kept = |side: EdgeSide| {
        let on = |x: f64| face.contains(edge_uv(&f.surface, side, x.clamp(1e-6, 1.0 - 1e-6), 1e-6));
        // Where the trim crosses the edge between a kept point and a removed one.
        let border = |mut inside: f64, mut outside: f64| {
            for _ in 0..40 {
                let mid = 0.5 * (inside + outside);
                if on(mid) { inside = mid } else { outside = mid }
            }
            inside
        };
        let at = |k: u32| f64::from(k) / f64::from(N);
        let mut best: Option<FaceEdge> = None;
        let mut k = 0;
        while k <= N {
            if !on(at(k)) {
                k += 1;
                continue;
            }
            let first = k;
            while k < N && on(at(k + 1)) {
                k += 1;
            }
            let from = if first == 0 {
                0.0
            } else {
                border(at(first), at(first - 1))
            };
            let to = if k == N {
                1.0
            } else {
                border(at(k), at(k + 1))
            };
            if to - from > best.map_or(1e-3, |b| b.to - b.from) {
                best = Some(FaceEdge { side, from, to });
            }
            k += 1;
        }
        best
    };
    EDGES.into_iter().filter_map(kept).collect()
}

/// A part of an edge, given as fractions of it.
#[derive(Debug, Clone, Copy, PartialEq)]
pub(crate) struct FaceEdge {
    pub(crate) side: EdgeSide,
    pub(crate) from: f64,
    pub(crate) to: f64,
}

impl FaceEdge {
    pub(crate) fn point(&self, s: &NurbsSurface, f: f64) -> DVec3 {
        edge_point(s, self.side, self.from + (self.to - self.from) * f)
    }

    pub(crate) fn boundary(&self, s: &NurbsSurface) -> FillBoundary {
        let d = match self.side {
            EdgeSide::U0 | EdgeSide::U1 => s.domain_v(),
            EdgeSide::V0 | EdgeSide::V1 => s.domain_u(),
        };
        let at = |f: f64| d.0 + (d.1 - d.0) * f;
        FillBoundary::SurfaceEdge {
            surface: s.clone(),
            edge: self.side,
            range: (self.to - self.from < 1.0).then(|| (at(self.from), at(self.to))),
        }
    }
}

/// Point of the parameter plane at fraction `f` along an edge, moved inwards by the share `inset`.
fn edge_uv(s: &NurbsSurface, e: EdgeSide, f: f64, inset: f64) -> DVec2 {
    let (u, v) = (s.domain_u(), s.domain_v());
    let at = |d: (f64, f64), x: f64| d.0 + (d.1 - d.0) * x;
    match e {
        EdgeSide::U0 => DVec2::new(at(u, inset), at(v, f)),
        EdgeSide::U1 => DVec2::new(at(u, 1.0 - inset), at(v, f)),
        EdgeSide::V0 => DVec2::new(at(u, f), at(v, inset)),
        EdgeSide::V1 => DVec2::new(at(u, f), at(v, 1.0 - inset)),
    }
}

pub(crate) fn edge_point(s: &NurbsSurface, e: EdgeSide, f: f64) -> DVec3 {
    let p = edge_uv(s, e, f, 0.0);
    s.evaluate(p.x, p.y).point
}

pub(crate) fn parse_edge(json: &str, key: &str) -> Result<Option<EdgeSide>, String> {
    match json_str(json, key, "auto").as_str() {
        "auto" => Ok(None),
        "u0" => Ok(Some(EdgeSide::U0)),
        "u1" => Ok(Some(EdgeSide::U1)),
        "v0" => Ok(Some(EdgeSide::V0)),
        "v1" => Ok(Some(EdgeSide::V1)),
        other => Err(format!("Unknown edge '{other}'")),
    }
}

/// What a selected body offers to the tools.
pub(crate) struct Picked {
    pub(crate) id: u64,
    pub(crate) name: String,
    pub(crate) faces: Vec<TrimmedNurbsSurface>,
    pub(crate) curve: Option<NurbsCurve>,
}

pub(crate) fn picked(doc: &StudioDoc, json: &str) -> Result<Vec<Picked>, String> {
    let mut out: Vec<Picked> = Vec::new();
    for id in target_ids_from_json(json) {
        if out.iter().any(|p| p.id == id) {
            continue;
        }
        let body = &doc.bodies[doc.find_idx(id)?];
        let faces = body.kind.faces();
        let curve = match &body.kind {
            BodyKind::Curve3D { curve, .. } => Some(curve.clone()),
            _ => None,
        };
        if faces.is_empty() && curve.is_none() {
            return Err(format!(
                "'{}' is neither a NURBS surface nor a curve",
                body.name
            ));
        }
        out.push(Picked {
            id,
            name: body.name.clone(),
            faces,
            curve,
        });
    }
    Ok(out)
}

/// A face by its body and its place in that body.
pub(crate) type FaceAt = (u64, usize);

pub(crate) fn faces_of(picks: &[Picked]) -> Vec<(FaceAt, &TrimmedNurbsSurface)> {
    picks
        .iter()
        .flat_map(|p| p.faces.iter().enumerate().map(|(i, f)| ((p.id, i), f)))
        .collect()
}

/// Puts `with` in the place of each face. The other faces of the body stay as they are.
pub(crate) fn replace_faces(
    doc: &mut StudioDoc,
    mut edits: Vec<(FaceAt, Vec<TrimmedNurbsSurface>)>,
) -> Result<(), String> {
    // From the back, so that the places of the faces still to come stay valid.
    edits.sort_by_key(|((_, face), _)| std::cmp::Reverse(*face));
    for ((id, face), with) in edits {
        let idx = doc.find_idx(id)?;
        let mut faces = doc.bodies[idx].kind.faces();
        faces.splice(face..=face, with);
        doc.bodies[idx].kind = BodyKind::Surfaces { faces };
        doc.bodies[idx].cache = build_display_cache(&doc.bodies[idx].kind);
    }
    Ok(())
}

/// Trims faces back to their rails, as far as that is possible, and says what was not.
pub(crate) fn trim_to_rails(
    faces: &[(FaceAt, &TrimmedNurbsSurface, &BlendRail)],
) -> (Vec<(FaceAt, Vec<TrimmedNurbsSurface>)>, String) {
    let mut edits = Vec::new();
    let mut notes = String::new();
    for (k, (at, face, rail)) in faces.iter().enumerate() {
        let side = if k == 0 { "first" } else { "second" };
        match rail.trim_face(face) {
            Ok(t) => edits.push((*at, t)),
            Err(FilletError::RailDoesNotDivideSurface) => {
                notes += &format!(
                    " · {side} surface not trimmed: the fillet ends inside it, because the other \
                     surface is too short there"
                );
            }
            Err(e) => notes += &format!(" · {side} surface not trimmed: {e}"),
        }
    }
    (edits, notes)
}

/// Mean distance between two edges given by points at even fractions, in the better direction.
pub(crate) fn edge_gap(a: &[DVec3], b: &[DVec3]) -> f64 {
    let along = |b: &mut dyn Iterator<Item = &DVec3>| -> f64 {
        a.iter()
            .zip(b)
            .map(|(p, q)| (*p - *q).length())
            .sum::<f64>()
            / a.len() as f64
    };
    along(&mut b.iter()).min(along(&mut b.iter().rev()))
}
