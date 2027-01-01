//! NURBS surface tools on the bodies of a document: surface fillet, freeform blend, tubular offset,
//! corner blend and fill surface. They run as `StudioDoc` commands, so undo, the feature history
//! and the command palette treat them like every other operation.

use kernel_class_a::Continuity;
use kernel_diag::EvalFace;
use kernel_fillet::{
    BlendRail, BlendSide, BlendTolerances, CornerBlendOptions, CornerFillet, FilletError,
    FilletSection, FreeformBlendOptions, SizeLaw, SurfaceFilletOptions, corner_blend,
    freeform_blend, surface_fillet, tubular_offset,
};
use kernel_geom::{
    EdgeSide, NurbsCurve, NurbsSurface, ParametricCurve, ParametricSurface, TrimmedNurbsSurface,
};
use kernel_math::{DVec2, DVec3};
use kernel_variational::{FillBoundary, FillOptions, FillSide, fill_surface};

use crate::document::{
    BodyKind, StudioDoc, build_display_cache, json_bool, json_f64, json_str, json_usize,
    target_ids_from_json,
};

/// Commands handled by [`run`].
pub const OPS: [&str; 5] = [
    "surface_fillet",
    "freeform_blend",
    "tube_offset",
    "corner_blend",
    "fill_surface",
];

const EDGES: [EdgeSide; 4] = [EdgeSide::U0, EdgeSide::U1, EdgeSide::V0, EdgeSide::V1];

/// The natural edges of the surface. Where the trim cuts a part of an edge off, the longest
/// remaining part counts.
fn edges(f: &TrimmedNurbsSurface) -> Vec<FaceEdge> {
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
struct FaceEdge {
    side: EdgeSide,
    from: f64,
    to: f64,
}

impl FaceEdge {
    fn point(&self, s: &NurbsSurface, f: f64) -> DVec3 {
        edge_point(s, self.side, self.from + (self.to - self.from) * f)
    }

    fn boundary(&self, s: &NurbsSurface) -> FillBoundary {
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

fn edge_point(s: &NurbsSurface, e: EdgeSide, f: f64) -> DVec3 {
    let p = edge_uv(s, e, f, 0.0);
    s.evaluate(p.x, p.y).point
}

fn parse_continuity(json: &str, key: &str) -> Result<Continuity, String> {
    match json_str(json, key, "G2").as_str() {
        "G0" => Ok(Continuity::G0),
        "G1" => Ok(Continuity::G1),
        "G2" => Ok(Continuity::G2),
        "G3" => Ok(Continuity::G3),
        other => Err(format!("Unknown continuity '{other}'")),
    }
}

fn parse_edge(json: &str, key: &str) -> Result<Option<EdgeSide>, String> {
    match json_str(json, key, "auto").as_str() {
        "auto" => Ok(None),
        "u0" => Ok(Some(EdgeSide::U0)),
        "u1" => Ok(Some(EdgeSide::U1)),
        "v0" => Ok(Some(EdgeSide::V0)),
        "v1" => Ok(Some(EdgeSide::V1)),
        other => Err(format!("Unknown edge '{other}'")),
    }
}

fn positive(json: &str, key: &str, default: f64) -> Result<f64, String> {
    let x = json_f64(json, key, default);
    if x.is_finite() && x > 0.0 {
        Ok(x)
    } else {
        Err(format!("'{key}' must be larger than zero"))
    }
}

/// Said after the message when a result misses its tolerances.
fn verdict(converged: bool) -> &'static str {
    if converged {
        ""
    } else {
        " · WARNING: outside tolerance, check with Evaluate"
    }
}

/// What a selected body offers to the tools.
struct Picked {
    id: u64,
    name: String,
    faces: Vec<TrimmedNurbsSurface>,
    curve: Option<NurbsCurve>,
}

fn picked(doc: &StudioDoc, json: &str) -> Result<Vec<Picked>, String> {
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
type FaceAt = (u64, usize);

fn faces_of(picks: &[Picked]) -> Vec<(FaceAt, &TrimmedNurbsSurface)> {
    picks
        .iter()
        .flat_map(|p| p.faces.iter().enumerate().map(|(i, f)| ((p.id, i), f)))
        .collect()
}

/// Puts `with` in the place of each face. The other faces of the body stay as they are.
fn replace_faces(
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
fn trim_to_rails(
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

/// Runs one of [`OPS`]. The document is unchanged if it fails.
pub fn run(doc: &mut StudioDoc, op: &str, json: &str) -> Result<String, String> {
    let picks = picked(doc, json)?;
    match op {
        "surface_fillet" => run_surface_fillet(doc, &picks, json),
        "freeform_blend" => run_freeform_blend(doc, &picks, json),
        "tube_offset" => run_tube_offset(doc, &picks, json),
        "corner_blend" => run_corner_blend(doc, &picks, json),
        "fill_surface" => run_fill_surface(doc, &picks, json),
        _ => Err(format!("Unknown surface tool '{op}'")),
    }
}

fn run_surface_fillet(doc: &mut StudioDoc, picks: &[Picked], json: &str) -> Result<String, String> {
    let faces = faces_of(picks);
    if faces.len() < 2 {
        return Err("Select the two surfaces to fillet (Shift+Click)".into());
    }
    let (r0, r1) = (
        positive(json, "r_start", 0.5)?,
        positive(json, "r_end", json_f64(json, "r_start", 0.5))?,
    );
    let form_factor = json_f64(json, "form", 1.0);
    let section = match json_str(json, "section", "g2").as_str() {
        "linear" => FilletSection::Linear,
        "circular" => FilletSection::Circular,
        "chordal" => FilletSection::Chordal,
        "g1" => FilletSection::Conic { form_factor },
        "g2" => FilletSection::Curvature {
            continuity: Continuity::G2,
            form_factor,
        },
        "g3" => FilletSection::Curvature {
            continuity: Continuity::G3,
            form_factor,
        },
        other => return Err(format!("Unknown fillet section '{other}'")),
    };
    let size = if r0 == r1 {
        SizeLaw::Constant(r0)
    } else {
        SizeLaw::Linear { start: r0, end: r1 }
    };
    let mut options = SurfaceFilletOptions::new(section, size);
    const SIDES: [(bool, bool); 4] = [(false, false), (true, false), (false, true), (true, true)];
    let sides = match json_usize(json, "side", 0) {
        0 => &SIDES[..],
        k @ 1..=4 => &SIDES[k - 1..k],
        k => return Err(format!("Fillet side {k} does not exist")),
    };
    // Two bodies are filleted with each other, a single one between its own faces.
    let pairs: Vec<(usize, usize)> = (0..faces.len())
        .flat_map(|i| (i + 1..faces.len()).map(move |j| (i, j)))
        .filter(|&(i, j)| picks.len() == 1 || faces[i].0.0 != faces[j].0.0)
        .take(24)
        .collect();
    let mut failure = FilletError::DoesNotFit;
    let mut found = None;
    'search: for (i, j) in pairs {
        for (k, &(flip_a, flip_b)) in sides.iter().enumerate() {
            (options.flip_a, options.flip_b) = (flip_a, flip_b);
            match surface_fillet(&faces[i].1.surface, &faces[j].1.surface, &options) {
                Ok(r) => {
                    let side = if sides.len() == 1 {
                        json_usize(json, "side", 0)
                    } else {
                        k + 1
                    };
                    // Of the fillets between two surfaces, one that reaches across both of them.
                    let across = [(i, &r.rail_a), (j, &r.rail_b)]
                        .iter()
                        .all(|(f, rail)| rail.trim_face(faces[*f].1).is_ok());
                    if across || found.is_none() {
                        found = Some((i, j, side, r));
                    }
                    if across {
                        break 'search;
                    }
                }
                Err(e) => failure = e,
            }
        }
        if found.is_some() {
            break;
        }
    }
    let Some((i, j, side, r)) = found else {
        return Err(format!(
            "Surface Fillet failed: {failure}. Try another size or side"
        ));
    };
    let (edits, notes) = if json_bool(json, "trim", true) {
        trim_to_rails(&[
            (faces[i].0, faces[i].1, &r.rail_a),
            (faces[j].0, faces[j].1, &r.rail_b),
        ])
    } else {
        Default::default()
    };
    let size = if r0 == r1 {
        format!("{r0:.3}")
    } else {
        format!("{r0:.3} to {r1:.3}")
    };
    doc.push_undo();
    replace_faces(doc, edits)?;
    let id = doc.add_body("Surface Fillet", BodyKind::surface(r.surface));
    Ok(format!(
        "Surface Fillet #{id} (size {size}, side {side}){}{notes}",
        verdict(r.converged)
    ))
}

/// Mean distance between two edges given by points at even fractions, in the better direction.
fn edge_gap(a: &[DVec3], b: &[DVec3]) -> f64 {
    let along = |b: &mut dyn Iterator<Item = &DVec3>| -> f64 {
        a.iter()
            .zip(b)
            .map(|(p, q)| (*p - *q).length())
            .sum::<f64>()
            / a.len() as f64
    };
    along(&mut b.iter()).min(along(&mut b.iter().rev()))
}

fn run_freeform_blend(doc: &mut StudioDoc, picks: &[Picked], json: &str) -> Result<String, String> {
    struct Candidate {
        body: usize,
        boundary: FillBoundary,
        points: Vec<DVec3>,
        label: String,
    }
    if picks.is_empty() || (picks.len() == 1 && picks[0].faces.len() < 2) {
        return Err("Select two surfaces, or a surface and a curve (Shift+Click)".into());
    }
    let two_bodies = picks.len() > 1;
    let wanted = [parse_edge(json, "edge_a")?, parse_edge(json, "edge_b")?];
    let side_of = |k: usize| -> Vec<Candidate> {
        let p = &picks[if two_bodies { k } else { 0 }];
        if let Some(c) = &p.curve {
            let (t0, t1) = c.domain();
            return vec![Candidate {
                body: 0,
                boundary: FillBoundary::Curve(c.clone()),
                points: (0..=8)
                    .map(|i| c.evaluate(t0 + (t1 - t0) * f64::from(i) / 8.0).point)
                    .collect(),
                label: "curve".into(),
            }];
        }
        let mut out = Vec::new();
        for (i, f) in p.faces.iter().enumerate() {
            for edge in edges(f) {
                if wanted[k].is_none_or(|w| w == edge.side) {
                    let s = &f.surface;
                    out.push(Candidate {
                        body: i,
                        points: (0..=8).map(|i| edge.point(s, f64::from(i) / 8.0)).collect(),
                        boundary: edge.boundary(s),
                        label: format!("edge {:?}", edge.side),
                    });
                }
            }
        }
        out
    };
    let (ca, cb) = (side_of(0), side_of(1));
    let (a, b) = ca
        .iter()
        .flat_map(|a| cb.iter().map(move |b| (a, b)))
        // Within one body the sides belong to different faces.
        .filter(|(a, b)| two_bodies || a.body < b.body)
        .min_by(|x, y| {
            edge_gap(&x.0.points, &x.1.points).total_cmp(&edge_gap(&y.0.points, &y.1.points))
        })
        .ok_or("The chosen edges are trimmed away")?;
    let (shape, crown) = (positive(json, "shape", 1.0)?, json_f64(json, "crown", 0.0));
    let side = |c: &Candidate, key: &str| -> Result<BlendSide, String> {
        let continuity = match c.boundary {
            FillBoundary::Curve(_) => Continuity::G0,
            _ => parse_continuity(json, key)?,
        };
        let mut s = BlendSide::new(c.boundary.clone(), continuity);
        (s.tangent_scale, s.crown) = (shape, crown);
        Ok(s)
    };
    let (sa, sb) = (side(a, "cont_a")?, side(b, "cont_b")?);
    let options = FreeformBlendOptions {
        flip_direction: json_bool(json, "flip", false),
        ..Default::default()
    };
    let r =
        freeform_blend(&sa, &sb, &options).map_err(|e| format!("Freeform Blend failed: {e}"))?;
    let text = format!(
        "{} {:?} ↔ {} {:?}{}",
        a.label,
        sa.continuity,
        b.label,
        sb.continuity,
        verdict(r.converged)
    );
    doc.push_undo();
    let id = doc.add_body("Freeform Blend", BodyKind::surface(r.surface));
    Ok(format!("Freeform Blend #{id} ({text})"))
}

fn run_tube_offset(doc: &mut StudioDoc, picks: &[Picked], json: &str) -> Result<String, String> {
    let radius = positive(json, "radius", 0.3)?;
    let hint = "Select one surface and a curve that lies on it (Shift+Click)";
    let curve = picks.iter().find_map(|p| p.curve.as_ref()).ok_or(hint)?;
    let faces = faces_of(picks);
    let mid = curve
        .evaluate(0.5 * (curve.domain().0 + curve.domain().1))
        .point;
    let (at, face) = faces
        .iter()
        .min_by(|a, b| {
            let d = |f: &TrimmedNurbsSurface| f.surface.closest_point(mid).3;
            d(a.1).total_cmp(&d(b.1))
        })
        .ok_or(hint)?;
    let r = tubular_offset(&face.surface, curve, radius, &BlendTolerances::default())
        .map_err(|e| format!("Tubular Offset failed: {e}"))?;
    let rails: Vec<_> = r.left.iter().chain(&r.right).collect();
    if rails.is_empty() {
        return Err("Tubular Offset failed: the tube does not reach the surface".into());
    }
    let converged = rails.iter().all(|x| x.converged);
    let mut note = verdict(converged).to_string();
    let mut edits = Vec::new();
    if json_bool(json, "trim", false) {
        // The strip between two rails goes, so that each side stays as a face of its own.
        let pieces: Result<Vec<_>, _> = rails.iter().map(|x| x.rail.trim_face(face)).collect();
        match pieces {
            Ok(p) => edits.push((*at, p.concat())),
            Err(e) => note += &format!(" · surface not trimmed: {e}"),
        }
    }
    doc.push_undo();
    replace_faces(doc, edits)?;
    for (side, rail) in [("left", &r.left), ("right", &r.right)] {
        match rail {
            Some(x) => {
                let curve = x.rail.curve.clone();
                let closed = x.rail.is_closed;
                doc.add_body(
                    format!("Tube Rail {side}"),
                    BodyKind::Curve3D { curve, closed },
                );
            }
            None => note += &format!(" · no {side} rail, it runs off the surface"),
        }
    }
    if json_bool(json, "keep_tube", false) {
        doc.add_body("Offset Tube", BodyKind::surface(r.tube));
    }
    Ok(format!(
        "Tubular Offset R={radius:.3}: {} rail(s){note}",
        rails.len()
    ))
}

fn run_corner_blend(doc: &mut StudioDoc, picks: &[Picked], json: &str) -> Result<String, String> {
    let faces = faces_of(picks);
    let n = faces.len() / 2;
    if n < 3 || faces.len() != 2 * n {
        return Err(format!(
            "Select the fillets in order around the corner, then as many surfaces between them \
             (3 + 3 for a box corner; {} selected)",
            faces.len()
        ));
    }
    let (fillets, between) = faces.split_at(n);
    let setback = json_f64(json, "setback", 0.0).max(0.0);
    // The corner is where the ends of all fillets are closest together.
    let ends: Vec<[[DVec3; 3]; 2]> = fillets
        .iter()
        .map(|(_, f)| {
            [EdgeSide::V0, EdgeSide::V1]
                .map(|e| [0.0, 0.5, 1.0].map(|t| edge_point(&f.surface, e, t)))
        })
        .collect();
    let end_of = |i: usize| -> usize {
        let reach = |e: usize| -> f64 {
            (0..n)
                .filter(|&j| j != i)
                .map(|j| {
                    (ends[i][e][1] - ends[j][0][1])
                        .length()
                        .min((ends[i][e][1] - ends[j][1][1]).length())
                })
                .sum()
        };
        usize::from(reach(1) < reach(0))
    };
    let at: Vec<usize> = (0..n).map(end_of).collect();
    // Between fillets `i` and `i + 1` lies the surface that both touch. That is looked up half-way
    // along the fillets, as at the corner they also end on a surface they do not touch.
    let touch = |i: usize, f: &TrimmedNurbsSurface| -> f64 {
        let fillet = &fillets[i].1.surface;
        [EdgeSide::U0, EdgeSide::U1]
            .into_iter()
            .map(|e| f.surface.closest_point(edge_point(fillet, e, 0.5)).3)
            .fold(f64::INFINITY, f64::min)
    };
    let mut free: Vec<usize> = (0..n).collect();
    let mut ordered = Vec::with_capacity(n);
    for i in 0..n {
        let cost = |k: usize| touch(i, between[k].1) + touch((i + 1) % n, between[k].1);
        let best = (0..free.len()).min_by(|&x, &y| cost(free[x]).total_cmp(&cost(free[y])));
        ordered.push(between[free.remove(best.unwrap_or(0))].1.surface.clone());
    }
    let specs: Vec<CornerFillet> = fillets
        .iter()
        .zip(&at)
        .map(|((_, f), &e)| CornerFillet {
            surface: f.surface.clone(),
            end: [EdgeSide::V0, EdgeSide::V1][e],
            setback,
        })
        .collect();
    let continuity = parse_continuity(json, "continuity")?;
    let options = CornerBlendOptions {
        continuity,
        ..Default::default()
    };
    let r = corner_blend(&specs, &ordered, &options)
        .map_err(|e| format!("Corner Blend failed: {e}"))?;
    let text = verdict(r.patch.converged);
    let patch = if r.patch.is_four_sided {
        BodyKind::surface(r.patch.surface.surface)
    } else {
        BodyKind::Surfaces {
            faces: vec![r.patch.surface],
        }
    };
    let edits = fillets
        .iter()
        .zip(r.fillets)
        .map(|((at, _), cut)| (*at, vec![TrimmedNurbsSurface::untrimmed(cut)]))
        .collect();
    doc.push_undo();
    replace_faces(doc, edits)?;
    let id = doc.add_body("Corner Blend", patch);
    Ok(format!(
        "Corner Blend #{id} ({n} fillets cut back, {continuity:?}){text}"
    ))
}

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

fn run_fill_surface(doc: &mut StudioDoc, picks: &[Picked], json: &str) -> Result<String, String> {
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

/// Sample scene with something to try each tool on: an inner corner, two panels with a gap and a
/// curve on one of them, and a frame of curves.
pub fn sample_scene() -> Vec<(String, BodyKind)> {
    let v = DVec3::new;
    // Sheet from `o` spanned by `a` and `b`. Its middle is pulled towards `bulge`, while it leaves
    // its edges flat, so that fillets end square at them.
    let sheet = |o: DVec3, a: DVec3, b: DVec3, bulge: DVec3| {
        let knots = [[0.0; 6], [1.0; 6]].concat();
        let points: Vec<DVec3> = (0..36)
            .map(|k| {
                let (i, j) = (k / 6, k % 6);
                let inner = (2..4).contains(&i) && (2..4).contains(&j);
                let p = o + a * (f64::from(i) / 5.0) + b * (f64::from(j) / 5.0);
                if inner { p + bulge } else { p }
            })
            .collect();
        NurbsSurface::new(5, 5, knots.clone(), knots, 6, 6, &points, &[1.0; 36])
    };
    let mut out = Vec::new();
    let mut add = |name: &str, s: &Result<NurbsSurface, _>| {
        if let Ok(s) = s {
            out.push((name.to_string(), BodyKind::surface(s.clone())));
        }
    };
    let o = v(-6.0, -2.0, 0.0);
    let (x, y, z) = (v(4.0, 0.0, 0.0), v(0.0, 4.0, 0.0), v(0.0, 0.0, 3.0));
    add("Corner Floor", &sheet(o, x, y, v(0.0, 0.0, 0.6)));
    add("Corner Wall 1", &sheet(o, y, z, v(0.6, 0.0, 0.0)));
    add("Corner Wall 2", &sheet(o, z, x, v(0.0, 0.6, 0.0)));
    let panel = sheet(v(0.0, -2.0, 0.0), v(2.5, 0.0, 0.0), y, v(0.0, 0.0, 1.2));
    add("Panel A", &panel);
    add(
        "Panel B",
        &sheet(v(4.5, -2.0, 1.2), v(2.5, 0.0, 0.0), y, v(0.0, 0.0, 1.2)),
    );
    if let Some(curve) = panel.ok().and_then(|p| p.extract_iso_u(0.5).ok()) {
        out.push((
            "Curve on Panel A".into(),
            BodyKind::Curve3D {
                curve,
                closed: false,
            },
        ));
    }
    let corner = |k: u32| {
        let a = std::f64::consts::TAU * f64::from(k % 5) / 5.0;
        v(
            3.5 + 1.8 * a.cos(),
            -5.0 + 1.8 * a.sin(),
            0.5 + 0.4 * f64::from(k % 5 % 2),
        )
    };
    for k in 0..5 {
        let (a, b) = (corner(k), corner(k + 1));
        let middle = (a + b) * 0.5 + v(0.0, 0.0, 0.5);
        let knots = vec![0.0, 0.0, 0.0, 1.0, 1.0, 1.0];
        if let Ok(curve) = NurbsCurve::new(2, knots, &[a, middle, b], &[1.0; 3]) {
            out.push((
                format!("Frame {}", k + 1),
                BodyKind::Curve3D {
                    curve,
                    closed: false,
                },
            ));
        }
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::app::{CreateTool, StudioApp};
    use crate::surface_evaluate::{EvaluateOptions, Measurement, evaluate};
    use crate::workbenches::LengthUnit;

    fn v(x: f64, y: f64, z: f64) -> DVec3 {
        DVec3::new(x, y, z)
    }

    /// Flat rectangle from `o` spanned by `a` and `b`.
    fn flat(o: DVec3, a: DVec3, b: DVec3) -> NurbsSurface {
        let k = vec![0.0, 0.0, 1.0, 1.0];
        NurbsSurface::new(
            1,
            1,
            k.clone(),
            k,
            2,
            2,
            &[o, o + b, o + a, o + a + b],
            &[1.0; 4],
        )
        .unwrap()
    }

    fn polyline(a: DVec3, b: DVec3) -> NurbsCurve {
        NurbsCurve::new(1, vec![0.0, 0.0, 1.0, 1.0], &[a, b], &[1.0; 2]).unwrap()
    }

    fn empty() -> StudioDoc {
        let mut doc = StudioDoc::new();
        doc.bodies.clear();
        doc
    }

    fn add(doc: &mut StudioDoc, s: NurbsSurface) -> u64 {
        doc.add_body("Sheet", BodyKind::surface(s))
    }

    fn add_curve(doc: &mut StudioDoc, curve: NurbsCurve) -> u64 {
        doc.add_body(
            "Curve",
            BodyKind::Curve3D {
                curve,
                closed: false,
            },
        )
    }

    fn command(doc: &mut StudioDoc, op: &str, ids: &[u64], rest: &str) -> Result<String, String> {
        let ids = StudioApp::ids_json(ids);
        doc.execute_command(&format!(r#"{{"op":"{op}","ids":{ids}{rest}}}"#))
    }

    fn faces(doc: &StudioDoc, id: u64) -> Vec<TrimmedNurbsSurface> {
        doc.bodies[doc.find_idx(id).unwrap()].kind.faces()
    }

    fn last(doc: &StudioDoc) -> u64 {
        doc.bodies.last().unwrap().id
    }

    /// Floor and wall meeting along the y axis.
    fn floor_and_wall(doc: &mut StudioDoc) -> [u64; 2] {
        let floor = add(doc, flat(DVec3::ZERO, v(4.0, 0.0, 0.0), v(0.0, 4.0, 0.0)));
        [
            floor,
            add(doc, flat(DVec3::ZERO, v(0.0, 4.0, 0.0), v(0.0, 0.0, 4.0))),
        ]
    }

    fn graded(doc: &StudioDoc, ids: &[u64], target: Continuity) -> Vec<(String, bool)> {
        let options = EvaluateOptions {
            target,
            ..Default::default()
        };
        let e = evaluate(
            doc,
            ids,
            Measurement::Continuity,
            &options,
            LengthUnit::default(),
        )
        .unwrap();
        let good = crate::surface_evaluate::GOOD;
        e.rows
            .into_iter()
            .map(|r| (r.text, r.grade == Some(good)))
            .collect()
    }

    #[test]
    fn surface_fillet_trims_both_sides_and_undoes() {
        for (section, level) in [
            ("linear", Continuity::G0),
            ("circular", Continuity::G1),
            ("g1", Continuity::G1),
            ("g2", Continuity::G2),
            ("g3", Continuity::G3),
        ] {
            let mut doc = empty();
            let ids = floor_and_wall(&mut doc);
            let rest = format!(r#","section":"{section}","r_start":0.5,"form":1.3"#);
            let msg = command(&mut doc, "surface_fillet", &ids, &rest).unwrap();
            assert!(
                !msg.contains("WARNING") && !msg.contains("not trimmed"),
                "{msg}"
            );
            for id in ids {
                assert!(matches!(&faces(&doc, id)[..], [f] if !f.is_whole()));
            }
            let fillet = last(&doc);
            for id in ids {
                let seams = graded(&doc, &[id, fillet], level);
                assert!(
                    !seams.is_empty() && seams.iter().all(|s| s.1),
                    "{section}: {seams:?}"
                );
            }
            doc.execute_command(r#"{"op":"undo"}"#).unwrap();
            assert_eq!(doc.bodies.len(), 2);
            assert!(matches!(&faces(&doc, ids[0])[..], [f] if f.is_whole()));
        }
    }

    #[test]
    fn every_tool_works_on_the_sample_scene() {
        let mut doc = StudioDoc::new();
        doc.load_preset("surface_tools").unwrap();
        let id = |name: &str| doc.bodies.iter().find(|b| b.name == name).unwrap().id;
        let walls = ["Corner Floor", "Corner Wall 1", "Corner Wall 2"].map(id);
        let [a, b, curve] = ["Panel A", "Panel B", "Curve on Panel A"].map(id);
        let frame: Vec<u64> = (1..=5).map(|k| id(&format!("Frame {k}"))).collect();
        let mut ok = |op: &str, ids: &[u64], rest: &str| {
            let msg = command(&mut doc, op, ids, rest).unwrap();
            assert!(
                !msg.contains("WARNING") && !msg.contains("not trimmed"),
                "{msg}"
            );
            last(&doc)
        };
        let mut corner = Vec::new();
        for (i, j) in [(0, 1), (1, 2), (2, 0)] {
            corner.push(ok(
                "surface_fillet",
                &[walls[i], walls[j]],
                r#","r_start":0.5,"trim":false"#,
            ));
        }
        corner.extend(walls);
        ok("corner_blend", &corner, r#","continuity":"G1""#);
        ok("surface_fillet", &walls[..2], r#","r_start":0.5"#);
        ok("freeform_blend", &[a, b], "");
        ok("tube_offset", &[a, curve], r#","trim":true"#);
        ok("fill_surface", &frame, "");
    }

    #[test]
    fn a_fillet_that_does_not_fit_changes_nothing() {
        let mut doc = empty();
        let ids = floor_and_wall(&mut doc);
        let before = doc.undo_depth();
        assert!(command(&mut doc, "surface_fillet", &ids, r#","r_start":50"#).is_err());
        assert!(command(&mut doc, "surface_fillet", &ids[..1], "").is_err());
        assert!(command(&mut doc, "surface_fillet", &ids, r#","r_start":-1"#).is_err());
        assert_eq!((doc.bodies.len(), doc.undo_depth()), (2, before));
    }

    #[test]
    fn a_group_keeps_its_other_surfaces_when_one_is_trimmed() {
        let mut doc = empty();
        let group = doc.add_body(
            "Group",
            BodyKind::surfaces(vec![
                flat(DVec3::ZERO, v(4.0, 0.0, 0.0), v(0.0, 4.0, 0.0)),
                flat(DVec3::ZERO, v(0.0, 4.0, 0.0), v(0.0, 0.0, 4.0)),
                flat(v(20.0, 0.0, 0.0), v(4.0, 0.0, 0.0), v(0.0, 4.0, 0.0)),
            ]),
        );
        command(&mut doc, "surface_fillet", &[group], r#","r_start":0.5"#).unwrap();
        assert_eq!(doc.bodies.len(), 2);
        let whole: Vec<bool> = faces(&doc, group)
            .iter()
            .map(TrimmedNurbsSurface::is_whole)
            .collect();
        assert_eq!(whole, [false, false, true]);
    }

    #[test]
    fn freeform_blend_takes_the_facing_edges() {
        let mut doc = empty();
        let a = add(
            &mut doc,
            flat(DVec3::ZERO, v(2.0, 0.0, 0.0), v(0.0, 3.0, 0.0)),
        );
        let b = add(
            &mut doc,
            flat(v(4.0, 0.0, 1.0), v(2.0, 0.0, 0.0), v(0.0, 3.0, 0.0)),
        );
        let msg = command(
            &mut doc,
            "freeform_blend",
            &[a, b],
            r#","cont_a":"G3","cont_b":"G1""#,
        )
        .unwrap();
        assert!(
            msg.contains("U1") && msg.contains("U0") && !msg.contains("WARNING"),
            "{msg}"
        );
        let blend = last(&doc);
        assert!(graded(&doc, &[a, blend], Continuity::G3)[0].1);
        assert!(graded(&doc, &[b, blend], Continuity::G1)[0].1);

        // To a curve, and with an edge chosen by hand.
        let c = add_curve(&mut doc, polyline(v(-2.0, 0.0, 1.0), v(-2.0, 3.0, 1.0)));
        let msg = command(&mut doc, "freeform_blend", &[a, c], "").unwrap();
        assert!(msg.contains("U0") && msg.contains("curve G0"), "{msg}");
        let msg = command(&mut doc, "freeform_blend", &[a, b], r#","edge_a":"v1""#).unwrap();
        assert!(msg.contains("V1"), "{msg}");
    }

    #[test]
    fn tube_offset_makes_rails_and_cuts_the_strip() {
        let mut doc = empty();
        let s = add(
            &mut doc,
            flat(DVec3::ZERO, v(4.0, 0.0, 0.0), v(0.0, 4.0, 0.0)),
        );
        let c = add_curve(&mut doc, polyline(v(2.0, 0.0, 0.0), v(2.0, 4.0, 0.0)));
        let msg = command(
            &mut doc,
            "tube_offset",
            &[c, s],
            r#","radius":0.5,"trim":true,"keep_tube":true"#,
        )
        .unwrap();
        assert!(
            msg.contains("2 rail(s)") && !msg.contains("WARNING"),
            "{msg}"
        );
        assert_eq!(doc.bodies.len(), 5);
        let pieces = faces(&doc, s);
        assert_eq!(pieces.len(), 2);
        let covers = |x: f64| {
            pieces
                .iter()
                .any(|f| EvalFace::from(f).contains(DVec2::new(x / 4.0, 0.5)))
        };
        assert!(covers(1.0) && covers(3.0) && !covers(1.6) && !covers(2.4));
        // Without a curve there is nothing to follow.
        assert!(command(&mut doc, "tube_offset", &[s], "").is_err());
    }

    #[test]
    fn corner_blend_sorts_the_surfaces_by_itself() {
        let mut doc = empty();
        let (x, y, z) = (v(4.0, 0.0, 0.0), v(0.0, 4.0, 0.0), v(0.0, 0.0, 4.0));
        let walls = [
            flat(DVec3::ZERO, x, y),
            flat(DVec3::ZERO, y, z),
            flat(DVec3::ZERO, z, x),
        ]
        .map(|s| add(&mut doc, s));
        let mut fillets = Vec::new();
        for (i, j) in [(0, 1), (1, 2), (2, 0)] {
            let rest = r#","section":"circular","r_start":0.5,"trim":false"#;
            command(&mut doc, "surface_fillet", &[walls[i], walls[j]], rest).unwrap();
            fillets.push(last(&doc));
        }
        // Every order of the three surfaces gives the same corner.
        for order in [
            [0, 1, 2],
            [0, 2, 1],
            [1, 0, 2],
            [1, 2, 0],
            [2, 0, 1],
            [2, 1, 0],
        ] {
            let mut ids = fillets.clone();
            ids.extend(order.map(|k| walls[k]));
            let msg = command(&mut doc, "corner_blend", &ids, r#","continuity":"G1""#).unwrap();
            assert!(!msg.contains("WARNING"), "{msg}");
            let corner = last(&doc);
            for id in &fillets {
                assert!(graded(&doc, &[*id, corner], Continuity::G1)[0].1);
            }
            doc.execute_command(r#"{"op":"undo"}"#).unwrap();
        }
        assert!(command(&mut doc, "corner_blend", &fillets, "").is_err());
    }

    /// Four walls of a box without floor and lid.
    fn box_walls(doc: &mut StudioDoc) -> Vec<u64> {
        let z = v(0.0, 0.0, 2.0);
        let c = [
            v(0.0, 0.0, 0.0),
            v(3.0, 0.0, 0.0),
            v(3.0, 3.0, 0.0),
            v(0.0, 3.0, 0.0),
        ];
        // Out of order on purpose.
        [0, 2, 1, 3]
            .map(|i| add(doc, flat(c[i], c[(i + 1) % 4] - c[i], z)))
            .to_vec()
    }

    #[test]
    fn fill_finds_the_openings_between_surfaces() {
        let mut doc = empty();
        let walls = box_walls(&mut doc);
        let mut heights = Vec::new();
        for k in 0..2 {
            let rest = format!(r#","continuity":"G0","loop":{k}"#);
            let msg = command(&mut doc, "fill_surface", &walls, &rest).unwrap();
            assert!(
                msg.contains("4 sides") && msg.contains("of 2)") && !msg.contains("WARNING"),
                "{msg}"
            );
            let f = &faces(&doc, last(&doc))[0];
            let s = &f.surface;
            let (u, v) = (s.domain_u(), s.domain_v());
            heights.push(s.evaluate(0.5 * (u.0 + u.1), 0.5 * (v.0 + v.1)).point.z);
        }
        heights.sort_by(f64::total_cmp);
        assert!(
            heights[0].abs() < 1e-6 && (heights[1] - 2.0).abs() < 1e-6,
            "{heights:?}"
        );
    }

    #[test]
    fn fill_closes_curves_and_rejects_open_loops() {
        let mut doc = empty();
        let p: Vec<DVec3> = (0..5)
            .map(|k| {
                let a = std::f64::consts::TAU * f64::from(k) / 5.0;
                v(2.0 * a.cos(), 2.0 * a.sin(), 0.3 * f64::from(k % 2))
            })
            .collect();
        let ids: Vec<u64> = [3, 0, 2, 4, 1]
            .map(|k| add_curve(&mut doc, polyline(p[k], p[(k + 1) % 5])))
            .to_vec();
        command(&mut doc, "fill_surface", &ids, "").unwrap();
        assert!(matches!(&faces(&doc, last(&doc))[..], [f] if !f.is_whole()));
        command(&mut doc, "fill_surface", &ids, r#","patches":true"#).unwrap();
        assert_eq!(faces(&doc, last(&doc)).len(), 5);
        let err = command(&mut doc, "fill_surface", &ids[..4], "").unwrap_err();
        assert!(err.contains("closed loop"), "{err}");
    }

    #[test]
    fn only_the_kept_part_of_an_edge_is_used() {
        let mut doc = empty();
        let [floor, wall] = floor_and_wall(&mut doc);
        command(
            &mut doc,
            "surface_fillet",
            &[floor, wall],
            r#","r_start":0.5"#,
        )
        .unwrap();
        let fillet = last(&doc);
        let edges = edges(&faces(&doc, floor)[0]);
        assert_eq!(
            edges.iter().map(|e| e.side).collect::<Vec<_>>(),
            [EdgeSide::U1, EdgeSide::V0, EdgeSide::V1]
        );
        for e in &edges[1..] {
            assert!((e.from - 0.125).abs() < 1e-4 && e.to == 1.0, "{e:?}");
        }
        // Close the open end of the channel: floor, fillet, wall and two straight curves.
        let a = add_curve(&mut doc, polyline(v(4.0, 0.0, 0.0), v(4.0, 0.0, 4.0)));
        let b = add_curve(&mut doc, polyline(v(4.0, 0.0, 4.0), v(0.0, 0.0, 4.0)));
        let msg = command(
            &mut doc,
            "fill_surface",
            &[a, wall, floor, b, fillet],
            r#","continuity":"G0""#,
        )
        .unwrap();
        assert!(msg.contains("5 sides") && !msg.contains("WARNING"), "{msg}");
        let cap = &faces(&doc, last(&doc))[0];
        assert!(
            EvalFace::from(cap)
                .samples(4)
                .iter()
                .all(|p| EvalFace::from(cap).eval(*p).point.y.abs() < 1e-3)
        );
    }

    /// Number of lines and points drawn on top of the model.
    fn marks(app: &mut StudioApp) -> usize {
        let frame = app.build_viewport_frame(app.last_viewport_rect);
        frame
            .dyn_lines
            .iter()
            .map(|l| l.segments.len())
            .sum::<usize>()
            + frame
                .dyn_points
                .iter()
                .map(|p| p.points.len())
                .sum::<usize>()
    }

    #[test]
    fn every_measurement_reports_and_draws() {
        let mut app = StudioApp::new_headless();
        app.doc = empty();
        let floor = add(
            &mut app.doc,
            flat(DVec3::ZERO, v(4.0, 0.0, 0.0), v(0.0, 4.0, 0.0)),
        );
        let above = add(
            &mut app.doc,
            flat(v(0.0, 0.0, 0.25), v(4.0, 0.0, 0.0), v(0.0, 4.0, 0.0)),
        );
        let wall = add(
            &mut app.doc,
            flat(v(4.0, 0.0, 0.0), v(0.0, 4.0, 0.0), v(0.0, 0.0, 2.0)),
        );
        let arch = NurbsCurve::new(
            2,
            vec![0.0, 0.0, 0.0, 1.0, 1.0, 1.0],
            &[v(0.0, 0.0, 5.0), v(1.0, 0.0, 7.0), v(2.0, 0.0, 5.0)],
            &[1.0; 3],
        );
        let arch = add_curve(&mut app.doc, arch.unwrap());
        app.sync_doc_changed();
        app.open_tool(CreateTool::Evaluate);
        for (m, ids, says) in [
            (Measurement::Continuity, vec![floor, wall], "G0"),
            (Measurement::Deviation, vec![floor, above], "0.25"),
            (Measurement::Comb, vec![arch], "R min"),
            (Measurement::Radius, vec![arch, floor], "no bend"),
            (Measurement::Draft, vec![floor, wall], "good"),
            (Measurement::Highlight, vec![floor], "lines at"),
        ] {
            app.selected_ids = ids;
            app.eng.evaluate.result = None;
            let plain = marks(&mut app);
            app.run_evaluation(m);
            let e = app
                .eng
                .evaluate
                .current(app.doc_rev)
                .unwrap_or_else(|| panic!("{m:?}: {}", app.toast));
            assert!(
                e.rows.iter().any(|r| r.text.contains(says)),
                "{m:?}: {:?}",
                e.rows
            );
            assert!(marks(&mut app) > plain, "{m:?} draws nothing");
        }
        // Old marks go when the model changes.
        app.sync_doc_changed();
        assert!(app.eng.evaluate.current(app.doc_rev).is_none());
    }

    #[test]
    fn a_cylinder_gets_a_round_edge_and_stays_closed() {
        let mut doc = empty();
        doc.execute_command(r#"{"op":"create_cylinder","r":2,"h":3}"#)
            .unwrap();
        let id = last(&doc);
        let msg = command(
            &mut doc,
            "surface_fillet",
            &[id],
            r#","section":"circular","r_start":0.5"#,
        )
        .unwrap();
        assert!(
            !msg.contains("WARNING") && !msg.contains("not trimmed"),
            "{msg}"
        );
        let fillet = last(&doc);
        command(&mut doc, "join_bodies", &[id, fillet], "").unwrap();
        assert_eq!(faces(&doc, id).len(), 4);
        // Both ends are trimmed by circles, one of them by that of the fillet.
        let radii: Vec<f64> = faces(&doc, id)
            .iter()
            .filter(|f| !f.is_whole())
            .map(|f| {
                let p = f.outer_loop.points_uv[0];
                let p = f.surface.evaluate(p.x, p.y).point;
                p.x.hypot(p.y)
            })
            .collect();
        assert!(
            radii.iter().any(|r| (r - 1.5).abs() < 1e-3)
                && radii.iter().any(|r| (r - 2.0).abs() < 1e-3),
            "{radii:?}"
        );
    }
}
