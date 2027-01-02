//! Fillets, blends between edges, tubes along them, and corners between fillets.

use kernel_class_a::Continuity;
use kernel_fillet::{
    BlendSide, BlendTolerances, CornerBlendOptions, CornerFillet, FilletError, FilletSection,
    FreeformBlendOptions, SizeLaw, SurfaceFilletOptions, corner_blend, freeform_blend,
    surface_fillet, tubular_offset,
};
use kernel_geom::{
    EdgeSide, NurbsSurface, ParametricCurve, ParametricSurface, TrimmedNurbsSurface,
};
use kernel_math::DVec3;
use kernel_variational::FillBoundary;

use crate::document::json::{json_bool, json_f64, json_str, json_u64_array, json_usize};
use crate::document::state::StudioDoc;
use crate::objects::kind::BodyKind;
use crate::surfaces::edges::{
    FaceAt, Picked, edge_gap, edge_point, edges, faces_of, parse_edge, replace_faces, trim_to_rails,
};
use crate::surfaces::energy::{EdgePick, any_boundary_at};
use crate::surfaces::tools::{parse_continuity, positive, verdict};

/// The surfaces a fillet was asked for: pairs of an object and the place of a face in it.
pub(crate) fn faces_between(json: &str) -> Vec<(u64, usize)> {
    let list = json_u64_array(json, "between");
    let (pairs, _) = list.as_chunks::<2>();
    pairs.iter().map(|f| (f[0], f[1] as usize)).collect()
}

pub(crate) fn run_surface_fillet(
    doc: &mut StudioDoc,
    picks: &[Picked],
    json: &str,
) -> Result<String, String> {
    let faces = faces_of(picks);
    if faces.len() < 2 {
        return Err("Click the two surfaces to fillet".into());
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
    let size = (faces
        .iter()
        .map(|f| f.1.surface.bounding_box().diagonal_len()))
    .fold(0.0, f64::max);
    options.tolerances.position = options.tolerances.position.max(5e-6 * size);
    const SIDES: [(bool, bool); 4] = [(false, false), (true, false), (false, true), (true, true)];
    let sides = match json_usize(json, "side", 0) {
        0 => &SIDES[..],
        k @ 1..=4 => &SIDES[k - 1..k],
        k => return Err(format!("Fillet side {k} does not exist")),
    };
    // Without picked surfaces, two bodies are filleted with each other, and a single one between
    // its own faces.
    let pairs: Vec<(usize, usize)> = match faces_between(json).as_slice() {
        [] => (0..faces.len())
            .flat_map(|i| (i + 1..faces.len()).map(move |j| (i, j)))
            .filter(|&(i, j)| picks.len() == 1 || faces[i].0.0 != faces[j].0.0)
            .take(24)
            .collect(),
        [a, b] if a != b => {
            let place = |f: &(u64, usize)| {
                let at = faces.iter().position(|x| x.0 == *f);
                at.ok_or("One of the picked surfaces is not there any more")
            };
            vec![(place(a)?, place(b)?)]
        }
        _ => return Err("Click the second surface".into()),
    };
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

/// The two edges or curves of a blend: those that were clicked, or else the nearest ones.
fn blend_sides(
    doc: &StudioDoc,
    picks: &[Picked],
    json: &str,
) -> Result<[(FillBoundary, String); 2], String> {
    let clicked = EdgePick::read(json);
    if !clicked.is_empty() {
        let mut sides = Vec::new();
        for edge in &clicked {
            let name = &doc.bodies[doc.find_idx(edge.body)?].name;
            sides.push((any_boundary_at(doc, edge, 1e-4)?, name.clone()));
        }
        let curves = picks
            .iter()
            .filter_map(|p| Some((p.curve.clone()?, p.name.clone())));
        sides.extend(curves.map(|(c, name)| (FillBoundary::Curve(c), name)));
        return sides
            .try_into()
            .map_err(|_| "Click two edges, or an edge and a curve".into());
    }
    struct Candidate {
        body: usize,
        boundary: FillBoundary,
        points: Vec<DVec3>,
        label: String,
    }
    if picks.is_empty() || (picks.len() == 1 && picks[0].faces.len() < 2) {
        return Err("Click two edges, or an edge and a curve".into());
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
    Ok([a, b].map(|c| (c.boundary.clone(), c.label.clone())))
}

pub(crate) fn run_freeform_blend(
    doc: &mut StudioDoc,
    picks: &[Picked],
    json: &str,
) -> Result<String, String> {
    let [a, b] = blend_sides(doc, picks, json)?;
    let (shape, crown) = (positive(json, "shape", 1.0)?, json_f64(json, "crown", 0.0));
    let side = |(boundary, _): &(FillBoundary, String), key: &str| -> Result<BlendSide, String> {
        let continuity = match boundary {
            FillBoundary::Curve(_) => Continuity::G0,
            _ => parse_continuity(json, key)?,
        };
        let mut s = BlendSide::new(boundary.clone(), continuity);
        (s.tangent_scale, s.crown) = (shape, crown);
        Ok(s)
    };
    let (sa, sb) = (side(&a, "cont_a")?, side(&b, "cont_b")?);
    let options = FreeformBlendOptions {
        flip_direction: json_bool(json, "flip", false),
        ..Default::default()
    };
    let r =
        freeform_blend(&sa, &sb, &options).map_err(|e| format!("Freeform Blend failed: {e}"))?;
    let text = format!(
        "{} {:?} ↔ {} {:?}{}",
        a.1,
        sa.continuity,
        b.1,
        sb.continuity,
        verdict(r.converged)
    );
    doc.push_undo();
    let id = doc.add_body("Freeform Blend", BodyKind::surface(r.surface));
    Ok(format!("Freeform Blend #{id} ({text})"))
}

pub(crate) fn run_tube_offset(
    doc: &mut StudioDoc,
    picks: &[Picked],
    json: &str,
) -> Result<String, String> {
    let radius = positive(json, "radius", 0.3)?;
    let hint = "Click one surface and a curve that lies on it";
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
        "Tube with radius {radius:.3} and {} edge curve(s){note}",
        rails.len()
    ))
}

/// Fillets in their order around a corner, and the surface after each of them.
type Corner<'a> = (Vec<(FaceAt, &'a TrimmedNurbsSurface)>, Vec<NurbsSurface>);

/// Of these faces the fillets that go around one corner, in their order, and the surface between
/// each of them and the next, wherever in the document it is. `None` if they do not.
fn around_corner<'a>(
    doc: &StudioDoc,
    faces: &[(FaceAt, &'a TrimmedNurbsSurface)],
) -> Option<Corner<'a>> {
    let all: Vec<(FaceAt, TrimmedNurbsSurface)> = (doc.bodies.iter())
        .filter(|b| b.visible)
        .flat_map(|b| {
            let faces = b.kind.faces().into_iter().enumerate();
            faces.map(|(k, f)| ((b.id, k), f)).collect::<Vec<_>>()
        })
        .collect();
    // The surface that runs on smoothly from a long side of a fillet.
    let beside = |(at, f): &(FaceAt, &TrimmedNurbsSurface), side: EdgeSide| -> Option<usize> {
        let size = f.surface.bounding_box().diagonal_len();
        let (p, normals): (Vec<DVec3>, Vec<Option<DVec3>>) = [0.3, 0.5, 0.7]
            .map(|t| {
                let p = edge_point(&f.surface, side, t);
                let (u, v, ..) = f.surface.closest_point(p);
                (p, f.surface.evaluate(u, v).normal())
            })
            .into_iter()
            .unzip();
        let fits = |g: &TrimmedNurbsSurface| {
            let b = g.surface.bounding_box();
            let near = 1e-3 * size;
            let out = (b.min() - p[1]).max(p[1] - b.max());
            out.x.max(out.y).max(out.z) < near
                && p.iter().zip(&normals).all(|(p, n)| {
                    let (u, v, _, d) = g.surface.closest_point(*p);
                    let other = g.surface.evaluate(u, v).normal();
                    d < near && (n.zip(other)).is_some_and(|(n, m)| n.dot(m).abs() > 1.0 - 1e-3)
                })
        };
        all.iter().position(|(other, g)| other != at && fits(g))
    };
    let fillets: Vec<(usize, [usize; 2])> = (faces.iter().enumerate())
        .filter_map(|(k, f)| {
            let sides = [beside(f, EdgeSide::U0)?, beside(f, EdgeSide::U1)?];
            (sides[0] != sides[1]).then_some((k, sides))
        })
        .collect();
    let (first, rest) = fillets.split_first()?;
    let (mut left, mut order, mut between) = (rest.to_vec(), vec![first.0], vec![first.1[1]]);
    while !left.is_empty() {
        let now = *between.last()?;
        let (k, sides) = left.remove(left.iter().position(|f| f.1.contains(&now))?);
        order.push(k);
        between.push(if sides[0] == now { sides[1] } else { sides[0] });
    }
    let goes_around = order.len() >= 3 && between.last() == Some(&first.1[0]);
    goes_around.then(|| {
        let surfaces = between.iter().map(|k| all[*k].1.surface.clone());
        (
            order.iter().map(|k| faces[*k]).collect(),
            surfaces.collect(),
        )
    })
}

/// The fillets in the order in which they were picked, with the surfaces after them.
fn as_picked<'a>(faces: &[(FaceAt, &'a TrimmedNurbsSurface)]) -> Result<Corner<'a>, String> {
    let n = faces.len() / 2;
    if n < 3 || faces.len() != 2 * n {
        return Err(if faces.len() < 3 {
            "Click the three or more fillets that meet at the corner".into()
        } else {
            "These fillets do not go around one corner. Each has to run into the same surface as \
             the next"
                .into()
        });
    }
    let (fillets, between) = faces.split_at(n);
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
    Ok((fillets.to_vec(), ordered))
}

pub(crate) fn run_corner_blend(
    doc: &mut StudioDoc,
    picks: &[Picked],
    json: &str,
) -> Result<String, String> {
    let faces = faces_of(picks);
    let (fillets, ordered) = match around_corner(doc, &faces) {
        Some(found) => found,
        None => as_picked(&faces)?,
    };
    let n = fillets.len();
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
