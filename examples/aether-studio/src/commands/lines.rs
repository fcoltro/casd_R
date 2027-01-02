//! Curves taken from surfaces, dividing surfaces along them, and flat surfaces inside of curves.

use kernel_geom::{
    NurbsCurve, NurbsSurface, ParametricCurve, ParametricSurface, TrimLoop2D, TrimmedNurbsSurface,
    curve_on_surface, flat_face, join_nurbs_curves,
};
use kernel_math::{DVec2, DVec3, DVec4};
use kernel_ssi::{cuts_by_curve, cuts_by_face};

use crate::commands::reshape::with_trims_of;
use crate::curves::shape;
use crate::document::json::{json_bool, json_f64, json_str, json_usize, target_ids_from_json};
use crate::document::state::StudioDoc;
use crate::objects::kind::BodyKind;
use crate::surfaces::tools::off;
use crate::surfaces::trimming::way_onto;

/// The directions of the lines on a surface.
pub(crate) const LINES: &[&str] = &["u", "v", "both"];

/// A place on a surface, given as shares of its parameters.
fn place(s: &NurbsSurface, json: &str) -> DVec2 {
    let at = |key, (a, b): (f64, f64)| a + (b - a) * json_f64(json, key, 0.5).clamp(0.0, 1.0);
    DVec2::new(at("at_u", s.domain_u()), at("at_v", s.domain_v()))
}

/// The lines through a place that `way` asks for: first the one along U, then the one along V.
fn lines_through(s: &NurbsSurface, at: DVec2, way: &str) -> Vec<(bool, [DVec2; 2])> {
    let (u, v) = (s.domain_u(), s.domain_v());
    let along_u = (way != "v").then(|| (true, [DVec2::new(u.0, at.y), DVec2::new(u.1, at.y)]));
    let along_v = (way != "u").then(|| (false, [DVec2::new(at.x, v.0), DVec2::new(at.x, v.1)]));
    along_u.into_iter().chain(along_v).collect()
}

/// The same lines on a face for the view. `at` has shares of the parameters.
pub(crate) fn lines_in_view(
    face: &TrimmedNurbsSurface,
    at: [f64; 2],
    way: &str,
) -> Vec<[DVec3; 2]> {
    const N: usize = 48;
    let s = &face.surface;
    let (u, v) = (s.domain_u(), s.domain_v());
    let at = DVec2::new(u.0 + (u.1 - u.0) * at[0], v.0 + (v.1 - v.0) * at[1]);
    let lines = lines_through(s, at, way).into_iter();
    lines
        .flat_map(|(_, line)| face.parts_on(&line))
        .flat_map(|p| {
            let (a, b) = (p[0], p[p.len() - 1]);
            let on = |k: usize| {
                let uv = a + (b - a) * (k as f64 / N as f64);
                s.evaluate(uv.x, uv.y).point
            };
            (0..N).map(|k| [on(k), on(k + 1)]).collect::<Vec<_>>()
        })
        .collect()
}

/// The line on a face along U or V, without what the trims cut off. It is exact.
fn exact_line(
    face: &TrimmedNurbsSurface,
    along_u: bool,
    line: [DVec2; 2],
) -> Result<Vec<NurbsCurve>, String> {
    let s = &face.surface;
    let whole = if along_u {
        s.extract_iso_v(line[0].y)
    } else {
        s.extract_iso_u(line[0].x)
    }
    .map_err(|e| e.to_string())?;
    let size = s.bounding_box().diagonal_len();
    let parts = face.parts_on(&line).into_iter().map(|p| {
        let [a, b] = [p[0], p[p.len() - 1]].map(|p| if along_u { p.x } else { p.y });
        whole.sub_curve(a, b)
    });
    // On a pole a line is a point.
    Ok(parts
        .filter(|c| c.bounding_box().diagonal_len() > 1e-9 * size)
        .collect())
}

/// The curve with its end on its start, if they are as near as that.
fn closed_up(mut c: NurbsCurve, near: f64) -> NurbsCurve {
    let net = c.control_points_hom_mut();
    let (first, k) = (net[0], net.len() - 1);
    let last = net[k];
    let gap = (first.truncate() / first.w - last.truncate() / last.w).length();
    if k > 2 && gap < near {
        let p = first.truncate() * (last.w / first.w);
        net[k] = DVec4::new(p.x, p.y, p.z, last.w);
    }
    c
}

/// Curves that touch at their ends as one curve each. What cannot be joined stays as it is.
fn joined(curves: Vec<NurbsCurve>, near: f64) -> Vec<NurbsCurve> {
    let ends = |c: &NurbsCurve| {
        let (a, b) = c.domain();
        [a, b].map(|t| c.evaluate(t).point)
    };
    let mut groups: Vec<Vec<NurbsCurve>> = Vec::new();
    for c in curves {
        if shape::is_closed(&c) {
            groups.push(vec![c]);
            continue;
        }
        let mine = ends(&c);
        let touches = |g: &Vec<NurbsCurve>| {
            g.iter().any(|o| {
                let other = ends(o);
                !shape::is_closed(o)
                    && mine
                        .iter()
                        .any(|p| other.iter().any(|q| (*p - *q).length() < near))
            })
        };
        let (mut with, rest): (Vec<_>, Vec<_>) = groups.into_iter().partition(touches);
        with.push(vec![c]);
        groups = rest;
        groups.push(with.concat());
    }
    groups
        .into_iter()
        .flat_map(|g| match g.len() {
            1 => g,
            _ => match join_nurbs_curves(&g.iter().collect::<Vec<_>>(), near) {
                Ok(one) => vec![closed_up(one, near)],
                Err(_) => g,
            },
        })
        .collect()
}

/// A closed curve on a plane.
struct Ring {
    curve: NurbsCurve,
    origin: DVec3,
    axes: [DVec3; 3],
    line: TrimLoop2D,
}

impl Ring {
    fn new(curve: NurbsCurve) -> Result<Self, String> {
        let (origin, normal) = (curve.plane())
            .ok_or("The curves do not lie flat. Fill them with Energy Patch instead")?;
        // All rings on one plane get the same axes.
        let normal = [normal.z, normal.y, normal.x]
            .into_iter()
            .find(|c| c.abs() > 1e-6)
            .map_or(normal, |c| normal * c.signum());
        let side = if normal.z.abs() < 0.9 {
            DVec3::Z
        } else {
            DVec3::X
        };
        let x = side.cross(normal).normalize();
        let axes = [x, normal.cross(x), normal];
        let flat = (curve.outline().into_iter())
            .map(|p| DVec2::new(p.dot(axes[0]), p.dot(axes[1])))
            .collect();
        Ok(Self {
            line: TrimLoop2D::new(flat, true).map_err(|e| e.to_string())?,
            curve,
            origin,
            axes,
        })
    }

    fn is_around(&self, other: &Self) -> bool {
        let size = self.curve.bounding_box().diagonal_len();
        self.axes[2].cross(other.axes[2]).length() < 1e-5
            && (other.origin - self.origin).dot(self.axes[2]).abs() < 1e-5 * size
            && self.line.signed_area().abs() > other.line.signed_area().abs()
            && self.line.contains_point(other.line.points_uv[0])
    }
}

/// The flat faces inside of closed curves. Those that lie in another one are holes in it, and the
/// ones in a hole are faces again.
fn flat_faces(curves: Vec<NurbsCurve>) -> Result<Vec<TrimmedNurbsSurface>, String> {
    if curves.iter().any(|c| !shape::is_closed(c)) {
        return Err("The curves do not close. Each end has to touch the next curve".into());
    }
    let rings = (curves.into_iter().map(Ring::new)).collect::<Result<Vec<_>, _>>()?;
    let depth: Vec<usize> = rings
        .iter()
        .map(|r| rings.iter().filter(|o| o.is_around(r)).count())
        .collect();
    let outer = (0..rings.len()).filter(|k| depth[*k].is_multiple_of(2));
    outer
        .map(|k| {
            let holes: Vec<&NurbsCurve> = (0..rings.len())
                .filter(|h| depth[*h] == depth[k] + 1 && rings[k].is_around(&rings[*h]))
                .map(|h| &rings[h].curve)
                .collect();
            flat_face(&rings[k].curve, &holes, rings[k].axes[2])
                .map_err(|e| format!("No flat surface: {e}"))
        })
        .collect()
}

impl StudioDoc {
    pub(crate) fn run_flat_surface(&mut self, json: &str) -> Result<String, String> {
        let curves: Vec<NurbsCurve> = self.curves_of(json).into_iter().map(|c| c.1).collect();
        if curves.is_empty() {
            return Err("Select closed curves that lie flat".into());
        }
        let size = (curves.iter())
            .map(|c| c.bounding_box().diagonal_len())
            .fold(0.0, f64::max);
        let faces = flat_faces(joined(curves, 1e-3 * size))?;
        let (n, holes) = (
            faces.len(),
            faces.iter().map(|f| f.inner_loops.len()).sum::<usize>(),
        );
        self.push_undo();
        let id = self.add_body("Flat Surface", BodyKind::Surfaces { faces });
        let many = |n: usize, one: &str| format!("{n} {one}{}", if n == 1 { "" } else { "s" });
        Ok(match (n, holes) {
            (1, 0) => format!("Created #{id}"),
            (1, h) => format!("Created #{id} with {}", many(h, "hole")),
            (n, 0) => format!("Created #{id} of {n} pieces"),
            (n, h) => format!("Created #{id} of {n} pieces with {}", many(h, "hole")),
        })
    }

    /// The curves that [`Self::run_surface_curves`] makes, how far they are off, and their name.
    fn curves_from(&self, json: &str) -> Result<(Vec<NurbsCurve>, f64, &'static str), String> {
        let bodies: Vec<_> = (target_ids_from_json(json).iter())
            .filter_map(|id| self.body(*id))
            .collect();
        let curves = self.curves_of(json);
        let surfaces: Vec<Vec<TrimmedNurbsSurface>> = (bodies.iter())
            .map(|b| b.kind.faces())
            .filter(|f| !f.is_empty())
            .collect();
        let size = (surfaces.iter().flatten())
            .map(|f| f.surface.bounding_box().diagonal_len())
            .fold(0.0, f64::max);
        let tolerance = json_f64(json, "tolerance", 0.001).max(1e-7 * size);
        let mut worst: f64 = 0.0;
        let mut found = Vec::new();
        let mut take = |face: &TrimmedNurbsSurface, lines: Vec<Vec<DVec2>>| -> Result<(), String> {
            for line in lines.iter().flat_map(|l| face.parts_on(l)) {
                // What only touches an edge has no length.
                if let Ok((curve, far)) = curve_on_surface(&face.surface, &line, tolerance) {
                    worst = worst.max(far);
                    found.push(curve);
                }
            }
            Ok(())
        };
        let name = match surfaces.as_slice() {
            [] => return Err("Click a surface".into()),
            all if !curves.is_empty() => {
                let along = json_str(json, "along", "auto");
                for face in all.iter().flatten() {
                    for (_, c) in &curves {
                        let way = way_onto(c, &face.surface, &along);
                        let lines = cuts_by_curve(&face.surface, c, way);
                        take(face, lines.map_err(|e| e.to_string())?)?;
                    }
                }
                "Projected Curve"
            }
            [faces] => {
                let at = json_usize(json, "face", 1).max(1);
                let face = (faces.get(at - 1)).ok_or(format!("There is no surface {at}"))?;
                let way = json_str(json, "way", "both");
                let uv = place(&face.surface, json);
                for (along_u, line) in lines_through(&face.surface, uv, &way) {
                    found.extend(exact_line(face, along_u, line)?);
                }
                return Ok((found, 0.0, "Surface Line"));
            }
            [first, rest @ ..] => {
                for face in first {
                    for other in rest.iter().flatten() {
                        take(face, cuts_by_face(&face.surface, other))?;
                    }
                }
                "Intersection"
            }
        };
        let near = (20.0 * tolerance).min(1e-3 * size);
        Ok((joined(found, near), worst, name))
    }

    pub(crate) fn run_surface_curves(&mut self, json: &str) -> Result<String, String> {
        let (curves, worst, name) = self.curves_from(json)?;
        if curves.is_empty() {
            return Err(match name {
                "Intersection" => "These surfaces do not cross",
                "Projected Curve" => "The curve misses the surface",
                _ => "The trims leave nothing of this line",
            }
            .into());
        }
        let n = curves.len();
        let points: Vec<String> = (curves.iter())
            .map(|c| c.control_points_hom().len().to_string())
            .collect();
        self.push_undo();
        for curve in curves {
            let closed = shape::is_closed(&curve);
            self.add_body(name, BodyKind::Curve3D { curve, closed });
        }
        let what = if n == 1 { "curve" } else { "curves" };
        let mut text = format!("{name}: {n} {what} with {} points", points.join(" + "));
        if worst > 0.0 {
            text += &format!(" · off by at most {}", off(worst));
        }
        Ok(text)
    }

    pub(crate) fn run_divide_surface(&mut self, json: &str) -> Result<String, String> {
        let (idx, mut faces) = self.faces_to_change(json)?;
        let at = json_usize(json, "face", 1).max(1);
        let face = (faces.get(at - 1).cloned()).ok_or(format!("There is no surface {at}"))?;
        let uv = place(&face.surface, json);
        let way = json_str(json, "way", "u");
        let name = self.bodies[idx].name.clone();
        if json_str(json, "do", "split") == "points" {
            let mut s = face.surface.clone();
            for (along_u, line) in lines_through(&face.surface, uv, &way) {
                s = if along_u {
                    s.insert_knot_v(line[0].y)
                } else {
                    s.insert_knot_u(line[0].x)
                }
                .map_err(|_| "There is no room for more points at this place")?;
            }
            let (nu, nv) = (s.nu(), s.nv());
            if (nu, nv) == (face.surface.nu(), face.surface.nv()) {
                return Err("There is no room for more points at this place".into());
            }
            faces[at - 1] = with_trims_of(&face, s)?;
            self.push_undo();
            self.set_faces(idx, faces);
            return Ok(format!("{name} has {nu} × {nv} points now"));
        }
        let lines = lines_through(&face.surface, uv, &way);
        let pieces = if face.is_whole() {
            // Real pieces instead of trims, so that they keep clean edges and points.
            let failed = |_| "Choose a place further from the edge".to_owned();
            let mut pieces = vec![face.surface.clone()];
            for (along_u, line) in &lines {
                let mut next = Vec::new();
                for s in &pieces {
                    let (a, b) = if *along_u {
                        s.split_v(line[0].y)
                    } else {
                        s.split_u(line[0].x)
                    }
                    .map_err(failed)?;
                    next.extend([a, b]);
                }
                pieces = next;
            }
            pieces
                .into_iter()
                .map(TrimmedNurbsSurface::untrimmed)
                .collect()
        } else {
            let cuts: Vec<Vec<DVec2>> = lines.iter().map(|l| l.1.to_vec()).collect();
            let cut = face.divide(&cuts);
            let mut pieces = Vec::new();
            for k in 0..cut.len() {
                let found = cut.faces(|piece| piece == k);
                pieces.extend(found.map_err(|e| format!("Split failed: {e}"))?);
            }
            pieces
        };
        if pieces.len() < 2 {
            return Err("The line does not cross the surface here".into());
        }
        let n = pieces.len();
        self.push_undo();
        // Joined surfaces stay joined.
        if faces.len() == 1 && json_bool(json, "apart", true) {
            let mut pieces = pieces.into_iter();
            faces.splice(at - 1..at, pieces.next());
            self.set_faces(idx, faces);
            let (color, material) = (self.bodies[idx].color, self.bodies[idx].material);
            for f in pieces {
                let new = self.add_body(&name, BodyKind::Surfaces { faces: vec![f] });
                if let Some(b) = self.bodies.iter_mut().find(|b| b.id == new) {
                    (b.color, b.material) = (color, material);
                }
            }
        } else {
            faces.splice(at - 1..at, pieces);
            self.set_faces(idx, faces);
        }
        Ok(format!("Split {name} into {n} pieces"))
    }

    pub(crate) fn run_untrim(&mut self, json: &str) -> Result<String, String> {
        let mut whole = Vec::new();
        for id in target_ids_from_json(json) {
            let idx = self.find_idx(id)?;
            let faces = self.bodies[idx].kind.faces();
            if faces.iter().any(|f| !f.is_whole()) {
                let faces = (faces.into_iter())
                    .map(|f| TrimmedNurbsSurface::untrimmed(f.surface))
                    .collect();
                whole.push((idx, faces));
            }
        }
        if whole.is_empty() {
            return Err("No trimmed surface is selected".into());
        }
        let names: Vec<_> = (whole.iter())
            .map(|(i, _)| self.bodies[*i].name.clone())
            .collect();
        self.push_undo();
        for (idx, faces) in whole {
            self.set_faces(idx, faces);
        }
        Ok(format!("Took the trims off {}", names.join(", ")))
    }

    pub(crate) fn run_flip_surface(&mut self, json: &str) -> Result<String, String> {
        let mut turned = Vec::new();
        for id in target_ids_from_json(json) {
            let idx = self.find_idx(id)?;
            let faces = self.bodies[idx].kind.faces();
            if !faces.is_empty() {
                let faces = faces.iter().map(TrimmedNurbsSurface::reversed).collect();
                turned.push((idx, faces));
            }
        }
        if turned.is_empty() {
            return Err("Select a surface to turn over".into());
        }
        let n = turned.len();
        self.push_undo();
        for (idx, faces) in turned {
            self.set_faces(idx, faces);
        }
        Ok(format!(
            "Front and back of {n} surface{} changed places",
            if n == 1 { "" } else { "s" }
        ))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn with(commands: &[&str]) -> StudioDoc {
        let mut doc = StudioDoc::new();
        doc.load_preset("empty").unwrap();
        for c in commands {
            run(&mut doc, c);
        }
        doc
    }

    fn run(doc: &mut StudioDoc, json: &str) -> String {
        doc.execute_command(json)
            .unwrap_or_else(|e| panic!("{json}: {e}"))
    }

    fn area(doc: &StudioDoc, id: u64) -> f64 {
        let c = &doc.body(id).unwrap().cache;
        (c.triangles.iter())
            .map(|t| t.map(|i| c.positions[i as usize]))
            .map(|[a, b, c]| 0.5 * (b - a).cross(c - a).length())
            .sum()
    }

    fn last(doc: &StudioDoc) -> u64 {
        doc.bodies.last().unwrap().id
    }

    fn curves(doc: &StudioDoc, name: &str) -> Vec<NurbsCurve> {
        (doc.bodies.iter())
            .filter(|b| b.name.starts_with(name))
            .filter_map(|b| match &b.kind {
                BodyKind::Curve3D { curve, .. } => Some(curve.clone()),
                _ => None,
            })
            .collect()
    }

    const PI: f64 = std::f64::consts::PI;

    #[test]
    fn rings_in_rings_are_holes_and_islands() {
        let mut doc = with(&[
            r#"{"op":"create_curve","kind":"rect","w":10,"h":10,"oz":2}"#,
            r#"{"op":"create_curve","kind":"circle","r":3,"oz":2}"#,
            r#"{"op":"create_curve","kind":"circle","r":1,"oz":2}"#,
        ]);
        let ids: Vec<u64> = doc.bodies.iter().map(|b| b.id).collect();
        let said = run(
            &mut doc,
            &format!(r#"{{"op":"flat_surface","ids":{ids:?}}}"#),
        );
        assert!(said.contains("2 pieces with 1 hole"), "{said}");
        let id = last(&doc);
        assert!((area(&doc, id) - (100.0 - 9.0 * PI + PI)).abs() < 0.05);
        // The curves went into it.
        assert!(ids.iter().all(|c| doc.body(*c).unwrap().is_inside(id)));
    }

    #[test]
    fn lines_that_touch_close_a_surface_and_open_ones_do_not() {
        let line = |a: [f64; 3], b: [f64; 3]| {
            format!(
                r#"{{"op":"create_curve","kind":"line","points3":{:?}}}"#,
                [a, b].concat()
            )
        };
        let corners = [
            [0.0, 0.0, 0.0],
            [4.0, 0.0, 0.0],
            [4.0, 0.0, 3.0],
            [0.0, 0.0, 3.0],
        ];
        let mut doc = with(&[]);
        for k in [0, 2, 1, 3] {
            run(&mut doc, &line(corners[k], corners[(k + 1) % 4]));
        }
        let ids: Vec<u64> = doc.bodies.iter().map(|b| b.id).collect();
        let json = |ids: &[u64]| format!(r#"{{"op":"flat_surface","ids":{ids:?}}}"#);
        let open = doc.execute_command(&json(&ids[..3])).unwrap_err();
        assert!(open.contains("do not close"), "{open}");
        run(&mut doc, &json(&ids));
        assert!((area(&doc, last(&doc)) - 12.0).abs() < 1e-9);
    }

    #[test]
    fn surfaces_cross_in_a_curve_that_can_follow_them() {
        let mut doc = with(&[
            r#"{"op":"create_sphere","r":2,"x":0,"y":0,"z":0}"#,
            r#"{"op":"create_curve","kind":"rect","w":10,"h":10,"oz":1}"#,
        ]);
        let (ball, rect) = (doc.bodies[0].id, doc.bodies[1].id);
        run(
            &mut doc,
            &format!(r#"{{"op":"flat_surface","ids":[{rect}]}}"#),
        );
        let sheet = last(&doc);
        run(
            &mut doc,
            &format!(r#"{{"op":"surface_curves","ids":[{ball},{sheet}],"live":true}}"#),
        );
        let radius = |doc: &StudioDoc| {
            let all = curves(doc, "Intersection");
            assert_eq!(all.len(), 1, "one circle");
            assert!(shape::is_closed(&all[0]));
            let (a, b) = all[0].domain();
            (0..40)
                .map(|k| all[0].evaluate(a + (b - a) * f64::from(k) / 40.0).point)
                .map(|p| p.x.hypot(p.y))
                .fold((f64::MAX, 0.0_f64), |m, r| (m.0.min(r), m.1.max(r)))
        };
        // The ball sits on the floor.
        let wanted = |height: f64| (4.0 - (height - 2.0_f64).powi(2)).sqrt();
        let centre = doc.body(ball).unwrap();
        let low = centre.cache.aabb_min.z;
        let (min, max) = radius(&doc);
        let now = wanted(1.0 - low);
        assert!(
            (min - now).abs() < 3e-3 && (max - now).abs() < 3e-3,
            "{min} {max} {now}"
        );
        let lift = format!(r#"{{"op":"translate","ids":[{sheet}],"dx":0,"dy":0,"dz":0.5}}"#);
        doc.run(&lift, &Default::default()).unwrap();
        let (min, max) = radius(&doc);
        let now = wanted(1.5 - low);
        assert!(
            (min - now).abs() < 3e-3 && (max - now).abs() < 3e-3,
            "{min} {max} {now}"
        );
    }

    #[test]
    fn lines_on_a_surface_are_exact_and_stop_at_trims() {
        let mut doc = with(&[
            r#"{"op":"create_curve","kind":"rect","w":8,"h":8}"#,
            r#"{"op":"create_curve","kind":"circle","r":2}"#,
        ]);
        let ids: Vec<u64> = doc.bodies.iter().map(|b| b.id).collect();
        run(
            &mut doc,
            &format!(r#"{{"op":"flat_surface","ids":{ids:?}}}"#),
        );
        let id = last(&doc);
        run(
            &mut doc,
            &format!(
                r#"{{"op":"surface_curves","ids":[{id}],"way":"both","at_u":0.5,"at_v":0.5}}"#
            ),
        );
        let all = curves(&doc, "Surface Line");
        assert_eq!(all.len(), 4, "the hole is in the middle of both");
        for c in all {
            let [a, b] = [c.domain().0, c.domain().1].map(|t| c.evaluate(t).point);
            assert!(((a - b).length() - 2.0).abs() < 1e-3);
        }
    }

    #[test]
    fn a_curve_is_projected_with_its_corners() {
        let mut doc = with(&[
            r#"{"op":"create_sphere","r":3}"#,
            r#"{"op":"create_curve","kind":"rect","w":2,"h":2,"oz":9}"#,
        ]);
        let (ball, rect) = (doc.bodies[0].id, doc.bodies[1].id);
        run(
            &mut doc,
            &format!(r#"{{"op":"surface_curves","ids":[{ball},{rect}],"along":"z"}}"#),
        );
        // On both sides of the ball.
        let all = curves(&doc, "Projected Curve");
        assert_eq!(all.len(), 2);
        for c in &all {
            assert!(shape::is_closed(c));
            let b = c.bounding_box();
            assert!((b.max().x - 1.0).abs() < 2e-3 && (b.min().y + 1.0).abs() < 2e-3);
        }
        assert!(doc.body(rect).unwrap().inside.is_none(), "the curve stays");
    }

    #[test]
    fn a_surface_is_split_or_gets_points_without_changing_its_shape() {
        let mut doc = StudioDoc::new();
        doc.load_preset("surface_tools").unwrap();
        let id = (doc.bodies.iter().find(|b| b.name == "Panel B").unwrap()).id;
        let before = doc.body(id).unwrap().kind.faces()[0].surface.clone();
        let whole = area(&doc, id);
        run(
            &mut doc,
            &format!(
                r#"{{"op":"divide_surface","id":{id},"do":"points","way":"both","at_u":0.3,"at_v":0.6}}"#
            ),
        );
        let s = doc.body(id).unwrap().kind.faces()[0].surface.clone();
        assert_eq!((s.nu(), s.nv()), (before.nu() + 1, before.nv() + 1));
        for k in 0..25 {
            let (u, v) = (f64::from(k / 5) / 4.0, f64::from(k % 5) / 4.0);
            assert!((s.evaluate(u, v).point - before.evaluate(u, v).point).length() < 1e-12);
        }
        let n = doc.bodies.len();
        run(
            &mut doc,
            &format!(r#"{{"op":"divide_surface","id":{id},"way":"both","at_u":0.3,"at_v":0.6}}"#),
        );
        assert_eq!(doc.bodies.len(), n + 3);
        let parts = doc.bodies[n..].iter().map(|b| b.id).chain([id]);
        let sum: f64 = parts.map(|i| area(&doc, i)).sum();
        assert!((sum - whole).abs() < 1e-2 * whole);
        assert!(doc.bodies[n..].iter().all(|b| b.kind.faces()[0].is_whole()));
    }

    #[test]
    fn trims_come_off_and_front_and_back_change_places() {
        let mut doc = with(&[r#"{"op":"create_curve","kind":"circle","r":2}"#]);
        let circle = last(&doc);
        run(
            &mut doc,
            &format!(r#"{{"op":"flat_surface","ids":[{circle}]}}"#),
        );
        let id = last(&doc);
        assert!((area(&doc, id) - 4.0 * PI).abs() < 0.03);
        let up = |doc: &StudioDoc| {
            let s = doc.body(id).unwrap().kind.faces()[0].surface.clone();
            s.evaluate(0.5, 0.5).normal().unwrap().z
        };
        assert!(up(&doc) > 0.99);
        run(
            &mut doc,
            &format!(r#"{{"op":"flip_surface","ids":[{id}]}}"#),
        );
        assert!(up(&doc) < -0.99);
        assert!((area(&doc, id) - 4.0 * PI).abs() < 0.03, "the trim stays");
        run(&mut doc, &format!(r#"{{"op":"untrim","id":{id}}}"#));
        assert!(area(&doc, id) > 15.9);
        assert!(
            doc.execute_command(&format!(r#"{{"op":"untrim","id":{id}}}"#))
                .is_err()
        );
    }
}
