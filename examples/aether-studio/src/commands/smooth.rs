//! Smoothing surfaces and curves: short waves go, or they bend as little as their held edges
//! allow.

use kernel_class_a::{
    NurbsCurveFairingOptions, NurbsEdgeLock, NurbsFairingOptions, calm_curve, calm_surface,
    curve_waves, fair_nurbs_curve, fair_nurbs_surface, surface_waves,
};
use kernel_geom::{NurbsCurve, NurbsSurface};
use kernel_math::{DVec3, DVec4};

use crate::commands::reshape::with_trims_of;
use crate::document::json::{json_bool, json_f64, json_str, json_usize, target_ids_from_json};
use crate::document::state::StudioDoc;
use crate::objects::display::build_display_cache;
use crate::objects::kind::BodyKind;

/// What stays at the edges.
pub(crate) const HOLDS: &[&str] = &["Free", "G0", "G1", "G2", "G3"];

const LOCKS: [NurbsEdgeLock; 5] = [
    NurbsEdgeLock::Free,
    NurbsEdgeLock::G0,
    NurbsEdgeLock::G1,
    NurbsEdgeLock::G2,
    NurbsEdgeLock::G3,
];

const NOTHING_FREE: &str =
    "All control points are held. Hold less at the edges, or switch on Add points";

fn hold(json: &str, key: &str) -> NurbsEdgeLock {
    let name = json_str(json, key, "G1");
    LOCKS[HOLDS.iter().position(|h| *h == name).unwrap_or(2)]
}

/// What came of it, for the message.
#[derive(Default)]
struct Outcome {
    before: f64,
    after: f64,
    moved: f64,
}

impl Outcome {
    /// Takes over a part of a full smoothing that moves points by up to `moved`, and says which.
    /// The energy is a square of the way left to go.
    fn part(&mut self, (before, after): (f64, f64), moved: f64, amount: f64, most: f64) -> f64 {
        let part = if most > 0.0 && moved * amount > most {
            most / moved
        } else {
            amount
        };
        self.before += before;
        self.after += after + (before - after) * (1.0 - part).powi(2);
        self.moved = self.moved.max(moved * part);
        part
    }
}

/// Whether only the short waves go, and the large shape stays.
fn only_waves(json: &str) -> bool {
    json_str(json, "what", "bends") == "waves"
}

/// Control points between two sets with the same weights, and these weights.
fn between(a: &[DVec4], b: &[DVec4], part: f64) -> (Vec<DVec3>, Vec<f64>) {
    let at = |h: &DVec4| DVec3::new(h.x, h.y, h.z) / h.w;
    (a.iter().zip(b))
        .map(|(a, b)| (at(a) + (at(b) - at(a)) * part, a.w))
        .unzip()
}

fn smooth_surface(
    s: &NurbsSurface,
    json: &str,
    (amount, most): (f64, f64),
    out: &mut Outcome,
) -> Result<NurbsSurface, String> {
    let (hold_u, hold_v) = (hold(json, "hold_u"), hold(json, "hold_v"));
    let mut s = s.clone();
    if json_bool(json, "add_points", false) {
        let failed = |e: kernel_geom::GeomError| e.to_string();
        while s.nu() < 2 * hold_u.locked_rows() + 2 {
            s = s.elevate_u().map_err(failed)?;
        }
        while s.nv() < 2 * hold_v.locked_rows() + 2 {
            s = s.elevate_v().map_err(failed)?;
        }
    }
    if only_waves(json) {
        let held = [hold_u, hold_u, hold_v, hold_v];
        let calm = calm_surface(&s, held, amount)
            .map_err(|e| format!("This surface cannot be smoothed: {e}"))?;
        let part = out.part((0.0, 0.0), calm.moved, 1.0, most);
        let (from, to) = (s.control_points_hom(), calm.shape.control_points_hom());
        let new = with_points(&s, between(from, to, part))?;
        out.before += surface_waves(&s);
        out.after += surface_waves(&new);
        return Ok(new);
    }
    let r = fair_nurbs_surface(
        &s,
        &NurbsFairingOptions {
            lock_u0: hold_u,
            lock_u1: hold_u,
            lock_v0: hold_v,
            lock_v1: hold_v,
            ..Default::default()
        },
    )
    .map_err(|e| format!("This surface cannot be smoothed: {e}"))?;
    let energy = (r.energy_before, r.energy_after);
    let part = out.part(energy, r.max_cv_displacement, amount, most);
    let (from, to) = (s.control_points_hom(), r.surface.control_points_hom());
    with_points(&s, between(from, to, part))
}

/// The same surface with other control points and weights.
fn with_points(
    s: &NurbsSurface,
    (points, weights): (Vec<DVec3>, Vec<f64>),
) -> Result<NurbsSurface, String> {
    NurbsSurface::new(
        s.deg_u(),
        s.deg_v(),
        s.knots_u().to_vec(),
        s.knots_v().to_vec(),
        s.nu(),
        s.nv(),
        &points,
        &weights,
    )
    .map_err(|e| e.to_string())
}

fn smooth_curve(
    c: &NurbsCurve,
    closed: bool,
    json: &str,
    (amount, most): (f64, f64),
    out: &mut Outcome,
) -> Result<NurbsCurve, String> {
    // A closed one would get a corner where it meets itself.
    let hold = hold(json, "hold_u").max(if closed {
        NurbsEdgeLock::G1
    } else {
        NurbsEdgeLock::Free
    });
    let mut c = c.clone();
    if json_bool(json, "add_points", false) {
        while c.control_points_hom().len() < 2 * hold.locked_rows() + 2 {
            c = c.elevate_degree().map_err(|e| e.to_string())?;
        }
    }
    if only_waves(json) {
        let calm = calm_curve(&c, [hold; 2], amount)
            .map_err(|e| format!("This curve cannot be smoothed: {e}"))?;
        let part = out.part((0.0, 0.0), calm.moved, 1.0, most);
        let (from, to) = (c.control_points_hom(), calm.shape.control_points_hom());
        let (points, weights) = between(from, to, part);
        let new = NurbsCurve::new(c.degree(), c.knots().to_vec(), &points, &weights)
            .map_err(|e| e.to_string())?;
        out.before += curve_waves(&c);
        out.after += curve_waves(&new);
        return Ok(new);
    }
    let r = fair_nurbs_curve(
        &c,
        &NurbsCurveFairingOptions {
            start_lock: hold,
            end_lock: hold,
            ..Default::default()
        },
    )
    .map_err(|e| format!("This curve cannot be smoothed: {e}"))?;
    let energy = (r.energy_before, r.energy_after);
    let part = out.part(energy, r.max_cv_displacement, amount, most);
    let (points, weights) = between(c.control_points_hom(), r.curve.control_points_hom(), part);
    NurbsCurve::new(c.degree(), c.knots().to_vec(), &points, &weights).map_err(|e| e.to_string())
}

impl StudioDoc {
    pub(crate) fn run_smooth(&mut self, json: &str) -> Result<String, String> {
        let id = target_ids_from_json(json).first().copied().unwrap_or(0);
        let idx = self.find_idx(id)?;
        let how = (
            json_f64(json, "amount", 1.0).clamp(0.0, 1.0),
            json_f64(json, "most", 0.0).max(0.0),
        );
        let mut out = Outcome::default();
        let kind = if let BodyKind::Curve3D { curve, closed } = &self.bodies[idx].kind {
            BodyKind::Curve3D {
                curve: smooth_curve(curve, *closed, json, how, &mut out)?,
                closed: *closed,
            }
        } else {
            let (_, mut faces) = self.faces_to_change(json)?;
            let only = json_usize(json, "face", 0);
            if only > faces.len() {
                return Err(format!("There is no surface {only} in this object"));
            }
            for (i, face) in faces.iter_mut().enumerate() {
                if only == 0 || only == i + 1 {
                    let new = smooth_surface(&face.surface, json, how, &mut out)?;
                    *face = with_trims_of(face, new)?;
                }
            }
            BodyKind::Surfaces { faces }
        };
        if out.moved < 1e-12 && how.0 > 0.0 {
            let flat = out.before < 1e-18;
            return Err(if flat && only_waves(json) {
                "It has no waves"
            } else if flat {
                "It does not bend already"
            } else {
                NOTHING_FREE
            }
            .into());
        }
        self.push_undo();
        self.bodies[idx].kind = kind;
        self.bodies[idx].cache = build_display_cache(&self.bodies[idx].kind);
        let less = 100.0 * (1.0 - out.after / out.before.max(1e-300)).clamp(0.0, 1.0);
        let what = if only_waves(json) { "Waves" } else { "Bends" };
        Ok(format!(
            "{what} {less:.0} % less · moved by at most {:.4}",
            out.moved
        ))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use kernel_geom::{ParametricCurve, ParametricSurface};

    /// A sheet of 8 × 8 points with waves.
    fn wavy(doc: &mut StudioDoc) -> u64 {
        let knots = vec![0.0, 0.0, 0.0, 0.0, 0.2, 0.4, 0.6, 0.8, 1.0, 1.0, 1.0, 1.0];
        let points: Vec<DVec3> = (0..64)
            .map(|k| {
                let (i, j) = (f64::from(k / 8), f64::from(k % 8));
                DVec3::new(i, j, 0.4 * (1.9 * i).sin() * (2.3 * j).cos())
            })
            .collect();
        let s = NurbsSurface::new(3, 3, knots.clone(), knots, 8, 8, &points, &[1.0; 64]).unwrap();
        doc.add_body("Wavy", BodyKind::surface(s))
    }

    fn surface(doc: &StudioDoc) -> NurbsSurface {
        doc.bodies.last().unwrap().kind.faces()[0].surface.clone()
    }

    #[test]
    fn a_wavy_surface_gets_calm_and_keeps_its_edges() {
        let mut doc = StudioDoc::new();
        let id = wavy(&mut doc);
        let before = surface(&doc);
        let run = |doc: &mut StudioDoc, more: &str| {
            doc.execute_command(&format!(r#"{{"op":"smooth","id":{id}{more}}}"#))
        };
        let text = run(&mut doc, "").unwrap();
        assert!(text.contains("% less"), "{text}");
        let after = surface(&doc);
        for k in 0..=10 {
            let t = f64::from(k) / 10.0;
            let [a, b] = [&before, &after].map(|s| s.evaluate(t, 0.0));
            assert!((a.point - b.point).length() < 1e-9 && (a.dv - b.dv).length() < 1e-8);
        }
        let moved = |x: f64, y: f64| {
            let [a, b] = [&before, &after].map(|s| s.evaluate(x, y).point);
            (a - b).length()
        };
        assert!(moved(0.35, 0.35) > 0.01);

        // No further than asked.
        let mut doc = StudioDoc::new();
        assert_eq!(wavy(&mut doc), id);
        assert!(run(&mut doc, r#","most":0.05"#).unwrap().contains("0.0500"));
        let far = (before.control_points_hom().iter())
            .zip(surface(&doc).control_points_hom())
            .map(|(a, b)| (a.truncate() - b.truncate()).length())
            .fold(0.0, f64::max);
        assert!((far - 0.05).abs() < 1e-9);
    }

    #[test]
    fn waves_go_and_a_crown_stays() {
        let mut doc = StudioDoc::new();
        doc.load_preset("surface_tools").unwrap();
        let panel = doc.bodies.iter().find(|b| b.name == "Panel B").unwrap().id;
        let height = |doc: &StudioDoc| doc.body(panel).unwrap().cache.aabb_max.z;
        let before = height(&doc);
        let json = format!(r#"{{"op":"smooth","id":{panel},"what":"waves","amount":0.5}}"#);
        doc.execute_command(&json).unwrap();
        let bottom = doc.body(panel).unwrap().cache.aabb_min.z;
        assert!(
            height(&doc) - bottom > 0.8 * (before - bottom),
            "the crown is gone"
        );

        let mut doc = StudioDoc::new();
        let id = wavy(&mut doc);
        let json = format!(r#"{{"op":"smooth","id":{id},"what":"waves","amount":1.0}}"#);
        let text = doc.execute_command(&json).unwrap();
        assert!(text.starts_with("Waves "), "{text}");
    }

    #[test]
    fn a_curve_gets_calm_and_one_without_free_points_says_so() {
        let mut doc = StudioDoc::new();
        doc.execute_command(
            r#"{"op":"create_curve","kind":"spline","by":"control","degree":3,"points3":[0,0,0,1,2,0,2,-2,0,3,2,0,4,-2,0,5,0,0]}"#,
        )
        .unwrap();
        let id = doc.bodies.last().unwrap().id;
        let curve = |doc: &StudioDoc| match &doc.bodies.last().unwrap().kind {
            BodyKind::Curve3D { curve, .. } => curve.clone(),
            _ => panic!("no curve"),
        };
        let before = curve(&doc);
        let held = format!(r#"{{"op":"smooth","id":{id},"hold_u":"G2"}}"#);
        assert_eq!(doc.execute_command(&held).unwrap_err(), NOTHING_FREE);
        let free = held.replace("\"G2\"", r#""G2","add_points":true"#);
        assert!(doc.execute_command(&free).is_ok());
        let after = curve(&doc);
        for t in [before.domain().0, before.domain().1] {
            let [a, b] = [&before, &after].map(|c| c.evaluate(t));
            assert!((a.point - b.point).length() < 1e-9 && (a.d2 - b.d2).length() < 1e-6);
        }
    }
}
