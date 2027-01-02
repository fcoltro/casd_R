//! Changing surfaces: extending, rebuilding, and aligning them to a symmetry plane.

use kernel_class_a::{Continuity, SurfaceSymmetryOptions, SymmetryPlane, align_surface_symmetry};
use kernel_geom::{
    EdgeSide, GrowAt, NurbsSurface, ParametricSurface, SurfaceExplicitControl, SurfaceExtendMode,
    TrimmedNurbsSurface, rebuild_surface,
};
use kernel_math::{DVec2, DVec3};

use crate::document::json::{
    json_bool, json_f64, json_str, json_usize, json_vec2_array, target_ids_from_json,
};
use crate::document::state::StudioDoc;
use crate::objects::display::build_display_cache;
use crate::objects::kind::BodyKind;
use crate::surfaces::edges::{edge_point, edges, parse_edge};
use crate::surfaces::tools::{off, parse_continuity, positive};

const SIDES: [EdgeSide; 4] = [EdgeSide::U0, EdgeSide::U1, EdgeSide::V0, EdgeSide::V1];

/// Whether no trim cuts a piece of this side off.
pub(super) fn is_side_whole(face: &TrimmedNurbsSurface, side: EdgeSide) -> bool {
    edges(face)
        .iter()
        .any(|e| e.side == side && e.from < 1e-6 && e.to > 1.0 - 1e-6)
}

/// The same trims on a surface with the same range of parameters.
pub(super) fn with_trims_of(
    face: &TrimmedNurbsSurface,
    surface: NurbsSurface,
) -> Result<TrimmedNurbsSurface, String> {
    if face.is_whole() {
        return Ok(TrimmedNurbsSurface::untrimmed(surface));
    }
    TrimmedNurbsSurface::with_trim_loops(surface, face.outer_loop.clone(), face.inner_loops.clone())
        .map_err(|e| format!("The trims do not fit the new surface: {e}"))
}

/// The surface with enough rows of points across `side` for `continuity`, `keep` more for the
/// opposite side to stay, and one between them that gives way. Its shape is the same.
pub(super) fn with_rows_for(
    mut surface: NurbsSurface,
    side: EdgeSide,
    continuity: Continuity,
    keep: usize,
) -> Result<NurbsSurface, String> {
    let along_u = matches!(side, EdgeSide::U0 | EdgeSide::U1);
    let needed = continuity.locked_rows();
    loop {
        let (degree, rows) = if along_u {
            (surface.deg_u(), surface.nu())
        } else {
            (surface.deg_v(), surface.nv())
        };
        if degree >= needed.saturating_sub(1).max(1) && rows > needed + keep {
            return Ok(surface);
        }
        surface = if along_u {
            surface.elevate_u()
        } else {
            surface.elevate_v()
        }
        .map_err(|e| e.to_string())?;
    }
}

/// How far a surface goes in a direction, from and to.
fn reach_along(s: &NurbsSurface, way: DVec3) -> (f64, f64) {
    let (u, v) = (s.domain_u(), s.domain_v());
    let at = |d: (f64, f64), k: u32| d.0 + (d.1 - d.0) * f64::from(k) / 12.0;
    (0..=12)
        .flat_map(|i| (0..=12).map(move |j| (i, j)))
        .map(|(i, j)| s.evaluate(at(u, i), at(v, j)).point.dot(way))
        .fold((f64::MAX, f64::MIN), |(l, h), x| (l.min(x), h.max(x)))
}

impl StudioDoc {
    /// The object that a command changes, and its surfaces.
    pub(super) fn faces_to_change(
        &self,
        json: &str,
    ) -> Result<(usize, Vec<TrimmedNurbsSurface>), String> {
        let id = target_ids_from_json(json).first().copied().unwrap_or(0);
        let idx = self.find_idx(id)?;
        let faces = self.bodies[idx].kind.faces();
        if faces.is_empty() {
            return Err(format!(
                "“{}” is not a surface. Select one",
                self.bodies[idx].name
            ));
        }
        Ok((idx, faces))
    }

    pub(super) fn set_faces(&mut self, idx: usize, faces: Vec<TrimmedNurbsSurface>) {
        self.bodies[idx].kind = BodyKind::Surfaces { faces };
        self.bodies[idx].cache = build_display_cache(&self.bodies[idx].kind);
    }

    pub(crate) fn run_extend_surface(&mut self, json: &str) -> Result<String, String> {
        let (idx, mut faces) = self.faces_to_change(json)?;
        let length = positive(json, "length", 1.0)?.min(1e4);
        let mode = match json_str(json, "shape", "natural").as_str() {
            "line" => SurfaceExtendMode::Linear,
            "arc" => SurfaceExtendMode::Circular,
            _ => SurfaceExtendMode::Natural,
        };
        let at = json_usize(json, "face", 1).max(1);
        let face = faces
            .get_mut(at - 1)
            .ok_or_else(|| format!("There is no surface {at} in this object"))?;
        let (u, v) = (face.surface.domain_u(), face.surface.domain_v());
        let share = |d: (f64, f64), x: f64| d.0 + (d.1 - d.0) * x;
        let edge = match json_str(json, "edge", "u1").as_str() {
            "all" => GrowAt::All,
            "click" => {
                let at = json_vec2_array(json, "edge_at");
                let at = at
                    .first()
                    .ok_or("Click the edge where the surface goes on")?;
                GrowAt::Near(DVec2::new(share(u, at.x), share(v, at.y)))
            }
            _ => GrowAt::Side(parse_edge(json, "edge")?.unwrap_or(EdgeSide::U1)),
        };
        *face = (face.grown(edge, length, mode)).map_err(|e| format!("Extend failed: {e}"))?;
        self.push_undo();
        self.set_faces(idx, faces);
        Ok(format!("Extended {} by {length:.2}", self.bodies[idx].name))
    }

    pub(crate) fn run_rebuild_surface(&mut self, json: &str) -> Result<String, String> {
        let (idx, mut faces) = self.faces_to_change(json)?;
        let count = |key: &str, standard, most| json_usize(json, key, standard).clamp(1, most);
        let (deg_u, deg_v) = (count("deg_u", 3, 9), count("deg_v", 3, 9));
        let (spans_u, spans_v) = (count("spans_u", 4, 64), count("spans_v", 4, 64));
        let control = SurfaceExplicitControl::new(deg_u, deg_v, spans_u, spans_v);
        let only = json_usize(json, "face", 0);
        if only > faces.len() {
            return Err(format!("There is no surface {only} in this object"));
        }
        let mut far = 0.0_f64;
        for (i, face) in faces.iter_mut().enumerate() {
            if only == 0 || only == i + 1 {
                let new = rebuild_surface(&face.surface, control)
                    .map_err(|e| format!("Rebuild failed: {e}"))?;
                far = far.max(new.max_position_deviation);
                *face = with_trims_of(face, new.surface)?;
            }
        }
        self.push_undo();
        self.set_faces(idx, faces);
        Ok(format!(
            "Rebuilt {} · {} × {} points · off by at most {}",
            self.bodies[idx].name,
            control.nu(),
            control.nv(),
            off(far)
        ))
    }

    pub(crate) fn run_align_symmetry(&mut self, json: &str) -> Result<String, String> {
        let (idx, mut faces) = self.faces_to_change(json)?;
        let name = json_str(json, "plane", "yz");
        let normal = match name.as_str() {
            "xz" => DVec3::Y,
            "xy" => DVec3::Z,
            _ => DVec3::X,
        };
        let plane = SymmetryPlane {
            origin: DVec3::ZERO,
            normal,
        };
        let continuity = parse_continuity(json, "continuity")?;
        let (only, side) = (json_usize(json, "face", 0), parse_edge(json, "edge")?);
        if only > faces.len() {
            return Err(format!("There is no surface {only} in this object"));
        }
        // What is not chosen is the one nearest to the plane that runs along it. One that goes
        // through the plane is near in the middle only.
        let gap = |face: usize, side: EdgeSide| -> f64 {
            let far = (0..=16).map(|k| {
                let p = edge_point(&faces[face].surface, side, f64::from(k) / 16.0);
                p.dot(normal)
            });
            let far: Vec<f64> = far.collect();
            let (low, high) =
                (far.iter()).fold((f64::MAX, f64::MIN), |(l, h), x| (l.min(*x), h.max(*x)));
            high - low + far.iter().sum::<f64>().abs() / far.len() as f64
        };
        let (at, edge) = (0..faces.len())
            .filter(|&i| only == 0 || only == i + 1)
            .flat_map(|i| SIDES.map(|s| (i, s)))
            .filter(|&(i, s)| match side {
                Some(side) => s == side,
                None => is_side_whole(&faces[i], s),
            })
            .min_by(|a, b| gap(a.0, a.1).total_cmp(&gap(b.0, b.1)))
            .ok_or("No edge of this surface is free of trims")?;
        if !is_side_whole(&faces[at], edge) {
            return Err("A trim cuts this edge off. Choose another one".into());
        }
        let (low, high) = reach_along(&faces[at].surface, normal);
        if (-low).min(high) > 0.25 * (-low).max(high) {
            return Err(format!(
                "The surface lies on both sides of {}. Move it to one side first",
                name.to_uppercase()
            ));
        }
        let source = with_rows_for(faces[at].surface.clone(), edge, continuity, 1)?;
        let result = align_surface_symmetry(
            &source,
            &SurfaceSymmetryOptions {
                continuity,
                edge,
                plane,
                position_influence: json_f64(json, "reach", 1.0).clamp(0.0, 1.0),
                opposite_lock: Some(Continuity::G0),
                tangent_scale: None,
            },
        )
        .map_err(|e| format!("Symmetry failed: {e}"))?;
        faces[at] = with_trims_of(&faces[at], result.surface)?;
        self.push_undo();
        self.set_faces(idx, faces);
        if json_bool(json, "copy", true) {
            let mut kind = self.bodies[idx].kind.clone();
            kind.mirror(DVec3::ZERO, normal);
            let name = format!("{} Mirror", self.bodies[idx].name);
            self.add_body(name, kind);
        }
        Ok(format!(
            "{} runs into its mirror image across {} with {continuity:?} · gap {} · angle {}°",
            self.bodies[idx].name,
            name.to_uppercase(),
            off(result.max_position_gap),
            off(result.max_normal_angle_deg)
        ))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use kernel_class_a::measure_symmetry_seam;

    /// A curved sheet beside the plane x = 0.
    fn sheet(doc: &mut StudioDoc) -> u64 {
        let points: Vec<DVec3> = (0..16)
            .map(|k| {
                let (i, j) = (f64::from(k / 4), f64::from(k % 4));
                DVec3::new(0.3 + i, j, (0.9 * i).sin() + 0.1 * j * j)
            })
            .collect();
        let knots = vec![0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 1.0];
        let s = NurbsSurface::new(3, 3, knots.clone(), knots, 4, 4, &points, &[1.0; 16]).unwrap();
        doc.add_body("Sheet", BodyKind::surface(s))
    }

    fn empty() -> StudioDoc {
        let mut doc = StudioDoc::new();
        doc.load_preset("empty").unwrap();
        doc
    }

    fn surface(doc: &StudioDoc, id: u64) -> NurbsSurface {
        doc.bodies[doc.find_idx(id).unwrap()].kind.faces()[0]
            .surface
            .clone()
    }

    #[test]
    fn a_surface_gets_longer_at_the_chosen_edges_and_keeps_its_old_part() {
        for shape in ["natural", "line", "arc"] {
            for (edge, n) in [("u0", 1), ("v1", 1), ("all", 4)] {
                let mut doc = empty();
                let id = sheet(&mut doc);
                let before = surface(&doc, id);
                let json = format!(
                    r#"{{"op":"extend_surface","id":{id},"length":0.5,"shape":"{shape}","edge":"{edge}"}}"#
                );
                doc.execute_command(&json).unwrap();
                let after = surface(&doc, id);
                assert!(
                    (after.evaluate(0.4, 0.7).point - before.evaluate(0.4, 0.7).point).length()
                        < 1e-9
                );
                let moved = SIDES
                    .iter()
                    .filter(|&&s| {
                        (edge_point(&after, s, 0.5) - edge_point(&before, s, 0.5)).length() > 0.3
                    })
                    .count();
                assert_eq!(moved, n, "{shape} {edge}");
            }
        }
    }

    #[test]
    fn a_rebuilt_surface_has_the_points_that_were_asked_for() {
        let mut doc = empty();
        let id = sheet(&mut doc);
        let before = surface(&doc, id);
        let json = format!(
            r#"{{"op":"rebuild_surface","id":{id},"deg_u":5,"deg_v":3,"spans_u":2,"spans_v":1}}"#
        );
        doc.execute_command(&json).unwrap();
        let after = surface(&doc, id);
        assert_eq!((after.nu(), after.nv(), after.deg_u()), (7, 4, 5));
        assert!((after.evaluate(0.3, 0.6).point - before.evaluate(0.3, 0.6).point).length() < 1e-6);
    }

    #[test]
    fn a_surface_meets_its_mirror_image_smoothly() {
        for continuity in ["G0", "G1", "G2", "G3"] {
            let mut doc = empty();
            let id = sheet(&mut doc);
            let json = format!(
                r#"{{"op":"align_symmetry","id":{id},"plane":"yz","continuity":"{continuity}"}}"#
            );
            doc.execute_command(&json).unwrap();
            assert_eq!(doc.bodies.len(), 2);
            let s = surface(&doc, id);
            let seam = measure_symmetry_seam(&s, EdgeSide::U0, DVec3::ZERO, DVec3::X, 33).unwrap();
            assert!(seam.max_position_gap < 1e-9);
            assert!(continuity == "G0" || seam.max_normal_angle_deg < 1e-5);
            // The other side stayed.
            assert!((edge_point(&s, EdgeSide::U1, 0.5).x - 3.3).abs() < 1e-9);
        }
    }

    #[test]
    fn symmetry_takes_the_edge_along_the_plane_and_refuses_a_surface_across_it() {
        let mut doc = empty();
        let id = sheet(&mut doc);
        let shift = |doc: &mut StudioDoc, dx: f64| {
            let json = format!(r#"{{"op":"translate","id":{id},"dx":{dx}}}"#);
            doc.execute_command(&json).unwrap();
        };
        let align = format!(r#"{{"op":"align_symmetry","id":{id},"copy":false}}"#);
        // A little over the plane, the edge that goes through it is nearer on average.
        shift(&mut doc, -0.5);
        doc.execute_command(&align).unwrap();
        let s = surface(&doc, id);
        for k in 0..=8 {
            assert!(edge_point(&s, EdgeSide::U0, f64::from(k) / 8.0).x.abs() < 1e-9);
        }
        shift(&mut doc, -1.2);
        assert!(
            doc.execute_command(&align)
                .unwrap_err()
                .contains("both sides")
        );
    }

    #[test]
    fn what_cannot_be_changed_says_why_and_stays() {
        let mut doc = empty();
        let id = sheet(&mut doc);
        let half = kernel_geom::TrimLoop2D::rectangle((0.0, 0.5), (0.0, 1.0), true).unwrap();
        let trimmed =
            TrimmedNurbsSurface::with_trim_loops(surface(&doc, id), half, Vec::new()).unwrap();
        doc.bodies[0].kind = BodyKind::Surfaces {
            faces: vec![trimmed],
        };
        let mut fails = |json: &str| doc.execute_command(json).unwrap_err();
        assert!(
            fails(&format!(r#"{{"op":"extend_surface","id":{id}}}"#)).contains("cuts this edge")
        );
        let nowhere = format!(r#"{{"op":"extend_surface","id":{id},"edge":"click"}}"#);
        assert!(fails(&nowhere).contains("Click the edge"));
        let cut = format!(r#"{{"op":"align_symmetry","id":{id},"edge":"u1"}}"#);
        assert!(fails(&cut).contains("trim"));
        let missing = format!(r#"{{"op":"rebuild_surface","id":{id},"face":3}}"#);
        assert!(fails(&missing).contains("no surface 3"));
        // Rebuilding keeps the trims.
        doc.execute_command(&format!(r#"{{"op":"rebuild_surface","id":{id}}}"#))
            .unwrap();
        assert!(!doc.bodies[0].kind.faces()[0].is_whole());
    }
}
