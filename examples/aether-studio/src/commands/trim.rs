//! Cutting pieces off surfaces.

use kernel_geom::{ParametricSurface, TrimmedNurbsSurface, nearest_on_surface};
use kernel_math::DVec2;

use crate::document::features::with_field;
use crate::document::json::{
    json_bool, json_points, json_str, json_u64_array, json_usize, json_vec2_array,
};
use crate::document::state::StudioDoc;
use crate::objects::kind::BodyKind;
use crate::surfaces::trimming::{Cut, divide};

type Faces = Vec<TrimmedNurbsSurface>;

impl StudioDoc {
    /// The object that a trim works on, its surfaces, the place of the one to cut, how it is cut,
    /// and the chosen piece. It is the one on the given `sides` of what cuts, or at the point `uv`,
    /// as shares of the parameters, or `at` in space.
    fn cut_for(&self, json: &str) -> Result<(usize, Faces, usize, Cut, Option<usize>), String> {
        let (idx, faces) = self.faces_to_change(json)?;
        let (id, name) = (self.bodies[idx].id, &self.bodies[idx].name);
        let nth = json_usize(json, "face", 1).max(1);
        let face = (faces.get(nth - 1))
            .ok_or_else(|| format!("There is no surface {nth} in this object"))?;
        let cutters = json_u64_array(json, "by");
        let by: Vec<(u64, BodyKind)> = (self.bodies.iter())
            .filter(|b| b.id != id && cutters.contains(&b.id))
            .map(|b| (b.id, b.kind.clone()))
            .collect();
        if by.is_empty() {
            return Err("What cut this surface is not there any more".into());
        }
        let cut = divide(face, &by, &json_str(json, "along", "auto"))?;
        if cut.pieces.len() < 2 {
            return Err(format!(
                "Nothing divides {name}. A cut has to go all the way across, or close"
            ));
        }
        let s = &face.surface;
        let uv = match json_vec2_array(json, "uv").first() {
            Some(q) => {
                let at = |d: (f64, f64), share: f64| d.0 + (d.1 - d.0) * share;
                DVec2::new(at(s.domain_u(), q.x), at(s.domain_v(), q.y))
            }
            None => {
                let at = json_points(json, "at");
                nearest_on_surface(s, *at.first().ok_or("Trim needs a point on the piece")?).0
            }
        };
        let piece = cut.piece_on(&json_u64_array(json, "sides"), uv);
        Ok((idx, faces, nth - 1, cut, piece))
    }

    /// A live trim that also says on which sides of what cuts the piece lies, so that it stays the
    /// same one when that moves.
    pub(crate) fn with_sides(&self, json: &str) -> String {
        if json_str(json, "op", "") == "trim_surface"
            && json_bool(json, "live", false)
            && json_u64_array(json, "sides").is_empty()
            && let Ok((.., cut, Some(piece))) = self.cut_for(json)
        {
            return with_field(json, "sides", &format!("{:?}", cut.sides_of(piece)));
        }
        json.to_owned()
    }

    /// Cuts a surface where curves and other surfaces cross it. One piece goes away, stays alone or
    /// becomes an object of its own.
    pub(crate) fn run_trim_surface(&mut self, json: &str) -> Result<String, String> {
        let (idx, mut faces, nth, cut, piece) = self.cut_for(json)?;
        let name = self.bodies[idx].name.clone();
        let pieces = &cut.pieces;
        let of = |this: bool| {
            (pieces.faces(|k| (Some(k) == piece) == this)).map_err(|e| format!("Trim failed: {e}"))
        };
        let keep = json_str(json, "keep", "rest");
        let stay = of(keep == "piece")?;
        let own = if keep == "both" {
            of(true)?
        } else {
            Vec::new()
        };
        faces.splice(nth..=nth, stay);
        self.push_undo();
        self.set_faces(idx, faces);
        if own.is_empty() {
            return Ok(format!("Trimmed {name}"));
        }
        let color = self.bodies[idx].color;
        let material = self.bodies[idx].material;
        let new = self.add_body(format!("{name} [B]"), BodyKind::Surfaces { faces: own });
        if let Some(b) = self.bodies.iter_mut().find(|b| b.id == new) {
            (b.color, b.material) = (color, material);
        }
        Ok(format!("Split {name}"))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn with(commands: &[&str]) -> StudioDoc {
        let mut doc = StudioDoc::new();
        doc.load_preset("empty").unwrap();
        for c in commands {
            doc.execute_command(c)
                .unwrap_or_else(|e| panic!("{c}: {e}"));
        }
        doc
    }

    /// The area of an object.
    fn area(doc: &StudioDoc, k: usize) -> f64 {
        let c = &doc.bodies[k].cache;
        (c.triangles.iter())
            .map(|t| t.map(|i| c.positions[i as usize]))
            .map(|[a, b, c]| 0.5 * (b - a).cross(c - a).length())
            .sum()
    }

    /// A flat square of 6 by 6 at a height of 2, made from a line.
    const SHEET: [&str; 2] = [
        r#"{"op":"create_curve","kind":"polyline","points3":[-3,-3,2,3,-3,2]}"#,
        r#"{"op":"extrude_curve","ids":[1],"depth":6,"dir_x":0,"dir_y":1,"dir_z":0}"#,
    ];

    fn sheet(rest: &str) -> (StudioDoc, u64, u64) {
        let mut doc = with(&[]);
        let line = doc
            .execute_command(SHEET[0])
            .map(|_| doc.bodies[0].id)
            .unwrap();
        let json = SHEET[1].replace("[1]", &format!("[{line}]")).replace(
            r#""extrude_curve","#,
            &format!(r#""extrude_curve","id":{line},"#),
        );
        doc.execute_command(&json).unwrap();
        let id = (doc.bodies.iter())
            .find(|b| !b.kind.faces().is_empty())
            .unwrap()
            .id;
        doc.execute_command(rest).unwrap();
        let by = doc.bodies.last().unwrap().id;
        (doc, id, by)
    }

    fn find(doc: &StudioDoc, id: u64) -> usize {
        doc.bodies.iter().position(|b| b.id == id).unwrap()
    }

    #[test]
    fn a_circle_below_punches_a_hole_or_cuts_a_disc_out() {
        let pi = std::f64::consts::PI;
        for (keep, left) in [("rest", 36.0 - pi), ("piece", pi), ("both", 36.0 - pi)] {
            let (mut doc, id, by) = sheet(r#"{"op":"create_curve","kind":"circle","r":1}"#);
            let n = doc.bodies.len();
            let json = format!(
                r#"{{"op":"trim_surface","id":{id},"by":[{by}],"at":[0.1,0.2,2.0],"keep":"{keep}"}}"#
            );
            doc.execute_command(&json).unwrap();
            let k = find(&doc, id);
            assert!(
                (area(&doc, k) - left).abs() < 2e-2,
                "{keep} {}",
                area(&doc, k)
            );
            assert_eq!(doc.bodies.len(), n + usize::from(keep == "both"));
            if keep == "both" {
                assert!((area(&doc, n) - pi).abs() < 2e-2);
            }
            doc.execute_command(r#"{"op":"undo"}"#).unwrap();
            let k = find(&doc, id);
            assert!((area(&doc, k) - 36.0).abs() < 1e-6);
        }
    }

    #[test]
    fn surfaces_cut_each_other_and_a_second_cut_goes_on_from_the_first() {
        let (mut doc, id, by) = sheet(r#"{"op":"create_cylinder","r":1,"h":8,"z":0}"#);
        let trim = |id: u64, by: u64, at: [f64; 3]| {
            format!(r#"{{"op":"trim_surface","id":{id},"by":[{by}],"at":{at:?}}}"#)
        };
        let pi = std::f64::consts::PI;
        doc.execute_command(&trim(id, by, [0.0, 0.0, 2.0])).unwrap();
        assert!((area(&doc, find(&doc, id)) - 36.0 + pi).abs() < 2e-2);
        // Half of what is left, with a line.
        doc.execute_command(r#"{"op":"create_curve","kind":"polyline","points3":[-4,0,0,4,0,0]}"#)
            .unwrap();
        let line = doc.bodies.last().unwrap().id;
        doc.execute_command(&trim(id, line, [0.0, 2.0, 2.0]))
            .unwrap();
        let k = find(&doc, id);
        assert!(
            (area(&doc, k) - 18.0 + 0.5 * pi).abs() < 2e-2,
            "{}",
            area(&doc, k)
        );
        assert!(doc.bodies[k].cache.positions.iter().all(|p| p.y < 1e-6));

        // One that ends in the middle divides nothing.
        doc.execute_command(r#"{"op":"create_curve","kind":"polyline","points3":[0,-4,0,0,-2,0]}"#)
            .unwrap();
        let short = doc.bodies.last().unwrap().id;
        let why = doc
            .execute_command(&trim(id, short, [1.0, -2.5, 2.0]))
            .unwrap_err();
        assert!(why.contains("all the way across"), "{why}");
        let gone = doc
            .execute_command(&trim(id, 9999, [1.0, -2.5, 2.0]))
            .unwrap_err();
        assert!(gone.contains("not there"), "{gone}");
    }

    #[test]
    fn a_line_cuts_a_cap_off_a_ball() {
        let mut doc = with(&[r#"{"op":"create_sphere","r":2,"x":0,"y":0,"z":0}"#]);
        doc.execute_command(
            r#"{"op":"create_curve","kind":"polyline","points3":[-4,0.5,5,4,0.5,5]}"#,
        )
        .unwrap();
        let [id, by] = [doc.bodies[0].id, doc.bodies[1].id];
        let (_, top) = {
            let c = &doc.bodies[0].cache;
            (c.aabb_min, c.aabb_max)
        };
        let face = &doc.bodies[0].kind.faces()[0];
        assert!(face.surface.bounding_box().max().z >= top.z - 1e-6);
        let before = area(&doc, 0);
        let json = format!(
            r#"{{"op":"trim_surface","id":{id},"by":[{by}],"at":[0.0,1.9,{}]}}"#,
            top.z - 2.0
        );
        doc.execute_command(&json).unwrap();
        // A cap of a ball is as large as the band of its height.
        let share = area(&doc, 0) / before;
        assert!((share - 2.5 / 4.0).abs() < 5e-3, "{share}");
    }
}
