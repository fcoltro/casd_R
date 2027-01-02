//! Cutting pieces off surfaces.

use kernel_geom::nearest_on_surface;

use crate::document::json::{json_points, json_str, json_u64_array, json_usize};
use crate::document::state::StudioDoc;
use crate::objects::kind::BodyKind;
use crate::surfaces::trimming::divide;

impl StudioDoc {
    /// Cuts a surface where curves and other surfaces cross it. `at` is a point on the piece that
    /// goes away, stays alone or becomes an object of its own.
    pub(crate) fn run_trim_surface(&mut self, json: &str) -> Result<String, String> {
        let (idx, mut faces) = self.faces_to_change(json)?;
        let id = self.bodies[idx].id;
        let name = self.bodies[idx].name.clone();
        let nth = json_usize(json, "face", 1).max(1);
        if nth > faces.len() {
            return Err(format!("There is no surface {nth} in this object"));
        }
        let cutters = json_u64_array(json, "by");
        let by: Vec<(u64, BodyKind)> = (self.bodies.iter())
            .filter(|b| b.id != id && cutters.contains(&b.id))
            .map(|b| (b.id, b.kind.clone()))
            .collect();
        if by.is_empty() {
            return Err("What cut this surface is not there any more".into());
        }
        let Some(at) = json_points(json, "at").first().copied() else {
            return Err("Trim needs a point on the piece".into());
        };
        let face = faces.remove(nth - 1);
        let (pieces, _) = divide(&face, &by, &json_str(json, "along", "auto"))?;
        if pieces.len() < 2 {
            return Err(format!(
                "Nothing divides {name}. A cut has to go all the way across, or close"
            ));
        }
        let uv = nearest_on_surface(&face.surface, at).0;
        let piece = pieces.piece_at(uv);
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
        faces.splice(nth - 1..nth - 1, stay);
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
    use kernel_geom::ParametricSurface;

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
