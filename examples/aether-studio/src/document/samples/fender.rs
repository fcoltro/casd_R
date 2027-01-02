//! The front fender of a car with the door behind it.

use crate::document::state::StudioDoc;

impl StudioDoc {
    /// A surface through sections across the car, each with three points `[y, z]`.
    fn panel(&mut self, sections: [(f64, [[f64; 2]; 3]); 4]) -> Result<u64, String> {
        let mut ids = Vec::new();
        for (x, points) in sections {
            ids.push(self.spline(&points.map(|[y, z]| [x, y, z]), false)?);
        }
        self.step(&format!(r#"{{"op":"loft","ids":{ids:?}}}"#))
    }

    /// A curve that follows an edge of a surface, by a place on it near the edge.
    fn edge_of(&mut self, id: u64, u: f64, v: f64) -> Result<u64, String> {
        self.step(&format!(
            r#"{{"op":"extract_edge_curve","id":{id},"at":[0,{u},{v}],"edges":[0],"live":true}}"#
        ))
    }

    /// Makes the fender with all of its steps. The front of the car points along X.
    pub(in crate::document) fn make_fender(&mut self) -> Result<(), String> {
        // Two large and calm surfaces, and the shoulder that joins them up to G3.
        let side = self.panel([
            (8.0, [[2.6, 1.0], [2.9, 2.2], [2.8, 3.6]]),
            (5.0, [[3.1, 0.4], [3.5, 2.4], [3.3, 4.4]]),
            (2.0, [[3.3, 0.4], [3.7, 2.5], [3.5, 4.7]]),
            (-1.0, [[3.3, 0.4], [3.75, 2.6], [3.55, 4.85]]),
        ])?;
        let top = self.panel([
            (8.0, [[2.2, 4.0], [1.5, 4.25], [0.6, 4.4]]),
            (5.0, [[2.65, 4.95], [1.8, 5.2], [0.9, 5.3]]),
            (2.0, [[2.85, 5.25], [2.0, 5.5], [1.1, 5.6]]),
            (-1.0, [[2.9, 5.4], [2.05, 5.65], [1.2, 5.75]]),
        ])?;
        let shoulder = self.step(&format!(
            r#"{{"op":"freeform_blend","ids":[{side},{top}],"edges":[{side},0,1,0.5,3,{top},0,0,0.5,3],"cont_a":"G3","cont_b":"G3","live":true}}"#
        ))?;
        // The wheel arch, a lip that flares out of the side, and its flange.
        let arch = self.step(
            r#"{"op":"create_curve","kind":"circle","r":2.5,"x":3.8,"y":6,"z":1,"nx":0,"ny":1,"nz":0}"#,
        )?;
        self.step(&format!(
            r#"{{"op":"trim_surface","id":{side},"face":0,"by":[{arch}],"at":[3.8,3.5,1.5],"along":"y","keep":"rest","live":true}}"#
        ))?;
        let rim = self.edge_of(side, 0.75, 0.474)?;
        let lip: Vec<[f64; 3]> = (0..9)
            .map(|k| {
                let (s, c) = (194.0 - 26.0 * f64::from(k)).to_radians().sin_cos();
                [3.8 + 2.25 * c, 3.62, 1.0 + 2.25 * s]
            })
            .collect();
        let lip = self.spline(&lip, false)?;
        let flare = self.step(&format!(
            r#"{{"op":"loft","ids":[{rim},{lip}],"start":"G2","start_pull":1,"live":true,"on":[{side}]}}"#
        ))?;
        let inner = self.edge_of(flare, 0.5, 1.0)?;
        let flange = self.step(&format!(
            r#"{{"op":"extrude_curve","id":{inner},"depth":0.5,"dir_x":0,"dir_y":-1,"dir_z":0}}"#
        ))?;
        // The door, drawn on its own and then matched to the side up to G3.
        let door = self.panel([
            (-1.1, [[3.3, 0.4], [3.7, 2.6], [3.5, 4.8]]),
            (-3.0, [[3.3, 0.4], [3.8, 2.6], [3.6, 4.9]]),
            (-5.0, [[3.3, 0.4], [3.8, 2.6], [3.6, 4.95]]),
            (-7.0, [[3.2, 0.4], [3.7, 2.6], [3.5, 4.95]]),
        ])?;
        self.step(&format!(
            r#"{{"op":"match_surface","ids":[{door},{side}],"edges":[{door},0,0.5,0,0,{side},0,0.5,1,0],"continuity":"G3"}}"#
        ))?;
        // The nose: an Energy Patch between the three front edges and a curve that runs on from
        // the lower edge of the side into the inner edge of the top.
        let low = self.edge_of(side, 0.0, 0.05)?;
        let high = self.edge_of(top, 1.0, 0.5)?;
        let front = self.step(&format!(
            r#"{{"op":"bridge_curves","ids":[{low},{high}],"continuity":"G3"}}"#
        ))?;
        let nose = self.step(&format!(
            r#"{{"op":"fill_surface","ids":[{side},{shoulder},{top},{front}],"edges":[{side},0,0.5,0,3,{shoulder},0,0.5,0,3,{top},0,0.5,0,3],"live":true}}"#
        ))?;
        // The headlight is a piece of the nose, cut from the front.
        let lamp = self.step(
            r#"{"op":"create_curve","kind":"ellipse","r":0.62,"r2":0.42,"x":12,"y":1.85,"z":3.1,"nx":1,"ny":0,"nz":0,"ux":0,"uy":1,"uz":0}"#,
        )?;
        let lens = self.step(&format!(
            r#"{{"op":"trim_surface","id":{nose},"face":0,"by":[{lamp}],"at":[8.8,1.85,3.1],"along":"x","keep":"both","live":true}}"#
        ))?;
        let paint = [0.70, 0.12, 0.13];
        self.finish(
            &[
                (side, "Side", paint),
                (top, "Top", paint),
                (shoulder, "Shoulder", paint),
                (nose, "Nose", paint),
                (door, "Door", paint),
                (flare, "Arch Lip", paint),
                (flange, "Arch Flange", [0.30, 0.10, 0.11]),
                (lens, "Headlight", [0.85, 0.90, 0.96]),
            ],
            &[arch, rim, low, high, lamp, front, inner],
        )
    }
}
