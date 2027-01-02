//! The scenes to start from.

use std::f64::consts::PI;
use std::time::Instant;

use kernel_class_a::{Continuity, SurfaceAlignOptions, align_bezier_surface};
use kernel_geom::{Axis3, BezierSurface, EdgeSide, NurbsCurve, box_faces};
use kernel_math::DVec3;

use crate::curves::shape;
use crate::document::json::json_str;
use crate::document::state::StudioDoc;
use crate::objects::kind::BodyKind;
use crate::surfaces::{energy, from_curves};

impl StudioDoc {
    /// Loads one of the curated interactive kernel showcase scenes.
    pub fn load_preset(&mut self, preset: &str) -> Result<String, String> {
        let t0 = Instant::now();
        self.push_undo();
        self.bodies.clear();
        match preset {
            "empty" => {
                self.last_message = "Cleared scene".into();
            }

            "class_a" => {
                let p1 = build_fender_patch(-6.0, 5, 5, 0.45);
                let p2_raw = build_fender_patch(0.4, 7, 5, -0.80);
                let p2 = align_bezier_surface(
                    &p1,
                    EdgeSide::U1,
                    &p2_raw,
                    EdgeSide::U0,
                    Continuity::G3,
                    SurfaceAlignOptions::default(),
                )
                .unwrap_or(p2_raw);
                self.add_body(
                    "Class-A G3 Fender Seam",
                    BodyKind::BezierGroup {
                        patches: vec![p1, p2],
                        continuity: "G3".into(),
                    },
                );
                self.last_message =
                    "Loaded Class-A G3 Fender Pair (switch to Zebra shader!)".into();
            }
            "mouse" | "fender" => {}
            "surface_tools" => {
                for (name, kind) in crate::surfaces::tools::sample_scene() {
                    self.add_body(name, kind);
                }
                self.last_message =
                    "Loaded Surface Tools (try Blend & Fill on the Surface tab)".into();
            }
            "surfacing" => {
                for (k, (y, z, span, height)) in [
                    (-2.0, 0.0, 4.0, 0.6),
                    (0.0, 1.3, 3.2, 1.15),
                    (2.0, 0.3, 4.0, 0.45),
                ]
                .into_iter()
                .enumerate()
                {
                    let curve = shape::wave(Axis3::world(DVec3::new(-4.5, y, z)), span, height)?;
                    self.add_body(
                        format!("Section {}", k + 1),
                        BodyKind::Curve3D {
                            curve,
                            closed: false,
                        },
                    );
                }
                for (at, sides) in [
                    (DVec3::new(3.2, 0.6, 0.0), 6),
                    (DVec3::new(0.0, -4.4, 0.4), 4),
                ] {
                    let ring = energy::sample_ring(at, sides, 0.6)?;
                    let (kind, _) = energy::inside_of(&ring, 0.6, 0.0, None)?;
                    self.add_body(format!("Energy Patch {sides} Sides"), kind);
                }
                self.last_message = "Select the three curves and press L for a loft".into();
            }
            _ => {
                let fail = |e| format!("{e}");
                let at = |x: f64, y: f64, z: f64| Axis3::world(DVec3::new(x, y, z));
                let sections = [(0.0, 1.3), (1.2, 0.7), (2.6, 1.1), (3.4, 1.0)]
                    .map(|(z, r)| NurbsCurve::circle(at(-3.4, 0.0, z), r));
                let sections: Vec<_> = sections
                    .into_iter()
                    .collect::<Result<_, _>>()
                    .map_err(fail)?;
                self.add_body(
                    "Vase",
                    BodyKind::Surfaces {
                        faces: from_curves::loft(&sections, Default::default())?,
                    },
                );
                let corner = DVec3::new(-1.2, -1.2, 0.0);
                let faces = box_faces(corner, corner + DVec3::new(2.4, 2.4, 1.6)).map_err(fail)?;
                self.add_body("Box", BodyKind::Surfaces { faces });
                let curve = shape::wave(at(3.8, 0.0, 0.0), 3.2, 0.8)?;
                self.add_body(
                    "Curve",
                    BodyKind::Curve3D {
                        curve,
                        closed: false,
                    },
                );
                self.last_message = "Draw curves and make surfaces of them".into();
            }
        }
        self.feature_seed_bodies = self.bodies.clone();
        self.feature_seed_next_id = self.next_id;
        self.numbered.clear();
        self.features.clear();
        self.rollback_limit = None;
        self.next_param_feat_id = 1;
        if let Some((make, what)) = match preset {
            "mouse" => Some((Self::make_mouse as fn(&mut Self) -> _, "mouse")),
            "fender" => Some((Self::make_fender as fn(&mut Self) -> _, "car fender")),
            _ => None,
        } {
            let made: Result<(), String> = make(self);
            made?;
            self.last_message =
                format!("Loaded a {what}. Double-click a step to change it, the rest follows");
        }
        self.last_ms = t0.elapsed().as_secs_f64() * 1000.0;
        Ok(self.last_message.clone())
    }

    pub(crate) fn run_preset(&mut self, json: &str) -> Result<String, String> {
        let name = json_str(json, "preset", "starter");
        self.load_preset(&name)
    }
}

pub(crate) fn build_fender_patch(
    x_offset: f64,
    deg_u: usize,
    deg_v: usize,
    crown: f64,
) -> BezierSurface {
    let mut grid = Vec::with_capacity((deg_u + 1) * (deg_v + 1));
    for i in 0..=deg_u {
        let u = i as f64 / deg_u as f64;
        for j in 0..=deg_v {
            let v = j as f64 / deg_v as f64;
            let x = x_offset + 6.0 * u;
            let y = 4.5 * v - 2.25;
            let z = 1.0
                + 0.75 * (u * PI * 0.65).sin()
                + 0.40 * (v * PI).sin()
                + crown * (u * (1.0 - u) * v * (1.0 - v));
            grid.push(DVec3::new(x, y, z));
        }
    }
    BezierSurface::new(deg_u, deg_v, grid).expect("valid BezierSurface")
}
