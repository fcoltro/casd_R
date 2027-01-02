//! Surfaces from curves, and joining surfaces.

use kernel_geom::{
    GeomError, LoftEnd, NurbsCurve, ParametricCurve, ParametricSurface, RunOn, SweepTurn,
    TrimmedNurbsSurface, coons_patch, loft_leaving, network_surface, revolve_faces, run_on,
    without_weights,
};
use kernel_math::DVec3;

use crate::curves::shape;
use crate::document::json::{
    extrude_dir, json_axis, json_bool, json_f64, json_str, json_u64, target_ids_from_json,
};
use crate::document::state::StudioDoc;
use crate::objects::display::build_display_cache;
use crate::objects::kind::BodyKind;
use crate::surfaces::thicken::{offset, thicken};
use crate::surfaces::tools::{off, verdict};
use crate::surfaces::{energy, from_curves};

/// The angle in degrees up to which two surfaces run on from each other smoothly.
const SMOOTH: f64 = 0.05;

/// Whether the surface is to run on from others at `key`: if it bends like them, and how strongly
/// it goes their way.
fn leaving(json: &str, key: &str) -> Option<(bool, f64)> {
    let bends = match json_str(json, key, "free").as_str() {
        "G1" => false,
        "G2" => true,
        _ => return None,
    };
    let pull = json_f64(json, &format!("{key}_pull"), 1.0).clamp(0.05, 20.0);
    Some((bends, pull))
}

impl StudioDoc {
    pub(crate) fn run_extrude_curve(&mut self, json: &str) -> Result<String, String> {
        let (idx, curve) = self.curve_of(json, "id")?;
        let depth = json_f64(json, "depth", 2.0).clamp(-1e4, 1e4);
        let lean = json_f64(json, "draft_deg", 0.0).clamp(0.0, 80.0);
        let ends = json_bool(json, "solid", true) && shape::is_closed(&curve);
        let way = extrude_dir(json).unwrap_or_else(|| shape::natural_way(&curve)) * depth;
        let both = json_bool(json, "symmetric", false);
        let start = if both {
            shape::mapped(&curve, |p| p - way * 0.5)
        } else {
            curve
        };
        let faces = from_curves::extrude(&start, way, lean.to_radians(), ends)
            .map_err(|e| format!("Extrude failed: {e}"))?;
        let (id, name) = (
            self.bodies[idx].id,
            format!("{} Extruded", self.bodies[idx].name),
        );
        let n = faces.len();
        self.push_undo();
        let new_id = self.add_body(name, BodyKind::Surfaces { faces });
        Ok(format!(
            "Extruded Curve #{id} -> #{new_id} (depth {depth:.2}, {n} face(s))"
        ))
    }

    pub(crate) fn run_revolve_curve(&mut self, json: &str) -> Result<String, String> {
        let (idx, curve) = self.curve_of(json, "id")?;
        let axis_str = json_str(json, "axis", "z");
        let angle = json_f64(json, "angle_deg", 360.0).clamp(-360.0, 360.0);
        let ends = json_bool(json, "solid", true) && shape::is_closed(&curve);
        let axis = json_axis(&axis_str);
        let origin = DVec3::new(
            json_f64(json, "px", 0.0),
            json_f64(json, "py", 0.0),
            json_f64(json, "pz", 0.0),
        );
        let faces = revolve_faces(&curve, origin, axis, angle.to_radians(), ends)
            .map_err(|e| format!("Revolve failed: {e}"))?;
        let (id, name) = (
            self.bodies[idx].id,
            format!("{} Revolved", self.bodies[idx].name),
        );
        self.push_undo();
        let new_id = self.add_body(name, BodyKind::Surfaces { faces });
        Ok(format!(
            "Revolved Curve #{id} ({angle:.0}° around {}) -> #{new_id}",
            axis_str.to_uppercase()
        ))
    }

    pub(crate) fn run_pipe(&mut self, json: &str) -> Result<String, String> {
        let (idx, curve) = self.curve_of(json, "curve_id")?;
        let radius = json_f64(json, "radius", 0.35).clamp(1e-3, 1e3);
        let faces = from_curves::pipe(&curve, radius, json_bool(json, "solid", true))
            .map_err(|e| format!("Pipe failed: {e}"))?;
        let (id, name) = (
            self.bodies[idx].id,
            format!("{} Pipe", self.bodies[idx].name),
        );
        self.push_undo();
        let new_id = self.add_body(name, BodyKind::Surfaces { faces });
        Ok(format!(
            "Created Pipe #{new_id} along Curve #{id} (R={radius:.2})"
        ))
    }

    pub(crate) fn run_thicken(&mut self, json: &str) -> Result<String, String> {
        let id = json_u64(json, "id", 0);
        let thickness = json_f64(json, "thickness", 0.25).clamp(1e-3, 1e3);
        let idx = self.find_idx(id)?;
        let faces = self.bodies[idx].kind.faces();
        if faces.is_empty() {
            return Err("Select a surface to thicken".into());
        }
        let (low, high) = match json_str(json, "side", "both").as_str() {
            "front" => (0.0, thickness),
            "back" => (-thickness, 0.0),
            _ => (-0.5 * thickness, 0.5 * thickness),
        };
        let faces = thicken(&faces, low, high).map_err(|e| format!("Thicken failed: {e}"))?;
        self.push_undo();
        if json_bool(json, "keep", true) {
            let name = format!("{} Thickened", self.bodies[idx].name);
            self.add_body(name, BodyKind::Surfaces { faces });
        } else {
            self.set_faces(idx, faces);
        }
        Ok(format!("Thickened #{id} by {thickness:.2}"))
    }

    pub(crate) fn run_offset_surface(&mut self, json: &str) -> Result<String, String> {
        let id = json_u64(json, "id", 0);
        let distance = json_f64(json, "distance", 0.5).clamp(-1e4, 1e4);
        let idx = self.find_idx(id)?;
        let faces = self.bodies[idx].kind.faces();
        if faces.is_empty() {
            return Err("Select a surface to offset".into());
        }
        if distance.abs() < 1e-6 {
            return Err("The distance is zero".into());
        }
        let r = offset(&faces, distance).map_err(|e| format!("Offset failed: {e}"))?;
        let points: usize = (r.faces.iter())
            .map(|f| f.surface.nu() * f.surface.nv())
            .sum();
        self.push_undo();
        if json_bool(json, "keep", true) {
            let name = format!("{} Offset", self.bodies[idx].name);
            self.add_body(name, BodyKind::Surfaces { faces: r.faces });
        } else {
            self.set_faces(idx, r.faces);
        }
        let mut text = format!("Offset #{id} by {distance:.3} · {points} points");
        if r.folds {
            text += " · WARNING: it folds, because the surface bends more tightly than that";
        } else if r.open_edges > 0 {
            text += " · WARNING: the surfaces come apart where they met at an angle";
        }
        Ok(text)
    }

    pub(crate) fn run_join_bodies(&mut self, json: &str) -> Result<String, String> {
        let ids = target_ids_from_json(json);
        if ids.len() < 2 {
            return Err("Select 2 or more surfaces to join".into());
        }
        let mut kinds = Vec::with_capacity(ids.len());
        for id in &ids {
            kinds.push(self.bodies[self.find_idx(*id)?].kind.clone());
        }
        let patches = |k: &BodyKind| match k {
            BodyKind::BezierGroup { patches, .. } => Some(patches.clone()),
            _ => None,
        };
        let all: Option<Vec<_>> = kinds.iter().map(patches).collect();
        let kind = match (all, &kinds[0]) {
            (Some(all), BodyKind::BezierGroup { continuity, .. }) => BodyKind::BezierGroup {
                patches: all.concat(),
                continuity: continuity.clone(),
            },
            _ => {
                let faces: Vec<_> = kinds.iter().map(BodyKind::faces).collect();
                if faces.iter().any(Vec::is_empty) {
                    return Err("Only surfaces can be joined".into());
                }
                BodyKind::Surfaces {
                    faces: faces.concat(),
                }
            }
        };
        self.push_undo();
        let idx = self.find_idx(ids[0])?;
        self.bodies[idx].cache = build_display_cache(&kind);
        self.bodies[idx].kind = kind;
        self.bodies.retain(|b| !ids[1..].contains(&b.id));
        Ok(format!("Joined {} objects -> #{}", ids.len(), ids[0]))
    }

    pub(crate) fn run_unjoin_body(&mut self, json: &str) -> Result<String, String> {
        let id = json_u64(json, "id", 0);
        let idx = self.find_idx(id)?;
        let parts: Vec<BodyKind> = match self.bodies[idx].kind.clone() {
            BodyKind::Surfaces { faces } => faces
                .into_iter()
                .map(|f| BodyKind::Surfaces { faces: vec![f] })
                .collect(),
            BodyKind::BezierGroup {
                patches,
                continuity,
            } => patches
                .into_iter()
                .map(|p| BodyKind::BezierGroup {
                    patches: vec![p],
                    continuity: continuity.clone(),
                })
                .collect(),
            _ => Vec::new(),
        };
        if parts.len() < 2 {
            return Err("Select an object with several surfaces".into());
        }
        let (name, n) = (self.bodies[idx].name.clone(), parts.len());
        self.push_undo();
        for (k, kind) in parts.into_iter().enumerate() {
            let name = format!("{name} [{}]", k + 1);
            if k > 0 {
                self.add_body(name, kind);
                continue;
            }
            self.bodies[idx].cache = build_display_cache(&kind);
            (self.bodies[idx].name, self.bodies[idx].kind) = (name, kind);
        }
        Ok(format!("Took #{id} apart into {n} surfaces"))
    }

    pub(crate) fn run_loft(&mut self, json: &str) -> Result<String, String> {
        let curves: Vec<NurbsCurve> = self.curves_of(json).into_iter().map(|c| c.1).collect();
        if curves.len() < 2 {
            return Err("Select two or more curves in order".into());
        }
        let ends = ["start", "end"].map(|k| leaving(json, k));
        if ends.iter().any(Option::is_some) {
            return self.loft_from_surfaces(&curves, ends);
        }
        let wishes = from_curves::LoftWishes {
            straight: json_str(json, "between", "smooth") == "straight",
            around: json_bool(json, "around", false),
            ends: json_bool(json, "solid", false),
        };
        let faces = from_curves::loft(&curves, wishes).map_err(|e| format!("No loft: {e}"))?;
        self.push_undo();
        let id = self.add_body("Loft", BodyKind::Surfaces { faces });
        Ok(format!(
            "Created Loft #{id} through {} curves",
            curves.len()
        ))
    }

    /// All surfaces that a curve may lie on.
    fn faces_in_scene(&self) -> Vec<TrimmedNurbsSurface> {
        let bodies = self.bodies.iter().filter(|b| b.inside.is_none());
        bodies.flat_map(|b| b.kind.faces()).collect()
    }

    /// A loft that runs on from the surfaces that its first or last curve lies on. `ends` say for
    /// each whether it bends like the surface, and how strongly it goes its way.
    fn loft_from_surfaces(
        &mut self,
        curves: &[NurbsCurve],
        ends: [Option<(bool, f64)>; 2],
    ) -> Result<String, String> {
        if curves.iter().any(|c| c.smooth_pieces().len() > 1) {
            return Err("Only curves without corners can run on from a surface".into());
        }
        let faces = self.faces_in_scene();
        let ends = ends.map(|e| {
            e.map(|(bends, pull)| LoftEnd {
                faces: faces.clone(),
                bends,
                pull,
            })
        });
        let refs: Vec<&NurbsCurve> = curves.iter().collect();
        let loft = loft_leaving(
            &refs,
            [ends[0].as_ref(), ends[1].as_ref()],
            SMOOTH.to_radians(),
        )
        .map_err(|e| match e {
            GeomError::InvalidParameter(why) => format!("No loft: {why}"),
            e => format!("No loft: {e}"),
        })?;
        let (nu, nv) = (loft.surface.nu(), loft.surface.nv());
        let angle = loft.angle[0].max(loft.angle[1]).to_degrees();
        let mut note = format!(" · {nu} × {nv} points · angle {}°", off(angle));
        if ends.iter().flatten().any(|e| e.bends) {
            note += &format!(" · bend off by {}", off(loft.bend[0].max(loft.bend[1])));
        }
        if angle > SMOOTH {
            note += " · WARNING: it does not run on smoothly everywhere";
        }
        self.push_undo();
        let id = self.add_body("Loft", BodyKind::surface(loft.surface));
        Ok(format!("Created Loft #{id}{note}"))
    }

    pub(crate) fn run_sweep(&mut self, json: &str) -> Result<String, String> {
        let curves: Vec<NurbsCurve> = self.curves_of(json).into_iter().map(|c| c.1).collect();
        let tolerance = json_f64(json, "tolerance", 1e-3).clamp(1e-7, 1.0);
        // From surfaces it cannot have weights.
        let from = ["rail_1", "rail_2", "profile"].map(|k| leaving(json, k));
        let smooth = from.iter().any(Option::is_some);
        let mut curves = curves;
        let last = if curves.len() > 2 { 2 } else { 1 };
        if let Some(profile) = curves.get_mut(last)
            && smooth
        {
            *profile = without_weights(profile, 0.1 * tolerance).map_err(|e| e.to_string())?;
        }
        let swept = match curves.as_slice() {
            [rail, profile] => {
                // Commands from before there was a choice put the profile on the path.
                let drawn = match json_str(json, "seat", "path").as_str() {
                    "auto" => None,
                    "drawn" => Some(true),
                    _ => Some(false),
                };
                let turn = match json_str(json, "turn", "follow").as_str() {
                    "upright" => SweepTurn::Upright(DVec3::Z),
                    "parallel" => SweepTurn::Parallel,
                    _ => SweepTurn::Follow,
                };
                let wishes = from_curves::SweepWishes {
                    drawn,
                    turn,
                    twist: json_f64(json, "twist", 0.0).to_radians(),
                    end_size: json_f64(json, "end_size", 1.0).clamp(0.001, 1e3),
                    tolerance,
                    ends: json_bool(json, "solid", false) && !smooth,
                };
                from_curves::sweep(rail, profile, &wishes)
            }
            [a, b, profile, ..] => from_curves::sweep_between([a, b], profile, tolerance),
            _ => {
                return Err(
                    "Select a path and a profile, or two rails and then the profile".into(),
                );
            }
        };
        let (mut faces, gap) = swept.map_err(|e| format!("No sweep: {e}"))?;
        let mut note = String::new();
        if smooth {
            let [face] = &faces[..] else {
                return Err("Only curves without corners can run on from a surface".into());
            };
            let sides: Vec<RunOn> = (from.into_iter().enumerate())
                .filter_map(|(k, f)| {
                    let curve = match (k, curves.len()) {
                        (0, _) => &curves[0],
                        (1, 3..) => &curves[1],
                        (1, _) => return None,
                        (_, n) => &curves[n.min(3) - 1],
                    };
                    let (bends, pull) = f?;
                    Some(RunOn {
                        along: curve.clone(),
                        from: LoftEnd {
                            faces: self.faces_in_scene(),
                            bends,
                            pull,
                        },
                    })
                })
                .collect();
            let size = face.surface.bounding_box().diagonal_len();
            let on = run_on(
                &face.surface,
                &sides,
                SMOOTH.to_radians(),
                (1e-3 * size).max(2.0 * tolerance),
            )
            .map_err(|e| match e {
                GeomError::InvalidParameter("a side does not go along its curve") => {
                    "No sweep: to run on from a surface, the profile has to start at the path or \
                     go from rail to rail, as it is drawn"
                        .to_owned()
                }
                GeomError::InvalidParameter(why) => format!("No sweep: {why}"),
                e => format!("No sweep: {e}"),
            })?;
            let angle = on.angle.iter().copied().fold(0.0, f64::max).to_degrees();
            note = format!(
                " · {} × {} points · angle {}°",
                on.surface.nu(),
                on.surface.nv(),
                off(angle)
            );
            if on.moved > 1e-3 * size {
                note += &format!(" · the profile moved by {} for it", off(on.moved));
            }
            if angle > SMOOTH {
                note += " · WARNING: it does not run on smoothly everywhere";
            }
            faces = vec![TrimmedNurbsSurface::untrimmed(on.surface)];
        }
        note += &if gap > tolerance {
            format!(" · WARNING: off by {gap:.4}, as the path bends too sharply")
        } else {
            String::new()
        };
        self.push_undo();
        let id = self.add_body("Sweep", BodyKind::Surfaces { faces });
        Ok(format!("Created Sweep #{id}{note}"))
    }

    pub(crate) fn run_network_surface(&mut self, json: &str) -> Result<String, String> {
        let curves: Vec<NurbsCurve> = self.curves_of(json).into_iter().map(|c| c.1).collect();
        if curves.iter().any(shape::is_closed) {
            return Err("Split the closed curves of the net first".into());
        }
        let net = network_surface(&curves).map_err(|e| match e {
            GeomError::InvalidParameter(why) => format!("No network: {why}"),
            e => format!("Network failed: {e}"),
        })?;
        let size = net.surface.bounding_box().diagonal_len();
        let coarse = net.max_deviation > 1e-4 * size;
        self.push_undo();
        let id = self.add_body("Network", BodyKind::surface(net.surface));
        Ok(format!(
            "Created Network #{id} through {} × {} curves · off by at most {}{}",
            net.counts.0,
            net.counts.1,
            off(net.max_deviation),
            if coarse {
                " · WARNING: the curves do not quite meet, or have corners"
            } else {
                ""
            }
        ))
    }

    pub(crate) fn run_square_patch(&mut self, json: &str) -> Result<String, String> {
        let curves: Vec<NurbsCurve> = self.curves_of(json).into_iter().map(|c| c.1).collect();
        if curves.len() != 4 {
            return Err("Select the four curves around the patch".into());
        }
        // In any order and direction.
        let (ring, gap) = shape::around(&curves);
        let size: f64 = ring
            .iter()
            .map(|c| {
                let b = c.bounding_box();
                (b.max() - b.min()).length()
            })
            .sum();
        if gap > 1e-2 * size {
            return Err("The four curves have to meet at their ends".into());
        }
        if json_bool(json, "energy", false) {
            let (kind, converged) = energy::inside_of(&curves, 0.0, 0.0, None)?;
            self.push_undo();
            let id = self.add_body("Patch", kind);
            return Ok(format!(
                "Created four-sided Patch #{id} of least bending{}",
                verdict(converged)
            ));
        }
        let [a, b, c, d] = [&ring[0], &ring[2].reverse(), &ring[3].reverse(), &ring[1]];
        let surface =
            coons_patch(a, b, c, d, 1e-6 * size).map_err(|e| format!("Patch failed: {e}"))?;
        self.push_undo();
        let id = self.add_body("Patch", BodyKind::surface(surface));
        Ok(format!("Created four-sided Patch #{id}"))
    }
}
