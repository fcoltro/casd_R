//! Matching: an edge of a surface is moved to another edge, and runs on smoothly from there.

use kernel_class_a::{
    Continuity, NurbsSurfaceAlignOptions, NurbsSurfaceAlignResult, SurfaceCosAlignOptions,
    align_nurbs_surface, align_surface_to_cos,
};
use kernel_geom::{EdgeSide, NurbsSurface, ParametricCurve, ParametricSurface};
use kernel_math::DVec3;
use kernel_variational::FillBoundary;

use crate::commands::reshape::{is_side_whole, with_rows_for, with_trims_of};
use crate::document::json::{json_bool, json_f64, json_str};
use crate::document::state::StudioDoc;
use crate::surfaces::edges::edge_point;
use crate::surfaces::energy::{EdgePick, boundary_at};
use crate::surfaces::tools::{parse_continuity, positive};

/// The most spans that an edge gets to fit another one.
const MOST_SPANS: usize = 32;

/// How far each level may be off: an angle in degrees, and the curvature and its change as shares
/// of what would show on a line as long as the edge.
const ANGLE: f64 = 0.05;
const CURVATURE: f64 = 0.02;
const RATE: f64 = 0.2;

/// How much of the far side stays.
pub(crate) const FAR: &[&str] = &["Free", "G0", "G1", "G2"];

/// What an edge is matched to.
struct Goal {
    boundary: FillBoundary,
    /// The parameters that the edge runs from and to.
    range: (f64, f64),
    /// Whether it runs there the other way round.
    flip: bool,
}

impl Goal {
    fn point(boundary: &FillBoundary, t: f64) -> DVec3 {
        match boundary {
            FillBoundary::SurfaceEdge { surface, edge, .. } => {
                let d = along(surface, *edge);
                edge_point(surface, *edge, (t - d.0) / (d.1 - d.0))
            }
            FillBoundary::CurveOnSurface { curve, .. } | FillBoundary::Curve(curve) => {
                curve.evaluate(t).point
            }
        }
    }

    fn whole(boundary: &FillBoundary) -> (f64, f64) {
        match boundary {
            FillBoundary::SurfaceEdge {
                surface,
                edge,
                range,
            } => range.unwrap_or(along(surface, *edge)),
            FillBoundary::CurveOnSurface { curve, range, .. } => range.unwrap_or(curve.domain()),
            FillBoundary::Curve(curve) => curve.domain(),
        }
    }

    /// The parameter of the place nearest to `p`.
    fn nearest(boundary: &FillBoundary, (a, b): (f64, f64), p: DVec3) -> f64 {
        const N: u32 = 200;
        let far = |t: f64| (Self::point(boundary, t) - p).length_squared();
        let at = |k: u32| a + (b - a) * f64::from(k) / f64::from(N);
        let k = (0..=N)
            .min_by(|i, j| far(at(*i)).total_cmp(&far(at(*j))))
            .unwrap_or(0);
        let (mut low, mut high) = (at(k.saturating_sub(1)), at((k + 1).min(N)));
        for _ in 0..60 {
            let third = (high - low) / 3.0;
            if far(low + third) < far(high - third) {
                high -= third;
            } else {
                low += third;
            }
        }
        0.5 * (low + high)
    }

    /// `ends` are those of the edge that moves. `beside` takes only the part next to it.
    fn new(boundary: FillBoundary, ends: [DVec3; 2], beside: bool) -> Result<Self, String> {
        let all = Self::whole(&boundary);
        let mut range = all;
        if beside {
            let [a, b] = ends.map(|p| Self::nearest(&boundary, all, p));
            range = (a.min(b), a.max(b));
            if range.1 - range.0 < 0.01 * (all.1 - all.0) {
                return Err(
                    "The two edges do not run beside each other. Use the whole edge".into(),
                );
            }
        }
        let [a, b] = [range.0, range.1].map(|t| Self::point(&boundary, t));
        let straight = (a - ends[0]).length() + (b - ends[1]).length();
        let crossed = (b - ends[0]).length() + (a - ends[1]).length();
        Ok(Self {
            boundary,
            range,
            flip: crossed < straight,
        })
    }

    fn length(&self) -> f64 {
        let (a, b) = self.range;
        let at = |k: u32| Self::point(&self.boundary, a + (b - a) * f64::from(k) / 32.0);
        (0..32).map(|k| (at(k + 1) - at(k)).length()).sum()
    }
}

/// The parameters along a side.
fn along(s: &NurbsSurface, side: EdgeSide) -> (f64, f64) {
    match side {
        EdgeSide::U0 | EdgeSide::U1 => s.domain_v(),
        EdgeSide::V0 | EdgeSide::V1 => s.domain_u(),
    }
}

/// The same shape with more control points along `side`: a knot in the middle of each span, and
/// at least degree 3, so that the edge can bend smoothly.
fn finer_along(s: &NurbsSurface, side: EdgeSide) -> Result<Option<NurbsSurface>, String> {
    let across_u = matches!(side, EdgeSide::U0 | EdgeSide::U1);
    let (degree, knots) = if across_u {
        (s.deg_v(), s.knots_v())
    } else {
        (s.deg_u(), s.knots_u())
    };
    let failed = |e: kernel_geom::GeomError| e.to_string();
    if degree < 3 {
        let raised = if across_u {
            s.elevate_v()
        } else {
            s.elevate_u()
        };
        return raised.map(Some).map_err(failed);
    }
    let (first, last) = along(s, side);
    let inside = knots.iter().filter(|k| **k >= first && **k <= last);
    let mut stops: Vec<f64> = inside.copied().collect();
    stops.dedup_by(|a, b| (*a - *b).abs() < 1e-9 * (last - first));
    if 2 * (stops.len() - 1) > MOST_SPANS {
        return Ok(None);
    }
    let mut s = s.clone();
    for w in stops.windows(2) {
        let middle = 0.5 * (w[0] + w[1]);
        s = if across_u {
            s.insert_knot_v(middle)
        } else {
            s.insert_knot_u(middle)
        }
        .map_err(failed)?;
    }
    Ok(Some(s))
}

/// The highest level that the result keeps to, if any. `length` is that of the edge.
fn reached(r: &NurbsSurfaceAlignResult, length: f64, tol: f64) -> Option<Continuity> {
    if r.max_position_gap > tol {
        None
    } else if r.max_normal_angle_deg > ANGLE {
        Some(Continuity::G0)
    } else if r.max_curvature_diff * length > CURVATURE {
        Some(Continuity::G1)
    } else if r.max_curvature_rate_diff * length * length > RATE {
        Some(Continuity::G2)
    } else {
        Some(Continuity::G3)
    }
}

impl StudioDoc {
    pub(crate) fn run_match_surface(&mut self, json: &str) -> Result<String, String> {
        let [moving, goal] = EdgePick::read(json)[..] else {
            return Err("Click the edge to move, and then the edge that it follows".into());
        };
        let tol = positive(json, "tolerance", 1e-3)?;
        let continuity = parse_continuity(json, "continuity")?;
        let far = match json_str(json, "far", "G0").as_str() {
            "Free" => None,
            "G1" => Some(Continuity::G1),
            "G2" => Some(Continuity::G2),
            _ => Some(Continuity::G0),
        };
        let idx = self.find_idx(moving.body)?;
        let mut faces = self.bodies[idx].kind.faces();
        let face = faces.get(moving.face).ok_or("The surface is gone")?.clone();
        let cut = "A trim cuts the edge that moves. Choose another one, or swap the two";
        let FillBoundary::SurfaceEdge { edge: side, .. } = boundary_at(self, &moving, tol)? else {
            return Err(cut.into());
        };
        if !is_side_whole(&face, side) {
            return Err(cut.into());
        }
        if (moving.body, moving.face) == (goal.body, goal.face) {
            return Err("Both edges are on the same surface. Click one on another surface".into());
        }
        let ends = [0.0, 1.0].map(|t| edge_point(&face.surface, side, t));
        let to = boundary_at(self, &goal, tol)?;
        if continuity == Continuity::G3 && matches!(to, FillBoundary::CurveOnSurface { .. }) {
            return Err("G3 needs an edge that no trim has cut. Use G2 here".into());
        }
        let mut to = Goal::new(to, ends, json_str(json, "part", "whole") == "beside")?;
        to.flip ^= json_bool(json, "flip", false);
        let (flow, reach) = (
            json_f64(json, "flow", 1.0).clamp(0.05, 10.0),
            json_f64(json, "reach", 1.0).clamp(0.0, 1.0),
        );
        let align = |source: &NurbsSurface| {
            match &to.boundary {
                FillBoundary::SurfaceEdge { surface, edge, .. } => align_nurbs_surface(
                    surface,
                    source,
                    &NurbsSurfaceAlignOptions {
                        continuity,
                        source_edge: side,
                        target_edge: *edge,
                        flip_target: to.flip,
                        target_range: Some(to.range),
                        position_influence: reach,
                        opposite_lock: far,
                        tangent_scale: Some(flow),
                        ..Default::default()
                    },
                ),
                FillBoundary::CurveOnSurface { surface, curve, .. } => align_surface_to_cos(
                    surface,
                    curve,
                    source,
                    &SurfaceCosAlignOptions {
                        continuity,
                        source_edge: side,
                        cos_range: Some(to.range),
                        flip_cos: to.flip,
                        position_influence: reach,
                        opposite_lock: far,
                        tangent_scale: Some(flow),
                        ..Default::default()
                    },
                ),
                FillBoundary::Curve(_) => Err(kernel_class_a::ClassAError::DegenerateTangent),
            }
            .map_err(|e| format!("These edges cannot be matched: {e}"))
        };
        let keep = far.map_or(0, Continuity::locked_rows);
        let mut source = with_rows_for(face.surface.clone(), side, continuity, keep)?;
        let length = to.length();
        let mut result = align(&source)?;
        let mut more = json_bool(json, "add_points", true);
        while more && reached(&result, length, tol).is_none_or(|l| l < continuity) {
            let Some(finer) = finer_along(&source, side)? else {
                break;
            };
            source = finer;
            result = align(&source)?;
            more = source.nu() * source.nv() < 4000;
        }
        let level = reached(&result, length, tol);
        let size = (result.surface.nu(), result.surface.nv());
        let old = (face.surface.nu(), face.surface.nv());
        faces[moving.face] = with_trims_of(&face, result.surface)?;
        self.push_undo();
        self.set_faces(idx, faces);
        let mut text = match level {
            Some(l) if l >= continuity => format!("{continuity:?} reached"),
            Some(l) => format!("WARNING: only {l:?} reached"),
            None => "WARNING: the edges are still apart".into(),
        };
        text += &format!(
            " · gap {:.4} · angle {:.2}°",
            result.max_position_gap, result.max_normal_angle_deg
        );
        if continuity >= Continuity::G2 {
            text += &format!(" · curvature off by {:.4}", result.max_curvature_diff);
        }
        text += &format!(" · moved by at most {:.3}", result.max_cv_displacement);
        if size != old {
            text += &format!(" · now {} × {} points", size.0, size.1);
        }
        Ok(text)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::objects::kind::BodyKind;
    use crate::surfaces::tools::sample_scene;
    use kernel_class_a::measure_parametric_seam;

    /// Two panels with a gap, the second one higher.
    fn panels() -> (StudioDoc, u64, u64) {
        let mut doc = StudioDoc::new();
        doc.bodies.clear();
        let mut ids = [0; 2];
        for (name, kind) in sample_scene() {
            match name.as_str() {
                "Panel A" => ids[0] = doc.add_body(name, kind),
                "Panel B" => ids[1] = doc.add_body(name, kind),
                _ => {}
            }
        }
        (doc, ids[0], ids[1])
    }

    fn command(edges: &str, more: &str) -> String {
        format!(r#"{{"op":"match_surface","edges":{edges}{more}}}"#)
    }

    fn surface(doc: &StudioDoc, id: u64) -> NurbsSurface {
        doc.bodies[doc.find_idx(id).unwrap()].kind.faces()[0]
            .surface
            .clone()
    }

    #[test]
    fn an_edge_goes_to_another_one_at_each_level() {
        for (level, name) in ["G0", "G1", "G2", "G3"].into_iter().enumerate() {
            let (mut doc, a, b) = panels();
            let (still, before) = (surface(&doc, a), surface(&doc, b));
            let edges = format!("[{b},0,0.0,0.5,0,{a},0,1.0,0.5,0]");
            let text = doc
                .execute_command(&command(&edges, &format!(r#","continuity":"{name}""#)))
                .unwrap();
            assert!(text.starts_with(&format!("{name} reached")), "{text}");
            let after = surface(&doc, b);
            assert_eq!(surface(&doc, a), still);
            let seam =
                measure_parametric_seam(&still, EdgeSide::U1, &after, EdgeSide::U0, false, 40)
                    .summary;
            assert!(seam.max_position_gap < 1e-3);
            assert!(level < 1 || seam.max_normal_angle_deg < 0.05);
            assert!(level < 2 || seam.max_normal_curvature_diff < 0.01);
            // The far edge stays.
            for k in 0..=8 {
                let t = f64::from(k) / 8.0;
                let [x, y] = [&before, &after].map(|s| edge_point(s, EdgeSide::U1, t));
                assert!((x - y).length() < 1e-9);
            }
        }
    }

    #[test]
    fn a_short_edge_finds_its_part_and_a_coarse_one_gets_points() {
        let (mut doc, a, _) = panels();
        // Flat, straight along the edge, turned the other way round and half as long.
        let knots = vec![0.0, 0.0, 1.0, 1.0];
        let v = DVec3::new;
        let points = [
            v(3.0, 1.0, 0.0),
            v(3.0, -1.0, 0.0),
            v(5.0, 1.0, 0.0),
            v(5.0, -1.0, 0.0),
        ];
        let flat = NurbsSurface::new(1, 1, knots.clone(), knots, 2, 2, &points, &[1.0; 4]).unwrap();
        let id = doc.add_body("Flat", BodyKind::surface(flat));
        let edges = format!("[{id},0,0.0,0.5,0,{a},0,1.0,0.5,0]");
        let text = doc
            .execute_command(&command(&edges, r#","part":"beside""#))
            .unwrap();
        assert!(text.starts_with("G2 reached"), "{text}");
        let s = surface(&doc, id);
        let y = [0.0, 1.0].map(|t| edge_point(&s, EdgeSide::U0, t).y);
        assert!(
            (y[0] - 1.0).abs() < 0.05 && (y[1] + 1.0).abs() < 0.05,
            "{y:?}"
        );
    }

    #[test]
    fn what_cannot_be_matched_says_why_and_changes_nothing() {
        let (mut doc, a, b) = panels();
        let before = (surface(&doc, a), surface(&doc, b), doc.undo_depth());
        let mut fails = |edges: String| doc.execute_command(&command(&edges, "")).unwrap_err();
        assert!(fails(format!("[{b},0,0.0,0.5,0]")).contains("Click the edge"));
        assert!(fails(format!("[{b},0,0.0,0.5,0,{b},0,1.0,0.5,0]")).contains("same surface"));
        assert_eq!(
            before,
            (surface(&doc, a), surface(&doc, b), doc.undo_depth())
        );
    }
}
