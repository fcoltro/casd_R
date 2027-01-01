//! STEP import as NURBS: B-spline curves and surfaces, and the faces of solids and sheets on any
//! kind of surface as trimmed surfaces.

use std::collections::{BTreeMap, HashMap, HashSet};
use std::f64::consts::TAU;

use kernel_geom::{
    NurbsCurve, NurbsSurface, ParametricCurve, ParametricSurface, TrimmedNurbsSurface,
};
use kernel_math::{DVec2, DVec3};

use crate::step::assembly::{RigidTf, collect_assembly_item_placements};
use crate::step::error::StepImportError;
use crate::step::geometry::{bspline_curve, bspline_surface, resolve_axis3, resolve_point};
use crate::step::parse::{Parser, StepEntity, StepVal, find_data_section};
use crate::step::units::detect_step_units;
use crate::trims::{
    clamp_to_domain, flatten_curve, flatten_uv, project_loop, surface_size, trimmed_surface,
};

/// NURBS geometry read from a STEP file, in millimetres and placed in its assembly.
#[derive(Debug, Clone, Default)]
pub struct StepNurbsImport {
    pub product_name: Option<String>,
    /// Length unit of the file (`"mm"`, `"in"`, ...).
    pub unit_name: String,
    /// Factor that was applied to convert the file to millimetres.
    pub length_scale_to_mm: f64,
    /// Free curves.
    pub curves: Vec<NurbsCurve>,
    /// Surfaces that are not part of a face.
    pub surfaces: Vec<NurbsSurface>,
    /// The faces of each solid or sheet of the file, oriented like the face.
    pub bodies: Vec<Vec<TrimmedNurbsSurface>>,
    /// Number of faces left out for each kind of surface that is not supported.
    pub skipped_faces: BTreeMap<String, usize>,
    /// What was read only in part, or could not be read, and why.
    pub warnings: Vec<String>,
}

type Entities = HashMap<usize, StepEntity>;

const SHAPES: [&str; 7] = [
    "MANIFOLD_SOLID_BREP",
    "BREP_WITH_VOIDS",
    "FACETED_BREP",
    "SHELL_BASED_SURFACE_MODEL",
    "FACE_BASED_SURFACE_MODEL",
    "GEOMETRIC_SET",
    "GEOMETRIC_CURVE_SET",
];

/// Kinds of surface, besides B-splines, that faces can be on.
const OTHER_SURFACES: [&str; 7] = [
    "PLANE",
    "CYLINDRICAL_SURFACE",
    "CONICAL_SURFACE",
    "SPHERICAL_SURFACE",
    "TOROIDAL_SURFACE",
    "SURFACE_OF_LINEAR_EXTRUSION",
    "SURFACE_OF_REVOLUTION",
];

#[derive(Clone, Copy, PartialEq)]
enum Leaf {
    Face,
    Surface,
    Curve,
}

fn leaf_kind(e: &StepEntity) -> Option<Leaf> {
    let has = |names: &[&str]| names.iter().any(|n| e.find_part(n).is_some());
    if has(&["ADVANCED_FACE", "FACE_SURFACE"]) {
        Some(Leaf::Face)
    } else if has(&[
        "B_SPLINE_SURFACE",
        "B_SPLINE_SURFACE_WITH_KNOTS",
        "BEZIER_SURFACE",
    ]) || has(&["QUASI_UNIFORM_SURFACE", "UNIFORM_SURFACE"])
    {
        Some(Leaf::Surface)
    } else if has(&[
        "B_SPLINE_CURVE",
        "B_SPLINE_CURVE_WITH_KNOTS",
        "BEZIER_CURVE",
    ]) || has(&["QUASI_UNIFORM_CURVE", "UNIFORM_CURVE"])
    {
        Some(Leaf::Curve)
    } else {
        None
    }
}

fn references(e: &StepEntity) -> Vec<usize> {
    let mut out = Vec::new();
    for (_, args) in e.parts() {
        args.iter().for_each(|a| a.references(&mut out));
    }
    out
}

pub(crate) struct Reader<'a> {
    pub(crate) entities: &'a Entities,
    pub(crate) scale: f64,
    /// Factor from the angles of the file to radians.
    pub(crate) angle: f64,
}

/// A face, surface or curve of a shape, and whether its shell turns it around.
type Found = (usize, Leaf, bool);

impl Reader<'_> {
    pub(crate) fn part(&self, id: usize, name: &str) -> Option<&[StepVal]> {
        self.entities.get(&id)?.find_part(name)
    }

    pub(crate) fn arg(&self, id: usize, name: &str, i: usize) -> Option<usize> {
        self.part(id, name)?.get(i)?.as_ref()
    }

    fn surface(&self, id: usize, tf: RigidTf) -> Option<NurbsSurface> {
        let point = |p| resolve_point(self.entities, p, self.scale).map(|p| tf.apply_point(p));
        bspline_surface(self.entities.get(&id)?, &point)
    }

    /// Curve in 3D, or in the parameter space of a surface, which has no unit.
    pub(crate) fn curve(&self, id: usize, tf: RigidTf, scale: f64) -> Option<NurbsCurve> {
        let point = |p| resolve_point(self.entities, p, scale).map(|p| tf.apply_point(p));
        let c = bspline_curve(self.entities.get(&id)?, &point)?;
        NurbsCurve::new(c.degree, c.knots, &c.points, &c.weights).ok()
    }

    /// Faces, surfaces and curves below an entity, without the geometry inside faces.
    fn leaves(&self, id: usize, seen: &mut HashSet<usize>, out: &mut Vec<Found>) {
        let mut stack = vec![(id, false)];
        while let Some((id, turned)) = stack.pop() {
            let Some(e) = self.entities.get(&id) else {
                continue;
            };
            if !seen.insert(id) {
                continue;
            }
            let shell = e
                .find_part("ORIENTED_CLOSED_SHELL")
                .and_then(|a| a.get(3)?.as_bool());
            let turned = turned != (shell == Some(false));
            match leaf_kind(e) {
                Some(leaf) => out.push((id, leaf, turned)),
                None => stack.extend(references(e).into_iter().rev().map(|r| (r, turned))),
            }
        }
    }

    fn vertex(&self, id: usize, tf: RigidTf) -> Option<DVec3> {
        let p = self.arg(id, "VERTEX_POINT", 1)?;
        resolve_point(self.entities, p, self.scale).map(|p| tf.apply_point(p))
    }

    /// Points along an edge curve from `a` to `b`, and the NURBS curve with the parameter range it
    /// was taken from, if it is one.
    #[allow(clippy::type_complexity)]
    fn edge_points(
        &self,
        id: usize,
        tf: RigidTf,
        (a, b): (DVec3, DVec3),
        same_sense: bool,
        tol: f64,
    ) -> Result<(Vec<DVec3>, Option<(NurbsCurve, f64, f64)>), String> {
        let e = self.entities.get(&id).ok_or("an edge has no curve")?;
        for wrapper in [
            "SURFACE_CURVE",
            "SEAM_CURVE",
            "INTERSECTION_CURVE",
            "TRIMMED_CURVE",
        ] {
            if let Some(inner) = self.arg(id, wrapper, 1) {
                return self.edge_points(inner, tf, (a, b), same_sense, tol);
            }
        }
        if e.find_part("LINE").is_some() {
            // A straight edge may still bend in the parameter space of the surface.
            let at = |i: i32| a + (b - a) * (f64::from(i) / 32.0);
            return Ok(((0..=32).map(at).collect(), None));
        }
        let closed = (a - b).length() <= 1e-3 * tol;
        for (kind, two_radii) in [("CIRCLE", false), ("ELLIPSE", true)] {
            let Some(args) = e.find_part(kind) else {
                continue;
            };
            let radius = |i: usize| {
                args.get(i)
                    .and_then(StepVal::as_f64)
                    .map(|r| r * self.scale)
            };
            let axis = args.get(1).and_then(StepVal::as_ref);
            let axis = axis.and_then(|x| resolve_axis3(self.entities, x, self.scale));
            let (Some(ax), Some(r1)) = (axis.map(|x| tf.apply_axis(x)), radius(2)) else {
                break;
            };
            let r2 = if two_radii {
                radius(3).unwrap_or(r1)
            } else {
                r1
            };
            let angle = |p: DVec3| {
                let d = p - ax.origin;
                (d.dot(ax.y_axis) / r2).atan2(d.dot(ax.x_axis) / r1)
            };
            let start = angle(a);
            let turn = (angle(b) - start).rem_euclid(TAU);
            let sweep = match (closed, same_sense) {
                (true, true) => TAU,
                (true, false) => -TAU,
                (false, true) => turn,
                (false, false) => turn - TAU,
            };
            let n = (sweep.abs() * 40.0).ceil().max(4.0) as usize;
            let at = |i: usize| {
                let t = start + sweep * i as f64 / n as f64;
                ax.origin + ax.x_axis * (r1 * t.cos()) + ax.y_axis * (r2 * t.sin())
            };
            return Ok(((0..=n).map(at).collect(), None));
        }
        if let Some(list) = e
            .find_part("POLYLINE")
            .and_then(|p| p.get(1))
            .and_then(StepVal::as_list)
        {
            let point = |v: &StepVal| resolve_point(self.entities, v.as_ref()?, self.scale);
            let pts: Option<Vec<DVec3>> = list
                .iter()
                .map(|v| point(v).map(|p| tf.apply_point(p)))
                .collect();
            let mut pts = pts.ok_or("an edge has an incomplete polyline")?;
            if !same_sense {
                pts.reverse();
            }
            return Ok((pts, None));
        }
        let Some(c) = self.curve(id, tf, self.scale) else {
            let kind = e.parts().first().map_or(String::new(), |p| p.0.to_string());
            return Err(format!("edge curve {kind} is not supported"));
        };
        let (t0, t1) = c.domain();
        let (p0, p1) = (c.evaluate(t0).point, c.evaluate(t1).point);
        let (from, to) = if same_sense { (a, b) } else { (b, a) };
        // The vertices may cut off parts of the curve.
        let at = |p: DVec3, end: f64, q: DVec3| {
            if (p - q).length() <= tol {
                end
            } else {
                c.closest_point(p).0
            }
        };
        let (r0, r1) = if closed && (p0 - p1).length() <= tol {
            if (from - p0).length() > tol {
                return Err("a closed edge starts inside its curve".into());
            }
            (t0, t1)
        } else {
            (at(from, t0, p0), at(to, t1, p1))
        };
        if r1 <= r0 {
            return Err("an edge runs against its curve".into());
        }
        let mut pts = flatten_curve(&c.sub_curve(r0, r1), 0.01 * tol);
        if !same_sense {
            pts.reverse();
        }
        Ok((pts, Some((c, r0, r1))))
    }

    /// The stored curve of an edge on the surface, if it agrees with the edge in 3D.
    fn stored_trim(
        &self,
        curve: usize,
        surface_id: usize,
        surface: &NurbsSurface,
        space: Option<&(NurbsCurve, f64, f64)>,
        pts: &[DVec3],
        tol: f64,
    ) -> Option<Vec<DVec2>> {
        let list = ["SURFACE_CURVE", "SEAM_CURVE", "INTERSECTION_CURVE"];
        let list = list
            .iter()
            .find_map(|n| self.part(curve, n))?
            .get(2)?
            .as_list()?;
        let pcurves = list.iter().filter_map(StepVal::as_ref);
        let mine: Vec<usize> = pcurves
            .filter(|&p| self.arg(p, "PCURVE", 1) == Some(surface_id))
            .collect();
        // A seam edge has two; which one applies follows from the neighbours, by projection.
        let [pcurve] = mine[..] else { return None };
        let rep = self.arg(pcurve, "PCURVE", 2)?;
        let item = self
            .part(rep, "DEFINITIONAL_REPRESENTATION")?
            .get(1)?
            .as_list()?;
        let mut flat = self.curve(item.first()?.as_ref()?, RigidTf::IDENTITY, 1.0)?;
        if let Some((c, a, b)) = space {
            let ((c0, c1), (f0, f1)) = (c.domain(), flat.domain());
            let map = |t: f64| f0 + (t - c0) / (c1 - c0) * (f1 - f0);
            flat = flat.sub_curve(map(*a), map(*b));
        }
        let mut uv = clamp_to_domain(surface, &flatten_uv(&flat, surface))?;
        let at = |p: DVec2| surface.evaluate(p.x, p.y).point;
        let (first, last) = (pts[0], pts[pts.len() - 1]);
        let near = |p: DVec2, q: DVec3| (at(p) - q).length() <= tol;
        let middle = uv[uv.len() / 2];
        let on_edge = |q: DVec3| {
            let d = |w: &[DVec3]| {
                let (o, c) = (w[0], w[1] - w[0]);
                let s = ((q - o).dot(c) / c.length_squared().max(1e-300)).clamp(0.0, 1.0);
                (q - o - c * s).length()
            };
            pts.windows(2).map(d).fold(f64::INFINITY, f64::min) <= 2.0 * tol
        };
        if !on_edge(at(middle)) {
            return None;
        }
        let closed = (first - last).length() <= tol;
        let forward = near(uv[0], first) && near(uv[uv.len() - 1], last);
        let reversed = near(uv[0], last) && near(uv[uv.len() - 1], first);
        if closed && forward {
            // Direction does not matter for a loop of one edge; otherwise compare early points.
            let quarter = |n: usize| n / 4;
            let (p, q) = (at(uv[quarter(uv.len())]), pts[quarter(pts.len())]);
            let r = pts[pts.len() - 1 - quarter(pts.len())];
            if (p - r).length() < (p - q).length() {
                uv.reverse();
            }
        } else if reversed && !forward {
            uv.reverse();
        } else if !forward {
            return None;
        }
        Some(uv)
    }

    /// Edges of a loop, each as the points along it and, where stored, its trim curve.
    fn edge_loop(
        &self,
        id: usize,
        tf: RigidTf,
        surface_id: usize,
        surface: Option<&NurbsSurface>,
        tol: f64,
    ) -> Result<(Vec<DVec3>, Option<Vec<DVec2>>), String> {
        if let Some(list) = self.part(id, "POLY_LOOP").and_then(|l| l.get(1)?.as_list()) {
            let point = |v: &StepVal| resolve_point(self.entities, v.as_ref()?, self.scale);
            let pts: Option<Vec<DVec3>> = list
                .iter()
                .map(|v| Some(tf.apply_point(point(v)?)))
                .collect();
            return Ok((pts.ok_or("a loop has an incomplete list of points")?, None));
        }
        let edges = self.part(id, "EDGE_LOOP").and_then(|l| l.get(1)?.as_list());
        let edges = edges.ok_or("a boundary is not a loop of edges")?;
        let (mut space, mut flat) = (Vec::new(), Some(Vec::new()));
        for oe in edges {
            let oe = oe.as_ref().and_then(|id| self.part(id, "ORIENTED_EDGE"));
            let edge = oe.and_then(|a| a.get(3)?.as_ref());
            let forward = oe.and_then(|a| a.get(4)?.as_bool()).unwrap_or(true);
            let ec = edge
                .and_then(|e| self.part(e, "EDGE_CURVE"))
                .ok_or("an edge is missing")?;
            let end = |i: usize| self.vertex(ec.get(i)?.as_ref()?, tf);
            let ends = end(1).zip(end(2)).ok_or("an edge has no end points")?;
            let curve = ec
                .get(3)
                .and_then(StepVal::as_ref)
                .ok_or("an edge has no curve")?;
            let same = ec.get(4).and_then(StepVal::as_bool).unwrap_or(true);
            let (mut pts, nurbs) = self.edge_points(curve, tf, ends, same, tol)?;
            let uv = surface
                .and_then(|s| self.stored_trim(curve, surface_id, s, nurbs.as_ref(), &pts, tol));
            match (&mut flat, uv) {
                (Some(f), Some(mut uv)) => {
                    if !forward {
                        uv.reverse();
                    }
                    f.extend(uv);
                }
                _ => flat = None,
            }
            if !forward {
                pts.reverse();
            }
            space.extend(pts);
        }
        Ok((space, flat))
    }

    fn face(&self, id: usize, tf: RigidTf, turned: bool) -> Result<TrimmedNurbsSurface, String> {
        let args = self
            .part(id, "ADVANCED_FACE")
            .or_else(|| self.part(id, "FACE_SURFACE"));
        let args = args.ok_or("not a face")?;
        let surface_id = args.get(2).and_then(StepVal::as_ref).ok_or("no surface")?;
        let bounds = args
            .get(1)
            .and_then(StepVal::as_list)
            .ok_or("no boundary")?;
        let mut loops = Vec::new();
        for b in bounds {
            let b = b.as_ref().ok_or("no boundary")?;
            let outer = self.part(b, "FACE_OUTER_BOUND");
            let bound = outer
                .or_else(|| self.part(b, "FACE_BOUND"))
                .ok_or("no boundary")?;
            let l = bound
                .get(1)
                .and_then(StepVal::as_ref)
                .ok_or("no boundary")?;
            loops.push((
                outer.is_some(),
                l,
                bound.get(2).and_then(StepVal::as_bool) != Some(false),
            ));
        }
        let same_sense = args.get(3).and_then(StepVal::as_bool) != Some(false);
        let vertex_loop = |l: usize| self.part(l, "VERTEX_LOOP").is_some();
        let plane = self.arg(surface_id, "PLANE", 1);
        // Loops in space are enough for planes and for surfaces that are not stored as NURBS.
        let space_loops = |keep_plane: bool| {
            let mut all: Vec<Vec<DVec3>> = Vec::new();
            for &(outer, l, forward) in loops.iter().filter(|l| !vertex_loop(l.1)) {
                // The size of the face is not known yet; take it from the vertices of the loop.
                let (rough, _) = self.edge_loop(l, tf, surface_id, None, 1e-3)?;
                let d = |p: &DVec3| (*p - rough[0]).length();
                let size = rough.iter().map(d).fold(0.0, f64::max);
                let (mut pts, _) =
                    self.edge_loop(l, tf, surface_id, None, (1e-3 * size).max(1e-9))?;
                if !forward && !keep_plane {
                    pts.reverse();
                }
                let at = if outer && !keep_plane { 0 } else { all.len() };
                all.insert(at, pts);
            }
            Ok::<_, String>(all)
        };
        let stored = self.surface(surface_id, tf);
        if plane.is_none() && stored.is_none() {
            let round = self.round_face(surface_id, tf, &space_loops(false)?, same_sense);
            if let Some(t) = round {
                return t.map(|t| {
                    if same_sense != turned {
                        t
                    } else {
                        t.reversed()
                    }
                });
            }
        }
        let (surface, flat_loops) = if let Some(ax) = plane {
            let ax = resolve_axis3(self.entities, ax, self.scale).ok_or("a plane has no axes")?;
            let ax = tf.apply_axis(ax);
            let uv = |p: &DVec3| {
                DVec2::new(
                    (*p - ax.origin).dot(ax.x_axis),
                    (*p - ax.origin).dot(ax.y_axis),
                )
            };
            let flat = space_loops(true)?;
            let flat: Vec<Vec<DVec2>> = flat.iter().map(|l| l.iter().map(uv).collect()).collect();
            let range = |f: fn(&DVec2) -> f64| {
                let all = flat.iter().flatten().map(f);
                all.fold((f64::INFINITY, f64::NEG_INFINITY), |(a, b), x| {
                    (a.min(x), b.max(x))
                })
            };
            let (ru, rv) = (range(|p| p.x), range(|p| p.y));
            let s = NurbsSurface::plane(ax.origin, ax.x_axis, ax.y_axis, ru, rv);
            (s.map_err(|e| e.to_string())?, flat)
        } else {
            let s = match stored {
                Some(s) => s,
                None => self
                    .swept(surface_id, tf, &space_loops(true)?.concat())
                    .ok_or("its surface cannot be read")?,
            };
            let tol = 1e-3 * surface_size(&s);
            let mut flat = Vec::new();
            for &(_, l, _) in &loops {
                if vertex_loop(l) {
                    // A single point is no boundary: the face ends where the surface does.
                    continue;
                }
                let (pts, uv) = self.edge_loop(l, tf, surface_id, Some(&s), tol)?;
                let uv = match uv {
                    Some(uv) => uv,
                    None => project_loop(&s, &pts, tol)
                        .ok_or("a boundary does not project onto its surface")?,
                };
                flat.push(uv);
            }
            (s, flat)
        };
        let t = if flat_loops.is_empty() {
            TrimmedNurbsSurface::untrimmed(surface)
        } else {
            let marked = (loops.len() == flat_loops.len()).then(|| loops.iter().position(|l| l.0));
            let mut inner = flat_loops;
            let outer = marked.flatten().map(|i| inner.remove(i));
            trimmed_surface(surface, outer, inner).map_err(|e| e.to_string())?
        };
        Ok(if same_sense != turned {
            t
        } else {
            t.reversed()
        })
    }
}

/// Reads the NURBS curves, surfaces and trimmed faces of a STEP file, converted to millimetres and
/// placed in the assembly.
pub fn import_step_nurbs(step_text: &str) -> Result<StepNurbsImport, StepImportError> {
    let data = find_data_section(step_text).ok_or(StepImportError::MissingDataSection)?;
    let (entities, _) = Parser::new(data).parse_data_entities()?;
    let mut ids: Vec<usize> = entities.keys().copied().collect();
    ids.sort_unstable();
    let units = detect_step_units(&entities, &ids);
    let reader = Reader {
        entities: &entities,
        scale: units.length_scale_to_mm,
        angle: units.angle_to_rad,
    };
    let placements = collect_assembly_item_placements(&entities, &ids, reader.scale);

    // Shapes of the model, then geometry that stands on its own.
    let mut seen = HashSet::new();
    let mut found: Vec<(usize, Vec<Found>)> = Vec::new();
    for &id in &ids {
        if SHAPES.iter().any(|n| entities[&id].find_part(n).is_some()) {
            // A face may be shared between shapes, so each shape looks for itself.
            let (mut own, mut leaves) = (HashSet::new(), Vec::new());
            reader.leaves(id, &mut own, &mut leaves);
            seen.extend(own);
            found.push((id, leaves));
        }
    }
    let describes = [
        "REPRESENTATION",
        "STYLED_ITEM",
        "PRESENTATION",
        "LAYER",
        "ANNOTATION",
    ];
    let mut owned = HashSet::new();
    for &id in &ids {
        let parts = entities[&id].parts();
        let only_describes = parts.iter().any(|(n, _)| {
            *n != "DEFINITIONAL_REPRESENTATION"
                && !n.ends_with("REPRESENTATION_ITEM")
                && describes.iter().any(|d| n.contains(d))
        });
        if !only_describes {
            owned.extend(references(&entities[&id]));
        }
    }
    for &id in ids
        .iter()
        .filter(|id| !seen.contains(id) && !owned.contains(id))
    {
        if let Some(leaf) = leaf_kind(&entities[&id]) {
            found.push((id, vec![(id, leaf, false)]));
        }
    }

    let mut out = StepNurbsImport {
        unit_name: units.unit_name.clone(),
        length_scale_to_mm: units.length_scale_to_mm,
        ..StepNurbsImport::default()
    };
    let names = ids
        .iter()
        .filter_map(|id| entities[id].find_part("PRODUCT")?.first()?.as_str());
    out.product_name = names.map(str::to_string).find(|n| !n.is_empty());
    for (shape, leaves) in found {
        let placed = placements.get(&shape).filter(|p| !p.is_empty());
        for &tf in placed.map_or(&[RigidTf::IDENTITY][..], Vec::as_slice) {
            let mut body = Vec::new();
            for &(id, leaf, turned) in &leaves {
                let read = match leaf {
                    Leaf::Surface => reader.surface(id, tf).map(|s| out.surfaces.push(s)),
                    Leaf::Curve => reader
                        .curve(id, tf, reader.scale)
                        .map(|c| out.curves.push(c)),
                    Leaf::Face => {
                        let on = ["ADVANCED_FACE", "FACE_SURFACE"];
                        let on = on.iter().find_map(|n| reader.arg(id, n, 2));
                        let kind = on.and_then(|s| entities.get(&s)).filter(|s| {
                            leaf_kind(s) != Some(Leaf::Surface)
                                && !OTHER_SURFACES.iter().any(|n| s.find_part(n).is_some())
                        });
                        if let Some(kind) = kind {
                            let name = kind.parts().first().map_or("", |p| p.0).to_string();
                            *out.skipped_faces.entry(name).or_insert(0) += 1;
                            continue;
                        }
                        match reader.face(id, tf, turned) {
                            Ok(t) => body.push(t),
                            Err(why) => {
                                // Better the whole surface than a hole in the model.
                                let whole = on.and_then(|s| reader.surface(s, tf));
                                let what = if whole.is_some() {
                                    "read untrimmed"
                                } else {
                                    "not read"
                                };
                                out.surfaces.extend(whole);
                                out.warnings.push(format!("face #{id} {what}: {why}"));
                            }
                        }
                        Some(())
                    }
                };
                if read.is_none() {
                    out.warnings
                        .push(format!("#{id} is not valid NURBS geometry"));
                }
            }
            if !body.is_empty() {
                out.bodies.push(body);
            }
        }
    }
    Ok(out)
}
