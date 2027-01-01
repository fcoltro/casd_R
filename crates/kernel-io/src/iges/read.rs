//! Reading IGES files.

use std::collections::{BTreeMap, HashMap, HashSet};

use kernel_geom::{Axis3, NurbsCurve, NurbsSurface, TrimmedNurbsSurface};
use kernel_math::{DVec2, DVec3};

use crate::iges::cards::{parse_global, split_parameters};
use crate::iges::error::IgesError;
use crate::trims::{
    clamp_to_domain, flatten_curve, flatten_uv, project_loop, surface_size, trimmed_surface,
};

/// NURBS geometry read from an IGES file, in millimetres.
#[derive(Debug, Clone, Default)]
pub struct IgesImportResult {
    /// Free curves: type 126, and lines (110), arcs (100) and the parts of composites (102).
    pub curves: Vec<NurbsCurve>,
    /// Surfaces (128) that no trimmed surface uses.
    pub surfaces: Vec<NurbsSurface>,
    /// Trimmed surfaces (144).
    pub trimmed: Vec<TrimmedNurbsSurface>,
    /// Number of entities of each type that were not read.
    pub skipped: BTreeMap<usize, usize>,
    /// What was read only in part, or could not be read, and why.
    pub warnings: Vec<String>,
}

struct IgesEntity {
    kind: usize,
    form: usize,
    transform: usize,
    params: Vec<String>,
}

/// Affine map of a transformation matrix entity (124).
#[derive(Clone, Copy)]
struct Affine {
    cols: [DVec3; 3],
    shift: DVec3,
}

impl Affine {
    const IDENTITY: Self = Self {
        cols: [DVec3::X, DVec3::Y, DVec3::Z],
        shift: DVec3::ZERO,
    };

    fn vector(&self, v: DVec3) -> DVec3 {
        self.cols[0] * v.x + self.cols[1] * v.y + self.cols[2] * v.z
    }

    fn point(&self, p: DVec3) -> DVec3 {
        self.vector(p) + self.shift
    }
}

/// Parameters of one entity, by position.
struct Params<'a>(&'a IgesEntity);

impl Params<'_> {
    /// A number; omitted parameters are zero.
    fn num(&self, i: usize) -> Result<f64, String> {
        let text = self
            .0
            .params
            .get(i)
            .ok_or_else(|| format!("parameter {i} is missing"))?;
        if text.is_empty() {
            return Ok(0.0);
        }
        let v = text
            .replace(['D', 'd'], "E")
            .parse::<f64>()
            .ok()
            .filter(|v| v.is_finite());
        v.ok_or_else(|| format!("parameter {i} is not a number"))
    }

    fn int(&self, i: usize) -> Result<usize, String> {
        let v = self.num(i)?;
        let whole = v >= 0.0 && v.fract() == 0.0 && v < 1e9;
        whole
            .then_some(v as usize)
            .ok_or_else(|| format!("parameter {i} is not a count"))
    }

    fn nums(&self, at: usize, n: usize) -> Result<Vec<f64>, String> {
        // Checked first, so that a corrupt count cannot ask for a huge allocation.
        if self.0.params.len() < at.saturating_add(n) {
            return Err(format!("{n} numbers expected from parameter {at}"));
        }
        (at..at + n).map(|i| self.num(i)).collect()
    }

    fn points(&self, at: usize, n: usize) -> Result<Vec<DVec3>, String> {
        let v = self.nums(at, n.saturating_mul(3))?;
        Ok(v.as_chunks::<3>()
            .0
            .iter()
            .map(|c| DVec3::new(c[0], c[1], c[2]))
            .collect())
    }
}

struct IgesFile {
    entities: BTreeMap<usize, IgesEntity>,
    scale: f64,
}

/// Curves and surfaces that are parts of an entity, rather than objects of the model.
type Used = HashSet<usize>;

impl IgesFile {
    fn get(&self, id: usize) -> Result<&IgesEntity, String> {
        self.entities
            .get(&id)
            .ok_or_else(|| format!("entity D{id} does not exist"))
    }

    fn placement(&self, id: usize, depth: u32) -> Result<Affine, String> {
        if id == 0 {
            return Ok(Affine::IDENTITY);
        }
        let e = self.get(id)?;
        if e.kind != 124 || depth == 0 {
            return Err(format!("D{id} is not a usable transformation matrix"));
        }
        let m = Params(e).nums(1, 12)?;
        let col = |i: usize| DVec3::new(m[i], m[i + 4], m[i + 8]);
        let outer = self.placement(e.transform, depth - 1)?;
        Ok(Affine {
            cols: [0, 1, 2].map(|i| outer.vector(col(i))),
            shift: outer.point(col(3)),
        })
    }

    fn surface(&self, id: usize) -> Result<NurbsSurface, String> {
        let e = self.get(id)?;
        if e.kind != 128 {
            return Err(format!("surface type {} is not a NURBS surface", e.kind));
        }
        let p = Params(e);
        let (nu, nv) = (p.int(1)? + 1, p.int(2)? + 1);
        let (du, dv) = (p.int(3)?, p.int(4)?);
        let (ku, kv, n) = (nu + du + 1, nv + dv + 1, nu.saturating_mul(nv));
        let knots_u = p.nums(10, ku)?;
        let knots_v = p.nums(10 + ku, kv)?;
        let at = 10 + ku + kv;
        let (w, pts) = (p.nums(at, n)?, p.points(at + n, n)?);
        let place = self.placement(e.transform, 8)?;
        let order = || (0..nu).flat_map(|i| (0..nv).map(move |j| j * nu + i));
        let points: Vec<DVec3> = order().map(|k| place.point(pts[k]) * self.scale).collect();
        let weights: Vec<f64> = order().map(|k| w[k]).collect();
        let s = NurbsSurface::new(du, dv, knots_u, knots_v, nu, nv, &points, &weights)
            .map_err(|e| e.to_string())?;
        // The entity may use only a part of its knot range.
        let Ok(r) = p.nums(at + 4 * n, 4) else {
            return Ok(s);
        };
        let valid = r[1] > r[0] && r[3] > r[2];
        Ok(if valid {
            s.sub_patch(r[0], r[1], r[2], r[3])
        } else {
            s
        })
    }

    /// The curve as consecutive NURBS pieces. `model` is false for curves in parameter space,
    /// which have no unit of length.
    fn curves(&self, id: usize, model: bool, depth: u32) -> Result<Vec<NurbsCurve>, String> {
        let e = self.get(id)?;
        let p = Params(e);
        let place = self.placement(e.transform, 8)?;
        let scale = if model { self.scale } else { 1.0 };
        let fix = |q: DVec3| place.point(q) * scale;
        let (curve, range) = match e.kind {
            102 if depth > 0 => {
                let mut out = Vec::new();
                for i in 0..p.int(1)? {
                    out.extend(self.curves(p.int(2 + i)?, model, depth - 1)?);
                }
                if e.transform != 0 {
                    return Err("a transformed composite curve is not supported".into());
                }
                return Ok(out);
            }
            100 => {
                let v = p.nums(1, 7)?;
                let c = DVec2::new(v[1], v[2]);
                let (a, b) = (DVec2::new(v[3], v[4]) - c, DVec2::new(v[5], v[6]) - c);
                let start = a.y.atan2(a.x);
                let mut sweep = (b.y.atan2(b.x) - start).rem_euclid(std::f64::consts::TAU);
                if sweep < 1e-9 {
                    sweep = std::f64::consts::TAU;
                }
                let frame = Axis3 {
                    origin: DVec3::new(c.x, c.y, v[0]),
                    x_axis: DVec3::X,
                    y_axis: DVec3::Y,
                    z_axis: DVec3::Z,
                };
                let arc = NurbsCurve::arc(frame, a.length(), start, sweep);
                let arc = arc.map_err(|e| e.to_string())?;
                let hom = arc.control_points_hom();
                let pts: Vec<DVec3> = hom.iter().map(|h| fix(h.truncate() / h.w)).collect();
                let w: Vec<f64> = hom.iter().map(|h| h.w).collect();
                (NurbsCurve::new(2, arc.knots().to_vec(), &pts, &w), None)
            }
            110 if e.form == 0 => {
                let q = p.points(1, 2)?;
                (NurbsCurve::line(fix(q[0]), fix(q[1])), None)
            }
            126 => {
                let (n, deg) = (p.int(1)? + 1, p.int(2)?);
                let k = n + deg + 1;
                let (knots, w) = (p.nums(7, k)?, p.nums(7 + k, n)?);
                let pts: Vec<DVec3> = p.points(7 + k + n, n)?.into_iter().map(fix).collect();
                let range = p.nums(7 + k + 4 * n, 2).ok().filter(|r| r[1] > r[0]);
                (NurbsCurve::new(deg, knots, &pts, &w), range)
            }
            k => return Err(format!("curve type {k} is not supported")),
        };
        let c = curve.map_err(|e| e.to_string())?;
        Ok(vec![match range {
            Some(r) => c.sub_curve(r[0], r[1]),
            None => c,
        }])
    }

    /// Trim loop of a curve on surface (142).
    fn trim_loop(&self, id: usize, s: &NurbsSurface) -> Result<Vec<DVec2>, String> {
        let e = self.get(id)?;
        if e.kind != 142 {
            return Err(format!("trim curve type {} is not supported", e.kind));
        }
        let p = Params(e);
        let on_surface = p.int(3).and_then(|c| {
            let parts = self.curves(c, false, 8)?;
            let uv: Vec<DVec2> = parts.iter().flat_map(|c| flatten_uv(c, s)).collect();
            clamp_to_domain(s, &uv).ok_or_else(|| "trim curve leaves the surface domain".into())
        });
        on_surface.or_else(|why: String| {
            let size = surface_size(s);
            let parts = self
                .curves(p.int(4)?, true, 8)
                .map_err(|e| format!("{why}; {e}"))?;
            let pts: Vec<DVec3> = parts
                .iter()
                .flat_map(|c| flatten_curve(c, 1e-5 * size))
                .collect();
            project_loop(s, &pts, 1e-3 * size)
                .ok_or_else(|| format!("{why}; its 3D curve does not project onto the surface"))
        })
    }

    fn trimmed(&self, e: &IgesEntity) -> Result<TrimmedNurbsSurface, String> {
        let p = Params(e);
        let s = self.surface(p.int(1)?)?;
        let holes = (0..p.int(3)?).map(|i| self.trim_loop(p.int(5 + i)?, &s));
        let holes = holes.collect::<Result<Vec<_>, _>>()?;
        // A zero flag means that the outer boundary is the edge of the surface.
        let outer = match p.int(2)? {
            0 => {
                TrimmedNurbsSurface::untrimmed(s.clone())
                    .outer_loop
                    .points_uv
            }
            _ => self.trim_loop(p.int(4)?, &s)?,
        };
        trimmed_surface(s, Some(outer), holes).map_err(|e| e.to_string())
    }

    /// Everything below an entity that is one of its parts.
    fn mark_parts(&self, id: usize, used: &mut Used) {
        let Some(e) = self.entities.get(&id) else {
            return;
        };
        let p = Params(e);
        let list = |from: usize, n: Result<usize, String>| {
            (from..from + n.unwrap_or(0).min(e.params.len())).filter_map(|i| p.int(i).ok())
        };
        let parts: Vec<usize> = match e.kind {
            102 => list(2, p.int(1)).collect(),
            // The surface under a free curve on surface stays a surface of the model.
            142 => list(3, Ok(2)).collect(),
            144 => list(1, Ok(1))
                .chain(list(4, p.int(3).map(|n| n + 1)))
                .collect(),
            _ => return,
        };
        for part in parts {
            if used.insert(part) {
                self.mark_parts(part, used);
            }
        }
    }
}

/// Reads the NURBS curves, surfaces and trimmed surfaces of an IGES file, converted to millimetres.
///
/// Entities that cannot be read are left out and reported in the result. It is an error only if
/// the text is not IGES, or if it holds NURBS entities and none of them can be read.
pub fn import_iges_file(iges_text: &str) -> Result<IgesImportResult, IgesError> {
    let (mut global, mut directory) = (String::new(), Vec::new());
    let mut data: HashMap<usize, String> = HashMap::new();
    for line in iges_text.lines() {
        let chars: Vec<char> = line.chars().collect();
        let Some(&letter) = chars.get(72) else {
            continue;
        };
        let text = |a: usize, b: usize| chars[a..b.min(chars.len())].iter().collect::<String>();
        match letter {
            'G' => global.push_str(&text(0, 72)),
            'D' => directory.push(text(0, 72)),
            'P' => {
                let seq = text(73, 80).trim().parse().unwrap_or(data.len() + 1);
                data.insert(seq, text(0, 64));
            }
            _ => {}
        }
    }
    if directory.is_empty() || data.is_empty() {
        return Err(IgesError::InvalidFormat(
            "no directory or parameter section".into(),
        ));
    }
    let (delim, end, scale) = parse_global(&global);
    let mut res = IgesImportResult::default();
    let scale = scale.unwrap_or_else(|why| {
        res.warnings.push(why);
        1.0
    });
    let mut file = IgesFile {
        entities: BTreeMap::new(),
        scale,
    };
    for (i, pair) in directory.as_chunks::<2>().0.iter().enumerate() {
        let field = |line: usize, k: usize| {
            pair[line]
                .get(8 * k..8 * k + 8)
                .and_then(|t| t.trim().parse::<usize>().ok())
        };
        let (Some(kind), Some(start)) = (field(0, 0), field(0, 1)) else {
            continue;
        };
        let cards = start..start.saturating_add(field(1, 3).unwrap_or(1).clamp(1, data.len()));
        let text: String = cards
            .filter_map(|s| data.get(&s).map(String::as_str))
            .collect();
        let entity = IgesEntity {
            kind,
            form: field(1, 4).unwrap_or(0),
            transform: field(0, 6).unwrap_or(0),
            params: split_parameters(&text, delim, end),
        };
        file.entities.insert(2 * i + 1, entity);
    }

    let mut used = Used::new();
    for (&id, e) in file.entities.iter().filter(|(_, e)| e.kind == 144) {
        match file.trimmed(e) {
            Ok(t) => {
                res.trimmed.push(t);
                file.mark_parts(id, &mut used);
            }
            Err(why) => {
                file.mark_parts(id, &mut used);
                // Better the whole surface than a hole in the model.
                match Params(e).int(1).and_then(|s| file.surface(s)) {
                    Ok(s) => {
                        res.surfaces.push(s);
                        res.warnings
                            .push(format!("D{id}: read without its trim curves: {why}"));
                    }
                    Err(_) => res
                        .warnings
                        .push(format!("D{id}: trimmed surface not read: {why}")),
                }
            }
        }
    }
    for id in file
        .entities
        .keys()
        .filter(|id| matches!(file.entities[id].kind, 102 | 142))
    {
        file.mark_parts(*id, &mut used);
    }
    for (&id, e) in file.entities.iter().filter(|(id, _)| !used.contains(id)) {
        let read = match e.kind {
            128 => file.surface(id).map(|s| res.surfaces.push(s)),
            100 | 102 | 110 | 126 => file.curves(id, true, 8).map(|c| res.curves.extend(c)),
            // Structure, and entities that carry no geometry of their own.
            0 | 124 | 142 | 144 | 308 | 314 | 402 | 406 | 408 => Ok(()),
            k => {
                *res.skipped.entry(k).or_insert(0) += 1;
                Ok(())
            }
        };
        if let Err(why) = read {
            res.warnings
                .push(format!("D{id}: type {} not read: {why}", e.kind));
        }
    }
    // A subfigure instance repeats geometry elsewhere, which this reader does not do.
    let instances = file.entities.values().filter(|e| e.kind == 408).count();
    if instances > 0 {
        res.skipped.insert(408, instances);
    }
    let empty = res.surfaces.is_empty() && res.trimmed.is_empty() && res.curves.is_empty();
    match res.warnings.iter().find(|w| w.starts_with('D')) {
        Some(why) if empty => Err(IgesError::InvalidGeometry(why.clone())),
        _ => Ok(res),
    }
}

#[cfg(test)]
mod tests {
    use kernel_geom::BezierSurface;

    use super::*;
    use crate::iges::write::export_nurbs_model_iges;
    use crate::trims::NurbsModelRef;
    use kernel_geom::ParametricCurve;
    use kernel_geom::ParametricSurface;

    #[test]
    fn iges_53_round_trip_preserves_rational_nurbs_surfaces_and_curves_strict_80_col() {
        let mut grid = Vec::new();
        for i in 0..=3 {
            for j in 0..=2 {
                grid.push(DVec3::new(i as f64, j as f64, 0.25 * ((i * j) as f64)));
            }
        }
        let mut surf = BezierSurface::new(3, 2, grid).unwrap().to_nurbs();
        // Give an interior control point a non-unit rational weight to test full rational Type 128!
        let mut h = surf.cp_hom(1, 1);
        h = kernel_math::DVec4::new(h.x * 1.4, h.y * 1.4, h.z * 1.4, 1.4);
        let nv = surf.nv();
        surf.control_points_hom_mut()[nv + 1] = h;

        let w = std::f64::consts::FRAC_1_SQRT_2;
        let arc = NurbsCurve::new(
            2,
            vec![0.0, 0.0, 0.0, 1.0, 1.0, 1.0],
            &[
                DVec3::new(2.0, 0.0, 0.0),
                DVec3::new(2.0, 2.0, 0.0),
                DVec3::new(0.0, 2.0, 0.0),
            ],
            &[1.0, w, 1.0],
        )
        .unwrap();

        let iges = export_nurbs_model_iges(
            "class_a_part",
            &NurbsModelRef {
                surfaces: &[&surf],
                curves: &[&arc],
                ..Default::default()
            },
        );
        // Every card line MUST be strictly 80 ASCII characters!
        for line in iges.lines() {
            assert_eq!(line.len(), 80, "IGES card violates 80-col spec: '{line}'");
        }

        let imp = import_iges_file(&iges).expect("IGES 5.3 import succeeds");
        assert_eq!(imp.surfaces.len(), 1);
        assert_eq!(imp.curves.len(), 1);
        assert!(
            (imp.surfaces[0].evaluate(0.4, 0.6).point - surf.evaluate(0.4, 0.6).point).length()
                < 1e-11
        );
        assert!((imp.curves[0].evaluate(0.5).point - arc.evaluate(0.5).point).length() < 1e-11);
    }
}
