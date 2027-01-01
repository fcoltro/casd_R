//! IGES 5.3 for pure NURBS models: curves (`126`), surfaces (`128`), curves on surfaces (`142`) and
//! trimmed surfaces (`144`).

use std::collections::{BTreeMap, HashMap, HashSet};
use std::fmt;

use kernel_geom::{
    Axis3, NurbsCurve, NurbsSurface, ParametricCurve, ParametricSurface, TrimmedNurbsSurface,
};
use kernel_math::{DVec2, DVec3};

use crate::nurbs_trim::{
    NurbsModelRef, boundary_curves, clamp_to_domain, flatten_curve, flatten_uv, project_loop,
    surface_size, trimmed_surface,
};
use crate::step_writer::real;

/// Error returned while parsing an IGES 5.3 fixed-80-column ASCII exchange file.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum IgesError {
    InvalidFormat(String),
    InvalidGeometry(String),
}

impl fmt::Display for IgesError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::InvalidFormat(m) => write!(f, "IGES format error: {m}"),
            Self::InvalidGeometry(m) => write!(f, "IGES geometry error: {m}"),
        }
    }
}

impl std::error::Error for IgesError {}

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

fn format_iges_card(payload: &str, section: char, seq: usize) -> String {
    let mut s = String::with_capacity(81);
    let trimmed = if payload.len() > 72 {
        &payload[..72]
    } else {
        payload
    };
    s.push_str(trimmed);
    for _ in trimmed.len()..72 {
        s.push(' ');
    }
    s.push(section);
    s.push_str(&format!("{seq:>7}\n"));
    s
}

fn format_param_card(payload: &str, de_ptr: usize, seq: usize) -> String {
    // IGES 5.3 Parameter Data cards: cols 1..=64 data, col 65 space, cols 66..=72 DE pointer, col 73 'P', cols 74..=80 seq
    let mut s = String::with_capacity(81);
    let trimmed = if payload.len() > 64 {
        &payload[..64]
    } else {
        payload
    };
    s.push_str(trimmed);
    for _ in trimmed.len()..64 {
        s.push(' ');
    }
    s.push(' ');
    s.push_str(&format!("{de_ptr:>7}P{seq:>7}\n"));
    s
}

fn pack_tokens_to_param_cards(tokens: &[String], de_ptr: usize, p_seq: &mut usize) -> (String, usize) {
    let mut out = String::new();
    let mut cur = String::new();
    let mut line_count = 0usize;

    for (i, tok) in tokens.iter().enumerate() {
        let delim = if i + 1 == tokens.len() { ';' } else { ',' };
        let piece_len = tok.len() + 1;
        if !cur.is_empty() && cur.len() + piece_len > 64 {
            *p_seq += 1;
            out.push_str(&format_param_card(&cur, de_ptr, *p_seq));
            line_count += 1;
            cur.clear();
        }
        cur.push_str(tok);
        cur.push(delim);
    }
    if !cur.is_empty() {
        *p_seq += 1;
        out.push_str(&format_param_card(&cur, de_ptr, *p_seq));
        line_count += 1;
    }
    (out, line_count)
}

/// One entity of a file being written: its directory entry and parameters.
#[derive(Default)]
struct IgesWriter {
    d_sec: String,
    p_sec: String,
    d_seq: usize,
    p_seq: usize,
}

/// Directory status: independent, used by another entity, or a curve in parameter space.
const FREE: &str = "00000000";
const PART: &str = "00010000";
const PARAMETRIC: &str = "00010500";

impl IgesWriter {
    /// Writes an entity and returns its directory pointer.
    fn entity(&mut self, kind: usize, status: &str, label: &str, tokens: &[String]) -> usize {
        let pointer = self.d_seq + 1;
        let start = self.p_seq + 1;
        let (cards, count) = pack_tokens_to_param_cards(tokens, pointer, &mut self.p_seq);
        self.p_sec.push_str(&cards);
        let z = 0;
        let l1 = format!("{kind:>8}{start:>8}{z:>8}{z:>8}{z:>8}{z:>8}{z:>8}{z:>8}{status}");
        let l2 = format!("{kind:>8}{z:>8}{z:>8}{count:>8}{z:>8}{:>16}{label:>8.8}{z:>8}", "");
        for l in [l1, l2] {
            self.d_seq += 1;
            self.d_sec.push_str(&format_iges_card(&l, 'D', self.d_seq));
        }
        pointer
    }

    fn surface(&mut self, s: &NurbsSurface, status: &str, label: &str) -> usize {
        let (nu, nv) = (s.nu(), s.nv());
        let same = |a: DVec3, b: DVec3| (a - b).length() < 1e-9 * surface_size(s);
        let point = |i: usize, j: usize| s.cp_hom(i, j).truncate() / s.cp_hom(i, j).w;
        let closed_u = (0..nv).all(|j| same(point(0, j), point(nu - 1, j)));
        let closed_v = (0..nu).all(|i| same(point(i, 0), point(i, nv - 1)));
        let w0 = s.cp_hom(0, 0).w;
        let polynomial = s.control_points_hom().iter().all(|h| h.w == w0);
        let mut t = vec![128, nu - 1, nv - 1, s.deg_u(), s.deg_v()];
        t.extend([closed_u, closed_v, polynomial, false, false].map(usize::from));
        let mut t: Vec<String> = t.iter().map(usize::to_string).collect();
        t.extend(s.knots_u().iter().chain(s.knots_v()).map(|&k| real(k)));
        // The first index runs fastest.
        let order = || (0..nv).flat_map(|j| (0..nu).map(move |i| (i, j)));
        t.extend(order().map(|(i, j)| real(s.cp_hom(i, j).w)));
        t.extend(order().map(|(i, j)| point(i, j)).flat_map(|p| [p.x, p.y, p.z].map(real)));
        let ((u0, u1), (v0, v1)) = (s.domain_u(), s.domain_v());
        t.extend([u0, u1, v0, v1].map(real));
        self.entity(128, status, label, &t)
    }

    fn curve(&mut self, c: &NurbsCurve, status: &str, label: &str) -> usize {
        let hom = c.control_points_hom();
        let pts: Vec<DVec3> = hom.iter().map(|h| h.truncate() / h.w).collect();
        let size = pts.iter().map(|&p| (p - pts[0]).length()).fold(0.0, f64::max);
        let closed = (pts[0] - pts[pts.len() - 1]).length() < 1e-9 * size;
        let polynomial = hom.iter().all(|h| h.w == hom[0].w);
        let normal = plane_normal(&pts, 1e-9 * size);
        let mut t = vec![126, hom.len() - 1, c.degree()];
        t.extend([normal.is_some(), closed, polynomial, false].map(usize::from));
        let mut t: Vec<String> = t.iter().map(usize::to_string).collect();
        t.extend(c.knots().iter().map(|&k| real(k)));
        t.extend(hom.iter().map(|h| real(h.w)));
        t.extend(pts.iter().flat_map(|p| [p.x, p.y, p.z].map(real)));
        let (a, b) = c.domain();
        let n = normal.unwrap_or(DVec3::ZERO);
        t.extend([a, b, n.x, n.y, n.z].map(real));
        self.entity(126, status, label, &t)
    }

    fn trimmed(&mut self, t: &TrimmedNurbsSurface, label: &str) -> usize {
        let surface = self.surface(&t.surface, PART, label);
        let mut loops = Vec::new();
        for l in std::iter::once(&t.outer_loop).chain(&t.inner_loops) {
            let mut uv = l.points_uv.clone();
            uv.push(uv[0]);
            // Only a loop that is a single point in space has no boundary curve.
            let Some(b) = boundary_curves(&t.surface, &uv) else { continue };
            let on_surface = self.curve(&b.uv, PARAMETRIC, "TRIM2D");
            let space = self.curve(&b.space, PART, "TRIM3D");
            // Created by projection (1); the curve on the surface is preferred (1).
            let p = [142, 1, surface, on_surface, space, 1].map(|x| x.to_string());
            loops.push(self.entity(142, PART, "CURVONS", &p));
        }
        let mut p = vec![144, surface, 1, loops.len() - 1];
        p.extend(loops);
        let p: Vec<String> = p.iter().map(usize::to_string).collect();
        self.entity(144, FREE, label, &p)
    }
}

/// Unit normal of the plane that holds all points, if there is one. Straight lines get any normal.
fn plane_normal(pts: &[DVec3], tol: f64) -> Option<DVec3> {
    let far = |f: &dyn Fn(DVec3) -> f64| {
        let best = pts.iter().copied().max_by(|a, b| f(*a).total_cmp(&f(*b)))?;
        (f(best) > tol).then_some(best)
    };
    let a = far(&|p| (p - pts[0]).length())? - pts[0];
    let a = a.normalize();
    let side = |p: DVec3| (p - pts[0]) - a * (p - pts[0]).dot(a);
    let n = match far(&|p| side(p).length()) {
        Some(b) => a.cross(side(b)).normalize(),
        None if a.x.abs() < 0.9 => a.cross(DVec3::X).normalize(),
        None => a.cross(DVec3::Y).normalize(),
    };
    pts.iter().all(|&p| (p - pts[0]).dot(n).abs() <= tol).then_some(n)
}

/// Exports untrimmed surfaces (type 128) and curves (type 126) as IGES 5.3.
pub fn export_nurbs_iges(
    model_name: &str,
    surfaces: &[&NurbsSurface],
    curves: &[&NurbsCurve],
) -> String {
    let trimmed = &[];
    export_nurbs_model_iges(model_name, &NurbsModelRef { surfaces, trimmed, curves })
}

/// Exports a pure NURBS model, including trimmed surfaces (type 144), as IGES 5.3 in millimetres.
///
/// Numbers are written in full, so control points, weights, knots and trim loops read back exactly.
pub fn export_nurbs_model_iges(model_name: &str, model: &NurbsModelRef<'_>) -> String {
    let ascii = |c: char| if c.is_ascii_graphic() || c == ' ' { c } else { '_' };
    let name: String = model_name.chars().map(ascii).collect();
    let hollerith = |s: &str| format!("{}H{}", s.len(), s);
    let global = format!(
        "1H,,1H;,{},{},{},{},32,38,6,308,15,{},1.0,2,2HMM,1,0.0,15H20261206.120000,1.0E-8,1.0E6,6HAether,6HAether,11,0;",
        hollerith(&name),
        hollerith(&format!("{name}.igs")),
        hollerith("AetherKernel"),
        hollerith("AetherKernel-IGES-5.3"),
        hollerith(&name),
    );
    let section = |text: &str, letter: char| -> (String, usize) {
        let chunks = text.as_bytes().chunks(72).map(|c| String::from_utf8_lossy(c).into_owned());
        let cards = chunks.enumerate().map(|(i, c)| format_iges_card(&c, letter, i + 1));
        let cards: Vec<String> = cards.collect();
        (cards.concat(), cards.len())
    };
    let start = format!("Aether Kernel Pure-Rust IGES 5.3 Export - {name}");
    let (mut out, s_lines) = section(&start, 'S');
    let (global, g_lines) = section(&global, 'G');

    let mut w = IgesWriter::default();
    for (i, s) in model.surfaces.iter().enumerate() {
        w.surface(s, FREE, &format!("SURF{i}"));
    }
    for (i, t) in model.trimmed.iter().enumerate() {
        w.trimmed(t, &format!("TRIM{i}"));
    }
    for (i, c) in model.curves.iter().enumerate() {
        w.curve(c, FREE, &format!("CURV{i}"));
    }
    out.push_str(&global);
    out.push_str(&w.d_sec);
    out.push_str(&w.p_sec);
    let term = format!("S{s_lines:>7}G{g_lines:>7}D{:>7}P{:>7}", w.d_seq, w.p_seq);
    out.push_str(&format_iges_card(&term, 'T', 1));
    out
}

/// Splits free-format data into its parameters, up to the record delimiter.
fn split_parameters(text: &str, delim: char, end: char) -> Vec<String> {
    let chars: Vec<char> = text.chars().collect();
    let mut out = Vec::new();
    let mut i = 0;
    loop {
        while i < chars.len() && chars[i] == ' ' {
            i += 1;
        }
        // A string constant `nH...` may hold delimiters.
        let digits = chars[i..].iter().take_while(|c| c.is_ascii_digit()).count();
        if digits > 0 && chars.get(i + digits) == Some(&'H') {
            let n: usize = chars[i..i + digits].iter().collect::<String>().parse().unwrap_or(0);
            let from = i + digits + 1;
            let to = from.saturating_add(n).min(chars.len());
            out.push(chars[from..to].iter().collect());
            i = to;
            while i < chars.len() && chars[i] != delim && chars[i] != end {
                i += 1;
            }
        } else {
            let from = i;
            while i < chars.len() && chars[i] != delim && chars[i] != end {
                i += 1;
            }
            out.push(chars[from..i].iter().filter(|c| **c != ' ').collect());
        }
        if i >= chars.len() || chars[i] == end {
            return out;
        }
        i += 1;
    }
}

/// Delimiters, and the scale from file units to millimetres.
fn parse_global(text: &str) -> (char, char, Result<f64, String>) {
    if text.trim().is_empty() {
        return (',', ';', Err("no global section; read as millimetres".into()));
    }
    let chars: Vec<char> = text.chars().collect();
    let constant = |at: usize| match chars.get(at..at + 3) {
        Some(['1', 'H', c]) => Some(*c),
        _ => None,
    };
    let delim = constant(0).unwrap_or(',');
    let second = if constant(0).is_some() { 4 } else { 1 };
    let end = constant(second).unwrap_or(';');
    // The two delimiter definitions are not ordinary parameters; put defaults in their place.
    let rest = second + if constant(second).is_some() { 4 } else { 1 };
    let fields = split_parameters(&chars.iter().skip(rest).collect::<String>(), delim, end);
    let field = |number: usize| fields.get(number - 3).map_or("", String::as_str).trim();
    let scale = match (field(14), field(15).to_ascii_uppercase().as_str()) {
        ("1" | "", "") | ("1", _) | ("" | "3", "IN" | "INCH") => Ok(25.4),
        ("2", _) | ("" | "3", "MM") => Ok(1.0),
        ("4", _) | ("" | "3", "FT") => Ok(304.8),
        ("5", _) | ("" | "3", "MI") => Ok(1_609_344.0),
        ("6", _) | ("" | "3", "M") => Ok(1000.0),
        ("7", _) | ("" | "3", "KM") => Ok(1e6),
        ("8", _) | ("" | "3", "MIL") => Ok(0.0254),
        ("9", _) | ("" | "3", "UM") => Ok(1e-3),
        ("10", _) | ("" | "3", "CM") => Ok(10.0),
        ("11", _) | ("" | "3", "UIN") => Ok(2.54e-5),
        (flag, name) => Err(format!("unknown unit (flag {flag}, name {name}) read as millimetres")),
    };
    (delim, end, scale)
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
        let text = self.0.params.get(i).ok_or_else(|| format!("parameter {i} is missing"))?;
        if text.is_empty() {
            return Ok(0.0);
        }
        let v = text.replace(['D', 'd'], "E").parse::<f64>().ok().filter(|v| v.is_finite());
        v.ok_or_else(|| format!("parameter {i} is not a number"))
    }

    fn int(&self, i: usize) -> Result<usize, String> {
        let v = self.num(i)?;
        let whole = v >= 0.0 && v.fract() == 0.0 && v < 1e9;
        whole.then_some(v as usize).ok_or_else(|| format!("parameter {i} is not a count"))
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
        Ok(v.as_chunks::<3>().0.iter().map(|c| DVec3::new(c[0], c[1], c[2])).collect())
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
        self.entities.get(&id).ok_or_else(|| format!("entity D{id} does not exist"))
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
        let Ok(r) = p.nums(at + 4 * n, 4) else { return Ok(s) };
        let valid = r[1] > r[0] && r[3] > r[2];
        Ok(if valid { s.sub_patch(r[0], r[1], r[2], r[3]) } else { s })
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
            let parts = self.curves(p.int(4)?, true, 8).map_err(|e| format!("{why}; {e}"))?;
            let pts: Vec<DVec3> = parts.iter().flat_map(|c| flatten_curve(c, 1e-5 * size)).collect();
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
            0 => TrimmedNurbsSurface::untrimmed(s.clone()).outer_loop.points_uv,
            _ => self.trim_loop(p.int(4)?, &s)?,
        };
        trimmed_surface(s, Some(outer), holes).map_err(|e| e.to_string())
    }

    /// Everything below an entity that is one of its parts.
    fn mark_parts(&self, id: usize, used: &mut Used) {
        let Some(e) = self.entities.get(&id) else { return };
        let p = Params(e);
        let list = |from: usize, n: Result<usize, String>| {
            (from..from + n.unwrap_or(0).min(e.params.len())).filter_map(|i| p.int(i).ok())
        };
        let parts: Vec<usize> = match e.kind {
            102 => list(2, p.int(1)).collect(),
            // The surface under a free curve on surface stays a surface of the model.
            142 => list(3, Ok(2)).collect(),
            144 => list(1, Ok(1)).chain(list(4, p.int(3).map(|n| n + 1))).collect(),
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
        let Some(&letter) = chars.get(72) else { continue };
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
        return Err(IgesError::InvalidFormat("no directory or parameter section".into()));
    }
    let (delim, end, scale) = parse_global(&global);
    let mut res = IgesImportResult::default();
    let scale = scale.unwrap_or_else(|why| {
        res.warnings.push(why);
        1.0
    });
    let mut file = IgesFile { entities: BTreeMap::new(), scale };
    for (i, pair) in directory.as_chunks::<2>().0.iter().enumerate() {
        let field = |line: usize, k: usize| {
            pair[line].get(8 * k..8 * k + 8).and_then(|t| t.trim().parse::<usize>().ok())
        };
        let (Some(kind), Some(start)) = (field(0, 0), field(0, 1)) else { continue };
        let cards = start..start.saturating_add(field(1, 3).unwrap_or(1).clamp(1, data.len()));
        let text: String = cards.filter_map(|s| data.get(&s).map(String::as_str)).collect();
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
                        res.warnings.push(format!("D{id}: read without its trim curves: {why}"));
                    }
                    Err(_) => res.warnings.push(format!("D{id}: trimmed surface not read: {why}")),
                }
            }
        }
    }
    for id in file.entities.keys().filter(|id| matches!(file.entities[id].kind, 102 | 142)) {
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
            res.warnings.push(format!("D{id}: type {} not read: {why}", e.kind));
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

        let iges = export_nurbs_iges("class_a_part", &[&surf], &[&arc]);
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
        assert!(
            (imp.curves[0].evaluate(0.5).point - arc.evaluate(0.5).point).length() < 1e-11
        );
    }
}
