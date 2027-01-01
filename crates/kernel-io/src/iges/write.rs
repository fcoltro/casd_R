//! Writing IGES files.

use kernel_geom::{
    NurbsCurve, NurbsSurface, ParametricCurve, ParametricSurface, TrimmedNurbsSurface,
};
use kernel_math::DVec3;

use crate::iges::cards::{format_iges_card, pack_tokens_to_param_cards};
use crate::step::write::real;
use crate::trims::{NurbsModelRef, boundary_curves, surface_size};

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
        let l2 = format!(
            "{kind:>8}{z:>8}{z:>8}{count:>8}{z:>8}{:>16}{label:>8.8}{z:>8}",
            ""
        );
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
        t.extend(
            order()
                .map(|(i, j)| point(i, j))
                .flat_map(|p| [p.x, p.y, p.z].map(real)),
        );
        let ((u0, u1), (v0, v1)) = (s.domain_u(), s.domain_v());
        t.extend([u0, u1, v0, v1].map(real));
        self.entity(128, status, label, &t)
    }

    fn curve(&mut self, c: &NurbsCurve, status: &str, label: &str) -> usize {
        let hom = c.control_points_hom();
        let pts: Vec<DVec3> = hom.iter().map(|h| h.truncate() / h.w).collect();
        let size = pts
            .iter()
            .map(|&p| (p - pts[0]).length())
            .fold(0.0, f64::max);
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
            let Some(b) = boundary_curves(&t.surface, &uv) else {
                continue;
            };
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
    pts.iter()
        .all(|&p| (p - pts[0]).dot(n).abs() <= tol)
        .then_some(n)
}

/// Exports a pure NURBS model, including trimmed surfaces (type 144), as IGES 5.3 in millimetres.
///
/// Numbers are written in full, so control points, weights, knots and trim loops read back exactly.
pub fn export_nurbs_model_iges(model_name: &str, model: &NurbsModelRef<'_>) -> String {
    let ascii = |c: char| {
        if c.is_ascii_graphic() || c == ' ' {
            c
        } else {
            '_'
        }
    };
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
        let chunks = text
            .as_bytes()
            .chunks(72)
            .map(|c| String::from_utf8_lossy(c).into_owned());
        let cards = chunks
            .enumerate()
            .map(|(i, c)| format_iges_card(&c, letter, i + 1));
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
