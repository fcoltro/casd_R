//! Surfaces through a row of curves.

use kernel_math::{DVec2, DVec3, bspline_basis_derivs_stack, find_knot_span};

use crate::curves::nurbs::NurbsCurve;
use crate::curves::project::NearestOn;
use crate::fitting::{averaging_knot_vector, chord_length_params, solve_interpolation};
use crate::surfaces::nurbs::NurbsSurface;
use crate::surfaces::trimmed::TrimmedNurbsSurface;
use crate::traits::{GeomError, ParametricCurve, ParametricSurface};

/// The sections of a loft with the same start and direction as the one before each of them.
fn aligned_sections(sections: &[&NurbsCurve]) -> Result<Vec<NurbsCurve>, GeomError> {
    const N: usize = 24;
    // Around their middle, as only the shape says which points belong together.
    let points = |c: &NurbsCurve, from: f64, back: bool| -> Vec<DVec3> {
        let p: Vec<DVec3> = (0..N)
            .map(|i| {
                let t = (i as f64 + 0.5) / N as f64;
                let t = from + if back { 1.0 - t } else { t };
                c.evaluate(if t > 1.0 { t - 1.0 } else { t }).point
            })
            .collect();
        let middle = p.iter().fold(DVec3::ZERO, |a, b| a + *b) / N as f64;
        p.iter().map(|q| *q - middle).collect()
    };
    let mut out: Vec<NurbsCurve> = Vec::new();
    for c in sections {
        let mut c = c.clamped()?.reparameterize(0.0, 1.0)?;
        if let Some(last) = out.last() {
            let like = points(last, 0.0, false);
            let cost = |p: &[DVec3]| -> f64 {
                p.iter()
                    .zip(&like)
                    .map(|(a, b)| (*a - *b).length_squared())
                    .sum()
            };
            let mut starts = vec![0.0];
            if (c.evaluate(0.0).point - c.evaluate(1.0).point).length() < 1e-6 {
                // The ends of the pieces first, as a cut there adds nothing.
                starts.extend(
                    c.knots()
                        .iter()
                        .copied()
                        .filter(|k| *k > 1e-9 && *k < 1.0 - 1e-9),
                );
                starts.extend((1..N).map(|i| i as f64 / N as f64));
            }
            let (mut from, mut back, mut best) = (0.0, false, f64::INFINITY);
            for (t, r) in starts.iter().flat_map(|t| [(*t, false), (*t, true)]) {
                let found = cost(&points(&c, t, r));
                if found < best - 1e-9 * (1.0 + found) {
                    (from, back, best) = (t, r, found);
                }
            }
            if from > 0.0 {
                let (a, b) = c.split(from)?;
                c = crate::curves::join::join_exact(&[b, a])?;
            }
            if back {
                c = c.reverse();
            }
        }
        out.push(c);
    }
    Ok(out)
}

/// Gives curves over `0..1` the same degree and the same knots, without changing their shape.
pub(crate) fn made_compatible(mut curves: Vec<NurbsCurve>) -> Result<Vec<NurbsCurve>, GeomError> {
    const SAME: f64 = 1e-9;
    let degree = curves.iter().map(NurbsCurve::degree).max().unwrap_or(1);
    let inner = |c: &NurbsCurve| -> Vec<(f64, usize)> {
        let mut out: Vec<(f64, usize)> = Vec::new();
        for &k in &c.knots()[c.degree() + 1..c.control_points_hom().len()] {
            match out.last_mut() {
                Some((last, n)) if k - *last < SAME => *n += 1,
                _ => out.push((k, 1)),
            }
        }
        out
    };
    let mut all: Vec<(f64, usize)> = Vec::new();
    for c in &mut curves {
        while c.degree() < degree {
            *c = c.elevate_degree()?;
        }
        for (k, n) in inner(c) {
            match all.iter_mut().find(|(other, _)| (*other - k).abs() < SAME) {
                Some((_, most)) => *most = n.max(*most),
                None => all.push((k, n)),
            }
        }
    }
    all.sort_by(|a, b| a.0.total_cmp(&b.0));
    for c in &mut curves {
        let own = inner(c);
        for &(k, n) in &all {
            let have = own.iter().find(|(other, _)| (*other - k).abs() < SAME);
            let (at, have) = have.map_or((k, 0), |h| (h.0, h.1));
            *c = c.refine_knots(&vec![at; n - have])?;
        }
    }
    Ok(curves)
}

/// A surface that goes exactly through curves, which run along `u`. `v` has the given degree, or
/// less if there are only a few curves. They may start anywhere and go either way.
pub fn loft_curves(sections: &[&NurbsCurve], v_degree: usize) -> Result<NurbsSurface, GeomError> {
    loft_strips(&[sections.to_vec()], v_degree).map(|mut s| s.remove(0))
}

/// Surfaces through rows of curves side by side. Where the curves of a row meet those of the next,
/// the surfaces do as well.
pub fn loft_strips(
    rows: &[Vec<&NurbsCurve>],
    v_degree: usize,
) -> Result<Vec<NurbsSurface>, GeomError> {
    if rows.iter().any(|r| r.len() < 2 || r.len() != rows[0].len()) {
        return Err(GeomError::InvalidParameter(
            "loft requires at least 2 section curves",
        ));
    }
    let rows = (rows.iter())
        .map(|r| made_compatible(aligned_sections(r)?))
        .collect::<Result<Vec<_>, _>>()?;
    let each: Vec<Vec<f64>> = rows.iter().map(|r| places(r)).collect();
    let mut at: Vec<f64> = (0..each[0].len())
        .map(|k| each.iter().map(|e| e[k]).sum::<f64>() / each.len() as f64)
        .collect();
    *at.last_mut().expect("two or more") = 1.0;
    rows.iter().map(|r| through(r, v_degree, &at)).collect()
}

/// The same from the last curve on to the first again, without a seam to be seen there.
pub fn loft_loop(sections: &[&NurbsCurve]) -> Result<NurbsSurface, GeomError> {
    let n = sections.len();
    if n < 3 {
        return Err(GeomError::InvalidParameter(
            "a loop needs three curves or more",
        ));
    }
    let around: Vec<&NurbsCurve> = sections.iter().chain(&sections[..1]).copied().collect();
    let aligned = aligned_sections(&around)?;
    let middle = |c: &NurbsCurve| c.evaluate(0.3).point;
    let size = aligned[0].bounding_box().diagonal_len();
    if (middle(&aligned[0]) - middle(&aligned[n])).length() > 1e-3 * size {
        return Err(GeomError::InvalidParameter(
            "the curves come back turned over at the end of the loop",
        ));
    }
    // It goes on for some curves on both sides, where the ends do not matter any more.
    const MORE: usize = 12;
    let curves = made_compatible(aligned[..n].to_vec())?;
    let round: Vec<NurbsCurve> = (0..n + 1 + 2 * MORE)
        .map(|k| curves[(k + n * MORE - MORE) % n].clone())
        .collect();
    let at = places(&round);
    let surface = through(&round, 3, &at)?;
    let (_, on) = surface.split_v(at[MORE])?;
    let (once, _) = on.split_v(at[MORE + n])?;
    once.reparameterize(0.0, 1.0, 0.0, 1.0)
}

/// Where along `0..1` each of some curves with the same knots is: the distances between them, as a
/// mean over all their points.
fn places(curves: &[NurbsCurve]) -> Vec<f64> {
    let nu = curves[0].control_points_hom().len();
    let mut at = vec![0.0; curves.len()];
    for i in 0..nu {
        let column: Vec<DVec3> = curves
            .iter()
            .map(|c| c.control_points_hom()[i])
            .map(|h| h.truncate() / h.w)
            .collect();
        for (v, p) in at.iter_mut().zip(chord_length_params(&column)) {
            *v += p / nu as f64;
        }
    }
    at[curves.len() - 1] = 1.0;
    at
}

/// How a loft leaves a surface that its first or last curve lies on.
#[derive(Debug, Clone)]
pub struct LoftEnd {
    /// The faces that the curve may lie on. The one that it goes on from best counts.
    pub faces: Vec<TrimmedNurbsSurface>,
    /// Whether it also bends like the surface there, and does not only touch it (`G2`).
    pub bends: bool,
    /// How strongly it goes that way, where 1 is natural.
    pub pull: f64,
}

/// A loft that runs on from surfaces, and how far it is off there.
#[derive(Debug, Clone)]
pub struct LeavingLoft {
    pub surface: NurbsSurface,
    /// The largest angle in radians at the first and the last curve.
    pub angle: [f64; 2],
    /// The largest difference in curvature across them.
    pub bend: [f64; 2],
}

/// A curve on a face, and the side of it that the loft is on.
pub(super) struct Leaving<'a> {
    on: NearestOn<'a, NurbsSurface>,
    surface: &'a NurbsSurface,
    curve: &'a NurbsCurve,
    /// The loft without this end, and where the curve is on it.
    free: &'a NurbsSurface,
    v: f64,
    side: f64,
    pull: f64,
}

/// What a surface has to do at a place of the curve.
pub(super) struct Wanted {
    pub(super) dv: DVec3,
    pub(super) dvv: DVec3,
    pub(super) normal: DVec3,
    /// The curvature along `dv`.
    bend: f64,
}

impl<'a> Leaving<'a> {
    pub(super) fn new(
        end: &'a LoftEnd,
        curve: &'a NurbsCurve,
        free: &'a NurbsSurface,
        v: f64,
    ) -> Result<Self, GeomError> {
        const N: u32 = 24;
        let size = curve.bounding_box().diagonal_len();
        let mut best: Option<(f64, Self)> = None;
        for face in &end.faces {
            let (near, own) = (face.surface.bounding_box(), curve.bounding_box());
            let apart = [near.min() - own.max(), own.min() - near.max()];
            if apart.iter().any(|d| d.x.max(d.y).max(d.z) > 1e-3 * size) {
                continue;
            }
            let mut it = Self {
                on: NearestOn::new(&face.surface),
                surface: &face.surface,
                curve,
                free,
                v,
                side: 1.0,
                pull: end.pull,
            };
            let at = |k: u32| (f64::from(k) + 0.5) / f64::from(N);
            let lies = (0..N).all(|k| it.on.distance(curve.evaluate(at(k)).point) < 1e-3 * size);
            if !lies {
                continue;
            }
            let (mut votes, mut along) = (0.0, 0.0);
            for (x, d, uv, step) in (0..N).filter_map(|k| it.across(at(k))) {
                let h = 2e-3 * size;
                let inside = [h, -h].map(|h| {
                    let p = uv + step * h;
                    face.contains_uv(p.x, p.y)
                });
                let goes = d.dot(x) / d.length().max(1e-300);
                along += goes;
                votes += match inside {
                    [true, false] => -1.0,
                    [false, true] => 1.0,
                    _ => 1e-3 * goes,
                };
            }
            it.side = if votes < 0.0 { -1.0 } else { 1.0 };
            let score = along * it.side;
            if best.as_ref().is_none_or(|b| score > b.0) {
                best = Some((score, it));
            }
        }
        best.map(|b| b.1).ok_or(GeomError::InvalidParameter(
            "the curve does not lie on a surface",
        ))
    }

    /// The way across the curve on the surface, the one that the free loft goes, the place on the
    /// surface, and the step there for the first one.
    fn across(&self, u: f64) -> Option<(DVec3, DVec3, DVec2, DVec2)> {
        let e = self.curve.evaluate(u);
        let (uv, _) = self.on.find(e.point);
        let s = self.surface.evaluate(uv.x, uv.y);
        let n = s.normal()?;
        let c = e.d1 - n * e.d1.dot(n);
        if c.length() < 1e-9 * (1.0 + e.d1.length()) {
            return None;
        }
        let x = n.cross(c.normalize()) * self.side;
        let d = self.free.evaluate(u, self.v).dv * if self.v > 0.5 { -1.0 } else { 1.0 };
        Some((x, d, uv, step_for(s.du, s.dv, x)?))
    }

    pub(super) fn wanted(&self, u: f64) -> Option<Wanted> {
        // Where the curve stands still, a place beside it does.
        let (u, (x, d, uv, _)) = [0.0, 1e-4, -1e-4, 1e-3, -1e-3]
            .into_iter()
            .map(|h| (u + h).clamp(0.0, 1.0))
            .find_map(|u| Some((u, self.across(u)?)))?;
        let s = self.surface.evaluate(uv.x, uv.y);
        let n = s.normal()?;
        // The free way, turned around the curve until it lies on the surface.
        let c = n.cross(x);
        let c = if c.dot(self.curve.evaluate(u).d1) < 0.0 {
            -c
        } else {
            c
        };
        let most = 0.98 * d.length();
        let a = d.dot(c).clamp(-most, most);
        let b = (d.length_squared() - a * a).max(0.0).sqrt();
        let w = (c * a + x * b) * self.pull;
        let p = step_for(s.du, s.dv, w)?;
        let ii =
            p.x * p.x * s.duu.dot(n) + 2.0 * p.x * p.y * s.duv.dot(n) + p.y * p.y * s.dvv.dot(n);
        Some(Wanted {
            dv: if self.v > 0.5 { -w } else { w },
            dvv: n * ii,
            normal: n,
            bend: ii / w.length_squared(),
        })
    }

    /// How far a loft is off here: the angle, and the curvature.
    pub(super) fn off(&self, loft: &NurbsSurface) -> (f64, f64) {
        const N: u32 = 61;
        let places = (0..N).map(|k| f64::from(k) / f64::from(N - 1));
        let all = places.filter_map(|u| {
            let w = self.wanted(u)?;
            let s = loft.evaluate(u, self.v);
            let n = s.normal()?;
            let angle = n.cross(w.normal).length().atan2(n.dot(w.normal).abs());
            let bend = s.dvv.dot(w.normal) / s.dv.length_squared();
            Some((angle, (bend - w.bend).abs()))
        });
        all.fold((0.0, 0.0), |m, o| (o.0.max(m.0), o.1.max(m.1)))
    }

    /// The control points of the first and second derivative across the curve, for `curve`, which
    /// has the shape of this one and maybe more knots. As the weight stays the same there, the
    /// last coordinate of each is zero.
    fn rows(&self, curve: &NurbsCurve, bends: bool) -> Result<Vec<Vec<f64>>, GeomError> {
        let (net, knots, p) = (curve.control_points_hom(), curve.knots(), curve.degree());
        let n = net.len();
        let mut matrix = vec![0.0; n * n];
        let orders = if bends { 2 } else { 1 };
        let mut values = vec![0.0; n * 3 * orders];
        for i in 0..n {
            let u = knots[i + 1..=i + p].iter().sum::<f64>() / p as f64;
            let u = u.clamp(0.0, 1.0);
            let span = find_knot_span(n, p, u, knots);
            let basis = bspline_basis_derivs_stack(span, u, p, knots)[0];
            let mut weight = 0.0;
            for (k, b) in basis.iter().enumerate().take(p + 1) {
                matrix[i * n + span - p + k] = *b;
                weight += b * net[span - p + k].w;
            }
            let w = self.wanted(u).ok_or(GeomError::InvalidParameter(
                "the curve or the surface has no direction at a place",
            ))?;
            for (o, d) in [w.dv, w.dvv].into_iter().enumerate().take(orders) {
                for (c, x) in [d.x, d.y, d.z].into_iter().enumerate() {
                    values[i * 3 * orders + 3 * o + c] = x * weight;
                }
            }
        }
        let solved = solve_interpolation(n, 3 * orders, &matrix, &values)?;
        Ok((0..orders)
            .map(|o| {
                (0..n)
                    .flat_map(|i| {
                        let d = &solved[i * 3 * orders + 3 * o..][..3];
                        [d[0], d[1], d[2], 0.0]
                    })
                    .collect()
            })
            .collect())
    }
}

/// The step in the parameters for a step on the surface.
fn step_for(du: DVec3, dv: DVec3, way: DVec3) -> Option<DVec2> {
    let (e, f, g) = (du.dot(du), du.dot(dv), dv.dot(dv));
    let det = e * g - f * f;
    (det > 1e-24 * e * g).then(|| {
        let (a, b) = (way.dot(du), way.dot(dv));
        DVec2::new((a * g - b * f) / det, (b * e - a * f) / det)
    })
}

/// A surface exactly through curves without corners, which runs on smoothly from the surfaces that
/// the first and the last one lie on. It gets as many points along the curves as `angle`, in
/// radians, asks for.
pub fn loft_leaving(
    sections: &[&NurbsCurve],
    ends: [Option<&LoftEnd>; 2],
    angle: f64,
) -> Result<LeavingLoft, GeomError> {
    const MOST: usize = 160;
    /// The difference of curvature that counts as none, on a line as long as the curve.
    const BEND: f64 = 0.02;
    if sections.len() < 2 {
        return Err(GeomError::InvalidParameter(
            "loft requires at least 2 section curves",
        ));
    }
    let mut curves = made_compatible(aligned_sections(sections)?)?;
    let at = places(&curves);
    let free = through(&curves, 3, &at)?;
    let (first, last) = (curves[0].clone(), curves[curves.len() - 1].clone());
    let leaving = [(ends[0], &first, 0.0), (ends[1], &last, 1.0)]
        .map(|(end, curve, v)| end.map(|e| Leaving::new(e, curve, &free, v)).transpose());
    let [from, to] = leaving;
    let leaving = [from?, to?];
    let bends = ends.map(|e| e.is_some_and(|e| e.bends));
    let long = [&first, &last].map(|c| c.arc_length(16));
    loop {
        let last = curves.len() - 1;
        let mut rows = [Vec::new(), Vec::new()];
        for (k, curve) in [&curves[0], &curves[last]].into_iter().enumerate() {
            if let Some(l) = &leaving[k] {
                rows[k] = l.rows(curve, bends[k])?;
            }
        }
        let degree = if bends.contains(&true) { 5 } else { 3 };
        let surface = through_with(&curves, degree, &at, &rows)?;
        let (mut off, mut bend) = ([0.0; 2], [0.0; 2]);
        for (k, l) in leaving.iter().enumerate() {
            if let Some(l) = l {
                (off[k], bend[k]) = l.off(&surface);
            }
        }
        let good = |k: usize| off[k] <= angle && (!bends[k] || bend[k] * long[k] <= BEND);
        if (good(0) && good(1)) || surface.nu() > MOST {
            return Ok(LeavingLoft {
                surface,
                angle: off,
                bend,
            });
        }
        let mut stops = curves[0].knots().to_vec();
        stops.dedup_by(|a, b| (*a - *b).abs() < 1e-9);
        let middles: Vec<f64> = stops.windows(2).map(|w| 0.5 * (w[0] + w[1])).collect();
        curves = (curves.iter())
            .map(|c| c.refine_knots(&middles))
            .collect::<Result<_, _>>()?;
    }
}

/// A surface through curves with the same knots, each at its place along `v`.
fn through(
    curves: &[NurbsCurve],
    v_degree: usize,
    params_v: &[f64],
) -> Result<NurbsSurface, GeomError> {
    through_with(curves, v_degree, params_v, &[vec![], vec![]])
}

/// The same with the control points of the first derivatives along `v` at both ends.
fn through_with(
    curves: &[NurbsCurve],
    v_degree: usize,
    params_v: &[f64],
    ends: &[Vec<Vec<f64>>; 2],
) -> Result<NurbsSurface, GeomError> {
    let nv = curves.len() + ends[0].len() + ends[1].len();
    let nu = curves[0].control_points_hom().len();
    let dv = v_degree.clamp(1, nv - 1);
    // Each row of the system: where, which derivative, and its values.
    let of = |c: &NurbsCurve| -> Vec<f64> {
        let net = c.control_points_hom().iter();
        net.flat_map(|h| [h.x, h.y, h.z, h.w]).collect()
    };
    let derived = |k: usize, v: f64| {
        let rows = ends[k].iter().enumerate();
        rows.map(move |(o, r)| (v, o + 1, r.clone()))
    };
    let mut rows: Vec<(f64, usize, Vec<f64>)> = (params_v.iter().zip(curves))
        .map(|(v, c)| (*v, 0, of(c)))
        .collect();
    let (first, last) = (params_v[0], params_v[params_v.len() - 1]);
    rows.splice(1..1, derived(0, first));
    rows.extend(derived(1, last));
    let places: Vec<f64> = rows.iter().map(|r| r.0).collect();
    let knots_v = averaging_knot_vector(dv, &places);
    let mut matrix = vec![0.0; nv * nv];
    for (row, (v, order, _)) in rows.iter().enumerate() {
        let span = find_knot_span(nv, dv, *v, &knots_v);
        let basis = bspline_basis_derivs_stack(span, *v, dv, &knots_v)[*order];
        for (k, &b) in basis.iter().enumerate().take(dv + 1) {
            matrix[row * nv + (span - dv + k)] = b;
        }
    }
    let values: Vec<f64> = rows.into_iter().flat_map(|r| r.2).collect();
    let solved = solve_interpolation(nv, 4 * nu, &matrix, &values)?;
    let (mut points, mut weights) = (Vec::with_capacity(nu * nv), Vec::with_capacity(nu * nv));
    for (i, j) in (0..nu).flat_map(|i| (0..nv).map(move |j| (i, j))) {
        let h = &solved[4 * (j * nu + i)..][..4];
        points.push(DVec3::new(h[0], h[1], h[2]) / h[3]);
        weights.push(h[3]);
    }
    NurbsSurface::new(
        curves[0].degree(),
        dv,
        curves[0].knots().to_vec(),
        knots_v,
        nu,
        nv,
        &points,
        &weights,
    )
}

#[cfg(test)]
mod tests {

    use super::*;
    use crate::curves::bezier::BezierCurve;
    use crate::curves::join::join_nurbs_curves;
    use crate::surfaces::extrude::extrude_curve_to_nurbs;
    use crate::traits::ParametricSurface;

    #[test]
    fn loft_interpolates_all_section_curves_exactly() {
        let s0 = BezierCurve::new(vec![
            DVec3::new(0.0, 0.0, 0.0),
            DVec3::new(1.5, 0.0, 0.8),
            DVec3::new(3.0, 0.0, 0.0),
        ])
        .unwrap();
        let s1 = BezierCurve::new(vec![
            DVec3::new(0.0, 2.0, 0.3),
            DVec3::new(1.5, 2.0, 1.4),
            DVec3::new(3.0, 2.0, 0.3),
        ])
        .unwrap();
        let s2 = BezierCurve::new(vec![
            DVec3::new(0.0, 4.0, 0.0),
            DVec3::new(1.5, 4.0, 0.5),
            DVec3::new(3.0, 4.0, 0.0),
        ])
        .unwrap();
        let s3 = BezierCurve::new(vec![
            DVec3::new(0.0, 6.0, 0.2),
            DVec3::new(1.5, 6.0, 1.1),
            DVec3::new(3.0, 6.0, 0.2),
        ])
        .unwrap();

        let surf = loft_curves(
            &[&s0, &s1, &s2, &s3]
                .map(NurbsCurve::from_bezier)
                .iter()
                .collect::<Vec<_>>(),
            3,
        )
        .unwrap();
        // Boundary sections s0 (v=0) and s3 (v=1) must match to machine precision!
        for k in 0..=37 {
            let u = k as f64 / 37.0;
            assert!((surf.evaluate(u, 0.0).point - s0.evaluate(u).point).length() < 1e-12);
            assert!((surf.evaluate(u, 1.0).point - s3.evaluate(u).point).length() < 1e-12);
        }
    }

    #[test]
    fn strips_side_by_side_meet() {
        // Rectangles at uneven distances that change their shape, so that each side would space
        // its curves differently.
        let sides: Vec<Vec<NurbsCurve>> = [(0.0, 4.0, 2.0), (1.0, 1.0, 3.0), (4.0, 3.0, 0.5)]
            .map(|(z, w, h)| {
                let at = crate::frame::Axis3::world(DVec3::Z * z);
                let c = NurbsCurve::rectangle(at, w, h, 0.0).unwrap();
                c.smooth_pieces()
            })
            .to_vec();
        let rows: Vec<Vec<&NurbsCurve>> = (0..4)
            .map(|k| sides.iter().map(|s| &s[k]).collect())
            .collect();
        let s = loft_strips(&rows, 3).unwrap();
        for k in 0..4 {
            for i in 0..=20 {
                let v = f64::from(i) / 20.0;
                let (a, b) = (s[k].evaluate(1.0, v), s[(k + 1) % 4].evaluate(0.0, v));
                assert!((a.point - b.point).length() < 1e-12);
            }
        }
    }

    #[test]
    fn a_loop_of_curves_closes_smoothly() {
        // Ellipses around a ring, of different sizes.
        let rings: Vec<NurbsCurve> = (0..5)
            .map(|k| {
                let a = f64::from(k) / 5.0 * std::f64::consts::TAU;
                let out = DVec3::new(a.cos(), a.sin(), 0.0);
                let frame = crate::frame::Axis3 {
                    origin: out * 5.0,
                    x_axis: out,
                    y_axis: DVec3::Z,
                    z_axis: out.cross(DVec3::Z),
                };
                NurbsCurve::circle(frame, 1.0 + 0.3 * (2.0 * a).sin()).unwrap()
            })
            .collect();
        let s = loft_loop(&rings.iter().collect::<Vec<_>>()).unwrap();
        for k in 0..20 {
            let u = f64::from(k) / 20.0;
            let (a, b) = (s.evaluate(u, 0.0), s.evaluate(u, 1.0));
            assert!((a.point - b.point).length() < 1e-9);
            assert!((a.dv - b.dv).length() < 1e-4 * a.dv.length());
            assert!((a.dvv - b.dvv).length() < 1e-3 * a.dvv.length().max(a.dv.length()));
        }
        for c in &rings {
            let p = c.evaluate(0.37).point;
            assert!(s.closest_point(p).3 < 1e-6);
        }
    }

    /// A wavy sheet over a square, and the curve along one of its lines.
    fn sheet(lift: f64) -> NurbsSurface {
        let n = 5;
        let p: Vec<DVec3> = (0..n * n)
            .map(|k| {
                let (i, j) = (f64::from(k / n), f64::from(k % n));
                DVec3::new(
                    i,
                    j + lift,
                    0.3 * (i * 1.1).sin() * (j * 0.9 + lift).cos() + 0.1 * j,
                )
            })
            .collect();
        let knots = vec![0.0, 0.0, 0.0, 0.0, 0.5, 1.0, 1.0, 1.0, 1.0];
        NurbsSurface::new(3, 3, knots.clone(), knots, 5, 5, &p, &[1.0; 25]).unwrap()
    }

    fn end(s: &NurbsSurface, bends: bool) -> LoftEnd {
        LoftEnd {
            faces: vec![TrimmedNurbsSurface::untrimmed(s.clone())],
            bends,
            pull: 1.0,
        }
    }

    #[test]
    fn a_loft_runs_on_from_the_surfaces_at_its_ends() {
        let (a, b) = (sheet(0.0), sheet(8.0));
        let (from, to) = (a.extract_iso_v(1.0).unwrap(), b.extract_iso_v(0.0).unwrap());
        // Another curve in the middle, high up.
        let over = NurbsCurve::new(
            2,
            vec![0.0, 0.0, 0.0, 1.0, 1.0, 1.0],
            &[
                DVec3::new(0.0, 6.0, 2.0),
                DVec3::new(2.0, 6.5, 2.6),
                DVec3::new(4.0, 6.0, 2.2),
            ],
            &[1.0; 3],
        )
        .unwrap();
        for sections in [vec![&from, &to], vec![&from, &over, &to]] {
            for bends in [false, true] {
                let ends = [end(&a, bends), end(&b, bends)];
                let l = loft_leaving(&sections, [Some(&ends[0]), Some(&ends[1])], 1e-3).unwrap();
                assert!(l.angle.iter().all(|x| *x <= 1e-3), "{:?}", l.angle);
                assert!(!bends || l.bend.iter().all(|x| *x < 1e-2), "{:?}", l.bend);
                for k in 0..=20 {
                    let u = f64::from(k) / 20.0;
                    // It leaves forwards, not folded back over the surface.
                    for v in [0.0, 1.0] {
                        assert!(l.surface.evaluate(u, v).dv.y > 0.5);
                    }
                    let p = l.surface.evaluate(u, 0.0).point;
                    assert!((p - from.evaluate(u).point).length() < 1e-9);
                }
                if sections.len() > 2 {
                    for k in 0..=20 {
                        let p = over.evaluate(f64::from(k) / 20.0).point;
                        let near = crate::curves::project::nearest_on_surface(&l.surface, p).1;
                        let far = (near - p).length();
                        assert!(far < 1e-6, "{far} from the middle one at {k}");
                    }
                }
            }
        }
        // Two curves with curvature at both ends are one span of degree 5 across.
        let ends = [end(&a, true), end(&b, true)];
        let l = loft_leaving(&[&from, &to], [Some(&ends[0]), Some(&ends[1])], 1e-3).unwrap();
        assert_eq!((l.surface.deg_v(), l.surface.nv()), (5, 6));
    }

    #[test]
    fn a_loft_leaves_a_ball_at_a_circle_on_it() {
        let frame = crate::frame::Axis3::world(DVec3::ZERO);
        let ball = NurbsSurface::sphere(frame, 2.0).unwrap();
        let at = |z: f64| crate::frame::Axis3::world(DVec3::Z * z);
        let low = NurbsCurve::circle(at(1.0), 3.0_f64.sqrt()).unwrap();
        let high = NurbsCurve::circle(at(5.0), 1.0).unwrap();
        let on = end(&ball, true);
        let l = loft_leaving(&[&low, &high], [Some(&on), None], 1e-3).unwrap();
        assert!(l.angle[0] < 1e-3, "{:?}", l.angle);
        for k in 0..24 {
            let u = f64::from(k) / 24.0;
            let d = l.surface.evaluate(u, 0.0);
            assert!((d.point.length() - 2.0).abs() < 1e-9);
            assert!(d.dv.z > 0.0 && d.dv.normalize().dot(d.point).abs() < 5e-3);
        }
        let apart = NurbsCurve::circle(at(3.0), 1.0).unwrap();
        assert!(loft_leaving(&[&apart, &high], [Some(&on), None], 1e-3).is_err());
    }

    #[test]
    fn a_loft_goes_exactly_through_different_curves() {
        let at = |z: f64| crate::frame::Axis3::world(DVec3::Z * z);
        // Curves of another degree, with other knots and with the seam somewhere else.
        let turned = crate::frame::Axis3 {
            x_axis: -DVec3::X,
            y_axis: DVec3::Y,
            z_axis: -DVec3::Z,
            ..at(2.0)
        };
        let sections = [
            NurbsCurve::circle(at(0.0), 2.0).unwrap(),
            NurbsCurve::circle(turned, 1.0).unwrap(),
            NurbsCurve::rectangle(at(4.0), 3.0, 2.0, 0.0).unwrap(),
        ];
        let surface = loft_curves(&sections.iter().collect::<Vec<_>>(), 2).unwrap();
        let (v0, v1) = surface.domain_v();
        for k in 0..50 {
            let u = f64::from(k) / 49.0;
            let [low, high] = [v0, v1].map(|v| surface.evaluate(u, v).point);
            assert!(
                (low.x.hypot(low.y) - 2.0).abs() < 1e-12 && low.z.abs() < 1e-12,
                "{low:?}"
            );
            let edge = (high.x.abs() - 1.5).max(high.y.abs() - 1.0);
            assert!(
                edge.abs() < 1e-12 && (high.z - 4.0).abs() < 1e-12,
                "{high:?}"
            );
            // It is not twisted.
            let middle = surface.evaluate(u, 0.5 * (v0 + v1)).point;
            assert!(middle.x.hypot(middle.y) > 0.9, "{middle:?}");
        }
    }

    #[test]
    fn loft_auto_aligns_reversed_sections_and_extrude_join_positioned_sweep() {
        // 1. Lofting two parallel curves where the second is REVERSED must NOT twist into a bowtie!
        let c0 = BezierCurve::new(vec![
            DVec3::new(0.0, 0.0, 0.0),
            DVec3::new(2.0, 0.0, 0.0),
            DVec3::new(4.0, 0.0, 0.0),
        ])
        .unwrap();
        let c1_rev = BezierCurve::new(vec![
            DVec3::new(4.0, 3.0, 0.0),
            DVec3::new(2.0, 3.0, 0.0),
            DVec3::new(0.0, 3.0, 0.0),
        ])
        .unwrap();
        let lofted = loft_curves(
            &[
                &NurbsCurve::from_bezier(&c0),
                &NurbsCurve::from_bezier(&c1_rev),
            ],
            1,
        )
        .unwrap();
        // If twisted, u=0, v=0.5 would collapse to (2, 1.5, 0) instead of staying at x=0!
        let p_left_mid = lofted.evaluate(0.0, 0.5).point;
        assert!(
            (p_left_mid - DVec3::new(0.0, 1.5, 0.0)).length() < 1e-8,
            "Loft twisted! got {p_left_mid:?}"
        );

        // 2. Exact rational linear extrusion of quarter-circle produces exact cylinder radius everywhere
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
        let sheet = extrude_curve_to_nurbs(&arc, DVec3::Z, 3.0).unwrap();
        for iu in 0..=6 {
            for iv in 0..=4 {
                let p = sheet.evaluate(iu as f64 / 6.0, iv as f64 / 4.0).point;
                let r = (p.x * p.x + p.y * p.y).sqrt();
                assert!((r - 2.0).abs() < 1e-11, "extruded arc radius mismatch: {r}");
                assert!((p.z - 3.0 * (iv as f64 / 4.0)).abs() < 1e-11);
            }
        }

        // 3. join_nurbs_curves auto-reverses touching middle segment and joins 3 segments cleanly
        let s1 = NurbsCurve::new(
            1,
            vec![0.0, 0.0, 1.0, 1.0],
            &[DVec3::new(0.0, 0.0, 0.0), DVec3::new(2.0, 0.0, 0.0)],
            &[1.0, 1.0],
        )
        .unwrap();
        let s2_rev = NurbsCurve::new(
            1,
            vec![0.0, 0.0, 1.0, 1.0],
            &[DVec3::new(2.0, 3.0, 0.0), DVec3::new(2.0, 0.0, 0.0)],
            &[1.0, 1.0],
        )
        .unwrap();
        let s3 = NurbsCurve::new(
            1,
            vec![0.0, 0.0, 1.0, 1.0],
            &[DVec3::new(2.0, 3.0, 0.0), DVec3::new(0.0, 3.0, 0.0)],
            &[1.0, 1.0],
        )
        .unwrap();
        let joined = join_nurbs_curves(&[&s1, &s2_rev, &s3], 1e-4).unwrap();
        assert!((joined.arc_length(16) - 7.0).abs() < 1e-4);
    }
}
