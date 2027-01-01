//! Class A surfaces inside of four curves, with continuity from `G0` to `G2` to what is beyond each.

use kernel_math::{DVec3, bspline_basis_derivs, find_knot_span};

use crate::curves::nurbs::NurbsCurve;
use crate::fitting::{Collocation, SurfaceExplicitControl, ls_fit_locked, tensor_fit_rect};
use crate::numeric::unoriented_angle_deg;
use crate::numeric::{linspace, uniform_knots};
use crate::surfaces::bezier::EdgeSide;
use crate::surfaces::curvature::robust_normal;
use crate::surfaces::nurbs::NurbsSurface;
use crate::traits::{GeomError, ParametricCurve, ParametricSurface, SurfaceEval};

/// Boundary continuity requested on one edge of an Alias **Square** surface.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub enum BoundaryContinuity {
    /// The edge is only approximated (least squares) together with the interior.
    Free,
    /// The surface edge interpolates/fits the boundary curve exactly (locked boundary row).
    G0,
    /// `G0` + tangent-plane continuity with the cross-boundary source.
    G1,
    /// `G1` + normal-curvature continuity with the cross-boundary source.
    G2,
}

impl BoundaryContinuity {
    /// Number of control-point rows locked from the boundary side.
    #[inline]
    const fn locked_rows(self) -> usize {
        match self {
            Self::Free => 0,
            Self::G0 => 1,
            Self::G1 => 2,
            Self::G2 => 3,
        }
    }
}

/// Source of cross-boundary tangent/curvature data for a `G1`/`G2` Square edge.
#[derive(Debug, Clone, PartialEq)]
pub enum CrossBoundarySource {
    /// Continue an adjacent surface whose `edge` coincides with this boundary curve.
    Adjacent {
        surface: NurbsSurface,
        edge: EdgeSide,
    },
    /// Prescribed constant cross-boundary tangent direction (e.g. a symmetry-plane normal) and the
    /// prescribed normal curvature across the edge (signed w.r.t. the result normal `S_u × S_v`).
    CrossTangent {
        direction: DVec3,
        normal_curvature: f64,
    },
}

/// Per-edge constraint of an Alias **Square** surface.
#[derive(Debug, Clone, PartialEq)]
pub struct SquareEdgeConstraint {
    pub continuity: BoundaryContinuity,
    /// Required for `G1`/`G2`; ignored for `Free`/`G0`.
    pub source: Option<CrossBoundarySource>,
    /// Multiplier on the automatically chosen cross-boundary tangent magnitude (Alias "tangent scale").
    pub tangent_scale: f64,
}

impl Default for SquareEdgeConstraint {
    fn default() -> Self {
        Self::g0()
    }
}

impl SquareEdgeConstraint {
    /// Free (approximated) edge.
    pub fn free() -> Self {
        Self {
            continuity: BoundaryContinuity::Free,
            source: None,
            tangent_scale: 1.0,
        }
    }

    /// Positional (`G0`) edge.
    pub fn g0() -> Self {
        Self {
            continuity: BoundaryContinuity::G0,
            source: None,
            tangent_scale: 1.0,
        }
    }

    /// `continuity` to an adjacent surface whose `edge` coincides with this boundary curve.
    pub fn adjacent(surface: NurbsSurface, edge: EdgeSide, continuity: BoundaryContinuity) -> Self {
        Self {
            continuity,
            source: Some(CrossBoundarySource::Adjacent { surface, edge }),
            tangent_scale: 1.0,
        }
    }

    /// `continuity` to a prescribed constant cross-tangent `direction` and `normal_curvature`.
    pub fn cross_tangent(
        direction: DVec3,
        normal_curvature: f64,
        continuity: BoundaryContinuity,
    ) -> Self {
        Self {
            continuity,
            source: Some(CrossBoundarySource::CrossTangent {
                direction,
                normal_curvature,
            }),
            tangent_scale: 1.0,
        }
    }

    /// Returns the constraint with a new tangent scale factor.
    pub fn with_tangent_scale(mut self, tangent_scale: f64) -> Self {
        self.tangent_scale = tangent_scale;
        self
    }
}

/// Output of Alias **Square** (`square_surface`).
#[derive(Debug, Clone)]
pub struct SquareSurfaceResult {
    pub surface: NurbsSurface,
    /// Worst parametric distance between each surface edge and its input boundary curve.
    pub max_boundary_gap: f64,
    /// Worst tangent-plane deviation (degrees) along `G1`/`G2` edges (0 if none).
    pub max_g1_deg: f64,
    /// Worst absolute cross-boundary normal-curvature mismatch along `G2` edges (0 if none).
    pub max_g2_err: f64,
}

/// A boundary curve reparameterized onto `s ∈ [0, 1]`, optionally reversed.
#[derive(Clone, Copy)]
struct OrientedCurve<'a> {
    curve: &'a dyn ParametricCurve,
    reversed: bool,
}

impl OrientedCurve<'_> {
    /// `(point, d/ds)` at normalized parameter `s`.
    fn eval(&self, s: f64) -> (DVec3, DVec3) {
        let (t0, t1) = self.curve.domain();
        let ss = if self.reversed { 1.0 - s } else { s };
        let e = self.curve.evaluate(t0 + ss * (t1 - t0));
        let sign = if self.reversed { -1.0 } else { 1.0 };
        (e.point, e.d1 * ((t1 - t0) * sign))
    }

    fn point(&self, s: f64) -> DVec3 {
        self.eval(s).0
    }
}

/// Side indices follow `[U0, U1, V0, V1]`.
#[inline]
fn opposite_side(side: usize) -> usize {
    side ^ 1
}

/// Control-grid index of the entry at `depth` rows inside `side`, `a` along the edge.
#[inline]
fn side_entry(side: usize, depth: usize, a: usize, nu: usize, nv: usize) -> usize {
    match side {
        0 => depth * nv + a,
        1 => (nu - 1 - depth) * nv + a,
        2 => a * nv + depth,
        _ => a * nv + (nv - 1 - depth),
    }
}

#[inline]
fn entry_depth(side: usize, i: usize, j: usize, nu: usize, nv: usize) -> usize {
    match side {
        0 => i,
        1 => nu - 1 - i,
        2 => j,
        _ => nv - 1 - j,
    }
}

/// Smallest depth at which any side other than `exclude` locks entry `(i, j)`.
fn owner_depth(
    i: usize,
    j: usize,
    locked: &[usize; 4],
    nu: usize,
    nv: usize,
    exclude: usize,
) -> Option<usize> {
    (0..4)
        .filter(|&s| s != exclude)
        .filter_map(|s| {
            let d = entry_depth(s, i, j, nu, nv);
            (d < locked[s]).then_some(d)
        })
        .min()
}

/// `(u, v)` on the unit square of normalized edge parameter `s` on `side`.
#[inline]
fn side_uv(side: usize, s: f64) -> (f64, f64) {
    match side {
        0 => (0.0, s),
        1 => (1.0, s),
        2 => (s, 0.0),
        _ => (s, 1.0),
    }
}

/// Inward cross-boundary derivative of order `d` at the boundary: coefficients of depth rows `0..=d`.
fn inward_coeffs(side: usize, d: usize, deg: usize, knots: &[f64], n: usize) -> Vec<f64> {
    let at_end = side == 1 || side == 3;
    let t = if at_end { knots[n] } else { knots[deg] };
    let span = find_knot_span(n, deg, t, knots);
    let ders = bspline_basis_derivs(span, t, deg, d, knots);
    let sign = if at_end && d % 2 == 1 { -1.0 } else { 1.0 };
    (0..=d)
        .map(|k| {
            let r = if at_end { deg - k } else { k };
            sign * ders[d][r]
        })
        .collect()
}

/// Inward cross derivatives `(first, second)` of a surface evaluation on `side`.
#[inline]
fn inward_derivs(side: usize, e: &SurfaceEval) -> (DVec3, DVec3) {
    match side {
        0 => (e.du, e.duu),
        1 => (-e.du, e.duu),
        2 => (e.dv, e.dvv),
        _ => (-e.dv, e.dvv),
    }
}

/// Unit normal `S_u × S_v` built from an inward cross derivative and the edge tangent.
fn normal_from_cross(side: usize, cross: DVec3, edge_tan: DVec3) -> Option<DVec3> {
    let (su, sv) = match side {
        0 => (cross, edge_tan),
        1 => (-cross, edge_tan),
        2 => (edge_tan, cross),
        _ => (edge_tan, -cross),
    };
    let n = su.cross(sv);
    (n.length() > 1e-300).then(|| n.normalize())
}

enum PreparedSource<'a> {
    Adjacent {
        surface: &'a NurbsSurface,
        edge: EdgeSide,
        iso: NurbsCurve,
        alpha0: f64,
        alpha1: f64,
    },
    Tangent {
        dir: DVec3,
        mag0: f64,
        mag1: f64,
        kappa: f64,
    },
}

/// Cross-boundary target data at one edge station.
struct CrossSample {
    b1: DVec3,
    b2: DVec3,
    /// Reference unit normal (adjacent surface normal), if any.
    ref_normal: Option<DVec3>,
    /// Reference normal curvature across the edge (w.r.t. `ref_normal`, or the result normal).
    ref_kappa: f64,
}

fn adjacent_eval(
    surface: &NurbsSurface,
    edge: EdgeSide,
    iso: &NurbsCurve,
    point: DVec3,
) -> (f64, f64, SurfaceEval) {
    let (t, _, _) = iso.closest_point(point);
    let (u0, u1) = surface.domain_u();
    let (v0, v1) = surface.domain_v();
    let (u, v) = match edge {
        EdgeSide::U0 => (u0, t),
        EdgeSide::U1 => (u1, t),
        EdgeSide::V0 => (t, v0),
        EdgeSide::V1 => (t, v1),
    };
    (u, v, surface.evaluate(u, v))
}

#[inline]
fn adjacent_inward(edge: EdgeSide, e: &SurfaceEval) -> (DVec3, DVec3) {
    match edge {
        EdgeSide::U0 => (e.du, e.duu),
        EdgeSide::U1 => (-e.du, e.duu),
        EdgeSide::V0 => (e.dv, e.dvv),
        EdgeSide::V1 => (-e.dv, e.dvv),
    }
}

pub(super) fn iso_of_edge(surface: &NurbsSurface, edge: EdgeSide) -> Result<NurbsCurve, GeomError> {
    let (u0, u1) = surface.domain_u();
    let (v0, v1) = surface.domain_v();
    match edge {
        EdgeSide::U0 => surface.extract_iso_u(u0),
        EdgeSide::U1 => surface.extract_iso_u(u1),
        EdgeSide::V0 => surface.extract_iso_v(v0),
        EdgeSide::V1 => surface.extract_iso_v(v1),
    }
}

fn cross_sample(
    src: &PreparedSource<'_>,
    side: usize,
    t: f64,
    point: DVec3,
    edge_tan: DVec3,
) -> Result<CrossSample, GeomError> {
    match src {
        PreparedSource::Adjacent {
            surface,
            edge,
            iso,
            alpha0,
            alpha1,
        } => {
            let alpha = (1.0 - t) * alpha0 + t * alpha1;
            let (u, v, e) = adjacent_eval(surface, *edge, iso, point);
            let (ac, acc) = adjacent_inward(*edge, &e);
            let n = robust_normal(*surface, u, v);
            let l2 = ac.length_squared();
            if l2 < 1e-300 {
                return Err(GeomError::InvalidParameter(
                    "adjacent surface has a vanishing cross-boundary derivative",
                ));
            }
            Ok(CrossSample {
                b1: ac * (-alpha),
                b2: acc * (alpha * alpha),
                ref_normal: n,
                ref_kappa: n.map(|n| n.dot(acc) / l2).unwrap_or(0.0),
            })
        }
        PreparedSource::Tangent {
            dir,
            mag0,
            mag1,
            kappa,
        } => {
            let mag = (1.0 - t) * mag0 + t * mag1;
            let b1 = *dir * mag;
            let n = normal_from_cross(side, b1, edge_tan).ok_or(GeomError::InvalidParameter(
                "cross-tangent direction is parallel to the boundary curve",
            ))?;
            Ok(CrossSample {
                b1,
                b2: n * (kappa * mag * mag),
                ref_normal: None,
                ref_kappa: *kappa,
            })
        }
    }
}

/// Inward corner tangents of the two boundary curves touching `side` at `t = 0` and `t = 1`,
/// present only when the corresponding adjacent edge is locked (`G0`/`G1`/`G2`).
fn corner_inward_tangents(
    side: usize,
    oriented: &[OrientedCurve<'_>; 4],
    locked: &[usize; 4],
) -> [Option<DVec3>; 2] {
    let (adj0, adj1, at_end) = match side {
        0 => (2, 3, false),
        1 => (2, 3, true),
        2 => (0, 1, false),
        _ => (0, 1, true),
    };
    let s_eval = if at_end { 1.0 } else { 0.0 };
    let sign = if at_end { -1.0 } else { 1.0 };
    [adj0, adj1].map(|adj| (locked[adj] > 0).then(|| oriented[adj].eval(s_eval).1 * sign))
}

fn prepare_source<'a>(
    c: &'a SquareEdgeConstraint,
    side: usize,
    oriented: &[OrientedCurve<'_>; 4],
    locked: &[usize; 4],
) -> Result<Option<PreparedSource<'a>>, GeomError> {
    if c.continuity < BoundaryContinuity::G1 {
        return Ok(None);
    }
    let Some(src) = &c.source else {
        return Err(GeomError::InvalidParameter(
            "G1/G2 square edges require a cross-boundary source",
        ));
    };
    let this = &oriented[side];
    let opp = &oriented[opposite_side(side)];
    let stations = linspace(0.0, 1.0, 17);
    let mean_cross: f64 = stations
        .iter()
        .map(|&s| (opp.point(s) - this.point(s)).length())
        .sum::<f64>()
        / stations.len() as f64;
    if !mean_cross.is_finite() || mean_cross <= 1e-300 {
        return Err(GeomError::InvalidParameter(
            "opposite square boundaries coincide",
        ));
    }
    let corner_inw = corner_inward_tangents(side, oriented, locked);
    match src {
        CrossBoundarySource::Adjacent { surface, edge } => {
            let iso = iso_of_edge(surface, *edge)?;
            let mut mean_ac = 0.0;
            for &s in &stations {
                let (_, _, e) = adjacent_eval(surface, *edge, &iso, this.point(s));
                mean_ac += adjacent_inward(*edge, &e).0.length();
            }
            mean_ac /= stations.len() as f64;
            if !mean_ac.is_finite() || mean_ac <= 1e-300 {
                return Err(GeomError::InvalidParameter(
                    "adjacent surface has a vanishing cross-boundary derivative",
                ));
            }
            let base_alpha = mean_cross / mean_ac;
            let corner_alpha = |idx: usize, t_end: f64| -> f64 {
                if let Some(inw) = corner_inw[idx] {
                    let (_, _, e) = adjacent_eval(surface, *edge, &iso, this.point(t_end));
                    let ac = adjacent_inward(*edge, &e).0;
                    let l2 = ac.length_squared();
                    if l2 > 1e-300 {
                        let a = inw.dot(-ac) / l2;
                        if a.is_finite() && a > 1e-6 * base_alpha && a < 1e3 * base_alpha {
                            return c.tangent_scale * a;
                        }
                    }
                }
                c.tangent_scale * base_alpha
            };
            let alpha0 = corner_alpha(0, 0.0);
            let alpha1 = corner_alpha(1, 1.0);
            Ok(Some(PreparedSource::Adjacent {
                surface,
                edge: *edge,
                iso,
                alpha0,
                alpha1,
            }))
        }
        CrossBoundarySource::CrossTangent {
            direction,
            normal_curvature,
        } => {
            let dlen = direction.length();
            if !dlen.is_finite() || dlen <= 1e-300 || !normal_curvature.is_finite() {
                return Err(GeomError::InvalidParameter(
                    "cross-tangent direction must be non-zero and curvature finite",
                ));
            }
            let mut dir = direction.normalize();
            if dir.dot(opp.point(0.5) - this.point(0.5)) < 0.0 {
                dir = -dir;
            }
            let corner_mag = |idx: usize| -> f64 {
                if let Some(inw) = corner_inw[idx] {
                    let m = inw.dot(dir);
                    if m.is_finite() && m > 1e-6 * mean_cross && m < 1e3 * mean_cross {
                        return c.tangent_scale * m;
                    }
                }
                c.tangent_scale * mean_cross
            };
            Ok(Some(PreparedSource::Tangent {
                dir,
                mag0: corner_mag(0),
                mag1: corner_mag(1),
                kappa: *normal_curvature,
            }))
        }
    }
}

fn orient_square<'a>(curves: [&'a dyn ParametricCurve; 4]) -> [OrientedCurve<'a>; 4] {
    let mut best_cost = f64::INFINITY;
    let mut best_mask = 0usize;
    for mask in 0..16usize {
        let oc = |k: usize| OrientedCurve {
            curve: curves[k],
            reversed: mask & (1 << k) != 0,
        };
        let (cu0, cu1, cv0, cv1) = (oc(0), oc(1), oc(2), oc(3));
        let cost = (cu0.point(0.0) - cv0.point(0.0)).length()
            + (cu0.point(1.0) - cv1.point(0.0)).length()
            + (cu1.point(0.0) - cv0.point(1.0)).length()
            + (cu1.point(1.0) - cv1.point(1.0)).length();
        if cost < best_cost {
            best_cost = cost;
            best_mask = mask;
        }
    }
    std::array::from_fn(|k| OrientedCurve {
        curve: curves[k],
        reversed: best_mask & (1 << k) != 0,
    })
}

/// Alias **Square**: builds a 4-sided Class-A `NurbsSurface` of exact Explicit Control
/// `(deg_u, deg_v, spans_u, spans_v)` from boundary `curves` ordered `[U0, U1, V0, V1]`
/// (`U0`/`U1` run along `v`, `V0`/`V1` run along `u`; orientation is detected automatically).
///
/// Each edge carries a [`SquareEdgeConstraint`]: `Free` edges are least-squares approximated,
/// `G0` edges lock the boundary control row to a corner-locked fit of the curve, and `G1`/`G2`
/// edges additionally lock the first/second inner rows from the cross-boundary tangent and
/// second-derivative field of the source (adjacent surface continuation `B' = −α A_c`,
/// `B'' = α² A_cc`, or an explicit cross tangent with prescribed normal curvature). Rows shared by
/// two constrained edges at a corner are averaged (twist compatibility). The interior is fitted to
/// the bilinearly blended Coons patch of the boundary by exact separable least squares.
pub fn square_surface(
    curves: [&dyn ParametricCurve; 4],
    constraints: &[SquareEdgeConstraint; 4],
    control: SurfaceExplicitControl,
) -> Result<SquareSurfaceResult, GeomError> {
    control.validate()?;
    let (deg_u, deg_v) = (control.deg_u, control.deg_v);
    let (nu, nv) = (control.nu(), control.nv());
    let locked: [usize; 4] = std::array::from_fn(|s| constraints[s].continuity.locked_rows());
    for (s, c) in constraints.iter().enumerate() {
        if !(c.tangent_scale > 0.0 && c.tangent_scale.is_finite()) {
            return Err(GeomError::InvalidParameter(
                "square edge tangent_scale must be positive",
            ));
        }
        let deg_cross = if s < 2 { deg_u } else { deg_v };
        if locked[s] > deg_cross + 1 {
            return Err(GeomError::InvalidParameter(
                "degree across the edge is too low for the requested boundary continuity",
            ));
        }
    }
    if locked[0] + locked[1] > nu || locked[2] + locked[3] > nv {
        return Err(GeomError::InvalidParameter(
            "not enough control rows for the requested boundary continuity: raise degree or spans",
        ));
    }

    let oriented = orient_square(curves);
    let c00 = 0.5 * (oriented[0].point(0.0) + oriented[2].point(0.0));
    let c01 = 0.5 * (oriented[0].point(1.0) + oriented[3].point(0.0));
    let c10 = 0.5 * (oriented[1].point(0.0) + oriented[2].point(1.0));
    let c11 = 0.5 * (oriented[1].point(1.0) + oriented[3].point(1.0));
    let side_corners = [[c00, c01], [c10, c11], [c00, c10], [c01, c11]];

    let knots_u = uniform_knots(deg_u, control.spans_u, 0.0, 1.0);
    let knots_v = uniform_knots(deg_v, control.spans_v, 0.0, 1.0);

    let mut prepared: Vec<Option<PreparedSource<'_>>> = Vec::with_capacity(4);
    for (s, c) in constraints.iter().enumerate() {
        prepared.push(prepare_source(c, s, &oriented, &locked)?);
    }

    let mut ctrl = vec![DVec3::ZERO; nu * nv];
    for d in 0..3 {
        let mut acc = vec![DVec3::ZERO; nu * nv];
        let mut cnt = vec![0u32; nu * nv];
        for s in 0..4 {
            if locked[s] <= d {
                continue;
            }
            let along_u = s >= 2;
            let (deg_a, knots_a, n_a) = if along_u {
                (deg_u, &knots_u, nu)
            } else {
                (deg_v, &knots_v, nv)
            };
            let (deg_c, knots_c, n_c) = if along_u {
                (deg_v, &knots_v, nv)
            } else {
                (deg_u, &knots_u, nu)
            };
            let coeffs = inward_coeffs(s, d, deg_c, knots_c, n_c);
            let params = linspace(0.0, 1.0, (6 * n_a).max(40));
            let basis = Collocation::new(deg_a, knots_a, n_a, &params, None);
            let mut targets = Vec::with_capacity(params.len());
            for &t in &params {
                let (p, tan) = oriented[s].eval(t);
                let target = match (d, &prepared[s]) {
                    (0, _) => p,
                    (_, Some(src)) => {
                        let cs = cross_sample(src, s, t, p, tan)?;
                        if d == 1 { cs.b1 } else { cs.b2 }
                    }
                    (_, None) => unreachable!("G1/G2 edges always carry a prepared source"),
                };
                targets.push(target);
            }
            let mut locked_y: Vec<Option<DVec3>> = vec![None; n_a];
            for (a, slot) in locked_y.iter_mut().enumerate() {
                let e = side_entry(s, d, a, nu, nv);
                let (i, j) = (e / nv, e % nv);
                if d == 0 && (a == 0 || a == n_a - 1) {
                    ctrl[e] = side_corners[s][usize::from(a != 0)];
                    *slot = Some(ctrl[e]);
                    continue;
                }
                if matches!(owner_depth(i, j, &locked, nu, nv, s), Some(o) if o < d) {
                    let y = (0..=d).fold(DVec3::ZERO, |acc, k| {
                        acc + ctrl[side_entry(s, k, a, nu, nv)] * coeffs[k]
                    });
                    *slot = Some(y);
                }
            }
            let y = ls_fit_locked(&basis, &targets, &locked_y)?;
            for a in 0..n_a {
                if locked_y[a].is_some() {
                    continue;
                }
                let lower = (0..d).fold(DVec3::ZERO, |acc, k| {
                    acc + ctrl[side_entry(s, k, a, nu, nv)] * coeffs[k]
                });
                let e = side_entry(s, d, a, nu, nv);
                acc[e] += (y[a] - lower) / coeffs[d];
                cnt[e] += 1;
            }
        }
        for e in 0..nu * nv {
            if cnt[e] > 0 {
                ctrl[e] = acc[e] / f64::from(cnt[e]);
            }
        }
    }

    // Interior: exact separable least squares against the bilinear Coons patch.
    let ir = (locked[0], nu - locked[1]);
    let jr = (locked[2], nv - locked[3]);
    if ir.0 < ir.1 && jr.0 < jr.1 {
        let pu = linspace(0.0, 1.0, (4 * nu).max(24));
        let pv = linspace(0.0, 1.0, (4 * nv).max(24));
        let bu = Collocation::new(deg_u, &knots_u, nu, &pu, None);
        let bv = Collocation::new(deg_v, &knots_v, nv, &pv, None);
        let cu0: Vec<DVec3> = pv.iter().map(|&v| oriented[0].point(v)).collect();
        let cu1: Vec<DVec3> = pv.iter().map(|&v| oriented[1].point(v)).collect();
        let mut targets = Vec::with_capacity(pu.len() * pv.len());
        for &u in &pu {
            let cv0 = oriented[2].point(u);
            let cv1 = oriented[3].point(u);
            for (l, &v) in pv.iter().enumerate() {
                let bil = c00 * ((1.0 - u) * (1.0 - v))
                    + c10 * (u * (1.0 - v))
                    + c01 * ((1.0 - u) * v)
                    + c11 * (u * v);
                targets.push(cv0 * (1.0 - v) + cv1 * v + cu0[l] * (1.0 - u) + cu1[l] * u - bil);
            }
        }
        tensor_fit_rect(&bu, &bv, &targets, &mut ctrl, ir, jr)?;
    }

    let surface = NurbsSurface::new(
        deg_u,
        deg_v,
        knots_u,
        knots_v,
        nu,
        nv,
        &ctrl,
        &vec![1.0; nu * nv],
    )?;

    // Certification metrics.
    let mut max_gap = 0.0_f64;
    let mut max_g1 = 0.0_f64;
    let mut max_g2 = 0.0_f64;
    for s in 0..4 {
        for &t in &linspace(0.0, 1.0, 65) {
            let (p, tan) = oriented[s].eval(t);
            let (u, v) = side_uv(s, t);
            let e = surface.evaluate(u, v);
            max_gap = max_gap.max((e.point - p).length());
            let Some(src) = &prepared[s] else {
                continue;
            };
            let Some(n) = robust_normal(&surface, u, v) else {
                continue;
            };
            let (b1, b2) = inward_derivs(s, &e);
            let cs = cross_sample(src, s, t, p, tan)?;
            let (g1, kref) = match (src, cs.ref_normal) {
                (PreparedSource::Adjacent { .. }, Some(rn)) => {
                    let dot = n.dot(rn);
                    let k = if dot < 0.0 {
                        -cs.ref_kappa
                    } else {
                        cs.ref_kappa
                    };
                    (unoriented_angle_deg(n, rn), k)
                }
                (PreparedSource::Tangent { dir, .. }, _) => (
                    n.dot(*dir).abs().clamp(0.0, 1.0).asin().to_degrees(),
                    cs.ref_kappa,
                ),
                _ => continue,
            };
            max_g1 = max_g1.max(g1);
            if constraints[s].continuity == BoundaryContinuity::G2 && b1.length_squared() > 1e-300 {
                let k_ours = n.dot(b2) / b1.length_squared();
                max_g2 = max_g2.max((k_ours - kref).abs());
            }
        }
    }
    Ok(SquareSurfaceResult {
        surface,
        max_boundary_gap: max_gap,
        max_g1_deg: max_g1,
        max_g2_err: max_g2,
    })
}
