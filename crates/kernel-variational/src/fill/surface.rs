//! Alias **N-Sided / Fill / xNURBS**: fills a closed loop of NURBS curves, surface edges and
//! curves-on-surface with one adaptive multi-span [`NurbsSurface`].
//!
//! Four well-separated sides map to the natural edges of an untrimmed surface. Any other loop is
//! laid out in a planar parameter domain and returned as a [`TrimmedNurbsSurface`], the way xNURBS
//! does it, which avoids singular corners. [`FillResult::to_patches`] converts the result to a
//! network of untrimmed four-sided patches.
//!
//! Continuity is imposed geometrically. Along a boundary with unit normal `n`, and for a parameter
//! direction `w` crossing it, the `k`-th derivative of the fill satisfies `n · D_wᵏS = n · D_wᵏT`,
//! where `T` is the neighbour followed along the matching path. This is linear in the control
//! points once the lower-order derivatives are known, so those are updated by fixed-point iteration
//! against a single factorization.

use kernel_class_a::{Continuity, path_normal_derivs};
use kernel_geom::numeric::uniform_knots;
use kernel_geom::{NurbsCurve, NurbsSurface, ParametricCurve, TrimLoop2D, TrimmedNurbsSurface};
use kernel_math::{DVec2, DVec3};

use crate::fill::boundary::{Boundary, Layout};
use crate::fill::certify::{FillSideReport, certify, refine};
use crate::fill::error::FillError;
use crate::fill::grid::Grid;
use crate::fill::sides::FillSide;
use crate::fill::solve::{
    LevelSolver, MAX_FIXED_POINT_ITERS, Station, add_vector, boundary_stations, guide_station,
    solve_level,
};

/// How the loop is laid out in the parameter domain.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum FillDomain {
    /// Four-sided when there are four sides with clear corners, trimmed otherwise.
    Auto,
    /// Sides are the natural edges of an untrimmed surface (exactly four sides).
    FourSided,
    /// The fill is a larger surface trimmed by the loop (any number of sides).
    Trimmed,
}

#[derive(Debug, Clone)]
pub struct FillOptions {
    /// Polynomial degree in both directions, `3..=5`. `G3` needs at least 4.
    pub degree: usize,
    pub domain: FillDomain,
    pub initial_spans: usize,
    /// Refinement stops once a direction has this many spans.
    pub max_spans: usize,
    pub max_refinements: usize,
    pub tol_position: f64,
    pub tol_angle_deg: f64,
    pub tol_curvature: f64,
    pub tol_curvature_rate: f64,
    /// Membrane weight. `0` gives the smoothest fill, larger values pull it taut.
    pub tension: f64,
    /// Height by which to push the middle along the loop normal (right-handed about the loop, in
    /// model units) without changing the boundary conditions.
    pub bubble: f64,
    /// Points the fill passes through.
    pub guide_points: Vec<DVec3>,
    /// Curves the fill passes through.
    pub guide_curves: Vec<NurbsCurve>,
    /// Largest accepted gap between consecutive sides.
    pub loop_tol: f64,
}

impl Default for FillOptions {
    fn default() -> Self {
        Self {
            degree: 4,
            domain: FillDomain::Auto,
            initial_spans: 4,
            max_spans: 20,
            max_refinements: 6,
            tol_position: 1e-4,
            tol_angle_deg: 0.05,
            tol_curvature: 1e-2,
            tol_curvature_rate: 5e-2,
            tension: 0.0,
            bubble: 0.0,
            guide_points: Vec::new(),
            guide_curves: Vec::new(),
            loop_tol: 1e-4,
        }
    }
}

#[derive(Debug, Clone)]
pub struct FillResult {
    /// The fill. For a four-sided domain the trim loop is the natural boundary.
    pub surface: TrimmedNurbsSurface,
    /// `true` when the sides are the natural edges of `surface.surface`.
    pub is_four_sided: bool,
    /// Number of solves, counting the first.
    pub levels: usize,
    /// Every side and guide is within tolerance. Check this: the best surface found is returned
    /// even when the span limit or incompatible corners prevent it.
    pub converged: bool,
    pub sides: Vec<FillSideReport>,
    pub max_guide_gap: f64,
    /// Largest angle between the tangent planes two sides ask for at a shared corner. No smooth
    /// fill can meet both sides there when this exceeds the angle tolerance.
    pub max_corner_mismatch_deg: f64,
    pub(super) boundary: Boundary,
}

/// Unit component of `v` perpendicular to `axis`, or zero.
pub(super) fn reject(v: DVec3, axis: DVec3) -> DVec3 {
    let a2 = axis.length_squared();
    let r = if a2 > 0.0 {
        v - axis * (v.dot(axis) / a2)
    } else {
        v
    };
    if r.length() > 1e-9 * v.length() {
        r.normalize()
    } else {
        DVec3::ZERO
    }
}

impl<'a> LevelSolver<'a> {
    pub(super) fn new(
        grid: &Grid,
        tension: f64,
        trim: &TrimLoop2D,
        stations: &'a [Station],
    ) -> Result<Self, FillError> {
        let mut a = grid.energy(tension, trim);
        let dim = 3 * grid.nu() * grid.nv();
        let mut fixed = vec![0.0; dim];
        for st in stations {
            let nodes = &st.jet.nodes;
            let mut iso = |k: usize, w: f64| {
                for (&r, fr) in nodes.iter().zip(&st.jet.phi[k]) {
                    for (&c, fc) in nodes.iter().zip(&st.jet.phi[k]) {
                        if c <= r {
                            for comp in 0..3 {
                                a.add(3 * r + comp, 3 * c + comp, w * fr * fc);
                            }
                        }
                    }
                }
            };
            iso(0, st.weight[0]);
            if let Some((flow, w)) = st.flow {
                iso(1, w);
                add_vector(&mut fixed, &st.jet, 1, flow * w);
            }
            let Some((_, n)) = st.target else { continue };
            let n = [n.x, n.y, n.z];
            for k in 1..=st.order {
                for (&r, fr) in nodes.iter().zip(&st.jet.phi[k]) {
                    for (&c, fc) in nodes.iter().zip(&st.jet.phi[k]) {
                        if c > r {
                            continue;
                        }
                        let w = st.weight[k] * fr * fc;
                        for (ci, ni) in n.iter().enumerate() {
                            for (cj, nj) in n.iter().enumerate() {
                                a.add(3 * r + ci, 3 * c + cj, w * ni * nj);
                            }
                        }
                    }
                }
            }
        }
        Ok(Self {
            stations,
            factor: a.factor().map_err(FillError::SolverFailed)?,
            dim,
            fixed,
        })
    }

    fn solve(&self, rhs: &[f64]) -> Vec<DVec3> {
        let x = self.factor.solve(rhs);
        (0..self.dim / 3)
            .map(|i| DVec3::new(x[3 * i], x[3 * i + 1], x[3 * i + 2]))
            .collect()
    }

    /// Method-of-multipliers iteration that also updates the curvature targets. `guess` supplies
    /// the first derivatives for the first curvature targets.
    pub(super) fn run(
        &self,
        load: Option<&[f64]>,
        guess: impl Fn(usize) -> (DVec3, DVec3),
    ) -> Vec<DVec3> {
        let n = self.stations.len();
        let mut lam_p = vec![DVec3::ZERO; n];
        let mut lam_n = vec![[0.0_f64; 4]; n];
        let mut derivs: Vec<(DVec3, DVec3)> = (0..n).map(&guess).collect();
        let mut ctrl: Vec<DVec3> = vec![DVec3::ZERO; self.dim / 3];
        for _ in 0..MAX_FIXED_POINT_ITERS {
            let mut rhs = self.fixed.clone();
            if let Some(l) = load {
                rhs.iter_mut().zip(l).for_each(|(r, l)| *r += l);
            }
            let mut targets = vec![[0.0; 3]; n];
            for (i, st) in self.stations.iter().enumerate() {
                add_vector(&mut rhs, &st.jet, 0, st.point * st.weight[0] + lam_p[i]);
                if let (Some((t, nrm)), true) = (&st.target, st.order > 0) {
                    targets[i] = path_normal_derivs(t, *nrm, derivs[i].0, derivs[i].1);
                    for k in 1..=st.order {
                        let c = targets[i][k - 1] * st.weight[k] + lam_n[i][k];
                        add_vector(&mut rhs, &st.jet, k, *nrm * c);
                    }
                }
            }
            let next = self.solve(&rhs);
            let change = next
                .iter()
                .zip(&ctrl)
                .map(|(a, b)| (*a - *b).length())
                .fold(0.0_f64, f64::max);
            ctrl = next;
            for (i, st) in self.stations.iter().enumerate() {
                lam_p[i] += (st.point - st.jet.eval(0, &ctrl)) * st.weight[0];
                if let (Some((_, nrm)), true) = (&st.target, st.order > 0) {
                    derivs[i] = (st.jet.eval(1, &ctrl), st.jet.eval(2, &ctrl));
                    for k in 1..=st.order {
                        let r = targets[i][k - 1] - nrm.dot(st.jet.eval(k, &ctrl));
                        lam_n[i][k] += r * st.weight[k];
                    }
                }
            }
            if change < 1e-9 {
                break;
            }
        }
        ctrl
    }
}

fn validate(options: &FillOptions, sides: &[FillSide]) -> Result<(), FillError> {
    if !(3..=5).contains(&options.degree) {
        return Err(FillError::InvalidInput("fill degree must be 3, 4 or 5"));
    }
    if options.degree < 4 && sides.iter().any(|s| s.continuity == Continuity::G3) {
        return Err(FillError::InvalidInput("G3 needs degree 4 or 5"));
    }
    if options.initial_spans == 0 || options.max_spans < options.initial_spans {
        return Err(FillError::InvalidInput(
            "span counts must satisfy 1 <= initial_spans <= max_spans",
        ));
    }
    if options.max_spans > 64 {
        return Err(FillError::InvalidInput("max_spans must not exceed 64"));
    }
    let positive = [
        options.tol_position,
        options.tol_angle_deg,
        options.tol_curvature,
        options.tol_curvature_rate,
        options.loop_tol,
    ];
    if positive.iter().any(|t| !(t.is_finite() && *t > 0.0)) {
        return Err(FillError::InvalidInput("tolerances must be positive"));
    }
    if !(options.tension.is_finite() && options.tension >= 0.0 && options.bubble.is_finite()) {
        return Err(FillError::InvalidInput(
            "tension must be non-negative and bubble finite",
        ));
    }
    Ok(())
}

/// Fills the closed loop formed by `sides`, in order, with one surface.
///
/// Side directions are detected automatically. The surface is refined where its boundary error is
/// largest until every side meets the tolerances in `options` or the span limit is reached;
/// [`FillResult::converged`] says which, and [`FillResult::sides`] holds the measured values.
pub fn fill_surface(sides: &[FillSide], options: &FillOptions) -> Result<FillResult, FillError> {
    validate(options, sides)?;
    let b = Boundary::new(sides, options)?;
    let trim = b.trim_loop()?;
    let corner_mismatch = (0..b.sides.len())
        .map(|c| b.corner_mismatch_deg(c))
        .fold(0.0_f64, f64::max);

    let mut guides = options.guide_points.clone();
    for c in &options.guide_curves {
        let (t0, t1) = c.domain();
        guides.extend((0..=24).map(|k| c.evaluate(t0 + (t1 - t0) * f64::from(k) / 24.0).point));
    }
    let guides: Vec<DVec3> = guides.iter().map(|&p| (p - b.origin) / b.scale).collect();
    if guides.iter().any(|p| !p.length().is_finite()) {
        return Err(FillError::InvalidInput("guides must be finite"));
    }
    if guides
        .iter()
        .filter_map(|&p| b.project(p))
        .any(|uv| !trim.contains_point(uv))
    {
        return Err(FillError::InvalidInput("guides must lie inside the loop"));
    }

    let spans = |extent: f64| ((options.initial_spans as f64 * extent).ceil() as usize).max(1);
    let mut grid = Grid {
        deg: options.degree,
        ku: uniform_knots(options.degree, spans(b.extent.x), 0.0, b.extent.x),
        kv: uniform_knots(options.degree, spans(b.extent.y), 0.0, b.extent.y),
    };

    let mut previous: Option<NurbsSurface> = None;
    let mut level = 0;
    loop {
        level += 1;
        let mut stations = boundary_stations(&b, &grid)?;
        if !guides.is_empty() {
            // Without a plane to project on, guides attach where they are closest to the surface.
            if previous.is_none() && !matches!(b.layout, Layout::Plane { .. }) {
                previous = Some(solve_level(&b, &grid, options, &stations, &trim)?);
            }
            for &p in &guides {
                let uv = b.project(p).unwrap_or_else(|| {
                    previous.as_ref().map_or(b.extent * 0.5, |s| {
                        let (u, v, _, _) = s.closest_point(p);
                        DVec2::new(u, v)
                    })
                });
                stations.push(guide_station(&grid, uv, p));
            }
        }
        let surface = solve_level(&b, &grid, options, &stations, &trim)?;
        let (reports, marks) = certify(&b, &surface, &grid, options);
        let guide_gap = guides
            .iter()
            .map(|&p| surface.closest_point(p).3 * b.scale)
            .fold(0.0_f64, f64::max);
        let converged =
            guide_gap <= options.tol_position && reports.iter().all(|r| r.within_tolerance);
        if converged
            || level > options.max_refinements
            || !refine(&mut grid, &marks, options.max_spans)
        {
            let mut world = surface;
            for h in world.control_points_hom_mut() {
                let p = b.origin + h.truncate() * b.scale;
                *h = kernel_math::DVec4::new(p.x, p.y, p.z, 1.0);
            }
            return Ok(FillResult {
                surface: TrimmedNurbsSurface::with_trim_loops(world, trim, Vec::new())?,
                is_four_sided: matches!(b.layout, Layout::Square),
                levels: level,
                converged,
                sides: reports,
                max_guide_gap: guide_gap,
                max_corner_mismatch_deg: corner_mismatch,
                boundary: b,
            });
        }
        previous = Some(surface);
    }
}
