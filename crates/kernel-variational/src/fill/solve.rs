//! The surface of least bending on one grid.

use kernel_geom::{NurbsSurface, ParametricSurface, SurfaceEval, TrimLoop2D};
use kernel_math::{DVec2, DVec3};

use crate::band::BandCholesky;
use crate::fill::boundary::Boundary;
use crate::fill::error::FillError;
use crate::fill::grid::{Grid, Jet};
use crate::fill::surface::FillOptions;

/// Penalty on boundary rows. Multiplier updates remove the error it leaves, but slowly when it does
/// not clearly dominate the energy: at `1e5` the gap was still `3e-5` after 30 updates.
const PENALTY: f64 = 1e8;

/// Weak pull towards the natural cross-boundary flow. It picks the side of the tangent plane the
/// fill leaves on, which the tangent-plane condition alone leaves open.
pub(super) const FLOW_WEIGHT: f64 = 0.05;

/// Same pull when the caller asks for an explicit fullness.
pub(super) const FULLNESS_WEIGHT: f64 = 50.0;

pub(super) const MAX_FIXED_POINT_ITERS: usize = 20;

/// A boundary or guide point where the fill is constrained.
#[derive(Debug, Clone)]
pub(super) struct Station {
    pub(super) jet: Jet,
    pub(super) point: DVec3,
    pub(super) target: Option<(SurfaceEval, DVec3)>,
    /// Derivatives `1..=order` are matched across the boundary.
    pub(super) order: usize,
    pub(super) flow: Option<(DVec3, f64)>,
    /// Penalty per derivative order, scaled so that each has units of position.
    pub(super) weight: [f64; 4],
}

pub(super) struct LevelSolver<'a> {
    pub(super) stations: &'a [Station],
    pub(super) factor: BandCholesky,
    pub(super) dim: usize,
    /// Right-hand side that does not change between iterations.
    pub(super) fixed: Vec<f64>,
}

pub(super) fn add_vector(rhs: &mut [f64], jet: &Jet, k: usize, v: DVec3) {
    for (&n, f) in jet.nodes.iter().zip(&jet.phi[k]) {
        rhs[3 * n] += f * v.x;
        rhs[3 * n + 1] += f * v.y;
        rhs[3 * n + 2] += f * v.z;
    }
}

pub(super) fn boundary_stations(b: &Boundary, grid: &Grid) -> Result<Vec<Station>, FillError> {
    let n = b.sides.len();
    let compatible: Vec<bool> = (0..n).map(|c| b.corner_mismatch_deg(c) < 0.1).collect();
    let mut out = Vec::new();
    for (i, side) in b.sides.iter().enumerate() {
        let coarse: Vec<DVec2> = (0..=32).map(|k| b.uv_at(i, f64::from(k) / 32.0)).collect();
        let len: f64 = coarse.windows(2).map(|w| (w[1] - w[0]).length()).sum();
        let count = ((len / grid.min_cell()).ceil() as usize * (grid.deg + 1)).clamp(16, 400);
        for k in 0..=count {
            let s = k as f64 / count as f64;
            let e = b.sample(i, s);
            let (uv, d) = b.uv(i, s, &e);
            let speed = d.length();
            // Within one cell of a corner whose sides disagree, hold only the position. Otherwise
            // the least-squares compromise between the two tangent planes opens a gap.
            let h = grid.cell(uv);
            let near = |corner: DVec2| (uv - corner).length() <= h;
            let at_bad_corner = (!compatible[(i + n - 1) % n] && near(coarse[0]))
                || (!compatible[i] && near(coarse[32]));
            let wants = side.spec.continuity as usize;
            if wants > 0 && e.target.is_none() {
                return Err(FillError::DegenerateSide(i));
            }
            // Where the side runs straight up from the loop plane there is no crossing direction.
            let has_cross = speed > 1e-6 * e.tangent.length() && speed > 0.0;
            let order = if at_bad_corner || !has_cross {
                0
            } else {
                wants
            };
            let w = if has_cross {
                DVec2::new(-d.y, d.x) / speed
            } else {
                DVec2::ZERO
            };
            let ds =
                speed.max(1e-3 * len) / count as f64 * if k == 0 || k == count { 0.5 } else { 1.0 };
            let base = PENALTY * ds / h;
            let flow = (order > 0).then(|| {
                let (f, weight) = b.natural_flow(i, s, &e, w);
                match side.spec.fullness {
                    Some(x) => (f * x, FULLNESS_WEIGHT * ds),
                    None => (f, weight * ds),
                }
            });
            out.push(Station {
                jet: grid.jet(uv, w),
                point: e.point,
                target: e.target,
                order,
                flow,
                weight: [base, base * h * h, base * h.powi(4), base * h.powi(6)],
            });
        }
    }
    Ok(out)
}

pub(super) fn guide_station(grid: &Grid, uv: DVec2, point: DVec3) -> Station {
    Station {
        jet: grid.jet(uv, DVec2::ZERO),
        point,
        target: None,
        order: 0,
        flow: None,
        weight: [PENALTY, 0.0, 0.0, 0.0],
    }
}

pub(super) fn solve_level(
    b: &Boundary,
    grid: &Grid,
    options: &FillOptions,
    stations: &[Station],
    trim: &TrimLoop2D,
) -> Result<NurbsSurface, FillError> {
    let solver = LevelSolver::new(grid, options.tension, trim, stations)?;
    let guess = |i: usize| (stations[i].flow.map_or(DVec3::ZERO, |f| f.0), DVec3::ZERO);
    let mut load = None;
    if options.bubble != 0.0 {
        let p = grid.deg;
        let integral = |k: &[f64], i: usize| (k[i + p + 1] - k[i]) / (p + 1) as f64;
        let mut f = vec![0.0; solver.dim];
        for i in 0..grid.nu() {
            for j in 0..grid.nv() {
                let w = integral(&grid.ku, i) * integral(&grid.kv, j);
                let r = 3 * grid.node(i, j);
                f[r] = w * b.normal.x;
                f[r + 1] = w * b.normal.y;
                f[r + 2] = w * b.normal.z;
            }
        }
        let inside: Vec<DVec2> = (1..20)
            .flat_map(|i| (1..20).map(move |j| (i, j)))
            .map(|(i, j)| {
                DVec2::new(
                    b.extent.x * f64::from(i) / 20.0,
                    b.extent.y * f64::from(j) / 20.0,
                )
            })
            .filter(|&uv| trim.contains_point(uv))
            .collect();
        let flat = grid.surface(&solver.run(None, guess))?;
        let want = options.bubble.abs() / b.scale;
        let rise = |f: &[f64]| -> Result<f64, FillError> {
            let pushed = grid.surface(&solver.run(Some(f), guess))?;
            Ok(inside
                .iter()
                .map(|q| pushed.evaluate(q.x, q.y).point - flat.evaluate(q.x, q.y).point)
                .map(|d| d.dot(b.normal).abs())
                .fold(0.0, f64::max))
        };
        // The height is proportional to the load up to the change in the curvature targets, so a
        // second pass corrects what the first leaves.
        f.iter_mut().for_each(|x| *x *= options.bubble.signum());
        for _ in 0..2 {
            let got = rise(&f)?;
            if !(got.is_finite() && got > 0.0) {
                return Err(FillError::SolverFailed(
                    "the loop leaves no room for a bubble",
                ));
            }
            f.iter_mut().for_each(|x| *x *= want / got);
        }
        load = Some(f);
    }
    let ctrl = solver.run(load.as_deref(), guess);
    Ok(grid.surface(&ctrl)?)
}
