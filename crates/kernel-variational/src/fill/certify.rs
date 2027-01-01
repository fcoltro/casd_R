//! Measuring the result at its sides, and where the grid has to be finer.

use kernel_class_a::{Continuity, SurfaceSeamReport, measure_boundary_mismatch};
use kernel_geom::{NurbsSurface, ParametricSurface};
use kernel_math::{DVec2, find_knot_span};

use crate::fill::boundary::Boundary;
use crate::fill::grid::Grid;
use crate::fill::surface::FillOptions;

/// Measured continuity along one side, sampled between the stations used by the solver.
#[derive(Debug, Clone, Copy)]
pub struct FillSideReport {
    pub requested: Continuity,
    pub seam: SurfaceSeamReport,
    /// Whether the measured values meet the tolerances for `requested`.
    pub within_tolerance: bool,
}

/// Error at one check point relative to the tolerances, used to choose where to refine.
pub(super) struct Indicator {
    uv: DVec2,
    dir: DVec2,
    score: f64,
}

pub(super) fn certify(
    b: &Boundary,
    surface: &NurbsSurface,
    grid: &Grid,
    options: &FillOptions,
) -> (Vec<FillSideReport>, Vec<Indicator>) {
    let mut reports = Vec::new();
    let mut marks = Vec::new();
    let samples = (6 * grid.nu().max(grid.nv()) + 1).max(65);
    for (i, side) in b.sides.iter().enumerate() {
        let mut r = SurfaceSeamReport::empty(samples);
        let level = side.spec.continuity;
        for k in 0..samples {
            let s = k as f64 / (samples - 1) as f64;
            let e = b.sample(i, s);
            let (uv, d) = b.uv(i, s, &e);
            let f = surface.evaluate(uv.x, uv.y);
            let gap = (f.point - e.point).length() * b.scale;
            r.max_position_gap = r.max_position_gap.max(gap);
            let mut score = gap / options.tol_position;
            if let Some((t, n)) = &e.target {
                let mut m = measure_boundary_mismatch(&f, DVec2::new(-d.y, d.x), t, *n);
                // The solver works at unit size.
                m.cross_curvature /= b.scale;
                m.normal_curvature /= b.scale;
                m.curvature_rate /= b.scale.powi(2);
                r.include(&m);
                if level >= Continuity::G1 {
                    score = score.max(m.normal_angle_deg / options.tol_angle_deg);
                }
                if level >= Continuity::G2 {
                    score = score.max(m.normal_curvature / options.tol_curvature);
                }
                if level >= Continuity::G3 {
                    score = score.max(m.curvature_rate / options.tol_curvature_rate);
                }
            }
            marks.push(Indicator {
                uv,
                dir: d.normalize(),
                score,
            });
        }
        let ok = r.max_position_gap <= options.tol_position
            && (level < Continuity::G1 || r.max_normal_angle_deg <= options.tol_angle_deg)
            && (level < Continuity::G2 || r.max_normal_curvature_diff <= options.tol_curvature)
            && (level < Continuity::G3
                || r.max_cross_curvature_rate_diff <= options.tol_curvature_rate);
        reports.push(FillSideReport {
            requested: level,
            seam: r,
            within_tolerance: ok,
        });
    }
    (reports, marks)
}

/// Dörfler marking: bisects the fewest spans per direction that carry most of the error.
pub(super) fn refine(grid: &mut Grid, marks: &[Indicator], max_spans: usize) -> bool {
    const THETA: f64 = 0.8;
    let p = grid.deg;
    let mut changed = false;
    for axis in 0..2 {
        let knots = if axis == 0 {
            &mut grid.ku
        } else {
            &mut grid.kv
        };
        let n = knots.len() - p - 1;
        let mut eta = vec![0.0_f64; n];
        for m in marks.iter().filter(|m| m.score > 0.5) {
            let span = find_knot_span(n, p, m.uv[axis], knots);
            // Error along an edge is resolved mainly by knots crossing that edge.
            eta[span] += m.score.min(1e3).powi(2) * (0.05 + m.dir[axis].powi(2));
        }
        let total: f64 = eta.iter().sum();
        let mut order: Vec<usize> = (p..n).filter(|&s| eta[s] > 0.0).collect();
        order.sort_by(|a, b| eta[*b].total_cmp(&eta[*a]));
        let room = max_spans.saturating_sub(n - p);
        let mut covered = 0.0;
        let mut mids = Vec::new();
        for s in order.into_iter().take(room) {
            if covered >= THETA * total {
                break;
            }
            covered += eta[s];
            mids.push(0.5 * (knots[s] + knots[s + 1]));
        }
        changed |= !mids.is_empty();
        knots.extend(mids);
        knots.sort_by(f64::total_cmp);
    }
    changed
}
