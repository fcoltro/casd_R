use std::collections::{HashMap, HashSet};
use std::f64::consts::TAU;
use std::fmt;

use kernel_geom::{Axis3, GeomError, NurbsCurve, ParametricCurve, join_exact};
use kernel_math::{DVec2, DVec3, solve_spd_multi_rhs};

/// Strongly-typed 2D sketch point handle.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct Point2Id(pub usize);

/// Strongly-typed 2D sketch line segment handle.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct Line2Id(pub usize);

/// Strongly-typed 2D sketch circle handle.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct Circle2Id(pub usize);

/// Strongly-typed 2D sketch circular arc handle.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct Arc2Id(pub usize);

/// Strongly-typed 2D sketch B-spline handle.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct Spline2Id(pub usize);

/// 2D parametric sketch point `(x, y)`.
#[derive(Debug, Clone, Copy)]
pub struct Point2 {
    pub pos: DVec2,
    pub fixed: bool,
}

/// 2D line segment connecting two sketch points.
#[derive(Debug, Clone, Copy)]
pub struct Line2 {
    pub start: Point2Id,
    pub end: Point2Id,
    pub construction: bool,
}

/// 2D circle with a parametric center point and solvable radius.
#[derive(Debug, Clone, Copy)]
pub struct Circle2 {
    pub center: Point2Id,
    pub radius: f64,
    pub radius_fixed: bool,
    pub construction: bool,
}

/// 2D circular arc from `start` to `end` around `center` (implicitly constrains equal radii).
#[derive(Debug, Clone, Copy)]
pub struct Arc2 {
    pub center: Point2Id,
    pub start: Point2Id,
    pub end: Point2Id,
    pub ccw: bool,
}

/// 2D cubic B-spline sketch curve referencing parametric `Point2Id` control points.
#[derive(Debug, Clone)]
pub struct Spline2 {
    pub control_points: Vec<Point2Id>,
    pub closed: bool,
    pub construction: bool,
}

/// Industrial 2D geometric & dimensional sketch constraint vocabulary (GCS).
#[derive(Debug, Clone, Copy)]
pub enum Constraint2D {
    /// Pins point `pt` to exact 2D coordinate `target`.
    FixPoint { pt: Point2Id, target: DVec2 },
    /// Merges two points to identical `(x, y)` coordinates.
    Coincident { a: Point2Id, b: Point2Id },
    /// Forces line segment to be horizontal (`p2.y = p1.y`).
    Horizontal { line: Line2Id },
    /// Forces line segment to be vertical (`p2.x = p1.x`).
    Vertical { line: Line2Id },
    /// Prescribes Euclidean distance `||b - a|| = dist`.
    Distance { a: Point2Id, b: Point2Id, dist: f64 },
    /// Prescribes signed X offset `b.x - a.x = dx`.
    HorizontalDistance { a: Point2Id, b: Point2Id, dx: f64 },
    /// Prescribes signed Y offset `b.y - a.y = dy`.
    VerticalDistance { a: Point2Id, b: Point2Id, dy: f64 },
    /// Enforces two lines are parallel (`d1 × d2 = 0`).
    Parallel { l1: Line2Id, l2: Line2Id },
    /// Enforces two lines are perpendicular (`d1 · d2 = 0`).
    Perpendicular { l1: Line2Id, l2: Line2Id },
    /// Enforces signed angle from `l1` to `l2` equals `radians`.
    Angle { l1: Line2Id, l2: Line2Id, radians: f64 },
    /// Enforces two line segments have equal length (`|l1| = |l2|`).
    EqualLength { l1: Line2Id, l2: Line2Id },
    /// Prescribes circle radius.
    Radius { circle: Circle2Id, radius: f64 },
    /// Enforces line is tangent to circle (`perp_dist(center, line) = radius`).
    TangentLineCircle { line: Line2Id, circle: Circle2Id },
    /// Enforces point lies on circle (`||pt - center|| = radius`).
    PointOnCircle { pt: Point2Id, circle: Circle2Id },
    /// Enforces points `a` and `b` are mirror-symmetric across `axis`.
    Symmetric { a: Point2Id, b: Point2Id, axis: Line2Id },
}

/// Configuration for the Levenberg–Marquardt 2D Geometric Constraint Solver.
#[derive(Debug, Clone, Copy)]
pub struct SolverConfig {
    pub max_iterations: usize,
    pub residual_tol: f64,
    pub step_tol: f64,
    pub initial_lambda: f64,
}

impl Default for SolverConfig {
    fn default() -> Self {
        Self {
            max_iterations: 100,
            residual_tol: 1e-11,
            step_tol: 1e-13,
            initial_lambda: 1e-3,
        }
    }
}

/// Diagnostic result returned by `Sketch2D::solve`.
#[derive(Debug, Clone, Copy)]
pub struct SolveReport {
    pub converged: bool,
    pub iterations: usize,
    pub max_residual: f64,
    pub free_dofs: usize,
    pub constraint_equations: usize,
    /// `free_dofs - constraint_equations` (`0` = well-constrained, `> 0` = under-constrained, `< 0` = over-constrained).
    pub estimated_dof_remaining: isize,
}

/// Errors returned by sketch construction or solving.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum SketchError {
    NoClosedLoop,
    SolverDidNotConverge(String),
    InvalidGeometry(&'static str),
}

impl fmt::Display for SketchError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::NoClosedLoop => write!(f, "sketch contains no closed non-construction profile loop"),
            Self::SolverDidNotConverge(msg) => write!(f, "GCS solver failed to converge: {msg}"),
            Self::InvalidGeometry(msg) => write!(f, "invalid sketch geometry: {msg}"),
        }
    }
}

impl std::error::Error for SketchError {}

/// High-level constraint-system classification produced by rank-revealing QR analysis.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum SketchSolveStatus {
    UnderConstrained { remaining_dofs: usize },
    FullyConstrained,
    RedundantOnly { redundant_constraints: Vec<usize> },
    OverConstrained {
        conflicting_constraints: Vec<usize>,
        redundant_constraints: Vec<usize>,
    },
}

/// Complete numerical DOF, Jacobian rank, redundancy/conflict, and cluster report for a `Sketch2D`.
#[derive(Debug, Clone)]
pub struct SketchDiagnostics {
    pub total_free_dofs: usize,
    pub jacobian_rank: usize,
    pub remaining_dofs: usize,
    pub constraint_equations: usize,
    pub redundant_constraints: Vec<usize>,
    pub conflicting_constraints: Vec<usize>,
    pub cluster_count: usize,
    pub max_residual: f64,
    pub status: SketchSolveStatus,
}

/// Complete 2D Parametric Sketch with entities, constraints, Levenberg–Marquardt GCS solver,
/// rank-revealing QR diagnostics, cluster decomposition, and closed CCW loop extraction.
#[derive(Debug, Clone, Default)]
pub struct Sketch2D {
    pub points: Vec<Point2>,
    pub lines: Vec<Line2>,
    pub circles: Vec<Circle2>,
    pub arcs: Vec<Arc2>,
    pub splines: Vec<Spline2>,
    pub constraints: Vec<Constraint2D>,
}

/// Mapping of active solver state vector indices back to sketch entities.
struct DofMap {
    /// For each point `i`: `Some(dof_idx)` for `(x, y)` if free, `None` if fixed.
    pt_dof: Vec<Option<usize>>,
    /// For each circle `i`: `Some(dof_idx)` for `radius` if free, `None` if fixed.
    circ_dof: Vec<Option<usize>>,
    total_dofs: usize,
}

impl Sketch2D {
    pub fn new() -> Self {
        Self::default()
    }

    pub fn add_point(&mut self, x: f64, y: f64) -> Point2Id {
        let id = Point2Id(self.points.len());
        self.points.push(Point2 {
            pos: DVec2::new(x, y),
            fixed: false,
        });
        id
    }

    pub fn add_fixed_point(&mut self, x: f64, y: f64) -> Point2Id {
        let id = Point2Id(self.points.len());
        self.points.push(Point2 {
            pos: DVec2::new(x, y),
            fixed: true,
        });
        id
    }

    pub fn add_line(&mut self, start: Point2Id, end: Point2Id) -> Line2Id {
        let id = Line2Id(self.lines.len());
        self.lines.push(Line2 {
            start,
            end,
            construction: false,
        });
        id
    }

    pub fn add_construction_line(&mut self, start: Point2Id, end: Point2Id) -> Line2Id {
        let id = Line2Id(self.lines.len());
        self.lines.push(Line2 {
            start,
            end,
            construction: true,
        });
        id
    }

    pub fn add_circle(&mut self, center: Point2Id, radius: f64) -> Circle2Id {
        let id = Circle2Id(self.circles.len());
        self.circles.push(Circle2 {
            center,
            radius: radius.max(1e-6),
            radius_fixed: false,
            construction: false,
        });
        id
    }

    pub fn add_arc(&mut self, center: Point2Id, start: Point2Id, end: Point2Id, ccw: bool) -> Arc2Id {
        let id = Arc2Id(self.arcs.len());
        self.arcs.push(Arc2 {
            center,
            start,
            end,
            ccw,
        });
        id
    }

    pub fn constrain(&mut self, c: Constraint2D) {
        self.constraints.push(c);
    }

    #[inline]
    pub fn point(&self, id: Point2Id) -> DVec2 {
        self.points[id.0].pos
    }

    fn build_dof_map(&self) -> DofMap {
        let mut idx = 0usize;
        let mut pt_dof = Vec::with_capacity(self.points.len());
        for p in &self.points {
            if p.fixed {
                pt_dof.push(None);
            } else {
                pt_dof.push(Some(idx));
                idx += 2;
            }
        }
        let mut circ_dof = Vec::with_capacity(self.circles.len());
        for c in &self.circles {
            if c.radius_fixed {
                circ_dof.push(None);
            } else {
                circ_dof.push(Some(idx));
                idx += 1;
            }
        }
        DofMap {
            pt_dof,
            circ_dof,
            total_dofs: idx,
        }
    }

    fn pack_state(&self, map: &DofMap) -> Vec<f64> {
        let mut q = vec![0.0; map.total_dofs];
        for (i, &opt) in map.pt_dof.iter().enumerate() {
            if let Some(d) = opt {
                q[d] = self.points[i].pos.x;
                q[d + 1] = self.points[i].pos.y;
            }
        }
        for (i, &opt) in map.circ_dof.iter().enumerate() {
            if let Some(d) = opt {
                q[d] = self.circles[i].radius;
            }
        }
        q
    }

    fn unpack_state(&mut self, map: &DofMap, q: &[f64]) {
        for (i, &opt) in map.pt_dof.iter().enumerate() {
            if let Some(d) = opt {
                self.points[i].pos = DVec2::new(q[d], q[d + 1]);
            }
        }
        for (i, &opt) in map.circ_dof.iter().enumerate() {
            if let Some(d) = opt {
                self.circles[i].radius = q[d].abs().max(1e-8);
            }
        }
    }

    #[inline]
    fn eval_pt(&self, map: &DofMap, q: &[f64], id: Point2Id) -> DVec2 {
        if let Some(d) = map.pt_dof[id.0] {
            DVec2::new(q[d], q[d + 1])
        } else {
            self.points[id.0].pos
        }
    }

    #[inline]
    fn eval_radius(&self, map: &DofMap, q: &[f64], id: Circle2Id) -> f64 {
        if let Some(d) = map.circ_dof[id.0] {
            q[d]
        } else {
            self.circles[id.0].radius
        }
    }

    /// Evaluates the full nonlinear constraint residual vector `r(q)` for state `q`.
    fn eval_residuals(&self, map: &DofMap, q: &[f64], out: &mut Vec<f64>) {
        out.clear();
        let pt = |id: Point2Id| self.eval_pt(map, q, id);

        for &con in &self.constraints {
            match con {
                Constraint2D::FixPoint { pt: pid, target } => {
                    let p = pt(pid);
                    out.push(p.x - target.x);
                    out.push(p.y - target.y);
                }
                Constraint2D::Coincident { a, b } => {
                    let pa = pt(a);
                    let pb = pt(b);
                    out.push(pa.x - pb.x);
                    out.push(pa.y - pb.y);
                }
                Constraint2D::Horizontal { line } => {
                    let l = self.lines[line.0];
                    out.push(pt(l.end).y - pt(l.start).y);
                }
                Constraint2D::Vertical { line } => {
                    let l = self.lines[line.0];
                    out.push(pt(l.end).x - pt(l.start).x);
                }
                Constraint2D::Distance { a, b, dist } => {
                    let d = pt(b) - pt(a);
                    let len = (d.length_squared() + 1e-24).sqrt();
                    out.push(len - dist);
                }
                Constraint2D::HorizontalDistance { a, b, dx } => {
                    out.push((pt(b).x - pt(a).x) - dx);
                }
                Constraint2D::VerticalDistance { a, b, dy } => {
                    out.push((pt(b).y - pt(a).y) - dy);
                }
                Constraint2D::Parallel { l1, l2 } => {
                    let a = self.lines[l1.0];
                    let b = self.lines[l2.0];
                    let d1 = pt(a.end) - pt(a.start);
                    let d2 = pt(b.end) - pt(b.start);
                    let denom = (d1.length() * d2.length()).max(1e-12);
                    out.push((d1.x * d2.y - d1.y * d2.x) / denom);
                }
                Constraint2D::Perpendicular { l1, l2 } => {
                    let a = self.lines[l1.0];
                    let b = self.lines[l2.0];
                    let d1 = pt(a.end) - pt(a.start);
                    let d2 = pt(b.end) - pt(b.start);
                    let denom = (d1.length() * d2.length()).max(1e-12);
                    out.push(d1.dot(d2) / denom);
                }
                Constraint2D::Angle { l1, l2, radians } => {
                    let a = self.lines[l1.0];
                    let b = self.lines[l2.0];
                    let d1 = pt(a.end) - pt(a.start);
                    let d2 = pt(b.end) - pt(b.start);
                    let denom = (d1.length() * d2.length()).max(1e-12);
                    let cross = (d1.x * d2.y - d1.y * d2.x) / denom;
                    let dot = d1.dot(d2) / denom;
                    let (st, ct) = radians.sin_cos();
                    // sin(angle_actual - radians) = sin(a)cos(r) - cos(a)sin(r)
                    out.push(cross * ct - dot * st);
                }
                Constraint2D::EqualLength { l1, l2 } => {
                    let a = self.lines[l1.0];
                    let b = self.lines[l2.0];
                    let len1 = ((pt(a.end) - pt(a.start)).length_squared() + 1e-24).sqrt();
                    let len2 = ((pt(b.end) - pt(b.start)).length_squared() + 1e-24).sqrt();
                    out.push(len1 - len2);
                }
                Constraint2D::Radius { circle, radius } => {
                    out.push(self.eval_radius(map, q, circle) - radius);
                }
                Constraint2D::TangentLineCircle { line, circle } => {
                    let l = self.lines[line.0];
                    let c = self.circles[circle.0];
                    let p1 = pt(l.start);
                    let d = pt(l.end) - p1;
                    let len = d.length().max(1e-12);
                    let v = pt(c.center) - p1;
                    let perp_dist = (v.x * d.y - v.y * d.x).abs() / len;
                    let r = self.eval_radius(map, q, circle);
                    out.push(perp_dist - r);
                }
                Constraint2D::PointOnCircle { pt: pid, circle } => {
                    let c = self.circles[circle.0];
                    let d = pt(pid) - pt(c.center);
                    let len = (d.length_squared() + 1e-24).sqrt();
                    out.push(len - self.eval_radius(map, q, circle));
                }
                Constraint2D::Symmetric { a, b, axis } => {
                    let l = self.lines[axis.0];
                    let p0 = pt(l.start);
                    let dir = pt(l.end) - p0;
                    let len = dir.length().max(1e-12);
                    let u = dir / len;
                    let pa = pt(a);
                    let pb = pt(b);
                    let mid = (pa + pb) * 0.5;
                    let vm = mid - p0;
                    // 1. Midpoint lies on symmetry axis
                    out.push(vm.x * u.y - vm.y * u.x);
                    // 2. Segment (b - a) is perpendicular to symmetry axis
                    out.push((pb - pa).dot(u));
                }
            }
        }

        // Implicit circularity constraint for every Arc2: ||start - center|| = ||end - center||
        for arc in &self.arcs {
            let c = pt(arc.center);
            let r1 = ((pt(arc.start) - c).length_squared() + 1e-24).sqrt();
            let r2 = ((pt(arc.end) - c).length_squared() + 1e-24).sqrt();
            out.push(r1 - r2);
        }
    }

    /// Solves the 2D Geometric Constraint System via damped **Levenberg–Marquardt** nonlinear
    /// least squares (`(J^T J + λ diag(J^T J) + μ I) Δq = -J^T r`), updating all free points and
    /// circle radii in place. Handles under-, well-, and over-constrained sketches robustly.
    pub fn solve(&mut self, cfg: SolverConfig) -> SolveReport {
        let map = self.build_dof_map();
        let n = map.total_dofs;
        let mut q = self.pack_state(&map);
        let mut r = Vec::new();
        self.eval_residuals(&map, &q, &mut r);
        let m = r.len();

        let max_res = |v: &[f64]| v.iter().map(|x| x.abs()).fold(0.0_f64, f64::max);
        let cost = |v: &[f64]| 0.5 * v.iter().map(|x| x * x).sum::<f64>();

        if n == 0 || m == 0 || max_res(&r) <= cfg.residual_tol {
            return SolveReport {
                converged: max_res(&r) <= cfg.residual_tol,
                iterations: 0,
                max_residual: max_res(&r),
                free_dofs: n,
                constraint_equations: m,
                estimated_dof_remaining: n as isize - m as isize,
            };
        }

        let mut lambda = cfg.initial_lambda;
        let mut cur_cost = cost(&r);
        let mut jac = vec![0.0; m * n];
        let mut r_plus = Vec::with_capacity(m);
        let mut r_minus = Vec::with_capacity(m);
        let mut r_trial = Vec::with_capacity(m);
        let mut jtj = vec![0.0; n * n];
        let mut jtr = vec![0.0; n];
        let mut h_mat = vec![0.0; n * n];
        let mut q_trial = vec![0.0; n];

        let mut iters = 0usize;
        for iter in 1..=cfg.max_iterations {
            iters = iter;

            // High-accuracy central finite-difference Jacobian J (O(h^2) ~ 1e-13 accuracy)
            let h = 1e-6;
            let inv_2h = 0.5 / h;
            for col in 0..n {
                let saved = q[col];
                q[col] = saved + h;
                self.eval_residuals(&map, &q, &mut r_plus);
                q[col] = saved - h;
                self.eval_residuals(&map, &q, &mut r_minus);
                q[col] = saved;
                for row in 0..m {
                    jac[row * n + col] = (r_plus[row] - r_minus[row]) * inv_2h;
                }
            }

            // Assemble normal equations J^T J and -J^T r
            jtj.fill(0.0);
            jtr.fill(0.0);
            for (row, &rv) in r.iter().enumerate() {
                let row_off = row * n;
                for i in 0..n {
                    let ji = jac[row_off + i];
                    if ji == 0.0 {
                        continue;
                    }
                    jtr[i] -= ji * rv;
                    for j in i..n {
                        jtj[i * n + j] += ji * jac[row_off + j];
                    }
                }
            }
            for i in 0..n {
                for j in 0..i {
                    jtj[i * n + j] = jtj[j * n + i];
                }
            }

            let mut accepted = false;
            for _ in 0..14 {
                h_mat.copy_from_slice(&jtj);
                let iso_damp = (lambda * 1e-6).max(1e-10);
                for i in 0..n {
                    h_mat[i * n + i] += lambda * jtj[i * n + i].max(1e-8) + iso_damp;
                }

                let Ok(dq) = solve_spd_multi_rhs(n, 1, &h_mat, &jtr) else {
                    lambda *= 10.0;
                    continue;
                };

                let step_norm = dq.iter().map(|x| x * x).sum::<f64>().sqrt();
                for i in 0..n {
                    q_trial[i] = q[i] + dq[i];
                }
                self.eval_residuals(&map, &q_trial, &mut r_trial);
                let trial_cost = cost(&r_trial);

                if trial_cost < cur_cost {
                    q.copy_from_slice(&q_trial);
                    r.copy_from_slice(&r_trial);
                    cur_cost = trial_cost;
                    lambda = (lambda * 0.3).max(1e-12);
                    accepted = true;
                    if max_res(&r) <= cfg.residual_tol || step_norm <= cfg.step_tol {
                        self.unpack_state(&map, &q);
                        return SolveReport {
                            converged: max_res(&r) <= cfg.residual_tol,
                            iterations: iters,
                            max_residual: max_res(&r),
                            free_dofs: n,
                            constraint_equations: m,
                            estimated_dof_remaining: n as isize - m as isize,
                        };
                    }
                    break;
                } else {
                    lambda = (lambda * 4.0).min(1e10);
                }
            }

            if !accepted {
                break;
            }
        }

        self.unpack_state(&map, &q);
        let final_res = max_res(&r);
        SolveReport {
            converged: final_res <= cfg.residual_tol,
            iterations: iters,
            max_residual: final_res,
            free_dofs: n,
            constraint_equations: m,
            estimated_dof_remaining: n as isize - m as isize,
        }
    }

    /// Extracts ordered closed 2D polygon loops from non-construction sketch lines & arcs
    /// (plus separate discretized inner circle holes), oriented CCW for outer loops.
    pub fn extract_closed_profile(&self, arc_segments: usize) -> Result<(Vec<DVec2>, Vec<Vec<DVec2>>), SketchError> {
        // 1. Collect directed/undirected segments from non-construction lines and arcs
        #[derive(Clone)]
        enum EdgeSeg {
            Line,
            Arc(usize),
        }

        let mut adj: HashMap<usize, Vec<(usize, EdgeSeg, bool)>> = HashMap::new();
        for l in &self.lines {
            if l.construction {
                continue;
            }
            adj.entry(l.start.0)
                .or_default()
                .push((l.end.0, EdgeSeg::Line, true));
            adj.entry(l.end.0)
                .or_default()
                .push((l.start.0, EdgeSeg::Line, false));
        }
        for (idx, a) in self.arcs.iter().enumerate() {
            adj.entry(a.start.0)
                .or_default()
                .push((a.end.0, EdgeSeg::Arc(idx), true));
            adj.entry(a.end.0)
                .or_default()
                .push((a.start.0, EdgeSeg::Arc(idx), false));
        }

        // Chain connected vertices into a closed loop
        let mut loops: Vec<Vec<DVec2>> = Vec::new();
        let mut visited_verts = vec![false; self.points.len()];
        let segs = arc_segments.max(8);

        for start_v in 0..self.points.len() {
            if visited_verts[start_v] || adj.get(&start_v).is_none_or(|v| v.len() < 2) {
                continue;
            }
            let mut poly = Vec::new();
            let mut cur = start_v;
            let mut prev = usize::MAX;
            let mut closed = false;

            for _ in 0..(self.points.len() + 2) {
                visited_verts[cur] = true;
                let Some(neighbors) = adj.get(&cur) else {
                    break;
                };
                let next_opt = neighbors.iter().find(|&&(n, _, _)| n != prev);
                let Some((next, seg, forward)) = next_opt else {
                    break;
                };
                match seg {
                    EdgeSeg::Line => {
                        poly.push(self.points[cur].pos);
                    }
                    EdgeSeg::Arc(arc_idx) => {
                        let arc = self.arcs[*arc_idx];
                        let c = self.points[arc.center.0].pos;
                        let p0 = self.points[cur].pos;
                        let p1 = self.points[*next].pos;
                        let r = (p0 - c).length();
                        let a0 = (p0.y - c.y).atan2(p0.x - c.x);
                        let a1 = (p1.y - c.y).atan2(p1.x - c.x);
                        let ccw = if *forward { arc.ccw } else { !arc.ccw };
                        let mut da = a1 - a0;
                        if ccw && da <= 0.0 {
                            da += TAU;
                        } else if !ccw && da >= 0.0 {
                            da -= TAU;
                        }
                        for s in 0..segs {
                            let ang = a0 + da * (s as f64) / (segs as f64);
                            poly.push(DVec2::new(c.x + r * ang.cos(), c.y + r * ang.sin()));
                        }
                    }
                }
                prev = cur;
                cur = *next;
                if cur == start_v {
                    closed = true;
                    break;
                }
            }
            if closed && poly.len() >= 3 {
                loops.push(poly);
            }
        }

        // Also include non-construction circles as closed loops (e.g. outer disc or inner bolt holes)
        for c in &self.circles {
            if c.construction {
                continue;
            }
            let ctr = self.points[c.center.0].pos;
            let n = segs.max(24);
            let ring: Vec<DVec2> = (0..n)
                .map(|i| {
                    let a = TAU * (i as f64) / (n as f64);
                    DVec2::new(ctr.x + c.radius * a.cos(), ctr.y + c.radius * a.sin())
                })
                .collect();
            loops.push(ring);
        }

        // Also include closed non-construction 2D B-splines as smooth closed profile loops
        for (sid, sp) in self.splines.iter().enumerate() {
            if sp.construction || !sp.closed || sp.control_points.len() < 3 {
                continue;
            }
            let sampled = self.sample_spline_2d(Spline2Id(sid), segs.max(24));
            if sampled.len() >= 3 {
                loops.push(sampled);
            }
        }

        if loops.is_empty() {
            return Err(SketchError::NoClosedLoop);
        }

        // Largest-area loop is the outer profile (oriented CCW); remaining loops are inner holes
        let signed_area = |poly: &[DVec2]| -> f64 {
            let n = poly.len();
            let mut sum = 0.0;
            for i in 0..n {
                let a = poly[i];
                let b = poly[(i + 1) % n];
                sum += a.x * b.y - b.x * a.y;
            }
            0.5 * sum
        };

        let outer_idx = loops
            .iter()
            .enumerate()
            .max_by(|(_, a), (_, b)| signed_area(a).abs().total_cmp(&signed_area(b).abs()))
            .map(|(i, _)| i)
            .unwrap_or(0);

        let mut outer = loops.remove(outer_idx);
        if signed_area(&outer) < 0.0 {
            outer.reverse();
        }
        for hole in &mut loops {
            if signed_area(hole) < 0.0 {
                hole.reverse();
            }
        }
        Ok((outer, loops))
    }

    /// Adds a 2D B-spline curve referencing parametric `control_points`.
    pub fn add_spline(&mut self, control_points: Vec<Point2Id>, closed: bool) -> Spline2Id {
        let id = Spline2Id(self.splines.len());
        self.splines.push(Spline2 {
            control_points,
            closed,
            construction: false,
        });
        id
    }

    /// The cubic B-spline of a `Spline2` entity, in the plane `z = 0`.
    fn spline_curve(&self, sp: &Spline2) -> Option<NurbsCurve> {
        let n = sp.control_points.len();
        if n < 2 {
            return None;
        }
        let mut pts: Vec<DVec3> = sp
            .control_points
            .iter()
            .map(|&pid| {
                let p = self.points[pid.0].pos;
                DVec3::new(p.x, p.y, 0.0)
            })
            .collect();
        let deg = 3.min(n - 1);
        let knots = if sp.closed && n >= 3 {
            // Smooth C2 periodic closed cubic spline via wrapping first 3 control points
            pts.extend_from_within(..deg);
            (0..(n + 2 * deg + 1)).map(|i| i as f64).collect()
        } else {
            let inner = n - deg;
            let mut knots = vec![0.0; deg];
            knots.extend((0..=inner).map(|i| i as f64 / inner as f64));
            knots.extend(std::iter::repeat_n(1.0, deg));
            knots
        };
        NurbsCurve::new(deg, knots, &pts, &vec![1.0; pts.len()]).ok()
    }

    /// Evaluates a 2D `Spline2` entity into `samples` ordered 2D points using `kernel_geom::NurbsCurve`.
    pub fn sample_spline_2d(&self, id: Spline2Id, samples: usize) -> Vec<DVec2> {
        let Some((sp, curve)) = self.splines.get(id.0).and_then(|sp| Some((sp, self.spline_curve(sp)?))) else {
            return Vec::new();
        };
        let (t0, t1) = curve.domain();
        // A closed spline does not repeat its first point.
        let closed = sp.closed && sp.control_points.len() >= 3;
        let count = samples.max(if closed { 12 } else { 8 });
        (0..count + usize::from(!closed))
            .map(|i| {
                let p = curve.evaluate(t0 + (t1 - t0) * (i as f64) / (count as f64)).point;
                DVec2::new(p.x, p.y)
            })
            .collect()
    }

    /// Everything drawn that is not construction geometry, as NURBS curves in the XY plane of
    /// `plane` with the exact shape of what was drawn. Lines, arcs and splines that meet end to end
    /// (within `tol`) become one curve. Where three or more meet, each ends. Says for each curve
    /// whether it is closed.
    pub fn nurbs_curves(&self, plane: &Axis3, tol: f64) -> Result<Vec<(NurbsCurve, bool)>, GeomError> {
        let at = |p: DVec2| plane.to_world_point(DVec3::new(p.x, p.y, 0.0));
        let pos = |id: Point2Id| self.points[id.0].pos;
        let lay = |c: &NurbsCurve| {
            let pts: Vec<_> =
                c.control_points_hom().iter().map(|h| at(DVec2::new(h.x / h.w, h.y / h.w))).collect();
            let weights: Vec<_> = c.control_points_hom().iter().map(|h| h.w).collect();
            NurbsCurve::new(c.degree(), c.knots().to_vec(), &pts, &weights)
        };
        let mut out = Vec::new();
        for c in self.circles.iter().filter(|c| !c.construction && c.radius > tol) {
            out.push((NurbsCurve::circle(Axis3 { origin: at(pos(c.center)), ..*plane }, c.radius)?, true));
        }

        let mut ends: Vec<DVec2> = Vec::new();
        let mut node = |p: DVec2| {
            ends.iter().position(|e| (*e - p).length() < tol).unwrap_or_else(|| {
                ends.push(p);
                ends.len() - 1
            })
        };
        let mut pieces: Vec<(NurbsCurve, [usize; 2])> = Vec::new();
        for l in self.lines.iter().filter(|l| !l.construction) {
            let (a, b) = (pos(l.start), pos(l.end));
            if (b - a).length() > tol {
                pieces.push((NurbsCurve::line(at(a), at(b))?, [node(a), node(b)]));
            }
        }
        for arc in &self.arcs {
            let (centre, a, b) = (pos(arc.center), pos(arc.start), pos(arc.end));
            let angle = |p: DVec2| (p.y - centre.y).atan2(p.x - centre.x);
            let radius = (a - centre).length();
            if radius <= tol {
                continue;
            }
            let sweep = if arc.ccw { angle(b) - angle(a) } else { angle(a) - angle(b) }.rem_euclid(TAU);
            // An arc that ends where it starts is a whole circle.
            let sweep = if sweep * radius < tol { TAU } else { sweep };
            let frame = Axis3 { origin: at(centre), ..*plane };
            let curve = NurbsCurve::arc(frame, radius, angle(a), if arc.ccw { sweep } else { -sweep })?;
            pieces.push((curve, [node(a), node(b)]));
        }
        for sp in self.splines.iter().filter(|s| !s.construction) {
            let Some(curve) = self.spline_curve(sp) else { continue };
            if sp.closed && sp.control_points.len() >= 3 {
                out.push((lay(&curve.clamped()?)?, true));
            } else {
                let last = sp.control_points.len() - 1;
                let ends = [pos(sp.control_points[0]), pos(sp.control_points[last])];
                pieces.push((lay(&curve)?, ends.map(&mut node)));
            }
        }

        let mut meet = vec![0; ends.len()];
        for n in pieces.iter().flat_map(|p| p.1) {
            meet[n] += 1;
        }
        while !pieces.is_empty() {
            let (curve, [mut first, mut last]) = pieces.remove(0);
            let mut chain = vec![curve];
            // Goes on from the end, then from the start.
            for _ in 0..2 {
                while first != last && meet[last] == 2 {
                    let Some(i) = pieces.iter().position(|p| p.1.contains(&last)) else { break };
                    let (next, [a, b]) = pieces.remove(i);
                    let back = b == last;
                    chain.push(if back { next.reverse() } else { next });
                    last = if back { a } else { b };
                }
                if first == last {
                    break;
                }
                chain = chain.iter().rev().map(NurbsCurve::reverse).collect();
                (first, last) = (last, first);
            }
            out.push((join_exact(&chain)?, first == last));
        }
        Ok(out)
    }

    /// Mirrors `pts` across construction/sketch line `axis`, creating mirrored `Point2Id`s
    /// and automatically attaching live parametric `Constraint2D::Symmetric` constraints.
    pub fn mirror_points_across_line(&mut self, pts: &[Point2Id], axis: Line2Id) -> Vec<Point2Id> {
        let l = self.lines[axis.0];
        let a = self.points[l.start.0].pos;
        let b = self.points[l.end.0].pos;
        let dir = b - a;
        let len = dir.length().max(1e-12);
        let u = dir / len;
        let mut out = Vec::with_capacity(pts.len());
        for &pid in pts {
            let p = self.points[pid.0].pos;
            let d = p - a;
            let proj = a + u * d.dot(u);
            let mirrored = proj * 2.0 - p;
            let mid = self.add_point(mirrored.x, mirrored.y);
            self.constrain(Constraint2D::Symmetric {
                a: pid,
                b: mid,
                axis,
            });
            out.push(mid);
        }
        out
    }

    /// Creates a parametric linear pattern of `pts` (`count` total instances including original)
    /// offset by `step`, attaching `HorizontalDistance` and `VerticalDistance` constraints.
    pub fn linear_pattern_points(
        &mut self,
        pts: &[Point2Id],
        step: DVec2,
        count: usize,
    ) -> Vec<Vec<Point2Id>> {
        let mut instances = Vec::with_capacity(count.max(1));
        instances.push(pts.to_vec());
        for k in 1..count {
            let off = step * (k as f64);
            let mut copy = Vec::with_capacity(pts.len());
            for &pid in pts {
                let p = self.points[pid.0].pos + off;
                let np = self.add_point(p.x, p.y);
                self.constrain(Constraint2D::HorizontalDistance {
                    a: pid,
                    b: np,
                    dx: off.x,
                });
                self.constrain(Constraint2D::VerticalDistance {
                    a: pid,
                    b: np,
                    dy: off.y,
                });
                copy.push(np);
            }
            instances.push(copy);
        }
        instances
    }

    /// Creates a circular pattern of `pts` around `center` over `total_angle_rad` (`count` total instances).
    pub fn circular_pattern_points(
        &mut self,
        pts: &[Point2Id],
        center: Point2Id,
        total_angle_rad: f64,
        count: usize,
    ) -> Vec<Vec<Point2Id>> {
        let c = self.points[center.0].pos;
        let mut instances = Vec::with_capacity(count.max(1));
        instances.push(pts.to_vec());
        if count <= 1 {
            return instances;
        }
        let step_ang = total_angle_rad / (count as f64);
        for k in 1..count {
            let ang = step_ang * (k as f64);
            let (s, co) = ang.sin_cos();
            let mut copy = Vec::with_capacity(pts.len());
            for &pid in pts {
                let d = self.points[pid.0].pos - c;
                let rot = DVec2::new(c.x + d.x * co - d.y * s, c.y + d.x * s + d.y * co);
                let np = self.add_point(rot.x, rot.y);
                let dist = d.length();
                if dist > 1e-8 {
                    self.constrain(Constraint2D::Distance {
                        a: center,
                        b: np,
                        dist,
                    });
                }
                copy.push(np);
            }
            instances.push(copy);
        }
        instances
    }

    /// Lists all point IDs and circle IDs referenced by constraint `con`.
    fn constraint_entities(&self, con: Constraint2D) -> (Vec<usize>, Vec<usize>) {
        let mut pts = Vec::new();
        let mut circs = Vec::new();
        let push_line = |pts: &mut Vec<usize>, l: Line2Id| {
            let ln = self.lines[l.0];
            pts.push(ln.start.0);
            pts.push(ln.end.0);
        };
        match con {
            Constraint2D::FixPoint { pt, .. } => pts.push(pt.0),
            Constraint2D::Coincident { a, b }
            | Constraint2D::Distance { a, b, .. }
            | Constraint2D::HorizontalDistance { a, b, .. }
            | Constraint2D::VerticalDistance { a, b, .. } => {
                pts.push(a.0);
                pts.push(b.0);
            }
            Constraint2D::Horizontal { line } | Constraint2D::Vertical { line } => {
                push_line(&mut pts, line);
            }
            Constraint2D::Parallel { l1, l2 }
            | Constraint2D::Perpendicular { l1, l2 }
            | Constraint2D::Angle { l1, l2, .. }
            | Constraint2D::EqualLength { l1, l2 } => {
                push_line(&mut pts, l1);
                push_line(&mut pts, l2);
            }
            Constraint2D::Radius { circle, .. } => circs.push(circle.0),
            Constraint2D::TangentLineCircle { line, circle } => {
                push_line(&mut pts, line);
                circs.push(circle.0);
                pts.push(self.circles[circle.0].center.0);
            }
            Constraint2D::PointOnCircle { pt, circle } => {
                pts.push(pt.0);
                circs.push(circle.0);
                pts.push(self.circles[circle.0].center.0);
            }
            Constraint2D::Symmetric { a, b, axis } => {
                pts.push(a.0);
                pts.push(b.0);
                push_line(&mut pts, axis);
            }
        }
        (pts, circs)
    }

    /// Partitions constraints into independent connected-component clusters sharing free DOFs.
    pub fn find_constraint_clusters(&self) -> Vec<Vec<usize>> {
        let n_con = self.constraints.len();
        if n_con == 0 {
            return Vec::new();
        }
        // Build entity -> constraint adjacency only through FREE entities (fixed entities decouple clusters!)
        let mut pt_to_cons: HashMap<usize, Vec<usize>> = HashMap::new();
        let mut circ_to_cons: HashMap<usize, Vec<usize>> = HashMap::new();
        for (ci, &con) in self.constraints.iter().enumerate() {
            let (pts, circs) = self.constraint_entities(con);
            for p in pts {
                if !self.points[p].fixed {
                    pt_to_cons.entry(p).or_default().push(ci);
                }
            }
            for c in circs {
                if !self.circles[c].radius_fixed {
                    circ_to_cons.entry(c).or_default().push(ci);
                }
            }
        }

        let mut adj: Vec<Vec<usize>> = vec![Vec::new(); n_con];
        for list in pt_to_cons.values().chain(circ_to_cons.values()) {
            for w in list.windows(2) {
                adj[w[0]].push(w[1]);
                adj[w[1]].push(w[0]);
            }
        }

        let mut visited = vec![false; n_con];
        let mut clusters = Vec::new();
        for i in 0..n_con {
            if visited[i] {
                continue;
            }
            let mut stack = vec![i];
            visited[i] = true;
            let mut comp = Vec::new();
            while let Some(u) = stack.pop() {
                comp.push(u);
                for &v in &adj[u] {
                    if !visited[v] {
                        visited[v] = true;
                        stack.push(v);
                    }
                }
            }
            comp.sort_unstable();
            clusters.push(comp);
        }
        clusters
    }

    /// Solves the sketch by decomposing into independent connected-component constraint clusters
    /// and solving each sub-sketch independently (isolating conflicts and speeding up large sketches).
    pub fn solve_decomposed(&mut self, cfg: SolverConfig) -> SolveReport {
        let clusters = self.find_constraint_clusters();
        if clusters.len() <= 1 || !self.arcs.is_empty() {
            return self.solve(cfg);
        }

        let mut total_iters = 0usize;
        let mut worst_res = 0.0_f64;
        let mut all_conv = true;
        let mut total_dofs = 0usize;
        let mut total_eqs = 0usize;

        for cluster in clusters {
            // Collect points & circles referenced by this cluster
            let mut active_pts: HashSet<usize> = HashSet::new();
            let mut active_circs: HashSet<usize> = HashSet::new();
            for &ci in &cluster {
                let (pts, circs) = self.constraint_entities(self.constraints[ci]);
                active_pts.extend(pts);
                active_circs.extend(circs);
            }

            // Build isolated sub-sketch with only this cluster's constraints and free DOFs
            let mut sub = Sketch2D {
                points: self.points.clone(),
                lines: self.lines.clone(),
                circles: self.circles.clone(),
                arcs: Vec::new(),
                splines: Vec::new(),
                constraints: cluster.iter().map(|&ci| self.constraints[ci]).collect(),
            };
            for (pi, p) in sub.points.iter_mut().enumerate() {
                if !active_pts.contains(&pi) {
                    p.fixed = true;
                }
            }
            for (ci, c) in sub.circles.iter_mut().enumerate() {
                if !active_circs.contains(&ci) {
                    c.radius_fixed = true;
                }
            }
            let rep = sub.solve(cfg);
            total_iters = total_iters.max(rep.iterations);
            worst_res = worst_res.max(rep.max_residual);
            all_conv &= rep.converged;
            total_dofs += rep.free_dofs;
            total_eqs += rep.constraint_equations;

            // Write solved positions/radii back to parent sketch
            for &pi in &active_pts {
                self.points[pi].pos = sub.points[pi].pos;
            }
            for &ci in &active_circs {
                self.circles[ci].radius = sub.circles[ci].radius;
            }
        }

        SolveReport {
            converged: all_conv,
            iterations: total_iters,
            max_residual: worst_res,
            free_dofs: total_dofs,
            constraint_equations: total_eqs,
            estimated_dof_remaining: total_dofs as isize - total_eqs as isize,
        }
    }

    /// Performs **exact rank-revealing Modified Gram-Schmidt QR analysis** on the current
    /// constraint Jacobian `J`, reporting true numerical rank, exact remaining DOFs,
    /// redundant constraint indices, and over-constrained conflicting constraint indices!
    pub fn analyze_diagnostics(&self) -> SketchDiagnostics {
        let map = self.build_dof_map();
        let n = map.total_dofs;
        let mut q = self.pack_state(&map);
        let mut r = Vec::new();
        self.eval_residuals(&map, &q, &mut r);
        let m = r.len();
        let cluster_count = self.find_constraint_clusters().len();

        // Map each equation row back to its owning Constraint2D index
        let mut eq_to_con: Vec<Option<usize>> = Vec::with_capacity(m);
        for (ci, &con) in self.constraints.iter().enumerate() {
            let rows = match con {
                Constraint2D::FixPoint { .. }
                | Constraint2D::Coincident { .. }
                | Constraint2D::Symmetric { .. } => 2,
                _ => 1,
            };
            for _ in 0..rows {
                eq_to_con.push(Some(ci));
            }
        }
        while eq_to_con.len() < m {
            eq_to_con.push(None);
        }

        let max_residual = r.iter().map(|v| v.abs()).fold(0.0_f64, f64::max);
        if n == 0 || m == 0 {
            let status = if n == 0 {
                SketchSolveStatus::FullyConstrained
            } else {
                SketchSolveStatus::UnderConstrained { remaining_dofs: n }
            };
            return SketchDiagnostics {
                total_free_dofs: n,
                jacobian_rank: 0,
                remaining_dofs: n,
                constraint_equations: m,
                redundant_constraints: Vec::new(),
                conflicting_constraints: Vec::new(),
                cluster_count,
                max_residual,
                status,
            };
        }

        // Compute exact central finite-difference Jacobian J (m x n)
        let mut jac = vec![0.0; m * n];
        let mut r_plus = Vec::with_capacity(m);
        let mut r_minus = Vec::with_capacity(m);
        let h = 1e-6;
        let inv_2h = 0.5 / h;
        for col in 0..n {
            let saved = q[col];
            q[col] = saved + h;
            self.eval_residuals(&map, &q, &mut r_plus);
            q[col] = saved - h;
            self.eval_residuals(&map, &q, &mut r_minus);
            q[col] = saved;
            for row in 0..m {
                jac[row * n + col] = (r_plus[row] - r_minus[row]) * inv_2h;
            }
        }

        // Two-pass Modified Gram-Schmidt row-rank analysis to detect exact linear dependence
        let mut basis: Vec<Vec<f64>> = Vec::with_capacity(n.min(m));
        let mut redundant_set: HashSet<usize> = HashSet::new();
        let mut conflict_set: HashSet<usize> = HashSet::new();

        for row in 0..m {
            let mut v = jac[row * n..(row + 1) * n].to_vec();
            let orig_norm = v.iter().map(|x| x * x).sum::<f64>().sqrt();
            // Two orthogonalization passes for machine-precision rank accuracy
            for _ in 0..2 {
                for b in &basis {
                    let dot: f64 = v.iter().zip(b.iter()).map(|(a, c)| a * c).sum();
                    for (vi, &bi) in v.iter_mut().zip(b.iter()) {
                        *vi -= dot * bi;
                    }
                }
            }
            let rem_norm = v.iter().map(|x| x * x).sum::<f64>().sqrt();
            if rem_norm > 1e-6 * orig_norm.max(1.0) {
                for vi in &mut v {
                    *vi /= rem_norm;
                }
                basis.push(v);
            } else if let Some(ci) = eq_to_con[row] {
                redundant_set.insert(ci);
            }
        }

        // Only linearly dependent (over-determined) systems can have genuine constraint conflicts
        if !redundant_set.is_empty() {
            for (row, &rv) in r.iter().enumerate() {
                if rv.abs() > 1e-6
                    && let Some(ci) = eq_to_con[row]
                {
                    conflict_set.insert(ci);
                }
            }
        }

        let rank = basis.len();
        let remaining_dofs = n.saturating_sub(rank);
        let mut redundant_constraints: Vec<usize> = redundant_set.into_iter().collect();
        redundant_constraints.sort_unstable();
        let mut conflicting_constraints: Vec<usize> = conflict_set.into_iter().collect();
        conflicting_constraints.sort_unstable();

        let status = if !conflicting_constraints.is_empty() {
            SketchSolveStatus::OverConstrained {
                conflicting_constraints: conflicting_constraints.clone(),
                redundant_constraints: redundant_constraints.clone(),
            }
        } else if !redundant_constraints.is_empty() {
            SketchSolveStatus::RedundantOnly {
                redundant_constraints: redundant_constraints.clone(),
            }
        } else if remaining_dofs == 0 {
            SketchSolveStatus::FullyConstrained
        } else {
            SketchSolveStatus::UnderConstrained { remaining_dofs }
        };

        SketchDiagnostics {
            total_free_dofs: n,
            jacobian_rank: rank,
            remaining_dofs,
            constraint_equations: m,
            redundant_constraints,
            conflicting_constraints,
            cluster_count,
            max_residual,
            status,
        }
    }
}

#[cfg(test)]
mod tests {
    use std::f64::consts::FRAC_PI_4;

    use super::*;

    #[test]
    fn gcs_solves_chamfered_parametric_bracket_to_machine_precision() {
        // Rough initial sketch of a 5-sided chamfered rectangle (intentionally perturbed!)
        let mut sk = Sketch2D::new();
        let p0 = sk.add_fixed_point(0.0, 0.0);
        let p1 = sk.add_point(5.5, 0.4);
        let p2 = sk.add_point(6.2, 2.8);
        let p3 = sk.add_point(4.8, 4.3);
        let p4 = sk.add_point(-0.3, 3.8);

        let l_bot = sk.add_line(p0, p1);
        let l_right = sk.add_line(p1, p2);
        let l_chamf = sk.add_line(p2, p3);
        let l_top = sk.add_line(p3, p4);
        let l_left = sk.add_line(p4, p0);

        // Constrain: width = 6.0, height = 4.0, chamfer dx = 1.2 at 45° (135° from +Y right wall!)
        sk.constrain(Constraint2D::Horizontal { line: l_bot });
        sk.constrain(Constraint2D::Vertical { line: l_right });
        sk.constrain(Constraint2D::Horizontal { line: l_top });
        sk.constrain(Constraint2D::Vertical { line: l_left });
        sk.constrain(Constraint2D::Distance { a: p0, b: p1, dist: 6.0 });
        sk.constrain(Constraint2D::Distance { a: p0, b: p4, dist: 4.0 });
        sk.constrain(Constraint2D::Distance { a: p2, b: p3, dist: 1.2 * std::f64::consts::SQRT_2 });
        sk.constrain(Constraint2D::Angle {
            l1: l_right,
            l2: l_chamf,
            radians: FRAC_PI_4,
        });

        let rep = sk.solve(SolverConfig::default());
        assert!(
            rep.converged && rep.max_residual < 1e-11,
            "Chamfered bracket GCS did not converge: {rep:?}"
        );
        assert_eq!(rep.estimated_dof_remaining, 0);

        // Verify exact solved coordinates: p1=(6,0), p2=(6, 2.8), p3=(4.8, 4), p4=(0, 4)
        assert!((sk.point(p1) - DVec2::new(6.0, 0.0)).length() < 1e-10);
        assert!((sk.point(p2) - DVec2::new(6.0, 2.8)).length() < 1e-10);
        assert!((sk.point(p3) - DVec2::new(4.8, 4.0)).length() < 1e-10);
        assert!((sk.point(p4) - DVec2::new(0.0, 4.0)).length() < 1e-10);

        let (outer, holes) = sk.extract_closed_profile(16).unwrap();
        assert_eq!(outer.len(), 5);
        assert!(holes.is_empty());
    }

    #[test]
    fn gcs_solves_tangent_circle_and_mirror_symmetry() {
        let mut sk = Sketch2D::new();
        let a0 = sk.add_fixed_point(0.0, 0.0);
        let a1 = sk.add_fixed_point(0.0, 5.0);
        let axis = sk.add_construction_line(a0, a1);

        let c_left = sk.add_point(-2.3, 2.4);
        let c_right = sk.add_point(1.8, 2.9);
        let circ_l = sk.add_circle(c_left, 0.7);
        let circ_r = sk.add_circle(c_right, 0.9);

        let t0 = sk.add_fixed_point(-4.0, 1.0);
        let t1 = sk.add_fixed_point(4.0, 1.0);
        let floor = sk.add_construction_line(t0, t1);

        // Left circle radius = 1.0, tangent to y=1 floor, x = -2.0; right circle symmetric across x=0!
        sk.constrain(Constraint2D::Radius { circle: circ_l, radius: 1.0 });
        sk.constrain(Constraint2D::Radius { circle: circ_r, radius: 1.0 });
        sk.constrain(Constraint2D::TangentLineCircle { line: floor, circle: circ_l });
        sk.constrain(Constraint2D::HorizontalDistance { a: a0, b: c_left, dx: -2.0 });
        sk.constrain(Constraint2D::Symmetric { a: c_left, b: c_right, axis });

        let rep = sk.solve(SolverConfig::default());
        assert!(rep.converged && rep.max_residual < 1e-11, "{rep:?}");
        assert!((sk.point(c_left) - DVec2::new(-2.0, 2.0)).length() < 1e-10);
        assert!((sk.point(c_right) - DVec2::new(2.0, 2.0)).length() < 1e-10);
    }

    #[test]
    fn qr_diagnostics_detects_underconstrained_full_redundant_overconstrained_and_clusters() {
        // 1. Two independent clusters separated by fixed origin: Cluster A (bar 1) & Cluster B (bar 2)
        let mut sk = Sketch2D::new();
        let orig = sk.add_fixed_point(0.0, 0.0);
        let p1 = sk.add_point(3.5, 0.4);
        let l1 = sk.add_line(orig, p1);
        sk.constrain(Constraint2D::Horizontal { line: l1 });
        // Only 1 equation on 2 DOFs -> UnderConstrained(1)
        let d_under = sk.analyze_diagnostics();
        assert_eq!(d_under.remaining_dofs, 1);
        assert_eq!(
            d_under.status,
            SketchSolveStatus::UnderConstrained { remaining_dofs: 1 }
        );

        // Add Distance = 4.0 -> FullyConstrained!
        sk.constrain(Constraint2D::Distance {
            a: orig,
            b: p1,
            dist: 4.0,
        });
        // Add second independent cluster anchored at fixed (10, 0)
        let anchor2 = sk.add_fixed_point(10.0, 0.0);
        let p2 = sk.add_point(10.2, 2.7);
        let l2 = sk.add_line(anchor2, p2);
        sk.constrain(Constraint2D::Vertical { line: l2 });
        sk.constrain(Constraint2D::Distance {
            a: anchor2,
            b: p2,
            dist: 3.0,
        });

        let clusters = sk.find_constraint_clusters();
        assert_eq!(clusters.len(), 2, "Expected 2 decoupled constraint clusters");
        let rep = sk.solve_decomposed(SolverConfig::default());
        assert!(rep.converged && rep.max_residual < 1e-11);
        assert!((sk.point(p1) - DVec2::new(4.0, 0.0)).length() < 1e-10);
        assert!((sk.point(p2) - DVec2::new(10.0, 3.0)).length() < 1e-10);
        let d_full = sk.analyze_diagnostics();
        assert_eq!(d_full.status, SketchSolveStatus::FullyConstrained);
        assert_eq!(d_full.jacobian_rank, 4);

        // 2. Add compatible redundant constraint (HorizontalDistance(orig, p1, 4.0)) -> RedundantOnly!
        let mut sk_red = sk.clone();
        sk_red.constrain(Constraint2D::HorizontalDistance {
            a: orig,
            b: p1,
            dx: 4.0,
        });
        sk_red.solve(SolverConfig::default());
        let d_red = sk_red.analyze_diagnostics();
        assert!(
            matches!(d_red.status, SketchSolveStatus::RedundantOnly { .. }),
            "Expected RedundantOnly, got {:?}",
            d_red.status
        );
        assert_eq!(d_red.redundant_constraints, vec![4]);

        // 3. Add CONFLICTING constraint (Distance(orig, p1) = 7.0 vs 4.0!) -> OverConstrained!
        let mut sk_bad = sk.clone();
        sk_bad.constrain(Constraint2D::Distance {
            a: orig,
            b: p1,
            dist: 7.0,
        });
        sk_bad.solve(SolverConfig::default());
        let d_bad = sk_bad.analyze_diagnostics();
        assert!(
            matches!(d_bad.status, SketchSolveStatus::OverConstrained { .. }),
            "Expected OverConstrained, got {:?}",
            d_bad.status
        );
        assert!(d_bad.conflicting_constraints.contains(&4));
        assert!(d_bad.conflicting_constraints.contains(&1));
    }

    #[test]
    fn sketch_splines_mirror_and_patterns_extract_clean_profiles() {
        let mut sk = Sketch2D::new();
        // Closed smooth 4-point spline loop
        let s0 = sk.add_point(2.0, 0.0);
        let s1 = sk.add_point(0.0, 2.0);
        let s2 = sk.add_point(-2.0, 0.0);
        let s3 = sk.add_point(0.0, -2.0);
        let sp_id = sk.add_spline(vec![s0, s1, s2, s3], true);
        let pts = sk.sample_spline_2d(sp_id, 32);
        assert_eq!(pts.len(), 32);
        let (outer, holes) = sk.extract_closed_profile(24).unwrap();
        assert_eq!(outer.len(), 24);
        assert!(holes.is_empty());

        // Circular & linear pattern + live mirror symmetry
        let mut sk2 = Sketch2D::new();
        let c = sk2.add_fixed_point(0.0, 0.0);
        let p = sk2.add_fixed_point(2.0, 0.0);
        let ring = sk2.circular_pattern_points(&[p], c, TAU, 4);
        assert_eq!(ring.len(), 4);
        assert!((sk2.point(ring[1][0]) - DVec2::new(0.0, 2.0)).length() < 1e-10);
        assert!((sk2.point(ring[2][0]) - DVec2::new(-2.0, 0.0)).length() < 1e-10);
        assert!((sk2.point(ring[3][0]) - DVec2::new(0.0, -2.0)).length() < 1e-10);

        let ax0 = sk2.add_fixed_point(0.0, -5.0);
        let ax1 = sk2.add_fixed_point(0.0, 5.0);
        let ax = sk2.add_construction_line(ax0, ax1);
        let m_pts = sk2.mirror_points_across_line(&[p], ax);
        assert!((sk2.point(m_pts[0]) - DVec2::new(-2.0, 0.0)).length() < 1e-10);
    }

    /// Largest distance from the points of a curve to a shape, measured in the plane.
    fn off(curve: &NurbsCurve, plane: &Axis3, distance: impl Fn(DVec2) -> f64) -> f64 {
        let (a, b) = curve.domain();
        (0..=200)
            .map(|i| {
                let d = curve.evaluate(a + (b - a) * f64::from(i) / 200.0).point - plane.origin;
                distance(DVec2::new(d.dot(plane.x_axis), d.dot(plane.y_axis))).max(d.dot(plane.z_axis).abs())
            })
            .fold(0.0, f64::max)
    }

    #[test]
    fn a_sketch_gives_the_exact_curves_that_were_drawn() {
        let plane = Axis3 {
            origin: DVec3::new(1.0, 2.0, 3.0),
            x_axis: DVec3::new(0.0, 1.0, 0.0),
            y_axis: DVec3::new(0.0, 0.0, 1.0),
            z_axis: DVec3::new(1.0, 0.0, 0.0),
        };
        let mut sk = Sketch2D::new();
        let centre = sk.add_point(10.0, 0.0);
        sk.add_circle(centre, 1.5);
        // A slot, drawn in no order, with one end drawn a little off.
        let [a, b] = [-1.0, 1.0].map(|x| sk.add_point(x, 0.5));
        let [c, d] = [1.0, -1.0].map(|x| sk.add_point(x, -0.5));
        let b2 = sk.add_point(1.0, 0.5 + 1e-7);
        let [left, right] = [-1.0, 1.0].map(|x| sk.add_point(x, 0.0));
        sk.add_line(a, b);
        sk.add_arc(left, a, d, true);
        sk.add_line(d, c);
        sk.add_arc(right, b2, c, false);
        // An open chain, and a spline of its own.
        let chain = [(0.0, 5.0), (1.0, 6.0), (2.0, 5.0)].map(|(x, y)| sk.add_point(x, y));
        sk.add_line(chain[1], chain[2]);
        sk.add_line(chain[0], chain[1]);
        let wave = [(5.0, 5.0), (6.0, 7.0), (7.0, 3.0), (8.0, 5.0)].map(|(x, y)| sk.add_point(x, y));
        let open = sk.add_spline(wave.to_vec(), false);
        let ring = [(5.0, -5.0), (6.0, -6.0), (7.0, -4.0), (6.0, -3.0)].map(|(x, y)| sk.add_point(x, y));
        let closed = sk.add_spline(ring.to_vec(), true);
        sk.add_construction_line(chain[0], wave[0]);

        let curves = sk.nurbs_curves(&plane, 1e-3).unwrap();
        assert_eq!(curves.iter().map(|c| c.1).collect::<Vec<_>>(), [true, true, true, false, false]);
        let ring_off = |p: DVec2| ((p - DVec2::new(10.0, 0.0)).length() - 1.5).abs();
        assert!(off(&curves[0].0, &plane, ring_off) < 1e-12);
        let slot_off = |p: DVec2| {
            let x = p.x.clamp(-1.0, 1.0);
            ((p - DVec2::new(x, 0.0)).length() - 0.5).abs()
        };
        assert_eq!(curves[2].0.degree(), 2);
        assert!(off(&curves[2].0, &plane, slot_off) < 1e-6);
        assert!((curves[2].0.arc_length(64) - (4.0 + TAU * 0.5)).abs() < 1e-5);
        for (curve, id) in [(&curves[1].0, closed), (&curves[4].0, open)] {
            let drawn = sk.sample_spline_2d(id, 2000);
            let near = |p: DVec2| drawn.iter().map(|q| (*q - p).length()).fold(f64::MAX, f64::min);
            assert!(off(curve, &plane, near) < 5e-3);
        }
        let corners: Vec<_> = curves[3].0.control_points_hom().iter().map(|h| h.y).collect();
        assert!(corners == [2.0, 3.0, 4.0] || corners == [4.0, 3.0, 2.0], "{corners:?}");
    }

    #[test]
    fn a_line_from_a_corner_does_not_open_a_loop() {
        let mut sk = Sketch2D::new();
        let p = [(0.0, 0.0), (2.0, 0.0), (2.0, 1.0), (0.0, 1.0), (4.0, 3.0)].map(|(x, y)| sk.add_point(x, y));
        sk.add_line(p[2], p[4]);
        for i in 0..4 {
            sk.add_line(p[i], p[(i + 1) % 4]);
        }
        let curves = sk.nurbs_curves(&Axis3::world(DVec3::ZERO), 1e-3).unwrap();
        let got: Vec<_> = curves.iter().map(|(c, closed)| (c.control_points_hom().len(), *closed)).collect();
        assert_eq!(got, [(2, false), (5, true)]);
    }
}
