//! Pure-NURBS Trimmed Surface representation and Alias **Trim Convert** (zero B-Rep dependency):
//! - [`TrimLoop2D`]: closed 2D UV trim boundary loop with signed area, canonical orientation
//!   normalization (CCW outer / CW inner), and provably exact Shewchuk/Dyadic winding-number test
//! - [`TrimmedNurbsSurface`]: untrimmed/trimmed NURBS surface with outer loop + arbitrary hole loops,
//!   UV inclusion queries, guarded evaluation, and lossless [`TrimmedNurbsSurface::untrim`]
//! - [`trim_convert_four_sided`]: Alias *Trim Convert* refitting a 4-sided UV trimmed region via a
//!   bilinearly-blended Coons UV map into a clean, untrimmed natural 4-sided [`NurbsSurface`] of
//!   explicit `(deg_u, deg_v, spans_u, spans_v)` with certified interior & boundary deviation readouts

use kernel_math::{
    DVec2, DVec3, Sign, bspline_basis_derivs, find_knot_span, orient_2d_sign, solve_spd_multi_rhs,
};

use crate::nurbs::NurbsSurface;
use crate::traits::{GeomError, ParametricSurface, SurfaceEval};

/// Closed 2D parametric trim loop in `(u, v)` space.
///
/// Canonical orientation:
/// - Outer boundary (`is_outer == true`): counter-clockwise (CCW, positive signed area).
/// - Inner hole (`is_outer == false`): clockwise (CW, negative signed area).
#[derive(Debug, Clone, PartialEq)]
pub struct TrimLoop2D {
    /// Ordered vertices in `(u, v)` parametric coordinates (closed implicitly from last to first).
    pub points_uv: Vec<DVec2>,
    /// `true` for the outer trim boundary, `false` for an interior hole loop.
    pub is_outer: bool,
}

impl TrimLoop2D {
    /// Creates a validated, cleaned, and canonically oriented 2D UV trim loop.
    ///
    /// Consecutive duplicate vertices and an explicit repeated closing vertex are stripped.
    /// Fails if fewer than 3 distinct vertices remain, any coordinate is non-finite, or the
    /// enclosed signed area is degenerate.
    pub fn new(points_uv: Vec<DVec2>, is_outer: bool) -> Result<Self, GeomError> {
        if points_uv
            .iter()
            .any(|p| !p.x.is_finite() || !p.y.is_finite())
        {
            return Err(GeomError::InvalidParameter(
                "trim loop coordinates must be finite",
            ));
        }

        let mut cleaned: Vec<DVec2> = Vec::with_capacity(points_uv.len());
        for p in points_uv {
            if let Some(&prev) = cleaned.last()
                && (p - prev).length_squared() <= 1e-24
            {
                continue;
            }
            cleaned.push(p);
        }
        while cleaned.len() > 1
            && (cleaned[cleaned.len() - 1] - cleaned[0]).length_squared() <= 1e-24
        {
            cleaned.pop();
        }
        if cleaned.len() < 3 {
            return Err(GeomError::InvalidParameter(
                "trim loop requires at least 3 distinct vertices",
            ));
        }

        let mut lp = Self {
            points_uv: cleaned,
            is_outer,
        };
        if lp.signed_area().abs() <= 1e-15 {
            return Err(GeomError::InvalidParameter(
                "trim loop has zero enclosed UV area",
            ));
        }
        lp.normalize_orientation();
        Ok(lp)
    }

    /// Constructs an axis-aligned rectangular UV loop over `[u_range] × [v_range]`.
    pub fn rectangle(
        u_range: (f64, f64),
        v_range: (f64, f64),
        is_outer: bool,
    ) -> Result<Self, GeomError> {
        let (u0, u1) = u_range;
        let (v0, v1) = v_range;
        if !(u0.is_finite() && u1.is_finite() && u1 > u0) {
            return Err(GeomError::InvalidParameter(
                "rectangle trim loop requires u0 < u1",
            ));
        }
        if !(v0.is_finite() && v1.is_finite() && v1 > v0) {
            return Err(GeomError::InvalidParameter(
                "rectangle trim loop requires v0 < v1",
            ));
        }
        let pts = vec![
            DVec2::new(u0, v0),
            DVec2::new(u1, v0),
            DVec2::new(u1, v1),
            DVec2::new(u0, v1),
        ];
        Self::new(pts, is_outer)
    }

    /// Signed area of the UV loop via origin-shifted shoelace summation.
    /// Positive for CCW loops, negative for CW loops.
    pub fn signed_area(&self) -> f64 {
        let n = self.points_uv.len();
        if n < 3 {
            return 0.0;
        }
        let origin = self.points_uv[0];
        let mut sum = 0.0;
        for i in 0..n {
            let a = self.points_uv[i] - origin;
            let b = self.points_uv[(i + 1) % n] - origin;
            sum += a.x * b.y - b.x * a.y;
        }
        0.5 * sum
    }

    /// Returns `true` if the loop is oriented counter-clockwise (`signed_area() > 0`).
    #[inline]
    pub fn is_ccw(&self) -> bool {
        self.signed_area() > 0.0
    }

    /// Normalizes loop vertex winding in-place: CCW (`area > 0`) for outer loops,
    /// CW (`area < 0`) for inner hole loops.
    pub fn normalize_orientation(&mut self) {
        let area = self.signed_area();
        if (self.is_outer && area < 0.0) || (!self.is_outer && area > 0.0) {
            self.points_uv.reverse();
        }
    }

    /// Returns a canonically oriented copy of this loop.
    pub fn normalized(&self) -> Self {
        let mut out = self.clone();
        out.normalize_orientation();
        out
    }

    /// Axis-aligned UV bounding box `(min_uv, max_uv)` of the loop vertices.
    pub fn uv_bounds(&self) -> Option<(DVec2, DVec2)> {
        let first = *self.points_uv.first()?;
        let mut min_uv = first;
        let mut max_uv = first;
        for &p in &self.points_uv[1..] {
            min_uv.x = min_uv.x.min(p.x);
            min_uv.y = min_uv.y.min(p.y);
            max_uv.x = max_uv.x.max(p.x);
            max_uv.y = max_uv.y.max(p.y);
        }
        Some((min_uv, max_uv))
    }

    /// Exact winding number of `pt` around this closed loop using Dan Sunday's algorithm backed by
    /// `kernel_math::orient_2d_sign` (Shewchuk + exact `Dyadic` arithmetic).
    ///
    /// Non-zero winding number indicates `pt` lies strictly inside the loop (works identically for
    /// both CCW and CW vertex orderings).
    pub fn winding_number(&self, pt: DVec2) -> i32 {
        let n = self.points_uv.len();
        if n < 3 || !pt.x.is_finite() || !pt.y.is_finite() {
            return 0;
        }
        let mut wn = 0i32;
        for i in 0..n {
            let a = self.points_uv[i];
            let b = self.points_uv[(i + 1) % n];
            if a == b {
                continue;
            }
            if a.y <= pt.y {
                if b.y > pt.y && orient_2d_sign(a, b, pt) == Ok(Sign::Positive) {
                    wn += 1;
                }
            } else if b.y <= pt.y && orient_2d_sign(a, b, pt) == Ok(Sign::Negative) {
                wn -= 1;
            }
        }
        wn
    }

    /// Exact point-in-loop inclusion test (inclusive of the loop boundary).
    pub fn contains_point(&self, pt: DVec2) -> bool {
        self.classify_point(pt, true)
    }

    /// Exact strict interior point-in-loop test (returns `false` on the loop boundary).
    pub fn contains_point_strict(&self, pt: DVec2) -> bool {
        self.classify_point(pt, false)
    }

    fn classify_point(&self, pt: DVec2, boundary_inside: bool) -> bool {
        let n = self.points_uv.len();
        if n < 3 || !pt.x.is_finite() || !pt.y.is_finite() {
            return false;
        }
        let Some((min_uv, max_uv)) = self.uv_bounds() else {
            return false;
        };
        let scale = 1.0 + max_uv.x.abs().max(max_uv.y.abs()).max(min_uv.x.abs()).max(min_uv.y.abs());
        let eps = 1e-13 * scale;
        if pt.x < min_uv.x - eps
            || pt.x > max_uv.x + eps
            || pt.y < min_uv.y - eps
            || pt.y > max_uv.y + eps
        {
            return false;
        }

        let mut wn = 0i32;
        for i in 0..n {
            let a = self.points_uv[i];
            let b = self.points_uv[(i + 1) % n];
            if a == b {
                continue;
            }
            if point_on_segment_2d(a, b, pt, eps) {
                return boundary_inside;
            }
            if a.y <= pt.y {
                if b.y > pt.y && orient_2d_sign(a, b, pt) == Ok(Sign::Positive) {
                    wn += 1;
                }
            } else if b.y <= pt.y && orient_2d_sign(a, b, pt) == Ok(Sign::Negative) {
                wn -= 1;
            }
        }
        wn != 0
    }
}

/// Pure-NURBS trimmed surface defined by an underlying [`NurbsSurface`], one outer UV boundary
/// loop (CCW), and zero or more interior hole loops (CW).
#[derive(Debug, Clone, PartialEq)]
pub struct TrimmedNurbsSurface {
    pub surface: NurbsSurface,
    pub outer_loop: TrimLoop2D,
    pub inner_loops: Vec<TrimLoop2D>,
}

impl TrimmedNurbsSurface {
    /// Wraps a full untrimmed [`NurbsSurface`] with its exact natural domain boundary as `outer_loop`.
    pub fn untrimmed(surface: NurbsSurface) -> Self {
        let (u0, u1) = surface.domain_u();
        let (v0, v1) = surface.domain_v();
        let outer_loop = TrimLoop2D {
            points_uv: vec![
                DVec2::new(u0, v0),
                DVec2::new(u1, v0),
                DVec2::new(u1, v1),
                DVec2::new(u0, v1),
            ],
            is_outer: true,
        };
        Self {
            surface,
            outer_loop,
            inner_loops: Vec::new(),
        }
    }

    /// Constructs a validated [`TrimmedNurbsSurface`] from an underlying surface, an outer trim
    /// loop, and optional interior hole loops. Loop orientations are normalized automatically
    /// (outer CCW, holes CW).
    pub fn with_trim_loops(
        surface: NurbsSurface,
        outer_loop: TrimLoop2D,
        inner_loops: Vec<TrimLoop2D>,
    ) -> Result<Self, GeomError> {
        let outer = TrimLoop2D::new(outer_loop.points_uv, true)?;
        validate_loop_in_surface_domain(&surface, &outer)?;

        let mut trimmed = Self {
            surface,
            outer_loop: outer,
            inner_loops: Vec::with_capacity(inner_loops.len()),
        };
        for hole in inner_loops {
            trimmed.add_hole_loop(hole)?;
        }
        Ok(trimmed)
    }

    /// Validates, normalizes to CW (`is_outer = false`), and appends an interior hole loop.
    pub fn add_hole_loop(&mut self, hole: TrimLoop2D) -> Result<(), GeomError> {
        let normalized_hole = TrimLoop2D::new(hole.points_uv, false)?;
        validate_loop_in_surface_domain(&self.surface, &normalized_hole)?;

        let outer_area = self.outer_loop.signed_area().abs();
        let hole_area = normalized_hole.signed_area().abs();
        if hole_area >= outer_area {
            return Err(GeomError::InvalidParameter(
                "hole loop area must be strictly smaller than outer loop area",
            ));
        }
        let h_pts = &normalized_hole.points_uv;
        let hn = h_pts.len();
        for i in 0..hn {
            let a = h_pts[i];
            let b = h_pts[(i + 1) % hn];
            let mid = 0.5 * (a + b);
            if !self.outer_loop.contains_point(a) || !self.outer_loop.contains_point(mid) {
                return Err(GeomError::InvalidParameter(
                    "hole loop must lie completely within the outer trim loop",
                ));
            }
        }
        if loops_properly_cross(&normalized_hole, &self.outer_loop) {
            return Err(GeomError::InvalidParameter(
                "hole loop edges cannot cross the outer trim loop",
            ));
        }
        for existing in &self.inner_loops {
            if loops_properly_cross(&normalized_hole, existing) {
                return Err(GeomError::InvalidParameter(
                    "hole loop edges cannot cross an existing hole loop",
                ));
            }
            for i in 0..hn {
                let a = h_pts[i];
                let mid = 0.5 * (a + h_pts[(i + 1) % hn]);
                if existing.contains_point_strict(a) || existing.contains_point_strict(mid) {
                    return Err(GeomError::InvalidParameter(
                        "hole loop cannot overlap or lie inside an existing hole loop",
                    ));
                }
            }
            let en = existing.points_uv.len();
            for i in 0..en {
                let a = existing.points_uv[i];
                let mid = 0.5 * (a + existing.points_uv[(i + 1) % en]);
                if normalized_hole.contains_point_strict(a)
                    || normalized_hole.contains_point_strict(mid)
                {
                    return Err(GeomError::InvalidParameter(
                        "hole loop cannot enclose an existing hole loop",
                    ));
                }
            }
        }
        self.inner_loops.push(normalized_hole);
        Ok(())
    }

    /// Alias **Untrim**: recovers the full underlying untrimmed [`NurbsSurface`].
    pub fn untrim(&self) -> NurbsSurface {
        self.surface.clone()
    }

    /// Returns `true` iff `(u, v)` lies inside the surface domain and inside the trimmed region
    /// (inside `outer_loop` and not strictly inside any hole in `inner_loops`).
    pub fn contains_uv(&self, u: f64, v: f64) -> bool {
        if !u.is_finite() || !v.is_finite() {
            return false;
        }
        let (u0, u1) = self.surface.domain_u();
        let (v0, v1) = self.surface.domain_v();
        let tol_u = 1e-12 * (u1 - u0).abs().max(1.0);
        let tol_v = 1e-12 * (v1 - v0).abs().max(1.0);
        if u < u0 - tol_u || u > u1 + tol_u || v < v0 - tol_v || v > v1 + tol_v {
            return false;
        }
        let pt = DVec2::new(u, v);
        self.outer_loop.contains_point(pt)
            && !self
                .inner_loops
                .iter()
                .any(|hole| hole.contains_point_strict(pt))
    }

    /// Evaluates the underlying NURBS surface at `(u, v)` only if `(u, v)` lies inside the active
    /// trimmed region; returns `None` if `(u, v)` is trimmed away or outside the domain.
    pub fn evaluate_if_inside(&self, u: f64, v: f64) -> Option<SurfaceEval> {
        if !self.contains_uv(u, v) {
            return None;
        }
        let (u0, u1) = self.surface.domain_u();
        let (v0, v1) = self.surface.domain_v();
        Some(self.surface.evaluate(u.clamp(u0, u1), v.clamp(v0, v1)))
    }
}

/// Output of Alias **Trim Convert** (`trim_convert_four_sided`): an untrimmed natural 4-sided
/// [`NurbsSurface`] of explicit `(deg_u, deg_v, spans_u, spans_v)` with certified 3D deviation metrics.
#[derive(Debug, Clone)]
pub struct TrimConvertResult {
    /// Clean untrimmed natural 4-sided NURBS surface refit to the trimmed region.
    pub surface: NurbsSurface,
    /// Maximum 3D Euclidean deviation between the refit surface and the original trimmed surface
    /// across interior and boundary checkpoints.
    pub max_surface_deviation: f64,
    /// Maximum 3D Euclidean deviation along all 4 trim boundaries.
    pub max_boundary_deviation: f64,
}

/// Alias **Trim Convert**: refits a 4-sided trimmed UV region on `surface` bounded by four ordered
/// UV boundary polylines `[u0_v, u1_v, v0_u, v1_u]` (`s = 0`, `s = 1`, `t = 0`, `t = 1`) into a
/// clean untrimmed natural 4-sided [`NurbsSurface`] with explicit `(deg_u, deg_v, spans_u, spans_v)`.
///
/// Method:
/// 1. Auto-orients and verifies corner closure of the 4 UV boundary polylines.
/// 2. Maps `(s, t) ∈ [0, 1]^2` into surface UV space via a bilinearly-blended Coons UV patch.
/// 3. Evaluates `P(s, t) = S(u(s, t), v(s, t))` over a dense tensor-product grid.
/// 4. Fits the 4 boundaries with exact corner locking and solves the interior control points via
///    exact separable tensor-product SPD least squares.
/// 5. Certifies `max_surface_deviation` and `max_boundary_deviation` in 3D Euclidean space.
pub fn trim_convert_four_sided(
    surface: &NurbsSurface,
    boundaries_uv: [&[DVec2]; 4],
    deg_u: usize,
    deg_v: usize,
    spans_u: usize,
    spans_v: usize,
) -> Result<TrimConvertResult, GeomError> {
    if deg_u == 0 || deg_u > 11 {
        return Err(GeomError::InvalidDegree(deg_u, 11));
    }
    if deg_v == 0 || deg_v > 11 {
        return Err(GeomError::InvalidDegree(deg_v, 11));
    }
    if spans_u == 0 || spans_v == 0 {
        return Err(GeomError::InvalidParameter(
            "trim_convert_four_sided requires spans_u >= 1 and spans_v >= 1",
        ));
    }

    for boundary in &boundaries_uv {
        if boundary.len() < 2 {
            return Err(GeomError::InvalidParameter(
                "each UV trim boundary requires at least 2 points",
            ));
        }
        if boundary
            .iter()
            .any(|p| !p.x.is_finite() || !p.y.is_finite())
        {
            return Err(GeomError::InvalidParameter(
                "UV trim boundary coordinates must be finite",
            ));
        }
    }

    let (u_min, u_max) = surface.domain_u();
    let (v_min, v_max) = surface.domain_v();
    let u_span = (u_max - u_min).abs().max(1.0);
    let v_span = (v_max - v_min).abs().max(1.0);
    let dom_tol_u = 1e-6 * u_span;
    let dom_tol_v = 1e-6 * v_span;
    for boundary in &boundaries_uv {
        for &p in *boundary {
            if p.x < u_min - dom_tol_u
                || p.x > u_max + dom_tol_u
                || p.y < v_min - dom_tol_v
                || p.y > v_max + dom_tol_v
            {
                return Err(GeomError::InvalidParameter(
                    "UV trim boundary lies outside surface parameter domain",
                ));
            }
        }
    }

    // Orient [u0_v, u1_v, v0_u, v1_u] consistently so:
    //   c00 = u0_v[0] == v0_u[0],  c10 = u1_v[0] == v0_u[last],
    //   c01 = u0_v[last] == v1_u[0], c11 = u1_v[last] == v1_u[last].
    let mut u0_v = boundaries_uv[0].to_vec();
    let mut u1_v = boundaries_uv[1].to_vec();
    let mut v0_u = boundaries_uv[2].to_vec();
    let mut v1_u = boundaries_uv[3].to_vec();

    let v0_start = v0_u[0];
    let v0_end = *v0_u.last().unwrap();
    let d_no_flip = min_end_dist(v0_start, &u0_v) + min_end_dist(v0_end, &u1_v);
    let d_flip = min_end_dist(v0_end, &u0_v) + min_end_dist(v0_start, &u1_v);
    if d_flip < d_no_flip {
        v0_u.reverse();
    }

    let p00 = v0_u[0];
    let p10 = *v0_u.last().unwrap();
    if (*u0_v.last().unwrap() - p00).length_squared() < (u0_v[0] - p00).length_squared() {
        u0_v.reverse();
    }
    if (*u1_v.last().unwrap() - p10).length_squared() < (u1_v[0] - p10).length_squared() {
        u1_v.reverse();
    }

    let p01 = *u0_v.last().unwrap();
    let p11 = *u1_v.last().unwrap();
    let v1_fwd = (v1_u[0] - p01).length() + (*v1_u.last().unwrap() - p11).length();
    let v1_rev = (*v1_u.last().unwrap() - p01).length() + (v1_u[0] - p11).length();
    if v1_rev < v1_fwd {
        v1_u.reverse();
    }

    let uv_diag = u_span.hypot(v_span);
    let corner_tol = 1e-3 * uv_diag;
    let gaps = [
        (u0_v[0] - v0_u[0]).length(),
        (u1_v[0] - *v0_u.last().unwrap()).length(),
        (*u0_v.last().unwrap() - v1_u[0]).length(),
        (*u1_v.last().unwrap() - *v1_u.last().unwrap()).length(),
    ];
    if gaps.iter().any(|&g| g > corner_tol) {
        return Err(GeomError::InvalidParameter(
            "4 UV boundary polylines do not meet cleanly at 4 corners",
        ));
    }

    // Snap corners to exact midpoints so the bilinearly-blended Coons UV map is exact at edges.
    let c00 = 0.5 * (u0_v[0] + v0_u[0]);
    let c10 = 0.5 * (u1_v[0] + *v0_u.last().unwrap());
    let c01 = 0.5 * (*u0_v.last().unwrap() + v1_u[0]);
    let c11 = 0.5 * (*u1_v.last().unwrap() + *v1_u.last().unwrap());
    u0_v[0] = c00;
    v0_u[0] = c00;
    u1_v[0] = c10;
    *v0_u.last_mut().unwrap() = c10;
    *u0_v.last_mut().unwrap() = c01;
    v1_u[0] = c01;
    *u1_v.last_mut().unwrap() = c11;
    *v1_u.last_mut().unwrap() = c11;

    // Verify non-degenerate quad area in UV space
    let diag_a = c11 - c00;
    let diag_b = c01 - c10;
    let approx_area = 0.5 * (diag_a.x * diag_b.y - diag_a.y * diag_b.x).abs();
    if approx_area <= 1e-14 * u_span * v_span {
        return Err(GeomError::InvalidParameter(
            "4-sided UV trim region has degenerate area",
        ));
    }

    let poly_u0 = Polyline2D::new_on_surface(u0_v, surface);
    let poly_u1 = Polyline2D::new_on_surface(u1_v, surface);
    let poly_v0 = Polyline2D::new_on_surface(v0_u, surface);
    let poly_v1 = Polyline2D::new_on_surface(v1_u, surface);

    let eval_coons_uv = |s: f64, t: f64| -> DVec2 {
        let cu0 = poly_u0.eval(t);
        let cu1 = poly_u1.eval(t);
        let cv0 = poly_v0.eval(s);
        let cv1 = poly_v1.eval(s);
        let bilin = (1.0 - s) * (1.0 - t) * c00
            + s * (1.0 - t) * c10
            + (1.0 - s) * t * c01
            + s * t * c11;
        let raw = (1.0 - s) * cu0 + s * cu1 + (1.0 - t) * cv0 + t * cv1 - bilin;
        DVec2::new(raw.x.clamp(u_min, u_max), raw.y.clamp(v_min, v_max))
    };

    let nu = deg_u + spans_u;
    let nv = deg_v + spans_v;
    let knots_u = uniform_clamped_knots(deg_u, spans_u);
    let knots_v = uniform_clamped_knots(deg_v, spans_v);

    let ms = (nu * 4).max(25);
    let mt = (nv * 4).max(25);
    let s_vals: Vec<f64> = (0..ms).map(|a| (a as f64) / ((ms - 1) as f64)).collect();
    let t_vals: Vec<f64> = (0..mt).map(|b| (b as f64) / ((mt - 1) as f64)).collect();

    let mut grid = vec![DVec3::ZERO; ms * mt];
    for (a, &s) in s_vals.iter().enumerate() {
        for (b, &t) in t_vals.iter().enumerate() {
            let uv = eval_coons_uv(s, t);
            grid[a * mt + b] = surface.evaluate(uv.x, uv.y).point;
        }
    }

    let bu = build_basis_matrix(nu, deg_u, &knots_u, &s_vals);
    let bv = build_basis_matrix(nv, deg_v, &knots_v, &t_vals);

    let mut ctrl = vec![DVec3::ZERO; nu * nv];

    // Fit the 4 boundary curves with exact corner locking
    let edge_u0: Vec<DVec3> = (0..mt).map(|b| grid[b]).collect();
    let edge_u1: Vec<DVec3> = (0..mt).map(|b| grid[(ms - 1) * mt + b]).collect();
    let edge_v0: Vec<DVec3> = (0..ms).map(|a| grid[a * mt]).collect();
    let edge_v1: Vec<DVec3> = (0..ms).map(|a| grid[a * mt + (mt - 1)]).collect();

    let ctrl_u0 = fit_locked_1d(nv, mt, &bv, &edge_u0)?;
    let ctrl_u1 = fit_locked_1d(nv, mt, &bv, &edge_u1)?;
    let ctrl_v0 = fit_locked_1d(nu, ms, &bu, &edge_v0)?;
    let ctrl_v1 = fit_locked_1d(nu, ms, &bu, &edge_v1)?;

    for j in 0..nv {
        ctrl[j] = ctrl_u0[j];
        ctrl[(nu - 1) * nv + j] = ctrl_u1[j];
    }
    for i in 0..nu {
        ctrl[i * nv] = ctrl_v0[i];
        ctrl[i * nv + (nv - 1)] = ctrl_v1[i];
    }

    // Solve interior control points via exact separable tensor-product least squares
    let iu_cnt = nu.saturating_sub(2);
    let iv_cnt = nv.saturating_sub(2);
    if iu_cnt > 0 && iv_cnt > 0 {
        let mut c_row0 = vec![DVec3::ZERO; mt];
        let mut c_rown = vec![DVec3::ZERO; mt];
        for b in 0..mt {
            let mut acc0 = DVec3::ZERO;
            let mut accn = DVec3::ZERO;
            for j in 0..nv {
                let w = bv[b * nv + j];
                if w != 0.0 {
                    acc0 += w * ctrl[j];
                    accn += w * ctrl[(nu - 1) * nv + j];
                }
            }
            c_row0[b] = acc0;
            c_rown[b] = accn;
        }

        let mut c_col0 = vec![DVec3::ZERO; ms];
        let mut c_coln = vec![DVec3::ZERO; ms];
        for a in 0..ms {
            let mut acc0 = DVec3::ZERO;
            let mut accn = DVec3::ZERO;
            for i in 1..(nu - 1) {
                let w = bu[a * nu + i];
                if w != 0.0 {
                    acc0 += w * ctrl[i * nv];
                    accn += w * ctrl[i * nv + (nv - 1)];
                }
            }
            c_col0[a] = acc0;
            c_coln[a] = accn;
        }

        let mut rem = vec![DVec3::ZERO; ms * mt];
        for a in 0..ms {
            let bu0 = bu[a * nu];
            let bun = bu[a * nu + (nu - 1)];
            for b in 0..mt {
                let bv0 = bv[b * nv];
                let bvn = bv[b * nv + (nv - 1)];
                rem[a * mt + b] = grid[a * mt + b]
                    - bu0 * c_row0[b]
                    - bun * c_rown[b]
                    - bv0 * c_col0[a]
                    - bvn * c_coln[a];
            }
        }

        // Step A: (B_u_int^T B_u_int) Y = B_u_int^T R
        let mut gram_u = vec![0.0_f64; iu_cnt * iu_cnt];
        let mut rhs_u = vec![0.0_f64; iu_cnt * (3 * mt)];
        for a in 0..ms {
            for p in 0..iu_cnt {
                let bp = bu[a * nu + (p + 1)];
                if bp == 0.0 {
                    continue;
                }
                for q in 0..iu_cnt {
                    gram_u[p * iu_cnt + q] += bp * bu[a * nu + (q + 1)];
                }
                let row_off = p * (3 * mt);
                for b in 0..mt {
                    let r = rem[a * mt + b];
                    rhs_u[row_off + 3 * b] += bp * r.x;
                    rhs_u[row_off + 3 * b + 1] += bp * r.y;
                    rhs_u[row_off + 3 * b + 2] += bp * r.z;
                }
            }
        }
        for p in 0..iu_cnt {
            gram_u[p * iu_cnt + p] += 1e-13;
        }
        let y_flat = solve_spd_multi_rhs(iu_cnt, 3 * mt, &gram_u, &rhs_u)
            .map_err(|_| GeomError::InvalidParameter("singular u-direction trim convert fit"))?;

        // Step B: (B_v_int^T B_v_int) C_int^T = B_v_int^T Y^T
        let mut gram_v = vec![0.0_f64; iv_cnt * iv_cnt];
        let mut rhs_v = vec![0.0_f64; iv_cnt * (3 * iu_cnt)];
        for b in 0..mt {
            for p in 0..iv_cnt {
                let bp = bv[b * nv + (p + 1)];
                if bp == 0.0 {
                    continue;
                }
                for q in 0..iv_cnt {
                    gram_v[p * iv_cnt + q] += bp * bv[b * nv + (q + 1)];
                }
                let row_off = p * (3 * iu_cnt);
                for i_int in 0..iu_cnt {
                    let y_off = i_int * (3 * mt) + 3 * b;
                    rhs_v[row_off + 3 * i_int] += bp * y_flat[y_off];
                    rhs_v[row_off + 3 * i_int + 1] += bp * y_flat[y_off + 1];
                    rhs_v[row_off + 3 * i_int + 2] += bp * y_flat[y_off + 2];
                }
            }
        }
        for p in 0..iv_cnt {
            gram_v[p * iv_cnt + p] += 1e-13;
        }
        let c_flat = solve_spd_multi_rhs(iv_cnt, 3 * iu_cnt, &gram_v, &rhs_v)
            .map_err(|_| GeomError::InvalidParameter("singular v-direction trim convert fit"))?;

        for i_int in 0..iu_cnt {
            for j_int in 0..iv_cnt {
                let off = j_int * (3 * iu_cnt) + 3 * i_int;
                ctrl[(i_int + 1) * nv + (j_int + 1)] =
                    DVec3::new(c_flat[off], c_flat[off + 1], c_flat[off + 2]);
            }
        }
    }

    let weights = vec![1.0; nu * nv];
    let refit = NurbsSurface::new(deg_u, deg_v, knots_u, knots_v, nu, nv, &ctrl, &weights)?;

    // Certify worst-case boundary and interior 3D Euclidean deviations off the fit sample grid
    let mut max_boundary_deviation = 0.0_f64;
    let nb = (nu.max(nv) * 6 + 1).max(49);
    for k in 0..=nb {
        let p = (k as f64) / (nb as f64);
        for &(s, t) in &[(0.0, p), (1.0, p), (p, 0.0), (p, 1.0)] {
            let uv = eval_coons_uv(s, t);
            let orig_pt = surface.evaluate(uv.x, uv.y).point;
            let fit_pt = refit.evaluate(s, t).point;
            max_boundary_deviation = max_boundary_deviation.max((fit_pt - orig_pt).length());
        }
    }

    let mut max_surface_deviation = max_boundary_deviation;
    let ns_chk_u = (nu * 4 + 1).max(33);
    let ns_chk_v = (nv * 4 + 1).max(33);
    for iu in 0..=ns_chk_u {
        let s = (iu as f64) / (ns_chk_u as f64);
        for iv in 0..=ns_chk_v {
            let t = (iv as f64) / (ns_chk_v as f64);
            let uv = eval_coons_uv(s, t);
            let orig_pt = surface.evaluate(uv.x, uv.y).point;
            let fit_pt = refit.evaluate(s, t).point;
            max_surface_deviation = max_surface_deviation.max((fit_pt - orig_pt).length());
        }
    }

    Ok(TrimConvertResult {
        surface: refit,
        max_surface_deviation,
        max_boundary_deviation,
    })
}

fn validate_loop_in_surface_domain(
    surface: &NurbsSurface,
    loop_2d: &TrimLoop2D,
) -> Result<(), GeomError> {
    let (u0, u1) = surface.domain_u();
    let (v0, v1) = surface.domain_v();
    let tol_u = 1e-9 * (u1 - u0).abs().max(1.0);
    let tol_v = 1e-9 * (v1 - v0).abs().max(1.0);
    for &p in &loop_2d.points_uv {
        if p.x < u0 - tol_u || p.x > u1 + tol_u || p.y < v0 - tol_v || p.y > v1 + tol_v {
            return Err(GeomError::InvalidParameter(
                "trim loop vertex lies outside surface UV domain",
            ));
        }
    }
    Ok(())
}

/// Returns `true` iff open segments `(a, b)` and `(c, d)` strictly cross each other (exact predicate).
fn segments_properly_cross_2d(a: DVec2, b: DVec2, c: DVec2, d: DVec2) -> bool {
    if a.x.max(b.x) < c.x.min(d.x)
        || c.x.max(d.x) < a.x.min(b.x)
        || a.y.max(b.y) < c.y.min(d.y)
        || c.y.max(d.y) < a.y.min(b.y)
    {
        return false;
    }
    let o1 = orient_2d_sign(a, b, c);
    let o2 = orient_2d_sign(a, b, d);
    let o3 = orient_2d_sign(c, d, a);
    let o4 = orient_2d_sign(c, d, b);
    matches!(
        (o1, o2, o3, o4),
        (Ok(Sign::Positive), Ok(Sign::Negative), Ok(Sign::Positive), Ok(Sign::Negative))
            | (Ok(Sign::Positive), Ok(Sign::Negative), Ok(Sign::Negative), Ok(Sign::Positive))
            | (Ok(Sign::Negative), Ok(Sign::Positive), Ok(Sign::Positive), Ok(Sign::Negative))
            | (Ok(Sign::Negative), Ok(Sign::Positive), Ok(Sign::Negative), Ok(Sign::Positive))
    )
}

fn loops_properly_cross(a: &TrimLoop2D, b: &TrimLoop2D) -> bool {
    let na = a.points_uv.len();
    let nb = b.points_uv.len();
    for i in 0..na {
        let a0 = a.points_uv[i];
        let a1 = a.points_uv[(i + 1) % na];
        for j in 0..nb {
            let b0 = b.points_uv[j];
            let b1 = b.points_uv[(j + 1) % nb];
            if segments_properly_cross_2d(a0, a1, b0, b1) {
                return true;
            }
        }
    }
    false
}

/// Returns `true` if `pt` lies on closed segment `[a, b]` either exactly (`orient_2d_sign == Zero`
/// within bounding box) or within Euclidean distance `eps`.
fn point_on_segment_2d(a: DVec2, b: DVec2, pt: DVec2, eps: f64) -> bool {
    let min_x = a.x.min(b.x);
    let max_x = a.x.max(b.x);
    let min_y = a.y.min(b.y);
    let max_y = a.y.max(b.y);
    if pt.x < min_x - eps || pt.x > max_x + eps || pt.y < min_y - eps || pt.y > max_y + eps {
        return false;
    }
    if orient_2d_sign(a, b, pt) == Ok(Sign::Zero)
        && pt.x >= min_x
        && pt.x <= max_x
        && pt.y >= min_y
        && pt.y <= max_y
    {
        return true;
    }
    let ab = b - a;
    let len2 = ab.length_squared();
    if len2 <= 1e-30 {
        return (pt - a).length() <= eps;
    }
    let t = ((pt - a).dot(ab) / len2).clamp(0.0, 1.0);
    let proj = a + t * ab;
    (pt - proj).length() <= eps
}

#[inline]
fn min_end_dist(pt: DVec2, poly: &[DVec2]) -> f64 {
    let d0 = (pt - poly[0]).length();
    let d1 = (pt - *poly.last().unwrap()).length();
    d0.min(d1)
}

/// Chord-length parameterized 2D UV polyline over `[0, 1]`.
struct Polyline2D {
    pts: Vec<DVec2>,
    params: Vec<f64>,
}

impl Polyline2D {
    /// Parameterizes the UV polyline by 3D chord length along `surface` (`||S(p_i) - S(p_{i-1})||`),
    /// eliminating UV-metric aspect-ratio distortion on anisotropic surfaces (cylinders, spheres,
    /// toruses) while keeping 2-point straight UV edges exactly affine (`params = [0.0, 1.0]`).
    fn new_on_surface(pts: Vec<DVec2>, surface: &NurbsSurface) -> Self {
        let (u_min, u_max) = surface.domain_u();
        let (v_min, v_max) = surface.domain_v();
        let n = pts.len();
        let mut params = vec![0.0; n];
        let mut total_3d = 0.0;
        if n >= 2 {
            let mut prev_3d = surface
                .evaluate(pts[0].x.clamp(u_min, u_max), pts[0].y.clamp(v_min, v_max))
                .point;
            for i in 1..n {
                let cur_3d = surface
                    .evaluate(pts[i].x.clamp(u_min, u_max), pts[i].y.clamp(v_min, v_max))
                    .point;
                total_3d += (cur_3d - prev_3d).length();
                params[i] = total_3d;
                prev_3d = cur_3d;
            }
        }
        if total_3d > 1e-15 {
            for p in &mut params {
                *p /= total_3d;
            }
            params[n - 1] = 1.0;
        } else {
            let mut total = 0.0;
            for i in 1..n {
                total += (pts[i] - pts[i - 1]).length();
                params[i] = total;
            }
            if total > 1e-15 {
                for p in &mut params {
                    *p /= total;
                }
                params[n - 1] = 1.0;
            } else if n > 1 {
                for (i, p) in params.iter_mut().enumerate() {
                    *p = (i as f64) / ((n - 1) as f64);
                }
            }
        }
        Self { pts, params }
    }

    fn eval(&self, s: f64) -> DVec2 {
        let u = s.clamp(0.0, 1.0);
        let n = self.pts.len();
        if n == 1 || u <= 0.0 {
            return self.pts[0];
        }
        if u >= 1.0 {
            return self.pts[n - 1];
        }
        let mut lo = 0usize;
        let mut hi = n - 1;
        while lo + 1 < hi {
            let mid = (lo + hi) / 2;
            if self.params[mid] <= u {
                lo = mid;
            } else {
                hi = mid;
            }
        }
        let span = self.params[hi] - self.params[lo];
        if span <= 1e-15 {
            return self.pts[lo];
        }
        let alpha = ((u - self.params[lo]) / span).clamp(0.0, 1.0);
        (1.0 - alpha) * self.pts[lo] + alpha * self.pts[hi]
    }
}

fn uniform_clamped_knots(deg: usize, spans: usize) -> Vec<f64> {
    let mut knots = Vec::with_capacity(deg + spans + deg + 1);
    knots.extend(std::iter::repeat_n(0.0, deg + 1));
    for i in 1..spans {
        knots.push((i as f64) / (spans as f64));
    }
    knots.extend(std::iter::repeat_n(1.0, deg + 1));
    knots
}

fn build_basis_matrix(n_ctrl: usize, deg: usize, knots: &[f64], params: &[f64]) -> Vec<f64> {
    let m = params.len();
    let mut mat = vec![0.0_f64; m * n_ctrl];
    for (row, &u) in params.iter().enumerate() {
        let span = find_knot_span(n_ctrl, deg, u, knots);
        let basis = bspline_basis_derivs(span, u, deg, 0, knots);
        for (r, &bv) in basis[0].iter().enumerate().take(deg + 1) {
            mat[row * n_ctrl + (span - deg + r)] = bv;
        }
    }
    mat
}

fn fit_locked_1d(
    n_ctrl: usize,
    n_samples: usize,
    basis: &[f64],
    samples: &[DVec3],
) -> Result<Vec<DVec3>, GeomError> {
    let mut out = vec![DVec3::ZERO; n_ctrl];
    out[0] = samples[0];
    out[n_ctrl - 1] = samples[n_samples - 1];
    let inner = n_ctrl.saturating_sub(2);
    if inner == 0 {
        return Ok(out);
    }

    let mut ata = vec![0.0_f64; inner * inner];
    let mut atb = vec![0.0_f64; inner * 3];
    for (s_idx, &sample) in samples.iter().enumerate().take(n_samples) {
        let row_off = s_idx * n_ctrl;
        let rhs = sample - basis[row_off] * out[0] - basis[row_off + n_ctrl - 1] * out[n_ctrl - 1];
        for i in 0..inner {
            let bi = basis[row_off + i + 1];
            if bi == 0.0 {
                continue;
            }
            atb[i * 3] += bi * rhs.x;
            atb[i * 3 + 1] += bi * rhs.y;
            atb[i * 3 + 2] += bi * rhs.z;
            for j in 0..inner {
                ata[i * inner + j] += bi * basis[row_off + j + 1];
            }
        }
    }
    for i in 0..inner {
        ata[i * inner + i] += 1e-13;
    }
    let sol = solve_spd_multi_rhs(inner, 3, &ata, &atb)
        .map_err(|_| GeomError::InvalidParameter("singular boundary trim convert fit"))?;
    for i in 0..inner {
        out[i + 1] = DVec3::new(sol[i * 3], sol[i * 3 + 1], sol[i * 3 + 2]);
    }
    Ok(out)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::analytic::Axis3;

    #[test]
    fn trim_loop_orientation_area_and_exact_winding() {
        // CW outer loop input should normalize to CCW with positive area
        let cw_square = vec![
            DVec2::new(0.0, 0.0),
            DVec2::new(0.0, 1.0),
            DVec2::new(1.0, 1.0),
            DVec2::new(1.0, 0.0),
            DVec2::new(0.0, 0.0), // duplicate closing vertex
        ];
        let outer = TrimLoop2D::new(cw_square, true).unwrap();
        assert_eq!(outer.points_uv.len(), 4);
        assert!(outer.is_ccw());
        assert!((outer.signed_area() - 1.0).abs() < 1e-14);
        assert!(outer.contains_point(DVec2::new(0.5, 0.5)));
        assert!(outer.contains_point(DVec2::new(0.0, 0.5))); // on boundary
        assert!(!outer.contains_point_strict(DVec2::new(0.0, 0.5)));
        assert!(!outer.contains_point(DVec2::new(-1e-9, 0.5)));
        assert!(!outer.contains_point(DVec2::new(1.5, 0.5)));

        // Non-convex L-shaped polygon testing vertex-ray grazing edge cases
        let l_shape = TrimLoop2D::new(
            vec![
                DVec2::new(0.0, 0.0),
                DVec2::new(2.0, 0.0),
                DVec2::new(2.0, 1.0),
                DVec2::new(1.0, 1.0),
                DVec2::new(1.0, 2.0),
                DVec2::new(0.0, 2.0),
            ],
            true,
        )
        .unwrap();
        assert!((l_shape.signed_area() - 3.0).abs() < 1e-14);
        assert!(l_shape.contains_point(DVec2::new(0.5, 1.0))); // ray grazes vertex (1, 1) and (2, 1)
        assert!(!l_shape.contains_point(DVec2::new(1.5, 1.5)));
        assert!(l_shape.contains_point(DVec2::new(0.5, 1.5)));
    }

    #[test]
    fn trimmed_surface_holes_and_untrim() {
        let cyl = NurbsSurface::cylinder(Axis3::world(DVec3::ZERO), 2.0, 5.0).unwrap();
        let mut trimmed = TrimmedNurbsSurface::untrimmed(cyl.clone());
        assert!(trimmed.contains_uv(0.5, 0.5));
        assert!(trimmed.evaluate_if_inside(0.0, 0.5).is_some());

        // Add rectangular hole [0.3, 0.7] × [0.3, 0.7]
        let hole = TrimLoop2D::rectangle((0.3, 0.7), (0.3, 0.7), false).unwrap();
        assert!(!hole.is_ccw());
        trimmed.add_hole_loop(hole).unwrap();
        assert!(!trimmed.contains_uv(0.5, 0.5));
        assert!(trimmed.evaluate_if_inside(0.5, 0.5).is_none());
        assert!(trimmed.contains_uv(0.1, 0.5));
        assert!(trimmed.evaluate_if_inside(0.1, 0.5).is_some());

        // Reject overlapping and nested holes
        let overlapping_hole = TrimLoop2D::rectangle((0.5, 0.8), (0.5, 0.8), false).unwrap();
        assert!(trimmed.add_hole_loop(overlapping_hole).is_err());
        let nested_hole = TrimLoop2D::rectangle((0.4, 0.6), (0.4, 0.6), false).unwrap();
        assert!(trimmed.add_hole_loop(nested_hole).is_err());

        // Reject a hole whose vertices all lie inside a non-convex L-shaped outer loop but whose
        // edge cuts across the concave cutout outside the outer loop
        let l_outer = TrimLoop2D::new(
            vec![
                DVec2::new(0.0, 0.0),
                DVec2::new(1.0, 0.0),
                DVec2::new(1.0, 0.4),
                DVec2::new(0.4, 0.4),
                DVec2::new(0.4, 1.0),
                DVec2::new(0.0, 1.0),
            ],
            true,
        )
        .unwrap();
        let mut l_trimmed = TrimmedNurbsSurface::with_trim_loops(cyl.clone(), l_outer, vec![]).unwrap();
        let bad_diag_hole = TrimLoop2D::new(
            vec![
                DVec2::new(0.2, 0.2),
                DVec2::new(0.8, 0.2),
                DVec2::new(0.2, 0.8),
            ],
            false,
        )
        .unwrap();
        assert!(l_trimmed.add_hole_loop(bad_diag_hole).is_err());

        // Untrim restores full surface
        let restored = trimmed.untrim();
        assert_eq!(restored, cyl);
    }

    #[test]
    fn trim_convert_four_sided_exact_plane_and_curved_sphere_patch() {
        // 1. Sub-region on a plane reproduces exact 3D points to machine precision
        let plane =
            NurbsSurface::plane(DVec3::ZERO, DVec3::X, DVec3::Y, (0.0, 10.0), (0.0, 10.0))
                .unwrap();
        let u0 = [DVec2::new(2.0, 1.0), DVec2::new(2.5, 6.0)];
        let u1 = [DVec2::new(7.0, 1.5), DVec2::new(8.0, 7.0)];
        let v0 = [DVec2::new(2.0, 1.0), DVec2::new(7.0, 1.5)];
        let v1 = [DVec2::new(2.5, 6.0), DVec2::new(8.0, 7.0)];
        let res = trim_convert_four_sided(&plane, [&u0, &u1, &v0, &v1], 1, 1, 1, 1).unwrap();
        assert!(res.max_boundary_deviation < 1e-12);
        assert!(res.max_surface_deviation < 1e-12);
        assert!((res.surface.evaluate(0.0, 0.0).point - DVec3::new(2.0, 1.0, 0.0)).length() < 1e-12);
        assert!((res.surface.evaluate(1.0, 1.0).point - DVec3::new(8.0, 7.0, 0.0)).length() < 1e-12);

        // 1b. Exact bicubic polynomial patch sub-region reproduces to machine precision (< 1e-11)
        let mut bicubic_pts = Vec::with_capacity(16);
        for i in 0..4 {
            let x = i as f64;
            for j in 0..4 {
                let y = j as f64;
                let z = 0.2 * x * x - 0.15 * y * y + 0.08 * x * y * (x - 1.5);
                bicubic_pts.push(DVec3::new(x, y, z));
            }
        }
        let bicubic = NurbsSurface::new(
            3,
            3,
            vec![0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 1.0],
            vec![0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 1.0],
            4,
            4,
            &bicubic_pts,
            &[1.0; 16],
        )
        .unwrap();
        let bu0 = [DVec2::new(0.2, 0.15), DVec2::new(0.2, 0.85)];
        let bu1 = [DVec2::new(0.8, 0.15), DVec2::new(0.8, 0.85)];
        let bv0 = [DVec2::new(0.2, 0.15), DVec2::new(0.8, 0.15)];
        let bv1 = [DVec2::new(0.2, 0.85), DVec2::new(0.8, 0.85)];
        let bicubic_conv =
            trim_convert_four_sided(&bicubic, [&bu0, &bu1, &bv0, &bv1], 3, 3, 1, 1).unwrap();
        assert!(
            bicubic_conv.max_boundary_deviation < 1e-12,
            "bicubic boundary dev: {:e}",
            bicubic_conv.max_boundary_deviation
        );
        assert!(
            bicubic_conv.max_surface_deviation < 1e-12,
            "bicubic surface dev: {:e}",
            bicubic_conv.max_surface_deviation
        );

        // 2. Curved 4-sided trimmed patch on a smooth sphere quadrant refits to < 5e-4
        let sphere = NurbsSurface::sphere(Axis3::world(DVec3::ZERO), 3.0).unwrap();
        let n = 49usize;
        let u0_s: Vec<DVec2> = (0..n)
            .map(|k| {
                let t = k as f64 / (n - 1) as f64;
                DVec2::new(
                    0.03 + 0.015 * (std::f64::consts::PI * t).sin(),
                    0.55 + 0.30 * t,
                )
            })
            .collect();
        let u1_s: Vec<DVec2> = (0..n)
            .map(|k| {
                let t = k as f64 / (n - 1) as f64;
                DVec2::new(
                    0.22 - 0.015 * (std::f64::consts::PI * t).sin(),
                    0.55 + 0.30 * t,
                )
            })
            .collect();
        let v0_s: Vec<DVec2> = (0..n)
            .map(|k| {
                let s = k as f64 / (n - 1) as f64;
                DVec2::new(
                    0.03 + 0.19 * s,
                    0.55 + 0.015 * (std::f64::consts::PI * s).sin(),
                )
            })
            .collect();
        // Deliberately reverse v1_s to verify auto-orientation!
        let v1_s_rev: Vec<DVec2> = (0..n)
            .rev()
            .map(|k| {
                let s = k as f64 / (n - 1) as f64;
                DVec2::new(
                    0.03 + 0.19 * s,
                    0.85 - 0.015 * (std::f64::consts::PI * s).sin(),
                )
            })
            .collect();
        let conv_coarse = trim_convert_four_sided(
            &sphere,
            [&u0_s, &u1_s, &v0_s, &v1_s_rev],
            3,
            3,
            2,
            2,
        )
        .unwrap();
        assert_eq!(conv_coarse.surface.deg_u(), 3);
        assert_eq!(conv_coarse.surface.deg_v(), 3);
        assert_eq!(conv_coarse.surface.nu(), 5);
        assert_eq!(conv_coarse.surface.nv(), 5);

        let conv_fine = trim_convert_four_sided(
            &sphere,
            [&u0_s, &u1_s, &v0_s, &v1_s_rev],
            3,
            3,
            4,
            4,
        )
        .unwrap();
        assert_eq!(conv_fine.surface.nu(), 7);
        assert_eq!(conv_fine.surface.nv(), 7);
        assert!(
            conv_fine.max_boundary_deviation < 5e-4,
            "fine boundary dev too high: {:e}",
            conv_fine.max_boundary_deviation
        );
        assert!(
            conv_fine.max_surface_deviation < 5e-4,
            "fine surface dev too high: {:e}",
            conv_fine.max_surface_deviation
        );
        assert!(conv_fine.max_surface_deviation < conv_coarse.max_surface_deviation);
        // Verify refit points genuinely sit on the radius-3 sphere
        for iu in 0..=8 {
            let s = iu as f64 / 8.0;
            for iv in 0..=8 {
                let t = iv as f64 / 8.0;
                let r = conv_fine.surface.evaluate(s, t).point.length();
                assert!((r - 3.0).abs() < 5e-4, "sphere radius error {r}");
            }
        }
    }
}
