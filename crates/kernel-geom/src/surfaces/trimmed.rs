//! Trimmed NURBS surfaces: a surface, the loop around the part that counts, and the holes in it.

use kernel_math::{DVec2, Sign, orient_2d_sign};

use crate::surfaces::nurbs::NurbsSurface;
use crate::traits::{GeomError, ParametricSurface, SurfaceEval};

impl TrimmedNurbsSurface {
    /// Whether all of the surface is used.
    pub fn is_whole(&self) -> bool {
        let (u, v) = (self.surface.domain_u(), self.surface.domain_v());
        let near = |a: f64, b: f64, d: (f64, f64)| (a - b).abs() <= 1e-9 * (d.1 - d.0);
        let on_side = |a: DVec2, b: DVec2| {
            [u.0, u.1]
                .into_iter()
                .any(|x| near(a.x, x, u) && near(b.x, x, u))
                || [v.0, v.1]
                    .into_iter()
                    .any(|y| near(a.y, y, v) && near(b.y, y, v))
        };
        let p = &self.outer_loop.points_uv;
        self.inner_loops.is_empty() && (0..p.len()).all(|i| on_side(p[i], p[(i + 1) % p.len()]))
    }

    /// The same face seen from behind.
    pub fn reversed(&self) -> Self {
        let (u0, u1) = self.surface.domain_u();
        let mut out = self.clone();
        out.surface = self.surface.reverse_u();
        for l in std::iter::once(&mut out.outer_loop).chain(&mut out.inner_loops) {
            l.points_uv
                .iter_mut()
                .for_each(|p| p.x = (u0 + u1 - p.x).clamp(u0, u1));
            l.normalize_orientation();
        }
        out
    }

    /// Loops around the face, the outer one first.
    pub fn loops(&self) -> impl Iterator<Item = &TrimLoop2D> {
        std::iter::once(&self.outer_loop).chain(&self.inner_loops)
    }
}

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
        let scale = 1.0
            + max_uv
                .x
                .abs()
                .max(max_uv.y.abs())
                .max(min_uv.x.abs())
                .max(min_uv.y.abs());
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
        (
            Ok(Sign::Positive),
            Ok(Sign::Negative),
            Ok(Sign::Positive),
            Ok(Sign::Negative)
        ) | (
            Ok(Sign::Positive),
            Ok(Sign::Negative),
            Ok(Sign::Negative),
            Ok(Sign::Positive)
        ) | (
            Ok(Sign::Negative),
            Ok(Sign::Positive),
            Ok(Sign::Positive),
            Ok(Sign::Negative)
        ) | (
            Ok(Sign::Negative),
            Ok(Sign::Positive),
            Ok(Sign::Negative),
            Ok(Sign::Positive)
        )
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

#[cfg(test)]
mod tests {
    use super::*;
    use crate::frame::Axis3;

    use kernel_math::DVec3;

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
        let mut l_trimmed =
            TrimmedNurbsSurface::with_trim_loops(cyl.clone(), l_outer, vec![]).unwrap();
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
}
