//! Ready-made curves as NURBS, and joining curves without changing their shape.

use std::f64::consts::TAU;

use kernel_math::{DVec2, DVec3, DVec4};

use crate::curves::join::join_exact;
use crate::curves::nurbs::NurbsCurve;
use crate::fitting::solve_interpolation;
use crate::frame::Axis3;
use crate::traits::{GeomError, ParametricCurve};

impl NurbsCurve {
    /// Exact degree-1 NURBS line segment from `start` to `end`.
    pub fn line(start: DVec3, end: DVec3) -> Result<Self, GeomError> {
        Self::new(1, vec![0.0, 0.0, 1.0, 1.0], &[start, end], &[1.0, 1.0])
    }

    /// Exact Alias-style rational quadratic conic section through `p0` and `p2` with tangent
    /// intersection `p1` and shoulder shape factor `rho ∈ (0, 1)` (`rho = 0.5` parabola,
    /// `< 0.5` ellipse, `> 0.5` hyperbola).
    pub fn conic(p0: DVec3, p1: DVec3, p2: DVec3, rho: f64) -> Result<Self, GeomError> {
        if !(rho > 0.0 && rho < 1.0 && rho.is_finite()) {
            return Err(GeomError::InvalidParameter(
                "conic rho must lie strictly in (0, 1)",
            ));
        }
        let w1 = rho / (1.0 - rho);
        Self::new(
            2,
            vec![0.0, 0.0, 0.0, 1.0, 1.0, 1.0],
            &[p0, p1, p2],
            &[1.0, w1, 1.0],
        )
    }

    /// Exact rational quadratic NURBS circular arc in `frame`'s XY plane (Piegl & Tiller A7.1).
    pub fn arc(
        frame: crate::frame::Axis3,
        radius: f64,
        start_angle: f64,
        sweep_angle: f64,
    ) -> Result<Self, GeomError> {
        use std::f64::consts::{FRAC_PI_2, TAU};

        if !(radius > 0.0 && radius.is_finite()) {
            return Err(GeomError::InvalidParameter("arc radius must be positive"));
        }
        if !(sweep_angle.is_finite()
            && sweep_angle.abs() > 1e-12
            && sweep_angle.abs() <= TAU + 1e-12)
        {
            return Err(GeomError::InvalidParameter(
                "arc sweep_angle must lie in (0, 2π]",
            ));
        }

        let narcs = ((sweep_angle.abs() / FRAC_PI_2).ceil() as usize).clamp(1, 4);
        let dtheta = sweep_angle / (narcs as f64);
        let w1 = (0.5 * dtheta).cos();

        let mut pts = Vec::with_capacity(2 * narcs + 1);
        let mut wts = Vec::with_capacity(2 * narcs + 1);
        let pt_at = |ang: f64, rad: f64| {
            let (s, c) = ang.sin_cos();
            frame.to_world_point(DVec3::new(rad * c, rad * s, 0.0))
        };

        pts.push(pt_at(start_angle, radius));
        wts.push(1.0);
        for i in 0..narcs {
            let a0 = start_angle + (i as f64) * dtheta;
            let am = a0 + 0.5 * dtheta;
            let a2 = a0 + dtheta;
            pts.push(pt_at(am, radius / w1));
            wts.push(w1);
            pts.push(pt_at(a2, radius));
            wts.push(1.0);
        }

        let mut knots = Vec::with_capacity(2 * narcs + 4);
        knots.extend_from_slice(&[0.0, 0.0, 0.0]);
        for i in 1..narcs {
            let u = (i as f64) / (narcs as f64);
            knots.push(u);
            knots.push(u);
        }
        knots.extend_from_slice(&[1.0, 1.0, 1.0]);

        Self::new(2, knots, &pts, &wts)
    }

    /// Exact 4-span rational quadratic NURBS full circle in `frame`'s XY plane.
    pub fn circle(frame: crate::frame::Axis3, radius: f64) -> Result<Self, GeomError> {
        Self::arc(frame, radius, 0.0, std::f64::consts::TAU)
    }
}

const CIRCLE_WEIGHT: f64 = std::f64::consts::FRAC_1_SQRT_2;

/// Exact 4-span rational quadratic unit circle `(x, y, weight)` control points in XY.
pub(crate) const UNIT_CIRCLE_9: [(f64, f64, f64); 9] = [
    (1.0, 0.0, 1.0),
    (1.0, 1.0, CIRCLE_WEIGHT),
    (0.0, 1.0, 1.0),
    (-1.0, 1.0, CIRCLE_WEIGHT),
    (-1.0, 0.0, 1.0),
    (-1.0, -1.0, CIRCLE_WEIGHT),
    (0.0, -1.0, 1.0),
    (1.0, -1.0, CIRCLE_WEIGHT),
    (1.0, 0.0, 1.0),
];

/// Exact clamped knot vector for the 4-span rational quadratic full circle.
pub(crate) const UNIT_CIRCLE_KNOTS: [f64; 12] = [
    0.0, 0.0, 0.0, 0.25, 0.25, 0.5, 0.5, 0.75, 0.75, 1.0, 1.0, 1.0,
];

/// Specification for a 3D cylindrical or conical helix (springs, bolts, threads, augers).
#[derive(Debug, Clone, Copy)]
pub struct HelixSpec {
    /// Local coordinate frame (`origin` = helix start center, `z_axis` = helix axis, `x_axis` = θ=0).
    pub axis: Axis3,
    /// Radius at the start (`t = 0`).
    pub radius_start: f64,
    /// Radius at the end (`t = 1`); equal to `radius_start` for a cylindrical helix.
    pub radius_end: f64,
    /// Axial advance per full revolution (`2π`).
    pub pitch: f64,
    /// Total number of turns (may be fractional, e.g., `3.5`).
    pub turns: f64,
    /// `true` for standard right-handed helix; `false` for left-handed.
    pub right_handed: bool,
}

impl NurbsCurve {
    /// The same curve with its first and last control points on its ends.
    pub fn clamped(&self) -> Result<Self, GeomError> {
        Ok(self.clamped_start()?.reverse().clamped_start()?.reverse())
    }

    fn clamped_start(&self) -> Result<Self, GeomError> {
        let (p, u) = (self.degree(), self.domain().0);
        let at_start = |k: f64| (k - u).abs() <= 1e-13;
        if self.knots()[..=p].iter().all(|&k| at_start(k)) {
            return Ok(self.clone());
        }
        let mut cur = self.clone();
        while cur.knots().iter().filter(|&&k| at_start(k)).count() < p {
            cur = cur.insert_knot(u)?;
        }
        let first = cur
            .knots()
            .iter()
            .position(|&k| at_start(k))
            .unwrap_or(0)
            .max(1);
        let mut knots = vec![u];
        knots.extend_from_slice(&cur.knots()[first..]);
        Self::from_hom(p, knots, &cur.control_points_hom()[first - 1..])
    }

    pub(super) fn from_hom(
        degree: usize,
        knots: Vec<f64>,
        hom: &[DVec4],
    ) -> Result<Self, GeomError> {
        let pts: Vec<DVec3> = hom.iter().map(|h| h.truncate() / h.w).collect();
        let weights: Vec<f64> = hom.iter().map(|h| h.w).collect();
        Self::new(degree, knots, &pts, &weights)
    }

    /// Straight lines from point to point.
    pub fn polyline(points: &[DVec3]) -> Result<Self, GeomError> {
        let n = points.len();
        if n < 2 {
            return Err(GeomError::InvalidParameter(
                "a polyline needs at least 2 points",
            ));
        }
        let mut knots = vec![0.0];
        knots.extend((0..n).map(|i| i as f64 / (n - 1) as f64));
        knots.push(1.0);
        Self::new(1, knots, points, &vec![1.0; n])
    }

    /// Smooth closed curve of degree 3 through the points, with the same curvature at the seam.
    pub fn closed_through(points: &[DVec3]) -> Result<Self, GeomError> {
        let n = points.len();
        if n < 3 {
            return Err(GeomError::InvalidParameter(
                "a closed curve needs at least 3 points",
            ));
        }
        let mut at = vec![0.0];
        for i in 0..n {
            at.push(at[i] + (points[(i + 1) % n] - points[i]).length().sqrt());
        }
        let total = at[n];
        if (0..n).any(|i| at[i + 1] - at[i] <= 1e-9 * total) {
            return Err(GeomError::InvalidParameter(
                "two points in a row are the same",
            ));
        }
        // The knots go round and round.
        let t = |i: isize| {
            let n = n as isize;
            at[i.rem_euclid(n) as usize] / total + i.div_euclid(n) as f64
        };
        let (mut a, mut b) = (vec![0.0; n * n], Vec::with_capacity(3 * n));
        for (k, p) in points.iter().enumerate() {
            let i = k as isize;
            let before =
                (t(i + 1) - t(i)).powi(2) / ((t(i + 1) - t(i - 1)) * (t(i + 1) - t(i - 2)));
            let after = (t(i) - t(i - 1)).powi(2) / ((t(i + 1) - t(i - 1)) * (t(i + 2) - t(i - 1)));
            a[k * n + (k + n - 1) % n] += before;
            a[k * n + k] += 1.0 - before - after;
            a[k * n + (k + 1) % n] += after;
            b.extend([p.x, p.y, p.z]);
        }
        let x = solve_interpolation(n, 3, &a, &b)?;
        let control: Vec<DVec3> = (0..n + 3)
            .map(|k| (k + n - 1) % n)
            .map(|k| DVec3::new(x[3 * k], x[3 * k + 1], x[3 * k + 2]))
            .collect();
        let knots = (-3..n as isize + 4).map(t).collect();
        Self::new(3, knots, &control, &vec![1.0; n + 3])?.clamped()
    }

    /// Smooth curve with these control points, as smooth at the seam as elsewhere if it is closed.
    pub fn controlled_by(points: &[DVec3], degree: usize, closed: bool) -> Result<Self, GeomError> {
        let n = points.len();
        if n < 2 + usize::from(closed) {
            return Err(GeomError::InvalidParameter(
                "a curve needs more control points",
            ));
        }
        let p = degree.clamp(1, n - 1);
        if closed {
            let control: Vec<DVec3> = (0..n + p).map(|k| points[k % n]).collect();
            let knots = (0..n + 2 * p + 1)
                .map(|k| (k as f64 - p as f64) / n as f64)
                .collect();
            return Self::new(p, knots, &control, &vec![1.0; n + p])?.clamped();
        }
        let mut knots = vec![0.0; p];
        knots.extend((0..=n - p).map(|k| k as f64 / (n - p) as f64));
        knots.extend(vec![1.0; p]);
        Self::new(p, knots, points, &vec![1.0; n])
    }

    /// Regular polygon in the XY plane of `frame`, with its first corner on the X axis.
    pub fn polygon(frame: Axis3, corner_radius: f64, sides: usize) -> Result<Self, GeomError> {
        if sides < 3 || !(corner_radius > 0.0 && corner_radius.is_finite()) {
            return Err(GeomError::InvalidParameter(
                "a polygon needs 3 sides and a positive radius",
            ));
        }
        let corner = |k: usize| {
            let (s, c) = (TAU * (k % sides) as f64 / sides as f64).sin_cos();
            frame.to_world_point(DVec3::new(corner_radius * c, corner_radius * s, 0.0))
        };
        Self::polyline(&(0..=sides).map(corner).collect::<Vec<_>>())
    }

    /// Exact ellipse in the XY plane of `frame`.
    pub fn ellipse(frame: Axis3, radius_x: f64, radius_y: f64) -> Result<Self, GeomError> {
        if !(radius_x > 0.0 && radius_y > 0.0) {
            return Err(GeomError::InvalidParameter(
                "an ellipse needs positive radii",
            ));
        }
        // An ellipse is a stretched circle, and stretching the control points stretches the curve.
        let unit = Self::circle(Axis3::world(DVec3::ZERO), 1.0)?;
        let hom: Vec<DVec4> = unit
            .control_points_hom()
            .iter()
            .map(|h| {
                let p = frame.to_world_point(DVec3::new(
                    radius_x * h.x / h.w,
                    radius_y * h.y / h.w,
                    0.0,
                ));
                homogeneous(p, h.w)
            })
            .collect();
        Self::from_hom(unit.degree(), unit.knots().to_vec(), &hom)
    }

    /// Rectangle around the origin of `frame`. Its corners are exact arcs if `corner` is not 0.
    pub fn rectangle(
        frame: Axis3,
        width: f64,
        height: f64,
        corner: f64,
    ) -> Result<Self, GeomError> {
        let (w, h) = (0.5 * width, 0.5 * height);
        if !(w > 0.0 && h > 0.0 && corner >= 0.0) {
            return Err(GeomError::InvalidParameter(
                "a rectangle needs a positive size",
            ));
        }
        let at = |p: DVec2| frame.to_world_point(DVec3::new(p.x, p.y, 0.0));
        let signs = [(-1.0, -1.0), (1.0, -1.0), (1.0, 1.0), (-1.0, 1.0)];
        let r = corner.min(w).min(h);
        if r < 1e-9 {
            let corners: Vec<_> = (0..5)
                .map(|i| at(DVec2::new(w * signs[i % 4].0, h * signs[i % 4].1)))
                .collect();
            return Self::polyline(&corners);
        }
        let mut parts = Vec::new();
        for i in 0..4 {
            let middle = |i: usize| DVec2::new((w - r) * signs[i % 4].0, (h - r) * signs[i % 4].1);
            let (here, next) = (middle(i), middle(i + 1));
            let out = [
                DVec2::new(0.0, -r),
                DVec2::new(r, 0.0),
                DVec2::new(0.0, r),
                DVec2::new(-r, 0.0),
            ][i];
            // With the radius at half the side, no straight part is left.
            if (next - here).length() > 1e-9 {
                parts.push(Self::line(at(here + out), at(next + out))?);
            }
            let round = Axis3 {
                origin: at(next),
                ..frame
            };
            parts.push(Self::arc(
                round,
                r,
                TAU * (i as f64 - 1.0) / 4.0,
                TAU / 4.0,
            )?);
        }
        join_exact(&parts)
    }

    /// Helix with the exact place, direction and curvature every 30°. In between it is off by less
    /// than a millionth of the radius. No NURBS curve is an exact helix.
    pub fn helix(spec: HelixSpec) -> Result<Self, GeomError> {
        if !(spec.radius_start > 0.0
            && spec.radius_end > 0.0
            && spec.turns > 0.0
            && spec.turns.is_finite())
        {
            return Err(GeomError::InvalidParameter(
                "helix requires positive radii and positive turns",
            ));
        }
        let n = ((spec.turns * 12.0 - 1e-9).ceil() as usize).max(1);
        let step = 1.0 / n as f64;
        let turn = if spec.right_handed { TAU } else { -TAU } * spec.turns;
        // Place, speed and acceleration, each times the step to the power of the order.
        let at = |k: usize| {
            let t = k as f64 * step;
            let (s, c) = (turn * t).sin_cos();
            let dr = spec.radius_end - spec.radius_start;
            let r = spec.radius_start + dr * t;
            let axes = |x: f64, y: f64, z: f64| {
                spec.axis.x_axis * x + spec.axis.y_axis * y + spec.axis.z_axis * z
            };
            let rise = spec.pitch * spec.turns;
            (
                spec.axis.origin + axes(r * c, r * s, rise * t),
                axes(dr * c - r * turn * s, dr * s + r * turn * c, rise) * step,
                axes(
                    -2.0 * dr * turn * s - r * turn * turn * c,
                    2.0 * dr * turn * c - r * turn * turn * s,
                    0.0,
                ) * (step * step),
            )
        };
        // Spans of degree 5 that agree up to the second derivative, so with triple knots: two
        // control points in each span, and one where two of them meet.
        let (p, v, _) = at(0);
        let mut pts = vec![p, p + v / 5.0];
        let mut knots = vec![0.0; 6];
        for k in 0..n {
            let ((p0, v0, a0), (p1, v1, a1)) = (at(k), at(k + 1));
            pts.extend([p0 + v0 * 0.4 + a0 / 20.0, p1 - v1 * 0.4 + a1 / 20.0]);
            if k + 1 < n {
                pts.push(p1 - a1 / 20.0);
                knots.extend([(k + 1) as f64 * step; 3]);
            } else {
                pts.extend([p1 - v1 / 5.0, p1]);
            }
        }
        knots.extend([1.0; 6]);
        Self::new(5, knots, &pts, &vec![1.0; pts.len()])
    }
}

pub(super) fn homogeneous(p: DVec3, w: f64) -> DVec4 {
    DVec4::new(p.x * w, p.y * w, p.z * w, w)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn frame() -> Axis3 {
        let x = DVec3::new(1.0, 2.0, 2.0) / 3.0;
        let y = DVec3::new(2.0, 1.0, -2.0) / 3.0;
        Axis3 {
            origin: DVec3::new(3.0, -1.0, 2.0),
            x_axis: x,
            y_axis: y,
            z_axis: x.cross(y),
        }
    }

    /// Evaluates an exact point on a cylindrical or conical 3D helix at normalized parameter `t ∈ [0, 1]`.
    fn eval_helix_point(spec: HelixSpec, t: f64) -> DVec3 {
        let dir_sign = if spec.right_handed { 1.0 } else { -1.0 };
        let theta = dir_sign * std::f64::consts::TAU * spec.turns * t;
        let r = spec.radius_start + (spec.radius_end - spec.radius_start) * t;
        let z = spec.pitch * spec.turns * t;
        let (s, c) = theta.sin_cos();
        spec.axis.origin
            + spec.axis.x_axis * (r * c)
            + spec.axis.y_axis * (r * s)
            + spec.axis.z_axis * z
    }

    fn samples(c: &NurbsCurve, n: usize) -> Vec<DVec3> {
        let (a, b) = c.domain();
        (0..=n)
            .map(|i| c.evaluate(a + (b - a) * i as f64 / n as f64).point)
            .collect()
    }

    /// The point in the plane of the frame. Checks that it lies in it.
    fn flat(p: DVec3) -> DVec2 {
        let (f, d) = (frame(), p - frame().origin);
        assert!(d.dot(f.z_axis).abs() < 1e-12);
        DVec2::new(d.dot(f.x_axis), d.dot(f.y_axis))
    }

    #[test]
    fn an_ellipse_lies_on_its_equation() {
        let c = NurbsCurve::ellipse(frame(), 3.0, 1.25).unwrap();
        for p in samples(&c, 101).into_iter().map(flat) {
            assert!(((p.x / 3.0).powi(2) + (p.y / 1.25).powi(2) - 1.0).abs() < 1e-12);
        }
    }

    #[test]
    fn closed_splines_are_smooth_at_the_seam() {
        let points = [(0.0, 0.0), (3.0, 0.5), (4.0, 3.0), (1.0, 4.0), (-1.0, 2.0)]
            .map(|(x, y)| frame().to_world_point(DVec3::new(x, y, 0.2 * x * y)));
        let through = NurbsCurve::closed_through(&points).unwrap();
        for p in points {
            let near = samples(&through, 4000)
                .iter()
                .map(|q| (*q - p).length())
                .fold(f64::MAX, f64::min);
            assert!(near < 4e-3, "{near}");
        }
        assert!((through.evaluate(0.0).point - points[0]).length() < 1e-12);
        for (curve, exact) in [
            (through, true),
            (NurbsCurve::controlled_by(&points, 3, true).unwrap(), false),
        ] {
            let (a, b) = curve.domain();
            let (a, b) = (curve.evaluate(a), curve.evaluate(b));
            assert!((a.point - b.point).length() < 1e-12, "{exact}");
            assert!(
                (a.d1 - b.d1).length() < 1e-9 && (a.d2 - b.d2).length() < 1e-8,
                "{exact}"
            );
        }
        let open = NurbsCurve::controlled_by(&points, 3, false).unwrap();
        assert_eq!(open.control_points_hom().len(), 5);
        assert!((open.evaluate(1.0).point - points[4]).length() < 1e-12);
    }

    #[test]
    fn a_polygon_closes_with_equal_sides() {
        for sides in [3, 5, 12, 64] {
            let c = NurbsCurve::polygon(frame(), 2.0, sides).unwrap();
            let pts: Vec<_> = c
                .control_points_hom()
                .iter()
                .map(|h| flat(h.truncate()))
                .collect();
            assert_eq!((pts.len(), pts[0]), (sides + 1, pts[sides]));
            let side = 4.0 * (TAU / 2.0 / sides as f64).sin();
            assert!(
                pts.windows(2)
                    .all(|w| ((w[1] - w[0]).length() - side).abs() < 1e-12)
            );
        }
        assert!(NurbsCurve::polygon(frame(), 2.0, 2).is_err());
    }

    #[test]
    fn a_rectangle_has_exact_round_corners() {
        // The last is a whole circle: no straight part is left.
        for (w, h, r) in [(4.0, 2.0, 0.5), (4.0, 2.0, 1.0), (2.0, 2.0, 5.0)] {
            let c = NurbsCurve::rectangle(frame(), w, h, r).unwrap();
            let (m, r) = (DVec2::new(0.5 * w, 0.5 * h), r.min(0.5 * h));
            for p in samples(&c, 400).into_iter().map(flat) {
                let q = DVec2::new(p.x.abs(), p.y.abs()) - (m - DVec2::new(r, r));
                let off =
                    DVec2::new(q.x.max(0.0), q.y.max(0.0)).length() + q.x.max(q.y).min(0.0) - r;
                assert!(off.abs() < 1e-12, "{off:e} at {p:?}");
            }
            let length = 2.0 * (w + h) - (8.0 - TAU) * r;
            assert!((c.arc_length(256) - length).abs() < 1e-9);
        }
    }

    #[test]
    fn a_helix_is_smooth_and_true() {
        for (r1, turns, right_handed) in [(1.5, 3.25, true), (0.4, 2.0, false), (1.5, 0.05, true)] {
            let spec = HelixSpec {
                axis: frame(),
                radius_start: 1.5,
                radius_end: r1,
                pitch: 0.8,
                turns,
                right_handed,
            };
            let c = NurbsCurve::helix(spec).unwrap();
            let pts = samples(&c, 997);
            for (i, p) in pts.iter().enumerate() {
                let off = (*p - eval_helix_point(spec, i as f64 / 997.0)).length();
                assert!(off < 1e-6, "{off:e}");
            }
            for k in 1..(turns * 12.0).ceil() as usize {
                let t = k as f64 / (turns * 12.0).ceil();
                let (a, b) = (c.evaluate(t - 1e-9), c.evaluate(t + 1e-9));
                assert!((a.d1 - b.d1).length() < 1e-4 && (a.d2 - b.d2).length() < 1e-3);
            }
        }
    }
}
