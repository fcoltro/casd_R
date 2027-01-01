//! Small helpers that all crates share: homogeneous points, even knots and samples, and angles.

use kernel_math::{DVec3, DVec4};

#[inline]
pub fn h_from(p: DVec3, w: f64) -> DVec4 {
    DVec4::new(p.x * w, p.y * w, p.z * w, w)
}

#[inline]
pub fn h_proj(h: DVec4) -> DVec3 {
    h.truncate() / h.w
}

pub fn linspace(a: f64, b: f64, n: usize) -> Vec<f64> {
    let n = n.max(2);
    let mut out: Vec<f64> = (0..n)
        .map(|k| a + (b - a) * (k as f64) / ((n - 1) as f64))
        .collect();
    out[n - 1] = b;
    out
}

pub fn uniform_knots(deg: usize, spans: usize, a: f64, b: f64) -> Vec<f64> {
    let mut k = vec![a; deg + 1];
    for i in 1..spans {
        k.push(a + (b - a) * (i as f64) / (spans as f64));
    }
    k.extend(std::iter::repeat_n(b, deg + 1));
    k
}

pub fn bezier_knots(deg: usize) -> Vec<f64> {
    uniform_knots(deg, 1, 0.0, 1.0)
}

/// Number of non-degenerate knot spans inside the domain.
pub fn span_count(knots: &[f64], deg: usize, n: usize) -> usize {
    knots[deg..=n]
        .windows(2)
        .filter(|w| w[1] > w[0])
        .count()
        .max(1)
}

/// Generates `per_span` samples in every non-degenerate knot span plus the right domain endpoint.
pub fn span_samples(knots: &[f64], deg: usize, n: usize, per_span: usize) -> Vec<f64> {
    let per = per_span.max(2);
    let spans: Vec<(f64, f64)> = knots[deg..=n]
        .windows(2)
        .filter(|w| w[1] > w[0])
        .map(|w| (w[0], w[1]))
        .collect();
    if spans.is_empty() {
        return linspace(knots[deg], knots[n], per + 1);
    }
    let mut out = Vec::with_capacity(spans.len() * per + 1);
    for &(a, b) in &spans {
        for k in 0..per {
            out.push(a + (b - a) * (k as f64) / (per as f64));
        }
    }
    out.push(knots[n]);
    out
}

#[inline]
pub fn angle_deg(a: DVec3, b: DVec3) -> f64 {
    a.cross(b).length().atan2(a.dot(b)).to_degrees()
}

#[inline]
pub fn unoriented_angle_deg(a: DVec3, b: DVec3) -> f64 {
    a.cross(b).length().atan2(a.dot(b).abs()).to_degrees()
}

#[inline]
pub fn is_finite_vec3(v: DVec3) -> bool {
    v.x.is_finite() && v.y.is_finite() && v.z.is_finite()
}
