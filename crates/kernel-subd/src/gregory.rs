use std::f64::consts::{PI, TAU};

use kernel_geom::{BezierSurface, ParametricSurface, SurfaceEval};
use kernel_math::{DVec3, IntervalBox3};

use crate::convert::{HalfEdgeTopology, SubdError};
use crate::mesh::SubdControlNet;

/// Exact Loop & Schaefer (2008/2009) 20-control-point rational bicubic **Gregory Patch**
/// over `[0, 1] x [0, 1]`.
///
/// Decouples the four interior Bézier twist points into 8 directional control points
/// (`f_plus[0..4]`, `f_minus[0..4]`), eliminating the bicubic twist incompatibility
/// at extraordinary vertices (valence `n != 4`) and achieving **exact `G1` tangent-plane
/// continuity** (`0°` normal jump to machine precision) across every edge of an arbitrary
/// Catmull–Clark SubD control net, while reducing identically to an exact `C2` polynomial
/// bi-cubic B-spline patch on regular faces.
#[derive(Debug, Clone, PartialEq)]
pub struct GregoryPatch {
    /// 4 corner points in CCW order:
    /// `p[0]=(0,0)`, `p[1]=(3,0)`, `p[2]=(3,3)`, `p[3]=(0,3)`.
    pub p: [DVec3; 4],
    /// 4 outgoing CCW edge points leaving each corner:
    /// `e_plus[0]=(1,0)`, `e_plus[1]=(3,1)`, `e_plus[2]=(2,3)`, `e_plus[3]=(0,2)`.
    pub e_plus: [DVec3; 4],
    /// 4 incoming/CW edge points leaving each corner:
    /// `e_minus[0]=(0,1)`, `e_minus[1]=(2,0)`, `e_minus[2]=(3,2)`, `e_minus[3]=(1,3)`.
    pub e_minus: [DVec3; 4],
    /// 4 interior twist points paired with `e_plus[k]` (active along CCW edge `k`).
    pub f_plus: [DVec3; 4],
    /// 4 interior twist points paired with `e_minus[k]` (active along CW edge `k - 1`).
    pub f_minus: [DVec3; 4],
}

/// Evaluates cubic Bernstein basis and 1st/2nd/3rd derivatives at `t in [0, 1]`.
#[inline]
fn cubic_bernstein_derivs(t: f64) -> [[f64; 4]; 4] {
    let u = 1.0 - t;
    let b0 = [u * u * u, 3.0 * t * u * u, 3.0 * t * t * u, t * t * t];
    let b1 = [
        -3.0 * u * u,
        3.0 * u * (u - 2.0 * t),
        3.0 * t * (2.0 * u - t),
        3.0 * t * t,
    ];
    let b2 = [6.0 * u, -6.0 * (2.0 * u - t), 6.0 * (u - 2.0 * t), 6.0 * t];
    let b3 = [-6.0, 18.0, -18.0, 6.0];
    [b0, b1, b2, b3]
}

/// Evaluates rational Gregory interior point `q(u,v) = (alpha*A + beta*B) / (alpha + beta)`
/// and all partial derivatives up to 3rd order, where `d(alpha)/du = su`, `d(beta)/dv = sv`.
struct RationalTwistEval {
    q: DVec3,
    qu: DVec3,
    qv: DVec3,
    quu: DVec3,
    quv: DVec3,
    qvv: DVec3,
    quuu: DVec3,
    quuv: DVec3,
    quvv: DVec3,
    qvvv: DVec3,
}

#[inline]
fn eval_rational_twist(
    alpha: f64,
    beta: f64,
    su: f64,
    sv: f64,
    a: DVec3,
    b: DVec3,
) -> RationalTwistEval {
    let d = alpha + beta;
    if d < 1e-12 {
        // Right at the corner (alpha = beta = 0), the multiplying Bernstein weight
        // B_i^3(u) * B_j^3(v) has zero value and zero 1st derivatives, so the corner
        // position and 1st derivatives are completely independent of q.
        return RationalTwistEval {
            q: (a + b) * 0.5,
            qu: DVec3::ZERO,
            qv: DVec3::ZERO,
            quu: DVec3::ZERO,
            quv: DVec3::ZERO,
            qvv: DVec3::ZERO,
            quuu: DVec3::ZERO,
            quuv: DVec3::ZERO,
            quvv: DVec3::ZERO,
            qvvv: DVec3::ZERO,
        };
    }

    let inv_d = 1.0 / d;
    let inv_d2 = inv_d * inv_d;
    let inv_d3 = inv_d2 * inv_d;
    let inv_d4 = inv_d2 * inv_d2;
    let diff = a - b;

    RationalTwistEval {
        q: (alpha * a + beta * b) * inv_d,
        qu: (su * beta * inv_d2) * diff,
        qv: (-sv * alpha * inv_d2) * diff,
        quu: (-2.0 * beta * inv_d3) * diff,
        quv: (su * sv * (alpha - beta) * inv_d3) * diff,
        qvv: (2.0 * alpha * inv_d3) * diff,
        quuu: (6.0 * su * beta * inv_d4) * diff,
        quuv: (-2.0 * sv * (alpha - 2.0 * beta) * inv_d4) * diff,
        quvv: (2.0 * su * (beta - 2.0 * alpha) * inv_d4) * diff,
        qvvv: (-6.0 * sv * alpha * inv_d4) * diff,
    }
}

/// Accumulates `W(u,v) * Q(u,v)` and all partials up to 3rd order via Leibniz rule,
/// where `W(u,v) = bu[0] * bv[0]` has separable derivatives `bu[0..=3]`, `bv[0..=3]`.
#[inline]
fn accumulate_rational_term(
    out: &mut SurfaceEval,
    bu: [f64; 4],
    bv: [f64; 4],
    r: &RationalTwistEval,
) {
    let w = bu[0] * bv[0];
    let wu = bu[1] * bv[0];
    let wv = bu[0] * bv[1];
    let wuu = bu[2] * bv[0];
    let wuv = bu[1] * bv[1];
    let wvv = bu[0] * bv[2];
    let wuuu = bu[3] * bv[0];
    let wuuv = bu[2] * bv[1];
    let wuvv = bu[1] * bv[2];
    let wvvv = bu[0] * bv[3];

    out.point += w * r.q;
    out.du += wu * r.q + w * r.qu;
    out.dv += wv * r.q + w * r.qv;

    out.duu += wuu * r.q + 2.0 * wu * r.qu + w * r.quu;
    out.duv += wuv * r.q + wu * r.qv + wv * r.qu + w * r.quv;
    out.dvv += wvv * r.q + 2.0 * wv * r.qv + w * r.qvv;

    out.duuu += wuuu * r.q + 3.0 * wuu * r.qu + 3.0 * wu * r.quu + w * r.quuu;
    out.duuv += wuuv * r.q
        + wuu * r.qv
        + 2.0 * wuv * r.qu
        + 2.0 * wu * r.quv
        + wv * r.quu
        + w * r.quuv;
    out.duvv += wuvv * r.q
        + wvv * r.qu
        + 2.0 * wuv * r.qv
        + 2.0 * wv * r.quv
        + wu * r.qvv
        + w * r.quvv;
    out.dvvv += wvvv * r.q + 3.0 * wvv * r.qv + 3.0 * wv * r.qvv + w * r.qvvv;
}

impl GregoryPatch {
    /// Returns true if all 4 split interior twist pairs coincide (`f_plus[k] == f_minus[k]`),
    /// meaning the patch is an exact polynomial bicubic Bézier surface.
    pub fn is_polynomial(&self, tol: f64) -> bool {
        (0..4).all(|k| (self.f_plus[k] - self.f_minus[k]).length() <= tol)
    }

    /// Converts a regular (`f_plus == f_minus`) Gregory patch back into an exact Degree 3x3 `BezierSurface`.
    pub fn to_bezier_if_regular(&self, tol: f64) -> Option<BezierSurface> {
        if !self.is_polynomial(tol) {
            return None;
        }
        let mut grid = Vec::with_capacity(16);
        let q = [
            [self.p[0], self.e_minus[0], self.e_plus[3], self.p[3]],
            [
                self.e_plus[0],
                (self.f_plus[0] + self.f_minus[0]) * 0.5,
                (self.f_plus[3] + self.f_minus[3]) * 0.5,
                self.e_minus[3],
            ],
            [
                self.e_minus[1],
                (self.f_plus[1] + self.f_minus[1]) * 0.5,
                (self.f_plus[2] + self.f_minus[2]) * 0.5,
                self.e_plus[2],
            ],
            [self.p[1], self.e_plus[1], self.e_minus[2], self.p[2]],
        ];
        for row in &q {
            grid.extend_from_slice(row);
        }
        BezierSurface::new(3, 3, grid).ok()
    }
}

impl ParametricSurface for GregoryPatch {
    #[inline]
    fn domain_u(&self) -> (f64, f64) {
        (0.0, 1.0)
    }

    #[inline]
    fn domain_v(&self) -> (f64, f64) {
        (0.0, 1.0)
    }

    fn evaluate(&self, u: f64, v: f64) -> SurfaceEval {
        let u = u.clamp(0.0, 1.0);
        let v = v.clamp(0.0, 1.0);
        let bu = cubic_bernstein_derivs(u);
        let bv = cubic_bernstein_derivs(v);

        let mut out = SurfaceEval {
            point: DVec3::ZERO,
            du: DVec3::ZERO,
            dv: DVec3::ZERO,
            duu: DVec3::ZERO,
            duv: DVec3::ZERO,
            dvv: DVec3::ZERO,
            duuu: DVec3::ZERO,
            duuv: DVec3::ZERO,
            duvv: DVec3::ZERO,
            dvvv: DVec3::ZERO,
        };

        // 12 constant boundary control points (corners + edges)
        let boundary_pts: [(usize, usize, DVec3); 12] = [
            (0, 0, self.p[0]),
            (1, 0, self.e_plus[0]),
            (2, 0, self.e_minus[1]),
            (3, 0, self.p[1]),
            (3, 1, self.e_plus[1]),
            (3, 2, self.e_minus[2]),
            (3, 3, self.p[2]),
            (2, 3, self.e_plus[2]),
            (1, 3, self.e_minus[3]),
            (0, 3, self.p[3]),
            (0, 2, self.e_plus[3]),
            (0, 1, self.e_minus[0]),
        ];

        for (i, j, pt) in boundary_pts {
            out.point += (bu[0][i] * bv[0][j]) * pt;
            out.du += (bu[1][i] * bv[0][j]) * pt;
            out.dv += (bu[0][i] * bv[1][j]) * pt;
            out.duu += (bu[2][i] * bv[0][j]) * pt;
            out.duv += (bu[1][i] * bv[1][j]) * pt;
            out.dvv += (bu[0][i] * bv[2][j]) * pt;
            out.duuu += (bu[3][i] * bv[0][j]) * pt;
            out.duuv += (bu[2][i] * bv[1][j]) * pt;
            out.duvv += (bu[1][i] * bv[2][j]) * pt;
            out.dvvv += (bu[0][i] * bv[3][j]) * pt;
        }

        // 4 rational Gregory interior twist slots
        let bu_col = |i: usize| [bu[0][i], bu[1][i], bu[2][i], bu[3][i]];
        let bv_col = |j: usize| [bv[0][j], bv[1][j], bv[2][j], bv[3][j]];

        // Slot (1, 1): corner 0 -> (u * f_plus[0] + v * f_minus[0]) / (u + v)
        let r11 = eval_rational_twist(u, v, 1.0, 1.0, self.f_plus[0], self.f_minus[0]);
        accumulate_rational_term(&mut out, bu_col(1), bv_col(1), &r11);

        // Slot (2, 1): corner 1 -> ((1-u) * f_minus[1] + v * f_plus[1]) / ((1-u) + v)
        let r21 = eval_rational_twist(1.0 - u, v, -1.0, 1.0, self.f_minus[1], self.f_plus[1]);
        accumulate_rational_term(&mut out, bu_col(2), bv_col(1), &r21);

        // Slot (2, 2): corner 2 -> ((1-u) * f_plus[2] + (1-v) * f_minus[2]) / ((1-u) + (1-v))
        let r22 = eval_rational_twist(
            1.0 - u,
            1.0 - v,
            -1.0,
            -1.0,
            self.f_plus[2],
            self.f_minus[2],
        );
        accumulate_rational_term(&mut out, bu_col(2), bv_col(2), &r22);

        // Slot (1, 2): corner 3 -> (u * f_minus[3] + (1-v) * f_plus[3]) / (u + (1-v))
        let r12 = eval_rational_twist(u, 1.0 - v, 1.0, -1.0, self.f_minus[3], self.f_plus[3]);
        accumulate_rational_term(&mut out, bu_col(1), bv_col(2), &r12);

        out
    }

    fn bounding_box(&self) -> IntervalBox3 {
        let mut pts = Vec::with_capacity(20);
        pts.extend_from_slice(&self.p);
        pts.extend_from_slice(&self.e_plus);
        pts.extend_from_slice(&self.e_minus);
        pts.extend_from_slice(&self.f_plus);
        pts.extend_from_slice(&self.f_minus);
        IntervalBox3::from_points(&pts)
    }
}

/// Unified patch in an exact `G1` SubD-to-Surface conversion complex.
#[derive(Debug, Clone)]
pub enum SubdPatch {
    /// Exact `C2` polynomial bi-cubic B-spline patch (regular face, all 4 corners valence 4).
    RegularBezier(BezierSurface),
    /// Exact `G1` Loop & Schaefer rational bicubic Gregory patch (extraordinary face).
    ExtraordinaryGregory(Box<GregoryPatch>),
}

impl ParametricSurface for SubdPatch {
    fn domain_u(&self) -> (f64, f64) {
        (0.0, 1.0)
    }

    fn domain_v(&self) -> (f64, f64) {
        (0.0, 1.0)
    }

    fn evaluate(&self, u: f64, v: f64) -> SurfaceEval {
        match self {
            Self::RegularBezier(b) => b.evaluate(u, v),
            Self::ExtraordinaryGregory(g) => g.evaluate(u, v),
        }
    }

    fn bounding_box(&self) -> IntervalBox3 {
        match self {
            Self::RegularBezier(b) => b.bounding_box(),
            Self::ExtraordinaryGregory(g) => g.bounding_box(),
        }
    }
}

/// Complete watertight `G1`-continuous patch complex converted from a Catmull–Clark SubD control net.
#[derive(Debug, Clone)]
pub struct SubdGregoryComplex {
    pub patches: Vec<SubdPatch>,
    pub regular_patch_count: usize,
    pub gregory_patch_count: usize,
    pub subdivision_levels_applied: usize,
    /// The quad control net whose faces correspond 1-to-1 with `patches`.
    pub control_net: SubdControlNet,
}

impl HalfEdgeTopology {
    /// Exact Loop & Schaefer (2008/2009) outgoing cubic edge control point `e_{a -> b}`:
    /// `e_{a,i} = P^∞(a) + σ_n * (cos(2πi/n) * T_1 + sin(2πi/n) * T_2)`,
    /// where `σ_n = 2 / (3 n (w_e + 2 cos(π/n)))`.
    ///
    /// - At `n = 4`, equals the **exact** bi-cubic B-spline edge point bit-for-bit.
    /// - At all valences `n >= 3`, satisfies the exact characteristic-map corner identity:
    ///   `(e_{a,left} - p_a) + (e_{a,right} - p_a) = 2 cos(2π/n) * (e_{a->b} - p_a)`.
    fn gregory_edge_ctrl(&self, net: &SubdControlNet, a: usize, b: usize) -> Option<DVec3> {
        let ring = &self.ring_verts[a];
        let idx = ring.iter().position(|&v| v == b)?;
        let n = ring.len();
        let nf = n as f64;

        let p_lim = self.limit_point(net, a);
        let (t1, t2) = self.limit_tangent_basis(net, a);

        let cos_pi_n = (PI / nf).cos();
        let w_e = cos_pi_n + (4.0 + cos_pi_n * cos_pi_n).sqrt();
        let sigma = 2.0 / (3.0 * nf * (w_e + 2.0 * cos_pi_n));

        let angle = TAU * (idx as f64) / nf;
        let (sa, ca) = angle.sin_cos();
        Some(p_lim + sigma * (ca * t1 + sa * t2))
    }

    /// Extracts an exact Loop & Schaefer (2009) `GregoryPatch` for quad face `fi`.
    pub(crate) fn extract_gregory_patch(&self, net: &SubdControlNet, fi: usize) -> Option<GregoryPatch> {
        let f = &net.faces[fi];
        let v = [f[0], f[1], f[2], f[3]];

        let p = [
            self.limit_point(net, v[0]),
            self.limit_point(net, v[1]),
            self.limit_point(net, v[2]),
            self.limit_point(net, v[3]),
        ];

        let mut e_plus = [DVec3::ZERO; 4];
        let mut e_minus = [DVec3::ZERO; 4];
        for k in 0..4 {
            let next = v[(k + 1) % 4];
            let prev = v[(k + 3) % 4];
            e_plus[k] = self.gregory_edge_ctrl(net, v[k], next)?;
            e_minus[k] = self.gregory_edge_ctrl(net, v[k], prev)?;
        }

        let mut f_plus = [DVec3::ZERO; 4];
        let mut f_minus = [DVec3::ZERO; 4];

        // Compute the paired Gregory interior twist points along each CCW edge k: (a -> b)
        for k in 0..4 {
            let k_next = (k + 1) % 4;
            let a = v[k];
            let b = v[k_next];

            let &(fi_right, k_right) = self.he_map.get(&(b, a))?;
            let f_right = &net.faces[fi_right];

            let v_left_a = net.vertices[v[(k + 3) % 4]];
            let v_left_b = net.vertices[v[(k + 2) % 4]];
            let v_right_a = net.vertices[f_right[(k_right + 2) % 4]];
            let v_right_b = net.vertices[f_right[(k_right + 3) % 4]];

            let c_a = (TAU / (self.valence(a) as f64)).cos();
            let c_b = (TAU / (self.valence(b) as f64)).cos();

            let p_a = p[k];
            let p_b = p[k_next];
            let e_ab = e_plus[k];
            let e_ba = e_minus[k_next];

            let d0 = e_ab - p_a;
            let d1 = e_ba - e_ab;
            let d2 = p_b - e_ba;

            // Antisymmetric Loop & Schaefer ribbon vectors pointing into left face `fi`
            let r_ab = (2.0 * (v_left_a - v_right_a) + (v_left_b - v_right_b)) / 18.0;
            let r_ba = (2.0 * (v_left_b - v_right_b) + (v_left_a - v_right_a)) / 18.0;

            // Exact G1 symmetric half-offsets ensuring V_L(t) + V_R(t) = ((1-t)*2*c_a - t*2*c_b) * T(t)
            let half_rhs_ab = (-c_b * d0 + 2.0 * c_a * d1) / 3.0;
            let half_rhs_ba = (-2.0 * c_b * d1 + c_a * d2) / 3.0;

            f_plus[k] = e_ab + half_rhs_ab + r_ab;
            f_minus[k_next] = e_ba + half_rhs_ba + r_ba;
        }

        Some(GregoryPatch {
            p,
            e_plus,
            e_minus,
            f_plus,
            f_minus,
        })
    }
}

/// Converts any closed manifold `SubdControlNet` into a strictly `G1`-continuous patch complex
/// (Loop & Schaefer 2008/2009):
/// - Regular faces (all 4 corners valence 4) -> exact `C2` polynomial `BezierSurface`.
/// - Extraordinary faces (one or more corners valence != 4) -> exact `G1` rational `GregoryPatch`.
///
/// Works even when extraordinary vertices are adjacent (zero isolation steps required on quad meshes).
pub fn subd_to_gregory_patches(
    net: &SubdControlNet,
    extra_subdivisions: usize,
) -> Result<SubdGregoryComplex, SubdError> {
    if net.faces.is_empty() || net.vertices.is_empty() {
        return Err(SubdError::EmptyMesh);
    }

    let mut cur = net.clone();
    let mut levels = 0;
    if !cur.is_quad_only() {
        cur = cur.subdivide();
        levels += 1;
    }

    for _ in 0..extra_subdivisions {
        cur = cur.subdivide();
        levels += 1;
    }

    let topo = HalfEdgeTopology::build(&cur)?;
    let mut patches = Vec::with_capacity(cur.faces.len());
    let mut regular_count = 0;
    let mut gregory_count = 0;

    for (fi, f) in cur.faces.iter().enumerate() {
        let is_regular = f.iter().all(|&v| topo.valence(v) == 4);
        if is_regular {
            let patch = topo
                .extract_regular_bezier(&cur, fi)
                .ok_or(SubdError::NonManifoldOrOpenMesh("failed regular extraction"))?;
            patches.push(SubdPatch::RegularBezier(patch));
            regular_count += 1;
        } else {
            let patch = topo
                .extract_gregory_patch(&cur, fi)
                .ok_or(SubdError::NonManifoldOrOpenMesh("failed Gregory extraction"))?;
            patches.push(SubdPatch::ExtraordinaryGregory(Box::new(patch)));
            gregory_count += 1;
        }
    }

    Ok(SubdGregoryComplex {
        patches,
        regular_patch_count: regular_count,
        gregory_patch_count: gregory_count,
        subdivision_levels_applied: levels,
        control_net: cur,
    })
}

/// Evaluates local `(u, v)` coordinates along CCW edge `edge_idx in 0..4` at parameter `t in [0, 1]`.
#[inline]
pub(crate) fn edge_uv(edge_idx: usize, t: f64) -> (f64, f64) {
    match edge_idx {
        0 => (t, 0.0),
        1 => (1.0, t),
        2 => (1.0 - t, 1.0),
        3 => (0.0, 1.0 - t),
        _ => unreachable!(),
    }
}

/// Measures the maximum positional gap (`G0`) and maximum normal angle discontinuity (`G1`, in degrees)
/// across every shared interior edge of a `SubdGregoryComplex`.
pub fn measure_gregory_complex_continuity(
    complex: &SubdGregoryComplex,
    samples_per_edge: usize,
) -> Result<(f64, f64), SubdError> {
    let topo = HalfEdgeTopology::build(&complex.control_net)?;
    let samples = samples_per_edge.max(4);
    let mut max_pos_gap = 0.0f64;
    let mut max_normal_deg = 0.0f64;

    for (fi, f) in complex.control_net.faces.iter().enumerate() {
        for k in 0..4 {
            let a = f[k];
            let b = f[(k + 1) % 4];
            if a > b {
                continue; // evaluate each undirected edge once
            }
            let &(fi_twin, k_twin) = topo
                .he_map
                .get(&(b, a))
                .ok_or(SubdError::NonManifoldOrOpenMesh("missing twin edge"))?;

            for s in 0..=samples {
                let t = (s as f64) / (samples as f64);
                let (u1, v1) = edge_uv(k, t);
                let (u2, v2) = edge_uv(k_twin, 1.0 - t);

                let e1 = complex.patches[fi].evaluate(u1, v1);
                let e2 = complex.patches[fi_twin].evaluate(u2, v2);

                max_pos_gap = max_pos_gap.max((e1.point - e2.point).length());
                if let (Some(n1), Some(n2)) = (e1.normal(), e2.normal()) {
                    let angle_deg = n1.cross(n2).length().atan2(n1.dot(n2)).to_degrees();
                    max_normal_deg = max_normal_deg.max(angle_deg);
                }
            }
        }
    }

    Ok((max_pos_gap, max_normal_deg))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn gregory_cube_raw_ev_to_ev_seams_are_exact_g1() {
        // Even on the raw 6-face cube (every edge connects two valence-3 EVs!),
        // Loop & Schaefer Gregory patches achieve exact G0 and G1 continuity across all 12 edges!
        let cube = SubdControlNet::cube(2.0);
        let complex = subd_to_gregory_patches(&cube, 0).unwrap();
        assert_eq!(complex.patches.len(), 6);
        assert_eq!(complex.gregory_patch_count, 6);

        let (max_pos_gap, max_normal_deg) =
            measure_gregory_complex_continuity(&complex, 16).unwrap();
        assert!(
            max_pos_gap < 1e-13,
            "Raw cube Gregory G0 gap too high: {max_pos_gap}"
        );
        assert!(
            max_normal_deg < 1e-10,
            "Raw cube EV-to-EV Gregory G1 angle too high: {max_normal_deg}°"
        );
    }

    #[test]
    fn gregory_cube_level2_mixed_regular_and_ev_is_exact_g1() {
        // 96 faces: 72 exact C2 regular Bezier patches + 24 exact G1 Gregory EV patches
        let cube = SubdControlNet::cube(2.0);
        let complex = subd_to_gregory_patches(&cube, 2).unwrap();
        assert_eq!(complex.regular_patch_count, 72);
        assert_eq!(complex.gregory_patch_count, 24);

        let (max_pos_gap, max_normal_deg) =
            measure_gregory_complex_continuity(&complex, 16).unwrap();
        assert!(
            max_pos_gap < 1e-13,
            "Mixed regular+Gregory G0 gap too high: {max_pos_gap}"
        );
        assert!(
            max_normal_deg < 1e-10,
            "Mixed regular+Gregory G1 angle too high: {max_normal_deg}°"
        );
    }

    #[test]
    fn gregory_reduces_identically_to_bicubic_bspline_on_regular_torus() {
        let torus = SubdControlNet::torus_cage(4.0, 1.2, 8, 6);
        let topo = HalfEdgeTopology::build(&torus).unwrap();
        for fi in 0..torus.faces.len() {
            let greg = topo.extract_gregory_patch(&torus, fi).unwrap();
            assert!(
                greg.is_polynomial(1e-12),
                "Regular face {fi} should have zero Gregory twist split"
            );
            let reg = topo.extract_regular_bezier(&torus, fi).unwrap();
            for &u in &[0.0, 0.25, 0.5, 0.75, 1.0] {
                for &v in &[0.0, 0.25, 0.5, 0.75, 1.0] {
                    let eg = greg.evaluate(u, v);
                    let eb = reg.evaluate(u, v);
                    assert!((eg.point - eb.point).length() < 1e-12);
                    assert!((eg.du - eb.du).length() < 1e-11);
                    assert!((eg.dv - eb.dv).length() < 1e-11);
                }
            }
        }
    }

    #[test]
    fn gregory_derivatives_match_finite_differences() {
        let cube = SubdControlNet::cube(2.0);
        let complex = subd_to_gregory_patches(&cube, 1).unwrap();
        let patch = &complex.patches[0];
        let (u, v) = (0.37, 0.61);
        let e = patch.evaluate(u, v);
        let h = 1e-6;
        let eu_p = patch.evaluate(u + h, v);
        let eu_m = patch.evaluate(u - h, v);
        let ev_p = patch.evaluate(u, v + h);
        let ev_m = patch.evaluate(u, v - h);

        let du_fd = (eu_p.point - eu_m.point) / (2.0 * h);
        let dv_fd = (ev_p.point - ev_m.point) / (2.0 * h);
        let duu_fd = (eu_p.du - eu_m.du) / (2.0 * h);
        let duv_fd = (ev_p.du - ev_m.du) / (2.0 * h);
        let dvv_fd = (ev_p.dv - ev_m.dv) / (2.0 * h);
        let duuu_fd = (eu_p.duu - eu_m.duu) / (2.0 * h);
        let duuv_fd = (ev_p.duu - ev_m.duu) / (2.0 * h);
        let duvv_fd = (eu_p.dvv - eu_m.dvv) / (2.0 * h);
        let dvvv_fd = (ev_p.dvv - ev_m.dvv) / (2.0 * h);

        assert!((e.du - du_fd).length() < 1e-7);
        assert!((e.dv - dv_fd).length() < 1e-7);
        assert!((e.duu - duu_fd).length() < 1e-6);
        assert!((e.duv - duv_fd).length() < 1e-6);
        assert!((e.dvv - dvv_fd).length() < 1e-6);
        assert!((e.duuu - duuu_fd).length() < 1e-5);
        assert!((e.duuv - duuv_fd).length() < 1e-5);
        assert!((e.duvv - duvv_fd).length() < 1e-5);
        assert!((e.dvvv - dvvv_fd).length() < 1e-5);
    }
}
