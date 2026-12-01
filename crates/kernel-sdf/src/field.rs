use kernel_math::DVec3;

/// Core Signed Distance Field (SDF) trait: `< 0` inside solid, `0` on surface, `> 0` outside.
pub trait SdfField: Send + Sync {
    fn eval(&self, p: DVec3) -> f64;

    /// Unit outward surface normal via central finite differences.
    fn normal(&self, p: DVec3) -> DVec3 {
        let e = 1e-4;
        let gx = self.eval(p + DVec3::new(e, 0.0, 0.0)) - self.eval(p - DVec3::new(e, 0.0, 0.0));
        let gy = self.eval(p + DVec3::new(0.0, e, 0.0)) - self.eval(p - DVec3::new(0.0, e, 0.0));
        let gz = self.eval(p + DVec3::new(0.0, 0.0, e)) - self.eval(p - DVec3::new(0.0, 0.0, e));
        DVec3::new(gx, gy, gz).normalize()
    }
}

/// Exact SDF Sphere.
#[derive(Debug, Clone, Copy)]
pub struct SdfSphere {
    pub center: DVec3,
    pub radius: f64,
}

impl SdfField for SdfSphere {
    #[inline]
    fn eval(&self, p: DVec3) -> f64 {
        (p - self.center).length() - self.radius
    }
}

/// Exact SDF Rounded Box centered at `center` with half-extents `half_extents` and corner radius `rounding`.
#[derive(Debug, Clone, Copy)]
pub struct SdfBox {
    pub center: DVec3,
    pub half_extents: DVec3,
    pub rounding: f64,
}

impl SdfField for SdfBox {
    #[inline]
    fn eval(&self, p: DVec3) -> f64 {
        let q = DVec3::new(
            (p.x - self.center.x).abs() - self.half_extents.x,
            (p.y - self.center.y).abs() - self.half_extents.y,
            (p.z - self.center.z).abs() - self.half_extents.z,
        );
        let outside = DVec3::new(q.x.max(0.0), q.y.max(0.0), q.z.max(0.0)).length();
        let inside = q.x.max(q.y).max(q.z).min(0.0);
        outside + inside - self.rounding
    }
}

/// Exact SDF finite Z-aligned Cylinder.
#[derive(Debug, Clone, Copy)]
pub struct SdfCylinder {
    pub center: DVec3,
    pub radius: f64,
    pub half_height: f64,
}

impl SdfField for SdfCylinder {
    #[inline]
    fn eval(&self, p: DVec3) -> f64 {
        let lp = p - self.center;
        let dr = (lp.x * lp.x + lp.y * lp.y).sqrt() - self.radius;
        let dz = lp.z.abs() - self.half_height;
        let out = (dr.max(0.0).powi(2) + dz.max(0.0).powi(2)).sqrt();
        out + dr.max(dz).min(0.0)
    }
}

/// Polynomial smooth-min `smin(a, b, k)` for organic $C^1$ CSG blending.
#[inline]
pub fn smooth_min(a: f64, b: f64, k: f64) -> f64 {
    if k <= 1e-12 {
        return a.min(b);
    }
    let h = (k - (a - b).abs()).max(0.0) / k;
    a.min(b) - h * h * k * 0.25
}

/// Smooth union of two SDF fields.
#[derive(Debug, Clone)]
pub struct SmoothUnion<A, B> {
    pub a: A,
    pub b: B,
    pub k: f64,
}

impl<A: SdfField, B: SdfField> SdfField for SmoothUnion<A, B> {
    #[inline]
    fn eval(&self, p: DVec3) -> f64 {
        smooth_min(self.a.eval(p), self.b.eval(p), self.k)
    }
}

/// Smooth subtraction `A \ B`.
#[derive(Debug, Clone)]
pub struct SmoothSubtract<A, B> {
    pub a: A,
    pub b: B,
    pub k: f64,
}

impl<A: SdfField, B: SdfField> SdfField for SmoothSubtract<A, B> {
    #[inline]
    fn eval(&self, p: DVec3) -> f64 {
        -smooth_min(-self.a.eval(p), self.b.eval(p), self.k)
    }
}

/// Smooth intersection `A ∩ B`.
#[derive(Debug, Clone)]
pub struct SmoothIntersect<A, B> {
    pub a: A,
    pub b: B,
    pub k: f64,
}

impl<A: SdfField, B: SdfField> SdfField for SmoothIntersect<A, B> {
    #[inline]
    fn eval(&self, p: DVec3) -> f64 {
        -smooth_min(-self.a.eval(p), -self.b.eval(p), self.k)
    }
}

/// Triply Periodic Minimal Surface (TPMS) **Gyroid Lattice** shell field:
/// `|sin(ωx)cos(ωy) + sin(ωy)cos(ωz) + sin(ωz)cos(ωx)| - thickness`.
#[derive(Debug, Clone, Copy)]
pub struct GyroidLattice {
    pub frequency: f64,
    pub wall_thickness: f64,
}

impl SdfField for GyroidLattice {
    #[inline]
    fn eval(&self, p: DVec3) -> f64 {
        let w = self.frequency;
        let x = p.x * w;
        let y = p.y * w;
        let z = p.z * w;
        let g = x.sin() * y.cos() + y.sin() * z.cos() + z.sin() * x.cos();
        (g.abs() - self.wall_thickness) / w
    }
}
