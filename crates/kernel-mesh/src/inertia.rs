use kernel_brep::{BRep, SolidId};
use kernel_math::DVec3;

/// Exact rigid-body physical mass properties and 3x3 inertia tensor computed via Mirtich/Eberly
/// polyhedral divergence-theorem integration + cyclic Jacobi principal-axes eigensolver.
#[derive(Debug, Clone, Copy)]
pub struct MassProperties {
    pub density: f64,
    pub volume: f64,
    pub mass: f64,
    pub surface_area: f64,
    pub centroid: DVec3,
    /// Symmetric 3x3 inertia tensor expressed at `centroid` (row-major `[[Ixx, Ixy, Ixz], ...]`).
    pub inertia_tensor: [[f64; 3]; 3],
    /// Principal moments of inertia sorted ascending `[I_1 <= I_2 <= I_3]`.
    pub principal_moments: [f64; 3],
    /// Right-handed orthonormal principal axes `[axis_1, axis_2, axis_3]` matching `principal_moments`.
    pub principal_axes: [DVec3; 3],
}

/// Computes exact divergence-theorem mass properties (`volume`, `mass`, `surface_area`, `centroid`,
/// 3x3 `inertia_tensor` at centroid, and Jacobi principal moments & axes) for any closed oriented mesh.
pub fn compute_mass_properties(
    positions: &[DVec3],
    triangles: &[[u32; 3]],
    density: f64,
) -> MassProperties {
    let mut intg = [0.0_f64; 10];
    let mut surface_area = 0.0_f64;

    let subexpr = |w0: f64, w1: f64, w2: f64| -> (f64, f64, f64, f64, f64, f64) {
        let temp0 = w0 + w1;
        let f1 = temp0 + w2;
        let temp1 = w0 * w0;
        let temp2 = temp1 + w1 * temp0;
        let f2 = temp2 + w2 * f1;
        let f3 = w0 * temp1 + w1 * temp2 + w2 * f2;
        let g0 = f2 + w0 * (f1 + w0);
        let g1 = f2 + w1 * (f1 + w1);
        let g2 = f2 + w2 * (f1 + w2);
        (f1, f2, f3, g0, g1, g2)
    };

    for &[ia, ib, ic] in triangles {
        let p0 = positions[ia as usize];
        let p1 = positions[ib as usize];
        let p2 = positions[ic as usize];
        let d = (p1 - p0).cross(p2 - p0);
        surface_area += 0.5 * d.length();

        let (f1x, f2x, f3x, g0x, g1x, g2x) = subexpr(p0.x, p1.x, p2.x);
        let (f1y, f2y, f3y, g0y, g1y, g2y) = subexpr(p0.y, p1.y, p2.y);
        let (_f1z, f2z, f3z, g0z, g1z, g2z) = subexpr(p0.z, p1.z, p2.z);

        intg[0] += d.x * f1x;
        intg[1] += d.x * f2x;
        intg[2] += d.y * f2y;
        intg[3] += d.z * f2z;
        intg[4] += d.x * f3x;
        intg[5] += d.y * f3y;
        intg[6] += d.z * f3z;
        intg[7] += d.x * (p0.y * g0x + p1.y * g1x + p2.y * g2x);
        intg[8] += d.y * (p0.z * g0y + p1.z * g1y + p2.z * g2y);
        intg[9] += d.z * (p0.x * g0z + p1.x * g1z + p2.x * g2z);
        let _ = f1y;
    }

    let volume = intg[0] / 6.0;
    let mass = volume * density;
    let centroid = if volume.abs() > 1e-14 {
        DVec3::new(intg[1] / 24.0, intg[2] / 24.0, intg[3] / 24.0) / volume
    } else {
        DVec3::ZERO
    };

    let xx = intg[4] / 60.0;
    let yy = intg[5] / 60.0;
    let zz = intg[6] / 60.0;
    let xy = intg[7] / 120.0;
    let yz = intg[8] / 120.0;
    let zx = intg[9] / 120.0;

    // Shift to center of mass via parallel-axis theorem
    let i_xx = density * ((yy + zz) - volume * (centroid.y * centroid.y + centroid.z * centroid.z));
    let i_yy = density * ((xx + zz) - volume * (centroid.x * centroid.x + centroid.z * centroid.z));
    let i_zz = density * ((xx + yy) - volume * (centroid.x * centroid.x + centroid.y * centroid.y));
    let i_xy = -density * (xy - volume * centroid.x * centroid.y);
    let i_yz = -density * (yz - volume * centroid.y * centroid.z);
    let i_xz = -density * (zx - volume * centroid.z * centroid.x);

    let tensor = [[i_xx, i_xy, i_xz], [i_xy, i_yy, i_yz], [i_xz, i_yz, i_zz]];
    let (principal_moments, principal_axes) = jacobi_eig_3x3(tensor);

    MassProperties {
        density,
        volume,
        mass,
        surface_area,
        centroid,
        inertia_tensor: tensor,
        principal_moments,
        principal_axes,
    }
}

/// Computes exact mass properties directly for a closed `BRep` solid.
pub fn compute_brep_mass_properties(
    brep: &BRep,
    solid_id: SolidId,
    density: f64,
) -> MassProperties {
    let (pos, _norms, tris) = brep.tessellate_solid(solid_id);
    compute_mass_properties(&pos, &tris, density)
}

/// Pure-Rust cyclic Jacobi symmetric 3x3 eigensolver returning sorted eigenvalues `[λ0 <= λ1 <= λ2]`
/// and right-handed orthonormal eigenvectors `[v0, v1, v2]` to machine precision (`< 1e-13`).
pub fn jacobi_eig_3x3(mut a: [[f64; 3]; 3]) -> ([f64; 3], [DVec3; 3]) {
    let mut v = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]];

    for _ in 0..40 {
        // Pick largest off-diagonal entry
        let pairs = [(0usize, 1usize), (0, 2), (1, 2)];
        let (p, q) = pairs
            .into_iter()
            .max_by(|&(i1, j1), &(i2, j2)| a[i1][j1].abs().total_cmp(&a[i2][j2].abs()))
            .unwrap();
        let apq = a[p][q];
        if apq.abs() < 1e-15 {
            break;
        }
        let tau = (a[q][q] - a[p][p]) / (2.0 * apq);
        let t = if tau >= 0.0 {
            1.0 / (tau + (1.0 + tau * tau).sqrt())
        } else {
            -1.0 / (-tau + (1.0 + tau * tau).sqrt())
        };
        let c = 1.0 / (1.0 + t * t).sqrt();
        let s = t * c;

        let app = a[p][p];
        let aqq = a[q][q];
        a[p][p] = app - t * apq;
        a[q][q] = aqq + t * apq;
        a[p][q] = 0.0;
        a[q][p] = 0.0;

        for r in 0..3 {
            if r != p && r != q {
                let arp = a[r][p];
                let arq = a[r][q];
                a[r][p] = c * arp - s * arq;
                a[p][r] = a[r][p];
                a[r][q] = s * arp + c * arq;
                a[q][r] = a[r][q];
            }
        }
        for row in &mut v {
            let vrp = row[p];
            let vrq = row[q];
            row[p] = c * vrp - s * vrq;
            row[q] = s * vrp + c * vrq;
        }
    }

    let mut pairs = [
        (a[0][0], DVec3::new(v[0][0], v[1][0], v[2][0]).normalize()),
        (a[1][1], DVec3::new(v[0][1], v[1][1], v[2][1]).normalize()),
        (a[2][2], DVec3::new(v[0][2], v[1][2], v[2][2]).normalize()),
    ];
    pairs.sort_by(|x, y| x.0.total_cmp(&y.0));
    let mut ax2 = pairs[2].1;
    if pairs[0].1.cross(pairs[1].1).dot(ax2) < 0.0 {
        ax2 = -ax2;
    }
    (
        [pairs[0].0, pairs[1].0, pairs[2].0],
        [pairs[0].1, pairs[1].1, ax2],
    )
}
