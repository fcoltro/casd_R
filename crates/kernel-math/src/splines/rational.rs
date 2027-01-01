//! Derivatives of rational curves and surfaces from those of their homogeneous form.

use crate::vectors::vec::{DVec3, DVec4};

/// Converts homogeneous curve derivatives `[C^w, (C^w)', (C^w)'', (C^w)''']`
/// into Cartesian 3D derivatives `[C, C', C'', C''']` via the exact Leibniz quotient rule.
pub fn rational_curve_derivs(hom: [DVec4; 4]) -> [DVec3; 4] {
    const BINOM: [[f64; 4]; 4] = [
        [1.0, 0.0, 0.0, 0.0],
        [1.0, 1.0, 0.0, 0.0],
        [1.0, 2.0, 1.0, 0.0],
        [1.0, 3.0, 3.0, 1.0],
    ];
    let w0 = hom[0].w;
    let inv_w = 1.0 / w0;
    let mut c = [DVec3::ZERO; 4];
    for k in 0..4 {
        let mut v = hom[k].truncate();
        for i in 1..=k {
            v -= BINOM[k][i] * hom[i].w * c[k - i];
        }
        c[k] = v * inv_w;
    }
    c
}

/// Converts homogeneous surface partial derivatives `hom[k][l]` (for `k + l <= 3`)
/// into Cartesian 3D partial derivatives `s[k][l]` via the exact 2D Leibniz rule.
pub fn rational_surface_derivs(hom: &[[DVec4; 4]; 4]) -> [[DVec3; 4]; 4] {
    const BINOM: [[f64; 4]; 4] = [
        [1.0, 0.0, 0.0, 0.0],
        [1.0, 1.0, 0.0, 0.0],
        [1.0, 2.0, 1.0, 0.0],
        [1.0, 3.0, 3.0, 1.0],
    ];
    let inv_w = 1.0 / hom[0][0].w;
    let mut s = [[DVec3::ZERO; 4]; 4];
    for k in 0..4 {
        for l in 0..(4 - k) {
            let mut v = hom[k][l].truncate();
            for i in 0..=k {
                for j in 0..=l {
                    if i == 0 && j == 0 {
                        continue;
                    }
                    v -= BINOM[k][i] * BINOM[l][j] * hom[i][j].w * s[k - i][l - j];
                }
            }
            s[k][l] = v * inv_w;
        }
    }
    s
}
