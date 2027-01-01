//! Matrices of the view, by columns as the graphics card wants them.

use kernel_math::DVec3;

/// Column-major 4×4 matrix matching WGSL `mat4x4<f32>` layout (`m[col][row]`).
pub type Mat4 = [[f32; 4]; 4];

pub const MAT4_IDENTITY: Mat4 = [
    [1.0, 0.0, 0.0, 0.0],
    [0.0, 1.0, 0.0, 0.0],
    [0.0, 0.0, 1.0, 0.0],
    [0.0, 0.0, 0.0, 1.0],
];

pub fn mat4_mul(a: Mat4, b: Mat4) -> Mat4 {
    let mut o = [[0.0; 4]; 4];
    for c in 0..4 {
        for r in 0..4 {
            o[c][r] = a[0][r] * b[c][0] + a[1][r] * b[c][1] + a[2][r] * b[c][2] + a[3][r] * b[c][3];
        }
    }
    o
}

/// Right-handed perspective matrix mapped to WebGPU clip space `z ∈ [0, 1]`.
pub fn mat4_persp_wgpu(fovy: f32, aspect: f32, near: f32, far: f32) -> Mat4 {
    let f = 1.0 / (fovy * 0.5).tan();
    let nf = 1.0 / (near - far);
    [
        [f / aspect, 0.0, 0.0, 0.0],
        [0.0, f, 0.0, 0.0],
        [0.0, 0.0, far * nf, -1.0],
        [0.0, 0.0, far * near * nf, 0.0],
    ]
}

/// Right-handed orthographic matrix mapped to WebGPU clip space `z ∈ [0, 1]`.
pub fn mat4_ortho_wgpu(half_h: f32, aspect: f32, near: f32, far: f32) -> Mat4 {
    let half_w = half_h * aspect;
    let nf = 1.0 / (near - far);
    [
        [1.0 / half_w, 0.0, 0.0, 0.0],
        [0.0, 1.0 / half_h, 0.0, 0.0],
        [0.0, 0.0, nf, 0.0],
        [0.0, 0.0, near * nf, 1.0],
    ]
}

pub fn mat4_look_at(eye: DVec3, center: DVec3, up: DVec3) -> Mat4 {
    let z = (eye - center).normalize();
    let x = up.cross(z).normalize();
    let y = z.cross(x);
    [
        [x.x as f32, y.x as f32, z.x as f32, 0.0],
        [x.y as f32, y.y as f32, z.y as f32, 0.0],
        [x.z as f32, y.z as f32, z.z as f32, 0.0],
        [
            -x.dot(eye) as f32,
            -y.dot(eye) as f32,
            -z.dot(eye) as f32,
            1.0,
        ],
    ]
}

pub fn mat4_translate(d: DVec3) -> Mat4 {
    [
        [1.0, 0.0, 0.0, 0.0],
        [0.0, 1.0, 0.0, 0.0],
        [0.0, 0.0, 1.0, 0.0],
        [d.x as f32, d.y as f32, d.z as f32, 1.0],
    ]
}

pub fn mat4_rotate_pivot(pivot: DVec3, axis: DVec3, rad: f64) -> Mat4 {
    let (s, c) = rad.sin_cos();
    let t = 1.0 - c;
    let a = axis.normalize();
    let (x, y, z) = (a.x, a.y, a.z);
    let r00 = t * x * x + c;
    let r01 = t * x * y - s * z;
    let r02 = t * x * z + s * y;
    let r10 = t * x * y + s * z;
    let r11 = t * y * y + c;
    let r12 = t * y * z - s * x;
    let r20 = t * x * z - s * y;
    let r21 = t * y * z + s * x;
    let r22 = t * z * z + c;
    let (px, py, pz) = (pivot.x, pivot.y, pivot.z);
    let tx = px - (r00 * px + r01 * py + r02 * pz);
    let ty = py - (r10 * px + r11 * py + r12 * pz);
    let tz = pz - (r20 * px + r21 * py + r22 * pz);
    [
        [r00 as f32, r10 as f32, r20 as f32, 0.0],
        [r01 as f32, r11 as f32, r21 as f32, 0.0],
        [r02 as f32, r12 as f32, r22 as f32, 0.0],
        [tx as f32, ty as f32, tz as f32, 1.0],
    ]
}

pub fn mat4_scale_pivot(pivot: DVec3, s: DVec3) -> Mat4 {
    [
        [s.x as f32, 0.0, 0.0, 0.0],
        [0.0, s.y as f32, 0.0, 0.0],
        [0.0, 0.0, s.z as f32, 0.0],
        [
            (pivot.x * (1.0 - s.x)) as f32,
            (pivot.y * (1.0 - s.y)) as f32,
            (pivot.z * (1.0 - s.z)) as f32,
            1.0,
        ],
    ]
}
