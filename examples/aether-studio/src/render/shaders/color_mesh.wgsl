struct ColorMeshUniform {
    vp: mat4x4<f32>,
    eye: vec4<f32>,
};

@group(0) @binding(0) var<uniform> u: ColorMeshUniform;

struct VsIn {
    @location(0) pos: vec3<f32>,
    @location(1) nrm: vec3<f32>,
    @location(2) col: vec4<f32>,
};

struct VsOut {
    @builtin(position) clip_pos: vec4<f32>,
    @location(0) w_pos: vec3<f32>,
    @location(1) w_nrm: vec3<f32>,
    @location(2) col: vec4<f32>,
};

@vertex
fn vs_main(v: VsIn) -> VsOut {
    var out: VsOut;
    out.w_pos = v.pos;
    out.w_nrm = normalize(v.nrm);
    out.col = v.col;
    out.clip_pos = u.vp * vec4<f32>(v.pos, 1.0);
    return out;
}

@fragment
fn fs_main(in: VsOut, @builtin(front_facing) is_front: bool) -> @location(0) vec4<f32> {
    let n = normalize(select(-in.w_nrm, in.w_nrm, is_front));
    let l1 = normalize(vec3<f32>(0.55, 0.72, 0.92));
    let l2 = normalize(vec3<f32>(-0.70, -0.45, 0.45));
    let ndl1 = max(dot(n, l1), 0.0);
    let ndl2 = max(dot(n, l2), 0.0);
    let hemi = 0.5 + 0.5 * n.z;
    let lit = in.col.rgb * (0.50 + 0.16 * hemi + 0.36 * ndl1 + 0.14 * ndl2);
    return vec4<f32>(lit, in.col.a);
}
