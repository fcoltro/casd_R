struct LineUniform {
    vp: mat4x4<f32>,
    model: mat4x4<f32>,
    color: vec4<f32>,
    vp_width: vec4<f32>, // xy=viewport_px, z=width_px
};

@group(0) @binding(0) var<uniform> u: LineUniform;

struct VsOut {
    @builtin(position) pos: vec4<f32>,
    @location(0) edge: f32,
};

@vertex
fn vs_main(
    @builtin(vertex_index) vid: u32,
    @location(0) a_in: vec3<f32>,
    @location(1) b_in: vec3<f32>,
) -> VsOut {
    let mvp = u.vp * u.model;
    var ca = mvp * vec4<f32>(a_in, 1.0);
    var cb = mvp * vec4<f32>(b_in, 1.0);

    var out: VsOut;
    if (ca.w <= 0.001 && cb.w <= 0.001) {
        out.pos = vec4<f32>(0.0, 0.0, -2.0, 1.0);
        out.edge = 0.0;
        return out;
    }
    // Clip segment cleanly against near plane w = 0.005 so lines never invert behind camera
    let w_near = 0.005;
    if (ca.w < w_near) {
        let t = (w_near - ca.w) / (cb.w - ca.w);
        ca = mix(ca, cb, t);
    } else if (cb.w < w_near) {
        let t = (w_near - cb.w) / (ca.w - cb.w);
        cb = mix(cb, ca, t);
    }

    let vp = max(u.vp_width.xy, vec2<f32>(1.0, 1.0));
    let sa = (ca.xy / ca.w) * vp * 0.5;
    let sb = (cb.xy / cb.w) * vp * 0.5;
    var dir = sb - sa;
    let len = length(dir);
    if (len > 1e-4) {
        dir = dir / len;
    } else {
        dir = vec2<f32>(1.0, 0.0);
    }
    let perp = vec2<f32>(-dir.y, dir.x);

    // 6 vertices forming 2 triangles for this line quad
    var end_idx = array<u32, 6>(0u, 1u, 1u, 0u, 1u, 0u);
    var side_s  = array<f32, 6>(-1.0, -1.0, 1.0, -1.0, 1.0, 1.0);

    let is_b = end_idx[vid] == 1u;
    let s = side_s[vid];
    let c = select(ca, cb, is_b);
    let half_px = max(u.vp_width.z, 1.0) * 0.5 + 0.55;
    let offset_ndc = (perp * s * half_px) * (2.0 / vp);

    out.pos = vec4<f32>(c.xy + offset_ndc * c.w, c.z, c.w);
    out.edge = s;
    return out;
}

@fragment
fn fs_main(in: VsOut) -> @location(0) vec4<f32> {
    let aa = 1.0 - smoothstep(0.58, 1.0, abs(in.edge));
    return vec4<f32>(u.color.rgb, u.color.a * aa);
}
