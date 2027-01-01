struct PtUniform {
    vp: mat4x4<f32>,
    model: mat4x4<f32>,
    color: vec4<f32>,
    vp_size: vec4<f32>, // xy=viewport_px, z=diameter_px
};

@group(0) @binding(0) var<uniform> u: PtUniform;

struct VsOut {
    @builtin(position) pos: vec4<f32>,
    @location(0) local: vec2<f32>,
};

@vertex
fn vs_main(@builtin(vertex_index) vid: u32, @location(0) pt: vec3<f32>) -> VsOut {
    let c = (u.vp * u.model) * vec4<f32>(pt, 1.0);
    var corners = array<vec2<f32>, 6>(
        vec2<f32>(-1.0, -1.0), vec2<f32>(1.0, -1.0), vec2<f32>(1.0, 1.0),
        vec2<f32>(-1.0, -1.0), vec2<f32>(1.0, 1.0),  vec2<f32>(-1.0, 1.0),
    );
    let loc = corners[vid];
    let vp = max(u.vp_size.xy, vec2<f32>(1.0, 1.0));
    let rad_px = u.vp_size.z * 0.5;
    let off = (loc * rad_px) * (2.0 / vp);
    var out: VsOut;
    out.pos = vec4<f32>(c.xy + off * c.w, c.z, c.w);
    out.local = loc;
    return out;
}

@fragment
fn fs_main(in: VsOut) -> @location(0) vec4<f32> {
    let r = length(in.local);
    if (r > 1.0) { discard; }
    let rim = smoothstep(0.68, 0.94, r);
    let aa = 1.0 - smoothstep(0.86, 1.0, r);
    let col = mix(u.color.rgb, vec3<f32>(0.04, 0.06, 0.10), rim * 0.72);
    return vec4<f32>(col, u.color.a * aa);
}
