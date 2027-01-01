struct BackdropUniform {
    center: vec4<f32>,
    edge: vec4<f32>,
};

@group(0) @binding(0) var<uniform> bd: BackdropUniform;

struct VsOut {
    @builtin(position) pos: vec4<f32>,
    @location(0) uv: vec2<f32>,
};

@vertex
fn vs_main(@builtin(vertex_index) vid: u32) -> VsOut {
    var pts = array<vec2<f32>, 3>(
        vec2<f32>(-1.0, -1.0),
        vec2<f32>(3.0, -1.0),
        vec2<f32>(-1.0, 3.0)
    );
    let p = pts[vid];
    var out: VsOut;
    out.pos = vec4<f32>(p, 0.9999, 1.0);
    out.uv = vec2<f32>(p.x * 0.5 + 0.5, 0.5 - p.y * 0.5);
    return out;
}

@fragment
fn fs_main(in: VsOut) -> @location(0) vec4<f32> {
    let d = length((in.uv - vec2<f32>(0.5, 0.42)) * vec2<f32>(1.15, 1.0));
    let t = smoothstep(0.0, 0.95, d);
    return vec4<f32>(mix(bd.center.rgb, bd.edge.rgb, t), 1.0);
}
