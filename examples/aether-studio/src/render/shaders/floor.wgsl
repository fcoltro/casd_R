struct FloorUniform {
    vp: mat4x4<f32>,
    grid_color: vec4<f32>,
    shadow_disk: vec4<f32>, // xy=center, z=radius, w=strength
    eye_fade: vec4<f32>,    // xyz=eye, w=fade_dist
};

@group(0) @binding(0) var<uniform> fl: FloorUniform;

struct VsOut {
    @builtin(position) clip_pos: vec4<f32>,
    @location(0) w_pos: vec3<f32>,
};

@vertex
fn vs_main(@builtin(vertex_index) vid: u32) -> VsOut {
    let e = 85.0;
    var pts = array<vec2<f32>, 6>(
        vec2<f32>(-e, -e), vec2<f32>( e, -e), vec2<f32>( e,  e),
        vec2<f32>(-e, -e), vec2<f32>( e,  e), vec2<f32>(-e,  e),
    );
    let p = pts[vid];
    let wp = vec3<f32>(p.x, p.y, -0.002);
    var out: VsOut;
    out.w_pos = wp;
    out.clip_pos = fl.vp * vec4<f32>(wp, 1.0);
    return out;
}

fn grid_line(coord: vec2<f32>, spacing: f32) -> f32 {
    let c = coord / spacing;
    let d = abs(fract(c - 0.5) - 0.5) / max(fwidth(c), vec2<f32>(1e-4));
    let m = min(d.x, d.y);
    return 1.0 - clamp(m, 0.0, 1.0);
}

@fragment
fn fs_main(in: VsOut) -> @location(0) vec4<f32> {
    let p = in.w_pos.xy;
    let r = length(p);
    let radial_fade = 1.0 - smoothstep(fl.eye_fade.w * 0.35, fl.eye_fade.w, r);
    let v = normalize(fl.eye_fade.xyz - in.w_pos);
    let grazing = smoothstep(0.03, 0.18, abs(v.z));
    let fade = radial_fade * grazing;

    // Multi-scale anti-aliased metric grid (1-unit minor + 5-unit major)
    let minor = grid_line(p, 1.0) * 0.58;
    let major = grid_line(p, 5.0) * 1.0;
    let g_val = max(minor, major);

    // Crisp anti-aliased X (red) and Y (green) world axes on z = 0
    let fw = max(fwidth(p), vec2<f32>(1e-4));
    let ax_x = (1.0 - clamp(abs(p.y) / (fw.y * 1.45), 0.0, 1.0)) * radial_fade;
    let ax_y = (1.0 - clamp(abs(p.x) / (fw.x * 1.45), 0.0, 1.0)) * radial_fade;

    // Dual-lobe studio ambient contact shadow beneath the scene's z = 0 footprint
    // (tight dark contact core directly under the part + smooth wider ambient penumbra)
    let sd = length(p - fl.shadow_disk.xy) / max(fl.shadow_disk.z, 0.5);
    let core_ao = exp(-sd * sd * 3.6) * 0.62;
    let penumbra = exp(-sd * sd * 1.15) * 0.38;
    let shadow_a = clamp((core_ao + penumbra) * fl.shadow_disk.w * 1.18, 0.0, 0.62);

    var col = vec3<f32>(0.015, 0.022, 0.036);
    var alpha = shadow_a;

    let grid_a = g_val * fl.grid_color.a * fade * (0.65 + 0.55 * major);
    if (grid_a > 0.002) {
        let out_a = grid_a + alpha * (1.0 - grid_a);
        col = (fl.grid_color.rgb * grid_a + col * alpha * (1.0 - grid_a)) / max(out_a, 1e-4);
        alpha = out_a;
    }

    if (ax_x > 0.01) {
        let a = ax_x * 0.68;
        let out_a = a + alpha * (1.0 - a);
        col = (vec3<f32>(0.90, 0.30, 0.34) * a + col * alpha * (1.0 - a)) / max(out_a, 1e-4);
        alpha = out_a;
    }
    if (ax_y > 0.01) {
        let a = ax_y * 0.68;
        let out_a = a + alpha * (1.0 - a);
        col = (vec3<f32>(0.22, 0.82, 0.46) * a + col * alpha * (1.0 - a)) / max(out_a, 1e-4);
        alpha = out_a;
    }

    if (alpha < 0.002) {
        discard;
    }
    return vec4<f32>(col, clamp(alpha, 0.0, 0.92));
}
