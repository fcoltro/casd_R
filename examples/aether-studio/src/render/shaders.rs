//! The shaders.

pub(crate) const WGSL_BACKDROP: &str = r#"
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
"#;

pub(crate) const WGSL_FLOOR: &str = r#"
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
"#;

pub(crate) const WGSL_SURFACE: &str = r#"
struct SurfUniform {
    vp: mat4x4<f32>,
    model: mat4x4<f32>,
    cam_alpha: vec4<f32>,
    color_clip_pos: vec4<f32>,
    tint_clip_sign: vec4<f32>,
    flags: vec4<i32>, // x=mode, y=sel_state, z=clip_axis, w=draft_min_tenths
    diag_params: vec4<f32>, // x=zebra_freq, y=zebra_angle_rad, z=curv_gain, w=isophote_freq
    pbr_params: vec4<f32>, // x=metallic, y=roughness, z=clearcoat, w=env_strength
};

@group(0) @binding(0) var<uniform> u: SurfUniform;

struct VsIn {
    @location(0) pos: vec3<f32>,
    @location(1) nrm: vec3<f32>,
    @location(2) kh: vec2<f32>,
};

struct VsOut {
    @builtin(position) clip_pos: vec4<f32>,
    @location(0) w_pos: vec3<f32>,
    @location(1) w_nrm: vec3<f32>,
    @location(2) kh: vec2<f32>,
};

@vertex
fn vs_main(v: VsIn) -> VsOut {
    let wp = u.model * vec4<f32>(v.pos, 1.0);
    let m3 = mat3x3<f32>(u.model[0].xyz, u.model[1].xyz, u.model[2].xyz);
    var out: VsOut;
    out.w_pos = wp.xyz;
    out.w_nrm = normalize(m3 * v.nrm);
    out.kh = v.kh;
    out.clip_pos = u.vp * wp;
    return out;
}

fn d_ggx(ndh: f32, a: f32) -> f32 {
    let a2 = a * a;
    let denom = ndh * ndh * (a2 - 1.0) + 1.0;
    return a2 / max(3.14159265 * denom * denom, 1e-5);
}

fn v_smith_ggx(ndv: f32, ndl: f32, a: f32) -> f32 {
    let a2 = a * a;
    let gv = ndl * sqrt(ndv * ndv * (1.0 - a2) + a2);
    let gl = ndv * sqrt(ndl * ndl * (1.0 - a2) + a2);
    return 0.5 / max(gv + gl, 1e-4);
}

fn f_schlick(cos_t: f32, f0: vec3<f32>) -> vec3<f32> {
    let x = clamp(1.0 - cos_t, 0.0, 1.0);
    let x2 = x * x;
    return f0 + (vec3<f32>(1.0) - f0) * (x2 * x2 * x);
}

fn sample_studio_env(dir: vec3<f32>, rough: f32) -> vec3<f32> {
    let up = clamp(dir.z, -1.0, 1.0);
    let horizon = smoothstep(-0.14 - rough * 0.22, 0.16 + rough * 0.25, up);
    let ground = mix(vec3<f32>(0.11, 0.13, 0.17), vec3<f32>(0.28, 0.31, 0.37), clamp(up + 1.0, 0.0, 1.0));
    let sky = mix(vec3<f32>(0.84, 0.89, 0.96), vec3<f32>(0.34, 0.46, 0.64), pow(max(up, 0.0), 0.58));
    var env = mix(ground, sky, horizon);
    // Overhead key softbox + cool side fill strip (softened by roughness)
    let sharp = mix(0.92, 0.55, rough);
    let key_box = smoothstep(sharp, min(sharp + 0.12, 0.995), dot(dir, normalize(vec3<f32>(0.44, 0.58, 0.68))));
    let rim_box = smoothstep(sharp - 0.04, min(sharp + 0.14, 0.995), dot(dir, normalize(vec3<f32>(-0.68, -0.36, 0.63))));
    let boost = mix(1.0, 0.26, rough * rough);
    env = env + vec3<f32>(0.82, 0.85, 0.90) * key_box * boost + vec3<f32>(0.36, 0.46, 0.62) * rim_box * boost;
    return env;
}

fn eval_pbr_light(
    n: vec3<f32>,
    v: vec3<f32>,
    l: vec3<f32>,
    radiance: vec3<f32>,
    albedo: vec3<f32>,
    metallic: f32,
    a: f32,
    f0: vec3<f32>,
    clearcoat: f32,
) -> vec3<f32> {
    let ndl = max(dot(n, l), 0.0);
    if (ndl <= 0.0001) {
        return vec3<f32>(0.0);
    }
    let ndv = max(dot(n, v), 0.001);
    let h = normalize(l + v);
    let ndh = max(dot(n, h), 0.0);
    let vdh = max(dot(v, h), 0.0);

    let d = d_ggx(ndh, a);
    let vis = v_smith_ggx(ndv, ndl, a);
    let f = f_schlick(vdh, f0);
    let spec = d * vis * f;
    let kd = (vec3<f32>(1.0) - f) * (1.0 - metallic);
    var contrib = (kd * albedo / 3.14159265 + spec) * radiance * ndl;

    if (clearcoat > 0.01) {
        let cc_a = 0.085;
        let cc_d = d_ggx(ndh, cc_a);
        let cc_v = v_smith_ggx(ndv, ndl, cc_a);
        let cc_f = f_schlick(vdh, vec3<f32>(0.04));
        contrib = contrib + cc_d * cc_v * cc_f * clearcoat * radiance * ndl * 0.72;
    }
    return contrib;
}

fn turbo(v: f32) -> vec3<f32> {
    let t = clamp(v * 0.5 + 0.5, 0.0, 1.0);
    let c0 = vec3<f32>(0.08, 0.25, 0.85);
    let c1 = vec3<f32>(0.05, 0.78, 0.82);
    let c2 = vec3<f32>(0.18, 0.82, 0.35);
    let c3 = vec3<f32>(0.98, 0.82, 0.14);
    let c4 = vec3<f32>(0.90, 0.16, 0.14);
    if (t < 0.25) { return mix(c0, c1, t * 4.0); }
    if (t < 0.50) { return mix(c1, c2, (t - 0.25) * 4.0); }
    if (t < 0.75) { return mix(c2, c3, (t - 0.50) * 4.0); }
    return mix(c3, c4, (t - 0.75) * 4.0);
}

@fragment
fn fs_main(in: VsOut, @builtin(front_facing) is_front: bool) -> @location(0) vec4<f32> {
    return shade(in.w_pos, in.w_nrm, in.kh, is_front);
}

fn shade(w_pos: vec3<f32>, w_nrm: vec3<f32>, kh: vec2<f32>, is_front: bool) -> vec4<f32> {
    let n = normalize(select(-w_nrm, w_nrm, is_front));
    let v = normalize(u.cam_alpha.xyz - w_pos);
    let r = reflect(-v, n);
    let z_freq = max(u.diag_params.x, 2.0);
    let z_ang = u.diag_params.y;
    let c_gain = max(u.diag_params.z, 0.1);
    let iso_freq = max(u.diag_params.w, 2.0);
    let z_axis = normalize(vec3<f32>(sin(z_ang), 0.0, cos(z_ang)));
    let zebra_s = sin(acos(clamp(dot(r, z_axis), -1.0, 1.0)) * z_freq);
    let zebra_aa = max(fwidth(zebra_s), 0.02);
    let l_iso = normalize(vec3<f32>(
        0.55 * cos(z_ang) + 0.45 * sin(z_ang),
        0.52 * sin(z_ang) + 0.30,
        0.78 * cos(z_ang) + 0.22,
    ));
    let iso_s = sin(acos(clamp(dot(n, l_iso), -1.0, 1.0)) * iso_freq);
    let iso_aa = max(fwidth(iso_s), 0.02);

    let clip_axis = u.flags.z;
    if (clip_axis > 0) {
        var coord = w_pos.z;
        if (clip_axis == 1) { coord = w_pos.x; }
        else if (clip_axis == 2) { coord = w_pos.y; }
        if ((coord - u.color_clip_pos.w) * u.tint_clip_sign.w > 0.0) {
            discard;
        }
    }

    let l1 = normalize(vec3<f32>(0.55, 0.72, 0.92));
    let l2 = normalize(vec3<f32>(-0.70, -0.45, 0.45));
    let ndl1 = max(dot(n, l1), 0.0);
    let ndl2 = max(dot(n, l2), 0.0);
    let hemi = 0.5 + 0.5 * n.z;
    let fres = pow(1.0 - max(dot(n, v), 0.0), 3.0);
    let spec = pow(max(dot(n, normalize(l1 + v)), 0.0), 48.0);

    var base = u.color_clip_pos.xyz * u.tint_clip_sign.xyz;
    let sel_state = u.flags.y;
    if (sel_state == 1) {
        base = mix(base, vec3<f32>(0.26, 0.80, 0.99), 0.28);
    } else if (sel_state == 2) {
        base = mix(base, vec3<f32>(0.99, 0.58, 0.20), 0.34);
    }

    if (clip_axis > 0 && !is_front) {
        return vec4<f32>(vec3<f32>(0.96, 0.52, 0.16) * (0.45 + 0.50 * ndl1), 1.0);
    }

    let mode = u.flags.x;
    let alpha = u.cam_alpha.w;
    if (mode == 0) {
        let metallic = clamp(u.pbr_params.x, 0.0, 1.0);
        let rough = clamp(u.pbr_params.y, 0.06, 0.96);
        let clearcoat = clamp(u.pbr_params.z, 0.0, 1.0);
        let env_str = clamp(u.pbr_params.w, 0.1, 1.6);
        let a = max(rough * rough, 0.012);
        let f0 = mix(vec3<f32>(0.04), base, metallic);
        let ndv = max(dot(n, v), 0.001);

        // 3-point studio softbox Cook-Torrance GGX lighting (key + cool fill + warm rim)
        let l3 = normalize(vec3<f32>(0.18, -0.82, 0.54));
        var lo = eval_pbr_light(n, v, l1, vec3<f32>(2.15, 2.10, 2.04), base, metallic, a, f0, clearcoat)
            + eval_pbr_light(n, v, l2, vec3<f32>(0.88, 0.98, 1.16), base, metallic, a, f0, clearcoat)
            + eval_pbr_light(n, v, l3, vec3<f32>(0.58, 0.54, 0.50), base, metallic, a, f0, clearcoat);

        // Studio HDRI-style IBL diffuse + specular + clearcoat reflection
        let f_env = f0 + (max(vec3<f32>(1.0 - rough), f0) - f0) * pow(1.0 - ndv, 5.0);
        let kd_env = (vec3<f32>(1.0) - f_env) * (1.0 - metallic);
        let env_diff = mix(vec3<f32>(0.24, 0.27, 0.33), vec3<f32>(0.68, 0.73, 0.80), hemi);
        let env_spec = sample_studio_env(r, rough) * f_env * env_str;
        var col = kd_env * base * env_diff + env_spec * mix(0.42, 0.88, metallic) + lo;
        if (clearcoat > 0.01) {
            let cc_env = sample_studio_env(r, 0.08) * f_schlick(ndv, vec3<f32>(0.04)) * clearcoat * 0.52;
            col = col + cc_env;
        }
        // Subtle soft-shoulder filmic compression so high-metallic highlights remain crisp
        col = col / (col + vec3<f32>(0.42)) * 1.38;
        let eff_alpha = select(alpha, clamp(alpha + fres * 0.42, alpha, 0.92), alpha < 0.98);
        return vec4<f32>(clamp(col, vec3<f32>(0.0), vec3<f32>(1.0)), eff_alpha);
    } else if (mode == 1) {
        let band = smoothstep(-zebra_aa, zebra_aa, zebra_s);
        let zcol = mix(vec3<f32>(0.06, 0.07, 0.10), vec3<f32>(0.95, 0.97, 1.0), band) * (0.88 + 0.12 * ndl1);
        return vec4<f32>(zcol, alpha);
    } else if (mode == 7) {
        let cc1 = pow(max(dot(n, normalize(l1 + v)), 0.0), 140.0) * 0.95;
        let cc2 = pow(max(dot(n, normalize(l2 + v)), 0.0), 65.0) * 0.40;
        let col = mix(base, vec3<f32>(0.92, 0.94, 0.98) * u.tint_clip_sign.xyz, 0.36) * (0.24 + 0.20 * hemi + 0.62 * ndl1)
            + vec3<f32>(1.0) * (cc1 + cc2)
            + vec3<f32>(0.28, 0.45, 0.68) * fres * 0.65;
        return vec4<f32>(col, alpha);
    } else if (mode == 8) {
        let h = smoothstep(-0.12, 0.14, r.z);
        let ground = mix(vec3<f32>(0.10, 0.12, 0.16), vec3<f32>(0.32, 0.36, 0.42), clamp(r.z + 1.0, 0.0, 1.0));
        let sky = mix(vec3<f32>(0.88, 0.93, 1.0), vec3<f32>(0.24, 0.36, 0.56), pow(max(r.z, 0.0), 0.55));
        let strip = smoothstep(0.86, 0.97, dot(r, normalize(vec3<f32>(0.4, 0.6, 0.7))));
        let env = mix(ground, sky, h) + vec3<f32>(0.9) * strip;
        return vec4<f32>(env * mix(u.tint_clip_sign.xyz, base + vec3<f32>(0.32), 0.24), alpha);
    } else if (mode == 3) {
        return vec4<f32>(turbo(kh.x * 8.0 * c_gain) * (0.68 + 0.32 * ndl1), alpha);
    } else if (mode == 9) {
        return vec4<f32>(turbo(kh.y * 3.5 * c_gain) * (0.68 + 0.32 * ndl1), alpha);
    } else if (mode == 10) {
        let max_k = abs(kh.y) + sqrt(max(0.0, kh.y * kh.y - kh.x));
        return vec4<f32>(turbo(max_k * 2.2 * c_gain - 1.0) * (0.68 + 0.32 * ndl1), alpha);
    } else if (mode == 4) {
        return vec4<f32>(n * 0.5 + vec3<f32>(0.5), alpha);
    } else if (mode == 11) {
        // Real-time GPU Mold Draft-Angle Analysis (+Z pull direction)
        let draft_deg = degrees(asin(clamp(n.z, -1.0, 1.0)));
        let min_d = max(f32(u.flags.w) * 0.1, 0.25);
        var dcol = vec3<f32>(0.96, 0.74, 0.16);
        if (draft_deg >= min_d) {
            dcol = vec3<f32>(0.18, 0.82, 0.46);
        } else if (draft_deg <= -min_d) {
            dcol = vec3<f32>(0.92, 0.24, 0.26);
        }
        return vec4<f32>(dcol * (0.54 + 0.16 * hemi + 0.34 * ndl1), alpha);
    } else if (mode == 12) {
        // Real-time GPU Class-A Isophote Contour Lines (constant N·L angle bands)
        let line_band = 1.0 - smoothstep(0.0, iso_aa * 2.2, abs(iso_s));
        let neutral = vec3<f32>(0.84, 0.87, 0.91) * (0.42 + 0.18 * hemi + 0.42 * ndl1) + vec3<f32>(0.16) * spec;
        let icol = mix(neutral, vec3<f32>(0.06, 0.12, 0.24), line_band * 0.88);
        return vec4<f32>(icol, alpha);
    } else {
        let col = base * (0.35 + 0.55 * ndl1) + vec3<f32>(0.20, 0.50, 0.80) * fres;
        return vec4<f32>(col, 0.40);
    }
}
"#;

pub(crate) const WGSL_COLOR_MESH: &str = r#"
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
"#;

pub(crate) const WGSL_THICK_LINE: &str = r#"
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
"#;

pub(crate) const WGSL_POINT: &str = r#"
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
"#;

pub(crate) const WGSL_BLIT: &str = r#"
@group(0) @binding(0) var src_tex: texture_2d<f32>;
@group(0) @binding(1) var src_smp: sampler;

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
    out.pos = vec4<f32>(p, 0.0, 1.0);
    out.uv = vec2<f32>(p.x * 0.5 + 0.5, 0.5 - p.y * 0.5);
    return out;
}

@fragment
fn fs_gamma_passthrough(in: VsOut) -> @location(0) vec4<f32> {
    return textureSample(src_tex, src_smp, in.uv);
}

fn srgb_to_linear(c: vec3<f32>) -> vec3<f32> {
    let lo = c / 12.92;
    let hi = pow((c + vec3<f32>(0.055)) / 1.055, vec3<f32>(2.4));
    return select(hi, lo, c <= vec3<f32>(0.04045));
}

@fragment
fn fs_to_linear(in: VsOut) -> @location(0) vec4<f32> {
    let s = textureSample(src_tex, src_smp, in.uv);
    return vec4<f32>(srgb_to_linear(s.rgb), s.a);
}
"#;

/// The vertex shader, and how a pixel finds its place on the surface. Goes with the shading of
/// the triangles.
pub const WGSL: &str = r#"
struct Cell {
    rect: vec4<f32>,    // where it starts and ends on its piece
    piece: vec4<u32>,   // unused, first point, degrees
    trims: vec4<u32>,   // first, count, whether `known` is inside
    known: vec4<f32>,
};

@group(1) @binding(0) var<storage, read> points: array<vec4<f32>>;
@group(1) @binding(1) var<storage, read> trims: array<vec4<f32>>;
@group(1) @binding(2) var<storage, read> cells: array<Cell>;

struct ExactOut {
    @builtin(position) clip_pos: vec4<f32>,
    @location(0) at: vec2<f32>,
    @location(1) @interpolate(flat) cell: u32,
};

struct Place {
    p: vec3<f32>,
    pu: vec3<f32>,
    pv: vec3<f32>,
    puu: vec3<f32>,
    puv: vec3<f32>,
    pvv: vec3<f32>,
};

// The next factor binomial(n, k) * t^k, from the one before.
fn next(f: f32, n: i32, k: i32, t: f32) -> f32 {
    if (k == 0) { return 1.0; }
    return f * t * f32(n - k + 1) / f32(k);
}

struct Row {
    p: vec4<f32>,
    d: vec4<f32>,
    dd: vec4<f32>,
};

// A Bezier curve with its derivatives, from points beside each other. The compiler of DirectX
// cannot do loops that write to arrays, so the sums run along with the points.
fn row(first: u32, n: i32, t: f32) -> Row {
    let s = 1.0 - t;
    var r: Row;
    var f = vec3<f32>(0.0);
    var q1 = vec4<f32>(0.0);
    var q2 = vec4<f32>(0.0);
    for (var i = 0; i <= n; i++) {
        let q = points[first + u32(i)];
        f.x = next(f.x, n, i, t);
        r.p = r.p * s + f.x * q;
        if (i >= 1) {
            f.y = next(f.y, n - 1, i - 1, t);
            r.d = r.d * s + f.y * (q - q1);
        }
        if (i >= 2) {
            f.z = next(f.z, n - 2, i - 2, t);
            r.dd = r.dd * s + f.z * (q - 2.0 * q1 + q2);
        }
        q2 = q1;
        q1 = q;
    }
    r.d *= f32(n);
    r.dd *= f32(n * (n - 1));
    return r;
}

fn place(c: Cell, at: vec2<f32>) -> Place {
    let uv = c.rect.xy * (1.0 - at) + c.rect.zw * at;
    let o = c.piece.y;
    var r: Place;
    let n = i32(c.piece.z);
    let m = i32(c.piece.w);
    let t = uv.x;
    let s = 1.0 - t;
    var f = vec3<f32>(0.0);
    var q1: Row;
    var q2 = vec4<f32>(0.0);
    var h = vec4<f32>(0.0);
    var hu = vec4<f32>(0.0);
    var hv = vec4<f32>(0.0);
    var huu = vec4<f32>(0.0);
    var huv = vec4<f32>(0.0);
    var hvv = vec4<f32>(0.0);
    for (var i = 0; i <= n; i++) {
        let q = row(o + u32(i * (m + 1)), m, uv.y);
        f.x = next(f.x, n, i, t);
        h = h * s + f.x * q.p;
        hv = hv * s + f.x * q.d;
        hvv = hvv * s + f.x * q.dd;
        if (i >= 1) {
            f.y = next(f.y, n - 1, i - 1, t);
            hu = hu * s + f.y * (q.p - q1.p);
            huv = huv * s + f.y * (q.d - q1.d);
        }
        if (i >= 2) {
            f.z = next(f.z, n - 2, i - 2, t);
            huu = huu * s + f.z * (q.p - 2.0 * q1.p + q2);
        }
        q2 = q1.p;
        q1 = q;
    }
    hu *= f32(n);
    huv *= f32(n);
    huu *= f32(n * (n - 1));
    r.p = h.xyz / h.w;
    r.pu = (hu.xyz - hu.w * r.p) / h.w;
    r.pv = (hv.xyz - hv.w * r.p) / h.w;
    r.puu = (huu.xyz - 2.0 * hu.w * r.pu - huu.w * r.p) / h.w;
    r.puv = (huv.xyz - hu.w * r.pv - hv.w * r.pu - huv.w * r.p) / h.w;
    r.pvv = (hvv.xyz - 2.0 * hv.w * r.pv - hvv.w * r.p) / h.w;
    return r;
}

// A place on a side of the cell, moved to where the grid of the side has a point.
fn on_side(t: f32, levels: u32, side: u32) -> f32 {
    let n = f32(1u << ((levels >> (8u * side)) & 255u));
    return floor(t * n + 0.5) / n;
}

@vertex
fn vs_exact(
    @builtin(vertex_index) index: u32,
    @location(0) cell: u32,
    @location(1) level: u32,
    @location(2) sides: u32,
) -> ExactOut {
    let n = 1u << level;
    let i = index / (n + 1u);
    let j = index % (n + 1u);
    var at = vec2<f32>(f32(i), f32(j)) / f32(n);
    if (j == 0u) { at.x = on_side(at.x, sides, 0u); }
    else if (j == n) { at.x = on_side(at.x, sides, 1u); }
    if (i == 0u) { at.y = on_side(at.y, sides, 2u); }
    else if (i == n) { at.y = on_side(at.y, sides, 3u); }
    var out: ExactOut;
    out.at = at;
    out.cell = cell;
    out.clip_pos = u.vp * (u.model * vec4<f32>(place(cells[cell], at).p, 1.0));
    return out;
}

fn turn(a: vec2<f32>, b: vec2<f32>, c: vec2<f32>) -> f32 {
    return (b.x - a.x) * (c.y - a.y) - (b.y - a.y) * (c.x - a.x);
}

// Whether this place is left after trimming.
fn is_left(c: Cell, at: vec2<f32>) -> bool {
    var left = c.trims.z == 1u;
    let k = c.known.xy;
    for (var i = c.trims.x; i < c.trims.x + c.trims.y; i++) {
        let l = trims[i];
        if (((turn(k, at, l.xy) > 0.0) != (turn(k, at, l.zw) > 0.0))
            && ((turn(l.xy, l.zw, k) > 0.0) != (turn(l.xy, l.zw, at) > 0.0))) {
            left = !left;
        }
    }
    return left;
}

struct ExactPixel {
    @location(0) color: vec4<f32>,
    @builtin(sample_mask) samples: u32,
};

@fragment
fn fs_exact(in: ExactOut, @builtin(front_facing) front: bool) -> ExactPixel {
    let c = cells[in.cell];
    let dx = dpdx(in.at);
    let dy = dpdy(in.at);
    let at = clamp(in.at, vec2<f32>(0.0), vec2<f32>(1.0));
    let m3 = mat3x3<f32>(u.model[0].xyz, u.model[1].xyz, u.model[2].xyz);
    var q = place(c, at);
    // At the pole of a sphere and where a side is a point, the normal is that of a place nearby.
    if (length(cross(q.pu, q.pv)) < 1e-5 * (dot(q.pu, q.pu) + dot(q.pv, q.pv)) + 1e-20) {
        let near = place(c, mix(at, vec2<f32>(0.5), 0.004));
        q.pu = near.pu;
        q.pv = near.pv;
        q.puu = near.puu;
        q.puv = near.puv;
        q.pvv = near.pvv;
    }
    let own = normalize(cross(q.pu, q.pv));
    let e = dot(q.pu, q.pu);
    let f = dot(q.pu, q.pv);
    let g = dot(q.pv, q.pv);
    let det = max(e * g - f * f, 1e-30);
    let l = dot(q.puu, own);
    let m = dot(q.puv, own);
    let n = dot(q.pvv, own);
    let kh = vec2<f32>((l * n - m * m) / det, (e * n - 2.0 * f * m + g * l) / (2.0 * det));
    let nrm = normalize(cross(m3 * q.pu, m3 * q.pv));
    let w_pos = (u.model * vec4<f32>(q.p, 1.0)).xyz;
    // Which side is seen. At the outline the triangles know it better.
    var to_eye = u.cam_alpha.xyz - w_pos;
    if (dot(vec3<f32>(u.vp[0].w, u.vp[1].w, u.vp[2].w), vec3<f32>(u.vp[0].w, u.vp[1].w, u.vp[2].w)) < 1e-12) {
        to_eye = -vec3<f32>(u.vp[0].z, u.vp[1].z, u.vp[2].z);
    }
    let facing = dot(nrm, normalize(to_eye));
    let is_front = select(facing > 0.0, front, abs(facing) < 0.05);
    var out: ExactPixel;
    out.color = shade(w_pos, nrm, kh, is_front);
    out.samples = 15u;
    if (c.trims.y > 0u) {
        out.samples = 0u;
        if (is_left(c, in.at - 0.125 * dx - 0.375 * dy)) { out.samples |= 1u; }
        if (is_left(c, in.at + 0.375 * dx - 0.125 * dy)) { out.samples |= 2u; }
        if (is_left(c, in.at - 0.375 * dx + 0.125 * dy)) { out.samples |= 4u; }
        if (is_left(c, in.at + 0.125 * dx + 0.375 * dy)) { out.samples |= 8u; }
        if (out.samples == 0u) { discard; }
    }
    return out;
}
"#;
