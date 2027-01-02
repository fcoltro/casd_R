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
    return dithered(shade(in.w_pos, in.w_nrm, in.kh, is_front), in.clip_pos.xy);
}

// Less than one brightness step of noise, so that gentle shading on a flat shape shows no bands.
fn dithered(color: vec4<f32>, at: vec2<f32>) -> vec4<f32> {
    let noise = fract(52.9829189 * fract(dot(at, vec2<f32>(0.06711056, 0.00583715)))) - 0.5;
    return vec4<f32>(clamp(color.rgb + vec3<f32>(noise / 255.0), vec3<f32>(0.0), vec3<f32>(1.0)), color.a);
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
        // Bright places keep their shape: the shoulder nears white and never reaches it.
        let knee = vec3<f32>(0.66);
        let room = vec3<f32>(0.32);
        col = min(col, knee) + room * (1.0 - exp(-max(col - knee, vec3<f32>(0.0)) / room));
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
