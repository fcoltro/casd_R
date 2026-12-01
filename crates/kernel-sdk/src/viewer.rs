use std::fmt::Write as _;

use kernel_diag::{CurvatureCombSample, DiagnosticMesh};
use kernel_geom::BezierSurface;
use kernel_math::DVec3;

/// A 3D diagnostic model ready for embedding into the self-contained WebGL2 Class-A Inspector.
#[derive(Debug, Clone)]
pub struct ViewerModel {
    pub id: String,
    pub title: String,
    pub badge: String,
    pub subtitle: String,
    pub positions: Vec<DVec3>,
    pub normals: Vec<DVec3>,
    /// Per-vertex `(gaussian_k, mean_h)` curvature scalars (zero if analytic curvatures not attached).
    pub curvatures_kh: Vec<(f32, f32)>,
    pub triangles: Vec<[u32; 3]>,
    /// Optional line-segment pairs `[a, b]` for overlaying Class-A Bézier CV control cages.
    pub control_cage_lines: Vec<[DVec3; 2]>,
}

impl ViewerModel {
    /// Builds a `ViewerModel` directly from one or more `kernel-diag` `DiagnosticMesh`es
    /// (preserving exact analytical Gaussian `K` and Mean `H` curvatures per vertex!).
    pub fn from_surface_meshes(
        id: &str,
        title: &str,
        badge: &str,
        subtitle: &str,
        meshes: &[&DiagnosticMesh],
        cage_surfaces: &[&BezierSurface],
    ) -> Self {
        let mut positions = Vec::new();
        let mut normals = Vec::new();
        let mut curvatures_kh = Vec::new();
        let mut triangles = Vec::new();

        for m in meshes {
            let offset = positions.len() as u32;
            for v in &m.vertices {
                positions.push(v.position);
                normals.push(v.normal);
                curvatures_kh.push((v.gaussian_k as f32, v.mean_h as f32));
            }
            for &[a, b, c] in &m.triangles {
                triangles.push([a + offset, b + offset, c + offset]);
            }
        }

        let mut control_cage_lines = Vec::new();
        for s in cage_surfaces {
            let du = s.deg_u();
            let dv = s.deg_v();
            for i in 0..=du {
                for j in 0..=dv {
                    let p = s.cp(i, j);
                    if i < du {
                        control_cage_lines.push([p, s.cp(i + 1, j)]);
                    }
                    if j < dv {
                        control_cage_lines.push([p, s.cp(i, j + 1)]);
                    }
                }
            }
        }

        Self {
            id: id.to_string(),
            title: title.to_string(),
            badge: badge.to_string(),
            subtitle: subtitle.to_string(),
            positions,
            normals,
            curvatures_kh,
            triangles,
            control_cage_lines,
        }
    }

    /// Builds a `ViewerModel` from generic indexed triangle buffers (B-Rep, Trimmed CDT, Multi-Sided, SDF).
    pub fn from_indexed_mesh(
        id: &str,
        title: &str,
        badge: &str,
        subtitle: &str,
        positions: Vec<DVec3>,
        normals: Vec<DVec3>,
        triangles: Vec<[u32; 3]>,
    ) -> Self {
        let n = positions.len();
        Self {
            id: id.to_string(),
            title: title.to_string(),
            badge: badge.to_string(),
            subtitle: subtitle.to_string(),
            positions,
            normals,
            curvatures_kh: vec![(0.0, 0.0); n],
            triangles,
            control_cage_lines: Vec::new(),
        }
    }
}

/// Zero-dependency RFC 4648 Base64 encoder for embedding typed WebGL buffers cleanly in HTML.
pub fn base64_encode(input: &[u8]) -> String {
    const TABLE: &[u8; 64] = b"ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
    let mut out = String::with_capacity(input.len().div_ceil(3) * 4);
    for chunk in input.chunks(3) {
        let b0 = chunk[0] as u32;
        let b1 = *chunk.get(1).unwrap_or(&0) as u32;
        let b2 = *chunk.get(2).unwrap_or(&0) as u32;
        let triple = (b0 << 16) | (b1 << 8) | b2;
        out.push(TABLE[((triple >> 18) & 0x3F) as usize] as char);
        out.push(TABLE[((triple >> 12) & 0x3F) as usize] as char);
        if chunk.len() > 1 {
            out.push(TABLE[((triple >> 6) & 0x3F) as usize] as char);
        } else {
            out.push('=');
        }
        if chunk.len() > 2 {
            out.push(TABLE[(triple & 0x3F) as usize] as char);
        } else {
            out.push('=');
        }
    }
    out
}

pub fn escape_js(s: &str) -> String {
    s.replace('\\', "\\\\").replace('"', "\\\"").replace('\n', " ")
}

pub fn pack_f32_vec3(pts: &[DVec3]) -> String {
    let mut bytes = Vec::with_capacity(pts.len() * 12);
    for p in pts {
        bytes.extend_from_slice(&(p.x as f32).to_le_bytes());
        bytes.extend_from_slice(&(p.y as f32).to_le_bytes());
        bytes.extend_from_slice(&(p.z as f32).to_le_bytes());
    }
    base64_encode(&bytes)
}

pub fn pack_f32_kh(kh: &[(f32, f32)]) -> String {
    let mut bytes = Vec::with_capacity(kh.len() * 8);
    for &(k, h) in kh {
        bytes.extend_from_slice(&k.to_le_bytes());
        bytes.extend_from_slice(&h.to_le_bytes());
    }
    base64_encode(&bytes)
}

pub fn pack_u32_tris(tris: &[[u32; 3]]) -> String {
    let mut bytes = Vec::with_capacity(tris.len() * 12);
    for &[a, b, c] in tris {
        bytes.extend_from_slice(&a.to_le_bytes());
        bytes.extend_from_slice(&b.to_le_bytes());
        bytes.extend_from_slice(&c.to_le_bytes());
    }
    base64_encode(&bytes)
}

pub fn pack_cage_lines(lines: &[[DVec3; 2]]) -> String {
    let mut bytes = Vec::with_capacity(lines.len() * 24);
    for &[a, b] in lines {
        for p in [a, b] {
            bytes.extend_from_slice(&(p.x as f32).to_le_bytes());
            bytes.extend_from_slice(&(p.y as f32).to_le_bytes());
            bytes.extend_from_slice(&(p.z as f32).to_le_bytes());
        }
    }
    base64_encode(&bytes)
}

/// Generates a **self-contained, offline-ready HTML5 + WebGL2 Interactive Class-A CAD Visual Inspector**
/// embedding all provided `ViewerModel`s and optional centerline `CurvatureCombSample`s.
///
/// Open directly in any modern browser (`file://...`) with zero external dependencies or HTTP servers.
/// Features real-time Zebra reflection stripes, studio clearcoat metallic shading, Gaussian (`K`) &
/// Mean (`H`) curvature heatmaps, normal visualization, wireframe & CV control-cage overlays,
/// curvature comb SVG telemetry, and smooth orbit/pan/zoom camera controls.
pub fn generate_class_a_webgl_inspector(
    models: &[ViewerModel],
    comb: &[CurvatureCombSample],
) -> String {
    let mut models_js = String::from("const MODELS = [\n");
    for m in models {
        let pos_b64 = pack_f32_vec3(&m.positions);
        let nrm_b64 = pack_f32_vec3(&m.normals);
        let kh_b64 = pack_f32_kh(&m.curvatures_kh);
        let idx_b64 = pack_u32_tris(&m.triangles);
        let cage_b64 = pack_cage_lines(&m.control_cage_lines);
        let _ = writeln!(
            models_js,
            "  {{ id:\"{}\", title:\"{}\", badge:\"{}\", subtitle:\"{}\", verts:{}, tris:{}, pos:\"{}\", nrm:\"{}\", kh:\"{}\", idx:\"{}\", cage:\"{}\" }},",
            escape_js(&m.id),
            escape_js(&m.title),
            escape_js(&m.badge),
            escape_js(&m.subtitle),
            m.positions.len(),
            m.triangles.len(),
            pos_b64,
            nrm_b64,
            kh_b64,
            idx_b64,
            cage_b64
        );
    }
    models_js.push_str("];\n");

    let mut comb_js = String::from("const COMB = [");
    for (i, s) in comb.iter().enumerate() {
        if i > 0 {
            comb_js.push(',');
        }
        let _ = write!(
            comb_js,
            "[{:.4},{:.6},{:.6},{:.6}]",
            s.t, s.curvature, s.torsion, s.curvature_rate_ds
        );
    }
    comb_js.push_str("];\n");

    format!(
        r##"<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="utf-8" />
<meta name="viewport" content="width=device-width, initial-scale=1.0" />
<title>Aether Kernel — Class-A WebGL2 Visual Inspector</title>
<style>
  :root {{
    --bg: #0b0e14; --panel: #131823; --border: #252e42;
    --text: #e6edf7; --muted: #8b9bb8; --accent: #38bdf8; --gold: #f59e0b;
  }}
  * {{ box-sizing: border-box; margin: 0; padding: 0; }}
  body {{
    background: var(--bg); color: var(--text);
    font-family: -apple-system, BlinkMacSystemFont, "Segoe UI", Roboto, sans-serif;
    display: flex; height: 100vh; overflow: hidden;
  }}
  aside {{
    width: 340px; background: var(--panel); border-right: 1px solid var(--border);
    display: flex; flex-direction: column; overflow-y: auto; padding: 16px; gap: 14px;
  }}
  h1 {{ font-size: 16px; letter-spacing: 0.4px; display: flex; align-items: center; gap: 8px; }}
  .pill {{ font-size: 10px; padding: 2px 7px; border-radius: 999px; background: #1e293b; color: var(--accent); border: 1px solid #2b3c58; }}
  .section-title {{ font-size: 11px; text-transform: uppercase; letter-spacing: 0.9px; color: var(--muted); margin-bottom: 6px; }}
  .model-list {{ display: flex; flex-direction: column; gap: 6px; max-height: 290px; overflow-y: auto; padding-right: 4px; }}
  .model-btn {{
    text-align: left; background: #182030; border: 1px solid var(--border); color: var(--text);
    border-radius: 8px; padding: 8px 10px; cursor: pointer; transition: 0.12s;
  }}
  .model-btn:hover {{ border-color: var(--accent); }}
  .model-btn.active {{ border-color: var(--accent); background: #1a2942; box-shadow: 0 0 0 1px var(--accent) inset; }}
  .model-head {{ display: flex; justify-content: space-between; align-items: center; font-size: 12.5px; font-weight: 600; }}
  .model-sub {{ font-size: 11px; color: var(--muted); margin-top: 2px; }}
  .shader-grid {{ display: grid; grid-template-columns: 1fr 1fr; gap: 6px; }}
  .shader-btn {{
    background: #182030; border: 1px solid var(--border); color: var(--text);
    padding: 7px 8px; border-radius: 7px; font-size: 12px; cursor: pointer;
  }}
  .shader-btn.active {{ background: var(--accent); color: #061320; font-weight: 700; border-color: var(--accent); }}
  .ctrl {{ display: flex; flex-direction: column; gap: 4px; font-size: 12px; }}
  .ctrl-row {{ display: flex; justify-content: space-between; align-items: center; }}
  input[type=range] {{ width: 100%; accent-color: var(--accent); }}
  label.toggle {{ display: flex; align-items: center; gap: 8px; font-size: 12px; cursor: pointer; }}
  .comb-box {{ background: #0e131d; border: 1px solid var(--border); border-radius: 8px; padding: 8px; }}
  main {{ flex: 1; position: relative; }}
  canvas {{ width: 100%; height: 100%; display: block; cursor: grab; }}
  canvas:active {{ cursor: grabbing; }}
  .hud {{
    position: absolute; top: 14px; left: 16px; pointer-events: none;
    background: rgba(13, 18, 28, 0.82); backdrop-filter: blur(8px);
    border: 1px solid var(--border); border-radius: 10px; padding: 10px 14px; font-size: 12px;
  }}
  .hud-title {{ font-weight: 700; font-size: 14px; color: var(--text); }}
  .hud-meta {{ color: var(--muted); margin-top: 3px; font-family: ui-monospace, Consolas, monospace; font-size: 11px; }}
  .help {{
    position: absolute; bottom: 12px; right: 14px; pointer-events: none;
    background: rgba(13, 18, 28, 0.72); border: 1px solid var(--border);
    border-radius: 8px; padding: 6px 10px; font-size: 11px; color: var(--muted);
  }}
</style>
</head>
<body>
<aside>
  <div>
    <h1>Aether Kernel <span class="pill">Class-A WebGL2</span></h1>
    <p style="font-size:11.5px;color:var(--muted);margin-top:4px;">Pure-Rust Geometric Kernel Diagnostic Studio</p>
  </div>

  <div>
    <div class="section-title">Benchmark Models</div>
    <div class="model-list" id="modelList"></div>
  </div>

  <div>
    <div class="section-title">Diagnostic Shader Mode</div>
    <div class="shader-grid" id="shaderGrid">
      <button class="shader-btn active" data-mode="0">Zebra Stripes</button>
      <button class="shader-btn" data-mode="1">Clearcoat PBR</button>
      <button class="shader-btn" data-mode="2">Gaussian K</button>
      <button class="shader-btn" data-mode="3">Mean H</button>
      <button class="shader-btn" data-mode="4">Normals RGB</button>
      <button class="shader-btn" data-mode="5">Studio Clay</button>
    </div>
  </div>

  <div style="display:flex;flex-direction:column;gap:8px;">
    <div class="ctrl">
      <div class="ctrl-row"><span>Zebra Stripe Density</span><span id="zebraVal">14</span></div>
      <input type="range" id="zebraFreq" min="4" max="36" step="1" value="14" />
    </div>
    <div class="ctrl">
      <div class="ctrl-row"><span>Zebra Orientation</span><span id="zebraAxisVal">Horizontal</span></div>
      <input type="range" id="zebraAxis" min="0" max="2" step="1" value="0" />
    </div>
    <div class="ctrl">
      <div class="ctrl-row"><span>Curvature Gain</span><span id="curvVal">2.5x</span></div>
      <input type="range" id="curvGain" min="0.2" max="12.0" step="0.1" value="2.5" />
    </div>
    <label class="toggle"><input type="checkbox" id="wireToggle" /> Overlay Wireframe Mesh</label>
    <label class="toggle"><input type="checkbox" id="cageToggle" checked /> Overlay Class-A CV Control Cage</label>
    <label class="toggle"><input type="checkbox" id="spinToggle" /> Slow Turntable Spin</label>
  </div>

  <div class="comb-box">
    <div class="section-title" style="margin-bottom:4px;">G3 Fender Centerline Comb (κ &amp; dκ/ds)</div>
    <svg id="combSvg" viewBox="0 0 300 84" width="100%" height="84"></svg>
  </div>
</aside>

<main>
  <canvas id="glCanvas"></canvas>
  <div class="hud">
    <div class="hud-title" id="hudTitle">—</div>
    <div class="hud-meta" id="hudMeta">—</div>
  </div>
  <div class="help">Left-Drag: Orbit &nbsp;|&nbsp; Right/Shift-Drag: Pan &nbsp;|&nbsp; Wheel: Zoom &nbsp;|&nbsp; R: Reset</div>
</main>

<script>
{models_js}
{comb_js}

function decodeB64(b64) {{
  if (!b64) return new Uint8Array(0);
  const bin = atob(b64);
  const out = new Uint8Array(bin.length);
  for (let i = 0; i < bin.length; i++) out[i] = bin.charCodeAt(i);
  return out;
}}

const canvas = document.getElementById('glCanvas');
const gl = canvas.getContext('webgl2', {{ antialias: true, preserveDrawingBuffer: false }});
if (!gl) {{ alert('WebGL2 is required for Aether Class-A Visual Inspector.'); }}

const VS_SURF = `#version 300 es
layout(location=0) in vec3 aPos;
layout(location=1) in vec3 aNrm;
layout(location=2) in vec2 aKH;
uniform mat4 uMVP;
uniform mat4 uModel;
out vec3 vWorldPos;
out vec3 vNormal;
out vec2 vKH;
void main() {{
  vec4 wp = uModel * vec4(aPos, 1.0);
  vWorldPos = wp.xyz;
  vNormal = normalize(mat3(uModel) * aNrm);
  vKH = aKH;
  gl_Position = uMVP * vec4(aPos, 1.0);
}}`;

const FS_SURF = `#version 300 es
precision highp float;
in vec3 vWorldPos;
in vec3 vNormal;
in vec2 vKH;
uniform vec3 uCamPos;
uniform int uMode;
uniform float uZebraFreq;
uniform int uZebraAxis;
uniform float uCurvGain;
out vec4 fragColor;

vec3 turboDiverging(float v) {{
  float t = clamp(v * 0.5 + 0.5, 0.0, 1.0);
  vec3 c0 = vec3(0.08, 0.25, 0.85);
  vec3 c1 = vec3(0.05, 0.78, 0.82);
  vec3 c2 = vec3(0.18, 0.82, 0.35);
  vec3 c3 = vec3(0.98, 0.82, 0.14);
  vec3 c4 = vec3(0.90, 0.16, 0.14);
  if (t < 0.25) return mix(c0, c1, t * 4.0);
  if (t < 0.50) return mix(c1, c2, (t - 0.25) * 4.0);
  if (t < 0.75) return mix(c2, c3, (t - 0.50) * 4.0);
  return mix(c3, c4, (t - 0.75) * 4.0);
}}

void main() {{
  vec3 N = normalize(gl_FrontFacing ? vNormal : -vNormal);
  vec3 V = normalize(uCamPos - vWorldPos);
  vec3 L1 = normalize(vec3(0.6, 0.8, 0.9));
  vec3 L2 = normalize(vec3(-0.7, -0.4, 0.5));
  float diff = max(dot(N, L1), 0.0) * 0.72 + max(dot(N, L2), 0.0) * 0.28 + 0.16;

  if (uMode == 0) {{
    // Exact angularly-uniform Class-A Zebra reflection stripes
    vec3 R = reflect(-V, N);
    vec3 axis = uZebraAxis == 0 ? vec3(0.0, 0.0, 1.0)
              : uZebraAxis == 1 ? vec3(1.0, 0.0, 0.0)
              : normalize(vec3(1.0, 1.0, 1.0));
    float theta = acos(clamp(dot(normalize(R), axis), -1.0, 1.0));
    float phase = theta * uZebraFreq;
    float s = sin(phase);
    float aa = max(fwidth(s), 0.02);
    float band = smoothstep(-aa, aa, s);
    vec3 col = mix(vec3(0.06, 0.07, 0.10), vec3(0.95, 0.97, 1.0), band);
    col *= (0.86 + 0.14 * diff);
    fragColor = vec4(col, 1.0);
  }} else if (uMode == 1) {{
    // Studio Clearcoat Metallic Paint (Alias / Automotive Class-A)
    vec3 base = vec3(0.08, 0.24, 0.48);
    vec3 H1 = normalize(L1 + V);
    vec3 H2 = normalize(L2 + V);
    float specBase = pow(max(dot(N, H1), 0.0), 28.0) * 0.55;
    float clearcoat = pow(max(dot(N, H1), 0.0), 160.0) * 0.95 + pow(max(dot(N, H2), 0.0), 90.0) * 0.35;
    float fresnel = pow(1.0 - max(dot(N, V), 0.0), 3.5);
    vec3 col = base * diff + vec3(0.35, 0.65, 1.0) * specBase + vec3(1.0) * clearcoat + vec3(0.25, 0.45, 0.75) * fresnel * 0.65;
    fragColor = vec4(col, 1.0);
  }} else if (uMode == 2) {{
    vec3 col = turboDiverging(vKH.x * uCurvGain * 4.0) * (0.65 + 0.35 * diff);
    fragColor = vec4(col, 1.0);
  }} else if (uMode == 3) {{
    vec3 col = turboDiverging(vKH.y * uCurvGain * 1.5) * (0.65 + 0.35 * diff);
    fragColor = vec4(col, 1.0);
  }} else if (uMode == 4) {{
    fragColor = vec4(N * 0.5 + 0.5, 1.0);
  }} else {{
    vec3 clay = vec3(0.76, 0.74, 0.70) * diff + vec3(0.18) * pow(max(dot(N, normalize(L1 + V)), 0.0), 24.0);
    fragColor = vec4(clay, 1.0);
  }}
}}`;

const VS_LINE = `#version 300 es
layout(location=0) in vec3 aPos;
uniform mat4 uMVP;
void main() {{ gl_Position = uMVP * vec4(aPos, 1.0); }}`;

const FS_LINE = `#version 300 es
precision highp float;
uniform vec4 uColor;
out vec4 fragColor;
void main() {{ fragColor = uColor; }}`;

function compileProgram(vsSrc, fsSrc) {{
  const vs = gl.createShader(gl.VERTEX_SHADER);
  gl.shaderSource(vs, vsSrc); gl.compileShader(vs);
  const fs = gl.createShader(gl.FRAGMENT_SHADER);
  gl.shaderSource(fs, fsSrc); gl.compileShader(fs);
  const p = gl.createProgram();
  gl.attachShader(p, vs); gl.attachShader(p, fs); gl.linkProgram(p);
  return p;
}}

const progSurf = compileProgram(VS_SURF, FS_SURF);
const progLine = compileProgram(VS_LINE, FS_LINE);

function mat4Mul(a, b) {{
  const o = new Float32Array(16);
  for (let c = 0; c < 4; c++)
    for (let r = 0; r < 4; r++)
      o[c*4+r] = a[r]*b[c*4] + a[4+r]*b[c*4+1] + a[8+r]*b[c*4+2] + a[12+r]*b[c*4+3];
  return o;
}}
function mat4Persp(fovy, aspect, near, far) {{
  const f = 1.0 / Math.tan(fovy * 0.5), nf = 1.0 / (near - far);
  return new Float32Array([f/aspect,0,0,0, 0,f,0,0, 0,0,(far+near)*nf,-1, 0,0,2*far*near*nf,0]);
}}
function mat4LookAt(eye, ctr, up) {{
  let zx = eye[0]-ctr[0], zy = eye[1]-ctr[1], zz = eye[2]-ctr[2];
  let zl = Math.hypot(zx,zy,zz) || 1; zx/=zl; zy/=zl; zz/=zl;
  let xx = up[1]*zz - up[2]*zy, xy = up[2]*zx - up[0]*zz, xz = up[0]*zy - up[1]*zx;
  let xl = Math.hypot(xx,xy,xz) || 1; xx/=xl; xy/=xl; xz/=xl;
  let yx = zy*xz - zz*xy, yy = zz*xx - zx*xz, yz = zx*xy - zy*xx;
  return new Float32Array([
    xx,yx,zx,0, xy,yy,zy,0, xz,yz,zz,0,
    -(xx*eye[0]+xy*eye[1]+xz*eye[2]),
    -(yx*eye[0]+yy*eye[1]+yz*eye[2]),
    -(zx*eye[0]+zy*eye[1]+zz*eye[2]), 1
  ]);
}}
function mat4Identity() {{ return new Float32Array([1,0,0,0, 0,1,0,0, 0,0,1,0, 0,0,0,1]); }}

let activeGpu = null;
let cam = {{ yaw: 0.65, pitch: 0.45, dist: 10, target: [0,0,0], radius: 4 }};
let mode = 0;

function loadModel(idx) {{
  const m = MODELS[idx];
  const pos = new Float32Array(decodeB64(m.pos).buffer);
  const nrm = new Float32Array(decodeB64(m.nrm).buffer);
  const kh  = new Float32Array(decodeB64(m.kh).buffer);
  const tri = new Uint32Array(decodeB64(m.idx).buffer);
  const cage = new Float32Array(decodeB64(m.cage).buffer);

  // Bounding sphere for automatic camera framing
  let min=[1e9,1e9,1e9], max=[-1e9,-1e9,-1e9];
  for (let i=0; i<pos.length; i+=3) {{
    for (let k=0; k<3; k++) {{ min[k]=Math.min(min[k],pos[i+k]); max[k]=Math.max(max[k],pos[i+k]); }}
  }}
  const ctr = [(min[0]+max[0])*0.5, (min[1]+max[1])*0.5, (min[2]+max[2])*0.5];
  const rad = Math.max(Math.hypot(max[0]-min[0], max[1]-min[1], max[2]-min[2])*0.5, 0.5);
  cam.target = ctr; cam.radius = rad; cam.dist = rad * 2.55;

  // Wireframe edges from triangle indices
  const wire = new Uint32Array(tri.length * 2);
  for (let i=0, w=0; i<tri.length; i+=3) {{
    wire[w++]=tri[i]; wire[w++]=tri[i+1];
    wire[w++]=tri[i+1]; wire[w++]=tri[i+2];
    wire[w++]=tri[i+2]; wire[w++]=tri[i];
  }}

  const vao = gl.createVertexArray();
  gl.bindVertexArray(vao);
  const bindAttr = (loc, data, size) => {{
    const b = gl.createBuffer();
    gl.bindBuffer(gl.ARRAY_BUFFER, b);
    gl.bufferData(gl.ARRAY_BUFFER, data, gl.STATIC_DRAW);
    gl.enableVertexAttribArray(loc);
    gl.vertexAttribPointer(loc, size, gl.FLOAT, false, 0, 0);
  }};
  bindAttr(0, pos, 3); bindAttr(1, nrm, 3); bindAttr(2, kh, 2);
  const ibo = gl.createBuffer();
  gl.bindBuffer(gl.ELEMENT_ARRAY_BUFFER, ibo);
  gl.bufferData(gl.ELEMENT_ARRAY_BUFFER, tri, gl.STATIC_DRAW);

  const wireIbo = gl.createBuffer();
  gl.bindBuffer(gl.ELEMENT_ARRAY_BUFFER, wireIbo);
  gl.bufferData(gl.ELEMENT_ARRAY_BUFFER, wire, gl.STATIC_DRAW);

  const cageVao = gl.createVertexArray();
  gl.bindVertexArray(cageVao);
  const cageBuf = gl.createBuffer();
  gl.bindBuffer(gl.ARRAY_BUFFER, cageBuf);
  gl.bufferData(gl.ARRAY_BUFFER, cage, gl.STATIC_DRAW);
  gl.enableVertexAttribArray(0);
  gl.vertexAttribPointer(0, 3, gl.FLOAT, false, 0, 0);

  activeGpu = {{ m, vao, ibo, triCount: tri.length, wireIbo, wireCount: wire.length, cageVao, cageVerts: cage.length / 3 }};
  document.getElementById('hudTitle').textContent = `${{m.title}}  [${{m.badge}}]`;
  document.getElementById('hudMeta').textContent = `${{m.subtitle}}  |  ${{m.verts.toLocaleString()}} verts  |  ${{m.tris.toLocaleString()}} tris`;
  document.querySelectorAll('.model-btn').forEach((b, i) => b.classList.toggle('active', i === idx));
}}

// Build sidebar model list
const listEl = document.getElementById('modelList');
MODELS.forEach((m, i) => {{
  const btn = document.createElement('button');
  btn.className = 'model-btn' + (i === 0 ? ' active' : '');
  btn.innerHTML = `<div class="model-head"><span>${{m.title}}</span><span class="pill">${{m.badge}}</span></div><div class="model-sub">${{m.subtitle}}</div>`;
  btn.onclick = () => loadModel(i);
  listEl.appendChild(btn);
}});

// Shader mode buttons & sliders
document.querySelectorAll('.shader-btn').forEach(btn => {{
  btn.onclick = () => {{
    mode = parseInt(btn.dataset.mode, 10);
    document.querySelectorAll('.shader-btn').forEach(b => b.classList.toggle('active', b === btn));
  }};
}});
const zebraFreqEl = document.getElementById('zebraFreq');
const zebraAxisEl = document.getElementById('zebraAxis');
const curvGainEl  = document.getElementById('curvGain');
const axisNames = ['Horizontal', 'Vertical', 'Diagonal'];
zebraFreqEl.oninput = () => document.getElementById('zebraVal').textContent = zebraFreqEl.value;
zebraAxisEl.oninput = () => document.getElementById('zebraAxisVal').textContent = axisNames[zebraAxisEl.value];
curvGainEl.oninput  = () => document.getElementById('curvVal').textContent = parseFloat(curvGainEl.value).toFixed(1) + 'x';

// Render Curvature Comb SVG plot
if (COMB.length > 1) {{
  const svg = document.getElementById('combSvg');
  let maxK = 1e-6;
  COMB.forEach(s => maxK = Math.max(maxK, Math.abs(s[1])));
  let pathK = '', hair = '';
  COMB.forEach((s, i) => {{
    const x = 10 + s[0] * 280;
    const y = 74 - (Math.abs(s[1]) / maxK) * 60;
    pathK += (i === 0 ? 'M' : 'L') + x.toFixed(1) + ',' + y.toFixed(1);
    if (i % 2 === 0) hair += `<line x1="${{x.toFixed(1)}}" y1="74" x2="${{x.toFixed(1)}}" y2="${{y.toFixed(1)}}" stroke="#38bdf8" stroke-opacity="0.35" stroke-width="1"/>`;
  }});
  svg.innerHTML = `<line x1="10" y1="74" x2="290" y2="74" stroke="#334155" stroke-width="1"/>${{hair}}<path d="${{pathK}}" fill="none" stroke="#38bdf8" stroke-width="2"/>`;
}}

// Orbit / Pan / Zoom pointer controls
let drag = null;
canvas.oncontextmenu = e => e.preventDefault();
canvas.onmousedown = e => {{ drag = {{ x: e.clientX, y: e.clientY, pan: e.button === 2 || e.shiftKey }}; }};
window.onmouseup = () => drag = null;
window.onmousemove = e => {{
  if (!drag) return;
  const dx = e.clientX - drag.x, dy = e.clientY - drag.y;
  drag.x = e.clientX; drag.y = e.clientY;
  if (drag.pan) {{
    const s = cam.dist * 0.0018;
    const sy = Math.sin(cam.yaw), cy = Math.cos(cam.yaw);
    cam.target[0] -= (dx * (-sy)) * s;
    cam.target[1] -= (dx * cy) * s;
    cam.target[2] += dy * s;
  }} else {{
    cam.yaw -= dx * 0.007;
    cam.pitch = Math.max(-1.52, Math.min(1.52, cam.pitch + dy * 0.007));
  }}
}};
canvas.onwheel = e => {{
  e.preventDefault();
  cam.dist = Math.max(cam.radius * 0.35, Math.min(cam.radius * 12.0, cam.dist * Math.exp(e.deltaY * 0.001)));
}};
window.onkeydown = e => {{ if (e.key === 'r' || e.key === 'R') {{ cam.yaw = 0.65; cam.pitch = 0.45; cam.dist = cam.radius * 2.55; }} }};

function render() {{
  const dpr = window.devicePixelRatio || 1;
  const w = Math.floor(canvas.clientWidth * dpr), h = Math.floor(canvas.clientHeight * dpr);
  if (canvas.width !== w || canvas.height !== h) {{ canvas.width = w; canvas.height = h; }}
  gl.viewport(0, 0, w, h);
  gl.clearColor(0.043, 0.055, 0.078, 1.0);
  gl.clear(gl.COLOR_BUFFER_BIT | gl.DEPTH_BUFFER_BIT);
  gl.enable(gl.DEPTH_TEST);

  if (document.getElementById('spinToggle').checked) cam.yaw += 0.006;

  if (activeGpu) {{
    const eye = [
      cam.target[0] + cam.dist * Math.cos(cam.pitch) * Math.cos(cam.yaw),
      cam.target[1] + cam.dist * Math.cos(cam.pitch) * Math.sin(cam.yaw),
      cam.target[2] + cam.dist * Math.sin(cam.pitch)
    ];
    const proj = mat4Persp(0.75, w / Math.max(h, 1), cam.radius * 0.02, cam.radius * 40.0);
    const view = mat4LookAt(eye, cam.target, [0, 0, 1]);
    const mvp = mat4Mul(proj, view);
    const model = mat4Identity();

    gl.useProgram(progSurf);
    gl.uniformMatrix4fv(gl.getUniformLocation(progSurf, 'uMVP'), false, mvp);
    gl.uniformMatrix4fv(gl.getUniformLocation(progSurf, 'uModel'), false, model);
    gl.uniform3fv(gl.getUniformLocation(progSurf, 'uCamPos'), eye);
    gl.uniform1i(gl.getUniformLocation(progSurf, 'uMode'), mode);
    gl.uniform1f(gl.getUniformLocation(progSurf, 'uZebraFreq'), parseFloat(zebraFreqEl.value));
    gl.uniform1i(gl.getUniformLocation(progSurf, 'uZebraAxis'), parseInt(zebraAxisEl.value, 10));
    gl.uniform1f(gl.getUniformLocation(progSurf, 'uCurvGain'), parseFloat(curvGainEl.value));

    gl.bindVertexArray(activeGpu.vao);
    gl.bindBuffer(gl.ELEMENT_ARRAY_BUFFER, activeGpu.ibo);
    gl.enable(gl.POLYGON_OFFSET_FILL);
    gl.polygonOffset(1.0, 1.0);
    gl.drawElements(gl.TRIANGLES, activeGpu.triCount, gl.UNSIGNED_INT, 0);
    gl.disable(gl.POLYGON_OFFSET_FILL);

    if (document.getElementById('wireToggle').checked) {{
      gl.useProgram(progLine);
      gl.uniformMatrix4fv(gl.getUniformLocation(progLine, 'uMVP'), false, mvp);
      gl.uniform4f(gl.getUniformLocation(progLine, 'uColor'), 0.08, 0.12, 0.20, 0.75);
      gl.bindBuffer(gl.ELEMENT_ARRAY_BUFFER, activeGpu.wireIbo);
      gl.drawElements(gl.LINES, activeGpu.wireCount, gl.UNSIGNED_INT, 0);
    }}

    if (document.getElementById('cageToggle').checked && activeGpu.cageVerts > 0) {{
      gl.useProgram(progLine);
      gl.uniformMatrix4fv(gl.getUniformLocation(progLine, 'uMVP'), false, mvp);
      gl.uniform4f(gl.getUniformLocation(progLine, 'uColor'), 0.96, 0.65, 0.12, 1.0);
      gl.bindVertexArray(activeGpu.cageVao);
      gl.drawArrays(gl.LINES, 0, activeGpu.cageVerts);
    }}
  }}
  requestAnimationFrame(render);
}}

if (MODELS.length > 0) loadModel(0);
requestAnimationFrame(render);
</script>
</body>
</html>
"##
    )
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn base64_encoder_matches_rfc4648_vectors() {
        assert_eq!(base64_encode(b""), "");
        assert_eq!(base64_encode(b"f"), "Zg==");
        assert_eq!(base64_encode(b"fo"), "Zm8=");
        assert_eq!(base64_encode(b"foo"), "Zm9v");
        assert_eq!(base64_encode(b"foobar"), "Zm9vYmFy");
    }

    #[test]
    fn webgl_inspector_html_embeds_models_and_shaders_cleanly() {
        let m = ViewerModel::from_indexed_mesh(
            "tri",
            "Test Triangle",
            "G3",
            "Unit test patch",
            vec![DVec3::ZERO, DVec3::X, DVec3::Y],
            vec![DVec3::Z; 3],
            vec![[0, 1, 2]],
        );
        let html = generate_class_a_webgl_inspector(&[m], &[]);
        assert!(html.starts_with("<!DOCTYPE html>"));
        assert!(html.contains("#version 300 es"));
        assert!(html.contains("Test Triangle"));
        assert!(html.contains("Zebra Stripes"));
        assert!(html.contains("Clearcoat PBR"));
        assert!(html.contains("Gaussian K"));
    }
}
