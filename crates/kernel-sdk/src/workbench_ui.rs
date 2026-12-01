/// Returns the self-contained HTML5 + WebGL2 **Live Interactive Aether CAD Workbench** frontend
/// served at `GET /` by `kernel_sdk::serve_workbench`.
pub fn workbench_html() -> &'static str {
    r##"<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="utf-8" />
<meta name="viewport" content="width=device-width, initial-scale=1.0" />
<title>Aether Kernel — Live Interactive CAD Studio Workbench</title>
<style>
  :root {
    --bg: #0a0d14; --panel: #111622; --card: #171e2e; --border: #242f46;
    --text: #e6edf7; --muted: #8a9bb8; --accent: #38bdf8; --green: #22c55e; --gold: #f59e0b;
  }
  * { box-sizing: border-box; margin: 0; padding: 0; }
  body {
    background: var(--bg); color: var(--text);
    font-family: -apple-system, BlinkMacSystemFont, "Segoe UI", Roboto, sans-serif;
    display: flex; height: 100vh; overflow: hidden;
  }
  aside {
    width: 370px; background: var(--panel); border-right: 1px solid var(--border);
    display: flex; flex-direction: column; overflow-y: auto; padding: 14px; gap: 12px;
  }
  h1 { font-size: 16px; display: flex; align-items: center; justify-content: space-between; }
  .pill { font-size: 10px; padding: 2px 8px; border-radius: 999px; background: #14283d; color: var(--accent); border: 1px solid #264d73; }
  .pill.live { background: #102a1d; color: var(--green); border-color: #1f5c3a; }
  .sec-title { font-size: 10.5px; text-transform: uppercase; letter-spacing: 0.9px; color: var(--muted); margin-bottom: 6px; font-weight: 600; }
  .tabs { display: grid; grid-template-columns: repeat(6, 1fr); gap: 4px; }
  .tab {
    background: var(--card); border: 1px solid var(--border); color: var(--muted);
    padding: 7px 4px; border-radius: 7px; font-size: 11px; font-weight: 600; cursor: pointer; text-align: center;
  }
  .tab.active { background: var(--accent); color: #051320; border-color: var(--accent); }
  .card { background: var(--card); border: 1px solid var(--border); border-radius: 9px; padding: 10px; display: flex; flex-direction: column; gap: 8px; }
  .ctrl { display: flex; flex-direction: column; gap: 3px; font-size: 12px; }
  .ctrl-row { display: flex; justify-content: space-between; align-items: center; }
  .val { font-family: ui-monospace, Consolas, monospace; color: var(--accent); font-size: 11.5px; }
  input[type=range] { width: 100%; accent-color: var(--accent); cursor: pointer; }
  select {
    background: #0d121d; color: var(--text); border: 1px solid var(--border);
    border-radius: 6px; padding: 5px 8px; font-size: 12px; width: 100%;
  }
  .seg-row { display: grid; grid-template-columns: repeat(5, 1fr); gap: 4px; }
  .seg {
    background: #0d121d; border: 1px solid var(--border); color: var(--text);
    padding: 5px 0; border-radius: 6px; font-size: 11px; font-weight: 600; cursor: pointer;
  }
  .seg.active { background: var(--gold); color: #161005; border-color: var(--gold); }
  .shader-grid { display: grid; grid-template-columns: repeat(3, 1fr); gap: 5px; }
  .shader-btn {
    background: #0d121d; border: 1px solid var(--border); color: var(--text);
    padding: 6px 4px; border-radius: 6px; font-size: 11px; cursor: pointer;
  }
  .shader-btn.active { background: var(--accent); color: #061320; font-weight: 700; border-color: var(--accent); }
  label.toggle { display: flex; align-items: center; gap: 7px; font-size: 11.5px; cursor: pointer; }
  .metrics { display: grid; grid-template-columns: 1fr 1fr; gap: 5px; }
  .metric { background: #0d121d; border: 1px solid var(--border); border-radius: 6px; padding: 5px 8px; }
  .metric-k { font-size: 10px; color: var(--muted); }
  .metric-v { font-family: ui-monospace, Consolas, monospace; font-size: 12px; color: var(--text); margin-top: 1px; }
  .exports { display: grid; grid-template-columns: 1fr 1fr 1fr; gap: 6px; }
  .exp-btn {
    background: #17253b; border: 1px solid #2b4a78; color: var(--text);
    padding: 8px 4px; border-radius: 7px; font-size: 11px; font-weight: 600;
    cursor: pointer; text-align: center; text-decoration: none; display: block;
  }
  .exp-btn:hover { background: #1e3557; border-color: var(--accent); }
  .exp-btn.disabled { opacity: 0.4; pointer-events: none; }
  main { flex: 1; position: relative; }
  canvas { width: 100%; height: 100%; display: block; cursor: grab; }
  canvas:active { cursor: grabbing; }
  .hud {
    position: absolute; top: 14px; left: 16px; pointer-events: none;
    background: rgba(11, 15, 24, 0.85); backdrop-filter: blur(8px);
    border: 1px solid var(--border); border-radius: 10px; padding: 10px 14px;
  }
  .hud-title { font-weight: 700; font-size: 14px; display: flex; align-items: center; gap: 8px; }
  .hud-meta { color: var(--muted); margin-top: 3px; font-family: ui-monospace, Consolas, monospace; font-size: 11px; }
  .help {
    position: absolute; bottom: 12px; right: 14px; pointer-events: none;
    background: rgba(11, 15, 24, 0.75); border: 1px solid var(--border);
    border-radius: 8px; padding: 6px 10px; font-size: 11px; color: var(--muted);
  }
</style>
</head>
<body>
<aside>
  <div>
    <h1>Aether CAD Workbench <span class="pill live" id="liveBadge">LIVE RUST</span></h1>
    <p style="font-size:11px;color:var(--muted);margin-top:3px;">Zero-Dep Pure-Rust Kernel &bull; Real-Time Parametric Recompute</p>
  </div>

  <div>
    <div class="sec-title">Modeling Studio</div>
    <div class="tabs" id="studioTabs">
      <button class="tab active" data-studio="class_a">Class-A</button>
      <button class="tab" data-studio="brep">B-Rep</button>
      <button class="tab" data-studio="fillet">Fillet</button>
      <button class="tab" data-studio="subd">SubD</button>
      <button class="tab" data-studio="sdf">SDF</button>
      <button class="tab" data-studio="sketch">Sketch</button>
    </div>
  </div>

  <div class="card" id="paramCard"></div>

  <div class="card">
    <div class="sec-title" style="margin-bottom:2px;">Live Kernel Diagnostics</div>
    <div class="metrics" id="metricsGrid"></div>
    <div id="combWrap" style="margin-top:4px;display:none;">
      <div class="sec-title" style="margin-bottom:3px;">Centerline Curvature Comb (κ)</div>
      <svg id="combSvg" viewBox="0 0 320 68" width="100%" height="68" style="background:#0b0f18;border-radius:6px;border:1px solid var(--border);"></svg>
    </div>
  </div>

  <div class="card">
    <div class="sec-title" style="margin-bottom:2px;">WebGL2 Diagnostic Shaders</div>
    <div class="shader-grid" id="shaderGrid">
      <button class="shader-btn active" data-mode="0">Zebra</button>
      <button class="shader-btn" data-mode="1">Clearcoat</button>
      <button class="shader-btn" data-mode="2">Gauss K</button>
      <button class="shader-btn" data-mode="3">Mean H</button>
      <button class="shader-btn" data-mode="4">Normals</button>
      <button class="shader-btn" data-mode="5">Clay</button>
    </div>
    <div class="ctrl">
      <div class="ctrl-row"><span>Zebra Density</span><span class="val" id="zebraVal">14</span></div>
      <input type="range" id="zebraFreq" min="4" max="36" step="1" value="14" />
    </div>
    <div class="ctrl">
      <div class="ctrl-row"><span>Zebra Axis</span><span class="val" id="zebraAxisVal">Horizontal</span></div>
      <input type="range" id="zebraAxis" min="0" max="2" step="1" value="0" />
    </div>
    <div class="ctrl">
      <div class="ctrl-row"><span>Curvature Gain</span><span class="val" id="curvVal">2.5x</span></div>
      <input type="range" id="curvGain" min="0.2" max="12.0" step="0.1" value="2.5" />
    </div>
    <div style="display:flex;gap:12px;flex-wrap:wrap;margin-top:2px;">
      <label class="toggle"><input type="checkbox" id="wireToggle" /> Wireframe</label>
      <label class="toggle"><input type="checkbox" id="cageToggle" checked /> CV Cage</label>
      <label class="toggle"><input type="checkbox" id="spinToggle" /> Spin</label>
    </div>
  </div>

  <div>
    <div class="sec-title">Export Exact CAD Geometry</div>
    <div class="exports">
      <a class="exp-btn" id="btnStep" href="/api/export/step" download>STEP AP242</a>
      <a class="exp-btn" id="btnGlb" href="/api/export/glb" download>glTF (.glb)</a>
      <a class="exp-btn" id="btnStl" href="/api/export/stl" download>Binary STL</a>
    </div>
  </div>
</aside>

<main>
  <canvas id="glCanvas"></canvas>
  <div class="hud">
    <div class="hud-title"><span id="hudTitle">Loading...</span> <span class="pill" id="hudBadge">—</span></div>
    <div class="hud-meta" id="hudMeta">Connecting to local Aether Rust kernel...</div>
  </div>
  <div class="help">Left-Drag: Orbit &nbsp;|&nbsp; Right/Shift-Drag: Pan &nbsp;|&nbsp; Wheel: Zoom &nbsp;|&nbsp; R: Reset Camera</div>
</main>

<script>
const STATE = {
  studio: 'class_a',
  class_a: { continuity: 'G3', crown_a: 0.35, crown_b: -0.80, cv_a: 0.0, cv_b: 0.0, fair: true },
  brep:    { shape: 'napkin', outer_r: 2.0, hole_r: 0.85, cdt_res: 20 },
  fillet:  { cyl_r: 1.5, fillet_r: 0.45, show_base: true },
  subd:    { topo: 'cube', valence: 5, levels: 2, stretch_z: 1.0, poly_mode: false },
  sdf:     { sdf_mode: 'dual_contour', box_h: 1.35, param: 0.72, blend_k: 0.0, res: 32 },
  sketch:  {
    sketch_mode: 'bracket', width: 6.0, height: 4.2, chamfer: 1.2, depth: 2.6,
    draft_deg: 4.0, wall_thickness: 0.38, enable_shell: true, enable_notch: true,
    base_r: 1.85, neck_r: 0.95, shaft_h: 4.2, sweep_deg: 300.0
  }
};

function renderControls() {
  const card = document.getElementById('paramCard');
  const s = STATE.studio;
  if (s === 'class_a') {
    const p = STATE.class_a;
    card.innerHTML = `
      <div class="sec-title" style="margin-bottom:0;">Class-A Seam Continuity &amp; CV Sculpting</div>
      <div class="seg-row">
        ${['RAW','G0','G1','G2','G3'].map(c => `<button class="seg ${p.continuity===c?'active':''}" data-c="${c}">${c}</button>`).join('')}
      </div>
      ${sliderHtml('crown_a', 'Primary Crown', p.crown_a, -2.0, 2.0, 0.05)}
      ${sliderHtml('crown_b', 'Secondary Crown', p.crown_b, -2.0, 2.0, 0.05)}
      ${sliderHtml('cv_a', 'Sculpt Primary CV (2,2) Z', p.cv_a, -1.2, 1.2, 0.05)}
      ${sliderHtml('cv_b', 'Sculpt Secondary CV (4,2) Z', p.cv_b, -1.2, 1.2, 0.05)}
      <label class="toggle"><input type="checkbox" id="chk_fair" ${p.fair?'checked':''}/> Thin-Plate Variational Interior Fairing</label>
    `;
    card.querySelectorAll('.seg').forEach(b => b.onclick = () => {
      p.continuity = b.dataset.c; renderControls(); triggerEval(false);
    });
    bindSlider('crown_a', v => p.crown_a = v);
    bindSlider('crown_b', v => p.crown_b = v);
    bindSlider('cv_a', v => p.cv_a = v);
    bindSlider('cv_b', v => p.cv_b = v);
    document.getElementById('chk_fair').onchange = e => { p.fair = e.target.checked; triggerEval(false); };
  } else if (s === 'brep') {
    const p = STATE.brep;
    card.innerHTML = `
      <div class="sec-title" style="margin-bottom:0;">Curved Trimmed-B-Rep Boolean Parameters</div>
      <select id="sel_shape">
        <option value="napkin" ${p.shape==='napkin'?'selected':''}>Sphere \\ Cylinder (Archimedes Napkin Ring)</option>
        <option value="drilled_box" ${p.shape==='drilled_box'?'selected':''}>Box \\ Cylinder (Drilled Block + CDT)</option>
      </select>
      ${sliderHtml('outer_r', 'Outer Radius / Half-Extent', p.outer_r, 1.3, 2.6, 0.05)}
      ${sliderHtml('hole_r', 'Bore Cylinder Radius', p.hole_r, 0.3, 1.2, 0.05)}
      ${sliderHtml('cdt_res', 'Conforming CDT Density', p.cdt_res, 12, 30, 2, true)}
    `;
    document.getElementById('sel_shape').onchange = e => { p.shape = e.target.value; triggerEval(true); };
    bindSlider('outer_r', v => p.outer_r = v);
    bindSlider('hole_r', v => p.hole_r = v);
    bindSlider('cdt_res', v => p.cdt_res = Math.round(v), true);
  } else if (s === 'fillet') {
    const p = STATE.fillet;
    card.innerHTML = `
      <div class="sec-title" style="margin-bottom:0;">Choi &amp; Ju Offset-SSI Rolling-Ball Fillet</div>
      ${sliderHtml('cyl_r', 'Boss Cylinder Radius', p.cyl_r, 0.8, 2.5, 0.05)}
      ${sliderHtml('fillet_r', 'Rolling-Ball Radius r', p.fillet_r, 0.15, 0.95, 0.05)}
      <label class="toggle"><input type="checkbox" id="chk_base" ${p.show_base?'checked':''}/> Show Upper Cylinder + CDT-Trimmed Base</label>
    `;
    bindSlider('cyl_r', v => p.cyl_r = v);
    bindSlider('fillet_r', v => p.fillet_r = v);
    document.getElementById('chk_base').onchange = e => { p.show_base = e.target.checked; triggerEval(false); };
  } else if (s === 'subd') {
    const p = STATE.subd;
    card.innerHTML = `
      <div class="sec-title" style="margin-bottom:0;">Arbitrary-Valence Catmull-Clark SubD</div>
      <select id="sel_topo">
        <option value="cube" ${p.topo==='cube'?'selected':''}>Cube Cage (Valence-3 Corners)</option>
        <option value="bipyramid" ${p.topo==='bipyramid'?'selected':''}>N-gonal Bipyramid (Arbitrary Valence Poles)</option>
      </select>
      ${p.topo==='bipyramid' ? sliderHtml('valence', 'Extraordinary Pole Valence', p.valence, 3, 8, 1, true) : ''}
      ${sliderHtml('levels', 'Subdivision Levels', p.levels, 0, 2, 1, true)}
      ${sliderHtml('stretch_z', 'Vertical Aspect Ratio', p.stretch_z, 0.5, 2.0, 0.05)}
      <label class="toggle"><input type="checkbox" id="chk_poly" ${p.poly_mode?'checked':''}/> Pure Polynomial Deg-5x5 Caps (STEP AP242)</label>
    `;
    document.getElementById('sel_topo').onchange = e => { p.topo = e.target.value; renderControls(); triggerEval(true); };
    if (p.topo === 'bipyramid') bindSlider('valence', v => p.valence = Math.round(v), true);
    bindSlider('levels', v => p.levels = Math.round(v), true);
    bindSlider('stretch_z', v => p.stretch_z = v);
    document.getElementById('chk_poly').onchange = e => { p.poly_mode = e.target.checked; triggerEval(false); };
  } else if (s === 'sdf') {
    const p = STATE.sdf;
    const isGyr = p.sdf_mode === 'gyroid';
    card.innerHTML = `
      <div class="sec-title" style="margin-bottom:0;">Hybrid SDF &amp; Sparse Octree Dual Contouring</div>
      <select id="sel_sdf">
        <option value="dual_contour" ${!isGyr?'selected':''}>Sharp Box \\ Cyl (Sparse Octree Dual Contouring)</option>
        <option value="gyroid" ${isGyr?'selected':''}>TPMS Gyroid Lattice Box (Marching Tetrahedra)</option>
      </select>
      ${sliderHtml('box_h', 'Box Half-Extent', p.box_h, 0.9, 1.7, 0.05)}
      ${isGyr
        ? sliderHtml('param', 'Gyroid Frequency ω', Math.max(1.2, p.param), 1.2, 3.4, 0.1)
        : sliderHtml('param', 'Bore Hole Radius', Math.min(1.1, p.param), 0.3, 1.1, 0.05)}
      ${sliderHtml('blend_k', 'Smooth CSG Fillet k (0 = Sharp)', p.blend_k, 0.0, 0.4, 0.02)}
      ${sliderHtml('res', 'Voxel Grid Resolution', p.res, 16, 48, 4, true)}
    `;
    document.getElementById('sel_sdf').onchange = e => {
      p.sdf_mode = e.target.value;
      p.param = p.sdf_mode === 'gyroid' ? 2.2 : 0.72;
      renderControls(); triggerEval(true);
    };
    bindSlider('box_h', v => p.box_h = v);
    bindSlider('param', v => p.param = v);
    bindSlider('blend_k', v => p.blend_k = v);
    bindSlider('res', v => p.res = Math.round(v), true);
  } else if (s === 'sketch') {
    const p = STATE.sketch;
    const isRev = p.sketch_mode === 'revolve';
    card.innerHTML = `
      <div class="sec-title" style="margin-bottom:0;">2D GCS Parametric Sketch &amp; Feature Tree</div>
      <select id="sel_sketch">
        <option value="bracket" ${!isRev?'selected':''}>Chamfered Bracket (GCS → Draft → TNP Shell → Notch)</option>
        <option value="revolve" ${isRev?'selected':''}>Stepped Shaft (Exact Rational NURBS Revolve)</option>
      </select>
      ${isRev ? `
        ${sliderHtml('base_r', 'Flange Outer Radius', p.base_r, 1.0, 2.8, 0.05)}
        ${sliderHtml('neck_r', 'Shaft Neck Radius', p.neck_r, 0.4, 1.5, 0.05)}
        ${sliderHtml('shaft_h', 'Total Axial Height', p.shaft_h, 2.2, 6.8, 0.1)}
        ${sliderHtml('sweep_deg', 'Revolution Sweep (°)', p.sweep_deg, 90, 360, 15, true)}
      ` : `
        ${sliderHtml('width', 'Sketch Width (GCS Dist)', p.width, 3.2, 10.0, 0.1)}
        ${sliderHtml('height', 'Sketch Height (GCS Dist)', p.height, 2.8, 8.0, 0.1)}
        ${sliderHtml('chamfer', '45° Chamfer Leg', p.chamfer, 0.3, 2.0, 0.05)}
        ${sliderHtml('depth', 'Extrude Depth', p.depth, 1.2, 5.5, 0.1)}
        ${sliderHtml('draft_deg', 'Molded Draft Angle (°)', p.draft_deg, 0.0, 10.0, 0.5)}
        ${sliderHtml('wall_thickness', 'Shell Wall Thickness', p.wall_thickness, 0.18, 0.85, 0.02)}
        <label class="toggle"><input type="checkbox" id="chk_shell" ${p.enable_shell?'checked':''}/> Thin-Walled Shell (TNP Top Open)</label>
        <label class="toggle"><input type="checkbox" id="chk_notch" ${p.enable_notch?'checked':''}/> Parametric Side Notch Cut</label>
      `}
    `;
    document.getElementById('sel_sketch').onchange = e => {
      p.sketch_mode = e.target.value; renderControls(); triggerEval(true);
    };
    if (isRev) {
      bindSlider('base_r', v => p.base_r = v);
      bindSlider('neck_r', v => p.neck_r = v);
      bindSlider('shaft_h', v => p.shaft_h = v);
      bindSlider('sweep_deg', v => p.sweep_deg = Math.round(v), true);
    } else {
      bindSlider('width', v => p.width = v);
      bindSlider('height', v => p.height = v);
      bindSlider('chamfer', v => p.chamfer = v);
      bindSlider('depth', v => p.depth = v);
      bindSlider('draft_deg', v => p.draft_deg = v);
      bindSlider('wall_thickness', v => p.wall_thickness = v);
      document.getElementById('chk_shell').onchange = e => { p.enable_shell = e.target.checked; triggerEval(false); };
      document.getElementById('chk_notch').onchange = e => { p.enable_notch = e.target.checked; triggerEval(false); };
    }
  }
}

function sliderHtml(id, label, val, min, max, step, isInt=false) {
  const disp = isInt ? Math.round(val) : Number(val).toFixed(2);
  return `<div class="ctrl"><div class="ctrl-row"><span>${label}</span><span class="val" id="v_${id}">${disp}</span></div><input type="range" id="s_${id}" min="${min}" max="${max}" step="${step}" value="${val}"/></div>`;
}
function bindSlider(id, setter, isInt=false) {
  const el = document.getElementById('s_' + id);
  const vl = document.getElementById('v_' + id);
  el.oninput = () => {
    const v = parseFloat(el.value);
    vl.textContent = isInt ? Math.round(v) : v.toFixed(2);
    setter(v);
    scheduleEval(false);
  };
}

let evalTimer = null;
let evalSeq = 0;
function scheduleEval(reframe) {
  if (evalTimer) clearTimeout(evalTimer);
  evalTimer = setTimeout(() => triggerEval(reframe), 28);
}

async function triggerEval(reframe) {
  const mySeq = ++evalSeq;
  const payload = Object.assign({ studio: STATE.studio }, STATE[STATE.studio]);
  document.getElementById('liveBadge').textContent = 'SOLVING...';
  try {
    const resp = await fetch('/api/eval', {
      method: 'POST',
      headers: { 'Content-Type': 'application/json' },
      body: JSON.stringify(payload)
    });
    const data = await resp.json();
    if (mySeq !== evalSeq) return;
    uploadGpuMesh(data, reframe);
    updateTelemetry(data);
    document.getElementById('liveBadge').textContent = data.solve_ms.toFixed(1) + ' ms';
  } catch (err) {
    document.getElementById('liveBadge').textContent = 'ERR';
    console.error(err);
  }
}

function updateTelemetry(d) {
  document.getElementById('hudTitle').textContent = d.title;
  document.getElementById('hudBadge').textContent = d.badge;
  document.getElementById('hudMeta').textContent =
    `${d.subtitle}  |  ${d.verts.toLocaleString()} verts  |  ${d.tris.toLocaleString()} tris  |  Rust ${d.solve_ms.toFixed(2)} ms`;

  const grid = document.getElementById('metricsGrid');
  grid.innerHTML = d.metrics.map(([k, v]) =>
    `<div class="metric"><div class="metric-k">${k}</div><div class="metric-v">${v}</div></div>`
  ).join('');

  const btnStep = document.getElementById('btnStep');
  btnStep.classList.toggle('disabled', !d.has_step);
  btnStep.setAttribute('download', d.export_stem + '.step');
  document.getElementById('btnGlb').setAttribute('download', d.export_stem + '.glb');
  document.getElementById('btnStl').setAttribute('download', d.export_stem + '.stl');

  const combWrap = document.getElementById('combWrap');
  if (d.comb && d.comb.length > 1) {
    combWrap.style.display = 'block';
    const svg = document.getElementById('combSvg');
    let maxK = 1e-6;
    d.comb.forEach(s => maxK = Math.max(maxK, Math.abs(s[1])));
    let pathK = '', hair = '';
    d.comb.forEach((s, i) => {
      const x = 8 + s[0] * 304;
      const y = 60 - (Math.abs(s[1]) / maxK) * 48;
      pathK += (i === 0 ? 'M' : 'L') + x.toFixed(1) + ',' + y.toFixed(1);
      if (i % 2 === 0) hair += `<line x1="${x.toFixed(1)}" y1="60" x2="${x.toFixed(1)}" y2="${y.toFixed(1)}" stroke="#38bdf8" stroke-opacity="0.35" stroke-width="1"/>`;
    });
    svg.innerHTML = `<line x1="8" y1="60" x2="312" y2="60" stroke="#334155" stroke-width="1"/>${hair}<path d="${pathK}" fill="none" stroke="#38bdf8" stroke-width="2"/>`;
  } else {
    combWrap.style.display = 'none';
  }
}

document.querySelectorAll('.tab').forEach(t => {
  t.onclick = () => {
    STATE.studio = t.dataset.studio;
    document.querySelectorAll('.tab').forEach(x => x.classList.toggle('active', x === t));
    renderControls();
    triggerEval(true);
  };
});

// ================= WebGL2 Diagnostic Renderer =================
function decodeB64(b64) {
  if (!b64) return new Uint8Array(0);
  const bin = atob(b64);
  const out = new Uint8Array(bin.length);
  for (let i = 0; i < bin.length; i++) out[i] = bin.charCodeAt(i);
  return out;
}

const canvas = document.getElementById('glCanvas');
const gl = canvas.getContext('webgl2', { antialias: true });

const VS_SURF = `#version 300 es
layout(location=0) in vec3 aPos;
layout(location=1) in vec3 aNrm;
layout(location=2) in vec2 aKH;
uniform mat4 uMVP;
out vec3 vWorldPos;
out vec3 vNormal;
out vec2 vKH;
void main() {
  vWorldPos = aPos;
  vNormal = normalize(aNrm);
  vKH = aKH;
  gl_Position = uMVP * vec4(aPos, 1.0);
}`;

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

vec3 turboDiverging(float v) {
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
}

void main() {
  vec3 N = normalize(gl_FrontFacing ? vNormal : -vNormal);
  vec3 V = normalize(uCamPos - vWorldPos);
  vec3 L1 = normalize(vec3(0.6, 0.8, 0.9));
  vec3 L2 = normalize(vec3(-0.7, -0.4, 0.5));
  float diff = max(dot(N, L1), 0.0) * 0.72 + max(dot(N, L2), 0.0) * 0.28 + 0.16;

  if (uMode == 0) {
    vec3 R = reflect(-V, N);
    vec3 axis = uZebraAxis == 0 ? vec3(0.0, 0.0, 1.0)
              : uZebraAxis == 1 ? vec3(1.0, 0.0, 0.0)
              : normalize(vec3(1.0, 1.0, 1.0));
    float theta = acos(clamp(dot(normalize(R), axis), -1.0, 1.0));
    float s = sin(theta * uZebraFreq);
    float aa = max(fwidth(s), 0.02);
    float band = smoothstep(-aa, aa, s);
    vec3 col = mix(vec3(0.06, 0.07, 0.10), vec3(0.95, 0.97, 1.0), band) * (0.86 + 0.14 * diff);
    fragColor = vec4(col, 1.0);
  } else if (uMode == 1) {
    vec3 base = vec3(0.08, 0.24, 0.48);
    vec3 H1 = normalize(L1 + V), H2 = normalize(L2 + V);
    float specBase = pow(max(dot(N, H1), 0.0), 28.0) * 0.55;
    float clearcoat = pow(max(dot(N, H1), 0.0), 160.0) * 0.95 + pow(max(dot(N, H2), 0.0), 90.0) * 0.35;
    float fresnel = pow(1.0 - max(dot(N, V), 0.0), 3.5);
    fragColor = vec4(base * diff + vec3(0.35, 0.65, 1.0) * specBase + vec3(1.0) * clearcoat + vec3(0.25, 0.45, 0.75) * fresnel * 0.65, 1.0);
  } else if (uMode == 2) {
    fragColor = vec4(turboDiverging(vKH.x * uCurvGain * 4.0) * (0.65 + 0.35 * diff), 1.0);
  } else if (uMode == 3) {
    fragColor = vec4(turboDiverging(vKH.y * uCurvGain * 1.5) * (0.65 + 0.35 * diff), 1.0);
  } else if (uMode == 4) {
    fragColor = vec4(N * 0.5 + 0.5, 1.0);
  } else {
    fragColor = vec4(vec3(0.76, 0.74, 0.70) * diff + vec3(0.18) * pow(max(dot(N, normalize(L1 + V)), 0.0), 24.0), 1.0);
  }
}`;

const VS_LINE = `#version 300 es
layout(location=0) in vec3 aPos;
uniform mat4 uMVP;
void main() { gl_Position = uMVP * vec4(aPos, 1.0); }`;
const FS_LINE = `#version 300 es
precision highp float;
uniform vec4 uColor;
out vec4 fragColor;
void main() { fragColor = uColor; }`;

function compileProg(v, f) {
  const vs = gl.createShader(gl.VERTEX_SHADER); gl.shaderSource(vs, v); gl.compileShader(vs);
  const fs = gl.createShader(gl.FRAGMENT_SHADER); gl.shaderSource(fs, f); gl.compileShader(fs);
  const p = gl.createProgram(); gl.attachShader(p, vs); gl.attachShader(p, fs); gl.linkProgram(p);
  return p;
}
const progSurf = compileProg(VS_SURF, FS_SURF);
const progLine = compileProg(VS_LINE, FS_LINE);

function mat4Mul(a, b) {
  const o = new Float32Array(16);
  for (let c=0;c<4;c++) for (let r=0;r<4;r++)
    o[c*4+r] = a[r]*b[c*4] + a[4+r]*b[c*4+1] + a[8+r]*b[c*4+2] + a[12+r]*b[c*4+3];
  return o;
}
function mat4Persp(fovy, aspect, near, far) {
  const f = 1/Math.tan(fovy*0.5), nf = 1/(near-far);
  return new Float32Array([f/aspect,0,0,0, 0,f,0,0, 0,0,(far+near)*nf,-1, 0,0,2*far*near*nf,0]);
}
function mat4LookAt(eye, ctr, up) {
  let zx=eye[0]-ctr[0], zy=eye[1]-ctr[1], zz=eye[2]-ctr[2];
  let zl=Math.hypot(zx,zy,zz)||1; zx/=zl; zy/=zl; zz/=zl;
  let xx=up[1]*zz-up[2]*zy, xy=up[2]*zx-up[0]*zz, xz=up[0]*zy-up[1]*zx;
  let xl=Math.hypot(xx,xy,xz)||1; xx/=xl; xy/=xl; xz/=xl;
  let yx=zy*xz-zz*xy, yy=zz*xx-zx*xz, yz=zx*xy-zy*xx;
  return new Float32Array([
    xx,yx,zx,0, xy,yy,zy,0, xz,yz,zz,0,
    -(xx*eye[0]+xy*eye[1]+xz*eye[2]),
    -(yx*eye[0]+yy*eye[1]+yz*eye[2]),
    -(zx*eye[0]+zy*eye[1]+zz*eye[2]), 1
  ]);
}

let gpu = null;
let cam = { yaw: 0.65, pitch: 0.42, dist: 14, target: [6, 2.25, 0.5], radius: 5 };
let mode = 0;

function uploadGpuMesh(m, reframe) {
  const pos = new Float32Array(decodeB64(m.pos).buffer);
  const nrm = new Float32Array(decodeB64(m.nrm).buffer);
  const kh  = new Float32Array(decodeB64(m.kh).buffer);
  const tri = new Uint32Array(decodeB64(m.idx).buffer);
  const cage = new Float32Array(decodeB64(m.cage).buffer);

  if (reframe || !gpu) {
    let min=[1e9,1e9,1e9], max=[-1e9,-1e9,-1e9];
    for (let i=0; i<pos.length; i+=3)
      for (let k=0; k<3; k++) { min[k]=Math.min(min[k],pos[i+k]); max[k]=Math.max(max[k],pos[i+k]); }
    cam.target = [(min[0]+max[0])*0.5, (min[1]+max[1])*0.5, (min[2]+max[2])*0.5];
    cam.radius = Math.max(Math.hypot(max[0]-min[0], max[1]-min[1], max[2]-min[2])*0.5, 0.5);
    cam.dist = cam.radius * 2.5;
  }

  const wire = new Uint32Array(tri.length * 2);
  for (let i=0, w=0; i<tri.length; i+=3) {
    wire[w++]=tri[i]; wire[w++]=tri[i+1];
    wire[w++]=tri[i+1]; wire[w++]=tri[i+2];
    wire[w++]=tri[i+2]; wire[w++]=tri[i];
  }

  if (gpu) {
    gl.deleteVertexArray(gpu.vao);
    gl.deleteVertexArray(gpu.cageVao);
    gpu.bufs.forEach(b => gl.deleteBuffer(b));
  }
  const bufs = [];
  const vao = gl.createVertexArray();
  gl.bindVertexArray(vao);
  const bindAttr = (loc, data, size) => {
    const b = gl.createBuffer(); bufs.push(b);
    gl.bindBuffer(gl.ARRAY_BUFFER, b);
    gl.bufferData(gl.ARRAY_BUFFER, data, gl.DYNAMIC_DRAW);
    gl.enableVertexAttribArray(loc);
    gl.vertexAttribPointer(loc, size, gl.FLOAT, false, 0, 0);
  };
  bindAttr(0, pos, 3); bindAttr(1, nrm, 3); bindAttr(2, kh, 2);
  const ibo = gl.createBuffer(); bufs.push(ibo);
  gl.bindBuffer(gl.ELEMENT_ARRAY_BUFFER, ibo);
  gl.bufferData(gl.ELEMENT_ARRAY_BUFFER, tri, gl.DYNAMIC_DRAW);

  const wireIbo = gl.createBuffer(); bufs.push(wireIbo);
  gl.bindBuffer(gl.ELEMENT_ARRAY_BUFFER, wireIbo);
  gl.bufferData(gl.ELEMENT_ARRAY_BUFFER, wire, gl.DYNAMIC_DRAW);

  const cageVao = gl.createVertexArray();
  gl.bindVertexArray(cageVao);
  const cageBuf = gl.createBuffer(); bufs.push(cageBuf);
  gl.bindBuffer(gl.ARRAY_BUFFER, cageBuf);
  gl.bufferData(gl.ARRAY_BUFFER, cage, gl.DYNAMIC_DRAW);
  gl.enableVertexAttribArray(0);
  gl.vertexAttribPointer(0, 3, gl.FLOAT, false, 0, 0);

  gpu = { vao, ibo, triCount: tri.length, wireIbo, wireCount: wire.length, cageVao, cageVerts: cage.length/3, bufs };
}

document.querySelectorAll('.shader-btn').forEach(btn => {
  btn.onclick = () => {
    mode = parseInt(btn.dataset.mode, 10);
    document.querySelectorAll('.shader-btn').forEach(b => b.classList.toggle('active', b === btn));
  };
});
const zebraFreqEl = document.getElementById('zebraFreq');
const zebraAxisEl = document.getElementById('zebraAxis');
const curvGainEl  = document.getElementById('curvGain');
const axisNames = ['Horizontal', 'Vertical', 'Diagonal'];
zebraFreqEl.oninput = () => document.getElementById('zebraVal').textContent = zebraFreqEl.value;
zebraAxisEl.oninput = () => document.getElementById('zebraAxisVal').textContent = axisNames[zebraAxisEl.value];
curvGainEl.oninput  = () => document.getElementById('curvVal').textContent = parseFloat(curvGainEl.value).toFixed(1) + 'x';

let drag = null;
canvas.oncontextmenu = e => e.preventDefault();
canvas.onmousedown = e => { drag = { x: e.clientX, y: e.clientY, pan: e.button === 2 || e.shiftKey }; };
window.onmouseup = () => drag = null;
window.onmousemove = e => {
  if (!drag) return;
  const dx = e.clientX - drag.x, dy = e.clientY - drag.y;
  drag.x = e.clientX; drag.y = e.clientY;
  if (drag.pan) {
    const s = cam.dist * 0.0018, sy = Math.sin(cam.yaw), cy = Math.cos(cam.yaw);
    cam.target[0] -= (dx * (-sy)) * s;
    cam.target[1] -= (dx * cy) * s;
    cam.target[2] += dy * s;
  } else {
    cam.yaw -= dx * 0.007;
    cam.pitch = Math.max(-1.52, Math.min(1.52, cam.pitch + dy * 0.007));
  }
};
canvas.onwheel = e => {
  e.preventDefault();
  cam.dist = Math.max(cam.radius * 0.3, Math.min(cam.radius * 12, cam.dist * Math.exp(e.deltaY * 0.001)));
};
window.onkeydown = e => { if (e.key === 'r' || e.key === 'R') { cam.yaw = 0.65; cam.pitch = 0.42; cam.dist = cam.radius * 2.5; } };

function render() {
  const dpr = window.devicePixelRatio || 1;
  const w = Math.floor(canvas.clientWidth * dpr), h = Math.floor(canvas.clientHeight * dpr);
  if (canvas.width !== w || canvas.height !== h) { canvas.width = w; canvas.height = h; }
  gl.viewport(0, 0, w, h);
  gl.clearColor(0.039, 0.051, 0.078, 1.0);
  gl.clear(gl.COLOR_BUFFER_BIT | gl.DEPTH_BUFFER_BIT);
  gl.enable(gl.DEPTH_TEST);

  if (document.getElementById('spinToggle').checked) cam.yaw += 0.006;

  if (gpu) {
    const eye = [
      cam.target[0] + cam.dist * Math.cos(cam.pitch) * Math.cos(cam.yaw),
      cam.target[1] + cam.dist * Math.cos(cam.pitch) * Math.sin(cam.yaw),
      cam.target[2] + cam.dist * Math.sin(cam.pitch)
    ];
    const mvp = mat4Mul(
      mat4Persp(0.75, w / Math.max(h, 1), cam.radius * 0.02, cam.radius * 40.0),
      mat4LookAt(eye, cam.target, [0, 0, 1])
    );

    gl.useProgram(progSurf);
    gl.uniformMatrix4fv(gl.getUniformLocation(progSurf, 'uMVP'), false, mvp);
    gl.uniform3fv(gl.getUniformLocation(progSurf, 'uCamPos'), eye);
    gl.uniform1i(gl.getUniformLocation(progSurf, 'uMode'), mode);
    gl.uniform1f(gl.getUniformLocation(progSurf, 'uZebraFreq'), parseFloat(zebraFreqEl.value));
    gl.uniform1i(gl.getUniformLocation(progSurf, 'uZebraAxis'), parseInt(zebraAxisEl.value, 10));
    gl.uniform1f(gl.getUniformLocation(progSurf, 'uCurvGain'), parseFloat(curvGainEl.value));

    gl.bindVertexArray(gpu.vao);
    gl.bindBuffer(gl.ELEMENT_ARRAY_BUFFER, gpu.ibo);
    gl.enable(gl.POLYGON_OFFSET_FILL);
    gl.polygonOffset(1.0, 1.0);
    gl.drawElements(gl.TRIANGLES, gpu.triCount, gl.UNSIGNED_INT, 0);
    gl.disable(gl.POLYGON_OFFSET_FILL);

    if (document.getElementById('wireToggle').checked) {
      gl.useProgram(progLine);
      gl.uniformMatrix4fv(gl.getUniformLocation(progLine, 'uMVP'), false, mvp);
      gl.uniform4f(gl.getUniformLocation(progLine, 'uColor'), 0.08, 0.12, 0.20, 0.72);
      gl.bindBuffer(gl.ELEMENT_ARRAY_BUFFER, gpu.wireIbo);
      gl.drawElements(gl.LINES, gpu.wireCount, gl.UNSIGNED_INT, 0);
    }
    if (document.getElementById('cageToggle').checked && gpu.cageVerts > 0) {
      gl.useProgram(progLine);
      gl.uniformMatrix4fv(gl.getUniformLocation(progLine, 'uMVP'), false, mvp);
      gl.uniform4f(gl.getUniformLocation(progLine, 'uColor'), 0.96, 0.65, 0.12, 1.0);
      gl.bindVertexArray(gpu.cageVao);
      gl.drawArrays(gl.LINES, 0, gpu.cageVerts);
    }
  }
  requestAnimationFrame(render);
}

renderControls();
triggerEval(true);
requestAnimationFrame(render);
</script>
</body>
</html>
"##
}
