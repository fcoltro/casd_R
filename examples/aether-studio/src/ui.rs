/// Returns the full-bleed HTML5 + WebGL2 **Aether Studio** direct-modeling CAD frontend.
pub fn studio_html() -> &'static str {
    r##"<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="utf-8" />
<meta name="viewport" content="width=device-width, initial-scale=1.0" />
<title>Aether Studio — Pure-Rust CAD Direct Modeler</title>
<style>
  :root {
    --bg: #151820; --panel: rgba(24, 28, 37, 0.90); --card: rgba(31, 36, 48, 0.94);
    --border: rgba(255, 255, 255, 0.09); --border-hi: rgba(56, 189, 248, 0.55);
    --text: #e6ecf5; --muted: #8a95ab; --accent: #38bdf8; --orange: #fb923c;
    --gold: #fbbf24; --green: #34d399; --red: #f87171;
  }
  * { box-sizing: border-box; margin: 0; padding: 0; user-select: none; }
  html, body { width: 100%; height: 100%; overflow: hidden; background: var(--bg); color: var(--text);
    font-family: -apple-system, BlinkMacSystemFont, "Inter", "Segoe UI", Roboto, sans-serif; font-size: 12px; }
  #glCanvas { position: fixed; inset: 0; width: 100%; height: 100%; display: block; cursor: default; }

  /* Floating Glass Panels */
  .glass {
    background: var(--panel); backdrop-filter: blur(12px); -webkit-backdrop-filter: blur(12px);
    border: 1px solid var(--border); border-radius: 10px;
    box-shadow: 0 12px 32px rgba(0, 0, 0, 0.45);
  }

  /* Top-Left Outliner */
  #outliner {
    position: fixed; top: 14px; left: 72px; width: 312px; max-height: calc(100vh - 108px);
    display: flex; flex-direction: column; padding: 10px; gap: 8px; z-index: 10;
  }
  .brand { display: flex; align-items: center; justify-content: space-between; }
  .brand-title { font-weight: 700; font-size: 13px; letter-spacing: 0.2px; display: flex; align-items: center; gap: 6px; }
  .dot { width: 8px; height: 8px; border-radius: 50%; background: var(--accent); box-shadow: 0 0 8px var(--accent); }
  .ms-pill { font-family: ui-monospace, Consolas, monospace; font-size: 10px; padding: 2px 6px;
    border-radius: 999px; background: rgba(52, 211, 153, 0.14); color: var(--green); border: 1px solid rgba(52, 211, 153, 0.35); }
  select, input[type=number], input[type=text] {
    background: rgba(14, 17, 24, 0.9); color: var(--text); border: 1px solid var(--border);
    border-radius: 6px; padding: 5px 7px; font-size: 11.5px; width: 100%; outline: none;
  }
  select:focus, input:focus { border-color: var(--accent); }
  .sec-hd { font-size: 10px; text-transform: uppercase; letter-spacing: 0.9px; color: var(--muted); font-weight: 700; display: flex; justify-content: space-between; align-items: center; gap: 6px; }
  #repFilterBar { display: flex; gap: 4px; flex-wrap: wrap; }
  .rf-chip {
    display: inline-flex; align-items: center; gap: 4px; padding: 2px 6px; border-radius: 999px;
    font-size: 9.5px; font-weight: 700; cursor: pointer; border: 1px solid var(--border);
    background: rgba(255, 255, 255, 0.03); color: var(--muted); transition: all 0.12s;
  }
  .rf-chip:hover { color: var(--text); background: rgba(255, 255, 255, 0.08); }
  .rf-chip.active { color: var(--text); background: rgba(56, 189, 248, 0.16); border-color: var(--border-hi); }
  .rf-dot { width: 6px; height: 6px; border-radius: 50%; flex-shrink: 0; }
  #bodyList { display: flex; flex-direction: column; gap: 4px; overflow-y: auto; max-height: 44vh; }
  .body-row {
    display: flex; align-items: center; gap: 6px; padding: 6px 8px; border-radius: 7px;
    background: rgba(255, 255, 255, 0.03); border: 1px solid transparent; border-left: 3px solid transparent;
    cursor: pointer; transition: background 0.1s;
  }
  .body-row:hover { background: rgba(255, 255, 255, 0.07); }
  .body-row.sel-primary { background: rgba(56, 189, 248, 0.16); border-color: var(--border-hi); }
  .body-row.sel-tool { background: rgba(251, 146, 60, 0.16); border-color: rgba(251, 146, 60, 0.6); }
  .swatch { width: 9px; height: 9px; border-radius: 3px; flex-shrink: 0; }
  .b-name { flex: 1; overflow: hidden; text-overflow: ellipsis; white-space: nowrap; font-weight: 500; }
  .rep-pill {
    font-family: ui-monospace, Consolas, monospace; font-size: 9px; font-weight: 700;
    letter-spacing: 0.3px; padding: 2px 6px; border-radius: 4px; white-space: nowrap; flex-shrink: 0;
    border: 1px solid transparent;
  }
  .rep-card {
    background: rgba(12, 15, 22, 0.78); border: 1px solid var(--border); border-left: 3px solid var(--accent);
    border-radius: 8px; padding: 8px 9px; display: flex; flex-direction: column; gap: 5px;
  }
  .rep-card-top { display: flex; align-items: center; justify-content: space-between; gap: 6px; }
  .rep-card-title { font-weight: 700; font-size: 11.5px; color: var(--text); }
  .rep-kv { font-size: 10.5px; color: var(--muted); line-height: 1.4; }
  .rep-kv b { color: var(--text); font-weight: 600; }
  .rep-ops { font-size: 10px; line-height: 1.45; color: #c7d2e4; padding-top: 3px; border-top: 1px solid rgba(255,255,255,0.06); }
  .icon-btn {
    background: none; border: none; color: var(--muted); cursor: pointer; font-size: 12px;
    padding: 2px 4px; border-radius: 4px;
  }
  .icon-btn:hover { color: var(--text); background: rgba(255,255,255,0.08); }

  /* Floating Left Tool Rail */
  #toolRail {
    position: fixed; top: 14px; left: 14px; width: 48px; padding: 6px;
    display: flex; flex-direction: column; gap: 4px; z-index: 12; align-items: center;
    max-height: calc(100vh - 28px); overflow-y: auto;
  }
  .rail-sep { width: 28px; height: 1px; background: var(--border); margin: 2px 0; }
  .rail-cat { font-size: 7.5px; font-weight: 800; letter-spacing: 0.7px; text-transform: uppercase; opacity: 0.9; margin-top: 1px; }
  .rail-btn {
    width: 36px; height: 32px; border-radius: 7px; border: 1px solid transparent;
    background: rgba(255,255,255,0.03); color: var(--text); cursor: pointer;
    display: flex; flex-direction: column; align-items: center; justify-content: center;
    font-size: 10px; font-weight: 600; position: relative; gap: 1px; flex-shrink: 0;
  }
  .rail-btn:hover { background: rgba(255,255,255,0.10); border-color: var(--border); }
  .rail-btn.active { background: var(--accent); color: #06131f; border-color: var(--accent); }
  .rail-btn.face-active { background: var(--orange); color: #1b0d03; border-color: var(--orange); }
  .rail-btn.edge-active { background: var(--gold); color: #1a1202; border-color: var(--gold); }
  .rail-ic { font-size: 12.5px; line-height: 1; }
  .rail-lb { font-size: 8px; opacity: 0.88; letter-spacing: 0.2px; }
  .rt-solid  { box-shadow: inset 0 -2px 0 rgba(56, 189, 248, 0.75); }
  .rt-curved { box-shadow: inset 0 -2px 0 rgba(52, 211, 153, 0.75); }
  .rt-nurbs  { box-shadow: inset 0 -2px 0 rgba(167, 139, 250, 0.75); }
  .rt-subd   { box-shadow: inset 0 -2px 0 rgba(251, 191, 36, 0.75); }
  .rt-poly   { box-shadow: inset 0 -2px 0 rgba(251, 113, 133, 0.75); }

  /* Floating Rep Type Viewport Legend */
  #repLegend {
    position: fixed; bottom: 64px; left: 72px; padding: 9px 11px; z-index: 11;
    display: none; flex-direction: column; gap: 5px; min-width: 224px;
    border-color: rgba(56, 189, 248, 0.42);
  }
  #repLegend.open { display: flex; }
  .leg-row { display: flex; align-items: center; gap: 7px; font-size: 10.5px; color: var(--text); }
  .leg-sw { width: 10px; height: 10px; border-radius: 3px; flex-shrink: 0; }
  .leg-sub { color: var(--muted); font-size: 9.5px; margin-left: auto; }

  /* Top-Right View Gizmo */
  #viewBar {
    position: fixed; top: 14px; right: 14px; padding: 6px 8px;
    display: flex; gap: 4px; z-index: 11; align-items: center;
  }
  .v-btn {
    background: rgba(255,255,255,0.04); border: 1px solid var(--border); color: var(--text);
    padding: 4px 8px; border-radius: 6px; font-size: 11px; font-weight: 600; cursor: pointer;
  }
  .v-btn:hover { background: rgba(56,189,248,0.18); border-color: var(--accent); }

  /* Floating Right Context Inspector */
  #inspector {
    position: fixed; top: 56px; right: 14px; width: 316px; max-height: calc(100vh - 138px);
    overflow-y: auto; padding: 12px; display: flex; flex-direction: column; gap: 10px; z-index: 10;
  }
  .prop-grid { display: grid; grid-template-columns: 1fr 1fr; gap: 6px; }
  .prop-grid-3 { display: grid; grid-template-columns: 1fr 1fr 1fr; gap: 5px; }
  .field { display: flex; flex-direction: column; gap: 3px; }
  .field label { font-size: 10px; color: var(--muted); }
  .metric { background: rgba(12, 15, 22, 0.72); border: 1px solid var(--border); border-radius: 6px; padding: 5px 7px; }
  .metric-k { font-size: 9.5px; color: var(--muted); }
  .metric-v { font-family: ui-monospace, Consolas, monospace; font-size: 11px; color: var(--text); margin-top: 1px; }
  .btn {
    background: rgba(255,255,255,0.07); border: 1px solid var(--border); color: var(--text);
    padding: 7px 10px; border-radius: 7px; font-size: 11.5px; font-weight: 600; cursor: pointer;
    text-align: center; text-decoration: none;
  }
  .btn:hover { background: rgba(255,255,255,0.13); border-color: rgba(255,255,255,0.22); }
  .btn-primary { background: var(--accent); color: #04131f; border-color: var(--accent); }
  .btn-primary:hover { background: #60ccf9; }
  .btn-orange { background: var(--orange); color: #1b0c02; border-color: var(--orange); }
  .btn-orange:hover { background: #fda75d; }
  .btn-gold { background: var(--gold); color: #1a1202; border-color: var(--gold); }
  .btn-gold:hover { background: #fcd34d; }
  .btn-danger { background: rgba(248, 113, 113, 0.16); color: var(--red); border-color: rgba(248, 113, 113, 0.35); }
  .btn-danger:hover { background: rgba(248, 113, 113, 0.28); }
  input[type=range] { width: 100%; accent-color: var(--accent); cursor: pointer; }
  .seg-row { display: grid; grid-template-columns: repeat(5, 1fr); gap: 3px; }
  .seg { background: rgba(12,15,22,0.8); border: 1px solid var(--border); color: var(--text);
    padding: 4px 0; border-radius: 5px; font-size: 10.5px; font-weight: 600; cursor: pointer; }
  .seg.active { background: var(--orange); color: #1a0c02; border-color: var(--orange); }

  /* Floating Bottom Command Bar */
  #bottomBar {
    position: fixed; bottom: 14px; left: 50%; transform: translateX(-50%);
    padding: 6px 10px; display: flex; align-items: center; gap: 6px; z-index: 12;
    max-width: calc(100vw - 28px); flex-wrap: wrap; justify-content: center;
  }
  .dock-sep { width: 1px; height: 22px; background: var(--border); margin: 0 2px; }
  .sh-btn {
    background: rgba(255,255,255,0.04); border: 1px solid var(--border); color: var(--muted);
    padding: 5px 8px; border-radius: 6px; font-size: 11px; font-weight: 600; cursor: pointer;
  }
  .sh-btn.active { background: var(--accent); color: #051320; border-color: var(--accent); }
  .sh-btn:hover:not(.active) { color: var(--text); background: rgba(255,255,255,0.09); }
  .sh-btn:disabled { opacity: 0.35; pointer-events: none; }

  /* Status Toast */
  #toast {
    position: fixed; bottom: 64px; left: 50%; transform: translateX(-50%);
    padding: 6px 14px; font-size: 11.5px; color: var(--text); z-index: 15;
    pointer-events: none; max-width: 72vw; text-align: center;
  }
  #toast.err { border-color: var(--red); color: #fecaca; }

  /* 2D Interactive Sketch Canvas Modal */
  #sketchModal {
    position: fixed; inset: 0; background: rgba(9, 11, 16, 0.72); backdrop-filter: blur(6px);
    display: none; align-items: center; justify-content: center; z-index: 30;
  }
  #sketchModal.open { display: flex; }
  .sketch-box {
    width: 780px; max-width: 94vw; padding: 14px; display: grid; grid-template-columns: 460px 1fr; gap: 14px;
  }
  #sketchCanvas {
    width: 460px; height: 420px; background: #0e1118; border: 1px solid var(--border-hi);
    border-radius: 8px; cursor: crosshair; display: block;
  }
</style>
</head>
<body>
<canvas id="glCanvas"></canvas>

<!-- Floating Left Tool Rail -->
<div id="toolRail" class="glass">
  <button class="rail-btn active" id="modeBody" title="Body Select Mode (1)"><span class="rail-ic">▣</span><span class="rail-lb">Body</span></button>
  <button class="rail-btn" id="modeFace" title="Face Select Mode (2) — Push/Pull, Shell, or Sketch on Face"><span class="rail-ic">◈</span><span class="rail-lb">Face</span></button>
  <button class="rail-btn" id="modeEdge" title="Edge Select Mode (3) — Click or Shift+Click Sharp Edges to Chamfer (C) or Fillet (B)"><span class="rail-ic">╱</span><span class="rail-lb">Edge</span></button>
  <button class="rail-btn" id="openSketch" title="2D Sketch & Extrude to B-Rep Solid (K)"><span class="rail-ic">✎</span><span class="rail-lb">Sketch</span></button>
  <div class="rail-sep"></div>
  <span class="rail-cat" style="color:#38bdf8;">SOLID</span>
  <button class="rail-btn rt-solid" data-tool="box" title="[SOLID · BREP] Create Closed Planar B-Rep Box Solid"><span class="rail-ic">⬜</span><span class="rail-lb">Box</span></button>
  <button class="rail-btn rt-curved" data-tool="cylinder" title="[SOLID · CURVED] Create Closed Exact Analytic Cylinder Solid"><span class="rail-ic">◯</span><span class="rail-lb">Cyl</span></button>
  <button class="rail-btn rt-curved" data-tool="sphere" title="[SOLID · CURVED] Create Closed Exact Analytic Sphere Solid"><span class="rail-ic">●</span><span class="rail-lb">Sph</span></button>
  <div class="rail-sep"></div>
  <span class="rail-cat" style="color:#a78bfa;">NURBS</span>
  <button class="rail-btn rt-nurbs" data-tool="revolve" title="[NURBS] Create Open Exact Rational NURBS Revolve Surface"><span class="rail-ic">◎</span><span class="rail-lb">Rev</span></button>
  <button class="rail-btn rt-nurbs" data-tool="fillet" title="[NURBS] Create Choi & Ju Rolling-Ball NURBS Fillet Surface"><span class="rail-ic">╭</span><span class="rail-lb">BossF</span></button>
  <button class="rail-btn rt-nurbs" data-tool="class_a" title="[NURBS · CLS-A] Create Class-A Polynomial Bézier G3 Fender Pair"><span class="rail-ic">∿</span><span class="rail-lb">Cls-A</span></button>
  <button class="rail-btn rt-subd" data-tool="subd" title="[SUBD · NURBS] Create Catmull-Clark SubD → Exact Spline Patches"><span class="rail-ic">❖</span><span class="rail-lb">SubD</span></button>
  <div class="rail-sep"></div>
  <span class="rail-cat" style="color:#fb7185;">POLY</span>
  <button class="rail-btn rt-poly" data-tool="sdf" title="[POLY MESH] Create Implicit SDF → Polygon Triangle Mesh"><span class="rail-ic">▦</span><span class="rail-lb">SDF</span></button>
</div>

<!-- Floating Top-Left Scene Outliner -->
<div id="outliner" class="glass">
  <div class="brand">
    <div class="brand-title"><span class="dot"></span>Aether Studio</div>
    <span class="ms-pill" id="msPill">0.0 ms</span>
  </div>
  <select id="presetSel" title="Load Kernel Showcase Scene">
    <option value="starter">Scene: Starter Mechanical</option>
    <option value="archimedes">Scene: Archimedes Sphere \ Cyl</option>
    <option value="class_a">Scene: Class-A G3 Fender</option>
    <option value="subd_sculpture">Scene: SubD Valence-5 Sculpture</option>
    <option value="empty">Scene: Empty Canvas</option>
  </select>
  <div class="sec-hd"><span>Outliner (Shift-Click for Boolean)</span><span id="bodyCount">0</span></div>
  <div id="repFilterBar"></div>
  <div id="bodyList"></div>
</div>

<!-- Floating Rep Type Viewport Color Legend (Visible in Rep Type Shader Mode) -->
<div id="repLegend" class="glass">
  <div class="sec-hd"><span>Viewport: Rep Type</span><button class="icon-btn" title="Back to Studio Shading" onclick="setShaderMode(0)">✕</button></div>
  <div class="leg-row"><span class="leg-sw" style="background:rgb(56,189,247);"></span><b>SOLID · BREP</b><span class="leg-sub">Planar Solid</span></div>
  <div class="leg-row"><span class="leg-sw" style="background:rgb(51,212,153);"></span><b>SOLID · CURVED</b><span class="leg-sub">Analytic Solid</span></div>
  <div class="leg-row"><span class="leg-sw" style="background:rgb(166,140,250);"></span><b>NURBS / CLS-A</b><span class="leg-sub">Parametric Sheet</span></div>
  <div class="leg-row"><span class="leg-sw" style="background:rgb(250,191,36);"></span><b>SUBD · NURBS</b><span class="leg-sub">SubD → Splines</span></div>
  <div class="leg-row"><span class="leg-sw" style="background:rgb(250,112,133);"></span><b>POLY MESH</b><span class="leg-sub">Triangle Mesh</span></div>
</div>

<!-- Top-Right View Snap Bar -->
<div id="viewBar" class="glass">
  <button class="v-btn" onclick="snapView('iso')">Iso</button>
  <button class="v-btn" onclick="snapView('top')">Top</button>
  <button class="v-btn" onclick="snapView('front')">Front</button>
  <button class="v-btn" onclick="snapView('right')">Right</button>
  <button class="v-btn" onclick="frameScene()">Frame (R)</button>
</div>

<!-- Floating Right Context Inspector -->
<div id="inspector" class="glass"></div>

<!-- Status Toast -->
<div id="toast" class="glass">Loading Aether Kernel...</div>

<!-- Floating Bottom Command Dock -->
<div id="bottomBar" class="glass">
  <button class="sh-btn" id="btnUndo" title="Undo (Ctrl+Z)">↶ Undo</button>
  <button class="sh-btn" id="btnRedo" title="Redo (Ctrl+Y)">↷ Redo</button>
  <div class="dock-sep"></div>
  <button class="sh-btn active" data-shader="0">Studio</button>
  <button class="sh-btn" data-shader="6" title="Color-code every body by exact geometry representation: Solid / NURBS / SubD / Polygon (T)">Rep Type</button>
  <button class="sh-btn" data-shader="1">Zebra</button>
  <button class="sh-btn" data-shader="2">Clearcoat</button>
  <button class="sh-btn" data-shader="3">Gauss K</button>
  <button class="sh-btn" data-shader="4">Normals</button>
  <button class="sh-btn" data-shader="5">X-Ray</button>
  <div class="dock-sep"></div>
  <button class="sh-btn active" id="togEdges" title="Toggle Sharp B-Rep / Patch Edges">Edges</button>
  <button class="sh-btn" id="togWire" title="Toggle Triangle Mesh Wireframe Overlay (W)">Wire</button>
  <button class="sh-btn active" id="togCage" title="Toggle Class-A / SubD Control Cage">CV Cage</button>
  <div class="dock-sep"></div>
  <button class="sh-btn" id="btnImportStep">Import .STEP</button>
  <input type="file" id="stepFileInput" accept=".step,.stp" style="display:none" />
  <button class="sh-btn" id="btnExportStep" onclick="doExport('step')" title="Export exact ISO 10303-21 STEP AP242">.STEP</button>
  <button class="sh-btn" onclick="doExport('glb')">.GLB</button>
  <button class="sh-btn" onclick="doExport('stl')">.STL</button>
  <button class="sh-btn" onclick="doExport('obj')">.OBJ</button>
</div>

<!-- Interactive 2D Sketch Modal (World XY OR Sketch-on-Face!) -->
<div id="sketchModal">
  <div class="sketch-box glass">
    <div>
      <div class="sec-hd" style="margin-bottom:6px;">
        <span id="skHeader">2D XY Sketch Plane (Click Grid to Draw — 0.25u Snap)</span>
        <span id="skPtCount">0 pts</span>
      </div>
      <canvas id="sketchCanvas" width="460" height="420"></canvas>
    </div>
    <div style="display:flex;flex-direction:column;gap:8px;justify-content:space-between;">
      <div style="display:flex;flex-direction:column;gap:7px;">
        <div class="prop-grid">
          <button class="btn btn-primary" id="skTabFree" onclick="setSketchTab('free')">Free Draw</button>
          <button class="btn" id="skTabGcs" onclick="setSketchTab('gcs')">2D GCS Solver</button>
        </div>
        <div id="skFreePanel" style="display:flex;flex-direction:column;gap:7px;">
          <div class="sec-hd">1-Click Sketch Profiles</div>
          <div class="prop-grid" id="skPresets"></div>
          <div class="prop-grid">
            <button class="btn" onclick="sketchUndoPt()">Undo Point</button>
            <button class="btn btn-danger" onclick="sketchClear()">Clear</button>
          </div>
        </div>
        <div id="skGcsPanel" style="display:none;flex-direction:column;gap:6px;">
          <div class="sec-hd"><span>Parametric 2D GCS</span><span id="gcsStatus" style="color:var(--green)">Ready</span></div>
          <select id="gcsTpl" onchange="renderGcsSliders();solveGcsLive();">
            <option value="bracket">Chamfered Bracket (H/V/Dist/Angle)</option>
            <option value="t_slot">Symmetric T-Slot (Mirror Sym + H/V)</option>
            <option value="l_angle">Equal-Leg L-Angle (EqualLen + H/V)</option>
          </select>
          <div id="gcsSliders" style="display:flex;flex-direction:column;gap:5px;"></div>
        </div>
        <div id="skFaceModeWrap" style="display:none;">
          <div class="sec-hd" style="margin-bottom:4px;">Face Operation</div>
          <div class="prop-grid">
            <button class="btn btn-orange" id="skModeCut" onclick="setFaceSketchOp('cut')">Cut Pocket (−)</button>
            <button class="btn" id="skModeBoss" onclick="setFaceSketchOp('boss')">Extrude Boss (+)</button>
          </div>
        </div>
        <div class="sec-hd" style="margin-top:4px;">Extrude &amp; Draft Settings</div>
        <div class="field">
          <label>Depth: <b id="skDepthVal">1.20</b></label>
          <input type="range" id="skDepth" min="0.15" max="8.0" step="0.05" value="1.2" oninput="document.getElementById('skDepthVal').textContent=parseFloat(this.value).toFixed(2)" />
        </div>
        <div class="field">
          <label>Molded Draft Angle (°): <b id="skDraftVal">0.0°</b></label>
          <input type="range" id="skDraft" min="0" max="15" step="0.5" value="0.0" oninput="document.getElementById('skDraftVal').textContent=parseFloat(this.value).toFixed(1)+'°'" />
        </div>
        <div class="field" id="skZWrap">
          <label>Base Z Elevation</label>
          <input type="number" id="skZ" value="0.0" step="0.5" />
        </div>
      </div>
      <div style="display:flex;flex-direction:column;gap:6px;">
        <button class="btn btn-primary" id="skSubmitBtn" onclick="submitSketchModal()">Extrude Profile to 3D Solid (E)</button>
        <button class="btn" onclick="closeSketch()">Cancel (Esc)</button>
      </div>
    </div>
  </div>
</div>

<script>
// ===================== Global Studio State =====================
const APP = {
  bodies: [],
  gpuBodies: new Map(), // id -> gpu buffers + CPU picking arrays
  selectedIds: [],      // [primaryId] or [targetId, toolId]
  selectMode: 'body',   // 'body' | 'face' | 'edge'
  pickedFace: null,     // { bodyId, faceIndex }
  pickedEdges: null,    // { bodyId, edgeIndices: [idx, ...] }
  createTool: null,     // 'box' | 'cylinder' | 'sphere' | 'revolve' | 'fillet' | 'class_a' | 'subd' | 'sdf'
  repFilter: 'all',     // 'all' | 'solid' | 'nurbs' | 'subd' | 'polygon'
  tangentProp: true,    // SolidWorks-style Tangent Propagation across smooth/filleted edge chains
  shaderMode: 0,
  showEdges: true,
  showWire: false,
  showCage: true,
  canUndo: false,
  canRedo: false,
  lastMvp: null,
};

function repCss(rep) {
  const [r, g, b] = (rep && rep.rgb) ? rep.rgb : [0.22, 0.74, 0.97];
  const R = Math.round(r * 255), G = Math.round(g * 255), B = Math.round(b * 255);
  return {
    solid: `rgb(${R},${G},${B})`,
    bg: `rgba(${R},${G},${B},0.16)`,
    border: `rgba(${R},${G},${B},0.50)`,
  };
}
function repPillHtml(rep, fallback='') {
  const c = repCss(rep);
  const label = (rep && rep.pill) ? rep.pill : fallback;
  const tip = (rep && rep.title) ? `${rep.title} — ${rep.topo}` : label;
  return `<span class="rep-pill" title="${tip}" style="color:${c.solid};background:${c.bg};border-color:${c.border};">${label}</span>`;
}
function repMatchesFilter(b, filter) {
  if (filter === 'all') return true;
  const cat = b.rep ? b.rep.cat : '';
  if (filter === 'solid') return cat === 'solid_planar' || cat === 'solid_curved';
  return cat === filter;
}
function updateExportButtons() {
  const btn = document.getElementById('btnExportStep');
  if (!btn) return;
  if (APP.selectedIds.length === 1) {
    const b = APP.bodies.find(x => x.id === APP.selectedIds[0]);
    if (b && !b.has_step) {
      btn.disabled = true;
      btn.title = 'Polygon SDF meshes cannot export to STEP — use .STL, .GLB, or .OBJ';
      return;
    }
  }
  btn.disabled = false;
  btn.title = 'Export exact ISO 10303-21 STEP AP242';
}

let cam = { yaw: 0.72, pitch: 0.48, dist: 14.5, target: [0, 0, 1.1] };

// ===================== API Helpers =====================
function setToast(msg, isErr=false) {
  const el = document.getElementById('toast');
  el.textContent = msg;
  el.classList.toggle('err', isErr);
}

async function fetchScene(reframe=false) {
  const r = await fetch('/api/scene');
  const data = await r.json();
  applyScene(data, reframe);
}

async function runCmd(payload, reframe=false) {
  try {
    const r = await fetch('/api/cmd', {
      method: 'POST',
      headers: { 'Content-Type': 'application/json' },
      body: JSON.stringify(payload)
    });
    const data = await r.json();
    if (!data.ok) {
      setToast(data.error || 'Operation failed', true);
      return null;
    }
    applyScene(data, reframe);
    return data;
  } catch (e) {
    setToast('Network error: ' + e, true);
    return null;
  }
}

function applyScene(data, reframe=false) {
  APP.bodies = data.bodies || [];
  APP.canUndo = !!data.can_undo;
  APP.canRedo = !!data.can_redo;
  document.getElementById('msPill').textContent = (data.ms || 0).toFixed(1) + ' ms';
  document.getElementById('btnUndo').disabled = !APP.canUndo;
  document.getElementById('btnRedo').disabled = !APP.canRedo;
  if (data.message) setToast(data.message, false);

  const liveIds = new Set(APP.bodies.map(b => b.id));
  APP.selectedIds = APP.selectedIds.filter(id => liveIds.has(id));
  if (APP.pickedFace && !liveIds.has(APP.pickedFace.bodyId)) APP.pickedFace = null;
  if (APP.pickedEdges && !liveIds.has(APP.pickedEdges.bodyId)) APP.pickedEdges = null;

  rebuildAllGpuBuffers();
  if (reframe) frameScene();
  renderOutliner();
  renderInspector();
}

// ===================== Outliner & Context Inspector =====================
function renderOutliner() {
  const counts = {
    all: APP.bodies.length,
    solid: APP.bodies.filter(b => repMatchesFilter(b, 'solid')).length,
    nurbs: APP.bodies.filter(b => repMatchesFilter(b, 'nurbs')).length,
    subd: APP.bodies.filter(b => repMatchesFilter(b, 'subd')).length,
    polygon: APP.bodies.filter(b => repMatchesFilter(b, 'polygon')).length,
  };
  const shown = APP.bodies.filter(b => repMatchesFilter(b, APP.repFilter));
  document.getElementById('bodyCount').textContent =
    APP.repFilter === 'all' ? `${APP.bodies.length}` : `${shown.length}/${APP.bodies.length}`;

  const filters = [
    ['all', 'All', null, counts.all],
    ['solid', 'Solid', 'rgb(56,189,247)', counts.solid],
    ['nurbs', 'NURBS', 'rgb(166,140,250)', counts.nurbs],
    ['subd', 'SubD', 'rgb(250,191,36)', counts.subd],
    ['polygon', 'Poly', 'rgb(250,112,133)', counts.polygon],
  ];
  document.getElementById('repFilterBar').innerHTML = filters.map(([key, label, dot, cnt]) => {
    const dotHtml = dot ? `<span class="rf-dot" style="background:${dot};"></span>` : '';
    const dim = cnt === 0 && key !== 'all' ? 'opacity:0.45;' : '';
    return `<button class="rf-chip ${APP.repFilter===key?'active':''}" style="${dim}" onclick="APP.repFilter='${key}';renderOutliner();">${dotHtml}${label} <span>${cnt}</span></button>`;
  }).join('');

  const list = document.getElementById('bodyList');
  if (!shown.length) {
    list.innerHTML = `<div style="font-size:11px;color:var(--muted);padding:6px 4px;">No bodies match filter — click <b>All</b> or create one from the left rail.</div>`;
    updateExportButtons();
    return;
  }
  list.innerHTML = shown.map(b => {
    const sIdx = APP.selectedIds.indexOf(b.id);
    const cls = sIdx === 0 ? 'sel-primary' : (sIdx === 1 ? 'sel-tool' : '');
    const rgb = `rgb(${Math.round(b.color[0]*255)},${Math.round(b.color[1]*255)},${Math.round(b.color[2]*255)})`;
    const rc = repCss(b.rep);
    const tag = sIdx === 0 ? (APP.selectedIds.length === 2 ? ' [A]' : '') : (sIdx === 1 ? ' [B]' : '');
    const tip = b.rep ? `${b.rep.title} — ${b.rep.topo} | ${b.rep.math}` : b.badge;
    return `<div class="body-row ${cls}" data-id="${b.id}" title="${tip}" style="border-left-color:${rc.solid};">
      <span class="swatch" style="background:${rgb};opacity:${b.visible?1:0.3}"></span>
      <span class="b-name" style="opacity:${b.visible?1:0.45}">${b.name}${tag}</span>
      ${repPillHtml(b.rep, b.badge)}
      <button class="icon-btn" title="Toggle Visibility" onclick="event.stopPropagation();runCmd({op:'set_visible',id:${b.id},visible:${!b.visible}})">${b.visible?'👁':'○'}</button>
      <button class="icon-btn" title="Delete" onclick="event.stopPropagation();runCmd({op:'delete',id:${b.id}})">✕</button>
    </div>`;
  }).join('');

  list.querySelectorAll('.body-row').forEach(row => {
    row.onclick = (e) => {
      const id = parseInt(row.dataset.id, 10);
      APP.createTool = null;
      selectBody(id, e.shiftKey);
    };
  });
  updateExportButtons();
}

function selectBody(id, additive=false) {
  if (additive && APP.selectedIds.length >= 1) {
    if (APP.selectedIds.includes(id)) {
      APP.selectedIds = APP.selectedIds.filter(x => x !== id);
    } else {
      APP.selectedIds = [APP.selectedIds[0], id];
    }
  } else {
    APP.selectedIds = [id];
  }
  APP.pickedFace = null;
  APP.pickedEdges = null;
  renderOutliner();
  renderInspector();
}

function renderInspector() {
  updateExportButtons();
  const el = document.getElementById('inspector');

  // 1. Creation Tool Panel
  if (APP.createTool) {
    el.innerHTML = buildCreateToolHtml(APP.createTool);
    return;
  }

  // 2. Two-Body Boolean Context Panel (`Q` Workflow)
  if (APP.selectedIds.length === 2) {
    const a = APP.bodies.find(b => b.id === APP.selectedIds[0]);
    const b = APP.bodies.find(b => b.id === APP.selectedIds[1]);
    if (a && b) {
      const isSolid = x => x.rep && (x.rep.cat === 'solid_planar' || x.rep.cat === 'solid_curved');
      const warn = (!isSolid(a) || !isSolid(b))
        ? `<div style="font-size:10.5px;color:#fca5a5;background:rgba(248,113,113,0.12);border:1px solid rgba(248,113,113,0.35);border-radius:6px;padding:6px 8px;">Booleans require two closed Solids (<b>SOLID · BREP</b> or <b>SOLID · CURVED</b>), not open NURBS sheets or polygon meshes.</div>`
        : '';
      el.innerHTML = `
        <div class="sec-hd"><span>Boolean Operation (Q)</span><button class="icon-btn" onclick="APP.selectedIds.reverse();renderOutliner();renderInspector();">⇄ Swap</button></div>
        <div class="metric"><div class="metric-k">Target Solid [A] (Cyan)</div><div class="metric-v" style="display:flex;justify-content:space-between;align-items:center;gap:6px;"><span>${a.name}</span>${repPillHtml(a.rep, a.badge)}</div></div>
        <div class="metric"><div class="metric-k">Tool Solid [B] (Orange)</div><div class="metric-v" style="display:flex;justify-content:space-between;align-items:center;gap:6px;"><span>${b.name}</span>${repPillHtml(b.rep, b.badge)}</div></div>
        ${warn}
        <label style="display:flex;gap:6px;align-items:center;font-size:11px;cursor:pointer;">
          <input type="checkbox" id="chkKeepTool" /> Keep Tool Body [B]
        </label>
        <button class="btn btn-orange" onclick="doBoolean('difference')">Boolean Cut (A \\ B)</button>
        <div class="prop-grid">
          <button class="btn btn-primary" onclick="doBoolean('union')">Union (A ∪ B)</button>
          <button class="btn" onclick="doBoolean('intersection')">Intersect (A ∩ B)</button>
        </div>
        <button class="btn" onclick="APP.selectedIds=[];renderOutliner();renderInspector();">Clear Selection</button>
      `;
      return;
    }
  }

  // 3. Picked B-Rep Edge(s) Direct-Modeling Panel (Chamfer `C` + Rolling-Ball Fillet `B`!)
  if (APP.pickedEdges && APP.pickedEdges.edgeIndices.length > 0) {
    const body = APP.bodies.find(b => b.id === APP.pickedEdges.bodyId);
    if (body && body.pick_edges && body.pick_edges.length > 0) {
      const idxs = APP.pickedEdges.edgeIndices;
      const first = body.pick_edges.find(e => e.i === idxs[0]);
      const summary = idxs.length === 1 && first
        ? `Edge #${first.i} (${first.cvx ? 'Convex' : 'Concave'} ${first.ang.toFixed(1)}°)`
        : `${idxs.length} Edges Selected`;
      const lenStr = idxs.length === 1 && first ? first.len.toFixed(2) : `${idxs.length} chain`;
      el.innerHTML = `
        <div class="sec-hd"><span>Edge Modeling</span><span style="color:var(--gold)">${summary}</span></div>
        <div class="prop-grid">
          <div class="metric"><div class="metric-k">Solid</div><div class="metric-v" style="display:flex;align-items:center;gap:5px;flex-wrap:wrap;"><span>${body.name}</span>${repPillHtml(body.rep, body.badge)}</div></div>
          <div class="metric"><div class="metric-k">Length / Count</div><div class="metric-v">${lenStr}</div></div>
        </div>
        <label style="display:flex;gap:6px;align-items:center;font-size:11px;cursor:pointer;color:var(--text);">
          <input type="checkbox" ${APP.tangentProp?'checked':''} onchange="APP.tangentProp=this.checked;renderInspector();" />
          Tangent Propagation (auto-chain across premade fillets)
        </label>
        <div style="font-size:10.5px;color:var(--muted);">Tip: <b>Shift+Click</b> to add/remove more edges or tangent chains on this solid.</div>
        <div class="sec-hd" style="margin-top:2px;">Bevel Chamfer (C)</div>
        <div class="field">
          <label>Chamfer Setback Distance: <b id="chVal">0.30</b></label>
          <input type="range" id="chDist" min="0.05" max="1.20" step="0.05" value="0.30" oninput="document.getElementById('chVal').textContent=parseFloat(this.value).toFixed(2)" />
        </div>
        <button class="btn btn-gold" onclick="doChamferEdges(${body.id})">Apply Edge Chamfer (C)</button>
        <div class="sec-hd" style="margin-top:4px;">Rolling-Ball Edge Fillet (B)</div>
        <div class="field">
          <label>Fillet Radius R: <b id="flVal">0.25</b></label>
          <input type="range" id="flRad" min="0.03" max="1.20" step="0.02" value="0.25" oninput="document.getElementById('flVal').textContent=parseFloat(this.value).toFixed(2)" />
        </div>
        <div class="field">
          <label>Arc Smoothness (Segments): <b id="flSegVal">10</b></label>
          <input type="range" id="flSeg" min="6" max="16" step="2" value="10" oninput="document.getElementById('flSegVal').textContent=this.value" />
        </div>
        <button class="btn btn-primary" onclick="doFilletEdges(${body.id})">Apply Rolling-Ball Fillet (B)</button>
        <div class="prop-grid-3">
          <button class="btn" title="Expand current selection to full tangent-continuous edge chains" onclick="expandPickedTangentChains(${body.id})">Tangent</button>
          <button class="btn" onclick="selectAllConvexEdges(${body.id})">All Convex</button>
          <button class="btn" onclick="APP.pickedEdges=null;renderInspector();">Clear</button>
        </div>
      `;
      return;
    }
  }

  // 4. Picked B-Rep Face Direct-Modeling Panel (Push/Pull `E`, Shell `O`, Sketch-on-Face `K`!)
  if (APP.pickedFace) {
    const body = APP.bodies.find(b => b.id === APP.pickedFace.bodyId);
    const fm = body && body.faces ? body.faces.find(f => f.i === APP.pickedFace.faceIndex) : null;
    if (body && fm) {
      el.innerHTML = `
        <div class="sec-hd"><span>Face #${fm.i} Direct Modeling</span><span style="color:var(--orange)">TNP #${fm.tag}</span></div>
        <div class="prop-grid">
          <div class="metric"><div class="metric-k">Body</div><div class="metric-v" style="display:flex;align-items:center;gap:5px;flex-wrap:wrap;"><span>${body.name}</span>${repPillHtml(body.rep, body.badge)}</div></div>
          <div class="metric"><div class="metric-k">Outward Normal</div><div class="metric-v">${fm.n.map(v=>v.toFixed(2)).join(', ')}</div></div>
        </div>
        <button class="btn btn-gold" onclick="openSketchOnFace(${body.id},${fm.i})">✎ Sketch on This Face (K) — Boss / Pocket</button>
        <div class="sec-hd" style="margin-top:2px;">Push / Pull Face (E)</div>
        <div class="field">
          <label>Offset Distance (+Pull / -Push): <b id="ppVal">+0.60</b></label>
          <input type="range" id="ppDist" min="-2.0" max="2.5" step="0.1" value="0.6" oninput="const v=parseFloat(this.value);document.getElementById('ppVal').textContent=(v>=0?'+':'')+v.toFixed(2)" />
        </div>
        <button class="btn btn-primary" onclick="doPushPull(${body.id},${fm.i})">Apply Push / Pull Face</button>
        <div class="sec-hd" style="margin-top:4px;">Shell / Hollow Solid (O)</div>
        <div class="field">
          <label>Wall Thickness (opens Face #${fm.i}): <b id="shVal">0.30</b></label>
          <input type="range" id="shThick" min="0.10" max="1.00" step="0.02" value="0.30" oninput="document.getElementById('shVal').textContent=parseFloat(this.value).toFixed(2)" />
        </div>
        <button class="btn btn-orange" onclick="doShell(${body.id},${fm.i})">Shell Hollow (TNP Open Face)</button>
      `;
      return;
    }
  }

  // 5. Single Selected Body Inspector
  if (APP.selectedIds.length === 1) {
    const b = APP.bodies.find(x => x.id === APP.selectedIds[0]);
    if (b) {
      const sz = [b.aabb[3]-b.aabb[0], b.aabb[4]-b.aabb[1], b.aabb[5]-b.aabb[2]];
      const rc = repCss(b.rep);
      const repCardHtml = b.rep ? `
        <div class="rep-card" style="border-left-color:${rc.solid};background:${rc.bg};">
          <div class="rep-card-top">
            <span class="rep-card-title">${b.rep.title}</span>
            ${repPillHtml(b.rep, b.badge)}
          </div>
          <div class="rep-kv"><b>Topology:</b> ${b.rep.topo}</div>
          <div class="rep-kv"><b>Kernel Math:</b> ${b.rep.math}</div>
          <div class="rep-ops">${b.rep.ops}</div>
        </div>` : '';

      let extraHtml = '';
      if (b.badge === 'Class-A') {
        const cur = b.continuity || 'G3';
        extraHtml = `
          <div class="sec-hd">Class-A Continuity Alignment</div>
          <div class="seg-row">
            ${['RAW','G0','G1','G2','G3'].map(c => `<button class="seg ${cur===c?'active':''}" onclick="runCmd({op:'align_class_a',id:${b.id},continuity:'${c}',fair:true})">${c}</button>`).join('')}
          </div>`;
      } else if (b.badge === 'SubD') {
        const lv = b.levels ?? 1;
        const poly = !!b.polynomial;
        extraHtml = `
          <div class="sec-hd">SubD Conversion Mode</div>
          <div class="prop-grid">
            <button class="btn ${!poly?'btn-primary':''}" onclick="runCmd({op:'subd_update',id:${b.id},levels:${lv},polynomial:false})">G1 Gregory</button>
            <button class="btn ${poly?'btn-primary':''}" onclick="runCmd({op:'subd_update',id:${b.id},levels:${lv},polynomial:true})">Deg-5×5 STEP</button>
          </div>
          <div class="prop-grid-3">
            ${[0,1,2].map(l => `<button class="btn ${lv===l?'btn-orange':''}" onclick="runCmd({op:'subd_update',id:${b.id},levels:${l},polynomial:${poly}})">Level ${l}</button>`).join('')}
          </div>`;
      } else if (b.badge === 'B-Rep') {
        extraHtml = `
          <div class="prop-grid">
            <button class="btn" onclick="setSelectMode('face')">◈ Face Mode (2)</button>
            <button class="btn btn-gold" onclick="setSelectMode('edge')">╱ Edge Mode (3)</button>
          </div>
          <div style="font-size:10.5px;color:var(--muted);line-height:1.4;">
            Use <b>Face Mode (2)</b> for Push/Pull, Shell &amp; Sketch-on-Face, or <b>Edge Mode (3)</b> to Chamfer (C) &amp; Fillet (B) sharp edges.
          </div>`;
      } else if (b.badge === 'SDF') {
        extraHtml = `
          <button class="btn" onclick="toggleWire()">${APP.showWire ? 'Hide' : 'Show'} Polygon Wireframe (W)</button>`;
      }

      el.innerHTML = `
        <div class="sec-hd"><span>${b.name}</span><span style="color:var(--muted)">#${b.id}</span></div>
        ${repCardHtml}
        <div class="prop-grid">
          ${b.metrics.map(([k,v]) => `<div class="metric"><div class="metric-k">${k}</div><div class="metric-v">${v}</div></div>`).join('')}
        </div>
        <div class="metric"><div class="metric-k">Bounding Box (W × D × H)</div><div class="metric-v">${sz.map(v=>v.toFixed(2)).join(' × ')}</div></div>
        ${extraHtml}
        <div class="sec-hd">Move (or Drag RGB 3D Gizmo Arrows)</div>
        <div class="prop-grid-3">
          <input type="number" id="mvX" value="0" step="0.5" />
          <input type="number" id="mvY" value="0" step="0.5" />
          <input type="number" id="mvZ" value="0" step="0.5" />
        </div>
        <div class="prop-grid">
          <button class="btn btn-primary" onclick="doTranslate(${b.id})">Apply Move</button>
          <button class="btn" onclick="doScaleUniform(${b.id},1.2)">Scale 1.2×</button>
        </div>
        <div class="sec-hd">Rotate (Exact Kernel Pivot)</div>
        <div class="prop-grid-3">
          <button class="btn" onclick="runCmd({op:'rotate',id:${b.id},axis:'x',deg:90})">Rot X 90°</button>
          <button class="btn" onclick="runCmd({op:'rotate',id:${b.id},axis:'y',deg:90})">Rot Y 90°</button>
          <button class="btn" onclick="runCmd({op:'rotate',id:${b.id},axis:'z',deg:90})">Rot Z 90°</button>
        </div>
        <div class="prop-grid">
          <button class="btn" onclick="runCmd({op:'duplicate',id:${b.id}})">Duplicate</button>
          <button class="btn btn-danger" onclick="runCmd({op:'delete',id:${b.id}})">Delete (X)</button>
        </div>
      `;
      return;
    }
  }

  // 6. Default Quick-Help Card + Geometry Representation Guide
  el.innerHTML = `
    <div class="sec-hd">Geometry Representation Key</div>
    <div style="display:flex;flex-direction:column;gap:5px;font-size:10.5px;">
      <div class="leg-row">${repPillHtml({pill:'SOLID · BREP',rgb:[0.22,0.74,0.97]})}<span style="color:var(--muted)">Closed planar solid (Fillet/Shell/Bool)</span></div>
      <div class="leg-row">${repPillHtml({pill:'SOLID · CURVED',rgb:[0.20,0.83,0.60]})}<span style="color:var(--muted)">Closed analytic solid (Curved SSI Bool)</span></div>
      <div class="leg-row">${repPillHtml({pill:'NURBS',rgb:[0.65,0.55,0.98]})}<span style="color:var(--muted)">Open exact NURBS / Class-A sheet</span></div>
      <div class="leg-row">${repPillHtml({pill:'SUBD · NURBS',rgb:[0.98,0.75,0.14]})}<span style="color:var(--muted)">SubD cage → exact spline patches</span></div>
      <div class="leg-row">${repPillHtml({pill:'POLY MESH',rgb:[0.98,0.44,0.52]})}<span style="color:var(--muted)">Implicit SDF triangle polygon mesh</span></div>
    </div>
    <div class="prop-grid">
      <button class="btn ${APP.shaderMode===6?'btn-primary':''}" onclick="setShaderMode(APP.shaderMode===6?0:6)">${APP.shaderMode===6?'Exit Rep Colors':'Color by Rep (T)'}</button>
      <button class="btn ${APP.showWire?'btn-orange':''}" onclick="toggleWire()">${APP.showWire?'Hide Wireframe':'Show Wire (W)'}</button>
    </div>
    <div class="sec-hd" style="margin-top:2px;">Direct-Modeling Quick Guide</div>
    <div style="color:var(--muted);line-height:1.55;font-size:11px;">
      &bull; <b>Body Mode (1):</b> Drag <b>3D RGB Gizmo</b> or <b>Shift+Click</b> 2 Solids → <b>Boolean (Q)</b>.<br/>
      &bull; <b>Face Mode (2):</b> Drag <b>Orange Normal Arrow</b> to Push/Pull, <b>Shell (O)</b>, or <b>Sketch on Face (K)</b>.<br/>
      &bull; <b>Edge Mode (3):</b> Click or <b>Shift+Click</b> edges → <b>Chamfer (C)</b> or <b>Fillet (B)</b>.<br/>
      &bull; Left-Drag: Orbit &nbsp;|&nbsp; Right/Alt-Drag: Pan &nbsp;|&nbsp; Wheel: Zoom
    </div>
    <button class="btn btn-primary" onclick="openWorldSketchModal()">Open 2D Sketcher (K)</button>
  `;
}

function buildCreateToolHtml(tool) {
  if (tool === 'box') return `
    <div class="sec-hd"><span>Create B-Rep Box</span>${repPillHtml({pill:'SOLID · BREP',rgb:[0.22,0.74,0.97]})}</div>
    <div class="prop-grid-3">
      <div class="field"><label>Width</label><input type="number" id="cW" value="3.0" step="0.5"/></div>
      <div class="field"><label>Depth</label><input type="number" id="cD" value="3.0" step="0.5"/></div>
      <div class="field"><label>Height</label><input type="number" id="cH" value="2.0" step="0.5"/></div>
    </div>
    <div class="prop-grid-3">
      <div class="field"><label>X</label><input type="number" id="cX" value="0.0" step="0.5"/></div>
      <div class="field"><label>Y</label><input type="number" id="cY" value="0.0" step="0.5"/></div>
      <div class="field"><label>Z</label><input type="number" id="cZ" value="0.0" step="0.5"/></div>
    </div>
    <button class="btn btn-primary" onclick="submitCreate('box')">Create Planar B-Rep Solid</button>`;
  if (tool === 'cylinder') return `
    <div class="sec-hd"><span>Create Analytic Cylinder</span>${repPillHtml({pill:'SOLID · CURVED',rgb:[0.20,0.83,0.60]})}</div>
    <div class="prop-grid">
      <div class="field"><label>Radius</label><input type="number" id="cR" value="0.9" step="0.1"/></div>
      <div class="field"><label>Height</label><input type="number" id="cH" value="3.2" step="0.5"/></div>
    </div>
    <div class="prop-grid-3">
      <div class="field"><label>X</label><input type="number" id="cX" value="0.0" step="0.5"/></div>
      <div class="field"><label>Y</label><input type="number" id="cY" value="0.0" step="0.5"/></div>
      <div class="field"><label>Z</label><input type="number" id="cZ" value="-0.4" step="0.5"/></div>
    </div>
    <button class="btn btn-primary" onclick="submitCreate('cylinder')">Create Curved Cylinder Solid</button>`;
  if (tool === 'sphere') return `
    <div class="sec-hd"><span>Create Analytic Sphere</span>${repPillHtml({pill:'SOLID · CURVED',rgb:[0.20,0.83,0.60]})}</div>
    <div class="field"><label>Radius</label><input type="number" id="cR" value="1.8" step="0.2"/></div>
    <div class="prop-grid-3">
      <div class="field"><label>X</label><input type="number" id="cX" value="0.0" step="0.5"/></div>
      <div class="field"><label>Y</label><input type="number" id="cY" value="0.0" step="0.5"/></div>
      <div class="field"><label>Z</label><input type="number" id="cZ" value="1.8" step="0.5"/></div>
    </div>
    <button class="btn btn-primary" onclick="submitCreate('sphere')">Create Curved Sphere Solid</button>`;
  if (tool === 'revolve') return `
    <div class="sec-hd"><span>Rational NURBS Revolve</span>${repPillHtml({pill:'NURBS',rgb:[0.65,0.55,0.98]})}</div>
    <div class="prop-grid">
      <div class="field"><label>Base R</label><input type="number" id="cBR" value="1.8" step="0.1"/></div>
      <div class="field"><label>Neck R</label><input type="number" id="cNR" value="0.9" step="0.1"/></div>
    </div>
    <div class="prop-grid">
      <div class="field"><label>Height</label><input type="number" id="cH" value="3.8" step="0.2"/></div>
      <div class="field"><label>Sweep (°)</label><input type="number" id="cSw" value="300" step="15"/></div>
    </div>
    <button class="btn btn-primary" onclick="submitCreate('revolve')">Create NURBS Surface Sheet</button>`;
  if (tool === 'fillet') return `
    <div class="sec-hd"><span>Choi &amp; Ju Fillet Boss</span>${repPillHtml({pill:'NURBS',rgb:[0.65,0.55,0.98]})}</div>
    <div class="prop-grid">
      <div class="field"><label>Cylinder R</label><input type="number" id="cCR" value="1.3" step="0.1"/></div>
      <div class="field"><label>Fillet r</label><input type="number" id="cFR" value="0.42" step="0.05"/></div>
    </div>
    <button class="btn btn-primary" onclick="submitCreate('fillet')">Create Rolling-Ball NURBS Fillet</button>`;
  if (tool === 'class_a') return `
    <div class="sec-hd"><span>Class-A G3 Fender</span>${repPillHtml({pill:'NURBS · CLS-A',rgb:[0.76,0.52,0.99]})}</div>
    <div class="prop-grid">
      <div class="field"><label>Crown A</label><input type="number" id="cCA" value="0.4" step="0.1"/></div>
      <div class="field"><label>Crown B</label><input type="number" id="cCB" value="-0.8" step="0.1"/></div>
    </div>
    <div class="field"><label>Continuity</label>
      <select id="cCont"><option value="G3">G3 Curvature-Rate</option><option value="G2">G2 Curvature</option><option value="G1">G1 Tangent</option><option value="RAW">Unaligned</option></select>
    </div>
    <button class="btn btn-primary" onclick="submitCreate('class_a')">Create Class-A Bézier Sheet</button>`;
  if (tool === 'subd') return `
    <div class="sec-hd"><span>Catmull-Clark SubD</span>${repPillHtml({pill:'SUBD · NURBS',rgb:[0.98,0.75,0.14]})}</div>
    <div class="field"><label>Topology</label>
      <select id="cTopo"><option value="bipyramid">N-gonal Bipyramid (Arbitrary Valence)</option><option value="cube">Cube Cage (Valence-3)</option></select>
    </div>
    <div class="prop-grid">
      <div class="field"><label>Valence</label><input type="number" id="cVal" value="5" min="3" max="8"/></div>
      <div class="field"><label>Levels</label><input type="number" id="cLev" value="1" min="0" max="2"/></div>
    </div>
    <button class="btn btn-primary" onclick="submitCreate('subd')">Create SubD → Spline Body</button>`;
  return `
    <div class="sec-hd"><span>Implicit SDF Mesh</span>${repPillHtml({pill:'POLY MESH',rgb:[0.98,0.44,0.52]})}</div>
    <div class="field"><label>SDF Mode</label>
      <select id="cSdf"><option value="sharp">Sharp Box \\ Cyl (Sparse Octree QEF)</option><option value="gyroid">TPMS Gyroid Lattice</option></select>
    </div>
    <div class="prop-grid">
      <div class="field"><label>Blend k</label><input type="number" id="cK" value="0.0" step="0.05"/></div>
      <div class="field"><label>Grid Res</label><input type="number" id="cRes" value="32" step="4"/></div>
    </div>
    <button class="btn btn-primary" onclick="submitCreate('sdf')">Create Polygon SDF Mesh</button>`;
}

async function submitCreate(tool) {
  const num = id => parseFloat(document.getElementById(id).value);
  let cmd = null;
  if (tool === 'box') cmd = { op:'create_box', w:num('cW'), d:num('cD'), h:num('cH'), x:num('cX'), y:num('cY'), z:num('cZ') };
  else if (tool === 'cylinder') cmd = { op:'create_cylinder', r:num('cR'), h:num('cH'), x:num('cX'), y:num('cY'), z:num('cZ') };
  else if (tool === 'sphere') cmd = { op:'create_sphere', r:num('cR'), x:num('cX'), y:num('cY'), z:num('cZ') };
  else if (tool === 'revolve') cmd = { op:'create_revolve', base_r:num('cBR'), neck_r:num('cNR'), h:num('cH'), sweep_deg:num('cSw') };
  else if (tool === 'fillet') cmd = { op:'create_fillet_boss', cyl_r:num('cCR'), fillet_r:num('cFR') };
  else if (tool === 'class_a') cmd = { op:'create_class_a', crown_a:num('cCA'), crown_b:num('cCB'), continuity:document.getElementById('cCont').value, fair:true };
  else if (tool === 'subd') cmd = { op:'create_subd', topo:document.getElementById('cTopo').value, valence:num('cVal'), levels:num('cLev'), polynomial:true };
  else if (tool === 'sdf') cmd = { op:'create_sdf', mode:document.getElementById('cSdf').value, blend_k:num('cK'), res:num('cRes') };
  if (cmd) {
    APP.createTool = null;
    const d = await runCmd(cmd, false);
    if (d && d.bodies.length) selectBody(d.bodies[d.bodies.length - 1].id, false);
  }
}

function doBoolean(boolOp) {
  if (APP.selectedIds.length !== 2) return;
  const keep = document.getElementById('chkKeepTool')?.checked || false;
  const [target_id, tool_id] = APP.selectedIds;
  runCmd({ op: 'boolean', target_id, tool_id, bool_op: boolOp, keep_tool: keep }).then(d => {
    if (d) { APP.selectedIds = [target_id]; renderOutliner(); renderInspector(); }
  });
}
function doPushPull(id, face_index) {
  const distance = parseFloat(document.getElementById('ppDist').value);
  runCmd({ op: 'push_pull', id, face_index, distance }).then(() => { APP.pickedFace = null; renderInspector(); });
}
function doShell(id, face_index) {
  const thickness = parseFloat(document.getElementById('shThick').value);
  runCmd({ op: 'shell', id, face_index, thickness }).then(() => { APP.pickedFace = null; renderInspector(); });
}
function doChamferEdges(id) {
  if (!APP.pickedEdges || APP.pickedEdges.bodyId !== id) return;
  const distance = parseFloat(document.getElementById('chDist')?.value || '0.30');
  runCmd({ op: 'chamfer_edges', id, edges: APP.pickedEdges.edgeIndices, distance }).then(d => {
    if (d) { APP.pickedEdges = null; renderInspector(); }
  });
}
function doFilletEdges(id) {
  if (!APP.pickedEdges || APP.pickedEdges.bodyId !== id) return;
  const radius = parseFloat(document.getElementById('flRad')?.value || '0.30');
  const segments = parseInt(document.getElementById('flSeg')?.value || '8', 10);
  runCmd({ op: 'fillet_edges', id, edges: APP.pickedEdges.edgeIndices, radius, segments }).then(d => {
    if (d) { APP.pickedEdges = null; renderInspector(); }
  });
}
function edgeSelectionForHit(bodyId, edgeIndex) {
  const body = APP.bodies.find(b => b.id === bodyId);
  if (APP.tangentProp && body && body.pick_edges) {
    const em = body.pick_edges.find(e => e.i === edgeIndex);
    if (em && em.ch && em.ch.length > 1) return em.ch.slice();
  }
  return [edgeIndex];
}
function expandPickedTangentChains(id) {
  const body = APP.bodies.find(b => b.id === id);
  if (!body || !body.pick_edges || !APP.pickedEdges || APP.pickedEdges.bodyId !== id) return;
  const set = new Set(APP.pickedEdges.edgeIndices);
  for (const ei of APP.pickedEdges.edgeIndices) {
    const em = body.pick_edges.find(e => e.i === ei);
    if (em && em.ch) for (const c of em.ch) set.add(c);
  }
  APP.pickedEdges = { bodyId: id, edgeIndices: Array.from(set) };
  renderInspector();
}
function selectAllConvexEdges(id) {
  const body = APP.bodies.find(b => b.id === id);
  if (!body || !body.pick_edges) return;
  const all = body.pick_edges.filter(e => e.cvx).map(e => e.i);
  APP.pickedEdges = { bodyId: id, edgeIndices: all };
  renderInspector();
}
function doTranslate(id) {
  runCmd({ op:'translate', id, dx:parseFloat(document.getElementById('mvX').value)||0, dy:parseFloat(document.getElementById('mvY').value)||0, dz:parseFloat(document.getElementById('mvZ').value)||0 });
}
function doScaleUniform(id, s) { runCmd({ op:'scale', id, sx:s, sy:s, sz:s }); }

function doExport(fmt) {
  const q = APP.selectedIds.length === 1 ? ('?id=' + APP.selectedIds[0]) : '';
  window.location.href = `/api/export/${fmt}${q}`;
}

// ===================== Interactive 2D Sketch Modal (World XY & Sketch-on-Face) =====================
let sketchPts = [[-2,-1.5],[2.5,-1.5],[2.5,0.5],[0.5,0.5],[0.5,2.0],[-2,2.0]];
let sketchTargetFace = null; // null = World XY, or { bodyId, faceIndex, bodyName, refPoly: [[x,y],...] }
let faceSketchOp = 'cut';
let sketchScale = 42;
const skCanvas = document.getElementById('sketchCanvas');
const skCtx = skCanvas.getContext('2d');

function openWorldSketchModal() {
  sketchTargetFace = null;
  sketchScale = 42;
  document.getElementById('skHeader').textContent = '2D World XY Sketch Plane (Click Grid to Draw — 0.25u Snap)';
  document.getElementById('skFaceModeWrap').style.display = 'none';
  document.getElementById('skZWrap').style.display = 'flex';
  document.getElementById('skDepth').value = '2.0';
  document.getElementById('skDepthVal').textContent = '2.00';
  document.getElementById('skDraft').value = '3.0';
  document.getElementById('skDraftVal').textContent = '3.0°';
  document.getElementById('skSubmitBtn').textContent = 'Extrude Profile to 3D Solid (E)';
  document.getElementById('skPresets').innerHTML = `
    <button class="btn" onclick="setSketchPreset('l_shape')">L-Bracket</button>
    <button class="btn" onclick="setSketchPreset('hex')">Hex Flange</button>
    <button class="btn" onclick="setSketchPreset('star')">Star Plate</button>
    <button class="btn btn-orange" onclick="extrudeGcsBracket()">2D GCS Bracket</button>
  `;
  document.getElementById('sketchModal').classList.add('open');
  setSketchTab('free');
  drawSketchCanvas();
}

function openSketchOnFace(bodyId, faceIndex) {
  const body = APP.bodies.find(b => b.id === bodyId);
  const fm = body && body.faces ? body.faces.find(f => f.i === faceIndex) : null;
  if (!body || !fm) return;
  const refPoly = fm.poly || [];
  // Auto-scale canvas to fit the clicked face nicely
  let maxExt = 1.5;
  for (const [x,y] of refPoly) maxExt = Math.max(maxExt, Math.abs(x), Math.abs(y));
  sketchScale = Math.min(110, Math.max(24, 155 / maxExt));
  sketchTargetFace = { bodyId, faceIndex, bodyName: body.name, refPoly };

  // Seed a clean centered rectangle inside the face
  const r = +(maxExt * 0.45).toFixed(2);
  sketchPts = [[-r,-r],[r,-r],[r,r],[-r,r]];
  faceSketchOp = 'cut';
  setFaceSketchOp('cut');

  document.getElementById('skHeader').textContent = `Sketch on Face #${faceIndex} (${body.name}) — Dashed = Face Outline`;
  document.getElementById('skFaceModeWrap').style.display = 'block';
  document.getElementById('skZWrap').style.display = 'none';
  document.getElementById('skDepth').value = '0.8';
  document.getElementById('skDepthVal').textContent = '0.80';
  document.getElementById('skDraft').value = '0.0';
  document.getElementById('skDraftVal').textContent = '0.0°';
  document.getElementById('skPresets').innerHTML = `
    <button class="btn" onclick="setFacePreset('rect')">Centered Rect</button>
    <button class="btn" onclick="setFacePreset('oct')">Octagon</button>
    <button class="btn" onclick="setFacePreset('slot')">Slot</button>
    <button class="btn" onclick="setFacePreset('l_small')">L-Pocket</button>
  `;
  document.getElementById('sketchModal').classList.add('open');
  setSketchTab('free');
  drawSketchCanvas();
}

function setFaceSketchOp(op) {
  faceSketchOp = op;
  document.getElementById('skModeCut').className = 'btn ' + (op === 'cut' ? 'btn-orange' : '');
  document.getElementById('skModeBoss').className = 'btn ' + (op === 'boss' ? 'btn-primary' : '');
  document.getElementById('skSubmitBtn').textContent =
    op === 'boss' ? 'Extrude Boss (+ Union) on Face' : 'Cut Pocket (− Difference) into Face';
}

function setFacePreset(kind) {
  let maxExt = 1.6;
  if (sketchTargetFace && sketchTargetFace.refPoly.length) {
    maxExt = 0.5;
    for (const [x,y] of sketchTargetFace.refPoly) maxExt = Math.max(maxExt, Math.abs(x), Math.abs(y));
  }
  const r = +(maxExt * 0.48).toFixed(2);
  if (kind === 'rect') sketchPts = [[-r,-r*0.75],[r,-r*0.75],[r,r*0.75],[-r,r*0.75]];
  else if (kind === 'oct') {
    sketchPts = [];
    for (let k=0;k<8;k++) { const a=k*Math.PI/4; sketchPts.push([+(r*Math.cos(a)).toFixed(2), +(r*Math.sin(a)).toFixed(2)]); }
  } else if (kind === 'slot') {
    sketchPts = [[-r*1.1,-r*0.35],[r*1.1,-r*0.35],[r*1.1,r*0.35],[-r*1.1,r*0.35]];
  } else {
    sketchPts = [[-r,-r],[r,-r],[r,0],[0,0],[0,r],[-r,r]];
  }
  drawSketchCanvas();
}

function closeSketch() { document.getElementById('sketchModal').classList.remove('open'); }
function sketchUndoPt() { sketchPts.pop(); drawSketchCanvas(); }
function sketchClear() { sketchPts = []; drawSketchCanvas(); }
function setSketchPreset(kind) {
  if (kind === 'l_shape') sketchPts = [[-2,-1.5],[2.5,-1.5],[2.5,0.2],[0.2,0.2],[0.2,2.2],[-2,2.2]];
  else if (kind === 'hex') {
    sketchPts = [];
    for (let k=0;k<6;k++) { const a=k*Math.PI/3; sketchPts.push([+(2.2*Math.cos(a)).toFixed(2), +(2.2*Math.sin(a)).toFixed(2)]); }
  } else if (kind === 'star') {
    sketchPts = [];
    for (let k=0;k<10;k++) { const a=k*Math.PI/5, r=(k%2===0)?2.4:1.1; sketchPts.push([+(r*Math.cos(a)).toFixed(2), +(r*Math.sin(a)).toFixed(2)]); }
  }
  drawSketchCanvas();
}

function drawSketchCanvas() {
  const W = skCanvas.width, H = skCanvas.height, sc = sketchScale;
  const toPx = ([x,y]) => [W*0.5 + x*sc, H*0.5 - y*sc];
  skCtx.clearRect(0, 0, W, H);

  // Adaptive grid
  const maxG = Math.ceil(Math.max(W, H) / (2 * sc)) + 1;
  const step = sc > 60 ? 0.25 : 0.5;
  skCtx.strokeStyle = 'rgba(255,255,255,0.06)'; skCtx.lineWidth = 1;
  for (let g=-maxG; g<=maxG; g+=step) {
    const [px] = toPx([g,0]); skCtx.beginPath(); skCtx.moveTo(px,0); skCtx.lineTo(px,H); skCtx.stroke();
    const [,py] = toPx([0,g]); skCtx.beginPath(); skCtx.moveTo(0,py); skCtx.lineTo(W,py); skCtx.stroke();
  }
  // Local U / V axes
  skCtx.strokeStyle = 'rgba(239,68,68,0.42)'; skCtx.beginPath(); skCtx.moveTo(0,H*0.5); skCtx.lineTo(W,H*0.5); skCtx.stroke();
  skCtx.strokeStyle = 'rgba(34,197,94,0.42)'; skCtx.beginPath(); skCtx.moveTo(W*0.5,0); skCtx.lineTo(W*0.5,H); skCtx.stroke();

  // Reference face boundary when Sketch-on-Face is active!
  if (sketchTargetFace && sketchTargetFace.refPoly.length >= 3) {
    skCtx.save();
    skCtx.setLineDash([6, 4]);
    skCtx.beginPath();
    sketchTargetFace.refPoly.forEach((p, i) => {
      const [px, py] = toPx(p);
      if (i===0) skCtx.moveTo(px, py); else skCtx.lineTo(px, py);
    });
    skCtx.closePath();
    skCtx.fillStyle = 'rgba(251, 191, 36, 0.06)'; skCtx.fill();
    skCtx.strokeStyle = 'rgba(251, 191, 36, 0.72)'; skCtx.lineWidth = 1.6; skCtx.stroke();
    skCtx.restore();
  }

  if (sketchPts.length > 0) {
    skCtx.beginPath();
    sketchPts.forEach((p, i) => {
      const [px, py] = toPx(p);
      if (i===0) skCtx.moveTo(px, py); else skCtx.lineTo(px, py);
    });
    if (sketchPts.length >= 3) {
      skCtx.closePath();
      skCtx.fillStyle = (sketchTargetFace && faceSketchOp === 'cut')
        ? 'rgba(251, 146, 60, 0.18)' : 'rgba(56, 189, 248, 0.16)';
      skCtx.fill();
    }
    skCtx.strokeStyle = (sketchTargetFace && faceSketchOp === 'cut') ? '#fb923c' : '#38bdf8';
    skCtx.lineWidth = 2; skCtx.stroke();
    sketchPts.forEach((p, i) => {
      const [px, py] = toPx(p);
      skCtx.beginPath(); skCtx.arc(px, py, 4.5, 0, Math.PI*2);
      skCtx.fillStyle = i===0 ? '#fbbf24' : '#e6edf7'; skCtx.fill();
    });
  }
  document.getElementById('skPtCount').textContent = sketchPts.length + ' pts';
}

skCanvas.onclick = e => {
  const rect = skCanvas.getBoundingClientRect();
  const px = (e.clientX - rect.left) * (skCanvas.width / rect.width);
  const py = (e.clientY - rect.top) * (skCanvas.height / rect.height);
  const snap = sketchScale > 60 ? 4 : 2; // 0.25 or 0.5 grid snap
  const x = Math.round(((px - skCanvas.width*0.5) / sketchScale) * snap) / snap;
  const y = Math.round(((skCanvas.height*0.5 - py) / sketchScale) * snap) / snap;
  sketchPts.push([x, y]);
  drawSketchCanvas();
};

function submitSketchModal() {
  if (sketchPts.length < 3) { setToast('Click at least 3 points on the sketch grid', true); return; }
  const flat = [];
  sketchPts.forEach(([x,y]) => { flat.push(x, y); });
  const depth = parseFloat(document.getElementById('skDepth').value);
  const draft_deg = parseFloat(document.getElementById('skDraft').value);

  if (sketchTargetFace) {
    const { bodyId, faceIndex } = sketchTargetFace;
    closeSketch();
    runCmd({ op:'sketch_on_face', id:bodyId, face_index:faceIndex, points:flat, depth, draft_deg, mode:faceSketchOp }).then(() => {
      APP.pickedFace = null; renderInspector();
    });
  } else {
    const z = parseFloat(document.getElementById('skZ').value) || 0;
    closeSketch();
    runCmd({ op:'create_sketch_extrude', preset:'custom', points:flat, depth, draft_deg, z }).then(d => {
      if (d && d.bodies.length) selectBody(d.bodies[d.bodies.length - 1].id, false);
    });
  }
}

function extrudeGcsBracket() {
  const depth = parseFloat(document.getElementById('skDepth').value);
  const draft_deg = parseFloat(document.getElementById('skDraft').value);
  const z = parseFloat(document.getElementById('skZ').value) || 0;
  closeSketch();
  runCmd({ op:'create_sketch_extrude', preset:'bracket', w:5.4, h:3.8, chamfer:1.15, depth, draft_deg, z }).then(d => {
    if (d && d.bodies.length) selectBody(d.bodies[d.bodies.length - 1].id, false);
  });
}

// Live Parametric 2D GCS Solver Tab
let gcsState = { w: 4.8, h: 3.4, chamfer: 1.0, angle_deg: 45, stem_w: 1.6, flange_h: 1.0, leg: 1.3 };
let gcsTimer = null;

function setSketchTab(tab) {
  const isGcs = tab === 'gcs';
  document.getElementById('skTabFree').className = 'btn ' + (!isGcs ? 'btn-primary' : '');
  document.getElementById('skTabGcs').className = 'btn ' + (isGcs ? 'btn-gold' : '');
  document.getElementById('skFreePanel').style.display = isGcs ? 'none' : 'flex';
  document.getElementById('skGcsPanel').style.display = isGcs ? 'flex' : 'none';
  if (isGcs) {
    renderGcsSliders();
    solveGcsLive();
  }
}

function gcsSlider(id, label, val, min, max, step) {
  return `<div class="field"><label>${label}: <b id="gv_${id}">${Number(val).toFixed(2)}</b></label>`
    + `<input type="range" min="${min}" max="${max}" step="${step}" value="${val}" `
    + `oninput="gcsState.${id}=parseFloat(this.value);document.getElementById('gv_${id}').textContent=gcsState.${id}.toFixed(2);scheduleGcsSolve();" /></div>`;
}

function renderGcsSliders() {
  const tpl = document.getElementById('gcsTpl').value;
  const wrap = document.getElementById('gcsSliders');
  const maxDim = sketchTargetFace ? 4.0 : 8.0;
  if (tpl === 't_slot') {
    wrap.innerHTML =
      gcsSlider('w', 'Flange Width (Sym)', gcsState.w, 1.6, maxDim, 0.1) +
      gcsSlider('h', 'Total Height', gcsState.h, 1.4, maxDim * 0.85, 0.1) +
      gcsSlider('stem_w', 'Stem Width (Sym)', gcsState.stem_w, 0.5, maxDim * 0.6, 0.1) +
      gcsSlider('flange_h', 'Flange Thickness', gcsState.flange_h, 0.35, maxDim * 0.4, 0.05);
  } else if (tpl === 'l_angle') {
    wrap.innerHTML =
      gcsSlider('w', 'Base Width', gcsState.w, 1.6, maxDim, 0.1) +
      gcsSlider('h', 'Side Height', gcsState.h, 1.6, maxDim, 0.1) +
      gcsSlider('leg', 'Equal Leg Thickness', gcsState.leg, 0.4, maxDim * 0.45, 0.05);
  } else {
    wrap.innerHTML =
      gcsSlider('w', 'Width (GCS Dist)', gcsState.w, 1.6, maxDim, 0.1) +
      gcsSlider('h', 'Height (GCS Dist)', gcsState.h, 1.6, maxDim, 0.1) +
      gcsSlider('chamfer', 'Chamfer Leg', gcsState.chamfer, 0.25, maxDim * 0.35, 0.05) +
      gcsSlider('angle_deg', 'Chamfer Angle (°)', gcsState.angle_deg, 25, 65, 1);
  }
}

function scheduleGcsSolve() {
  if (gcsTimer) clearTimeout(gcsTimer);
  gcsTimer = setTimeout(solveGcsLive, 24);
}

async function solveGcsLive() {
  const tpl = document.getElementById('gcsTpl').value;
  const payload = Object.assign({ template: tpl }, gcsState);
  try {
    const r = await fetch('/api/gcs', {
      method: 'POST',
      headers: { 'Content-Type': 'application/json' },
      body: JSON.stringify(payload)
    });
    const d = await r.json();
    if (!d.ok) {
      document.getElementById('gcsStatus').textContent = 'Err';
      document.getElementById('gcsStatus').style.color = 'var(--red)';
      return;
    }
    sketchPts = d.points;
    document.getElementById('gcsStatus').textContent = `${d.residual.toExponential(1)} · ${d.iterations} it · ${d.ms.toFixed(2)}ms`;
    document.getElementById('gcsStatus').style.color = 'var(--green)';
    drawSketchCanvas();
  } catch (e) {
    console.error(e);
  }
}

// ===================== WebGL2 Renderer & Picking =====================
const canvas = document.getElementById('glCanvas');
const gl = canvas.getContext('webgl2', { antialias: true });

const VS_SURF = `#version 300 es
layout(location=0) in vec3 aPos;
layout(location=1) in vec3 aNrm;
layout(location=2) in vec2 aKH;
uniform mat4 uMVP;
uniform vec3 uOffset;
out vec3 vPos; out vec3 vNrm; out vec2 vKH;
void main() { vec3 p = aPos + uOffset; vPos = p; vNrm = normalize(aNrm); vKH = aKH; gl_Position = uMVP * vec4(p, 1.0); }`;

const FS_SURF = `#version 300 es
precision highp float;
in vec3 vPos; in vec3 vNrm; in vec2 vKH;
uniform vec3 uCamPos; uniform vec3 uColor; uniform int uMode; uniform int uSelState;
out vec4 fragColor;
vec3 turbo(float v) {
  float t = clamp(v * 0.5 + 0.5, 0.0, 1.0);
  vec3 c0=vec3(0.08,0.25,0.85), c1=vec3(0.05,0.78,0.82), c2=vec3(0.18,0.82,0.35), c3=vec3(0.98,0.82,0.14), c4=vec3(0.90,0.16,0.14);
  if (t<0.25) return mix(c0,c1,t*4.0); if (t<0.5) return mix(c1,c2,(t-0.25)*4.0);
  if (t<0.75) return mix(c2,c3,(t-0.5)*4.0); return mix(c3,c4,(t-0.75)*4.0);
}
void main() {
  vec3 N = normalize(gl_FrontFacing ? vNrm : -vNrm);
  vec3 V = normalize(uCamPos - vPos);
  vec3 L1 = normalize(vec3(0.55, 0.72, 0.92));
  vec3 L2 = normalize(vec3(-0.70, -0.45, 0.45));
  float ndl1 = max(dot(N, L1), 0.0);
  float ndl2 = max(dot(N, L2), 0.0);
  float hemi = 0.5 + 0.5 * N.z;
  float fres = pow(1.0 - max(dot(N, V), 0.0), 3.0);
  float spec = pow(max(dot(N, normalize(L1 + V)), 0.0), 42.0);
  vec3 base = uColor;
  if (uSelState == 1) base = mix(base, vec3(0.28, 0.78, 0.98), 0.28);
  else if (uSelState == 2) base = mix(base, vec3(0.98, 0.58, 0.22), 0.34);

  if (uMode == 0) {
    // Satin Studio Clay MatCap
    vec3 col = base * (0.26 + 0.22 * hemi + 0.62 * ndl1 + 0.22 * ndl2) + vec3(0.24) * spec + vec3(0.18, 0.25, 0.34) * fres;
    fragColor = vec4(col, 1.0);
  } else if (uMode == 1) {
    vec3 R = reflect(-V, N);
    float s = sin(acos(clamp(R.z, -1.0, 1.0)) * 16.0);
    float aa = max(fwidth(s), 0.02);
    float band = smoothstep(-aa, aa, s);
    fragColor = vec4(mix(vec3(0.06,0.07,0.10), vec3(0.95,0.97,1.0), band) * (0.88 + 0.12 * ndl1), 1.0);
  } else if (uMode == 2) {
    float cc = pow(max(dot(N, normalize(L1 + V)), 0.0), 150.0) * 0.95;
    fragColor = vec4(base * (0.28 + 0.65 * ndl1) + vec3(1.0) * cc + vec3(0.3,0.5,0.8) * fres * 0.6, 1.0);
  } else if (uMode == 3) {
    fragColor = vec4(turbo(vKH.x * 8.0) * (0.65 + 0.35 * ndl1), 1.0);
  } else if (uMode == 4) {
    fragColor = vec4(N * 0.5 + 0.5, 1.0);
  } else {
    fragColor = vec4(base * (0.35 + 0.55 * ndl1) + vec3(0.2, 0.5, 0.8) * fres, 0.42);
  }
}`;

const VS_LINE = `#version 300 es
layout(location=0) in vec3 aPos;
uniform mat4 uMVP;
uniform vec3 uOffset;
void main() { gl_Position = uMVP * vec4(aPos + uOffset, 1.0); }`;
const FS_LINE = `#version 300 es
precision highp float; uniform vec4 uColor; out vec4 fragColor;
void main() { fragColor = uColor; }`;

function compileProg(v, f) {
  const vs = gl.createShader(gl.VERTEX_SHADER); gl.shaderSource(vs, v); gl.compileShader(vs);
  const fs = gl.createShader(gl.FRAGMENT_SHADER); gl.shaderSource(fs, f); gl.compileShader(fs);
  const p = gl.createProgram(); gl.attachShader(p, vs); gl.attachShader(p, fs); gl.linkProgram(p);
  return p;
}
const progSurf = compileProg(VS_SURF, FS_SURF);
const progLine = compileProg(VS_LINE, FS_LINE);

function decodeB64(b64) {
  if (!b64) return new Uint8Array(0);
  const bin = atob(b64), out = new Uint8Array(bin.length);
  for (let i=0;i<bin.length;i++) out[i] = bin.charCodeAt(i);
  return out;
}

function buildLineVao(floatArr) {
  const vao = gl.createVertexArray(); gl.bindVertexArray(vao);
  const buf = gl.createBuffer(); gl.bindBuffer(gl.ARRAY_BUFFER, buf);
  gl.bufferData(gl.ARRAY_BUFFER, new Float32Array(floatArr), gl.STATIC_DRAW);
  gl.enableVertexAttribArray(0); gl.vertexAttribPointer(0, 3, gl.FLOAT, false, 0, 0);
  return { vao, buf, count: floatArr.length / 3 };
}
const gridVerts = [];
for (let i=-12; i<=12; i++) {
  if (i === 0) continue;
  gridVerts.push(i, -12, 0, i, 12, 0, -12, i, 0, 12, i, 0);
}
const gridGpu = buildLineVao(gridVerts);
const axisX = buildLineVao([-12,0,0, 12,0,0]);
const axisY = buildLineVao([0,-12,0, 0,12,0]);
const axisZ = buildLineVao([0,0,0, 0,0,5]);

// Dynamic line buffer for highlighting picked sharp edges
const dynEdgeVao = gl.createVertexArray();
gl.bindVertexArray(dynEdgeVao);
const dynEdgeBuf = gl.createBuffer();
gl.bindBuffer(gl.ARRAY_BUFFER, dynEdgeBuf);
gl.enableVertexAttribArray(0);
gl.vertexAttribPointer(0, 3, gl.FLOAT, false, 0, 0);

function rebuildAllGpuBuffers() {
  for (const g of APP.gpuBodies.values()) {
    gl.deleteVertexArray(g.vao); gl.deleteVertexArray(g.edgeVao); gl.deleteVertexArray(g.cageVao);
    if (g.wireVao) gl.deleteVertexArray(g.wireVao);
    if (g.faceMap) for (const fg of g.faceMap.values()) gl.deleteVertexArray(fg.vao);
    g.bufs.forEach(b => gl.deleteBuffer(b));
  }
  APP.gpuBodies.clear();

  for (const b of APP.bodies) {
    const pos = new Float32Array(decodeB64(b.pos).buffer);
    const nrm = new Float32Array(decodeB64(b.nrm).buffer);
    const kh  = new Float32Array(decodeB64(b.kh).buffer);
    const idx = new Uint32Array(decodeB64(b.idx).buffer);
    const tface = new Int32Array(decodeB64(b.tface).buffer);
    const edges = new Float32Array(decodeB64(b.edges).buffer);
    const cage  = new Float32Array(decodeB64(b.cage).buffer);

    const bufs = [];
    const vao = gl.createVertexArray(); gl.bindVertexArray(vao);
    const bindA = (loc, data, sz) => {
      const bf = gl.createBuffer(); bufs.push(bf);
      gl.bindBuffer(gl.ARRAY_BUFFER, bf); gl.bufferData(gl.ARRAY_BUFFER, data, gl.STATIC_DRAW);
      gl.enableVertexAttribArray(loc); gl.vertexAttribPointer(loc, sz, gl.FLOAT, false, 0, 0);
      return bf;
    };
    const posBuf = bindA(0, pos, 3); bindA(1, nrm, 3); bindA(2, kh, 2);
    const ibo = gl.createBuffer(); bufs.push(ibo);
    gl.bindBuffer(gl.ELEMENT_ARRAY_BUFFER, ibo); gl.bufferData(gl.ELEMENT_ARRAY_BUFFER, idx, gl.STATIC_DRAW);

    // Triangle mesh wireframe index buffer (for inspecting polygon / tessellation triangles)
    const wireIdx = new Uint32Array(idx.length * 2);
    for (let t = 0, w = 0; t + 2 < idx.length; t += 3, w += 6) {
      wireIdx[w] = idx[t]; wireIdx[w+1] = idx[t+1];
      wireIdx[w+2] = idx[t+1]; wireIdx[w+3] = idx[t+2];
      wireIdx[w+4] = idx[t+2]; wireIdx[w+5] = idx[t];
    }
    const wireVao = gl.createVertexArray(); gl.bindVertexArray(wireVao);
    gl.bindBuffer(gl.ARRAY_BUFFER, posBuf);
    gl.enableVertexAttribArray(0); gl.vertexAttribPointer(0, 3, gl.FLOAT, false, 0, 0);
    const wireIbo = gl.createBuffer(); bufs.push(wireIbo);
    gl.bindBuffer(gl.ELEMENT_ARRAY_BUFFER, wireIbo); gl.bufferData(gl.ELEMENT_ARRAY_BUFFER, wireIdx, gl.STATIC_DRAW);

    const makeLines = (arr) => {
      const v = gl.createVertexArray(); gl.bindVertexArray(v);
      const bf = gl.createBuffer(); bufs.push(bf);
      gl.bindBuffer(gl.ARRAY_BUFFER, bf); gl.bufferData(gl.ARRAY_BUFFER, arr, gl.STATIC_DRAW);
      gl.enableVertexAttribArray(0); gl.vertexAttribPointer(0, 3, gl.FLOAT, false, 0, 0);
      return v;
    };
    const edgeVao = makeLines(edges);
    const cageVao = makeLines(cage);

    const faceMap = new Map();
    if (b.faces) {
      for (const fm of b.faces) {
        const segArr = new Float32Array(decodeB64(fm.segs).buffer);
        const fvao = makeLines(segArr);
        faceMap.set(fm.i, { vao: fvao, count: segArr.length / 3 });
      }
    }

    APP.gpuBodies.set(b.id, {
      vao, ibo, triCount: idx.length, wireVao, wireIbo, wireCount: wireIdx.length,
      edgeVao, edgeCount: edges.length/3,
      cageVao, cageCount: cage.length/3, faceMap, bufs, pos, idx, tface
    });
  }
}

// ===================== Math, Raycast Body/Face Picking & Screen-Space Edge Picking =====================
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
    -(xx*eye[0]+xy*eye[1]+xz*eye[2]), -(yx*eye[0]+yy*eye[1]+yz*eye[2]), -(zx*eye[0]+zy*eye[1]+zz*eye[2]), 1
  ]);
}
function projectToScreen(pt, mvp, rect) {
  const x = pt[0], y = pt[1], z = pt[2];
  const cx = mvp[0]*x + mvp[4]*y + mvp[8]*z + mvp[12];
  const cy = mvp[1]*x + mvp[5]*y + mvp[9]*z + mvp[13];
  const cz = mvp[2]*x + mvp[6]*y + mvp[10]*z + mvp[14];
  const cw = mvp[3]*x + mvp[7]*y + mvp[11]*z + mvp[15];
  if (cw <= 1e-4) return null;
  const sx = rect.left + (cx / cw * 0.5 + 0.5) * rect.width;
  const sy = rect.top + (1 - (cy / cw * 0.5 + 0.5)) * rect.height;
  return [sx, sy, cz / cw];
}
function pickEdgeAtScreen(clientX, clientY) {
  if (!APP.lastMvp) return null;
  const rect = canvas.getBoundingClientRect();
  let best = null;
  const maxPx = 15.0;
  for (const b of APP.bodies) {
    if (!b.visible || !b.pick_edges || !b.pick_edges.length) continue;
    for (const e of b.pick_edges) {
      const pa = projectToScreen(e.a, APP.lastMvp, rect);
      const pb = projectToScreen(e.b, APP.lastMvp, rect);
      if (!pa || !pb) continue;
      const vx = pb[0] - pa[0], vy = pb[1] - pa[1];
      const len2 = vx*vx + vy*vy;
      let t = len2 > 1e-6 ? ((clientX - pa[0])*vx + (clientY - pa[1])*vy) / len2 : 0;
      t = Math.max(0, Math.min(1, t));
      const qx = pa[0] + t * vx, qy = pa[1] + t * vy;
      const dist = Math.hypot(clientX - qx, clientY - qy);
      const depth = pa[2] + t * (pb[2] - pa[2]);
      if (dist <= maxPx) {
        const score = dist + depth * 6.0;
        if (!best || score < best.score) {
          best = { score, bodyId: b.id, edgeIndex: e.i };
        }
      }
    }
  }
  return best;
}

function getCameraBasis() {
  const eye = [
    cam.target[0] + cam.dist * Math.cos(cam.pitch) * Math.cos(cam.yaw),
    cam.target[1] + cam.dist * Math.cos(cam.pitch) * Math.sin(cam.yaw),
    cam.target[2] + cam.dist * Math.sin(cam.pitch)
  ];
  let fx=cam.target[0]-eye[0], fy=cam.target[1]-eye[1], fz=cam.target[2]-eye[2];
  let fl=Math.hypot(fx,fy,fz)||1; fx/=fl; fy/=fl; fz/=fl;
  let rx=fy*1-fz*0, ry=fz*0-fx*1, rz=fx*0-fy*0;
  let rl=Math.hypot(rx,ry,rz)||1; rx/=rl; ry/=rl; rz/=rl;
  let ux=ry*fz-rz*fy, uy=rz*fx-rx*fz, uz=rx*fy-ry*fx;
  return { eye, fwd:[fx,fy,fz], right:[rx,ry,rz], up:[ux,uy,uz] };
}

function rayTriIntersect(orig, dir, v0, v1, v2) {
  const e1=[v1[0]-v0[0], v1[1]-v0[1], v1[2]-v0[2]];
  const e2=[v2[0]-v0[0], v2[1]-v0[1], v2[2]-v0[2]];
  const h=[dir[1]*e2[2]-dir[2]*e2[1], dir[2]*e2[0]-dir[0]*e2[2], dir[0]*e2[1]-dir[1]*e2[0]];
  const a=e1[0]*h[0]+e1[1]*h[1]+e1[2]*h[2];
  if (Math.abs(a) < 1e-8) return null;
  const f = 1/a;
  const s=[orig[0]-v0[0], orig[1]-v0[1], orig[2]-v0[2]];
  const u = f*(s[0]*h[0]+s[1]*h[1]+s[2]*h[2]);
  if (u < 0 || u > 1) return null;
  const q=[s[1]*e1[2]-s[2]*e1[1], s[2]*e1[0]-s[0]*e1[2], s[0]*e1[1]-s[1]*e1[0]];
  const v = f*(dir[0]*q[0]+dir[1]*q[1]+dir[2]*q[2]);
  if (v < 0 || u + v > 1) return null;
  const t = f*(e2[0]*q[0]+e2[1]*q[1]+e2[2]*q[2]);
  return t > 1e-4 ? t : null;
}

function pickAtScreen(clientX, clientY) {
  const rect = canvas.getBoundingClientRect();
  const ndcX = ((clientX - rect.left) / rect.width) * 2 - 1;
  const ndcY = 1 - ((clientY - rect.top) / rect.height) * 2;
  const aspect = rect.width / Math.max(rect.height, 1);
  const tanHalf = Math.tan(0.75 * 0.5);
  const { eye, fwd, right, up } = getCameraBasis();
  let dx = fwd[0] + ndcX * aspect * tanHalf * right[0] + ndcY * tanHalf * up[0];
  let dy = fwd[1] + ndcX * aspect * tanHalf * right[1] + ndcY * tanHalf * up[1];
  let dz = fwd[2] + ndcX * aspect * tanHalf * right[2] + ndcY * tanHalf * up[2];
  const dl = Math.hypot(dx,dy,dz)||1; const dir = [dx/dl, dy/dl, dz/dl];

  let best = null;
  for (const b of APP.bodies) {
    if (!b.visible) continue;
    const g = APP.gpuBodies.get(b.id);
    if (!g) continue;
    const pos = g.pos, idx = g.idx, tf = g.tface;
    for (let t=0; t<idx.length; t+=3) {
      const i0=idx[t]*3, i1=idx[t+1]*3, i2=idx[t+2]*3;
      const hitT = rayTriIntersect(
        eye, dir,
        [pos[i0], pos[i0+1], pos[i0+2]],
        [pos[i1], pos[i1+1], pos[i1+2]],
        [pos[i2], pos[i2+1], pos[i2+2]]
      );
      if (hitT !== null && (!best || hitT < best.t)) {
        best = { t: hitT, bodyId: b.id, faceIndex: tf[t/3] };
      }
    }
  }
  return best;
}

function frameScene() {
  let mn=[1e9,1e9,1e9], mx=[-1e9,-1e9,-1e9], any=false;
  for (const b of APP.bodies) {
    if (!b.visible || !b.verts) continue;
    any = true;
    for (let k=0;k<3;k++) { mn[k]=Math.min(mn[k], b.aabb[k]); mx[k]=Math.max(mx[k], b.aabb[k+3]); }
  }
  if (!any) { cam.target=[0,0,1]; cam.dist=12; return; }
  cam.target = [(mn[0]+mx[0])*0.5, (mn[1]+mx[1])*0.5, (mn[2]+mx[2])*0.5];
  const rad = Math.max(Math.hypot(mx[0]-mn[0], mx[1]-mn[1], mx[2]-mn[2])*0.5, 1.5);
  cam.dist = rad * 2.55;
}
function snapView(v) {
  if (v === 'iso') { cam.yaw = 0.72; cam.pitch = 0.48; }
  else if (v === 'top') { cam.yaw = -Math.PI/2; cam.pitch = 1.50; }
  else if (v === 'front') { cam.yaw = -Math.PI/2; cam.pitch = 0.02; }
  else if (v === 'right') { cam.yaw = 0.0; cam.pitch = 0.02; }
}

// ===================== Viewport Input, 3D Gizmos & Shortcuts =====================
let drag = null;
let gizmoDrag = null; // { kind:'move'|'push_pull', bodyId, faceIndex?, axis:[x,y,z], axisName, origin, startX, startY, pxPerUnitVec:[vx,vy], value:0 }
let hoveredGizmoAxis = null;

function getActiveGizmoHandles() {
  const len = Math.max(1.15, cam.dist * 0.14);
  // 1. Face Mode Push/Pull Normal Arrow
  if (APP.selectMode === 'face' && APP.pickedFace) {
    const b = APP.bodies.find(x => x.id === APP.pickedFace.bodyId);
    const fm = b && b.faces ? b.faces.find(f => f.i === APP.pickedFace.faceIndex) : null;
    if (b && fm) {
      const n = fm.n, c = fm.c;
      return [{
        kind: 'push_pull', bodyId: b.id, faceIndex: fm.i, axisName: 'Normal',
        origin: c, axis: n, tip: [c[0]+n[0]*len, c[1]+n[1]*len, c[2]+n[2]*len],
        color: [1.0, 0.58, 0.14, 1.0]
      }];
    }
  }
  // 2. Body Mode RGB Move Gizmo (when 1 body selected)
  if (APP.selectMode === 'body' && APP.selectedIds.length === 1) {
    const b = APP.bodies.find(x => x.id === APP.selectedIds[0]);
    if (b && b.visible) {
      const c = [(b.aabb[0]+b.aabb[3])*0.5, (b.aabb[1]+b.aabb[4])*0.5, (b.aabb[2]+b.aabb[5])*0.5];
      return [
        { kind:'move', bodyId:b.id, axisName:'X', origin:c, axis:[1,0,0], tip:[c[0]+len,c[1],c[2]], color:[0.96,0.28,0.32,1.0] },
        { kind:'move', bodyId:b.id, axisName:'Y', origin:c, axis:[0,1,0], tip:[c[0],c[1]+len,c[2]], color:[0.22,0.88,0.48,1.0] },
        { kind:'move', bodyId:b.id, axisName:'Z', origin:c, axis:[0,0,1], tip:[c[0],c[1],c[2]+len], color:[0.26,0.62,1.00,1.0] },
      ];
    }
  }
  return [];
}

function pickGizmoAtScreen(clientX, clientY) {
  if (!APP.lastMvp) return null;
  const handles = getActiveGizmoHandles();
  if (!handles.length) return null;
  const rect = canvas.getBoundingClientRect();
  let best = null;
  for (const h of handles) {
    const pa = projectToScreen(h.origin, APP.lastMvp, rect);
    const pb = projectToScreen(h.tip, APP.lastMvp, rect);
    if (!pa || !pb) continue;
    const vx = pb[0] - pa[0], vy = pb[1] - pa[1];
    const len2 = vx*vx + vy*vy;
    let t = len2 > 1e-6 ? ((clientX - pa[0])*vx + (clientY - pa[1])*vy) / len2 : 0;
    t = Math.max(0.08, Math.min(1.12, t));
    const dist = Math.hypot(clientX - (pa[0] + t*vx), clientY - (pa[1] + t*vy));
    if (dist <= 16.0 && (!best || dist < best.dist)) {
      best = { dist, handle: h };
    }
  }
  return best ? best.handle : null;
}

function buildArrowSegments(origin, tip, axis) {
  // Build crisp shaft + 4-wing 3D arrowhead chevron
  const dx = tip[0]-origin[0], dy = tip[1]-origin[1], dz = tip[2]-origin[2];
  const len = Math.hypot(dx, dy, dz) || 1;
  const hs = len * 0.20, hr = len * 0.085;
  const bx = tip[0] - axis[0]*hs, by = tip[1] - axis[1]*hs, bz = tip[2] - axis[2]*hs;
  const ref = Math.abs(axis[0]) < 0.85 ? [1,0,0] : [0,1,0];
  let ux = ref[1]*axis[2]-ref[2]*axis[1], uy = ref[2]*axis[0]-ref[0]*axis[2], uz = ref[0]*axis[1]-ref[1]*axis[0];
  const ul = Math.hypot(ux,uy,uz)||1; ux/=ul; uy/=ul; uz/=ul;
  const vx = axis[1]*uz-axis[2]*uy, vy = axis[2]*ux-axis[0]*uz, vz = axis[0]*uy-axis[1]*ux;
  const p = (su, sv) => [bx + (ux*su + vx*sv)*hr, by + (uy*su + vy*sv)*hr, bz + (uz*su + vz*sv)*hr];
  const c0=p(1,0), c1=p(0,1), c2=p(-1,0), c3=p(0,-1);
  return [
    ...origin, ...tip,
    ...tip, ...c0, ...tip, ...c1, ...tip, ...c2, ...tip, ...c3,
    ...c0, ...c1, ...c1, ...c2, ...c2, ...c3, ...c3, ...c0
  ];
}

canvas.oncontextmenu = e => e.preventDefault();
canvas.onmousedown = e => {
  if (e.button === 0 && !e.altKey) {
    const gh = pickGizmoAtScreen(e.clientX, e.clientY);
    if (gh && APP.lastMvp) {
      const rect = canvas.getBoundingClientRect();
      const p0 = projectToScreen(gh.origin, APP.lastMvp, rect);
      const p1 = projectToScreen([gh.origin[0]+gh.axis[0], gh.origin[1]+gh.axis[1], gh.origin[2]+gh.axis[2]], APP.lastMvp, rect);
      if (p0 && p1) {
        const vx = p1[0] - p0[0], vy = p1[1] - p0[1];
        const l2 = Math.max(vx*vx + vy*vy, 1.0);
        gizmoDrag = {
          kind: gh.kind, bodyId: gh.bodyId, faceIndex: gh.faceIndex,
          axis: gh.axis, axisName: gh.axisName, origin: gh.origin,
          startX: e.clientX, startY: e.clientY,
          screenAxis: [vx / l2, vy / l2], value: 0.0
        };
        canvas.style.cursor = 'grabbing';
        return;
      }
    }
  }
  drag = { x: e.clientX, y: e.clientY, startX: e.clientX, startY: e.clientY, moved: false, pan: e.button === 2 || (e.button === 1) || (e.button === 0 && e.altKey) };
};
window.onmousemove = e => {
  if (gizmoDrag) {
    const dx = e.clientX - gizmoDrag.startX, dy = e.clientY - gizmoDrag.startY;
    const raw = dx * gizmoDrag.screenAxis[0] + dy * gizmoDrag.screenAxis[1];
    const snap = e.shiftKey ? 0.02 : 0.1;
    gizmoDrag.value = Math.round(raw / snap) * snap;
    const sign = gizmoDrag.value >= 0 ? '+' : '';
    if (gizmoDrag.kind === 'move') {
      setToast(`Drag Move ${gizmoDrag.axisName}: ${sign}${gizmoDrag.value.toFixed(2)} (hold Shift for fine snap)`);
    } else {
      setToast(`Drag Push/Pull Face #${gizmoDrag.faceIndex}: ${sign}${gizmoDrag.value.toFixed(2)} (release to apply)`);
    }
    return;
  }
  if (!drag) {
    if (e.target === canvas) {
      const gh = pickGizmoAtScreen(e.clientX, e.clientY);
      hoveredGizmoAxis = gh ? gh.axisName : null;
      canvas.style.cursor = gh ? 'pointer' : 'default';
    }
    return;
  }
  const dx = e.clientX - drag.x, dy = e.clientY - drag.y;
  if (Math.hypot(e.clientX - drag.startX, e.clientY - drag.startY) > 4) drag.moved = true;
  drag.x = e.clientX; drag.y = e.clientY;
  if (drag.pan) {
    const s = cam.dist * 0.0017, sy = Math.sin(cam.yaw), cy = Math.cos(cam.yaw);
    cam.target[0] -= (dx * (-sy)) * s;
    cam.target[1] -= (dx * cy) * s;
    cam.target[2] += dy * s;
  } else if (drag.moved) {
    cam.yaw -= dx * 0.0068;
    cam.pitch = Math.max(-1.53, Math.min(1.53, cam.pitch + dy * 0.0068));
  }
};
window.onmouseup = e => {
  if (gizmoDrag) {
    const gd = gizmoDrag;
    gizmoDrag = null;
    canvas.style.cursor = 'default';
    if (Math.abs(gd.value) >= 0.01) {
      if (gd.kind === 'move') {
        runCmd({
          op: 'translate', id: gd.bodyId,
          dx: gd.axis[0] * gd.value, dy: gd.axis[1] * gd.value, dz: gd.axis[2] * gd.value
        });
      } else {
        runCmd({ op: 'push_pull', id: gd.bodyId, face_index: gd.faceIndex, distance: gd.value }).then(() => {
          APP.pickedFace = null; renderInspector();
        });
      }
    }
    return;
  }
  if (drag && !drag.moved && e.button === 0 && e.target === canvas) {
    APP.createTool = null;
    if (APP.selectMode === 'edge') {
      const ehit = pickEdgeAtScreen(e.clientX, e.clientY);
      if (!ehit) {
        APP.pickedEdges = null;
      } else {
        const group = edgeSelectionForHit(ehit.bodyId, ehit.edgeIndex);
        if (e.shiftKey && APP.pickedEdges && APP.pickedEdges.bodyId === ehit.bodyId) {
          const list = APP.pickedEdges.edgeIndices;
          const allPresent = group.every(g => list.includes(g));
          if (allPresent) {
            APP.pickedEdges.edgeIndices = list.filter(x => !group.includes(x));
          } else {
            for (const g of group) if (!list.includes(g)) list.push(g);
          }
          APP.selectedIds = [ehit.bodyId];
        } else {
          APP.selectedIds = [ehit.bodyId];
          APP.pickedFace = null;
          APP.pickedEdges = { bodyId: ehit.bodyId, edgeIndices: group };
          if (group.length > 1) {
            setToast(`Tangent Propagation selected ${group.length}-edge smooth chain`);
          }
        }
      }
      renderOutliner(); renderInspector();
      drag = null;
      return;
    }

    const hit = pickAtScreen(e.clientX, e.clientY);
    if (!hit) {
      APP.selectedIds = []; APP.pickedFace = null; APP.pickedEdges = null;
    } else if (APP.selectMode === 'face' && hit.faceIndex >= 0) {
      APP.selectedIds = [hit.bodyId];
      APP.pickedEdges = null;
      APP.pickedFace = { bodyId: hit.bodyId, faceIndex: hit.faceIndex };
    } else {
      selectBody(hit.bodyId, e.shiftKey);
      drag = null;
      return;
    }
    renderOutliner(); renderInspector();
  }
  drag = null;
};
canvas.onwheel = e => {
  e.preventDefault();
  cam.dist = Math.max(1.2, Math.min(80, cam.dist * Math.exp(e.deltaY * 0.001)));
};

function setSelectMode(mode) {
  APP.selectMode = mode;
  document.getElementById('modeBody').classList.toggle('active', mode === 'body');
  document.getElementById('modeFace').classList.toggle('face-active', mode === 'face');
  document.getElementById('modeEdge').classList.toggle('edge-active', mode === 'edge');
  if (mode !== 'face') APP.pickedFace = null;
  if (mode !== 'edge') APP.pickedEdges = null;
  if (mode === 'face') setToast('Face Mode: Click any planar face → Sketch on Face (K), Push/Pull (E), or Shell (O)');
  else if (mode === 'edge') setToast('Edge Mode: Click or Shift+Click sharp B-Rep edges → Chamfer (C) or Fillet (B)');
  else setToast('Body Mode: Click to select, Shift+Click 2 bodies → Boolean (Q)');
  renderInspector();
}

document.getElementById('modeBody').onclick = () => setSelectMode('body');
document.getElementById('modeFace').onclick = () => setSelectMode('face');
document.getElementById('modeEdge').onclick = () => setSelectMode('edge');
document.getElementById('openSketch').onclick = () => {
  if (APP.pickedFace) openSketchOnFace(APP.pickedFace.bodyId, APP.pickedFace.faceIndex);
  else openWorldSketchModal();
};
function setShaderMode(mode) {
  APP.shaderMode = mode;
  document.querySelectorAll('[data-shader]').forEach(x => x.classList.toggle('active', parseInt(x.dataset.shader, 10) === mode));
  document.getElementById('repLegend').classList.toggle('open', mode === 6);
  if (mode === 6) setToast('Viewport colored by Geometry Representation: Cyan/Emerald = Solid, Violet = NURBS, Amber = SubD, Rose = Polygon Mesh');
  renderInspector();
}
function toggleWire() {
  APP.showWire = !APP.showWire;
  document.getElementById('togWire').classList.toggle('active', APP.showWire);
  renderInspector();
}

document.getElementById('presetSel').onchange = e => { APP.repFilter = 'all'; runCmd({ op: 'preset', preset: e.target.value }, true); };
document.getElementById('btnUndo').onclick = () => runCmd({ op: 'undo' });
document.getElementById('btnRedo').onclick = () => runCmd({ op: 'redo' });
document.getElementById('togEdges').onclick = e => { APP.showEdges = !APP.showEdges; e.target.classList.toggle('active', APP.showEdges); };
document.getElementById('togWire').onclick  = () => toggleWire();
document.getElementById('togCage').onclick  = e => { APP.showCage  = !APP.showCage;  e.target.classList.toggle('active', APP.showCage); };

document.querySelectorAll('[data-tool]').forEach(btn => {
  btn.onclick = () => { APP.createTool = btn.dataset.tool; renderInspector(); };
});
document.querySelectorAll('[data-shader]').forEach(btn => {
  btn.onclick = () => setShaderMode(parseInt(btn.dataset.shader, 10));
});

// Native STEP File Import
document.getElementById('btnImportStep').onclick = () => document.getElementById('stepFileInput').click();
document.getElementById('stepFileInput').onchange = async (e) => {
  const f = e.target.files[0]; if (!f) return;
  const text = await f.text();
  const r = await fetch('/api/import/step?name=' + encodeURIComponent(f.name), { method:'POST', body:text });
  const d = await r.json();
  if (!d.ok) setToast(d.error || 'STEP import failed', true); else applyScene(d, true);
  e.target.value = '';
};

window.onkeydown = e => {
  if (e.target.tagName === 'INPUT' || e.target.tagName === 'SELECT') return;
  if (e.ctrlKey && e.key.toLowerCase() === 'z') { e.preventDefault(); runCmd({ op: 'undo' }); return; }
  if (e.ctrlKey && e.key.toLowerCase() === 'y') { e.preventDefault(); runCmd({ op: 'redo' }); return; }
  const k = e.key.toLowerCase();
  if (k === 'escape') { closeSketch(); APP.createTool = null; APP.selectedIds = []; APP.pickedFace = null; APP.pickedEdges = null; renderOutliner(); renderInspector(); }
  else if (k === '1') setSelectMode('body');
  else if (k === '2' || k === 'f') setSelectMode('face');
  else if (k === '3') setSelectMode('edge');
  else if (k === 'k') {
    if (APP.pickedFace) openSketchOnFace(APP.pickedFace.bodyId, APP.pickedFace.faceIndex);
    else openWorldSketchModal();
  }
  else if (k === 'r') frameScene();
  else if (k === 't') setShaderMode(APP.shaderMode === 6 ? 0 : 6);
  else if (k === 'w') toggleWire();
  else if (k === 'q' && APP.selectedIds.length === 2) doBoolean('difference');
  else if (k === 'c' && APP.pickedEdges && APP.pickedEdges.edgeIndices.length) doChamferEdges(APP.pickedEdges.bodyId);
  else if (k === 'b' && APP.pickedEdges && APP.pickedEdges.edgeIndices.length) doFilletEdges(APP.pickedEdges.bodyId);
  else if (k === 'e' && APP.pickedFace) runCmd({ op:'push_pull', id:APP.pickedFace.bodyId, face_index:APP.pickedFace.faceIndex, distance:0.5 });
  else if (k === 'o' && APP.pickedFace) runCmd({ op:'shell', id:APP.pickedFace.bodyId, face_index:APP.pickedFace.faceIndex, thickness:0.30 });
  else if ((k === 'x' || k === 'delete') && APP.selectedIds.length === 1) runCmd({ op:'delete', id:APP.selectedIds[0] });
};

// ===================== WebGL2 Render Loop =====================
function render() {
  const dpr = window.devicePixelRatio || 1;
  const w = Math.floor(canvas.clientWidth * dpr), h = Math.floor(canvas.clientHeight * dpr);
  if (canvas.width !== w || canvas.height !== h) { canvas.width = w; canvas.height = h; }
  gl.viewport(0, 0, w, h);
  gl.clearColor(0.082, 0.094, 0.125, 1.0);
  gl.clear(gl.COLOR_BUFFER_BIT | gl.DEPTH_BUFFER_BIT);
  gl.enable(gl.DEPTH_TEST);

  const eye = [
    cam.target[0] + cam.dist * Math.cos(cam.pitch) * Math.cos(cam.yaw),
    cam.target[1] + cam.dist * Math.cos(cam.pitch) * Math.sin(cam.yaw),
    cam.target[2] + cam.dist * Math.sin(cam.pitch)
  ];
  const mvp = mat4Mul(
    mat4Persp(0.75, w / Math.max(h, 1), 0.1, 250.0),
    mat4LookAt(eye, cam.target, [0, 0, 1])
  );
  APP.lastMvp = mvp;

  // 1. Ground Grid & XYZ Axes
  gl.useProgram(progLine);
  gl.uniformMatrix4fv(gl.getUniformLocation(progLine, 'uMVP'), false, mvp);
  gl.uniform3fv(gl.getUniformLocation(progLine, 'uOffset'), [0, 0, 0]);
  const drawL = (g, col) => {
    gl.uniform4fv(gl.getUniformLocation(progLine, 'uColor'), col);
    gl.bindVertexArray(g.vao); gl.drawArrays(gl.LINES, 0, g.count);
  };
  drawL(gridGpu, [1, 1, 1, 0.075]);
  drawL(axisX, [0.85, 0.28, 0.30, 0.60]);
  drawL(axisY, [0.24, 0.78, 0.42, 0.60]);
  drawL(axisZ, [0.24, 0.56, 0.96, 0.72]);

  // Helper: live 3D drag preview offset for moved body
  const bodyOffset = (id) => {
    if (gizmoDrag && gizmoDrag.kind === 'move' && gizmoDrag.bodyId === id) {
      return [gizmoDrag.axis[0]*gizmoDrag.value, gizmoDrag.axis[1]*gizmoDrag.value, gizmoDrag.axis[2]*gizmoDrag.value];
    }
    return [0, 0, 0];
  };

  // 2. Bodies (Surfaces + Sharp Topological Edges)
  const xray = APP.shaderMode === 5;
  const repMode = APP.shaderMode === 6;
  if (xray) { gl.enable(gl.BLEND); gl.blendFunc(gl.SRC_ALPHA, gl.ONE_MINUS_SRC_ALPHA); gl.depthMask(false); }

  for (const b of APP.bodies) {
    if (!b.visible) continue;
    const g = APP.gpuBodies.get(b.id);
    if (!g || !g.triCount) continue;
    const sIdx = APP.selectedIds.indexOf(b.id);
    const selState = repMode ? 0 : (sIdx === 0 ? 1 : (sIdx === 1 ? 2 : 0));
    const surfCol = (repMode && b.rep && b.rep.rgb) ? b.rep.rgb : b.color;

    gl.useProgram(progSurf);
    gl.uniformMatrix4fv(gl.getUniformLocation(progSurf, 'uMVP'), false, mvp);
    gl.uniform3fv(gl.getUniformLocation(progSurf, 'uOffset'), bodyOffset(b.id));
    gl.uniform3fv(gl.getUniformLocation(progSurf, 'uCamPos'), eye);
    gl.uniform3fv(gl.getUniformLocation(progSurf, 'uColor'), surfCol);
    gl.uniform1i(gl.getUniformLocation(progSurf, 'uMode'), repMode ? 0 : APP.shaderMode);
    gl.uniform1i(gl.getUniformLocation(progSurf, 'uSelState'), selState);

    gl.bindVertexArray(g.vao);
    gl.bindBuffer(gl.ELEMENT_ARRAY_BUFFER, g.ibo);
    gl.enable(gl.POLYGON_OFFSET_FILL);
    gl.polygonOffset(1.1, 1.1);
    gl.drawElements(gl.TRIANGLES, g.triCount, gl.UNSIGNED_INT, 0);
    gl.disable(gl.POLYGON_OFFSET_FILL);
  }
  if (xray) { gl.depthMask(true); gl.disable(gl.BLEND); }

  // 3. Crisp Topological B-Rep Edges, Triangle Wireframe, CV Cages, Picked Face, Picked Sharp Edges & 3D Gizmos
  gl.useProgram(progLine);
  gl.uniformMatrix4fv(gl.getUniformLocation(progLine, 'uMVP'), false, mvp);
  for (const b of APP.bodies) {
    if (!b.visible) continue;
    const g = APP.gpuBodies.get(b.id);
    if (!g) continue;
    const off = bodyOffset(b.id);
    gl.uniform3fv(gl.getUniformLocation(progLine, 'uOffset'), off);
    const sIdx = APP.selectedIds.indexOf(b.id);
    if (APP.showWire && g.wireCount > 0) {
      gl.enable(gl.BLEND);
      gl.blendFunc(gl.SRC_ALPHA, gl.ONE_MINUS_SRC_ALPHA);
      const isPoly = b.rep && b.rep.cat === 'polygon';
      const wcol = isPoly ? [1.0, 0.52, 0.58, 0.36] : [1.0, 1.0, 1.0, 0.22];
      gl.uniform4fv(gl.getUniformLocation(progLine, 'uColor'), wcol);
      gl.bindVertexArray(g.wireVao);
      gl.bindBuffer(gl.ELEMENT_ARRAY_BUFFER, g.wireIbo);
      gl.drawElements(gl.LINES, g.wireCount, gl.UNSIGNED_INT, 0);
      gl.disable(gl.BLEND);
    }
    if (APP.showEdges && g.edgeCount > 0) {
      const col = APP.selectMode === 'edge'
        ? [0.42, 0.72, 0.92, 0.85]
        : sIdx === 0 ? [0.22, 0.78, 0.99, 0.95]
        : sIdx === 1 ? [0.99, 0.58, 0.22, 0.95]
        : [0.05, 0.07, 0.11, 0.72];
      gl.uniform4fv(gl.getUniformLocation(progLine, 'uColor'), col);
      gl.bindVertexArray(g.edgeVao);
      gl.drawArrays(gl.LINES, 0, g.edgeCount);
    }
    if (APP.showCage && g.cageCount > 0) {
      gl.uniform4fv(gl.getUniformLocation(progLine, 'uColor'), [0.96, 0.65, 0.14, 0.80]);
      gl.bindVertexArray(g.cageVao);
      gl.drawArrays(gl.LINES, 0, g.cageCount);
    }
    if (APP.pickedFace && APP.pickedFace.bodyId === b.id) {
      const fg = g.faceMap.get(APP.pickedFace.faceIndex);
      if (fg && fg.count > 0) {
        gl.disable(gl.DEPTH_TEST);
        gl.uniform4fv(gl.getUniformLocation(progLine, 'uColor'), [1.0, 0.56, 0.16, 1.0]);
        gl.bindVertexArray(fg.vao);
        gl.drawArrays(gl.LINES, 0, fg.count);
        // Live ghost offset loop while dragging Face Push/Pull handle!
        if (gizmoDrag && gizmoDrag.kind === 'push_pull' && gizmoDrag.bodyId === b.id) {
          gl.uniform3fv(gl.getUniformLocation(progLine, 'uOffset'), [
            gizmoDrag.axis[0]*gizmoDrag.value, gizmoDrag.axis[1]*gizmoDrag.value, gizmoDrag.axis[2]*gizmoDrag.value
          ]);
          gl.uniform4fv(gl.getUniformLocation(progLine, 'uColor'), [0.22, 0.88, 0.98, 1.0]);
          gl.drawArrays(gl.LINES, 0, fg.count);
          gl.uniform3fv(gl.getUniformLocation(progLine, 'uOffset'), off);
        }
        gl.enable(gl.DEPTH_TEST);
      }
    }
    if (APP.pickedEdges && APP.pickedEdges.bodyId === b.id && APP.pickedEdges.edgeIndices.length > 0 && b.pick_edges) {
      const segs = [];
      for (const ei of APP.pickedEdges.edgeIndices) {
        const em = b.pick_edges.find(e => e.i === ei);
        if (em) segs.push(em.a[0], em.a[1], em.a[2], em.b[0], em.b[1], em.b[2]);
      }
      if (segs.length > 0) {
        gl.disable(gl.DEPTH_TEST);
        gl.uniform4fv(gl.getUniformLocation(progLine, 'uColor'), [1.0, 0.80, 0.18, 1.0]);
        gl.bindVertexArray(dynEdgeVao);
        gl.bindBuffer(gl.ARRAY_BUFFER, dynEdgeBuf);
        gl.bufferData(gl.ARRAY_BUFFER, new Float32Array(segs), gl.DYNAMIC_DRAW);
        gl.drawArrays(gl.LINES, 0, segs.length / 3);
        gl.enable(gl.DEPTH_TEST);
      }
    }
  }

  // 4. Interactive 3D Transform Gizmo (RGB Body Move Arrows / Orange Face Push-Pull Handle)
  const gHandles = getActiveGizmoHandles();
  if (gHandles.length > 0) {
    gl.disable(gl.DEPTH_TEST);
    gl.useProgram(progLine);
    gl.uniformMatrix4fv(gl.getUniformLocation(progLine, 'uMVP'), false, mvp);
    for (const h of gHandles) {
      const shift = (gizmoDrag && gizmoDrag.bodyId === h.bodyId)
        ? [gizmoDrag.axis[0]*gizmoDrag.value, gizmoDrag.axis[1]*gizmoDrag.value, gizmoDrag.axis[2]*gizmoDrag.value]
        : [0, 0, 0];
      gl.uniform3fv(gl.getUniformLocation(progLine, 'uOffset'), shift);
      const isHot = (gizmoDrag && gizmoDrag.axisName === h.axisName) || (!gizmoDrag && hoveredGizmoAxis === h.axisName);
      const col = isHot ? [1.0, 0.96, 0.55, 1.0] : h.color;
      const segs = buildArrowSegments(h.origin, h.tip, h.axis);
      gl.uniform4fv(gl.getUniformLocation(progLine, 'uColor'), col);
      gl.bindVertexArray(dynEdgeVao);
      gl.bindBuffer(gl.ARRAY_BUFFER, dynEdgeBuf);
      gl.bufferData(gl.ARRAY_BUFFER, new Float32Array(segs), gl.DYNAMIC_DRAW);
      gl.drawArrays(gl.LINES, 0, segs.length / 3);
    }
    gl.enable(gl.DEPTH_TEST);
  }

  requestAnimationFrame(render);
}

fetchScene(true);
requestAnimationFrame(render);
</script>
</body>
</html>
"##
}
