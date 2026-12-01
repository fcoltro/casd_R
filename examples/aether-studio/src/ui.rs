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
    --bg: #14171f; --panel: rgba(22, 26, 35, 0.90); --card: rgba(30, 35, 47, 0.94);
    --border: rgba(255, 255, 255, 0.09); --border-hi: rgba(56, 189, 248, 0.58);
    --text: #e6ecf5; --muted: #8a95ab; --accent: #38bdf8; --orange: #fb923c;
    --gold: #fbbf24; --green: #34d399; --red: #f87171; --violet: #a78bfa;
  }
  * { box-sizing: border-box; margin: 0; padding: 0; user-select: none; }
  html, body { width: 100%; height: 100%; overflow: hidden; background: var(--bg); color: var(--text);
    font-family: -apple-system, BlinkMacSystemFont, "Inter", "Segoe UI", Roboto, sans-serif; font-size: 12px; }
  #glCanvas { position: fixed; inset: 0; width: 100%; height: 100%; display: block; cursor: default; }

  .glass {
    background: var(--panel); backdrop-filter: blur(13px); -webkit-backdrop-filter: blur(13px);
    border: 1px solid var(--border); border-radius: 10px;
    box-shadow: 0 12px 34px rgba(0, 0, 0, 0.48);
  }

  /* Top-Center Floating Selection Mode Bar (1 CV · 2 Edge · 3 Face · 4 Body · 5 All) */
  #selBar {
    position: fixed; top: 12px; left: 50%; transform: translateX(-50%);
    padding: 4px 6px; display: flex; align-items: center; gap: 4px; z-index: 14;
  }
  .sel-pill {
    display: inline-flex; align-items: center; gap: 5px; padding: 4px 9px; border-radius: 7px;
    border: 1px solid transparent; background: rgba(255,255,255,0.03); color: var(--muted);
    font-size: 11px; font-weight: 600; cursor: pointer; transition: all 0.12s;
  }
  .sel-pill:hover { color: var(--text); background: rgba(255,255,255,0.09); }
  .sel-pill kbd { font-family: ui-monospace, Consolas, monospace; font-size: 9.5px; opacity: 0.72;
    background: rgba(255,255,255,0.08); padding: 1px 4px; border-radius: 3px; }
  .sel-pill.act-cv   { background: var(--violet); color: #120826; border-color: var(--violet); }
  .sel-pill.act-edge { background: var(--gold);   color: #1c1302; border-color: var(--gold); }
  .sel-pill.act-face { background: var(--orange); color: #1d0d02; border-color: var(--orange); }
  .sel-pill.act-body { background: var(--accent); color: #051422; border-color: var(--accent); }
  .sel-pill.act-all  { background: var(--green);  color: #031c13; border-color: var(--green); }
  .sel-pill[class*="act-"] kbd { background: rgba(0,0,0,0.18); color: inherit; opacity: 0.9; }

  /* Floating Left Creation Rail */
  #toolRail {
    position: fixed; top: 12px; left: 12px; width: 48px; padding: 6px;
    display: flex; flex-direction: column; gap: 4px; z-index: 12; align-items: center;
    max-height: calc(100vh - 24px); overflow-y: auto;
  }
  .rail-sep { width: 28px; height: 1px; background: var(--border); margin: 2px 0; }
  .rail-cat { font-size: 7.5px; font-weight: 800; letter-spacing: 0.7px; text-transform: uppercase; opacity: 0.9; margin-top: 1px; }
  .rail-btn {
    width: 36px; height: 32px; border-radius: 7px; border: 1px solid transparent;
    background: rgba(255,255,255,0.03); color: var(--text); cursor: pointer;
    display: flex; flex-direction: column; align-items: center; justify-content: center;
    font-size: 10px; font-weight: 600; position: relative; gap: 1px; flex-shrink: 0;
  }
  .rail-btn:hover { background: rgba(255,255,255,0.11); border-color: var(--border); }
  .rail-btn.active { background: var(--accent); color: #06131f; border-color: var(--accent); }
  .rail-ic { font-size: 12.5px; line-height: 1; }
  .rail-lb { font-size: 8px; opacity: 0.88; letter-spacing: 0.2px; }
  .rt-solid  { box-shadow: inset 0 -2px 0 rgba(56, 189, 248, 0.78); }
  .rt-curved { box-shadow: inset 0 -2px 0 rgba(52, 211, 153, 0.78); }
  .rt-nurbs  { box-shadow: inset 0 -2px 0 rgba(167, 139, 250, 0.78); }
  .rt-subd   { box-shadow: inset 0 -2px 0 rgba(251, 191, 36, 0.78); }
  .rt-poly   { box-shadow: inset 0 -2px 0 rgba(251, 113, 133, 0.78); }

  /* Top-Left Scene Outliner (with Groups, Lock, Search, Rep Pills) */
  #outliner {
    position: fixed; top: 12px; left: 68px; width: 318px; max-height: calc(100vh - 118px);
    display: flex; flex-direction: column; padding: 10px; gap: 7px; z-index: 10;
  }
  .brand { display: flex; align-items: center; justify-content: space-between; }
  .brand-title { font-weight: 700; font-size: 13px; letter-spacing: 0.2px; display: flex; align-items: center; gap: 6px; }
  .dot { width: 8px; height: 8px; border-radius: 50%; background: var(--accent); box-shadow: 0 0 8px var(--accent); }
  .ms-pill { font-family: ui-monospace, Consolas, monospace; font-size: 10px; padding: 2px 6px;
    border-radius: 999px; background: rgba(52, 211, 153, 0.14); color: var(--green); border: 1px solid rgba(52, 211, 153, 0.35); }
  select, input[type=number], input[type=text] {
    background: rgba(14, 17, 24, 0.92); color: var(--text); border: 1px solid var(--border);
    border-radius: 6px; padding: 5px 7px; font-size: 11.5px; width: 100%; outline: none;
  }
  select:focus, input:focus { border-color: var(--accent); }
  .sec-hd { font-size: 10px; text-transform: uppercase; letter-spacing: 0.85px; color: var(--muted); font-weight: 700;
    display: flex; justify-content: space-between; align-items: center; gap: 6px; }
  .ol-tools { display: flex; gap: 4px; align-items: center; }
  .ol-tools input { flex: 1; padding: 4px 7px; font-size: 11px; }
  .ol-mini {
    background: rgba(255,255,255,0.05); border: 1px solid var(--border); color: var(--muted);
    padding: 3px 6px; border-radius: 5px; font-size: 10px; font-weight: 700; cursor: pointer;
  }
  .ol-mini:hover { color: var(--text); background: rgba(255,255,255,0.12); }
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
  .grp-hd {
    display: flex; align-items: center; gap: 5px; padding: 4px 6px; border-radius: 6px;
    background: rgba(56,189,248,0.08); border: 1px solid rgba(56,189,248,0.20);
    font-size: 10.5px; font-weight: 700; color: #bae6fd; cursor: pointer;
  }
  .grp-hd:hover { background: rgba(56,189,248,0.14); }
  .grp-children { display: flex; flex-direction: column; gap: 3px; padding-left: 10px; border-left: 1px dashed rgba(255,255,255,0.14); margin-left: 6px; }
  .body-row {
    display: flex; align-items: center; gap: 5px; padding: 5px 7px; border-radius: 7px;
    background: rgba(255, 255, 255, 0.03); border: 1px solid transparent; border-left: 3px solid transparent;
    cursor: pointer; transition: background 0.1s;
  }
  .body-row:hover { background: rgba(255, 255, 255, 0.07); }
  .body-row.sel-primary { background: rgba(56, 189, 248, 0.17); border-color: var(--border-hi); }
  .body-row.sel-tool { background: rgba(251, 146, 60, 0.17); border-color: rgba(251, 146, 60, 0.6); }
  .body-row.is-locked { opacity: 0.72; }
  .swatch { width: 8px; height: 8px; border-radius: 3px; flex-shrink: 0; }
  .b-name { flex: 1; overflow: hidden; text-overflow: ellipsis; white-space: nowrap; font-weight: 500; font-size: 11.5px; }
  .rep-pill {
    font-family: ui-monospace, Consolas, monospace; font-size: 8.8px; font-weight: 700;
    letter-spacing: 0.25px; padding: 2px 5px; border-radius: 4px; white-space: nowrap; flex-shrink: 0;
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
    background: none; border: none; color: var(--muted); cursor: pointer; font-size: 11.5px;
    padding: 2px 3px; border-radius: 4px; flex-shrink: 0;
  }
  .icon-btn:hover { color: var(--text); background: rgba(255,255,255,0.09); }
  .icon-btn.locked-on { color: var(--gold); }

  /* Top-Right 3D View Cube & Camera Rig */
  #viewRig {
    position: fixed; top: 12px; right: 12px; padding: 6px 8px;
    display: flex; align-items: center; gap: 8px; z-index: 12;
  }
  #cubeCanvas { width: 82px; height: 82px; display: block; cursor: pointer; border-radius: 7px; background: rgba(10,13,20,0.45); }
  .view-col { display: flex; flex-direction: column; gap: 4px; min-width: 82px; }
  .v-btn {
    background: rgba(255,255,255,0.05); border: 1px solid var(--border); color: var(--text);
    padding: 4px 8px; border-radius: 6px; font-size: 10.5px; font-weight: 600; cursor: pointer; text-align: center;
  }
  .v-btn:hover { background: rgba(56,189,248,0.18); border-color: var(--accent); }
  .v-btn.active { background: var(--accent); color: #051320; border-color: var(--accent); }
  .v-btn.sec-on { background: var(--orange); color: #1b0c02; border-color: var(--orange); }

  /* Section Analysis Popover */
  #sectionPop {
    position: fixed; top: 110px; right: 336px; width: 228px; padding: 10px; z-index: 14;
    display: none; flex-direction: column; gap: 7px; border-color: rgba(251,146,60,0.45);
  }
  #sectionPop.open { display: flex; }

  /* Floating Right Context Inspector / Modal Command Dialog */
  #inspector {
    position: fixed; top: 110px; right: 12px; width: 316px; max-height: calc(100vh - 206px);
    overflow-y: auto; padding: 12px; display: flex; flex-direction: column; gap: 9px; z-index: 10;
  }
  #inspector.modal-active { border-color: var(--accent); box-shadow: 0 0 0 1px rgba(56,189,248,0.35), 0 14px 36px rgba(0,0,0,0.58); }
  .prop-grid { display: grid; grid-template-columns: 1fr 1fr; gap: 6px; }
  .prop-grid-3 { display: grid; grid-template-columns: 1fr 1fr 1fr; gap: 5px; }
  .prop-grid-4 { display: grid; grid-template-columns: repeat(4, 1fr); gap: 4px; }
  .field { display: flex; flex-direction: column; gap: 3px; }
  .field label { font-size: 10px; color: var(--muted); }
  .metric { background: rgba(12, 15, 22, 0.72); border: 1px solid var(--border); border-radius: 6px; padding: 5px 7px; }
  .metric-k { font-size: 9.5px; color: var(--muted); }
  .metric-v { font-family: ui-monospace, Consolas, monospace; font-size: 11px; color: var(--text); margin-top: 1px; }
  .btn {
    background: rgba(255,255,255,0.07); border: 1px solid var(--border); color: var(--text);
    padding: 6px 9px; border-radius: 7px; font-size: 11px; font-weight: 600; cursor: pointer;
    text-align: center; text-decoration: none;
  }
  .btn:hover { background: rgba(255,255,255,0.14); border-color: rgba(255,255,255,0.24); }
  .btn-primary { background: var(--accent); color: #04131f; border-color: var(--accent); }
  .btn-primary:hover { background: #60ccf9; }
  .btn-orange { background: var(--orange); color: #1b0c02; border-color: var(--orange); }
  .btn-orange:hover { background: #fda75d; }
  .btn-gold { background: var(--gold); color: #1a1202; border-color: var(--gold); }
  .btn-gold:hover { background: #fcd34d; }
  .btn-green { background: var(--green); color: #041d14; border-color: var(--green); }
  .btn-danger { background: rgba(248, 113, 113, 0.16); color: var(--red); border-color: rgba(248, 113, 113, 0.35); }
  .btn-danger:hover { background: rgba(248, 113, 113, 0.28); }
  input[type=range] { width: 100%; accent-color: var(--accent); cursor: pointer; }
  .seg-row { display: grid; grid-template-columns: repeat(5, 1fr); gap: 3px; }
  .seg { background: rgba(12,15,22,0.8); border: 1px solid var(--border); color: var(--text);
    padding: 4px 0; border-radius: 5px; font-size: 10.5px; font-weight: 600; cursor: pointer; }
  .seg.active { background: var(--orange); color: #1a0c02; border-color: var(--orange); }

  /* Floating Rep Type Legend */
  #repLegend {
    position: fixed; bottom: 106px; left: 68px; padding: 9px 11px; z-index: 11;
    display: none; flex-direction: column; gap: 5px; min-width: 224px;
    border-color: rgba(56, 189, 248, 0.42);
  }
  #repLegend.open { display: flex; }
  .leg-row { display: flex; align-items: center; gap: 7px; font-size: 10.5px; color: var(--text); }
  .leg-sw { width: 10px; height: 10px; border-radius: 3px; flex-shrink: 0; }
  .leg-sub { color: var(--muted); font-size: 9.5px; margin-left: auto; }

  /* Contextual Bottom Action Bar / Live Modal Prompt Strip */
  #ctxWrap {
    position: fixed; bottom: 54px; left: 50%; transform: translateX(-50%);
    display: flex; align-items: center; gap: 5px; padding: 5px 8px; z-index: 13;
    max-width: calc(100vw - 30px); flex-wrap: wrap; justify-content: center;
  }
  #ctxWrap.prompt-mode {
    border-color: rgba(56,189,248,0.65); background: rgba(14, 24, 38, 0.94);
    font-size: 11px; padding: 6px 12px; gap: 8px;
  }
  .ctx-btn {
    display: inline-flex; align-items: center; gap: 5px; padding: 4px 8px; border-radius: 6px;
    border: 1px solid var(--border); background: rgba(255,255,255,0.05); color: var(--text);
    font-size: 11px; font-weight: 600; cursor: pointer;
  }
  .ctx-btn:hover { background: rgba(56,189,248,0.18); border-color: var(--accent); }
  .ctx-btn kbd { font-family: ui-monospace, Consolas, monospace; font-size: 9.5px; color: var(--accent);
    background: rgba(56,189,248,0.12); padding: 1px 4px; border-radius: 3px; }
  .ctx-btn.hi { background: rgba(56,189,248,0.18); border-color: rgba(56,189,248,0.5); }
  .ctx-btn.hi-gold { background: rgba(251,191,36,0.16); border-color: rgba(251,191,36,0.55); }
  .ctx-btn.hi-gold kbd { color: var(--gold); background: rgba(251,191,36,0.15); }
  .ctx-btn.hi-org { background: rgba(251,146,60,0.16); border-color: rgba(251,146,60,0.55); }
  .ctx-btn.hi-org kbd { color: var(--orange); background: rgba(251,146,60,0.15); }
  .prompt-tag { font-weight: 800; color: var(--accent); letter-spacing: 0.4px; }
  .prompt-val { font-family: ui-monospace, Consolas, monospace; color: var(--gold); font-weight: 700; }
  .prompt-keys { color: var(--muted); font-size: 10.5px; }
  .prompt-keys b { color: var(--text); }

  /* Floating Bottom Command Dock */
  #bottomBar {
    position: fixed; bottom: 10px; left: 50%; transform: translateX(-50%);
    padding: 5px 9px; display: flex; align-items: center; gap: 5px; z-index: 12;
    max-width: calc(100vw - 24px); flex-wrap: wrap; justify-content: center;
  }
  .dock-sep { width: 1px; height: 20px; background: var(--border); margin: 0 2px; }
  .sh-btn {
    background: rgba(255,255,255,0.04); border: 1px solid var(--border); color: var(--muted);
    padding: 4px 7px; border-radius: 6px; font-size: 10.5px; font-weight: 600; cursor: pointer;
  }
  .sh-btn.active { background: var(--accent); color: #051320; border-color: var(--accent); }
  .sh-btn:hover:not(.active) { color: var(--text); background: rgba(255,255,255,0.09); }
  .sh-btn:disabled { opacity: 0.35; pointer-events: none; }

  /* Status Toast */
  #toast {
    position: fixed; bottom: 96px; left: 50%; transform: translateX(-50%);
    padding: 5px 13px; font-size: 11px; color: var(--text); z-index: 15;
    pointer-events: none; max-width: 66vw; text-align: center; opacity: 0.96;
  }
  #toast.err { border-color: var(--red); color: #fecaca; background: rgba(45, 16, 20, 0.94); }

  /* Fuzzy Command Search Palette (F) */
  #cmdPalette {
    position: fixed; inset: 0; background: rgba(7, 10, 15, 0.52); backdrop-filter: blur(4px);
    display: none; align-items: flex-start; justify-content: center; padding-top: 12vh; z-index: 40;
  }
  #cmdPalette.open { display: flex; }
  .pal-box { width: 460px; max-width: 92vw; padding: 10px; display: flex; flex-direction: column; gap: 8px; border-color: var(--border-hi); }
  #palInput { font-size: 13px; padding: 8px 10px; }
  #palList { max-height: 52vh; overflow-y: auto; display: flex; flex-direction: column; gap: 3px; }
  .pal-item {
    display: flex; align-items: center; justify-content: space-between; padding: 7px 10px;
    border-radius: 7px; cursor: pointer; border: 1px solid transparent;
  }
  .pal-item:hover, .pal-item.sel { background: rgba(56,189,248,0.16); border-color: rgba(56,189,248,0.45); }
  .pal-cat { font-size: 9.5px; text-transform: uppercase; color: var(--muted); margin-right: 8px; }
  .pal-kbd { font-family: ui-monospace, Consolas, monospace; font-size: 10px; color: var(--accent);
    background: rgba(56,189,248,0.12); padding: 2px 6px; border-radius: 4px; }

  /* Radial Pie Menu (Shift+Q) */
  #pieOverlay {
    position: fixed; inset: 0; display: none; z-index: 38;
  }
  #pieOverlay.open { display: block; }
  #pieMenu {
    position: fixed; width: 260px; height: 260px; transform: translate(-50%, -50%);
    pointer-events: none;
  }
  .pie-wedge {
    fill: rgba(22, 27, 38, 0.92); stroke: rgba(255,255,255,0.14); stroke-width: 1.2;
    cursor: pointer; pointer-events: auto; transition: fill 0.08s;
  }
  .pie-wedge:hover { fill: rgba(56, 189, 248, 0.34); stroke: #38bdf8; }
  .pie-label { fill: #e6ecf5; font-size: 10.5px; font-weight: 700; text-anchor: middle; dominant-baseline: middle; pointer-events: none; }
  .pie-kbd { fill: #7dd3fc; font-size: 8.5px; font-family: ui-monospace, Consolas, monospace; text-anchor: middle; dominant-baseline: middle; pointer-events: none; }
  .pie-center { fill: rgba(15, 20, 30, 0.95); stroke: rgba(56,189,248,0.55); stroke-width: 1.5; cursor: pointer; pointer-events: auto; }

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

<!-- Top-Center Floating Selection Mode Bar (1 CV · 2 Edge · 3 Face · 4 Body · 5 All) -->
<div id="selBar" class="glass">
  <button class="sel-pill" id="modeCv" title="Vertex / Control Point Mode (1) — Ctrl+1 to convert"><kbd>1</kbd> CV</button>
  <button class="sel-pill" id="modeEdge" title="Edge Mode (2) — Tangent Propagation + Fillet/Chamfer (B) — Ctrl+2 converts Face to Boundary Edges"><kbd>2</kbd> Edge</button>
  <button class="sel-pill" id="modeFace" title="Face Mode (3) — Push/Pull (E), Shell (O), Sketch on Face (K)"><kbd>3</kbd> Face</button>
  <button class="sel-pill act-body" id="modeBody" title="Solid / Body Mode (4) — Move (G), Rotate (R), Scale (S), Boolean (Q) — Ctrl+4 selects parent body"><kbd>4</kbd> Body</button>
  <button class="sel-pill" id="modeAll" title="Smart All Mode (5) — Auto-picks Edges near cursor, otherwise Faces/Bodies"><kbd>5</kbd> All</button>
  <div class="dock-sep"></div>
  <button class="sel-pill" onclick="openCommandPalette()" title="Fuzzy Command Search (F)"><kbd>F</kbd> Search</button>
  <button class="sel-pill" onclick="openPieMenu(window.innerWidth*0.5, window.innerHeight*0.46)" title="Radial Pie Menu (Shift+Q)"><kbd>⇧Q</kbd> Pie</button>
</div>

<!-- Floating Left Creation Tool Rail -->
<div id="toolRail" class="glass">
  <button class="rail-btn" id="openSketch" title="2D Sketch &amp; Extrude to B-Rep Solid (K)"><span class="rail-ic">✎</span><span class="rail-lb">Sketch</span></button>
  <div class="rail-sep"></div>
  <span class="rail-cat" style="color:#38bdf8;">SOLID</span>
  <button class="rail-btn rt-solid" data-tool="box" title="[SOLID · BREP] Create Closed Planar B-Rep Box Solid"><span class="rail-ic">⬜</span><span class="rail-lb">Box</span></button>
  <button class="rail-btn rt-curved" data-tool="cylinder" title="[SOLID · CURVED] Create Closed Exact Analytic Cylinder Solid"><span class="rail-ic">◯</span><span class="rail-lb">Cyl</span></button>
  <button class="rail-btn rt-curved" data-tool="sphere" title="[SOLID · CURVED] Create Closed Exact Analytic Sphere Solid"><span class="rail-ic">●</span><span class="rail-lb">Sph</span></button>
  <div class="rail-sep"></div>
  <span class="rail-cat" style="color:#a78bfa;">NURBS</span>
  <button class="rail-btn rt-nurbs" data-tool="revolve" title="[NURBS] Create Open Exact Rational NURBS Revolve Surface"><span class="rail-ic">◎</span><span class="rail-lb">Rev</span></button>
  <button class="rail-btn rt-nurbs" data-tool="fillet" title="[NURBS] Create Choi &amp; Ju Rolling-Ball NURBS Fillet Surface"><span class="rail-ic">╭</span><span class="rail-lb">BossF</span></button>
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
  <div class="ol-tools">
    <input type="text" id="olSearch" placeholder="Filter outliner... (/ locate)" oninput="APP.searchQuery=this.value.toLowerCase();renderOutliner();" />
    <button class="ol-mini" title="Group Selected (Ctrl+G)" onclick="doGroupSelected()">Grp</button>
    <button class="ol-mini" title="Isolate Selected (.)" onclick="doIsolateSelected()">Iso</button>
    <button class="ol-mini" title="Unhide All (Alt+H)" onclick="runCmd({op:'show_all'})">All</button>
  </div>
  <div class="sec-hd"><span>Outliner (Shift-Click for Boolean)</span><span id="bodyCount">0</span></div>
  <div id="repFilterBar"></div>
  <div id="bodyList"></div>
</div>

<!-- Floating Rep Type Viewport Color Legend -->
<div id="repLegend" class="glass">
  <div class="sec-hd"><span>Viewport: Rep Type</span><button class="icon-btn" title="Back to Studio Shading" onclick="setShaderMode(0)">✕</button></div>
  <div class="leg-row"><span class="leg-sw" style="background:rgb(56,189,247);"></span><b>SOLID · BREP</b><span class="leg-sub">Planar Solid</span></div>
  <div class="leg-row"><span class="leg-sw" style="background:rgb(51,212,153);"></span><b>SOLID · CURVED</b><span class="leg-sub">Analytic Solid</span></div>
  <div class="leg-row"><span class="leg-sw" style="background:rgb(166,140,250);"></span><b>NURBS / CLS-A</b><span class="leg-sub">Parametric Sheet</span></div>
  <div class="leg-row"><span class="leg-sw" style="background:rgb(250,191,36);"></span><b>SUBD · NURBS</b><span class="leg-sub">SubD → Splines</span></div>
  <div class="leg-row"><span class="leg-sw" style="background:rgb(250,112,133);"></span><b>POLY MESH</b><span class="leg-sub">Triangle Mesh</span></div>
</div>

<!-- Top-Right Interactive 3D Orientation Cube & Camera Controls -->
<div id="viewRig" class="glass">
  <canvas id="cubeCanvas" width="164" height="164" title="Click a face to snap view · Drag to orbit"></canvas>
  <div class="view-col">
    <button class="v-btn" id="btnOrtho" onclick="toggleOrtho()" title="Toggle Perspective / Orthographic Camera (Num 5)">Persp (5)</button>
    <button class="v-btn" onclick="frameScene()" title="Frame Scene (/)">Frame (/)</button>
    <button class="v-btn" id="btnSecPop" onclick="toggleSectionPop()" title="Live Section Analysis Cutaway Plane">Section Cut</button>
  </div>
</div>

<!-- Section Analysis Cutaway Popover -->
<div id="sectionPop" class="glass">
  <div class="sec-hd"><span>Section Analysis Plane</span><button class="icon-btn" onclick="toggleSectionPop(false)">✕</button></div>
  <div class="prop-grid-4">
    <button class="btn" id="secOff" onclick="setSectionAxis(0)">Off</button>
    <button class="btn" id="secX" onclick="setSectionAxis(1)">X</button>
    <button class="btn" id="secY" onclick="setSectionAxis(2)">Y</button>
    <button class="btn" id="secZ" onclick="setSectionAxis(3)">Z</button>
  </div>
  <div class="field">
    <label>Plane Offset: <b id="secPosVal">0.00</b></label>
    <input type="range" id="secSlider" min="-6" max="6" step="0.05" value="0" oninput="APP.section.pos=parseFloat(this.value);document.getElementById('secPosVal').textContent=APP.section.pos.toFixed(2);" />
  </div>
  <button class="btn" onclick="APP.section.sign *= -1; setToast('Flipped Section Cut side');">⇄ Flip Cut Side</button>
</div>

<!-- Floating Right Context Inspector / Modal Command Dialog -->
<div id="inspector" class="glass"></div>

<!-- Status Toast -->
<div id="toast" class="glass">Loading Aether Kernel...</div>

<!-- Contextual Bottom Action Bar (becomes Live Modal Prompt Strip when a modal tool is active!) -->
<div id="ctxWrap" class="glass"></div>

<!-- Floating Bottom Command Dock -->
<div id="bottomBar" class="glass">
  <button class="sh-btn" id="btnUndo" title="Undo (Ctrl+Z)">↶ Undo</button>
  <button class="sh-btn" id="btnRedo" title="Redo (Ctrl+Y)">↷ Redo</button>
  <div class="dock-sep"></div>
  <button class="sh-btn active" data-shader="0">Studio</button>
  <button class="sh-btn" data-shader="7" title="Glossy Studio Ceramic MatCap">Ceramic</button>
  <button class="sh-btn" data-shader="8" title="Reflective Chrome MatCap for surface evaluation">Chrome</button>
  <button class="sh-btn" data-shader="6" title="Color-code by exact geometry representation (T)">Rep Type</button>
  <button class="sh-btn" data-shader="1">Zebra</button>
  <button class="sh-btn" data-shader="3">Gauss K</button>
  <button class="sh-btn" data-shader="4">Normals</button>
  <button class="sh-btn" data-shader="5">X-Ray</button>
  <div class="dock-sep"></div>
  <button class="sh-btn active" id="togEdges" title="Toggle Sharp B-Rep / Patch Edges">Edges</button>
  <button class="sh-btn" id="togWire" title="Toggle Triangle Mesh Wireframe Overlay (W)">Wire</button>
  <button class="sh-btn active" id="togCage" title="Toggle Class-A / NURBS / SubD Control Cage">CV Cage</button>
  <div class="dock-sep"></div>
  <button class="sh-btn" id="btnImportStep">Import .STEP</button>
  <input type="file" id="stepFileInput" accept=".step,.stp" style="display:none" />
  <button class="sh-btn" id="btnExportStep" onclick="doExport('step')" title="Export exact ISO 10303-21 STEP AP242">.STEP</button>
  <button class="sh-btn" onclick="doExport('glb')">.GLB</button>
  <button class="sh-btn" onclick="doExport('stl')">.STL</button>
  <button class="sh-btn" onclick="doExport('obj')">.OBJ</button>
</div>

<!-- Fuzzy Command Search Palette (F) -->
<div id="cmdPalette" onclick="if(event.target===this)closeCommandPalette()">
  <div class="pal-box glass">
    <input type="text" id="palInput" placeholder="Type any command (e.g. fillet, move, rotate, box, section, group, step)..." autocomplete="off" />
    <div id="palList"></div>
  </div>
</div>

<!-- Radial Pie Menu (Shift+Q) -->
<div id="pieOverlay" onclick="if(event.target===this)closePieMenu()">
  <svg id="pieMenu" viewBox="-130 -130 260 260"></svg>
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
  selectedIds: [],      // [primaryId] or [targetId, toolId, ...]
  selectMode: 'body',   // 'cv' | 'edge' | 'face' | 'body' | 'all'
  pickedCv: null,       // { bodyId, cvIndex, pt:[x,y,z] }
  pickedFace: null,     // { bodyId, faceIndex }
  pickedEdges: null,    // { bodyId, edgeIndices: [idx, ...] }
  createTool: null,
  repFilter: 'all',     // 'all' | 'solid' | 'nurbs' | 'subd' | 'polygon'
  searchQuery: '',
  collapsedGroups: new Set(),
  tangentProp: true,
  shaderMode: 0,
  showEdges: true,
  showWire: false,
  showCage: true,
  ortho: false,
  section: { axis: 0, pos: 0.0, sign: 1.0 }, // axis: 0=off, 1=X, 2=Y, 3=Z
  modal: null,          // active modal command { kind, ids, axis, value, segments, startX, startY, pivot, ... }
  failFlash: null,      // { bodyId, edges, face, until }
  canUndo: false,
  canRedo: false,
  lastMvp: null,
  lastMouse: { x: window.innerWidth * 0.5, y: window.innerHeight * 0.48 },
};

let cam = { yaw: 0.72, pitch: 0.48, dist: 14.5, target: [0, 0, 1.1] };

function repCss(rep) {
  const [r, g, b] = (rep && rep.rgb) ? rep.rgb : [0.22, 0.74, 0.97];
  const R = Math.round(r * 255), G = Math.round(g * 255), B = Math.round(b * 255);
  return { solid: `rgb(${R},${G},${B})`, bg: `rgba(${R},${G},${B},0.16)`, border: `rgba(${R},${G},${B},0.50)` };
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
      // Visual Failure Highlighting: flash offending edges or face in red for 1.8s!
      if (data.failed_body && ((data.failed_edges && data.failed_edges.length) || data.failed_face !== undefined)) {
        APP.failFlash = {
          bodyId: data.failed_body,
          edges: data.failed_edges || [],
          face: data.failed_face !== undefined ? data.failed_face : null,
          until: performance.now() + 1850,
        };
      }
      return null;
    }
    APP.failFlash = null;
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
  if (APP.pickedCv && !liveIds.has(APP.pickedCv.bodyId)) APP.pickedCv = null;

  rebuildAllGpuBuffers();
  if (reframe) frameScene();
  syncSectionBounds();
  renderOutliner();
  renderInspector();
  renderContextBar();
}

// ===================== Outliner (Groups, Lock, Search, Rep Filter) =====================
function renderBodyRowHtml(b) {
  const sIdx = APP.selectedIds.indexOf(b.id);
  const cls = (sIdx === 0 ? 'sel-primary' : (sIdx >= 1 ? 'sel-tool' : '')) + (b.locked ? ' is-locked' : '');
  const rgb = `rgb(${Math.round(b.color[0]*255)},${Math.round(b.color[1]*255)},${Math.round(b.color[2]*255)})`;
  const rc = repCss(b.rep);
  const tag = sIdx === 0 ? (APP.selectedIds.length === 2 ? ' [A]' : '') : (sIdx === 1 && APP.selectedIds.length === 2 ? ' [B]' : '');
  const tip = b.rep ? `${b.rep.title} — ${b.rep.topo} | ${b.rep.math}` : b.badge;
  return `<div class="body-row ${cls}" data-id="${b.id}" title="${tip}" style="border-left-color:${rc.solid};">
    <span class="swatch" style="background:${rgb};opacity:${b.visible?1:0.3}"></span>
    <span class="b-name" style="opacity:${b.visible?1:0.45}">${b.name}${tag}</span>
    ${repPillHtml(b.rep, b.badge)}
    <button class="icon-btn ${b.locked?'locked-on':''}" title="${b.locked?'Unlock Viewport Picking':'Lock (Prevent Viewport Picking)'}" onclick="event.stopPropagation();runCmd({op:'set_locked',id:${b.id},locked:${!b.locked}})">${b.locked?'🔒':'🔓'}</button>
    <button class="icon-btn" title="Toggle Visibility (H)" onclick="event.stopPropagation();runCmd({op:'set_visible',id:${b.id},visible:${!b.visible}})">${b.visible?'👁':'○'}</button>
    <button class="icon-btn" title="Delete (X)" onclick="event.stopPropagation();runCmd({op:'delete',id:${b.id}})">✕</button>
  </div>`;
}

function renderOutliner() {
  const counts = {
    all: APP.bodies.length,
    solid: APP.bodies.filter(b => repMatchesFilter(b, 'solid')).length,
    nurbs: APP.bodies.filter(b => repMatchesFilter(b, 'nurbs')).length,
    subd: APP.bodies.filter(b => repMatchesFilter(b, 'subd')).length,
    polygon: APP.bodies.filter(b => repMatchesFilter(b, 'polygon')).length,
  };
  const q = APP.searchQuery.trim();
  const shown = APP.bodies.filter(b =>
    repMatchesFilter(b, APP.repFilter) &&
    (!q || b.name.toLowerCase().includes(q) || (b.group && b.group.toLowerCase().includes(q)) || (b.rep && b.rep.pill.toLowerCase().includes(q)))
  );
  document.getElementById('bodyCount').textContent =
    (APP.repFilter === 'all' && !q) ? `${APP.bodies.length}` : `${shown.length}/${APP.bodies.length}`;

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

  // Group bodies by Outliner folder while preserving creation order
  const groups = new Map();
  const ungrouped = [];
  for (const b of shown) {
    if (b.group) {
      if (!groups.has(b.group)) groups.set(b.group, []);
      groups.get(b.group).push(b);
    } else {
      ungrouped.push(b);
    }
  }

  let html = '';
  for (const [gname, members] of groups.entries()) {
    const collapsed = APP.collapsedGroups.has(gname);
    const enc = gname.replace(/'/g, "\\'");
    const idsJson = JSON.stringify(members.map(m => m.id));
    html += `<div class="grp-hd" onclick="toggleGroupCollapse('${enc}')">
      <span>${collapsed ? '▸' : '▾'} 📁 ${gname}</span>
      <span style="margin-left:auto;color:var(--muted);font-size:9.5px;">${members.length}</span>
      <button class="icon-btn" title="Select Group" onclick="event.stopPropagation();APP.selectedIds=${idsJson};APP.pickedFace=null;APP.pickedEdges=null;renderOutliner();renderInspector();renderContextBar();">◎</button>
      <button class="icon-btn" title="Ungroup (Alt+G)" onclick="event.stopPropagation();runCmd({op:'ungroup',ids:${idsJson}})">⊟</button>
    </div>`;
    if (!collapsed) {
      html += `<div class="grp-children">${members.map(renderBodyRowHtml).join('')}</div>`;
    }
  }
  html += ungrouped.map(renderBodyRowHtml).join('');
  list.innerHTML = html;

  list.querySelectorAll('.body-row').forEach(row => {
    row.onclick = (e) => {
      const id = parseInt(row.dataset.id, 10);
      cancelModal(true);
      APP.createTool = null;
      selectBody(id, e.shiftKey);
    };
  });
  updateExportButtons();
}

function toggleGroupCollapse(gname) {
  if (APP.collapsedGroups.has(gname)) APP.collapsedGroups.delete(gname);
  else APP.collapsedGroups.add(gname);
  renderOutliner();
}
function scrollOutlinerToSelection() {
  if (!APP.selectedIds.length) return;
  const row = document.querySelector(`#bodyList .body-row[data-id="${APP.selectedIds[0]}"]`);
  if (row) row.scrollIntoView({ behavior: 'smooth', block: 'center' });
}

function selectBody(id, additive=false) {
  if (additive && APP.selectedIds.length >= 1) {
    if (APP.selectedIds.includes(id)) APP.selectedIds = APP.selectedIds.filter(x => x !== id);
    else APP.selectedIds = [...APP.selectedIds, id];
  } else {
    APP.selectedIds = [id];
  }
  APP.pickedFace = null;
  APP.pickedEdges = null;
  APP.pickedCv = null;
  renderOutliner();
  renderInspector();
  renderContextBar();
}

function doGroupSelected() {
  if (!APP.selectedIds.length) { setToast('Select 1 or more bodies first (Ctrl+G)', true); return; }
  runCmd({ op: 'group', ids: APP.selectedIds });
}
function doUngroupSelected() {
  if (!APP.selectedIds.length) return;
  runCmd({ op: 'ungroup', ids: APP.selectedIds });
}
function doHideSelected() {
  if (!APP.selectedIds.length) return;
  runCmd({ op: 'hide_selected', ids: APP.selectedIds });
}
function doIsolateSelected() {
  if (!APP.selectedIds.length) { runCmd({ op: 'show_all' }); return; }
  runCmd({ op: 'isolate', ids: APP.selectedIds });
}

// ===================== Contextual Bottom Bar & Modal Prompt Strip =====================
function renderContextBar() {
  const el = document.getElementById('ctxWrap');
  if (APP.modal) {
    el.classList.add('prompt-mode');
    const m = APP.modal;
    let label = '', valStr = '', keys = '';
    if (m.kind === 'move') {
      label = 'MOVE (G)';
      valStr = `${m.axis} · Δ (${m.vec.map(v=>v.toFixed(2)).join(', ')})`;
      keys = `<b>X/Y/Z</b> Axis · <b>⇧X/Y/Z</b> Plane · <b>Tab</b> Type · <b>RMB / Enter</b> OK · <b>Esc</b> Cancel`;
    } else if (m.kind === 'rotate') {
      label = 'ROTATE (R)';
      valStr = `${m.axis} · ${(m.value >= 0 ? '+' : '') + m.value.toFixed(1)}°`;
      keys = `<b>X/Y/Z</b> Axis · <b>Shift</b> 5° Snap · <b>Tab</b> Type · <b>RMB / Enter</b> OK · <b>Esc</b> Cancel`;
    } else if (m.kind === 'scale') {
      label = 'SCALE (S)';
      valStr = `${m.axis} · ${m.value.toFixed(2)}×`;
      keys = `<b>X/Y/Z</b> Axis · <b>Tab</b> Type · <b>RMB / Enter</b> OK · <b>Esc</b> Cancel`;
    } else if (m.kind === 'bevel') {
      const isFillet = m.value >= 0;
      label = isFillet ? 'FILLET (B+)' : 'CHAMFER (B−)';
      valStr = isFillet ? `R = ${Math.abs(m.value).toFixed(2)} (${m.segments} segs)` : `d = ${Math.abs(m.value).toFixed(2)}`;
      keys = `Drag <b>+ Fillet / − Chamfer</b> · <b>D</b> Segs · <b>Tab</b> Type · <b>RMB / Enter</b> OK · <b>Esc</b> Cancel`;
    } else if (m.kind === 'push_pull') {
      label = `PUSH / PULL FACE #${m.faceIndex}`;
      valStr = `${m.value >= 0 ? '+' : ''}${m.value.toFixed(2)}`;
      keys = `Drag Normal · <b>Tab</b> Type · <b>RMB / Enter</b> OK · <b>Esc</b> Cancel`;
    } else if (m.kind === 'shell') {
      label = `SHELL HOLLOW (Face #${m.faceIndex})`;
      valStr = `t = ${m.value.toFixed(2)}`;
      keys = `Drag Wall Thickness · <b>Tab</b> Type · <b>RMB / Enter</b> OK · <b>Esc</b> Cancel`;
    }
    el.innerHTML = `<span class="prompt-tag">${label}</span><span class="prompt-val">${valStr}</span><span class="prompt-keys">${keys}</span>`;
    return;
  }

  el.classList.remove('prompt-mode');
  if (APP.pickedEdges && APP.pickedEdges.edgeIndices.length > 0) {
    const bid = APP.pickedEdges.bodyId;
    el.innerHTML = `
      <button class="ctx-btn hi-gold" onclick="startModalBevel()">Fillet / Chamfer <kbd>B</kbd></button>
      <button class="ctx-btn" onclick="expandPickedTangentChains(${bid})">Tangent Chain</button>
      <button class="ctx-btn" onclick="selectAllConvexEdges(${bid})">All Convex</button>
      <button class="ctx-btn" onclick="convertSelection('body')">Parent Body <kbd>^4</kbd></button>
    `;
  } else if (APP.pickedFace) {
    const { bodyId, faceIndex } = APP.pickedFace;
    el.innerHTML = `
      <button class="ctx-btn hi-org" onclick="startModalPushPull()">Push / Pull <kbd>E</kbd></button>
      <button class="ctx-btn hi-org" onclick="startModalShell()">Shell Hollow <kbd>O</kbd></button>
      <button class="ctx-btn hi-gold" onclick="openSketchOnFace(${bodyId},${faceIndex})">Sketch on Face <kbd>K</kbd></button>
      <button class="ctx-btn" onclick="convertSelection('edge')">Boundary Edges <kbd>^2</kbd></button>
      <button class="ctx-btn" onclick="convertSelection('body')">Parent Body <kbd>^4</kbd></button>
    `;
  } else if (APP.pickedCv) {
    el.innerHTML = `
      <button class="ctx-btn" onclick="convertSelection('body')">Parent Body <kbd>^4</kbd></button>
      <button class="ctx-btn" onclick="APP.pickedCv=null;renderInspector();renderContextBar();">Clear CV</button>
    `;
  } else if (APP.selectedIds.length === 2) {
    el.innerHTML = `
      <button class="ctx-btn hi-org" onclick="doBoolean('difference')">Boolean Cut A\\B <kbd>Q</kbd></button>
      <button class="ctx-btn hi" onclick="doBoolean('union')">Union A∪B</button>
      <button class="ctx-btn" onclick="doBoolean('intersection')">Intersect A∩B</button>
      <button class="ctx-btn" onclick="APP.selectedIds.reverse();renderOutliner();renderInspector();">⇄ Swap</button>
      <button class="ctx-btn" onclick="doGroupSelected()">Group <kbd>^G</kbd></button>
    `;
  } else if (APP.selectedIds.length >= 1) {
    el.innerHTML = `
      <button class="ctx-btn hi" onclick="startModalTransform('move')">Move <kbd>G</kbd></button>
      <button class="ctx-btn hi" onclick="startModalTransform('rotate')">Rotate <kbd>R</kbd></button>
      <button class="ctx-btn hi" onclick="startModalTransform('scale')">Scale <kbd>S</kbd></button>
      <button class="ctx-btn" onclick="runCmd({op:'duplicate',ids:APP.selectedIds})">Duplicate <kbd>⇧D</kbd></button>
      <button class="ctx-btn" onclick="doGroupSelected()">Group <kbd>^G</kbd></button>
      <button class="ctx-btn" onclick="doHideSelected()">Hide <kbd>H</kbd></button>
      <button class="ctx-btn" onclick="doIsolateSelected()">Isolate <kbd>.</kbd></button>
      <button class="ctx-btn" onclick="runCmd({op:'delete',ids:APP.selectedIds})">Delete <kbd>X</kbd></button>
    `;
  } else {
    el.innerHTML = `
      <button class="ctx-btn hi" onclick="openWorldSketchModal()">2D Sketch <kbd>K</kbd></button>
      <button class="ctx-btn" onclick="APP.createTool='box';renderInspector();">Box</button>
      <button class="ctx-btn" onclick="APP.createTool='cylinder';renderInspector();">Cylinder</button>
      <button class="ctx-btn" onclick="APP.createTool='sphere';renderInspector();">Sphere</button>
      <button class="ctx-btn hi-gold" onclick="openCommandPalette()">Command Search <kbd>F</kbd></button>
      <button class="ctx-btn" onclick="openPieMenu(window.innerWidth*0.5,window.innerHeight*0.46)">Pie Menu <kbd>⇧Q</kbd></button>
    `;
  }
}

// ===================== Modal Direct-Modeling Command Engine =====================
function computeSelectionPivot(ids) {
  let mn = [1e9,1e9,1e9], mx = [-1e9,-1e9,-1e9], any = false;
  for (const id of ids) {
    const b = APP.bodies.find(x => x.id === id);
    if (!b) continue;
    any = true;
    for (let k=0;k<3;k++) { mn[k]=Math.min(mn[k],b.aabb[k]); mx[k]=Math.max(mx[k],b.aabb[k+3]); }
  }
  return any ? [(mn[0]+mx[0])*0.5,(mn[1]+mx[1])*0.5,(mn[2]+mx[2])*0.5] : [0,0,0];
}

function startModalTransform(kind) {
  if (!APP.selectedIds.length) { setToast('Select a body first', true); return; }
  APP.createTool = null;
  const ids = APP.selectedIds.slice();
  const pivot = computeSelectionPivot(ids);
  APP.modal = {
    kind,
    ids,
    pivot,
    axis: kind === 'rotate' ? 'Z' : (kind === 'scale' ? 'XYZ' : 'FREE'),
    value: kind === 'scale' ? 1.0 : 0.0,
    vec: [0, 0, 0],
    startX: APP.lastMouse.x,
    startY: APP.lastMouse.y,
  };
  canvas.style.cursor = 'ew-resize';
  renderInspector();
  renderContextBar();
}

function startModalBevel() {
  if (!APP.pickedEdges || !APP.pickedEdges.edgeIndices.length) {
    setToast('Select one or more sharp edges in Edge Mode (2) first', true);
    return;
  }
  APP.createTool = null;
  APP.modal = {
    kind: 'bevel',
    bodyId: APP.pickedEdges.bodyId,
    edges: APP.pickedEdges.edgeIndices.slice(),
    value: 0.25, // > 0 = Fillet, < 0 = Chamfer
    segments: 10,
    startX: APP.lastMouse.x,
    startY: APP.lastMouse.y,
  };
  canvas.style.cursor = 'ew-resize';
  renderInspector();
  renderContextBar();
}

function startModalPushPull() {
  if (!APP.pickedFace) { setToast('Click a planar face in Face Mode (3) first', true); return; }
  const b = APP.bodies.find(x => x.id === APP.pickedFace.bodyId);
  const fm = b && b.faces ? b.faces.find(f => f.i === APP.pickedFace.faceIndex) : null;
  if (!b || !fm) return;
  APP.createTool = null;
  APP.modal = {
    kind: 'push_pull',
    bodyId: b.id,
    faceIndex: fm.i,
    normal: fm.n,
    origin: fm.c,
    value: 0.50,
    startX: APP.lastMouse.x,
    startY: APP.lastMouse.y,
  };
  canvas.style.cursor = 'ns-resize';
  renderInspector();
  renderContextBar();
}

function startModalShell() {
  if (!APP.pickedFace) { setToast('Click an opening face in Face Mode (3) first', true); return; }
  APP.createTool = null;
  APP.modal = {
    kind: 'shell',
    bodyId: APP.pickedFace.bodyId,
    faceIndex: APP.pickedFace.faceIndex,
    value: 0.30,
    startX: APP.lastMouse.x,
    startY: APP.lastMouse.y,
  };
  canvas.style.cursor = 'ew-resize';
  renderInspector();
  renderContextBar();
}

function setModalAxis(axis) {
  if (!APP.modal) return;
  APP.modal.axis = axis;
  if (APP.modal.kind === 'move') {
    const v = APP.modal.value;
    APP.modal.vec = axis === 'X' ? [v,0,0] : axis === 'Y' ? [0,v,0] : axis === 'Z' ? [0,0,v] : [0,0,0];
  }
  renderInspector();
  renderContextBar();
}

function setModalNumericValue(val) {
  const m = APP.modal;
  if (!m || Number.isNaN(val)) return;
  m.value = val;
  if (m.kind === 'move') {
    if (m.axis === 'X') m.vec = [val, 0, 0];
    else if (m.axis === 'Y') m.vec = [0, val, 0];
    else if (m.axis === 'Z') m.vec = [0, 0, val];
    else m.vec = [val, 0, 0];
  }
  renderContextBar();
}

function cancelModal(silent=false) {
  if (!APP.modal) return;
  APP.modal = null;
  canvas.style.cursor = 'default';
  if (!silent) setToast('Cancelled');
  renderInspector();
  renderContextBar();
}

async function confirmModal() {
  const m = APP.modal;
  if (!m) return;
  APP.modal = null;
  canvas.style.cursor = 'default';
  renderInspector();
  renderContextBar();

  if (m.kind === 'move') {
    if (Math.hypot(m.vec[0], m.vec[1], m.vec[2]) >= 1e-4) {
      await runCmd({ op: 'translate', ids: m.ids, dx: m.vec[0], dy: m.vec[1], dz: m.vec[2] });
    }
  } else if (m.kind === 'rotate') {
    if (Math.abs(m.value) >= 0.05) {
      await runCmd({ op: 'rotate', ids: m.ids, axis: m.axis.toLowerCase(), deg: m.value });
    }
  } else if (m.kind === 'scale') {
    const s = Math.max(0.05, Math.min(20, m.value));
    if (Math.abs(s - 1.0) >= 1e-3) {
      const sx = (m.axis === 'XYZ' || m.axis === 'X') ? s : 1.0;
      const sy = (m.axis === 'XYZ' || m.axis === 'Y') ? s : 1.0;
      const sz = (m.axis === 'XYZ' || m.axis === 'Z') ? s : 1.0;
      await runCmd({ op: 'scale', ids: m.ids, sx, sy, sz });
    }
  } else if (m.kind === 'bevel') {
    const mag = Math.abs(m.value);
    if (mag >= 0.02) {
      if (m.value >= 0) {
        const d = await runCmd({ op: 'fillet_edges', id: m.bodyId, edges: m.edges, radius: mag, segments: m.segments });
        if (d) { APP.pickedEdges = null; renderInspector(); renderContextBar(); }
      } else {
        const d = await runCmd({ op: 'chamfer_edges', id: m.bodyId, edges: m.edges, distance: mag });
        if (d) { APP.pickedEdges = null; renderInspector(); renderContextBar(); }
      }
    }
  } else if (m.kind === 'push_pull') {
    if (Math.abs(m.value) >= 0.01) {
      const d = await runCmd({ op: 'push_pull', id: m.bodyId, face_index: m.faceIndex, distance: m.value });
      if (d) { APP.pickedFace = null; renderInspector(); renderContextBar(); }
    }
  } else if (m.kind === 'shell') {
    if (m.value >= 0.05) {
      const d = await runCmd({ op: 'shell', id: m.bodyId, face_index: m.faceIndex, thickness: m.value });
      if (d) { APP.pickedFace = null; renderInspector(); renderContextBar(); }
    }
  }
}

// ===================== Selection Modes & Ctrl+1..4 Domain Conversion =====================
function setSelectMode(mode) {
  APP.selectMode = mode;
  document.getElementById('modeCv').className   = 'sel-pill' + (mode === 'cv'   ? ' act-cv'   : '');
  document.getElementById('modeEdge').className = 'sel-pill' + (mode === 'edge' ? ' act-edge' : '');
  document.getElementById('modeFace').className = 'sel-pill' + (mode === 'face' ? ' act-face' : '');
  document.getElementById('modeBody').className = 'sel-pill' + (mode === 'body' ? ' act-body' : '');
  document.getElementById('modeAll').className  = 'sel-pill' + (mode === 'all'  ? ' act-all'  : '');
  if (mode !== 'cv' && mode !== 'all') APP.pickedCv = null;
  if (mode !== 'face' && mode !== 'all') APP.pickedFace = null;
  if (mode !== 'edge' && mode !== 'all') APP.pickedEdges = null;
  const msgs = {
    cv: 'CV / Vertex Mode (1): Click any highlighted vertex or NURBS/Bézier/SubD control point to inspect',
    edge: 'Edge Mode (2): Click edge (Tangent Propagation ON) → press B to drag Fillet (+) or Chamfer (−)',
    face: 'Face Mode (3): Click planar face → Push/Pull (E), Shell (O), Sketch on Face (K), or Ctrl+2 for Boundary Edges',
    body: 'Body Mode (4): Move (G), Rotate (R), Scale (S), or Shift+Click 2 Solids → Boolean (Q)',
    all: 'All Mode (5): Automatically picks sharp Edges near cursor, otherwise Faces & Bodies',
  };
  setToast(msgs[mode] || '');
  renderInspector();
  renderContextBar();
}

function convertSelection(targetMode) {
  if (targetMode === 'edge') {
    // Convert Picked Face -> all its incident sharp boundary edges! Or Body -> all sharp edges!
    if (APP.pickedFace) {
      const b = APP.bodies.find(x => x.id === APP.pickedFace.bodyId);
      const fm = b && b.faces ? b.faces.find(f => f.i === APP.pickedFace.faceIndex) : null;
      if (b && fm && fm.e && fm.e.length) {
        APP.pickedFace = null;
        APP.pickedEdges = { bodyId: b.id, edgeIndices: fm.e.slice() };
        setSelectMode('edge');
        setToast(`Converted Face #${fm.i} → ${fm.e.length} boundary edge(s)`);
        return;
      }
    }
    if (APP.selectedIds.length === 1) {
      const b = APP.bodies.find(x => x.id === APP.selectedIds[0]);
      if (b && b.pick_edges && b.pick_edges.length) {
        APP.pickedFace = null;
        APP.pickedEdges = { bodyId: b.id, edgeIndices: b.pick_edges.map(e => e.i) };
        setSelectMode('edge');
        setToast(`Converted Body → ${b.pick_edges.length} sharp edges`);
        return;
      }
    }
  } else if (targetMode === 'body') {
    const bid = (APP.pickedEdges && APP.pickedEdges.bodyId) || (APP.pickedFace && APP.pickedFace.bodyId) || (APP.pickedCv && APP.pickedCv.bodyId) || APP.selectedIds[0];
    if (bid) {
      APP.selectedIds = [bid];
      setSelectMode('body');
      renderOutliner();
      return;
    }
  } else if (targetMode === 'face') {
    setSelectMode('face');
    return;
  } else if (targetMode === 'cv') {
    setSelectMode('cv');
    return;
  }
  setSelectMode(targetMode);
}

// ===================== Context Inspector / Floating Command Dialog =====================
function renderInspector() {
  updateExportButtons();
  const el = document.getElementById('inspector');

  // 0. Active Modal Command Dialog (Floating Dialog Pattern)
  if (APP.modal) {
    el.classList.add('modal-active');
    const m = APP.modal;
    let bodyHtml = '';
    if (m.kind === 'move') {
      bodyHtml = `
        <div class="sec-hd"><span>Move Command (G)</span><span style="color:var(--accent)">${m.axis}</span></div>
        <div class="prop-grid-4">
          ${['FREE','X','Y','Z'].map(a => `<button class="btn ${m.axis===a?'btn-primary':''}" onclick="setModalAxis('${a}')">${a}</button>`).join('')}
        </div>
        <div class="field"><label>Distance (Tab to type)</label>
          <input type="number" id="modalNum" step="0.1" value="${m.value.toFixed(2)}" oninput="setModalNumericValue(parseFloat(this.value))" onkeydown="if(event.key==='Enter')confirmModal();if(event.key==='Escape')cancelModal();" />
        </div>
        <div class="metric"><div class="metric-k">Live Offset (dX, dY, dZ)</div><div class="metric-v">${m.vec.map(v=>v.toFixed(2)).join(', ')}</div></div>`;
    } else if (m.kind === 'rotate') {
      bodyHtml = `
        <div class="sec-hd"><span>Rotate Command (R)</span><span style="color:var(--accent)">Axis ${m.axis}</span></div>
        <div class="prop-grid-3">
          ${['X','Y','Z'].map(a => `<button class="btn ${m.axis===a?'btn-primary':''}" onclick="setModalAxis('${a}')">${a} Axis</button>`).join('')}
        </div>
        <div class="field"><label>Angle Degrees (Tab to type)</label>
          <input type="number" id="modalNum" step="5" value="${m.value.toFixed(1)}" oninput="setModalNumericValue(parseFloat(this.value))" onkeydown="if(event.key==='Enter')confirmModal();if(event.key==='Escape')cancelModal();" />
        </div>
        <div class="prop-grid-3">
          ${[-90, 45, 90].map(a => `<button class="btn" onclick="APP.modal.value=${a};renderInspector();renderContextBar();">${a>0?'+':''}${a}°</button>`).join('')}
        </div>`;
    } else if (m.kind === 'scale') {
      bodyHtml = `
        <div class="sec-hd"><span>Scale Command (S)</span><span style="color:var(--accent)">${m.axis}</span></div>
        <div class="prop-grid-4">
          ${['XYZ','X','Y','Z'].map(a => `<button class="btn ${m.axis===a?'btn-primary':''}" onclick="setModalAxis('${a}')">${a}</button>`).join('')}
        </div>
        <div class="field"><label>Scale Factor (Tab to type)</label>
          <input type="number" id="modalNum" step="0.05" value="${m.value.toFixed(2)}" oninput="setModalNumericValue(parseFloat(this.value))" onkeydown="if(event.key==='Enter')confirmModal();if(event.key==='Escape')cancelModal();" />
        </div>`;
    } else if (m.kind === 'bevel') {
      const isFil = m.value >= 0;
      bodyHtml = `
        <div class="sec-hd"><span>${isFil ? 'Rolling-Ball Fillet' : 'Bevel Chamfer'} (B)</span><span style="color:var(--gold)">${m.edges.length} edge(s)</span></div>
        <div style="font-size:10.5px;color:var(--muted);">Drag mouse right (<b>+</b>) for <b>Fillet</b> or left (<b>−</b>) for <b>Chamfer</b>.</div>
        <div class="field"><label>${isFil ? 'Fillet Radius (+R)' : 'Chamfer Distance (−d)'} (Tab to type)</label>
          <input type="number" id="modalNum" step="0.02" value="${m.value.toFixed(2)}" oninput="setModalNumericValue(parseFloat(this.value));renderInspector();" onkeydown="if(event.key==='Enter')confirmModal();if(event.key==='Escape')cancelModal();" />
        </div>
        <div class="field"><label>Arc Smoothness (D): <b>${m.segments} segs</b></label>
          <input type="range" min="6" max="16" step="2" value="${m.segments}" oninput="APP.modal.segments=parseInt(this.value,10);renderInspector();renderContextBar();" />
        </div>
        <div class="prop-grid">
          <button class="btn ${isFil?'btn-primary':''}" onclick="APP.modal.value=Math.abs(APP.modal.value)||0.25;renderInspector();renderContextBar();">Fillet (+)</button>
          <button class="btn ${!isFil?'btn-gold':''}" onclick="APP.modal.value=-(Math.abs(APP.modal.value)||0.25);renderInspector();renderContextBar();">Chamfer (−)</button>
        </div>`;
    } else if (m.kind === 'push_pull') {
      bodyHtml = `
        <div class="sec-hd"><span>Push / Pull Face #${m.faceIndex} (E)</span><span style="color:var(--orange)">Direct</span></div>
        <div class="field"><label>Offset Distance (+Pull / −Push) (Tab)</label>
          <input type="number" id="modalNum" step="0.05" value="${m.value.toFixed(2)}" oninput="setModalNumericValue(parseFloat(this.value))" onkeydown="if(event.key==='Enter')confirmModal();if(event.key==='Escape')cancelModal();" />
        </div>`;
    } else if (m.kind === 'shell') {
      bodyHtml = `
        <div class="sec-hd"><span>Shell Hollow (O)</span><span style="color:var(--orange)">Open Face #${m.faceIndex}</span></div>
        <div class="field"><label>Wall Thickness (Tab to type)</label>
          <input type="number" id="modalNum" step="0.02" min="0.05" value="${m.value.toFixed(2)}" oninput="setModalNumericValue(Math.max(0.05,parseFloat(this.value)||0.1))" onkeydown="if(event.key==='Enter')confirmModal();if(event.key==='Escape')cancelModal();" />
        </div>`;
    }
    el.innerHTML = `${bodyHtml}
      <div class="prop-grid" style="margin-top:2px;">
        <button class="btn btn-green" onclick="confirmModal()">OK (RMB / Enter)</button>
        <button class="btn btn-danger" onclick="cancelModal()">Cancel (Esc)</button>
      </div>`;
    return;
  }
  el.classList.remove('modal-active');

  // 1. Creation Tool Panel
  if (APP.createTool) {
    el.innerHTML = buildCreateToolHtml(APP.createTool);
    return;
  }

  // 2. Two-Body Boolean Context Panel (`Q`)
  if (APP.selectedIds.length === 2) {
    const a = APP.bodies.find(b => b.id === APP.selectedIds[0]);
    const b = APP.bodies.find(b => b.id === APP.selectedIds[1]);
    if (a && b) {
      const isSolid = x => x.rep && (x.rep.cat === 'solid_planar' || x.rep.cat === 'solid_curved');
      const warn = (!isSolid(a) || !isSolid(b))
        ? `<div style="font-size:10.5px;color:#fca5a5;background:rgba(248,113,113,0.12);border:1px solid rgba(248,113,113,0.35);border-radius:6px;padding:6px 8px;">Booleans require two closed Solids (<b>SOLID · BREP</b> or <b>SOLID · CURVED</b>).</div>`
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
        <button class="btn" onclick="APP.selectedIds=[];renderOutliner();renderInspector();renderContextBar();">Clear Selection</button>
      `;
      return;
    }
  }

  // 3. Picked CV / Vertex Inspector (`1` Mode)
  if (APP.pickedCv) {
    const body = APP.bodies.find(b => b.id === APP.pickedCv.bodyId);
    if (body) {
      const p = APP.pickedCv.pt;
      el.innerHTML = `
        <div class="sec-hd"><span>Vertex / CV #${APP.pickedCv.cvIndex}</span><span style="color:var(--violet)">Mode 1</span></div>
        <div class="metric"><div class="metric-k">Parent Body</div><div class="metric-v" style="display:flex;justify-content:space-between;align-items:center;gap:6px;"><span>${body.name}</span>${repPillHtml(body.rep, body.badge)}</div></div>
        <div class="prop-grid-3">
          <div class="metric"><div class="metric-k">X</div><div class="metric-v">${p[0].toFixed(4)}</div></div>
          <div class="metric"><div class="metric-k">Y</div><div class="metric-v">${p[1].toFixed(4)}</div></div>
          <div class="metric"><div class="metric-k">Z</div><div class="metric-v">${p[2].toFixed(4)}</div></div>
        </div>
        <button class="btn" onclick="convertSelection('body')">Select Parent Body (Ctrl+4)</button>
      `;
      return;
    }
  }

  // 4. Picked B-Rep Edge(s) Direct-Modeling Panel (`B` Interactive Drag + Sliders)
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
        <button class="btn btn-gold" onclick="startModalBevel()">✦ Interactive Drag Fillet / Chamfer (B)</button>
        <label style="display:flex;gap:6px;align-items:center;font-size:11px;cursor:pointer;color:var(--text);">
          <input type="checkbox" ${APP.tangentProp?'checked':''} onchange="APP.tangentProp=this.checked;renderInspector();" />
          Tangent Propagation (auto-chain across fillets)
        </label>
        <div class="sec-hd" style="margin-top:2px;">Quick Chamfer</div>
        <div class="field">
          <label>Chamfer Setback: <b id="chVal">0.25</b></label>
          <input type="range" id="chDist" min="0.05" max="1.20" step="0.05" value="0.25" oninput="document.getElementById('chVal').textContent=parseFloat(this.value).toFixed(2)" />
        </div>
        <button class="btn" onclick="doChamferEdges(${body.id})">Apply Edge Chamfer</button>
        <div class="sec-hd" style="margin-top:2px;">Quick Rolling-Ball Fillet</div>
        <div class="field">
          <label>Fillet Radius R: <b id="flVal">0.20</b></label>
          <input type="range" id="flRad" min="0.03" max="1.20" step="0.02" value="0.20" oninput="document.getElementById('flVal').textContent=parseFloat(this.value).toFixed(2)" />
        </div>
        <div class="field">
          <label>Arc Segments: <b id="flSegVal">10</b></label>
          <input type="range" id="flSeg" min="6" max="16" step="2" value="10" oninput="document.getElementById('flSegVal').textContent=this.value" />
        </div>
        <button class="btn btn-primary" onclick="doFilletEdges(${body.id})">Apply Rolling-Ball Fillet</button>
        <div class="prop-grid-3">
          <button class="btn" onclick="expandPickedTangentChains(${body.id})">Tangent</button>
          <button class="btn" onclick="selectAllConvexEdges(${body.id})">All Convex</button>
          <button class="btn" onclick="APP.pickedEdges=null;renderInspector();renderContextBar();">Clear</button>
        </div>
      `;
      return;
    }
  }

  // 5. Picked B-Rep Face Direct-Modeling Panel (`E` Push/Pull, `O` Shell, `K` Sketch, `Ctrl+2` Edges)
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
        <div class="prop-grid">
          <button class="btn btn-gold" onclick="openSketchOnFace(${body.id},${fm.i})">✎ Sketch (K)</button>
          <button class="btn" onclick="convertSelection('edge')">Boundary Edges (^2)</button>
        </div>
        <div class="sec-hd" style="margin-top:2px;">Push / Pull Face (E)</div>
        <div class="field">
          <label>Offset (+Pull / −Push): <b id="ppVal">+0.60</b></label>
          <input type="range" id="ppDist" min="-2.0" max="2.5" step="0.1" value="0.6" oninput="const v=parseFloat(this.value);document.getElementById('ppVal').textContent=(v>=0?'+':'')+v.toFixed(2)" />
        </div>
        <button class="btn btn-primary" onclick="doPushPull(${body.id},${fm.i})">Apply Push / Pull</button>
        <div class="sec-hd" style="margin-top:2px;">Shell / Hollow Solid (O)</div>
        <div class="field">
          <label>Wall Thickness: <b id="shVal">0.30</b></label>
          <input type="range" id="shThick" min="0.10" max="1.00" step="0.02" value="0.30" oninput="document.getElementById('shVal').textContent=parseFloat(this.value).toFixed(2)" />
        </div>
        <button class="btn btn-orange" onclick="doShell(${body.id},${fm.i})">Shell Hollow (TNP)</button>
      `;
      return;
    }
  }

  // 6. Single Selected Body Inspector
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
            <button class="btn btn-gold" onclick="setSelectMode('edge')">╱ Edge Mode (2)</button>
            <button class="btn btn-orange" onclick="setSelectMode('face')">◈ Face Mode (3)</button>
          </div>`;
      } else if (b.badge === 'SDF') {
        extraHtml = `<button class="btn" onclick="toggleWire()">${APP.showWire ? 'Hide' : 'Show'} Polygon Wireframe (W)</button>`;
      }

      el.innerHTML = `
        <div class="sec-hd"><span>${b.name}</span><span style="color:var(--muted)">#${b.id}${b.group?' · '+b.group:''}</span></div>
        ${repCardHtml}
        <div class="prop-grid">
          ${b.metrics.map(([k,v]) => `<div class="metric"><div class="metric-k">${k}</div><div class="metric-v">${v}</div></div>`).join('')}
        </div>
        <div class="metric"><div class="metric-k">Bounding Box (W × D × H)</div><div class="metric-v">${sz.map(v=>v.toFixed(2)).join(' × ')}</div></div>
        ${extraHtml}
        <div class="sec-hd">Modal Transform (Live 60 FPS Preview)</div>
        <div class="prop-grid-3">
          <button class="btn btn-primary" onclick="startModalTransform('move')">Move (G)</button>
          <button class="btn" onclick="startModalTransform('rotate')">Rotate (R)</button>
          <button class="btn" onclick="startModalTransform('scale')">Scale (S)</button>
        </div>
        <div class="prop-grid">
          <button class="btn" onclick="runCmd({op:'duplicate',ids:[${b.id}]})">Duplicate (⇧D)</button>
          <button class="btn btn-danger" onclick="runCmd({op:'delete',ids:[${b.id}]})">Delete (X)</button>
        </div>
      `;
      return;
    }
  }

  // 7. Multi-Body Selection (> 2 bodies)
  if (APP.selectedIds.length > 2) {
    el.innerHTML = `
      <div class="sec-hd"><span>Multi-Body Selection</span><span style="color:var(--accent)">${APP.selectedIds.length} bodies</span></div>
      <div class="prop-grid-3">
        <button class="btn btn-primary" onclick="startModalTransform('move')">Move (G)</button>
        <button class="btn" onclick="startModalTransform('rotate')">Rotate (R)</button>
        <button class="btn" onclick="startModalTransform('scale')">Scale (S)</button>
      </div>
      <div class="prop-grid">
        <button class="btn" onclick="doGroupSelected()">Group (^G)</button>
        <button class="btn" onclick="doUngroupSelected()">Ungroup (Alt+G)</button>
      </div>
      <button class="btn btn-danger" onclick="runCmd({op:'delete',ids:APP.selectedIds})">Delete All Selected</button>
    `;
    return;
  }

  // 8. Default Quick-Help & Geometry Representation Guide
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
      <button class="btn ${APP.showWire?'btn-orange':''}" onclick="toggleWire()">${APP.showWire?'Hide Wire':'Wireframe (W)'}</button>
    </div>
    <div class="sec-hd" style="margin-top:2px;">Direct-Modeling Shortcuts</div>
    <div style="color:var(--muted);line-height:1.55;font-size:10.8px;">
      &bull; <b>1–5:</b> CV / Edge / Face / Body / All · <b>Ctrl+1..4:</b> Convert<br/>
      &bull; <b>G / R / S:</b> Modal Move / Rotate / Scale (<b>X/Y/Z</b> lock, <b>Tab</b> value, <b>RMB</b> confirm)<br/>
      &bull; <b>B:</b> Interactive Drag Fillet (+) / Chamfer (−) with Tangent Propagation<br/>
      &bull; <b>F:</b> Command Palette &nbsp;|&nbsp; <b>Shift+Q:</b> Radial Pie Menu &nbsp;|&nbsp; <b>Num 5:</b> Ortho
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
    if (d) { APP.selectedIds = [target_id]; renderOutliner(); renderInspector(); renderContextBar(); }
  });
}
function doPushPull(id, face_index) {
  const distance = parseFloat(document.getElementById('ppDist').value);
  runCmd({ op: 'push_pull', id, face_index, distance }).then(d => { if (d) { APP.pickedFace = null; renderInspector(); renderContextBar(); } });
}
function doShell(id, face_index) {
  const thickness = parseFloat(document.getElementById('shThick').value);
  runCmd({ op: 'shell', id, face_index, thickness }).then(d => { if (d) { APP.pickedFace = null; renderInspector(); renderContextBar(); } });
}
function doChamferEdges(id) {
  if (!APP.pickedEdges || APP.pickedEdges.bodyId !== id) return;
  const distance = parseFloat(document.getElementById('chDist')?.value || '0.25');
  runCmd({ op: 'chamfer_edges', id, edges: APP.pickedEdges.edgeIndices, distance }).then(d => {
    if (d) { APP.pickedEdges = null; renderInspector(); renderContextBar(); }
  });
}
function doFilletEdges(id) {
  if (!APP.pickedEdges || APP.pickedEdges.bodyId !== id) return;
  const radius = parseFloat(document.getElementById('flRad')?.value || '0.20');
  const segments = parseInt(document.getElementById('flSeg')?.value || '10', 10);
  runCmd({ op: 'fillet_edges', id, edges: APP.pickedEdges.edgeIndices, radius, segments }).then(d => {
    if (d) { APP.pickedEdges = null; renderInspector(); renderContextBar(); }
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
  renderInspector(); renderContextBar();
}
function selectAllConvexEdges(id) {
  const body = APP.bodies.find(b => b.id === id);
  if (!body || !body.pick_edges) return;
  APP.pickedEdges = { bodyId: id, edgeIndices: body.pick_edges.filter(e => e.cvx).map(e => e.i) };
  renderInspector(); renderContextBar();
}
function doExport(fmt) {
  const q = APP.selectedIds.length === 1 ? ('?id=' + APP.selectedIds[0]) : '';
  window.location.href = `/api/export/${fmt}${q}`;
}

// ===================== Fuzzy Command Search Palette (F) =====================
const COMMAND_REGISTRY = [
  { cat: 'Transform', name: 'Move (Modal)', kbd: 'G', run: () => startModalTransform('move') },
  { cat: 'Transform', name: 'Rotate (Modal)', kbd: 'R', run: () => startModalTransform('rotate') },
  { cat: 'Transform', name: 'Scale (Modal)', kbd: 'S', run: () => startModalTransform('scale') },
  { cat: 'Transform', name: 'Duplicate Selected', kbd: '⇧D', run: () => APP.selectedIds.length && runCmd({ op: 'duplicate', ids: APP.selectedIds }) },
  { cat: 'Modeling', name: 'Fillet / Bevel Edges (Interactive Drag)', kbd: 'B', run: () => startModalBevel() },
  { cat: 'Modeling', name: 'Push / Pull Face', kbd: 'E', run: () => startModalPushPull() },
  { cat: 'Modeling', name: 'Shell / Hollow Solid', kbd: 'O', run: () => startModalShell() },
  { cat: 'Modeling', name: 'Boolean Difference (A \\ B)', kbd: 'Q', run: () => doBoolean('difference') },
  { cat: 'Modeling', name: 'Boolean Union (A ∪ B)', kbd: '', run: () => doBoolean('union') },
  { cat: 'Modeling', name: 'Boolean Intersection (A ∩ B)', kbd: '', run: () => doBoolean('intersection') },
  { cat: 'Sketch', name: 'Open 2D Sketcher / Sketch on Face', kbd: 'K', run: () => APP.pickedFace ? openSketchOnFace(APP.pickedFace.bodyId, APP.pickedFace.faceIndex) : openWorldSketchModal() },
  { cat: 'Create', name: 'Create B-Rep Box (Solid)', kbd: '', run: () => { APP.createTool='box'; renderInspector(); } },
  { cat: 'Create', name: 'Create Analytic Cylinder (Curved Solid)', kbd: '', run: () => { APP.createTool='cylinder'; renderInspector(); } },
  { cat: 'Create', name: 'Create Analytic Sphere (Curved Solid)', kbd: '', run: () => { APP.createTool='sphere'; renderInspector(); } },
  { cat: 'Create', name: 'Create Rational NURBS Revolve', kbd: '', run: () => { APP.createTool='revolve'; renderInspector(); } },
  { cat: 'Create', name: 'Create Rolling-Ball NURBS Fillet Boss', kbd: '', run: () => { APP.createTool='fillet'; renderInspector(); } },
  { cat: 'Create', name: 'Create Class-A G3 Fender Pair', kbd: '', run: () => { APP.createTool='class_a'; renderInspector(); } },
  { cat: 'Create', name: 'Create Catmull-Clark SubD Body', kbd: '', run: () => { APP.createTool='subd'; renderInspector(); } },
  { cat: 'Create', name: 'Create Hybrid SDF Polygon Mesh', kbd: '', run: () => { APP.createTool='sdf'; renderInspector(); } },
  { cat: 'Select', name: 'Mode: Vertex / Control Point (CV)', kbd: '1', run: () => setSelectMode('cv') },
  { cat: 'Select', name: 'Mode: Sharp Edges', kbd: '2', run: () => setSelectMode('edge') },
  { cat: 'Select', name: 'Mode: Planar Faces', kbd: '3', run: () => setSelectMode('face') },
  { cat: 'Select', name: 'Mode: Solid / Body', kbd: '4', run: () => setSelectMode('body') },
  { cat: 'Select', name: 'Mode: Smart All', kbd: '5', run: () => setSelectMode('all') },
  { cat: 'Select', name: 'Convert Selection → Boundary Edges', kbd: '^2', run: () => convertSelection('edge') },
  { cat: 'Outliner', name: 'Group Selected Bodies', kbd: '^G', run: () => doGroupSelected() },
  { cat: 'Outliner', name: 'Ungroup Selected Bodies', kbd: 'Alt+G', run: () => doUngroupSelected() },
  { cat: 'Outliner', name: 'Hide Selected Bodies', kbd: 'H', run: () => doHideSelected() },
  { cat: 'Outliner', name: 'Unhide All Bodies', kbd: 'Alt+H', run: () => runCmd({ op: 'show_all' }) },
  { cat: 'Outliner', name: 'Isolate Selected Bodies', kbd: '.', run: () => doIsolateSelected() },
  { cat: 'View', name: 'Toggle Perspective / Orthographic', kbd: 'Num5', run: () => toggleOrtho() },
  { cat: 'View', name: 'Toggle Section Analysis Cutaway Plane', kbd: '', run: () => toggleSectionPop(true) },
  { cat: 'View', name: 'Toggle Rep Type Geometry Colors', kbd: 'T', run: () => setShaderMode(APP.shaderMode === 6 ? 0 : 6) },
  { cat: 'View', name: 'Toggle Triangle Wireframe Overlay', kbd: 'W', run: () => toggleWire() },
  { cat: 'View', name: 'Shader: Glossy Ceramic MatCap', kbd: '', run: () => setShaderMode(7) },
  { cat: 'View', name: 'Shader: Brushed Chrome MatCap', kbd: '', run: () => setShaderMode(8) },
  { cat: 'View', name: 'Shader: Zebra Reflection Stripes', kbd: '', run: () => setShaderMode(1) },
  { cat: 'View', name: 'Frame Scene & Locate in Outliner', kbd: '/', run: () => { frameScene(); scrollOutlinerToSelection(); } },
  { cat: 'File', name: 'Import ISO STEP AP242 (.step)', kbd: '', run: () => document.getElementById('stepFileInput').click() },
  { cat: 'File', name: 'Export ISO STEP AP242 (.step)', kbd: '', run: () => doExport('step') },
  { cat: 'File', name: 'Export glTF 2.0 (.glb)', kbd: '', run: () => doExport('glb') },
  { cat: 'File', name: 'Export Binary STL (.stl)', kbd: '', run: () => doExport('stl') },
  { cat: 'Edit', name: 'Undo', kbd: '^Z', run: () => runCmd({ op: 'undo' }) },
  { cat: 'Edit', name: 'Redo', kbd: '^Y', run: () => runCmd({ op: 'redo' }) },
  { cat: 'Edit', name: 'Delete Selected', kbd: 'X', run: () => APP.selectedIds.length && runCmd({ op: 'delete', ids: APP.selectedIds }) },
];
let palMatches = [], palSelIdx = 0;

function openCommandPalette() {
  closePieMenu();
  const el = document.getElementById('cmdPalette');
  const inp = document.getElementById('palInput');
  el.classList.add('open');
  inp.value = '';
  palSelIdx = 0;
  renderPaletteList('');
  setTimeout(() => inp.focus(), 10);
}
function closeCommandPalette() { document.getElementById('cmdPalette').classList.remove('open'); }
function renderPaletteList(query) {
  const q = query.trim().toLowerCase();
  palMatches = COMMAND_REGISTRY.filter(c => !q || (c.name + ' ' + c.cat + ' ' + c.kbd).toLowerCase().includes(q));
  palSelIdx = Math.min(palSelIdx, Math.max(0, palMatches.length - 1));
  document.getElementById('palList').innerHTML = palMatches.map((c, i) => `
    <div class="pal-item ${i===palSelIdx?'sel':''}" onclick="execPaletteIdx(${i})">
      <div><span class="pal-cat">${c.cat}</span><b>${c.name}</b></div>
      ${c.kbd ? `<span class="pal-kbd">${c.kbd}</span>` : ''}
    </div>`).join('') || `<div style="padding:10px;color:var(--muted);text-align:center;">No matching commands</div>`;
}
function execPaletteIdx(i) {
  const c = palMatches[i];
  closeCommandPalette();
  if (c) c.run();
}
document.getElementById('palInput').oninput = e => { palSelIdx = 0; renderPaletteList(e.target.value); };
document.getElementById('palInput').onkeydown = e => {
  if (e.key === 'Escape') { closeCommandPalette(); }
  else if (e.key === 'ArrowDown') { e.preventDefault(); palSelIdx = (palSelIdx + 1) % Math.max(1, palMatches.length); renderPaletteList(e.target.value); }
  else if (e.key === 'ArrowUp') { e.preventDefault(); palSelIdx = (palSelIdx - 1 + Math.max(1, palMatches.length)) % Math.max(1, palMatches.length); renderPaletteList(e.target.value); }
  else if (e.key === 'Enter') { e.preventDefault(); execPaletteIdx(palSelIdx); }
};

// ===================== Context-Aware Radial Pie Menu (Shift+Q) =====================
let pieActions = [];
function openPieMenu(cx, cy) {
  closeCommandPalette();
  if (APP.pickedEdges && APP.pickedEdges.edgeIndices.length) {
    pieActions = [
      { label: 'Fillet / Bevel', kbd: 'B', run: () => startModalBevel() },
      { label: 'Tangent Chain', kbd: '', run: () => expandPickedTangentChains(APP.pickedEdges.bodyId) },
      { label: 'All Convex', kbd: '', run: () => selectAllConvexEdges(APP.pickedEdges.bodyId) },
      { label: 'Parent Body', kbd: '^4', run: () => convertSelection('body') },
      { label: 'Face Mode', kbd: '3', run: () => setSelectMode('face') },
      { label: 'Rep Colors', kbd: 'T', run: () => setShaderMode(APP.shaderMode===6?0:6) },
      { label: 'Wireframe', kbd: 'W', run: () => toggleWire() },
      { label: 'Search', kbd: 'F', run: () => openCommandPalette() },
    ];
  } else if (APP.pickedFace) {
    const { bodyId, faceIndex } = APP.pickedFace;
    pieActions = [
      { label: 'Push / Pull', kbd: 'E', run: () => startModalPushPull() },
      { label: 'Shell Hollow', kbd: 'O', run: () => startModalShell() },
      { label: 'Sketch Face', kbd: 'K', run: () => openSketchOnFace(bodyId, faceIndex) },
      { label: 'Edges', kbd: '^2', run: () => convertSelection('edge') },
      { label: 'Parent Body', kbd: '^4', run: () => convertSelection('body') },
      { label: 'Section Cut', kbd: '', run: () => toggleSectionPop(true) },
      { label: 'Rep Colors', kbd: 'T', run: () => setShaderMode(APP.shaderMode===6?0:6) },
      { label: 'Search', kbd: 'F', run: () => openCommandPalette() },
    ];
  } else if (APP.selectedIds.length >= 1) {
    pieActions = [
      { label: 'Move', kbd: 'G', run: () => startModalTransform('move') },
      { label: 'Rotate', kbd: 'R', run: () => startModalTransform('rotate') },
      { label: 'Scale', kbd: 'S', run: () => startModalTransform('scale') },
      { label: 'Duplicate', kbd: '⇧D', run: () => runCmd({ op: 'duplicate', ids: APP.selectedIds }) },
      { label: 'Boolean Cut', kbd: 'Q', run: () => doBoolean('difference') },
      { label: 'Group', kbd: '^G', run: () => doGroupSelected() },
      { label: 'Isolate', kbd: '.', run: () => doIsolateSelected() },
      { label: 'Delete', kbd: 'X', run: () => runCmd({ op: 'delete', ids: APP.selectedIds }) },
    ];
  } else {
    pieActions = [
      { label: '2D Sketch', kbd: 'K', run: () => openWorldSketchModal() },
      { label: 'Box Solid', kbd: '', run: () => { APP.createTool='box'; renderInspector(); } },
      { label: 'Cylinder', kbd: '', run: () => { APP.createTool='cylinder'; renderInspector(); } },
      { label: 'Sphere', kbd: '', run: () => { APP.createTool='sphere'; renderInspector(); } },
      { label: 'NURBS Rev', kbd: '', run: () => { APP.createTool='revolve'; renderInspector(); } },
      { label: 'Section Cut', kbd: '', run: () => toggleSectionPop(true) },
      { label: 'Rep Colors', kbd: 'T', run: () => setShaderMode(APP.shaderMode===6?0:6) },
      { label: 'Search', kbd: 'F', run: () => openCommandPalette() },
    ];
  }
  const svg = document.getElementById('pieMenu');
  const px = Math.max(145, Math.min(window.innerWidth - 145, cx));
  const py = Math.max(145, Math.min(window.innerHeight - 145, cy));
  svg.style.left = px + 'px';
  svg.style.top = py + 'px';

  const rIn = 34, rOut = 122, n = pieActions.length;
  let paths = '';
  for (let i = 0; i < n; i++) {
    const a0 = -Math.PI/2 + (i - 0.5) * (Math.PI*2/n);
    const a1 = -Math.PI/2 + (i + 0.5) * (Math.PI*2/n);
    const am = (a0 + a1) * 0.5;
    const x0 = Math.cos(a0)*rIn, y0 = Math.sin(a0)*rIn;
    const x1 = Math.cos(a0)*rOut, y1 = Math.sin(a0)*rOut;
    const x2 = Math.cos(a1)*rOut, y2 = Math.sin(a1)*rOut;
    const x3 = Math.cos(a1)*rIn, y3 = Math.sin(a1)*rIn;
    const d = `M ${x0.toFixed(1)} ${y0.toFixed(1)} L ${x1.toFixed(1)} ${y1.toFixed(1)} A ${rOut} ${rOut} 0 0 1 ${x2.toFixed(1)} ${y2.toFixed(1)} L ${x3.toFixed(1)} ${y3.toFixed(1)} A ${rIn} ${rIn} 0 0 0 ${x0.toFixed(1)} ${y0.toFixed(1)} Z`;
    const lr = (rIn + rOut) * 0.54;
    const lx = Math.cos(am)*lr, ly = Math.sin(am)*lr;
    paths += `<path class="pie-wedge" d="${d}" onclick="execPie(${i})"></path>`;
    paths += `<text class="pie-label" x="${lx.toFixed(1)}" y="${(ly - (pieActions[i].kbd?5:0)).toFixed(1)}">${pieActions[i].label}</text>`;
    if (pieActions[i].kbd) paths += `<text class="pie-kbd" x="${lx.toFixed(1)}" y="${(ly+8).toFixed(1)}">${pieActions[i].kbd}</text>`;
  }
  paths += `<circle class="pie-center" cx="0" cy="0" r="${rIn - 3}" onclick="closePieMenu()"></circle>`;
  paths += `<text class="pie-label" x="0" y="1" style="font-size:9px;fill:#8a95ab;">ESC</text>`;
  svg.innerHTML = paths;
  document.getElementById('pieOverlay').classList.add('open');
}
function closePieMenu() { document.getElementById('pieOverlay').classList.remove('open'); }
function execPie(i) { const act = pieActions[i]; closePieMenu(); if (act) act.run(); }

// ===================== Section Analysis Controls =====================
function toggleSectionPop(force) {
  const el = document.getElementById('sectionPop');
  const open = force !== undefined ? force : !el.classList.contains('open');
  el.classList.toggle('open', open);
  updateSectionUi();
}
function setSectionAxis(axis) {
  APP.section.axis = axis;
  syncSectionBounds();
  updateSectionUi();
}
function syncSectionBounds() {
  let mn=[-4,-4,-2], mx=[4,4,4], any=false;
  for (const b of APP.bodies) {
    if (!b.visible || !b.verts) continue;
    if (!any) { mn = b.aabb.slice(0,3); mx = b.aabb.slice(3,6); any = true; }
    else for (let k=0;k<3;k++) { mn[k]=Math.min(mn[k],b.aabb[k]); mx[k]=Math.max(mx[k],b.aabb[k+3]); }
  }
  const ax = Math.max(0, APP.section.axis - 1);
  const sl = document.getElementById('secSlider');
  if (sl) {
    sl.min = (mn[ax] - 0.5).toFixed(2);
    sl.max = (mx[ax] + 0.5).toFixed(2);
    if (APP.section.pos < parseFloat(sl.min) || APP.section.pos > parseFloat(sl.max)) {
      APP.section.pos = (mn[ax] + mx[ax]) * 0.5;
    }
    sl.value = APP.section.pos.toFixed(2);
    document.getElementById('secPosVal').textContent = APP.section.pos.toFixed(2);
  }
}
function updateSectionUi() {
  const ax = APP.section.axis;
  document.getElementById('btnSecPop').classList.toggle('sec-on', ax !== 0);
  ['secOff','secX','secY','secZ'].forEach((id, i) => {
    document.getElementById(id).className = 'btn' + (ax === i ? (i===0?' btn-primary':' btn-orange') : '');
  });
}

// ===================== Interactive 2D Sketch Modal (World XY & Sketch-on-Face) =====================
let sketchPts = [[-2,-1.5],[2.5,-1.5],[2.5,0.5],[0.5,0.5],[0.5,2.0],[-2,2.0]];
let sketchTargetFace = null;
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
  document.getElementById('skSubmitBtn').textContent = 'Extrude Profile to 3D Solid (E)';
  document.getElementById('skPresets').innerHTML = `
    <button class="btn" onclick="setSketchPreset('l_shape')">L-Bracket</button>
    <button class="btn" onclick="setSketchPreset('hex')">Hexagon</button>
    <button class="btn" onclick="setSketchPreset('star')">Star Gear</button>
    <button class="btn btn-gold" onclick="extrudeGcsBracket()">GCS Bracket</button>
  `;
  document.getElementById('sketchModal').classList.add('open');
  setSketchTab('free');
  drawSketchCanvas();
}

function openSketchOnFace(bodyId, faceIndex) {
  const body = APP.bodies.find(b => b.id === bodyId);
  const fm = body && body.faces ? body.faces.find(f => f.i === faceIndex) : null;
  if (!body || !fm) return;
  sketchTargetFace = { bodyId, faceIndex, bodyName: body.name, refPoly: fm.poly || [] };
  let maxExt = 1.6;
  for (const [x,y] of sketchTargetFace.refPoly) maxExt = Math.max(maxExt, Math.abs(x), Math.abs(y));
  sketchScale = Math.max(36, Math.min(130, 165 / Math.max(maxExt, 0.4)));
  const r = +(maxExt * 0.48).toFixed(2);
  sketchPts = [[-r,-r*0.75],[r,-r*0.75],[r,r*0.75],[-r,r*0.75]];
  faceSketchOp = 'cut';
  document.getElementById('skHeader').textContent = `Sketch on Face #${faceIndex} of ${body.name} (Yellow Dashed = Face Boundary)`;
  document.getElementById('skFaceModeWrap').style.display = 'block';
  setFaceSketchOp('cut');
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
  } else if (kind === 'slot') sketchPts = [[-r*1.1,-r*0.35],[r*1.1,-r*0.35],[r*1.1,r*0.35],[-r*1.1,r*0.35]];
  else sketchPts = [[-r,-r],[r,-r],[r,0],[0,0],[0,r],[-r,r]];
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
  const maxG = Math.ceil(Math.max(W, H) / (2 * sc)) + 1;
  const step = sc > 60 ? 0.25 : 0.5;
  skCtx.strokeStyle = 'rgba(255,255,255,0.06)'; skCtx.lineWidth = 1;
  for (let g=-maxG; g<=maxG; g+=step) {
    const [px] = toPx([g,0]); skCtx.beginPath(); skCtx.moveTo(px,0); skCtx.lineTo(px,H); skCtx.stroke();
    const [,py] = toPx([0,g]); skCtx.beginPath(); skCtx.moveTo(0,py); skCtx.lineTo(W,py); skCtx.stroke();
  }
  skCtx.strokeStyle = 'rgba(239,68,68,0.42)'; skCtx.beginPath(); skCtx.moveTo(0,H*0.5); skCtx.lineTo(W,H*0.5); skCtx.stroke();
  skCtx.strokeStyle = 'rgba(34,197,94,0.42)'; skCtx.beginPath(); skCtx.moveTo(W*0.5,0); skCtx.lineTo(W*0.5,H); skCtx.stroke();

  if (sketchTargetFace && sketchTargetFace.refPoly.length >= 3) {
    skCtx.save(); skCtx.setLineDash([6, 4]); skCtx.beginPath();
    sketchTargetFace.refPoly.forEach((p, i) => { const [px, py] = toPx(p); if (i===0) skCtx.moveTo(px, py); else skCtx.lineTo(px, py); });
    skCtx.closePath(); skCtx.fillStyle = 'rgba(251, 191, 36, 0.06)'; skCtx.fill();
    skCtx.strokeStyle = 'rgba(251, 191, 36, 0.72)'; skCtx.lineWidth = 1.6; skCtx.stroke(); skCtx.restore();
  }
  if (sketchPts.length > 0) {
    skCtx.beginPath();
    sketchPts.forEach((p, i) => { const [px, py] = toPx(p); if (i===0) skCtx.moveTo(px, py); else skCtx.lineTo(px, py); });
    if (sketchPts.length >= 3) {
      skCtx.closePath();
      skCtx.fillStyle = (sketchTargetFace && faceSketchOp === 'cut') ? 'rgba(251, 146, 60, 0.18)' : 'rgba(56, 189, 248, 0.16)';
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
  const snap = sketchScale > 60 ? 4 : 2;
  sketchPts.push([Math.round(((px - skCanvas.width*0.5) / sketchScale) * snap) / snap, Math.round(((skCanvas.height*0.5 - py) / sketchScale) * snap) / snap]);
  drawSketchCanvas();
};
function submitSketchModal() {
  if (sketchPts.length < 3) { setToast('Click at least 3 points on the sketch grid', true); return; }
  const flat = []; sketchPts.forEach(([x,y]) => flat.push(x, y));
  const depth = parseFloat(document.getElementById('skDepth').value);
  const draft_deg = parseFloat(document.getElementById('skDraft').value);
  if (sketchTargetFace) {
    const { bodyId, faceIndex } = sketchTargetFace; closeSketch();
    runCmd({ op:'sketch_on_face', id:bodyId, face_index:faceIndex, points:flat, depth, draft_deg, mode:faceSketchOp }).then(() => { APP.pickedFace = null; renderInspector(); renderContextBar(); });
  } else {
    const z = parseFloat(document.getElementById('skZ').value) || 0; closeSketch();
    runCmd({ op:'create_sketch_extrude', preset:'custom', points:flat, depth, draft_deg, z }).then(d => { if (d && d.bodies.length) selectBody(d.bodies[d.bodies.length - 1].id, false); });
  }
}
function extrudeGcsBracket() {
  const depth = parseFloat(document.getElementById('skDepth').value);
  const draft_deg = parseFloat(document.getElementById('skDraft').value);
  const z = parseFloat(document.getElementById('skZ').value) || 0;
  closeSketch();
  runCmd({ op:'create_sketch_extrude', preset:'bracket', w:5.4, h:3.8, chamfer:1.15, depth, draft_deg, z }).then(d => { if (d && d.bodies.length) selectBody(d.bodies[d.bodies.length - 1].id, false); });
}
let gcsState = { w: 4.8, h: 3.4, chamfer: 1.0, angle_deg: 45, stem_w: 1.6, flange_h: 1.0, leg: 1.3 };
let gcsTimer = null;
function setSketchTab(tab) {
  const isGcs = tab === 'gcs';
  document.getElementById('skTabFree').className = 'btn ' + (!isGcs ? 'btn-primary' : '');
  document.getElementById('skTabGcs').className = 'btn ' + (isGcs ? 'btn-gold' : '');
  document.getElementById('skFreePanel').style.display = isGcs ? 'none' : 'flex';
  document.getElementById('skGcsPanel').style.display = isGcs ? 'flex' : 'none';
  if (isGcs) { renderGcsSliders(); solveGcsLive(); }
}
function gcsSlider(id, label, val, min, max, step) {
  return `<div class="field"><label>${label}: <b id="gv_${id}">${Number(val).toFixed(2)}</b></label>`
    + `<input type="range" min="${min}" max="${max}" step="${step}" value="${val}" oninput="gcsState.${id}=parseFloat(this.value);document.getElementById('gv_${id}').textContent=gcsState.${id}.toFixed(2);scheduleGcsSolve();" /></div>`;
}
function renderGcsSliders() {
  const tpl = document.getElementById('gcsTpl').value, wrap = document.getElementById('gcsSliders'), maxDim = sketchTargetFace ? 4.0 : 8.0;
  if (tpl === 't_slot') wrap.innerHTML = gcsSlider('w','Flange Width (Sym)',gcsState.w,1.6,maxDim,0.1)+gcsSlider('h','Total Height',gcsState.h,1.4,maxDim*0.85,0.1)+gcsSlider('stem_w','Stem Width (Sym)',gcsState.stem_w,0.5,maxDim*0.6,0.1)+gcsSlider('flange_h','Flange Thickness',gcsState.flange_h,0.35,maxDim*0.4,0.05);
  else if (tpl === 'l_angle') wrap.innerHTML = gcsSlider('w','Base Width',gcsState.w,1.6,maxDim,0.1)+gcsSlider('h','Side Height',gcsState.h,1.6,maxDim,0.1)+gcsSlider('leg','Equal Leg Thickness',gcsState.leg,0.4,maxDim*0.45,0.05);
  else wrap.innerHTML = gcsSlider('w','Width (GCS Dist)',gcsState.w,1.6,maxDim,0.1)+gcsSlider('h','Height (GCS Dist)',gcsState.h,1.6,maxDim,0.1)+gcsSlider('chamfer','Chamfer Leg',gcsState.chamfer,0.25,maxDim*0.35,0.05)+gcsSlider('angle_deg','Chamfer Angle (°)',gcsState.angle_deg,25,65,1);
}
function scheduleGcsSolve() { if (gcsTimer) clearTimeout(gcsTimer); gcsTimer = setTimeout(solveGcsLive, 24); }
async function solveGcsLive() {
  const tpl = document.getElementById('gcsTpl').value;
  try {
    const r = await fetch('/api/gcs', { method:'POST', headers:{'Content-Type':'application/json'}, body:JSON.stringify(Object.assign({template:tpl}, gcsState)) });
    const d = await r.json();
    if (!d.ok) { document.getElementById('gcsStatus').textContent='Err'; document.getElementById('gcsStatus').style.color='var(--red)'; return; }
    sketchPts = d.points;
    document.getElementById('gcsStatus').textContent = `${d.residual.toExponential(1)} · ${d.iterations} it · ${d.ms.toFixed(2)}ms`;
    document.getElementById('gcsStatus').style.color = 'var(--green)';
    drawSketchCanvas();
  } catch (e) { console.error(e); }
}

// ===================== WebGL2 Renderer (uModel Transform, Section Cut, MatCaps, CVs) =====================
const canvas = document.getElementById('glCanvas');
const gl = canvas.getContext('webgl2', { antialias: true });

const VS_SURF = `#version 300 es
layout(location=0) in vec3 aPos;
layout(location=1) in vec3 aNrm;
layout(location=2) in vec2 aKH;
uniform mat4 uVP;
uniform mat4 uModel;
out vec3 vPos; out vec3 vNrm; out vec2 vKH;
void main() {
  vec4 wp = uModel * vec4(aPos, 1.0);
  vPos = wp.xyz;
  vNrm = normalize(mat3(uModel) * aNrm);
  vKH = aKH;
  gl_Position = uVP * wp;
}`;

const FS_SURF = `#version 300 es
precision highp float;
in vec3 vPos; in vec3 vNrm; in vec2 vKH;
uniform vec3 uCamPos; uniform vec3 uColor; uniform int uMode; uniform int uSelState;
uniform int uClipAxis; uniform float uClipPos; uniform float uClipSign;
out vec4 fragColor;
vec3 turbo(float v) {
  float t = clamp(v * 0.5 + 0.5, 0.0, 1.0);
  vec3 c0=vec3(0.08,0.25,0.85), c1=vec3(0.05,0.78,0.82), c2=vec3(0.18,0.82,0.35), c3=vec3(0.98,0.82,0.14), c4=vec3(0.90,0.16,0.14);
  if (t<0.25) return mix(c0,c1,t*4.0); if (t<0.5) return mix(c1,c2,(t-0.25)*4.0);
  if (t<0.75) return mix(c2,c3,(t-0.5)*4.0); return mix(c3,c4,(t-0.75)*4.0);
}
void main() {
  if (uClipAxis > 0) {
    float coord = (uClipAxis == 1) ? vPos.x : ((uClipAxis == 2) ? vPos.y : vPos.z);
    if ((coord - uClipPos) * uClipSign > 0.0) discard;
  }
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

  // Highlight revealed interior cutaway wall when Section Analysis Plane is active!
  if (uClipAxis > 0 && !gl_FrontFacing) {
    vec3 cutCol = vec3(0.96, 0.52, 0.16) * (0.45 + 0.50 * ndl1);
    fragColor = vec4(cutCol, 1.0);
    return;
  }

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
  } else if (uMode == 7) {
    // Glossy Studio Ceramic MatCap
    float cc1 = pow(max(dot(N, normalize(L1 + V)), 0.0), 140.0) * 0.95;
    float cc2 = pow(max(dot(N, normalize(L2 + V)), 0.0), 65.0) * 0.40;
    vec3 col = mix(base, vec3(0.92, 0.94, 0.98), 0.35) * (0.24 + 0.20 * hemi + 0.62 * ndl1) + vec3(1.0) * (cc1 + cc2) + vec3(0.28, 0.45, 0.68) * fres * 0.65;
    fragColor = vec4(col, 1.0);
  } else if (uMode == 8) {
    // Reflective Brushed Chrome MatCap (studio horizon reflection)
    vec3 R = reflect(-V, N);
    float h = smoothstep(-0.12, 0.14, R.z);
    vec3 ground = mix(vec3(0.10, 0.12, 0.16), vec3(0.32, 0.36, 0.42), clamp(R.z + 1.0, 0.0, 1.0));
    vec3 sky = mix(vec3(0.88, 0.93, 1.0), vec3(0.24, 0.36, 0.56), pow(max(R.z, 0.0), 0.55));
    float strip = smoothstep(0.86, 0.97, dot(R, normalize(vec3(0.4, 0.6, 0.7))));
    vec3 env = mix(ground, sky, h) + vec3(0.9) * strip;
    fragColor = vec4(env * mix(vec3(0.92), base + vec3(0.35), 0.22), 1.0);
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
uniform mat4 uVP;
uniform mat4 uModel;
void main() { gl_Position = uVP * (uModel * vec4(aPos, 1.0)); }`;
const FS_LINE = `#version 300 es
precision highp float; uniform vec4 uColor; out vec4 fragColor;
void main() { fragColor = uColor; }`;

const VS_PT = `#version 300 es
layout(location=0) in vec3 aPos;
uniform mat4 uVP;
uniform mat4 uModel;
uniform float uSize;
void main() { gl_Position = uVP * (uModel * vec4(aPos, 1.0)); gl_PointSize = uSize; }`;
const FS_PT = `#version 300 es
precision highp float; uniform vec4 uColor; out vec4 fragColor;
void main() {
  vec2 c = gl_PointCoord - vec2(0.5);
  float r = length(c);
  if (r > 0.5) discard;
  float rim = smoothstep(0.34, 0.48, r);
  fragColor = vec4(mix(uColor.rgb, vec3(0.05,0.08,0.12), rim * 0.65), uColor.a);
}`;

function compileProg(v, f) {
  const vs = gl.createShader(gl.VERTEX_SHADER); gl.shaderSource(vs, v); gl.compileShader(vs);
  const fs = gl.createShader(gl.FRAGMENT_SHADER); gl.shaderSource(fs, f); gl.compileShader(fs);
  const p = gl.createProgram(); gl.attachShader(p, vs); gl.attachShader(p, fs); gl.linkProgram(p);
  return p;
}
const progSurf  = compileProg(VS_SURF, FS_SURF);
const progLine  = compileProg(VS_LINE, FS_LINE);
const progPoint = compileProg(VS_PT, FS_PT);
const MAT4_ID   = new Float32Array([1,0,0,0, 0,1,0,0, 0,0,1,0, 0,0,0,1]);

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
    if (g.cvVao) gl.deleteVertexArray(g.cvVao);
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
    const cvs   = new Float32Array(decodeB64(b.cvs).buffer);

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

    const makePtsOrLines = (arr) => {
      const v = gl.createVertexArray(); gl.bindVertexArray(v);
      const bf = gl.createBuffer(); bufs.push(bf);
      gl.bindBuffer(gl.ARRAY_BUFFER, bf); gl.bufferData(gl.ARRAY_BUFFER, arr, gl.STATIC_DRAW);
      gl.enableVertexAttribArray(0); gl.vertexAttribPointer(0, 3, gl.FLOAT, false, 0, 0);
      return v;
    };
    const edgeVao = makePtsOrLines(edges);
    const cageVao = makePtsOrLines(cage);
    const cvVao   = makePtsOrLines(cvs);

    const faceMap = new Map();
    if (b.faces) {
      for (const fm of b.faces) {
        const segArr = new Float32Array(decodeB64(fm.segs).buffer);
        faceMap.set(fm.i, { vao: makePtsOrLines(segArr), count: segArr.length / 3 });
      }
    }

    APP.gpuBodies.set(b.id, {
      vao, ibo, triCount: idx.length, wireVao, wireIbo, wireCount: wireIdx.length,
      edgeVao, edgeCount: edges.length/3, cageVao, cageCount: cage.length/3,
      cvVao, cvCount: cvs.length/3, cvs, faceMap, bufs, pos, idx, tface
    });
  }
}

// ===================== 3D Math, Ortho/Persp Projection & Picking =====================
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
function mat4Ortho(halfH, aspect, near, far) {
  const halfW = halfH * aspect, nf = 1/(near-far);
  return new Float32Array([1/halfW,0,0,0, 0,1/halfH,0,0, 0,0,2*nf,0, 0,0,(far+near)*nf,1]);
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
function mat4Translate(dx, dy, dz) {
  return new Float32Array([1,0,0,0, 0,1,0,0, 0,0,1,0, dx,dy,dz,1]);
}
function mat4RotatePivot(pivot, axis, rad) {
  const c = Math.cos(rad), s = Math.sin(rad), t = 1 - c;
  const [x,y,z] = axis;
  const r00=t*x*x+c, r01=t*x*y-s*z, r02=t*x*z+s*y;
  const r10=t*x*y+s*z, r11=t*y*y+c, r12=t*y*z-s*x;
  const r20=t*x*z-s*y, r21=t*y*z+s*x, r22=t*z*z+c;
  const [px,py,pz] = pivot;
  const tx = px - (r00*px + r01*py + r02*pz);
  const ty = py - (r10*px + r11*py + r12*pz);
  const tz = pz - (r20*px + r21*py + r22*pz);
  return new Float32Array([r00,r10,r20,0, r01,r11,r21,0, r02,r12,r22,0, tx,ty,tz,1]);
}
function mat4ScalePivot(pivot, sx, sy, sz) {
  const [px,py,pz] = pivot;
  return new Float32Array([sx,0,0,0, 0,sy,0,0, 0,0,sz,0, px*(1-sx), py*(1-sy), pz*(1-sz), 1]);
}
function bodyModelMatrix(id) {
  if (gizmoDrag && gizmoDrag.kind === 'move' && gizmoDrag.bodyId === id) {
    return mat4Translate(gizmoDrag.axis[0]*gizmoDrag.value, gizmoDrag.axis[1]*gizmoDrag.value, gizmoDrag.axis[2]*gizmoDrag.value);
  }
  const m = APP.modal;
  if (m && m.ids && m.ids.includes(id)) {
    if (m.kind === 'move') return mat4Translate(m.vec[0], m.vec[1], m.vec[2]);
    if (m.kind === 'rotate') {
      const ax = m.axis === 'X' ? [1,0,0] : m.axis === 'Y' ? [0,1,0] : [0,0,1];
      return mat4RotatePivot(m.pivot, ax, m.value * Math.PI / 180);
    }
    if (m.kind === 'scale') {
      const s = Math.max(0.05, Math.min(20, m.value));
      return mat4ScalePivot(m.pivot, (m.axis==='XYZ'||m.axis==='X')?s:1, (m.axis==='XYZ'||m.axis==='Y')?s:1, (m.axis==='XYZ'||m.axis==='Z')?s:1);
    }
  }
  return MAT4_ID;
}

function projectToScreen(pt, mvp, rect) {
  const x = pt[0], y = pt[1], z = pt[2];
  const cx = mvp[0]*x + mvp[4]*y + mvp[8]*z + mvp[12];
  const cy = mvp[1]*x + mvp[5]*y + mvp[9]*z + mvp[13];
  const cz = mvp[2]*x + mvp[6]*y + mvp[10]*z + mvp[14];
  const cw = mvp[3]*x + mvp[7]*y + mvp[11]*z + mvp[15];
  if (cw <= 1e-4) return null;
  return [rect.left + (cx/cw*0.5+0.5)*rect.width, rect.top + (1-(cy/cw*0.5+0.5))*rect.height, cz/cw];
}

function pickCvAtScreen(clientX, clientY) {
  if (!APP.lastMvp) return null;
  const rect = canvas.getBoundingClientRect();
  let best = null;
  for (const b of APP.bodies) {
    if (!b.visible || b.locked) continue;
    const g = APP.gpuBodies.get(b.id);
    if (!g || !g.cvCount) continue;
    for (let i = 0; i < g.cvCount; i++) {
      const pt = [g.cvs[i*3], g.cvs[i*3+1], g.cvs[i*3+2]];
      const sp = projectToScreen(pt, APP.lastMvp, rect);
      if (!sp) continue;
      const d = Math.hypot(clientX - sp[0], clientY - sp[1]);
      if (d <= 14.0) {
        const score = d + sp[2] * 5.0;
        if (!best || score < best.score) best = { score, bodyId: b.id, cvIndex: i, pt };
      }
    }
  }
  return best;
}

function pickEdgeAtScreen(clientX, clientY) {
  if (!APP.lastMvp) return null;
  const rect = canvas.getBoundingClientRect();
  let best = null;
  for (const b of APP.bodies) {
    if (!b.visible || b.locked || !b.pick_edges || !b.pick_edges.length) continue;
    for (const e of b.pick_edges) {
      const pa = projectToScreen(e.a, APP.lastMvp, rect);
      const pb = projectToScreen(e.b, APP.lastMvp, rect);
      if (!pa || !pb) continue;
      const vx = pb[0] - pa[0], vy = pb[1] - pa[1], len2 = vx*vx + vy*vy;
      let t = len2 > 1e-6 ? ((clientX - pa[0])*vx + (clientY - pa[1])*vy) / len2 : 0;
      t = Math.max(0, Math.min(1, t));
      const dist = Math.hypot(clientX - (pa[0] + t*vx), clientY - (pa[1] + t*vy));
      const depth = pa[2] + t*(pb[2] - pa[2]);
      if (dist <= 13.0) {
        const score = dist + depth * 6.0;
        if (!best || score < best.score) best = { score, bodyId: b.id, edgeIndex: e.i };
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
  let rx=fy, ry=-fx, rz=0;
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
  const f = 1/a, s=[orig[0]-v0[0], orig[1]-v0[1], orig[2]-v0[2]];
  const u = f*(s[0]*h[0]+s[1]*h[1]+s[2]*h[2]);
  if (u < 0 || u > 1) return null;
  const q=[s[1]*e1[2]-s[2]*e1[1], s[2]*e1[0]-s[0]*e1[2], s[0]*e1[1]-s[1]*e1[0]];
  const v = f*(dir[0]*q[0]+dir[1]*q[1]+dir[2]*q[2]);
  if (v < 0 || u + v > 1) return null;
  const t = f*(e2[0]*q[0]+e2[1]*q[1]+e2[2]*q[2]);
  return t > -50.0 ? t : null;
}

function pickAtScreen(clientX, clientY) {
  const rect = canvas.getBoundingClientRect();
  const ndcX = ((clientX - rect.left) / rect.width) * 2 - 1;
  const ndcY = 1 - ((clientY - rect.top) / rect.height) * 2;
  const aspect = rect.width / Math.max(rect.height, 1);
  const tanHalf = Math.tan(0.75 * 0.5);
  const { eye, fwd, right, up } = getCameraBasis();

  let orig, dir;
  if (APP.ortho) {
    const halfH = cam.dist * tanHalf;
    orig = [
      eye[0] + ndcX * aspect * halfH * right[0] + ndcY * halfH * up[0],
      eye[1] + ndcX * aspect * halfH * right[1] + ndcY * halfH * up[1],
      eye[2] + ndcX * aspect * halfH * right[2] + ndcY * halfH * up[2],
    ];
    dir = fwd;
  } else {
    orig = eye;
    let dx = fwd[0] + ndcX * aspect * tanHalf * right[0] + ndcY * tanHalf * up[0];
    let dy = fwd[1] + ndcX * aspect * tanHalf * right[1] + ndcY * tanHalf * up[1];
    let dz = fwd[2] + ndcX * aspect * tanHalf * right[2] + ndcY * tanHalf * up[2];
    const dl = Math.hypot(dx,dy,dz)||1; dir = [dx/dl, dy/dl, dz/dl];
  }

  let best = null;
  for (const b of APP.bodies) {
    if (!b.visible || b.locked) continue;
    const g = APP.gpuBodies.get(b.id);
    if (!g) continue;
    const pos = g.pos, idx = g.idx, tf = g.tface;
    for (let t=0; t<idx.length; t+=3) {
      const i0=idx[t]*3, i1=idx[t+1]*3, i2=idx[t+2]*3;
      const hitT = rayTriIntersect(orig, dir, [pos[i0],pos[i0+1],pos[i0+2]], [pos[i1],pos[i1+1],pos[i1+2]], [pos[i2],pos[i2+1],pos[i2+2]]);
      if (hitT !== null && (APP.ortho || hitT > 1e-4) && (!best || hitT < best.t)) {
        best = { t: hitT, bodyId: b.id, faceIndex: tf[t/3] };
      }
    }
  }
  return best;
}

function frameScene() {
  let mn=[1e9,1e9,1e9], mx=[-1e9,-1e9,-1e9], any=false;
  const targets = APP.selectedIds.length ? APP.bodies.filter(b => APP.selectedIds.includes(b.id) && b.visible) : APP.bodies.filter(b => b.visible);
  for (const b of targets) {
    if (!b.verts) continue;
    any = true;
    for (let k=0;k<3;k++) { mn[k]=Math.min(mn[k], b.aabb[k]); mx[k]=Math.max(mx[k], b.aabb[k+3]); }
  }
  if (!any) { cam.target=[0,0,1]; cam.dist=12; return; }
  cam.target = [(mn[0]+mx[0])*0.5, (mn[1]+mx[1])*0.5, (mn[2]+mx[2])*0.5];
  const rad = Math.max(Math.hypot(mx[0]-mn[0], mx[1]-mn[1], mx[2]-mn[2])*0.5, 1.5);
  cam.dist = rad * 2.55;
}
function snapView(v) {
  if (v === 'iso')        { cam.yaw = 0.72; cam.pitch = 0.48; }
  else if (v === 'top')   { cam.yaw = -Math.PI/2; cam.pitch = 1.52; }
  else if (v === 'bot')   { cam.yaw = -Math.PI/2; cam.pitch = -1.52; }
  else if (v === 'front') { cam.yaw = -Math.PI/2; cam.pitch = 0.01; }
  else if (v === 'back')  { cam.yaw = Math.PI/2;  cam.pitch = 0.01; }
  else if (v === 'right') { cam.yaw = 0.0;        cam.pitch = 0.01; }
  else if (v === 'left')  { cam.yaw = Math.PI;    cam.pitch = 0.01; }
}
function toggleOrtho() {
  APP.ortho = !APP.ortho;
  const btn = document.getElementById('btnOrtho');
  btn.textContent = APP.ortho ? 'Ortho (5)' : 'Persp (5)';
  btn.classList.toggle('active', APP.ortho);
  setToast(APP.ortho ? 'Orthographic Camera' : 'Perspective Camera');
}

// ===================== Interactive 3D View Cube (Canvas 2D Overlay) =====================
const cubeCanvas = document.getElementById('cubeCanvas');
const cubeCtx = cubeCanvas.getContext('2d');
let cubeFacesScreen = [];
let cubeDrag = null;
let cubeHover = null;

const CUBE_VERTS = [[-1,-1,-1],[1,-1,-1],[1,1,-1],[-1,1,-1],[-1,-1,1],[1,-1,1],[1,1,1],[-1,1,1]];
const CUBE_FACES = [
  { id:'top',   label:'TOP',   n:[0,0,1],  vi:[4,5,6,7], col:'#2563eb' },
  { id:'bot',   label:'BOT',   n:[0,0,-1], vi:[0,3,2,1], col:'#1e3a8a' },
  { id:'front', label:'FRONT', n:[0,-1,0], vi:[0,1,5,4], col:'#059669' },
  { id:'back',  label:'BACK',  n:[0,1,0],  vi:[2,3,7,6], col:'#065f46' },
  { id:'right', label:'RIGHT', n:[1,0,0],  vi:[1,2,6,5], col:'#dc2626' },
  { id:'left',  label:'LEFT',  n:[-1,0,0], vi:[3,0,4,7], col:'#991b1b' },
];

function drawViewCube() {
  const W = cubeCanvas.width, H = cubeCanvas.height, cx = W*0.5, cy = H*0.5, sc = 38;
  cubeCtx.clearRect(0, 0, W, H);
  const { fwd, right, up } = getCameraBasis();
  const proj = p => [
    cx + (p[0]*right[0] + p[1]*right[1] + p[2]*right[2]) * sc,
    cy - (p[0]*up[0]    + p[1]*up[1]    + p[2]*up[2])    * sc,
    -(p[0]*fwd[0]       + p[1]*fwd[1]   + p[2]*fwd[2])
  ];

  // Draw XYZ axis legs behind/in front of cube
  const axes = [
    { p:[1.65,0,0], c:'#f87171', l:'X' },
    { p:[0,1.65,0], c:'#34d399', l:'Y' },
    { p:[0,0,1.65], c:'#38bdf8', l:'Z' },
  ];
  const o2 = proj([0,0,0]);
  for (const ax of axes) {
    const p2 = proj(ax.p);
    cubeCtx.strokeStyle = ax.c; cubeCtx.lineWidth = 2.2;
    cubeCtx.beginPath(); cubeCtx.moveTo(o2[0], o2[1]); cubeCtx.lineTo(p2[0], p2[1]); cubeCtx.stroke();
    cubeCtx.fillStyle = ax.c; cubeCtx.font = 'bold 13px ui-monospace, sans-serif';
    cubeCtx.textAlign = 'center'; cubeCtx.textBaseline = 'middle';
    cubeCtx.fillText(ax.l, p2[0], p2[1]);
  }

  const pv = CUBE_VERTS.map(proj);
  const visible = [];
  for (const f of CUBE_FACES) {
    const facing = -(f.n[0]*fwd[0] + f.n[1]*fwd[1] + f.n[2]*fwd[2]);
    if (facing <= 0.02) continue;
    const pts = f.vi.map(i => pv[i]);
    const avgZ = pts.reduce((a, p) => a + p[2], 0) / 4;
    visible.push({ f, pts, avgZ, facing });
  }
  visible.sort((a, b) => a.avgZ - b.avgZ);
  cubeFacesScreen = visible;

  for (const { f, pts, facing } of visible) {
    cubeCtx.beginPath();
    pts.forEach((p, i) => i===0 ? cubeCtx.moveTo(p[0], p[1]) : cubeCtx.lineTo(p[0], p[1]));
    cubeCtx.closePath();
    const isHov = cubeHover === f.id;
    cubeCtx.fillStyle = isHov ? '#38bdf8' : `rgba(${34 + Math.round(facing*28)}, ${42 + Math.round(facing*30)}, ${56 + Math.round(facing*38)}, 0.94)`;
    cubeCtx.fill();
    cubeCtx.strokeStyle = isHov ? '#e0f2fe' : 'rgba(255,255,255,0.22)';
    cubeCtx.lineWidth = 1.6; cubeCtx.stroke();
    const mx = pts.reduce((a,p)=>a+p[0],0)/4, my = pts.reduce((a,p)=>a+p[1],0)/4;
    cubeCtx.fillStyle = isHov ? '#041320' : '#e6ecf5';
    cubeCtx.font = 'bold 15px -apple-system, sans-serif';
    cubeCtx.textAlign = 'center'; cubeCtx.textBaseline = 'middle';
    cubeCtx.fillText(f.label, mx, my);
  }
}

function hitTestCube(clientX, clientY) {
  const r = cubeCanvas.getBoundingClientRect();
  const x = (clientX - r.left) * (cubeCanvas.width / r.width);
  const y = (clientY - r.top) * (cubeCanvas.height / r.height);
  for (let i = cubeFacesScreen.length - 1; i >= 0; i--) {
    const { f, pts } = cubeFacesScreen[i];
    let inside = false;
    for (let a=0, b=pts.length-1; a<pts.length; b=a++) {
      const xi=pts[a][0], yi=pts[a][1], xj=pts[b][0], yj=pts[b][1];
      if (((yi > y) !== (yj > y)) && (x < (xj - xi) * (y - yi) / (yj - yi + 1e-9) + xi)) inside = !inside;
    }
    if (inside) return f.id;
  }
  return null;
}
cubeCanvas.onmousedown = e => { e.stopPropagation(); cubeDrag = { x: e.clientX, y: e.clientY, sx: e.clientX, sy: e.clientY, moved: false }; };
cubeCanvas.onmousemove = e => {
  if (cubeDrag) {
    const dx = e.clientX - cubeDrag.x, dy = e.clientY - cubeDrag.y;
    if (Math.hypot(e.clientX - cubeDrag.sx, e.clientY - cubeDrag.sy) > 3) cubeDrag.moved = true;
    cubeDrag.x = e.clientX; cubeDrag.y = e.clientY;
    cam.yaw -= dx * 0.012; cam.pitch = Math.max(-1.53, Math.min(1.53, cam.pitch + dy * 0.012));
  } else {
    cubeHover = hitTestCube(e.clientX, e.clientY);
  }
};
cubeCanvas.onmouseleave = () => { cubeHover = null; };
cubeCanvas.onmouseup = e => {
  if (cubeDrag && !cubeDrag.moved) {
    const id = hitTestCube(e.clientX, e.clientY);
    if (id) snapView(id);
  }
  cubeDrag = null;
};

// ===================== Viewport Input, 3D Gizmos & Modal Mouse Tracking =====================
let drag = null;
let gizmoDrag = null;
let hoveredGizmoAxis = null;

function getActiveGizmoHandles() {
  if (APP.modal) return [];
  const len = Math.max(1.15, cam.dist * 0.14);
  if (APP.pickedFace) {
    const b = APP.bodies.find(x => x.id === APP.pickedFace.bodyId);
    const fm = b && b.faces ? b.faces.find(f => f.i === APP.pickedFace.faceIndex) : null;
    if (b && fm) {
      const n = fm.n, c = fm.c;
      return [{ kind: 'push_pull', bodyId: b.id, faceIndex: fm.i, axisName: 'Normal', origin: c, axis: n, tip: [c[0]+n[0]*len, c[1]+n[1]*len, c[2]+n[2]*len], color: [1.0, 0.58, 0.14, 1.0] }];
    }
  }
  if ((APP.selectMode === 'body' || APP.selectMode === 'all') && APP.selectedIds.length === 1 && !APP.pickedEdges) {
    const b = APP.bodies.find(x => x.id === APP.selectedIds[0]);
    if (b && b.visible && !b.locked) {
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
    const vx = pb[0] - pa[0], vy = pb[1] - pa[1], len2 = vx*vx + vy*vy;
    let t = len2 > 1e-6 ? ((clientX - pa[0])*vx + (clientY - pa[1])*vy) / len2 : 0;
    t = Math.max(0.08, Math.min(1.12, t));
    const dist = Math.hypot(clientX - (pa[0] + t*vx), clientY - (pa[1] + t*vy));
    if (dist <= 16.0 && (!best || dist < best.dist)) best = { dist, handle: h };
  }
  return best ? best.handle : null;
}

function buildArrowSegments(origin, tip, axis) {
  const len = Math.hypot(tip[0]-origin[0], tip[1]-origin[1], tip[2]-origin[2]) || 1;
  const hs = len * 0.20, hr = len * 0.085;
  const bx = tip[0]-axis[0]*hs, by = tip[1]-axis[1]*hs, bz = tip[2]-axis[2]*hs;
  const ref = Math.abs(axis[0]) < 0.85 ? [1,0,0] : [0,1,0];
  let ux = ref[1]*axis[2]-ref[2]*axis[1], uy = ref[2]*axis[0]-ref[0]*axis[2], uz = ref[0]*axis[1]-ref[1]*axis[0];
  const ul = Math.hypot(ux,uy,uz)||1; ux/=ul; uy/=ul; uz/=ul;
  const vx = axis[1]*uz-axis[2]*uy, vy = axis[2]*ux-axis[0]*uz, vz = axis[0]*uy-axis[1]*ux;
  const p = (su, sv) => [bx+(ux*su+vx*sv)*hr, by+(uy*su+vy*sv)*hr, bz+(uz*su+vz*sv)*hr];
  const c0=p(1,0), c1=p(0,1), c2=p(-1,0), c3=p(0,-1);
  return [...origin,...tip, ...tip,...c0,...tip,...c1,...tip,...c2,...tip,...c3, ...c0,...c1,...c1,...c2,...c2,...c3,...c3,...c0];
}

canvas.oncontextmenu = e => e.preventDefault();
canvas.onmousedown = e => {
  // Active Modal Command: Left-click confirms immediately; Right-click tap confirms on mouseup (Right-drag still orbits/pans!)
  if (APP.modal && e.button === 0 && !e.altKey) {
    confirmModal();
    return;
  }
  if (e.button === 0 && !e.altKey) {
    const gh = pickGizmoAtScreen(e.clientX, e.clientY);
    if (gh && APP.lastMvp) {
      const rect = canvas.getBoundingClientRect();
      const p0 = projectToScreen(gh.origin, APP.lastMvp, rect);
      const p1 = projectToScreen([gh.origin[0]+gh.axis[0], gh.origin[1]+gh.axis[1], gh.origin[2]+gh.axis[2]], APP.lastMvp, rect);
      if (p0 && p1) {
        const vx = p1[0] - p0[0], vy = p1[1] - p0[1], l2 = Math.max(vx*vx + vy*vy, 1.0);
        gizmoDrag = { kind: gh.kind, bodyId: gh.bodyId, faceIndex: gh.faceIndex, axis: gh.axis, axisName: gh.axisName, origin: gh.origin, startX: e.clientX, startY: e.clientY, screenAxis: [vx/l2, vy/l2], value: 0.0 };
        canvas.style.cursor = 'grabbing';
        return;
      }
    }
  }
  const isPan = (e.button === 2) || (e.button === 1 && e.shiftKey) || (e.button === 0 && e.altKey);
  drag = { x: e.clientX, y: e.clientY, startX: e.clientX, startY: e.clientY, moved: false, button: e.button, pan: isPan };
};

window.onmousemove = e => {
  APP.lastMouse = { x: e.clientX, y: e.clientY };

  // Live Modal Mouse Driving (when not dragging camera)
  if (APP.modal && !drag) {
    const m = APP.modal;
    const dx = e.clientX - m.startX, dy = e.clientY - m.startY;
    const fine = e.shiftKey;
    if (m.kind === 'move') {
      const scale = cam.dist * 0.0022;
      const { right, up } = getCameraBasis();
      let wx = (dx * right[0] - dy * up[0]) * scale;
      let wy = (dx * right[1] - dy * up[1]) * scale;
      let wz = (dx * right[2] - dy * up[2]) * scale;
      const snap = fine ? 0.02 : 0.1;
      const q = v => Math.round(v / snap) * snap;
      if (m.axis === 'X')      { m.value = q(wx); m.vec = [m.value, 0, 0]; }
      else if (m.axis === 'Y') { m.value = q(wy); m.vec = [0, m.value, 0]; }
      else if (m.axis === 'Z') { m.value = q(wz); m.vec = [0, 0, m.value]; }
      else if (m.axis === 'YZ'){ m.vec = [0, q(wy), q(wz)]; m.value = Math.hypot(m.vec[1], m.vec[2]); }
      else if (m.axis === 'XZ'){ m.vec = [q(wx), 0, q(wz)]; m.value = Math.hypot(m.vec[0], m.vec[2]); }
      else if (m.axis === 'XY'){ m.vec = [q(wx), q(wy), 0]; m.value = Math.hypot(m.vec[0], m.vec[1]); }
      else                     { m.vec = [q(wx), q(wy), q(wz)]; m.value = Math.hypot(m.vec[0], m.vec[1], m.vec[2]); }
    } else if (m.kind === 'rotate') {
      const step = fine ? 1.0 : 5.0;
      m.value = Math.max(-360, Math.min(360, Math.round((dx * 0.65) / step) * step));
    } else if (m.kind === 'scale') {
      const step = fine ? 0.01 : 0.05;
      m.value = Math.max(0.1, Math.min(8.0, Math.round((1.0 + dx * 0.006) / step) * step));
    } else if (m.kind === 'bevel') {
      const step = fine ? 0.01 : 0.02;
      m.value = Math.max(-1.2, Math.min(1.2, Math.round((0.25 + dx * 0.004) / step) * step));
    } else if (m.kind === 'push_pull') {
      const step = fine ? 0.02 : 0.05;
      m.value = Math.max(-3.0, Math.min(3.5, Math.round((0.50 - dy * 0.008 + dx * 0.004) / step) * step));
    } else if (m.kind === 'shell') {
      const step = fine ? 0.01 : 0.02;
      m.value = Math.max(0.06, Math.min(1.2, Math.round((0.30 + dx * 0.003) / step) * step));
    }
    const inp = document.getElementById('modalNum');
    if (inp && document.activeElement !== inp) inp.value = m.value.toFixed(m.kind === 'rotate' ? 1 : 2);
    renderContextBar();
    return;
  }

  if (gizmoDrag) {
    const dx = e.clientX - gizmoDrag.startX, dy = e.clientY - gizmoDrag.startY;
    const raw = dx * gizmoDrag.screenAxis[0] + dy * gizmoDrag.screenAxis[1];
    const snap = e.shiftKey ? 0.02 : 0.1;
    gizmoDrag.value = Math.round(raw / snap) * snap;
    const sign = gizmoDrag.value >= 0 ? '+' : '';
    setToast(gizmoDrag.kind === 'move'
      ? `Drag Move ${gizmoDrag.axisName}: ${sign}${gizmoDrag.value.toFixed(2)} (Shift = fine snap)`
      : `Drag Push/Pull Face #${gizmoDrag.faceIndex}: ${sign}${gizmoDrag.value.toFixed(2)} (release to apply)`);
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
  if (cubeDrag) { cubeDrag = null; return; }
  if (gizmoDrag) {
    const gd = gizmoDrag; gizmoDrag = null; canvas.style.cursor = 'default';
    if (Math.abs(gd.value) >= 0.01) {
      if (gd.kind === 'move') runCmd({ op: 'translate', ids: [gd.bodyId], dx: gd.axis[0]*gd.value, dy: gd.axis[1]*gd.value, dz: gd.axis[2]*gd.value });
      else runCmd({ op: 'push_pull', id: gd.bodyId, face_index: gd.faceIndex, distance: gd.value }).then(() => { APP.pickedFace = null; renderInspector(); renderContextBar(); });
    }
    return;
  }
  // Right-Click Quick Tap Confirms Active Modal Command!
  if (drag && !drag.moved && drag.button === 2 && APP.modal) {
    drag = null;
    confirmModal();
    return;
  }
  if (drag && !drag.moved && e.button === 0 && e.target === canvas) {
    APP.createTool = null;

    // 1. CV / Vertex Mode (`1`)
    if (APP.selectMode === 'cv') {
      const cv = pickCvAtScreen(e.clientX, e.clientY);
      APP.pickedCv = cv ? { bodyId: cv.bodyId, cvIndex: cv.cvIndex, pt: cv.pt } : null;
      if (cv) APP.selectedIds = [cv.bodyId];
      renderOutliner(); renderInspector(); renderContextBar();
      drag = null; return;
    }

    // 2. Edge Mode (`2`) OR Smart All Mode (`5` when near an edge)
    if (APP.selectMode === 'edge' || APP.selectMode === 'all') {
      const ehit = pickEdgeAtScreen(e.clientX, e.clientY);
      if (ehit) {
        const group = edgeSelectionForHit(ehit.bodyId, ehit.edgeIndex);
        if (e.shiftKey && APP.pickedEdges && APP.pickedEdges.bodyId === ehit.bodyId) {
          const list = APP.pickedEdges.edgeIndices;
          if (group.every(g => list.includes(g))) APP.pickedEdges.edgeIndices = list.filter(x => !group.includes(x));
          else for (const g of group) if (!list.includes(g)) list.push(g);
          APP.selectedIds = [ehit.bodyId];
        } else {
          APP.selectedIds = [ehit.bodyId];
          APP.pickedFace = null;
          APP.pickedCv = null;
          APP.pickedEdges = { bodyId: ehit.bodyId, edgeIndices: group };
          if (group.length > 1) setToast(`Tangent Propagation selected ${group.length}-edge smooth chain`);
        }
        renderOutliner(); renderInspector(); renderContextBar();
        drag = null; return;
      } else if (APP.selectMode === 'edge') {
        APP.pickedEdges = null;
        renderOutliner(); renderInspector(); renderContextBar();
        drag = null; return;
      }
    }

    // 3. Face (`3`) / Body (`4`) / Smart All (`5`)
    const hit = pickAtScreen(e.clientX, e.clientY);
    if (!hit) {
      APP.selectedIds = []; APP.pickedFace = null; APP.pickedEdges = null; APP.pickedCv = null;
    } else if ((APP.selectMode === 'face' || (APP.selectMode === 'all' && hit.faceIndex >= 0)) && hit.faceIndex >= 0) {
      APP.selectedIds = [hit.bodyId]; APP.pickedEdges = null; APP.pickedCv = null;
      APP.pickedFace = { bodyId: hit.bodyId, faceIndex: hit.faceIndex };
    } else {
      selectBody(hit.bodyId, e.shiftKey);
      drag = null; return;
    }
    renderOutliner(); renderInspector(); renderContextBar();
  }
  drag = null;
};

canvas.onwheel = e => {
  e.preventDefault();
  cam.dist = Math.max(1.2, Math.min(80, cam.dist * Math.exp(e.deltaY * 0.001)));
};

// ===================== UI Button Wiring & Global Keyboard Shortcuts =====================
document.getElementById('modeCv').onclick   = () => setSelectMode('cv');
document.getElementById('modeEdge').onclick = () => setSelectMode('edge');
document.getElementById('modeFace').onclick = () => setSelectMode('face');
document.getElementById('modeBody').onclick = () => setSelectMode('body');
document.getElementById('modeAll').onclick  = () => setSelectMode('all');
document.getElementById('openSketch').onclick = () => {
  if (APP.pickedFace) openSketchOnFace(APP.pickedFace.bodyId, APP.pickedFace.faceIndex);
  else openWorldSketchModal();
};

function setShaderMode(mode) {
  APP.shaderMode = mode;
  document.querySelectorAll('[data-shader]').forEach(x => x.classList.toggle('active', parseInt(x.dataset.shader, 10) === mode));
  document.getElementById('repLegend').classList.toggle('open', mode === 6);
  if (mode === 6) setToast('Viewport colored by Geometry Representation: Cyan/Emerald = Solid, Violet = NURBS, Amber = SubD, Rose = Polygon');
  renderInspector();
}
function toggleWire() {
  APP.showWire = !APP.showWire;
  document.getElementById('togWire').classList.toggle('active', APP.showWire);
  renderInspector();
}

document.getElementById('presetSel').onchange = e => { cancelModal(true); APP.repFilter = 'all'; runCmd({ op: 'preset', preset: e.target.value }, true); };
document.getElementById('btnUndo').onclick = () => runCmd({ op: 'undo' });
document.getElementById('btnRedo').onclick = () => runCmd({ op: 'redo' });
document.getElementById('togEdges').onclick = e => { APP.showEdges = !APP.showEdges; e.target.classList.toggle('active', APP.showEdges); };
document.getElementById('togWire').onclick  = () => toggleWire();
document.getElementById('togCage').onclick  = e => { APP.showCage  = !APP.showCage;  e.target.classList.toggle('active', APP.showCage); };
document.querySelectorAll('[data-tool]').forEach(btn => { btn.onclick = () => { cancelModal(true); APP.createTool = btn.dataset.tool; renderInspector(); }; });
document.querySelectorAll('[data-shader]').forEach(btn => { btn.onclick = () => setShaderMode(parseInt(btn.dataset.shader, 10)); });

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
  if (document.getElementById('cmdPalette').classList.contains('open')) return;
  if (e.target.tagName === 'INPUT' || e.target.tagName === 'SELECT') return;

  const k = e.key.toLowerCase();

  // Active Modal Command Hotkeys (X/Y/Z axis locks, Shift+X/Y/Z plane locks, Tab numeric, D segments, Enter/Esc)
  if (APP.modal) {
    if (k === 'escape') { e.preventDefault(); cancelModal(); return; }
    if (k === 'enter')  { e.preventDefault(); confirmModal(); return; }
    if (k === 'tab') {
      e.preventDefault();
      const inp = document.getElementById('modalNum');
      if (inp) { inp.focus(); inp.select(); }
      return;
    }
    if (APP.modal.kind === 'move' || APP.modal.kind === 'rotate' || APP.modal.kind === 'scale') {
      if (k === 'x') { e.preventDefault(); setModalAxis(e.shiftKey && APP.modal.kind === 'move' ? 'YZ' : 'X'); return; }
      if (k === 'y') { e.preventDefault(); setModalAxis(e.shiftKey && APP.modal.kind === 'move' ? 'XZ' : 'Y'); return; }
      if (k === 'z') { e.preventDefault(); setModalAxis(e.shiftKey && APP.modal.kind === 'move' ? 'XY' : 'Z'); return; }
    }
    if (APP.modal.kind === 'bevel' && k === 'd') {
      e.preventDefault();
      const segs = [6, 8, 10, 12, 16];
      APP.modal.segments = segs[(segs.indexOf(APP.modal.segments) + 1) % segs.length];
      renderInspector(); renderContextBar();
      return;
    }
    return;
  }

  // Global Shortcuts
  if (e.ctrlKey && k === 'z') { e.preventDefault(); runCmd({ op: 'undo' }); return; }
  if (e.ctrlKey && k === 'y') { e.preventDefault(); runCmd({ op: 'redo' }); return; }
  if (e.ctrlKey && k === 'g') { e.preventDefault(); doGroupSelected(); return; }
  if (e.altKey  && k === 'g') { e.preventDefault(); doUngroupSelected(); return; }
  if (e.altKey  && k === 'h') { e.preventDefault(); runCmd({ op: 'show_all' }); return; }
  if (e.ctrlKey && k === '1') { e.preventDefault(); convertSelection('cv'); return; }
  if (e.ctrlKey && k === '2') { e.preventDefault(); convertSelection('edge'); return; }
  if (e.ctrlKey && k === '3') { e.preventDefault(); convertSelection('face'); return; }
  if (e.ctrlKey && k === '4') { e.preventDefault(); convertSelection('body'); return; }
  if (e.shiftKey && k === 'q') { e.preventDefault(); openPieMenu(APP.lastMouse.x, APP.lastMouse.y); return; }
  if (e.shiftKey && k === 'd' && APP.selectedIds.length) { e.preventDefault(); runCmd({ op: 'duplicate', ids: APP.selectedIds }); return; }

  // Numpad View Snap & Ortho Toggle
  if (e.code === 'Numpad1') { snapView(e.ctrlKey ? 'back' : 'front'); return; }
  if (e.code === 'Numpad3') { snapView(e.ctrlKey ? 'left' : 'right'); return; }
  if (e.code === 'Numpad7') { snapView(e.ctrlKey ? 'bot' : 'top'); return; }
  if (e.code === 'Numpad5') { toggleOrtho(); return; }

  if (k === 'escape') { closePieMenu(); closeSketch(); toggleSectionPop(false); APP.createTool = null; APP.selectedIds = []; APP.pickedFace = null; APP.pickedEdges = null; APP.pickedCv = null; renderOutliner(); renderInspector(); renderContextBar(); }
  else if (k === '1') setSelectMode('cv');
  else if (k === '2') setSelectMode('edge');
  else if (k === '3') setSelectMode('face');
  else if (k === '4') setSelectMode('body');
  else if (k === '5') setSelectMode('all');
  else if (k === 'f') { e.preventDefault(); openCommandPalette(); }
  else if (k === 'g' && APP.selectedIds.length) startModalTransform('move');
  else if (k === 'r') { if (APP.selectedIds.length) startModalTransform('rotate'); else frameScene(); }
  else if (k === 's' && APP.selectedIds.length) startModalTransform('scale');
  else if (k === 'b' && APP.pickedEdges && APP.pickedEdges.edgeIndices.length) startModalBevel();
  else if (k === 'e' && APP.pickedFace) startModalPushPull();
  else if (k === 'o' && APP.pickedFace) startModalShell();
  else if (k === 'k') { if (APP.pickedFace) openSketchOnFace(APP.pickedFace.bodyId, APP.pickedFace.faceIndex); else openWorldSketchModal(); }
  else if (k === 'q' && APP.selectedIds.length === 2) doBoolean('difference');
  else if (k === 'h' && APP.selectedIds.length) doHideSelected();
  else if (k === '.') doIsolateSelected();
  else if (k === '/') { frameScene(); scrollOutlinerToSelection(); }
  else if (k === 't') setShaderMode(APP.shaderMode === 6 ? 0 : 6);
  else if (k === 'w') toggleWire();
  else if ((k === 'x' || k === 'delete') && APP.selectedIds.length) runCmd({ op: 'delete', ids: APP.selectedIds });
};

// ===================== WebGL2 Render Loop =====================
function render() {
  const dpr = window.devicePixelRatio || 1;
  const w = Math.floor(canvas.clientWidth * dpr), h = Math.floor(canvas.clientHeight * dpr);
  if (canvas.width !== w || canvas.height !== h) { canvas.width = w; canvas.height = h; }
  gl.viewport(0, 0, w, h);
  gl.clearColor(0.078, 0.090, 0.120, 1.0);
  gl.clear(gl.COLOR_BUFFER_BIT | gl.DEPTH_BUFFER_BIT);
  gl.enable(gl.DEPTH_TEST);

  const eye = [
    cam.target[0] + cam.dist * Math.cos(cam.pitch) * Math.cos(cam.yaw),
    cam.target[1] + cam.dist * Math.cos(cam.pitch) * Math.sin(cam.yaw),
    cam.target[2] + cam.dist * Math.sin(cam.pitch)
  ];
  const aspect = w / Math.max(h, 1);
  const proj = APP.ortho
    ? mat4Ortho(cam.dist * Math.tan(0.75 * 0.5), aspect, -180.0, 250.0)
    : mat4Persp(0.75, aspect, 0.1, 250.0);
  const vp = mat4Mul(proj, mat4LookAt(eye, cam.target, [0, 0, 1]));
  APP.lastMvp = vp;

  // 1. Ground Grid & XYZ Axes
  gl.useProgram(progLine);
  gl.uniformMatrix4fv(gl.getUniformLocation(progLine, 'uVP'), false, vp);
  gl.uniformMatrix4fv(gl.getUniformLocation(progLine, 'uModel'), false, MAT4_ID);
  const drawL = (g, col) => {
    gl.uniform4fv(gl.getUniformLocation(progLine, 'uColor'), col);
    gl.bindVertexArray(g.vao); gl.drawArrays(gl.LINES, 0, g.count);
  };
  drawL(gridGpu, [1, 1, 1, 0.075]);
  drawL(axisX, [0.85, 0.28, 0.30, 0.60]);
  drawL(axisY, [0.24, 0.78, 0.42, 0.60]);
  drawL(axisZ, [0.24, 0.56, 0.96, 0.72]);

  // 2. Bodies (Surfaces with Live uModel Preview + Section Analysis Clipping Plane!)
  const xray = APP.shaderMode === 5;
  const repMode = APP.shaderMode === 6;
  if (xray) { gl.enable(gl.BLEND); gl.blendFunc(gl.SRC_ALPHA, gl.ONE_MINUS_SRC_ALPHA); gl.depthMask(false); }

  gl.useProgram(progSurf);
  gl.uniformMatrix4fv(gl.getUniformLocation(progSurf, 'uVP'), false, vp);
  gl.uniform3fv(gl.getUniformLocation(progSurf, 'uCamPos'), eye);
  gl.uniform1i(gl.getUniformLocation(progSurf, 'uClipAxis'), APP.section.axis);
  gl.uniform1f(gl.getUniformLocation(progSurf, 'uClipPos'), APP.section.pos);
  gl.uniform1f(gl.getUniformLocation(progSurf, 'uClipSign'), APP.section.sign);

  for (const b of APP.bodies) {
    if (!b.visible) continue;
    const g = APP.gpuBodies.get(b.id);
    if (!g || !g.triCount) continue;
    const sIdx = APP.selectedIds.indexOf(b.id);
    const selState = repMode ? 0 : (sIdx === 0 ? 1 : (sIdx >= 1 ? 2 : 0));
    const surfCol = (repMode && b.rep && b.rep.rgb) ? b.rep.rgb : b.color;

    gl.uniformMatrix4fv(gl.getUniformLocation(progSurf, 'uModel'), false, bodyModelMatrix(b.id));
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

  // 3. Sharp Edges, Triangle Wireframe, CV Cages, Picked Face/Edges & Visual Error Flash
  gl.useProgram(progLine);
  gl.uniformMatrix4fv(gl.getUniformLocation(progLine, 'uVP'), false, vp);
  const now = performance.now();
  if (APP.failFlash && now > APP.failFlash.until) APP.failFlash = null;

  for (const b of APP.bodies) {
    if (!b.visible) continue;
    const g = APP.gpuBodies.get(b.id);
    if (!g) continue;
    const modelM = bodyModelMatrix(b.id);
    gl.uniformMatrix4fv(gl.getUniformLocation(progLine, 'uModel'), false, modelM);
    const sIdx = APP.selectedIds.indexOf(b.id);

    if (APP.showWire && g.wireCount > 0) {
      gl.enable(gl.BLEND); gl.blendFunc(gl.SRC_ALPHA, gl.ONE_MINUS_SRC_ALPHA);
      const wcol = (b.rep && b.rep.cat === 'polygon') ? [1.0, 0.52, 0.58, 0.36] : [1.0, 1.0, 1.0, 0.20];
      gl.uniform4fv(gl.getUniformLocation(progLine, 'uColor'), wcol);
      gl.bindVertexArray(g.wireVao); gl.bindBuffer(gl.ELEMENT_ARRAY_BUFFER, g.wireIbo);
      gl.drawElements(gl.LINES, g.wireCount, gl.UNSIGNED_INT, 0);
      gl.disable(gl.BLEND);
    }
    if (APP.showEdges && g.edgeCount > 0) {
      const col = (APP.selectMode === 'edge' || APP.selectMode === 'all') ? [0.42, 0.72, 0.92, 0.85]
        : sIdx === 0 ? [0.22, 0.78, 0.99, 0.95]
        : sIdx >= 1 ? [0.99, 0.58, 0.22, 0.95]
        : [0.05, 0.07, 0.11, 0.72];
      gl.uniform4fv(gl.getUniformLocation(progLine, 'uColor'), col);
      gl.bindVertexArray(g.edgeVao); gl.drawArrays(gl.LINES, 0, g.edgeCount);
    }
    if (APP.showCage && g.cageCount > 0) {
      gl.uniform4fv(gl.getUniformLocation(progLine, 'uColor'), [0.96, 0.65, 0.14, 0.80]);
      gl.bindVertexArray(g.cageVao); gl.drawArrays(gl.LINES, 0, g.cageCount);
    }
    if (APP.pickedFace && APP.pickedFace.bodyId === b.id) {
      const fg = g.faceMap.get(APP.pickedFace.faceIndex);
      if (fg && fg.count > 0) {
        gl.disable(gl.DEPTH_TEST);
        gl.uniform4fv(gl.getUniformLocation(progLine, 'uColor'), [1.0, 0.56, 0.16, 1.0]);
        gl.bindVertexArray(fg.vao); gl.drawArrays(gl.LINES, 0, fg.count);
        // Live ghost loop for both Gizmo Drag Push/Pull AND Modal Push/Pull (E)!
        const ppVal = (gizmoDrag && gizmoDrag.kind === 'push_pull' && gizmoDrag.bodyId === b.id)
          ? { ax: gizmoDrag.axis, v: gizmoDrag.value }
          : (APP.modal && APP.modal.kind === 'push_pull' && APP.modal.bodyId === b.id)
          ? { ax: APP.modal.normal, v: APP.modal.value } : null;
        if (ppVal) {
          gl.uniformMatrix4fv(gl.getUniformLocation(progLine, 'uModel'), false, mat4Translate(ppVal.ax[0]*ppVal.v, ppVal.ax[1]*ppVal.v, ppVal.ax[2]*ppVal.v));
          gl.uniform4fv(gl.getUniformLocation(progLine, 'uColor'), [0.22, 0.88, 0.98, 1.0]);
          gl.drawArrays(gl.LINES, 0, fg.count);
          gl.uniformMatrix4fv(gl.getUniformLocation(progLine, 'uModel'), false, modelM);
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
        const col = (APP.modal && APP.modal.kind === 'bevel')
          ? (APP.modal.value >= 0 ? [0.22, 0.88, 1.0, 1.0] : [1.0, 0.62, 0.16, 1.0])
          : [1.0, 0.80, 0.18, 1.0];
        gl.uniform4fv(gl.getUniformLocation(progLine, 'uColor'), col);
        gl.bindVertexArray(dynEdgeVao); gl.bindBuffer(gl.ARRAY_BUFFER, dynEdgeBuf);
        gl.bufferData(gl.ARRAY_BUFFER, new Float32Array(segs), gl.DYNAMIC_DRAW);
        gl.drawArrays(gl.LINES, 0, segs.length / 3);
        gl.enable(gl.DEPTH_TEST);
      }
    }
    // Pulsing Red Visual Failure Highlight!
    if (APP.failFlash && APP.failFlash.bodyId === b.id) {
      const pulse = 0.55 + 0.45 * Math.sin(now * 0.022);
      gl.disable(gl.DEPTH_TEST);
      gl.uniform4fv(gl.getUniformLocation(progLine, 'uColor'), [1.0, 0.18, 0.24, pulse]);
      if (APP.failFlash.edges && APP.failFlash.edges.length && b.pick_edges) {
        const segs = [];
        for (const ei of APP.failFlash.edges) {
          const em = b.pick_edges.find(e => e.i === ei);
          if (em) segs.push(em.a[0], em.a[1], em.a[2], em.b[0], em.b[1], em.b[2]);
        }
        if (segs.length) {
          gl.bindVertexArray(dynEdgeVao); gl.bindBuffer(gl.ARRAY_BUFFER, dynEdgeBuf);
          gl.bufferData(gl.ARRAY_BUFFER, new Float32Array(segs), gl.DYNAMIC_DRAW);
          gl.drawArrays(gl.LINES, 0, segs.length / 3);
        }
      }
      if (APP.failFlash.face !== null) {
        const fg = g.faceMap.get(APP.failFlash.face);
        if (fg && fg.count) { gl.bindVertexArray(fg.vao); gl.drawArrays(gl.LINES, 0, fg.count); }
      }
      gl.enable(gl.DEPTH_TEST);
    }
  }

  // 4. CV / Vertex Points Overlay when Mode 1 (`cv`) is active
  if (APP.selectMode === 'cv') {
    gl.useProgram(progPoint);
    gl.uniformMatrix4fv(gl.getUniformLocation(progPoint, 'uVP'), false, vp);
    gl.disable(gl.DEPTH_TEST);
    for (const b of APP.bodies) {
      if (!b.visible) continue;
      const g = APP.gpuBodies.get(b.id);
      if (!g || !g.cvCount) continue;
      gl.uniformMatrix4fv(gl.getUniformLocation(progPoint, 'uModel'), false, bodyModelMatrix(b.id));
      gl.uniform1f(gl.getUniformLocation(progPoint, 'uSize'), 7.5 * dpr);
      gl.uniform4fv(gl.getUniformLocation(progPoint, 'uColor'), [0.76, 0.56, 1.0, 0.92]);
      gl.bindVertexArray(g.cvVao);
      gl.drawArrays(gl.POINTS, 0, g.cvCount);
    }
    if (APP.pickedCv) {
      gl.uniformMatrix4fv(gl.getUniformLocation(progPoint, 'uModel'), false, MAT4_ID);
      gl.uniform1f(gl.getUniformLocation(progPoint, 'uSize'), 12.0 * dpr);
      gl.uniform4fv(gl.getUniformLocation(progPoint, 'uColor'), [1.0, 0.84, 0.22, 1.0]);
      gl.bindVertexArray(dynEdgeVao); gl.bindBuffer(gl.ARRAY_BUFFER, dynEdgeBuf);
      gl.bufferData(gl.ARRAY_BUFFER, new Float32Array(APP.pickedCv.pt), gl.DYNAMIC_DRAW);
      gl.drawArrays(gl.POINTS, 0, 1);
    }
    gl.enable(gl.DEPTH_TEST);
  }

  // 5. Interactive 3D Transform Gizmos
  const gHandles = getActiveGizmoHandles();
  if (gHandles.length > 0) {
    gl.disable(gl.DEPTH_TEST);
    gl.useProgram(progLine);
    gl.uniformMatrix4fv(gl.getUniformLocation(progLine, 'uVP'), false, vp);
    for (const h of gHandles) {
      const shift = (gizmoDrag && gizmoDrag.bodyId === h.bodyId)
        ? mat4Translate(gizmoDrag.axis[0]*gizmoDrag.value, gizmoDrag.axis[1]*gizmoDrag.value, gizmoDrag.axis[2]*gizmoDrag.value)
        : MAT4_ID;
      gl.uniformMatrix4fv(gl.getUniformLocation(progLine, 'uModel'), false, shift);
      const isHot = (gizmoDrag && gizmoDrag.axisName === h.axisName) || (!gizmoDrag && hoveredGizmoAxis === h.axisName);
      gl.uniform4fv(gl.getUniformLocation(progLine, 'uColor'), isHot ? [1.0, 0.96, 0.55, 1.0] : h.color);
      const segs = buildArrowSegments(h.origin, h.tip, h.axis);
      gl.bindVertexArray(dynEdgeVao); gl.bindBuffer(gl.ARRAY_BUFFER, dynEdgeBuf);
      gl.bufferData(gl.ARRAY_BUFFER, new Float32Array(segs), gl.DYNAMIC_DRAW);
      gl.drawArrays(gl.LINES, 0, segs.length / 3);
    }
    gl.enable(gl.DEPTH_TEST);
  }

  drawViewCube();
  requestAnimationFrame(render);
}

fetchScene(true);
requestAnimationFrame(render);
</script>
</body>
</html>
"##
}
