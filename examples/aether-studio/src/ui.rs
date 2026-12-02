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
    --bg0: #0a0d13; --bg1: #151b26;
    --panel: rgba(17, 21, 29, 0.86); --panel-hi: rgba(24, 30, 42, 0.94);
    --border: rgba(255, 255, 255, 0.08); --border-hi: rgba(56, 189, 248, 0.55);
    --text: #eaf0f8; --muted: #8492a8; --accent: #38bdf8; --teal: #2dd4bf;
    --orange: #fb923c; --gold: #fbbf24; --green: #34d399; --red: #f87171; --violet: #a78bfa;
  }
  * { box-sizing: border-box; margin: 0; padding: 0; user-select: none; }
  html, body {
    width: 100%; height: 100%; overflow: hidden; color: var(--text);
    background: radial-gradient(ellipse at 50% 42%, #1a2130 0%, #10141d 58%, #090c12 100%);
    font-family: -apple-system, BlinkMacSystemFont, "Inter", "Segoe UI", Roboto, sans-serif;
    font-size: 12px; -webkit-font-smoothing: antialiased;
  }
  #glCanvas { position: fixed; inset: 0; width: 100%; height: 100%; display: block; cursor: default; }

  .glass {
    background: var(--panel); backdrop-filter: blur(18px) saturate(135%); -webkit-backdrop-filter: blur(18px) saturate(135%);
    border: 1px solid var(--border); border-radius: 10px;
    box-shadow: 0 14px 36px rgba(0, 0, 0, 0.45), inset 0 1px 0 rgba(255, 255, 255, 0.05);
  }
  ::-webkit-scrollbar { width: 5px; height: 5px; }
  ::-webkit-scrollbar-track { background: transparent; }
  ::-webkit-scrollbar-thumb { background: rgba(255,255,255,0.14); border-radius: 99px; }

  /* Top-Center Floating Selection Mode Bar */
  #selBar {
    position: fixed; top: 12px; left: 50%; transform: translateX(-50%);
    padding: 4px 6px; display: flex; align-items: center; gap: 3px; z-index: 16;
  }
  .sel-pill {
    display: inline-flex; align-items: center; gap: 5px; padding: 4px 8px; border-radius: 7px;
    border: 1px solid transparent; background: transparent; color: var(--muted);
    font-size: 11px; font-weight: 600; cursor: pointer; transition: all 0.12s; white-space: nowrap;
  }
  .sel-pill:hover { color: var(--text); background: rgba(255,255,255,0.08); }
  .sel-pill kbd { font-family: ui-monospace, Consolas, monospace; font-size: 9px; opacity: 0.72;
    background: rgba(255,255,255,0.08); padding: 1px 4px; border-radius: 3px; }
  .sel-pill.act-cv   { background: var(--violet); color: #120826; }
  .sel-pill.act-edge { background: var(--gold);   color: #1c1302; }
  .sel-pill.act-face { background: var(--orange); color: #1d0d02; }
  .sel-pill.act-body { background: var(--accent); color: #051422; }
  .sel-pill.act-all  { background: var(--green);  color: #031c13; }
  .sel-pill.act-cp   { background: rgba(45,212,191,0.22); color: var(--teal); border-color: rgba(45,212,191,0.55); }
  .sel-pill[class*="act-"]:not(.act-cp) kbd { background: rgba(0,0,0,0.20); color: inherit; opacity: 0.92; }

  /* Slim Floating Left Creation Rail */
  #toolRail {
    position: fixed; top: 12px; left: 12px; width: 48px; padding: 5px 5px;
    display: flex; flex-direction: column; gap: 3px; z-index: 14; align-items: center;
    max-height: calc(100vh - 24px); overflow-y: auto; scrollbar-width: none;
  }
  #toolRail::-webkit-scrollbar { display: none; }
  .rail-sep { width: 26px; height: 1px; background: var(--border); margin: 2px 0; flex-shrink: 0; }
  .rail-cat { font-size: 7px; font-weight: 800; letter-spacing: 0.7px; text-transform: uppercase; opacity: 0.85; margin-top: 1px; flex-shrink: 0; }
  .rail-btn {
    width: 36px; height: 30px; border-radius: 7px; border: 1px solid transparent;
    background: rgba(255,255,255,0.025); color: var(--text); cursor: pointer;
    display: flex; flex-direction: column; align-items: center; justify-content: center;
    font-size: 10px; font-weight: 600; gap: 1px; flex-shrink: 0; transition: all 0.1s;
  }
  .rail-btn:hover { background: rgba(255,255,255,0.11); border-color: rgba(255,255,255,0.12); }
  .rail-btn.active { background: var(--accent); color: #051320; border-color: var(--accent); }
  .rail-ic { font-size: 11.5px; line-height: 1; }
  .rail-lb { font-size: 7.6px; opacity: 0.85; letter-spacing: 0.15px; }
  .rt-curve  { box-shadow: inset 0 -2px 0 rgba(45, 212, 191, 0.82); }
  .rt-solid  { box-shadow: inset 0 -2px 0 rgba(56, 189, 248, 0.80); }
  .rt-curved { box-shadow: inset 0 -2px 0 rgba(52, 211, 153, 0.80); }
  .rt-nurbs  { box-shadow: inset 0 -2px 0 rgba(167, 139, 250, 0.82); }
  .rt-subd   { box-shadow: inset 0 -2px 0 rgba(251, 191, 36, 0.82); }
  .rt-poly   { box-shadow: inset 0 -2px 0 rgba(251, 113, 133, 0.82); }

  /* Collapsible Top-Left Scene / Assets Outliner */
  #outliner {
    position: fixed; top: 12px; left: 68px; width: 292px; max-height: calc(100vh - 86px);
    display: flex; flex-direction: column; padding: 10px; gap: 7px; z-index: 12;
    transition: transform 0.18s ease, opacity 0.16s ease;
  }
  #outliner.collapsed { transform: translateX(-316px); opacity: 0; pointer-events: none; }
  #olReopenBtn {
    position: fixed; top: 12px; left: 68px; padding: 6px 10px; z-index: 12;
    display: none; align-items: center; gap: 6px; cursor: pointer; font-size: 11px; font-weight: 600; color: var(--text);
  }
  #olReopenBtn.show { display: inline-flex; }
  .brand { display: flex; align-items: center; justify-content: space-between; gap: 6px; }
  .brand-title { font-weight: 700; font-size: 12.5px; letter-spacing: 0.2px; display: flex; align-items: center; gap: 6px; }
  .dot { width: 7px; height: 7px; border-radius: 50%; background: var(--accent); box-shadow: 0 0 8px var(--accent); }
  .ms-pill { font-family: ui-monospace, Consolas, monospace; font-size: 9.5px; padding: 2px 6px;
    border-radius: 999px; background: rgba(52, 211, 153, 0.13); color: var(--green); border: 1px solid rgba(52, 211, 153, 0.30); }
  .tab-seg { display: grid; grid-template-columns: 1fr 1fr; gap: 3px; background: rgba(8,10,15,0.65); padding: 3px; border-radius: 7px; border: 1px solid var(--border); }
  .tab-btn { background: transparent; border: none; color: var(--muted); padding: 4px 0; border-radius: 5px; font-size: 10.8px; font-weight: 600; cursor: pointer; }
  .tab-btn.active { background: rgba(56,189,248,0.18); color: #e0f2fe; }
  select, input[type=number], input[type=text] {
    background: rgba(11, 14, 20, 0.90); color: var(--text); border: 1px solid var(--border);
    border-radius: 6px; padding: 5px 7px; font-size: 11.2px; width: 100%; outline: none;
  }
  select:focus, input:focus { border-color: var(--accent); }
  .sec-hd { font-size: 9.5px; text-transform: uppercase; letter-spacing: 0.85px; color: var(--muted); font-weight: 700;
    display: flex; justify-content: space-between; align-items: center; gap: 6px; }
  .ol-tools { display: flex; gap: 4px; align-items: center; }
  .ol-tools input { flex: 1; padding: 4px 7px; font-size: 11px; }
  .ol-mini {
    background: rgba(255,255,255,0.045); border: 1px solid var(--border); color: var(--muted);
    padding: 3px 6px; border-radius: 5px; font-size: 9.8px; font-weight: 700; cursor: pointer;
  }
  .ol-mini:hover { color: var(--text); background: rgba(255,255,255,0.12); }
  #repFilterBar { display: flex; gap: 3px; flex-wrap: wrap; }
  .rf-chip {
    display: inline-flex; align-items: center; gap: 4px; padding: 2px 6px; border-radius: 999px;
    font-size: 9.2px; font-weight: 700; cursor: pointer; border: 1px solid var(--border);
    background: rgba(255, 255, 255, 0.025); color: var(--muted); transition: all 0.1s;
  }
  .rf-chip:hover { color: var(--text); background: rgba(255, 255, 255, 0.08); }
  .rf-chip.active { color: var(--text); background: rgba(56, 189, 248, 0.16); border-color: var(--border-hi); }
  .rf-dot { width: 5.5px; height: 5.5px; border-radius: 50%; flex-shrink: 0; }
  #bodyList, #assetList { display: flex; flex-direction: column; gap: 3px; overflow-y: auto; max-height: 46vh; }
  .grp-hd {
    display: flex; align-items: center; gap: 5px; padding: 4px 6px; border-radius: 6px;
    background: rgba(56,189,248,0.08); border: 1px solid rgba(56,189,248,0.18);
    font-size: 10.5px; font-weight: 700; color: #bae6fd; cursor: pointer;
  }
  .grp-hd:hover { background: rgba(56,189,248,0.14); }
  .grp-children { display: flex; flex-direction: column; gap: 3px; padding-left: 9px; border-left: 1px dashed rgba(255,255,255,0.12); margin-left: 5px; }
  .body-row, .asset-row {
    display: flex; align-items: center; gap: 5px; padding: 5px 7px; border-radius: 7px;
    background: rgba(255, 255, 255, 0.028); border: 1px solid transparent; border-left: 2.5px solid transparent;
    cursor: pointer; transition: background 0.1s;
  }
  .body-row:hover, .asset-row:hover { background: rgba(255, 255, 255, 0.075); }
  .body-row.sel-primary { background: rgba(56, 189, 248, 0.17); border-color: var(--border-hi); }
  .body-row.sel-tool { background: rgba(251, 146, 60, 0.16); border-color: rgba(251, 146, 60, 0.55); }
  .body-row.is-locked { opacity: 0.68; }
  .swatch { width: 7px; height: 7px; border-radius: 2.5px; flex-shrink: 0; }
  .b-name { flex: 1; overflow: hidden; text-overflow: ellipsis; white-space: nowrap; font-weight: 500; font-size: 11.2px; }
  .rep-pill {
    font-family: ui-monospace, Consolas, monospace; font-size: 8.3px; font-weight: 700;
    letter-spacing: 0.2px; padding: 1.5px 4.5px; border-radius: 4px; white-space: nowrap; flex-shrink: 0;
    border: 1px solid transparent;
  }
  .rep-card {
    background: rgba(11, 14, 21, 0.72); border: 1px solid var(--border); border-left: 3px solid var(--accent);
    border-radius: 8px; padding: 7px 9px; display: flex; flex-direction: column; gap: 4px;
  }
  .rep-card-top { display: flex; align-items: center; justify-content: space-between; gap: 6px; }
  .rep-card-title { font-weight: 700; font-size: 11px; color: var(--text); }
  .rep-kv { font-size: 10px; color: var(--muted); line-height: 1.38; }
  .rep-kv b { color: var(--text); font-weight: 600; }
  .rep-ops { font-size: 9.6px; line-height: 1.4; color: #c7d2e4; padding-top: 3px; border-top: 1px solid rgba(255,255,255,0.06); }
  .icon-btn {
    background: none; border: none; color: var(--muted); cursor: pointer; font-size: 11px;
    padding: 2px 3px; border-radius: 4px; flex-shrink: 0;
  }
  .icon-btn:hover { color: var(--text); background: rgba(255,255,255,0.10); }
  .icon-btn.locked-on { color: var(--gold); }

  /* Top-Right 3D View Cube + Compact Shading & Export Popovers */
  #viewRig {
    position: fixed; top: 12px; right: 12px; padding: 6px 8px;
    display: flex; align-items: center; gap: 8px; z-index: 16;
  }
  #cubeCanvas { width: 76px; height: 76px; display: block; cursor: pointer; border-radius: 7px; background: rgba(8,11,17,0.48); }
  .view-col { display: grid; grid-template-columns: 1fr 1fr; gap: 4px; width: 138px; }
  .v-btn {
    background: rgba(255,255,255,0.045); border: 1px solid var(--border); color: var(--text);
    padding: 4px 6px; border-radius: 6px; font-size: 10.2px; font-weight: 600; cursor: pointer; text-align: center;
    white-space: nowrap;
  }
  .v-btn:hover { background: rgba(56,189,248,0.18); border-color: var(--accent); }
  .v-btn.active { background: var(--accent); color: #051320; border-color: var(--accent); }
  .v-btn.sec-on { background: var(--orange); color: #1b0c02; border-color: var(--orange); }
  .v-btn.span2 { grid-column: span 2; }

  /* Top-Right Popovers (Shading/Analysis & File/Export) */
  .top-pop {
    position: fixed; top: 104px; right: 326px; width: 268px; padding: 11px; z-index: 20;
    display: none; flex-direction: column; gap: 8px; border-color: rgba(56,189,248,0.38);
  }
  .top-pop.open { display: flex; }
  .tint-row { display: flex; align-items: center; gap: 5px; }
  .tint-dot {
    width: 18px; height: 18px; border-radius: 50%; border: 2px solid transparent; cursor: pointer;
    transition: transform 0.1s;
  }
  .tint-dot:hover { transform: scale(1.12); }
  .tint-dot.active { border-color: #ffffff; box-shadow: 0 0 0 1px rgba(56,189,248,0.8); }

  /* Collapsible Right Context Inspector / Modal Command Dialog */
  #inspector {
    position: fixed; top: 104px; right: 12px; width: 304px; max-height: calc(100vh - 172px);
    overflow-y: auto; padding: 11px; display: flex; flex-direction: column; gap: 8px; z-index: 12;
    transition: transform 0.18s ease, opacity 0.16s ease;
  }
  #inspector.collapsed { transform: translateX(324px); opacity: 0; pointer-events: none; }
  #inspector.modal-active { border-color: var(--accent); box-shadow: 0 0 0 1px rgba(56,189,248,0.35), 0 14px 36px rgba(0,0,0,0.58); }
  .prop-grid { display: grid; grid-template-columns: 1fr 1fr; gap: 5px; }
  .prop-grid-3 { display: grid; grid-template-columns: 1fr 1fr 1fr; gap: 4px; }
  .prop-grid-4 { display: grid; grid-template-columns: repeat(4, 1fr); gap: 4px; }
  .field { display: flex; flex-direction: column; gap: 2.5px; }
  .field label { font-size: 9.8px; color: var(--muted); }
  .metric { background: rgba(10, 13, 19, 0.72); border: 1px solid var(--border); border-radius: 6px; padding: 5px 7px; }
  .metric-k { font-size: 9.2px; color: var(--muted); }
  .metric-v { font-family: ui-monospace, Consolas, monospace; font-size: 10.8px; color: var(--text); margin-top: 1px; }
  .btn {
    background: rgba(255,255,255,0.06); border: 1px solid var(--border); color: var(--text);
    padding: 5.5px 8px; border-radius: 6.5px; font-size: 10.8px; font-weight: 600; cursor: pointer;
    text-align: center; text-decoration: none; transition: all 0.1s;
  }
  .btn:hover { background: rgba(255,255,255,0.13); border-color: rgba(255,255,255,0.22); }
  .btn:disabled { opacity: 0.35; pointer-events: none; }
  .btn-primary { background: var(--accent); color: #04131f; border-color: var(--accent); }
  .btn-primary:hover { background: #60ccf9; }
  .btn-teal { background: rgba(45,212,191,0.20); color: var(--teal); border-color: rgba(45,212,191,0.50); }
  .btn-teal:hover { background: rgba(45,212,191,0.32); }
  .btn-orange { background: var(--orange); color: #1b0c02; border-color: var(--orange); }
  .btn-orange:hover { background: #fda75d; }
  .btn-gold { background: var(--gold); color: #1a1202; border-color: var(--gold); }
  .btn-gold:hover { background: #fcd34d; }
  .btn-green { background: var(--green); color: #041d14; border-color: var(--green); }
  .btn-danger { background: rgba(248, 113, 113, 0.15); color: var(--red); border-color: rgba(248, 113, 113, 0.34); }
  .btn-danger:hover { background: rgba(248, 113, 113, 0.28); }
  input[type=range] { width: 100%; accent-color: var(--accent); cursor: pointer; }
  .seg-row { display: grid; grid-template-columns: repeat(5, 1fr); gap: 3px; }
  .seg { background: rgba(11,14,20,0.82); border: 1px solid var(--border); color: var(--text);
    padding: 4px 0; border-radius: 5px; font-size: 10.2px; font-weight: 600; cursor: pointer; }
  .seg.active { background: var(--orange); color: #1a0c02; border-color: var(--orange); }

  /* Floating Rep Type Legend */
  #repLegend {
    position: fixed; bottom: 68px; left: 68px; padding: 9px 11px; z-index: 14;
    display: none; flex-direction: column; gap: 5px; min-width: 224px;
    border-color: rgba(56, 189, 248, 0.42);
  }
  #repLegend.open { display: flex; }
  .leg-row { display: flex; align-items: center; gap: 7px; font-size: 10.4px; color: var(--text); }
  .leg-sw { width: 9px; height: 9px; border-radius: 3px; flex-shrink: 0; }
  .leg-sub { color: var(--muted); font-size: 9.2px; margin-left: auto; }

  /* Single Sleek Bottom Contextual Action Bar / Modal Prompt Strip */
  #ctxWrap {
    position: fixed; bottom: 12px; left: 50%; transform: translateX(-50%);
    display: flex; align-items: center; gap: 4px; padding: 5px 8px; z-index: 16;
    max-width: calc(100vw - 24px); flex-wrap: wrap; justify-content: center;
  }
  #ctxWrap.prompt-mode {
    border-color: rgba(56,189,248,0.68); background: rgba(12, 22, 36, 0.94);
    font-size: 11px; padding: 6px 12px; gap: 9px;
  }
  .dock-sep { width: 1px; height: 18px; background: var(--border); margin: 0 2px; }
  .ctx-btn {
    display: inline-flex; align-items: center; gap: 4.5px; padding: 4px 8px; border-radius: 6px;
    border: 1px solid var(--border); background: rgba(255,255,255,0.045); color: var(--text);
    font-size: 10.8px; font-weight: 600; cursor: pointer; transition: all 0.1s;
  }
  .ctx-btn:hover { background: rgba(56,189,248,0.18); border-color: var(--accent); }
  .ctx-btn:disabled { opacity: 0.34; pointer-events: none; }
  .ctx-btn kbd { font-family: ui-monospace, Consolas, monospace; font-size: 9px; color: var(--accent);
    background: rgba(56,189,248,0.12); padding: 1px 4px; border-radius: 3px; }
  .ctx-btn.hi { background: rgba(56,189,248,0.17); border-color: rgba(56,189,248,0.48); }
  .ctx-btn.hi-teal { background: rgba(45,212,191,0.16); border-color: rgba(45,212,191,0.48); }
  .ctx-btn.hi-teal kbd { color: var(--teal); background: rgba(45,212,191,0.15); }
  .ctx-btn.hi-gold { background: rgba(251,191,36,0.15); border-color: rgba(251,191,36,0.52); }
  .ctx-btn.hi-gold kbd { color: var(--gold); background: rgba(251,191,36,0.15); }
  .ctx-btn.hi-org { background: rgba(251,146,60,0.15); border-color: rgba(251,146,60,0.52); }
  .ctx-btn.hi-org kbd { color: var(--orange); background: rgba(251,146,60,0.15); }
  .prompt-tag { font-weight: 800; color: var(--accent); letter-spacing: 0.4px; }
  .prompt-val { font-family: ui-monospace, Consolas, monospace; color: var(--gold); font-weight: 700; }
  .prompt-keys { color: var(--muted); font-size: 10.4px; }
  .prompt-keys b { color: var(--text); }

  /* Subtle Status Toast */
  #toast {
    position: fixed; bottom: 58px; left: 50%; transform: translateX(-50%);
    padding: 4px 12px; font-size: 10.8px; color: var(--text); z-index: 15;
    pointer-events: none; max-width: 66vw; text-align: center; opacity: 0.94;
  }
  #toast.err { border-color: var(--red); color: #fecaca; background: rgba(48, 15, 20, 0.94); }

  /* Fuzzy Command Search Palette (F) */
  #cmdPalette {
    position: fixed; inset: 0; background: rgba(6, 9, 14, 0.56); backdrop-filter: blur(5px);
    display: none; align-items: flex-start; justify-content: center; padding-top: 11vh; z-index: 40;
  }
  #cmdPalette.open { display: flex; }
  .pal-box { width: 480px; max-width: 92vw; padding: 10px; display: flex; flex-direction: column; gap: 8px; border-color: var(--border-hi); }
  #palInput { font-size: 13px; padding: 8px 10px; }
  #palList { max-height: 54vh; overflow-y: auto; display: flex; flex-direction: column; gap: 3px; }
  .pal-item {
    display: flex; align-items: center; justify-content: space-between; padding: 6.5px 10px;
    border-radius: 7px; cursor: pointer; border: 1px solid transparent;
  }
  .pal-item:hover, .pal-item.sel { background: rgba(56,189,248,0.16); border-color: rgba(56,189,248,0.45); }
  .pal-cat { font-size: 9.2px; text-transform: uppercase; color: var(--muted); margin-right: 8px; }
  .pal-kbd { font-family: ui-monospace, Consolas, monospace; font-size: 9.8px; color: var(--accent);
    background: rgba(56,189,248,0.12); padding: 2px 6px; border-radius: 4px; }

  /* Context-Aware Radial Pie Menu (Shift+Q) */
  #pieOverlay { position: fixed; inset: 0; display: none; z-index: 38; }
  #pieOverlay.open { display: block; }
  #pieMenu { position: fixed; width: 268px; height: 268px; transform: translate(-50%, -50%); pointer-events: none; }
  .pie-wedge {
    fill: rgba(18, 23, 33, 0.93); stroke: rgba(255,255,255,0.14); stroke-width: 1.2;
    cursor: pointer; pointer-events: auto; transition: fill 0.08s;
  }
  .pie-wedge:hover { fill: rgba(56, 189, 248, 0.34); stroke: #38bdf8; }
  .pie-label { fill: #eaf0f8; font-size: 10.2px; font-weight: 700; text-anchor: middle; dominant-baseline: middle; pointer-events: none; }
  .pie-kbd { fill: #7dd3fc; font-size: 8.3px; font-family: ui-monospace, Consolas, monospace; text-anchor: middle; dominant-baseline: middle; pointer-events: none; }
  .pie-center { fill: rgba(12, 16, 25, 0.96); stroke: rgba(56,189,248,0.55); stroke-width: 1.5; cursor: pointer; pointer-events: auto; }

  /* 2D Interactive Sketch Canvas Modal */
  #sketchModal {
    position: fixed; inset: 0; background: rgba(8, 10, 15, 0.72); backdrop-filter: blur(6px);
    display: none; align-items: center; justify-content: center; z-index: 30;
  }
  #sketchModal.open { display: flex; }
  .sketch-box { width: 780px; max-width: 94vw; padding: 14px; display: grid; grid-template-columns: 460px 1fr; gap: 14px; }
  #sketchCanvas {
    width: 460px; height: 420px; background: #0d1017; border: 1px solid var(--border-hi);
    border-radius: 8px; cursor: crosshair; display: block;
  }
</style>
</head>
<body>
<canvas id="glCanvas"></canvas>

<!-- Top-Center Floating Selection Mode & CPlane Bar -->
<div id="selBar" class="glass">
  <button class="sel-pill" id="modeCv" title="Control Vertex / Point Mode (1) — Select CV + G to drag live in 3D"><kbd>1</kbd> CV</button>
  <button class="sel-pill" id="modeEdge" title="Edge Mode (2) — Tangent Propagation + Fillet/Chamfer (B)"><kbd>2</kbd> Edge</button>
  <button class="sel-pill" id="modeFace" title="Face Mode (3) — Push/Pull (E), Shell (O), Sketch (K), CPlane (Space)"><kbd>3</kbd> Face</button>
  <button class="sel-pill act-body" id="modeBody" title="Solid / Body Mode (4) — Move (G), Rotate (R), Scale (S), Mirror (Alt+X), Boolean (Q)"><kbd>4</kbd> Body</button>
  <button class="sel-pill" id="modeAll" title="Smart All Mode (5) — Auto-picks Edges, Curves, Faces &amp; Bodies"><kbd>5</kbd> All</button>
  <div class="dock-sep"></div>
  <button class="sel-pill" id="cplaneBtn" onclick="toggleConstructionPlane()" title="Temporary Construction Plane from selected Face/Body (Space)"><kbd>␣</kbd> CPlane</button>
  <button class="sel-pill" onclick="openCommandPalette()" title="Fuzzy Command Search (F)"><kbd>F</kbd> Search</button>
  <button class="sel-pill" onclick="openPieMenu(window.innerWidth*0.5, window.innerHeight*0.46)" title="Radial Pie Menu (Shift+Q)"><kbd>⇧Q</kbd> Pie</button>
</div>

<!-- Slim Floating Left Creation Rail -->
<div id="toolRail" class="glass">
  <span class="rail-cat" style="color:#2dd4bf;">CURVE</span>
  <button class="rail-btn rt-curve" id="openSketch" title="2D Sketch &amp; Extrude to B-Rep Solid (K)"><span class="rail-ic">✎</span><span class="rail-lb">Sketch</span></button>
  <button class="rail-btn rt-curve" data-tool="curve_spline" title="[CURVE · 3D] Create Live Editable 3D PolySpline Curve"><span class="rail-ic">〜</span><span class="rail-lb">Spline</span></button>
  <button class="rail-btn rt-curve" data-tool="curve_circle" title="[CURVE · REGION] Create Exact Rational NURBS Circle (Extrudable)"><span class="rail-ic">○</span><span class="rail-lb">Circle</span></button>
  <button class="rail-btn rt-curve" data-tool="curve_slot" title="[CURVE · REGION] Create Rounded Slot Loop (Extrudable)"><span class="rail-ic">⬭</span><span class="rail-lb">Slot</span></button>
  <button class="rail-btn rt-curve" data-tool="curve_line" title="[CURVE · 3D] Create Line / Arc / Helix Curve"><span class="rail-ic">╱</span><span class="rail-lb">Line+</span></button>
  <div class="rail-sep"></div>
  <span class="rail-cat" style="color:#38bdf8;">SOLID</span>
  <button class="rail-btn rt-solid" data-tool="box" title="[SOLID · BREP] Create Closed Planar B-Rep Box Solid"><span class="rail-ic">⬜</span><span class="rail-lb">Box</span></button>
  <button class="rail-btn rt-curved" data-tool="cylinder" title="[SOLID · CURVED] Create Exact Analytic Cylinder Solid"><span class="rail-ic">◯</span><span class="rail-lb">Cyl</span></button>
  <button class="rail-btn rt-curved" data-tool="sphere" title="[SOLID · CURVED] Create Exact Analytic Sphere Solid"><span class="rail-ic">●</span><span class="rail-lb">Sph</span></button>
  <div class="rail-sep"></div>
  <span class="rail-cat" style="color:#a78bfa;">SURF</span>
  <button class="rail-btn rt-nurbs" data-tool="loft" title="[NURBS] Loft 2+ Curves or Sculptural Surface (L)"><span class="rail-ic">≋</span><span class="rail-lb">Loft</span></button>
  <button class="rail-btn rt-nurbs" data-tool="sweep" title="[NURBS] 1-Rail Bishop RMF / 2-Rail Sweep (Shift+P)"><span class="rail-ic">➰</span><span class="rail-lb">Sweep</span></button>
  <button class="rail-btn rt-nurbs" data-tool="square" title="[NURBS] 4-Sided Square Coons / Gordon Patch"><span class="rail-ic">⬚</span><span class="rail-lb">Square</span></button>
  <button class="rail-btn rt-nurbs" data-tool="xnurbs" title="[xNURBS] Adaptive Multi-Sided G0/G1/G2 Patch (3–6 Sides)"><span class="rail-ic">⬡</span><span class="rail-lb">xNRB</span></button>
  <button class="rail-btn rt-nurbs" data-tool="g2_fillet" title="[CLASS-A] Single-Span Deg-5 G2 Surface Fillet / Setback Corner"><span class="rail-ic">╭</span><span class="rail-lb">G2Fil</span></button>
  <button class="rail-btn rt-nurbs" data-tool="revolve" title="[NURBS] Exact Rational NURBS Revolve Surface"><span class="rail-ic">◎</span><span class="rail-lb">Rev</span></button>
  <button class="rail-btn rt-nurbs" data-tool="class_a" title="[NURBS · CLS-A] Class-A G3 Fender Seam Pair"><span class="rail-ic">∿</span><span class="rail-lb">Cls-A</span></button>
  <button class="rail-btn rt-subd" data-tool="subd" title="[SUBD · NURBS] Catmull-Clark SubD → Exact Spline Patches"><span class="rail-ic">❖</span><span class="rail-lb">SubD</span></button>
  <div class="rail-sep"></div>
  <span class="rail-cat" style="color:#fb7185;">POLY</span>
  <button class="rail-btn rt-poly" data-tool="sdf" title="[POLY MESH] Implicit SDF → Polygon Triangle Mesh"><span class="rail-ic">▦</span><span class="rail-lb">SDF</span></button>
</div>

<!-- Reopen Outliner Pill (when collapsed via `[`) -->
<button id="olReopenBtn" class="glass" onclick="toggleOutliner()" title="Show Outliner ([)">☰ Scene</button>

<!-- Collapsible Top-Left Scene / Assets Outliner -->
<div id="outliner" class="glass">
  <div class="brand">
    <div class="brand-title"><span class="dot"></span>Aether Studio</div>
    <div style="display:flex;align-items:center;gap:4px;">
      <span class="ms-pill" id="msPill">0.0 ms</span>
      <button class="icon-btn" onclick="toggleOutliner()" title="Collapse Outliner ([)">⟨</button>
    </div>
  </div>
  <div class="tab-seg">
    <button class="tab-btn active" id="tabScene" onclick="setOutlinerTab('scene')">Scene Tree</button>
    <button class="tab-btn" id="tabAssets" onclick="setOutlinerTab('assets')">Assets Library</button>
  </div>
  <div id="olScenePane" style="display:flex;flex-direction:column;gap:7px;">
    <select id="presetSel" title="Load Kernel Showcase Scene">
      <option value="starter">Scene: Starter Mechanical</option>
      <option value="surfacing">Scene: Studio Surfacing &amp; xNURBS</option>
      <option value="archimedes">Scene: Archimedes Sphere \ Cyl</option>
      <option value="class_a">Scene: Class-A G3 Fender</option>
      <option value="subd_sculpture">Scene: SubD Valence-5 Sculpture</option>
      <option value="empty">Scene: Empty Canvas</option>
    </select>
    <div class="ol-tools">
      <input type="text" id="olSearch" placeholder="Filter scene... (/ locate)" oninput="APP.searchQuery=this.value.toLowerCase();renderOutliner();" />
      <button class="ol-mini" title="Group Selected (Ctrl+G)" onclick="doGroupSelected()">Grp</button>
      <button class="ol-mini" title="Isolate Selected (.)" onclick="doIsolateSelected()">Iso</button>
      <button class="ol-mini" title="Unhide All (Alt+H)" onclick="runCmd({op:'show_all'})">All</button>
    </div>
    <div class="sec-hd"><span>Outliner (Shift-Click Multi)</span><span id="bodyCount">0</span></div>
    <div id="repFilterBar"></div>
    <div id="bodyList"></div>
  </div>
  <div id="olAssetsPane" style="display:none;flex-direction:column;gap:7px;">
    <div class="sec-hd"><span>Reusable Mechanical &amp; User Assets</span><span id="assetCount">5</span></div>
    <button class="btn btn-teal" onclick="saveSelectedAsAsset()">＋ Save Selected Body as Asset</button>
    <div id="assetList"></div>
  </div>
</div>

<!-- Floating Rep Type Viewport Color Legend -->
<div id="repLegend" class="glass">
  <div class="sec-hd"><span>Viewport: Rep Type</span><button class="icon-btn" title="Back to Studio Shading" onclick="setShaderMode(0)">✕</button></div>
  <div class="leg-row"><span class="leg-sw" style="background:rgb(56,189,247);"></span><b>SOLID · BREP</b><span class="leg-sub">Planar Solid</span></div>
  <div class="leg-row"><span class="leg-sw" style="background:rgb(51,212,153);"></span><b>SOLID · CURVED</b><span class="leg-sub">Analytic Solid</span></div>
  <div class="leg-row"><span class="leg-sw" style="background:rgb(41,219,230);"></span><b>CURVE · 3D</b><span class="leg-sub">NURBS Curve</span></div>
  <div class="leg-row"><span class="leg-sw" style="background:rgb(166,140,250);"></span><b>NURBS / xNURBS</b><span class="leg-sub">Parametric Sheet</span></div>
  <div class="leg-row"><span class="leg-sw" style="background:rgb(250,191,36);"></span><b>SUBD · NURBS</b><span class="leg-sub">SubD → Splines</span></div>
  <div class="leg-row"><span class="leg-sw" style="background:rgb(250,112,133);"></span><b>POLY MESH</b><span class="leg-sub">Triangle Mesh</span></div>
</div>

<!-- Top-Right Interactive 3D View Cube & Compact Popover Triggers -->
<div id="viewRig" class="glass">
  <canvas id="cubeCanvas" width="152" height="152" title="Click face to snap view · Drag to orbit"></canvas>
  <div class="view-col">
    <button class="v-btn" id="btnOrtho" onclick="toggleOrtho()" title="Perspective / Orthographic (Num 5)">Persp</button>
    <button class="v-btn" onclick="frameScene()" title="Frame Scene (/)">Frame</button>
    <button class="v-btn" id="btnShadePop" onclick="toggleTopPop('shadePop')" title="Viewport Shading, MatCap Tint, Curvature &amp; Section Cut">◐ Shade</button>
    <button class="v-btn" id="btnFilePop" onclick="toggleTopPop('filePop')" title="Import STEP &amp; Export STEP / SVG / GLB / STL / OBJ">⤓ File</button>
    <button class="v-btn span2" id="btnInspTog" onclick="toggleInspector()" title="Toggle Inspector Panel (])">Inspector ⟩</button>
  </div>
</div>

<!-- Top-Right Popover 1: Viewport Shading, 3-Mode Curvature, Combs, MatCap Tint & Section Cut -->
<div id="shadePop" class="glass top-pop">
  <div class="sec-hd"><span>Viewport Shading &amp; MatCaps</span><button class="icon-btn" onclick="toggleTopPop(null)">✕</button></div>
  <div class="prop-grid-3">
    <button class="btn btn-primary" data-shader="0">Studio</button>
    <button class="btn" data-shader="7">Ceramic</button>
    <button class="btn" data-shader="8">Chrome</button>
    <button class="btn" data-shader="6" title="Color by exact kernel representation (T)">Rep Type</button>
    <button class="btn" data-shader="1">Zebra</button>
    <button class="btn" data-shader="5">X-Ray</button>
  </div>
  <div class="sec-hd"><span>MatCap Tint</span><span style="font-size:9px;color:var(--muted);">Live Shader</span></div>
  <div class="tint-row" id="tintRow">
    <button class="tint-dot active" data-tint="1,1,1" style="background:#d8e1ee;" title="Neutral Titanium"></button>
    <button class="tint-dot" data-tint="0.82,0.92,1.0" style="background:#7dd3fc;" title="Arctic Steel"></button>
    <button class="tint-dot" data-tint="1.0,0.84,0.68" style="background:#f5b97a;" title="Warm Bronze"></button>
    <button class="tint-dot" data-tint="0.72,0.96,0.82" style="background:#5eead4;" title="Anodized Jade"></button>
    <button class="tint-dot" data-tint="0.96,0.72,0.78" style="background:#fda4af;" title="Clay Rose"></button>
    <button class="tint-dot" data-tint="0.86,0.78,1.0" style="background:#c4b5fd;" title="Studio Violet"></button>
  </div>
  <div class="sec-hd"><span>3-Mode Curvature &amp; Normals</span></div>
  <div class="prop-grid-4">
    <button class="btn" data-shader="3" title="Gaussian Curvature K = κ₁·κ₂">Gauss K</button>
    <button class="btn" data-shader="9" title="Mean Curvature H = ½(κ₁+κ₂)">Mean H</button>
    <button class="btn" data-shader="10" title="Max Principal Curvature max(|κ₁|,|κ₂|)">Max κ</button>
    <button class="btn" data-shader="4" title="World Normal Map">Norm</button>
  </div>
  <div class="sec-hd"><span>Overlays &amp; Analysis</span></div>
  <div class="prop-grid-4">
    <button class="btn btn-primary" id="togEdges">Edges</button>
    <button class="btn" id="togWire">Wire</button>
    <button class="btn btn-primary" id="togCage">CVs</button>
    <button class="btn" id="togCombs" title="Auto-Scale 3D Analytical Curvature Combs">Combs</button>
  </div>
  <div class="sec-hd"><span>Section Cutaway Plane</span><b id="secPosVal" style="color:var(--orange)">Off</b></div>
  <div class="prop-grid-4">
    <button class="btn btn-primary" id="secOff" onclick="setSectionAxis(0)">Off</button>
    <button class="btn" id="secX" onclick="setSectionAxis(1)">X</button>
    <button class="btn" id="secY" onclick="setSectionAxis(2)">Y</button>
    <button class="btn" id="secZ" onclick="setSectionAxis(3)">Z</button>
  </div>
  <div style="display:flex;align-items:center;gap:6px;">
    <input type="range" id="secSlider" min="-6" max="6" step="0.05" value="0" oninput="APP.section.pos=parseFloat(this.value);document.getElementById('secPosVal').textContent=APP.section.pos.toFixed(2);" />
    <button class="ol-mini" onclick="APP.section.sign*=-1;" title="Flip Section Cut Side">⇄</button>
  </div>
</div>

<!-- Top-Right Popover 2: Import / Export (STEP, Hidden-Line 2D .SVG, GLB, STL, OBJ) -->
<div id="filePop" class="glass top-pop" style="width:236px;">
  <div class="sec-hd"><span>Import &amp; CAD Export</span><button class="icon-btn" onclick="toggleTopPop(null)">✕</button></div>
  <button class="btn btn-primary" id="btnImportStep">⤒ Import ISO STEP AP242 (.step)</button>
  <input type="file" id="stepFileInput" accept=".step,.stp" style="display:none" />
  <div class="sec-hd" style="margin-top:2px;"><span>Exact B-Rep &amp; 2D Drawings</span></div>
  <div class="prop-grid">
    <button class="btn btn-teal" id="btnExportStep" onclick="doExport('step')" title="ISO 10303-21 STEP AP242">.STEP</button>
    <button class="btn btn-gold" onclick="doExportSvg()" title="2D Hidden-Line Technical Vector Drawing (.svg)">.SVG 2D</button>
  </div>
  <div class="sec-hd" style="margin-top:2px;"><span>Mesh Formats</span></div>
  <div class="prop-grid-3">
    <button class="btn" onclick="doExport('glb')">.GLB</button>
    <button class="btn" onclick="doExport('stl')">.STL</button>
    <button class="btn" onclick="doExport('obj')">.OBJ</button>
  </div>
</div>

<!-- Collapsible Right Context Inspector / Modal Command Dialog -->
<div id="inspector" class="glass"></div>

<!-- Subtle Status Toast -->
<div id="toast" class="glass">Loading Aether Kernel...</div>

<!-- Single Sleek Contextual Bottom Action Bar / Live Modal Prompt Strip -->
<div id="ctxWrap" class="glass"></div>

<!-- Fuzzy Command Search Palette (F) -->
<div id="cmdPalette" onclick="if(event.target===this)closeCommandPalette()">
  <div class="pal-box glass">
    <input type="text" id="palInput" placeholder="Search 60+ CAD commands (loft, sweep, xnurbs, mirror, array, pipe, cut, svg, combs)..." autocomplete="off" />
    <div id="palList"></div>
  </div>
</div>

<!-- Radial Pie Menu (Shift+Q) -->
<div id="pieOverlay" onclick="if(event.target===this)closePieMenu()">
  <svg id="pieMenu" viewBox="-134 -134 268 268"></svg>
</div>

<!-- Interactive 2D Sketch Modal (World XY OR Sketch-on-Face) -->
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
  assets: [],
  gpuBodies: new Map(),
  selectedIds: [],
  selectMode: 'body',    // 'cv' | 'edge' | 'face' | 'body' | 'all'
  pickedCv: null,        // { bodyId, cvIndex, pt:[x,y,z] }
  pickedFace: null,      // { bodyId, faceIndex }
  pickedEdges: null,     // { bodyId, edgeIndices: [...] }
  createTool: null,
  olTab: 'scene',        // 'scene' | 'assets'
  repFilter: 'all',      // 'all' | 'solid' | 'curve' | 'nurbs' | 'subd' | 'polygon'
  searchQuery: '',
  collapsedGroups: new Set(),
  olCollapsed: false,
  inspCollapsed: false,
  openPop: null,
  tangentProp: true,
  shaderMode: 0,         // 0=Studio, 1=Zebra, 3=Gauss K, 4=Norm, 5=XRay, 6=Rep, 7=Ceramic, 8=Chrome, 9=Mean H, 10=Max κ
  matTint: [1.0, 1.0, 1.0],
  showEdges: true,
  showWire: false,
  showCage: true,
  showCombs: false,
  ortho: false,
  section: { axis: 0, pos: 0.0, sign: 1.0 },
  cplane: null,          // null = World XY, or { origin:[x,y,z], u:[..], v:[..], n:[..], label:'' }
  modal: null,           // { kind, ids, axis, value, vec, ... }
  failFlash: null,
  canUndo: false,
  canRedo: false,
  lastMvp: null,
  lastMouse: { x: window.innerWidth * 0.5, y: window.innerHeight * 0.48 },
};

let cam = { yaw: 0.72, pitch: 0.48, dist: 14.5, target: [0, 0, 1.1] };

function repCss(rep) {
  const [r, g, b] = (rep && rep.rgb) ? rep.rgb : [0.22, 0.74, 0.97];
  const R = Math.round(r * 255), G = Math.round(g * 255), B = Math.round(b * 255);
  return { solid: `rgb(${R},${G},${B})`, bg: `rgba(${R},${G},${B},0.15)`, border: `rgba(${R},${G},${B},0.46)` };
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
      btn.title = 'Selected representation exports to .SVG, .GLB, .STL, or .OBJ';
      return;
    }
  }
  btn.disabled = false;
  btn.title = 'Export exact ISO 10303-21 STEP AP242';
}

// ===================== Layout Collapsing & Top Popovers =====================
function toggleOutliner() {
  APP.olCollapsed = !APP.olCollapsed;
  document.getElementById('outliner').classList.toggle('collapsed', APP.olCollapsed);
  document.getElementById('olReopenBtn').classList.toggle('show', APP.olCollapsed);
}
function toggleInspector(forceOpen) {
  APP.inspCollapsed = forceOpen === true ? false : !APP.inspCollapsed;
  document.getElementById('inspector').classList.toggle('collapsed', APP.inspCollapsed);
  document.getElementById('btnInspTog').textContent = APP.inspCollapsed ? '⟨ Inspector' : 'Inspector ⟩';
}
function toggleTopPop(id) {
  APP.openPop = (id && APP.openPop !== id) ? id : null;
  ['shadePop', 'filePop'].forEach(p => document.getElementById(p).classList.toggle('open', APP.openPop === p));
  document.getElementById('btnShadePop').classList.toggle('active', APP.openPop === 'shadePop');
  document.getElementById('btnFilePop').classList.toggle('active', APP.openPop === 'filePop');
  if (APP.openPop === 'shadePop') updateSectionUi();
}
function setOutlinerTab(tab) {
  APP.olTab = tab;
  document.getElementById('tabScene').classList.toggle('active', tab === 'scene');
  document.getElementById('tabAssets').classList.toggle('active', tab === 'assets');
  document.getElementById('olScenePane').style.display = tab === 'scene' ? 'flex' : 'none';
  document.getElementById('olAssetsPane').style.display = tab === 'assets' ? 'flex' : 'none';
  if (tab === 'assets') renderAssetsList();
}

// ===================== Temporary Construction Plane (Space) =====================
function toggleConstructionPlane() {
  if (APP.cplane && !APP.pickedFace) {
    APP.cplane = null;
    document.getElementById('cplaneBtn').classList.remove('act-cp');
    setToast('Construction Plane reset to World XY');
    return;
  }
  if (APP.pickedFace) {
    const b = APP.bodies.find(x => x.id === APP.pickedFace.bodyId);
    const fm = b && b.faces ? b.faces.find(f => f.i === APP.pickedFace.faceIndex) : null;
    if (fm) {
      const n = fm.n.slice();
      const ref = Math.abs(n[0]) < 0.9 ? [1,0,0] : [0,1,0];
      let ux = ref[1]*n[2]-ref[2]*n[1], uy = ref[2]*n[0]-ref[0]*n[2], uz = ref[0]*n[1]-ref[1]*n[0];
      const ul = Math.hypot(ux,uy,uz) || 1; ux/=ul; uy/=ul; uz/=ul;
      const vx = n[1]*uz-n[2]*uy, vy = n[2]*ux-n[0]*uz, vz = n[0]*uy-n[1]*ux;
      APP.cplane = { origin: fm.c.slice(), u: [ux,uy,uz], v: [vx,vy,vz], n, label: `Face #${fm.i}` };
      document.getElementById('cplaneBtn').classList.add('act-cp');
      setToast(`Construction Plane aligned to Face #${fm.i} (press Space to reset — new curves spawn on this plane!)`);
      return;
    }
  }
  if (APP.selectedIds.length === 1) {
    const b = APP.bodies.find(x => x.id === APP.selectedIds[0]);
    if (b) {
      const c = [(b.aabb[0]+b.aabb[3])*0.5, (b.aabb[1]+b.aabb[4])*0.5, b.aabb[5]];
      APP.cplane = { origin: c, u: [1,0,0], v: [0,1,0], n: [0,0,1], label: `${b.name} Top` };
      document.getElementById('cplaneBtn').classList.add('act-cp');
      setToast(`Construction Plane placed on top of ${b.name} (Z=${c[2].toFixed(2)})`);
      return;
    }
  }
  // Toggle elevated XZ reference plane when nothing selected
  APP.cplane = APP.cplane ? null : { origin: [0,0,1.5], u: [1,0,0], v: [0,0,1], n: [0,-1,0], label: 'Front XZ' };
  document.getElementById('cplaneBtn').classList.toggle('act-cp', !!APP.cplane);
  setToast(APP.cplane ? 'Construction Plane set to Front XZ (press Space to reset)' : 'Construction Plane reset to World XY');
}
function cplanePayload() {
  if (!APP.cplane) return {};
  const c = APP.cplane;
  return { ox:c.origin[0], oy:c.origin[1], oz:c.origin[2], ux:c.u[0], uy:c.u[1], uz:c.u[2], vx:c.v[0], vy:c.v[1], vz:c.v[2], nx:c.n[0], ny:c.n[1], nz:c.n[2] };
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
      method: 'POST', headers: { 'Content-Type': 'application/json' }, body: JSON.stringify(payload)
    });
    const data = await r.json();
    if (!data.ok) {
      setToast(data.error || 'Operation failed', true);
      if (data.failed_body && ((data.failed_edges && data.failed_edges.length) || data.failed_face !== undefined)) {
        APP.failFlash = { bodyId: data.failed_body, edges: data.failed_edges || [], face: data.failed_face !== undefined ? data.failed_face : null, until: performance.now() + 1850 };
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
  APP.assets = data.assets || [];
  APP.canUndo = !!data.can_undo;
  APP.canRedo = !!data.can_redo;
  document.getElementById('msPill').textContent = (data.ms || 0).toFixed(1) + ' ms';
  if (data.message) setToast(data.message, false);

  const liveIds = new Set(APP.bodies.map(b => b.id));
  APP.selectedIds = APP.selectedIds.filter(id => liveIds.has(id));
  if (APP.pickedFace && !liveIds.has(APP.pickedFace.bodyId)) APP.pickedFace = null;
  if (APP.pickedEdges && !liveIds.has(APP.pickedEdges.bodyId)) APP.pickedEdges = null;
  if (APP.pickedCv && !liveIds.has(APP.pickedCv.bodyId)) APP.pickedCv = null;
  // Refresh pickedCv coordinates after live CV edits!
  if (APP.pickedCv) {
    rebuildAllGpuBuffers();
    const g = APP.gpuBodies.get(APP.pickedCv.bodyId);
    if (g && APP.pickedCv.cvIndex < g.cvCount) {
      const i = APP.pickedCv.cvIndex * 3;
      APP.pickedCv.pt = [g.cvs[i], g.cvs[i+1], g.cvs[i+2]];
    } else {
      APP.pickedCv = null;
    }
  } else {
    rebuildAllGpuBuffers();
  }
  if (reframe) frameScene();
  syncSectionBounds();
  renderOutliner();
  if (APP.olTab === 'assets') renderAssetsList();
  renderInspector();
  renderContextBar();
}

// ===================== Outliner (Scene Tree + Assets Library) =====================
function renderAssetsList() {
  document.getElementById('assetCount').textContent = APP.assets.length;
  const el = document.getElementById('assetList');
  if (!APP.assets.length) {
    el.innerHTML = `<div style="font-size:11px;color:var(--muted);padding:6px;">No assets available.</div>`;
    return;
  }
  el.innerHTML = APP.assets.map(a => {
    const enc = a.key.replace(/'/g, "\\'");
    const delBtn = a.builtin ? '' : `<button class="icon-btn" title="Remove Asset" onclick="event.stopPropagation();runCmd({op:'delete_asset',key:'${enc}'})">✕</button>`;
    return `<div class="asset-row" style="border-left-color:#2dd4bf;" onclick="spawnAsset('${enc}')">
      <span class="b-name"><b>${a.name}</b> <span style="color:var(--muted);font-size:9.5px;">· ${a.cat}</span></span>
      <span class="rep-pill" style="color:#7dd3fc;background:rgba(56,189,248,0.14);border-color:rgba(56,189,248,0.38);">${a.pill}</span>
      ${delBtn}
    </div>`;
  }).join('');
}
async function spawnAsset(key) {
  const pos = APP.cplane ? { x: APP.cplane.origin[0], y: APP.cplane.origin[1], z: APP.cplane.origin[2] } : { x: 0, y: 0, z: 0 };
  const d = await runCmd(Object.assign({ op: 'spawn_asset', key }, pos));
  if (d && d.bodies.length) selectBody(d.bodies[d.bodies.length - 1].id, false);
}
async function saveSelectedAsAsset() {
  if (APP.selectedIds.length !== 1) { setToast('Select 1 body to save into Assets Library', true); return; }
  await runCmd({ op: 'save_asset', id: APP.selectedIds[0], category: 'User' });
  setOutlinerTab('assets');
}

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
    <button class="icon-btn ${b.locked?'locked-on':''}" title="${b.locked?'Unlock':'Lock'}" onclick="event.stopPropagation();runCmd({op:'set_locked',id:${b.id},locked:${!b.locked}})">${b.locked?'🔒':'🔓'}</button>
    <button class="icon-btn" title="Hide / Show (H)" onclick="event.stopPropagation();runCmd({op:'set_visible',id:${b.id},visible:${!b.visible}})">${b.visible?'👁':'○'}</button>
    <button class="icon-btn" title="Delete (X)" onclick="event.stopPropagation();runCmd({op:'delete',id:${b.id}})">✕</button>
  </div>`;
}

function renderOutliner() {
  const counts = {
    all: APP.bodies.length,
    solid: APP.bodies.filter(b => repMatchesFilter(b, 'solid')).length,
    curve: APP.bodies.filter(b => repMatchesFilter(b, 'curve')).length,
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
    ['curve', 'Curve', 'rgb(41,219,230)', counts.curve],
    ['nurbs', 'NURBS', 'rgb(166,140,250)', counts.nurbs],
    ['subd', 'SubD', 'rgb(250,191,36)', counts.subd],
    ['polygon', 'Poly', 'rgb(250,112,133)', counts.polygon],
  ];
  document.getElementById('repFilterBar').innerHTML = filters.map(([key, label, dot, cnt]) => {
    const dotHtml = dot ? `<span class="rf-dot" style="background:${dot};"></span>` : '';
    const dim = cnt === 0 && key !== 'all' ? 'opacity:0.42;' : '';
    return `<button class="rf-chip ${APP.repFilter===key?'active':''}" style="${dim}" onclick="APP.repFilter='${key}';renderOutliner();">${dotHtml}${label} <span>${cnt}</span></button>`;
  }).join('');

  const list = document.getElementById('bodyList');
  if (!shown.length) {
    list.innerHTML = `<div style="font-size:11px;color:var(--muted);padding:6px 4px;">No items match filter — create geometry from the left rail or Assets tab.</div>`;
    updateExportButtons();
    return;
  }
  const groups = new Map(), ungrouped = [];
  for (const b of shown) {
    if (b.group) { if (!groups.has(b.group)) groups.set(b.group, []); groups.get(b.group).push(b); }
    else ungrouped.push(b);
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
    if (!collapsed) html += `<div class="grp-children">${members.map(renderBodyRowHtml).join('')}</div>`;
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
  APP.pickedFace = null; APP.pickedEdges = null; APP.pickedCv = null;
  renderOutliner(); renderInspector(); renderContextBar();
}
function doGroupSelected() { if (!APP.selectedIds.length) { setToast('Select 1+ bodies first (Ctrl+G)', true); return; } runCmd({ op: 'group', ids: APP.selectedIds }); }
function doUngroupSelected() { if (APP.selectedIds.length) runCmd({ op: 'ungroup', ids: APP.selectedIds }); }
function doHideSelected() { if (APP.selectedIds.length) runCmd({ op: 'hide_selected', ids: APP.selectedIds }); }
function doIsolateSelected() { if (!APP.selectedIds.length) { runCmd({ op: 'show_all' }); return; } runCmd({ op: 'isolate', ids: APP.selectedIds }); }

function selectedCurves() {
  return APP.selectedIds.map(id => APP.bodies.find(b => b.id === id)).filter(b => b && b.rep && b.rep.cat === 'curve');
}

// ===================== Single Sleek Bottom Contextual Bar / Modal Prompt =====================
function renderContextBar() {
  const el = document.getElementById('ctxWrap');
  if (APP.modal) {
    el.classList.add('prompt-mode');
    const m = APP.modal;
    let label = '', valStr = '', keys = '';
    if (m.kind === 'move' || m.kind === 'move_cv') {
      label = m.kind === 'move_cv' ? `DRAG CV #${m.cvIndex} (G)` : 'MOVE (G)';
      valStr = `${m.axis} · Δ (${m.vec.map(v=>v.toFixed(2)).join(', ')})`;
      keys = `<b>X/Y/Z</b> Axis · <b>⇧X/Y/Z</b> Plane · <b>Tab</b> Type · <b>RMB / Enter</b> OK · <b>Esc</b> Cancel`;
    } else if (m.kind === 'rotate') {
      label = 'ROTATE (R)';
      valStr = `${m.axis} · ${(m.value >= 0 ? '+' : '') + m.value.toFixed(1)}°`;
      keys = `<b>X/Y/Z</b> Axis · <b>Shift</b> 1° Snap · <b>Tab</b> Type · <b>RMB / Enter</b> OK · <b>Esc</b> Cancel`;
    } else if (m.kind === 'scale') {
      label = 'SCALE (S)';
      valStr = `${m.axis} · ${m.value.toFixed(2)}×`;
      keys = `<b>X/Y/Z</b> Axis · <b>Tab</b> Type · <b>RMB / Enter</b> OK · <b>Esc</b> Cancel`;
    } else if (m.kind === 'bevel') {
      const isFil = m.value >= 0;
      label = isFil ? 'FILLET (B+)' : 'CHAMFER (B−)';
      valStr = isFil ? `R = ${Math.abs(m.value).toFixed(2)} (${m.segments} segs)` : `d = ${Math.abs(m.value).toFixed(2)}`;
      keys = `Drag <b>+ Fillet / − Chamfer</b> · <b>D</b> Segs · <b>Tab</b> Type · <b>RMB / Enter</b> OK · <b>Esc</b> Cancel`;
    } else if (m.kind === 'push_pull') {
      label = `PUSH / PULL FACE #${m.faceIndex}`;
      valStr = `${m.value >= 0 ? '+' : ''}${m.value.toFixed(2)}`;
      keys = `Drag Normal · <b>Tab</b> Type · <b>RMB / Enter</b> OK · <b>Esc</b> Cancel`;
    } else if (m.kind === 'shell') {
      label = `SHELL HOLLOW (Face #${m.faceIndex})`;
      valStr = `t = ${m.value.toFixed(2)}`;
      keys = `Drag Thickness · <b>Tab</b> Type · <b>RMB / Enter</b> OK · <b>Esc</b> Cancel`;
    } else if (m.kind === 'extrude_curve') {
      label = `EXTRUDE CURVE (E)`;
      valStr = `depth = ${m.value.toFixed(2)}`;
      keys = `Drag Depth · <b>Tab</b> Type · <b>RMB / Enter</b> OK · <b>Esc</b> Cancel`;
    } else if (m.kind === 'pipe') {
      label = `PIPE ALONG CURVE (P)`;
      valStr = `R = ${m.value.toFixed(2)}`;
      keys = `Drag Radius · <b>Tab</b> Type · <b>RMB / Enter</b> OK · <b>Esc</b> Cancel`;
    } else if (m.kind === 'offset_curve') {
      label = `OFFSET CURVE (O)`;
      valStr = `${m.value >= 0 ? '+' : ''}${m.value.toFixed(2)}`;
      keys = `Drag Offset · <b>Tab</b> Type · <b>RMB / Enter</b> OK · <b>Esc</b> Cancel`;
    }
    el.innerHTML = `<span class="prompt-tag">${label}</span><span class="prompt-val">${valStr}</span><span class="prompt-keys">${keys}</span>`;
    return;
  }

  el.classList.remove('prompt-mode');
  const undoHtml = `
    <button class="ctx-btn" ${APP.canUndo?'':'disabled'} onclick="runCmd({op:'undo'})" title="Undo (Ctrl+Z)">↶</button>
    <button class="ctx-btn" ${APP.canRedo?'':'disabled'} onclick="runCmd({op:'redo'})" title="Redo (Ctrl+Y)">↷</button>
    <div class="dock-sep"></div>`;

  const curves = selectedCurves();
  if (APP.pickedEdges && APP.pickedEdges.edgeIndices.length > 0) {
    const bid = APP.pickedEdges.bodyId;
    el.innerHTML = undoHtml + `
      <button class="ctx-btn hi-gold" onclick="startModalBevel()">Fillet / Chamfer <kbd>B</kbd></button>
      <button class="ctx-btn" onclick="expandPickedTangentChains(${bid})">Tangent Chain</button>
      <button class="ctx-btn" onclick="selectAllConvexEdges(${bid})">All Convex</button>
      <button class="ctx-btn" onclick="convertSelection('body')">Parent Body <kbd>^4</kbd></button>`;
  } else if (APP.pickedFace) {
    const { bodyId, faceIndex } = APP.pickedFace;
    el.innerHTML = undoHtml + `
      <button class="ctx-btn hi-org" onclick="startModalPushPull()">Push / Pull <kbd>E</kbd></button>
      <button class="ctx-btn hi-org" onclick="startModalShell()">Shell <kbd>O</kbd></button>
      <button class="ctx-btn hi-gold" onclick="openSketchOnFace(${bodyId},${faceIndex})">Sketch <kbd>K</kbd></button>
      <button class="ctx-btn hi-teal" onclick="toggleConstructionPlane()">Align CPlane <kbd>␣</kbd></button>
      <button class="ctx-btn" onclick="convertSelection('edge')">Edges <kbd>^2</kbd></button>`;
  } else if (APP.pickedCv) {
    el.innerHTML = undoHtml + `
      <button class="ctx-btn hi" onclick="startModalMoveCv()">Drag CV in 3D <kbd>G</kbd></button>
      <button class="ctx-btn" onclick="toggleCombs()">Combs</button>
      <button class="ctx-btn" onclick="convertSelection('body')">Parent Body <kbd>^4</kbd></button>`;
  } else if (curves.length >= 2) {
    el.innerHTML = undoHtml + `
      <button class="ctx-btn hi" onclick="runCmd({op:'loft',ids:APP.selectedIds})">Loft (${curves.length}) <kbd>L</kbd></button>
      <button class="ctx-btn hi-teal" onclick="runCmd({op:'sweep',ids:APP.selectedIds})">${curves.length>=3?'2-Rail':'1-Rail'} Sweep <kbd>⇧P</kbd></button>
      ${curves.length === 2 ? `<button class="ctx-btn" onclick="runCmd({op:'bridge_curves',ids:APP.selectedIds})">Bridge G1</button>` : ''}
      ${curves.length === 4 ? `<button class="ctx-btn hi-gold" onclick="runCmd({op:'square_patch',ids:APP.selectedIds})">Square Patch</button>` : ''}
      <button class="ctx-btn" onclick="startModalTransform('move')">Move <kbd>G</kbd></button>`;
  } else if (curves.length === 1 && APP.selectedIds.length === 1) {
    const c = curves[0];
    el.innerHTML = undoHtml + `
      ${c.closed ? `<button class="ctx-btn hi-org" onclick="startModalExtrudeCurve(${c.id})">Extrude Solid <kbd>E</kbd></button>` : ''}
      <button class="ctx-btn hi-teal" onclick="startModalPipe(${c.id})">Pipe <kbd>P</kbd></button>
      <button class="ctx-btn" onclick="startModalOffsetCurve(${c.id})">Offset <kbd>O</kbd></button>
      <button class="ctx-btn hi" onclick="setSelectMode('cv')">Edit CVs <kbd>1</kbd></button>
      <button class="ctx-btn" onclick="toggleCombs()">Combs</button>
      <button class="ctx-btn" onclick="startModalTransform('move')">Move <kbd>G</kbd></button>`;
  } else if (APP.selectedIds.length === 2) {
    const hasCurve = curves.length === 1;
    el.innerHTML = undoHtml + (hasCurve ? `
      <button class="ctx-btn hi-teal" onclick="runCmd({op:'array_curve',ids:APP.selectedIds,count:5})">Array Along Curve</button>
      <button class="ctx-btn" onclick="startModalTransform('move')">Move <kbd>G</kbd></button>` : `
      <button class="ctx-btn hi-org" onclick="doBoolean('difference')">Cut A\\B <kbd>Q</kbd></button>
      <button class="ctx-btn hi" onclick="doBoolean('union')">Union A∪B</button>
      <button class="ctx-btn" onclick="doBoolean('intersection')">Intersect A∩B</button>
      <button class="ctx-btn" onclick="runCmd({op:'join_bodies',ids:APP.selectedIds})">Join</button>
      <button class="ctx-btn" onclick="APP.selectedIds.reverse();renderOutliner();renderInspector();">⇄ Swap</button>`);
  } else if (APP.selectedIds.length >= 1) {
    const b = APP.bodies.find(x => x.id === APP.selectedIds[0]);
    const isSolid = b && b.badge === 'B-Rep';
    const isSurf = b && (b.badge === 'NURBS' || b.badge === 'Class-A');
    el.innerHTML = undoHtml + `
      <button class="ctx-btn hi" onclick="startModalTransform('move')">Move <kbd>G</kbd></button>
      <button class="ctx-btn" onclick="startModalTransform('rotate')">Rotate <kbd>R</kbd></button>
      <button class="ctx-btn" onclick="startModalTransform('scale')">Scale <kbd>S</kbd></button>
      <button class="ctx-btn hi-teal" onclick="openToolPanel('mirror')">Mirror <kbd>Alt+X</kbd></button>
      <button class="ctx-btn" onclick="openToolPanel('array')">Array</button>
      ${isSolid ? `<button class="ctx-btn hi-org" onclick="openToolPanel('plane_cut')">Cut <kbd>C</kbd></button>` : ''}
      ${isSurf ? `<button class="ctx-btn hi-org" onclick="openToolPanel('thicken')">Thicken</button>` : ''}
      <button class="ctx-btn" onclick="runCmd({op:'duplicate',ids:APP.selectedIds})">Dup <kbd>⇧D</kbd></button>
      <button class="ctx-btn" onclick="runCmd({op:'delete',ids:APP.selectedIds})">Del <kbd>X</kbd></button>`;
  } else {
    el.innerHTML = undoHtml + `
      <button class="ctx-btn hi" onclick="openWorldSketchModal()">2D Sketch <kbd>K</kbd></button>
      <button class="ctx-btn hi-teal" onclick="openToolPanel('curve_spline')">3D Spline</button>
      <button class="ctx-btn" onclick="openToolPanel('box')">Box</button>
      <button class="ctx-btn" onclick="openToolPanel('xnurbs')">xNURBS</button>
      <button class="ctx-btn hi-gold" onclick="openCommandPalette()">Commands <kbd>F</kbd></button>
      <button class="ctx-btn" onclick="openPieMenu(window.innerWidth*0.5,window.innerHeight*0.46)">Pie <kbd>⇧Q</kbd></button>`;
  }
}

// ===================== Modal Direct-Modeling Command Engine =====================
function openToolPanel(tool) {
  cancelModal(true);
  APP.createTool = tool;
  toggleInspector(true);
  renderInspector();
}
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
  if (kind === 'move' && APP.pickedCv) { startModalMoveCv(); return; }
  if (!APP.selectedIds.length) { setToast('Select a body first', true); return; }
  APP.createTool = null;
  const ids = APP.selectedIds.slice();
  APP.modal = {
    kind, ids, pivot: computeSelectionPivot(ids),
    axis: kind === 'rotate' ? 'Z' : (kind === 'scale' ? 'XYZ' : 'FREE'),
    value: kind === 'scale' ? 1.0 : 0.0, vec: [0, 0, 0],
    startX: APP.lastMouse.x, startY: APP.lastMouse.y,
  };
  canvas.style.cursor = 'ew-resize';
  toggleInspector(true); renderInspector(); renderContextBar();
}
function startModalMoveCv() {
  if (!APP.pickedCv) { setToast('Click a control vertex in CV Mode (1) first', true); return; }
  APP.createTool = null;
  APP.modal = {
    kind: 'move_cv', bodyId: APP.pickedCv.bodyId, cvIndex: APP.pickedCv.cvIndex,
    pivot: APP.pickedCv.pt.slice(), axis: 'FREE', value: 0.0, vec: [0, 0, 0],
    startX: APP.lastMouse.x, startY: APP.lastMouse.y,
  };
  canvas.style.cursor = 'move';
  toggleInspector(true); renderInspector(); renderContextBar();
}
function startModalBevel() {
  if (!APP.pickedEdges || !APP.pickedEdges.edgeIndices.length) { setToast('Select sharp edges in Edge Mode (2) first', true); return; }
  APP.createTool = null;
  APP.modal = { kind: 'bevel', bodyId: APP.pickedEdges.bodyId, edges: APP.pickedEdges.edgeIndices.slice(), value: 0.25, segments: 10, startX: APP.lastMouse.x, startY: APP.lastMouse.y };
  canvas.style.cursor = 'ew-resize'; toggleInspector(true); renderInspector(); renderContextBar();
}
function startModalPushPull() {
  if (!APP.pickedFace) { setToast('Click a planar face in Face Mode (3) first', true); return; }
  const b = APP.bodies.find(x => x.id === APP.pickedFace.bodyId);
  const fm = b && b.faces ? b.faces.find(f => f.i === APP.pickedFace.faceIndex) : null;
  if (!b || !fm) return;
  APP.createTool = null;
  APP.modal = { kind: 'push_pull', bodyId: b.id, faceIndex: fm.i, normal: fm.n, origin: fm.c, value: 0.50, startX: APP.lastMouse.x, startY: APP.lastMouse.y };
  canvas.style.cursor = 'ns-resize'; toggleInspector(true); renderInspector(); renderContextBar();
}
function startModalShell() {
  if (!APP.pickedFace) { setToast('Click an opening face in Face Mode (3) first', true); return; }
  APP.createTool = null;
  APP.modal = { kind: 'shell', bodyId: APP.pickedFace.bodyId, faceIndex: APP.pickedFace.faceIndex, value: 0.30, startX: APP.lastMouse.x, startY: APP.lastMouse.y };
  canvas.style.cursor = 'ew-resize'; toggleInspector(true); renderInspector(); renderContextBar();
}
function startModalExtrudeCurve(id) {
  APP.createTool = null;
  APP.modal = { kind: 'extrude_curve', bodyId: id, value: 2.0, draft: 0.0, startX: APP.lastMouse.x, startY: APP.lastMouse.y };
  canvas.style.cursor = 'ns-resize'; toggleInspector(true); renderInspector(); renderContextBar();
}
function startModalPipe(id) {
  APP.createTool = null;
  APP.modal = { kind: 'pipe', bodyId: id, value: 0.35, startX: APP.lastMouse.x, startY: APP.lastMouse.y };
  canvas.style.cursor = 'ew-resize'; toggleInspector(true); renderInspector(); renderContextBar();
}
function startModalOffsetCurve(id) {
  APP.createTool = null;
  APP.modal = { kind: 'offset_curve', bodyId: id, value: 0.40, startX: APP.lastMouse.x, startY: APP.lastMouse.y };
  canvas.style.cursor = 'ew-resize'; toggleInspector(true); renderInspector(); renderContextBar();
}

function setModalAxis(axis) {
  if (!APP.modal) return;
  APP.modal.axis = axis;
  if (APP.modal.kind === 'move' || APP.modal.kind === 'move_cv') {
    const v = APP.modal.value;
    APP.modal.vec = axis === 'X' ? [v,0,0] : axis === 'Y' ? [0,v,0] : axis === 'Z' ? [0,0,v] : [0,0,0];
  }
  renderInspector(); renderContextBar();
}
function setModalNumericValue(val) {
  const m = APP.modal;
  if (!m || Number.isNaN(val)) return;
  m.value = val;
  if (m.kind === 'move' || m.kind === 'move_cv') {
    if (m.axis === 'X') m.vec = [val, 0, 0];
    else if (m.axis === 'Y') m.vec = [0, val, 0];
    else if (m.axis === 'Z') m.vec = [0, 0, val];
    else m.vec = [val, 0, 0];
  }
  renderContextBar();
}
function cancelModal(silent=false) {
  if (!APP.modal) return;
  APP.modal = null; canvas.style.cursor = 'default';
  if (!silent) setToast('Cancelled');
  renderInspector(); renderContextBar();
}
async function confirmModal() {
  const m = APP.modal;
  if (!m) return;
  APP.modal = null; canvas.style.cursor = 'default';
  renderInspector(); renderContextBar();

  if (m.kind === 'move') {
    if (Math.hypot(m.vec[0], m.vec[1], m.vec[2]) >= 1e-4) await runCmd({ op: 'translate', ids: m.ids, dx: m.vec[0], dy: m.vec[1], dz: m.vec[2] });
  } else if (m.kind === 'move_cv') {
    if (Math.hypot(m.vec[0], m.vec[1], m.vec[2]) >= 1e-4) await runCmd({ op: 'move_cv', id: m.bodyId, cv_index: m.cvIndex, dx: m.vec[0], dy: m.vec[1], dz: m.vec[2] });
  } else if (m.kind === 'rotate') {
    if (Math.abs(m.value) >= 0.05) await runCmd({ op: 'rotate', ids: m.ids, axis: m.axis.toLowerCase(), deg: m.value });
  } else if (m.kind === 'scale') {
    const s = Math.max(0.05, Math.min(20, m.value));
    if (Math.abs(s - 1.0) >= 1e-3) {
      await runCmd({ op: 'scale', ids: m.ids, sx: (m.axis==='XYZ'||m.axis==='X')?s:1, sy: (m.axis==='XYZ'||m.axis==='Y')?s:1, sz: (m.axis==='XYZ'||m.axis==='Z')?s:1 });
    }
  } else if (m.kind === 'bevel') {
    const mag = Math.abs(m.value);
    if (mag >= 0.02) {
      const cmd = m.value >= 0
        ? { op: 'fillet_edges', id: m.bodyId, edges: m.edges, radius: mag, segments: m.segments }
        : { op: 'chamfer_edges', id: m.bodyId, edges: m.edges, distance: mag };
      const d = await runCmd(cmd);
      if (d) { APP.pickedEdges = null; renderInspector(); renderContextBar(); }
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
  } else if (m.kind === 'extrude_curve') {
    const d = await runCmd({ op: 'extrude_curve', id: m.bodyId, depth: Math.max(0.1, m.value), draft_deg: m.draft || 0 });
    if (d && d.bodies.length) selectBody(d.bodies[d.bodies.length - 1].id, false);
  } else if (m.kind === 'pipe') {
    const d = await runCmd({ op: 'pipe', id: m.bodyId, radius: Math.max(0.05, m.value) });
    if (d && d.bodies.length) selectBody(d.bodies[d.bodies.length - 1].id, false);
  } else if (m.kind === 'offset_curve') {
    if (Math.abs(m.value) >= 0.01) {
      const d = await runCmd({ op: 'offset_curve', id: m.bodyId, distance: m.value });
      if (d && d.bodies.length) selectBody(d.bodies[d.bodies.length - 1].id, false);
    }
  }
}

// ===================== Selection Modes & Domain Conversion =====================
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
    cv: 'CV Mode (1): Click any Curve, NURBS, Class-A, xNURBS or SubD control vertex → press G to drag live in 3D!',
    edge: 'Edge Mode (2): Click sharp edge (Tangent Propagation ON) → press B to drag Fillet (+) or Chamfer (−)',
    face: 'Face Mode (3): Click planar face → Push/Pull (E), Shell (O), Sketch (K), or Align Construction Plane (Space)',
    body: 'Body Mode (4): Move (G), Rotate (R), Scale (S), Mirror (Alt+X), Boolean (Q), Loft Curves (L), Pipe (P)',
    all: 'Smart All Mode (5): Auto-picks sharp Edges, 3D Curves, Faces & Bodies',
  };
  setToast(msgs[mode] || '');
  renderInspector(); renderContextBar();
}
function convertSelection(targetMode) {
  if (targetMode === 'edge') {
    if (APP.pickedFace) {
      const b = APP.bodies.find(x => x.id === APP.pickedFace.bodyId);
      const fm = b && b.faces ? b.faces.find(f => f.i === APP.pickedFace.faceIndex) : null;
      if (b && fm && fm.e && fm.e.length) {
        APP.pickedFace = null; APP.pickedEdges = { bodyId: b.id, edgeIndices: fm.e.slice() };
        setSelectMode('edge'); setToast(`Converted Face #${fm.i} → ${fm.e.length} boundary edge(s)`); return;
      }
    }
    if (APP.selectedIds.length === 1) {
      const b = APP.bodies.find(x => x.id === APP.selectedIds[0]);
      if (b && b.pick_edges && b.pick_edges.length) {
        APP.pickedFace = null; APP.pickedEdges = { bodyId: b.id, edgeIndices: b.pick_edges.map(e => e.i) };
        setSelectMode('edge'); setToast(`Converted Body → ${b.pick_edges.length} sharp edges`); return;
      }
    }
  } else if (targetMode === 'body') {
    const bid = (APP.pickedEdges && APP.pickedEdges.bodyId) || (APP.pickedFace && APP.pickedFace.bodyId) || (APP.pickedCv && APP.pickedCv.bodyId) || APP.selectedIds[0];
    if (bid) { APP.selectedIds = [bid]; setSelectMode('body'); renderOutliner(); return; }
  }
  setSelectMode(targetMode);
}

// ===================== Context Inspector / Floating Command Dialog =====================
function renderInspector() {
  updateExportButtons();
  const el = document.getElementById('inspector');

  // 0. Active Modal Command Dialog
  if (APP.modal) {
    el.classList.add('modal-active');
    const m = APP.modal;
    let bodyHtml = '';
    if (m.kind === 'move' || m.kind === 'move_cv') {
      bodyHtml = `
        <div class="sec-hd"><span>${m.kind==='move_cv' ? `Live 3D CV #${m.cvIndex} Drag` : 'Move Command'} (G)</span><span style="color:var(--accent)">${m.axis}</span></div>
        <div class="prop-grid-4">
          ${['FREE','X','Y','Z'].map(a => `<button class="btn ${m.axis===a?'btn-primary':''}" onclick="setModalAxis('${a}')">${a}</button>`).join('')}
        </div>
        <div class="field"><label>Distance (Tab to type)</label>
          <input type="number" id="modalNum" step="0.05" value="${m.value.toFixed(2)}" oninput="setModalNumericValue(parseFloat(this.value))" onkeydown="if(event.key==='Enter')confirmModal();if(event.key==='Escape')cancelModal();" />
        </div>
        <div class="metric"><div class="metric-k">Live Offset (dX, dY, dZ)</div><div class="metric-v">${m.vec.map(v=>v.toFixed(2)).join(', ')}</div></div>`;
    } else if (m.kind === 'rotate') {
      bodyHtml = `
        <div class="sec-hd"><span>Rotate Command (R)</span><span style="color:var(--accent)">Axis ${m.axis}</span></div>
        <div class="prop-grid-3">${['X','Y','Z'].map(a => `<button class="btn ${m.axis===a?'btn-primary':''}" onclick="setModalAxis('${a}')">${a} Axis</button>`).join('')}</div>
        <div class="field"><label>Angle Degrees (Tab)</label>
          <input type="number" id="modalNum" step="5" value="${m.value.toFixed(1)}" oninput="setModalNumericValue(parseFloat(this.value))" onkeydown="if(event.key==='Enter')confirmModal();if(event.key==='Escape')cancelModal();" />
        </div>
        <div class="prop-grid-3">${[-90, 45, 90].map(a => `<button class="btn" onclick="APP.modal.value=${a};renderInspector();renderContextBar();">${a>0?'+':''}${a}°</button>`).join('')}</div>`;
    } else if (m.kind === 'scale') {
      bodyHtml = `
        <div class="sec-hd"><span>Scale Command (S)</span><span style="color:var(--accent)">${m.axis}</span></div>
        <div class="prop-grid-4">${['XYZ','X','Y','Z'].map(a => `<button class="btn ${m.axis===a?'btn-primary':''}" onclick="setModalAxis('${a}')">${a}</button>`).join('')}</div>
        <div class="field"><label>Scale Factor (Tab)</label>
          <input type="number" id="modalNum" step="0.05" value="${m.value.toFixed(2)}" oninput="setModalNumericValue(parseFloat(this.value))" onkeydown="if(event.key==='Enter')confirmModal();if(event.key==='Escape')cancelModal();" />
        </div>`;
    } else if (m.kind === 'bevel') {
      const isFil = m.value >= 0;
      bodyHtml = `
        <div class="sec-hd"><span>${isFil ? 'Rolling-Ball Fillet' : 'Bevel Chamfer'} (B)</span><span style="color:var(--gold)">${m.edges.length} edge(s)</span></div>
        <div style="font-size:10.2px;color:var(--muted);">Drag right (<b>+</b>) for <b>Fillet</b> or left (<b>−</b>) for <b>Chamfer</b>.</div>
        <div class="field"><label>${isFil ? 'Fillet Radius (+R)' : 'Chamfer Distance (−d)'} (Tab)</label>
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
        <div class="field"><label>Offset (+Pull / −Push) (Tab)</label>
          <input type="number" id="modalNum" step="0.05" value="${m.value.toFixed(2)}" oninput="setModalNumericValue(parseFloat(this.value))" onkeydown="if(event.key==='Enter')confirmModal();if(event.key==='Escape')cancelModal();" />
        </div>`;
    } else if (m.kind === 'shell') {
      bodyHtml = `
        <div class="sec-hd"><span>Shell Hollow (O)</span><span style="color:var(--orange)">Open Face #${m.faceIndex}</span></div>
        <div class="field"><label>Wall Thickness (Tab)</label>
          <input type="number" id="modalNum" step="0.02" min="0.05" value="${m.value.toFixed(2)}" oninput="setModalNumericValue(Math.max(0.05,parseFloat(this.value)||0.1))" onkeydown="if(event.key==='Enter')confirmModal();if(event.key==='Escape')cancelModal();" />
        </div>`;
    } else if (m.kind === 'extrude_curve') {
      bodyHtml = `
        <div class="sec-hd"><span>Extrude Closed Curve (E)</span><span style="color:var(--teal)">B-Rep Solid</span></div>
        <div class="field"><label>Extrude Depth (Tab)</label>
          <input type="number" id="modalNum" step="0.1" min="0.1" value="${m.value.toFixed(2)}" oninput="setModalNumericValue(Math.max(0.1,parseFloat(this.value)||1))" onkeydown="if(event.key==='Enter')confirmModal();if(event.key==='Escape')cancelModal();" />
        </div>
        <div class="field"><label>Draft Angle (°): <b>${(m.draft||0).toFixed(1)}°</b></label>
          <input type="range" min="0" max="15" step="0.5" value="${m.draft||0}" oninput="APP.modal.draft=parseFloat(this.value);renderInspector();" />
        </div>`;
    } else if (m.kind === 'pipe') {
      bodyHtml = `
        <div class="sec-hd"><span>NURBS Pipe Along Curve (P)</span><span style="color:var(--teal)">Bishop RMF</span></div>
        <div class="field"><label>Tube Radius (Tab)</label>
          <input type="number" id="modalNum" step="0.05" min="0.05" value="${m.value.toFixed(2)}" oninput="setModalNumericValue(Math.max(0.05,parseFloat(this.value)||0.2))" onkeydown="if(event.key==='Enter')confirmModal();if(event.key==='Escape')cancelModal();" />
        </div>`;
    } else if (m.kind === 'offset_curve') {
      bodyHtml = `
        <div class="sec-hd"><span>In-Plane Curve Offset (O)</span><span style="color:var(--teal)">NURBS</span></div>
        <div class="field"><label>Offset Distance (Tab)</label>
          <input type="number" id="modalNum" step="0.05" value="${m.value.toFixed(2)}" oninput="setModalNumericValue(parseFloat(this.value)||0)" onkeydown="if(event.key==='Enter')confirmModal();if(event.key==='Escape')cancelModal();" />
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

  // 1. Tool / Creation Dialog Panel
  if (APP.createTool) {
    el.innerHTML = buildCreateToolHtml(APP.createTool);
    return;
  }

  // 2. Multi-Curve Surfacing Context (2+ Curves selected!)
  const selC = selectedCurves();
  if (selC.length >= 2 && selC.length === APP.selectedIds.length) {
    el.innerHTML = `
      <div class="sec-hd"><span>Multi-Curve Surfacing</span><span style="color:var(--teal)">${selC.length} Curves</span></div>
      <div style="font-size:10.5px;color:var(--muted);">Construct exact rational NURBS surfaces directly from your selected 3D curves:</div>
      <button class="btn btn-primary" onclick="runCmd({op:'loft',ids:APP.selectedIds})">≋ NURBS Loft (${selC.length} Sections) (L)</button>
      <button class="btn btn-teal" onclick="runCmd({op:'sweep',ids:APP.selectedIds})">➰ ${selC.length>=3?'2-Rail':'1-Rail Bishop-RMF'} Sweep (⇧P)</button>
      ${selC.length === 2 ? `<button class="btn" onclick="runCmd({op:'bridge_curves',ids:APP.selectedIds,tension:0.45})">⌒ Bridge Endpoints (G1 Smooth)</button>` : ''}
      ${selC.length === 4 ? `<button class="btn btn-gold" onclick="runCmd({op:'square_patch',ids:APP.selectedIds})">⬚ 4-Sided Square Coons Patch</button>` : ''}
      <button class="btn" onclick="APP.selectedIds=[];renderOutliner();renderInspector();renderContextBar();">Clear Selection</button>`;
    return;
  }

  // 3. Two-Body Boolean / Curve-Array Panel
  if (APP.selectedIds.length === 2) {
    const a = APP.bodies.find(b => b.id === APP.selectedIds[0]);
    const b = APP.bodies.find(b => b.id === APP.selectedIds[1]);
    if (a && b) {
      if ((a.rep && a.rep.cat === 'curve') !== (b.rep && b.rep.cat === 'curve')) {
        el.innerHTML = `
          <div class="sec-hd"><span>Curve Path Array</span><span style="color:var(--teal)">Bishop RMF</span></div>
          <div class="metric"><div class="metric-k">Body + Rail Curve</div><div class="metric-v">${a.name} → ${b.name}</div></div>
          <div class="field"><label>Instances along Curve</label><input type="number" id="caCount" value="5" min="2" max="16"/></div>
          <button class="btn btn-primary" onclick="runCmd({op:'array_curve',ids:APP.selectedIds,count:parseInt(document.getElementById('caCount').value,10)})">Place Along 3D Curve</button>`;
        return;
      }
      const isSolid = x => x.rep && (x.rep.cat === 'solid_planar' || x.rep.cat === 'solid_curved');
      const warn = (!isSolid(a) || !isSolid(b))
        ? `<div style="font-size:10px;color:#fca5a5;background:rgba(248,113,113,0.12);border:1px solid rgba(248,113,113,0.34);border-radius:6px;padding:6px 8px;">Booleans require closed Solids; use <b>Join</b> to combine open NURBS/Class-A sheets.</div>`
        : '';
      el.innerHTML = `
        <div class="sec-hd"><span>Boolean / Join (Q)</span><button class="icon-btn" onclick="APP.selectedIds.reverse();renderOutliner();renderInspector();">⇄ Swap</button></div>
        <div class="metric"><div class="metric-k">Target [A] (Cyan)</div><div class="metric-v" style="display:flex;justify-content:space-between;align-items:center;gap:6px;"><span>${a.name}</span>${repPillHtml(a.rep, a.badge)}</div></div>
        <div class="metric"><div class="metric-k">Tool [B] (Orange)</div><div class="metric-v" style="display:flex;justify-content:space-between;align-items:center;gap:6px;"><span>${b.name}</span>${repPillHtml(b.rep, b.badge)}</div></div>
        ${warn}
        <label style="display:flex;gap:6px;align-items:center;font-size:10.8px;cursor:pointer;"><input type="checkbox" id="chkKeepTool" /> Keep Tool Body [B]</label>
        <button class="btn btn-orange" onclick="doBoolean('difference')">Boolean Cut (A \\ B)</button>
        <div class="prop-grid">
          <button class="btn btn-primary" onclick="doBoolean('union')">Union (A ∪ B)</button>
          <button class="btn" onclick="doBoolean('intersection')">Intersect (A ∩ B)</button>
        </div>
        <button class="btn btn-teal" onclick="runCmd({op:'join_bodies',ids:APP.selectedIds})">Join Selected Bodies</button>`;
      return;
    }
  }

  // 4. Picked Control Vertex / Point Inspector (`1` Mode + Live 3D CV Drag `G`)
  if (APP.pickedCv) {
    const body = APP.bodies.find(b => b.id === APP.pickedCv.bodyId);
    if (body) {
      const p = APP.pickedCv.pt;
      const editable = body.rep && (body.rep.cat === 'curve' || body.rep.cat === 'nurbs' || body.rep.cat === 'subd');
      el.innerHTML = `
        <div class="sec-hd"><span>Control Vertex #${APP.pickedCv.cvIndex}</span><span style="color:var(--violet)">Mode 1</span></div>
        <div class="metric"><div class="metric-k">Parent Body</div><div class="metric-v" style="display:flex;justify-content:space-between;align-items:center;gap:6px;"><span>${body.name}</span>${repPillHtml(body.rep, body.badge)}</div></div>
        <div class="prop-grid-3">
          <div class="metric"><div class="metric-k">X</div><div class="metric-v">${p[0].toFixed(3)}</div></div>
          <div class="metric"><div class="metric-k">Y</div><div class="metric-v">${p[1].toFixed(3)}</div></div>
          <div class="metric"><div class="metric-k">Z</div><div class="metric-v">${p[2].toFixed(3)}</div></div>
        </div>
        ${editable
          ? `<button class="btn btn-primary" onclick="startModalMoveCv()">✦ Drag CV Live in 3D (G)</button>
             <div class="prop-grid-3">
               <button class="btn" onclick="runCmd({op:'move_cv',id:${body.id},cv_index:${APP.pickedCv.cvIndex},dx:0,dy:0,dz:0.35})">+Z 0.35</button>
               <button class="btn" onclick="runCmd({op:'move_cv',id:${body.id},cv_index:${APP.pickedCv.cvIndex},dx:0,dy:0,dz:-0.35})">−Z 0.35</button>
               <button class="btn btn-teal" onclick="toggleCombs()">Combs</button>
             </div>`
          : `<div style="font-size:10px;color:var(--muted);">B-Rep vertices are read-only; switch to Face Mode (3) for Push/Pull.</div>`}
        <button class="btn" onclick="convertSelection('body')">Select Parent Body (Ctrl+4)</button>`;
      return;
    }
  }

  // 5. Picked B-Rep Edge(s) Direct-Modeling Panel
  if (APP.pickedEdges && APP.pickedEdges.edgeIndices.length > 0) {
    const body = APP.bodies.find(b => b.id === APP.pickedEdges.bodyId);
    if (body && body.pick_edges && body.pick_edges.length > 0) {
      const idxs = APP.pickedEdges.edgeIndices;
      const first = body.pick_edges.find(e => e.i === idxs[0]);
      const summary = idxs.length === 1 && first ? `Edge #${first.i} (${first.cvx ? 'Convex' : 'Concave'} ${first.ang.toFixed(1)}°)` : `${idxs.length} Edges`;
      el.innerHTML = `
        <div class="sec-hd"><span>Edge Modeling</span><span style="color:var(--gold)">${summary}</span></div>
        <div class="prop-grid">
          <div class="metric"><div class="metric-k">Solid</div><div class="metric-v">${body.name}</div></div>
          <div class="metric"><div class="metric-k">Selection</div><div class="metric-v">${idxs.length === 1 && first ? first.len.toFixed(2)+'u' : idxs.length+' chain'}</div></div>
        </div>
        <button class="btn btn-gold" onclick="startModalBevel()">✦ Drag Fillet (+) / Chamfer (−) (B)</button>
        <label style="display:flex;gap:6px;align-items:center;font-size:10.6px;cursor:pointer;"><input type="checkbox" ${APP.tangentProp?'checked':''} onchange="APP.tangentProp=this.checked;renderInspector();" /> Tangent Propagation (auto-chain)</label>
        <div class="field"><label>Fillet Radius R: <b id="flVal">0.20</b></label><input type="range" id="flRad" min="0.03" max="1.20" step="0.02" value="0.20" oninput="document.getElementById('flVal').textContent=parseFloat(this.value).toFixed(2)" /></div>
        <div class="field"><label>Arc Segments: <b id="flSegVal">10</b></label><input type="range" id="flSeg" min="6" max="16" step="2" value="10" oninput="document.getElementById('flSegVal').textContent=this.value" /></div>
        <div class="prop-grid">
          <button class="btn btn-primary" onclick="doFilletEdges(${body.id})">Apply Fillet</button>
          <button class="btn" onclick="doChamferEdges(${body.id})">Chamfer 0.25</button>
        </div>
        <div class="prop-grid-3">
          <button class="btn" onclick="expandPickedTangentChains(${body.id})">Tangent</button>
          <button class="btn" onclick="selectAllConvexEdges(${body.id})">All Convex</button>
          <button class="btn" onclick="APP.pickedEdges=null;renderInspector();renderContextBar();">Clear</button>
        </div>`;
      return;
    }
  }

  // 6. Picked B-Rep Face Direct-Modeling Panel
  if (APP.pickedFace) {
    const body = APP.bodies.find(b => b.id === APP.pickedFace.bodyId);
    const fm = body && body.faces ? body.faces.find(f => f.i === APP.pickedFace.faceIndex) : null;
    if (body && fm) {
      el.innerHTML = `
        <div class="sec-hd"><span>Face #${fm.i} Direct Modeling</span><span style="color:var(--orange)">TNP #${fm.tag}</span></div>
        <div class="prop-grid">
          <div class="metric"><div class="metric-k">Body</div><div class="metric-v">${body.name}</div></div>
          <div class="metric"><div class="metric-k">Normal</div><div class="metric-v">${fm.n.map(v=>v.toFixed(2)).join(', ')}</div></div>
        </div>
        <div class="prop-grid-3">
          <button class="btn btn-gold" onclick="openSketchOnFace(${body.id},${fm.i})">✎ Sketch (K)</button>
          <button class="btn btn-teal" onclick="toggleConstructionPlane()">CPlane (␣)</button>
          <button class="btn" onclick="convertSelection('edge')">Edges (^2)</button>
        </div>
        <div class="field"><label>Push / Pull (+Out / −In): <b id="ppVal">+0.60</b></label><input type="range" id="ppDist" min="-2.0" max="2.5" step="0.1" value="0.6" oninput="const v=parseFloat(this.value);document.getElementById('ppVal').textContent=(v>=0?'+':'')+v.toFixed(2)" /></div>
        <button class="btn btn-primary" onclick="doPushPull(${body.id},${fm.i})">Apply Push / Pull (E)</button>
        <div class="field"><label>Shell Wall Thickness: <b id="shVal">0.30</b></label><input type="range" id="shThick" min="0.10" max="1.00" step="0.02" value="0.30" oninput="document.getElementById('shVal').textContent=parseFloat(this.value).toFixed(2)" /></div>
        <button class="btn btn-orange" onclick="doShell(${body.id},${fm.i})">Shell Hollow (O)</button>`;
      return;
    }
  }

  // 7. Single Selected Body Inspector
  if (APP.selectedIds.length === 1) {
    const b = APP.bodies.find(x => x.id === APP.selectedIds[0]);
    if (b) {
      const sz = [b.aabb[3]-b.aabb[0], b.aabb[4]-b.aabb[1], b.aabb[5]-b.aabb[2]];
      const rc = repCss(b.rep);
      const repCardHtml = b.rep ? `
        <div class="rep-card" style="border-left-color:${rc.solid};background:${rc.bg};">
          <div class="rep-card-top"><span class="rep-card-title">${b.rep.title}</span>${repPillHtml(b.rep, b.badge)}</div>
          <div class="rep-kv"><b>Math:</b> ${b.rep.math}</div>
          <div class="rep-ops">${b.rep.ops}</div>
        </div>` : '';

      let extraHtml = '';
      if (b.rep && b.rep.cat === 'curve') {
        extraHtml = `
          <div class="sec-hd">3D Curve Modeling</div>
          <div class="prop-grid">
            ${b.closed ? `<button class="btn btn-orange" onclick="startModalExtrudeCurve(${b.id})">Extrude Solid (E)</button>` : `<button class="btn btn-primary" onclick="setSelectMode('cv')">Drag CVs (1+G)</button>`}
            <button class="btn btn-teal" onclick="startModalPipe(${b.id})">Pipe Tube (P)</button>
            <button class="btn" onclick="startModalOffsetCurve(${b.id})">Offset Curve (O)</button>
            <button class="btn" onclick="runCmd({op:'rebuild_curve',id:${b.id},degree:3,spans:6})">Rebuild Deg-3</button>
          </div>
          <button class="btn ${APP.showCombs?'btn-teal':''}" onclick="toggleCombs()">${APP.showCombs?'Hide':'Show'} Analytical Curvature Comb</button>`;
      } else if (b.badge === 'Class-A') {
        const cur = b.continuity || 'G3';
        extraHtml = `
          <div class="sec-hd">Class-A Seam Continuity &amp; Edge Align</div>
          <div class="seg-row">${['RAW','G0','G1','G2','G3'].map(c => `<button class="seg ${cur===c?'active':''}" onclick="runCmd({op:'align_class_a',id:${b.id},continuity:'${c}',mode:'asymmetric',fair:true})">${c}</button>`).join('')}</div>
          <div class="prop-grid-3">
            <button class="btn" onclick="runCmd({op:'align_class_a',id:${b.id},continuity:'${cur}',mode:'asymmetric',fair:true})">Asym</button>
            <button class="btn btn-teal" onclick="runCmd({op:'align_class_a',id:${b.id},continuity:'${cur}',mode:'symmetric',fair:true})">Symmetric</button>
            <button class="btn" onclick="runCmd({op:'align_class_a',id:${b.id},continuity:'${cur}',mode:'collinear',fair:true})">Collinear</button>
          </div>
          <div class="prop-grid">
            <button class="btn btn-orange" onclick="openToolPanel('thicken')">Thicken Sheet</button>
            <button class="btn ${APP.showCombs?'btn-teal':''}" onclick="toggleCombs()">Curvature Comb</button>
          </div>`;
      } else if (b.badge === 'xNURBS') {
        const bub = (b.bubble !== undefined) ? b.bubble : 0.45;
        const ful = (b.fullness !== undefined) ? b.fullness : 0.50;
        extraHtml = `
          <div class="sec-hd">Live Multi-Sided xNURBS Sculpt</div>
          <div class="field"><label>Interior Bubble Dome: <b id="msBubVal">${bub.toFixed(2)}</b></label>
            <input type="range" id="msBub" min="-1.5" max="1.8" step="0.05" value="${bub}" oninput="document.getElementById('msBubVal').textContent=parseFloat(this.value).toFixed(2)" />
          </div>
          <div class="field"><label>Boundary Ribbon Tension: <b id="msFulVal">${ful.toFixed(2)}</b></label>
            <input type="range" id="msFul" min="0.15" max="1.2" step="0.05" value="${ful}" oninput="document.getElementById('msFulVal').textContent=parseFloat(this.value).toFixed(2)" />
          </div>
          <button class="btn btn-primary" onclick="runCmd({op:'update_multisided',id:${b.id},bubble:parseFloat(document.getElementById('msBub').value),fullness:parseFloat(document.getElementById('msFul').value)})">Update xNURBS Surface</button>`;
      } else if (b.badge === 'NURBS') {
        extraHtml = `
          <div class="prop-grid">
            <button class="btn btn-primary" onclick="setSelectMode('cv')">Edit CVs (1+G)</button>
            <button class="btn btn-orange" onclick="openToolPanel('thicken')">Thicken Sheet</button>
            <button class="btn" onclick="runCmd({op:'unjoin_body',id:${b.id}})">Unjoin Sheets</button>
            <button class="btn ${APP.showCombs?'btn-teal':''}" onclick="toggleCombs()">Combs</button>
          </div>`;
      } else if (b.badge === 'SubD') {
        const lv = b.levels ?? 1, poly = !!b.polynomial;
        extraHtml = `
          <div class="sec-hd">SubD Conversion &amp; Cage</div>
          <div class="prop-grid">
            <button class="btn ${!poly?'btn-primary':''}" onclick="runCmd({op:'subd_update',id:${b.id},levels:${lv},polynomial:false})">G1 Gregory</button>
            <button class="btn ${poly?'btn-primary':''}" onclick="runCmd({op:'subd_update',id:${b.id},levels:${lv},polynomial:true})">Deg-5×5 STEP</button>
          </div>
          <div class="prop-grid-3">${[0,1,2].map(l => `<button class="btn ${lv===l?'btn-orange':''}" onclick="runCmd({op:'subd_update',id:${b.id},levels:${l},polynomial:${poly}})">L${l}</button>`).join('')}</div>
          <button class="btn btn-teal" onclick="setSelectMode('cv')">Drag Cage Vertices (1+G)</button>`;
      } else if (b.badge === 'B-Rep') {
        extraHtml = `
          <div class="prop-grid-3">
            <button class="btn btn-gold" onclick="setSelectMode('edge')">Edges (2)</button>
            <button class="btn btn-orange" onclick="setSelectMode('face')">Faces (3)</button>
            <button class="btn" onclick="openToolPanel('plane_cut')">Cut (C)</button>
          </div>`;
      } else if (b.badge === 'SDF') {
        extraHtml = `<button class="btn" onclick="toggleWire()">${APP.showWire ? 'Hide' : 'Show'} Polygon Wireframe (W)</button>`;
      }

      el.innerHTML = `
        <div class="sec-hd"><span>${b.name}</span><span style="color:var(--muted)">#${b.id}${b.group?' · '+b.group:''}</span></div>
        ${repCardHtml}
        <div class="prop-grid">${b.metrics.map(([k,v]) => `<div class="metric"><div class="metric-k">${k}</div><div class="metric-v">${v}</div></div>`).join('')}</div>
        <div class="metric"><div class="metric-k">Bounding Box (W × D × H)</div><div class="metric-v">${sz.map(v=>v.toFixed(2)).join(' × ')}</div></div>
        ${extraHtml}
        <div class="sec-hd">Direct Transform &amp; Patterning</div>
        <div class="prop-grid-3">
          <button class="btn btn-primary" onclick="startModalTransform('move')">Move (G)</button>
          <button class="btn" onclick="startModalTransform('rotate')">Rotate (R)</button>
          <button class="btn" onclick="startModalTransform('scale')">Scale (S)</button>
        </div>
        <div class="prop-grid-3">
          <button class="btn btn-teal" onclick="openToolPanel('mirror')">Mirror</button>
          <button class="btn" onclick="openToolPanel('array')">Array</button>
          <button class="btn" onclick="saveSelectedAsAsset()" title="Save to Assets Tab">★ Asset</button>
        </div>
        <div class="prop-grid">
          <button class="btn" onclick="runCmd({op:'duplicate',ids:[${b.id}]})">Duplicate (⇧D)</button>
          <button class="btn btn-danger" onclick="runCmd({op:'delete',ids:[${b.id}]})">Delete (X)</button>
        </div>`;
      return;
    }
  }

  // 8. Multi-Body Selection (> 2 bodies)
  if (APP.selectedIds.length > 2) {
    el.innerHTML = `
      <div class="sec-hd"><span>Multi-Body Selection</span><span style="color:var(--accent)">${APP.selectedIds.length} items</span></div>
      <div class="prop-grid-3">
        <button class="btn btn-primary" onclick="startModalTransform('move')">Move (G)</button>
        <button class="btn" onclick="startModalTransform('rotate')">Rotate (R)</button>
        <button class="btn" onclick="startModalTransform('scale')">Scale (S)</button>
      </div>
      <div class="prop-grid">
        <button class="btn btn-teal" onclick="runCmd({op:'join_bodies',ids:APP.selectedIds})">Join Bodies</button>
        <button class="btn" onclick="openToolPanel('mirror')">Mirror (Alt+X)</button>
        <button class="btn" onclick="doGroupSelected()">Group (^G)</button>
        <button class="btn" onclick="doUngroupSelected()">Ungroup</button>
      </div>
      <button class="btn btn-danger" onclick="runCmd({op:'delete',ids:APP.selectedIds})">Delete Selected</button>`;
    return;
  }

  // 9. Clean Minimalist Welcome / Quick Reference Card
  el.innerHTML = `
    <div class="sec-hd"><span>Direct Modeling Quick Guide</span><span style="color:var(--accent)">v2.0</span></div>
    <div style="color:var(--muted);line-height:1.58;font-size:10.6px;">
      &bull; <b>1–5:</b> CV / Edge / Face / Body / All · <b>Space:</b> CPlane<br/>
      &bull; <b>1 + G:</b> Live 3D CV Drag on Curves, NURBS &amp; SubD<br/>
      &bull; <b>G / R / S:</b> Modal Transform (<b>X/Y/Z</b> lock, <b>Tab</b>, <b>RMB</b> OK)<br/>
      &bull; <b>B:</b> Drag Fillet (+) / Chamfer (−) · <b>E:</b> Push/Pull / Extrude<br/>
      &bull; <b>L:</b> Loft · <b>⇧P:</b> Sweep · <b>P:</b> Pipe · <b>Alt+X:</b> Mirror · <b>C:</b> Cut<br/>
      &bull; <b>F:</b> 60+ Commands · <b>⇧Q:</b> Pie Menu · <b>[ / ]:</b> Hide Panels
    </div>
    <div class="prop-grid">
      <button class="btn btn-primary" onclick="openWorldSketchModal()">✎ 2D Sketch (K)</button>
      <button class="btn btn-teal" onclick="openToolPanel('xnurbs')">⬡ xNURBS Patch</button>
    </div>
    <div class="prop-grid">
      <button class="btn ${APP.shaderMode===6?'btn-primary':''}" onclick="setShaderMode(APP.shaderMode===6?0:6)">Rep Colors (T)</button>
      <button class="btn" onclick="doExportSvg()">⤓ 2D .SVG Drawing</button>
    </div>`;
}

function buildCreateToolHtml(tool) {
  const cpHint = APP.cplane ? `<div style="font-size:9.8px;color:var(--teal);">Active CPlane: <b>${APP.cplane.label}</b> (Space resets)</div>` : '';
  if (tool === 'curve_spline') return `
    <div class="sec-hd"><span>3D PolySpline Curve</span>${repPillHtml({pill:'CURVE · 3D',rgb:[0.16,0.86,0.90]})}</div>${cpHint}
    <div class="prop-grid"><div class="field"><label>Span</label><input type="number" id="cLen" value="4.8" step="0.4"/></div><div class="field"><label>Wave Amp</label><input type="number" id="cAmp" value="0.9" step="0.1"/></div></div>
    <button class="btn btn-primary" onclick="submitCreate('curve_spline')">Create Editable 3D Spline</button>`;
  if (tool === 'curve_circle') return `
    <div class="sec-hd"><span>Exact Rational NURBS Circle</span>${repPillHtml({pill:'CURVE · REGION',rgb:[0.16,0.86,0.90]})}</div>${cpHint}
    <div class="field"><label>Radius</label><input type="number" id="cR" value="1.8" step="0.2"/></div>
    <button class="btn btn-primary" onclick="submitCreate('curve_circle')">Create Circle Region (Extrude with E)</button>`;
  if (tool === 'curve_slot') return `
    <div class="sec-hd"><span>Rounded Slot Curve</span>${repPillHtml({pill:'CURVE · REGION',rgb:[0.16,0.86,0.90]})}</div>${cpHint}
    <div class="prop-grid"><div class="field"><label>Total Length</label><input type="number" id="cLen" value="4.4" step="0.2"/></div><div class="field"><label>Slot Width</label><input type="number" id="cW" value="1.4" step="0.1"/></div></div>
    <button class="btn btn-primary" onclick="submitCreate('curve_slot')">Create Slot Region (Extrude with E)</button>`;
  if (tool === 'curve_line') return `
    <div class="sec-hd"><span>Line / Rect / Arc / Helix</span>${repPillHtml({pill:'CURVE · 3D',rgb:[0.16,0.86,0.90]})}</div>${cpHint}
    <div class="field"><label>Curve Type</label><select id="cCKind"><option value="rect">Closed Rectangle (Region)</option><option value="arc">Smooth Circular Arc</option><option value="helix">3D Spiral Helix (for Pipe P)</option><option value="line">Straight Line Segment</option></select></div>
    <div class="prop-grid"><div class="field"><label>Size / Radius</label><input type="number" id="cR" value="1.8" step="0.2"/></div><div class="field"><label>Turns / Sweep</label><input type="number" id="cParam" value="2.0" step="0.5"/></div></div>
    <button class="btn btn-primary" onclick="submitCreate('curve_line')">Create 3D Curve</button>`;
  if (tool === 'box') return `
    <div class="sec-hd"><span>Create B-Rep Box</span>${repPillHtml({pill:'SOLID · BREP',rgb:[0.22,0.74,0.97]})}</div>
    <div class="prop-grid-3"><div class="field"><label>W</label><input type="number" id="cW" value="3.0" step="0.5"/></div><div class="field"><label>D</label><input type="number" id="cD" value="3.0" step="0.5"/></div><div class="field"><label>H</label><input type="number" id="cH" value="2.0" step="0.5"/></div></div>
    <div class="prop-grid-3"><div class="field"><label>X</label><input type="number" id="cX" value="0.0" step="0.5"/></div><div class="field"><label>Y</label><input type="number" id="cY" value="0.0" step="0.5"/></div><div class="field"><label>Z</label><input type="number" id="cZ" value="0.0" step="0.5"/></div></div>
    <button class="btn btn-primary" onclick="submitCreate('box')">Create Planar B-Rep Solid</button>`;
  if (tool === 'cylinder') return `
    <div class="sec-hd"><span>Create Analytic Cylinder</span>${repPillHtml({pill:'SOLID · CURVED',rgb:[0.20,0.83,0.60]})}</div>
    <div class="prop-grid"><div class="field"><label>Radius</label><input type="number" id="cR" value="0.9" step="0.1"/></div><div class="field"><label>Height</label><input type="number" id="cH" value="3.2" step="0.5"/></div></div>
    <div class="prop-grid-3"><div class="field"><label>X</label><input type="number" id="cX" value="0.0" step="0.5"/></div><div class="field"><label>Y</label><input type="number" id="cY" value="0.0" step="0.5"/></div><div class="field"><label>Z</label><input type="number" id="cZ" value="-0.4" step="0.5"/></div></div>
    <button class="btn btn-primary" onclick="submitCreate('cylinder')">Create Curved Cylinder Solid</button>`;
  if (tool === 'sphere') return `
    <div class="sec-hd"><span>Create Analytic Sphere</span>${repPillHtml({pill:'SOLID · CURVED',rgb:[0.20,0.83,0.60]})}</div>
    <div class="field"><label>Radius</label><input type="number" id="cR" value="1.8" step="0.2"/></div>
    <div class="prop-grid-3"><div class="field"><label>X</label><input type="number" id="cX" value="0.0" step="0.5"/></div><div class="field"><label>Y</label><input type="number" id="cY" value="0.0" step="0.5"/></div><div class="field"><label>Z</label><input type="number" id="cZ" value="1.8" step="0.5"/></div></div>
    <button class="btn btn-primary" onclick="submitCreate('sphere')">Create Curved Sphere Solid</button>`;
  if (tool === 'loft') return `
    <div class="sec-hd"><span>Global NURBS Loft (L)</span>${repPillHtml({pill:'NURBS',rgb:[0.65,0.55,0.98]})}</div>${cpHint}
    <div style="font-size:10.4px;color:var(--muted);">Shift+Select 2+ curves to loft them, or click below to spawn a 3-section aerodynamic Loft showcase.</div>
    <button class="btn btn-primary" onclick="submitCreate('loft')">Create NURBS Loft Surface</button>`;
  if (tool === 'sweep') return `
    <div class="sec-hd"><span>1-Rail / 2-Rail Sweep (⇧P)</span>${repPillHtml({pill:'NURBS',rgb:[0.65,0.55,0.98]})}</div>${cpHint}
    <div style="font-size:10.4px;color:var(--muted);">Select 2 curves (1-Rail Bishop RMF) or 3 curves (2-Rail), or click below for a 2-Rail Automotive Sculpt Sweep.</div>
    <button class="btn btn-primary" onclick="submitCreate('sweep')">Create NURBS Sweep Surface</button>`;
  if (tool === 'square') return `
    <div class="sec-hd"><span>4-Sided Square Coons Patch</span>${repPillHtml({pill:'NURBS',rgb:[0.65,0.55,0.98]})}</div>${cpHint}
    <div style="font-size:10.4px;color:var(--muted);">Select 4 boundary curves or generate a curved 4-sided Bilinear Coons surface sheet.</div>
    <button class="btn btn-primary" onclick="submitCreate('square')">Create Square Coons Patch</button>`;
  if (tool === 'xnurbs') return `
    <div class="sec-hd"><span>Adaptive xNURBS Patch</span>${repPillHtml({pill:'NURBS · N-SIDE',rgb:[0.85,0.48,0.98]})}</div>
    <div class="prop-grid">
      <div class="field"><label>Boundary Sides</label><select id="cSides"><option value="5">5-Sided Ribbon (Genuine N-gon)</option><option value="4">4-Sided Adaptive B-Spline (STEP)</option><option value="3">3-Sided Ribbon Patch</option><option value="6">6-Sided Ribbon Patch</option></select></div>
      <div class="field"><label>Continuity</label><select id="cCont"><option value="G2">G2 Curvature</option><option value="G1">G1 Tangent</option><option value="G0">G0 Position</option></select></div>
    </div>
    <div class="prop-grid">
      <div class="field"><label>Bubble Dome</label><input type="number" id="cBub" value="0.60" step="0.1"/></div>
      <div class="field"><label>Tension</label><input type="number" id="cTen" value="0.55" step="0.1"/></div>
    </div>
    <button class="btn btn-primary" onclick="submitCreate('xnurbs')">Solve xNURBS Surface</button>`;
  if (tool === 'g2_fillet') return `
    <div class="sec-hd"><span>Class-A G2 Fillet / Setback</span>${repPillHtml({pill:'NURBS · CLS-A',rgb:[0.76,0.52,0.99]})}</div>
    <div class="field"><label>Surface Blend Type</label><select id="cFMode"><option value="g2">Class-A Single-Span Deg-5 G2 Fillet</option><option value="setback">Várady-Rockwood 6-Sided Setback Corner</option><option value="boss">Choi-Ju Rolling-Ball Cylinder Boss Fillet</option></select></div>
    <div class="prop-grid">
      <div class="field"><label>Start Radius</label><input type="number" id="cR0" value="0.60" step="0.05"/></div>
      <div class="field"><label>End R / Setback</label><input type="number" id="cR1" value="1.05" step="0.05"/></div>
    </div>
    <button class="btn btn-primary" onclick="submitCreate('g2_fillet')">Create Class-A Surface Blend</button>`;
  if (tool === 'mirror') return `
    <div class="sec-hd"><span>Exact Plane Mirror (Alt+X)</span><span style="color:var(--teal)">${APP.selectedIds.length} sel</span></div>
    <div class="field"><label>Symmetry Plane</label><select id="mPlane"><option value="yz">YZ Plane (Mirror X → −X)</option><option value="xz">XZ Plane (Mirror Y → −Y)</option><option value="xy">XY Plane (Mirror Z → −Z)</option></select></div>
    <label style="display:flex;gap:6px;align-items:center;font-size:10.6px;cursor:pointer;"><input type="checkbox" id="mUnion" /> Auto-Union into Single Symmetric Solid</label>
    <button class="btn btn-primary" onclick="submitCreate('mirror')">Apply Mirror</button>`;
  if (tool === 'array') return `
    <div class="sec-hd"><span>Rectangular / Radial Array</span><span style="color:var(--teal)">${APP.selectedIds.length} sel</span></div>
    <div class="field"><label>Pattern Mode</label><select id="aMode"><option value="radial">Radial Circular Array (360°)</option><option value="linear">Rectangular Linear Array</option></select></div>
    <div class="prop-grid">
      <div class="field"><label>Count</label><input type="number" id="aCnt" value="6" min="2" max="20"/></div>
      <div class="field"><label>Step dX / Axis</label><input type="number" id="aStep" value="3.8" step="0.2"/></div>
    </div>
    <button class="btn btn-primary" onclick="submitCreate('array')">Generate Pattern Array</button>`;
  if (tool === 'plane_cut') return `
    <div class="sec-hd"><span>Plane Cut / Split Solid (C)</span><span style="color:var(--orange)">Watertight</span></div>
    <div class="prop-grid">
      <div class="field"><label>Slice Axis</label><select id="pcAxis"><option value="x">X Plane</option><option value="y">Y Plane</option><option value="z">Z Plane</option></select></div>
      <div class="field"><label>Keep</label><select id="pcKeep"><option value="both">Both Halves</option><option value="neg">− Half</option><option value="pos">+ Half</option></select></div>
    </div>
    <button class="btn btn-orange" onclick="submitCreate('plane_cut')">Split Solid at Midplane</button>`;
  if (tool === 'thicken') return `
    <div class="sec-hd"><span>Thicken Open Surface</span><span style="color:var(--orange)">Closed NURBS</span></div>
    <div class="field"><label>Wall Thickness</label><input type="number" id="thVal" value="0.25" step="0.05" min="0.05"/></div>
    <button class="btn btn-orange" onclick="submitCreate('thicken')">Thicken to 6-Patch NURBS Shell</button>`;
  if (tool === 'revolve') return `
    <div class="sec-hd"><span>Rational NURBS Revolve</span>${repPillHtml({pill:'NURBS',rgb:[0.65,0.55,0.98]})}</div>
    <div class="prop-grid"><div class="field"><label>Base R</label><input type="number" id="cBR" value="1.8" step="0.1"/></div><div class="field"><label>Neck R</label><input type="number" id="cNR" value="0.9" step="0.1"/></div></div>
    <div class="prop-grid"><div class="field"><label>Height</label><input type="number" id="cH" value="3.8" step="0.2"/></div><div class="field"><label>Sweep (°)</label><input type="number" id="cSw" value="300" step="15"/></div></div>
    <button class="btn btn-primary" onclick="submitCreate('revolve')">Create NURBS Revolve Sheet</button>`;
  if (tool === 'class_a') return `
    <div class="sec-hd"><span>Class-A G3 Fender Pair</span>${repPillHtml({pill:'NURBS · CLS-A',rgb:[0.76,0.52,0.99]})}</div>
    <div class="prop-grid"><div class="field"><label>Crown A</label><input type="number" id="cCA" value="0.4" step="0.1"/></div><div class="field"><label>Crown B</label><input type="number" id="cCB" value="-0.8" step="0.1"/></div></div>
    <div class="field"><label>Continuity</label><select id="cCont"><option value="G3">G3 Curvature-Rate</option><option value="G2">G2 Curvature</option><option value="G1">G1 Tangent</option><option value="RAW">Unaligned</option></select></div>
    <button class="btn btn-primary" onclick="submitCreate('class_a')">Create Class-A Bézier Sheet</button>`;
  if (tool === 'subd') return `
    <div class="sec-hd"><span>Catmull-Clark SubD</span>${repPillHtml({pill:'SUBD · NURBS',rgb:[0.98,0.75,0.14]})}</div>
    <div class="field"><label>Topology</label><select id="cTopo"><option value="bipyramid">N-gonal Bipyramid (Valence-5)</option><option value="cube">Cube Cage (Valence-3)</option></select></div>
    <div class="prop-grid"><div class="field"><label>Valence</label><input type="number" id="cVal" value="5" min="3" max="8"/></div><div class="field"><label>Levels</label><input type="number" id="cLev" value="1" min="0" max="2"/></div></div>
    <button class="btn btn-primary" onclick="submitCreate('subd')">Create SubD → Spline Body</button>`;
  return `
    <div class="sec-hd"><span>Implicit SDF Mesh</span>${repPillHtml({pill:'POLY MESH',rgb:[0.98,0.44,0.52]})}</div>
    <div class="field"><label>SDF Mode</label><select id="cSdf"><option value="sharp">Sharp Box \\ Cyl (Sparse Octree QEF)</option><option value="gyroid">TPMS Gyroid Lattice</option></select></div>
    <div class="prop-grid"><div class="field"><label>Blend k</label><input type="number" id="cK" value="0.0" step="0.05"/></div><div class="field"><label>Grid Res</label><input type="number" id="cRes" value="32" step="4"/></div></div>
    <button class="btn btn-primary" onclick="submitCreate('sdf')">Create Polygon SDF Mesh</button>`;
}

async function submitCreate(tool) {
  const num = id => parseFloat(document.getElementById(id).value);
  const val = id => document.getElementById(id).value;
  const cp = cplanePayload();
  let cmd = null;
  if (tool === 'curve_spline') cmd = Object.assign({ op:'create_curve', kind:'spline', len:num('cLen'), amp:num('cAmp') }, cp);
  else if (tool === 'curve_circle') cmd = Object.assign({ op:'create_curve', kind:'circle', r:num('cR') }, cp);
  else if (tool === 'curve_slot') cmd = Object.assign({ op:'create_curve', kind:'slot', len:num('cLen'), w:num('cW') }, cp);
  else if (tool === 'curve_line') {
    const ck = val('cCKind');
    cmd = Object.assign({ op:'create_curve', kind:ck, r:num('cR'), w:num('cR')*2, h:num('cR')*1.3, len:num('cR')*2.2, turns:num('cParam'), sweep_deg:Math.max(30, num('cParam')*60) }, cp);
  }
  else if (tool === 'box') cmd = { op:'create_box', w:num('cW'), d:num('cD'), h:num('cH'), x:num('cX'), y:num('cY'), z:num('cZ') };
  else if (tool === 'cylinder') cmd = { op:'create_cylinder', r:num('cR'), h:num('cH'), x:num('cX'), y:num('cY'), z:num('cZ') };
  else if (tool === 'sphere') cmd = { op:'create_sphere', r:num('cR'), x:num('cX'), y:num('cY'), z:num('cZ') };
  else if (tool === 'loft') cmd = Object.assign({ op:'loft', ids:APP.selectedIds }, cp);
  else if (tool === 'sweep') cmd = Object.assign({ op:'sweep', ids:APP.selectedIds }, cp);
  else if (tool === 'square') cmd = Object.assign({ op:'square_patch', ids:APP.selectedIds }, cp);
  else if (tool === 'xnurbs') cmd = { op:'xnurbs_patch', sides:parseInt(val('cSides'),10), continuity:val('cCont'), bubble:num('cBub'), tension:num('cTen') };
  else if (tool === 'g2_fillet') {
    const fm = val('cFMode');
    if (fm === 'setback') cmd = { op:'create_setback_blend', radius:num('cR0'), setback:Math.max(num('cR0'), num('cR1')) };
    else if (fm === 'boss') cmd = { op:'create_fillet_boss', cyl_r:Math.max(0.8, num('cR1')), fillet_r:Math.min(0.8, num('cR0')) };
    else cmd = { op:'create_g2_fillet', r_start:num('cR0'), r_end:num('cR1') };
  }
  else if (tool === 'mirror') cmd = { op:'mirror', ids:APP.selectedIds, plane:val('mPlane'), keep_original:true, union:!!document.getElementById('mUnion')?.checked };
  else if (tool === 'array') {
    cmd = val('aMode') === 'radial'
      ? { op:'array_radial', ids:APP.selectedIds, count:parseInt(val('aCnt'),10), axis:'z', total_deg:360 }
      : { op:'array_linear', ids:APP.selectedIds, count:parseInt(val('aCnt'),10), dx:num('aStep'), dy:0, dz:0 };
  }
  else if (tool === 'plane_cut') cmd = { op:'plane_cut', id:APP.selectedIds[0]||0, axis:val('pcAxis'), keep:val('pcKeep') };
  else if (tool === 'thicken') cmd = { op:'thicken', id:APP.selectedIds[0]||0, thickness:num('thVal') };
  else if (tool === 'revolve') cmd = { op:'create_revolve', base_r:num('cBR'), neck_r:num('cNR'), h:num('cH'), sweep_deg:num('cSw') };
  else if (tool === 'class_a') cmd = { op:'create_class_a', crown_a:num('cCA'), crown_b:num('cCB'), continuity:val('cCont'), fair:true };
  else if (tool === 'subd') cmd = { op:'create_subd', topo:val('cTopo'), valence:num('cVal'), levels:num('cLev'), polynomial:true };
  else if (tool === 'sdf') cmd = { op:'create_sdf', mode:val('cSdf'), blend_k:num('cK'), res:num('cRes') };

  if (cmd) {
    APP.createTool = null;
    const d = await runCmd(cmd, false);
    if (d && d.bodies.length && !['mirror','array','plane_cut'].includes(tool)) selectBody(d.bodies[d.bodies.length - 1].id, false);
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
  runCmd({ op: 'push_pull', id, face_index, distance: parseFloat(document.getElementById('ppDist').value) }).then(d => { if (d) { APP.pickedFace = null; renderInspector(); renderContextBar(); } });
}
function doShell(id, face_index) {
  runCmd({ op: 'shell', id, face_index, thickness: parseFloat(document.getElementById('shThick').value) }).then(d => { if (d) { APP.pickedFace = null; renderInspector(); renderContextBar(); } });
}
function doChamferEdges(id) {
  if (!APP.pickedEdges || APP.pickedEdges.bodyId !== id) return;
  runCmd({ op: 'chamfer_edges', id, edges: APP.pickedEdges.edgeIndices, distance: 0.25 }).then(d => { if (d) { APP.pickedEdges = null; renderInspector(); renderContextBar(); } });
}
function doFilletEdges(id) {
  if (!APP.pickedEdges || APP.pickedEdges.bodyId !== id) return;
  const radius = parseFloat(document.getElementById('flRad')?.value || '0.20');
  const segments = parseInt(document.getElementById('flSeg')?.value || '10', 10);
  runCmd({ op: 'fillet_edges', id, edges: APP.pickedEdges.edgeIndices, radius, segments }).then(d => { if (d) { APP.pickedEdges = null; renderInspector(); renderContextBar(); } });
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
  toggleTopPop(null);
  const q = APP.selectedIds.length === 1 ? ('?id=' + APP.selectedIds[0]) : '';
  window.location.href = `/api/export/${fmt}${q}`;
}
function doExportSvg() {
  toggleTopPop(null);
  const idPart = APP.selectedIds.length === 1 ? `&id=${APP.selectedIds[0]}` : '';
  window.location.href = `/api/export/svg?yaw=${cam.yaw.toFixed(4)}&pitch=${cam.pitch.toFixed(4)}&hidden=1${idPart}`;
  setToast('Exporting 2D Hidden-Line Technical .SVG from current camera angle...');
}

// ===================== Fuzzy Command Search Palette (F) — 60+ Commands =====================
const COMMAND_REGISTRY = [
  { cat: 'Transform', name: 'Move / Drag Selected or CV (Modal)', kbd: 'G', run: () => startModalTransform('move') },
  { cat: 'Transform', name: 'Rotate Selected (Modal)', kbd: 'R', run: () => startModalTransform('rotate') },
  { cat: 'Transform', name: 'Scale Selected (Modal)', kbd: 'S', run: () => startModalTransform('scale') },
  { cat: 'Transform', name: 'Mirror Across Plane (Exact Symmetry)', kbd: 'Alt+X', run: () => openToolPanel('mirror') },
  { cat: 'Transform', name: 'Rectangular / Radial Array', kbd: '', run: () => openToolPanel('array') },
  { cat: 'Transform', name: 'Curve Path Array (Body + Curve)', kbd: '', run: () => runCmd({ op:'array_curve', ids:APP.selectedIds, count:5 }) },
  { cat: 'Transform', name: 'Duplicate Selected', kbd: '⇧D', run: () => APP.selectedIds.length && runCmd({ op: 'duplicate', ids: APP.selectedIds }) },
  { cat: 'Curves', name: 'Create 3D PolySpline Curve', kbd: '', run: () => openToolPanel('curve_spline') },
  { cat: 'Curves', name: 'Create Exact Rational NURBS Circle', kbd: '', run: () => openToolPanel('curve_circle') },
  { cat: 'Curves', name: 'Create Rounded Slot Region', kbd: '', run: () => openToolPanel('curve_slot') },
  { cat: 'Curves', name: 'Create Line / Rectangle / Arc / Helix', kbd: '', run: () => openToolPanel('curve_line') },
  { cat: 'Curves', name: 'Extrude Closed Curve to B-Rep Solid', kbd: 'E', run: () => { const c = selectedCurves()[0]; if (c) startModalExtrudeCurve(c.id); else setToast('Select a closed curve first', true); } },
  { cat: 'Curves', name: 'Pipe Tube Along 3D Curve (Bishop RMF)', kbd: 'P', run: () => { const c = selectedCurves()[0]; if (c) startModalPipe(c.id); else setToast('Select a 3D curve first', true); } },
  { cat: 'Curves', name: 'Offset 3D Curve In-Plane', kbd: 'O', run: () => { const c = selectedCurves()[0]; if (c) startModalOffsetCurve(c.id); else setToast('Select a 3D curve first', true); } },
  { cat: 'Curves', name: 'Bridge Two Curves (G1 Smooth)', kbd: '', run: () => runCmd({ op:'bridge_curves', ids:APP.selectedIds }) },
  { cat: 'Curves', name: 'Rebuild Curve (Uniform Deg-3)', kbd: '', run: () => { const c = selectedCurves()[0]; if (c) runCmd({ op:'rebuild_curve', id:c.id, degree:3, spans:6 }); } },
  { cat: 'Surfacing', name: 'Loft Curves -> NURBS Surface', kbd: 'L', run: () => { if (selectedCurves().length >= 2) runCmd({ op:'loft', ids:APP.selectedIds }); else openToolPanel('loft'); } },
  { cat: 'Surfacing', name: 'Sweep (1-Rail Bishop RMF / 2-Rail)', kbd: '⇧P', run: () => { if (selectedCurves().length >= 2) runCmd({ op:'sweep', ids:APP.selectedIds }); else openToolPanel('sweep'); } },
  { cat: 'Surfacing', name: 'Square 4-Sided Coons Patch', kbd: '', run: () => { if (selectedCurves().length >= 4) runCmd({ op:'square_patch', ids:APP.selectedIds }); else openToolPanel('square'); } },
  { cat: 'Surfacing', name: 'xNURBS Multi-Sided G0/G1/G2 Patch (3–6 Sides)', kbd: '', run: () => openToolPanel('xnurbs') },
  { cat: 'Surfacing', name: 'Class-A Single-Span Deg-5 G2 Fillet', kbd: '', run: () => openToolPanel('g2_fillet') },
  { cat: 'Surfacing', name: 'Várady-Rockwood 6-Sided Setback Corner Blend', kbd: '', run: () => runCmd({ op:'create_setback_blend', radius:0.55, setback:1.05 }) },
  { cat: 'Surfacing', name: 'Thicken Open Surface -> Closed NURBS Shell', kbd: '', run: () => openToolPanel('thicken') },
  { cat: 'Surfacing', name: 'Join Selected Surfaces / Solids', kbd: '', run: () => runCmd({ op:'join_bodies', ids:APP.selectedIds }) },
  { cat: 'Surfacing', name: 'Unjoin Multi-Surface Body', kbd: '', run: () => APP.selectedIds.length && runCmd({ op:'unjoin_body', id:APP.selectedIds[0] }) },
  { cat: 'Solid', name: 'Fillet / Bevel Edges (Interactive Drag)', kbd: 'B', run: () => startModalBevel() },
  { cat: 'Solid', name: 'Push / Pull Face', kbd: 'E', run: () => startModalPushPull() },
  { cat: 'Solid', name: 'Shell / Hollow Solid', kbd: 'O', run: () => startModalShell() },
  { cat: 'Solid', name: 'Plane Cut / Split Solid', kbd: 'C', run: () => openToolPanel('plane_cut') },
  { cat: 'Solid', name: 'Boolean Difference (A \\ B)', kbd: 'Q', run: () => doBoolean('difference') },
  { cat: 'Solid', name: 'Boolean Union (A ∪ B)', kbd: '', run: () => doBoolean('union') },
  { cat: 'Solid', name: 'Boolean Intersection (A ∩ B)', kbd: '', run: () => doBoolean('intersection') },
  { cat: 'Sketch', name: 'Open 2D Sketcher / Sketch on Face', kbd: 'K', run: () => APP.pickedFace ? openSketchOnFace(APP.pickedFace.bodyId, APP.pickedFace.faceIndex) : openWorldSketchModal() },
  { cat: 'Plane', name: 'Align / Reset Temporary Construction Plane', kbd: '␣', run: () => toggleConstructionPlane() },
  { cat: 'Create', name: 'Create B-Rep Box (Solid)', kbd: '', run: () => openToolPanel('box') },
  { cat: 'Create', name: 'Create Analytic Cylinder (Curved Solid)', kbd: '', run: () => openToolPanel('cylinder') },
  { cat: 'Create', name: 'Create Analytic Sphere (Curved Solid)', kbd: '', run: () => openToolPanel('sphere') },
  { cat: 'Create', name: 'Create Rational NURBS Revolve', kbd: '', run: () => openToolPanel('revolve') },
  { cat: 'Create', name: 'Create Class-A G3 Fender Pair', kbd: '', run: () => openToolPanel('class_a') },
  { cat: 'Create', name: 'Create Catmull-Clark SubD Body', kbd: '', run: () => openToolPanel('subd') },
  { cat: 'Create', name: 'Create Hybrid SDF Polygon Mesh', kbd: '', run: () => openToolPanel('sdf') },
  { cat: 'Assets', name: 'Save Selected Body to Assets Library', kbd: '', run: () => saveSelectedAsAsset() },
  { cat: 'Assets', name: 'Open Assets Library Tab', kbd: '', run: () => { if (APP.olCollapsed) toggleOutliner(); setOutlinerTab('assets'); } },
  { cat: 'Select', name: 'Mode: Control Vertex / CV (Live 3D Drag)', kbd: '1', run: () => setSelectMode('cv') },
  { cat: 'Select', name: 'Mode: Sharp Edges', kbd: '2', run: () => setSelectMode('edge') },
  { cat: 'Select', name: 'Mode: Planar Faces', kbd: '3', run: () => setSelectMode('face') },
  { cat: 'Select', name: 'Mode: Solid / Body', kbd: '4', run: () => setSelectMode('body') },
  { cat: 'Select', name: 'Mode: Smart All', kbd: '5', run: () => setSelectMode('all') },
  { cat: 'Outliner', name: 'Group Selected Bodies', kbd: '^G', run: () => doGroupSelected() },
  { cat: 'Outliner', name: 'Ungroup Selected Bodies', kbd: 'Alt+G', run: () => doUngroupSelected() },
  { cat: 'Outliner', name: 'Hide Selected Bodies', kbd: 'H', run: () => doHideSelected() },
  { cat: 'Outliner', name: 'Unhide All Bodies', kbd: 'Alt+H', run: () => runCmd({ op: 'show_all' }) },
  { cat: 'Outliner', name: 'Isolate Selected Bodies', kbd: '.', run: () => doIsolateSelected() },
  { cat: 'Analysis', name: 'Toggle Auto-Scale 3D Curvature Combs', kbd: '', run: () => toggleCombs() },
  { cat: 'Analysis', name: 'Curvature Shader: Gaussian Curvature K', kbd: '', run: () => setShaderMode(3) },
  { cat: 'Analysis', name: 'Curvature Shader: Mean Curvature H', kbd: '', run: () => setShaderMode(9) },
  { cat: 'Analysis', name: 'Curvature Shader: Max Principal Curvature', kbd: '', run: () => setShaderMode(10) },
  { cat: 'Analysis', name: 'Shader: Zebra Reflection Stripes', kbd: '', run: () => setShaderMode(1) },
  { cat: 'Analysis', name: 'Shader: Glossy Ceramic MatCap', kbd: '', run: () => setShaderMode(7) },
  { cat: 'Analysis', name: 'Shader: Brushed Chrome MatCap', kbd: '', run: () => setShaderMode(8) },
  { cat: 'Analysis', name: 'Toggle Rep Type Geometry Colors', kbd: 'T', run: () => setShaderMode(APP.shaderMode === 6 ? 0 : 6) },
  { cat: 'Analysis', name: 'Toggle Triangle Wireframe Overlay', kbd: 'W', run: () => toggleWire() },
  { cat: 'View', name: 'Toggle Perspective / Orthographic', kbd: 'Num5', run: () => toggleOrtho() },
  { cat: 'View', name: 'Toggle Outliner Panel', kbd: '[', run: () => toggleOutliner() },
  { cat: 'View', name: 'Toggle Inspector Panel', kbd: ']', run: () => toggleInspector() },
  { cat: 'View', name: 'Frame Scene & Locate in Outliner', kbd: '/', run: () => { frameScene(); scrollOutlinerToSelection(); } },
  { cat: 'File', name: 'Export 2D Hidden-Line Technical Drawing (.svg)', kbd: '', run: () => doExportSvg() },
  { cat: 'File', name: 'Import ISO STEP AP242 (.step)', kbd: '', run: () => document.getElementById('stepFileInput').click() },
  { cat: 'File', name: 'Export ISO STEP AP242 (.step)', kbd: '', run: () => doExport('step') },
  { cat: 'File', name: 'Export glTF 2.0 (.glb)', kbd: '', run: () => doExport('glb') },
  { cat: 'File', name: 'Export Binary STL (.stl)', kbd: '', run: () => doExport('stl') },
  { cat: 'Edit', name: 'Undo', kbd: '^Z', run: () => runCmd({ op: 'undo' }) },
  { cat: 'Edit', name: 'Redo', kbd: '^Y', run: () => runCmd({ op: 'redo' }) },
];
let palMatches = [], palSelIdx = 0;

function openCommandPalette() {
  closePieMenu(); toggleTopPop(null);
  const el = document.getElementById('cmdPalette'), inp = document.getElementById('palInput');
  el.classList.add('open'); inp.value = ''; palSelIdx = 0; renderPaletteList('');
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
function execPaletteIdx(i) { const c = palMatches[i]; closeCommandPalette(); if (c) c.run(); }
document.getElementById('palInput').oninput = e => { palSelIdx = 0; renderPaletteList(e.target.value); };
document.getElementById('palInput').onkeydown = e => {
  if (e.key === 'Escape') closeCommandPalette();
  else if (e.key === 'ArrowDown') { e.preventDefault(); palSelIdx = (palSelIdx + 1) % Math.max(1, palMatches.length); renderPaletteList(e.target.value); }
  else if (e.key === 'ArrowUp') { e.preventDefault(); palSelIdx = (palSelIdx - 1 + Math.max(1, palMatches.length)) % Math.max(1, palMatches.length); renderPaletteList(e.target.value); }
  else if (e.key === 'Enter') { e.preventDefault(); execPaletteIdx(palSelIdx); }
};

// ===================== Context-Aware Radial Pie Menu (Shift+Q) =====================
let pieActions = [];
function openPieMenu(cx, cy) {
  closeCommandPalette(); toggleTopPop(null);
  const curves = selectedCurves();
  if (APP.pickedEdges && APP.pickedEdges.edgeIndices.length) {
    pieActions = [
      { label: 'Fillet / Bevel', kbd: 'B', run: () => startModalBevel() },
      { label: 'Tangent Chain', kbd: '', run: () => expandPickedTangentChains(APP.pickedEdges.bodyId) },
      { label: 'All Convex', kbd: '', run: () => selectAllConvexEdges(APP.pickedEdges.bodyId) },
      { label: 'Parent Body', kbd: '^4', run: () => convertSelection('body') },
      { label: 'Face Mode', kbd: '3', run: () => setSelectMode('face') },
      { label: 'Rep Colors', kbd: 'T', run: () => setShaderMode(APP.shaderMode===6?0:6) },
      { label: '2D .SVG', kbd: '', run: () => doExportSvg() },
      { label: 'Search', kbd: 'F', run: () => openCommandPalette() },
    ];
  } else if (APP.pickedFace) {
    const { bodyId, faceIndex } = APP.pickedFace;
    pieActions = [
      { label: 'Push / Pull', kbd: 'E', run: () => startModalPushPull() },
      { label: 'Shell Hollow', kbd: 'O', run: () => startModalShell() },
      { label: 'Sketch Face', kbd: 'K', run: () => openSketchOnFace(bodyId, faceIndex) },
      { label: 'Align CPlane', kbd: '␣', run: () => toggleConstructionPlane() },
      { label: 'Edges', kbd: '^2', run: () => convertSelection('edge') },
      { label: 'Parent Body', kbd: '^4', run: () => convertSelection('body') },
      { label: 'Rep Colors', kbd: 'T', run: () => setShaderMode(APP.shaderMode===6?0:6) },
      { label: 'Search', kbd: 'F', run: () => openCommandPalette() },
    ];
  } else if (curves.length >= 1) {
    pieActions = [
      { label: curves.length >= 2 ? 'Loft Curves' : 'Extrude', kbd: curves.length>=2?'L':'E', run: () => curves.length>=2 ? runCmd({op:'loft',ids:APP.selectedIds}) : startModalExtrudeCurve(curves[0].id) },
      { label: curves.length >= 2 ? 'Sweep' : 'Pipe Tube', kbd: curves.length>=2?'⇧P':'P', run: () => curves.length>=2 ? runCmd({op:'sweep',ids:APP.selectedIds}) : startModalPipe(curves[0].id) },
      { label: 'Offset Curve', kbd: 'O', run: () => startModalOffsetCurve(curves[0].id) },
      { label: 'Drag CVs', kbd: '1', run: () => setSelectMode('cv') },
      { label: 'Curv Combs', kbd: '', run: () => toggleCombs() },
      { label: 'Move', kbd: 'G', run: () => startModalTransform('move') },
      { label: 'Mirror', kbd: 'Alt+X', run: () => openToolPanel('mirror') },
      { label: 'Search', kbd: 'F', run: () => openCommandPalette() },
    ];
  } else if (APP.selectedIds.length >= 1) {
    pieActions = [
      { label: 'Move', kbd: 'G', run: () => startModalTransform('move') },
      { label: 'Rotate', kbd: 'R', run: () => startModalTransform('rotate') },
      { label: 'Scale', kbd: 'S', run: () => startModalTransform('scale') },
      { label: 'Mirror', kbd: 'Alt+X', run: () => openToolPanel('mirror') },
      { label: 'Plane Cut', kbd: 'C', run: () => openToolPanel('plane_cut') },
      { label: 'Boolean Cut', kbd: 'Q', run: () => doBoolean('difference') },
      { label: 'Array', kbd: '', run: () => openToolPanel('array') },
      { label: 'Delete', kbd: 'X', run: () => runCmd({ op: 'delete', ids: APP.selectedIds }) },
    ];
  } else {
    pieActions = [
      { label: '2D Sketch', kbd: 'K', run: () => openWorldSketchModal() },
      { label: '3D Spline', kbd: '', run: () => openToolPanel('curve_spline') },
      { label: 'Box Solid', kbd: '', run: () => openToolPanel('box') },
      { label: 'Cylinder', kbd: '', run: () => openToolPanel('cylinder') },
      { label: 'xNURBS', kbd: '', run: () => openToolPanel('xnurbs') },
      { label: 'Loft Surf', kbd: 'L', run: () => openToolPanel('loft') },
      { label: '2D .SVG', kbd: '', run: () => doExportSvg() },
      { label: 'Search', kbd: 'F', run: () => openCommandPalette() },
    ];
  }
  const svg = document.getElementById('pieMenu');
  svg.style.left = Math.max(145, Math.min(window.innerWidth - 145, cx)) + 'px';
  svg.style.top = Math.max(145, Math.min(window.innerHeight - 145, cy)) + 'px';

  const rIn = 34, rOut = 124, n = pieActions.length;
  let paths = '';
  for (let i = 0; i < n; i++) {
    const a0 = -Math.PI/2 + (i - 0.5) * (Math.PI*2/n), a1 = -Math.PI/2 + (i + 0.5) * (Math.PI*2/n), am = (a0 + a1) * 0.5;
    const x0 = Math.cos(a0)*rIn, y0 = Math.sin(a0)*rIn, x1 = Math.cos(a0)*rOut, y1 = Math.sin(a0)*rOut;
    const x2 = Math.cos(a1)*rOut, y2 = Math.sin(a1)*rOut, x3 = Math.cos(a1)*rIn, y3 = Math.sin(a1)*rIn;
    const d = `M ${x0.toFixed(1)} ${y0.toFixed(1)} L ${x1.toFixed(1)} ${y1.toFixed(1)} A ${rOut} ${rOut} 0 0 1 ${x2.toFixed(1)} ${y2.toFixed(1)} L ${x3.toFixed(1)} ${y3.toFixed(1)} A ${rIn} ${rIn} 0 0 0 ${x0.toFixed(1)} ${y0.toFixed(1)} Z`;
    const lr = (rIn + rOut) * 0.54, lx = Math.cos(am)*lr, ly = Math.sin(am)*lr;
    paths += `<path class="pie-wedge" d="${d}" onclick="execPie(${i})"></path>`;
    paths += `<text class="pie-label" x="${lx.toFixed(1)}" y="${(ly - (pieActions[i].kbd?5:0)).toFixed(1)}">${pieActions[i].label}</text>`;
    if (pieActions[i].kbd) paths += `<text class="pie-kbd" x="${lx.toFixed(1)}" y="${(ly+8).toFixed(1)}">${pieActions[i].kbd}</text>`;
  }
  paths += `<circle class="pie-center" cx="0" cy="0" r="${rIn - 3}" onclick="closePieMenu()"></circle>`;
  paths += `<text class="pie-label" x="0" y="1" style="font-size:9px;fill:#8492a8;">ESC</text>`;
  svg.innerHTML = paths;
  document.getElementById('pieOverlay').classList.add('open');
}
function closePieMenu() { document.getElementById('pieOverlay').classList.remove('open'); }
function execPie(i) { const act = pieActions[i]; closePieMenu(); if (act) act.run(); }

// ===================== Section Analysis Controls =====================
function setSectionAxis(axis) { APP.section.axis = axis; syncSectionBounds(); updateSectionUi(); }
function syncSectionBounds() {
  let mn=[-4,-4,-2], mx=[4,4,4], any=false;
  for (const b of APP.bodies) {
    if (!b.visible) continue;
    if (!any) { mn = b.aabb.slice(0,3); mx = b.aabb.slice(3,6); any = true; }
    else for (let k=0;k<3;k++) { mn[k]=Math.min(mn[k],b.aabb[k]); mx[k]=Math.max(mx[k],b.aabb[k+3]); }
  }
  const ax = Math.max(0, APP.section.axis - 1);
  const sl = document.getElementById('secSlider');
  if (sl) {
    sl.min = (mn[ax] - 0.5).toFixed(2); sl.max = (mx[ax] + 0.5).toFixed(2);
    if (APP.section.pos < parseFloat(sl.min) || APP.section.pos > parseFloat(sl.max)) APP.section.pos = (mn[ax] + mx[ax]) * 0.5;
    sl.value = APP.section.pos.toFixed(2);
    document.getElementById('secPosVal').textContent = APP.section.axis === 0 ? 'Off' : APP.section.pos.toFixed(2);
  }
}
function updateSectionUi() {
  const ax = APP.section.axis;
  document.getElementById('secPosVal').textContent = ax === 0 ? 'Off' : APP.section.pos.toFixed(2);
  ['secOff','secX','secY','secZ'].forEach((id, i) => {
    document.getElementById(id).className = 'btn' + (ax === i ? (i===0?' btn-primary':' btn-orange') : '');
  });
}

// ===================== Interactive 2D Sketch Modal =====================
let sketchPts = [[-2,-1.5],[2.5,-1.5],[2.5,0.5],[0.5,0.5],[0.5,2.0],[-2,2.0]];
let sketchTargetFace = null, faceSketchOp = 'cut', sketchScale = 42;
const skCanvas = document.getElementById('sketchCanvas'), skCtx = skCanvas.getContext('2d');

function openWorldSketchModal() {
  sketchTargetFace = null; sketchScale = 42;
  document.getElementById('skHeader').textContent = '2D World XY Sketch Plane (Click Grid — 0.25u Snap)';
  document.getElementById('skFaceModeWrap').style.display = 'none';
  document.getElementById('skZWrap').style.display = 'flex';
  document.getElementById('skSubmitBtn').textContent = 'Extrude Profile to 3D Solid (E)';
  document.getElementById('skPresets').innerHTML = `
    <button class="btn" onclick="setSketchPreset('l_shape')">L-Bracket</button>
    <button class="btn" onclick="setSketchPreset('hex')">Hexagon</button>
    <button class="btn" onclick="setSketchPreset('star')">Star Gear</button>
    <button class="btn btn-gold" onclick="extrudeGcsBracket()">GCS Bracket</button>`;
  document.getElementById('sketchModal').classList.add('open');
  setSketchTab('free'); drawSketchCanvas();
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
  document.getElementById('skHeader').textContent = `Sketch on Face #${faceIndex} of ${body.name}`;
  document.getElementById('skFaceModeWrap').style.display = 'block';
  setFaceSketchOp('cut');
  document.getElementById('skZWrap').style.display = 'none';
  document.getElementById('skDepth').value = '0.8'; document.getElementById('skDepthVal').textContent = '0.80';
  document.getElementById('skDraft').value = '0.0'; document.getElementById('skDraftVal').textContent = '0.0°';
  document.getElementById('skPresets').innerHTML = `
    <button class="btn" onclick="setFacePreset('rect')">Centered Rect</button>
    <button class="btn" onclick="setFacePreset('oct')">Octagon</button>
    <button class="btn" onclick="setFacePreset('slot')">Slot</button>
    <button class="btn" onclick="setFacePreset('l_small')">L-Pocket</button>`;
  document.getElementById('sketchModal').classList.add('open');
  setSketchTab('free'); drawSketchCanvas();
}
function setFaceSketchOp(op) {
  faceSketchOp = op;
  document.getElementById('skModeCut').className = 'btn ' + (op === 'cut' ? 'btn-orange' : '');
  document.getElementById('skModeBoss').className = 'btn ' + (op === 'boss' ? 'btn-primary' : '');
  document.getElementById('skSubmitBtn').textContent = op === 'boss' ? 'Extrude Boss (+ Union)' : 'Cut Pocket (− Difference)';
}
function setFacePreset(kind) {
  let maxExt = 1.6;
  if (sketchTargetFace && sketchTargetFace.refPoly.length) { maxExt = 0.5; for (const [x,y] of sketchTargetFace.refPoly) maxExt = Math.max(maxExt, Math.abs(x), Math.abs(y)); }
  const r = +(maxExt * 0.48).toFixed(2);
  if (kind === 'rect') sketchPts = [[-r,-r*0.75],[r,-r*0.75],[r,r*0.75],[-r,r*0.75]];
  else if (kind === 'oct') { sketchPts = []; for (let k=0;k<8;k++) { const a=k*Math.PI/4; sketchPts.push([+(r*Math.cos(a)).toFixed(2), +(r*Math.sin(a)).toFixed(2)]); } }
  else if (kind === 'slot') sketchPts = [[-r*1.1,-r*0.35],[r*1.1,-r*0.35],[r*1.1,r*0.35],[-r*1.1,r*0.35]];
  else sketchPts = [[-r,-r],[r,-r],[r,0],[0,0],[0,r],[-r,r]];
  drawSketchCanvas();
}
function closeSketch() { document.getElementById('sketchModal').classList.remove('open'); }
function sketchUndoPt() { sketchPts.pop(); drawSketchCanvas(); }
function sketchClear() { sketchPts = []; drawSketchCanvas(); }
function setSketchPreset(kind) {
  if (kind === 'l_shape') sketchPts = [[-2,-1.5],[2.5,-1.5],[2.5,0.2],[0.2,0.2],[0.2,2.2],[-2,2.2]];
  else if (kind === 'hex') { sketchPts = []; for (let k=0;k<6;k++) { const a=k*Math.PI/3; sketchPts.push([+(2.2*Math.cos(a)).toFixed(2), +(2.2*Math.sin(a)).toFixed(2)]); } }
  else if (kind === 'star') { sketchPts = []; for (let k=0;k<10;k++) { const a=k*Math.PI/5, r=(k%2===0)?2.4:1.1; sketchPts.push([+(r*Math.cos(a)).toFixed(2), +(r*Math.sin(a)).toFixed(2)]); } }
  drawSketchCanvas();
}
function drawSketchCanvas() {
  const W = skCanvas.width, H = skCanvas.height, sc = sketchScale;
  const toPx = ([x,y]) => [W*0.5 + x*sc, H*0.5 - y*sc];
  skCtx.clearRect(0, 0, W, H);
  const maxG = Math.ceil(Math.max(W, H) / (2 * sc)) + 1, step = sc > 60 ? 0.25 : 0.5;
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
    if (sketchPts.length >= 3) { skCtx.closePath(); skCtx.fillStyle = (sketchTargetFace && faceSketchOp === 'cut') ? 'rgba(251,146,60,0.18)' : 'rgba(56,189,248,0.16)'; skCtx.fill(); }
    skCtx.strokeStyle = (sketchTargetFace && faceSketchOp === 'cut') ? '#fb923c' : '#38bdf8'; skCtx.lineWidth = 2; skCtx.stroke();
    sketchPts.forEach((p, i) => { const [px, py] = toPx(p); skCtx.beginPath(); skCtx.arc(px, py, 4.5, 0, Math.PI*2); skCtx.fillStyle = i===0 ? '#fbbf24' : '#eaf0f8'; skCtx.fill(); });
  }
  document.getElementById('skPtCount').textContent = sketchPts.length + ' pts';
}
skCanvas.onclick = e => {
  const rect = skCanvas.getBoundingClientRect();
  const px = (e.clientX - rect.left) * (skCanvas.width / rect.width), py = (e.clientY - rect.top) * (skCanvas.height / rect.height);
  const snap = sketchScale > 60 ? 4 : 2;
  sketchPts.push([Math.round(((px - skCanvas.width*0.5) / sketchScale) * snap) / snap, Math.round(((skCanvas.height*0.5 - py) / sketchScale) * snap) / snap]);
  drawSketchCanvas();
};
function submitSketchModal() {
  if (sketchPts.length < 3) { setToast('Click at least 3 points on the sketch grid', true); return; }
  const flat = []; sketchPts.forEach(([x,y]) => flat.push(x, y));
  const depth = parseFloat(document.getElementById('skDepth').value), draft_deg = parseFloat(document.getElementById('skDraft').value);
  if (sketchTargetFace) {
    const { bodyId, faceIndex } = sketchTargetFace; closeSketch();
    runCmd({ op:'sketch_on_face', id:bodyId, face_index:faceIndex, points:flat, depth, draft_deg, mode:faceSketchOp }).then(() => { APP.pickedFace = null; renderInspector(); renderContextBar(); });
  } else {
    const z = parseFloat(document.getElementById('skZ').value) || 0; closeSketch();
    runCmd({ op:'create_sketch_extrude', preset:'custom', points:flat, depth, draft_deg, z }).then(d => { if (d && d.bodies.length) selectBody(d.bodies[d.bodies.length - 1].id, false); });
  }
}
function extrudeGcsBracket() {
  const depth = parseFloat(document.getElementById('skDepth').value), draft_deg = parseFloat(document.getElementById('skDraft').value), z = parseFloat(document.getElementById('skZ').value) || 0;
  closeSketch();
  runCmd({ op:'create_sketch_extrude', preset:'bracket', w:5.4, h:3.8, chamfer:1.15, depth, draft_deg, z }).then(d => { if (d && d.bodies.length) selectBody(d.bodies[d.bodies.length - 1].id, false); });
}
let gcsState = { w: 4.8, h: 3.4, chamfer: 1.0, angle_deg: 45, stem_w: 1.6, flange_h: 1.0, leg: 1.3 }, gcsTimer = null;
function setSketchTab(tab) {
  const isGcs = tab === 'gcs';
  document.getElementById('skTabFree').className = 'btn ' + (!isGcs ? 'btn-primary' : '');
  document.getElementById('skTabGcs').className = 'btn ' + (isGcs ? 'btn-gold' : '');
  document.getElementById('skFreePanel').style.display = isGcs ? 'none' : 'flex';
  document.getElementById('skGcsPanel').style.display = isGcs ? 'flex' : 'none';
  if (isGcs) { renderGcsSliders(); solveGcsLive(); }
}
function gcsSlider(id, label, val, min, max, step) {
  return `<div class="field"><label>${label}: <b id="gv_${id}">${Number(val).toFixed(2)}</b></label><input type="range" min="${min}" max="${max}" step="${step}" value="${val}" oninput="gcsState.${id}=parseFloat(this.value);document.getElementById('gv_${id}').textContent=gcsState.${id}.toFixed(2);scheduleGcsSolve();" /></div>`;
}
function renderGcsSliders() {
  const tpl = document.getElementById('gcsTpl').value, wrap = document.getElementById('gcsSliders'), maxDim = sketchTargetFace ? 4.0 : 8.0;
  if (tpl === 't_slot') wrap.innerHTML = gcsSlider('w','Flange Width',gcsState.w,1.6,maxDim,0.1)+gcsSlider('h','Total Height',gcsState.h,1.4,maxDim*0.85,0.1)+gcsSlider('stem_w','Stem Width',gcsState.stem_w,0.5,maxDim*0.6,0.1)+gcsSlider('flange_h','Flange Thick',gcsState.flange_h,0.35,maxDim*0.4,0.05);
  else if (tpl === 'l_angle') wrap.innerHTML = gcsSlider('w','Base Width',gcsState.w,1.6,maxDim,0.1)+gcsSlider('h','Side Height',gcsState.h,1.6,maxDim,0.1)+gcsSlider('leg','Equal Leg',gcsState.leg,0.4,maxDim*0.45,0.05);
  else wrap.innerHTML = gcsSlider('w','Width',gcsState.w,1.6,maxDim,0.1)+gcsSlider('h','Height',gcsState.h,1.6,maxDim,0.1)+gcsSlider('chamfer','Chamfer Leg',gcsState.chamfer,0.25,maxDim*0.35,0.05)+gcsSlider('angle_deg','Angle (°)',gcsState.angle_deg,25,65,1);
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

// ===================== WebGL2 Renderer (Transparent Studio Vignette, 3-Mode Curvature, Tintable MatCaps, Combs, CPlanes) =====================
const canvas = document.getElementById('glCanvas');
const gl = canvas.getContext('webgl2', { antialias: true, alpha: true, premultipliedAlpha: false });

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
uniform vec3 uCamPos; uniform vec3 uColor; uniform vec3 uTint; uniform float uAlpha;
uniform int uMode; uniform int uSelState;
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
  float spec = pow(max(dot(N, normalize(L1 + V)), 0.0), 46.0);
  vec3 base = uColor * uTint;
  if (uSelState == 1) base = mix(base, vec3(0.26, 0.80, 0.99), 0.28);
  else if (uSelState == 2) base = mix(base, vec3(0.99, 0.58, 0.20), 0.34);

  if (uClipAxis > 0 && !gl_FrontFacing) {
    fragColor = vec4(vec3(0.96, 0.52, 0.16) * (0.45 + 0.50 * ndl1), 1.0);
    return;
  }
  if (uMode == 0) {
    vec3 col = base * (0.26 + 0.22 * hemi + 0.62 * ndl1 + 0.22 * ndl2) + vec3(0.26) * spec + vec3(0.18, 0.26, 0.36) * fres;
    fragColor = vec4(col, uAlpha);
  } else if (uMode == 1) {
    vec3 R = reflect(-V, N);
    float s = sin(acos(clamp(R.z, -1.0, 1.0)) * 16.0);
    float aa = max(fwidth(s), 0.02);
    float band = smoothstep(-aa, aa, s);
    fragColor = vec4(mix(vec3(0.06,0.07,0.10), vec3(0.95,0.97,1.0), band) * (0.88 + 0.12 * ndl1), uAlpha);
  } else if (uMode == 7) {
    float cc1 = pow(max(dot(N, normalize(L1 + V)), 0.0), 140.0) * 0.95;
    float cc2 = pow(max(dot(N, normalize(L2 + V)), 0.0), 65.0) * 0.40;
    vec3 col = mix(base, vec3(0.92, 0.94, 0.98) * uTint, 0.36) * (0.24 + 0.20 * hemi + 0.62 * ndl1) + vec3(1.0) * (cc1 + cc2) + vec3(0.28, 0.45, 0.68) * fres * 0.65;
    fragColor = vec4(col, uAlpha);
  } else if (uMode == 8) {
    vec3 R = reflect(-V, N);
    float h = smoothstep(-0.12, 0.14, R.z);
    vec3 ground = mix(vec3(0.10, 0.12, 0.16), vec3(0.32, 0.36, 0.42), clamp(R.z + 1.0, 0.0, 1.0));
    vec3 sky = mix(vec3(0.88, 0.93, 1.0), vec3(0.24, 0.36, 0.56), pow(max(R.z, 0.0), 0.55));
    float strip = smoothstep(0.86, 0.97, dot(R, normalize(vec3(0.4, 0.6, 0.7))));
    vec3 env = mix(ground, sky, h) + vec3(0.9) * strip;
    fragColor = vec4(env * mix(uTint, base + vec3(0.32), 0.24), uAlpha);
  } else if (uMode == 3) {
    // Mode 1: Gaussian Curvature K = k1 * k2
    fragColor = vec4(turbo(vKH.x * 8.0) * (0.68 + 0.32 * ndl1), uAlpha);
  } else if (uMode == 9) {
    // Mode 2: Mean Curvature H = 0.5 * (k1 + k2)
    fragColor = vec4(turbo(vKH.y * 3.5) * (0.68 + 0.32 * ndl1), uAlpha);
  } else if (uMode == 10) {
    // Mode 3: Max Principal Curvature max(|k1|, |k2|) = |H| + sqrt(max(0, H^2 - K))
    float maxK = abs(vKH.y) + sqrt(max(0.0, vKH.y * vKH.y - vKH.x));
    fragColor = vec4(turbo(maxK * 2.2 - 1.0) * (0.68 + 0.32 * ndl1), uAlpha);
  } else if (uMode == 4) {
    fragColor = vec4(N * 0.5 + 0.5, uAlpha);
  } else {
    fragColor = vec4(base * (0.35 + 0.55 * ndl1) + vec3(0.2, 0.5, 0.8) * fres, 0.40);
  }
}`;

const VS_LINE = `#version 300 es
layout(location=0) in vec3 aPos;
uniform mat4 uVP; uniform mat4 uModel;
void main() { gl_Position = uVP * (uModel * vec4(aPos, 1.0)); }`;
const FS_LINE = `#version 300 es
precision highp float; uniform vec4 uColor; out vec4 fragColor;
void main() { fragColor = uColor; }`;

const VS_PT = `#version 300 es
layout(location=0) in vec3 aPos;
uniform mat4 uVP; uniform mat4 uModel; uniform float uSize;
void main() { gl_Position = uVP * (uModel * vec4(aPos, 1.0)); gl_PointSize = uSize; }`;
const FS_PT = `#version 300 es
precision highp float; uniform vec4 uColor; out vec4 fragColor;
void main() {
  vec2 c = gl_PointCoord - vec2(0.5); float r = length(c); if (r > 0.5) discard;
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
for (let i=-12; i<=12; i++) { if (i === 0) continue; gridVerts.push(i,-12,0, i,12,0, -12,i,0, 12,i,0); }
const gridGpu = buildLineVao(gridVerts);
const axisX = buildLineVao([-12,0,0, 12,0,0]), axisY = buildLineVao([0,-12,0, 0,12,0]), axisZ = buildLineVao([0,0,0, 0,0,5]);

const dynEdgeVao = gl.createVertexArray();
gl.bindVertexArray(dynEdgeVao);
const dynEdgeBuf = gl.createBuffer();
gl.bindBuffer(gl.ARRAY_BUFFER, dynEdgeBuf);
gl.enableVertexAttribArray(0); gl.vertexAttribPointer(0, 3, gl.FLOAT, false, 0, 0);

function rebuildAllGpuBuffers() {
  for (const g of APP.gpuBodies.values()) {
    gl.deleteVertexArray(g.vao); gl.deleteVertexArray(g.edgeVao); gl.deleteVertexArray(g.cageVao);
    if (g.combVao) gl.deleteVertexArray(g.combVao);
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
    const combs = new Float32Array(decodeB64(b.combs).buffer);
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
      wireIdx[w] = idx[t]; wireIdx[w+1] = idx[t+1]; wireIdx[w+2] = idx[t+1]; wireIdx[w+3] = idx[t+2]; wireIdx[w+4] = idx[t+2]; wireIdx[w+5] = idx[t];
    }
    const wireVao = gl.createVertexArray(); gl.bindVertexArray(wireVao);
    gl.bindBuffer(gl.ARRAY_BUFFER, posBuf); gl.enableVertexAttribArray(0); gl.vertexAttribPointer(0, 3, gl.FLOAT, false, 0, 0);
    const wireIbo = gl.createBuffer(); bufs.push(wireIbo);
    gl.bindBuffer(gl.ELEMENT_ARRAY_BUFFER, wireIbo); gl.bufferData(gl.ELEMENT_ARRAY_BUFFER, wireIdx, gl.STATIC_DRAW);

    const makePtsOrLines = (arr) => {
      const v = gl.createVertexArray(); gl.bindVertexArray(v);
      const bf = gl.createBuffer(); bufs.push(bf);
      gl.bindBuffer(gl.ARRAY_BUFFER, bf); gl.bufferData(gl.ARRAY_BUFFER, arr, gl.STATIC_DRAW);
      gl.enableVertexAttribArray(0); gl.vertexAttribPointer(0, 3, gl.FLOAT, false, 0, 0);
      return v;
    };
    const edgeVao = makePtsOrLines(edges), cageVao = makePtsOrLines(cage), combVao = makePtsOrLines(combs), cvVao = makePtsOrLines(cvs);

    const faceMap = new Map();
    if (b.faces) for (const fm of b.faces) {
      const segArr = new Float32Array(decodeB64(fm.segs).buffer);
      faceMap.set(fm.i, { vao: makePtsOrLines(segArr), count: segArr.length / 3 });
    }
    APP.gpuBodies.set(b.id, {
      vao, ibo, triCount: idx.length, wireVao, wireIbo, wireCount: wireIdx.length,
      edgeVao, edgeCount: edges.length/3, edges, cageVao, cageCount: cage.length/3,
      combVao, combCount: combs.length/3, cvVao, cvCount: cvs.length/3, cvs, faceMap, bufs, pos, idx, tface
    });
  }
}

// ===================== 3D Math, Picking (Faces, Edges, Curves & CVs) =====================
function mat4Mul(a, b) {
  const o = new Float32Array(16);
  for (let c=0;c<4;c++) for (let r=0;r<4;r++) o[c*4+r] = a[r]*b[c*4] + a[4+r]*b[c*4+1] + a[8+r]*b[c*4+2] + a[12+r]*b[c*4+3];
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
  let zx=eye[0]-ctr[0], zy=eye[1]-ctr[1], zz=eye[2]-ctr[2], zl=Math.hypot(zx,zy,zz)||1; zx/=zl; zy/=zl; zz/=zl;
  let xx=up[1]*zz-up[2]*zy, xy=up[2]*zx-up[0]*zz, xz=up[0]*zy-up[1]*zx, xl=Math.hypot(xx,xy,xz)||1; xx/=xl; xy/=xl; xz/=xl;
  let yx=zy*xz-zz*xy, yy=zz*xx-zx*xz, yz=zx*xy-zy*xx;
  return new Float32Array([xx,yx,zx,0, xy,yy,zy,0, xz,yz,zz,0, -(xx*eye[0]+xy*eye[1]+xz*eye[2]), -(yx*eye[0]+yy*eye[1]+yz*eye[2]), -(zx*eye[0]+zy*eye[1]+zz*eye[2]), 1]);
}
function mat4Translate(dx, dy, dz) { return new Float32Array([1,0,0,0, 0,1,0,0, 0,0,1,0, dx,dy,dz,1]); }
function mat4RotatePivot(pivot, axis, rad) {
  const c = Math.cos(rad), s = Math.sin(rad), t = 1 - c, [x,y,z] = axis;
  const r00=t*x*x+c, r01=t*x*y-s*z, r02=t*x*z+s*y, r10=t*x*y+s*z, r11=t*y*y+c, r12=t*y*z-s*x, r20=t*x*z-s*y, r21=t*y*z+s*x, r22=t*z*z+c;
  const [px,py,pz] = pivot;
  return new Float32Array([r00,r10,r20,0, r01,r11,r21,0, r02,r12,r22,0, px-(r00*px+r01*py+r02*pz), py-(r10*px+r11*py+r12*pz), pz-(r20*px+r21*py+r22*pz), 1]);
}
function mat4ScalePivot(pivot, sx, sy, sz) {
  const [px,py,pz] = pivot;
  return new Float32Array([sx,0,0,0, 0,sy,0,0, 0,0,sz,0, px*(1-sx), py*(1-sy), pz*(1-sz), 1]);
}
function bodyModelMatrix(id) {
  if (gizmoDrag && gizmoDrag.kind === 'move' && gizmoDrag.bodyId === id) return mat4Translate(gizmoDrag.axis[0]*gizmoDrag.value, gizmoDrag.axis[1]*gizmoDrag.value, gizmoDrag.axis[2]*gizmoDrag.value);
  const m = APP.modal;
  if (m && m.ids && m.ids.includes(id)) {
    if (m.kind === 'move') return mat4Translate(m.vec[0], m.vec[1], m.vec[2]);
    if (m.kind === 'rotate') return mat4RotatePivot(m.pivot, m.axis==='X'?[1,0,0]:m.axis==='Y'?[0,1,0]:[0,0,1], m.value * Math.PI / 180);
    if (m.kind === 'scale') { const s = Math.max(0.05, Math.min(20, m.value)); return mat4ScalePivot(m.pivot, (m.axis==='XYZ'||m.axis==='X')?s:1, (m.axis==='XYZ'||m.axis==='Y')?s:1, (m.axis==='XYZ'||m.axis==='Z')?s:1); }
  }
  return MAT4_ID;
}
function projectToScreen(pt, mvp, rect) {
  const x = pt[0], y = pt[1], z = pt[2];
  const cx = mvp[0]*x + mvp[4]*y + mvp[8]*z + mvp[12], cy = mvp[1]*x + mvp[5]*y + mvp[9]*z + mvp[13];
  const cz = mvp[2]*x + mvp[6]*y + mvp[10]*z + mvp[14], cw = mvp[3]*x + mvp[7]*y + mvp[11]*z + mvp[15];
  if (cw <= 1e-4) return null;
  return [rect.left + (cx/cw*0.5+0.5)*rect.width, rect.top + (1-(cy/cw*0.5+0.5))*rect.height, cz/cw];
}
function pickCvAtScreen(clientX, clientY) {
  if (!APP.lastMvp) return null;
  const rect = canvas.getBoundingClientRect(); let best = null;
  for (const b of APP.bodies) {
    if (!b.visible || b.locked) continue;
    const g = APP.gpuBodies.get(b.id); if (!g || !g.cvCount) continue;
    for (let i = 0; i < g.cvCount; i++) {
      const pt = [g.cvs[i*3], g.cvs[i*3+1], g.cvs[i*3+2]];
      const sp = projectToScreen(pt, APP.lastMvp, rect); if (!sp) continue;
      const d = Math.hypot(clientX - sp[0], clientY - sp[1]);
      if (d <= 15.0) { const score = d + sp[2] * 5.0; if (!best || score < best.score) best = { score, bodyId: b.id, cvIndex: i, pt }; }
    }
  }
  return best;
}
function pickCurveBodyAtScreen(clientX, clientY) {
  if (!APP.lastMvp) return null;
  const rect = canvas.getBoundingClientRect(); let best = null;
  for (const b of APP.bodies) {
    if (!b.visible || b.locked || !b.rep || b.rep.cat !== 'curve') continue;
    const g = APP.gpuBodies.get(b.id); if (!g || !g.edgeCount) continue;
    for (let i = 0; i + 5 < g.edges.length; i += 6) {
      const pa = projectToScreen([g.edges[i], g.edges[i+1], g.edges[i+2]], APP.lastMvp, rect);
      const pb = projectToScreen([g.edges[i+3], g.edges[i+4], g.edges[i+5]], APP.lastMvp, rect);
      if (!pa || !pb) continue;
      const vx = pb[0]-pa[0], vy = pb[1]-pa[1], l2 = vx*vx+vy*vy;
      let t = l2 > 1e-6 ? ((clientX-pa[0])*vx + (clientY-pa[1])*vy)/l2 : 0;
      t = Math.max(0, Math.min(1, t));
      const d = Math.hypot(clientX - (pa[0]+t*vx), clientY - (pa[1]+t*vy));
      if (d <= 13.0) { const score = d + (pa[2]+t*(pb[2]-pa[2])) * 4.0; if (!best || score < best.score) best = { score, bodyId: b.id }; }
    }
  }
  return best;
}
function pickEdgeAtScreen(clientX, clientY) {
  if (!APP.lastMvp) return null;
  const rect = canvas.getBoundingClientRect(); let best = null;
  for (const b of APP.bodies) {
    if (!b.visible || b.locked || !b.pick_edges || !b.pick_edges.length) continue;
    for (const e of b.pick_edges) {
      const pa = projectToScreen(e.a, APP.lastMvp, rect), pb = projectToScreen(e.b, APP.lastMvp, rect);
      if (!pa || !pb) continue;
      const vx = pb[0]-pa[0], vy = pb[1]-pa[1], len2 = vx*vx + vy*vy;
      let t = len2 > 1e-6 ? ((clientX-pa[0])*vx + (clientY-pa[1])*vy) / len2 : 0;
      t = Math.max(0, Math.min(1, t));
      const dist = Math.hypot(clientX - (pa[0]+t*vx), clientY - (pa[1]+t*vy));
      if (dist <= 13.0) { const score = dist + (pa[2]+t*(pb[2]-pa[2])) * 6.0; if (!best || score < best.score) best = { score, bodyId: b.id, edgeIndex: e.i }; }
    }
  }
  return best;
}
function getCameraBasis() {
  const eye = [cam.target[0] + cam.dist*Math.cos(cam.pitch)*Math.cos(cam.yaw), cam.target[1] + cam.dist*Math.cos(cam.pitch)*Math.sin(cam.yaw), cam.target[2] + cam.dist*Math.sin(cam.pitch)];
  let fx=cam.target[0]-eye[0], fy=cam.target[1]-eye[1], fz=cam.target[2]-eye[2], fl=Math.hypot(fx,fy,fz)||1; fx/=fl; fy/=fl; fz/=fl;
  let rx=fy, ry=-fx, rz=0, rl=Math.hypot(rx,ry,rz)||1; rx/=rl; ry/=rl; rz/=rl;
  let ux=ry*fz-rz*fy, uy=rz*fx-rx*fz, uz=rx*fy-ry*fx;
  return { eye, fwd:[fx,fy,fz], right:[rx,ry,rz], up:[ux,uy,uz] };
}
function rayTriIntersect(orig, dir, v0, v1, v2) {
  const e1=[v1[0]-v0[0],v1[1]-v0[1],v1[2]-v0[2]], e2=[v2[0]-v0[0],v2[1]-v0[1],v2[2]-v0[2]];
  const h=[dir[1]*e2[2]-dir[2]*e2[1], dir[2]*e2[0]-dir[0]*e2[2], dir[0]*e2[1]-dir[1]*e2[0]];
  const a=e1[0]*h[0]+e1[1]*h[1]+e1[2]*h[2]; if (Math.abs(a) < 1e-8) return null;
  const f=1/a, s=[orig[0]-v0[0],orig[1]-v0[1],orig[2]-v0[2]], u=f*(s[0]*h[0]+s[1]*h[1]+s[2]*h[2]);
  if (u < 0 || u > 1) return null;
  const q=[s[1]*e1[2]-s[2]*e1[1], s[2]*e1[0]-s[0]*e1[2], s[0]*e1[1]-s[1]*e1[0]], v=f*(dir[0]*q[0]+dir[1]*q[1]+dir[2]*q[2]);
  if (v < 0 || u + v > 1) return null;
  const t = f*(e2[0]*q[0]+e2[1]*q[1]+e2[2]*q[2]);
  return t > -50.0 ? t : null;
}
function pickAtScreen(clientX, clientY) {
  const rect = canvas.getBoundingClientRect();
  const ndcX = ((clientX - rect.left) / rect.width) * 2 - 1, ndcY = 1 - ((clientY - rect.top) / rect.height) * 2;
  const aspect = rect.width / Math.max(rect.height, 1), tanHalf = Math.tan(0.75 * 0.5);
  const { eye, fwd, right, up } = getCameraBasis();
  let orig, dir;
  if (APP.ortho) {
    const halfH = cam.dist * tanHalf;
    orig = [eye[0]+ndcX*aspect*halfH*right[0]+ndcY*halfH*up[0], eye[1]+ndcX*aspect*halfH*right[1]+ndcY*halfH*up[1], eye[2]+ndcX*aspect*halfH*right[2]+ndcY*halfH*up[2]];
    dir = fwd;
  } else {
    orig = eye;
    let dx = fwd[0] + ndcX*aspect*tanHalf*right[0] + ndcY*tanHalf*up[0], dy = fwd[1] + ndcX*aspect*tanHalf*right[1] + ndcY*tanHalf*up[1], dz = fwd[2] + ndcX*aspect*tanHalf*right[2] + ndcY*tanHalf*up[2];
    const dl = Math.hypot(dx,dy,dz)||1; dir = [dx/dl, dy/dl, dz/dl];
  }
  let best = null;
  for (const b of APP.bodies) {
    if (!b.visible || b.locked) continue;
    const g = APP.gpuBodies.get(b.id); if (!g || !g.triCount) continue;
    const pos = g.pos, idx = g.idx, tf = g.tface;
    for (let t=0; t<idx.length; t+=3) {
      const i0=idx[t]*3, i1=idx[t+1]*3, i2=idx[t+2]*3;
      const hitT = rayTriIntersect(orig, dir, [pos[i0],pos[i0+1],pos[i0+2]], [pos[i1],pos[i1+1],pos[i1+2]], [pos[i2],pos[i2+1],pos[i2+2]]);
      if (hitT !== null && (APP.ortho || hitT > 1e-4) && (!best || hitT < best.t)) best = { t: hitT, bodyId: b.id, faceIndex: tf[t/3] };
    }
  }
  return best;
}
function frameScene() {
  let mn=[1e9,1e9,1e9], mx=[-1e9,-1e9,-1e9], any=false;
  const targets = APP.selectedIds.length ? APP.bodies.filter(b => APP.selectedIds.includes(b.id) && b.visible) : APP.bodies.filter(b => b.visible);
  for (const b of targets) {
    any = true;
    for (let k=0;k<3;k++) { mn[k]=Math.min(mn[k], b.aabb[k]); mx[k]=Math.max(mx[k], b.aabb[k+3]); }
  }
  if (!any) { cam.target=[0,0,1]; cam.dist=12; return; }
  cam.target = [(mn[0]+mx[0])*0.5, (mn[1]+mx[1])*0.5, (mn[2]+mx[2])*0.5];
  cam.dist = Math.max(Math.hypot(mx[0]-mn[0], mx[1]-mn[1], mx[2]-mn[2])*0.5, 1.5) * 2.5;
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
  btn.textContent = APP.ortho ? 'Ortho' : 'Persp';
  btn.classList.toggle('active', APP.ortho);
  setToast(APP.ortho ? 'Orthographic Camera (Num 5)' : 'Perspective Camera (Num 5)');
}

// ===================== Interactive 3D View Cube =====================
const cubeCanvas = document.getElementById('cubeCanvas'), cubeCtx = cubeCanvas.getContext('2d');
let cubeFacesScreen = [], cubeDrag = null, cubeHover = null;
const CUBE_VERTS = [[-1,-1,-1],[1,-1,-1],[1,1,-1],[-1,1,-1],[-1,-1,1],[1,-1,1],[1,1,1],[-1,1,1]];
const CUBE_FACES = [
  { id:'top', label:'TOP', n:[0,0,1], vi:[4,5,6,7] }, { id:'bot', label:'BOT', n:[0,0,-1], vi:[0,3,2,1] },
  { id:'front', label:'FRONT', n:[0,-1,0], vi:[0,1,5,4] }, { id:'back', label:'BACK', n:[0,1,0], vi:[2,3,7,6] },
  { id:'right', label:'RIGHT', n:[1,0,0], vi:[1,2,6,5] }, { id:'left', label:'LEFT', n:[-1,0,0], vi:[3,0,4,7] },
];
function drawViewCube() {
  const W = cubeCanvas.width, H = cubeCanvas.height, cx = W*0.5, cy = H*0.5, sc = 35;
  cubeCtx.clearRect(0, 0, W, H);
  const { fwd, right, up } = getCameraBasis();
  const proj = p => [cx + (p[0]*right[0]+p[1]*right[1]+p[2]*right[2])*sc, cy - (p[0]*up[0]+p[1]*up[1]+p[2]*up[2])*sc, -(p[0]*fwd[0]+p[1]*fwd[1]+p[2]*fwd[2])];
  const o2 = proj([0,0,0]);
  for (const ax of [{ p:[1.65,0,0], c:'#f87171', l:'X' }, { p:[0,1.65,0], c:'#34d399', l:'Y' }, { p:[0,0,1.65], c:'#38bdf8', l:'Z' }]) {
    const p2 = proj(ax.p);
    cubeCtx.strokeStyle = ax.c; cubeCtx.lineWidth = 2; cubeCtx.beginPath(); cubeCtx.moveTo(o2[0], o2[1]); cubeCtx.lineTo(p2[0], p2[1]); cubeCtx.stroke();
    cubeCtx.fillStyle = ax.c; cubeCtx.font = 'bold 12px ui-monospace, sans-serif'; cubeCtx.textAlign = 'center'; cubeCtx.textBaseline = 'middle'; cubeCtx.fillText(ax.l, p2[0], p2[1]);
  }
  const pv = CUBE_VERTS.map(proj), visible = [];
  for (const f of CUBE_FACES) {
    const facing = -(f.n[0]*fwd[0]+f.n[1]*fwd[1]+f.n[2]*fwd[2]); if (facing <= 0.02) continue;
    const pts = f.vi.map(i => pv[i]); visible.push({ f, pts, avgZ: pts.reduce((a,p)=>a+p[2],0)/4, facing });
  }
  visible.sort((a,b) => a.avgZ - b.avgZ); cubeFacesScreen = visible;
  for (const { f, pts, facing } of visible) {
    cubeCtx.beginPath(); pts.forEach((p,i) => i===0 ? cubeCtx.moveTo(p[0],p[1]) : cubeCtx.lineTo(p[0],p[1])); cubeCtx.closePath();
    const isHov = cubeHover === f.id;
    cubeCtx.fillStyle = isHov ? '#38bdf8' : `rgba(${28+Math.round(facing*26)},${35+Math.round(facing*28)},${48+Math.round(facing*36)},0.94)`;
    cubeCtx.fill(); cubeCtx.strokeStyle = isHov ? '#e0f2fe' : 'rgba(255,255,255,0.20)'; cubeCtx.lineWidth = 1.5; cubeCtx.stroke();
    const mx = pts.reduce((a,p)=>a+p[0],0)/4, my = pts.reduce((a,p)=>a+p[1],0)/4;
    cubeCtx.fillStyle = isHov ? '#041320' : '#eaf0f8'; cubeCtx.font = 'bold 14px -apple-system, sans-serif'; cubeCtx.textAlign = 'center'; cubeCtx.textBaseline = 'middle'; cubeCtx.fillText(f.label, mx, my);
  }
}
function hitTestCube(clientX, clientY) {
  const r = cubeCanvas.getBoundingClientRect(), x = (clientX-r.left)*(cubeCanvas.width/r.width), y = (clientY-r.top)*(cubeCanvas.height/r.height);
  for (let i = cubeFacesScreen.length-1; i>=0; i--) {
    const { f, pts } = cubeFacesScreen[i]; let inside = false;
    for (let a=0, b=pts.length-1; a<pts.length; b=a++) {
      const xi=pts[a][0], yi=pts[a][1], xj=pts[b][0], yj=pts[b][1];
      if (((yi>y)!==(yj>y)) && (x < (xj-xi)*(y-yi)/(yj-yi+1e-9)+xi)) inside = !inside;
    }
    if (inside) return f.id;
  }
  return null;
}
cubeCanvas.onmousedown = e => { e.stopPropagation(); cubeDrag = { x:e.clientX, y:e.clientY, sx:e.clientX, sy:e.clientY, moved:false }; };
cubeCanvas.onmousemove = e => {
  if (cubeDrag) {
    const dx = e.clientX - cubeDrag.x, dy = e.clientY - cubeDrag.y;
    if (Math.hypot(e.clientX-cubeDrag.sx, e.clientY-cubeDrag.sy) > 3) cubeDrag.moved = true;
    cubeDrag.x = e.clientX; cubeDrag.y = e.clientY;
    cam.yaw -= dx * 0.012; cam.pitch = Math.max(-1.53, Math.min(1.53, cam.pitch + dy * 0.012));
  } else cubeHover = hitTestCube(e.clientX, e.clientY);
};
cubeCanvas.onmouseleave = () => { cubeHover = null; };
cubeCanvas.onmouseup = e => { if (cubeDrag && !cubeDrag.moved) { const id = hitTestCube(e.clientX, e.clientY); if (id) snapView(id); } cubeDrag = null; };

// ===================== Viewport Input, 3D Gizmos & Modal Mouse Driving =====================
let drag = null, gizmoDrag = null, hoveredGizmoAxis = null;
function getActiveGizmoHandles() {
  if (APP.modal) return [];
  const len = Math.max(1.15, cam.dist * 0.14);
  if (APP.pickedFace) {
    const b = APP.bodies.find(x => x.id === APP.pickedFace.bodyId);
    const fm = b && b.faces ? b.faces.find(f => f.i === APP.pickedFace.faceIndex) : null;
    if (b && fm) {
      const n = fm.n, c = fm.c;
      return [{ kind:'push_pull', bodyId:b.id, faceIndex:fm.i, axisName:'Normal', origin:c, axis:n, tip:[c[0]+n[0]*len,c[1]+n[1]*len,c[2]+n[2]*len], color:[1.0,0.58,0.14,1.0] }];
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
  const handles = getActiveGizmoHandles(); if (!handles.length) return null;
  const rect = canvas.getBoundingClientRect(); let best = null;
  for (const h of handles) {
    const pa = projectToScreen(h.origin, APP.lastMvp, rect), pb = projectToScreen(h.tip, APP.lastMvp, rect);
    if (!pa || !pb) continue;
    const vx = pb[0]-pa[0], vy = pb[1]-pa[1], len2 = vx*vx + vy*vy;
    let t = len2 > 1e-6 ? ((clientX-pa[0])*vx + (clientY-pa[1])*vy) / len2 : 0;
    t = Math.max(0.08, Math.min(1.12, t));
    const dist = Math.hypot(clientX - (pa[0]+t*vx), clientY - (pa[1]+t*vy));
    if (dist <= 16.0 && (!best || dist < best.dist)) best = { dist, handle: h };
  }
  return best ? best.handle : null;
}
function buildArrowSegments(origin, tip, axis) {
  const len = Math.hypot(tip[0]-origin[0], tip[1]-origin[1], tip[2]-origin[2]) || 1, hs = len * 0.20, hr = len * 0.085;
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
  if (APP.openPop) toggleTopPop(null);
  if (APP.modal && e.button === 0 && !e.altKey) { confirmModal(); return; }
  if (e.button === 0 && !e.altKey) {
    const gh = pickGizmoAtScreen(e.clientX, e.clientY);
    if (gh && APP.lastMvp) {
      const rect = canvas.getBoundingClientRect();
      const p0 = projectToScreen(gh.origin, APP.lastMvp, rect);
      const p1 = projectToScreen([gh.origin[0]+gh.axis[0], gh.origin[1]+gh.axis[1], gh.origin[2]+gh.axis[2]], APP.lastMvp, rect);
      if (p0 && p1) {
        const vx = p1[0]-p0[0], vy = p1[1]-p0[1], l2 = Math.max(vx*vx+vy*vy, 1.0);
        gizmoDrag = { kind:gh.kind, bodyId:gh.bodyId, faceIndex:gh.faceIndex, axis:gh.axis, axisName:gh.axisName, origin:gh.origin, startX:e.clientX, startY:e.clientY, screenAxis:[vx/l2, vy/l2], value:0.0 };
        canvas.style.cursor = 'grabbing'; return;
      }
    }
  }
  const isPan = (e.button === 2) || (e.button === 1 && e.shiftKey) || (e.button === 0 && e.altKey);
  drag = { x:e.clientX, y:e.clientY, startX:e.clientX, startY:e.clientY, moved:false, button:e.button, pan:isPan };
};

window.onmousemove = e => {
  APP.lastMouse = { x: e.clientX, y: e.clientY };
  if (APP.modal && !drag) {
    const m = APP.modal, dx = e.clientX - m.startX, dy = e.clientY - m.startY, fine = e.shiftKey;
    if (m.kind === 'move' || m.kind === 'move_cv') {
      const scale = cam.dist * 0.0022, { right, up } = getCameraBasis();
      let wx = (dx*right[0]-dy*up[0])*scale, wy = (dx*right[1]-dy*up[1])*scale, wz = (dx*right[2]-dy*up[2])*scale;
      const snap = fine ? 0.02 : 0.08, q = v => Math.round(v / snap) * snap;
      if (m.axis === 'X')      { m.value = q(wx); m.vec = [m.value, 0, 0]; }
      else if (m.axis === 'Y') { m.value = q(wy); m.vec = [0, m.value, 0]; }
      else if (m.axis === 'Z') { m.value = q(wz); m.vec = [0, 0, m.value]; }
      else if (m.axis === 'YZ'){ m.vec = [0, q(wy), q(wz)]; m.value = Math.hypot(m.vec[1], m.vec[2]); }
      else if (m.axis === 'XZ'){ m.vec = [q(wx), 0, q(wz)]; m.value = Math.hypot(m.vec[0], m.vec[2]); }
      else if (m.axis === 'XY'){ m.vec = [q(wx), q(wy), 0]; m.value = Math.hypot(m.vec[0], m.vec[1]); }
      else                     { m.vec = [q(wx), q(wy), q(wz)]; m.value = Math.hypot(m.vec[0], m.vec[1], m.vec[2]); }
    } else if (m.kind === 'rotate') {
      const step = fine ? 1.0 : 5.0; m.value = Math.max(-360, Math.min(360, Math.round((dx * 0.65) / step) * step));
    } else if (m.kind === 'scale') {
      const step = fine ? 0.01 : 0.05; m.value = Math.max(0.1, Math.min(8.0, Math.round((1.0 + dx * 0.006) / step) * step));
    } else if (m.kind === 'bevel') {
      const step = fine ? 0.01 : 0.02; m.value = Math.max(-1.2, Math.min(1.2, Math.round((0.25 + dx * 0.004) / step) * step));
    } else if (m.kind === 'push_pull') {
      const step = fine ? 0.02 : 0.05; m.value = Math.max(-3.0, Math.min(3.5, Math.round((0.50 - dy * 0.008 + dx * 0.004) / step) * step));
    } else if (m.kind === 'shell') {
      const step = fine ? 0.01 : 0.02; m.value = Math.max(0.06, Math.min(1.2, Math.round((0.30 + dx * 0.003) / step) * step));
    } else if (m.kind === 'extrude_curve') {
      const step = fine ? 0.05 : 0.1; m.value = Math.max(0.15, Math.min(12.0, Math.round((2.0 - dy * 0.012 + dx * 0.006) / step) * step));
    } else if (m.kind === 'pipe') {
      const step = fine ? 0.01 : 0.02; m.value = Math.max(0.05, Math.min(2.5, Math.round((0.35 + dx * 0.003) / step) * step));
    } else if (m.kind === 'offset_curve') {
      const step = fine ? 0.02 : 0.05; m.value = Math.max(-4.0, Math.min(4.0, Math.round((0.40 + dx * 0.005) / step) * step));
    }
    const inp = document.getElementById('modalNum');
    if (inp && document.activeElement !== inp) inp.value = m.value.toFixed(m.kind === 'rotate' ? 1 : 2);
    renderContextBar();
    return;
  }
  if (gizmoDrag) {
    const dx = e.clientX - gizmoDrag.startX, dy = e.clientY - gizmoDrag.startY;
    const raw = dx * gizmoDrag.screenAxis[0] + dy * gizmoDrag.screenAxis[1], snap = e.shiftKey ? 0.02 : 0.1;
    gizmoDrag.value = Math.round(raw / snap) * snap;
    const sign = gizmoDrag.value >= 0 ? '+' : '';
    setToast(gizmoDrag.kind === 'move' ? `Drag Move ${gizmoDrag.axisName}: ${sign}${gizmoDrag.value.toFixed(2)}` : `Drag Push/Pull Face #${gizmoDrag.faceIndex}: ${sign}${gizmoDrag.value.toFixed(2)}`);
    return;
  }
  if (!drag) {
    if (e.target === canvas) { const gh = pickGizmoAtScreen(e.clientX, e.clientY); hoveredGizmoAxis = gh ? gh.axisName : null; canvas.style.cursor = gh ? 'pointer' : 'default'; }
    return;
  }
  const dx = e.clientX - drag.x, dy = e.clientY - drag.y;
  if (Math.hypot(e.clientX - drag.startX, e.clientY - drag.startY) > 4) drag.moved = true;
  drag.x = e.clientX; drag.y = e.clientY;
  if (drag.pan) {
    const s = cam.dist * 0.0017, sy = Math.sin(cam.yaw), cy = Math.cos(cam.yaw);
    cam.target[0] -= (dx * (-sy)) * s; cam.target[1] -= (dx * cy) * s; cam.target[2] += dy * s;
  } else if (drag.moved) {
    cam.yaw -= dx * 0.0068; cam.pitch = Math.max(-1.53, Math.min(1.53, cam.pitch + dy * 0.0068));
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
  if (drag && !drag.moved && drag.button === 2 && APP.modal) { drag = null; confirmModal(); return; }
  if (drag && !drag.moved && e.button === 0 && e.target === canvas) {
    APP.createTool = null;
    if (APP.selectMode === 'cv') {
      const cv = pickCvAtScreen(e.clientX, e.clientY);
      APP.pickedCv = cv ? { bodyId: cv.bodyId, cvIndex: cv.cvIndex, pt: cv.pt } : null;
      if (cv) APP.selectedIds = [cv.bodyId];
      renderOutliner(); renderInspector(); renderContextBar(); drag = null; return;
    }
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
          APP.selectedIds = [ehit.bodyId]; APP.pickedFace = null; APP.pickedCv = null;
          APP.pickedEdges = { bodyId: ehit.bodyId, edgeIndices: group };
          if (group.length > 1) setToast(`Tangent Propagation selected ${group.length}-edge smooth chain`);
        }
        renderOutliner(); renderInspector(); renderContextBar(); drag = null; return;
      } else if (APP.selectMode === 'edge') {
        APP.pickedEdges = null; renderOutliner(); renderInspector(); renderContextBar(); drag = null; return;
      }
    }
    // Check 3D Curves first if cursor is directly on an open/closed curve!
    const chit = pickCurveBodyAtScreen(e.clientX, e.clientY);
    if (chit && (APP.selectMode === 'body' || APP.selectMode === 'all')) {
      selectBody(chit.bodyId, e.shiftKey); drag = null; return;
    }
    const hit = pickAtScreen(e.clientX, e.clientY);
    if (!hit) { APP.selectedIds = []; APP.pickedFace = null; APP.pickedEdges = null; APP.pickedCv = null; }
    else if ((APP.selectMode === 'face' || (APP.selectMode === 'all' && hit.faceIndex >= 0)) && hit.faceIndex >= 0) {
      APP.selectedIds = [hit.bodyId]; APP.pickedEdges = null; APP.pickedCv = null;
      APP.pickedFace = { bodyId: hit.bodyId, faceIndex: hit.faceIndex };
    } else {
      selectBody(hit.bodyId, e.shiftKey); drag = null; return;
    }
    renderOutliner(); renderInspector(); renderContextBar();
  }
  drag = null;
};
canvas.onwheel = e => { e.preventDefault(); cam.dist = Math.max(1.2, Math.min(80, cam.dist * Math.exp(e.deltaY * 0.001))); };

// ===================== UI Wiring & Global Keyboard Shortcuts =====================
document.getElementById('modeCv').onclick   = () => setSelectMode('cv');
document.getElementById('modeEdge').onclick = () => setSelectMode('edge');
document.getElementById('modeFace').onclick = () => setSelectMode('face');
document.getElementById('modeBody').onclick = () => setSelectMode('body');
document.getElementById('modeAll').onclick  = () => setSelectMode('all');
document.getElementById('openSketch').onclick = () => { if (APP.pickedFace) openSketchOnFace(APP.pickedFace.bodyId, APP.pickedFace.faceIndex); else openWorldSketchModal(); };

function setShaderMode(mode) {
  APP.shaderMode = mode;
  document.querySelectorAll('[data-shader]').forEach(x => x.classList.toggle('btn-primary', parseInt(x.dataset.shader, 10) === mode));
  document.getElementById('repLegend').classList.toggle('open', mode === 6);
  const labels = { 3:'Gaussian Curvature K', 9:'Mean Curvature H', 10:'Max Principal Curvature', 6:'Geometry Representation Colors', 1:'Zebra Reflection Stripes', 7:'Glossy Ceramic MatCap', 8:'Brushed Chrome MatCap' };
  if (labels[mode]) setToast('Shader: ' + labels[mode]);
  renderInspector();
}
function toggleWire() { APP.showWire = !APP.showWire; document.getElementById('togWire').classList.toggle('btn-primary', APP.showWire); renderInspector(); }
function toggleCombs() {
  APP.showCombs = !APP.showCombs;
  document.getElementById('togCombs').classList.toggle('btn-teal', APP.showCombs);
  setToast(APP.showCombs ? 'Auto-Scale 3D Analytical Curvature Combs ON' : 'Curvature Combs OFF');
  renderInspector();
}

document.getElementById('presetSel').onchange = e => { cancelModal(true); APP.repFilter = 'all'; runCmd({ op: 'preset', preset: e.target.value }, true); };
document.getElementById('togEdges').onclick = e => { APP.showEdges = !APP.showEdges; e.target.classList.toggle('btn-primary', APP.showEdges); };
document.getElementById('togWire').onclick  = () => toggleWire();
document.getElementById('togCage').onclick  = e => { APP.showCage  = !APP.showCage;  e.target.classList.toggle('btn-primary', APP.showCage); };
document.getElementById('togCombs').onclick = () => toggleCombs();
document.querySelectorAll('[data-tool]').forEach(btn => { btn.onclick = () => openToolPanel(btn.dataset.tool); });
document.querySelectorAll('[data-shader]').forEach(btn => { btn.onclick = () => setShaderMode(parseInt(btn.dataset.shader, 10)); });
document.querySelectorAll('.tint-dot').forEach(dot => {
  dot.onclick = () => {
    document.querySelectorAll('.tint-dot').forEach(d => d.classList.remove('active'));
    dot.classList.add('active');
    APP.matTint = dot.dataset.tint.split(',').map(Number);
  };
});
document.getElementById('btnImportStep').onclick = () => { toggleTopPop(null); document.getElementById('stepFileInput').click(); };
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

  if (APP.modal) {
    if (k === 'escape') { e.preventDefault(); cancelModal(); return; }
    if (k === 'enter')  { e.preventDefault(); confirmModal(); return; }
    if (k === 'tab') { e.preventDefault(); const inp = document.getElementById('modalNum'); if (inp) { inp.focus(); inp.select(); } return; }
    if (['move','move_cv','rotate','scale'].includes(APP.modal.kind)) {
      const canPlane = APP.modal.kind === 'move' || APP.modal.kind === 'move_cv';
      if (k === 'x') { e.preventDefault(); setModalAxis(e.shiftKey && canPlane ? 'YZ' : 'X'); return; }
      if (k === 'y') { e.preventDefault(); setModalAxis(e.shiftKey && canPlane ? 'XZ' : 'Y'); return; }
      if (k === 'z') { e.preventDefault(); setModalAxis(e.shiftKey && canPlane ? 'XY' : 'Z'); return; }
    }
    if (APP.modal.kind === 'bevel' && k === 'd') {
      e.preventDefault(); const segs = [6,8,10,12,16];
      APP.modal.segments = segs[(segs.indexOf(APP.modal.segments) + 1) % segs.length];
      renderInspector(); renderContextBar(); return;
    }
    return;
  }

  if (e.ctrlKey && k === 'z') { e.preventDefault(); runCmd({ op: 'undo' }); return; }
  if (e.ctrlKey && k === 'y') { e.preventDefault(); runCmd({ op: 'redo' }); return; }
  if (e.ctrlKey && k === 'g') { e.preventDefault(); doGroupSelected(); return; }
  if (e.altKey  && k === 'g') { e.preventDefault(); doUngroupSelected(); return; }
  if (e.altKey  && k === 'h') { e.preventDefault(); runCmd({ op: 'show_all' }); return; }
  if (e.altKey  && k === 'x') { e.preventDefault(); if (APP.selectedIds.length) openToolPanel('mirror'); else setToast('Select a body to mirror (Alt+X)', true); return; }
  if (e.ctrlKey && k === '1') { e.preventDefault(); convertSelection('cv'); return; }
  if (e.ctrlKey && k === '2') { e.preventDefault(); convertSelection('edge'); return; }
  if (e.ctrlKey && k === '3') { e.preventDefault(); convertSelection('face'); return; }
  if (e.ctrlKey && k === '4') { e.preventDefault(); convertSelection('body'); return; }
  if (e.shiftKey && k === 'q') { e.preventDefault(); openPieMenu(APP.lastMouse.x, APP.lastMouse.y); return; }
  if (e.shiftKey && k === 'd' && APP.selectedIds.length) { e.preventDefault(); runCmd({ op: 'duplicate', ids: APP.selectedIds }); return; }
  if (e.shiftKey && k === 'p') { e.preventDefault(); if (selectedCurves().length >= 2) runCmd({ op:'sweep', ids:APP.selectedIds }); else openToolPanel('sweep'); return; }

  if (e.code === 'Numpad1') { snapView(e.ctrlKey ? 'back' : 'front'); return; }
  if (e.code === 'Numpad3') { snapView(e.ctrlKey ? 'left' : 'right'); return; }
  if (e.code === 'Numpad7') { snapView(e.ctrlKey ? 'bot' : 'top'); return; }
  if (e.code === 'Numpad5') { toggleOrtho(); return; }

  if (k === ' ') { e.preventDefault(); toggleConstructionPlane(); return; }
  if (k === '[') { toggleOutliner(); return; }
  if (k === ']') { toggleInspector(); return; }
  if (k === 'escape') { closePieMenu(); closeSketch(); toggleTopPop(null); APP.createTool = null; APP.selectedIds = []; APP.pickedFace = null; APP.pickedEdges = null; APP.pickedCv = null; renderOutliner(); renderInspector(); renderContextBar(); }
  else if (k === '1') setSelectMode('cv');
  else if (k === '2') setSelectMode('edge');
  else if (k === '3') setSelectMode('face');
  else if (k === '4') setSelectMode('body');
  else if (k === '5') setSelectMode('all');
  else if (k === 'f') { e.preventDefault(); openCommandPalette(); }
  else if (k === 'g') { if (APP.pickedCv) startModalMoveCv(); else if (APP.selectedIds.length) startModalTransform('move'); }
  else if (k === 'r') { if (APP.selectedIds.length) startModalTransform('rotate'); else frameScene(); }
  else if (k === 's' && APP.selectedIds.length) startModalTransform('scale');
  else if (k === 'b' && APP.pickedEdges && APP.pickedEdges.edgeIndices.length) startModalBevel();
  else if (k === 'e') {
    if (APP.pickedFace) startModalPushPull();
    else { const c = selectedCurves()[0]; if (c && c.closed) startModalExtrudeCurve(c.id); }
  }
  else if (k === 'o') {
    if (APP.pickedFace) startModalShell();
    else { const c = selectedCurves()[0]; if (c) startModalOffsetCurve(c.id); }
  }
  else if (k === 'p') { const c = selectedCurves()[0]; if (c) startModalPipe(c.id); else setToast('Select a 3D Curve for Pipe (P)', true); }
  else if (k === 'l') { if (selectedCurves().length >= 2) runCmd({ op:'loft', ids:APP.selectedIds }); else openToolPanel('loft'); }
  else if (k === 'c' && APP.selectedIds.length === 1) openToolPanel('plane_cut');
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
  gl.clearColor(0.0, 0.0, 0.0, 0.0); // Transparent canvas lets CSS radial studio vignette shine through!
  gl.clear(gl.COLOR_BUFFER_BIT | gl.DEPTH_BUFFER_BIT);
  gl.enable(gl.DEPTH_TEST);

  const eye = [cam.target[0]+cam.dist*Math.cos(cam.pitch)*Math.cos(cam.yaw), cam.target[1]+cam.dist*Math.cos(cam.pitch)*Math.sin(cam.yaw), cam.target[2]+cam.dist*Math.sin(cam.pitch)];
  const aspect = w / Math.max(h, 1);
  const proj = APP.ortho ? mat4Ortho(cam.dist * Math.tan(0.75 * 0.5), aspect, -180.0, 250.0) : mat4Persp(0.75, aspect, 0.1, 250.0);
  const vp = mat4Mul(proj, mat4LookAt(eye, cam.target, [0, 0, 1]));
  APP.lastMvp = vp;

  // 1. Subtle Studio Floor Grid & Active Construction Plane Grid (Space)
  gl.useProgram(progLine);
  gl.uniformMatrix4fv(gl.getUniformLocation(progLine, 'uVP'), false, vp);
  gl.uniformMatrix4fv(gl.getUniformLocation(progLine, 'uModel'), false, MAT4_ID);
  const drawL = (g, col) => { gl.uniform4fv(gl.getUniformLocation(progLine, 'uColor'), col); gl.bindVertexArray(g.vao); gl.drawArrays(gl.LINES, 0, g.count); };
  drawL(gridGpu, [1, 1, 1, 0.055]);
  drawL(axisX, [0.88, 0.30, 0.34, 0.55]);
  drawL(axisY, [0.22, 0.80, 0.45, 0.55]);
  drawL(axisZ, [0.26, 0.60, 0.98, 0.68]);

  if (APP.cplane) {
    const cp = APP.cplane, cpSegs = [];
    for (let i = -4; i <= 4; i++) {
      const p0 = [cp.origin[0]+cp.u[0]*i-cp.v[0]*4, cp.origin[1]+cp.u[1]*i-cp.v[1]*4, cp.origin[2]+cp.u[2]*i-cp.v[2]*4];
      const p1 = [cp.origin[0]+cp.u[0]*i+cp.v[0]*4, cp.origin[1]+cp.u[1]*i+cp.v[1]*4, cp.origin[2]+cp.u[2]*i+cp.v[2]*4];
      const q0 = [cp.origin[0]-cp.u[0]*4+cp.v[0]*i, cp.origin[1]-cp.u[1]*4+cp.v[1]*i, cp.origin[2]-cp.u[2]*4+cp.v[2]*i];
      const q1 = [cp.origin[0]+cp.u[0]*4+cp.v[0]*i, cp.origin[1]+cp.u[1]*4+cp.v[1]*i, cp.origin[2]+cp.u[2]*4+cp.v[2]*i];
      cpSegs.push(...p0, ...p1, ...q0, ...q1);
    }
    gl.enable(gl.BLEND); gl.blendFunc(gl.SRC_ALPHA, gl.ONE_MINUS_SRC_ALPHA);
    gl.uniform4fv(gl.getUniformLocation(progLine, 'uColor'), [0.18, 0.88, 0.82, 0.42]);
    gl.bindVertexArray(dynEdgeVao); gl.bindBuffer(gl.ARRAY_BUFFER, dynEdgeBuf);
    gl.bufferData(gl.ARRAY_BUFFER, new Float32Array(cpSegs), gl.DYNAMIC_DRAW);
    gl.drawArrays(gl.LINES, 0, cpSegs.length / 3);
    gl.disable(gl.BLEND);
  }

  // 2. Bodies (Surfaces + Translucent Planar Curve Regions!)
  const xray = APP.shaderMode === 5, repMode = APP.shaderMode === 6;
  gl.useProgram(progSurf);
  gl.uniformMatrix4fv(gl.getUniformLocation(progSurf, 'uVP'), false, vp);
  gl.uniform3fv(gl.getUniformLocation(progSurf, 'uCamPos'), eye);
  gl.uniform3fv(gl.getUniformLocation(progSurf, 'uTint'), APP.matTint);
  gl.uniform1i(gl.getUniformLocation(progSurf, 'uClipAxis'), APP.section.axis);
  gl.uniform1f(gl.getUniformLocation(progSurf, 'uClipPos'), APP.section.pos);
  gl.uniform1f(gl.getUniformLocation(progSurf, 'uClipSign'), APP.section.sign);

  for (const b of APP.bodies) {
    if (!b.visible) continue;
    const g = APP.gpuBodies.get(b.id); if (!g || !g.triCount) continue;
    const isCurveRegion = b.rep && b.rep.cat === 'curve';
    const useBlend = xray || isCurveRegion;
    if (useBlend) { gl.enable(gl.BLEND); gl.blendFunc(gl.SRC_ALPHA, gl.ONE_MINUS_SRC_ALPHA); gl.depthMask(false); }
    const sIdx = APP.selectedIds.indexOf(b.id);
    const selState = repMode ? 0 : (sIdx === 0 ? 1 : (sIdx >= 1 ? 2 : 0));
    const surfCol = isCurveRegion ? [0.16, 0.86, 0.90] : ((repMode && b.rep && b.rep.rgb) ? b.rep.rgb : b.color);

    gl.uniformMatrix4fv(gl.getUniformLocation(progSurf, 'uModel'), false, bodyModelMatrix(b.id));
    gl.uniform3fv(gl.getUniformLocation(progSurf, 'uColor'), surfCol);
    gl.uniform1f(gl.getUniformLocation(progSurf, 'uAlpha'), isCurveRegion ? (sIdx >= 0 ? 0.30 : 0.16) : 1.0);
    gl.uniform1i(gl.getUniformLocation(progSurf, 'uMode'), repMode ? 0 : APP.shaderMode);
    gl.uniform1i(gl.getUniformLocation(progSurf, 'uSelState'), selState);

    gl.bindVertexArray(g.vao); gl.bindBuffer(gl.ELEMENT_ARRAY_BUFFER, g.ibo);
    gl.enable(gl.POLYGON_OFFSET_FILL); gl.polygonOffset(1.1, 1.1);
    gl.drawElements(gl.TRIANGLES, g.triCount, gl.UNSIGNED_INT, 0);
    gl.disable(gl.POLYGON_OFFSET_FILL);
    if (useBlend) { gl.depthMask(true); gl.disable(gl.BLEND); }
  }

  // 3. Sharp Edges, 3D Curves, Curvature Combs, Wireframe, CV Cages & Visual Error Flash
  gl.useProgram(progLine);
  gl.uniformMatrix4fv(gl.getUniformLocation(progLine, 'uVP'), false, vp);
  const now = performance.now();
  if (APP.failFlash && now > APP.failFlash.until) APP.failFlash = null;

  for (const b of APP.bodies) {
    if (!b.visible) continue;
    const g = APP.gpuBodies.get(b.id); if (!g) continue;
    const modelM = bodyModelMatrix(b.id);
    gl.uniformMatrix4fv(gl.getUniformLocation(progLine, 'uModel'), false, modelM);
    const sIdx = APP.selectedIds.indexOf(b.id);
    const isCurve = b.rep && b.rep.cat === 'curve';

    if (APP.showWire && g.wireCount > 0 && !isCurve) {
      gl.enable(gl.BLEND); gl.blendFunc(gl.SRC_ALPHA, gl.ONE_MINUS_SRC_ALPHA);
      const wcol = (b.rep && b.rep.cat === 'polygon') ? [1.0, 0.52, 0.58, 0.36] : [1.0, 1.0, 1.0, 0.18];
      gl.uniform4fv(gl.getUniformLocation(progLine, 'uColor'), wcol);
      gl.bindVertexArray(g.wireVao); gl.bindBuffer(gl.ELEMENT_ARRAY_BUFFER, g.wireIbo);
      gl.drawElements(gl.LINES, g.wireCount, gl.UNSIGNED_INT, 0);
      gl.disable(gl.BLEND);
    }
    if ((APP.showEdges || isCurve) && g.edgeCount > 0) {
      const col = isCurve
        ? (sIdx >= 0 ? [1.0, 0.85, 0.24, 1.0] : [0.18, 0.90, 0.96, 0.96])
        : (APP.selectMode === 'edge' || APP.selectMode === 'all') ? [0.44, 0.74, 0.94, 0.85]
        : sIdx === 0 ? [0.22, 0.80, 0.99, 0.95]
        : sIdx >= 1 ? [0.99, 0.58, 0.22, 0.95]
        : [0.05, 0.07, 0.11, 0.72];
      gl.uniform4fv(gl.getUniformLocation(progLine, 'uColor'), col);
      gl.bindVertexArray(g.edgeVao); gl.drawArrays(gl.LINES, 0, g.edgeCount);
    }
    if (APP.showCage && g.cageCount > 0) {
      gl.uniform4fv(gl.getUniformLocation(progLine, 'uColor'), [0.96, 0.66, 0.16, 0.78]);
      gl.bindVertexArray(g.cageVao); gl.drawArrays(gl.LINES, 0, g.cageCount);
    }
    if (APP.showCombs && g.combCount > 0) {
      gl.uniform4fv(gl.getUniformLocation(progLine, 'uColor'), [0.18, 0.96, 0.68, 0.92]);
      gl.bindVertexArray(g.combVao); gl.drawArrays(gl.LINES, 0, g.combCount);
    }
    if (APP.pickedFace && APP.pickedFace.bodyId === b.id) {
      const fg = g.faceMap.get(APP.pickedFace.faceIndex);
      if (fg && fg.count > 0) {
        gl.disable(gl.DEPTH_TEST);
        gl.uniform4fv(gl.getUniformLocation(progLine, 'uColor'), [1.0, 0.56, 0.16, 1.0]);
        gl.bindVertexArray(fg.vao); gl.drawArrays(gl.LINES, 0, fg.count);
        const ppVal = (gizmoDrag && gizmoDrag.kind === 'push_pull' && gizmoDrag.bodyId === b.id) ? { ax: gizmoDrag.axis, v: gizmoDrag.value }
          : (APP.modal && APP.modal.kind === 'push_pull' && APP.modal.bodyId === b.id) ? { ax: APP.modal.normal, v: APP.modal.value } : null;
        if (ppVal) {
          gl.uniformMatrix4fv(gl.getUniformLocation(progLine, 'uModel'), false, mat4Translate(ppVal.ax[0]*ppVal.v, ppVal.ax[1]*ppVal.v, ppVal.ax[2]*ppVal.v));
          gl.uniform4fv(gl.getUniformLocation(progLine, 'uColor'), [0.22, 0.90, 0.99, 1.0]);
          gl.drawArrays(gl.LINES, 0, fg.count);
          gl.uniformMatrix4fv(gl.getUniformLocation(progLine, 'uModel'), false, modelM);
        }
        gl.enable(gl.DEPTH_TEST);
      }
    }
    if (APP.pickedEdges && APP.pickedEdges.bodyId === b.id && APP.pickedEdges.edgeIndices.length > 0 && b.pick_edges) {
      const segs = [];
      for (const ei of APP.pickedEdges.edgeIndices) { const em = b.pick_edges.find(e => e.i === ei); if (em) segs.push(...em.a, ...em.b); }
      if (segs.length) {
        gl.disable(gl.DEPTH_TEST);
        const col = (APP.modal && APP.modal.kind === 'bevel') ? (APP.modal.value >= 0 ? [0.22,0.90,1.0,1.0] : [1.0,0.62,0.16,1.0]) : [1.0,0.82,0.20,1.0];
        gl.uniform4fv(gl.getUniformLocation(progLine, 'uColor'), col);
        gl.bindVertexArray(dynEdgeVao); gl.bindBuffer(gl.ARRAY_BUFFER, dynEdgeBuf);
        gl.bufferData(gl.ARRAY_BUFFER, new Float32Array(segs), gl.DYNAMIC_DRAW);
        gl.drawArrays(gl.LINES, 0, segs.length / 3);
        gl.enable(gl.DEPTH_TEST);
      }
    }
    if (APP.failFlash && APP.failFlash.bodyId === b.id) {
      const pulse = 0.55 + 0.45 * Math.sin(now * 0.022);
      gl.disable(gl.DEPTH_TEST);
      gl.uniform4fv(gl.getUniformLocation(progLine, 'uColor'), [1.0, 0.18, 0.24, pulse]);
      if (APP.failFlash.edges && APP.failFlash.edges.length && b.pick_edges) {
        const segs = [];
        for (const ei of APP.failFlash.edges) { const em = b.pick_edges.find(e => e.i === ei); if (em) segs.push(...em.a, ...em.b); }
        if (segs.length) { gl.bindVertexArray(dynEdgeVao); gl.bindBuffer(gl.ARRAY_BUFFER, dynEdgeBuf); gl.bufferData(gl.ARRAY_BUFFER, new Float32Array(segs), gl.DYNAMIC_DRAW); gl.drawArrays(gl.LINES, 0, segs.length / 3); }
      }
      if (APP.failFlash.face !== null) { const fg = g.faceMap.get(APP.failFlash.face); if (fg && fg.count) { gl.bindVertexArray(fg.vao); gl.drawArrays(gl.LINES, 0, fg.count); } }
      gl.enable(gl.DEPTH_TEST);
    }
  }

  // 3b. Live Modal Axis Lock Guideline & Live CV Drag Displacement Vector!
  if (APP.modal && ['move','move_cv','rotate','scale'].includes(APP.modal.kind) && APP.modal.pivot) {
    const m = APP.modal, p = m.pivot;
    gl.disable(gl.DEPTH_TEST);
    gl.uniformMatrix4fv(gl.getUniformLocation(progLine, 'uModel'), false, MAT4_ID);
    if (['X','Y','Z'].includes(m.axis)) {
      const ax = m.axis==='X'?[1,0,0]:m.axis==='Y'?[0,1,0]:[0,0,1];
      const col = m.axis==='X'?[0.98,0.34,0.38,0.82]:m.axis==='Y'?[0.24,0.92,0.52,0.82]:[0.28,0.68,1.0,0.85];
      gl.uniform4fv(gl.getUniformLocation(progLine, 'uColor'), col);
      gl.bindVertexArray(dynEdgeVao); gl.bindBuffer(gl.ARRAY_BUFFER, dynEdgeBuf);
      gl.bufferData(gl.ARRAY_BUFFER, new Float32Array([p[0]-ax[0]*25,p[1]-ax[1]*25,p[2]-ax[2]*25, p[0]+ax[0]*25,p[1]+ax[1]*25,p[2]+ax[2]*25]), gl.DYNAMIC_DRAW);
      gl.drawArrays(gl.LINES, 0, 2);
    }
    if (m.kind === 'move_cv') {
      const dst = [p[0]+m.vec[0], p[1]+m.vec[1], p[2]+m.vec[2]];
      gl.uniform4fv(gl.getUniformLocation(progLine, 'uColor'), [0.22, 0.94, 0.98, 1.0]);
      gl.bindVertexArray(dynEdgeVao); gl.bindBuffer(gl.ARRAY_BUFFER, dynEdgeBuf);
      gl.bufferData(gl.ARRAY_BUFFER, new Float32Array([...p, ...dst]), gl.DYNAMIC_DRAW);
      gl.drawArrays(gl.LINES, 0, 2);
    }
    gl.enable(gl.DEPTH_TEST);
  }

  // 4. CV / Vertex Points Overlay (always shown in Mode 1 or for selected Curve3D!)
  const showCvsMode = APP.selectMode === 'cv';
  if (showCvsMode || selectedCurves().length > 0) {
    gl.useProgram(progPoint);
    gl.uniformMatrix4fv(gl.getUniformLocation(progPoint, 'uVP'), false, vp);
    gl.disable(gl.DEPTH_TEST);
    for (const b of APP.bodies) {
      if (!b.visible) continue;
      if (!showCvsMode && !(b.rep && b.rep.cat === 'curve' && APP.selectedIds.includes(b.id))) continue;
      const g = APP.gpuBodies.get(b.id); if (!g || !g.cvCount) continue;
      gl.uniformMatrix4fv(gl.getUniformLocation(progPoint, 'uModel'), false, bodyModelMatrix(b.id));
      gl.uniform1f(gl.getUniformLocation(progPoint, 'uSize'), (showCvsMode ? 8.0 : 6.0) * dpr);
      gl.uniform4fv(gl.getUniformLocation(progPoint, 'uColor'), [0.78, 0.58, 1.0, 0.94]);
      gl.bindVertexArray(g.cvVao); gl.drawArrays(gl.POINTS, 0, g.cvCount);
    }
    if (APP.pickedCv) {
      const pt = (APP.modal && APP.modal.kind === 'move_cv')
        ? [APP.pickedCv.pt[0]+APP.modal.vec[0], APP.pickedCv.pt[1]+APP.modal.vec[1], APP.pickedCv.pt[2]+APP.modal.vec[2]]
        : APP.pickedCv.pt;
      gl.uniformMatrix4fv(gl.getUniformLocation(progPoint, 'uModel'), false, MAT4_ID);
      gl.uniform1f(gl.getUniformLocation(progPoint, 'uSize'), 12.5 * dpr);
      gl.uniform4fv(gl.getUniformLocation(progPoint, 'uColor'), [1.0, 0.85, 0.22, 1.0]);
      gl.bindVertexArray(dynEdgeVao); gl.bindBuffer(gl.ARRAY_BUFFER, dynEdgeBuf);
      gl.bufferData(gl.ARRAY_BUFFER, new Float32Array(pt), gl.DYNAMIC_DRAW);
      gl.drawArrays(gl.POINTS, 0, 1);
    }
    gl.enable(gl.DEPTH_TEST);
  }

  // 5. Interactive 3D Transform & Face Push/Pull Gizmos
  const gHandles = getActiveGizmoHandles();
  if (gHandles.length > 0) {
    gl.disable(gl.DEPTH_TEST);
    gl.useProgram(progLine);
    gl.uniformMatrix4fv(gl.getUniformLocation(progLine, 'uVP'), false, vp);
    for (const h of gHandles) {
      const shift = (gizmoDrag && gizmoDrag.bodyId === h.bodyId) ? mat4Translate(gizmoDrag.axis[0]*gizmoDrag.value, gizmoDrag.axis[1]*gizmoDrag.value, gizmoDrag.axis[2]*gizmoDrag.value) : MAT4_ID;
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
