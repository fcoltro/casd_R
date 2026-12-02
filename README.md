# Aether Kernel (`casd_R`)

An open-source, **pure-Rust**, **zero-dependency**, `#![forbid(unsafe_code)]` next-generation geometric modeling kernel — unifying **Class-A surfacing (`G0`–`G3`)**, **rational NURBS & Catmull-Clark SubD**, **adaptive variational surfacing**, **curved B-Rep modeling with built-in Topological Naming (`ProvenanceDag`)**, **2D Parametric Sketching & Feature History**, **B-Rep Edge Chamfer & Rolling-Ball Fillets**, and **Hybrid SDF / Sparse Octree Dual Contouring**.

---

## Quick Start — Aether Studio (Native `wgpu` + `egui` Desktop CAD App)

Launch the native GPU-accelerated **Aether Studio** direct-modeling desktop workbench (`eframe`/`egui` HUD over a custom `wgpu` 4× MSAA WGSL 3D CAD viewport, with all 14 core `crates/kernel-*` libraries remaining 100% zero external dependencies):

```bash
cargo run --release -p aether-studio
```

It opens directly as a native desktop window (Vulkan / DX12 / Metal) with zero browser overhead, interactive 3D View Cube, floating CAD HUD, and native OS file dialogs.

### Aether Studio Controls & Workflows
- **Camera & Navigation:** **Left-Drag / Middle-Drag:** Orbit &nbsp;|&nbsp; **Right-Drag / Alt+Drag / Shift+MMB:** Pan &nbsp;|&nbsp; **Scroll:** Zoom &nbsp;|&nbsp; **`/`:** Frame scene/selection &nbsp;|&nbsp; **3D View Cube** (top-right): Click faces/edges/corners or drag to orbit, plus Perspective / Orthographic toggle.
- **Selection Hierarchy (`1–5` & `Ctrl+1..4`):**
  - **`1` CV Mode:** Click any Curve, NURBS, Bézier, or SubD control vertex → press **`G`** to drag live in 3D with real-time curvature combs.
  - **`2` Edge Mode:** Click or **`Shift+Click`** sharp B-Rep edges (with **Tangent Propagation** auto-chaining across smooth/premade filleted corners) → press **`B`** to drag **Fillet (`+`)** or **Chamfer (`−`)** interactively (`D` cycles arc smoothness).
  - **`3` Face Mode:** Click any planar face (TNP tag highlighted) → drag the 3D normal gizmo or press **`E`** (Push/Pull), **`O`** (Shell Hollow), **`K`** (Sketch on Face Boss/Pocket), or **`Space`** (align Temporary Construction Plane).
  - **`4` Body Mode & `5` Smart All:** Live modal **`G`** Move / **`R`** Rotate / **`S`** Scale (`X/Y/Z` axis & `Shift+X/Y/Z` plane locks, `Tab` numeric precision, LMB/RMB/Enter confirm), **`Alt+X`** Exact Mirror, Linear/Radial/Curve Arrays, **`C`** Plane Cut, and **`Q`** Boolean Difference/Union/Intersect (`Shift+Click` 2 bodies — automatic planar B-Rep or curved SSI + Conforming CDT Booleans).
- **3D Curves, Surfacing & Class-A Studio:** 3D PolySpline, Exact Rational NURBS Circle, Rounded Slot, Line, Rect, Arc, Helix, **`E`** Extrude Closed Region, **`P`** Bishop-RMF Pipe, **`O`** Offset Curve, **`L`** Loft, **`Shift+P`** 1/2-Rail Sweep, Square Coons Patch, 3–6-Sided **xNURBS** (`G0`/`G1`/`G2` with live Bubble & Tension sculpt), Class-A Single-Span Deg-5 **G2 Fillets**, **Várady–Rockwood 6-Sided Setback Corner Blends**, **Thicken**, **Join / Unjoin**, and **Asymmetric / Symmetric / Collinear Class-A Edge Align**.
- **2D Sketcher & Live 2D GCS (`K`):** Switch between **Free Draw** on the snapping grid and the live **Parametric 2D GCS Solver** (Chamfered Bracket, Symmetric T-Slot, Equal-Leg L-Angle solved in real time via Levenberg–Marquardt), then extrude with molded **Draft Angle**.
- **Diagnostics & Viewport Shading:** Studio Clay, tintable **Glossy Ceramic** & **Brushed Chrome** MatCaps, **Zebra Stripes**, **3-Mode Curvature Shader** (Gaussian $K$ / Mean $H$ / Max Principal $\kappa$), **Auto-Scale 3D Curvature Combs**, Rep-Type Geometry Colors (`T`), Wireframe (`W`), X-Ray, and **Section Cutaway Plane** (`X/Y/Z` + flip).
- **Fast Discovery & Scene Management:** Fuzzy **Command Palette (`F`)**, 8-wedge **Radial Pie Menu (`Shift+Q`)**, collapsible Outliner (`[`) with Groups (`Ctrl+G` / `Alt+G`), Lock, Hide (`H`), Isolate (`.`), Rep-Type Filter Pills, and **Reusable Assets Library**, plus collapsible Inspector (`]`).
- **Native CAD I/O (`rfd` OS Dialogs):** Import `.step` and export `.step` (ISO 10303-21 AP242), **`.svg` 2D Hidden-Line Technical Drawings**, `.glb` (glTF 2.0), `.stl` (binary), or `.obj`.

---

## Other Entry Points

- **Live 6-Studio Parametric CAD Workbench** (`Class-A`, `B-Rep`, `Fillet`, `SubD`, `SDF`, `Sketch`):
  ```bash
  cargo run --release -p kernel-cli -- --serve
  ```
- **Full 28-Benchmark Kernel Verification Suite** (exports `.obj`, `.step`, `.glb`, `.stl`, and offline HTML5 WebGL2 inspector into `target/class_a_demo/`):
  ```bash
  cargo run --release -p kernel-cli
  ```
- **Run All Unit, Integration & Adversarial Torture Tests + Zero-Warning Clippy Gate:**
  ```bash
  cargo clippy --workspace --all-targets -- -D warnings
  cargo test --workspace
  ```

---

## Workspace Architecture (14 Zero-Dependency Core Crates + Native Desktop Studio)

| Crate | Purpose |
| :--- | :--- |
| `crates/kernel-math` | Exact Shewchuk predicates, Bernstein/B-spline basis, dense/sparse CSR + Skyline Cholesky + `IC(0)`-PCG solvers, dual-tree `Bvh3`, `LocalFrame` |
| `crates/kernel-geom` | Class-A Bézier (`deg 1..11`), rational NURBS, analytic primitives, Loft, Bishop RMF 1/2-Rail Sweep, Coons/Gordon networks, orthogonal CoS |
| `crates/kernel-class-a` | Exact `G0`/`G1`/`G2`/`G3` curve & surface seam alignment + variational thin-plate interior fairing |
| `crates/kernel-diag` | Analytical first/second fundamental forms ($K, H, \kappa_1, \kappa_2$), curvature combs, Zebra tessellation |
| `crates/kernel-variational` | Adaptive multi-span variational NURBS (`G0`+`G1`+`G2`, Dörfler $h$-refinement, sparse Skyline solver) & $N$-sided Várady/Salvi ribbon patches |
| `crates/kernel-subd` | Arbitrary-valence Catmull-Clark SubD, Loop & Schaefer exact `G1` Gregory patches, pure polynomial Deg-5×5 STEP caps |
| `crates/kernel-ssi` | Certified marching + Newton-corrected Surface-Surface Intersection (SSI) |
| `crates/kernel-brep` | Generational-arena `BRep`, sharp edge extraction, built-in `ProvenanceDag` TNP, Conforming 2D CDT, planar & curved SSI Booleans |
| `crates/kernel-fillet` | Direct B-Rep Edge Chamfer & Rolling-Ball Edge Fillet (convex & concave), Choi & Ju offset-SSI curved fillets, Várady–Rockwood 6-sided setback blends |
| `crates/kernel-sdf` | Hybrid SDFs, Marching Tetrahedra, Dual Contouring QEF, Lipschitz-pruned Sparse Octree Dual Contouring |
| `crates/kernel-sketch` | 15-constraint Levenberg–Marquardt 2D GCS, `Extrude`+`Draft`, `Revolve` (exact rational NURBS), TNP `Shell`, parametric feature tree |
| `crates/kernel-io` | ISO 10303-21 STEP AP242 exporter & lossless parser/importer, binary glTF 2.0 (`.glb`), binary `.stl` |
| `crates/kernel-sdk` | `AetherSession` JSON-RPC bridge, C-ABI header (`include/aether_kernel.h`), offline WebGL2 inspector, 6-studio HTTP workbench |
| `crates/kernel-cli` | 28-benchmark suite + 7-test adversarial torture suite (`tests/torture_suite.rs`) |
| `examples/aether-studio` | Native `wgpu` + `egui` + `rfd` direct-modeling desktop CAD app (4× MSAA WGSL shaders, 3D curves/surfacing, Class-A, GCS sketcher, STEP/SVG/GLB/STL/OBJ I/O) |

---

## License

Dual-licensed under `MIT OR Apache-2.0`.
