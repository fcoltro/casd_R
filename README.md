# Aether Kernel (`casd_R`)

An open-source, **pure-Rust**, **zero-dependency**, `#![forbid(unsafe_code)]` next-generation geometric modeling kernel — unifying **Class-A surfacing (`G0`–`G3`)**, **rational NURBS & Catmull-Clark SubD**, **adaptive variational surfacing**, **curved B-Rep modeling with built-in Topological Naming (`ProvenanceDag`)**, **2D Parametric Sketching & Parametric Feature History**, **Constant & Variable-Radius Rolling-Ball Fillets**, **Sheet Metal Unfolding & 2D Nesting**, **3D Assembly Kinematics & GD&T**, **Mesh Repair / QEM / Remesh**, and **Hybrid SDF / Sparse Octree Dual Contouring**.

---

## Quick Start — Aether Studio (Native `wgpu` + `egui` Desktop CAD App)

Launch the native GPU-accelerated **Aether Studio** pure-CAD desktop workbench (`eframe`/`egui` HUD over a custom `wgpu` 4× MSAA WGSL 3D viewport that evaluates the exact surfaces on the GPU, while all **17 core `crates/kernel-*` libraries remain 100% zero external dependencies**):

```bash
cargo run --release -p aether-studio
```

It opens directly as a native desktop window (Vulkan / DX12 / Metal) with zero browser overhead, interactive 3D View Cube / Navigation Ring, Dark & Light Studio themes, tabbed multi-document workspace, and native OS file dialogs.

### Aether Studio Controls & Workflows
- **Camera & Selection Navigation:**
  - **Left-Click / Left-Drag:** Pick or **Window (`L → R`) / Crossing (`R → L`) Marquee Select** across **Bodies (`4`)**, **Faces (`3`)**, **Edges (`2`)**, **CVs (`1`)**, and **2D Sketch entities** (`Shift` adds/toggles).
  - **Middle-Drag:** Orbit &nbsp;|&nbsp; **Right-Drag / Shift+MMB / Alt+Drag:** Pan &nbsp;|&nbsp; **Scroll:** Zoom &nbsp;|&nbsp; **`/`:** Frame scene/selection &nbsp;|&nbsp; **Top-Right View Cube / Ring:** Click faces/edges/corners or drag to orbit, plus Perspective / Orthographic toggle.
- **Direct & Parametric 3D Modeling (`Model` Workbench):**
  - **Selection Hierarchy (`1–5` & `Ctrl+1..4`):**
    - **`1` CV Mode:** Click or marquee-select multiple Curve, NURBS, Bézier, or SubD control vertices → **`G`** to drag live in 3D with real-time curvature combs.
    - **`2` Edge Mode:** Click, `Shift+Click`, or marquee-select sharp B-Rep edges (with **Tangent Propagation** across curved/hole rims) → **`B`** for interactive **Constant or Variable-Radius Rolling-Ball Fillet (`+`)** / **Chamfer (`−`)** (`V` toggles variable `R1 → R2`, `D` cycles smoothness).
    - **`3` Face Mode:** Click or marquee-select planar faces (TNP-tracked) → drag the 3D normal arrow or press **`E`** (Push/Pull), **`O`** (multi-face Shell Hollow), **Draft Face**, **`K`** (Sketch on Face Boss/Pocket), or **`Space`** (Temporary Construction Plane).
    - **`4` Body Mode & `5` Smart All:** Compact constant-screen-size Universal 3D Gizmo (Drag or Click-to-Type), **`G`/`R`/`S`** modals with axis/plane locks & 3D Object Snap, **Parametric Hole Wizard** (`Simple`, `Counterbore`, `Countersink`, `Through-All` with ISO M4–M10 presets & live depth/Ø 3D drag handles), **`Alt+X`** Mirror, Linear/Radial Arrays, **`C`** Plane Cut, and **`Q`** Boolean Difference/Union/Intersect.
  - **Parametric Feature Tree, `fx` Formulas & Part Families:** Every solid, sketch, hole, shell, draft, and fillet records into a live TNP-backed feature tree with rollback bar, suppression, double-click Edit Feature Inspector, symbolic `fx` Formula Sheet bindings, and Multi-Configuration Part Family tables.
- **2D Sketcher & Live 2D GCS (`K`):**
  - Full interactive 2D drafting & Levenberg–Marquardt constraint solver: **Line**, **Rectangle**, **Circle**, **3-Point Arc**, **Slot**, **Spline**, **Fillet**, **Trim**, **Offset**, **Mirror**, **Linear/Circular Pattern**, **Construction Geometry (`X`)**, **Window/Crossing Marquee Select**, **Smart Dimension (`D`)** with live `fx` parameter bindings, **2D DXF / SVG Profile Import**, and **Extrude / Revolve / Cut / Region** output.
- **3D Curves, Surfacing & Class-A Studio (`Surface` Workbench):**
  - Exact rational NURBS curves & surfaces: PolySpline, Circle, Slot, Arc, Helix, **`E`** Extrude (with direct 3D drag arrow), **`P`** Bishop-RMF Pipe, **`O`** Offset, **`L`** Loft, **`Shift+P`** 1/2-Rail Sweep, Coons Patch, 3–6-Sided **xNURBS** (`G0`/`G1`/`G2` with live Bubble sculpt), Class-A Single-Span Deg-5 **G2 Fillets**, **Várady–Rockwood 6-Sided Setback Corner Blends**, **Catmull-Clark SubD → G1 Gregory / Deg-5×5 Polynomial STEP**, and **Class-A `G0`–`G3` Edge Align & Fairing**.
  - **Blend & Fill:** Surface **Fillet** (arc, chordal, `G2`, `G3`, with trimming), freeform **Blend** between edges or curves (`G0`–`G3`), **Tubular Offset** rails, **Corner** blend for three or more fillets, and **Fill** for openings. Try them on *File → Load Sample Scene → Surface Tools*.
  - **Live Command Dialog:** Every running command (fillet/chamfer, shell, push/pull, draft, extrude, pipe, offset, move/rotate/scale, the surface tools and everything that creates, copies, cuts or drills bodies) shows the real result on the model while you change it.
    - **Change a value:** drag a yellow dot, press the option's letter and move the cursor (**`Shift`** for fine steps), type a number or formula (**`Tab`**), turn the wheel over it, or click a common value.
    - **Place new bodies:** a new box, cylinder, sphere, turned shape or curve follows the cursor and rests on what it meets. Click to place it, then drag its dots for width, depth, height or radius. **`Shift`+click** places several. Typing a position works too.
    - **Change the selection without leaving:** **`Ctrl`+click** adds or removes edges, faces or surfaces. **`Enter`** or right-click finishes, **`Esc`** cancels. A command that fails stays open.
    - **Make it yours (⚙):** hide and reorder options, change their letters, and store sets of values under a name. It is remembered between sessions.
    - **Nodes of an object:** with an object selected, *Features* and the timeline list only the steps that made or changed it. ✓ keeps the shape up to a node and forgets how it was made, ✕ takes a node out and the later ones run again. Without a selection they show all steps of the file.
    - **Live blends:** Surface Fillet, Freeform Blend, Tubular Offset, Corner Blend and Fill Surface follow their surfaces. Move, turn, scale or reshape a surface later, even one that is already trimmed, and the blend and its trims are made again. What follows is locked. *Apply* frees it, and the *Live* switch in the dialog turns the link off. Copies keep their own shape.
    - **Curves go into the object:** a curve used to extrude, revolve, sweep, pipe or fill leaves the scene and becomes part of the new object. It moves and disappears with it.
    - **Edit one object (double-click):** everything else fades and the curves inside appear with their points. Drag them and the object follows live, later changes included. *Take Out* puts a copy of a curve into the scene. Esc, or a double-click on empty space, goes back to the scene.
    - **Reopen a step:** right-click a body, or double-click a step under *Features*, to open its tool again with its values. The steps after it follow, also in the preview.
  - **Pie menus on held keys:** hold, point, let go. **`A`** curves, **`S`** surfaces, **`D`** edit, **`Z`** shading, **`V`** visibility, **`T`** what a click picks, **`C`** pivot, **`` ` ``** camera. Shading and views are shown while you point at them. A short tap keeps the key's usual meaning.
  - **Small gestures:** **`Ctrl`** switches snapping over while held, **`Space`** folds the command dialog, a click on empty space finishes, and **`Alt`** while orbiting holds the camera at straight views. *Skeema keys* in the `F1` window put move, turn and scale on **`Q W E`** and the axes on **`1 2 3`**.
  - **Evaluate:** Measures where surfaces and curves meet (`G0`–`G3`), deviation, curve combs with inflections, smallest radius, draft and undercuts, and highlight lines.
- **Sheet Metal, Assembly & Inspect Workbenches:**
  - **Sheet Metal:** Parametric base tabs, multi-edge flanges, hems, cutouts, DIN 6935 K-factor bend tables, exact flat-pattern unfolding, 2D sheet nesting, and `.dxf`/`.svg`/`.csv` export.
  - **Assembly:** Multi-body SE(3) mates (Coincident, Concentric, Distance, Angle, Revolute/Slider), animated kinematic driver, real-time BVH collision detection, exploded view trails, and mass/cost BOM.
  - **Inspect:** Mass properties & principal axes, minimum distance caliper, GPU Mold Draft Analysis & Core/Cavity split, feature recognition & defeature, QEM decimation, isotropic remeshing, and mesh repair.
- **PBR Materials, Diagnostics & Interactive Cutaway:**
  - **12-Preset Per-Body Cook-Torrance GGX PBR Material Library** (Studio Satin, Brushed Aluminum, Anodized Cobalt, Machined Steel, Polished Brass, Satin Copper, Bead Titanium, Matte ABS, Glossy Acrylic, Carbon Composite, Cast Iron, Optical Clear Glass) with dual-lobe studio floor contact shadows and `.aetherproj` persistence.
  - **Exact Surfaces on the GPU:** The graphics card works out NURBS, Bézier, cylinder, cone, sphere and torus surfaces itself. It refines the outline to a fifth of a pixel as you zoom, and takes the normal, curvature and trims of every pixel from the surface, so there are no facets in shading, zebra or curvature maps. Planar B-Rep solids (also after an edge fillet), SubD, SDF and imported meshes are still triangles. So is everything on graphics cards without storage buffers.
  - **Real-Time GPU Surface Diagnostics:** Rotatable **Zebra Stripes**, **Class-A Isophotes**, **Gaussian $K$ / Mean $H$ / Max $\kappa$ Curvature**, **Mold Draft Angle Map**, **Auto-Scale 3D Curvature Combs**, Rep-Type Colors (`T`), Wireframe (`W`), and X-Ray.
  - **Draggable 3D Section Cutaway Plane (`X`/`Y`/`Z`):** Live on-canvas 3D slider arrow (drag to slice, click to flip), **solid cross-section caps with true even-odd cavity/hole cutouts**, **45° ANSI cross-section hatching**, and exact net cross-section area readout.
- **Native CAD & Mesh I/O (`rfd` OS Dialogs):**
  - **`.aetherproj` (v4 CRC-32)** full multi-workbench project archive & **`.aetherb`** binary solid format.
  - **STEP AP242 (`.step` / `.stp`)** hardened import & export — automatic length-unit conversion (`mm`, `in`, `m`, `cm`, `ft`), `FACE_BOUND` holes, seam-less 2-cap cylinders/cones, `CIRCLE`/`ELLIPSE`/`POLYLINE`/`B_SPLINE_CURVE*`, `SURFACE_OF_LINEAR_EXTRUSION`/`REVOLUTION`, `BREP_WITH_VOIDS`, and `ITEM_DEFINED_TRANSFORMATION` / `MAPPED_ITEM` multi-instance assemblies.
  - **IGES 5.3 (`.igs`)**, **DXF / SVG** 2D sketch profile import, plus **`.3mf`**, **`.glb`** (glTF 2.0), **`.stl`** (binary), **`.obj`**, **`.ply`**, and C99/C++17 SDK header export.

---

## Other Entry Points

- **Live 6-Studio Parametric CAD HTTP Workbench:**
  ```bash
  cargo run --release -p kernel-cli -- --serve
  ```
- **Full Kernel Benchmark Verification Suite** (exports `.obj`, `.step`, `.glb`, `.stl`, and offline HTML5 WebGL2 inspector into `target/class_a_demo/`):
  ```bash
  cargo run --release -p kernel-cli
  ```
- **Run All Unit, Integration & Adversarial Torture Tests + Zero-Warning Clippy Gate:**
  ```bash
  cargo clippy --workspace --all-targets -- -D warnings
  cargo test --workspace
  ```

---

## Workspace Architecture (17 Zero-Dependency Core Crates + Native Desktop Studio)

| Crate | Purpose |
| :--- | :--- |
| `crates/kernel-math` | Exact Shewchuk predicates, Bernstein/B-spline basis, dense/sparse CSR + Skyline Cholesky + `IC(0)`-PCG solvers, dual-tree `Bvh3`, `LocalFrame` |
| `crates/kernel-geom` | Class-A Bézier (`deg 1..11`), rational NURBS, analytic primitives (`Plane`, `Cylinder`, `Cone`, `Sphere`, `Torus`), Loft, Bishop RMF 1/2-Rail Sweep, Coons/Gordon networks |
| `crates/kernel-class-a` | Exact `G0`/`G1`/`G2`/`G3` curve & surface seam alignment + variational thin-plate interior fairing |
| `crates/kernel-diag` | Analytical first/second fundamental forms ($K, H, \kappa_1, \kappa_2$), curvature combs, Zebra tessellation; Alias *Evaluate* tools on trimmed and untrimmed NURBS: continuity locator (G0–G3), deviation, combs with inflections, draft angle and undercuts, minimum radius, zebra / highlight / isophote shading |
| `crates/kernel-variational` | Adaptive multi-span variational NURBS (`G0`+`G1`+`G2`, Dörfler $h$-refinement, sparse Skyline solver) & $N$-sided Várady/Salvi ribbon patches |
| `crates/kernel-subd` | Arbitrary-valence Catmull-Clark SubD, Loop & Schaefer exact `G1` Gregory patches, pure polynomial Deg-5×5 STEP caps |
| `crates/kernel-ssi` | Certified marching + Newton-corrected Surface-Surface Intersection (SSI) |
| `crates/kernel-brep` | Generational-arena `BRep` & `TrimmedBRep`, built-in `ProvenanceDag` TNP, Conforming 2D CDT, planar & curved SSI Booleans, moldability & feature recognition |
| `crates/kernel-fillet` | NURBS Surface Fillet (circular, chordal, `G2`/`G3` with form factor, variable size), Freeform Blend, Tubular Offset & Corner Blend with rail trimming, Constant & variable-radius B-Rep Rolling-Ball Edge Fillets (convex & concave, adaptive clearance), Asymmetric Chamfers, Choi & Ju curved fillets, Várady–Rockwood 6-sided blends |
| `crates/kernel-sdf` | Hybrid SDFs, Marching Tetrahedra, Dual Contouring QEF, Lipschitz-pruned Sparse Octree Dual Contouring |
| `crates/kernel-sketch` | 15-constraint Levenberg–Marquardt 2D GCS, symbolic `ParamSheet` evaluator, `Extrude`+`Draft`, `Revolve` (exact rational NURBS), TNP `Shell` |
| `crates/kernel-assembly` | Rigid `SE(3)` assembly constraint solver, revolute/slider kinematic mates, BVH interference detection, exploded view & GD&T tolerance stacks |
| `crates/kernel-sheetmetal` | Parametric sheet metal flanges, hems, reliefs, DIN 6935 K-factor bend allowance, flat-pattern unfolding, 2D nesting, DXF/SVG/CSV export |
| `crates/kernel-mesh` | Exact triangle-mesh mass properties, manifold diagnostics, QEM decimation, Botsch-Kobbelt isotropic remeshing, hole-filling mesh repair |
| `crates/kernel-io` | Exact NURBS curves, surfaces and trimmed surfaces through IGES 5.3 (126, 128, 142, 144) and STEP with no B-Rep crate; optional (`brep`, `mesh`): Hardened ISO 10303-21 STEP AP242 importer & exporter (units, PMI, curved trimmed B-Rep, assemblies), binary `.glb`, `.3mf`, binary `.stl`, `.obj`, `.ply` |
| `crates/kernel-sdk` | `AetherSession` JSON-RPC bridge, C-ABI header (`include/aether_kernel.h`), binary `.aetherb` codec, exact mesh section slicer & distance queries |
| `crates/kernel-cli` | 28-benchmark suite + adversarial torture test suite (`tests/torture_suite.rs`) |
| `examples/aether-studio` | Native `wgpu` + `egui` + `rfd` pure-CAD desktop app (4× MSAA Cook-Torrance PBR WGSL shaders, 2D GCS sketcher, parametric feature tree, hole wizard, variable fillets, draggable section caps, STEP/IGES/DXF/SVG/3MF/GLB/STL/OBJ/PLY I/O) |

---

## License

Dual-licensed under `MIT OR Apache-2.0`.
