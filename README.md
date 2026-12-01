# Aether Kernel (`casd_R`)

An open-source, **pure-Rust**, **zero-dependency**, `#![forbid(unsafe_code)]` next-generation geometric modeling kernel — unifying **Class-A surfacing (`G0`–`G3`)**, **rational NURBS & Catmull-Clark SubD**, **adaptive variational surfacing**, **curved B-Rep modeling with built-in Topological Naming (`ProvenanceDag`)**, **2D Parametric Sketching & Feature History**, **B-Rep Edge Chamfer & Rolling-Ball Fillets**, and **Hybrid SDF / Sparse Octree Dual Contouring**.

---

## Quick Start — Aether Studio (Direct-Modeling CAD Example App)

Launch the interactive **Aether Studio** direct-modeling workbench (WebGL2 viewport + body/face/edge picking + direct Edge Chamfer & Rolling-Ball Fillet, Sketch-on-Face Boss/Pocket, Push/Pull, Shell, Curved Booleans, Class-A Zebra inspection, and native STEP import/export):

```bash
cargo run --release -p aether-studio
```

It starts a local zero-dependency server on `http://127.0.0.1:8080` and opens in your default browser (pass `--port <PORT>` or `--no-open` to customize).

### Aether Studio Controls & Workflows
- **Left-Drag:** Orbit &nbsp;|&nbsp; **Right-Drag / Alt+Drag:** Pan &nbsp;|&nbsp; **Scroll:** Zoom &nbsp;|&nbsp; **`R`:** Frame scene
- **Body Mode (`1`):** Click any body to drag its **in-viewport 3D RGB Move Gizmo** (`Shift` for fine `0.02` snap), **Rotate X/Y/Z (90°)** (including horizontal/arbitrary-axis rotated cylinders!), or scale; **`Shift+Click`** 2 bodies to trigger **Boolean (`Q`: Cut / Union / Intersect)** — automatically dispatching exact planar B-Rep Booleans or exact curved SSI + Conforming 2D CDT Booleans (`Box \ Cylinder`, `Box \ HorizontalCylinder`, `Sphere \ Cylinder`).
- **Face Mode (`2` or `F`):** Click any planar B-Rep face to highlight its exact loop + TNP tag, **drag the 3D Orange Normal Arrow** directly in the viewport to **Push/Pull (`E`)**, open **Sketch on This Face (`K`)** (Boss `+` or Pocket Cut `−` with dashed face outline reference), or **Shell Hollow (`O`)**.
- **Edge Mode (`3`):** Click or **`Shift+Click`** sharp convex/concave B-Rep edges (including multi-edge chains & 3-way meeting corners) → apply exact **Bevel Chamfer (`C`)** or **Rolling-Ball Edge Fillet (`B`)**.
- **2D Sketcher & Live 2D GCS (`K`):** Switch between **Free Draw** on the snapping grid and the live **Parametric 2D GCS Solver** (Chamfered Bracket, Symmetric T-Slot, Equal-Leg L-Angle solved in real time via Levenberg–Marquardt), then extrude with molded **Draft Angle**.
- **Direct Creators:** Box, Exact Curved Cylinder, Exact Curved Sphere, Exact Rational NURBS Revolve, Choi & Ju Rolling-Ball Fillet Boss, Class-A `G0`–`G3` Fender Seam, Arbitrary-Valence Catmull-Clark SubD (`G1` Gregory & Polynomial Bi-Quintic STEP), and Hybrid SDF (Sparse Octree QEF / TPMS Gyroid).
- **Native CAD I/O:** Import `.step` directly from the bottom dock and export `.step` (ISO 10303-21 AP242), `.glb` (glTF 2.0), `.stl` (binary), or `.obj`.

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

## Workspace Architecture (15 Pure-Rust Crates, Zero External Dependencies)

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
| `examples/aether-studio` | Interactive direct-modeling CAD web application (Body/Face/Edge modes, Chamfer, Fillet, Sketch-on-Face, STEP I/O) |

---

## License

Dual-licensed under `MIT OR Apache-2.0`.
