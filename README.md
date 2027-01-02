# Aether Kernel and Aether Studio (`casd_R`)

A desktop application for **NURBS curves and surfaces**, and the geometric kernel it is built on. Both are written in Rust without `unsafe` code. The kernel crates use nothing but each other and the standard library.

Everything in a scene is a curve, a surface or a group of surfaces, all as exact NURBS, or a mesh that was imported. There are no solids.

```bash
cargo run --release -p aether-studio
```

It opens a window of its own and draws with Vulkan, DirectX 12 or Metal.

---

## Aether Studio

### Curves

Each curve is an object of its own, drawn straight into the view. There is no sketch to open or to close.

- **Draw:** line, polyline, spline, arc, circle, ellipse, slot, rectangle with round corners, polygon with any number of sides, helix.
- **Change:** trim, extend, round corners, offset, split, join, bridge, flip, and drag control points (`1`, then `G`).

### Surfaces

- **From curves:** extrude, revolve, loft, sweep along one or two rails, pipe, a patch inside of four curves, a surface through a **network** of curves that cross each other, and an **Energy Patch** inside of three or more edges or curves: of all surfaces that meet each side as you ask, from G0 to G3, the one that bends the least.
- **Fillets** are blends between two surfaces. Click the two surfaces, or pick the edge between them first. The section is linear, an arc, a chord, `G1`, `G2` or `G3`, with one size or two, and the surfaces are trimmed back to it.
- A fillet can run all round a closed shape. **File > Sample Scenes > Computer Mouse** shows a whole product made this way, with every step there to change.
- What you make from the edge of a surface, such as a pulled out flange, a pipe or a bridge, follows when the surface moves. **File > Sample Scenes > Car Fender** shows body panels that stay together up to G3 this way.
- **Lofts** go through curves and surface edges. From an edge they run on smoothly, `G1` or `G2`, as strongly as you set.
- **Sweeps** run on in the same way from the surfaces at their rails, their path or their profile.
- What is made from surface edges follows when those surfaces are moved or reshaped.
- **Flat:** a flat surface inside of closed curves, or of curves that close together. Curves inside of others make holes.
- **Curves from surfaces:** click a place for the lines along U or V, a second surface for where the two cross, or a curve to put it onto the surface. They can stay linked and follow later changes.
- **Split:** cut a surface along U or V at the clicked place, or only give it more control points there. **Offset** and **Thicken** go to the side you choose, **Untrim** brings the whole surface back, and **Turn Over** swaps front and back.
- **More blends:** freeform blend between two edges or curves, tubular offset along a curve, and corner blend between three or more fillets.
- **Reshape:** trim surfaces with curves and with each other by pointing at the piece to cut off, keep or split; extend a surface at any edge, also where a trim has cut it, rebuild it with other degrees and spans, give it a thickness.
- **Control points:** drag one, or pick several or a whole row, and move them freely, out of the surface or along it; the rows around them follow softly, the edges hold up to `G2` and closed shapes stay closed.
- **Class A:** **match** moves an edge of a surface onto another edge, trimmed ones too, and lets it run on up to `G3`; **smooth** takes the waves out of surfaces and curves and holds their edges; single-span Bézier surfaces; and **symmetry**, which lets a surface run smoothly into its mirror image.
- **Ready-made:** box, cylinder and sphere, as groups of surfaces.
- **Evaluate:** continuity (`G0` to `G3`) that is measured again while the model changes, with what is missing and a way to repair it, deviation, curvature combs, smallest radius, draft and highlight lines. The view also shows zebra stripes, isophotes and curvature in colors.

### How objects hang together

- A **curve that makes a surface goes into it**. It leaves the scene and moves with the surface.
- **Double-click an object to edit it on its own.** All else fades, its curves appear with their points, and the object follows while you drag them. `Esc` goes back.
- **Live blends** follow their surfaces when these are moved or reshaped. *Apply* ends that.
- **Live trims** follow what cuts them: move or reshape the curve or surface, and the edge goes with it. The trimmed surface can still be moved and takes its edge along. Switch *Live* off in the step to keep it as it is.
- Each object has its **own history**. Every step can be opened again with its values, taken out, or applied. Numbers can follow formulas, and a design can have variants in a table.

### Commands

Every command shows its real result while you change its options. Drag a yellow dot, press the letter of an option and move the cursor, or type a number or a formula. `Enter` or the right mouse button finishes, `Esc` cancels.

| | |
| :--- | :--- |
| Middle-drag / right-drag / wheel | Orbit, pan, zoom |
| `1` `2` `3` `4` `5` | Pick points, edges, faces, objects, or all of them |
| `G` `R` `S` | Move, rotate, scale |
| `E` `P` `O` `L` `Shift+P` `B` | Extrude, pipe, offset, loft, sweep, fillet |
| Hold `A` `S` `D` | Round menus with curve, surface and edit tools |
| Hold `Z` `V` `T` `C` `` ` `` | Round menus for shading, visibility, picking, pivot and camera |
| `F` or `Ctrl+K` | Search all commands |
| `F1` | All shortcuts |

### Files

Work that is not saved is also kept aside every few seconds. If the program stops, the next start offers it again, and closing asks first.

| | Open | Save |
| :--- | :--- | :--- |
| Project, with history and formulas | `.aetherproj` | `.aetherproj` |
| Curves, surfaces and trimmed surfaces | STEP, IGES 5.3 | STEP, IGES 5.3 |
| Drawings, as exact curves | DXF, SVG | SVG picture of the view |
| Meshes | OBJ, PLY | OBJ, PLY, STL, 3MF, GLB |

A STEP solid opens as a group of its surfaces. Project files from before version 5 of the format, which could hold solids, do not open any more.

Meshes can be measured, cut by the section plane, repaired, simplified and remeshed.

---

## The code

### Kernel

Each crate builds only on those above it. The folders of a crate go by what the code is for.

| Crate | What is in it |
| :--- | :--- |
| `kernel-math` | `vectors`, `linear` (systems of equations), `exact` (intervals, exact arithmetic and the tests built on them), `splines` (basis functions) |
| `kernel-geom` | `curves` and `surfaces`, with one file for each kind and each tool, and `mesh` (triangles out of surfaces) |
| `kernel-class-a` | `continuity` (measuring `G0` to `G3`), `align`, `fair` |
| `kernel-diag` | `continuity` (finding joints), `shape` (combs, radii, draft), `differential`, and the deviation and shading of surfaces |
| `kernel-variational` | `fill`: the surface of least bending inside of any number of sides, up to G3 |
| `kernel-ssi` | Where surfaces, curves and planes meet |
| `kernel-fillet` | `surfaces` (fillets), freeform, tubular and corner blends, and `rail` (what they share) |
| `kernel-mesh` | `edit` (repair, simplify, remesh), `measure` (volume, distance, cuts) |
| `kernel-io` | `step`, `iges`, and `mesh` files |

### Application

`examples/aether-studio/src`:

| Folder | What is in it |
| :--- | :--- |
| `app` | The state, one frame of it, keys, actions, files, tabs and preferences |
| `document` | Objects, history, undo, links between objects, and running commands |
| `commands` | The commands by topic: curves, surfaces, patches, Class A, reshaping, arranging, organizing |
| `objects` | What an object is made of, and what is drawn and picked of it |
| `curves`, `surfaces` | The shapes behind the tools |
| `tools` | The tools while they run: options, dialogs, handles, drawing, previews |
| `selection` | Picking, the handles at the selection, and moving what is selected |
| `analysis` | Measuring, continuity, sections and *Evaluate* |
| `parameters` | Formulas and variants |
| `view` | Camera, pointer, snapping, and what is painted over the view |
| `render` | The renderer, and its shaders in `render/shaders` |
| `ui` | Ribbon, panels, windows, icons and colors. [How the interface is laid out](examples/aether-studio/INTERFACE.md) |
| `io` | Project files, and import and export |
| `tests` | Tests of the whole application, without a window |

A command is a line of JSON, such as `{"op":"create_curve","kind":"circle","r":2}`. Buttons, menus, the history and the tests all run the same ones. `document/execute.rs` lists them.

### Checks

```bash
cargo clippy --workspace --all-targets -- -D warnings
cargo test --workspace
```

---

## License

`MIT OR Apache-2.0`.
