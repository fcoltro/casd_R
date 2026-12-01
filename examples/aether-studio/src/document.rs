use std::collections::HashMap;
use std::f64::consts::{PI, TAU};
use std::fmt::Write as _;
use std::time::Instant;

use kernel_brep::{
    BRep, BooleanOp, FeatureId, SolidId, SolidOracle, SurfaceGeom, TrimmedBRep, TrimmedSolid,
    boolean_op, create_trimmed_box, create_trimmed_cylinder, create_trimmed_cylinder_with_frame,
    create_trimmed_sphere, curved_boolean_op, mesh_signed_volume, tessellate_trimmed_solid,
};
use kernel_class_a::{
    Continuity, SurfaceAlignOptions, align_bezier_surface, measure_surface_seam,
};
use kernel_diag::{ZebraConfig, tessellate_surface};
use kernel_fillet::{
    chamfer_brep_edges, create_curved_rolling_ball_fillet, expand_tangent_edge_chain,
    fillet_brep_edges,
};
use kernel_geom::{
    Axis3, BezierSurface, Cylinder, EdgeSide, NurbsSurface, ParametricSurface, Plane,
};
use kernel_io::{
    export_bezier_surfaces_step, export_brep_solid_step, export_mesh_glb, export_mesh_stl_binary,
    export_nurbs_surfaces_step, export_trimmed_brep_step, import_step_ap242,
};
use kernel_math::{DVec2, DVec3, IntervalBox3};
use kernel_sdf::{
    GyroidLattice, SdfBox, SdfCylinder, SmoothIntersect, SmoothSubtract, SparseDualContourConfig,
    extract_dual_contour_sparse, extract_isosurface,
};
use kernel_sdk::viewer::{
    escape_js, pack_cage_lines, pack_f32_kh, pack_f32_vec3, pack_u32_tris,
};
use kernel_sketch::{
    Constraint2D, ParametricBracketModel, Sketch2D, SolverConfig, extrude_profile_brep,
    revolve_profile_nurbs, shell_brep_solid,
};
use kernel_ssi::SsiConfig;
use kernel_subd::{
    SubdControlNet, measure_gregory_complex_continuity, measure_polynomial_complex_continuity,
    subd_to_gregory_patches, subd_to_polynomial_g2_patches,
};

/// Metadata for each selectable B-Rep face on a solid (enables direct face picking & sketch-on-face).
#[derive(Debug, Clone)]
pub struct FaceMeta {
    pub face_index: usize,
    pub normal: DVec3,
    pub centroid: DVec3,
    pub tag_id: u64,
    pub boundary_segments: Vec<[DVec3; 2]>,
    /// Face outer boundary projected onto its local `(u_ax, v_ax)` plane centered at `centroid`.
    pub poly_2d: Vec<[f64; 2]>,
    /// Indices of sharp `EdgeMeta` edges incident to this face (enables `Ctrl+2` domain conversion).
    pub edge_indices: Vec<usize>,
}

/// Metadata for each selectable sharp topological edge on a B-Rep solid.
#[derive(Debug, Clone)]
pub struct EdgeMeta {
    pub edge_index: usize,
    pub start: DVec3,
    pub end: DVec3,
    pub length: f64,
    pub dihedral_deg: f64,
    pub is_convex: bool,
    /// Full tangent-continuous edge chain containing this edge (for 1-click Tangent Propagation).
    pub tangent_chain: Vec<usize>,
}

/// Cached GPU-ready mesh & topological edge buffers for a scene body.
#[derive(Debug, Clone)]
pub struct DisplayCache {
    pub positions: Vec<DVec3>,
    pub normals: Vec<DVec3>,
    pub curvatures_kh: Vec<(f32, f32)>,
    pub triangles: Vec<[u32; 3]>,
    /// Per-triangle B-Rep face index (`-1` if not face-pickable).
    pub tri_face_idx: Vec<i32>,
    /// Crisp topological B-Rep/patch boundary edges.
    pub edge_lines: Vec<[DVec3; 2]>,
    /// Optional Class-A CV control-cage overlay segments.
    pub cage_lines: Vec<[DVec3; 2]>,
    /// Inspectable 3D vertices / NURBS / Bézier / SubD control points for `1` CV/Vertex mode.
    pub cv_points: Vec<DVec3>,
    pub faces_meta: Vec<FaceMeta>,
    pub edges_meta: Vec<EdgeMeta>,
    pub aabb_min: DVec3,
    pub aabb_max: DVec3,
    pub metrics: Vec<(String, String)>,
    pub has_step: bool,
}

/// Parametric specification for a Hybrid SDF scene body.
#[derive(Debug, Clone)]
pub struct SdfBodySpec {
    pub gyroid: bool,
    pub center: DVec3,
    pub size: f64,
    pub param: f64,
    pub blend_k: f64,
    pub res: usize,
}

/// Indexed display triangle mesh `(positions, normals, triangles)`.
pub type IndexedMeshData = (Vec<DVec3>, Vec<DVec3>, Vec<[u32; 3]>);

/// Exact geometric representation backing a body in the Aether Studio scene.
#[derive(Debug, Clone)]
#[allow(clippy::large_enum_variant)]
pub enum BodyKind {
    SolidBRep {
        brep: BRep,
        solid: SolidId,
    },
    CurvedTrimmed {
        tbrep: TrimmedBRep,
        solid: TrimmedSolid,
    },
    NurbsGroup {
        surfaces: Vec<NurbsSurface>,
        extra_mesh: Option<IndexedMeshData>,
    },
    BezierGroup {
        patches: Vec<BezierSurface>,
        continuity: String,
    },
    SubdCage {
        net: SubdControlNet,
        levels: usize,
        polynomial: bool,
    },
    SdfField(SdfBodySpec),
}

/// Explicit kernel geometry representation descriptor shown in the Outliner, Inspector, and Rep shader.
#[derive(Debug, Clone, Copy)]
pub struct RepInfo {
    /// Short uppercase pill label (`SOLID · BREP`, `SOLID · CURVED`, `NURBS`, `NURBS · CLS-A`, `SUBD · NURBS`, `POLY MESH`).
    pub pill: &'static str,
    /// Broad representation category (`solid_planar`, `solid_curved`, `nurbs`, `subd`, `polygon`).
    pub category: &'static str,
    /// Human-readable representation title.
    pub title: &'static str,
    /// Topological form (`Closed Solid`, `Open Surface Sheet`, `Polygon Triangle Mesh`).
    pub topology: &'static str,
    /// Underlying mathematical representation in Aether Kernel.
    pub math: &'static str,
    /// Supported modeling and export capabilities.
    pub ops: &'static str,
    /// Distinct RGB color for Outliner pills and the `Rep Type` viewport diagnostic shader.
    pub rgb: [f32; 3],
}

impl BodyKind {
    pub fn kind_badge(&self) -> &'static str {
        match self {
            Self::SolidBRep { .. } => "B-Rep",
            Self::CurvedTrimmed { .. } => "Curved",
            Self::NurbsGroup { .. } => "NURBS",
            Self::BezierGroup { .. } => "Class-A",
            Self::SubdCage { .. } => "SubD",
            Self::SdfField(_) => "SDF",
        }
    }

    pub fn rep_info(&self) -> RepInfo {
        match self {
            Self::SolidBRep { .. } => RepInfo {
                pill: "SOLID · BREP",
                category: "solid_planar",
                title: "Closed Planar B-Rep Solid",
                topology: "Closed 2-Manifold Solid",
                math: "Exact Analytic Planes + Generational Arena + TNP",
                ops: "✓ Boolean  ✓ Push/Pull  ✓ Shell  ✓ Sketch-on-Face  ✓ Chamfer/Fillet  ✓ STEP",
                rgb: [0.22, 0.74, 0.97], // Cyan
            },
            Self::CurvedTrimmed { .. } => RepInfo {
                pill: "SOLID · CURVED",
                category: "solid_curved",
                title: "Closed Curved Analytic/NURBS Solid",
                topology: "Closed Trimmed B-Rep Solid",
                math: "Exact Cylinder/Sphere/Plane + SSI Trim + Conforming CDT",
                ops: "✓ Curved SSI Boolean  ✓ STEP FACE_BOUND  ✓ GLB / STL / OBJ",
                rgb: [0.20, 0.83, 0.60], // Emerald
            },
            Self::NurbsGroup { .. } => RepInfo {
                pill: "NURBS",
                category: "nurbs",
                title: "Exact Rational NURBS Surface",
                topology: "Open Parametric Surface Sheet",
                math: "Rational B-Spline Surface (Exact Circular Weights)",
                ops: "✓ Curvature K/H  ✓ Zebra  ✓ STEP B_SPLINE_SURFACE  ✗ Solid Boolean",
                rgb: [0.65, 0.55, 0.98], // Violet
            },
            Self::BezierGroup { .. } => RepInfo {
                pill: "NURBS · CLS-A",
                category: "nurbs",
                title: "Class-A Polynomial Bézier Surface",
                topology: "Open Single-Span Surface Sheet",
                math: "Single-Span Bézier Patches (Deg 5×5 / 7×5, Exact G0–G3)",
                ops: "✓ Live G0–G3 Align  ✓ Thin-Plate Fairing  ✓ CV Cage  ✓ STEP",
                rgb: [0.76, 0.52, 0.99], // Lavender
            },
            Self::SubdCage { polynomial, .. } => RepInfo {
                pill: "SUBD · NURBS",
                category: "subd",
                title: "Catmull-Clark SubD → Exact Spline Patches",
                topology: "Closed Subdivision Surface",
                math: if *polynomial {
                    "Catmull-Clark → C2 Bi-Cubic + Deg-5×5 Polynomial Caps"
                } else {
                    "Catmull-Clark → C2 Bi-Cubic + Loop-Schaefer Exact G1 Gregory"
                },
                ops: "✓ Level 0–2  ✓ Gregory / Deg-5×5 Toggle  ✓ CV Cage  ✓ STEP",
                rgb: [0.98, 0.75, 0.14], // Amber Gold
            },
            Self::SdfField(spec) => RepInfo {
                pill: "POLY MESH",
                category: "polygon",
                title: "Polygon Triangle Mesh (Implicit SDF)",
                topology: "Tessellated Polygon Mesh (Not B-Rep / Not NURBS)",
                math: if spec.gyroid {
                    "Implicit TPMS Gyroid SDF → Marching Tetrahedra Mesh"
                } else {
                    "Implicit Sharp CSG SDF → Sparse Octree Dual Contour QEF"
                },
                ops: "✓ Binary STL (3D Print)  ✓ GLB / OBJ  ✗ STEP  ✗ B-Rep Ops",
                rgb: [0.98, 0.44, 0.52], // Rose Coral
            },
        }
    }
}

/// A live scene object in the Aether Studio document.
#[derive(Debug, Clone)]
pub struct SceneBody {
    pub id: u64,
    pub name: String,
    pub visible: bool,
    pub locked: bool,
    pub group: Option<String>,
    pub color: [f32; 3],
    pub kind: BodyKind,
    pub cache: DisplayCache,
}

/// Complete direct-modeling CAD document with undo/redo history and kernel operations.
#[derive(Debug, Clone)]
pub struct StudioDoc {
    pub bodies: Vec<SceneBody>,
    next_id: u64,
    next_feature: u64,
    undo_stack: Vec<Vec<SceneBody>>,
    redo_stack: Vec<Vec<SceneBody>>,
    pub last_message: String,
    pub last_ms: f64,
}

const PALETTE: [[f32; 3]; 8] = [
    [0.54, 0.62, 0.72], // Cool titanium gray-blue
    [0.42, 0.68, 0.78], // Arctic cyan-steel
    [0.68, 0.58, 0.46], // Warm satin bronze
    [0.50, 0.68, 0.56], // Sage anodized alu
    [0.64, 0.52, 0.68], // Muted anodized violet
    [0.72, 0.66, 0.54], // Champagne clay
    [0.48, 0.58, 0.76], // Cobalt steel
    [0.66, 0.54, 0.52], // Rose titanium
];

impl Default for StudioDoc {
    fn default() -> Self {
        Self::new()
    }
}

impl StudioDoc {
    /// Creates a new Aether Studio document preloaded with the starter mechanical scene.
    pub fn new() -> Self {
        let mut doc = Self {
            bodies: Vec::new(),
            next_id: 1,
            next_feature: 10,
            undo_stack: Vec::new(),
            redo_stack: Vec::new(),
            last_message: "Welcome to Aether Studio".into(),
            last_ms: 0.0,
        };
        let _ = doc.load_preset("starter");
        doc.undo_stack.clear();
        doc.redo_stack.clear();
        doc
    }

    fn alloc_id(&mut self) -> u64 {
        let id = self.next_id;
        self.next_id += 1;
        id
    }

    fn alloc_feature(&mut self) -> FeatureId {
        let f = FeatureId(self.next_feature);
        self.next_feature = self.next_feature.wrapping_add(1).max(1);
        f
    }

    fn push_undo(&mut self) {
        self.undo_stack.push(self.bodies.clone());
        if self.undo_stack.len() > 32 {
            self.undo_stack.remove(0);
        }
        self.redo_stack.clear();
    }

    fn next_color(&self) -> [f32; 3] {
        PALETTE[(self.next_id as usize) % PALETTE.len()]
    }

    fn add_body(&mut self, name: impl Into<String>, kind: BodyKind) -> u64 {
        let id = self.alloc_id();
        let color = self.next_color();
        let cache = build_display_cache(&kind);
        self.bodies.push(SceneBody {
            id,
            name: name.into(),
            visible: true,
            locked: false,
            group: None,
            color,
            kind,
            cache,
        });
        id
    }

    /// Loads one of the curated interactive kernel showcase scenes.
    pub fn load_preset(&mut self, preset: &str) -> Result<String, String> {
        let t0 = Instant::now();
        self.push_undo();
        self.bodies.clear();
        match preset {
            "empty" => {
                self.last_message = "Cleared scene".into();
            }
            "archimedes" => {
                let mut t_sph = TrimmedBRep::new();
                let sph = create_trimmed_sphere(&mut t_sph, DVec3::new(0.0, 0.0, 2.0), 2.0, FeatureId(1));
                self.add_body(
                    "Sphere R2.0",
                    BodyKind::CurvedTrimmed {
                        tbrep: t_sph,
                        solid: sph,
                    },
                );
                let mut t_cyl = TrimmedBRep::new();
                let cyl = create_trimmed_cylinder(&mut t_cyl, DVec3::new(0.0, 0.0, -0.5), 0.9, 5.0, FeatureId(2));
                self.add_body(
                    "Bore Cylinder R0.9",
                    BodyKind::CurvedTrimmed {
                        tbrep: t_cyl,
                        solid: cyl,
                    },
                );
                self.last_message =
                    "Loaded Archimedes Preset — Shift-select both bodies & click Boolean Cut (Q)!".into();
            }
            "class_a" => {
                let p1 = build_fender_patch(-6.0, 5, 5, 0.45);
                let p2_raw = build_fender_patch(0.4, 7, 5, -0.80);
                let p2 = align_bezier_surface(
                    &p1,
                    EdgeSide::U1,
                    &p2_raw,
                    EdgeSide::U0,
                    Continuity::G3,
                    SurfaceAlignOptions::default(),
                )
                .unwrap_or(p2_raw);
                self.add_body(
                    "Class-A G3 Fender Seam",
                    BodyKind::BezierGroup {
                        patches: vec![p1, p2],
                        continuity: "G3".into(),
                    },
                );
                self.last_message = "Loaded Class-A G3 Fender Pair (switch to Zebra shader!)".into();
            }
            "subd_sculpture" => {
                let cage = SubdControlNet::bipyramid(5, 2.2, 2.0);
                self.add_body(
                    "SubD Valence-5 Bipyramid",
                    BodyKind::SubdCage {
                        net: cage,
                        levels: 1,
                        polynomial: true,
                    },
                );
                self.last_message = "Loaded Arbitrary-Valence SubD Sculpture (Polynomial Deg-5×5 STEP Ready)".into();
            }
            _ => {
                // Starter mechanical scene: GCS Chamfered Shelled Bracket + Drilled Block + Tool Cylinder
                let mut model = ParametricBracketModel::new();
                model.set("width", 5.2);
                model.set("height", 3.8);
                model.set("chamfer", 1.1);
                model.set("depth", 2.2);
                model.set("draft_deg", 4.0);
                model.set("wall_thickness", 0.35);
                model.set("enable_shell", 1.0);
                model.set("enable_notch", 1.0);
                if let Ok(mut reb) = model.rebuild() {
                    translate_brep(&mut reb.brep, DVec3::new(-4.8, -1.9, 0.0));
                    self.add_body(
                        "Shelled GCS Bracket",
                        BodyKind::SolidBRep {
                            brep: reb.brep,
                            solid: reb.final_solid,
                        },
                    );
                }

                // Ready-to-Boolean box + cylinder right beside it!
                let mut box_brep = BRep::new();
                let b_solid = box_brep.create_box(
                    DVec3::new(1.2, -1.6, 0.0),
                    DVec3::new(4.4, 1.6, 2.2),
                    FeatureId(1),
                );
                self.add_body(
                    "Machined Block",
                    BodyKind::SolidBRep {
                        brep: box_brep,
                        solid: b_solid,
                    },
                );

                let mut t_cyl = TrimmedBRep::new();
                let cyl = create_trimmed_cylinder(
                    &mut t_cyl,
                    DVec3::new(2.8, 0.0, -0.5),
                    0.85,
                    3.2,
                    FeatureId(2),
                );
                self.add_body(
                    "Drill Cylinder",
                    BodyKind::CurvedTrimmed {
                        tbrep: t_cyl,
                        solid: cyl,
                    },
                );
                self.last_message =
                    "Starter Scene: Shift-select Block + Cylinder → Cut (Q), Face (2) → Push/Pull/Sketch, Edge (3) → Chamfer/Fillet!".into();
            }
        }
        self.last_ms = t0.elapsed().as_secs_f64() * 1000.0;
        Ok(self.last_message.clone())
    }

    /// Executes a JSON direct-modeling command from the Aether Studio frontend.
    pub fn execute_command(&mut self, json: &str) -> Result<String, String> {
        let t0 = Instant::now();
        let op = json_str(json, "op", "");
        let msg = match op.as_str() {
            "preset" => {
                let name = json_str(json, "preset", "starter");
                return self.load_preset(&name);
            }
            "undo" => {
                let Some(prev) = self.undo_stack.pop() else {
                    return Err("Nothing to undo".into());
                };
                self.redo_stack.push(std::mem::replace(&mut self.bodies, prev));
                "Undo applied".into()
            }
            "redo" => {
                let Some(next) = self.redo_stack.pop() else {
                    return Err("Nothing to redo".into());
                };
                self.undo_stack.push(std::mem::replace(&mut self.bodies, next));
                "Redo applied".into()
            }
            "create_box" => {
                let w = json_f64(json, "w", 3.0).clamp(0.2, 30.0);
                let d = json_f64(json, "d", 3.0).clamp(0.2, 30.0);
                let h = json_f64(json, "h", 2.0).clamp(0.2, 30.0);
                let x = json_f64(json, "x", 0.0);
                let y = json_f64(json, "y", 0.0);
                let z = json_f64(json, "z", 0.0);
                self.push_undo();
                let mut brep = BRep::new();
                let feat = self.alloc_feature();
                let solid = brep.create_box(
                    DVec3::new(x - w * 0.5, y - d * 0.5, z),
                    DVec3::new(x + w * 0.5, y + d * 0.5, z + h),
                    feat,
                );
                let id = self.add_body(format!("Box #{id_n}", id_n = self.next_id), BodyKind::SolidBRep { brep, solid });
                format!("Created Box #{id} ({w:.1}×{d:.1}×{h:.1})")
            }
            "create_cylinder" => {
                let r = json_f64(json, "r", 1.0).clamp(0.15, 15.0);
                let h = json_f64(json, "h", 3.0).clamp(0.2, 30.0);
                let x = json_f64(json, "x", 0.0);
                let y = json_f64(json, "y", 0.0);
                let z = json_f64(json, "z", 0.0);
                self.push_undo();
                let mut tbrep = TrimmedBRep::new();
                let feat = self.alloc_feature();
                let solid = create_trimmed_cylinder(&mut tbrep, DVec3::new(x, y, z), r, h, feat);
                let id = self.add_body(
                    format!("Cylinder #{id_n}", id_n = self.next_id),
                    BodyKind::CurvedTrimmed { tbrep, solid },
                );
                format!("Created Exact Curved Cylinder #{id} (R={r:.2}, H={h:.2})")
            }
            "create_sphere" => {
                let r = json_f64(json, "r", 1.8).clamp(0.2, 15.0);
                let x = json_f64(json, "x", 0.0);
                let y = json_f64(json, "y", 0.0);
                let z = json_f64(json, "z", r);
                self.push_undo();
                let mut tbrep = TrimmedBRep::new();
                let feat = self.alloc_feature();
                let solid = create_trimmed_sphere(&mut tbrep, DVec3::new(x, y, z), r, feat);
                let id = self.add_body(
                    format!("Sphere #{id_n}", id_n = self.next_id),
                    BodyKind::CurvedTrimmed { tbrep, solid },
                );
                format!("Created Exact Curved Sphere #{id} (R={r:.2})")
            }
            "create_sketch_extrude" => {
                let preset = json_str(json, "preset", "custom");
                let depth = json_f64(json, "depth", 2.0).clamp(0.15, 20.0);
                let draft_deg = json_f64(json, "draft_deg", 3.0).clamp(0.0, 20.0);
                let z_off = json_f64(json, "z", 0.0);

                let (poly, label) = if preset == "bracket" {
                    let w = json_f64(json, "w", 5.0).clamp(1.5, 16.0);
                    let h = json_f64(json, "h", 3.6).clamp(1.5, 16.0);
                    let c = json_f64(json, "chamfer", 1.0).clamp(0.2, w.min(h) * 0.42);
                    let mut m = ParametricBracketModel::new();
                    m.set("width", w);
                    m.set("height", h);
                    m.set("chamfer", c);
                    m.set("depth", depth);
                    m.set("draft_deg", draft_deg);
                    m.set("enable_shell", 0.0);
                    m.set("enable_notch", 0.0);
                    let mut reb = m.rebuild().map_err(|e| format!("GCS error: {e:?}"))?;
                    translate_brep(&mut reb.brep, DVec3::new(-w * 0.5, -h * 0.5, z_off));
                    self.push_undo();
                    let id = self.add_body(
                        format!("GCS Bracket #{id_n}", id_n = self.next_id),
                        BodyKind::SolidBRep {
                            brep: reb.brep,
                            solid: reb.final_solid,
                        },
                    );
                    let done = format!(
                        "Solved 2D GCS Bracket (res {:.1e}) & Extruded #{id} (depth {depth:.2}, draft {draft_deg:.1}°)",
                        reb.sketch_report.max_residual
                    );
                    self.last_ms = t0.elapsed().as_secs_f64() * 1000.0;
                    self.last_message = done.clone();
                    return Ok(done);
                } else {
                    let pts = json_vec2_array(json, "points");
                    if pts.len() < 3 {
                        return Err("Sketch requires at least 3 non-collinear points".into());
                    }
                    (ensure_ccw(pts), format!("Sketch Extrude #{}", self.next_id))
                };

                self.push_undo();
                let mut brep = BRep::new();
                let feat = self.alloc_feature();
                let ext = extrude_profile_brep(
                    &mut brep,
                    Axis3::world(DVec3::new(0.0, 0.0, z_off)),
                    &poly,
                    depth,
                    draft_deg.to_radians(),
                    feat,
                )
                .map_err(|e| format!("Extrude failed: {e:?}"))?;
                let id = self.add_body(
                    label,
                    BodyKind::SolidBRep {
                        brep,
                        solid: ext.solid,
                    },
                );
                format!(
                    "Extruded {}-vertex 2D Sketch -> Solid #{id} (depth {depth:.2}, draft {draft_deg:.1}°)",
                    poly.len()
                )
            }
            "create_revolve" => {
                let base_r = json_f64(json, "base_r", 1.8).clamp(0.4, 8.0);
                let neck_r = json_f64(json, "neck_r", 0.9).clamp(0.2, base_r * 0.95);
                let height = json_f64(json, "h", 3.8).clamp(0.8, 12.0);
                let sweep_deg = json_f64(json, "sweep_deg", 360.0).clamp(45.0, 360.0);
                let x = json_f64(json, "x", 0.0);
                let y = json_f64(json, "y", 0.0);
                let z = json_f64(json, "z", 0.0);
                let profile = vec![
                    DVec2::new(base_r * 0.52, 0.0),
                    DVec2::new(base_r, 0.0),
                    DVec2::new(base_r, height * 0.22),
                    DVec2::new(neck_r, height * 0.34),
                    DVec2::new(neck_r, height * 0.68),
                    DVec2::new(base_r * 0.82, height * 0.80),
                    DVec2::new(base_r * 0.82, height),
                    DVec2::new(neck_r * 0.62, height),
                ];
                let surf = revolve_profile_nurbs(
                    Axis3::world(DVec3::new(x, y, z)),
                    &profile,
                    sweep_deg.to_radians(),
                )
                .map_err(|e| format!("Revolve failed: {e:?}"))?;
                self.push_undo();
                let id = self.add_body(
                    format!("Revolve Shaft #{id_n}", id_n = self.next_id),
                    BodyKind::NurbsGroup {
                        surfaces: vec![surf],
                        extra_mesh: None,
                    },
                );
                format!("Created Exact Rational NURBS Revolve #{id} (sweep {sweep_deg:.0}°)")
            }
            "create_fillet_boss" => {
                let cyl_r = json_f64(json, "cyl_r", 1.3).clamp(0.5, 4.0);
                let fillet_r = json_f64(json, "fillet_r", 0.42).clamp(0.12, 1.2);
                let x = json_f64(json, "x", 0.0);
                let y = json_f64(json, "y", 0.0);
                let z = json_f64(json, "z", 0.0);

                let cyl = Cylinder::new(DVec3::new(x, y, z - 0.8), cyl_r, 3.6)
                    .map_err(|e| format!("{e:?}"))?;
                let ext = (cyl_r + fillet_r + 1.4).max(3.0);
                let plane = Plane::from_origin_normal(DVec3::new(x, y, z), DVec3::Z)
                    .map_err(|e| format!("{e:?}"))?
                    .with_bounds((-ext, ext), (-ext, ext));
                let fillet = create_curved_rolling_ball_fillet(
                    &cyl,
                    1.0,
                    &plane,
                    1.0,
                    fillet_r,
                    SsiConfig::default(),
                )
                .map_err(|e| format!("Curved fillet failed: {e:?}"))?;

                // Build CDT-trimmed base + upper cylinder as companion display mesh
                let mut ex_pos = Vec::new();
                let mut ex_nrm = Vec::new();
                let mut ex_tri = Vec::new();

                let upper_cyl = Cylinder::new(DVec3::new(x, y, z + fillet_r), cyl_r, 2.0)
                    .map_err(|e| format!("{e:?}"))?;
                let cm = tessellate_surface(&upper_cyl, 48, 10, ZebraConfig::default());
                for v in &cm.vertices {
                    ex_pos.push(v.position);
                    ex_nrm.push(v.normal);
                }
                ex_tri.extend_from_slice(&cm.triangles);

                let mut tbrep = TrimmedBRep::new();
                let pf = tbrep.add_full_face(SurfaceGeom::Plane(plane), FeatureId(1), "fillet_base");
                tbrep.add_inner_hole_uv(pf, fillet.contact_uv_b.clone(), FeatureId(2), "contact_trim");
                let bm = tbrep.tessellate_trimmed_face(pf, 22, 22);
                let off = ex_pos.len() as u32;
                ex_pos.extend(bm.positions);
                ex_nrm.extend(bm.normals);
                for [a, b, c] in bm.triangles {
                    ex_tri.push([a + off, b + off, c + off]);
                }

                self.push_undo();
                let id = self.add_body(
                    format!("Choi-Ju Fillet r={fillet_r:.2}"),
                    BodyKind::NurbsGroup {
                        surfaces: vec![fillet.surface],
                        extra_mesh: Some((ex_pos, ex_nrm, ex_tri)),
                    },
                );
                format!(
                    "Created Exact Rational Rolling-Ball Fillet #{id} (R err {:.2e}, CDT trimmed base)",
                    fillet.max_radius_error
                )
            }
            "create_class_a" => {
                let crown_a = json_f64(json, "crown_a", 0.40).clamp(-2.5, 2.5);
                let crown_b = json_f64(json, "crown_b", -0.75).clamp(-2.5, 2.5);
                let cont = json_str(json, "continuity", "G3");
                let fair = json_bool(json, "fair", true);
                let p1 = build_fender_patch(-6.0, 5, 5, crown_a);
                let p2_raw = build_fender_patch(0.4, 7, 5, crown_b);
                let p2 = align_pair_by_name(&p1, &p2_raw, &cont, fair);
                let rep = measure_surface_seam(&p1, EdgeSide::U1, &p2, EdgeSide::U0, false, 40);
                self.push_undo();
                let id = self.add_body(
                    format!("Class-A {cont} Pair"),
                    BodyKind::BezierGroup {
                        patches: vec![p1, p2],
                        continuity: cont.clone(),
                    },
                );
                format!(
                    "Created Class-A {cont} Seam #{id} (G0={:.1e}, G1={:.1e}°, G2={:.1e})",
                    rep.max_position_gap, rep.max_normal_angle_deg, rep.max_cross_curvature_diff
                )
            }
            "align_class_a" => {
                let id = json_u64(json, "id", 0);
                let cont = json_str(json, "continuity", "G3");
                let fair = json_bool(json, "fair", true);
                let idx = self.find_idx(id)?;
                self.push_undo();
                if let BodyKind::BezierGroup { patches, continuity } = &mut self.bodies[idx].kind {
                    if patches.len() < 2 {
                        return Err("Class-A alignment requires a 2-patch seam body".into());
                    }
                    let aligned = align_pair_by_name(&patches[0], &patches[1], &cont, fair);
                    let rep = measure_surface_seam(&patches[0], EdgeSide::U1, &aligned, EdgeSide::U0, false, 40);
                    patches[1] = aligned;
                    *continuity = cont.clone();
                    self.bodies[idx].cache = build_display_cache(&self.bodies[idx].kind);
                    format!(
                        "Re-aligned Class-A seam #{id} to {cont} (G1={:.2e}°, G2={:.2e})",
                        rep.max_normal_angle_deg, rep.max_cross_curvature_diff
                    )
                } else {
                    return Err("Selected body is not a Class-A patch pair".into());
                }
            }
            "create_subd" => {
                let topo = json_str(json, "topo", "cube");
                let valence = json_usize(json, "valence", 5).clamp(3, 8);
                let levels = json_usize(json, "levels", 1).clamp(0, 2);
                let polynomial = json_bool(json, "polynomial", true);
                let mut net = if topo == "bipyramid" {
                    SubdControlNet::bipyramid(valence, 2.0, 1.9)
                } else {
                    SubdControlNet::cube(2.0)
                };
                for v in &mut net.vertices {
                    v.z += 2.0;
                }
                self.push_undo();
                let label = if topo == "bipyramid" {
                    format!("SubD Bipyramid v{valence}")
                } else {
                    "SubD Cube Cage".into()
                };
                let id = self.add_body(
                    label,
                    BodyKind::SubdCage {
                        net,
                        levels,
                        polynomial,
                    },
                );
                format!(
                    "Created Catmull-Clark SubD #{id} ({}, L{levels})",
                    if polynomial { "Polynomial Deg-5×5 STEP" } else { "Exact G1 Gregory" }
                )
            }
            "subd_update" => {
                let id = json_u64(json, "id", 0);
                let levels = json_usize(json, "levels", 1).clamp(0, 2);
                let polynomial = json_bool(json, "polynomial", true);
                let idx = self.find_idx(id)?;
                self.push_undo();
                if let BodyKind::SubdCage {
                    levels: lv,
                    polynomial: poly,
                    ..
                } = &mut self.bodies[idx].kind
                {
                    *lv = levels;
                    *poly = polynomial;
                    self.bodies[idx].cache = build_display_cache(&self.bodies[idx].kind);
                    format!(
                        "Updated SubD #{id} -> L{levels} ({})",
                        if polynomial { "Polynomial Bi-Quintic" } else { "Exact G1 Gregory" }
                    )
                } else {
                    return Err("Selected body is not a SubD cage".into());
                }
            }
            "create_sdf" => {
                let gyroid = json_str(json, "mode", "sharp") == "gyroid";
                let size = json_f64(json, "size", 1.5).clamp(0.7, 3.0);
                let param = json_f64(json, "param", if gyroid { 2.2 } else { 0.72 }).clamp(0.25, 3.6);
                let blend_k = json_f64(json, "blend_k", 0.0).clamp(0.0, 0.45);
                let res = json_usize(json, "res", 32).clamp(16, 48);
                let x = json_f64(json, "x", 0.0);
                let y = json_f64(json, "y", 0.0);
                let z = json_f64(json, "z", size);
                self.push_undo();
                let id = self.add_body(
                    if gyroid { "SDF Gyroid Lattice" } else { "SDF Sharp Dual-Contour" },
                    BodyKind::SdfField(SdfBodySpec {
                        gyroid,
                        center: DVec3::new(x, y, z),
                        size,
                        param,
                        blend_k,
                        res,
                    }),
                );
                format!(
                    "Created Hybrid SDF #{id} ({}, {res}³)",
                    if gyroid { "TPMS Gyroid" } else { "Sparse Octree QEF" }
                )
            }
            "boolean" => {
                let target_id = json_u64(json, "target_id", 0);
                let tool_id = json_u64(json, "tool_id", 0);
                let op_name = json_str(json, "bool_op", "difference");
                let keep_tool = json_bool(json, "keep_tool", false);
                if target_id == tool_id {
                    return Err("Select two distinct bodies for a Boolean operation".into());
                }
                let b_op = match op_name.as_str() {
                    "union" => BooleanOp::Union,
                    "intersection" | "intersect" => BooleanOp::Intersection,
                    _ => BooleanOp::Difference,
                };
                let t_idx = self.find_idx(target_id)?;
                let u_idx = self.find_idx(tool_id)?;
                let target_body = self.bodies[t_idx].clone();
                let tool_body = self.bodies[u_idx].clone();
                let feat = self.alloc_feature();

                let (new_kind, summary) = perform_smart_boolean(&target_body.kind, &tool_body.kind, b_op, feat)?;
                self.push_undo();
                let new_name = format!(
                    "{} {} {}",
                    target_body.name,
                    match b_op {
                        BooleanOp::Union => "∪",
                        BooleanOp::Difference => "\\",
                        BooleanOp::Intersection => "∩",
                    },
                    tool_body.name
                );
                self.bodies[t_idx].name = new_name;
                self.bodies[t_idx].kind = new_kind;
                self.bodies[t_idx].cache = build_display_cache(&self.bodies[t_idx].kind);
                if !keep_tool {
                    self.bodies.retain(|b| b.id != tool_id);
                }
                summary
            }
            "shell" => {
                let id = json_u64(json, "id", 0);
                let face_index = json_usize(json, "face_index", 1);
                let thickness = json_f64(json, "thickness", 0.30).clamp(0.05, 2.0);
                let idx = self.find_idx(id)?;
                let feat = self.alloc_feature();
                let BodyKind::SolidBRep { brep, solid } = &self.bodies[idx].kind else {
                    return Err("Shell operates on planar B-Rep solids (Box or Sketched Solid)".into());
                };
                let mut brep_new = brep.clone();
                let faces = brep_new
                    .solids
                    .get(*solid)
                    .ok_or("Solid missing")?
                    .faces
                    .clone();
                let f_idx = face_index.min(faces.len().saturating_sub(1));
                let open_tag = brep_new
                    .faces
                    .get(faces[f_idx])
                    .ok_or("Face missing")?
                    .tag;
                let shelled = shell_brep_solid(&mut brep_new, *solid, &[open_tag], thickness, feat)
                    .map_err(|e| format!("Shell failed: {e:?}"))?;
                let rep = brep_new.validate_solid(shelled);
                self.push_undo();
                self.bodies[idx].kind = BodyKind::SolidBRep {
                    brep: brep_new,
                    solid: shelled,
                };
                self.bodies[idx].cache = build_display_cache(&self.bodies[idx].kind);
                format!(
                    "Shelled #{id} (open face #{f_idx}, TNP {:?}, t={thickness:.2}) -> {} faces, χ={}",
                    open_tag, rep.face_count, rep.euler_characteristic
                )
            }
            "push_pull" => {
                let id = json_u64(json, "id", 0);
                let face_index = json_usize(json, "face_index", 1);
                let dist = json_f64(json, "distance", 0.5).clamp(-10.0, 10.0);
                if dist.abs() < 1e-4 {
                    return Err("Push/Pull distance is zero".into());
                }
                let idx = self.find_idx(id)?;
                let f1 = self.alloc_feature();
                let f2 = self.alloc_feature();
                let BodyKind::SolidBRep { brep, solid } = &self.bodies[idx].kind else {
                    return Err("Push/Pull operates on planar B-Rep solid faces".into());
                };
                let mut brep_new = brep.clone();
                let new_solid = push_pull_brep_face(&mut brep_new, *solid, face_index, dist, f1, f2)?;
                let rep = brep_new.validate_solid(new_solid);
                self.push_undo();
                self.bodies[idx].kind = BodyKind::SolidBRep {
                    brep: brep_new,
                    solid: new_solid,
                };
                self.bodies[idx].cache = build_display_cache(&self.bodies[idx].kind);
                format!(
                    "Push/Pull Face #{face_index} by {dist:+.2} -> {} faces, χ={}, closed={}",
                    rep.face_count, rep.euler_characteristic, rep.is_closed_manifold
                )
            }
            "chamfer_edges" => {
                let id = json_u64(json, "id", 0);
                let edges = json_usize_array(json, "edges");
                let distance = json_f64(json, "distance", 0.30).clamp(0.02, 5.0);
                if edges.is_empty() {
                    return Err("Select one or more sharp edges to chamfer".into());
                }
                let idx = self.find_idx(id)?;
                let feat = self.alloc_feature();
                let BodyKind::SolidBRep { brep, solid } = &self.bodies[idx].kind else {
                    return Err("Edge Chamfer operates on planar B-Rep solids".into());
                };
                let mut brep_new = brep.clone();
                let res = chamfer_brep_edges(&mut brep_new, *solid, &edges, distance, feat)
                    .map_err(|e| format!("Chamfer failed: {e}"))?;
                self.push_undo();
                self.bodies[idx].kind = BodyKind::SolidBRep {
                    brep: brep_new,
                    solid: res.solid,
                };
                self.bodies[idx].cache = build_display_cache(&self.bodies[idx].kind);
                format!(
                    "Chamfered {} edge(s) on #{id} (d={distance:.2}) -> {} faces, χ={}, closed={}",
                    res.applied_edges,
                    res.manifold.face_count,
                    res.manifold.euler_characteristic,
                    res.manifold.is_closed_manifold
                )
            }
            "fillet_edges" => {
                let id = json_u64(json, "id", 0);
                let edges = json_usize_array(json, "edges");
                let radius = json_f64(json, "radius", 0.30).clamp(0.02, 5.0);
                let segments = json_usize(json, "segments", 8).clamp(4, 20);
                if edges.is_empty() {
                    return Err("Select one or more sharp edges to fillet".into());
                }
                let idx = self.find_idx(id)?;
                let feat = self.alloc_feature();
                let BodyKind::SolidBRep { brep, solid } = &self.bodies[idx].kind else {
                    return Err("Edge Rolling-Ball Fillet operates on planar B-Rep solids".into());
                };
                let mut brep_new = brep.clone();
                let res = fillet_brep_edges(&mut brep_new, *solid, &edges, radius, segments, feat)
                    .map_err(|e| format!("Fillet failed: {e}"))?;
                self.push_undo();
                self.bodies[idx].kind = BodyKind::SolidBRep {
                    brep: brep_new,
                    solid: res.solid,
                };
                self.bodies[idx].cache = build_display_cache(&self.bodies[idx].kind);
                format!(
                    "Filleted {} edge(s) on #{id} (R={radius:.2}, {} segs) -> {} faces, χ={}, closed={}",
                    res.applied_edges,
                    segments,
                    res.manifold.face_count,
                    res.manifold.euler_characteristic,
                    res.manifold.is_closed_manifold
                )
            }
            "sketch_on_face" => {
                let id = json_u64(json, "id", 0);
                let face_index = json_usize(json, "face_index", 0);
                let pts = json_vec2_array(json, "points");
                let depth = json_f64(json, "depth", 1.0).clamp(0.05, 15.0);
                let draft_deg = json_f64(json, "draft_deg", 0.0).clamp(0.0, 20.0);
                let mode = json_str(json, "mode", "cut");
                if pts.len() < 3 {
                    return Err("Sketch-on-Face requires at least 3 polygon points".into());
                }
                let idx = self.find_idx(id)?;
                let f1 = self.alloc_feature();
                let f2 = self.alloc_feature();
                let BodyKind::SolidBRep { brep, solid } = &self.bodies[idx].kind else {
                    return Err("Sketch-on-Face operates on planar B-Rep solid faces".into());
                };
                let mut brep_new = brep.clone();
                let new_solid = sketch_on_brep_face(
                    &mut brep_new,
                    *solid,
                    face_index,
                    &pts,
                    depth,
                    draft_deg.to_radians(),
                    mode == "boss",
                    f1,
                    f2,
                )?;
                let rep = brep_new.validate_solid(new_solid);
                self.push_undo();
                self.bodies[idx].kind = BodyKind::SolidBRep {
                    brep: brep_new,
                    solid: new_solid,
                };
                self.bodies[idx].cache = build_display_cache(&self.bodies[idx].kind);
                format!(
                    "Sketch-on-Face #{} ({}, depth={depth:.2}, draft={draft_deg:.1}°) -> {} faces, χ={}, closed={}",
                    face_index,
                    if mode == "boss" { "Extrude Boss +" } else { "Cut Pocket -" },
                    rep.face_count,
                    rep.euler_characteristic,
                    rep.is_closed_manifold
                )
            }
            "translate" => {
                let ids = target_ids_from_json(json);
                let delta = DVec3::new(
                    json_f64(json, "dx", 0.0),
                    json_f64(json, "dy", 0.0),
                    json_f64(json, "dz", 0.0),
                );
                if ids.is_empty() {
                    return Err("No body id provided for move".into());
                }
                let mut indices = Vec::with_capacity(ids.len());
                for id in &ids {
                    indices.push(self.find_idx(*id)?);
                }
                self.push_undo();
                for idx in indices {
                    translate_body_kind(&mut self.bodies[idx].kind, delta);
                    self.bodies[idx].cache = build_display_cache(&self.bodies[idx].kind);
                }
                if ids.len() == 1 {
                    format!("Moved #{} by ({:.2}, {:.2}, {:.2})", ids[0], delta.x, delta.y, delta.z)
                } else {
                    format!("Moved {} bodies by ({:.2}, {:.2}, {:.2})", ids.len(), delta.x, delta.y, delta.z)
                }
            }
            "rotate" => {
                let ids = target_ids_from_json(json);
                let axis_str = json_str(json, "axis", "z");
                let deg = json_f64(json, "deg", 90.0).clamp(-360.0, 360.0);
                let axis = match axis_str.as_str() {
                    "x" | "X" => DVec3::X,
                    "y" | "Y" => DVec3::Y,
                    _ => DVec3::Z,
                };
                if ids.is_empty() {
                    return Err("No body id provided for rotate".into());
                }
                let mut indices = Vec::with_capacity(ids.len());
                let mut pivot_sum = DVec3::ZERO;
                for id in &ids {
                    let idx = self.find_idx(*id)?;
                    pivot_sum += (self.bodies[idx].cache.aabb_min + self.bodies[idx].cache.aabb_max) * 0.5;
                    indices.push(idx);
                }
                let pivot = pivot_sum / (indices.len() as f64);
                self.push_undo();
                for idx in indices {
                    rotate_body_kind(&mut self.bodies[idx].kind, pivot, axis, deg.to_radians());
                    self.bodies[idx].cache = build_display_cache(&self.bodies[idx].kind);
                }
                if ids.len() == 1 {
                    format!("Rotated #{} by {deg:+.1}° around {} axis", ids[0], axis_str.to_uppercase())
                } else {
                    format!("Rotated {} bodies by {deg:+.1}° around {}", ids.len(), axis_str.to_uppercase())
                }
            }
            "scale" => {
                let ids = target_ids_from_json(json);
                let factor = DVec3::new(
                    json_f64(json, "sx", 1.0).clamp(0.05, 20.0),
                    json_f64(json, "sy", 1.0).clamp(0.05, 20.0),
                    json_f64(json, "sz", 1.0).clamp(0.05, 20.0),
                );
                if ids.is_empty() {
                    return Err("No body id provided for scale".into());
                }
                let mut indices = Vec::with_capacity(ids.len());
                let mut pivot_sum = DVec3::ZERO;
                for id in &ids {
                    let idx = self.find_idx(*id)?;
                    pivot_sum += (self.bodies[idx].cache.aabb_min + self.bodies[idx].cache.aabb_max) * 0.5;
                    indices.push(idx);
                }
                let pivot = pivot_sum / (indices.len() as f64);
                self.push_undo();
                for idx in indices {
                    scale_body_kind(&mut self.bodies[idx].kind, pivot, factor);
                    self.bodies[idx].cache = build_display_cache(&self.bodies[idx].kind);
                }
                if ids.len() == 1 {
                    format!("Scaled #{} by ({:.2}, {:.2}, {:.2})", ids[0], factor.x, factor.y, factor.z)
                } else {
                    format!("Scaled {} bodies by ({:.2}, {:.2}, {:.2})", ids.len(), factor.x, factor.y, factor.z)
                }
            }
            "duplicate" => {
                let ids = target_ids_from_json(json);
                let shift = DVec3::new(
                    json_f64(json, "dx", 1.2),
                    json_f64(json, "dy", 0.0),
                    json_f64(json, "dz", 0.0),
                );
                if ids.is_empty() {
                    return Err("No body id provided for duplicate".into());
                }
                let mut clones = Vec::with_capacity(ids.len());
                for id in &ids {
                    let idx = self.find_idx(*id)?;
                    let mut cloned = self.bodies[idx].clone();
                    let new_id = self.alloc_id();
                    cloned.id = new_id;
                    cloned.locked = false;
                    cloned.name = format!("{} Copy", cloned.name);
                    cloned.color = self.next_color();
                    translate_body_kind(&mut cloned.kind, shift);
                    cloned.cache = build_display_cache(&cloned.kind);
                    clones.push(cloned);
                }
                self.push_undo();
                let n = clones.len();
                let first_new = clones[0].id;
                self.bodies.extend(clones);
                if n == 1 {
                    format!("Duplicated #{} -> #{first_new}", ids[0])
                } else {
                    format!("Duplicated {n} bodies")
                }
            }
            "delete" => {
                let ids = target_ids_from_json(json);
                if ids.is_empty() {
                    return Err("No body id provided for delete".into());
                }
                for id in &ids {
                    let _ = self.find_idx(*id)?;
                }
                self.push_undo();
                self.bodies.retain(|b| !ids.contains(&b.id));
                if ids.len() == 1 {
                    format!("Deleted body #{}", ids[0])
                } else {
                    format!("Deleted {} bodies", ids.len())
                }
            }
            "set_visible" => {
                let id = json_u64(json, "id", 0);
                let vis = json_bool(json, "visible", true);
                let idx = self.find_idx(id)?;
                self.bodies[idx].visible = vis;
                format!("{} #{}", if vis { "Shown" } else { "Hidden" }, id)
            }
            "set_locked" => {
                let id = json_u64(json, "id", 0);
                let locked = json_bool(json, "locked", false);
                let idx = self.find_idx(id)?;
                self.bodies[idx].locked = locked;
                format!("{} #{}", if locked { "Locked" } else { "Unlocked" }, id)
            }
            "group" => {
                let ids = target_ids_from_json(json);
                if ids.is_empty() {
                    return Err("Select one or more bodies to group".into());
                }
                let raw_name = json_str(json, "name", "");
                let gname = if raw_name.trim().is_empty() {
                    let existing = self
                        .bodies
                        .iter()
                        .filter_map(|b| b.group.as_deref())
                        .collect::<std::collections::HashSet<_>>()
                        .len();
                    format!("Group {}", existing + 1)
                } else {
                    raw_name.trim().to_string()
                };
                self.push_undo();
                let mut count = 0usize;
                for b in &mut self.bodies {
                    if ids.contains(&b.id) {
                        b.group = Some(gname.clone());
                        count += 1;
                    }
                }
                format!("Grouped {count} body(s) into '{gname}'")
            }
            "ungroup" => {
                let ids = target_ids_from_json(json);
                if ids.is_empty() {
                    return Err("Select bodies to ungroup".into());
                }
                self.push_undo();
                let mut count = 0usize;
                for b in &mut self.bodies {
                    if ids.contains(&b.id) && b.group.is_some() {
                        b.group = None;
                        count += 1;
                    }
                }
                format!("Ungrouped {count} body(s)")
            }
            "hide_selected" => {
                let ids = target_ids_from_json(json);
                if ids.is_empty() {
                    return Err("Nothing selected to hide".into());
                }
                self.push_undo();
                for b in &mut self.bodies {
                    if ids.contains(&b.id) {
                        b.visible = false;
                    }
                }
                format!("Hidden {} body(s) (Alt+H to unhide all)", ids.len())
            }
            "show_all" => {
                self.push_undo();
                for b in &mut self.bodies {
                    b.visible = true;
                }
                "Unhid all bodies".into()
            }
            "isolate" => {
                let ids = target_ids_from_json(json);
                if ids.is_empty() {
                    return Err("Select one or more bodies to isolate".into());
                }
                let others_already_hidden = self
                    .bodies
                    .iter()
                    .filter(|b| !ids.contains(&b.id))
                    .all(|b| !b.visible);
                self.push_undo();
                if others_already_hidden {
                    for b in &mut self.bodies {
                        b.visible = true;
                    }
                    "Exited Isolate mode — all bodies visible".into()
                } else {
                    for b in &mut self.bodies {
                        b.visible = ids.contains(&b.id);
                    }
                    format!("Isolated {} body(s) (press . again to restore all)", ids.len())
                }
            }
            "rename" => {
                let id = json_u64(json, "id", 0);
                let name = json_str(json, "name", "Body");
                let idx = self.find_idx(id)?;
                self.bodies[idx].name = name.clone();
                format!("Renamed #{id} -> {name}")
            }
            _ => return Err(format!("Unknown command op: '{op}'")),
        };
        self.last_ms = t0.elapsed().as_secs_f64() * 1000.0;
        self.last_message = msg.clone();
        Ok(msg)
    }

    /// Imports an ISO 10303-21 STEP AP242 text file via `kernel_io::import_step_ap242` into the scene.
    pub fn import_step(&mut self, filename: &str, step_text: &str) -> Result<String, String> {
        let t0 = Instant::now();
        let imp = import_step_ap242(step_text).map_err(|e| format!("STEP parse error: {e:?}"))?;
        let mut added = 0usize;
        self.push_undo();
        for (i, solid) in imp.solids.into_iter().enumerate() {
            let label = if i == 0 {
                format!("{filename} (B-Rep)")
            } else {
                format!("{filename} Solid #{}", i + 1)
            };
            self.add_body(
                label,
                BodyKind::SolidBRep {
                    brep: imp.brep.clone(),
                    solid,
                },
            );
            added += 1;
        }
        if !imp.nurbs_surfaces.is_empty() {
            let n = imp.nurbs_surfaces.len();
            self.add_body(
                format!("{filename} ({n} NURBS)"),
                BodyKind::NurbsGroup {
                    surfaces: imp.nurbs_surfaces,
                    extra_mesh: None,
                },
            );
            added += 1;
        }
        if added == 0 {
            self.undo_stack.pop();
            return Err("No supported B-Rep solids or B-Spline surfaces found in STEP file".into());
        }
        let msg = format!("Imported STEP '{filename}' -> {added} live kernel object(s)");
        self.last_ms = t0.elapsed().as_secs_f64() * 1000.0;
        self.last_message = msg.clone();
        Ok(msg)
    }

    /// Exports a specific body (or first STEP-capable visible body) to ISO 10303-21 STEP AP242.
    pub fn export_step(&self, id: Option<u64>) -> Result<(String, String), String> {
        let body = self
            .select_export_body(id)
            .ok_or("No body available to export")?;
        let stem = sanitize_stem(&body.name);
        match &body.kind {
            BodyKind::SolidBRep { brep, solid } => {
                Ok((stem.clone(), export_brep_solid_step(&stem, brep, *solid)))
            }
            BodyKind::CurvedTrimmed { tbrep, solid } => {
                Ok((stem.clone(), export_trimmed_brep_step(&stem, tbrep, &solid.faces)))
            }
            BodyKind::NurbsGroup { surfaces, .. } => {
                let refs: Vec<&NurbsSurface> = surfaces.iter().collect();
                Ok((stem.clone(), export_nurbs_surfaces_step(&stem, &refs)))
            }
            BodyKind::BezierGroup { patches, .. } => {
                let refs: Vec<&BezierSurface> = patches.iter().collect();
                Ok((stem.clone(), export_bezier_surfaces_step(&stem, &refs)))
            }
            BodyKind::SubdCage { net, levels, .. } => {
                let poly = subd_to_polynomial_g2_patches(net, *levels)
                    .map_err(|e| format!("SubD polynomial export failed: {e:?}"))?;
                let refs: Vec<&BezierSurface> = poly.patches.iter().collect();
                Ok((stem.clone(), export_bezier_surfaces_step(&stem, &refs)))
            }
            BodyKind::SdfField(_) => Err("SDF voxel meshes export to STL / GLB / OBJ (not analytic STEP)".into()),
        }
    }

    /// Exports a specific body (or all visible bodies merged) to binary glTF 2.0 (`.glb`).
    pub fn export_glb(&self, id: Option<u64>) -> Result<(String, Vec<u8>), String> {
        let (stem, (pos, nrm, tris)) = self.collect_mesh_for_export(id)?;
        let glb = export_mesh_glb(&stem, &pos, &nrm, None, &tris);
        Ok((stem, glb))
    }

    /// Exports a specific body (or all visible bodies merged) to binary `.stl`.
    pub fn export_stl(&self, id: Option<u64>) -> Result<(String, Vec<u8>), String> {
        let (stem, (pos, _nrm, tris)) = self.collect_mesh_for_export(id)?;
        let stl = export_mesh_stl_binary(&stem, &pos, &tris);
        Ok((stem, stl))
    }

    /// Exports a specific body (or all visible bodies merged) to Wavefront `.obj`.
    pub fn export_obj(&self, id: Option<u64>) -> Result<(String, String), String> {
        let (stem, (pos, nrm, tris)) = self.collect_mesh_for_export(id)?;
        let mut out = String::with_capacity(pos.len() * 64);
        let _ = writeln!(out, "# Aether Kernel — Aether Studio Export");
        let _ = writeln!(out, "o {stem}");
        for p in &pos {
            let _ = writeln!(out, "v {:.9} {:.9} {:.9}", p.x, p.y, p.z);
        }
        for n in &nrm {
            let _ = writeln!(out, "vn {:.9} {:.9} {:.9}", n.x, n.y, n.z);
        }
        for &[a, b, c] in &tris {
            let (i, j, k) = (a + 1, b + 1, c + 1);
            let _ = writeln!(out, "f {i}//{i} {j}//{j} {k}//{k}");
        }
        Ok((stem, out))
    }

    fn select_export_body(&self, id: Option<u64>) -> Option<&SceneBody> {
        if let Some(bid) = id {
            self.bodies.iter().find(|b| b.id == bid)
        } else {
            self.bodies.iter().find(|b| b.visible && b.cache.has_step)
                .or_else(|| self.bodies.iter().find(|b| b.visible))
        }
    }

    fn collect_mesh_for_export(
        &self,
        id: Option<u64>,
    ) -> Result<(String, IndexedMeshData), String> {
        let list: Vec<&SceneBody> = if let Some(bid) = id {
            self.bodies.iter().filter(|b| b.id == bid).collect()
        } else {
            self.bodies.iter().filter(|b| b.visible).collect()
        };
        if list.is_empty() {
            return Err("No visible geometry to export".into());
        }
        let stem = if list.len() == 1 {
            sanitize_stem(&list[0].name)
        } else {
            "aether_studio_scene".into()
        };
        let mut pos = Vec::new();
        let mut nrm = Vec::new();
        let mut tris = Vec::new();
        for b in list {
            let off = pos.len() as u32;
            pos.extend_from_slice(&b.cache.positions);
            nrm.extend_from_slice(&b.cache.normals);
            for &[a, bb, c] in &b.cache.triangles {
                tris.push([a + off, bb + off, c + off]);
            }
        }
        Ok((stem, (pos, nrm, tris)))
    }

    fn find_idx(&self, id: u64) -> Result<usize, String> {
        self.bodies
            .iter()
            .position(|b| b.id == id)
            .ok_or_else(|| format!("Body #{id} not found"))
    }

    /// Serializes the entire scene (including packed binary WebGL2 buffers & face metadata) to JSON.
    pub fn to_scene_json(&self) -> String {
        let mut bodies_json = String::from("[");
        for (idx, b) in self.bodies.iter().enumerate() {
            if idx > 0 {
                bodies_json.push(',');
            }
            let c = &b.cache;
            let pos_b64 = pack_f32_vec3(&c.positions);
            let nrm_b64 = pack_f32_vec3(&c.normals);
            let kh_b64 = pack_f32_kh(&c.curvatures_kh);
            let tri_b64 = pack_u32_tris(&c.triangles);
            let edge_b64 = pack_cage_lines(&c.edge_lines);
            let cage_b64 = pack_cage_lines(&c.cage_lines);
            let cvs_b64 = pack_f32_vec3(&c.cv_points);
            let tface_b64 = pack_i32_slice(&c.tri_face_idx);

            let mut metrics_json = String::from("[");
            for (mi, (k, v)) in c.metrics.iter().enumerate() {
                if mi > 0 {
                    metrics_json.push(',');
                }
                let _ = write!(metrics_json, "[\"{}\",\"{}\"]", escape_js(k), escape_js(v));
            }
            metrics_json.push(']');

            let mut faces_json = String::from("[");
            for (fi, fm) in c.faces_meta.iter().enumerate() {
                if fi > 0 {
                    faces_json.push(',');
                }
                let seg_b64 = pack_cage_lines(&fm.boundary_segments);
                let mut poly_json = String::from("[");
                for (pi, [px, py]) in fm.poly_2d.iter().enumerate() {
                    if pi > 0 {
                        poly_json.push(',');
                    }
                    let _ = write!(poly_json, "[{px:.4},{py:.4}]");
                }
                poly_json.push(']');
                let mut e_json = String::from("[");
                for (ei, &eidx) in fm.edge_indices.iter().enumerate() {
                    if ei > 0 {
                        e_json.push(',');
                    }
                    let _ = write!(e_json, "{eidx}");
                }
                e_json.push(']');
                let _ = write!(
                    faces_json,
                    r#"{{"i":{},"tag":{},"n":[{:.4},{:.4},{:.4}],"c":[{:.4},{:.4},{:.4}],"poly":{},"e":{},"segs":"{}"}}"#,
                    fm.face_index,
                    fm.tag_id,
                    fm.normal.x,
                    fm.normal.y,
                    fm.normal.z,
                    fm.centroid.x,
                    fm.centroid.y,
                    fm.centroid.z,
                    poly_json,
                    e_json,
                    seg_b64
                );
            }
            faces_json.push(']');

            let mut pick_edges_json = String::from("[");
            for (ei, em) in c.edges_meta.iter().enumerate() {
                if ei > 0 {
                    pick_edges_json.push(',');
                }
                let mut ch_json = String::new();
                if em.tangent_chain.len() > 1 {
                    ch_json.push_str(r#","ch":["#);
                    for (ci, &cidx) in em.tangent_chain.iter().enumerate() {
                        if ci > 0 {
                            ch_json.push(',');
                        }
                        let _ = write!(ch_json, "{cidx}");
                    }
                    ch_json.push(']');
                }
                let _ = write!(
                    pick_edges_json,
                    r#"{{"i":{},"a":[{:.5},{:.5},{:.5}],"b":[{:.5},{:.5},{:.5}],"len":{:.4},"ang":{:.1},"cvx":{}{}}}"#,
                    em.edge_index,
                    em.start.x,
                    em.start.y,
                    em.start.z,
                    em.end.x,
                    em.end.y,
                    em.end.z,
                    em.length,
                    em.dihedral_deg,
                    em.is_convex,
                    ch_json
                );
            }
            pick_edges_json.push(']');

            let extra_props = match &b.kind {
                BodyKind::BezierGroup { continuity, .. } => {
                    format!(r#","continuity":"{}""#, escape_js(continuity))
                }
                BodyKind::SubdCage { levels, polynomial, .. } => {
                    format!(r#","levels":{levels},"polynomial":{polynomial}"#)
                }
                _ => String::new(),
            };

            let rep = b.kind.rep_info();
            let group_json = match &b.group {
                Some(g) => format!(r#""{}""#, escape_js(g)),
                None => "null".into(),
            };
            let _ = write!(
                bodies_json,
                r#"{{"id":{},"name":"{}","badge":"{}","rep":{{"pill":"{}","cat":"{}","title":"{}","topo":"{}","math":"{}","ops":"{}","rgb":[{:.3},{:.3},{:.3}]}},"visible":{},"locked":{},"group":{},"color":[{:.3},{:.3},{:.3}],"has_step":{},"verts":{},"tris":{},"aabb":[{:.3},{:.3},{:.3},{:.3},{:.3},{:.3}],"metrics":{},"faces":{},"pick_edges":{},"pos":"{}","nrm":"{}","kh":"{}","idx":"{}","tface":"{}","edges":"{}","cage":"{}","cvs":"{}"{}}}"#,
                b.id,
                escape_js(&b.name),
                b.kind.kind_badge(),
                escape_js(rep.pill),
                escape_js(rep.category),
                escape_js(rep.title),
                escape_js(rep.topology),
                escape_js(rep.math),
                escape_js(rep.ops),
                rep.rgb[0],
                rep.rgb[1],
                rep.rgb[2],
                b.visible,
                b.locked,
                group_json,
                b.color[0],
                b.color[1],
                b.color[2],
                c.has_step,
                c.positions.len(),
                c.triangles.len(),
                c.aabb_min.x,
                c.aabb_min.y,
                c.aabb_min.z,
                c.aabb_max.x,
                c.aabb_max.y,
                c.aabb_max.z,
                metrics_json,
                faces_json,
                pick_edges_json,
                pos_b64,
                nrm_b64,
                kh_b64,
                tri_b64,
                tface_b64,
                edge_b64,
                cage_b64,
                cvs_b64,
                extra_props
            );
        }
        bodies_json.push(']');

        format!(
            r#"{{"ok":true,"message":"{}","ms":{:.2},"can_undo":{},"can_redo":{},"bodies":{}}}"#,
            escape_js(&self.last_message),
            self.last_ms,
            !self.undo_stack.is_empty(),
            !self.redo_stack.is_empty(),
            bodies_json
        )
    }
}

// ============================= Direct-Modeling Kernel Helpers =============================

fn build_display_cache(kind: &BodyKind) -> DisplayCache {
    match kind {
        BodyKind::SolidBRep { brep, solid } => build_brep_cache(brep, *solid),
        BodyKind::CurvedTrimmed { tbrep, solid } => build_trimmed_cache(tbrep, solid),
        BodyKind::NurbsGroup {
            surfaces,
            extra_mesh,
        } => build_nurbs_cache(surfaces, extra_mesh.as_ref()),
        BodyKind::BezierGroup {
            patches,
            continuity,
        } => build_bezier_cache(patches, continuity),
        BodyKind::SubdCage {
            net,
            levels,
            polynomial,
        } => build_subd_cache(net, *levels, *polynomial),
        BodyKind::SdfField(spec) => build_sdf_cache(spec),
    }
}

fn compute_aabb(pts: &[DVec3]) -> (DVec3, DVec3) {
    if pts.is_empty() {
        return (DVec3::ZERO, DVec3::ZERO);
    }
    let mut mn = DVec3::splat(f64::INFINITY);
    let mut mx = DVec3::splat(f64::NEG_INFINITY);
    for &p in pts {
        mn = DVec3::new(mn.x.min(p.x), mn.y.min(p.y), mn.z.min(p.z));
        mx = DVec3::new(mx.x.max(p.x), mx.y.max(p.y), mx.z.max(p.z));
    }
    (mn, mx)
}

fn build_brep_cache(brep: &BRep, solid_id: SolidId) -> DisplayCache {
    let mut positions = Vec::new();
    let mut normals = Vec::new();
    let mut triangles = Vec::new();
    let mut tri_face_idx = Vec::new();
    let mut faces_meta = Vec::new();

    type QuantPt = (i64, i64, i64);
    let qpt = |p: DVec3| -> QuantPt {
        (
            (p.x * 1e5).round() as i64,
            (p.y * 1e5).round() as i64,
            (p.z * 1e5).round() as i64,
        )
    };

    // Pass 1: accumulate incident face normals per quantized 3D vertex for smooth fillet shading
    // (vertices across smooth creases <= 28° share smooth normals; sharp corners stay crisp!)
    let mut vert_face_normals: HashMap<QuantPt, Vec<DVec3>> = HashMap::new();
    if let Some(solid) = brep.solids.get(solid_id) {
        for &fid in &solid.faces {
            let Some(face) = brep.faces.get(fid) else {
                continue;
            };
            let n = face.normal.normalize();
            for &vid in &face.vertices {
                if let Some(v) = brep.vertices.get(vid) {
                    vert_face_normals.entry(qpt(v.point)).or_default().push(n);
                }
            }
        }
    }

    const SMOOTH_COS_THRESHOLD: f64 = 0.883; // cos(28°) — smooths rolling-ball fillets, keeps 45° chamfers & 90° edges crisp

    if let Some(solid) = brep.solids.get(solid_id) {
        for (fi, &fid) in solid.faces.iter().enumerate() {
            let Some(face) = brep.faces.get(fid) else {
                continue;
            };
            let pts: Vec<DVec3> = face
                .vertices
                .iter()
                .filter_map(|&vid| brep.vertices.get(vid).map(|v| v.point))
                .collect();
            let m = pts.len();
            if m < 3 {
                continue;
            }

            let mut segs = Vec::with_capacity(m);
            for k in 0..m {
                segs.push([pts[k], pts[(k + 1) % m]]);
            }

            let n = face.normal.normalize();
            let centroid = brep.face_centroid(fid);

            // Local face frame for ear-clipping triangulation and Sketch-on-Face reference boundary
            let ref_v = if n.x.abs() < 0.9 { DVec3::X } else { DVec3::Y };
            let u_ax = ref_v.cross(n).normalize();
            let v_ax = n.cross(u_ax);
            let poly_2d: Vec<[f64; 2]> = pts
                .iter()
                .map(|&p| [(p - centroid).dot(u_ax), (p - centroid).dot(v_ax)])
                .collect();
            faces_meta.push(FaceMeta {
                face_index: fi,
                normal: n,
                centroid,
                tag_id: face.tag.0,
                boundary_segments: segs,
                poly_2d,
                edge_indices: Vec::new(),
            });
            let pts2: Vec<(f64, f64)> = pts
                .iter()
                .map(|&p| ((p - pts[0]).dot(u_ax), (p - pts[0]).dot(v_ax)))
                .collect();

            let base = positions.len() as u32;
            for &p in &pts {
                positions.push(p);
                // Crease-angle smooth normal: average only adjacent normals within 28° of `n`
                let mut smooth_n = n;
                if let Some(adj) = vert_face_normals.get(&qpt(p)) {
                    let mut sum = DVec3::ZERO;
                    for &an in adj {
                        if an.dot(n) >= SMOOTH_COS_THRESHOLD {
                            sum += an;
                        }
                    }
                    if sum.length_squared() > 1e-12 {
                        smooth_n = sum.normalize();
                    }
                }
                normals.push(smooth_n);
            }
            for [ia, ib, ic] in ear_clip_2d(&pts2) {
                triangles.push([base + ia as u32, base + ib as u32, base + ic as u32]);
                tri_face_idx.push(fi as i32);
            }
        }
    }

    // Extract ONLY sharp topological feature edges (>= 20°) so flat faces have zero internal
    // coplanar split lines and curved fillets render smoothly without cross-section clutter!
    let solid_edges = brep.extract_edges(solid_id);
    for e in &solid_edges {
        if let Some(fa) = faces_meta.get_mut(e.face_a)
            && !fa.edge_indices.contains(&e.edge_index)
        {
            fa.edge_indices.push(e.edge_index);
        }
        if let Some(fb) = faces_meta.get_mut(e.face_b)
            && !fb.edge_indices.contains(&e.edge_index)
        {
            fb.edge_indices.push(e.edge_index);
        }
    }
    let edges_meta: Vec<EdgeMeta> = solid_edges
        .iter()
        .map(|e| EdgeMeta {
            edge_index: e.edge_index,
            start: e.start,
            end: e.end,
            length: e.length,
            dihedral_deg: e.dihedral_rad.to_degrees(),
            is_convex: e.is_convex,
            tangent_chain: expand_tangent_edge_chain(&solid_edges, e.edge_index),
        })
        .collect();
    let edge_lines: Vec<[DVec3; 2]> = edges_meta.iter().map(|e| [e.start, e.end]).collect();
    // Collect unique sharp B-Rep vertices for `1` Vertex/CV selection mode
    let mut cv_seen: std::collections::HashSet<QuantPt> = std::collections::HashSet::new();
    let mut cv_points: Vec<DVec3> = Vec::new();
    for e in &edges_meta {
        for p in [e.start, e.end] {
            if cv_seen.insert(qpt(p)) {
                cv_points.push(p);
            }
        }
    }
    let rep = brep.validate_solid(solid_id);
    let (aabb_min, aabb_max) = compute_aabb(&positions);
    let curvatures_kh = vec![(0.0, 0.0); positions.len()];
    let metrics = vec![
        ("B-Rep Faces".into(), format!("{}", rep.face_count)),
        ("Euler χ".into(), format!("{}", rep.euler_characteristic)),
        (
            "Manifold".into(),
            if rep.is_closed_manifold { "Closed 2-Manifold".into() } else { "Open".into() },
        ),
        ("Sharp Edges".into(), format!("{}", edges_meta.len())),
    ];
    DisplayCache {
        positions,
        normals,
        curvatures_kh,
        triangles,
        tri_face_idx,
        edge_lines,
        cage_lines: Vec::new(),
        cv_points,
        faces_meta,
        edges_meta,
        aabb_min,
        aabb_max,
        metrics,
        has_step: true,
    }
}

fn build_trimmed_cache(tbrep: &TrimmedBRep, solid: &TrimmedSolid) -> DisplayCache {
    let mesh = tessellate_trimmed_solid(tbrep, solid, 22, 22);
    let vol = mesh_signed_volume(&mesh);
    let mut edge_lines = Vec::new();
    for &fid in &solid.faces {
        let Some(face) = tbrep.faces.get(fid) else {
            continue;
        };
        let mut loop_ids = vec![face.outer_loop];
        loop_ids.extend_from_slice(&face.inner_loops);
        for lid in loop_ids {
            let Some(lp) = tbrep.loops.get(lid) else {
                continue;
            };
            for &cid in &lp.coedges {
                let Some(ce) = tbrep.coedges.get(cid) else {
                    continue;
                };
                if ce.pcurve_uv.len() >= 2 {
                    for w in ce.pcurve_uv.windows(2) {
                        let pa = eval_surface_geom(&face.surface, w[0].x, w[0].y);
                        let pb = eval_surface_geom(&face.surface, w[1].x, w[1].y);
                        edge_lines.push([pa, pb]);
                    }
                }
            }
        }
    }
    let (aabb_min, aabb_max) = compute_aabb(&mesh.positions);
    let curvatures_kh = vec![(0.0, 0.0); mesh.positions.len()];
    let tri_face_idx = vec![-1; mesh.triangles.len()];
    let metrics = vec![
        ("Trimmed Faces".into(), format!("{}", solid.faces.len())),
        ("Signed Vol".into(), format!("{vol:.3}")),
        ("STEP Holes".into(), "FACE_BOUND".into()),
        ("Triangulation".into(), "Conforming CDT".into()),
    ];
    DisplayCache {
        positions: mesh.positions,
        normals: mesh.normals,
        curvatures_kh,
        triangles: mesh.triangles,
        tri_face_idx,
        edge_lines,
        cage_lines: Vec::new(),
        cv_points: Vec::new(),
        faces_meta: Vec::new(),
        edges_meta: Vec::new(),
        aabb_min,
        aabb_max,
        metrics,
        has_step: true,
    }
}

fn build_nurbs_cache(
    surfaces: &[NurbsSurface],
    extra: Option<&IndexedMeshData>,
) -> DisplayCache {
    let mut positions = Vec::new();
    let mut normals = Vec::new();
    let mut curvatures_kh = Vec::new();
    let mut triangles = Vec::new();
    let mut edge_lines = Vec::new();
    let mut cage_lines = Vec::new();
    let mut cv_points = Vec::new();

    for s in surfaces {
        let m = tessellate_surface(s, 48, 36, ZebraConfig::default());
        let off = positions.len() as u32;
        for v in &m.vertices {
            positions.push(v.position);
            normals.push(v.normal);
            curvatures_kh.push((v.gaussian_k as f32, v.mean_h as f32));
        }
        for &[a, b, c] in &m.triangles {
            triangles.push([a + off, b + off, c + off]);
        }
        push_surface_boundary_edges(s, &mut edge_lines);
        let proj = |i: usize, j: usize| -> DVec3 {
            let h = s.cp_hom(i, j);
            let inv = if h.w.abs() > 1e-12 { 1.0 / h.w } else { 1.0 };
            DVec3::new(h.x * inv, h.y * inv, h.z * inv)
        };
        for i in 0..s.nu() {
            for j in 0..s.nv() {
                let p = proj(i, j);
                cv_points.push(p);
                if i + 1 < s.nu() {
                    cage_lines.push([p, proj(i + 1, j)]);
                }
                if j + 1 < s.nv() {
                    cage_lines.push([p, proj(i, j + 1)]);
                }
            }
        }
    }
    if let Some((ep, en, et)) = extra {
        let off = positions.len() as u32;
        positions.extend_from_slice(ep);
        normals.extend_from_slice(en);
        curvatures_kh.extend(std::iter::repeat_n((0.0, 0.0), ep.len()));
        for &[a, b, c] in et {
            triangles.push([a + off, b + off, c + off]);
        }
    }

    let (aabb_min, aabb_max) = compute_aabb(&positions);
    let tri_face_idx = vec![-1; triangles.len()];
    let metrics = vec![
        ("NURBS Surfaces".into(), format!("{}", surfaces.len())),
        (
            "Degree".into(),
            surfaces
                .first()
                .map(|s| format!("{} × {}", s.deg_u(), s.deg_v()))
                .unwrap_or_else(|| "—".into()),
        ),
        ("STEP AP242".into(), "Exact Rational".into()),
        ("Triangles".into(), format!("{}", triangles.len())),
    ];
    DisplayCache {
        positions,
        normals,
        curvatures_kh,
        triangles,
        tri_face_idx,
        edge_lines,
        cage_lines,
        cv_points,
        faces_meta: Vec::new(),
        edges_meta: Vec::new(),
        aabb_min,
        aabb_max,
        metrics,
        has_step: true,
    }
}

fn build_bezier_cache(patches: &[BezierSurface], continuity: &str) -> DisplayCache {
    let mut positions = Vec::new();
    let mut normals = Vec::new();
    let mut curvatures_kh = Vec::new();
    let mut triangles = Vec::new();
    let mut edge_lines = Vec::new();
    let mut cage_lines = Vec::new();
    let mut cv_points = Vec::new();

    for p in patches {
        let m = tessellate_surface(p, 36, 36, ZebraConfig::default());
        let off = positions.len() as u32;
        for v in &m.vertices {
            positions.push(v.position);
            normals.push(v.normal);
            curvatures_kh.push((v.gaussian_k as f32, v.mean_h as f32));
        }
        for &[a, b, c] in &m.triangles {
            triangles.push([a + off, b + off, c + off]);
        }
        push_surface_boundary_edges(p, &mut edge_lines);
        for i in 0..=p.deg_u() {
            for j in 0..=p.deg_v() {
                cv_points.push(p.cp(i, j));
                if i < p.deg_u() {
                    cage_lines.push([p.cp(i, j), p.cp(i + 1, j)]);
                }
                if j < p.deg_v() {
                    cage_lines.push([p.cp(i, j), p.cp(i, j + 1)]);
                }
            }
        }
    }

    let mut metrics = vec![
        ("Patches".into(), format!("{}", patches.len())),
        ("Seam Mode".into(), continuity.to_string()),
    ];
    if patches.len() >= 2 {
        let rep = measure_surface_seam(&patches[0], EdgeSide::U1, &patches[1], EdgeSide::U0, false, 36);
        metrics.push(("G1 Angle".into(), format!("{:.2e}°", rep.max_normal_angle_deg)));
        metrics.push(("G2 Curv Δ".into(), format!("{:.2e}", rep.max_cross_curvature_diff)));
    }
    let (aabb_min, aabb_max) = compute_aabb(&positions);
    let tri_face_idx = vec![-1; triangles.len()];
    DisplayCache {
        positions,
        normals,
        curvatures_kh,
        triangles,
        tri_face_idx,
        edge_lines,
        cage_lines,
        cv_points,
        faces_meta: Vec::new(),
        edges_meta: Vec::new(),
        aabb_min,
        aabb_max,
        metrics,
        has_step: true,
    }
}

fn build_subd_cache(net: &SubdControlNet, levels: usize, polynomial: bool) -> DisplayCache {
    let mut positions = Vec::new();
    let mut normals = Vec::new();
    let mut curvatures_kh = Vec::new();
    let mut triangles = Vec::new();
    let mut edge_lines = Vec::new();
    let mut cage_lines = Vec::new();

    for face in &net.faces {
        let m = face.len();
        for k in 0..m {
            cage_lines.push([net.vertices[face[k]], net.vertices[face[(k + 1) % m]]]);
        }
    }

    let metrics = if polynomial {
        let complex = subd_to_polynomial_g2_patches(net, levels).expect("poly subd succeeds");
        let (g0, g1) = measure_polynomial_complex_continuity(&complex, 8).unwrap_or((0.0, 0.0));
        for p in &complex.patches {
            let m = tessellate_surface(p, 7, 7, ZebraConfig::default());
            let off = positions.len() as u32;
            for v in &m.vertices {
                positions.push(v.position);
                normals.push(v.normal);
                curvatures_kh.push((v.gaussian_k as f32, v.mean_h as f32));
            }
            for &[a, b, c] in &m.triangles {
                triangles.push([a + off, b + off, c + off]);
            }
            push_surface_boundary_edges(p, &mut edge_lines);
        }
        vec![
            ("Caps".into(), format!("{} Deg-5×5", complex.biquintic_cap_count)),
            ("Regular C2".into(), format!("{}", complex.regular_patch_count)),
            ("Max G0".into(), format!("{g0:.2e}")),
            ("Max G1".into(), format!("{g1:.2e}°")),
        ]
    } else {
        let complex = subd_to_gregory_patches(net, levels).expect("gregory subd succeeds");
        let (g0, g1) = measure_gregory_complex_continuity(&complex, 8).unwrap_or((0.0, 0.0));
        for p in &complex.patches {
            let m = tessellate_surface(p, 7, 7, ZebraConfig::default());
            let off = positions.len() as u32;
            for v in &m.vertices {
                positions.push(v.position);
                normals.push(v.normal);
                curvatures_kh.push((v.gaussian_k as f32, v.mean_h as f32));
            }
            for &[a, b, c] in &m.triangles {
                triangles.push([a + off, b + off, c + off]);
            }
            push_surface_boundary_edges(p, &mut edge_lines);
        }
        vec![
            ("Caps".into(), format!("{} G1 Gregory", complex.gregory_patch_count)),
            ("Regular C2".into(), format!("{}", complex.regular_patch_count)),
            ("Max G0".into(), format!("{g0:.2e}")),
            ("Max G1".into(), format!("{g1:.2e}°")),
        ]
    };

    let (aabb_min, aabb_max) = compute_aabb(&positions);
    let tri_face_idx = vec![-1; triangles.len()];
    DisplayCache {
        positions,
        normals,
        curvatures_kh,
        triangles,
        tri_face_idx,
        edge_lines,
        cage_lines,
        cv_points: net.vertices.clone(),
        faces_meta: Vec::new(),
        edges_meta: Vec::new(),
        aabb_min,
        aabb_max,
        metrics,
        has_step: true,
    }
}

fn build_sdf_cache(spec: &SdfBodySpec) -> DisplayCache {
    let half = spec.size + 0.65;
    let bounds = IntervalBox3::from_points(&[
        spec.center - DVec3::splat(half),
        spec.center + DVec3::splat(half),
    ]);
    let (positions, normals, triangles, metrics) = if spec.gyroid {
        let field = SmoothIntersect {
            a: SdfBox {
                center: spec.center,
                half_extents: DVec3::splat(spec.size),
                rounding: 0.14,
            },
            b: GyroidLattice {
                frequency: spec.param.clamp(1.2, 3.6),
                wall_thickness: 0.44,
            },
            k: spec.blend_k.max(0.04),
        };
        let mesh = extract_isosurface(&field, bounds, spec.res, spec.res, spec.res);
        let met = vec![
            ("SDF Type".into(), "TPMS Gyroid".into()),
            ("Grid".into(), format!("{}³", spec.res)),
            ("Triangles".into(), format!("{}", mesh.triangles.len())),
            ("Export".into(), "STL / GLB / OBJ".into()),
        ];
        (mesh.positions, mesh.normals, mesh.triangles, met)
    } else {
        let hole_r = spec.param.clamp(0.2, spec.size * 0.82);
        let field = SmoothSubtract {
            a: SdfBox {
                center: spec.center,
                half_extents: DVec3::splat(spec.size),
                rounding: 0.0,
            },
            b: SdfCylinder {
                center: spec.center,
                radius: hole_r,
                half_height: spec.size + 0.8,
            },
            k: spec.blend_k,
        };
        let sparse = extract_dual_contour_sparse(
            &field,
            bounds,
            spec.res,
            spec.res,
            spec.res,
            SparseDualContourConfig::default(),
        );
        let met = vec![
            ("SDF Type".into(), "Sparse Octree QEF".into()),
            ("Active Bricks".into(), format!("{:.0}%", sparse.evaluated_volume_fraction * 100.0)),
            ("Triangles".into(), format!("{}", sparse.mesh.triangles.len())),
            ("Blend k".into(), format!("{:.2}", spec.blend_k)),
        ];
        (
            sparse.mesh.positions,
            sparse.mesh.normals,
            sparse.mesh.triangles,
            met,
        )
    };
    let (aabb_min, aabb_max) = compute_aabb(&positions);
    let curvatures_kh = vec![(0.0, 0.0); positions.len()];
    let tri_face_idx = vec![-1; triangles.len()];
    DisplayCache {
        positions,
        normals,
        curvatures_kh,
        triangles,
        tri_face_idx,
        edge_lines: Vec::new(),
        cage_lines: Vec::new(),
        cv_points: Vec::new(),
        faces_meta: Vec::new(),
        edges_meta: Vec::new(),
        aabb_min,
        aabb_max,
        metrics,
        has_step: false,
    }
}

fn push_surface_boundary_edges<S: ParametricSurface>(surf: &S, out: &mut Vec<[DVec3; 2]>) {
    let (u0, u1) = surf.domain_u();
    let (v0, v1) = surf.domain_v();
    let steps = 24usize;
    for side in 0..4 {
        let mut prev = None;
        for k in 0..=steps {
            let t = k as f64 / steps as f64;
            let (u, v) = match side {
                0 => (u0 + (u1 - u0) * t, v0),
                1 => (u0 + (u1 - u0) * t, v1),
                2 => (u0, v0 + (v1 - v0) * t),
                _ => (u1, v0 + (v1 - v0) * t),
            };
            let pt = surf.evaluate(u, v).point;
            if let Some(p0) = prev {
                out.push([p0, pt]);
            }
            prev = Some(pt);
        }
    }
}

fn eval_surface_geom(s: &SurfaceGeom, u: f64, v: f64) -> DVec3 {
    match s {
        SurfaceGeom::Plane(p) => p.evaluate(u, v).point,
        SurfaceGeom::Cylinder(c) => c.evaluate(u, v).point,
        SurfaceGeom::Sphere(sp) => sp.evaluate(u, v).point,
        SurfaceGeom::Bezier(b) => b.evaluate(u, v).point,
        SurfaceGeom::Nurbs(n) => n.evaluate(u, v).point,
    }
}

/// Smart Boolean dispatcher handling both planar B-Rep Booleans and exact curved SSI Booleans!
fn perform_smart_boolean(
    target: &BodyKind,
    tool: &BodyKind,
    op: BooleanOp,
    feat: FeatureId,
) -> Result<(BodyKind, String), String> {
    match (target, tool) {
        (
            BodyKind::SolidBRep {
                brep: b1,
                solid: s1,
            },
            BodyKind::SolidBRep {
                brep: b2,
                solid: s2,
            },
        ) => {
            let mut merged = b1.clone();
            let s2_copy = copy_solid_into_brep(b2, *s2, &mut merged, feat);
            let res = boolean_op(&mut merged, *s1, s2_copy, op, feat)
                .ok_or("Planar B-Rep Boolean produced empty solid")?;
            let rep = merged.validate_solid(res);
            Ok((
                BodyKind::SolidBRep {
                    brep: merged,
                    solid: res,
                },
                format!(
                    "Exact Planar B-Rep Boolean ({op:?}) -> {} faces, χ={}, closed={}",
                    rep.face_count, rep.euler_characteristic, rep.is_closed_manifold
                ),
            ))
        }
        (
            BodyKind::CurvedTrimmed {
                tbrep: tb1,
                solid: ts1,
            },
            BodyKind::CurvedTrimmed {
                tbrep: tb2,
                solid: ts2,
            },
        ) => {
            let mut merged = tb1.clone();
            let ts2_copy = copy_trimmed_solid_into(tb2, ts2, &mut merged, feat);
            let res = curved_boolean_op(&mut merged, ts1, &ts2_copy, op, SsiConfig::default(), feat);
            if res.faces.is_empty() {
                return Err("Curved Boolean produced empty solid".into());
            }
            let n = res.faces.len();
            Ok((
                BodyKind::CurvedTrimmed {
                    tbrep: merged,
                    solid: res,
                },
                format!("Exact Curved SSI Boolean ({op:?}) -> {n} Conforming-CDT trimmed faces"),
            ))
        }
        (
            BodyKind::SolidBRep {
                brep: b1,
                solid: s1,
            },
            BodyKind::CurvedTrimmed {
                tbrep: tb2,
                solid: ts2,
            },
        ) => {
            // If B-Rep target is an axis-aligned box, promote to exact Curved Trimmed Box for true curved SSI Boolean!
            if let Some((mn, mx)) = detect_axis_aligned_box(b1, *s1) {
                let mut merged = TrimmedBRep::new();
                let tbox = create_trimmed_box(&mut merged, mn, mx, FeatureId(1));
                let ts2_copy = copy_trimmed_solid_into(tb2, ts2, &mut merged, FeatureId(2));
                let res =
                    curved_boolean_op(&mut merged, &tbox, &ts2_copy, op, SsiConfig::default(), feat);
                if res.faces.is_empty() {
                    return Err("Curved Box Boolean produced empty solid".into());
                }
                let n = res.faces.len();
                return Ok((
                    BodyKind::CurvedTrimmed {
                        tbrep: merged,
                        solid: res,
                    },
                    format!("Exact Curved SSI Boolean (Box {op:?} Curved) -> {n} CDT trimmed faces"),
                ));
            }
            // Otherwise if tool is a Cylinder, convert Cylinder to a 24-sided watertight B-Rep prism so you can drill ANY custom sketch/bracket!
            if let SolidOracle::Cylinder {
                frame,
                radius,
                height,
            } = ts2.oracle
            {
                let mut merged = b1.clone();
                let poly: Vec<DVec2> = (0..24)
                    .map(|k| {
                        let a = TAU * (k as f64) / 24.0;
                        DVec2::new(radius * a.cos(), radius * a.sin())
                    })
                    .collect();
                let cyl_ext = extrude_profile_brep(
                    &mut merged,
                    frame,
                    &poly,
                    height,
                    0.0,
                    feat,
                )
                .map_err(|e| format!("{e:?}"))?;
                let res = boolean_op(&mut merged, *s1, cyl_ext.solid, op, feat)
                    .ok_or("Boolean with cylindrical tool produced empty solid")?;
                let rep = merged.validate_solid(res);
                return Ok((
                    BodyKind::SolidBRep {
                        brep: merged,
                        solid: res,
                    },
                    format!(
                        "Boolean on Custom B-Rep Solid ({op:?}) -> {} faces, χ={}",
                        rep.face_count, rep.euler_characteristic
                    ),
                ));
            }
            Err("Boolean between arbitrary non-box planar solid and general curved solid is not yet supported".into())
        }
        (
            BodyKind::CurvedTrimmed {
                tbrep: tb1,
                solid: ts1,
            },
            BodyKind::SolidBRep {
                brep: b2,
                solid: s2,
            },
        ) => {
            if let Some((mn, mx)) = detect_axis_aligned_box(b2, *s2) {
                let mut merged = tb1.clone();
                let tbox = create_trimmed_box(&mut merged, mn, mx, FeatureId(2));
                let res = curved_boolean_op(&mut merged, ts1, &tbox, op, SsiConfig::default(), feat);
                if res.faces.is_empty() {
                    return Err("Curved Boolean produced empty solid".into());
                }
                let n = res.faces.len();
                return Ok((
                    BodyKind::CurvedTrimmed {
                        tbrep: merged,
                        solid: res,
                    },
                    format!("Exact Curved SSI Boolean (Curved {op:?} Box) -> {n} CDT trimmed faces"),
                ));
            }
            Err("Select two B-Rep solids or Curved/Box solids for Booleans".into())
        }
        _ => Err("Booleans require two B-Rep or Curved Trimmed solids".into()),
    }
}

/// Direct Push/Pull on ANY planar face of a `BRep` solid.
fn push_pull_brep_face(
    brep: &mut BRep,
    solid: SolidId,
    face_index: usize,
    distance: f64,
    f1: FeatureId,
    f2: FeatureId,
) -> Result<SolidId, String> {
    let faces = brep
        .solids
        .get(solid)
        .ok_or("Solid missing")?
        .faces
        .clone();
    let f_idx = face_index.min(faces.len().saturating_sub(1));
    let face = brep.faces.get(faces[f_idx]).ok_or("Face missing")?.clone();
    let pts: Vec<DVec3> = face
        .vertices
        .iter()
        .filter_map(|&vid| brep.vertices.get(vid).map(|v| v.point))
        .collect();
    if pts.len() < 3 {
        return Err("Degenerate face loop".into());
    }
    let n = face.normal.normalize();
    let ref_v = if n.x.abs() < 0.9 { DVec3::X } else { DVec3::Y };
    let u_ax = ref_v.cross(n).normalize();
    let v_ax = n.cross(u_ax);
    let origin = pts[0];

    let eps = 1e-3;
    if distance > 0.0 {
        let poly2: Vec<DVec2> = pts
            .iter()
            .map(|&p| DVec2::new((p - origin).dot(u_ax), (p - origin).dot(v_ax)))
            .collect();
        let frame = Axis3 {
            origin: origin - n * eps,
            x_axis: u_ax,
            y_axis: v_ax,
            z_axis: n,
        };
        let ext = extrude_profile_brep(brep, frame, &ensure_ccw(poly2), distance + eps, 0.0, f1)
            .map_err(|e| format!("Pull prism failed: {e:?}"))?;
        boolean_op(brep, solid, ext.solid, BooleanOp::Union, f2)
            .ok_or_else(|| "Pull union failed".into())
    } else {
        // Push inward: extrude along -n starting slightly outside the face and subtract!
        let neg_n = -n;
        let v_ax_neg = neg_n.cross(u_ax);
        let poly2: Vec<DVec2> = pts
            .iter()
            .map(|&p| DVec2::new((p - origin).dot(u_ax), (p - origin).dot(v_ax_neg)))
            .collect();
        let frame = Axis3 {
            origin: origin + n * eps,
            x_axis: u_ax,
            y_axis: v_ax_neg,
            z_axis: neg_n,
        };
        let ext = extrude_profile_brep(brep, frame, &ensure_ccw(poly2), distance.abs() + eps, 0.0, f1)
            .map_err(|e| format!("Push prism failed: {e:?}"))?;
        boolean_op(brep, solid, ext.solid, BooleanOp::Difference, f2)
            .ok_or_else(|| "Push cut failed (would erase entire solid)".into())
    }
}

/// Sketch directly on ANY planar face of a `BRep` solid and either extrude a Boss (`is_boss = true`)
/// or cut a Pocket (`is_boss = false`) cleanly into the solid.
#[allow(clippy::too_many_arguments)]
fn sketch_on_brep_face(
    brep: &mut BRep,
    solid: SolidId,
    face_index: usize,
    pts_2d: &[DVec2],
    depth: f64,
    draft_rad: f64,
    is_boss: bool,
    f1: FeatureId,
    f2: FeatureId,
) -> Result<SolidId, String> {
    let faces = brep
        .solids
        .get(solid)
        .ok_or("Solid missing")?
        .faces
        .clone();
    let f_idx = face_index.min(faces.len().saturating_sub(1));
    let fid = faces[f_idx];
    let face = brep.faces.get(fid).ok_or("Face missing")?.clone();
    let n = face.normal.normalize();
    let centroid = brep.face_centroid(fid);
    let ref_v = if n.x.abs() < 0.9 { DVec3::X } else { DVec3::Y };
    let u_ax = ref_v.cross(n).normalize();
    let v_ax = n.cross(u_ax);

    let eps = 1e-3;
    if is_boss {
        let frame = Axis3 {
            origin: centroid - n * eps,
            x_axis: u_ax,
            y_axis: v_ax,
            z_axis: n,
        };
        let poly = ensure_ccw(pts_2d.to_vec());
        let ext = extrude_profile_brep(brep, frame, &poly, depth + eps, draft_rad, f1)
            .map_err(|e| format!("Boss extrude failed: {e:?}"))?;
        boolean_op(brep, solid, ext.solid, BooleanOp::Union, f2)
            .ok_or_else(|| "Boss union failed".into())
    } else {
        // Cut Pocket inward along -n starting slightly outside the face!
        // Note: flipping z_axis -> -n flips v_axis -> -v_ax, so mirror y -> -y in 2D to preserve orientation!
        let neg_n = -n;
        let v_ax_neg = neg_n.cross(u_ax); // equals -v_ax
        let flipped: Vec<DVec2> = pts_2d.iter().map(|p| DVec2::new(p.x, -p.y)).collect();
        let frame = Axis3 {
            origin: centroid + n * eps,
            x_axis: u_ax,
            y_axis: v_ax_neg,
            z_axis: neg_n,
        };
        let poly = ensure_ccw(flipped);
        let ext = extrude_profile_brep(brep, frame, &poly, depth + eps, draft_rad, f1)
            .map_err(|e| format!("Pocket prism failed: {e:?}"))?;
        boolean_op(brep, solid, ext.solid, BooleanOp::Difference, f2)
            .ok_or_else(|| "Pocket cut failed".into())
    }
}

fn detect_axis_aligned_box(brep: &BRep, solid_id: SolidId) -> Option<(DVec3, DVec3)> {
    let solid = brep.solids.get(solid_id)?;
    if solid.faces.len() != 6 {
        return None;
    }
    let mut mn = DVec3::splat(f64::INFINITY);
    let mut mx = DVec3::splat(f64::NEG_INFINITY);
    for &fid in &solid.faces {
        let f = brep.faces.get(fid)?;
        if f.vertices.len() != 4 {
            return None;
        }
        let n = f.normal.normalize();
        let axis_aligned = (n.x.abs() > 0.9999 && n.y.abs() < 1e-4 && n.z.abs() < 1e-4)
            || (n.y.abs() > 0.9999 && n.x.abs() < 1e-4 && n.z.abs() < 1e-4)
            || (n.z.abs() > 0.9999 && n.x.abs() < 1e-4 && n.y.abs() < 1e-4);
        if !axis_aligned {
            return None;
        }
        for &vid in &f.vertices {
            let p = brep.vertices.get(vid)?.point;
            mn = DVec3::new(mn.x.min(p.x), mn.y.min(p.y), mn.z.min(p.z));
            mx = DVec3::new(mx.x.max(p.x), mx.y.max(p.y), mx.z.max(p.z));
        }
    }
    if mx.x > mn.x + 1e-6 && mx.y > mn.y + 1e-6 && mx.z > mn.z + 1e-6 {
        Some((mn, mx))
    } else {
        None
    }
}

fn copy_solid_into_brep(src: &BRep, src_solid: SolidId, dst: &mut BRep, feat: FeatureId) -> SolidId {
    let mut new_faces = Vec::new();
    if let Some(solid) = src.solids.get(src_solid) {
        for &fid in &solid.faces {
            let Some(face) = src.faces.get(fid) else {
                continue;
            };
            let verts: Vec<_> = face
                .vertices
                .iter()
                .filter_map(|&vid| src.vertices.get(vid).map(|v| dst.add_vertex(v.point)))
                .collect();
            let centroid = src.face_centroid(fid);
            let tag = dst.provenance.record(
                feat,
                kernel_brep::ProvenanceOp::Created,
                Vec::new(),
                None,
                "copied_tool_face",
                centroid,
                face.normal,
            );
            let nfid = dst.faces.insert(kernel_brep::Face {
                vertices: verts,
                normal: face.normal,
                surface: face.surface.clone(),
                tag,
            });
            dst.provenance.bind_face(tag, nfid);
            new_faces.push(nfid);
        }
    }
    dst.solids.insert(kernel_brep::Solid { faces: new_faces })
}

fn copy_trimmed_solid_into(
    src: &TrimmedBRep,
    src_solid: &TrimmedSolid,
    dst: &mut TrimmedBRep,
    feat: FeatureId,
) -> TrimmedSolid {
    let mut new_faces = Vec::new();
    for &fid in &src_solid.faces {
        let Some(face) = src.faces.get(fid) else {
            continue;
        };
        let outer = extract_loop_uv(src, face.outer_loop);
        let holes: Vec<Vec<DVec2>> = face
            .inner_loops
            .iter()
            .map(|&lid| extract_loop_uv(src, lid))
            .filter(|h| h.len() >= 3)
            .collect();
        let nfid = dst.add_trimmed_face_with_loops(
            face.surface.clone(),
            outer,
            holes,
            face.orientation,
            feat,
            kernel_brep::ProvenanceOp::Created,
            Vec::new(),
            "tool_trimmed_face",
        );
        new_faces.push(nfid);
    }
    TrimmedSolid {
        faces: new_faces,
        oracle: src_solid.oracle.clone(),
    }
}

fn extract_loop_uv(tbrep: &TrimmedBRep, lid: kernel_brep::LoopId) -> Vec<DVec2> {
    let mut out = Vec::new();
    let Some(lp) = tbrep.loops.get(lid) else {
        return out;
    };
    for &cid in &lp.coedges {
        let Some(ce) = tbrep.coedges.get(cid) else {
            continue;
        };
        if ce.pcurve_uv.len() >= 2 {
            for &uv in &ce.pcurve_uv[..ce.pcurve_uv.len() - 1] {
                out.push(uv);
            }
        }
    }
    out
}

fn translate_brep(brep: &mut BRep, delta: DVec3) {
    let vids: Vec<_> = brep.vertices.iter().map(|(id, _)| id).collect();
    for vid in vids {
        if let Some(v) = brep.vertices.get_mut(vid) {
            v.point += delta;
        }
    }
    let fids: Vec<_> = brep.faces.iter().map(|(id, _)| id).collect();
    for fid in fids {
        if let Some(f) = brep.faces.get_mut(fid) {
            translate_surface_geom(&mut f.surface, delta);
        }
    }
}

fn translate_surface_geom(s: &mut SurfaceGeom, delta: DVec3) {
    match s {
        SurfaceGeom::Plane(p) => p.origin += delta,
        SurfaceGeom::Cylinder(c) => c.frame.origin += delta,
        SurfaceGeom::Sphere(sp) => sp.frame.origin += delta,
        SurfaceGeom::Bezier(b) => {
            for i in 0..=b.deg_u() {
                for j in 0..=b.deg_v() {
                    *b.cp_mut(i, j) += delta;
                }
            }
        }
        SurfaceGeom::Nurbs(n) => {
            *n = translate_nurbs(n, delta);
        }
    }
}

fn translate_nurbs(n: &NurbsSurface, delta: DVec3) -> NurbsSurface {
    let mut pts = Vec::with_capacity(n.nu() * n.nv());
    let mut wts = Vec::with_capacity(n.nu() * n.nv());
    for h in n.control_points_hom() {
        let w = h.w;
        pts.push(DVec3::new(h.x / w, h.y / w, h.z / w) + delta);
        wts.push(w);
    }
    NurbsSurface::new(
        n.deg_u(),
        n.deg_v(),
        n.knots_u().to_vec(),
        n.knots_v().to_vec(),
        n.nu(),
        n.nv(),
        &pts,
        &wts,
    )
    .expect("translated NURBS valid")
}

fn translate_oracle(o: &mut SolidOracle, delta: DVec3) {
    match o {
        SolidOracle::Box { min, max } => {
            *min += delta;
            *max += delta;
        }
        SolidOracle::Cylinder { frame, .. } => {
            frame.origin += delta;
        }
        SolidOracle::Sphere { center, .. } => {
            *center += delta;
        }
        SolidOracle::Union(a, b)
        | SolidOracle::Difference(a, b)
        | SolidOracle::Intersection(a, b) => {
            translate_oracle(a, delta);
            translate_oracle(b, delta);
        }
    }
}

/// Exact Rodrigues rotation of vector `v` around unit `axis` by `angle_rad`.
fn rot_vec(v: DVec3, axis: DVec3, angle_rad: f64) -> DVec3 {
    let (s, c) = angle_rad.sin_cos();
    v * c + axis.cross(v) * s + axis * (axis.dot(v) * (1.0 - c))
}

fn rot_pt(p: DVec3, pivot: DVec3, axis: DVec3, angle_rad: f64) -> DVec3 {
    pivot + rot_vec(p - pivot, axis, angle_rad)
}

fn rot_axis3(frame: &mut Axis3, pivot: DVec3, axis: DVec3, angle_rad: f64) {
    frame.origin = rot_pt(frame.origin, pivot, axis, angle_rad);
    frame.x_axis = rot_vec(frame.x_axis, axis, angle_rad).normalize();
    frame.y_axis = rot_vec(frame.y_axis, axis, angle_rad).normalize();
    frame.z_axis = rot_vec(frame.z_axis, axis, angle_rad).normalize();
}

fn rotate_surface_geom(s: &mut SurfaceGeom, pivot: DVec3, axis: DVec3, angle_rad: f64) {
    match s {
        SurfaceGeom::Plane(p) => {
            p.origin = rot_pt(p.origin, pivot, axis, angle_rad);
            p.x_axis = rot_vec(p.x_axis, axis, angle_rad).normalize();
            p.y_axis = rot_vec(p.y_axis, axis, angle_rad).normalize();
        }
        SurfaceGeom::Cylinder(c) => rot_axis3(&mut c.frame, pivot, axis, angle_rad),
        SurfaceGeom::Sphere(sp) => rot_axis3(&mut sp.frame, pivot, axis, angle_rad),
        SurfaceGeom::Bezier(b) => {
            for i in 0..=b.deg_u() {
                for j in 0..=b.deg_v() {
                    let pt = b.cp(i, j);
                    *b.cp_mut(i, j) = rot_pt(pt, pivot, axis, angle_rad);
                }
            }
        }
        SurfaceGeom::Nurbs(n) => {
            let mut pts = Vec::with_capacity(n.nu() * n.nv());
            let mut wts = Vec::with_capacity(n.nu() * n.nv());
            for h in n.control_points_hom() {
                let w = h.w;
                pts.push(rot_pt(DVec3::new(h.x / w, h.y / w, h.z / w), pivot, axis, angle_rad));
                wts.push(w);
            }
            *n = NurbsSurface::new(
                n.deg_u(),
                n.deg_v(),
                n.knots_u().to_vec(),
                n.knots_v().to_vec(),
                n.nu(),
                n.nv(),
                &pts,
                &wts,
            )
            .expect("rotated NURBS valid");
        }
    }
}

fn rotate_oracle(o: &mut SolidOracle, pivot: DVec3, axis: DVec3, angle_rad: f64) {
    match o {
        SolidOracle::Cylinder { frame, .. } => rot_axis3(frame, pivot, axis, angle_rad),
        SolidOracle::Sphere { center, .. } => *center = rot_pt(*center, pivot, axis, angle_rad),
        SolidOracle::Box { min, max } => {
            // Recompute rotated axis-aligned bounding extents for 90°-multiples
            let corners = [
                DVec3::new(min.x, min.y, min.z),
                DVec3::new(max.x, min.y, min.z),
                DVec3::new(max.x, max.y, min.z),
                DVec3::new(min.x, max.y, min.z),
                DVec3::new(min.x, min.y, max.z),
                DVec3::new(max.x, min.y, max.z),
                DVec3::new(max.x, max.y, max.z),
                DVec3::new(min.x, max.y, max.z),
            ];
            let rotated: Vec<DVec3> = corners
                .iter()
                .map(|&c| rot_pt(c, pivot, axis, angle_rad))
                .collect();
            let (mn, mx) = compute_aabb(&rotated);
            *min = mn;
            *max = mx;
        }
        SolidOracle::Union(a, b)
        | SolidOracle::Difference(a, b)
        | SolidOracle::Intersection(a, b) => {
            rotate_oracle(a, pivot, axis, angle_rad);
            rotate_oracle(b, pivot, axis, angle_rad);
        }
    }
}

fn rotate_body_kind(kind: &mut BodyKind, pivot: DVec3, axis: DVec3, angle_rad: f64) {
    match kind {
        BodyKind::SolidBRep { brep, .. } => {
            let vids: Vec<_> = brep.vertices.iter().map(|(id, _)| id).collect();
            for vid in vids {
                if let Some(v) = brep.vertices.get_mut(vid) {
                    v.point = rot_pt(v.point, pivot, axis, angle_rad);
                }
            }
            let fids: Vec<_> = brep.faces.iter().map(|(id, _)| id).collect();
            for fid in fids {
                if let Some(f) = brep.faces.get_mut(fid) {
                    f.normal = rot_vec(f.normal, axis, angle_rad).normalize();
                    rotate_surface_geom(&mut f.surface, pivot, axis, angle_rad);
                }
            }
        }
        BodyKind::CurvedTrimmed { tbrep, solid } => {
            let fids: Vec<_> = tbrep.faces.iter().map(|(id, _)| id).collect();
            for fid in fids {
                if let Some(f) = tbrep.faces.get_mut(fid) {
                    rotate_surface_geom(&mut f.surface, pivot, axis, angle_rad);
                }
            }
            let eids: Vec<_> = tbrep.edges.iter().map(|(id, _)| id).collect();
            for eid in eids {
                if let Some(e) = tbrep.edges.get_mut(eid) {
                    for p in &mut e.curve_3d {
                        *p = rot_pt(*p, pivot, axis, angle_rad);
                    }
                }
            }
            rotate_oracle(&mut solid.oracle, pivot, axis, angle_rad);
        }
        BodyKind::NurbsGroup {
            surfaces,
            extra_mesh,
        } => {
            for s in surfaces {
                let mut sg = SurfaceGeom::Nurbs(s.clone());
                rotate_surface_geom(&mut sg, pivot, axis, angle_rad);
                if let SurfaceGeom::Nurbs(ns) = sg {
                    *s = ns;
                }
            }
            if let Some((pos, nrm, _)) = extra_mesh {
                for p in pos {
                    *p = rot_pt(*p, pivot, axis, angle_rad);
                }
                for n in nrm {
                    *n = rot_vec(*n, axis, angle_rad).normalize();
                }
            }
        }
        BodyKind::BezierGroup { patches, .. } => {
            for b in patches {
                for i in 0..=b.deg_u() {
                    for j in 0..=b.deg_v() {
                        let p = b.cp(i, j);
                        *b.cp_mut(i, j) = rot_pt(p, pivot, axis, angle_rad);
                    }
                }
            }
        }
        BodyKind::SubdCage { net, .. } => {
            for v in &mut net.vertices {
                *v = rot_pt(*v, pivot, axis, angle_rad);
            }
        }
        BodyKind::SdfField(_) => {}
    }
}

/// Live 2D Geometric Constraint Solver (GCS) preview endpoint for the interactive Sketcher.
/// Solves a parametric 2D constraint system with `kernel_sketch::Sketch2D::solve` and returns
/// the solved polygon + solver diagnostics as JSON.
pub fn solve_gcs_preview(json: &str) -> Result<String, String> {
    let t0 = Instant::now();
    let template = json_str(json, "template", "bracket");
    let mut sk = Sketch2D::new();

    match template.as_str() {
        "t_slot" => {
            let w = json_f64(json, "w", 4.6).clamp(1.5, 9.0);
            let h = json_f64(json, "h", 3.2).clamp(1.2, 8.0);
            let stem_w = json_f64(json, "stem_w", 1.8).clamp(0.4, w * 0.8);
            let flange_h = json_f64(json, "flange_h", 1.1).clamp(0.3, h * 0.7);
            let hw = w * 0.5;
            let hh = h * 0.5;
            let hs = stem_w * 0.5;

            // Symmetric T-profile centered on X=0
            let ax0 = sk.add_fixed_point(0.0, -hh);
            let ax1 = sk.add_fixed_point(0.0, hh);
            let sym_axis = sk.add_construction_line(ax0, ax1);

            let p0 = sk.add_point(-hs * 0.9, -hh * 1.05);
            let p1 = sk.add_point(hs * 1.1, -hh * 0.95);
            let p2 = sk.add_point(hs * 0.95, hh - flange_h + 0.1);
            let p3 = sk.add_point(hw * 1.05, hh - flange_h - 0.1);
            let p4 = sk.add_point(hw * 0.95, hh * 1.04);
            let p5 = sk.add_point(-hw * 1.05, hh * 0.96);
            let p6 = sk.add_point(-hw * 0.92, hh - flange_h + 0.08);
            let p7 = sk.add_point(-hs * 1.05, hh - flange_h - 0.08);

            let l0 = sk.add_line(p0, p1);
            let l1 = sk.add_line(p1, p2);
            let l2 = sk.add_line(p2, p3);
            let l3 = sk.add_line(p3, p4);
            let l4 = sk.add_line(p4, p5);
            let l5 = sk.add_line(p5, p6);
            let l6 = sk.add_line(p6, p7);
            let l7 = sk.add_line(p7, p0);

            sk.constrain(Constraint2D::FixPoint { pt: p0, target: DVec2::new(-hs, -hh) });
            sk.constrain(Constraint2D::Horizontal { line: l0 });
            sk.constrain(Constraint2D::Vertical { line: l1 });
            sk.constrain(Constraint2D::Horizontal { line: l2 });
            sk.constrain(Constraint2D::Vertical { line: l3 });
            sk.constrain(Constraint2D::Horizontal { line: l4 });
            sk.constrain(Constraint2D::Vertical { line: l5 });
            sk.constrain(Constraint2D::Horizontal { line: l6 });
            sk.constrain(Constraint2D::Vertical { line: l7 });
            sk.constrain(Constraint2D::Symmetric { a: p0, b: p1, axis: sym_axis });
            sk.constrain(Constraint2D::Symmetric { a: p4, b: p5, axis: sym_axis });
            sk.constrain(Constraint2D::Symmetric { a: p2, b: p7, axis: sym_axis });
            sk.constrain(Constraint2D::Distance { a: p0, b: p1, dist: stem_w });
            sk.constrain(Constraint2D::Distance { a: p4, b: p5, dist: w });
            sk.constrain(Constraint2D::Distance { a: p3, b: p4, dist: flange_h });
            sk.constrain(Constraint2D::VerticalDistance { a: p0, b: p5, dy: h });
        }
        "l_angle" => {
            let w = json_f64(json, "w", 4.6).clamp(1.5, 9.0);
            let h = json_f64(json, "h", 3.6).clamp(1.5, 8.0);
            let leg = json_f64(json, "leg", 1.4).clamp(0.4, w.min(h) * 0.72);
            let hw = w * 0.5;
            let hh = h * 0.5;

            let p0 = sk.add_fixed_point(-hw, -hh);
            let p1 = sk.add_point(hw * 0.9, -hh + 0.2);
            let p2 = sk.add_point(hw * 1.05, -hh + leg * 0.9);
            let p3 = sk.add_point(-hw + leg * 1.1, -hh + leg * 1.08);
            let p4 = sk.add_point(-hw + leg * 0.92, hh * 0.96);
            let p5 = sk.add_point(-hw - 0.15, hh * 1.05);

            let l0 = sk.add_line(p0, p1);
            let l1 = sk.add_line(p1, p2);
            let l2 = sk.add_line(p2, p3);
            let l3 = sk.add_line(p3, p4);
            let l4 = sk.add_line(p4, p5);
            let l5 = sk.add_line(p5, p0);

            sk.constrain(Constraint2D::Horizontal { line: l0 });
            sk.constrain(Constraint2D::Vertical { line: l1 });
            sk.constrain(Constraint2D::Horizontal { line: l2 });
            sk.constrain(Constraint2D::Vertical { line: l3 });
            sk.constrain(Constraint2D::Horizontal { line: l4 });
            sk.constrain(Constraint2D::Vertical { line: l5 });
            sk.constrain(Constraint2D::Distance { a: p0, b: p1, dist: w });
            sk.constrain(Constraint2D::Distance { a: p0, b: p5, dist: h });
            sk.constrain(Constraint2D::Distance { a: p1, b: p2, dist: leg });
            sk.constrain(Constraint2D::EqualLength { l1, l2: l4 });
        }
        _ => {
            // Parametric 5-sided chamfered bracket centered around (0, 0)
            let w = json_f64(json, "w", 5.0).clamp(1.5, 9.0);
            let h = json_f64(json, "h", 3.6).clamp(1.5, 8.0);
            let c = json_f64(json, "chamfer", 1.1).clamp(0.2, w.min(h) * 0.45);
            let ang_deg = json_f64(json, "angle_deg", 45.0).clamp(20.0, 70.0);
            let hw = w * 0.5;
            let hh = h * 0.5;

            let p0 = sk.add_fixed_point(-hw, -hh);
            let p1 = sk.add_point(hw * 0.92, -hh + 0.15);
            let p2 = sk.add_point(hw * 1.04, hh - c * 0.9);
            let p3 = sk.add_point(hw - c * 0.95, hh * 1.05);
            let p4 = sk.add_point(-hw - 0.15, hh * 0.94);

            let l_bot = sk.add_line(p0, p1);
            let l_right = sk.add_line(p1, p2);
            let l_chamf = sk.add_line(p2, p3);
            let l_top = sk.add_line(p3, p4);
            let l_left = sk.add_line(p4, p0);

            sk.constrain(Constraint2D::Horizontal { line: l_bot });
            sk.constrain(Constraint2D::Vertical { line: l_right });
            sk.constrain(Constraint2D::Horizontal { line: l_top });
            sk.constrain(Constraint2D::Vertical { line: l_left });
            sk.constrain(Constraint2D::Distance { a: p0, b: p1, dist: w });
            sk.constrain(Constraint2D::Distance { a: p0, b: p4, dist: h });
            sk.constrain(Constraint2D::Distance { a: p2, b: p3, dist: c * std::f64::consts::SQRT_2 });
            sk.constrain(Constraint2D::Angle {
                l1: l_right,
                l2: l_chamf,
                radians: ang_deg.to_radians(),
            });
        }
    }

    let rep = sk.solve(SolverConfig::default());
    if !rep.converged {
        return Err(format!("GCS did not converge (res={:.2e})", rep.max_residual));
    }
    let (outer, _) = sk
        .extract_closed_profile(16)
        .map_err(|e| format!("Profile extraction failed: {e:?}"))?;
    let ms = t0.elapsed().as_secs_f64() * 1000.0;

    let mut pts_json = String::from("[");
    for (i, p) in outer.iter().enumerate() {
        if i > 0 {
            pts_json.push(',');
        }
        let _ = write!(pts_json, "[{:.4},{:.4}]", p.x, p.y);
    }
    pts_json.push(']');

    Ok(format!(
        r#"{{"ok":true,"points":{},"residual":{:.3e},"iterations":{},"dofs":{},"equations":{},"ms":{:.2}}}"#,
        pts_json, rep.max_residual, rep.iterations, rep.free_dofs, rep.constraint_equations, ms
    ))
}

fn translate_body_kind(kind: &mut BodyKind, delta: DVec3) {
    match kind {
        BodyKind::SolidBRep { brep, .. } => translate_brep(brep, delta),
        BodyKind::CurvedTrimmed { tbrep, solid } => {
            let fids: Vec<_> = tbrep.faces.iter().map(|(id, _)| id).collect();
            for fid in fids {
                if let Some(f) = tbrep.faces.get_mut(fid) {
                    translate_surface_geom(&mut f.surface, delta);
                }
            }
            let eids: Vec<_> = tbrep.edges.iter().map(|(id, _)| id).collect();
            for eid in eids {
                if let Some(e) = tbrep.edges.get_mut(eid) {
                    for p in &mut e.curve_3d {
                        *p += delta;
                    }
                }
            }
            translate_oracle(&mut solid.oracle, delta);
        }
        BodyKind::NurbsGroup {
            surfaces,
            extra_mesh,
        } => {
            for s in surfaces {
                *s = translate_nurbs(s, delta);
            }
            if let Some((pos, _, _)) = extra_mesh {
                for p in pos {
                    *p += delta;
                }
            }
        }
        BodyKind::BezierGroup { patches, .. } => {
            for b in patches {
                for i in 0..=b.deg_u() {
                    for j in 0..=b.deg_v() {
                        *b.cp_mut(i, j) += delta;
                    }
                }
            }
        }
        BodyKind::SubdCage { net, .. } => {
            for v in &mut net.vertices {
                *v += delta;
            }
        }
        BodyKind::SdfField(spec) => {
            spec.center += delta;
        }
    }
}

fn scale_pt(p: DVec3, pivot: DVec3, f: DVec3) -> DVec3 {
    DVec3::new(
        pivot.x + (p.x - pivot.x) * f.x,
        pivot.y + (p.y - pivot.y) * f.y,
        pivot.z + (p.z - pivot.z) * f.z,
    )
}

fn scale_body_kind(kind: &mut BodyKind, pivot: DVec3, f: DVec3) {
    let uni = (f.x + f.y + f.z) / 3.0;
    match kind {
        BodyKind::SolidBRep { brep, .. } => {
            let vids: Vec<_> = brep.vertices.iter().map(|(id, _)| id).collect();
            for vid in vids {
                if let Some(v) = brep.vertices.get_mut(vid) {
                    v.point = scale_pt(v.point, pivot, f);
                }
            }
            let fids: Vec<_> = brep.faces.iter().map(|(id, _)| id).collect();
            for fid in fids {
                let pts: Vec<DVec3> = brep
                    .faces
                    .get(fid)
                    .map(|face| {
                        face.vertices
                            .iter()
                            .filter_map(|&vid| brep.vertices.get(vid).map(|v| v.point))
                            .collect()
                    })
                    .unwrap_or_default();
                if pts.len() >= 3 {
                    let mut n = DVec3::ZERO;
                    for k in 0..pts.len() {
                        let a = pts[k];
                        let b = pts[(k + 1) % pts.len()];
                        n += DVec3::new(
                            (a.y - b.y) * (a.z + b.z),
                            (a.z - b.z) * (a.x + b.x),
                            (a.x - b.x) * (a.y + b.y),
                        );
                    }
                    let normal = if n.length_squared() > 1e-20 {
                        n.normalize()
                    } else {
                        DVec3::Z
                    };
                    let centroid = pts.iter().copied().fold(DVec3::ZERO, |a, b| a + b) / (pts.len() as f64);
                    if let Some(face) = brep.faces.get_mut(fid) {
                        face.normal = normal;
                        if let Ok(pl) = Plane::from_origin_normal(centroid, normal) {
                            face.surface = SurfaceGeom::Plane(pl);
                        }
                    }
                }
            }
        }
        BodyKind::CurvedTrimmed { tbrep, solid } => {
            // Rebuild simple primitive curved bodies uniformly around pivot
            match &solid.oracle {
                SolidOracle::Cylinder {
                    frame,
                    radius,
                    height,
                } => {
                    let new_r = radius * (0.5 * (f.x + f.y));
                    let new_h = height * f.z;
                    let mut new_frame = *frame;
                    new_frame.origin = pivot - new_frame.z_axis * (0.5 * new_h);
                    let mut nt = TrimmedBRep::new();
                    let ns = create_trimmed_cylinder_with_frame(
                        &mut nt,
                        new_frame,
                        new_r,
                        new_h,
                        FeatureId(1),
                    );
                    *tbrep = nt;
                    *solid = ns;
                }
                SolidOracle::Sphere { center, radius } => {
                    let mut nt = TrimmedBRep::new();
                    let ns = create_trimmed_sphere(&mut nt, *center, radius * uni, FeatureId(1));
                    *tbrep = nt;
                    *solid = ns;
                }
                _ => {}
            }
        }
        BodyKind::NurbsGroup { surfaces, .. } => {
            for s in surfaces {
                let mut pts = Vec::with_capacity(s.nu() * s.nv());
                let mut wts = Vec::with_capacity(s.nu() * s.nv());
                for h in s.control_points_hom() {
                    let w = h.w;
                    pts.push(scale_pt(DVec3::new(h.x / w, h.y / w, h.z / w), pivot, f));
                    wts.push(w);
                }
                *s = NurbsSurface::new(
                    s.deg_u(),
                    s.deg_v(),
                    s.knots_u().to_vec(),
                    s.knots_v().to_vec(),
                    s.nu(),
                    s.nv(),
                    &pts,
                    &wts,
                )
                .expect("scaled NURBS valid");
            }
        }
        BodyKind::BezierGroup { patches, .. } => {
            for b in patches {
                for i in 0..=b.deg_u() {
                    for j in 0..=b.deg_v() {
                        let p = b.cp(i, j);
                        *b.cp_mut(i, j) = scale_pt(p, pivot, f);
                    }
                }
            }
        }
        BodyKind::SubdCage { net, .. } => {
            for v in &mut net.vertices {
                *v = scale_pt(*v, pivot, f);
            }
        }
        BodyKind::SdfField(spec) => {
            spec.size = (spec.size * uni).clamp(0.5, 4.0);
        }
    }
}

fn build_fender_patch(x_offset: f64, deg_u: usize, deg_v: usize, crown: f64) -> BezierSurface {
    let mut grid = Vec::with_capacity((deg_u + 1) * (deg_v + 1));
    for i in 0..=deg_u {
        let u = i as f64 / deg_u as f64;
        for j in 0..=deg_v {
            let v = j as f64 / deg_v as f64;
            let x = x_offset + 6.0 * u;
            let y = 4.5 * v - 2.25;
            let z = 1.0
                + 0.75 * (u * PI * 0.65).sin()
                + 0.40 * (v * PI).sin()
                + crown * (u * (1.0 - u) * v * (1.0 - v));
            grid.push(DVec3::new(x, y, z));
        }
    }
    BezierSurface::new(deg_u, deg_v, grid).expect("valid BezierSurface")
}

fn align_pair_by_name(
    primary: &BezierSurface,
    secondary_raw: &BezierSurface,
    cont: &str,
    fair: bool,
) -> BezierSurface {
    let opts = SurfaceAlignOptions {
        fair_interior: fair,
        ..SurfaceAlignOptions::default()
    };
    let level = match cont {
        "RAW" => return secondary_raw.clone(),
        "G0" => Continuity::G0,
        "G1" => Continuity::G1,
        "G2" => Continuity::G2,
        _ => Continuity::G3,
    };
    align_bezier_surface(primary, EdgeSide::U1, secondary_raw, EdgeSide::U0, level, opts)
        .unwrap_or_else(|_| secondary_raw.clone())
}

fn ensure_ccw(mut pts: Vec<DVec2>) -> Vec<DVec2> {
    let mut area2 = 0.0;
    for i in 0..pts.len() {
        let a = pts[i];
        let b = pts[(i + 1) % pts.len()];
        area2 += a.x * b.y - b.x * a.y;
    }
    if area2 < 0.0 {
        pts.reverse();
    }
    pts
}

fn ear_clip_2d(pts: &[(f64, f64)]) -> Vec<[usize; 3]> {
    let mut rem: Vec<usize> = (0..pts.len()).collect();
    let mut tris = Vec::with_capacity(pts.len().saturating_sub(2));
    let cross2 = |a: (f64, f64), b: (f64, f64), c: (f64, f64)| -> f64 {
        (b.0 - a.0) * (c.1 - a.1) - (b.1 - a.1) * (c.0 - a.0)
    };
    let pt_in_tri = |p: (f64, f64), a: (f64, f64), b: (f64, f64), c: (f64, f64)| -> bool {
        cross2(a, b, p) >= -1e-10 && cross2(b, c, p) >= -1e-10 && cross2(c, a, p) >= -1e-10
    };
    let mut guard = rem.len() * rem.len() + 10;
    while rem.len() > 3 && guard > 0 {
        guard -= 1;
        let m = rem.len();
        let mut clipped = false;
        for i in 0..m {
            let prev = rem[(i + m - 1) % m];
            let curr = rem[i];
            let next = rem[(i + 1) % m];
            let (a, b, c) = (pts[prev], pts[curr], pts[next]);
            if cross2(a, b, c) <= 1e-10 {
                continue;
            }
            if !rem
                .iter()
                .any(|&k| k != prev && k != curr && k != next && pt_in_tri(pts[k], a, b, c))
            {
                tris.push([prev, curr, next]);
                rem.remove(i);
                clipped = true;
                break;
            }
        }
        if !clipped {
            break;
        }
    }
    if rem.len() == 3 {
        tris.push([rem[0], rem[1], rem[2]]);
    } else if rem.len() > 3 {
        for k in 1..(rem.len() - 1) {
            tris.push([rem[0], rem[k], rem[k + 1]]);
        }
    }
    tris
}

fn sanitize_stem(name: &str) -> String {
    let mut out = String::new();
    for c in name.chars() {
        if c.is_ascii_alphanumeric() || c == '_' || c == '-' {
            out.push(c.to_ascii_lowercase());
        } else if c == ' ' || c == '.' {
            out.push('_');
        }
    }
    if out.is_empty() {
        "aether_body".into()
    } else {
        out
    }
}

fn base64_encode(bytes: &[u8]) -> String {
    const TABLE: &[u8; 64] = b"ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
    let mut out = String::with_capacity(bytes.len().div_ceil(3) * 4);
    for chunk in bytes.chunks(3) {
        let b0 = chunk[0] as u32;
        let b1 = if chunk.len() > 1 { chunk[1] as u32 } else { 0 };
        let b2 = if chunk.len() > 2 { chunk[2] as u32 } else { 0 };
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

fn pack_i32_slice(vals: &[i32]) -> String {
    let mut bytes = Vec::with_capacity(vals.len() * 4);
    for &v in vals {
        bytes.extend_from_slice(&v.to_le_bytes());
    }
    base64_encode(&bytes)
}

// ============================= Lightweight Zero-Dep JSON Parsers =============================

fn json_find_val<'a>(json: &'a str, key: &str) -> Option<&'a str> {
    let needle = format!("\"{key}\"");
    let pos = json.find(&needle)?;
    let rest = &json[pos + needle.len()..];
    let colon = rest.find(':')?;
    Some(rest[colon + 1..].trim_start())
}

fn json_str(json: &str, key: &str, default: &str) -> String {
    let Some(val) = json_find_val(json, key) else {
        return default.to_string();
    };
    let Some(inner) = val.strip_prefix('"') else {
        return default.to_string();
    };
    let Some(end) = inner.find('"') else {
        return default.to_string();
    };
    inner[..end].to_string()
}

fn json_f64(json: &str, key: &str, default: f64) -> f64 {
    let Some(val) = json_find_val(json, key) else {
        return default;
    };
    let end = val
        .find(|c: char| {
            !c.is_ascii_digit() && c != '.' && c != '-' && c != '+' && c != 'e' && c != 'E'
        })
        .unwrap_or(val.len());
    val[..end].parse::<f64>().unwrap_or(default)
}

fn json_u64(json: &str, key: &str, default: u64) -> u64 {
    json_f64(json, key, default as f64).round().max(0.0) as u64
}

fn json_usize(json: &str, key: &str, default: usize) -> usize {
    json_f64(json, key, default as f64).round().max(0.0) as usize
}

fn json_bool(json: &str, key: &str, default: bool) -> bool {
    let Some(val) = json_find_val(json, key) else {
        return default;
    };
    if val.starts_with("true") {
        true
    } else if val.starts_with("false") {
        false
    } else {
        default
    }
}

/// Parses `"points":[x0,y0,x1,y1,...]` flat numeric array into `Vec<DVec2>`.
fn json_vec2_array(json: &str, key: &str) -> Vec<DVec2> {
    let Some(val) = json_find_val(json, key) else {
        return Vec::new();
    };
    let Some(rest) = val.strip_prefix('[') else {
        return Vec::new();
    };
    let Some(end) = rest.find(']') else {
        return Vec::new();
    };
    let nums: Vec<f64> = rest[..end]
        .split(',')
        .filter_map(|s| s.trim().parse::<f64>().ok())
        .collect();
    nums.as_chunks::<2>()
        .0
        .iter()
        .map(|c| DVec2::new(c[0], c[1]))
        .collect()
}

/// Parses `"edges":[0,1,2]` numeric array into `Vec<usize>`.
fn json_usize_array(json: &str, key: &str) -> Vec<usize> {
    let Some(val) = json_find_val(json, key) else {
        return Vec::new();
    };
    let Some(rest) = val.strip_prefix('[') else {
        return Vec::new();
    };
    let Some(end) = rest.find(']') else {
        return Vec::new();
    };
    rest[..end]
        .split(',')
        .filter_map(|s| s.trim().parse::<usize>().ok())
        .collect()
}

/// Parses `"ids":[1,2]` numeric array into `Vec<u64>`.
fn json_u64_array(json: &str, key: &str) -> Vec<u64> {
    let Some(val) = json_find_val(json, key) else {
        return Vec::new();
    };
    let Some(rest) = val.strip_prefix('[') else {
        return Vec::new();
    };
    let Some(end) = rest.find(']') else {
        return Vec::new();
    };
    rest[..end]
        .split(',')
        .filter_map(|s| s.trim().parse::<u64>().ok())
        .collect()
}

/// Resolves target body IDs from either `"ids":[...]` or fallback `"id":N`.
fn target_ids_from_json(json: &str) -> Vec<u64> {
    let ids = json_u64_array(json, "ids");
    if !ids.is_empty() {
        return ids;
    }
    let single = json_u64(json, "id", 0);
    if single > 0 { vec![single] } else { Vec::new() }
}

/// Extracts optional visual failure-highlight JSON fields (`failed_body`, `failed_edges`, `failed_face`)
/// from a failed command payload so the viewport can flash offending geometry in red.
pub fn failed_targets_json(cmd_json: &str) -> String {
    let mut out = String::new();
    let id = json_u64(cmd_json, "id", 0);
    if id > 0 {
        let _ = write!(out, r#","failed_body":{id}"#);
    }
    let edges = json_usize_array(cmd_json, "edges");
    if !edges.is_empty() {
        out.push_str(r#","failed_edges":["#);
        for (i, e) in edges.iter().enumerate() {
            if i > 0 {
                out.push(',');
            }
            let _ = write!(out, "{e}");
        }
        out.push(']');
    }
    if json_find_val(cmd_json, "face_index").is_some() {
        let fi = json_usize(cmd_json, "face_index", 0);
        let _ = write!(out, r#","failed_face":{fi}"#);
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn studio_doc_direct_modeling_workflow_booleans_edges_sketch_on_face_and_step_roundtrip() {
        let mut doc = StudioDoc::new();
        assert_eq!(doc.bodies.len(), 3, "starter scene loads 3 bodies");

        // 1. Curved SSI Boolean Cut: Machined Block (#2) \ Drill Cylinder (#3) -> Exact Curved Bore!
        let msg = doc
            .execute_command(r#"{"op":"boolean","target_id":2,"tool_id":3,"bool_op":"difference","keep_tool":false}"#)
            .expect("Box \\ Cylinder curved Boolean succeeds");
        assert!(msg.contains("Exact Curved SSI Boolean"), "msg = {msg}");
        assert_eq!(doc.bodies.len(), 2);

        // 2. Create a Box, Push/Pull its +Z face (+1.0), Sketch-on-Face Pocket Cut, Chamfer & Fillet edges!
        doc.execute_command(r#"{"op":"create_box","w":4.0,"d":3.0,"h":2.0,"x":0.0,"y":5.0,"z":0.0}"#)
            .expect("create_box succeeds");
        let box_id = doc.bodies.last().unwrap().id;
        doc.execute_command(&format!(
            r#"{{"op":"push_pull","id":{box_id},"face_index":1,"distance":1.0}}"#
        ))
        .expect("push_pull +1.0 succeeds");

        // Sketch-on-Face Pocket Cut on top (+Z) face!
        doc.execute_command(&format!(
            r#"{{"op":"sketch_on_face","id":{box_id},"face_index":1,"points":[-0.8,-0.6, 0.8,-0.6, 0.8,0.6, -0.8,0.6],"depth":0.7,"draft_deg":0.0,"mode":"cut"}}"#
        ))
        .expect("sketch_on_face pocket cut succeeds");

        // Edge Chamfer + Rolling-Ball Fillet on a fresh box
        doc.execute_command(r#"{"op":"create_box","w":4.0,"d":3.0,"h":2.0,"x":6.0,"y":0.0,"z":0.0}"#)
            .expect("second box succeeds");
        let edge_box = doc.bodies.last().unwrap().id;
        doc.execute_command(&format!(
            r#"{{"op":"chamfer_edges","id":{edge_box},"edges":[0,1],"distance":0.30}}"#
        ))
        .expect("chamfer_edges succeeds");
        doc.execute_command(&format!(
            r#"{{"op":"fillet_edges","id":{edge_box},"edges":[2],"radius":0.25,"segments":8}}"#
        ))
        .expect("fillet_edges succeeds");

        // Shell on a box opening +Z face
        doc.execute_command(r#"{"op":"create_box","w":3.0,"d":3.0,"h":2.0,"x":0.0,"y":-5.0,"z":0.0}"#)
            .expect("third box succeeds");
        let sh_box = doc.bodies.last().unwrap().id;
        doc.execute_command(&format!(
            r#"{{"op":"shell","id":{sh_box},"face_index":1,"thickness":0.3}}"#
        ))
        .expect("shell succeeds");

        // 3. Custom 2D Sketch -> Drafted Extrude
        doc.execute_command(
            r#"{"op":"create_sketch_extrude","preset":"custom","points":[-2,-1, 2,-1, 2,1, 0,2, -2,1],"depth":1.8,"draft_deg":4.0}"#,
        )
        .expect("custom sketch extrude succeeds");
        let sk_id = doc.bodies.last().unwrap().id;

        // 4. STEP AP242 Export + Re-Import Round-Trip into the Live Scene!
        let (stem, step_text) = doc.export_step(Some(sk_id)).expect("export_step succeeds");
        assert!(step_text.starts_with("ISO-10303-21;"));
        let pre_count = doc.bodies.len();
        doc.import_step(&stem, &step_text).expect("import_step succeeds");
        assert_eq!(doc.bodies.len(), pre_count + 1);

        // 5. Undo restores previous body count cleanly
        doc.execute_command(r#"{"op":"undo"}"#).expect("undo succeeds");
        assert_eq!(doc.bodies.len(), pre_count);

        // 6. Export GLB, STL, OBJ + full JSON scene payload
        let (_, glb) = doc.export_glb(None).expect("export_glb succeeds");
        assert_eq!(&glb[0..4], b"glTF");
        let (_, stl) = doc.export_stl(None).expect("export_stl succeeds");
        assert!(stl.len() > 84);
        let (_, obj) = doc.export_obj(None).expect("export_obj succeeds");
        assert!(obj.contains("v "));
        let json = doc.to_scene_json();
        assert!(json.contains("\"ok\":true"));
        assert!(json.contains("\"pick_edges\":"));

        // 7. Rotate Cylinder 90° around Y -> Horizontal side bore through Box!
        doc.execute_command(r#"{"op":"create_box","w":3.0,"d":3.0,"h":3.0,"x":12.0,"y":0.0,"z":0.0}"#)
            .expect("create box for horiz bore");
        let h_box = doc.bodies.last().unwrap().id;
        doc.execute_command(r#"{"op":"create_cylinder","r":0.7,"h":4.4,"x":12.0,"y":0.0,"z":-0.7}"#)
            .expect("create cyl for horiz bore");
        let h_cyl = doc.bodies.last().unwrap().id;
        doc.execute_command(&format!(
            r#"{{"op":"rotate","id":{h_cyl},"axis":"y","deg":90.0}}"#
        ))
        .expect("rotate cyl 90° Y succeeds");
        let h_msg = doc
            .execute_command(&format!(
                r#"{{"op":"boolean","target_id":{h_box},"tool_id":{h_cyl},"bool_op":"difference","keep_tool":false}}"#
            ))
            .expect("horizontal curved Box \\ RotatedCyl Boolean succeeds");
        assert!(h_msg.contains("Exact Curved SSI Boolean"), "msg = {h_msg}");

        // 8. Live 2D GCS solver preview for all 3 constrained templates
        for req in [
            r#"{"template":"bracket","w":5.2,"h":3.6,"chamfer":1.1,"angle_deg":45.0}"#,
            r#"{"template":"t_slot","w":4.8,"h":3.2,"stem_w":1.6,"flange_h":1.0}"#,
            r#"{"template":"l_angle","w":4.6,"h":3.8,"leg":1.3}"#,
        ] {
            let gcs = solve_gcs_preview(req).expect("GCS preview solves cleanly");
            assert!(gcs.contains("\"ok\":true"), "gcs = {gcs}");
            assert!(gcs.contains("\"points\":["), "gcs = {gcs}");
        }

        // 9. Fillet ALL 12 edges of a Box -> exact 102 merged faces (6 + 12*8), zero cross-sections!
        doc.execute_command(r#"{"op":"create_box","w":4.0,"d":3.0,"h":2.0,"x":-10.0,"y":0.0,"z":0.0}"#)
            .expect("create box for 12-edge fillet");
        let f12_id = doc.bodies.last().unwrap().id;
        let f12_msg = doc
            .execute_command(&format!(
                r#"{{"op":"fillet_edges","id":{f12_id},"edges":[0,1,2,3,4,5,6,7,8,9,10,11],"radius":0.30,"segments":8}}"#
            ))
            .expect("all-12-edge box fillet succeeds cleanly");
        assert!(f12_msg.contains("102 faces"), "expected exact 102 faces, got: {f12_msg}");
        let f12_body = doc.bodies.iter().find(|b| b.id == f12_id).unwrap();
        assert_eq!(
            f12_body.cache.edge_lines.len(),
            72,
            "all-12-edge filleted box (8 segs) should have only the 8*9=72 symmetric corner miter creases"
        );

        // 10. Explicit Geometry Representation metadata emitted for Solid, NURBS, Class-A, SubD, and Polygon SDF
        doc.execute_command(r#"{"op":"create_revolve","base_r":1.6,"neck_r":0.8,"h":3.2,"sweep_deg":270}"#)
            .expect("create_revolve succeeds");
        doc.execute_command(r#"{"op":"create_class_a","crown_a":0.4,"crown_b":-0.8,"continuity":"G3","fair":true}"#)
            .expect("create_class_a succeeds");
        doc.execute_command(r#"{"op":"create_subd","topo":"cube","valence":4,"levels":1,"polynomial":true}"#)
            .expect("create_subd succeeds");
        doc.execute_command(r#"{"op":"create_sdf","mode":"sharp","blend_k":0.0,"res":16}"#)
            .expect("create_sdf succeeds");
        let rep_json = doc.to_scene_json();
        for expected in [
            r#""pill":"SOLID · BREP","cat":"solid_planar""#,
            r#""pill":"SOLID · CURVED","cat":"solid_curved""#,
            r#""pill":"NURBS","cat":"nurbs""#,
            r#""pill":"NURBS · CLS-A","cat":"nurbs""#,
            r#""pill":"SUBD · NURBS","cat":"subd""#,
            r#""pill":"POLY MESH","cat":"polygon""#,
        ] {
            assert!(
                rep_json.contains(expected),
                "scene JSON missing expected rep metadata: {expected}"
            );
        }
    }

    #[test]
    fn shelled_gcs_bracket_fillet_across_premade_concave_fillet_and_tangent_propagation() {
        // Reproduces the exact Shelled GCS Bracket (Starter Scene Body #1, with 4° molded draft!) workflow:
        // 1) Fillet the left inner floor concave edge (R = 0.25, 10 segs)
        // 2) Verify StudioDoc emits `"ch":[...]` tangent chains across BOTH ends of the 10-seg premade fillet
        // 3) Fillet BOTH perpendicular tangent chains (front 90° wall AND back 45°-chamfered wall) with R = 0.09!
        let mut doc = StudioDoc::new();
        let bracket = doc.bodies.iter().find(|b| b.id == 1).expect("Starter Body #1 exists");
        // Deterministic pick: left-most inner floor concave edge (x < -4.0, horizontal in Z, running along Y)
        let left_floor_edge = bracket
            .cache
            .edges_meta
            .iter()
            .find(|e| {
                !e.is_convex
                    && (e.start.z - e.end.z).abs() < 1e-4
                    && (e.start.x - e.end.x).abs() < 1e-4
                    && e.start.x < -4.0
                    && e.length > 2.0
            })
            .expect("Shelled GCS Bracket has left inner floor concave edge")
            .edge_index;

        let msg1 = doc
            .execute_command(&format!(
                r#"{{"op":"fillet_edges","id":1,"edges":[{left_floor_edge}],"radius":0.25,"segments":10}}"#
            ))
            .expect("first concave fillet on Shelled GCS Bracket succeeds");
        assert!(msg1.contains("closed=true"), "msg1 = {msg1}");

        // Confirm JSON emits `"ch":[...]` for instant browser Tangent Propagation
        let scene_json = doc.to_scene_json();
        assert!(scene_json.contains(r#""ch":["#), "scene JSON must emit tangent chain arrays");

        // Test BOTH perpendicular tangent chains (y < 0 front wall AND y > 0 chamfered wall)!
        for side_sign in [-1.0_f64, 1.0_f64] {
            let mut trial = doc.clone();
            let b1 = trial.bodies.iter().find(|b| b.id == 1).unwrap();
            let chain = b1
                .cache
                .edges_meta
                .iter()
                .find(|e| {
                    !e.is_convex
                        && e.tangent_chain.len() >= 12
                        && (e.start.y * side_sign > 1.0)
                })
                .expect("premade concave fillet exposes a >=12-edge tangent chain on each end")
                .tangent_chain
                .clone();

            let edges_csv = chain
                .iter()
                .map(usize::to_string)
                .collect::<Vec<_>>()
                .join(",");
            let msg2 = trial
                .execute_command(&format!(
                    r#"{{"op":"fillet_edges","id":1,"edges":[{edges_csv}],"radius":0.09,"segments":10}}"#
                ))
                .unwrap_or_else(|e| panic!("side={side_sign} failed: {e}"));
            assert!(msg2.contains("closed=true"), "side={side_sign} msg2 = {msg2}");
            assert!(msg2.contains("χ=2"), "side={side_sign} msg2 = {msg2}");
        }
    }

    #[test]
    fn phase1_outliner_groups_lock_isolate_cvs_face_edges_and_failed_highlights() {
        let mut doc = StudioDoc::new();
        assert_eq!(doc.bodies.len(), 3);

        // 1. Outliner Group (`Ctrl+G`) & Ungroup (`Alt+G`)
        doc.execute_command(r#"{"op":"group","ids":[1,2],"name":"Housing"}"#)
            .expect("group succeeds");
        assert_eq!(doc.bodies[0].group.as_deref(), Some("Housing"));
        assert_eq!(doc.bodies[1].group.as_deref(), Some("Housing"));
        assert_eq!(doc.bodies[2].group, None);

        // 2. Lock / Unlock toggle
        doc.execute_command(r#"{"op":"set_locked","id":2,"locked":true}"#)
            .expect("set_locked succeeds");
        assert!(doc.bodies[1].locked);

        // 3. Isolate toggle (`.`): hides all non-selected, calling again restores all!
        doc.execute_command(r#"{"op":"isolate","ids":[1]}"#)
            .expect("isolate enters");
        assert!(doc.bodies[0].visible);
        assert!(!doc.bodies[1].visible);
        assert!(!doc.bodies[2].visible);
        doc.execute_command(r#"{"op":"isolate","ids":[1]}"#)
            .expect("isolate exits");
        assert!(doc.bodies.iter().all(|b| b.visible));

        // 4. Hide selected (`H`) & Unhide All (`Alt+H`)
        doc.execute_command(r#"{"op":"hide_selected","ids":[2,3]}"#)
            .expect("hide_selected succeeds");
        assert!(!doc.bodies[1].visible && !doc.bodies[2].visible);
        doc.execute_command(r#"{"op":"show_all"}"#)
            .expect("show_all succeeds");
        assert!(doc.bodies.iter().all(|b| b.visible));

        // 5. Multi-body modal translate / rotate / scale
        doc.execute_command(r#"{"op":"translate","ids":[1,2],"dx":0.5,"dy":0.0,"dz":0.0}"#)
            .expect("multi-body translate succeeds");
        doc.execute_command(r#"{"op":"rotate","ids":[1,2],"axis":"z","deg":15.0}"#)
            .expect("multi-body rotate succeeds");
        doc.execute_command(r#"{"op":"scale","ids":[1,2],"sx":1.1,"sy":1.1,"sz":1.1}"#)
            .expect("multi-body scale succeeds");

        // 6. Scene JSON includes `locked`, `group`, `cvs` (CV Mode 1), and face `e` boundary edges (`Ctrl+2`)
        let json = doc.to_scene_json();
        assert!(json.contains(r#""group":"Housing""#), "missing group field");
        assert!(json.contains(r#""locked":true"#), "missing locked field");
        assert!(json.contains(r#""cvs":""#), "missing cvs buffer");
        assert!(json.contains(r#""e":["#), "missing face boundary edge links");
        assert!(!doc.bodies[0].cache.cv_points.is_empty(), "B-Rep solid must expose CV/vertices");
        assert!(
            doc.bodies[0].cache.faces_meta.iter().any(|f| !f.edge_indices.is_empty()),
            "B-Rep faces must link to incident sharp edges for Ctrl+2 conversion"
        );

        // 7. Ungroup restores group = None
        doc.execute_command(r#"{"op":"ungroup","ids":[1,2]}"#)
            .expect("ungroup succeeds");
        assert!(doc.bodies[0].group.is_none() && doc.bodies[1].group.is_none());

        // 8. Structured visual failure highlight extractor
        let fail_meta = failed_targets_json(r#"{"op":"fillet_edges","id":1,"edges":[3,4,5],"radius":9.0}"#);
        assert_eq!(fail_meta, r#","failed_body":1,"failed_edges":[3,4,5]"#);
        let fail_face = failed_targets_json(r#"{"op":"shell","id":2,"face_index":1,"thickness":5.0}"#);
        assert_eq!(fail_face, r#","failed_body":2,"failed_face":1"#);
    }
}
