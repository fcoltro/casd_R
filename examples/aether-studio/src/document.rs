use std::collections::{BTreeMap, HashMap};
use std::f64::consts::{PI, TAU};
use std::fmt::Write as _;
use std::panic::{AssertUnwindSafe, catch_unwind};
use std::time::Instant;

use crate::exact_surface::{follow_curve, smooth_trim, tolerance};
use crate::nodes::StepEffect;
use crate::sketch_ui::SketchSnapshot;
use crate::features::{
    FeatureRecipe, FeatureStatus, ParametricFeature, TnpResolutionSummary,
    is_recordable_feature_op,
};
use crate::workbenches::FormulaSheetState;

use kernel_brep::{
    BRep, BooleanOp, FeatureId, PersistentEdgeRef, PersistentFaceRef, ResolutionMethod, SolidId,
    SolidOracle, SurfaceGeom, TrimmedBRep, TrimmedFaceId, TrimmedSolid, boolean_op, create_trimmed_box,
    create_trimmed_cylinder, create_trimmed_cylinder_with_frame, create_trimmed_sphere,
    curved_boolean_op, mesh_signed_volume, tessellate_trimmed_solid,
};
use kernel_class_a::{
    Continuity, FairingLockMask, SurfaceAlignOptions, align_bezier_surface,
    detect_closest_surface_seam, fair_bezier_surface, measure_parametric_seam,
    measure_surface_seam, nurbs_to_single_span_bezier,
};
use kernel_diag::{ZebraConfig, tessellate_surface};
use kernel_fillet::{
    FilletRadius, chamfer_brep_edges_asymmetric, create_box_corner_setback_blend,
    create_curved_rolling_ball_fillet, create_g2_class_a_fillet, expand_tangent_edge_chain,
    fillet_brep_edges, fillet_brep_edges_variable,
};
use kernel_geom::{
    Axis3, BezierCurve, BezierSurface, Cylinder, EdgeSide, HelixSpec, NurbsCurve, NurbsSurface,
    ParametricCurve, ParametricSurface, Plane, TrimLoop2D, TrimmedNurbsSurface, compute_bishop_frames, coons_patch,
    extrude_curve_to_nurbs, join_nurbs_curves, loft_curves, sweep_one_rail,
    sweep_one_rail_positioned, sweep_two_rails,
};
use kernel_io::{
    export_bezier_surfaces_step, export_brep_solid_step, export_mesh_3mf_zip, export_mesh_glb,
    export_mesh_obj, export_mesh_ply_ascii, export_mesh_ply_binary, export_mesh_stl_binary,
    NurbsModelRef, export_nurbs_model_iges, export_nurbs_surfaces_step, export_trimmed_brep_step, import_iges_file,
    import_mesh_obj, import_mesh_ply, import_step_ap242,
};
use kernel_math::{DVec2, DVec3, DVec4, IntervalBox3};
use kernel_mesh::compute_mass_properties;
use kernel_sdf::{
    GyroidLattice, SdfBox, SdfCylinder, SmoothIntersect, SmoothSubtract, SparseDualContourConfig,
    extract_dual_contour_sparse, extract_isosurface,
};
use kernel_sdk::{
    decode_brep_solid_binary, decode_trimmed_solid_binary, encode_brep_solid_binary,
    encode_trimmed_solid_binary,
};
#[cfg(test)]
use kernel_sdk::viewer::{
    escape_js, pack_cage_lines, pack_f32_kh, pack_f32_vec3, pack_u32_tris,
};
use kernel_sketch::{
    Constraint2D, ParametricBracketModel, Sketch2D, SolverConfig, draft_brep_face,
    extrude_profile_brep, offset_polygon_2d, revolve_profile_brep, revolve_profile_nurbs,
    shell_brep_solid,
};
use kernel_ssi::SsiConfig;
use kernel_subd::{
    SubdControlNet, measure_gregory_complex_continuity, measure_polynomial_complex_continuity,
    subd_to_gregory_patches, subd_to_polynomial_g2_patches,
};
use kernel_variational::{
    AdaptiveXnurbsConfig, BoundaryRibbon, GeometricConstraint, MultiSidedPatch,
    solve_adaptive_xnurbs, tessellate_multi_sided,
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
    /// Smooth `G1` CAD tangent seam edges (planar wall ↔ fillet, fillet ↔ corner blend, planar ↔ arc).
    pub tangent_edge_lines: Vec<[DVec3; 2]>,
    /// Optional Class-A CV control-cage overlay segments.
    pub cage_lines: Vec<[DVec3; 2]>,
    /// Auto-scaled 3D analytical curvature comb spikes & envelope polylines.
    pub comb_lines: Vec<[DVec3; 2]>,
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
    Curve3D {
        curve: NurbsCurve,
        closed: bool,
    },
    NurbsGroup {
        surfaces: Vec<NurbsSurface>,
        extra_mesh: Option<IndexedMeshData>,
    },
    BezierGroup {
        patches: Vec<BezierSurface>,
        continuity: String,
    },
    MultiSided {
        patch: MultiSidedPatch,
        continuity: String,
        fillets: Vec<BezierSurface>,
    },
    SubdCage {
        net: SubdControlNet,
        levels: usize,
        polynomial: bool,
    },
    SdfField(SdfBodySpec),
    PolygonMesh {
        positions: Vec<DVec3>,
        normals: Vec<DVec3>,
        triangles: Vec<[u32; 3]>,
        source: String,
    },
}

/// Explicit kernel geometry representation descriptor shown in the Outliner, Inspector, and Rep shader.
#[derive(Debug, Clone, Copy)]
pub struct RepInfo {
    /// Short uppercase pill label (`SOLID · BREP`, `SOLID · CURVED`, `CURVE · 3D`, `NURBS`, `NURBS · CLS-A`, `SUBD · NURBS`, `POLY MESH`).
    pub pill: &'static str,
    /// Broad representation category (`solid_planar`, `solid_curved`, `curve`, `nurbs`, `subd`, `polygon`).
    pub category: &'static str,
    /// Human-readable representation title.
    pub title: &'static str,
    /// Topological form (`Closed Solid`, `Open Surface Sheet`, `3D NURBS Curve`, `Polygon Triangle Mesh`).
    pub topology: &'static str,
    /// Underlying mathematical representation in Aether Kernel.
    pub math: &'static str,
    /// Supported modeling and export capabilities.
    pub ops: &'static str,
    /// Distinct RGB color for Outliner pills and the `Rep Type` viewport diagnostic shader.
    pub rgb: [f32; 3],
}

impl BodyKind {
    #[cfg(test)]
    pub fn kind_badge(&self) -> &'static str {
        match self {
            Self::SolidBRep { .. } => "B-Rep",
            Self::CurvedTrimmed { .. } => "Curved",
            Self::Curve3D { closed, .. } => if *closed { "Region" } else { "Curve" },
            Self::NurbsGroup { .. } => "NURBS",
            Self::BezierGroup { .. } => "Class-A",
            Self::MultiSided { .. } => "xNURBS",
            Self::SubdCage { .. } => "SubD",
            Self::SdfField(_) => "SDF",
            Self::PolygonMesh { .. } => "Mesh",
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
                ops: "✓ Boolean  ✓ Push/Pull  ✓ Shell  ✓ Plane Cut  ✓ Mirror  ✓ Chamfer/Fillet  ✓ STEP",
                rgb: [0.22, 0.74, 0.97], // Cyan
            },
            Self::CurvedTrimmed { .. } => RepInfo {
                pill: "SOLID · CURVED",
                category: "solid_curved",
                title: "Closed Curved Analytic/NURBS Solid",
                topology: "Closed Trimmed B-Rep Solid",
                math: "Exact Cylinder/Sphere/Plane + SSI Trim + Conforming CDT",
                ops: "✓ Curved SSI Boolean  ✓ Mirror  ✓ Array  ✓ STEP FACE_BOUND  ✓ GLB / STL",
                rgb: [0.20, 0.83, 0.60], // Emerald
            },
            Self::Curve3D { closed, .. } => RepInfo {
                pill: if *closed { "CURVE · REGION" } else { "CURVE · 3D" },
                category: "curve",
                title: if *closed {
                    "Closed 3D NURBS Curve & Planar Region"
                } else {
                    "Open 3D NURBS / PolySpline Curve"
                },
                topology: if *closed {
                    "Closed Planar Loop (Direct Extrudable Region)"
                } else {
                    "Open Parametric 3D Curve"
                },
                math: "Exact Rational NURBS Curve (Live CV Editing + Curvature Comb)",
                ops: "✓ CV Drag (1+G)  ✓ Extrude (E)  ✓ Pipe (P)  ✓ Loft (L)  ✓ Sweep  ✓ Offset  ✓ SVG",
                rgb: [0.16, 0.86, 0.90], // Electric Teal
            },
            Self::NurbsGroup { .. } => RepInfo {
                pill: "NURBS",
                category: "nurbs",
                title: "Exact Rational NURBS Surface",
                topology: "Open Parametric Surface Sheet",
                math: "Rational B-Spline Surface (Loft / Sweep / Coons / xNURBS / Revolve)",
                ops: "✓ CV Drag (1+G)  ✓ Thicken  ✓ Join/Unjoin  ✓ Curvature Combs  ✓ Zebra  ✓ STEP",
                rgb: [0.65, 0.55, 0.98], // Violet
            },
            Self::BezierGroup { .. } => RepInfo {
                pill: "NURBS · CLS-A",
                category: "nurbs",
                title: "Class-A Polynomial Bézier Surface",
                topology: "Open Single-Span Surface Sheet",
                math: "Single-Span Bézier Patches (Deg 5×5 / 7×5, Exact G0–G3)",
                ops: "✓ Live G0–G3 Align  ✓ CV Drag (1+G)  ✓ Thicken  ✓ Curvature Combs  ✓ STEP",
                rgb: [0.76, 0.52, 0.99], // Lavender
            },
            Self::MultiSided { patch, .. } => RepInfo {
                pill: "NURBS · N-SIDE",
                category: "nurbs",
                title: "Genuine Multi-Sided Transfinite Ribbon Surface",
                topology: if patch.sides() == 3 {
                    "3-Sided Várady-Salvi-Vaitkus Ribbon Patch"
                } else if patch.sides() == 5 {
                    "5-Sided Várady-Salvi-Vaitkus Ribbon Patch"
                } else {
                    "6-Sided Setback / Multi-Sided Ribbon Patch"
                },
                math: "Mean-Value Barycentric N-gon + G1/G2 Cross-Derivative Ribbons + Bubble Control",
                ops: "✓ Live Bubble Sculpt  ✓ Curvature K/H/Max  ✓ Zebra  ✓ GLB / STL / OBJ",
                rgb: [0.85, 0.48, 0.98], // Orchid Violet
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
                ops: "✓ Live CV Drag (1+G)  ✓ Level 0–2  ✓ Gregory / Deg-5×5 Toggle  ✓ STEP",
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
            Self::PolygonMesh { .. } => RepInfo {
                pill: "POLY MESH",
                category: "polygon",
                title: "Indexed Polygon Triangle Mesh",
                topology: "Indexed Triangle Surface Mesh (OBJ / PLY / QEM / Remesh / SIMP)",
                math: "Direct Indexed Triangle Mesh (QEM, Botsch-Kobbelt Remesh, SIMP SDF)",
                ops: "✓ QEM Decimate  ✓ Isotropic Remesh  ✓ Repair  ✓ 3MF / STL / OBJ / PLY / GLB",
                rgb: [0.96, 0.48, 0.42], // Warm Coral
            },
        }
    }
}

/// Reusable saved asset entry in the Outliner Assets library.
#[derive(Debug, Clone)]
pub struct SavedAsset {
    pub key: String,
    pub name: String,
    pub category: String,
    pub kind: BodyKind,
}

/// Physically-based Cook-Torrance GGX material preset assigned per body.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum PbrMaterialPreset {
    #[default]
    Default,
    BrushedAluminum,
    AnodizedBlue,
    MachinedSteel,
    PolishedBrass,
    Copper,
    Titanium,
    AbsPlastic,
    GlossyAcrylic,
    CarbonFiber,
    CastIron,
    ClearGlass,
}

impl PbrMaterialPreset {
    pub const ALL: [Self; 12] = [
        Self::Default,
        Self::BrushedAluminum,
        Self::AnodizedBlue,
        Self::MachinedSteel,
        Self::PolishedBrass,
        Self::Copper,
        Self::Titanium,
        Self::AbsPlastic,
        Self::GlossyAcrylic,
        Self::CarbonFiber,
        Self::CastIron,
        Self::ClearGlass,
    ];

    pub const fn id(self) -> u8 {
        match self {
            Self::Default => 0,
            Self::BrushedAluminum => 1,
            Self::AnodizedBlue => 2,
            Self::MachinedSteel => 3,
            Self::PolishedBrass => 4,
            Self::Copper => 5,
            Self::Titanium => 6,
            Self::AbsPlastic => 7,
            Self::GlossyAcrylic => 8,
            Self::CarbonFiber => 9,
            Self::CastIron => 10,
            Self::ClearGlass => 11,
        }
    }

    pub const fn from_id(id: u8) -> Self {
        match id {
            1 => Self::BrushedAluminum,
            2 => Self::AnodizedBlue,
            3 => Self::MachinedSteel,
            4 => Self::PolishedBrass,
            5 => Self::Copper,
            6 => Self::Titanium,
            7 => Self::AbsPlastic,
            8 => Self::GlossyAcrylic,
            9 => Self::CarbonFiber,
            10 => Self::CastIron,
            11 => Self::ClearGlass,
            _ => Self::Default,
        }
    }

    pub fn from_key(key: &str) -> Option<Self> {
        match key.trim().to_ascii_lowercase().as_str() {
            "default" | "studio" | "satin" => Some(Self::Default),
            "brushed_aluminum" | "aluminum" | "alu" => Some(Self::BrushedAluminum),
            "anodized_blue" | "anodized" | "cobalt" => Some(Self::AnodizedBlue),
            "machined_steel" | "steel" => Some(Self::MachinedSteel),
            "polished_brass" | "brass" => Some(Self::PolishedBrass),
            "copper" => Some(Self::Copper),
            "titanium" | "ti" => Some(Self::Titanium),
            "abs_plastic" | "abs" | "plastic" => Some(Self::AbsPlastic),
            "glossy_acrylic" | "acrylic" => Some(Self::GlossyAcrylic),
            "carbon_fiber" | "carbon" => Some(Self::CarbonFiber),
            "cast_iron" | "iron" => Some(Self::CastIron),
            "clear_glass" | "glass" => Some(Self::ClearGlass),
            _ => None,
        }
    }

    pub const fn key(self) -> &'static str {
        match self {
            Self::Default => "default",
            Self::BrushedAluminum => "brushed_aluminum",
            Self::AnodizedBlue => "anodized_blue",
            Self::MachinedSteel => "machined_steel",
            Self::PolishedBrass => "polished_brass",
            Self::Copper => "copper",
            Self::Titanium => "titanium",
            Self::AbsPlastic => "abs_plastic",
            Self::GlossyAcrylic => "glossy_acrylic",
            Self::CarbonFiber => "carbon_fiber",
            Self::CastIron => "cast_iron",
            Self::ClearGlass => "clear_glass",
        }
    }

    pub const fn label(self) -> &'static str {
        match self {
            Self::Default => "Studio Satin",
            Self::BrushedAluminum => "Brushed Aluminum",
            Self::AnodizedBlue => "Anodized Cobalt",
            Self::MachinedSteel => "Machined Steel",
            Self::PolishedBrass => "Polished Brass",
            Self::Copper => "Satin Copper",
            Self::Titanium => "Bead Titanium",
            Self::AbsPlastic => "Matte ABS",
            Self::GlossyAcrylic => "Glossy Acrylic",
            Self::CarbonFiber => "Carbon Composite",
            Self::CastIron => "Cast Iron",
            Self::ClearGlass => "Optical Glass",
        }
    }

    /// Signature base albedo color for this material (`None` for `Default`, which uses body color).
    pub const fn default_rgb(self) -> Option<[f32; 3]> {
        match self {
            Self::Default => None,
            Self::BrushedAluminum => Some([0.78, 0.81, 0.85]),
            Self::AnodizedBlue => Some([0.24, 0.50, 0.86]),
            Self::MachinedSteel => Some([0.64, 0.67, 0.72]),
            Self::PolishedBrass => Some([0.88, 0.71, 0.34]),
            Self::Copper => Some([0.86, 0.48, 0.34]),
            Self::Titanium => Some([0.58, 0.60, 0.64]),
            Self::AbsPlastic => Some([0.34, 0.38, 0.44]),
            Self::GlossyAcrylic => Some([0.82, 0.20, 0.22]),
            Self::CarbonFiber => Some([0.16, 0.18, 0.22]),
            Self::CastIron => Some([0.28, 0.30, 0.33]),
            Self::ClearGlass => Some([0.76, 0.90, 0.96]),
        }
    }

    /// Swatch preview RGB color shown in UI chips.
    pub const fn swatch_rgb(self) -> [f32; 3] {
        match self.default_rgb() {
            Some(rgb) => rgb,
            None => [0.54, 0.62, 0.72],
        }
    }

    /// Physically-based Cook-Torrance GGX shading vector `[metallic, roughness, clearcoat, env_strength]`.
    pub const fn pbr_params(self) -> [f32; 4] {
        match self {
            Self::Default => [0.16, 0.42, 0.14, 0.70],
            Self::BrushedAluminum => [0.88, 0.28, 0.08, 1.05],
            Self::AnodizedBlue => [0.74, 0.32, 0.28, 1.00],
            Self::MachinedSteel => [0.92, 0.22, 0.12, 1.12],
            Self::PolishedBrass => [0.94, 0.17, 0.15, 1.18],
            Self::Copper => [0.92, 0.24, 0.10, 1.12],
            Self::Titanium => [0.80, 0.40, 0.06, 0.95],
            Self::AbsPlastic => [0.02, 0.62, 0.05, 0.45],
            Self::GlossyAcrylic => [0.04, 0.16, 0.88, 0.95],
            Self::CarbonFiber => [0.28, 0.32, 0.76, 0.92],
            Self::CastIron => [0.74, 0.58, 0.00, 0.68],
            Self::ClearGlass => [0.05, 0.07, 1.00, 1.25],
        }
    }

    /// Surface opacity (`< 1.0` triggers alpha-blended translucent glass rendering).
    pub const fn alpha(self) -> f32 {
        match self {
            Self::ClearGlass => 0.36,
            _ => 1.0,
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
    pub material: PbrMaterialPreset,
    pub kind: BodyKind,
    pub cache: DisplayCache,
    /// The objects that a curve has gone into.
    pub inside: Option<crate::inside::Inside>,
}

/// Serialized body record `(name, visible, locked, group, color, kind)` used by `.aetherproj`.
pub type ProjectBodyRecord = (String, bool, bool, Option<String>, [f32; 3], BodyKind);

/// Human-readable operation record stored in lockstep with `StudioDoc`'s undo/redo snapshots.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct HistoryOp {
    pub op: String,
    pub label: String,
}

/// Full undo/redo snapshot capturing both geometry and the parametric feature tree in lockstep.
#[derive(Debug, Clone)]
struct DocSnapshot {
    bodies: Vec<SceneBody>,
    features: Vec<ParametricFeature>,
    feature_seed_bodies: Vec<SceneBody>,
    feature_seed_next_id: u64,
    next_id: u64,
    rollback_limit: Option<usize>,
}

/// Complete direct-modeling CAD document with parametric feature tree, replay engine, and undo/redo.
#[derive(Debug, Clone)]
pub struct StudioDoc {
    pub bodies: Vec<SceneBody>,
    pub custom_assets: Vec<SavedAsset>,
    /// Base geometry snapshot from which `features` deterministically replay.
    pub feature_seed_bodies: Vec<SceneBody>,
    pub feature_seed_next_id: u64,
    /// Ordered live parametric feature tree recorded from user modeling commands & sketches.
    pub features: Vec<ParametricFeature>,
    /// Optional rollback bar limit (`Some(k)` replays only `features[0..k]`).
    pub rollback_limit: Option<usize>,
    /// The numbers left for the objects of the step that runs again.
    reserved: Vec<u64>,
    /// The first number that no step has, while the steps run again.
    unused_id: u64,
    /// Objects numbered since the last step was recorded.
    numbered: Vec<u64>,
    /// Curves that went into an object since the last step was recorded.
    pub(crate) absorbed: Vec<u64>,
    /// Objects that follow others, and stay where they are while a step moves them.
    pub(crate) held: Vec<u64>,
    /// The object that is edited on its own.
    pub editing: Option<u64>,
    /// Whether the latest undo state is the one before the running command.
    fresh_undo: bool,
    next_id: u64,
    next_feature: u64,
    next_param_feat_id: u64,
    pub(crate) replaying: bool,
    undo_stack: Vec<DocSnapshot>,
    redo_stack: Vec<DocSnapshot>,
    undo_ops: Vec<HistoryOp>,
    redo_ops: Vec<HistoryOp>,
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
            custom_assets: Vec::new(),
            feature_seed_bodies: Vec::new(),
            feature_seed_next_id: 1,
            features: Vec::new(),
            rollback_limit: None,
            reserved: Vec::new(),
            unused_id: 0,
            numbered: Vec::new(),
            absorbed: Vec::new(),
            held: Vec::new(),
            editing: None,
            fresh_undo: false,
            next_id: 1,
            next_feature: 10,
            next_param_feat_id: 1,
            replaying: false,
            undo_stack: Vec::new(),
            redo_stack: Vec::new(),
            undo_ops: Vec::new(),
            redo_ops: Vec::new(),
            last_message: "Welcome to Aether Studio".into(),
            last_ms: 0.0,
        };
        let _ = doc.load_preset("starter");
        doc.clear_history();
        doc
    }

    pub fn undo_depth(&self) -> usize {
        self.undo_stack.len()
    }

    #[allow(dead_code)]
    pub fn redo_depth(&self) -> usize {
        self.redo_stack.len()
    }

    /// Clears all undo/redo snapshots and operation history records.
    pub fn clear_history(&mut self) {
        self.undo_stack.clear();
        self.redo_stack.clear();
        self.undo_ops.clear();
        self.redo_ops.clear();
    }

    /// Replaces the entire scene body list from a decoded `.aetherproj` multi-body archive.
    pub fn load_project_bodies(&mut self, items: Vec<ProjectBodyRecord>) {
        let t0 = Instant::now();
        self.bodies.clear();
        self.next_id = 1;
        for (name, visible, locked, group, color, kind) in items {
            let id = self.alloc_id();
            let cache = build_display_cache(&kind);
            self.bodies.push(SceneBody {
                id,
                name,
                visible,
                locked,
                group,
                color,
                material: PbrMaterialPreset::Default,
                kind,
                cache,
                inside: None,
            });
        }
        self.feature_seed_bodies = self.bodies.clone();
        self.feature_seed_next_id = self.next_id;
        self.numbered.clear();
        self.features.clear();
        self.rollback_limit = None;
        self.next_param_feat_id = 1;
        self.clear_history();
        self.last_ms = t0.elapsed().as_secs_f64() * 1000.0;
        self.last_message = format!("Opened project ({} bodies)", self.bodies.len());
    }

    /// Replaces the scene and restores a `.aetherproj` v2–v4 parametric feature tree + exact body IDs.
    pub fn load_project_with_features(
        &mut self,
        items: Vec<ProjectBodyRecord>,
        body_ids: Option<&[u64]>,
        seed_bodies: Vec<SceneBody>,
        seed_next_id: u64,
        features: Vec<ParametricFeature>,
        rollback_limit: Option<usize>,
    ) {
        self.load_project_bodies(items);
        if let Some(ids) = body_ids
            && ids.len() == self.bodies.len()
        {
            let mut max_id = 0u64;
            for (b, &id) in self.bodies.iter_mut().zip(ids.iter()) {
                b.id = id;
                max_id = max_id.max(id);
            }
            self.next_id = max_id + 1;
        }
        if !features.is_empty() || !seed_bodies.is_empty() {
            self.feature_seed_bodies = seed_bodies;
            self.feature_seed_next_id = seed_next_id.max(1);
            let max_fid = features.iter().map(|f| f.id).max().unwrap_or(0);
            self.features = features;
            self.next_param_feat_id = max_fid + 1;
            self.keep_ids_free();
            self.rollback_limit = rollback_limit.map(|l| l.min(self.features.len()));
            self.last_message = format!(
                "Opened parametric project ({} bodies, {} features)",
                self.bodies.len(),
                self.features.len()
            );
        }
    }

    /// Returns `(past_ops, future_redo_ops)` in chronological order for timeline scrubbing.
    pub fn history_timeline(&self) -> (Vec<HistoryOp>, Vec<HistoryOp>) {
        let mut future = self.redo_ops.clone();
        future.reverse();
        (self.undo_ops.clone(), future)
    }

    /// Undoes the latest change as if it never was.
    pub(crate) fn take_back(&mut self) {
        self.undo_ops.pop();
        if let Some(before) = self.undo_stack.pop() {
            self.swap_snapshot(before);
        }
    }

    fn take_snapshot(&self) -> DocSnapshot {
        DocSnapshot {
            bodies: self.bodies.clone(),
            features: self.features.clone(),
            feature_seed_bodies: self.feature_seed_bodies.clone(),
            feature_seed_next_id: self.feature_seed_next_id,
            next_id: self.next_id,
            rollback_limit: self.rollback_limit,
        }
    }

    fn swap_snapshot(&mut self, snap: DocSnapshot) -> DocSnapshot {
        DocSnapshot {
            bodies: std::mem::replace(&mut self.bodies, snap.bodies),
            features: std::mem::replace(&mut self.features, snap.features),
            feature_seed_bodies: std::mem::replace(
                &mut self.feature_seed_bodies,
                snap.feature_seed_bodies,
            ),
            feature_seed_next_id: std::mem::replace(
                &mut self.feature_seed_next_id,
                snap.feature_seed_next_id,
            ),
            next_id: std::mem::replace(&mut self.next_id, snap.next_id),
            rollback_limit: std::mem::replace(&mut self.rollback_limit, snap.rollback_limit),
        }
    }

    /// Steps undo/redo forward or backward until `self.undo_depth() == target_undo_depth`.
    /// Returns the number of steps traversed.
    pub fn jump_to_history(&mut self, target_undo_depth: usize) -> usize {
        let max_depth = self.undo_stack.len() + self.redo_stack.len();
        let target = target_undo_depth.min(max_depth);
        let mut steps = 0usize;
        while self.undo_stack.len() > target {
            let Some(prev) = self.undo_stack.pop() else { break };
            let op = self.undo_ops.pop().unwrap_or(HistoryOp {
                op: "edit".into(),
                label: "Edit".into(),
            });
            let cur = self.swap_snapshot(prev);
            self.redo_stack.push(cur);
            self.redo_ops.push(op);
            steps += 1;
        }
        while self.undo_stack.len() < target {
            let Some(next) = self.redo_stack.pop() else { break };
            let op = self.redo_ops.pop().unwrap_or(HistoryOp {
                op: "edit".into(),
                label: "Edit".into(),
            });
            let cur = self.swap_snapshot(next);
            self.undo_stack.push(cur);
            self.undo_ops.push(op);
            steps += 1;
        }
        if steps > 0 {
            self.last_message = format!("Timeline jumped to step {}/{}", self.undo_stack.len(), max_depth);
        }
        steps
    }

    /// Pushes a labelled undo snapshot before editing, suppressing, or deleting a parametric feature.
    pub fn push_feature_edit_undo(&mut self, op: &str, label: impl Into<String>) {
        self.push_undo();
        self.stamp_last_op(op, label);
    }

    /// Returns whether any parametric feature carries a live `fx` formula binding.
    pub fn has_fx_bound_features(&self) -> bool {
        self.features.iter().any(|f| f.has_fx_bindings())
    }

    fn record_parametric_feature(
        &mut self,
        op: &str,
        name: impl Into<String>,
        recipe: FeatureRecipe,
    ) {
        self.record_parametric_feature_with_refs(op, name, recipe, Vec::new(), Vec::new());
    }

    fn record_parametric_feature_with_refs(
        &mut self,
        op: &str,
        name: impl Into<String>,
        recipe: FeatureRecipe,
        face_refs: Vec<PersistentFaceRef>,
        edge_refs: Vec<PersistentEdgeRef>,
    ) {
        if self.replaying {
            return;
        }
        if let Some(lim) = self.rollback_limit.take() {
            self.features.truncate(lim.min(self.features.len()));
        }
        let id = self.new_step_id();
        let ids = std::mem::take(&mut self.numbered);
        let before = self.undo_stack.last().filter(|_| std::mem::take(&mut self.fresh_undo));
        let mut effect =
            before.map_or_else(StepEffect::default, |b| StepEffect::between(ids, &b.bodies, &self.bodies));
        effect.used = std::mem::take(&mut self.absorbed);
        let tnp_summary = TnpResolutionSummary::captured(face_refs.len(), edge_refs.len());
        self.features.push(ParametricFeature {
            id,
            name: name.into(),
            op: op.to_string(),
            suppressed: false,
            recipe,
            bindings: BTreeMap::new(),
            face_refs,
            edge_refs,
            tnp_summary,
            status: FeatureStatus::Ok,
            effect,
        });
    }

    pub(crate) fn new_step_id(&mut self) -> u64 {
        self.next_param_feat_id += 1;
        self.next_param_feat_id - 1
    }

    /// Makes sure that new objects do not get the number of one in the history.
    pub(crate) fn keep_ids_free(&mut self) {
        let used = self.features.iter().flat_map(|f| f.effect.ids.iter().copied());
        let used = used.chain(self.bodies.iter().map(|b| b.id)).max();
        self.next_id = self.next_id.max(used.map_or(0, |id| id + 1));
    }

    /// Records bodies from a file, the last ones of the scene, as a step.
    fn record_import(&mut self, name: &str, first: usize) {
        let bodies = self.bodies[first..].to_vec();
        self.stamp_last_op("import", name);
        self.record_parametric_feature("import", name, FeatureRecipe::SnapshotBodies { bodies });
    }

    /// Captures scale-invariant `PersistentFaceRef` / `PersistentEdgeRef` descriptors for any
    /// face- or edge-referencing `FeatureRecipe` BEFORE the command mutates its target body.
    pub fn capture_recipe_tnp_refs(
        &self,
        recipe: &FeatureRecipe,
    ) -> (Vec<PersistentFaceRef>, Vec<PersistentEdgeRef>) {
        let find_brep = |bid: u64| -> Option<(&BRep, SolidId)> {
            self.bodies.iter().find(|b| b.id == bid).and_then(|b| match &b.kind {
                BodyKind::SolidBRep { brep, solid } => Some((brep, *solid)),
                _ => None,
            })
        };
        match recipe {
            FeatureRecipe::FilletEdges { body_id, edges, .. }
            | FeatureRecipe::ChamferEdges { body_id, edges, .. } => {
                let mut er = Vec::new();
                if let Some((brep, solid)) = find_brep(*body_id) {
                    for &ei in edges {
                        if let Some(r) = brep.capture_edge_ref(solid, ei) {
                            er.push(r);
                        }
                    }
                }
                (Vec::new(), er)
            }
            FeatureRecipe::PushPull {
                body_id,
                face_index,
                ..
            }
            | FeatureRecipe::DraftFace {
                body_id,
                face_index,
                ..
            }
            | FeatureRecipe::HoleWizard {
                body_id,
                face_index,
                ..
            }
            | FeatureRecipe::SketchOnFace {
                body_id,
                face_index,
                ..
            } => {
                let mut fr = Vec::new();
                if let Some((brep, solid)) = find_brep(*body_id)
                    && let Some(r) = brep.capture_face_ref(solid, *face_index)
                {
                    fr.push(r);
                }
                (fr, Vec::new())
            }
            FeatureRecipe::Shell {
                body_id,
                face_indices,
                ..
            } => {
                let mut fr = Vec::new();
                if let Some((brep, solid)) = find_brep(*body_id) {
                    for &fi in face_indices {
                        if let Some(r) = brep.capture_face_ref(solid, fi) {
                            fr.push(r);
                        }
                    }
                }
                (fr, Vec::new())
            }
            _ => (Vec::new(), Vec::new()),
        }
    }

    /// Resolves persistent face/edge references onto the current rebuilt solid right before
    /// replaying a downstream parametric feature, returning updated `TnpResolutionSummary` or an
    /// actionable error if a required topological entity vanished.
    fn resolve_recipe_with_tnp(
        &self,
        recipe: &mut FeatureRecipe,
        face_refs: &[PersistentFaceRef],
        edge_refs: &[PersistentEdgeRef],
    ) -> Result<TnpResolutionSummary, (String, TnpResolutionSummary)> {
        if face_refs.is_empty() && edge_refs.is_empty() {
            return Ok(TnpResolutionSummary::default());
        }
        let find_brep = |bid: u64| -> Option<(&BRep, SolidId)> {
            self.bodies.iter().find(|b| b.id == bid).and_then(|b| match &b.kind {
                BodyKind::SolidBRep { brep, solid } => Some((brep, *solid)),
                _ => None,
            })
        };

        let mut summary = TnpResolutionSummary {
            total_refs: face_refs.len() + edge_refs.len(),
            ..Default::default()
        };
        let mut notes: Vec<String> = Vec::new();

        match recipe {
            FeatureRecipe::FilletEdges { body_id, edges, .. }
            | FeatureRecipe::ChamferEdges { body_id, edges, .. }
                if !edge_refs.is_empty() =>
            {
                let Some((brep, solid)) = find_brep(*body_id) else {
                    summary.unresolved = edge_refs.len();
                    summary.detail = format!("Target body #{body_id} missing or non-BRep");
                    return Err((summary.detail.clone(), summary));
                };
                let mut resolved_edges: Vec<usize> = Vec::new();
                for er in edge_refs {
                    let res = brep.resolve_edge_ref(solid, er);
                    match res.method {
                        ResolutionMethod::ExactTag => summary.exact_tag += 1,
                        ResolutionMethod::ProvenanceDescendant => summary.dag_descendant += 1,
                        ResolutionMethod::SemanticGeometric => summary.semantic_geo += 1,
                        ResolutionMethod::FallbackIndex => {}
                        ResolutionMethod::Unresolved => {
                            summary.unresolved += 1;
                            notes.push(format!(
                                "E#{} ({}/{}) lost",
                                er.fallback_index,
                                er.face_a.semantic_label,
                                er.face_b.semantic_label
                            ));
                            continue;
                        }
                    }
                    let indices: Vec<usize> = if !res.matched_indices.is_empty() {
                        res.matched_indices
                    } else if let Some(ei) = res.edge_index {
                        vec![ei]
                    } else {
                        Vec::new()
                    };
                    if let Some(&first_ei) = indices.first()
                        && (first_ei != er.fallback_index || indices.len() > 1)
                    {
                        summary.rebound_count += 1;
                        notes.push(format!(
                            "E#{}→{:?} ({})",
                            er.fallback_index,
                            indices,
                            res.method.label()
                        ));
                    }
                    for ei in indices {
                        if !resolved_edges.contains(&ei) {
                            resolved_edges.push(ei);
                        }
                    }
                }
                resolved_edges.sort_unstable();
                if resolved_edges.is_empty() {
                    summary.detail = format!(
                        "TNP: {} edge ref(s) unresolved on body #{body_id} ({})",
                        summary.unresolved,
                        notes.join(", ")
                    );
                    return Err((summary.detail.clone(), summary));
                }
                *edges = resolved_edges;
            }
            FeatureRecipe::PushPull {
                body_id,
                face_index,
                ..
            }
            | FeatureRecipe::DraftFace {
                body_id,
                face_index,
                ..
            }
            | FeatureRecipe::HoleWizard {
                body_id,
                face_index,
                ..
            }
            | FeatureRecipe::SketchOnFace {
                body_id,
                face_index,
                ..
            } if !face_refs.is_empty() => {
                let Some((brep, solid)) = find_brep(*body_id) else {
                    summary.unresolved = face_refs.len();
                    summary.detail = format!("Target body #{body_id} missing or non-BRep");
                    return Err((summary.detail.clone(), summary));
                };
                let fr = &face_refs[0];
                let res = brep.resolve_face_ref(solid, fr);
                match res.method {
                    ResolutionMethod::ExactTag => summary.exact_tag += 1,
                    ResolutionMethod::ProvenanceDescendant => summary.dag_descendant += 1,
                    ResolutionMethod::SemanticGeometric => summary.semantic_geo += 1,
                    ResolutionMethod::FallbackIndex => {}
                    ResolutionMethod::Unresolved => {
                        summary.unresolved += 1;
                        summary.detail = format!(
                            "TNP: face '{}' (F#{}, n=[{:.2},{:.2},{:.2}]) lost on body #{body_id}",
                            fr.semantic_label,
                            fr.fallback_index,
                            fr.normal.x,
                            fr.normal.y,
                            fr.normal.z
                        );
                        return Err((summary.detail.clone(), summary));
                    }
                }
                if let Some(new_idx) = res.face_index {
                    if new_idx != fr.fallback_index {
                        summary.rebound_count += 1;
                        notes.push(format!(
                            "F#{}→F#{} ({})",
                            fr.fallback_index,
                            new_idx,
                            res.method.label()
                        ));
                    }
                    *face_index = new_idx;
                }
            }
            FeatureRecipe::Shell {
                body_id,
                face_indices,
                ..
            } if !face_refs.is_empty() => {
                let Some((brep, solid)) = find_brep(*body_id) else {
                    summary.unresolved = face_refs.len();
                    summary.detail = format!("Target body #{body_id} missing or non-BRep");
                    return Err((summary.detail.clone(), summary));
                };
                let mut resolved_faces: Vec<usize> = Vec::new();
                for fr in face_refs {
                    let res = brep.resolve_face_ref(solid, fr);
                    match res.method {
                        ResolutionMethod::ExactTag => summary.exact_tag += 1,
                        ResolutionMethod::ProvenanceDescendant => summary.dag_descendant += 1,
                        ResolutionMethod::SemanticGeometric => summary.semantic_geo += 1,
                        ResolutionMethod::FallbackIndex => {}
                        ResolutionMethod::Unresolved => {
                            summary.unresolved += 1;
                            notes.push(format!("F#{} ({}) lost", fr.fallback_index, fr.semantic_label));
                            continue;
                        }
                    }
                    let idxs = if !res.split_indices.is_empty() {
                        res.split_indices
                    } else if let Some(fi) = res.face_index {
                        vec![fi]
                    } else {
                        Vec::new()
                    };
                    if let Some(&first_fi) = idxs.first()
                        && (first_fi != fr.fallback_index || idxs.len() > 1)
                    {
                        summary.rebound_count += 1;
                        notes.push(format!(
                            "F#{}→{:?} ({})",
                            fr.fallback_index,
                            idxs,
                            res.method.label()
                        ));
                    }
                    for fi in idxs {
                        if !resolved_faces.contains(&fi) {
                            resolved_faces.push(fi);
                        }
                    }
                }
                resolved_faces.sort_unstable();
                if resolved_faces.is_empty() {
                    summary.detail = format!(
                        "TNP: {} open shell face ref(s) unresolved on body #{body_id}",
                        summary.unresolved
                    );
                    return Err((summary.detail.clone(), summary));
                }
                *face_indices = resolved_faces;
            }
            _ => {}
        }

        summary.detail = if !notes.is_empty() {
            format!("TNP rebound: {}", notes.join("; "))
        } else if summary.dag_descendant > 0 {
            format!("TNP DAG Split ({}/{})", summary.dag_descendant, summary.total_refs)
        } else if summary.semantic_geo > 0 {
            format!("TNP Semantic+Geo ({}/{})", summary.semantic_geo, summary.total_refs)
        } else {
            format!("TNP Exact DAG ({}/{})", summary.exact_tag, summary.total_refs)
        };
        Ok(summary)
    }

    /// Re-captures persistent face/edge references for an existing feature from newly picked
    /// face/edge indices on the target body, then regenerates downstream features.
    pub fn rebind_feature_tnp_refs(
        &mut self,
        feat_id: u64,
        new_body_id: Option<u64>,
        face_indices: &[usize],
        edge_indices: &[usize],
        formulas: &FormulaSheetState,
    ) -> Result<(usize, usize), String> {
        let Some(pos) = self.features.iter().position(|f| f.id == feat_id) else {
            return Err(format!("Feature #{feat_id} not found"));
        };
        let mut updated_recipe = self.features[pos].recipe.clone();
        match &mut updated_recipe {
            FeatureRecipe::FilletEdges { body_id, edges, .. }
            | FeatureRecipe::ChamferEdges { body_id, edges, .. } => {
                if edge_indices.is_empty() {
                    return Err("Select one or more edges on the target body to rebind".into());
                }
                if let Some(bid) = new_body_id {
                    *body_id = bid;
                }
                *edges = edge_indices.to_vec();
            }
            FeatureRecipe::PushPull { body_id, face_index, .. }
            | FeatureRecipe::DraftFace { body_id, face_index, .. }
            | FeatureRecipe::HoleWizard { body_id, face_index, .. }
            | FeatureRecipe::SketchOnFace { body_id, face_index, .. } => {
                let Some(&fi) = face_indices.first() else {
                    return Err("Select a face on the target body to rebind".into());
                };
                if let Some(bid) = new_body_id {
                    *body_id = bid;
                }
                *face_index = fi;
            }
            FeatureRecipe::Shell { body_id, face_indices: fi_list, .. } => {
                if face_indices.is_empty() {
                    return Err("Select an open face on the target body to rebind Shell".into());
                }
                if let Some(bid) = new_body_id {
                    *body_id = bid;
                }
                *fi_list = face_indices.to_vec();
            }
            _ => {
                return Err("Selected feature does not reference topological faces or edges".into());
            }
        }
        let (f_refs, e_refs) = self.capture_recipe_tnp_refs(&updated_recipe);
        self.push_feature_edit_undo("tnp_rebind", format!("Rebind TNP '{}'", self.features[pos].name));
        self.features[pos].recipe = updated_recipe;
        self.features[pos].face_refs = f_refs;
        self.features[pos].edge_refs = e_refs;
        Ok(self.rebuild_features(formulas))
    }

    /// Deterministically replays all active parametric features from the base seed snapshot,
    /// evaluating live `fx` Formula Sheet bindings and isolating any failed downstream features
    /// cleanly without crashing or corrupting valid upstream bodies.
    ///
    /// Returns `(ok_count, error_count)`.
    pub fn rebuild_features(&mut self, formulas: &FormulaSheetState) -> (usize, usize) {
        let t0 = Instant::now();
        let vis_lock: HashMap<u64, (bool, bool)> = self
            .bodies
            .iter()
            .map(|b| (b.id, (b.visible, b.locked)))
            .collect();

        self.bodies = self.feature_seed_bodies.clone();
        let numbered = self.features.iter().any(|f| !f.effect.ids.is_empty());
        self.keep_ids_free();
        let mut unused = if numbered { self.next_id } else { self.feature_seed_next_id };
        self.next_feature = 10;

        let total = self.features.len();
        let active_limit = self.rollback_limit.unwrap_or(total).min(total);

        // The bodies before each linked step, and the first step to run again with the one that
        // has changed something for it.
        let mut before = crate::links::Before::new();
        let mut outdated: Option<(usize, usize)> = None;
        // The bodies kept for later steps do not have what followed since, so that running again
        // always starts at the first one that ever had to.
        let mut first = usize::MAX;
        for idx in 0..total {
            if idx >= active_limit {
                self.features[idx].status = FeatureStatus::RolledBack;
                continue;
            }
            if self.features[idx].suppressed {
                self.features[idx].status = FeatureStatus::Suppressed;
                continue;
            }
            if outdated.is_some()
                && self.needs_followers(idx, formulas)
                && let Some(change) = outdated.take()
            {
                self.follow(change, idx, &before, &mut unused, formulas);
            }
            if self.is_link(idx) {
                before.insert(idx, self.bodies.clone());
            }
            self.replay_step(idx, &mut unused, idx, formulas);
            if matches!(self.features[idx].status, FeatureStatus::Ok)
                && let Some(from) = self.outdated_by(idx, formulas)
            {
                first = first.min(from);
                outdated = Some((first, outdated.map_or(idx, |(_, since)| since)));
            }
        }
        if let Some(change) = outdated {
            self.follow(change, active_limit, &before, &mut unused, formulas);
        }
        let ok_count = self.features.iter().filter(|f| matches!(f.status, FeatureStatus::Ok)).count();
        let err_count = self.features.iter().filter(|f| f.status.is_error()).count();

        self.reserved.clear();
        self.numbered.clear();
        self.next_id = unused;

        // Preserve user visibility/lock overrides for matching body IDs across rebuilds
        for b in &mut self.bodies {
            if let Some(&(vis, lck)) = vis_lock.get(&b.id) {
                b.visible = vis;
                b.locked = lck;
            }
        }

        self.last_ms = t0.elapsed().as_secs_f64() * 1000.0;
        self.last_message = if err_count == 0 {
            format!(
                "Rebuilt {ok_count} parametric feature(s) in {:.1} ms",
                self.last_ms
            )
        } else {
            format!(
                "Rebuilt {ok_count} feature(s), {err_count} failed (check red tiles in Timeline)"
            )
        };
        (ok_count, err_count)
    }

    /// Runs the step `idx` again. If it is linked to other objects, it takes them as they are
    /// before the step `until`.
    pub(crate) fn replay_step(
        &mut self,
        idx: usize,
        unused: &mut u64,
        until: usize,
        formulas: &FormulaSheetState,
    ) {
        if let Err(bind_err) = self.features[idx].apply_formula_bindings(formulas) {
            self.features[idx].status = FeatureStatus::Error(bind_err);
            return;
        }

        let mut recipe = self.features[idx].recipe.clone();
        let face_refs = self.features[idx].face_refs.clone();
        let edge_refs = self.features[idx].edge_refs.clone();
        let tnp_summary = match self.resolve_recipe_with_tnp(&mut recipe, &face_refs, &edge_refs) {
            Ok(sum) => sum,
            Err((err_msg, sum)) => {
                self.features[idx].tnp_summary = sum;
                self.features[idx].status = FeatureStatus::Error(err_msg);
                return;
            }
        };
        self.features[idx].tnp_summary = tnp_summary;

        let saved_bodies = self.bodies.clone();
        let saved_next_feat = self.next_feature;
        self.unused_id = *unused;
        self.reserved = self.features[idx].effect.ids.iter().rev().copied().collect();
        self.next_id = self.reserved.pop().unwrap_or(*unused);
        self.numbered.clear();
        self.absorbed.clear();

        self.replaying = true;
        let outcome = catch_unwind(AssertUnwindSafe(|| self.replay_linked(idx, &recipe, until, formulas)));
        self.replaying = false;

        match outcome {
            Ok(Ok(())) => {
                self.features[idx].status = FeatureStatus::Ok;
                *unused = self.unused_id;
                let effect = &mut self.features[idx].effect;
                let mut ids = std::mem::take(&mut effect.ids);
                ids.extend(self.numbered.iter().skip(ids.len()));
                *effect = StepEffect::between(ids, &saved_bodies, &self.bodies);
                effect.used = std::mem::take(&mut self.absorbed);
            }
            Ok(Err(err_msg)) => {
                self.bodies = saved_bodies;
                self.next_feature = saved_next_feat;
                self.features[idx].status = FeatureStatus::Error(err_msg);
            }
            Err(_) => {
                self.bodies = saved_bodies;
                self.next_feature = saved_next_feat;
                self.features[idx].status = FeatureStatus::Error(
                    "Kernel limit reached during regeneration (try smaller radius or thickness)"
                        .into(),
                );
            }
        }
    }

    pub(crate) fn replay_single_recipe(&mut self, recipe: &FeatureRecipe) -> Result<(), String> {
        if let Some(cmd_json) = recipe.to_command_json() {
            let before = self.bodies.iter().map(|b| b.id).collect();
            self.execute_command_inner(&cmd_json)?;
            self.settle_inside(&cmd_json, &before);
            Ok(())
        } else {
            match recipe {
                FeatureRecipe::SketchExtrude {
                    plane,
                    profiles,
                    depth,
                    draft_deg,
                    symmetric,
                    ..
                } => self
                    .extrude_sketch_profiles(*plane, profiles, *depth, *draft_deg, *symmetric)
                    .map(|_| ()),
                FeatureRecipe::SketchOnFace {
                    body_id,
                    face_index,
                    profiles,
                    depth,
                    draft_deg,
                    boss,
                    ..
                } => self
                    .sketch_profiles_on_face(*body_id, *face_index, profiles, *depth, *draft_deg, *boss)
                    .map(|_| ()),
                FeatureRecipe::SketchRevolve {
                    plane,
                    profile,
                    axis_origin_2d,
                    axis_dir_2d,
                    angle_deg,
                    ..
                } => self
                    .revolve_sketch_profile(*plane, profile, *axis_origin_2d, *axis_dir_2d, *angle_deg)
                    .map(|_| ()),
                FeatureRecipe::SketchCurves { plane, closed_loops, open_polylines, sketch } => match sketch {
                    Some(snap) if closed_loops.is_empty() && open_polylines.is_empty() => {
                        self.commit_sketch_curves(*plane, snap.clone())
                    }
                    _ => self.commit_sketch_polylines(*plane, closed_loops, open_polylines),
                }
                .map(|_| ()),
                FeatureRecipe::SnapshotBodies { bodies } => {
                    for b in bodies {
                        let mut c = b.clone();
                        let id = self.alloc_id();
                        c.id = id;
                        // An applied shape takes the place of its object.
                        match self.bodies.iter_mut().find(|b| b.id == c.id) {
                            Some(old) => {
                                if c.material == PbrMaterialPreset::Default {
                                    c.material = old.material;
                                }
                                *old = c;
                                self.drop_inside(id);
                            }
                            None => self.bodies.push(c),
                        }
                    }
                    Ok(())
                }
                FeatureRecipe::ReplaceBodySnapshot { body_id, kind, .. } => {
                    let idx = self.find_idx(*body_id)?;
                    self.bodies[idx].kind = (**kind).clone();
                    self.bodies[idx].cache = build_display_cache(&self.bodies[idx].kind);
                    Ok(())
                }
                _ => Ok(()),
            }
        }
    }

    /// Toggles suppression on a parametric feature (with undo) and replays the feature tree.
    pub fn toggle_suppress_feature(
        &mut self,
        feat_id: u64,
        formulas: &FormulaSheetState,
    ) -> Option<(usize, usize)> {
        let idx = self.features.iter().position(|f| f.id == feat_id)?;
        let next_sup = !self.features[idx].suppressed;
        let fname = self.features[idx].name.clone();
        self.push_feature_edit_undo(
            "feature_edit",
            if next_sup {
                format!("Suppress {fname}")
            } else {
                format!("Unsuppress {fname}")
            },
        );
        self.features[idx].suppressed = next_sup;
        Some(self.rebuild_features(formulas))
    }

    /// Deletes a parametric feature (with undo) and replays the remaining feature tree.
    pub fn delete_feature(
        &mut self,
        feat_id: u64,
        formulas: &FormulaSheetState,
    ) -> Option<(usize, usize)> {
        let idx = self.features.iter().position(|f| f.id == feat_id)?;
        let fname = self.features[idx].name.clone();
        self.push_feature_edit_undo("delete", format!("Delete Feature: {fname}"));
        self.features.remove(idx);
        if let Some(lim) = self.rollback_limit {
            self.rollback_limit = Some(lim.min(self.features.len()));
        }
        Some(self.rebuild_features(formulas))
    }

    /// Moves the parametric rollback bar to `limit` (`None` = roll forward to end) and replays.
    pub fn set_rollback_limit(
        &mut self,
        limit: Option<usize>,
        formulas: &FormulaSheetState,
    ) -> (usize, usize) {
        self.rollback_limit = limit.filter(|&l| l < self.features.len());
        self.rebuild_features(formulas)
    }

    /// Attaches a full re-editable `SketchSnapshot` to the most recently recorded sketch feature.
    pub fn attach_sketch_snapshot_to_last_feature(
        &mut self,
        snap: SketchSnapshot,
    ) {
        if let Some(last) = self.features.last_mut() {
            match &mut last.recipe {
                FeatureRecipe::SketchExtrude { sketch, .. }
                | FeatureRecipe::SketchOnFace { sketch, .. }
                | FeatureRecipe::SketchRevolve { sketch, .. }
                | FeatureRecipe::SketchCurves { sketch, .. } => {
                    *sketch = Some(snap);
                }
                _ => {}
            }
        }
    }

    /// Updates an existing parametric sketch feature in place (with undo) and replays the
    /// entire downstream feature tree cleanly.
    pub fn update_sketch_feature(
        &mut self,
        feat_id: u64,
        new_recipe: FeatureRecipe,
        formulas: &FormulaSheetState,
    ) -> Result<(usize, usize), String> {
        let Some(idx) = self.features.iter().position(|f| f.id == feat_id) else {
            return Err("Edited sketch feature no longer exists in Feature Tree".into());
        };
        let fname = self.features[idx].name.clone();
        self.push_feature_edit_undo("sketch_extrude", format!("Edit Sketch: {fname}"));
        self.features[idx].recipe = new_recipe;
        Ok(self.rebuild_features(formulas))
    }

    fn stamp_last_op(&mut self, op: &str, label: impl Into<String>) {
        if let Some(last) = self.undo_ops.last_mut() {
            last.op = op.to_string();
            last.label = label.into();
        }
    }

    /// Inserts a newly generated closed `BRep` solid into the document with undo history.
    pub fn insert_brep_solid(&mut self, name: impl Into<String>, brep: BRep, solid: SolidId) -> u64 {
        let t0 = Instant::now();
        self.push_undo();
        let kind = BodyKind::SolidBRep { brep, solid };
        let cache = build_display_cache(&kind);
        let id = self.alloc_id();
        let name = name.into();
        let color = self.next_color();
        self.bodies.push(SceneBody {
            id,
            name: name.clone(),
            visible: true,
            locked: false,
            group: None,
            color,
            material: PbrMaterialPreset::Default,
            kind,
            cache,
            inside: None,
        });
        let body_snap = self.bodies.last().cloned();
        self.last_ms = t0.elapsed().as_secs_f64() * 1000.0;
        self.last_message = format!("Inserted B-Rep solid '{name}' (#{id})");
        self.stamp_last_op("sheet_metal", format!("Solid: {name}"));
        if let Some(bs) = body_snap {
            self.record_parametric_feature(
                "sheet_metal",
                format!("Solid: {name}"),
                FeatureRecipe::SnapshotBodies { bodies: vec![bs] },
            );
        }
        id
    }

    /// Inserts an indexed polygon mesh (SIMP TopOpt, QEM, Remesh, OBJ/PLY import) with undo history.
    pub fn insert_polygon_mesh(
        &mut self,
        name: impl Into<String>,
        positions: Vec<DVec3>,
        normals: Vec<DVec3>,
        triangles: Vec<[u32; 3]>,
        source: impl Into<String>,
    ) -> u64 {
        let t0 = Instant::now();
        self.push_undo();
        let kind = BodyKind::PolygonMesh {
            positions,
            normals,
            triangles,
            source: source.into(),
        };
        let cache = build_display_cache(&kind);
        let id = self.alloc_id();
        let name = name.into();
        let color = self.next_color();
        self.bodies.push(SceneBody {
            id,
            name: name.clone(),
            visible: true,
            locked: false,
            group: None,
            color,
            material: PbrMaterialPreset::Default,
            kind,
            cache,
            inside: None,
        });
        let body_snap = self.bodies.last().cloned();
        self.last_ms = t0.elapsed().as_secs_f64() * 1000.0;
        self.last_message = format!("Inserted polygon mesh '{name}' (#{id})");
        self.stamp_last_op("polygon_mesh", format!("Mesh: {name}"));
        if let Some(bs) = body_snap {
            self.record_parametric_feature(
                "polygon_mesh",
                format!("Mesh: {name}"),
                FeatureRecipe::SnapshotBodies { bodies: vec![bs] },
            );
        }
        id
    }

    /// Replaces an existing body's geometry with a modified `BRep` solid (undo-tracked).
    pub fn replace_body_brep(
        &mut self,
        id: u64,
        brep: BRep,
        solid: SolidId,
        msg: impl Into<String>,
    ) -> Result<String, String> {
        let t0 = Instant::now();
        let idx = self.find_idx(id)?;
        self.push_undo();
        let kind = BodyKind::SolidBRep { brep, solid };
        let cache = build_display_cache(&kind);
        self.bodies[idx].kind = kind.clone();
        self.bodies[idx].cache = cache;
        self.last_ms = t0.elapsed().as_secs_f64() * 1000.0;
        let m = msg.into();
        let short_lbl: String = m.chars().take(46).collect();
        self.stamp_last_op("edit", short_lbl.clone());
        self.record_parametric_feature(
            "edit",
            short_lbl.clone(),
            FeatureRecipe::ReplaceBodySnapshot {
                body_id: id,
                kind: Box::new(kind),
                label: short_lbl,
            },
        );
        self.last_message = m.clone();
        Ok(m)
    }

    /// Replaces an existing body's geometry with a processed polygon mesh (QEM / Remesh / Repair).
    pub fn replace_body_mesh(
        &mut self,
        id: u64,
        positions: Vec<DVec3>,
        normals: Vec<DVec3>,
        triangles: Vec<[u32; 3]>,
        source: impl Into<String>,
        msg: impl Into<String>,
    ) -> Result<String, String> {
        let t0 = Instant::now();
        let idx = self.find_idx(id)?;
        self.push_undo();
        let kind = BodyKind::PolygonMesh {
            positions,
            normals,
            triangles,
            source: source.into(),
        };
        let cache = build_display_cache(&kind);
        self.bodies[idx].kind = kind.clone();
        self.bodies[idx].cache = cache;
        self.last_ms = t0.elapsed().as_secs_f64() * 1000.0;
        let m = msg.into();
        let short_lbl: String = m.chars().take(46).collect();
        self.stamp_last_op("polygon_mesh", short_lbl.clone());
        self.record_parametric_feature(
            "polygon_mesh",
            short_lbl.clone(),
            FeatureRecipe::ReplaceBodySnapshot {
                body_id: id,
                kind: Box::new(kind),
                label: short_lbl,
            },
        );
        self.last_message = m.clone();
        Ok(m)
    }

    fn alloc_id(&mut self) -> u64 {
        let id = self.next_id;
        self.unused_id = if self.replaying { self.unused_id.max(id + 1) } else { id + 1 };
        self.next_id = self.reserved.pop().unwrap_or(self.unused_id);
        self.numbered.push(id);
        id
    }

    fn alloc_feature(&mut self) -> FeatureId {
        let f = FeatureId(self.next_feature);
        self.next_feature = self.next_feature.wrapping_add(1).max(1);
        f
    }

    /// A document of its own with copies of `ids`, without history, that numbers new bodies alike.
    pub(crate) fn with_only(&self, ids: &[u64]) -> Self {
        Self {
            bodies: self.bodies.iter().filter(|b| ids.contains(&b.id)).cloned().collect(),
            custom_assets: Vec::new(),
            feature_seed_bodies: Vec::new(),
            feature_seed_next_id: self.feature_seed_next_id,
            features: Vec::new(),
            rollback_limit: None,
            reserved: Vec::new(),
            unused_id: 0,
            numbered: Vec::new(),
            absorbed: Vec::new(),
            held: Vec::new(),
            editing: self.editing,
            fresh_undo: false,
            next_id: self.next_id,
            next_feature: self.next_feature,
            next_param_feat_id: self.next_param_feat_id,
            replaying: false,
            undo_stack: Vec::new(),
            redo_stack: Vec::new(),
            undo_ops: Vec::new(),
            redo_ops: Vec::new(),
            last_message: String::new(),
            last_ms: 0.0,
        }
    }

    pub(crate) fn push_undo(&mut self) {
        if self.replaying {
            return;
        }
        self.undo_stack.push(self.take_snapshot());
        self.fresh_undo = true;
        self.undo_ops.push(HistoryOp {
            op: "edit".into(),
            label: "Edit".into(),
        });
        if self.undo_stack.len() > 32 {
            self.undo_stack.remove(0);
            if !self.undo_ops.is_empty() {
                self.undo_ops.remove(0);
            }
        }
        self.redo_stack.clear();
        self.redo_ops.clear();
    }

    fn next_color(&self) -> [f32; 3] {
        let last = self.numbered.last().map_or(self.next_id, |id| id + 1);
        PALETTE[(last as usize) % PALETTE.len()]
    }

    pub(crate) fn add_body(&mut self, name: impl Into<String>, kind: BodyKind) -> u64 {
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
            material: PbrMaterialPreset::Default,
            kind,
            cache,
            inside: None,
        });
        id
    }

    /// Loads one of the curated interactive kernel showcase scenes.
    pub fn load_preset(&mut self, preset: &str) -> Result<String, String> {
        let t0 = Instant::now();
        self.push_undo();
        self.bodies.clear();
        self.next_feature = 10;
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
            "surface_tools" => {
                for (name, kind) in crate::surface_tools::sample_scene() {
                    self.add_body(name, kind);
                }
                self.last_message = "Loaded Surface Tools (try Blend & Fill on the Surface tab)".into();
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
            "surfacing" => {
                // Studio Surfacing Showcase: 3D Curves ready to Loft + Adaptive xNURBS Dome + Setback Corner Blend
                let c0 = make_spline_curve(Axis3::world(DVec3::new(-4.5, -2.0, 0.0)), 4.0, 0.6);
                let c1 = make_spline_curve(Axis3::world(DVec3::new(-4.5, 0.0, 1.3)), 3.2, 1.15);
                let c2 = make_spline_curve(Axis3::world(DVec3::new(-4.5, 2.0, 0.3)), 4.0, 0.45);
                self.add_body("Section Curve A", BodyKind::Curve3D { curve: c0, closed: false });
                self.add_body("Section Curve B", BodyKind::Curve3D { curve: c1, closed: false });
                self.add_body("Section Curve C", BodyKind::Curve3D { curve: c2, closed: false });

                if let Ok(sb) = create_box_corner_setback_blend(DVec3::new(3.2, 1.4, 2.2), 2.8, 0.55, 1.05) {
                    self.add_body(
                        "6-Sided Setback Corner Blend",
                        BodyKind::MultiSided {
                            patch: sb.vertex_cap,
                            continuity: "G2".into(),
                            fillets: sb.edge_fillets.to_vec(),
                        },
                    );
                }
                if let Ok(xn) = build_adaptive_xnurbs_patch(DVec3::new(0.0, -3.4, 0.4), "G2", 0.55, 0.5) {
                    self.add_body(
                        "Adaptive xNURBS G2 Dome",
                        BodyKind::NurbsGroup {
                            surfaces: vec![xn.surface],
                            extra_mesh: None,
                        },
                    );
                }
                self.last_message =
                    "Loaded Studio Surfacing Scene — Shift-select curves & press L (Loft), or press 1 + G to drag CVs!".into();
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
        self.feature_seed_bodies = self.bodies.clone();
        self.feature_seed_next_id = self.next_id;
        self.numbered.clear();
        self.features.clear();
        self.rollback_limit = None;
        self.next_param_feat_id = 1;
        self.last_ms = t0.elapsed().as_secs_f64() * 1000.0;
        Ok(self.last_message.clone())
    }

    /// Executes a JSON direct-modeling command from the Aether Studio frontend and records
    /// it into the live Parametric Feature Tree with captured Persistent Topological Naming refs.
    /// Gives a feature a new command and rebuilds everything after it.
    pub fn change_feature(&mut self, id: u64, json: &str, formulas: &FormulaSheetState) -> Result<String, String> {
        let idx = self.features.iter().position(|f| f.id == id).ok_or("This step is no longer in the history")?;
        let broken = |doc: &Self| doc.features.iter().filter(|f| f.status.is_error()).count();
        let before = broken(self);
        let op = json_str(json, "op", "");
        let mut recipe = FeatureRecipe::from_command_json(&op, json);
        if let (
            FeatureRecipe::ExtrudeCurve { dir: new @ None, .. },
            FeatureRecipe::ExtrudeCurve { dir: old, .. },
        ) = (&mut recipe, &self.features[idx].recipe)
        {
            *new = *old;
        }
        let last = self.features[..self.rollback_limit.unwrap_or(usize::MAX).min(self.features.len())].last();
        if let (FeatureRecipe::RawCommand { json: new, .. }, Some(last)) = (&mut recipe, last.map(|f| f.id)) {
            crate::links::keep_what_followed(new, &self.features[idx], last);
        }
        self.features[idx].recipe = recipe;
        self.features[idx].op = op;
        self.rebuild_features(formulas);
        match &self.features[idx].status {
            FeatureStatus::Error(e) => return Err(e.clone()),
            FeatureStatus::RolledBack => return Err("This step is behind the rollback bar".into()),
            _ => {}
        }
        let (later, lost) = (self.features.len() - idx - 1, broken(self).saturating_sub(before));
        Ok(match (later, lost) {
            (0, _) => format!("Updated step {}", idx + 1),
            (_, 0) => format!("Updated step {} and {later} after it", idx + 1),
            _ => format!("Updated step {}, but {lost} after it no longer work", idx + 1),
        })
    }

    /// A copy that can do everything but undo.
    pub(crate) fn without_history(&self) -> Self {
        Self {
            custom_assets: Vec::new(),
            feature_seed_bodies: self.feature_seed_bodies.clone(),
            features: self.features.clone(),
            rollback_limit: self.rollback_limit,
            ..self.with_only(&self.bodies.iter().map(|b| b.id).collect::<Vec<_>>())
        }
    }

    pub fn execute_command(&mut self, json: &str) -> Result<String, String> {
        let op = json_str(json, "op", "");
        let pre_capture = if !self.replaying
            && !matches!(op.as_str(), "undo" | "redo" | "preset")
            && is_recordable_feature_op(&op)
        {
            let mut recipe = FeatureRecipe::from_command_json(&op, json);
            if let FeatureRecipe::ExtrudeCurve { body_id, dir: dir @ None, .. } = &mut recipe
                && let Some(b) = self.bodies.iter().find(|b| b.id == *body_id)
                && let BodyKind::Curve3D { curve, closed: false } = &b.kind
            {
                *dir = Some(natural_extrude_dir(curve));
            }
            let (fr, er) = self.capture_recipe_tnp_refs(&recipe);
            Some((recipe, fr, er))
        } else {
            None
        };
        self.numbered.clear();
        self.fresh_undo = false;
        self.absorbed.clear();
        let before = self.bodies.iter().map(|b| b.id).collect();
        let msg = self.execute_command_inner(json)?;
        self.settle_inside(json, &before);
        if !self.replaying && !matches!(op.as_str(), "undo" | "redo" | "preset") {
            let short_lbl: String = msg.chars().take(46).collect();
            self.stamp_last_op(&op, short_lbl.clone());
            if let Some((recipe, fr, er)) = pre_capture {
                self.record_parametric_feature_with_refs(&op, short_lbl, recipe, fr, er);
            }
        }
        self.numbered.clear();
        Ok(msg)
    }

    pub(crate) fn execute_command_inner(&mut self, json: &str) -> Result<String, String> {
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
                let hist = self.undo_ops.pop().unwrap_or(HistoryOp {
                    op: "edit".into(),
                    label: "Edit".into(),
                });
                let cur = self.swap_snapshot(prev);
                self.redo_stack.push(cur);
                self.redo_ops.push(hist);
                "Undo applied".into()
            }
            "redo" => {
                let Some(next) = self.redo_stack.pop() else {
                    return Err("Nothing to redo".into());
                };
                let hist = self.redo_ops.pop().unwrap_or(HistoryOp {
                    op: "edit".into(),
                    label: "Edit".into(),
                });
                let cur = self.swap_snapshot(next);
                self.undo_stack.push(cur);
                self.undo_ops.push(hist);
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
                let mode = json_str(json, "mode", "asymmetric");
                let beta1_raw = json_f64(json, "beta1", 0.0);
                let beta1 = if mode == "collinear" {
                    Some(1.0)
                } else if beta1_raw > 0.05 {
                    Some(beta1_raw.clamp(0.25, 2.5))
                } else {
                    None
                };
                let idx = self.find_idx(id)?;
                self.push_undo();
                if let BodyKind::BezierGroup { patches, continuity } = &mut self.bodies[idx].kind {
                    if patches.len() < 2 {
                        return Err("Class-A alignment requires a 2-patch seam body".into());
                    }
                    if mode == "symmetric" && cont != "RAW" {
                        // Symmetric Edge Align: blend shared seam curve to midpoint before enforcing continuity on both sides
                        let dv = patches[0].deg_v().min(patches[1].deg_v());
                        let du0 = patches[0].deg_u();
                        for j in 0..=dv {
                            let mid = (patches[0].cp(du0, j) + patches[1].cp(0, j)) * 0.5;
                            *patches[0].cp_mut(du0, j) = mid;
                            *patches[1].cp_mut(0, j) = mid;
                        }
                    }
                    let aligned = align_pair_with_opts(&patches[0], &patches[1], &cont, fair, beta1);
                    let rep = measure_surface_seam(&patches[0], EdgeSide::U1, &aligned, EdgeSide::U0, false, 40);
                    patches[1] = aligned;
                    *continuity = cont.clone();
                    self.bodies[idx].cache = build_display_cache(&self.bodies[idx].kind);
                    format!(
                        "Aligned Class-A seam #{id} ({mode}, {cont}: G1={:.2e}°, G2={:.2e})",
                        rep.max_normal_angle_deg, rep.max_cross_curvature_diff
                    )
                } else {
                    return Err("Selected body is not a Class-A patch pair".into());
                }
            }
            "fair_class_a" => {
                let id = json_u64(json, "id", 0);
                let lock_rows = json_usize(json, "lock_rows", 3).min(4);
                let reg = json_f64(json, "reg", 1e-10).clamp(1e-12, 1.0);
                let idx = self.find_idx(id)?;
                self.push_undo();
                if let BodyKind::BezierGroup { patches, .. } = &mut self.bodies[idx].kind {
                    let mask = FairingLockMask::all_boundaries(lock_rows);
                    let mut e_before = 0.0_f64;
                    let mut e_after = 0.0_f64;
                    let mut total_free = 0usize;
                    let mut new_patches = Vec::with_capacity(patches.len());
                    for p in patches.iter() {
                        match fair_bezier_surface(p, mask, reg) {
                            Ok(res) => {
                                e_before += res.energy_before;
                                e_after += res.energy_after;
                                total_free += res.free_cv_count;
                                new_patches.push(res.surface);
                            }
                            Err(e) => {
                                self.undo_stack.pop();
                                self.undo_ops.pop();
                                return Err(format!("Thin-plate fairing failed: {e}"));
                            }
                        }
                    }
                    *patches = new_patches;
                    self.bodies[idx].cache = build_display_cache(&self.bodies[idx].kind);
                    let drop_pct = if e_before > 1e-12 {
                        ((e_before - e_after) / e_before) * 100.0
                    } else {
                        0.0
                    };
                    format!(
                        "Faired Class-A #{id} (lock={lock_rows} rows, {total_free} free CVs · E: {e_before:.3} -> {e_after:.3}, -{drop_pct:.1}%)"
                    )
                } else {
                    self.undo_stack.pop();
                    self.undo_ops.pop();
                    return Err("Select a Class-A Bézier surface (or Promote NURBS -> Class-A first)".into());
                }
            }
            "elevate_class_a" => {
                let id = json_u64(json, "id", 0);
                let target_u = json_usize(json, "deg_u", 0);
                let target_v = json_usize(json, "deg_v", 0);
                let add_u = json_usize(json, "add_u", 0);
                let add_v = json_usize(json, "add_v", 0);
                let idx = self.find_idx(id)?;
                self.push_undo();
                if let BodyKind::BezierGroup { patches, .. } = &mut self.bodies[idx].kind {
                    let mut out = Vec::with_capacity(patches.len());
                    let mut final_du = 0usize;
                    let mut final_dv = 0usize;
                    for p in patches.iter() {
                        let du = if target_u > 0 {
                            target_u.max(p.deg_u()).min(9)
                        } else {
                            (p.deg_u() + add_u).min(9)
                        };
                        let dv = if target_v > 0 {
                            target_v.max(p.deg_v()).min(9)
                        } else {
                            (p.deg_v() + add_v).min(9)
                        };
                        match p.elevate_to(du, dv) {
                            Ok(ep) => {
                                final_du = ep.deg_u();
                                final_dv = ep.deg_v();
                                out.push(ep);
                            }
                            Err(e) => {
                                self.undo_stack.pop();
                                self.undo_ops.pop();
                                return Err(format!("Degree elevation failed: {e}"));
                            }
                        }
                    }
                    *patches = out;
                    self.bodies[idx].cache = build_display_cache(&self.bodies[idx].kind);
                    format!("Elevated Class-A #{id} -> single-span Deg {final_du}×{final_dv}")
                } else {
                    self.undo_stack.pop();
                    self.undo_ops.pop();
                    return Err("Select a Class-A Bézier surface to elevate degree".into());
                }
            }
            "promote_to_class_a" => {
                let id = json_u64(json, "id", 0);
                let deg_u = json_usize(json, "deg_u", 5).clamp(2, 9);
                let deg_v = json_usize(json, "deg_v", 5).clamp(2, 9);
                let idx = self.find_idx(id)?;
                self.push_undo();
                let promoted: Result<Vec<BezierSurface>, String> = match &self.bodies[idx].kind {
                    BodyKind::NurbsGroup { surfaces, .. } => {
                        if surfaces.is_empty() {
                            Err("NURBS surface body is empty".into())
                        } else {
                            surfaces
                                .iter()
                                .map(|s| {
                                    nurbs_to_single_span_bezier(s, deg_u, deg_v)
                                        .map_err(|e| format!("Promotion failed: {e}"))
                                })
                                .collect()
                        }
                    }
                    BodyKind::BezierGroup { patches, .. } => patches
                        .iter()
                        .map(|p| {
                            p.elevate_to(deg_u.max(p.deg_u()), deg_v.max(p.deg_v()))
                                .map_err(|e| format!("Elevation failed: {e}"))
                        })
                        .collect(),
                    _ => Err("Select a NURBS or Class-A surface sheet to promote".into()),
                };
                match promoted {
                    Ok(patches) => {
                        let np = patches.len();
                        let du = patches[0].deg_u();
                        let dv = patches[0].deg_v();
                        self.bodies[idx].kind = BodyKind::BezierGroup {
                            patches,
                            continuity: "G2".into(),
                        };
                        self.bodies[idx].cache = build_display_cache(&self.bodies[idx].kind);
                        format!("Promoted #{id} -> Class-A Single-Span Bézier ({np} patch(es), Deg {du}×{dv})")
                    }
                    Err(e) => {
                        self.undo_stack.pop();
                        self.undo_ops.pop();
                        return Err(e);
                    }
                }
            }
            "match_class_a_pair" => {
                let target_id = json_u64(json, "target_id", 0);
                let slave_id = json_u64(json, "slave_id", 0);
                let cont_str = json_str(json, "continuity", "G2");
                let level = match cont_str.as_str() {
                    "G0" => Continuity::G0,
                    "G1" => Continuity::G1,
                    "G3" => Continuity::G3,
                    _ => Continuity::G2,
                };
                let beta1_raw = json_f64(json, "beta1", 0.0);
                let beta2 = json_f64(json, "beta2", 0.0).clamp(-2.0, 2.0);
                let beta3 = json_f64(json, "beta3", 0.0).clamp(-2.0, 2.0);
                let fair_interior = json_bool(json, "fair", true);
                let lock_opposite_edge = json_bool(json, "lock_opposite", true);

                let ti = self.find_idx(target_id)?;
                let si = self.find_idx(slave_id)?;
                if ti == si {
                    return Err("Select two distinct surface bodies to match across bodies".into());
                }

                // Extract target & slave Class-A Bezier patches (auto-promoting NURBS sheets cleanly)
                let target_patches: Vec<BezierSurface> = match &self.bodies[ti].kind {
                    BodyKind::BezierGroup { patches, .. } if !patches.is_empty() => patches.clone(),
                    BodyKind::NurbsGroup { surfaces, .. } if !surfaces.is_empty() => surfaces
                        .iter()
                        .map(|s| nurbs_to_single_span_bezier(s, 5, 5).map_err(|e| format!("{e}")))
                        .collect::<Result<Vec<_>, _>>()?,
                    _ => return Err("Target body must be a Class-A Bézier or NURBS surface".into()),
                };
                let mut slave_patches: Vec<BezierSurface> = match &self.bodies[si].kind {
                    BodyKind::BezierGroup { patches, .. } if !patches.is_empty() => patches.clone(),
                    BodyKind::NurbsGroup { surfaces, .. } if !surfaces.is_empty() => surfaces
                        .iter()
                        .map(|s| {
                            nurbs_to_single_span_bezier(
                                s,
                                level.recommended_class_a_degree().max(5),
                                5,
                            )
                            .map_err(|e| format!("{e}"))
                        })
                        .collect::<Result<Vec<_>, _>>()?,
                    _ => return Err("Slave body must be a Class-A Bézier or NURBS surface".into()),
                };

                // Auto-detect closest patch pair & boundary edges across Target <-> Slave
                let mut best = (0usize, 0usize, EdgeSide::U1, EdgeSide::U0, false, f64::INFINITY);
                for (pi, tp) in target_patches.iter().enumerate() {
                    for (pj, sp) in slave_patches.iter().enumerate() {
                        let (ea, eb, flip, gap) = detect_closest_surface_seam(tp, sp);
                        if gap < best.5 {
                            best = (pi, pj, ea, eb, flip, gap);
                        }
                    }
                }
                let (pi, pj, ea, eb, flip, _) = best;
                let opts = SurfaceAlignOptions {
                    auto_elevate: true,
                    flip_seam_dir: flip,
                    beta1: if beta1_raw > 0.05 { Some(beta1_raw.clamp(0.25, 2.5)) } else { None },
                    beta2,
                    beta3,
                    fair_interior,
                    lock_opposite_edge,
                };
                let aligned = align_bezier_surface(
                    &target_patches[pi],
                    ea,
                    &slave_patches[pj],
                    eb,
                    level,
                    opts,
                )
                .map_err(|e| format!("Surface match failed: {e}"))?;
                let rep = measure_parametric_seam(&target_patches[pi], ea, &aligned, eb, flip, 36);

                self.push_undo();
                slave_patches[pj] = aligned;
                self.bodies[si].kind = BodyKind::BezierGroup {
                    patches: slave_patches,
                    continuity: cont_str.clone(),
                };
                self.bodies[si].cache = build_display_cache(&self.bodies[si].kind);
                format!(
                    "Matched #{slave_id} ({eb:?}) -> #{target_id} ({ea:?}) at {cont_str}: gap={:.2e}, G1={:.2e}°, G2={:.2e}",
                    rep.summary.max_position_gap,
                    rep.summary.max_normal_angle_deg,
                    rep.summary.max_normal_curvature_diff
                )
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
                let face_indices_arr = json_usize_array(json, "face_indices");
                let face_index = json_usize(json, "face_index", 1);
                let thickness = json_f64(json, "thickness", 0.30).clamp(0.05, 2.0);
                let idx = self.find_idx(id)?;
                let feat = self.alloc_feature();
                let (mut brep_new, solid_id) = promote_body_to_brep(&self.bodies[idx].kind, feat)?;
                let faces = brep_new
                    .solids
                    .get(solid_id)
                    .ok_or("Solid missing")?
                    .faces
                    .clone();
                let target_face_indices: Vec<usize> = if !face_indices_arr.is_empty() {
                    face_indices_arr
                } else {
                    vec![face_index]
                };
                let mut open_tags = Vec::new();
                for fi in &target_face_indices {
                    let f_idx = (*fi).min(faces.len().saturating_sub(1));
                    if let Some(f) = brep_new.faces.get(faces[f_idx]) {
                        open_tags.push(f.tag);
                    }
                }
                let shelled = shell_brep_solid(&mut brep_new, solid_id, &open_tags, thickness, feat)
                    .map_err(|e| format!("Shell failed: {e:?}"))?;
                let rep = brep_new.validate_solid(shelled);
                self.push_undo();
                self.bodies[idx].kind = BodyKind::SolidBRep {
                    brep: brep_new,
                    solid: shelled,
                };
                self.bodies[idx].cache = build_display_cache(&self.bodies[idx].kind);
                format!(
                    "Shelled #{id} ({} open face(s), t={thickness:.2}) -> {} faces, χ={}, closed={}",
                    open_tags.len(), rep.face_count, rep.euler_characteristic, rep.is_closed_manifold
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
                let f0 = self.alloc_feature();
                let f1 = self.alloc_feature();
                let f2 = self.alloc_feature();
                let (mut brep_new, solid_id) = promote_body_to_brep(&self.bodies[idx].kind, f0)?;
                let new_solid = push_pull_brep_face(&mut brep_new, solid_id, face_index, dist, f1, f2)?;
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
            "draft_face" => {
                let id = json_u64(json, "id", 0);
                let face_index = json_usize(json, "face_index", 2);
                let angle_deg = json_f64(json, "angle_deg", 6.0).clamp(-45.0, 45.0);
                let pull_axis = json_str(json, "axis", "z");
                let pull_dir = match pull_axis.as_str() {
                    "x" | "X" => DVec3::X,
                    "y" | "Y" => DVec3::Y,
                    _ => DVec3::Z,
                };
                let idx = self.find_idx(id)?;
                let f0 = self.alloc_feature();
                let f1 = self.alloc_feature();
                let (mut brep_new, solid_id) = promote_body_to_brep(&self.bodies[idx].kind, f0)?;
                let faces = brep_new
                    .solids
                    .get(solid_id)
                    .ok_or("Solid missing")?
                    .faces
                    .clone();
                if face_index >= faces.len() {
                    return Err(format!("Face index {face_index} out of range (0..{})", faces.len()));
                }
                let drafted = draft_brep_face(
                    &mut brep_new,
                    solid_id,
                    faces[face_index],
                    pull_dir,
                    angle_deg,
                    f1,
                )
                .map_err(|e| format!("Draft Face failed: {e:?}"))?;
                let rep = brep_new.validate_solid(drafted);
                self.push_undo();
                self.bodies[idx].kind = BodyKind::SolidBRep {
                    brep: brep_new,
                    solid: drafted,
                };
                self.bodies[idx].cache = build_display_cache(&self.bodies[idx].kind);
                format!(
                    "Drafted Face #{face_index} on #{id} by {angle_deg:+.1}° (pull {}) -> {} faces, χ={}, closed={}",
                    pull_axis.to_uppercase(),
                    rep.face_count,
                    rep.euler_characteristic,
                    rep.is_closed_manifold
                )
            }
            "hole_wizard" => {
                let id = json_u64(json, "id", 0);
                let face_index = json_usize(json, "face_index", 1);
                let hole_type = json_str(json, "hole_type", "simple");
                let diameter = json_f64(json, "diameter", 0.60).clamp(0.08, 20.0);
                let depth = json_f64(json, "depth", 1.40).clamp(0.05, 50.0);
                let through_all = json_bool(json, "through_all", false);
                let cbore_diameter = json_f64(json, "cbore_diameter", 1.05).clamp(0.12, 24.0);
                let cbore_depth = json_f64(json, "cbore_depth", 0.35).clamp(0.03, 20.0);
                let csink_diameter = json_f64(json, "csink_diameter", 1.10).clamp(0.12, 24.0);
                let csink_angle_deg = json_f64(json, "csink_angle_deg", 90.0).clamp(30.0, 150.0);
                let offset_u = json_f64(json, "offset_u", 0.0);
                let offset_v = json_f64(json, "offset_v", 0.0);

                let idx = self.find_idx(id)?;
                let f0 = self.alloc_feature();
                let f1 = self.alloc_feature();
                let f2 = self.alloc_feature();
                let (mut brep_new, cur_solid) = promote_body_to_brep(&self.bodies[idx].kind, f0)?;
                let faces = brep_new
                    .solids
                    .get(cur_solid)
                    .ok_or("Solid missing")?
                    .faces
                    .clone();
                if faces.is_empty() {
                    return Err("Target solid has no planar faces for Hole Wizard".into());
                }
                let f_idx = face_index.min(faces.len().saturating_sub(1));
                let fid = faces[f_idx];
                let face = brep_new.faces.get(fid).ok_or("Face missing")?.clone();
                let n = face.normal.normalize();
                let centroid = brep_new.face_centroid(fid);
                let ref_v = if n.x.abs() < 0.9 { DVec3::X } else { DVec3::Y };
                let u_ax = ref_v.cross(n).normalize();
                let v_ax = n.cross(u_ax);
                let hole_origin = centroid + u_ax * offset_u + v_ax * offset_v;
                let drill_dir = -n;

                let eff_depth = if through_all {
                    let mut max_proj = 0.25_f64;
                    for &sfid in &faces {
                        if let Some(sf) = brep_new.faces.get(sfid) {
                            for &vid in &sf.vertices {
                                if let Some(v) = brep_new.vertices.get(vid) {
                                    let p = (v.point - hole_origin).dot(drill_dir);
                                    if p > max_proj {
                                        max_proj = p;
                                    }
                                }
                            }
                        }
                    }
                    max_proj + 0.14
                } else {
                    depth
                };

                let r_bore = (diameter * 0.5).max(0.04);
                let z_top = -0.05;
                let profile_rz: Vec<DVec2> = match hole_type.as_str() {
                    "counterbore" => {
                        let r_cb = (cbore_diameter * 0.5).max(r_bore + 0.04);
                        let d_cb = cbore_depth.clamp(0.03, (eff_depth - 0.03).max(0.04));
                        vec![
                            DVec2::new(0.0, z_top),
                            DVec2::new(r_cb, z_top),
                            DVec2::new(r_cb, d_cb),
                            DVec2::new(r_bore, d_cb),
                            DVec2::new(r_bore, eff_depth),
                            DVec2::new(0.0, eff_depth),
                        ]
                    }
                    "countersink" => {
                        let r_cs = (csink_diameter * 0.5).max(r_bore + 0.04);
                        let half_rad = (csink_angle_deg * 0.5).to_radians();
                        let d_cone = ((r_cs - r_bore) / half_rad.tan())
                            .clamp(0.02, (eff_depth - 0.03).max(0.03));
                        vec![
                            DVec2::new(0.0, z_top),
                            DVec2::new(r_cs, z_top),
                            DVec2::new(r_cs, 0.0),
                            DVec2::new(r_bore, d_cone),
                            DVec2::new(r_bore, eff_depth),
                            DVec2::new(0.0, eff_depth),
                        ]
                    }
                    _ => vec![
                        DVec2::new(0.0, z_top),
                        DVec2::new(r_bore, z_top),
                        DVec2::new(r_bore, eff_depth),
                        DVec2::new(0.0, eff_depth),
                    ],
                };

                let y_drill = drill_dir.cross(u_ax).normalize();
                let axis_frame = Axis3 {
                    origin: hole_origin,
                    x_axis: u_ax,
                    y_axis: y_drill,
                    z_axis: drill_dir,
                };
                let tool_solid =
                    revolve_profile_brep(&mut brep_new, &profile_rz, axis_frame, TAU, 24, f1)
                        .map_err(|e| format!("Hole tool revolve failed: {e:?}"))?;
                let new_solid = boolean_op(
                    &mut brep_new,
                    cur_solid,
                    tool_solid,
                    BooleanOp::Difference,
                    f2,
                )
                .ok_or("Hole cut failed (check hole size vs target solid)")?;
                let rep = brep_new.validate_solid(new_solid);
                self.push_undo();
                self.bodies[idx].kind = BodyKind::SolidBRep {
                    brep: brep_new,
                    solid: new_solid,
                };
                self.bodies[idx].cache = build_display_cache(&self.bodies[idx].kind);
                let kind_lbl = match hole_type.as_str() {
                    "counterbore" => format!("Counterbore Ø{diameter:.2}/{cbore_diameter:.2}"),
                    "countersink" => format!("Countersink Ø{diameter:.2}/{csink_diameter:.2} {csink_angle_deg:.0}°"),
                    _ => format!("Simple Hole Ø{diameter:.2}"),
                };
                let depth_lbl = if through_all {
                    "Thru-All".to_string()
                } else {
                    format!("d={depth:.2}")
                };
                format!(
                    "{kind_lbl} ({depth_lbl}) on #{id} F#{f_idx} -> {} faces, χ={}, closed={}",
                    rep.face_count, rep.euler_characteristic, rep.is_closed_manifold
                )
            }
            "chamfer_edges" => {
                let id = json_u64(json, "id", 0);
                let edges = json_usize_array(json, "edges");
                let distance = json_f64(json, "distance", 0.30).clamp(0.02, 5.0);
                let d1 = json_f64(json, "d1", distance).clamp(0.02, 5.0);
                let d2 = json_f64(json, "d2", distance).clamp(0.02, 5.0);
                if edges.is_empty() {
                    return Err("Select one or more sharp edges to chamfer".into());
                }
                let idx = self.find_idx(id)?;
                let f0 = self.alloc_feature();
                let feat = self.alloc_feature();
                let (mut brep_new, solid_id) = promote_body_to_brep(&self.bodies[idx].kind, f0)?;
                let res = chamfer_brep_edges_asymmetric(&mut brep_new, solid_id, &edges, d1, d2, feat)
                    .map_err(|e| format!("Chamfer failed: {e}"))?;
                self.push_undo();
                self.bodies[idx].kind = BodyKind::SolidBRep {
                    brep: brep_new,
                    solid: res.solid,
                };
                self.bodies[idx].cache = build_display_cache(&self.bodies[idx].kind);
                if (d1 - d2).abs() > 1e-4 {
                    format!(
                        "Asymmetric Chamfer on {} edge(s) of #{id} ({d1:.2}×{d2:.2}) -> {} faces, χ={}, closed={}",
                        res.applied_edges,
                        res.manifold.face_count,
                        res.manifold.euler_characteristic,
                        res.manifold.is_closed_manifold
                    )
                } else {
                    format!(
                        "Chamfered {} edge(s) on #{id} (d={d1:.2}) -> {} faces, χ={}, closed={}",
                        res.applied_edges,
                        res.manifold.face_count,
                        res.manifold.euler_characteristic,
                        res.manifold.is_closed_manifold
                    )
                }
            }
            "fillet_edges" => {
                let id = json_u64(json, "id", 0);
                let edges = json_usize_array(json, "edges");
                let radius = json_f64(json, "radius", 0.30).clamp(0.02, 5.0);
                let radius_end = json_find_val(json, "radius_end")
                    .map(|_| json_f64(json, "radius_end", radius).clamp(0.02, 5.0));
                let segments = json_usize(json, "segments", 8).clamp(6, 24);
                if edges.is_empty() {
                    return Err("Select one or more sharp edges to fillet".into());
                }
                let idx = self.find_idx(id)?;
                let f0 = self.alloc_feature();
                let feat = self.alloc_feature();
                let (mut brep_new, solid_id) = promote_body_to_brep(&self.bodies[idx].kind, f0)?;
                let is_var = radius_end.is_some_and(|r1| (r1 - radius).abs() > 1e-4);
                let res = if let Some(r1) = radius_end
                    && is_var
                {
                    fillet_brep_edges_variable(
                        &mut brep_new,
                        solid_id,
                        &edges,
                        FilletRadius::Variable { start: radius, end: r1 },
                        segments,
                        feat,
                    )
                    .map_err(|e| format!("Variable Fillet failed: {e}"))?
                } else {
                    fillet_brep_edges(&mut brep_new, solid_id, &edges, radius, segments, feat)
                        .map_err(|e| format!("Fillet failed: {e}"))?
                };
                self.push_undo();
                self.bodies[idx].kind = BodyKind::SolidBRep {
                    brep: brep_new,
                    solid: res.solid,
                };
                self.bodies[idx].cache = build_display_cache(&self.bodies[idx].kind);
                if let Some(r1) = radius_end
                    && is_var
                {
                    format!(
                        "Variable Fillet on {} edge(s) of #{id} (R={radius:.2}→{r1:.2}, {segments} segs) -> {} faces, χ={}, closed={}",
                        res.applied_edges,
                        res.manifold.face_count,
                        res.manifold.euler_characteristic,
                        res.manifold.is_closed_manifold
                    )
                } else {
                    format!(
                        "Filleted {} edge(s) on #{id} (R={radius:.2}, {} segs) -> {} faces, χ={}, closed={}",
                        res.applied_edges,
                        segments,
                        res.manifold.face_count,
                        res.manifold.euler_characteristic,
                        res.manifold.is_closed_manifold
                    )
                }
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
                let f0 = self.alloc_feature();
                let f1 = self.alloc_feature();
                let f2 = self.alloc_feature();
                let (mut brep_new, solid_id) = promote_body_to_brep(&self.bodies[idx].kind, f0)?;
                let new_solid = sketch_on_brep_face(
                    &mut brep_new,
                    solid_id,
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
            "convert_to_brep" => {
                let ids = target_ids_from_json(json);
                if ids.is_empty() {
                    return Err("Select one or more bodies to convert to editable B-Rep solid".into());
                }
                let mut converted = 0usize;
                self.push_undo();
                for id in &ids {
                    let idx = match self.find_idx(*id) {
                        Ok(i) => i,
                        Err(_) => continue,
                    };
                    if matches!(self.bodies[idx].kind, BodyKind::SolidBRep { .. }) {
                        continue;
                    }
                    let feat = self.alloc_feature();
                    match promote_body_to_brep(&self.bodies[idx].kind, feat) {
                        Ok((brep, solid)) => {
                            self.bodies[idx].kind = BodyKind::SolidBRep { brep, solid };
                            self.bodies[idx].cache = build_display_cache(&self.bodies[idx].kind);
                            converted += 1;
                        }
                        Err(e) => {
                            if converted == 0 {
                                self.undo_stack.pop();
                                self.undo_ops.pop();
                                return Err(e);
                            }
                        }
                    }
                }
                if converted == 0 {
                    self.undo_stack.pop();
                    self.undo_ops.pop();
                    return Err("Selected body is already an editable B-Rep solid".into());
                }
                format!("Converted {converted} body(s) to editable smooth-grouped B-Rep solid (Fillet/Shell/Cut/Boolean ready)")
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
                for idx in self.with_inside(indices) {
                    translate_body_kind(&mut self.bodies[idx].kind, delta);
                    self.bodies[idx].carry(|p| p + delta);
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
                let middle = pivot_sum / (indices.len() as f64);
                let pivot = DVec3::new(
                    json_f64(json, "px", middle.x),
                    json_f64(json, "py", middle.y),
                    json_f64(json, "pz", middle.z),
                );
                self.push_undo();
                for idx in self.with_inside(indices) {
                    rotate_body_kind(&mut self.bodies[idx].kind, pivot, axis, deg.to_radians());
                    self.bodies[idx].carry(|p| rot_pt(p, pivot, axis, deg.to_radians()));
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
                let middle = pivot_sum / (indices.len() as f64);
                let pivot = DVec3::new(
                    json_f64(json, "px", middle.x),
                    json_f64(json, "py", middle.y),
                    json_f64(json, "pz", middle.z),
                );
                self.push_undo();
                for idx in self.with_inside(indices) {
                    scale_body_kind(&mut self.bodies[idx].kind, pivot, factor);
                    self.bodies[idx].carry(|p| scale_pt(p, pivot, factor));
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
                    cloned.inside = None;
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
                    .filter(|b| !ids.contains(&b.id) && b.inside.is_none())
                    .all(|b| !b.visible);
                self.push_undo();
                if others_already_hidden {
                    for b in &mut self.bodies {
                        b.visible = true;
                    }
                    "Exited Isolate mode — all bodies visible".into()
                } else {
                    for b in &mut self.bodies {
                        b.visible = b.inside.is_some() || ids.contains(&b.id);
                    }
                    format!("Isolated {} body(s) (press . again to restore all)", ids.len())
                }
            }
            "rename" => {
                let id = json_u64(json, "id", 0);
                let name = json_str(json, "name", "Body").trim().to_string();
                let name = if name.is_empty() { "Body".to_string() } else { name };
                let idx = self.find_idx(id)?;
                self.push_undo();
                self.bodies[idx].name = name.clone();
                format!("Renamed #{id} -> {name}")
            }
            "set_color" => {
                let id = json_u64(json, "id", 0);
                let r = json_f64(json, "r", 0.54).clamp(0.05, 1.0) as f32;
                let g = json_f64(json, "g", 0.62).clamp(0.05, 1.0) as f32;
                let b = json_f64(json, "b", 0.72).clamp(0.05, 1.0) as f32;
                let idx = self.find_idx(id)?;
                self.push_undo();
                self.bodies[idx].color = [r, g, b];
                format!("Updated appearance color of '{}'", self.bodies[idx].name)
            }
            "set_material" => {
                let mut ids = json_u64_array(json, "ids");
                if ids.is_empty() {
                    let single = json_u64(json, "id", 0);
                    if single != 0 {
                        ids.push(single);
                    }
                }
                if ids.is_empty() {
                    return Err("set_material requires 'id' or 'ids'".into());
                }
                let mat_key = json_str(json, "material", "");
                let preset = if !mat_key.is_empty() {
                    PbrMaterialPreset::from_key(&mat_key)
                        .ok_or_else(|| format!("Unknown PBR material preset '{mat_key}'"))?
                } else {
                    PbrMaterialPreset::from_id(json_u64(json, "material_id", 0) as u8)
                };
                let keep_color = json_bool(json, "keep_color", false);
                let mut indices = Vec::with_capacity(ids.len());
                for id in &ids {
                    indices.push(self.find_idx(*id)?);
                }
                self.push_undo();
                for idx in &indices {
                    self.bodies[*idx].material = preset;
                    if !keep_color
                        && let Some(rgb) = preset.default_rgb()
                    {
                        self.bodies[*idx].color = rgb;
                    }
                }
                if indices.len() == 1 {
                    format!(
                        "Applied PBR material '{}' to '{}'",
                        preset.label(),
                        self.bodies[indices[0]].name
                    )
                } else {
                    format!(
                        "Applied PBR material '{}' to {} bodies",
                        preset.label(),
                        indices.len()
                    )
                }
            }
            // ======================== Phase 2: First-Class 3D Curves & Direct Modeling ========================
            "create_curve" => {
                let kind = json_str(json, "kind", "spline");
                let frame = cplane_frame_from_json(json);
                let failed = |e| format!("Create Curve failed: {e:?}");
                let size = |key: &str, default: f64| json_f64(json, key, default).clamp(1e-3, 1e4);
                let points = json_points(json, "points3");
                let (curve, closed, label) = match kind.as_str() {
                    "circle" => {
                        let r = size("r", 1.6);
                        (make_exact_circle_curve(frame, r), true, format!("Circle R{r:.2}"))
                    }
                    "rect" | "rectangle" => {
                        let w = size("w", 3.6);
                        let h = size("h", 2.4);
                        let corner = json_f64(json, "corner", 0.0).clamp(0.0, 0.5 * w.min(h));
                        let c = NurbsCurve::rectangle(frame, w, h, corner).map_err(failed)?;
                        (c, true, format!("Rect {w:.1}×{h:.1}"))
                    }
                    "polygon" => {
                        let sides = json_u64(json, "sides", 6).clamp(3, 64) as usize;
                        let mut r = size("r", 1.8);
                        if json_str(json, "measure", "corners") == "sides" {
                            r /= (TAU / 2.0 / sides as f64).cos();
                        }
                        let c = NurbsCurve::polygon(frame, r, sides).map_err(failed)?;
                        (c, true, format!("Polygon, {sides} sides"))
                    }
                    "ellipse" => {
                        let r = size("r", 1.8);
                        let r2 = size("r2", 1.1);
                        let c = NurbsCurve::ellipse(frame, r, r2).map_err(failed)?;
                        (c, true, format!("Ellipse {:.1}×{:.1}", 2.0 * r, 2.0 * r2))
                    }
                    "slot" => {
                        let len = size("len", 4.2);
                        let w = size("w", 1.4).min(len * 0.999);
                        (make_slot_curve(frame, len, w), true, format!("Slot {len:.1}×{w:.1}"))
                    }
                    "line" | "polyline" if points.len() > 1 => {
                        let closed = json_bool(json, "closed", false) && points.len() > 2;
                        let mut points = points;
                        if closed {
                            points.push(points[0]);
                        }
                        let name = if points.len() > 2 { "Polyline" } else { "Line" };
                        (make_polyline_curve(&points)?, closed, format!("{name} #{}", self.next_id))
                    }
                    "polyline" => return Err("A polyline needs at least two points".into()),
                    "spline" if points.len() > 1 => {
                        let closed = json_bool(json, "closed", false) && points.len() > 2;
                        let curve = if json_str(json, "by", "through") == "control" {
                            let degree = json_u64(json, "degree", 3).clamp(1, 9) as usize;
                            NurbsCurve::controlled_by(&points, degree, closed).map_err(failed)?
                        } else if closed {
                            NurbsCurve::closed_through(&points).map_err(failed)?
                        } else {
                            interpolate_nurbs_curve(&points, 3.min(points.len() - 1))?
                        };
                        (curve, closed, format!("Spline #{}", self.next_id))
                    }
                    "line" => {
                        let pts2 = json_vec2_array(json, "points");
                        let c = if pts2.len() >= 2 {
                            let pts3: Vec<DVec3> = pts2
                                .iter()
                                .map(|p| frame.origin + p.x * frame.x_axis + p.y * frame.y_axis)
                                .collect();
                            make_polyline_curve(&pts3)?
                        } else {
                            let len = size("len", 4.0);
                            make_polyline_curve(&[
                                frame.origin - frame.x_axis * (0.5 * len),
                                frame.origin + frame.x_axis * (0.5 * len),
                            ])?
                        };
                        (c, false, format!("Line #{}", self.next_id))
                    }
                    "arc" => {
                        let r = size("r", 2.0);
                        let deg = json_f64(json, "sweep_deg", 120.0).clamp(0.1, 359.9);
                        let c = NurbsCurve::arc(frame, r, 0.0, deg.to_radians()).map_err(failed)?;
                        (c, false, format!("Arc {deg:.0}°"))
                    }
                    "helix" => {
                        let r = size("r", 1.2);
                        let pitch = size("pitch", 1.2);
                        let turns = json_f64(json, "turns", 2.0).clamp(0.05, 200.0);
                        let spec = HelixSpec {
                            axis: frame,
                            radius_start: r,
                            radius_end: (r + json_f64(json, "widen", 0.0)).max(1e-3),
                            pitch,
                            turns,
                            right_handed: !json_bool(json, "left", false),
                        };
                        (NurbsCurve::helix(spec).map_err(failed)?, false, format!("Helix {turns:.1}T"))
                    }
                    _ => {
                        let pts2 = json_vec2_array(json, "points");
                        let c = if pts2.len() >= 3 {
                            let pts3: Vec<DVec3> = pts2
                                .iter()
                                .map(|p| frame.origin + p.x * frame.x_axis + p.y * frame.y_axis)
                                .collect();
                            interpolate_nurbs_curve(&pts3, 3.min(pts3.len() - 1))?
                        } else {
                            let span = size("len", 4.6);
                            let amp = json_f64(json, "amp", 0.9).clamp(0.0, 6.0);
                            make_spline_curve(frame, span, amp)
                        };
                        (c, false, format!("PolySpline #{}", self.next_id))
                    }
                };
                self.push_undo();
                let id = self.add_body(label.clone(), BodyKind::Curve3D { curve, closed });
                format!(
                    "Created 3D Curve '{label}' #{id} ({} — press 1+G to drag CVs, E to Extrude, P to Pipe)",
                    if closed { "Closed Region" } else { "Open NURBS" }
                )
            }
            "extrude_curve" => {
                let id = json_u64(json, "id", 0);
                let depth = json_f64(json, "depth", 2.0).clamp(0.05, 25.0);
                let draft_deg = json_f64(json, "draft_deg", 0.0).clamp(0.0, 20.0);
                let symmetric = json_bool(json, "symmetric", false);
                let idx = self.find_idx(id)?;
                let BodyKind::Curve3D { curve, closed } = &self.bodies[idx].kind else {
                    return Err("Extrude Curve requires a 3D Curve body".into());
                };
                if !*closed {
                    // Open 3D curve -> exact rational ruled NURBS surface sheet (preserving exact curve weights!)
                    let dir = extrude_dir(json).unwrap_or_else(|| natural_extrude_dir(curve));
                    let c_src = if symmetric {
                        let mut c_shifted = curve.clone();
                        let off = -dir * (0.5 * depth);
                        for h in c_shifted.control_points_hom_mut() {
                            h.x += off.x * h.w;
                            h.y += off.y * h.w;
                            h.z += off.z * h.w;
                        }
                        c_shifted
                    } else {
                        curve.clone()
                    };
                    let sheet = extrude_curve_to_nurbs(&c_src, dir, depth)
                        .map_err(|e| format!("Open curve extrude failed: {e:?}"))?;
                    let name = format!("{} Sheet", self.bodies[idx].name);
                    self.push_undo();
                    let new_id = self.add_body(
                        name,
                        BodyKind::NurbsGroup {
                            surfaces: vec![sheet],
                            extra_mesh: None,
                        },
                    );
                    format!("Extruded Open Curve #{id} -> Exact Ruled NURBS Sheet #{new_id} (depth {depth:.2})")
                } else {
                    let (mut frame, poly2) = extract_planar_curve_profile(curve)?;
                    if symmetric {
                        frame.origin -= frame.z_axis * (0.5 * depth);
                    }
                    let name = format!("{} Solid", self.bodies[idx].name);
                    let feat = self.alloc_feature();
                    let mut brep = BRep::new();
                    let ext = extrude_profile_brep(&mut brep, frame, &poly2, depth, draft_deg.to_radians(), feat)
                        .map_err(|e| format!("Curve extrude failed: {e:?}"))?;
                    let rep = brep.validate_solid(ext.solid);
                    self.push_undo();
                    let new_id = self.add_body(name, BodyKind::SolidBRep { brep, solid: ext.solid });
                    format!(
                        "Extruded Curve #{id} -> Solid #{new_id} (depth {depth:.2}, {} faces, χ={})",
                        rep.face_count, rep.euler_characteristic
                    )
                }
            }
            "revolve_curve" => {
                let ids = target_ids_from_json(json);
                let id = ids.first().copied().unwrap_or_else(|| json_u64(json, "id", 0));
                let axis_str = json_str(json, "axis", "z");
                let angle_deg = json_f64(json, "angle_deg", 360.0).clamp(15.0, 360.0);
                let as_solid = json_bool(json, "solid", true);
                let segments = json_usize(json, "segments", 32).clamp(12, 72);
                let idx = self.find_idx(id)?;
                let BodyKind::Curve3D { curve, closed } = &self.bodies[idx].kind else {
                    return Err("Revolve Curve requires a selected 3D Curve body".into());
                };
                let (axis_dir, x_hint) = match axis_str.as_str() {
                    "x" | "X" => (DVec3::X, DVec3::Y),
                    "y" | "Y" => (DVec3::Y, DVec3::Z),
                    _ => (DVec3::Z, DVec3::X),
                };
                let (t0, t1) = curve.domain();
                let n_prof = if curve.degree() == 1 {
                    curve.control_points_hom().len()
                } else {
                    24
                };
                let pts3: Vec<DVec3> = if curve.degree() == 1 {
                    curve.control_points_hom().iter().map(|h| h.truncate() / h.w).collect()
                } else {
                    (0..=n_prof)
                        .map(|k| curve.evaluate(t0 + (t1 - t0) * (k as f64 / n_prof as f64)).point)
                        .collect()
                };
                // Pick revolution radial reference direction from curve's mean off-axis direction
                let mut radial_sum = DVec3::ZERO;
                for &p in &pts3 {
                    radial_sum += p - axis_dir * p.dot(axis_dir);
                }
                let x_ax = if radial_sum.length_squared() > 1e-8 {
                    radial_sum.normalize()
                } else {
                    x_hint
                };
                let y_ax = axis_dir.cross(x_ax).normalize();
                let axis_frame = Axis3 {
                    origin: DVec3::ZERO,
                    x_axis: x_ax,
                    y_axis: y_ax,
                    z_axis: axis_dir,
                };
                let profile_rz: Vec<DVec2> = pts3
                    .iter()
                    .map(|&p| {
                        let z = p.dot(axis_dir);
                        let rad_vec = p - axis_dir * z;
                        DVec2::new(rad_vec.length(), z)
                    })
                    .collect();
                let base_name = self.bodies[idx].name.clone();
                if as_solid {
                    let feat = self.alloc_feature();
                    let mut brep = BRep::new();
                    let solid = revolve_profile_brep(
                        &mut brep,
                        &profile_rz,
                        axis_frame,
                        angle_deg.to_radians(),
                        segments,
                        feat,
                    )
                    .map_err(|e| format!("Solid Revolve failed: {e:?}"))?;
                    let rep = brep.validate_solid(solid);
                    self.push_undo();
                    let new_id = self.add_body(
                        format!("{base_name} Revolved Solid"),
                        BodyKind::SolidBRep { brep, solid },
                    );
                    format!(
                        "Revolved Curve #{id} ({angle_deg:.0}° around {}) -> Watertight Solid #{new_id} ({} faces, χ={}, closed={})",
                        axis_str.to_uppercase(),
                        rep.face_count,
                        rep.euler_characteristic,
                        rep.is_closed_manifold
                    )
                } else {
                    let _ = closed;
                    let surf = revolve_profile_nurbs(axis_frame, &profile_rz, angle_deg.to_radians())
                        .map_err(|e| format!("NURBS Revolve failed: {e:?}"))?;
                    self.push_undo();
                    let new_id = self.add_body(
                        format!("{base_name} Revolved NURBS"),
                        BodyKind::NurbsGroup {
                            surfaces: vec![surf],
                            extra_mesh: None,
                        },
                    );
                    format!(
                        "Revolved Curve #{id} ({angle_deg:.0}° around {}) -> Exact Rational NURBS #{new_id}",
                        axis_str.to_uppercase()
                    )
                }
            }
            "split_curve" => {
                let ids = target_ids_from_json(json);
                let id = ids.first().copied().unwrap_or_else(|| json_u64(json, "id", 0));
                let s = json_f64(json, "t", 0.5).clamp(0.05, 0.95);
                let idx = self.find_idx(id)?;
                let BodyKind::Curve3D { curve, .. } = &self.bodies[idx].kind else {
                    return Err("Split Curve requires a selected 3D Curve body".into());
                };
                let (t0, t1) = curve.domain();
                let u = t0 + s * (t1 - t0);
                let (left, right) = curve
                    .split(u)
                    .map_err(|e| format!("Curve split failed: {e:?}"))?;
                let base_name = self.bodies[idx].name.clone();
                self.push_undo();
                self.bodies[idx].name = format!("{base_name} [A]");
                self.bodies[idx].kind = BodyKind::Curve3D {
                    curve: left,
                    closed: false,
                };
                self.bodies[idx].cache = build_display_cache(&self.bodies[idx].kind);
                let new_id = self.add_body(
                    format!("{base_name} [B]"),
                    BodyKind::Curve3D {
                        curve: right,
                        closed: false,
                    },
                );
                format!("Split Curve #{id} at t={s:.2} -> exact sub-curves #{id} & #{new_id}")
            }
            "join_curves" => {
                let ids = target_ids_from_json(json);
                let tol = json_f64(json, "tol", 0.15).clamp(1e-4, 2.0);
                let mut curve_indices = Vec::new();
                let mut curves = Vec::new();
                for id in &ids {
                    if let Ok(idx) = self.find_idx(*id)
                        && let BodyKind::Curve3D { curve, .. } = &self.bodies[idx].kind
                    {
                        curve_indices.push(*id);
                        curves.push(curve.clone());
                    }
                }
                if curves.len() < 2 {
                    return Err("Select 2 or more touching 3D Curves to join".into());
                }
                let refs: Vec<&NurbsCurve> = curves.iter().collect();
                let joined = join_nurbs_curves(&refs, tol)
                    .map_err(|e| format!("Join Curves failed: {e:?}"))?;
                let (t0, t1) = joined.domain();
                let is_closed = (joined.evaluate(t0).point - joined.evaluate(t1).point).length() < tol;
                self.push_undo();
                let new_id = self.add_body(
                    format!("Joined Curve #{}", self.next_id),
                    BodyKind::Curve3D {
                        curve: joined,
                        closed: is_closed,
                    },
                );
                self.bodies.retain(|b| !curve_indices.contains(&b.id));
                format!(
                    "Joined {} curves -> {} Curve #{new_id}",
                    curve_indices.len(),
                    if is_closed { "Closed" } else { "Open" }
                )
            }
            "flip_curve" => {
                let ids = target_ids_from_json(json);
                let mut flipped = 0usize;
                self.push_undo();
                for id in &ids {
                    if let Ok(idx) = self.find_idx(*id)
                        && let BodyKind::Curve3D { curve, .. } = &mut self.bodies[idx].kind
                    {
                        *curve = curve.reverse();
                        self.bodies[idx].cache = build_display_cache(&self.bodies[idx].kind);
                        flipped += 1;
                    }
                }
                if flipped == 0 {
                    self.undo_stack.pop();
                    self.undo_ops.pop();
                    return Err("Select one or more 3D Curves to flip direction".into());
                }
                format!("Reversed direction of {flipped} 3D Curve(s)")
            }
            "extract_edge_curve" => {
                let id = json_u64(json, "id", 0);
                let edges = json_usize_array(json, "edges");
                if edges.is_empty() {
                    return Err("Select one or more sharp edges on a solid to extract as a 3D Curve".into());
                }
                let idx = self.find_idx(id)?;
                let feat = self.alloc_feature();
                let (brep_src, solid_src) = promote_body_to_brep(&self.bodies[idx].kind, feat)?;
                let all_edges = brep_src.extract_edges(solid_src);
                let mut segs: Vec<(DVec3, DVec3)> = edges
                    .iter()
                    .filter_map(|&ei| all_edges.get(ei).map(|e| (e.start, e.end)))
                    .collect();
                if segs.is_empty() {
                    return Err("No valid sharp edges matched selection".into());
                }
                // Chain connected segments in geometric order
                let (s0, e0) = segs.remove(0);
                let mut pts = vec![s0, e0];
                loop {
                    let head = pts[0];
                    let tail = *pts.last().unwrap();
                    let mut found = None;
                    for (i, &(a, b)) in segs.iter().enumerate() {
                        if (tail - a).length() < 1e-3 {
                            found = Some((i, true, b));
                            break;
                        } else if (tail - b).length() < 1e-3 {
                            found = Some((i, true, a));
                            break;
                        } else if (head - b).length() < 1e-3 {
                            found = Some((i, false, a));
                            break;
                        } else if (head - a).length() < 1e-3 {
                            found = Some((i, false, b));
                            break;
                        }
                    }
                    if let Some((i, append, next_pt)) = found {
                        segs.remove(i);
                        if append {
                            pts.push(next_pt);
                        } else {
                            pts.insert(0, next_pt);
                        }
                    } else {
                        break;
                    }
                }
                let closed = pts.len() >= 4 && (pts[0] - *pts.last().unwrap()).length() < 1e-3;
                let curve = interpolate_nurbs_curve(&pts, 1)?;
                let base_name = self.bodies[idx].name.clone();
                self.push_undo();
                let new_id = self.add_body(
                    format!("{base_name} Edge Curve"),
                    BodyKind::Curve3D { curve, closed },
                );
                format!(
                    "Extracted {} edge(s) from #{id} -> {} 3D Curve #{new_id}",
                    edges.len(),
                    if closed { "Closed Loop" } else { "Open Polyline" }
                )
            }
            "offset_curve" => {
                let id = json_u64(json, "id", 0);
                let dist = json_f64(json, "distance", 0.4).clamp(-8.0, 8.0);
                if dist.abs() < 1e-4 {
                    return Err("Offset distance must be non-zero".into());
                }
                let idx = self.find_idx(id)?;
                let BodyKind::Curve3D { curve, closed } = &self.bodies[idx].kind else {
                    return Err("Offset Curve operates on 3D Curve bodies".into());
                };
                let offset_c = offset_nurbs_curve_in_plane(curve, *closed, dist)?;
                let closed_flag = *closed;
                let name = format!("{} Offset {dist:+.2}", self.bodies[idx].name);
                self.push_undo();
                let new_id = self.add_body(name, BodyKind::Curve3D { curve: offset_c, closed: closed_flag });
                format!("Offset Curve #{id} by {dist:+.2} -> Curve #{new_id}")
            }
            "bridge_curves" => {
                let ids = target_ids_from_json(json);
                let tension = json_f64(json, "tension", 0.45).clamp(0.1, 2.0);
                if ids.len() < 2 {
                    return Err("Select 2 curves (Shift+Click) to bridge".into());
                }
                let idx_a = self.find_idx(ids[0])?;
                let idx_b = self.find_idx(ids[1])?;
                let (BodyKind::Curve3D { curve: ca, .. }, BodyKind::Curve3D { curve: cb, .. }) =
                    (&self.bodies[idx_a].kind, &self.bodies[idx_b].kind)
                else {
                    return Err("Bridge Curves requires two 3D Curve bodies".into());
                };
                let bridged = bridge_two_curves(ca, cb, tension);
                self.push_undo();
                let new_id = self.add_body(
                    format!("G1 Bridge #{}", self.next_id),
                    BodyKind::Curve3D { curve: bridged, closed: false },
                );
                format!("Created smooth G1 Bridge Curve #{new_id} connecting #{} & #{}", ids[0], ids[1])
            }
            "rebuild_curve" => {
                let id = json_u64(json, "id", 0);
                let degree = json_usize(json, "degree", 3).clamp(1, 5);
                let spans = json_usize(json, "spans", 6).clamp(2, 24);
                let idx = self.find_idx(id)?;
                let BodyKind::Curve3D { curve, closed } = &self.bodies[idx].kind else {
                    return Err("Rebuild Curve operates on 3D Curve bodies".into());
                };
                let n_pts = (spans + degree).max(degree + 1);
                let (t0, t1) = curve.domain();
                let pts: Vec<DVec3> = (0..n_pts)
                    .map(|k| {
                        let s = k as f64 / (n_pts - 1) as f64;
                        curve.evaluate(t0 + s * (t1 - t0)).point
                    })
                    .collect();
                let rebuilt = interpolate_nurbs_curve(&pts, degree)?;
                let is_closed = *closed;
                self.push_undo();
                self.bodies[idx].kind = BodyKind::Curve3D {
                    curve: rebuilt,
                    closed: is_closed,
                };
                self.bodies[idx].cache = build_display_cache(&self.bodies[idx].kind);
                format!("Rebuilt Curve #{id} (deg {degree}, {n_pts} CVs)")
            }
            "move_cv" => {
                let id = json_u64(json, "id", 0);
                let mut cv_indices = json_usize_array(json, "cv_indices");
                if cv_indices.is_empty() {
                    cv_indices.push(json_usize(json, "cv_index", 0));
                } else {
                    cv_indices.sort_unstable();
                    cv_indices.dedup();
                }
                let delta = DVec3::new(
                    json_f64(json, "dx", 0.0),
                    json_f64(json, "dy", 0.0),
                    json_f64(json, "dz", 0.0),
                );
                let idx = self.find_idx(id)?;
                self.push_undo();
                let mut last_desc = String::new();
                let mut moved = 0usize;
                for &ci in &cv_indices {
                    match move_body_cv(&mut self.bodies[idx].kind, ci, delta) {
                        Ok(desc) => {
                            last_desc = desc.to_string();
                            moved += 1;
                        }
                        Err(e) if moved == 0 => {
                            self.undo_stack.pop();
                            self.undo_ops.pop();
                            return Err(e);
                        }
                        Err(_) => {}
                    }
                }
                self.bodies[idx].cache = build_display_cache(&self.bodies[idx].kind);
                if moved == 1 {
                    format!(
                        "Moved CV #{} on #{id} ({last_desc}) by ({:.2}, {:.2}, {:.2})",
                        cv_indices[0], delta.x, delta.y, delta.z
                    )
                } else {
                    format!(
                        "Moved {moved} CVs on #{id} ({last_desc}) by ({:.2}, {:.2}, {:.2})",
                        delta.x, delta.y, delta.z
                    )
                }
            }
            "mirror" => {
                let ids = target_ids_from_json(json);
                if ids.is_empty() {
                    return Err("Select one or more bodies to mirror".into());
                }
                let plane_name = json_str(json, "plane", "yz");
                let keep_orig = json_bool(json, "keep_original", true);
                let do_union = json_bool(json, "union", false);
                let (origin, normal) = match plane_name.as_str() {
                    "xz" | "y" => (DVec3::ZERO, DVec3::Y),
                    "xy" | "z" => (DVec3::ZERO, DVec3::Z),
                    "custom" => {
                        let o = DVec3::new(json_f64(json, "ox", 0.0), json_f64(json, "oy", 0.0), json_f64(json, "oz", 0.0));
                        let n = DVec3::new(json_f64(json, "nx", 1.0), json_f64(json, "ny", 0.0), json_f64(json, "nz", 0.0));
                        (o, if n.length_squared() > 1e-12 { n.normalize() } else { DVec3::X })
                    }
                    _ => (DVec3::ZERO, DVec3::X), // YZ plane mirrors X -> -X
                };
                let mut indices = Vec::with_capacity(ids.len());
                for id in &ids {
                    indices.push(self.find_idx(*id)?);
                }
                self.push_undo();
                let mut added = 0usize;
                let mut fused = 0usize;
                let indices = if keep_orig { indices } else { self.with_inside(indices) };
                for idx in indices {
                    let mut cloned = self.bodies[idx].clone();
                    mirror_body_kind(&mut cloned.kind, origin, normal);
                    if do_union && keep_orig {
                        let feat = self.alloc_feature();
                        if let Ok((merged_kind, _)) =
                            perform_smart_boolean(&self.bodies[idx].kind, &cloned.kind, BooleanOp::Union, feat)
                        {
                            self.bodies[idx].kind = merged_kind;
                            self.bodies[idx].cache = build_display_cache(&self.bodies[idx].kind);
                            fused += 1;
                            continue;
                        }
                    }
                    if keep_orig {
                        cloned.id = self.alloc_id();
                        cloned.locked = false;
                    cloned.inside = None;
                        cloned.name = format!("{} Mirror", cloned.name);
                        cloned.color = self.next_color();
                        cloned.cache = build_display_cache(&cloned.kind);
                        self.bodies.push(cloned);
                        added += 1;
                    } else {
                        self.bodies[idx].kind = cloned.kind;
                        self.bodies[idx].cache = build_display_cache(&self.bodies[idx].kind);
                        self.bodies[idx].carry(|p| p - normal * (2.0 * (p - origin).dot(normal)));
                    }
                }
                if fused > 0 {
                    format!("Mirrored & Unioned {fused} symmetric solid(s) across {} plane", plane_name.to_uppercase())
                } else if keep_orig {
                    format!("Mirrored {added} body(s) across {} plane", plane_name.to_uppercase())
                } else {
                    format!("Flipped {} body(s) across {} plane", ids.len(), plane_name.to_uppercase())
                }
            }
            "array_linear" => {
                let ids = target_ids_from_json(json);
                let count = json_usize(json, "count", 3).clamp(2, 16);
                let step = DVec3::new(
                    json_f64(json, "dx", 3.5),
                    json_f64(json, "dy", 0.0),
                    json_f64(json, "dz", 0.0),
                );
                if ids.is_empty() {
                    return Err("Select one or more bodies for Rectangular Array".into());
                }
                let mut src_bodies = Vec::new();
                for id in &ids {
                    let idx = self.find_idx(*id)?;
                    src_bodies.push(self.bodies[idx].clone());
                }
                self.push_undo();
                let mut created = 0usize;
                for k in 1..count {
                    let delta = step * (k as f64);
                    for src in &src_bodies {
                        let mut c = src.clone();
                        c.id = self.alloc_id();
                        c.locked = false;
                        c.name = format!("{} [{}]", src.name, k + 1);
                        c.color = self.next_color();
                        translate_body_kind(&mut c.kind, delta);
                        c.cache = build_display_cache(&c.kind);
                        self.bodies.push(c);
                        created += 1;
                    }
                }
                format!("Rectangular Array: created {created} instance(s) ({count} total, step {:.2},{:.2},{:.2})", step.x, step.y, step.z)
            }
            "array_radial" => {
                let ids = target_ids_from_json(json);
                let count = json_usize(json, "count", 6).clamp(2, 24);
                let axis_str = json_str(json, "axis", "z");
                let total_deg = json_f64(json, "total_deg", 360.0).clamp(15.0, 360.0);
                let center = DVec3::new(
                    json_f64(json, "cx", 0.0),
                    json_f64(json, "cy", 0.0),
                    json_f64(json, "cz", 0.0),
                );
                let axis = match axis_str.as_str() {
                    "x" | "X" => DVec3::X,
                    "y" | "Y" => DVec3::Y,
                    _ => DVec3::Z,
                };
                if ids.is_empty() {
                    return Err("Select one or more bodies for Radial Array".into());
                }
                let mut src_bodies = Vec::new();
                for id in &ids {
                    let idx = self.find_idx(*id)?;
                    src_bodies.push(self.bodies[idx].clone());
                }
                self.push_undo();
                let step_deg = if (total_deg - 360.0).abs() < 1e-4 {
                    360.0 / (count as f64)
                } else {
                    total_deg / ((count - 1) as f64)
                };
                let mut created = 0usize;
                for k in 1..count {
                    let ang = (step_deg * (k as f64)).to_radians();
                    for src in &src_bodies {
                        let mut c = src.clone();
                        c.id = self.alloc_id();
                        c.locked = false;
                        c.name = format!("{} [{}]", src.name, k + 1);
                        c.color = self.next_color();
                        rotate_body_kind(&mut c.kind, center, axis, ang);
                        c.cache = build_display_cache(&c.kind);
                        self.bodies.push(c);
                        created += 1;
                    }
                }
                format!("Radial Array: created {created} copy(s) ({count} total around {} axis)", axis_str.to_uppercase())
            }
            "array_curve" => {
                let ids = target_ids_from_json(json);
                let count = json_usize(json, "count", 5).clamp(2, 20);
                let (body_id, curve_id) = if ids.len() >= 2 {
                    let idx0 = self.find_idx(ids[0])?;
                    if matches!(self.bodies[idx0].kind, BodyKind::Curve3D { .. }) {
                        (ids[1], ids[0])
                    } else {
                        (ids[0], ids[1])
                    }
                } else {
                    (json_u64(json, "id", 0), json_u64(json, "curve_id", 0))
                };
                let b_idx = self.find_idx(body_id)?;
                let c_idx = self.find_idx(curve_id)?;
                let BodyKind::Curve3D { curve, .. } = &self.bodies[c_idx].kind else {
                    return Err("Curve Array requires 1 body + 1 3D Curve selected".into());
                };
                let frames = compute_bishop_frames(curve, count)
                    .map_err(|e| format!("Curve frame error: {e:?}"))?;
                let src = self.bodies[b_idx].clone();
                let src_center = (src.cache.aabb_min + src.cache.aabb_max) * 0.5;
                let f0 = frames[0];
                self.push_undo();
                let mut created = 0usize;
                for (k, fr) in frames.iter().enumerate() {
                    let mut c = src.clone();
                    c.id = self.alloc_id();
                    c.locked = false;
                    c.name = format!("{} Path[{}]", src.name, k + 1);
                    c.color = self.next_color();
                    if let Some((rot_axis, rot_angle)) = axis_angle_between_frames(
                        f0.r_axis,
                        f0.s_axis,
                        f0.tangent,
                        fr.r_axis,
                        fr.s_axis,
                        fr.tangent,
                    ) {
                        rotate_body_kind(&mut c.kind, src_center, rot_axis, rot_angle);
                    }
                    translate_body_kind(&mut c.kind, fr.origin - src_center);
                    c.cache = build_display_cache(&c.kind);
                    self.bodies.push(c);
                    created += 1;
                }
                format!("Curve Array: placed {created} Bishop-frame oriented instances along Curve #{curve_id}")
            }
            "pipe" | "pipe_solid" => {
                let ids = target_ids_from_json(json);
                let curve_id = ids.first().copied().unwrap_or_else(|| json_u64(json, "curve_id", 0));
                let radius = json_f64(json, "radius", 0.35).clamp(0.04, 4.0);
                let as_solid = op == "pipe_solid" || json_bool(json, "solid", false);
                let idx = self.find_idx(curve_id)?;
                let BodyKind::Curve3D { curve, closed } = &self.bodies[idx].kind else {
                    return Err("Pipe (P) requires a 3D Curve selected".into());
                };
                let curve_cloned = curve.clone();
                let is_closed_rail = *closed;
                let base_name = self.bodies[idx].name.clone();
                if as_solid {
                    let feat = self.alloc_feature();
                    let (brep, solid) = build_pipe_solid_brep(&curve_cloned, radius, is_closed_rail, feat)?;
                    let rep = brep.validate_solid(solid);
                    self.push_undo();
                    let new_id = self.add_body(
                        format!("{base_name} Solid Pipe R{radius:.2}"),
                        BodyKind::SolidBRep { brep, solid },
                    );
                    format!(
                        "Created Watertight Solid Pipe #{new_id} along Curve #{curve_id} (R={radius:.2}, {} faces, χ={}, closed={})",
                        rep.face_count, rep.euler_characteristic, rep.is_closed_manifold
                    )
                } else {
                    let circle = make_exact_circle_curve(Axis3::world(DVec3::ZERO), radius);
                    let tube = sweep_one_rail(&curve_cloned, &circle, 24, 24)
                        .map_err(|e| format!("Pipe sweep failed: {e:?}"))?;
                    self.push_undo();
                    let new_id = self.add_body(
                        format!("{base_name} Pipe R{radius:.2}"),
                        BodyKind::NurbsGroup {
                            surfaces: vec![tube],
                            extra_mesh: None,
                        },
                    );
                    format!("Created Bishop-RMF NURBS Pipe #{new_id} along Curve #{curve_id} (R={radius:.2})")
                }
            }
            "plane_cut" => {
                let id = json_u64(json, "id", 0);
                let axis_str = json_str(json, "axis", "x");
                let keep = json_str(json, "keep", "both");
                let idx = self.find_idx(id)?;
                let f0 = self.alloc_feature();
                let (src_brep, src_solid) = promote_body_to_brep(&self.bodies[idx].kind, f0)?;
                let mid = (self.bodies[idx].cache.aabb_min + self.bodies[idx].cache.aabb_max) * 0.5;
                let default_pos = match axis_str.as_str() {
                    "y" | "Y" => mid.y,
                    "z" | "Z" => mid.z,
                    _ => mid.x,
                };
                let pos = json_f64(json, "pos", default_pos);
                let ext = 80.0;
                let (hmin, hmax) = match axis_str.as_str() {
                    "y" | "Y" => (DVec3::new(-ext, pos, -ext), DVec3::new(ext, pos + ext, ext)),
                    "z" | "Z" => (DVec3::new(-ext, -ext, pos), DVec3::new(ext, ext, pos + ext)),
                    _ => (DVec3::new(pos, -ext, -ext), DVec3::new(pos + ext, ext, ext)),
                };
                let f1 = self.alloc_feature();
                let f2 = self.alloc_feature();
                let mut neg_brep = src_brep.clone();
                let neg_box = neg_brep.create_box(hmin, hmax, f1);
                let neg_solid = boolean_op(&mut neg_brep, src_solid, neg_box, BooleanOp::Difference, f2);

                let f3 = self.alloc_feature();
                let f4 = self.alloc_feature();
                let mut pos_brep = src_brep;
                let pos_box = pos_brep.create_box(hmin, hmax, f3);
                let pos_solid = boolean_op(&mut pos_brep, src_solid, pos_box, BooleanOp::Intersection, f4);

                let base_name = self.bodies[idx].name.clone();
                match (keep.as_str(), neg_solid, pos_solid) {
                    ("neg", Some(ns), _) => {
                        self.push_undo();
                        self.bodies[idx].kind = BodyKind::SolidBRep { brep: neg_brep, solid: ns };
                        self.bodies[idx].cache = build_display_cache(&self.bodies[idx].kind);
                        format!("Plane Cut #{id} ({}={pos:.2}, kept -half)", axis_str.to_uppercase())
                    }
                    ("pos", _, Some(ps)) => {
                        self.push_undo();
                        self.bodies[idx].kind = BodyKind::SolidBRep { brep: pos_brep, solid: ps };
                        self.bodies[idx].cache = build_display_cache(&self.bodies[idx].kind);
                        format!("Plane Cut #{id} ({}={pos:.2}, kept +half)", axis_str.to_uppercase())
                    }
                    (_, Some(ns), Some(ps)) => {
                        self.push_undo();
                        self.bodies[idx].name = format!("{base_name} (-{})", axis_str.to_uppercase());
                        self.bodies[idx].kind = BodyKind::SolidBRep { brep: neg_brep, solid: ns };
                        self.bodies[idx].cache = build_display_cache(&self.bodies[idx].kind);
                        // Slight visual gap (0.04) optional? Keep exact zero-gap split so dimensions are exact!
                        let new_id = self.add_body(
                            format!("{base_name} (+{})", axis_str.to_uppercase()),
                            BodyKind::SolidBRep { brep: pos_brep, solid: ps },
                        );
                        format!(
                            "Split #{id} across {}={pos:.2} into two watertight solids (#{id} & #{new_id})",
                            axis_str.to_uppercase()
                        )
                    }
                    _ => return Err(format!("Cut plane {}={pos:.2} does not intersect body #{id}", axis_str.to_uppercase())),
                }
            }
            "thicken" => {
                let id = json_u64(json, "id", 0);
                let thickness = json_f64(json, "thickness", 0.25).clamp(0.03, 3.0);
                let idx = self.find_idx(id)?;
                let nurbs_list: Vec<NurbsSurface> = match &self.bodies[idx].kind {
                    BodyKind::NurbsGroup { surfaces, .. } if !surfaces.is_empty() => surfaces.clone(),
                    BodyKind::BezierGroup { patches, .. } if !patches.is_empty() => {
                        patches.iter().map(NurbsSurface::from_bezier).collect()
                    }
                    _ => return Err("Thicken operates on open NURBS or Class-A Bézier surface sheets".into()),
                };
                let mut thickened_surfaces = Vec::new();
                for s in &nurbs_list {
                    thickened_surfaces.extend(thicken_nurbs_sheet(s, thickness)?);
                }
                let name = format!("{} Thickened t={thickness:.2}", self.bodies[idx].name);
                self.push_undo();
                let new_id = self.add_body(
                    name,
                    BodyKind::NurbsGroup {
                        surfaces: thickened_surfaces,
                        extra_mesh: None,
                    },
                );
                format!(
                    "Thickened Surface #{id} (t={thickness:.2}) -> Closed 6-Patch NURBS Shell #{new_id} (STEP ready)"
                )
            }
            "join_bodies" => {
                let ids = target_ids_from_json(json);
                if ids.len() < 2 {
                    return Err("Select 2 or more bodies to Join".into());
                }
                let mut idxs = Vec::with_capacity(ids.len());
                for id in &ids {
                    idxs.push(self.find_idx(*id)?);
                }
                let first_kind = self.bodies[idxs[0]].kind.clone();
                match first_kind {
                    BodyKind::NurbsGroup { mut surfaces, .. } => {
                        for &i in &idxs[1..] {
                            match &self.bodies[i].kind {
                                BodyKind::NurbsGroup { surfaces: s2, .. } => surfaces.extend(s2.iter().cloned()),
                                BodyKind::BezierGroup { patches, .. } => {
                                    surfaces.extend(patches.iter().map(NurbsSurface::from_bezier));
                                }
                                _ => return Err("Cannot join incompatible body types into a NURBS group".into()),
                            }
                        }
                        let n = surfaces.len();
                        self.push_undo();
                        self.bodies[idxs[0]].kind = BodyKind::NurbsGroup { surfaces, extra_mesh: None };
                        self.bodies[idxs[0]].cache = build_display_cache(&self.bodies[idxs[0]].kind);
                        let drop_ids = &ids[1..];
                        self.bodies.retain(|b| !drop_ids.contains(&b.id));
                        format!("Joined {} surface bodies -> #{} ({n} NURBS sheets)", ids.len(), ids[0])
                    }
                    BodyKind::BezierGroup { mut patches, continuity } => {
                        for &i in &idxs[1..] {
                            let BodyKind::BezierGroup { patches: p2, .. } = &self.bodies[i].kind else {
                                return Err("Cannot join non-Bézier body into Class-A group".into());
                            };
                            patches.extend(p2.iter().cloned());
                        }
                        let n = patches.len();
                        self.push_undo();
                        self.bodies[idxs[0]].kind = BodyKind::BezierGroup { patches, continuity };
                        self.bodies[idxs[0]].cache = build_display_cache(&self.bodies[idxs[0]].kind);
                        let drop_ids = &ids[1..];
                        self.bodies.retain(|b| !drop_ids.contains(&b.id));
                        format!("Joined {} Class-A bodies -> #{} ({n} patches)", ids.len(), ids[0])
                    }
                    BodyKind::SolidBRep { .. } => {
                        let mut acc = self.bodies[idxs[0]].kind.clone();
                        for &i in &idxs[1..] {
                            let feat = self.alloc_feature();
                            let (next_k, _) = perform_smart_boolean(&acc, &self.bodies[i].kind, BooleanOp::Union, feat)?;
                            acc = next_k;
                        }
                        self.push_undo();
                        self.bodies[idxs[0]].kind = acc;
                        self.bodies[idxs[0]].cache = build_display_cache(&self.bodies[idxs[0]].kind);
                        let drop_ids = &ids[1..];
                        self.bodies.retain(|b| !drop_ids.contains(&b.id));
                        format!("Joined {} solids via Boolean Union -> #{}", ids.len(), ids[0])
                    }
                    _ => return Err("Join supports NURBS sheets, Class-A patches, or B-Rep solids".into()),
                }
            }
            "unjoin_body" => {
                let id = json_u64(json, "id", 0);
                let idx = self.find_idx(id)?;
                let base_name = self.bodies[idx].name.clone();
                match self.bodies[idx].kind.clone() {
                    BodyKind::NurbsGroup { surfaces, .. } if surfaces.len() > 1 => {
                        self.push_undo();
                        let count = surfaces.len();
                        let mut iter = surfaces.into_iter();
                        let first = iter.next().unwrap();
                        self.bodies[idx].name = format!("{base_name} [1]");
                        self.bodies[idx].kind = BodyKind::NurbsGroup { surfaces: vec![first], extra_mesh: None };
                        self.bodies[idx].cache = build_display_cache(&self.bodies[idx].kind);
                        for (k, s) in iter.enumerate() {
                            self.add_body(
                                format!("{base_name} [{}]", k + 2),
                                BodyKind::NurbsGroup { surfaces: vec![s], extra_mesh: None },
                            );
                        }
                        format!("Unjoined #{id} into {count} individual NURBS sheets")
                    }
                    BodyKind::BezierGroup { patches, continuity } if patches.len() > 1 => {
                        self.push_undo();
                        let count = patches.len();
                        let mut iter = patches.into_iter();
                        let first = iter.next().unwrap();
                        self.bodies[idx].name = format!("{base_name} [1]");
                        self.bodies[idx].kind = BodyKind::BezierGroup { patches: vec![first], continuity: continuity.clone() };
                        self.bodies[idx].cache = build_display_cache(&self.bodies[idx].kind);
                        for (k, p) in iter.enumerate() {
                            self.add_body(
                                format!("{base_name} [{}]", k + 2),
                                BodyKind::BezierGroup { patches: vec![p], continuity: continuity.clone() },
                            );
                        }
                        format!("Unjoined #{id} into {count} individual Class-A patches")
                    }
                    _ => return Err("Unjoin requires a multi-surface NURBS or Class-A body".into()),
                }
            }
            // ======================== Phase 3: Studio-Tier Surfacing & xNURBS ========================
            "loft" | "loft_solid" => {
                let ids = target_ids_from_json(json);
                let as_solid = op == "loft_solid" || json_bool(json, "solid", false);
                let mut curves: Vec<NurbsCurve> = Vec::new();
                let mut all_closed = true;
                for id in &ids {
                    if let Ok(idx) = self.find_idx(*id)
                        && let BodyKind::Curve3D { curve, closed } = &self.bodies[idx].kind
                    {
                        curves.push(curve.clone());
                        all_closed &= *closed;
                    }
                }
                let from_preset = curves.len() < 2;
                if from_preset {
                    let frame = cplane_frame_from_json(json);
                    if as_solid {
                        curves = vec![
                            make_exact_circle_curve(frame, 1.8),
                            make_exact_circle_curve(Axis3 { origin: frame.origin + frame.z_axis * 1.4, ..frame }, 1.15),
                            make_exact_circle_curve(Axis3 { origin: frame.origin + frame.z_axis * 2.8, ..frame }, 1.55),
                        ];
                        all_closed = true;
                    } else {
                        curves = vec![
                            make_spline_curve(Axis3 { origin: frame.origin - frame.y_axis * 2.2, ..frame }, 4.2, 0.45),
                            make_spline_curve(Axis3 { origin: frame.origin + frame.z_axis * 1.1, ..frame }, 3.4, 1.10),
                            make_spline_curve(Axis3 { origin: frame.origin + frame.y_axis * 2.2 + frame.z_axis * 0.2, ..frame }, 4.2, 0.35),
                        ];
                        all_closed = false;
                    }
                }
                if as_solid {
                    if !all_closed {
                        return Err("Solid Loft requires 2 or more closed section curves".into());
                    }
                    let feat = self.alloc_feature();
                    let (brep, solid) = build_loft_solid_brep(&curves, feat)?;
                    let rep = brep.validate_solid(solid);
                    self.push_undo();
                    let new_id = self.add_body(
                        format!("Solid Loft #{}", self.next_id),
                        BodyKind::SolidBRep { brep, solid },
                    );
                    format!(
                        "Solid Loft ({} closed sections) -> Watertight Solid #{new_id} ({} faces, χ={}, closed={})",
                        curves.len(), rep.face_count, rep.euler_characteristic, rep.is_closed_manifold
                    )
                } else {
                    let refs: Vec<&NurbsCurve> = curves.iter().collect();
                    let v_deg = (refs.len() - 1).min(3);
                    let surf = loft_curves(&refs, 24, 3, v_deg)
                        .map_err(|e| format!("NURBS Loft failed: {e:?}"))?;
                    self.push_undo();
                    let new_id = self.add_body(
                        format!("NURBS Loft #{}", self.next_id),
                        BodyKind::NurbsGroup {
                            surfaces: vec![surf],
                            extra_mesh: None,
                        },
                    );
                    format!(
                        "Lofted {} section curves -> Exact NURBS Surface #{new_id}{}",
                        refs.len(),
                        if from_preset { " (sculptural showcase)" } else { "" }
                    )
                }
            }
            "sweep" => {
                let ids = target_ids_from_json(json);
                let mut curves: Vec<NurbsCurve> = Vec::new();
                for id in &ids {
                    if let Ok(idx) = self.find_idx(*id)
                        && let BodyKind::Curve3D { curve, .. } = &self.bodies[idx].kind
                    {
                        curves.push(curve.clone());
                    }
                }
                let (surf, mode_label) = if curves.len() >= 3 {
                    let s = sweep_two_rails(&curves[0], &curves[1], &curves[2], 24, 24)
                        .map_err(|e| format!("2-Rail Sweep failed: {e:?}"))?;
                    (s, "2-Rail Sweep")
                } else if curves.len() == 2 {
                    let s = sweep_one_rail_positioned(&curves[0], &curves[1], 24, 24)
                        .map_err(|e| format!("1-Rail Sweep failed: {e:?}"))?;
                    (s, "1-Rail Bishop-RMF Sweep")
                } else {
                    // Sculptural 2-Rail Sweep Showcase
                    let f = cplane_frame_from_json(json);
                    let r_a = interpolate_nurbs_curve(
                        &[
                            f.origin + (-2.4) * f.x_axis + (-1.6) * f.y_axis,
                            f.origin + (-0.8) * f.x_axis + (-1.9) * f.y_axis + 0.55 * f.z_axis,
                            f.origin + (0.8) * f.x_axis + (-1.4) * f.y_axis + 0.35 * f.z_axis,
                            f.origin + (2.4) * f.x_axis + (-1.2) * f.y_axis,
                        ],
                        3,
                    )?;
                    let r_b = interpolate_nurbs_curve(
                        &[
                            f.origin + (-2.4) * f.x_axis + (1.6) * f.y_axis,
                            f.origin + (-0.8) * f.x_axis + (1.4) * f.y_axis + 0.75 * f.z_axis,
                            f.origin + (0.8) * f.x_axis + (1.8) * f.y_axis + 0.45 * f.z_axis,
                            f.origin + (2.4) * f.x_axis + (1.2) * f.y_axis + 0.15 * f.z_axis,
                        ],
                        3,
                    )?;
                    let prof = interpolate_nurbs_curve(
                        &[
                            f.origin + (-2.4) * f.x_axis + (-1.6) * f.y_axis,
                            f.origin + (-2.4) * f.x_axis + (-0.5) * f.y_axis + 0.95 * f.z_axis,
                            f.origin + (-2.4) * f.x_axis + (0.5) * f.y_axis + 0.95 * f.z_axis,
                            f.origin + (-2.4) * f.x_axis + (1.6) * f.y_axis,
                        ],
                        3,
                    )?;
                    let s = sweep_two_rails(&r_a, &r_b, &prof, 24, 24)
                        .map_err(|e| format!("2-Rail Showcase Sweep failed: {e:?}"))?;
                    (s, "2-Rail Sculpt Sweep")
                };
                self.push_undo();
                let new_id = self.add_body(
                    format!("{mode_label} #{}", self.next_id),
                    BodyKind::NurbsGroup {
                        surfaces: vec![surf],
                        extra_mesh: None,
                    },
                );
                format!("Created {mode_label} NURBS Surface #{new_id} (STEP AP242 ready)")
            }
            "square_patch" => {
                let ids = target_ids_from_json(json);
                let mut curves: Vec<NurbsCurve> = Vec::new();
                for id in &ids {
                    if let Ok(idx) = self.find_idx(*id)
                        && let BodyKind::Curve3D { curve, .. } = &self.bodies[idx].kind
                    {
                        curves.push(curve.clone());
                    }
                }
                let surf = if curves.len() >= 4 {
                    coons_patch(&curves[0], &curves[1], &curves[2], &curves[3], 18, 18)
                        .map_err(|e| format!("Coons Square Patch failed: {e:?}"))?
                } else {
                    let f = cplane_frame_from_json(json);
                    let w = 2.2;
                    let c_v0 = interpolate_nurbs_curve(
                        &[
                            f.origin + (-w) * f.x_axis + (-w) * f.y_axis,
                            f.origin + (0.0) * f.x_axis + (-w) * f.y_axis + 0.65 * f.z_axis,
                            f.origin + (w) * f.x_axis + (-w) * f.y_axis,
                        ],
                        2,
                    )?;
                    let c_v1 = interpolate_nurbs_curve(
                        &[
                            f.origin + (-w) * f.x_axis + (w) * f.y_axis,
                            f.origin + (0.0) * f.x_axis + (w) * f.y_axis + 0.35 * f.z_axis,
                            f.origin + (w) * f.x_axis + (w) * f.y_axis + 0.40 * f.z_axis,
                        ],
                        2,
                    )?;
                    let d_u0 = interpolate_nurbs_curve(
                        &[
                            f.origin + (-w) * f.x_axis + (-w) * f.y_axis,
                            f.origin + (-w) * f.x_axis + (0.0) * f.y_axis + 0.70 * f.z_axis,
                            f.origin + (-w) * f.x_axis + (w) * f.y_axis,
                        ],
                        2,
                    )?;
                    let d_u1 = interpolate_nurbs_curve(
                        &[
                            f.origin + (w) * f.x_axis + (-w) * f.y_axis,
                            f.origin + (w) * f.x_axis + (0.0) * f.y_axis + 0.85 * f.z_axis,
                            f.origin + (w) * f.x_axis + (w) * f.y_axis + 0.40 * f.z_axis,
                        ],
                        2,
                    )?;
                    coons_patch(&c_v0, &c_v1, &d_u0, &d_u1, 18, 18)
                        .map_err(|e| format!("Coons Patch failed: {e:?}"))?
                };
                self.push_undo();
                let new_id = self.add_body(
                    format!("Square Coons Patch #{}", self.next_id),
                    BodyKind::NurbsGroup {
                        surfaces: vec![surf],
                        extra_mesh: None,
                    },
                );
                format!("Created 4-Sided Square Coons NURBS Patch #{new_id} (press 1+G to edit CVs)")
            }
            "xnurbs_patch" => {
                let ids = target_ids_from_json(json);
                let sides = json_usize(json, "sides", 5).clamp(3, 6);
                let cont = json_str(json, "continuity", "G2");
                let bubble = json_f64(json, "bubble", 0.55).clamp(-2.0, 2.0);
                let tension = json_f64(json, "tension", 0.55).clamp(0.1, 1.5);
                let origin = DVec3::new(
                    json_f64(json, "x", 0.0),
                    json_f64(json, "y", 0.0),
                    json_f64(json, "z", 0.6),
                );
                // If user selected 3..=6 real 3D curves, fit a genuine N-sided Várady-Salvi-Vaitkus
                // transfinite ribbon xNURBS patch across the ACTUAL selected boundary curves!
                let mut user_curves = Vec::new();
                for id in &ids {
                    if let Ok(idx) = self.find_idx(*id)
                        && let BodyKind::Curve3D { curve, .. } = &self.bodies[idx].kind
                    {
                        user_curves.push(curve.clone());
                    }
                }
                if (3..=6).contains(&user_curves.len()) {
                    let n_c = user_curves.len();
                    let patch = build_multisided_patch_from_curves(&user_curves, &cont, bubble, tension)?;
                    self.push_undo();
                    let new_id = self.add_body(
                        format!("xNURBS {n_c}-Curve {cont} #{}", self.next_id),
                        BodyKind::MultiSided {
                            patch,
                            continuity: cont.clone(),
                            fillets: Vec::new(),
                        },
                    );
                    format!(
                        "Fitted Genuine {n_c}-Sided xNURBS {cont} Patch #{new_id} across {n_c} user boundary curves (bubble={bubble:+.2})"
                    )
                } else if sides == 4 {
                    let res = build_adaptive_xnurbs_patch(origin, &cont, bubble, tension)?;
                    self.push_undo();
                    let new_id = self.add_body(
                        format!("xNURBS 4-Sided {cont} #{}", self.next_id),
                        BodyKind::NurbsGroup {
                            surfaces: vec![res.surface],
                            extra_mesh: None,
                        },
                    );
                    format!(
                        "Solved Adaptive xNURBS {cont} B-Spline #{new_id} ({} iters, G0={:.1e}, G1={:.2e}°, STEP ready)",
                        res.iterations, res.max_position_residual, res.max_g1_angle_deg
                    )
                } else {
                    let patch = build_multisided_xnurbs_patch(origin, sides, &cont, bubble, tension)?;
                    self.push_undo();
                    let new_id = self.add_body(
                        format!("xNURBS {sides}-Sided {cont} #{}", self.next_id),
                        BodyKind::MultiSided {
                            patch,
                            continuity: cont.clone(),
                            fillets: Vec::new(),
                        },
                    );
                    format!(
                        "Solved Genuine {sides}-Sided Várady-Salvi-Vaitkus xNURBS {cont} Patch #{new_id} (bubble={bubble:+.2})"
                    )
                }
            }
            "update_multisided" => {
                let id = json_u64(json, "id", 0);
                let bubble = json_f64(json, "bubble", 0.0).clamp(-2.5, 2.5);
                let fullness = json_f64(json, "fullness", 0.45).clamp(0.1, 1.4);
                let cont_opt = json_str(json, "continuity", "");
                let tan_scale = json_f64(json, "tangent_scale", 1.0);
                let opt_interior = json_bool(json, "optimize", false);
                let idx = self.find_idx(id)?;
                self.push_undo();
                if let BodyKind::MultiSided { patch, continuity, .. } = &mut self.bodies[idx].kind {
                    if !cont_opt.is_empty() {
                        let lvl = match cont_opt.as_str() {
                            "G0" => Continuity::G0,
                            "G1" => Continuity::G1,
                            _ => Continuity::G2,
                        };
                        patch.set_continuity_order(lvl);
                        *continuity = match lvl {
                            Continuity::G0 => "G0".into(),
                            Continuity::G1 => "G1".into(),
                            _ => "G2".into(),
                        };
                    }
                    if (tan_scale - 1.0).abs() > 1e-4 {
                        patch.scale_ribbon_tangents(None, tan_scale);
                    }
                    if opt_interior {
                        patch.optimize_interior();
                    } else {
                        let mut boundary_center = DVec3::ZERO;
                        for r in patch.ribbons() {
                            boundary_center += r.position.evaluate(0.5).point;
                        }
                        boundary_center = boundary_center / (patch.sides() as f64);
                        patch.center_point = boundary_center + DVec3::new(0.0, 0.0, bubble);
                    }
                    patch.fullness = fullness;
                    let (n_s, gap, _, g2_c) = patch.boundary_loop_report();
                    let cont_lbl = continuity.clone();
                    self.bodies[idx].cache = build_display_cache(&self.bodies[idx].kind);
                    format!(
                        "Updated {n_s}-Sided xNURBS #{id} ({cont_lbl}, G2={g2_c}/{n_s}, gap={gap:.1e}, bubble={bubble:+.2}, fullness={fullness:.2})"
                    )
                } else {
                    self.undo_stack.pop();
                    self.undo_ops.pop();
                    return Err("Selected body is not a multi-sided xNURBS patch".into());
                }
            }
            tool if crate::surface_tools::OPS.contains(&tool) => {
                crate::surface_tools::run(self, tool, json)?
            }
            "create_g2_fillet" => {
                let r0 = json_f64(json, "r_start", 0.65).clamp(0.15, 2.5);
                let r1 = json_f64(json, "r_end", r0).clamp(0.15, 2.5);
                let fullness = json_f64(json, "fullness", 0.85).clamp(0.4, 1.3);
                let angle_deg = json_f64(json, "angle_deg", 90.0).clamp(45.0, 145.0);
                let length = json_f64(json, "length", 4.5).clamp(1.0, 12.0);
                let origin = DVec3::new(
                    json_f64(json, "x", 0.0),
                    json_f64(json, "y", 0.0),
                    json_f64(json, "z", 1.2),
                );
                let ang = angle_deg.to_radians();
                let na = DVec3::Z;
                let nb = DVec3::new(0.0, ang.sin(), ang.cos()).normalize();
                let rad = if (r1 - r0).abs() > 1e-4 {
                    FilletRadius::Variable { start: r0, end: r1 }
                } else {
                    FilletRadius::Constant(r0)
                };
                let fillet = create_g2_class_a_fillet(
                    origin - DVec3::new(0.5 * length, 0.0, 0.0),
                    origin + DVec3::new(0.5 * length, 0.0, 0.0),
                    na,
                    nb,
                    rad,
                    fullness,
                )
                .map_err(|e| format!("Class-A G2 Fillet failed: {e}"))?;
                self.push_undo();
                let new_id = self.add_body(
                    format!("Class-A G2 Fillet R{r0:.2}→{r1:.2}"),
                    BodyKind::BezierGroup {
                        patches: vec![fillet],
                        continuity: "G2".into(),
                    },
                );
                format!(
                    "Created Single-Span Deg-5 Class-A G2 Curvature Fillet #{new_id} (R={r0:.2}→{r1:.2}, fullness={fullness:.2})"
                )
            }
            "create_setback_blend" => {
                let radius = json_f64(json, "radius", 0.55).clamp(0.2, 1.4);
                let setback = json_f64(json, "setback", (radius * 1.8).max(radius)).clamp(radius, 2.2);
                let edge_len = json_f64(json, "edge_length", (setback + 1.8).max(3.0)).clamp(setback + 0.5, 8.0);
                let corner = DVec3::new(
                    json_f64(json, "x", 1.5),
                    json_f64(json, "y", 1.5),
                    json_f64(json, "z", 2.5),
                );
                let res = create_box_corner_setback_blend(corner, edge_len, radius, setback)
                    .map_err(|e| format!("Setback Corner Blend failed: {e}"))?;
                let sides = res.vertex_cap.sides();
                self.push_undo();
                let new_id = self.add_body(
                    format!("Setback {sides}-Sided Corner Blend"),
                    BodyKind::MultiSided {
                        patch: res.vertex_cap,
                        continuity: "G2".into(),
                        fillets: res.edge_fillets.to_vec(),
                    },
                );
                format!(
                    "Created Várady-Rockwood {sides}-Sided Setback Corner Blend #{new_id} (R={radius:.2}, setback={setback:.2})"
                )
            }
            // ======================== Assets Library (Outliner Assets Tab) ========================
            "spawn_asset" => {
                let key = json_str(json, "key", "hex_bolt");
                let pos = DVec3::new(
                    json_f64(json, "x", 0.0),
                    json_f64(json, "y", 0.0),
                    json_f64(json, "z", 0.0),
                );
                let (label, mut kind) = if let Some(custom) = self.custom_assets.iter().find(|a| a.key == key) {
                    (custom.name.clone(), custom.kind.clone())
                } else {
                    let f1 = self.alloc_feature();
                    let f2 = self.alloc_feature();
                    build_builtin_asset(&key, f1, f2)?
                };
                if pos.length_squared() > 1e-12 {
                    translate_body_kind(&mut kind, pos);
                }
                self.push_undo();
                let new_id = self.add_body(label.clone(), kind);
                format!("Spawned Asset '{label}' -> #{new_id}")
            }
            "save_asset" => {
                let id = json_u64(json, "id", 0);
                let idx = self.find_idx(id)?;
                let raw_name = json_str(json, "name", "");
                let name = if raw_name.trim().is_empty() {
                    self.bodies[idx].name.clone()
                } else {
                    raw_name.trim().to_string()
                };
                let category = json_str(json, "category", "Custom");
                let mut kind = self.bodies[idx].kind.clone();
                let center = (self.bodies[idx].cache.aabb_min + self.bodies[idx].cache.aabb_max) * 0.5;
                translate_body_kind(&mut kind, -DVec3::new(center.x, center.y, self.bodies[idx].cache.aabb_min.z));
                let key = format!("user_{}_{}", sanitize_stem(&name), self.custom_assets.len() + 1);
                self.custom_assets.push(SavedAsset {
                    key: key.clone(),
                    name: name.clone(),
                    category,
                    kind,
                });
                format!("Saved '{name}' to Assets Library (click in Assets tab to reuse)")
            }
            "delete_asset" => {
                let key = json_str(json, "key", "");
                let before = self.custom_assets.len();
                self.custom_assets.retain(|a| a.key != key);
                if self.custom_assets.len() == before {
                    return Err("Only custom user assets can be removed".into());
                }
                format!("Removed custom asset '{key}'")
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
        let has_curved_trimmed = !imp.trimmed_faces.is_empty()
            && imp.trimmed_faces.iter().any(|&fid| {
                imp.trimmed_brep
                    .faces
                    .get(fid)
                    .is_some_and(|f| !matches!(f.surface, SurfaceGeom::Plane(_)))
            });
        let unit_note = if (imp.length_scale_to_mm - 1.0).abs() > 1e-6 {
            format!(" · units {}→mm", imp.unit_name)
        } else {
            String::new()
        };
        let asm_note = if imp.assembly_instances > 1 {
            format!(" · {} assembly instances", imp.assembly_instances)
        } else {
            String::new()
        };
        let dropped_note = if imp.dropped_faces > 0 {
            format!(" · WARNING: {} face(s) could not be read and are missing", imp.dropped_faces)
        } else {
            String::new()
        };
        let mut added = 0usize;
        self.push_undo();
        if has_curved_trimmed {
            let name = imp
                .product_name
                .as_deref()
                .filter(|s| !s.is_empty())
                .unwrap_or(filename);
            for (i, faces) in imp.trimmed_bodies.iter().enumerate() {
                let label = if i == 0 {
                    format!("{name} (STEP Curved)")
                } else {
                    format!("{name} Solid #{} (STEP Curved)", i + 1)
                };
                let source = imported_solid(&imp.trimmed_brep, faces.clone());
                let mut tbrep = TrimmedBRep::new();
                let solid =
                    copy_trimmed_solid_into(&imp.trimmed_brep, &source, &mut tbrep, FeatureId(1));
                self.add_body(label, BodyKind::CurvedTrimmed { tbrep, solid });
                added += 1;
            }
        } else {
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
        }
        if !imp.nurbs_surfaces.is_empty() && !has_curved_trimmed {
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
        // Also import analytical STEP CYLINDRICAL_SURFACE / SPHERICAL_SURFACE primitives when no B-Rep solid captured them
        if added == 0 {
            for (ci, cyl) in imp.cylinders.into_iter().enumerate() {
                let mut tbrep = TrimmedBRep::new();
                let solid = create_trimmed_cylinder_with_frame(
                    &mut tbrep,
                    cyl.frame,
                    cyl.radius,
                    cyl.height.max(1.0),
                    FeatureId(1),
                );
                self.add_body(
                    format!("{filename} Cylinder #{}", ci + 1),
                    BodyKind::CurvedTrimmed { tbrep, solid },
                );
                added += 1;
            }
            for (si, sph) in imp.spheres.into_iter().enumerate() {
                let mut tbrep = TrimmedBRep::new();
                let solid = create_trimmed_sphere(&mut tbrep, sph.frame.origin, sph.radius, FeatureId(1));
                self.add_body(
                    format!("{filename} Sphere #{}", si + 1),
                    BodyKind::CurvedTrimmed { tbrep, solid },
                );
                added += 1;
            }
        }
        if added == 0 {
            self.undo_stack.pop();
            self.undo_ops.pop();
            return Err("No supported B-Rep solids, B-Spline surfaces, or analytic primitives found in STEP file".into());
        }
        let added_snaps: Vec<SceneBody> = self.bodies[self.bodies.len() - added..].to_vec();
        let msg = format!(
            "Imported STEP '{filename}' -> {added} live kernel object(s){unit_note}{asm_note}{dropped_note}"
        );
        self.stamp_last_op("import_step", format!("STEP: {filename}"));
        self.record_parametric_feature(
            "import_step",
            format!("STEP: {filename}"),
            FeatureRecipe::SnapshotBodies {
                bodies: added_snaps,
            },
        );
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
            BodyKind::Curve3D { .. } => {
                Err("3D curves export to 2D .SVG, or Extrude/Loft/Sweep into STEP solids & surfaces".into())
            }
            BodyKind::NurbsGroup { surfaces, .. } => {
                let refs: Vec<&NurbsSurface> = surfaces.iter().collect();
                Ok((stem.clone(), export_nurbs_surfaces_step(&stem, &refs)))
            }
            BodyKind::BezierGroup { patches, .. } => {
                let refs: Vec<&BezierSurface> = patches.iter().collect();
                Ok((stem.clone(), export_bezier_surfaces_step(&stem, &refs)))
            }
            BodyKind::MultiSided { fillets, .. } => {
                if fillets.is_empty() {
                    Err("N-sided transfinite patches export to GLB / STL / OBJ / SVG".into())
                } else {
                    let refs: Vec<&BezierSurface> = fillets.iter().collect();
                    Ok((stem.clone(), export_bezier_surfaces_step(&stem, &refs)))
                }
            }
            BodyKind::SubdCage { net, levels, .. } => {
                let poly = subd_to_polynomial_g2_patches(net, *levels)
                    .map_err(|e| format!("SubD polynomial export failed: {e:?}"))?;
                let refs: Vec<&BezierSurface> = poly.patches.iter().collect();
                Ok((stem.clone(), export_bezier_surfaces_step(&stem, &refs)))
            }
            BodyKind::SdfField(_) => Err("SDF voxel meshes export to STL / GLB / OBJ / 3MF / PLY (not analytic STEP)".into()),
            BodyKind::PolygonMesh { .. } => Err("Polygon meshes export to STL / GLB / OBJ / 3MF / PLY (convert to B-Rep first for STEP)".into()),
        }
    }

    /// Exports a hidden-line technical 2D vector drawing (`.svg`) projected from the camera `(yaw, pitch)`.
    /// Performs ray-triangle occlusion tests to separate crisp solid visible edges from dashed hidden lines!
    pub fn export_svg(
        &self,
        id: Option<u64>,
        yaw: f64,
        pitch: f64,
        include_hidden: bool,
    ) -> Result<(String, String), String> {
        let list: Vec<&SceneBody> = if let Some(bid) = id {
            self.bodies.iter().filter(|b| b.id == bid).collect()
        } else {
            self.bodies.iter().filter(|b| b.in_scene()).collect()
        };
        if list.is_empty() {
            return Err("No visible geometry to export as SVG".into());
        }
        let stem = if list.len() == 1 {
            sanitize_stem(&list[0].name)
        } else {
            "aether_studio_drawing".into()
        };

        // Match the WebGL2 camera basis: eye dir from target = (cos(pitch)*sin(yaw), -cos(pitch)*cos(yaw), sin(pitch))
        let view_dir = DVec3::new(pitch.cos() * yaw.sin(), -pitch.cos() * yaw.cos(), pitch.sin()).normalize();
        let up_hint = if view_dir.z.abs() > 0.98 { DVec3::Y } else { DVec3::Z };
        let right = up_hint.cross(view_dir).normalize();
        let cam_up = view_dir.cross(right).normalize();

        // Collect all scene triangles for occlusion testing & all edge segments to draw
        let mut occ_tris: Vec<[DVec3; 3]> = Vec::new();
        let mut segs: Vec<([DVec3; 2], bool)> = Vec::new();
        let mut all_pts: Vec<DVec3> = Vec::new();
        for b in &list {
            for &[ia, ib, ic] in &b.cache.triangles {
                if let (Some(&a), Some(&bb), Some(&c)) = (
                    b.cache.positions.get(ia as usize),
                    b.cache.positions.get(ib as usize),
                    b.cache.positions.get(ic as usize),
                ) {
                    occ_tris.push([a, bb, c]);
                }
            }
            if !b.cache.edge_lines.is_empty() {
                for &[a, bb] in &b.cache.edge_lines {
                    segs.push(([a, bb], false));
                    all_pts.push(a);
                    all_pts.push(bb);
                }
                for &[a, bb] in &b.cache.tangent_edge_lines {
                    segs.push(([a, bb], true));
                    all_pts.push(a);
                    all_pts.push(bb);
                }
            } else {
                for &p in &b.cache.positions {
                    all_pts.push(p);
                }
            }
        }
        if segs.is_empty() {
            return Err("No sharp edges or curves visible for 2D SVG technical projection".into());
        }

        // Compute 2D projected bounding box
        let proj = |p: DVec3| -> (f64, f64, f64) { (p.dot(right), p.dot(cam_up), p.dot(view_dir)) };
        let mut min_x = f64::INFINITY;
        let mut max_x = f64::NEG_INFINITY;
        let mut min_y = f64::INFINITY;
        let mut max_y = f64::NEG_INFINITY;
        let mut max_depth = f64::NEG_INFINITY;
        for &p in &all_pts {
            let (px, py, pz) = proj(p);
            min_x = min_x.min(px);
            max_x = max_x.max(px);
            min_y = min_y.min(py);
            max_y = max_y.max(py);
            max_depth = max_depth.max(pz);
        }
        let span_x = (max_x - min_x).max(1e-3);
        let span_y = (max_y - min_y).max(1e-3);
        let width = 1000.0;
        let height = 700.0;
        let pad = 64.0;
        let scale = ((width - 2.0 * pad) / span_x).min((height - 2.0 * pad) / span_y);
        let cx = 0.5 * (min_x + max_x);
        let cy = 0.5 * (min_y + max_y);
        let to_svg = |p: DVec3| -> (f64, f64) {
            let (px, py, _) = proj(p);
            (width * 0.5 + (px - cx) * scale, height * 0.5 - (py - cy) * scale)
        };

        // Precompute triangle 2D AABBs in camera (right, cam_up) space for fast ray pruning
        let tri_boxes: Vec<(f64, f64, f64, f64)> = occ_tris
            .iter()
            .map(|t| {
                let (ax, ay, _) = proj(t[0]);
                let (bx, by, _) = proj(t[1]);
                let (cx2, cy2, _) = proj(t[2]);
                (
                    ax.min(bx).min(cx2),
                    ax.max(bx).max(cx2),
                    ay.min(by).min(cy2),
                    ay.max(by).max(cy2),
                )
            })
            .collect();

        let is_occluded = |pt: DVec3| -> bool {
            let (px, py, pz) = proj(pt);
            // Cast orthographic ray from pt toward +view_dir (towards viewer)
            let ray_orig = pt + view_dir * 1e-3;
            for (ti, t) in occ_tris.iter().enumerate() {
                let (mnx, mxx, mny, mxy) = tri_boxes[ti];
                if px < mnx - 1e-4 || px > mxx + 1e-4 || py < mny - 1e-4 || py > mxy + 1e-4 {
                    continue;
                }
                if let Some(hit_t) = ray_tri_intersect(ray_orig, view_dir, t[0], t[1], t[2])
                    && hit_t > 2e-3
                    && pz + hit_t <= max_depth + 1.0
                {
                    return true;
                }
            }
            false
        };

        let mut visible_lines = Vec::new();
        let mut tangent_lines = Vec::new();
        let mut hidden_lines = Vec::new();
        for ([a, b], is_tangent) in segs {
            let len = (b - a).length();
            let subs = ((len * 2.5).ceil() as usize).clamp(1, 6);
            for k in 0..subs {
                let t0 = k as f64 / subs as f64;
                let t1 = (k + 1) as f64 / subs as f64;
                let p0 = a + (b - a) * t0;
                let p1 = a + (b - a) * t1;
                let mid = (p0 + p1) * 0.5;
                let (x0, y0) = to_svg(p0);
                let (x1, y1) = to_svg(p1);
                if (x1 - x0).hypot(y1 - y0) < 0.2 {
                    continue;
                }
                if is_occluded(mid) {
                    if include_hidden && !is_tangent {
                        hidden_lines.push((x0, y0, x1, y1));
                    }
                } else if is_tangent {
                    tangent_lines.push((x0, y0, x1, y1));
                } else {
                    visible_lines.push((x0, y0, x1, y1));
                }
            }
        }

        let mut svg = String::with_capacity((visible_lines.len() + hidden_lines.len()) * 64 + 1024);
        let _ = writeln!(
            svg,
            r#"<?xml version="1.0" encoding="UTF-8"?>"#
        );
        let _ = writeln!(
            svg,
            r#"<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 {width:.0} {height:.0}" width="{width:.0}" height="{height:.0}">"#
        );
        let _ = writeln!(
            svg,
            r##"  <rect width="100%" height="100%" fill="#ffffff"/>"##
        );
        let _ = writeln!(
            svg,
            r##"  <rect x="16" y="16" width="968" height="668" fill="none" stroke="#cbd5e1" stroke-width="1"/>"##
        );
        if include_hidden && !hidden_lines.is_empty() {
            let _ = writeln!(
                svg,
                r##"  <g id="hidden-lines" fill="none" stroke="#94a3b8" stroke-width="0.9" stroke-dasharray="5,4" stroke-linecap="round">"##
            );
            for (x0, y0, x1, y1) in &hidden_lines {
                let _ = writeln!(svg, r#"    <line x1="{x0:.2}" y1="{y0:.2}" x2="{x1:.2}" y2="{y1:.2}"/>"#);
            }
            let _ = writeln!(svg, "  </g>");
        }
        if !tangent_lines.is_empty() {
            let _ = writeln!(
                svg,
                r##"  <g id="tangent-lines" fill="none" stroke="#64748b" stroke-width="0.65" stroke-linecap="round">"##
            );
            for (x0, y0, x1, y1) in &tangent_lines {
                let _ = writeln!(svg, r#"    <line x1="{x0:.2}" y1="{y0:.2}" x2="{x1:.2}" y2="{y1:.2}"/>"#);
            }
            let _ = writeln!(svg, "  </g>");
        }
        let _ = writeln!(
            svg,
            r##"  <g id="visible-lines" fill="none" stroke="#0f172a" stroke-width="1.5" stroke-linecap="round" stroke-linejoin="round">"##
        );
        for (x0, y0, x1, y1) in &visible_lines {
            let _ = writeln!(svg, r#"    <line x1="{x0:.2}" y1="{y0:.2}" x2="{x1:.2}" y2="{y1:.2}"/>"#);
        }
        let _ = writeln!(svg, "  </g>");
        let _ = writeln!(
            svg,
            r##"  <text x="28" y="672" font-family="ui-monospace,Consolas,monospace" font-size="11" fill="#475569">Aether Studio 2D Hidden-Line Export · {} · visible={} hidden={}</text>"##,
            stem,
            visible_lines.len(),
            hidden_lines.len()
        );
        let _ = writeln!(svg, "</svg>");
        Ok((stem, svg))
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
        let nrm_opt = if nrm.len() == pos.len() { Some(nrm.as_slice()) } else { None };
        let out = export_mesh_obj(&stem, &pos, nrm_opt, &tris);
        Ok((stem, out))
    }

    /// Exports a specific body (or all visible bodies merged) to a PKZIP `.3mf` OPC package.
    pub fn export_3mf(&self, id: Option<u64>) -> Result<(String, Vec<u8>), String> {
        let (stem, (pos, _nrm, tris)) = self.collect_mesh_for_export(id)?;
        Ok((stem.clone(), export_mesh_3mf_zip(&stem, &pos, &tris)))
    }

    /// Exports a specific body (or all visible bodies merged) to Stanford `.ply` (binary or ASCII).
    pub fn export_ply(&self, id: Option<u64>, binary: bool) -> Result<(String, Vec<u8>), String> {
        let (stem, (pos, _nrm, tris)) = self.collect_mesh_for_export(id)?;
        let bytes = if binary {
            export_mesh_ply_binary(&pos, None, &tris)
        } else {
            export_mesh_ply_ascii(&pos, None, &tris).into_bytes()
        };
        Ok((stem, bytes))
    }

    /// Exports NURBS / Class-A surfaces & curves to strict 80-column IGES 5.3 (`.igs`).
    pub fn export_iges(&self, id: Option<u64>) -> Result<(String, String), String> {
        let body = self
            .select_export_body(id)
            .ok_or_else(|| "No visible geometry to export as IGES 5.3".to_string())?;
        let stem = sanitize_stem(&body.name);
        let mut owned_trimmed: Vec<TrimmedNurbsSurface> = Vec::new();
        let mut owned_surfs: Vec<NurbsSurface> = Vec::new();
        let mut owned_curves: Vec<NurbsCurve> = Vec::new();
        match &body.kind {
            BodyKind::NurbsGroup { surfaces, .. } => owned_surfs.extend(surfaces.iter().cloned()),
            BodyKind::BezierGroup { patches, .. } => {
                owned_surfs.extend(patches.iter().map(BezierSurface::to_nurbs));
            }
            BodyKind::Curve3D { curve, .. } => owned_curves.push(curve.clone()),
            BodyKind::SubdCage { net, levels, .. } => {
                let poly = subd_to_polynomial_g2_patches(net, *levels)
                    .map_err(|e| format!("SubD IGES export failed: {e:?}"))?;
                owned_surfs.extend(poly.patches.iter().map(BezierSurface::to_nurbs));
            }
            BodyKind::SolidBRep { brep, solid } => {
                // Convert every planar B-Rep face bbox into a bilinear NURBS surface patch
                if let Some(s) = brep.solids.get(*solid) {
                    for &fid in &s.faces {
                        if let Some(face) = brep.faces.get(fid)
                            && face.vertices.len() >= 3
                        {
                            let pts: Vec<DVec3> = face
                                .vertices
                                .iter()
                                .filter_map(|&vid| brep.vertices.get(vid).map(|v| v.point))
                                .collect();
                            if pts.len() >= 3 {
                                let p0 = pts[0];
                                let p1 = pts[1];
                                let p2 = pts[2];
                                let p3 = if pts.len() >= 4 { pts[3] } else { p2 };
                                if let Ok(bz) = BezierSurface::new(1, 1, vec![p0, p3, p1, p2]) {
                                    owned_surfs.push(bz.to_nurbs());
                                }
                            }
                        }
                    }
                }
            }
            BodyKind::CurvedTrimmed { tbrep, solid } => {
                owned_trimmed = trimmed_nurbs_faces(tbrep, solid)?;
            }
            _ => {}
        }
        if owned_surfs.is_empty() && owned_trimmed.is_empty() && owned_curves.is_empty() {
            return Err("Select a NURBS, Class-A, SubD, Curve, or B-Rep body to export IGES 5.3".into());
        }
        let s_refs: Vec<&NurbsSurface> = owned_surfs.iter().collect();
        let t_refs: Vec<&TrimmedNurbsSurface> = owned_trimmed.iter().collect();
        let c_refs: Vec<&NurbsCurve> = owned_curves.iter().collect();
        let model = NurbsModelRef { surfaces: &s_refs, trimmed: &t_refs, curves: &c_refs };
        Ok((stem.clone(), export_nurbs_model_iges(&stem, &model)))
    }

    /// Exports the selected solid to native CRC32-verified binary `.aetherb`.
    pub fn export_aetherb(&self, id: Option<u64>) -> Result<(String, Vec<u8>), String> {
        let body = self
            .select_export_body(id)
            .ok_or_else(|| "Select a B-Rep or Curved Solid to save as .aetherb".to_string())?;
        let stem = sanitize_stem(&body.name);
        match &body.kind {
            BodyKind::SolidBRep { brep, solid } => encode_brep_solid_binary(brep, *solid)
                .map(|bytes| (stem, bytes))
                .map_err(|e| format!("Binary .aetherb export failed: {e}")),
            BodyKind::CurvedTrimmed { tbrep, solid } => encode_trimmed_solid_binary(tbrep, solid)
                .map(|bytes| (stem, bytes))
                .map_err(|e| format!("Binary .aetherb export failed: {e}")),
            _ => Err("Native .aetherb saves exact B-Rep or Curved Trimmed solids".into()),
        }
    }

    /// Imports a CRC32-verified binary `.aetherb` solid (`SolidBRep` or `CurvedTrimmed`).
    pub fn import_aetherb_bytes(&mut self, name: &str, bytes: &[u8]) -> Result<String, String> {
        let t0 = Instant::now();
        if let Ok((brep, sid)) = decode_brep_solid_binary(bytes) {
            let id = self.insert_brep_solid(name, brep, sid);
            self.last_ms = t0.elapsed().as_secs_f64() * 1000.0;
            return Ok(format!("Opened .aetherb B-Rep solid '{name}' (#{id})"));
        }
        if let Ok((tbrep, solid)) = decode_trimmed_solid_binary(bytes) {
            self.push_undo();
            let kind = BodyKind::CurvedTrimmed { tbrep, solid };
            let cache = build_display_cache(&kind);
            let id = self.alloc_id();
            let color = self.next_color();
            self.bodies.push(SceneBody {
                id,
                name: name.to_string(),
                visible: true,
                locked: false,
                group: None,
                color,
                material: PbrMaterialPreset::Default,
                kind,
                cache,
                inside: None,
            });
            self.record_import(&format!("Import: {name}"), self.bodies.len() - 1);
            self.last_ms = t0.elapsed().as_secs_f64() * 1000.0;
            return Ok(format!("Opened .aetherb Curved Solid '{name}' (#{id})"));
        }
        Err("Failed to decode .aetherb file (invalid header or CRC32 checksum mismatch)".into())
    }

    /// Imports rational NURBS surfaces and curves from an IGES 5.3 (`.igs` / `.iges`) file.
    pub fn import_iges_text(&mut self, name: &str, text: &str) -> Result<String, String> {
        let t0 = Instant::now();
        let imp = import_iges_file(text).map_err(|e| format!("IGES import failed: {e}"))?;
        if imp.surfaces.is_empty() && imp.trimmed.is_empty() && imp.curves.is_empty() {
            return Err("IGES file contained no NURBS surfaces (128, 144) or curves (126)".into());
        }
        self.push_undo();
        let first = self.bodies.len();
        let mut added = 0usize;
        if !imp.surfaces.is_empty() {
            let kind = BodyKind::NurbsGroup {
                surfaces: imp.surfaces,
                extra_mesh: None,
            };
            let cache = build_display_cache(&kind);
            let id = self.alloc_id();
            let color = self.next_color();
            self.bodies.push(SceneBody {
                id,
                name: format!("{name} (IGES Surfs)"),
                visible: true,
                locked: false,
                group: None,
                color,
                material: PbrMaterialPreset::Default,
                kind,
                cache,
                inside: None,
            });
            added += 1;
        }
        if !imp.trimmed.is_empty() {
            let mut tbrep = TrimmedBRep::new();
            let mut faces = Vec::new();
            for t in imp.trimmed {
                faces.push(tbrep.add_trimmed_face_with_loops(
                    SurfaceGeom::Nurbs(t.surface),
                    t.outer_loop.points_uv,
                    t.inner_loops.into_iter().map(|l| l.points_uv).collect(),
                    true,
                    FeatureId(1),
                    kernel_brep::ProvenanceOp::Created,
                    Vec::new(),
                    "iges_trimmed_face",
                ));
            }
            let solid = imported_solid(&tbrep, faces);
            self.add_body(
                format!("{name} (IGES Trimmed)"),
                BodyKind::CurvedTrimmed { tbrep, solid },
            );
            added += 1;
        }
        for (ci, curve) in imp.curves.into_iter().enumerate() {
            let (t0, t1) = curve.domain();
            let closed = (curve.evaluate(t0).point - curve.evaluate(t1).point).length() < 1e-4;
            let kind = BodyKind::Curve3D { curve, closed };
            let cache = build_display_cache(&kind);
            let id = self.alloc_id();
            let color = self.next_color();
            self.bodies.push(SceneBody {
                id,
                name: format!("{name} Curve {}", ci + 1),
                visible: true,
                locked: false,
                group: None,
                color,
                material: PbrMaterialPreset::Default,
                kind,
                cache,
                inside: None,
            });
            added += 1;
        }
        self.last_ms = t0.elapsed().as_secs_f64() * 1000.0;
        let skipped: usize = imp.skipped.values().sum();
        let problems = imp.warnings.len() + skipped;
        let note = if problems > 0 {
            format!(" · WARNING: {problems} item(s) could not be read fully")
        } else {
            String::new()
        };
        self.record_import(&format!("IGES: {name}"), first);
        let msg = format!("Imported IGES 5.3 '{name}' ({added} body/bodies){note}");
        self.last_message = msg.clone();
        Ok(msg)
    }

    /// Imports an indexed triangle mesh from Wavefront `.obj` text.
    pub fn import_obj_text(&mut self, name: &str, text: &str) -> Result<String, String> {
        let mesh = import_mesh_obj(text);
        if mesh.positions.is_empty() || mesh.triangles.is_empty() {
            return Err("OBJ file contained no valid vertices or faces".into());
        }
        let n_tris = mesh.triangles.len();
        let id = self.insert_polygon_mesh(name, mesh.positions, mesh.normals, mesh.triangles, "Wavefront OBJ");
        Ok(format!("Imported OBJ '{name}' (#{id}, {n_tris} tris)"))
    }

    /// Imports an indexed triangle mesh from Stanford `.ply` (ASCII or Binary Little-Endian).
    pub fn import_ply_bytes(&mut self, name: &str, bytes: &[u8]) -> Result<String, String> {
        let mesh = import_mesh_ply(bytes).map_err(|e| format!("PLY import failed: {e}"))?;
        if mesh.positions.is_empty() || mesh.triangles.is_empty() {
            return Err("PLY file contained no valid vertices or faces".into());
        }
        let n_tris = mesh.triangles.len();
        let id = self.insert_polygon_mesh(name, mesh.positions, mesh.normals, mesh.triangles, "Stanford PLY");
        Ok(format!("Imported PLY '{name}' (#{id}, {n_tris} tris)"))
    }

    fn select_export_body(&self, id: Option<u64>) -> Option<&SceneBody> {
        if let Some(bid) = id {
            self.bodies.iter().find(|b| b.id == bid)
        } else {
            self.bodies.iter().find(|b| b.in_scene() && b.cache.has_step)
                .or_else(|| self.bodies.iter().find(|b| b.in_scene()))
        }
    }

    fn collect_mesh_for_export(
        &self,
        id: Option<u64>,
    ) -> Result<(String, IndexedMeshData), String> {
        let list: Vec<&SceneBody> = if let Some(bid) = id {
            self.bodies.iter().filter(|b| b.id == bid).collect()
        } else {
            self.bodies.iter().filter(|b| b.in_scene()).collect()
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

    pub(crate) fn find_idx(&self, id: u64) -> Result<usize, String> {
        self.bodies
            .iter()
            .position(|b| b.id == id)
            .ok_or_else(|| format!("Body #{id} not found"))
    }

    /// Serializes the entire scene (including packed binary buffers & face metadata) to JSON for tests.
    #[cfg(test)]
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
            let comb_b64 = pack_cage_lines(&c.comb_lines);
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
                BodyKind::Curve3D { closed, .. } => {
                    format!(r#","closed":{closed}"#)
                }
                BodyKind::BezierGroup { continuity, .. } => {
                    format!(r#","continuity":"{}""#, escape_js(continuity))
                }
                BodyKind::MultiSided { patch, continuity, .. } => {
                    let mut bc = DVec3::ZERO;
                    for r in patch.ribbons() {
                        bc += r.position.evaluate(0.5).point;
                    }
                    bc = bc / (patch.sides() as f64);
                    let bubble = patch.center_point.z - bc.z;
                    format!(
                        r#","sides":{},"continuity":"{}","fullness":{:.3},"bubble":{:.3}"#,
                        patch.sides(),
                        escape_js(continuity),
                        patch.fullness,
                        bubble
                    )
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
                r#"{{"id":{},"name":"{}","badge":"{}","rep":{{"pill":"{}","cat":"{}","title":"{}","topo":"{}","math":"{}","ops":"{}","rgb":[{:.3},{:.3},{:.3}]}},"visible":{},"locked":{},"group":{},"color":[{:.3},{:.3},{:.3}],"has_step":{},"verts":{},"tris":{},"aabb":[{:.3},{:.3},{:.3},{:.3},{:.3},{:.3}],"metrics":{},"faces":{},"pick_edges":{},"pos":"{}","nrm":"{}","kh":"{}","idx":"{}","tface":"{}","edges":"{}","cage":"{}","combs":"{}","cvs":"{}"{}}}"#,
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
                comb_b64,
                cvs_b64,
                extra_props
            );
        }
        bodies_json.push(']');

        let mut assets_json = String::from("[");
        let builtins = [
            ("hex_bolt", "M8 Hex Bolt", "Fasteners", "SOLID · BREP"),
            ("flange", "4-Hole Mounting Flange", "Mechanical", "SOLID · BREP"),
            ("gusset", "Structural Rib Gusset", "Brackets", "SOLID · BREP"),
            ("bearing_ring", "Bearing Race Ring", "Rotary", "NURBS"),
            ("slot_plate", "Slotted Mounting Plate", "Plates", "SOLID · BREP"),
        ];
        for (ai, (k, n, cat, pill)) in builtins.iter().enumerate() {
            if ai > 0 {
                assets_json.push(',');
            }
            let _ = write!(
                assets_json,
                r#"{{"key":"{k}","name":"{n}","cat":"{cat}","pill":"{pill}","builtin":true}}"#
            );
        }
        for a in &self.custom_assets {
            let _ = write!(
                assets_json,
                r#",{{"key":"{}","name":"{}","cat":"{}","pill":"{}","builtin":false}}"#,
                escape_js(&a.key),
                escape_js(&a.name),
                escape_js(&a.category),
                escape_js(a.kind.rep_info().pill)
            );
        }
        assets_json.push(']');

        format!(
            r#"{{"ok":true,"message":"{}","ms":{:.2},"can_undo":{},"can_redo":{},"assets":{},"bodies":{}}}"#,
            escape_js(&self.last_message),
            self.last_ms,
            !self.undo_stack.is_empty(),
            !self.redo_stack.is_empty(),
            assets_json,
            bodies_json
        )
    }
}

// ============================= Direct-Modeling Kernel Helpers =============================

pub(crate) fn build_display_cache(kind: &BodyKind) -> DisplayCache {
    match kind {
        BodyKind::SolidBRep { brep, solid } => build_brep_cache(brep, *solid),
        BodyKind::CurvedTrimmed { tbrep, solid } => build_trimmed_cache(tbrep, solid),
        BodyKind::Curve3D { curve, closed } => build_curve_cache(curve, *closed),
        BodyKind::NurbsGroup {
            surfaces,
            extra_mesh,
        } => build_nurbs_cache(surfaces, extra_mesh.as_ref()),
        BodyKind::BezierGroup {
            patches,
            continuity,
        } => build_bezier_cache(patches, continuity),
        BodyKind::MultiSided {
            patch,
            continuity,
            fillets,
        } => build_multisided_cache(patch, continuity, fillets),
        BodyKind::SubdCage {
            net,
            levels,
            polynomial,
        } => build_subd_cache(net, *levels, *polynomial),
        BodyKind::SdfField(spec) => build_sdf_cache(spec),
        BodyKind::PolygonMesh {
            positions,
            normals,
            triangles,
            source,
        } => build_polygon_mesh_cache(positions, normals, triangles, source),
    }
}

fn build_polygon_mesh_cache(
    positions: &[DVec3],
    normals: &[DVec3],
    triangles: &[[u32; 3]],
    source: &str,
) -> DisplayCache {
    let mut nrms = if normals.len() == positions.len() {
        normals.to_vec()
    } else {
        vec![DVec3::ZERO; positions.len()]
    };
    let mut tri_normals = Vec::with_capacity(triangles.len());
    for &[a, b, c] in triangles {
        let (au, bu, cu) = (a as usize, b as usize, c as usize);
        if au < positions.len() && bu < positions.len() && cu < positions.len() {
            let n = (positions[bu] - positions[au]).cross(positions[cu] - positions[au]);
            if normals.len() != positions.len() {
                nrms[au] += n;
                nrms[bu] += n;
                nrms[cu] += n;
            }
            let len = n.length();
            tri_normals.push(if len > 1e-14 { n / len } else { DVec3::Z });
        } else {
            tri_normals.push(DVec3::Z);
        }
    }
    for n in &mut nrms {
        let l = n.length();
        *n = if l > 1e-14 { *n / l } else { DVec3::Z };
    }

    // Extract sharp crease / open boundary edges for crisp CAD wireframe silhouettes
    let mut edge_faces: HashMap<(u32, u32), Vec<usize>> = HashMap::new();
    for (ti, &[a, b, c]) in triangles.iter().enumerate() {
        for (u, v) in [(a, b), (b, c), (c, a)] {
            let k = if u < v { (u, v) } else { (v, u) };
            edge_faces.entry(k).or_default().push(ti);
        }
    }
    let mut edge_lines = Vec::new();
    for (&(u, v), inc) in &edge_faces {
        let is_crease = inc.len() != 2 || tri_normals[inc[0]].dot(tri_normals[inc[1]]) < 0.84;
        if is_crease && (u as usize) < positions.len() && (v as usize) < positions.len() {
            edge_lines.push([positions[u as usize], positions[v as usize]]);
        }
    }

    let (aabb_min, aabb_max) = compute_aabb(positions);
    let mp = compute_mass_properties(positions, triangles, 1.0);
    let metrics = vec![
        ("Source".into(), source.to_string()),
        ("Vertices".into(), positions.len().to_string()),
        ("Triangles".into(), triangles.len().to_string()),
        ("Volume".into(), format!("{:.3}", mp.volume.abs())),
        ("Surface Area".into(), format!("{:.3}", mp.surface_area)),
    ];

    DisplayCache {
        positions: positions.to_vec(),
        normals: nrms,
        curvatures_kh: vec![(0.0, 0.0); positions.len()],
        triangles: triangles.to_vec(),
        tri_face_idx: vec![-1; triangles.len()],
        edge_lines,
        tangent_edge_lines: Vec::new(),
        cage_lines: Vec::new(),
        comb_lines: Vec::new(),
        cv_points: Vec::new(),
        faces_meta: Vec::new(),
        edges_meta: Vec::new(),
        aabb_min,
        aabb_max,
        metrics,
        has_step: false,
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

    // Pass 1: accumulate deduplicated incident face normals (and surface group tags) per quantized
    // 3D vertex for true analytical-quality CAD shading:
    // - Planar faces (`surface_group == 0`) ALWAYS keep their exact flat normal (zero wall pillowing).
    // - Curved surfaces (`surface_group > 0`) snap tangent boundary vertices to the exact adjacent
    //   planar wall normal (`G1` exact!) and average deduplicated unique strip normals elsewhere
    //   (eliminating BSP coplanar-split normal bias and specular Mach bands!).
    let mut vert_face_normals: HashMap<QuantPt, Vec<(DVec3, u64)>> = HashMap::new();
    if let Some(solid) = brep.solids.get(solid_id) {
        for &fid in &solid.faces {
            let Some(face) = brep.faces.get(fid) else {
                continue;
            };
            let n = face.normal.normalize();
            let sg = face.surface_group;
            for &vid in &face.vertices {
                if let Some(v) = brep.vertices.get(vid) {
                    let list = vert_face_normals.entry(qpt(v.point)).or_default();
                    if !list.iter().any(|&(en, esg)| esg == sg && en.dot(n) > 0.9999) {
                        list.push((n, sg));
                    }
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
            let face_sg = face.surface_group;
            for &p in &pts {
                positions.push(p);
                let mut smooth_n = n;
                if face_sg > 0
                    && let Some(adj) = vert_face_normals.get(&qpt(p))
                {
                    // If this curved-surface vertex lies right on a G1 tangent boundary with a
                    // flat planar wall (`esg == 0` within 28°), snap to the exact planar wall normal
                    // for seamless analytical G1 shading!
                    let tangent_plane = adj
                        .iter()
                        .filter(|&&(an, esg)| esg == 0 && an.dot(n) >= SMOOTH_COS_THRESHOLD)
                        .max_by(|a, b| a.0.dot(n).total_cmp(&b.0.dot(n)))
                        .map(|&(an, _)| an);
                    if let Some(pn) = tangent_plane {
                        smooth_n = pn;
                    } else {
                        let mut sum = DVec3::ZERO;
                        for &(an, _) in adj {
                            if an.dot(n) >= SMOOTH_COS_THRESHOLD {
                                sum += an;
                            }
                        }
                        if sum.length_squared() > 1e-12 {
                            smooth_n = sum.normalize();
                        }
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
    let tangent_edge_lines: Vec<[DVec3; 2]> = brep.extract_tangent_edges(solid_id);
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
        tangent_edge_lines,
        cage_lines: Vec::new(),
        comb_lines: Vec::new(),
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
    let (aabb_min, aabb_max) = compute_aabb(&mesh.positions);
    let tol = tolerance(aabb_min, aabb_max);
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
                for w in smooth_trim(&face.surface, &ce.pcurve_uv, tol).windows(2) {
                    let on = |t: f64| {
                        let uv = w[0] + (w[1] - w[0]) * t;
                        eval_surface_geom(&face.surface, uv.x, uv.y)
                    };
                    let points = follow_curve(on, &[0.0, 1.0], tol);
                    edge_lines.extend(points.windows(2).map(|w| [w[0], w[1]]));
                }
            }
        }
    }
    let curvatures_kh = vec![(0.0, 0.0); mesh.positions.len()];
    let mut tri_face_idx = vec![-1; mesh.triangles.len()];
    // For analytic Cylinders & Boxes, expose deterministic pickable sharp rim edges (with full 360°
    // tangent chains) & planar cap faces so users can fillet/chamfer/hole/shell immediately without
    // manually running "Convert to B-Rep" first!
    let mut faces_meta = Vec::new();
    let mut edges_meta = Vec::new();
    let mut cv_points = Vec::new();
    if matches!(solid.oracle, SolidOracle::Cylinder { .. } | SolidOracle::Box { .. }) {
        let mut pbrep = BRep::new();
        let psid_opt = match &solid.oracle {
            SolidOracle::Cylinder { frame, radius, height } => {
                pbrep.create_cylinder(frame.origin, frame.z_axis, *radius, *height, 36, FeatureId(0))
            }
            SolidOracle::Box { min, max } => Some(pbrep.create_box(*min, *max, FeatureId(0))),
            _ => None,
        };
        if let Some(psid) = psid_opt {
            let pc = build_brep_cache(&pbrep, psid);
            faces_meta = pc.faces_meta;
            edges_meta = pc.edges_meta;
            cv_points = pc.cv_points;
            // Bind planar cap triangles to their corresponding FaceMeta index for 1-click Face picking!
            let planar_caps: Vec<(usize, DVec3, DVec3)> = faces_meta
                .iter()
                .filter(|fm| {
                    match &solid.oracle {
                        SolidOracle::Cylinder { frame, .. } => fm.normal.dot(frame.z_axis).abs() > 0.95,
                        _ => true,
                    }
                })
                .map(|fm| (fm.face_index, fm.centroid, fm.normal.normalize()))
                .collect();
            for (ti, &[i0, i1, i2]) in mesh.triangles.iter().enumerate() {
                let p0 = mesh.positions[i0 as usize];
                let p1 = mesh.positions[i1 as usize];
                let p2 = mesh.positions[i2 as usize];
                let cr = (p1 - p0).cross(p2 - p0);
                if cr.length_squared() < 1e-18 {
                    continue;
                }
                let tn = cr.normalize();
                let tc = (p0 + p1 + p2) / 3.0;
                for &(fi, fc, fnrm) in &planar_caps {
                    if tn.dot(fnrm) > 0.97 && (tc - fc).dot(fnrm).abs() < 2.5e-2 {
                        tri_face_idx[ti] = fi as i32;
                        break;
                    }
                }
            }
        }
    }
    let mut cage_lines = Vec::new();
    if let Some(s) = single_surface(tbrep, solid) {
        (cv_points, cage_lines) = control_net(s);
    }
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
        tangent_edge_lines: Vec::new(),
        cage_lines,
        comb_lines: Vec::new(),
        cv_points,
        faces_meta,
        edges_meta,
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
    let diag = (aabb_max - aabb_min).length().max(1.0);
    let mut comb_lines = Vec::new();
    for s in surfaces {
        compute_surface_combs(s, diag * 0.16, &mut comb_lines);
    }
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
        tangent_edge_lines: Vec::new(),
        cage_lines,
        comb_lines,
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
    let diag = (aabb_max - aabb_min).length().max(1.0);
    let mut comb_lines = Vec::new();
    for p in patches {
        compute_surface_combs(p, diag * 0.16, &mut comb_lines);
    }
    let tri_face_idx = vec![-1; triangles.len()];
    DisplayCache {
        positions,
        normals,
        curvatures_kh,
        triangles,
        tri_face_idx,
        edge_lines,
        tangent_edge_lines: Vec::new(),
        cage_lines,
        comb_lines,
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
        tangent_edge_lines: Vec::new(),
        cage_lines,
        comb_lines: Vec::new(),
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
        tangent_edge_lines: Vec::new(),
        cage_lines: Vec::new(),
        comb_lines: Vec::new(),
        cv_points: Vec::new(),
        faces_meta: Vec::new(),
        edges_meta: Vec::new(),
        aabb_min,
        aabb_max,
        metrics,
        has_step: false,
    }
}

/// The sides of a surface as lines that look smooth from near by.
fn push_surface_boundary_edges<S: ParametricSurface>(surf: &S, out: &mut Vec<[DVec3; 2]>) {
    let ((u0, u1), (v0, v1)) = (surf.domain_u(), surf.domain_v());
    let corners = [(u0, v0), (u1, v0), (u0, v1), (u1, v1), ((u0 + u1) * 0.5, (v0 + v1) * 0.5)];
    let (lo, hi) = compute_aabb(&corners.map(|(u, v)| surf.evaluate(u, v).point));
    let tolerance = tolerance(lo, hi);
    let steps: Vec<f64> = (0..=24).map(|k| f64::from(k) / 24.0).collect();
    for side in 0..4 {
        let at = |t: f64| {
            let (u, v) = (u0 + (u1 - u0) * t, v0 + (v1 - v0) * t);
            let (u, v) = [(u, v0), (u, v1), (u0, v), (u1, v)][side];
            surf.evaluate(u, v).point
        };
        let points = follow_curve(at, &steps, tolerance);
        out.extend(points.windows(2).map(|w| [w[0], w[1]]));
    }
}

fn eval_surface_geom(s: &SurfaceGeom, u: f64, v: f64) -> DVec3 {
    s.eval(u, v).point
}

/// Promotes any solid-capable `BodyKind` (`SolidBRep`, `CurvedTrimmed`, `SdfField`, or closed
/// `NurbsGroup` shell) into a watertight, smooth-grouped editable `BRep` solid ready for arbitrary
/// Booleans, Plane Cut, Shell, Push/Pull, Draft, Fillet, and Chamfer!
fn promote_body_to_brep(kind: &BodyKind, feat: FeatureId) -> Result<(BRep, SolidId), String> {
    match kind {
        BodyKind::SolidBRep { brep, solid } => Ok((brep.clone(), *solid)),
        BodyKind::CurvedTrimmed { tbrep, solid } => {
            let mut brep = BRep::new();
            let sid = match &solid.oracle {
                SolidOracle::Cylinder {
                    frame,
                    radius,
                    height,
                } => brep
                    .create_cylinder(frame.origin, frame.z_axis, *radius, *height, 36, feat)
                    .ok_or_else(|| "Failed to promote cylinder to B-Rep solid".to_string())?,
                SolidOracle::Sphere { center, radius } => brep
                    .create_sphere(*center, *radius, 32, 20, feat)
                    .ok_or_else(|| "Failed to promote sphere to B-Rep solid".to_string())?,
                SolidOracle::Box { min, max } => brep.create_box(*min, *max, feat),
                _ => {
                    let mesh = tessellate_trimmed_solid(tbrep, solid, 16, 16);
                    let sg = brep.alloc_surface_group();
                    brep.from_closed_mesh(&mesh.positions, &mesh.triangles, sg, feat)
                        .ok_or_else(|| "Failed to promote curved trimmed solid to B-Rep".to_string())?
                }
            };
            Ok((brep, sid))
        }
        BodyKind::SdfField(spec) => {
            let cache = build_sdf_cache(spec);
            let mut brep = BRep::new();
            let sg = brep.alloc_surface_group();
            let sid = brep
                .from_closed_mesh(&cache.positions, &cache.triangles, sg, feat)
                .ok_or_else(|| "Failed to promote SDF mesh to B-Rep solid".to_string())?;
            Ok((brep, sid))
        }
        BodyKind::PolygonMesh {
            positions,
            triangles,
            ..
        } => {
            let mut brep = BRep::new();
            let sg = brep.alloc_surface_group();
            let sid = brep
                .from_closed_mesh(positions, triangles, sg, feat)
                .ok_or_else(|| "Polygon mesh must be closed/watertight to convert to B-Rep".to_string())?;
            Ok((brep, sid))
        }
        BodyKind::NurbsGroup { surfaces, .. } if surfaces.len() >= 2 => {
            let mut positions = Vec::new();
            let mut triangles = Vec::new();
            for s in surfaces {
                let mesh = tessellate_surface(s, 14, 14, ZebraConfig::default());
                let base = positions.len() as u32;
                positions.extend(mesh.vertices.iter().map(|v| v.position));
                for &[a, b, c] in &mesh.triangles {
                    triangles.push([base + a, base + b, base + c]);
                }
            }
            let mut brep = BRep::new();
            let sg = brep.alloc_surface_group();
            let sid = brep
                .from_closed_mesh(&positions, &triangles, sg, feat)
                .ok_or_else(|| "Failed to promote closed NURBS shell to B-Rep solid".to_string())?;
            let rep = brep.validate_solid(sid);
            if !rep.is_closed_manifold {
                return Err("Open NURBS sheets must be Thickened into a closed shell before converting to a solid".into());
            }
            Ok((brep, sid))
        }
        _ => Err("Operation requires a solid body (B-Rep, Cylinder, Sphere, Curved Solid, SDF, or Thickened Shell)".into()),
    }
}

/// Smart Boolean dispatcher handling planar B-Rep Booleans, exact curved SSI Booleans,
/// AND arbitrary mixed solid pairs (Cylinder/Sphere/Rotated Box/Filleted Solid/Bracket/SDF)!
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
            // Arbitrary non-box B-Rep solid vs Cylinder / Sphere / Curved Boolean: promote tool cleanly!
            let (b2, s2) = promote_body_to_brep(tool, feat)?;
            let mut merged = b1.clone();
            let s2_copy = copy_solid_into_brep(&b2, s2, &mut merged, feat);
            let res = boolean_op(&mut merged, *s1, s2_copy, op, feat)
                .ok_or("Mixed B-Rep/Curved Boolean produced empty solid")?;
            let rep = merged.validate_solid(res);
            Ok((
                BodyKind::SolidBRep {
                    brep: merged,
                    solid: res,
                },
                format!(
                    "Smooth B-Rep Boolean ({op:?}) -> {} faces, χ={}, closed={}",
                    rep.face_count, rep.euler_characteristic, rep.is_closed_manifold
                ),
            ))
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
            // Curved target vs arbitrary non-box solid (rotated box, bracket, filleted solid, etc.)
            let (mut merged, s1) = promote_body_to_brep(target, feat)?;
            let s2_copy = copy_solid_into_brep(b2, *s2, &mut merged, feat);
            let res = boolean_op(&mut merged, s1, s2_copy, op, feat)
                .ok_or("Mixed Curved/B-Rep Boolean produced empty solid")?;
            let rep = merged.validate_solid(res);
            Ok((
                BodyKind::SolidBRep {
                    brep: merged,
                    solid: res,
                },
                format!(
                    "Smooth B-Rep Boolean ({op:?}) -> {} faces, χ={}, closed={}",
                    rep.face_count, rep.euler_characteristic, rep.is_closed_manifold
                ),
            ))
        }
        _ => {
            // Fallback for SDF / Thickened Shell mixed with any solid!
            let (mut merged, s1) = promote_body_to_brep(target, feat)?;
            let (b2, s2) = promote_body_to_brep(tool, feat)?;
            let s2_copy = copy_solid_into_brep(&b2, s2, &mut merged, feat);
            let res = boolean_op(&mut merged, s1, s2_copy, op, feat)
                .ok_or("Solid Boolean produced empty solid")?;
            let rep = merged.validate_solid(res);
            Ok((
                BodyKind::SolidBRep {
                    brep: merged,
                    solid: res,
                },
                format!(
                    "Universal Solid Boolean ({op:?}) -> {} faces, χ={}, closed={}",
                    rep.face_count, rep.euler_characteristic, rep.is_closed_manifold
                ),
            ))
        }
    }
}

/// Direct Push/Pull on ANY planar face of a `BRep` solid (automatically groups connected coplanar
/// split faces so rim/Boolean-split faces pull together cleanly, and validates manifold closure!).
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
    if face_index >= faces.len() {
        return Err(format!("Face index {face_index} out of range (0..{})", faces.len()));
    }
    let seed_fid = faces[face_index];
    let seed_face = brep.faces.get(seed_fid).ok_or("Face missing")?.clone();
    let seed_n = seed_face.normal.normalize();
    let seed_p0 = seed_face
        .vertices
        .first()
        .and_then(|&vid| brep.vertices.get(vid).map(|v| v.point))
        .ok_or("Degenerate face loop")?;
    let seed_d = seed_p0.dot(seed_n);

    // Collect connected coplanar faces sharing a vertex with `seed_fid` (e.g. split rim faces)
    let mut group_fids = vec![seed_fid];
    let mut visited = std::collections::HashSet::new();
    visited.insert(seed_fid);
    let mut queue = std::collections::VecDeque::new();
    queue.push_back(seed_fid);

    while let Some(cur_fid) = queue.pop_front() {
        let cur_pts: Vec<DVec3> = brep
            .faces
            .get(cur_fid)
            .map(|f| {
                f.vertices
                    .iter()
                    .filter_map(|&v| brep.vertices.get(v).map(|vt| vt.point))
                    .collect()
            })
            .unwrap_or_default();
        for &cand_fid in &faces {
            if visited.contains(&cand_fid) {
                continue;
            }
            let Some(cf) = brep.faces.get(cand_fid) else {
                continue;
            };
            if cf.surface_group != seed_face.surface_group {
                continue;
            }
            let cn = cf.normal.normalize();
            if cn.dot(seed_n) < 1.0 - 1e-4 {
                continue;
            }
            let Some(cp0) = cf
                .vertices
                .first()
                .and_then(|&v| brep.vertices.get(v).map(|vt| vt.point))
            else {
                continue;
            };
            if (cp0.dot(seed_n) - seed_d).abs() > 1e-4 {
                continue;
            }
            let touches = cf.vertices.iter().any(|&v| {
                brep.vertices
                    .get(v)
                    .is_some_and(|vt| cur_pts.iter().any(|&p| (p - vt.point).length() < 1e-4))
            });
            if touches {
                visited.insert(cand_fid);
                group_fids.push(cand_fid);
                queue.push_back(cand_fid);
            }
        }
    }

    let ref_v = if seed_n.x.abs() < 0.9 { DVec3::X } else { DVec3::Y };
    let u_ax = ref_v.cross(seed_n).normalize();
    let v_ax = seed_n.cross(u_ax);
    let eps = 1e-3;
    let mut cur_solid = solid;

    for (gi, fid) in group_fids.into_iter().enumerate() {
        let face = brep.faces.get(fid).ok_or("Face missing")?.clone();
        let pts: Vec<DVec3> = face
            .vertices
            .iter()
            .filter_map(|&vid| brep.vertices.get(vid).map(|v| v.point))
            .collect();
        if pts.len() < 3 {
            continue;
        }
        let origin = pts[0];
        let feat_a = FeatureId(f1.0 + (gi as u64) * 2);
        let feat_b = FeatureId(f2.0 + (gi as u64) * 2 + 1);
        if distance > 0.0 {
            let poly2: Vec<DVec2> = pts
                .iter()
                .map(|&p| DVec2::new((p - origin).dot(u_ax), (p - origin).dot(v_ax)))
                .collect();
            let frame = Axis3 {
                origin: origin - seed_n * eps,
                x_axis: u_ax,
                y_axis: v_ax,
                z_axis: seed_n,
            };
            let ext = extrude_profile_brep(brep, frame, &ensure_ccw(poly2), distance + eps, 0.0, feat_a)
                .map_err(|e| format!("Pull prism failed: {e:?}"))?;
            cur_solid = boolean_op(brep, cur_solid, ext.solid, BooleanOp::Union, feat_b)
                .ok_or_else(|| "Pull union failed".to_string())?;
        } else {
            let neg_n = -seed_n;
            let v_ax_neg = neg_n.cross(u_ax);
            let poly2: Vec<DVec2> = pts
                .iter()
                .map(|&p| DVec2::new((p - origin).dot(u_ax), (p - origin).dot(v_ax_neg)))
                .collect();
            let frame = Axis3 {
                origin: origin + seed_n * eps,
                x_axis: u_ax,
                y_axis: v_ax_neg,
                z_axis: neg_n,
            };
            let ext = extrude_profile_brep(brep, frame, &ensure_ccw(poly2), distance.abs() + eps, 0.0, feat_a)
                .map_err(|e| format!("Push prism failed: {e:?}"))?;
            cur_solid = boolean_op(brep, cur_solid, ext.solid, BooleanOp::Difference, feat_b)
                .ok_or_else(|| "Push cut failed (would erase entire solid)".to_string())?;
        }
    }

    let rep = brep.validate_solid(cur_solid);
    if !rep.is_closed_manifold || rep.face_count < 4 {
        return Err("Push/Pull resulted in non-manifold geometry — try a smaller distance".into());
    }
    Ok(cur_solid)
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
    let mut group_map: HashMap<u64, u64> = HashMap::new();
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
            let mapped_group = if face.surface_group > 0 {
                *group_map
                    .entry(face.surface_group)
                    .or_insert_with(|| dst.alloc_surface_group())
            } else {
                0
            };
            let nfid = dst.faces.insert(kernel_brep::Face {
                vertices: verts,
                normal: face.normal,
                surface: face.surface.clone(),
                tag,
                surface_group: mapped_group,
            });
            dst.provenance.bind_face(tag, nfid);
            new_faces.push(nfid);
        }
    }
    dst.solids.insert(kernel_brep::Solid { faces: new_faces })
}

/// The NURBS faces of a trimmed body with their trim loops.
pub(crate) fn trimmed_nurbs_faces(
    tbrep: &TrimmedBRep,
    solid: &TrimmedSolid,
) -> Result<Vec<TrimmedNurbsSurface>, String> {
    let uv = |l| TrimLoop2D::new(tbrep.loop_uv_polygon(l), true);
    solid
        .faces
        .iter()
        .filter_map(|&fid| tbrep.faces.get(fid))
        .filter_map(|f| match &f.surface {
            SurfaceGeom::Nurbs(ns) => Some((f, ns)),
            _ => None,
        })
        .map(|(f, ns)| {
            let holes = f.inner_loops.iter().map(|&l| uv(l)).collect::<Result<_, _>>();
            uv(f.outer_loop)
                .and_then(|outer| TrimmedNurbsSurface::with_trim_loops(ns.clone(), outer, holes?))
                .map_err(|e| format!("A trimmed face could not be read: {e}"))
        })
        .collect()
}

/// Body of faces read from a file. What is inside it follows from its mesh, as the file does not
/// say which basic shape it is, if any.
pub(crate) fn imported_solid(tbrep: &TrimmedBRep, faces: Vec<TrimmedFaceId>) -> TrimmedSolid {
    let empty = SolidOracle::Polyhedron {
        triangles: Vec::new(),
        bbox: IntervalBox3::from_points(&[DVec3::ZERO]),
    };
    let mut solid = TrimmedSolid { faces, oracle: empty };
    let mesh = tessellate_trimmed_solid(tbrep, &solid, 24, 24);
    if !mesh.positions.is_empty() {
        let corner = |i: u32| mesh.positions[i as usize];
        solid.oracle = SolidOracle::Polyhedron {
            triangles: mesh.triangles.iter().map(|t| t.map(corner)).collect(),
            bbox: IntervalBox3::from_points(&mesh.positions),
        };
    }
    solid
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
        // Consecutive co-edges share an endpoint; keep it once.
        for &uv in &ce.pcurve_uv {
            if out.last().is_none_or(|&q: &DVec2| (uv - q).length() > 1e-12) {
                out.push(uv);
            }
        }
    }
    while out.len() >= 2 && (out[0] - out[out.len() - 1]).length() <= 1e-12 {
        out.pop();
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
        SurfaceGeom::Cone(c) => c.frame.origin += delta,
        SurfaceGeom::Torus(t) => t.frame.origin += delta,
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
        SolidOracle::Cone { frame, .. } | SolidOracle::Torus { frame, .. } => {
            frame.origin += delta;
        }
        SolidOracle::Polyhedron { triangles, bbox } => {
            let mut pts = Vec::with_capacity(triangles.len() * 3);
            for tri in triangles.iter_mut() {
                for p in tri.iter_mut() {
                    *p += delta;
                    pts.push(*p);
                }
            }
            if !pts.is_empty() {
                *bbox = kernel_math::IntervalBox3::from_points(&pts);
            }
        }
        SolidOracle::Union(a, b)
        | SolidOracle::Difference(a, b)
        | SolidOracle::Intersection(a, b) => {
            translate_oracle(a, delta);
            translate_oracle(b, delta);
        }
        SolidOracle::Mirrored {
            inner, plane_pt, ..
        } => {
            *plane_pt += delta;
            translate_oracle(inner, delta);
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
        SurfaceGeom::Cone(c) => rot_axis3(&mut c.frame, pivot, axis, angle_rad),
        SurfaceGeom::Torus(t) => rot_axis3(&mut t.frame, pivot, axis, angle_rad),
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
        SolidOracle::Cylinder { frame, .. }
        | SolidOracle::Cone { frame, .. }
        | SolidOracle::Torus { frame, .. } => rot_axis3(frame, pivot, axis, angle_rad),
        SolidOracle::Sphere { center, .. } => *center = rot_pt(*center, pivot, axis, angle_rad),
        SolidOracle::Polyhedron { triangles, bbox } => {
            let mut pts = Vec::with_capacity(triangles.len() * 3);
            for tri in triangles.iter_mut() {
                for p in tri.iter_mut() {
                    *p = rot_pt(*p, pivot, axis, angle_rad);
                    pts.push(*p);
                }
            }
            if !pts.is_empty() {
                *bbox = kernel_math::IntervalBox3::from_points(&pts);
            }
        }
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
        SolidOracle::Mirrored {
            inner,
            plane_pt,
            plane_n,
        } => {
            *plane_pt = rot_pt(*plane_pt, pivot, axis, angle_rad);
            *plane_n = rot_vec(*plane_n, axis, angle_rad).normalize();
            rotate_oracle(inner, pivot, axis, angle_rad);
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
        BodyKind::Curve3D { curve, .. } => {
            for h in curve.control_points_hom_mut() {
                let w = h.w;
                let p = rot_pt(DVec3::new(h.x / w, h.y / w, h.z / w), pivot, axis, angle_rad);
                *h = DVec4::new(p.x * w, p.y * w, p.z * w, w);
            }
        }
        BodyKind::MultiSided { patch, fillets, .. } => {
            *patch = transform_multisided_patch(patch, |p| rot_pt(p, pivot, axis, angle_rad), |v| rot_vec(v, axis, angle_rad));
            for b in fillets {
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
        BodyKind::PolygonMesh {
            positions, normals, ..
        } => {
            for p in positions {
                *p = rot_pt(*p, pivot, axis, angle_rad);
            }
            for n in normals {
                *n = rot_pt(*n, DVec3::ZERO, axis, angle_rad).normalize();
            }
        }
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
        BodyKind::Curve3D { curve, .. } => {
            for h in curve.control_points_hom_mut() {
                let w = h.w;
                h.x += delta.x * w;
                h.y += delta.y * w;
                h.z += delta.z * w;
            }
        }
        BodyKind::MultiSided { patch, fillets, .. } => {
            *patch = transform_multisided_patch(patch, |p| p + delta, |v| v);
            for b in fillets {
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
        BodyKind::PolygonMesh { positions, .. } => {
            for p in positions {
                *p += delta;
            }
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
                // Surfaces that were read or trimmed keep their trims.
                _ => {
                    let scaled = |s: &mut NurbsSurface| {
                        for h in s.control_points_hom_mut() {
                            let p = scale_pt(h.truncate() / h.w, pivot, f) * h.w;
                            *h = DVec4::new(p.x, p.y, p.z, h.w);
                        }
                    };
                    if let Some(k) = crate::surface_tools::with_surfaces(tbrep, solid, scaled) {
                        *kind = k;
                    }
                }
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
        BodyKind::Curve3D { curve, .. } => {
            for h in curve.control_points_hom_mut() {
                let w = h.w;
                let p = scale_pt(DVec3::new(h.x / w, h.y / w, h.z / w), pivot, f);
                *h = DVec4::new(p.x * w, p.y * w, p.z * w, w);
            }
        }
        BodyKind::MultiSided { patch, fillets, .. } => {
            *patch = transform_multisided_patch(
                patch,
                |p| scale_pt(p, pivot, f),
                |v| DVec3::new(v.x * f.x, v.y * f.y, v.z * f.z),
            );
            for b in fillets {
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
        BodyKind::PolygonMesh { positions, .. } => {
            for p in positions {
                *p = scale_pt(*p, pivot, f);
            }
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
    align_pair_with_opts(primary, secondary_raw, cont, fair, None)
}

fn align_pair_with_opts(
    primary: &BezierSurface,
    secondary_raw: &BezierSurface,
    cont: &str,
    fair: bool,
    beta1: Option<f64>,
) -> BezierSurface {
    let opts = SurfaceAlignOptions {
        fair_interior: fair,
        beta1,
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

// ======================== Phase 2 & Phase 3 Geometry Builders & Helpers ========================

fn build_curve_cache(curve: &NurbsCurve, closed: bool) -> DisplayCache {
    let (t0, t1) = curve.domain();
    let coarse: Vec<f64> = (0..=96).map(|k| t0 + (t1 - t0) * (f64::from(k) / 96.0)).collect();
    // The knots are where a curve can have corners.
    let mut stops = coarse.clone();
    stops.extend(curve.knots().iter().copied().filter(|k| *k > t0 && *k < t1));
    stops.sort_by(f64::total_cmp);
    stops.dedup_by(|a, b| (*a - *b).abs() < (t1 - t0) * 1e-9);
    let at = |t: f64| curve.evaluate(t).point;
    let (lo, hi) = compute_aabb(&coarse.iter().map(|t| at(*t)).collect::<Vec<_>>());
    let pts = follow_curve(at, &stops, tolerance(lo, hi));
    let edge_lines: Vec<[DVec3; 2]> = pts.windows(2).map(|w| [w[0], w[1]]).collect();
    let length: f64 = edge_lines.iter().map(|[a, b]| (*b - *a).length()).sum();

    let cv_points: Vec<DVec3> = curve
        .control_points_hom()
        .iter()
        .map(|h| {
            let inv = if h.w.abs() > 1e-12 { 1.0 / h.w } else { 1.0 };
            DVec3::new(h.x * inv, h.y * inv, h.z * inv)
        })
        .collect();
    let mut cage_lines = Vec::with_capacity(cv_points.len().saturating_sub(1));
    for w in cv_points.windows(2) {
        cage_lines.push([w[0], w[1]]);
    }

    let (aabb_min, aabb_max) = compute_aabb(&pts);
    let diag = (aabb_max - aabb_min).length().max(0.8);
    let mut comb_lines = Vec::new();
    compute_curve_combs(curve, diag * 0.22, &mut comb_lines);

    // If closed planar loop, tessellate a translucent clickable region mesh!
    let mut positions = Vec::new();
    let mut normals = Vec::new();
    let mut triangles = Vec::new();
    if closed && let Ok((frame, poly2)) = extract_planar_curve_profile(curve) {
        let pts2: Vec<(f64, f64)> = poly2.iter().map(|p| (p.x, p.y)).collect();
        for p in &poly2 {
            positions.push(frame.origin + p.x * frame.x_axis + p.y * frame.y_axis);
            normals.push(frame.z_axis);
        }
        for [a, b, c] in ear_clip_2d(&pts2) {
            triangles.push([a as u32, b as u32, c as u32]);
        }
    }
    let curvatures_kh = vec![(0.0, 0.0); positions.len()];
    let tri_face_idx = vec![-1; triangles.len()];
    let metrics = vec![
        ("Curve Type".into(), if closed { "Closed Region".into() } else { "Open 3D NURBS".into() }),
        ("Degree".into(), format!("Deg-{}", curve.degree())),
        ("Control Pts".into(), format!("{} CVs", cv_points.len())),
        ("Arc Length".into(), format!("{length:.3}")),
    ];
    DisplayCache {
        positions,
        normals,
        curvatures_kh,
        triangles,
        tri_face_idx,
        edge_lines,
        tangent_edge_lines: Vec::new(),
        cage_lines,
        comb_lines,
        cv_points,
        faces_meta: Vec::new(),
        edges_meta: Vec::new(),
        aabb_min,
        aabb_max,
        metrics,
        has_step: false,
    }
}

/// Rings of triangles in a patch with many sides. They come after those of its fillets.
pub const MULTI_SIDED_RINGS: usize = 40;

fn build_multisided_cache(
    patch: &MultiSidedPatch,
    continuity: &str,
    fillets: &[BezierSurface],
) -> DisplayCache {
    let mut positions = Vec::new();
    let mut normals = Vec::new();
    let mut curvatures_kh = Vec::new();
    let mut triangles = Vec::new();
    let mut edge_lines = Vec::new();
    let mut cage_lines = Vec::new();
    let mut cv_points = Vec::new();
    let mut comb_lines = Vec::new();

    // 1. Companion G2 Class-A edge fillets (for Várady-Rockwood setback corner blends)
    for f in fillets {
        let m = tessellate_surface(f, 24, 16, ZebraConfig::default());
        let off = positions.len() as u32;
        for v in &m.vertices {
            positions.push(v.position);
            normals.push(v.normal);
            curvatures_kh.push((v.gaussian_k as f32, v.mean_h as f32));
        }
        for &[a, b, c] in &m.triangles {
            triangles.push([a + off, b + off, c + off]);
        }
        push_surface_boundary_edges(f, &mut edge_lines);
    }

    // 2. Genuine N-sided transfinite ribbon patch
    let mesh = tessellate_multi_sided(patch, MULTI_SIDED_RINGS);
    debug_assert_eq!(mesh.triangles.len(), patch.ribbons().len() * MULTI_SIDED_RINGS.pow(2));
    let off = positions.len() as u32;
    let n_verts = mesh.positions.len();
    // Estimate per-vertex Gaussian & Mean curvature via local neighbor quadratic Weingarten shape approximation
    let mut adj: Vec<Vec<usize>> = vec![Vec::new(); n_verts];
    for &[a, b, c] in &mesh.triangles {
        let (ia, ib, ic) = (a as usize, b as usize, c as usize);
        adj[ia].push(ib);
        adj[ia].push(ic);
        adj[ib].push(ia);
        adj[ib].push(ic);
        adj[ic].push(ia);
        adj[ic].push(ib);
    }
    for i in 0..n_verts {
        let p = mesh.positions[i];
        let n = mesh.normals[i].normalize();
        let mut k_sum = 0.0;
        let mut k_min = f64::INFINITY;
        let mut k_max = f64::NEG_INFINITY;
        let mut cnt = 0usize;
        for &j in &adj[i] {
            let dp = mesh.positions[j] - p;
            let d2 = dp.length_squared();
            if d2 > 1e-10 {
                let dn = mesh.normals[j] - n;
                let kn = dp.dot(dn) / d2;
                k_sum += kn;
                k_min = k_min.min(kn);
                k_max = k_max.max(kn);
                cnt += 1;
            }
        }
        let (gk, mh) = if cnt >= 2 && k_min.is_finite() && k_max.is_finite() {
            ((k_min * k_max) as f32, (k_sum / cnt as f64) as f32)
        } else {
            (0.0, 0.0)
        };
        positions.push(p);
        normals.push(n);
        curvatures_kh.push((gk, mh));
    }
    for &[a, b, c] in &mesh.triangles {
        triangles.push([a + off, b + off, c + off]);
    }

    // Boundary ribbons + interactive center sculpting handle CV
    cv_points.push(patch.center_point);
    for r in patch.ribbons() {
        let mut prev = None;
        for k in 0..=20 {
            let pt = r.position.evaluate(k as f64 / 20.0).point;
            if let Some(p0) = prev {
                edge_lines.push([p0, pt]);
            }
            prev = Some(pt);
        }
        let mid = r.position.evaluate(0.5).point;
        cage_lines.push([patch.center_point, mid]);
    }

    let (aabb_min, aabb_max) = compute_aabb(&positions);
    let diag = (aabb_max - aabb_min).length().max(1.0);
    for f in fillets {
        compute_surface_combs(f, diag * 0.14, &mut comb_lines);
    }
    for r in patch.ribbons() {
        let nc = NurbsCurve::from_bezier(&r.position);
        compute_curve_combs(&nc, diag * 0.14, &mut comb_lines);
    }
    let tri_face_idx = vec![-1; triangles.len()];
    let metrics = vec![
        ("Sides".into(), format!("{}-Sided Ribbon", patch.sides())),
        ("Continuity".into(), continuity.to_string()),
        ("Fullness".into(), format!("{:.2}", patch.fullness)),
        ("Triangles".into(), format!("{}", triangles.len())),
    ];
    DisplayCache {
        positions,
        normals,
        curvatures_kh,
        triangles,
        tri_face_idx,
        edge_lines,
        tangent_edge_lines: Vec::new(),
        cage_lines,
        comb_lines,
        cv_points,
        faces_meta: Vec::new(),
        edges_meta: Vec::new(),
        aabb_min,
        aabb_max,
        metrics,
        has_step: !fillets.is_empty(),
    }
}

/// Computes Auto-Scale 3D analytical Frenet curvature combs (spikes + smooth envelope) on any curve.
fn compute_curve_combs<C: ParametricCurve>(curve: &C, max_height: f64, out: &mut Vec<[DVec3; 2]>) {
    let (t0, t1) = curve.domain();
    let n = 48usize;
    let mut samples: Vec<(DVec3, DVec3)> = Vec::with_capacity(n + 1);
    let mut max_k = 0.0_f64;
    for i in 0..=n {
        let t = t0 + (t1 - t0) * (i as f64 / n as f64);
        let e = curve.evaluate(t);
        let d1_len2 = e.d1.length_squared();
        if d1_len2 > 1e-14 {
            // Curvature vector k_vec = ((d1 × d2) × d1) / |d1|^4 (points toward center of osculating circle)
            let k_vec = e.d1.cross(e.d2).cross(e.d1) / (d1_len2 * d1_len2);
            let km = k_vec.length();
            if km.is_finite() {
                max_k = max_k.max(km);
                samples.push((e.point, -k_vec)); // point outward like classic CAD combs
            } else {
                samples.push((e.point, DVec3::ZERO));
            }
        } else {
            samples.push((e.point, DVec3::ZERO));
        }
    }
    if max_k < 1e-6 {
        return;
    }
    let scale = max_height / max_k;
    let mut prev_tip: Option<DVec3> = None;
    for (p, kv) in samples {
        let tip = p + kv * scale;
        out.push([p, tip]);
        if let Some(pt) = prev_tip {
            out.push([pt, tip]);
        }
        prev_tip = Some(tip);
    }
}

/// Computes Auto-Scale 3D normal-curvature combs along `u=0, 0.5, 1` and `v=0, 0.5, 1` isoparametric curves.
fn compute_surface_combs<S: ParametricSurface>(surf: &S, max_height: f64, out: &mut Vec<[DVec3; 2]>) {
    let (u0, u1) = surf.domain_u();
    let (v0, v1) = surf.domain_v();
    let steps = 28usize;
    let mut curves_data: Vec<Vec<(DVec3, DVec3, f64)>> = Vec::with_capacity(6);
    let mut max_k = 0.0_f64;

    // 3 u-iso curves (fixed v = 0, 0.5, 1) and 3 v-iso curves (fixed u = 0, 0.5, 1)
    for iso in 0..6 {
        let mut pts = Vec::with_capacity(steps + 1);
        for k in 0..=steps {
            let s = k as f64 / steps as f64;
            let (u, v, along_u) = match iso {
                0 => (u0 + (u1 - u0) * s, v0, true),
                1 => (u0 + (u1 - u0) * s, 0.5 * (v0 + v1), true),
                2 => (u0 + (u1 - u0) * s, v1, true),
                3 => (u0, v0 + (v1 - v0) * s, false),
                4 => (0.5 * (u0 + u1), v0 + (v1 - v0) * s, false),
                _ => (u1, v0 + (v1 - v0) * s, false),
            };
            let e = surf.evaluate(u, v);
            let n = e.normal().unwrap_or(DVec3::Z);
            let kn = if along_u {
                let d2 = e.du.length_squared();
                if d2 > 1e-12 { e.duu.dot(n) / d2 } else { 0.0 }
            } else {
                let d2 = e.dv.length_squared();
                if d2 > 1e-12 { e.dvv.dot(n) / d2 } else { 0.0 }
            };
            let kn = if kn.is_finite() { kn } else { 0.0 };
            max_k = max_k.max(kn.abs());
            pts.push((e.point, n, kn));
        }
        curves_data.push(pts);
    }
    if max_k < 1e-6 {
        return;
    }
    let scale = max_height / max_k;
    for curve_pts in curves_data {
        let mut prev_tip: Option<DVec3> = None;
        for (p, n, kn) in curve_pts {
            let tip = p + n * (kn * scale);
            out.push([p, tip]);
            if let Some(pt) = prev_tip {
                out.push([pt, tip]);
            }
            prev_tip = Some(tip);
        }
    }
}

fn cplane_frame_from_json(json: &str) -> Axis3 {
    let origin = DVec3::new(
        json_f64(json, "ox", json_f64(json, "x", 0.0)),
        json_f64(json, "oy", json_f64(json, "y", 0.0)),
        json_f64(json, "oz", json_f64(json, "z", 0.0)),
    );
    let nx = json_f64(json, "nx", 0.0);
    let ny = json_f64(json, "ny", 0.0);
    let nz = json_f64(json, "nz", 1.0);
    let z_raw = DVec3::new(nx, ny, nz);
    let z_axis = if z_raw.length_squared() > 1e-12 {
        z_raw.normalize()
    } else {
        DVec3::Z
    };
    let ux = json_f64(json, "ux", 0.0);
    let uy = json_f64(json, "uy", 0.0);
    let uz = json_f64(json, "uz", 0.0);
    let u_raw = DVec3::new(ux, uy, uz);
    let x_axis = if u_raw.length_squared() > 1e-12 {
        (u_raw - u_raw.dot(z_axis) * z_axis).normalize()
    } else {
        let hint = if z_axis.x.abs() < 0.9 { DVec3::X } else { DVec3::Y };
        hint.cross(z_axis).normalize()
    };
    let y_axis = z_axis.cross(x_axis).normalize();
    Axis3 {
        origin,
        x_axis,
        y_axis,
        z_axis,
    }
}

/// Exact rational quadratic 9-CV NURBS circle (exact conic weights `cos(45°) = √2 / 2`).
fn make_exact_circle_curve(frame: Axis3, radius: f64) -> NurbsCurve {
    let w = std::f64::consts::FRAC_1_SQRT_2;
    let r = radius;
    let pts2 = [
        (r, 0.0, 1.0),
        (r, r, w),
        (0.0, r, 1.0),
        (-r, r, w),
        (-r, 0.0, 1.0),
        (-r, -r, w),
        (0.0, -r, 1.0),
        (r, -r, w),
        (r, 0.0, 1.0),
    ];
    let pts: Vec<DVec3> = pts2
        .iter()
        .map(|&(px, py, _)| frame.origin + px * frame.x_axis + py * frame.y_axis)
        .collect();
    let weights: Vec<f64> = pts2.iter().map(|&(_, _, wt)| wt).collect();
    let knots = vec![0.0, 0.0, 0.0, 0.25, 0.25, 0.5, 0.5, 0.75, 0.75, 1.0, 1.0, 1.0];
    NurbsCurve::new(2, knots, &pts, &weights).expect("exact rational circle NURBS valid")
}

fn make_slot_curve(frame: Axis3, total_len: f64, width: f64) -> NurbsCurve {
    // Exact rational quadratic NURBS rounded slot (Piegl & Tiller):
    // 4 exact 90° rational circular arcs (middle weight √2/2) + 2 exact straight lines,
    // giving exact G1 tangency with zero Gibbs spline ringing along the flat sides!
    let r = 0.5 * width;
    let h = (0.5 * total_len - r).max(0.05);
    let w = std::f64::consts::FRAC_1_SQRT_2;
    let p = |x: f64, y: f64| frame.origin + x * frame.x_axis + y * frame.y_axis;
    let pts = vec![
        p(h, -r),      // 0: bottom-right tangent
        p(h + r, -r),  // 1: arc1 corner
        p(h + r, 0.0), // 2: right apex
        p(h + r, r),   // 3: arc2 corner
        p(h, r),       // 4: top-right tangent
        p(0.0, r),     // 5: top straight mid
        p(-h, r),      // 6: top-left tangent
        p(-h - r, r),  // 7: arc3 corner
        p(-h - r, 0.0),// 8: left apex
        p(-h - r, -r), // 9: arc4 corner
        p(-h, -r),     // 10: bottom-left tangent
        p(0.0, -r),    // 11: bottom straight mid
        p(h, -r),      // 12: close
    ];
    let wts = vec![1.0, w, 1.0, w, 1.0, 1.0, 1.0, w, 1.0, w, 1.0, 1.0, 1.0];
    let knots = vec![
        0.0, 0.0, 0.0, 1.0, 1.0, 2.0, 2.0, 3.0, 3.0, 4.0, 4.0, 5.0, 5.0, 6.0, 6.0, 6.0,
    ];
    NurbsCurve::new(2, knots, &pts, &wts).expect("valid exact rational NURBS slot")
}

fn make_polyline_curve(pts: &[DVec3]) -> Result<NurbsCurve, String> {
    NurbsCurve::polyline(pts).map_err(|e| format!("{e:?}"))
}

fn make_spline_curve(frame: Axis3, span: f64, amp: f64) -> NurbsCurve {
    let h = 0.5 * span;
    let pts = [
        frame.origin + (-h) * frame.x_axis,
        frame.origin + (-0.5 * h) * frame.x_axis + amp * frame.y_axis + 0.35 * amp * frame.z_axis,
        frame.origin + 0.6 * amp * frame.z_axis,
        frame.origin + (0.5 * h) * frame.x_axis - amp * frame.y_axis + 0.35 * amp * frame.z_axis,
        frame.origin + (h) * frame.x_axis,
    ];
    let knots = vec![0.0, 0.0, 0.0, 0.0, 0.5, 1.0, 1.0, 1.0, 1.0];
    NurbsCurve::new(3, knots, &pts, &[1.0; 5]).expect("spline curve valid")
}

/// Constructs a smooth clamped B-spline curve using chord-length averaged knots & Gaussian collocation.
fn interpolate_nurbs_curve(pts: &[DVec3], degree: usize) -> Result<NurbsCurve, String> {
    let n = pts.len();
    if n < 2 {
        return Err("Curve interpolation requires at least 2 points".into());
    }
    let deg = degree.min(n - 1).max(1);
    if deg == 1 {
        return make_polyline_curve(pts);
    }
    // Chord-length parameterization
    let mut params = vec![0.0; n];
    let mut total = 0.0;
    for i in 1..n {
        total += (pts[i] - pts[i - 1]).length();
        params[i] = total;
    }
    if total > 1e-12 {
        for p in &mut params {
            *p /= total;
        }
        params[n - 1] = 1.0;
    } else {
        for (i, p) in params.iter_mut().enumerate() {
            *p = i as f64 / (n - 1) as f64;
        }
    }
    // Averaged clamped knot vector (Piegl & Tiller Eq. 9.8)
    let mut knots = vec![0.0; deg + 1];
    if n > deg + 1 {
        for j in 1..(n - deg) {
            let sum: f64 = params[j..(j + deg)].iter().sum();
            knots.push(sum / (deg as f64));
        }
    }
    knots.extend(std::iter::repeat_n(1.0, deg + 1));

    // Collocation matrix A * C = P solved via partial-pivoting Gaussian elimination
    let mut a = vec![0.0; n * n];
    let mut rhs = vec![0.0; n * 3];
    for (row, &u) in params.iter().enumerate() {
        let span = kernel_math::find_knot_span(n, deg, u, &knots);
        let basis = kernel_math::bspline_basis_derivs_stack(span, u, deg, &knots)[0];
        for (k, &bk) in basis.iter().enumerate().take(deg + 1) {
            a[row * n + (span - deg + k)] = bk;
        }
        rhs[row * 3] = pts[row].x;
        rhs[row * 3 + 1] = pts[row].y;
        rhs[row * 3 + 2] = pts[row].z;
    }
    for col in 0..n {
        let mut piv = col;
        let mut best = a[col * n + col].abs();
        for row in (col + 1)..n {
            let v = a[row * n + col].abs();
            if v > best {
                best = v;
                piv = row;
            }
        }
        if best < 1e-13 {
            return make_polyline_curve(pts);
        }
        if piv != col {
            for k in col..n {
                a.swap(col * n + k, piv * n + k);
            }
            for c in 0..3 {
                rhs.swap(col * 3 + c, piv * 3 + c);
            }
        }
        let diag = a[col * n + col];
        for row in (col + 1)..n {
            let f = a[row * n + col] / diag;
            if f != 0.0 {
                for k in (col + 1)..n {
                    a[row * n + k] -= f * a[col * n + k];
                }
                for c in 0..3 {
                    rhs[row * 3 + c] -= f * rhs[col * 3 + c];
                }
            }
        }
    }
    let mut ctrl = vec![DVec3::ZERO; n];
    for row in (0..n).rev() {
        let diag = a[row * n + row];
        let mut vals = [0.0; 3];
        for c in 0..3 {
            let mut s = rhs[row * 3 + c];
            for k in (row + 1)..n {
                let ck = [ctrl[k].x, ctrl[k].y, ctrl[k].z][c];
                s -= a[row * n + k] * ck;
            }
            vals[c] = s / diag;
        }
        ctrl[row] = DVec3::new(vals[0], vals[1], vals[2]);
    }
    let weights = vec![1.0; n];
    NurbsCurve::new(deg, knots, &ctrl, &weights).map_err(|e| format!("{e:?}"))
}

/// Samples a closed planar `NurbsCurve` into its best-fit `Axis3` frame and CCW 2D polygon for extrusion/rendering.
fn extract_planar_curve_profile(curve: &NurbsCurve) -> Result<(Axis3, Vec<DVec2>), String> {
    let raw_pts: Vec<DVec3> = if curve.degree() == 1 {
        let mut v: Vec<DVec3> = curve
            .control_points_hom()
            .iter()
            .map(|h| h.truncate() / h.w)
            .collect();
        if v.len() > 2 && (*v.first().unwrap() - *v.last().unwrap()).length() < 1e-6 {
            v.pop();
        }
        v
    } else {
        // Corners lie on knots, so every span starts with a point of its own.
        let mut spans = curve.knots()[curve.degree()..=curve.control_points_hom().len()].to_vec();
        spans.dedup();
        let m = 36usize.div_ceil(spans.len() - 1).max(4);
        spans
            .windows(2)
            .flat_map(|w| (0..m).map(|k| curve.evaluate(w[0] + (w[1] - w[0]) * (k as f64 / m as f64)).point))
            .collect()
    };
    if raw_pts.len() < 3 {
        return Err("Closed curve has fewer than 3 distinct points".into());
    }
    // Newell normal
    let mut n = DVec3::ZERO;
    let mut center = DVec3::ZERO;
    for i in 0..raw_pts.len() {
        let a = raw_pts[i];
        let b = raw_pts[(i + 1) % raw_pts.len()];
        center += a;
        n += DVec3::new(
            (a.y - b.y) * (a.z + b.z),
            (a.z - b.z) * (a.x + b.x),
            (a.x - b.x) * (a.y + b.y),
        );
    }
    center = center / (raw_pts.len() as f64);
    if n.length_squared() < 1e-12 {
        return Err("Curve is degenerate or collinear (zero enclosed area)".into());
    }
    let mut z_axis = n.normalize();
    if z_axis.z < -0.5 {
        z_axis = -z_axis; // Keep default extrusion upward along +Z when lying on XY plane
    }
    let hint = if z_axis.x.abs() < 0.9 { DVec3::X } else { DVec3::Y };
    let x_axis = hint.cross(z_axis).normalize();
    let y_axis = z_axis.cross(x_axis).normalize();
    let frame = Axis3 {
        origin: center,
        x_axis,
        y_axis,
        z_axis,
    };
    let poly2: Vec<DVec2> = raw_pts
        .iter()
        .map(|&p| DVec2::new((p - center).dot(x_axis), (p - center).dot(y_axis)))
        .collect();
    Ok((frame, ensure_ccw(poly2)))
}

/// Estimates a robust best-fit plane normal for ANY open or closed 3D polyline/curve.
/// Where an open curve is pulled to if nothing else is asked for.
fn natural_extrude_dir(curve: &NurbsCurve) -> DVec3 {
    let (t0, t1) = curve.domain();
    let samples: Vec<DVec3> =
        (0..=16).map(|k| curve.evaluate(t0 + (t1 - t0) * (k as f64 / 16.0)).point).collect();
    let dir = best_fit_curve_plane_normal(&samples);
    if dir.z < -0.5 { -dir } else { dir }
}

/// The direction given in an `extrude_curve` command.
pub(crate) fn extrude_dir(json: &str) -> Option<DVec3> {
    let d = DVec3::new(json_f64(json, "dir_x", 0.0), json_f64(json, "dir_y", 0.0), json_f64(json, "dir_z", 0.0));
    (d.length_squared() > 1e-12).then(|| d.normalize())
}

fn best_fit_curve_plane_normal(pts: &[DVec3]) -> DVec3 {
    if pts.len() < 2 {
        return DVec3::Z;
    }
    let center = pts.iter().copied().fold(DVec3::ZERO, |a, b| a + b) / (pts.len() as f64);
    // Newell accumulation works cleanly on closed curves and curved open arcs alike
    let mut n = DVec3::ZERO;
    for i in 0..pts.len() {
        let a = pts[i] - center;
        let b = pts[(i + 1) % pts.len()] - center;
        n += a.cross(b);
    }
    if n.length_squared() > 1e-10 {
        return n.normalize();
    }
    // Open curve with slight bend: accumulate consecutive segment cross products
    let mut n_seg = DVec3::ZERO;
    for w in pts.windows(3) {
        let c = (w[1] - w[0]).cross(w[2] - w[1]);
        if n_seg.length_squared() > 1e-12 && c.dot(n_seg) < 0.0 {
            n_seg -= c;
        } else {
            n_seg += c;
        }
    }
    if n_seg.length_squared() > 1e-10 {
        return n_seg.normalize();
    }
    // Perfectly straight line: pick plane normal perpendicular to chord (preferring +Z, then +Y)
    let chord = (*pts.last().unwrap() - pts[0]).normalize();
    if chord.z.abs() < 0.92 {
        (DVec3::Z - DVec3::Z.dot(chord) * chord).normalize()
    } else {
        (DVec3::Y - DVec3::Y.dot(chord) * chord).normalize()
    }
}

/// Whether the direction of a curve jumps at one of its knots.
fn has_corner(curve: &NurbsCurve) -> bool {
    let (t0, t1) = curve.domain();
    let step = (t1 - t0) * 1e-7;
    let dir = |t: f64| curve.evaluate(t).d1.normalize();
    let inner = curve.knots().iter().filter(|k| **k > t0 + step && **k < t1 - step);
    inner.into_iter().any(|k| dir(k - step).dot(dir(k + step)) < 0.99999)
}

fn offset_nurbs_curve_in_plane(curve: &NurbsCurve, closed: bool, dist: f64) -> Result<NurbsCurve, String> {
    // Exact sharp mitered polygon offset for closed degree-1 polygons (rectangles, polylines!)
    if closed && (curve.degree() == 1 || has_corner(curve)) {
        let (frame, ccw2) = extract_planar_curve_profile(curve)?;
        // Positive `dist` offsets outward (`-dist` inward)
        let off2 = offset_polygon_2d(&ccw2, -dist)
            .map_err(|e| format!("Polygon offset collapsed: {e:?}"))?;
        let mut pts3: Vec<DVec3> = off2
            .iter()
            .map(|p| frame.origin + frame.x_axis * p.x + frame.y_axis * p.y)
            .collect();
        if let Some(&first) = pts3.first() {
            pts3.push(first);
        }
        return interpolate_nurbs_curve(&pts3, 1);
    }

    let (t0, t1) = curve.domain();
    let samples = if closed { 32 } else { 24 };
    let mut pts = Vec::with_capacity(samples + 1);
    let mut tans = Vec::with_capacity(samples + 1);
    for k in 0..=samples {
        let t = t0 + (t1 - t0) * (k as f64 / samples as f64);
        let e = curve.evaluate(t);
        pts.push(e.point);
        tans.push(if e.d1.length_squared() > 1e-12 { e.d1.normalize() } else { DVec3::X });
    }
    let plane_n = best_fit_curve_plane_normal(&pts);
    let mut out_pts: Vec<DVec3> = pts
        .iter()
        .zip(tans.iter())
        .map(|(&p, &t)| {
            let mut off_dir = t.cross(plane_n);
            if off_dir.length_squared() < 1e-12 {
                let fallback = if t.x.abs() < 0.9 { DVec3::X } else { DVec3::Y };
                off_dir = t.cross(fallback);
            }
            p + off_dir.normalize() * dist
        })
        .collect();
    if closed && out_pts.len() >= 2 {
        let last = out_pts.len() - 1;
        out_pts[last] = out_pts[0];
    }
    interpolate_nurbs_curve(&out_pts, 3.min(out_pts.len() - 1))
}

fn bridge_two_curves(ca: &NurbsCurve, cb: &NurbsCurve, tension: f64) -> NurbsCurve {
    let (a0, a1) = ca.domain();
    let (b0, b1) = cb.domain();
    let ea0 = ca.evaluate(a0);
    let ea1 = ca.evaluate(a1);
    let eb0 = cb.evaluate(b0);
    let eb1 = cb.evaluate(b1);

    // Choose closest endpoint pair among the 4 combinations
    let cands = [
        (ea1.point, ea1.d1, eb0.point, eb0.d1),
        (ea1.point, ea1.d1, eb1.point, -eb1.d1),
        (ea0.point, -ea0.d1, eb0.point, eb0.d1),
        (ea0.point, -ea0.d1, eb1.point, -eb1.d1),
    ];
    let (p0, t0, p3, t3) = cands
        .into_iter()
        .min_by(|x, y| (x.0 - x.2).length_squared().total_cmp(&(y.0 - y.2).length_squared()))
        .unwrap();
    let chord = (p3 - p0).length().max(0.2);
    let d0 = if t0.length_squared() > 1e-12 { t0.normalize() } else { (p3 - p0).normalize() };
    let d3 = if t3.length_squared() > 1e-12 { t3.normalize() } else { (p3 - p0).normalize() };
    let p1 = p0 + d0 * (chord * tension);
    let p2 = p3 - d3 * (chord * tension);
    let bez = BezierCurve::new(vec![p0, p1, p2, p3]).expect("cubic bridge bezier valid");
    NurbsCurve::from_bezier(&bez)
}

/// The surface of a body that is a single trimmed surface.
fn single_surface<'a>(tbrep: &'a TrimmedBRep, solid: &TrimmedSolid) -> Option<&'a NurbsSurface> {
    let [face] = solid.faces.as_slice() else { return None };
    match &tbrep.faces.get(*face)?.surface {
        SurfaceGeom::Nurbs(s) => Some(s),
        _ => None,
    }
}

/// Control points of a surface, and the lines between them.
fn control_net(s: &NurbsSurface) -> (Vec<DVec3>, Vec<[DVec3; 2]>) {
    let points: Vec<DVec3> = s.control_points_hom().iter().map(|h| h.truncate() / h.w).collect();
    let mut lines = Vec::new();
    for i in 0..s.nu() {
        for j in 0..s.nv() {
            let at = i * s.nv() + j;
            if i + 1 < s.nu() {
                lines.push([points[at], points[at + s.nv()]]);
            }
            if j + 1 < s.nv() {
                lines.push([points[at], points[at + 1]]);
            }
        }
    }
    (points, lines)
}

fn move_body_cv(kind: &mut BodyKind, cv_index: usize, delta: DVec3) -> Result<&'static str, String> {
    match kind {
        BodyKind::Curve3D { curve, closed } => {
            let n = curve.control_points_hom().len();
            if cv_index >= n {
                return Err(format!("CV index {cv_index} out of range (0..{n})"));
            }
            let hom = curve.control_points_hom_mut();
            let shift = |h: &mut DVec4| {
                let w = h.w;
                h.x += delta.x * w;
                h.y += delta.y * w;
                h.z += delta.z * w;
            };
            shift(&mut hom[cv_index]);
            // Keep closed curve seam glued if user drags start/end CV
            if *closed && n >= 2 {
                if cv_index == 0 {
                    shift(&mut hom[n - 1]);
                } else if cv_index == n - 1 {
                    shift(&mut hom[0]);
                }
            }
            Ok("NURBS Curve CV")
        }
        BodyKind::NurbsGroup { surfaces, .. } => {
            let mut rem = cv_index;
            for s in surfaces.iter_mut() {
                let count = s.control_points_hom().len();
                if rem < count {
                    let h = &mut s.control_points_hom_mut()[rem];
                    let w = h.w;
                    h.x += delta.x * w;
                    h.y += delta.y * w;
                    h.z += delta.z * w;
                    return Ok("NURBS Surface CV");
                }
                rem -= count;
            }
            Err(format!("CV index {cv_index} out of range for NURBS surface"))
        }
        BodyKind::BezierGroup { patches, .. } => {
            let mut rem = cv_index;
            for p in patches.iter_mut() {
                let nu = p.deg_u() + 1;
                let nv = p.deg_v() + 1;
                let count = nu * nv;
                if rem < count {
                    let i = rem / nv;
                    let j = rem % nv;
                    *p.cp_mut(i, j) += delta;
                    return Ok("Class-A Bézier CV");
                }
                rem -= count;
            }
            Err(format!("CV index {cv_index} out of range for Bézier patch"))
        }
        BodyKind::MultiSided { patch, .. } => {
            if cv_index != 0 {
                return Err("Multi-sided patch exposes center bubble CV #0".into());
            }
            patch.center_point += delta;
            Ok("N-Sided Bubble Center CV")
        }
        BodyKind::SubdCage { net, .. } => {
            if cv_index >= net.vertices.len() {
                return Err(format!("SubD vertex {cv_index} out of range"));
            }
            net.vertices[cv_index] += delta;
            Ok("SubD Control Cage Vertex")
        }
        BodyKind::CurvedTrimmed { tbrep, solid } if single_surface(tbrep, solid).is_some() => {
            let mut found = false;
            let moved = |s: &mut NurbsSurface| {
                if let Some(h) = s.control_points_hom_mut().get_mut(cv_index) {
                    let w = h.w;
                    *h += DVec4::new(delta.x * w, delta.y * w, delta.z * w, 0.0);
                    found = true;
                }
            };
            let new = crate::surface_tools::with_surfaces(tbrep, solid, moved);
            let Some(new) = new.filter(|_| found) else {
                return Err(format!("CV index {cv_index} out of range for the trimmed surface"));
            };
            *kind = new;
            Ok("Trimmed Surface CV")
        }
        BodyKind::SolidBRep { .. }
        | BodyKind::CurvedTrimmed { .. }
        | BodyKind::SdfField(_)
        | BodyKind::PolygonMesh { .. } => {
            Err("Direct CV drag operates on 3D Curves, NURBS, Class-A Bézier, xNURBS & SubD cages (use Face Push/Pull on solids)".into())
        }
    }
}

fn reflect_pt(p: DVec3, origin: DVec3, n: DVec3) -> DVec3 {
    p - 2.0 * ((p - origin).dot(n)) * n
}

fn reflect_vec(v: DVec3, n: DVec3) -> DVec3 {
    v - 2.0 * v.dot(n) * n
}

fn transform_multisided_patch(
    patch: &MultiSidedPatch,
    f_pt: impl Fn(DVec3) -> DVec3,
    f_vec: impl Fn(DVec3) -> DVec3,
) -> MultiSidedPatch {
    let new_ribbons: Vec<BoundaryRibbon> = patch
        .ribbons()
        .iter()
        .map(|r| {
            let pos_pts: Vec<DVec3> = r.position.control_points().iter().map(|&p| f_pt(p)).collect();
            let pos = BezierCurve::new(pos_pts).expect("transformed ribbon pos");
            let d1 = r.cross_d1.as_ref().map(|c| {
                let pts: Vec<DVec3> = c.control_points().iter().map(|&v| f_vec(v)).collect();
                BezierCurve::new(pts).expect("transformed d1")
            });
            let d2 = r.cross_d2.as_ref().map(|c| {
                let pts: Vec<DVec3> = c.control_points().iter().map(|&v| f_vec(v)).collect();
                BezierCurve::new(pts).expect("transformed d2")
            });
            BoundaryRibbon {
                position: pos,
                cross_d1: d1,
                cross_d2: d2,
                continuity: r.continuity,
            }
        })
        .collect();
    let mut out = MultiSidedPatch::new(new_ribbons, 1e-2).unwrap_or_else(|_| patch.clone());
    out.fullness = patch.fullness;
    out.center_point = f_pt(patch.center_point);
    out.interior_strength = patch.interior_strength;
    out
}

fn mirror_body_kind(kind: &mut BodyKind, origin: DVec3, n: DVec3) {
    match kind {
        BodyKind::SolidBRep { brep, .. } => {
            let vids: Vec<_> = brep.vertices.iter().map(|(id, _)| id).collect();
            for vid in vids {
                if let Some(v) = brep.vertices.get_mut(vid) {
                    v.point = reflect_pt(v.point, origin, n);
                }
            }
            let fids: Vec<_> = brep.faces.iter().map(|(id, _)| id).collect();
            for fid in fids {
                if let Some(f) = brep.faces.get_mut(fid) {
                    // Reflection reverses handedness: reverse vertex loop so outward normal & Euler χ=2 stay exact!
                    f.vertices.reverse();
                    f.normal = reflect_vec(f.normal, n).normalize();
                    let centroid = f
                        .vertices
                        .iter()
                        .filter_map(|&vid| brep.vertices.get(vid).map(|v| v.point))
                        .fold(DVec3::ZERO, |a, b| a + b)
                        / (f.vertices.len().max(1) as f64);
                    if let Ok(pl) = Plane::from_origin_normal(centroid, f.normal) {
                        f.surface = SurfaceGeom::Plane(pl);
                    }
                }
            }
        }
        BodyKind::CurvedTrimmed { tbrep, solid } => {
            // Rebuild symmetric primitive or mirror surface frames cleanly
            match &solid.oracle {
                SolidOracle::Cylinder { frame, radius, height } => {
                    let mut nf = *frame;
                    nf.origin = reflect_pt(frame.origin, origin, n);
                    nf.z_axis = reflect_vec(frame.z_axis, n).normalize();
                    let hint = if nf.z_axis.x.abs() < 0.9 { DVec3::X } else { DVec3::Y };
                    nf.x_axis = hint.cross(nf.z_axis).normalize();
                    nf.y_axis = nf.z_axis.cross(nf.x_axis).normalize();
                    let mut nt = TrimmedBRep::new();
                    let ns = create_trimmed_cylinder_with_frame(&mut nt, nf, *radius, *height, FeatureId(1));
                    *tbrep = nt;
                    *solid = ns;
                }
                SolidOracle::Sphere { center, radius } => {
                    let nc = reflect_pt(*center, origin, n);
                    let mut nt = TrimmedBRep::new();
                    let ns = create_trimmed_sphere(&mut nt, nc, *radius, FeatureId(1));
                    *tbrep = nt;
                    *solid = ns;
                }
                _ => {
                    let fids: Vec<_> = tbrep.faces.iter().map(|(id, _)| id).collect();
                    for fid in fids {
                        if let Some(f) = tbrep.faces.get_mut(fid) {
                            match &mut f.surface {
                                SurfaceGeom::Plane(p) => {
                                    p.origin = reflect_pt(p.origin, origin, n);
                                    p.x_axis = reflect_vec(p.x_axis, n).normalize();
                                    p.y_axis = reflect_vec(p.y_axis, n).normalize();
                                }
                                SurfaceGeom::Cylinder(c) => {
                                    c.frame.origin = reflect_pt(c.frame.origin, origin, n);
                                    c.frame.z_axis = reflect_vec(c.frame.z_axis, n).normalize();
                                    c.frame.x_axis = reflect_vec(c.frame.x_axis, n).normalize();
                                    c.frame.y_axis = c.frame.z_axis.cross(c.frame.x_axis).normalize();
                                }
                                SurfaceGeom::Sphere(sp) => {
                                    sp.frame.origin = reflect_pt(sp.frame.origin, origin, n);
                                }
                                _ => {}
                            }
                            f.orientation = !f.orientation;
                        }
                    }
                    solid.oracle = solid.oracle.mirror(origin, n);
                }
            }
        }
        BodyKind::Curve3D { curve, .. } => {
            for h in curve.control_points_hom_mut() {
                let w = h.w;
                let p = reflect_pt(DVec3::new(h.x / w, h.y / w, h.z / w), origin, n);
                *h = DVec4::new(p.x * w, p.y * w, p.z * w, w);
            }
        }
        BodyKind::NurbsGroup { surfaces, extra_mesh } => {
            for s in surfaces {
                for h in s.control_points_hom_mut() {
                    let w = h.w;
                    let p = reflect_pt(DVec3::new(h.x / w, h.y / w, h.z / w), origin, n);
                    *h = DVec4::new(p.x * w, p.y * w, p.z * w, w);
                }
                // Reflection reverses handedness (`du × dv` flips inward) -> reverse `u` to keep outward normals!
                *s = s.reverse_u();
            }
            if let Some((pos, nrm, tris)) = extra_mesh {
                for p in pos {
                    *p = reflect_pt(*p, origin, n);
                }
                for nv in nrm {
                    *nv = reflect_vec(*nv, n).normalize();
                }
                for t in tris {
                    t.swap(1, 2);
                }
            }
        }
        BodyKind::BezierGroup { patches, .. } => {
            for b in patches {
                let du = b.deg_u();
                let dv = b.deg_v();
                for i in 0..=du {
                    for j in 0..=dv {
                        let p = b.cp(i, j);
                        *b.cp_mut(i, j) = reflect_pt(p, origin, n);
                    }
                }
                // Reverse `u` rows to restore right-handed outward surface normals after reflection!
                for i in 0..=((du) / 2) {
                    let opp = du - i;
                    if i >= opp {
                        break;
                    }
                    for j in 0..=dv {
                        let a = b.cp(i, j);
                        let c = b.cp(opp, j);
                        *b.cp_mut(i, j) = c;
                        *b.cp_mut(opp, j) = a;
                    }
                }
            }
        }
        BodyKind::MultiSided { patch, fillets, .. } => {
            // Reverse ribbon loop + curve parameter direction when reflecting to keep outward normals consistent
            *patch = transform_multisided_patch(patch, |p| reflect_pt(p, origin, n), |v| reflect_vec(v, n));
            for b in fillets {
                let du = b.deg_u();
                let dv = b.deg_v();
                for i in 0..=du {
                    for j in 0..=dv {
                        let p = b.cp(i, j);
                        *b.cp_mut(i, j) = reflect_pt(p, origin, n);
                    }
                }
                for i in 0..=((du) / 2) {
                    let opp = du - i;
                    if i >= opp {
                        break;
                    }
                    for j in 0..=dv {
                        let a = b.cp(i, j);
                        let c = b.cp(opp, j);
                        *b.cp_mut(i, j) = c;
                        *b.cp_mut(opp, j) = a;
                    }
                }
            }
        }
        BodyKind::SubdCage { net, .. } => {
            for v in &mut net.vertices {
                *v = reflect_pt(*v, origin, n);
            }
            for f in &mut net.faces {
                f.reverse();
            }
        }
        BodyKind::SdfField(spec) => {
            spec.center = reflect_pt(spec.center, origin, n);
        }
        BodyKind::PolygonMesh {
            positions,
            normals,
            triangles,
            ..
        } => {
            for p in positions {
                *p = reflect_pt(*p, origin, n);
            }
            for nrm in normals {
                *nrm = reflect_vec(*nrm, n);
            }
            for t in triangles {
                t.swap(1, 2);
            }
        }
    }
}

/// Thickens an open `NurbsSurface` along its analytical surface normals into a closed 6-surface NURBS shell
/// (top offset + bottom offset + 4 exact ruled side-wall NURBS patches — STEP AP242 ready!).
fn thicken_nurbs_sheet(surf: &NurbsSurface, thickness: f64) -> Result<Vec<NurbsSurface>, String> {
    let nu = 10usize;
    let nv = 10usize;
    let (u0, u1) = surf.domain_u();
    let (v0, v1) = surf.domain_v();
    let params_u: Vec<f64> = (0..nu).map(|i| i as f64 / (nu - 1) as f64).collect();
    let params_v: Vec<f64> = (0..nv).map(|j| j as f64 / (nv - 1) as f64).collect();
    let half = 0.5 * thickness;

    let mut top_grid = vec![DVec3::ZERO; nu * nv];
    let mut bot_grid = vec![DVec3::ZERO; nu * nv];
    for (i, &su) in params_u.iter().enumerate() {
        let u = u0 + su * (u1 - u0);
        for (j, &sv) in params_v.iter().enumerate() {
            let v = v0 + sv * (v1 - v0);
            let e = surf.evaluate(u, v);
            let n = e.normal().unwrap_or(DVec3::Z);
            top_grid[i * nv + j] = e.point + n * half;
            bot_grid[i * nv + j] = e.point - n * half;
        }
    }
    let top = kernel_geom::interpolate_surface_grid(nu, nv, 3, 3, &params_u, &params_v, &top_grid)
        .map_err(|e| format!("Top offset failed: {e:?}"))?;
    let bot = kernel_geom::interpolate_surface_grid(nu, nv, 3, 3, &params_u, &params_v, &bot_grid)
        .map_err(|e| format!("Bottom offset failed: {e:?}"))?;

    let make_wall = |pts_a: &[DVec3], pts_b: &[DVec3]| -> Result<NurbsSurface, String> {
        let m = pts_a.len();
        let pu: Vec<f64> = (0..m).map(|k| k as f64 / (m - 1) as f64).collect();
        let pv = [0.0, 1.0];
        let mut g = Vec::with_capacity(m * 2);
        for k in 0..m {
            g.push(pts_a[k]);
            g.push(pts_b[k]);
        }
        kernel_geom::interpolate_surface_grid(m, 2, 3.min(m - 1), 1, &pu, &pv, &g)
            .map_err(|e| format!("Side wall failed: {e:?}"))
    };

    let v0_top: Vec<DVec3> = (0..nu).map(|i| top_grid[i * nv]).collect();
    let v0_bot: Vec<DVec3> = (0..nu).map(|i| bot_grid[i * nv]).collect();
    let v1_top: Vec<DVec3> = (0..nu).map(|i| top_grid[i * nv + (nv - 1)]).collect();
    let v1_bot: Vec<DVec3> = (0..nu).map(|i| bot_grid[i * nv + (nv - 1)]).collect();
    let u0_top: Vec<DVec3> = (0..nv).map(|j| top_grid[j]).collect();
    let u0_bot: Vec<DVec3> = (0..nv).map(|j| bot_grid[j]).collect();
    let u1_top: Vec<DVec3> = (0..nv).map(|j| top_grid[(nu - 1) * nv + j]).collect();
    let u1_bot: Vec<DVec3> = (0..nv).map(|j| bot_grid[(nu - 1) * nv + j]).collect();

    Ok(vec![
        top,
        bot.reverse_u(),
        make_wall(&v0_top, &v0_bot)?,
        make_wall(&v1_top, &v1_bot)?,
        make_wall(&u0_top, &u0_bot)?,
        make_wall(&u1_top, &u1_bot)?,
    ])
}

/// Builds a 4-sided Adaptive Multi-Span xNURBS B-Spline surface with G0/G1/G2 boundary + interior bubble guide.
fn build_adaptive_xnurbs_patch(
    origin: DVec3,
    continuity: &str,
    bubble: f64,
    tension: f64,
) -> Result<kernel_variational::AdaptiveXnurbsResult, String> {
    let half = 2.0;
    let mut constraints = Vec::new();
    let samples = 7usize;
    let want_g1 = continuity == "G1" || continuity == "G2";
    let want_g2 = continuity == "G2";

    // Smooth curved perimeter lying on an analytical dome + saddle boundary
    let edge_pt = |u: f64, v: f64| -> (DVec3, DVec3) {
        let x = origin.x + (2.0 * u - 1.0) * half;
        let y = origin.y + (2.0 * v - 1.0) * half;
        let z = origin.z + 0.35 * ((u * PI).sin() + (v * PI).sin()) * 0.5;
        let dz_dx = (0.35 * 0.5 * PI * (u * PI).cos()) / (2.0 * half);
        let dz_dy = (0.35 * 0.5 * PI * (v * PI).cos()) / (2.0 * half);
        let normal = DVec3::new(-dz_dx, -dz_dy, 1.0).normalize();
        (DVec3::new(x, y, z), normal)
    };

    for side in 0..4 {
        for k in 0..samples {
            let s = k as f64 / (samples - 1) as f64;
            let (u, v) = match side {
                0 => (s, 0.0),
                1 => (s, 1.0),
                2 => (0.0, s),
                _ => (1.0, s),
            };
            let (pt, n) = edge_pt(u, v);
            constraints.push(GeometricConstraint::Position {
                u,
                v,
                target: pt,
                weight: 1e4,
            });
            if want_g1 {
                constraints.push(GeometricConstraint::TangentPlane {
                    u,
                    v,
                    normal: n,
                    weight: 4e2,
                });
            }
            if want_g2 && k > 0 && k + 1 < samples {
                constraints.push(GeometricConstraint::Curvature {
                    u,
                    v,
                    normal: n,
                    l_uu: -0.15 * bubble,
                    m_uv: 0.0,
                    n_vv: -0.15 * bubble,
                    weight: 40.0,
                });
            }
        }
    }
    // Interior sculptural guide point controlled by `bubble`
    constraints.push(GeometricConstraint::Position {
        u: 0.5,
        v: 0.5,
        target: origin + DVec3::new(0.0, 0.0, 0.35 + bubble),
        weight: 2.5e3,
    });

    let cfg = AdaptiveXnurbsConfig {
        degree: 3,
        initial_spans: 3,
        max_refinements: 2,
        bend_weight: tension.clamp(0.1, 2.0),
        mvs_weight: 0.06 * tension.clamp(0.1, 2.0),
        ..AdaptiveXnurbsConfig::default()
    };
    solve_adaptive_xnurbs(cfg, &constraints).map_err(|e| format!("xNURBS solver error: {e:?}"))
}

/// Builds a genuine 3-, 5-, or 6-sided Várady-Salvi-Vaitkus transfinite ribbon xNURBS patch!
fn build_multisided_xnurbs_patch(
    origin: DVec3,
    sides: usize,
    continuity: &str,
    bubble: f64,
    tension: f64,
) -> Result<MultiSidedPatch, String> {
    let n = sides.clamp(3, 6);
    let radius = 2.2;
    let corners: Vec<DVec3> = (0..n)
        .map(|i| {
            let a = TAU * (i as f64) / (n as f64);
            let wave = 0.22 * ((i as f64) * 1.7).sin();
            origin + DVec3::new(radius * a.cos(), radius * a.sin(), wave)
        })
        .collect();

    let mut ribbons = Vec::with_capacity(n);
    for i in 0..n {
        let p0 = corners[i];
        let p3 = corners[(i + 1) % n];
        let mid = (p0 + p3) * 0.5;
        let radial_out = (mid - origin).normalize();
        let chord = (p3 - p0).length();
        let p1 = p0 + (p3 - p0) * 0.33 + radial_out * (0.12 * chord) + DVec3::Z * (0.14 * bubble);
        let p2 = p0 + (p3 - p0) * 0.67 + radial_out * (0.12 * chord) + DVec3::Z * (0.14 * bubble);
        let pos = BezierCurve::new(vec![p0, p1, p2, p3]).map_err(|e| format!("{e:?}"))?;

        let inward = (origin - mid).normalize() * (chord * 0.75) + DVec3::Z * (bubble * 0.45);
        let ribbon = match continuity {
            "G0" => BoundaryRibbon::from_curve(pos),
            "G1" => {
                let d1 = BezierCurve::new(vec![inward, inward]).map_err(|e| format!("{e:?}"))?;
                BoundaryRibbon::from_curve_g1(pos, d1)
            }
            _ => {
                let d1 = BezierCurve::new(vec![inward, inward]).map_err(|e| format!("{e:?}"))?;
                let d2 = BezierCurve::new(vec![DVec3::Z * (-0.35 * bubble), DVec3::Z * (-0.35 * bubble)])
                    .map_err(|e| format!("{e:?}"))?;
                BoundaryRibbon::from_curve_g2(pos, d1, d2)
            }
        };
        ribbons.push(ribbon);
    }

    let mut patch = MultiSidedPatch::new(ribbons, 1e-4).map_err(|e| format!("{e}"))?;
    patch.fullness = tension.clamp(0.15, 1.3);
    patch.center_point.z += bubble;
    Ok(patch)
}

/// Exact geometric & mass properties measurement report for Inspector / Measure tool.
#[derive(Debug, Clone, Default)]
pub struct MeasureReport {
    pub volume: Option<f64>,
    pub surface_area: Option<f64>,
    pub centroid: Option<DVec3>,
    pub dims: Option<DVec3>,
    pub curve_length: Option<f64>,
    pub curve_closed: Option<bool>,
    pub edge_length: Option<f64>,
    pub edge_dihedral_deg: Option<f64>,
    pub pair_distance: Option<f64>,
    pub pair_min_clearance: Option<f64>,
    pub manifold_chi: Option<isize>,
    pub is_closed: Option<bool>,
}

impl StudioDoc {
    /// Computes exact geometric mass properties & distances for the current selection.
    pub fn measure_selection(
        &self,
        selected_ids: &[u64],
        picked_edge: Option<(u64, usize)>,
    ) -> MeasureReport {
        let mut rep = MeasureReport::default();
        if let Some((bid, ei)) = picked_edge
            && let Some(body) = self.bodies.iter().find(|b| b.id == bid)
            && let Some(em) = body.cache.edges_meta.iter().find(|e| e.edge_index == ei)
        {
            rep.edge_length = Some(em.length);
            rep.edge_dihedral_deg = Some(em.dihedral_deg);
        }
        if selected_ids.len() >= 2
            && let (Some(a), Some(b)) = (
                self.bodies.iter().find(|x| x.id == selected_ids[0]),
                self.bodies.iter().find(|x| x.id == selected_ids[1]),
            )
        {
            let ca = (a.cache.aabb_min + a.cache.aabb_max) * 0.5;
            let cb = (b.cache.aabb_min + b.cache.aabb_max) * 0.5;
            rep.pair_distance = Some((cb - ca).length());
            // Exact AABB minimum separation distance (0 if overlapping)
            let dx = (a.cache.aabb_min.x - b.cache.aabb_max.x)
                .max(b.cache.aabb_min.x - a.cache.aabb_max.x)
                .max(0.0);
            let dy = (a.cache.aabb_min.y - b.cache.aabb_max.y)
                .max(b.cache.aabb_min.y - a.cache.aabb_max.y)
                .max(0.0);
            let dz = (a.cache.aabb_min.z - b.cache.aabb_max.z)
                .max(b.cache.aabb_min.z - a.cache.aabb_max.z)
                .max(0.0);
            rep.pair_min_clearance = Some((dx * dx + dy * dy + dz * dz).sqrt());
        }
        let Some(first_id) = selected_ids.first().copied() else {
            return rep;
        };
        let Some(body) = self.bodies.iter().find(|b| b.id == first_id) else {
            return rep;
        };
        let dims = body.cache.aabb_max - body.cache.aabb_min;
        if dims.x.is_finite() && dims.y.is_finite() && dims.z.is_finite() {
            rep.dims = Some(dims);
        }
        match &body.kind {
            BodyKind::SolidBRep { brep, solid } => {
                let m = brep.validate_solid(*solid);
                rep.volume = Some(brep.solid_volume(*solid).abs());
                rep.surface_area = Some(brep.solid_surface_area(*solid));
                rep.centroid = brep.solid_centroid(*solid);
                rep.manifold_chi = Some(m.euler_characteristic);
                rep.is_closed = Some(m.is_closed_manifold);
            }
            BodyKind::CurvedTrimmed { .. } => {
                let mut area = 0.0;
                let mut vol6 = 0.0;
                let mut mom = DVec3::ZERO;
                for &[ia, ib, ic] in &body.cache.triangles {
                    let pa = body.cache.positions[ia as usize];
                    let pb = body.cache.positions[ib as usize];
                    let pc = body.cache.positions[ic as usize];
                    area += 0.5 * (pb - pa).cross(pc - pa).length();
                    let v6 = pa.dot(pb.cross(pc));
                    vol6 += v6;
                    mom += (pa + pb + pc) * (v6 * 0.25);
                }
                rep.surface_area = Some(area);
                rep.volume = Some((vol6 / 6.0).abs());
                if vol6.abs() > 1e-10 {
                    rep.centroid = Some(mom / vol6);
                }
                rep.is_closed = Some(true);
            }
            BodyKind::Curve3D { curve, closed } => {
                rep.curve_length = Some(curve.arc_length(32));
                rep.curve_closed = Some(*closed);
            }
            _ => {
                let mut area = 0.0;
                for &[ia, ib, ic] in &body.cache.triangles {
                    let pa = body.cache.positions[ia as usize];
                    let pb = body.cache.positions[ib as usize];
                    let pc = body.cache.positions[ic as usize];
                    area += 0.5 * (pb - pa).cross(pc - pa).length();
                }
                if area > 1e-9 {
                    rep.surface_area = Some(area);
                }
            }
        }
        rep
    }

    /// Extrudes one or more closed 2D sketch profiles (including any nested inner holes!)
    /// from an arbitrary 3D `Axis3` sketch plane into watertight `SolidBRep` bodies.
    pub fn extrude_sketch_profiles(
        &mut self,
        plane: Axis3,
        profiles: &[crate::sketch_ui::SketchProfile],
        depth: f64,
        draft_deg: f64,
        symmetric: bool,
    ) -> Result<String, String> {
        let t0 = Instant::now();
        if profiles.is_empty() {
            return Err("No closed 2D profile detected in sketch".into());
        }
        let d = depth.clamp(0.05, 30.0);
        let draft_rad = draft_deg.clamp(0.0, 20.0).to_radians();
        let mut frame = plane;
        if symmetric {
            frame.origin -= frame.z_axis * (0.5 * d);
        }

        self.push_undo();
        let mut created_ids = Vec::new();
        let mut total_holes = 0usize;
        for prof in profiles {
            if prof.outer.len() < 3 {
                continue;
            }
            let f_outer = self.alloc_feature();
            let mut brep = BRep::new();
            let ext = extrude_profile_brep(
                &mut brep,
                frame,
                &ensure_ccw(prof.outer.clone()),
                d,
                draft_rad,
                f_outer,
            )
            .map_err(|e| format!("Sketch extrude failed: {e:?}"))?;
            let mut cur_solid = ext.solid;

            // Cut every nested inner hole loop cleanly all the way through the extruded solid!
            let mut hole_frame = frame;
            hole_frame.origin -= frame.z_axis * 0.1;
            for hole in &prof.holes {
                if hole.len() < 3 {
                    continue;
                }
                let f_h1 = self.alloc_feature();
                let f_h2 = self.alloc_feature();
                if let Ok(hext) = extrude_profile_brep(
                    &mut brep,
                    hole_frame,
                    &ensure_ccw(hole.clone()),
                    d + 0.2,
                    0.0,
                    f_h1,
                ) && let Some(cut_s) =
                    boolean_op(&mut brep, cur_solid, hext.solid, BooleanOp::Difference, f_h2)
                {
                    cur_solid = cut_s;
                    total_holes += 1;
                }
            }
            let new_id = self.add_body(
                format!("Sketch Solid #{}", self.next_id),
                BodyKind::SolidBRep {
                    brep,
                    solid: cur_solid,
                },
            );
            created_ids.push(new_id);
        }
        if created_ids.is_empty() {
            self.undo_stack.pop();
            self.undo_ops.pop();
            return Err("No valid closed profiles to extrude".into());
        }
        let msg = format!(
            "Extruded {} sketch profile(s) ({} hole(s), depth {d:.2}, draft {draft_deg:.1}°) -> Solid #{}",
            created_ids.len(),
            total_holes,
            created_ids.last().copied().unwrap_or(0)
        );
        self.stamp_last_op("sketch_extrude", format!("Sketch Extrude ({d:.1})"));
        self.record_parametric_feature(
            "sketch_extrude",
            format!("Sketch Extrude ({d:.1})"),
            FeatureRecipe::SketchExtrude {
                plane,
                profiles: profiles.to_vec(),
                depth: d,
                draft_deg: draft_deg.clamp(0.0, 20.0),
                symmetric,
                sketch: None,
            },
        );
        self.last_ms = t0.elapsed().as_secs_f64() * 1000.0;
        self.last_message = msg.clone();
        Ok(msg)
    }

    /// Extrudes (Boss +) or Cuts (Pocket −) one or more sketched profiles (with inner holes!)
    /// directly onto a planar face of a solid body.
    pub fn sketch_profiles_on_face(
        &mut self,
        body_id: u64,
        face_index: usize,
        profiles: &[crate::sketch_ui::SketchProfile],
        depth: f64,
        draft_deg: f64,
        boss: bool,
    ) -> Result<String, String> {
        let t0 = Instant::now();
        if profiles.is_empty() {
            return Err("No closed 2D profile detected in sketch".into());
        }
        let idx = self.find_idx(body_id)?;
        let f0 = self.alloc_feature();
        let (mut brep_new, mut cur_solid) = promote_body_to_brep(&self.bodies[idx].kind, f0)?;
        let d = depth.clamp(0.05, 20.0);
        let draft_rad = draft_deg.clamp(0.0, 20.0).to_radians();

        let faces = brep_new
            .solids
            .get(cur_solid)
            .ok_or("Solid missing")?
            .faces
            .clone();
        let f_idx = face_index.min(faces.len().saturating_sub(1));
        let pre_face_ref = brep_new.capture_face_ref(cur_solid, f_idx);
        let fid = faces[f_idx];
        let face = brep_new.faces.get(fid).ok_or("Face missing")?.clone();
        let n = face.normal.normalize();
        let centroid = brep_new.face_centroid(fid);
        let ref_v = if n.x.abs() < 0.9 { DVec3::X } else { DVec3::Y };
        let u_ax = ref_v.cross(n).normalize();
        let v_ax = n.cross(u_ax);
        let eps = 1e-3;

        for prof in profiles {
            if prof.outer.len() < 3 {
                continue;
            }
            let f1 = self.alloc_feature();
            let f2 = self.alloc_feature();
            if boss {
                let frame = Axis3 {
                    origin: centroid - n * eps,
                    x_axis: u_ax,
                    y_axis: v_ax,
                    z_axis: n,
                };
                let mut boss_solid = extrude_profile_brep(
                    &mut brep_new,
                    frame,
                    &ensure_ccw(prof.outer.clone()),
                    d + eps,
                    draft_rad,
                    f1,
                )
                .map_err(|e| format!("Boss extrude failed: {e:?}"))?
                .solid;
                let mut h_frame = frame;
                h_frame.origin -= n * 0.05;
                for hole in &prof.holes {
                    if hole.len() >= 3 {
                        let fh1 = self.alloc_feature();
                        let fh2 = self.alloc_feature();
                        if let Ok(he) = extrude_profile_brep(
                            &mut brep_new,
                            h_frame,
                            &ensure_ccw(hole.clone()),
                            d + 0.15,
                            0.0,
                            fh1,
                        ) && let Some(s) =
                            boolean_op(&mut brep_new, boss_solid, he.solid, BooleanOp::Difference, fh2)
                        {
                            boss_solid = s;
                        }
                    }
                }
                cur_solid = boolean_op(&mut brep_new, cur_solid, boss_solid, BooleanOp::Union, f2)
                    .ok_or("Boss union failed")?;
            } else {
                let neg_n = -n;
                let v_ax_neg = neg_n.cross(u_ax);
                let frame = Axis3 {
                    origin: centroid + n * eps,
                    x_axis: u_ax,
                    y_axis: v_ax_neg,
                    z_axis: neg_n,
                };
                let flip_poly = |pts: &[DVec2]| -> Vec<DVec2> {
                    ensure_ccw(pts.iter().map(|p| DVec2::new(p.x, -p.y)).collect())
                };
                let mut cut_solid = extrude_profile_brep(
                    &mut brep_new,
                    frame,
                    &flip_poly(&prof.outer),
                    d + eps,
                    draft_rad,
                    f1,
                )
                .map_err(|e| format!("Pocket cut extrude failed: {e:?}"))?
                .solid;
                let mut h_frame = frame;
                h_frame.origin -= neg_n * 0.05;
                for hole in &prof.holes {
                    if hole.len() >= 3 {
                        let fh1 = self.alloc_feature();
                        let fh2 = self.alloc_feature();
                        if let Ok(he) = extrude_profile_brep(
                            &mut brep_new,
                            h_frame,
                            &flip_poly(hole),
                            d + 0.15,
                            0.0,
                            fh1,
                        ) && let Some(s) =
                            boolean_op(&mut brep_new, cut_solid, he.solid, BooleanOp::Difference, fh2)
                        {
                            cut_solid = s;
                        }
                    }
                }
                cur_solid = boolean_op(&mut brep_new, cur_solid, cut_solid, BooleanOp::Difference, f2)
                    .ok_or("Pocket cut failed (would erase entire solid)")?;
            }
        }

        let rep = brep_new.validate_solid(cur_solid);
        self.push_undo();
        self.bodies[idx].kind = BodyKind::SolidBRep {
            brep: brep_new,
            solid: cur_solid,
        };
        self.bodies[idx].cache = build_display_cache(&self.bodies[idx].kind);
        let msg = format!(
            "Sketch-on-Face #{f_idx} ({}, {} profile(s), depth {d:.2}) -> {} faces, χ={}, closed={}",
            if boss { "Boss +" } else { "Pocket −" },
            profiles.len(),
            rep.face_count,
            rep.euler_characteristic,
            rep.is_closed_manifold
        );
        let f_op = if boss { "sketch_extrude" } else { "boolean" };
        let f_lbl = if boss { format!("Boss +{d:.1}") } else { format!("Pocket −{d:.1}") };
        self.stamp_last_op(f_op, f_lbl.clone());
        self.record_parametric_feature_with_refs(
            f_op,
            f_lbl,
            FeatureRecipe::SketchOnFace {
                body_id,
                face_index: f_idx,
                profiles: profiles.to_vec(),
                depth: d,
                draft_deg: draft_deg.clamp(0.0, 20.0),
                boss,
                sketch: None,
            },
            pre_face_ref.into_iter().collect(),
            Vec::new(),
        );
        self.last_ms = t0.elapsed().as_secs_f64() * 1000.0;
        self.last_message = msg.clone();
        Ok(msg)
    }

    /// Revolves a closed 2D sketch profile around a 2D axis `(axis_origin_2d, axis_dir_2d)` lying
    /// in `plane`, producing a watertight smooth-grouped `SolidBRep`.
    pub fn revolve_sketch_profile(
        &mut self,
        plane: Axis3,
        profile: &[DVec2],
        axis_origin_2d: DVec2,
        axis_dir_2d: DVec2,
        angle_deg: f64,
    ) -> Result<String, String> {
        let t0 = Instant::now();
        if profile.len() < 3 {
            return Err("Revolve requires a closed 2D profile".into());
        }
        let dir2 = if axis_dir_2d.length_squared() > 1e-12 {
            axis_dir_2d.normalize()
        } else {
            DVec2::new(0.0, 1.0)
        };
        let rad2 = DVec2::new(dir2.y, -dir2.x).normalize();

        // Pick radial sign so the profile centroid lies on positive `r`
        let cen = profile.iter().copied().fold(DVec2::ZERO, |a, b| a + b) / (profile.len() as f64);
        let r_sign = if (cen - axis_origin_2d).dot(rad2) < 0.0 { -1.0 } else { 1.0 };
        let rad2_pos = rad2 * r_sign;

        let profile_rz: Vec<DVec2> = profile
            .iter()
            .map(|&p| {
                let d = p - axis_origin_2d;
                DVec2::new(d.dot(rad2_pos).max(0.0), d.dot(dir2))
            })
            .collect();

        let ax_origin_3d =
            plane.origin + plane.x_axis * axis_origin_2d.x + plane.y_axis * axis_origin_2d.y;
        let ax_z = (plane.x_axis * dir2.x + plane.y_axis * dir2.y).normalize();
        let ax_x = (plane.x_axis * rad2_pos.x + plane.y_axis * rad2_pos.y).normalize();
        let ax_y = ax_z.cross(ax_x).normalize();
        let axis_frame = Axis3 {
            origin: ax_origin_3d,
            x_axis: ax_x,
            y_axis: ax_y,
            z_axis: ax_z,
        };

        let feat = self.alloc_feature();
        let mut brep = BRep::new();
        let solid = revolve_profile_brep(
            &mut brep,
            &profile_rz,
            axis_frame,
            angle_deg.clamp(15.0, 360.0).to_radians(),
            36,
            feat,
        )
        .map_err(|e| format!("Sketch Revolve failed: {e:?}"))?;
        let rep = brep.validate_solid(solid);
        self.push_undo();
        let new_id = self.add_body(
            format!("Sketch Revolve #{}", self.next_id),
            BodyKind::SolidBRep { brep, solid },
        );
        let msg = format!(
            "Revolved Sketch ({angle_deg:.0}°) -> Watertight Solid #{new_id} ({} faces, χ={}, closed={})",
            rep.face_count, rep.euler_characteristic, rep.is_closed_manifold
        );
        self.stamp_last_op("revolve", format!("Sketch Revolve {angle_deg:.0}°"));
        self.record_parametric_feature(
            "revolve",
            format!("Sketch Revolve {angle_deg:.0}°"),
            FeatureRecipe::SketchRevolve {
                plane,
                profile: profile.to_vec(),
                axis_origin_2d,
                axis_dir_2d,
                angle_deg: angle_deg.clamp(15.0, 360.0),
                sketch: None,
            },
        );
        self.last_ms = t0.elapsed().as_secs_f64() * 1000.0;
        self.last_message = msg.clone();
        Ok(msg)
    }

    /// Commits closed 2D loops and open 2D polylines from a sketch on `plane` as live `BodyKind::Curve3D` bodies.
    /// Puts the curves of a sketch into the document, each with the exact shape that was drawn.
    pub fn commit_sketch_curves(&mut self, plane: Axis3, sketch: SketchSnapshot) -> Result<String, String> {
        let t0 = Instant::now();
        let curves = sketch.sketch.nurbs_curves(&plane, 1e-3).map_err(|e| format!("Sketch Curves failed: {e:?}"))?;
        if curves.is_empty() {
            return Err("There are no curves in this sketch".into());
        }
        self.push_undo();
        let added = curves.len();
        for (curve, closed) in curves {
            let what = if closed { "Sketch Profile" } else { "Sketch Curve" };
            self.add_body(format!("{what} #{}", self.next_id), BodyKind::Curve3D { curve, closed });
        }
        let label = format!("Sketch Curves ({added})");
        self.stamp_last_op("create_curve", label.clone());
        let (closed_loops, open_polylines) = (Vec::new(), Vec::new());
        self.record_parametric_feature(
            "create_curve",
            label,
            FeatureRecipe::SketchCurves { plane, closed_loops, open_polylines, sketch: Some(sketch) },
        );
        self.last_ms = t0.elapsed().as_secs_f64() * 1000.0;
        self.last_message = format!("Created {added} curve{} from the sketch", if added == 1 { "" } else { "s" });
        Ok(self.last_message.clone())
    }

    /// The sketch curves of older files: straight lines between points on the drawn curves.
    fn commit_sketch_polylines(
        &mut self,
        plane: Axis3,
        closed_loops: &[Vec<DVec2>],
        open_polylines: &[Vec<DVec2>],
    ) -> Result<String, String> {
        let t0 = Instant::now();
        let to3 = |p: DVec2| plane.origin + plane.x_axis * p.x + plane.y_axis * p.y;
        self.push_undo();
        let mut added = 0usize;
        for lp in closed_loops {
            if lp.len() < 3 {
                continue;
            }
            let mut pts3: Vec<DVec3> = lp.iter().map(|&p| to3(p)).collect();
            pts3.push(pts3[0]);
            if let Ok(curve) = interpolate_nurbs_curve(&pts3, 1) {
                self.add_body(
                    format!("Sketch Profile #{}", self.next_id),
                    BodyKind::Curve3D { curve, closed: true },
                );
                added += 1;
            }
        }
        if added == 0 {
            for pl in open_polylines {
                if pl.len() < 2 {
                    continue;
                }
                let pts3: Vec<DVec3> = pl.iter().map(|&p| to3(p)).collect();
                if let Ok(curve) = interpolate_nurbs_curve(&pts3, 1) {
                    self.add_body(
                        format!("Sketch Curve #{}", self.next_id),
                        BodyKind::Curve3D { curve, closed: false },
                    );
                    added += 1;
                }
            }
        }
        if added == 0 {
            self.undo_stack.pop();
            self.undo_ops.pop();
            return Err("No geometry in sketch to commit as 3D curves".into());
        }
        let msg = format!("Committed {added} live 3D curve(s) from 2D sketch");
        self.stamp_last_op("create_curve", format!("Sketch Curves ({added})"));
        self.record_parametric_feature(
            "create_curve",
            format!("Sketch Curves ({added})"),
            FeatureRecipe::SketchCurves {
                plane,
                closed_loops: closed_loops.to_vec(),
                open_polylines: open_polylines.to_vec(),
                sketch: None,
            },
        );
        self.last_ms = t0.elapsed().as_secs_f64() * 1000.0;
        self.last_message = msg.clone();
        Ok(msg)
    }
}

/// Computes exact axis-angle `(axis, angle_rad)` rotating right-handed frame `[r0, s0, t0]`
/// onto `[r1, s1, t1]`, used by Bishop-RMF curve path arraying.
fn axis_angle_between_frames(
    r0: DVec3,
    s0: DVec3,
    t0: DVec3,
    r1: DVec3,
    s1: DVec3,
    t1: DVec3,
) -> Option<(DVec3, f64)> {
    // M = F1 * F0^T where columns of Fk are (rk, sk, tk)
    let m00 = r1.x * r0.x + s1.x * s0.x + t1.x * t0.x;
    let m01 = r1.x * r0.y + s1.x * s0.y + t1.x * t0.y;
    let m02 = r1.x * r0.z + s1.x * s0.z + t1.x * t0.z;
    let m10 = r1.y * r0.x + s1.y * s0.x + t1.y * t0.x;
    let m11 = r1.y * r0.y + s1.y * s0.y + t1.y * t0.y;
    let m12 = r1.y * r0.z + s1.y * s0.z + t1.y * t0.z;
    let m20 = r1.z * r0.x + s1.z * s0.x + t1.z * t0.x;
    let m21 = r1.z * r0.y + s1.z * s0.y + t1.z * t0.y;
    let m22 = r1.z * r0.z + s1.z * s0.z + t1.z * t0.z;

    let tr = m00 + m11 + m22;
    let cos_th = ((tr - 1.0) * 0.5).clamp(-1.0, 1.0);
    let theta = cos_th.acos();
    if theta < 1e-6 {
        return None;
    }
    if theta > PI - 1e-4 {
        // 180-degree rotation: pick largest column of M + I
        let c0 = DVec3::new(m00 + 1.0, m10, m20);
        let c1 = DVec3::new(m01, m11 + 1.0, m21);
        let c2 = DVec3::new(m02, m12, m22 + 1.0);
        let best = [c0, c1, c2]
            .into_iter()
            .max_by(|a, b| a.length_squared().total_cmp(&b.length_squared()))
            .unwrap();
        if best.length_squared() > 1e-12 {
            return Some((best.normalize(), PI));
        }
        return None;
    }
    let ax = DVec3::new(m21 - m12, m02 - m20, m10 - m01);
    if ax.length_squared() < 1e-12 {
        None
    } else {
        Some((ax.normalize(), theta))
    }
}

/// Builds a watertight smooth-grouped closed manifold `BRep` solid pipe along any 3D curve
/// (open rails get exact planar start/end caps with `χ = 2`; closed loops weld seamlessly with `χ = 0`).
fn build_pipe_solid_brep(
    curve: &NurbsCurve,
    radius: f64,
    closed_rail: bool,
    feat: FeatureId,
) -> Result<(BRep, SolidId), String> {
    let n_stations = 24usize;
    let n_ring = 20usize;
    let frames = compute_bishop_frames(curve, n_stations)
        .map_err(|e| format!("Solid pipe Bishop frames failed: {e:?}"))?;
    let actually_closed = closed_rail
        && (frames[0].origin - frames[n_stations - 1].origin).length() < 1e-2;
    let used_stations = if actually_closed {
        n_stations - 1
    } else {
        n_stations
    };

    let mut brep = BRep::new();
    let mut rings: Vec<Vec<kernel_brep::VertexId>> = Vec::with_capacity(used_stations);
    // For closed loops, linearly distribute the closing twist angle so start & end rings meet seamlessly!
    let twist_correction = if actually_closed {
        let f0 = frames[0];
        let fl = frames[n_stations - 1];
        let proj_r = fl.r_axis.dot(f0.r_axis);
        let proj_s = fl.r_axis.dot(f0.s_axis);
        proj_s.atan2(proj_r)
    } else {
        0.0
    };

    for (j, fr) in frames.iter().take(used_stations).enumerate() {
        let phase = -twist_correction * (j as f64) / (used_stations as f64);
        let mut ring = Vec::with_capacity(n_ring);
        for i in 0..n_ring {
            let ang = TAU * (i as f64) / (n_ring as f64) + phase;
            let p = fr.origin + (fr.r_axis * ang.cos() + fr.s_axis * ang.sin()) * radius;
            ring.push(brep.add_vertex(p));
        }
        rings.push(ring);
    }

    let pipe_group = brep.alloc_surface_group();
    let mut face_ids = Vec::new();
    let mut push_face = |brep: &mut BRep, vids: Vec<kernel_brep::VertexId>, sg: u64, label: &'static str| {
        let pts: Vec<DVec3> = vids
            .iter()
            .filter_map(|&v| brep.vertices.get(v).map(|vt| vt.point))
            .collect();
        if pts.len() < 3 {
            return;
        }
        let mut n = DVec3::ZERO;
        for k in 0..pts.len() {
            let a = pts[k];
            let b = pts[(k + 1) % pts.len()];
            n.x += (a.y - b.y) * (a.z + b.z);
            n.y += (a.z - b.z) * (a.x + b.x);
            n.z += (a.x - b.x) * (a.y + b.y);
        }
        if n.length_squared() < 1e-18 {
            return;
        }
        let normal = n.normalize();
        let cen = pts.iter().copied().fold(DVec3::ZERO, |a, b| a + b) / (pts.len() as f64);
        let pl = Plane::from_origin_normal(pts[0], normal).unwrap_or(Plane {
            origin: pts[0],
            x_axis: DVec3::X,
            y_axis: DVec3::Y,
            u_range: (-1.0, 1.0),
            v_range: (-1.0, 1.0),
        });
        let tag = brep.provenance.record(
            feat,
            kernel_brep::ProvenanceOp::Created,
            Vec::new(),
            None,
            label,
            cen,
            normal,
        );
        let fid = brep.faces.insert(kernel_brep::Face {
            vertices: vids,
            normal,
            surface: SurfaceGeom::Plane(pl),
            tag,
            surface_group: sg,
        });
        brep.provenance.bind_face(tag, fid);
        face_ids.push(fid);
    };

    let seg_count = if actually_closed {
        used_stations
    } else {
        used_stations - 1
    };
    for j in 0..seg_count {
        let nj = (j + 1) % used_stations;
        for i in 0..n_ring {
            let ni = (i + 1) % n_ring;
            push_face(
                &mut brep,
                vec![rings[j][i], rings[j][ni], rings[nj][ni], rings[nj][i]],
                pipe_group,
                "pipe_wall",
            );
        }
    }

    if !actually_closed {
        let mut start_cap = rings[0].clone();
        start_cap.reverse();
        push_face(&mut brep, start_cap, 0, "pipe_start_cap");
        let end_cap = rings[used_stations - 1].clone();
        push_face(&mut brep, end_cap, 0, "pipe_end_cap");
    }

    let solid = brep.solids.insert(kernel_brep::Solid {
        faces: face_ids.clone(),
    });
    if brep.solid_volume(solid) < 0.0 {
        for &fid in &face_ids {
            if let Some(f) = brep.faces.get_mut(fid) {
                f.vertices.reverse();
                f.normal = -f.normal;
            }
        }
    }
    Ok((brep, solid))
}

/// Builds a watertight smooth-grouped closed manifold `BRep` solid by lofting 2+ closed curves
/// and capping both ends with exact planar faces (`χ = 2`, Boolean/Fillet/Shell ready!).
fn build_loft_solid_brep(curves: &[NurbsCurve], feat: FeatureId) -> Result<(BRep, SolidId), String> {
    if curves.len() < 2 {
        return Err("Solid Loft requires at least 2 closed section curves".into());
    }
    let refs: Vec<&NurbsCurve> = curves.iter().collect();
    let v_deg = (refs.len() - 1).min(3);
    let surf = loft_curves(&refs, 25, 3, v_deg)
        .map_err(|e| format!("Solid Loft NURBS evaluation failed: {e:?}"))?;
    let (u0, u1) = surf.domain_u();
    let (v0, v1) = surf.domain_v();
    let n_ring = 24usize;
    let n_stations = (curves.len() * 6).clamp(12, 28);

    let mut brep = BRep::new();
    let mut rings: Vec<Vec<kernel_brep::VertexId>> = Vec::with_capacity(n_stations);
    for j in 0..n_stations {
        let v = v0 + (v1 - v0) * (j as f64) / ((n_stations - 1) as f64);
        let mut ring = Vec::with_capacity(n_ring);
        for i in 0..n_ring {
            let u = u0 + (u1 - u0) * (i as f64) / (n_ring as f64);
            let p = surf.evaluate(u, v).point;
            ring.push(brep.add_vertex(p));
        }
        rings.push(ring);
    }

    let loft_group = brep.alloc_surface_group();
    let mut face_ids = Vec::new();
    let mut push_face = |brep: &mut BRep, vids: Vec<kernel_brep::VertexId>, sg: u64, label: &'static str| {
        let pts: Vec<DVec3> = vids
            .iter()
            .filter_map(|&v| brep.vertices.get(v).map(|vt| vt.point))
            .collect();
        if pts.len() < 3 {
            return;
        }
        let mut n = DVec3::ZERO;
        for k in 0..pts.len() {
            let a = pts[k];
            let b = pts[(k + 1) % pts.len()];
            n.x += (a.y - b.y) * (a.z + b.z);
            n.y += (a.z - b.z) * (a.x + b.x);
            n.z += (a.x - b.x) * (a.y + b.y);
        }
        if n.length_squared() < 1e-18 {
            return;
        }
        let normal = n.normalize();
        let cen = pts.iter().copied().fold(DVec3::ZERO, |a, b| a + b) / (pts.len() as f64);
        let pl = Plane::from_origin_normal(pts[0], normal).unwrap_or(Plane {
            origin: pts[0],
            x_axis: DVec3::X,
            y_axis: DVec3::Y,
            u_range: (-1.0, 1.0),
            v_range: (-1.0, 1.0),
        });
        let tag = brep.provenance.record(
            feat,
            kernel_brep::ProvenanceOp::Created,
            Vec::new(),
            None,
            label,
            cen,
            normal,
        );
        let fid = brep.faces.insert(kernel_brep::Face {
            vertices: vids,
            normal,
            surface: SurfaceGeom::Plane(pl),
            tag,
            surface_group: sg,
        });
        brep.provenance.bind_face(tag, fid);
        face_ids.push(fid);
    };

    for j in 0..(n_stations - 1) {
        for i in 0..n_ring {
            let ni = (i + 1) % n_ring;
            push_face(
                &mut brep,
                vec![rings[j][i], rings[j][ni], rings[j + 1][ni], rings[j + 1][i]],
                loft_group,
                "loft_wall",
            );
        }
    }
    let mut start_cap = rings[0].clone();
    start_cap.reverse();
    push_face(&mut brep, start_cap, 0, "loft_start_cap");
    let end_cap = rings[n_stations - 1].clone();
    push_face(&mut brep, end_cap, 0, "loft_end_cap");

    let solid = brep.solids.insert(kernel_brep::Solid {
        faces: face_ids.clone(),
    });
    if brep.solid_volume(solid) < 0.0 {
        for &fid in &face_ids {
            if let Some(f) = brep.faces.get_mut(fid) {
                f.vertices.reverse();
                f.normal = -f.normal;
            }
        }
    }
    Ok((brep, solid))
}

/// Fits a genuine Várady–Salvi–Vaitkus N-sided xNURBS `MultiSidedPatch` directly across 3..=6
/// real user-selected 3D boundary curves (auto-ordering and auto-orienting them into a closed loop!).
fn build_multisided_patch_from_curves(
    curves: &[NurbsCurve],
    continuity: &str,
    bubble: f64,
    tension: f64,
) -> Result<MultiSidedPatch, String> {
    let n = curves.len();
    if !(3..=6).contains(&n) {
        return Err("Multi-sided xNURBS curve fit requires 3 to 6 boundary curves".into());
    }
    // Order curves into a continuous closed loop
    let mut remaining: Vec<NurbsCurve> = curves.to_vec();
    let mut ordered: Vec<NurbsCurve> = vec![remaining.remove(0)];
    while !remaining.is_empty() {
        let cur_end = {
            let c = ordered.last().unwrap();
            c.evaluate(c.domain().1).point
        };
        let mut best: Option<(usize, bool, f64)> = None;
        for (i, cand) in remaining.iter().enumerate() {
            let (t0, t1) = cand.domain();
            let d_fwd = (cur_end - cand.evaluate(t0).point).length();
            let d_rev = (cur_end - cand.evaluate(t1).point).length();
            if best.is_none_or(|b| d_fwd < b.2) {
                best = Some((i, false, d_fwd));
            }
            if best.is_none_or(|b| d_rev < b.2) {
                best = Some((i, true, d_rev));
            }
        }
        let (idx, flip, _) = best.unwrap();
        let mut seg = remaining.remove(idx);
        if flip {
            seg = seg.reverse();
        }
        ordered.push(seg);
    }

    // Fit exact cubic Bezier curve to each ordered boundary curve, snapping corners cleanly
    let mut bezs: Vec<[DVec3; 4]> = Vec::with_capacity(n);
    for c in &ordered {
        let (t0, t1) = c.domain();
        let q0 = c.evaluate(t0).point;
        let q1 = c.evaluate(t0 + (t1 - t0) / 3.0).point;
        let q2 = c.evaluate(t0 + 2.0 * (t1 - t0) / 3.0).point;
        let q3 = c.evaluate(t1).point;
        // Exact cubic Bezier interpolating q0, q1, q2, q3 at t = 0, 1/3, 2/3, 1
        let b1 = (-5.0 * q0 + 18.0 * q1 - 9.0 * q2 + 2.0 * q3) / 6.0;
        let b2 = (2.0 * q0 - 9.0 * q1 + 18.0 * q2 - 5.0 * q3) / 6.0;
        bezs.push([q0, b1, b2, q3]);
    }
    // Snap consecutive corners to shared exact midpoint for airtight G0 loop closure
    for i in 0..n {
        let next = (i + 1) % n;
        let shared = (bezs[i][3] + bezs[next][0]) * 0.5;
        bezs[i][3] = shared;
        bezs[next][0] = shared;
    }

    let corners: Vec<DVec3> = bezs.iter().map(|b| b[0]).collect();
    let center = corners.iter().copied().fold(DVec3::ZERO, |a, b| a + b) / (n as f64);
    let loop_n = best_fit_curve_plane_normal(&corners);

    let mut ribbons = Vec::with_capacity(n);
    for b in &bezs {
        let pos = BezierCurve::new(b.to_vec()).map_err(|e| format!("{e:?}"))?;
        let mid = pos.evaluate(0.5).point;
        let chord = (b[3] - b[0]).length().max(0.1);
        let to_center = center - mid;
        let inward_dir = if to_center.length_squared() > 1e-10 {
            to_center.normalize()
        } else {
            DVec3::X
        };
        let inward = inward_dir * (chord * 0.75) + loop_n * (bubble * 0.45);
        let ribbon = match continuity {
            "G0" => BoundaryRibbon::from_curve(pos),
            "G1" => {
                let d1 = BezierCurve::new(vec![inward, inward]).map_err(|e| format!("{e:?}"))?;
                BoundaryRibbon::from_curve_g1(pos, d1)
            }
            _ => {
                let d1 = BezierCurve::new(vec![inward, inward]).map_err(|e| format!("{e:?}"))?;
                let d2 = BezierCurve::new(vec![
                    loop_n * (-0.35 * bubble),
                    loop_n * (-0.35 * bubble),
                ])
                .map_err(|e| format!("{e:?}"))?;
                BoundaryRibbon::from_curve_g2(pos, d1, d2)
            }
        };
        ribbons.push(ribbon);
    }

    let mut patch = MultiSidedPatch::new(ribbons, 1e-2).map_err(|e| format!("{e}"))?;
    patch.fullness = tension.clamp(0.15, 1.3);
    patch.center_point += loop_n * bubble;
    Ok(patch)
}

/// Built-in reusable mechanical Assets library for the Outliner `Assets` tab.
fn build_builtin_asset(key: &str, f1: FeatureId, f2: FeatureId) -> Result<(String, BodyKind), String> {
    match key {
        "hex_bolt" => {
            let mut brep = BRep::new();
            let hex: Vec<DVec2> = (0..6)
                .map(|k| {
                    let a = TAU * (k as f64) / 6.0;
                    DVec2::new(0.85 * a.cos(), 0.85 * a.sin())
                })
                .collect();
            let head = extrude_profile_brep(&mut brep, Axis3::world(DVec3::new(0.0, 0.0, 2.0)), &hex, 0.65, 0.0, f1)
                .map_err(|e| format!("{e:?}"))?;
            let shank: Vec<DVec2> = (0..16)
                .map(|k| {
                    let a = TAU * (k as f64) / 16.0;
                    DVec2::new(0.45 * a.cos(), 0.45 * a.sin())
                })
                .collect();
            let shaft = extrude_profile_brep(&mut brep, Axis3::world(DVec3::ZERO), &shank, 2.05, 0.0, f2)
                .map_err(|e| format!("{e:?}"))?;
            let solid = boolean_op(&mut brep, head.solid, shaft.solid, BooleanOp::Union, f2)
                .unwrap_or(head.solid);
            Ok(("M8 Hex Bolt".into(), BodyKind::SolidBRep { brep, solid }))
        }
        "flange" => {
            let mut brep = BRep::new();
            let outer: Vec<DVec2> = (0..20)
                .map(|k| {
                    let a = TAU * (k as f64) / 20.0;
                    DVec2::new(2.0 * a.cos(), 2.0 * a.sin())
                })
                .collect();
            let disk = extrude_profile_brep(&mut brep, Axis3::world(DVec3::ZERO), &outer, 0.45, 0.0, f1)
                .map_err(|e| format!("{e:?}"))?;
            let inner: Vec<DVec2> = (0..16)
                .map(|k| {
                    let a = TAU * (k as f64) / 16.0;
                    DVec2::new(0.85 * a.cos(), 0.85 * a.sin())
                })
                .collect();
            let bore = extrude_profile_brep(&mut brep, Axis3::world(DVec3::new(0.0, 0.0, -0.1)), &inner, 0.7, 0.0, f2)
                .map_err(|e| format!("{e:?}"))?;
            let solid = boolean_op(&mut brep, disk.solid, bore.solid, BooleanOp::Difference, f2)
                .unwrap_or(disk.solid);
            Ok(("4-Hole Mounting Flange".into(), BodyKind::SolidBRep { brep, solid }))
        }
        "gusset" => {
            let mut brep = BRep::new();
            let tri = vec![
                DVec2::new(-1.5, -1.0),
                DVec2::new(1.5, -1.0),
                DVec2::new(1.5, -0.45),
                DVec2::new(-0.95, 1.4),
                DVec2::new(-1.5, 1.4),
            ];
            let ext = extrude_profile_brep(&mut brep, Axis3::world(DVec3::ZERO), &tri, 0.42, 0.0, f1)
                .map_err(|e| format!("{e:?}"))?;
            Ok(("Structural Rib Gusset".into(), BodyKind::SolidBRep { brep, solid: ext.solid }))
        }
        "bearing_ring" => {
            let prof = vec![
                DVec2::new(1.1, 0.0),
                DVec2::new(1.85, 0.0),
                DVec2::new(1.85, 0.85),
                DVec2::new(1.1, 0.85),
                DVec2::new(1.1, 0.62),
                DVec2::new(1.32, 0.42),
                DVec2::new(1.1, 0.22),
                DVec2::new(1.1, 0.0),
            ];
            let surf = revolve_profile_nurbs(Axis3::world(DVec3::ZERO), &prof, TAU)
                .map_err(|e| format!("{e:?}"))?;
            Ok((
                "Bearing Race Ring".into(),
                BodyKind::NurbsGroup {
                    surfaces: vec![surf],
                    extra_mesh: None,
                },
            ))
        }
        "slot_plate" => {
            let mut brep = BRep::new();
            let plate = brep.create_box(DVec3::new(-2.4, -1.3, 0.0), DVec3::new(2.4, 1.3, 0.45), f1);
            let slot_c = make_slot_curve(Axis3::world(DVec3::new(0.0, 0.0, -0.1)), 2.8, 0.75);
            let (frame, poly2) = extract_planar_curve_profile(&slot_c)?;
            let cut = extrude_profile_brep(&mut brep, frame, &poly2, 0.75, 0.0, f2)
                .map_err(|e| format!("{e:?}"))?;
            let solid = boolean_op(&mut brep, plate, cut.solid, BooleanOp::Difference, f2)
                .unwrap_or(plate);
            Ok(("Slotted Mounting Plate".into(), BodyKind::SolidBRep { brep, solid }))
        }
        _ => Err(format!("Unknown asset key '{key}'")),
    }
}

/// Möller–Trumbore ray-triangle intersection returning positive ray distance `t` if hit.
fn ray_tri_intersect(orig: DVec3, dir: DVec3, v0: DVec3, v1: DVec3, v2: DVec3) -> Option<f64> {
    let e1 = v1 - v0;
    let e2 = v2 - v0;
    let p = dir.cross(e2);
    let det = e1.dot(p);
    if det.abs() < 1e-11 {
        return None;
    }
    let inv = 1.0 / det;
    let tv = orig - v0;
    let u = tv.dot(p) * inv;
    if !(0.0..=1.0).contains(&u) {
        return None;
    }
    let q = tv.cross(e1);
    let v = dir.dot(q) * inv;
    if v < 0.0 || u + v > 1.0 {
        return None;
    }
    let t = e2.dot(q) * inv;
    if t > 0.0 { Some(t) } else { None }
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

#[cfg(test)]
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

#[cfg(test)]
fn pack_i32_slice(vals: &[i32]) -> String {
    let mut bytes = Vec::with_capacity(vals.len() * 4);
    for &v in vals {
        bytes.extend_from_slice(&v.to_le_bytes());
    }
    base64_encode(&bytes)
}

// ============================= Lightweight Zero-Dep JSON Parsers =============================

pub(crate) fn json_find_val<'a>(json: &'a str, key: &str) -> Option<&'a str> {
    let needle = format!("\"{key}\"");
    let pos = json.find(&needle)?;
    let rest = &json[pos + needle.len()..];
    let colon = rest.find(':')?;
    Some(rest[colon + 1..].trim_start())
}

pub(crate) fn json_str(json: &str, key: &str, default: &str) -> String {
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

pub(crate) fn json_f64(json: &str, key: &str, default: f64) -> f64 {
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

pub(crate) fn json_u64(json: &str, key: &str, default: u64) -> u64 {
    json_f64(json, key, default as f64).round().max(0.0) as u64
}

pub(crate) fn json_usize(json: &str, key: &str, default: usize) -> usize {
    json_f64(json, key, default as f64).round().max(0.0) as usize
}

pub(crate) fn json_bool(json: &str, key: &str, default: bool) -> bool {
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

/// The points of a list of coordinates, `"points3":[x,y,z,x,y,z]`.
fn json_points(json: &str, key: &str) -> Vec<DVec3> {
    let list = json_find_val(json, key).and_then(|v| v.strip_prefix('[')?.split(']').next());
    let numbers: Vec<f64> = list.into_iter().flat_map(|l| l.split(',')).filter_map(|v| v.trim().parse().ok()).collect();
    numbers.as_chunks::<3>().0.iter().map(|c| DVec3::new(c[0], c[1], c[2])).collect()
}

/// Parses `"edges":[0,1,2]` numeric array into `Vec<usize>`.
pub(crate) fn json_usize_array(json: &str, key: &str) -> Vec<usize> {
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
pub(crate) fn json_u64_array(json: &str, key: &str) -> Vec<u64> {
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
pub(crate) fn target_ids_from_json(json: &str) -> Vec<u64> {
    let ids = json_u64_array(json, "ids");
    if !ids.is_empty() {
        return ids;
    }
    let single = json_u64(json, "id", 0);
    if single > 0 { vec![single] } else { Vec::new() }
}

/// Extracts optional visual failure-highlight JSON fields (`failed_body`, `failed_edges`, `failed_face`)
/// from a failed command payload so the viewport can flash offending geometry in red.
#[cfg(test)]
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
    fn step_import_keeps_each_curved_solid_as_its_own_exact_body() {
        let mut step = String::from("ISO-10303-21;\nHEADER;\nENDSEC;\nDATA;\n");
        for (i, x) in [0.0, 10.0].into_iter().enumerate() {
            let b = i * 20;
            let id = |k: usize| b + k;
            step.push_str(&format!(
                "#{}=CARTESIAN_POINT('',({x:?},0.,0.));\n\
                 #{}=DIRECTION('',(0.,0.,1.));\n\
                 #{}=DIRECTION('',(1.,0.,0.));\n\
                 #{}=AXIS2_PLACEMENT_3D('',#{},#{},#{});\n\
                 #{}=SPHERICAL_SURFACE('',#{},2.);\n\
                 #{}=CARTESIAN_POINT('',({x:?},0.,2.));\n\
                 #{}=VERTEX_POINT('',#{});\n\
                 #{}=VERTEX_LOOP('',#{});\n\
                 #{}=FACE_BOUND('',#{},.T.);\n\
                 #{}=ADVANCED_FACE('',(#{}),#{},.T.);\n\
                 #{}=CLOSED_SHELL('',(#{}));\n\
                 #{}=MANIFOLD_SOLID_BREP('',#{});\n",
                id(1), id(2), id(3), id(4), id(1), id(2), id(3), id(5), id(4), id(6), id(7), id(6),
                id(8), id(7), id(9), id(8), id(10), id(9), id(5), id(11), id(10), id(12), id(11)
            ));
        }
        step.push_str("ENDSEC;\nEND-ISO-10303-21;\n");

        let mut doc = StudioDoc::new();
        let before = doc.bodies.len();
        doc.import_step("two_balls.step", &step).expect("import succeeds");
        let added = &doc.bodies[before..];
        assert_eq!(added.len(), 2);
        for (body, x) in added.iter().zip([0.0, 10.0]) {
            let BodyKind::CurvedTrimmed { tbrep, solid } = &body.kind else {
                panic!("curved solid must stay exact");
            };
            let mesh = tessellate_trimmed_solid(tbrep, solid, 32, 32);
            let want = 4.0 / 3.0 * std::f64::consts::PI * 8.0;
            let got = mesh_signed_volume(&mesh);
            assert!((got - want).abs() < 0.02 * want, "got {got}, expected {want}");
            let (lo, hi) = compute_aabb(&mesh.positions);
            assert!((lo.x - (x - 2.0)).abs() < 0.05 && (hi.x - (x + 2.0)).abs() < 0.05);
        }
    }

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
            let b_after = trial.bodies.iter().find(|b| b.id == 1).unwrap();
            let max_z = b_after
                .cache
                .positions
                .iter()
                .map(|p| p.z)
                .fold(f64::NEG_INFINITY, f64::max);
            assert!(
                max_z <= 2.2002,
                "side={side_sign} chain fillet must stay flush with top rim z=2.20 (max_z={max_z:.5})"
            );
            let old_corner = DVec3::new(-4.295, 1.395 * side_sign, 2.200);
            let leftover = b_after
                .cache
                .edges_meta
                .iter()
                .filter(|e| (e.start - old_corner).length() < 0.015 || (e.end - old_corner).length() < 0.015)
                .count();
            assert_eq!(
                leftover, 0,
                "side={side_sign} chain fillet left old sharp 90° corner edges on top rim"
            );
            assert!(
                b_after.cache.tangent_edge_lines.len() >= 10,
                "side={side_sign} must emit CAD tangent edges along fillets & corner blend"
            );
        }
    }

    #[test]
    fn concave_fillet_on_drafted_top_rim_has_no_leftover_straight_corner_and_emits_tangent_edges() {
        let mut doc = StudioDoc::new();
        let bracket = doc.bodies.iter().find(|b| b.id == 1).expect("Starter Body #1");

        // Locate the front-left vertical concave inner corner edge (running from floor z=0.35 to top rim z=2.20)
        let vert_edge = bracket
            .cache
            .edges_meta
            .iter()
            .find(|e| {
                !e.is_convex
                    && (e.start.z - e.end.z).abs() > 1.5
                    && e.start.x < -4.0
                    && e.start.y < -1.0
            })
            .expect("Shelled GCS Bracket has front-left vertical inner corner edge");
        let old_top_corner = if vert_edge.end.z > vert_edge.start.z {
            vert_edge.end
        } else {
            vert_edge.start
        };
        let vert_idx = vert_edge.edge_index;

        // 1) Fillet the vertical concave inner corner (R = 0.25, 10 segments)
        let msg1 = doc
            .execute_command(&format!(
                r#"{{"op":"fillet_edges","id":1,"edges":[{vert_idx}],"radius":0.25,"segments":10}}"#
            ))
            .expect("vertical concave fillet succeeds");
        assert!(msg1.contains("closed=true"), "msg1 = {msg1}");
        assert!(msg1.contains("χ=2"), "msg1 = {msg1}");

        let b1 = doc.bodies.iter().find(|b| b.id == 1).unwrap();
        // Verify ZERO geometry pokes above the horizontal top rim plane z = 2.20
        let max_z = b1
            .cache
            .positions
            .iter()
            .map(|p| p.z)
            .fold(f64::NEG_INFINITY, f64::max);
        assert!(
            max_z <= 2.2002,
            "fillet must stay strictly flush with top rim z=2.20 (found max_z={max_z:.5})"
        );
        // Verify the old sharp 90° corner vertex on the top rim is COMPLETELY replaced by the fillet arc
        let leftover_corner_edges = b1
            .cache
            .edges_meta
            .iter()
            .filter(|e| {
                (e.start - old_top_corner).length() < 0.02
                    || (e.end - old_top_corner).length() < 0.02
            })
            .count();
        assert_eq!(
            leftover_corner_edges, 0,
            "old sharp 90° corner straight lines must NOT remain on top rim alongside the fillet radius"
        );
        // Verify the curved fillet top arc lies flush on z = 2.20 (all 10 arc segments at z ≈ 2.20)
        let top_arc_segs = b1
            .cache
            .edges_meta
            .iter()
            .filter(|e| {
                (e.start.z - 2.2).abs() < 1e-3
                    && (e.end.z - 2.2).abs() < 1e-3
                    && e.start.x < -3.9
                    && e.start.y < -1.0
                    && e.length < 0.12
            })
            .count();
        assert!(
            top_arc_segs >= 8,
            "top rim must contain the flush curved fillet arc (found {top_arc_segs} arc segments)"
        );

        // Verify crisp CAD tangent edges exist ONLY on the 2 vertical wall <-> fillet seams
        // (and NOT on the 9 internal tessellation facet lines inside the fillet!)
        let vert_tan_edges: Vec<_> = b1
            .cache
            .tangent_edge_lines
            .iter()
            .filter(|[a, b]| (a.z - b.z).abs() > 0.5 && a.x < -3.8 && a.y < -0.9)
            .collect();
        assert_eq!(
            vert_tan_edges.len(),
            2,
            "expected exactly 2 vertical tangent seam edges (wall <-> fillet), got {}",
            vert_tan_edges.len()
        );

        // 2) Now fillet the bottom floor concave chain wrapping across that premade vertical fillet!
        let bot_chain = b1
            .cache
            .edges_meta
            .iter()
            .find(|e| {
                !e.is_convex
                    && (e.start.z - 0.35).abs() < 0.02
                    && (e.end.z - 0.35).abs() < 0.02
                    && e.tangent_chain.len() >= 12
            })
            .expect("bottom floor tangent chain across premade vertical fillet")
            .tangent_chain
            .clone();
        let bot_csv = bot_chain
            .iter()
            .map(usize::to_string)
            .collect::<Vec<_>>()
            .join(",");
        let msg2 = doc
            .execute_command(&format!(
                r#"{{"op":"fillet_edges","id":1,"edges":[{bot_csv}],"radius":0.14,"segments":8}}"#
            ))
            .expect("bottom floor chain fillet across vertical fillet succeeds");
        assert!(msg2.contains("closed=true"), "msg2 = {msg2}");
        assert!(msg2.contains("χ=2"), "msg2 = {msg2}");

        let b2 = doc.bodies.iter().find(|b| b.id == 1).unwrap();
        // Verify tangent seams exist for vertical fillet, horizontal fillets, AND spherical corner blend
        assert!(
            b2.cache.tangent_edge_lines.len() >= 10,
            "3-way filleted corner must expose wall/floor/corner-blend tangent seam edges (got {})",
            b2.cache.tangent_edge_lines.len()
        );
        // Verify internal tessellation creases inside every fillet/corner surface group stay strictly hidden:
        // total tangent segment length equals only the true topological boundary seams (~16 units total,
        // NOT ~120 units if all 8-10 internal fillet strips were drawn!)
        let tan_total_len: f64 = b2
            .cache
            .tangent_edge_lines
            .iter()
            .map(|[a, b]| (*b - *a).length())
            .sum();
        assert!(
            (12.0..=28.0).contains(&tan_total_len),
            "expected only true boundary tangent seams (~15–22u total length), got {tan_total_len:.2}u across {} segments",
            b2.cache.tangent_edge_lines.len()
        );

        // 3) Modeled tangent surface: extrude a Rounded Slot curve -> B-Rep solid and verify 4 vertical tangent seams!
        doc.execute_command(r#"{"op":"create_curve","kind":"slot","z":0.0}"#)
            .expect("create slot curve");
        let slot_cid = doc.bodies.last().unwrap().id;
        doc.execute_command(&format!(
            r#"{{"op":"extrude_curve","id":{slot_cid},"depth":2.0,"draft_deg":0.0}}"#
        ))
        .expect("extrude slot into B-Rep solid");
        let slot_solid = doc.bodies.last().unwrap();
        let slot_vert_tan = slot_solid
            .cache
            .tangent_edge_lines
            .iter()
            .filter(|[a, b]| (a.z - b.z).abs() > 1.5)
            .count();
        assert_eq!(
            slot_vert_tan, 4,
            "extruded rounded slot must expose exactly 4 vertical planar <-> arc tangent seam edges (got {slot_vert_tan})"
        );
    }

    #[test]
    fn screenshot_fillet_artifacts_45deg_blind_seam_and_g1_normals_regression() {
        let mut doc = StudioDoc::new();
        let bracket = doc.bodies.iter().find(|b| b.id == 1).expect("Starter Body #1");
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
            .expect("left floor concave edge")
            .edge_index;

        // 1) Wide premade concave fillet (R = 0.35, 12 segs) along left inner floor
        let msg1 = doc
            .execute_command(&format!(
                r#"{{"op":"fillet_edges","id":1,"edges":[{left_floor_edge}],"radius":0.35,"segments":12}}"#
            ))
            .expect("wide fillet R=0.35 succeeds");
        assert!(msg1.contains("closed=true") && msg1.contains("χ=2"), "msg1 = {msg1}");

        // 2) Perpendicular back-wall chain (45° chamfered blind wall -> wide fillet -> vertical top rim)
        let b1 = doc.bodies.iter().find(|b| b.id == 1).unwrap();
        let chain = b1
            .cache
            .edges_meta
            .iter()
            .find(|e| !e.is_convex && e.tangent_chain.len() >= 14 && e.start.y > 1.0)
            .expect("back wall tangent chain across 12-seg premade fillet")
            .tangent_chain
            .clone();
        let csv = chain.iter().map(usize::to_string).collect::<Vec<_>>().join(",");
        let msg2 = doc
            .execute_command(&format!(
                r#"{{"op":"fillet_edges","id":1,"edges":[{csv}],"radius":0.14,"segments":12}}"#
            ))
            .expect("perpendicular chain R=0.14 succeeds");
        assert!(msg2.contains("closed=true") && msg2.contains("χ=2"), "msg2 = {msg2}");

        let b2 = doc.bodies.iter().find(|b| b.id == 1).unwrap();

        // Artifact A: 45°-chamfered blind end must terminate flush on the oblique chamfer wall
        // all the way down to the floor (z = 0.35) with ZERO vertical end-cap step/notch!
        let chamfer_arc_edges: Vec<_> = b2
            .cache
            .edges_meta
            .iter()
            .filter(|e| {
                e.start.x > -0.90
                    && e.start.x < -0.68
                    && e.start.y > 1.35
                    && e.start.y < 1.55
                    && e.start.z >= 0.349
                    && e.start.z <= 0.50
                    && e.end.z >= 0.349
                    && e.end.z <= 0.50
            })
            .collect();
        assert!(
            chamfer_arc_edges.len() >= 10,
            "expected smooth elliptical intersection curve along 45° chamfer wall, got {} edges",
            chamfer_arc_edges.len()
        );
        // Every vertex of that intersection curve must advance along the 45° plane down to z=0.35 (x≈-0.717, y≈1.386)
        let reached_floor_flush = chamfer_arc_edges.iter().any(|e| {
            (e.start.z - 0.35).abs() < 1e-3 && e.start.x > -0.73
                || (e.end.z - 0.35).abs() < 1e-3 && e.end.x > -0.73
        });
        assert!(
            reached_floor_flush,
            "concave fillet stopped short of the 45° chamfered floor corner (step/notch gap)"
        );
        // Must have NO flat vertical end-cap edges (`|dx| < 1e-3 && |dy| < 1e-3 && |dz| > 0.02`) at x ≈ -0.85
        let vertical_step_edges = chamfer_arc_edges
            .iter()
            .filter(|e| {
                (e.start.x - e.end.x).abs() < 1e-3
                    && (e.start.y - e.end.y).abs() < 1e-3
                    && (e.start.z - e.end.z).abs() > 0.01
            })
            .count();
        assert_eq!(
            vertical_step_edges, 0,
            "found {vertical_step_edges} leftover vertical end-cap step edges at 45° blind wall"
        );

        // Artifact B: Corner-blend tangent seam across the wide premade fillet (`y ∈ [1.36, 1.39]`, `x < -4.04`)
        // must be strictly monotonic in `y` when oriented in `+z` — ZERO sawtooth reversals!
        let mut seam_segs: Vec<(DVec3, DVec3)> = b2
            .cache
            .tangent_edge_lines
            .iter()
            .filter_map(|&[a, b]| {
                if a.x < -4.045
                    && b.x < -4.045
                    && a.y > 1.365
                    && a.y < 1.390
                    && b.y > 1.365
                    && b.y < 1.390
                    && a.z < 0.725
                    && b.z < 0.725
                    && (b.z - a.z).abs() > 5e-4
                {
                    if b.z >= a.z { Some((a, b)) } else { Some((b, a)) }
                } else {
                    None
                }
            })
            .collect();
        seam_segs.sort_by(|p, q| p.0.z.total_cmp(&q.0.z));
        assert!(
            seam_segs.len() >= 18,
            "expected smooth multi-segment corner-blend tangent seam, got {}",
            seam_segs.len()
        );
        let sawtooth_reversals = seam_segs
            .iter()
            .filter(|(a, b)| (b.y - a.y) > 2e-4)
            .count();
        assert_eq!(
            sawtooth_reversals, 0,
            "corner-blend tangent seam has {sawtooth_reversals} sawtooth reversals along Y"
        );

        // Stray planar tick check: zero isolated tiny vertical tangent ticks on the flat back wall
        let stray_wall_ticks = b2
            .cache
            .tangent_edge_lines
            .iter()
            .filter(|[a, b]| {
                a.x > -3.9
                    && a.x < -1.0
                    && b.x > -3.9
                    && b.x < -1.0
                    && a.y > 1.45
                    && (b.z - a.z).abs() > 0.01
                    && (*b - *a).length() < 0.15
            })
            .count();
        assert_eq!(
            stray_wall_ticks, 0,
            "found {stray_wall_ticks} stray vertical planar tangent ticks on flat back wall"
        );

        // Artifact C: Smooth G1 shading normals — verify flat floor vertices keep exact +Z normal (0.9999+)
        // and curved fillet seam vertices touching the floor (z ≈ 0.35, y ≈ 1.3858) snap to exact +Z (G1!)
        let mut floor_verts = 0usize;
        let mut g1_seam_verts = 0usize;
        for (&p, &n) in b2.cache.positions.iter().zip(b2.cache.normals.iter()) {
            if (p.z - 0.35).abs() < 1e-4 && p.x > -4.08 && p.x < 0.05 && p.y < 1.35 && n.z > 0.9 {
                floor_verts += 1;
                assert!(
                    n.dot(DVec3::Z) > 0.9999,
                    "flat floor vertex at {p:?} must keep exact +Z normal, got {n:?}"
                );
            }
            if (p.z - 0.35).abs() < 1e-4
                && p.x > -4.06
                && p.x < -0.70
                && (p.y - 1.3858).abs() < 0.015
                && n.z > 0.9
            {
                g1_seam_verts += 1;
                assert!(
                    n.dot(DVec3::Z) > 0.9999,
                    "fillet-to-floor G1 seam vertex at {p:?} must snap to exact +Z normal, got {n:?}"
                );
            }
        }
        assert!(floor_verts > 0 && g1_seam_verts > 0, "must sample floor ({floor_verts}) & seam ({g1_seam_verts}) vertices");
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

    #[test]
    fn phase2_curves_cv_drag_mirror_arrays_pipe_plane_cut_assets_and_svg() {
        let mut doc = StudioDoc::new();
        doc.execute_command(r#"{"op":"preset","preset":"empty"}"#)
            .expect("clear scene");

        // 1. First-class 3D Curves (Slot, Circle, Spline, Helix) + Curvature Combs
        doc.execute_command(r#"{"op":"create_curve","kind":"slot","len":4.4,"w":1.4}"#)
            .expect("create slot curve");
        let slot_id = doc.bodies.last().unwrap().id;
        assert!(!doc.bodies.last().unwrap().cache.triangles.is_empty(), "closed slot emits clickable region mesh");
        assert!(!doc.bodies.last().unwrap().cache.comb_lines.is_empty(), "curved slot emits curvature comb lines");

        // Extrude closed Slot directly into watertight B-Rep solid (χ=2)!
        let ext_msg = doc
            .execute_command(&format!(r#"{{"op":"extrude_curve","id":{slot_id},"depth":1.5,"draft_deg":2.0}}"#))
            .expect("extrude closed slot curve");
        assert!(ext_msg.contains("χ=2"), "ext_msg = {ext_msg}");
        let slot_solid_id = doc.bodies.last().unwrap().id;

        // Offset Curve + Rebuild Curve + Bridge 2 Splines
        doc.execute_command(&format!(r#"{{"op":"offset_curve","id":{slot_id},"distance":0.35}}"#))
            .expect("offset_curve succeeds");
        doc.execute_command(r#"{"op":"create_curve","kind":"spline","len":4.0,"amp":0.8,"oz":0.5}"#)
            .expect("create spline A");
        let sp_a = doc.bodies.last().unwrap().id;
        doc.execute_command(r#"{"op":"create_curve","kind":"spline","len":4.0,"amp":0.6,"ox":5.5,"oz":1.0}"#)
            .expect("create spline B");
        let sp_b = doc.bodies.last().unwrap().id;
        doc.execute_command(&format!(r#"{{"op":"bridge_curves","ids":[{sp_a},{sp_b}],"tension":0.45}}"#))
            .expect("bridge_curves succeeds");
        doc.execute_command(&format!(r#"{{"op":"rebuild_curve","id":{sp_a},"degree":3,"spans":5}}"#))
            .expect("rebuild_curve succeeds");

        // Live 3D CV Drag Editing (`move_cv`) on Curve3D!
        let before_cv = doc.bodies.iter().find(|b| b.id == sp_a).unwrap().cache.cv_points[2];
        doc.execute_command(&format!(
            r#"{{"op":"move_cv","id":{sp_a},"cv_index":2,"dx":0.0,"dy":0.25,"dz":0.75}}"#
        ))
        .expect("move_cv on Curve3D succeeds");
        let after_cv = doc.bodies.iter().find(|b| b.id == sp_a).unwrap().cache.cv_points[2];
        assert!((after_cv.z - (before_cv.z + 0.75)).abs() < 1e-6);

        // Pipe (`P`) along 3D Spline -> exact Bishop-RMF NURBS Tube!
        let pipe_msg = doc
            .execute_command(&format!(r#"{{"op":"pipe","id":{sp_a},"radius":0.32}}"#))
            .expect("pipe along 3D curve succeeds");
        assert!(pipe_msg.contains("Bishop-RMF"), "pipe_msg = {pipe_msg}");

        // Exact Mirror (`Alt+X`) preserving closed manifold orientation (χ = 2)
        doc.execute_command(r#"{"op":"create_box","w":2.0,"d":2.0,"h":2.0,"x":3.0,"y":0.0,"z":0.0}"#)
            .expect("create box for mirror");
        let mbox_id = doc.bodies.last().unwrap().id;
        doc.execute_command(&format!(
            r#"{{"op":"mirror","ids":[{mbox_id}],"plane":"yz","keep_original":true,"union":false}}"#
        ))
        .expect("mirror across YZ succeeds");
        let mirrored = doc.bodies.last().unwrap();
        if let BodyKind::SolidBRep { brep, solid } = &mirrored.kind {
            let rep = brep.validate_solid(*solid);
            assert!(rep.is_closed_manifold && rep.euler_characteristic == 2, "mirrored solid must keep exact χ=2 manifold!");
        } else {
            panic!("mirrored box must remain SolidBRep");
        }

        // Plane Cut (`C`) splits solid cleanly into 2 watertight halves!
        let pre_cut = doc.bodies.len();
        let cut_msg = doc
            .execute_command(&format!(r#"{{"op":"plane_cut","id":{slot_solid_id},"axis":"x","keep":"both"}}"#))
            .expect("plane_cut succeeds");
        assert!(cut_msg.contains("two watertight solids"), "cut_msg = {cut_msg}");
        assert_eq!(doc.bodies.len(), pre_cut + 1);

        // Rectangular, Radial & Curve Arrays!
        let pre_arr = doc.bodies.len();
        doc.execute_command(&format!(r#"{{"op":"array_linear","ids":[{mbox_id}],"count":3,"dx":2.5,"dy":0,"dz":0}}"#))
            .expect("array_linear succeeds");
        assert_eq!(doc.bodies.len(), pre_arr + 2);
        doc.execute_command(&format!(r#"{{"op":"array_radial","ids":[{mbox_id}],"count":4,"axis":"z","total_deg":360}}"#))
            .expect("array_radial succeeds");
        assert_eq!(doc.bodies.len(), pre_arr + 5);
        doc.execute_command(&format!(r#"{{"op":"array_curve","ids":[{mbox_id},{sp_b}],"count":4}}"#))
            .expect("array_curve succeeds");
        assert_eq!(doc.bodies.len(), pre_arr + 9);

        // Assets Library: Builtin spawn + Save custom asset + Re-spawn + Delete custom
        doc.execute_command(r#"{"op":"spawn_asset","key":"hex_bolt","x":0,"y":5,"z":0}"#)
            .expect("spawn builtin hex_bolt");
        doc.execute_command(r#"{"op":"spawn_asset","key":"bearing_ring","x":4,"y":5,"z":0}"#)
            .expect("spawn builtin bearing_ring");
        doc.execute_command(&format!(r#"{{"op":"save_asset","id":{mbox_id},"name":"Custom Block","category":"User"}}"#))
            .expect("save custom asset");
        let saved_key = doc.custom_assets[0].key.clone();
        doc.execute_command(&format!(r#"{{"op":"spawn_asset","key":"{saved_key}","x":-4,"y":5,"z":0}}"#))
            .expect("spawn saved user asset");
        doc.execute_command(&format!(r#"{{"op":"delete_asset","key":"{saved_key}"}}"#))
            .expect("delete custom asset");

        // Hidden-Line 2D Technical Vector Drawing (.SVG) Export!
        let (_, svg) = doc.export_svg(None, 0.72, 0.48, true).expect("export_svg succeeds");
        assert!(svg.contains("<svg "), "missing svg root");
        assert!(svg.contains(r#"id="visible-lines""#), "missing visible-lines layer");
        assert!(svg.contains(r#"id="hidden-lines""#), "missing occluded dashed hidden-lines layer");
    }

    #[test]
    fn phase3_loft_sweep_square_xnurbs_g2_fillet_setback_thicken_and_combs() {
        let mut doc = StudioDoc::new();
        doc.execute_command(r#"{"op":"preset","preset":"surfacing"}"#)
            .expect("load surfacing showcase preset");
        assert!(doc.bodies.len() >= 5, "surfacing preset loads 3 curves + setback blend + adaptive xNURBS");

        // 1. Loft the 3 selected curves -> Exact NURBS Surface with analytical curvature combs!
        let loft_msg = doc
            .execute_command(r#"{"op":"loft","ids":[1,2,3]}"#)
            .expect("loft 3 curves succeeds");
        assert!(loft_msg.contains("Lofted 3 section curves"), "loft_msg = {loft_msg}");
        let loft_id = doc.bodies.last().unwrap().id;
        assert!(
            !doc.bodies.last().unwrap().cache.comb_lines.is_empty(),
            "Loft NURBS surface must generate auto-scale analytical curvature combs"
        );

        // 2. Live 3D CV editing on a NURBS surface (`move_cv`) + Thicken into 6-patch closed NURBS shell + Unjoin + Re-Join!
        doc.execute_command(&format!(r#"{{"op":"move_cv","id":{loft_id},"cv_index":4,"dx":0,"dy":0,"dz":0.6}}"#))
            .expect("move_cv on NURBS surface succeeds");
        let th_msg = doc
            .execute_command(&format!(r#"{{"op":"thicken","id":{loft_id},"thickness":0.25}}"#))
            .expect("thicken NURBS sheet succeeds");
        assert!(th_msg.contains("Closed 6-Patch NURBS Shell"), "th_msg = {th_msg}");
        let thick_id = doc.bodies.last().unwrap().id;
        let (_, step_thick) = doc.export_step(Some(thick_id)).expect("thickened NURBS exports to STEP AP242");
        assert!(step_thick.contains("B_SPLINE_SURFACE"));
        let pre_unjoin = doc.bodies.len();
        doc.execute_command(&format!(r#"{{"op":"unjoin_body","id":{thick_id}}}"#))
            .expect("unjoin 6-patch NURBS succeeds");
        assert_eq!(doc.bodies.len(), pre_unjoin + 5);
        let last_two: Vec<u64> = doc.bodies[doc.bodies.len() - 2..].iter().map(|b| b.id).collect();
        doc.execute_command(&format!(r#"{{"op":"join_bodies","ids":[{},{}]}}"#, last_two[0], last_two[1]))
            .expect("join 2 NURBS sheets succeeds");

        // 3. 1-Rail & 2-Rail Sweep + Square Coons Patch
        doc.execute_command(r#"{"op":"sweep","ids":[]}"#).expect("2-rail showcase sweep succeeds");
        doc.execute_command(r#"{"op":"square_patch","ids":[]}"#).expect("square coons patch succeeds");

        // 4. Adaptive 4-sided xNURBS + Genuine 5-sided Ribbon xNURBS + Live Bubble Sculpt
        let xn4 = doc
            .execute_command(r#"{"op":"xnurbs_patch","sides":4,"continuity":"G2","bubble":0.5,"tension":0.55}"#)
            .expect("4-sided adaptive xNURBS succeeds");
        assert!(xn4.contains("Adaptive xNURBS G2"), "xn4 = {xn4}");
        let xn5 = doc
            .execute_command(r#"{"op":"xnurbs_patch","sides":5,"continuity":"G2","bubble":0.65,"tension":0.50}"#)
            .expect("5-sided Várady-Salvi-Vaitkus xNURBS succeeds");
        assert!(xn5.contains("5-Sided"), "xn5 = {xn5}");
        let xn5_id = doc.bodies.last().unwrap().id;
        doc.execute_command(&format!(r#"{{"op":"update_multisided","id":{xn5_id},"bubble":0.95,"fullness":0.62}}"#))
            .expect("live update_multisided sculpt succeeds");
        doc.execute_command(&format!(r#"{{"op":"move_cv","id":{xn5_id},"cv_index":0,"dx":0,"dy":0,"dz":0.2}}"#))
            .expect("live CV drag on MultiSided bubble center succeeds");

        // 5. Class-A Single-Span Deg-5 G2 Variable Fillet + Várady-Rockwood 6-Sided Setback Corner Blend
        doc.execute_command(r#"{"op":"create_g2_fillet","r_start":0.45,"r_end":0.90,"fullness":0.85}"#)
            .expect("create_g2_fillet variable radius succeeds");
        doc.execute_command(r#"{"op":"create_setback_blend","radius":0.55,"setback":1.05}"#)
            .expect("create_setback_blend 6-sided succeeds");

        // 6. Symmetric & Collinear Class-A Edge Align modes
        doc.execute_command(r#"{"op":"create_class_a","crown_a":0.4,"crown_b":-0.7,"continuity":"G2","fair":true}"#)
            .expect("create_class_a succeeds");
        let ca_id = doc.bodies.last().unwrap().id;
        doc.execute_command(&format!(
            r#"{{"op":"align_class_a","id":{ca_id},"continuity":"G3","mode":"symmetric","fair":true}}"#
        ))
        .expect("symmetric Class-A edge align succeeds");
        doc.execute_command(&format!(
            r#"{{"op":"align_class_a","id":{ca_id},"continuity":"G2","mode":"collinear","fair":true}}"#
        ))
        .expect("collinear Class-A edge align succeeds");

        // Verify scene JSON serializes `combs`, `assets`, and `NURBS · N-SIDE` metadata cleanly
        let json = doc.to_scene_json();
        assert!(json.contains(r#""combs":""#), "missing combs buffer in JSON");
        assert!(json.contains(r#""assets":["#), "missing assets array in JSON");
        assert!(json.contains(r#""pill":"NURBS · N-SIDE""#), "missing N-sided rep pill");
        assert!(json.contains(r#""pill":"CURVE · 3D""#), "missing 3D curve rep pill");
    }

    #[test]
    fn trimmed_iges_opens_and_saves_with_its_trims() {
        let sheet = NurbsSurface::plane(DVec3::ZERO, DVec3::X, DVec3::Y, (0.0, 10.0), (0.0, 6.0));
        let hole = TrimLoop2D::rectangle((2.0, 4.0), (1.0, 5.0), false).unwrap();
        let mut t = TrimmedNurbsSurface::untrimmed(sheet.unwrap());
        t.add_hole_loop(hole).unwrap();
        let model = NurbsModelRef { trimmed: &[&t], ..NurbsModelRef::default() };
        let mut doc = StudioDoc::new();
        doc.bodies.clear();
        let text = export_nurbs_model_iges("plate", &model);
        doc.import_iges_text("plate", &text).expect("import");
        assert_eq!(doc.bodies.len(), 1);
        let (_, again) = doc.export_iges(Some(doc.bodies[0].id)).expect("export");
        let back = import_iges_file(&again).expect("read back");
        assert_eq!((back.trimmed.len(), back.surfaces.len()), (1, 0));
        assert_eq!(back.trimmed[0].inner_loops, t.inner_loops);
        // Converting it must not replace it by some other shape.
        if let Ok((brep, sid)) = promote_body_to_brep(&doc.bodies[0].kind, FeatureId(2)) {
            let (lo, hi) = compute_aabb(&build_brep_cache(&brep, sid).positions);
            assert!((lo - DVec3::ZERO).length() < 1e-9);
            assert!((hi - DVec3::new(10.0, 6.0, 0.0)).length() < 1e-9);
        }
    }

    #[test]
    fn imported_step_solid_keeps_its_shape_when_converted() {
        let mut tbrep = TrimmedBRep::new();
        let solid = create_trimmed_cylinder(&mut tbrep, DVec3::ZERO, 5.0, 20.0, FeatureId(1));
        let text = export_trimmed_brep_step("rod", &tbrep, &solid.faces);
        let mut doc = StudioDoc::new();
        doc.bodies.clear();
        doc.import_step("rod", &text).expect("import");
        let (brep, sid) = promote_body_to_brep(&doc.bodies[0].kind, FeatureId(2)).expect("convert");
        let cache = build_brep_cache(&brep, sid);
        let corner = |i: u32| cache.positions[i as usize];
        let cone = |t: &[u32; 3]| corner(t[0]).dot(corner(t[1]).cross(corner(t[2]))) / 6.0;
        let volume: f64 = cache.triangles.iter().map(cone).sum();
        // Conversion replaces the circle by a polygon of 16 sides.
        let exact = 8.0 * (PI / 8.0).sin() * 25.0 * 20.0;
        assert!((volume - exact).abs() < 0.01 * exact, "{volume}");
    }

    #[test]
    fn audit_fixes_universal_booleans_curved_ops_bishop_array_mirror_offset_and_new_procedures() {
        let mut doc = StudioDoc::new();
        doc.execute_command(r#"{"op":"preset","preset":"empty"}"#).unwrap();

        // 1. Universal Booleans: Custom non-box SolidBRep (Extruded Slot) \ Sphere AND Cylinder \ Rotated Box!
        doc.execute_command(r#"{"op":"create_curve","kind":"slot","len":4.0,"w":2.0}"#).unwrap();
        let slot_cid = doc.bodies.last().unwrap().id;
        doc.execute_command(&format!(r#"{{"op":"extrude_curve","id":{slot_cid},"depth":2.0}}"#)).unwrap();
        let slot_sid = doc.bodies.last().unwrap().id;
        doc.execute_command(r#"{"op":"create_sphere","r":1.2,"x":0.0,"y":0.0,"z":2.0}"#).unwrap();
        let sph_id = doc.bodies.last().unwrap().id;
        let msg_sb = doc
            .execute_command(&format!(
                r#"{{"op":"boolean","op_kind":"difference","target_id":{slot_sid},"tool_id":{sph_id},"keep_tool":false}}"#
            ))
            .expect("SolidBRep (non-box) \\ Sphere must succeed!");
        assert!(msg_sb.contains("closed=true"), "msg_sb={msg_sb}");

        // Cylinder \ Rotated Box (previously failed completely!)
        doc.execute_command(r#"{"op":"create_cylinder","r":1.8,"h":3.0,"x":0.0,"y":0.0,"z":0.0}"#).unwrap();
        let cyl_id = doc.bodies.last().unwrap().id;
        doc.execute_command(r#"{"op":"create_box","w":2.0,"d":2.0,"h":2.0,"x":1.0,"y":0.0,"z":0.5}"#).unwrap();
        let rbox_id = doc.bodies.last().unwrap().id;
        doc.execute_command(&format!(r#"{{"op":"rotate","ids":[{rbox_id}],"axis":"z","deg":25}}"#)).unwrap();
        let msg_cr = doc
            .execute_command(&format!(
                r#"{{"op":"boolean","op_kind":"difference","target_id":{cyl_id},"tool_id":{rbox_id},"keep_tool":false}}"#
            ))
            .expect("Cylinder \\ Rotated Box must succeed!");
        assert!(msg_cr.contains("closed=true"), "msg_cr={msg_cr}");

        // 2. Direct Modeling directly on CurvedTrimmed Solids (Plane Cut on Sphere, Shell + Fillet on Cylinder!)
        doc.execute_command(r#"{"op":"create_sphere","r":1.5,"x":6.0,"y":0.0,"z":1.5}"#).unwrap();
        let cut_sph = doc.bodies.last().unwrap().id;
        let cut_msg = doc
            .execute_command(&format!(r#"{{"op":"plane_cut","id":{cut_sph},"axis":"z","pos":1.5,"keep":"both"}}"#))
            .expect("Plane Cut directly on CurvedTrimmed Sphere must succeed!");
        assert!(cut_msg.contains("two watertight solids"), "cut_msg={cut_msg}");

        // Fillet a Cylinder with 24 segments (verifying segments clamp bug 4..=20 -> 6..=24 is fixed!)
        doc.execute_command(r#"{"op":"create_cylinder","r":1.6,"h":3.0,"x":-6.0,"y":0.0,"z":0.0}"#).unwrap();
        let fcyl_id = doc.bodies.last().unwrap().id;
        doc.execute_command(&format!(r#"{{"op":"convert_to_brep","ids":[{fcyl_id}]}}"#)).unwrap();
        let rim_edge = doc
            .bodies
            .iter()
            .find(|b| b.id == fcyl_id)
            .unwrap()
            .cache
            .edges_meta
            .iter()
            .find(|e| (e.start.z - 3.0).abs() < 1e-4 && (e.end.z - 3.0).abs() < 1e-4)
            .expect("cylinder top rim edge")
            .edge_index;
        let full_rim = doc
            .bodies
            .iter()
            .find(|b| b.id == fcyl_id)
            .unwrap()
            .cache
            .edges_meta[rim_edge]
            .tangent_chain
            .clone();
        let f_msg = doc
            .execute_command(&format!(
                r#"{{"op":"fillet_edges","id":{fcyl_id},"edges":{full_rim:?},"radius":0.25,"segments":24}}"#
            ))
            .expect("Fillet 360° cylinder rim with 24 segments succeeds");
        assert!(f_msg.contains("24 segs") && f_msg.contains("closed=true"), "f_msg={f_msg}");

        // 3. Draft Face + Extract Edge Curve
        doc.execute_command(r#"{"op":"create_box","w":3.0,"d":3.0,"h":2.5,"x":0.0,"y":8.0,"z":0.0}"#).unwrap();
        let dbox_id = doc.bodies.last().unwrap().id;
        let draft_msg = doc
            .execute_command(&format!(r#"{{"op":"draft_face","id":{dbox_id},"face_index":5,"angle_deg":7.0,"axis":"z"}}"#))
            .expect("draft_face succeeds");
        assert!(draft_msg.contains("closed=true"), "draft_msg={draft_msg}");
        let ext_c_msg = doc
            .execute_command(&format!(r#"{{"op":"extract_edge_curve","id":{dbox_id},"edges":[0,1]}}"#))
            .expect("extract_edge_curve succeeds");
        assert!(ext_c_msg.contains("3D Curve"), "ext_c_msg={ext_c_msg}");

        // 4. Open Curve Extrude -> Ruled NURBS Sheet + Split Curve -> Join Curves + Flip Curve
        doc.execute_command(r#"{"op":"create_curve","kind":"arc","r":2.0,"sweep_deg":120}"#).unwrap();
        let arc_id = doc.bodies.last().unwrap().id;
        let open_ext_msg = doc
            .execute_command(&format!(r#"{{"op":"extrude_curve","id":{arc_id},"depth":2.0}}"#))
            .expect("open curve extrude into ruled NURBS sheet must succeed!");
        assert!(open_ext_msg.contains("Ruled NURBS Sheet"), "open_ext_msg={open_ext_msg}");

        // Offset open curve on VERTICAL XZ plane (previously hardcoded DVec3::Z!)
        doc.execute_command(r#"{"op":"create_curve","kind":"arc","r":2.0,"sweep_deg":90,"nx":0,"ny":1,"nz":0}"#).unwrap();
        let xz_arc_id = doc.bodies.last().unwrap().id;
        doc.execute_command(&format!(r#"{{"op":"offset_curve","id":{xz_arc_id},"distance":0.4}}"#))
            .expect("offset open curve in vertical XZ CPlane succeeds");
        let off_xz = doc.bodies.last().unwrap();
        // Every point of the offset curve on XZ plane must stay in y ≈ 0 (NOT kicked out along Y)!
        if let BodyKind::Curve3D { curve, .. } = &off_xz.kind {
            let p_mid = curve.evaluate(0.5).point;
            assert!(p_mid.y.abs() < 1e-3, "XZ open curve offset left its plane! p_mid={p_mid:?}");
        }

        // Offset closed degree-1 rectangle must stay exact degree-1 sharp polygon!
        doc.execute_command(r#"{"op":"create_curve","kind":"rect","w":4.0,"h":2.0}"#).unwrap();
        let rect_cid = doc.bodies.last().unwrap().id;
        doc.execute_command(&format!(r#"{{"op":"offset_curve","id":{rect_cid},"distance":0.5}}"#))
            .expect("sharp polygon offset succeeds");
        if let BodyKind::Curve3D { curve, closed } = &doc.bodies.last().unwrap().kind {
            assert!(*closed && curve.degree() == 1, "closed rect offset must stay degree-1 sharp polygon");
        }

        // Split -> Flip -> Join curves back together
        doc.execute_command(&format!(r#"{{"op":"split_curve","id":{arc_id},"t":0.5}}"#)).unwrap();
        let arc_b_id = doc.bodies.last().unwrap().id;
        doc.execute_command(&format!(r#"{{"op":"flip_curve","ids":[{arc_b_id}]}}"#)).unwrap();
        let join_msg = doc
            .execute_command(&format!(r#"{{"op":"join_curves","ids":[{arc_id},{arc_b_id}]}}"#))
            .expect("join_curves after split & flip succeeds");
        assert!(join_msg.contains("Joined 2 curves"), "join_msg={join_msg}");

        // 5. Revolve Selected Curve -> Watertight Solid + Pipe Solid + Loft Solid
        doc.execute_command(r#"{"op":"create_curve","kind":"rect","w":1.0,"h":2.0,"ox":2.0,"oy":0.0,"oz":1.0,"nx":0,"ny":1,"nz":0}"#).unwrap();
        let prof_cid = doc.bodies.last().unwrap().id;
        let rev_msg = doc
            .execute_command(&format!(r#"{{"op":"revolve_curve","id":{prof_cid},"axis":"z","angle_deg":360,"solid":true}}"#))
            .expect("revolve_curve into solid succeeds");
        assert!(rev_msg.contains("closed=true"), "rev_msg={rev_msg}");

        doc.execute_command(r#"{"op":"create_curve","kind":"spline","len":4.0,"amp":0.7}"#).unwrap();
        let sp_id = doc.bodies.last().unwrap().id;
        let ps_msg = doc
            .execute_command(&format!(r#"{{"op":"pipe_solid","curve_id":{sp_id},"radius":0.35}}"#))
            .expect("pipe_solid watertight B-Rep succeeds");
        assert!(ps_msg.contains("χ=2") && ps_msg.contains("closed=true"), "ps_msg={ps_msg}");

        let ls_msg = doc
            .execute_command(r#"{"op":"loft_solid"}"#)
            .expect("loft_solid watertight B-Rep succeeds");
        assert!(ls_msg.contains("χ=2") && ls_msg.contains("closed=true"), "ls_msg={ls_msg}");

        // 6. Bishop-Frame Array Curve must ROTATE instances along a 90° curved arc!
        doc.execute_command(r#"{"op":"create_box","w":1.6,"d":0.3,"h":0.3,"x":0.0,"y":0.0,"z":0.0}"#).unwrap();
        let bar_id = doc.bodies.last().unwrap().id;
        doc.execute_command(r#"{"op":"create_curve","kind":"arc","r":4.0,"sweep_deg":90}"#).unwrap();
        let path_arc_id = doc.bodies.last().unwrap().id;
        doc.execute_command(&format!(r#"{{"op":"array_curve","ids":[{bar_id},{path_arc_id}],"count":3}}"#))
            .expect("Bishop-frame curve array succeeds");
        let inst0 = &doc.bodies[doc.bodies.len() - 3];
        let inst_last = doc.bodies.last().unwrap();
        let dim0 = inst0.cache.aabb_max - inst0.cache.aabb_min;
        let dim_last = inst_last.cache.aabb_max - inst_last.cache.aabb_min;
        // Over a 90° turn, X and Y extents of the elongated bar swap (proving real Bishop rotation!)
        assert!(
            (dim0.x - dim_last.x).abs() > 0.8 && (dim0.y - dim_last.y).abs() > 0.8,
            "Curve Array must rotate instances into Bishop frame! dim0={dim0:?}, dim_last={dim_last:?}"
        );

        // 7. Mirror NURBS surface preserves outward normal direction (does NOT flip inside-out!)
        let nurbs_sheet_id = doc
            .bodies
            .iter()
            .find(|b| matches!(b.kind, BodyKind::NurbsGroup { .. }))
            .unwrap()
            .id;
        let orig_nrm = if let BodyKind::NurbsGroup { surfaces, .. } =
            &doc.bodies.iter().find(|b| b.id == nurbs_sheet_id).unwrap().kind
        {
            surfaces[0].evaluate(0.5, 0.5).normal().unwrap()
        } else {
            unreachable!()
        };
        doc.execute_command(&format!(
            r#"{{"op":"mirror","ids":[{nurbs_sheet_id}],"plane":"yz","keep_original":true,"union":false}}"#
        ))
        .unwrap();
        let mir_nrm = if let BodyKind::NurbsGroup { surfaces, .. } = &doc.bodies.last().unwrap().kind {
            surfaces[0].evaluate(0.5, 0.5).normal().unwrap()
        } else {
            unreachable!()
        };
        let expected_ref_nrm = DVec3::new(-orig_nrm.x, orig_nrm.y, orig_nrm.z).normalize();
        assert!(
            mir_nrm.dot(expected_ref_nrm) > 0.99,
            "Mirrored NURBS normal flipped inside-out! got={mir_nrm:?}, expected={expected_ref_nrm:?}"
        );

        // 8. Real-Curve xNURBS Patch across 4 actual user curves!
        doc.execute_command(r#"{"op":"preset","preset":"empty"}"#).unwrap();
        let make_edge_curve = |doc: &mut StudioDoc, a: DVec3, b: DVec3| -> u64 {
            let mid = (a + b) * 0.5 + DVec3::new(0.0, 0.0, 0.3);
            let c = interpolate_nurbs_curve(&[a, mid, b], 2).unwrap();
            doc.add_body("Edge", BodyKind::Curve3D { curve: c, closed: false })
        };
        let p0 = DVec3::new(-2.0, -2.0, 0.0);
        let p1 = DVec3::new(2.0, -2.0, 0.0);
        let p2 = DVec3::new(2.0, 2.0, 0.0);
        let p3 = DVec3::new(-2.0, 2.0, 0.0);
        let c0 = make_edge_curve(&mut doc, p0, p1);
        let c1 = make_edge_curve(&mut doc, p1, p2);
        let c2 = make_edge_curve(&mut doc, p2, p3);
        let c3 = make_edge_curve(&mut doc, p3, p0);
        let xn_msg = doc
            .execute_command(&format!(
                r#"{{"op":"xnurbs_patch","ids":[{c0},{c1},{c2},{c3}],"continuity":"G2","bubble":0.4,"tension":0.55}}"#
            ))
            .expect("xNURBS fit across 4 real user boundary curves succeeds");
        assert!(xn_msg.contains("4 user boundary curves"), "xn_msg={xn_msg}");

        // 9. Exact Mass Properties & Measurement
        doc.execute_command(r#"{"op":"create_box","w":2.0,"d":3.0,"h":4.0,"x":0.0,"y":0.0,"z":0.0}"#).unwrap();
        let mb1 = doc.bodies.last().unwrap().id;
        doc.execute_command(r#"{"op":"create_box","w":2.0,"d":3.0,"h":4.0,"x":5.0,"y":0.0,"z":0.0}"#).unwrap();
        let mb2 = doc.bodies.last().unwrap().id;
        let m1 = doc.measure_selection(&[mb1], None);
        assert!((m1.volume.unwrap() - 24.0).abs() < 1e-4);
        assert!((m1.surface_area.unwrap() - 52.0).abs() < 1e-4);
        let m12 = doc.measure_selection(&[mb1, mb2], None);
        assert!((m12.pair_distance.unwrap() - 5.0).abs() < 1e-4);
        assert!((m12.pair_min_clearance.unwrap() - 3.0).abs() < 1e-4);
    }
}
