//! Native Multi-Body CAD Project Persistence (`.aetherproj`, `#![forbid(unsafe_code)]`, pure Rust)
//! & Named Camera View Bookmarks for Aether Studio.
//!
//! Saves and restores an entire engineering workspace in a single little-endian CRC-verified
//! binary container (`AETHPROJ` v2, backward-compatible with v1):
//! - Active Camera `(yaw, pitch, dist, target, ortho)`
//! - Saved Named Camera View Bookmarks (`Vec<NamedCameraView>`)
//! - Symbolic `ParamSheet` formula rows (`Vec<FormulaRow>`)
//! - Every scene body with exact kernel geometry (`SolidBRep`, `CurvedTrimmed`, `Curve3D`,
//!   `NurbsGroup`, `BezierGroup`, `SubdCage`, `SdfField`, `PolygonMesh`, and `MultiSided` mesh)
//!   plus metadata (`name`, `visible`, `locked`, `group`, `color`)
//! - (v2) Base feature seed snapshot + complete Parametric Feature Tree (`Vec<ParametricFeature>`)
//!   with live `fx` Formula Sheet expression bindings, suppression states, and rollback bar!

use std::collections::BTreeMap;

use kernel_brep::{PersistentEdgeRef, PersistentFaceRef, PersistentTag};
use kernel_cam::PostProcessor;
use kernel_class_a::Continuity;
use kernel_geom::{Axis3, BezierSurface, NurbsCurve, NurbsSurface};
use kernel_hlr::{GdtCallout2D, GdtSymbol, LinearDim2D, SheetStandard, TitleBlock};
use kernel_math::{DVec2, DVec3};
use kernel_sdk::{
    decode_brep_solid_binary, decode_trimmed_solid_binary, encode_brep_solid_binary,
    encode_trimmed_solid_binary,
};
use kernel_sheetmetal::{BendDirection, FlangeEdge};
use kernel_sketch::{
    Arc2, Circle2, Circle2Id, Constraint2D, Line2, Line2Id, Point2, Point2Id, Sketch2D,
};
use kernel_subd::SubdControlNet;

use crate::camera::Camera;
use crate::configs::{ConfigurationTableState, PartConfiguration};
use crate::document::{
    BodyKind, DisplayCache, ProjectBodyRecord, SceneBody, SdfBodySpec, StudioDoc,
    build_display_cache,
};
use crate::features::{FeatureRecipe, FeatureStatus, ParametricFeature};
use crate::sketch_ui::{SketchProfile, SketchSnapshot};
use crate::workbenches::{
    ActiveWorkbench, CamOpKind, CamOperation, CamSubMode, ClassADiagState, EngineeringState,
    FeaContourField, FeaFixedFaceBc, FeaLoadFaceBc, FeaLoadKind, FeaSubMode, FeaThermalFaceBc,
    FormulaRow, LengthUnit, SceneMate, SceneMateKind, SeamCombMetric, SheetCutoutKind,
    SheetCutoutNode, SheetFlangeNode, SheetOpKind, WcsOriginPreset,
};

const MAGIC: &[u8; 8] = b"AETHPROJ";
const VERSION_V1: u32 = 1;
const VERSION_V2: u32 = 2;
const VERSION_V3: u32 = 3;
const VERSION_V4: u32 = 4;

const TAG_BREP: u8 = 1;
const TAG_CURVED_TRIMMED: u8 = 2;
const TAG_CURVE3D: u8 = 3;
const TAG_NURBS_GROUP: u8 = 4;
const TAG_BEZIER_GROUP: u8 = 5;
const TAG_SUBD: u8 = 6;
const TAG_SDF: u8 = 7;
const TAG_POLY_MESH: u8 = 8;

const FT_BOX: u8 = 1;
const FT_CYLINDER: u8 = 2;
const FT_SPHERE: u8 = 3;
const FT_FILLET: u8 = 4;
const FT_CHAMFER: u8 = 5;
const FT_PUSH_PULL: u8 = 6;
const FT_SHELL: u8 = 7;
const FT_DRAFT: u8 = 8;
const FT_BOOLEAN: u8 = 9;
const FT_PLANE_CUT: u8 = 10;
const FT_MIRROR: u8 = 11;
const FT_ARRAY_LINEAR: u8 = 12;
const FT_ARRAY_RADIAL: u8 = 13;
const FT_TRANSLATE: u8 = 14;
const FT_ROTATE: u8 = 15;
const FT_SCALE: u8 = 16;
const FT_THICKEN: u8 = 17;
const FT_PIPE: u8 = 18;
const FT_EXTRUDE_CURVE: u8 = 19;
const FT_SKETCH_EXTRUDE: u8 = 20;
const FT_SKETCH_ON_FACE: u8 = 21;
const FT_SKETCH_REVOLVE: u8 = 22;
const FT_SKETCH_CURVES: u8 = 23;
const FT_SNAPSHOT_BODIES: u8 = 24;
const FT_REPLACE_BODY: u8 = 25;
const FT_RAW_CMD: u8 = 26;

/// Saved camera orientation bookmark shown in the left Browser's `Views` section.
#[derive(Debug, Clone)]
pub struct NamedCameraView {
    pub name: String,
    pub yaw: f64,
    pub pitch: f64,
    pub dist: f64,
    pub target: DVec3,
    pub ortho: bool,
}

impl NamedCameraView {
    pub fn from_camera(name: impl Into<String>, cam: &Camera) -> Self {
        Self {
            name: name.into(),
            yaw: cam.yaw,
            pitch: cam.pitch,
            dist: cam.dist,
            target: cam.target,
            ortho: cam.ortho,
        }
    }

    pub fn apply_animated(&self, cam: &mut Camera) {
        cam.ortho = self.ortho;
        cam.animate_to(self.yaw, self.pitch, self.dist, self.target, 0.24);
    }
}

/// Saved multi-workbench engineering configuration payload introduced in `.aetherproj` v4.
#[derive(Debug, Clone)]
pub struct SavedWorkbenches {
    pub workbench: ActiveWorkbench,
    pub unit: LengthUnit,
    // Assembly
    pub asm_grounded_ids: Vec<u64>,
    pub asm_scene_mates: Vec<SceneMate>,
    pub asm_explode_factor: f64,
    pub asm_explode_scale: f64,
    pub asm_show_explode_trails: bool,
    pub asm_drive_angle_deg: f64,
    pub asm_bom_material_idx: usize,
    pub asm_rigid_sub_assemblies: bool,
    pub asm_stop_on_collision: bool,
    pub asm_anim_speed_deg_s: f64,
    pub asm_anim_ping_pong: bool,
    pub asm_anim_min_deg: f64,
    pub asm_anim_max_deg: f64,
    // Drawing
    pub draw_part_title: String,
    pub draw_show_hidden: bool,
    pub draw_title_block: TitleBlock,
    pub draw_show_border: bool,
    pub draw_show_auto_dims: bool,
    pub draw_show_center_marks: bool,
    pub draw_show_radial_dims: bool,
    pub draw_show_gdt_callouts: bool,
    pub draw_user_dims: Vec<LinearDim2D>,
    pub draw_gdt_callouts: Vec<GdtCallout2D>,
    pub draw_section_enabled: bool,
    pub draw_section_axis: usize,
    pub draw_section_pos_frac: f64,
    pub draw_section_hatch_spacing: f64,
    pub draw_detail_enabled: bool,
    pub draw_detail_view_idx: usize,
    pub draw_detail_u_frac: f64,
    pub draw_detail_v_frac: f64,
    pub draw_detail_radius_frac: f64,
    pub draw_detail_scale: f64,
    // CAM
    pub cam_mode: CamSubMode,
    pub cam_setup_view_open: bool,
    pub cam_stock_pad_xy: f64,
    pub cam_stock_pad_z_top: f64,
    pub cam_stock_pad_z_bot: f64,
    pub cam_show_stock_box: bool,
    pub cam_wcs_preset: WcsOriginPreset,
    pub cam_wcs_code_idx: usize,
    pub cam_show_wcs_triad: bool,
    pub cam_active_tool_idx: usize,
    pub cam_post_processor: PostProcessor,
    pub cam_use_coolant: bool,
    pub cam_tool_radius: f64,
    pub cam_stepdown: f64,
    pub cam_stepover: f64,
    pub cam_safe_z: f64,
    pub cam_tilt_deg: f64,
    pub cam_layer_height: f64,
    pub cam_infill_gyroid: bool,
    pub cam_infill_density: f64,
    pub cam_operations: Vec<CamOperation>,
    // FEA
    pub fea_mode: FeaSubMode,
    pub fea_contour_field: FeaContourField,
    pub fea_material_idx: usize,
    pub fea_use_tet10: bool,
    pub fea_traction_mpa: f64,
    pub fea_temp_cold_k: f64,
    pub fea_temp_hot_k: f64,
    pub fea_coupled_thermo_mech: bool,
    pub fea_deform_scale: f64,
    pub fea_simp_vol_frac: f64,
    pub fea_simp_iters: usize,
    pub fea_topopt_use_body_domain: bool,
    pub fea_topopt_iso_threshold: f64,
    pub fea_topopt_taubin_iters: usize,
    pub fea_show_bc_glyphs: bool,
    pub fea_fixed_faces: Vec<FeaFixedFaceBc>,
    pub fea_load_faces: Vec<FeaLoadFaceBc>,
    pub fea_thermal_faces: Vec<FeaThermalFaceBc>,
    // Sheet Metal
    pub sm_gauge_idx: usize,
    pub sm_base_width: f64,
    pub sm_base_length: f64,
    pub sm_thickness: f64,
    pub sm_bend_radius: f64,
    pub sm_auto_din_k: bool,
    pub sm_k_factor: f64,
    pub sm_right_flange_len: f64,
    pub sm_left_flange_len: f64,
    pub sm_add_top_hem: bool,
    pub sm_hole_radius: f64,
    pub sm_use_flange_tree: bool,
    pub sm_flange_tree: Vec<SheetFlangeNode>,
    pub sm_cutout_tree: Vec<SheetCutoutNode>,
    pub sm_sheet_w: f64,
    pub sm_sheet_h: f64,
    pub sm_kerf_mm: f64,
    pub sm_nest_qty: usize,
    pub sm_nest_use_current_part: bool,
    // Class-A Diagnostics (Milestone 10)
    pub ca_zebra_freq: f32,
    pub ca_zebra_angle_deg: f32,
    pub ca_isophote_freq: f32,
    pub ca_curv_gain: f32,
    pub ca_target_level: Continuity,
    pub ca_show_seam_overlay: bool,
    pub ca_show_iso_grid: bool,
    pub ca_iso_divisions: usize,
    pub ca_comb_scale: f32,
    pub ca_comb_metric: SeamCombMetric,
    pub ca_match_continuity: Continuity,
    pub ca_match_beta1: f64,
    pub ca_match_beta2: f64,
    pub ca_match_beta3: f64,
    pub ca_match_fair_interior: bool,
    pub ca_match_lock_opposite: bool,
    pub ca_fair_lock_rows: usize,
    // Design Configurations / Part Families Table (Milestone 13)
    pub cfg_active_id: u64,
    pub cfg_density_g_cm3: f64,
    pub cfg_base_formulas: BTreeMap<String, String>,
    pub cfg_variants: Vec<PartConfiguration>,
}

impl SavedWorkbenches {
    pub fn capture(eng: &EngineeringState) -> Self {
        let mut grounded: Vec<u64> = eng.assembly.grounded_ids.iter().copied().collect();
        grounded.sort_unstable();
        Self {
            workbench: eng.workbench,
            unit: eng.unit,
            asm_grounded_ids: grounded,
            asm_scene_mates: eng.assembly.scene_mates.clone(),
            asm_explode_factor: eng.assembly.explode_factor,
            asm_explode_scale: eng.assembly.explode_scale,
            asm_show_explode_trails: eng.assembly.show_explode_trails,
            asm_drive_angle_deg: eng.assembly.drive_angle_deg,
            asm_bom_material_idx: eng.assembly.bom_material_idx,
            asm_rigid_sub_assemblies: eng.assembly.rigid_sub_assemblies,
            asm_stop_on_collision: eng.assembly.stop_on_collision,
            asm_anim_speed_deg_s: eng.assembly.anim_speed_deg_s,
            asm_anim_ping_pong: eng.assembly.anim_ping_pong,
            asm_anim_min_deg: eng.assembly.anim_min_deg,
            asm_anim_max_deg: eng.assembly.anim_max_deg,
            draw_part_title: eng.drawing.part_title.clone(),
            draw_show_hidden: eng.drawing.show_hidden,
            draw_title_block: eng.drawing.annotations.title_block.clone(),
            draw_show_border: eng.drawing.annotations.show_border,
            draw_show_auto_dims: eng.drawing.annotations.show_auto_dims,
            draw_show_center_marks: eng.drawing.annotations.show_center_marks,
            draw_show_radial_dims: eng.drawing.annotations.show_radial_dims,
            draw_show_gdt_callouts: eng.drawing.annotations.show_gdt_callouts,
            draw_user_dims: eng.drawing.annotations.user_dims.clone(),
            draw_gdt_callouts: eng.drawing.annotations.gdt_callouts.clone(),
            draw_section_enabled: eng.drawing.section_enabled,
            draw_section_axis: eng.drawing.section_axis,
            draw_section_pos_frac: eng.drawing.section_pos_frac,
            draw_section_hatch_spacing: eng.drawing.section_hatch_spacing,
            draw_detail_enabled: eng.drawing.detail_enabled,
            draw_detail_view_idx: eng.drawing.detail_view_idx,
            draw_detail_u_frac: eng.drawing.detail_u_frac,
            draw_detail_v_frac: eng.drawing.detail_v_frac,
            draw_detail_radius_frac: eng.drawing.detail_radius_frac,
            draw_detail_scale: eng.drawing.detail_scale,
            cam_mode: eng.cam.mode,
            cam_setup_view_open: eng.cam.setup_view_open,
            cam_stock_pad_xy: eng.cam.stock_pad_xy,
            cam_stock_pad_z_top: eng.cam.stock_pad_z_top,
            cam_stock_pad_z_bot: eng.cam.stock_pad_z_bot,
            cam_show_stock_box: eng.cam.show_stock_box,
            cam_wcs_preset: eng.cam.wcs_preset,
            cam_wcs_code_idx: eng.cam.wcs_code_idx,
            cam_show_wcs_triad: eng.cam.show_wcs_triad,
            cam_active_tool_idx: eng.cam.active_tool_idx,
            cam_post_processor: eng.cam.post_processor,
            cam_use_coolant: eng.cam.use_coolant,
            cam_tool_radius: eng.cam.tool_radius,
            cam_stepdown: eng.cam.stepdown,
            cam_stepover: eng.cam.stepover,
            cam_safe_z: eng.cam.safe_z,
            cam_tilt_deg: eng.cam.tilt_deg,
            cam_layer_height: eng.cam.layer_height,
            cam_infill_gyroid: eng.cam.infill_gyroid,
            cam_infill_density: eng.cam.infill_density,
            cam_operations: eng.cam.operations.clone(),
            fea_mode: eng.fea.mode,
            fea_contour_field: eng.fea.contour_field,
            fea_material_idx: eng.fea.material_idx,
            fea_use_tet10: eng.fea.use_tet10,
            fea_traction_mpa: eng.fea.traction_mpa,
            fea_temp_cold_k: eng.fea.temp_cold_k,
            fea_temp_hot_k: eng.fea.temp_hot_k,
            fea_coupled_thermo_mech: eng.fea.coupled_thermo_mech,
            fea_deform_scale: eng.fea.deform_scale,
            fea_simp_vol_frac: eng.fea.simp_vol_frac,
            fea_simp_iters: eng.fea.simp_iters,
            fea_topopt_use_body_domain: eng.fea.topopt_use_body_domain,
            fea_topopt_iso_threshold: eng.fea.topopt_iso_threshold,
            fea_topopt_taubin_iters: eng.fea.topopt_taubin_iters,
            fea_show_bc_glyphs: eng.fea.show_bc_glyphs,
            fea_fixed_faces: eng.fea.fixed_faces.clone(),
            fea_load_faces: eng.fea.load_faces.clone(),
            fea_thermal_faces: eng.fea.thermal_faces.clone(),
            sm_gauge_idx: eng.sheet_metal.gauge_idx,
            sm_base_width: eng.sheet_metal.base_width,
            sm_base_length: eng.sheet_metal.base_length,
            sm_thickness: eng.sheet_metal.thickness,
            sm_bend_radius: eng.sheet_metal.bend_radius,
            sm_auto_din_k: eng.sheet_metal.auto_din_k,
            sm_k_factor: eng.sheet_metal.k_factor,
            sm_right_flange_len: eng.sheet_metal.right_flange_len,
            sm_left_flange_len: eng.sheet_metal.left_flange_len,
            sm_add_top_hem: eng.sheet_metal.add_top_hem,
            sm_hole_radius: eng.sheet_metal.hole_radius,
            sm_use_flange_tree: eng.sheet_metal.use_flange_tree,
            sm_flange_tree: eng.sheet_metal.flange_tree.clone(),
            sm_cutout_tree: eng.sheet_metal.cutout_tree.clone(),
            sm_sheet_w: eng.sheet_metal.sheet_w,
            sm_sheet_h: eng.sheet_metal.sheet_h,
            sm_kerf_mm: eng.sheet_metal.kerf_mm,
            sm_nest_qty: eng.sheet_metal.nest_qty,
            sm_nest_use_current_part: eng.sheet_metal.nest_use_current_part,
            ca_zebra_freq: eng.class_a.zebra_freq,
            ca_zebra_angle_deg: eng.class_a.zebra_angle_deg,
            ca_isophote_freq: eng.class_a.isophote_freq,
            ca_curv_gain: eng.class_a.curv_gain,
            ca_target_level: eng.class_a.target_level,
            ca_show_seam_overlay: eng.class_a.show_seam_overlay,
            ca_show_iso_grid: eng.class_a.show_iso_grid,
            ca_iso_divisions: eng.class_a.iso_divisions,
            ca_comb_scale: eng.class_a.comb_scale,
            ca_comb_metric: eng.class_a.comb_metric,
            ca_match_continuity: eng.class_a.match_continuity,
            ca_match_beta1: eng.class_a.match_beta1,
            ca_match_beta2: eng.class_a.match_beta2,
            ca_match_beta3: eng.class_a.match_beta3,
            ca_match_fair_interior: eng.class_a.match_fair_interior,
            ca_match_lock_opposite: eng.class_a.match_lock_opposite,
            ca_fair_lock_rows: eng.class_a.fair_lock_rows,
            cfg_active_id: eng.configs.active_id,
            cfg_density_g_cm3: eng.configs.density_g_cm3,
            cfg_base_formulas: eng.configs.base_formulas.clone(),
            cfg_variants: eng.configs.configs.clone(),
        }
    }

    pub fn apply_to(&self, eng: &mut EngineeringState, doc: &StudioDoc) {
        eng.workbench = self.workbench;
        eng.unit = self.unit;

        // Assembly
        eng.assembly.grounded_ids = self.asm_grounded_ids.iter().copied().collect();
        eng.assembly.scene_mates = self.asm_scene_mates.clone();
        eng.assembly.sync_next_mate_id();
        eng.assembly.explode_factor = self.asm_explode_factor;
        eng.assembly.explode_scale = self.asm_explode_scale;
        eng.assembly.show_explode_trails = self.asm_show_explode_trails;
        eng.assembly.drive_angle_deg = self.asm_drive_angle_deg;
        eng.assembly.bom_material_idx = self.asm_bom_material_idx;
        eng.assembly.rigid_sub_assemblies = self.asm_rigid_sub_assemblies;
        eng.assembly.stop_on_collision = self.asm_stop_on_collision;
        eng.assembly.anim_speed_deg_s = self.asm_anim_speed_deg_s;
        eng.assembly.anim_ping_pong = self.asm_anim_ping_pong;
        eng.assembly.anim_min_deg = self.asm_anim_min_deg;
        eng.assembly.anim_max_deg = self.asm_anim_max_deg;
        eng.assembly.anim_playing = false;
        eng.assembly.collision_stopped = false;
        eng.assembly.editing_mate_id = None;
        eng.assembly.scene_poses.clear();
        eng.assembly.scene_collisions.clear();
        if !eng.assembly.scene_mates.is_empty() {
            let _ = eng.assembly.solve_scene_assembly(doc);
        } else {
            let _ = eng.assembly.compute_bom(doc);
        }

        // Drawing
        eng.drawing.part_title = self.draw_part_title.clone();
        eng.drawing.show_hidden = self.draw_show_hidden;
        eng.drawing.annotations.title_block = self.draw_title_block.clone();
        eng.drawing.annotations.show_border = self.draw_show_border;
        eng.drawing.annotations.show_auto_dims = self.draw_show_auto_dims;
        eng.drawing.annotations.show_center_marks = self.draw_show_center_marks;
        eng.drawing.annotations.show_radial_dims = self.draw_show_radial_dims;
        eng.drawing.annotations.show_gdt_callouts = self.draw_show_gdt_callouts;
        eng.drawing.annotations.user_dims = self.draw_user_dims.clone();
        eng.drawing.annotations.gdt_callouts = self.draw_gdt_callouts.clone();
        eng.drawing.section_enabled = self.draw_section_enabled;
        eng.drawing.section_axis = self.draw_section_axis;
        eng.drawing.section_pos_frac = self.draw_section_pos_frac;
        eng.drawing.section_hatch_spacing = self.draw_section_hatch_spacing;
        eng.drawing.detail_enabled = self.draw_detail_enabled;
        eng.drawing.detail_view_idx = self.draw_detail_view_idx;
        eng.drawing.detail_u_frac = self.draw_detail_u_frac;
        eng.drawing.detail_v_frac = self.draw_detail_v_frac;
        eng.drawing.detail_radius_frac = self.draw_detail_radius_frac;
        eng.drawing.detail_scale = self.draw_detail_scale;
        eng.drawing.views.clear();
        eng.drawing.preview_open = false;

        // CAM
        eng.cam.mode = self.cam_mode;
        eng.cam.setup_view_open = self.cam_setup_view_open;
        eng.cam.stock_pad_xy = self.cam_stock_pad_xy;
        eng.cam.stock_pad_z_top = self.cam_stock_pad_z_top;
        eng.cam.stock_pad_z_bot = self.cam_stock_pad_z_bot;
        eng.cam.show_stock_box = self.cam_show_stock_box;
        eng.cam.wcs_preset = self.cam_wcs_preset;
        eng.cam.wcs_code_idx = self.cam_wcs_code_idx;
        eng.cam.show_wcs_triad = self.cam_show_wcs_triad;
        eng.cam.active_tool_idx = self.cam_active_tool_idx;
        eng.cam.post_processor = self.cam_post_processor;
        eng.cam.use_coolant = self.cam_use_coolant;
        eng.cam.tool_radius = self.cam_tool_radius;
        eng.cam.stepdown = self.cam_stepdown;
        eng.cam.stepover = self.cam_stepover;
        eng.cam.safe_z = self.cam_safe_z;
        eng.cam.tilt_deg = self.cam_tilt_deg;
        eng.cam.layer_height = self.cam_layer_height;
        eng.cam.infill_gyroid = self.cam_infill_gyroid;
        eng.cam.infill_density = self.cam_infill_density;
        eng.cam.operations = self.cam_operations.clone();
        eng.cam.sync_next_op_id();
        eng.cam.toolpath = None;
        eng.cam.indexed = None;
        eng.cam.additive_plan = None;

        // FEA
        eng.fea.mode = self.fea_mode;
        eng.fea.contour_field = self.fea_contour_field;
        eng.fea.material_idx = self.fea_material_idx;
        eng.fea.use_tet10 = self.fea_use_tet10;
        eng.fea.traction_mpa = self.fea_traction_mpa;
        eng.fea.temp_cold_k = self.fea_temp_cold_k;
        eng.fea.temp_hot_k = self.fea_temp_hot_k;
        eng.fea.coupled_thermo_mech = self.fea_coupled_thermo_mech;
        eng.fea.deform_scale = self.fea_deform_scale;
        eng.fea.simp_vol_frac = self.fea_simp_vol_frac;
        eng.fea.simp_iters = self.fea_simp_iters;
        eng.fea.topopt_use_body_domain = self.fea_topopt_use_body_domain;
        eng.fea.topopt_iso_threshold = self.fea_topopt_iso_threshold;
        eng.fea.topopt_taubin_iters = self.fea_topopt_taubin_iters;
        eng.fea.show_bc_glyphs = self.fea_show_bc_glyphs;
        eng.fea.fixed_faces = self.fea_fixed_faces.clone();
        eng.fea.load_faces = self.fea_load_faces.clone();
        eng.fea.thermal_faces = self.fea_thermal_faces.clone();
        eng.fea.tet_mesh = None;
        eng.fea.static_res = None;
        eng.fea.modal_results.clear();
        eng.fea.modal_freqs_hz.clear();
        eng.fea.thermal_res = None;

        // Sheet Metal
        eng.sheet_metal.gauge_idx = self.sm_gauge_idx;
        eng.sheet_metal.base_width = self.sm_base_width;
        eng.sheet_metal.base_length = self.sm_base_length;
        eng.sheet_metal.thickness = self.sm_thickness;
        eng.sheet_metal.bend_radius = self.sm_bend_radius;
        eng.sheet_metal.auto_din_k = self.sm_auto_din_k;
        eng.sheet_metal.k_factor = self.sm_k_factor;
        eng.sheet_metal.right_flange_len = self.sm_right_flange_len;
        eng.sheet_metal.left_flange_len = self.sm_left_flange_len;
        eng.sheet_metal.add_top_hem = self.sm_add_top_hem;
        eng.sheet_metal.hole_radius = self.sm_hole_radius;
        eng.sheet_metal.use_flange_tree = self.sm_use_flange_tree;
        eng.sheet_metal.flange_tree = self.sm_flange_tree.clone();
        eng.sheet_metal.cutout_tree = self.sm_cutout_tree.clone();
        eng.sheet_metal.sync_next_node_id();
        eng.sheet_metal.sheet_w = self.sm_sheet_w;
        eng.sheet_metal.sheet_h = self.sm_sheet_h;
        eng.sheet_metal.kerf_mm = self.sm_kerf_mm;
        eng.sheet_metal.nest_qty = self.sm_nest_qty;
        eng.sheet_metal.nest_use_current_part = self.sm_nest_use_current_part;

        // Class-A Diagnostics
        eng.class_a.zebra_freq = self.ca_zebra_freq;
        eng.class_a.zebra_angle_deg = self.ca_zebra_angle_deg;
        eng.class_a.isophote_freq = self.ca_isophote_freq;
        eng.class_a.curv_gain = self.ca_curv_gain;
        eng.class_a.target_level = self.ca_target_level;
        eng.class_a.show_seam_overlay = self.ca_show_seam_overlay;
        eng.class_a.show_iso_grid = self.ca_show_iso_grid;
        eng.class_a.iso_divisions = self.ca_iso_divisions;
        eng.class_a.comb_scale = self.ca_comb_scale;
        eng.class_a.comb_metric = self.ca_comb_metric;
        eng.class_a.match_continuity = self.ca_match_continuity;
        eng.class_a.match_beta1 = self.ca_match_beta1;
        eng.class_a.match_beta2 = self.ca_match_beta2;
        eng.class_a.match_beta3 = self.ca_match_beta3;
        eng.class_a.match_fair_interior = self.ca_match_fair_interior;
        eng.class_a.match_lock_opposite = self.ca_match_lock_opposite;
        eng.class_a.fair_lock_rows = self.ca_fair_lock_rows;
        eng.class_a.seam_reports.clear();

        // Design Configurations / Part Families Table
        if !self.cfg_variants.is_empty() {
            eng.configs.configs = self.cfg_variants.clone();
            eng.configs.active_id = self.cfg_active_id;
            eng.configs.density_g_cm3 = self.cfg_density_g_cm3;
            eng.configs.base_formulas = self.cfg_base_formulas.clone();
            eng.configs.sync_next_id();
        }
    }
}

/// Complete decoded `.aetherproj` engineering workspace payload (v1–v4 compatible).
#[derive(Debug)]
pub struct LoadedProject {
    pub cam: Camera,
    pub named_views: Vec<NamedCameraView>,
    pub formulas: Vec<FormulaRow>,
    pub bodies: Vec<ProjectBodyRecord>,
    pub body_ids: Option<Vec<u64>>,
    pub feature_seed_bodies: Vec<SceneBody>,
    pub feature_seed_next_id: u64,
    pub features: Vec<ParametricFeature>,
    pub rollback_limit: Option<usize>,
    pub workbenches: Option<SavedWorkbenches>,
}

/// Encodes workspace geometry, formulas, camera, named views, and parametric feature tree
/// into `.aetherproj` v3 bytes (backward-compatible helper).
#[cfg(test)]
pub fn encode_project_bytes(
    doc: &StudioDoc,
    cam: &Camera,
    named_views: &[NamedCameraView],
    formulas: &[FormulaRow],
) -> Result<Vec<u8>, String> {
    encode_project_v4_bytes(doc, cam, named_views, formulas, None)
}

/// Encodes the complete multi-workbench Aether Studio workspace (`.aetherproj` v4 when
/// `eng` is `Some`, or v3 when `None`) into CRC-32 verified binary bytes.
pub fn encode_project_v4_bytes(
    doc: &StudioDoc,
    cam: &Camera,
    named_views: &[NamedCameraView],
    formulas: &[FormulaRow],
    eng: Option<&EngineeringState>,
) -> Result<Vec<u8>, String> {
    let mut w = BinWriter::new();
    w.bytes(MAGIC);
    w.u32(if eng.is_some() { VERSION_V4 } else { VERSION_V3 });

    // 1. Active Camera
    w.f64(cam.yaw);
    w.f64(cam.pitch);
    w.f64(cam.dist);
    w.vec3(cam.target);
    w.bool(cam.ortho);

    // 2. Named Camera Views
    w.u32(named_views.len() as u32);
    for nv in named_views {
        w.str(&nv.name);
        w.f64(nv.yaw);
        w.f64(nv.pitch);
        w.f64(nv.dist);
        w.vec3(nv.target);
        w.bool(nv.ortho);
    }

    // 3. Symbolic Formula Sheet rows
    w.u32(formulas.len() as u32);
    for fr in formulas {
        w.str(&fr.name);
        w.str(&fr.expr);
    }

    // 4. All Scene Bodies
    w.u32(doc.bodies.len() as u32);
    for b in &doc.bodies {
        w.str(&b.name);
        w.bool(b.visible);
        w.bool(b.locked);
        w.opt_str(b.group.as_deref());
        w.f32(b.color[0]);
        w.f32(b.color[1]);
        w.f32(b.color[2]);
        write_body_kind(&mut w, &b.kind, Some(&b.cache), &b.name)?;
    }

    // 5. (v2/v3) Base Seed Snapshot & Parametric Feature Tree
    w.u64(doc.feature_seed_next_id);
    if let Some(lim) = doc.rollback_limit {
        w.bool(true);
        w.u32(lim as u32);
    } else {
        w.bool(false);
    }
    w.u32(doc.feature_seed_bodies.len() as u32);
    for sb in &doc.feature_seed_bodies {
        write_scene_body(&mut w, sb)?;
    }
    w.u32(doc.features.len() as u32);
    for feat in &doc.features {
        write_parametric_feature(&mut w, feat)?;
    }

    // 6. (v4) Exact Body IDs + Full Multi-Workbench Engineering State + Optional Trailing TNP Refs
    if let Some(eng_state) = eng {
        let ids: Vec<u64> = doc.bodies.iter().map(|b| b.id).collect();
        w.u64_slice(&ids);
        let saved = SavedWorkbenches::capture(eng_state);
        write_saved_workbenches(&mut w, &saved);
        // Trailing Milestone 13 Feature TNP Persistent Face/Edge References
        write_feature_tnp_table(&mut w, &doc.features);
    }

    // Append trailing IEEE CRC-32 checksum over entire payload
    let crc = crc32_ieee(&w.buf);
    w.u32(crc);
    Ok(w.buf)
}

/// Decodes and CRC-verifies a `.aetherproj` v1, v2, v3, or v4 binary archive.
pub fn decode_project_bytes(bytes: &[u8]) -> Result<LoadedProject, String> {
    if bytes.len() < 16 {
        return Err("Invalid .aetherproj file (too short)".into());
    }
    let payload_len = bytes.len() - 4;
    let stored_crc = u32::from_le_bytes(
        bytes[payload_len..]
            .try_into()
            .map_err(|_| "Truncated CRC".to_string())?,
    );
    let calc_crc = crc32_ieee(&bytes[..payload_len]);
    if stored_crc != calc_crc {
        return Err(format!(
            "Corrupt .aetherproj archive (CRC mismatch {stored_crc:#010x} != {calc_crc:#010x})"
        ));
    }

    let mut r = BinReader::new(&bytes[..payload_len]);
    if r.bytes(8)? != MAGIC {
        return Err("Not a valid Aether Studio project (.aetherproj) file".into());
    }
    let ver = r.u32()?;
    if ver != VERSION_V1 && ver != VERSION_V2 && ver != VERSION_V3 && ver != VERSION_V4 {
        return Err(format!("Unsupported .aetherproj version {ver}"));
    }

    let mut cam = Camera::default();
    cam.yaw = r.f64()?;
    cam.pitch = r.f64()?;
    cam.dist = r.f64()?;
    cam.target = r.vec3()?;
    cam.ortho = r.bool()?;

    let nv_cnt = r.u32()? as usize;
    let mut named_views = Vec::with_capacity(nv_cnt.min(64));
    for _ in 0..nv_cnt {
        named_views.push(NamedCameraView {
            name: r.str()?,
            yaw: r.f64()?,
            pitch: r.f64()?,
            dist: r.f64()?,
            target: r.vec3()?,
            ortho: r.bool()?,
        });
    }

    let fm_cnt = r.u32()? as usize;
    let mut formulas = Vec::with_capacity(fm_cnt.min(256));
    for _ in 0..fm_cnt {
        formulas.push(FormulaRow {
            name: r.str()?,
            expr: r.str()?,
        });
    }

    let body_cnt = r.u32()? as usize;
    let mut bodies = Vec::with_capacity(body_cnt.min(512));
    for _ in 0..body_cnt {
        let name = r.str()?;
        let visible = r.bool()?;
        let locked = r.bool()?;
        let group = r.opt_str()?;
        let color = [r.f32()?, r.f32()?, r.f32()?];
        let kind = read_body_kind(&mut r, &name)?;
        bodies.push((name, visible, locked, group, color, kind));
    }

    let (feature_seed_bodies, feature_seed_next_id, mut features, rollback_limit) = if ver >= VERSION_V2 {
        let seed_next_id = r.u64()?;
        let rollback_limit = if r.bool()? {
            Some(r.u32()? as usize)
        } else {
            None
        };
        let seed_cnt = r.u32()? as usize;
        let mut seed_bodies = Vec::with_capacity(seed_cnt.min(512));
        for _ in 0..seed_cnt {
            seed_bodies.push(read_scene_body(&mut r)?);
        }
        let feat_cnt = r.u32()? as usize;
        let mut feats = Vec::with_capacity(feat_cnt.min(1024));
        for _ in 0..feat_cnt {
            feats.push(read_parametric_feature(&mut r, ver)?);
        }
        (seed_bodies, seed_next_id, feats, rollback_limit)
    } else {
        (Vec::new(), 1, Vec::new(), None)
    };

    let (body_ids, workbenches) = if ver >= VERSION_V4 {
        let ids = r.u64_vec()?;
        let wb = read_saved_workbenches(&mut r)?;
        if r.pos < r.buf.len() {
            read_feature_tnp_table(&mut r, &mut features)?;
        }
        (Some(ids), Some(wb))
    } else {
        (None, None)
    };

    Ok(LoadedProject {
        cam,
        named_views,
        formulas,
        bodies,
        body_ids,
        feature_seed_bodies,
        feature_seed_next_id,
        features,
        rollback_limit,
        workbenches,
    })
}

fn write_seg_list(w: &mut BinWriter, segs: &[[DVec3; 2]]) {
    w.u32(segs.len() as u32);
    for &[a, b] in segs {
        w.vec3(a);
        w.vec3(b);
    }
}

fn read_seg_list(r: &mut BinReader<'_>) -> Result<Vec<[DVec3; 2]>, String> {
    let n = r.u32()? as usize;
    let mut out = Vec::with_capacity(n.min(4096));
    for _ in 0..n {
        out.push([r.vec3()?, r.vec3()?]);
    }
    Ok(out)
}

fn write_saved_workbenches(w: &mut BinWriter, s: &SavedWorkbenches) {
    // Workspace meta
    w.u8(match s.workbench {
        ActiveWorkbench::Modeling => 0,
        ActiveWorkbench::SheetMetal => 1,
        ActiveWorkbench::Assembly => 2,
        ActiveWorkbench::Drawing => 3,
        ActiveWorkbench::Cam => 4,
        ActiveWorkbench::Fea => 5,
        ActiveWorkbench::Inspect => 6,
    });
    w.u8(match s.unit {
        LengthUnit::Mm => 0,
        LengthUnit::Cm => 1,
        LengthUnit::M => 2,
        LengthUnit::Inch => 3,
    });

    // 1. Assembly
    w.u64_slice(&s.asm_grounded_ids);
    w.u32(s.asm_scene_mates.len() as u32);
    for m in &s.asm_scene_mates {
        w.u64(m.id);
        w.u8(match m.kind {
            SceneMateKind::Coincident => 0,
            SceneMateKind::Concentric => 1,
            SceneMateKind::Offset => 2,
            SceneMateKind::RigidLock => 3,
            SceneMateKind::Gear => 4,
            SceneMateKind::RackPinion => 5,
        });
        w.u64(m.body_a);
        w.u64(m.body_b);
        w.u8(m.axis as u8);
        w.f64(m.offset);
        w.bool(m.driven);
    }
    w.f64(s.asm_explode_factor);
    w.f64(s.asm_explode_scale);
    w.bool(s.asm_show_explode_trails);
    w.f64(s.asm_drive_angle_deg);
    w.u32(s.asm_bom_material_idx as u32);

    // 2. Drawing
    w.str(&s.draw_part_title);
    w.bool(s.draw_show_hidden);
    let tb = &s.draw_title_block;
    w.u8(match tb.standard {
        SheetStandard::IsoA3 => 0,
        SheetStandard::AnsiB => 1,
    });
    w.str(&tb.part_name);
    w.str(&tb.part_number);
    w.str(&tb.material);
    w.str(&tb.mass_label);
    w.str(&tb.scale_label);
    w.str(&tb.units_label);
    w.str(&tb.rev);
    w.str(&tb.drawn_by);
    w.bool(s.draw_show_border);
    w.bool(s.draw_show_auto_dims);
    w.bool(s.draw_show_center_marks);
    w.bool(s.draw_show_radial_dims);
    w.bool(s.draw_show_gdt_callouts);
    w.u32(s.draw_user_dims.len() as u32);
    for d in &s.draw_user_dims {
        w.u32(d.view_idx as u32);
        w.vec2(d.p1);
        w.vec2(d.p2);
        w.f64(d.offset);
        w.str(&d.label);
        w.bool(d.is_auto);
    }
    w.u32(s.draw_gdt_callouts.len() as u32);
    for g in &s.draw_gdt_callouts {
        w.u32(g.view_idx as u32);
        w.vec2(g.anchor);
        w.vec2(g.leader_elbow);
        w.u8(match g.symbol {
            GdtSymbol::Flatness => 0,
            GdtSymbol::Perpendicularity => 1,
            GdtSymbol::Parallelism => 2,
            GdtSymbol::Concentricity => 3,
            GdtSymbol::Position => 4,
            GdtSymbol::Cylindricity => 5,
            GdtSymbol::SurfaceRoughness => 6,
        });
        w.str(&g.tolerance);
        w.str(&g.datum_a);
        w.str(&g.datum_b);
    }
    w.bool(s.draw_section_enabled);
    w.u8(s.draw_section_axis as u8);
    w.f64(s.draw_section_pos_frac);
    w.f64(s.draw_section_hatch_spacing);
    w.bool(s.draw_detail_enabled);
    w.u8(s.draw_detail_view_idx as u8);
    w.f64(s.draw_detail_u_frac);
    w.f64(s.draw_detail_v_frac);
    w.f64(s.draw_detail_radius_frac);
    w.f64(s.draw_detail_scale);

    // 3. CAM
    w.u8(match s.cam_mode {
        CamSubMode::Pocket25D => 0,
        CamSubMode::Surface3Axis => 1,
        CamSubMode::Waterline => 2,
        CamSubMode::Indexed5Axis => 3,
        CamSubMode::Additive3DPrint => 4,
    });
    w.bool(s.cam_setup_view_open);
    w.f64(s.cam_stock_pad_xy);
    w.f64(s.cam_stock_pad_z_top);
    w.f64(s.cam_stock_pad_z_bot);
    w.bool(s.cam_show_stock_box);
    w.u8(match s.cam_wcs_preset {
        WcsOriginPreset::StockTopCenter => 0,
        WcsOriginPreset::StockTopMinXy => 1,
        WcsOriginPreset::PartOrigin => 2,
    });
    w.u8(s.cam_wcs_code_idx as u8);
    w.bool(s.cam_show_wcs_triad);
    w.u32(s.cam_active_tool_idx as u32);
    w.u8(match s.cam_post_processor {
        PostProcessor::FanucIso => 0,
        PostProcessor::HaasNgc => 1,
        PostProcessor::Grbl => 2,
        PostProcessor::LinuxCnc => 3,
    });
    w.bool(s.cam_use_coolant);
    w.f64(s.cam_tool_radius);
    w.f64(s.cam_stepdown);
    w.f64(s.cam_stepover);
    w.f64(s.cam_safe_z);
    w.f64(s.cam_tilt_deg);
    w.f64(s.cam_layer_height);
    w.bool(s.cam_infill_gyroid);
    w.f64(s.cam_infill_density);
    w.u32(s.cam_operations.len() as u32);
    for op in &s.cam_operations {
        w.u64(op.id);
        w.str(&op.name);
        w.u8(match op.kind {
            CamOpKind::FaceMill => 0,
            CamOpKind::Pocket25D => 1,
            CamOpKind::Contour25D => 2,
            CamOpKind::PeckDrill => 3,
            CamOpKind::Surface3Axis => 4,
            CamOpKind::Waterline => 5,
            CamOpKind::Indexed5Axis => 6,
        });
        w.bool(op.enabled);
        w.u32(op.tool_idx as u32);
        w.f64(op.stepover);
        w.f64(op.stepdown);
        w.f64(op.tilt_deg);
    }

    // 4. FEA
    w.u8(match s.fea_mode {
        FeaSubMode::StaticModal => 0,
        FeaSubMode::Thermal => 1,
        FeaSubMode::TopOpt => 2,
    });
    w.u8(match s.fea_contour_field {
        FeaContourField::VonMises => 0,
        FeaContourField::Displacement => 1,
        FeaContourField::SafetyFactor => 2,
        FeaContourField::ModalMode => 3,
        FeaContourField::Thermal => 4,
    });
    w.u32(s.fea_material_idx as u32);
    w.bool(s.fea_use_tet10);
    w.f64(s.fea_traction_mpa);
    w.f64(s.fea_temp_cold_k);
    w.f64(s.fea_temp_hot_k);
    w.bool(s.fea_coupled_thermo_mech);
    w.f64(s.fea_deform_scale);
    w.f64(s.fea_simp_vol_frac);
    w.u32(s.fea_simp_iters as u32);
    w.bool(s.fea_topopt_use_body_domain);
    w.f64(s.fea_topopt_iso_threshold);
    w.u32(s.fea_topopt_taubin_iters as u32);
    w.bool(s.fea_show_bc_glyphs);

    w.u32(s.fea_fixed_faces.len() as u32);
    for f in &s.fea_fixed_faces {
        w.u64(f.body_id);
        w.u32(f.face_index as u32);
        w.vec3(f.centroid);
        w.vec3(f.normal);
        write_seg_list(w, &f.boundary_segments);
        w.str(&f.label);
    }
    w.u32(s.fea_load_faces.len() as u32);
    for l in &s.fea_load_faces {
        w.u64(l.body_id);
        w.u32(l.face_index as u32);
        w.vec3(l.centroid);
        w.vec3(l.normal);
        write_seg_list(w, &l.boundary_segments);
        match l.kind {
            FeaLoadKind::PressureNormal { mpa } => {
                w.u8(0);
                w.f64(mpa);
            }
            FeaLoadKind::ForceVector { traction_mpa } => {
                w.u8(1);
                w.vec3(traction_mpa);
            }
        }
        w.str(&l.label);
    }
    w.u32(s.fea_thermal_faces.len() as u32);
    for t in &s.fea_thermal_faces {
        w.u64(t.body_id);
        w.u32(t.face_index as u32);
        w.vec3(t.centroid);
        w.vec3(t.normal);
        write_seg_list(w, &t.boundary_segments);
        w.f64(t.temp_k);
        w.str(&t.label);
    }

    // 5. Sheet Metal
    w.u32(s.sm_gauge_idx as u32);
    w.f64(s.sm_base_width);
    w.f64(s.sm_base_length);
    w.f64(s.sm_thickness);
    w.f64(s.sm_bend_radius);
    w.bool(s.sm_auto_din_k);
    w.f64(s.sm_k_factor);
    w.f64(s.sm_right_flange_len);
    w.f64(s.sm_left_flange_len);
    w.bool(s.sm_add_top_hem);
    w.f64(s.sm_hole_radius);
    w.bool(s.sm_use_flange_tree);
    w.u32(s.sm_flange_tree.len() as u32);
    for n in &s.sm_flange_tree {
        w.u64(n.id);
        w.str(&n.name);
        w.u8(match n.kind {
            SheetOpKind::EdgeFlange => 0,
            SheetOpKind::Hem180 => 1,
            SheetOpKind::ZJog => 2,
        });
        w.bool(n.enabled);
        w.u32(n.parent_idx as u32);
        w.u8(match n.edge {
            FlangeEdge::PosX => 0,
            FlangeEdge::NegX => 1,
            FlangeEdge::PosY => 2,
            FlangeEdge::NegY => 3,
        });
        w.u8(match n.direction {
            BendDirection::Up => 0,
            BendDirection::Down => 1,
        });
        w.f64(n.angle_deg);
        w.f64(n.leg_len);
        w.f64(n.jog_return_len);
        w.bool(n.partial_span);
        w.f64(n.span_margin);
    }
    w.u32(s.sm_cutout_tree.len() as u32);
    for c in &s.sm_cutout_tree {
        w.u64(c.id);
        w.str(&c.name);
        w.bool(c.enabled);
        w.u8(match c.kind {
            SheetCutoutKind::Circle => 0,
            SheetCutoutKind::RectWindow => 1,
            SheetCutoutKind::ObroundSlot => 2,
        });
        w.f64(c.u_frac);
        w.f64(c.v_frac);
        w.f64(c.param_a);
        w.f64(c.param_b);
    }
    w.f64(s.sm_sheet_w);
    w.f64(s.sm_sheet_h);
    w.f64(s.sm_kerf_mm);
    w.u32(s.sm_nest_qty as u32);
    w.bool(s.sm_nest_use_current_part);

    // 6. Class-A Surfacing & Continuity Diagnostics
    w.f32(s.ca_zebra_freq);
    w.f32(s.ca_zebra_angle_deg);
    w.f32(s.ca_isophote_freq);
    w.f32(s.ca_curv_gain);
    w.u8(match s.ca_target_level {
        Continuity::G0 => 0,
        Continuity::G1 => 1,
        Continuity::G2 => 2,
        Continuity::G3 => 3,
    });
    w.bool(s.ca_show_seam_overlay);
    w.bool(s.ca_show_iso_grid);
    w.u32(s.ca_iso_divisions as u32);
    w.f32(s.ca_comb_scale);
    w.u8(match s.ca_comb_metric {
        SeamCombMetric::PositionGap => 0,
        SeamCombMetric::TangentAngle => 1,
        SeamCombMetric::CurvatureJump => 2,
        SeamCombMetric::G3Rate => 3,
    });
    w.u8(match s.ca_match_continuity {
        Continuity::G0 => 0,
        Continuity::G1 => 1,
        Continuity::G2 => 2,
        Continuity::G3 => 3,
    });
    w.f64(s.ca_match_beta1);
    w.f64(s.ca_match_beta2);
    w.f64(s.ca_match_beta3);
    w.bool(s.ca_match_fair_interior);
    w.bool(s.ca_match_lock_opposite);
    w.u32(s.ca_fair_lock_rows as u32);

    // 7. Parametric Assembly Kinematics, Sub-Assemblies & Extended Mate Controls (Milestone 11)
    w.bool(s.asm_rigid_sub_assemblies);
    w.bool(s.asm_stop_on_collision);
    w.f64(s.asm_anim_speed_deg_s);
    w.bool(s.asm_anim_ping_pong);
    w.f64(s.asm_anim_min_deg);
    w.f64(s.asm_anim_max_deg);
    w.u32(s.asm_scene_mates.len() as u32);
    for m in &s.asm_scene_mates {
        w.bool(m.enabled);
        w.f64(m.ratio);
        w.bool(m.limit_enabled);
        w.f64(m.limit_min);
        w.f64(m.limit_max);
        w.bool(m.flip_align);
    }

    // 8. Design Configurations / Part Families Table (Milestone 13)
    w.u64(s.cfg_active_id);
    w.f64(s.cfg_density_g_cm3);
    w.u32(s.cfg_base_formulas.len() as u32);
    for (k, v) in &s.cfg_base_formulas {
        w.str(k);
        w.str(v);
    }
    w.u32(s.cfg_variants.len() as u32);
    for cfg in &s.cfg_variants {
        w.u64(cfg.id);
        w.str(&cfg.name);
        w.str(&cfg.part_number);
        w.str(&cfg.description);
        w.u32(cfg.formula_overrides.len() as u32);
        for (k, v) in &cfg.formula_overrides {
            w.str(k);
            w.str(v);
        }
        w.u32(cfg.suppressed_features.len() as u32);
        for (&fid, &sup) in &cfg.suppressed_features {
            w.u64(fid);
            w.bool(sup);
        }
        w.bool(cfg.cached_volume.is_some());
        if let Some(v) = cfg.cached_volume {
            w.f64(v);
        }
        w.bool(cfg.cached_mass_g.is_some());
        if let Some(m) = cfg.cached_mass_g {
            w.f64(m);
        }
        w.u32(cfg.cached_bodies as u32);
        w.u32(cfg.cached_errors as u32);
    }
}

fn write_persistent_face_ref(w: &mut BinWriter, fr: &PersistentFaceRef) {
    w.u64(fr.origin_tag.0);
    w.str(&fr.semantic_label);
    w.u64(fr.feature_id);
    w.vec3(fr.normal);
    w.vec3(fr.rel_centroid);
    w.vec3(fr.abs_centroid);
    w.u32(fr.fallback_index as u32);
}

fn read_persistent_face_ref(r: &mut BinReader<'_>) -> Result<PersistentFaceRef, String> {
    Ok(PersistentFaceRef {
        origin_tag: PersistentTag(r.u64()?),
        semantic_label: r.str()?,
        feature_id: r.u64()?,
        normal: r.vec3()?,
        rel_centroid: r.vec3()?,
        abs_centroid: r.vec3()?,
        fallback_index: r.u32()? as usize,
    })
}

fn write_feature_tnp_table(w: &mut BinWriter, features: &[ParametricFeature]) {
    w.u32(0x544E_5031); // Magic "TNP1"
    w.u32(features.len() as u32);
    for f in features {
        w.u64(f.id);
        w.u32(f.face_refs.len() as u32);
        for fr in &f.face_refs {
            write_persistent_face_ref(w, fr);
        }
        w.u32(f.edge_refs.len() as u32);
        for er in &f.edge_refs {
            write_persistent_face_ref(w, &er.face_a);
            write_persistent_face_ref(w, &er.face_b);
            w.vec3(er.rel_midpoint);
            w.vec3(er.abs_midpoint);
            w.vec3(er.direction);
            w.bool(er.is_convex);
            w.u32(er.fallback_index as u32);
        }
    }
}

fn read_feature_tnp_table(
    r: &mut BinReader<'_>,
    features: &mut [ParametricFeature],
) -> Result<(), String> {
    if r.pos + 4 > r.buf.len() {
        return Ok(());
    }
    let magic = r.u32()?;
    if magic != 0x544E_5031 {
        return Ok(());
    }
    let count = r.u32()? as usize;
    for _ in 0..count {
        let fid = r.u64()?;
        let n_faces = r.u32()? as usize;
        let mut frefs = Vec::with_capacity(n_faces.min(128));
        for _ in 0..n_faces {
            frefs.push(read_persistent_face_ref(r)?);
        }
        let n_edges = r.u32()? as usize;
        let mut erefs = Vec::with_capacity(n_edges.min(256));
        for _ in 0..n_edges {
            let face_a = read_persistent_face_ref(r)?;
            let face_b = read_persistent_face_ref(r)?;
            let rel_midpoint = r.vec3()?;
            let abs_midpoint = r.vec3()?;
            let direction = r.vec3()?;
            let is_convex = r.bool()?;
            let fallback_index = r.u32()? as usize;
            erefs.push(PersistentEdgeRef {
                face_a,
                face_b,
                rel_midpoint,
                abs_midpoint,
                direction,
                is_convex,
                fallback_index,
            });
        }
        if let Some(feat) = features.iter_mut().find(|f| f.id == fid) {
            feat.tnp_summary =
                crate::features::TnpResolutionSummary::captured(frefs.len(), erefs.len());
            feat.face_refs = frefs;
            feat.edge_refs = erefs;
        }
    }
    Ok(())
}

fn read_saved_workbenches(r: &mut BinReader<'_>) -> Result<SavedWorkbenches, String> {
    let workbench = match r.u8()? {
        1 => ActiveWorkbench::SheetMetal,
        2 => ActiveWorkbench::Assembly,
        3 => ActiveWorkbench::Drawing,
        4 => ActiveWorkbench::Cam,
        5 => ActiveWorkbench::Fea,
        6 => ActiveWorkbench::Inspect,
        _ => ActiveWorkbench::Modeling,
    };
    let unit = match r.u8()? {
        1 => LengthUnit::Cm,
        2 => LengthUnit::M,
        3 => LengthUnit::Inch,
        _ => LengthUnit::Mm,
    };

    // 1. Assembly
    let asm_grounded_ids = r.u64_vec()?;
    let nm = r.u32()? as usize;
    let mut asm_scene_mates = Vec::with_capacity(nm.min(256));
    for _ in 0..nm {
        let id = r.u64()?;
        let kind = match r.u8()? {
            1 => SceneMateKind::Concentric,
            2 => SceneMateKind::Offset,
            3 => SceneMateKind::RigidLock,
            4 => SceneMateKind::Gear,
            5 => SceneMateKind::RackPinion,
            _ => SceneMateKind::Coincident,
        };
        let body_a = r.u64()?;
        let body_b = r.u64()?;
        let axis = r.u8()? as usize;
        let offset = r.f64()?;
        let driven = r.bool()?;
        asm_scene_mates.push(SceneMate {
            id,
            kind,
            body_a,
            body_b,
            axis,
            offset,
            driven,
            enabled: true,
            ratio: if kind == SceneMateKind::RackPinion { 1.0 } else { -2.0 },
            limit_enabled: false,
            limit_min: -90.0,
            limit_max: 90.0,
            flip_align: false,
        });
    }
    let asm_explode_factor = r.f64()?;
    let asm_explode_scale = r.f64()?;
    let asm_show_explode_trails = r.bool()?;
    let asm_drive_angle_deg = r.f64()?;
    let asm_bom_material_idx = r.u32()? as usize;

    // 2. Drawing
    let draw_part_title = r.str()?;
    let draw_show_hidden = r.bool()?;
    let draw_title_block = TitleBlock {
        standard: if r.u8()? == 1 { SheetStandard::AnsiB } else { SheetStandard::IsoA3 },
        part_name: r.str()?,
        part_number: r.str()?,
        material: r.str()?,
        mass_label: r.str()?,
        scale_label: r.str()?,
        units_label: r.str()?,
        rev: r.str()?,
        drawn_by: r.str()?,
    };
    let draw_show_border = r.bool()?;
    let draw_show_auto_dims = r.bool()?;
    let draw_show_center_marks = r.bool()?;
    let draw_show_radial_dims = r.bool()?;
    let draw_show_gdt_callouts = r.bool()?;
    let nd = r.u32()? as usize;
    let mut draw_user_dims = Vec::with_capacity(nd.min(256));
    for _ in 0..nd {
        draw_user_dims.push(LinearDim2D {
            view_idx: r.u32()? as usize,
            p1: r.vec2()?,
            p2: r.vec2()?,
            offset: r.f64()?,
            label: r.str()?,
            is_auto: r.bool()?,
        });
    }
    let ng = r.u32()? as usize;
    let mut draw_gdt_callouts = Vec::with_capacity(ng.min(256));
    for _ in 0..ng {
        let view_idx = r.u32()? as usize;
        let anchor = r.vec2()?;
        let leader_elbow = r.vec2()?;
        let symbol = match r.u8()? {
            0 => GdtSymbol::Flatness,
            1 => GdtSymbol::Perpendicularity,
            2 => GdtSymbol::Parallelism,
            3 => GdtSymbol::Concentricity,
            5 => GdtSymbol::Cylindricity,
            6 => GdtSymbol::SurfaceRoughness,
            _ => GdtSymbol::Position,
        };
        let tolerance = r.str()?;
        let datum_a = r.str()?;
        let datum_b = r.str()?;
        draw_gdt_callouts.push(GdtCallout2D {
            view_idx,
            anchor,
            leader_elbow,
            symbol,
            tolerance,
            datum_a,
            datum_b,
        });
    }
    let draw_section_enabled = r.bool()?;
    let draw_section_axis = r.u8()? as usize;
    let draw_section_pos_frac = r.f64()?;
    let draw_section_hatch_spacing = r.f64()?;
    let draw_detail_enabled = r.bool()?;
    let draw_detail_view_idx = r.u8()? as usize;
    let draw_detail_u_frac = r.f64()?;
    let draw_detail_v_frac = r.f64()?;
    let draw_detail_radius_frac = r.f64()?;
    let draw_detail_scale = r.f64()?;

    // 3. CAM
    let cam_mode = match r.u8()? {
        0 => CamSubMode::Pocket25D,
        2 => CamSubMode::Waterline,
        3 => CamSubMode::Indexed5Axis,
        4 => CamSubMode::Additive3DPrint,
        _ => CamSubMode::Surface3Axis,
    };
    let cam_setup_view_open = r.bool()?;
    let cam_stock_pad_xy = r.f64()?;
    let cam_stock_pad_z_top = r.f64()?;
    let cam_stock_pad_z_bot = r.f64()?;
    let cam_show_stock_box = r.bool()?;
    let cam_wcs_preset = match r.u8()? {
        1 => WcsOriginPreset::StockTopMinXy,
        2 => WcsOriginPreset::PartOrigin,
        _ => WcsOriginPreset::StockTopCenter,
    };
    let cam_wcs_code_idx = r.u8()? as usize;
    let cam_show_wcs_triad = r.bool()?;
    let cam_active_tool_idx = r.u32()? as usize;
    let cam_post_processor = match r.u8()? {
        1 => PostProcessor::HaasNgc,
        2 => PostProcessor::Grbl,
        3 => PostProcessor::LinuxCnc,
        _ => PostProcessor::FanucIso,
    };
    let cam_use_coolant = r.bool()?;
    let cam_tool_radius = r.f64()?;
    let cam_stepdown = r.f64()?;
    let cam_stepover = r.f64()?;
    let cam_safe_z = r.f64()?;
    let cam_tilt_deg = r.f64()?;
    let cam_layer_height = r.f64()?;
    let cam_infill_gyroid = r.bool()?;
    let cam_infill_density = r.f64()?;
    let nops = r.u32()? as usize;
    let mut cam_operations = Vec::with_capacity(nops.min(128));
    for _ in 0..nops {
        let id = r.u64()?;
        let name = r.str()?;
        let kind = match r.u8()? {
            0 => CamOpKind::FaceMill,
            1 => CamOpKind::Pocket25D,
            2 => CamOpKind::Contour25D,
            3 => CamOpKind::PeckDrill,
            5 => CamOpKind::Waterline,
            6 => CamOpKind::Indexed5Axis,
            _ => CamOpKind::Surface3Axis,
        };
        let enabled = r.bool()?;
        let tool_idx = r.u32()? as usize;
        let stepover = r.f64()?;
        let stepdown = r.f64()?;
        let tilt_deg = r.f64()?;
        cam_operations.push(CamOperation {
            id,
            name,
            kind,
            enabled,
            tool_idx,
            stepover,
            stepdown,
            tilt_deg,
            toolpath: None,
            indexed: None,
            gouge: None,
            summary: "Pending".into(),
        });
    }

    // 4. FEA
    let fea_mode = match r.u8()? {
        1 => FeaSubMode::Thermal,
        2 => FeaSubMode::TopOpt,
        _ => FeaSubMode::StaticModal,
    };
    let fea_contour_field = match r.u8()? {
        1 => FeaContourField::Displacement,
        2 => FeaContourField::SafetyFactor,
        3 => FeaContourField::ModalMode,
        4 => FeaContourField::Thermal,
        _ => FeaContourField::VonMises,
    };
    let fea_material_idx = r.u32()? as usize;
    let fea_use_tet10 = r.bool()?;
    let fea_traction_mpa = r.f64()?;
    let fea_temp_cold_k = r.f64()?;
    let fea_temp_hot_k = r.f64()?;
    let fea_coupled_thermo_mech = r.bool()?;
    let fea_deform_scale = r.f64()?;
    let fea_simp_vol_frac = r.f64()?;
    let fea_simp_iters = r.u32()? as usize;
    let fea_topopt_use_body_domain = r.bool()?;
    let fea_topopt_iso_threshold = r.f64()?;
    let fea_topopt_taubin_iters = r.u32()? as usize;
    let fea_show_bc_glyphs = r.bool()?;

    let nf = r.u32()? as usize;
    let mut fea_fixed_faces = Vec::with_capacity(nf.min(256));
    for _ in 0..nf {
        fea_fixed_faces.push(FeaFixedFaceBc {
            body_id: r.u64()?,
            face_index: r.u32()? as usize,
            centroid: r.vec3()?,
            normal: r.vec3()?,
            boundary_segments: read_seg_list(r)?,
            label: r.str()?,
        });
    }
    let nl = r.u32()? as usize;
    let mut fea_load_faces = Vec::with_capacity(nl.min(256));
    for _ in 0..nl {
        let body_id = r.u64()?;
        let face_index = r.u32()? as usize;
        let centroid = r.vec3()?;
        let normal = r.vec3()?;
        let boundary_segments = read_seg_list(r)?;
        let kind = if r.u8()? == 1 {
            FeaLoadKind::ForceVector { traction_mpa: r.vec3()? }
        } else {
            FeaLoadKind::PressureNormal { mpa: r.f64()? }
        };
        let label = r.str()?;
        fea_load_faces.push(FeaLoadFaceBc {
            body_id,
            face_index,
            centroid,
            normal,
            boundary_segments,
            kind,
            label,
        });
    }
    let nt = r.u32()? as usize;
    let mut fea_thermal_faces = Vec::with_capacity(nt.min(256));
    for _ in 0..nt {
        fea_thermal_faces.push(FeaThermalFaceBc {
            body_id: r.u64()?,
            face_index: r.u32()? as usize,
            centroid: r.vec3()?,
            normal: r.vec3()?,
            boundary_segments: read_seg_list(r)?,
            temp_k: r.f64()?,
            label: r.str()?,
        });
    }

    // 5. Sheet Metal
    let sm_gauge_idx = r.u32()? as usize;
    let sm_base_width = r.f64()?;
    let sm_base_length = r.f64()?;
    let sm_thickness = r.f64()?;
    let sm_bend_radius = r.f64()?;
    let sm_auto_din_k = r.bool()?;
    let sm_k_factor = r.f64()?;
    let sm_right_flange_len = r.f64()?;
    let sm_left_flange_len = r.f64()?;
    let sm_add_top_hem = r.bool()?;
    let sm_hole_radius = r.f64()?;
    let sm_use_flange_tree = r.bool()?;
    let nfl = r.u32()? as usize;
    let mut sm_flange_tree = Vec::with_capacity(nfl.min(128));
    for _ in 0..nfl {
        let id = r.u64()?;
        let name = r.str()?;
        let kind = match r.u8()? {
            1 => SheetOpKind::Hem180,
            2 => SheetOpKind::ZJog,
            _ => SheetOpKind::EdgeFlange,
        };
        let enabled = r.bool()?;
        let parent_idx = r.u32()? as usize;
        let edge = match r.u8()? {
            1 => FlangeEdge::NegX,
            2 => FlangeEdge::PosY,
            3 => FlangeEdge::NegY,
            _ => FlangeEdge::PosX,
        };
        let direction = if r.u8()? == 1 { BendDirection::Down } else { BendDirection::Up };
        let angle_deg = r.f64()?;
        let leg_len = r.f64()?;
        let jog_return_len = r.f64()?;
        let partial_span = r.bool()?;
        let span_margin = r.f64()?;
        sm_flange_tree.push(SheetFlangeNode {
            id,
            name,
            kind,
            enabled,
            parent_idx,
            edge,
            direction,
            angle_deg,
            leg_len,
            jog_return_len,
            partial_span,
            span_margin,
        });
    }
    let ncu = r.u32()? as usize;
    let mut sm_cutout_tree = Vec::with_capacity(ncu.min(128));
    for _ in 0..ncu {
        let id = r.u64()?;
        let name = r.str()?;
        let enabled = r.bool()?;
        let kind = match r.u8()? {
            1 => SheetCutoutKind::RectWindow,
            2 => SheetCutoutKind::ObroundSlot,
            _ => SheetCutoutKind::Circle,
        };
        let u_frac = r.f64()?;
        let v_frac = r.f64()?;
        let param_a = r.f64()?;
        let param_b = r.f64()?;
        sm_cutout_tree.push(SheetCutoutNode {
            id,
            name,
            enabled,
            kind,
            u_frac,
            v_frac,
            param_a,
            param_b,
        });
    }
    let sm_sheet_w = r.f64()?;
    let sm_sheet_h = r.f64()?;
    let sm_kerf_mm = r.f64()?;
    let sm_nest_qty = r.u32()? as usize;
    let sm_nest_use_current_part = r.bool()?;

    // 6. Optional trailing Class-A Surfacing & Continuity Diagnostics (backward-compatible with early v4)
    let def_ca = ClassADiagState::default();
    let (
        ca_zebra_freq,
        ca_zebra_angle_deg,
        ca_isophote_freq,
        ca_curv_gain,
        ca_target_level,
        ca_show_seam_overlay,
        ca_show_iso_grid,
        ca_iso_divisions,
        ca_comb_scale,
        ca_comb_metric,
        ca_match_continuity,
        ca_match_beta1,
        ca_match_beta2,
        ca_match_beta3,
        ca_match_fair_interior,
        ca_match_lock_opposite,
        ca_fair_lock_rows,
    ) = if r.pos < r.buf.len() {
        let zf = r.f32()?;
        let za = r.f32()?;
        let isof = r.f32()?;
        let cg = r.f32()?;
        let tl = match r.u8()? {
            0 => Continuity::G0,
            1 => Continuity::G1,
            3 => Continuity::G3,
            _ => Continuity::G2,
        };
        let sso = r.bool()?;
        let sig = r.bool()?;
        let idiv = (r.u32()? as usize).clamp(2, 16);
        let csc = r.f32()?;
        let cmet = match r.u8()? {
            0 => SeamCombMetric::PositionGap,
            1 => SeamCombMetric::TangentAngle,
            3 => SeamCombMetric::G3Rate,
            _ => SeamCombMetric::CurvatureJump,
        };
        let mc = match r.u8()? {
            0 => Continuity::G0,
            1 => Continuity::G1,
            3 => Continuity::G3,
            _ => Continuity::G2,
        };
        let b1 = r.f64()?;
        let b2 = r.f64()?;
        let b3 = r.f64()?;
        let mfi = r.bool()?;
        let mlo = r.bool()?;
        let flr = (r.u32()? as usize).min(4);
        (zf, za, isof, cg, tl, sso, sig, idiv, csc, cmet, mc, b1, b2, b3, mfi, mlo, flr)
    } else {
        (
            def_ca.zebra_freq,
            def_ca.zebra_angle_deg,
            def_ca.isophote_freq,
            def_ca.curv_gain,
            def_ca.target_level,
            def_ca.show_seam_overlay,
            def_ca.show_iso_grid,
            def_ca.iso_divisions,
            def_ca.comb_scale,
            def_ca.comb_metric,
            def_ca.match_continuity,
            def_ca.match_beta1,
            def_ca.match_beta2,
            def_ca.match_beta3,
            def_ca.match_fair_interior,
            def_ca.match_lock_opposite,
            def_ca.fair_lock_rows,
        )
    };

    // 7. Optional trailing Assembly Kinematics, Sub-Assemblies & Extended Mate Controls (Milestone 11)
    let (
        asm_rigid_sub_assemblies,
        asm_stop_on_collision,
        asm_anim_speed_deg_s,
        asm_anim_ping_pong,
        asm_anim_min_deg,
        asm_anim_max_deg,
    ) = if r.pos < r.buf.len() {
        let rsa = r.bool()?;
        let soc = r.bool()?;
        let spd = r.f64()?;
        let pp = r.bool()?;
        let mn = r.f64()?;
        let mx = r.f64()?;
        let n_ext = r.u32()? as usize;
        for idx in 0..n_ext {
            let enabled = r.bool()?;
            let ratio = r.f64()?;
            let limit_enabled = r.bool()?;
            let limit_min = r.f64()?;
            let limit_max = r.f64()?;
            let flip_align = r.bool()?;
            if let Some(m) = asm_scene_mates.get_mut(idx) {
                m.enabled = enabled;
                m.ratio = ratio;
                m.limit_enabled = limit_enabled;
                m.limit_min = limit_min;
                m.limit_max = limit_max;
                m.flip_align = flip_align;
            }
        }
        (rsa, soc, spd, pp, mn, mx)
    } else {
        (true, true, 45.0, true, -90.0, 90.0)
    };

    // 8. Optional trailing Design Configurations / Part Families Table (Milestone 13)
    let def_cfg = ConfigurationTableState::default();
    let (cfg_active_id, cfg_density_g_cm3, cfg_base_formulas, cfg_variants) =
        if r.pos + 4 <= r.buf.len()
            && r.buf[r.pos..r.pos + 4] != 0x544E_5031u32.to_le_bytes()
        {
            let aid = r.u64()?;
            let dens = r.f64()?;
            let n_base = r.u32()? as usize;
            let mut base_f = BTreeMap::new();
            for _ in 0..n_base.min(512) {
                let k = r.str()?;
                let v = r.str()?;
                base_f.insert(k, v);
            }
            let n_cfg = r.u32()? as usize;
            let mut variants = Vec::with_capacity(n_cfg.min(128));
            for _ in 0..n_cfg.min(128) {
                let id = r.u64()?;
                let name = r.str()?;
                let part_number = r.str()?;
                let description = r.str()?;
                let n_ov = r.u32()? as usize;
                let mut formula_overrides = BTreeMap::new();
                for _ in 0..n_ov.min(512) {
                    let k = r.str()?;
                    let v = r.str()?;
                    formula_overrides.insert(k, v);
                }
                let n_sup = r.u32()? as usize;
                let mut suppressed_features = BTreeMap::new();
                for _ in 0..n_sup.min(1024) {
                    let fid = r.u64()?;
                    let sup = r.bool()?;
                    suppressed_features.insert(fid, sup);
                }
                let cached_volume = if r.bool()? { Some(r.f64()?) } else { None };
                let cached_mass_g = if r.bool()? { Some(r.f64()?) } else { None };
                let cached_bodies = r.u32()? as usize;
                let cached_errors = r.u32()? as usize;
                variants.push(PartConfiguration {
                    id,
                    name,
                    part_number,
                    description,
                    formula_overrides,
                    suppressed_features,
                    cached_volume,
                    cached_mass_g,
                    cached_bodies,
                    cached_errors,
                });
            }
            (aid, dens, base_f, variants)
        } else {
            (
                def_cfg.active_id,
                def_cfg.density_g_cm3,
                def_cfg.base_formulas,
                def_cfg.configs,
            )
        };

    Ok(SavedWorkbenches {
        workbench,
        unit,
        asm_grounded_ids,
        asm_scene_mates,
        asm_explode_factor,
        asm_explode_scale,
        asm_show_explode_trails,
        asm_drive_angle_deg,
        asm_bom_material_idx,
        asm_rigid_sub_assemblies,
        asm_stop_on_collision,
        asm_anim_speed_deg_s,
        asm_anim_ping_pong,
        asm_anim_min_deg,
        asm_anim_max_deg,
        draw_part_title,
        draw_show_hidden,
        draw_title_block,
        draw_show_border,
        draw_show_auto_dims,
        draw_show_center_marks,
        draw_show_radial_dims,
        draw_show_gdt_callouts,
        draw_user_dims,
        draw_gdt_callouts,
        draw_section_enabled,
        draw_section_axis,
        draw_section_pos_frac,
        draw_section_hatch_spacing,
        draw_detail_enabled,
        draw_detail_view_idx,
        draw_detail_u_frac,
        draw_detail_v_frac,
        draw_detail_radius_frac,
        draw_detail_scale,
        cam_mode,
        cam_setup_view_open,
        cam_stock_pad_xy,
        cam_stock_pad_z_top,
        cam_stock_pad_z_bot,
        cam_show_stock_box,
        cam_wcs_preset,
        cam_wcs_code_idx,
        cam_show_wcs_triad,
        cam_active_tool_idx,
        cam_post_processor,
        cam_use_coolant,
        cam_tool_radius,
        cam_stepdown,
        cam_stepover,
        cam_safe_z,
        cam_tilt_deg,
        cam_layer_height,
        cam_infill_gyroid,
        cam_infill_density,
        cam_operations,
        fea_mode,
        fea_contour_field,
        fea_material_idx,
        fea_use_tet10,
        fea_traction_mpa,
        fea_temp_cold_k,
        fea_temp_hot_k,
        fea_coupled_thermo_mech,
        fea_deform_scale,
        fea_simp_vol_frac,
        fea_simp_iters,
        fea_topopt_use_body_domain,
        fea_topopt_iso_threshold,
        fea_topopt_taubin_iters,
        fea_show_bc_glyphs,
        fea_fixed_faces,
        fea_load_faces,
        fea_thermal_faces,
        sm_gauge_idx,
        sm_base_width,
        sm_base_length,
        sm_thickness,
        sm_bend_radius,
        sm_auto_din_k,
        sm_k_factor,
        sm_right_flange_len,
        sm_left_flange_len,
        sm_add_top_hem,
        sm_hole_radius,
        sm_use_flange_tree,
        sm_flange_tree,
        sm_cutout_tree,
        sm_sheet_w,
        sm_sheet_h,
        sm_kerf_mm,
        sm_nest_qty,
        sm_nest_use_current_part,
        ca_zebra_freq,
        ca_zebra_angle_deg,
        ca_isophote_freq,
        ca_curv_gain,
        ca_target_level,
        ca_show_seam_overlay,
        ca_show_iso_grid,
        ca_iso_divisions,
        ca_comb_scale,
        ca_comb_metric,
        ca_match_continuity,
        ca_match_beta1,
        ca_match_beta2,
        ca_match_beta3,
        ca_match_fair_interior,
        ca_match_lock_opposite,
        ca_fair_lock_rows,
        cfg_active_id,
        cfg_density_g_cm3,
        cfg_base_formulas,
        cfg_variants,
    })
}

fn write_scene_body(w: &mut BinWriter, b: &SceneBody) -> Result<(), String> {
    w.u64(b.id);
    w.str(&b.name);
    w.bool(b.visible);
    w.bool(b.locked);
    w.opt_str(b.group.as_deref());
    w.f32(b.color[0]);
    w.f32(b.color[1]);
    w.f32(b.color[2]);
    write_body_kind(w, &b.kind, Some(&b.cache), &b.name)
}

fn read_scene_body(r: &mut BinReader<'_>) -> Result<SceneBody, String> {
    let id = r.u64()?;
    let name = r.str()?;
    let visible = r.bool()?;
    let locked = r.bool()?;
    let group = r.opt_str()?;
    let color = [r.f32()?, r.f32()?, r.f32()?];
    let kind = read_body_kind(r, &name)?;
    let cache = build_display_cache(&kind);
    Ok(SceneBody {
        id,
        name,
        visible,
        locked,
        group,
        color,
        kind,
        cache,
    })
}

fn write_body_kind(
    w: &mut BinWriter,
    kind: &BodyKind,
    cache: Option<&DisplayCache>,
    name: &str,
) -> Result<(), String> {
    match kind {
        BodyKind::SolidBRep { brep, solid } => {
            w.u8(TAG_BREP);
            let payload = encode_brep_solid_binary(brep, *solid)
                .map_err(|e| format!("Failed encoding B-Rep '{name}': {e}"))?;
            w.blob(&payload);
        }
        BodyKind::CurvedTrimmed { tbrep, solid } => {
            w.u8(TAG_CURVED_TRIMMED);
            let payload = encode_trimmed_solid_binary(tbrep, solid)
                .map_err(|e| format!("Failed encoding Curved Solid '{name}': {e}"))?;
            w.blob(&payload);
        }
        BodyKind::Curve3D { curve, closed } => {
            w.u8(TAG_CURVE3D);
            w.bool(*closed);
            w.u32(curve.degree() as u32);
            w.f64_slice(curve.knots());
            let hom = curve.control_points_hom();
            w.u32(hom.len() as u32);
            for h in hom {
                w.f64(h.x);
                w.f64(h.y);
                w.f64(h.z);
                w.f64(h.w);
            }
        }
        BodyKind::NurbsGroup { surfaces, .. } => {
            w.u8(TAG_NURBS_GROUP);
            w.u32(surfaces.len() as u32);
            for s in surfaces {
                w.u32(s.deg_u() as u32);
                w.u32(s.deg_v() as u32);
                w.u32(s.nu() as u32);
                w.u32(s.nv() as u32);
                w.f64_slice(s.knots_u());
                w.f64_slice(s.knots_v());
                let hom = s.control_points_hom();
                w.u32(hom.len() as u32);
                for h in hom {
                    w.f64(h.x);
                    w.f64(h.y);
                    w.f64(h.z);
                    w.f64(h.w);
                }
            }
        }
        BodyKind::BezierGroup { patches, continuity } => {
            w.u8(TAG_BEZIER_GROUP);
            w.str(continuity);
            w.u32(patches.len() as u32);
            for p in patches {
                w.u32(p.deg_u() as u32);
                w.u32(p.deg_v() as u32);
                let g = p.grid();
                w.u32(g.len() as u32);
                for &pt in g {
                    w.vec3(pt);
                }
            }
        }
        BodyKind::SubdCage { net, levels, polynomial } => {
            w.u8(TAG_SUBD);
            w.u32(*levels as u32);
            w.bool(*polynomial);
            w.u32(net.vertices.len() as u32);
            for &v in &net.vertices {
                w.vec3(v);
            }
            w.u32(net.faces.len() as u32);
            for f in &net.faces {
                w.u32(f.len() as u32);
                for &idx in f {
                    w.u32(idx as u32);
                }
            }
        }
        BodyKind::SdfField(spec) => {
            w.u8(TAG_SDF);
            w.bool(spec.gyroid);
            w.vec3(spec.center);
            w.f64(spec.size);
            w.f64(spec.param);
            w.f64(spec.blend_k);
            w.u32(spec.res as u32);
        }
        BodyKind::PolygonMesh {
            positions,
            normals,
            triangles,
            source,
        } => {
            w.u8(TAG_POLY_MESH);
            w.str(source);
            write_mesh(w, positions, normals, triangles);
        }
        BodyKind::MultiSided { .. } => {
            w.u8(TAG_POLY_MESH);
            w.str("xNURBS MultiSided");
            if let Some(c) = cache {
                write_mesh(w, &c.positions, &c.normals, &c.triangles);
            } else {
                let tmp = build_display_cache(kind);
                write_mesh(w, &tmp.positions, &tmp.normals, &tmp.triangles);
            }
        }
    }
    Ok(())
}

fn read_body_kind(r: &mut BinReader<'_>, name: &str) -> Result<BodyKind, String> {
    let tag = r.u8()?;
    match tag {
        TAG_BREP => {
            let blob = r.blob()?;
            let (brep, solid) = decode_brep_solid_binary(blob)
                .map_err(|e| format!("Failed decoding B-Rep '{name}': {e}"))?;
            Ok(BodyKind::SolidBRep { brep, solid })
        }
        TAG_CURVED_TRIMMED => {
            let blob = r.blob()?;
            let (tbrep, solid) = decode_trimmed_solid_binary(blob)
                .map_err(|e| format!("Failed decoding Curved Solid '{name}': {e}"))?;
            Ok(BodyKind::CurvedTrimmed { tbrep, solid })
        }
        TAG_CURVE3D => {
            let closed = r.bool()?;
            let deg = r.u32()? as usize;
            let knots = r.f64_vec()?;
            let n = r.u32()? as usize;
            let mut pts = Vec::with_capacity(n);
            let mut wts = Vec::with_capacity(n);
            for _ in 0..n {
                let (hx, hy, hz, w) = (r.f64()?, r.f64()?, r.f64()?, r.f64()?);
                let w_safe = if w.abs() > 1e-12 { w } else { 1.0 };
                pts.push(DVec3::new(hx / w_safe, hy / w_safe, hz / w_safe));
                wts.push(w_safe);
            }
            let curve = NurbsCurve::new(deg, knots, &pts, &wts)
                .map_err(|e| format!("Invalid NURBS curve '{name}': {e:?}"))?;
            Ok(BodyKind::Curve3D { curve, closed })
        }
        TAG_NURBS_GROUP => {
            let sc = r.u32()? as usize;
            let mut surfaces = Vec::with_capacity(sc);
            for _ in 0..sc {
                let du = r.u32()? as usize;
                let dv = r.u32()? as usize;
                let nu = r.u32()? as usize;
                let nv = r.u32()? as usize;
                let ku = r.f64_vec()?;
                let kv = r.f64_vec()?;
                let n = r.u32()? as usize;
                let mut pts = Vec::with_capacity(n);
                let mut wts = Vec::with_capacity(n);
                for _ in 0..n {
                    let (hx, hy, hz, w) = (r.f64()?, r.f64()?, r.f64()?, r.f64()?);
                    let w_safe = if w.abs() > 1e-12 { w } else { 1.0 };
                    pts.push(DVec3::new(hx / w_safe, hy / w_safe, hz / w_safe));
                    wts.push(w_safe);
                }
                let surf = NurbsSurface::new(du, dv, ku, kv, nu, nv, &pts, &wts)
                    .map_err(|e| format!("Invalid NURBS surface '{name}': {e:?}"))?;
                surfaces.push(surf);
            }
            Ok(BodyKind::NurbsGroup {
                surfaces,
                extra_mesh: None,
            })
        }
        TAG_BEZIER_GROUP => {
            let continuity = r.str()?;
            let pc = r.u32()? as usize;
            let mut patches = Vec::with_capacity(pc);
            for _ in 0..pc {
                let du = r.u32()? as usize;
                let dv = r.u32()? as usize;
                let gc = r.u32()? as usize;
                let mut grid = Vec::with_capacity(gc);
                for _ in 0..gc {
                    grid.push(r.vec3()?);
                }
                patches.push(
                    BezierSurface::new(du, dv, grid)
                        .map_err(|e| format!("Invalid Bézier patch '{name}': {e:?}"))?,
                );
            }
            Ok(BodyKind::BezierGroup { patches, continuity })
        }
        TAG_SUBD => {
            let levels = r.u32()? as usize;
            let polynomial = r.bool()?;
            let vc = r.u32()? as usize;
            let mut verts = Vec::with_capacity(vc);
            for _ in 0..vc {
                verts.push(r.vec3()?);
            }
            let fc = r.u32()? as usize;
            let mut faces = Vec::with_capacity(fc);
            for _ in 0..fc {
                let k = r.u32()? as usize;
                let mut face = Vec::with_capacity(k);
                for _ in 0..k {
                    face.push(r.u32()? as usize);
                }
                faces.push(face);
            }
            Ok(BodyKind::SubdCage {
                net: SubdControlNet::new(verts, faces),
                levels,
                polynomial,
            })
        }
        TAG_SDF => Ok(BodyKind::SdfField(SdfBodySpec {
            gyroid: r.bool()?,
            center: r.vec3()?,
            size: r.f64()?,
            param: r.f64()?,
            blend_k: r.f64()?,
            res: r.u32()? as usize,
        })),
        TAG_POLY_MESH => {
            let source = r.str()?;
            let (positions, normals, triangles) = read_mesh(r)?;
            Ok(BodyKind::PolygonMesh {
                positions,
                normals,
                triangles,
                source,
            })
        }
        other => Err(format!("Unknown body geometry tag {other} in .aetherproj")),
    }
}

fn write_parametric_feature(w: &mut BinWriter, feat: &ParametricFeature) -> Result<(), String> {
    w.u64(feat.id);
    w.str(&feat.name);
    w.str(&feat.op);
    w.bool(feat.suppressed);
    w.u32(feat.bindings.len() as u32);
    for (k, v) in &feat.bindings {
        w.str(k);
        w.str(v);
    }
    match &feat.recipe {
        FeatureRecipe::CreateBox { w: bw, d, h, x, y, z } => {
            w.u8(FT_BOX);
            w.f64(*bw);
            w.f64(*d);
            w.f64(*h);
            w.f64(*x);
            w.f64(*y);
            w.f64(*z);
        }
        FeatureRecipe::CreateCylinder { r, h, x, y, z } => {
            w.u8(FT_CYLINDER);
            w.f64(*r);
            w.f64(*h);
            w.f64(*x);
            w.f64(*y);
            w.f64(*z);
        }
        FeatureRecipe::CreateSphere { r, x, y, z } => {
            w.u8(FT_SPHERE);
            w.f64(*r);
            w.f64(*x);
            w.f64(*y);
            w.f64(*z);
        }
        FeatureRecipe::FilletEdges {
            body_id,
            edges,
            radius,
            segments,
        } => {
            w.u8(FT_FILLET);
            w.u64(*body_id);
            w.usize_slice(edges);
            w.f64(*radius);
            w.u32(*segments as u32);
        }
        FeatureRecipe::ChamferEdges { body_id, edges, d1, d2 } => {
            w.u8(FT_CHAMFER);
            w.u64(*body_id);
            w.usize_slice(edges);
            w.f64(*d1);
            w.f64(*d2);
        }
        FeatureRecipe::PushPull {
            body_id,
            face_index,
            distance,
        } => {
            w.u8(FT_PUSH_PULL);
            w.u64(*body_id);
            w.u32(*face_index as u32);
            w.f64(*distance);
        }
        FeatureRecipe::Shell {
            body_id,
            face_indices,
            thickness,
        } => {
            w.u8(FT_SHELL);
            w.u64(*body_id);
            w.usize_slice(face_indices);
            w.f64(*thickness);
        }
        FeatureRecipe::DraftFace {
            body_id,
            face_index,
            angle_deg,
            axis,
        } => {
            w.u8(FT_DRAFT);
            w.u64(*body_id);
            w.u32(*face_index as u32);
            w.f64(*angle_deg);
            w.str(axis);
        }
        FeatureRecipe::Boolean {
            target_id,
            tool_id,
            bool_op,
            keep_tool,
        } => {
            w.u8(FT_BOOLEAN);
            w.u64(*target_id);
            w.u64(*tool_id);
            w.str(bool_op);
            w.bool(*keep_tool);
        }
        FeatureRecipe::PlaneCut {
            body_id,
            axis,
            pos,
            keep,
        } => {
            w.u8(FT_PLANE_CUT);
            w.u64(*body_id);
            w.str(axis);
            if let Some(p) = pos {
                w.bool(true);
                w.f64(*p);
            } else {
                w.bool(false);
            }
            w.str(keep);
        }
        FeatureRecipe::Mirror {
            ids,
            plane,
            keep_original,
            union,
        } => {
            w.u8(FT_MIRROR);
            w.u64_slice(ids);
            w.str(plane);
            w.bool(*keep_original);
            w.bool(*union);
        }
        FeatureRecipe::ArrayLinear {
            ids,
            count,
            dx,
            dy,
            dz,
        } => {
            w.u8(FT_ARRAY_LINEAR);
            w.u64_slice(ids);
            w.u32(*count as u32);
            w.f64(*dx);
            w.f64(*dy);
            w.f64(*dz);
        }
        FeatureRecipe::ArrayRadial {
            ids,
            count,
            axis,
            total_deg,
            cx,
            cy,
            cz,
        } => {
            w.u8(FT_ARRAY_RADIAL);
            w.u64_slice(ids);
            w.u32(*count as u32);
            w.str(axis);
            w.f64(*total_deg);
            w.f64(*cx);
            w.f64(*cy);
            w.f64(*cz);
        }
        FeatureRecipe::Translate { ids, dx, dy, dz } => {
            w.u8(FT_TRANSLATE);
            w.u64_slice(ids);
            w.f64(*dx);
            w.f64(*dy);
            w.f64(*dz);
        }
        FeatureRecipe::Rotate { ids, axis, deg } => {
            w.u8(FT_ROTATE);
            w.u64_slice(ids);
            w.str(axis);
            w.f64(*deg);
        }
        FeatureRecipe::Scale { ids, sx, sy, sz } => {
            w.u8(FT_SCALE);
            w.u64_slice(ids);
            w.f64(*sx);
            w.f64(*sy);
            w.f64(*sz);
        }
        FeatureRecipe::Thicken { body_id, thickness } => {
            w.u8(FT_THICKEN);
            w.u64(*body_id);
            w.f64(*thickness);
        }
        FeatureRecipe::Pipe {
            curve_id,
            radius,
            solid,
        } => {
            w.u8(FT_PIPE);
            w.u64(*curve_id);
            w.f64(*radius);
            w.bool(*solid);
        }
        FeatureRecipe::ExtrudeCurve {
            body_id,
            depth,
            draft_deg,
            symmetric,
        } => {
            w.u8(FT_EXTRUDE_CURVE);
            w.u64(*body_id);
            w.f64(*depth);
            w.f64(*draft_deg);
            w.bool(*symmetric);
        }
        FeatureRecipe::SketchExtrude {
            plane,
            profiles,
            depth,
            draft_deg,
            symmetric,
            sketch,
        } => {
            w.u8(FT_SKETCH_EXTRUDE);
            write_axis3(w, *plane);
            write_sketch_profiles(w, profiles);
            w.f64(*depth);
            w.f64(*draft_deg);
            w.bool(*symmetric);
            write_opt_sketch_snapshot(w, sketch.as_ref());
        }
        FeatureRecipe::SketchOnFace {
            body_id,
            face_index,
            profiles,
            depth,
            draft_deg,
            boss,
            sketch,
        } => {
            w.u8(FT_SKETCH_ON_FACE);
            w.u64(*body_id);
            w.u32(*face_index as u32);
            write_sketch_profiles(w, profiles);
            w.f64(*depth);
            w.f64(*draft_deg);
            w.bool(*boss);
            write_opt_sketch_snapshot(w, sketch.as_ref());
        }
        FeatureRecipe::SketchRevolve {
            plane,
            profile,
            axis_origin_2d,
            axis_dir_2d,
            angle_deg,
            sketch,
        } => {
            w.u8(FT_SKETCH_REVOLVE);
            write_axis3(w, *plane);
            write_vec2_slice(w, profile);
            w.vec2(*axis_origin_2d);
            w.vec2(*axis_dir_2d);
            w.f64(*angle_deg);
            write_opt_sketch_snapshot(w, sketch.as_ref());
        }
        FeatureRecipe::SketchCurves {
            plane,
            closed_loops,
            open_polylines,
            sketch,
        } => {
            w.u8(FT_SKETCH_CURVES);
            write_axis3(w, *plane);
            w.u32(closed_loops.len() as u32);
            for lp in closed_loops {
                write_vec2_slice(w, lp);
            }
            w.u32(open_polylines.len() as u32);
            for pl in open_polylines {
                write_vec2_slice(w, pl);
            }
            write_opt_sketch_snapshot(w, sketch.as_ref());
        }
        FeatureRecipe::SnapshotBodies { bodies } => {
            w.u8(FT_SNAPSHOT_BODIES);
            w.u32(bodies.len() as u32);
            for b in bodies {
                write_scene_body(w, b)?;
            }
        }
        FeatureRecipe::ReplaceBodySnapshot {
            body_id,
            kind,
            label,
        } => {
            w.u8(FT_REPLACE_BODY);
            w.u64(*body_id);
            w.str(label);
            write_body_kind(w, kind.as_ref(), None, label)?;
        }
        FeatureRecipe::RawCommand { op, json } => {
            w.u8(FT_RAW_CMD);
            w.str(op);
            w.str(json);
        }
    }
    Ok(())
}

fn read_parametric_feature(r: &mut BinReader<'_>, ver: u32) -> Result<ParametricFeature, String> {
    let id = r.u64()?;
    let name = r.str()?;
    let op = r.str()?;
    let suppressed = r.bool()?;
    let b_cnt = r.u32()? as usize;
    let mut bindings = BTreeMap::new();
    for _ in 0..b_cnt {
        let k = r.str()?;
        let v = r.str()?;
        bindings.insert(k, v);
    }
    let tag = r.u8()?;
    let recipe = match tag {
        FT_BOX => FeatureRecipe::CreateBox {
            w: r.f64()?,
            d: r.f64()?,
            h: r.f64()?,
            x: r.f64()?,
            y: r.f64()?,
            z: r.f64()?,
        },
        FT_CYLINDER => FeatureRecipe::CreateCylinder {
            r: r.f64()?,
            h: r.f64()?,
            x: r.f64()?,
            y: r.f64()?,
            z: r.f64()?,
        },
        FT_SPHERE => FeatureRecipe::CreateSphere {
            r: r.f64()?,
            x: r.f64()?,
            y: r.f64()?,
            z: r.f64()?,
        },
        FT_FILLET => FeatureRecipe::FilletEdges {
            body_id: r.u64()?,
            edges: r.usize_vec()?,
            radius: r.f64()?,
            segments: r.u32()? as usize,
        },
        FT_CHAMFER => FeatureRecipe::ChamferEdges {
            body_id: r.u64()?,
            edges: r.usize_vec()?,
            d1: r.f64()?,
            d2: r.f64()?,
        },
        FT_PUSH_PULL => FeatureRecipe::PushPull {
            body_id: r.u64()?,
            face_index: r.u32()? as usize,
            distance: r.f64()?,
        },
        FT_SHELL => FeatureRecipe::Shell {
            body_id: r.u64()?,
            face_indices: r.usize_vec()?,
            thickness: r.f64()?,
        },
        FT_DRAFT => FeatureRecipe::DraftFace {
            body_id: r.u64()?,
            face_index: r.u32()? as usize,
            angle_deg: r.f64()?,
            axis: r.str()?,
        },
        FT_BOOLEAN => FeatureRecipe::Boolean {
            target_id: r.u64()?,
            tool_id: r.u64()?,
            bool_op: r.str()?,
            keep_tool: r.bool()?,
        },
        FT_PLANE_CUT => {
            let body_id = r.u64()?;
            let axis = r.str()?;
            let pos = if r.bool()? { Some(r.f64()?) } else { None };
            let keep = r.str()?;
            FeatureRecipe::PlaneCut {
                body_id,
                axis,
                pos,
                keep,
            }
        }
        FT_MIRROR => FeatureRecipe::Mirror {
            ids: r.u64_vec()?,
            plane: r.str()?,
            keep_original: r.bool()?,
            union: r.bool()?,
        },
        FT_ARRAY_LINEAR => FeatureRecipe::ArrayLinear {
            ids: r.u64_vec()?,
            count: r.u32()? as usize,
            dx: r.f64()?,
            dy: r.f64()?,
            dz: r.f64()?,
        },
        FT_ARRAY_RADIAL => FeatureRecipe::ArrayRadial {
            ids: r.u64_vec()?,
            count: r.u32()? as usize,
            axis: r.str()?,
            total_deg: r.f64()?,
            cx: r.f64()?,
            cy: r.f64()?,
            cz: r.f64()?,
        },
        FT_TRANSLATE => FeatureRecipe::Translate {
            ids: r.u64_vec()?,
            dx: r.f64()?,
            dy: r.f64()?,
            dz: r.f64()?,
        },
        FT_ROTATE => FeatureRecipe::Rotate {
            ids: r.u64_vec()?,
            axis: r.str()?,
            deg: r.f64()?,
        },
        FT_SCALE => FeatureRecipe::Scale {
            ids: r.u64_vec()?,
            sx: r.f64()?,
            sy: r.f64()?,
            sz: r.f64()?,
        },
        FT_THICKEN => FeatureRecipe::Thicken {
            body_id: r.u64()?,
            thickness: r.f64()?,
        },
        FT_PIPE => FeatureRecipe::Pipe {
            curve_id: r.u64()?,
            radius: r.f64()?,
            solid: r.bool()?,
        },
        FT_EXTRUDE_CURVE => FeatureRecipe::ExtrudeCurve {
            body_id: r.u64()?,
            depth: r.f64()?,
            draft_deg: r.f64()?,
            symmetric: r.bool()?,
        },
        FT_SKETCH_EXTRUDE => FeatureRecipe::SketchExtrude {
            plane: read_axis3(r)?,
            profiles: read_sketch_profiles(r)?,
            depth: r.f64()?,
            draft_deg: r.f64()?,
            symmetric: r.bool()?,
            sketch: if ver >= VERSION_V3 {
                read_opt_sketch_snapshot(r)?
            } else {
                None
            },
        },
        FT_SKETCH_ON_FACE => FeatureRecipe::SketchOnFace {
            body_id: r.u64()?,
            face_index: r.u32()? as usize,
            profiles: read_sketch_profiles(r)?,
            depth: r.f64()?,
            draft_deg: r.f64()?,
            boss: r.bool()?,
            sketch: if ver >= VERSION_V3 {
                read_opt_sketch_snapshot(r)?
            } else {
                None
            },
        },
        FT_SKETCH_REVOLVE => FeatureRecipe::SketchRevolve {
            plane: read_axis3(r)?,
            profile: read_vec2_vec(r)?,
            axis_origin_2d: r.vec2()?,
            axis_dir_2d: r.vec2()?,
            angle_deg: r.f64()?,
            sketch: if ver >= VERSION_V3 {
                read_opt_sketch_snapshot(r)?
            } else {
                None
            },
        },
        FT_SKETCH_CURVES => {
            let plane = read_axis3(r)?;
            let cl_n = r.u32()? as usize;
            let mut closed_loops = Vec::with_capacity(cl_n);
            for _ in 0..cl_n {
                closed_loops.push(read_vec2_vec(r)?);
            }
            let op_n = r.u32()? as usize;
            let mut open_polylines = Vec::with_capacity(op_n);
            for _ in 0..op_n {
                open_polylines.push(read_vec2_vec(r)?);
            }
            let sketch = if ver >= VERSION_V3 {
                read_opt_sketch_snapshot(r)?
            } else {
                None
            };
            FeatureRecipe::SketchCurves {
                plane,
                closed_loops,
                open_polylines,
                sketch,
            }
        }
        FT_SNAPSHOT_BODIES => {
            let cnt = r.u32()? as usize;
            let mut bodies = Vec::with_capacity(cnt);
            for _ in 0..cnt {
                bodies.push(read_scene_body(r)?);
            }
            FeatureRecipe::SnapshotBodies { bodies }
        }
        FT_REPLACE_BODY => {
            let body_id = r.u64()?;
            let label = r.str()?;
            let kind = Box::new(read_body_kind(r, &label)?);
            FeatureRecipe::ReplaceBodySnapshot {
                body_id,
                kind,
                label,
            }
        }
        FT_RAW_CMD => FeatureRecipe::RawCommand {
            op: r.str()?,
            json: r.str()?,
        },
        other => return Err(format!("Unknown feature recipe tag {other} in .aetherproj")),
    };
    let status = if suppressed {
        FeatureStatus::Suppressed
    } else {
        FeatureStatus::Ok
    };
    Ok(ParametricFeature {
        id,
        name,
        op,
        suppressed,
        recipe,
        bindings,
        face_refs: Vec::new(),
        edge_refs: Vec::new(),
        tnp_summary: crate::features::TnpResolutionSummary::default(),
        status,
    })
}

fn write_axis3(w: &mut BinWriter, a: Axis3) {
    w.vec3(a.origin);
    w.vec3(a.x_axis);
    w.vec3(a.y_axis);
    w.vec3(a.z_axis);
}

fn read_axis3(r: &mut BinReader<'_>) -> Result<Axis3, String> {
    Ok(Axis3 {
        origin: r.vec3()?,
        x_axis: r.vec3()?,
        y_axis: r.vec3()?,
        z_axis: r.vec3()?,
    })
}

fn write_vec2_slice(w: &mut BinWriter, pts: &[DVec2]) {
    w.u32(pts.len() as u32);
    for &p in pts {
        w.vec2(p);
    }
}

fn read_vec2_vec(r: &mut BinReader<'_>) -> Result<Vec<DVec2>, String> {
    let n = r.u32()? as usize;
    let mut out = Vec::with_capacity(n.min(4096));
    for _ in 0..n {
        out.push(r.vec2()?);
    }
    Ok(out)
}

fn write_sketch_profiles(w: &mut BinWriter, profiles: &[SketchProfile]) {
    w.u32(profiles.len() as u32);
    for p in profiles {
        write_vec2_slice(w, &p.outer);
        w.u32(p.holes.len() as u32);
        for h in &p.holes {
            write_vec2_slice(w, h);
        }
    }
}

fn read_sketch_profiles(r: &mut BinReader<'_>) -> Result<Vec<SketchProfile>, String> {
    let n = r.u32()? as usize;
    let mut out = Vec::with_capacity(n.min(128));
    for _ in 0..n {
        let outer = read_vec2_vec(r)?;
        let hn = r.u32()? as usize;
        let mut holes = Vec::with_capacity(hn.min(128));
        for _ in 0..hn {
            holes.push(read_vec2_vec(r)?);
        }
        out.push(SketchProfile { outer, holes });
    }
    Ok(out)
}

fn write_opt_sketch_snapshot(w: &mut BinWriter, snap: Option<&SketchSnapshot>) {
    let Some(s) = snap else {
        w.bool(false);
        return;
    };
    w.bool(true);
    let sk = &s.sketch;
    w.u32(sk.points.len() as u32);
    for p in &sk.points {
        w.vec2(p.pos);
        w.bool(p.fixed);
    }
    w.u32(sk.lines.len() as u32);
    for l in &sk.lines {
        w.u32(l.start.0 as u32);
        w.u32(l.end.0 as u32);
        w.bool(l.construction);
    }
    w.u32(sk.circles.len() as u32);
    for c in &sk.circles {
        w.u32(c.center.0 as u32);
        w.f64(c.radius);
        w.bool(c.radius_fixed);
        w.bool(c.construction);
    }
    w.u32(sk.arcs.len() as u32);
    for a in &sk.arcs {
        w.u32(a.center.0 as u32);
        w.u32(a.start.0 as u32);
        w.u32(a.end.0 as u32);
        w.bool(a.ccw);
    }
    w.u32(sk.constraints.len() as u32);
    for &c in &sk.constraints {
        match c {
            Constraint2D::FixPoint { pt, target } => {
                w.u8(1);
                w.u32(pt.0 as u32);
                w.vec2(target);
            }
            Constraint2D::Coincident { a, b } => {
                w.u8(2);
                w.u32(a.0 as u32);
                w.u32(b.0 as u32);
            }
            Constraint2D::Horizontal { line } => {
                w.u8(3);
                w.u32(line.0 as u32);
            }
            Constraint2D::Vertical { line } => {
                w.u8(4);
                w.u32(line.0 as u32);
            }
            Constraint2D::Distance { a, b, dist } => {
                w.u8(5);
                w.u32(a.0 as u32);
                w.u32(b.0 as u32);
                w.f64(dist);
            }
            Constraint2D::HorizontalDistance { a, b, dx } => {
                w.u8(6);
                w.u32(a.0 as u32);
                w.u32(b.0 as u32);
                w.f64(dx);
            }
            Constraint2D::VerticalDistance { a, b, dy } => {
                w.u8(7);
                w.u32(a.0 as u32);
                w.u32(b.0 as u32);
                w.f64(dy);
            }
            Constraint2D::Parallel { l1, l2 } => {
                w.u8(8);
                w.u32(l1.0 as u32);
                w.u32(l2.0 as u32);
            }
            Constraint2D::Perpendicular { l1, l2 } => {
                w.u8(9);
                w.u32(l1.0 as u32);
                w.u32(l2.0 as u32);
            }
            Constraint2D::Angle { l1, l2, radians } => {
                w.u8(10);
                w.u32(l1.0 as u32);
                w.u32(l2.0 as u32);
                w.f64(radians);
            }
            Constraint2D::EqualLength { l1, l2 } => {
                w.u8(11);
                w.u32(l1.0 as u32);
                w.u32(l2.0 as u32);
            }
            Constraint2D::Radius { circle, radius } => {
                w.u8(12);
                w.u32(circle.0 as u32);
                w.f64(radius);
            }
            Constraint2D::TangentLineCircle { line, circle } => {
                w.u8(13);
                w.u32(line.0 as u32);
                w.u32(circle.0 as u32);
            }
            Constraint2D::PointOnCircle { pt, circle } => {
                w.u8(14);
                w.u32(pt.0 as u32);
                w.u32(circle.0 as u32);
            }
            Constraint2D::Symmetric { a, b, axis } => {
                w.u8(15);
                w.u32(a.0 as u32);
                w.u32(b.0 as u32);
                w.u32(axis.0 as u32);
            }
        }
    }
    w.u32(s.dim_exprs.len() as u32);
    for (&ci, expr) in &s.dim_exprs {
        w.u32(ci as u32);
        w.str(expr);
    }
    w.usize_slice(&s.projected_lines);
    w.usize_slice(&s.projected_circles);
}

fn read_opt_sketch_snapshot(r: &mut BinReader<'_>) -> Result<Option<SketchSnapshot>, String> {
    if !r.bool()? {
        return Ok(None);
    }
    let mut sk = Sketch2D::new();
    let pn = r.u32()? as usize;
    sk.points.reserve(pn.min(4096));
    for _ in 0..pn {
        sk.points.push(Point2 {
            pos: r.vec2()?,
            fixed: r.bool()?,
        });
    }
    let ln = r.u32()? as usize;
    sk.lines.reserve(ln.min(4096));
    for _ in 0..ln {
        sk.lines.push(Line2 {
            start: Point2Id(r.u32()? as usize),
            end: Point2Id(r.u32()? as usize),
            construction: r.bool()?,
        });
    }
    let cn = r.u32()? as usize;
    sk.circles.reserve(cn.min(1024));
    for _ in 0..cn {
        sk.circles.push(Circle2 {
            center: Point2Id(r.u32()? as usize),
            radius: r.f64()?,
            radius_fixed: r.bool()?,
            construction: r.bool()?,
        });
    }
    let an = r.u32()? as usize;
    sk.arcs.reserve(an.min(1024));
    for _ in 0..an {
        sk.arcs.push(Arc2 {
            center: Point2Id(r.u32()? as usize),
            start: Point2Id(r.u32()? as usize),
            end: Point2Id(r.u32()? as usize),
            ccw: r.bool()?,
        });
    }
    let kn = r.u32()? as usize;
    sk.constraints.reserve(kn.min(4096));
    for _ in 0..kn {
        let c = match r.u8()? {
            1 => Constraint2D::FixPoint {
                pt: Point2Id(r.u32()? as usize),
                target: r.vec2()?,
            },
            2 => Constraint2D::Coincident {
                a: Point2Id(r.u32()? as usize),
                b: Point2Id(r.u32()? as usize),
            },
            3 => Constraint2D::Horizontal {
                line: Line2Id(r.u32()? as usize),
            },
            4 => Constraint2D::Vertical {
                line: Line2Id(r.u32()? as usize),
            },
            5 => Constraint2D::Distance {
                a: Point2Id(r.u32()? as usize),
                b: Point2Id(r.u32()? as usize),
                dist: r.f64()?,
            },
            6 => Constraint2D::HorizontalDistance {
                a: Point2Id(r.u32()? as usize),
                b: Point2Id(r.u32()? as usize),
                dx: r.f64()?,
            },
            7 => Constraint2D::VerticalDistance {
                a: Point2Id(r.u32()? as usize),
                b: Point2Id(r.u32()? as usize),
                dy: r.f64()?,
            },
            8 => Constraint2D::Parallel {
                l1: Line2Id(r.u32()? as usize),
                l2: Line2Id(r.u32()? as usize),
            },
            9 => Constraint2D::Perpendicular {
                l1: Line2Id(r.u32()? as usize),
                l2: Line2Id(r.u32()? as usize),
            },
            10 => Constraint2D::Angle {
                l1: Line2Id(r.u32()? as usize),
                l2: Line2Id(r.u32()? as usize),
                radians: r.f64()?,
            },
            11 => Constraint2D::EqualLength {
                l1: Line2Id(r.u32()? as usize),
                l2: Line2Id(r.u32()? as usize),
            },
            12 => Constraint2D::Radius {
                circle: Circle2Id(r.u32()? as usize),
                radius: r.f64()?,
            },
            13 => Constraint2D::TangentLineCircle {
                line: Line2Id(r.u32()? as usize),
                circle: Circle2Id(r.u32()? as usize),
            },
            14 => Constraint2D::PointOnCircle {
                pt: Point2Id(r.u32()? as usize),
                circle: Circle2Id(r.u32()? as usize),
            },
            15 => Constraint2D::Symmetric {
                a: Point2Id(r.u32()? as usize),
                b: Point2Id(r.u32()? as usize),
                axis: Line2Id(r.u32()? as usize),
            },
            other => return Err(format!("Unknown sketch constraint tag {other} in .aetherproj")),
        };
        sk.constraints.push(c);
    }
    let dn = r.u32()? as usize;
    let mut dim_exprs = BTreeMap::new();
    for _ in 0..dn {
        let ci = r.u32()? as usize;
        let expr = r.str()?;
        dim_exprs.insert(ci, expr);
    }
    let projected_lines = r.usize_vec()?;
    let projected_circles = r.usize_vec()?;
    Ok(Some(SketchSnapshot {
        sketch: sk,
        dim_exprs,
        projected_lines,
        projected_circles,
    }))
}

fn write_mesh(w: &mut BinWriter, pos: &[DVec3], nrm: &[DVec3], tris: &[[u32; 3]]) {
    w.u32(pos.len() as u32);
    for &p in pos {
        w.vec3(p);
    }
    w.u32(nrm.len() as u32);
    for &n in nrm {
        w.vec3(n);
    }
    w.u32(tris.len() as u32);
    for &[a, b, c] in tris {
        w.u32(a);
        w.u32(b);
        w.u32(c);
    }
}

type DecodedMesh = (Vec<DVec3>, Vec<DVec3>, Vec<[u32; 3]>);

fn read_mesh(r: &mut BinReader<'_>) -> Result<DecodedMesh, String> {
    let pc = r.u32()? as usize;
    let mut pos = Vec::with_capacity(pc);
    for _ in 0..pc {
        pos.push(r.vec3()?);
    }
    let nc = r.u32()? as usize;
    let mut nrm = Vec::with_capacity(nc);
    for _ in 0..nc {
        nrm.push(r.vec3()?);
    }
    let tc = r.u32()? as usize;
    let mut tris = Vec::with_capacity(tc);
    for _ in 0..tc {
        tris.push([r.u32()?, r.u32()?, r.u32()?]);
    }
    Ok((pos, nrm, tris))
}

struct BinWriter {
    buf: Vec<u8>,
}

impl BinWriter {
    fn new() -> Self {
        Self {
            buf: Vec::with_capacity(4096),
        }
    }
    fn u8(&mut self, v: u8) {
        self.buf.push(v);
    }
    fn bool(&mut self, v: bool) {
        self.u8(u8::from(v));
    }
    fn u32(&mut self, v: u32) {
        self.buf.extend_from_slice(&v.to_le_bytes());
    }
    fn u64(&mut self, v: u64) {
        self.buf.extend_from_slice(&v.to_le_bytes());
    }
    fn f32(&mut self, v: f32) {
        self.buf.extend_from_slice(&v.to_le_bytes());
    }
    fn f64(&mut self, v: f64) {
        self.buf.extend_from_slice(&v.to_le_bytes());
    }
    fn vec2(&mut self, v: DVec2) {
        self.f64(v.x);
        self.f64(v.y);
    }
    fn vec3(&mut self, v: DVec3) {
        self.f64(v.x);
        self.f64(v.y);
        self.f64(v.z);
    }
    fn bytes(&mut self, s: &[u8]) {
        self.buf.extend_from_slice(s);
    }
    fn blob(&mut self, s: &[u8]) {
        self.u32(s.len() as u32);
        self.buf.extend_from_slice(s);
    }
    fn str(&mut self, s: &str) {
        self.blob(s.as_bytes());
    }
    fn opt_str(&mut self, s: Option<&str>) {
        if let Some(t) = s {
            self.bool(true);
            self.str(t);
        } else {
            self.bool(false);
        }
    }
    fn f64_slice(&mut self, vals: &[f64]) {
        self.u32(vals.len() as u32);
        for &v in vals {
            self.f64(v);
        }
    }
    fn usize_slice(&mut self, vals: &[usize]) {
        self.u32(vals.len() as u32);
        for &v in vals {
            self.u32(v as u32);
        }
    }
    fn u64_slice(&mut self, vals: &[u64]) {
        self.u32(vals.len() as u32);
        for &v in vals {
            self.u64(v);
        }
    }
}

struct BinReader<'a> {
    buf: &'a [u8],
    pos: usize,
}

impl<'a> BinReader<'a> {
    fn new(buf: &'a [u8]) -> Self {
        Self { buf, pos: 0 }
    }
    fn bytes(&mut self, n: usize) -> Result<&'a [u8], String> {
        let end = self
            .pos
            .checked_add(n)
            .ok_or_else(|| "Buffer offset overflow".to_string())?;
        if end > self.buf.len() {
            return Err("Unexpected EOF in .aetherproj archive".into());
        }
        let s = &self.buf[self.pos..end];
        self.pos = end;
        Ok(s)
    }
    fn u8(&mut self) -> Result<u8, String> {
        Ok(self.bytes(1)?[0])
    }
    fn bool(&mut self) -> Result<bool, String> {
        Ok(self.u8()? != 0)
    }
    fn u32(&mut self) -> Result<u32, String> {
        let b: [u8; 4] = self.bytes(4)?.try_into().map_err(|_| "EOF".to_string())?;
        Ok(u32::from_le_bytes(b))
    }
    fn u64(&mut self) -> Result<u64, String> {
        let b: [u8; 8] = self.bytes(8)?.try_into().map_err(|_| "EOF".to_string())?;
        Ok(u64::from_le_bytes(b))
    }
    fn f32(&mut self) -> Result<f32, String> {
        let b: [u8; 4] = self.bytes(4)?.try_into().map_err(|_| "EOF".to_string())?;
        Ok(f32::from_le_bytes(b))
    }
    fn f64(&mut self) -> Result<f64, String> {
        let b: [u8; 8] = self.bytes(8)?.try_into().map_err(|_| "EOF".to_string())?;
        Ok(f64::from_le_bytes(b))
    }
    fn vec2(&mut self) -> Result<DVec2, String> {
        Ok(DVec2::new(self.f64()?, self.f64()?))
    }
    fn vec3(&mut self) -> Result<DVec3, String> {
        Ok(DVec3::new(self.f64()?, self.f64()?, self.f64()?))
    }
    fn blob(&mut self) -> Result<&'a [u8], String> {
        let n = self.u32()? as usize;
        self.bytes(n)
    }
    fn str(&mut self) -> Result<String, String> {
        let b = self.blob()?;
        String::from_utf8(b.to_vec()).map_err(|_| "Invalid UTF-8 in .aetherproj".into())
    }
    fn opt_str(&mut self) -> Result<Option<String>, String> {
        if self.bool()? {
            Ok(Some(self.str()?))
        } else {
            Ok(None)
        }
    }
    fn f64_vec(&mut self) -> Result<Vec<f64>, String> {
        let n = self.u32()? as usize;
        let mut out = Vec::with_capacity(n.min(4096));
        for _ in 0..n {
            out.push(self.f64()?);
        }
        Ok(out)
    }
    fn usize_vec(&mut self) -> Result<Vec<usize>, String> {
        let n = self.u32()? as usize;
        let mut out = Vec::with_capacity(n.min(4096));
        for _ in 0..n {
            out.push(self.u32()? as usize);
        }
        Ok(out)
    }
    fn u64_vec(&mut self) -> Result<Vec<u64>, String> {
        let n = self.u32()? as usize;
        let mut out = Vec::with_capacity(n.min(4096));
        for _ in 0..n {
            out.push(self.u64()?);
        }
        Ok(out)
    }
}

fn crc32_ieee(data: &[u8]) -> u32 {
    let mut crc = 0xFFFF_FFFF_u32;
    for &b in data {
        crc ^= u32::from(b);
        for _ in 0..8 {
            let mask = (crc & 1).wrapping_neg();
            crc = (crc >> 1) ^ (0xEDB8_8320 & mask);
        }
    }
    !crc
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn aetherproj_v1_archive_decodes_cleanly_with_empty_feature_tree() {
        let mut w = BinWriter::new();
        w.bytes(MAGIC);
        w.u32(VERSION_V1);
        // Camera (yaw, pitch, dist, target, ortho)
        w.f64(0.8);
        w.f64(0.5);
        w.f64(12.0);
        w.vec3(DVec3::ZERO);
        w.bool(false);
        // 0 named views, 1 formula row, 0 bodies
        w.u32(0);
        w.u32(1);
        w.str("base_w");
        w.str("42");
        w.u32(0);
        let crc = crc32_ieee(&w.buf);
        w.u32(crc);

        let loaded = decode_project_bytes(&w.buf).expect("v1 archive must decode cleanly");
        assert!(loaded.bodies.is_empty());
        assert!(loaded.features.is_empty());
        assert!(loaded.feature_seed_bodies.is_empty());
        assert_eq!(loaded.rollback_limit, None);
        assert_eq!(loaded.formulas.len(), 1);
        assert_eq!(loaded.formulas[0].name, "base_w");
        assert_eq!(loaded.formulas[0].expr, "42");
    }
}
