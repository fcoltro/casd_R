//! State of the workbenches and what they draw in the view: formulas, measuring and mesh tools,
//! continuity of surfaces, and the section plane.

use std::collections::HashMap;

use eframe::egui::Color32;
use kernel_class_a::{
    Continuity, DetailedSeamReport, detect_closest_surface_seam, measure_parametric_seam,
};
use kernel_geom::{
    EdgeSide, NurbsSurface, ParametricSurface, constrained_delaunay_2d, tessellate_faces,
};
use kernel_math::{DVec2, DVec3};
use kernel_mesh::{
    DistanceQueryResult, MassProperties, MeshDiagnostics, SectionSlice, compute_mass_properties,
    inspect_mesh, min_triangle_angle_deg, remesh_isotropic, repair_mesh, section_slice_mesh,
    shortest_distance_meshes, simplify_mesh_qem,
};

use crate::camera::MAT4_IDENTITY;
use crate::document::{BodyKind, SceneBody, StudioDoc};
use crate::formula::ParamSheet;
use crate::theme::{ACCENT, GREEN, VIOLET};
use crate::viewport::{DynamicColorTri, DynamicLineBatch, DynamicPointBatch};

/// Active high-level CAD desktop workbench.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum ActiveWorkbench {
    #[default]
    Modeling,
    Inspect,
}

impl ActiveWorkbench {
    pub const ALL: [Self; 2] = [Self::Modeling, Self::Inspect];

    pub fn label(self) -> &'static str {
        match self {
            Self::Modeling => "Model",
            Self::Inspect => "Inspect",
        }
    }

    pub fn title(self) -> &'static str {
        match self {
            Self::Modeling => "Curves & Surfaces",
            Self::Inspect => "Inspect & Mesh",
        }
    }

    pub fn accent(self) -> Color32 {
        match self {
            Self::Modeling => ACCENT,
            Self::Inspect => GREEN,
        }
    }

    pub fn shortcut(self) -> &'static str {
        match self {
            Self::Modeling => "Alt+1",
            Self::Inspect => "Alt+2",
        }
    }
}

/// Display unit system shown in the desktop menu bar and status bar.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum LengthUnit {
    #[default]
    Mm,
    Cm,
    M,
    Inch,
}

impl LengthUnit {
    pub const ALL: [Self; 4] = [Self::Mm, Self::Cm, Self::M, Self::Inch];

    pub fn suffix(self) -> &'static str {
        match self {
            Self::Mm => "mm",
            Self::Cm => "cm",
            Self::M => "m",
            Self::Inch => "in",
        }
    }

    pub fn factor(self) -> f64 {
        match self {
            Self::Mm => 1.0,
            Self::Cm => 0.1,
            Self::M => 0.001,
            Self::Inch => 1.0 / 25.4,
        }
    }
}

/// One row in the interactive `fx` Symbolic Formula Sheet (`ParamSheet`).
#[derive(Debug, Clone)]
pub struct FormulaRow {
    pub name: String,
    pub expr: String,
}

/// Live symbolic equation table powered by `ParamSheet`.
#[derive(Debug, Clone)]
pub struct FormulaSheetState {
    pub open: bool,
    pub rows: Vec<FormulaRow>,
    pub evaluated: HashMap<String, f64>,
    pub error: Option<String>,
    pub new_name: String,
    pub new_expr: String,
}

impl Default for FormulaSheetState {
    fn default() -> Self {
        let mut s = Self {
            open: false,
            rows: vec![
                FormulaRow {
                    name: "base_w".into(),
                    expr: "40".into(),
                },
                FormulaRow {
                    name: "base_d".into(),
                    expr: "25".into(),
                },
                FormulaRow {
                    name: "wall_t".into(),
                    expr: "2.0".into(),
                },
                FormulaRow {
                    name: "flange_h".into(),
                    expr: "base_w * sin(rad(30))".into(),
                },
                FormulaRow {
                    name: "bolt_r".into(),
                    expr: "min(wall_t * 1.5, 4.0)".into(),
                },
                FormulaRow {
                    name: "total_span".into(),
                    expr: "base_w + 2 * flange_h".into(),
                },
            ],
            evaluated: HashMap::new(),
            error: None,
            new_name: String::new(),
            new_expr: String::new(),
        };
        s.recompute();
        s
    }
}

impl FormulaSheetState {
    pub fn recompute(&mut self) {
        let mut sheet = ParamSheet::new();
        for row in &self.rows {
            let name = row.name.trim();
            let expr = row.expr.trim();
            if name.is_empty() || expr.is_empty() {
                continue;
            }
            if let Ok(v) = expr.parse::<f64>() {
                sheet.set_value(name, v);
            } else {
                sheet.set_formula(name, expr);
            }
        }
        match sheet.evaluate_all() {
            Ok(vals) => {
                self.evaluated = vals;
                self.error = None;
            }
            Err(e) => {
                self.error = Some(e.to_string());
            }
        }
    }

    /// Evaluates an arbitrary algebraic expression (`=base_w * 0.5`, `wall_t + 1.5`, etc.)
    /// against all current `ParamSheet` variables.
    pub fn eval_expr(&self, expr: &str) -> Result<f64, String> {
        let cleaned = expr.trim().trim_start_matches('=').trim();
        if cleaned.is_empty() {
            return Err("Empty expression".into());
        }
        if let Ok(v) = cleaned.parse::<f64>() {
            return Ok(v);
        }
        let mut sheet = ParamSheet::new();
        for row in &self.rows {
            let name = row.name.trim();
            let ex = row.expr.trim();
            if name.is_empty() || ex.is_empty() {
                continue;
            }
            if let Ok(v) = ex.parse::<f64>() {
                sheet.set_value(name, v);
            } else {
                sheet.set_formula(name, ex);
            }
        }
        sheet.set_formula("__eval_tmp", cleaned);
        let vals = sheet.evaluate_all().map_err(|e| e.to_string())?;
        vals.get("__eval_tmp")
            .copied()
            .filter(|v| v.is_finite())
            .ok_or_else(|| "Expression did not evaluate to a finite number".into())
    }
}

/// Metadata for the floating 3D Engineering Color-Bar Legend (Mold Draft or Curvature Map).
#[derive(Debug, Clone)]
pub struct ContourLegendInfo {
    pub title: String,
    pub unit_label: String,
    pub min_val: f64,
    pub max_val: f64,
    pub is_draft: bool,
    pub draft_min_deg: f32,
    pub badge: Option<(String, Color32)>,
}

/// Interactive Inspect, Moldability, Defeaturing & Mesh Processing workbench state.
#[derive(Debug, Clone)]
pub struct InspectState {
    pub density: f64,
    pub mass_props: Option<MassProperties>,
    pub show_principal_axes: bool,
    pub distance_res: Option<DistanceQueryResult>,
    pub section_z: f64,
    pub section_slice: Option<SectionSlice>,
    pub min_draft_deg: f64,
    pub qem_keep_ratio: f64,
    pub remesh_target_edge: f64,
    pub mesh_diag: Option<MeshDiagnostics>,
    pub min_angle_deg: Option<f64>,
    pub last_summary: String,
}

impl Default for InspectState {
    fn default() -> Self {
        Self {
            density: 7.85,
            mass_props: None,
            show_principal_axes: true,
            distance_res: None,
            section_z: 1.0,
            section_slice: None,
            min_draft_deg: 2.0,
            qem_keep_ratio: 0.35,
            remesh_target_edge: 0.75,
            mesh_diag: None,
            min_angle_deg: None,
            last_summary:
                "Select 1 body to inspect its mass and mesh, or 2 bodies to Measure Distance".into(),
        }
    }
}

impl InspectState {
    pub fn compute_mass(&mut self, body: &SceneBody) -> String {
        let mp =
            compute_mass_properties(&body.cache.positions, &body.cache.triangles, self.density);
        let msg = format!(
            "Mass {:.2} · Vol {:.3} · Area {:.2} · CoM ({:.2}, {:.2}, {:.2})",
            mp.mass, mp.volume, mp.surface_area, mp.centroid.x, mp.centroid.y, mp.centroid.z
        );
        self.mass_props = Some(mp);
        self.last_summary = msg.clone();
        msg
    }

    pub fn measure_between(&mut self, a: &SceneBody, b: &SceneBody) -> Result<String, String> {
        let res = shortest_distance_meshes(
            &a.cache.positions,
            &a.cache.triangles,
            &b.cache.positions,
            &b.cache.triangles,
        )
        .ok_or_else(|| "Selected bodies have no triangles to measure".to_string())?;
        let msg = format!(
            "Shortest distance '{}' ↔ '{}' = {:.4}",
            a.name, b.name, res.distance
        );
        self.distance_res = Some(res);
        self.last_summary = msg.clone();
        Ok(msg)
    }

    pub fn compute_section(&mut self, body: &SceneBody) -> String {
        let slice = section_slice_mesh(
            &body.cache.positions,
            &body.cache.triangles,
            DVec3::new(0.0, 0.0, self.section_z),
            DVec3::Z,
        );
        let msg = format!(
            "Section Z={:.2}: {} loops · area={:.3}",
            self.section_z,
            slice.loops_3d.len(),
            slice.total_area
        );
        self.section_slice = Some(slice);
        self.last_summary = msg.clone();
        msg
    }

    pub fn inspect_mesh_quality(&mut self, body: &SceneBody) -> String {
        let diag = inspect_mesh(&body.cache.positions, &body.cache.triangles);
        let ang = min_triangle_angle_deg(&body.cache.positions, &body.cache.triangles);
        let msg = format!(
            "Mesh: {} tris · {} · open={} · min_ang={:.1}°",
            diag.triangle_count,
            if diag.is_watertight_manifold {
                "Watertight"
            } else {
                "Open/Non-Manifold"
            },
            diag.open_boundary_edges,
            ang
        );
        self.mesh_diag = Some(diag);
        self.min_angle_deg = Some(ang);
        self.last_summary = msg.clone();
        msg
    }

    pub fn run_qem_decimate(&mut self, doc: &mut StudioDoc, id: u64) -> Result<String, String> {
        let body = doc
            .bodies
            .iter()
            .find(|b| b.id == id)
            .ok_or_else(|| "Select a body to decimate".to_string())?;
        let (wp, wt, _) = repair_mesh(&body.cache.positions, &body.cache.triangles, 1e-5);
        let target = ((wt.len() as f64) * self.qem_keep_ratio.clamp(0.10, 0.90)).round() as usize;
        let (qp, qt) = simplify_mesh_qem(&wp, &wt, target.max(12));
        let msg = format!("QEM Decimated {} → {} triangles", wt.len(), qt.len());
        doc.replace_body_mesh(id, qp, Vec::new(), qt, "QEM Decimated Mesh", msg.clone())?;
        self.last_summary = msg.clone();
        Ok(msg)
    }

    pub fn run_isotropic_remesh(&mut self, doc: &mut StudioDoc, id: u64) -> Result<String, String> {
        let body = doc
            .bodies
            .iter()
            .find(|b| b.id == id)
            .ok_or_else(|| "Select a body to remesh".to_string())?;
        let (wp, wt, _) = repair_mesh(&body.cache.positions, &body.cache.triangles, 1e-5);
        let (rp, rt) = remesh_isotropic(&wp, &wt, self.remesh_target_edge.clamp(0.15, 4.0), 2);
        let ang = min_triangle_angle_deg(&rp, &rt);
        let msg = format!(
            "Isotropic Remesh: {} → {} tris (min angle {:.1}°)",
            wt.len(),
            rt.len(),
            ang
        );
        doc.replace_body_mesh(id, rp, Vec::new(), rt, "Botsch-Kobbelt Remesh", msg.clone())?;
        self.min_angle_deg = Some(ang);
        self.last_summary = msg.clone();
        Ok(msg)
    }

    pub fn run_mesh_repair(&mut self, doc: &mut StudioDoc, id: u64) -> Result<String, String> {
        let body = doc
            .bodies
            .iter()
            .find(|b| b.id == id)
            .ok_or_else(|| "Select a body to repair".to_string())?;
        let (rp, rt, diag) = repair_mesh(&body.cache.positions, &body.cache.triangles, 1e-5);
        let msg = format!(
            "Repaired Mesh: {} tris · watertight={} · open={}",
            rt.len(),
            diag.is_watertight_manifold,
            diag.open_boundary_edges
        );
        doc.replace_body_mesh(
            id,
            rp,
            Vec::new(),
            rt,
            "Watertight Repaired Mesh",
            msg.clone(),
        )?;
        self.mesh_diag = Some(diag);
        self.last_summary = msg.clone();
        Ok(msg)
    }
}

/// Which seam continuity deviation metric is plotted by the 3D seam deviation comb.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum SeamCombMetric {
    PositionGap,
    TangentAngle,
    #[default]
    CurvatureJump,
    G3Rate,
}

impl SeamCombMetric {
    pub const ALL: [Self; 4] = [
        Self::PositionGap,
        Self::TangentAngle,
        Self::CurvatureJump,
        Self::G3Rate,
    ];

    pub fn label(self) -> &'static str {
        match self {
            Self::PositionGap => "G0 Gap",
            Self::TangentAngle => "G1 Angle",
            Self::CurvatureJump => "G2 Δκ_n",
            Self::G3Rate => "G3 Δdκ/ds",
        }
    }
}

/// One analyzed parametric surface-to-surface seam in the 3D scene.
#[derive(Debug, Clone)]
pub struct AnalyzedSeam {
    pub label: String,
    pub body_a: u64,
    pub body_b: u64,
    pub report: DetailedSeamReport,
}

/// Stateful Class-A Surfacing & Continuity Diagnostics cockpit (Milestone 10).
#[derive(Debug, Clone)]
pub struct ClassADiagState {
    /// GPU Zebra Stripes band frequency (`4..=48`).
    pub zebra_freq: f32,
    /// GPU Zebra Stripes / Isophote orientation angle in degrees (`0..=180`).
    pub zebra_angle_deg: f32,
    /// Smoothly sweep Zebra/Isophote reflection axis to highlight subtle continuity kinks.
    pub zebra_animate: bool,
    /// GPU Isophote contour frequency (`4..=36`).
    pub isophote_freq: f32,
    /// GPU Gaussian / Mean / Max-Principal curvature shader gain (`0.15..=6.0`).
    pub curv_gain: f32,
    /// Target continuity pass/fail threshold used to color 3D seam overlays (`G0..=G3`).
    pub target_level: Continuity,
    /// Display 3D seam continuity curves, deviation combs, and worst-station pins.
    pub show_seam_overlay: bool,
    /// Display parametric U/V iso-curve grids on Class-A & NURBS surface sheets.
    pub show_iso_grid: bool,
    /// Number of interior iso-curves per parametric direction (`3..=12`).
    pub iso_divisions: usize,
    /// Visual scale multiplier for 3D seam deviation comb needles (`0.2..=5.0`).
    pub comb_scale: f32,
    /// Metric displayed by 3D seam deviation comb spikes.
    pub comb_metric: SeamCombMetric,
    /// Target continuity for interactive Patch Match operations.
    pub match_continuity: Continuity,
    /// Optional explicit G1 tangent scale `β₁` (`0.0` = automatic speed match).
    pub match_beta1: f64,
    /// G2 cross-boundary shape parameter `β₂`.
    pub match_beta2: f64,
    /// G3 cross-boundary shape parameter `β₃`.
    pub match_beta3: f64,
    /// Fair unconstrained interior CVs during Patch Match.
    pub match_fair_interior: bool,
    /// Lock opposite boundary edge during Patch Match interior fairing.
    pub match_lock_opposite: bool,
    /// Boundary rows locked during standalone Thin-Plate Variational Fairing (`0=Free..4=G3`).
    pub fair_lock_rows: usize,
    /// Cross-tangent ribbon scaling factor for Multi-Sided xNURBS edits (`0.25..=2.5`).
    pub ms_tangent_scale: f64,
    /// Live per-station analyzed surface seams.
    pub seam_reports: Vec<AnalyzedSeam>,
    /// Human-readable diagnostic summary.
    pub last_summary: String,
}

impl Default for ClassADiagState {
    fn default() -> Self {
        Self {
            zebra_freq: 16.0,
            zebra_angle_deg: 0.0,
            zebra_animate: false,
            isophote_freq: 14.0,
            curv_gain: 1.0,
            target_level: Continuity::G2,
            show_seam_overlay: true,
            show_iso_grid: false,
            iso_divisions: 6,
            comb_scale: 1.0,
            comb_metric: SeamCombMetric::CurvatureJump,
            match_continuity: Continuity::G2,
            match_beta1: 0.0,
            match_beta2: 0.0,
            match_beta3: 0.0,
            match_fair_interior: true,
            match_lock_opposite: true,
            fair_lock_rows: 3,
            ms_tangent_scale: 1.0,
            seam_reports: Vec::new(),
            last_summary:
                "Select a Class-A/NURBS pair and click 'Analyze Seams' for live G0–G3 diagnostics."
                    .into(),
        }
    }
}

/// The surfaces of a body, without those of meshes.
fn body_surfaces(body: &SceneBody) -> Vec<NurbsSurface> {
    body.kind.faces().into_iter().map(|f| f.surface).collect()
}

impl ClassADiagState {
    /// Returns the live Zebra / Isophote reflection angle in degrees (animated when enabled).
    pub fn effective_zebra_angle(&self, elapsed_sec: f32) -> f32 {
        if self.zebra_animate {
            (self.zebra_angle_deg + elapsed_sec * 36.0).rem_euclid(180.0)
        } else {
            self.zebra_angle_deg
        }
    }

    pub fn clear_seams(&mut self) {
        self.seam_reports.clear();
        self.last_summary = "Cleared Class-A seam continuity overlays.".into();
    }

    /// Analyzes G0/G1/G2/G3 boundary continuity on the selected multi-patch surface body,
    /// across two selected surface bodies, or across the first surface pair in the scene.
    pub fn analyze_selection(
        &mut self,
        doc: &StudioDoc,
        selected_ids: &[u64],
    ) -> Result<String, String> {
        let mut results: Vec<AnalyzedSeam> = Vec::new();

        let sel_surf_bodies: Vec<&SceneBody> = selected_ids
            .iter()
            .filter_map(|&id| doc.bodies.iter().find(|b| b.id == id))
            .filter(|b| !body_surfaces(b).is_empty())
            .collect();

        if sel_surf_bodies.len() >= 2 {
            let ba = sel_surf_bodies[0];
            let bb = sel_surf_bodies[1];
            let sa = body_surfaces(ba);
            let sb = body_surfaces(bb);
            let mut best = (
                0usize,
                0usize,
                EdgeSide::U1,
                EdgeSide::U0,
                false,
                f64::INFINITY,
            );
            for (i, pa) in sa.iter().enumerate() {
                for (j, pb) in sb.iter().enumerate() {
                    let (ea, eb, flip, gap) = detect_closest_surface_seam(pa, pb);
                    if gap < best.5 {
                        best = (i, j, ea, eb, flip, gap);
                    }
                }
            }
            let (i, j, ea, eb, flip, _) = best;
            let report = measure_parametric_seam(&sa[i], ea, &sb[j], eb, flip, 36);
            results.push(AnalyzedSeam {
                label: format!("{} ({ea:?}) ↔ {} ({eb:?})", ba.name, bb.name),
                body_a: ba.id,
                body_b: bb.id,
                report,
            });
        } else if let Some(&body) = sel_surf_bodies.first() {
            let surfs = body_surfaces(body);
            if surfs.len() >= 2 {
                for k in 0..(surfs.len() - 1) {
                    let (ea, eb, flip, _) = detect_closest_surface_seam(&surfs[k], &surfs[k + 1]);
                    let report =
                        measure_parametric_seam(&surfs[k], ea, &surfs[k + 1], eb, flip, 36);
                    results.push(AnalyzedSeam {
                        label: format!("{} P{k}({ea:?}) ↔ P{}({eb:?})", body.name, k + 1),
                        body_a: body.id,
                        body_b: body.id,
                        report,
                    });
                }
            } else {
                let mut best_other: Option<(&SceneBody, EdgeSide, EdgeSide, bool, usize, f64)> =
                    None;
                for other in &doc.bodies {
                    if other.id == body.id || !other.in_scene() {
                        continue;
                    }
                    let os = body_surfaces(other);
                    for (j, pb) in os.iter().enumerate() {
                        let (ea, eb, flip, gap) = detect_closest_surface_seam(&surfs[0], pb);
                        if best_other.as_ref().is_none_or(|b| gap < b.5) {
                            best_other = Some((other, ea, eb, flip, j, gap));
                        }
                    }
                }
                if let Some((other, ea, eb, flip, j, _)) = best_other {
                    let os = body_surfaces(other);
                    let report = measure_parametric_seam(&surfs[0], ea, &os[j], eb, flip, 36);
                    results.push(AnalyzedSeam {
                        label: format!("{} ({ea:?}) ↔ {} ({eb:?})", body.name, other.name),
                        body_a: body.id,
                        body_b: other.id,
                        report,
                    });
                }
            }
        } else {
            let surf_bodies: Vec<&SceneBody> = doc
                .bodies
                .iter()
                .filter(|b| b.in_scene() && !body_surfaces(b).is_empty())
                .collect();
            if let Some(&multi) = surf_bodies.iter().find(|b| body_surfaces(b).len() >= 2) {
                let surfs = body_surfaces(multi);
                for k in 0..(surfs.len() - 1) {
                    let (ea, eb, flip, _) = detect_closest_surface_seam(&surfs[k], &surfs[k + 1]);
                    let report =
                        measure_parametric_seam(&surfs[k], ea, &surfs[k + 1], eb, flip, 36);
                    results.push(AnalyzedSeam {
                        label: format!("{} P{k}({ea:?}) ↔ P{}({eb:?})", multi.name, k + 1),
                        body_a: multi.id,
                        body_b: multi.id,
                        report,
                    });
                }
            } else if surf_bodies.len() >= 2 {
                let ba = surf_bodies[0];
                let bb = surf_bodies[1];
                let sa = body_surfaces(ba);
                let sb = body_surfaces(bb);
                let (ea, eb, flip, _) = detect_closest_surface_seam(&sa[0], &sb[0]);
                let report = measure_parametric_seam(&sa[0], ea, &sb[0], eb, flip, 36);
                results.push(AnalyzedSeam {
                    label: format!("{} ({ea:?}) ↔ {} ({eb:?})", ba.name, bb.name),
                    body_a: ba.id,
                    body_b: bb.id,
                    report,
                });
            }
        }

        if results.is_empty() {
            return Err("No surface seam found — create a Class-A patch pair or select 2 NURBS/Bézier sheets".into());
        }

        let worst_grade = results
            .iter()
            .map(|r| r.report.achieved_engineering_grade())
            .min()
            .flatten();
        let grade_txt = match worst_grade {
            Some(Continuity::G3) => "G3 PASS",
            Some(Continuity::G2) => "G2 PASS",
            Some(Continuity::G1) => "G1 ONLY",
            Some(Continuity::G0) => "G0 ONLY",
            None => "GAP / OPEN",
        };
        let worst_gap = results
            .iter()
            .map(|r| r.report.summary.max_position_gap)
            .fold(0.0_f64, f64::max);
        let worst_ang = results
            .iter()
            .map(|r| r.report.summary.max_normal_angle_deg)
            .fold(0.0_f64, f64::max);
        let worst_kn = results
            .iter()
            .map(|r| r.report.summary.max_normal_curvature_diff)
            .fold(0.0_f64, f64::max);

        let msg = format!(
            "Seam Check ({} seam(s), {grade_txt}): G0={worst_gap:.2e} · G1={worst_ang:.3}° · G2 Δκ={worst_kn:.2e}",
            results.len()
        );
        self.seam_reports = results;
        self.show_seam_overlay = true;
        self.last_summary = msg.clone();
        Ok(msg)
    }

    fn emit_iso_grid_for_surface<S: ParametricSurface>(
        surf: &S,
        divs: usize,
        segs: &mut Vec<[DVec3; 2]>,
    ) {
        let (u0, u1) = surf.domain_u();
        let (v0, v1) = surf.domain_v();
        let d = divs.clamp(2, 16);
        let steps = 20usize;
        for k in 0..=d {
            let f = k as f64 / d as f64;
            let u_const = u0 + f * (u1 - u0);
            let mut prev = surf.evaluate(u_const, v0).point;
            for s in 1..=steps {
                let v = v0 + (s as f64 / steps as f64) * (v1 - v0);
                let cur = surf.evaluate(u_const, v).point;
                segs.push([prev, cur]);
                prev = cur;
            }
            let v_const = v0 + f * (v1 - v0);
            let mut prev_u = surf.evaluate(u0, v_const).point;
            for s in 1..=steps {
                let u = u0 + (s as f64 / steps as f64) * (u1 - u0);
                let cur = surf.evaluate(u, v_const).point;
                segs.push([prev_u, cur]);
                prev_u = cur;
            }
        }
    }

    /// Emits live 3D seam continuity curves, deviation combs, worst-station pins, and U/V iso-grids.
    pub fn emit_3d_overlays(
        &self,
        doc: &StudioDoc,
        dyn_lines: &mut Vec<DynamicLineBatch>,
        dyn_points: &mut Vec<DynamicPointBatch>,
    ) {
        if self.show_seam_overlay {
            for seam in &self.seam_reports {
                let rep = &seam.report;
                if rep.stations.len() < 2 {
                    continue;
                }
                let meets_target = rep.meets_engineering_grade(self.target_level);
                let grade = rep.achieved_engineering_grade();
                let seam_col = if meets_target {
                    [0.14, 0.90, 0.50, 1.0]
                } else if grade.is_some_and(|g| g >= Continuity::G1) {
                    [0.98, 0.78, 0.16, 1.0]
                } else {
                    [0.98, 0.24, 0.28, 1.0]
                };

                let mut seam_segs = Vec::with_capacity(rep.stations.len());
                for w in rep.stations.windows(2) {
                    let pa = (w[0].point_a + w[0].point_b) * 0.5;
                    let pb = (w[1].point_a + w[1].point_b) * 0.5;
                    seam_segs.push([pa, pb]);
                }
                dyn_lines.push(DynamicLineBatch {
                    segments: seam_segs,
                    model: MAT4_IDENTITY,
                    color: seam_col,
                    width_px: 3.4,
                    depth_test: false,
                });

                let raw_vals: Vec<f64> = rep
                    .stations
                    .iter()
                    .map(|st| match self.comb_metric {
                        SeamCombMetric::PositionGap => st.position_gap,
                        SeamCombMetric::TangentAngle => st.normal_angle_deg,
                        SeamCombMetric::CurvatureJump => st.normal_curvature_diff,
                        SeamCombMetric::G3Rate => st.cross_curvature_rate_diff,
                    })
                    .collect();
                let max_val = raw_vals.iter().copied().fold(0.0_f64, f64::max);
                let seam_len = (rep.stations.last().unwrap().point_a - rep.stations[0].point_a)
                    .length()
                    .max(1.0);
                let max_spike_h = seam_len * 0.18 * (self.comb_scale as f64).clamp(0.15, 5.0);

                if max_val > 1e-10 {
                    let mut comb_segs = Vec::with_capacity(rep.stations.len() * 2);
                    let mut tips = Vec::with_capacity(rep.stations.len());
                    for (st, &v) in rep.stations.iter().zip(raw_vals.iter()) {
                        let base = (st.point_a + st.point_b) * 0.5;
                        let h = (v / max_val) * max_spike_h;
                        let tip = base + st.normal * h;
                        comb_segs.push([base, tip]);
                        tips.push(tip);
                    }
                    for w in tips.windows(2) {
                        comb_segs.push([w[0], w[1]]);
                    }
                    dyn_lines.push(DynamicLineBatch {
                        segments: comb_segs,
                        model: MAT4_IDENTITY,
                        color: [seam_col[0], seam_col[1], seam_col[2], 0.85],
                        width_px: 1.7,
                        depth_test: false,
                    });
                }

                let worst_idx = match self.comb_metric {
                    SeamCombMetric::PositionGap => rep.worst_gap_idx,
                    SeamCombMetric::TangentAngle => rep.worst_tangent_idx,
                    SeamCombMetric::CurvatureJump => rep.worst_curvature_idx,
                    SeamCombMetric::G3Rate => rep.worst_g3_idx,
                }
                .min(rep.stations.len() - 1);
                let wp = (rep.stations[worst_idx].point_a + rep.stations[worst_idx].point_b) * 0.5;
                dyn_points.push(DynamicPointBatch {
                    points: vec![wp],
                    color: if meets_target {
                        [0.20, 1.0, 0.60, 1.0]
                    } else {
                        [1.0, 0.30, 0.30, 1.0]
                    },
                    size_px: 11.5,
                });
            }
        }

        if self.show_iso_grid {
            let mut iso_segs = Vec::new();
            for b in &doc.bodies {
                if !b.in_scene() {
                    continue;
                }
                for surface in body_surfaces(b) {
                    Self::emit_iso_grid_for_surface(&surface, self.iso_divisions, &mut iso_segs);
                }
            }
            if !iso_segs.is_empty() {
                dyn_lines.push(DynamicLineBatch {
                    segments: iso_segs,
                    model: MAT4_IDENTITY,
                    color: [0.34, 0.86, 0.98, 0.62],
                    width_px: 1.25,
                    depth_test: true,
                });
            }
        }
    }
}

/// Unified container for all desktop engineering workbenches, overlays, and dialogs.
#[derive(Debug, Default)]
pub struct EngineeringState {
    pub workbench: ActiveWorkbench,
    pub unit: LengthUnit,
    pub shortcuts_open: bool,
    pub about_open: bool,
    pub formulas: FormulaSheetState,
    pub configs: crate::configs::ConfigurationTableState,
    pub inspect: InspectState,
    pub class_a: ClassADiagState,
    pub evaluate: crate::surface_evaluate::EvaluateState,
}

impl EngineeringState {
    /// Returns the active floating Engineering Color-Bar Legend metadata (if Mold Draft or Curvature Map is active).
    pub fn active_contour_legend(&self, shader_mode: i32) -> Option<ContourLegendInfo> {
        if shader_mode == 11 {
            return Some(ContourLegendInfo {
                title: "Mold Draft Analysis (+Z Pull)".into(),
                unit_label: "deg".into(),
                min_val: -self.inspect.min_draft_deg,
                max_val: self.inspect.min_draft_deg,
                is_draft: true,
                draft_min_deg: self.inspect.min_draft_deg as f32,
                badge: Some((format!("min {:.1}°", self.inspect.min_draft_deg), GREEN)),
            });
        }
        if matches!(shader_mode, 3 | 9 | 10) {
            let g = (self.class_a.curv_gain as f64).max(0.1);
            let (title, span) = match shader_mode {
                3 => ("Gaussian Curvature K", 1.0 / (8.0 * g)),
                9 => ("Mean Curvature H", 1.0 / (3.5 * g)),
                _ => ("Max Principal Curvature κ₁", 1.0 / (2.2 * g)),
            };
            return Some(ContourLegendInfo {
                title: title.into(),
                unit_label: if shader_mode == 3 { "1/u²" } else { "1/u" }.into(),
                min_val: if shader_mode == 10 { 0.0 } else { -span },
                max_val: span,
                is_draft: false,
                draft_min_deg: 0.0,
                badge: Some((format!("Gain {:.2}×", self.class_a.curv_gain), VIOLET)),
            });
        }
        None
    }

    /// The marks of the inspection in the view: the axes of inertia, the shortest distance, sections
    /// and the continuity of Class A seams.
    pub fn emit_3d_overlays(
        &self,
        doc: &StudioDoc,
        dyn_lines: &mut Vec<DynamicLineBatch>,
        dyn_points: &mut Vec<DynamicPointBatch>,
    ) {
        if self.workbench == ActiveWorkbench::Inspect {
            if self.inspect.show_principal_axes
                && let Some(mp) = &self.inspect.mass_props
            {
                let c = mp.centroid;
                let len = mp.volume.abs().cbrt().max(0.8) * 0.85;
                let cols = [
                    [0.98, 0.32, 0.36, 1.0],
                    [0.24, 0.92, 0.50, 1.0],
                    [0.26, 0.66, 1.0, 1.0],
                ];
                for k in 0..3 {
                    dyn_lines.push(DynamicLineBatch {
                        segments: vec![[
                            c - mp.principal_axes[k] * len,
                            c + mp.principal_axes[k] * len,
                        ]],
                        model: MAT4_IDENTITY,
                        color: cols[k],
                        width_px: 2.6,
                        depth_test: false,
                    });
                }
                dyn_points.push(DynamicPointBatch {
                    points: vec![c],
                    color: [1.0, 0.86, 0.20, 1.0],
                    size_px: 12.0,
                });
            }
            if let Some(dist) = &self.inspect.distance_res {
                dyn_lines.push(DynamicLineBatch {
                    segments: vec![[dist.point_a, dist.point_b]],
                    model: MAT4_IDENTITY,
                    color: [0.18, 0.98, 0.82, 1.0],
                    width_px: 3.0,
                    depth_test: false,
                });
                dyn_points.push(DynamicPointBatch {
                    points: vec![dist.point_a, dist.point_b],
                    color: [0.18, 0.98, 0.82, 1.0],
                    size_px: 11.0,
                });
            }
            if let Some(slice) = &self.inspect.section_slice {
                let mut segs = Vec::new();
                for lp in &slice.loops_3d {
                    for k in 0..lp.len() {
                        segs.push([lp[k], lp[(k + 1) % lp.len()]]);
                    }
                }
                if !segs.is_empty() {
                    dyn_lines.push(DynamicLineBatch {
                        segments: segs,
                        model: MAT4_IDENTITY,
                        color: [0.98, 0.26, 0.86, 1.0],
                        width_px: 2.8,
                        depth_test: false,
                    });
                }
            }
        }

        // 5. Class-A Surfacing Seam Continuity Combs, Worst-Station Pins & Parametric U/V Iso-Grids
        if matches!(
            self.workbench,
            ActiveWorkbench::Modeling | ActiveWorkbench::Inspect
        ) {
            self.class_a.emit_3d_overlays(doc, dyn_lines, dyn_points);
        }
    }
}

/// Complete live 3D cross-section cutaway geometry: contour outline segments, 45° ANSI hatch lines,
/// solid cross-section cap triangles (with true hole/cavity cutouts), and exact total net area.
#[derive(Debug, Clone, Default)]
pub struct LiveSectionData {
    pub contour_segs: Vec<[DVec3; 2]>,
    pub hatch_segs: Vec<[DVec3; 2]>,
    pub cap_tris: Vec<DynamicColorTri>,
    pub total_area: f64,
}

fn signed_area_2d(poly: &[DVec2]) -> f64 {
    let mut a = 0.0;
    for i in 0..poly.len() {
        let p = poly[i];
        let q = poly[(i + 1) % poly.len()];
        a += p.x * q.y - q.x * p.y;
    }
    0.5 * a
}

fn point_in_poly_2d(pt: DVec2, poly: &[DVec2]) -> bool {
    let mut inside = false;
    let n = poly.len();
    for i in 0..n {
        let a = poly[i];
        let b = poly[(i + 1) % n];
        if ((a.y > pt.y) != (b.y > pt.y)) && (pt.x < (b.x - a.x) * (pt.y - a.y) / (b.y - a.y) + a.x)
        {
            inside = !inside;
        }
    }
    inside
}

fn clean_loop_2d(pts: &[DVec2]) -> Vec<DVec2> {
    let mut out: Vec<DVec2> = Vec::with_capacity(pts.len());
    for &p in pts {
        if out.last().is_none_or(|&q| (p - q).length_squared() > 1e-10) {
            out.push(p);
        }
    }
    while out.len() >= 2 && (out[0] - *out.last().unwrap()).length_squared() <= 1e-10 {
        out.pop();
    }
    out
}

/// Fine meshes of curved bodies, so that a cut through them meets the surfaces as they are drawn.
#[derive(Debug, Default)]
pub struct SectionMeshes {
    rev: u64,
    bodies: std::collections::HashMap<u64, (Vec<DVec3>, Vec<[u32; 3]>)>,
}

impl SectionMeshes {
    /// Forgets the meshes when the document is not the same any more.
    pub fn at(&mut self, rev: u64) -> &mut Self {
        if self.rev != rev {
            (self.rev, self.bodies) = (rev, std::collections::HashMap::new());
        }
        self
    }

    fn of<'a>(&'a mut self, body: &'a SceneBody) -> (&'a [DVec3], &'a [[u32; 3]]) {
        let BodyKind::Surfaces { faces } = &body.kind else {
            return (&body.cache.positions, &body.cache.triangles);
        };
        let (positions, triangles) = self.bodies.entry(body.id).or_insert_with(|| {
            let mesh = tessellate_faces(faces, 72, 72);
            (mesh.positions, mesh.triangles)
        });
        (positions, triangles)
    }
}

/// Computes exact 3D cross-section contour segments, solid cross-section cap triangles (with
/// even-odd hole/cavity classification), 45° ANSI section hatch lines, and exact net area.
pub fn compute_live_section_data(
    doc: &StudioDoc,
    meshes: &mut SectionMeshes,
    axis: i32,
    pos: f64,
    sign: f32,
) -> LiveSectionData {
    let (origin, normal) = match axis {
        1 => (DVec3::new(pos, 0.0, 0.0), DVec3::X),
        2 => (DVec3::new(0.0, pos, 0.0), DVec3::Y),
        3 => (DVec3::new(0.0, 0.0, pos), DVec3::Z),
        _ => return LiveSectionData::default(),
    };
    let cap_n = normal * if sign >= 0.0 { 1.0 } else { -1.0 };
    let mut out = LiveSectionData::default();

    for b in &doc.bodies {
        if !b.in_scene()
            || b.cache.triangles.is_empty()
            || matches!(b.kind, BodyKind::Curve3D { .. })
        {
            continue;
        }
        let (positions, triangles) = meshes.of(b);
        let slice = section_slice_mesh(positions, triangles, origin, normal);
        out.total_area += slice.total_area.abs();

        for lp in &slice.loops_3d {
            if lp.len() < 2 {
                continue;
            }
            for k in 0..lp.len() {
                out.contour_segs.push([lp[k], lp[(k + 1) % lp.len()]]);
            }
        }

        // Clean & classify 2D loops by nesting depth (even = outer solid, odd = internal cavity/hole)
        let loops: Vec<(Vec<DVec2>, f64)> = slice
            .loops_2d
            .iter()
            .filter_map(|lp| {
                let c = clean_loop_2d(lp);
                if c.len() < 3 {
                    return None;
                }
                let area = signed_area_2d(&c).abs();
                (area > 1e-7).then_some((c, area))
            })
            .collect();
        if loops.is_empty() {
            continue;
        }

        let mut depths = vec![0usize; loops.len()];
        let mut parent_outer: Vec<Option<usize>> = vec![None; loops.len()];
        for i in 0..loops.len() {
            let probe = loops[i].0[0];
            let mut best_parent: Option<(usize, f64)> = None;
            for j in 0..loops.len() {
                if i == j {
                    continue;
                }
                if loops[j].1 > loops[i].1 && point_in_poly_2d(probe, &loops[j].0) {
                    depths[i] += 1;
                    if best_parent.is_none_or(|(_, ba)| loops[j].1 < ba) {
                        best_parent = Some((j, loops[j].1));
                    }
                }
            }
            parent_outer[i] = best_parent.map(|(j, _)| j);
        }

        // Blend body albedo with warm section-cut orange so multi-body cuts stay distinct
        let cap_col = [
            b.color[0] * 0.42 + 0.94 * 0.58,
            b.color[1] * 0.42 + 0.52 * 0.58,
            b.color[2] * 0.42 + 0.18 * 0.58,
            0.98,
        ];
        let lift_cap = |p2: DVec2| {
            slice.plane_origin + slice.axis_u * p2.x + slice.axis_v * p2.y - cap_n * 0.0018
        };
        let lift_hatch = |p2: DVec2| {
            slice.plane_origin + slice.axis_u * p2.x + slice.axis_v * p2.y - cap_n * 0.0005
        };

        for i in 0..loops.len() {
            if !depths[i].is_multiple_of(2) {
                continue;
            }
            let mut outer = loops[i].0.clone();
            if signed_area_2d(&outer) < 0.0 {
                outer.reverse();
            }
            let mut holes: Vec<Vec<DVec2>> = Vec::new();
            for j in 0..loops.len() {
                if depths[j] % 2 == 1 && parent_outer[j] == Some(i) {
                    let mut h = loops[j].0.clone();
                    if signed_area_2d(&h) > 0.0 {
                        h.reverse();
                    }
                    holes.push(h);
                }
            }

            // Triangulate solid cross-section cap via conforming 2D CDT (preserving all cavities/holes)
            let cdt = constrained_delaunay_2d(&outer, &holes, &[], 1e-6);
            for [ia, ib, ic] in cdt.triangles {
                let mut p0 = lift_cap(cdt.vertices[ia]);
                let mut p1 = lift_cap(cdt.vertices[ib]);
                let mut p2 = lift_cap(cdt.vertices[ic]);
                let tn = (p1 - p0).cross(p2 - p0);
                if tn.length_squared() < 1e-18 {
                    continue;
                }
                if tn.dot(cap_n) < 0.0 {
                    std::mem::swap(&mut p1, &mut p2);
                }
                // Guard against degenerate numeric artifacts
                if p0.x.is_finite() && p1.x.is_finite() && p2.x.is_finite() {
                    let _ = &mut p0;
                    out.cap_tris.push(DynamicColorTri {
                        positions: [p0, p1, p2],
                        normal: cap_n,
                        colors: [cap_col; 3],
                    });
                }
            }

            // 45° ANSI cross-section hatch lines clipped cleanly against outer loop + all holes
            let inv_s2 = std::f64::consts::FRAC_1_SQRT_2;
            let mut t_min = f64::INFINITY;
            let mut t_max = f64::NEG_INFINITY;
            for &p in &outer {
                let t = (-p.x + p.y) * inv_s2;
                t_min = t_min.min(t);
                t_max = t_max.max(t);
            }
            let span = (t_max - t_min).max(0.0);
            if span > 1e-4 {
                let spacing = (span / 16.0).clamp(0.16, 0.85);
                let n_lines = ((span / spacing).ceil() as usize).min(48);
                for k in 1..n_lines {
                    let tk = t_min + spacing * (k as f64);
                    let mut xs: Vec<f64> = Vec::new();
                    let all_rings = std::iter::once(&outer).chain(holes.iter());
                    for ring in all_rings {
                        for e in 0..ring.len() {
                            let a = ring[e];
                            let b = ring[(e + 1) % ring.len()];
                            let ta = (-a.x + a.y) * inv_s2;
                            let tb = (-b.x + b.y) * inv_s2;
                            if (ta <= tk && tb > tk) || (tb <= tk && ta > tk) {
                                let frac = (tk - ta) / (tb - ta);
                                let sa = (a.x + a.y) * inv_s2;
                                let sb = (b.x + b.y) * inv_s2;
                                xs.push(sa + (sb - sa) * frac);
                            }
                        }
                    }
                    xs.sort_by(|a, b| a.partial_cmp(b).unwrap_or(std::cmp::Ordering::Equal));
                    for &[s0, s1] in xs.as_chunks::<2>().0 {
                        if (s1 - s0).abs() > 1e-4 {
                            let pa = DVec2::new((s0 - tk) * inv_s2, (s0 + tk) * inv_s2);
                            let pb = DVec2::new((s1 - tk) * inv_s2, (s1 + tk) * inv_s2);
                            out.hatch_segs.push([lift_hatch(pa), lift_hatch(pb)]);
                        }
                    }
                }
            }
        }
    }
    out
}

/// Evaluates scientific 5-stop Turbo color ramp (`0.0` deep blue → `1.0` crimson red).
pub fn turbo_rgba(t: f64, alpha: f32) -> [f32; 4] {
    let t = t.clamp(0.0, 1.0) as f32;
    let stops: [[f32; 3]; 5] = [
        [0.08, 0.25, 0.85],
        [0.05, 0.78, 0.82],
        [0.18, 0.82, 0.35],
        [0.98, 0.82, 0.14],
        [0.90, 0.16, 0.14],
    ];
    let s = (t * 4.0).min(3.9999);
    let i = s.floor() as usize;
    let f = s - i as f32;
    let a = stops[i];
    let b = stops[i + 1];
    [
        a[0] + (b[0] - a[0]) * f,
        a[1] + (b[1] - a[1]) * f,
        a[2] + (b[2] - a[2]) * f,
        alpha,
    ]
}
