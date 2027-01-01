//! Volume, sections and repair of meshes.

use eframe::egui::Color32;
use kernel_math::DVec3;
use kernel_mesh::{
    DistanceQueryResult, MassProperties, MeshDiagnostics, SectionSlice, compute_mass_properties,
    inspect_mesh, min_triangle_angle_deg, remesh_isotropic, repair_mesh, section_slice_mesh,
    shortest_distance_meshes, simplify_mesh_qem,
};

use crate::analysis::seams::ClassADiagState;
use crate::app::workbench::{ActiveWorkbench, LengthUnit};
use crate::document::state::{SceneBody, StudioDoc};
use crate::parameters::sheet::FormulaSheetState;
use crate::render::uploads::{DynamicLineBatch, DynamicPointBatch};
use crate::ui::theme::{GREEN, VIOLET};
use crate::view::matrix::MAT4_IDENTITY;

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

/// Unified container for all desktop engineering workbenches, overlays, and dialogs.
#[derive(Debug, Default)]
pub struct EngineeringState {
    pub workbench: ActiveWorkbench,
    pub unit: LengthUnit,
    pub shortcuts_open: bool,
    pub about_open: bool,
    pub formulas: FormulaSheetState,
    pub configs: crate::parameters::variants::ConfigurationTableState,
    pub inspect: InspectState,
    pub class_a: ClassADiagState,
    pub evaluate: crate::analysis::evaluate::EvaluateState,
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
