//! Volume, sections and repair of meshes.

use eframe::egui::Color32;
use kernel_math::DVec3;
use kernel_mesh::{
    MassProperties, SectionSlice, compute_mass_properties, inspect_mesh, remesh_isotropic,
    repair_mesh, section_slice_mesh, simplify_mesh_qem,
};

use crate::analysis::distance::{Shortest, shortest};
use crate::analysis::seams::ClassADiagState;
use crate::app::workbench::{ActiveWorkbench, LengthUnit};
use crate::document::state::{SceneBody, StudioDoc};
use crate::objects::kind::BodyKind;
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

/// The measurements of the workbench *Inspect*, and the values of its mesh tools.
#[derive(Debug, Clone)]
pub struct InspectState {
    /// In grams per cubic centimetre.
    pub density: f64,
    pub show_principal_axes: bool,
    pub section_z: f64,
    pub min_draft_deg: f64,
    /// Each with the objects it belongs to.
    pub volume: Option<(u64, MassProperties)>,
    pub distance: Option<([u64; 2], Shortest)>,
    pub section: Option<(u64, SectionSlice)>,
    /// What they were measured with.
    taken: (u64, f64, f64),
    /// The share of the triangles that stays.
    pub qem_keep_ratio: f64,
    pub remesh_target_edge: f64,
}

impl Default for InspectState {
    fn default() -> Self {
        Self {
            density: 7.85,
            show_principal_axes: true,
            section_z: 1.0,
            min_draft_deg: 2.0,
            volume: None,
            distance: None,
            section: None,
            taken: (0, 0.0, 0.0),
            qem_keep_ratio: 0.35,
            remesh_target_edge: 0.75,
        }
    }
}

/// Whether the object encloses a volume.
fn is_closed(b: &SceneBody) -> bool {
    match &b.kind {
        BodyKind::PolygonMesh {
            positions,
            triangles,
            ..
        } => inspect_mesh(positions, triangles).is_watertight_manifold,
        _ => b.cache.closed,
    }
}

impl InspectState {
    pub fn measure_volume(&mut self, b: &SceneBody) -> Result<(), String> {
        if !is_closed(b) {
            return Err("Only a closed object has a volume".into());
        }
        // Lengths are in millimetres, a cubic centimetre has 1000 cubic ones.
        let density = self.density / 1000.0;
        let found = compute_mass_properties(&b.cache.positions, &b.cache.triangles, density);
        self.volume = Some((b.id, found));
        Ok(())
    }

    pub fn measure_distance(&mut self, a: &SceneBody, b: &SceneBody) -> Result<(), String> {
        let found = shortest(a, b).ok_or("There is nothing to measure on these objects")?;
        self.distance = Some(([a.id, b.id], found));
        Ok(())
    }

    pub fn measure_section(&mut self, b: &SceneBody) -> Result<(), String> {
        if b.cache.triangles.is_empty() {
            return Err("A curve has no section. Select a surface".into());
        }
        let at = DVec3::Z * self.section_z;
        let cut = section_slice_mesh(&b.cache.positions, &b.cache.triangles, at, DVec3::Z);
        self.section = Some((b.id, cut));
        Ok(())
    }

    /// Measures again what has changed. Without the object its measurement goes too.
    pub fn follow(&mut self, doc: &StudioDoc, doc_rev: u64) {
        let now = (doc_rev, self.density, self.section_z);
        if self.taken == now {
            return;
        }
        self.taken = now;
        if let Some((id, _)) = self.volume.take()
            && let Some(b) = doc.body(id)
        {
            let _ = self.measure_volume(b);
        }
        if let Some(([a, b], _)) = self.distance.take()
            && let (Some(a), Some(b)) = (doc.body(a), doc.body(b))
        {
            let _ = self.measure_distance(a, b);
        }
        if let Some((id, _)) = self.section.take()
            && let Some(b) = doc.body(id)
        {
            let _ = self.measure_section(b);
        }
    }

    pub fn run_qem_decimate(&mut self, doc: &mut StudioDoc, id: u64) -> Result<String, String> {
        let body = doc
            .bodies
            .iter()
            .find(|b| b.id == id)
            .ok_or_else(|| "Select an object to decimate".to_string())?;
        let (wp, wt, _) = repair_mesh(&body.cache.positions, &body.cache.triangles, 1e-5);
        let target = ((wt.len() as f64) * self.qem_keep_ratio.clamp(0.10, 0.90)).round() as usize;
        let (qp, qt) = simplify_mesh_qem(&wp, &wt, target.max(12));
        let msg = format!("{} triangles became {}", wt.len(), qt.len());
        doc.replace_body_mesh(id, qp, Vec::new(), qt, "Reduced mesh", msg.clone())?;
        Ok(msg)
    }

    pub fn run_isotropic_remesh(&mut self, doc: &mut StudioDoc, id: u64) -> Result<String, String> {
        let body = doc
            .bodies
            .iter()
            .find(|b| b.id == id)
            .ok_or_else(|| "Select an object to remesh".to_string())?;
        let (wp, wt, _) = repair_mesh(&body.cache.positions, &body.cache.triangles, 1e-5);
        let (rp, rt) = remesh_isotropic(&wp, &wt, self.remesh_target_edge.clamp(0.15, 4.0), 2);
        let msg = format!("{} triangles became {} even ones", wt.len(), rt.len());
        doc.replace_body_mesh(id, rp, Vec::new(), rt, "Even mesh", msg.clone())?;
        Ok(msg)
    }

    pub fn run_mesh_repair(&mut self, doc: &mut StudioDoc, id: u64) -> Result<String, String> {
        let body = doc
            .bodies
            .iter()
            .find(|b| b.id == id)
            .ok_or_else(|| "Select an object to repair".to_string())?;
        let (rp, rt, diag) = repair_mesh(&body.cache.positions, &body.cache.triangles, 1e-5);
        let msg = match diag.open_boundary_edges {
            0 => "The mesh is closed".to_owned(),
            n => format!("Repaired, but {n} edges are still open"),
        };
        doc.replace_body_mesh(id, rp, Vec::new(), rt, "Repaired mesh", msg.clone())?;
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
                title: "Draft Angle".into(),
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
                3 => ("Gaussian Curvature", 1.0 / (8.0 * g)),
                9 => ("Mean Curvature", 1.0 / (3.5 * g)),
                _ => ("Largest Curvature", 1.0 / (2.2 * g)),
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
        selected: &[u64],
        dyn_lines: &mut Vec<DynamicLineBatch>,
        dyn_points: &mut Vec<DynamicPointBatch>,
    ) {
        if let Some((ids, way)) = &self.inspect.distance
            && (self.workbench == ActiveWorkbench::Inspect
                || ids.iter().all(|id| selected.contains(id)))
        {
            dyn_lines.push(DynamicLineBatch {
                segments: vec![[way.from, way.to]],
                model: MAT4_IDENTITY,
                color: [0.18, 0.98, 0.82, 1.0],
                width_px: 3.0,
                depth_test: false,
            });
            dyn_points.push(DynamicPointBatch {
                points: vec![way.from, way.to],
                color: [0.18, 0.98, 0.82, 1.0],
                size_px: 11.0,
            });
        }
        if self.workbench == ActiveWorkbench::Inspect {
            if self.inspect.show_principal_axes
                && let Some((_, mp)) = &self.inspect.volume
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
            if let Some((_, slice)) = &self.inspect.section {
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

        // 5. Lines of constant U and V
        if matches!(
            self.workbench,
            ActiveWorkbench::Modeling | ActiveWorkbench::Inspect
        ) {
            self.class_a.emit_3d_overlays(doc, dyn_lines);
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
