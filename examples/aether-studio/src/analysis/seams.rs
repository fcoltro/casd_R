//! The continuity between selected surfaces, and stripes on them.

use kernel_class_a::{
    Continuity, DetailedSeamReport, detect_closest_surface_seam, measure_parametric_seam,
};
use kernel_geom::{EdgeSide, NurbsSurface, ParametricSurface};
use kernel_math::DVec3;

use crate::document::state::{SceneBody, StudioDoc};
use crate::render::uploads::{DynamicLineBatch, DynamicPointBatch};
use crate::view::matrix::MAT4_IDENTITY;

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
