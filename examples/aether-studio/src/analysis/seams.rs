//! The continuity between selected surfaces, and stripes on them.

use kernel_class_a::Continuity;
use kernel_geom::{NurbsSurface, ParametricSurface};
use kernel_math::DVec3;

use crate::document::state::{SceneBody, StudioDoc};
use crate::render::uploads::DynamicLineBatch;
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

    /// The lines of constant U and V on all surfaces.
    pub fn emit_3d_overlays(&self, doc: &StudioDoc, dyn_lines: &mut Vec<DynamicLineBatch>) {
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
