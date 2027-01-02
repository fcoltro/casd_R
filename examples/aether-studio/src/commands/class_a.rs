//! Class A surfaces: making, aligning and fairing them.

use kernel_class_a::{
    Continuity, FairingLockMask, SurfaceAlignOptions, align_bezier_surface,
    detect_closest_surface_seam, fair_bezier_surface, measure_parametric_seam,
    measure_surface_seam, nurbs_to_single_span_bezier,
};
use kernel_geom::{BezierSurface, EdgeSide};

use crate::document::json::{json_bool, json_f64, json_str, json_u64, json_usize};
use crate::document::presets::build_fender_patch;
use crate::document::state::StudioDoc;
use crate::objects::display::build_display_cache;
use crate::objects::kind::BodyKind;
use crate::surfaces::tools::off;

impl StudioDoc {
    pub(crate) fn run_create_class_a(&mut self, json: &str) -> Result<String, String> {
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
        Ok(format!(
            "Created #{id} · gap {} · angle {}° · curvature off by {}",
            off(rep.max_position_gap),
            off(rep.max_normal_angle_deg),
            off(rep.max_cross_curvature_diff)
        ))
    }

    pub(crate) fn run_align_class_a(&mut self, json: &str) -> Result<String, String> {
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
        Ok(
            if let BodyKind::BezierGroup {
                patches,
                continuity,
            } = &mut self.bodies[idx].kind
            {
                if patches.len() < 2 {
                    return Err("Class-A alignment requires a 2-patch seam object".into());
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
                let rep = measure_surface_seam(
                    &patches[0],
                    EdgeSide::U1,
                    &aligned,
                    EdgeSide::U0,
                    false,
                    40,
                );
                patches[1] = aligned;
                *continuity = cont.clone();
                self.bodies[idx].cache = build_display_cache(&self.bodies[idx].kind);
                format!(
                    "#{id} meets with {cont} · angle {}° · curvature off by {}",
                    off(rep.max_normal_angle_deg),
                    off(rep.max_cross_curvature_diff)
                )
            } else {
                return Err("Selected object is not a Class-A patch pair".into());
            },
        )
    }

    pub(crate) fn run_fair_class_a(&mut self, json: &str) -> Result<String, String> {
        let id = json_u64(json, "id", 0);
        let lock_rows = json_usize(json, "lock_rows", 3).min(4);
        let reg = json_f64(json, "reg", 1e-10).clamp(1e-12, 1.0);
        let idx = self.find_idx(id)?;
        self.push_undo();
        Ok(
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
                return Err(
                    "Select a Class-A Bézier surface (or Promote NURBS -> Class-A first)".into(),
                );
            },
        )
    }

    pub(crate) fn run_elevate_class_a(&mut self, json: &str) -> Result<String, String> {
        let id = json_u64(json, "id", 0);
        let target_u = json_usize(json, "deg_u", 0);
        let target_v = json_usize(json, "deg_v", 0);
        let add_u = json_usize(json, "add_u", 0);
        let add_v = json_usize(json, "add_v", 0);
        let idx = self.find_idx(id)?;
        self.push_undo();
        Ok(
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
            },
        )
    }

    pub(crate) fn run_promote_to_class_a(&mut self, json: &str) -> Result<String, String> {
        let id = json_u64(json, "id", 0);
        let deg_u = json_usize(json, "deg_u", 5).clamp(2, 9);
        let deg_v = json_usize(json, "deg_v", 5).clamp(2, 9);
        let idx = self.find_idx(id)?;
        self.push_undo();
        let promoted: Result<Vec<BezierSurface>, String> = match &self.bodies[idx].kind {
            BodyKind::Surfaces { faces } => faces
                .iter()
                .map(|f| {
                    nurbs_to_single_span_bezier(&f.surface, deg_u, deg_v)
                        .map_err(|e| format!("Promotion failed: {e}"))
                })
                .collect(),
            BodyKind::BezierGroup { patches, .. } => patches
                .iter()
                .map(|p| {
                    p.elevate_to(deg_u.max(p.deg_u()), deg_v.max(p.deg_v()))
                        .map_err(|e| format!("Elevation failed: {e}"))
                })
                .collect(),
            _ => Err("Select a NURBS or Class-A surface sheet to promote".into()),
        };
        Ok(match promoted {
            Ok(patches) => {
                let np = patches.len();
                let du = patches[0].deg_u();
                let dv = patches[0].deg_v();
                self.bodies[idx].kind = BodyKind::BezierGroup {
                    patches,
                    continuity: "G2".into(),
                };
                self.bodies[idx].cache = build_display_cache(&self.bodies[idx].kind);
                format!(
                    "Promoted #{id} -> Class-A Single-Span Bézier ({np} patch(es), Deg {du}×{dv})"
                )
            }
            Err(e) => {
                self.undo_stack.pop();
                self.undo_ops.pop();
                return Err(e);
            }
        })
    }

    pub(crate) fn run_match_class_a_pair(&mut self, json: &str) -> Result<String, String> {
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
            return Err("Select two surfaces".into());
        }

        // Extract target & slave Class-A Bezier patches (auto-promoting NURBS sheets cleanly)
        let target_patches: Vec<BezierSurface> = match &self.bodies[ti].kind {
            BodyKind::BezierGroup { patches, .. } if !patches.is_empty() => patches.clone(),
            BodyKind::Surfaces { faces } if !faces.is_empty() => faces
                .iter()
                .map(|f| nurbs_to_single_span_bezier(&f.surface, 5, 5).map_err(|e| format!("{e}")))
                .collect::<Result<Vec<_>, _>>()?,
            _ => return Err("The second object has to be a surface".into()),
        };
        let mut slave_patches: Vec<BezierSurface> = match &self.bodies[si].kind {
            BodyKind::BezierGroup { patches, .. } if !patches.is_empty() => patches.clone(),
            BodyKind::Surfaces { faces } if !faces.is_empty() => faces
                .iter()
                .map(|f| {
                    nurbs_to_single_span_bezier(
                        &f.surface,
                        level.recommended_class_a_degree().max(5),
                        5,
                    )
                    .map_err(|e| format!("{e}"))
                })
                .collect::<Result<Vec<_>, _>>()?,
            _ => return Err("The first object has to be a surface".into()),
        };

        // Auto-detect closest patch pair & boundary edges across Target <-> Slave
        let mut best = (
            0usize,
            0usize,
            EdgeSide::U1,
            EdgeSide::U0,
            false,
            f64::INFINITY,
        );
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
            beta1: if beta1_raw > 0.05 {
                Some(beta1_raw.clamp(0.25, 2.5))
            } else {
                None
            },
            beta2,
            beta3,
            fair_interior,
            lock_opposite_edge,
        };
        let aligned =
            align_bezier_surface(&target_patches[pi], ea, &slave_patches[pj], eb, level, opts)
                .map_err(|e| format!("Surface match failed: {e}"))?;
        let rep = measure_parametric_seam(&target_patches[pi], ea, &aligned, eb, flip, 36);

        self.push_undo();
        slave_patches[pj] = aligned;
        self.bodies[si].kind = BodyKind::BezierGroup {
            patches: slave_patches,
            continuity: cont_str.clone(),
        };
        self.bodies[si].cache = build_display_cache(&self.bodies[si].kind);
        Ok(format!(
            "Matched #{slave_id} ({eb:?}) -> #{target_id} ({ea:?}) at {cont_str}: gap={:.2e}, G1={:.2e}°, G2={:.2e}",
            rep.summary.max_position_gap,
            rep.summary.max_normal_angle_deg,
            rep.summary.max_normal_curvature_diff
        ))
    }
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
    align_bezier_surface(
        primary,
        EdgeSide::U1,
        secondary_raw,
        EdgeSide::U0,
        level,
        opts,
    )
    .unwrap_or_else(|_| secondary_raw.clone())
}
