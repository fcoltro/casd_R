use std::collections::HashSet;

use kernel_geom::{
    Axis3, Cone, Cylinder, Plane, Sphere, Torus, interpolate_surface_grid,
};
use kernel_math::DVec3;
use kernel_ssi::SsiConfig;

use crate::arena::{FeatureId, TrimmedFaceId};
use crate::boolean::BooleanOp;
use crate::curved_boolean::{
    SolidOracle, TrimmedSolid, create_trimmed_box, create_trimmed_cone_with_frame,
    create_trimmed_cylinder_with_frame, create_trimmed_sphere, curved_boolean_op,
};
use crate::topology::SurfaceGeom;
use crate::trimmed::TrimmedBRep;

/// Computes the exact analytical (or interpolated cubic NURBS for freeform surfaces) parallel
/// offset surface at signed distance `signed_dist` along the natural surface normal `du × dv`.
pub fn offset_surface_geom(surf: &SurfaceGeom, signed_dist: f64) -> Option<SurfaceGeom> {
    match surf {
        SurfaceGeom::Plane(p) => {
            let n = p.x_axis.cross(p.y_axis).normalize();
            Some(SurfaceGeom::Plane(Plane {
                origin: p.origin + n * signed_dist,
                x_axis: p.x_axis,
                y_axis: p.y_axis,
                u_range: p.u_range,
                v_range: p.v_range,
            }))
        }
        SurfaceGeom::Cylinder(c) => {
            let new_r = c.radius + signed_dist;
            if new_r <= 1e-6 {
                return None;
            }
            Cylinder::with_frame(c.frame, new_r, c.height)
                .ok()
                .map(SurfaceGeom::Cylinder)
        }
        SurfaceGeom::Sphere(s) => {
            let new_r = s.radius + signed_dist;
            if new_r <= 1e-6 {
                return None;
            }
            Sphere::with_frame(s.frame, new_r)
                .ok()
                .map(SurfaceGeom::Sphere)
        }
        SurfaceGeom::Cone(c) => {
            // Exact parallel offset of a cone with half-angle α shifts its apex along -z by d / sin(α)
            let sin_a = c.half_angle.sin();
            if sin_a.abs() < 1e-9 {
                return None;
            }
            let shift = signed_dist / sin_a;
            let mut frame = c.frame;
            frame.origin -= frame.z_axis * shift;
            let new_h = c.height + shift;
            if new_h <= 1e-5 {
                return None;
            }
            Cone::with_frame(frame, c.half_angle, new_h)
                .ok()
                .map(SurfaceGeom::Cone)
        }
        SurfaceGeom::Torus(t) => {
            let new_minor = t.minor_radius + signed_dist;
            if new_minor <= 1e-6 || new_minor >= t.major_radius - 1e-6 {
                return None;
            }
            Torus::with_frame(t.frame, t.major_radius, new_minor)
                .ok()
                .map(SurfaceGeom::Torus)
        }
        SurfaceGeom::Bezier(_) | SurfaceGeom::Nurbs(_) => {
            let (u0, u1) = surf.domain_u();
            let (v0, v1) = surf.domain_v();
            let nu = 9usize;
            let nv = 9usize;
            let mut grid = Vec::with_capacity(nu * nv);
            for i in 0..nu {
                let u = u0 + (u1 - u0) * (i as f64) / ((nu - 1) as f64);
                for j in 0..nv {
                    let v = v0 + (v1 - v0) * (j as f64) / ((nv - 1) as f64);
                    let e = surf.eval(u, v);
                    let n = e.normal().unwrap_or(DVec3::Z);
                    grid.push(e.point + n * signed_dist);
                }
            }
            let params_u: Vec<f64> = (0..nu).map(|i| (i as f64) / ((nu - 1) as f64)).collect();
            let params_v: Vec<f64> = (0..nv).map(|j| (j as f64) / ((nv - 1) as f64)).collect();
            interpolate_surface_grid(nu, nv, 3, 3, &params_u, &params_v, &grid)
                .ok()
                .map(SurfaceGeom::Nurbs)
        }
    }
}

/// Hollows a closed curved/hybrid `TrimmedSolid` (`Cylinder`, `Cone`, `Sphere`, `Box`) into a
/// watertight thin-walled shell of exact uniform wall thickness `wall_thickness`, removing every
/// face listed in `open_faces` and generating exact annular/polygonal rim faces via curved SSI
/// Booleans (`S \ S_inner`) with full `ProvenanceDag` lineage!
pub fn shell_trimmed_solid(
    tbrep: &mut TrimmedBRep,
    solid: &TrimmedSolid,
    open_faces: &[TrimmedFaceId],
    wall_thickness: f64,
    ssi_cfg: SsiConfig,
    feature: FeatureId,
) -> Result<TrimmedSolid, &'static str> {
    if wall_thickness <= 1e-6 || !wall_thickness.is_finite() {
        return Err("wall_thickness must be strictly positive");
    }
    let open_set: HashSet<TrimmedFaceId> = open_faces.iter().copied().collect();

    // Helper: check whether any open face has an outward normal aligned with `dir`
    let has_open_normal = |dir: DVec3| -> bool {
        let d_u = dir.normalize();
        for &fid in &open_set {
            if let Some(f) = tbrep.faces.get(fid) {
                let (u0, u1) = f.surface.domain_u();
                let (v0, v1) = f.surface.domain_v();
                let ev = f.surface.eval(0.5 * (u0 + u1), 0.5 * (v0 + v1));
                let n = ev.normal().unwrap_or(DVec3::Z) * if f.orientation { 1.0 } else { -1.0 };
                if n.dot(d_u) > 0.9 {
                    return true;
                }
            }
        }
        false
    };

    let cavity_feat = FeatureId(feature.0.wrapping_add(500_000));
    let cavity = match &solid.oracle {
        SolidOracle::Cylinder {
            frame,
            radius,
            height,
        } => {
            let r_in = *radius - wall_thickness;
            if r_in <= 1e-4 {
                return Err("wall_thickness exceeds cylinder radius");
            }
            let open_top = has_open_normal(frame.z_axis);
            let open_bot = has_open_normal(-frame.z_axis);
            let z_lo = if open_bot {
                -wall_thickness
            } else {
                wall_thickness
            };
            let z_hi = if open_top {
                *height + wall_thickness
            } else {
                *height - wall_thickness
            };
            if z_hi - z_lo <= 1e-4 {
                return Err("wall_thickness exceeds cylinder height");
            }
            let inner_frame = Axis3 {
                origin: frame.origin + frame.z_axis * z_lo,
                ..*frame
            };
            create_trimmed_cylinder_with_frame(tbrep, inner_frame, r_in, z_hi - z_lo, cavity_feat)
        }
        SolidOracle::Cone {
            frame,
            half_angle,
            height,
        } => {
            let sin_a = half_angle.sin();
            let apex_shift = wall_thickness / sin_a;
            let open_base = has_open_normal(frame.z_axis);
            let z_hi = if open_base {
                *height + wall_thickness
            } else {
                *height - wall_thickness
            };
            let inner_h = z_hi - apex_shift;
            if inner_h <= 1e-4 {
                return Err("wall_thickness exceeds cone interior height");
            }
            let inner_frame = Axis3 {
                origin: frame.origin + frame.z_axis * apex_shift,
                ..*frame
            };
            create_trimmed_cone_with_frame(tbrep, inner_frame, *half_angle, inner_h, cavity_feat)
        }
        SolidOracle::Sphere { center, radius } => {
            let r_in = *radius - wall_thickness;
            if r_in <= 1e-4 {
                return Err("wall_thickness exceeds sphere radius");
            }
            create_trimmed_sphere(tbrep, *center, r_in, cavity_feat)
        }
        SolidOracle::Box { min, max } => {
            let min_x = if has_open_normal(-DVec3::X) {
                min.x - wall_thickness
            } else {
                min.x + wall_thickness
            };
            let max_x = if has_open_normal(DVec3::X) {
                max.x + wall_thickness
            } else {
                max.x - wall_thickness
            };
            let min_y = if has_open_normal(-DVec3::Y) {
                min.y - wall_thickness
            } else {
                min.y + wall_thickness
            };
            let max_y = if has_open_normal(DVec3::Y) {
                max.y + wall_thickness
            } else {
                max.y - wall_thickness
            };
            let min_z = if has_open_normal(-DVec3::Z) {
                min.z - wall_thickness
            } else {
                min.z + wall_thickness
            };
            let max_z = if has_open_normal(DVec3::Z) {
                max.z + wall_thickness
            } else {
                max.z - wall_thickness
            };
            if max_x <= min_x + 1e-4 || max_y <= min_y + 1e-4 || max_z <= min_z + 1e-4 {
                return Err("wall_thickness exceeds box dimensions");
            }
            create_trimmed_box(
                tbrep,
                DVec3::new(min_x, min_y, min_z),
                DVec3::new(max_x, max_y, max_z),
                cavity_feat,
            )
        }
        _ => return Err("shell_trimmed_solid supports Cylinder, Cone, Sphere, and Box primitives"),
    };

    Ok(curved_boolean_op(
        tbrep,
        solid,
        &cavity,
        BooleanOp::Difference,
        ssi_cfg,
        feature,
    ))
}

#[cfg(test)]
mod tests {
    use std::f64::consts::PI;

    use crate::curved_boolean::{create_trimmed_cone, create_trimmed_cylinder, validate_trimmed_solid};

    use super::*;

    #[test]
    fn curved_shelling_cylinder_cup_pipe_and_conical_funnel_match_exact_volumes() {
        let mut tbrep = TrimmedBRep::new();
        let r = 2.0;
        let h = 4.0;
        let t = 0.3;

        // 1. Thin-walled Cylindrical Cup (open top cap)
        let cyl = create_trimmed_cylinder(&mut tbrep, DVec3::ZERO, r, h, FeatureId(1));
        let top_cap = cyl.faces[1];
        let cup = shell_trimmed_solid(
            &mut tbrep,
            &cyl,
            &[top_cap],
            t,
            SsiConfig::default(),
            FeatureId(2),
        )
        .expect("cylinder cup shell succeeds");
        let rep_cup = validate_trimmed_solid(&mut tbrep, &cup, 24, 16, 0.08);
        let exact_cup = PI * r * r * h - PI * (r - t).powi(2) * (h - t);
        assert!(
            (rep_cup.signed_volume - exact_cup).abs() / exact_cup < 0.025,
            "Cyl cup volume mismatch: got {:.6}, exact {exact_cup:.6} (faces={})",
            rep_cup.signed_volume,
            rep_cup.face_count
        );

        // 2. Open-ended Cylindrical Pipe (both caps removed!)
        let bot_cap = cyl.faces[2];
        let pipe = shell_trimmed_solid(
            &mut tbrep,
            &cyl,
            &[top_cap, bot_cap],
            t,
            SsiConfig::default(),
            FeatureId(3),
        )
        .expect("cylinder pipe shell succeeds");
        let rep_pipe = validate_trimmed_solid(&mut tbrep, &pipe, 24, 16, 0.08);
        let exact_pipe = PI * (r * r - (r - t).powi(2)) * h;
        assert!(
            (rep_pipe.signed_volume - exact_pipe).abs() / exact_pipe < 0.025,
            "Cyl pipe volume mismatch: got {:.6}, exact {exact_pipe:.6}",
            rep_pipe.signed_volume
        );

        // 3. Thin-walled Conical Cup (open base cap at z = 4.0)
        let half_ang = 0.45;
        let cone = create_trimmed_cone(&mut tbrep, DVec3::ZERO, half_ang, h, FeatureId(4));
        let base_cap = cone.faces[1];
        let funnel = shell_trimmed_solid(
            &mut tbrep,
            &cone,
            &[base_cap],
            t,
            SsiConfig::default(),
            FeatureId(5),
        )
        .expect("conical cup shell succeeds");
        let rep_cone = validate_trimmed_solid(&mut tbrep, &funnel, 24, 16, 0.08);
        let r_out = h * half_ang.tan();
        let h_in = h - t / half_ang.sin();
        let r_in = h_in * half_ang.tan();
        let exact_cone = (PI / 3.0) * (r_out * r_out * h - r_in * r_in * h_in);
        assert!(
            (rep_cone.signed_volume - exact_cone).abs() / exact_cone < 0.03,
            "Conical cup volume mismatch: got {:.6}, exact {exact_cone:.6}",
            rep_cone.signed_volume
        );
    }
}
