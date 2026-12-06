use kernel_math::{DVec3, IntervalBox3};

use crate::solver::{Assembly, InstanceId, Mate3D};

/// Single evaluated kinematic station along a motor-driven 3D assembly sweep.
#[derive(Debug, Clone, Copy)]
pub struct KinematicStation {
    pub angle_rad: f64,
    pub position: DVec3,
    pub velocity: DVec3,
    pub acceleration: DVec3,
    pub speed: f64,
    pub accel_mag: f64,
    pub converged: bool,
}

/// Complete velocity, acceleration & workspace reachability envelope report for a 3D mechanism.
#[derive(Debug, Clone)]
pub struct KinematicSweepReport {
    pub stations: Vec<KinematicStation>,
    pub reachable_count: usize,
    pub total_steps: usize,
    pub reachability_bbox: IntervalBox3,
    pub max_speed: f64,
    pub max_acceleration: f64,
}

/// Evaluates a driven 3D mechanism across `[start_angle, end_angle]` at constant angular velocity
/// `omega_rad_s` on `Mate3D::DriveAngle` (`drive_mate_idx`), computing exact world-space position,
/// 2nd-order central-difference velocity (`v = (dx/dθ) * ω`) and acceleration (`a = (d²x/dθ²) * ω²`)
/// of `probe_local_pt` on `probe_inst`, plus its 3D workspace reachability bounding box!
#[allow(clippy::too_many_arguments)]
pub fn evaluate_kinematic_sweep(
    asm: &Assembly,
    drive_mate_idx: usize,
    probe_inst: InstanceId,
    probe_local_pt: DVec3,
    start_angle: f64,
    end_angle: f64,
    omega_rad_s: f64,
    steps: usize,
) -> KinematicSweepReport {
    let n = steps.max(3);
    let mut work = asm.clone();
    let d_theta = 1e-4_f64;

    let solve_at = |model: &mut Assembly, theta: f64| -> Option<DVec3> {
        if let Some(Mate3D::DriveAngle { angle_rad, .. }) = model.mates.get_mut(drive_mate_idx) {
            *angle_rad = theta;
        } else {
            return None;
        }
        let rep = model.solve(80, 1e-11);
        if !rep.converged {
            return None;
        }
        let inst = model.instances.get(probe_inst.0)?;
        Some(inst.transform.transform_point(probe_local_pt))
    };

    let mut stations = Vec::with_capacity(n);
    let mut reachable_pts = Vec::with_capacity(n);
    let mut max_speed = 0.0_f64;
    let mut max_accel = 0.0_f64;

    for k in 0..n {
        let theta = start_angle + (end_angle - start_angle) * (k as f64) / ((n - 1) as f64);
        let Some(p0) = solve_at(&mut work, theta) else {
            stations.push(KinematicStation {
                angle_rad: theta,
                position: DVec3::ZERO,
                velocity: DVec3::ZERO,
                acceleration: DVec3::ZERO,
                speed: 0.0,
                accel_mag: 0.0,
                converged: false,
            });
            continue;
        };

        // Central finite-difference Jacobian derivatives around converged pose `work`
        let mut w_plus = work.clone();
        let mut w_minus = work.clone();
        let p_plus = solve_at(&mut w_plus, theta + d_theta).unwrap_or(p0);
        let p_minus = solve_at(&mut w_minus, theta - d_theta).unwrap_or(p0);

        let dx_dtheta = (p_plus - p_minus) / (2.0 * d_theta);
        let d2x_dtheta2 = (p_plus - p0 * 2.0 + p_minus) / (d_theta * d_theta);

        let velocity = dx_dtheta * omega_rad_s;
        let acceleration = d2x_dtheta2 * (omega_rad_s * omega_rad_s);
        let speed = velocity.length();
        let accel_mag = acceleration.length();

        max_speed = max_speed.max(speed);
        max_accel = max_accel.max(accel_mag);
        reachable_pts.push(p0);

        stations.push(KinematicStation {
            angle_rad: theta,
            position: p0,
            velocity,
            acceleration,
            speed,
            accel_mag,
            converged: true,
        });
    }

    let reachability_bbox = if reachable_pts.is_empty() {
        IntervalBox3::from_points(&[DVec3::ZERO])
    } else {
        IntervalBox3::from_points(&reachable_pts)
    };

    KinematicSweepReport {
        reachable_count: reachable_pts.len(),
        total_steps: n,
        stations,
        reachability_bbox,
        max_speed,
        max_acceleration: max_accel,
    }
}
