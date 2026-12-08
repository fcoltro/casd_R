use kernel_brep::{BRep, SolidId};
use kernel_math::{DVec3, solve_spd_multi_rhs};

use crate::transform::RigidTransform;

/// Strongly-typed handle to a reusable `PartDefinition` inside an `Assembly`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct PartId(pub usize);

/// Strongly-typed handle to a placed `PartInstance` inside an `Assembly`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct InstanceId(pub usize);

/// Reusable 3D CAD solid part definition stored in an assembly.
#[derive(Debug, Clone)]
pub struct PartDefinition {
    pub name: String,
    pub brep: BRep,
    pub solid: SolidId,
}

/// Placed instance of a `PartDefinition` carrying its live `SE(3)` world transform,
/// optional display RGB color, and optional sub-assembly group name (STEP AP242 hierarchy).
#[derive(Debug, Clone)]
pub struct PartInstance {
    pub name: String,
    pub part: PartId,
    pub transform: RigidTransform,
    pub grounded: bool,
    pub color: [f32; 3],
    pub sub_assembly: Option<String>,
}

/// Industrial 3D mechanical assembly & kinematic mate constraints solved over `SE(3)`.
#[derive(Debug, Clone)]
pub enum Mate3D {
    /// Ball-joint / point-to-point coincidence: `T_a(pt_a) == T_b(pt_b)`.
    CoincidentPoints {
        inst_a: InstanceId,
        pt_a: DVec3,
        inst_b: InstanceId,
        pt_b: DVec3,
    },
    /// Planar face mate: places plane `(origin_b, normal_b)` at signed `offset` from `(origin_a, normal_a)`,
    /// with normals anti-aligned (face-to-face contact) when `anti_aligned == true` or aligned (flush).
    CoincidentPlanes {
        inst_a: InstanceId,
        origin_a: DVec3,
        normal_a: DVec3,
        inst_b: InstanceId,
        origin_b: DVec3,
        normal_b: DVec3,
        anti_aligned: bool,
        offset: f64,
    },
    /// Coaxial cylindrical / revolute mate: aligns axes and places `origin_b` on axis `(origin_a, axis_a)`.
    ConcentricAxes {
        inst_a: InstanceId,
        origin_a: DVec3,
        axis_a: DVec3,
        inst_b: InstanceId,
        origin_b: DVec3,
        axis_b: DVec3,
        aligned: bool,
    },
    /// Prescribes exact 3D Euclidean distance `||T_a(pt_a) - T_b(pt_b)|| == distance`.
    DistancePoints {
        inst_a: InstanceId,
        pt_a: DVec3,
        inst_b: InstanceId,
        pt_b: DVec3,
        distance: f64,
    },
    /// Prescribes angle between two local axes in world space (`cos(angle)` constraint).
    AngleAxes {
        inst_a: InstanceId,
        axis_a: DVec3,
        inst_b: InstanceId,
        axis_b: DVec3,
        radians: f64,
    },
    /// Kinematic rotary motor / angle driver setting `inst`'s rotation angle around `world_axis`
    /// measured from `world_ref_dir` to `inst.transform_dir(local_ref_dir)`.
    DriveAngle {
        inst: InstanceId,
        local_ref_dir: DVec3,
        world_axis: DVec3,
        world_ref_dir: DVec3,
        angle_rad: f64,
    },
    /// Kinematic gear / belt ratio coupling `θ_b == ratio * θ_a + phase_offset` around each part's axis!
    GearRatio {
        inst_a: InstanceId,
        local_ref_a: DVec3,
        world_axis_a: DVec3,
        world_ref_a: DVec3,
        inst_b: InstanceId,
        local_ref_b: DVec3,
        world_axis_b: DVec3,
        world_ref_b: DVec3,
        ratio: f64,
        phase_offset: f64,
    },
    /// Kinematic rack-and-pinion coupling linear travel of `inst_b` along `slide_axis_b`
    /// to rotation angle `θ_a` of pinion `inst_a`: `Δs == pitch_radius * θ_a + linear_offset`.
    RackAndPinion {
        inst_a: InstanceId,
        local_ref_a: DVec3,
        world_axis_a: DVec3,
        world_ref_a: DVec3,
        origin_a: DVec3,
        inst_b: InstanceId,
        origin_b: DVec3,
        slide_axis_b: DVec3,
        pitch_radius: f64,
        linear_offset: f64,
    },
    /// Inequality linear stroke limit keeping signed projection `(T_b(origin_b) - T_a(origin_a))·axis`
    /// strictly inside `[min_offset, max_offset]`.
    SliderLimit {
        inst_a: InstanceId,
        origin_a: DVec3,
        axis_a: DVec3,
        inst_b: InstanceId,
        origin_b: DVec3,
        min_offset: f64,
        max_offset: f64,
    },
    /// Inequality angular stroke limit keeping `inst`'s signed angle around `world_axis`
    /// strictly inside `[min_rad, max_rad]`.
    RevoluteLimit {
        inst: InstanceId,
        local_ref_dir: DVec3,
        world_axis: DVec3,
        world_ref_dir: DVec3,
        min_rad: f64,
        max_rad: f64,
    },
}

/// Convergence & DOF report returned by `Assembly::solve`.
#[derive(Debug, Clone, Copy)]
pub struct AssemblySolveReport {
    pub converged: bool,
    pub iterations: usize,
    pub max_residual: f64,
    pub free_dofs: usize,
    pub constraint_equations: usize,
}

/// Complete multi-part 3D CAD Assembly with reusable `PartDefinition`s, `SE(3)` `PartInstance`s,
/// mechanical & kinematic `Mate3D`s, and a Lie-algebra Levenberg–Marquardt solver.
#[derive(Debug, Clone, Default)]
pub struct Assembly {
    pub name: String,
    pub parts: Vec<PartDefinition>,
    pub instances: Vec<PartInstance>,
    pub mates: Vec<Mate3D>,
}

#[inline]
fn signed_axis_angle(world_dir: DVec3, world_axis: DVec3, world_ref: DVec3) -> f64 {
    let ax = world_axis.normalize();
    let ref_u = (world_ref - ax * world_ref.dot(ax)).normalize();
    let proj = world_dir - ax * world_dir.dot(ax);
    let len = proj.length();
    if len < 1e-12 {
        return 0.0;
    }
    let p = proj / len;
    let s = ref_u.cross(p).dot(ax);
    let c = ref_u.dot(p);
    s.atan2(c)
}

#[inline]
fn wrap_angle_pi(a: f64) -> f64 {
    a.sin().atan2(a.cos())
}

impl Assembly {
    pub fn new(name: impl Into<String>) -> Self {
        Self {
            name: name.into(),
            parts: Vec::new(),
            instances: Vec::new(),
            mates: Vec::new(),
        }
    }

    pub fn add_part(&mut self, name: impl Into<String>, brep: BRep, solid: SolidId) -> PartId {
        let id = PartId(self.parts.len());
        self.parts.push(PartDefinition {
            name: name.into(),
            brep,
            solid,
        });
        id
    }

    pub fn add_instance(
        &mut self,
        name: impl Into<String>,
        part: PartId,
        transform: RigidTransform,
        grounded: bool,
    ) -> InstanceId {
        self.add_instance_styled(name, part, transform, grounded, [0.58, 0.64, 0.72], None)
    }

    pub fn add_instance_styled(
        &mut self,
        name: impl Into<String>,
        part: PartId,
        transform: RigidTransform,
        grounded: bool,
        color: [f32; 3],
        sub_assembly: Option<String>,
    ) -> InstanceId {
        let id = InstanceId(self.instances.len());
        self.instances.push(PartInstance {
            name: name.into(),
            part,
            transform,
            grounded,
            color,
            sub_assembly,
        });
        id
    }

    /// Returns `(total_free_dofs, constraint_equations, estimated_remaining_dofs)`.
    pub fn active_dof_summary(&self) -> (usize, usize, usize) {
        let free = self.instances.iter().filter(|i| !i.grounded).count() * 6;
        let transforms: Vec<RigidTransform> =
            self.instances.iter().map(|inst| inst.transform).collect();
        let mut r = Vec::new();
        self.eval_residuals(&transforms, &mut r);
        let eqs = r.len();
        (free, eqs, free.saturating_sub(eqs))
    }

    pub fn add_mate(&mut self, mate: Mate3D) -> usize {
        let idx = self.mates.len();
        self.mates.push(mate);
        idx
    }

    /// Evaluates the full nonlinear 3D mate residual vector `r(T)` for a slice of world transforms.
    pub fn eval_residuals(&self, transforms: &[RigidTransform], out: &mut Vec<f64>) {
        out.clear();
        for mate in &self.mates {
            match *mate {
                Mate3D::CoincidentPoints {
                    inst_a,
                    pt_a,
                    inst_b,
                    pt_b,
                } => {
                    let wa = transforms[inst_a.0].transform_point(pt_a);
                    let wb = transforms[inst_b.0].transform_point(pt_b);
                    let d = wa - wb;
                    out.push(d.x);
                    out.push(d.y);
                    out.push(d.z);
                }
                Mate3D::CoincidentPlanes {
                    inst_a,
                    origin_a,
                    normal_a,
                    inst_b,
                    origin_b,
                    normal_b,
                    anti_aligned,
                    offset,
                } => {
                    let pa = transforms[inst_a.0].transform_point(origin_a);
                    let na = transforms[inst_a.0].transform_dir(normal_a).normalize();
                    let pb = transforms[inst_b.0].transform_point(origin_b);
                    let nb = transforms[inst_b.0].transform_dir(normal_b).normalize();
                    let target_nb = if anti_aligned { -nb } else { nb };
                    let align = na - target_nb;
                    out.push((pb - pa).dot(na) - offset);
                    out.push(align.x);
                    out.push(align.y);
                    out.push(align.z);
                }
                Mate3D::ConcentricAxes {
                    inst_a,
                    origin_a,
                    axis_a,
                    inst_b,
                    origin_b,
                    axis_b,
                    aligned,
                } => {
                    let pa = transforms[inst_a.0].transform_point(origin_a);
                    let aa = transforms[inst_a.0].transform_dir(axis_a).normalize();
                    let pb = transforms[inst_b.0].transform_point(origin_b);
                    let ab = transforms[inst_b.0].transform_dir(axis_b).normalize();
                    let target_ab = if aligned { ab } else { -ab };
                    let align = aa - target_ab;
                    let d = pb - pa;
                    let d_perp = d - aa * d.dot(aa);
                    out.push(align.x);
                    out.push(align.y);
                    out.push(align.z);
                    out.push(d_perp.x);
                    out.push(d_perp.y);
                    out.push(d_perp.z);
                }
                Mate3D::DistancePoints {
                    inst_a,
                    pt_a,
                    inst_b,
                    pt_b,
                    distance,
                } => {
                    let wa = transforms[inst_a.0].transform_point(pt_a);
                    let wb = transforms[inst_b.0].transform_point(pt_b);
                    let len = ((wa - wb).length_squared() + 1e-24).sqrt();
                    out.push(len - distance);
                }
                Mate3D::AngleAxes {
                    inst_a,
                    axis_a,
                    inst_b,
                    axis_b,
                    radians,
                } => {
                    let aa = transforms[inst_a.0].transform_dir(axis_a).normalize();
                    let ab = transforms[inst_b.0].transform_dir(axis_b).normalize();
                    out.push(aa.dot(ab) - radians.cos());
                }
                Mate3D::DriveAngle {
                    inst,
                    local_ref_dir,
                    world_axis,
                    world_ref_dir,
                    angle_rad,
                } => {
                    let wd = transforms[inst.0].transform_dir(local_ref_dir);
                    let theta = signed_axis_angle(wd, world_axis, world_ref_dir);
                    out.push(wrap_angle_pi(theta - angle_rad));
                }
                Mate3D::GearRatio {
                    inst_a,
                    local_ref_a,
                    world_axis_a,
                    world_ref_a,
                    inst_b,
                    local_ref_b,
                    world_axis_b,
                    world_ref_b,
                    ratio,
                    phase_offset,
                } => {
                    let wa = transforms[inst_a.0].transform_dir(local_ref_a);
                    let wb = transforms[inst_b.0].transform_dir(local_ref_b);
                    let ta = signed_axis_angle(wa, world_axis_a, world_ref_a);
                    let tb = signed_axis_angle(wb, world_axis_b, world_ref_b);
                    out.push(wrap_angle_pi(tb - (ratio * ta + phase_offset)));
                }
                Mate3D::RackAndPinion {
                    inst_a,
                    local_ref_a,
                    world_axis_a,
                    world_ref_a,
                    origin_a,
                    inst_b,
                    origin_b,
                    slide_axis_b,
                    pitch_radius,
                    linear_offset,
                } => {
                    let wa = transforms[inst_a.0].transform_dir(local_ref_a);
                    let ta = signed_axis_angle(wa, world_axis_a, world_ref_a);
                    let pa = transforms[inst_a.0].transform_point(origin_a);
                    let pb = transforms[inst_b.0].transform_point(origin_b);
                    let s_ax = transforms[inst_b.0].transform_dir(slide_axis_b).normalize();
                    let cur_s = (pb - pa).dot(s_ax);
                    let target_s = pitch_radius * ta + linear_offset;
                    out.push(cur_s - target_s);
                }
                Mate3D::SliderLimit {
                    inst_a,
                    origin_a,
                    axis_a,
                    inst_b,
                    origin_b,
                    min_offset,
                    max_offset,
                } => {
                    let pa = transforms[inst_a.0].transform_point(origin_a);
                    let ax = transforms[inst_a.0].transform_dir(axis_a).normalize();
                    let pb = transforms[inst_b.0].transform_point(origin_b);
                    let s = (pb - pa).dot(ax);
                    let lo = min_offset.min(max_offset);
                    let hi = min_offset.max(max_offset);
                    if s < lo {
                        out.push(s - lo);
                    } else if s > hi {
                        out.push(s - hi);
                    } else {
                        out.push(0.0);
                    }
                }
                Mate3D::RevoluteLimit {
                    inst,
                    local_ref_dir,
                    world_axis,
                    world_ref_dir,
                    min_rad,
                    max_rad,
                } => {
                    let wd = transforms[inst.0].transform_dir(local_ref_dir);
                    let theta = signed_axis_angle(wd, world_axis, world_ref_dir);
                    let lo = min_rad.min(max_rad);
                    let hi = min_rad.max(max_rad);
                    if theta < lo {
                        out.push(theta - lo);
                    } else if theta > hi {
                        out.push(theta - hi);
                    } else {
                        out.push(0.0);
                    }
                }
            }
        }
    }

    /// Solves all 3D assembly mates & kinematic couplings simultaneously using a damped
    /// **SE(3) Lie-Algebra Levenberg–Marquardt** optimizer (strictly orthonormal `SO(3)` at every step!).
    pub fn solve(&mut self, max_iterations: usize, residual_tol: f64) -> AssemblySolveReport {
        let free_insts: Vec<usize> = self
            .instances
            .iter()
            .enumerate()
            .filter_map(|(i, inst)| if inst.grounded { None } else { Some(i) })
            .collect();
        let n = free_insts.len() * 6;
        let mut transforms: Vec<RigidTransform> =
            self.instances.iter().map(|inst| inst.transform).collect();

        let mut r = Vec::new();
        self.eval_residuals(&transforms, &mut r);
        let m = r.len();
        let max_res = |v: &[f64]| v.iter().map(|x| x.abs()).fold(0.0_f64, f64::max);
        let cost = |v: &[f64]| 0.5 * v.iter().map(|x| x * x).sum::<f64>();

        if n == 0 || m == 0 || max_res(&r) <= residual_tol {
            return AssemblySolveReport {
                converged: max_res(&r) <= residual_tol,
                iterations: 0,
                max_residual: max_res(&r),
                free_dofs: n,
                constraint_equations: m,
            };
        }

        let mut cur_cost = cost(&r);
        let mut lambda = 1e-3_f64;
        let mut jac = vec![0.0_f64; m * n];
        let mut r_plus = Vec::with_capacity(m);
        let mut r_minus = Vec::with_capacity(m);
        let mut jtj = vec![0.0_f64; n * n];
        let mut jtr = vec![0.0_f64; n];
        let mut h_mat = vec![0.0_f64; n * n];
        let mut trial_t = transforms.clone();
        let mut r_trial = Vec::with_capacity(m);
        let mut iters = 0usize;

        let apply_single_dof = |t: RigidTransform, local_dof: usize, delta: f64| -> RigidTransform {
            let mut w = DVec3::ZERO;
            let mut dt = DVec3::ZERO;
            match local_dof {
                0 => w.x = delta,
                1 => w.y = delta,
                2 => w.z = delta,
                3 => dt.x = delta,
                4 => dt.y = delta,
                _ => dt.z = delta,
            }
            t.apply_twist(w, dt)
        };

        for iter in 1..=max_iterations {
            iters = iter;
            let h = 1e-6;
            let inv_2h = 0.5 / h;

            // Central-difference Jacobian directly in the se(3) Lie-algebra tangent space!
            for (fi, &inst_idx) in free_insts.iter().enumerate() {
                let saved = transforms[inst_idx];
                for local_dof in 0..6 {
                    let col = fi * 6 + local_dof;
                    transforms[inst_idx] = apply_single_dof(saved, local_dof, h);
                    self.eval_residuals(&transforms, &mut r_plus);
                    transforms[inst_idx] = apply_single_dof(saved, local_dof, -h);
                    self.eval_residuals(&transforms, &mut r_minus);
                    transforms[inst_idx] = saved;
                    for row in 0..m {
                        jac[row * n + col] = (r_plus[row] - r_minus[row]) * inv_2h;
                    }
                }
            }

            jtj.fill(0.0);
            jtr.fill(0.0);
            for (row, &rv) in r.iter().enumerate() {
                let off = row * n;
                for i in 0..n {
                    let ji = jac[off + i];
                    if ji == 0.0 {
                        continue;
                    }
                    jtr[i] -= ji * rv;
                    for j in i..n {
                        jtj[i * n + j] += ji * jac[off + j];
                    }
                }
            }
            for i in 0..n {
                for j in 0..i {
                    jtj[i * n + j] = jtj[j * n + i];
                }
            }

            let mut accepted = false;
            for _ in 0..14 {
                h_mat.copy_from_slice(&jtj);
                let iso = (lambda * 1e-6).max(1e-10);
                for i in 0..n {
                    h_mat[i * n + i] += lambda * jtj[i * n + i].max(1e-8) + iso;
                }
                let Ok(dxi) = solve_spd_multi_rhs(n, 1, &h_mat, &jtr) else {
                    lambda *= 10.0;
                    continue;
                };

                // Retract tangent update dxi onto SE(3) via Rodrigues exponential map
                trial_t.copy_from_slice(&transforms);
                for (fi, &inst_idx) in free_insts.iter().enumerate() {
                    let off = fi * 6;
                    let omega = DVec3::new(dxi[off], dxi[off + 1], dxi[off + 2]);
                    let dt = DVec3::new(dxi[off + 3], dxi[off + 4], dxi[off + 5]);
                    trial_t[inst_idx] = transforms[inst_idx].apply_twist(omega, dt);
                }

                self.eval_residuals(&trial_t, &mut r_trial);
                let trial_cost = cost(&r_trial);
                if trial_cost < cur_cost {
                    transforms.copy_from_slice(&trial_t);
                    r.copy_from_slice(&r_trial);
                    cur_cost = trial_cost;
                    lambda = (lambda * 0.3).max(1e-12);
                    accepted = true;
                    break;
                } else {
                    lambda = (lambda * 4.0).min(1e10);
                }
            }

            if !accepted || max_res(&r) <= residual_tol {
                break;
            }
        }

        for (inst, t) in self.instances.iter_mut().zip(transforms) {
            inst.transform = t;
        }
        let final_res = max_res(&r);
        AssemblySolveReport {
            converged: final_res <= residual_tol,
            iterations: iters,
            max_residual: final_res,
            free_dofs: n,
            constraint_equations: m,
        }
    }
}
