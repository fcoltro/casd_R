//! Rigid-Body 3D Assembly, Kinematics, BVH Collision/Clearance & STEP AP242 Assembly Engine
//! for Aether Kernel (pure Rust Edition 2024, `#![forbid(unsafe_code)]`, zero external deps):
//! - Exact `SE(3)` rigid transforms with Rodrigues `SO(3)` exponential map (`RigidTransform`)
//! - 3D Mechanical & Kinematic Mates (`CoincidentPoints`, `CoincidentPlanes`, `ConcentricAxes`,
//!   `DistancePoints`, `AngleAxes`, `DriveAngle`, `GearRatio`)
//! - Damped `se(3)` Lie-Algebra Levenberg–Marquardt 3D Assembly Solver (`Assembly::solve`)
//! - BVH-accelerated triangle-triangle interference & exact minimum clearance (`check_assembly_interference`)
//! - ISO 10303-21 STEP AP242 `NEXT_ASSEMBLY_USAGE_OCCURRENCE` Assembly Export & Import

pub mod collision;
pub mod kinematics;
pub mod solver;
pub mod step_assembly;
pub mod tolerance;
pub mod transform;

pub use collision::{
    PairInterferenceReport, check_assembly_interference, check_world_meshes_interference,
};
pub use kinematics::{KinematicStation, KinematicSweepReport, evaluate_kinematic_sweep};
pub use solver::{
    Assembly, AssemblySolveReport, InstanceId, Mate3D, PartDefinition, PartId, PartInstance,
};
pub use step_assembly::{
    ImportedOccurrence, ImportedStepAssembly, export_assembly_step, import_assembly_step,
};
pub use tolerance::{
    AssemblyMonteCarloReport, MatePerturbation, ToleranceDimension, ToleranceStackReport,
    Xoshiro256PlusPlus, analyze_tolerance_stack, run_assembly_mate_monte_carlo,
};
pub use transform::RigidTransform;

#[cfg(test)]
mod tests {
    use std::f64::consts::{FRAC_PI_2, FRAC_PI_3, PI};

    use kernel_brep::{BRep, FeatureId};
    use kernel_math::DVec3;

    use super::*;

    #[test]
    fn se3_assembly_solver_solves_concentric_planar_and_gear_ratio_kinematics() {
        let mut brep_base = BRep::new();
        let base_s = brep_base.create_box(DVec3::ZERO, DVec3::new(6.0, 4.0, 1.0), FeatureId(1));

        let mut brep_gear = BRep::new();
        let gear_s = brep_gear
            .create_cylinder(DVec3::ZERO, DVec3::Z, 0.9, 1.0, 24, FeatureId(2))
            .unwrap();

        let mut asm = Assembly::new("gearbox_drive");
        let p_base = asm.add_part("housing", brep_base, base_s);
        let p_gear = asm.add_part("gear", brep_gear, gear_s);

        let housing = asm.add_instance("housing_1", p_base, RigidTransform::IDENTITY, true);
        // Perturbed initial poses for Gear A (center target (2, 2, 1)) and Gear B (center target (4, 2, 1))
        let gear_a = asm.add_instance(
            "gear_a",
            p_gear,
            RigidTransform::from_translation(DVec3::new(1.5, 2.4, 2.3))
                .compose(&RigidTransform::from_axis_angle(DVec3::new(1.0, 0.3, 0.2), 0.35)),
            false,
        );
        let gear_b = asm.add_instance(
            "gear_b",
            p_gear,
            RigidTransform::from_translation(DVec3::new(4.6, 1.5, 1.8))
                .compose(&RigidTransform::from_axis_angle(DVec3::new(0.2, 1.0, 0.1), -0.4)),
            false,
        );

        // Mate Gear A bottom face (z=0, -Z) flush against housing top face (z=1, +Z), concentric at (2, 2, 1)
        asm.add_mate(Mate3D::CoincidentPlanes {
            inst_a: housing,
            origin_a: DVec3::new(2.0, 2.0, 1.0),
            normal_a: DVec3::Z,
            inst_b: gear_a,
            origin_b: DVec3::ZERO,
            normal_b: -DVec3::Z,
            anti_aligned: true,
            offset: 0.0,
        });
        asm.add_mate(Mate3D::ConcentricAxes {
            inst_a: housing,
            origin_a: DVec3::new(2.0, 2.0, 1.0),
            axis_a: DVec3::Z,
            inst_b: gear_a,
            origin_b: DVec3::ZERO,
            axis_b: DVec3::Z,
            aligned: true,
        });

        // Mate Gear B flush on housing top face, concentric at (4, 2, 1)
        asm.add_mate(Mate3D::CoincidentPlanes {
            inst_a: housing,
            origin_a: DVec3::new(4.0, 2.0, 1.0),
            normal_a: DVec3::Z,
            inst_b: gear_b,
            origin_b: DVec3::ZERO,
            normal_b: -DVec3::Z,
            anti_aligned: true,
            offset: 0.0,
        });
        asm.add_mate(Mate3D::ConcentricAxes {
            inst_a: housing,
            origin_a: DVec3::new(4.0, 2.0, 1.0),
            axis_a: DVec3::Z,
            inst_b: gear_b,
            origin_b: DVec3::ZERO,
            axis_b: DVec3::Z,
            aligned: true,
        });

        // Drive Gear A to θ_a = 60° (π/3) and couple Gear B with exact gear ratio -2.0 (opposite rotation, 2x speed!)
        asm.add_mate(Mate3D::DriveAngle {
            inst: gear_a,
            local_ref_dir: DVec3::X,
            world_axis: DVec3::Z,
            world_ref_dir: DVec3::X,
            angle_rad: FRAC_PI_3,
        });
        asm.add_mate(Mate3D::GearRatio {
            inst_a: gear_a,
            local_ref_a: DVec3::X,
            world_axis_a: DVec3::Z,
            world_ref_a: DVec3::X,
            inst_b: gear_b,
            local_ref_b: DVec3::X,
            world_axis_b: DVec3::Z,
            world_ref_b: DVec3::X,
            ratio: -2.0,
            phase_offset: 0.0,
        });

        let rep = asm.solve(80, 1e-11);
        assert!(
            rep.converged && rep.max_residual < 1e-11,
            "SE(3) assembly solve failed: {rep:?}"
        );

        let ta = asm.instances[gear_a.0].transform;
        let tb = asm.instances[gear_b.0].transform;
        assert!((ta.translation - DVec3::new(2.0, 2.0, 1.0)).length() < 1e-10);
        assert!((tb.translation - DVec3::new(4.0, 2.0, 1.0)).length() < 1e-10);
        // Gear A rotated +60° around Z -> local X maps to (cos 60°, sin 60°, 0)
        let xa = ta.transform_dir(DVec3::X);
        assert!((xa - DVec3::new(FRAC_PI_3.cos(), FRAC_PI_3.sin(), 0.0)).length() < 1e-10);
        // Gear B rotated -120° around Z -> local X maps to (cos -120°, sin -120°, 0)
        let xb = tb.transform_dir(DVec3::X);
        let ang_b = -2.0 * FRAC_PI_3;
        assert!((xb - DVec3::new(ang_b.cos(), ang_b.sin(), 0.0)).length() < 1e-10);

        // BVH collision & clearance check: Gear A (R=0.9 at x=2) and Gear B (R=0.9 at x=4)
        // must have ZERO interference and exact clearance ≈ 2.0 - 1.8 = 0.20 (and 0.0 flush on housing)!
        let col = check_assembly_interference(&asm, 1e-4);
        assert!(
            col.iter().all(|c| !c.interfering),
            "Valid mated gearbox reported false interference: {col:?}"
        );
        let gear_pair = col
            .iter()
            .find(|c| c.inst_a == gear_a && c.inst_b == gear_b)
            .expect("gear_a vs gear_b report present");
        assert!(
            (gear_pair.min_clearance - 0.2).abs() < 0.03,
            "Gear clearance expected ~0.20, got {:.4}",
            gear_pair.min_clearance
        );

        // Push Gear B into volumetric overlap with Gear A -> BVH MUST detect interference!
        asm.instances[gear_b.0].transform.translation.x = 3.2;
        let col_hit = check_assembly_interference(&asm, 1e-4);
        let hit_pair = col_hit
            .iter()
            .find(|c| c.inst_a == gear_a && c.inst_b == gear_b)
            .unwrap();
        assert!(hit_pair.interfering && hit_pair.intersecting_triangle_pairs > 0);

        // Restore solved pose and round-trip through ISO 10303-21 STEP AP242 assembly export/import!
        asm.instances[gear_b.0].transform = tb;
        let step = export_assembly_step(&asm);
        assert!(step.contains("NEXT_ASSEMBLY_USAGE_OCCURRENCE"));
        assert!(step.contains("ITEM_DEFINED_TRANSFORMATION"));
        assert!(step.contains("CONTEXT_DEPENDENT_SHAPE_REPRESENTATION"));

        let imported = import_assembly_step(&step).expect("import STEP assembly");
        assert_eq!(imported.assembly_name, "gearbox_drive");
        assert_eq!(imported.occurrences.len(), 3);
        assert!(imported.occurrences[1].transform.approx_dist(&ta) < 1e-9);
        assert!(imported.occurrences[2].transform.approx_dist(&tb) < 1e-9);
        let _ = (FRAC_PI_2, PI);
    }

    #[test]
    fn tolerance_stackup_rss_monte_carlo_and_kinematic_velocity_acceleration_match_analytics() {
        // 1. 1D Tolerance stack-up: Housing pocket (50.0 ± 0.15) - Gear1 (20.0 ± 0.06) - Gear2 (29.5 ± 0.08)
        //    Nominal gap = 0.50 mm, WC = [0.21, 0.79], RSS σ = sqrt(0.05^2 + 0.02^2 + (0.08/3)^2)
        let dims = [
            ToleranceDimension::symmetric("housing_pocket", 50.0, 0.15, 1.0),
            ToleranceDimension::symmetric("gear_a_width", 20.0, 0.06, -1.0),
            ToleranceDimension::symmetric("gear_b_width", 29.5, 0.08, -1.0),
        ];
        let rep = analyze_tolerance_stack(&dims, Some((0.10, 0.90)), 10_000, 42);
        assert!((rep.nominal_gap - 0.50).abs() < 1e-12);
        assert!((rep.worst_case_min - 0.21).abs() < 1e-12);
        assert!((rep.worst_case_max - 0.79).abs() < 1e-12);
        assert!((rep.mc_mean - 0.50).abs() < 0.005);
        assert!((rep.mc_std_dev - rep.rss_std_dev).abs() / rep.rss_std_dev < 0.05);
        assert!(rep.cpk.unwrap() > 2.0 && rep.yield_pct > 99.9);

        // 2. Kinematic velocity & acceleration on a driven rotary crank arm (r = 2.0, ω = 10 rad/s)
        //    Exact circular motion: |v| = r*ω = 20.0, |a| = r*ω² = 200.0 at every angle!
        let mut b_base = BRep::new();
        let s_base = b_base.create_box(DVec3::ZERO, DVec3::new(1.0, 1.0, 1.0), FeatureId(1));
        let mut b_arm = BRep::new();
        let s_arm = b_arm.create_box(DVec3::ZERO, DVec3::new(2.0, 0.2, 0.2), FeatureId(2));
        let mut asm = Assembly::new("rotary_arm");
        let p_b = asm.add_part("base", b_base, s_base);
        let p_a = asm.add_part("arm", b_arm, s_arm);
        let ib = asm.add_instance("base_1", p_b, RigidTransform::IDENTITY, true);
        let ia = asm.add_instance("arm_1", p_a, RigidTransform::IDENTITY, false);
        asm.add_mate(Mate3D::CoincidentPoints {
            inst_a: ib,
            pt_a: DVec3::ZERO,
            inst_b: ia,
            pt_b: DVec3::ZERO,
        });
        asm.add_mate(Mate3D::ConcentricAxes {
            inst_a: ib,
            origin_a: DVec3::ZERO,
            axis_a: DVec3::Z,
            inst_b: ia,
            origin_b: DVec3::ZERO,
            axis_b: DVec3::Z,
            aligned: true,
        });
        let drive_idx = asm.add_mate(Mate3D::DriveAngle {
            inst: ia,
            local_ref_dir: DVec3::X,
            world_axis: DVec3::Z,
            world_ref_dir: DVec3::X,
            angle_rad: 0.0,
        });

        let sweep = evaluate_kinematic_sweep(
            &asm,
            drive_idx,
            ia,
            DVec3::new(2.0, 0.0, 0.0),
            0.0,
            PI,
            10.0,
            9,
        );
        assert_eq!(sweep.reachable_count, 9);
        for st in &sweep.stations {
            assert!(
                (st.speed - 20.0).abs() < 1e-4,
                "Expected speed 20.0, got {:.6}",
                st.speed
            );
            assert!(
                (st.accel_mag - 200.0).abs() < 1e-2,
                "Expected centripetal accel 200.0, got {:.6}",
                st.accel_mag
            );
        }

        // 3. Live 3D Assembly Monte-Carlo mate perturbation on axial pin play Z (σ = 0.05) + encoder backlash!
        let mc3d = run_assembly_mate_monte_carlo(
            &asm,
            &[
                MatePerturbation::PointAxisShift {
                    mate_index: 0,
                    axis: DVec3::Z,
                    sigma_mm: 0.05,
                },
                MatePerturbation::DriveAngleShift {
                    mate_index: drive_idx,
                    sigma_rad: 0.01,
                },
            ],
            |a| a.instances[ia.0].transform.transform_point(DVec3::new(2.0, 0.0, 0.0)).z,
            80,
            7,
        );
        assert_eq!(mc3d.converged_trials, 80);
        assert!(mc3d.mean.abs() < 0.03);
        assert!(mc3d.std_dev > 0.02 && mc3d.std_dev < 0.09);
    }
}
