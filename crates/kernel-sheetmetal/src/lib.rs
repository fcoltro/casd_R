//! Sheet Metal Design, Neutral-Axis K-Factor Bending, Unfolding & DXF Export Engine
//! for Aether Kernel (pure Rust Edition 2024, `#![forbid(unsafe_code)]`, zero external deps):
//! - Exact Bend Allowance (`BA = θ (R + K t)`), Bend Deduction, Outside Setback, DIN 6935 K-factor
//! - Recursive flange tree (`SheetMetalPart`): base tab, multi-edge flanges, partial-width flanges
//!   with automatic bend reliefs, 180° hems, Z-jogs, and punch cutouts
//! - Watertight 3D bent `BRep` solid synthesis (`build_folded_brep`, `χ = 2`, 0 unmatched edges)
//! - Exact 2D flat-pattern unfolding (`unfold_flat_pattern`) & layered AutoCAD DXF export

pub mod bend;
pub mod dxf;
pub mod part;

pub use bend::{
    BendDirection, SheetMetalParams, bend_allowance, bend_arc_cross_section_area, bend_deduction,
    din6935_k_factor, is_valid_bend_angle, outside_setback,
};
pub use dxf::{BendLine2D, BendRelief2D, FlatPattern2D, export_flat_pattern_dxf};
pub use part::{EdgeFlangeSpec, FlangeEdge, FlangeId, SheetCutout, SheetMetalPart};

#[cfg(test)]
mod tests {
    use std::f64::consts::FRAC_PI_2;

    use kernel_brep::{BRep, FeatureId};
    use kernel_math::DVec2;

    use super::*;

    #[test]
    fn sheet_metal_u_channel_hem_and_partial_flange_unfold_and_fold_watertight() {
        // K = 0.50 -> exact neutral-axis volume conservation: V_3d == t * A_flat!
        let params = SheetMetalParams {
            thickness: 2.0,
            default_bend_radius: 2.0,
            k_factor: 0.5,
            relief_width: 1.5,
            relief_depth: 2.0,
        };
        let mut part = SheetMetalPart::new("electronics_bracket", 40.0, 25.0, params);
        let base = part.base_tab();

        // Full-width 90° UP flange on +X edge + 180° return hem!
        let right_flange = part
            .add_flange(EdgeFlangeSpec {
                name: "right_wall".into(),
                parent: base,
                edge: FlangeEdge::PosX,
                angle_rad: FRAC_PI_2,
                inner_radius: 2.0,
                flat_leg_length: 14.0,
                span_along_edge: None,
                direction: BendDirection::Up,
            })
            .unwrap();
        part.add_hem("top_hem", right_flange, FlangeEdge::PosX, 6.0, 1.0, BendDirection::Up)
            .unwrap();

        // Partial-width 90° DOWN mounting tab on -X edge (triggers 2 automatic bend reliefs!)
        part.add_flange(EdgeFlangeSpec {
            name: "mount_tab".into(),
            parent: base,
            edge: FlangeEdge::NegX,
            angle_rad: FRAC_PI_2,
            inner_radius: 2.0,
            flat_leg_length: 10.0,
            span_along_edge: Some((5.0, 20.0)),
            direction: BendDirection::Down,
        })
        .unwrap();

        // Central mounting hole punched in base tab
        part.add_circular_hole(base, DVec2::new(20.0, 12.5), 3.0, 16);

        // 1. Exact 2D flat pattern unfolding & DXF export
        let flat = part.unfold_flat_pattern();
        assert_eq!(flat.bend_lines.len(), 3);
        assert_eq!(flat.reliefs.len(), 2, "Partial flange must emit 2 bend relief slots");
        assert_eq!(flat.cutouts.len(), 1);
        // Check exact Bend Allowance for 90° right wall: BA = (π/2) * (2.0 + 0.5 * 2.0) = 1.5*π
        let expected_ba = FRAC_PI_2 * (2.0 + 0.5 * 2.0);
        assert!((flat.bend_lines[0].bend_allowance - expected_ba).abs() < 1e-12);

        let dxf = export_flat_pattern_dxf(&flat);
        assert!(dxf.contains("OUTER_CONTOUR"));
        assert!(dxf.contains("INNER_CUTOUTS"));
        assert!(dxf.contains("BEND_UP"));
        assert!(dxf.contains("BEND_DOWN"));
        assert!(dxf.contains("BEND_NOTES"));

        // 2. Watertight 3D folded BRep solid synthesis (χ = 0 for genus-1 single through-hole!)
        let mut brep = BRep::new();
        let solid = part
            .build_folded_brep(&mut brep, 10, FeatureId(1))
            .expect("folded sheet metal BRep succeeds");
        let rep = brep.validate_solid(solid);
        assert!(
            rep.is_closed_manifold && rep.unmatched_half_edges == 0 && rep.euler_characteristic == 0,
            "Folded sheet metal manifold failure (expected genus-1 χ=0 with 1 hole): {rep:?}"
        );

        // Exact volume conservation check (note reliefs aren't notched in 3D base box, so add relief area back)
        let relief_area = 2.0 * params.relief_width * params.relief_depth;
        let expected_vol = params.thickness * (flat.total_area + relief_area);
        let vol_3d = brep.solid_volume(solid);
        assert!(
            (vol_3d - expected_vol).abs() / expected_vol < 0.01,
            "3D folded sheet volume mismatch: got {vol_3d:.4}, expected {expected_vol:.4}"
        );
    }
}
