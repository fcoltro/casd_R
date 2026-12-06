//! 2D Technical Drawing Projection & Hidden Line Removal (HLR) Engine for Aether Kernel
//! (pure Rust Edition 2024, `#![forbid(unsafe_code)]`, zero external deps):
//! - Orthographic & Isometric cameras (`OrthoCamera`, `ProjectionView`)
//! - Exact analytic curved silhouette extraction (`Cylinder`, `Sphere`, `Cone`, `Torus`, `Nurbs`)
//! - 2D BVH triangle-occlusion engine with 14-step binary bisection edge visibility splitting
//! - ISO/ASME multi-view vector **SVG** and layered AutoCAD **DXF** exporters

pub mod camera;
pub mod export;
pub mod hlr;
pub mod silhouettes;

pub use camera::{OrthoCamera, ProjectionView};
pub use export::{export_hlr_dxf, export_hlr_svg, export_multiview_svg};
pub use hlr::{
    EdgeKind, EdgeVisibility, HlrDrawing, ProjectedSegment2D, compute_hlr_brep,
    compute_hlr_trimmed,
};
pub use silhouettes::extract_face_silhouettes;

#[cfg(test)]
mod tests {
    use kernel_brep::{
        BRep, BooleanOp, FeatureId, TrimmedBRep, boolean_op, create_trimmed_box,
        create_trimmed_cylinder, curved_boolean_op,
    };
    use kernel_math::DVec3;
    use kernel_ssi::SsiConfig;

    use super::*;

    #[test]
    fn hlr_l_bracket_splits_occluded_back_edges_into_visible_and_hidden_and_exports_multiview() {
        let mut brep = BRep::new();
        let a = brep.create_box(DVec3::ZERO, DVec3::new(4.0, 2.0, 2.0), FeatureId(1));
        let b = brep.create_box(DVec3::ZERO, DVec3::new(2.0, 4.0, 2.0), FeatureId(2));
        let l_solid = boolean_op(&mut brep, a, b, BooleanOp::Union, FeatureId(3)).unwrap();

        let iso = compute_hlr_brep(&brep, l_solid, &OrthoCamera::preset(ProjectionView::Isometric));
        assert!(iso.visible_count() >= 10, "Iso view must have visible sharp edges");
        assert!(iso.hidden_count() >= 3, "Iso view must detect hidden back edges of L-bracket");

        let top = compute_hlr_brep(&brep, l_solid, &OrthoCamera::preset(ProjectionView::Top));
        let front = compute_hlr_brep(&brep, l_solid, &OrthoCamera::preset(ProjectionView::Front));
        let right = compute_hlr_brep(&brep, l_solid, &OrthoCamera::preset(ProjectionView::Right));

        let sheet = export_multiview_svg(&[top, front.clone(), right, iso.clone()], 1000.0, 800.0);
        assert!(sheet.contains("<svg") && sheet.contains("TOP") && sheet.contains("ISOMETRIC"));
        assert!(sheet.contains("stroke-dasharray"));

        let dxf = export_hlr_dxf(&iso);
        assert!(dxf.contains("VISIBLE") && dxf.contains("HIDDEN"));
        let _ = front;
    }

    #[test]
    fn hlr_drilled_trimmed_solid_extracts_exact_cylinder_silhouettes_as_hidden_bore_lines() {
        let mut tbrep = TrimmedBRep::new();
        let bx = create_trimmed_box(
            &mut tbrep,
            DVec3::new(-2.0, -2.0, 0.0),
            DVec3::new(2.0, 2.0, 2.0),
            FeatureId(10),
        );
        let cyl = create_trimmed_cylinder(
            &mut tbrep,
            DVec3::new(0.0, 0.0, -1.0),
            0.9,
            4.0,
            FeatureId(11),
        );
        let drilled = curved_boolean_op(
            &mut tbrep,
            &bx,
            &cyl,
            BooleanOp::Difference,
            SsiConfig::default(),
            FeatureId(12),
        );

        // Front orthographic view looking along +Y: the vertical cylindrical bore has 2 exact
        // vertical silhouette lines at x = ±0.9 that MUST be classified as HIDDEN (behind front box wall)!
        let front = compute_hlr_trimmed(&tbrep, &drilled, &OrthoCamera::preset(ProjectionView::Front), 18, 16);
        assert!(front.visible_count() >= 4);
        assert!(
            front.silhouette_count() >= 2,
            "Drilled block front view must extract both cylinder bore silhouette edges!"
        );
        let hidden_sils = front
            .segments
            .iter()
            .filter(|s| s.kind == EdgeKind::Silhouette && s.visibility == EdgeVisibility::Hidden)
            .count();
        assert!(
            hidden_sils >= 2,
            "Internal bore silhouettes in Front view must be occluded (Hidden), got {hidden_sils}"
        );

        let svg = export_hlr_svg(&front, 600.0, 400.0);
        assert!(svg.contains("<svg") && svg.contains("stroke-dasharray"));
    }
}
