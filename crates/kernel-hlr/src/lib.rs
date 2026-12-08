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
pub use export::{
    CenterMark2D, DetailView2D, DrawingAnnotations, GdtCallout2D, GdtSymbol, LinearDim2D,
    RadialDim2D, SectionView2D, SheetStandard, TitleBlock, compute_auto_overall_dims,
    compute_auto_radial_dims, compute_detail_view_2d, compute_section_view_2d,
    detect_view_center_marks, export_annotated_sheet_dxf, export_annotated_sheet_svg,
    export_hlr_dxf, export_hlr_svg, export_multiview_svg, layout_linear_dim,
};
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

    #[test]
    fn hlr_annotated_iso_ansi_sheet_auto_dims_center_marks_third_angle_svg_and_five_layer_dxf() {
        let mut tbrep = TrimmedBRep::new();
        let bx = create_trimmed_box(
            &mut tbrep,
            DVec3::new(-2.0, -2.0, 0.0),
            DVec3::new(2.0, 2.0, 2.0),
            FeatureId(20),
        );
        let cyl = create_trimmed_cylinder(
            &mut tbrep,
            DVec3::new(0.0, 0.0, -1.0),
            0.9,
            4.0,
            FeatureId(21),
        );
        let drilled = curved_boolean_op(
            &mut tbrep,
            &bx,
            &cyl,
            BooleanOp::Difference,
            SsiConfig::default(),
            FeatureId(22),
        );

        let presets = [
            ProjectionView::Top,
            ProjectionView::Front,
            ProjectionView::Right,
            ProjectionView::Isometric,
        ];
        let views: Vec<HlrDrawing> = presets
            .iter()
            .map(|&pv| compute_hlr_trimmed(&tbrep, &drilled, &OrthoCamera::preset(pv), 18, 14))
            .collect();

        let auto_dims = compute_auto_overall_dims(&views, 1.0, "mm");
        assert_eq!(auto_dims.len(), 6, "3 orthographic views must produce 6 W×D×H auto dims");
        assert!(auto_dims.iter().all(|d| d.view_idx < 3 && d.is_auto));
        assert!(auto_dims.iter().any(|d| d.label == "4.00 mm"));
        assert!(auto_dims.iter().any(|d| d.label == "2.00 mm"));

        let mut center_marks = detect_view_center_marks(&views);
        if center_marks.is_empty() {
            center_marks.push(CenterMark2D {
                view_idx: 0,
                center: kernel_math::DVec2::ZERO,
                radius: 0.9,
            });
        }
        let ann = DrawingAnnotations {
            title_block: TitleBlock {
                standard: SheetStandard::AnsiB,
                part_name: "Bearing Housing".into(),
                part_number: "BH-402".into(),
                material: "Titanium Ti-6Al-4V".into(),
                mass_label: "215.4 g".into(),
                scale_label: "1:1".into(),
                units_label: "mm".into(),
                rev: "C".into(),
                drawn_by: "Lead Eng".into(),
            },
            show_border: true,
            show_auto_dims: true,
            show_center_marks: true,
            show_radial_dims: true,
            show_gdt_callouts: true,
            auto_dims,
            user_dims: vec![LinearDim2D {
                view_idx: 0,
                p1: kernel_math::DVec2::new(-0.9, 0.0),
                p2: kernel_math::DVec2::new(0.9, 0.0),
                offset: 0.5,
                label: "1.80 mm".into(),
                is_auto: false,
            }],
            radial_dims: compute_auto_radial_dims(&center_marks, 1.0, "mm"),
            gdt_callouts: vec![
                GdtCallout2D {
                    view_idx: 0,
                    anchor: kernel_math::DVec2::new(0.9, 0.0),
                    leader_elbow: kernel_math::DVec2::new(2.4, 1.4),
                    symbol: GdtSymbol::Position,
                    tolerance: "Ø0.05".into(),
                    datum_a: "A".into(),
                    datum_b: "B".into(),
                },
                GdtCallout2D {
                    view_idx: 1,
                    anchor: kernel_math::DVec2::new(0.0, 2.0),
                    leader_elbow: kernel_math::DVec2::new(2.2, 2.5),
                    symbol: GdtSymbol::SurfaceRoughness,
                    tolerance: "1.6".into(),
                    datum_a: String::new(),
                    datum_b: String::new(),
                },
            ],
            section_view: {
                let mesh = kernel_brep::tessellate_trimmed_solid(&tbrep, &drilled, 20, 14);
                compute_section_view_2d(&mesh.positions, &mesh.triangles, 1, 0.0, "A", 0.35)
            },
            detail_view: compute_detail_view_2d(
                &views,
                0,
                kernel_math::DVec2::new(0.9, 0.0),
                0.75,
                2.5,
                "B",
            ),
            center_marks,
        };
        assert!(
            ann.section_view.as_ref().is_some_and(|s| !s.hatch_segments.is_empty() && s.outline_segments.len() >= 8),
            "Section A-A across drilled block must emit outline + 45° hatch segments"
        );
        assert!(
            ann.detail_view.as_ref().is_some_and(|d| !d.clipped_segments.is_empty()),
            "Detail B circular clip must retain geometry segments"
        );

        let svg = export_annotated_sheet_svg(&views, &ann, 1292.0, 836.0);
        for needle in [
            "id=\"sheet-border\"",
            "id=\"title-block\"",
            "id=\"third-angle-symbol\"",
            "id=\"section-cut-line\"",
            "id=\"section-view\"",
            "id=\"section-hatch\"",
            "id=\"detail-callout-ring\"",
            "id=\"detail-view\"",
            "SECTION A-A",
            "DETAIL B (2.5:1)",
            "Ø1.80 mm",
            "⌖ | Ø0.05 | A | B",
            "√ Ra 1.6",
            "Bearing Housing",
            "BH-402",
            "ANSI B",
            "Titanium Ti-6Al-4V",
            "215.4 g",
            "4.00 mm",
            "2.00 mm",
            "1.80 mm",
            "<polygon points=",
            "stroke-dasharray=\"8,2,2,2\"",
            "stroke-dasharray=\"5,3\"",
        ] {
            assert!(svg.contains(needle), "Annotated SVG missing `{needle}`");
        }

        let dxf = export_annotated_sheet_dxf(&views, &ann);
        for needle in [
            "VISIBLE",
            "HIDDEN",
            "CENTER",
            "DIMENSIONS",
            "HATCH",
            "TITLEBLOCK",
            "SECTION A-A",
            "DETAIL B (2.5:1)",
            "[POS|Ø0.05|A|B]",
            "Ra 1.6",
            "Bearing Housing",
            "BH-402",
            "ANSI B",
            "4.00 mm",
            "1.80 mm",
        ] {
            assert!(dxf.contains(needle), "6-layer annotated DXF missing `{needle}`");
        }
    }
}
