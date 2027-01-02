//! The picture of each icon.

use std::f32::consts::{PI, TAU};

use eframe::egui::ColorImage;
use tiny_skia as sk;

use crate::ui::icons::canvas::{IconCanvas, Role, rgba8};
use crate::ui::icons::studio::{IconAccent, StudioIcon};

/// Rasterizes `icon` at exact pixel resolution `px × px` into an `egui::ColorImage`.
pub fn rasterize_icon(icon: StudioIcon, accent: IconAccent, dark: bool, px: u32) -> ColorImage {
    let mut c = IconCanvas::new(px, accent, dark);
    match icon {
        // ===================== Brand & Workspace Marks =====================
        StudioIcon::AetherMark => {
            // Signature faceted hexagonal prism with crystalline glowing 'A' apex
            let hex: Vec<(f32, f32)> = (0..6)
                .map(|i| {
                    let a = -PI * 0.5 + TAU * (i as f32) / 6.0;
                    (32.0 + 23.0 * a.cos(), 32.0 + 23.0 * a.sin())
                })
                .collect();
            c.fill_stroke_poly(
                &[hex[5], hex[0], (32.0, 32.0), hex[4]],
                Role::A1,
                Role::Outline,
                1.8,
            );
            c.fill_stroke_poly(
                &[hex[0], hex[1], hex[2], (32.0, 32.0)],
                Role::A2,
                Role::Outline,
                1.8,
            );
            c.fill_stroke_poly(
                &[(32.0, 32.0), hex[2], hex[3], hex[4]],
                Role::A3,
                Role::Outline,
                1.8,
            );
            c.stroke_poly(&hex, true, Role::Outline, 2.0);
            // Crisp white geometric A-chevron
            let white = rgba8(248, 252, 255, 250);
            if let Some(p) =
                IconCanvas::poly_path(&[(20.5, 44.0), (32.0, 17.0), (43.5, 44.0)], false)
            {
                c.stroke_path_color(&p, white, 4.0, None);
            }
            if let Some(bar) = IconCanvas::poly_path(&[(24.5, 36.0), (39.5, 36.0)], false) {
                c.stroke_path_color(&bar, white, 3.2, None);
            }
        }

        // ===================== Curves =====================
        StudioIcon::Spline => {
            let mut pb = sk::PathBuilder::new();
            pb.move_to(10.0, 48.0);
            pb.cubic_to(16.0, 10.0, 46.0, 56.0, 54.0, 16.0);
            if let Some(p) = pb.finish() {
                c.stroke_path(&p, Role::AccentStroke, 3.8, None);
            }
            c.dashed((10.0, 48.0), (21.0, 18.0), Role::Guide, 1.7);
            c.dashed((54.0, 16.0), (43.0, 46.0), Role::Guide, 1.7);
            for (x, y) in [(10.0, 48.0), (21.0, 18.0), (43.0, 46.0), (54.0, 16.0)] {
                c.circle(x, y, 3.4, Some(Role::A1), Some((Role::Outline, 1.9)));
            }
        }
        StudioIcon::Circle => {
            if let Some(p) = sk::PathBuilder::from_circle(32.0, 32.0, 20.5) {
                c.fill_path(&p, Role::A1, 0.36);
                c.stroke_path(&p, Role::AccentStroke, 3.6, None);
            }
            c.dashed((32.0, 32.0), (52.5, 32.0), Role::Guide, 2.0);
            c.circle(32.0, 32.0, 3.4, Some(Role::A1), Some((Role::Outline, 1.9)));
            c.circle(52.5, 32.0, 3.0, Some(Role::A1), Some((Role::Outline, 1.8)));
        }
        StudioIcon::Slot => {
            let mut pts = Vec::new();
            pts.extend(IconCanvas::arc_pts(
                43.0,
                32.0,
                11.5,
                11.5,
                -PI * 0.5,
                PI * 0.5,
                16,
            ));
            pts.extend(IconCanvas::arc_pts(
                21.0,
                32.0,
                11.5,
                11.5,
                PI * 0.5,
                PI * 1.5,
                16,
            ));
            if let Some(p) = IconCanvas::poly_path(&pts, true) {
                c.fill_path(&p, Role::A1, 0.42);
                c.stroke_path(&p, Role::AccentStroke, 3.4, None);
            }
            c.dashed((21.0, 32.0), (43.0, 32.0), Role::Guide, 2.0);
            c.circle(21.0, 32.0, 3.1, Some(Role::A1), Some((Role::Outline, 1.8)));
            c.circle(43.0, 32.0, 3.1, Some(Role::A1), Some((Role::Outline, 1.8)));
        }
        StudioIcon::LinePoly => {
            c.stroke_poly(
                &[(10.0, 48.0), (26.0, 16.0), (41.0, 36.0), (54.0, 16.0)],
                false,
                Role::AccentStroke,
                3.6,
            );
            for (x, y) in [(10.0, 48.0), (26.0, 16.0), (41.0, 36.0), (54.0, 16.0)] {
                c.circle(x, y, 3.5, Some(Role::A1), Some((Role::Outline, 1.9)));
            }
        }
        StudioIcon::Rectangle => {
            let rect = [(13.0, 17.0), (51.0, 17.0), (51.0, 47.0), (13.0, 47.0)];
            c.fill_poly_alpha(&rect, Role::A1, 0.36);
            c.dashed((13.0, 47.0), (51.0, 17.0), Role::Guide, 1.8);
            c.stroke_poly(&rect, true, Role::AccentStroke, 3.4);
            c.circle(13.0, 47.0, 3.4, Some(Role::A1), Some((Role::Outline, 1.9)));
            c.circle(51.0, 17.0, 3.4, Some(Role::A1), Some((Role::Outline, 1.9)));
        }
        StudioIcon::Arc => {
            let arc = IconCanvas::arc_pts(34.0, 44.0, 24.0, 24.0, PI * 1.05, PI * 1.92, 24);
            c.dashed((34.0, 44.0), arc[0], Role::Guide, 1.7);
            c.dashed((34.0, 44.0), *arc.last().unwrap(), Role::Guide, 1.7);
            c.stroke_poly(&arc, false, Role::AccentStroke, 3.6);
            let mid = arc[arc.len() / 2];
            for pt in [arc[0], mid, *arc.last().unwrap()] {
                c.circle(pt.0, pt.1, 3.3, Some(Role::A1), Some((Role::Outline, 1.9)));
            }
            c.circle(34.0, 44.0, 2.8, Some(Role::Guide), None);
        }
        StudioIcon::Polygon => {
            let hex: Vec<(f32, f32)> = (0..6)
                .map(|i| {
                    let a = -PI * 0.5 + TAU * (i as f32) / 6.0;
                    (32.0 + 21.0 * a.cos(), 32.0 + 21.0 * a.sin())
                })
                .collect();
            c.fill_poly_alpha(&hex, Role::A1, 0.38);
            if let Some(circ) = sk::PathBuilder::from_circle(32.0, 32.0, 17.5) {
                c.stroke_path(&circ, Role::Guide, 1.6, Some(&[3.5, 3.0]));
            }
            c.stroke_poly(&hex, true, Role::AccentStroke, 3.3);
            c.circle(32.0, 32.0, 3.2, Some(Role::A1), Some((Role::Outline, 1.8)));
            c.circle(
                hex[0].0,
                hex[0].1,
                3.0,
                Some(Role::A1),
                Some((Role::Outline, 1.8)),
            );
        }
        StudioIcon::CurveExtend => {
            c.stroke_poly(
                &[(8.0, 50.0), (20.0, 45.0), (32.0, 34.0)],
                false,
                Role::Ink,
                3.4,
            );
            c.dashed((32.0, 34.0), (46.0, 18.0), Role::Guide, 2.6);
            c.arrow((40.0, 25.0), (54.0, 9.0), Role::AccentStroke, 3.2, 7.0);
            c.circle(32.0, 34.0, 3.4, Some(Role::A1), Some((Role::Outline, 1.8)));
        }
        StudioIcon::CurveTrim => {
            // Kept solid segments + dashed discarded stub + bold scissor/cut cross
            c.line((10.0, 32.0), (54.0, 32.0), Role::Ink, 3.2);
            c.line((32.0, 10.0), (32.0, 32.0), Role::AccentStroke, 3.6);
            c.dashed((32.0, 32.0), (32.0, 54.0), Role::Guide, 2.6);
            // Cut mark '×' over the trimmed stub
            c.line((25.0, 41.0), (39.0, 51.0), Role::AccentStroke, 3.2);
            c.line((39.0, 41.0), (25.0, 51.0), Role::AccentStroke, 3.2);
            c.circle(32.0, 32.0, 3.4, Some(Role::A1), Some((Role::Outline, 1.8)));
        }
        StudioIcon::CurveOffset => {
            let outer = [(10.0, 13.0), (54.0, 13.0), (54.0, 51.0), (10.0, 51.0)];
            let inner = [(21.0, 23.0), (43.0, 23.0), (43.0, 41.0), (21.0, 41.0)];
            c.fill_poly_alpha(&outer, Role::A1, 0.24);
            c.stroke_poly(&outer, true, Role::AccentStroke, 3.4);
            c.stroke_poly(&inner, true, Role::Ink, 2.6);
            c.arrow((32.0, 23.0), (32.0, 13.0), Role::AccentStroke, 2.6, 5.2);
        }
        StudioIcon::CircularPattern => {
            if let Some(circ) = sk::PathBuilder::from_circle(32.0, 32.0, 18.0) {
                c.stroke_path(&circ, Role::Guide, 2.0, Some(&[4.0, 3.5]));
            }
            c.circle(32.0, 32.0, 3.0, Some(Role::Ink), None);
            for i in 0..4 {
                let a = -PI * 0.5 + TAU * (i as f32) / 4.0;
                let cx = 32.0 + 18.0 * a.cos();
                let cy = 32.0 + 18.0 * a.sin();
                let fill = if i == 0 { Role::P1 } else { Role::A2 };
                c.circle(cx, cy, 6.2, Some(fill), Some((Role::Outline, 2.0)));
            }
        }

        // ===================== Solid Create =====================
        StudioIcon::Box => {
            c.ground_shadow(32.0, 54.0, 19.0, 6.0);
            c.iso_box(
                -11.0, 11.0, -11.0, 11.0, -10.0, 10.0, 1.12, 32.0, 34.0, true,
            );
        }
        StudioIcon::Cylinder => {
            c.ground_shadow(32.0, 54.0, 17.0, 6.0);
            c.iso_cyl(0.0, 0.0, 11.2, -10.0, 11.0, 1.12, 32.0, 34.0, true);
        }
        StudioIcon::Sphere => {
            c.ground_shadow(32.0, 55.0, 16.0, 5.0);
            if let Some(p) = sk::PathBuilder::from_circle(32.0, 31.0, 21.5) {
                let stops = vec![
                    sk::GradientStop::new(0.0, rgba8(255, 255, 255, 235)),
                    sk::GradientStop::new(0.24, c.color(Role::A1, 1.0)),
                    sk::GradientStop::new(0.64, c.color(Role::A2, 1.0)),
                    sk::GradientStop::new(1.0, c.color(Role::A3, 1.0)),
                ];
                c.fill_path_radial(&p, (23.0, 21.0), (32.0, 31.0), 23.0, stops);
                c.stroke_path(&p, Role::Outline, 2.1, None);
            }
            let eq = IconCanvas::arc_pts(32.0, 32.0, 21.3, 7.2, 0.06, PI - 0.06, 22);
            c.stroke_poly(&eq, false, Role::Outline, 1.5);
            let mer = IconCanvas::arc_pts(32.0, 31.0, 8.0, 21.3, -PI * 0.46, PI * 0.46, 20);
            c.stroke_poly(&mer, false, Role::Rim, 1.3);
        }
        StudioIcon::Extrude => {
            c.ground_shadow(32.0, 55.0, 19.0, 5.5);
            c.iso_box(
                -11.0, 11.0, -11.0, 11.0, -11.0, -6.5, 1.08, 32.0, 41.0, false,
            );
            c.iso_box(-7.0, 7.0, -7.0, 7.0, -6.5, 11.0, 1.08, 32.0, 41.0, true);
            c.arrow((32.0, 24.0), (32.0, 6.5), Role::AccentStroke, 3.4, 7.2);
        }
        StudioIcon::Revolve => {
            // 270° cutaway revolved solid + dashed revolution axis + curved directional arrow
            c.ground_shadow(32.0, 54.0, 17.0, 5.5);
            c.iso_cyl(0.0, 0.0, 11.0, -7.0, 7.0, 1.02, 32.0, 36.0, true);
            // Cutaway wedge slice showing profile cross-section
            let wedge = [(32.0, 29.0), (45.0, 33.0), (45.0, 47.0), (32.0, 43.0)];
            c.fill_stroke_poly(&wedge, Role::P1, Role::Outline, 1.9);
            c.dashed((32.0, 5.0), (32.0, 59.0), Role::Guide, 2.2);
            let arc = IconCanvas::arc_pts(32.0, 14.0, 17.0, 6.2, 0.35, PI * 1.48, 22);
            c.stroke_poly(&arc, false, Role::AccentStroke, 3.0);
            let n = arc.len();
            c.arrowhead(arc[n - 3], arc[n - 1], Role::AccentStroke, 2.8, 6.0);
        }
        StudioIcon::Loft => {
            c.ground_shadow(32.0, 54.0, 20.0, 5.5);
            // Smooth cubic-Bézier curved lofted skin with cylindrical gradient shading
            let mut pb = sk::PathBuilder::new();
            pb.move_to(12.0, 47.0);
            pb.cubic_to(14.0, 34.0, 19.0, 26.0, 21.0, 16.0);
            pb.line_to(43.0, 16.0);
            pb.cubic_to(45.0, 26.0, 50.0, 34.0, 52.0, 47.0);
            pb.close();
            if let Some(skin) = pb.finish() {
                let stops = vec![
                    sk::GradientStop::new(0.0, c.color(Role::A2, 1.0)),
                    sk::GradientStop::new(0.34, c.color(Role::A1, 1.0)),
                    sk::GradientStop::new(0.74, c.color(Role::A2, 1.0)),
                    sk::GradientStop::new(1.0, c.color(Role::A3, 1.0)),
                ];
                c.fill_path_linear(&skin, (12.0, 32.0), (52.0, 32.0), stops);
                c.stroke_path(&skin, Role::Outline, 2.0, None);
            }
            let b0 = IconCanvas::ellipse_pts(32.0, 47.0, 20.0, 7.8, 28);
            c.fill_stroke_poly(&b0, Role::P2, Role::Outline, 2.0);
            // Mid section profile iso-ring
            let mid = IconCanvas::arc_pts(32.0, 32.0, 15.0, 5.5, 0.08, PI - 0.08, 18);
            c.stroke_poly(&mid, false, Role::Rim, 1.8);
            let b1 = IconCanvas::ellipse_pts(32.0, 16.0, 11.0, 4.8, 26);
            c.fill_stroke_poly(&b1, Role::A1, Role::Outline, 2.0);
        }
        StudioIcon::Sweep => {
            let mut pb = sk::PathBuilder::new();
            pb.move_to(14.0, 50.0);
            pb.cubic_to(14.0, 21.0, 49.0, 39.0, 49.0, 14.0);
            if let Some(p) = pb.finish() {
                c.stroke_path(&p, Role::Outline, 16.5, None);
                c.stroke_path(&p, Role::A2, 13.0, None);
                c.stroke_path(&p, Role::A1, 6.2, None);
                c.stroke_path(&p, Role::Guide, 1.9, Some(&[4.0, 3.5]));
            }
            c.circle(14.0, 50.0, 7.0, Some(Role::P1), Some((Role::Outline, 2.0)));
            c.circle(49.0, 14.0, 7.0, Some(Role::A1), Some((Role::Outline, 2.0)));
        }

        // ===================== Solid Modify & Arrange =====================
        StudioIcon::Fillet => {
            // Machined grey block with a true curved Bézier rounded top-front fillet blend!
            c.ground_shadow(32.0, 54.0, 19.0, 5.5);
            c.iso_box(
                -11.0, 11.0, -11.0, 11.0, -10.0, 10.0, 1.1, 32.0, 34.0, false,
            );
            let p = |x, y, z| IconCanvas::iso(x, y, z, 1.1, 32.0, 34.0);
            let a = p(-11.0, 3.5, 10.0);
            let b = p(11.0, 3.5, 10.0);
            let d = p(11.0, 11.0, 2.5);
            let e = p(-11.0, 11.0, 2.5);
            let c1 = p(11.0, 11.0, 10.0);
            let c0 = p(-11.0, 11.0, 10.0);
            let mut pb = sk::PathBuilder::new();
            pb.move_to(a.0, a.1);
            pb.line_to(b.0, b.1);
            pb.quad_to(c1.0, c1.1, d.0, d.1);
            pb.line_to(e.0, e.1);
            pb.quad_to(c0.0, c0.1, a.0, a.1);
            pb.close();
            if let Some(fil) = pb.finish() {
                let stops = vec![
                    sk::GradientStop::new(0.0, c.color(Role::A1, 1.0)),
                    sk::GradientStop::new(0.55, c.color(Role::A2, 1.0)),
                    sk::GradientStop::new(1.0, c.color(Role::A3, 1.0)),
                ];
                c.fill_path_linear(&fil, a, d, stops);
                c.stroke_path(&fil, Role::Outline, 2.0, None);
            }
            // Glossy fillet tangent highlight
            let m0 = ((a.0 + e.0) * 0.5 + 1.5, (a.1 + e.1) * 0.5 - 1.5);
            let m1 = ((b.0 + d.0) * 0.5 + 1.5, (b.1 + d.1) * 0.5 - 1.5);
            c.line(m0, m1, Role::Rim, 1.8);
        }
        StudioIcon::Delete => {
            // Solid target grey block + translucent dashed tool block subtracting top-right corner
            c.ground_shadow(28.0, 54.0, 18.0, 5.0);
            c.iso_box(-11.0, 8.0, -10.0, 9.0, -10.0, 8.0, 1.0, 27.0, 37.0, false);
            // Ghosted subtracting tool cube with translucent fill + crisp dashed edges
            let p = |x, y, z| IconCanvas::iso(x, y, z, 1.0, 35.0, 28.0);
            let top = [
                p(-8.0, -8.0, 9.0),
                p(9.0, -8.0, 9.0),
                p(9.0, 9.0, 9.0),
                p(-8.0, 9.0, 9.0),
            ];
            let left = [
                p(-8.0, 9.0, 9.0),
                p(9.0, 9.0, 9.0),
                p(9.0, 9.0, -8.0),
                p(-8.0, 9.0, -8.0),
            ];
            let right = [
                p(9.0, -8.0, 9.0),
                p(9.0, 9.0, 9.0),
                p(9.0, 9.0, -8.0),
                p(9.0, -8.0, -8.0),
            ];
            c.fill_poly_alpha(&left, Role::A2, 0.34);
            c.fill_poly_alpha(&right, Role::A3, 0.34);
            c.fill_poly_alpha(&top, Role::A1, 0.42);
            for poly in [&left[..], &right[..], &top[..]] {
                if let Some(path) = IconCanvas::poly_path(poly, true) {
                    c.stroke_path(&path, Role::AccentStroke, 2.2, Some(&[3.8, 3.0]));
                }
            }
        }
        StudioIcon::Move => {
            c.arrow((32.0, 32.0), (32.0, 8.0), Role::AccentStroke, 3.6, 7.5);
            c.arrow((32.0, 32.0), (32.0, 56.0), Role::AccentStroke, 3.6, 7.5);
            c.arrow((32.0, 32.0), (8.0, 32.0), Role::AccentStroke, 3.6, 7.5);
            c.arrow((32.0, 32.0), (56.0, 32.0), Role::AccentStroke, 3.6, 7.5);
            c.circle(32.0, 32.0, 4.2, Some(Role::A1), Some((Role::Outline, 1.8)));
        }
        StudioIcon::Rotate => {
            let arc = IconCanvas::arc_pts(32.0, 32.0, 20.0, 20.0, -0.35, PI * 1.42, 30);
            c.stroke_poly(&arc, false, Role::AccentStroke, 3.8);
            c.arrowhead(arc[2], arc[0], Role::AccentStroke, 3.4, 8.0);
            c.circle(32.0, 32.0, 4.4, Some(Role::A1), Some((Role::Outline, 2.0)));
        }
        StudioIcon::Scale => {
            if let Some(outer) = IconCanvas::round_rect_path(10.0, 10.0, 44.0, 44.0, 3.5) {
                c.fill_path(&outer, Role::A1, 0.36);
                c.stroke_path(&outer, Role::AccentStroke, 2.6, Some(&[4.5, 3.2]));
            }
            if let Some(inner) = IconCanvas::round_rect_path(10.0, 34.0, 20.0, 20.0, 2.5) {
                c.fill_path(&inner, Role::P2, 1.0);
                c.stroke_path(&inner, Role::Outline, 2.1, None);
            }
            c.arrow((32.0, 32.0), (50.0, 14.0), Role::AccentStroke, 3.4, 7.5);
        }
        StudioIcon::Mirror => {
            c.fill_stroke_poly(
                &[(9.0, 17.0), (26.0, 24.0), (26.0, 48.0), (9.0, 42.0)],
                Role::P2,
                Role::Outline,
                2.1,
            );
            c.fill_stroke_poly(
                &[(55.0, 17.0), (38.0, 24.0), (38.0, 48.0), (55.0, 42.0)],
                Role::A2,
                Role::Outline,
                2.1,
            );
            c.dashed((32.0, 8.0), (32.0, 56.0), Role::AccentStroke, 3.0);
        }
        StudioIcon::Array => {
            for r in 0..2 {
                for col in 0..2 {
                    let x = 11.0 + col as f32 * 25.0;
                    let y = 11.0 + r as f32 * 25.0;
                    let fill = if r == 0 && col == 0 {
                        Role::P1
                    } else {
                        Role::A2
                    };
                    if let Some(cell) = IconCanvas::round_rect_path(x, y, 17.0, 17.0, 3.0) {
                        c.fill_path(&cell, fill, 1.0);
                        c.stroke_path(&cell, Role::Outline, 2.0, None);
                    }
                }
            }
        }

        // ===================== Surfacing, Class-A & Polygon =====================
        StudioIcon::CoonsSquare => {
            // True 4-sided curved bicubic Coons patch with crisp U/V isoparm mesh & corner nodes
            let mut pb = sk::PathBuilder::new();
            pb.move_to(10.0, 38.0);
            pb.quad_to(18.0, 20.0, 30.0, 13.0);
            pb.quad_to(44.0, 16.0, 54.0, 24.0);
            pb.quad_to(46.0, 40.0, 34.0, 51.0);
            pb.quad_to(20.0, 46.0, 10.0, 38.0);
            pb.close();
            if let Some(patch) = pb.finish() {
                let stops = vec![
                    sk::GradientStop::new(0.0, c.color(Role::A1, 0.95)),
                    sk::GradientStop::new(0.55, c.color(Role::A2, 0.95)),
                    sk::GradientStop::new(1.0, c.color(Role::A3, 0.95)),
                ];
                c.fill_path_linear(&patch, (14.0, 14.0), (50.0, 50.0), stops);
                c.stroke_path(&patch, Role::Outline, 2.3, None);
            }
            c.line((20.0, 24.0), (44.0, 37.0), Role::Rim, 1.7);
            c.line((22.0, 44.0), (42.0, 19.0), Role::Rim, 1.7);
            for pt in [(10.0, 38.0), (30.0, 13.0), (54.0, 24.0), (34.0, 51.0)] {
                c.circle(pt.0, pt.1, 3.0, Some(Role::A1), Some((Role::Outline, 1.7)));
            }
        }
        StudioIcon::CurveNetwork => {
            let sheet = [(8.0, 30.0), (32.0, 12.0), (56.0, 28.0), (32.0, 52.0)];
            c.fill_poly_alpha(&sheet, Role::A1, 0.45);
            for k in 0..3 {
                let t = f32::from(k as u8) / 2.0;
                let at = |a: (f32, f32), b: (f32, f32), s: f32| {
                    (a.0 + (b.0 - a.0) * s, a.1 + (b.1 - a.1) * s)
                };
                let (a, b) = (at(sheet[0], sheet[3], t), at(sheet[1], sheet[2], t));
                c.line(at(a, b, -0.08), at(a, b, 1.08), Role::AccentStroke, 3.0);
                let (a, b) = (at(sheet[0], sheet[1], t), at(sheet[3], sheet[2], t));
                c.line(at(a, b, -0.08), at(a, b, 1.08), Role::Ink, 3.0);
            }
        }
        StudioIcon::SurfaceExtend => {
            c.fill_stroke_poly(
                &[(6.0, 30.0), (26.0, 16.0), (40.0, 34.0), (20.0, 50.0)],
                Role::A1,
                Role::Outline,
                2.0,
            );
            let more = [(26.0, 16.0), (44.0, 8.0), (58.0, 24.0), (40.0, 34.0)];
            c.fill_poly_alpha(&more, Role::A1, 0.3);
            for k in 0..3 {
                c.dashed(more[k], more[k + 1], Role::Guide, 2.4);
            }
            c.arrow((33.0, 25.0), (50.0, 16.0), Role::AccentStroke, 3.2, 7.0);
        }
        StudioIcon::FlatSurface => {
            let sheet = [(6.0, 36.0), (32.0, 18.0), (58.0, 34.0), (32.0, 54.0)];
            c.fill_stroke_poly(&sheet, Role::A1, Role::AccentStroke, 3.2);
            c.circle(
                32.0,
                35.5,
                6.0,
                Some(Role::P2),
                Some((Role::AccentStroke, 2.4)),
            );
        }
        StudioIcon::SurfaceCurve => {
            let sheet = [(6.0, 32.0), (30.0, 12.0), (58.0, 30.0), (34.0, 54.0)];
            c.fill_stroke_poly(&sheet, Role::P2, Role::Outline, 2.0);
            let line = [(14.0, 40.0), (26.0, 33.0), (38.0, 31.0), (50.0, 23.0)];
            for w in line.windows(2) {
                c.line(w[0], w[1], Role::AccentStroke, 4.0);
            }
        }
        StudioIcon::SurfaceSplit => {
            let left = [(5.0, 30.0), (24.0, 14.0), (34.0, 32.0), (16.0, 50.0)];
            c.fill_stroke_poly(&left, Role::A1, Role::Outline, 2.0);
            let right = [(32.0, 12.0), (52.0, 10.0), (60.0, 30.0), (42.0, 32.0)];
            c.fill_stroke_poly(&right, Role::P2, Role::Outline, 2.0);
            c.line((27.0, 6.0), (41.0, 44.0), Role::AccentStroke, 3.0);
        }
        StudioIcon::SurfaceTrim => {
            let kept = [(10.0, 18.0), (36.0, 12.0), (28.0, 52.0), (10.0, 48.0)];
            c.fill_stroke_poly(&kept, Role::P2, Role::Outline, 2.0);
            let gone = [(44.0, 14.0), (56.0, 18.0), (56.0, 48.0), (36.0, 52.0)];
            for i in 0..4 {
                c.line(gone[i], gone[(i + 1) % 4], Role::Rim, 1.8);
            }
            c.line((42.0, 6.0), (30.0, 58.0), Role::AccentStroke, 3.4);
        }
        StudioIcon::SurfaceRebuild => {
            let sheet = [(10.0, 14.0), (54.0, 14.0), (54.0, 50.0), (10.0, 50.0)];
            c.fill_stroke_poly(&sheet, Role::P2, Role::Outline, 2.0);
            for x in [24.7, 39.3] {
                c.line((x, 14.0), (x, 50.0), Role::Rim, 2.0);
            }
            c.line((10.0, 32.0), (54.0, 32.0), Role::Rim, 2.0);
            for x in [10.0, 24.7, 39.3, 54.0] {
                for y in [14.0, 32.0, 50.0] {
                    c.circle(x, y, 3.4, Some(Role::A1), Some((Role::Outline, 1.7)));
                }
            }
        }
        StudioIcon::SurfaceSymmetry => {
            let half = [(32.0, 16.0), (56.0, 24.0), (52.0, 48.0), (32.0, 46.0)];
            c.fill_stroke_poly(&half, Role::A1, Role::Outline, 2.0);
            let other = half.map(|(x, y)| (64.0 - x, y));
            c.fill_poly_alpha(&other, Role::A1, 0.3);
            for k in 0..3 {
                c.dashed(other[k], other[k + 1], Role::Guide, 2.4);
            }
            c.line((32.0, 6.0), (32.0, 58.0), Role::AccentStroke, 3.2);
        }
        StudioIcon::ClassA => {
            // Sculpted automotive Class-A double-curved Bezier fender with glossy reflection ribbon!
            let mut pb = sk::PathBuilder::new();
            pb.move_to(8.0, 44.0);
            pb.cubic_to(14.0, 16.0, 36.0, 10.0, 56.0, 20.0);
            pb.cubic_to(50.0, 42.0, 32.0, 52.0, 8.0, 44.0);
            pb.close();
            if let Some(body) = pb.finish() {
                let stops = vec![
                    sk::GradientStop::new(0.0, c.color(Role::A3, 1.0)),
                    sk::GradientStop::new(0.35, c.color(Role::A2, 1.0)),
                    sk::GradientStop::new(0.55, c.color(Role::A1, 1.0)),
                    sk::GradientStop::new(1.0, c.color(Role::A3, 1.0)),
                ];
                c.fill_path_linear(&body, (10.0, 14.0), (52.0, 50.0), stops);
                c.stroke_path(&body, Role::Outline, 2.2, None);
            }
            // Flowing glossy Class-A highlight sweep
            let mut hl = sk::PathBuilder::new();
            hl.move_to(13.0, 38.0);
            hl.cubic_to(22.0, 23.0, 36.0, 20.0, 51.0, 25.0);
            if let Some(hp) = hl.finish() {
                c.stroke_path(&hp, Role::Rim, 3.8, None);
            }
            let mut seam = sk::PathBuilder::new();
            seam.move_to(26.0, 17.0);
            seam.quad_to(33.0, 33.0, 37.0, 47.0);
            if let Some(sp) = seam.finish() {
                c.stroke_path(&sp, Role::Outline, 1.8, Some(&[3.0, 2.5]));
            }
        }
        StudioIcon::SurfaceMatch => {
            // Two curved NURBS sheets snapping together across a glowing G2 seam with opposing vectors
            c.fill_stroke_poly(
                &[(8.0, 20.0), (30.0, 14.0), (30.0, 48.0), (8.0, 44.0)],
                Role::P2,
                Role::Outline,
                2.0,
            );
            c.fill_stroke_poly(
                &[(34.0, 14.0), (56.0, 20.0), (56.0, 44.0), (34.0, 48.0)],
                Role::A2,
                Role::Outline,
                2.0,
            );
            c.line((32.0, 10.0), (32.0, 54.0), Role::AccentStroke, 3.2);
            c.arrow((17.0, 31.0), (29.0, 31.0), Role::AccentStroke, 2.6, 5.2);
            c.arrow((47.0, 31.0), (35.0, 31.0), Role::AccentStroke, 2.6, 5.2);
        }
        StudioIcon::SurfaceFair => {
            // Noisy dashed wavy curve smoothing into a silky clean low-energy Bézier spline
            let wavy = [
                (10.0, 46.0),
                (19.0, 22.0),
                (28.0, 44.0),
                (38.0, 18.0),
                (46.0, 36.0),
                (54.0, 16.0),
            ];
            if let Some(wp) = IconCanvas::poly_path(&wavy, false) {
                c.stroke_path(&wp, Role::Guide, 2.2, Some(&[3.5, 3.0]));
            }
            let mut pb = sk::PathBuilder::new();
            pb.move_to(10.0, 46.0);
            pb.cubic_to(22.0, 36.0, 38.0, 26.0, 54.0, 16.0);
            if let Some(smooth) = pb.finish() {
                c.stroke_path(&smooth, Role::AccentStroke, 4.0, None);
            }
            c.circle(10.0, 46.0, 3.3, Some(Role::A1), Some((Role::Outline, 1.8)));
            c.circle(54.0, 16.0, 3.3, Some(Role::A1), Some((Role::Outline, 1.8)));
        }
        StudioIcon::EnergyPatch => {
            let pent: Vec<(f32, f32)> = (0..5)
                .map(|i| {
                    let a = -PI * 0.5 + TAU * (i as f32) / 5.0;
                    (32.0 + 22.0 * a.cos(), 34.0 + 21.0 * a.sin())
                })
                .collect();
            if let Some(p) = IconCanvas::poly_path(&pent, true) {
                let stops = vec![
                    sk::GradientStop::new(0.0, c.color(Role::A1, 1.0)),
                    sk::GradientStop::new(0.65, c.color(Role::A2, 1.0)),
                    sk::GradientStop::new(1.0, c.color(Role::A3, 1.0)),
                ];
                c.fill_path_radial(&p, (28.0, 26.0), (32.0, 34.0), 24.0, stops);
                c.stroke_path(&p, Role::Outline, 2.2, None);
            }
            for pt in &pent {
                c.line((32.0, 34.0), *pt, Role::Rim, 1.5);
            }
            c.circle(32.0, 34.0, 4.0, Some(Role::A1), Some((Role::Outline, 1.9)));
        }
        StudioIcon::G2Fillet => {
            // Smooth cubic-Bézier G2 saddle bridge seamlessly spanning two passive slabs
            c.fill_stroke_poly(
                &[(8.0, 48.0), (22.0, 48.0), (22.0, 26.0), (8.0, 26.0)],
                Role::P2,
                Role::Outline,
                2.0,
            );
            c.fill_stroke_poly(
                &[(42.0, 48.0), (56.0, 48.0), (56.0, 26.0), (42.0, 26.0)],
                Role::P2,
                Role::Outline,
                2.0,
            );
            let mut pb = sk::PathBuilder::new();
            pb.move_to(22.0, 26.0);
            pb.cubic_to(26.0, 14.0, 38.0, 14.0, 42.0, 26.0);
            pb.line_to(42.0, 48.0);
            pb.line_to(22.0, 48.0);
            pb.close();
            if let Some(p) = pb.finish() {
                let stops = vec![
                    sk::GradientStop::new(0.0, c.color(Role::A1, 1.0)),
                    sk::GradientStop::new(0.55, c.color(Role::A2, 1.0)),
                    sk::GradientStop::new(1.0, c.color(Role::A3, 1.0)),
                ];
                c.fill_path_linear(&p, (22.0, 16.0), (42.0, 48.0), stops);
                c.stroke_path(&p, Role::Outline, 2.1, None);
            }
            c.circle(22.0, 26.0, 2.8, Some(Role::A1), Some((Role::Outline, 1.6)));
            c.circle(42.0, 26.0, 2.8, Some(Role::A1), Some((Role::Outline, 1.6)));
        }
        StudioIcon::SurfFillet => {
            // Two walls meeting in a rolled inner corner, with the ball that sets it
            c.fill_stroke_poly(
                &[(8.0, 10.0), (20.0, 16.0), (20.0, 42.0), (8.0, 36.0)],
                Role::P2,
                Role::Outline,
                2.0,
            );
            c.fill_stroke_poly(
                &[(32.0, 54.0), (58.0, 54.0), (50.0, 44.0), (34.0, 44.0)],
                Role::P2,
                Role::Outline,
                2.0,
            );
            let mut pb = sk::PathBuilder::new();
            pb.move_to(20.0, 30.0);
            pb.quad_to(20.0, 44.0, 36.0, 44.0);
            pb.line_to(32.0, 54.0);
            pb.quad_to(8.0, 54.0, 8.0, 30.0);
            pb.close();
            if let Some(p) = pb.finish() {
                c.fill_path(&p, Role::A2, 1.0);
                c.stroke_path(&p, Role::Outline, 2.1, None);
            }
            c.circle(38.0, 26.0, 15.0, None, Some((Role::Guide, 2.0)));
            c.line((38.0, 26.0), (27.0, 36.0), Role::AccentStroke, 2.4);
            c.circle(38.0, 26.0, 2.6, Some(Role::A1), Some((Role::Outline, 1.4)));
        }
        StudioIcon::FreeBlend => {
            // An S-shaped strip joining a low and a high edge
            c.fill_stroke_poly(
                &[(5.0, 42.0), (19.0, 42.0), (19.0, 56.0), (5.0, 56.0)],
                Role::P2,
                Role::Outline,
                2.0,
            );
            c.fill_stroke_poly(
                &[(45.0, 8.0), (59.0, 8.0), (59.0, 22.0), (45.0, 22.0)],
                Role::P2,
                Role::Outline,
                2.0,
            );
            let mut pb = sk::PathBuilder::new();
            pb.move_to(19.0, 42.0);
            pb.cubic_to(36.0, 42.0, 28.0, 8.0, 45.0, 8.0);
            pb.line_to(45.0, 22.0);
            pb.cubic_to(28.0, 22.0, 36.0, 56.0, 19.0, 56.0);
            pb.close();
            if let Some(p) = pb.finish() {
                c.fill_path(&p, Role::A2, 1.0);
                c.stroke_path(&p, Role::Outline, 2.1, None);
            }
        }
        StudioIcon::TubeOffset => {
            // A tube along a curve with its two rails
            c.fill_stroke_poly(
                &[(6.0, 40.0), (40.0, 16.0), (58.0, 28.0), (24.0, 54.0)],
                Role::P2,
                Role::Outline,
                2.0,
            );
            c.line((14.0, 47.0), (48.0, 21.5), Role::A1, 15.0);
            c.line((14.0, 47.0), (48.0, 21.5), Role::Outline, 2.0);
            c.line((9.0, 42.5), (43.0, 18.0), Role::AccentStroke, 2.6);
            c.line((20.0, 51.5), (54.0, 25.5), Role::AccentStroke, 2.6);
            c.circle(48.0, 21.5, 7.5, Some(Role::A2), Some((Role::Outline, 2.0)));
        }
        StudioIcon::CornerBlend => {
            // Three fillets running into a rounded corner patch
            for (a, b) in [
                ((32.0, 32.0), (32.0, 6.0)),
                ((32.0, 32.0), (8.0, 50.0)),
                ((32.0, 32.0), (56.0, 50.0)),
            ] {
                c.line(a, b, Role::Outline, 15.0);
                c.line(a, b, Role::P2, 11.0);
            }
            c.fill_stroke_poly(
                &[(32.0, 48.0), (17.0, 24.0), (47.0, 24.0)],
                Role::A2,
                Role::Outline,
                2.2,
            );
            c.circle(32.0, 32.0, 3.4, Some(Role::A1), Some((Role::Outline, 1.5)));
        }
        StudioIcon::Evaluate => {
            // A curve with its comb under a magnifier
            for k in 0..6 {
                let x = 9.0 + 6.0 * k as f32;
                let h = [6.0, 11.0, 15.0, 15.0, 11.0, 6.0][k];
                c.line(
                    (x, 50.0 - 0.6 * h),
                    (x, 46.0 - 1.9 * h),
                    Role::AccentStroke,
                    2.0,
                );
            }
            let mut pb = sk::PathBuilder::new();
            pb.move_to(6.0, 50.0);
            pb.quad_to(24.0, 34.0, 42.0, 50.0);
            if let Some(p) = pb.finish() {
                c.stroke_path(&p, Role::Line, 2.8, None);
            }
            c.circle(42.0, 26.0, 12.0, Some(Role::A1), Some((Role::Outline, 3.0)));
            c.line((50.5, 35.0), (59.0, 45.0), Role::Line, 5.0);
        }
        StudioIcon::SurfaceOffset => {
            c.ground_shadow(32.0, 56.0, 19.0, 4.0);
            c.fill_stroke_poly(
                &[(10.0, 42.0), (32.0, 30.0), (54.0, 42.0), (32.0, 54.0)],
                Role::P2,
                Role::Outline,
                2.0,
            );
            c.fill_stroke_poly(
                &[(10.0, 20.0), (32.0, 8.0), (54.0, 20.0), (32.0, 32.0)],
                Role::A1,
                Role::Outline,
                2.0,
            );
        }
        StudioIcon::Thicken => {
            c.ground_shadow(32.0, 54.0, 19.0, 5.0);
            c.fill_stroke_poly(
                &[(10.0, 36.0), (32.0, 24.0), (54.0, 36.0), (32.0, 48.0)],
                Role::P2,
                Role::Outline,
                2.0,
            );
            c.fill_stroke_poly(
                &[(10.0, 24.0), (32.0, 12.0), (54.0, 24.0), (32.0, 36.0)],
                Role::A1,
                Role::Outline,
                2.0,
            );
            c.fill_stroke_poly(
                &[(10.0, 24.0), (32.0, 36.0), (32.0, 48.0), (10.0, 36.0)],
                Role::A2,
                Role::Outline,
                2.0,
            );
            c.fill_stroke_poly(
                &[(54.0, 24.0), (32.0, 36.0), (32.0, 48.0), (54.0, 36.0)],
                Role::A3,
                Role::Outline,
                2.0,
            );
        }
        StudioIcon::ContinuityCheck => {
            // Two surfaces meeting at a seam with matching normal vectors + G2 check ring
            let arc = IconCanvas::arc_pts(32.0, 54.0, 28.0, 24.0, PI * 1.15, PI * 1.85, 22);
            c.stroke_poly(&arc, false, Role::Ink, 3.0);
            let mid = arc[arc.len() / 2];
            c.arrow(
                (mid.0 - 4.0, mid.1),
                (mid.0 - 11.0, mid.1 - 15.0),
                Role::AccentStroke,
                2.6,
                5.2,
            );
            c.arrow(
                (mid.0 + 4.0, mid.1),
                (mid.0 + 11.0, mid.1 - 15.0),
                Role::AccentStroke,
                2.6,
                5.2,
            );
            c.circle(
                mid.0,
                mid.1,
                4.2,
                Some(Role::A2),
                Some((Role::Outline, 1.9)),
            );
            // Crisp green checkmark badge at top
            c.stroke_poly(
                &[(24.0, 17.0), (30.0, 23.0), (42.0, 11.0)],
                false,
                Role::AccentStroke,
                3.4,
            );
        }
        StudioIcon::ZebraStripes => {
            // Shaded reflection sphere striped with crisp high-contrast Zebra reflection bands
            if let Some(circ) = sk::PathBuilder::from_circle(32.0, 32.0, 21.0) {
                c.fill_path(&circ, Role::P1, 1.0);
                // Bold curved reflection stripes
                let stripe_col = if dark {
                    rgba8(28, 34, 48, 255)
                } else {
                    rgba8(30, 38, 52, 255)
                };
                for y_off in [-11.0_f32, 0.0, 11.0] {
                    let span = (21.0_f32 * 21.0 - y_off * y_off).max(4.0).sqrt();
                    let mut pb = sk::PathBuilder::new();
                    pb.move_to(32.0 - span, 32.0 + y_off + 2.5);
                    pb.quad_to(32.0, 32.0 + y_off - 4.5, 32.0 + span, 32.0 + y_off + 2.5);
                    if let Some(sp) = pb.finish() {
                        c.stroke_path_color(&sp, stripe_col, 4.6, None);
                    }
                }
                c.stroke_path(&circ, Role::AccentStroke, 2.8, None);
            }
        }
        StudioIcon::Isophotes => {
            // Sculpted surface with concentric flowing topographic isophote contour rings
            if let Some(card) = IconCanvas::round_rect_path(9.0, 11.0, 46.0, 42.0, 8.0) {
                c.fill_path(&card, Role::P1, 0.9);
                c.stroke_path(&card, Role::Outline, 2.0, None);
            }
            for (rx, ry, role) in [
                (18.0, 14.0, Role::A3),
                (12.5, 9.5, Role::AccentStroke),
                (6.8, 5.0, Role::A2),
            ] {
                let pts = IconCanvas::ellipse_pts(32.0, 32.0, rx, ry, 28);
                c.stroke_poly(&pts, true, role, 2.4);
            }
            c.circle(32.0, 32.0, 2.4, Some(Role::AccentStroke), None);
        }
        StudioIcon::CurvatureComb => {
            let pts = IconCanvas::arc_pts(32.0, 54.0, 26.0, 26.0, PI * 1.14, PI * 1.86, 18);
            c.stroke_poly(&pts, false, Role::Ink, 2.8);
            let mut env = Vec::new();
            for (idx, p) in pts.iter().enumerate() {
                let dx = p.0 - 32.0;
                let dy = p.1 - 54.0;
                let l = dx.hypot(dy).max(1.0);
                let amp = 8.0 + 8.0 * ((idx as f32 / (pts.len() - 1) as f32) * PI).sin();
                let tip = (p.0 + dx / l * amp, p.1 + dy / l * amp);
                env.push(tip);
                if idx % 2 == 1 {
                    c.line(*p, tip, Role::AccentStroke, 2.2);
                }
            }
            c.stroke_poly(&env, false, Role::AccentStroke, 2.2);
        }
        StudioIcon::IsoGrid => {
            // Curved parametric U/V surface iso-grid
            let mut pb = sk::PathBuilder::new();
            pb.move_to(10.0, 44.0);
            pb.quad_to(32.0, 34.0, 54.0, 44.0);
            pb.line_to(54.0, 18.0);
            pb.quad_to(32.0, 8.0, 10.0, 18.0);
            pb.close();
            if let Some(bg) = pb.finish() {
                c.fill_path(&bg, Role::A1, 0.34);
                c.stroke_path(&bg, Role::AccentStroke, 2.4, None);
            }
            // Curved U iso-lines
            for f in [0.33_f32, 0.67] {
                let y = 18.0 + 26.0 * f;
                let mut u = sk::PathBuilder::new();
                u.move_to(10.0, y);
                u.quad_to(32.0, y - 10.0, 54.0, y);
                if let Some(up) = u.finish() {
                    c.stroke_path(&up, Role::AccentStroke, 2.0, None);
                }
            }
            // V iso-lines
            for x in [21.0, 32.0, 43.0] {
                let t = (x - 10.0) / 44.0;
                let lift = 5.0 * (t * PI).sin();
                c.line((x, 18.0 - lift), (x, 44.0 - lift), Role::Ink, 1.9);
            }
        }

        // ===================== Engineering Workbenches =====================
        StudioIcon::Group => {
            c.ground_shadow(32.0, 54.0, 20.0, 5.5);
            c.iso_box(-12.0, 12.0, -8.0, 8.0, -10.0, -4.0, 1.04, 32.0, 41.0, false);
            c.iso_cyl(-5.2, 0.0, 5.0, -4.0, 8.5, 1.04, 32.0, 41.0, true);
            c.iso_cyl(6.2, 0.0, 5.0, -4.0, 8.5, 1.04, 32.0, 41.0, true);
        }
        StudioIcon::BomTable => {
            // Crisp structured Bill of Materials table with colored header band & grid lines
            if let Some(tbl) = IconCanvas::round_rect_path(9.0, 11.0, 46.0, 42.0, 4.0) {
                c.fill_path(&tbl, Role::P1, 1.0);
                c.stroke_path(&tbl, Role::Outline, 2.1, None);
            }
            c.fill_stroke_poly(
                &[(9.0, 11.0), (55.0, 11.0), (55.0, 22.0), (9.0, 22.0)],
                Role::A2,
                Role::Outline,
                2.0,
            );
            for y in [32.0, 42.0] {
                c.line((10.0, y), (54.0, y), Role::Guide, 1.7);
            }
            c.line((23.0, 22.0), (23.0, 52.0), Role::Guide, 1.7);
            c.line((41.0, 22.0), (41.0, 52.0), Role::Guide, 1.7);
            for y in [27.0, 37.0, 47.0] {
                c.circle(16.0, y, 2.3, Some(Role::AccentStroke), None);
            }
        }
        StudioIcon::MassProps => {
            // Precision CG / Center-of-Mass alternating quadrant target emblem
            if let Some(p) = sk::PathBuilder::from_circle(32.0, 32.0, 15.5) {
                c.fill_path(&p, Role::P1, 1.0);
                c.stroke_path(&p, Role::Outline, 2.2, None);
            }
            // Alternating filled CG quadrants (classic engineering CG symbol!)
            let mut q1 = vec![(32.0, 32.0)];
            q1.extend(IconCanvas::arc_pts(
                32.0,
                32.0,
                15.0,
                15.0,
                -PI * 0.5,
                0.0,
                12,
            ));
            c.fill_poly(&q1, Role::A2);
            let mut q3 = vec![(32.0, 32.0)];
            q3.extend(IconCanvas::arc_pts(
                32.0,
                32.0,
                15.0,
                15.0,
                PI * 0.5,
                PI,
                12,
            ));
            c.fill_poly(&q3, Role::A2);
            c.line((32.0, 8.0), (32.0, 56.0), Role::Outline, 2.2);
            c.line((8.0, 32.0), (56.0, 32.0), Role::Outline, 2.2);
        }
        StudioIcon::MeasureDist => {
            // Precision caliper / dimension ruler with witness lines & double-headed arrow
            c.line((11.0, 12.0), (11.0, 32.0), Role::Ink, 2.2);
            c.line((53.0, 12.0), (53.0, 32.0), Role::Ink, 2.2);
            c.arrow((32.0, 19.0), (12.0, 19.0), Role::AccentStroke, 2.8, 5.8);
            c.arrow((32.0, 19.0), (52.0, 19.0), Role::AccentStroke, 2.8, 5.8);
            if let Some(rule) = IconCanvas::round_rect_path(9.0, 33.0, 46.0, 18.0, 3.0) {
                c.fill_path(&rule, Role::A1, 0.92);
                c.stroke_path(&rule, Role::Outline, 2.1, None);
            }
            for i in 1..6 {
                let x = 9.0 + i as f32 * 7.6;
                let h = if i % 2 == 0 { 10.0 } else { 6.2 };
                c.line((x, 33.0), (x, 33.0 + h), Role::Outline, 2.0);
            }
        }
        StudioIcon::DraftMap => {
            // Molded part with green (+draft) & crimson (undercut) faces + +Z pull arrow
            let left = [(12.0, 51.0), (32.0, 51.0), (32.0, 21.0), (19.0, 21.0)];
            let right = [(32.0, 51.0), (52.0, 51.0), (45.0, 21.0), (32.0, 21.0)];
            if let Some(lp) = IconCanvas::poly_path(&left, true) {
                c.fill_path_color(&lp, rgba8(46, 198, 136, 245));
                c.stroke_path(&lp, Role::Outline, 2.0, None);
            }
            if let Some(rp) = IconCanvas::poly_path(&right, true) {
                c.fill_path_color(&rp, rgba8(236, 86, 92, 245));
                c.stroke_path(&rp, Role::Outline, 2.0, None);
            }
            c.arrow((32.0, 23.0), (32.0, 7.0), Role::AccentStroke, 3.4, 6.5);
        }
        StudioIcon::Remesh => {
            let tri = [(32.0, 10.0), (54.0, 51.0), (10.0, 51.0)];
            c.fill_stroke_poly(&tri, Role::A1, Role::Outline, 2.2);
            c.line((21.0, 30.5), (43.0, 30.5), Role::AccentStroke, 2.2);
            c.line((21.0, 30.5), (32.0, 51.0), Role::AccentStroke, 2.2);
            c.line((43.0, 30.5), (32.0, 51.0), Role::AccentStroke, 2.2);
            for pt in [(32.0, 10.0), (21.0, 30.5), (43.0, 30.5), (32.0, 51.0)] {
                c.circle(pt.0, pt.1, 2.5, Some(Role::A2), Some((Role::Outline, 1.5)));
            }
        }
        StudioIcon::RepColors => {
            // Tri-colored Bézier (blue) / NURBS (violet) / Mesh (amber) isometric swatch cube
            let p = |x, y, z| IconCanvas::iso(x, y, z, 1.1, 32.0, 34.0);
            let top = [
                p(-10.5, -10.5, 10.0),
                p(10.5, -10.5, 10.0),
                p(10.5, 10.5, 10.0),
                p(-10.5, 10.5, 10.0),
            ];
            let left = [
                p(-10.5, 10.5, 10.0),
                p(10.5, 10.5, 10.0),
                p(10.5, 10.5, -10.0),
                p(-10.5, 10.5, -10.0),
            ];
            let right = [
                p(10.5, -10.5, 10.0),
                p(10.5, 10.5, 10.0),
                p(10.5, 10.5, -10.0),
                p(10.5, -10.5, -10.0),
            ];
            for (poly, col) in [
                (&top[..], rgba8(66, 156, 252, 250)),
                (&left[..], rgba8(158, 122, 248, 250)),
                (&right[..], rgba8(46, 200, 152, 250)),
            ] {
                if let Some(path) = IconCanvas::poly_path(poly, true) {
                    c.fill_path_color(&path, col);
                    c.stroke_path(&path, Role::Outline, 2.0, None);
                }
            }
        }
        StudioIcon::FormulaFx => {
            // Smooth calligraphic cubic-Bézier italic 'f' + crisp 'x'
            let mut f_stem = sk::PathBuilder::new();
            f_stem.move_to(30.0, 14.0);
            f_stem.cubic_to(22.0, 11.0, 21.0, 22.0, 19.0, 36.0);
            f_stem.cubic_to(17.5, 48.0, 15.0, 53.0, 10.0, 51.0);
            if let Some(fp) = f_stem.finish() {
                c.stroke_path(&fp, Role::AccentStroke, 4.4, None);
            }
            c.line((13.0, 29.0), (28.0, 29.0), Role::AccentStroke, 3.8);
            c.line((34.0, 27.0), (52.0, 47.0), Role::Ink, 4.0);
            c.line((52.0, 27.0), (34.0, 47.0), Role::Ink, 4.0);
        }
        StudioIcon::ExportFile => {
            // Clean technical CAD document sheet with bold outward export arrow
            let sheet = [
                (11.0, 10.0),
                (35.0, 10.0),
                (45.0, 20.0),
                (45.0, 54.0),
                (11.0, 54.0),
            ];
            c.fill_stroke_poly(&sheet, Role::P1, Role::Outline, 2.1);
            c.fill_stroke_poly(
                &[(35.0, 10.0), (35.0, 20.0), (45.0, 20.0)],
                Role::P2,
                Role::Outline,
                1.9,
            );
            // Export arrow badge breaking out right
            c.arrow((28.0, 37.0), (55.0, 37.0), Role::AccentStroke, 4.0, 8.5);
        }

        // ===================== Flat Monochrome App Bar & Navigation Icons =====================
        StudioIcon::FlatHome => {
            c.stroke_poly(
                &[(10.0, 30.0), (32.0, 11.0), (54.0, 30.0)],
                false,
                Role::Line,
                4.2,
            );
            c.stroke_poly(
                &[(17.0, 26.0), (17.0, 52.0), (47.0, 52.0), (47.0, 26.0)],
                false,
                Role::Line,
                4.0,
            );
            c.stroke_poly(
                &[(27.0, 52.0), (27.0, 37.0), (37.0, 37.0), (37.0, 52.0)],
                false,
                Role::Line,
                3.4,
            );
        }
        StudioIcon::FlatFile => {
            c.stroke_poly(
                &[
                    (14.0, 10.0),
                    (38.0, 10.0),
                    (50.0, 22.0),
                    (50.0, 54.0),
                    (14.0, 54.0),
                ],
                true,
                Role::Line,
                4.0,
            );
            c.stroke_poly(
                &[(38.0, 10.0), (38.0, 22.0), (50.0, 22.0)],
                false,
                Role::Line,
                3.6,
            );
        }
        StudioIcon::FlatSave => {
            c.stroke_poly(
                &[
                    (12.0, 12.0),
                    (44.0, 12.0),
                    (52.0, 20.0),
                    (52.0, 52.0),
                    (12.0, 52.0),
                ],
                true,
                Role::Line,
                4.0,
            );
            c.stroke_poly(
                &[(20.0, 12.0), (20.0, 26.0), (41.0, 26.0), (41.0, 12.0)],
                false,
                Role::Line,
                3.4,
            );
            c.stroke_poly(
                &[(20.0, 52.0), (20.0, 36.0), (44.0, 36.0), (44.0, 52.0)],
                false,
                Role::Line,
                3.4,
            );
        }
        StudioIcon::FlatUndo => {
            // Smooth connected cubic-Bézier return curve + crisp chevron arrowhead
            let mut pb = sk::PathBuilder::new();
            pb.move_to(14.0, 24.0);
            pb.line_to(36.0, 24.0);
            pb.cubic_to(52.0, 24.0, 52.0, 48.0, 35.0, 48.0);
            pb.line_to(22.0, 48.0);
            if let Some(p) = pb.finish() {
                c.stroke_path(&p, Role::Line, 4.4, None);
            }
            c.stroke_poly(
                &[(24.0, 14.0), (13.0, 24.0), (24.0, 34.0)],
                false,
                Role::Line,
                4.4,
            );
        }
        StudioIcon::FlatRedo => {
            let mut pb = sk::PathBuilder::new();
            pb.move_to(50.0, 24.0);
            pb.line_to(28.0, 24.0);
            pb.cubic_to(12.0, 24.0, 12.0, 48.0, 29.0, 48.0);
            pb.line_to(42.0, 48.0);
            if let Some(p) = pb.finish() {
                c.stroke_path(&p, Role::Line, 4.4, None);
            }
            c.stroke_poly(
                &[(40.0, 14.0), (51.0, 24.0), (40.0, 34.0)],
                false,
                Role::Line,
                4.4,
            );
        }
        StudioIcon::FlatSearch => {
            c.circle(27.0, 27.0, 15.0, None, Some((Role::Line, 4.2)));
            c.line((38.0, 38.0), (53.0, 53.0), Role::Line, 4.6);
        }
        StudioIcon::FlatFit => {
            for (sx, sy) in [(-1.0, -1.0), (1.0, -1.0), (1.0, 1.0), (-1.0, 1.0)] {
                let cx = 32.0 + sx * 20.0;
                let cy = 32.0 + sy * 20.0;
                c.stroke_poly(
                    &[(cx - sx * 9.0, cy), (cx, cy), (cx, cy - sy * 9.0)],
                    false,
                    Role::Line,
                    4.2,
                );
            }
            c.stroke_poly(
                &[(24.0, 24.0), (40.0, 24.0), (40.0, 40.0), (24.0, 40.0)],
                true,
                Role::AccentStroke,
                3.4,
            );
        }
        StudioIcon::FlatOrtho => {
            c.stroke_poly(
                &[
                    (14.0, 20.0),
                    (32.0, 10.0),
                    (50.0, 20.0),
                    (50.0, 44.0),
                    (32.0, 54.0),
                    (14.0, 44.0),
                ],
                true,
                Role::Line,
                3.8,
            );
            c.line((14.0, 20.0), (32.0, 30.0), Role::Line, 3.4);
            c.line((50.0, 20.0), (32.0, 30.0), Role::Line, 3.4);
            c.line((32.0, 30.0), (32.0, 54.0), Role::Line, 3.4);
        }
        StudioIcon::FlatDisplay => {
            c.circle(32.0, 32.0, 20.0, None, Some((Role::Line, 4.0)));
            let half: Vec<(f32, f32)> =
                IconCanvas::arc_pts(32.0, 32.0, 18.0, 18.0, -PI * 0.5, PI * 0.5, 20);
            c.fill_poly(&half, Role::A2);
        }
        StudioIcon::FlatWireframe => {
            c.stroke_poly(
                &[(12.0, 14.0), (52.0, 14.0), (52.0, 50.0), (12.0, 50.0)],
                true,
                Role::Line,
                3.6,
            );
            c.line((12.0, 14.0), (52.0, 50.0), Role::Line, 3.0);
            c.line((52.0, 14.0), (12.0, 50.0), Role::Line, 3.0);
            c.line((32.0, 14.0), (32.0, 50.0), Role::Line, 2.8);
        }
        StudioIcon::FlatCPlane => {
            c.stroke_poly(
                &[(8.0, 34.0), (32.0, 18.0), (56.0, 34.0), (32.0, 50.0)],
                true,
                Role::AccentStroke,
                3.8,
            );
            c.line((20.0, 26.0), (44.0, 42.0), Role::Line, 2.6);
            c.line((44.0, 26.0), (20.0, 42.0), Role::Line, 2.6);
        }
        StudioIcon::FlatPie => {
            c.circle(32.0, 32.0, 20.0, None, Some((Role::Line, 3.8)));
            c.circle(32.0, 32.0, 6.0, None, Some((Role::AccentStroke, 3.4)));
            for a in [0.0_f32, PI * 0.5, PI, PI * 1.5] {
                c.line(
                    (32.0 + 7.0 * a.cos(), 32.0 + 7.0 * a.sin()),
                    (32.0 + 20.0 * a.cos(), 32.0 + 20.0 * a.sin()),
                    Role::Line,
                    3.2,
                );
            }
        }
        StudioIcon::FlatHelp => {
            c.circle(32.0, 32.0, 21.0, None, Some((Role::Line, 3.8)));
            let q = IconCanvas::arc_pts(32.0, 24.5, 6.8, 6.8, PI, PI * 2.25, 18);
            c.stroke_poly(&q, false, Role::Line, 3.8);
            c.line((36.8, 29.2), (32.0, 35.5), Role::Line, 3.8);
            c.circle(32.0, 43.5, 2.7, Some(Role::Line), None);
        }
    }
    c.into_color_image()
}
