//! The gizmo, the readouts and the selection box, painted over the view.

use eframe::egui::{
    self, Align2, Color32, CornerRadius, FontId, Painter, Pos2, Rect, Stroke, Vec2,
};
use kernel_math::DVec3;

use crate::app::state::StudioApp;
use crate::selection::gizmo_pick::GizmoKind;
use crate::ui::theme::font;
use crate::ui::theme::{ACCENT, GREEN, RED, StudioTheme};
use crate::view::camera::project_to_screen;
use crate::view::matrix::Mat4;
use crate::view::snap::paint_3d_snap_glyph;

/// Paints a sleek, constant-screen-size, anti-aliased modern CAD 3D Gizmo directly onto
/// the viewport canvas using exact 3D-to-2D projection, back-to-front depth sorting,
/// translucent filled planar move tiles, 90° quarter-arc rotation handles (or depth-shaded
/// full rings in Rotate mode), solid dart arrowheads, solid scale blocks, and a clean center hub.
pub fn paint_modern_3d_gizmo(
    app: &StudioApp,
    painter: &Painter,
    vp: &Mat4,
    rect: Rect,
    theme: &StudioTheme,
) {
    let handles = app.active_gizmo_handles();
    if handles.is_empty() {
        return;
    }

    let halo_col = Color32::from_rgba_unmultiplied(10, 14, 22, 138);
    let hot_col = Color32::from_rgb(255, 236, 128);
    let dragging_any = app.gizmo_drag.is_some();

    let shift_for = |body_id: u64| -> DVec3 {
        if let Some(gd) = &app.gizmo_drag
            && gd.handle.body_id == body_id
        {
            match &gd.handle.kind {
                GizmoKind::TranslateAxis | GizmoKind::TranslatePlane { .. } => gd.delta_vec,
                _ => DVec3::ZERO,
            }
        } else {
            DVec3::ZERO
        }
    };

    let rgba_to_col = |c: [f32; 4], alpha_mul: f32| -> Color32 {
        Color32::from_rgba_unmultiplied(
            (c[0].clamp(0.0, 1.0) * 255.0) as u8,
            (c[1].clamp(0.0, 1.0) * 255.0) as u8,
            (c[2].clamp(0.0, 1.0) * 255.0) as u8,
            (c[3].clamp(0.0, 1.0) * alpha_mul.clamp(0.0, 1.0) * 255.0) as u8,
        )
    };

    // Sort handles back-to-front by projected representative depth (farther first, closer on top),
    // with planar tiles subtly underneath axis stems and uniform scale hub cleanly on top.
    let mut order: Vec<(usize, f32, i32)> = handles
        .iter()
        .enumerate()
        .map(|(idx, h)| {
            let sh = shift_for(h.body_id);
            let probe = match &h.kind {
                GizmoKind::TranslatePlane {
                    axis_u,
                    axis_v,
                    offset,
                    size,
                } => h.origin + sh + (*axis_u + *axis_v) * (*offset + *size * 0.5),
                GizmoKind::RotateRing {
                    axis_u,
                    axis_v,
                    radius,
                    start_rad,
                    end_rad,
                } => {
                    let mid = 0.5 * (*start_rad + *end_rad);
                    h.origin + sh + (*axis_u * mid.cos() + *axis_v * mid.sin()) * *radius
                }
                GizmoKind::ScaleUniform { .. } => h.origin + sh,
                _ => h.tip + sh,
            };
            let depth = project_to_screen(probe, vp, rect)
                .map(|(_, d)| d)
                .unwrap_or(0.5);
            let layer = match &h.kind {
                GizmoKind::SectionPlane { .. } | GizmoKind::TranslatePlane { .. } => 0,
                GizmoKind::RotateRing { .. } => 1,
                GizmoKind::TranslateAxis | GizmoKind::ScaleAxis | GizmoKind::ExtrudeCurve => 2,
                GizmoKind::ScaleUniform { .. } => 3,
            };
            (idx, depth, layer)
        })
        .collect();
    order.sort_by(|a, b| {
        a.2.cmp(&b.2)
            .then_with(|| b.1.partial_cmp(&a.1).unwrap_or(std::cmp::Ordering::Equal))
    });

    // Track whether a multi-axis body hub should be drawn cleanly in the center
    let mut body_hub: Option<(Pos2, bool)> = None;

    for (idx, _, _) in order {
        let h = &handles[idx];
        let sh = shift_for(h.body_id);
        let origin = h.origin + sh;
        let tip = h.tip + sh;

        let is_active = app
            .gizmo_drag
            .as_ref()
            .is_some_and(|gd| gd.handle.axis_name == h.axis_name);
        let is_hot = is_active || (!dragging_any && app.hovered_gizmo_axis == Some(h.axis_name));
        let alpha_mul = if dragging_any && !is_active {
            0.28
        } else {
            1.0
        };
        let fg = if is_hot {
            hot_col
        } else {
            rgba_to_col(h.color, alpha_mul)
        };
        let halo = halo_col.gamma_multiply(alpha_mul);

        let Some((p0, orig_depth)) = project_to_screen(origin, vp, rect) else {
            continue;
        };

        if matches!(
            h.kind,
            GizmoKind::TranslateAxis | GizmoKind::RotateRing { .. } | GizmoKind::ScaleAxis
        ) {
            body_hub = Some((p0, matches!(h.kind, GizmoKind::ScaleAxis)));
        }

        match &h.kind {
            GizmoKind::TranslatePlane {
                axis_u,
                axis_v,
                offset,
                size,
            } => {
                let q0 = origin + *axis_u * *offset + *axis_v * *offset;
                let q1 = q0 + *axis_u * *size;
                let q2 = q1 + *axis_v * *size;
                let q3 = q0 + *axis_v * *size;
                if let (Some((s0, _)), Some((s1, _)), Some((s2, _)), Some((s3, _))) = (
                    project_to_screen(q0, vp, rect),
                    project_to_screen(q1, vp, rect),
                    project_to_screen(q2, vp, rect),
                    project_to_screen(q3, vp, rect),
                ) {
                    let area2 =
                        ((s1.x - s0.x) * (s3.y - s0.y) - (s1.y - s0.y) * (s3.x - s0.x)).abs();
                    if area2 < 24.0 {
                        continue;
                    }
                    let fill_alpha = if is_hot {
                        155
                    } else {
                        (54.0 * alpha_mul) as u8
                    };
                    let fill = Color32::from_rgba_unmultiplied(fg.r(), fg.g(), fg.b(), fill_alpha);
                    let border_w = if is_hot { 2.0 } else { 1.4 };
                    painter.add(egui::Shape::convex_polygon(
                        vec![s0, s1, s2, s3],
                        fill,
                        Stroke::new(border_w, fg),
                    ));
                }
            }
            GizmoKind::RotateRing {
                axis_u,
                axis_v,
                radius,
                start_rad,
                end_rad,
            } => {
                let span = (*end_rad - *start_rad).abs();
                let is_full = span > std::f64::consts::PI * 1.5;
                let segs = if is_full { 56usize } else { 22usize };

                // Active rotation drag: translucent swept pie sector + crisp start/end spokes
                if is_active
                    && let Some(gd) = &app.gizmo_drag
                    && gd.value.abs() > 0.3
                {
                    let sweep = gd.value.to_radians();
                    let wsteps = ((gd.value.abs() / 5.0).ceil() as usize).clamp(6, 48);
                    let mut pts = Vec::with_capacity(wsteps + 2);
                    pts.push(p0);
                    let mut p_start_s = None;
                    let mut p_end_s = None;
                    for k in 0..=wsteps {
                        let a = *start_rad + sweep * (k as f64) / (wsteps as f64);
                        let p3 = origin + (*axis_u * a.cos() + *axis_v * a.sin()) * *radius;
                        if let Some((sp, _)) = project_to_screen(p3, vp, rect) {
                            if k == 0 {
                                p_start_s = Some(sp);
                            }
                            if k == wsteps {
                                p_end_s = Some(sp);
                            }
                            pts.push(sp);
                        }
                    }
                    if pts.len() >= 3 {
                        let sector_fill =
                            Color32::from_rgba_unmultiplied(fg.r(), fg.g(), fg.b(), 64);
                        // Draw triangle fan so even >180° concave sweeps render flawlessly
                        for w in pts[1..].windows(2) {
                            painter.add(egui::Shape::convex_polygon(
                                vec![p0, w[0], w[1]],
                                sector_fill,
                                Stroke::NONE,
                            ));
                        }
                    }
                    if let Some(ps) = p_start_s {
                        painter.line_segment(
                            [p0, ps],
                            Stroke::new(
                                1.4,
                                Color32::from_rgba_unmultiplied(fg.r(), fg.g(), fg.b(), 150),
                            ),
                        );
                    }
                    if let Some(pe) = p_end_s {
                        painter.line_segment([p0, pe], Stroke::new(2.0, fg));
                    }
                }

                let mut projected: Vec<(Pos2, f32)> = Vec::with_capacity(segs + 1);
                for k in 0..=segs {
                    let t = (k as f64) / (segs as f64);
                    let ang = *start_rad + (*end_rad - *start_rad) * t;
                    let p3 = origin + (*axis_u * ang.cos() + *axis_v * ang.sin()) * *radius;
                    if let Some(sp) = project_to_screen(p3, vp, rect) {
                        projected.push(sp);
                    }
                }
                if projected.len() >= 2 {
                    let fg_w = if is_hot { 3.1 } else { 2.2 };
                    if is_full {
                        let back_col = Color32::from_rgba_unmultiplied(
                            fg.r(),
                            fg.g(),
                            fg.b(),
                            (68.0 * alpha_mul) as u8,
                        );
                        for w in projected.windows(2) {
                            let avg_d = 0.5 * (w[0].1 + w[1].1);
                            if avg_d <= orig_depth + 0.002 {
                                painter
                                    .line_segment([w[0].0, w[1].0], Stroke::new(fg_w + 1.8, halo));
                                painter.line_segment([w[0].0, w[1].0], Stroke::new(fg_w, fg));
                            } else {
                                painter.line_segment([w[0].0, w[1].0], Stroke::new(1.3, back_col));
                            }
                        }
                    } else {
                        let poly: Vec<Pos2> = projected.iter().map(|(p, _)| *p).collect();
                        painter.add(egui::Shape::line(
                            poly.clone(),
                            Stroke::new(fg_w + 2.0, halo),
                        ));
                        painter.add(egui::Shape::line(poly.clone(), Stroke::new(fg_w, fg)));
                        // Crisp rounded endcaps on quarter-arc tips
                        if let (Some(&first), Some(&last)) = (poly.first(), poly.last()) {
                            let cap_r = if is_hot { 2.8 } else { 2.1 };
                            painter.circle_filled(first, cap_r + 0.9, halo);
                            painter.circle_filled(first, cap_r, fg);
                            painter.circle_filled(last, cap_r + 0.9, halo);
                            painter.circle_filled(last, cap_r, fg);
                        }
                    }
                }
            }
            GizmoKind::TranslateAxis | GizmoKind::ExtrudeCurve => {
                let Some((p1, _)) = project_to_screen(tip, vp, rect) else {
                    continue;
                };
                let delta = p1 - p0;
                let slen = delta.length();
                if slen < 10.0 {
                    continue;
                }
                let dir = delta / slen;
                let perp = Vec2::new(-dir.y, dir.x);
                let is_feature_arrow = matches!(h.kind, GizmoKind::ExtrudeCurve);
                let start_off: f32 = if is_feature_arrow { 2.0 } else { 5.2 };
                let head_len: f32 = if is_hot { 12.5 } else { 10.8 };
                let half_w: f32 = if is_hot { 5.0 } else { 4.3 };
                let stem_start = p0 + dir * start_off.min(slen * 0.25);
                let base = p1 - dir * head_len.min(slen * 0.45);
                let notch = base + dir * 2.1;

                let stem_w = if is_hot { 3.2 } else { 2.4 };
                painter.line_segment([stem_start, notch], Stroke::new(stem_w + 2.0, halo));
                painter.line_segment([stem_start, notch], Stroke::new(stem_w, fg));

                // Anchor ring on surface/curve for tactile 3D feature arrows
                if is_feature_arrow {
                    painter.circle_filled(p0, 3.2, halo);
                    painter.circle_filled(p0, 2.2, fg);
                }

                // Modern tapered solid dart/chevron arrowhead
                painter.add(egui::Shape::convex_polygon(
                    vec![p1, base + perp * half_w, notch],
                    fg,
                    Stroke::new(0.8, halo),
                ));
                painter.add(egui::Shape::convex_polygon(
                    vec![p1, notch, base - perp * half_w],
                    fg,
                    Stroke::new(0.8, halo),
                ));
                // Subtle bright specular spine along leading half
                let spec =
                    Color32::from_rgba_unmultiplied(255, 255, 255, if is_hot { 165 } else { 105 });
                painter.line_segment([p1, notch], Stroke::new(1.0, spec));

                // Show crisp compact label cleanly beyond tip when hovered/active or for feature handles
                if is_hot && matches!(h.kind, GizmoKind::TranslateAxis | GizmoKind::ExtrudeCurve) {
                    let lbl_pos = p1 + dir * 12.0;
                    painter.text(
                        lbl_pos + Vec2::new(0.8, 0.8),
                        Align2::CENTER_CENTER,
                        h.axis_name,
                        FontId::monospace(font::SMALL),
                        halo,
                    );
                    painter.text(
                        lbl_pos,
                        Align2::CENTER_CENTER,
                        h.axis_name,
                        FontId::monospace(font::SMALL),
                        fg,
                    );
                }
            }
            GizmoKind::ScaleAxis => {
                let Some((p1, _)) = project_to_screen(tip, vp, rect) else {
                    continue;
                };
                let delta = p1 - p0;
                let slen = delta.length();
                if slen < 10.0 {
                    continue;
                }
                let dir = delta / slen;
                let stem_start = p0 + dir * 9.5;
                let stem_end = p1 - dir * 4.5;
                let stem_w = if is_hot { 3.0 } else { 2.2 };
                if (stem_end - stem_start).dot(dir) > 1.0 {
                    painter.line_segment([stem_start, stem_end], Stroke::new(stem_w + 2.0, halo));
                    painter.line_segment([stem_start, stem_end], Stroke::new(stem_w, fg));
                }
                let box_sz = if is_hot { 8.8 } else { 7.4 };
                let r = Rect::from_center_size(p1, Vec2::splat(box_sz));
                painter.rect_filled(r.expand(1.1), CornerRadius::same(2), halo);
                painter.rect_filled(r, CornerRadius::same(2), fg);
                painter.rect_stroke(
                    r,
                    CornerRadius::same(2),
                    Stroke::new(0.9, Color32::from_rgba_unmultiplied(255, 255, 255, 130)),
                    egui::StrokeKind::Inside,
                );
            }
            GizmoKind::ScaleUniform { .. } => {
                let rad = if is_hot { 9.8 } else { 8.4 };
                painter.circle_stroke(p0, rad, Stroke::new(4.2, halo));
                painter.circle_filled(
                    p0,
                    rad - 1.0,
                    Color32::from_rgba_unmultiplied(
                        fg.r(),
                        fg.g(),
                        fg.b(),
                        if is_hot { 95 } else { 36 },
                    ),
                );
                painter.circle_stroke(p0, rad, Stroke::new(2.1, fg));
                painter.circle_filled(p0, 2.4, fg);
            }
            GizmoKind::SectionPlane {
                center,
                u_axis,
                v_axis,
                half_u,
                half_v,
                ..
            } => {
                // Translucent 3D section cutaway frame rectangle
                let c0 = *center - *u_axis * *half_u - *v_axis * *half_v;
                let c1 = *center + *u_axis * *half_u - *v_axis * *half_v;
                let c2 = *center + *u_axis * *half_u + *v_axis * *half_v;
                let c3 = *center - *u_axis * *half_u + *v_axis * *half_v;
                if let (Some((s0, _)), Some((s1, _)), Some((s2, _)), Some((s3, _))) = (
                    project_to_screen(c0, vp, rect),
                    project_to_screen(c1, vp, rect),
                    project_to_screen(c2, vp, rect),
                    project_to_screen(c3, vp, rect),
                ) {
                    let fill_a = if is_hot { 34 } else { 18 };
                    let fill = Color32::from_rgba_unmultiplied(fg.r(), fg.g(), fg.b(), fill_a);
                    let border_col = Color32::from_rgba_unmultiplied(
                        fg.r(),
                        fg.g(),
                        fg.b(),
                        if is_hot { 225 } else { 145 },
                    );
                    painter.add(egui::Shape::convex_polygon(
                        vec![s0, s1, s2, s3],
                        fill,
                        Stroke::new(if is_hot { 2.0 } else { 1.35 }, border_col),
                    ));
                }
                // Glowing directional slider arrow on the section frame edge
                let Some((p1, _)) = project_to_screen(tip, vp, rect) else {
                    continue;
                };
                let delta = p1 - p0;
                let slen = delta.length();
                if slen < 10.0 {
                    continue;
                }
                let dir = delta / slen;
                let perp = Vec2::new(-dir.y, dir.x);
                let head_len: f32 = if is_hot { 13.5 } else { 11.5 };
                let half_w: f32 = if is_hot { 5.4 } else { 4.6 };
                let base = p1 - dir * head_len.min(slen * 0.45);
                let notch = base + dir * 2.2;
                let stem_w = if is_hot { 3.4 } else { 2.6 };
                painter.line_segment([p0, notch], Stroke::new(stem_w + 2.0, halo));
                painter.line_segment([p0, notch], Stroke::new(stem_w, fg));
                // Frame edge grip tab pill
                painter.circle_filled(p0, 4.4, halo);
                painter.circle_filled(p0, 3.2, fg);
                // Solid directional dart arrowhead
                painter.add(egui::Shape::convex_polygon(
                    vec![p1, base + perp * half_w, notch],
                    fg,
                    Stroke::new(0.8, halo),
                ));
                painter.add(egui::Shape::convex_polygon(
                    vec![p1, notch, base - perp * half_w],
                    fg,
                    Stroke::new(0.8, halo),
                ));
                let lbl_pos = p1 + dir * 13.0;
                painter.text(
                    lbl_pos + Vec2::new(0.8, 0.8),
                    Align2::CENTER_CENTER,
                    h.axis_name,
                    FontId::monospace(font::SMALL),
                    halo,
                );
                painter.text(
                    lbl_pos,
                    Align2::CENTER_CENTER,
                    h.axis_name,
                    FontId::monospace(font::SMALL),
                    fg,
                );
            }
        }
    }

    // Modern jewel-like Center Origin Hub for Translate / Universal / Rotate modes
    if let Some((hub_p, is_scale_mode)) = body_hub
        && !is_scale_mode
    {
        let hub_r = 4.5;
        let hub_alpha = if dragging_any { 0.45 } else { 1.0 };
        let hub_ring = match theme.mode {
            crate::ui::theme::ThemeMode::Dark => Color32::from_rgb(236, 242, 250),
            crate::ui::theme::ThemeMode::Light => Color32::from_rgb(36, 44, 58),
        }
        .gamma_multiply(hub_alpha);
        painter.circle_filled(hub_p, hub_r + 1.2, halo_col.gamma_multiply(hub_alpha));
        painter.circle_filled(hub_p, hub_r, theme.panel_bg.gamma_multiply(hub_alpha));
        painter.circle_stroke(hub_p, hub_r, Stroke::new(1.6, hub_ring));
    }
}

/// Paints live on-viewport 3D dimension callouts during Modals, Gizmo drags, Edge selection,
/// modern vector 3D gizmos, and active Marquee Box Selection.
pub fn paint_live_viewport_hud(
    app: &StudioApp,
    painter: &Painter,
    vp: &Mat4,
    rect: Rect,
    theme: &StudioTheme,
) {
    // 1. Modern Anti-Aliased Vector 3D Gizmo + Caliper Overlays + Active 3D Object Snap Glyph
    paint_modern_3d_gizmo(app, painter, vp, rect, theme);
    app.measure
        .paint_viewport_overlays(painter, vp, rect, app.eng.unit, theme);
    if let Some(snap_pt) = app.active_snap_pt {
        paint_3d_snap_glyph(painter, vp, rect, snap_pt, theme);
    }

    // 2. Handle and value of the running command
    app.paint_drawn(painter, rect, theme);
    app.paint_live_command(painter, rect, theme);

    // 3. Active Marquee Box Selection overlay (Blue Window = L->R, Green Crossing = R->L)
    if let Some((a, b)) = app.marquee_drag {
        let mrect = Rect::from_two_pos(a, b);
        let crossing = b.x < a.x;
        let col = if crossing { GREEN } else { ACCENT };
        let fill = Color32::from_rgba_unmultiplied(col.r(), col.g(), col.b(), 28);
        painter.rect_filled(mrect, CornerRadius::same(2), fill);
        if crossing {
            // Crisp dashed border for Crossing Select (Right -> Left)
            paint_dashed_rect(painter, mrect, Stroke::new(1.5, col));
        } else {
            painter.rect_stroke(
                mrect,
                CornerRadius::same(2),
                Stroke::new(1.5, col),
                egui::StrokeKind::Inside,
            );
        }
        let domain_tag = match app.select_mode {
            crate::selection::state::SelectMode::Cv => "points",
            crate::selection::state::SelectMode::Edge => "Edges",
            crate::selection::state::SelectMode::Face => "Faces",
            crate::selection::state::SelectMode::Body
            | crate::selection::state::SelectMode::All => "Bodies",
        };
        let lbl = if crossing {
            format!("Crossing Select · {domain_tag}")
        } else {
            format!("Window Select · {domain_tag}")
        };
        painter.text(
            Pos2::new(mrect.left() + 6.0, mrect.top() - 9.0),
            Align2::LEFT_CENTER,
            lbl,
            FontId::monospace(font::SMALL),
            col,
        );
    }
    let _ = RED;
}

fn paint_dashed_rect(painter: &Painter, r: Rect, stroke: Stroke) {
    let edges = [
        (r.left_top(), r.right_top()),
        (r.right_top(), r.right_bottom()),
        (r.right_bottom(), r.left_bottom()),
        (r.left_bottom(), r.left_top()),
    ];
    for (p0, p1) in edges {
        let len = p0.distance(p1);
        if len < 1.0 {
            continue;
        }
        let dir = (p1 - p0) / len;
        let mut t = 0.0_f32;
        while t < len {
            let t_end = (t + 6.0).min(len);
            painter.line_segment([p0 + dir * t, p0 + dir * t_end], stroke);
            t += 10.0;
        }
    }
}
