use std::f32::consts::{FRAC_PI_2, TAU};

use eframe::egui::{self, Align2, Color32, CornerRadius, FontId, Pos2, Sense, Shape, Stroke, StrokeKind, Vec2};
use kernel_math::DVec3;

use crate::camera::Camera;
use crate::theme::{ACCENT, DARK_INK, MUTED, TEXT};

const CUBE_VERTS: [[f64; 3]; 8] = [
    [-1.0, -1.0, -1.0],
    [1.0, -1.0, -1.0],
    [1.0, 1.0, -1.0],
    [-1.0, 1.0, -1.0],
    [-1.0, -1.0, 1.0],
    [1.0, -1.0, 1.0],
    [1.0, 1.0, 1.0],
    [-1.0, 1.0, 1.0],
];

struct CubeFace {
    id: &'static str,
    label: &'static str,
    n: [f64; 3],
    vi: [usize; 4],
}

const CUBE_FACES: [CubeFace; 6] = [
    CubeFace { id: "top",   label: "TOP",   n: [0.0, 0.0, 1.0],  vi: [4, 5, 6, 7] },
    CubeFace { id: "bot",   label: "BOT",   n: [0.0, 0.0, -1.0], vi: [0, 3, 2, 1] },
    CubeFace { id: "front", label: "FRONT", n: [0.0, -1.0, 0.0], vi: [0, 1, 5, 4] },
    CubeFace { id: "back",  label: "BACK",  n: [0.0, 1.0, 0.0],  vi: [2, 3, 7, 6] },
    CubeFace { id: "right", label: "RIGHT", n: [1.0, 0.0, 0.0],  vi: [1, 2, 6, 5] },
    CubeFace { id: "left",  label: "LEFT",  n: [-1.0, 0.0, 0.0], vi: [3, 0, 4, 7] },
];

/// Interactive 3D Orientation View Cube drawn with `egui::Painter`:
/// click any face to snap camera view, drag to orbit smoothly.
pub fn show_view_cube(ui: &mut egui::Ui, cam: &mut Camera) {
    let size = Vec2::splat(78.0);
    let (rect, resp) = ui.allocate_exact_size(size, Sense::click_and_drag());
    let painter = ui.painter_at(rect);

    painter.rect_filled(
        rect,
        CornerRadius::same(7),
        Color32::from_rgba_unmultiplied(8, 11, 17, 150),
    );

    if resp.dragged() {
        let d = resp.drag_delta();
        cam.yaw -= f64::from(d.x) * 0.014;
        cam.pitch = (cam.pitch + f64::from(d.y) * 0.014).clamp(-1.53, 1.53);
    }

    let basis = cam.basis();
    let cx = rect.center().x;
    let cy = rect.center().y;
    let sc = 18.5_f64;

    let proj = |p: [f64; 3]| -> (Pos2, f64) {
        let v = DVec3::new(p[0], p[1], p[2]);
        let x = cx + (v.dot(basis.right) * sc) as f32;
        let y = cy - (v.dot(basis.up) * sc) as f32;
        let z = -v.dot(basis.fwd);
        (Pos2::new(x, y), z)
    };

    // RGB XYZ axis legs
    let (o2, _) = proj([0.0, 0.0, 0.0]);
    let axes = [
        ([1.68, 0.0, 0.0], Color32::from_rgb(248, 113, 113), "X"),
        ([0.0, 1.68, 0.0], Color32::from_rgb(52, 211, 153), "Y"),
        ([0.0, 0.0, 1.68], ACCENT, "Z"),
    ];
    for (p, col, lbl) in axes {
        let (p2, _) = proj(p);
        painter.line_segment([o2, p2], Stroke::new(1.5, col));
        painter.text(p2, Align2::CENTER_CENTER, lbl, FontId::monospace(9.5), col);
    }

    let pv: Vec<(Pos2, f64)> = CUBE_VERTS.iter().map(|&v| proj(v)).collect();
    let mut visible: Vec<(&CubeFace, [Pos2; 4], f64, f64)> = Vec::new();
    for f in &CUBE_FACES {
        let n = DVec3::new(f.n[0], f.n[1], f.n[2]);
        let facing = -n.dot(basis.fwd);
        if facing <= 0.02 {
            continue;
        }
        let pts = [pv[f.vi[0]].0, pv[f.vi[1]].0, pv[f.vi[2]].0, pv[f.vi[3]].0];
        let avg_z = (pv[f.vi[0]].1 + pv[f.vi[1]].1 + pv[f.vi[2]].1 + pv[f.vi[3]].1) * 0.25;
        visible.push((f, pts, avg_z, facing));
    }
    visible.sort_by(|a, b| a.2.total_cmp(&b.2));

    let hover_pos = resp.hover_pos();
    let mut hovered_face: Option<&'static str> = None;
    if let Some(hp) = hover_pos {
        for (f, pts, _, _) in visible.iter().rev() {
            if point_in_quad(hp, pts) {
                hovered_face = Some(f.id);
                break;
            }
        }
    }

    for (f, pts, _, facing) in &visible {
        let is_hov = hovered_face == Some(f.id);
        let fill = if is_hov {
            ACCENT
        } else {
            let k = (*facing).clamp(0.0, 1.0);
            Color32::from_rgba_unmultiplied(
                (28.0 + k * 28.0) as u8,
                (35.0 + k * 30.0) as u8,
                (48.0 + k * 38.0) as u8,
                242,
            )
        };
        let stroke = Stroke::new(
            1.2,
            if is_hov {
                Color32::from_rgb(224, 242, 254)
            } else {
                Color32::from_rgba_unmultiplied(255, 255, 255, 52)
            },
        );
        painter.add(Shape::convex_polygon(pts.to_vec(), fill, stroke));
        let mid = Pos2::new(
            (pts[0].x + pts[1].x + pts[2].x + pts[3].x) * 0.25,
            (pts[0].y + pts[1].y + pts[2].y + pts[3].y) * 0.25,
        );
        painter.text(
            mid,
            Align2::CENTER_CENTER,
            f.label,
            FontId::proportional(8.8),
            if is_hov { DARK_INK } else { TEXT },
        );
    }

    if resp.clicked()
        && let Some(face_id) = hovered_face
    {
        cam.snap_view(face_id);
    }
    resp.on_hover_text("Click face to snap camera · Drag to orbit");
}

fn point_in_quad(p: Pos2, q: &[Pos2; 4]) -> bool {
    let mut inside = false;
    let mut j = 3;
    for i in 0..4 {
        let a = q[i];
        let b = q[j];
        if ((a.y > p.y) != (b.y > p.y))
            && (p.x < (b.x - a.x) * (p.y - a.y) / (b.y - a.y + 1e-6) + a.x)
        {
            inside = !inside;
        }
        j = i;
    }
    inside
}

/// One slice in the context-aware 8-wedge Radial Pie Menu (`Shift+Q`).
#[derive(Debug, Clone)]
pub struct PieItem {
    pub label: &'static str,
    pub kbd: &'static str,
    pub action: &'static str,
}

/// Renders an interactive 8-wedge Radial Pie Menu centered near `center`.
/// Returns `Some(action_id)` if clicked, or `Some("__close")` if cancelled.
pub fn show_radial_pie_menu(
    ctx: &egui::Context,
    center: Pos2,
    items: &[PieItem],
) -> Option<&'static str> {
    let mut chosen: Option<&'static str> = None;
    let screen = ctx.content_rect();
    let r_in = 34.0_f32;
    let r_out = 122.0_f32;
    let cx = center.x.clamp(screen.left() + r_out + 12.0, screen.right() - r_out - 12.0);
    let cy = center.y.clamp(screen.top() + r_out + 12.0, screen.bottom() - r_out - 12.0);
    let c = Pos2::new(cx, cy);

    egui::Area::new(egui::Id::unique("aether_pie_overlay"))
        .order(egui::Order::Foreground)
        .fixed_pos(screen.min)
        .show(ctx, |ui| {
            let (rect, resp) = ui.allocate_exact_size(screen.size(), Sense::click());
            let painter = ui.painter_at(rect);
            painter.rect_filled(rect, CornerRadius::ZERO, Color32::from_black_alpha(64));

            let ptr = ui.ctx().pointer_hover_pos();
            let n = items.len().max(1);
            let step = TAU / (n as f32);

            let hovered_idx = ptr.and_then(|p| {
                let d = p - c;
                let dist = d.length();
                if dist < r_in || dist > r_out + 6.0 {
                    return None;
                }
                let mut ang = d.y.atan2(d.x) + FRAC_PI_2 + step * 0.5;
                while ang < 0.0 {
                    ang += TAU;
                }
                Some(((ang / step).floor() as usize) % n)
            });

            for (i, item) in items.iter().enumerate() {
                let a0 = -FRAC_PI_2 + (i as f32 - 0.5) * step;
                let a1 = -FRAC_PI_2 + (i as f32 + 0.5) * step;
                let am = 0.5 * (a0 + a1);
                let is_hov = hovered_idx == Some(i);

                let segs = 10usize;
                let mut poly = Vec::with_capacity((segs + 1) * 2);
                for k in 0..=segs {
                    let a = a0 + (a1 - a0) * (k as f32 / segs as f32);
                    poly.push(Pos2::new(c.x + a.cos() * r_out, c.y + a.sin() * r_out));
                }
                for k in (0..=segs).rev() {
                    let a = a0 + (a1 - a0) * (k as f32 / segs as f32);
                    poly.push(Pos2::new(c.x + a.cos() * r_in, c.y + a.sin() * r_in));
                }

                let fill = if is_hov {
                    Color32::from_rgba_unmultiplied(56, 189, 248, 86)
                } else {
                    Color32::from_rgba_unmultiplied(18, 23, 33, 238)
                };
                let stroke = Stroke::new(
                    1.2,
                    if is_hov {
                        ACCENT
                    } else {
                        Color32::from_rgba_unmultiplied(255, 255, 255, 34)
                    },
                );
                painter.add(Shape::convex_polygon(poly, fill, stroke));

                let lr = (r_in + r_out) * 0.54;
                let lx = c.x + am.cos() * lr;
                let ly = c.y + am.sin() * lr;
                let dy = if item.kbd.is_empty() { 0.0 } else { -5.0 };
                painter.text(
                    Pos2::new(lx, ly + dy),
                    Align2::CENTER_CENTER,
                    item.label,
                    FontId::proportional(10.5),
                    TEXT,
                );
                if !item.kbd.is_empty() {
                    painter.text(
                        Pos2::new(lx, ly + 8.0),
                        Align2::CENTER_CENTER,
                        item.kbd,
                        FontId::monospace(8.5),
                        Color32::from_rgb(125, 211, 252),
                    );
                }
            }

            // Center cancel disc
            painter.circle(
                c,
                r_in - 3.0,
                Color32::from_rgba_unmultiplied(12, 16, 25, 244),
                Stroke::new(1.5, Color32::from_rgba_unmultiplied(56, 189, 248, 140)),
            );
            painter.text(c, Align2::CENTER_CENTER, "ESC", FontId::monospace(9.5), MUTED);

            if resp.clicked() {
                if let Some(i) = hovered_idx {
                    chosen = Some(items[i].action);
                } else {
                    chosen = Some("__close");
                }
            }
            let _ = StrokeKind::Middle;
        });

    chosen
}
