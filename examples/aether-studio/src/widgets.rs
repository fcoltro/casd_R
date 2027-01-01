use std::f32::consts::{FRAC_PI_2, TAU};

use eframe::egui::{
    self, Align2, Color32, CornerRadius, CursorIcon, FontId, Frame, Margin, Pos2, Sense, Shape,
    Stroke, StrokeKind, Vec2,
};
use kernel_math::DVec3;

use crate::camera::Camera;
use crate::icons::{CadIcon, paint_icon, round_icon_chip};
use crate::theme::{StudioTheme, ThemeMode};

/// Orientation navigator widget style in the top-right viewport corner.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum NavWidgetMode {
    Cube,
    Compass,
}

impl NavWidgetMode {
    pub fn toggled(self) -> Self {
        match self {
            Self::Cube => Self::Compass,
            Self::Compass => Self::Cube,
        }
    }
}

/// Interactive action returned by the upgraded top-right View Navigator.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum NavAction {
    None,
    HomeIso,
    TurnAround,
    ToggleMode,
}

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
    CubeFace {
        id: "top",
        label: "TOP",
        n: [0.0, 0.0, 1.0],
        vi: [4, 5, 6, 7],
    },
    CubeFace {
        id: "bot",
        label: "BOT",
        n: [0.0, 0.0, -1.0],
        vi: [0, 3, 2, 1],
    },
    CubeFace {
        id: "front",
        label: "FRONT",
        n: [0.0, -1.0, 0.0],
        vi: [0, 1, 5, 4],
    },
    CubeFace {
        id: "back",
        label: "BACK",
        n: [0.0, 1.0, 0.0],
        vi: [2, 3, 7, 6],
    },
    CubeFace {
        id: "right",
        label: "RIGHT",
        n: [1.0, 0.0, 0.0],
        vi: [1, 2, 6, 5],
    },
    CubeFace {
        id: "left",
        label: "LEFT",
        n: [-1.0, 0.0, 0.0],
        vi: [3, 0, 4, 7],
    },
];

/// Renders the View Navigator (either interactive 3D View Cube or 6-Axis View Compass)
/// flanked by floating round Home, 180° Turn-Around, and Cube/Compass toggle chips.
pub fn show_view_navigator(
    ui: &mut egui::Ui,
    cam: &mut Camera,
    nav_mode: NavWidgetMode,
    theme: &StudioTheme,
) -> NavAction {
    let mut action = NavAction::None;
    ui.horizontal(|ui| {
        ui.vertical(|ui| {
            ui.spacing_mut().item_spacing.y = 4.0;
            if round_icon_chip(
                ui,
                theme,
                CadIcon::Home,
                23.0,
                false,
                "Home Isometric View & Frame Scene",
            )
            .clicked()
            {
                action = NavAction::HomeIso;
            }
            if round_icon_chip(
                ui,
                theme,
                CadIcon::TurnAround,
                23.0,
                false,
                "Turn Camera Around 180°",
            )
            .clicked()
            {
                action = NavAction::TurnAround;
            }
            let (toggle_ic, toggle_tip) = match nav_mode {
                NavWidgetMode::Cube => (CadIcon::Compass, "Switch to 6-Axis View Compass"),
                NavWidgetMode::Compass => (CadIcon::Cube, "Switch to 3D View Cube"),
            };
            if round_icon_chip(ui, theme, toggle_ic, 23.0, false, toggle_tip).clicked() {
                action = NavAction::ToggleMode;
            }
        });

        match nav_mode {
            NavWidgetMode::Cube => show_view_cube(ui, cam, theme),
            NavWidgetMode::Compass => show_view_compass(ui, cam, theme),
        }
    });
    action
}

/// Interactive 3D Orientation View Cube drawn with `egui::Painter`:
/// click any face to snap camera view, drag to orbit smoothly.
pub fn show_view_cube(ui: &mut egui::Ui, cam: &mut Camera, theme: &StudioTheme) {
    let size = Vec2::splat(78.0);
    let (rect, resp) = ui.allocate_exact_size(size, Sense::click_and_drag());
    let painter = ui.painter_at(rect);

    let bg = match theme.mode {
        ThemeMode::Dark => Color32::from_rgba_unmultiplied(16, 20, 28, 175),
        ThemeMode::Light => Color32::from_rgba_unmultiplied(232, 237, 244, 210),
    };
    painter.rect(
        rect,
        CornerRadius::same(7),
        bg,
        Stroke::new(1.0, theme.divider),
        StrokeKind::Inside,
    );

    if resp.dragged() {
        let d = resp.drag_delta();
        cam.yaw -= f64::from(d.x) * 0.014;
        cam.pitch = (cam.pitch + f64::from(d.y) * 0.014).clamp(-1.53, 1.53);
    }

    let basis = cam.basis();
    let cx = rect.center().x;
    let cy = rect.center().y;
    let sc = 18.2_f64;

    let proj = |p: [f64; 3]| -> (Pos2, f64) {
        let v = DVec3::new(p[0], p[1], p[2]);
        let x = cx + (v.dot(basis.right) * sc) as f32;
        let y = cy - (v.dot(basis.up) * sc) as f32;
        let z = -v.dot(basis.fwd);
        (Pos2::new(x, y), z)
    };

    // RGB XYZ axis triad
    let (o2, _) = proj([0.0, 0.0, 0.0]);
    let axes = [
        ([1.68, 0.0, 0.0], Color32::from_rgb(232, 84, 84), "X"),
        ([0.0, 1.68, 0.0], Color32::from_rgb(50, 192, 128), "Y"),
        ([0.0, 0.0, 1.68], theme.accent, "Z"),
    ];
    for (p, col, lbl) in axes {
        let (p2, _) = proj(p);
        painter.line_segment([o2, p2], Stroke::new(1.5, col));
        painter.text(p2, Align2::CENTER_CENTER, lbl, FontId::monospace(9.2), col);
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
            theme.accent
        } else {
            let k = (*facing).clamp(0.0, 1.0);
            match theme.mode {
                ThemeMode::Dark => Color32::from_rgba_unmultiplied(
                    (36.0 + k * 28.0) as u8,
                    (42.0 + k * 32.0) as u8,
                    (54.0 + k * 38.0) as u8,
                    245,
                ),
                ThemeMode::Light => Color32::from_rgba_unmultiplied(
                    (206.0 + k * 42.0) as u8,
                    (212.0 + k * 40.0) as u8,
                    (222.0 + k * 32.0) as u8,
                    248,
                ),
            }
        };
        let stroke = Stroke::new(
            1.1,
            if is_hov {
                theme.accent_ink
            } else {
                theme.border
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
            FontId::proportional(8.6),
            if is_hov { theme.accent_ink } else { theme.text },
        );
    }

    if resp.clicked()
        && let Some(face_id) = hovered_face
    {
        cam.snap_view_animated(face_id);
    }

    let cursor = if resp.dragged() {
        CursorIcon::Grabbing
    } else if hovered_face.is_some() {
        CursorIcon::PointingHand
    } else {
        CursorIcon::Grab
    };
    resp.on_hover_cursor(cursor)
        .on_hover_text("Click face to snap camera · Drag to orbit");
}

/// Interactive 6-Axis Orientation View Compass (depth-sorted RGB `+X/+Y/+Z` solid tips and
/// `-X/-Y/-Z` hollow outline tips with hover backdrop disc, click-to-snap, and drag-to-orbit).
pub fn show_view_compass(ui: &mut egui::Ui, cam: &mut Camera, theme: &StudioTheme) {
    let size = Vec2::splat(78.0);
    let (rect, resp) = ui.allocate_exact_size(size, Sense::click_and_drag());
    let painter = ui.painter_at(rect);

    if resp.dragged() {
        let d = resp.drag_delta();
        cam.yaw -= f64::from(d.x) * 0.014;
        cam.pitch = (cam.pitch + f64::from(d.y) * 0.014).clamp(-1.53, 1.53);
    }

    let c = rect.center();
    let radius = 35.0_f32;
    let arm_len = 25.0_f64;

    // Subtle circular compass backdrop that brightens smoothly on hover
    let disc_bg = match (theme.mode, resp.hovered() || resp.dragged()) {
        (ThemeMode::Dark, true) => Color32::from_rgba_unmultiplied(44, 50, 64, 195),
        (ThemeMode::Dark, false) => Color32::from_rgba_unmultiplied(22, 26, 35, 130),
        (ThemeMode::Light, true) => Color32::from_rgba_unmultiplied(214, 222, 236, 200),
        (ThemeMode::Light, false) => Color32::from_rgba_unmultiplied(234, 239, 246, 150),
    };
    painter.circle(c, radius, disc_bg, Stroke::new(1.0, theme.divider));

    let basis = cam.basis();
    let x_col = Color32::from_rgb(232, 84, 84);
    let y_col = Color32::from_rgb(52, 192, 130);
    let z_col = theme.accent;

    struct AxisTip {
        view_id: &'static str,
        label: &'static str,
        dir: DVec3,
        color: Color32,
        positive: bool,
    }

    let tips = [
        AxisTip {
            view_id: "right",
            label: "X",
            dir: DVec3::X,
            color: x_col,
            positive: true,
        },
        AxisTip {
            view_id: "left",
            label: "-X",
            dir: -DVec3::X,
            color: x_col,
            positive: false,
        },
        AxisTip {
            view_id: "back",
            label: "Y",
            dir: DVec3::Y,
            color: y_col,
            positive: true,
        },
        AxisTip {
            view_id: "front",
            label: "-Y",
            dir: -DVec3::Y,
            color: y_col,
            positive: false,
        },
        AxisTip {
            view_id: "top",
            label: "Z",
            dir: DVec3::Z,
            color: z_col,
            positive: true,
        },
        AxisTip {
            view_id: "bot",
            label: "-Z",
            dir: -DVec3::Z,
            color: z_col,
            positive: false,
        },
    ];

    let mut projected: Vec<(&AxisTip, Pos2, f64)> = tips
        .iter()
        .map(|t| {
            let sx = c.x + (t.dir.dot(basis.right) * arm_len) as f32;
            let sy = c.y - (t.dir.dot(basis.up) * arm_len) as f32;
            let depth = -t.dir.dot(basis.fwd);
            (t, Pos2::new(sx, sy), depth)
        })
        .collect();
    projected.sort_by(|a, b| a.2.total_cmp(&b.2));

    let hover_pos = resp.hover_pos();
    let mut hovered_tip: Option<&'static str> = None;
    if let Some(hp) = hover_pos {
        for (tip, pos, _) in projected.iter().rev() {
            if (hp - *pos).length() <= 10.0 {
                hovered_tip = Some(tip.view_id);
                break;
            }
        }
    }

    for (tip, pos, depth) in &projected {
        let is_hov = hovered_tip == Some(tip.view_id);
        let fade = if *depth >= 0.0 { 1.0 } else { 0.62 };
        let col = tip.color.gamma_multiply(fade);
        if tip.positive {
            painter.line_segment([c, *pos], Stroke::new(1.8, col));
            let r = if is_hov { 8.8 } else { 7.6 };
            painter.circle_filled(*pos, r, if is_hov { tip.color } else { col });
            if is_hov {
                painter.circle_stroke(*pos, r + 1.0, Stroke::new(1.2, theme.accent_ink));
            }
            painter.text(
                *pos,
                Align2::CENTER_CENTER,
                tip.label,
                FontId::proportional(8.8),
                Color32::WHITE,
            );
        } else {
            let r = if is_hov { 7.6 } else { 6.2 };
            let fill = if is_hov { tip.color } else { theme.panel_bg };
            painter.circle(*pos, r, fill, Stroke::new(1.4, col));
            if is_hov {
                painter.text(
                    *pos,
                    Align2::CENTER_CENTER,
                    tip.label,
                    FontId::proportional(7.6),
                    Color32::WHITE,
                );
            }
        }
    }

    if resp.clicked()
        && let Some(view_id) = hovered_tip
    {
        cam.snap_view_animated(view_id);
    }

    let cursor = if resp.dragged() {
        CursorIcon::Grabbing
    } else if hovered_tip.is_some() {
        CursorIcon::PointingHand
    } else {
        CursorIcon::Grab
    };
    resp.on_hover_cursor(cursor)
        .on_hover_text("Click axis tip to snap view · Drag to orbit");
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

/// One persistent interactive viewport status pill (for active non-default overrides
/// like Section Cut, CPlane, Orthographic camera, Zebra/X-Ray shader, or Hidden Bodies).
#[derive(Debug, Clone)]
pub struct ViewportPill {
    pub id: &'static str,
    pub label: String,
    pub accent: Color32,
    pub tooltip: &'static str,
}

/// Renders compact, one-click dismissible viewport status pills beneath the top selection bar.
/// Returns `Some(pill.id)` if the user clicked the pill's `✕` dismiss button.
pub fn show_viewport_status_pills(
    ctx: &egui::Context,
    pills: &[ViewportPill],
    theme: &StudioTheme,
) -> Option<&'static str> {
    if pills.is_empty() {
        return None;
    }
    let mut dismissed: Option<&'static str> = None;
    egui::Area::new(egui::Id::unique("aether_vp_status_pills"))
        .anchor(
            Align2::CENTER_TOP,
            Vec2::new(0.0, crate::ribbon::TOP_CHROME_H + 8.0),
        )
        .show(ctx, |ui| {
            ui.horizontal(|ui| {
                ui.spacing_mut().item_spacing.x = 6.0;
                for pill in pills {
                    let bg = match theme.mode {
                        ThemeMode::Dark => Color32::from_rgba_unmultiplied(30, 35, 46, 236),
                        ThemeMode::Light => Color32::from_rgba_unmultiplied(252, 253, 255, 244),
                    };
                    let border = Color32::from_rgba_unmultiplied(
                        pill.accent.r(),
                        pill.accent.g(),
                        pill.accent.b(),
                        160,
                    );
                    Frame::NONE
                        .fill(bg)
                        .stroke(Stroke::new(1.0, border))
                        .corner_radius(CornerRadius::same(12))
                        .inner_margin(Margin::symmetric(8, 3))
                        .show(ui, |ui| {
                            ui.horizontal(|ui| {
                                ui.spacing_mut().item_spacing.x = 5.0;
                                let (dot_r, _) =
                                    ui.allocate_exact_size(Vec2::splat(7.0), Sense::hover());
                                ui.painter().circle_filled(dot_r.center(), 3.0, pill.accent);
                                ui.label(
                                    egui::RichText::new(&pill.label)
                                        .size(10.4)
                                        .strong()
                                        .color(theme.text),
                                );
                                let (x_rect, x_resp) =
                                    ui.allocate_exact_size(Vec2::splat(14.0), Sense::click());
                                let x_col = if x_resp.hovered() {
                                    theme.text
                                } else {
                                    theme.muted
                                };
                                paint_icon(
                                    ui.painter(),
                                    x_rect.shrink(2.0),
                                    CadIcon::Close,
                                    x_col,
                                    1.4,
                                );
                                if x_resp
                                    .on_hover_cursor(CursorIcon::PointingHand)
                                    .on_hover_text(pill.tooltip)
                                    .clicked()
                                {
                                    dismissed = Some(pill.id);
                                }
                            });
                        });
                }
            });
        });
    dismissed
}

/// One slice in the context-aware 8-wedge Radial Pie Menu (`Shift+Q`).
#[derive(Debug, Clone)]
pub struct PieItem {
    pub label: &'static str,
    pub kbd: &'static str,
    pub action: &'static str,
}

/// What the cursor does in a pie.
pub struct PieOutcome {
    pub hovered: Option<&'static str>,
    pub clicked: bool,
}

/// Renders an interactive 8-wedge Radial Pie Menu centered near `center`.
/// Returns `Some(action_id)` if clicked, or `Some("__close")` if cancelled.
pub fn show_radial_pie_menu(
    ctx: &egui::Context,
    center: Pos2,
    items: &[PieItem],
    theme: &StudioTheme,
) -> Option<&'static str> {
    let out = radial_pie(ctx, center, items, theme, None);
    out.clicked.then(|| out.hovered.unwrap_or("__close"))
}

/// Draws a pie. With `held` as its title it belongs to a held key: then the direction from
/// `center` chooses, however far away the cursor is.
pub fn radial_pie(
    ctx: &egui::Context,
    center: Pos2,
    items: &[PieItem],
    theme: &StudioTheme,
    held: Option<&str>,
) -> PieOutcome {
    let mut out = PieOutcome {
        hovered: None,
        clicked: false,
    };
    let screen = ctx.content_rect();
    let r_in = 34.0_f32;
    let r_out = 122.0_f32;
    let cx = center
        .x
        .clamp(screen.left() + r_out + 12.0, screen.right() - r_out - 12.0);
    let cy = center
        .y
        .clamp(screen.top() + r_out + 12.0, screen.bottom() - r_out - 12.0);
    let c = Pos2::new(cx, cy);

    egui::Area::new(egui::Id::unique("aether_pie_overlay"))
        .order(egui::Order::Foreground)
        .fixed_pos(screen.min)
        .show(ctx, |ui| {
            let (rect, resp) = ui.allocate_exact_size(screen.size(), Sense::click());
            let painter = ui.painter_at(rect);
            let scrim = match theme.mode {
                ThemeMode::Dark => Color32::from_black_alpha(64),
                ThemeMode::Light => Color32::from_rgba_unmultiplied(15, 23, 42, 34),
            };
            // A held pie may show a preview in the viewport.
            if held.is_none() {
                painter.rect_filled(rect, CornerRadius::ZERO, scrim);
            }

            let ptr = ui.ctx().pointer_hover_pos();
            let n = items.len().max(1);
            let step = TAU / (n as f32);

            let hovered_idx = ptr.and_then(|p| {
                let d = p - if held.is_some() { center } else { c };
                let dist = d.length();
                let range = if held.is_some() {
                    crate::pies::DEAD_RADIUS..=f32::INFINITY
                } else {
                    r_in..=r_out + 6.0
                };
                if !range.contains(&dist) {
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

                let segs = 12usize;
                let fill = if is_hov { theme.accent } else { theme.panel_bg };
                let stroke = Stroke::new(1.2, if is_hov { theme.accent } else { theme.border });

                // Exact quad-strip annular mesh (concave inner arc never clips or self-intersects)
                let mut mesh = egui::Mesh::default();
                let mut outline = Vec::with_capacity((segs + 1) * 2);
                for k in 0..=segs {
                    let a = a0 + (a1 - a0) * (k as f32 / segs as f32);
                    let po = Pos2::new(c.x + a.cos() * r_out, c.y + a.sin() * r_out);
                    let pi = Pos2::new(c.x + a.cos() * r_in, c.y + a.sin() * r_in);
                    mesh.colored_vertex(po, fill);
                    mesh.colored_vertex(pi, fill);
                    outline.push(po);
                }
                for k in (0..=segs).rev() {
                    let a = a0 + (a1 - a0) * (k as f32 / segs as f32);
                    outline.push(Pos2::new(c.x + a.cos() * r_in, c.y + a.sin() * r_in));
                }
                for k in 0..segs {
                    let o0 = (k * 2) as u32;
                    let i0 = o0 + 1;
                    let o1 = o0 + 2;
                    let i1 = o0 + 3;
                    mesh.add_triangle(o0, o1, i1);
                    mesh.add_triangle(o0, i1, i0);
                }
                painter.add(Shape::mesh(mesh));
                painter.add(Shape::closed_line(outline, stroke));

                let lr = (r_in + r_out) * 0.54;
                let lx = c.x + am.cos() * lr;
                let ly = c.y + am.sin() * lr;
                let dy = if item.kbd.is_empty() { 0.0 } else { -5.0 };
                painter.text(
                    Pos2::new(lx, ly + dy),
                    Align2::CENTER_CENTER,
                    item.label,
                    FontId::proportional(10.5),
                    if is_hov { theme.accent_ink } else { theme.text },
                );
                if !item.kbd.is_empty() {
                    painter.text(
                        Pos2::new(lx, ly + 8.0),
                        Align2::CENTER_CENTER,
                        item.kbd,
                        FontId::monospace(8.5),
                        if is_hov {
                            theme.accent_ink
                        } else {
                            theme.accent
                        },
                    );
                }
            }

            // Center cancel disc
            painter.circle(
                c,
                r_in - 3.0,
                theme.panel_header,
                Stroke::new(1.5, theme.border_hi),
            );
            match held {
                None => painter.text(
                    c,
                    Align2::CENTER_CENTER,
                    "ESC",
                    FontId::monospace(9.5),
                    theme.muted,
                ),
                Some(title) => painter.text(
                    c,
                    Align2::CENTER_CENTER,
                    title,
                    FontId::proportional(9.5),
                    theme.text,
                ),
            };
            out.hovered = hovered_idx.map(|i| items[i].action);
            out.clicked = resp.clicked();
        });

    out
}

/// Renders an architectural CAD dynamic metric scale bar in the bottom-left viewport corner
/// (`1 / 2 / 5 × 10^k` nice intervals dynamically scaled to camera zoom & active `LengthUnit`).
pub fn show_viewport_scale_bar(
    ctx: &egui::Context,
    cam: &Camera,
    viewport_rect: egui::Rect,
    unit: crate::workbenches::LengthUnit,
    theme: &StudioTheme,
    shift_right_for_legend: bool,
) {
    let px_per_world = cam.pixels_per_world_unit(viewport_rect.height());
    let px_per_unit = px_per_world / unit.factor().max(1e-6);
    if px_per_unit <= 1e-4 {
        return;
    }
    // Choose a clean 1 / 2 / 5 × 10^k ruler length targeting ~92 px on screen
    let target_units = 92.0 / px_per_unit;
    let exp = target_units.log10().floor();
    let pow10 = 10.0_f64.powf(exp);
    let mant = target_units / pow10;
    let nice_mult = if mant < 1.5 {
        1.0
    } else if mant < 3.5 {
        2.0
    } else if mant < 7.5 {
        5.0
    } else {
        10.0
    };
    let bar_units = nice_mult * pow10;
    let bar_px = ((bar_units * px_per_unit) as f32).clamp(44.0, 150.0);
    let lbl = if bar_units >= 1.0 && (bar_units - bar_units.round()).abs() < 1e-4 {
        format!("{:.0} {}", bar_units, unit.suffix())
    } else {
        format!("{:.2} {}", bar_units, unit.suffix())
    };
    let x_off = if shift_right_for_legend { 222.0 } else { 14.0 };
    egui::Area::new(egui::Id::unique("aether_vp_scale_bar"))
        .anchor(
            Align2::LEFT_BOTTOM,
            Vec2::new(x_off, -(crate::ribbon::HISTORY_BAR_H + 10.0)),
        )
        .interactable(false)
        .show(ctx, |ui| {
            let (r, _) = ui.allocate_exact_size(Vec2::new(bar_px + 12.0, 24.0), Sense::hover());
            let p = ui.painter();
            let y_base = r.bottom() - 4.0;
            let x0 = r.left() + 6.0;
            let x1 = x0 + bar_px;
            let xm = 0.5 * (x0 + x1);
            let ink = theme.text.gamma_multiply(0.84);
            p.line_segment(
                [Pos2::new(x0, y_base), Pos2::new(x1, y_base)],
                Stroke::new(1.5, ink),
            );
            p.line_segment(
                [Pos2::new(x0, y_base - 6.0), Pos2::new(x0, y_base)],
                Stroke::new(1.5, ink),
            );
            p.line_segment(
                [Pos2::new(xm, y_base - 3.5), Pos2::new(xm, y_base)],
                Stroke::new(1.1, theme.muted),
            );
            p.line_segment(
                [Pos2::new(x1, y_base - 6.0), Pos2::new(x1, y_base)],
                Stroke::new(1.5, ink),
            );
            p.text(
                Pos2::new(xm, y_base - 11.0),
                Align2::CENTER_CENTER,
                lbl,
                FontId::monospace(9.6),
                ink,
            );
        });
}
