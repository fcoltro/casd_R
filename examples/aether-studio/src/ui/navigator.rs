//! The cube and the compass that turn the view.

use eframe::egui::{
    self, Align2, Color32, CornerRadius, CursorIcon, FontId, Pos2, Sense, Shape, Stroke,
    StrokeKind, Vec2,
};
use kernel_math::DVec3;

use crate::ui::icons::simple::{CadIcon, round_icon_chip};
use crate::ui::theme::font;
use crate::ui::theme::{StudioTheme, ThemeMode};
use crate::view::camera::Camera;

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
                24.0,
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
                24.0,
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
            if round_icon_chip(ui, theme, toggle_ic, 24.0, false, toggle_tip).clicked() {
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
        painter.text(
            p2,
            Align2::CENTER_CENTER,
            lbl,
            FontId::monospace(font::SMALL),
            col,
        );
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
            // On the faces of a small cube, where longer names would touch.
            FontId::proportional(8.5),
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
                FontId::proportional(font::SMALL),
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
                    FontId::proportional(font::SMALL),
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
