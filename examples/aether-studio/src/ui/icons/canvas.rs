//! What the icons are drawn with.

use std::f32::consts::{PI, TAU};

use eframe::egui::ColorImage;
use tiny_skia as sk;

use crate::ui::icons::studio::IconAccent;

/// Palette role resolved dynamically for Dark/Light theme and workspace accent.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) enum Role {
    /// Architectural crisp dark edge ink for 3D solids (deep slate in both dark & light modes).
    Outline,
    /// Subtle bright specular rim catchlight for 3D top ridges & curved shoulders.
    Rim,
    /// Theme-aware primary line/ink color (bright on dark UI, deep ink on light UI).
    Ink,
    /// Passive 3D solid faces: bright top (`P1`), mid left (`P2`), shaded right (`P3`).
    P1,
    P2,
    P3,
    /// Active 3D solid faces: bright top (`A1`), sunlit mid left (`A2`), shaded deep right (`A3`).
    A1,
    A2,
    A3,
    /// High-contrast accent stroke/arrow/highlight (vibrant in dark mode, deep rich ink in light mode).
    AccentStroke,
    /// Secondary technical construction / reference / centerline guide.
    Guide,
    /// Monochrome flat icon stroke for App Bar & Viewport Navigation bar.
    Line,
    /// Soft grounded contact shadow beneath 3D CAD solids.
    Shadow,
}

pub(crate) fn rgba8(r: u8, g: u8, b: u8, a: u8) -> sk::Color {
    sk::Color::from_rgba8(r, g, b, a)
}

fn resolve_role(role: Role, accent: IconAccent, dark: bool) -> sk::Color {
    match role {
        Role::Outline => {
            if dark {
                rgba8(18, 24, 34, 245)
            } else {
                rgba8(32, 44, 62, 245)
            }
        }
        Role::Rim => {
            if dark {
                rgba8(236, 244, 255, 130)
            } else {
                rgba8(255, 255, 255, 170)
            }
        }
        Role::Shadow => {
            if dark {
                rgba8(6, 9, 14, 92)
            } else {
                rgba8(30, 44, 64, 42)
            }
        }
        Role::Ink => {
            if dark {
                rgba8(222, 231, 244, 255)
            } else {
                rgba8(36, 49, 68, 255)
            }
        }
        Role::Line => {
            if dark {
                rgba8(218, 228, 242, 255)
            } else {
                rgba8(40, 54, 74, 255)
            }
        }
        Role::P1 => {
            if dark {
                rgba8(152, 166, 188, 255)
            } else {
                rgba8(234, 240, 247, 255)
            }
        }
        Role::P2 => {
            if dark {
                rgba8(108, 122, 144, 255)
            } else {
                rgba8(194, 206, 222, 255)
            }
        }
        Role::P3 => {
            if dark {
                rgba8(74, 86, 106, 255)
            } else {
                rgba8(148, 164, 184, 255)
            }
        }
        Role::Guide => {
            if dark {
                rgba8(138, 158, 186, 225)
            } else {
                rgba8(102, 124, 150, 225)
            }
        }
        // True monotonic 3-point lighting ramp (A1 bright top > A2 sunlit mid > A3 shaded right)
        // plus high-contrast AccentStroke (vibrant bright in dark mode, rich deep ink in light mode)
        Role::A1 | Role::A2 | Role::A3 | Role::AccentStroke => {
            let (a1, a2, a3, stroke) = match (accent, dark) {
                (IconAccent::Blue, false) => (
                    [168, 214, 255],
                    [58, 144, 242],
                    [26, 98, 198],
                    [24, 96, 202],
                ),
                (IconAccent::Blue, true) => (
                    [158, 214, 255],
                    [66, 154, 252],
                    [30, 102, 204],
                    [118, 194, 255],
                ),
                (IconAccent::Orange, false) => (
                    [255, 210, 156],
                    [242, 134, 44],
                    [196, 86, 16],
                    [202, 88, 14],
                ),
                (IconAccent::Orange, true) => (
                    [255, 202, 142],
                    [244, 142, 54],
                    [190, 88, 20],
                    [255, 178, 96],
                ),
                (IconAccent::Green, false) => (
                    [168, 242, 206],
                    [36, 190, 128],
                    [18, 138, 90],
                    [18, 138, 90],
                ),
                (IconAccent::Green, true) => (
                    [154, 242, 200],
                    [44, 202, 138],
                    [20, 136, 92],
                    [92, 232, 172],
                ),
                (IconAccent::Teal, false) => (
                    [154, 242, 232],
                    [30, 186, 170],
                    [14, 132, 122],
                    [14, 130, 120],
                ),
                (IconAccent::Teal, true) => (
                    [142, 242, 230],
                    [38, 200, 184],
                    [18, 134, 126],
                    [94, 238, 224],
                ),
                (IconAccent::Gold, false) => (
                    [255, 236, 148],
                    [232, 172, 26],
                    [178, 118, 8],
                    [172, 114, 6],
                ),
                (IconAccent::Gold, true) => (
                    [255, 232, 130],
                    [240, 184, 40],
                    [178, 124, 14],
                    [255, 216, 88],
                ),
                (IconAccent::Violet, false) => (
                    [216, 202, 255],
                    [144, 108, 242],
                    [98, 62, 198],
                    [102, 66, 204],
                ),
                (IconAccent::Violet, true) => (
                    [210, 194, 255],
                    [156, 122, 248],
                    [102, 68, 204],
                    [194, 172, 255],
                ),
            };
            let rgb = match role {
                Role::A1 => a1,
                Role::A2 => a2,
                Role::A3 => a3,
                _ => stroke,
            };
            rgba8(rgb[0], rgb[1], rgb[2], 255)
        }
    }
}

/// High-precision 64×64 CAD icon canvas backed by `tiny-skia`.
pub(crate) struct IconCanvas {
    pixmap: sk::Pixmap,
    scale: f32,
    accent: IconAccent,
    dark: bool,
}

impl IconCanvas {
    pub(crate) fn new(px: u32, accent: IconAccent, dark: bool) -> Self {
        let pixmap = sk::Pixmap::new(px, px).expect("valid icon pixmap");
        Self {
            pixmap,
            scale: px as f32 / 64.0,
            accent,
            dark,
        }
    }

    pub(crate) fn color(&self, role: Role, alpha: f32) -> sk::Color {
        let mut c = resolve_role(role, self.accent, self.dark);
        c.set_alpha((c.alpha() * alpha).clamp(0.0, 1.0));
        c
    }

    fn paint_color(&self, c: sk::Color) -> sk::Paint<'static> {
        let mut p = sk::Paint::default();
        p.set_color(c);
        p.anti_alias = true;
        p
    }

    fn paint(&self, role: Role, alpha: f32) -> sk::Paint<'static> {
        self.paint_color(self.color(role, alpha))
    }

    fn stroke_cfg(&self, width_64: f32, dash: Option<&[f32]>) -> sk::Stroke {
        let mut s = sk::Stroke {
            width: (width_64 * self.scale).max(1.0),
            line_cap: sk::LineCap::Round,
            line_join: sk::LineJoin::Round,
            ..sk::Stroke::default()
        };
        if let Some(d) = dash {
            let scaled: Vec<f32> = d.iter().map(|v| (v * self.scale).max(1.0)).collect();
            s.dash = sk::StrokeDash::new(scaled, 0.0);
        }
        s
    }

    fn xform(&self) -> sk::Transform {
        sk::Transform::from_scale(self.scale, self.scale)
    }

    pub(crate) fn fill_path(&mut self, path: &sk::Path, role: Role, alpha: f32) {
        let p = self.paint(role, alpha);
        self.pixmap
            .fill_path(path, &p, sk::FillRule::Winding, self.xform(), None);
    }

    pub(crate) fn fill_path_color(&mut self, path: &sk::Path, col: sk::Color) {
        let p = self.paint_color(col);
        self.pixmap
            .fill_path(path, &p, sk::FillRule::Winding, self.xform(), None);
    }

    pub(crate) fn fill_path_linear(
        &mut self,
        path: &sk::Path,
        start: (f32, f32),
        end: (f32, f32),
        stops: Vec<sk::GradientStop>,
    ) {
        if let Some(shader) = sk::LinearGradient::new(
            sk::Point::from_xy(start.0, start.1),
            sk::Point::from_xy(end.0, end.1),
            stops,
            sk::SpreadMode::Pad,
            sk::Transform::identity(),
        ) {
            let p = sk::Paint {
                shader,
                anti_alias: true,
                ..Default::default()
            };
            self.pixmap
                .fill_path(path, &p, sk::FillRule::Winding, self.xform(), None);
        }
    }

    pub(crate) fn fill_path_radial(
        &mut self,
        path: &sk::Path,
        focal: (f32, f32),
        center: (f32, f32),
        radius: f32,
        stops: Vec<sk::GradientStop>,
    ) {
        if let Some(shader) = sk::RadialGradient::new(
            sk::Point::from_xy(focal.0, focal.1),
            0.0,
            sk::Point::from_xy(center.0, center.1),
            radius.max(0.5),
            stops,
            sk::SpreadMode::Pad,
            sk::Transform::identity(),
        ) {
            let p = sk::Paint {
                shader,
                anti_alias: true,
                ..Default::default()
            };
            self.pixmap
                .fill_path(path, &p, sk::FillRule::Winding, self.xform(), None);
        }
    }

    pub(crate) fn stroke_path(
        &mut self,
        path: &sk::Path,
        role: Role,
        width_64: f32,
        dash: Option<&[f32]>,
    ) {
        let p = self.paint(role, 1.0);
        let st = self.stroke_cfg(width_64, dash);
        if let Some(scaled) = path.clone().transform(self.xform()) {
            self.pixmap
                .stroke_path(&scaled, &p, &st, sk::Transform::identity(), None);
        }
    }

    pub(crate) fn stroke_path_color(
        &mut self,
        path: &sk::Path,
        col: sk::Color,
        width_64: f32,
        dash: Option<&[f32]>,
    ) {
        let p = self.paint_color(col);
        let st = self.stroke_cfg(width_64, dash);
        if let Some(scaled) = path.clone().transform(self.xform()) {
            self.pixmap
                .stroke_path(&scaled, &p, &st, sk::Transform::identity(), None);
        }
    }

    pub(crate) fn poly_path(pts: &[(f32, f32)], closed: bool) -> Option<sk::Path> {
        if pts.len() < 2 {
            return None;
        }
        let mut pb = sk::PathBuilder::new();
        pb.move_to(pts[0].0, pts[0].1);
        for &(x, y) in &pts[1..] {
            pb.line_to(x, y);
        }
        if closed {
            pb.close();
        }
        pb.finish()
    }

    pub(crate) fn round_rect_path(x: f32, y: f32, w: f32, h: f32, r: f32) -> Option<sk::Path> {
        let r = r.min(w * 0.5).min(h * 0.5).max(0.0);
        let k = r * 0.552_284_8;
        let x1 = x + w;
        let y1 = y + h;
        let mut pb = sk::PathBuilder::new();
        pb.move_to(x + r, y);
        pb.line_to(x1 - r, y);
        pb.cubic_to(x1 - r + k, y, x1, y + r - k, x1, y + r);
        pb.line_to(x1, y1 - r);
        pb.cubic_to(x1, y1 - r + k, x1 - r + k, y1, x1 - r, y1);
        pb.line_to(x + r, y1);
        pb.cubic_to(x + r - k, y1, x, y1 - r + k, x, y1 - r);
        pb.line_to(x, y + r);
        pb.cubic_to(x, y + r - k, x + r - k, y, x + r, y);
        pb.close();
        pb.finish()
    }

    pub(crate) fn fill_poly(&mut self, pts: &[(f32, f32)], fill: Role) {
        if let Some(p) = Self::poly_path(pts, true) {
            self.fill_path(&p, fill, 1.0);
        }
    }

    pub(crate) fn fill_poly_alpha(&mut self, pts: &[(f32, f32)], fill: Role, alpha: f32) {
        if let Some(p) = Self::poly_path(pts, true) {
            self.fill_path(&p, fill, alpha);
        }
    }

    pub(crate) fn fill_stroke_poly(
        &mut self,
        pts: &[(f32, f32)],
        fill: Role,
        stroke: Role,
        w: f32,
    ) {
        if let Some(p) = Self::poly_path(pts, true) {
            self.fill_path(&p, fill, 1.0);
            self.stroke_path(&p, stroke, w, None);
        }
    }

    pub(crate) fn stroke_poly(&mut self, pts: &[(f32, f32)], closed: bool, role: Role, w: f32) {
        if let Some(p) = Self::poly_path(pts, closed) {
            self.stroke_path(&p, role, w, None);
        }
    }

    pub(crate) fn line(&mut self, a: (f32, f32), b: (f32, f32), role: Role, w: f32) {
        self.stroke_poly(&[a, b], false, role, w);
    }

    pub(crate) fn dashed(&mut self, a: (f32, f32), b: (f32, f32), role: Role, w: f32) {
        if let Some(p) = Self::poly_path(&[a, b], false) {
            self.stroke_path(&p, role, w, Some(&[4.2, 3.6]));
        }
    }

    pub(crate) fn ground_shadow(&mut self, cx: f32, cy: f32, rx: f32, ry: f32) {
        let pts = Self::ellipse_pts(cx, cy, rx, ry, 28);
        if let Some(p) = Self::poly_path(&pts, true) {
            self.fill_path(&p, Role::Shadow, 1.0);
        }
    }

    pub(crate) fn circle(
        &mut self,
        cx: f32,
        cy: f32,
        r: f32,
        fill: Option<Role>,
        stroke: Option<(Role, f32)>,
    ) {
        if let Some(p) = sk::PathBuilder::from_circle(cx, cy, r) {
            if let Some(f) = fill {
                self.fill_path(&p, f, 1.0);
            }
            if let Some((sr, sw)) = stroke {
                self.stroke_path(&p, sr, sw, None);
            }
        }
    }

    pub(crate) fn ellipse_pts(cx: f32, cy: f32, rx: f32, ry: f32, segs: usize) -> Vec<(f32, f32)> {
        (0..segs)
            .map(|i| {
                let a = TAU * (i as f32) / (segs as f32);
                (cx + rx * a.cos(), cy + ry * a.sin())
            })
            .collect()
    }

    pub(crate) fn arc_pts(
        cx: f32,
        cy: f32,
        rx: f32,
        ry: f32,
        a0: f32,
        a1: f32,
        segs: usize,
    ) -> Vec<(f32, f32)> {
        (0..=segs)
            .map(|i| {
                let a = a0 + (a1 - a0) * (i as f32 / segs as f32);
                (cx + rx * a.cos(), cy + ry * a.sin())
            })
            .collect()
    }

    pub(crate) fn arrow(&mut self, a: (f32, f32), b: (f32, f32), role: Role, w: f32, head: f32) {
        self.line(a, b, role, w);
        self.arrowhead(a, b, role, w, head);
    }

    pub(crate) fn arrowhead(
        &mut self,
        from: (f32, f32),
        tip: (f32, f32),
        role: Role,
        w: f32,
        head: f32,
    ) {
        let dx = tip.0 - from.0;
        let dy = tip.1 - from.1;
        let len = dx.hypot(dy).max(1e-3);
        let ux = dx / len;
        let uy = dy / len;
        let px = -uy;
        let py = ux;
        let h1 = (
            tip.0 - ux * head + px * head * 0.58,
            tip.1 - uy * head + py * head * 0.58,
        );
        let h2 = (
            tip.0 - ux * head - px * head * 0.58,
            tip.1 - uy * head - py * head * 0.58,
        );
        self.stroke_poly(&[h1, tip, h2], false, role, w);
    }

    /// Canonical 30° isometric projection into the 64×64 canvas.
    pub(crate) fn iso(x: f32, y: f32, z: f32, s: f32, ox: f32, oy: f32) -> (f32, f32) {
        let sx = ox + (x - y) * 0.866_025_4 * s;
        let sy = oy + (x + y) * 0.5 * s - z * s;
        (sx, sy)
    }

    /// Draws an exact 30° isometric rectangular box `[x0..x1, y0..y1, z0..z1]` with true 3-point
    /// directional shading (`A1` top > `A2` left > `A3` shaded right), crisp `Outline` outlines,
    /// and a subtle top specular rim highlight.
    #[allow(clippy::too_many_arguments)]
    pub(crate) fn iso_box(
        &mut self,
        x0: f32,
        x1: f32,
        y0: f32,
        y1: f32,
        z0: f32,
        z1: f32,
        s: f32,
        ox: f32,
        oy: f32,
        active: bool,
    ) {
        let p = |x, y, z| Self::iso(x, y, z, s, ox, oy);
        let (f_top, f_left, f_right) = if active {
            (Role::A1, Role::A2, Role::A3)
        } else {
            (Role::P1, Role::P2, Role::P3)
        };
        let top = [p(x0, y0, z1), p(x1, y0, z1), p(x1, y1, z1), p(x0, y1, z1)];
        let left = [p(x0, y1, z1), p(x1, y1, z1), p(x1, y1, z0), p(x0, y1, z0)];
        let right = [p(x1, y0, z1), p(x1, y1, z1), p(x1, y1, z0), p(x1, y0, z0)];
        self.fill_stroke_poly(&left, f_left, Role::Outline, 2.0);
        self.fill_stroke_poly(&right, f_right, Role::Outline, 2.0);
        self.fill_stroke_poly(&top, f_top, Role::Outline, 2.0);
        // Subtle specular ridge highlight along front-top edges
        self.stroke_poly(&[top[3], top[2], top[1]], false, Role::Rim, 1.3);
    }

    /// Draws a crisp 30° isometric vertical cylinder with true linear cylindrical shading gradient.
    #[allow(clippy::too_many_arguments)]
    pub(crate) fn iso_cyl(
        &mut self,
        cx: f32,
        cy: f32,
        r: f32,
        z0: f32,
        z1: f32,
        s: f32,
        ox: f32,
        oy: f32,
        active: bool,
    ) {
        let tc = Self::iso(cx, cy, z1, s, ox, oy);
        let bc = Self::iso(cx, cy, z0, s, ox, oy);
        let rx = r * 1.225 * s;
        let ry = r * 0.707 * s;
        let mut body = Vec::new();
        for pt in Self::arc_pts(bc.0, bc.1, rx, ry, 0.0, PI, 20) {
            body.push(pt);
        }
        body.push((tc.0 - rx, tc.1));
        body.push((tc.0 + rx, tc.1));
        if let Some(body_path) = Self::poly_path(&body, true) {
            let (c_hi, c_mid, c_lo) = if active {
                (
                    self.color(Role::A1, 1.0),
                    self.color(Role::A2, 1.0),
                    self.color(Role::A3, 1.0),
                )
            } else {
                (
                    self.color(Role::P1, 1.0),
                    self.color(Role::P2, 1.0),
                    self.color(Role::P3, 1.0),
                )
            };
            self.fill_path_linear(
                &body_path,
                (tc.0 - rx, tc.1),
                (tc.0 + rx, tc.1),
                vec![
                    sk::GradientStop::new(0.0, c_mid),
                    sk::GradientStop::new(0.32, c_hi),
                    sk::GradientStop::new(0.72, c_mid),
                    sk::GradientStop::new(1.0, c_lo),
                ],
            );
        }
        self.line((tc.0 - rx, tc.1), (bc.0 - rx, bc.1), Role::Outline, 2.0);
        self.line((tc.0 + rx, tc.1), (bc.0 + rx, bc.1), Role::Outline, 2.0);
        let bot_arc = Self::arc_pts(bc.0, bc.1, rx, ry, 0.0, PI, 20);
        self.stroke_poly(&bot_arc, false, Role::Outline, 2.0);
        let top_el = Self::ellipse_pts(tc.0, tc.1, rx, ry, 30);
        self.fill_stroke_poly(
            &top_el,
            if active { Role::A1 } else { Role::P1 },
            Role::Outline,
            2.0,
        );
        let top_rim = Self::arc_pts(tc.0, tc.1, rx - 1.1, ry - 0.7, 0.15, PI - 0.15, 16);
        self.stroke_poly(&top_rim, false, Role::Rim, 1.2);
    }

    pub(crate) fn into_color_image(self) -> ColorImage {
        let w = self.pixmap.width() as usize;
        let h = self.pixmap.height() as usize;
        ColorImage::from_rgba_premultiplied([w, h], self.pixmap.data())
    }
}
