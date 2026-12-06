//! Original `tiny-skia` HiDPI Palette-Role CAD Icon Renderer for Aether Studio
//! (`#![forbid(unsafe_code)]`, MIT OR Apache-2.0).
//!
//! Renders 48 original 64×64 vector CAD feature icons (exact 30° isometric passive-grey /
//! active-accent technical geometry) and flat monochrome app/navigation icons via `tiny-skia`
//! at native display pixel density (`logical_px * pixels_per_point`), caching GPU textures per
//! `(icon, accent, dark_mode, pixel_size)`.

use std::cell::RefCell;
use std::collections::HashMap;
use std::f32::consts::{PI, TAU};

use eframe::egui::{self, Color32, ColorImage, Pos2, Rect, TextureHandle, TextureOptions, Vec2};
use tiny_skia as sk;

/// Semantic accent ramp applied to active geometry & action cues in CAD icons.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum IconAccent {
    Blue,
    Orange,
    Green,
    Teal,
    Gold,
    Violet,
    Red,
}

/// Palette role resolved dynamically for Dark/Light theme and workspace accent.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Role {
    Ink,
    P1,
    P2,
    P3,
    A1,
    A2,
    A3,
    Guide,
    Line,
}

/// Complete catalog of Aether Studio's crisp HiDPI CAD ribbon, workbench, and navigation icons.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
#[allow(dead_code)]
pub enum StudioIcon {
    // Brand & Workspace marks
    AetherMark,
    WorkspaceDesign,
    // Sketch & 2D Curves
    NewSketch,
    Spline,
    Circle,
    Slot,
    LinePoly,
    // Solid Create
    Box,
    Cylinder,
    Sphere,
    Extrude,
    Revolve,
    Loft,
    Sweep,
    // Solid Modify & Arrange
    Fillet,
    Chamfer,
    Shell,
    PushPull,
    Draft,
    BooleanCut,
    BooleanUnion,
    PlaneCut,
    Move,
    Rotate,
    Scale,
    Mirror,
    Array,
    // Surfacing & Polygon
    CoonsSquare,
    Xnurbs,
    G2Fillet,
    ClassA,
    Subd,
    Thicken,
    SdfMesh,
    CurvatureComb,
    // Engineering Workbenches
    SheetMetal,
    UnfoldFlat,
    Nesting2D,
    Assembly,
    ToleranceGdt,
    DrawingHlr,
    CamMill,
    Print3D,
    FeaMesh,
    SimpTopOpt,
    MassProps,
    MeasureDist,
    MoldSplit,
    Remesh,
    FormulaFx,
    // Flat Monochrome App Bar & Viewport Navigation
    FlatHome,
    FlatFile,
    FlatSave,
    FlatUndo,
    FlatRedo,
    FlatSearch,
    FlatOrbit,
    FlatPan,
    FlatFit,
    FlatOrtho,
    FlatDisplay,
    FlatWireframe,
    FlatCPlane,
    FlatPie,
    FlatHelp,
}

impl StudioIcon {
    /// All 65 original vector icons in the catalog (useful for prewarm/validation).
    #[allow(dead_code)]
    pub const ALL: [Self; 65] = [
        Self::AetherMark,
        Self::WorkspaceDesign,
        Self::NewSketch,
        Self::Spline,
        Self::Circle,
        Self::Slot,
        Self::LinePoly,
        Self::Box,
        Self::Cylinder,
        Self::Sphere,
        Self::Extrude,
        Self::Revolve,
        Self::Loft,
        Self::Sweep,
        Self::Fillet,
        Self::Chamfer,
        Self::Shell,
        Self::PushPull,
        Self::Draft,
        Self::BooleanCut,
        Self::BooleanUnion,
        Self::PlaneCut,
        Self::Move,
        Self::Rotate,
        Self::Scale,
        Self::Mirror,
        Self::Array,
        Self::CoonsSquare,
        Self::Xnurbs,
        Self::G2Fillet,
        Self::ClassA,
        Self::Subd,
        Self::Thicken,
        Self::SdfMesh,
        Self::CurvatureComb,
        Self::SheetMetal,
        Self::UnfoldFlat,
        Self::Nesting2D,
        Self::Assembly,
        Self::ToleranceGdt,
        Self::DrawingHlr,
        Self::CamMill,
        Self::Print3D,
        Self::FeaMesh,
        Self::SimpTopOpt,
        Self::MassProps,
        Self::MeasureDist,
        Self::MoldSplit,
        Self::Remesh,
        Self::FormulaFx,
        Self::FlatHome,
        Self::FlatFile,
        Self::FlatSave,
        Self::FlatUndo,
        Self::FlatRedo,
        Self::FlatSearch,
        Self::FlatOrbit,
        Self::FlatPan,
        Self::FlatFit,
        Self::FlatOrtho,
        Self::FlatDisplay,
        Self::FlatWireframe,
        Self::FlatCPlane,
        Self::FlatPie,
        Self::FlatHelp,
    ];

    /// Default semantic accent ramp for this icon.
    pub fn default_accent(self) -> IconAccent {
        match self {
            Self::NewSketch | Self::Spline | Self::Circle | Self::Slot | Self::LinePoly => {
                IconAccent::Green
            }
            Self::Loft
            | Self::Sweep
            | Self::CoonsSquare
            | Self::Xnurbs
            | Self::G2Fillet
            | Self::ClassA
            | Self::Thicken
            | Self::CurvatureComb => IconAccent::Orange,
            Self::Subd | Self::Assembly | Self::ToleranceGdt => IconAccent::Gold,
            Self::SheetMetal | Self::UnfoldFlat | Self::Nesting2D | Self::FormulaFx => {
                IconAccent::Teal
            }
            Self::DrawingHlr => IconAccent::Violet,
            Self::CamMill | Self::Print3D => IconAccent::Orange,
            Self::FeaMesh | Self::SimpTopOpt | Self::SdfMesh => IconAccent::Red,
            Self::MassProps | Self::MeasureDist | Self::MoldSplit | Self::Remesh => {
                IconAccent::Green
            }
            _ => IconAccent::Blue,
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
struct CacheKey {
    icon: StudioIcon,
    accent: IconAccent,
    dark: bool,
    px: u32,
}

thread_local! {
    static ICON_CACHE: RefCell<HashMap<CacheKey, TextureHandle>> = RefCell::new(HashMap::new());
}

/// Returns (and caches) a HiDPI `egui::TextureHandle` for `icon` rasterized cleanly via `tiny-skia`.
pub fn icon_texture(
    ctx: &egui::Context,
    icon: StudioIcon,
    accent: IconAccent,
    dark: bool,
    logical_size: f32,
) -> TextureHandle {
    let ppp = ctx.pixels_per_point().clamp(1.0, 3.0);
    let px = ((logical_size * ppp).round() as u32).clamp(16, 128);
    let key = CacheKey {
        icon,
        accent,
        dark,
        px,
    };
    ICON_CACHE.with(|cache| {
        if let Some(tex) = cache.borrow().get(&key) {
            return tex.clone();
        }
        let img = rasterize_icon(icon, accent, dark, px);
        let tex = ctx.load_texture(
            format!("aether_ico_{icon:?}_{accent:?}_{dark}_{px}"),
            img,
            TextureOptions::LINEAR,
        );
        cache.borrow_mut().insert(key, tex.clone());
        tex
    })
}

/// Paints `icon` crisply centered inside `rect` using its cached HiDPI `tiny-skia` texture.
pub fn paint_studio_icon(
    ui: &egui::Ui,
    rect: Rect,
    icon: StudioIcon,
    accent: Option<IconAccent>,
    dark: bool,
    tint: Color32,
) {
    let logical = rect.width().min(rect.height()).max(12.0);
    let tex = icon_texture(
        ui.ctx(),
        icon,
        accent.unwrap_or_else(|| icon.default_accent()),
        dark,
        logical,
    );
    let uv = Rect::from_min_max(Pos2::ZERO, Pos2::new(1.0, 1.0));
    let sq = Rect::from_center_size(rect.center(), Vec2::splat(logical));
    ui.painter().image(tex.id(), sq, uv, tint);
}

fn resolve_role(role: Role, accent: IconAccent, dark: bool) -> sk::Color {
    let rgb = match (role, dark) {
        (Role::Ink, false) => [44, 59, 80],
        (Role::Ink, true) => [216, 226, 240],
        (Role::Line, false) => [44, 58, 78],
        (Role::Line, true) => [212, 222, 236],
        (Role::P1, false) => [230, 237, 245],
        (Role::P1, true) => [84, 96, 118],
        (Role::P2, false) => [190, 202, 218],
        (Role::P2, true) => [64, 74, 94],
        (Role::P3, false) => [150, 166, 186],
        (Role::P3, true) => [48, 57, 74],
        (Role::Guide, false) => [110, 134, 158],
        (Role::Guide, true) => [130, 150, 178],
        (Role::A1 | Role::A2 | Role::A3, _) => {
            let ramp = match (accent, dark) {
                (IconAccent::Blue, false) => ([182, 220, 252], [56, 144, 238], [28, 108, 212]),
                (IconAccent::Blue, true) => ([140, 204, 255], [64, 152, 252], [108, 184, 255]),
                (IconAccent::Orange, false) => ([254, 215, 170], [242, 136, 48], [208, 98, 18]),
                (IconAccent::Orange, true) => ([253, 196, 132], [245, 146, 62], [253, 174, 98]),
                (IconAccent::Green, false) => ([182, 244, 212], [38, 190, 130], [20, 148, 96]),
                (IconAccent::Green, true) => ([144, 240, 196], [48, 204, 142], [96, 228, 172]),
                (IconAccent::Teal, false) => ([164, 244, 234], [32, 188, 172], [14, 142, 130]),
                (IconAccent::Teal, true) => ([128, 240, 226], [42, 204, 188], [94, 232, 218]),
                (IconAccent::Gold, false) => ([254, 238, 156], [234, 178, 32], [194, 134, 10]),
                (IconAccent::Gold, true) => ([253, 228, 118], [242, 188, 44], [252, 212, 86]),
                (IconAccent::Violet, false) => ([220, 208, 254], [146, 114, 242], [112, 76, 218]),
                (IconAccent::Violet, true) => ([204, 188, 254], [160, 130, 248], [188, 166, 254]),
                (IconAccent::Red, false) => ([254, 198, 200], [232, 88, 94], [198, 48, 56]),
                (IconAccent::Red, true) => ([252, 172, 176], [240, 102, 108], [252, 138, 142]),
            };
            match role {
                Role::A1 => ramp.0,
                Role::A2 => ramp.1,
                _ => ramp.2,
            }
        }
    };
    sk::Color::from_rgba8(rgb[0], rgb[1], rgb[2], 255)
}

/// High-precision 64×64 CAD icon canvas backed by `tiny-skia`.
struct IconCanvas {
    pixmap: sk::Pixmap,
    scale: f32,
    accent: IconAccent,
    dark: bool,
}

impl IconCanvas {
    fn new(px: u32, accent: IconAccent, dark: bool) -> Self {
        let pixmap = sk::Pixmap::new(px, px).expect("valid icon pixmap");
        Self {
            pixmap,
            scale: px as f32 / 64.0,
            accent,
            dark,
        }
    }

    fn paint(&self, role: Role, alpha: f32) -> sk::Paint<'static> {
        let mut c = resolve_role(role, self.accent, self.dark);
        c.set_alpha((alpha).clamp(0.0, 1.0));
        let mut p = sk::Paint::default();
        p.set_color(c);
        p.anti_alias = true;
        p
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

    fn fill_path(&mut self, path: &sk::Path, role: Role, alpha: f32) {
        let p = self.paint(role, alpha);
        self.pixmap
            .fill_path(path, &p, sk::FillRule::Winding, self.xform(), None);
    }

    fn stroke_path(&mut self, path: &sk::Path, role: Role, width_64: f32, dash: Option<&[f32]>) {
        let p = self.paint(role, 1.0);
        let st = self.stroke_cfg(width_64, dash);
        if let Some(scaled) = path.clone().transform(self.xform()) {
            self.pixmap
                .stroke_path(&scaled, &p, &st, sk::Transform::identity(), None);
        }
    }

    fn poly_path(pts: &[(f32, f32)], closed: bool) -> Option<sk::Path> {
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

    fn fill_poly(&mut self, pts: &[(f32, f32)], fill: Role) {
        if let Some(p) = Self::poly_path(pts, true) {
            self.fill_path(&p, fill, 1.0);
        }
    }

    fn fill_stroke_poly(&mut self, pts: &[(f32, f32)], fill: Role, stroke: Role, w: f32) {
        if let Some(p) = Self::poly_path(pts, true) {
            self.fill_path(&p, fill, 1.0);
            self.stroke_path(&p, stroke, w, None);
        }
    }

    fn stroke_poly(&mut self, pts: &[(f32, f32)], closed: bool, role: Role, w: f32) {
        if let Some(p) = Self::poly_path(pts, closed) {
            self.stroke_path(&p, role, w, None);
        }
    }

    fn line(&mut self, a: (f32, f32), b: (f32, f32), role: Role, w: f32) {
        self.stroke_poly(&[a, b], false, role, w);
    }

    fn dashed(&mut self, a: (f32, f32), b: (f32, f32), role: Role, w: f32) {
        if let Some(p) = Self::poly_path(&[a, b], false) {
            self.stroke_path(&p, role, w, Some(&[4.2, 3.6]));
        }
    }

    fn circle(&mut self, cx: f32, cy: f32, r: f32, fill: Option<Role>, stroke: Option<(Role, f32)>) {
        if let Some(p) = sk::PathBuilder::from_circle(cx, cy, r) {
            if let Some(f) = fill {
                self.fill_path(&p, f, 1.0);
            }
            if let Some((sr, sw)) = stroke {
                self.stroke_path(&p, sr, sw, None);
            }
        }
    }

    fn ellipse_pts(cx: f32, cy: f32, rx: f32, ry: f32, segs: usize) -> Vec<(f32, f32)> {
        (0..segs)
            .map(|i| {
                let a = TAU * (i as f32) / (segs as f32);
                (cx + rx * a.cos(), cy + ry * a.sin())
            })
            .collect()
    }

    fn arc_pts(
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

    fn arrow(&mut self, a: (f32, f32), b: (f32, f32), role: Role, w: f32, head: f32) {
        self.line(a, b, role, w);
        let dx = b.0 - a.0;
        let dy = b.1 - a.1;
        let len = dx.hypot(dy).max(1e-3);
        let ux = dx / len;
        let uy = dy / len;
        let px = -uy;
        let py = ux;
        let h1 = (b.0 - ux * head + px * head * 0.62, b.1 - uy * head + py * head * 0.62);
        let h2 = (b.0 - ux * head - px * head * 0.62, b.1 - uy * head - py * head * 0.62);
        self.stroke_poly(&[h1, b, h2], false, role, w);
    }

    /// Canonical 30° isometric projection into the 64×64 canvas.
    fn iso(x: f32, y: f32, z: f32, s: f32, ox: f32, oy: f32) -> (f32, f32) {
        let sx = ox + (x - y) * 0.866_025_4 * s;
        let sy = oy + (x + y) * 0.5 * s - z * s;
        (sx, sy)
    }

    /// Draws an exact 30° isometric rectangular box `[x0..x1, y0..y1, z0..z1]` with consistent
    /// top/left/right shading (`active = true` uses `A1/A2/A3`; `false` uses `P1/P2/P3`).
    #[allow(clippy::too_many_arguments)]
    fn iso_box(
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
        self.fill_stroke_poly(&left, f_left, Role::Ink, 2.3);
        self.fill_stroke_poly(&right, f_right, Role::Ink, 2.3);
        self.fill_stroke_poly(&top, f_top, Role::Ink, 2.3);
    }

    /// Draws a crisp 30° isometric vertical cylinder centered at `(cx, cy)` spanning `z0..z1`.
    #[allow(clippy::too_many_arguments)]
    fn iso_cyl(&mut self, cx: f32, cy: f32, r: f32, z0: f32, z1: f32, s: f32, ox: f32, oy: f32, active: bool) {
        let tc = Self::iso(cx, cy, z1, s, ox, oy);
        let bc = Self::iso(cx, cy, z0, s, ox, oy);
        let rx = r * 1.225 * s;
        let ry = r * 0.707 * s;
        let mut body = Vec::new();
        for pt in Self::arc_pts(bc.0, bc.1, rx, ry, 0.0, PI, 18) {
            body.push(pt);
        }
        body.push((tc.0 - rx, tc.1));
        body.push((tc.0 + rx, tc.1));
        self.fill_poly(&body, if active { Role::A2 } else { Role::P2 });
        self.line((tc.0 - rx, tc.1), (bc.0 - rx, bc.1), Role::Ink, 2.3);
        self.line((tc.0 + rx, tc.1), (bc.0 + rx, bc.1), Role::Ink, 2.3);
        let bot_arc = Self::arc_pts(bc.0, bc.1, rx, ry, 0.0, PI, 18);
        self.stroke_poly(&bot_arc, false, Role::Ink, 2.3);
        let top_el = Self::ellipse_pts(tc.0, tc.1, rx, ry, 28);
        self.fill_stroke_poly(&top_el, if active { Role::A1 } else { Role::P1 }, Role::Ink, 2.3);
    }

    fn into_color_image(self) -> ColorImage {
        let w = self.pixmap.width() as usize;
        let h = self.pixmap.height() as usize;
        ColorImage::from_rgba_premultiplied([w, h], self.pixmap.data())
    }
}

/// Maps any `BodyKind` in the scene to its representative isometric HiDPI `StudioIcon`.
pub fn icon_for_body_kind(kind: &crate::document::BodyKind) -> StudioIcon {
    use crate::document::BodyKind;
    match kind {
        BodyKind::SolidBRep { .. } => StudioIcon::Box,
        BodyKind::CurvedTrimmed { .. } => StudioIcon::Cylinder,
        BodyKind::Curve3D { closed: true, .. } => StudioIcon::Circle,
        BodyKind::Curve3D { closed: false, .. } => StudioIcon::Spline,
        BodyKind::NurbsGroup { .. } => StudioIcon::Loft,
        BodyKind::BezierGroup { .. } => StudioIcon::ClassA,
        BodyKind::MultiSided { .. } => StudioIcon::Xnurbs,
        BodyKind::SubdCage { .. } => StudioIcon::Subd,
        BodyKind::SdfField(_) => StudioIcon::SdfMesh,
        BodyKind::PolygonMesh { .. } => StudioIcon::Remesh,
    }
}

/// Rasterizes `icon` at exact pixel resolution `px × px` into an `egui::ColorImage`.
pub fn rasterize_icon(icon: StudioIcon, accent: IconAccent, dark: bool, px: u32) -> ColorImage {
    let mut c = IconCanvas::new(px, accent, dark);
    match icon {
        StudioIcon::AetherMark | StudioIcon::WorkspaceDesign => {
            c.iso_box(-10.0, 10.0, -10.0, 10.0, -10.0, 10.0, 1.15, 32.0, 34.0, true);
            // Crisp geometric A-cutout chevron on front
            c.stroke_poly(&[(22.0, 40.0), (32.0, 18.0), (42.0, 40.0)], false, Role::Ink, 3.0);
        }
        StudioIcon::NewSketch => {
            c.fill_stroke_poly(&[(10.0, 14.0), (50.0, 14.0), (50.0, 50.0), (10.0, 50.0)], Role::P1, Role::Guide, 2.0);
            c.stroke_poly(&[(18.0, 42.0), (18.0, 22.0), (42.0, 22.0), (42.0, 42.0)], true, Role::A3, 3.6);
            c.circle(18.0, 22.0, 3.2, Some(Role::A1), Some((Role::A3, 2.2)));
            c.circle(42.0, 42.0, 3.2, Some(Role::A1), Some((Role::A3, 2.2)));
            c.line((48.0, 10.0), (48.0, 22.0), Role::A3, 3.4);
            c.line((42.0, 16.0), (54.0, 16.0), Role::A3, 3.4);
        }
        StudioIcon::Spline => {
            let mut pb = sk::PathBuilder::new();
            pb.move_to(10.0, 48.0);
            pb.cubic_to(16.0, 12.0, 44.0, 54.0, 54.0, 16.0);
            if let Some(p) = pb.finish() {
                c.stroke_path(&p, Role::A3, 4.0, None);
            }
            c.dashed((10.0, 48.0), (22.0, 18.0), Role::Guide, 1.8);
            c.dashed((54.0, 16.0), (42.0, 46.0), Role::Guide, 1.8);
            for (x, y) in [(10.0, 48.0), (22.0, 18.0), (42.0, 46.0), (54.0, 16.0)] {
                c.circle(x, y, 3.4, Some(Role::A1), Some((Role::Ink, 2.0)));
            }
        }
        StudioIcon::Circle => {
            c.circle(32.0, 32.0, 21.0, Some(Role::A1), Some((Role::A3, 3.8)));
            c.dashed((32.0, 32.0), (53.0, 32.0), Role::Guide, 2.2);
            c.circle(32.0, 32.0, 3.2, Some(Role::Ink), None);
        }
        StudioIcon::Slot => {
            let mut pts = Vec::new();
            pts.extend(IconCanvas::arc_pts(44.0, 32.0, 11.0, 11.0, -PI * 0.5, PI * 0.5, 14));
            pts.extend(IconCanvas::arc_pts(20.0, 32.0, 11.0, 11.0, PI * 0.5, PI * 1.5, 14));
            c.fill_stroke_poly(&pts, Role::A1, Role::A3, 3.6);
            c.dashed((20.0, 32.0), (44.0, 32.0), Role::Guide, 2.2);
            c.circle(20.0, 32.0, 2.8, Some(Role::Ink), None);
            c.circle(44.0, 32.0, 2.8, Some(Role::Ink), None);
        }
        StudioIcon::LinePoly => {
            c.stroke_poly(&[(10.0, 48.0), (26.0, 16.0), (42.0, 36.0), (54.0, 16.0)], false, Role::A3, 3.8);
            for (x, y) in [(10.0, 48.0), (26.0, 16.0), (42.0, 36.0), (54.0, 16.0)] {
                c.circle(x, y, 3.5, Some(Role::A1), Some((Role::Ink, 2.0)));
            }
        }
        StudioIcon::Box => {
            c.iso_box(-11.0, 11.0, -11.0, 11.0, -10.0, 10.0, 1.15, 32.0, 34.0, true);
        }
        StudioIcon::Cylinder => {
            c.iso_cyl(0.0, 0.0, 11.5, -10.0, 11.0, 1.15, 32.0, 34.0, true);
        }
        StudioIcon::Sphere => {
            c.circle(32.0, 32.0, 22.0, Some(Role::A2), Some((Role::Ink, 2.5)));
            c.circle(25.0, 23.0, 9.0, Some(Role::A1), None);
            let eq = IconCanvas::arc_pts(32.0, 33.0, 22.0, 8.0, 0.0, PI, 20);
            c.stroke_poly(&eq, false, Role::Ink, 1.9);
        }
        StudioIcon::Extrude => {
            c.iso_box(-11.0, 11.0, -11.0, 11.0, -12.0, -6.0, 1.1, 32.0, 40.0, false);
            c.iso_box(-7.0, 7.0, -7.0, 7.0, -6.0, 11.0, 1.1, 32.0, 40.0, true);
            c.arrow((32.0, 26.0), (32.0, 7.0), Role::A3, 3.4, 7.5);
        }
        StudioIcon::Revolve => {
            c.iso_cyl(0.0, 0.0, 11.0, -7.0, 7.0, 1.05, 32.0, 35.0, true);
            c.dashed((32.0, 6.0), (32.0, 58.0), Role::Guide, 2.4);
            let arc = IconCanvas::arc_pts(32.0, 15.0, 16.0, 6.0, 0.3, PI * 1.45, 20);
            c.stroke_poly(&arc, false, Role::A3, 3.0);
        }
        StudioIcon::Loft => {
            let b0 = IconCanvas::ellipse_pts(32.0, 48.0, 20.0, 8.5, 26);
            let b1 = IconCanvas::ellipse_pts(32.0, 16.0, 12.0, 5.5, 26);
            let skin = [(12.0, 48.0), (20.0, 16.0), (44.0, 16.0), (52.0, 48.0)];
            c.fill_poly(&skin, Role::A2);
            c.fill_stroke_poly(&b0, Role::P2, Role::Ink, 2.2);
            c.line((12.0, 48.0), (20.0, 16.0), Role::Ink, 2.3);
            c.line((52.0, 48.0), (44.0, 16.0), Role::Ink, 2.3);
            c.fill_stroke_poly(&b1, Role::A1, Role::Ink, 2.2);
        }
        StudioIcon::Sweep => {
            let mut pb = sk::PathBuilder::new();
            pb.move_to(14.0, 50.0);
            pb.cubic_to(14.0, 22.0, 48.0, 38.0, 48.0, 14.0);
            if let Some(p) = pb.finish() {
                c.stroke_path(&p, Role::A2, 14.0, None);
                c.stroke_path(&p, Role::A1, 8.0, None);
                c.stroke_path(&p, Role::Guide, 2.2, Some(&[4.0, 3.5]));
            }
            c.circle(14.0, 50.0, 7.0, Some(Role::P1), Some((Role::Ink, 2.2)));
            c.circle(48.0, 14.0, 7.0, Some(Role::A1), Some((Role::Ink, 2.2)));
        }
        StudioIcon::Fillet => {
            c.iso_box(-11.0, 11.0, -11.0, 11.0, -10.0, 10.0, 1.12, 32.0, 34.0, false);
            // Highlighted rounded front-top fillet ribbon
            let pts = [(14.0, 22.0), (32.0, 32.0), (50.0, 22.0), (45.0, 15.0), (32.0, 22.0), (19.0, 15.0)];
            c.fill_stroke_poly(&pts, Role::A2, Role::Ink, 2.3);
        }
        StudioIcon::Chamfer => {
            c.iso_box(-11.0, 11.0, -11.0, 11.0, -10.0, 10.0, 1.12, 32.0, 34.0, false);
            // Beveled flat chamfer strip along front edge
            let bev = [(26.0, 32.0), (38.0, 32.0), (38.0, 54.0), (26.0, 54.0)];
            c.fill_stroke_poly(&bev, Role::A2, Role::Ink, 2.3);
        }
        StudioIcon::Shell => {
            c.iso_box(-11.0, 11.0, -11.0, 11.0, -10.0, 10.0, 1.12, 32.0, 34.0, false);
            // Hollow inner pocket recessed into top face
            let p = |x, y, z| IconCanvas::iso(x, y, z, 1.12, 32.0, 34.0);
            let inner = [p(-7.0, -7.0, 10.0), p(7.0, -7.0, 10.0), p(7.0, 7.0, 10.0), p(-7.0, 7.0, 10.0)];
            c.fill_stroke_poly(&inner, Role::A2, Role::A3, 2.4);
        }
        StudioIcon::PushPull => {
            c.iso_box(-11.0, 4.0, -10.0, 10.0, -10.0, 10.0, 1.05, 29.0, 35.0, false);
            c.iso_box(4.0, 11.0, -10.0, 10.0, -10.0, 10.0, 1.05, 29.0, 35.0, true);
            c.arrow((42.0, 34.0), (57.0, 26.0), Role::A3, 3.4, 7.0);
        }
        StudioIcon::Draft => {
            let base = [(12.0, 52.0), (52.0, 52.0), (44.0, 14.0), (20.0, 14.0)];
            c.fill_stroke_poly(&base, Role::P2, Role::Ink, 2.4);
            c.dashed((52.0, 52.0), (52.0, 12.0), Role::Guide, 2.0);
            c.line((44.0, 14.0), (52.0, 52.0), Role::A3, 3.6);
        }
        StudioIcon::BooleanCut => {
            c.iso_box(-11.0, 7.0, -10.0, 8.0, -9.0, 9.0, 1.0, 27.0, 37.0, false);
            c.iso_box(-1.0, 12.0, -2.0, 11.0, -1.0, 12.0, 1.0, 34.0, 29.0, true);
        }
        StudioIcon::BooleanUnion => {
            c.iso_box(-11.0, 7.0, -10.0, 8.0, -9.0, 9.0, 1.0, 27.0, 37.0, true);
            c.iso_box(-1.0, 12.0, -2.0, 11.0, -1.0, 12.0, 1.0, 34.0, 29.0, true);
        }
        StudioIcon::PlaneCut => {
            c.iso_box(-10.0, 10.0, -10.0, 10.0, -9.0, 9.0, 1.0, 32.0, 34.0, false);
            c.fill_stroke_poly(&[(10.0, 44.0), (54.0, 20.0), (54.0, 30.0), (10.0, 54.0)], Role::A1, Role::A3, 2.6);
        }
        StudioIcon::Move => {
            c.arrow((32.0, 32.0), (32.0, 8.0), Role::A3, 3.6, 8.0);
            c.arrow((32.0, 32.0), (32.0, 56.0), Role::A3, 3.6, 8.0);
            c.arrow((32.0, 32.0), (8.0, 32.0), Role::A3, 3.6, 8.0);
            c.arrow((32.0, 32.0), (56.0, 32.0), Role::A3, 3.6, 8.0);
        }
        StudioIcon::Rotate => {
            let arc = IconCanvas::arc_pts(32.0, 32.0, 20.0, 20.0, -0.4, PI * 1.35, 28);
            c.stroke_poly(&arc, false, Role::A3, 3.8);
            c.arrow((48.0, 16.0), (52.0, 26.0), Role::A3, 3.4, 8.0);
            c.circle(32.0, 32.0, 4.0, Some(Role::P2), Some((Role::Ink, 2.0)));
        }
        StudioIcon::Scale => {
            c.fill_stroke_poly(&[(10.0, 34.0), (30.0, 34.0), (30.0, 54.0), (10.0, 54.0)], Role::P2, Role::Ink, 2.4);
            c.fill_stroke_poly(&[(10.0, 10.0), (54.0, 10.0), (54.0, 54.0), (10.0, 54.0)], Role::A1, Role::A3, 2.4);
            c.fill_stroke_poly(&[(10.0, 34.0), (30.0, 34.0), (30.0, 54.0), (10.0, 54.0)], Role::P2, Role::Ink, 2.4);
            c.arrow((32.0, 32.0), (50.0, 14.0), Role::A3, 3.2, 7.5);
        }
        StudioIcon::Mirror => {
            c.fill_stroke_poly(&[(10.0, 16.0), (26.0, 24.0), (26.0, 48.0), (10.0, 42.0)], Role::P2, Role::Ink, 2.3);
            c.fill_stroke_poly(&[(54.0, 16.0), (38.0, 24.0), (38.0, 48.0), (54.0, 42.0)], Role::A2, Role::Ink, 2.3);
            c.dashed((32.0, 8.0), (32.0, 56.0), Role::A3, 3.0);
        }
        StudioIcon::Array => {
            for r in 0..2 {
                for col in 0..2 {
                    let x = 12.0 + col as f32 * 24.0;
                    let y = 12.0 + r as f32 * 24.0;
                    let fill = if r == 0 && col == 0 { Role::P2 } else { Role::A2 };
                    c.fill_stroke_poly(&[(x, y), (x + 16.0, y), (x + 16.0, y + 16.0), (x, y + 16.0)], fill, Role::Ink, 2.2);
                }
            }
        }
        StudioIcon::CoonsSquare | StudioIcon::ClassA => {
            let patch = [(10.0, 36.0), (30.0, 14.0), (54.0, 24.0), (34.0, 50.0)];
            c.fill_stroke_poly(&patch, Role::A1, Role::A3, 3.0);
            c.line((20.0, 25.0), (44.0, 37.0), Role::Ink, 1.8);
            c.line((22.0, 43.0), (42.0, 19.0), Role::Ink, 1.8);
        }
        StudioIcon::Xnurbs => {
            let pent: Vec<(f32, f32)> = (0..5)
                .map(|i| {
                    let a = -PI * 0.5 + TAU * (i as f32) / 5.0;
                    (32.0 + 22.0 * a.cos(), 34.0 + 21.0 * a.sin())
                })
                .collect();
            c.fill_stroke_poly(&pent, Role::A1, Role::A3, 3.0);
            for pt in &pent {
                c.line((32.0, 34.0), *pt, Role::Guide, 1.7);
            }
            c.circle(32.0, 34.0, 3.8, Some(Role::A3), Some((Role::Ink, 1.8)));
        }
        StudioIcon::G2Fillet => {
            c.fill_stroke_poly(&[(8.0, 46.0), (24.0, 46.0), (24.0, 24.0), (8.0, 24.0)], Role::P2, Role::Ink, 2.2);
            c.fill_stroke_poly(&[(40.0, 46.0), (56.0, 46.0), (56.0, 24.0), (40.0, 24.0)], Role::P2, Role::Ink, 2.2);
            c.fill_stroke_poly(&[(24.0, 24.0), (32.0, 16.0), (40.0, 24.0), (40.0, 46.0), (24.0, 46.0)], Role::A2, Role::Ink, 2.3);
        }
        StudioIcon::Subd => {
            let hex = IconCanvas::ellipse_pts(32.0, 32.0, 21.0, 21.0, 6);
            c.stroke_poly(&hex, true, Role::Guide, 2.0);
            c.circle(32.0, 32.0, 16.0, Some(Role::A1), Some((Role::A3, 2.8)));
            c.line((16.0, 32.0), (48.0, 32.0), Role::Ink, 1.8);
            c.line((32.0, 16.0), (32.0, 48.0), Role::Ink, 1.8);
        }
        StudioIcon::Thicken => {
            c.fill_stroke_poly(&[(10.0, 36.0), (32.0, 24.0), (54.0, 36.0), (32.0, 48.0)], Role::P2, Role::Ink, 2.2);
            c.fill_stroke_poly(&[(10.0, 24.0), (32.0, 12.0), (54.0, 24.0), (32.0, 36.0)], Role::A1, Role::A3, 2.4);
            c.line((10.0, 24.0), (10.0, 36.0), Role::Ink, 2.2);
            c.line((54.0, 24.0), (54.0, 36.0), Role::Ink, 2.2);
            c.line((32.0, 36.0), (32.0, 48.0), Role::Ink, 2.2);
        }
        StudioIcon::SdfMesh => {
            c.circle(24.0, 34.0, 14.0, Some(Role::A2), Some((Role::Ink, 2.2)));
            c.circle(40.0, 30.0, 14.0, Some(Role::A1), Some((Role::Ink, 2.2)));
            c.circle(32.0, 32.0, 7.0, Some(Role::A3), None);
        }
        StudioIcon::CurvatureComb => {
            let pts = IconCanvas::arc_pts(32.0, 52.0, 26.0, 26.0, PI * 1.15, PI * 1.85, 16);
            c.stroke_poly(&pts, false, Role::Ink, 2.6);
            for k in (1..pts.len() - 1).step_by(2) {
                let p = pts[k];
                let dx = p.0 - 32.0;
                let dy = p.1 - 52.0;
                let l = dx.hypot(dy).max(1.0);
                let tip = (p.0 + dx / l * 14.0, p.1 + dy / l * 14.0);
                c.line(p, tip, Role::A3, 2.4);
            }
        }
        StudioIcon::SheetMetal => {
            // 90° L-flange bent sheet metal bracket
            c.iso_box(-12.0, 8.0, -10.0, 10.0, -10.0, -6.5, 1.1, 32.0, 38.0, false);
            c.iso_box(5.0, 8.5, -10.0, 10.0, -10.0, 12.0, 1.1, 32.0, 38.0, true);
        }
        StudioIcon::UnfoldFlat => {
            c.fill_stroke_poly(&[(8.0, 18.0), (56.0, 18.0), (56.0, 46.0), (8.0, 46.0)], Role::P1, Role::Ink, 2.4);
            c.dashed((24.0, 18.0), (24.0, 46.0), Role::A3, 2.8);
            c.dashed((42.0, 18.0), (42.0, 46.0), Role::A3, 2.8);
            c.circle(33.0, 32.0, 4.5, Some(Role::A1), Some((Role::Ink, 2.0)));
        }
        StudioIcon::Nesting2D => {
            c.fill_stroke_poly(&[(8.0, 12.0), (56.0, 12.0), (56.0, 52.0), (8.0, 52.0)], Role::P1, Role::Ink, 2.2);
            c.fill_stroke_poly(&[(12.0, 16.0), (34.0, 16.0), (34.0, 28.0), (24.0, 28.0), (24.0, 46.0), (12.0, 46.0)], Role::A2, Role::Ink, 2.0);
            c.fill_stroke_poly(&[(38.0, 16.0), (52.0, 16.0), (52.0, 48.0), (28.0, 48.0), (28.0, 34.0), (38.0, 34.0)], Role::A1, Role::Ink, 2.0);
        }
        StudioIcon::Assembly => {
            c.iso_box(-12.0, 12.0, -8.0, 8.0, -10.0, -4.0, 1.05, 32.0, 40.0, false);
            c.iso_cyl(-5.0, 0.0, 5.2, -4.0, 8.0, 1.05, 32.0, 40.0, true);
            c.iso_cyl(6.5, 0.0, 5.2, -4.0, 8.0, 1.05, 32.0, 40.0, true);
        }
        StudioIcon::ToleranceGdt => {
            // Normal bell curve + LSL/USL limits
            c.fill_stroke_poly(&[(8.0, 48.0), (18.0, 44.0), (26.0, 24.0), (32.0, 14.0), (38.0, 24.0), (46.0, 44.0), (56.0, 48.0)], Role::A1, Role::A3, 2.8);
            c.line((16.0, 12.0), (16.0, 52.0), Role::Ink, 2.4);
            c.line((48.0, 12.0), (48.0, 52.0), Role::Ink, 2.4);
        }
        StudioIcon::DrawingHlr => {
            c.fill_stroke_poly(&[(8.0, 10.0), (56.0, 10.0), (56.0, 54.0), (8.0, 54.0)], Role::P1, Role::Ink, 2.4);
            c.line((32.0, 10.0), (32.0, 54.0), Role::Guide, 1.6);
            c.line((8.0, 32.0), (56.0, 32.0), Role::Guide, 1.6);
            c.fill_stroke_poly(&[(14.0, 16.0), (26.0, 16.0), (26.0, 26.0), (14.0, 26.0)], Role::A1, Role::A3, 2.0);
            c.circle(44.0, 21.0, 5.5, Some(Role::A1), Some((Role::A3, 2.0)));
            c.fill_stroke_poly(&[(14.0, 38.0), (26.0, 38.0), (26.0, 48.0), (14.0, 48.0)], Role::P2, Role::Ink, 2.0);
        }
        StudioIcon::CamMill => {
            c.fill_stroke_poly(&[(10.0, 36.0), (54.0, 36.0), (54.0, 54.0), (10.0, 54.0)], Role::P2, Role::Ink, 2.2);
            c.fill_stroke_poly(&[(25.0, 10.0), (39.0, 10.0), (39.0, 36.0), (25.0, 36.0)], Role::A1, Role::Ink, 2.2);
            c.stroke_poly(&[(14.0, 44.0), (50.0, 44.0), (50.0, 49.0), (14.0, 49.0)], false, Role::A3, 2.8);
        }
        StudioIcon::Print3D => {
            // Extruder nozzle + layered 3D print
            c.fill_stroke_poly(&[(24.0, 8.0), (40.0, 8.0), (36.0, 22.0), (28.0, 22.0)], Role::P2, Role::Ink, 2.2);
            for y in [30.0, 37.0, 44.0, 51.0] {
                c.line((14.0, y), (50.0, y), Role::A3, 3.6);
            }
        }
        StudioIcon::FeaMesh => {
            // Triangulated finite element stress mesh
            let pts = [(12.0, 50.0), (52.0, 50.0), (48.0, 16.0), (16.0, 16.0), (32.0, 33.0)];
            c.fill_stroke_poly(&[pts[0], pts[1], pts[4]], Role::A2, Role::Ink, 2.0);
            c.fill_stroke_poly(&[pts[1], pts[2], pts[4]], Role::A3, Role::Ink, 2.0);
            c.fill_stroke_poly(&[pts[2], pts[3], pts[4]], Role::A1, Role::Ink, 2.0);
            c.fill_stroke_poly(&[pts[3], pts[0], pts[4]], Role::P2, Role::Ink, 2.0);
        }
        StudioIcon::SimpTopOpt => {
            // Organic topology-optimized truss bracket
            c.fill_stroke_poly(&[(10.0, 14.0), (54.0, 22.0), (54.0, 34.0), (24.0, 50.0), (10.0, 50.0)], Role::A2, Role::Ink, 2.4);
            c.fill_stroke_poly(&[(18.0, 24.0), (34.0, 26.0), (22.0, 40.0)], Role::P1, Role::Ink, 2.0);
        }
        StudioIcon::MassProps => {
            c.circle(32.0, 32.0, 16.0, Some(Role::P1), Some((Role::Ink, 2.4)));
            c.line((32.0, 10.0), (32.0, 54.0), Role::A3, 2.8);
            c.line((10.0, 32.0), (54.0, 32.0), Role::A3, 2.8);
            c.circle(32.0, 32.0, 5.0, Some(Role::A2), Some((Role::Ink, 2.0)));
        }
        StudioIcon::MeasureDist => {
            c.fill_stroke_poly(&[(8.0, 22.0), (56.0, 22.0), (56.0, 42.0), (8.0, 42.0)], Role::A1, Role::Ink, 2.4);
            for i in 1..6 {
                let x = 8.0 + i as f32 * 8.0;
                let h = if i % 2 == 0 { 11.0 } else { 7.0 };
                c.line((x, 22.0), (x, 22.0 + h), Role::A3, 2.4);
            }
        }
        StudioIcon::MoldSplit => {
            c.iso_box(-10.0, 10.0, -10.0, 10.0, 4.0, 11.0, 1.0, 32.0, 32.0, true);
            c.iso_box(-10.0, 10.0, -10.0, 10.0, -12.0, -4.0, 1.0, 32.0, 36.0, false);
            c.dashed((8.0, 33.0), (56.0, 33.0), Role::A3, 2.6);
        }
        StudioIcon::Remesh => {
            let tri = [(32.0, 10.0), (54.0, 50.0), (10.0, 50.0)];
            c.fill_stroke_poly(&tri, Role::A1, Role::Ink, 2.4);
            c.line((21.0, 30.0), (43.0, 30.0), Role::A3, 2.2);
            c.line((21.0, 30.0), (32.0, 50.0), Role::A3, 2.2);
            c.line((43.0, 30.0), (32.0, 50.0), Role::A3, 2.2);
        }
        StudioIcon::FormulaFx => {
            // Crisp mathematical f(x) strokes
            c.stroke_poly(&[(28.0, 14.0), (22.0, 14.0), (18.0, 50.0), (12.0, 50.0)], false, Role::A3, 4.2);
            c.line((13.0, 29.0), (27.0, 29.0), Role::A3, 3.8);
            c.line((34.0, 26.0), (50.0, 46.0), Role::Ink, 4.0);
            c.line((50.0, 26.0), (34.0, 46.0), Role::Ink, 4.0);
        }
        // --- Flat Monochrome App Bar & Navigation Icons ---
        StudioIcon::FlatHome => {
            c.stroke_poly(&[(10.0, 30.0), (32.0, 11.0), (54.0, 30.0)], false, Role::Line, 4.6);
            c.stroke_poly(&[(17.0, 26.0), (17.0, 52.0), (47.0, 52.0), (47.0, 26.0)], false, Role::Line, 4.4);
        }
        StudioIcon::FlatFile => {
            c.stroke_poly(&[(14.0, 10.0), (38.0, 10.0), (50.0, 22.0), (50.0, 54.0), (14.0, 54.0)], true, Role::Line, 4.2);
            c.stroke_poly(&[(38.0, 10.0), (38.0, 22.0), (50.0, 22.0)], false, Role::Line, 3.8);
        }
        StudioIcon::FlatSave => {
            c.stroke_poly(&[(12.0, 12.0), (44.0, 12.0), (52.0, 20.0), (52.0, 52.0), (12.0, 52.0)], true, Role::Line, 4.2);
            c.stroke_poly(&[(20.0, 12.0), (20.0, 26.0), (42.0, 26.0), (42.0, 12.0)], false, Role::Line, 3.6);
            c.stroke_poly(&[(20.0, 52.0), (20.0, 36.0), (44.0, 36.0), (44.0, 52.0)], false, Role::Line, 3.6);
        }
        StudioIcon::FlatUndo => {
            let arc = IconCanvas::arc_pts(35.0, 36.0, 16.0, 14.0, -PI * 0.85, PI * 0.45, 22);
            c.stroke_poly(&arc, false, Role::Line, 4.6);
            c.stroke_poly(&[(22.0, 14.0), (13.0, 25.0), (25.0, 29.0)], false, Role::Line, 4.6);
        }
        StudioIcon::FlatRedo => {
            let arc = IconCanvas::arc_pts(29.0, 36.0, 16.0, 14.0, PI * 0.55, PI * 1.85, 22);
            c.stroke_poly(&arc, false, Role::Line, 4.6);
            c.stroke_poly(&[(42.0, 14.0), (51.0, 25.0), (39.0, 29.0)], false, Role::Line, 4.6);
        }
        StudioIcon::FlatSearch => {
            c.circle(27.0, 27.0, 15.0, None, Some((Role::Line, 4.6)));
            c.line((38.0, 38.0), (53.0, 53.0), Role::Line, 5.0);
        }
        StudioIcon::FlatOrbit => {
            let e1 = IconCanvas::ellipse_pts(32.0, 32.0, 22.0, 10.0, 28);
            c.stroke_poly(&e1, true, Role::Line, 3.8);
            let e2 = IconCanvas::ellipse_pts(32.0, 32.0, 10.0, 22.0, 28);
            c.stroke_poly(&e2, true, Role::Line, 3.8);
            c.circle(32.0, 32.0, 4.0, Some(Role::A3), None);
        }
        StudioIcon::FlatPan => {
            c.arrow((32.0, 32.0), (32.0, 10.0), Role::Line, 4.0, 8.0);
            c.arrow((32.0, 32.0), (32.0, 54.0), Role::Line, 4.0, 8.0);
            c.arrow((32.0, 32.0), (10.0, 32.0), Role::Line, 4.0, 8.0);
            c.arrow((32.0, 32.0), (54.0, 32.0), Role::Line, 4.0, 8.0);
        }
        StudioIcon::FlatFit => {
            for (sx, sy) in [(-1.0, -1.0), (1.0, -1.0), (1.0, 1.0), (-1.0, 1.0)] {
                let cx = 32.0 + sx * 20.0;
                let cy = 32.0 + sy * 20.0;
                c.stroke_poly(&[(cx - sx * 9.0, cy), (cx, cy), (cx, cy - sy * 9.0)], false, Role::Line, 4.4);
            }
            c.stroke_poly(&[(24.0, 24.0), (40.0, 24.0), (40.0, 40.0), (24.0, 40.0)], true, Role::A3, 3.4);
        }
        StudioIcon::FlatOrtho => {
            c.stroke_poly(&[(14.0, 20.0), (32.0, 10.0), (50.0, 20.0), (50.0, 44.0), (32.0, 54.0), (14.0, 44.0)], true, Role::Line, 4.0);
            c.line((14.0, 20.0), (32.0, 30.0), Role::Line, 3.6);
            c.line((50.0, 20.0), (32.0, 30.0), Role::Line, 3.6);
            c.line((32.0, 30.0), (32.0, 54.0), Role::Line, 3.6);
        }
        StudioIcon::FlatDisplay => {
            c.circle(32.0, 32.0, 20.0, None, Some((Role::Line, 4.2)));
            let half: Vec<(f32, f32)> = IconCanvas::arc_pts(32.0, 32.0, 18.0, 18.0, -PI * 0.5, PI * 0.5, 18);
            c.fill_poly(&half, Role::A2);
        }
        StudioIcon::FlatWireframe => {
            c.stroke_poly(&[(12.0, 14.0), (52.0, 14.0), (52.0, 50.0), (12.0, 50.0)], true, Role::Line, 3.8);
            c.line((12.0, 14.0), (52.0, 50.0), Role::Line, 3.2);
            c.line((52.0, 14.0), (12.0, 50.0), Role::Line, 3.2);
            c.line((32.0, 14.0), (32.0, 50.0), Role::Line, 3.0);
        }
        StudioIcon::FlatCPlane => {
            c.stroke_poly(&[(8.0, 34.0), (32.0, 18.0), (56.0, 34.0), (32.0, 50.0)], true, Role::A3, 4.0);
            c.line((20.0, 26.0), (44.0, 42.0), Role::Line, 2.8);
            c.line((44.0, 26.0), (20.0, 42.0), Role::Line, 2.8);
        }
        StudioIcon::FlatPie => {
            c.circle(32.0, 32.0, 20.0, None, Some((Role::Line, 4.0)));
            c.circle(32.0, 32.0, 6.0, None, Some((Role::A3, 3.6)));
            for a in [0.0_f32, PI * 0.5, PI, PI * 1.5] {
                c.line((32.0 + 7.0 * a.cos(), 32.0 + 7.0 * a.sin()), (32.0 + 20.0 * a.cos(), 32.0 + 20.0 * a.sin()), Role::Line, 3.4);
            }
        }
        StudioIcon::FlatHelp => {
            c.circle(32.0, 32.0, 21.0, None, Some((Role::Line, 4.0)));
            let q = IconCanvas::arc_pts(32.0, 25.0, 7.0, 7.0, PI, PI * 2.25, 16);
            c.stroke_poly(&q, false, Role::Line, 4.0);
            c.line((37.0, 30.0), (32.0, 36.0), Role::Line, 4.0);
            c.circle(32.0, 44.0, 2.6, Some(Role::Line), None);
        }
    }
    c.into_color_image()
}
