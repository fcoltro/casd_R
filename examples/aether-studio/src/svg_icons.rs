//! Original `tiny-skia` HiDPI Palette-Role CAD Icon Renderer for Aether Studio
//! (`#![forbid(unsafe_code)]`, MIT OR Apache-2.0).
//!
//! Renders 94 original 64×64 vector CAD feature, workbench, 2D sketcher, and flat monochrome
//! navigation icons via `tiny-skia` at 2× supersampled display pixel density with true 3-point
//! directional isometric lighting, linear/radial studio shading gradients, subtle contact shadows,
//! and theme-adaptive contrast roles (`Dark Slate`, `Daylight Studio`, `Graphite`, `Blueprint`).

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
    /// Architectural crisp dark edge ink for 3D solids (deep slate in both dark & light modes).
    SolidInk,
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

/// Complete catalog of Aether Studio's 94 crisp HiDPI CAD ribbon, sketcher, workbench, and nav icons.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
#[allow(dead_code)]
pub enum StudioIcon {
    // Brand & Workspace marks
    AetherMark,
    WorkspaceDesign,
    // Sketch & 2D Curves
    NewSketch,
    SelectCursor,
    Spline,
    Circle,
    Slot,
    LinePoly,
    SketchRect,
    SketchArc,
    SketchPolygon,
    SketchTrim,
    SketchOffset,
    SketchProject,
    CircularPattern,
    ConstructionLine,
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
    Hole,
    BooleanCut,
    BooleanUnion,
    PlaneCut,
    Move,
    Rotate,
    Scale,
    Mirror,
    Array,
    // Surfacing, Class-A & Polygon
    CoonsSquare,
    Xnurbs,
    G2Fillet,
    SurfFillet,
    FreeBlend,
    TubeOffset,
    CornerBlend,
    FillSurface,
    Evaluate,
    ClassA,
    SurfaceMatch,
    SurfaceFair,
    Subd,
    Thicken,
    SdfMesh,
    ContinuityCheck,
    ZebraStripes,
    Isophotes,
    CurvatureComb,
    IsoGrid,
    // Engineering Workbenches
    SheetMetal,
    UnfoldFlat,
    Nesting2D,
    Assembly,
    PlayMotion,
    PauseMotion,
    InterferenceCheck,
    ExplodeView,
    BomTable,
    ToleranceGdt,
    DrawingHlr,
    CamMill,
    CamPocket,
    CamFiveAxis,
    Print3D,
    FeaFixed,
    FeaLoad,
    FeaMesh,
    FeaThermal,
    SimpTopOpt,
    MeshToBrep,
    MassProps,
    MeasureDist,
    MoldSplit,
    DraftMap,
    Remesh,
    RepColors,
    FormulaFx,
    ExportFile,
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
    /// All 94 original vector icons in the catalog (useful for prewarm/validation).
    #[allow(dead_code)]
    pub const ALL: [Self; 100] = [
        Self::AetherMark,
        Self::WorkspaceDesign,
        Self::NewSketch,
        Self::SelectCursor,
        Self::Spline,
        Self::Circle,
        Self::Slot,
        Self::LinePoly,
        Self::SketchRect,
        Self::SketchArc,
        Self::SketchPolygon,
        Self::SketchTrim,
        Self::SketchOffset,
        Self::SketchProject,
        Self::CircularPattern,
        Self::ConstructionLine,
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
        Self::SurfFillet,
        Self::FreeBlend,
        Self::TubeOffset,
        Self::CornerBlend,
        Self::FillSurface,
        Self::Evaluate,
        Self::ClassA,
        Self::SurfaceMatch,
        Self::SurfaceFair,
        Self::Subd,
        Self::Thicken,
        Self::SdfMesh,
        Self::ContinuityCheck,
        Self::ZebraStripes,
        Self::Isophotes,
        Self::CurvatureComb,
        Self::IsoGrid,
        Self::SheetMetal,
        Self::UnfoldFlat,
        Self::Nesting2D,
        Self::Assembly,
        Self::PlayMotion,
        Self::PauseMotion,
        Self::InterferenceCheck,
        Self::ExplodeView,
        Self::BomTable,
        Self::ToleranceGdt,
        Self::DrawingHlr,
        Self::CamMill,
        Self::CamPocket,
        Self::CamFiveAxis,
        Self::Print3D,
        Self::FeaFixed,
        Self::FeaLoad,
        Self::FeaMesh,
        Self::FeaThermal,
        Self::SimpTopOpt,
        Self::MeshToBrep,
        Self::MassProps,
        Self::MeasureDist,
        Self::MoldSplit,
        Self::DraftMap,
        Self::Remesh,
        Self::RepColors,
        Self::FormulaFx,
        Self::ExportFile,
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
            Self::NewSketch
            | Self::Spline
            | Self::Circle
            | Self::Slot
            | Self::LinePoly
            | Self::SketchRect
            | Self::SketchArc
            | Self::SketchPolygon
            | Self::SurfaceFair
            | Self::ContinuityCheck
            | Self::Evaluate
            | Self::PlayMotion
            | Self::FeaFixed
            | Self::MeshToBrep
            | Self::DraftMap
            | Self::MassProps
            | Self::MeasureDist
            | Self::Remesh => IconAccent::Green,
            Self::Loft
            | Self::Sweep
            | Self::CoonsSquare
            | Self::Xnurbs
            | Self::G2Fillet
            | Self::SurfFillet
            | Self::FreeBlend
            | Self::TubeOffset
            | Self::CornerBlend
            | Self::FillSurface
            | Self::ClassA
            | Self::Thicken
            | Self::CurvatureComb
            | Self::SketchTrim
            | Self::ConstructionLine
            | Self::ExplodeView
            | Self::CamMill
            | Self::CamPocket
            | Self::Print3D
            | Self::FeaLoad
            | Self::FeaThermal
            | Self::MoldSplit => IconAccent::Orange,
            Self::Subd
            | Self::IsoGrid
            | Self::Assembly
            | Self::ToleranceGdt
            | Self::CamFiveAxis
            | Self::PauseMotion => IconAccent::Gold,
            Self::SheetMetal
            | Self::UnfoldFlat
            | Self::Nesting2D
            | Self::FormulaFx
            | Self::SurfaceMatch
            | Self::SketchOffset
            | Self::BomTable => IconAccent::Teal,
            Self::DrawingHlr
            | Self::ZebraStripes
            | Self::SketchProject
            | Self::RepColors => IconAccent::Violet,
            Self::FeaMesh | Self::SimpTopOpt | Self::SdfMesh | Self::InterferenceCheck => {
                IconAccent::Red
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

/// Returns (and caches) a 2× supersampled HiDPI `egui::TextureHandle` rasterized via `tiny-skia`.
pub fn icon_texture(
    ctx: &egui::Context,
    icon: StudioIcon,
    accent: IconAccent,
    dark: bool,
    logical_size: f32,
) -> TextureHandle {
    let ppp = ctx.pixels_per_point().clamp(1.0, 3.0);
    // 2× supersampling (min 48px, max 128px) yields silky anti-aliased subpixel curves at 13–32px
    let px = ((logical_size * ppp * 2.0).round() as u32).clamp(48, 128);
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

fn rgba8(r: u8, g: u8, b: u8, a: u8) -> sk::Color {
    sk::Color::from_rgba8(r, g, b, a)
}

fn resolve_role(role: Role, accent: IconAccent, dark: bool) -> sk::Color {
    match role {
        Role::SolidInk => {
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
                (IconAccent::Red, false) => (
                    [255, 192, 196],
                    [232, 82, 88],
                    [180, 40, 48],
                    [188, 42, 50],
                ),
                (IconAccent::Red, true) => (
                    [255, 182, 186],
                    [238, 94, 100],
                    [174, 44, 52],
                    [255, 134, 140],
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

    fn color(&self, role: Role, alpha: f32) -> sk::Color {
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

    fn fill_path(&mut self, path: &sk::Path, role: Role, alpha: f32) {
        let p = self.paint(role, alpha);
        self.pixmap
            .fill_path(path, &p, sk::FillRule::Winding, self.xform(), None);
    }

    fn fill_path_color(&mut self, path: &sk::Path, col: sk::Color) {
        let p = self.paint_color(col);
        self.pixmap
            .fill_path(path, &p, sk::FillRule::Winding, self.xform(), None);
    }

    fn fill_path_linear(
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

    fn fill_path_radial(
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

    fn stroke_path(&mut self, path: &sk::Path, role: Role, width_64: f32, dash: Option<&[f32]>) {
        let p = self.paint(role, 1.0);
        let st = self.stroke_cfg(width_64, dash);
        if let Some(scaled) = path.clone().transform(self.xform()) {
            self.pixmap
                .stroke_path(&scaled, &p, &st, sk::Transform::identity(), None);
        }
    }

    fn stroke_path_color(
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

    fn round_rect_path(x: f32, y: f32, w: f32, h: f32, r: f32) -> Option<sk::Path> {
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

    fn fill_poly(&mut self, pts: &[(f32, f32)], fill: Role) {
        if let Some(p) = Self::poly_path(pts, true) {
            self.fill_path(&p, fill, 1.0);
        }
    }

    fn fill_poly_alpha(&mut self, pts: &[(f32, f32)], fill: Role, alpha: f32) {
        if let Some(p) = Self::poly_path(pts, true) {
            self.fill_path(&p, fill, alpha);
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

    fn ground_shadow(&mut self, cx: f32, cy: f32, rx: f32, ry: f32) {
        let pts = Self::ellipse_pts(cx, cy, rx, ry, 28);
        if let Some(p) = Self::poly_path(&pts, true) {
            self.fill_path(&p, Role::Shadow, 1.0);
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
        self.arrowhead(a, b, role, w, head);
    }

    fn arrowhead(&mut self, from: (f32, f32), tip: (f32, f32), role: Role, w: f32, head: f32) {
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
    fn iso(x: f32, y: f32, z: f32, s: f32, ox: f32, oy: f32) -> (f32, f32) {
        let sx = ox + (x - y) * 0.866_025_4 * s;
        let sy = oy + (x + y) * 0.5 * s - z * s;
        (sx, sy)
    }

    /// Draws an exact 30° isometric rectangular box `[x0..x1, y0..y1, z0..z1]` with true 3-point
    /// directional shading (`A1` top > `A2` left > `A3` shaded right), crisp `SolidInk` outlines,
    /// and a subtle top specular rim highlight.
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
        self.fill_stroke_poly(&left, f_left, Role::SolidInk, 2.0);
        self.fill_stroke_poly(&right, f_right, Role::SolidInk, 2.0);
        self.fill_stroke_poly(&top, f_top, Role::SolidInk, 2.0);
        // Subtle specular ridge highlight along front-top edges
        self.stroke_poly(&[top[3], top[2], top[1]], false, Role::Rim, 1.3);
    }

    /// Draws a crisp 30° isometric vertical cylinder with true linear cylindrical shading gradient.
    #[allow(clippy::too_many_arguments)]
    fn iso_cyl(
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
        self.line((tc.0 - rx, tc.1), (bc.0 - rx, bc.1), Role::SolidInk, 2.0);
        self.line((tc.0 + rx, tc.1), (bc.0 + rx, bc.1), Role::SolidInk, 2.0);
        let bot_arc = Self::arc_pts(bc.0, bc.1, rx, ry, 0.0, PI, 20);
        self.stroke_poly(&bot_arc, false, Role::SolidInk, 2.0);
        let top_el = Self::ellipse_pts(tc.0, tc.1, rx, ry, 30);
        self.fill_stroke_poly(
            &top_el,
            if active { Role::A1 } else { Role::P1 },
            Role::SolidInk,
            2.0,
        );
        let top_rim = Self::arc_pts(tc.0, tc.1, rx - 1.1, ry - 0.7, 0.15, PI - 0.15, 16);
        self.stroke_poly(&top_rim, false, Role::Rim, 1.2);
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
        // ===================== Brand & Workspace Marks =====================
        StudioIcon::AetherMark => {
            // Signature faceted hexagonal prism with crystalline glowing 'A' apex
            let hex: Vec<(f32, f32)> = (0..6)
                .map(|i| {
                    let a = -PI * 0.5 + TAU * (i as f32) / 6.0;
                    (32.0 + 23.0 * a.cos(), 32.0 + 23.0 * a.sin())
                })
                .collect();
            c.fill_stroke_poly(&[hex[5], hex[0], (32.0, 32.0), hex[4]], Role::A1, Role::SolidInk, 1.8);
            c.fill_stroke_poly(&[hex[0], hex[1], hex[2], (32.0, 32.0)], Role::A2, Role::SolidInk, 1.8);
            c.fill_stroke_poly(&[(32.0, 32.0), hex[2], hex[3], hex[4]], Role::A3, Role::SolidInk, 1.8);
            c.stroke_poly(&hex, true, Role::SolidInk, 2.0);
            // Crisp white geometric A-chevron
            let white = rgba8(248, 252, 255, 250);
            if let Some(p) = IconCanvas::poly_path(&[(20.5, 44.0), (32.0, 17.0), (43.5, 44.0)], false) {
                c.stroke_path_color(&p, white, 4.0, None);
            }
            if let Some(bar) = IconCanvas::poly_path(&[(24.5, 36.0), (39.5, 36.0)], false) {
                c.stroke_path_color(&bar, white, 3.2, None);
            }
        }
        StudioIcon::WorkspaceDesign => {
            // Distinct Design Workspace badge: solid cube perched on a drafting grid corner
            c.ground_shadow(32.0, 52.0, 19.0, 6.5);
            c.iso_box(-11.0, 11.0, -11.0, 11.0, -10.0, -6.5, 1.05, 32.0, 42.0, false);
            c.iso_box(-7.5, 7.5, -7.5, 7.5, -6.5, 11.0, 1.05, 32.0, 42.0, true);
        }

        // ===================== Sketch & 2D Curves =====================
        StudioIcon::NewSketch => {
            // Crisp tilted drafting sheet with green parametric profile & bold '+' badge
            if let Some(sheet) = IconCanvas::round_rect_path(9.0, 13.0, 40.0, 40.0, 4.0) {
                c.fill_path(&sheet, Role::P1, 0.92);
                c.stroke_path(&sheet, Role::Guide, 2.0, None);
            }
            // Subtle drafting crosshairs
            c.dashed((13.0, 33.0), (45.0, 33.0), Role::Guide, 1.3);
            c.dashed((29.0, 17.0), (29.0, 49.0), Role::Guide, 1.3);
            // Active profile rectangle with corner vertex nodes
            c.fill_poly_alpha(&[(17.0, 23.0), (41.0, 23.0), (41.0, 43.0), (17.0, 43.0)], Role::A1, 0.55);
            c.stroke_poly(&[(17.0, 23.0), (41.0, 23.0), (41.0, 43.0), (17.0, 43.0)], true, Role::AccentStroke, 3.0);
            for (x, y) in [(17.0, 23.0), (41.0, 43.0)] {
                c.circle(x, y, 3.1, Some(Role::A1), Some((Role::SolidInk, 1.8)));
            }
            // Crisp '+' creation badge top-right
            c.circle(48.0, 16.0, 9.0, Some(Role::A2), Some((Role::SolidInk, 1.8)));
            let plus = rgba8(255, 255, 255, 255);
            if let Some(v) = IconCanvas::poly_path(&[(48.0, 11.5), (48.0, 20.5)], false) {
                c.stroke_path_color(&v, plus, 2.8, None);
            }
            if let Some(h) = IconCanvas::poly_path(&[(43.5, 16.0), (52.5, 16.0)], false) {
                c.stroke_path_color(&h, plus, 2.8, None);
            }
        }
        StudioIcon::SelectCursor => {
            // Crisp CAD vector pointer cursor with clean silhouette
            let cursor = [
                (17.0, 10.0),
                (17.0, 48.0),
                (27.5, 38.5),
                (35.0, 53.0),
                (41.5, 49.8),
                (34.0, 35.5),
                (47.0, 35.5),
            ];
            c.fill_stroke_poly(&cursor, Role::A1, Role::SolidInk, 2.3);
            c.stroke_poly(&[(20.0, 16.0), (20.0, 42.0)], false, Role::Rim, 1.4);
        }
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
                c.circle(x, y, 3.4, Some(Role::A1), Some((Role::SolidInk, 1.9)));
            }
        }
        StudioIcon::Circle => {
            if let Some(p) = sk::PathBuilder::from_circle(32.0, 32.0, 20.5) {
                c.fill_path(&p, Role::A1, 0.36);
                c.stroke_path(&p, Role::AccentStroke, 3.6, None);
            }
            c.dashed((32.0, 32.0), (52.5, 32.0), Role::Guide, 2.0);
            c.circle(32.0, 32.0, 3.4, Some(Role::A1), Some((Role::SolidInk, 1.9)));
            c.circle(52.5, 32.0, 3.0, Some(Role::A1), Some((Role::SolidInk, 1.8)));
        }
        StudioIcon::Slot => {
            let mut pts = Vec::new();
            pts.extend(IconCanvas::arc_pts(43.0, 32.0, 11.5, 11.5, -PI * 0.5, PI * 0.5, 16));
            pts.extend(IconCanvas::arc_pts(21.0, 32.0, 11.5, 11.5, PI * 0.5, PI * 1.5, 16));
            if let Some(p) = IconCanvas::poly_path(&pts, true) {
                c.fill_path(&p, Role::A1, 0.42);
                c.stroke_path(&p, Role::AccentStroke, 3.4, None);
            }
            c.dashed((21.0, 32.0), (43.0, 32.0), Role::Guide, 2.0);
            c.circle(21.0, 32.0, 3.1, Some(Role::A1), Some((Role::SolidInk, 1.8)));
            c.circle(43.0, 32.0, 3.1, Some(Role::A1), Some((Role::SolidInk, 1.8)));
        }
        StudioIcon::LinePoly => {
            c.stroke_poly(&[(10.0, 48.0), (26.0, 16.0), (41.0, 36.0), (54.0, 16.0)], false, Role::AccentStroke, 3.6);
            for (x, y) in [(10.0, 48.0), (26.0, 16.0), (41.0, 36.0), (54.0, 16.0)] {
                c.circle(x, y, 3.5, Some(Role::A1), Some((Role::SolidInk, 1.9)));
            }
        }
        StudioIcon::SketchRect => {
            let rect = [(13.0, 17.0), (51.0, 17.0), (51.0, 47.0), (13.0, 47.0)];
            c.fill_poly_alpha(&rect, Role::A1, 0.36);
            c.dashed((13.0, 47.0), (51.0, 17.0), Role::Guide, 1.8);
            c.stroke_poly(&rect, true, Role::AccentStroke, 3.4);
            c.circle(13.0, 47.0, 3.4, Some(Role::A1), Some((Role::SolidInk, 1.9)));
            c.circle(51.0, 17.0, 3.4, Some(Role::A1), Some((Role::SolidInk, 1.9)));
        }
        StudioIcon::SketchArc => {
            let arc = IconCanvas::arc_pts(34.0, 44.0, 24.0, 24.0, PI * 1.05, PI * 1.92, 24);
            c.dashed((34.0, 44.0), arc[0], Role::Guide, 1.7);
            c.dashed((34.0, 44.0), *arc.last().unwrap(), Role::Guide, 1.7);
            c.stroke_poly(&arc, false, Role::AccentStroke, 3.6);
            let mid = arc[arc.len() / 2];
            for pt in [arc[0], mid, *arc.last().unwrap()] {
                c.circle(pt.0, pt.1, 3.3, Some(Role::A1), Some((Role::SolidInk, 1.9)));
            }
            c.circle(34.0, 44.0, 2.8, Some(Role::Guide), None);
        }
        StudioIcon::SketchPolygon => {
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
            c.circle(32.0, 32.0, 3.2, Some(Role::A1), Some((Role::SolidInk, 1.8)));
            c.circle(hex[0].0, hex[0].1, 3.0, Some(Role::A1), Some((Role::SolidInk, 1.8)));
        }
        StudioIcon::SketchTrim => {
            // Kept solid segments + dashed discarded stub + bold scissor/cut cross
            c.line((10.0, 32.0), (54.0, 32.0), Role::Ink, 3.2);
            c.line((32.0, 10.0), (32.0, 32.0), Role::AccentStroke, 3.6);
            c.dashed((32.0, 32.0), (32.0, 54.0), Role::Guide, 2.6);
            // Cut mark '×' over the trimmed stub
            c.line((25.0, 41.0), (39.0, 51.0), Role::AccentStroke, 3.2);
            c.line((39.0, 41.0), (25.0, 51.0), Role::AccentStroke, 3.2);
            c.circle(32.0, 32.0, 3.4, Some(Role::A1), Some((Role::SolidInk, 1.8)));
        }
        StudioIcon::SketchOffset => {
            let outer = [(10.0, 13.0), (54.0, 13.0), (54.0, 51.0), (10.0, 51.0)];
            let inner = [(21.0, 23.0), (43.0, 23.0), (43.0, 41.0), (21.0, 41.0)];
            c.fill_poly_alpha(&outer, Role::A1, 0.24);
            c.stroke_poly(&outer, true, Role::AccentStroke, 3.4);
            c.stroke_poly(&inner, true, Role::Ink, 2.6);
            c.arrow((32.0, 23.0), (32.0, 13.0), Role::AccentStroke, 2.6, 5.2);
        }
        StudioIcon::SketchProject => {
            // 3D tilted top edge projecting straight down via dashed rays onto a 2D sketch plane
            c.fill_stroke_poly(&[(10.0, 46.0), (24.0, 36.0), (54.0, 36.0), (40.0, 46.0)], Role::P1, Role::Guide, 1.8);
            c.line((18.0, 18.0), (46.0, 12.0), Role::Ink, 3.4);
            c.dashed((18.0, 18.0), (18.0, 42.0), Role::Guide, 1.8);
            c.dashed((46.0, 12.0), (46.0, 40.0), Role::Guide, 1.8);
            c.arrow((32.0, 16.0), (32.0, 36.0), Role::AccentStroke, 2.6, 5.5);
            c.line((18.0, 42.0), (46.0, 40.0), Role::AccentStroke, 3.8);
            c.circle(18.0, 42.0, 3.0, Some(Role::A1), Some((Role::SolidInk, 1.7)));
            c.circle(46.0, 40.0, 3.0, Some(Role::A1), Some((Role::SolidInk, 1.7)));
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
                c.circle(cx, cy, 6.2, Some(fill), Some((Role::SolidInk, 2.0)));
            }
        }
        StudioIcon::ConstructionLine => {
            // Bold alternating dashed construction/centerline diagonal with end nodes
            if let Some(p) = IconCanvas::poly_path(&[(11.0, 51.0), (53.0, 13.0)], false) {
                c.stroke_path(&p, Role::AccentStroke, 3.8, Some(&[7.5, 4.5, 2.5, 4.5]));
            }
            c.circle(11.0, 51.0, 3.6, Some(Role::A1), Some((Role::SolidInk, 1.9)));
            c.circle(53.0, 13.0, 3.6, Some(Role::A1), Some((Role::SolidInk, 1.9)));
        }

        // ===================== Solid Create =====================
        StudioIcon::Box => {
            c.ground_shadow(32.0, 54.0, 19.0, 6.0);
            c.iso_box(-11.0, 11.0, -11.0, 11.0, -10.0, 10.0, 1.12, 32.0, 34.0, true);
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
                c.stroke_path(&p, Role::SolidInk, 2.1, None);
            }
            let eq = IconCanvas::arc_pts(32.0, 32.0, 21.3, 7.2, 0.06, PI - 0.06, 22);
            c.stroke_poly(&eq, false, Role::SolidInk, 1.5);
            let mer = IconCanvas::arc_pts(32.0, 31.0, 8.0, 21.3, -PI * 0.46, PI * 0.46, 20);
            c.stroke_poly(&mer, false, Role::Rim, 1.3);
        }
        StudioIcon::Extrude => {
            c.ground_shadow(32.0, 55.0, 19.0, 5.5);
            c.iso_box(-11.0, 11.0, -11.0, 11.0, -11.0, -6.5, 1.08, 32.0, 41.0, false);
            c.iso_box(-7.0, 7.0, -7.0, 7.0, -6.5, 11.0, 1.08, 32.0, 41.0, true);
            c.arrow((32.0, 24.0), (32.0, 6.5), Role::AccentStroke, 3.4, 7.2);
        }
        StudioIcon::Revolve => {
            // 270° cutaway revolved solid + dashed revolution axis + curved directional arrow
            c.ground_shadow(32.0, 54.0, 17.0, 5.5);
            c.iso_cyl(0.0, 0.0, 11.0, -7.0, 7.0, 1.02, 32.0, 36.0, true);
            // Cutaway wedge slice showing profile cross-section
            let wedge = [(32.0, 29.0), (45.0, 33.0), (45.0, 47.0), (32.0, 43.0)];
            c.fill_stroke_poly(&wedge, Role::P1, Role::SolidInk, 1.9);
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
                c.stroke_path(&skin, Role::SolidInk, 2.0, None);
            }
            let b0 = IconCanvas::ellipse_pts(32.0, 47.0, 20.0, 7.8, 28);
            c.fill_stroke_poly(&b0, Role::P2, Role::SolidInk, 2.0);
            // Mid section profile iso-ring
            let mid = IconCanvas::arc_pts(32.0, 32.0, 15.0, 5.5, 0.08, PI - 0.08, 18);
            c.stroke_poly(&mid, false, Role::Rim, 1.8);
            let b1 = IconCanvas::ellipse_pts(32.0, 16.0, 11.0, 4.8, 26);
            c.fill_stroke_poly(&b1, Role::A1, Role::SolidInk, 2.0);
        }
        StudioIcon::Sweep => {
            let mut pb = sk::PathBuilder::new();
            pb.move_to(14.0, 50.0);
            pb.cubic_to(14.0, 21.0, 49.0, 39.0, 49.0, 14.0);
            if let Some(p) = pb.finish() {
                c.stroke_path(&p, Role::SolidInk, 16.5, None);
                c.stroke_path(&p, Role::A2, 13.0, None);
                c.stroke_path(&p, Role::A1, 6.2, None);
                c.stroke_path(&p, Role::Guide, 1.9, Some(&[4.0, 3.5]));
            }
            c.circle(14.0, 50.0, 7.0, Some(Role::P1), Some((Role::SolidInk, 2.0)));
            c.circle(49.0, 14.0, 7.0, Some(Role::A1), Some((Role::SolidInk, 2.0)));
        }

        // ===================== Solid Modify & Arrange =====================
        StudioIcon::Fillet => {
            // Machined grey block with a true curved Bézier rounded top-front fillet blend!
            c.ground_shadow(32.0, 54.0, 19.0, 5.5);
            c.iso_box(-11.0, 11.0, -11.0, 11.0, -10.0, 10.0, 1.1, 32.0, 34.0, false);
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
                c.stroke_path(&fil, Role::SolidInk, 2.0, None);
            }
            // Glossy fillet tangent highlight
            let m0 = ((a.0 + e.0) * 0.5 + 1.5, (a.1 + e.1) * 0.5 - 1.5);
            let m1 = ((b.0 + d.0) * 0.5 + 1.5, (b.1 + d.1) * 0.5 - 1.5);
            c.line(m0, m1, Role::Rim, 1.8);
        }
        StudioIcon::Chamfer => {
            // Machined grey block with a true 45° crisp flat bevel chamfer facet!
            c.ground_shadow(32.0, 54.0, 19.0, 5.5);
            c.iso_box(-11.0, 11.0, -11.0, 11.0, -10.0, 10.0, 1.1, 32.0, 34.0, false);
            let p = |x, y, z| IconCanvas::iso(x, y, z, 1.1, 32.0, 34.0);
            let bev = [
                p(-11.0, 3.0, 10.0),
                p(11.0, 3.0, 10.0),
                p(11.0, 11.0, 2.0),
                p(-11.0, 11.0, 2.0),
            ];
            c.fill_stroke_poly(&bev, Role::A2, Role::SolidInk, 2.1);
            c.line(bev[0], bev[1], Role::Rim, 1.4);
        }
        StudioIcon::Shell => {
            // Hollow thin-walled block showing recessed inner cavity walls & crisp top rim!
            c.ground_shadow(32.0, 54.0, 19.0, 5.5);
            c.iso_box(-11.0, 11.0, -11.0, 11.0, -10.0, 10.0, 1.1, 32.0, 34.0, false);
            let p = |x, y, z| IconCanvas::iso(x, y, z, 1.1, 32.0, 34.0);
            let t0 = p(-7.2, -7.2, 10.0);
            let t1 = p(7.2, -7.2, 10.0);
            let t2 = p(7.2, 7.2, 10.0);
            let t3 = p(-7.2, 7.2, 10.0);
            let bot_back = p(-7.2, -7.2, -1.5);
            // Inner recessed right wall (lighter) & left wall (darker) inside pocket
            c.fill_stroke_poly(&[t0, t1, t2, t3], Role::A3, Role::SolidInk, 1.9);
            c.fill_stroke_poly(&[t0, t1, p(7.2, -7.2, 3.0), bot_back], Role::A2, Role::SolidInk, 1.6);
            c.fill_stroke_poly(&[t0, bot_back, p(-7.2, 7.2, 3.0), t3], Role::A1, Role::SolidInk, 1.6);
            c.stroke_poly(&[t0, t1, t2, t3], true, Role::SolidInk, 2.0);
            c.stroke_poly(&[t3, t2, t1], false, Role::Rim, 1.2);
        }
        StudioIcon::PushPull => {
            c.ground_shadow(30.0, 54.0, 19.0, 5.5);
            c.iso_box(-11.0, 3.0, -10.0, 10.0, -10.0, 10.0, 1.04, 28.0, 35.0, false);
            c.iso_box(3.0, 11.0, -10.0, 10.0, -10.0, 10.0, 1.04, 28.0, 35.0, true);
            c.arrow((40.0, 34.0), (57.0, 25.0), Role::AccentStroke, 3.4, 7.0);
        }
        StudioIcon::Draft => {
            // 3D tapered isometric block with vertical reference plumb line & angle cue
            c.ground_shadow(32.0, 54.0, 18.0, 5.0);
            let p = |x, y, z| IconCanvas::iso(x, y, z, 1.05, 32.0, 36.0);
            let top = [p(-7.5, -7.5, 11.0), p(7.5, -7.5, 11.0), p(7.5, 7.5, 11.0), p(-7.5, 7.5, 11.0)];
            let left = [p(-7.5, 7.5, 11.0), p(7.5, 7.5, 11.0), p(11.5, 11.5, -9.0), p(-11.5, 11.5, -9.0)];
            let right = [p(7.5, -7.5, 11.0), p(7.5, 7.5, 11.0), p(11.5, 11.5, -9.0), p(11.5, -11.5, -9.0)];
            c.fill_stroke_poly(&left, Role::P2, Role::SolidInk, 2.0);
            c.fill_stroke_poly(&right, Role::A2, Role::SolidInk, 2.0);
            c.fill_stroke_poly(&top, Role::P1, Role::SolidInk, 2.0);
            // Vertical reference plumb line showing draft taper angle
            let b_corner = p(11.5, -11.5, -9.0);
            let v_top = (b_corner.0, b_corner.1 - 24.0);
            c.dashed(b_corner, v_top, Role::Guide, 1.9);
            c.line(p(7.5, -7.5, 11.0), b_corner, Role::AccentStroke, 2.8);
        }
        StudioIcon::Hole => {
            // Isometric CAD block with stepped counterbore/countersink hole & dashed drill centerline
            c.ground_shadow(32.0, 54.0, 20.0, 5.5);
            c.iso_box(-13.0, 13.0, -11.0, 11.0, -9.0, 7.0, 0.96, 32.0, 36.0, false);
            // Outer counterbore recess ellipse on top face
            let outer = IconCanvas::ellipse_pts(32.0, 26.5, 10.2, 5.6, 28);
            c.fill_stroke_poly(&outer, Role::A1, Role::SolidInk, 1.8);
            // Inner drilled bore depth ellipse
            let inner = IconCanvas::ellipse_pts(32.0, 28.0, 5.8, 3.2, 24);
            c.fill_stroke_poly(&inner, Role::A3, Role::SolidInk, 1.8);
            // Vertical drill axis centerline + inward depth arrow
            c.dashed((32.0, 7.0), (32.0, 22.0), Role::AccentStroke, 2.4);
            c.arrow((32.0, 8.0), (32.0, 23.0), Role::AccentStroke, 2.6, 6.0);
        }
        StudioIcon::BooleanCut => {
            // Solid target grey block + translucent dashed tool block subtracting top-right corner
            c.ground_shadow(28.0, 54.0, 18.0, 5.0);
            c.iso_box(-11.0, 8.0, -10.0, 9.0, -10.0, 8.0, 1.0, 27.0, 37.0, false);
            // Ghosted subtracting tool cube with translucent fill + crisp dashed edges
            let p = |x, y, z| IconCanvas::iso(x, y, z, 1.0, 35.0, 28.0);
            let top = [p(-8.0, -8.0, 9.0), p(9.0, -8.0, 9.0), p(9.0, 9.0, 9.0), p(-8.0, 9.0, 9.0)];
            let left = [p(-8.0, 9.0, 9.0), p(9.0, 9.0, 9.0), p(9.0, 9.0, -8.0), p(-8.0, 9.0, -8.0)];
            let right = [p(9.0, -8.0, 9.0), p(9.0, 9.0, 9.0), p(9.0, 9.0, -8.0), p(9.0, -8.0, -8.0)];
            c.fill_poly_alpha(&left, Role::A2, 0.34);
            c.fill_poly_alpha(&right, Role::A3, 0.34);
            c.fill_poly_alpha(&top, Role::A1, 0.42);
            for poly in [&left[..], &right[..], &top[..]] {
                if let Some(path) = IconCanvas::poly_path(poly, true) {
                    c.stroke_path(&path, Role::AccentStroke, 2.2, Some(&[3.8, 3.0]));
                }
            }
        }
        StudioIcon::BooleanUnion => {
            c.ground_shadow(31.0, 54.0, 19.0, 5.5);
            c.iso_box(-11.0, 7.0, -10.0, 8.0, -9.0, 9.0, 1.0, 27.0, 37.0, true);
            c.iso_box(-1.0, 11.5, -2.0, 10.5, -1.0, 11.5, 1.0, 34.0, 29.0, true);
        }
        StudioIcon::PlaneCut => {
            c.ground_shadow(32.0, 54.0, 18.0, 5.0);
            c.iso_box(-10.0, 10.0, -10.0, 10.0, -9.0, 9.0, 0.98, 32.0, 34.0, false);
            let blade = [(9.0, 44.0), (55.0, 19.0), (55.0, 28.0), (9.0, 53.0)];
            c.fill_poly_alpha(&blade, Role::A1, 0.62);
            c.stroke_poly(&blade, true, Role::AccentStroke, 2.5);
        }
        StudioIcon::Move => {
            c.arrow((32.0, 32.0), (32.0, 8.0), Role::AccentStroke, 3.6, 7.5);
            c.arrow((32.0, 32.0), (32.0, 56.0), Role::AccentStroke, 3.6, 7.5);
            c.arrow((32.0, 32.0), (8.0, 32.0), Role::AccentStroke, 3.6, 7.5);
            c.arrow((32.0, 32.0), (56.0, 32.0), Role::AccentStroke, 3.6, 7.5);
            c.circle(32.0, 32.0, 4.2, Some(Role::A1), Some((Role::SolidInk, 1.8)));
        }
        StudioIcon::Rotate => {
            let arc = IconCanvas::arc_pts(32.0, 32.0, 20.0, 20.0, -0.35, PI * 1.42, 30);
            c.stroke_poly(&arc, false, Role::AccentStroke, 3.8);
            c.arrowhead(arc[2], arc[0], Role::AccentStroke, 3.4, 8.0);
            c.circle(32.0, 32.0, 4.4, Some(Role::A1), Some((Role::SolidInk, 2.0)));
        }
        StudioIcon::Scale => {
            if let Some(outer) = IconCanvas::round_rect_path(10.0, 10.0, 44.0, 44.0, 3.5) {
                c.fill_path(&outer, Role::A1, 0.36);
                c.stroke_path(&outer, Role::AccentStroke, 2.6, Some(&[4.5, 3.2]));
            }
            if let Some(inner) = IconCanvas::round_rect_path(10.0, 34.0, 20.0, 20.0, 2.5) {
                c.fill_path(&inner, Role::P2, 1.0);
                c.stroke_path(&inner, Role::SolidInk, 2.1, None);
            }
            c.arrow((32.0, 32.0), (50.0, 14.0), Role::AccentStroke, 3.4, 7.5);
        }
        StudioIcon::Mirror => {
            c.fill_stroke_poly(&[(9.0, 17.0), (26.0, 24.0), (26.0, 48.0), (9.0, 42.0)], Role::P2, Role::SolidInk, 2.1);
            c.fill_stroke_poly(&[(55.0, 17.0), (38.0, 24.0), (38.0, 48.0), (55.0, 42.0)], Role::A2, Role::SolidInk, 2.1);
            c.dashed((32.0, 8.0), (32.0, 56.0), Role::AccentStroke, 3.0);
        }
        StudioIcon::Array => {
            for r in 0..2 {
                for col in 0..2 {
                    let x = 11.0 + col as f32 * 25.0;
                    let y = 11.0 + r as f32 * 25.0;
                    let fill = if r == 0 && col == 0 { Role::P1 } else { Role::A2 };
                    if let Some(cell) = IconCanvas::round_rect_path(x, y, 17.0, 17.0, 3.0) {
                        c.fill_path(&cell, fill, 1.0);
                        c.stroke_path(&cell, Role::SolidInk, 2.0, None);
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
                c.stroke_path(&patch, Role::SolidInk, 2.3, None);
            }
            c.line((20.0, 24.0), (44.0, 37.0), Role::Rim, 1.7);
            c.line((22.0, 44.0), (42.0, 19.0), Role::Rim, 1.7);
            for pt in [(10.0, 38.0), (30.0, 13.0), (54.0, 24.0), (34.0, 51.0)] {
                c.circle(pt.0, pt.1, 3.0, Some(Role::A1), Some((Role::SolidInk, 1.7)));
            }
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
                c.stroke_path(&body, Role::SolidInk, 2.2, None);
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
                c.stroke_path(&sp, Role::SolidInk, 1.8, Some(&[3.0, 2.5]));
            }
        }
        StudioIcon::SurfaceMatch => {
            // Two curved NURBS sheets snapping together across a glowing G2 seam with opposing vectors
            c.fill_stroke_poly(&[(8.0, 20.0), (30.0, 14.0), (30.0, 48.0), (8.0, 44.0)], Role::P2, Role::SolidInk, 2.0);
            c.fill_stroke_poly(&[(34.0, 14.0), (56.0, 20.0), (56.0, 44.0), (34.0, 48.0)], Role::A2, Role::SolidInk, 2.0);
            c.line((32.0, 10.0), (32.0, 54.0), Role::AccentStroke, 3.2);
            c.arrow((17.0, 31.0), (29.0, 31.0), Role::AccentStroke, 2.6, 5.2);
            c.arrow((47.0, 31.0), (35.0, 31.0), Role::AccentStroke, 2.6, 5.2);
        }
        StudioIcon::SurfaceFair => {
            // Noisy dashed wavy curve smoothing into a silky clean low-energy Bézier spline
            let wavy = [(10.0, 46.0), (19.0, 22.0), (28.0, 44.0), (38.0, 18.0), (46.0, 36.0), (54.0, 16.0)];
            if let Some(wp) = IconCanvas::poly_path(&wavy, false) {
                c.stroke_path(&wp, Role::Guide, 2.2, Some(&[3.5, 3.0]));
            }
            let mut pb = sk::PathBuilder::new();
            pb.move_to(10.0, 46.0);
            pb.cubic_to(22.0, 36.0, 38.0, 26.0, 54.0, 16.0);
            if let Some(smooth) = pb.finish() {
                c.stroke_path(&smooth, Role::AccentStroke, 4.0, None);
            }
            c.circle(10.0, 46.0, 3.3, Some(Role::A1), Some((Role::SolidInk, 1.8)));
            c.circle(54.0, 16.0, 3.3, Some(Role::A1), Some((Role::SolidInk, 1.8)));
        }
        StudioIcon::Xnurbs => {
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
                c.stroke_path(&p, Role::SolidInk, 2.2, None);
            }
            for pt in &pent {
                c.line((32.0, 34.0), *pt, Role::Rim, 1.5);
            }
            c.circle(32.0, 34.0, 4.0, Some(Role::A1), Some((Role::SolidInk, 1.9)));
        }
        StudioIcon::G2Fillet => {
            // Smooth cubic-Bézier G2 saddle bridge seamlessly spanning two passive slabs
            c.fill_stroke_poly(&[(8.0, 48.0), (22.0, 48.0), (22.0, 26.0), (8.0, 26.0)], Role::P2, Role::SolidInk, 2.0);
            c.fill_stroke_poly(&[(42.0, 48.0), (56.0, 48.0), (56.0, 26.0), (42.0, 26.0)], Role::P2, Role::SolidInk, 2.0);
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
                c.stroke_path(&p, Role::SolidInk, 2.1, None);
            }
            c.circle(22.0, 26.0, 2.8, Some(Role::A1), Some((Role::SolidInk, 1.6)));
            c.circle(42.0, 26.0, 2.8, Some(Role::A1), Some((Role::SolidInk, 1.6)));
        }
        StudioIcon::SurfFillet => {
            // Two walls meeting in a rolled inner corner, with the ball that sets it
            c.fill_stroke_poly(&[(8.0, 10.0), (20.0, 16.0), (20.0, 42.0), (8.0, 36.0)], Role::P2, Role::SolidInk, 2.0);
            c.fill_stroke_poly(&[(32.0, 54.0), (58.0, 54.0), (50.0, 44.0), (34.0, 44.0)], Role::P2, Role::SolidInk, 2.0);
            let mut pb = sk::PathBuilder::new();
            pb.move_to(20.0, 30.0);
            pb.quad_to(20.0, 44.0, 36.0, 44.0);
            pb.line_to(32.0, 54.0);
            pb.quad_to(8.0, 54.0, 8.0, 30.0);
            pb.close();
            if let Some(p) = pb.finish() {
                c.fill_path(&p, Role::A2, 1.0);
                c.stroke_path(&p, Role::SolidInk, 2.1, None);
            }
            c.circle(38.0, 26.0, 15.0, None, Some((Role::Guide, 2.0)));
            c.line((38.0, 26.0), (27.0, 36.0), Role::AccentStroke, 2.4);
            c.circle(38.0, 26.0, 2.6, Some(Role::A1), Some((Role::SolidInk, 1.4)));
        }
        StudioIcon::FreeBlend => {
            // An S-shaped strip joining a low and a high edge
            c.fill_stroke_poly(&[(5.0, 42.0), (19.0, 42.0), (19.0, 56.0), (5.0, 56.0)], Role::P2, Role::SolidInk, 2.0);
            c.fill_stroke_poly(&[(45.0, 8.0), (59.0, 8.0), (59.0, 22.0), (45.0, 22.0)], Role::P2, Role::SolidInk, 2.0);
            let mut pb = sk::PathBuilder::new();
            pb.move_to(19.0, 42.0);
            pb.cubic_to(36.0, 42.0, 28.0, 8.0, 45.0, 8.0);
            pb.line_to(45.0, 22.0);
            pb.cubic_to(28.0, 22.0, 36.0, 56.0, 19.0, 56.0);
            pb.close();
            if let Some(p) = pb.finish() {
                c.fill_path(&p, Role::A2, 1.0);
                c.stroke_path(&p, Role::SolidInk, 2.1, None);
            }
        }
        StudioIcon::TubeOffset => {
            // A tube along a curve with its two rails
            c.fill_stroke_poly(&[(6.0, 40.0), (40.0, 16.0), (58.0, 28.0), (24.0, 54.0)], Role::P2, Role::SolidInk, 2.0);
            c.line((14.0, 47.0), (48.0, 21.5), Role::A1, 15.0);
            c.line((14.0, 47.0), (48.0, 21.5), Role::SolidInk, 2.0);
            c.line((9.0, 42.5), (43.0, 18.0), Role::AccentStroke, 2.6);
            c.line((20.0, 51.5), (54.0, 25.5), Role::AccentStroke, 2.6);
            c.circle(48.0, 21.5, 7.5, Some(Role::A2), Some((Role::SolidInk, 2.0)));
        }
        StudioIcon::CornerBlend => {
            // Three fillets running into a rounded corner patch
            for (a, b) in [((32.0, 32.0), (32.0, 6.0)), ((32.0, 32.0), (8.0, 50.0)), ((32.0, 32.0), (56.0, 50.0))] {
                c.line(a, b, Role::SolidInk, 15.0);
                c.line(a, b, Role::P2, 11.0);
            }
            c.fill_stroke_poly(&[(32.0, 48.0), (17.0, 24.0), (47.0, 24.0)], Role::A2, Role::SolidInk, 2.2);
            c.circle(32.0, 32.0, 3.4, Some(Role::A1), Some((Role::SolidInk, 1.5)));
        }
        StudioIcon::FillSurface => {
            // A hole with a smooth cover and its boundary points
            let hex = IconCanvas::ellipse_pts(32.0, 32.0, 25.0, 23.0, 6);
            c.fill_stroke_poly(&hex, Role::P2, Role::SolidInk, 2.0);
            let inner = IconCanvas::ellipse_pts(32.0, 32.0, 17.0, 15.5, 6);
            c.fill_stroke_poly(&inner, Role::A2, Role::SolidInk, 2.0);
            c.line((20.0, 36.0), (44.0, 28.0), Role::Rim, 1.8);
            c.line((27.0, 22.0), (37.0, 42.0), Role::Rim, 1.8);
            for &(x, y) in &inner {
                c.circle(x, y, 2.6, Some(Role::A1), Some((Role::SolidInk, 1.3)));
            }
        }
        StudioIcon::Evaluate => {
            // A curve with its comb under a magnifier
            for k in 0..6 {
                let x = 9.0 + 6.0 * k as f32;
                let h = [6.0, 11.0, 15.0, 15.0, 11.0, 6.0][k];
                c.line((x, 50.0 - 0.6 * h), (x, 46.0 - 1.9 * h), Role::AccentStroke, 2.0);
            }
            let mut pb = sk::PathBuilder::new();
            pb.move_to(6.0, 50.0);
            pb.quad_to(24.0, 34.0, 42.0, 50.0);
            if let Some(p) = pb.finish() {
                c.stroke_path(&p, Role::Line, 2.8, None);
            }
            c.circle(42.0, 26.0, 12.0, Some(Role::A1), Some((Role::SolidInk, 3.0)));
            c.line((50.5, 35.0), (59.0, 45.0), Role::Line, 5.0);
        }
        StudioIcon::Subd => {
            let hex = IconCanvas::ellipse_pts(32.0, 32.0, 22.0, 22.0, 6);
            if let Some(hp) = IconCanvas::poly_path(&hex, true) {
                c.stroke_path(&hp, Role::Guide, 2.0, Some(&[3.8, 3.0]));
            }
            if let Some(p) = sk::PathBuilder::from_circle(32.0, 32.0, 16.0) {
                let stops = vec![
                    sk::GradientStop::new(0.0, c.color(Role::A1, 1.0)),
                    sk::GradientStop::new(0.65, c.color(Role::A2, 1.0)),
                    sk::GradientStop::new(1.0, c.color(Role::A3, 1.0)),
                ];
                c.fill_path_radial(&p, (26.0, 25.0), (32.0, 32.0), 18.0, stops);
                c.stroke_path(&p, Role::SolidInk, 2.1, None);
            }
            c.line((16.0, 32.0), (48.0, 32.0), Role::SolidInk, 1.6);
            c.line((32.0, 16.0), (32.0, 48.0), Role::SolidInk, 1.6);
        }
        StudioIcon::Thicken => {
            c.ground_shadow(32.0, 54.0, 19.0, 5.0);
            c.fill_stroke_poly(&[(10.0, 36.0), (32.0, 24.0), (54.0, 36.0), (32.0, 48.0)], Role::P2, Role::SolidInk, 2.0);
            c.fill_stroke_poly(&[(10.0, 24.0), (32.0, 12.0), (54.0, 24.0), (32.0, 36.0)], Role::A1, Role::SolidInk, 2.0);
            c.fill_stroke_poly(&[(10.0, 24.0), (32.0, 36.0), (32.0, 48.0), (10.0, 36.0)], Role::A2, Role::SolidInk, 2.0);
            c.fill_stroke_poly(&[(54.0, 24.0), (32.0, 36.0), (32.0, 48.0), (54.0, 36.0)], Role::A3, Role::SolidInk, 2.0);
        }
        StudioIcon::SdfMesh => {
            // Smooth metaball organic SDF fusion with radial specular shading
            for (cx, cy, r) in [(23.0, 35.0, 14.5), (41.0, 29.0, 14.5)] {
                if let Some(p) = sk::PathBuilder::from_circle(cx, cy, r) {
                    let stops = vec![
                        sk::GradientStop::new(0.0, c.color(Role::A1, 1.0)),
                        sk::GradientStop::new(0.62, c.color(Role::A2, 1.0)),
                        sk::GradientStop::new(1.0, c.color(Role::A3, 1.0)),
                    ];
                    c.fill_path_radial(&p, (cx - 4.5, cy - 5.0), (cx, cy), r + 1.0, stops);
                    c.stroke_path(&p, Role::SolidInk, 2.0, None);
                }
            }
            c.circle(32.0, 32.0, 7.2, Some(Role::A1), None);
        }
        StudioIcon::ContinuityCheck => {
            // Two surfaces meeting at a seam with matching normal vectors + G2 check ring
            let arc = IconCanvas::arc_pts(32.0, 54.0, 28.0, 24.0, PI * 1.15, PI * 1.85, 22);
            c.stroke_poly(&arc, false, Role::Ink, 3.0);
            let mid = arc[arc.len() / 2];
            c.arrow((mid.0 - 4.0, mid.1), (mid.0 - 11.0, mid.1 - 15.0), Role::AccentStroke, 2.6, 5.2);
            c.arrow((mid.0 + 4.0, mid.1), (mid.0 + 11.0, mid.1 - 15.0), Role::AccentStroke, 2.6, 5.2);
            c.circle(mid.0, mid.1, 4.2, Some(Role::A2), Some((Role::SolidInk, 1.9)));
            // Crisp green checkmark badge at top
            c.stroke_poly(&[(24.0, 17.0), (30.0, 23.0), (42.0, 11.0)], false, Role::AccentStroke, 3.4);
        }
        StudioIcon::ZebraStripes => {
            // Shaded reflection sphere striped with crisp high-contrast Zebra reflection bands
            if let Some(circ) = sk::PathBuilder::from_circle(32.0, 32.0, 21.0) {
                c.fill_path(&circ, Role::P1, 1.0);
                // Bold curved reflection stripes
                let stripe_col = if dark { rgba8(28, 34, 48, 255) } else { rgba8(30, 38, 52, 255) };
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
                c.stroke_path(&card, Role::SolidInk, 2.0, None);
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
        StudioIcon::SheetMetal => {
            c.ground_shadow(32.0, 54.0, 19.0, 5.5);
            c.iso_box(-12.0, 8.0, -10.0, 10.0, -10.0, -6.2, 1.08, 32.0, 39.0, false);
            c.iso_box(4.8, 8.5, -10.0, 10.0, -10.0, 12.0, 1.08, 32.0, 39.0, true);
        }
        StudioIcon::UnfoldFlat => {
            if let Some(sheet) = IconCanvas::round_rect_path(8.0, 17.0, 48.0, 30.0, 3.0) {
                c.fill_path(&sheet, Role::P1, 1.0);
                c.stroke_path(&sheet, Role::SolidInk, 2.2, None);
            }
            c.dashed((23.0, 17.0), (23.0, 47.0), Role::AccentStroke, 2.6);
            c.dashed((41.0, 17.0), (41.0, 47.0), Role::AccentStroke, 2.6);
            c.circle(32.0, 32.0, 4.8, Some(Role::A1), Some((Role::SolidInk, 1.9)));
            c.arrow((19.0, 11.0), (11.0, 11.0), Role::AccentStroke, 2.4, 4.5);
            c.arrow((45.0, 11.0), (53.0, 11.0), Role::AccentStroke, 2.4, 4.5);
        }
        StudioIcon::Nesting2D => {
            if let Some(sheet) = IconCanvas::round_rect_path(8.0, 12.0, 48.0, 40.0, 3.0) {
                c.fill_path(&sheet, Role::P1, 1.0);
                c.stroke_path(&sheet, Role::SolidInk, 2.1, None);
            }
            c.fill_stroke_poly(
                &[(12.0, 16.0), (34.0, 16.0), (34.0, 28.0), (24.0, 28.0), (24.0, 48.0), (12.0, 48.0)],
                Role::A2,
                Role::SolidInk,
                1.9,
            );
            c.fill_stroke_poly(
                &[(38.0, 16.0), (52.0, 16.0), (52.0, 48.0), (28.0, 48.0), (28.0, 34.0), (38.0, 34.0)],
                Role::A1,
                Role::SolidInk,
                1.9,
            );
        }
        StudioIcon::Assembly => {
            c.ground_shadow(32.0, 54.0, 20.0, 5.5);
            c.iso_box(-12.0, 12.0, -8.0, 8.0, -10.0, -4.0, 1.04, 32.0, 41.0, false);
            c.iso_cyl(-5.2, 0.0, 5.0, -4.0, 8.5, 1.04, 32.0, 41.0, true);
            c.iso_cyl(6.2, 0.0, 5.0, -4.0, 8.5, 1.04, 32.0, 41.0, true);
        }
        StudioIcon::PlayMotion => {
            // Kinematic motion ring with crisp play triangle
            let arc = IconCanvas::arc_pts(32.0, 32.0, 22.0, 22.0, -PI * 0.75, PI * 0.85, 28);
            c.stroke_poly(&arc, false, Role::Guide, 2.6);
            c.arrowhead(arc[arc.len() - 3], *arc.last().unwrap(), Role::Guide, 2.6, 5.5);
            c.fill_stroke_poly(&[(24.0, 19.0), (46.0, 32.0), (24.0, 45.0)], Role::A2, Role::SolidInk, 2.1);
            c.line((26.5, 22.5), (26.5, 41.5), Role::Rim, 1.3);
        }
        StudioIcon::PauseMotion => {
            if let Some(ring) = sk::PathBuilder::from_circle(32.0, 32.0, 21.5) {
                c.fill_path(&ring, Role::A1, 0.25);
                c.stroke_path(&ring, Role::AccentStroke, 2.8, None);
            }
            if let Some(b1) = IconCanvas::round_rect_path(21.0, 20.0, 8.0, 24.0, 2.5) {
                c.fill_path(&b1, Role::A2, 1.0);
                c.stroke_path(&b1, Role::SolidInk, 1.9, None);
            }
            if let Some(b2) = IconCanvas::round_rect_path(35.0, 20.0, 8.0, 24.0, 2.5) {
                c.fill_path(&b2, Role::A2, 1.0);
                c.stroke_path(&b2, Role::SolidInk, 1.9, None);
            }
        }
        StudioIcon::InterferenceCheck => {
            // Two overlapping parts with a glowing crimson collision overlap zone + alert spark!
            if let Some(r1) = IconCanvas::round_rect_path(10.0, 18.0, 28.0, 28.0, 4.0) {
                c.fill_path(&r1, Role::P2, 0.95);
                c.stroke_path(&r1, Role::SolidInk, 2.1, None);
            }
            if let Some(r2) = IconCanvas::round_rect_path(26.0, 18.0, 28.0, 28.0, 4.0) {
                c.fill_path(&r2, Role::P1, 0.92);
                c.stroke_path(&r2, Role::SolidInk, 2.1, None);
            }
            // Glowing overlap collision slice
            if let Some(ov) = IconCanvas::round_rect_path(26.0, 18.0, 12.0, 28.0, 2.0) {
                c.fill_path(&ov, Role::A2, 0.95);
                c.stroke_path(&ov, Role::SolidInk, 2.0, None);
            }
            // Collision spark rays at top
            c.line((32.0, 6.0), (32.0, 13.0), Role::AccentStroke, 2.8);
            c.line((22.0, 9.0), (26.0, 14.0), Role::AccentStroke, 2.6);
            c.line((42.0, 9.0), (38.0, 14.0), Role::AccentStroke, 2.6);
        }
        StudioIcon::ExplodeView => {
            // Central hub solid with sub-components bursting outward along radial vectors
            c.iso_box(-6.0, 6.0, -6.0, 6.0, -6.0, 6.0, 1.0, 32.0, 34.0, false);
            c.iso_box(-4.0, 4.0, -4.0, 4.0, 11.0, 19.0, 0.95, 32.0, 34.0, true);
            c.iso_box(11.0, 19.0, -4.0, 4.0, -4.0, 4.0, 0.95, 32.0, 34.0, true);
            c.iso_box(-4.0, 4.0, 11.0, 19.0, -4.0, 4.0, 0.95, 32.0, 34.0, true);
            c.dashed((32.0, 27.0), (32.0, 21.0), Role::AccentStroke, 2.4);
            c.dashed((38.0, 37.0), (43.0, 40.0), Role::AccentStroke, 2.4);
            c.dashed((26.0, 37.0), (21.0, 40.0), Role::AccentStroke, 2.4);
        }
        StudioIcon::BomTable => {
            // Crisp structured Bill of Materials table with colored header band & grid lines
            if let Some(tbl) = IconCanvas::round_rect_path(9.0, 11.0, 46.0, 42.0, 4.0) {
                c.fill_path(&tbl, Role::P1, 1.0);
                c.stroke_path(&tbl, Role::SolidInk, 2.1, None);
            }
            c.fill_stroke_poly(&[(9.0, 11.0), (55.0, 11.0), (55.0, 22.0), (9.0, 22.0)], Role::A2, Role::SolidInk, 2.0);
            for y in [32.0, 42.0] {
                c.line((10.0, y), (54.0, y), Role::Guide, 1.7);
            }
            c.line((23.0, 22.0), (23.0, 52.0), Role::Guide, 1.7);
            c.line((41.0, 22.0), (41.0, 52.0), Role::Guide, 1.7);
            for y in [27.0, 37.0, 47.0] {
                c.circle(16.0, y, 2.3, Some(Role::AccentStroke), None);
            }
        }
        StudioIcon::ToleranceGdt => {
            // Smooth Gaussian bell curve + USL / LSL control limits
            let mut pb = sk::PathBuilder::new();
            pb.move_to(8.0, 50.0);
            pb.cubic_to(20.0, 50.0, 24.0, 14.0, 32.0, 14.0);
            pb.cubic_to(40.0, 14.0, 44.0, 50.0, 56.0, 50.0);
            pb.close();
            if let Some(bell) = pb.finish() {
                c.fill_path(&bell, Role::A1, 0.55);
                c.stroke_path(&bell, Role::AccentStroke, 2.8, None);
            }
            c.line((16.0, 12.0), (16.0, 52.0), Role::Ink, 2.3);
            c.line((48.0, 12.0), (48.0, 52.0), Role::Ink, 2.3);
            c.dashed((32.0, 10.0), (32.0, 52.0), Role::Guide, 1.6);
        }
        StudioIcon::DrawingHlr => {
            if let Some(sheet) = IconCanvas::round_rect_path(8.0, 10.0, 48.0, 44.0, 3.0) {
                c.fill_path(&sheet, Role::P1, 1.0);
                c.stroke_path(&sheet, Role::SolidInk, 2.2, None);
            }
            c.line((32.0, 11.0), (32.0, 53.0), Role::Guide, 1.5);
            c.line((9.0, 32.0), (55.0, 32.0), Role::Guide, 1.5);
            c.fill_stroke_poly(&[(14.0, 16.0), (26.0, 16.0), (26.0, 26.0), (14.0, 26.0)], Role::A1, Role::SolidInk, 1.8);
            c.circle(44.0, 21.0, 5.5, Some(Role::A1), Some((Role::SolidInk, 1.8)));
            c.fill_stroke_poly(&[(14.0, 38.0), (26.0, 38.0), (26.0, 48.0), (14.0, 48.0)], Role::P2, Role::SolidInk, 1.8);
            // Title block corner in bottom-right quadrant
            c.fill_stroke_poly(&[(37.0, 43.0), (52.0, 43.0), (52.0, 51.0), (37.0, 51.0)], Role::A2, Role::SolidInk, 1.5);
        }
        StudioIcon::CamMill => {
            // Detailed helical fluted CNC end-mill hovering above machined stock + toolpath
            if let Some(stock) = IconCanvas::round_rect_path(9.0, 38.0, 46.0, 16.0, 3.0) {
                c.fill_path(&stock, Role::P2, 1.0);
                c.stroke_path(&stock, Role::SolidInk, 2.1, None);
            }
            // Machined step-down channel
            c.stroke_poly(&[(15.0, 44.0), (49.0, 44.0), (49.0, 49.0), (15.0, 49.0)], false, Role::AccentStroke, 2.6);
            // Fluted end-mill shank + helical flutes
            c.fill_stroke_poly(&[(25.0, 8.0), (39.0, 8.0), (39.0, 36.0), (25.0, 36.0)], Role::A1, Role::SolidInk, 2.1);
            c.line((25.5, 16.0), (38.5, 22.0), Role::SolidInk, 1.9);
            c.line((25.5, 24.0), (38.5, 30.0), Role::SolidInk, 1.9);
            c.line((25.5, 32.0), (35.0, 36.0), Role::SolidInk, 1.9);
        }
        StudioIcon::CamPocket => {
            // 2.5D isometric pocket block with concentric offset clearing toolpath loops
            if let Some(stock) = IconCanvas::round_rect_path(8.0, 12.0, 48.0, 40.0, 5.0) {
                c.fill_path(&stock, Role::P2, 1.0);
                c.stroke_path(&stock, Role::SolidInk, 2.1, None);
            }
            if let Some(p1) = IconCanvas::round_rect_path(14.0, 18.0, 36.0, 28.0, 4.0) {
                c.fill_path(&p1, Role::P1, 1.0);
                c.stroke_path(&p1, Role::AccentStroke, 2.4, None);
            }
            if let Some(p2) = IconCanvas::round_rect_path(21.0, 24.0, 22.0, 16.0, 3.0) {
                c.stroke_path(&p2, Role::AccentStroke, 2.2, None);
            }
            c.circle(32.0, 32.0, 3.2, Some(Role::A2), Some((Role::SolidInk, 1.7)));
        }
        StudioIcon::CamFiveAxis => {
            // Tilted 3+2 / 5-axis spindle head on a rotary trunnion arc
            let trun = IconCanvas::arc_pts(32.0, 38.0, 21.0, 14.0, 0.15, PI - 0.15, 24);
            c.stroke_poly(&trun, false, Role::Guide, 2.8);
            c.arrowhead(trun[trun.len() - 3], *trun.last().unwrap(), Role::AccentStroke, 2.4, 5.2);
            c.arrowhead(trun[2], trun[0], Role::AccentStroke, 2.4, 5.2);
            // Tilted spindle body + tool tip
            let head = [(33.0, 10.0), (45.0, 15.0), (37.0, 34.0), (25.0, 29.0)];
            c.fill_stroke_poly(&head, Role::A2, Role::SolidInk, 2.1);
            c.fill_stroke_poly(&[(27.5, 30.0), (34.5, 33.0), (28.0, 43.0)], Role::P1, Role::SolidInk, 1.9);
        }
        StudioIcon::Print3D => {
            // Crisp FDM hotend nozzle with glowing tip + smooth rounded extruded layers
            c.fill_stroke_poly(&[(23.0, 7.0), (41.0, 7.0), (38.0, 18.0), (26.0, 18.0)], Role::P2, Role::SolidInk, 2.0);
            c.fill_stroke_poly(&[(26.0, 18.0), (38.0, 18.0), (32.0, 26.0)], Role::A2, Role::SolidInk, 2.0);
            for (i, y) in [32.0_f32, 39.0, 46.0, 53.0].into_iter().enumerate() {
                let inset = if i == 0 { 16.0 } else { 12.0 };
                let role = if i == 0 { Role::AccentStroke } else { Role::A2 };
                c.line((inset, y), (64.0 - inset, y), role, 4.2);
            }
        }
        StudioIcon::FeaFixed => {
            // Classic structural engineering fixed ground clamp triangle + diagonal hatch ticks
            c.fill_stroke_poly(&[(32.0, 13.0), (50.0, 41.0), (14.0, 41.0)], Role::A2, Role::SolidInk, 2.2);
            c.circle(32.0, 13.0, 4.0, Some(Role::A1), Some((Role::SolidInk, 1.9)));
            c.line((10.0, 42.0), (54.0, 42.0), Role::Ink, 3.0);
            for x in [15.0, 23.0, 31.0, 39.0, 47.0] {
                c.line((x, 43.0), (x - 5.0, 52.0), Role::Ink, 2.2);
            }
        }
        StudioIcon::FeaLoad => {
            // Distributed downward pressure / force arrows pressing onto structural plate
            c.fill_stroke_poly(&[(10.0, 42.0), (54.0, 42.0), (54.0, 53.0), (10.0, 53.0)], Role::P2, Role::SolidInk, 2.1);
            c.line((14.0, 12.0), (50.0, 12.0), Role::AccentStroke, 2.6);
            for x in [18.0, 32.0, 46.0] {
                c.arrow((x, 12.0), (x, 38.0), Role::AccentStroke, 3.0, 6.2);
            }
        }
        StudioIcon::FeaMesh => {
            // Multi-hue von Mises FEM stress triangulation (cool blue -> teal -> gold -> crimson hotspot)
            let pts = [(11.0, 51.0), (53.0, 51.0), (49.0, 14.0), (15.0, 14.0), (32.0, 32.0)];
            let tris = [
                ([pts[0], pts[3], pts[4]], rgba8(56, 148, 244, 245)), // cool blue
                ([pts[0], pts[1], pts[4]], rgba8(40, 198, 168, 245)), // mid teal
                ([pts[2], pts[3], pts[4]], rgba8(244, 188, 42, 245)), // warm gold
                ([pts[1], pts[2], pts[4]], rgba8(236, 78, 86, 245)),  // red stress hotspot
            ];
            for (t, col) in tris {
                if let Some(p) = IconCanvas::poly_path(&t, true) {
                    c.fill_path_color(&p, col);
                    c.stroke_path(&p, Role::SolidInk, 2.0, None);
                }
            }
            c.circle(32.0, 32.0, 3.0, Some(Role::Rim), Some((Role::SolidInk, 1.6)));
        }
        StudioIcon::FeaThermal => {
            // Thermal thermometer / heat flux wave gradient (blue cold -> orange/red hot)
            if let Some(stem) = IconCanvas::round_rect_path(25.0, 9.0, 14.0, 32.0, 7.0) {
                c.fill_path(&stem, Role::P1, 1.0);
                c.stroke_path(&stem, Role::SolidInk, 2.1, None);
            }
            if let Some(bulb) = sk::PathBuilder::from_circle(32.0, 44.0, 11.5) {
                let stops = vec![
                    sk::GradientStop::new(0.0, rgba8(255, 206, 110, 255)),
                    sk::GradientStop::new(0.55, rgba8(244, 116, 48, 255)),
                    sk::GradientStop::new(1.0, rgba8(212, 46, 54, 255)),
                ];
                c.fill_path_radial(&bulb, (29.0, 40.0), (32.0, 44.0), 12.0, stops);
                c.stroke_path(&bulb, Role::SolidInk, 2.1, None);
            }
            // Mercury column
            if let Some(col) = IconCanvas::round_rect_path(29.0, 18.0, 6.0, 24.0, 3.0) {
                c.fill_path_color(&col, rgba8(238, 82, 62, 255));
            }
            // Heat flux wave lines on right
            for y in [18.0, 26.0, 34.0] {
                c.line((44.0, y), (53.0, y), Role::AccentStroke, 2.6);
            }
        }
        StudioIcon::SimpTopOpt => {
            // Organic multi-ribbed topology-optimized cantilever truss bracket
            let outer = [(10.0, 12.0), (54.0, 22.0), (54.0, 33.0), (24.0, 52.0), (10.0, 52.0)];
            c.fill_stroke_poly(&outer, Role::A2, Role::SolidInk, 2.2);
            // Two organic rounded lightening truss cavities
            c.fill_stroke_poly(&[(17.0, 21.0), (32.0, 24.5), (17.0, 37.0)], Role::P1, Role::SolidInk, 1.8);
            c.fill_stroke_poly(&[(36.0, 26.0), (47.0, 28.0), (26.0, 43.0)], Role::P1, Role::SolidInk, 1.8);
        }
        StudioIcon::MeshToBrep => {
            // Left triangulated mesh transitioning via arrow into right smooth B-Rep solid
            let mesh = [(8.0, 18.0), (28.0, 18.0), (28.0, 46.0), (8.0, 46.0)];
            c.fill_stroke_poly(&mesh, Role::P2, Role::SolidInk, 1.9);
            c.line((8.0, 18.0), (28.0, 46.0), Role::SolidInk, 1.6);
            c.line((28.0, 18.0), (8.0, 46.0), Role::SolidInk, 1.6);
            c.arrow((27.0, 32.0), (39.0, 32.0), Role::AccentStroke, 3.0, 5.5);
            c.iso_box(-7.0, 7.0, -7.0, 7.0, -7.0, 7.0, 0.85, 48.0, 33.0, true);
        }
        StudioIcon::MassProps => {
            // Precision CG / Center-of-Mass alternating quadrant target emblem
            if let Some(p) = sk::PathBuilder::from_circle(32.0, 32.0, 15.5) {
                c.fill_path(&p, Role::P1, 1.0);
                c.stroke_path(&p, Role::SolidInk, 2.2, None);
            }
            // Alternating filled CG quadrants (classic engineering CG symbol!)
            let mut q1 = vec![(32.0, 32.0)];
            q1.extend(IconCanvas::arc_pts(32.0, 32.0, 15.0, 15.0, -PI * 0.5, 0.0, 12));
            c.fill_poly(&q1, Role::A2);
            let mut q3 = vec![(32.0, 32.0)];
            q3.extend(IconCanvas::arc_pts(32.0, 32.0, 15.0, 15.0, PI * 0.5, PI, 12));
            c.fill_poly(&q3, Role::A2);
            c.line((32.0, 8.0), (32.0, 56.0), Role::SolidInk, 2.2);
            c.line((8.0, 32.0), (56.0, 32.0), Role::SolidInk, 2.2);
        }
        StudioIcon::MeasureDist => {
            // Precision caliper / dimension ruler with witness lines & double-headed arrow
            c.line((11.0, 12.0), (11.0, 32.0), Role::Ink, 2.2);
            c.line((53.0, 12.0), (53.0, 32.0), Role::Ink, 2.2);
            c.arrow((32.0, 19.0), (12.0, 19.0), Role::AccentStroke, 2.8, 5.8);
            c.arrow((32.0, 19.0), (52.0, 19.0), Role::AccentStroke, 2.8, 5.8);
            if let Some(rule) = IconCanvas::round_rect_path(9.0, 33.0, 46.0, 18.0, 3.0) {
                c.fill_path(&rule, Role::A1, 0.92);
                c.stroke_path(&rule, Role::SolidInk, 2.1, None);
            }
            for i in 1..6 {
                let x = 9.0 + i as f32 * 7.6;
                let h = if i % 2 == 0 { 10.0 } else { 6.2 };
                c.line((x, 33.0), (x, 33.0 + h), Role::SolidInk, 2.0);
            }
        }
        StudioIcon::MoldSplit => {
            c.iso_box(-10.0, 10.0, -10.0, 10.0, 4.0, 11.0, 0.98, 32.0, 31.0, true);
            c.iso_box(-10.0, 10.0, -10.0, 10.0, -12.0, -4.0, 0.98, 32.0, 37.0, false);
            c.dashed((7.0, 33.0), (57.0, 33.0), Role::AccentStroke, 2.6);
        }
        StudioIcon::DraftMap => {
            // Molded part with green (+draft) & crimson (undercut) faces + +Z pull arrow
            let left = [(12.0, 51.0), (32.0, 51.0), (32.0, 21.0), (19.0, 21.0)];
            let right = [(32.0, 51.0), (52.0, 51.0), (45.0, 21.0), (32.0, 21.0)];
            if let Some(lp) = IconCanvas::poly_path(&left, true) {
                c.fill_path_color(&lp, rgba8(46, 198, 136, 245));
                c.stroke_path(&lp, Role::SolidInk, 2.0, None);
            }
            if let Some(rp) = IconCanvas::poly_path(&right, true) {
                c.fill_path_color(&rp, rgba8(236, 86, 92, 245));
                c.stroke_path(&rp, Role::SolidInk, 2.0, None);
            }
            c.arrow((32.0, 23.0), (32.0, 7.0), Role::AccentStroke, 3.4, 6.5);
        }
        StudioIcon::Remesh => {
            let tri = [(32.0, 10.0), (54.0, 51.0), (10.0, 51.0)];
            c.fill_stroke_poly(&tri, Role::A1, Role::SolidInk, 2.2);
            c.line((21.0, 30.5), (43.0, 30.5), Role::AccentStroke, 2.2);
            c.line((21.0, 30.5), (32.0, 51.0), Role::AccentStroke, 2.2);
            c.line((43.0, 30.5), (32.0, 51.0), Role::AccentStroke, 2.2);
            for pt in [(32.0, 10.0), (21.0, 30.5), (43.0, 30.5), (32.0, 51.0)] {
                c.circle(pt.0, pt.1, 2.5, Some(Role::A2), Some((Role::SolidInk, 1.5)));
            }
        }
        StudioIcon::RepColors => {
            // Tri-colored B-Rep (blue) / NURBS (violet) / Mesh (amber) isometric swatch cube
            let p = |x, y, z| IconCanvas::iso(x, y, z, 1.1, 32.0, 34.0);
            let top = [p(-10.5, -10.5, 10.0), p(10.5, -10.5, 10.0), p(10.5, 10.5, 10.0), p(-10.5, 10.5, 10.0)];
            let left = [p(-10.5, 10.5, 10.0), p(10.5, 10.5, 10.0), p(10.5, 10.5, -10.0), p(-10.5, 10.5, -10.0)];
            let right = [p(10.5, -10.5, 10.0), p(10.5, 10.5, 10.0), p(10.5, 10.5, -10.0), p(10.5, -10.5, -10.0)];
            for (poly, col) in [
                (&top[..], rgba8(66, 156, 252, 250)),
                (&left[..], rgba8(158, 122, 248, 250)),
                (&right[..], rgba8(46, 200, 152, 250)),
            ] {
                if let Some(path) = IconCanvas::poly_path(poly, true) {
                    c.fill_path_color(&path, col);
                    c.stroke_path(&path, Role::SolidInk, 2.0, None);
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
            let sheet = [(11.0, 10.0), (35.0, 10.0), (45.0, 20.0), (45.0, 54.0), (11.0, 54.0)];
            c.fill_stroke_poly(&sheet, Role::P1, Role::SolidInk, 2.1);
            c.fill_stroke_poly(&[(35.0, 10.0), (35.0, 20.0), (45.0, 20.0)], Role::P2, Role::SolidInk, 1.9);
            // Export arrow badge breaking out right
            c.arrow((28.0, 37.0), (55.0, 37.0), Role::AccentStroke, 4.0, 8.5);
        }

        // ===================== Flat Monochrome App Bar & Navigation Icons =====================
        StudioIcon::FlatHome => {
            c.stroke_poly(&[(10.0, 30.0), (32.0, 11.0), (54.0, 30.0)], false, Role::Line, 4.2);
            c.stroke_poly(&[(17.0, 26.0), (17.0, 52.0), (47.0, 52.0), (47.0, 26.0)], false, Role::Line, 4.0);
            c.stroke_poly(&[(27.0, 52.0), (27.0, 37.0), (37.0, 37.0), (37.0, 52.0)], false, Role::Line, 3.4);
        }
        StudioIcon::FlatFile => {
            c.stroke_poly(&[(14.0, 10.0), (38.0, 10.0), (50.0, 22.0), (50.0, 54.0), (14.0, 54.0)], true, Role::Line, 4.0);
            c.stroke_poly(&[(38.0, 10.0), (38.0, 22.0), (50.0, 22.0)], false, Role::Line, 3.6);
        }
        StudioIcon::FlatSave => {
            c.stroke_poly(&[(12.0, 12.0), (44.0, 12.0), (52.0, 20.0), (52.0, 52.0), (12.0, 52.0)], true, Role::Line, 4.0);
            c.stroke_poly(&[(20.0, 12.0), (20.0, 26.0), (41.0, 26.0), (41.0, 12.0)], false, Role::Line, 3.4);
            c.stroke_poly(&[(20.0, 52.0), (20.0, 36.0), (44.0, 36.0), (44.0, 52.0)], false, Role::Line, 3.4);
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
            c.stroke_poly(&[(24.0, 14.0), (13.0, 24.0), (24.0, 34.0)], false, Role::Line, 4.4);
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
            c.stroke_poly(&[(40.0, 14.0), (51.0, 24.0), (40.0, 34.0)], false, Role::Line, 4.4);
        }
        StudioIcon::FlatSearch => {
            c.circle(27.0, 27.0, 15.0, None, Some((Role::Line, 4.2)));
            c.line((38.0, 38.0), (53.0, 53.0), Role::Line, 4.6);
        }
        StudioIcon::FlatOrbit => {
            let e1 = IconCanvas::ellipse_pts(32.0, 32.0, 22.0, 10.0, 30);
            c.stroke_poly(&e1, true, Role::Line, 3.6);
            let e2 = IconCanvas::ellipse_pts(32.0, 32.0, 10.0, 22.0, 30);
            c.stroke_poly(&e2, true, Role::Line, 3.6);
            c.circle(32.0, 32.0, 4.2, Some(Role::AccentStroke), None);
        }
        StudioIcon::FlatPan => {
            c.arrow((32.0, 32.0), (32.0, 10.0), Role::Line, 3.8, 7.5);
            c.arrow((32.0, 32.0), (32.0, 54.0), Role::Line, 3.8, 7.5);
            c.arrow((32.0, 32.0), (10.0, 32.0), Role::Line, 3.8, 7.5);
            c.arrow((32.0, 32.0), (54.0, 32.0), Role::Line, 3.8, 7.5);
        }
        StudioIcon::FlatFit => {
            for (sx, sy) in [(-1.0, -1.0), (1.0, -1.0), (1.0, 1.0), (-1.0, 1.0)] {
                let cx = 32.0 + sx * 20.0;
                let cy = 32.0 + sy * 20.0;
                c.stroke_poly(&[(cx - sx * 9.0, cy), (cx, cy), (cx, cy - sy * 9.0)], false, Role::Line, 4.2);
            }
            c.stroke_poly(&[(24.0, 24.0), (40.0, 24.0), (40.0, 40.0), (24.0, 40.0)], true, Role::AccentStroke, 3.4);
        }
        StudioIcon::FlatOrtho => {
            c.stroke_poly(&[(14.0, 20.0), (32.0, 10.0), (50.0, 20.0), (50.0, 44.0), (32.0, 54.0), (14.0, 44.0)], true, Role::Line, 3.8);
            c.line((14.0, 20.0), (32.0, 30.0), Role::Line, 3.4);
            c.line((50.0, 20.0), (32.0, 30.0), Role::Line, 3.4);
            c.line((32.0, 30.0), (32.0, 54.0), Role::Line, 3.4);
        }
        StudioIcon::FlatDisplay => {
            c.circle(32.0, 32.0, 20.0, None, Some((Role::Line, 4.0)));
            let half: Vec<(f32, f32)> = IconCanvas::arc_pts(32.0, 32.0, 18.0, 18.0, -PI * 0.5, PI * 0.5, 20);
            c.fill_poly(&half, Role::A2);
        }
        StudioIcon::FlatWireframe => {
            c.stroke_poly(&[(12.0, 14.0), (52.0, 14.0), (52.0, 50.0), (12.0, 50.0)], true, Role::Line, 3.6);
            c.line((12.0, 14.0), (52.0, 50.0), Role::Line, 3.0);
            c.line((52.0, 14.0), (12.0, 50.0), Role::Line, 3.0);
            c.line((32.0, 14.0), (32.0, 50.0), Role::Line, 2.8);
        }
        StudioIcon::FlatCPlane => {
            c.stroke_poly(&[(8.0, 34.0), (32.0, 18.0), (56.0, 34.0), (32.0, 50.0)], true, Role::AccentStroke, 3.8);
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
