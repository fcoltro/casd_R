//! The icons of the application, drawn with `tiny-skia` at twice the size they are shown at, in the
//! colors of the theme.

use std::cell::RefCell;
use std::collections::HashMap;

use eframe::egui::{self, Color32, Pos2, Rect, TextureHandle, TextureOptions, Vec2};

use crate::ui::icons::draw::rasterize_icon;

/// Semantic accent ramp applied to active geometry & action cues in CAD icons.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum IconAccent {
    Blue,
    Orange,
    Green,
    Teal,
    Gold,
    Violet,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum StudioIcon {
    // Brand & Workspace marks
    AetherMark,
    // Curves
    Spline,
    Circle,
    Slot,
    LinePoly,
    Rectangle,
    Arc,
    Polygon,
    CurveTrim,
    CurveExtend,
    CurveOffset,
    CircularPattern,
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
    Delete,
    Move,
    Rotate,
    Scale,
    Mirror,
    Array,
    // Surfacing, Class-A & Polygon
    CoonsSquare,
    CurveNetwork,
    FlatSurface,
    SurfaceCurve,
    SurfaceSplit,
    SurfaceTrim,
    SurfaceExtend,
    SurfaceRebuild,
    SurfaceSymmetry,
    G2Fillet,
    SurfFillet,
    FreeBlend,
    TubeOffset,
    CornerBlend,
    EnergyPatch,
    Evaluate,
    ClassA,
    SurfaceMatch,
    SurfaceFair,
    Thicken,
    SurfaceOffset,
    ContinuityCheck,
    ZebraStripes,
    Isophotes,
    CurvatureComb,
    IsoGrid,
    // Engineering Workbenches
    Group,
    BomTable,
    MassProps,
    MeasureDist,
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
    #[cfg(test)]
    pub const ALL: [Self; 74] = [
        Self::AetherMark,
        Self::Spline,
        Self::Circle,
        Self::Slot,
        Self::LinePoly,
        Self::Rectangle,
        Self::Arc,
        Self::Polygon,
        Self::CurveTrim,
        Self::CurveExtend,
        Self::CurveOffset,
        Self::CircularPattern,
        Self::Box,
        Self::Cylinder,
        Self::Sphere,
        Self::Extrude,
        Self::Revolve,
        Self::Loft,
        Self::Sweep,
        Self::Fillet,
        Self::Delete,
        Self::Move,
        Self::Rotate,
        Self::Scale,
        Self::Mirror,
        Self::Array,
        Self::CoonsSquare,
        Self::CurveNetwork,
        Self::FlatSurface,
        Self::SurfaceCurve,
        Self::SurfaceSplit,
        Self::SurfaceTrim,
        Self::SurfaceExtend,
        Self::SurfaceRebuild,
        Self::SurfaceSymmetry,
        Self::G2Fillet,
        Self::SurfFillet,
        Self::FreeBlend,
        Self::TubeOffset,
        Self::CornerBlend,
        Self::EnergyPatch,
        Self::Evaluate,
        Self::ClassA,
        Self::SurfaceMatch,
        Self::SurfaceFair,
        Self::Thicken,
        Self::SurfaceOffset,
        Self::ContinuityCheck,
        Self::ZebraStripes,
        Self::Isophotes,
        Self::CurvatureComb,
        Self::IsoGrid,
        Self::Group,
        Self::BomTable,
        Self::MassProps,
        Self::MeasureDist,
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
            Self::Spline
            | Self::Circle
            | Self::Slot
            | Self::LinePoly
            | Self::Rectangle
            | Self::Arc
            | Self::Polygon
            | Self::SurfaceFair
            | Self::ContinuityCheck
            | Self::Evaluate
            | Self::DraftMap
            | Self::MassProps
            | Self::MeasureDist
            | Self::Remesh => IconAccent::Green,
            Self::Loft
            | Self::Sweep
            | Self::CoonsSquare
            | Self::CurveNetwork
            | Self::FlatSurface
            | Self::SurfaceSplit
            | Self::SurfaceTrim
            | Self::SurfaceExtend
            | Self::SurfaceRebuild
            | Self::SurfaceSymmetry
            | Self::G2Fillet
            | Self::SurfFillet
            | Self::FreeBlend
            | Self::TubeOffset
            | Self::CornerBlend
            | Self::EnergyPatch
            | Self::ClassA
            | Self::Thicken
            | Self::SurfaceOffset
            | Self::CurvatureComb
            | Self::CurveTrim
            | Self::CurveExtend => IconAccent::Orange,
            Self::IsoGrid | Self::Group => IconAccent::Gold,
            Self::FormulaFx | Self::SurfaceMatch | Self::CurveOffset | Self::BomTable => {
                IconAccent::Teal
            }
            Self::ZebraStripes | Self::RepColors => IconAccent::Violet,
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

/// Maps any `BodyKind` in the scene to its representative isometric HiDPI `StudioIcon`.
pub fn icon_for_body_kind(kind: &crate::objects::kind::BodyKind) -> StudioIcon {
    use crate::objects::kind::BodyKind;
    match kind {
        BodyKind::Curve3D { closed: true, .. } => StudioIcon::Circle,
        BodyKind::Curve3D { closed: false, .. } => StudioIcon::Spline,
        BodyKind::Surfaces { .. } => StudioIcon::Loft,
        BodyKind::BezierGroup { .. } => StudioIcon::ClassA,
        BodyKind::PolygonMesh { .. } => StudioIcon::Remesh,
    }
}
