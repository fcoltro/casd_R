//! What objects look like.

/// Physically-based Cook-Torrance GGX material preset assigned per body.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum PbrMaterialPreset {
    #[default]
    Default,
    BrushedAluminum,
    AnodizedBlue,
    MachinedSteel,
    PolishedBrass,
    Copper,
    Titanium,
    AbsPlastic,
    GlossyAcrylic,
    CarbonFiber,
    CastIron,
    ClearGlass,
}

impl PbrMaterialPreset {
    pub const ALL: [Self; 12] = [
        Self::Default,
        Self::BrushedAluminum,
        Self::AnodizedBlue,
        Self::MachinedSteel,
        Self::PolishedBrass,
        Self::Copper,
        Self::Titanium,
        Self::AbsPlastic,
        Self::GlossyAcrylic,
        Self::CarbonFiber,
        Self::CastIron,
        Self::ClearGlass,
    ];

    pub const fn id(self) -> u8 {
        match self {
            Self::Default => 0,
            Self::BrushedAluminum => 1,
            Self::AnodizedBlue => 2,
            Self::MachinedSteel => 3,
            Self::PolishedBrass => 4,
            Self::Copper => 5,
            Self::Titanium => 6,
            Self::AbsPlastic => 7,
            Self::GlossyAcrylic => 8,
            Self::CarbonFiber => 9,
            Self::CastIron => 10,
            Self::ClearGlass => 11,
        }
    }

    pub const fn from_id(id: u8) -> Self {
        match id {
            1 => Self::BrushedAluminum,
            2 => Self::AnodizedBlue,
            3 => Self::MachinedSteel,
            4 => Self::PolishedBrass,
            5 => Self::Copper,
            6 => Self::Titanium,
            7 => Self::AbsPlastic,
            8 => Self::GlossyAcrylic,
            9 => Self::CarbonFiber,
            10 => Self::CastIron,
            11 => Self::ClearGlass,
            _ => Self::Default,
        }
    }

    pub fn from_key(key: &str) -> Option<Self> {
        match key.trim().to_ascii_lowercase().as_str() {
            "default" | "studio" | "satin" => Some(Self::Default),
            "brushed_aluminum" | "aluminum" | "alu" => Some(Self::BrushedAluminum),
            "anodized_blue" | "anodized" | "cobalt" => Some(Self::AnodizedBlue),
            "machined_steel" | "steel" => Some(Self::MachinedSteel),
            "polished_brass" | "brass" => Some(Self::PolishedBrass),
            "copper" => Some(Self::Copper),
            "titanium" | "ti" => Some(Self::Titanium),
            "abs_plastic" | "abs" | "plastic" => Some(Self::AbsPlastic),
            "glossy_acrylic" | "acrylic" => Some(Self::GlossyAcrylic),
            "carbon_fiber" | "carbon" => Some(Self::CarbonFiber),
            "cast_iron" | "iron" => Some(Self::CastIron),
            "clear_glass" | "glass" => Some(Self::ClearGlass),
            _ => None,
        }
    }

    pub const fn key(self) -> &'static str {
        match self {
            Self::Default => "default",
            Self::BrushedAluminum => "brushed_aluminum",
            Self::AnodizedBlue => "anodized_blue",
            Self::MachinedSteel => "machined_steel",
            Self::PolishedBrass => "polished_brass",
            Self::Copper => "copper",
            Self::Titanium => "titanium",
            Self::AbsPlastic => "abs_plastic",
            Self::GlossyAcrylic => "glossy_acrylic",
            Self::CarbonFiber => "carbon_fiber",
            Self::CastIron => "cast_iron",
            Self::ClearGlass => "clear_glass",
        }
    }

    pub const fn label(self) -> &'static str {
        match self {
            Self::Default => "Studio Satin",
            Self::BrushedAluminum => "Brushed Aluminum",
            Self::AnodizedBlue => "Anodized Cobalt",
            Self::MachinedSteel => "Machined Steel",
            Self::PolishedBrass => "Polished Brass",
            Self::Copper => "Satin Copper",
            Self::Titanium => "Bead Titanium",
            Self::AbsPlastic => "Matte ABS",
            Self::GlossyAcrylic => "Glossy Acrylic",
            Self::CarbonFiber => "Carbon Composite",
            Self::CastIron => "Cast Iron",
            Self::ClearGlass => "Optical Glass",
        }
    }

    /// Signature base albedo color for this material (`None` for `Default`, which uses body color).
    pub const fn default_rgb(self) -> Option<[f32; 3]> {
        match self {
            Self::Default => None,
            Self::BrushedAluminum => Some([0.78, 0.81, 0.85]),
            Self::AnodizedBlue => Some([0.24, 0.50, 0.86]),
            Self::MachinedSteel => Some([0.64, 0.67, 0.72]),
            Self::PolishedBrass => Some([0.88, 0.71, 0.34]),
            Self::Copper => Some([0.86, 0.48, 0.34]),
            Self::Titanium => Some([0.58, 0.60, 0.64]),
            Self::AbsPlastic => Some([0.34, 0.38, 0.44]),
            Self::GlossyAcrylic => Some([0.82, 0.20, 0.22]),
            Self::CarbonFiber => Some([0.16, 0.18, 0.22]),
            Self::CastIron => Some([0.28, 0.30, 0.33]),
            Self::ClearGlass => Some([0.76, 0.90, 0.96]),
        }
    }

    /// Swatch preview RGB color shown in UI chips.
    pub const fn swatch_rgb(self) -> [f32; 3] {
        match self.default_rgb() {
            Some(rgb) => rgb,
            None => [0.54, 0.62, 0.72],
        }
    }

    /// Physically-based Cook-Torrance GGX shading vector `[metallic, roughness, clearcoat, env_strength]`.
    pub const fn pbr_params(self) -> [f32; 4] {
        match self {
            Self::Default => [0.16, 0.42, 0.14, 0.70],
            Self::BrushedAluminum => [0.88, 0.28, 0.08, 1.05],
            Self::AnodizedBlue => [0.74, 0.32, 0.28, 1.00],
            Self::MachinedSteel => [0.92, 0.22, 0.12, 1.12],
            Self::PolishedBrass => [0.94, 0.17, 0.15, 1.18],
            Self::Copper => [0.92, 0.24, 0.10, 1.12],
            Self::Titanium => [0.80, 0.40, 0.06, 0.95],
            Self::AbsPlastic => [0.02, 0.62, 0.05, 0.45],
            Self::GlossyAcrylic => [0.04, 0.16, 0.88, 0.95],
            Self::CarbonFiber => [0.28, 0.32, 0.76, 0.92],
            Self::CastIron => [0.74, 0.58, 0.00, 0.68],
            Self::ClearGlass => [0.05, 0.07, 1.00, 1.25],
        }
    }

    /// Surface opacity (`< 1.0` triggers alpha-blended translucent glass rendering).
    pub const fn alpha(self) -> f32 {
        match self {
            Self::ClearGlass => 0.36,
            _ => 1.0,
        }
    }
}

pub(crate) const PALETTE: [[f32; 3]; 8] = [
    [0.54, 0.62, 0.72], // Cool titanium gray-blue
    [0.42, 0.68, 0.78], // Arctic cyan-steel
    [0.68, 0.58, 0.46], // Warm satin bronze
    [0.50, 0.68, 0.56], // Sage anodized alu
    [0.64, 0.52, 0.68], // Muted anodized violet
    [0.72, 0.66, 0.54], // Champagne clay
    [0.48, 0.58, 0.76], // Cobalt steel
    [0.66, 0.54, 0.52], // Rose titanium
];
