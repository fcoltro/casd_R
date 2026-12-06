/// Isotropic linear elastic engineering material in consistent SI units (`Pa`, `kg/m³`).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct IsotropicMaterial {
    pub name: &'static str,
    /// Young's modulus `E` in Pascals (`N/m²`).
    pub youngs_modulus_pa: f64,
    /// Poisson's ratio `ν` (`0.0 <= ν < 0.5`).
    pub poissons_ratio: f64,
    /// Mass density `ρ` in `kg/m³`.
    pub density_kg_m3: f64,
}

impl IsotropicMaterial {
    /// ASTM A36 / Structural Steel (`E = 200 GPa`, `ν = 0.30`, `ρ = 7850 kg/m³`).
    pub const STRUCTURAL_STEEL: Self = Self {
        name: "Structural Steel",
        youngs_modulus_pa: 200.0e9,
        poissons_ratio: 0.30,
        density_kg_m3: 7850.0,
    };

    /// Aluminum 6061-T6 (`E = 69 GPa`, `ν = 0.33`, `ρ = 2700 kg/m³`).
    pub const ALUMINUM_6061: Self = Self {
        name: "Aluminum 6061-T6",
        youngs_modulus_pa: 69.0e9,
        poissons_ratio: 0.33,
        density_kg_m3: 2700.0,
    };

    /// Titanium Ti-6Al-4V (`E = 114 GPa`, `ν = 0.34`, `ρ = 4430 kg/m³`).
    pub const TITANIUM_TI6AL4V: Self = Self {
        name: "Titanium Ti-6Al-4V",
        youngs_modulus_pa: 114.0e9,
        poissons_ratio: 0.34,
        density_kg_m3: 4430.0,
    };

    /// Builds the exact symmetric 6×6 3D isotropic elasticity constitutive matrix `D`
    /// mapping engineering strain `[ε_xx, ε_yy, ε_zz, γ_xy, γ_yz, γ_xz]` to Cauchy stress
    /// `[σ_xx, σ_yy, σ_zz, τ_xy, τ_yz, τ_xz]`.
    pub fn constitutive_matrix_6x6(&self) -> [[f64; 6]; 6] {
        let e = self.youngs_modulus_pa;
        let nu = self.poissons_ratio.clamp(0.0, 0.495);
        let c = e / ((1.0 + nu) * (1.0 - 2.0 * nu));
        let diag = c * (1.0 - nu);
        let off = c * nu;
        let shear = c * 0.5 * (1.0 - 2.0 * nu);
        [
            [diag, off, off, 0.0, 0.0, 0.0],
            [off, diag, off, 0.0, 0.0, 0.0],
            [off, off, diag, 0.0, 0.0, 0.0],
            [0.0, 0.0, 0.0, shear, 0.0, 0.0],
            [0.0, 0.0, 0.0, 0.0, shear, 0.0],
            [0.0, 0.0, 0.0, 0.0, 0.0, shear],
        ]
    }
}
