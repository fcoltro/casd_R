//! The values of the tools, and which tool is open.

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum CreateTool {
    CurveSpline,
    CurveCircle,
    CurveSlot,
    CurveLine,
    Box,
    Cylinder,
    Sphere,
    Loft,
    Sweep,
    Square,
    Network,
    Flat,
    SurfaceCurves,
    DivideSurface,
    ExtendSurface,
    RebuildSurface,
    Symmetry,
    Revolve,
    ClassA,
    Mirror,
    Array,
    Thicken,
    OffsetSurface,
    SurfaceFillet,
    FreeformBlend,
    TubeOffset,
    CornerBlend,
    EnergyPatch,
    Match,
    Smooth,
    TrimCurve,
    TrimSurface,
    ExtendCurve,
    RoundCurves,
    Evaluate,
}

impl CreateTool {
    /// Whether it is worth looking at the reflections on what the tool makes.
    pub(crate) fn shapes_surface(self) -> bool {
        self.picks_edges()
            || self.changes_surface()
            || matches!(
                self,
                Self::SurfaceFillet
                    | Self::CornerBlend
                    | Self::Loft
                    | Self::Sweep
                    | Self::Square
                    | Self::Network
                    | Self::Flat
                    | Self::OffsetSurface
            )
    }

    /// Whether the tool works on edges that are clicked one after the other.
    pub(crate) fn picks_edges(self) -> bool {
        matches!(self, Self::EnergyPatch | Self::Match | Self::FreeformBlend)
    }

    /// Whether the tool takes nothing but curves.
    pub(crate) fn picks_curves_only(self) -> bool {
        matches!(
            self,
            Self::Loft
                | Self::Sweep
                | Self::Square
                | Self::Network
                | Self::Flat
                | Self::Revolve
                | Self::ExtendCurve
                | Self::RoundCurves
        )
    }

    /// Whether the tool works on one object, so that a click on another one changes over to it.
    pub(crate) fn picks_one(self) -> bool {
        self.changes_surface()
            || matches!(
                self,
                Self::Revolve | Self::ExtendCurve | Self::Thicken | Self::OffsetSurface
            )
    }

    /// Whether an edge of a surface does as a curve for the tool.
    pub(crate) fn takes_edges_as_curves(self) -> bool {
        matches!(
            self,
            Self::Loft | Self::Sweep | Self::Square | Self::Network | Self::Flat
        )
    }

    /// Whether a click on a surface says where a line on it goes.
    pub(crate) fn takes_place(self) -> bool {
        matches!(self, Self::SurfaceCurves | Self::DivideSurface)
    }

    /// Whether the tool works on selected bodies, so that selecting one must not close it.
    pub fn picks_bodies(self) -> bool {
        matches!(
            self,
            Self::SurfaceFillet
                | Self::FreeformBlend
                | Self::TubeOffset
                | Self::CornerBlend
                | Self::EnergyPatch
                | Self::Match
                | Self::Smooth
                | Self::Evaluate
                | Self::Loft
                | Self::Sweep
                | Self::Square
                | Self::Network
                | Self::Flat
                | Self::SurfaceCurves
                | Self::DivideSurface
                | Self::ExtendSurface
                | Self::RebuildSurface
                | Self::Symmetry
                | Self::TrimSurface
                | Self::Mirror
                | Self::Array
                | Self::Thicken
                | Self::OffsetSurface
                | Self::Revolve
                | Self::ExtendCurve
                | Self::RoundCurves
        )
    }
}

/// Persistent parameter values for creation & operation tool forms in the Inspector.
#[derive(Debug, Clone)]
pub struct ToolParams {
    pub box_w: f64,
    pub box_d: f64,
    pub box_h: f64,
    pub pos_x: f64,
    pub pos_y: f64,
    pub pos_z: f64,
    pub cyl_r: f64,
    pub cyl_h: f64,
    pub sph_r: f64,
    pub curve_len: f64,
    pub curve_amp: f64,
    pub curve_r: f64,
    pub curve_w: f64,
    pub curve_subkind: String,
    pub curve_turns: f64,
    pub curve_sides: usize,
    pub curve_measure: String,
    pub curve_r2: f64,
    pub curve_widen: f64,
    pub curve_left: bool,
    pub rect_corner: f64,
    pub curve_closed: bool,
    /// Whether a spline runs "through" its points or has them as "control" points.
    pub curve_by: String,
    pub curve_degree: usize,
    /// Whether a four-sided patch is the one that bends the least.
    pub square_energy: bool,
    pub ca_crown_a: f64,
    pub ca_crown_b: f64,
    pub ca_cont: String,
    pub mirror_plane: String,
    pub array_radial: bool,
    pub array_count: usize,
    pub array_step: f64,
    /// The place of a line on a surface, as shares of its parameters, and where the line runs.
    pub line_at: [f64; 2],
    pub line_way: String,
    /// How a curve gets onto a surface.
    pub project_along: String,
    /// Whether curves from surfaces follow them.
    pub lines_live: bool,
    /// Whether a surface is "split", or gets more "points".
    pub divide_do: String,
    pub divide_apart: bool,
    pub thicken_val: f64,
    /// Where the thickness goes: to "both" sides, the "front" or the "back".
    pub thicken_side: String,
    pub thicken_keep: bool,
    pub offset_by: f64,
    /// Whether the surface itself stays too.
    pub offset_keep: bool,
    pub curve_array_count: usize,
    pub rect_w: f64,
    pub rect_h: f64,
    pub curve_sweep: f64,
    pub curve_pitch: f64,
    pub loft_solid: bool,
    pub ca_fair: bool,
    pub mirror_keep: bool,
    pub array_axis: String,
    pub array_deg: f64,
    pub array_dy: f64,
    pub array_dz: f64,
    pub rev_axis: String,
    pub rev_deg: f64,
    pub rev_at: [f64; 3],
    pub rev_ends: bool,
    pub ext_len: f64,
    pub loft_between: String,
    pub loft_around: bool,
    /// How smoothly a loft leaves the surfaces under its first and last curve, and how strongly.
    pub loft_ends: [String; 2],
    pub loft_pull: [f64; 2],
    /// How a sweep runs on from the surfaces at its path or first rail, its second rail and its
    /// profile: "free", "G1" or "G2".
    pub sweep_from: [String; 3],
    pub sweep_pull: [f64; 3],
    pub sweep_seat: String,
    pub sweep_turn: String,
    pub sweep_twist: f64,
    pub sweep_end: f64,
    pub sweep_gap: f64,
    pub sweep_solid: bool,
    pub ext_shape: String,
    pub ext_end: String,
    /// The surface of an object that a tool changes, counted from 1. 0 leaves it to the tool.
    pub face: usize,
    pub side: String,
    /// What a smoothing holds at the edges, across them and along them.
    pub smooth_hold: [String; 2],
    pub smooth_amount: f64,
    /// Whether the short "waves" go, or all "bends".
    pub smooth_what: String,
    /// How far points may move. 0 is any way.
    pub smooth_most: f64,
    pub smooth_points: bool,
    /// Rows around moved control points that go a part of the way.
    pub point_soft: usize,
    pub point_hold: usize,
    pub point_joined: bool,
    pub grow_len: f64,
    pub grow_shape: String,
    pub fit_deg: [usize; 2],
    pub fit_spans: [usize; 2],
    pub sym_cont: String,
    pub sym_reach: f64,
    pub sym_copy: bool,
    pub round_r: f64,
    pub round_section: String,
    pub round_join: bool,
    /// The curve under the cursor and where on it, from 0 to 1. What lies there is cut off.
    pub trim_at: Option<(u64, f64)>,
    /// The piece of a surface under the cursor.
    /// A place on the edge that was clicked, as shares of the parameters.
    pub edge_at: Option<[f64; 2]>,
    pub trim_piece: Option<crate::tools::trim_surface::TrimPiece>,
    pub trim_along: String,
    pub trim_keep: String,
    pub trim_live: bool,
    pub surf: crate::tools::surface::SurfaceToolParams,
}

impl Default for ToolParams {
    fn default() -> Self {
        Self {
            box_w: 3.0,
            box_d: 3.0,
            box_h: 2.0,
            pos_x: 0.0,
            pos_y: 0.0,
            pos_z: 0.0,
            cyl_r: 0.9,
            cyl_h: 3.2,
            sph_r: 1.8,
            curve_len: 4.6,
            curve_amp: 0.9,
            curve_r: 1.8,
            curve_w: 1.4,
            curve_subkind: "rect".into(),
            curve_turns: 2.0,
            curve_sides: 6,
            curve_measure: "corners".into(),
            curve_r2: 1.1,
            curve_widen: 0.0,
            curve_left: false,
            rect_corner: 0.0,
            curve_closed: false,
            curve_by: "through".into(),
            curve_degree: 3,
            square_energy: false,
            ca_crown_a: 0.4,
            ca_crown_b: -0.8,
            ca_cont: "G3".into(),
            mirror_plane: "yz".into(),
            array_radial: true,
            array_count: 6,
            array_step: 3.8,
            line_at: [0.5; 2],
            line_way: "u".into(),
            project_along: "auto".into(),
            lines_live: false,
            divide_do: "split".into(),
            divide_apart: true,
            thicken_val: 0.25,
            thicken_side: "both".into(),
            thicken_keep: false,
            offset_by: 0.5,
            offset_keep: true,
            curve_array_count: 5,
            rect_w: 3.6,
            rect_h: 2.4,
            curve_sweep: 120.0,
            curve_pitch: 1.2,
            loft_solid: false,
            ca_fair: true,
            mirror_keep: true,
            array_axis: "z".into(),
            array_deg: 360.0,
            array_dy: 0.0,
            array_dz: 0.0,
            rev_axis: "z".into(),
            rev_deg: 360.0,
            rev_at: [0.0; 3],
            rev_ends: true,
            ext_len: 1.0,
            loft_between: "smooth".into(),
            loft_around: false,
            loft_ends: ["free".into(), "free".into()],
            loft_pull: [1.0; 2],
            sweep_from: ["free".into(), "free".into(), "free".into()],
            sweep_pull: [1.0; 3],
            sweep_seat: "auto".into(),
            sweep_turn: "follow".into(),
            sweep_twist: 0.0,
            sweep_end: 1.0,
            sweep_gap: 1e-3,
            sweep_solid: false,
            ext_shape: "natural".into(),
            ext_end: "end".into(),
            face: 0,
            side: "auto".into(),
            smooth_hold: ["G1".into(), "G1".into()],
            smooth_amount: 0.5,
            smooth_what: "waves".into(),
            smooth_most: 0.0,
            smooth_points: false,
            point_soft: 0,
            point_hold: 0,
            point_joined: true,
            grow_len: 1.0,
            grow_shape: "natural".into(),
            fit_deg: [3; 2],
            fit_spans: [4; 2],
            sym_cont: "G2".into(),
            sym_reach: 1.0,
            sym_copy: true,
            round_r: 0.3,
            round_section: "arc".into(),
            round_join: true,
            trim_at: None,
            edge_at: None,
            trim_piece: None,
            trim_along: "auto".into(),
            trim_keep: "rest".into(),
            // New ones are. Steps that do not say so are not.
            trim_live: false,
            surf: Default::default(),
        }
    }
}
