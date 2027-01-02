//! Options of the tools that create and copy objects, and of those that change curves.
//!
//! The name of an option is also its name in the document command, so that the same list makes
//! the dialog, writes the command and reads it back from the history.

use eframe::egui::Key;
use kernel_math::DVec3;

use crate::app::options::{CreateTool, ToolParams};
use crate::app::state::StudioApp;
use crate::commands::lines::LINES;
use crate::commands::smooth::HOLDS;
use crate::document::json::{
    json_bool, json_f64, json_fields, json_find_val, json_str, json_vec2_array,
    target_ids_from_json,
};
use crate::objects::kind::BodyKind;
use crate::surfaces::trimming::WAYS;
use crate::tools::param::{Kind, Param, Spec};

/// What curves are taken from surfaces for.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum LineSource {
    /// One surface, for the lines on it.
    One,
    /// Surfaces that cross.
    Two,
    /// A curve that is put onto surfaces.
    Curve,
}

/// How something goes on beyond its end.
const SHAPES: &[&str] = &["natural", "line", "arc"];

const XYZ: &[&str] = &["x", "y", "z"];

const PLANES: &[&str] = &["yz", "xz", "xy"];

const CURVES: &[&str] = &[
    "line", "rect", "polygon", "arc", "ellipse", "helix", "polyline",
];

/// Limits of the measures of a curve.
const TINY: f64 = 1e-3;

const HUGE: f64 = 1e4;

const SIDES: &[&str] = &["auto", "u0", "u1", "v0", "v1"];

const GROWING_SIDES: &[&str] = &["u0", "u1", "v0", "v1", "all", "click"];

/// How a loft goes on from a surface.
pub(crate) const LEAVING: &[&str] = &["free", "G1", "G2"];

const LEVELS: &[&str] = &["RAW", "G0", "G1", "G2", "G3"];

/// Options that only exist in the dialog.
/// What becomes of the piece that is pointed at.
const KEEPS: &[&str] = &["rest", "piece", "both"];
const DIALOG_ONLY: [&str; 2] = ["place", "type"];

/// Where the value of an option is kept.
enum Slot<'a> {
    Number(&'a mut f64),
    Count(&'a mut usize),
    Switch(&'a mut bool),
    Word(&'a mut String, &'static [&'static str]),
}

impl Slot<'_> {
    fn get(&self) -> f64 {
        match self {
            Self::Number(v) => **v,
            Self::Count(v) => **v as f64,
            Self::Switch(v) => f64::from(u8::from(**v)),
            Self::Word(v, words) => words.iter().position(|w| *w == v.as_str()).unwrap_or(0) as f64,
        }
    }

    fn set(&mut self, v: f64) {
        match self {
            Self::Number(x) => **x = v,
            Self::Count(x) => **x = v.max(0.0) as usize,
            Self::Switch(x) => **x = v > 0.5,
            Self::Word(x, words) => **x = words[(v.max(0.0) as usize).min(words.len() - 1)].into(),
        }
    }
}

impl CreateTool {
    /// Whether the tool puts something new at a place that the user can choose.
    pub fn is_placed(self) -> bool {
        self.is_curve() || matches!(self, Self::Box | Self::Cylinder | Self::Sphere)
    }

    pub(crate) fn is_curve(self) -> bool {
        matches!(
            self,
            Self::CurveSpline | Self::CurveCircle | Self::CurveSlot | Self::CurveLine
        )
    }

    /// Whether the tool changes or copies bodies, so that it does nothing without one.
    pub fn needs_body(self) -> bool {
        matches!(
            self,
            Self::Mirror | Self::Array | Self::Thicken | Self::OffsetSurface | Self::SurfaceCurves
        ) || self.changes_surface()
            || self.changes_curves()
    }

    /// Whether the tool changes a surface of one object.
    pub(crate) fn changes_surface(self) -> bool {
        matches!(
            self,
            Self::ExtendSurface
                | Self::RebuildSurface
                | Self::Symmetry
                | Self::Smooth
                | Self::DivideSurface
        )
    }

    /// Whether the tool needs curves to work on.
    fn changes_curves(self) -> bool {
        matches!(
            self,
            Self::Revolve | Self::ExtendCurve | Self::RoundCurves | Self::Network | Self::Flat
        )
    }

    /// Whether the tool runs through the selected curves, or shows an example without them.
    pub(crate) fn uses_curves(self) -> bool {
        matches!(self, Self::Loft | Self::Sweep | Self::Square)
    }

    /// The tool that makes a command, if all of the command fits into its dialog.
    fn of(json: &str) -> Option<Self> {
        if json_find_val(json, "points").is_some() {
            return None;
        }
        Some(match json_str(json, "op", "").as_str() {
            "create_curve" => match json_str(json, "kind", "spline").as_str() {
                "spline" => Self::CurveSpline,
                "circle" => Self::CurveCircle,
                "slot" => Self::CurveSlot,
                kind if CURVES.contains(&kind) => Self::CurveLine,
                _ => return None,
            },
            "create_box" => Self::Box,
            "create_cylinder" => Self::Cylinder,
            "create_sphere" => Self::Sphere,
            "loft" => Self::Loft,
            "sweep" => Self::Sweep,
            "square_patch" => Self::Square,
            "network_surface" => Self::Network,
            "flat_surface" => Self::Flat,
            "surface_curves" => Self::SurfaceCurves,
            "divide_surface" => Self::DivideSurface,
            "extend_surface" => Self::ExtendSurface,
            "rebuild_surface" => Self::RebuildSurface,
            "align_symmetry" => Self::Symmetry,
            "smooth" => Self::Smooth,
            "trim_surface" => Self::TrimSurface,
            "revolve_curve" => Self::Revolve,
            "extend_curve" => Self::ExtendCurve,
            "round_curves" => Self::RoundCurves,
            "create_class_a" => Self::ClassA,
            "mirror" if PLANES.contains(&json_str(json, "plane", "yz").as_str()) => Self::Mirror,
            "array_linear" | "array_radial" => Self::Array,
            "thicken" => Self::Thicken,
            "offset_surface" => Self::OffsetSurface,
            _ => return None,
        })
    }
}

/// The creation tool that made a command.
pub fn create_tool(json: &str) -> Option<CreateTool> {
    CreateTool::of(json)
}

impl ToolParams {
    fn slot(&mut self, tool: CreateTool, id: &str) -> Option<Slot<'_>> {
        use CreateTool as T;
        use Slot::{Count, Number, Switch, Word};
        Some(match (tool, id) {
            (_, "x") => Number(&mut self.pos_x),
            (_, "y") => Number(&mut self.pos_y),
            (_, "z") => Number(&mut self.pos_z),
            (T::CurveSpline | T::CurveSlot | T::CurveLine, "len") => Number(&mut self.curve_len),
            (T::CurveSpline, "amp") => Number(&mut self.curve_amp),
            (T::CurveCircle | T::CurveLine, "r") => Number(&mut self.curve_r),
            (T::CurveSlot, "w") => Number(&mut self.curve_w),
            (T::CurveLine, "kind") => Word(&mut self.curve_subkind, CURVES),
            (T::CurveLine, "w") => Number(&mut self.rect_w),
            (T::CurveLine, "h") => Number(&mut self.rect_h),
            (T::CurveLine, "sweep_deg") => Number(&mut self.curve_sweep),
            (T::CurveLine, "pitch") => Number(&mut self.curve_pitch),
            (T::CurveLine, "turns") => Number(&mut self.curve_turns),
            (T::CurveLine, "widen") => Number(&mut self.curve_widen),
            (T::CurveLine, "left") => Switch(&mut self.curve_left),
            (T::CurveLine, "sides") => Count(&mut self.curve_sides),
            (T::CurveLine, "measure") => Word(&mut self.curve_measure, &["corners", "sides"]),
            (T::CurveLine | T::CurveSpline, "closed") => Switch(&mut self.curve_closed),
            (T::CurveSpline, "by") => Word(&mut self.curve_by, &["through", "control"]),
            (T::CurveSpline, "degree") => Count(&mut self.curve_degree),
            (T::CurveLine, "r2") => Number(&mut self.curve_r2),
            (T::CurveLine, "corner") => Number(&mut self.rect_corner),
            (T::Box, "w") => Number(&mut self.box_w),
            (T::Box, "d") => Number(&mut self.box_d),
            (T::Box, "h") => Number(&mut self.box_h),
            (T::Cylinder, "r") => Number(&mut self.cyl_r),
            (T::Cylinder, "h") => Number(&mut self.cyl_h),
            (T::Sphere, "r") => Number(&mut self.sph_r),
            (T::Loft, "between") => Word(&mut self.loft_between, &["smooth", "straight"]),
            (T::Loft, "around") => Switch(&mut self.loft_around),
            (T::Loft, "start") => Word(&mut self.loft_ends[0], LEAVING),
            (T::Loft, "end") => Word(&mut self.loft_ends[1], LEAVING),
            (T::Loft, "start_pull") => Number(&mut self.loft_pull[0]),
            (T::Loft, "end_pull") => Number(&mut self.loft_pull[1]),
            (T::Loft, "solid") => Switch(&mut self.loft_solid),
            (T::Sweep, "rail_1") => Word(&mut self.sweep_from[0], LEAVING),
            (T::Sweep, "rail_2") => Word(&mut self.sweep_from[1], LEAVING),
            (T::Sweep, "profile") => Word(&mut self.sweep_from[2], LEAVING),
            (T::Sweep, "rail_1_pull") => Number(&mut self.sweep_pull[0]),
            (T::Sweep, "rail_2_pull") => Number(&mut self.sweep_pull[1]),
            (T::Sweep, "profile_pull") => Number(&mut self.sweep_pull[2]),
            (T::Sweep, "seat") => Word(&mut self.sweep_seat, &["auto", "drawn", "path"]),
            (T::Sweep, "turn") => Word(&mut self.sweep_turn, &["follow", "upright", "parallel"]),
            (T::Sweep, "twist") => Number(&mut self.sweep_twist),
            (T::Sweep, "end_size") => Number(&mut self.sweep_end),
            (T::Sweep, "tolerance") => Number(&mut self.sweep_gap),
            (T::Sweep, "solid") => Switch(&mut self.sweep_solid),
            (T::Square, "energy") => Switch(&mut self.square_energy),
            (
                T::ExtendSurface
                | T::RebuildSurface
                | T::Symmetry
                | T::Smooth
                | T::SurfaceCurves
                | T::DivideSurface,
                "face",
            ) => Count(&mut self.face),
            (T::SurfaceCurves | T::DivideSurface, "way") => Word(&mut self.line_way, LINES),
            (T::SurfaceCurves | T::DivideSurface, "at_u") => Number(&mut self.line_at[0]),
            (T::SurfaceCurves | T::DivideSurface, "at_v") => Number(&mut self.line_at[1]),
            (T::SurfaceCurves, "along") => Word(&mut self.project_along, WAYS),
            (T::SurfaceCurves, "live") => Switch(&mut self.lines_live),
            (T::DivideSurface, "do") => Word(&mut self.divide_do, &["split", "points"]),
            (T::DivideSurface, "apart") => Switch(&mut self.divide_apart),
            (T::ExtendSurface, "edge") => Word(&mut self.side, GROWING_SIDES),
            (T::ExtendSurface, "length") => Number(&mut self.grow_len),
            (T::ExtendSurface, "shape") => Word(&mut self.grow_shape, SHAPES),
            (T::RebuildSurface, "deg_u") => Count(&mut self.fit_deg[0]),
            (T::RebuildSurface, "deg_v") => Count(&mut self.fit_deg[1]),
            (T::RebuildSurface, "spans_u") => Count(&mut self.fit_spans[0]),
            (T::RebuildSurface, "spans_v") => Count(&mut self.fit_spans[1]),
            (T::Symmetry, "edge") => Word(&mut self.side, SIDES),
            (T::Symmetry, "plane") => Word(&mut self.mirror_plane, PLANES),
            (T::Symmetry, "continuity") => Word(&mut self.sym_cont, &LEVELS[1..]),
            (T::Symmetry, "reach") => Number(&mut self.sym_reach),
            (T::Symmetry, "copy") => Switch(&mut self.sym_copy),
            (T::Smooth, "what") => Word(&mut self.smooth_what, &["waves", "bends"]),
            (T::Smooth, "amount") => Number(&mut self.smooth_amount),
            (T::Smooth, "most") => Number(&mut self.smooth_most),
            (T::Smooth, "hold_u") => Word(&mut self.smooth_hold[0], HOLDS),
            (T::Smooth, "hold_v") => Word(&mut self.smooth_hold[1], HOLDS),
            (T::Smooth, "add_points") => Switch(&mut self.smooth_points),
            (T::TrimSurface, "keep") => Word(&mut self.trim_keep, KEEPS),
            (T::TrimSurface, "live") => Switch(&mut self.trim_live),
            (T::TrimSurface, "along") => Word(&mut self.trim_along, WAYS),
            (T::ClassA, "crown_a") => Number(&mut self.ca_crown_a),
            (T::ClassA, "crown_b") => Number(&mut self.ca_crown_b),
            (T::ClassA, "continuity") => Word(&mut self.ca_cont, LEVELS),
            (T::ClassA, "fair") => Switch(&mut self.ca_fair),
            (T::Mirror, "plane") => Word(&mut self.mirror_plane, PLANES),
            (T::Mirror, "keep_original") => Switch(&mut self.mirror_keep),
            (T::Array, "count") => Count(&mut self.array_count),
            (T::Array, "total_deg") => Number(&mut self.array_deg),
            (T::Array, "axis") => Word(&mut self.array_axis, XYZ),
            (T::Array, "dx") => Number(&mut self.array_step),
            (T::Array, "dy") => Number(&mut self.array_dy),
            (T::Array, "dz") => Number(&mut self.array_dz),
            (T::Thicken, "thickness") => Number(&mut self.thicken_val),
            (T::Thicken, "side") => Word(&mut self.thicken_side, &["both", "front", "back"]),
            (T::Thicken, "keep") => Switch(&mut self.thicken_keep),
            (T::OffsetSurface, "distance") => Number(&mut self.offset_by),
            (T::OffsetSurface, "keep") => Switch(&mut self.offset_keep),
            (T::Revolve, "axis") => Word(&mut self.rev_axis, XYZ),
            (T::Revolve, "angle_deg") => Number(&mut self.rev_deg),
            (T::Revolve, "solid") => Switch(&mut self.rev_ends),
            (T::Revolve, "px") => Number(&mut self.rev_at[0]),
            (T::Revolve, "py") => Number(&mut self.rev_at[1]),
            (T::Revolve, "pz") => Number(&mut self.rev_at[2]),
            (T::ExtendCurve, "length") => Number(&mut self.ext_len),
            (T::ExtendCurve, "shape") => Word(&mut self.ext_shape, SHAPES),
            (T::ExtendCurve, "end") => Word(&mut self.ext_end, &["end", "start", "both"]),
            (T::RoundCurves, "radius") => Number(&mut self.round_r),
            (T::RoundCurves, "section") => Word(&mut self.round_section, &["arc", "g2"]),
            (T::RoundCurves, "join") => Switch(&mut self.round_join),
            _ => return None,
        })
    }
}

impl StudioApp {
    pub(crate) fn pos(&self) -> DVec3 {
        DVec3::new(self.params.pos_x, self.params.pos_y, self.params.pos_z)
    }

    pub(crate) fn set_pos(&mut self, tool: Option<CreateTool>, p: DVec3) {
        // A sphere lies on the point instead of going through it.
        let up = if tool == Some(CreateTool::Sphere) {
            self.params.sph_r
        } else {
            0.0
        };
        (self.params.pos_x, self.params.pos_y, self.params.pos_z) = (p.x, p.y, p.z + up);
    }

    /// Bodies of the step that is changed, or else the selected ones that `tool` can use.
    pub fn create_ids(&self, tool: CreateTool) -> Vec<u64> {
        if let Some(json) = self.changed_json() {
            return target_ids_from_json(&json);
        }
        match tool {
            CreateTool::TrimSurface => {
                let piece = self.params.trim_piece.iter();
                piece
                    .flat_map(|p| [p.id].into_iter().chain(p.by.clone()))
                    .collect()
            }
            CreateTool::Thicken | CreateTool::OffsetSurface => {
                self.selected_ids.first().copied().into_iter().collect()
            }
            _ if tool.changes_surface() => self.selected_ids.first().copied().into_iter().collect(),
            CreateTool::Revolve | CreateTool::ExtendCurve => {
                self.selected_curve_ids().into_iter().take(1).collect()
            }
            CreateTool::RoundCurves => self.selected_curve_ids().into_iter().take(2).collect(),
            _ if tool.uses_curves() || matches!(tool, CreateTool::Network | CreateTool::Flat) => {
                self.selected_curve_ids()
            }
            _ if tool.needs_body() => self.selected_ids.clone(),
            _ => Vec::new(),
        }
    }

    fn line_source(&self) -> LineSource {
        let ids = self.create_ids(CreateTool::SurfaceCurves);
        let is_curve = |id: &&u64| {
            let kind = self.doc.body(**id).map(|b| &b.kind);
            matches!(kind, Some(BodyKind::Curve3D { .. }))
        };
        let curves = ids.iter().filter(is_curve).count();
        match (curves, ids.len() - curves) {
            (1.., 1..) => LineSource::Curve,
            (0, 2..) => LineSource::Two,
            _ => LineSource::One,
        }
    }

    /// The options for the lines through a place on a surface.
    fn line_params(
        &self,
        p: &impl Fn(&'static str, &'static str, Key, Kind) -> Param,
        faces: usize,
    ) -> Vec<Param> {
        let way = self.params.line_way.as_str();
        let share = |id, label, key| {
            p(id, label, key, Kind::Number)
                .range(0.0, 1.0)
                .quick(&[0.25, 0.5, 0.75])
                .help("Or click the place on the surface")
        };
        let mut params = vec![p(
            "way",
            "Line",
            Key::W,
            Kind::Choice(&["Along U", "Along V", "Both"]),
        )];
        if way != "v" {
            params.push(share("at_v", "Place in V", Key::V));
        }
        if way != "u" {
            params.push(share("at_u", "Place in U", Key::U));
        }
        if faces > 1 {
            params.push(p("face", "Surface", Key::F, Kind::Count).range(1.0, faces as f64));
        }
        params
    }

    /// The dialog of a creation tool.
    pub fn create_spec(&self, tool: CreateTool) -> Option<Spec> {
        use CreateTool as T;
        use Kind::{Angle, Choice, Count, Length, Number, Toggle};
        // Reading a value goes through the same place as writing it.
        let values = std::cell::RefCell::new(self.params.clone());
        let p = |id: &'static str, label, key, kind| {
            let value = values.borrow_mut().slot(tool, id).map_or(0.0, |s| s.get());
            Param::new(id, label, key, kind, value)
        };
        let len = |id, label, key, min, max| p(id, label, key, Length).range(min, max);
        let now = &self.params;
        let curve_hint = if self.cplane.is_some() {
            "Drawn on the construction plane."
        } else {
            "Drawn flat on the floor."
        };
        let by_points = self.is_by_points();
        // How many surfaces the object has that the tool changes one of.
        let faces = if tool.changes_surface() || tool == T::SurfaceCurves {
            let id = self.create_ids(tool).first().copied();
            let body = self.doc.bodies.iter().find(|b| Some(b.id) == id);
            body.map_or(0, |b| b.kind.faces().len())
        } else {
            0
        };
        let (name, title, hint, apply, mut params) = match tool {
            T::CurveSpline if by_points => {
                let mut params = vec![
                    p("by", "Points", Key::B, Choice(&["On the curve", "Control"])),
                    p("closed", "Closed", Key::C, Toggle),
                ];
                if now.curve_by == "control" {
                    params.push(
                        p("degree", "Degree", Key::D, Count)
                            .range(1.0, 9.0)
                            .quick(&[2.0, 3.0, 5.0]),
                    );
                }
                ("spline", "Spline", curve_hint, "Create Spline", params)
            }
            T::CurveSpline => (
                "spline",
                "Spline",
                curve_hint,
                "Create Spline",
                vec![
                    len("len", "Length", Key::L, TINY, HUGE).quick(&[2.0, 4.0, 6.0, 10.0]),
                    len("amp", "Wave", Key::A, 0.0, 6.0).quick(&[0.0, 0.5, 1.0, 2.0]),
                ],
            ),
            T::CurveCircle => (
                "circle",
                "Circle",
                curve_hint,
                "Create Circle",
                vec![len("r", "Radius", Key::R, TINY, HUGE).quick(&[0.5, 1.0, 2.0, 5.0])],
            ),
            T::CurveSlot => (
                "slot",
                "Slot",
                curve_hint,
                "Create Slot",
                vec![
                    len("len", "Length", Key::L, TINY, HUGE).quick(&[2.0, 4.0, 6.0, 10.0]),
                    len(
                        "w",
                        "Width",
                        Key::W,
                        TINY,
                        (now.curve_len * 0.999).max(TINY),
                    ),
                ],
            ),
            T::CurveLine => {
                let kind = p(
                    "kind",
                    "Shape",
                    Key::T,
                    Choice(&[
                        "Line",
                        "Rectangle",
                        "Polygon",
                        "Arc",
                        "Ellipse",
                        "Helix",
                        "Polyline",
                    ]),
                );
                let mut params = match now.curve_subkind.as_str() {
                    "arc" => vec![
                        len("r", "Radius", Key::R, TINY, HUGE).quick(&[0.5, 1.0, 2.0, 5.0]),
                        p("sweep_deg", "Angle", Key::A, Angle)
                            .range(0.1, 359.9)
                            .quick(&[45.0, 90.0, 180.0, 270.0]),
                    ],
                    "helix" => vec![
                        len("r", "Radius", Key::R, TINY, HUGE).quick(&[0.5, 1.0, 2.0, 5.0]),
                        len("pitch", "Rise", Key::I, TINY, HUGE)
                            .quick(&[0.5, 1.0, 2.0])
                            .help("Height of one turn"),
                        p("turns", "Turns", Key::N, Number)
                            .range(0.05, 200.0)
                            .quick(&[1.0, 2.0, 4.0, 10.0]),
                        len("widen", "Widen", Key::W, TINY - now.curve_r, HUGE)
                            .quick(&[0.0])
                            .help("How much the radius grows from start to end"),
                        p("left", "Left-handed", Key::L, Toggle),
                    ],
                    "polygon" => vec![
                        p("sides", "Sides", Key::N, Count)
                            .range(3.0, 64.0)
                            .quick(&[3.0, 5.0, 6.0, 8.0]),
                        len("r", "Radius", Key::R, TINY, HUGE).quick(&[0.5, 1.0, 2.0, 5.0]),
                        p(
                            "measure",
                            "Radius to",
                            Key::M,
                            Choice(&["Corners", "Sides"]),
                        ),
                    ],
                    "ellipse" => vec![
                        len("r", "Radius", Key::R, TINY, HUGE).quick(&[0.5, 1.0, 2.0, 5.0]),
                        len("r2", "Other radius", Key::O, TINY, HUGE).quick(&[0.5, 1.0, 2.0, 5.0]),
                    ],
                    "line" | "polyline" if by_points => {
                        let mut params = Vec::new();
                        if self.changed_json().is_none() {
                            params.push(
                                len("len", "Length", Key::L, TINY, HUGE)
                                    .quick(&[1.0, 2.0, 5.0, 10.0]),
                            );
                        }
                        if now.curve_subkind == "polyline" {
                            params.push(p("closed", "Closed", Key::C, Toggle));
                        }
                        params
                    }
                    "line" => {
                        vec![len("len", "Length", Key::L, TINY, HUGE).quick(&[1.0, 2.0, 5.0, 10.0])]
                    }
                    _ => vec![
                        len("w", "Width", Key::W, TINY, HUGE).quick(&[1.0, 2.0, 4.0, 10.0]),
                        len("h", "Height", Key::H, TINY, HUGE).quick(&[1.0, 2.0, 4.0, 10.0]),
                        len(
                            "corner",
                            "Round corners",
                            Key::C,
                            0.0,
                            0.5 * now.rect_w.min(now.rect_h),
                        )
                        .quick(&[0.0]),
                    ],
                };
                params.insert(0, kind);
                ("curve", "Curve", curve_hint, "Create Curve", params)
            }
            T::Box => (
                "box",
                "Box",
                "Drag the yellow dots to change its size.",
                "Create Box",
                vec![
                    len("w", "Width", Key::W, 0.2, 30.0).quick(&[1.0, 2.0, 4.0, 10.0]),
                    len("d", "Depth", Key::D, 0.2, 30.0).quick(&[1.0, 2.0, 4.0, 10.0]),
                    len("h", "Height", Key::H, 0.2, 30.0).quick(&[1.0, 2.0, 4.0, 10.0]),
                ],
            ),
            T::Cylinder => (
                "cylinder",
                "Cylinder",
                "Drag the yellow dots to change its size.",
                "Create Cylinder",
                vec![
                    len("r", "Radius", Key::R, 0.15, 15.0).quick(&[0.25, 0.5, 1.0, 2.0]),
                    len("h", "Height", Key::H, 0.2, 30.0).quick(&[1.0, 2.0, 4.0, 10.0]),
                ],
            ),
            T::Sphere => (
                "sphere",
                "Sphere",
                "The position is that of its middle.",
                "Create Sphere",
                vec![len("r", "Radius", Key::R, 0.2, 15.0).quick(&[0.5, 1.0, 2.0, 5.0])],
            ),
            T::Loft => {
                let free = now.loft_ends == ["free", "free"];
                let plain = now.loft_between == "smooth" && !now.loft_around;
                let mut params = Vec::new();
                if free {
                    params.push(
                        p("between", "Between", Key::B, Choice(&["Smooth", "Straight"]))
                            .help("Straight goes the shortest way from each curve to the next"),
                    );
                }
                if plain {
                    for (k, [id, label, pull, strength], key, more) in [
                        (0, ["start", "First curve", "start_pull", "Pull"], Key::F, Key::P),
                        (1, ["end", "Last curve", "end_pull", "Pull"], Key::L, Key::O),
                    ] {
                        params.push(p(id, label, key, Choice(&["Free", "G1", "G2"])).help(
                            "Runs on smoothly from the surface that this curve lies on, as from \
                             an edge. G2 also bends like it there",
                        ));
                        if now.loft_ends[k] != "free" {
                            params.push(
                                p(pull, strength, more, Number)
                                    .range(0.1, 5.0)
                                    .quick(&[0.5, 1.0, 1.5, 2.0])
                                    .help("How far it goes that way before it turns"),
                            );
                        }
                    }
                }
                if free {
                    params.push(
                        p("around", "Back to first", Key::R, Toggle).help(
                            "Goes on from the last curve to the first, for three or more",
                        ),
                    );
                    params.push(
                        p("solid", "Close ends", Key::E, Toggle).help("Closed curves only"),
                    );
                }
                (
                    "loft",
                    "Loft",
                    "Click two or more curves or surface edges in order. Without them it shows an example.",
                    "Create Loft",
                    params,
                )
            }
            T::Sweep => {
                let gap = len("tolerance", "Gap allowed", Key::G, 1e-6, 0.1)
                    .help("A larger one needs fewer control points along the path");
                // Between two rails the profile has no choice.
                let two = self.create_ids(tool).len() > 2;
                let mut params = Vec::new();
                for (k, id, label, key, pull, more) in [
                    (0, "rail_1", "At rail 1", Key::A, "rail_1_pull", Key::Q),
                    (1, "rail_2", "At rail 2", Key::B, "rail_2_pull", Key::W),
                    (2, "profile", "At profile", Key::F, "profile_pull", Key::R),
                ] {
                    if k == 1 && !two {
                        continue;
                    }
                    let label = if k == 0 && !two { "At path" } else { label };
                    params.push(p(id, label, key, Choice(&["Free", "G1", "G2"])).help(
                        "Runs on smoothly from the surface that this curve lies on, as from an \
                         edge. G2 also bends like it there",
                    ));
                    if now.sweep_from[k] != "free" {
                        params.push(
                            p(pull, "Pull", more, Number)
                                .range(0.1, 5.0)
                                .quick(&[0.5, 1.0, 1.5, 2.0])
                                .help("How far it goes that way before it turns"),
                        );
                    }
                }
                let smooth = now.sweep_from.iter().any(|f| f != "free");
                params.extend(if two {
                    vec![gap]
                } else {
                    let mut more = vec![
                        p("twist", "Twist", Key::D, Angle)
                            .range(-3600.0, 3600.0)
                            .quick(&[0.0, 90.0, 180.0, 360.0])
                            .help("How far it turns around the path by the other end"),
                        p("end_size", "End size", Key::S, Number)
                            .range(0.01, 10.0)
                            .quick(&[0.25, 0.5, 1.0, 2.0])
                            .help("The size at the other end, 1 is that of the profile"),
                        p("seat", "Profile", Key::P, Choice(&["Auto", "As drawn", "On path"]))
                            .help(
                                "Stays where it was drawn, or goes with its middle to the start of \
                                 the path. Auto leaves it if it lies across the path",
                            ),
                        p(
                            "turn",
                            "Turning",
                            Key::T,
                            Choice(&["Follow", "Upright", "Parallel"]),
                        )
                        .help(
                            "Follow turns with the path, Upright as well but keeps its top up, \
                             Parallel does not turn",
                        ),
                        gap,
                    ];
                    if !smooth {
                        more.push(
                            p("solid", "Close ends", Key::E, Toggle).help("Closed profiles only"),
                        );
                    }
                    more
                });
                (
                    "sweep",
                    "Sweep",
                    "Click the path and then the profile, or two rails and then the profile. Surface edges do as well. Without them it shows an example.",
                    "Create Sweep",
                    params,
                )
            }
            T::Square => (
                "square",
                "Four-Sided Patch",
                "Click the four curves around it. Without them it shows an example.",
                "Create Patch",
                vec![
                    p("energy", "Least bending", Key::E, Toggle)
                        .help("The smoothest surface inside, instead of an even mix of the curves"),
                ],
            ),
            T::Revolve => {
                let at = |id, label, key| len(id, label, key, -HUGE, HUGE);
                let params = vec![
                    p("angle_deg", "Angle", Key::D, Angle)
                        .range(-360.0, 360.0)
                        .quick(&[90.0, 180.0, 270.0, 360.0]),
                    p("axis", "Axis", Key::A, Choice(&["X", "Y", "Z"])),
                    p("solid", "Close ends", Key::E, Toggle)
                        .help("Closed curves only, if it does not go all around"),
                    at("px", "Through X", Key::X),
                    at("py", "Through Y", Key::Y),
                    at("pz", "Through Z", Key::Z),
                ];
                (
                    "revolve",
                    "Revolve",
                    "Click a curve. It turns around the axis.",
                    "Revolve",
                    params,
                )
            }
            T::Network => (
                "network",
                "Curve Network",
                "Click curves that run in two directions and cross each other, in any order.",
                "Create Surface",
                vec![],
            ),
            T::ExtendSurface => {
                let mut params = vec![
                    len("length", "Length", Key::D, TINY, HUGE).quick(&[0.5, 1.0, 2.0, 5.0]),
                    p(
                        "shape",
                        "Shape",
                        Key::S,
                        Choice(&["Natural", "Line", "Arc"]),
                    )
                    .help("How it goes on"),
                    p(
                        "edge",
                        "Edge",
                        Key::E,
                        Choice(&["U start", "U end", "V start", "V end", "All", "Clicked"]),
                    )
                    .help("Or click any edge in the view, also one that a trim has cut"),
                ];
                if faces > 1 {
                    params.push(p("face", "Surface", Key::F, Count).range(1.0, faces as f64));
                }
                (
                    "extend_surface",
                    "Extend Surface",
                    "Click the edge where the surface goes on.",
                    "Extend",
                    params,
                )
            }
            T::Flat => (
                "flat_surface",
                "Flat Surface",
                "Click closed curves that lie flat, or curves that close together. Those inside of others are holes.",
                "Create Surface",
                vec![],
            ),
            T::SurfaceCurves => {
                let mut params = match self.line_source() {
                    LineSource::Curve => vec![
                        p("along", "Moved along", Key::D, Choice(&["Auto", "Nearest", "X", "Y", "Z"]))
                            .help("The way of the curve onto the surface"),
                    ],
                    LineSource::Two => vec![],
                    LineSource::One => self.line_params(&p, faces),
                };
                params.push(
                    p("live", "Keep linked", Key::L, Toggle)
                        .help("The curves follow when the surface is changed later"),
                );
                (
                    "surface_curves",
                    "Curves from Surfaces",
                    "Click a place on a surface for its lines, a second surface for where the two cross, or a curve to put it onto the surface.",
                    "Create Curves",
                    params,
                )
            }
            T::DivideSurface => {
                let splits = now.divide_do == "split";
                let mut params = vec![
                    p("do", "Result", Key::R, Choice(&["Split", "More points"]))
                        .help("More points leaves the shape as it is"),
                ];
                params.extend(self.line_params(&p, faces));
                if splits && faces < 2 {
                    params.push(
                        p("apart", "Own objects", Key::O, Toggle)
                            .help("Each piece becomes an object of its own"),
                    );
                }
                (
                    "divide_surface",
                    "Split Surface",
                    "Click the place on a surface where the line goes through.",
                    if splits { "Split" } else { "Add Points" },
                    params,
                )
            }
            T::RebuildSurface => {
                let degree = |id, label, key| p(id, label, key, Count).range(1.0, 9.0);
                let spans = |id, label, key| p(id, label, key, Count).range(1.0, 64.0);
                let mut params = vec![
                    spans("spans_u", "Spans U", Key::U).quick(&[1.0, 2.0, 4.0, 8.0]),
                    spans("spans_v", "Spans V", Key::V).quick(&[1.0, 2.0, 4.0, 8.0]),
                    degree("deg_u", "Degree U", Key::D).quick(&[3.0, 5.0, 7.0]),
                    degree("deg_v", "Degree V", Key::E).quick(&[3.0, 5.0, 7.0]),
                ];
                if faces > 1 {
                    params.push(
                        p("face", "Surface", Key::F, Count)
                            .range(0.0, faces as f64)
                            .help("0 is all of them"),
                    );
                }
                (
                    "rebuild_surface",
                    "Rebuild Surface",
                    "Gives a surface new, evenly spread control points. Trims stay.",
                    "Rebuild",
                    params,
                )
            }
            T::Symmetry => {
                let mut params = vec![
                    p("plane", "Plane", Key::P, Choice(&["YZ", "XZ", "XY"]))
                        .help("Through the origin"),
                    p(
                        "continuity",
                        "Continuity",
                        Key::C,
                        Choice(&["G0", "G1", "G2", "G3"]),
                    ),
                    p(
                        "edge",
                        "Edge",
                        Key::E,
                        Choice(&["Nearest", "U start", "U end", "V start", "V end"]),
                    )
                    .help("Or click it in the view"),
                    p("reach", "Reach", Key::R, Number)
                        .range(0.0, 1.0)
                        .help("How far the change runs into the surface"),
                    p("copy", "Other half", Key::K, Toggle).help("Also makes the mirror image"),
                ];
                if faces > 1 {
                    params.push(
                        p("face", "Surface", Key::F, Count)
                            .range(0.0, faces as f64)
                            .help("0 is the nearest"),
                    );
                }
                (
                    "symmetry",
                    "Symmetry",
                    "Puts an edge on a plane, so that the surface runs smoothly into its mirror image.",
                    "Align",
                    params,
                )
            }
            T::Smooth => {
                let hold = |id, label, key| p(id, label, key, Choice(HOLDS));
                let mut params = vec![
                    p("amount", "Amount", Key::D, Number)
                        .range(0.0, 1.0)
                        .quick(&[0.25, 0.5, 0.75, 1.0])
                        .help(if now.smooth_what == "waves" {
                            "Waves shorter than this part of the whole go"
                        } else {
                            "1 bends as little as possible"
                        }),
                    p("what", "Take out", Key::W, Choice(&["Waves", "All bends"]))
                        .help("Waves leaves the large shape as it is"),
                    len("most", "Move at most", Key::M, 0.0, HUGE)
                        .quick(&[0.0, 0.01, 0.1, 0.5])
                        .zero("No limit")
                        .help("No control point goes further than this"),
                ];
                if faces == 0 {
                    params.push(
                        hold("hold_u", "Hold ends", Key::E).help("What stays as it is at both ends"),
                    );
                } else {
                    params.extend([
                        hold("hold_u", "Hold U edges", Key::U)
                            .help("What stays as it is at the start and end of U"),
                        hold("hold_v", "Hold V edges", Key::V)
                            .help("What stays as it is at the start and end of V"),
                    ]);
                }
                params.push(
                    p("add_points", "Add points", Key::P, Toggle)
                        .help("Gives it more control points if all of them are held"),
                );
                if faces > 1 {
                    params.push(
                        p("face", "Surface", Key::F, Count)
                            .range(0.0, faces as f64)
                            .zero("All"),
                    );
                }
                (
                    "smooth",
                    "Smooth",
                    "Select a surface or a curve. It loses its waves, and its edges stay as you say.",
                    "Smooth",
                    params,
                )
            }
            T::TrimCurve => (
                "trim",
                "Trim",
                "Point at the piece to cut off and click. Curves that cross it are the limits.",
                "Trim",
                vec![],
            ),
            T::TrimSurface => (
                "trim_surface",
                "Trim Surface",
                "Point at a piece and click. What you select first cuts it, or else everything that meets the surface.",
                "Trim",
                vec![
                    p("keep", "Piece", Key::K, Choice(&["Cut off", "Keep", "Split"]))
                        .help("What becomes of the piece you click"),
                    p(
                        "along",
                        "Curves",
                        Key::C,
                        Choice(&["Auto", "Nearest", "X", "Y", "Z"]),
                    )
                    .help("How curves get onto the surface. Auto: flat ones straight, others to the nearest points"),
                    p("live", "Keep linked", Key::L, Toggle)
                        .help("Follows what cuts it when that moves later. Off keeps it as it is"),
                ],
            ),
            T::ExtendCurve => (
                "extend",
                "Extend",
                "Select an open curve.",
                "Extend",
                vec![
                    len("length", "Length", Key::D, TINY, HUGE).quick(&[0.5, 1.0, 2.0, 5.0]),
                    p(
                        "shape",
                        "Shape",
                        Key::S,
                        Choice(&["Natural", "Line", "Arc"]),
                    )
                    .help("How it goes on"),
                    p("end", "At", Key::E, Choice(&["End", "Start", "Both"])),
                ],
            ),
            T::RoundCurves => {
                let mut params = vec![
                    len("radius", "Radius", Key::R, TINY, HUGE).quick(&[0.1, 0.25, 0.5, 1.0]),
                    p("section", "Shape", Key::S, Choice(&["Arc", "G2"]))
                        .help("G2 also keeps the curvature even"),
                ];
                if self.create_ids(tool).len() == 2 {
                    params.push(p("join", "Join", Key::J, Toggle).help("Makes one curve of them"));
                }
                (
                    "round",
                    "Round Corners",
                    "Select a curve with corners, or two curves that meet.",
                    "Round",
                    params,
                )
            }
            T::ClassA => (
                "class_a",
                "Class-A Pair",
                "Two surfaces that meet with the chosen continuity.",
                "Create Pair",
                vec![
                    len("crown_a", "First crown", Key::A, -2.5, 2.5).quick(&[-1.0, 0.0, 0.5, 1.0]),
                    len("crown_b", "Second crown", Key::B, -2.5, 2.5).quick(&[-1.0, 0.0, 0.5, 1.0]),
                    p(
                        "continuity",
                        "Continuity",
                        Key::C,
                        Choice(&["None", "G0", "G1", "G2", "G3"]),
                    ),
                    p("fair", "Smooth", Key::S, Toggle).help("Evens out the second surface"),
                ],
            ),
            T::Mirror => {
                let params = vec![
                    p("plane", "Plane", Key::P, Choice(&["YZ", "XZ", "XY"]))
                        .help("Through the origin"),
                    p("keep_original", "Keep both", Key::K, Toggle),
                ];
                (
                    "mirror",
                    "Mirror",
                    "Mirrors the selected objects. Ctrl+click adds more.",
                    "Mirror",
                    params,
                )
            }
            T::Array => {
                let round = now.array_radial;
                let mut params = vec![
                    p("count", "Count", Key::N, Count).range(2.0, if round { 24.0 } else { 16.0 }),
                    Param::new(
                        "type",
                        "Pattern",
                        Key::T,
                        Choice(&["Round", "Straight"]),
                        f64::from(u8::from(!round)),
                    ),
                ];
                if round {
                    params.extend([
                        p("total_deg", "Angle", Key::D, Angle)
                            .range(15.0, 360.0)
                            .quick(&[90.0, 180.0, 270.0, 360.0]),
                        p("axis", "Axis", Key::A, Choice(&["X", "Y", "Z"]))
                            .help("Through the origin"),
                    ]);
                } else {
                    let step = |id, label, key| p(id, label, key, Length).range(-100.0, 100.0);
                    params.extend([
                        step("dx", "Step X", Key::X).quick(&[1.0, 2.0, 5.0, 10.0]),
                        step("dy", "Step Y", Key::Y).quick(&[1.0, 2.0, 5.0, 10.0]),
                        step("dz", "Step Z", Key::Z).quick(&[1.0, 2.0, 5.0, 10.0]),
                    ]);
                }
                (
                    "pattern",
                    "Pattern",
                    "Repeats the selected objects. Ctrl+click adds more.",
                    "Create Pattern",
                    params,
                )
            }
            T::Thicken => (
                "thicken",
                "Thicken",
                "Makes a closed shape of even thickness from a surface.",
                "Thicken",
                vec![
                    len("thickness", "Thickness", Key::D, 0.03, 3.0).quick(&[0.1, 0.2, 0.5, 1.0]),
                    p(
                        "side",
                        "Side",
                        Key::S,
                        Choice(&["Both", "Front", "Back"]),
                    )
                    .help("On which side of the surface the thickness lies"),
                    p("keep", "Keep original", Key::K, Toggle),
                ],
            ),
            T::OffsetSurface => (
                "offset_surface",
                "Offset Surface",
                "The same surface at an even distance. Below zero is the other side.",
                "Offset",
                vec![
                    len("distance", "Distance", Key::D, -HUGE, HUGE).quick(&[-1.0, -0.5, 0.5, 1.0]),
                    p("keep", "Keep original", Key::K, Toggle),
                ],
            ),
            _ => return None,
        };
        if tool.is_curve() {
            let started = !self.drawn.points.is_empty();
            if !started && now.curve_subkind != "polyline" && self.tool_feature.is_none() {
                params.push(
                    Param::toggle("place", "Draw", Key::P, self.place_on_canvas)
                        .of_place()
                        .help("Click it in the view. Off to type all of its measures instead"),
                );
            }
            if !by_points && !self.is_drawing() {
                let at = |id, label, key| p(id, label, key, Length).of_place();
                params.extend([
                    at("x", "Position X", Key::X),
                    at("y", "Position Y", Key::Y),
                    at("z", "Position Z", Key::Z),
                ]);
            }
        } else if tool.is_placed() {
            let at = |id, label, key| p(id, label, key, Length).of_place();
            params.extend([
                Param::toggle("place", "Place", Key::P, self.place_on_canvas)
                    .of_place()
                    .help("Follows the cursor until you click. Shift+click places several"),
                at("x", "Position X", Key::X),
                at("y", "Position Y", Key::Y),
                at("z", "Position Z", Key::Z),
            ]);
        }
        let hint = if self.is_drawing() {
            self.draw_hint()
        } else if self.place_on_canvas && tool.is_placed() {
            "Click to place it, then change its size. Shift+click places several."
        } else {
            hint
        };
        Some(Spec {
            tool: name,
            title: title.into(),
            hint,
            apply,
            params,
        })
    }

    /// Sets an option of [`Self::create_spec`].
    pub fn set_create_value(&mut self, tool: CreateTool, id: &str, v: f64) {
        let p = &mut self.params;
        match id {
            "place" => {
                self.place_on_canvas = v > 0.5;
                self.drawn = Default::default();
                self.place_from = self.pos();
                if tool == CreateTool::Sphere {
                    self.place_from.z -= self.params.sph_r;
                }
            }
            "type" if tool == CreateTool::Array => p.array_radial = v < 0.5,
            _ => {
                // A new sphere goes on lying where it was put.
                if tool == CreateTool::Sphere && id == "r" && self.tool_feature.is_none() {
                    p.pos_z += v - p.sph_r;
                }
                if let Some(mut slot) = p.slot(tool, id) {
                    slot.set(v);
                }
                if id == "kind" {
                    self.drawn = Default::default();
                }
                if matches!(id, "x" | "y" | "z") {
                    self.place_on_canvas = false;
                }
            }
        }
        // Other options may have got new limits.
        for other in self.create_spec(tool).into_iter().flat_map(|s| s.params) {
            let clamped = other.clamp(other.value);
            if other.id != id
                && clamped != other.value
                && let Some(mut slot) = self.params.slot(tool, other.id)
            {
                slot.set(clamped);
            }
        }
    }

    /// The document command of a creation tool and the bodies it works on. `None` if it lacks one.
    pub fn create_json(&self, tool: CreateTool) -> Option<(Vec<u64>, String)> {
        let p = &self.params;
        let ids = self.create_ids(tool);
        if tool.needs_body() && ids.is_empty() {
            return None;
        }
        let op = match tool {
            CreateTool::Box => "create_box",
            CreateTool::Cylinder => "create_cylinder",
            CreateTool::Sphere => "create_sphere",
            CreateTool::Loft => "loft",
            CreateTool::Sweep => "sweep",
            CreateTool::Square => "square_patch",
            CreateTool::Network => "network_surface",
            CreateTool::Flat => "flat_surface",
            CreateTool::SurfaceCurves => "surface_curves",
            CreateTool::DivideSurface => "divide_surface",
            CreateTool::ExtendSurface => "extend_surface",
            CreateTool::RebuildSurface => "rebuild_surface",
            CreateTool::Symmetry => "align_symmetry",
            CreateTool::Smooth => "smooth",
            CreateTool::TrimSurface => "trim_surface",
            CreateTool::Revolve => "revolve_curve",
            CreateTool::ClassA => "create_class_a",
            CreateTool::Mirror => "mirror",
            CreateTool::Array if p.array_radial => "array_radial",
            CreateTool::Array => "array_linear",
            CreateTool::Thicken => "thicken",
            CreateTool::OffsetSurface => "offset_surface",
            CreateTool::TrimCurve => return self.trim_json(),
            CreateTool::ExtendCurve => "extend_curve",
            CreateTool::RoundCurves => "round_curves",
            _ if tool.is_curve() => "create_curve",
            _ => return None,
        };
        let mut fields: Vec<(String, String)> = vec![("op".into(), format!("{op:?}"))];
        let mut add = |name: &str, value: String| fields.push((name.into(), value));
        match tool {
            CreateTool::CurveSpline => add("kind", r#""spline""#.into()),
            CreateTool::CurveCircle => add("kind", r#""circle""#.into()),
            CreateTool::CurveSlot => add("kind", r#""slot""#.into()),
            _ => {}
        }
        let mut words = p.clone();
        for o in self.create_spec(tool)?.params {
            let value = match (o.kind, words.slot(tool, o.id)) {
                _ if o.id == "len" && self.is_by_points() => continue,
                _ if DIALOG_ONLY.contains(&o.id) => continue,
                (_, Some(Slot::Word(word, _))) => format!("{word:?}"),
                (Kind::Toggle, _) => (o.value > 0.5).to_string(),
                (Kind::Count, _) => format!("{:.0}", o.value),
                _ if tool.is_curve() => format!("{:?}", o.value),
                _ => format!("{:.6}", o.value),
            };
            add(o.id, value);
        }
        if let Some(at) = p
            .edge_at
            .filter(|_| tool == CreateTool::ExtendSurface && p.side == "click")
        {
            add("edge_at", format!("{at:?}"));
        }
        if let Some(points) = self.drawn_points_json() {
            add("points3", points);
        } else if self.is_drawing() && !self.is_by_points() {
            for (name, v) in ["x", "y", "z"].into_iter().zip([p.pos_x, p.pos_y, p.pos_z]) {
                add(name, format!("{v:?}"));
            }
        }
        let on = match tool.takes_edges_as_curves() {
            true => self.doc.edges_of(&ids),
            false => Vec::new(),
        };
        if !on.is_empty() {
            add("live", "true".into());
            add("on", Self::ids_json(&on));
        }
        if let Some(old) = self.changed_json() {
            // What the dialog does not show stays as it was: bodies, faces, planes.
            let replaced = |name: &str| tool.is_curve() && matches!(name, "ox" | "oy" | "oz");
            for (name, value) in json_fields(&old) {
                if !replaced(name) && fields.iter().all(|f| f.0 != name) {
                    fields.push((name.into(), value.into()));
                }
            }
        } else {
            match tool {
                CreateTool::Thicken
                | CreateTool::OffsetSurface
                | CreateTool::Revolve
                | CreateTool::ExtendCurve => add("id", ids[0].to_string()),
                CreateTool::TrimSurface => {
                    let piece = p.trim_piece.as_ref()?;
                    add("id", piece.id.to_string());
                    add("face", piece.face.to_string());
                    add("by", Self::ids_json(&piece.by));
                    add("uv", format!("{:?}", piece.at));
                    add("sides", Self::ids_json(&piece.sides));
                }
                _ if tool.changes_surface() => add("id", ids[0].to_string()),
                _ if tool.needs_body() || tool.uses_curves() => add("ids", Self::ids_json(&ids)),
                _ => {}
            }
            let axes = self
                .drawn
                .axes
                .or(self.cplane.as_ref().map(|cp| [cp.u, cp.v, cp.n]));
            if let Some(axes) =
                axes.filter(|_| (tool.is_curve() && !self.is_by_points()) || tool.uses_curves())
            {
                for (name, v) in ["u", "v", "n"].into_iter().zip(axes) {
                    for (axis, v) in [("x", v.x), ("y", v.y), ("z", v.z)] {
                        add(&format!("{name}{axis}"), format!("{v:?}"));
                    }
                }
                if let Some(cp) = self.cplane.as_ref().filter(|_| tool.uses_curves()) {
                    for (name, v) in [
                        ("ox", cp.origin.x),
                        ("oy", cp.origin.y),
                        ("oz", cp.origin.z),
                    ] {
                        add(name, format!("{v:.6}"));
                    }
                }
            }
        }
        let fields: Vec<_> = fields
            .iter()
            .map(|(name, value)| format!("{name:?}:{value}"))
            .collect();
        Some((ids, format!("{{{}}}", fields.join(","))))
    }

    /// Takes over the values of a command from the history.
    pub fn read_create(&mut self, tool: CreateTool, json: &str) {
        self.place_on_canvas = false;
        let (mut standard, op) = (ToolParams::default(), json_str(json, "op", ""));
        // There was no choice before.
        standard.sweep_seat = "path".into();
        standard.thicken_keep = true;
        (standard.smooth_what, standard.smooth_amount) = ("bends".into(), 1.0);
        let from = &mut self.params;
        from.array_radial = op == "array_radial";
        from.edge_at = json_vec2_array(json, "edge_at").first().map(|p| [p.x, p.y]);
        // Twice, because some options only exist once others are set.
        for _ in 0..2 {
            for o in self.create_spec(tool).into_iter().flat_map(|s| s.params) {
                let name = match o.id {
                    "x" if json_find_val(json, "ox").is_some() => "ox",
                    "y" if json_find_val(json, "oy").is_some() => "oy",
                    "z" if json_find_val(json, "oz").is_some() => "oz",
                    id => id,
                };
                // The name of the command says these.
                if o.id == "type" {
                    continue;
                }
                if json_find_val(json, name).is_none() {
                    if let (Some(mut slot), Some(v)) =
                        (self.params.slot(tool, o.id), standard.slot(tool, o.id))
                    {
                        slot.set(v.get());
                    }
                    continue;
                }
                match self.params.slot(tool, o.id) {
                    Some(Slot::Word(word, _)) => *word = json_str(json, name, ""),
                    Some(Slot::Switch(on)) => *on = json_bool(json, name, false),
                    Some(mut slot) => slot.set(json_f64(json, name, o.value)),
                    None => {}
                }
            }
        }
    }

    /// What the tool has to work on, for the dialog.
    pub fn create_selection_text(&self, tool: CreateTool) -> Option<(String, bool)> {
        let ids = self.create_ids(tool);
        let many = |n: usize, one: &str| format!("{n} {one}{}", if n == 1 { "" } else { "s" });
        let (note, can) = match self.trim_note() {
            Some((note, can)) if tool == CreateTool::TrimSurface => (note, can),
            _ => (String::new(), true),
        };
        let text = match tool {
            CreateTool::TrimSurface if !note.is_empty() => note,
            _ if tool.needs_body() && ids.is_empty() => "Nothing picked yet".into(),
            _ if tool.uses_curves() => {
                let of = many(ids.len(), "curve");
                match (tool, ids.len()) {
                    (_, 0) => "Nothing picked yet".into(),
                    (CreateTool::Loft, 1) => of + ", click the next one",
                    (CreateTool::Sweep, 1) => "Path picked, click the profile".into(),
                    (CreateTool::Sweep, 2) => "Path and profile".into(),
                    (CreateTool::Sweep, 3) => "Two rails and the profile".into(),
                    (CreateTool::Square, n) if n != 4 => of + ", four needed",
                    _ => of,
                }
            }
            CreateTool::Network if (1..4).contains(&ids.len()) => {
                many(ids.len(), "curve") + ", at least two each way"
            }
            CreateTool::SurfaceCurves if !ids.is_empty() => {
                let named = |id: &u64| self.doc.body(*id).map_or("", |b| b.name.as_str());
                match (self.line_source(), ids.as_slice()) {
                    (LineSource::One, [id]) if self.selected_curve_ids().contains(id) => {
                        format!("{}, click the surface for it", named(id))
                    }
                    (LineSource::One, [id]) => format!("On {}", named(id)),
                    (LineSource::Two, [a, b]) => {
                        format!("Where {} and {} cross", named(a), named(b))
                    }
                    (LineSource::Curve, [a, b]) => format!("{} and {}", named(a), named(b)),
                    _ => many(ids.len(), "object"),
                }
            }
            _ if tool.changes_curves() => many(ids.len(), "curve"),
            CreateTool::Mirror | CreateTool::Array => many(ids.len(), "object"),
            _ if tool.needs_body() => {
                let body = self.doc.bodies.iter().find(|b| b.id == ids[0]);
                format!("On {}", body.map_or("", |b| b.name.as_str()))
            }
            _ => return None,
        };
        let enough = match tool {
            CreateTool::Loft | CreateTool::Sweep => ids.len() >= 2,
            CreateTool::Square | CreateTool::Network => ids.len() >= 4,
            CreateTool::SurfaceCurves => (ids.iter().filter_map(|id| self.doc.body(*id)))
                .any(|b| !matches!(b.kind, BodyKind::Curve3D { .. })),
            _ => !ids.is_empty(),
        };
        Some((text, can && enough))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use eframe::egui::{self, Modifiers, Pos2, Rect};

    use crate::tools::reopen::can_reopen;

    use eframe::egui::{Event, PointerButton};

    const TOOLS: [CreateTool; 22] = [
        CreateTool::CurveSpline,
        CreateTool::CurveCircle,
        CreateTool::CurveSlot,
        CreateTool::CurveLine,
        CreateTool::Box,
        CreateTool::Cylinder,
        CreateTool::Sphere,
        CreateTool::Loft,
        CreateTool::Sweep,
        CreateTool::Square,
        CreateTool::Network,
        CreateTool::Flat,
        CreateTool::ExtendSurface,
        CreateTool::RebuildSurface,
        CreateTool::Symmetry,
        CreateTool::Smooth,
        CreateTool::ClassA,
        CreateTool::Mirror,
        CreateTool::Array,
        CreateTool::Revolve,
        CreateTool::ExtendCurve,
        CreateTool::RoundCurves,
    ];

    /// A box beside the origin, selected.
    fn with_box() -> StudioApp {
        let mut app = StudioApp::new_headless();
        app.exec_cmd(r#"{"op":"preset","preset":"empty"}"#, false);
        app.exec_cmd(
            r#"{"op":"create_box","w":4,"d":4,"h":3,"x":6,"y":1,"z":0}"#,
            false,
        );
        app.selected_ids = vec![app.doc.bodies[0].id];
        app
    }

    /// The box, and what the tool works on is selected.
    fn with_things_for(tool: CreateTool) -> StudioApp {
        let mut app = with_box();
        let line = |a: [f64; 3], b: [f64; 3]| {
            format!(
                r#"{{"op":"create_curve","kind":"polyline","points3":{:?}}}"#,
                [a, b].concat()
            )
        };
        let [a, b, c, d] = [
            [0.0, 0.0, 0.0],
            [4.0, 0.0, 1.0],
            [4.0, 3.0, 0.0],
            [0.0, 3.0, 1.0],
        ];
        let curves = match tool {
            CreateTool::Loft => [0.0, 2.0]
                .map(|z| format!(r#"{{"op":"create_curve","kind":"circle","r":1,"oz":{z}}}"#))
                .to_vec(),
            CreateTool::Sweep => vec![
                line(a, b),
                r#"{"op":"create_curve","kind":"circle","r":0.3}"#.to_owned(),
            ],
            CreateTool::Square | CreateTool::Network => {
                vec![line(a, b), line(d, c), line(a, d), line(b, c)]
            }
            CreateTool::Revolve => vec![line([1.0, 0.0, 0.0], [2.0, 0.0, 3.0])],
            CreateTool::ExtendCurve => vec![line(a, b)],
            CreateTool::Smooth => {
                let points = [
                    [0, 0, 0],
                    [1, 2, 0],
                    [2, -2, 1],
                    [3, 2, 0],
                    [4, -2, 0],
                    [5, 0, 0],
                ];
                let points = points.concat();
                vec![format!(
                    r#"{{"op":"create_curve","kind":"spline","points3":{points:?}}}"#
                )]
            }
            CreateTool::RoundCurves | CreateTool::Flat => {
                vec![r#"{"op":"create_curve","kind":"rect","w":4,"h":3}"#.to_owned()]
            }
            _ => return app,
        };
        app.selected_ids = curves
            .iter()
            .map(|json| {
                app.exec_cmd(json, false);
                app.doc.bodies.last().unwrap().id
            })
            .collect();
        app
    }

    fn value(app: &StudioApp, id: &str) -> f64 {
        app.live_spec()
            .unwrap()
            .params
            .iter()
            .find(|p| p.id == id)
            .unwrap_or_else(|| panic!("no {id}"))
            .value
    }

    /// Measures of all bodies that do not depend on the order of their points.
    fn shapes(app: &StudioApp) -> Vec<[f64; 5]> {
        let measure = |p: &DVec3| [1.0, p.x, p.y, p.z, p.x * p.y + p.y * p.z + p.length()];
        let add = |a: [f64; 5], b: [f64; 5]| std::array::from_fn(|i| a[i] + b[i]);
        app.doc
            .bodies
            .iter()
            .map(|b| b.cache.positions.iter().map(measure).fold([0.0; 5], add))
            .collect()
    }

    /// Every combination of switches and choices that changes which options there are.
    fn variants(tool: CreateTool) -> Vec<Vec<(&'static str, f64)>> {
        let each = |id, n: usize| (0..n).map(|i| vec![(id, i as f64)]).collect();
        match tool {
            CreateTool::CurveLine => each("kind", 6),
            CreateTool::Array => each("type", 2),
            CreateTool::Mirror => each("keep_original", 2),
            CreateTool::Loft => {
                let mut all: Vec<_> = each("solid", 2);
                all.extend(each("between", 2));
                all
            }
            CreateTool::Square => each("energy", 2),
            CreateTool::Sweep => {
                let mut all: Vec<_> = each("turn", 3);
                all.extend(each("seat", 3));
                all.extend(each("solid", 2));
                all
            }
            _ => vec![vec![]],
        }
    }

    #[test]
    fn every_creation_tool_runs_and_opens_again_with_its_values() {
        for tool in TOOLS {
            for variant in variants(tool) {
                let mut app = with_things_for(tool);
                app.open_tool(tool);
                app.set_command_value("place", 0.0);
                for (id, v) in &variant {
                    app.set_command_value(id, *v);
                }
                let spec = app.live_spec().unwrap();
                for p in &spec.params {
                    assert_eq!(
                        spec.params.iter().filter(|q| q.key == p.key).count(),
                        1,
                        "{} {:?}",
                        spec.tool,
                        p.key
                    );
                    assert!(
                        p.quick.iter().all(|q| p.clamp(*q) == *q),
                        "{} {}",
                        spec.tool,
                        p.id
                    );
                    // Other values than the standard ones.
                    if matches!(p.kind, Kind::Length | Kind::Number | Kind::Angle) {
                        app.set_command_value(p.id, p.clamp(p.value - 0.05));
                    }
                }
                let before: Vec<_> = app
                    .live_spec()
                    .unwrap()
                    .params
                    .iter()
                    .map(|p| (p.id, p.value))
                    .collect();
                let steps = app.doc.features.len();
                app.confirm_live_command();
                assert!(
                    !app.toast_err && app.create_tool.is_none(),
                    "{tool:?} {variant:?}: {}",
                    app.toast
                );
                assert_eq!(app.doc.features.len(), steps + 1);
                let step = app.doc.features.last().unwrap();
                assert!(can_reopen(step), "{tool:?}");
                let (step, json) = (step.id, step.recipe.command().map(str::to_owned).unwrap());
                let shape = shapes(&app);

                // Something else in between must not matter.
                app.params = ToolParams::default();
                app.selected_ids.clear();
                app.reopen_feature(step);
                assert_eq!(app.create_tool, Some(tool));
                for (id, v) in before {
                    let now = app
                        .live_spec()
                        .unwrap()
                        .params
                        .iter()
                        .find(|p| p.id == id)
                        .map(|p| p.value);
                    assert!(
                        id == "place" || now.is_some_and(|now| (now - v).abs() < 1e-5),
                        "{tool:?} {id}: {v} {now:?}"
                    );
                }
                app.confirm_live_command();
                assert!(
                    !app.toast_err,
                    "{tool:?} {variant:?}: {}\n{json}",
                    app.toast
                );
                assert_eq!(app.doc.features.len(), steps + 1);
                let again = shapes(&app);
                let same = shape.len() == again.len()
                    && shape
                        .iter()
                        .flatten()
                        .zip(again.iter().flatten())
                        .all(|(a, b)| (a - b).abs() < 1e-2);
                assert!(same, "{tool:?} {variant:?} changed without being changed");
            }
        }
    }

    #[test]
    fn every_option_of_a_creation_tool_can_be_set() {
        for tool in TOOLS {
            for variant in variants(tool) {
                let mut app = with_things_for(tool);
                app.open_tool(tool);
                app.set_command_value("place", 0.0);
                for (id, v) in variant {
                    app.set_command_value(id, v);
                }
                for p in app.live_spec().unwrap().params {
                    let v = match p.kind {
                        Kind::Toggle | Kind::Choice(_) => p.step(false),
                        Kind::Count => p.clamp(p.value + 1.0),
                        _ => p.clamp(p.value + 0.05),
                    };
                    app.set_command_value(p.id, v);
                    assert!((value(&app, p.id) - v).abs() < 1e-9, "{tool:?} {}", p.id);
                    app.set_command_value(p.id, p.value);
                }
            }
        }
    }

    /// One frame of the viewport.
    fn frame(app: &mut StudioApp, ctx: &egui::Context, events: Vec<Event>, modifiers: Modifiers) {
        let rect = Rect::from_min_size(Pos2::ZERO, egui::vec2(1000.0, 800.0));
        let events = [vec![Event::ModifiersChanged(modifiers)], events].concat();
        let input = egui::RawInput {
            screen_rect: Some(rect),
            events,
            ..Default::default()
        };
        let mut out = ctx.run_ui(input, |ui| {
            let resp = ui.allocate_rect(rect, egui::Sense::click_and_drag());
            app.live_command_pointer(ui.ctx(), rect, &resp);
        });
        out.textures_delta.clear();
        app.build_viewport_frame(rect);
    }

    fn click(app: &mut StudioApp, ctx: &egui::Context, pos: Pos2, modifiers: Modifiers) {
        let button = |pressed| Event::PointerButton {
            pos,
            button: PointerButton::Primary,
            pressed,
            modifiers,
        };
        frame(app, ctx, vec![Event::PointerMoved(pos)], modifiers);
        frame(app, ctx, vec![button(true)], modifiers);
        frame(app, ctx, vec![button(false)], modifiers);
    }

    #[test]
    fn a_new_body_follows_the_cursor_until_it_is_placed() {
        let mut app = with_box();
        let ctx = egui::Context::default();
        app.open_tool(CreateTool::Sphere);
        app.set_command_value("r", 0.5);
        assert_eq!(value(&app, "z"), 0.5, "it lies on the floor");
        frame(&mut app, &ctx, vec![], Modifiers::NONE);
        let at = |app: &StudioApp, p: DVec3| {
            let rect = Rect::from_min_size(Pos2::ZERO, egui::vec2(1000.0, 800.0));
            crate::view::camera::project_to_screen(p, &app.last_vp, rect)
                .unwrap()
                .0
        };
        // On the floor, on the grid.
        let to = at(&app, DVec3::new(0.26, -1.0, 0.0));
        frame(
            &mut app,
            &ctx,
            vec![Event::PointerMoved(to)],
            Modifiers::NONE,
        );
        frame(
            &mut app,
            &ctx,
            vec![Event::PointerMoved(to)],
            Modifiers::NONE,
        );
        assert_eq!(
            (value(&app, "x"), value(&app, "y"), value(&app, "z")),
            (0.25, -1.0, 0.5)
        );
        // On the way to the dialog it goes back, and comes again afterwards.
        app.unplace();
        assert_eq!((value(&app, "x"), value(&app, "z")), (0.0, 0.5));
        // On top of the box, by Shift+click, which goes on with the next one.
        let top = at(&app, DVec3::new(6.0, 1.0, 3.0));
        click(&mut app, &ctx, top, Modifiers::SHIFT);
        assert_eq!(app.doc.bodies.len(), 2, "{}", app.toast);
        let low = app.doc.bodies[1].cache.aabb_min;
        assert!((low.z - 3.0).abs() < 1e-3, "{low:?}");
        assert!(app.place_on_canvas && app.create_tool == Some(CreateTool::Sphere));
        // A plain click only places it.
        click(&mut app, &ctx, to, Modifiers::NONE);
        assert_eq!(app.doc.bodies.len(), 2);
        assert!(!app.place_on_canvas && app.create_tool.is_some());
        app.confirm_live_command();
        assert_eq!(app.doc.bodies.len(), 3);
        assert!(!app.place_on_canvas && app.selected_ids == [app.doc.bodies[2].id]);
    }

    #[test]
    fn dragging_a_side_of_a_box_makes_it_wider() {
        let mut app = with_box();
        let ctx = egui::Context::default();
        app.open_tool(CreateTool::Box);
        app.set_command_value("x", -3.0);
        assert!(!app.place_on_canvas, "a typed place is kept");
        frame(&mut app, &ctx, vec![], Modifiers::NONE);
        let rect = Rect::from_min_size(Pos2::ZERO, egui::vec2(1000.0, 800.0));
        for id in ["w", "d", "h"] {
            let handle = app
                .create_handles(CreateTool::Box)
                .into_iter()
                .find(|h| h.id == id)
                .unwrap();
            let on = |app: &StudioApp, p| {
                crate::view::camera::project_to_screen(p, &app.last_vp, rect)
                    .unwrap()
                    .0
            };
            let (from, to) = (
                on(&app, handle.tip),
                on(&app, handle.tip + handle.dir.unwrap()),
            );
            let before = value(&app, id);
            let button = |pos, pressed| Event::PointerButton {
                pos,
                button: PointerButton::Primary,
                pressed,
                modifiers: Modifiers::NONE,
            };
            frame(
                &mut app,
                &ctx,
                vec![Event::PointerMoved(from)],
                Modifiers::NONE,
            );
            frame(&mut app, &ctx, vec![button(from, true)], Modifiers::NONE);
            frame(
                &mut app,
                &ctx,
                vec![Event::PointerMoved(from + (to - from) * 0.5)],
                Modifiers::NONE,
            );
            frame(
                &mut app,
                &ctx,
                vec![Event::PointerMoved(to)],
                Modifiers::NONE,
            );
            frame(&mut app, &ctx, vec![button(to, false)], Modifiers::NONE);
            let grown = value(&app, id) - before;
            assert!((grown - handle.scale).abs() < 0.06, "{id} {grown}");
        }
    }

    #[test]
    fn the_preview_of_trim_knows_the_curves_that_limit_it() {
        let mut app = StudioApp::new_headless();
        app.doc
            .execute_command(r#"{"op":"create_curve","kind":"circle","r":2.0}"#)
            .unwrap();
        let circle = app.doc.bodies.last().unwrap().id;
        app.doc
            .execute_command(
                r#"{"op":"create_curve","kind":"polyline","points3":[-3.0,0.5,0.0,3.0,0.5,0.0]}"#,
            )
            .unwrap();
        app.open_tool(CreateTool::TrimCurve);
        app.params.trim_at = Some((circle, 0.25));
        let (ids, json) = app.trim_json().unwrap();
        app.doc
            .with_only(&ids)
            .run(&json, &app.eng.formulas)
            .unwrap();
    }

    #[test]
    fn tools_without_a_body_ask_for_one() {
        let mut app = with_box();
        app.selected_ids.clear();
        app.open_tool(CreateTool::Mirror);
        app.confirm_live_command();
        assert!(app.toast_err && app.create_tool.is_some());
        assert_eq!(app.doc.features.len(), 1);
    }

    #[test]
    fn what_the_dialog_does_not_show_stays_in_the_command() {
        let mut app = with_box();
        let id = app.doc.bodies[0].id;
        app.exec_cmd(&format!(r#"{{"op":"array_radial","ids":[{id}],"count":3,"axis":"z","total_deg":360,"cx":2.5}}"#), false);
        let step = app.doc.features.last().unwrap().id;
        app.reopen_feature(step);
        app.set_command_value("count", 4.0);
        app.confirm_live_command();
        assert!(!app.toast_err, "{}", app.toast);
        let json = app
            .doc
            .features
            .last()
            .unwrap()
            .recipe
            .command()
            .map(str::to_owned)
            .unwrap();
        assert_eq!(
            (json_f64(&json, "cx", 0.0), json_f64(&json, "count", 0.0)),
            (2.5, 4.0)
        );
        assert_eq!(
            json_fields(r#"{"a":"x,}y", "b":[1,{"c":2}] ,"d":-1.5}"#),
            [("a", r#""x,}y""#), ("b", r#"[1,{"c":2}]"#), ("d", "-1.5")]
        );
    }

    /// Random numbers that are the same every time.
    struct Dice(u64);

    impl Dice {
        fn next(&mut self) -> f64 {
            self.0 ^= self.0 << 13;
            self.0 ^= self.0 >> 7;
            self.0 ^= self.0 << 17;
            (self.0 >> 11) as f64 / (1u64 << 53) as f64
        }

        /// A value that somebody could type, sensible or not.
        fn value(&mut self, p: &Param) -> f64 {
            let pick = self.next();
            let (up, far) = (self.next(), self.next());
            let v = match p.kind {
                Kind::Toggle => (pick > 0.5) as u8 as f64,
                Kind::Choice(names) => (pick * names.len() as f64).floor(),
                _ => match (pick * 8.0) as u32 {
                    0 => p.min,
                    1 => p.max,
                    2 => 0.0,
                    3 => -p.value,
                    4 => 10f64.powf(up * 10.0 - 5.0) * (far - 0.5).signum(),
                    _ => p.value * up * 4.0,
                },
            };
            p.clamp(v)
        }
    }

    /// Any values that the dialogs allow either give a sound result or a message, in good time.
    #[test]
    fn any_values_give_a_sound_result_or_a_message() {
        use std::panic::{AssertUnwindSafe, catch_unwind};
        let rounds = std::env::var("AETHER_STRESS").map_or(3, |n| n.parse().unwrap());
        let mut bad = Vec::new();
        let surface_tools = [
            CreateTool::SurfaceFillet,
            CreateTool::FreeformBlend,
            CreateTool::Match,
            CreateTool::EnergyPatch,
            CreateTool::CornerBlend,
            CreateTool::ExtendSurface,
            CreateTool::RebuildSurface,
            CreateTool::TubeOffset,
            CreateTool::Symmetry,
            CreateTool::Thicken,
            CreateTool::OffsetSurface,
            CreateTool::SurfaceCurves,
            CreateTool::DivideSurface,
        ];
        for (at, tool) in TOOLS.into_iter().chain(surface_tools).enumerate() {
            let mut dice = Dice(0x9E37_79B9_7F4A_7C15 ^ (at as u64 + 1) << 17);
            let ready = if surface_tools.contains(&tool) {
                let mut app = StudioApp::new_headless();
                app.exec_cmd(r#"{"op":"preset","preset":"surface_tools"}"#, false);
                let wanted: &[&str] = match tool {
                    CreateTool::CornerBlend => &["Corner Floor", "Corner Wall 1", "Corner Wall 2"],
                    CreateTool::SurfaceFillet => &["Corner Floor", "Corner Wall 1"],
                    CreateTool::ExtendSurface
                    | CreateTool::RebuildSurface
                    | CreateTool::Symmetry
                    | CreateTool::Thicken
                    | CreateTool::OffsetSurface
                    | CreateTool::DivideSurface => &["Panel A"],
                    CreateTool::SurfaceCurves => &["Panel A", "Curve on Panel A"],
                    CreateTool::EnergyPatch => &["Frame 1", "Frame 2", "Frame 3", "Frame 4"],
                    _ => &["Panel A", "Panel B"],
                };
                app.selected_ids = (app.doc.bodies.iter())
                    .filter(|b| wanted.contains(&b.name.as_str()))
                    .map(|b| b.id)
                    .collect();
                app
            } else {
                with_things_for(tool)
            };
            for _ in 0..rounds {
                let mut app = StudioApp::new_headless();
                app.doc = ready.doc.clone();
                app.selected_ids = ready.selected_ids.clone();
                app.open_tool(tool);
                app.set_command_value("place", 0.0);
                // Twice, because some options only exist once others are set.
                for _ in 0..2 {
                    for p in app.live_spec().unwrap().params {
                        if p.id != "place" && dice.next() < 0.5 {
                            app.set_command_value(p.id, dice.value(&p));
                        }
                    }
                }
                let Some((_, json)) = app.live_command_json() else {
                    continue;
                };
                let mut doc = app.doc.clone();
                if rounds > 3 {
                    eprintln!("{json}");
                }
                let start = std::time::Instant::now();
                let ran = catch_unwind(AssertUnwindSafe(|| doc.run(&json, &app.eng.formulas)));
                let took = start.elapsed().as_secs_f64();
                let what = match ran {
                    Err(_) => "stopped the program".to_owned(),
                    Ok(Ok(_))
                        if doc.bodies.iter().any(|b| {
                            let c = &b.cache;
                            !(c.positions.iter().chain(&c.cv_points))
                                .all(|p| p.length().is_finite())
                        }) =>
                    {
                        "has no finite shape".to_owned()
                    }
                    Ok(Err(e)) if e.trim().is_empty() => "fails without a word".to_owned(),
                    _ if took > 6.0 => format!("took {took:.1} s"),
                    _ => continue,
                };
                bad.push(format!("{tool:?} {what}: {json}"));
            }
        }
        assert!(bad.is_empty(), "{}", bad.join("\n"));
    }
}
