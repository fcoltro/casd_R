//! Options of the tools that create, copy and cut bodies.
//!
//! The name of an option is also its name in the document command, so that the same list makes
//! the dialog, writes the command and reads it back from the history.

use eframe::egui::{self, CursorIcon, Key, Modifiers, Pos2, Rect, RichText};
use kernel_math::DVec3;

use crate::app::{CreateTool, StudioApp, ToolParams};
use crate::camera::pick_surface_point;
use crate::document::{json_bool, json_f64, json_find_val, json_str, target_ids_from_json};
use crate::live_command::{Handle, Kind, Param, Spec};
use crate::measure::{MeasurePoint, MeasureSnapKind, snap_3d_object_point};
use crate::theme::{GOLD, StudioTheme, TEAL};

const XYZ: &[&str] = &["x", "y", "z"];
const PLANES: &[&str] = &["yz", "xz", "xy"];
const KEEP: &[&str] = &["both", "neg", "pos"];
const CURVES: &[&str] = &["line", "rect", "polygon", "arc", "ellipse", "helix", "polyline"];
const BLENDS: &[&str] = &["g2", "setback", "boss"];
const HOLES: &[&str] = &["simple", "counterbore", "countersink"];
/// Limits of the measures of a curve.
const TINY: f64 = 1e-3;
const HUGE: f64 = 1e4;
const LEVELS: &[&str] = &["RAW", "G0", "G1", "G2", "G3"];
/// Name, bore, counterbore width and depth, countersink width.
const SCREWS: [(&str, [f64; 4]); 4] = [
    ("M4", [0.45, 0.80, 0.30, 0.84]),
    ("M6", [0.65, 1.10, 0.42, 1.20]),
    ("M8", [0.90, 1.45, 0.56, 1.60]),
    ("M10", [1.10, 1.75, 0.68, 1.95]),
];
/// Options that only exist in the dialog.
const DIALOG_ONLY: [&str; 4] = ["place", "type", "size_of", "middle"];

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
        self.is_curve() || matches!(self, Self::Box | Self::Cylinder | Self::Sphere | Self::Revolve)
    }

    fn is_curve(self) -> bool {
        matches!(self, Self::CurveSpline | Self::CurveCircle | Self::CurveSlot | Self::CurveLine)
    }

    /// Whether the tool changes or copies bodies, so that it does nothing without one.
    pub fn needs_body(self) -> bool {
        matches!(self, Self::Mirror | Self::Array | Self::PlaneCut | Self::Thicken | Self::HoleWizard)
    }

    /// Whether the tool runs through the selected curves, or shows an example without them.
    fn uses_curves(self) -> bool {
        matches!(self, Self::Loft | Self::Sweep | Self::Square | Self::Xnurbs)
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
            "loft" | "loft_solid" => Self::Loft,
            "sweep" => Self::Sweep,
            "square_patch" => Self::Square,
            "xnurbs_patch" => Self::Xnurbs,
            "create_g2_fillet" | "create_setback_blend" | "create_fillet_boss" => Self::G2Fillet,
            "create_revolve" => Self::Revolve,
            "create_class_a" => Self::ClassA,
            "create_subd" => Self::Subd,
            "create_sdf" => Self::Sdf,
            "mirror" if PLANES.contains(&json_str(json, "plane", "yz").as_str()) => Self::Mirror,
            "array_linear" | "array_radial" => Self::Array,
            "plane_cut" => Self::PlaneCut,
            "thicken" => Self::Thicken,
            "hole_wizard" => Self::HoleWizard,
            _ => return None,
        })
    }
}

/// The creation tool that made a command.
pub fn create_tool(json: &str) -> Option<CreateTool> {
    CreateTool::of(json)
}

/// The names and values at the top level of a JSON object, as they are written there.
fn json_fields(json: &str) -> Vec<(&str, &str)> {
    let inner = json.trim().trim_start_matches('{');
    let inner = inner.strip_suffix('}').unwrap_or(inner);
    let (mut depth, mut quoted, mut escaped, mut from) = (0, false, false, 0);
    let mut parts = Vec::new();
    for (i, c) in inner.char_indices() {
        match c {
            _ if escaped => escaped = false,
            '\\' if quoted => escaped = true,
            '"' => quoted ^= true,
            _ if quoted => {}
            '[' | '{' => depth += 1,
            ']' | '}' => depth -= 1,
            ',' if depth == 0 => {
                parts.push(&inner[from..i]);
                from = i + 1;
            }
            _ => {}
        }
    }
    parts.push(&inner[from..]);
    let field = |p: &'_ str| -> Option<(usize, usize)> {
        let start = p.find('"')? + 1;
        Some((start, start + p[start..].find('"')?))
    };
    parts
        .into_iter()
        .filter_map(|p| {
            let (a, b) = field(p)?;
            Some((&p[a..b], p[b + 1..].trim_start().strip_prefix(':')?.trim()))
        })
        .collect()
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
            (T::Loft, "solid") => Switch(&mut self.loft_solid),
            (T::Xnurbs, "sides") => Count(&mut self.xnurbs_sides),
            (T::Xnurbs, "continuity") => Word(&mut self.xnurbs_cont, &LEVELS[1..4]),
            (T::Xnurbs, "bubble") => Number(&mut self.xnurbs_bubble),
            (T::Xnurbs, "tension") => Number(&mut self.xnurbs_tension),
            (T::G2Fillet, "type") => Word(&mut self.g2_mode, BLENDS),
            (T::G2Fillet, "r_start" | "radius" | "fillet_r") => Number(&mut self.g2_r0),
            (T::G2Fillet, "r_end" | "setback" | "cyl_r") => Number(&mut self.g2_r1),
            (T::G2Fillet, "fullness") => Number(&mut self.g2_full),
            (T::G2Fillet, "angle_deg") => Number(&mut self.g2_angle),
            (T::G2Fillet, "length") => Number(&mut self.g2_len),
            (T::Revolve, "base_r") => Number(&mut self.rev_base_r),
            (T::Revolve, "neck_r") => Number(&mut self.rev_neck_r),
            (T::Revolve, "h") => Number(&mut self.rev_h),
            (T::Revolve, "sweep_deg") => Number(&mut self.rev_sweep),
            (T::ClassA, "crown_a") => Number(&mut self.ca_crown_a),
            (T::ClassA, "crown_b") => Number(&mut self.ca_crown_b),
            (T::ClassA, "continuity") => Word(&mut self.ca_cont, LEVELS),
            (T::ClassA, "fair") => Switch(&mut self.ca_fair),
            (T::Subd, "topo") => Word(&mut self.subd_topo, &["bipyramid", "cube"]),
            (T::Subd, "valence") => Count(&mut self.subd_valence),
            (T::Subd, "levels") => Count(&mut self.subd_levels),
            (T::Subd, "polynomial") => Switch(&mut self.subd_poly),
            (T::Sdf, "mode") => Word(&mut self.sdf_mode, &["sharp", "gyroid"]),
            (T::Sdf, "size") => Number(&mut self.sdf_size),
            (T::Sdf, "blend_k") => Number(&mut self.sdf_k),
            (T::Sdf, "res") => Count(&mut self.sdf_res),
            (T::Mirror, "plane") => Word(&mut self.mirror_plane, PLANES),
            (T::Mirror, "keep_original") => Switch(&mut self.mirror_keep),
            (T::Mirror, "union") => Switch(&mut self.mirror_union),
            (T::Array, "count") => Count(&mut self.array_count),
            (T::Array, "total_deg") => Number(&mut self.array_deg),
            (T::Array, "axis") => Word(&mut self.array_axis, XYZ),
            (T::Array, "dx") => Number(&mut self.array_step),
            (T::Array, "dy") => Number(&mut self.array_dy),
            (T::Array, "dz") => Number(&mut self.array_dz),
            (T::PlaneCut, "axis") => Word(&mut self.plane_cut_axis, XYZ),
            (T::PlaneCut, "keep") => Word(&mut self.plane_cut_keep, KEEP),
            (T::Thicken, "thickness") => Number(&mut self.thicken_val),
            (T::HoleWizard, "hole_type") => Word(&mut self.hole_type, HOLES),
            (T::HoleWizard, "diameter") => Number(&mut self.hole_diameter),
            (T::HoleWizard, "through_all") => Switch(&mut self.hole_through_all),
            (T::HoleWizard, "depth") => Number(&mut self.hole_depth),
            (T::HoleWizard, "cbore_diameter") => Number(&mut self.hole_cbore_d),
            (T::HoleWizard, "cbore_depth") => Number(&mut self.hole_cbore_depth),
            (T::HoleWizard, "csink_diameter") => Number(&mut self.hole_csink_d),
            (T::HoleWizard, "csink_angle_deg") => Number(&mut self.hole_csink_angle),
            (T::HoleWizard, "offset_u") => Number(&mut self.hole_offset_u),
            (T::HoleWizard, "offset_v") => Number(&mut self.hole_offset_v),
            _ => return None,
        })
    }

    /// The screw that the hole has the measures of, counted from 1.
    fn screw(&self) -> usize {
        let now = [self.hole_diameter, self.hole_cbore_d, self.hole_cbore_depth, self.hole_csink_d];
        SCREWS.iter().position(|s| s.1 == now).map_or(0, |i| i + 1)
    }
}

impl StudioApp {
    fn pos(&self) -> DVec3 {
        DVec3::new(self.params.pos_x, self.params.pos_y, self.params.pos_z)
    }

    fn set_pos(&mut self, tool: Option<CreateTool>, p: DVec3) {
        // A sphere lies on the point instead of going through it.
        let up = if tool == Some(CreateTool::Sphere) { self.params.sph_r } else { 0.0 };
        (self.params.pos_x, self.params.pos_y, self.params.pos_z) = (p.x, p.y, p.z + up);
    }

    /// Lets what `tool` makes follow the cursor from the start.
    pub fn start_placing(&mut self, tool: CreateTool) {
        self.place_on_canvas = tool.is_placed();
        if self.place_on_canvas {
            self.place_from = self.cplane.as_ref().map_or(DVec3::ZERO, |cp| cp.origin);
            self.set_pos(Some(tool), self.place_from);
        }
        self.drawn = Default::default();
        self.params.curve_closed = false;
        self.params.cut_pos = None;
    }

    /// Bodies of the step that is changed, or else the selected ones that `tool` can use.
    pub fn create_ids(&self, tool: CreateTool) -> Vec<u64> {
        if let Some(json) = self.changed_json() {
            return target_ids_from_json(&json);
        }
        match tool {
            CreateTool::HoleWizard => self.active_hole_frame().map(|f| f.0).into_iter().collect(),
            CreateTool::PlaneCut | CreateTool::Thicken => self.selected_ids.first().copied().into_iter().collect(),
            _ if tool.uses_curves() => self.selected_curve_ids(),
            _ if tool.needs_body() => self.selected_ids.clone(),
            _ => Vec::new(),
        }
    }

    /// Place of the cut along its axis.
    pub fn cut_position(&self) -> f64 {
        self.params.cut_pos.unwrap_or_else(|| {
            let mut ids = self.create_ids(CreateTool::PlaneCut);
            if let Some(step) = self.tool_feature {
                // The other half belongs to what was cut.
                let made = |id: u64| self.doc.features.iter().any(|f| f.id == step && f.effect.made.contains(&id));
                ids.extend(self.doc.bodies.iter().map(|b| b.id).filter(|id| made(*id)));
            }
            let c = self.compute_selection_pivot(&ids);
            match self.params.plane_cut_axis.as_str() {
                "y" => c.y,
                "z" => c.z,
                _ => c.x,
            }
        })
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
        let curve_hint = if self.cplane.is_some() { "Drawn on the construction plane." } else { "Drawn flat on the floor." };
        let by_points = self.is_by_points();
        let (name, title, hint, apply, mut params) = match tool {
            T::CurveSpline if by_points => {
                let mut params = vec![
                    p("by", "Points", Key::B, Choice(&["On the curve", "Control"])),
                    p("closed", "Closed", Key::C, Toggle),
                ];
                if now.curve_by == "control" {
                    params.push(p("degree", "Degree", Key::D, Count).range(1.0, 9.0).quick(&[2.0, 3.0, 5.0]));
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
                    len("w", "Width", Key::W, TINY, (now.curve_len * 0.999).max(TINY)),
                ],
            ),
            T::CurveLine => {
                let kind = p("kind", "Shape", Key::T, Choice(&["Line", "Rectangle", "Polygon", "Arc", "Ellipse", "Helix", "Polyline"]));
                let mut params = match now.curve_subkind.as_str() {
                    "arc" => vec![
                        len("r", "Radius", Key::R, TINY, HUGE).quick(&[0.5, 1.0, 2.0, 5.0]),
                        p("sweep_deg", "Angle", Key::A, Angle).range(0.1, 359.9).quick(&[45.0, 90.0, 180.0, 270.0]),
                    ],
                    "helix" => vec![
                        len("r", "Radius", Key::R, TINY, HUGE).quick(&[0.5, 1.0, 2.0, 5.0]),
                        len("pitch", "Rise", Key::I, TINY, HUGE).quick(&[0.5, 1.0, 2.0]).help("Height of one turn"),
                        p("turns", "Turns", Key::N, Number).range(0.05, 200.0).quick(&[1.0, 2.0, 4.0, 10.0]),
                        len("widen", "Widen", Key::W, TINY - now.curve_r, HUGE)
                            .quick(&[0.0])
                            .help("How much the radius grows from start to end"),
                        p("left", "Left-handed", Key::L, Toggle),
                    ],
                    "polygon" => vec![
                        p("sides", "Sides", Key::N, Count).range(3.0, 64.0).quick(&[3.0, 5.0, 6.0, 8.0]),
                        len("r", "Radius", Key::R, TINY, HUGE).quick(&[0.5, 1.0, 2.0, 5.0]),
                        p("measure", "Radius to", Key::M, Choice(&["Corners", "Sides"])),
                    ],
                    "ellipse" => vec![
                        len("r", "Radius", Key::R, TINY, HUGE).quick(&[0.5, 1.0, 2.0, 5.0]),
                        len("r2", "Other radius", Key::O, TINY, HUGE).quick(&[0.5, 1.0, 2.0, 5.0]),
                    ],
                    "line" | "polyline" if by_points => {
                        let mut params = Vec::new();
                        if self.changed_json().is_none() {
                            params.push(len("len", "Length", Key::L, TINY, HUGE).quick(&[1.0, 2.0, 5.0, 10.0]));
                        }
                        if now.curve_subkind == "polyline" {
                            params.push(p("closed", "Closed", Key::C, Toggle));
                        }
                        params
                    }
                    "line" => vec![len("len", "Length", Key::L, TINY, HUGE).quick(&[1.0, 2.0, 5.0, 10.0])],
                    _ => vec![
                        len("w", "Width", Key::W, TINY, HUGE).quick(&[1.0, 2.0, 4.0, 10.0]),
                        len("h", "Height", Key::H, TINY, HUGE).quick(&[1.0, 2.0, 4.0, 10.0]),
                        len("corner", "Round corners", Key::C, 0.0, 0.5 * now.rect_w.min(now.rect_h)).quick(&[0.0]),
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
            T::Loft => (
                "loft",
                "Loft",
                "Select two or more curves in order. Without them it shows an example.",
                "Create Loft",
                vec![p("solid", "Solid", Key::S, Toggle).help("Closed curves only. Closes both ends")],
            ),
            T::Sweep => (
                "sweep",
                "Sweep",
                "Select a profile and its path, or two rails and then the profile. Without them it shows an example.",
                "Create Sweep",
                vec![],
            ),
            T::Square => (
                "square",
                "Four-Sided Patch",
                "Select the four curves around it. Without them it shows an example.",
                "Create Patch",
                vec![],
            ),
            T::Xnurbs => {
                let mut params = vec![
                    p("bubble", "Bulge", Key::D, Number).range(-2.0, 2.0),
                    p("tension", "Tension", Key::T, Number).range(0.1, 1.5),
                    p("continuity", "Continuity", Key::C, Choice(&["G0", "G1", "G2"])),
                ];
                let curves = self.create_ids(tool);
                if !(3..=6).contains(&curves.len()) {
                    params.push(p("sides", "Sides", Key::S, Count).range(3.0, 6.0));
                }
                (
                    "xnurbs",
                    "xNURBS Patch",
                    "Select three to six curves around it. Without them it shows an example.",
                    "Create Patch",
                    params,
                )
            }
            T::G2Fillet => {
                let mut params = vec![p("type", "Type", Key::T, Choice(&["Edge fillet", "Box corner", "Round boss"]))];
                match now.g2_mode.as_str() {
                    "setback" => params.extend([
                        len("radius", "Radius", Key::R, 0.2, 1.4).quick(&[0.25, 0.5, 1.0]),
                        len("setback", "Setback", Key::S, now.g2_r0.clamp(0.2, 1.4), 2.2),
                    ]),
                    "boss" => params.extend([
                        len("fillet_r", "Fillet", Key::R, 0.12, 1.2).quick(&[0.25, 0.5, 1.0]),
                        len("cyl_r", "Boss radius", Key::B, 0.5, 4.0).quick(&[0.5, 1.0, 2.0]),
                    ]),
                    _ => params.extend([
                        len("r_start", "Radius", Key::R, 0.15, 2.5).quick(&[0.25, 0.5, 1.0, 2.0]),
                        len("r_end", "End radius", Key::E, 0.15, 2.5).quick(&[0.25, 0.5, 1.0, 2.0]),
                        p("fullness", "Fullness", Key::F, Number).range(0.4, 1.3),
                        p("angle_deg", "Angle", Key::A, Angle).range(45.0, 145.0).quick(&[60.0, 90.0, 120.0]),
                        len("length", "Length", Key::L, 1.0, 12.0).quick(&[2.0, 5.0, 10.0]),
                    ]),
                }
                ("blend_sample", "G2 Blend", "A blend surface on its own, between two planes.", "Create Blend", params)
            }
            T::Revolve => (
                "revolve",
                "Turned Shape",
                "Turns a stepped profile. For your own, use Revolve in a sketch.",
                "Create Shape",
                vec![
                    len("base_r", "Base radius", Key::B, 0.4, 8.0).quick(&[1.0, 2.0, 4.0]),
                    len("neck_r", "Neck radius", Key::N, 0.2, (now.rev_base_r * 0.95).clamp(0.2, 8.0)),
                    len("h", "Height", Key::H, 0.8, 12.0).quick(&[1.0, 2.0, 5.0, 10.0]),
                    p("sweep_deg", "Angle", Key::A, Angle).range(45.0, 360.0).quick(&[90.0, 180.0, 270.0, 360.0]),
                ],
            ),
            T::ClassA => (
                "class_a",
                "Class-A Pair",
                "Two surfaces that meet with the chosen continuity.",
                "Create Pair",
                vec![
                    len("crown_a", "First crown", Key::A, -2.5, 2.5).quick(&[-1.0, 0.0, 0.5, 1.0]),
                    len("crown_b", "Second crown", Key::B, -2.5, 2.5).quick(&[-1.0, 0.0, 0.5, 1.0]),
                    p("continuity", "Continuity", Key::C, Choice(&["None", "G0", "G1", "G2", "G3"])),
                    p("fair", "Smooth", Key::S, Toggle).help("Evens out the second surface"),
                ],
            ),
            T::Subd => {
                let mut params = vec![
                    p("topo", "Cage", Key::T, Choice(&["Pyramids", "Cube"])),
                    p("levels", "Levels", Key::L, Count).range(0.0, 2.0),
                    p("polynomial", "STEP-ready", Key::S, Toggle).help("Plain patches that STEP can hold, instead of exact ones"),
                ];
                if now.subd_topo != "cube" {
                    params.insert(1, p("valence", "Sides", Key::N, Count).range(3.0, 8.0));
                }
                ("subd", "SubD Cage", "A smooth body from a coarse cage.", "Create SubD", params)
            }
            T::Sdf => {
                let mut params = vec![
                    len("size", "Size", Key::D, 0.7, 3.0).quick(&[1.0, 1.5, 2.0, 3.0]),
                    p("mode", "Shape", Key::T, Choice(&["Sharp", "Gyroid"])),
                    p("res", "Fineness", Key::F, Count).range(16.0, 48.0).help("Higher takes longer"),
                ];
                if now.sdf_mode != "gyroid" {
                    params.push(p("blend_k", "Softness", Key::S, Number).range(0.0, 0.45));
                }
                ("sdf", "Field Mesh", "A mesh from a distance field.", "Create Mesh", params)
            }
            T::Mirror => {
                let mut params = vec![
                    p("plane", "Plane", Key::P, Choice(&["YZ", "XZ", "XY"])).help("Through the origin"),
                    p("keep_original", "Keep both", Key::K, Toggle),
                ];
                if now.mirror_keep {
                    params.push(p("union", "Join", Key::J, Toggle).help("Joins both halves into one solid"));
                }
                ("mirror", "Mirror", "Mirrors the selected bodies. Ctrl+click adds more.", "Mirror", params)
            }
            T::Array => {
                let round = now.array_radial;
                let mut params = vec![
                    p("count", "Count", Key::N, Count).range(2.0, if round { 24.0 } else { 16.0 }),
                    Param::new("type", "Pattern", Key::T, Choice(&["Round", "Straight"]), f64::from(u8::from(!round))),
                ];
                if round {
                    params.extend([
                        p("total_deg", "Angle", Key::D, Angle).range(15.0, 360.0).quick(&[90.0, 180.0, 270.0, 360.0]),
                        p("axis", "Axis", Key::A, Choice(&["X", "Y", "Z"])).help("Through the origin"),
                    ]);
                } else {
                    let step = |id, label, key| p(id, label, key, Length).range(-100.0, 100.0);
                    params.extend([
                        step("dx", "Step X", Key::X).quick(&[1.0, 2.0, 5.0, 10.0]),
                        step("dy", "Step Y", Key::Y).quick(&[1.0, 2.0, 5.0, 10.0]),
                        step("dz", "Step Z", Key::Z).quick(&[1.0, 2.0, 5.0, 10.0]),
                    ]);
                }
                ("pattern", "Pattern", "Repeats the selected bodies. Ctrl+click adds more.", "Create Pattern", params)
            }
            T::PlaneCut => {
                let middle = now.cut_pos.is_none();
                let mut params = vec![
                    p("axis", "Across", Key::A, Choice(&["X", "Y", "Z"])).help("The direction that the cut stands on"),
                    Param::toggle("middle", "In the middle", Key::M, middle).help("Stays in the middle if the body changes"),
                    p("keep", "Keep", Key::K, Choice(&["Both", "−", "+"])),
                ];
                // An old cut in the middle has no number to show.
                if !(middle && self.tool_feature.is_some()) {
                    let pos = Param::new("pos", "Position", Key::D, Length, self.cut_position());
                    params.insert(1, pos.range(-1000.0, 1000.0));
                }
                ("plane_cut", "Split", "Cuts the first selected body. Drag the yellow dot.", "Split", params)
            }
            T::Thicken => (
                "thicken",
                "Thicken",
                "Select an open surface.",
                "Thicken",
                vec![len("thickness", "Thickness", Key::D, 0.03, 3.0).quick(&[0.1, 0.2, 0.5, 1.0])],
            ),
            T::HoleWizard => {
                let wider = (now.hole_diameter + 0.12).clamp(0.12, 24.0);
                let size = Choice(&["Own", "M4", "M6", "M8", "M10"]);
                let mut params = vec![
                    len("diameter", "Bore Ø", Key::D, 0.08, 20.0).quick(&[0.25, 0.5, 1.0, 2.0]),
                    p("hole_type", "Type", Key::H, Choice(&["Plain", "Counterbore", "Countersink"])),
                    Param::new("size_of", "Screw", Key::S, size, now.screw() as f64),
                    p("through_all", "All through", Key::T, Toggle),
                ];
                if !now.hole_through_all {
                    params.push(len("depth", "Depth", Key::E, 0.05, 50.0).quick(&[0.5, 1.0, 2.0, 5.0]));
                }
                match now.hole_type.as_str() {
                    "counterbore" => params.extend([
                        len("cbore_diameter", "Head Ø", Key::B, wider, 24.0),
                        len("cbore_depth", "Head depth", Key::N, 0.03, 20.0),
                    ]),
                    "countersink" => params.extend([
                        len("csink_diameter", "Head Ø", Key::B, wider, 24.0),
                        p("csink_angle_deg", "Head angle", Key::A, Angle).range(30.0, 150.0).quick(&[82.0, 90.0, 100.0]),
                    ]),
                    _ => {}
                }
                params.extend([
                    len("offset_u", "Across", Key::U, -1000.0, 1000.0).quick(&[0.0]).help("From the middle of the face"),
                    len("offset_v", "Along", Key::V, -1000.0, 1000.0).quick(&[0.0]).help("From the middle of the face"),
                ]);
                ("hole", "Hole", "Click a flat face to put the hole there.", "Drill Hole", params)
            }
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
                params.extend([at("x", "Position X", Key::X), at("y", "Position Y", Key::Y), at("z", "Position Z", Key::Z)]);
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
        Some(Spec { tool: name, title: title.into(), hint, apply, params })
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
            "size_of" => {
                if let Some((_, [bore, head, depth, sink])) = (v as usize).checked_sub(1).and_then(|i| SCREWS.get(i)) {
                    (p.hole_diameter, p.hole_cbore_d, p.hole_cbore_depth, p.hole_csink_d) = (*bore, *head, *depth, *sink);
                }
            }
            "middle" => {
                let here = self.cut_position();
                self.params.cut_pos = (v < 0.5).then_some(here);
            }
            "pos" => p.cut_pos = Some(v),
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
                if tool == CreateTool::PlaneCut && id == "axis" {
                    self.params.cut_pos = None;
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
            CreateTool::Xnurbs => "xnurbs_patch",
            CreateTool::G2Fillet => match p.g2_mode.as_str() {
                "setback" => "create_setback_blend",
                "boss" => "create_fillet_boss",
                _ => "create_g2_fillet",
            },
            CreateTool::Revolve => "create_revolve",
            CreateTool::ClassA => "create_class_a",
            CreateTool::Subd => "create_subd",
            CreateTool::Sdf => "create_sdf",
            CreateTool::Mirror => "mirror",
            CreateTool::Array if p.array_radial => "array_radial",
            CreateTool::Array => "array_linear",
            CreateTool::PlaneCut => "plane_cut",
            CreateTool::Thicken => "thicken",
            CreateTool::HoleWizard => "hole_wizard",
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
                _ if DIALOG_ONLY.contains(&o.id) || (o.id == "pos" && p.cut_pos.is_none()) => continue,
                (_, Some(Slot::Word(word, _))) => format!("{word:?}"),
                (Kind::Toggle, _) => (o.value > 0.5).to_string(),
                (Kind::Count, _) => format!("{:.0}", o.value),
                _ if tool.is_curve() => format!("{:?}", o.value),
                _ => format!("{:.6}", o.value),
            };
            add(o.id, value);
        }
        if let Some(points) = self.drawn_points_json() {
            add("points3", points);
        } else if self.is_drawing() && !self.is_by_points() {
            for (name, v) in ["x", "y", "z"].into_iter().zip([p.pos_x, p.pos_y, p.pos_z]) {
                add(name, format!("{v:?}"));
            }
        }
        if let Some(old) = self.changed_json() {
            // What the dialog does not show stays as it was: bodies, faces, planes.
            let replaced = |name: &str| match tool {
                _ if tool.is_curve() => matches!(name, "ox" | "oy" | "oz"),
                CreateTool::PlaneCut => name == "pos",
                _ => false,
            };
            for (name, value) in json_fields(&old) {
                if !replaced(name) && fields.iter().all(|f| f.0 != name) {
                    fields.push((name.into(), value.into()));
                }
            }
        } else {
            match tool {
                CreateTool::HoleWizard => {
                    let (id, face, ..) = self.active_hole_frame()?;
                    add("id", id.to_string());
                    add("face_index", face.to_string());
                }
                CreateTool::PlaneCut | CreateTool::Thicken => add("id", ids[0].to_string()),
                _ if tool.needs_body() || tool.uses_curves() => add("ids", Self::ids_json(&ids)),
                _ => {}
            }
            let axes = self.drawn.axes.or(self.cplane.as_ref().map(|cp| [cp.u, cp.v, cp.n]));
            if let Some(axes) = axes.filter(|_| (tool.is_curve() && !self.is_by_points()) || tool.uses_curves()) {
                for (name, v) in ["u", "v", "n"].into_iter().zip(axes) {
                    for (axis, v) in [("x", v.x), ("y", v.y), ("z", v.z)] {
                        add(&format!("{name}{axis}"), format!("{v:?}"));
                    }
                }
                if let Some(cp) = self.cplane.as_ref().filter(|_| tool.uses_curves()) {
                    for (name, v) in [("ox", cp.origin.x), ("oy", cp.origin.y), ("oz", cp.origin.z)] {
                        add(name, format!("{v:.6}"));
                    }
                }
            }
        }
        let fields: Vec<_> = fields.iter().map(|(name, value)| format!("{name:?}:{value}")).collect();
        Some((ids, format!("{{{}}}", fields.join(","))))
    }

    /// Takes over the values of a command from the history.
    pub fn read_create(&mut self, tool: CreateTool, json: &str) {
        self.place_on_canvas = false;
        let (mut standard, op) = (ToolParams::default(), json_str(json, "op", ""));
        let from = &mut self.params;
        from.array_radial = op == "array_radial";
        from.g2_mode = match op.as_str() {
            "create_setback_blend" => "setback",
            "create_fillet_boss" => "boss",
            _ => "g2",
        }
        .into();
        from.loft_solid = op == "loft_solid";
        from.cut_pos = json_find_val(json, "pos").map(|_| json_f64(json, "pos", 0.0));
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
                if o.id == "type" || op == "loft_solid" {
                    continue;
                }
                if json_find_val(json, name).is_none() {
                    if let (Some(mut slot), Some(v)) = (self.params.slot(tool, o.id), standard.slot(tool, o.id)) {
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
    pub fn create_selection_line(&self, ui: &mut egui::Ui, theme: &StudioTheme, tool: CreateTool) {
        let ids = self.create_ids(tool);
        let many = |n: usize, one: &str| format!("Selected: {n} {one}{}", if n == 1 { "" } else { "s" });
        let text = match tool {
            CreateTool::HoleWizard if self.tool_feature.is_some() => {
                ids.first().map_or_else(String::new, |id| format!("On body #{id}"))
            }
            CreateTool::HoleWizard => match self.active_hole_frame() {
                Some((id, face, ..)) => format!("On body #{id}, face #{face}"),
                None => "No flat face to drill into".into(),
            },
            _ if tool.uses_curves() => many(ids.len(), "curve"),
            _ if tool.needs_body() && ids.is_empty() => "Select a body first".into(),
            CreateTool::Mirror | CreateTool::Array => many(ids.len(), "body").replace("bodys", "bodies"),
            CreateTool::PlaneCut | CreateTool::Thicken => format!("On body #{}", ids[0]),
            _ => return,
        };
        let color = if ids.is_empty() { GOLD } else { TEAL };
        ui.label(RichText::new(text).size(9.8).color(theme.readable_accent(color)));
    }

    // ------------------------------------------------------------------------------- viewport

    /// The directions of the plane that a curve is drawn on.
    fn curve_axes(&self) -> [DVec3; 2] {
        match (self.changed_json(), &self.cplane) {
            (Some(json), _) => ["u", "v"].map(|a| {
                let rest = if a == "u" { DVec3::X } else { DVec3::Y };
                let at = |axis: &str, or: f64| json_f64(&json, &format!("{a}{axis}"), or);
                DVec3::new(at("x", rest.x), at("y", rest.y), at("z", rest.z))
            }),
            _ if self.drawn.axes.is_some() => self.drawn.axes.map_or([DVec3::X, DVec3::Y], |[u, v, _]| [u, v]),
            (None, Some(cp)) => [cp.u, cp.v],
            _ => [DVec3::X, DVec3::Y],
        }
    }

    /// The handles of a creation tool that has measures to drag.
    pub fn create_handles(&self, tool: CreateTool) -> Vec<Handle> {
        if self.place_on_canvas || (tool.is_curve() && self.is_by_points()) {
            return Vec::new();
        }
        let (p, at) = (&self.params, self.pos());
        let [u, v] = self.curve_axes();
        // Both ends move, so that the measure grows twice as fast.
        let wide = |id, half: DVec3| Handle::along(id, at + half, half, 2.0);
        let out = |id, tip: DVec3, dir: DVec3| Handle::along(id, tip, dir, 1.0);
        let up = |h: f64| DVec3::Z * h;
        match tool {
            CreateTool::Box => vec![
                Handle::along("w", at + DVec3::X * (p.box_w * 0.5) + up(p.box_h * 0.5), DVec3::X, 2.0),
                Handle::along("d", at - DVec3::Y * (p.box_d * 0.5) + up(p.box_h * 0.5), -DVec3::Y, 2.0),
                out("h", at + up(p.box_h), DVec3::Z),
            ],
            CreateTool::Cylinder => vec![
                out("r", at + DVec3::X * p.cyl_r + up(p.cyl_h * 0.5), DVec3::X),
                out("h", at + up(p.cyl_h), DVec3::Z),
            ],
            CreateTool::Sphere => vec![out("r", at + DVec3::X * p.sph_r, DVec3::X)],
            CreateTool::Revolve => vec![
                out("base_r", at + DVec3::X * p.rev_base_r + up(p.rev_h * 0.11), DVec3::X),
                out("neck_r", at + DVec3::X * p.rev_neck_r + up(p.rev_h * 0.5), DVec3::X),
                out("h", at + up(p.rev_h), DVec3::Z),
            ],
            CreateTool::CurveSpline => vec![wide("len", u * (p.curve_len * 0.5))],
            CreateTool::CurveCircle => vec![out("r", at + u * p.curve_r, u)],
            CreateTool::CurveSlot => vec![wide("len", u * (p.curve_len * 0.5)), wide("w", v * (p.curve_w * 0.5))],
            CreateTool::CurveLine => match p.curve_subkind.as_str() {
                "arc" | "helix" => vec![out("r", at + u * p.curve_r, u)],
                "ellipse" => vec![out("r", at + u * p.curve_r, u), out("r2", at + v * p.curve_r2, v)],
                "polygon" => {
                    let turn = if p.curve_measure == "sides" { std::f64::consts::PI / p.curve_sides as f64 } else { 0.0 };
                    let dir = u * turn.cos() + v * turn.sin();
                    vec![out("r", at + dir * p.curve_r, dir)]
                }
                "line" => vec![wide("len", u * (p.curve_len * 0.5))],
                _ => vec![wide("w", u * (p.rect_w * 0.5)), wide("h", v * (p.rect_h * 0.5))],
            },
            CreateTool::PlaneCut if !self.create_ids(tool).is_empty() => {
                let (centre, dir) = self.cut_plane();
                vec![out("pos", centre, dir)]
            }
            CreateTool::Array if !p.array_radial && !self.create_ids(tool).is_empty() => {
                let c = self.compute_selection_pivot(&self.create_ids(tool));
                let step = [("dx", DVec3::X, p.array_step), ("dy", DVec3::Y, p.array_dy), ("dz", DVec3::Z, p.array_dz)];
                // Each from the end of the one before, so that none lies on another.
                let mut from = c;
                let mut handles = Vec::new();
                for (id, dir, d) in step {
                    if d.abs() > 1e-6 {
                        from += dir * d;
                        handles.push(Handle { foot: Some(from - dir * d), ..out(id, from, dir) });
                    }
                }
                handles
            }
            // A drilled body no longer has the face that the hole was put on.
            CreateTool::HoleWizard if self.tool_feature.is_none() => {
                let Some((_, _, at, u, _, normal, _)) = self.active_hole_frame() else { return Vec::new() };
                let mut handles = vec![Handle::along("diameter", at + u * (p.hole_diameter * 0.5), u, 2.0)];
                if !p.hole_through_all {
                    handles.push(Handle { foot: Some(at), ..out("depth", at - normal * p.hole_depth, -normal) });
                }
                handles
            }
            _ => Vec::new(),
        }
    }

    /// A point on the plane of the cut, and the direction it stands on.
    pub fn cut_plane(&self) -> (DVec3, DVec3) {
        let c = self.compute_selection_pivot(&self.create_ids(CreateTool::PlaneCut));
        let pos = self.cut_position();
        match self.params.plane_cut_axis.as_str() {
            "y" => (DVec3::new(c.x, pos, c.z), DVec3::Y),
            "z" => (DVec3::new(c.x, c.y, pos), DVec3::Z),
            _ => (DVec3::new(pos, c.y, c.z), DVec3::X),
        }
    }

    /// The point that the cursor means: a corner or middle nearby, a surface, or else the floor.
    fn point_under(&self, rect: Rect, pos: Pos2) -> Option<MeasurePoint> {
        let mut snap = self.snap.clone();
        snap.enabled ^= self.snap_switched;
        let on_bodies = crate::measure::SnapSettings { snap_grid: false, ..snap.clone() };
        if let Some(pt) = snap_3d_object_point(&self.doc, &self.cam, &self.last_vp, rect, pos, &on_bodies, None) {
            return Some(pt);
        }
        if let Some(p) = pick_surface_point(&self.doc, &self.cam, rect, pos) {
            let round = |v: f64| (v * 1e3).round() / 1e3;
            let pos = DVec3::new(round(p.x), round(p.y), round(p.z));
            return Some(MeasurePoint { pos, kind: MeasureSnapKind::Surface, body_id: None });
        }
        let (o, u, v, n) =
            self.cplane.as_ref().map_or((DVec3::ZERO, DVec3::X, DVec3::Y, DVec3::Z), |c| (c.origin, c.u, c.v, c.n));
        let (from, dir) = self.cam.ray(rect, pos);
        let t = (o - from).dot(n) / dir.dot(n);
        (t > 0.0 && t < 1e4).then(|| {
            let d = from + dir * t - o;
            let [a, b] = [u, v].map(|axis| {
                let d = d.dot(axis);
                if snap.snap_grid { snap.quantize_linear(d, false) } else { d }
            });
            MeasurePoint { pos: o + u * a + v * b, kind: MeasureSnapKind::Grid, body_id: None }
        })
    }

    /// Lets the new body follow the cursor until a click.
    pub fn place_with_pointer(&mut self, ctx: &egui::Context, rect: Rect, resp: &egui::Response, pos: Pos2, mods: Modifiers) {
        if !resp.hovered() {
            return;
        }
        ctx.set_cursor_icon(CursorIcon::Crosshair);
        self.active_snap_pt = self.point_under(rect, pos);
        if let Some(pt) = self.active_snap_pt {
            self.set_pos(self.create_tool, pt.pos);
        }
        if resp.clicked_by(egui::PointerButton::Primary) && self.active_snap_pt.take().is_some() {
            let tool = self.create_tool;
            if mods.shift {
                self.confirm_live_command();
                if let Some(tool) = tool.filter(|_| self.create_tool.is_none()) {
                    self.open_tool(tool);
                }
            } else {
                self.place_on_canvas = false;
            }
        }
    }

    /// Puts the body back while the cursor is on its way through the dialog.
    pub fn unplace(&mut self) {
        if self.place_on_canvas {
            self.active_snap_pt = None;
            if !self.is_drawing() {
                self.set_pos(self.create_tool, self.place_from);
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::live_command::can_reopen;
    use eframe::egui::{Event, PointerButton};

    const TOOLS: [CreateTool; 20] = [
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
        CreateTool::Xnurbs,
        CreateTool::G2Fillet,
        CreateTool::Revolve,
        CreateTool::ClassA,
        CreateTool::Subd,
        CreateTool::Sdf,
        CreateTool::Mirror,
        CreateTool::Array,
        CreateTool::PlaneCut,
        CreateTool::HoleWizard,
    ];

    /// A box beside the origin, selected.
    fn with_box() -> StudioApp {
        let mut app = StudioApp::new_headless();
        app.exec_cmd(r#"{"op":"preset","preset":"empty"}"#, false);
        app.exec_cmd(r#"{"op":"create_box","w":4,"d":4,"h":3,"x":6,"y":1,"z":0}"#, false);
        app.selected_ids = vec![app.doc.bodies[0].id];
        app
    }

    fn value(app: &StudioApp, id: &str) -> f64 {
        app.live_spec().unwrap().params.iter().find(|p| p.id == id).unwrap_or_else(|| panic!("no {id}")).value
    }

    /// Measures of all bodies that do not depend on the order of their points.
    fn shapes(app: &StudioApp) -> Vec<[f64; 5]> {
        let measure = |p: &DVec3| [1.0, p.x, p.y, p.z, p.x * p.y + p.y * p.z + p.length()];
        let add = |a: [f64; 5], b: [f64; 5]| std::array::from_fn(|i| a[i] + b[i]);
        app.doc.bodies.iter().map(|b| b.cache.positions.iter().map(measure).fold([0.0; 5], add)).collect()
    }

    /// Every combination of switches and choices that changes which options there are.
    fn variants(tool: CreateTool) -> Vec<Vec<(&'static str, f64)>> {
        let each = |id, n: usize| (0..n).map(|i| vec![(id, i as f64)]).collect();
        match tool {
            CreateTool::CurveLine => each("kind", 6),
            CreateTool::G2Fillet => each("type", 3),
            CreateTool::Array => each("type", 2),
            CreateTool::Subd => each("topo", 2),
            CreateTool::Sdf => each("mode", 2),
            CreateTool::Mirror => each("keep_original", 2),
            CreateTool::Loft => each("solid", 2),
            CreateTool::PlaneCut => vec![vec![("middle", 1.0)], vec![("middle", 0.0), ("pos", 6.5)]],
            CreateTool::HoleWizard => vec![
                vec![],
                vec![("hole_type", 1.0), ("through_all", 1.0)],
                vec![("hole_type", 2.0), ("depth", 1.5)],
            ],
            _ => vec![vec![]],
        }
    }

    #[test]
    fn every_creation_tool_runs_and_opens_again_with_its_values() {
        for tool in TOOLS {
            for variant in variants(tool) {
                let mut app = with_box();
                app.open_tool(tool);
                app.set_command_value("place", 0.0);
                for (id, v) in &variant {
                    app.set_command_value(id, *v);
                }
                let spec = app.live_spec().unwrap();
                for p in &spec.params {
                    assert_eq!(spec.params.iter().filter(|q| q.key == p.key).count(), 1, "{} {:?}", spec.tool, p.key);
                    assert!(p.quick.iter().all(|q| p.clamp(*q) == *q), "{} {}", spec.tool, p.id);
                    // Other values than the standard ones.
                    if matches!(p.kind, Kind::Length | Kind::Number | Kind::Angle) && p.id != "pos" {
                        app.set_command_value(p.id, p.clamp(p.value - 0.05));
                    }
                }
                let before: Vec<_> = app.live_spec().unwrap().params.iter().map(|p| (p.id, p.value)).collect();
                let steps = app.doc.features.len();
                app.confirm_live_command();
                assert!(!app.toast_err && app.create_tool.is_none(), "{tool:?} {variant:?}: {}", app.toast);
                assert_eq!(app.doc.features.len(), steps + 1);
                let step = app.doc.features.last().unwrap();
                assert!(can_reopen(step), "{tool:?}");
                let (step, json) = (step.id, step.recipe.to_command_json().unwrap());
                let shape = shapes(&app);

                // Something else in between must not matter.
                app.params = ToolParams::default();
                app.selected_ids.clear();
                app.reopen_feature(step);
                assert_eq!(app.create_tool, Some(tool));
                for (id, v) in before {
                    let now = app.live_spec().unwrap().params.iter().find(|p| p.id == id).map(|p| p.value);
                    // An unchanged cut in the middle has no number.
                    assert!(
                        id == "place" || now.map_or(id == "pos", |now| (now - v).abs() < 1e-5),
                        "{tool:?} {id}: {v} {now:?}"
                    );
                }
                app.confirm_live_command();
                assert!(!app.toast_err, "{tool:?} {variant:?}: {}\n{json}", app.toast);
                assert_eq!(app.doc.features.len(), steps + 1);
                let again = shapes(&app);
                let same = shape.len() == again.len()
                    && shape.iter().flatten().zip(again.iter().flatten()).all(|(a, b)| (a - b).abs() < 1e-2);
                assert!(same, "{tool:?} {variant:?} changed without being changed");
            }
        }
    }

    #[test]
    fn every_option_of_a_creation_tool_can_be_set() {
        for tool in TOOLS {
            for variant in variants(tool) {
                let mut app = with_box();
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
        let input = egui::RawInput { screen_rect: Some(rect), events, ..Default::default() };
        let mut out = ctx.run_ui(input, |ui| {
            let resp = ui.allocate_rect(rect, egui::Sense::click_and_drag());
            app.live_command_pointer(ui.ctx(), rect, &resp);
        });
        out.textures_delta.clear();
        app.build_viewport_frame(rect);
    }

    fn click(app: &mut StudioApp, ctx: &egui::Context, pos: Pos2, modifiers: Modifiers) {
        let button = |pressed| Event::PointerButton { pos, button: PointerButton::Primary, pressed, modifiers };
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
            crate::camera::project_to_screen(p, &app.last_vp, rect).unwrap().0
        };
        // On the floor, on the grid.
        let to = at(&app, DVec3::new(0.26, -1.0, 0.0));
        frame(&mut app, &ctx, vec![Event::PointerMoved(to)], Modifiers::NONE);
        frame(&mut app, &ctx, vec![Event::PointerMoved(to)], Modifiers::NONE);
        assert_eq!((value(&app, "x"), value(&app, "y"), value(&app, "z")), (0.25, -1.0, 0.5));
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
            let handle = app.create_handles(CreateTool::Box).into_iter().find(|h| h.id == id).unwrap();
            let on = |app: &StudioApp, p| crate::camera::project_to_screen(p, &app.last_vp, rect).unwrap().0;
            let (from, to) = (on(&app, handle.tip), on(&app, handle.tip + handle.dir.unwrap()));
            let before = value(&app, id);
            let button =
                |pos, pressed| Event::PointerButton { pos, button: PointerButton::Primary, pressed, modifiers: Modifiers::NONE };
            frame(&mut app, &ctx, vec![Event::PointerMoved(from)], Modifiers::NONE);
            frame(&mut app, &ctx, vec![button(from, true)], Modifiers::NONE);
            frame(&mut app, &ctx, vec![Event::PointerMoved(from + (to - from) * 0.5)], Modifiers::NONE);
            frame(&mut app, &ctx, vec![Event::PointerMoved(to)], Modifiers::NONE);
            frame(&mut app, &ctx, vec![button(to, false)], Modifiers::NONE);
            let grown = value(&app, id) - before;
            assert!((grown - handle.scale).abs() < 0.06, "{id} {grown}");
        }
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
        let json = app.doc.features.last().unwrap().recipe.to_command_json().unwrap();
        assert_eq!((json_f64(&json, "cx", 0.0), json_f64(&json, "count", 0.0)), (2.5, 4.0));
        assert_eq!(json_fields(r#"{"a":"x,}y", "b":[1,{"c":2}] ,"d":-1.5}"#), [("a", r#""x,}y""#), ("b", r#"[1,{"c":2}]"#), ("d", "-1.5")]);
    }
}
