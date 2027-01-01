//! The dialog, hotkeys, typing and on-model handle shared by all running commands.
//!
//! A command only lists its options ([`Param`]); everything else follows from that list. Each
//! option has a letter. Pressing it hands a number to the cursor, or steps a switch to its next
//! choice. `Tab` or a digit types an exact value or a formula, and the handle on the model drags
//! the most important number. The user can hide, reorder and re-letter the options and store
//! sets of values; all of that is kept in the preferences ([`CommandPrefs`]).

use eframe::egui::{
    self, Color32, CornerRadius, CursorIcon, DragValue, Event, FontId, Key, Modifiers, Pos2, Rect,
    RichText, Sense, Stroke, Vec2,
};
use kernel_math::DVec3;

use crate::app::{CreateTool, ModalAxis, ModalKind, ModalOp, StudioApp};
use crate::camera::{pick_curve_body, pick_edge, pick_surface, project_to_screen};
use crate::create_tools::create_tool;
use crate::curve_ops;
use crate::document::{BodyKind, json_bool, json_f64, json_str, json_u64, target_ids_from_json};
use crate::features::ParametricFeature;
use crate::live_preview::{Request, Status};
use crate::nodes::Node;
use crate::surface_panels::SurfaceToolParams;
use crate::theme::{
    GOLD, GREEN, ORANGE, StudioTheme, TEAL, VIOLET, accent_button, hairline, kbd_badge,
    soft_button, toggle_button, unit_drag,
};
use crate::workbenches::LengthUnit;

/// What kind of value an option has. All are stored as `f64`.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Kind {
    /// In model units.
    Length,
    /// In degrees.
    Angle,
    Number,
    Count,
    /// 0 or 1.
    Toggle,
    /// Index into the names.
    Choice(&'static [&'static str]),
}

impl Kind {
    fn is_number(self) -> bool {
        !matches!(self, Self::Toggle | Self::Choice(_))
    }
}

/// One option of a running command.
#[derive(Debug, Clone)]
pub struct Param {
    pub id: &'static str,
    pub label: &'static str,
    pub key: Key,
    pub kind: Kind,
    pub value: f64,
    pub min: f64,
    pub max: f64,
    /// Values offered as buttons.
    pub quick: &'static [f64],
    pub help: &'static str,
    /// Where something goes, which is different every time and so not kept.
    pub place: bool,
}

impl Param {
    pub fn new(id: &'static str, label: &'static str, key: Key, kind: Kind, value: f64) -> Self {
        let (min, max) = match kind {
            Kind::Toggle => (0.0, 1.0),
            Kind::Choice(names) => (0.0, names.len() as f64 - 1.0),
            _ => (f64::NEG_INFINITY, f64::INFINITY),
        };
        Self {
            id,
            label,
            key,
            kind,
            value,
            min,
            max,
            quick: &[],
            help: "",
            place: false,
        }
    }

    pub fn toggle(id: &'static str, label: &'static str, key: Key, on: bool) -> Self {
        Self::new(id, label, key, Kind::Toggle, f64::from(u8::from(on)))
    }

    pub fn range(self, min: f64, max: f64) -> Self {
        Self { min, max, ..self }
    }

    pub fn quick(self, quick: &'static [f64]) -> Self {
        Self { quick, ..self }
    }

    pub fn help(self, help: &'static str) -> Self {
        Self { help, ..self }
    }

    pub fn of_place(self) -> Self {
        Self {
            place: true,
            ..self
        }
    }

    pub fn clamp(&self, v: f64) -> f64 {
        let v = if matches!(self.kind, Kind::Length | Kind::Angle | Kind::Number) {
            v
        } else {
            v.round()
        };
        v.clamp(self.min, self.max)
    }

    /// The choice after (or before) the current one.
    pub fn step(&self, back: bool) -> f64 {
        let n = self.max + 1.0;
        (self.value + if back { n - 1.0 } else { 1.0 }).rem_euclid(n)
    }

    fn text(&self, unit: LengthUnit) -> String {
        match self.kind {
            Kind::Length => length_text(self.value, unit),
            Kind::Angle => format!("{:.1}°", self.value),
            Kind::Number => format!("{:.3}", self.value),
            Kind::Count => format!("{:.0}", self.value),
            Kind::Toggle => if self.value > 0.5 { "on" } else { "off" }.into(),
            Kind::Choice(names) => names.get(self.value as usize).copied().unwrap_or("").into(),
        }
    }
}

pub fn length_text(v: f64, unit: LengthUnit) -> String {
    format!("{:.3} {}", v * unit.factor(), unit.suffix())
}

/// A running command as the dialog shows it. The first number is the main one.
#[derive(Debug, Clone)]
pub struct Spec {
    pub tool: &'static str,
    pub title: String,
    pub hint: &'static str,
    pub apply: &'static str,
    pub params: Vec<Param>,
}

impl Spec {
    fn get(&self, id: &str) -> Option<&Param> {
        self.params.iter().find(|p| p.id == id)
    }

    fn main(&self) -> Option<&Param> {
        self.params.iter().find(|p| p.kind.is_number())
    }
}

/// A stored set of values.
#[derive(Debug, Clone, PartialEq)]
pub struct Preset {
    pub tool: String,
    pub name: String,
    pub values: Vec<(String, f64)>,
}

/// How the user has arranged the dialogs.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct CommandPrefs {
    /// Options (tool, option) moved under "More".
    pub hidden: Vec<(String, String)>,
    pub keys: Vec<(String, String, Key)>,
    /// Options of a tool from top to bottom, where changed.
    pub order: Vec<(String, Vec<String>)>,
    pub presets: Vec<Preset>,
}

impl CommandPrefs {
    /// Lines for the preferences file, each starting with `cmd.`.
    pub fn to_lines(&self) -> String {
        let mut out = String::new();
        for (t, p) in &self.hidden {
            out += &format!("cmd.hide={t}/{p}\n");
        }
        for (t, p, k) in &self.keys {
            out += &format!("cmd.key={t}/{p}/{}\n", k.name());
        }
        for (t, ids) in &self.order {
            out += &format!("cmd.order={t}/{}\n", ids.join(","));
        }
        for p in &self.presets {
            let values: Vec<_> = p.values.iter().map(|(id, v)| format!("{id}:{v}")).collect();
            out += &format!("cmd.preset={}/{}/{}\n", p.tool, p.name, values.join(","));
        }
        out
    }

    /// Reads one line of [`Self::to_lines`]. Lines that make no sense are ignored.
    pub fn read_line(&mut self, key: &str, value: &str) {
        let parts: Vec<&str> = value.split('/').collect();
        match (key, &parts[..]) {
            ("cmd.hide", [t, p]) => self.hidden.push(((*t).into(), (*p).into())),
            ("cmd.key", [t, p, k]) => {
                if let Some(k) = Key::from_name(k) {
                    self.keys.push(((*t).into(), (*p).into(), k));
                }
            }
            ("cmd.order", [t, ids]) => {
                self.order
                    .push(((*t).into(), ids.split(',').map(String::from).collect()));
            }
            ("cmd.preset", [t, name, values]) => {
                let values = values
                    .split(',')
                    .filter_map(|v| {
                        let (id, v) = v.split_once(':')?;
                        Some((
                            id.to_owned(),
                            v.parse::<f64>().ok().filter(|v| v.is_finite())?,
                        ))
                    })
                    .collect();
                self.presets.push(Preset {
                    tool: (*t).into(),
                    name: (*name).into(),
                    values,
                });
            }
            _ => {}
        }
    }

    fn is_hidden(&self, tool: &str, id: &str) -> bool {
        self.hidden.iter().any(|(t, p)| t == tool && p == id)
    }

    /// Puts the options in the user's order and gives them the user's letters.
    fn arrange(&self, spec: &mut Spec) {
        if let Some((_, order)) = self.order.iter().find(|(t, _)| t == spec.tool) {
            spec.params
                .sort_by_key(|p| order.iter().position(|id| id == p.id).unwrap_or(usize::MAX));
        }
        for p in &mut spec.params {
            if let Some((_, _, k)) = self
                .keys
                .iter()
                .find(|(t, id, _)| t == spec.tool && id == p.id)
            {
                p.key = *k;
            }
        }
    }

    /// Gives an option a new letter. An option that had it before takes the old one in return.
    fn rebind(&mut self, spec: &Spec, id: &str, key: Key) {
        let Some(old) = spec.get(id).map(|p| p.key) else {
            return;
        };
        let mut set = |id: &str, key: Key| {
            self.keys.retain(|(t, p, _)| !(t == spec.tool && p == id));
            self.keys.push((spec.tool.into(), id.into(), key));
        };
        if let Some(other) = spec.params.iter().find(|p| p.key == key && p.id != id) {
            set(other.id, old);
        }
        set(id, key);
    }

    fn move_up(&mut self, spec: &Spec, id: &str) {
        let mut ids: Vec<String> = spec.params.iter().map(|p| p.id.to_owned()).collect();
        if let Some(i) = ids.iter().position(|x| x == id).filter(|i| *i > 0) {
            ids.swap(i, i - 1);
        }
        self.order.retain(|(t, _)| t != spec.tool);
        self.order.push((spec.tool.into(), ids));
    }

    fn forget(&mut self, tool: &str) {
        self.hidden.retain(|(t, _)| t != tool);
        self.keys.retain(|(t, _, _)| t != tool);
        self.order.retain(|(t, _)| t != tool);
    }
}

/// A number that follows the cursor.
#[derive(Debug, Clone)]
struct Armed {
    id: &'static str,
    /// Where the cursor was, and the value there.
    from: Option<Pos2>,
    start: f64,
    /// The command was just started and a click finishes it.
    first: bool,
    /// The handle is held.
    held: bool,
}

#[derive(Debug, Clone)]
struct Typing {
    id: &'static str,
    text: String,
    error: bool,
}

/// State of the running command besides its values.
#[derive(Debug, Default)]
pub struct LiveCommand {
    tool: Option<&'static str>,
    /// Values when the command was started.
    opened: Vec<(&'static str, f64)>,
    armed: Option<Armed>,
    typing: Option<Typing>,
    arranging: bool,
    /// Only the title is shown.
    folded: bool,
    rebinding: Option<&'static str>,
    more: bool,
    preset_name: String,
    /// Place of the dialog, and whether the user put it there.
    pos: Option<(Pos2, bool)>,
    /// Values of the last finished command of each tool.
    last: Vec<(&'static str, Vec<(&'static str, f64)>)>,
}

/// The handle on the model.
#[derive(Debug, Clone)]
pub struct Handle {
    /// The option that it changes.
    pub id: &'static str,
    pub foot: Option<DVec3>,
    pub tip: DVec3,
    /// Direction in which the number grows, by `scale` times the distance moved.
    pub dir: Option<DVec3>,
    pub scale: f64,
}

impl Handle {
    /// A handle that moves along `dir`, which may have any length.
    pub fn along(id: &'static str, tip: DVec3, dir: DVec3, scale: f64) -> Self {
        let dir = (dir.length() > 1e-9).then(|| dir.normalize());
        Self {
            id,
            foot: None,
            tip,
            dir,
            scale,
        }
    }
}

const AXES: [ModalAxis; 7] = [
    ModalAxis::Free,
    ModalAxis::X,
    ModalAxis::Y,
    ModalAxis::Z,
    ModalAxis::Xy,
    ModalAxis::Yz,
    ModalAxis::Xz,
];
const XYZ: [ModalAxis; 3] = [ModalAxis::X, ModalAxis::Y, ModalAxis::Z];
const SCALE_AXES: [ModalAxis; 4] = [ModalAxis::Xyz, ModalAxis::X, ModalAxis::Y, ModalAxis::Z];

fn axis_param(axes: &[ModalAxis], names: &'static [&'static str], axis: ModalAxis) -> Param {
    let at = axes.iter().position(|a| *a == axis).unwrap_or(0);
    Param::new("axis", "Axis", Key::A, Kind::Choice(names), at as f64)
        .help("X, Y and Z also work directly")
}

/// The displacement of `d` along an axis or in both directions of a plane.
fn along(axis: ModalAxis, d: f64) -> DVec3 {
    match axis {
        ModalAxis::Y => DVec3::new(0.0, d, 0.0),
        ModalAxis::Z => DVec3::new(0.0, 0.0, d),
        ModalAxis::Xy => DVec3::new(d, d, 0.0),
        ModalAxis::Xz => DVec3::new(d, 0.0, d),
        ModalAxis::Yz => DVec3::new(0.0, d, d),
        _ => DVec3::new(d, 0.0, 0.0),
    }
}

/// The surface tool that makes a command.
fn surface_tool(json: &str) -> Option<CreateTool> {
    Some(match json_str(json, "op", "").as_str() {
        "surface_fillet" => CreateTool::SurfaceFillet,
        "freeform_blend" => CreateTool::FreeformBlend,
        "tube_offset" => CreateTool::TubeOffset,
        "corner_blend" => CreateTool::CornerBlend,
        "fill_surface" => CreateTool::FillSurface,
        _ => return None,
    })
}

/// The modal that makes a command. `None` also if the modal lacks some of its options.
fn modal_from_json(json: &str) -> Option<ModalKind> {
    let body_id = json_u64(json, "id", 0);
    let num = |key: &str| json_f64(json, key, 0.0);
    Some(match json_str(json, "op", "").as_str() {
        "extrude_curve" => ModalKind::ExtrudeCurve {
            body_id,
            depth: num("depth"),
            draft_deg: num("draft_deg"),
            both: json_bool(json, "symmetric", false),
            ends: json_bool(json, "solid", true),
        },
        "pipe" => ModalKind::Pipe {
            body_id: json_u64(json, "curve_id", body_id),
            radius: num("radius"),
            ends: json_bool(json, "solid", true),
        },
        "offset_curve" => ModalKind::OffsetCurve {
            body_id,
            distance: num("distance"),
        },
        _ => return None,
    })
}

/// The name of a command, such as "Trim curve" for `trim_curve`.
fn op_title(op: &str) -> String {
    let plain = match op {
        "translate" => "move",
        "move_cv" => "move points",
        "array_linear" | "array_radial" => "pattern",
        "apply" => "fixed shape",
        op => op.strip_prefix("create_").unwrap_or(op),
    };
    let mut text = plain.replace('_', " ");
    if let Some(first) = text.get_mut(..1) {
        first.make_ascii_uppercase();
    }
    text
}

/// The name of the tool that made this step.
pub fn step_title(feature: &ParametricFeature) -> String {
    let json = feature.recipe.command().unwrap_or_default().to_owned();
    if let Some(kind) = modal_from_json(&json) {
        return kind.spec().title;
    }
    match surface_tool(&json) {
        Some(tool) => SurfaceToolParams::default()
            .spec(tool)
            .map_or_else(String::new, |s| s.title),
        None => op_title(&feature.op),
    }
}

/// Whether the tool of this step has a live dialog. Values bound to formulas need the editor.
pub fn can_reopen(feature: &ParametricFeature) -> bool {
    !feature.has_fx_bindings()
        && !feature.suppressed
        && feature
            .recipe
            .command()
            .map(str::to_owned)
            .is_some_and(|j| {
                modal_from_json(&j).is_some()
                    || surface_tool(&j).is_some()
                    || create_tool(&j).is_some()
            })
}

impl ModalKind {
    fn spec(&self) -> Spec {
        use Kind::{Angle, Length, Number};
        let (tool, title, hint, apply, params): (_, String, _, _, _) = match self {
            Self::Move { axis, value, .. } | Self::MoveCv { axis, value, .. } => {
                let cv = matches!(self, Self::MoveCv { .. });
                (
                    if cv { "move_cv" } else { "move" },
                    if cv { "Move Control Points" } else { "Move" }.into(),
                    "Follows the cursor. Click places it.",
                    "Move",
                    vec![
                        Param::new("distance", "Distance", Key::D, Length, *value)
                            .quick(&[-1.0, -0.5, 0.5, 1.0, 2.0]),
                        axis_param(&AXES, &["Free", "X", "Y", "Z", "XY", "YZ", "XZ"], *axis),
                    ],
                )
            }
            Self::Rotate { axis, deg, .. } => (
                "rotate",
                "Rotate".into(),
                "Follows the cursor. Click keeps it.",
                "Rotate",
                vec![
                    Param::new("angle", "Angle", Key::D, Angle, *deg)
                        .range(-360.0, 360.0)
                        .quick(&[15.0, 30.0, 45.0, 90.0, 180.0]),
                    axis_param(&XYZ, &["X", "Y", "Z"], *axis),
                ],
            ),
            Self::Scale { axis, factor, .. } => (
                "scale",
                "Scale".into(),
                "Follows the cursor. Click keeps it.",
                "Scale",
                vec![
                    Param::new("factor", "Factor", Key::D, Number, *factor)
                        .range(0.05, 20.0)
                        .quick(&[0.5, 0.75, 1.25, 1.5, 2.0]),
                    axis_param(&SCALE_AXES, &["All", "X", "Y", "Z"], *axis),
                ],
            ),
            Self::ExtrudeCurve {
                depth,
                draft_deg,
                both,
                ends,
                ..
            } => (
                "extrude",
                "Extrude".into(),
                "Drag the yellow dot to set the depth.",
                "Extrude",
                vec![
                    Param::new("depth", "Depth", Key::D, Length, *depth)
                        .range(-1e4, 1e4)
                        .quick(&[0.5, 1.0, 2.0, 4.0]),
                    Param::new("draft", "Taper", Key::A, Angle, *draft_deg)
                        .range(0.0, 80.0)
                        .quick(&[0.0, 2.0, 5.0]),
                    Param::toggle("both", "Both ways", Key::B, *both)
                        .help("Half of the depth to each side"),
                    Param::toggle("ends", "Close ends", Key::E, *ends).help("Closed curves only"),
                ],
            ),
            Self::Pipe { radius, ends, .. } => (
                "pipe",
                "Pipe".into(),
                "A tube along the curve.",
                "Create Pipe",
                vec![
                    Param::new("radius", "Radius", Key::D, Length, *radius)
                        .range(0.001, 1e3)
                        .quick(&[0.15, 0.25, 0.4, 0.75]),
                    Param::toggle("ends", "Close ends", Key::E, *ends),
                ],
            ),
            Self::OffsetCurve { distance, .. } => (
                "offset",
                "Offset Curve".into(),
                "Negative values go to the other side.",
                "Create Offset",
                vec![
                    Param::new("distance", "Distance", Key::D, Length, *distance)
                        .range(-1e4, 1e4)
                        .quick(&[-0.5, -0.25, 0.25, 0.5, 1.0]),
                ],
            ),
        };
        Spec {
            tool,
            title,
            hint,
            apply,
            params,
        }
    }

    fn set(&mut self, id: &str, v: f64) {
        let at = v.max(0.0) as usize;
        match self {
            Self::Move {
                axis, vec, value, ..
            }
            | Self::MoveCv {
                axis, vec, value, ..
            } => {
                if id == "axis" {
                    *axis = AXES.get(at).copied().unwrap_or(ModalAxis::Free);
                } else {
                    *value = v;
                }
                // A free move keeps its direction.
                *vec = if *axis == ModalAxis::Free && vec.length() > 1e-9 {
                    vec.normalize() * *value
                } else {
                    along(*axis, *value)
                };
            }
            Self::Rotate { axis, deg, .. } => match id {
                "axis" => *axis = XYZ.get(at).copied().unwrap_or(ModalAxis::Z),
                _ => *deg = v,
            },
            Self::Scale { axis, factor, .. } => match id {
                "axis" => *axis = SCALE_AXES.get(at).copied().unwrap_or(ModalAxis::Xyz),
                _ => *factor = v,
            },
            Self::ExtrudeCurve {
                depth,
                draft_deg,
                both,
                ends,
                ..
            } => match id {
                "draft" => *draft_deg = v,
                "both" => *both = v > 0.5,
                "ends" => *ends = v > 0.5,
                _ => *depth = v,
            },
            Self::Pipe { radius, ends, .. } => match id {
                "ends" => *ends = v > 0.5,
                _ => *radius = v,
            },
            Self::OffsetCurve { distance, .. } => *distance = v,
        }
    }

    /// Bodies the command works on.
    fn bodies(&self) -> Vec<u64> {
        match self {
            Self::Move { ids, .. } | Self::Rotate { ids, .. } | Self::Scale { ids, .. } => {
                ids.clone()
            }
            Self::MoveCv { body_id, .. }
            | Self::ExtrudeCurve { body_id, .. }
            | Self::Pipe { body_id, .. }
            | Self::OffsetCurve { body_id, .. } => vec![*body_id],
        }
    }
}

impl StudioApp {
    /// The running command with the user's arrangement, if there is one.
    pub fn live_spec(&self) -> Option<Spec> {
        let mut spec = match (&self.modal, self.create_tool) {
            (Some(m), _) => m.kind.spec(),
            (None, Some(tool)) => self
                .params
                .surf
                .spec(tool)
                .or_else(|| self.create_spec(tool))?,
            _ => return None,
        };
        if matches!(spec.tool, "rotate" | "scale") {
            const PIVOTS: &[&str] = &["Middle", "First", "Last", "Origin", "Picked"];
            let pivot = Param::new(
                "pivot",
                "Pivot",
                Key::P,
                Kind::Choice(PIVOTS),
                self.pivot_mode as f64,
            )
            .help("The point that stays in place");
            spec.params.push(pivot);
        }
        if let Some(step) = self.changed_step() {
            // Counted like in the list of its object.
            let bodies = &self.doc.features[step].effect;
            let body = bodies
                .made
                .iter()
                .chain(&bodies.changed)
                .find(|id| self.doc.bodies.iter().any(|b| b.id == **id));
            let nodes = body.map(|id| self.doc.nodes_of(*id)).unwrap_or_default();
            let n = nodes.iter().position(|n| n.index == step).unwrap_or(step);
            spec.title = format!("{} · node {}", spec.title, n + 1);
            spec.hint = "Changes this step of the history. The later ones follow.";
            spec.apply = "Update";
        }
        self.prefs.commands.arrange(&mut spec);
        Some(spec)
    }

    /// The feature that the running command changes.
    fn changed_feature(&self) -> Option<u64> {
        match &self.modal {
            Some(m) => m.feature,
            None => self.create_tool.and(self.tool_feature),
        }
    }

    fn changed_step(&self) -> Option<usize> {
        let id = self.changed_feature()?;
        self.doc.features.iter().position(|f| f.id == id)
    }

    /// The command of the step that the running one changes.
    pub fn changed_json(&self) -> Option<String> {
        self.doc.features[self.changed_step()?]
            .recipe
            .command()
            .map(str::to_owned)
    }

    /// Opens the tool of a step in the history again, with the values it was made with.
    pub fn reopen_feature(&mut self, id: u64) {
        let Some(feature) = self.doc.features.iter().find(|f| f.id == id) else {
            return;
        };
        if !can_reopen(feature) {
            self.open_feature_editor(id);
            return;
        }
        let Some(json) = feature.recipe.command().map(str::to_owned) else {
            return;
        };
        self.cancel_modal(true);
        self.create_tool = None;
        self.measure.active = false;
        self.editing_feature_id = None;
        self.live.tool = None;
        if let Some(kind) = modal_from_json(&json) {
            self.modal = Some(ModalOp {
                kind,
                start_pos: self.last_pointer,
                focus_num: false,
                feature: Some(id),
            });
        } else if let Some(tool) = surface_tool(&json) {
            self.open_tool(tool);
            self.params.surf.read(tool, &json);
            self.tool_feature = Some(id);
        } else if let Some(tool) = create_tool(&json) {
            self.open_tool(tool);
            self.tool_feature = Some(id);
            self.read_create(tool, &json);
        }
    }

    /// The nodes of the selected objects. `None` without a selection, for all steps.
    pub fn shown_nodes(&self) -> Option<Vec<Node>> {
        (!self.selected_ids.is_empty()).then(|| self.doc.nodes_of_all(&self.selected_ids))
    }

    /// What to call the selection.
    pub fn selected_name(&self) -> String {
        match self.selected_ids.as_slice() {
            [id] => self
                .doc
                .bodies
                .iter()
                .find(|b| b.id == *id)
                .map_or_else(String::new, |b| b.name.clone()),
            ids => format!("{} objects", ids.len()),
        }
    }

    pub fn remove_node(&mut self, step: u64) {
        let result = self.doc.remove_node(step, &self.eng.formulas);
        self.node_changed(result);
    }

    pub fn apply_node(&mut self, step: u64, body: u64) {
        let result = self.doc.apply_node(step, body, &self.eng.formulas);
        self.node_changed(result);
    }

    fn node_changed(&mut self, result: Result<String, String>) {
        // A running dialog may belong to a step that is gone.
        self.cancel_modal(true);
        self.create_tool = None;
        self.sync_doc_changed();
        match result {
            Ok(message) => {
                let broken = message.contains("no longer work");
                self.set_toast(message, broken);
            }
            Err(e) => self.set_toast(e, true),
        }
    }

    /// Gives a step of the history a new command, as one undoable change.
    pub fn change_feature(&mut self, id: u64, json: &str) -> bool {
        let mut doc = self.doc.clone();
        doc.push_feature_edit_undo("feature_edit", "Edit step");
        match doc.change_feature(id, json, &self.eng.formulas) {
            Ok(message) => {
                self.doc = doc;
                self.sync_doc_changed();
                self.set_toast(message, false);
                true
            }
            Err(e) => {
                self.set_toast(e, true);
                false
            }
        }
    }

    /// The document command of a modal, turning and scaling around the chosen pivot.
    pub fn command_json(&self, kind: &ModalKind) -> Option<String> {
        let json = Self::modal_json(kind)?;
        Some(match kind {
            ModalKind::Rotate { pivot: p, .. } | ModalKind::Scale { pivot: p, .. }
                if self.pivot_mode != 0 =>
            {
                let rest = json.trim_end_matches('}');
                format!(
                    r#"{rest},"px":{:.6},"py":{:.6},"pz":{:.6}}}"#,
                    p.x, p.y, p.z
                )
            }
            _ => json,
        })
    }

    /// The name of the running command.
    pub fn live_tool(&self) -> Option<&'static str> {
        self.live_spec().map(|s| s.tool)
    }

    pub fn set_command_value(&mut self, id: &str, value: f64) {
        let Some(p) = self.live_spec().and_then(|s| s.get(id).cloned()) else {
            return;
        };
        let value = p.clamp(value);
        if id == "pivot" {
            self.set_pivot_mode(value as usize);
            return;
        }
        match &mut self.modal {
            Some(m) => m.kind.set(id, value),
            None => {
                if let Some(tool) = self.create_tool {
                    if self.params.surf.spec(tool).is_some() {
                        self.params.surf.set(tool, id, value);
                    } else {
                        self.set_create_value(tool, id, value);
                    }
                }
            }
        }
    }

    /// Starts afresh when another command runs than in the last frame.
    fn sync_live_command(&mut self) -> Option<Spec> {
        let spec = self.live_spec();
        let tool = spec.as_ref().map(|s| s.tool);
        if tool != self.live.tool {
            let old = std::mem::take(&mut self.live);
            self.live = LiveCommand {
                tool,
                last: old.last,
                folded: old.folded,
                pos: old.pos.filter(|p| p.1),
                ..Default::default()
            };
            if let Some(spec) = &spec {
                self.live.opened = spec
                    .params
                    .iter()
                    .filter(|p| !p.place)
                    .map(|p| (p.id, p.value))
                    .collect();
                // Moving, turning and scaling follow the cursor at once. Elsewhere that would
                // change the value on the way to the dialog.
                if self.moves_with_pointer()
                    && let Some(p) = spec.main()
                {
                    self.live.armed = Some(Armed {
                        id: p.id,
                        from: None,
                        start: p.value,
                        first: true,
                        held: false,
                    });
                }
            }
        }
        if let Some(m) = &mut self.modal
            && std::mem::take(&mut m.focus_num)
            && let Some(p) = spec.as_ref().and_then(Spec::main)
        {
            self.live.typing = Some(Typing {
                id: p.id,
                text: String::new(),
                error: false,
            });
        }
        spec
    }

    // ------------------------------------------------------------------------------- keyboard

    /// Handles the keys of this frame for the running command and returns those it does not use.
    pub fn live_command_keys(&mut self, ctx: &egui::Context) -> Vec<Key> {
        let (events, mods) = ctx.input(|i| (i.events.clone(), i.modifiers));
        let mut rest = Vec::new();
        for event in events {
            if self.sync_live_command().is_none() {
                if let Event::Key {
                    key, pressed: true, ..
                } = event
                {
                    rest.push(key);
                }
                continue;
            }
            match event {
                Event::Text(text) if !mods.ctrl && !mods.command && !mods.alt => {
                    self.live_text(&text)
                }
                Event::Key {
                    key,
                    pressed: true,
                    modifiers,
                    ..
                } => {
                    if !self.live_key(key, modifiers) {
                        rest.push(key);
                    }
                    if key == Key::Tab {
                        // Keep egui from moving the focus to a button.
                        ctx.memory_mut(|m| m.move_focus(egui::FocusDirection::None));
                    }
                }
                _ => {}
            }
        }
        rest
    }

    fn live_text(&mut self, text: &str) {
        if let Some(t) = &mut self.live.typing {
            t.text += text;
            t.error = false;
        } else if self.axis_digits() && matches!(text, "1" | "2" | "3") {
            // These lock an axis.
        } else if self.live.rebinding.is_none()
            && text.starts_with(|c: char| c.is_ascii_digit() || matches!(c, '.' | '-'))
        {
            self.start_typing(text);
        }
    }

    /// Types into the number that follows the cursor, or else into the main one.
    fn start_typing(&mut self, text: &str) {
        let Some(spec) = self.live_spec() else { return };
        let armed = self.live.armed.as_ref().and_then(|a| spec.get(a.id));
        if let Some(p) = armed.or(spec.main()) {
            self.live.typing = Some(Typing {
                id: p.id,
                text: text.into(),
                error: false,
            });
        }
    }

    /// Takes over the typed value. `false` if it cannot be read.
    fn finish_typing(&mut self) -> bool {
        let Some(t) = self.live.typing.take() else {
            return true;
        };
        if t.text.trim().is_empty() {
            return true;
        }
        let length = self
            .live_spec()
            .and_then(|s| s.get(t.id).map(|p| p.kind == Kind::Length));
        match self.eng.formulas.eval_expr(&t.text) {
            Ok(v) => {
                let scale = if length == Some(true) {
                    self.eng.unit.factor()
                } else {
                    1.0
                };
                let v = v / scale;
                if self.is_drawing() {
                    self.typed_while_drawing(t.id, v);
                } else {
                    self.set_command_value(t.id, v);
                }
                // The cursor must not change what was typed.
                self.live.armed = None;
                true
            }
            Err(_) => {
                self.live.typing = Some(Typing { error: true, ..t });
                false
            }
        }
    }

    /// Returns whether the command uses the key.
    fn live_key(&mut self, key: Key, mods: Modifiers) -> bool {
        let Some(spec) = self.live_spec() else {
            return false;
        };
        if let Some(id) = self.live.rebinding {
            self.live.rebinding = None;
            let letter =
                key.name().len() == 1 && key.name().starts_with(|c: char| c.is_ascii_alphabetic());
            if letter {
                self.prefs.commands.rebind(&spec, id, key);
                self.persist_prefs();
            }
            return true;
        }
        if let Some(t) = &mut self.live.typing {
            match key {
                Key::Backspace => {
                    t.text.pop();
                    t.error = false;
                }
                Key::Enter => {
                    self.finish_typing();
                }
                Key::Escape => self.live.typing = None,
                Key::Tab => {
                    // On to the next number.
                    let from = spec.params.iter().position(|p| p.id == t.id).unwrap_or(0);
                    if self.finish_typing() {
                        let n = spec.params.len();
                        let next = (1..=n)
                            .map(|k| &spec.params[(from + k) % n])
                            .find(|p| p.kind.is_number());
                        self.live.typing = next.map(|p| Typing {
                            id: p.id,
                            text: String::new(),
                            error: false,
                        });
                    }
                }
                _ => {}
            }
            return true;
        }
        if mods.ctrl || mods.command || mods.alt {
            return false;
        }
        if self.is_drawing() {
            match key {
                Key::Backspace => {
                    self.undo_drawn();
                    return true;
                }
                Key::Escape if self.undo_drawn() => {
                    self.drawn = Default::default();
                    return true;
                }
                _ => {}
            }
        }
        match key {
            Key::Enter => {
                self.confirm_live_command();
                return true;
            }
            Key::Escape => {
                if let Some(a) = self.live.armed.take_if(|a| !a.first) {
                    self.set_command_value(a.id, a.start);
                    return true;
                }
                // The general handling closes the command.
                return false;
            }
            Key::Tab => {
                self.start_typing("");
                return true;
            }
            Key::Space => {
                self.live.folded ^= true;
                return true;
            }
            Key::Num1 | Key::Num2 | Key::Num3 if self.axis_digits() => {
                self.lock_axis(&spec, key as usize - Key::Num1 as usize, mods.shift);
                return true;
            }
            _ => {}
        }
        if let Some(p) = spec.params.iter().find(|p| p.key == key) {
            self.use_param(p, mods.shift);
            return true;
        }
        if let (Some(Kind::Choice(names)), Key::X | Key::Y | Key::Z) =
            (spec.get("axis").map(|p| p.kind), key)
        {
            let name = match (key, mods.shift) {
                (Key::X, false) => "X",
                (Key::Y, false) => "Y",
                (Key::Z, false) => "Z",
                (Key::X, true) => "YZ",
                (Key::Y, true) => "XZ",
                _ => "XY",
            };
            if let Some(i) = names.iter().position(|n| *n == name) {
                self.set_command_value("axis", i as f64);
            }
            return true;
        }
        false
    }

    /// Whether `1`, `2` and `3` stand for the axes.
    fn axis_digits(&self) -> bool {
        self.prefs.skeema_keys && self.live_spec().is_some_and(|s| s.get("axis").is_some())
    }

    /// Locks to an axis, or frees it again. `more` adds or removes it, so that two make a plane.
    fn lock_axis(&mut self, spec: &Spec, axis: usize, more: bool) {
        let Some(p) = spec.get("axis") else { return };
        let Kind::Choice(names) = p.kind else { return };
        let now = names.get(p.value as usize).copied().unwrap_or("");
        let letter = ["X", "Y", "Z"][axis];
        let next: String = match more {
            true => ["X", "Y", "Z"]
                .into_iter()
                .filter(|l| now.contains(l) != (*l == letter))
                .collect(),
            false if now == letter => String::new(),
            false => letter.into(),
        };
        // All three or none leave it free. Turning always needs one.
        let place = names
            .iter()
            .position(|n| *n == next)
            .or(names[0].ne("X").then_some(0));
        if let Some(i) = place {
            self.set_command_value("axis", i as f64);
        }
    }

    /// Hands a number to the cursor, or steps a switch.
    fn use_param(&mut self, p: &Param, back: bool) {
        if p.kind.is_number() && self.is_drawing() {
            // The cursor is busy with the curve.
            self.live.typing = Some(Typing {
                id: p.id,
                text: String::new(),
                error: false,
            });
        } else if p.kind.is_number() {
            // It stays where it is now, so that the cursor can change something else.
            self.place_on_canvas = false;
            let again = self
                .live
                .armed
                .as_ref()
                .is_some_and(|a| a.id == p.id && !a.first);
            self.live.armed = (!again).then_some(Armed {
                id: p.id,
                from: None,
                start: p.value,
                first: false,
                held: false,
            });
        } else {
            self.set_command_value(p.id, p.step(back));
        }
    }

    // ------------------------------------------------------------------------------- confirming

    /// The command as it would run now. `None` if it would change nothing.
    fn live_json(&self) -> Option<(Vec<u64>, String)> {
        if let Some(m) = &self.modal {
            return Some((m.kind.bodies(), self.command_json(&m.kind)?));
        }
        let tool = self.create_tool?;
        if self.is_drawing() && !self.is_drawn() {
            return None;
        }
        if self.params.surf.spec(tool).is_none() {
            return self.create_json(tool);
        }
        let ids = self.command_ids();
        let json = self.params.surf.json(tool, &Self::ids_json(&ids))?;
        (!ids.is_empty()).then_some((ids, json))
    }

    /// The bodies of the running surface tool: the selection, or those of the step it changes.
    fn command_ids(&self) -> Vec<u64> {
        self.changed_json().map_or_else(
            || self.selected_ids.clone(),
            |json| target_ids_from_json(&json),
        )
    }

    pub fn confirm_live_command(&mut self) {
        let typed = self.live.typing.is_some();
        if !self.finish_typing() {
            return;
        }
        if self.is_drawing() {
            if !typed {
                self.end_drawn();
            }
            return;
        }
        let Some(spec) = self.live_spec() else { return };
        let ok = if self.modal.is_some() {
            self.confirm_modal();
            self.modal.is_none()
        } else {
            let Some((_, json)) = self.live_json() else {
                self.set_toast("Select something for this command first", true);
                return;
            };
            let (step, tool) = (self.changed_feature(), self.create_tool);
            let ok = match step {
                Some(id) => self.change_feature(id, &json),
                None => self.exec_cmd(&json, false),
            };
            if ok {
                self.create_tool = None;
                self.place_on_canvas = false;
                self.active_snap_pt = None;
                self.drawn = Default::default();
            }
            if ok
                && step.is_none()
                && !matches!(
                    tool,
                    Some(
                        CreateTool::Mirror
                            | CreateTool::Array
                            | CreateTool::ExtendCurve
                            | CreateTool::RoundCurves
                    )
                )
                && let Some(last) = self.doc.bodies.last()
            {
                self.select_body(last.id, false);
            }
            ok
        };
        if ok {
            self.live.last.retain(|(t, _)| *t != spec.tool);
            self.live.last.push((
                spec.tool,
                spec.params
                    .iter()
                    .filter(|p| !p.place)
                    .map(|p| (p.id, p.value))
                    .collect(),
            ));
        } else {
            // Stay open, so that another value can be tried, and keep this one until then.
            self.live.armed = None;
        }
    }

    fn cancel_live_command(&mut self) {
        if self.modal.is_some() {
            self.cancel_modal(false);
        } else {
            self.create_tool = None;
            self.place_on_canvas = false;
            self.active_snap_pt = None;
        }
    }

    // ------------------------------------------------------------------------------- pointer

    /// Lets the running command use the pointer in the viewport. Returns whether it did.
    pub fn live_command_pointer(
        &mut self,
        ctx: &egui::Context,
        rect: Rect,
        resp: &egui::Response,
    ) -> bool {
        let Some(spec) = self.sync_live_command() else {
            return false;
        };
        let modal = self.modal.is_some();
        let mods = ctx.input(|i| i.modifiers);
        self.snap_switched = mods.ctrl || mods.command;
        let Some(pos) = ctx.input(|i| i.pointer.interact_pos().or(i.pointer.hover_pos())) else {
            return modal;
        };
        if resp.hovered() && self.live.typing.is_none() && self.handle_at(rect, pos).is_some() {
            ctx.set_cursor_icon(CursorIcon::Grab);
        }

        // Dragging the handle.
        if resp.drag_started_by(egui::PointerButton::Primary)
            && let Some(origin) = ctx.input(|i| i.pointer.press_origin())
            && let Some(p) = self.handle_at(rect, origin).and_then(|h| spec.get(h.id))
        {
            self.live.typing = None;
            self.live.armed = Some(Armed {
                id: p.id,
                from: Some(origin),
                start: p.value,
                first: false,
                held: true,
            });
        }
        if self.live.armed.as_ref().is_some_and(|a| a.held) {
            self.follow_pointer(&spec, pos, mods.shift, rect);
            if resp.drag_stopped() || !ctx.input(|i| i.pointer.any_down()) {
                self.live.armed = None;
            }
            return true;
        }

        if std::mem::take(&mut self.dragging_cv) && modal {
            self.drive_modal_with_pointer(pos, mods.shift);
            if resp.drag_stopped_by(egui::PointerButton::Primary) {
                self.confirm_modal();
                // What the object cannot follow goes back.
                self.cancel_modal(true);
            } else {
                self.dragging_cv = true;
            }
            return true;
        }
        if self.create_tool == Some(CreateTool::TrimCurve) && !modal {
            return self.trim_with_pointer(ctx, rect, resp, pos);
        }
        let orbiting = resp.dragged_by(egui::PointerButton::Middle)
            || resp.dragged_by(egui::PointerButton::Secondary);
        if orbiting {
            if !modal {
                return false;
            }
            let d = resp.drag_delta();
            if resp.dragged_by(egui::PointerButton::Secondary) || mods.shift {
                self.cam.pan(d.x, d.y);
            } else {
                if mods.alt {
                    self.cam.orbit_to_views(d.x, d.y);
                } else {
                    self.cam.orbit(d.x, d.y);
                }
            }
            // The value goes on from here.
            let values: Vec<_> = spec.params.iter().map(|p| (p.id, p.value)).collect();
            if let Some(a) = &mut self.live.armed {
                a.from = None;
                a.start = values
                    .iter()
                    .find(|(id, _)| *id == a.id)
                    .map_or(a.start, |(_, v)| *v);
            }
            return true;
        }
        if resp.clicked_by(egui::PointerButton::Secondary) {
            self.confirm_live_command();
            return true;
        }
        // Tools that only make something new have no use for a selection.
        let makes = !modal && self.create_tool.is_some_and(|t| t.is_placed());
        if makes && self.place_on_canvas && self.live.typing.is_none() {
            if self.is_drawing() {
                self.draw_with_pointer(ctx, rect, resp, pos, mods);
            } else {
                self.place_with_pointer(ctx, rect, resp, pos, mods);
            }
            return true;
        }
        if resp.clicked_by(egui::PointerButton::Primary) {
            if self.live.typing.is_some() {
                self.finish_typing();
                return true;
            }
            return match self.live.armed.take() {
                Some(a) if a.first => {
                    self.confirm_live_command();
                    true
                }
                Some(_) => true,
                // A click on nothing finishes, once there is a result to keep.
                None if !mods.any()
                    && matches!(self.live_preview.status(), Some(Status::Ready(_)))
                    && (makes || self.nothing_at(rect, pos)) =>
                {
                    self.confirm_live_command();
                    true
                }
                None => modal || makes || self.changed_feature().is_some(),
            };
        }
        if self.live.armed.is_some() && self.live.typing.is_none() {
            if resp.hovered() && ctx.input(|i| i.pointer.delta() != Vec2::ZERO) {
                self.follow_pointer(&spec, pos, mods.shift, rect);
            }
            // Selecting goes on once the value is set.
            return true;
        }
        modal
    }

    fn nothing_at(&self, rect: Rect, pos: Pos2) -> bool {
        pick_surface(&self.doc, &self.cam, rect, pos).is_none()
            && pick_edge(&self.doc, &self.cam, &self.last_vp, rect, pos).is_none()
            && pick_curve_body(&self.doc, &self.last_vp, rect, pos).is_none()
    }

    fn moves_with_pointer(&self) -> bool {
        self.modal.as_ref().is_some_and(|m| {
            matches!(
                m.kind,
                ModalKind::Move { .. }
                    | ModalKind::MoveCv { .. }
                    | ModalKind::Rotate { .. }
                    | ModalKind::Scale { .. }
            )
        })
    }

    /// Sets the armed number from the way the cursor has gone.
    fn follow_pointer(&mut self, spec: &Spec, pos: Pos2, fine: bool, rect: Rect) {
        if self.moves_with_pointer() {
            self.drive_modal_with_pointer(pos, fine);
            if let Some(a) = &mut self.live.armed {
                a.from = Some(pos);
            }
            return;
        }
        let Some(armed) = self.live.armed.clone() else {
            return;
        };
        let Some(p) = spec.get(armed.id) else {
            self.live.armed = None;
            return;
        };
        let Some(from) = armed.from else {
            if let Some(a) = &mut self.live.armed {
                a.from = Some(pos);
            }
            return;
        };
        let d = pos - from;
        let handles = self.handles();
        let handle = handles.iter().find(|h| h.id == p.id);
        let at = handle.or(handles.first()).map_or_else(
            || self.compute_selection_pivot(&self.selected_ids),
            |h| h.tip,
        );
        let height = f64::from(rect.height().max(240.0));
        let per_px = self
            .cam
            .world_length_for_px(at, 1.0, rect.height().max(240.0));
        // Right and up make a number larger.
        let plain = f64::from(d.x - d.y);
        let value = match p.kind {
            Kind::Length => {
                let on_axis = handle.and_then(|h| {
                    let dir = h.dir?;
                    let (a, _) = project_to_screen(h.tip, &self.last_vp, rect)?;
                    let (b, _) =
                        project_to_screen(h.tip + dir * (per_px * 50.0), &self.last_vp, rect)?;
                    let v = (b - a) / 50.0;
                    // Seen from its end, an axis gives no measure.
                    if v.length() <= 0.25 {
                        return None;
                    }
                    // Where along the axis the cursor is, so that the handle stays under it.
                    let along = |pos| {
                        let (eye, ray) = self.cam.ray(rect, pos);
                        let (to, b) = (h.tip - eye, dir.dot(ray));
                        (b * ray.dot(to) - dir.dot(to)) / (1.0 - b * b)
                    };
                    Some(h.scale * (along(pos) - along(from)))
                });
                on_axis.unwrap_or(plain * per_px)
            }
            Kind::Angle => plain * 0.25,
            Kind::Count => plain / 16.0,
            _ if p.min.is_finite() && p.max.is_finite() => plain * (p.max - p.min) / (0.5 * height),
            _ => plain * 0.01,
        };
        let value = armed.start + value * if fine { 0.1 } else { 1.0 };
        // Round to a step worth a few pixels.
        let step = match p.kind {
            Kind::Length => 10f64.powf((per_px * 2.0).log10().ceil()),
            Kind::Angle => 0.5,
            Kind::Number => 0.01,
            _ => 1.0,
        };
        let step = match p.kind {
            Kind::Length if self.snap_switched => self.snap.linear_step.max(0.01),
            Kind::Angle if self.snap_switched => self.snap.angle_step_deg.max(1.0),
            Kind::Count => step,
            _ if fine => step * 0.1,
            _ => step,
        };
        self.set_command_value(armed.id, (value / step).round() * step);
    }

    // ------------------------------------------------------------------------------- viewport

    /// The handles of the running command, the main one first.
    fn handles(&self) -> Vec<Handle> {
        if let Some(tool) = self.create_tool.filter(|_| self.modal.is_none()) {
            // Later steps may have moved what this one made.
            let latest = self
                .changed_step()
                .is_none_or(|i| i + 1 == self.doc.features.len());
            let handles = if latest {
                self.create_handles(tool)
            } else {
                Vec::new()
            };
            if !handles.is_empty() || self.place_on_canvas {
                return handles;
            }
        }
        self.handle().into_iter().collect()
    }

    fn handle(&self) -> Option<Handle> {
        let id = match &self.modal {
            Some(m) => m.kind.spec(),
            None => self.live_spec()?,
        }
        .main()?
        .id;
        let scale = 1.0;
        let body = |id: u64| self.doc.bodies.iter().find(|b| b.id == id);
        let middle = |id: u64| body(id).map(|b| (b.cache.aabb_min + b.cache.aabb_max) * 0.5);
        let free = |tip: DVec3| {
            Some(Handle {
                id,
                scale,
                foot: None,
                tip,
                dir: None,
            })
        };
        let shown = || {
            self.live_preview
                .shown(self.doc_rev, self.live_tool()?)
                .and_then(|s| s.1.anchor)
        };
        let Some(m) = &self.modal else {
            return free(shown()?);
        };
        if m.feature.is_some() {
            // The faces and edges it was made on may be gone.
            return free(shown().or_else(|| middle(*m.kind.bodies().first()?))?);
        }
        match &m.kind {
            ModalKind::Move { pivot, vec, .. } | ModalKind::MoveCv { pivot, vec, .. } => {
                free(*pivot + *vec)
            }
            ModalKind::Rotate { pivot, .. } | ModalKind::Scale { pivot, .. } => free(*pivot),
            ModalKind::ExtrudeCurve {
                body_id,
                depth,
                both,
                ..
            } => {
                let BodyKind::Curve3D { curve, .. } = &body(*body_id)?.kind else {
                    return None;
                };
                let (c, way) = (middle(*body_id)?, curve_ops::natural_way(curve));
                let part = if *both { 0.5 } else { 1.0 };
                let tip = c + way * (*depth * part);
                Some(Handle {
                    foot: Some(c),
                    ..Handle::along(id, tip, way, 1.0 / part)
                })
            }
            ModalKind::Pipe { body_id, .. } | ModalKind::OffsetCurve { body_id, .. } => {
                free(shown().or(middle(*body_id))?)
            }
        }
    }

    /// The handle under the cursor.
    fn handle_at(&self, rect: Rect, pos: Pos2) -> Option<Handle> {
        let far = |h: &Handle| {
            project_to_screen(h.tip, &self.last_vp, rect)
                .map_or(f32::INFINITY, |p| p.0.distance(pos))
        };
        self.handles()
            .into_iter()
            .filter(|h| far(h) < 14.0)
            .min_by(|a, b| far(a).total_cmp(&far(b)))
    }

    /// Draws the handle with the value that is being changed.
    pub fn paint_live_command(&self, painter: &egui::Painter, rect: Rect, theme: &StudioTheme) {
        let Some(spec) = self.live_spec() else { return };
        let armed = self.live.armed.as_ref().and_then(|a| spec.get(a.id));
        let typing = self.live.typing.as_ref();
        let in_use = typing.and_then(|t| spec.get(t.id)).or(armed);
        let handles = self.handles();
        // A number without a handle of its own is shown at the first one.
        let borrowed = in_use.filter(|p| handles.iter().all(|h| h.id != p.id));
        for (i, h) in handles.iter().enumerate() {
            let Some((tip, _)) = project_to_screen(h.tip, &self.last_vp, rect) else {
                continue;
            };
            let foot = h
                .foot
                .and_then(|f| project_to_screen(f, &self.last_vp, rect))
                .map(|f| f.0);
            let Some(shown) = borrowed.filter(|_| i == 0).or_else(|| spec.get(h.id)) else {
                continue;
            };
            let active = in_use.is_some_and(|p| p.id == shown.id);
            self.paint_handle(painter, theme, tip, foot, shown, active);
        }
    }

    fn paint_handle(
        &self,
        painter: &egui::Painter,
        theme: &StudioTheme,
        tip: Pos2,
        foot: Option<Pos2>,
        shown: &Param,
        active: bool,
    ) {
        let typing = self.live.typing.as_ref().filter(|_| active);
        let dark = Color32::from_rgba_unmultiplied(8, 12, 20, 220);
        if let Some(foot) = foot
            && foot.distance(tip) > 4.0
        {
            painter.line_segment([foot, tip], Stroke::new(4.5, dark));
            painter.line_segment([foot, tip], Stroke::new(2.2, GOLD));
            painter.circle_filled(foot, 2.6, GOLD);
        }
        if active {
            painter.circle_stroke(tip, 11.0, Stroke::new(1.5, theme.accent));
        }
        painter.circle_filled(tip, 7.5, dark);
        painter.circle_filled(tip, 5.8, GOLD);
        let text = match typing {
            Some(t) => format!("{}  {}▏", shown.label, t.text),
            None => format!("{}  {}", shown.label, shown.text(self.eng.unit)),
        };
        let color = if typing.is_some_and(|t| t.error) {
            ORANGE
        } else {
            theme.text
        };
        let galley = painter.layout_no_wrap(text, FontId::monospace(11.0), color);
        let chip = Rect::from_min_size(
            tip + Vec2::new(16.0, -11.0),
            galley.size() + Vec2::new(14.0, 8.0),
        );
        let edge = if active { theme.accent } else { theme.divider };
        painter.rect(
            chip,
            CornerRadius::same(6),
            theme.panel_bg,
            Stroke::new(1.2, edge),
            egui::StrokeKind::Inside,
        );
        painter.galley(chip.min + Vec2::new(7.0, 4.0), galley, color);
    }

    // ------------------------------------------------------------------------------- dialog

    /// A place beside the bodies of the command.
    fn dialog_place(&self, size: Vec2, screen: Rect) -> Pos2 {
        let area = Rect::from_min_max(
            Pos2::new(screen.left() + 306.0, screen.top() + 172.0),
            Pos2::new(screen.right() - 12.0, screen.bottom() - 96.0),
        );
        let ids = match (&self.modal, self.create_tool) {
            (Some(m), _) => m.kind.bodies(),
            (_, Some(tool)) if self.params.surf.spec(tool).is_none() => self.create_ids(tool),
            _ => self.selected_ids.clone(),
        };
        let mut seen = Rect::NOTHING;
        for b in self.doc.bodies.iter().filter(|b| ids.contains(&b.id)) {
            let (lo, hi) = (b.cache.aabb_min, b.cache.aabb_max);
            for k in 0..8 {
                let pick = |bit: usize, a: f64, b: f64| if k & bit == 0 { a } else { b };
                let p = DVec3::new(
                    pick(1, lo.x, hi.x),
                    pick(2, lo.y, hi.y),
                    pick(4, lo.z, hi.z),
                );
                if let Some((p, _)) = project_to_screen(p, &self.last_vp, self.last_viewport_rect) {
                    seen.extend_with(p);
                }
            }
        }
        let mut at = if seen.is_finite() && seen.right() + 30.0 + size.x <= area.right() {
            Pos2::new(seen.right() + 30.0, seen.center().y - size.y * 0.5)
        } else if seen.is_finite() && seen.left() - 30.0 - size.x >= area.left() {
            Pos2::new(seen.left() - 30.0 - size.x, seen.center().y - size.y * 0.5)
        } else {
            Pos2::new(area.right() - size.x, area.top())
        };
        at.x =
            at.x.min(area.right() - size.x)
                .max(area.left().min(screen.right() - size.x));
        at.y = at.y.min(area.bottom() - size.y).max(area.top());
        at
    }

    pub fn show_live_command(&mut self, ctx: &egui::Context) {
        let Some(spec) = self.sync_live_command() else {
            return;
        };
        let theme = self.theme();
        let screen = ctx.content_rect();
        const WIDTH: f32 = 268.0;
        // The place is chosen once something is selected and then stays.
        let ready = self.modal.is_some()
            || !self.selected_ids.is_empty()
            || self
                .create_tool
                .is_some_and(|t| self.params.surf.spec(t).is_none());
        let pos = match self.live.pos {
            Some((p, _)) => p,
            None => {
                let p = self.dialog_place(Vec2::new(WIDTH + 20.0, 430.0), screen);
                if ready {
                    self.live.pos = Some((p, false));
                }
                p
            }
        };
        let pos = Pos2::new(
            pos.x
                .min(screen.right() - 60.0)
                .max(screen.left() - WIDTH + 60.0),
            pos.y.min(screen.bottom() - 60.0).max(screen.top()),
        );
        let area = egui::Area::new(egui::Id::unique("aether_live_command"))
            .current_pos(pos)
            .constrain(false)
            .order(egui::Order::Middle)
            .show(ctx, |ui| {
                theme.modal_frame(10).show(ui, |ui| {
                    ui.set_width(WIDTH);
                    ui.spacing_mut().item_spacing = Vec2::new(5.0, 5.0);
                    self.dialog_header(ui, &theme, &spec, pos);
                    if self.live.folded {
                        self.show_preview_status(ui, &theme);
                    } else if self.live.arranging {
                        self.dialog_arrange(ui, &theme, &spec);
                    } else {
                        self.dialog_options(ui, &theme, &spec);
                    }
                });
            });
        if area.response.contains_pointer() {
            self.unplace();
        }
        // On the way to the dialog the cursor has changed the number, without a click to keep it.
        if area.response.contains_pointer()
            && let Some(a) = self.live.armed.take_if(|a| a.from.is_some() && !a.held)
        {
            self.set_command_value(a.id, a.start);
        }
        if self.live_tool() == Some(spec.tool) {
            self.update_live_preview(spec.tool, ctx);
        }
    }

    fn dialog_header(&mut self, ui: &mut egui::Ui, theme: &StudioTheme, spec: &Spec, pos: Pos2) {
        ui.horizontal(|ui| {
            let title = egui::Label::new(
                RichText::new(&spec.title)
                    .strong()
                    .size(12.5)
                    .color(theme.text),
            )
            .selectable(false)
            .sense(Sense::click_and_drag());
            let r = ui.add_sized(Vec2::new(ui.available_width() - 90.0, 20.0), title);
            let r = r.on_hover_text(
                "Drag to move the dialog. Double-click puts it back beside the model.",
            );
            if r.dragged() {
                self.live.pos = Some((pos + r.drag_delta(), true));
            }
            if r.double_clicked() {
                self.live.pos = None;
            }
            if r.hovered() {
                ui.ctx().set_cursor_icon(CursorIcon::Move);
            }
            let eye = ui
                .selectable_label(self.live_preview.on, RichText::new("👁").size(12.0))
                .on_hover_text("Live preview");
            if eye.clicked() {
                self.live_preview.on ^= true;
            }
            let gear = ui
                .selectable_label(self.live.arranging, RichText::new("⚙").size(12.0))
                .on_hover_text(
                    "Arrange this dialog: hide and move options, change letters, store values",
                );
            if gear.clicked() {
                self.live.arranging ^= true;
                self.live.rebinding = None;
            }
            let fold = ui
                .selectable_label(
                    false,
                    RichText::new(if self.live.folded { "▸" } else { "▾" }).size(12.0),
                )
                .on_hover_text("Fold the dialog (Space)");
            if fold.clicked() {
                self.live.folded ^= true;
            }
        });
        hairline(ui, theme);
    }

    /// Buttons for stored sets of values.
    fn dialog_presets(&mut self, ui: &mut egui::Ui, theme: &StudioTheme, spec: &Spec) {
        let mut apply: Option<Vec<(String, f64)>> = None;
        let owned =
            |v: &[(&'static str, f64)]| v.iter().map(|(id, v)| ((*id).to_owned(), *v)).collect();
        ui.horizontal_wrapped(|ui| {
            let chip = |ui: &mut egui::Ui, text: &str, color| {
                ui.add(
                    egui::Button::new(
                        RichText::new(text)
                            .size(9.8)
                            .color(theme.readable_accent(color)),
                    )
                    .small(),
                )
            };
            if chip(ui, "Reset", theme.accent)
                .on_hover_text("Values from when the command was started")
                .clicked()
            {
                apply = Some(owned(&self.live.opened));
            }
            if let Some((_, values)) = self.live.last.iter().find(|(t, _)| *t == spec.tool)
                && chip(ui, "Last used", theme.accent).clicked()
            {
                apply = Some(owned(values));
            }
            for p in self
                .prefs
                .commands
                .presets
                .iter()
                .filter(|p| p.tool == spec.tool)
            {
                if chip(ui, &p.name, VIOLET).clicked() {
                    apply = Some(p.values.clone());
                }
            }
        });
        if let Some(values) = apply {
            self.live.armed = None;
            self.live.typing = None;
            // Twice, because some options only exist once others are set.
            for (id, v) in values.iter().chain(&values) {
                self.set_command_value(id, *v);
            }
        }
    }

    fn dialog_options(&mut self, ui: &mut egui::Ui, theme: &StudioTheme, spec: &Spec) {
        ui.label(RichText::new(spec.hint).size(9.8).color(theme.muted));
        if self.modal.is_none() && self.changed_feature().is_none() {
            match self.create_tool {
                Some(tool) if self.params.surf.spec(tool).is_none() => {
                    self.create_selection_line(ui, theme, tool)
                }
                _ => self.selection_line(ui, theme),
            }
        }
        self.dialog_presets(ui, theme, spec);
        let hidden = |p: &&Param| self.prefs.commands.is_hidden(spec.tool, p.id);
        let (more, shown): (Vec<&Param>, Vec<&Param>) = spec.params.iter().partition(hidden);
        for p in shown {
            self.option_row(ui, theme, spec, p);
        }
        if !more.is_empty() {
            let text = if self.live.more {
                "▾ Fewer options".into()
            } else {
                format!("▸ {} more", more.len())
            };
            if ui
                .add(egui::Button::new(RichText::new(text).size(9.8)).frame(false))
                .clicked()
            {
                self.live.more ^= true;
            }
            if self.live.more {
                for p in more {
                    self.option_row(ui, theme, spec, p);
                }
            }
        }
        hairline(ui, theme);
        let (mut ok, mut cancel) = (false, false);
        ui.columns(2, |c| {
            cancel = c[0]
                .add_sized(
                    [c[0].available_width(), 24.0],
                    egui::Button::new("Cancel (Esc)"),
                )
                .clicked();
            ok = accent_button(
                &mut c[1],
                spec.apply,
                GREEN,
                StudioTheme::contrast_ink(GREEN),
            )
            .on_hover_text("Enter or right-click")
            .clicked();
        });
        if ok {
            self.confirm_live_command();
        } else if cancel {
            self.cancel_live_command();
        }
        // Below the buttons, so that they stay in place while the message changes.
        self.show_preview_status(ui, theme);
    }

    fn option_row(&mut self, ui: &mut egui::Ui, theme: &StudioTheme, spec: &Spec, p: &Param) {
        let armed = self.live.armed.as_ref().is_some_and(|a| a.id == p.id);
        let typing = self.live.typing.as_ref().filter(|t| t.id == p.id).cloned();
        let on = armed || typing.is_some();
        let fill = if on {
            theme.accent.gamma_multiply(0.22)
        } else {
            Color32::TRANSPARENT
        };
        let unit = self.eng.unit;
        let mut value = p.value;
        let mut use_it = false;
        let frame = egui::Frame::NONE
            .fill(fill)
            .corner_radius(CornerRadius::same(5))
            .inner_margin(2.0);
        let row = frame.show(ui, |ui| {
            ui.set_width(ui.available_width());
            ui.horizontal(|ui| {
                let key = egui::Button::new(
                    RichText::new(p.key.name())
                        .monospace()
                        .strong()
                        .size(9.8)
                        .color(theme.readable_accent(TEAL)),
                )
                .min_size(Vec2::new(20.0, 18.0));
                let what = if p.kind.is_number() {
                    "then move the cursor, and click to keep the value"
                } else {
                    "to step through the choices"
                };
                let tip = format!(
                    "{}{}Press {} {what}",
                    p.help,
                    if p.help.is_empty() { "" } else { ". " },
                    p.key.name()
                );
                use_it |= ui.add(key).on_hover_text(&tip).clicked();
                let label = egui::Label::new(RichText::new(p.label).size(10.8).color(theme.text))
                    .selectable(false)
                    .sense(Sense::click());
                let size = Vec2::new(78.0, 18.0);
                let label = ui.allocate_ui_with_layout(
                    size,
                    egui::Layout::left_to_right(egui::Align::Center),
                    |ui| {
                        ui.set_min_size(size);
                        ui.add(label)
                    },
                );
                use_it |= label.inner.on_hover_text(&tip).clicked();
                if let Some(t) = &typing {
                    let color = if t.error {
                        theme.readable_accent(ORANGE)
                    } else {
                        theme.text
                    };
                    ui.label(
                        RichText::new(format!("{}▏", t.text))
                            .monospace()
                            .size(12.0)
                            .color(color),
                    );
                    return;
                }
                match p.kind {
                    Kind::Length => {
                        unit_drag(ui, &mut value, 0.01, Some(p.min..=p.max), "", unit, true);
                    }
                    Kind::Angle => {
                        ui.add(
                            DragValue::new(&mut value)
                                .speed(0.25)
                                .range(p.min..=p.max)
                                .max_decimals(2)
                                .suffix("°"),
                        );
                    }
                    Kind::Number if p.max - p.min <= 20.0 => {
                        ui.spacing_mut().slider_width = 92.0;
                        ui.add(egui::Slider::new(&mut value, p.min..=p.max).max_decimals(3));
                    }
                    Kind::Number => {
                        ui.add(
                            DragValue::new(&mut value)
                                .speed(0.01)
                                .range(p.min..=p.max)
                                .max_decimals(6),
                        );
                    }
                    Kind::Count => {
                        ui.add(
                            DragValue::new(&mut value)
                                .speed(0.1)
                                .range(p.min..=p.max)
                                .max_decimals(0),
                        );
                    }
                    Kind::Toggle => {
                        if toggle_button(
                            ui,
                            theme,
                            if value > 0.5 { "On" } else { "Off" },
                            value > 0.5,
                            TEAL,
                        )
                        .clicked()
                        {
                            value = 1.0 - value;
                        }
                    }
                    // Short names fit side by side.
                    Kind::Choice(names)
                        if names.iter().map(|n| n.len() + 2).sum::<usize>() <= 20 =>
                    {
                        ui.spacing_mut().item_spacing.x = 3.0;
                        for (i, name) in names.iter().enumerate() {
                            if ui
                                .selectable_label(
                                    i as f64 == value,
                                    RichText::new(*name).size(10.4),
                                )
                                .clicked()
                            {
                                value = i as f64;
                            }
                        }
                    }
                    Kind::Choice(names) => {
                        egui::ComboBox::from_id_salt((spec.tool, p.id))
                            .width(138.0)
                            .selected_text(p.text(unit))
                            .show_ui(ui, |ui| {
                                for (i, name) in names.iter().enumerate() {
                                    ui.selectable_value(&mut value, i as f64, *name);
                                }
                            });
                    }
                }
            });
            // The number in use offers its common values.
            let in_use =
                on || (self.live.armed.is_none() && spec.main().is_some_and(|m| m.id == p.id));
            if in_use && !p.quick.is_empty() {
                ui.horizontal_wrapped(|ui| {
                    ui.spacing_mut().item_spacing.x = 3.0;
                    let scale = if p.kind == Kind::Length {
                        unit.factor()
                    } else {
                        1.0
                    };
                    for &q in p.quick {
                        let text = format!("{}", (q * scale * 1e4).round() / 1e4);
                        let same = (q - p.value).abs() < 1e-6;
                        if ui
                            .selectable_label(same, RichText::new(text).monospace().size(9.6))
                            .clicked()
                        {
                            value = q;
                        }
                    }
                    if p.min < 0.0
                        && ui
                            .selectable_label(false, RichText::new("±").size(10.0))
                            .clicked()
                    {
                        value = -value;
                    }
                });
            }
        });
        // The wheel changes the number under the cursor.
        if matches!(p.kind, Kind::Length | Kind::Angle | Kind::Number)
            && row.response.contains_pointer()
        {
            let turn = ui.input(|i| f64::from(i.smooth_scroll_delta().y) / 40.0);
            let step = match p.kind {
                Kind::Length => 0.05,
                Kind::Angle => 1.0,
                _ => ((p.max - p.min) / 50.0).min(0.05),
            };
            if turn != 0.0 {
                value += turn * step;
            }
        }
        if value != p.value {
            self.set_command_value(p.id, value);
            self.live.armed = None;
        } else if use_it {
            self.use_param(p, false);
        }
    }

    /// Where the user arranges the dialog.
    fn dialog_arrange(&mut self, ui: &mut egui::Ui, theme: &StudioTheme, spec: &Spec) {
        let note = |ui: &mut egui::Ui, text: &str| {
            ui.label(RichText::new(text).size(9.8).color(theme.muted));
        };
        note(
            ui,
            "Ticked options are always shown, the others under “more”. Click a letter and press a new one.",
        );
        let mut changed = false;
        for (i, p) in spec.params.iter().enumerate() {
            ui.horizontal(|ui| {
                let mut shown = !self.prefs.commands.is_hidden(spec.tool, p.id);
                if ui.checkbox(&mut shown, "").changed() {
                    let it = (spec.tool.to_owned(), p.id.to_owned());
                    self.prefs.commands.hidden.retain(|h| *h != it);
                    if !shown {
                        self.prefs.commands.hidden.push(it);
                    }
                    changed = true;
                }
                let waiting = self.live.rebinding == Some(p.id);
                let key = if waiting { "press…" } else { p.key.name() };
                if ui
                    .selectable_label(waiting, RichText::new(key).monospace().strong())
                    .clicked()
                {
                    self.live.rebinding = (!waiting).then_some(p.id);
                }
                ui.label(RichText::new(p.label).size(10.8).color(theme.text));
                ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                    if i > 0 && ui.small_button("▲").on_hover_text("Move up").clicked() {
                        self.prefs.commands.move_up(spec, p.id);
                        changed = true;
                    }
                });
            });
        }
        if ui.small_button("Standard arrangement").clicked() {
            self.prefs.commands.forget(spec.tool);
            changed = true;
        }
        hairline(ui, theme);
        note(ui, "Store the current values under a name:");
        ui.horizontal(|ui| {
            ui.add(
                egui::TextEdit::singleline(&mut self.live.preset_name)
                    .desired_width(168.0)
                    .char_limit(24),
            );
            // These characters separate the parts in the preferences file.
            let name: String = self
                .live
                .preset_name
                .chars()
                .filter(|c| !matches!(c, '/' | '\n' | '\r'))
                .collect::<String>()
                .trim()
                .into();
            if ui
                .add_enabled(!name.is_empty(), egui::Button::new("Store"))
                .clicked()
            {
                let presets = &mut self.prefs.commands.presets;
                presets.retain(|p| !(p.tool == spec.tool && p.name == name));
                let values = spec
                    .params
                    .iter()
                    .filter(|p| !p.place)
                    .map(|p| (p.id.to_owned(), p.value))
                    .collect();
                presets.push(Preset {
                    tool: spec.tool.into(),
                    name,
                    values,
                });
                self.live.preset_name.clear();
                changed = true;
            }
        });
        let names: Vec<String> = self
            .prefs
            .commands
            .presets
            .iter()
            .filter(|p| p.tool == spec.tool)
            .map(|p| p.name.clone())
            .collect();
        for name in names {
            ui.horizontal(|ui| {
                ui.label(
                    RichText::new(&name)
                        .size(10.8)
                        .color(theme.readable_accent(VIOLET)),
                );
                if ui.small_button("Delete").clicked() {
                    self.prefs
                        .commands
                        .presets
                        .retain(|p| !(p.tool == spec.tool && p.name == name));
                    changed = true;
                }
            });
        }
        hairline(ui, theme);
        let hints = [
            [("Tab", "type"), ("Shift", "fine"), ("Ctrl", "snap")],
            [("Space", "fold"), ("Enter", "finish"), ("Esc", "cancel")],
        ];
        for row in hints {
            ui.horizontal(|ui| {
                for (key, text) in row {
                    kbd_badge(ui, theme, key, None);
                    note(ui, text);
                }
            });
        }
        if soft_button(ui, "Done", GREEN).clicked() {
            self.live.arranging = false;
            self.live.rebinding = None;
        }
        if changed {
            self.persist_prefs();
        }
    }

    /// Keeps the live preview up to date.
    fn update_live_preview(&mut self, tool: &'static str, ctx: &egui::Context) {
        // Moving, turning and scaling whole bodies is shown by the bodies themselves.
        let request = self
            .live_json()
            .filter(|(ids, _)| {
                !matches!(tool, "move" | "rotate" | "scale")
                    || self.changes_inside(ids)
                    || self.doc.leads(ids)
            })
            .map(|(ids, json)| Request {
                doc_rev: self.doc_rev,
                tool,
                ids,
                json,
                feature: self.changed_feature(),
            });
        self.live_preview
            .update(&self.doc, &self.eng.formulas, request, ctx);
    }

    fn show_preview_status(&self, ui: &mut egui::Ui, theme: &StudioTheme) {
        let (text, color) = match self.live_preview.status() {
            None => return,
            Some(Status::Working) => ("Updating…".to_owned(), theme.muted),
            Some(Status::Ready(message)) => {
                (format!("Preview: {message}"), theme.readable_accent(TEAL))
            }
            Some(Status::Failed(message)) => (message.to_owned(), theme.readable_accent(ORANGE)),
        };
        ui.add(egui::Label::new(RichText::new(text).size(9.8).color(color)).wrap());
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::document::StudioDoc;

    fn key(k: Key) -> Event {
        Event::Key {
            key: k,
            physical_key: None,
            pressed: true,
            repeat: false,
            modifiers: Modifiers::NONE,
        }
    }

    /// Runs one frame of keyboard handling and returns the keys left over.
    fn press(app: &mut StudioApp, events: Vec<Event>) -> Vec<Key> {
        let ctx = egui::Context::default();
        let mut rest = Vec::new();
        let mut out = ctx.run_ui(
            egui::RawInput {
                events,
                ..Default::default()
            },
            |ui| {
                rest = app.live_command_keys(ui.ctx());
            },
        );
        out.textures_delta.clear();
        rest
    }

    fn typed(app: &mut StudioApp, text: &str) {
        press(
            app,
            text.chars().map(|c| Event::Text(c.to_string())).collect(),
        );
    }

    fn value(app: &StudioApp, id: &str) -> f64 {
        app.live_spec()
            .unwrap()
            .get(id)
            .unwrap_or_else(|| panic!("no option {id}"))
            .value
    }

    /// A box, selected.
    fn with_box() -> (StudioApp, u64) {
        let mut app = StudioApp::new_headless();
        app.exec_cmd(r#"{"op":"preset","preset":"empty"}"#, false);
        app.exec_cmd(
            r#"{"op":"create_box","w":4.0,"d":4.0,"h":3.0,"x":0,"y":0,"z":0}"#,
            false,
        );
        let id = app.doc.bodies[0].id;
        app.selected_ids = vec![id];
        (app, id)
    }

    /// A circle that is being extruded.
    fn extruding() -> (StudioApp, u64) {
        let mut app = StudioApp::new_headless();
        app.exec_cmd(r#"{"op":"preset","preset":"empty"}"#, false);
        app.exec_cmd(r#"{"op":"create_curve","kind":"circle","r":1.0}"#, false);
        let id = app.doc.bodies[0].id;
        app.selected_ids = vec![id];
        app.start_modal_extrude_curve(id);
        (app, id)
    }

    #[test]
    fn typing_sets_exact_values_and_formulas() {
        let (mut app, _) = extruding();
        typed(&mut app, "0.4");
        assert_eq!(value(&app, "depth"), 2.0, "not before it is finished");
        assert!(press(&mut app, vec![key(Key::Enter)]).is_empty());
        assert_eq!(value(&app, "depth"), 0.4);
        assert!(app.modal.is_some(), "the first Enter only takes the value");
        press(&mut app, vec![key(Key::Tab)]);
        typed(&mut app, "1/4 + 0.1x");
        press(&mut app, vec![key(Key::Enter)]);
        assert!(app.live.typing.as_ref().unwrap().error);
        press(&mut app, vec![key(Key::Backspace), key(Key::Enter)]);
        assert!((value(&app, "depth") - 0.35).abs() < 1e-9);
        // In the unit of the document.
        app.eng.unit = LengthUnit::Cm;
        typed(&mut app, "0.05");
        press(&mut app, vec![key(Key::Enter)]);
        assert!((value(&app, "depth") - 0.05 / LengthUnit::Cm.factor()).abs() < 1e-9);
        // Escape only leaves the typing.
        typed(&mut app, "9");
        assert!(press(&mut app, vec![key(Key::Escape)]).is_empty());
        assert!(app.live.typing.is_none() && app.modal.is_some());
        app.set_command_value("depth", 0.3);
        press(&mut app, vec![key(Key::Enter)]);
        assert!(app.modal.is_none() && !app.toast_err, "{}", app.toast);
    }

    #[test]
    fn letters_step_choices_and_arm_numbers() {
        let (mut app, _) = extruding();
        press(&mut app, vec![key(Key::B)]);
        assert_eq!(value(&app, "both"), 1.0);
        press(&mut app, vec![key(Key::A)]);
        assert_eq!(app.live.armed.as_ref().unwrap().id, "draft");
        app.set_command_value("draft", 5.0);
        // Leaving a number without a click restores it.
        press(&mut app, vec![key(Key::Escape)]);
        assert!(value(&app, "draft") == 0.0 && app.modal.is_some());
        assert_eq!(press(&mut app, vec![key(Key::Escape)]), [Key::Escape]);
    }

    #[test]
    fn a_number_follows_the_cursor_only_while_armed() {
        let (mut app, _) = extruding();
        let rect = Rect::from_min_size(Pos2::ZERO, Vec2::new(1200.0, 800.0));
        app.build_viewport_frame(rect);
        press(&mut app, vec![]);
        assert!(
            app.live.armed.is_none(),
            "the way to the dialog must not change the depth"
        );
        let go = |app: &mut StudioApp, fine: bool| {
            press(app, vec![key(Key::D)]);
            let spec = app.live_spec().unwrap();
            let handle = app.handles().remove(0);
            let on = |p| project_to_screen(p, &app.last_vp, rect).unwrap().0;
            let (tip, foot) = (on(handle.tip), on(handle.foot.unwrap()));
            let out = (tip - foot).normalized();
            app.follow_pointer(&spec, tip, fine, rect);
            assert_eq!(value(app, "depth"), 2.0, "nothing until the cursor moves");
            app.follow_pointer(&spec, tip + out * 40.0, fine, rect);
            let size = value(app, "depth");
            press(app, vec![key(Key::Escape)]);
            assert_eq!(value(app, "depth"), 2.0);
            size - 2.0
        };
        let (coarse, fine) = (go(&mut app, false), go(&mut app, true));
        assert!(
            coarse > 0.1 && fine > 0.0 && fine < 0.2 * coarse,
            "{coarse} {fine}"
        );
    }

    #[test]
    fn a_step_of_the_history_opens_again_and_later_steps_follow() {
        let (mut app, id) = extruding();
        app.set_command_value("depth", 0.3);
        app.confirm_live_command();
        let made = app.doc.bodies.last().unwrap().id;
        app.exec_cmd(
            &format!(r#"{{"op":"translate","ids":[{made}],"dx":5.0,"dy":0,"dz":0}}"#),
            false,
        );
        let step = app
            .doc
            .features
            .iter()
            .find(|f| f.op == "extrude_curve")
            .unwrap()
            .id;
        assert!(
            app.doc
                .nodes_of(made)
                .iter()
                .any(|n| app.doc.features[n.index].id == step)
        );
        let before = app.doc.bodies.last().unwrap().cache.positions.clone();

        app.reopen_feature(step);
        assert_eq!(value(&app, "depth"), 0.3);
        assert!(app.live_spec().unwrap().title.contains("node 2"));
        app.set_command_value("depth", 0.8);
        app.confirm_live_command();
        assert!(app.modal.is_none() && !app.toast_err, "{}", app.toast);
        assert_eq!(
            app.doc.features.len(),
            3,
            "the step is changed, not repeated"
        );
        assert_ne!(app.doc.bodies.last().unwrap().cache.positions, before);
        assert!(
            app.doc.bodies.last().unwrap().cache.aabb_min.x > 2.9,
            "the move after it still applies"
        );
        app.exec_cmd(r#"{"op":"undo"}"#, false);
        assert_eq!(app.doc.bodies.last().unwrap().cache.positions, before);

        // A new command of the same kind does not change the old step.
        app.reopen_feature(step);
        app.start_modal_extrude_curve(id);
        assert!(app.changed_feature().is_none());
    }

    #[test]
    fn a_surface_step_opens_again_from_the_body_it_made() {
        let mut app = StudioApp::new_headless();
        app.exec_cmd(r#"{"op":"preset","preset":"surface_tools"}"#, false);
        app.open_tool(CreateTool::SurfaceFillet);
        app.selected_ids = app.doc.bodies.iter().take(2).map(|b| b.id).collect();
        app.set_command_value("size", 0.5);
        app.confirm_live_command();
        let made = app.doc.bodies.last().unwrap();
        let (made, before) = (made.id, made.cache.positions.clone());
        let nodes = app.doc.nodes_of(made);
        assert_eq!(nodes.len(), 1);
        let step = app.doc.features[nodes[0].index].id;
        app.params.surf = Default::default();
        app.reopen_feature(step);
        assert_eq!(value(&app, "size"), 0.5);
        app.set_command_value("size", 0.3);
        app.confirm_live_command();
        assert!(!app.toast_err && app.create_tool.is_none(), "{}", app.toast);
        assert_eq!(app.doc.features.len(), 1);
        let after = app
            .doc
            .bodies
            .iter()
            .find(|b| b.id == made)
            .expect("it keeps its number");
        assert_ne!(after.cache.positions, before);
        // The next fillet is a new one.
        app.open_tool(CreateTool::SurfaceFillet);
        assert!(app.changed_feature().is_none());
    }

    #[test]
    fn turning_keeps_the_chosen_pivot_in_place() {
        let (mut app, id) = with_box();
        app.start_modal_rotate();
        app.pivot_custom = Some(DVec3::new(10.0, 0.0, 0.0));
        app.pivot_mode = 4;
        app.start_modal_rotate();
        app.set_command_value("angle", 180.0);
        app.confirm_live_command();
        let b = app.doc.bodies.iter().find(|b| b.id == id).unwrap();
        let middle = (b.cache.aabb_min + b.cache.aabb_max) * 0.5;
        assert!(
            (middle - DVec3::new(20.0, 0.0, 1.5)).length() < 1e-6,
            "{middle:?}"
        );
        // Also when the history is built again.
        app.rebuild_parametric_features();
        let b = app.doc.bodies.iter().find(|b| b.id == id).unwrap();
        assert!((b.cache.aabb_min.x - 18.0).abs() < 1e-6);
    }

    #[test]
    fn digits_lock_axes_with_skeema_keys() {
        let (mut app, _) = with_box();
        app.prefs.skeema_keys = true;
        app.start_modal_move();
        let digit = |app: &mut StudioApp, k: Key, t: &str, modifiers: Modifiers| {
            let e = Event::Key {
                key: k,
                physical_key: None,
                pressed: true,
                repeat: false,
                modifiers,
            };
            press(app, vec![e, Event::Text(t.into())]);
            let p = app.live_spec().unwrap().get("axis").unwrap().clone();
            let Kind::Choice(names) = p.kind else {
                panic!()
            };
            assert!(app.live.typing.is_none());
            names[p.value as usize]
        };
        assert_eq!(digit(&mut app, Key::Num1, "1", Modifiers::NONE), "X");
        assert_eq!(digit(&mut app, Key::Num3, "#", Modifiers::SHIFT), "XZ");
        assert_eq!(digit(&mut app, Key::Num2, "2", Modifiers::NONE), "Y");
        assert_eq!(digit(&mut app, Key::Num2, "2", Modifiers::NONE), "Free");
        press(&mut app, vec![key(Key::Tab)]);
        typed(&mut app, "3");
        press(&mut app, vec![key(Key::Enter)]);
        assert_eq!(value(&app, "distance"), 3.0);
    }

    #[test]
    fn axis_keys_lock_a_move() {
        let (mut app, _) = with_box();
        app.start_modal_move();
        press(&mut app, vec![key(Key::Z)]);
        typed(&mut app, "-1.5");
        press(&mut app, vec![key(Key::Enter)]);
        let ModalKind::Move { vec, .. } = &app.modal.as_ref().unwrap().kind else {
            panic!()
        };
        assert_eq!(*vec, DVec3::new(0.0, 0.0, -1.5));
    }

    #[test]
    fn a_failed_command_stays_open() {
        let (mut app, _) = extruding();
        let curve = |app: &mut StudioApp, id: u64| {
            let Some(ModalKind::ExtrudeCurve { body_id, .. }) =
                app.modal.as_mut().map(|m| &mut m.kind)
            else {
                panic!()
            };
            std::mem::replace(body_id, id)
        };
        let id = curve(&mut app, 9999);
        app.confirm_live_command();
        assert!(app.modal.is_some() && app.toast_err, "{}", app.toast);
        assert!(matches!(app.doc.bodies[0].kind, BodyKind::Curve3D { .. }));
        curve(&mut app, id);
        app.set_command_value("depth", 0.2);
        app.confirm_live_command();
        assert!(app.modal.is_none() && !app.toast_err, "{}", app.toast);
        // The values are offered again.
        assert!(
            app.live
                .last
                .iter()
                .any(|(t, v)| *t == "extrude" && v.contains(&("depth", 0.2)))
        );
    }

    #[test]
    fn every_option_of_every_command_can_be_set() {
        let (mut app, id) = with_box();
        let curve = {
            app.exec_cmd(r#"{"op":"create_curve","kind":"circle","r":1.0}"#, false);
            app.doc.bodies.last().unwrap().id
        };
        let tools = [
            CreateTool::SurfaceFillet,
            CreateTool::FreeformBlend,
            CreateTool::TubeOffset,
            CreateTool::CornerBlend,
            CreateTool::FillSurface,
        ];
        type Start = Box<dyn Fn(&mut StudioApp)>;
        let start: Vec<Start> = vec![
            Box::new(StudioApp::start_modal_move),
            Box::new(StudioApp::start_modal_rotate),
            Box::new(StudioApp::start_modal_scale),
            Box::new(move |a| a.start_modal_extrude_curve(curve)),
            Box::new(move |a| a.start_modal_pipe(curve)),
            Box::new(move |a| a.start_modal_offset_curve(curve)),
        ];
        let start = start
            .into_iter()
            .chain(tools.map(|t| Box::new(move |a: &mut StudioApp| a.open_tool(t)) as _));
        for begin in start {
            app.selected_ids = vec![id];
            begin(&mut app);
            let spec = app.live_spec().expect("the command has a dialog");
            assert!(spec.main().is_some(), "{}", spec.tool);
            for p in &spec.params {
                // Each letter belongs to one option.
                assert_eq!(
                    spec.params.iter().filter(|q| q.key == p.key).count(),
                    1,
                    "{} {}",
                    spec.tool,
                    p.key.name()
                );
                assert!(
                    p.quick.iter().all(|q| p.clamp(*q) == *q),
                    "{} {}",
                    spec.tool,
                    p.id
                );
                let v = match p.kind {
                    Kind::Toggle | Kind::Choice(_) => p.step(false),
                    Kind::Count => p.clamp(p.value + 2.0),
                    _ => p.clamp(if p.max.is_finite() {
                        p.max.min(p.value + 0.05)
                    } else {
                        0.7
                    }),
                };
                app.set_command_value(p.id, v);
                assert!(
                    (value(&app, p.id) - v).abs() < 1e-9,
                    "{} {}",
                    spec.tool,
                    p.id
                );
                app.set_command_value(p.id, p.value);
            }
            app.modal = None;
            app.create_tool = None;
        }
    }

    #[test]
    fn arrangement_survives_the_preferences_file() {
        let (mut app, _) = extruding();
        let spec = app.live_spec().unwrap();
        let prefs = &mut app.prefs.commands;
        prefs.hidden.push(("extrude".into(), "ends".into()));
        prefs.rebind(&spec, "depth", Key::A);
        prefs.move_up(&spec, "draft");
        prefs.presets.push(Preset {
            tool: "extrude".into(),
            name: "Soft = 1".into(),
            values: vec![("depth".into(), 0.75)],
        });
        let read = crate::workspace::StudioPrefs::from_text(&app.prefs.to_text());
        assert_eq!(read.commands, app.prefs.commands);
        let spec = app.live_spec().unwrap();
        assert_eq!(spec.params[0].id, "draft");
        // The two options have swapped their letters.
        assert_eq!(
            (
                spec.get("depth").unwrap().key,
                spec.get("draft").unwrap().key
            ),
            (Key::A, Key::D)
        );
        let mut odd = CommandPrefs::default();
        for (k, v) in [
            ("cmd.key", "a/b"),
            ("cmd.key", "a/b/??"),
            ("cmd.preset", "a"),
            ("cmd.what", "x/y"),
        ] {
            odd.read_line(k, v);
        }
        assert_eq!(odd, CommandPrefs::default());
    }

    #[test]
    fn dialog_draws_in_both_modes_for_modals_and_surface_tools() {
        let (mut app, _) = extruding();
        let ctx = egui::Context::default();
        crate::theme::install_studio_fonts(&ctx);
        let screen = Rect::from_min_size(Pos2::ZERO, Vec2::new(1100.0, 700.0));
        app.build_viewport_frame(screen);
        for surface in [false, true] {
            if surface {
                app.doc = StudioDoc::new();
                app.doc.load_preset("surface_tools").unwrap();
                app.sync_doc_changed();
                app.open_tool(CreateTool::SurfaceFillet);
                app.selected_ids = app.doc.bodies.iter().take(2).map(|b| b.id).collect();
            }
            for arranging in [false, true] {
                // The first frame notices the new command.
                let mut out = ctx.run_ui(
                    egui::RawInput {
                        screen_rect: Some(screen),
                        ..Default::default()
                    },
                    |ui| {
                        app.show_live_command(ui.ctx());
                    },
                );
                out.textures_delta.clear();
                app.live.arranging = arranging;
                let mut out = ctx.run_ui(
                    egui::RawInput {
                        screen_rect: Some(screen),
                        ..Default::default()
                    },
                    |ui| {
                        app.show_live_command(ui.ctx());
                        let painter = ui.painter().clone();
                        app.paint_live_command(&painter, screen, &app.theme());
                    },
                );
                out.textures_delta.clear();
                assert!(out.shapes.len() > 20, "{}", out.shapes.len());
                let area = ctx
                    .memory(|m| m.area_rect(egui::Id::unique("aether_live_command")))
                    .unwrap();
                assert!(screen.contains_rect(area), "{area:?}");
            }
        }
    }
}
