//! The options of the surface tools.

use eframe::egui::{self, Key};

use crate::app::options::CreateTool;
use crate::app::state::StudioApp;
use crate::commands::matching::FAR;
use crate::document::json::{json_bool, json_f64, json_str};
use crate::objects::kind::BodyKind;
use crate::surfaces::blends::faces_between;
use crate::surfaces::energy::EdgePick;
use crate::tools::param::{Kind, Param, Spec};
use crate::ui::controls::segmented;
use crate::ui::theme::{StudioTheme, prop_row};

#[derive(Debug, Clone)]
pub struct SurfaceToolParams {
    /// The result follows the surfaces when they change later.
    pub live: bool,
    /// The surfaces a fillet goes between, each by its object and its place in there. Empty for
    /// the first two that fit.
    pub between: Vec<(u64, usize)>,
    /// The edges that were clicked for an energy patch. Empty to find them by the selection.
    pub edges: Vec<EdgePick>,
    /// Which of them the continuity is set for. 0 is all.
    pub edge_side: usize,
    section: &'static str,
    r_start: f64,
    r_end: f64,
    variable: bool,
    form: f64,
    /// 0 picks the side by itself.
    side: usize,
    trim: bool,
    cont_a: &'static str,
    cont_b: &'static str,
    edge_a: &'static str,
    edge_b: &'static str,
    shape: f64,
    crown: f64,
    flip: bool,
    tube_r: f64,
    tube_trim: bool,
    keep_tube: bool,
    corner_cont: &'static str,
    setback: f64,
    fill_cont: &'static str,
    bubble: f64,
    tension: f64,
    fill_loop: usize,
    patches: bool,
    tolerance: f64,
    match_cont: &'static str,
    /// Whether the edges to match have been swapped.
    swapped: bool,
    flow: f64,
    reach: f64,
    far: &'static str,
    part: &'static str,
    points: bool,
}

impl Default for SurfaceToolParams {
    fn default() -> Self {
        Self {
            live: true,
            between: Vec::new(),
            edges: Vec::new(),
            edge_side: 0,
            section: "g2",
            r_start: 0.5,
            r_end: 0.5,
            variable: false,
            form: 1.0,
            side: 0,
            trim: true,
            cont_a: "G2",
            cont_b: "G2",
            edge_a: "auto",
            edge_b: "auto",
            shape: 1.0,
            crown: 0.0,
            flip: false,
            tube_r: 0.3,
            tube_trim: false,
            keep_tube: false,
            corner_cont: "G1",
            setback: 0.0,
            fill_cont: "G2",
            bubble: 0.0,
            tension: 0.0,
            fill_loop: 0,
            patches: false,
            tolerance: 1e-3,
            match_cont: "G2",
            swapped: false,
            flow: 1.0,
            reach: 1.0,
            far: "G0",
            part: "whole",
            points: true,
        }
    }
}

/// How much of an edge another one is matched to.
const PARTS: [&str; 2] = ["whole", "beside"];

const LEVELS: &[&str] = &["G0", "G1", "G2", "G3"];

const LEVELS_FROM_G1: [&str; 3] = ["G1", "G2", "G3"];

const SECTIONS: [&str; 6] = ["linear", "circular", "chordal", "g1", "g2", "g3"];

const EDGES: [&str; 5] = ["auto", "u0", "u1", "v0", "v1"];

/// Place of `value` among the values of a choice.
fn place(values: &[&str], value: &str) -> f64 {
    values.iter().position(|v| *v == value).unwrap_or(0) as f64
}

impl SurfaceToolParams {
    /// The continuity that an edge gets when it is clicked, as its place in the list.
    pub(crate) fn patch_level(&self) -> usize {
        place(LEVELS, self.fill_cont) as usize
    }

    /// Forgets how the last two edges had to be turned.
    pub(crate) fn start_matching(&mut self, tool: CreateTool) {
        if tool == CreateTool::Match {
            self.swapped = false;
        }
        if matches!(tool, CreateTool::Match | CreateTool::FreeformBlend) {
            self.flip = false;
            self.edges.truncate(2);
            (self.edge_a, self.edge_b) = ("auto", "auto");
        }
    }

    /// The dialog of `tool`, or `None` if it is not one of the surface tools.
    pub fn spec(&self, tool: CreateTool) -> Option<Spec> {
        use Kind::{Choice, Count, Length, Number};
        let level = |id, label, key, value: &str| {
            Param::new(id, label, key, Choice(LEVELS), place(LEVELS, value))
        };
        let (tool, title, hint, apply, mut params) = match tool {
            CreateTool::SurfaceFillet => {
                let chordal = self.section == "chordal";
                let mut params = vec![
                    Param::new("size", if chordal { "Width" } else { "Radius" }, Key::D, Length, self.r_start)
                        .range(0.001, 1000.0)
                        .quick(&[0.1, 0.25, 0.5, 1.0, 2.0]),
                    Param::new("section", "Section", Key::S, Choice(&["Linear", "Arc", "Chord", "G1", "G2", "G3"]), place(&SECTIONS, self.section))
                        .help("Linear is flat, Arc is round like a rolling ball, Chord keeps its width, G1 to G3 flow into the surfaces"),
                    Param::toggle("variable", "Two sizes", Key::V, self.variable),
                ];
                if self.variable {
                    params.push(Param::new("end", "End size", Key::E, Length, self.r_end).range(0.001, 1000.0));
                }
                if matches!(self.section, "g1" | "g2" | "g3") {
                    params.push(
                        Param::new("form", "Form", Key::F, Number, self.form)
                            .range(0.1, 2.0)
                            .help("How full the section is"),
                    );
                }
                params.extend([
                    Param::new("side", "Corner side", Key::C, Choice(&["First that fits", "Side 1", "Side 2", "Side 3", "Side 4"]), self.side as f64),
                    Param::toggle("trim", "Trim", Key::T, self.trim).help("Cuts the surfaces back to the fillet"),
                ]);
                (
                    "surface_fillet",
                    "Surface Fillet",
                    "Click the two surfaces. A click on a picked one lets it go.",
                    "Create Fillet",
                    params,
                )
            }
            CreateTool::FreeformBlend => (
                "freeform_blend",
                "Freeform Blend",
                "Click the two edges, or an edge and a curve. The first one is white.",
                "Create Blend",
                vec![
                    Param::new("shape", "Shape", Key::D, Number, self.shape)
                        .range(0.2, 3.0)
                        .help("How far the blend follows the surfaces before it turns"),
                    Param::new("crown", "Crown", Key::C, Number, self.crown).range(-1.0, 1.0).help(
                        "Fuller or flatter middle. Shows most where the sides meet at an angle, and hardly at all \
                         between level surfaces",
                    ),
                    level("cont_a", "First side", Key::A, self.cont_a),
                    level("cont_b", "Second side", Key::B, self.cont_b),
                    Param::toggle("flip", "Untwist", Key::F, self.flip).help("Runs the second edge backwards"),
                ],
            ),
            CreateTool::TubeOffset => (
                "tube_offset",
                "Tubular Offset",
                "Click a surface and a curve that lies on it.",
                "Create Rails",
                vec![
                    Param::new("radius", "Radius", Key::D, Length, self.tube_r)
                        .range(0.001, 1000.0)
                        .quick(&[0.1, 0.2, 0.3, 0.5, 1.0]),
                    Param::toggle("trim", "Cut strip", Key::T, self.tube_trim)
                        .help("Cuts the strip under the tube out of the surface"),
                    Param::toggle("keep", "Keep tube", Key::K, self.keep_tube),
                ],
            ),
            CreateTool::CornerBlend => (
                "corner_blend",
                "Corner Blend",
                "Click the three or more fillets that meet at the corner, in any order.",
                "Close Corner",
                vec![
                    Param::new("setback", "Setback", Key::D, Length, self.setback)
                        .range(0.0, 1000.0)
                        .quick(&[0.0, 0.1, 0.25, 0.5])
                        .help("How far the fillets are cut back from the corner"),
                    Param::new("continuity", "Continuity", Key::C, Choice(&LEVELS_FROM_G1), place(&LEVELS_FROM_G1, self.corner_cont)),
                ],
            ),
            CreateTool::EnergyPatch => {
                let level_now = match self.edges.get(self.edge_side.wrapping_sub(1)) {
                    Some(edge) => edge.level as f64,
                    None => place(LEVELS, self.fill_cont),
                };
                let mut params = vec![
                    Param::new("bulge", "Bulge", Key::D, Length, self.bubble)
                        .range(-1000.0, 1000.0)
                        .quick(&[-0.5, 0.0, 0.5, 1.0]),
                    Param::new("continuity", "Continuity", Key::C, Choice(LEVELS), level_now)
                        .help("How smoothly it meets the surfaces. Curves alone are always G0"),
                    Param::new("tension", "Tension", Key::T, Number, self.tension)
                        .range(0.0, 10.0)
                        .help("0 bends the least, more pulls it tight"),
                    Param::toggle("patches", "Four-sided", Key::P, self.patches)
                        .help("Four-sided patches instead of one trimmed surface"),
                    Param::new("tolerance", "Gap allowed", Key::G, Length, self.tolerance).range(1e-6, 0.1),
                ];
                if self.edges.is_empty() {
                    params.push(
                        Param::new("loop", "Opening", Key::O, Count, self.fill_loop as f64 + 1.0)
                            .range(1.0, 16.0)
                            .help("If the surfaces have several openings, the shortest comes first"),
                    );
                } else {
                    params.insert(
                        1,
                        Param::new("side", "Edge", Key::E, Count, self.edge_side as f64)
                            .range(0.0, self.edges.len() as f64)
                            .help("The edge that the continuity is set for, white in the view")
                            .zero("All"),
                    );
                }
                (
                    "fill_surface",
                    "Energy Patch",
                    "Click three or more edges or curves around an opening. A second click lets one go.",
                    "Create Patch",
                    params,
                )
            }
            CreateTool::Match => (
                "match_surface",
                "Match",
                "Click the edge to move, then the edge it goes to. The first one is white.",
                "Match",
                vec![
                    Param::new("flow", "Flow", Key::D, Number, self.flow)
                        .range(0.1, 3.0)
                        .quick(&[0.5, 1.0, 1.5, 2.0])
                        .help("How far the surface goes on straight before it turns"),
                    level("continuity", "Continuity", Key::C, self.match_cont),
                    Param::new("reach", "Reach", Key::R, Number, self.reach)
                        .range(0.0, 1.0)
                        .quick(&[0.0, 0.5, 1.0])
                        .help("How far the change runs into the surface"),
                    Param::new("far", "Far edge", Key::F, Choice(FAR), place(FAR, self.far))
                        .help("What stays as it is at the opposite edge"),
                    Param::new("part", "Goes to", Key::A, Choice(&["Whole edge", "Nearest part"]), place(&PARTS, self.part))
                        .help("All of the other edge, or only what lies beside this one"),
                    Param::toggle("swap", "Swap", Key::S, self.swapped).help("Moves the other edge instead"),
                    Param::toggle("flip", "Untwist", Key::U, self.flip).help("Runs the other edge backwards"),
                    Param::toggle("add_points", "Add points", Key::P, self.points)
                        .help("Adds control points along the edge until it fits. Off keeps their number"),
                    Param::new("tolerance", "Gap allowed", Key::G, Length, self.tolerance).range(1e-6, 0.1),
                ],
            ),
            _ => return None,
        };
        // What changes a surface is a step of it, and follows nothing.
        if tool != "match_surface" {
            params.push(Param::toggle("live", "Keep linked", Key::L, self.live).help(
                "Follows the surfaces when they are moved or reshaped later. Off keeps it as it is",
            ));
        }
        Some(Spec {
            tool,
            title: title.into(),
            hint,
            apply,
            params,
        })
    }

    /// Sets an option of [`Self::spec`].
    pub fn set(&mut self, tool: CreateTool, id: &str, v: f64) {
        let on = v > 0.5;
        let at = v.max(0.0) as usize;
        let pick = |values: &[&'static str]| values[at.min(values.len() - 1)];
        match (tool, id) {
            (_, "live") => self.live = on,
            (CreateTool::SurfaceFillet, "size") => self.r_start = v,
            (CreateTool::SurfaceFillet, "section") => self.section = pick(&SECTIONS),
            (CreateTool::SurfaceFillet, "variable") => {
                if on && !self.variable {
                    self.r_end = self.r_start;
                }
                self.variable = on;
            }
            (CreateTool::SurfaceFillet, "end") => self.r_end = v,
            (CreateTool::SurfaceFillet, "form") => self.form = v,
            (CreateTool::SurfaceFillet, "side") => self.side = at,
            (CreateTool::SurfaceFillet, "trim") => self.trim = on,
            (CreateTool::FreeformBlend, "shape") => self.shape = v,
            (CreateTool::FreeformBlend, "crown") => self.crown = v,
            (CreateTool::FreeformBlend, "cont_a") => self.cont_a = pick(LEVELS),
            (CreateTool::FreeformBlend, "cont_b") => self.cont_b = pick(LEVELS),
            (CreateTool::FreeformBlend, "flip") => self.flip = on,
            (CreateTool::TubeOffset, "radius") => self.tube_r = v,
            (CreateTool::TubeOffset, "trim") => self.tube_trim = on,
            (CreateTool::TubeOffset, "keep") => self.keep_tube = on,
            (CreateTool::CornerBlend, "setback") => self.setback = v,
            (CreateTool::CornerBlend, "continuity") => self.corner_cont = pick(&LEVELS_FROM_G1),
            (CreateTool::EnergyPatch, "bulge") => self.bubble = v,
            (CreateTool::EnergyPatch, "side") => self.edge_side = at.min(self.edges.len()),
            (CreateTool::EnergyPatch, "continuity") => {
                match self.edges.get_mut(self.edge_side.wrapping_sub(1)) {
                    Some(edge) => edge.level = at.min(3),
                    None => {
                        self.fill_cont = pick(LEVELS);
                        self.edges.iter_mut().for_each(|e| e.level = at.min(3));
                    }
                }
            }
            (CreateTool::EnergyPatch, "tension") => self.tension = v,
            (CreateTool::EnergyPatch, "patches") => self.patches = on,
            (CreateTool::EnergyPatch, "loop") => self.fill_loop = at.max(1) - 1,
            (CreateTool::EnergyPatch | CreateTool::Match, "tolerance") => self.tolerance = v,
            (CreateTool::Match, "flow") => self.flow = v,
            (CreateTool::Match, "continuity") => self.match_cont = pick(LEVELS),
            (CreateTool::Match, "reach") => self.reach = v,
            (CreateTool::Match, "far") => self.far = pick(FAR),
            (CreateTool::Match, "part") => self.part = pick(&PARTS),
            (CreateTool::Match, "swap") => {
                if on != self.swapped && self.edges.len() == 2 {
                    self.edges.swap(0, 1);
                }
                self.swapped = on;
            }
            (CreateTool::Match, "flip") => self.flip = on,
            (CreateTool::Match, "add_points") => self.points = on,
            _ => {}
        }
    }

    /// Takes over the values of a command made by [`Self::json`].
    pub fn read(&mut self, tool: CreateTool, json: &str) {
        let num = |key: &str, now: f64| json_f64(json, key, now);
        let on = |key: &str, now: bool| json_bool(json, key, now);
        let name = |key: &str, values: &[&'static str], now: &'static str| {
            let v = json_str(json, key, now);
            values.iter().find(|x| **x == v).copied().unwrap_or(now)
        };
        self.live = on("live", false);
        match tool {
            CreateTool::SurfaceFillet => {
                self.section = name("section", &SECTIONS, self.section);
                self.r_start = num("r_start", self.r_start);
                self.r_end = num("r_end", self.r_start);
                self.variable = (self.r_end - self.r_start).abs() > 1e-9;
                self.form = num("form", self.form);
                self.side = num("side", 0.0) as usize;
                self.trim = on("trim", self.trim);
                self.between = faces_between(json);
            }
            CreateTool::FreeformBlend => {
                self.cont_a = name("cont_a", LEVELS, self.cont_a);
                self.cont_b = name("cont_b", LEVELS, self.cont_b);
                self.edge_a = name("edge_a", &EDGES, self.edge_a);
                self.edge_b = name("edge_b", &EDGES, self.edge_b);
                self.shape = num("shape", self.shape);
                self.crown = num("crown", self.crown);
                self.flip = on("flip", false);
                self.edges = EdgePick::read(json);
            }
            CreateTool::TubeOffset => {
                self.tube_r = num("radius", self.tube_r);
                self.tube_trim = on("trim", self.tube_trim);
                self.keep_tube = on("keep_tube", self.keep_tube);
            }
            CreateTool::CornerBlend => {
                self.corner_cont = name("continuity", LEVELS, self.corner_cont);
                self.setback = num("setback", self.setback);
            }
            CreateTool::EnergyPatch => {
                self.fill_cont = name("continuity", LEVELS, self.fill_cont);
                self.bubble = num("bubble", self.bubble);
                self.tension = num("tension", self.tension);
                self.tolerance = num("tolerance", self.tolerance);
                self.fill_loop = num("loop", 0.0) as usize;
                self.patches = on("patches", self.patches);
                self.edges = EdgePick::read(json);
                self.edge_side = 0;
            }
            CreateTool::Match => {
                self.match_cont = name("continuity", LEVELS, self.match_cont);
                self.flow = num("flow", self.flow);
                self.reach = num("reach", self.reach);
                self.far = name("far", FAR, self.far);
                self.part = name("part", &PARTS, self.part);
                self.flip = on("flip", false);
                self.points = on("add_points", self.points);
                self.tolerance = num("tolerance", self.tolerance);
                self.edges = EdgePick::read(json);
                self.swapped = false;
            }
            _ => {}
        }
    }

    /// Another edge runs as it does.
    pub(crate) fn flip_back(&mut self) {
        self.flip = false;
    }

    /// The document command of `tool` for the bodies `ids` (a JSON list).
    pub fn json(&self, tool: CreateTool, ids: &str) -> Option<String> {
        let p = self;
        let (op, options) = match tool {
            CreateTool::SurfaceFillet => {
                let end = if p.variable { p.r_end } else { p.r_start };
                let mut options = format!(
                    r#""section":"{}","r_start":{:.6},"r_end":{end:.6},"form":{:.4},"side":{},"trim":{}"#,
                    p.section, p.r_start, p.form, p.side, p.trim
                );
                if !p.between.is_empty() {
                    let flat: Vec<u64> = p.between.iter().flat_map(|f| [f.0, f.1 as u64]).collect();
                    options += &format!(r#","between":{flat:?}"#);
                }
                ("surface_fillet", options)
            }
            CreateTool::FreeformBlend => {
                let mut options = format!(
                    r#""cont_a":"{}","cont_b":"{}","shape":{:.4},"crown":{:.4},"flip":{}"#,
                    p.cont_a, p.cont_b, p.shape, p.crown, p.flip
                );
                // Older steps name sides of the surfaces.
                if !p.edges.is_empty() {
                    options += &format!(r#","edges":{}"#, EdgePick::write(&p.edges));
                } else if (p.edge_a, p.edge_b) != ("auto", "auto") {
                    options += &format!(r#","edge_a":"{}","edge_b":"{}""#, p.edge_a, p.edge_b);
                }
                ("freeform_blend", options)
            }
            CreateTool::TubeOffset => {
                let options = format!(
                    r#""radius":{:.6},"trim":{},"keep_tube":{}"#,
                    p.tube_r, p.tube_trim, p.keep_tube
                );
                ("tube_offset", options)
            }
            CreateTool::CornerBlend => (
                "corner_blend",
                format!(
                    r#""continuity":"{}","setback":{:.6}"#,
                    p.corner_cont, p.setback
                ),
            ),
            CreateTool::EnergyPatch => {
                let mut options = format!(
                    r#""continuity":"{}","bubble":{:.6},"tension":{:.4},"tolerance":{:.8},"loop":{},"patches":{}"#,
                    p.fill_cont, p.bubble, p.tension, p.tolerance, p.fill_loop, p.patches
                );
                if !p.edges.is_empty() {
                    options += &format!(r#","edges":{}"#, EdgePick::write(&p.edges));
                }
                ("fill_surface", options)
            }
            CreateTool::Match => {
                if p.edges.len() != 2 {
                    return None;
                }
                return Some(format!(
                    r#"{{"op":"match_surface","ids":{ids},"edges":{},"continuity":"{}","flow":{:.4},"reach":{:.4},"far":"{}","part":"{}","flip":{},"add_points":{},"tolerance":{:.8}}}"#,
                    EdgePick::write(&p.edges),
                    p.match_cont,
                    p.flow,
                    p.reach,
                    p.far,
                    p.part,
                    p.flip,
                    p.points,
                    p.tolerance
                ));
            }
            _ => return None,
        };
        Some(format!(
            r#"{{"op":"{op}","ids":{ids},{options},"live":{}}}"#,
            p.live
        ))
    }
}

/// A row of buttons of which one is on.
pub(crate) fn choice<T: Copy + PartialEq>(
    ui: &mut egui::Ui,
    theme: &StudioTheme,
    label: &str,
    options: &[(T, &str)],
    value: &mut T,
) {
    prop_row(ui, theme, label, |ui| {
        let names: Vec<&str> = options.iter().map(|o| o.1).collect();
        let taken = options.iter().position(|o| o.0 == *value);
        let room = ui.available_width();
        if let Some(i) = segmented(ui, theme, &names, taken.unwrap_or(usize::MAX), room) {
            *value = options[i].0;
        }
    });
}

impl StudioApp {
    /// What is picked for the command, and whether that will do.
    pub fn selection_text(&self) -> (String, bool) {
        if self.create_tool == Some(CreateTool::Match) {
            let text = match self.params.surf.edges.len() {
                0 => "Nothing picked yet",
                1 => "One edge picked, click the one it goes to",
                _ => "Two edges picked",
            };
            return (text.into(), self.params.surf.edges.len() == 2);
        }
        let (mut surfaces, mut curves, mut other) = (0, 0, 0);
        for b in self
            .doc
            .bodies
            .iter()
            .filter(|b| self.selected_ids.contains(&b.id))
        {
            match &b.kind {
                BodyKind::Surfaces { faces } => surfaces += faces.len(),
                BodyKind::BezierGroup { patches, .. } => surfaces += patches.len(),
                BodyKind::Curve3D { .. } => curves += 1,
                _ => other += 1,
            }
        }
        let edges = self.params.surf.edges.len();
        let between = match self.params.surf.between.as_slice() {
            _ if self.create_tool != Some(CreateTool::SurfaceFillet) => None,
            [] => None,
            [_] => Some("One surface picked, click the second one"),
            _ => Some("Two surfaces picked"),
        };
        let blends = self.create_tool == Some(CreateTool::FreeformBlend);
        let clicked = self.create_tool.is_some_and(CreateTool::picks_edges) && edges > 0;
        if clicked {
            surfaces = edges;
        }
        let mut text = between.map_or_else(
            || {
                let what = if clicked { "edge" } else { "surface" };
                let of =
                    |n: usize, one: &str| format!("{n} {one}{}", if n == 1 { "" } else { "s" });
                match (surfaces, curves) {
                    (0, 0) => "Nothing picked yet".into(),
                    (n, 0) => of(n, what),
                    (0, n) => of(n, "curve"),
                    (n, m) => format!("{}, {}", of(n, what), of(m, "curve")),
                }
            },
            str::to_owned,
        );
        if other > 0 {
            text += &format!(", {other} unsuitable");
        }
        // A fillet needs the second surface, and a patch at least three sides.
        let enough = if blends {
            surfaces + curves == 2
        } else if clicked {
            edges + curves >= 3
        } else if self.create_tool == Some(CreateTool::EnergyPatch) && surfaces == 0 {
            curves >= 3
        } else if self.create_tool == Some(CreateTool::CornerBlend) {
            surfaces >= 3
        } else if self.create_tool == Some(CreateTool::TubeOffset) {
            (surfaces, curves) == (1, 1)
        } else {
            between.is_none() || self.params.surf.between.len() != 1
        };
        if blends && !enough && surfaces + curves == 1 {
            text += ", click the second side";
        } else if self.create_tool == Some(CreateTool::TubeOffset) && surfaces + curves == 1 {
            text += if curves == 0 {
                ", click a curve on it"
            } else {
                ", click the surface under it"
            };
        } else if self.create_tool == Some(CreateTool::CornerBlend) && matches!(surfaces, 1 | 2) {
            text += ", click the next fillet";
        } else if surfaces + curves > 0
            && !enough
            && self.create_tool == Some(CreateTool::EnergyPatch)
        {
            text += ", three or more needed";
        }
        (text, enough && surfaces + curves > 0 && other == 0)
    }
}
