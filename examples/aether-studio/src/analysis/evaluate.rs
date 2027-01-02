//! Measurements on NURBS curves and surfaces for the *Evaluate* panel: where faces and curves meet
//! and how smoothly, deviation, curvature combs, smallest radius, draft and highlight lines. A
//! result holds its figures for the panel and the marks drawn in the viewport.

use kernel_class_a::Continuity;
use kernel_diag::{
    ContinuityOptions, ContinuityReadout, DeviationOptions, DraftClass, EvalFace, ShadingMode,
    curvature_comb_report, curve_curve_deviation, curve_surface_deviation, draft_angle_report,
    locate_curve_continuity, locate_surface_continuity, min_curve_radius, min_surface_radius,
    shade_face, surface_surface_deviation,
};
use kernel_geom::{NurbsCurve, ParametricSurface, TrimmedNurbsSurface};
use kernel_math::{DVec2, DVec3};

use crate::app::workbench::LengthUnit;
use crate::document::state::StudioDoc;
use crate::objects::kind::BodyKind;
use crate::render::uploads::{DynamicLineBatch, DynamicPointBatch};
use crate::view::matrix::MAT4_IDENTITY;

pub const GOOD: [f32; 4] = [0.14, 0.90, 0.50, 1.0];

pub const WARN: [f32; 4] = [0.98, 0.78, 0.16, 1.0];

pub const BAD: [f32; 4] = [0.98, 0.24, 0.28, 1.0];

const TEETH: [f32; 4] = [0.30, 0.78, 0.98, 0.85];

const LIGHT: [f32; 4] = [0.88, 0.10, 0.62, 1.0];

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Measurement {
    Continuity,
    Deviation,
    Comb,
    Radius,
    Draft,
    Highlight,
}

impl Measurement {
    pub const ALL: [Self; 6] = [
        Self::Continuity,
        Self::Deviation,
        Self::Comb,
        Self::Radius,
        Self::Draft,
        Self::Highlight,
    ];

    pub fn label(self) -> &'static str {
        match self {
            Self::Continuity => "Continuity",
            Self::Deviation => "Deviation",
            Self::Comb => "Curve Comb",
            Self::Radius => "Min Radius",
            Self::Draft => "Draft",
            Self::Highlight => "Highlights",
        }
    }

    pub fn help(self) -> &'static str {
        match self {
            Self::Continuity => {
                "Finds where the selected curves and surfaces meet and how smoothly (G0–G3)"
            }
            Self::Deviation => "Distance of the first selected object from the second",
            Self::Comb => "Curvature comb, inflections and tightest bend of the selected curves",
            Self::Radius => "Tightest bend of the selected curves and surfaces",
            Self::Draft => "Draft angle and undercuts for the chosen pull direction",
            Self::Highlight => "Reflection of parallel light lines, the same from every view",
        }
    }
}

#[derive(Debug, Clone)]
pub struct EvaluateOptions {
    pub target: Continuity,
    /// Edges further apart than this do not count as meeting.
    pub search_distance: f64,
    /// Length of the longest comb tooth relative to the curve.
    pub comb_scale: f64,
    /// 0, 1, 2 for X, Y, Z.
    pub pull_axis: usize,
    pub pull_negative: bool,
    pub flip_normals: bool,
    pub draft_deg: f64,
    pub highlight_lines: usize,
    /// Direction of the light lines, turned about the vertical.
    pub highlight_deg: f64,
}

impl Default for EvaluateOptions {
    fn default() -> Self {
        Self {
            target: Continuity::G2,
            search_distance: 0.1,
            comb_scale: 0.25,
            pull_axis: 2,
            pull_negative: false,
            flip_normals: false,
            draft_deg: 3.0,
            highlight_lines: 12,
            highlight_deg: 0.0,
        }
    }
}

#[derive(Debug, Clone)]
pub struct Row {
    pub text: String,
    /// `None` for plain information.
    pub grade: Option<[f32; 4]>,
}

/// A reading of a place where two things meet.
#[derive(Debug, Clone)]
pub struct Reading {
    pub label: &'static str,
    pub text: String,
    pub good: bool,
    /// Whether the wanted level needs it.
    pub needed: bool,
}

/// A place where two surfaces or curves meet.
#[derive(Debug, Clone)]
pub struct Meeting {
    pub names: [String; 2],
    pub bodies: [u64; 2],
    pub surfaces: bool,
    /// How smoothly they meet. `None` if they do not touch.
    pub level: Option<Continuity>,
    /// Whether that is as smooth as wanted.
    pub good: bool,
    pub readings: [Reading; 4],
    /// Where it is worst, first of all in what misses the wanted level.
    pub worst: DVec3,
}

impl Evaluation {
    /// How many places meet as smoothly as wanted, and of how many.
    pub fn good_of_all(&self) -> (usize, usize) {
        let good = self.meetings.iter().filter(|m| m.good).count();
        (good, self.meetings.len())
    }
}

#[derive(Debug, Clone)]
pub struct Evaluation {
    pub kind: Measurement,
    pub rows: Vec<Row>,
    /// Those to repair come first.
    pub meetings: Vec<Meeting>,
    lines: Vec<DynamicLineBatch>,
    points: Vec<DynamicPointBatch>,
}

impl Evaluation {
    fn new(kind: Measurement) -> Self {
        Self {
            kind,
            rows: Vec::new(),
            meetings: Vec::new(),
            lines: Vec::new(),
            points: Vec::new(),
        }
    }

    fn row(&mut self, text: String, grade: Option<[f32; 4]>) {
        self.rows.push(Row { text, grade });
    }

    fn line(
        &mut self,
        segments: Vec<[DVec3; 2]>,
        color: [f32; 4],
        width_px: f32,
        depth_test: bool,
    ) {
        if !segments.is_empty() {
            self.lines.push(DynamicLineBatch {
                segments,
                model: MAT4_IDENTITY,
                color,
                width_px,
                depth_test,
            });
        }
    }

    fn mark(&mut self, points: Vec<DVec3>, color: [f32; 4], size_px: f32) {
        if !points.is_empty() {
            self.points.push(DynamicPointBatch {
                points,
                color,
                size_px,
            });
        }
    }
}

/// The last result with the document revision it belongs to.
#[derive(Debug, Default)]
pub struct EvaluateState {
    pub options: EvaluateOptions,
    pub result: Option<(u64, Evaluation)>,
    /// What the result is about, for measuring it again when the model changes.
    pub measured: Vec<u64>,
    /// How long that took.
    pub took: std::time::Duration,
}

impl EvaluateState {
    /// The result, unless the model has changed since.
    pub fn current(&self, doc_rev: u64) -> Option<&Evaluation> {
        self.result
            .as_ref()
            .filter(|r| r.0 == doc_rev)
            .map(|r| &r.1)
    }

    pub fn emit_3d_overlays(
        &self,
        doc_rev: u64,
        lines: &mut Vec<DynamicLineBatch>,
        points: &mut Vec<DynamicPointBatch>,
    ) {
        if let Some(e) = self.current(doc_rev) {
            lines.extend(e.lines.iter().cloned());
            points.extend(e.points.iter().cloned());
        }
    }
}

struct Target {
    id: u64,
    name: String,
    faces: Vec<TrimmedNurbsSurface>,
    curve: Option<NurbsCurve>,
}

/// The selected bodies, or every visible one if nothing is selected. Bodies that are neither curves
/// nor NURBS surfaces are left out.
fn targets(doc: &StudioDoc, selected: &[u64]) -> Result<Vec<Target>, String> {
    let bodies: Vec<_> = if selected.is_empty() {
        doc.bodies.iter().filter(|b| b.in_scene()).collect()
    } else {
        selected
            .iter()
            .filter_map(|id| doc.bodies.iter().find(|b| b.id == *id))
            .collect()
    };
    let mut out = Vec::new();
    for b in bodies {
        let t = Target {
            id: b.id,
            name: b.name.clone(),
            faces: b.kind.faces(),
            curve: match &b.kind {
                BodyKind::Curve3D { curve, .. } => Some(curve.clone()),
                _ => None,
            },
        };
        if t.curve.is_some() || !t.faces.is_empty() {
            out.push(t);
        }
    }
    Ok(out)
}

/// Runs a measurement on the selected bodies. Lengths in the text are in `unit`.
pub fn evaluate(
    doc: &StudioDoc,
    selected: &[u64],
    kind: Measurement,
    options: &EvaluateOptions,
    unit: LengthUnit,
) -> Result<Evaluation, String> {
    let targets = targets(doc, selected)?;
    if targets.is_empty() {
        return Err("Select NURBS surfaces or curves to evaluate".into());
    }
    let mut out = Evaluation::new(kind);
    let length = |x: f64| format!("{:.4} {}", x * unit.factor(), unit.suffix());
    match kind {
        Measurement::Continuity => continuity(&targets, options, &length, &mut out)?,
        Measurement::Deviation => deviation(&targets, &length, &mut out)?,
        Measurement::Comb => combs(&targets, options, &length, &mut out)?,
        Measurement::Radius => radii(&targets, &length, &mut out),
        Measurement::Draft => draft(&targets, options, &mut out)?,
        Measurement::Highlight => highlights(&targets, options, &mut out)?,
    }
    Ok(out)
}

fn labelled_faces(targets: &[Target]) -> Vec<(String, EvalFace<'_>, u64)> {
    targets
        .iter()
        .flat_map(|t| {
            t.faces.iter().enumerate().map(|(i, f)| {
                let many = t.faces.len() > 1;
                let name = if many {
                    format!("{}·{}", t.name, i + 1)
                } else {
                    t.name.clone()
                };
                (name, EvalFace::from(f), t.id)
            })
        })
        .collect()
}

/// Lines between neighbouring points, left out where a gap is much wider than usual.
fn joined(points: &[DVec3]) -> Vec<[DVec3; 2]> {
    let mut far: Vec<f64> = (points.windows(2))
        .map(|w| (w[1] - w[0]).length())
        .collect();
    far.sort_by(f64::total_cmp);
    let usual = far.get(far.len() / 2).copied().unwrap_or(0.0);
    (points.windows(2))
        .filter(|w| (w[1] - w[0]).length() <= 3.0 * usual)
        .map(|w| [w[0], w[1]])
        .collect()
}

fn continuity(
    targets: &[Target],
    options: &EvaluateOptions,
    length: &impl Fn(f64) -> String,
    out: &mut Evaluation,
) -> Result<(), String> {
    let o = ContinuityOptions {
        search_distance: options.search_distance,
        ..Default::default()
    };
    let grade = |level: Option<Continuity>| match level {
        Some(l) if l >= options.target => GOOD,
        Some(l) if l >= Continuity::G1 => WARN,
        _ => BAD,
    };
    let readings = |r: &ContinuityReadout| {
        let of = |label, text, good, level| Reading {
            label,
            text,
            good,
            needed: options.target >= level,
        };
        let (gap, angle) = (r.gap.value, r.angle_deg.value);
        let (bend, rate) = (r.curvature_percent.value, r.rate_percent.value);
        [
            of("Gap", length(gap), gap <= o.position, Continuity::G0),
            of(
                "Angle",
                format!("{angle:.2}°"),
                angle <= o.angle_deg,
                Continuity::G1,
            ),
            of(
                "Curvature",
                format!("{bend:.1} %"),
                bend <= o.curvature_percent,
                Continuity::G2,
            ),
            of(
                "Flow",
                format!("{rate:.1} %"),
                rate <= o.rate_percent,
                Continuity::G3,
            ),
        ]
    };
    // The first reading that misses the target, as that is the one to repair.
    let worst = |r: &ContinuityReadout| {
        if r.gap.value > o.position {
            r.gap.point
        } else if r.angle_deg.value > o.angle_deg {
            r.angle_deg.point
        } else if r.curvature_percent.value > o.curvature_percent {
            r.curvature_percent.point
        } else {
            r.rate_percent.point
        }
    };

    let faces = labelled_faces(targets);
    let only: Vec<EvalFace<'_>> = faces.iter().map(|f| f.1).collect();
    for seam in locate_surface_continuity(&only, &o) {
        let color = grade(seam.level);
        out.meetings.push(Meeting {
            names: [faces[seam.a].0.clone(), faces[seam.b].0.clone()],
            bodies: [faces[seam.a].2, faces[seam.b].2],
            surfaces: true,
            level: seam.level,
            good: color == GOOD,
            readings: readings(&seam.readout),
            worst: worst(&seam.readout),
        });
        out.line(joined(&seam.points), color, 4.0, false);
        out.mark(seam.points, color, 6.0);
        if color != GOOD {
            out.mark(vec![worst(&seam.readout)], BAD, 13.0);
        }
    }
    let curves: Vec<(&str, &NurbsCurve, u64)> = targets
        .iter()
        .filter_map(|t| Some((t.name.as_str(), t.curve.as_ref()?, t.id)))
        .collect();
    let only: Vec<&NurbsCurve> = curves.iter().map(|c| c.1).collect();
    for joint in locate_curve_continuity(&only, &o) {
        let color = grade(joint.level);
        out.meetings.push(Meeting {
            names: [joint.a.0, joint.b.0].map(|k| curves[k].0.to_owned()),
            bodies: [joint.a.0, joint.b.0].map(|k| curves[k].2),
            surfaces: false,
            level: joint.level,
            good: color == GOOD,
            readings: readings(&joint.readout),
            worst: joint.readout.gap.point,
        });
        out.mark(vec![joint.readout.gap.point], color, 12.0);
    }
    out.meetings.sort_by_key(|m| (m.good, m.level));
    if out.meetings.is_empty() {
        let near = length(options.search_distance);
        out.row(format!("Nothing meets within {near}"), Some(WARN));
    }
    Ok(())
}

fn deviation(
    targets: &[Target],
    length: &impl Fn(f64) -> String,
    out: &mut Evaluation,
) -> Result<(), String> {
    let [a, b] = targets else {
        return Err(
            "Select two objects: the one to measure, then the reference (Shift+Click)".into(),
        );
    };
    let o = DeviationOptions {
        stations: 5,
        ..Default::default()
    };
    // A body of several faces is as far away as its nearest one, so single faces are compared.
    let single = |t: &Target| t.faces.len() <= 1;
    if !(single(a) && single(b)) {
        return Err("Deviation compares single surfaces or curves, not groups of surfaces".into());
    }
    let report = match (&a.curve, a.faces.first(), &b.curve, b.faces.first()) {
        (Some(c), _, Some(r), _) => curve_curve_deviation(c, r, &o),
        (Some(c), _, _, Some(r)) => curve_surface_deviation(c, EvalFace::from(r), &o),
        (_, Some(s), _, Some(r)) => {
            surface_surface_deviation(EvalFace::from(s), EvalFace::from(r), &o)
        }
        _ => {
            return Err(
                "A surface cannot be measured against a curve: select the curve first".into(),
            );
        }
    }
    .ok_or("The two objects do not lie over each other")?;
    out.row(format!("{} from {}", a.name, b.name), None);
    out.row(format!("Largest: {}", length(report.max.distance)), None);
    out.row(format!("Mean: {}", length(report.mean)), None);
    out.row(format!("Smallest: {}", length(report.min.distance)), None);
    let past = if report.overrun > 0 {
        format!(", {} past the edge left out", report.overrun)
    } else {
        String::new()
    };
    out.row(format!("{} points{past}", report.samples), None);
    for (s, color) in [(report.max, BAD), (report.min, GOOD)] {
        out.line(vec![[s.point, s.reference]], color, 2.6, false);
        out.mark(vec![s.point], color, 12.0);
    }
    Ok(())
}

fn combs(
    targets: &[Target],
    options: &EvaluateOptions,
    length: &impl Fn(f64) -> String,
    out: &mut Evaluation,
) -> Result<(), String> {
    for t in targets {
        let Some(c) = &t.curve else { continue };
        let r = curvature_comb_report(c, 32, 1.0);
        let arc: f64 = r
            .samples
            .windows(2)
            .map(|w| (w[1].point - w[0].point).length())
            .sum();
        let peak = r
            .samples
            .iter()
            .map(|s| (s.comb_tip - s.point).length())
            .fold(0.0, f64::max);
        if peak > 0.0 && peak.is_finite() {
            let scale = options.comb_scale * arc / peak;
            let tips: Vec<DVec3> = r
                .samples
                .iter()
                .map(|s| s.point + (s.comb_tip - s.point) * scale)
                .collect();
            out.line(
                r.samples
                    .iter()
                    .zip(&tips)
                    .map(|(s, tip)| [s.point, *tip])
                    .collect(),
                TEETH,
                1.1,
                false,
            );
            out.line(
                tips.windows(2).map(|w| [w[0], w[1]]).collect(),
                TEETH,
                2.0,
                false,
            );
        }
        let bend = r
            .min_radius
            .as_ref()
            .map_or("straight".into(), |m| format!("R min {}", length(m.radius)));
        out.row(
            format!("{}: {bend} · {} inflection(s)", t.name, r.inflections.len()),
            None,
        );
        out.mark(r.inflections.iter().map(|i| i.point).collect(), WARN, 11.0);
        out.mark(r.min_radius.iter().map(|m| m.point).collect(), BAD, 11.0);
    }
    if out.rows.is_empty() {
        return Err("Select one or more curves for a curvature comb".into());
    }
    Ok(())
}

fn radii(targets: &[Target], length: &impl Fn(f64) -> String, out: &mut Evaluation) {
    let mut found: Vec<(String, Option<(f64, DVec3)>)> = targets
        .iter()
        .filter_map(|t| {
            let c = t.curve.as_ref()?;
            Some((
                t.name.clone(),
                min_curve_radius(c).map(|m| (m.radius, m.point)),
            ))
        })
        .collect();
    found.extend(labelled_faces(targets).into_iter().map(|(name, f, _)| {
        (
            name,
            min_surface_radius(f, 9).min.map(|m| (m.radius, m.point)),
        )
    }));
    for (name, r) in found {
        match r {
            Some((radius, point)) => {
                out.row(format!("{name}: {}", length(radius)), None);
                out.mark(vec![point], WARN, 13.0);
            }
            None => out.row(format!("{name}: no bend"), None),
        }
    }
}

fn draft(
    targets: &[Target],
    options: &EvaluateOptions,
    out: &mut Evaluation,
) -> Result<(), String> {
    let axis = [DVec3::X, DVec3::Y, DVec3::Z][options.pull_axis.min(2)];
    let pull = if options.pull_negative { -axis } else { axis };
    let mut marks: [Vec<DVec3>; 3] = Default::default();
    for (name, f, _) in labelled_faces(targets) {
        let Some(r) = draft_angle_report(f, pull, options.draft_deg, options.flip_normals, 9)
        else {
            continue;
        };
        for s in &r.samples {
            let k = match s.class {
                DraftClass::Good => 0,
                DraftClass::Low => 1,
                DraftClass::Undercut => 2,
            };
            marks[k].push(s.point);
        }
        let color = if r.undercut_area > 0.0 {
            BAD
        } else if r.low_area > 0.0 {
            WARN
        } else {
            GOOD
        };
        out.row(
            format!(
                "{name}: {:.1}° to {:.1}° · good {:.0}% · low {:.0}% · undercut {:.0}%",
                r.min.angle_deg,
                r.max.angle_deg,
                100.0 * r.good_area,
                100.0 * r.low_area,
                100.0 * r.undercut_area
            ),
            Some(color),
        );
    }
    if out.rows.is_empty() {
        return Err("Select one or more surfaces for the draft check".into());
    }
    for (points, color) in marks.into_iter().zip([GOOD, WARN, BAD]) {
        out.mark(points, color, 6.5);
    }
    Ok(())
}

/// Where the edge between two corners crosses whole numbers of the stripe value.
fn crossings(a: (f64, DVec3), b: (f64, DVec3), level: f64) -> Option<DVec3> {
    ((a.0 < level) != (b.0 < level)).then(|| a.1 + (b.1 - a.1) * ((level - a.0) / (b.0 - a.0)))
}

fn highlights(
    targets: &[Target],
    options: &EvaluateOptions,
    out: &mut Evaluation,
) -> Result<(), String> {
    const N: usize = 96;
    let faces = labelled_faces(targets);
    if faces.is_empty() {
        return Err("Select one or more surfaces for highlight lines".into());
    }
    let (mut lo, mut hi) = (DVec3::splat(f64::INFINITY), DVec3::splat(f64::NEG_INFINITY));
    for (_, f, _) in &faces {
        let b = f.surface.bounding_box();
        (lo, hi) = (lo.min(b.min()), hi.max(b.max()));
    }
    let size = (hi - lo).length();
    let angle = options.highlight_deg.to_radians();
    // The lines hang above the model like the lamps of an inspection bay.
    let mode = ShadingMode::Highlight {
        origin: (lo + hi) * 0.5 + DVec3::Z * size,
        plane_normal: DVec3::Z,
        line: DVec3::new(angle.cos(), angle.sin(), 0.0),
        spacing: 2.0 * size / options.highlight_lines.max(1) as f64,
    };
    let mut segments = Vec::new();
    for (_, f, _) in &faces {
        let values = shade_face(*f, &mode, N, N);
        let (u, v) = (f.surface.domain_u(), f.surface.domain_v());
        let at = |d: (f64, f64), k: usize| d.0 + (d.1 - d.0) * k as f64 / (N - 1) as f64;
        let grid: Vec<Option<(f64, DVec3)>> = values
            .iter()
            .enumerate()
            .map(|(k, value)| {
                Some((
                    value.as_ref()?.stripe,
                    f.eval(DVec2::new(at(u, k / N), at(v, k % N))).point,
                ))
            })
            .collect();
        let corner = |i: usize, j: usize| grid[i * N + j];
        for i in 0..N - 1 {
            for j in 0..N - 1 {
                let (Some(a), Some(b), Some(c), Some(d)) = (
                    corner(i, j),
                    corner(i + 1, j),
                    corner(i + 1, j + 1),
                    corner(i, j + 1),
                ) else {
                    continue;
                };
                for t in [[a, b, c], [a, c, d]] {
                    let min = t.iter().map(|p| p.0).fold(f64::INFINITY, f64::min);
                    let max = t.iter().map(|p| p.0).fold(f64::NEG_INFINITY, f64::max);
                    // Close to the horizon the lines crowd together beyond what can be drawn.
                    if max - min > 4.0 {
                        continue;
                    }
                    for level in min.ceil() as i64..=max.floor() as i64 {
                        let cut: Vec<DVec3> = (0..3)
                            .filter_map(|k| crossings(t[k], t[(k + 1) % 3], level as f64))
                            .collect();
                        if let [p, q] = cut[..] {
                            segments.push([p, q]);
                        }
                    }
                }
            }
        }
    }
    if segments.is_empty() {
        return Err(
            "No highlight line falls on these surfaces: use more lines or turn them".into(),
        );
    }
    out.row(
        format!(
            "{} surface(s), lines at {:.0}°",
            faces.len(),
            options.highlight_deg
        ),
        None,
    );
    out.row(
        "Smooth joins: unbroken lines (G1), without kinks (G2)".into(),
        None,
    );
    out.line(segments, LIGHT, 2.0, true);
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn highlight_lines_lie_where_the_normal_meets_a_light_line() {
        let mut doc = StudioDoc::new();
        doc.load_preset("surface_tools").unwrap();
        let panel = doc.bodies.iter().find(|b| b.name == "Panel A").unwrap();
        let o = EvaluateOptions {
            highlight_lines: 40,
            ..Default::default()
        };
        let e = evaluate(
            &doc,
            &[panel.id],
            Measurement::Highlight,
            &o,
            LengthUnit::default(),
        )
        .unwrap();
        let s = &panel.kind.faces()[0].surface;
        let b = s.bounding_box();
        let (centre, size) = ((b.min() + b.max()) * 0.5, (b.max() - b.min()).length());
        let spacing = 2.0 * size / 40.0;
        let segments = &e.lines[0].segments;
        assert!(segments.len() > 100);
        for p in segments.iter().step_by(segments.len() / 40).map(|s| s[0]) {
            let (u, v, _, _) = s.closest_point(p);
            let at = s.evaluate(u, v);
            let n = at.normal().unwrap();
            let t = (centre.z + size - at.point.z) / n.z;
            let across = (at.point.y + n.y * t - centre.y) / spacing;
            assert!((across - across.round()).abs() < 0.03, "{across}");
        }
    }
}
