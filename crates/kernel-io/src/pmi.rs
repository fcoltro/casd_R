use std::collections::HashMap;

use kernel_brep::{BRep, SolidId, SurfaceGeom, TrimmedBRep, TrimmedSolid};

use crate::step_ap242::{StepWriter, emit_trimmed_advanced_faces};

/// Normalized RGB color (`[0.0, 1.0]`) for ISO 10303-46 STEP visual presentation (`COLOUR_RGB`).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct StepColorRgb {
    pub r: f64,
    pub g: f64,
    pub b: f64,
}

impl StepColorRgb {
    pub const fn new(r: f64, g: f64, b: f64) -> Self {
        Self { r, g, b }
    }
}

/// Named CAD layer + RGB visual presentation style attached to a subset of face indices.
#[derive(Debug, Clone, PartialEq)]
pub struct StepLayerStyle {
    pub layer_name: String,
    pub color: StepColorRgb,
    pub face_indices: Vec<usize>,
}

/// ISO 1101 / ASME Y14.5 Geometric Dimensioning & Tolerancing (GD&T) characteristic type.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum GdtKind {
    Flatness,
    Cylindricity,
    Concentricity,
    Perpendicularity,
    Parallelism,
    Position,
    ProfileSurface,
}

impl GdtKind {
    fn step_entity_name(self) -> &'static str {
        match self {
            Self::Flatness => "FLATNESS_TOLERANCE",
            Self::Cylindricity => "CYLINDRICITY_TOLERANCE",
            Self::Concentricity => "CONCENTRICITY_TOLERANCE",
            Self::Perpendicularity => "PERPENDICULARITY_TOLERANCE",
            Self::Parallelism => "PARALLELISM_TOLERANCE",
            Self::Position => "POSITION_TOLERANCE",
            Self::ProfileSurface => "SURFACE_PROFILE_TOLERANCE",
        }
    }

    fn from_step_entity_name(name: &str) -> Option<Self> {
        match name {
            "FLATNESS_TOLERANCE" => Some(Self::Flatness),
            "CYLINDRICITY_TOLERANCE" => Some(Self::Cylindricity),
            "CONCENTRICITY_TOLERANCE" => Some(Self::Concentricity),
            "PERPENDICULARITY_TOLERANCE" => Some(Self::Perpendicularity),
            "PARALLELISM_TOLERANCE" => Some(Self::Parallelism),
            "POSITION_TOLERANCE" => Some(Self::Position),
            "SURFACE_PROFILE_TOLERANCE" => Some(Self::ProfileSurface),
            _ => None,
        }
    }
}

/// ISO 10303-47 GD&T Datum feature attached to a specific face index (e.g., Datum `A`, `B`, `C`).
#[derive(Debug, Clone, PartialEq)]
pub struct StepDatum {
    pub label: String,
    pub face_index: usize,
}

/// ISO 10303-47 GD&T Geometric Tolerance callout targeting a face index with optional datum references.
#[derive(Debug, Clone, PartialEq)]
pub struct StepGeometricTolerance {
    pub name: String,
    pub kind: GdtKind,
    pub tolerance_value: f64,
    pub target_face_index: usize,
    pub datum_refs: Vec<String>,
}

/// Complete Product Manufacturing Information (PMI), layer assignment, and RGB color styling
/// payload for ISO 10303-21 STEP AP242 export and round-trip extraction.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct StepPmiData {
    pub layers: Vec<StepLayerStyle>,
    pub datums: Vec<StepDatum>,
    pub tolerances: Vec<StepGeometricTolerance>,
}

/// Emits 2D parametric `PCURVE` (`B_SPLINE_CURVE_WITH_KNOTS` inside `DEFINITIONAL_REPRESENTATION`)
/// entities for every curved `TrimmedFace`'s outer and inner trim loops (ISO 10303-42 dual 3D+2D).
fn emit_curved_pcurves(w: &mut StepWriter, tbrep: &TrimmedBRep, solid: &TrimmedSolid) {
    for (f_idx, &fid) in solid.faces.iter().enumerate() {
        let Some(face) = tbrep.faces.get(fid) else {
            continue;
        };
        if matches!(face.surface, SurfaceGeom::Plane(_)) {
            continue;
        }
        let mut loops = vec![face.outer_loop];
        loops.extend_from_slice(&face.inner_loops);
        let p_ctx = w.emit("GEOMETRIC_REPRESENTATION_CONTEXT(2)");
        for (l_idx, lid) in loops.into_iter().enumerate() {
            let mut uv = tbrep.loop_uv_polygon(lid);
            if uv.len() < 3 {
                continue;
            }
            uv.push(uv[0]);
            let m = uv.len();
            let mut cp_ids = Vec::with_capacity(m);
            for pt in &uv {
                cp_ids.push(w.emit(&format!(
                    "CARTESIAN_POINT('', ({:.12E}, {:.12E}))",
                    pt.x, pt.y
                )));
            }
            let cp_refs: Vec<String> = cp_ids.iter().map(|id| format!("#{id}")).collect();
            let mut mults = Vec::with_capacity(m);
            let mut knots = Vec::with_capacity(m);
            for i in 0..m {
                mults.push(if i == 0 || i + 1 == m { "2" } else { "1" }.to_string());
                knots.push(format!("{:.12E}", (i as f64) / ((m - 1) as f64)));
            }
            let curve_id = w.emit(&format!(
                "B_SPLINE_CURVE_WITH_KNOTS('pcurve_f{f_idx}_l{l_idx}', 1, ({}), .UNSPECIFIED., .T., .F., ({}), ({}), .UNSPECIFIED.)",
                cp_refs.join(", "),
                mults.join(", "),
                knots.join(", ")
            ));
            let rep_id = w.emit(&format!(
                "DEFINITIONAL_REPRESENTATION('pcurve_rep_f{f_idx}_l{l_idx}', (#{curve_id}), #{p_ctx})"
            ));
            w.emit(&format!(
                "PCURVE('pcurve_f{f_idx}_l{l_idx}', #{rep_id}, #{rep_id})"
            ));
        }
    }
}

/// Emits ISO 10303-46 visual styles/layers and ISO 10303-47 GD&T datums & tolerances targeting
/// `face_step_ids` (0-based index -> `#step_id` of each emitted `ADVANCED_FACE`).
fn emit_pmi_entities(
    w: &mut StepWriter,
    pds_id: usize,
    face_step_ids: &[usize],
    pmi: &StepPmiData,
) {
    // 1. Visual Colors (`COLOUR_RGB` -> `STYLED_ITEM`) & CAD Layers (`PRESENTATION_LAYER_ASSIGNMENT`)
    for layer in &pmi.layers {
        let valid_refs: Vec<String> = layer
            .face_indices
            .iter()
            .filter_map(|&idx| face_step_ids.get(idx).map(|id| format!("#{id}")))
            .collect();
        if valid_refs.is_empty() {
            continue;
        }
        let col_id = w.emit(&format!(
            "COLOUR_RGB('{}', {:.6E}, {:.6E}, {:.6E})",
            layer.layer_name, layer.color.r, layer.color.g, layer.color.b
        ));
        let fill_col = w.emit(&format!("FILL_AREA_STYLE_COLOUR('', #{col_id})"));
        let fill_style = w.emit(&format!("FILL_AREA_STYLE('', (#{fill_col}))"));
        let surf_fill = w.emit(&format!("SURFACE_STYLE_FILL_AREA(#{fill_style})"));
        let side_style = w.emit(&format!("SURFACE_SIDE_STYLE('', (#{surf_fill}))"));
        let usage = w.emit(&format!("SURFACE_STYLE_USAGE(.BOTH., #{side_style})"));
        let psa = w.emit(&format!("PRESENTATION_STYLE_ASSIGNMENT((#{usage}))"));

        for &idx in &layer.face_indices {
            if let Some(&af_id) = face_step_ids.get(idx) {
                w.emit(&format!("STYLED_ITEM('{}', (#{psa}), #{af_id})", layer.layer_name));
            }
        }
        w.emit(&format!(
            "PRESENTATION_LAYER_ASSIGNMENT('{}', '', ({}))",
            layer.layer_name,
            valid_refs.join(", ")
        ));
    }

    // 2. GD&T Datums (`DATUM` + `DATUM_FEATURE` + `SHAPE_ASPECT`)
    let mut datum_ids: HashMap<String, usize> = HashMap::new();
    for datum in &pmi.datums {
        let Some(&af_id) = face_step_ids.get(datum.face_index) else {
            continue;
        };
        let df_id = w.emit(&format!(
            "DATUM_FEATURE('{}', 'face_{}', #{af_id}, .T.)",
            datum.label, datum.face_index
        ));
        let d_id = w.emit(&format!(
            "DATUM('{}', '', #{pds_id}, .F., '{}')",
            datum.label, datum.label
        ));
        w.emit(&format!("SHAPE_ASPECT_RELATIONSHIP('datum_link', '', #{df_id}, #{d_id})"));
        datum_ids.insert(datum.label.clone(), d_id);
    }

    // 3. GD&T Geometric Tolerances (`*_TOLERANCE` + `LENGTH_MEASURE_WITH_UNIT`)
    if !pmi.tolerances.is_empty() {
        let mm_unit = w.emit("(LENGTH_UNIT() NAMED_UNIT(*) SI_UNIT(.MILLI., .METRE.))");
        for tol in &pmi.tolerances {
            let Some(&af_id) = face_step_ids.get(tol.target_face_index) else {
                continue;
            };
            let mag = w.emit(&format!(
                "LENGTH_MEASURE_WITH_UNIT(LENGTH_MEASURE({:.12E}), #{mm_unit})",
                tol.tolerance_value
            ));
            let d_refs: Vec<String> = tol
                .datum_refs
                .iter()
                .filter_map(|lbl| datum_ids.get(lbl).map(|id| format!("#{id}")))
                .collect();
            let etype = tol.kind.step_entity_name();
            if d_refs.is_empty() {
                w.emit(&format!(
                    "{etype}('{}', '', #{mag}, #{af_id})",
                    tol.name
                ));
            } else {
                w.emit(&format!(
                    "{etype}('{}', '', #{mag}, #{af_id}, ({}))",
                    tol.name,
                    d_refs.join(", ")
                ));
            }
        }
    }
}

/// Exports a hybrid analytic/NURBS [`TrimmedSolid`] to ISO 10303-21 STEP AP242 with full
/// 2D curved `PCURVE`s, RGB face/layer styles (`COLOUR_RGB`, `PRESENTATION_LAYER_ASSIGNMENT`),
/// and GD&T PMI (`DATUM`, `DATUM_FEATURE`, and `*_TOLERANCE` entities).
pub fn export_trimmed_solid_step_with_pmi(
    model_name: &str,
    tbrep: &TrimmedBRep,
    solid: &TrimmedSolid,
    pmi: &StepPmiData,
) -> String {
    let mut w = StepWriter::new();
    let (pds, geom_ctx) = w.emit_ap242_product_context(model_name);

    let af_ids = emit_trimmed_advanced_faces(&mut w, tbrep, &solid.faces);
    emit_curved_pcurves(&mut w, tbrep, solid);

    let af_refs: Vec<String> = af_ids.iter().map(|id| format!("#{id}")).collect();
    let shell_id = w.emit(&format!("CLOSED_SHELL('', ({}))", af_refs.join(", ")));
    let msb_id = w.emit(&format!("MANIFOLD_SOLID_BREP('{model_name}', #{shell_id})"));
    let shape_rep = w.emit(&format!(
        "ADVANCED_BREP_SHAPE_REPRESENTATION('{model_name}', (#{msb_id}), #{geom_ctx})"
    ));
    w.emit(&format!(
        "SHAPE_DEFINITION_REPRESENTATION(#{pds}, #{shape_rep})"
    ));
    emit_pmi_entities(&mut w, pds, &af_ids, pmi);
    w.finish(model_name)
}

/// Exports a closed polyhedral [`BRep`] solid to ISO 10303-21 STEP AP242 together with
/// ISO 10303-46 RGB layer/color presentation styles and ISO 10303-47 GD&T PMI annotations.
pub fn export_brep_solid_step_with_pmi(
    model_name: &str,
    brep: &BRep,
    solid_id: SolidId,
    pmi: &StepPmiData,
) -> String {
    let mut w = StepWriter::new();
    let (pds, geom_ctx) = w.emit_ap242_product_context(model_name);

    let mut af_ids = Vec::new();
    if let Some(solid) = brep.solids.get(solid_id) {
        for (f_idx, &fid) in solid.faces.iter().enumerate() {
            let Some(face) = brep.faces.get(fid) else {
                continue;
            };
            let pts: Vec<_> = face
                .vertices
                .iter()
                .filter_map(|&vid| brep.vertices.get(vid).map(|v| v.point))
                .collect();
            if pts.len() < 3 {
                continue;
            }
            let n = face.normal.normalize();
            let orig_id = w.emit_cartesian_point("", pts[0]);
            let dir_z = w.emit_direction("", n);
            let x_ax = (pts[1] - pts[0]).normalize();
            let dir_x = w.emit_direction("", x_ax);
            let ax_id = w.emit(&format!("AXIS2_PLACEMENT_3D('', #{orig_id}, #{dir_z}, #{dir_x})"));
            let plane_id = w.emit(&format!("PLANE('face_{f_idx}', #{ax_id})"));

            let vp_ids: Vec<usize> = pts
                .iter()
                .map(|&p| {
                    let cp = w.emit_cartesian_point("", p);
                    w.emit(&format!("VERTEX_POINT('', #{cp})"))
                })
                .collect();
            let mut oe_ids = Vec::with_capacity(pts.len());
            for k in 0..pts.len() {
                let a = pts[k];
                let b = pts[(k + 1) % pts.len()];
                let d = b - a;
                let len = d.length().max(1e-12);
                let p_id = w.emit_cartesian_point("", a);
                let d_id = w.emit_direction("", d / len);
                let v_id = w.emit(&format!("VECTOR('', #{d_id}, {len:.12E})"));
                let line_id = w.emit(&format!("LINE('', #{p_id}, #{v_id})"));
                let ec_id = w.emit(&format!(
                    "EDGE_CURVE('', #{}, #{}, #{line_id}, .T.)",
                    vp_ids[k],
                    vp_ids[(k + 1) % pts.len()]
                ));
                oe_ids.push(w.emit(&format!("ORIENTED_EDGE('', *, *, #{ec_id}, .T.)")));
            }
            let oe_refs: Vec<String> = oe_ids.iter().map(|id| format!("#{id}")).collect();
            let loop_id = w.emit(&format!("EDGE_LOOP('', ({}))", oe_refs.join(", ")));
            let fb_id = w.emit(&format!("FACE_OUTER_BOUND('', #{loop_id}, .T.)"));
            let af_id = w.emit(&format!(
                "ADVANCED_FACE('face_{f_idx}', (#{fb_id}), #{plane_id}, .T.)"
            ));
            af_ids.push(af_id);
        }
    }

    let af_refs: Vec<String> = af_ids.iter().map(|id| format!("#{id}")).collect();
    let shell_id = w.emit(&format!("CLOSED_SHELL('', ({}))", af_refs.join(", ")));
    let msb_id = w.emit(&format!("MANIFOLD_SOLID_BREP('{model_name}', #{shell_id})"));
    let shape_rep = w.emit(&format!(
        "ADVANCED_BREP_SHAPE_REPRESENTATION('{model_name}', (#{msb_id}), #{geom_ctx})"
    ));
    w.emit(&format!(
        "SHAPE_DEFINITION_REPRESENTATION(#{pds}, #{shape_rep})"
    ));
    emit_pmi_entities(&mut w, pds, &af_ids, pmi);
    w.finish(model_name)
}

fn parse_quoted_strings(s: &str) -> Vec<String> {
    let mut out = Vec::new();
    let bytes = s.as_bytes();
    let mut i = 0;
    while i < bytes.len() {
        if bytes[i] == b'\'' {
            i += 1;
            let start = i;
            while i < bytes.len() && bytes[i] != b'\'' {
                i += 1;
            }
            out.push(s[start..i].to_string());
        }
        i += 1;
    }
    out
}

fn parse_refs(s: &str) -> Vec<usize> {
    let mut out = Vec::new();
    let bytes = s.as_bytes();
    let mut i = 0;
    while i < bytes.len() {
        if bytes[i] == b'#' {
            i += 1;
            let start = i;
            while i < bytes.len() && bytes[i].is_ascii_digit() {
                i += 1;
            }
            if let Ok(id) = s[start..i].parse::<usize>() {
                out.push(id);
            }
        } else {
            i += 1;
        }
    }
    out
}

/// Extracts all ISO 10303-46 layers/RGB colors and ISO 10303-47 GD&T datums & geometric tolerances
/// from a STEP AP242 Part 21 ASCII file, mapping `#ADVANCED_FACE` references back to 0-based face
/// indices for lossless round-trip verification.
pub fn extract_step_pmi(step_text: &str) -> StepPmiData {
    let mut face_id_to_idx: HashMap<usize, usize> = HashMap::new();
    let mut color_by_name: HashMap<String, StepColorRgb> = HashMap::new();
    let mut length_measures: HashMap<usize, f64> = HashMap::new();
    let mut datum_label_by_id: HashMap<usize, String> = HashMap::new();
    let mut raw_layers: Vec<(String, Vec<usize>)> = Vec::new();
    let mut datums: Vec<StepDatum> = Vec::new();
    let mut raw_tols: Vec<(GdtKind, String, Vec<usize>)> = Vec::new();

    for raw_line in step_text.lines() {
        let line = raw_line.trim();
        let Some(rest) = line.strip_prefix('#') else {
            continue;
        };
        let Some(eq_pos) = rest.find('=') else {
            continue;
        };
        let Ok(eid) = rest[..eq_pos].trim().parse::<usize>() else {
            continue;
        };
        let rhs = rest[eq_pos + 1..].trim().trim_end_matches(';');
        let Some(lparen) = rhs.find('(') else {
            continue;
        };
        let etype = rhs[..lparen].trim();
        let body = &rhs[lparen + 1..rhs.len().saturating_sub(1)];

        match etype {
            "ADVANCED_FACE" => {
                let idx = face_id_to_idx.len();
                face_id_to_idx.insert(eid, idx);
            }
            "COLOUR_RGB" => {
                let strs = parse_quoted_strings(body);
                if let Some(name) = strs.first() {
                    let nums: Vec<f64> = body
                        .split(',')
                        .skip(1)
                        .filter_map(|p| p.trim().parse::<f64>().ok())
                        .collect();
                    if nums.len() >= 3 {
                        color_by_name
                            .insert(name.clone(), StepColorRgb::new(nums[0], nums[1], nums[2]));
                    }
                }
            }
            "PRESENTATION_LAYER_ASSIGNMENT" => {
                let strs = parse_quoted_strings(body);
                if let Some(name) = strs.first() {
                    raw_layers.push((name.clone(), parse_refs(body)));
                }
            }
            "DATUM" => {
                let strs = parse_quoted_strings(body);
                if let Some(lbl) = strs.first() {
                    datum_label_by_id.insert(eid, lbl.clone());
                }
            }
            "DATUM_FEATURE" => {
                let strs = parse_quoted_strings(body);
                let refs = parse_refs(body);
                if let (Some(lbl), Some(&af_id)) = (strs.first(), refs.first())
                    && let Some(&f_idx) = face_id_to_idx.get(&af_id)
                {
                    datums.push(StepDatum {
                        label: lbl.clone(),
                        face_index: f_idx,
                    });
                }
            }
            "LENGTH_MEASURE_WITH_UNIT" => {
                if let Some(pos) = body.find("LENGTH_MEASURE(") {
                    let after = &body[pos + "LENGTH_MEASURE(".len()..];
                    if let Some(end) = after.find(')')
                        && let Ok(val) = after[..end].trim().parse::<f64>()
                    {
                        length_measures.insert(eid, val);
                    }
                }
            }
            other => {
                if let Some(kind) = GdtKind::from_step_entity_name(other) {
                    let strs = parse_quoted_strings(body);
                    let name = strs.first().cloned().unwrap_or_default();
                    raw_tols.push((kind, name, parse_refs(body)));
                }
            }
        }
    }

    let layers = raw_layers
        .into_iter()
        .map(|(name, refs)| {
            let color = color_by_name
                .get(&name)
                .copied()
                .unwrap_or(StepColorRgb::new(0.7, 0.7, 0.7));
            let face_indices: Vec<usize> = refs
                .iter()
                .filter_map(|id| face_id_to_idx.get(id).copied())
                .collect();
            StepLayerStyle {
                layer_name: name,
                color,
                face_indices,
            }
        })
        .collect();

    let tolerances = raw_tols
        .into_iter()
        .filter_map(|(kind, name, refs)| {
            let mag_id = *refs.first()?;
            let af_id = *refs.get(1)?;
            let tolerance_value = *length_measures.get(&mag_id)?;
            let target_face_index = *face_id_to_idx.get(&af_id)?;
            let datum_refs: Vec<String> = refs
                .iter()
                .skip(2)
                .filter_map(|id| datum_label_by_id.get(id).cloned())
                .collect();
            Some(StepGeometricTolerance {
                name,
                kind,
                tolerance_value,
                target_face_index,
                datum_refs,
            })
        })
        .collect();

    StepPmiData {
        layers,
        datums,
        tolerances,
    }
}

#[cfg(test)]
mod tests {
    use kernel_brep::{
        BooleanOp, FeatureId, TrimmedBRep, create_trimmed_box, create_trimmed_cylinder,
        curved_boolean_op,
    };
    use kernel_math::DVec3;
    use kernel_ssi::SsiConfig;

    use crate::step_reader::import_step_ap242;

    use super::*;

    #[test]
    fn step_ap242_pmi_layers_colors_pcurves_and_gdt_round_trip_losslessly() {
        let mut tbrep = TrimmedBRep::new();
        let bx = create_trimmed_box(
            &mut tbrep,
            DVec3::new(-2.0, -2.0, 0.0),
            DVec3::new(2.0, 2.0, 2.0),
            FeatureId(1),
        );
        let cyl = create_trimmed_cylinder(
            &mut tbrep,
            DVec3::new(0.0, 0.0, -1.0),
            0.9,
            4.0,
            FeatureId(2),
        );
        let drilled = curved_boolean_op(
            &mut tbrep,
            &bx,
            &cyl,
            BooleanOp::Difference,
            SsiConfig::default(),
            FeatureId(3),
        );
        let bore_idx = drilled.faces.len() - 1;

        let pmi = StepPmiData {
            layers: vec![
                StepLayerStyle {
                    layer_name: "MACHINED_BORE".into(),
                    color: StepColorRgb::new(0.15, 0.55, 0.95),
                    face_indices: vec![bore_idx],
                },
                StepLayerStyle {
                    layer_name: "BASE_DATUMS".into(),
                    color: StepColorRgb::new(0.85, 0.85, 0.88),
                    face_indices: vec![0, 1],
                },
            ],
            datums: vec![StepDatum {
                label: "A".into(),
                face_index: 0,
            }],
            tolerances: vec![
                StepGeometricTolerance {
                    name: "base_flatness".into(),
                    kind: GdtKind::Flatness,
                    tolerance_value: 0.01,
                    target_face_index: 0,
                    datum_refs: vec![],
                },
                StepGeometricTolerance {
                    name: "bore_perp_to_A".into(),
                    kind: GdtKind::Perpendicularity,
                    tolerance_value: 0.025,
                    target_face_index: bore_idx,
                    datum_refs: vec!["A".into()],
                },
            ],
        };

        let step = export_trimmed_solid_step_with_pmi("drilled_block_pmi", &tbrep, &drilled, &pmi);
        assert!(step.contains("PCURVE("));
        assert!(step.contains("COLOUR_RGB('MACHINED_BORE'"));
        assert!(step.contains("PERPENDICULARITY_TOLERANCE('bore_perp_to_A'"));

        // Standard STEP geometry importer STILL imports all faces cleanly!
        let geom = import_step_ap242(&step).expect("import geometry with PMI");
        assert_eq!(geom.cylinders.len(), 1);

        // PMI extractor recovers exact layers, RGB colors, datums, and GD&T tolerances!
        let parsed = extract_step_pmi(&step);
        assert_eq!(parsed, pmi);
    }
}
