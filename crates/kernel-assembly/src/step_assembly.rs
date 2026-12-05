use std::collections::HashMap;

use kernel_geom::Axis3;
use kernel_io::{StepImportError, StepWriter};
use kernel_math::DVec3;

use crate::solver::Assembly;
use crate::transform::RigidTransform;

/// Imported assembly occurrence parsed from ISO 10303-21 `NEXT_ASSEMBLY_USAGE_OCCURRENCE`.
#[derive(Debug, Clone)]
pub struct ImportedOccurrence {
    pub instance_name: String,
    pub part_name: String,
    pub transform: RigidTransform,
}

/// Parsed STEP AP242 multi-part assembly structure.
#[derive(Debug, Clone)]
pub struct ImportedStepAssembly {
    pub assembly_name: String,
    pub occurrences: Vec<ImportedOccurrence>,
}

/// Exports a multi-part `Assembly` to ISO 10303-21 STEP AP242 with full product structure:
/// - Root assembly `PRODUCT` & `PRODUCT_DEFINITION`
/// - Per-part `PRODUCT` & `ADVANCED_BREP_SHAPE_REPRESENTATION` (`MANIFOLD_SOLID_BREP`)
/// - Per-instance `NEXT_ASSEMBLY_USAGE_OCCURRENCE`, `ITEM_DEFINED_TRANSFORMATION`,
///   `AXIS2_PLACEMENT_3D` world placement, and `CONTEXT_DEPENDENT_SHAPE_REPRESENTATION`!
pub fn export_assembly_step(asm: &Assembly) -> String {
    let mut w = StepWriter::new();
    let app_ctx = w.emit("APPLICATION_CONTEXT('automotive_design')");
    let prod_ctx = w.emit(&format!("PRODUCT_CONTEXT('', #{app_ctx}, 'mechanical')"));
    let pdef_ctx = w.emit(&format!(
        "PRODUCT_DEFINITION_CONTEXT('part definition', #{app_ctx}, 'design')"
    ));

    let len_u = w.emit("( LENGTH_UNIT() NAMED_UNIT(*) SI_UNIT(.MILLI.,.METRE.) )");
    let ang_u = w.emit("( NAMED_UNIT(*) PLANE_ANGLE_UNIT() SI_UNIT($,.RADIAN.) )");
    let sol_u = w.emit("( NAMED_UNIT(*) SOLID_ANGLE_UNIT() SI_UNIT($,.STERADIAN.) )");
    let unc = w.emit(&format!(
        "UNCERTAINTY_MEASURE_WITH_UNIT(LENGTH_MEASURE(1.0E-06), #{len_u}, 'distance_accuracy_value', 'Aether Kernel')"
    ));
    let geom_ctx = w.emit(&format!(
        "( GEOMETRIC_REPRESENTATION_CONTEXT(3) GLOBAL_UNCERTAINTY_ASSIGNED_CONTEXT((#{unc})) GLOBAL_UNIT_ASSIGNED_CONTEXT((#{len_u}, #{ang_u}, #{sol_u})) REPRESENTATION_CONTEXT('{}', '3D') )",
        asm.name
    ));

    // Root assembly product & definition
    let asm_prod = w.emit(&format!(
        "PRODUCT('{}', '{}', 'Aether Assembly', (#{prod_ctx}))",
        asm.name, asm.name
    ));
    let asm_pdf = w.emit(&format!("PRODUCT_DEFINITION_FORMATION('', '', #{asm_prod})"));
    let asm_pd = w.emit(&format!(
        "PRODUCT_DEFINITION('design', '', #{asm_pdf}, #{pdef_ctx})"
    ));
    let asm_pds = w.emit(&format!("PRODUCT_DEFINITION_SHAPE('', '', #{asm_pd})"));

    let orig_zero = w.emit_cartesian_point("origin", DVec3::ZERO);
    let dir_z = w.emit_direction("z", DVec3::Z);
    let dir_x = w.emit_direction("x", DVec3::X);
    let root_axis = w.emit(&format!(
        "AXIS2_PLACEMENT_3D('root_frame', #{orig_zero}, #{dir_z}, #{dir_x})"
    ));
    let asm_sr = w.emit(&format!(
        "SHAPE_REPRESENTATION('{}', (#{root_axis}), #{geom_ctx})",
        asm.name
    ));
    w.emit(&format!("SHAPE_DEFINITION_REPRESENTATION(#{asm_pds}, #{asm_sr})"));

    // Emit each reusable PartDefinition as its own PRODUCT + ADVANCED_BREP_SHAPE_REPRESENTATION
    let mut part_pds = Vec::with_capacity(asm.parts.len());
    let mut part_srs = Vec::with_capacity(asm.parts.len());
    let mut part_local_axes = Vec::with_capacity(asm.parts.len());

    for (pi, part) in asm.parts.iter().enumerate() {
        let p_prod = w.emit(&format!(
            "PRODUCT('{}', '{}', 'Part {pi}', (#{prod_ctx}))",
            part.name, part.name
        ));
        let p_pdf = w.emit(&format!("PRODUCT_DEFINITION_FORMATION('', '', #{p_prod})"));
        let p_pd = w.emit(&format!(
            "PRODUCT_DEFINITION('design', '', #{p_pdf}, #{pdef_ctx})"
        ));
        let p_pds = w.emit(&format!("PRODUCT_DEFINITION_SHAPE('', '', #{p_pd})"));
        let p_ax = w.emit(&format!(
            "AXIS2_PLACEMENT_3D('local_{pi}', #{orig_zero}, #{dir_z}, #{dir_x})"
        ));

        // Emit closed shell faces for this part's BRep solid
        let mut af_ids = Vec::new();
        if let Some(solid) = part.brep.solids.get(part.solid) {
            for (fi, &fid) in solid.faces.iter().enumerate() {
                let Some(face) = part.brep.faces.get(fid) else {
                    continue;
                };
                let pts: Vec<DVec3> = face
                    .vertices
                    .iter()
                    .filter_map(|&vid| part.brep.vertices.get(vid).map(|v| v.point))
                    .collect();
                if pts.len() < 3 {
                    continue;
                }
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
                    let cp = w.emit_cartesian_point("", a);
                    let dr = w.emit_direction("", d / len);
                    let vec_id = w.emit(&format!("VECTOR('', #{dr}, {len:.12E})"));
                    let ln = w.emit(&format!("LINE('', #{cp}, #{vec_id})"));
                    let ec = w.emit(&format!(
                        "EDGE_CURVE('', #{}, #{}, #{ln}, .T.)",
                        vp_ids[k],
                        vp_ids[(k + 1) % pts.len()]
                    ));
                    oe_ids.push(w.emit(&format!("ORIENTED_EDGE('', *, *, #{ec}, .T.)")));
                }
                let oe_refs: Vec<String> = oe_ids.iter().map(|id| format!("#{id}")).collect();
                let lp = w.emit(&format!("EDGE_LOOP('', ({}))", oe_refs.join(", ")));
                let bound = w.emit(&format!("FACE_OUTER_BOUND('', #{lp}, .T.)"));

                let p0 = w.emit_cartesian_point("", pts[0]);
                let n_dir = w.emit_direction("", face.normal);
                let ref_x = (pts[1] - pts[0]).normalize();
                let x_dir = w.emit_direction("", ref_x);
                let pax = w.emit(&format!("AXIS2_PLACEMENT_3D('', #{p0}, #{n_dir}, #{x_dir})"));
                let pln = w.emit(&format!("PLANE('', #{pax})"));
                af_ids.push(w.emit(&format!(
                    "ADVANCED_FACE('p{pi}_f{fi}', (#{bound}), #{pln}, .T.)"
                )));
            }
        }
        let af_refs: Vec<String> = af_ids.iter().map(|id| format!("#{id}")).collect();
        let shell = w.emit(&format!("CLOSED_SHELL('', ({}))", af_refs.join(", ")));
        let msb = w.emit(&format!("MANIFOLD_SOLID_BREP('{}', #{shell})", part.name));
        let sr = w.emit(&format!(
            "ADVANCED_BREP_SHAPE_REPRESENTATION('{}', (#{msb}, #{p_ax}), #{geom_ctx})",
            part.name
        ));
        w.emit(&format!("SHAPE_DEFINITION_REPRESENTATION(#{p_pds}, #{sr})"));

        part_pds.push(p_pd);
        part_srs.push(sr);
        part_local_axes.push(p_ax);
    }

    // Emit NEXT_ASSEMBLY_USAGE_OCCURRENCE + ITEM_DEFINED_TRANSFORMATION for every instance!
    for (ii, inst) in asm.instances.iter().enumerate() {
        let pi = inst.part.0;
        let ax = inst.transform.to_axis3();
        let pt_id = w.emit_cartesian_point(&inst.name, ax.origin);
        let z_id = w.emit_direction("", ax.z_axis);
        let x_id = w.emit_direction("", ax.x_axis);
        let inst_ax = w.emit(&format!(
            "AXIS2_PLACEMENT_3D('{}', #{pt_id}, #{z_id}, #{x_id})",
            inst.name
        ));
        let nauo = w.emit(&format!(
            "NEXT_ASSEMBLY_USAGE_OCCURRENCE('occ_{ii}', '{}', '', #{asm_pd}, #{}, $)",
            inst.name, part_pds[pi]
        ));
        let nauo_pds = w.emit(&format!("PRODUCT_DEFINITION_SHAPE('', '', #{nauo})"));
        let xform = w.emit(&format!(
            "ITEM_DEFINED_TRANSFORMATION('{}', '', #{}, #{inst_ax})",
            inst.name, part_local_axes[pi]
        ));
        let rr = w.emit(&format!(
            "( REPRESENTATION_RELATIONSHIP('', '', #{}, #{asm_sr}) REPRESENTATION_RELATIONSHIP_WITH_TRANSFORMATION(#{xform}) SHAPE_REPRESENTATION_RELATIONSHIP() )",
            part_srs[pi]
        ));
        w.emit(&format!(
            "CONTEXT_DEPENDENT_SHAPE_REPRESENTATION(#{rr}, #{nauo_pds})"
        ));
    }

    w.finish(&asm.name)
}

/// Parses ISO 10303-21 STEP AP242 assembly occurrences (`NEXT_ASSEMBLY_USAGE_OCCURRENCE`,
/// `ITEM_DEFINED_TRANSFORMATION`, `AXIS2_PLACEMENT_3D`) back into structured `ImportedStepAssembly`.
pub fn import_assembly_step(step_text: &str) -> Result<ImportedStepAssembly, StepImportError> {
    let data_pos = step_text
        .find("DATA;")
        .ok_or(StepImportError::MissingDataSection)?;
    let data = &step_text[data_pos + "DATA;".len()..];

    // Collect raw `#id = BODY;` records
    let mut raw: HashMap<usize, String> = HashMap::new();
    for stmt in data.split(';') {
        let s = stmt.trim();
        if s.starts_with("ENDSEC") {
            break;
        }
        if let Some(rest) = s.strip_prefix('#')
            && let Some((id_s, body)) = rest.split_once('=')
            && let Ok(id) = id_s.trim().parse::<usize>()
        {
            raw.insert(id, body.trim().to_string());
        }
    }

    let extract_str = |s: &str, idx: usize| -> Option<String> {
        let mut count = 0usize;
        let bytes = s.as_bytes();
        let mut i = 0;
        while i < bytes.len() {
            if bytes[i] == b'\'' {
                i += 1;
                let start = i;
                while i < bytes.len() && bytes[i] != b'\'' {
                    i += 1;
                }
                if count == idx {
                    return Some(s[start..i].to_string());
                }
                count += 1;
            }
            i += 1;
        }
        None
    };

    let extract_refs = |s: &str| -> Vec<usize> {
        let mut refs = Vec::new();
        let bytes = s.as_bytes();
        let mut i = 0;
        while i < bytes.len() {
            if bytes[i] == b'#' {
                i += 1;
                let start = i;
                while i < bytes.len() && bytes[i].is_ascii_digit() {
                    i += 1;
                }
                if start < i
                    && let Ok(v) = s[start..i].parse::<usize>()
                {
                    refs.push(v);
                }
            } else {
                i += 1;
            }
        }
        refs
    };

    let extract_vec3 = |id: usize| -> Option<DVec3> {
        let body = raw.get(&id)?;
        let open = body.rfind('(')?;
        let close = body[open..].find(')')? + open;
        let nums: Vec<f64> = body[(open + 1)..close]
            .split(',')
            .filter_map(|t| t.trim().parse::<f64>().ok())
            .collect();
        if nums.len() >= 3 {
            Some(DVec3::new(nums[0], nums[1], nums[2]))
        } else {
            None
        }
    };

    let resolve_axis3 = |id: usize| -> Option<Axis3> {
        let body = raw.get(&id)?;
        if !body.starts_with("AXIS2_PLACEMENT_3D") {
            return None;
        }
        let refs = extract_refs(body);
        let origin = extract_vec3(*refs.first()?)?;
        let z = extract_vec3(*refs.get(1)?)?.normalize();
        let x_raw = extract_vec3(*refs.get(2)?)?;
        let x = (x_raw - z * x_raw.dot(z)).normalize();
        let y = z.cross(x).normalize();
        Some(Axis3 {
            origin,
            x_axis: x,
            y_axis: y,
            z_axis: z,
        })
    };

    // Map PRODUCT_DEFINITION id -> PRODUCT name
    let mut pd_to_name: HashMap<usize, String> = HashMap::new();
    for (&id, body) in &raw {
        if body.starts_with("PRODUCT_DEFINITION(") {
            let refs = extract_refs(body);
            if let Some(&pdf_id) = refs.first()
                && let Some(pdf_body) = raw.get(&pdf_id)
                && let Some(&prod_id) = extract_refs(pdf_body).first()
                && let Some(prod_body) = raw.get(&prod_id)
                && let Some(name) = extract_str(prod_body, 0)
            {
                pd_to_name.insert(id, name);
            }
        }
    }

    // Map NAUO id -> transform from CONTEXT_DEPENDENT_SHAPE_REPRESENTATION -> ITEM_DEFINED_TRANSFORMATION
    let mut nauo_to_transform: HashMap<usize, RigidTransform> = HashMap::new();
    for body in raw.values() {
        if body.starts_with("CONTEXT_DEPENDENT_SHAPE_REPRESENTATION") {
            let refs = extract_refs(body);
            if refs.len() >= 2
                && let Some(rr_body) = raw.get(&refs[0])
                && let Some(pds_body) = raw.get(&refs[1])
            {
                let pds_refs = extract_refs(pds_body);
                let nauo_id = pds_refs.first().copied();
                // Extract ITEM_DEFINED_TRANSFORMATION ref from complex RR entity
                let xform_id = rr_body
                    .find("REPRESENTATION_RELATIONSHIP_WITH_TRANSFORMATION")
                    .and_then(|pos| extract_refs(&rr_body[pos..]).first().copied());
                if let (Some(nid), Some(xid)) = (nauo_id, xform_id)
                    && let Some(xbody) = raw.get(&xid)
                {
                    let xrefs = extract_refs(xbody);
                    if xrefs.len() >= 2
                        && let (Some(ax_from), Some(ax_to)) =
                            (resolve_axis3(xrefs[0]), resolve_axis3(xrefs[1]))
                    {
                        let t_from = RigidTransform::from_axis3(ax_from);
                        let t_to = RigidTransform::from_axis3(ax_to);
                        nauo_to_transform.insert(nid, t_to.compose(&t_from.inverse()));
                    }
                }
            }
        }
    }

    let mut assembly_name = String::new();
    let mut occurrences = Vec::new();
    let mut sorted_ids: Vec<usize> = raw.keys().copied().collect();
    sorted_ids.sort_unstable();

    for id in sorted_ids {
        let body = &raw[&id];
        if body.starts_with("NEXT_ASSEMBLY_USAGE_OCCURRENCE") {
            let inst_name = extract_str(body, 1)
                .or_else(|| extract_str(body, 0))
                .unwrap_or_else(|| format!("occ_{id}"));
            let refs = extract_refs(body);
            if refs.len() >= 2 {
                if assembly_name.is_empty()
                    && let Some(aname) = pd_to_name.get(&refs[0])
                {
                    assembly_name = aname.clone();
                }
                let part_name = pd_to_name
                    .get(&refs[1])
                    .cloned()
                    .unwrap_or_else(|| "unknown_part".into());
                let transform = nauo_to_transform
                    .get(&id)
                    .copied()
                    .unwrap_or(RigidTransform::IDENTITY);
                occurrences.push(ImportedOccurrence {
                    instance_name: inst_name,
                    part_name,
                    transform,
                });
            }
        }
    }

    Ok(ImportedStepAssembly {
        assembly_name,
        occurrences,
    })
}
