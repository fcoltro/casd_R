//! The units of a file.

use std::collections::HashMap;

use crate::step::parse::{StepEntity, StepVal};

/// Unit conversion parameters detected from STEP `LENGTH_UNIT` / `PLANE_ANGLE_UNIT` entities.
#[derive(Debug, Clone)]
pub(crate) struct StepUnits {
    pub(crate) length_scale_to_mm: f64,
    pub(crate) unit_name: String,
    pub(crate) angle_to_rad: f64,
}

impl Default for StepUnits {
    fn default() -> Self {
        Self {
            length_scale_to_mm: 1.0,
            unit_name: "mm".to_string(),
            angle_to_rad: 1.0,
        }
    }
}

pub(crate) fn si_metre_scale_mm(prefix: Option<&str>) -> (f64, &'static str) {
    match prefix {
        Some("MILLI") => (1.0, "mm"),
        Some("CENTI") => (10.0, "cm"),
        Some("DECI") => (100.0, "dm"),
        Some("MICRO") => (0.001, "um"),
        Some("NANO") => (1e-6, "nm"),
        Some("KILO") => (1_000_000.0, "km"),
        _ => (1000.0, "m"),
    }
}

pub(crate) fn resolve_si_unit_mm(
    entities: &HashMap<usize, StepEntity>,
    id: usize,
) -> Option<(f64, &'static str)> {
    let ent = entities.get(&id)?;
    let args = ent.find_part("SI_UNIT")?;
    let unit_name = match args.get(1) {
        Some(StepVal::Enum(s)) => s.as_str(),
        _ => return None,
    };
    if unit_name != "METRE" {
        return None;
    }
    let prefix = match args.first() {
        Some(StepVal::Enum(s)) => Some(s.as_str()),
        _ => None,
    };
    Some(si_metre_scale_mm(prefix))
}

pub(crate) fn detect_step_units(
    entities: &HashMap<usize, StepEntity>,
    sorted_ids: &[usize],
) -> StepUnits {
    let mut units = StepUnits::default();
    let mut found_length = false;

    // 1. Check CONVERSION_BASED_UNIT first (e.g., INCH, FOOT, DEGREE)
    for &id in sorted_ids {
        let ent = &entities[&id];
        if let Some(cbu) = ent.find_part("CONVERSION_BASED_UNIT") {
            let name_up = cbu
                .first()
                .and_then(StepVal::as_str)
                .unwrap_or("")
                .to_ascii_uppercase();
            let measure_ref = cbu.get(1).and_then(StepVal::as_ref);
            let is_len_ent = ent.find_part("LENGTH_UNIT").is_some();
            let is_ang_ent = ent.find_part("PLANE_ANGLE_UNIT").is_some();

            if !found_length
                && (is_len_ent
                    || name_up.contains("INCH")
                    || name_up == "IN"
                    || name_up.contains("FOOT")
                    || name_up == "FT"
                    || name_up.contains("MIL"))
            {
                let mut resolved_scale: Option<f64> = None;
                if let Some(mref) = measure_ref
                    && let Some(lm) = entities
                        .get(&mref)
                        .and_then(|e| e.find_part("LENGTH_MEASURE_WITH_UNIT"))
                    && let Some(val) = lm.first().and_then(StepVal::as_f64)
                    && val > 0.0
                {
                    let base_mm = lm
                        .get(1)
                        .and_then(StepVal::as_ref)
                        .and_then(|u| resolve_si_unit_mm(entities, u))
                        .map_or(1.0, |(s, _)| s);
                    resolved_scale = Some(val * base_mm);
                }
                let (scale, label) = if let Some(s) = resolved_scale {
                    let lbl = if (s - 25.4).abs() < 1e-3 {
                        "in"
                    } else if (s - 304.8).abs() < 1e-2 {
                        "ft"
                    } else if (s - 10.0).abs() < 1e-3 {
                        "cm"
                    } else if (s - 1000.0).abs() < 1e-2 {
                        "m"
                    } else {
                        "custom"
                    };
                    (s, lbl)
                } else if name_up.contains("INCH") || name_up == "IN" {
                    (25.4, "in")
                } else if name_up.contains("FOOT") || name_up == "FT" {
                    (304.8, "ft")
                } else {
                    (1.0, "mm")
                };
                units.length_scale_to_mm = scale;
                units.unit_name = label.to_string();
                found_length = true;
            } else if is_ang_ent && name_up.contains("DEGREE") {
                units.angle_to_rad = std::f64::consts::PI / 180.0;
            }
        }
    }

    // 2. Otherwise inspect SI_UNIT(.MILLI.|.CENTI.|$ , .METRE.) on LENGTH_UNIT or standalone SI_UNIT
    if !found_length {
        for &id in sorted_ids {
            let ent = &entities[&id];
            if ent.find_part("LENGTH_UNIT").is_some()
                && let Some((scale, lbl)) = resolve_si_unit_mm(entities, id)
            {
                units.length_scale_to_mm = scale;
                units.unit_name = lbl.to_string();
                found_length = true;
                break;
            }
        }
    }
    if !found_length {
        for &id in sorted_ids {
            if let Some((scale, lbl)) = resolve_si_unit_mm(entities, id) {
                units.length_scale_to_mm = scale;
                units.unit_name = lbl.to_string();
                break;
            }
        }
    }

    units
}
