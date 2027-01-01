//! ISO 10303-21 (STEP Part 21) text: tokens, entity records, units and the basic geometry records
//! that every STEP reader needs.

use std::collections::HashMap;
use std::fmt;

use kernel_geom::{Axis3, NurbsSurface};
use kernel_math::DVec3;

/// Error returned while parsing or reconstructing an ISO 10303-21 STEP AP242 file.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum StepImportError {
    MissingDataSection,
    ParseError(String),
    InvalidGeometry(String),
}

impl fmt::Display for StepImportError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::MissingDataSection => write!(f, "STEP file missing DATA; ... ENDSEC; section"),
            Self::ParseError(msg) => write!(f, "STEP parse error: {msg}"),
            Self::InvalidGeometry(msg) => write!(f, "STEP geometry reconstruction error: {msg}"),
        }
    }
}

impl std::error::Error for StepImportError {}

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

/// Recursive STEP Part 21 argument value.
#[derive(Debug, Clone)]
pub(crate) enum StepVal {
    Ref(usize),
    Num(f64),
    Str(String),
    Enum(String),
    Wildcard,
    Unset,
    List(Vec<StepVal>),
}

impl StepVal {
    pub(crate) fn as_ref(&self) -> Option<usize> {
        match *self {
            Self::Ref(id) => Some(id),
            _ => None,
        }
    }

    pub(crate) fn as_f64(&self) -> Option<f64> {
        match *self {
            Self::Num(v) => Some(v),
            _ => None,
        }
    }

    pub(crate) fn as_usize(&self) -> Option<usize> {
        match *self {
            Self::Num(v) if v >= 0.0 => Some(v.round() as usize),
            _ => None,
        }
    }

    pub(crate) fn as_list(&self) -> Option<&[StepVal]> {
        match self {
            Self::List(l) => Some(l),
            _ => None,
        }
    }

    pub(crate) fn as_str(&self) -> Option<&str> {
        match self {
            Self::Str(s) => Some(s.as_str()),
            _ => None,
        }
    }

    pub(crate) fn as_bool(&self) -> Option<bool> {
        match self {
            Self::Enum(s) if s == "T" => Some(true),
            Self::Enum(s) if s == "F" => Some(false),
            _ => None,
        }
    }
}

/// Parsed STEP Part 21 entity (either simple `TYPE(args)` or complex `(TYPE1(args) TYPE2(args) ...)`).
#[derive(Debug, Clone)]
pub(crate) enum StepEntity {
    Simple {
        name: String,
        args: Vec<StepVal>,
    },
    Complex(Vec<(String, Vec<StepVal>)>),
}

impl StepEntity {
    pub(crate) fn find_part(&self, target: &str) -> Option<&[StepVal]> {
        match self {
            Self::Simple { name, args } if name == target => Some(args),
            Self::Complex(parts) => parts
                .iter()
                .find(|(n, _)| n == target)
                .map(|(_, a)| a.as_slice()),
            _ => None,
        }
    }

    /// Every `(name, arguments)` record of the entity.
    pub(crate) fn parts(&self) -> Vec<(&str, &[StepVal])> {
        match self {
            Self::Simple { name, args } => vec![(name, args)],
            Self::Complex(parts) => parts.iter().map(|(n, a)| (n.as_str(), a.as_slice())).collect(),
        }
    }

    /// Arguments of a shape representation of any kind (B-Rep, surface model, wireframe, plain).
    pub(crate) fn shape_representation(&self) -> Option<&[StepVal]> {
        let mut parts = self.parts().into_iter();
        parts.find(|(n, _)| n.ends_with("SHAPE_REPRESENTATION")).map(|(_, a)| a)
    }
}

/// Byte-slice cursor for ISO 10303-21 Part 21 lexing & recursive-descent parsing.
pub(crate) struct Parser<'a> {
    bytes: &'a [u8],
    pos: usize,
}

impl<'a> Parser<'a> {
    pub(crate) fn new(input: &'a str) -> Self {
        Self {
            bytes: input.as_bytes(),
            pos: 0,
        }
    }

    pub(crate) fn skip_ws_and_comments(&mut self) {
        while self.pos < self.bytes.len() {
            let b = self.bytes[self.pos];
            if b.is_ascii_whitespace() {
                self.pos += 1;
            } else if b == b'/' && self.pos + 1 < self.bytes.len() && self.bytes[self.pos + 1] == b'*' {
                self.pos += 2;
                while self.pos + 1 < self.bytes.len() {
                    if self.bytes[self.pos] == b'*' && self.bytes[self.pos + 1] == b'/' {
                        self.pos += 2;
                        break;
                    }
                    self.pos += 1;
                }
            } else {
                break;
            }
        }
    }

    pub(crate) fn peek(&mut self) -> Option<u8> {
        self.skip_ws_and_comments();
        self.bytes.get(self.pos).copied()
    }

    pub(crate) fn eat(&mut self, expected: u8) -> bool {
        if self.peek() == Some(expected) {
            self.pos += 1;
            true
        } else {
            false
        }
    }

    pub(crate) fn parse_ident(&mut self) -> Result<String, StepImportError> {
        self.skip_ws_and_comments();
        let start = self.pos;
        while self.pos < self.bytes.len() {
            let b = self.bytes[self.pos];
            if b.is_ascii_alphanumeric() || b == b'_' {
                self.pos += 1;
            } else {
                break;
            }
        }
        if self.pos == start {
            return Err(StepImportError::ParseError(format!(
                "expected identifier at byte {}",
                self.pos
            )));
        }
        Ok(std::str::from_utf8(&self.bytes[start..self.pos])
            .unwrap_or("")
            .to_ascii_uppercase())
    }

    pub(crate) fn parse_uint(&mut self) -> Result<usize, StepImportError> {
        self.skip_ws_and_comments();
        let start = self.pos;
        while self.pos < self.bytes.len() && self.bytes[self.pos].is_ascii_digit() {
            self.pos += 1;
        }
        if self.pos == start {
            return Err(StepImportError::ParseError(format!(
                "expected unsigned integer at byte {}",
                self.pos
            )));
        }
        let s = std::str::from_utf8(&self.bytes[start..self.pos]).unwrap_or("");
        s.parse::<usize>()
            .map_err(|_| StepImportError::ParseError(format!("invalid integer '{s}'")))
    }

    pub(crate) fn parse_val(&mut self) -> Result<StepVal, StepImportError> {
        let Some(b) = self.peek() else {
            return Err(StepImportError::ParseError("unexpected EOF in value".into()));
        };
        match b {
            b'#' => {
                self.pos += 1;
                Ok(StepVal::Ref(self.parse_uint()?))
            }
            b'\'' => {
                self.pos += 1;
                let mut out = String::new();
                while self.pos < self.bytes.len() {
                    let c = self.bytes[self.pos];
                    self.pos += 1;
                    if c == b'\'' {
                        if self.pos < self.bytes.len() && self.bytes[self.pos] == b'\'' {
                            out.push('\'');
                            self.pos += 1;
                        } else {
                            break;
                        }
                    } else {
                        out.push(c as char);
                    }
                }
                Ok(StepVal::Str(out))
            }
            b'.' if self
                .bytes
                .get(self.pos + 1)
                .is_some_and(u8::is_ascii_digit) =>
            {
                let start = self.pos;
                self.pos += 1;
                while self.pos < self.bytes.len() {
                    let ch = self.bytes[self.pos];
                    if ch.is_ascii_digit()
                        || ch == b'E'
                        || ch == b'e'
                        || ((ch == b'+' || ch == b'-')
                            && self.pos > start
                            && matches!(self.bytes[self.pos - 1], b'E' | b'e'))
                    {
                        self.pos += 1;
                    } else {
                        break;
                    }
                }
                let s = std::str::from_utf8(&self.bytes[start..self.pos]).unwrap_or("");
                let v = s
                    .parse::<f64>()
                    .map_err(|_| StepImportError::ParseError(format!("invalid number '{s}'")))?;
                Ok(StepVal::Num(v))
            }
            b'.' => {
                self.pos += 1;
                let start = self.pos;
                while self.pos < self.bytes.len() && self.bytes[self.pos] != b'.' {
                    self.pos += 1;
                }
                let s = std::str::from_utf8(&self.bytes[start..self.pos])
                    .unwrap_or("")
                    .to_ascii_uppercase();
                if self.pos < self.bytes.len() {
                    self.pos += 1; // consume closing '.'
                }
                Ok(StepVal::Enum(s))
            }
            b'*' => {
                self.pos += 1;
                Ok(StepVal::Wildcard)
            }
            b'$' => {
                self.pos += 1;
                Ok(StepVal::Unset)
            }
            b'(' => {
                self.pos += 1;
                let mut items = Vec::new();
                if self.eat(b')') {
                    return Ok(StepVal::List(items));
                }
                loop {
                    items.push(self.parse_val()?);
                    if self.eat(b',') {
                        continue;
                    }
                    if self.eat(b')') {
                        break;
                    }
                    return Err(StepImportError::ParseError(format!(
                        "expected ',' or ')' in list at byte {}",
                        self.pos
                    )));
                }
                Ok(StepVal::List(items))
            }
            c if c.is_ascii_digit() || c == b'-' || c == b'+' => {
                let start = self.pos;
                self.pos += 1;
                while self.pos < self.bytes.len() {
                    let ch = self.bytes[self.pos];
                    if ch.is_ascii_digit()
                        || ch == b'.'
                        || ch == b'E'
                        || ch == b'e'
                        || ((ch == b'+' || ch == b'-')
                            && self.pos > start
                            && matches!(self.bytes[self.pos - 1], b'E' | b'e'))
                    {
                        self.pos += 1;
                    } else {
                        break;
                    }
                }
                let s = std::str::from_utf8(&self.bytes[start..self.pos]).unwrap_or("");
                let v = s
                    .parse::<f64>()
                    .map_err(|_| StepImportError::ParseError(format!("invalid number '{s}'")))?;
                Ok(StepVal::Num(v))
            }
            c if c.is_ascii_alphabetic() => {
                // Typed parameter wrapper e.g. LENGTH_MEASURE(1.0E-6)
                let _type_name = self.parse_ident()?;
                if self.peek() == Some(b'(') {
                    let mut inner = self.parse_val()?;
                    if let StepVal::List(ref mut l) = inner
                        && l.len() == 1
                    {
                        return Ok(l.pop().unwrap());
                    }
                    Ok(inner)
                } else {
                    Ok(StepVal::Str(_type_name))
                }
            }
            _ => Err(StepImportError::ParseError(format!(
                "unexpected byte '{}' at {}",
                b as char, self.pos
            ))),
        }
    }

    pub(crate) fn parse_arg_list(&mut self) -> Result<Vec<StepVal>, StepImportError> {
        if !self.eat(b'(') {
            return Err(StepImportError::ParseError(format!(
                "expected '(' at byte {}",
                self.pos
            )));
        }
        let mut args = Vec::new();
        if self.eat(b')') {
            return Ok(args);
        }
        loop {
            args.push(self.parse_val()?);
            if self.eat(b',') {
                continue;
            }
            if self.eat(b')') {
                break;
            }
            return Err(StepImportError::ParseError(format!(
                "expected ',' or ')' in args at byte {}",
                self.pos
            )));
        }
        Ok(args)
    }

    pub(crate) fn skip_to_semicolon(&mut self) {
        while self.pos < self.bytes.len() {
            let b = self.bytes[self.pos];
            if b == b'\'' {
                self.pos += 1;
                while self.pos < self.bytes.len() {
                    let c = self.bytes[self.pos];
                    self.pos += 1;
                    if c == b'\'' {
                        if self.pos < self.bytes.len() && self.bytes[self.pos] == b'\'' {
                            self.pos += 1;
                        } else {
                            break;
                        }
                    }
                }
            } else if b == b'/' && self.pos + 1 < self.bytes.len() && self.bytes[self.pos + 1] == b'*' {
                self.skip_ws_and_comments();
            } else if b == b';' {
                self.pos += 1;
                break;
            } else {
                self.pos += 1;
            }
        }
    }

    pub(crate) fn parse_entity_body(&mut self) -> Result<StepEntity, StepImportError> {
        if self.eat(b'(') {
            let mut parts = Vec::new();
            while let Some(ch) = self.peek() {
                if ch == b')' {
                    break;
                }
                if ch == b',' {
                    self.pos += 1;
                    continue;
                }
                let name = self.parse_ident()?;
                let args = self.parse_arg_list()?;
                parts.push((name, args));
            }
            if !self.eat(b')') {
                return Err(StepImportError::ParseError(format!(
                    "expected ')' closing complex entity at byte {}",
                    self.pos
                )));
            }
            Ok(StepEntity::Complex(parts))
        } else {
            let name = self.parse_ident()?;
            let args = self.parse_arg_list()?;
            Ok(StepEntity::Simple { name, args })
        }
    }

    pub(crate) fn parse_data_entities(&mut self) -> Result<(HashMap<usize, StepEntity>, usize), StepImportError> {
        let mut map = HashMap::new();
        let mut skipped = 0usize;
        while let Some(b) = self.peek() {
            if b == b'#' {
                self.pos += 1;
                let Ok(id) = self.parse_uint() else {
                    skipped += 1;
                    self.skip_to_semicolon();
                    continue;
                };
                if !self.eat(b'=') {
                    skipped += 1;
                    self.skip_to_semicolon();
                    continue;
                }
                match self.parse_entity_body() {
                    Ok(entity) => {
                        if !self.eat(b';') {
                            self.skip_to_semicolon();
                        }
                        map.insert(id, entity);
                    }
                    Err(_) => {
                        // Gracefully skip non-fatal vendor metadata/PMI records instead of aborting the solid
                        skipped += 1;
                        self.skip_to_semicolon();
                    }
                }
            } else {
                let Ok(ident) = self.parse_ident() else {
                    skipped += 1;
                    self.skip_to_semicolon();
                    continue;
                };
                if ident == "ENDSEC" {
                    let _ = self.eat(b';');
                    break;
                }
                self.skip_to_semicolon();
            }
        }
        Ok((map, skipped))
    }
}

/// Locates the byte offset immediately after the ISO 10303-21 `DATA;` section marker,
/// safely ignoring `DATA;` strings inside `HEADER;` comments or filenames.
pub(crate) fn find_data_section(step_text: &str) -> Option<&str> {
    let bytes = step_text.as_bytes();
    let mut i = 0usize;
    while i < bytes.len() {
        let b = bytes[i];
        if b == b'\'' {
            i += 1;
            while i < bytes.len() {
                if bytes[i] == b'\'' {
                    i += 1;
                    if i < bytes.len() && bytes[i] == b'\'' {
                        i += 1;
                    } else {
                        break;
                    }
                } else {
                    i += 1;
                }
            }
            continue;
        }
        if b == b'/' && i + 1 < bytes.len() && bytes[i + 1] == b'*' {
            i += 2;
            while i + 1 < bytes.len() {
                if bytes[i] == b'*' && bytes[i + 1] == b'/' {
                    i += 2;
                    break;
                }
                i += 1;
            }
            continue;
        }
        if (b == b'D' || b == b'd')
            && i + 4 <= bytes.len()
            && bytes[i..i + 4].eq_ignore_ascii_case(b"DATA")
            && (i == 0 || !(bytes[i - 1].is_ascii_alphanumeric() || bytes[i - 1] == b'_'))
        {
            let mut j = i + 4;
            while j < bytes.len() {
                if bytes[j].is_ascii_whitespace() {
                    j += 1;
                } else if bytes[j] == b'/' && j + 1 < bytes.len() && bytes[j + 1] == b'*' {
                    j += 2;
                    while j + 1 < bytes.len() {
                        if bytes[j] == b'*' && bytes[j + 1] == b'/' {
                            j += 2;
                            break;
                        }
                        j += 1;
                    }
                } else {
                    break;
                }
            }
            if j < bytes.len() && bytes[j] == b';' {
                return Some(&step_text[j + 1..]);
            }
        }
        i += 1;
    }
    None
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

pub(crate) fn resolve_si_unit_mm(entities: &HashMap<usize, StepEntity>, id: usize) -> Option<(f64, &'static str)> {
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

pub(crate) fn detect_step_units(entities: &HashMap<usize, StepEntity>, sorted_ids: &[usize]) -> StepUnits {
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

pub(crate) fn resolve_point(entities: &HashMap<usize, StepEntity>, id: usize, scale: f64) -> Option<DVec3> {
    let args = entities.get(&id)?.find_part("CARTESIAN_POINT")?;
    let coords = args.get(1)?.as_list()?;
    if coords.len() < 2 {
        return None;
    }
    let z = coords.get(2).and_then(StepVal::as_f64).unwrap_or(0.0);
    Some(DVec3::new(
        coords[0].as_f64()? * scale,
        coords[1].as_f64()? * scale,
        z * scale,
    ))
}

pub(crate) fn resolve_direction(entities: &HashMap<usize, StepEntity>, id: usize) -> Option<DVec3> {
    let args = entities.get(&id)?.find_part("DIRECTION")?;
    let coords = args.get(1)?.as_list()?;
    if coords.len() < 2 {
        return None;
    }
    let z = coords.get(2).and_then(StepVal::as_f64).unwrap_or(0.0);
    Some(DVec3::new(coords[0].as_f64()?, coords[1].as_f64()?, z))
}

#[cfg(feature = "brep")]
pub(crate) fn resolve_vector(entities: &HashMap<usize, StepEntity>, id: usize, scale: f64) -> Option<DVec3> {
    let args = entities.get(&id)?.find_part("VECTOR")?;
    let dir = resolve_direction(entities, args.get(1)?.as_ref()?)?.normalize();
    let mag = args.get(2).and_then(StepVal::as_f64).unwrap_or(1.0) * scale;
    Some(dir * mag)
}

#[cfg(feature = "brep")]
pub(crate) fn resolve_axis1(entities: &HashMap<usize, StepEntity>, id: usize, scale: f64) -> Option<(DVec3, DVec3)> {
    let args = entities.get(&id)?.find_part("AXIS1_PLACEMENT")?;
    let origin = resolve_point(entities, args.get(1)?.as_ref()?, scale)?;
    let dir = args
        .get(2)
        .and_then(StepVal::as_ref)
        .and_then(|r| resolve_direction(entities, r))
        .unwrap_or(DVec3::Z)
        .normalize();
    Some((origin, dir))
}

pub(crate) fn resolve_axis3(entities: &HashMap<usize, StepEntity>, id: usize, scale: f64) -> Option<Axis3> {
    let args = entities.get(&id)?.find_part("AXIS2_PLACEMENT_3D")?;
    let origin = resolve_point(entities, args.get(1)?.as_ref()?, scale)?;
    let z = args
        .get(2)
        .and_then(StepVal::as_ref)
        .and_then(|r| resolve_direction(entities, r))
        .unwrap_or(DVec3::Z)
        .normalize();
    let x_raw = args
        .get(3)
        .and_then(StepVal::as_ref)
        .and_then(|r| resolve_direction(entities, r));
    if let Some(xr) = x_raw {
        let proj = xr - xr.dot(z) * z;
        if proj.length_squared() > 1e-12 {
            let x = proj.normalize();
            let y = z.cross(x).normalize();
            return Some(Axis3 {
                origin,
                x_axis: x,
                y_axis: y,
                z_axis: z,
            });
        }
    }
    Axis3::from_origin_z(origin, z).ok()
}

pub(crate) fn expand_knots(mults_val: &StepVal, knots_val: &StepVal) -> Option<Vec<f64>> {
    let mults = mults_val.as_list()?;
    let knots = knots_val.as_list()?;
    if mults.len() != knots.len() {
        return None;
    }
    let mut out = Vec::new();
    for (mv, kv) in mults.iter().zip(knots.iter()) {
        let m = mv.as_usize()?;
        let k = kv.as_f64()?;
        out.extend(std::iter::repeat_n(k, m));
    }
    Some(out)
}

pub(crate) fn synthesize_clamped_knots(n_ctrl: usize, deg: usize, uniform_unclamped: bool) -> Option<Vec<f64>> {
    if n_ctrl <= deg {
        return None;
    }
    let m = n_ctrl + deg + 1;
    if uniform_unclamped {
        return Some((0..m).map(|i| i as f64 / (m - 1) as f64).collect());
    }
    let n_internal = n_ctrl - deg - 1;
    let mut knots = Vec::with_capacity(m);
    knots.extend(std::iter::repeat_n(0.0, deg + 1));
    for i in 1..=n_internal {
        knots.push(i as f64 / (n_internal + 1) as f64);
    }
    knots.extend(std::iter::repeat_n(1.0, deg + 1));
    Some(knots)
}

/// Control net of a `B_SPLINE_SURFACE` of any kind. `point` resolves a `CARTESIAN_POINT` id.
pub(crate) fn bspline_surface(
    entity: &StepEntity,
    point: &dyn Fn(usize) -> Option<DVec3>,
) -> Option<NurbsSurface> {
    // Simple records start with the name, parts of complex ones do not.
    let (head, knots, weights, uniform) = match entity {
        StepEntity::Simple { name, args } => match name.as_str() {
            "B_SPLINE_SURFACE_WITH_KNOTS" => (args.get(1..)?, args.get(8..), None, false),
            "BEZIER_SURFACE" | "QUASI_UNIFORM_SURFACE" => (args.get(1..)?, None, None, false),
            "UNIFORM_SURFACE" => (args.get(1..)?, None, None, true),
            _ => return None,
        },
        StepEntity::Complex(_) => (
            entity.find_part("B_SPLINE_SURFACE")?,
            entity.find_part("B_SPLINE_SURFACE_WITH_KNOTS"),
            entity.find_part("RATIONAL_B_SPLINE_SURFACE"),
            entity.find_part("UNIFORM_SURFACE").is_some(),
        ),
    };
    let (deg_u, deg_v) = (head.first()?.as_usize()?, head.get(1)?.as_usize()?);
    let rows = head.get(2)?.as_list()?;
    let (nu, nv) = (rows.len(), rows.first()?.as_list()?.len());
    if nu < 2 || nv < 2 {
        return None;
    }
    let mut points = Vec::with_capacity(nu * nv);
    for cell in rows.iter().map(StepVal::as_list).collect::<Option<Vec<_>>>()?.concat() {
        points.push(point(cell.as_ref()?)?);
    }
    let (knots_u, knots_v) = match knots {
        Some(k) => (expand_knots(k.first()?, k.get(2)?)?, expand_knots(k.get(1)?, k.get(3)?)?),
        None => (
            synthesize_clamped_knots(nu, deg_u, uniform)?,
            synthesize_clamped_knots(nv, deg_v, uniform)?,
        ),
    };
    let weights = match weights {
        Some(w) => {
            let rows = w.first()?.as_list()?;
            let rows = rows.iter().map(StepVal::as_list).collect::<Option<Vec<_>>>()?;
            rows.concat().iter().map(StepVal::as_f64).collect::<Option<Vec<_>>>()?
        }
        None => vec![1.0; nu * nv],
    };
    NurbsSurface::new(deg_u, deg_v, knots_u, knots_v, nu, nv, &points, &weights).ok()
}

/// Degree, knots, control points and weights of a `B_SPLINE_CURVE` of any kind.
pub(crate) struct BsplineCurveData {
    pub(crate) degree: usize,
    pub(crate) knots: Vec<f64>,
    pub(crate) points: Vec<DVec3>,
    pub(crate) weights: Vec<f64>,
}

pub(crate) fn bspline_curve(
    entity: &StepEntity,
    point: &dyn Fn(usize) -> Option<DVec3>,
) -> Option<BsplineCurveData> {
    let (head, knots, weights, uniform) = match entity {
        StepEntity::Simple { name, args } => match name.as_str() {
            "B_SPLINE_CURVE_WITH_KNOTS" => (args.get(1..)?, args.get(6..), None, false),
            "BEZIER_CURVE" | "QUASI_UNIFORM_CURVE" => (args.get(1..)?, None, None, false),
            "UNIFORM_CURVE" => (args.get(1..)?, None, None, true),
            _ => return None,
        },
        StepEntity::Complex(_) => (
            entity.find_part("B_SPLINE_CURVE")?,
            entity.find_part("B_SPLINE_CURVE_WITH_KNOTS"),
            entity.find_part("RATIONAL_B_SPLINE_CURVE"),
            entity.find_part("UNIFORM_CURVE").is_some(),
        ),
    };
    let degree = head.first()?.as_usize()?;
    let points = head.get(1)?.as_list()?;
    let points = points.iter().map(|v| point(v.as_ref()?)).collect::<Option<Vec<_>>>()?;
    let knots = match knots {
        Some(k) => expand_knots(k.first()?, k.get(1)?)?,
        None => synthesize_clamped_knots(points.len(), degree, uniform)?,
    };
    let weights = match weights {
        Some(w) => {
            let list = w.first()?.as_list()?;
            list.iter().map(StepVal::as_f64).collect::<Option<Vec<_>>>()?
        }
        None => vec![1.0; points.len()],
    };
    Some(BsplineCurveData {
        degree,
        knots,
        points,
        weights,
    })
}

/// Rigid SE(3) placement transform used to position STEP assembly occurrences (`from_axis -> to_axis`).
#[derive(Debug, Clone, Copy)]
pub(crate) struct RigidTf {
    /// Columns of the 3x3 orthogonal rotation matrix.
    pub(crate) rot: [DVec3; 3],
    pub(crate) trans: DVec3,
}

impl RigidTf {
    pub(crate) const IDENTITY: Self = Self {
        rot: [DVec3::X, DVec3::Y, DVec3::Z],
        trans: DVec3::ZERO,
    };

    #[cfg(feature = "brep")]
    pub(crate) fn is_identity(&self) -> bool {
        (self.rot[0] - DVec3::X).length_squared() < 1e-12
            && (self.rot[1] - DVec3::Y).length_squared() < 1e-12
            && (self.rot[2] - DVec3::Z).length_squared() < 1e-12
            && self.trans.length_squared() < 1e-12
    }

    pub(crate) fn from_axis_to_axis(from: Axis3, to: Axis3) -> Self {
        // World(p) = to.origin + [to.x to.y to.z] * [from.x from.y from.z]^T * (p - from.origin)
        let apply_r = |v: DVec3| {
            to.x_axis * v.dot(from.x_axis)
                + to.y_axis * v.dot(from.y_axis)
                + to.z_axis * v.dot(from.z_axis)
        };
        let r0 = apply_r(DVec3::X);
        let r1 = apply_r(DVec3::Y);
        let r2 = apply_r(DVec3::Z);
        let trans = to.origin - apply_r(from.origin);
        Self {
            rot: [r0, r1, r2],
            trans,
        }
    }

    pub(crate) fn apply_vec(&self, v: DVec3) -> DVec3 {
        self.rot[0] * v.x + self.rot[1] * v.y + self.rot[2] * v.z
    }

    pub(crate) fn apply_point(&self, p: DVec3) -> DVec3 {
        self.apply_vec(p) + self.trans
    }

    pub(crate) fn apply_axis(&self, ax: Axis3) -> Axis3 {
        Axis3 {
            origin: self.apply_point(ax.origin),
            x_axis: self.apply_vec(ax.x_axis).normalize(),
            y_axis: self.apply_vec(ax.y_axis).normalize(),
            z_axis: self.apply_vec(ax.z_axis).normalize(),
        }
    }

    pub(crate) fn compose(self, child: Self) -> Self {
        Self {
            rot: [
                self.apply_vec(child.rot[0]),
                self.apply_vec(child.rot[1]),
                self.apply_vec(child.rot[2]),
            ],
            trans: self.apply_point(child.trans),
        }
    }
}

/// Resolves assembly-level placement transforms (`ITEM_DEFINED_TRANSFORMATION` via
/// `REPRESENTATION_RELATIONSHIP_WITH_TRANSFORMATION`, and `MAPPED_ITEM` -> `REPRESENTATION_MAP`)
/// into a list of `(solid_or_shell_item_id, world_transform)` placements.
pub(crate) fn collect_assembly_item_placements(
    entities: &HashMap<usize, StepEntity>,
    sorted_ids: &[usize],
    scale: f64,
) -> HashMap<usize, Vec<RigidTf>> {
    // 1. Collect shape representations and their direct item lists
    let mut rep_items: HashMap<usize, Vec<usize>> = HashMap::new();
    for &id in sorted_ids {
        let ent = &entities[&id];
        if let Some(args) = ent.shape_representation()
            && let Some(list) = args.get(1).and_then(StepVal::as_list)
        {
            rep_items.insert(id, list.iter().filter_map(StepVal::as_ref).collect());
        }
    }

    // 1b. A plain SHAPE_REPRESENTATION_RELATIONSHIP (no transformation) states that two
    // representations describe the same part in the same frame: exporters place a bare
    // SHAPE_REPRESENTATION and keep the solids in a linked ADVANCED_BREP_SHAPE_REPRESENTATION.
    // Merge such representations under one id.
    let mut alias: HashMap<usize, usize> = HashMap::new();
    fn canonical(alias: &HashMap<usize, usize>, mut id: usize) -> usize {
        while let Some(&next) = alias.get(&id) {
            id = next;
        }
        id
    }
    for &id in sorted_ids {
        let ent = &entities[&id];
        if ent.find_part("REPRESENTATION_RELATIONSHIP_WITH_TRANSFORMATION").is_some() {
            continue;
        }
        if let Some(srr) = ent.find_part("SHAPE_REPRESENTATION_RELATIONSHIP")
            && let Some(args) = ent
                .find_part("REPRESENTATION_RELATIONSHIP")
                .or(Some(srr))
            && let Some(a) = args.get(2).and_then(StepVal::as_ref)
            && let Some(b) = args.get(3).and_then(StepVal::as_ref)
        {
            let (a, b) = (canonical(&alias, a), canonical(&alias, b));
            if a != b {
                alias.insert(b, a);
            }
        }
    }
    let mut merged: HashMap<usize, Vec<usize>> = HashMap::new();
    for &id in sorted_ids {
        if let Some(items) = rep_items.get(&id) {
            let into = merged.entry(canonical(&alias, id)).or_default();
            for &item in items {
                if !into.contains(&item) {
                    into.push(item);
                }
            }
        }
    }
    let rep_items = merged;

    // 2. Build directed edges parent_rep -> (child_rep, RigidTf)
    let mut rep_edges: HashMap<usize, Vec<(usize, RigidTf)>> = HashMap::new();
    let mut child_reps = std::collections::HashSet::new();

    // 2a. MAPPED_ITEM(#mapping_source_rep_map, #mapping_target_axis) inside any rep
    for (&rep_id, items) in &rep_items {
        for &item_id in items {
            let Some(mi) = entities.get(&item_id).and_then(|e| e.find_part("MAPPED_ITEM")) else {
                continue;
            };
            let Some(map_id) = mi.get(1).and_then(StepVal::as_ref) else {
                continue;
            };
            let Some(to_ax_id) = mi.get(2).and_then(StepVal::as_ref) else {
                continue;
            };
            let Some(rm) = entities
                .get(&map_id)
                .and_then(|e| e.find_part("REPRESENTATION_MAP"))
            else {
                continue;
            };
            let Some(from_ax_id) = rm.first().and_then(StepVal::as_ref) else {
                continue;
            };
            let Some(mapped_rep_id) = rm.get(1).and_then(StepVal::as_ref) else {
                continue;
            };
            if let (Some(from_ax), Some(to_ax)) = (
                resolve_axis3(entities, from_ax_id, scale),
                resolve_axis3(entities, to_ax_id, scale),
            ) {
                let tf = RigidTf::from_axis_to_axis(from_ax, to_ax);
                let mapped_rep_id = canonical(&alias, mapped_rep_id);
                rep_edges.entry(rep_id).or_default().push((mapped_rep_id, tf));
                child_reps.insert(mapped_rep_id);
            }
        }
    }

    // 2b. REPRESENTATION_RELATIONSHIP + REPRESENTATION_RELATIONSHIP_WITH_TRANSFORMATION -> ITEM_DEFINED_TRANSFORMATION
    for &id in sorted_ids {
        let ent = &entities[&id];
        let rr_opt = ent
            .find_part("REPRESENTATION_RELATIONSHIP")
            .or_else(|| ent.find_part("SHAPE_REPRESENTATION_RELATIONSHIP"));
        let rrt_opt = ent.find_part("REPRESENTATION_RELATIONSHIP_WITH_TRANSFORMATION");
        let (rep_a, rep_b, xform_id) = if let (Some(rr), Some(rrt)) = (rr_opt, rrt_opt) {
            let Some(ra) = rr.get(2).and_then(StepVal::as_ref) else {
                continue;
            };
            let Some(rb) = rr.get(3).and_then(StepVal::as_ref) else {
                continue;
            };
            let Some(xf) = rrt.first().and_then(StepVal::as_ref) else {
                continue;
            };
            (ra, rb, xf)
        } else if let Some(rrt) = rrt_opt
            && rrt.len() >= 5
        {
            let Some(ra) = rrt.get(2).and_then(StepVal::as_ref) else {
                continue;
            };
            let Some(rb) = rrt.get(3).and_then(StepVal::as_ref) else {
                continue;
            };
            let Some(xf) = rrt.get(4).and_then(StepVal::as_ref) else {
                continue;
            };
            (ra, rb, xf)
        } else {
            continue;
        };
        let Some(idt) = entities
            .get(&xform_id)
            .and_then(|e| e.find_part("ITEM_DEFINED_TRANSFORMATION"))
        else {
            continue;
        };
        let Some(from_ax_id) = idt.get(2).and_then(StepVal::as_ref) else {
            continue;
        };
        let Some(to_ax_id) = idt.get(3).and_then(StepVal::as_ref) else {
            continue;
        };
        if let (Some(from_ax), Some(to_ax)) = (
            resolve_axis3(entities, from_ax_id, scale),
            resolve_axis3(entities, to_ax_id, scale),
        ) {
            // In ISO 10303-43, rep_1 is the child/component rep placed into parent/assembly rep_2
            // (transform maps rep_1's from_ax onto rep_2's to_ax).
            let tf = RigidTf::from_axis_to_axis(from_ax, to_ax);
            let (rep_a, rep_b) = (canonical(&alias, rep_a), canonical(&alias, rep_b));
            rep_edges.entry(rep_b).or_default().push((rep_a, tf));
            child_reps.insert(rep_a);
        }
    }

    if rep_edges.is_empty() {
        return HashMap::new();
    }

    // 3. Propagate world transforms from top-level assembly roots down to leaf geometric items
    let mut item_tfs: HashMap<usize, Vec<RigidTf>> = HashMap::new();
    let mut roots: Vec<usize> = rep_edges
        .keys()
        .copied()
        .filter(|r| !child_reps.contains(r))
        .collect();
    roots.sort_unstable();
    if roots.is_empty() {
        roots = rep_edges.keys().copied().collect();
        roots.sort_unstable();
    }

    fn walk_rep(
        rep_id: usize,
        cur_tf: RigidTf,
        depth: usize,
        rep_items: &HashMap<usize, Vec<usize>>,
        rep_edges: &HashMap<usize, Vec<(usize, RigidTf)>>,
        item_tfs: &mut HashMap<usize, Vec<RigidTf>>,
    ) {
        if depth > 16 {
            return;
        }
        if let Some(items) = rep_items.get(&rep_id) {
            for &iid in items {
                item_tfs.entry(iid).or_default().push(cur_tf);
            }
        }
        if let Some(children) = rep_edges.get(&rep_id) {
            for &(child_rep, child_tf) in children {
                let next_tf = cur_tf.compose(child_tf);
                walk_rep(child_rep, next_tf, depth + 1, rep_items, rep_edges, item_tfs);
            }
        }
    }

    for root in roots {
        walk_rep(root, RigidTf::IDENTITY, 0, &rep_items, &rep_edges, &mut item_tfs);
    }
    item_tfs
}

impl StepVal {
    /// Every entity that the value refers to.
    pub(crate) fn references(&self, out: &mut Vec<usize>) {
        match self {
            Self::Ref(id) => out.push(*id),
            Self::List(l) => l.iter().for_each(|v| v.references(out)),
            _ => {}
        }
    }
}
