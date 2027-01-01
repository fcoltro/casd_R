use std::collections::HashMap;
use std::f64::consts::{FRAC_PI_2, PI, TAU};
use std::fmt;

use kernel_brep::{
    BRep, Face, FeatureId, ProvenanceOp, Solid, SolidId, SurfaceGeom, TrimmedBRep, TrimmedFaceId,
    Vertex, VertexId, constrained_delaunay_2d,
};
use kernel_geom::{
    Axis3, Cone, Cylinder, NurbsCurve, NurbsSurface, ParametricCurve, ParametricSurface, Plane,
    Sphere, Torus,
};
use kernel_math::{DVec2, DVec3};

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

/// Reconstructed geometry and topology imported from an ISO 10303-21 STEP AP242 document.
#[derive(Debug, Clone)]
pub struct StepImportResult {
    pub product_name: Option<String>,
    /// Detected source length unit label (`"mm"`, `"in"`, `"m"`, `"cm"`, `"ft"`, `"um"`).
    pub unit_name: String,
    /// Multiplicative scale factor applied to convert source coordinates into millimeters.
    pub length_scale_to_mm: f64,
    /// Number of transformed assembly instances reconstructed (via `ITEM_DEFINED_TRANSFORMATION` / `MAPPED_ITEM`).
    pub assembly_instances: usize,
    /// Number of non-fatal vendor metadata/PMI entities skipped gracefully during parsing.
    pub skipped_entities: usize,
    pub entity_count: usize,
    pub nurbs_surfaces: Vec<NurbsSurface>,
    pub planes: Vec<Plane>,
    pub cylinders: Vec<Cylinder>,
    pub spheres: Vec<Sphere>,
    pub cones: Vec<Cone>,
    pub tori: Vec<Torus>,
    pub brep: BRep,
    pub solids: Vec<SolidId>,
    /// Reconstructed exact hybrid analytic/NURBS trimmed B-Rep arena (including curved faces and holes).
    pub trimmed_brep: TrimmedBRep,
    /// All reconstructed hybrid `TrimmedFaceId`s from `CLOSED_SHELL` and `OPEN_SHELL` entities.
    pub trimmed_faces: Vec<TrimmedFaceId>,
    /// `trimmed_faces` grouped by body: one entry per placed solid, surface model, or loose shell.
    pub trimmed_bodies: Vec<Vec<TrimmedFaceId>>,
    /// Faces left out because their surface or boundary could not be reconstructed.
    pub dropped_faces: usize,
}

/// Rigid SE(3) placement transform used to position STEP assembly occurrences (`from_axis -> to_axis`).
#[derive(Debug, Clone, Copy)]
struct RigidTf {
    /// Columns of the 3x3 orthogonal rotation matrix.
    rot: [DVec3; 3],
    trans: DVec3,
}

impl RigidTf {
    const IDENTITY: Self = Self {
        rot: [DVec3::X, DVec3::Y, DVec3::Z],
        trans: DVec3::ZERO,
    };

    fn is_identity(&self) -> bool {
        (self.rot[0] - DVec3::X).length_squared() < 1e-12
            && (self.rot[1] - DVec3::Y).length_squared() < 1e-12
            && (self.rot[2] - DVec3::Z).length_squared() < 1e-12
            && self.trans.length_squared() < 1e-12
    }

    fn from_axis_to_axis(from: Axis3, to: Axis3) -> Self {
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

    fn apply_vec(&self, v: DVec3) -> DVec3 {
        self.rot[0] * v.x + self.rot[1] * v.y + self.rot[2] * v.z
    }

    fn apply_point(&self, p: DVec3) -> DVec3 {
        self.apply_vec(p) + self.trans
    }

    fn apply_axis(&self, ax: Axis3) -> Axis3 {
        Axis3 {
            origin: self.apply_point(ax.origin),
            x_axis: self.apply_vec(ax.x_axis).normalize(),
            y_axis: self.apply_vec(ax.y_axis).normalize(),
            z_axis: self.apply_vec(ax.z_axis).normalize(),
        }
    }

    fn compose(self, child: Self) -> Self {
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

/// Unit conversion parameters detected from STEP `LENGTH_UNIT` / `PLANE_ANGLE_UNIT` entities.
#[derive(Debug, Clone)]
struct StepUnits {
    length_scale_to_mm: f64,
    unit_name: String,
    angle_to_rad: f64,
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
enum StepVal {
    Ref(usize),
    Num(f64),
    Str(String),
    Enum(String),
    Wildcard,
    Unset,
    List(Vec<StepVal>),
}

impl StepVal {
    fn as_ref(&self) -> Option<usize> {
        match *self {
            Self::Ref(id) => Some(id),
            _ => None,
        }
    }

    fn as_f64(&self) -> Option<f64> {
        match *self {
            Self::Num(v) => Some(v),
            _ => None,
        }
    }

    fn as_usize(&self) -> Option<usize> {
        match *self {
            Self::Num(v) if v >= 0.0 => Some(v.round() as usize),
            _ => None,
        }
    }

    fn as_list(&self) -> Option<&[StepVal]> {
        match self {
            Self::List(l) => Some(l),
            _ => None,
        }
    }

    fn as_str(&self) -> Option<&str> {
        match self {
            Self::Str(s) => Some(s.as_str()),
            _ => None,
        }
    }

    fn as_bool(&self) -> Option<bool> {
        match self {
            Self::Enum(s) if s == "T" => Some(true),
            Self::Enum(s) if s == "F" => Some(false),
            _ => None,
        }
    }
}

/// Parsed STEP Part 21 entity (either simple `TYPE(args)` or complex `(TYPE1(args) TYPE2(args) ...)`).
#[derive(Debug, Clone)]
enum StepEntity {
    Simple {
        name: String,
        args: Vec<StepVal>,
    },
    Complex(Vec<(String, Vec<StepVal>)>),
}

impl StepEntity {
    fn find_part(&self, target: &str) -> Option<&[StepVal]> {
        match self {
            Self::Simple { name, args } if name == target => Some(args),
            Self::Complex(parts) => parts
                .iter()
                .find(|(n, _)| n == target)
                .map(|(_, a)| a.as_slice()),
            _ => None,
        }
    }
}

/// Byte-slice cursor for ISO 10303-21 Part 21 lexing & recursive-descent parsing.
struct Parser<'a> {
    bytes: &'a [u8],
    pos: usize,
}

impl<'a> Parser<'a> {
    fn new(input: &'a str) -> Self {
        Self {
            bytes: input.as_bytes(),
            pos: 0,
        }
    }

    fn skip_ws_and_comments(&mut self) {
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

    fn peek(&mut self) -> Option<u8> {
        self.skip_ws_and_comments();
        self.bytes.get(self.pos).copied()
    }

    fn eat(&mut self, expected: u8) -> bool {
        if self.peek() == Some(expected) {
            self.pos += 1;
            true
        } else {
            false
        }
    }

    fn parse_ident(&mut self) -> Result<String, StepImportError> {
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

    fn parse_uint(&mut self) -> Result<usize, StepImportError> {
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

    fn parse_val(&mut self) -> Result<StepVal, StepImportError> {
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

    fn parse_arg_list(&mut self) -> Result<Vec<StepVal>, StepImportError> {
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

    fn skip_to_semicolon(&mut self) {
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

    fn parse_entity_body(&mut self) -> Result<StepEntity, StepImportError> {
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

    fn parse_data_entities(&mut self) -> Result<(HashMap<usize, StepEntity>, usize), StepImportError> {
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
fn find_data_section(step_text: &str) -> Option<&str> {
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

fn si_metre_scale_mm(prefix: Option<&str>) -> (f64, &'static str) {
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

fn resolve_si_unit_mm(entities: &HashMap<usize, StepEntity>, id: usize) -> Option<(f64, &'static str)> {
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

fn detect_step_units(entities: &HashMap<usize, StepEntity>, sorted_ids: &[usize]) -> StepUnits {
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

fn resolve_point(entities: &HashMap<usize, StepEntity>, id: usize, scale: f64) -> Option<DVec3> {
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

fn resolve_direction(entities: &HashMap<usize, StepEntity>, id: usize) -> Option<DVec3> {
    let args = entities.get(&id)?.find_part("DIRECTION")?;
    let coords = args.get(1)?.as_list()?;
    if coords.len() < 2 {
        return None;
    }
    let z = coords.get(2).and_then(StepVal::as_f64).unwrap_or(0.0);
    Some(DVec3::new(coords[0].as_f64()?, coords[1].as_f64()?, z))
}

fn resolve_vector(entities: &HashMap<usize, StepEntity>, id: usize, scale: f64) -> Option<DVec3> {
    let args = entities.get(&id)?.find_part("VECTOR")?;
    let dir = resolve_direction(entities, args.get(1)?.as_ref()?)?.normalize();
    let mag = args.get(2).and_then(StepVal::as_f64).unwrap_or(1.0) * scale;
    Some(dir * mag)
}

fn resolve_axis1(entities: &HashMap<usize, StepEntity>, id: usize, scale: f64) -> Option<(DVec3, DVec3)> {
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

fn resolve_axis3(entities: &HashMap<usize, StepEntity>, id: usize, scale: f64) -> Option<Axis3> {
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

fn expand_knots(mults_val: &StepVal, knots_val: &StepVal) -> Option<Vec<f64>> {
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

fn synthesize_clamped_knots(n_ctrl: usize, deg: usize, uniform_unclamped: bool) -> Option<Vec<f64>> {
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

/// Resolves the `(point, unit direction)` of a STEP `LINE`.
fn resolve_line(
    entities: &HashMap<usize, StepEntity>,
    id: usize,
    scale: f64,
    tf: RigidTf,
) -> Option<(DVec3, DVec3)> {
    let args = entities.get(&id)?.find_part("LINE")?;
    let p = resolve_point(entities, args.get(1)?.as_ref()?, scale)?;
    let d = resolve_vector(entities, args.get(2)?.as_ref()?, 1.0)?;
    Some((tf.apply_point(p), tf.apply_vec(d).normalize()))
}

fn range_of(values: impl Iterator<Item = f64>) -> (f64, f64) {
    values.fold((f64::INFINITY, f64::NEG_INFINITY), |(lo, hi), v| (lo.min(v), hi.max(v)))
}

/// A `SURFACE_OF_LINEAR_EXTRUSION` of an unbounded `LINE` is a plane. Returns it, sized to `face_pts`.
fn resolve_extruded_line_plane(
    entities: &HashMap<usize, StepEntity>,
    entity: &StepEntity,
    scale: f64,
    tf: RigidTf,
    face_pts: &[DVec3],
) -> Option<Plane> {
    let args = entity.find_part("SURFACE_OF_LINEAR_EXTRUSION")?;
    let (origin, x_axis) = resolve_line(entities, args.get(1)?.as_ref()?, scale, tf)?;
    let ext = tf.apply_vec(resolve_vector(entities, args.get(2)?.as_ref()?, scale)?);
    let y_raw = ext - x_axis * ext.dot(x_axis);
    if y_raw.length_squared() < 1e-18 {
        return None;
    }
    let y_axis = y_raw.normalize();
    Some(Plane {
        origin,
        x_axis,
        y_axis,
        u_range: range_of(face_pts.iter().map(|&p| (p - origin).dot(x_axis))),
        v_range: range_of(face_pts.iter().map(|&p| (p - origin).dot(y_axis))),
    })
}

/// Samples the part of an unbounded `LINE` that sweeps over `face_pts` when revolved around `ax`.
fn revolved_line_extent(origin: DVec3, dir: DVec3, ax: Axis3, face_pts: &[DVec3]) -> Option<Vec<DVec3>> {
    let rel = origin - ax.origin;
    let dz = dir.dot(ax.z_axis);
    let (lo, hi) = if dz.abs() > 1e-9 {
        let z0 = rel.dot(ax.z_axis);
        range_of(face_pts.iter().map(|&p| ((p - ax.origin).dot(ax.z_axis) - z0) / dz))
    } else {
        // Flat annulus: match radii on the side of the axis where the line starts.
        let s_near = -rel.dot(dir);
        let perp = rel - ax.z_axis * rel.dot(ax.z_axis);
        let m2 = (perp + dir * s_near).length_squared();
        let side = if s_near <= 1e-9 { 1.0 } else { -1.0 };
        range_of(face_pts.iter().map(|&p| {
            let d = p - ax.origin;
            let r2 = d.dot(ax.x_axis).powi(2) + d.dot(ax.y_axis).powi(2);
            s_near + side * (r2 - m2).max(0.0).sqrt()
        }))
    };
    if !(hi - lo).is_finite() || hi - lo < 1e-9 {
        return None;
    }
    // Two points are exact only if the line meets the axis plane; a skew line sweeps a hyperboloid.
    let perp = rel - ax.z_axis * rel.dot(ax.z_axis);
    let skew = ax.z_axis.cross(dir).dot(perp).abs() > 1e-9;
    let n = if skew { 24 } else { 1 };
    Some(
        (0..=n)
            .map(|i| origin + dir * (lo + (hi - lo) * f64::from(i) / f64::from(n)))
            .collect(),
    )
}

/// Resolves B-spline and swept surfaces. Swept surfaces are unbounded in STEP, so `face_pts` (the
/// trimmed face's boundary) sets their extent; when empty, the raw sweep vector length is used.
fn resolve_bspline_surface(
    entities: &HashMap<usize, StepEntity>,
    entity: &StepEntity,
    scale: f64,
    tf: RigidTf,
    face_pts: &[DVec3],
) -> Option<NurbsSurface> {
    let extract_grid = |rows: &[StepVal]| -> Option<(usize, usize, Vec<DVec3>)> {
        let nu = rows.len();
        let nv = rows.first()?.as_list()?.len();
        if nu < 2 || nv < 2 {
            return None;
        }
        let mut pts = Vec::with_capacity(nu * nv);
        for row in rows {
            for cell in row.as_list()? {
                pts.push(tf.apply_point(resolve_point(entities, cell.as_ref()?, scale)?));
            }
        }
        Some((nu, nv, pts))
    };

    match entity {
        StepEntity::Simple { name, args } if name == "B_SPLINE_SURFACE_WITH_KNOTS" => {
            // (name, deg_u, deg_v, cp_rows, form, u_closed, v_closed, self_int, u_mults, v_mults, u_knots, v_knots, knot_spec)
            let deg_u = args.get(1)?.as_usize()?;
            let deg_v = args.get(2)?.as_usize()?;
            let (nu, nv, pts) = extract_grid(args.get(3)?.as_list()?)?;
            let knots_u = expand_knots(args.get(8)?, args.get(10)?)?;
            let knots_v = expand_knots(args.get(9)?, args.get(11)?)?;
            let weights = vec![1.0; nu * nv];
            NurbsSurface::new(deg_u, deg_v, knots_u, knots_v, nu, nv, &pts, &weights).ok()
        }
        StepEntity::Simple { name, args }
            if matches!(
                name.as_str(),
                "BEZIER_SURFACE" | "QUASI_UNIFORM_SURFACE" | "UNIFORM_SURFACE"
            ) =>
        {
            let deg_u = args.get(1)?.as_usize()?;
            let deg_v = args.get(2)?.as_usize()?;
            let (nu, nv, pts) = extract_grid(args.get(3)?.as_list()?)?;
            let unclamped = name == "UNIFORM_SURFACE";
            let knots_u = synthesize_clamped_knots(nu, deg_u, unclamped)?;
            let knots_v = synthesize_clamped_knots(nv, deg_v, unclamped)?;
            let weights = vec![1.0; nu * nv];
            NurbsSurface::new(deg_u, deg_v, knots_u, knots_v, nu, nv, &pts, &weights).ok()
        }
        StepEntity::Simple { name, args } if name == "SURFACE_OF_LINEAR_EXTRUSION" => {
            // (name, swept_curve_ref, extrusion_axis_vector_ref)
            let curve_id = args.get(1)?.as_ref()?;
            let vec_id = args.get(2)?.as_ref()?;
            let ext_vec = tf.apply_vec(resolve_vector(entities, vec_id, scale)?);
            let prof_pts = sample_standalone_curve_points(entities, curve_id, scale, tf)?;
            if prof_pts.len() < 2 {
                return None;
            }
            let nu = prof_pts.len();
            let (mut v_lo, mut v_hi) = (DVec3::ZERO, ext_vec);
            if !face_pts.is_empty() {
                let dir = ext_vec.normalize();
                let (c_lo, c_hi) = range_of(prof_pts.iter().map(|p| p.dot(dir)));
                let (f_lo, f_hi) = range_of(face_pts.iter().map(|p| p.dot(dir)));
                v_lo = dir * (f_lo - c_hi);
                v_hi = dir * (f_hi - c_lo).max(f_lo - c_hi + 1e-6);
            }
            let mut pts = Vec::with_capacity(nu * 2);
            for p in &prof_pts {
                pts.push(*p + v_lo);
                pts.push(*p + v_hi);
            }
            let ku = synthesize_clamped_knots(nu, 1, false)?;
            let kv = vec![0.0, 0.0, 1.0, 1.0];
            let weights = vec![1.0; nu * 2];
            NurbsSurface::new(1, 1, ku, kv, nu, 2, &pts, &weights).ok()
        }
        StepEntity::Simple { name, args } if name == "SURFACE_OF_REVOLUTION" => {
            // (name, swept_curve_ref, axis1_placement_ref)
            let curve_id = args.get(1)?.as_ref()?;
            let ax1_id = args.get(2)?.as_ref()?;
            let (ax_o_raw, ax_d_raw) = resolve_axis1(entities, ax1_id, scale)?;
            let ax_o = tf.apply_point(ax_o_raw);
            let ax_d = tf.apply_vec(ax_d_raw).normalize();
            let ax = Axis3::from_origin_z(ax_o, ax_d).ok()?;
            let line_pts = resolve_line(entities, curve_id, scale, tf)
                .and_then(|(o, d)| revolved_line_extent(o, d, ax, face_pts));
            let prof_pts = match line_pts {
                Some(pts) => pts,
                None => sample_standalone_curve_points(entities, curve_id, scale, tf)?,
            };
            if prof_pts.len() < 2 {
                return None;
            }
            // Exact rational 9-point periodic Deg-2 NURBS circle sweep around `ax`
            let w_mid = std::f64::consts::FRAC_1_SQRT_2;
            let ring_cos = [1.0, 1.0, 0.0, -1.0, -1.0, -1.0, 0.0, 1.0, 1.0];
            let ring_sin = [0.0, 1.0, 1.0, 1.0, 0.0, -1.0, -1.0, -1.0, 0.0];
            let ring_w = [1.0, w_mid, 1.0, w_mid, 1.0, w_mid, 1.0, w_mid, 1.0];
            let nu = 9usize;
            let nv = prof_pts.len();
            let mut pts = Vec::with_capacity(nu * nv);
            let mut weights = Vec::with_capacity(nu * nv);
            for iu in 0..nu {
                for &p in &prof_pts {
                    let rel = p - ax.origin;
                    let z = rel.dot(ax.z_axis);
                    let rx = rel.dot(ax.x_axis);
                    let ry = rel.dot(ax.y_axis);
                    let r = rx.hypot(ry);
                    let a0 = ry.atan2(rx);
                    let u_dir = ax.x_axis * a0.cos() + ax.y_axis * a0.sin();
                    let v_dir = ax.z_axis.cross(u_dir);
                    let q = ax.origin
                        + ax.z_axis * z
                        + (u_dir * ring_cos[iu] + v_dir * ring_sin[iu]) * r;
                    pts.push(q);
                    weights.push(ring_w[iu]);
                }
            }
            let ku = vec![
                0.0, 0.0, 0.0, 0.25, 0.25, 0.5, 0.5, 0.75, 0.75, 1.0, 1.0, 1.0,
            ];
            let kv = synthesize_clamped_knots(nv, 1, false)?;
            NurbsSurface::new(2, 1, ku, kv, nu, nv, &pts, &weights).ok()
        }
        StepEntity::Complex(_) => {
            let bss = entity.find_part("B_SPLINE_SURFACE")?;
            let deg_u = bss.first()?.as_usize()?;
            let deg_v = bss.get(1)?.as_usize()?;
            let (nu, nv, pts) = extract_grid(bss.get(2)?.as_list()?)?;
            let (knots_u, knots_v) = if let Some(bssk) = entity.find_part("B_SPLINE_SURFACE_WITH_KNOTS") {
                (
                    expand_knots(bssk.first()?, bssk.get(2)?)?,
                    expand_knots(bssk.get(1)?, bssk.get(3)?)?,
                )
            } else {
                let unclamped = entity.find_part("UNIFORM_SURFACE").is_some();
                (
                    synthesize_clamped_knots(nu, deg_u, unclamped)?,
                    synthesize_clamped_knots(nv, deg_v, unclamped)?,
                )
            };

            let mut weights = Vec::with_capacity(nu * nv);
            if let Some(rat) = entity.find_part("RATIONAL_B_SPLINE_SURFACE") {
                let w_rows = rat.first()?.as_list()?;
                for row in w_rows {
                    for cell in row.as_list()? {
                        weights.push(cell.as_f64()?);
                    }
                }
            } else {
                weights.resize(nu * nv, 1.0);
            }
            NurbsSurface::new(deg_u, deg_v, knots_u, knots_v, nu, nv, &pts, &weights).ok()
        }
        _ => None,
    }
}

fn resolve_vertex_point(
    entities: &HashMap<usize, StepEntity>,
    id: usize,
    scale: f64,
    tf: RigidTf,
) -> Option<DVec3> {
    let args = entities.get(&id)?.find_part("VERTEX_POINT")?;
    Some(tf.apply_point(resolve_point(entities, args.get(1)?.as_ref()?, scale)?))
}

/// Samples a standalone STEP curve (`LINE`, `CIRCLE`, `ELLIPSE`, `POLYLINE`, `B_SPLINE_CURVE*`, `TRIMMED_CURVE`)
/// into 3D points for swept/revolved surfaces.
fn sample_standalone_curve_points(
    entities: &HashMap<usize, StepEntity>,
    curve_id: usize,
    scale: f64,
    tf: RigidTf,
) -> Option<Vec<DVec3>> {
    let ent = entities.get(&curve_id)?;
    if let Some(tc) = ent.find_part("TRIMMED_CURVE")
        && let Some(basis_id) = tc.get(1).and_then(StepVal::as_ref)
    {
        return sample_standalone_curve_points(entities, basis_id, scale, tf);
    }
    if let Some(pts) = resolve_bspline_curve_points(entities, ent, scale, tf) {
        return Some(pts);
    }
    if let Some(pl) = ent.find_part("POLYLINE")
        && let Some(list) = pl.get(1).and_then(StepVal::as_list)
    {
        let pts: Option<Vec<DVec3>> = list
            .iter()
            .map(|v| Some(tf.apply_point(resolve_point(entities, v.as_ref()?, scale)?)))
            .collect();
        return pts.filter(|v| v.len() >= 2);
    }
    if let Some(line) = ent.find_part("LINE")
        && let Some(pt_id) = line.get(1).and_then(StepVal::as_ref)
        && let Some(vec_id) = line.get(2).and_then(StepVal::as_ref)
    {
        let p0 = tf.apply_point(resolve_point(entities, pt_id, scale)?);
        let dir = tf.apply_vec(resolve_vector(entities, vec_id, scale)?);
        return Some(vec![p0, p0 + dir]);
    }
    if let Some(circ) = ent.find_part("CIRCLE")
        && let Some(ax_id) = circ.get(1).and_then(StepVal::as_ref)
        && let Some(r) = circ.get(2).and_then(StepVal::as_f64)
        && let Some(ax) = resolve_axis3(entities, ax_id, scale).map(|a| tf.apply_axis(a))
    {
        let rad = r * scale;
        let n = 24usize;
        return Some(
            (0..=n)
                .map(|k| {
                    let ang = std::f64::consts::TAU * (k as f64) / (n as f64);
                    ax.origin + (ax.x_axis * ang.cos() + ax.y_axis * ang.sin()) * rad
                })
                .collect(),
        );
    }
    if let Some(ell) = ent.find_part("ELLIPSE")
        && let Some(ax_id) = ell.get(1).and_then(StepVal::as_ref)
        && let Some(rx) = ell.get(2).and_then(StepVal::as_f64)
        && let Some(ry) = ell.get(3).and_then(StepVal::as_f64)
        && let Some(ax) = resolve_axis3(entities, ax_id, scale).map(|a| tf.apply_axis(a))
    {
        let a = rx * scale;
        let b = ry * scale;
        let n = 24usize;
        return Some(
            (0..=n)
                .map(|k| {
                    let ang = std::f64::consts::TAU * (k as f64) / (n as f64);
                    ax.origin + ax.x_axis * (a * ang.cos()) + ax.y_axis * (b * ang.sin())
                })
                .collect(),
        );
    }
    None
}

/// Resolves a STEP `B_SPLINE_CURVE_WITH_KNOTS`, `BEZIER_CURVE`, `QUASI_UNIFORM_CURVE`,
/// `UNIFORM_CURVE`, or complex rational B-spline curve into sampled 3D points.
fn resolve_bspline_curve_points(
    entities: &HashMap<usize, StepEntity>,
    entity: &StepEntity,
    scale: f64,
    tf: RigidTf,
) -> Option<Vec<DVec3>> {
    let (deg, cp_list, knots, weights_opt) = match entity {
        StepEntity::Simple { name, args } if name == "B_SPLINE_CURVE_WITH_KNOTS" => {
            // (name, degree, cp_list, curve_form, closed, self_int, mults, knots, knot_spec)
            let deg = args.get(1)?.as_usize()?;
            let cps = args.get(2)?.as_list()?;
            let knots = expand_knots(args.get(6)?, args.get(7)?)?;
            (deg, cps, knots, None)
        }
        StepEntity::Simple { name, args }
            if matches!(
                name.as_str(),
                "BEZIER_CURVE" | "QUASI_UNIFORM_CURVE" | "UNIFORM_CURVE"
            ) =>
        {
            let deg = args.get(1)?.as_usize()?;
            let cps = args.get(2)?.as_list()?;
            let knots = synthesize_clamped_knots(cps.len(), deg, name == "UNIFORM_CURVE")?;
            (deg, cps, knots, None)
        }
        StepEntity::Complex(_) => {
            let bsc = entity.find_part("B_SPLINE_CURVE")?;
            let deg = bsc.first()?.as_usize()?;
            let cps = bsc.get(1)?.as_list()?;
            let knots = if let Some(bsck) = entity.find_part("B_SPLINE_CURVE_WITH_KNOTS") {
                expand_knots(bsck.first()?, bsck.get(1)?)?
            } else {
                let unclamped = entity.find_part("UNIFORM_CURVE").is_some();
                synthesize_clamped_knots(cps.len(), deg, unclamped)?
            };
            let wts = entity.find_part("RATIONAL_B_SPLINE_CURVE").and_then(|rat| {
                rat.first()?
                    .as_list()?
                    .iter()
                    .map(StepVal::as_f64)
                    .collect::<Option<Vec<f64>>>()
            });
            (deg, cps, knots, wts)
        }
        _ => return None,
    };

    let mut pts = Vec::with_capacity(cp_list.len());
    for v in cp_list {
        pts.push(tf.apply_point(resolve_point(entities, v.as_ref()?, scale)?));
    }
    if pts.len() < 2 {
        return None;
    }
    if deg == 1 {
        return Some(pts);
    }
    let weights = weights_opt.unwrap_or_else(|| vec![1.0; pts.len()]);
    if let Ok(curve) = NurbsCurve::new(deg, knots, &pts, &weights) {
        let (t0, t1) = curve.domain();
        let n_samp = (pts.len() * 4).clamp(16, 64);
        let sampled = (0..=n_samp)
            .map(|i| {
                let t = t0 + (t1 - t0) * (i as f64) / (n_samp as f64);
                curve.evaluate(t).point
            })
            .collect();
        Some(sampled)
    } else {
        Some(pts)
    }
}

/// Samples a curved `EDGE_CURVE` geometry (`B_SPLINE_CURVE*`, `CIRCLE`, `ELLIPSE`, `POLYLINE`, `TRIMMED_CURVE`)
/// into ordered 3D points oriented along `ec_same_sense` (before `oe_sense` reversal).
fn sample_edge_curve_geom_3d(
    entities: &HashMap<usize, StepEntity>,
    geom_id: usize,
    start_vp: Option<usize>,
    end_vp: Option<usize>,
    ec_same_sense: bool,
    scale: f64,
    tf: RigidTf,
) -> Option<Vec<DVec3>> {
    let g_ent = entities.get(&geom_id)?;
    if let Some(tc) = g_ent.find_part("TRIMMED_CURVE")
        && let Some(basis_id) = tc.get(1).and_then(StepVal::as_ref)
    {
        return sample_edge_curve_geom_3d(
            entities,
            basis_id,
            start_vp,
            end_vp,
            ec_same_sense,
            scale,
            tf,
        );
    }
    if let Some(mut bsp_pts) = resolve_bspline_curve_points(entities, g_ent, scale, tf) {
        if !ec_same_sense {
            bsp_pts.reverse();
        }
        return Some(bsp_pts);
    }
    if let Some(pl) = g_ent.find_part("POLYLINE")
        && let Some(list) = pl.get(1).and_then(StepVal::as_list)
    {
        let mut pts: Vec<DVec3> = list
            .iter()
            .filter_map(|v| Some(tf.apply_point(resolve_point(entities, v.as_ref()?, scale)?)))
            .collect();
        if pts.len() >= 2 {
            if !ec_same_sense {
                pts.reverse();
            }
            return Some(pts);
        }
    }
    if let Some(circ_args) = g_ent.find_part("CIRCLE")
        && let Some(ax_id) = circ_args.get(1).and_then(StepVal::as_ref)
        && let Some(raw_r) = circ_args.get(2).and_then(StepVal::as_f64)
        && let radius = raw_r * scale
        && radius > 1e-7
        && let Some(ax) = resolve_axis3(entities, ax_id, scale).map(|a| tf.apply_axis(a))
    {
        let p_s = start_vp
            .and_then(|vp| resolve_vertex_point(entities, vp, scale, tf))
            .unwrap_or(ax.origin + ax.x_axis * radius);
        let p_e = end_vp
            .and_then(|vp| resolve_vertex_point(entities, vp, scale, tf))
            .unwrap_or(p_s);
        let ds = p_s - ax.origin;
        let a0 = ds.dot(ax.y_axis).atan2(ds.dot(ax.x_axis));
        let sweep = if start_vp == end_vp || (p_s - p_e).length() < 1e-6 {
            if ec_same_sense {
                std::f64::consts::TAU
            } else {
                -std::f64::consts::TAU
            }
        } else {
            let de = p_e - ax.origin;
            let a1 = de.dot(ax.y_axis).atan2(de.dot(ax.x_axis));
            let mut d = a1 - a0;
            if ec_same_sense {
                while d <= 1e-6 {
                    d += std::f64::consts::TAU;
                }
            } else {
                while d >= -1e-6 {
                    d -= std::f64::consts::TAU;
                }
            }
            d
        };
        let n_div = ((sweep.abs() / std::f64::consts::TAU * 24.0).round() as usize).clamp(4, 32);
        let mut cpts = Vec::with_capacity(n_div + 1);
        for k in 0..=n_div {
            let ang = a0 + sweep * (k as f64) / (n_div as f64);
            cpts.push(ax.origin + (ax.x_axis * ang.cos() + ax.y_axis * ang.sin()) * radius);
        }
        return Some(cpts);
    }
    if let Some(ell_args) = g_ent.find_part("ELLIPSE")
        && let Some(ax_id) = ell_args.get(1).and_then(StepVal::as_ref)
        && let Some(raw_a) = ell_args.get(2).and_then(StepVal::as_f64)
        && let Some(raw_b) = ell_args.get(3).and_then(StepVal::as_f64)
        && let (sa, sb) = (raw_a * scale, raw_b * scale)
        && sa > 1e-7
        && sb > 1e-7
        && let Some(ax) = resolve_axis3(entities, ax_id, scale).map(|a| tf.apply_axis(a))
    {
        let p_s = start_vp
            .and_then(|vp| resolve_vertex_point(entities, vp, scale, tf))
            .unwrap_or(ax.origin + ax.x_axis * sa);
        let p_e = end_vp
            .and_then(|vp| resolve_vertex_point(entities, vp, scale, tf))
            .unwrap_or(p_s);
        let ds = p_s - ax.origin;
        let a0 = (ds.dot(ax.y_axis) / sb).atan2(ds.dot(ax.x_axis) / sa);
        let sweep = if start_vp == end_vp || (p_s - p_e).length() < 1e-6 {
            if ec_same_sense {
                std::f64::consts::TAU
            } else {
                -std::f64::consts::TAU
            }
        } else {
            let de = p_e - ax.origin;
            let a1 = (de.dot(ax.y_axis) / sb).atan2(de.dot(ax.x_axis) / sa);
            let mut d = a1 - a0;
            if ec_same_sense {
                while d <= 1e-6 {
                    d += std::f64::consts::TAU;
                }
            } else {
                while d >= -1e-6 {
                    d -= std::f64::consts::TAU;
                }
            }
            d
        };
        let n_div = ((sweep.abs() / std::f64::consts::TAU * 28.0).round() as usize).clamp(4, 32);
        let mut epts = Vec::with_capacity(n_div + 1);
        for k in 0..=n_div {
            let ang = a0 + sweep * (k as f64) / (n_div as f64);
            epts.push(ax.origin + ax.x_axis * (sa * ang.cos()) + ax.y_axis * (sb * ang.sin()));
        }
        return Some(epts);
    }
    None
}

/// Resolves a STEP `CONICAL_SURFACE` (shifting apex cleanly when ISO `radius_at_origin > 0`).
fn resolve_conical_surface(
    entities: &HashMap<usize, StepEntity>,
    entity: &StepEntity,
    units: &StepUnits,
    tf: RigidTf,
) -> Option<Cone> {
    let args = entity.find_part("CONICAL_SURFACE")?;
    let ax_id = args.get(1)?.as_ref()?;
    let r0 = args.get(2)?.as_f64()? * units.length_scale_to_mm;
    let half_angle = args.get(3)?.as_f64()? * units.angle_to_rad;
    let mut ax = tf.apply_axis(resolve_axis3(entities, ax_id, units.length_scale_to_mm)?);
    if r0 > 0.0 && half_angle.tan().abs() > 1e-9 {
        ax.origin -= ax.z_axis * (r0 / half_angle.tan());
    }
    Cone::with_frame(ax, half_angle, 1.0).ok()
}

/// Resolves a STEP `TOROIDAL_SURFACE`.
fn resolve_toroidal_surface(
    entities: &HashMap<usize, StepEntity>,
    entity: &StepEntity,
    scale: f64,
    tf: RigidTf,
) -> Option<Torus> {
    let args = entity.find_part("TOROIDAL_SURFACE")?;
    let ax_id = args.get(1)?.as_ref()?;
    let major_r = args.get(2)?.as_f64()? * scale;
    let minor_r = args.get(3)?.as_f64()? * scale;
    let ax = tf.apply_axis(resolve_axis3(entities, ax_id, scale)?);
    Torus::with_frame(ax, major_r, minor_r).ok()
}

/// Extracts ordered 3D boundary points of an `EDGE_LOOP` (supporting `LINE`, `CIRCLE`,
/// `ELLIPSE`, `B_SPLINE_CURVE*`, `TRIMMED_CURVE`, and `POLYLINE`).
fn extract_edge_loop_3d(
    entities: &HashMap<usize, StepEntity>,
    loop_id: usize,
    bound_sense: bool,
    scale: f64,
    tf: RigidTf,
) -> Option<Vec<DVec3>> {
    let el_args = entities.get(&loop_id)?.find_part("EDGE_LOOP")?;
    let oe_list = el_args.get(1)?.as_list()?;
    let mut pts: Vec<DVec3> = Vec::new();

    for oe_ref in oe_list {
        let Some(oe_id) = oe_ref.as_ref() else {
            continue;
        };
        let Some(oe_args) = entities.get(&oe_id).and_then(|e| e.find_part("ORIENTED_EDGE")) else {
            continue;
        };
        let Some(ec_id) = oe_args.get(3).and_then(StepVal::as_ref) else {
            continue;
        };
        let oe_sense = oe_args.get(4).and_then(StepVal::as_bool).unwrap_or(true);
        let Some(ec_args) = entities.get(&ec_id).and_then(|e| e.find_part("EDGE_CURVE")) else {
            continue;
        };
        let start_vp = ec_args.get(1).and_then(StepVal::as_ref);
        let end_vp = ec_args.get(2).and_then(StepVal::as_ref);
        let geom_id = ec_args.get(3).and_then(StepVal::as_ref);
        let ec_same_sense = ec_args.get(4).and_then(StepVal::as_bool).unwrap_or(true);

        let edge_pts = geom_id.and_then(|gid| {
            let mut ep = sample_edge_curve_geom_3d(
                entities,
                gid,
                start_vp,
                end_vp,
                ec_same_sense,
                scale,
                tf,
            )?;
            if !oe_sense {
                ep.reverse();
            }
            Some(ep)
        });

        if let Some(ep) = edge_pts {
            for p in ep {
                if pts.last().is_none_or(|&q| (p - q).length() > 1e-9) {
                    pts.push(p);
                }
            }
        } else {
            let chosen_vp = if oe_sense { start_vp } else { end_vp };
            if let Some(pt) = chosen_vp.and_then(|vp| resolve_vertex_point(entities, vp, scale, tf))
                && pts.last().is_none_or(|&q| (pt - q).length() > 1e-9)
            {
                pts.push(pt);
            }
        }
    }

    while pts.len() >= 2 && (pts[0] - *pts.last().unwrap()).length() < 1e-8 {
        pts.pop();
    }
    if !bound_sense {
        pts.reverse();
    }
    if pts.len() >= 3 { Some(pts) } else { None }
}

/// Analytic surfaces whose `u` (and, for the torus, `v`) parameter wraps every `2π`.
#[derive(Debug, Clone, Copy)]
enum PeriodicKind {
    Cylinder,
    /// Frame origin at the apex, `v` measured along the axis.
    Cone,
    Sphere {
        radius: f64,
    },
    Torus {
        major: f64,
    },
}

impl PeriodicKind {
    /// Maps a surface point to raw `(u, v)`. The flag is true at a pole or apex, where `u` is undefined.
    fn project(self, ax: Axis3, p: DVec3) -> (DVec2, bool) {
        let d = p - ax.origin;
        let (x, y, z) = (d.dot(ax.x_axis), d.dot(ax.y_axis), d.dot(ax.z_axis));
        let r = x.hypot(y);
        let u = y.atan2(x);
        match self {
            Self::Cylinder => (DVec2::new(u, z), false),
            Self::Cone => {
                let singular = r < 1e-6;
                (DVec2::new(u, if singular { 0.0 } else { z }), singular)
            }
            Self::Sphere { radius } => {
                if r < 1e-6 * radius.max(1.0) {
                    (DVec2::new(u, FRAC_PI_2.copysign(z)), true)
                } else {
                    (DVec2::new(u, (z / radius).clamp(-1.0, 1.0).asin()), false)
                }
            }
            Self::Torus { major } => (DVec2::new(u, z.atan2(r - major)), false),
        }
    }
}

/// Boundary loop unwrapped into continuous `(u, v)`.
struct UvLoop {
    /// For a winding loop the first point is repeated at the end, offset by the full turn.
    pts: Vec<DVec2>,
    /// Net turns in `u` and `v`; both zero for a loop that closes in the parameter plane.
    turns: [i32; 2],
}

impl UvLoop {
    fn winds(&self) -> bool {
        self.turns != [0, 0]
    }

    /// Moves the start of a loop winding along `axis` to point `k`, keeping it continuous.
    fn rotate_start(&mut self, axis: usize, k: usize) {
        let n = self.pts.len() - 1;
        let period = f64::from(self.turns[axis]) * TAU;
        let rotated = (0..=n)
            .map(|i| {
                let mut p = self.pts[(k + i) % n];
                p[axis] += period * ((k + i) / n) as f64;
                p
            })
            .collect();
        self.pts = rotated;
    }

    fn reverse(&mut self) {
        self.pts.reverse();
        self.turns = self.turns.map(|t| -t);
    }
}

fn wrap_pi(a: f64) -> f64 {
    a - (a / TAU).round() * TAU
}

fn uv_bounds(pts: &[DVec2]) -> (DVec2, DVec2) {
    pts.iter().fold(
        (DVec2::splat(f64::INFINITY), DVec2::splat(f64::NEG_INFINITY)),
        |(lo, hi), &p| (lo.min(p), hi.max(p)),
    )
}

fn shift_uv(outer: &mut [DVec2], inners: &mut [Vec<DVec2>], by: DVec2) {
    for p in outer.iter_mut().chain(inners.iter_mut().flatten()) {
        *p += by;
    }
}

fn loop_span_sq(pts: &[DVec3]) -> f64 {
    let (lo, hi) = pts.iter().fold(
        (DVec3::splat(f64::INFINITY), DVec3::splat(f64::NEG_INFINITY)),
        |(lo, hi), &p| (lo.min(p), hi.max(p)),
    );
    (hi - lo).length_squared()
}

/// Unwraps one 3D loop. `ccw` states that the face interior lies to the left of the loop when
/// looking against the natural surface normal, which decides which way `u` jumps across a pole.
fn unwrap_periodic_loop(kind: PeriodicKind, ax: Axis3, pts: &[DVec3], ccw: bool) -> Option<UvLoop> {
    let raw: Vec<(DVec2, bool)> = pts.iter().map(|&p| kind.project(ax, p)).collect();
    let n = raw.len();
    let start = raw.iter().position(|&(_, singular)| !singular)?;
    let first = raw[start].0;
    let mut out = vec![first];
    let mut prev = first;
    let mut pole_v: Option<f64> = None;
    for i in 1..=n {
        let (p, singular) = raw[(start + i) % n];
        if singular {
            pole_v = Some(p.y);
            continue;
        }
        let mut du = wrap_pi(p.x - prev.x);
        if let Some(v) = pole_v.take() {
            // The interior is west of a northbound path and east of a southbound one.
            let mut positive = (v > 0.0) != ccw;
            if du.abs() < 1e-6 {
                // In and out along one seam: undo the turn already made, if there was one.
                du = 0.0;
                let made = prev.x - first.x;
                if made.abs() > PI {
                    positive = made < 0.0;
                }
            }
            if positive && du <= 0.0 {
                du += TAU;
            } else if !positive && du >= 0.0 {
                du -= TAU;
            }
            out.push(DVec2::new(prev.x, v));
            out.push(DVec2::new(prev.x + du, v));
        }
        let v = if matches!(kind, PeriodicKind::Torus { .. }) {
            prev.y + wrap_pi(p.y - prev.y)
        } else {
            p.y
        };
        prev = DVec2::new(prev.x + du, v);
        out.push(prev);
    }
    let turns = [
        ((prev.x - first.x) / TAU).round() as i32,
        ((prev.y - first.y) / TAU).round() as i32,
    ];
    if turns == [0, 0] {
        out.pop();
    }
    Some(UvLoop { pts: out, turns })
}

/// Projects the boundary loops of a periodic face into one closed outer `(u, v)` polygon plus holes.
///
/// Faces written without a seam edge have boundary loops that wind around the surface. Two such
/// loops are joined into a band, and a single one is closed over the pole or apex it surrounds.
/// With no loops at all, the whole closed surface is returned.
fn periodic_face_uv(
    kind: PeriodicKind,
    ax: Axis3,
    loops: &[Vec<DVec3>],
    ccw: bool,
) -> Option<(Vec<DVec2>, Vec<Vec<DVec2>>)> {
    let mut uv: Vec<UvLoop> = loops
        .iter()
        .filter_map(|l| unwrap_periodic_loop(kind, ax, l, ccw))
        .collect();
    if uv.is_empty() {
        let (v0, v1) = match kind {
            PeriodicKind::Sphere { .. } => (-FRAC_PI_2, FRAC_PI_2),
            PeriodicKind::Torus { .. } => (0.0, TAU),
            PeriodicKind::Cylinder | PeriodicKind::Cone => return None,
        };
        let full = vec![
            DVec2::new(0.0, v0),
            DVec2::new(TAU, v0),
            DVec2::new(TAU, v1),
            DVec2::new(0.0, v1),
        ];
        return Some((full, Vec::new()));
    }

    let mut outer = uv.remove(uv.iter().position(UvLoop::winds).unwrap_or(0));
    if outer.winds() {
        let axis = usize::from(outer.turns[0] == 0);
        let partner = uv
            .iter()
            .position(|l| l.turns[axis].abs() == outer.turns[axis].abs() && l.turns[1 - axis] == 0)
            .map(|i| uv.remove(i));

        // Put the artificial seam where it does not cross a hole.
        let hole_spans: Vec<(f64, f64)> = uv
            .iter()
            .map(|l| {
                let (lo, hi) = uv_bounds(&l.pts);
                (0.5 * (lo[axis] + hi[axis]), 0.5 * (hi[axis] - lo[axis]))
            })
            .collect();
        let clear = |p: &DVec2| {
            hole_spans
                .iter()
                .all(|&(mid, half)| wrap_pi(p[axis] - mid).abs() > half + 1e-9)
        };
        if let Some(k) = outer.pts.iter().position(clear)
            && k + 1 < outer.pts.len()
        {
            outer.rotate_start(axis, k);
        }

        let forward = outer.turns[axis] > 0;
        let (seam_start, seam_end) = (outer.pts[0], *outer.pts.last()?);
        if let Some(mut other) = partner {
            if (other.turns[axis] > 0) == forward {
                other.reverse();
            }
            let dist = |p: &DVec2| wrap_pi(p[axis] - seam_end[axis]).abs();
            let k = (0..other.pts.len() - 1)
                .min_by(|&a, &b| dist(&other.pts[a]).total_cmp(&dist(&other.pts[b])))?;
            other.rotate_start(axis, k);
            let mut by = DVec2::ZERO;
            by[axis] = ((seam_end[axis] - other.pts[0][axis]) / TAU).round() * TAU;
            if matches!(kind, PeriodicKind::Torus { .. }) {
                // Either side of the torus joins the two loops; the interior is on the left.
                let cross = 1 - axis;
                let gap = other.pts[0][cross] - seam_end[cross];
                let positive = (forward == ccw) == (axis == 0);
                by[cross] = if positive {
                    gap.rem_euclid(TAU) - gap
                } else {
                    -(-gap).rem_euclid(TAU) - gap
                };
            }
            outer.pts.extend(other.pts.iter().map(|&p| p + by));
        } else {
            let close_v = match kind {
                PeriodicKind::Sphere { .. } if forward == ccw => FRAC_PI_2,
                PeriodicKind::Sphere { .. } => -FRAC_PI_2,
                PeriodicKind::Cone => 0.0,
                PeriodicKind::Cylinder | PeriodicKind::Torus { .. } => return None,
            };
            outer.pts.push(DVec2::new(seam_end.x, close_v));
            outer.pts.push(DVec2::new(seam_start.x, close_v));
        }
    }

    // Bring every hole onto the same turn as the outer polygon.
    let (lo, hi) = uv_bounds(&outer.pts);
    let mid = (lo + hi) * 0.5;
    let holes = uv
        .into_iter()
        .map(|l| {
            let (hlo, hhi) = uv_bounds(&l.pts);
            let d = mid - (hlo + hhi) * 0.5;
            let by = DVec2::new(
                (d.x / TAU).round() * TAU,
                if matches!(kind, PeriodicKind::Torus { .. }) {
                    (d.y / TAU).round() * TAU
                } else {
                    0.0
                },
            );
            l.pts.into_iter().map(|p| p + by).collect()
        })
        .collect();
    Some((outer.pts, holes))
}

/// Warm-started 2D Gauss-Newton closest-point projection of `target` onto a `NurbsSurface`.
fn project_point_onto_nurbs(nurbs: &NurbsSurface, target: DVec3, hint: Option<DVec2>) -> DVec2 {
    let (u0, u1) = nurbs.domain_u();
    let (v0, v1) = nurbs.domain_v();

    let newton_from = |mut u: f64, mut v: f64| -> (DVec2, f64) {
        for _ in 0..14 {
            let e = nurbs.evaluate(u, v);
            let r = e.point - target;
            if r.length_squared() < 1e-22 {
                break;
            }
            let a = e.du.dot(e.du) + 1e-12;
            let b = e.du.dot(e.dv);
            let c = e.dv.dot(e.dv) + 1e-12;
            let det = a * c - b * b;
            if det.abs() < 1e-24 {
                break;
            }
            let ru = -e.du.dot(r);
            let rv = -e.dv.dot(r);
            let du = (c * ru - b * rv) / det;
            let dv = (-b * ru + a * rv) / det;
            u = (u + du.clamp(-0.2 * (u1 - u0), 0.2 * (u1 - u0))).clamp(u0, u1);
            v = (v + dv.clamp(-0.2 * (v1 - v0), 0.2 * (v1 - v0))).clamp(v0, v1);
        }
        let err = (nurbs.evaluate(u, v).point - target).length_squared();
        (DVec2::new(u, v), err)
    };

    // Prefer continuous warm start first (preserves closed-seam v=0 vs v=1 continuity!)
    if let Some(h) = hint {
        let (uv, err2) = newton_from(h.x, h.y);
        if err2 < 1e-8 {
            return uv;
        }
    }

    // Global 10x10 coarse grid search fallback
    let mut best_uv = DVec2::new(0.5 * (u0 + u1), 0.5 * (v0 + v1));
    let mut best_d2 = f64::INFINITY;
    for iu in 0..=10 {
        let u = u0 + (u1 - u0) * (iu as f64) / 10.0;
        for iv in 0..=10 {
            let v = v0 + (v1 - v0) * (iv as f64) / 10.0;
            let d2 = (nurbs.evaluate(u, v).point - target).length_squared();
            if d2 < best_d2 {
                best_d2 = d2;
                best_uv = DVec2::new(u, v);
            }
        }
    }
    newton_from(best_uv.x, best_uv.y).0
}

/// Reconstructs a single STEP `ADVANCED_FACE` or `FACE_SURFACE` (planar, analytic curved, or
/// rational NURBS, with outer AND inner hole loops, plus seamless 2-cap-loop cylinders/cones)
/// into `TrimmedBRep`. `flipped` reverses the face, for faces of a reversed `ORIENTED_CLOSED_SHELL`.
fn reconstruct_trimmed_face(
    entities: &HashMap<usize, StepEntity>,
    af_id: usize,
    flipped: bool,
    units: &StepUnits,
    tf: RigidTf,
    tbrep: &mut TrimmedBRep,
) -> Option<TrimmedFaceId> {
    let ent = entities.get(&af_id)?;
    let af_args = ent
        .find_part("ADVANCED_FACE")
        .or_else(|| ent.find_part("FACE_SURFACE"))?;
    let bounds = af_args.get(1)?.as_list()?;
    let surf_id = af_args.get(2)?.as_ref()?;
    let same_sense = af_args.get(3).and_then(StepVal::as_bool).unwrap_or(true);
    let surf_ent = entities.get(&surf_id)?;
    let scale = units.length_scale_to_mm;

    // Extract outer and inner 3D loops (skipping pole VERTEX_LOOP bounds gracefully)
    let mut explicit_outer: Option<Vec<DVec3>> = None;
    let mut other_loops: Vec<Vec<DVec3>> = Vec::new();
    let mut unreadable_bound = false;
    for b_ref in bounds {
        let Some(bid) = b_ref.as_ref() else {
            continue;
        };
        let Some(b_ent) = entities.get(&bid) else {
            continue;
        };
        let (is_outer, b_args) = if let Some(a) = b_ent.find_part("FACE_OUTER_BOUND") {
            (true, a)
        } else if let Some(a) = b_ent.find_part("FACE_BOUND") {
            (false, a)
        } else {
            continue;
        };
        let Some(loop_id) = b_args.get(1).and_then(StepVal::as_ref) else {
            continue;
        };
        let bound_sense = b_args.get(2).and_then(StepVal::as_bool).unwrap_or(true);
        if let Some(pts) = extract_edge_loop_3d(entities, loop_id, bound_sense, scale, tf) {
            if is_outer && explicit_outer.is_none() {
                explicit_outer = Some(pts);
            } else {
                other_loops.push(pts);
            }
        } else if entities
            .get(&loop_id)
            .is_none_or(|l| l.find_part("VERTEX_LOOP").is_none())
        {
            unreadable_bound = true;
        }
    }

    // Keep the outer loop first. Without an explicit FACE_OUTER_BOUND it is the largest loop.
    // The list stays empty for a closed face bounded only by a VERTEX_LOOP (e.g. a full sphere).
    let mut all_loops = other_loops;
    if let Some(outer) = explicit_outer {
        all_loops.insert(0, outer);
    } else if let Some(best_i) = (0..all_loops.len()).max_by(|&a, &b| {
        loop_span_sq(&all_loops[a]).total_cmp(&loop_span_sq(&all_loops[b]))
    }) {
        all_loops.swap(0, best_i);
    }
    let (outer_3d, inners_3d): (&[DVec3], &[Vec<DVec3>]) = match all_loops.split_first() {
        Some((o, rest)) => (o, rest),
        None => (&[], &[]),
    };
    let is_closed_surface = surf_ent.find_part("SPHERICAL_SURFACE").is_some()
        || surf_ent.find_part("TOROIDAL_SURFACE").is_some();
    if outer_3d.is_empty() && (unreadable_bound || !is_closed_surface) {
        return None;
    }

    let mut add_face = |surf: SurfaceGeom, outer: Vec<DVec2>, inners: Vec<Vec<DVec2>>| {
        tbrep.add_trimmed_face_with_loops(
            surf,
            outer,
            inners,
            same_sense != flipped,
            FeatureId(0),
            ProvenanceOp::Created,
            Vec::new(),
            "step_imported_trimmed_face",
        )
    };

    let rotate_axis_xy = |ax: Axis3, theta: f64| -> Axis3 {
        let (s, c) = theta.sin_cos();
        Axis3 {
            origin: ax.origin,
            x_axis: c * ax.x_axis + s * ax.y_axis,
            y_axis: -s * ax.x_axis + c * ax.y_axis,
            z_axis: ax.z_axis,
        }
    };

    // Match underlying surface geometry and project 3D loops cleanly into surface UV space
    let (surf_geom, outer_uv, inners_uv) = if let Some(p_args) = surf_ent.find_part("PLANE") {
        let ax_id = p_args.get(1)?.as_ref()?;
        let ax = tf.apply_axis(resolve_axis3(entities, ax_id, scale)?);
        let proj = |pts: &[DVec3]| -> Vec<DVec2> {
            pts.iter()
                .map(|&p| {
                    let d = p - ax.origin;
                    DVec2::new(d.dot(ax.x_axis), d.dot(ax.y_axis))
                })
                .collect()
        };
        let o_uv = proj(outer_3d);
        let i_uvs: Vec<Vec<DVec2>> = inners_3d.iter().map(|l| proj(l)).collect();
        let u_min = o_uv.iter().map(|p| p.x).fold(f64::INFINITY, f64::min);
        let u_max = o_uv.iter().map(|p| p.x).fold(f64::NEG_INFINITY, f64::max);
        let v_min = o_uv.iter().map(|p| p.y).fold(f64::INFINITY, f64::min);
        let v_max = o_uv.iter().map(|p| p.y).fold(f64::NEG_INFINITY, f64::max);
        let plane = Plane {
            origin: ax.origin,
            x_axis: ax.x_axis,
            y_axis: ax.y_axis,
            u_range: (u_min, u_max),
            v_range: (v_min, v_max),
        };
        (SurfaceGeom::Plane(plane), o_uv, i_uvs)
    } else if let Some(c_args) = surf_ent.find_part("CYLINDRICAL_SURFACE") {
        let ax_id = c_args.get(1)?.as_ref()?;
        let radius = c_args.get(2)?.as_f64()? * scale;
        let ax0 = tf.apply_axis(resolve_axis3(entities, ax_id, scale)?);
        let (mut outer, mut inners) =
            periodic_face_uv(PeriodicKind::Cylinder, ax0, &all_loops, same_sense)?;
        let (lo, hi) = uv_bounds(&outer);
        shift_uv(&mut outer, &mut inners, -lo);
        let mut ax = rotate_axis_xy(ax0, lo.x);
        ax.origin += ax.z_axis * lo.y;
        let cyl = Cylinder::with_frame(ax, radius, (hi.y - lo.y).max(1e-3)).ok()?;
        (SurfaceGeom::Cylinder(cyl), outer, inners)
    } else if let Some(cone0) = resolve_conical_surface(entities, surf_ent, units, tf) {
        let (mut outer, mut inners) =
            periodic_face_uv(PeriodicKind::Cone, cone0.frame, &all_loops, same_sense)?;
        let (lo, hi) = uv_bounds(&outer);
        shift_uv(&mut outer, &mut inners, DVec2::new(-lo.x, 0.0));
        let ax = rotate_axis_xy(cone0.frame, lo.x);
        let cone = Cone::with_frame(ax, cone0.half_angle, hi.y.max(1e-3)).ok()?;
        (SurfaceGeom::Cone(cone), outer, inners)
    } else if let Some(s_args) = surf_ent.find_part("SPHERICAL_SURFACE") {
        let ax_id = s_args.get(1)?.as_ref()?;
        let radius = s_args.get(2)?.as_f64()? * scale;
        let ax0 = tf.apply_axis(resolve_axis3(entities, ax_id, scale)?);
        let (mut outer, mut inners) =
            periodic_face_uv(PeriodicKind::Sphere { radius }, ax0, &all_loops, same_sense)?;
        let (lo, _) = uv_bounds(&outer);
        shift_uv(&mut outer, &mut inners, DVec2::new(-lo.x, 0.0));
        let sph = Sphere::with_frame(rotate_axis_xy(ax0, lo.x), radius).ok()?;
        (SurfaceGeom::Sphere(sph), outer, inners)
    } else if let Some(tor0) = resolve_toroidal_surface(entities, surf_ent, scale, tf) {
        let kind = PeriodicKind::Torus {
            major: tor0.major_radius,
        };
        let (mut outer, mut inners) = periodic_face_uv(kind, tor0.frame, &all_loops, same_sense)?;
        let (lo, _) = uv_bounds(&outer);
        let v_turns = (lo.y / TAU + 1e-9).floor() * TAU;
        shift_uv(&mut outer, &mut inners, DVec2::new(-lo.x, -v_turns));
        let ax = rotate_axis_xy(tor0.frame, lo.x);
        let tor = Torus::with_frame(ax, tor0.major_radius, tor0.minor_radius).ok()?;
        (SurfaceGeom::Torus(tor), outer, inners)
    } else {
        let face_pts: Vec<DVec3> = all_loops.iter().flatten().copied().collect();
        if let Some(plane) = resolve_extruded_line_plane(entities, surf_ent, scale, tf, &face_pts) {
            let proj = |pts: &[DVec3]| -> Vec<DVec2> {
                pts.iter()
                    .map(|&p| {
                        let d = p - plane.origin;
                        DVec2::new(d.dot(plane.x_axis), d.dot(plane.y_axis))
                    })
                    .collect()
            };
            let o_uv = proj(outer_3d);
            let i_uvs: Vec<Vec<DVec2>> = inners_3d.iter().map(|l| proj(l)).collect();
            return Some(add_face(SurfaceGeom::Plane(plane), o_uv, i_uvs));
        }
        let nurbs = resolve_bspline_surface(entities, surf_ent, scale, tf, &face_pts)?;
        let proj_loop = |pts: &[DVec3]| -> Vec<DVec2> {
            let mut out = Vec::with_capacity(pts.len());
            let mut prev = None;
            for &p in pts {
                let uv = project_point_onto_nurbs(&nurbs, p, prev);
                out.push(uv);
                prev = Some(uv);
            }
            out
        };
        let o_uv = proj_loop(outer_3d);
        let i_uvs: Vec<Vec<DVec2>> = inners_3d.iter().map(|l| proj_loop(l)).collect();
        (SurfaceGeom::Nurbs(nurbs), o_uv, i_uvs)
    };

    Some(add_face(surf_geom, outer_uv, inners_uv))
}

/// STEP id of a shell face, and whether its shell reverses it.
type ShellFace = (usize, bool);

/// Resolves all shell IDs (`CLOSED_SHELL`, `OPEN_SHELL`, `ORIENTED_CLOSED_SHELL`) referenced
/// by a solid or surface-model entity (`MANIFOLD_SOLID_BREP`, `BREP_WITH_VOIDS`,
/// `SHELL_BASED_SURFACE_MODEL`, `FACE_BASED_SURFACE_MODEL`).
///
/// Each face carries a flag telling whether an `ORIENTED_CLOSED_SHELL` reverses it (void shells).
fn collect_shell_face_ids(
    entities: &HashMap<usize, StepEntity>,
    shell_id: usize,
) -> Vec<ShellFace> {
    let Some(ent) = entities.get(&shell_id) else {
        return Vec::new();
    };
    let (ent, flipped) = if let Some(ocs) = ent.find_part("ORIENTED_CLOSED_SHELL")
        && let Some(inner) = ocs.get(2).and_then(StepVal::as_ref).and_then(|id| entities.get(&id))
    {
        (inner, ocs.get(3).and_then(StepVal::as_bool) == Some(false))
    } else {
        (ent, false)
    };
    ent.find_part("CLOSED_SHELL")
        .or_else(|| ent.find_part("OPEN_SHELL"))
        .or_else(|| ent.find_part("CONNECTED_FACE_SET"))
        .and_then(|args| args.get(1))
        .and_then(StepVal::as_list)
        .map(|list| {
            list.iter()
                .filter_map(StepVal::as_ref)
                .map(|id| (id, flipped))
                .collect()
        })
        .unwrap_or_default()
}

/// Resolves assembly-level placement transforms (`ITEM_DEFINED_TRANSFORMATION` via
/// `REPRESENTATION_RELATIONSHIP_WITH_TRANSFORMATION`, and `MAPPED_ITEM` -> `REPRESENTATION_MAP`)
/// into a list of `(solid_or_shell_item_id, world_transform)` placements.
fn collect_assembly_item_placements(
    entities: &HashMap<usize, StepEntity>,
    sorted_ids: &[usize],
    scale: f64,
) -> HashMap<usize, Vec<RigidTf>> {
    // 1. Collect shape representations and their direct item lists
    let mut rep_items: HashMap<usize, Vec<usize>> = HashMap::new();
    for &id in sorted_ids {
        let ent = &entities[&id];
        let items_args = ent
            .find_part("ADVANCED_BREP_SHAPE_REPRESENTATION")
            .or_else(|| ent.find_part("MANIFOLD_SURFACE_SHAPE_REPRESENTATION"))
            .or_else(|| ent.find_part("SHAPE_REPRESENTATION"));
        if let Some(args) = items_args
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

/// Parses and reconstructs geometry and manifold solids from an ISO 10303-21 STEP AP242 string.
pub fn import_step_ap242(step_text: &str) -> Result<StepImportResult, StepImportError> {
    let data_slice = find_data_section(step_text).ok_or(StepImportError::MissingDataSection)?;
    let mut parser = Parser::new(data_slice);
    let (entities, skipped_entities) = parser.parse_data_entities()?;

    let mut sorted_ids: Vec<usize> = entities.keys().copied().collect();
    sorted_ids.sort_unstable();

    let units = detect_step_units(&entities, &sorted_ids);
    let scale = units.length_scale_to_mm;
    let item_placements = collect_assembly_item_placements(&entities, &sorted_ids, scale);

    let mut product_name = None;
    let mut nurbs_surfaces = Vec::new();
    let mut planes = Vec::new();
    let mut cylinders = Vec::new();
    let mut spheres = Vec::new();
    let mut cones = Vec::new();
    let mut tori = Vec::new();

    for &id in &sorted_ids {
        let ent = &entities[&id];
        if product_name.is_none()
            && let Some(args) = ent.find_part("PRODUCT")
            && let Some(name) = args.first().and_then(StepVal::as_str)
            && !name.is_empty()
        {
            product_name = Some(name.to_string());
        }
        if let Some(nurbs) = resolve_bspline_surface(&entities, ent, scale, RigidTf::IDENTITY, &[]) {
            nurbs_surfaces.push(nurbs);
        }
        if let Some(args) = ent.find_part("PLANE")
            && let Some(ax_id) = args.get(1).and_then(StepVal::as_ref)
            && let Some(ax) = resolve_axis3(&entities, ax_id, scale)
        {
            planes.push(Plane {
                origin: ax.origin,
                x_axis: ax.x_axis,
                y_axis: ax.y_axis,
                u_range: (-1.0, 1.0),
                v_range: (-1.0, 1.0),
            });
        }
        if let Some(args) = ent.find_part("CYLINDRICAL_SURFACE")
            && let Some(ax_id) = args.get(1).and_then(StepVal::as_ref)
            && let Some(r) = args.get(2).and_then(StepVal::as_f64)
            && let Some(ax) = resolve_axis3(&entities, ax_id, scale)
            && let Ok(cyl) = Cylinder::with_frame(ax, r * scale, 1.0)
        {
            cylinders.push(cyl);
        }
        if let Some(args) = ent.find_part("SPHERICAL_SURFACE")
            && let Some(ax_id) = args.get(1).and_then(StepVal::as_ref)
            && let Some(r) = args.get(2).and_then(StepVal::as_f64)
            && let Some(ax) = resolve_axis3(&entities, ax_id, scale)
            && let Ok(sph) = Sphere::with_frame(ax, r * scale)
        {
            spheres.push(sph);
        }
        if let Some(cone) = resolve_conical_surface(&entities, ent, &units, RigidTf::IDENTITY) {
            cones.push(cone);
        }
        if let Some(tor) = resolve_toroidal_surface(&entities, ent, scale, RigidTf::IDENTITY) {
            tori.push(tor);
        }
    }

    // Collect solid / surface-model bodies with their shell face lists & assembly placement transforms
    let mut solid_jobs: Vec<(usize, Vec<ShellFace>, RigidTf)> = Vec::new();
    let mut owned_shells = std::collections::HashSet::new();
    let mut assembly_instances = 0usize;

    for &id in &sorted_ids {
        let ent = &entities[&id];
        let mut face_ids: Vec<ShellFace> = Vec::new();
        if let Some(msb) = ent.find_part("MANIFOLD_SOLID_BREP")
            && let Some(shell_id) = msb.get(1).and_then(StepVal::as_ref)
        {
            owned_shells.insert(shell_id);
            face_ids.extend(collect_shell_face_ids(&entities, shell_id));
        } else if let Some(bwv) = ent.find_part("BREP_WITH_VOIDS") {
            if let Some(outer_sh) = bwv.get(1).and_then(StepVal::as_ref) {
                owned_shells.insert(outer_sh);
                face_ids.extend(collect_shell_face_ids(&entities, outer_sh));
            }
            if let Some(voids) = bwv.get(2).and_then(StepVal::as_list) {
                for vref in voids {
                    if let Some(vsh) = vref.as_ref() {
                        owned_shells.insert(vsh);
                        owned_shells.extend(
                            entities
                                .get(&vsh)
                                .and_then(|e| e.find_part("ORIENTED_CLOSED_SHELL"))
                                .and_then(|a| a.get(2))
                                .and_then(StepVal::as_ref),
                        );
                        face_ids.extend(collect_shell_face_ids(&entities, vsh));
                    }
                }
            }
        } else if let Some(sbsm) = ent
            .find_part("SHELL_BASED_SURFACE_MODEL")
            .or_else(|| ent.find_part("FACE_BASED_SURFACE_MODEL"))
            && let Some(shells) = sbsm.get(1).and_then(StepVal::as_list)
        {
            for sref in shells {
                if let Some(sh) = sref.as_ref() {
                    owned_shells.insert(sh);
                    face_ids.extend(collect_shell_face_ids(&entities, sh));
                }
            }
        }

        if !face_ids.is_empty() {
            if let Some(tfs) = item_placements.get(&id)
                && !tfs.is_empty()
            {
                for &tf in tfs {
                    if !tf.is_identity() || tfs.len() > 1 {
                        assembly_instances += 1;
                    }
                    solid_jobs.push((id, face_ids.clone(), tf));
                }
            } else {
                solid_jobs.push((id, face_ids, RigidTf::IDENTITY));
            }
        }
    }

    // Reconstruct ALL hybrid analytic/NURBS `ADVANCED_FACE`/`FACE_SURFACE` entities into `TrimmedBRep`!
    let mut trimmed_brep = TrimmedBRep::new();
    let mut trimmed_faces = Vec::new();
    let mut trimmed_bodies: Vec<Vec<TrimmedFaceId>> = Vec::new();
    let mut dropped_faces = 0usize;
    let mut add_body = |face_ids: &[ShellFace], tf: RigidTf| {
        let mut body = Vec::with_capacity(face_ids.len());
        for &(af_id, flipped) in face_ids {
            match reconstruct_trimmed_face(&entities, af_id, flipped, &units, tf, &mut trimmed_brep) {
                Some(tfid) => body.push(tfid),
                None => dropped_faces += 1,
            }
        }
        if !body.is_empty() {
            trimmed_faces.extend_from_slice(&body);
            trimmed_bodies.push(body);
        }
    };
    for (_id, face_ids, tf) in &solid_jobs {
        add_body(face_ids, *tf);
    }
    // Also capture standalone `CLOSED_SHELL` / `OPEN_SHELL` entities not already inside a solid job
    let mut seen_loose_af = std::collections::HashSet::new();
    for &id in &sorted_ids {
        if owned_shells.contains(&id) {
            continue;
        }
        let ent = &entities[&id];
        if ent.find_part("CLOSED_SHELL").is_some() || ent.find_part("OPEN_SHELL").is_some() {
            let mut face_ids = collect_shell_face_ids(&entities, id);
            face_ids.retain(|&(af_id, _)| seen_loose_af.insert(af_id));
            add_body(&face_ids, RigidTf::IDENTITY);
        }
    }

    // Reconstruct MANIFOLD_SOLID_BREP / BREP_WITH_VOIDS solids into `BRep` (with assembly instances
    // and curved edge sampling for CIRCLE, ELLIPSE, B_SPLINE_CURVE*, POLYLINE!)
    let mut brep = BRep::new();
    let mut solids = Vec::new();

    let newell_normal = |pts: &[DVec3]| -> DVec3 {
        let mut n = DVec3::ZERO;
        for i in 0..pts.len() {
            let a = pts[i];
            let b = pts[(i + 1) % pts.len()];
            n.x += (a.y - b.y) * (a.z + b.z);
            n.y += (a.z - b.z) * (a.x + b.x);
            n.z += (a.x - b.x) * (a.y + b.y);
        }
        if n.length_squared() > 1e-18 {
            n.normalize()
        } else {
            DVec3::Z
        }
    };

    for (job_idx, (owner_id, face_ids, tf)) in solid_jobs.iter().enumerate() {
        let owner_ent = &entities[owner_id];
        if owner_ent.find_part("MANIFOLD_SOLID_BREP").is_none()
            && owner_ent.find_part("BREP_WITH_VOIDS").is_none()
        {
            continue;
        }
        let mut vp_to_vid: HashMap<usize, VertexId> = HashMap::new();
        let mut curved_edge_interior: HashMap<usize, Vec<VertexId>> = HashMap::new();
        let _ = job_idx;

        let mut solid_faces = Vec::new();
        for &(af_id, flipped) in face_ids {
            let Some(af_ent) = entities.get(&af_id) else {
                continue;
            };
            let Some(af_args) = af_ent
                .find_part("ADVANCED_FACE")
                .or_else(|| af_ent.find_part("FACE_SURFACE"))
            else {
                continue;
            };
            let Some(bounds) = af_args.get(1).and_then(StepVal::as_list) else {
                continue;
            };
            let same_sense = af_args.get(3).and_then(StepVal::as_bool).unwrap_or(true);

            // Extract plane normal if available
            let face_normal_opt = af_args
                .get(2)
                .and_then(StepVal::as_ref)
                .and_then(|sid| entities.get(&sid))
                .and_then(|se| se.find_part("PLANE"))
                .and_then(|pa| pa.get(1))
                .and_then(StepVal::as_ref)
                .and_then(|ax| resolve_axis3(&entities, ax, scale))
                .map(|ax| tf.apply_axis(ax).z_axis * if same_sense != flipped { 1.0 } else { -1.0 });

            // Extract ALL bounds: FACE_OUTER_BOUND + FACE_BOUND
            let mut explicit_outer: Option<Vec<VertexId>> = None;
            let mut other_loops: Vec<Vec<VertexId>> = Vec::new();

            for b_ref in bounds {
                let Some(bid) = b_ref.as_ref() else {
                    continue;
                };
                let Some(b_ent) = entities.get(&bid) else {
                    continue;
                };
                let (is_outer, b_args) = if let Some(a) = b_ent.find_part("FACE_OUTER_BOUND") {
                    (true, a)
                } else if let Some(a) = b_ent.find_part("FACE_BOUND") {
                    (false, a)
                } else {
                    continue;
                };
                let Some(loop_id) = b_args.get(1).and_then(StepVal::as_ref) else {
                    continue;
                };
                let bound_sense = b_args.get(2).and_then(StepVal::as_bool).unwrap_or(true);
                let Some(el_args) = entities.get(&loop_id).and_then(|e| e.find_part("EDGE_LOOP")) else {
                    continue;
                };
                let Some(oe_list) = el_args.get(1).and_then(StepVal::as_list) else {
                    continue;
                };

                let mut loop_vids: Vec<VertexId> = Vec::new();
                for oe_ref in oe_list {
                    let Some(oe_id) = oe_ref.as_ref() else {
                        continue;
                    };
                    let Some(oe_args) = entities.get(&oe_id).and_then(|e| e.find_part("ORIENTED_EDGE")) else {
                        continue;
                    };
                    let Some(ec_id) = oe_args.get(3).and_then(StepVal::as_ref) else {
                        continue;
                    };
                    let oe_sense = oe_args.get(4).and_then(StepVal::as_bool).unwrap_or(true);
                    let Some(ec_args) = entities.get(&ec_id).and_then(|e| e.find_part("EDGE_CURVE")) else {
                        continue;
                    };
                    let start_vp = ec_args.get(1).and_then(StepVal::as_ref);
                    let end_vp = ec_args.get(2).and_then(StepVal::as_ref);
                    let ec_geom_id = ec_args.get(3).and_then(StepVal::as_ref);
                    let ec_same_sense = ec_args.get(4).and_then(StepVal::as_bool).unwrap_or(true);

                    let chosen_vp = if oe_sense { start_vp } else { end_vp };
                    if let Some(vp_id) = chosen_vp {
                        let vid = *vp_to_vid.entry(vp_id).or_insert_with(|| {
                            let pt = resolve_vertex_point(&entities, vp_id, scale, *tf)
                                .unwrap_or(DVec3::ZERO);
                            brep.vertices.insert(Vertex { point: pt })
                        });
                        loop_vids.push(vid);
                    }

                    // Sample CIRCLE, ELLIPSE, B_SPLINE_CURVE*, POLYLINE edge curves into shared
                    // interior vertices (cached per ec_id so adjacent faces stay 100% manifold!)
                    if let Some(gid) = ec_geom_id {
                        let interior = curved_edge_interior.entry(ec_id).or_insert_with(|| {
                            let Some(pts) = sample_edge_curve_geom_3d(
                                &entities,
                                gid,
                                start_vp,
                                end_vp,
                                ec_same_sense,
                                scale,
                                *tf,
                            ) else {
                                return Vec::new();
                            };
                            if pts.len() <= 2 {
                                return Vec::new();
                            }
                            pts[1..pts.len() - 1]
                                .iter()
                                .map(|&pt| brep.vertices.insert(Vertex { point: pt }))
                                .collect()
                        });
                        if !interior.is_empty() {
                            if oe_sense {
                                loop_vids.extend(interior.iter().copied());
                            } else {
                                loop_vids.extend(interior.iter().rev().copied());
                            }
                        }
                    }
                }
                if bound_sense == flipped {
                    loop_vids.reverse();
                }
                if loop_vids.len() >= 3 {
                    if is_outer && explicit_outer.is_none() {
                        explicit_outer = Some(loop_vids);
                    } else {
                        other_loops.push(loop_vids);
                    }
                }
            }

            // Pick outer loop (explicit FACE_OUTER_BOUND, or largest-perimeter FACE_BOUND fallback)
            let (outer_vids, hole_loops) = if let Some(outer) = explicit_outer {
                (outer, other_loops)
            } else if !other_loops.is_empty() {
                let mut best_i = 0usize;
                let mut best_span = -1.0_f64;
                for (i, lv) in other_loops.iter().enumerate() {
                    let mut mn = DVec3::splat(f64::INFINITY);
                    let mut mx = DVec3::splat(f64::NEG_INFINITY);
                    for &v in lv {
                        if let Some(vt) = brep.vertices.get(v) {
                            mn = mn.min(vt.point);
                            mx = mx.max(vt.point);
                        }
                    }
                    let span = (mx - mn).length_squared();
                    if span > best_span {
                        best_span = span;
                        best_i = i;
                    }
                }
                let outer = other_loops.remove(best_i);
                (outer, other_loops)
            } else {
                continue;
            };

            let outer_pts: Vec<DVec3> = outer_vids
                .iter()
                .filter_map(|&v| brep.vertices.get(v).map(|vt| vt.point))
                .collect();
            if outer_pts.len() < 3 {
                continue;
            }
            let p0 = outer_pts[0];
            let poly_n = newell_normal(&outer_pts);
            let normal = face_normal_opt.unwrap_or(poly_n);
            let plane = Plane::from_origin_normal(p0, normal).unwrap_or(Plane {
                origin: p0,
                x_axis: DVec3::X,
                y_axis: DVec3::Y,
                u_range: (-1.0, 1.0),
                v_range: (-1.0, 1.0),
            });

            if hole_loops.is_empty() {
                let centroid = outer_pts.iter().copied().fold(DVec3::ZERO, |a, b| a + b)
                    / (outer_pts.len() as f64);
                let tag = brep.provenance.record(
                    FeatureId(0),
                    ProvenanceOp::Created,
                    Vec::new(),
                    None,
                    "step_imported_face",
                    centroid,
                    normal,
                );
                let fid = brep.faces.insert(Face {
                    vertices: outer_vids,
                    normal,
                    surface: SurfaceGeom::Plane(plane),
                    tag,
                    surface_group: 0,
                });
                brep.provenance.bind_face(tag, fid);
                solid_faces.push(fid);
            } else {
                // Planar face with inner hole bounds -> conforming 2D CDT triangulation referencing
                // the EXACT shared boundary `VertexId`s so adjacent walls stay 100% manifold!
                let ref_v = if normal.x.abs() < 0.9 { DVec3::X } else { DVec3::Y };
                let u_ax = (ref_v - ref_v.dot(normal) * normal).normalize();
                let v_ax = normal.cross(u_ax).normalize();
                let to_2d = |p: DVec3| DVec2::new((p - p0).dot(u_ax), (p - p0).dot(v_ax));

                let mut outer_2d: Vec<DVec2> = outer_pts.iter().map(|&p| to_2d(p)).collect();
                let mut outer_area = 0.0;
                for i in 0..outer_2d.len() {
                    let a = outer_2d[i];
                    let b = outer_2d[(i + 1) % outer_2d.len()];
                    outer_area += a.x * b.y - b.x * a.y;
                }
                if outer_area < 0.0 {
                    outer_2d.reverse();
                }

                let mut holes_2d: Vec<Vec<DVec2>> = Vec::with_capacity(hole_loops.len());
                let mut all_boundary_vids: Vec<(DVec2, VertexId)> = outer_vids
                    .iter()
                    .filter_map(|&v| brep.vertices.get(v).map(|vt| (to_2d(vt.point), v)))
                    .collect();

                for hl in &hole_loops {
                    let mut h2: Vec<DVec2> = Vec::with_capacity(hl.len());
                    for &v in hl {
                        if let Some(vt) = brep.vertices.get(v) {
                            let p2 = to_2d(vt.point);
                            h2.push(p2);
                            all_boundary_vids.push((p2, v));
                        }
                    }
                    if h2.len() >= 3 {
                        holes_2d.push(h2);
                    }
                }

                let cdt = constrained_delaunay_2d(&outer_2d, &holes_2d, &[], 1e-6);
                let mut cdt_vids: Vec<VertexId> = Vec::with_capacity(cdt.vertices.len());
                for &p2 in &cdt.vertices {
                    if let Some(&(_, vid)) = all_boundary_vids
                        .iter()
                        .find(|(bp, _)| (*bp - p2).length() < 1e-5)
                    {
                        cdt_vids.push(vid);
                    } else {
                        let p3 = p0 + u_ax * p2.x + v_ax * p2.y;
                        cdt_vids.push(brep.vertices.insert(Vertex { point: p3 }));
                    }
                }

                for [ia, ib, ic] in cdt.triangles {
                    let mut tri_vids = vec![cdt_vids[ia], cdt_vids[ib], cdt_vids[ic]];
                    let pa = brep.vertices.get(tri_vids[0]).map(|v| v.point).unwrap_or(p0);
                    let pb = brep.vertices.get(tri_vids[1]).map(|v| v.point).unwrap_or(p0);
                    let pc = brep.vertices.get(tri_vids[2]).map(|v| v.point).unwrap_or(p0);
                    let tn = (pb - pa).cross(pc - pa);
                    if tn.length_squared() < 1e-18 {
                        continue;
                    }
                    if tn.dot(normal) < 0.0 {
                        tri_vids.swap(1, 2);
                    }
                    let centroid = (pa + pb + pc) / 3.0;
                    let tag = brep.provenance.record(
                        FeatureId(0),
                        ProvenanceOp::Created,
                        Vec::new(),
                        None,
                        "step_imported_holed_face",
                        centroid,
                        normal,
                    );
                    let fid = brep.faces.insert(Face {
                        vertices: tri_vids,
                        normal,
                        surface: SurfaceGeom::Plane(plane),
                        tag,
                        surface_group: 0,
                    });
                    brep.provenance.bind_face(tag, fid);
                    solid_faces.push(fid);
                }
            }
        }

        if !solid_faces.is_empty() {
            solids.push(brep.solids.insert(Solid { faces: solid_faces }));
        }
    }

    Ok(StepImportResult {
        product_name,
        unit_name: units.unit_name,
        length_scale_to_mm: units.length_scale_to_mm,
        assembly_instances,
        skipped_entities,
        entity_count: entities.len(),
        nurbs_surfaces,
        planes,
        cylinders,
        spheres,
        cones,
        tori,
        brep,
        solids,
        trimmed_brep,
        trimmed_faces,
        trimmed_bodies,
        dropped_faces,
    })
}

#[cfg(test)]
mod tests {
    use kernel_brep::{BooleanOp, boolean_op};
    use kernel_geom::{BezierSurface, ParametricSurface};

    use crate::step_ap242::{
        export_bezier_surfaces_step, export_brep_solid_step, export_nurbs_surfaces_step,
    };

    use super::*;

    #[test]
    fn step_ap242_roundtrip_bezier_and_rational_nurbs_lossless() {
        // 1. Single-span Class-A BezierSurface round-trip
        let mut grid = Vec::new();
        for i in 0..=3 {
            for j in 0..=3 {
                let u = i as f64 / 3.0;
                let v = j as f64 / 3.0;
                grid.push(DVec3::new(4.0 * u, 3.0 * v, 0.5 * (u * 3.0).sin() + 0.2 * v * v));
            }
        }
        let bez = BezierSurface::new(3, 3, grid).unwrap();
        let step_bez = export_bezier_surfaces_step("bez_rt", &[&bez]);
        let imp_bez = import_step_ap242(&step_bez).unwrap();
        assert_eq!(imp_bez.nurbs_surfaces.len(), 1);
        for iu in 0..=4 {
            for iv in 0..=4 {
                let u = iu as f64 / 4.0;
                let v = iv as f64 / 4.0;
                let p_orig = bez.evaluate(u, v).point;
                let p_imp = imp_bez.nurbs_surfaces[0].evaluate(u, v).point;
                assert!((p_orig - p_imp).length() < 1e-10);
            }
        }

        // 2. Rational NURBS surface with non-unit weights (exact quarter-cylinder) round-trip
        let w = std::f64::consts::FRAC_1_SQRT_2;
        let pts = vec![
            DVec3::new(2.0, 0.0, 0.0),
            DVec3::new(2.0, 0.0, 3.0),
            DVec3::new(2.0, 2.0, 0.0),
            DVec3::new(2.0, 2.0, 3.0),
            DVec3::new(0.0, 2.0, 0.0),
            DVec3::new(0.0, 2.0, 3.0),
        ];
        let weights = vec![1.0, 1.0, w, w, 1.0, 1.0];
        let cyl_nurbs = NurbsSurface::new(
            2,
            1,
            vec![0.0, 0.0, 0.0, 1.0, 1.0, 1.0],
            vec![0.0, 0.0, 1.0, 1.0],
            3,
            2,
            &pts,
            &weights,
        )
        .unwrap();
        let step_nurbs = export_nurbs_surfaces_step("nurbs_rt", &[&cyl_nurbs]);
        let imp_nurbs = import_step_ap242(&step_nurbs).unwrap();
        assert_eq!(imp_nurbs.nurbs_surfaces.len(), 1);
        for iu in 0..=4 {
            for iv in 0..=4 {
                let u = iu as f64 / 4.0;
                let v = iv as f64 / 4.0;
                let p_orig = cyl_nurbs.evaluate(u, v).point;
                let p_imp = imp_nurbs.nurbs_surfaces[0].evaluate(u, v).point;
                assert!((p_orig - p_imp).length() < 1e-10);
            }
        }
    }

    #[test]
    fn step_ap242_roundtrip_boolean_solid_preserves_closed_manifold_and_euler_chi() {
        let mut brep = BRep::new();
        let box_a = brep.create_box(DVec3::ZERO, DVec3::new(4.0, 4.0, 4.0), FeatureId(1));
        let box_b = brep.create_box(
            DVec3::new(2.0, 2.0, 2.0),
            DVec3::new(5.0, 5.0, 5.0),
            FeatureId(2),
        );
        let diff = boolean_op(&mut brep, box_a, box_b, BooleanOp::Difference, FeatureId(3)).unwrap();
        let orig_rep = brep.validate_solid(diff);

        let step = export_brep_solid_step("bool_diff_rt", &brep, diff);
        let imp = import_step_ap242(&step).unwrap();
        assert_eq!(imp.solids.len(), 1);
        let imp_rep = imp.brep.validate_solid(imp.solids[0]);
        assert!(imp_rep.is_closed_manifold);
        assert_eq!(imp_rep.unmatched_half_edges, 0);
        assert_eq!(imp_rep.euler_characteristic, 2);
        assert_eq!(imp_rep.face_count, orig_rep.face_count);
    }

    #[test]
    fn step_reader_handles_face_bound_inner_holes_and_circle_edges() {
        // Synthetic ISO 10303-21 STEP AP242 face: 6x6 square outer bound + radius-1.5 CIRCLE inner FACE_BOUND hole!
        let step = r#"ISO-10303-21;
HEADER;
FILE_DESCRIPTION(('Hole plate test'),'2;1');
FILE_NAME('plate.step','2026-12-03',(''),(''),'','','');
FILE_SCHEMA(('AP242_MANAGED_MODEL_BASED_3D_ENGINEERING_MIM_LF'));
ENDSEC;
DATA;
#1 = CARTESIAN_POINT('',(0.0,0.0,0.0));
#2 = CARTESIAN_POINT('',(6.0,0.0,0.0));
#3 = CARTESIAN_POINT('',(6.0,6.0,0.0));
#4 = CARTESIAN_POINT('',(0.0,6.0,0.0));
#5 = CARTESIAN_POINT('',(3.0,3.0,0.0));
#6 = CARTESIAN_POINT('',(4.5,3.0,0.0));
#7 = DIRECTION('',(0.0,0.0,1.0));
#8 = DIRECTION('',(1.0,0.0,0.0));
#9 = AXIS2_PLACEMENT_3D('',#1,#7,#8);
#10 = AXIS2_PLACEMENT_3D('',#5,#7,#8);
#11 = PLANE('',#9);
#12 = CIRCLE('',#10,1.5);
#13 = VERTEX_POINT('',#1);
#14 = VERTEX_POINT('',#2);
#15 = VERTEX_POINT('',#3);
#16 = VERTEX_POINT('',#4);
#17 = VERTEX_POINT('',#6);
#18 = LINE('',#1,#8);
#19 = EDGE_CURVE('',#13,#14,#18,.T.);
#20 = EDGE_CURVE('',#14,#15,#18,.T.);
#21 = EDGE_CURVE('',#15,#16,#18,.T.);
#22 = EDGE_CURVE('',#16,#13,#18,.T.);
#23 = EDGE_CURVE('',#17,#17,#12,.T.);
#24 = ORIENTED_EDGE('',*,*,#19,.T.);
#25 = ORIENTED_EDGE('',*,*,#20,.T.);
#26 = ORIENTED_EDGE('',*,*,#21,.T.);
#27 = ORIENTED_EDGE('',*,*,#22,.T.);
#28 = ORIENTED_EDGE('',*,*,#23,.F.);
#29 = EDGE_LOOP('',(#24,#25,#26,#27));
#30 = EDGE_LOOP('',(#28));
#31 = FACE_OUTER_BOUND('',#29,.T.);
#32 = FACE_BOUND('',#30,.T.);
#33 = ADVANCED_FACE('',(#31,#32),#11,.T.);
#34 = CLOSED_SHELL('',(#33));
#35 = MANIFOLD_SOLID_BREP('HoledPlate',#34);
ENDSEC;
END-ISO-10303-21;"#;

        let imp = import_step_ap242(step).expect("STEP with FACE_BOUND circular hole imports cleanly");
        assert_eq!(imp.solids.len(), 1);
        let solid = imp.solids[0];
        // CDT triangulation around the 24-gon circular hole yields ~28 triangles with exact area 36 - pi*1.5^2
        let area = imp.brep.solid_surface_area(solid);
        let expected_area = 36.0 - std::f64::consts::PI * 1.5 * 1.5;
        assert!(
            (area - expected_area).abs() < 0.35,
            "STEP holed face area mismatch: got {area:.3}, expected {expected_area:.3}"
        );
    }

    #[test]
    fn step_ap242_roundtrip_hybrid_curved_solids_preserves_exact_surfaces_holes_and_volume() {
        use std::f64::consts::PI;

        use kernel_brep::{
            SolidOracle, TrimmedSolid, create_trimmed_box, create_trimmed_cone,
            create_trimmed_cylinder, create_trimmed_torus, curved_boolean_op, mesh_signed_volume,
            tessellate_trimmed_solid,
        };
        use kernel_ssi::SsiConfig;

        use crate::step_ap242::export_trimmed_solid_step;

        // 1. Hybrid Box \ Cylinder drilled solid (6 planes with 2 circular holes + 1 inward cylinder bore)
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
        let step_drilled = export_trimmed_solid_step("drilled_block", &tbrep, &drilled);
        assert!(step_drilled.contains("MANIFOLD_SOLID_BREP"));
        assert!(step_drilled.contains("CLOSED_SHELL"));
        assert!(step_drilled.contains("CYLINDRICAL_SURFACE"));
        assert!(step_drilled.contains("CIRCLE("), "Bore loops must emit exact analytic CIRCLE!");
        assert!(step_drilled.contains("LINE("), "Box face edges must emit exact analytic LINE!");

        let imp_drilled = import_step_ap242(&step_drilled).expect("re-import drilled hybrid STEP");
        assert_eq!(imp_drilled.planes.len(), 6);
        assert_eq!(imp_drilled.cylinders.len(), 1);
        assert_eq!(imp_drilled.trimmed_faces.len(), 7);
        let re_solid = TrimmedSolid {
            faces: imp_drilled.trimmed_faces.clone(),
            oracle: SolidOracle::Box {
                min: DVec3::ZERO,
                max: DVec3::splat(1.0),
            },
        };
        let mesh = tessellate_trimmed_solid(&imp_drilled.trimmed_brep, &re_solid, 18, 18);
        let vol = mesh_signed_volume(&mesh);
        let exact_vol = 4.0 * 4.0 * 2.0 - PI * 0.9 * 0.9 * 2.0;
        assert!(
            (vol - exact_vol).abs() / exact_vol < 0.02,
            "Hybrid STEP round-trip Box\\Cyl volume mismatch: got {vol:.6}, exact {exact_vol:.6}"
        );

        // 2. Hybrid Box \ Cone + standalone Torus STEP round-trip (CONICAL_SURFACE & TOROIDAL_SURFACE)
        let mut tbrep2 = TrimmedBRep::new();
        let bx2 = create_trimmed_box(
            &mut tbrep2,
            DVec3::new(-2.0, -2.0, 0.0),
            DVec3::new(2.0, 2.0, 2.0),
            FeatureId(10),
        );
        let half_ang = 0.35;
        let cone = create_trimmed_cone(
            &mut tbrep2,
            DVec3::new(0.0, 0.0, -1.0),
            half_ang,
            4.0,
            FeatureId(11),
        );
        let tapered = curved_boolean_op(
            &mut tbrep2,
            &bx2,
            &cone,
            BooleanOp::Difference,
            SsiConfig::default(),
            FeatureId(12),
        );
        let step_cone = export_trimmed_solid_step("tapered_bore", &tbrep2, &tapered);
        assert!(step_cone.contains("CONICAL_SURFACE"));
        let imp_cone = import_step_ap242(&step_cone).expect("re-import cone hybrid STEP");
        assert_eq!(imp_cone.cones.len(), 1);
        assert_eq!(imp_cone.trimmed_faces.len(), 7);
        let re_cone = TrimmedSolid {
            faces: imp_cone.trimmed_faces.clone(),
            oracle: SolidOracle::Box {
                min: DVec3::ZERO,
                max: DVec3::splat(1.0),
            },
        };
        let mesh_c = tessellate_trimmed_solid(&imp_cone.trimmed_brep, &re_cone, 20, 20);
        let vol_c = mesh_signed_volume(&mesh_c);
        let r_bot = 1.0 * half_ang.tan();
        let r_top = 3.0 * half_ang.tan();
        let exact_c = 32.0 - (PI * 2.0 / 3.0) * (r_bot * r_bot + r_bot * r_top + r_top * r_top);
        assert!(
            (vol_c - exact_c).abs() / exact_c < 0.025,
            "Hybrid STEP round-trip Box\\Cone volume mismatch: got {vol_c:.6}, exact {exact_c:.6}"
        );

        let mut tbrep3 = TrimmedBRep::new();
        let torus = create_trimmed_torus(&mut tbrep3, DVec3::ZERO, 2.0, 0.6, FeatureId(20));
        let step_tor = export_trimmed_solid_step("torus_rt", &tbrep3, &torus);
        assert!(step_tor.contains("TOROIDAL_SURFACE"));
        let imp_tor = import_step_ap242(&step_tor).expect("re-import torus STEP");
        assert_eq!(imp_tor.tori.len(), 1);
        assert_eq!(imp_tor.trimmed_faces.len(), 1);
        assert!((imp_tor.tori[0].major_radius - 2.0).abs() < 1e-9);
        assert!((imp_tor.tori[0].minor_radius - 0.6).abs() < 1e-9);
    }

    #[test]
    fn step_reader_hardening_inch_units_seamless_cylinder_ellipse_swept_surfaces_and_assembly() {
        use kernel_brep::{SolidOracle, TrimmedSolid, mesh_signed_volume, tessellate_trimmed_solid};

        // 1. Inch-unit STEP file (CONVERSION_BASED_UNIT('INCH') + header 'DATA;' trap + malformed vendor PMI entity)
        //    with a seam-less 2-cap-loop full-360° cylinder (classic SolidWorks / OpenCASCADE pattern)!
        let step_inch_cyl = r#"ISO-10303-21;
HEADER;
FILE_DESCRIPTION(('Part exported from DATA; folder'),'2;1');
FILE_NAME('spacer_1in.step','2026-12-20',(''),(''),'','','');
FILE_SCHEMA(('AP242_MANAGED_MODEL_BASED_3D_ENGINEERING_MIM_LF'));
ENDSEC;
/* Leading comment before data section */
data ;
#1 = ( LENGTH_UNIT() NAMED_UNIT(*) SI_UNIT(.MILLI.,.METRE.) );
#2 = LENGTH_MEASURE_WITH_UNIT(LENGTH_MEASURE(25.4),#1);
#3 = ( CONVERSION_BASED_UNIT('INCH',#2) LENGTH_UNIT() NAMED_UNIT(*) );
#4 = VENDOR_PMI_BLOB(@@@INVALID_SYNTAX_SHOULD_RECOVER@@@);
#10 = CARTESIAN_POINT('',(0.,0.,0.));
#11 = CARTESIAN_POINT('',(0.,0.,2.0));
#12 = CARTESIAN_POINT('',(.5,0.,0.));
#13 = CARTESIAN_POINT('',(.5,0.,2.0));
#14 = DIRECTION('',(0.,0.,1.));
#15 = DIRECTION('',(1.,0.,0.));
#16 = AXIS2_PLACEMENT_3D('',#10,#14,#15);
#17 = AXIS2_PLACEMENT_3D('',#11,#14,#15);
#18 = CYLINDRICAL_SURFACE('',#16,.5);
#19 = PLANE('',#16);
#20 = PLANE('',#17);
#21 = CIRCLE('',#16,.5);
#22 = CIRCLE('',#17,.5);
#23 = VERTEX_POINT('',#12);
#24 = VERTEX_POINT('',#13);
#25 = EDGE_CURVE('',#23,#23,#21,.T.);
#26 = EDGE_CURVE('',#24,#24,#22,.T.);
#27 = ORIENTED_EDGE('',*,*,#25,.T.);
#28 = ORIENTED_EDGE('',*,*,#26,.T.);
#29 = ORIENTED_EDGE('',*,*,#25,.F.);
#30 = EDGE_LOOP('',(#27));
#31 = EDGE_LOOP('',(#28));
#32 = EDGE_LOOP('',(#29));
#33 = FACE_BOUND('',#30,.T.);
#34 = FACE_BOUND('',#31,.T.);
#35 = ADVANCED_FACE('',(#33,#34),#18,.T.);
#36 = FACE_OUTER_BOUND('',#32,.T.);
#37 = ADVANCED_FACE('',(#36),#19,.F.);
#38 = FACE_OUTER_BOUND('',#31,.T.);
#39 = ADVANCED_FACE('',(#38),#20,.T.);
#40 = CLOSED_SHELL('',(#35,#37,#39));
#41 = MANIFOLD_SOLID_BREP('InchSpacer',#40);
ENDSEC;
END-ISO-10303-21;"#;

        let imp_in = import_step_ap242(step_inch_cyl).expect("inch 2-cap cylinder STEP imports cleanly");
        assert_eq!(imp_in.unit_name, "in");
        assert!((imp_in.length_scale_to_mm - 25.4).abs() < 1e-9);
        assert!(imp_in.skipped_entities >= 1, "malformed vendor PMI record recovered cleanly");
        assert_eq!(imp_in.cylinders.len(), 1);
        assert!(
            (imp_in.cylinders[0].radius - 12.7).abs() < 1e-6,
            "0.5 in radius must scale to 12.7 mm, got {}",
            imp_in.cylinders[0].radius
        );
        assert_eq!(imp_in.trimmed_faces.len(), 3);
        let cyl_solid = TrimmedSolid {
            faces: imp_in.trimmed_faces.clone(),
            oracle: SolidOracle::Box {
                min: DVec3::ZERO,
                max: DVec3::splat(1.0),
            },
        };
        let mesh = tessellate_trimmed_solid(&imp_in.trimmed_brep, &cyl_solid, 20, 12);
        let vol = mesh_signed_volume(&mesh).abs();
        let exact_vol = std::f64::consts::PI * 12.7_f64.powi(2) * 50.8; // R=0.5 in, H=2.0 in -> mm³
        assert!(
            (vol - exact_vol).abs() / exact_vol < 0.03,
            "Seam-less 2-cap-loop inch cylinder volume mismatch: got {vol:.1}, expected {exact_vol:.1}"
        );

        // 2. ELLIPSE edge, SURFACE_OF_LINEAR_EXTRUSION, SURFACE_OF_REVOLUTION, & Multi-Instance Assembly
        let step_asm = r#"ISO-10303-21;
HEADER;
FILE_DESCRIPTION(('Assembly & Swept Surfaces'),'2;1');
FILE_NAME('asm.step','2026-12-20',(''),(''),'','','');
FILE_SCHEMA(('AP242_MANAGED_MODEL_BASED_3D_ENGINEERING_MIM_LF'));
ENDSEC;
DATA;
#1 = CARTESIAN_POINT('',(0.0,0.0,0.0));
#2 = CARTESIAN_POINT('',(2.0,0.0,0.0));
#3 = CARTESIAN_POINT('',(2.0,1.0,0.0));
#4 = CARTESIAN_POINT('',(0.0,1.0,0.0));
#5 = CARTESIAN_POINT('',(10.0,0.0,0.0));
#6 = CARTESIAN_POINT('',(20.0,5.0,0.0));
#7 = DIRECTION('',(0.0,0.0,1.0));
#8 = DIRECTION('',(1.0,0.0,0.0));
#9 = DIRECTION('',(0.0,1.0,0.0));
#10 = AXIS2_PLACEMENT_3D('',#1,#7,#8);
#11 = AXIS2_PLACEMENT_3D('',#5,#7,#8);
#12 = AXIS2_PLACEMENT_3D('',#6,#7,#9);
#13 = PLANE('',#10);
#14 = ELLIPSE('',#10,3.0,1.5);
#15 = VECTOR('',#7,4.0);
#16 = SURFACE_OF_LINEAR_EXTRUSION('',#14,#15);
#17 = CARTESIAN_POINT('',(2.0,0.0,0.0));
#18 = CARTESIAN_POINT('',(2.5,0.0,3.0));
#19 = POLYLINE('',(#17,#18));
#20 = AXIS1_PLACEMENT('',#1,#7);
#21 = SURFACE_OF_REVOLUTION('',#19,#20);
#22 = VERTEX_POINT('',#1);
#23 = VERTEX_POINT('',#2);
#24 = VERTEX_POINT('',#3);
#25 = VERTEX_POINT('',#4);
#26 = LINE('',#1,#15);
#27 = EDGE_CURVE('',#22,#23,#26,.T.);
#28 = EDGE_CURVE('',#23,#24,#26,.T.);
#29 = EDGE_CURVE('',#24,#25,#26,.T.);
#30 = EDGE_CURVE('',#25,#22,#26,.T.);
#31 = ORIENTED_EDGE('',*,*,#27,.T.);
#32 = ORIENTED_EDGE('',*,*,#28,.T.);
#33 = ORIENTED_EDGE('',*,*,#29,.T.);
#34 = ORIENTED_EDGE('',*,*,#30,.T.);
#35 = EDGE_LOOP('',(#31,#32,#33,#34));
#36 = FACE_OUTER_BOUND('',#35,.T.);
#37 = ADVANCED_FACE('',(#36),#13,.T.);
#38 = CLOSED_SHELL('',(#37));
#39 = MANIFOLD_SOLID_BREP('PlatePart',#38);
#40 = ADVANCED_BREP_SHAPE_REPRESENTATION('PartRep',(#39),#99);
#41 = SHAPE_REPRESENTATION('TopAsm',(#10),#99);
#42 = ITEM_DEFINED_TRANSFORMATION('T1','',#10,#11);
#43 = ITEM_DEFINED_TRANSFORMATION('T2','',#10,#12);
#44 = ( REPRESENTATION_RELATIONSHIP('R1','',#40,#41) REPRESENTATION_RELATIONSHIP_WITH_TRANSFORMATION(#42) SHAPE_REPRESENTATION_RELATIONSHIP() );
#45 = ( REPRESENTATION_RELATIONSHIP('R2','',#40,#41) REPRESENTATION_RELATIONSHIP_WITH_TRANSFORMATION(#43) SHAPE_REPRESENTATION_RELATIONSHIP() );
ENDSEC;
END-ISO-10303-21;"#;

        let imp_asm = import_step_ap242(step_asm).expect("assembly & swept STEP imports cleanly");
        assert_eq!(imp_asm.nurbs_surfaces.len(), 2, "Extruded ellipse + revolved polyline become 2 NURBS surfaces");
        assert_eq!(imp_asm.solids.len(), 2, "Single MANIFOLD_SOLID_BREP instanced twice via ITEM_DEFINED_TRANSFORMATION");
        assert_eq!(imp_asm.assembly_instances, 2);

        // Verify exact SE(3) translation & 90° rotation of both instanced plates!
        let solid_bounds = |sid: SolidId| -> (DVec3, DVec3) {
            let mut mn = DVec3::splat(f64::INFINITY);
            let mut mx = DVec3::splat(f64::NEG_INFINITY);
            if let Some(s) = imp_asm.brep.solids.get(sid) {
                for &fid in &s.faces {
                    if let Some(f) = imp_asm.brep.faces.get(fid) {
                        for &vid in &f.vertices {
                            if let Some(v) = imp_asm.brep.vertices.get(vid) {
                                mn = mn.min(v.point);
                                mx = mx.max(v.point);
                            }
                        }
                    }
                }
            }
            (mn, mx)
        };
        let c0 = solid_bounds(imp_asm.solids[0]);
        let c1 = solid_bounds(imp_asm.solids[1]);
        assert!((c0.0.x - 10.0).abs() < 1e-6 && (c0.1.x - 12.0).abs() < 1e-6);
        assert!((c1.0.x - 19.0).abs() < 1e-6 && (c1.1.x - 20.0).abs() < 1e-6 && (c1.1.y - 7.0).abs() < 1e-6);
    }
}
