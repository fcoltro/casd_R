use std::collections::HashMap;
use std::fmt;

use kernel_brep::{
    BRep, Face, FeatureId, ProvenanceOp, Solid, SolidId, SurfaceGeom, Vertex, VertexId,
    constrained_delaunay_2d,
};
use kernel_geom::{Axis3, Cylinder, NurbsSurface, Plane, Sphere};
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
    pub entity_count: usize,
    pub nurbs_surfaces: Vec<NurbsSurface>,
    pub planes: Vec<Plane>,
    pub cylinders: Vec<Cylinder>,
    pub spheres: Vec<Sphere>,
    pub brep: BRep,
    pub solids: Vec<SolidId>,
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

    fn parse_data_entities(&mut self) -> Result<HashMap<usize, StepEntity>, StepImportError> {
        let mut map = HashMap::new();
        while let Some(b) = self.peek() {
            if b == b'#' {
                self.pos += 1;
                let id = self.parse_uint()?;
                if !self.eat(b'=') {
                    return Err(StepImportError::ParseError(format!(
                        "expected '=' after #{id}"
                    )));
                }
                let entity = if self.eat(b'(') {
                    let mut parts = Vec::new();
                    while self.peek() != Some(b')') {
                        let name = self.parse_ident()?;
                        let args = self.parse_arg_list()?;
                        parts.push((name, args));
                    }
                    self.eat(b')');
                    StepEntity::Complex(parts)
                } else {
                    let name = self.parse_ident()?;
                    let args = self.parse_arg_list()?;
                    StepEntity::Simple { name, args }
                };
                if !self.eat(b';') {
                    return Err(StepImportError::ParseError(format!(
                        "expected ';' ending #{id}"
                    )));
                }
                map.insert(id, entity);
            } else {
                let ident = self.parse_ident()?;
                if ident == "ENDSEC" {
                    let _ = self.eat(b';');
                    break;
                }
                // Skip unexpected token up to ';'
                while self.pos < self.bytes.len() && self.bytes[self.pos] != b';' {
                    self.pos += 1;
                }
                let _ = self.eat(b';');
            }
        }
        Ok(map)
    }
}

fn resolve_point(entities: &HashMap<usize, StepEntity>, id: usize) -> Option<DVec3> {
    let args = entities.get(&id)?.find_part("CARTESIAN_POINT")?;
    let coords = args.get(1)?.as_list()?;
    if coords.len() < 3 {
        return None;
    }
    Some(DVec3::new(
        coords[0].as_f64()?,
        coords[1].as_f64()?,
        coords[2].as_f64()?,
    ))
}

fn resolve_direction(entities: &HashMap<usize, StepEntity>, id: usize) -> Option<DVec3> {
    let args = entities.get(&id)?.find_part("DIRECTION")?;
    let coords = args.get(1)?.as_list()?;
    if coords.len() < 3 {
        return None;
    }
    Some(DVec3::new(
        coords[0].as_f64()?,
        coords[1].as_f64()?,
        coords[2].as_f64()?,
    ))
}

fn resolve_axis3(entities: &HashMap<usize, StepEntity>, id: usize) -> Option<Axis3> {
    let args = entities.get(&id)?.find_part("AXIS2_PLACEMENT_3D")?;
    let origin = resolve_point(entities, args.get(1)?.as_ref()?)?;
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
        let x = (xr - xr.dot(z) * z).normalize();
        if x.length_squared() > 0.5 {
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

fn resolve_bspline_surface(
    entities: &HashMap<usize, StepEntity>,
    entity: &StepEntity,
) -> Option<NurbsSurface> {
    match entity {
        StepEntity::Simple { name, args } if name == "B_SPLINE_SURFACE_WITH_KNOTS" => {
            // (name, deg_u, deg_v, cp_rows, form, u_closed, v_closed, self_int, u_mults, v_mults, u_knots, v_knots, knot_spec)
            let deg_u = args.get(1)?.as_usize()?;
            let deg_v = args.get(2)?.as_usize()?;
            let rows = args.get(3)?.as_list()?;
            let nu = rows.len();
            let nv = rows.first()?.as_list()?.len();
            let mut pts = Vec::with_capacity(nu * nv);
            for row in rows {
                for cell in row.as_list()? {
                    pts.push(resolve_point(entities, cell.as_ref()?)?);
                }
            }
            let knots_u = expand_knots(args.get(8)?, args.get(10)?)?;
            let knots_v = expand_knots(args.get(9)?, args.get(11)?)?;
            let weights = vec![1.0; nu * nv];
            NurbsSurface::new(deg_u, deg_v, knots_u, knots_v, nu, nv, &pts, &weights).ok()
        }
        StepEntity::Complex(_) => {
            let bss = entity.find_part("B_SPLINE_SURFACE")?;
            let bssk = entity.find_part("B_SPLINE_SURFACE_WITH_KNOTS")?;
            let deg_u = bss.first()?.as_usize()?;
            let deg_v = bss.get(1)?.as_usize()?;
            let rows = bss.get(2)?.as_list()?;
            let nu = rows.len();
            let nv = rows.first()?.as_list()?.len();
            let mut pts = Vec::with_capacity(nu * nv);
            for row in rows {
                for cell in row.as_list()? {
                    pts.push(resolve_point(entities, cell.as_ref()?)?);
                }
            }
            let knots_u = expand_knots(bssk.first()?, bssk.get(2)?)?;
            let knots_v = expand_knots(bssk.get(1)?, bssk.get(3)?)?;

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

fn resolve_vertex_point(entities: &HashMap<usize, StepEntity>, id: usize) -> Option<DVec3> {
    let args = entities.get(&id)?.find_part("VERTEX_POINT")?;
    resolve_point(entities, args.get(1)?.as_ref()?)
}

/// Parses and reconstructs geometry and manifold solids from an ISO 10303-21 STEP AP242 string.
pub fn import_step_ap242(step_text: &str) -> Result<StepImportResult, StepImportError> {
    let data_pos = step_text
        .find("DATA;")
        .ok_or(StepImportError::MissingDataSection)?;
    let data_slice = &step_text[data_pos + "DATA;".len()..];
    let mut parser = Parser::new(data_slice);
    let entities = parser.parse_data_entities()?;

    let mut sorted_ids: Vec<usize> = entities.keys().copied().collect();
    sorted_ids.sort_unstable();

    let mut product_name = None;
    let mut nurbs_surfaces = Vec::new();
    let mut planes = Vec::new();
    let mut cylinders = Vec::new();
    let mut spheres = Vec::new();

    for &id in &sorted_ids {
        let ent = &entities[&id];
        if product_name.is_none()
            && let Some(args) = ent.find_part("PRODUCT")
            && let Some(name) = args.first().and_then(StepVal::as_str)
            && !name.is_empty()
        {
            product_name = Some(name.to_string());
        }
        if let Some(nurbs) = resolve_bspline_surface(&entities, ent) {
            nurbs_surfaces.push(nurbs);
        }
        if let Some(args) = ent.find_part("PLANE")
            && let Some(ax_id) = args.get(1).and_then(StepVal::as_ref)
            && let Some(ax) = resolve_axis3(&entities, ax_id)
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
            && let Some(ax) = resolve_axis3(&entities, ax_id)
            && let Ok(cyl) = Cylinder::with_frame(ax, r, 1.0)
        {
            cylinders.push(cyl);
        }
        if let Some(args) = ent.find_part("SPHERICAL_SURFACE")
            && let Some(ax_id) = args.get(1).and_then(StepVal::as_ref)
            && let Some(r) = args.get(2).and_then(StepVal::as_f64)
            && let Some(ax) = resolve_axis3(&entities, ax_id)
            && let Ok(sph) = Sphere::with_frame(ax, r)
        {
            spheres.push(sph);
        }
    }

    // Reconstruct MANIFOLD_SOLID_BREP -> CLOSED_SHELL -> ADVANCED_FACE solids into `BRep`
    let mut brep = BRep::new();
    let mut solids = Vec::new();
    let mut vp_to_vid: HashMap<usize, VertexId> = HashMap::new();
    let mut circle_edge_interior: HashMap<usize, Vec<VertexId>> = HashMap::new();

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

    for &id in &sorted_ids {
        let Some(msb_args) = entities[&id].find_part("MANIFOLD_SOLID_BREP") else {
            continue;
        };
        let Some(shell_id) = msb_args.get(1).and_then(StepVal::as_ref) else {
            continue;
        };
        let Some(shell_args) = entities.get(&shell_id).and_then(|e| e.find_part("CLOSED_SHELL")) else {
            continue;
        };
        let Some(af_list) = shell_args.get(1).and_then(StepVal::as_list) else {
            continue;
        };

        let mut solid_faces = Vec::new();
        for af_ref in af_list {
            let Some(af_id) = af_ref.as_ref() else {
                continue;
            };
            let Some(af_args) = entities.get(&af_id).and_then(|e| e.find_part("ADVANCED_FACE")) else {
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
                .and_then(|ax| resolve_axis3(&entities, ax))
                .map(|ax| ax.z_axis * if same_sense { 1.0 } else { -1.0 });

            // Extract ALL bounds: FACE_OUTER_BOUND + FACE_BOUND (supporting inner holes and
            // CAD exporters that emit FACE_BOUND for outer boundaries too!)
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
                            let pt = resolve_vertex_point(&entities, vp_id).unwrap_or(DVec3::ZERO);
                            brep.vertices.insert(Vertex { point: pt })
                        });
                        loop_vids.push(vid);
                    }

                    // Sample CIRCLE edge curves into shared interior vertices (cached per ec_id)
                    if let (Some(svp), Some(evp), Some(gid)) = (start_vp, end_vp, ec_geom_id)
                        && let Some(circ_args) = entities.get(&gid).and_then(|e| e.find_part("CIRCLE"))
                        && let Some(ax_id) = circ_args.get(1).and_then(StepVal::as_ref)
                        && let Some(radius) = circ_args.get(2).and_then(StepVal::as_f64)
                        && radius > 1e-7
                        && let Some(ax) = resolve_axis3(&entities, ax_id)
                    {
                        let interior = circle_edge_interior.entry(ec_id).or_insert_with(|| {
                            let p_start = resolve_vertex_point(&entities, svp).unwrap_or(ax.origin + ax.x_axis * radius);
                            let p_end = resolve_vertex_point(&entities, evp).unwrap_or(p_start);
                            let ds = p_start - ax.origin;
                            let a0 = ds.dot(ax.y_axis).atan2(ds.dot(ax.x_axis));
                            let mut sweep = if svp == evp || (p_start - p_end).length() < 1e-6 {
                                if ec_same_sense {
                                    std::f64::consts::TAU
                                } else {
                                    -std::f64::consts::TAU
                                }
                            } else {
                                let de = p_end - ax.origin;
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
                            if !sweep.is_finite() {
                                sweep = std::f64::consts::TAU;
                            }
                            let n_div = ((sweep.abs() / std::f64::consts::TAU * 24.0).round() as usize).clamp(4, 24);
                            let mut mids = Vec::with_capacity(n_div.saturating_sub(1));
                            for k in 1..n_div {
                                let ang = a0 + sweep * (k as f64) / (n_div as f64);
                                let pt = ax.origin + (ax.x_axis * ang.cos() + ax.y_axis * ang.sin()) * radius;
                                mids.push(brep.vertices.insert(Vertex { point: pt }));
                            }
                            mids
                        });
                        if oe_sense {
                            loop_vids.extend(interior.iter().copied());
                        } else {
                            loop_vids.extend(interior.iter().rev().copied());
                        }
                    }
                }
                if !bound_sense {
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
        entity_count: entities.len(),
        nurbs_surfaces,
        planes,
        cylinders,
        spheres,
        brep,
        solids,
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
}
