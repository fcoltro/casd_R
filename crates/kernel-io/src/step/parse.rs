//! The text of STEP files (ISO 10303-21) as entities and values.

use std::collections::HashMap;

use crate::step::error::StepImportError;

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
    Simple { name: String, args: Vec<StepVal> },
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
            Self::Complex(parts) => parts
                .iter()
                .map(|(n, a)| (n.as_str(), a.as_slice()))
                .collect(),
        }
    }

    /// Arguments of a shape representation of any kind (B-Rep, surface model, wireframe, plain).
    pub(crate) fn shape_representation(&self) -> Option<&[StepVal]> {
        let mut parts = self.parts().into_iter();
        parts
            .find(|(n, _)| n.ends_with("SHAPE_REPRESENTATION"))
            .map(|(_, a)| a)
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
            } else if b == b'/'
                && self.pos + 1 < self.bytes.len()
                && self.bytes[self.pos + 1] == b'*'
            {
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
            return Err(StepImportError::ParseError(
                "unexpected EOF in value".into(),
            ));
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
            b'.' if self.bytes.get(self.pos + 1).is_some_and(u8::is_ascii_digit) => {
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
            } else if b == b'/'
                && self.pos + 1 < self.bytes.len()
                && self.bytes[self.pos + 1] == b'*'
            {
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

    pub(crate) fn parse_data_entities(
        &mut self,
    ) -> Result<(HashMap<usize, StepEntity>, usize), StepImportError> {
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
