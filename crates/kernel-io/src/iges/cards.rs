//! The lines of 80 columns that the files are made of.

pub(super) fn format_iges_card(payload: &str, section: char, seq: usize) -> String {
    let mut s = String::with_capacity(81);
    let trimmed = if payload.len() > 72 {
        &payload[..72]
    } else {
        payload
    };
    s.push_str(trimmed);
    for _ in trimmed.len()..72 {
        s.push(' ');
    }
    s.push(section);
    s.push_str(&format!("{seq:>7}\n"));
    s
}

fn format_param_card(payload: &str, de_ptr: usize, seq: usize) -> String {
    // IGES 5.3 Parameter Data cards: cols 1..=64 data, col 65 space, cols 66..=72 DE pointer, col 73 'P', cols 74..=80 seq
    let mut s = String::with_capacity(81);
    let trimmed = if payload.len() > 64 {
        &payload[..64]
    } else {
        payload
    };
    s.push_str(trimmed);
    for _ in trimmed.len()..64 {
        s.push(' ');
    }
    s.push(' ');
    s.push_str(&format!("{de_ptr:>7}P{seq:>7}\n"));
    s
}

pub(super) fn pack_tokens_to_param_cards(
    tokens: &[String],
    de_ptr: usize,
    p_seq: &mut usize,
) -> (String, usize) {
    let mut out = String::new();
    let mut cur = String::new();
    let mut line_count = 0usize;

    for (i, tok) in tokens.iter().enumerate() {
        let delim = if i + 1 == tokens.len() { ';' } else { ',' };
        let piece_len = tok.len() + 1;
        if !cur.is_empty() && cur.len() + piece_len > 64 {
            *p_seq += 1;
            out.push_str(&format_param_card(&cur, de_ptr, *p_seq));
            line_count += 1;
            cur.clear();
        }
        cur.push_str(tok);
        cur.push(delim);
    }
    if !cur.is_empty() {
        *p_seq += 1;
        out.push_str(&format_param_card(&cur, de_ptr, *p_seq));
        line_count += 1;
    }
    (out, line_count)
}

/// Splits free-format data into its parameters, up to the record delimiter.
pub(super) fn split_parameters(text: &str, delim: char, end: char) -> Vec<String> {
    let chars: Vec<char> = text.chars().collect();
    let mut out = Vec::new();
    let mut i = 0;
    loop {
        while i < chars.len() && chars[i] == ' ' {
            i += 1;
        }
        // A string constant `nH...` may hold delimiters.
        let digits = chars[i..].iter().take_while(|c| c.is_ascii_digit()).count();
        if digits > 0 && chars.get(i + digits) == Some(&'H') {
            let n: usize = chars[i..i + digits]
                .iter()
                .collect::<String>()
                .parse()
                .unwrap_or(0);
            let from = i + digits + 1;
            let to = from.saturating_add(n).min(chars.len());
            out.push(chars[from..to].iter().collect());
            i = to;
            while i < chars.len() && chars[i] != delim && chars[i] != end {
                i += 1;
            }
        } else {
            let from = i;
            while i < chars.len() && chars[i] != delim && chars[i] != end {
                i += 1;
            }
            out.push(chars[from..i].iter().filter(|c| **c != ' ').collect());
        }
        if i >= chars.len() || chars[i] == end {
            return out;
        }
        i += 1;
    }
}

/// Delimiters, and the scale from file units to millimetres.
pub(super) fn parse_global(text: &str) -> (char, char, Result<f64, String>) {
    if text.trim().is_empty() {
        return (
            ',',
            ';',
            Err("no global section; read as millimetres".into()),
        );
    }
    let chars: Vec<char> = text.chars().collect();
    let constant = |at: usize| match chars.get(at..at + 3) {
        Some(['1', 'H', c]) => Some(*c),
        _ => None,
    };
    let delim = constant(0).unwrap_or(',');
    let second = if constant(0).is_some() { 4 } else { 1 };
    let end = constant(second).unwrap_or(';');
    // The two delimiter definitions are not ordinary parameters; put defaults in their place.
    let rest = second + if constant(second).is_some() { 4 } else { 1 };
    let fields = split_parameters(&chars.iter().skip(rest).collect::<String>(), delim, end);
    let field = |number: usize| fields.get(number - 3).map_or("", String::as_str).trim();
    let scale = match (field(14), field(15).to_ascii_uppercase().as_str()) {
        ("1" | "", "") | ("1", _) | ("" | "3", "IN" | "INCH") => Ok(25.4),
        ("2", _) | ("" | "3", "MM") => Ok(1.0),
        ("4", _) | ("" | "3", "FT") => Ok(304.8),
        ("5", _) | ("" | "3", "MI") => Ok(1_609_344.0),
        ("6", _) | ("" | "3", "M") => Ok(1000.0),
        ("7", _) | ("" | "3", "KM") => Ok(1e6),
        ("8", _) | ("" | "3", "MIL") => Ok(0.0254),
        ("9", _) | ("" | "3", "UM") => Ok(1e-3),
        ("10", _) | ("" | "3", "CM") => Ok(10.0),
        ("11", _) | ("" | "3", "UIN") => Ok(2.54e-5),
        (flag, name) => Err(format!(
            "unknown unit (flag {flag}, name {name}) read as millimetres"
        )),
    };
    (delim, end, scale)
}
