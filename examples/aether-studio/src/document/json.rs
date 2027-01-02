//! Reading the values of commands.

use kernel_geom::Axis3;
use kernel_math::{DVec2, DVec3};

use crate::document::features::with_field;

pub(crate) fn cplane_frame_from_json(json: &str) -> Axis3 {
    let origin = DVec3::new(
        json_f64(json, "ox", json_f64(json, "x", 0.0)),
        json_f64(json, "oy", json_f64(json, "y", 0.0)),
        json_f64(json, "oz", json_f64(json, "z", 0.0)),
    );
    let nx = json_f64(json, "nx", 0.0);
    let ny = json_f64(json, "ny", 0.0);
    let nz = json_f64(json, "nz", 1.0);
    let z_raw = DVec3::new(nx, ny, nz);
    let z_axis = if z_raw.length_squared() > 1e-12 {
        z_raw.normalize()
    } else {
        DVec3::Z
    };
    let ux = json_f64(json, "ux", 0.0);
    let uy = json_f64(json, "uy", 0.0);
    let uz = json_f64(json, "uz", 0.0);
    let u_raw = DVec3::new(ux, uy, uz);
    let x_axis = if u_raw.length_squared() > 1e-12 {
        (u_raw - u_raw.dot(z_axis) * z_axis).normalize()
    } else {
        let hint = if z_axis.x.abs() < 0.9 {
            DVec3::X
        } else {
            DVec3::Y
        };
        hint.cross(z_axis).normalize()
    };
    let y_axis = z_axis.cross(x_axis).normalize();
    Axis3 {
        origin,
        x_axis,
        y_axis,
        z_axis,
    }
}

/// The direction given in an `extrude_curve` command.
pub(crate) fn extrude_dir(json: &str) -> Option<DVec3> {
    let d = DVec3::new(
        json_f64(json, "dir_x", 0.0),
        json_f64(json, "dir_y", 0.0),
        json_f64(json, "dir_z", 0.0),
    );
    (d.length_squared() > 1e-12).then(|| d.normalize())
}

pub(crate) fn with_dir(json: &str, dir: DVec3) -> String {
    let add = |json: String, (name, v): (&str, f64)| with_field(&json, name, &format!("{v:?}"));
    [("dir_x", dir.x), ("dir_y", dir.y), ("dir_z", dir.z)]
        .into_iter()
        .fold(json.to_owned(), add)
}

/// The position in a command, with a height of its own if none is given.
pub(crate) fn json_position(json: &str, z: f64) -> DVec3 {
    DVec3::new(
        json_f64(json, "x", 0.0),
        json_f64(json, "y", 0.0),
        json_f64(json, "z", z),
    )
}

pub(crate) fn json_axis(name: &str) -> DVec3 {
    match name {
        "x" | "X" => DVec3::X,
        "y" | "Y" => DVec3::Y,
        _ => DVec3::Z,
    }
}

pub(crate) fn json_find_val<'a>(json: &'a str, key: &str) -> Option<&'a str> {
    let needle = format!("\"{key}\"");
    let pos = json.find(&needle)?;
    let rest = &json[pos + needle.len()..];
    let colon = rest.find(':')?;
    Some(rest[colon + 1..].trim_start())
}

pub(crate) fn json_str(json: &str, key: &str, default: &str) -> String {
    let Some(val) = json_find_val(json, key) else {
        return default.to_string();
    };
    let Some(inner) = val.strip_prefix('"') else {
        return default.to_string();
    };
    let Some(end) = inner.find('"') else {
        return default.to_string();
    };
    inner[..end].to_string()
}

pub(crate) fn json_f64(json: &str, key: &str, default: f64) -> f64 {
    let Some(val) = json_find_val(json, key) else {
        return default;
    };
    let end = val
        .find(|c: char| {
            !c.is_ascii_digit() && c != '.' && c != '-' && c != '+' && c != 'e' && c != 'E'
        })
        .unwrap_or(val.len());
    val[..end].parse::<f64>().unwrap_or(default)
}

pub(crate) fn json_u64(json: &str, key: &str, default: u64) -> u64 {
    json_f64(json, key, default as f64).round().max(0.0) as u64
}

pub(crate) fn json_usize(json: &str, key: &str, default: usize) -> usize {
    json_f64(json, key, default as f64).round().max(0.0) as usize
}

pub(crate) fn json_bool(json: &str, key: &str, default: bool) -> bool {
    let Some(val) = json_find_val(json, key) else {
        return default;
    };
    if val.starts_with("true") {
        true
    } else if val.starts_with("false") {
        false
    } else {
        default
    }
}

/// Parses `"points":[x0,y0,x1,y1,...]` flat numeric array into `Vec<DVec2>`.
pub(crate) fn json_vec2_array(json: &str, key: &str) -> Vec<DVec2> {
    let Some(val) = json_find_val(json, key) else {
        return Vec::new();
    };
    let Some(rest) = val.strip_prefix('[') else {
        return Vec::new();
    };
    let Some(end) = rest.find(']') else {
        return Vec::new();
    };
    let nums: Vec<f64> = rest[..end]
        .split(',')
        .filter_map(|s| s.trim().parse::<f64>().ok())
        .collect();
    nums.as_chunks::<2>()
        .0
        .iter()
        .map(|c| DVec2::new(c[0], c[1]))
        .collect()
}

/// The points of a list of coordinates, `"points3":[x,y,z,x,y,z]`.
pub(crate) fn json_points(json: &str, key: &str) -> Vec<DVec3> {
    let list = json_find_val(json, key).and_then(|v| v.strip_prefix('[')?.split(']').next());
    let numbers: Vec<f64> = list
        .into_iter()
        .flat_map(|l| l.split(','))
        .filter_map(|v| v.trim().parse().ok())
        .collect();
    numbers
        .as_chunks::<3>()
        .0
        .iter()
        .map(|c| DVec3::new(c[0], c[1], c[2]))
        .collect()
}

/// Parses `"edges":[0,1,2]` numeric array into `Vec<usize>`.
pub(crate) fn json_usize_array(json: &str, key: &str) -> Vec<usize> {
    let Some(val) = json_find_val(json, key) else {
        return Vec::new();
    };
    let Some(rest) = val.strip_prefix('[') else {
        return Vec::new();
    };
    let Some(end) = rest.find(']') else {
        return Vec::new();
    };
    rest[..end]
        .split(',')
        .filter_map(|s| s.trim().parse::<usize>().ok())
        .collect()
}

/// Parses `"ids":[1,2]` numeric array into `Vec<u64>`.
pub(crate) fn json_u64_array(json: &str, key: &str) -> Vec<u64> {
    let Some(val) = json_find_val(json, key) else {
        return Vec::new();
    };
    let Some(rest) = val.strip_prefix('[') else {
        return Vec::new();
    };
    let Some(end) = rest.find(']') else {
        return Vec::new();
    };
    rest[..end]
        .split(',')
        .filter_map(|s| s.trim().parse::<u64>().ok())
        .collect()
}

/// Parses a flat list of numbers.
pub(crate) fn json_f64_array(json: &str, key: &str) -> Vec<f64> {
    let list = json_find_val(json, key).and_then(|v| v.strip_prefix('[')?.split_once(']'));
    list.map_or_else(Vec::new, |(list, _)| {
        (list.split(',').filter_map(|s| s.trim().parse().ok())).collect()
    })
}

/// Resolves target body IDs from either `"ids":[...]` or fallback `"id":N`.
/// The names and values at the top level of a JSON object, as they are written there.
pub(crate) fn json_fields(json: &str) -> Vec<(&str, &str)> {
    let inner = json.trim().trim_start_matches('{');
    let inner = inner.strip_suffix('}').unwrap_or(inner);
    let (mut depth, mut quoted, mut escaped, mut from) = (0, false, false, 0);
    let mut parts = Vec::new();
    for (i, c) in inner.char_indices() {
        match c {
            _ if escaped => escaped = false,
            '\\' if quoted => escaped = true,
            '"' => quoted ^= true,
            _ if quoted => {}
            '[' | '{' => depth += 1,
            ']' | '}' => depth -= 1,
            ',' if depth == 0 => {
                parts.push(&inner[from..i]);
                from = i + 1;
            }
            _ => {}
        }
    }
    parts.push(&inner[from..]);
    let field = |p: &'_ str| -> Option<(usize, usize)> {
        let start = p.find('"')? + 1;
        Some((start, start + p[start..].find('"')?))
    };
    parts
        .into_iter()
        .filter_map(|p| {
            let (a, b) = field(p)?;
            Some((&p[a..b], p[b + 1..].trim_start().strip_prefix(':')?.trim()))
        })
        .collect()
}

pub(crate) fn target_ids_from_json(json: &str) -> Vec<u64> {
    let ids = json_u64_array(json, "ids");
    if !ids.is_empty() {
        return ids;
    }
    let single = json_u64(json, "id", 0);
    if single > 0 { vec![single] } else { Vec::new() }
}
