//! What cuts a surface, and the pieces that it is cut into.

use kernel_geom::{
    DividedFace, NurbsCurve, NurbsSurface, ParametricCurve, ParametricSurface, TrimmedNurbsSurface,
    nearest_on_surface,
};
use kernel_math::{DVec2, DVec3};
use kernel_ssi::{cuts_by_curve, cuts_by_face};

use crate::objects::kind::BodyKind;

/// How a curve gets onto the surface that it cuts.
pub(crate) const WAYS: &[&str] = &["auto", "nearest", "x", "y", "z"];

/// Whether a curve, or a part of it, runs on a surface.
pub(crate) fn lies_on(curve: &NurbsCurve, surface: &NurbsSurface) -> bool {
    let (from, to) = curve.domain();
    let size = curve.bounding_box();
    let near = 1e-4 * (size.max() - size.min()).length().max(1e-6);
    let on = (0..33).filter(|k| {
        let p = curve.evaluate(from + (to - from) * (f64::from(*k) + 0.5) / 33.0);
        (nearest_on_surface(surface, p.point).1 - p.point).length() < near
    });
    // One that only goes through it is near once.
    on.count() >= 2
}

/// A straight line goes along the axis that the surface faces most, as far as it is across the line.
fn way_of_line(curve: &NurbsCurve, surface: &NurbsSurface) -> Option<DVec3> {
    let (from, to) = curve.domain();
    let [a, b] = [from, to].map(|t| curve.evaluate(t).point);
    let length = (b - a).length();
    if length < 1e-12 {
        return None;
    }
    let way = (b - a) * (1.0 / length);
    let across = |d: DVec3| d - way * d.dot(way);
    if (curve.outline().iter()).any(|p| across(*p - a).length() > 1e-6 * length) {
        return None;
    }
    let uv = nearest_on_surface(surface, 0.5 * (a + b)).0;
    let normal = surface.evaluate(uv.x, uv.y).normal()?;
    [DVec3::Z, DVec3::Y, DVec3::X]
        .into_iter()
        .filter(|axis| axis.dot(way).abs() < 0.9)
        .max_by(|a, b| {
            normal
                .dot(*a)
                .abs()
                .total_cmp(&(normal.dot(*b).abs() + 1e-6))
        })
        .map(|axis| across(axis).normalize())
}

/// The direction along which a curve is moved onto a surface; `None` for the nearest points.
fn way_onto(curve: &NurbsCurve, surface: &NurbsSurface, along: &str) -> Option<DVec3> {
    match along {
        "nearest" => None,
        "x" => Some(DVec3::X),
        "y" => Some(DVec3::Y),
        "z" => Some(DVec3::Z),
        // Flat curves cut like a punch.
        _ if lies_on(curve, surface) => None,
        _ => curve
            .plane()
            .map(|(_, normal)| normal)
            .or_else(|| way_of_line(curve, surface)),
    }
}

/// The curves along which an object cuts a surface, as points of its parameter plane.
fn cuts(surface: &NurbsSurface, by: &BodyKind, along: &str) -> Result<Vec<Vec<DVec2>>, String> {
    if let BodyKind::Curve3D { curve, .. } = by {
        return cuts_by_curve(surface, curve, way_onto(curve, surface, along))
            .map_err(|e| e.to_string());
    }
    Ok((by.faces().iter())
        .flat_map(|f| cuts_by_face(surface, f))
        .collect())
}

/// Cuts a face by objects. Also tells which of them have a part in it.
pub(crate) fn divide(
    face: &TrimmedNurbsSurface,
    by: &[(u64, BodyKind)],
    along: &str,
) -> Result<(DividedFace, Vec<u64>), String> {
    let (mut all, mut used) = (Vec::new(), Vec::new());
    for (id, kind) in by {
        let found = cuts(&face.surface, kind, along)?;
        if !found.is_empty() {
            used.push(*id);
            all.extend(found);
        }
    }
    Ok((face.divide(&all), used))
}
