//! What cuts a surface, and the pieces that it is cut into.

use std::collections::BTreeSet;

use kernel_geom::{
    DividedFace, NearestOn, NurbsCurve, NurbsSurface, ParametricCurve, ParametricSurface,
    TrimmedNurbsSurface, nearest_on_surface,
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
    let places = NearestOn::new(surface);
    let on = (0..33).filter(|k| {
        let p = curve.evaluate(from + (to - from) * (f64::from(*k) + 0.5) / 33.0);
        places.distance(p.point) < near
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
pub(crate) fn way_onto(curve: &NurbsCurve, surface: &NurbsSurface, along: &str) -> Option<DVec3> {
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

/// A side of something that cuts: the object, its surface, and 1 for the left of the cut.
type Side = [u64; 3];

/// A surface cut by objects.
#[derive(Debug)]
pub(crate) struct Cut {
    pub pieces: DividedFace,
    /// The objects that have a part in it.
    pub by: Vec<u64>,
    /// For each piece the sides on which it lies.
    sides: Vec<BTreeSet<Side>>,
}

/// Cuts a face by objects.
pub(crate) fn divide(
    face: &TrimmedNurbsSurface,
    by: &[(u64, BodyKind)],
    along: &str,
) -> Result<Cut, String> {
    let surface = &face.surface;
    let mut cuts: Vec<([u64; 2], Vec<DVec2>)> = Vec::new();
    for (id, kind) in by {
        if let BodyKind::Curve3D { curve, .. } = kind {
            let found = cuts_by_curve(surface, curve, way_onto(curve, surface, along));
            let found = found.map_err(|e| e.to_string())?;
            cuts.extend(found.into_iter().map(|c| ([*id, 0], c)));
        } else {
            for (k, f) in (0..).zip(&kind.faces()) {
                cuts.extend(cuts_by_face(surface, f).into_iter().map(|c| ([*id, k], c)));
            }
        }
    }
    let lines: Vec<Vec<DVec2>> = cuts.iter().map(|c| c.1.clone()).collect();
    let pieces = face.divide(&lines);
    let mut sides = vec![BTreeSet::new(); pieces.len()];
    for ([id, k], line) in cuts.iter().filter(|_| pieces.len() > 1) {
        for w in line.windows(2).step_by(line.len() / 16 + 1) {
            if let [Some(left), Some(right)] = pieces.beside(w[0], w[1])
                && left != right
            {
                sides[left].insert([*id, *k, 1]);
                sides[right].insert([*id, *k, 0]);
            }
        }
    }
    let mut used: Vec<u64> = cuts.iter().map(|c| c.0[0]).collect();
    used.dedup();
    Ok(Cut {
        pieces,
        by: used,
        sides,
    })
}

impl Cut {
    /// The sides of a piece as numbers in a row.
    pub(crate) fn sides_of(&self, piece: usize) -> Vec<u64> {
        self.sides
            .get(piece)
            .into_iter()
            .flatten()
            .flatten()
            .copied()
            .collect()
    }

    /// The piece on the given sides of what cuts, wherever that is now. If several are, or without
    /// any, the one nearest to `uv`.
    pub(crate) fn piece_on(&self, sides: &[u64], uv: DVec2) -> Option<usize> {
        let wanted: BTreeSet<Side> = sides.as_chunks::<3>().0.iter().copied().collect();
        let wrong = |k: usize| {
            if wanted.is_empty() {
                0
            } else {
                self.sides[k].symmetric_difference(&wanted).count()
            }
        };
        let off = self.pieces.distances(uv);
        (0..off.len()).min_by(|a, b| wrong(*a).cmp(&wrong(*b)).then(off[*a].total_cmp(&off[*b])))
    }
}
