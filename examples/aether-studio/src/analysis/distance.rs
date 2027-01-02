//! The shortest way from one object to another.

use kernel_geom::{NurbsSurface, TrimmedNurbsSurface};
use kernel_math::DVec3;
use kernel_mesh::shortest_distance_meshes;

use crate::document::state::SceneBody;
use crate::objects::kind::BodyKind;

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Shortest {
    pub from: DVec3,
    pub to: DVec3,
    /// Found on the surfaces and curves themselves, and not only on their display.
    pub exact: bool,
}

impl Shortest {
    pub fn length(&self) -> f64 {
        (self.to - self.from).length()
    }
}

/// The display of an object as triangles. Those of a curve are as thin as its lines.
fn triangles(b: &SceneBody) -> (Vec<DVec3>, Vec<[u32; 3]>) {
    let c = &b.cache;
    if !c.triangles.is_empty() && !matches!(b.kind, BodyKind::Curve3D { .. }) {
        return (c.positions.clone(), c.triangles.clone());
    }
    let points = c.edge_lines.iter().flatten().copied().collect();
    let lines = (0..c.edge_lines.len() as u32)
        .map(|i| [2 * i, 2 * i + 1, 2 * i + 1])
        .collect();
    (points, lines)
}

/// Finds the nearest point near to where the search is.
type Nearest = Box<dyn Fn(DVec3) -> DVec3>;

/// The curve, or the surface that `near` is on.
fn exact(b: &SceneBody, near: DVec3) -> Option<Nearest> {
    if let BodyKind::Curve3D { curve, .. } = &b.kind {
        let curve = curve.clone();
        return Some(Box::new(move |p| curve.closest_point(p).1));
    }
    let on = |f: &TrimmedNurbsSurface| {
        let (u, v, _, far) = f.surface.closest_point(near);
        f.contains_uv(u, v).then_some(far)
    };
    let (_, surface): (f64, NurbsSurface) = (b.kind.faces().into_iter())
        .filter_map(|f| Some((on(&f)?, f.surface)))
        .min_by(|a, b| a.0.total_cmp(&b.0))?;
    Some(Box::new(move |p| surface.closest_point(p).2))
}

/// Whether the object has this point, and not only the surface before it was trimmed.
fn has(b: &SceneBody, p: DVec3) -> bool {
    let faces = b.kind.faces();
    faces.is_empty()
        || faces.iter().any(|f| {
            let (u, v, _, far) = f.surface.closest_point(p);
            far < 1e-7 && f.contains_uv(u, v)
        })
}

/// `None` if one of them has nothing to measure.
pub fn shortest(a: &SceneBody, b: &SceneBody) -> Option<Shortest> {
    let (shown_a, shown_b) = (triangles(a), triangles(b));
    let found = shortest_distance_meshes(&shown_a.0, &shown_a.1, &shown_b.0, &shown_b.1)?;
    let coarse = Shortest {
        from: found.point_a,
        to: found.point_b,
        exact: false,
    };
    let (Some(on_a), Some(on_b)) = (exact(a, coarse.from), exact(b, coarse.to)) else {
        return Some(coarse);
    };
    // To and fro between the two until neither moves any more.
    let (mut from, mut to) = (on_a(coarse.from), on_b(coarse.to));
    for _ in 0..60 {
        let next = on_b(from);
        let back = on_a(next);
        let moved = (next - to).length() + (back - from).length();
        (from, to) = (back, next);
        if moved < 1e-10 {
            break;
        }
    }
    let fine = Shortest {
        from,
        to,
        exact: true,
    };
    // The display is off by little. What is much farther is not the shortest.
    let size = (a.cache.aabb_max - a.cache.aabb_min)
        .length()
        .max((b.cache.aabb_max - b.cache.aabb_min).length());
    let good = fine.length() <= coarse.length() + 2e-3 * size && has(a, from) && has(b, to);
    Some(if good { fine } else { coarse })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::document::state::StudioDoc;
    use crate::parameters::sheet::FormulaSheetState;

    fn distance(commands: [&str; 2]) -> Shortest {
        let mut doc = StudioDoc::new();
        let sheet = FormulaSheetState::default();
        for c in [r#"{"op":"preset","preset":"empty"}"#]
            .iter()
            .chain(&commands)
        {
            doc.run(c, &sheet).unwrap();
        }
        shortest(&doc.bodies[0], &doc.bodies[1]).unwrap()
    }

    #[test]
    fn shortest_ways_are_exact() {
        let ball = r#"{"op":"create_sphere","r":1,"x":0,"y":0,"z":0}"#;
        // From ball to ball, along a direction that no corner of the display has.
        let d = distance([
            ball,
            r#"{"op":"create_sphere","r":0.5,"x":3,"y":1.3,"z":0.7}"#,
        ]);
        let middles = DVec3::new(3.0, 1.3, 0.7).length();
        assert!(
            d.exact && (d.length() - (middles - 1.5)).abs() < 1e-7,
            "{d:?}"
        );

        // Lines have no triangles.
        let line = r#"{"op":"create_curve","kind":"line","points3":[-5,2,0.1,5,2,0.1]}"#;
        let d = distance([ball, line]);
        let want = DVec3::new(0.0, 2.0, 0.1).length() - 1.0;
        assert!(d.exact && (d.length() - want).abs() < 1e-7, "{d:?}");

        // Through one another.
        let d = distance([
            ball,
            r#"{"op":"create_box","w":1,"h":1,"d":4,"x":0,"y":0,"z":0}"#,
        ]);
        assert!(d.length() < 1e-7, "{d:?}");
    }
}
