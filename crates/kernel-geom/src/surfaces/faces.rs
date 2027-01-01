//! Ready-made objects out of trimmed surfaces: boxes, and pulled and turned curves with their flat ends.

use std::f64::consts::TAU;

use kernel_math::{DVec2, DVec3, DVec4};

use crate::curves::nurbs::NurbsCurve;
use crate::frame::Axis3;
use crate::surfaces::analytic::Plane;
use crate::surfaces::basic::BasicSurface;
use crate::surfaces::extrude::extrude_curve_to_nurbs;
use crate::surfaces::nurbs::NurbsSurface;
use crate::surfaces::trimmed::TrimmedNurbsSurface;
use crate::traits::GeomError;

/// The flat face inside of closed curves on one plane, the first one around the others. Its normal
/// points to the side of `up`.
pub fn flat_face(
    outer: &NurbsCurve,
    holes: &[&NurbsCurve],
    up: DVec3,
) -> Result<TrimmedNurbsSurface, GeomError> {
    let (origin, normal) = outer
        .plane()
        .ok_or(GeomError::InvalidParameter("the curve is not flat"))?;
    let normal = if normal.dot(up) < 0.0 {
        -normal
    } else {
        normal
    };
    let frame = Axis3::from_origin_z(origin, normal)?;
    let flat = |c: &NurbsCurve| -> Vec<DVec2> {
        let on = |p: DVec3| {
            DVec2::new(
                (p - origin).dot(frame.x_axis),
                (p - origin).dot(frame.y_axis),
            )
        };
        c.outline().into_iter().map(on).collect()
    };
    let plane = Plane {
        origin,
        x_axis: frame.x_axis,
        y_axis: frame.y_axis,
        u_range: (0.0, 1.0),
        v_range: (0.0, 1.0),
    };
    let holes: Vec<_> = holes.iter().map(|h| flat(h)).collect();
    BasicSurface::Plane(plane).trimmed(&flat(outer), &holes, true)
}

fn moved(c: &NurbsCurve, by: DVec3) -> NurbsCurve {
    let mut c = c.clone();
    for h in c.control_points_hom_mut() {
        *h = DVec4::new(h.x + by.x * h.w, h.y + by.y * h.w, h.z + by.z * h.w, h.w);
    }
    c
}

/// Pulls a curve along `way`, one face for each smooth piece. With `ends` a flat closed curve gets
/// a face at both ends too, and all normals point out.
pub fn extrude_faces(
    curve: &NurbsCurve,
    way: DVec3,
    ends: bool,
) -> Result<Vec<TrimmedNurbsSurface>, GeomError> {
    let mut faces = Vec::new();
    for piece in curve.smooth_pieces() {
        faces.push(TrimmedNurbsSurface::untrimmed(extrude_curve_to_nurbs(
            &piece,
            way,
            way.length(),
        )?));
    }
    let plane = curve
        .plane()
        .filter(|(_, n)| ends && n.dot(way.normalize()).abs() > 1e-6);
    if let Some((_, normal)) = plane {
        // Against the clock around the way, `du × dv` points out.
        if normal.dot(way) < 0.0 {
            faces = faces.iter().map(TrimmedNurbsSurface::reversed).collect();
        }
        faces.push(flat_face(curve, &[], -way)?);
        faces.push(flat_face(&moved(curve, way), &[], way)?);
    }
    Ok(faces)
}

/// Turns a curve around an axis, one face for each smooth piece. With `ends` a flat closed curve
/// that does not go all the way round gets a face at both ends, and all normals point out.
pub fn revolve_faces(
    curve: &NurbsCurve,
    origin: DVec3,
    axis: DVec3,
    angle: f64,
    ends: bool,
) -> Result<Vec<TrimmedNurbsSurface>, GeomError> {
    let on_axis = |p: DVec3| {
        let d = p - origin;
        (d - axis * d.dot(axis) / axis.length_squared()).length()
    };
    let mut faces = Vec::new();
    for piece in curve.smooth_pieces() {
        // A piece along the axis makes no surface.
        if piece.outline().iter().all(|p| on_axis(*p) < 1e-9) {
            continue;
        }
        faces.push(TrimmedNurbsSurface::untrimmed(NurbsSurface::revolve(
            &piece, origin, axis, angle,
        )?));
    }
    if let Some((middle, normal)) = curve.plane().filter(|_| ends) {
        let way = axis.cross(middle - origin) * angle.signum();
        if normal.dot(way) > 0.0 {
            faces = faces.iter().map(TrimmedNurbsSurface::reversed).collect();
        }
        if angle.abs() < TAU - 1e-9 {
            faces.push(flat_face(curve, &[], -way)?);
            let mut end = curve.clone();
            let k = axis.normalize();
            let (sin, cos) = angle.sin_cos();
            let turn = |v: DVec3| v * cos + k.cross(v) * sin + k * (k.dot(v) * (1.0 - cos));
            for h in end.control_points_hom_mut() {
                let p = origin + turn(h.truncate() / h.w - origin);
                *h = DVec4::new(p.x * h.w, p.y * h.w, p.z * h.w, h.w);
            }
            faces.push(flat_face(&end, &[], turn(way))?);
        }
    }
    Ok(faces)
}

/// The six sides of a box, with their normals outwards.
pub fn box_faces(min: DVec3, max: DVec3) -> Result<Vec<TrimmedNurbsSurface>, GeomError> {
    let base = [
        DVec3::new(min.x, min.y, min.z),
        DVec3::new(max.x, min.y, min.z),
        DVec3::new(max.x, max.y, min.z),
        DVec3::new(min.x, max.y, min.z),
    ];
    let outline = NurbsCurve::polyline(&[base[0], base[1], base[2], base[3], base[0]])?;
    extrude_faces(&outline, DVec3::Z * (max.z - min.z), true)
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::f64::consts::FRAC_PI_2;

    use crate::mesh::tessellate::tessellate_faces;

    fn volume(faces: &[TrimmedNurbsSurface]) -> f64 {
        let m = tessellate_faces(faces, 48, 48);
        let p = |i: u32| m.positions[i as usize];
        m.triangles
            .iter()
            .map(|t| p(t[0]).dot(p(t[1]).cross(p(t[2]))))
            .sum::<f64>()
            / 6.0
    }

    fn frame() -> Axis3 {
        Axis3::from_origin_z(
            DVec3::new(1.0, -2.0, 0.5),
            DVec3::new(0.3, 0.5, 0.8).normalize(),
        )
        .unwrap()
    }

    #[test]
    fn closed_shapes_have_their_volume_and_outward_normals() {
        let pi = std::f64::consts::PI;
        let sides = box_faces(DVec3::new(-1.0, 0.0, 2.0), DVec3::new(2.0, 4.0, 4.0)).unwrap();
        assert!(sides.len() == 6 && sides.iter().all(TrimmedNurbsSurface::is_whole));
        assert!((volume(&sides) - 24.0).abs() < 1e-9);
        let f = frame();
        let circle = NurbsCurve::circle(f, 1.5).unwrap();
        for way in [f.z_axis * 3.0, -f.z_axis * 3.0] {
            let tube = extrude_faces(&circle, way, true).unwrap();
            assert_eq!(tube.len(), 3);
            assert!(
                (volume(&tube) - pi * 1.5 * 1.5 * 3.0).abs() < 0.1,
                "{}",
                volume(&tube)
            );
        }
        let ring = NurbsCurve::circle(
            Axis3 {
                origin: f.origin + f.x_axis * 4.0,
                x_axis: f.x_axis,
                y_axis: f.z_axis,
                z_axis: -f.y_axis,
            },
            1.0,
        )
        .unwrap();
        for (angle, faces) in [(TAU, 1), (-FRAC_PI_2, 3), (2.0, 3)] {
            let torus = revolve_faces(&ring, f.origin, f.z_axis, angle, true).unwrap();
            assert_eq!(torus.len(), faces);
            let exact = pi * 4.0 * f64::abs(angle);
            assert!(
                (volume(&torus) - exact).abs() < 0.01 * exact,
                "{angle} {} {exact}",
                volume(&torus)
            );
        }
    }
}
