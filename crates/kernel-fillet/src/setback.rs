use kernel_class_a::Continuity;
use kernel_geom::{BezierCurve, BezierSurface, EdgeSide, ParametricCurve};
use kernel_math::DVec3;
use kernel_variational::{BoundaryRibbon, MultiSidedPatch};

use crate::rolling_ball::{FilletError, FilletRadius, create_g2_class_a_fillet};

/// Complete Class-A setback corner blend: 3 converging `G2` Class-A edge fillets +
/// a genuine Várady & Rockwood multi-sided `MultiSidedPatch` vertex cap:
/// - `3-sided` when `setback == radius` (zero-gap rolling-ball corner)
/// - `6-sided` when `setback > radius` (3 fillet end-curves alternating with 3 planar face spring curves)
#[derive(Debug, Clone)]
pub struct SetbackCornerResult {
    pub edge_fillets: [BezierSurface; 3],
    pub vertex_cap: MultiSidedPatch,
}

/// Builds a smooth cubic spring curve lying strictly on a planar face with outward normal `face_normal`,
/// connecting `p_start` (with incoming tangent `t_start`) to `p_end` (with outgoing tangent `t_end`),
/// together with an inward `G1` tangent ribbon lying strictly in the face plane.
fn make_face_spring_ribbon(
    p_start: DVec3,
    t_start: DVec3,
    p_end: DVec3,
    t_end: DVec3,
    face_normal: DVec3,
    inward_hint: DVec3,
) -> BoundaryRibbon {
    let chord = (p_end - p_start).length();
    let handle = chord * 0.45;
    let p1 = p_start + t_start.normalize() * handle;
    let p2 = p_end - t_end.normalize() * handle;
    let pos = BezierCurve::new(vec![p_start, p1, p2, p_end]).expect("valid cubic spring curve");

    // Inward cross-tangent ribbon strictly orthogonal to `face_normal` (exact G1 with the base face!)
    let n = face_normal.normalize();
    let mut d_mid = inward_hint - inward_hint.dot(n) * n;
    if d_mid.length_squared() < 1e-18 {
        d_mid = (p_end - p_start).cross(n);
    }
    d_mid = d_mid.normalize() * (chord * 0.8);
    let d1 = BezierCurve::new(vec![d_mid, d_mid]).expect("valid constant tangent ribbon");
    BoundaryRibbon::from_curve_g1(pos, d1)
}

/// Constructs a genuine Várady & Rockwood (1997) **Setback Vertex Blend** at a 3-edge orthogonal
/// box corner `corner` (meeting edges along `-X`, `-Y`, `-Z` with outward face normals `+X`, `+Y`, `+Z`):
/// - When `setback == radius`: emits a watertight **3-sided** multi-sided cap (`gap < 1e-12`).
/// - When `setback > radius`: emits Várady & Rockwood's true **6-sided** setback patch
///   (3 fillet end-curves alternating with 3 smooth planar face spring curves, `gap < 1e-12`).
/// - All cross-tangent ribbons are chord-length normalized so the blend is invariant to `edge_length`.
pub fn create_box_corner_setback_blend(
    corner: DVec3,
    edge_length: f64,
    radius: f64,
    setback: f64,
) -> Result<SetbackCornerResult, FilletError> {
    if radius <= 0.0 || setback < radius || edge_length <= setback {
        return Err(FilletError::InvalidRadius);
    }

    let f_x = create_g2_class_a_fillet(
        corner - DVec3::new(setback, 0.0, 0.0),
        corner - DVec3::new(edge_length, 0.0, 0.0),
        DVec3::Y,
        DVec3::Z,
        FilletRadius::Constant(radius),
        0.85,
    )?;
    let f_y = create_g2_class_a_fillet(
        corner - DVec3::new(0.0, setback, 0.0),
        corner - DVec3::new(0.0, edge_length, 0.0),
        DVec3::Z,
        DVec3::X,
        FilletRadius::Constant(radius),
        0.85,
    )?;
    let f_z = create_g2_class_a_fillet(
        corner - DVec3::new(0.0, 0.0, setback),
        corner - DVec3::new(0.0, 0.0, edge_length),
        DVec3::X,
        DVec3::Y,
        FilletRadius::Constant(radius),
        0.85,
    )?;

    // Chord-length normalized G2 ribbons so the cap is invariant to how long the adjacent fillet edges are!
    let r_x = BoundaryRibbon::from_surface_edge_normalized(&f_x, EdgeSide::V0, false, Continuity::G2, 0.85);
    let r_y = BoundaryRibbon::from_surface_edge_normalized(&f_y, EdgeSide::V0, false, Continuity::G2, 0.85);
    let r_z = BoundaryRibbon::from_surface_edge_normalized(&f_z, EdgeSide::V0, false, Continuity::G2, 0.85);

    let ribbons = if (setback - radius).abs() < 1e-9 {
        vec![r_x, r_y, r_z]
    } else {
        // True 6-sided Várady & Rockwood setback loop:
        // r_x ends on +Z face -> spring_z connects to r_y start on +Z face
        // r_y ends on +X face -> spring_x connects to r_z start on +X face
        // r_z ends on +Y face -> spring_y connects to r_x start on +Y face
        let p_x_end = r_x.position.evaluate(1.0).point;
        let p_y_start = r_y.position.evaluate(0.0).point;
        let spring_z = make_face_spring_ribbon(
            p_x_end,
            DVec3::X,
            p_y_start,
            -DVec3::Y,
            DVec3::Z,
            corner - 0.5 * (p_x_end + p_y_start),
        );

        let p_y_end = r_y.position.evaluate(1.0).point;
        let p_z_start = r_z.position.evaluate(0.0).point;
        let spring_x = make_face_spring_ribbon(
            p_y_end,
            DVec3::Y,
            p_z_start,
            -DVec3::Z,
            DVec3::X,
            corner - 0.5 * (p_y_end + p_z_start),
        );

        let p_z_end = r_z.position.evaluate(1.0).point;
        let p_x_start = r_x.position.evaluate(0.0).point;
        let spring_y = make_face_spring_ribbon(
            p_z_end,
            DVec3::Z,
            p_x_start,
            -DVec3::X,
            DVec3::Y,
            corner - 0.5 * (p_z_end + p_x_start),
        );

        vec![r_x, spring_z, r_y, spring_x, r_z, spring_y]
    };

    // Strict 1e-9 watertight loop check (no tolerance hack!)
    let mut cap = MultiSidedPatch::new(ribbons, 1e-9).map_err(|_| FilletError::DegenerateCorner)?;
    cap.fullness = 0.45;
    cap.optimize_interior();

    Ok(SetbackCornerResult {
        edge_fillets: [f_x, f_y, f_z],
        vertex_cap: cap,
    })
}

#[cfg(test)]
mod tests {
    use kernel_math::DVec2;

    use super::*;

    #[test]
    fn box_corner_setback_blend_builds_watertight_3sided_and_6sided_caps() {
        // Equal setback == radius -> exact 3-sided cap, invariant to edge_length
        let short = create_box_corner_setback_blend(DVec3::new(5.0, 5.0, 5.0), 4.0, 1.0, 1.0).unwrap();
        let long = create_box_corner_setback_blend(DVec3::new(5.0, 5.0, 5.0), 40.0, 1.0, 1.0).unwrap();
        assert_eq!(short.vertex_cap.sides(), 3);
        let c_short = short.vertex_cap.evaluate_point(DVec2::ZERO);
        let c_long = long.vertex_cap.evaluate_point(DVec2::ZERO);
        assert!(
            (c_short - c_long).length() < 1e-10,
            "Vertex cap must be invariant to adjacent fillet length: diff={}",
            (c_short - c_long).length()
        );

        // True setback > radius -> exact 6-sided Várady-Rockwood cap with < 1e-9 loop closure!
        let setback6 = create_box_corner_setback_blend(DVec3::new(5.0, 5.0, 5.0), 5.0, 1.0, 1.8).unwrap();
        assert_eq!(setback6.vertex_cap.sides(), 6);
        let c6 = setback6.vertex_cap.evaluate_point(DVec2::ZERO);
        assert!(c6.x < 5.0 && c6.y < 5.0 && c6.z < 5.0);
        assert!(c6.x > 3.0 && c6.y > 3.0 && c6.z > 3.0);
    }
}
