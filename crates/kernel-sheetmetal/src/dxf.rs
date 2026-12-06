use std::fmt::Write as _;

use kernel_math::DVec2;

use crate::bend::BendDirection;

/// Annotated bend crease line on a 2D flat pattern.
#[derive(Debug, Clone)]
pub struct BendLine2D {
    pub start: DVec2,
    pub end: DVec2,
    pub angle_rad: f64,
    pub inner_radius: f64,
    pub bend_allowance: f64,
    pub direction: BendDirection,
    pub label: String,
}

/// Rectangular bend-relief slot automatically notched at the ends of partial-width flanges.
#[derive(Debug, Clone, Copy)]
pub struct BendRelief2D {
    pub min: DVec2,
    pub max: DVec2,
}

/// Complete 2D unfolded flat pattern ready for laser cutting, turret punching, and press-brake forming.
#[derive(Debug, Clone)]
pub struct FlatPattern2D {
    /// Ordered 2D polygon rings of all unfolded flange panels + bend zones (CCW).
    pub panel_polygons: Vec<Vec<DVec2>>,
    /// Merged outer blank bounding box `(min, max)`.
    pub bounds_min: DVec2,
    pub bounds_max: DVec2,
    /// Exact total unfolded neutral-axis sheet area (subtracting cutouts & reliefs).
    pub total_area: f64,
    /// Inner cutout loops (holes, slots) transformed into 2D flat-pattern coordinates.
    pub cutouts: Vec<Vec<DVec2>>,
    /// Bend relief notches generated for partial-width flanges.
    pub reliefs: Vec<BendRelief2D>,
    /// Press-brake bend lines with angle, radius, and UP/DOWN direction.
    pub bend_lines: Vec<BendLine2D>,
}

impl FlatPattern2D {
    pub fn blank_width(&self) -> f64 {
        (self.bounds_max.x - self.bounds_min.x).max(0.0)
    }

    pub fn blank_height(&self) -> f64 {
        (self.bounds_max.y - self.bounds_min.y).max(0.0)
    }
}

/// Exports a `FlatPattern2D` to a manufacturing-ready AutoCAD ASCII **DXF** (R12 compatible)
/// with industry-standard press-brake / laser-cutter layers:
/// - `OUTER_CONTOUR` (white, color 7): unfolded panel & bend zone contours
/// - `INNER_CUTOUTS` (cyan, color 4): punch holes & relief cutouts
/// - `BEND_UP` (red, color 1): upward bend centerlines
/// - `BEND_DOWN` (green, color 3): downward bend centerlines
/// - `BEND_NOTES` (yellow, color 2): text callouts (`UP 90.0 deg R1.50`)
pub fn export_flat_pattern_dxf(pattern: &FlatPattern2D) -> String {
    let mut out = String::with_capacity(4096);
    let _ = writeln!(out, "0\nSECTION\n2\nHEADER\n9\n$ACADVER\n1\nAC1009\n0\nENDSEC");
    let _ = writeln!(out, "0\nSECTION\n2\nTABLES\n0\nTABLE\n2\nLAYER\n70\n5");
    for (layer, color) in [
        ("OUTER_CONTOUR", 7),
        ("INNER_CUTOUTS", 4),
        ("BEND_UP", 1),
        ("BEND_DOWN", 3),
        ("BEND_NOTES", 2),
    ] {
        let _ = writeln!(
            out,
            "0\nLAYER\n2\n{layer}\n70\n0\n62\n{color}\n6\nCONTINUOUS"
        );
    }
    let _ = writeln!(out, "0\nENDTAB\n0\nENDSEC");
    let _ = writeln!(out, "0\nSECTION\n2\nENTITIES");

    let emit_line = |out: &mut String, layer: &str, a: DVec2, b: DVec2| {
        let _ = writeln!(
            out,
            "0\nLINE\n8\n{layer}\n10\n{:.6}\n20\n{:.6}\n30\n0.0\n11\n{:.6}\n21\n{:.6}\n31\n0.0",
            a.x, a.y, b.x, b.y
        );
    };

    for poly in &pattern.panel_polygons {
        let n = poly.len();
        for i in 0..n {
            emit_line(&mut out, "OUTER_CONTOUR", poly[i], poly[(i + 1) % n]);
        }
    }

    for hole in &pattern.cutouts {
        let n = hole.len();
        for i in 0..n {
            emit_line(&mut out, "INNER_CUTOUTS", hole[i], hole[(i + 1) % n]);
        }
    }

    for rel in &pattern.reliefs {
        let p0 = rel.min;
        let p1 = DVec2::new(rel.max.x, rel.min.y);
        let p2 = rel.max;
        let p3 = DVec2::new(rel.min.x, rel.max.y);
        emit_line(&mut out, "INNER_CUTOUTS", p0, p1);
        emit_line(&mut out, "INNER_CUTOUTS", p1, p2);
        emit_line(&mut out, "INNER_CUTOUTS", p2, p3);
        emit_line(&mut out, "INNER_CUTOUTS", p3, p0);
    }

    for bl in &pattern.bend_lines {
        let layer = match bl.direction {
            BendDirection::Up => "BEND_UP",
            BendDirection::Down => "BEND_DOWN",
        };
        emit_line(&mut out, layer, bl.start, bl.end);
        let mid = 0.5 * (bl.start + bl.end);
        let dir_txt = match bl.direction {
            BendDirection::Up => "UP",
            BendDirection::Down => "DN",
        };
        let _ = writeln!(
            out,
            "0\nTEXT\n8\nBEND_NOTES\n10\n{:.6}\n20\n{:.6}\n30\n0.0\n40\n1.5\n1\n{dir_txt} {:.1}deg R{:.2} ({})",
            mid.x,
            mid.y,
            bl.angle_rad.to_degrees(),
            bl.inner_radius,
            bl.label
        );
    }

    let _ = writeln!(out, "0\nENDSEC\n0\nEOF");
    out
}
