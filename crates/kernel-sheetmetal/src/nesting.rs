use std::fmt::Write as _;

use kernel_math::{DVec2, segments_intersect_2d_exact};

/// One 2D sheet-metal blank contour to be nested onto a rectangular stock sheet.
#[derive(Debug, Clone)]
pub struct NestPart2D {
    pub id: String,
    /// Outer closed 2D polygon boundary (CCW or CW — normalized internally).
    pub contour_ccw: Vec<DVec2>,
    /// Allowed placement orientations in degrees (e.g., `[0.0, 90.0, 180.0, 270.0]`).
    pub allow_rotations_deg: Vec<f64>,
}

/// Final nested placement of one 2D sheet blank on the stock sheet.
#[derive(Debug, Clone)]
pub struct NestedPlacement {
    pub part_id: String,
    pub translation: DVec2,
    pub rotation_deg: f64,
    pub placed_polygon: Vec<DVec2>,
    pub bbox_min: DVec2,
    pub bbox_max: DVec2,
}

/// Complete 2D sheet nesting layout and material utilization report.
#[derive(Debug, Clone)]
pub struct NestingReport {
    pub sheet_width: f64,
    pub sheet_height: f64,
    pub kerf_gap: f64,
    pub placements: Vec<NestedPlacement>,
    pub unplaced: Vec<String>,
    pub total_part_area: f64,
    pub used_strip_width: f64,
    pub sheet_utilization: f64,
    pub strip_utilization: f64,
}

fn poly_area(pts: &[DVec2]) -> f64 {
    let n = pts.len();
    if n < 3 {
        return 0.0;
    }
    let mut s = 0.0;
    for i in 0..n {
        let a = pts[i];
        let b = pts[(i + 1) % n];
        s += a.x * b.y - b.x * a.y;
    }
    0.5 * s
}

fn poly_bbox(pts: &[DVec2]) -> (DVec2, DVec2) {
    let mut min_x = f64::INFINITY;
    let mut min_y = f64::INFINITY;
    let mut max_x = f64::NEG_INFINITY;
    let mut max_y = f64::NEG_INFINITY;
    for &p in pts {
        min_x = min_x.min(p.x);
        min_y = min_y.min(p.y);
        max_x = max_x.max(p.x);
        max_y = max_y.max(p.y);
    }
    (DVec2::new(min_x, min_y), DVec2::new(max_x, max_y))
}

fn rotate_and_normalize_origin(pts: &[DVec2], deg: f64) -> (Vec<DVec2>, DVec2) {
    let (s, c) = deg.to_radians().sin_cos();
    let mut rot: Vec<DVec2> = pts
        .iter()
        .map(|&p| DVec2::new(p.x * c - p.y * s, p.x * s + p.y * c))
        .collect();
    let (bmin, bmax) = poly_bbox(&rot);
    for p in &mut rot {
        *p = *p - bmin;
    }
    (rot, bmax - bmin)
}

fn point_in_poly(p: DVec2, poly: &[DVec2]) -> bool {
    let n = poly.len();
    if n < 3 {
        return false;
    }
    let mut inside = false;
    let mut j = n - 1;
    for i in 0..n {
        let pi = poly[i];
        let pj = poly[j];
        if (pi.y > p.y) != (pj.y > p.y) {
            let x_int = pj.x + (p.y - pj.y) * (pi.x - pj.x) / (pi.y - pj.y);
            if p.x < x_int {
                inside = !inside;
            }
        }
        j = i;
    }
    inside
}

fn point_seg_dist_sq(p: DVec2, a: DVec2, b: DVec2) -> f64 {
    let ab = b - a;
    let l2 = ab.length_squared();
    if l2 < 1e-24 {
        return (p - a).length_squared();
    }
    let t = ((p - a).dot(ab) / l2).clamp(0.0, 1.0);
    (p - (a + ab * t)).length_squared()
}

fn seg_seg_dist_sq(a0: DVec2, a1: DVec2, b0: DVec2, b1: DVec2) -> f64 {
    if segments_intersect_2d_exact(a0, a1, b0, b1) {
        return 0.0;
    }
    point_seg_dist_sq(a0, b0, b1)
        .min(point_seg_dist_sq(a1, b0, b1))
        .min(point_seg_dist_sq(b0, a0, a1))
        .min(point_seg_dist_sq(b1, a0, a1))
}

/// Exact true-shape 2D polygon collision & laser-kerf clearance test (works on both convex
/// AND concave L-shaped / notched blanks!). Returns `true` if `a` and `b` overlap or approach
/// closer than `kerf`.
pub fn polygons_violate_kerf(
    a: &[DVec2],
    a_min: DVec2,
    a_max: DVec2,
    b: &[DVec2],
    b_min: DVec2,
    b_max: DVec2,
    kerf: f64,
) -> bool {
    if a_max.x + kerf < b_min.x
        || b_max.x + kerf < a_min.x
        || a_max.y + kerf < b_min.y
        || b_max.y + kerf < a_min.y
    {
        return false;
    }
    let k2 = (kerf - 1e-7).max(0.0).powi(2);

    // 1. Check all edge-edge pairs (intersection or closer than kerf)
    let na = a.len();
    let nb = b.len();
    for i in 0..na {
        let a0 = a[i];
        let a1 = a[(i + 1) % na];
        for j in 0..nb {
            let b0 = b[j];
            let b1 = b[(j + 1) % nb];
            if seg_seg_dist_sq(a0, a1, b0, b1) < k2 || segments_intersect_2d_exact(a0, a1, b0, b1) {
                return true;
            }
        }
    }

    // 2. Check full containment (one polygon strictly inside another, including midpoints!)
    if point_in_poly(a[0], b) || point_in_poly(b[0], a) {
        return true;
    }
    let mid_a = (a[0] + a[1 % na]) * 0.5;
    let mid_b = (b[0] + b[1 % nb]) * 0.5;
    point_in_poly(mid_a, b) || point_in_poly(mid_b, a)
}

/// Packs arbitrary convex or concave 2D sheet-metal blanks onto a `[0, sheet_w] × [0, sheet_h]`
/// rectangular stock sheet with minimum laser/plasma `kerf_gap` using true-shape **Bottom-Left-Fill
/// (BLF)** with multi-angle rotation search and continuous binary-search compaction!
pub fn nest_parts_on_sheet(
    parts: &[NestPart2D],
    sheet_w: f64,
    sheet_h: f64,
    kerf_gap: f64,
) -> NestingReport {
    let kerf = kerf_gap.max(0.0);

    // Sort parts by descending polygon area (largest blanks first)
    let mut order: Vec<(usize, f64)> = parts
        .iter()
        .enumerate()
        .map(|(i, p)| (i, poly_area(&p.contour_ccw).abs()))
        .collect();
    order.sort_by(|a, b| b.1.total_cmp(&a.1));

    let mut placements: Vec<NestedPlacement> = Vec::with_capacity(parts.len());
    let mut unplaced = Vec::new();
    let mut total_part_area = 0.0;
    let mut used_strip_width = 0.0_f64;

    let collides = |poly: &[DVec2], bmin: DVec2, bmax: DVec2, placed: &[NestedPlacement]| -> bool {
        if bmin.x < -1e-7 || bmin.y < -1e-7 || bmax.x > sheet_w + 1e-7 || bmax.y > sheet_h + 1e-7 {
            return true;
        }
        placed.iter().any(|p| {
            polygons_violate_kerf(poly, bmin, bmax, &p.placed_polygon, p.bbox_min, p.bbox_max, kerf)
        })
    };

    for (idx, area) in order {
        let part = &parts[idx];
        if part.contour_ccw.len() < 3 || area <= 1e-9 {
            unplaced.push(part.id.clone());
            continue;
        }
        let rotations: Vec<f64> = if part.allow_rotations_deg.is_empty() {
            vec![0.0, 90.0, 180.0, 270.0]
        } else {
            part.allow_rotations_deg.clone()
        };

        type NestCand = (f64, f64, f64, Vec<DVec2>, DVec2, DVec2, DVec2, f64);
        let mut best_cand: Option<NestCand> = None;

        for &rot_deg in &rotations {
            let (norm_poly, size) = rotate_and_normalize_origin(&part.contour_ccw, rot_deg);
            if size.x > sheet_w + 1e-7 || size.y > sheet_h + 1e-7 {
                continue;
            }

            // Build candidate X and Y anchor coordinates (edge anchors + coarse strip sweep)
            let mut xs = vec![0.0];
            let mut ys = vec![0.0];
            for pl in &placements {
                xs.push((pl.bbox_max.x + kerf).min(sheet_w - size.x));
                xs.push(pl.bbox_min.x);
                ys.push((pl.bbox_max.y + kerf).min(sheet_h - size.y));
                ys.push(pl.bbox_min.y);
            }
            let grid_n = 10usize;
            for k in 1..grid_n {
                let fx = (sheet_w - size.x) * (k as f64) / (grid_n as f64);
                let fy = (sheet_h - size.y) * (k as f64) / (grid_n as f64);
                xs.push(fx);
                ys.push(fy);
            }
            xs.sort_by(|a, b| a.total_cmp(b));
            xs.dedup_by(|a, b| (*a - *b).abs() < 1e-3);
            ys.sort_by(|a, b| a.total_cmp(b));
            ys.dedup_by(|a, b| (*a - *b).abs() < 1e-3);

            for &cx in &xs {
                if cx < 0.0 || cx + size.x > sheet_w + 1e-7 {
                    continue;
                }
                for &cy in &ys {
                    if cy < 0.0 || cy + size.y > sheet_h + 1e-7 {
                        continue;
                    }
                    let mut tx = cx;
                    let mut ty = cy;
                    let make_poly = |x: f64, y: f64| -> (Vec<DVec2>, DVec2, DVec2) {
                        let tr = DVec2::new(x, y);
                        let moved: Vec<DVec2> = norm_poly.iter().map(|&p| p + tr).collect();
                        (moved, tr, tr + size)
                    };

                    let (p0, b0, b1) = make_poly(tx, ty);
                    if collides(&p0, b0, b1, &placements) {
                        continue;
                    }

                    // Binary-search compact downward (min Y) then leftward (min X) for true-shape interlocking!
                    for _ in 0..2 {
                        // Slide left
                        let mut lo = 0.0;
                        let mut hi = tx;
                        for _ in 0..10 {
                            let mid = 0.5 * (lo + hi);
                            let (pm, m0, m1) = make_poly(mid, ty);
                            if !collides(&pm, m0, m1, &placements) {
                                hi = mid;
                            } else {
                                lo = mid;
                            }
                        }
                        tx = hi;

                        // Slide down
                        let mut lo = 0.0;
                        let mut hi = ty;
                        for _ in 0..10 {
                            let mid = 0.5 * (lo + hi);
                            let (pm, m0, m1) = make_poly(tx, mid);
                            if !collides(&pm, m0, m1, &placements) {
                                hi = mid;
                            } else {
                                lo = mid;
                            }
                        }
                        ty = hi;
                    }

                    let (pf, fmin, fmax) = make_poly(tx, ty);
                    let new_strip = used_strip_width.max(fmax.x);
                    let score = (new_strip, fmax.x, ty);
                    let is_better = best_cand.as_ref().is_none_or(|b| {
                        score.0 < b.0 - 1e-4
                            || ((score.0 - b.0).abs() <= 1e-4
                                && (score.1 < b.1 - 1e-4
                                    || ((score.1 - b.1).abs() <= 1e-4 && score.2 < b.2)))
                    });
                    if is_better {
                        best_cand = Some((
                            score.0,
                            score.1,
                            score.2,
                            pf,
                            DVec2::new(tx, ty),
                            fmin,
                            fmax,
                            rot_deg,
                        ));
                    }
                }
            }
        }

        if let Some((_, _, _, placed_polygon, translation, bbox_min, bbox_max, rotation_deg)) =
            best_cand
        {
            used_strip_width = used_strip_width.max(bbox_max.x);
            total_part_area += area;
            placements.push(NestedPlacement {
                part_id: part.id.clone(),
                translation,
                rotation_deg,
                placed_polygon,
                bbox_min,
                bbox_max,
            });
        } else {
            unplaced.push(part.id.clone());
        }
    }

    let sheet_area = (sheet_w * sheet_h).max(1e-9);
    let strip_area = (used_strip_width * sheet_h).max(1e-9);

    NestingReport {
        sheet_width: sheet_w,
        sheet_height: sheet_h,
        kerf_gap: kerf,
        placements,
        unplaced,
        total_part_area,
        used_strip_width,
        sheet_utilization: total_part_area / sheet_area,
        strip_utilization: if used_strip_width > 1e-9 {
            total_part_area / strip_area
        } else {
            0.0
        },
    }
}

/// Exports a multi-part [`NestingReport`] cutting sheet directly to layered AutoCAD DXF
/// (`SHEET_BORDER`, `PART_CONTOURS`, `PART_LABELS`) ready for laser/plasma/waterjet cutting.
pub fn export_nested_layout_dxf(report: &NestingReport) -> String {
    let mut out = String::with_capacity(4096);
    let _ = writeln!(out, "0\nSECTION\n2\nHEADER\n9\n$ACADVER\n1\nAC1009\n0\nENDSEC");
    let _ = writeln!(out, "0\nSECTION\n2\nENTITIES");

    fn emit_line(out: &mut String, layer: &str, a: DVec2, b: DVec2) {
        let _ = writeln!(
            out,
            "0\nLINE\n8\n{layer}\n10\n{:.6}\n20\n{:.6}\n30\n0.0\n11\n{:.6}\n21\n{:.6}\n31\n0.0",
            a.x, a.y, b.x, b.y
        );
    }

    // Stock sheet perimeter
    let c = [
        DVec2::new(0.0, 0.0),
        DVec2::new(report.sheet_width, 0.0),
        DVec2::new(report.sheet_width, report.sheet_height),
        DVec2::new(0.0, report.sheet_height),
    ];
    for i in 0..4 {
        emit_line(&mut out, "SHEET_BORDER", c[i], c[(i + 1) % 4]);
    }

    for pl in &report.placements {
        let m = pl.placed_polygon.len();
        for i in 0..m {
            emit_line(
                &mut out,
                "PART_CONTOURS",
                pl.placed_polygon[i],
                pl.placed_polygon[(i + 1) % m],
            );
        }
        let cen = (pl.bbox_min + pl.bbox_max) * 0.5;
        let _ = writeln!(
            out,
            "0\nTEXT\n8\nPART_LABELS\n10\n{:.6}\n20\n{:.6}\n30\n0.0\n40\n2.5\n1\n{} ({:.0}deg)",
            cen.x, cen.y, pl.part_id, pl.rotation_deg
        );
    }

    let _ = writeln!(out, "0\nENDSEC\n0\nEOF");
    out
}
