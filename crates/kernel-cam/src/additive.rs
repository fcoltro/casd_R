use std::collections::HashMap;
use std::f64::consts::PI;
use std::fmt::Write as _;

use kernel_brep::{BRep, SolidId};
use kernel_math::{DVec2, DVec3};

use crate::pocket::{offset_polygon_2d, point_in_polygon_2d, polygon_signed_area_2d};

/// Interior infill topology for FDM / additive 3D printing.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum InfillPattern {
    /// Alternating `45°` / `135°` linear hatch infill.
    Rectilinear,
    /// Continuous phase-shifted 2D/3D sinusoidal TPMS Gyroid wave infill.
    Gyroid,
}

/// Complete FDM / Additive Manufacturing slicing & extrusion parameters.
#[derive(Debug, Clone, Copy)]
pub struct AdditiveConfig {
    pub layer_height: f64,
    pub nozzle_diameter: f64,
    pub wall_perimeters: usize,
    /// Infill volumetric fill ratio in `[0.0, 1.0]` (e.g., `0.20` = 20% infill).
    pub infill_density: f64,
    pub infill_pattern: InfillPattern,
    /// Maximum unsupported overhang angle from horizontal (degrees, e.g., `45.0`).
    pub overhang_angle_deg: f64,
    pub print_speed_mm_min: f64,
    pub travel_speed_mm_min: f64,
    pub filament_diameter: f64,
    pub nozzle_temp_c: u16,
    pub bed_temp_c: u16,
}

impl Default for AdditiveConfig {
    fn default() -> Self {
        Self {
            layer_height: 0.25,
            nozzle_diameter: 0.4,
            wall_perimeters: 2,
            infill_density: 0.25,
            infill_pattern: InfillPattern::Gyroid,
            overhang_angle_deg: 45.0,
            print_speed_mm_min: 3000.0,
            travel_speed_mm_min: 7200.0,
            filament_diameter: 1.75,
            nozzle_temp_c: 210,
            bed_temp_c: 60,
        }
    }
}

/// One horizontal 3D-printed slice layer containing outer wall loops, clipped interior infill
/// toolpaths, and automatic overhang support pillar paths.
#[derive(Debug, Clone)]
pub struct AdditiveLayer {
    pub layer_index: usize,
    pub z: f64,
    pub perimeters: Vec<Vec<DVec2>>,
    pub infill_segments: Vec<[DVec2; 2]>,
    pub support_segments: Vec<[DVec2; 2]>,
}

/// Complete layer-by-layer 3D printing build plan generated from a closed [`BRep`] solid.
#[derive(Debug, Clone)]
pub struct AdditiveSlicePlan {
    pub layers: Vec<AdditiveLayer>,
    pub overhang_face_count: usize,
    pub support_pillar_count: usize,
    pub total_extrusion_length_mm: f64,
    pub total_filament_mm: f64,
}

fn slice_horizontal_contours(
    positions: &[DVec3],
    triangles: &[[u32; 3]],
    z: f64,
) -> Vec<Vec<DVec2>> {
    const EPS_P: f64 = 1e-11;
    let mut segs: Vec<(DVec2, DVec2)> = Vec::new();

    for &[ia, ib, ic] in triangles {
        let (a, b, c) = (ia as usize, ib as usize, ic as usize);
        if a >= positions.len() || b >= positions.len() || c >= positions.len() {
            continue;
        }
        let pts = [positions[a], positions[b], positions[c]];
        let tn = (pts[1] - pts[0]).cross(pts[2] - pts[0]);
        if tn.length_squared() < 1e-24 {
            continue;
        }
        let mut d = [0.0; 3];
        for k in 0..3 {
            let raw = pts[k].z - z;
            d[k] = if raw.abs() < EPS_P { EPS_P } else { raw };
        }
        let mut hits = [DVec2::new(0.0, 0.0); 2];
        let mut cnt = 0usize;
        for e in 0..3 {
            let en = (e + 1) % 3;
            if (d[e] > 0.0 && d[en] < 0.0) || (d[e] < 0.0 && d[en] > 0.0) {
                let t = d[e] / (d[e] - d[en]);
                let p = pts[e] + (pts[en] - pts[e]) * t;
                if cnt < 2 {
                    hits[cnt] = DVec2::new(p.x, p.y);
                    cnt += 1;
                }
            }
        }
        if cnt == 2 {
            let seg = hits[1] - hits[0];
            if seg.length_squared() < 1e-18 {
                continue;
            }
            let desired = DVec2::new(-tn.y, tn.x);
            if desired.dot(seg) >= 0.0 {
                segs.push((hits[0], hits[1]));
            } else {
                segs.push((hits[1], hits[0]));
            }
        }
    }

    let quant = |p: DVec2| -> (i64, i64) {
        ((p.x * 1e4).round() as i64, (p.y * 1e4).round() as i64)
    };
    let mut start_map: HashMap<(i64, i64), Vec<usize>> = HashMap::new();
    for (idx, &(s, _)) in segs.iter().enumerate() {
        start_map.entry(quant(s)).or_default().push(idx);
    }

    let mut used = vec![false; segs.len()];
    let mut loops = Vec::new();
    for seed in 0..segs.len() {
        if used[seed] {
            continue;
        }
        used[seed] = true;
        let (p0, mut cur) = segs[seed];
        let mut chain = vec![p0, cur];
        loop {
            if (cur - p0).length() < 5e-4 && chain.len() >= 3 {
                chain.pop();
                break;
            }
            let q = quant(cur);
            let mut next_idx = None;
            let mut best_d2 = (1e-3_f64).powi(2);
            for dx in -1..=1 {
                for dy in -1..=1 {
                    if let Some(cands) = start_map.get(&(q.0 + dx, q.1 + dy)) {
                        for &ci in cands {
                            if !used[ci] {
                                let d2 = (segs[ci].0 - cur).length_squared();
                                if d2 < best_d2 {
                                    best_d2 = d2;
                                    next_idx = Some(ci);
                                }
                            }
                        }
                    }
                }
            }
            let Some(ni) = next_idx else {
                break;
            };
            used[ni] = true;
            cur = segs[ni].1;
            chain.push(cur);
        }
        if chain.len() >= 3 {
            let mut clean = Vec::with_capacity(chain.len());
            let m = chain.len();
            for i in 0..m {
                let prev = chain[(i + m - 1) % m];
                let curr = chain[i];
                let next = chain[(i + 1) % m];
                if (curr - prev).normalize().dot((next - curr).normalize()) < 1.0 - 1e-6 {
                    clean.push(curr);
                }
            }
            if clean.len() >= 3 && polygon_signed_area_2d(&clean).abs() > 1e-5 {
                loops.push(clean);
            }
        }
    }
    loops
}

/// Clips a straight line `(origin + t * dir)` against a set of 2D contours (outer + holes)
/// via exact even-odd ray-edge parameter sorting, returning interior segments `[a, b]`.
fn clip_line_to_contours(
    origin: DVec2,
    dir: DVec2,
    contours: &[Vec<DVec2>],
) -> Vec<[DVec2; 2]> {
    let normal = DVec2::new(-dir.y, dir.x);
    let mut ts: Vec<f64> = Vec::new();
    for poly in contours {
        let m = poly.len();
        for i in 0..m {
            let a = poly[i];
            let b = poly[(i + 1) % m];
            let da = (a - origin).dot(normal);
            let db = (b - origin).dot(normal);
            if (da > 0.0 && db <= 0.0) || (da <= 0.0 && db > 0.0) {
                let alpha = da / (da - db);
                let p = a + (b - a) * alpha;
                ts.push((p - origin).dot(dir));
            }
        }
    }
    ts.sort_by(|a, b| a.total_cmp(b));
    let mut out = Vec::new();
    for &[t0, t1] in ts.as_chunks::<2>().0 {
        if t1 - t0 > 1e-4 {
            out.push([origin + dir * t0, origin + dir * t1]);
        }
    }
    out
}

/// Slices a closed [`BRep`] solid layer-by-layer for **Additive Manufacturing (3D Printing)**:
/// - Generates concentric inward wall perimeters,
/// - Generates clipped `Rectilinear` (45°/135°) or 3D phase-shifted `Gyroid` interior infill,
/// - Automatically detects downward overhangs (`n.z < -cos(overhang_angle_deg)`) above the build
///   plate and constructs vertical support pillars underneath them!
pub fn slice_brep_for_3d_printing(
    brep: &BRep,
    solid_id: SolidId,
    cfg: AdditiveConfig,
) -> AdditiveSlicePlan {
    let (positions, _, triangles) = brep.tessellate_solid(solid_id);
    if positions.is_empty() || triangles.is_empty() {
        return AdditiveSlicePlan {
            layers: Vec::new(),
            overhang_face_count: 0,
            support_pillar_count: 0,
            total_extrusion_length_mm: 0.0,
            total_filament_mm: 0.0,
        };
    }

    let mut bmin = DVec3::splat(f64::INFINITY);
    let mut bmax = DVec3::splat(f64::NEG_INFINITY);
    for &p in &positions {
        bmin = DVec3::new(bmin.x.min(p.x), bmin.y.min(p.y), bmin.z.min(p.z));
        bmax = DVec3::new(bmax.x.max(p.x), bmax.y.max(p.y), bmax.z.max(p.z));
    }
    let lh = cfg.layer_height.max(0.05);
    let n_layers = (((bmax.z - bmin.z) / lh).ceil() as usize).max(1);

    // 1. Detect overhang faces and synthesize vertical support pillars `(x, y, z_bottom, z_top)`
    let overhang_thresh = -cfg.overhang_angle_deg.to_radians().cos();
    let mut overhang_face_count = 0usize;
    let mut pillars: Vec<(DVec2, f64, f64)> = Vec::new();
    let pillar_step = (cfg.nozzle_diameter * 4.0).max(1.2);

    if let Some(solid) = brep.solids.get(solid_id) {
        for &fid in &solid.faces {
            let Some(face) = brep.faces.get(fid) else {
                continue;
            };
            let n = face.normal.normalize();
            let cen = brep.face_centroid(fid);
            if n.z < overhang_thresh && cen.z > bmin.z + lh * 1.5 {
                overhang_face_count += 1;
                let pts: Vec<DVec3> = face
                    .vertices
                    .iter()
                    .filter_map(|&v| brep.vertices.get(v).map(|vt| vt.point))
                    .collect();
                let poly2: Vec<DVec2> = pts.iter().map(|p| DVec2::new(p.x, p.y)).collect();
                let mut fmin = DVec2::new(f64::INFINITY, f64::INFINITY);
                let mut fmax = DVec2::new(f64::NEG_INFINITY, f64::NEG_INFINITY);
                for &q in &poly2 {
                    fmin = DVec2::new(fmin.x.min(q.x), fmin.y.min(q.y));
                    fmax = DVec2::new(fmax.x.max(q.x), fmax.y.max(q.y));
                }
                let mut x = fmin.x + 0.5 * pillar_step;
                while x < fmax.x {
                    let mut y = fmin.y + 0.5 * pillar_step;
                    while y < fmax.y {
                        let q = DVec2::new(x, y);
                        if point_in_polygon_2d(q, &poly2) {
                            pillars.push((q, bmin.z, (cen.z - lh).max(bmin.z)));
                        }
                        y += pillar_step;
                    }
                    x += pillar_step;
                }
                if pillars.is_empty() {
                    pillars.push((DVec2::new(cen.x, cen.y), bmin.z, (cen.z - lh).max(bmin.z)));
                }
            }
        }
    }

    let spacing = (cfg.nozzle_diameter / cfg.infill_density.clamp(0.05, 1.0)).max(cfg.nozzle_diameter);
    let mut layers = Vec::with_capacity(n_layers);
    let mut total_ext = 0.0_f64;

    for li in 0..n_layers {
        let z = bmin.z + (li as f64 + 0.5) * lh;
        let raw_contours = slice_horizontal_contours(&positions, &triangles, z);

        // Build wall perimeters + innermost infill boundary
        let mut perimeters = Vec::new();
        let mut infill_bounds = Vec::new();
        for c in &raw_contours {
            let signed_a = polygon_signed_area_2d(c);
            let sign = if signed_a >= 0.0 { 1.0 } else { -1.0 };
            for w in 0..cfg.wall_perimeters.max(1) {
                let inset = sign * (0.5 + w as f64) * cfg.nozzle_diameter;
                if let Some(ring) = offset_polygon_2d(c, inset) {
                    perimeters.push(ring);
                }
            }
            let inf_inset = sign * (cfg.wall_perimeters as f64 + 0.25) * cfg.nozzle_diameter;
            if let Some(ib) = offset_polygon_2d(c, inf_inset) {
                infill_bounds.push(ib);
            }
        }

        // Generate interior infill segments
        let mut infill_segments = Vec::new();
        if !infill_bounds.is_empty() && cfg.infill_density > 0.01 {
            match cfg.infill_pattern {
                InfillPattern::Rectilinear => {
                    let ang = if li % 2 == 0 {
                        std::f64::consts::FRAC_PI_4
                    } else {
                        3.0 * std::f64::consts::FRAC_PI_4
                    };
                    let dir = DVec2::new(ang.cos(), ang.sin());
                    let perp = DVec2::new(-dir.y, dir.x);
                    let diag = ((bmax.x - bmin.x).hypot(bmax.y - bmin.y)) * 0.6;
                    let center = DVec2::new(0.5 * (bmin.x + bmax.x), 0.5 * (bmin.y + bmax.y));
                    let mut off = -diag;
                    while off <= diag {
                        let segs = clip_line_to_contours(center + perp * off, dir, &infill_bounds);
                        infill_segments.extend(segs);
                        off += spacing;
                    }
                }
                InfillPattern::Gyroid => {
                    let amp = spacing * 0.35;
                    let omega = 2.0 * PI / (spacing * 2.0);
                    let phase = (z / (spacing * 2.0)) * 2.0 * PI;
                    let dx = (spacing * 0.25).clamp(0.25, 1.0);
                    let mut y0 = bmin.y - spacing;
                    while y0 <= bmax.y + spacing {
                        let mut x = bmin.x;
                        let mut prev_inside: Option<DVec2> = None;
                        while x <= bmax.x + dx {
                            let y = y0 + amp * (omega * x + phase).sin();
                            let pt = DVec2::new(x, y);
                            // Check parity across outer+hole infill bounds
                            let inside = infill_bounds
                                .iter()
                                .filter(|poly| point_in_polygon_2d(pt, poly))
                                .count()
                                % 2
                                == 1;
                            if inside {
                                if let Some(prev) = prev_inside {
                                    infill_segments.push([prev, pt]);
                                }
                                prev_inside = Some(pt);
                            } else {
                                prev_inside = None;
                            }
                            x += dx;
                        }
                        y0 += spacing;
                    }
                }
            }
        }

        // Generate support pillar zig-zag segments strictly outside current model slice
        let mut support_segments = Vec::new();
        let half_p = pillar_step * 0.35;
        for &(p_xy, z_lo, z_hi) in &pillars {
            if z < z_lo || z > z_hi {
                continue;
            }
            let inside_part = raw_contours
                .iter()
                .filter(|c| point_in_polygon_2d(p_xy, c))
                .count()
                % 2
                == 1;
            if !inside_part {
                let (a, b) = if li % 2 == 0 {
                    (
                        DVec2::new(p_xy.x - half_p, p_xy.y),
                        DVec2::new(p_xy.x + half_p, p_xy.y),
                    )
                } else {
                    (
                        DVec2::new(p_xy.x, p_xy.y - half_p),
                        DVec2::new(p_xy.x, p_xy.y + half_p),
                    )
                };
                support_segments.push([a, b]);
            }
        }

        for ring in &perimeters {
            for i in 0..ring.len() {
                total_ext += (ring[(i + 1) % ring.len()] - ring[i]).length();
            }
        }
        for &[a, b] in &infill_segments {
            total_ext += (b - a).length();
        }
        for &[a, b] in &support_segments {
            total_ext += (b - a).length();
        }

        layers.push(AdditiveLayer {
            layer_index: li,
            z,
            perimeters,
            infill_segments,
            support_segments,
        });
    }

    // Exact volumetric filament conversion: A_extrusion / A_filament
    let area_ext = cfg.nozzle_diameter * lh;
    let area_fil = PI * (0.5 * cfg.filament_diameter).powi(2);
    let total_filament_mm = total_ext * (area_ext / area_fil.max(1e-9));

    AdditiveSlicePlan {
        layers,
        overhang_face_count,
        support_pillar_count: pillars.len(),
        total_extrusion_length_mm: total_ext,
        total_filament_mm,
    }
}

/// Exports an [`AdditiveSlicePlan`] to standard Marlin / Klipper / RepRap FDM **3D-Printing G-Code**
/// with heater controls (`M104`/`M140`/`M109`/`M190`), homing (`G28`), volumetric `E`-axis filament
/// extrusion, and per-layer perimeter/infill/support sections.
pub fn export_additive_gcode(plan: &AdditiveSlicePlan, cfg: AdditiveConfig) -> String {
    let mut out = String::with_capacity(plan.layers.len() * 512 + 512);
    let _ = writeln!(out, "; AETHER KERNEL ADDITIVE SLICER");
    let _ = writeln!(
        out,
        "; LAYERS={} OVERHANGS={} SUPPORTS={} FILAMENT={:.2}MM",
        plan.layers.len(),
        plan.overhang_face_count,
        plan.support_pillar_count,
        plan.total_filament_mm
    );
    let _ = writeln!(out, "M140 S{}", cfg.bed_temp_c);
    let _ = writeln!(out, "M104 S{}", cfg.nozzle_temp_c);
    let _ = writeln!(out, "M190 S{}", cfg.bed_temp_c);
    let _ = writeln!(out, "M109 S{}", cfg.nozzle_temp_c);
    let _ = writeln!(out, "G28");
    let _ = writeln!(out, "G90");
    let _ = writeln!(out, "M82");
    let _ = writeln!(out, "G92 E0.0000");

    let e_per_mm = (cfg.nozzle_diameter * cfg.layer_height)
        / (PI * (0.5 * cfg.filament_diameter).powi(2)).max(1e-9);
    let mut e_acc = 0.0_f64;

    for layer in &plan.layers {
        let _ = writeln!(out, ";LAYER:{}", layer.layer_index);
        let _ = writeln!(out, "G0 Z{:.3} F{:.0}", layer.z, cfg.travel_speed_mm_min);

        for ring in &layer.perimeters {
            if ring.len() < 2 {
                continue;
            }
            let _ = writeln!(
                out,
                "G0 X{:.3} Y{:.3} F{:.0}",
                ring[0].x, ring[0].y, cfg.travel_speed_mm_min
            );
            for i in 1..=ring.len() {
                let prev = ring[i - 1];
                let cur = ring[i % ring.len()];
                e_acc += (cur - prev).length() * e_per_mm;
                let _ = writeln!(
                    out,
                    "G1 X{:.3} Y{:.3} E{:.5} F{:.0}",
                    cur.x, cur.y, e_acc, cfg.print_speed_mm_min
                );
            }
        }
        for &[a, b] in &layer.infill_segments {
            let _ = writeln!(out, "G0 X{:.3} Y{:.3} F{:.0}", a.x, a.y, cfg.travel_speed_mm_min);
            e_acc += (b - a).length() * e_per_mm;
            let _ = writeln!(
                out,
                "G1 X{:.3} Y{:.3} E{:.5} F{:.0}",
                b.x, b.y, e_acc, cfg.print_speed_mm_min
            );
        }
        for &[a, b] in &layer.support_segments {
            let _ = writeln!(out, "G0 X{:.3} Y{:.3} F{:.0}", a.x, a.y, cfg.travel_speed_mm_min);
            e_acc += (b - a).length() * e_per_mm;
            let _ = writeln!(
                out,
                "G1 X{:.3} Y{:.3} E{:.5} F{:.0}",
                b.x, b.y, e_acc, cfg.print_speed_mm_min
            );
        }
    }

    let _ = writeln!(out, "M104 S0");
    let _ = writeln!(out, "M140 S0");
    let _ = writeln!(out, "M84");
    out
}
