//! Loops on surfaces that close on themselves.

use std::f64::consts::{FRAC_PI_2, PI, TAU};

use kernel_geom::Axis3;
use kernel_math::{DVec2, DVec3};

/// Analytic surfaces whose `u` (and, for the torus, `v`) parameter wraps every `2π`.
#[derive(Debug, Clone, Copy)]
pub(super) enum PeriodicKind {
    Cylinder,
    /// Frame origin at the apex, `v` measured along the axis.
    Cone,
    Sphere {
        radius: f64,
    },
    Torus {
        major: f64,
    },
}

impl PeriodicKind {
    /// Maps a surface point to raw `(u, v)`. The flag is true at a pole or apex, where `u` is undefined.
    fn project(self, ax: Axis3, p: DVec3) -> (DVec2, bool) {
        let d = p - ax.origin;
        let (x, y, z) = (d.dot(ax.x_axis), d.dot(ax.y_axis), d.dot(ax.z_axis));
        let r = x.hypot(y);
        let u = y.atan2(x);
        match self {
            Self::Cylinder => (DVec2::new(u, z), false),
            Self::Cone => {
                let singular = r < 1e-6;
                (DVec2::new(u, if singular { 0.0 } else { z }), singular)
            }
            Self::Sphere { radius } => {
                if r < 1e-6 * radius.max(1.0) {
                    (DVec2::new(u, FRAC_PI_2.copysign(z)), true)
                } else {
                    (DVec2::new(u, (z / radius).clamp(-1.0, 1.0).asin()), false)
                }
            }
            Self::Torus { major } => (DVec2::new(u, z.atan2(r - major)), false),
        }
    }
}

/// Boundary loop unwrapped into continuous `(u, v)`.
struct UvLoop {
    /// For a winding loop the first point is repeated at the end, offset by the full turn.
    pts: Vec<DVec2>,
    /// Net turns in `u` and `v`; both zero for a loop that closes in the parameter plane.
    turns: [i32; 2],
}

impl UvLoop {
    fn winds(&self) -> bool {
        self.turns != [0, 0]
    }

    /// Moves the start of a loop winding along `axis` to point `k`, keeping it continuous.
    fn rotate_start(&mut self, axis: usize, k: usize) {
        let n = self.pts.len() - 1;
        let period = f64::from(self.turns[axis]) * TAU;
        let rotated = (0..=n)
            .map(|i| {
                let mut p = self.pts[(k + i) % n];
                p[axis] += period * ((k + i) / n) as f64;
                p
            })
            .collect();
        self.pts = rotated;
    }

    fn reverse(&mut self) {
        self.pts.reverse();
        self.turns = self.turns.map(|t| -t);
    }
}

fn wrap_pi(a: f64) -> f64 {
    a - (a / TAU).round() * TAU
}

fn uv_bounds(pts: &[DVec2]) -> (DVec2, DVec2) {
    pts.iter().fold(
        (DVec2::splat(f64::INFINITY), DVec2::splat(f64::NEG_INFINITY)),
        |(lo, hi), &p| (lo.min(p), hi.max(p)),
    )
}

/// Unwraps one 3D loop. `ccw` states that the face interior lies to the left of the loop when
/// looking against the natural surface normal, which decides which way `u` jumps across a pole.
fn unwrap_periodic_loop(kind: PeriodicKind, ax: Axis3, pts: &[DVec3], ccw: bool) -> Option<UvLoop> {
    let raw: Vec<(DVec2, bool)> = pts.iter().map(|&p| kind.project(ax, p)).collect();
    let n = raw.len();
    let start = raw.iter().position(|&(_, singular)| !singular)?;
    let first = raw[start].0;
    let mut out = vec![first];
    let mut prev = first;
    let mut pole_v: Option<f64> = None;
    for i in 1..=n {
        let (p, singular) = raw[(start + i) % n];
        if singular {
            pole_v = Some(p.y);
            continue;
        }
        let mut du = wrap_pi(p.x - prev.x);
        if let Some(v) = pole_v.take() {
            // The interior is west of a northbound path and east of a southbound one.
            let mut positive = (v > 0.0) != ccw;
            if du.abs() < 1e-6 {
                // In and out along one seam: undo the turn already made, if there was one.
                du = 0.0;
                let made = prev.x - first.x;
                if made.abs() > PI {
                    positive = made < 0.0;
                }
            }
            if positive && du <= 0.0 {
                du += TAU;
            } else if !positive && du >= 0.0 {
                du -= TAU;
            }
            out.push(DVec2::new(prev.x, v));
            out.push(DVec2::new(prev.x + du, v));
        }
        let v = if matches!(kind, PeriodicKind::Torus { .. }) {
            prev.y + wrap_pi(p.y - prev.y)
        } else {
            p.y
        };
        prev = DVec2::new(prev.x + du, v);
        out.push(prev);
    }
    let turns = [
        ((prev.x - first.x) / TAU).round() as i32,
        ((prev.y - first.y) / TAU).round() as i32,
    ];
    if turns == [0, 0] {
        out.pop();
    }
    Some(UvLoop { pts: out, turns })
}

/// Projects the boundary loops of a periodic face into one closed outer `(u, v)` polygon plus holes.
///
/// Faces written without a seam edge have boundary loops that wind around the surface. Two such
/// loops are joined into a band, and a single one is closed over the pole or apex it surrounds.
/// With no loops at all, the whole closed surface is returned.
pub(super) fn periodic_face_uv(
    kind: PeriodicKind,
    ax: Axis3,
    loops: &[Vec<DVec3>],
    ccw: bool,
) -> Option<(Vec<DVec2>, Vec<Vec<DVec2>>)> {
    let mut uv: Vec<UvLoop> = loops
        .iter()
        .filter_map(|l| unwrap_periodic_loop(kind, ax, l, ccw))
        .collect();
    if uv.is_empty() {
        let (v0, v1) = match kind {
            PeriodicKind::Sphere { .. } => (-FRAC_PI_2, FRAC_PI_2),
            PeriodicKind::Torus { .. } => (0.0, TAU),
            PeriodicKind::Cylinder | PeriodicKind::Cone => return None,
        };
        let full = vec![
            DVec2::new(0.0, v0),
            DVec2::new(TAU, v0),
            DVec2::new(TAU, v1),
            DVec2::new(0.0, v1),
        ];
        return Some((full, Vec::new()));
    }

    let mut outer = uv.remove(uv.iter().position(UvLoop::winds).unwrap_or(0));
    if outer.winds() {
        let axis = usize::from(outer.turns[0] == 0);
        let partner = uv
            .iter()
            .position(|l| l.turns[axis].abs() == outer.turns[axis].abs() && l.turns[1 - axis] == 0)
            .map(|i| uv.remove(i));

        // Put the artificial seam where it does not cross a hole.
        let hole_spans: Vec<(f64, f64)> = uv
            .iter()
            .map(|l| {
                let (lo, hi) = uv_bounds(&l.pts);
                (0.5 * (lo[axis] + hi[axis]), 0.5 * (hi[axis] - lo[axis]))
            })
            .collect();
        let clear = |p: &DVec2| {
            hole_spans
                .iter()
                .all(|&(mid, half)| wrap_pi(p[axis] - mid).abs() > half + 1e-9)
        };
        if let Some(k) = outer.pts.iter().position(clear)
            && k + 1 < outer.pts.len()
        {
            outer.rotate_start(axis, k);
        }

        let forward = outer.turns[axis] > 0;
        let (seam_start, seam_end) = (outer.pts[0], *outer.pts.last()?);
        if let Some(mut other) = partner {
            if (other.turns[axis] > 0) == forward {
                other.reverse();
            }
            let dist = |p: &DVec2| wrap_pi(p[axis] - seam_end[axis]).abs();
            let k = (0..other.pts.len() - 1)
                .min_by(|&a, &b| dist(&other.pts[a]).total_cmp(&dist(&other.pts[b])))?;
            other.rotate_start(axis, k);
            let mut by = DVec2::ZERO;
            by[axis] = ((seam_end[axis] - other.pts[0][axis]) / TAU).round() * TAU;
            if matches!(kind, PeriodicKind::Torus { .. }) {
                // Either side of the torus joins the two loops; the interior is on the left.
                let cross = 1 - axis;
                let gap = other.pts[0][cross] - seam_end[cross];
                let positive = (forward == ccw) == (axis == 0);
                by[cross] = if positive {
                    gap.rem_euclid(TAU) - gap
                } else {
                    -(-gap).rem_euclid(TAU) - gap
                };
            }
            outer.pts.extend(other.pts.iter().map(|&p| p + by));
        } else {
            let close_v = match kind {
                PeriodicKind::Sphere { .. } if forward == ccw => FRAC_PI_2,
                PeriodicKind::Sphere { .. } => -FRAC_PI_2,
                PeriodicKind::Cone => 0.0,
                PeriodicKind::Cylinder | PeriodicKind::Torus { .. } => return None,
            };
            outer.pts.push(DVec2::new(seam_end.x, close_v));
            outer.pts.push(DVec2::new(seam_start.x, close_v));
        }
    }

    // Bring every hole onto the same turn as the outer polygon.
    let (lo, hi) = uv_bounds(&outer.pts);
    let mid = (lo + hi) * 0.5;
    let holes = uv
        .into_iter()
        .map(|l| {
            let (hlo, hhi) = uv_bounds(&l.pts);
            let d = mid - (hlo + hhi) * 0.5;
            let by = DVec2::new(
                (d.x / TAU).round() * TAU,
                if matches!(kind, PeriodicKind::Torus { .. }) {
                    (d.y / TAU).round() * TAU
                } else {
                    0.0
                },
            );
            l.pts.into_iter().map(|p| p + by).collect()
        })
        .collect();
    Some((outer.pts, holes))
}
