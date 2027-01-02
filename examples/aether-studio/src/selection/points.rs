//! Moving control points: along the directions of the surface itself, and softly, so that those
//! around them follow a part of the way.

use kernel_geom::surfaces::curvature::robust_normal;
use kernel_geom::{NurbsSurface, ParametricCurve};
use kernel_math::{DVec3, DVec4};

use crate::document::json::{json_bool, json_f64, json_str, json_usize};
use crate::objects::kind::BodyKind;
use crate::selection::modal::ModalAxis;

/// The points of a surface, or of a curve, which is a single row.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Rows {
    /// The place of its first point among those of the object.
    start: usize,
    nu: usize,
    nv: usize,
    /// Whether the last point of a row lies on the first.
    round_u: bool,
    round_v: bool,
}

impl Rows {
    fn len(&self) -> usize {
        self.nu * self.nv
    }

    fn holds(&self, index: usize) -> bool {
        (self.start..self.start + self.len()).contains(&index)
    }

    fn at(&self, index: usize) -> (usize, usize) {
        (
            (index - self.start) / self.nv,
            (index - self.start) % self.nv,
        )
    }

    /// How many points there are between this one and the nearest edge. The ends of a curve are
    /// its edges.
    fn rows_to_edge(&self, (i, j): (usize, usize)) -> usize {
        let along = |k: usize, n: usize, round: bool| {
            if n == 1 || round {
                usize::MAX
            } else {
                k.min(n - 1 - k)
            }
        };
        along(i, self.nu, self.round_u).min(along(j, self.nv, self.round_v))
    }

    /// How many points there are between two, over the seam if that is shorter.
    fn between(&self, a: (usize, usize), b: (usize, usize)) -> f64 {
        let along = |a: usize, b: usize, n: usize, round: bool| {
            let d = a.abs_diff(b);
            (if round { d.min(n - 1 - d) } else { d }) as f64
        };
        along(a.0, b.0, self.nu, self.round_u).hypot(along(a.1, b.1, self.nv, self.round_v))
    }
}

/// Which points to add to the picked ones.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum More {
    /// The whole row in the first direction.
    AlongU,
    AlongV,
    /// Those next to them.
    Around,
    All,
}

/// The control points of an object, in rows, and the directions of the surface at each of them:
/// out of it, along U and along V.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct PointField {
    rows: Vec<Rows>,
    ways: Vec<[DVec3; 3]>,
    /// Points of edges that lie at the same place.
    meeting: Vec<Vec<usize>>,
}

/// How to move points.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Push {
    pub axis: ModalAxis,
    /// The way, unless the axis follows the surface.
    pub by: DVec3,
    /// How far along an axis that follows the surface.
    pub value: f64,
    /// Up to this many rows around the picked points go a part of the way.
    pub soft: usize,
    /// So many rows at the edges do not go with the picked points.
    pub hold: usize,
    /// Edge points at the same place stay together.
    pub joined: bool,
}

impl Push {
    pub(crate) fn read(json: &str) -> Self {
        let get = |key: &str| json_f64(json, key, 0.0);
        Self {
            axis: match json_str(json, "along", "").as_str() {
                "normal" => ModalAxis::Normal,
                "u" => ModalAxis::AlongU,
                "v" => ModalAxis::AlongV,
                _ => ModalAxis::Free,
            },
            by: DVec3::new(get("dx"), get("dy"), get("dz")),
            value: get("by"),
            soft: json_usize(json, "soft", 0),
            hold: json_usize(json, "hold", 0),
            joined: json_bool(json, "joined", false),
        }
    }

    /// The options of the command.
    pub(crate) fn json(&self) -> String {
        let way = match self.axis.along() {
            Some(name) => format!(r#""along":"{name}","by":{:.5}"#, self.value),
            None => format!(
                r#""dx":{:.5},"dy":{:.5},"dz":{:.5}"#,
                self.by.x, self.by.y, self.by.z
            ),
        };
        let more = if self.soft > 0 {
            format!(r#","soft":{},"hold":{}"#, self.soft, self.hold)
        } else {
            String::new()
        };
        format!(r#"{way}{more},"joined":{}"#, self.joined)
    }
}

/// Groups of `points` at the same place. Each comes with its index.
fn groups(mut points: Vec<(usize, DVec3)>) -> Vec<Vec<usize>> {
    let size = points.iter().map(|p| p.1.length()).fold(1.0, f64::max);
    let near = 1e-7 * size;
    points.sort_by(|a, b| a.1.x.total_cmp(&b.1.x));
    let mut taken = vec![false; points.len()];
    let mut out = Vec::new();
    for k in 0..points.len() {
        if taken[k] {
            continue;
        }
        let mut group = vec![points[k].0];
        for m in k + 1..points.len() {
            if points[m].1.x - points[k].1.x > near {
                break;
            }
            if !taken[m] && (points[m].1 - points[k].1).length() <= near {
                taken[m] = true;
                group.push(points[m].0);
            }
        }
        if group.len() > 1 {
            out.push(group);
        }
    }
    out
}

fn place(h: &DVec4) -> DVec3 {
    h.truncate() / h.w
}

fn unit(v: DVec3) -> DVec3 {
    if v.length() > 1e-12 {
        v.normalize()
    } else {
        DVec3::ZERO
    }
}

/// The parameter that a control point belongs to.
fn middle_knot(knots: &[f64], degree: usize, k: usize) -> f64 {
    knots[k + 1..=k + degree].iter().sum::<f64>() / degree as f64
}

fn ways_of_surface(s: &NurbsSurface) -> Vec<[DVec3; 3]> {
    let (nu, nv) = (s.nu(), s.nv());
    let hom = s.control_points_hom();
    let at = |i: usize, j: usize| place(&hom[i * nv + j]);
    let mut out = Vec::with_capacity(nu * nv);
    for i in 0..nu {
        for j in 0..nv {
            let u = unit(at((i + 1).min(nu - 1), j) - at(i.saturating_sub(1), j));
            let v = unit(at(i, (j + 1).min(nv - 1)) - at(i, j.saturating_sub(1)));
            let (ku, kv) = (
                middle_knot(s.knots_u(), s.deg_u(), i),
                middle_knot(s.knots_v(), s.deg_v(), j),
            );
            let n = robust_normal(s, ku, kv).unwrap_or_else(|| unit(u.cross(v)));
            out.push([n, u, v]);
        }
    }
    out
}

fn ways_of_points(p: &[DVec3]) -> Vec<[DVec3; 3]> {
    let last = p.len() - 1;
    (0..p.len())
        .map(|k| {
            let (a, b) = (p[k.saturating_sub(1)], p[(k + 1).min(last)]);
            let u = unit(b - a);
            // To the outside of the bend, at the ends as at the point next to them.
            let k = k.clamp(1, last.max(2) - 1).min(last);
            let bend = p[k] * 2.0 - p[k - 1.min(k)] - p[(k + 1).min(last)];
            let n = unit(bend - u * bend.dot(u));
            let n = if n == DVec3::ZERO {
                let up = if u.z.abs() < 0.9 { DVec3::Z } else { DVec3::X };
                unit(up - u * up.dot(u))
            } else {
                n
            };
            [n, u, unit(u.cross(n))]
        })
        .collect()
}

impl PointField {
    pub fn of(kind: &BodyKind) -> Self {
        let mut field = Self::default();
        let mut edges = Vec::new();
        if let BodyKind::Curve3D { curve, .. } = kind {
            debug_assert!(curve.domain().1 > curve.domain().0);
            let points: Vec<DVec3> = curve.control_points_hom().iter().map(place).collect();
            field.add(points.len(), 1, &points);
            field.ways = ways_of_points(&points);
            edges.extend([(0, points[0]), (points.len() - 1, points[points.len() - 1])]);
        }
        for f in kind.faces() {
            let hom = f.surface.control_points_hom();
            let points: Vec<DVec3> = hom.iter().map(place).collect();
            let (nu, nv) = (f.surface.nu(), f.surface.nv());
            field.add(nu, nv, &points);
            edges.extend((points.iter().enumerate()).filter_map(|(k, p)| {
                let at_edge = k < nv || k >= points.len() - nv || k % nv == 0 || k % nv == nv - 1;
                at_edge.then_some((field.ways.len() + k, *p))
            }));
            field.ways.extend(ways_of_surface(&f.surface));
        }
        field.meeting = groups(edges);
        field
    }

    fn add(&mut self, nu: usize, nv: usize, points: &[DVec3]) {
        let same = |a: usize, b: usize| (points[a] - points[b]).length() < 1e-7;
        self.rows.push(Rows {
            start: self.ways.len(),
            nu,
            nv,
            round_u: nu > 2 && (0..nv).all(|j| same(j, (nu - 1) * nv + j)),
            round_v: nv > 2 && (0..nu).all(|i| same(i * nv, i * nv + nv - 1)),
        });
    }

    pub fn len(&self) -> usize {
        self.ways.len()
    }

    /// Whether the points have rows in two directions.
    pub fn is_surface(&self) -> bool {
        self.rows.iter().any(|r| r.nv > 1)
    }

    /// The direction of an axis that follows the surface.
    fn way(&self, axis: ModalAxis, index: usize) -> Option<DVec3> {
        let ways = self.ways.get(index)?;
        match axis {
            ModalAxis::Normal => Some(ways[0]),
            ModalAxis::AlongU => Some(ways[1]),
            ModalAxis::AlongV => Some(ways[2]),
            _ => None,
        }
    }

    /// The direction that all of `picked` go together, for the cursor.
    pub fn common_way(&self, axis: ModalAxis, picked: &[usize]) -> Option<DVec3> {
        let first = self.way(axis, *picked.first()?)?;
        let sum = (picked.iter().filter_map(|i| self.way(axis, *i))).fold(DVec3::ZERO, |a, b| {
            a + if b.dot(first) < 0.0 { -b } else { b }
        });
        Some(if sum.length() > 1e-9 {
            unit(sum)
        } else {
            first
        })
    }

    /// The points to move and how far each one goes, from 0 to 1. Up to `soft` rows around those
    /// that are `picked` go a part of the way. The `hold` rows at the edges stay, unless picked.
    fn weights(&self, picked: &[usize], soft: usize, hold: usize) -> Vec<(usize, f64)> {
        let mut out: Vec<(usize, f64)> = picked.iter().map(|i| (*i, 1.0)).collect();
        if soft == 0 {
            return out;
        }
        for rows in &self.rows {
            let of: Vec<(usize, usize)> = (picked.iter())
                .filter(|i| rows.holds(**i))
                .map(|i| rows.at(*i))
                .collect();
            if of.is_empty() {
                continue;
            }
            for index in rows.start..rows.start + rows.len() {
                let (i, j) = rows.at(index);
                if rows.rows_to_edge((i, j)) < hold || picked.contains(&index) {
                    continue;
                }
                let far = (of.iter())
                    .map(|at| rows.between((i, j), *at))
                    .fold(f64::INFINITY, f64::min);
                let t = far / (soft as f64 + 1.0);
                if t < 1.0 {
                    out.push((index, (1.0 - t * t).powi(2)));
                }
            }
        }
        out
    }

    /// Where each point goes.
    pub fn moves(&self, picked: &[usize], push: &Push) -> Vec<(usize, DVec3)> {
        let weights = self.weights(picked, push.soft, push.hold);
        let mut out: Vec<(usize, DVec3)> = (weights.iter())
            .map(|&(i, w)| {
                let way = self.way(push.axis, i);
                (i, way.map_or(push.by, |way| way * push.value) * w)
            })
            .collect();
        if push.joined {
            for group in &self.meeting {
                let lead = (out.iter())
                    .filter(|m| group.contains(&m.0))
                    .map(|m| m.1)
                    .reduce(|a, b| if b.length() > a.length() { b } else { a });
                if let Some(by) = lead {
                    out.retain(|m| !group.contains(&m.0));
                    out.extend(group.iter().map(|i| (*i, by)));
                }
            }
        }
        out
    }

    /// The picked points and more of them.
    pub fn more(&self, picked: &[usize], more: More) -> Vec<usize> {
        let mut out = picked.to_vec();
        for rows in &self.rows {
            let of: Vec<(usize, usize)> = (picked.iter())
                .filter(|i| rows.holds(**i))
                .map(|i| rows.at(*i))
                .collect();
            for index in rows.start..rows.start + rows.len() {
                let (i, j) = rows.at(index);
                let takes = of.iter().any(|&(a, b)| match more {
                    More::AlongU => j == b,
                    More::AlongV => i == a,
                    More::Around => i.abs_diff(a) <= 1 && j.abs_diff(b) <= 1,
                    More::All => true,
                });
                if takes && !out.contains(&index) {
                    out.push(index);
                }
            }
        }
        out
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// 5 × 4 points, flat at z = 0 with X along U.
    fn sheet() -> BodyKind {
        let points: Vec<DVec3> = (0..20)
            .map(|k| DVec3::new(f64::from(k / 4), f64::from(k % 4), 0.0))
            .collect();
        let u = vec![0.0, 0.0, 0.0, 0.0, 0.5, 1.0, 1.0, 1.0, 1.0];
        let v = vec![0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 1.0];
        BodyKind::surface(NurbsSurface::new(3, 3, u, v, 5, 4, &points, &[1.0; 20]).unwrap())
    }

    #[test]
    fn points_go_along_the_surface_and_take_others_with_them() {
        let f = PointField::of(&sheet());
        assert!(f.is_surface());
        let push = |axis, value| Push {
            axis,
            by: DVec3::ZERO,
            value,
            soft: 0,
            hold: 0,
            joined: false,
        };
        let go = |axis, value| f.moves(&[9], &push(axis, value))[0].1;
        assert!((go(ModalAxis::Normal, 2.0).z.abs() - 2.0).abs() < 1e-12);
        assert!((go(ModalAxis::AlongU, 2.0) - DVec3::X * 2.0).length() < 1e-12);
        assert!((go(ModalAxis::AlongV, 2.0) - DVec3::Y * 2.0).length() < 1e-12);

        assert_eq!(f.weights(&[9], 0, 0), [(9, 1.0)]);
        let soft = f.weights(&[9], 2, 0);
        let of = |i: usize| soft.iter().find(|w| w.0 == i).map_or(0.0, |w| w.1);
        assert!(of(9) == 1.0 && of(10) > of(11) && of(11) > 0.0 && of(10) == of(5));
        // Only what lies inside of the held edge.
        let inner = f.weights(&[9], 3, 1);
        assert!(
            inner
                .iter()
                .all(|(i, _)| f.rows[0].rows_to_edge(f.rows[0].at(*i)) >= 1)
        );
        assert_eq!(inner.len(), 6);
    }

    #[test]
    fn rows_and_neighbours_are_added() {
        let f = PointField::of(&sheet());
        let sorted = |more| {
            let mut v = f.more(&[5], more);
            v.sort_unstable();
            v
        };
        assert_eq!(sorted(More::AlongU), [1, 5, 9, 13, 17]);
        assert_eq!(sorted(More::AlongV), [4, 5, 6, 7]);
        assert_eq!(sorted(More::Around), [0, 1, 2, 4, 5, 6, 8, 9, 10]);
        assert_eq!(sorted(More::All).len(), 20);
    }

    #[test]
    fn a_curve_bends_out_of_its_line() {
        let p = [[0.0, 0.0], [1.0, 1.0], [2.0, 1.0], [3.0, 0.0]];
        let ways = ways_of_points(&p.map(|[x, y]| DVec3::new(x, y, 0.0)));
        for [n, u, v] in &ways {
            assert!(
                n.dot(*u).abs() < 1e-12 && n.y > 0.0 && v.z.abs() > 0.99,
                "{n:?}"
            );
        }
        let straight = ways_of_points(&[DVec3::ZERO, DVec3::X, DVec3::X * 2.0]);
        assert!((straight[1][0].length() - 1.0).abs() < 1e-12);
        assert!(ways_of_points(&[DVec3::ZERO, DVec3::X])[0][0].length() > 0.9);
    }

    /// A tube of 5 points around and 2 along, whose last row lies on the first.
    #[test]
    fn a_seam_stays_closed() {
        let ring = [[1.0, 0.0], [0.0, 1.0], [-1.0, 0.0], [0.0, -1.0], [1.0, 0.0]];
        let points: Vec<DVec3> = (ring.iter())
            .flat_map(|[x, y]| [0.0, 2.0].map(|z| DVec3::new(*x, *y, z)))
            .collect();
        let u = vec![0.0, 0.0, 0.25, 0.5, 0.75, 1.0, 1.0];
        let v = vec![0.0, 0.0, 1.0, 1.0];
        let tube = NurbsSurface::new(1, 1, u, v, 5, 2, &points, &[1.0; 10]).unwrap();
        let f = PointField::of(&BodyKind::surface(tube));
        assert!(f.rows[0].round_u && !f.rows[0].round_v);
        assert_eq!(f.meeting, [[0, 8], [1, 9]]);
        let mut push = Push::read(r#"{"dx":1,"joined":true}"#);
        let mut moved = f.moves(&[8], &push);
        moved.sort_by_key(|m| m.0);
        assert_eq!(moved, [(0, DVec3::X), (8, DVec3::X)]);
        // The neighbour over the seam goes as far as the one on this side.
        push.soft = 1;
        let moved = f.moves(&[8], &push);
        let of = |i: usize| moved.iter().find(|m| m.0 == i).unwrap().1;
        assert_eq!(of(2), of(6));
        assert_eq!(Push::read(&format!("{{{}}}", push.json())), push);
    }
}
