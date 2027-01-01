//! The angle of surfaces to a pull direction.

use kernel_math::{DVec2, DVec3};

use crate::face::{EvalFace, spans};

/// How a part of a face behaves when the part is pulled out of its mould.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum DraftClass {
    /// The draft is at least the required angle.
    Good,
    /// It releases, but with less than the required angle.
    Low,
    /// It faces away from the pull direction and holds the part in the mould.
    Undercut,
}

#[derive(Debug, Clone, Copy)]
pub struct DraftSample {
    pub uv: DVec2,
    pub point: DVec3,
    /// Angle between the surface and the pull direction in degrees: 0 for a vertical wall, 90 where
    /// the normal points along the pull, and negative for an undercut.
    pub angle_deg: f64,
    pub class: DraftClass,
}

#[derive(Debug, Clone)]
pub struct DraftReport {
    /// Draft map over the face.
    pub samples: Vec<DraftSample>,
    pub min: DraftSample,
    pub max: DraftSample,
    /// Shares of the area, adding up to 1.
    pub good_area: f64,
    pub low_area: f64,
    pub undercut_area: f64,
}

/// Draft of a face for the direction `pull` in which the part leaves the mould. Normals must point
/// out of the part: pass `flip_normals` if `du × dv` points into it.
///
/// Only the slope of this face counts; other parts of the model that are in the way are not seen.
/// `None` if `pull` has no direction or the face has no normals.
pub fn draft_angle_report(
    face: EvalFace<'_>,
    pull: DVec3,
    required_deg: f64,
    flip_normals: bool,
    n: usize,
) -> Option<DraftReport> {
    if !(pull.length() > 0.0 && pull.length().is_finite()) {
        return None;
    }
    let pull = pull.normalize() * if flip_normals { -1.0 } else { 1.0 };
    let angle = |p: DVec2| {
        let normal = face.eval(p).normal()?;
        // Near 90 degrees the sine is flat; the other component keeps the precision.
        let side = (normal - pull * normal.dot(pull)).length();
        Some(normal.dot(pull).atan2(side).to_degrees())
    };
    let class = |angle: f64| match angle {
        a if a < -1e-7 => DraftClass::Undercut,
        a if a < required_deg - 1e-7 => DraftClass::Low,
        _ => DraftClass::Good,
    };
    let sample = |(uv, angle_deg): (DVec2, f64)| DraftSample {
        uv,
        point: face.eval(uv).point,
        angle_deg,
        class: class(angle_deg),
    };
    let uvs = face.samples(n);
    let samples = uvs
        .iter()
        .filter_map(|&p| angle(p).map(|a| sample((p, a))))
        .collect();
    let max = face.maximize(&uvs, n, (4, 1e-10), &angle)?;
    let min = face.maximize(&uvs, n, (4, 1e-10), &|p| angle(p).map(|a| -a))?;

    let s = face.surface;
    let cells = |knots: &[f64], domain| -> Vec<(f64, f64)> {
        let m = 2 * n.max(4);
        let all = spans(knots, domain).into_iter();
        let cell = |(a, b): (f64, f64)| {
            let h = (b - a) / m as f64;
            (0..m).map(move |i| (a + h * (i as f64 + 0.5), h))
        };
        all.flat_map(cell).collect()
    };
    let mut area = [0.0; 3];
    for (u, du) in cells(s.knots_u(), kernel_geom::ParametricSurface::domain_u(s)) {
        for (v, dv) in cells(s.knots_v(), kernel_geom::ParametricSurface::domain_v(s)) {
            let p = DVec2::new(u, v);
            if let Some(a) = face.contains(p).then(|| angle(p)).flatten() {
                let e = face.eval(p);
                area[class(a) as usize] += e.du.cross(e.dv).length() * du * dv;
            }
        }
    }
    // A face too narrow for the cells is described by its samples.
    let samples: Vec<DraftSample> = samples;
    if area.iter().sum::<f64>() == 0.0 {
        samples.iter().for_each(|s| area[s.class as usize] += 1.0);
    }
    let total: f64 = area.iter().sum();
    Some(DraftReport {
        samples,
        min: sample((min.0, -min.1)),
        max: sample(max),
        good_area: area[0] / total,
        low_area: area[1] / total,
        undercut_area: area[2] / total,
    })
}
