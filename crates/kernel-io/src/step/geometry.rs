//! Points, directions, frames, curves and surfaces out of entities.

use std::collections::HashMap;

use kernel_geom::{Axis3, NurbsSurface};
use kernel_math::DVec3;

use crate::step::parse::{StepEntity, StepVal};

pub(crate) fn resolve_point(
    entities: &HashMap<usize, StepEntity>,
    id: usize,
    scale: f64,
) -> Option<DVec3> {
    let args = entities.get(&id)?.find_part("CARTESIAN_POINT")?;
    let coords = args.get(1)?.as_list()?;
    if coords.len() < 2 {
        return None;
    }
    let z = coords.get(2).and_then(StepVal::as_f64).unwrap_or(0.0);
    Some(DVec3::new(
        coords[0].as_f64()? * scale,
        coords[1].as_f64()? * scale,
        z * scale,
    ))
}

pub(crate) fn resolve_direction(entities: &HashMap<usize, StepEntity>, id: usize) -> Option<DVec3> {
    let args = entities.get(&id)?.find_part("DIRECTION")?;
    let coords = args.get(1)?.as_list()?;
    if coords.len() < 2 {
        return None;
    }
    let z = coords.get(2).and_then(StepVal::as_f64).unwrap_or(0.0);
    Some(DVec3::new(coords[0].as_f64()?, coords[1].as_f64()?, z))
}

pub(crate) fn resolve_vector(
    entities: &HashMap<usize, StepEntity>,
    id: usize,
    scale: f64,
) -> Option<DVec3> {
    let args = entities.get(&id)?.find_part("VECTOR")?;
    let dir = resolve_direction(entities, args.get(1)?.as_ref()?)?.normalize();
    let mag = args.get(2).and_then(StepVal::as_f64).unwrap_or(1.0) * scale;
    Some(dir * mag)
}

pub(crate) fn resolve_axis1(
    entities: &HashMap<usize, StepEntity>,
    id: usize,
    scale: f64,
) -> Option<(DVec3, DVec3)> {
    let args = entities.get(&id)?.find_part("AXIS1_PLACEMENT")?;
    let origin = resolve_point(entities, args.get(1)?.as_ref()?, scale)?;
    let dir = args
        .get(2)
        .and_then(StepVal::as_ref)
        .and_then(|r| resolve_direction(entities, r))
        .unwrap_or(DVec3::Z)
        .normalize();
    Some((origin, dir))
}

pub(crate) fn resolve_axis3(
    entities: &HashMap<usize, StepEntity>,
    id: usize,
    scale: f64,
) -> Option<Axis3> {
    let args = entities.get(&id)?.find_part("AXIS2_PLACEMENT_3D")?;
    let origin = resolve_point(entities, args.get(1)?.as_ref()?, scale)?;
    let z = args
        .get(2)
        .and_then(StepVal::as_ref)
        .and_then(|r| resolve_direction(entities, r))
        .unwrap_or(DVec3::Z)
        .normalize();
    let x_raw = args
        .get(3)
        .and_then(StepVal::as_ref)
        .and_then(|r| resolve_direction(entities, r));
    if let Some(xr) = x_raw {
        let proj = xr - xr.dot(z) * z;
        if proj.length_squared() > 1e-12 {
            let x = proj.normalize();
            let y = z.cross(x).normalize();
            return Some(Axis3 {
                origin,
                x_axis: x,
                y_axis: y,
                z_axis: z,
            });
        }
    }
    Axis3::from_origin_z(origin, z).ok()
}

pub(crate) fn expand_knots(mults_val: &StepVal, knots_val: &StepVal) -> Option<Vec<f64>> {
    let mults = mults_val.as_list()?;
    let knots = knots_val.as_list()?;
    if mults.len() != knots.len() {
        return None;
    }
    let mut out = Vec::new();
    for (mv, kv) in mults.iter().zip(knots.iter()) {
        let m = mv.as_usize()?;
        let k = kv.as_f64()?;
        out.extend(std::iter::repeat_n(k, m));
    }
    Some(out)
}

pub(crate) fn synthesize_clamped_knots(
    n_ctrl: usize,
    deg: usize,
    uniform_unclamped: bool,
) -> Option<Vec<f64>> {
    if n_ctrl <= deg {
        return None;
    }
    let m = n_ctrl + deg + 1;
    if uniform_unclamped {
        return Some((0..m).map(|i| i as f64 / (m - 1) as f64).collect());
    }
    let n_internal = n_ctrl - deg - 1;
    let mut knots = Vec::with_capacity(m);
    knots.extend(std::iter::repeat_n(0.0, deg + 1));
    for i in 1..=n_internal {
        knots.push(i as f64 / (n_internal + 1) as f64);
    }
    knots.extend(std::iter::repeat_n(1.0, deg + 1));
    Some(knots)
}

/// Control net of a `B_SPLINE_SURFACE` of any kind. `point` resolves a `CARTESIAN_POINT` id.
pub(crate) fn bspline_surface(
    entity: &StepEntity,
    point: &dyn Fn(usize) -> Option<DVec3>,
) -> Option<NurbsSurface> {
    // Simple records start with the name, parts of complex ones do not.
    let (head, knots, weights, uniform) = match entity {
        StepEntity::Simple { name, args } => match name.as_str() {
            "B_SPLINE_SURFACE_WITH_KNOTS" => (args.get(1..)?, args.get(8..), None, false),
            "BEZIER_SURFACE" | "QUASI_UNIFORM_SURFACE" => (args.get(1..)?, None, None, false),
            "UNIFORM_SURFACE" => (args.get(1..)?, None, None, true),
            _ => return None,
        },
        StepEntity::Complex(_) => (
            entity.find_part("B_SPLINE_SURFACE")?,
            entity.find_part("B_SPLINE_SURFACE_WITH_KNOTS"),
            entity.find_part("RATIONAL_B_SPLINE_SURFACE"),
            entity.find_part("UNIFORM_SURFACE").is_some(),
        ),
    };
    let (deg_u, deg_v) = (head.first()?.as_usize()?, head.get(1)?.as_usize()?);
    let rows = head.get(2)?.as_list()?;
    let (nu, nv) = (rows.len(), rows.first()?.as_list()?.len());
    if nu < 2 || nv < 2 {
        return None;
    }
    let mut points = Vec::with_capacity(nu * nv);
    for cell in rows
        .iter()
        .map(StepVal::as_list)
        .collect::<Option<Vec<_>>>()?
        .concat()
    {
        points.push(point(cell.as_ref()?)?);
    }
    let (knots_u, knots_v) = match knots {
        Some(k) => (
            expand_knots(k.first()?, k.get(2)?)?,
            expand_knots(k.get(1)?, k.get(3)?)?,
        ),
        None => (
            synthesize_clamped_knots(nu, deg_u, uniform)?,
            synthesize_clamped_knots(nv, deg_v, uniform)?,
        ),
    };
    let weights = match weights {
        Some(w) => {
            let rows = w.first()?.as_list()?;
            let rows = rows
                .iter()
                .map(StepVal::as_list)
                .collect::<Option<Vec<_>>>()?;
            rows.concat()
                .iter()
                .map(StepVal::as_f64)
                .collect::<Option<Vec<_>>>()?
        }
        None => vec![1.0; nu * nv],
    };
    NurbsSurface::new(deg_u, deg_v, knots_u, knots_v, nu, nv, &points, &weights).ok()
}

/// Degree, knots, control points and weights of a `B_SPLINE_CURVE` of any kind.
pub(crate) struct BsplineCurveData {
    pub(crate) degree: usize,
    pub(crate) knots: Vec<f64>,
    pub(crate) points: Vec<DVec3>,
    pub(crate) weights: Vec<f64>,
}

pub(crate) fn bspline_curve(
    entity: &StepEntity,
    point: &dyn Fn(usize) -> Option<DVec3>,
) -> Option<BsplineCurveData> {
    let (head, knots, weights, uniform) = match entity {
        StepEntity::Simple { name, args } => match name.as_str() {
            "B_SPLINE_CURVE_WITH_KNOTS" => (args.get(1..)?, args.get(6..), None, false),
            "BEZIER_CURVE" | "QUASI_UNIFORM_CURVE" => (args.get(1..)?, None, None, false),
            "UNIFORM_CURVE" => (args.get(1..)?, None, None, true),
            _ => return None,
        },
        StepEntity::Complex(_) => (
            entity.find_part("B_SPLINE_CURVE")?,
            entity.find_part("B_SPLINE_CURVE_WITH_KNOTS"),
            entity.find_part("RATIONAL_B_SPLINE_CURVE"),
            entity.find_part("UNIFORM_CURVE").is_some(),
        ),
    };
    let degree = head.first()?.as_usize()?;
    let points = head.get(1)?.as_list()?;
    let points = points
        .iter()
        .map(|v| point(v.as_ref()?))
        .collect::<Option<Vec<_>>>()?;
    let knots = match knots {
        Some(k) => expand_knots(k.first()?, k.get(1)?)?,
        None => synthesize_clamped_knots(points.len(), degree, uniform)?,
    };
    let weights = match weights {
        Some(w) => {
            let list = w.first()?.as_list()?;
            list.iter()
                .map(StepVal::as_f64)
                .collect::<Option<Vec<_>>>()?
        }
        None => vec![1.0; points.len()],
    };
    Some(BsplineCurveData {
        degree,
        knots,
        points,
        weights,
    })
}
