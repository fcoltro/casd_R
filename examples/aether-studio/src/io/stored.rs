//! Every part of a project file as bytes.

use std::collections::BTreeMap;

use kernel_class_a::Continuity;
use kernel_geom::{
    BezierCurve, BezierSurface, NurbsCurve, NurbsSurface, TrimLoop2D, TrimmedNurbsSurface,
};
use kernel_math::{DVec2, DVec3, DVec4};

use crate::analysis::seams::{ClassADiagState, SeamCombMetric};
use crate::app::workbench::{ActiveWorkbench, LengthUnit};
use crate::document::features::{FeatureRecipe, FeatureStatus, ParametricFeature};
use crate::document::inside::Inside;
use crate::document::material::PbrMaterialPreset;
use crate::document::nodes::StepEffect;
use crate::document::state::SceneBody;
use crate::io::project::{NamedCameraView, ProjectSettings};
use crate::objects::display::build_display_cache;
use crate::objects::kind::BodyKind;
use crate::parameters::sheet::FormulaRow;
use crate::parameters::variants::PartConfiguration;
use crate::surfaces::energy;

pub(crate) struct Reader<'a> {
    pub(crate) left: &'a [u8],
}

impl<'a> Reader<'a> {
    pub(crate) fn bytes(&mut self, n: usize) -> Result<&'a [u8], String> {
        let (bytes, left) = self
            .left
            .split_at_checked(n)
            .ok_or("The project file ends too early")?;
        self.left = left;
        Ok(bytes)
    }
}

/// Something that is written to a project file and read back.
pub(crate) trait Stored: Sized {
    fn put(&self, out: &mut Vec<u8>);
    fn take(r: &mut Reader) -> Result<Self, String>;
}

pub(crate) fn put_all<T: Stored>(items: &[T], out: &mut Vec<u8>) {
    (items.len() as u32).put(out);
    items.iter().for_each(|i| i.put(out));
}

macro_rules! numbers {
    ($($t:ty)*) => {$(
        impl Stored for $t {
            fn put(&self, out: &mut Vec<u8>) {
                out.extend_from_slice(&self.to_le_bytes());
            }
            fn take(r: &mut Reader) -> Result<Self, String> {
                let mut b = [0; size_of::<$t>()];
                b.copy_from_slice(r.bytes(size_of::<$t>())?);
                Ok(<$t>::from_le_bytes(b))
            }
        }
    )*};
}
numbers!(u8 u32 u64 f32 f64);

/// Things that are kept as something else that can be stored.
macro_rules! stored_as {
    ($($t:ty: $as:ty, $to:expr, $from:expr;)*) => {$(
        impl Stored for $t {
            fn put(&self, out: &mut Vec<u8>) {
                let to: fn(&$t) -> $as = $to;
                to(self).put(out);
            }
            fn take(r: &mut Reader) -> Result<Self, String> {
                let from: fn($as) -> Result<Self, String> = $from;
                from(<$as>::take(r)?)
            }
        }
    )*};
}

/// Structs, field by field.
macro_rules! structs {
    ($($t:ident { $($f:ident)* })*) => {$(
        impl Stored for $t {
            fn put(&self, out: &mut Vec<u8>) {
                $(self.$f.put(out);)*
            }
            fn take(r: &mut Reader) -> Result<Self, String> {
                Ok(Self { $($f: Stored::take(r)?,)* })
            }
        }
    )*};
}

macro_rules! enums {
    ($($t:ident { $($v:ident)* })*) => {$(
        impl Stored for $t {
            fn put(&self, out: &mut Vec<u8>) {
                (*self as u8).put(out);
            }
            fn take(r: &mut Reader) -> Result<Self, String> {
                let k = u8::take(r)?;
                [$(Self::$v),*].into_iter().find(|v| *v as u8 == k).ok_or_else(|| "Unknown setting".into())
            }
        }
    )*};
}

fn invalid(e: impl std::fmt::Display) -> String {
    format!("The project file has an impossible shape: {e}")
}

/// A side of a patch in older files.
struct OldSide {
    position: BezierCurve,
    cross_d1: Option<BezierCurve>,
    cross_d2: Option<BezierCurve>,
    continuity: Continuity,
}

/// The surface of least bending inside of such sides, or as long as there is none, a strip from
/// each of them to the middle.
fn older_patch(sides: &[OldSide], middle: DVec3) -> Result<BodyKind, String> {
    let curves: Vec<NurbsCurve> = (sides.iter())
        .map(|s| NurbsCurve::from_bezier(&s.position))
        .collect();
    let kind = energy::inside_of(&curves, 0.0, 0.0, Some(middle))
        .or_else(|_| energy::inside_of(&curves, 0.0, 0.0, None));
    if let Ok((kind, _)) = kind {
        return Ok(kind);
    }
    let strip = |s: &OldSide| {
        let side = s.position.control_points();
        let points = [vec![middle; side.len()], side.to_vec()].concat();
        let strip = BezierSurface::new(1, side.len() - 1, points).map_err(invalid)?;
        Ok(strip.to_nurbs())
    };
    let strips = sides.iter().map(strip).collect::<Result<_, String>>()?;
    Ok(BodyKind::surfaces(strips))
}

stored_as! {
    bool: u8, |b| u8::from(*b), |k| Ok(k != 0);
    usize: u64, |n| *n as u64, |n| usize::try_from(n).map_err(invalid);
    String: Vec<u8>, |s| s.as_bytes().to_vec(), |b| String::from_utf8(b).map_err(|_| "Unreadable text".into());
    DVec2: [f64; 2], |v| [v.x, v.y], |[x, y]| Ok(DVec2::new(x, y));
    DVec3: [f64; 3], |v| [v.x, v.y, v.z], |[x, y, z]| Ok(DVec3::new(x, y, z));
    DVec4: [f64; 4], |v| [v.x, v.y, v.z, v.w], |[x, y, z, w]| Ok(DVec4::new(x, y, z, w));
    PbrMaterialPreset: u8, |m| m.id(), |k| Ok(Self::from_id(k));
    FeatureStatus: (u8, String),
        |s| match s {
            FeatureStatus::Ok => (0, String::new()),
            FeatureStatus::Suppressed => (1, String::new()),
            FeatureStatus::RolledBack => (2, String::new()),
            FeatureStatus::Error(e) => (3, e.clone()),
        },
        |(k, e)| Ok(match k {
            0 => Self::Ok,
            1 => Self::Suppressed,
            2 => Self::RolledBack,
            _ => Self::Error(e),
        });
    TrimLoop2D: (Vec<DVec2>, bool), |l| (l.points_uv.clone(), l.is_outer), |(points_uv, is_outer)| Ok(Self { points_uv, is_outer });
    BezierCurve: Vec<DVec3>, |c| c.control_points().to_vec(), |p| Self::new(p).map_err(invalid);
    BezierSurface: (usize, usize, Vec<DVec3>), |s| (s.deg_u(), s.deg_v(), s.grid().to_vec()),
        |(u, v, points)| Self::new(u, v, points).map_err(invalid);
}

enums! {
    ActiveWorkbench { Modeling Inspect }
    LengthUnit { Mm Cm M Inch }
    Continuity { G0 G1 G2 G3 }
    SeamCombMetric { PositionGap TangentAngle CurvatureJump G3Rate }
}

structs! {
    NamedCameraView { name yaw pitch dist target ortho }
    FormulaRow { name expr }
    Inside { owners frame }
    StepEffect { ids made changed removed used }
    TrimmedNurbsSurface { surface outer_loop inner_loops }
    OldSide { position cross_d1 cross_d2 continuity }
    PartConfiguration {
        id name part_number description formula_overrides suppressed_features
        cached_volume cached_mass_g cached_bodies cached_errors
    }
    ProjectSettings { formulas workbench unit class_a configs active_config density base_formulas }
    ParametricFeature { id name op suppressed recipe bindings effect status }
}

impl Stored for ClassADiagState {
    fn put(&self, out: &mut Vec<u8>) {
        for v in [
            self.zebra_freq,
            self.zebra_angle_deg,
            self.isophote_freq,
            self.curv_gain,
            self.comb_scale,
        ] {
            v.put(out);
        }
        (self.target_level, self.comb_metric, self.match_continuity).put(out);
        [
            self.show_seam_overlay,
            self.show_iso_grid,
            self.match_fair_interior,
            self.match_lock_opposite,
        ]
        .put(out);
        [self.iso_divisions, self.fair_lock_rows].put(out);
        [self.match_beta1, self.match_beta2, self.match_beta3].put(out);
    }

    fn take(r: &mut Reader) -> Result<Self, String> {
        let [
            zebra_freq,
            zebra_angle_deg,
            isophote_freq,
            curv_gain,
            comb_scale,
        ] = Stored::take(r)?;
        let (target_level, comb_metric, match_continuity) = Stored::take(r)?;
        let [
            show_seam_overlay,
            show_iso_grid,
            match_fair_interior,
            match_lock_opposite,
        ] = Stored::take(r)?;
        let [iso_divisions, fair_lock_rows] = Stored::take(r)?;
        let [match_beta1, match_beta2, match_beta3] = Stored::take(r)?;
        Ok(Self {
            zebra_freq,
            zebra_angle_deg,
            isophote_freq,
            curv_gain,
            comb_scale,
            target_level,
            comb_metric,
            match_continuity,
            show_seam_overlay,
            show_iso_grid,
            match_fair_interior,
            match_lock_opposite,
            iso_divisions,
            fair_lock_rows,
            match_beta1,
            match_beta2,
            match_beta3,
            ..Self::default()
        })
    }
}

impl<T: Stored, const N: usize> Stored for [T; N] {
    fn put(&self, out: &mut Vec<u8>) {
        self.iter().for_each(|v| v.put(out));
    }

    fn take(r: &mut Reader) -> Result<Self, String> {
        let all: Vec<T> = (0..N).map(|_| T::take(r)).collect::<Result<_, _>>()?;
        all.try_into()
            .map_err(|_| unreachable!("as many as asked for"))
    }
}

impl<T: Stored> Stored for Vec<T> {
    fn put(&self, out: &mut Vec<u8>) {
        put_all(self, out);
    }

    fn take(r: &mut Reader) -> Result<Self, String> {
        let n = u32::take(r)?;
        (0..n).map(|_| T::take(r)).collect()
    }
}

impl<T: Stored> Stored for Option<T> {
    fn put(&self, out: &mut Vec<u8>) {
        self.is_some().put(out);
        self.iter().for_each(|v| v.put(out));
    }

    fn take(r: &mut Reader) -> Result<Self, String> {
        bool::take(r)?.then(|| T::take(r)).transpose()
    }
}

impl<K: Stored + Ord + Clone, V: Stored + Clone> Stored for BTreeMap<K, V> {
    fn put(&self, out: &mut Vec<u8>) {
        (self.len() as u32).put(out);
        for (k, v) in self {
            k.put(out);
            v.put(out);
        }
    }

    fn take(r: &mut Reader) -> Result<Self, String> {
        Ok(Vec::<(K, V)>::take(r)?.into_iter().collect())
    }
}

macro_rules! tuples {
    ($(($($t:ident $k:tt),*))*) => {$(
        impl<$($t: Stored),*> Stored for ($($t,)*) {
            fn put(&self, out: &mut Vec<u8>) {
                $(self.$k.put(out);)*
            }
            fn take(r: &mut Reader) -> Result<Self, String> {
                Ok(($($t::take(r)?,)*))
            }
        }
    )*};
}
tuples!((A 0, B 1) (A 0, B 1, C 2));

impl Stored for NurbsCurve {
    fn put(&self, out: &mut Vec<u8>) {
        self.degree().put(out);
        put_all(self.knots(), out);
        put_all(self.control_points_hom(), out);
    }

    fn take(r: &mut Reader) -> Result<Self, String> {
        let (degree, knots, hom): (_, _, Vec<DVec4>) = Stored::take(r)?;
        let (points, weights) = points_and_weights(&hom);
        let mut curve = Self::new(degree, knots, &points, &weights).map_err(invalid)?;
        curve.control_points_hom_mut().copy_from_slice(&hom);
        Ok(curve)
    }
}

impl Stored for NurbsSurface {
    fn put(&self, out: &mut Vec<u8>) {
        [self.deg_u(), self.deg_v(), self.nu(), self.nv()].put(out);
        put_all(self.knots_u(), out);
        put_all(self.knots_v(), out);
        put_all(self.control_points_hom(), out);
    }

    fn take(r: &mut Reader) -> Result<Self, String> {
        let [du, dv, nu, nv] = Stored::take(r)?;
        let (ku, kv, hom): (_, _, Vec<DVec4>) = Stored::take(r)?;
        let (points, weights) = points_and_weights(&hom);
        let mut surface = Self::new(du, dv, ku, kv, nu, nv, &points, &weights).map_err(invalid)?;
        surface.control_points_hom_mut().copy_from_slice(&hom);
        Ok(surface)
    }
}

fn points_and_weights(hom: &[DVec4]) -> (Vec<DVec3>, Vec<f64>) {
    hom.iter().map(|h| (h.truncate() / h.w, h.w)).unzip()
}

impl Stored for BodyKind {
    fn put(&self, out: &mut Vec<u8>) {
        match self {
            Self::Curve3D { curve, closed } => {
                0_u8.put(out);
                curve.put(out);
                closed.put(out);
            }
            Self::Surfaces { faces } => {
                1_u8.put(out);
                faces.put(out);
            }
            Self::BezierGroup {
                patches,
                continuity,
            } => {
                2_u8.put(out);
                patches.put(out);
                continuity.put(out);
            }
            Self::PolygonMesh {
                positions,
                normals,
                triangles,
                source,
            } => {
                4_u8.put(out);
                positions.put(out);
                normals.put(out);
                triangles.put(out);
                source.put(out);
            }
        }
    }

    fn take(r: &mut Reader) -> Result<Self, String> {
        Ok(match u8::take(r)? {
            0 => Self::Curve3D {
                curve: Stored::take(r)?,
                closed: Stored::take(r)?,
            },
            1 => Self::Surfaces {
                faces: Stored::take(r)?,
            },
            2 => Self::BezierGroup {
                patches: Stored::take(r)?,
                continuity: Stored::take(r)?,
            },
            3 => {
                // A patch with many sides, which older versions kept in another way.
                let sides: Vec<OldSide> = Stored::take(r)?;
                let _: [f64; 2] = Stored::take(r)?;
                let middle: DVec3 = Stored::take(r)?;
                let _: String = Stored::take(r)?;
                older_patch(&sides, middle)?
            }
            4 => Self::PolygonMesh {
                positions: Stored::take(r)?,
                normals: Stored::take(r)?,
                triangles: Stored::take(r)?,
                source: Stored::take(r)?,
            },
            _ => return Err("The project file has an unknown kind of object".into()),
        })
    }
}

impl Stored for SceneBody {
    fn put(&self, out: &mut Vec<u8>) {
        self.id.put(out);
        self.name.put(out);
        [self.visible, self.locked].put(out);
        self.group.put(out);
        self.color.put(out);
        self.material.put(out);
        self.inside.put(out);
        self.kind.put(out);
    }

    fn take(r: &mut Reader) -> Result<Self, String> {
        let (id, name) = Stored::take(r)?;
        let [visible, locked] = Stored::take(r)?;
        let (group, color, material) = Stored::take(r)?;
        let (inside, kind) = Stored::take(r)?;
        let cache = build_display_cache(&kind);
        Ok(Self {
            id,
            name,
            visible,
            locked,
            group,
            color,
            material,
            kind,
            cache,
            inside,
        })
    }
}

impl Stored for FeatureRecipe {
    fn put(&self, out: &mut Vec<u8>) {
        match self {
            Self::Command(json) => {
                0_u8.put(out);
                json.put(out);
            }
            Self::SnapshotBodies { bodies } => {
                1_u8.put(out);
                bodies.put(out);
            }
            Self::ReplaceBodySnapshot {
                body_id,
                kind,
                label,
            } => {
                2_u8.put(out);
                body_id.put(out);
                kind.put(out);
                label.put(out);
            }
        }
    }

    fn take(r: &mut Reader) -> Result<Self, String> {
        Ok(match u8::take(r)? {
            0 => Self::Command(Stored::take(r)?),
            1 => Self::SnapshotBodies {
                bodies: Stored::take(r)?,
            },
            2 => Self::ReplaceBodySnapshot {
                body_id: Stored::take(r)?,
                kind: Box::new(Stored::take(r)?),
                label: Stored::take(r)?,
            },
            _ => return Err("The project file has an unknown kind of step".into()),
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use kernel_geom::{NearestOn, ParametricCurve};

    #[test]
    fn patches_with_many_sides_of_older_files_become_surfaces() {
        let corner = |k: usize| {
            let a = std::f64::consts::TAU * (k % 5) as f64 / 5.0;
            DVec3::new(2.0 * a.cos(), 2.0 * a.sin(), 0.2 * (k % 5 % 2) as f64)
        };
        let side = |k: usize| {
            let (a, b) = (corner(k), corner(k + 1));
            let middle = (a + b) * 0.55 + DVec3::new(0.0, 0.0, 0.3);
            OldSide {
                position: BezierCurve::new(vec![a, middle, b]).unwrap(),
                cross_d1: Some(BezierCurve::new(vec![DVec3::Z, DVec3::Z]).unwrap()),
                cross_d2: None,
                continuity: Continuity::G1,
            }
        };
        let sides: Vec<OldSide> = (0..5).map(side).collect();
        // Far outside there is no smooth surface through the middle, but the file still opens.
        for middle in [DVec3::new(0.0, 0.0, 0.9), DVec3::new(50.0, 0.0, 0.0)] {
            let mut file = Vec::new();
            3_u8.put(&mut file);
            put_all(&sides, &mut file);
            [0.5_f64, 0.4].put(&mut file);
            middle.put(&mut file);
            String::from("G1").put(&mut file);
            7_u32.put(&mut file);
            let mut r = Reader { left: &file };
            let kind = BodyKind::take(&mut r).unwrap();
            assert_eq!(u32::take(&mut r).unwrap(), 7);
            let faces = kind.faces();
            assert_eq!(faces.len(), 1);
            let near = NearestOn::new(&faces[0].surface);
            for s in &sides {
                let p = s.position.evaluate(0.3).point;
                assert!(near.distance(p) < 1e-3);
            }
            if middle.z > 0.5 {
                assert!(near.distance(middle) < 1e-3);
            }
        }
    }
}
