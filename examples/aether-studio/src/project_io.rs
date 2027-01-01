//! Project files (`.aetherproj`): all objects with their exact shapes, the history, the view and
//! the settings, as little-endian bytes with a checksum at the end.

use std::collections::BTreeMap;

use kernel_class_a::Continuity;
use kernel_geom::{
    BezierCurve, BezierSurface, NurbsCurve, NurbsSurface, TrimLoop2D, TrimmedNurbsSurface,
};
use kernel_math::{DVec2, DVec3, DVec4};
use kernel_variational::{BoundaryRibbon, MultiSidedPatch};

use crate::camera::Camera;
use crate::configs::PartConfiguration;
use crate::document::{BodyKind, PbrMaterialPreset, SceneBody, StudioDoc, build_display_cache};
use crate::features::{FeatureRecipe, FeatureStatus, ParametricFeature};
use crate::inside::Inside;
use crate::nodes::StepEffect;
use crate::workbenches::{
    ActiveWorkbench, ClassADiagState, EngineeringState, FormulaRow, LengthUnit, SeamCombMetric,
};

const MAGIC: &[u8; 8] = b"AETHPROJ";
/// Files before this one could have other kinds of objects.
const VERSION: u32 = 5;

/// A view of the model that can be returned to.
#[derive(Debug, Clone)]
pub struct NamedCameraView {
    pub name: String,
    pub yaw: f64,
    pub pitch: f64,
    pub dist: f64,
    pub target: DVec3,
    pub ortho: bool,
}

impl NamedCameraView {
    pub fn from_camera(name: impl Into<String>, cam: &Camera) -> Self {
        Self {
            name: name.into(),
            yaw: cam.yaw,
            pitch: cam.pitch,
            dist: cam.dist,
            target: cam.target,
            ortho: cam.ortho,
        }
    }

    pub fn apply_animated(&self, cam: &mut Camera) {
        cam.ortho = self.ortho;
        cam.animate_to(self.yaw, self.pitch, self.dist, self.target, 0.24);
    }
}

/// What a project file has.
#[derive(Debug)]
pub struct LoadedProject {
    pub view: NamedCameraView,
    pub named_views: Vec<NamedCameraView>,
    pub bodies: Vec<SceneBody>,
    /// What was there before the first step, and the next number for an object then.
    pub seed: (Vec<SceneBody>, u64),
    pub features: Vec<ParametricFeature>,
    pub rollback_limit: Option<usize>,
    pub settings: ProjectSettings,
}

#[derive(Debug)]
pub struct ProjectSettings {
    pub formulas: Vec<FormulaRow>,
    workbench: ActiveWorkbench,
    unit: LengthUnit,
    class_a: ClassADiagState,
    configs: Vec<PartConfiguration>,
    active_config: u64,
    density: f64,
    base_formulas: BTreeMap<String, String>,
}

impl ProjectSettings {
    fn of(eng: &EngineeringState) -> Self {
        Self {
            formulas: eng.formulas.rows.clone(),
            workbench: eng.workbench,
            unit: eng.unit,
            class_a: eng.class_a.clone(),
            configs: eng.configs.configs.clone(),
            active_config: eng.configs.active_id,
            density: eng.configs.density_g_cm3,
            base_formulas: eng.configs.base_formulas.clone(),
        }
    }

    pub fn apply_to(self, eng: &mut EngineeringState) {
        eng.formulas.rows = self.formulas;
        eng.formulas.recompute();
        (eng.workbench, eng.unit, eng.class_a) = (self.workbench, self.unit, self.class_a);
        eng.configs.configs = self.configs;
        eng.configs.active_id = self.active_config;
        eng.configs.density_g_cm3 = self.density;
        eng.configs.base_formulas = self.base_formulas;
        eng.configs.sync_next_id();
    }
}

/// The project as the bytes of a file.
pub fn encode_project(
    doc: &StudioDoc,
    cam: &Camera,
    named_views: &[NamedCameraView],
    eng: &EngineeringState,
) -> Vec<u8> {
    let mut out = MAGIC.to_vec();
    VERSION.put(&mut out);
    NamedCameraView::from_camera("", cam).put(&mut out);
    put_all(named_views, &mut out);
    put_all(&doc.bodies, &mut out);
    put_all(&doc.feature_seed_bodies, &mut out);
    doc.feature_seed_next_id.put(&mut out);
    put_all(&doc.features, &mut out);
    doc.rollback_limit.put(&mut out);
    ProjectSettings::of(eng).put(&mut out);
    let sum = crc32(&out);
    sum.put(&mut out);
    out
}

pub fn decode_project(bytes: &[u8]) -> Result<LoadedProject, String> {
    let mut r = Reader { left: bytes };
    if r.bytes(8) != Ok(&MAGIC[..]) {
        return Err("This is not an Aether Studio project".into());
    }
    match u32::take(&mut r)? {
        VERSION => {}
        1..VERSION => {
            return Err("This project was made before Aether Studio worked with NURBS only, and cannot be opened. \
                        Open it in the older version and save its surfaces as STEP or IGES"
                .into());
        }
        _ => return Err("This project was made with a newer version of Aether Studio".into()),
    }
    let damaged = || "The project file is damaged".to_owned();
    let (data, sum) = r.left.split_last_chunk::<4>().ok_or_else(damaged)?;
    if crc32(&bytes[..bytes.len() - 4]) != u32::from_le_bytes(*sum) {
        return Err(damaged());
    }
    let mut r = Reader { left: data };
    Ok(LoadedProject {
        view: Stored::take(&mut r)?,
        named_views: Stored::take(&mut r)?,
        bodies: Stored::take(&mut r)?,
        seed: Stored::take(&mut r)?,
        features: Stored::take(&mut r)?,
        rollback_limit: Stored::take(&mut r)?,
        settings: Stored::take(&mut r)?,
    })
}

struct Reader<'a> {
    left: &'a [u8],
}

impl<'a> Reader<'a> {
    fn bytes(&mut self, n: usize) -> Result<&'a [u8], String> {
        let (bytes, left) = self
            .left
            .split_at_checked(n)
            .ok_or("The project file ends too early")?;
        self.left = left;
        Ok(bytes)
    }
}

/// Something that is written to a project file and read back.
trait Stored: Sized {
    fn put(&self, out: &mut Vec<u8>);
    fn take(r: &mut Reader) -> Result<Self, String>;
}

fn put_all<T: Stored>(items: &[T], out: &mut Vec<u8>) {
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
    BoundaryRibbon { position cross_d1 cross_d2 continuity }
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
            Self::MultiSided { patch, continuity } => {
                3_u8.put(out);
                put_all(patch.ribbons(), out);
                [patch.fullness, patch.interior_strength].put(out);
                patch.center_point.put(out);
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
                let mut patch = MultiSidedPatch::new(Stored::take(r)?, 1e-2).map_err(invalid)?;
                [patch.fullness, patch.interior_strength] = Stored::take(r)?;
                patch.center_point = Stored::take(r)?;
                Self::MultiSided {
                    patch,
                    continuity: Stored::take(r)?,
                }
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

fn crc32(data: &[u8]) -> u32 {
    let mut crc = 0xFFFF_FFFF_u32;
    for &b in data {
        crc ^= u32::from(b);
        for _ in 0..8 {
            let mask = (crc & 1).wrapping_neg();
            crc = (crc >> 1) ^ (0xEDB8_8320 & mask);
        }
    }
    !crc
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::app::StudioApp;

    fn bytes(app: &StudioApp) -> Vec<u8> {
        encode_project(&app.doc, &app.cam, &app.named_views, &app.eng)
    }

    #[test]
    fn everything_comes_back_as_it_was() {
        let mut app = StudioApp::new_headless();
        for preset in ["surfacing", "surface_tools"] {
            app.doc.load_preset(preset).unwrap();
            app.doc
                .execute_command(r#"{"op":"create_cylinder","r":1,"h":2}"#)
                .unwrap();
            app.doc.bodies[0].material = PbrMaterialPreset::from_id(2);
            app.named_views = vec![NamedCameraView::from_camera("Top", &app.cam)];
            app.eng.class_a.iso_divisions = 9;
            app.eng.unit = LengthUnit::Inch;
            let first = bytes(&app);
            let mut again = StudioApp::new_headless();
            again.load_project_bytes("again", &first).unwrap();
            assert!(bytes(&again) == first, "{preset}");
            assert!(
                again
                    .doc
                    .bodies
                    .iter()
                    .zip(&app.doc.bodies)
                    .all(|(a, b)| a.cache.positions == b.cache.positions)
            );
        }
    }

    #[test]
    fn damaged_old_and_foreign_files_are_refused() {
        let good = bytes(&StudioApp::new_headless());
        let mut damaged = good.clone();
        damaged[40] ^= 1;
        let mut old = good.clone();
        old[8] = 4;
        for (file, says) in [
            (&damaged[..], "damaged"),
            (&old, "NURBS only"),
            (b"PK", "not an Aether"),
            (&good[..14], "damaged"),
        ] {
            let e = decode_project(file).unwrap_err();
            assert!(e.contains(says), "{e}");
        }
    }
}
