//! Project files (`.aetherproj`): all objects with their exact shapes, the history, the view and
//! the settings, as little-endian bytes with a checksum at the end.

use std::collections::BTreeMap;

use kernel_math::DVec3;

use crate::analysis::inspect::EngineeringState;
use crate::analysis::seams::ClassADiagState;
use crate::app::workbench::{ActiveWorkbench, LengthUnit};
use crate::document::features::ParametricFeature;
use crate::document::state::{SceneBody, StudioDoc};
use crate::io::stored::{Reader, Stored, put_all};
use crate::parameters::sheet::FormulaRow;
use crate::parameters::variants::PartConfiguration;
use crate::view::camera::Camera;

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
    pub(crate) workbench: ActiveWorkbench,
    pub(crate) unit: LengthUnit,
    pub(crate) class_a: ClassADiagState,
    pub(crate) configs: Vec<PartConfiguration>,
    pub(crate) active_config: u64,
    pub(crate) density: f64,
    pub(crate) base_formulas: BTreeMap<String, String>,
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

/// A number for everything in a project that is worth saving: not the view, nor how it is shown.
pub fn fingerprint(
    doc: &StudioDoc,
    named_views: &[NamedCameraView],
    eng: &EngineeringState,
) -> u64 {
    let mut out = Vec::new();
    put_all(named_views, &mut out);
    put_all(&doc.bodies, &mut out);
    put_all(&doc.feature_seed_bodies, &mut out);
    put_all(&doc.features, &mut out);
    doc.rollback_limit.put(&mut out);
    let set = ProjectSettings {
        workbench: ActiveWorkbench::default(),
        unit: LengthUnit::default(),
        class_a: ClassADiagState::default(),
        ..ProjectSettings::of(eng)
    };
    set.put(&mut out);
    (out.len() as u64) << 32 | u64::from(crc32(&out))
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
    use crate::app::state::StudioApp;
    use crate::document::material::PbrMaterialPreset;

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
