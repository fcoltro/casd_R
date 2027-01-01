//! The library of saved objects.

use kernel_math::DVec3;

use crate::document::json::{json_f64, json_str, json_u64};
use crate::document::state::StudioDoc;
use crate::io::export::sanitize_stem;
use crate::objects::kind::BodyKind;

/// Reusable saved asset entry in the Outliner Assets library.
#[derive(Debug, Clone)]
pub struct SavedAsset {
    pub key: String,
    pub name: String,
    pub category: String,
    pub kind: BodyKind,
}

impl StudioDoc {
    pub(crate) fn run_spawn_asset(&mut self, json: &str) -> Result<String, String> {
        let key = json_str(json, "key", "");
        let pos = DVec3::new(
            json_f64(json, "x", 0.0),
            json_f64(json, "y", 0.0),
            json_f64(json, "z", 0.0),
        );
        let asset = self
            .custom_assets
            .iter()
            .find(|a| a.key == key)
            .ok_or("This asset does not exist")?;
        let (label, mut kind) = (asset.name.clone(), asset.kind.clone());
        if pos.length_squared() > 1e-12 {
            kind.translate(pos);
        }
        self.push_undo();
        let new_id = self.add_body(label.clone(), kind);
        Ok(format!("Spawned Asset '{label}' -> #{new_id}"))
    }

    pub(crate) fn run_save_asset(&mut self, json: &str) -> Result<String, String> {
        let id = json_u64(json, "id", 0);
        let idx = self.find_idx(id)?;
        let raw_name = json_str(json, "name", "");
        let name = if raw_name.trim().is_empty() {
            self.bodies[idx].name.clone()
        } else {
            raw_name.trim().to_string()
        };
        let category = json_str(json, "category", "Custom");
        let mut kind = self.bodies[idx].kind.clone();
        let center = (self.bodies[idx].cache.aabb_min + self.bodies[idx].cache.aabb_max) * 0.5;
        kind.translate(-DVec3::new(
            center.x,
            center.y,
            self.bodies[idx].cache.aabb_min.z,
        ));
        let key = format!(
            "user_{}_{}",
            sanitize_stem(&name),
            self.custom_assets.len() + 1
        );
        self.custom_assets.push(SavedAsset {
            key: key.clone(),
            name: name.clone(),
            category,
            kind,
        });
        Ok(format!(
            "Saved '{name}' to Assets Library (click in Assets tab to reuse)"
        ))
    }

    pub(crate) fn run_delete_asset(&mut self, json: &str) -> Result<String, String> {
        let key = json_str(json, "key", "");
        let before = self.custom_assets.len();
        self.custom_assets.retain(|a| a.key != key);
        if self.custom_assets.len() == before {
            return Err("Only custom user assets can be removed".into());
        }
        Ok(format!("Removed custom asset '{key}'"))
    }
}
