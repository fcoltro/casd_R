//! Names, groups, visibility, colors and materials of objects.

use crate::document::json::{
    json_bool, json_f64, json_str, json_u64, json_u64_array, target_ids_from_json,
};
use crate::document::material::PbrMaterialPreset;
use crate::document::state::StudioDoc;

impl StudioDoc {
    pub(crate) fn run_delete(&mut self, json: &str) -> Result<String, String> {
        let ids = target_ids_from_json(json);
        if ids.is_empty() {
            return Err("No body id provided for delete".into());
        }
        for id in &ids {
            let _ = self.find_idx(*id)?;
        }
        self.push_undo();
        self.bodies.retain(|b| !ids.contains(&b.id));
        Ok(if ids.len() == 1 {
            format!("Deleted body #{}", ids[0])
        } else {
            format!("Deleted {} bodies", ids.len())
        })
    }

    pub(crate) fn run_set_visible(&mut self, json: &str) -> Result<String, String> {
        let id = json_u64(json, "id", 0);
        let vis = json_bool(json, "visible", true);
        let idx = self.find_idx(id)?;
        self.bodies[idx].visible = vis;
        Ok(format!("{} #{}", if vis { "Shown" } else { "Hidden" }, id))
    }

    pub(crate) fn run_set_locked(&mut self, json: &str) -> Result<String, String> {
        let id = json_u64(json, "id", 0);
        let locked = json_bool(json, "locked", false);
        let idx = self.find_idx(id)?;
        self.bodies[idx].locked = locked;
        Ok(format!(
            "{} #{}",
            if locked { "Locked" } else { "Unlocked" },
            id
        ))
    }

    pub(crate) fn run_group(&mut self, json: &str) -> Result<String, String> {
        let ids = target_ids_from_json(json);
        if ids.is_empty() {
            return Err("Select one or more bodies to group".into());
        }
        let raw_name = json_str(json, "name", "");
        let gname = if raw_name.trim().is_empty() {
            let existing = self
                .bodies
                .iter()
                .filter_map(|b| b.group.as_deref())
                .collect::<std::collections::HashSet<_>>()
                .len();
            format!("Group {}", existing + 1)
        } else {
            raw_name.trim().to_string()
        };
        self.push_undo();
        let mut count = 0usize;
        for b in &mut self.bodies {
            if ids.contains(&b.id) {
                b.group = Some(gname.clone());
                count += 1;
            }
        }
        Ok(format!("Grouped {count} body(s) into '{gname}'"))
    }

    pub(crate) fn run_ungroup(&mut self, json: &str) -> Result<String, String> {
        let ids = target_ids_from_json(json);
        if ids.is_empty() {
            return Err("Select bodies to ungroup".into());
        }
        self.push_undo();
        let mut count = 0usize;
        for b in &mut self.bodies {
            if ids.contains(&b.id) && b.group.is_some() {
                b.group = None;
                count += 1;
            }
        }
        Ok(format!("Ungrouped {count} body(s)"))
    }

    pub(crate) fn run_hide_selected(&mut self, json: &str) -> Result<String, String> {
        let ids = target_ids_from_json(json);
        if ids.is_empty() {
            return Err("Nothing selected to hide".into());
        }
        self.push_undo();
        for b in &mut self.bodies {
            if ids.contains(&b.id) {
                b.visible = false;
            }
        }
        Ok(format!(
            "Hidden {} body(s) (Alt+H to unhide all)",
            ids.len()
        ))
    }

    pub(crate) fn run_show_all(&mut self) -> Result<String, String> {
        self.push_undo();
        for b in &mut self.bodies {
            b.visible = true;
        }
        Ok("Unhid all bodies".into())
    }

    pub(crate) fn run_isolate(&mut self, json: &str) -> Result<String, String> {
        let ids = target_ids_from_json(json);
        if ids.is_empty() {
            return Err("Select one or more bodies to isolate".into());
        }
        let others_already_hidden = self
            .bodies
            .iter()
            .filter(|b| !ids.contains(&b.id) && b.inside.is_none())
            .all(|b| !b.visible);
        self.push_undo();
        Ok(if others_already_hidden {
            for b in &mut self.bodies {
                b.visible = true;
            }
            "Exited Isolate mode — all bodies visible".into()
        } else {
            for b in &mut self.bodies {
                b.visible = b.inside.is_some() || ids.contains(&b.id);
            }
            format!(
                "Isolated {} body(s) (press . again to restore all)",
                ids.len()
            )
        })
    }

    pub(crate) fn run_rename(&mut self, json: &str) -> Result<String, String> {
        let id = json_u64(json, "id", 0);
        let name = json_str(json, "name", "Body").trim().to_string();
        let name = if name.is_empty() {
            "Body".to_string()
        } else {
            name
        };
        let idx = self.find_idx(id)?;
        self.push_undo();
        self.bodies[idx].name = name.clone();
        Ok(format!("Renamed #{id} -> {name}"))
    }

    pub(crate) fn run_set_color(&mut self, json: &str) -> Result<String, String> {
        let id = json_u64(json, "id", 0);
        let r = json_f64(json, "r", 0.54).clamp(0.05, 1.0) as f32;
        let g = json_f64(json, "g", 0.62).clamp(0.05, 1.0) as f32;
        let b = json_f64(json, "b", 0.72).clamp(0.05, 1.0) as f32;
        let idx = self.find_idx(id)?;
        self.push_undo();
        self.bodies[idx].color = [r, g, b];
        Ok(format!(
            "Updated appearance color of '{}'",
            self.bodies[idx].name
        ))
    }

    pub(crate) fn run_set_material(&mut self, json: &str) -> Result<String, String> {
        let mut ids = json_u64_array(json, "ids");
        if ids.is_empty() {
            let single = json_u64(json, "id", 0);
            if single != 0 {
                ids.push(single);
            }
        }
        if ids.is_empty() {
            return Err("set_material requires 'id' or 'ids'".into());
        }
        let mat_key = json_str(json, "material", "");
        let preset = if !mat_key.is_empty() {
            PbrMaterialPreset::from_key(&mat_key)
                .ok_or_else(|| format!("Unknown PBR material preset '{mat_key}'"))?
        } else {
            PbrMaterialPreset::from_id(json_u64(json, "material_id", 0) as u8)
        };
        let keep_color = json_bool(json, "keep_color", false);
        let mut indices = Vec::with_capacity(ids.len());
        for id in &ids {
            indices.push(self.find_idx(*id)?);
        }
        self.push_undo();
        for idx in &indices {
            self.bodies[*idx].material = preset;
            if !keep_color && let Some(rgb) = preset.default_rgb() {
                self.bodies[*idx].color = rgb;
            }
        }
        Ok(if indices.len() == 1 {
            format!(
                "Applied PBR material '{}' to '{}'",
                preset.label(),
                self.bodies[indices[0]].name
            )
        } else {
            format!(
                "Applied PBR material '{}' to {} bodies",
                preset.label(),
                indices.len()
            )
        })
    }
}
