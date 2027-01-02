//! Running a command, which is a text in JSON with its name in `op`.

use std::time::Instant;

use crate::document::json::json_str;
use crate::document::state::StudioDoc;

impl StudioDoc {
    pub(crate) fn execute_command_inner(&mut self, json: &str) -> Result<String, String> {
        let t0 = Instant::now();
        let op = json_str(json, "op", "");
        let msg = match op.as_str() {
            "preset" => self.run_preset(json)?,
            "undo" => self.run_undo()?,
            "redo" => self.run_redo()?,
            "create_box" => self.run_create_box(json)?,
            "create_cylinder" => self.run_create_cylinder(json)?,
            "create_sphere" => self.run_create_sphere(json)?,
            "create_class_a" => self.run_create_class_a(json)?,
            "align_class_a" => self.run_align_class_a(json)?,
            "fair_class_a" => self.run_fair_class_a(json)?,
            "elevate_class_a" => self.run_elevate_class_a(json)?,
            "promote_to_class_a" => self.run_promote_to_class_a(json)?,
            "match_class_a_pair" => self.run_match_class_a_pair(json)?,
            "translate" => self.run_translate(json)?,
            "rotate" => self.run_rotate(json)?,
            "scale" => self.run_scale(json)?,
            "duplicate" => self.run_duplicate(json)?,
            "delete" => self.run_delete(json)?,
            "set_visible" => self.run_set_visible(json)?,
            "set_locked" => self.run_set_locked(json)?,
            "group" => self.run_group(json)?,
            "ungroup" => self.run_ungroup(json)?,
            "hide_selected" => self.run_hide_selected(json)?,
            "show_all" => self.run_show_all()?,
            "isolate" => self.run_isolate(json)?,
            "rename" => self.run_rename(json)?,
            "set_color" => self.run_set_color(json)?,
            "set_material" => self.run_set_material(json)?,
            "create_curve" => self.run_create_curve(json)?,
            "extrude_curve" => self.run_extrude_curve(json)?,
            "revolve_curve" => self.run_revolve_curve(json)?,
            "split_curve" => self.run_split_curve(json)?,
            "trim_curve" => self.run_trim_curve(json)?,
            "extend_curve" => self.run_extend_curve(json)?,
            "round_curves" => self.run_round_curves(json)?,
            "join_curves" => self.run_join_curves(json)?,
            "flip_curve" => self.run_flip_curve(json)?,
            "extract_edge_curve" => self.run_extract_edge_curve(json)?,
            "offset_curve" => self.run_offset_curve(json)?,
            "bridge_curves" => self.run_bridge_curves(json)?,
            "rebuild_curve" => self.run_rebuild_curve(json)?,
            "move_cv" => self.run_move_cv(json)?,
            "mirror" => self.run_mirror(json)?,
            "array_linear" => self.run_array_linear(json)?,
            "array_radial" => self.run_array_radial(json)?,
            "array_curve" => self.run_array_curve(json)?,
            "pipe" => self.run_pipe(json)?,
            "thicken" => self.run_thicken(json)?,
            "offset_surface" => self.run_offset_surface(json)?,
            "join_bodies" => self.run_join_bodies(json)?,
            "unjoin_body" => self.run_unjoin_body(json)?,
            "loft" => self.run_loft(json)?,
            "sweep" => self.run_sweep(json)?,
            "square_patch" => self.run_square_patch(json)?,
            "network_surface" => self.run_network_surface(json)?,
            "flat_surface" => self.run_flat_surface(json)?,
            "surface_curves" => self.run_surface_curves(json)?,
            "divide_surface" => self.run_divide_surface(json)?,
            "untrim" => self.run_untrim(json)?,
            "flip_surface" => self.run_flip_surface(json)?,
            "extend_surface" => self.run_extend_surface(json)?,
            "rebuild_surface" => self.run_rebuild_surface(json)?,
            "align_symmetry" => self.run_align_symmetry(json)?,
            "match_surface" => self.run_match_surface(json)?,
            "smooth" => self.run_smooth(json)?,
            "trim_surface" => self.run_trim_surface(json)?,
            "xnurbs_patch" => self.run_older_patch(json)?,
            "update_multisided" => self.run_older_bulge(json)?,
            tool if crate::surfaces::tools::OPS.contains(&tool) => {
                crate::surfaces::tools::run(self, tool, json)?
            }
            "spawn_asset" => self.run_spawn_asset(json)?,
            "save_asset" => self.run_save_asset(json)?,
            "delete_asset" => self.run_delete_asset(json)?,
            _ => return Err(format!("Unknown command op: '{op}'")),
        };
        self.last_ms = t0.elapsed().as_secs_f64() * 1000.0;
        self.last_message = msg.clone();
        Ok(msg)
    }
}
