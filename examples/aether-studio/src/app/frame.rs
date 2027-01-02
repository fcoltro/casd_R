//! One frame of the application: keys, panels and the view.

use std::time::Duration;

use eframe::egui::{self, Sense};

use crate::app::state::StudioApp;
use crate::render::callback::viewport_paint_callback;
use crate::ui::status::show_viewport_scale_bar;
use crate::ui::theme::apply_theme;
use crate::view::paint::paint_live_viewport_hud;

impl eframe::App for StudioApp {
    fn ui(&mut self, ui: &mut egui::Ui, _frame: &mut eframe::Frame) {
        let ctx = ui.ctx().clone();
        static FOCUS_ONCE: std::sync::atomic::AtomicBool = std::sync::atomic::AtomicBool::new(true);
        if FOCUS_ONCE.swap(false, std::sync::atomic::Ordering::Relaxed) {
            ctx.send_viewport_cmd(egui::ViewportCommand::Visible(true));
            ctx.send_viewport_cmd(egui::ViewportCommand::Focus);
        }
        self.popover_opened_this_frame = false;
        self.context_menu_opened_this_frame = false;
        self.clear_expired_toast();
        if self.theme_dirty {
            apply_theme(&ctx, self.theme_mode);
            self.theme_dirty = false;
        }
        let cam_animating = self.cam.step_animation();
        self.handle_shortcuts(&ctx);

        self.show_app_bar(&ctx);
        self.show_ribbon(&ctx);
        self.show_history_timeline_bar(&ctx);

        // Full-bleed wgpu 3D CAD Viewport Canvas
        let theme = self.theme();
        egui::CentralPanel::no_frame().show(ui, |ui| {
            let rect = ui.max_rect();
            self.last_viewport_rect = rect;
            let resp = ui.allocate_rect(rect, Sense::click_and_drag());
            self.last_vp = self
                .cam
                .view_proj((rect.width() / rect.height().max(1.0)).max(0.05));
            self.handle_viewport_input(&ctx, rect, &resp);

            let vp_frame = self.build_viewport_frame(rect);
            ui.painter().add(viewport_paint_callback(rect, vp_frame));
            paint_live_viewport_hud(self, ui.painter(), &self.last_vp, rect, &theme);
        });

        // Dynamic Metric Scale Bar (bottom-left architectural ruler; shifts right if Rep or Contour Legend is open)
        let has_left_legend =
            self.shader_mode == 6 || self.eng.active_contour_legend(self.shader_mode).is_some();
        show_viewport_scale_bar(
            &ctx,
            &self.cam,
            self.last_viewport_rect,
            self.eng.unit,
            &theme,
            has_left_legend,
        );
        self.show_engineering_contour_legend(&ctx);

        // Floating panels
        self.show_viewport_status_bar(&ctx);
        self.show_command_assist_bar(&ctx);
        self.show_live_command(&ctx);
        self.show_outliner(&ctx);
        self.show_top_right_rig(&ctx);
        self.show_top_popovers(&ctx);
        self.show_inspector(&ctx);
        self.show_contextual_action_bar(&ctx);
        self.show_viewport_nav_bar(&ctx);
        self.show_viewport_context_menu(&ctx);
        self.show_command_palette(&ctx);
        self.show_pie_menu(&ctx);
        self.show_held_pie(&ctx);
        self.show_engineering_windows(&ctx);
        self.handle_file_drops(&ctx);
        self.show_close_tab_confirm_modal(&ctx);
        self.guard_work(&ctx);
        self.follow_evaluation(ctx.input(|i| i.pointer.any_down()));
        self.show_work_questions(&ctx);
        self.show_help_modals(&ctx);

        // Keep camera easing, pulsing failure highlight, and live modals smooth
        let zebra_animating = self.eng.class_a.zebra_animate && matches!(self.shader_mode, 1 | 12);
        if cam_animating
            || self.cam.is_animating()
            || zebra_animating
            || self.fail_flash.is_some()
            || self.modal.is_some()
        {
            ctx.request_repaint();
        } else if self.toast_until.is_some() && !self.toast.is_empty() {
            ctx.request_repaint_after(Duration::from_millis(120));
        }
    }
}
