//! The renderer within the window of egui.

use eframe::egui::{self, PaintCallbackInfo};
use eframe::egui_wgpu::{self, CallbackResources, CallbackTrait, ScreenDescriptor, wgpu};

use crate::render::renderer::CadGpuRenderer;
use crate::render::uploads::ViewportFrame;

/// Creates the `egui::PaintCallback` that renders the full 3D CAD viewport via `wgpu`.
pub fn viewport_paint_callback(rect: egui::Rect, frame: ViewportFrame) -> egui::PaintCallback {
    egui_wgpu::Callback::new_paint_callback(rect, ViewportCallback { frame })
}

/// Initializes persistent `wgpu` pipelines & static grid buffers inside `egui_wgpu::CallbackResources`.
pub fn init_viewport_renderer(render_state: &egui_wgpu::RenderState) {
    let device = &render_state.device;
    let queue = &render_state.queue;
    let renderer = CadGpuRenderer::new(device, queue, render_state.target_format);
    render_state
        .renderer
        .write()
        .callback_resources
        .insert(renderer);
}

struct ViewportCallback {
    frame: ViewportFrame,
}

impl CallbackTrait for ViewportCallback {
    fn prepare(
        &self,
        device: &wgpu::Device,
        queue: &wgpu::Queue,
        screen_descriptor: &ScreenDescriptor,
        egui_encoder: &mut wgpu::CommandEncoder,
        callback_resources: &mut CallbackResources,
    ) -> Vec<wgpu::CommandBuffer> {
        let Some(gpu) = callback_resources.get_mut::<CadGpuRenderer>() else {
            return Vec::new();
        };
        let w = screen_descriptor.size_in_pixels[0].max(1);
        let h = screen_descriptor.size_in_pixels[1].max(1);
        gpu.render_offscreen(device, queue, egui_encoder, w, h, &self.frame);
        Vec::new()
    }

    fn paint(
        &self,
        _info: PaintCallbackInfo,
        render_pass: &mut wgpu::RenderPass<'static>,
        callback_resources: &CallbackResources,
    ) {
        if let Some(gpu) = callback_resources.get::<CadGpuRenderer>() {
            gpu.blit_to_egui(render_pass);
        }
    }
}
