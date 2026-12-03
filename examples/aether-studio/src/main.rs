mod app;
mod camera;
mod document;
mod icons;
mod panels;
mod sketch_ui;
mod theme;
mod viewport;
mod widgets;

use eframe::egui;

fn main() -> eframe::Result<()> {
    let options = eframe::NativeOptions {
        viewport: egui::ViewportBuilder::default()
            .with_title("Aether Studio — Pure-Rust CAD Direct Modeler")
            .with_inner_size([1440.0, 900.0])
            .with_min_inner_size([960.0, 620.0]),
        ..eframe::NativeOptions::default()
    };

    eframe::run_native(
        "Aether Studio",
        options,
        Box::new(|cc| Ok(Box::new(app::StudioApp::new(cc)))),
    )
}
