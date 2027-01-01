#![cfg_attr(all(not(debug_assertions), not(test)), windows_subsystem = "windows")]

mod app;
mod body;
mod camera;
mod configs;
mod create_tools;
mod curve_ops;
mod document;
mod draw;
mod drawing_import;
mod features;
mod formula;
mod icons;
mod links;
mod live_command;
mod live_preview;
mod measure;
mod menubar;
mod edit_object;
mod exact_surface;
mod inside;
mod nodes;
mod panels;
mod pies;
mod project_io;
mod ribbon;
mod surface_evaluate;
mod surface_ops;
mod surface_panels;
mod surface_tools;
mod svg_icons;
mod theme;
mod thicken;
mod viewport;
mod widgets;
mod workbench_panels;
mod workbenches;
mod workspace;

use eframe::egui;

fn main() -> eframe::Result<()> {
    let options = eframe::NativeOptions {
        viewport: egui::ViewportBuilder::default()
            .with_title("Aether Studio — NURBS Curves & Surfaces")
            .with_inner_size([1480.0, 920.0])
            .with_min_inner_size([1024.0, 640.0])
            .with_active(true),
        ..eframe::NativeOptions::default()
    };

    eframe::run_native(
        "Aether Studio",
        options,
        Box::new(|cc| Ok(Box::new(app::StudioApp::new(cc)))),
    )
}
