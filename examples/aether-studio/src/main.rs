#![cfg_attr(all(not(debug_assertions), not(test)), windows_subsystem = "windows")]

mod analysis;
mod app;
mod commands;
mod curves;
mod document;
mod io;
mod objects;
mod parameters;
mod render;
mod selection;
mod surfaces;
#[cfg(test)]
mod tests;
mod tools;
mod ui;
mod view;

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
        Box::new(|cc| Ok(Box::new(app::state::StudioApp::new(cc)))),
    )
}
