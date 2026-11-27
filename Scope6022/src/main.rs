mod config;
mod dsp;
mod hardware;
mod render;
mod ui;

use eframe::egui;
use ui::ScopeApp;

fn main() -> eframe::Result<()> {
    env_logger::Builder::from_env(env_logger::Env::default().default_filter_or("info")).init();

    let native_options = eframe::NativeOptions {
        renderer: eframe::Renderer::Wgpu,
        viewport: egui::ViewportBuilder::default()
            .with_title("Scope6022 — Hantek DSO-6022BE")
            .with_inner_size([1360.0, 840.0])
            .with_min_inner_size([960.0, 620.0]),
        ..Default::default()
    };

    eframe::run_native(
        "Scope6022",
        native_options,
        Box::new(|cc| Ok(Box::new(ScopeApp::new(cc)))),
    )
}
