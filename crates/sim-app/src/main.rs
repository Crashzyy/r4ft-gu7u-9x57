use sim_app::app::EngineSimApp;
use sim_app::assets;

fn main() -> eframe::Result {
    let assets_dir = assets::resolve_assets_dir();
    let mut viewport = egui::ViewportBuilder::default()
        .with_inner_size([1440.0, 900.0])
        .with_min_inner_size([1024.0, 640.0]);

    if let Some(icon) = assets::load_app_icon(&assets_dir) {
        viewport = viewport.with_icon(icon);
    }

    let native_options = eframe::NativeOptions {
        viewport,
        renderer: eframe::Renderer::Wgpu,
        ..Default::default()
    };

    eframe::run_native(
        "Engine Simulator 2D/3D-Lite",
        native_options,
        Box::new(|cc| Ok(Box::new(EngineSimApp::new(cc)))),
    )
}
