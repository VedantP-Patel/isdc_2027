//! Library entrypoints for ISDC 2027 Tactical GCS (Desktop & Native Android APK).

mod app_runner;

pub use app_runner::{desktop_main, run_gui_app, Cli, CliPowerProfile};

#[cfg(target_os = "android")]
#[no_mangle]
pub extern "Rust" fn android_main(app: winit::platform::android::activity::AndroidApp) {
    use winit::platform::android::EventLoopBuilderExtAndroid;

    android_logger::init_once(android_logger::Config::default().with_max_level(log::LevelFilter::Info));
    log::info!("Starting ISDC 2027 Tactical GCS v{} on Android", env!("CARGO_PKG_VERSION"));

    if let Some(ext_dir) = app.external_data_path() {
        let _ = std::fs::create_dir_all(&ext_dir);
        let _ = std::env::set_current_dir(&ext_dir);
    } else if let Some(int_dir) = app.internal_data_path() {
        let _ = std::fs::create_dir_all(&int_dir);
        let _ = std::env::set_current_dir(&int_dir);
    }

    let options = eframe::NativeOptions {
        renderer: eframe::Renderer::Wgpu,
        wgpu_options: eframe::egui_wgpu::WgpuConfiguration {
            present_mode: wgpu::PresentMode::AutoVsync,
            desired_maximum_frame_latency: Some(1),
            ..Default::default()
        },
        event_loop_builder: Some(Box::new(move |builder| {
            builder.with_android_app(app);
        })),
        ..Default::default()
    };

    if let Err(err) = run_gui_app(Cli::android_defaults(), options) {
        log::error!("ISDC GCS Android runtime exited with error: {err:?}");
    }
}
