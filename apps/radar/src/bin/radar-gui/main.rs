//! Desktop radar views for the Acconeer A121.
//!
//! Shows the range profile, a waterfall and the range-Doppler map with CFAR targets on
//! physical axes, and edits the sensor and pipeline configuration live. The detector
//! presets show the distance detector or the speed detector instead.
#![forbid(unsafe_code)]

mod app;
mod config_editor;
mod controls;
mod detector;
mod plots;
mod texture;

use clap::Parser;
use radar::cli::SourceArgs;

/// Command line options.
#[derive(Debug, Parser)]
#[command(version, about)]
struct Args {
    /// Source and recording options.
    #[command(flatten)]
    source: SourceArgs,
}

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let args = Args::parse();
    let session = args.source.spawn()?;
    let preset = args.source.preset;
    let recording = args.source.record.clone();
    let pipeline = args.source.pipeline_config();

    let options = eframe::NativeOptions {
        viewport: eframe::egui::ViewportBuilder::default()
            .with_inner_size([1400.0, 900.0])
            .with_title("A121 radar"),
        ..eframe::NativeOptions::default()
    };

    eframe::run_native(
        "a121-radar",
        options,
        Box::new(move |_| {
            Ok(Box::new(app::App::new(
                session, preset, recording, pipeline,
            )))
        }),
    )?;

    Ok(())
}
