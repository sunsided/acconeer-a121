//! Terminal radar views for the Acconeer A121.
//!
//! Shows the range profile, a waterfall, the range-Doppler map with CFAR targets and the
//! presence detector, from a live Exploration Server or a recording. The detector presets
//! show the distance detector or the speed detector instead.
#![forbid(unsafe_code)]

mod app;
mod detector;
mod heatmap;
mod ui;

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
    let app = app::App::new(session, args.source.preset, args.source.pipeline_config());

    ratatui::run(|terminal| app.run(terminal))?;

    Ok(())
}
