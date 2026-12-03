//! Hardware-in-the-loop characterization of the A121 (roadmap M9).
//!
//! Measures distance bias, phase noise, SNR, calibration repeatability, frame timing or
//! the compensation checks (leakage residual, coherent background, amplitude against
//! temperature; roadmap M10) on a live Exploration Server or a recording, and writes a
//! dated JSON report to `docs/characterization/`. The reports are for local use with our own implementation
//! only; they are not committed or published.
#![forbid(unsafe_code)]

use clap::{CommandFactory, FromArgMatches, Parser};
use radar::characterize::{self, Measure, Options};
use radar::cli::SourceArgs;

/// Command line options.
#[derive(Debug, Parser)]
#[command(
    version,
    about = "Characterizes the A121 on the bench and writes a JSON report (local use only, not a benchmark)"
)]
struct Args {
    /// Source and recording options.
    #[command(flatten)]
    source: SourceArgs,
    /// Options of all measurements.
    #[command(flatten)]
    options: Options,
    /// The measurement.
    #[command(subcommand)]
    measure: Measure,
}

fn main() -> Result<(), Box<dyn std::error::Error>> {
    // The fine-step distance preset suits a reflector better than the range-Doppler default.
    // A replay here plays once, unlike in the radar views.
    let matches = Args::command()
        .mut_arg("preset", |arg| arg.default_value("distance"))
        .mut_arg("replay", |arg| {
            arg.help(
                "Replays a recording once instead of a live sensor. Reads `.a121rec` files, \
                 and exptool `.h5` files with the `h5` feature",
            )
        })
        .get_matches();
    let args = Args::from_arg_matches(&matches).unwrap_or_else(|error| error.exit());

    if args.options.firmware.is_none() && args.source.replay.is_none() {
        eprintln!(
            "warning: the server does not report its firmware; declare it with \
             --firmware exploration-server|xm125-fw (the report holds null)"
        );
    }

    let mut source = characterize::open(&args.source)?;
    eprintln!("{}: measuring {} …", source.describe(), args.measure.name());
    let report = characterize::run(&mut *source, &args.source, &args.measure, &args.options)?;
    let path = report.save(args.options.out.as_deref())?;

    println!("{}", serde_json::to_string_pretty(&report.measurement)?);
    eprintln!("report written to {}", path.display());

    Ok(())
}
