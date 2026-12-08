//! The modules that moved to `radar-dsp` stay reachable at their `a121-dsp` paths.
//!
//! `cargo semver-checks` does not follow `pub use` of items from another crate and reports
//! them as removed, so this test pins the old paths instead.

use a121_dsp::cfar::{CfarConfig, Detection, os_cfar_2d};
use a121_dsp::integrate::NoncoherentIntegrator;

/// Test: `Grid`, `grid::Grid`, `cfar` and `integrate` resolve under `a121_dsp` and are the
/// `radar_dsp` items.
#[test]
fn moved_items_keep_their_paths() {
    let root: fn(a121_dsp::Grid) -> radar_dsp::Grid = |grid| grid;
    let module: fn(a121_dsp::grid::Grid) -> radar_dsp::Grid = |grid| grid;
    let cfar: fn(&a121_dsp::Grid, &CfarConfig) -> Vec<Detection> = os_cfar_2d;
    let integrator: fn(NoncoherentIntegrator) -> radar_dsp::integrate::NoncoherentIntegrator =
        |integrator| integrator;

    let _ = (root, module, cfar, integrator);
}
