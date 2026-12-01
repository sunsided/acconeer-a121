//! Non-coherent integration of maps over frames.

use crate::Grid;
#[cfg(not(any(feature = "std", test)))]
use crate::prelude::*;

/// Exponential moving average of the power (squared magnitude) of maps.
///
/// Integrating the power of several coherent (FFT) maps lowers the noise variance,
/// so weak but steady targets stand out before the CFAR step. The output is a
/// magnitude again (square root of the mean power).
#[derive(Debug, Clone)]
pub struct NoncoherentIntegrator {
    /// Weight of the old state, `0.0..1.0`. 0 disables the integration.
    smoothing: f32,
    /// Mean power per cell. `None` until the first map.
    power: Option<Grid>,
    /// Number of maps since the last reset, saturating. Used for a fast start.
    count: u16,
}

impl NoncoherentIntegrator {
    /// Creates an integrator with a time constant of `frames` frames.
    ///
    /// The smoothing factor is `exp(-1 / frames)`. A value of 0 or less disables it.
    #[must_use]
    pub fn new(frames: f32) -> Self {
        let smoothing = if frames > 0.0 && frames.is_finite() {
            (-1.0 / frames).exp()
        } else {
            0.0
        };

        Self {
            smoothing,
            power: None,
            count: 0,
        }
    }

    /// Adds `map` and returns the integrated magnitude map.
    ///
    /// A map with another shape than the previous one restarts the integration.
    pub fn update(&mut self, map: &Grid) -> Grid {
        let state = match &mut self.power {
            Some(state) if state.rows() == map.rows() && state.cols() == map.cols() => state,
            slot => {
                self.count = 0;
                slot.insert(Grid::zeros(map.rows(), map.cols()))
            }
        };

        // Fast start: the first maps get more weight, as in the Python presence detector.
        let sf = self
            .smoothing
            .min(1.0 - 1.0 / (1.0 + f32::from(self.count)));
        self.count = self.count.saturating_add(1);

        for (p, &m) in state.data_mut().iter_mut().zip(map.data()) {
            *p = sf * *p + (1.0 - sf) * m * m;
        }

        let mut out = state.clone();
        for v in out.data_mut() {
            *v = v.sqrt();
        }

        out
    }

    /// Drops the integrated state.
    pub fn reset(&mut self) {
        self.power = None;
        self.count = 0;
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn first_map_passes_through() {
        let mut grid = Grid::zeros(1, 2);
        grid.set(0, 0, 3.0);
        let mut integrator = NoncoherentIntegrator::new(5.0);
        let out = integrator.update(&grid);
        assert!((out.get(0, 0).unwrap() - 3.0).abs() < 1e-6);
    }

    #[test]
    fn constant_input_stays_constant() {
        let mut grid = Grid::zeros(1, 1);
        grid.set(0, 0, 2.0);
        let mut integrator = NoncoherentIntegrator::new(5.0);
        for _ in 0..20 {
            let out = integrator.update(&grid);
            assert!((out.get(0, 0).unwrap() - 2.0).abs() < 1e-5);
        }
    }
}
