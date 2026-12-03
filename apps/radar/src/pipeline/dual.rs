//! Bilateration of a two-sensor session on top of the range-Doppler pipeline.
//!
//! [`DualPipeline`] runs one [`Pipeline`] per sensor. It clusters the CFAR targets of each
//! sensor and feeds their distances and SNRs to
//! [`a121_dsp::bilateration::Processor::process_peaks`], the port of the exptool
//! bilateration processor.
//!
//! The exptool tool feeds the processor from the distance detector. The radar apps use the
//! CFAR targets instead: the distance detector calibrates on one board, and a dual source
//! has two boards with two calibrations (see [`DualSource`](crate::DualSource)). The CFAR
//! targets need no calibration and also work in a replay. The cost: by default the
//! pipeline drops targets slower than [`PipelineConfig::min_speed_mps`], so bilateration
//! sees moving objects only. Showing static targets (`min_speed_mps` 0) includes static
//! reflectors.
//!
//! The frames of the two sensors arrive paired: the dual source pairs them by host time
//! with [`TimeMatcher`](a121_dsp::bilateration::TimeMatcher), and a recording stores the
//! pairs.
//!
//! ```mermaid
//! flowchart LR
//!     Left[sensor 1 frame] --> PL[Pipeline] --> CL[cluster targets]
//!     Right[sensor 2 frame] --> PR[Pipeline] --> CR[cluster targets]
//!     CL --> Processor[bilateration Processor]
//!     CR --> Processor
//!     PL -- view of sensor 1 --> View
//!     Processor -- points, objects without counterpart --> View
//! ```

use a121_dsp::bilateration::{ObjectWithoutCounterpart, Peaks, Processor, ProcessorResult, Side};

use super::{Pipeline, PipelineConfig, View};
use crate::cluster::{ClusterConfig, cluster_targets};
use crate::{Error, SensorFrame, Setup, Target};

/// Number of segments of an arc from [`Bilateration::arc`].
const ARC_SEGMENTS: u32 = 32;

/// The objects in the plane of one frame of a two-sensor session.
///
/// The coordinates of [`a121_dsp::bilateration`]: the origin is between the sensors, `y`
/// points forward and `x` from sensor 1 (left) to sensor 2 (right).
#[derive(Debug, Clone, PartialEq)]
pub struct Bilateration {
    /// Distance between the sensors, in meters.
    pub sensor_spacing_m: f64,
    /// Objects that both sensors see, and objects that one sensor sees.
    pub result: ProcessorResult,
}

impl Bilateration {
    /// Returns the `x` position of a sensor, in meters.
    #[must_use]
    pub fn sensor_x(&self, side: Side) -> f64 {
        match side {
            Side::Left => -self.sensor_spacing_m / 2.0,
            Side::Right => self.sensor_spacing_m / 2.0,
        }
    }

    /// Returns the half circle in front of the sensor (`y` ≥ 0) on which an object
    /// without counterpart lies, as `[x, y]` points from the right to the left.
    #[must_use]
    pub fn arc(&self, object: &ObjectWithoutCounterpart) -> Vec<[f64; 2]> {
        let center = self.sensor_x(object.sensor_position);

        (0..=ARC_SEGMENTS)
            .map(|i| {
                let angle = std::f64::consts::PI * f64::from(i) / f64::from(ARC_SEGMENTS);
                [
                    center + object.distance * angle.cos(),
                    object.distance * angle.sin(),
                ]
            })
            .collect()
    }
}

/// Runs a [`Pipeline`] per sensor of a two-sensor session and the bilateration processor
/// on their targets.
pub struct DualPipeline {
    /// The pipeline of sensor 1, the left sensor.
    left: Pipeline,
    /// The pipeline of sensor 2, the right sensor.
    right: Pipeline,
    /// The bilateration processor.
    processor: Processor,
    /// Grouping of the targets of each sensor into one peak per object.
    cluster: ClusterConfig,
    /// Distance between the sensors, in meters.
    sensor_spacing_m: f64,
}

impl DualPipeline {
    /// Creates the pipelines for a setup with two sensors in its first group.
    ///
    /// # Errors
    ///
    /// Returns [`Error::Unsupported`] if the first group does not hold two sensors with the
    /// same config, or the setup has no frame rate (the Kalman filters of the processor
    /// need one). Returns [`Error::Bilateration`] for an invalid
    /// [`PipelineConfig::bilateration`], and the errors of [`Pipeline::new`].
    pub fn new(setup: &Setup, config: &PipelineConfig) -> Result<Self, Error> {
        let Some([left, right]) = setup.session.groups.first().map(|g| &g[..]) else {
            return Err(Error::Unsupported("bilateration without two sensors"));
        };

        // Both pipelines use the metadata of the setup, which belongs to sensor 1.
        if left.config != right.config {
            return Err(Error::Unsupported(
                "bilateration of two sensors with different configs",
            ));
        }

        let update_rate = setup
            .session
            .update_rate
            .or(left.config.frame_rate)
            .ok_or(Error::Unsupported("bilateration without a frame rate"))?;
        let processor = Processor::new(&config.bilateration, f64::from(update_rate))?;

        Ok(Self {
            left: Pipeline::new(setup, config.clone())?,
            right: Pipeline::new(setup, config.clone())?,
            processor,
            cluster: config.cluster,
            sensor_spacing_m: config.bilateration.sensor_spacing_m,
        })
    }

    /// Processes the frames of sensor 1 and sensor 2 of one measurement. Returns the view
    /// of sensor 1 with the bilateration.
    ///
    /// # Errors
    ///
    /// Returns [`Error::Format`] if the group does not hold two frames, and the errors of
    /// [`Pipeline::process`].
    pub fn process(&mut self, group: &[SensorFrame]) -> Result<View, Error> {
        let [(left_info, left_data), (right_info, right_data)] = group else {
            return Err(Error::Format("measurement without two sensors".into()));
        };

        let mut view = self.left.process(*left_info, left_data)?;
        let right = self.right.process(*right_info, right_data)?;
        let (left_distances, left_strengths) = peaks(&view.targets, self.cluster);
        let (right_distances, right_strengths) = peaks(&right.targets, self.cluster);

        let result = self.processor.process_peaks(
            Peaks {
                distances: &left_distances,
                strengths: &left_strengths,
            },
            Peaks {
                distances: &right_distances,
                strengths: &right_strengths,
            },
        );
        view.bilateration = Some(Bilateration {
            sensor_spacing_m: self.sensor_spacing_m,
            result,
        });

        Ok(view)
    }
}

/// Returns the distances and SNRs of the target clusters: one peak per object.
fn peaks(targets: &[Target], cluster: ClusterConfig) -> (Vec<f64>, Vec<f64>) {
    cluster_targets(targets, &cluster)
        .iter()
        .map(|t| (f64::from(t.distance_m), f64::from(t.snr_db)))
        .unzip()
}

#[cfg(test)]
mod tests {
    use a121::{Iq, ResultInfo, SensorEntry, SensorGroup, SessionConfig};

    use super::*;
    use crate::pipeline::tests::noise;
    use crate::presets::Preset;

    /// Returns a setup with sensors 1 and 2 of the range-Doppler preset in one group.
    fn dual_setup() -> Setup {
        let config = Preset::RangeDoppler.sensor_config().unwrap();
        let mut group = SensorGroup::new();
        for sensor_id in [1, 2] {
            group
                .push(SensorEntry {
                    sensor_id,
                    config: config.clone(),
                })
                .unwrap();
        }
        let mut session = SessionConfig::default();
        session.groups.push(group).unwrap();

        Setup {
            session,
            ..Setup::offline(config, 1000)
        }
    }

    /// Builds frame `index` of one sensor: white noise and a target at point `col` that
    /// moves at 0.625 m/s. `seed` gives each sensor its own noise.
    #[expect(
        clippy::cast_possible_truncation,
        clippy::cast_precision_loss,
        reason = "test signal values stay far inside the i16 range"
    )]
    fn target_frame(setup: &Setup, index: usize, col: usize, seed: usize) -> Vec<Iq> {
        let sweeps = usize::from(setup.config().sweeps_per_frame);
        let points = usize::try_from(setup.metadata.sweep_data_length).unwrap();
        let mut data = Vec::with_capacity(sweeps * points);

        for s in 0..sweeps {
            for p in 0..points {
                let sample = seed + (index * sweeps + s) * points + p;
                let mut re = f32::from(noise(sample, 30));
                let mut im = f32::from(noise(sample + 7_919, 30));
                if p == col {
                    // 0.25 cycles per sweep at a sweep rate of 1 kHz: 0.625 m/s.
                    let phase = std::f32::consts::TAU * 0.25 * s as f32;
                    re += 1000.0 * phase.cos();
                    im += 1000.0 * phase.sin();
                }
                data.push(Iq::new(re as i16, im as i16));
            }
        }

        data
    }

    /// Runs 20 measurements with a moving target at point `left_col` of sensor 1 and at
    /// `right_col` of sensor 2. Returns the last bilateration. The Kalman filters of the
    /// processor count as valid after 12 measurements.
    fn run(left_col: usize, right_col: usize) -> Bilateration {
        let setup = dual_setup();
        let mut pipeline = DualPipeline::new(&setup, &PipelineConfig::default()).unwrap();
        let mut view = None;

        for tick in 0..20 {
            let info = ResultInfo {
                tick: tick * 100,
                ..ResultInfo::default()
            };
            let index = usize::try_from(tick).unwrap();
            let group = [
                (info, target_frame(&setup, index, left_col, 0)),
                (info, target_frame(&setup, index, right_col, 1_000_003)),
            ];
            view = Some(pipeline.process(&group).unwrap());
        }

        view.unwrap().bilateration.expect("a dual pipeline adds it")
    }

    #[test]
    fn object_closer_to_the_left_sensor_is_on_the_left() {
        // Points 40 and 42: 0.75 m and 0.78 m, 3 cm apart at a spacing of 10 cm.
        let bilateration = run(40, 42);

        let [point] = bilateration.result.points.as_slice() else {
            panic!("one point: {bilateration:?}");
        };
        assert!(point.x_coord < -0.01, "{point:?}");
        assert!((point.y_coord - 0.76).abs() < 0.05, "{point:?}");
        assert_eq!(bilateration.result.objects_without_counterpart, []);
    }

    #[test]
    fn distances_further_apart_than_the_spacing_have_no_counterpart() {
        // Points 40 and 60: 0.75 m and 1.05 m.
        let bilateration = run(40, 60);

        assert_eq!(bilateration.result.points, []);
        let [object, other] = bilateration.result.objects_without_counterpart.as_slice() else {
            panic!("two objects: {bilateration:?}");
        };
        assert_eq!(object.sensor_position, Side::Left);
        assert!((object.distance - 0.75).abs() < 0.02, "{object:?}");
        assert_eq!(other.sensor_position, Side::Right);
        assert!((other.distance - 1.05).abs() < 0.02, "{other:?}");

        let arc = bilateration.arc(object);
        let [first_x, _] = arc[0];
        let [last_x, _] = arc[arc.len() - 1];
        assert!((first_x - (-0.05 + object.distance)).abs() < 1e-9);
        assert!((last_x - (-0.05 - object.distance)).abs() < 1e-9);
        assert!(arc.iter().all(|&[_, y]| y >= -1e-9));
    }

    #[test]
    fn rejects_other_sessions() {
        let single = Setup::offline(Preset::RangeDoppler.sensor_config().unwrap(), 1000);
        assert!(matches!(
            DualPipeline::new(&single, &PipelineConfig::default()),
            Err(Error::Unsupported(_))
        ));

        let mut different = dual_setup();
        different.session.groups[0][1].config.sweeps_per_frame = 16;
        assert!(matches!(
            DualPipeline::new(&different, &PipelineConfig::default()),
            Err(Error::Unsupported(_))
        ));

        let mut no_rate = dual_setup();
        for entry in &mut no_rate.session.groups[0] {
            entry.config.frame_rate = None;
        }
        assert!(matches!(
            DualPipeline::new(&no_rate, &PipelineConfig::default()),
            Err(Error::Unsupported(_))
        ));

        let mut pipeline = DualPipeline::new(&dual_setup(), &PipelineConfig::default()).unwrap();
        let frame = (ResultInfo::default(), vec![Iq::new(0, 0)]);
        assert!(matches!(pipeline.process(&[frame]), Err(Error::Format(_))));
    }
}
