//! Aggregator: runs the processors of one sensor and merges and sorts their peaks.
//!
//! Port of `acconeer.exptool.a121.algo.distance._aggregator` (Clear BSD, Copyright
//! Acconeer AB).

use a121::{Frame, ResultInfo, SessionConfig};

use super::{DistanceError, Processor, ProcessorContext, ProcessorOutput, ProcessorSpec};
use crate::algo::{PeakSortingMethod, count_to_f64, envelope_fwhm_m};
use crate::prelude::*;

/// The frame of one sensor in one group of a measurement.
#[derive(Debug, Clone, Copy)]
pub struct GroupFrame<'a> {
    /// The IQ frame.
    pub frame: Frame<'a>,
    /// Status of the frame, with the sensor temperature.
    pub info: ResultInfo,
}

/// Merged result of all processors of one sensor.
#[derive(Debug, Clone, PartialEq)]
pub struct AggregatorResult {
    /// Output of each processor, in spec order.
    pub processor_results: Vec<ProcessorOutput>,
    /// Distances in meters, in the configured order.
    pub estimated_distances: Vec<f64>,
    /// Strengths in dB, one per distance.
    pub estimated_strengths: Vec<f64>,
    /// Near edge status of the first processor. `false` if it does not estimate distances.
    pub near_edge_status: bool,
}

/// Runs the processors of one sensor and merges their peaks.
#[derive(Debug, Clone)]
pub struct Aggregator {
    /// Group index and processor of each spec.
    processors: Vec<(usize, Processor)>,
    /// Order of the merged peaks.
    sorting: PeakSortingMethod,
}

impl Aggregator {
    /// Creates the processors of `specs` for sensor `sensor_id`, one context per spec.
    ///
    /// # Errors
    ///
    /// Returns [`DistanceError::UnknownSensor`] if a group lacks the sensor,
    /// [`DistanceError::MissingContext`] if there are fewer contexts than specs, and the
    /// errors of [`Processor::new`].
    pub fn new(
        session: &SessionConfig,
        sensor_id: u8,
        base_step_length_m: f64,
        specs: &[ProcessorSpec],
        contexts: Vec<ProcessorContext>,
        sorting: PeakSortingMethod,
    ) -> Result<Self, DistanceError> {
        if contexts.len() < specs.len() {
            return Err(DistanceError::MissingContext);
        }

        let processors = specs
            .iter()
            .zip(contexts)
            .map(|(spec, context)| {
                let sensor_config = session
                    .groups
                    .get(spec.group_index)
                    .and_then(|group| group.iter().find(|e| e.sensor_id == sensor_id))
                    .ok_or(DistanceError::UnknownSensor)?;
                let processor = Processor::new(
                    &sensor_config.config,
                    base_step_length_m,
                    spec.processor_config.clone(),
                    &spec.subsweep_indexes,
                    context,
                )?;

                Ok((spec.group_index, processor))
            })
            .collect::<Result<_, DistanceError>>()?;

        Ok(Self {
            processors,
            sorting,
        })
    }

    /// Processes one measurement: `frames` holds the frame of this sensor per group.
    ///
    /// # Errors
    ///
    /// Returns [`DistanceError::GroupCount`] if a group frame is missing, and the errors
    /// of [`Processor::process`].
    pub fn process(
        &mut self,
        frames: &[GroupFrame<'_>],
    ) -> Result<AggregatorResult, DistanceError> {
        let mut results = Vec::with_capacity(self.processors.len());
        let mut peaks = Vec::new();

        for (group, processor) in &mut self.processors {
            let input = frames.get(*group).ok_or(DistanceError::GroupCount)?;
            let output = processor.process(&input.frame, input.info.temperature)?;
            let fwhm = envelope_fwhm_m(processor.profile());

            if let ProcessorOutput::Distances(result) = &output {
                peaks.extend(
                    result
                        .estimated_distances
                        .iter()
                        .zip(&result.estimated_strengths)
                        .map(|(&d, &s)| Peak {
                            distance: d,
                            strength: s,
                            fwhm,
                        }),
                );
            }

            results.push(output);
        }

        let mut merged = merge_peaks(&peaks);
        sort_peaks(&mut merged, self.sorting);

        Ok(AggregatorResult {
            near_edge_status: matches!(
                results.first(),
                Some(ProcessorOutput::Distances(r)) if r.near_edge_status
            ),
            estimated_distances: merged.iter().map(|p| p.distance).collect(),
            estimated_strengths: merged.iter().map(|p| p.strength).collect(),
            processor_results: results,
        })
    }
}

/// One peak with the envelope width of its processor.
#[derive(Debug, Clone, Copy, PartialEq)]
pub(crate) struct Peak {
    /// Distance in meters.
    pub(crate) distance: f64,
    /// Strength in dB.
    pub(crate) strength: f64,
    /// Envelope width of the profile of the processor, in meters.
    pub(crate) fwhm: f64,
}

/// Merges peaks closer than an envelope width into their mean.
///
/// The peaks are sorted by distance. Two neighbors merge if their gap is not more than the
/// envelope width of the farther peak. The Python tool picks the width with an index
/// shift; the farther peak of the closest pair then gets the width of the last input
/// peak. Kept, so the results are the same.
pub(crate) fn merge_peaks(peaks: &[Peak]) -> Vec<Peak> {
    let mut order: Vec<usize> = (0..peaks.len()).collect();
    order.sort_by(|&a, &b| peaks[a].distance.total_cmp(&peaks[b].distance));

    let mut clusters: Vec<Vec<Peak>> = Vec::new();

    for (rank, &index) in order.iter().enumerate() {
        let peak = peaks[index];
        let width_index = if index == 0 { peaks.len() - 1 } else { index };
        let starts_cluster =
            rank == 0 || peaks[width_index].fwhm < peak.distance - peaks[order[rank - 1]].distance;

        match clusters.last_mut() {
            Some(cluster) if !starts_cluster => cluster.push(peak),
            _ => clusters.push(vec![peak]),
        }
    }

    clusters.iter().map(|cluster| mean_peak(cluster)).collect()
}

/// Returns the mean distance and mean strength of a cluster of peaks.
fn mean_peak(cluster: &[Peak]) -> Peak {
    let n = count_to_f64(cluster.len());

    Peak {
        distance: cluster.iter().map(|p| p.distance).sum::<f64>() / n,
        strength: cluster.iter().map(|p| p.strength).sum::<f64>() / n,
        fwhm: cluster.first().map_or(0.0, |p| p.fwhm),
    }
}

/// Sorts peaks: closest first, or strongest first.
pub(crate) fn sort_peaks(peaks: &mut [Peak], method: PeakSortingMethod) {
    match method {
        PeakSortingMethod::Closest => peaks.sort_by(|a, b| a.distance.total_cmp(&b.distance)),
        PeakSortingMethod::Strongest => peaks.sort_by(|a, b| b.strength.total_cmp(&a.strength)),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Returns a peak with profile 1 width.
    fn peak(distance: f64, strength: f64) -> Peak {
        Peak {
            distance,
            strength,
            fwhm: 0.04,
        }
    }

    #[test]
    fn merges_close_peaks() {
        let merged = merge_peaks(&[peak(1.0, 10.0), peak(0.5, 4.0), peak(1.02, 20.0)]);
        assert_eq!(merged.len(), 2);
        assert!((merged[0].distance - 0.5).abs() < 1e-12);
        assert!((merged[1].distance - 1.01).abs() < 1e-12);
        assert!((merged[1].strength - 15.0).abs() < 1e-12);
    }

    #[test]
    fn sorts_strongest_first() {
        let mut peaks = vec![peak(1.0, 1.0), peak(2.0, 5.0)];
        sort_peaks(&mut peaks, PeakSortingMethod::Strongest);
        assert!((peaks[0].distance - 2.0).abs() < 1e-12);
        sort_peaks(&mut peaks, PeakSortingMethod::Closest);
        assert!((peaks[0].distance - 1.0).abs() < 1e-12);
    }
}
