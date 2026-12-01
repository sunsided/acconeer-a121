//! Measurements and their decoding from result messages.

use crate::{Frame, Iq, Metadata, ResultInfo, SessionConfig, TickUnwrapper};

use super::Error;

/// The frame of one sensor in a measurement, with its status.
#[derive(Debug, Clone)]
pub struct SensorResult {
    /// ID of the sensor that measured the frame.
    pub sensor_id: u8,
    /// Status of the frame. [`ResultInfo::tick`] is the raw tick, which wraps.
    pub info: ResultInfo,
    /// The tick of [`SensorResult::info`] unwrapped across `u32` wraps.
    ///
    /// The count is monotonic for the life of the [`Client`](super::Client), see
    /// [`TickUnwrapper`]. The unwrapper advances with every measurement the client decodes,
    /// whether or not the caller keeps it, so dropping measurements does not break the count.
    pub unwrapped_tick: u64,
    /// The IQ points in sweep-major order. The length is a multiple of `sweep_len`.
    data: Vec<Iq>,
    /// Number of points in one sweep. Never zero.
    sweep_len: usize,
}

impl SensorResult {
    /// Returns a `sweeps × points` view of the frame.
    ///
    /// # Panics
    ///
    /// Never. The decoder checks that the data holds whole sweeps.
    #[must_use]
    pub fn frame(&self) -> Frame<'_> {
        Frame::new(&self.data, self.sweep_len)
            .expect("data holds whole sweeps: checked in check_layout and split_payload")
    }

    /// Returns the status and the IQ points (sweep-major) without a copy.
    #[must_use]
    pub fn into_parts(self) -> (ResultInfo, Vec<Iq>) {
        (self.info, self.data)
    }
}

/// One measurement of a session: one frame per sensor and group.
///
/// The single-sensor accessors ([`Measurement::info`], [`Measurement::frame`] and
/// [`Measurement::into_parts`]) use the first sensor of the first group.
#[derive(Debug, Clone)]
pub struct Measurement {
    /// The frames in the group and sensor order of the session config. Never empty, and
    /// the first group is never empty.
    groups: Vec<Vec<SensorResult>>,
}

impl Measurement {
    /// Returns the frames per group, in the order of the session config.
    #[must_use]
    pub fn groups(&self) -> &[Vec<SensorResult>] {
        &self.groups
    }

    /// Returns the frame of the first sensor in the first group.
    ///
    /// # Panics
    ///
    /// Never. The decoder only builds measurements with a first sensor.
    #[must_use]
    pub fn first(&self) -> &SensorResult {
        self.groups
            .first()
            .and_then(|group| group.first())
            .expect("a measurement has a first sensor: checked in decode_measurement")
    }

    /// Returns the status of the first sensor in the first group.
    #[must_use]
    pub fn info(&self) -> &ResultInfo {
        &self.first().info
    }

    /// Returns the unwrapped tick of the first sensor in the first group.
    #[must_use]
    pub fn unwrapped_tick(&self) -> u64 {
        self.first().unwrapped_tick
    }

    /// Returns a `sweeps × points` view of the frame of the first sensor in the first group.
    #[must_use]
    pub fn frame(&self) -> Frame<'_> {
        self.first().frame()
    }

    /// Returns the status and the IQ points of the first sensor in the first group.
    ///
    /// Drops the frames of all other sensors.
    ///
    /// # Panics
    ///
    /// Never. The decoder only builds measurements with a first sensor.
    #[must_use]
    pub fn into_parts(self) -> (ResultInfo, Vec<Iq>) {
        self.groups
            .into_iter()
            .next()
            .and_then(|group| group.into_iter().next())
            .expect("a measurement has a first sensor: checked in decode_measurement")
            .into_parts()
    }

    /// Returns the frames per group, in the order of the session config.
    #[must_use]
    pub fn into_groups(self) -> Vec<Vec<SensorResult>> {
        self.groups
    }
}

/// Checks that the metadata has the shape of the session and describes whole sweeps.
pub fn check_metadata(session: &SessionConfig, metadata: &[Vec<Metadata>]) -> Result<(), Error> {
    let same_shape = metadata.len() == session.groups.len()
        && metadata
            .iter()
            .zip(&session.groups)
            .all(|(entries, group)| entries.len() == group.len());
    if !same_shape {
        return Err(Error::Protocol(
            "metadata groups do not match the session config".into(),
        ));
    }

    metadata.iter().flatten().try_for_each(check_layout)
}

/// Checks that the metadata describes whole sweeps.
fn check_layout(metadata: &Metadata) -> Result<(), Error> {
    let sweep = metadata.sweep_data_length;
    if sweep == 0 || !metadata.frame_data_length.is_multiple_of(sweep) {
        return Err(Error::Protocol(format!(
            "frame length {} is not a multiple of sweep length {sweep}",
            metadata.frame_data_length
        )));
    }

    Ok(())
}

/// Decodes the frames of all sensors and checks their sizes against the metadata.
///
/// `config` and `metadata` describe the set-up session and have the same shape (checked by
/// [`check_metadata`]). The ticks of a measurement that decodes go through `ticks`.
pub fn decode_measurement(
    config: &SessionConfig,
    metadata: &[Vec<Metadata>],
    result_info: &[Vec<ResultInfo>],
    payload: &[u8],
    ticks: &mut TickUnwrapper,
) -> Result<Measurement, Error> {
    let same_shape = result_info.len() == metadata.len()
        && result_info
            .iter()
            .zip(metadata)
            .all(|(infos, group)| infos.len() == group.len());
    if !same_shape {
        return Err(Error::Protocol(
            "result_info groups do not match the session".into(),
        ));
    }

    let mut parts = split_payload(metadata, payload)?.into_iter();
    let raw_ticks: Vec<u32> = result_info.iter().flatten().map(|info| info.tick).collect();
    let mut unwrapped = ticks.unwrap_batch(&raw_ticks);
    let groups = config
        .groups
        .iter()
        .zip(result_info)
        .map(|(group, infos)| {
            group
                .iter()
                .zip(infos)
                .zip(parts.by_ref())
                .zip(unwrapped.by_ref())
                .map(
                    |(((entry, &info), (data, sweep_len)), unwrapped_tick)| SensorResult {
                        sensor_id: entry.sensor_id,
                        info,
                        unwrapped_tick,
                        data,
                        sweep_len,
                    },
                )
                .collect()
        })
        .collect();

    Ok(Measurement { groups })
}

/// Splits a result payload into one frame per sensor, in group and sensor order.
///
/// Each frame takes `frame_data_length` points of its metadata. Returns the points and
/// the sweep length of each frame.
fn split_payload(
    metadata: &[Vec<Metadata>],
    payload: &[u8],
) -> Result<Vec<(Vec<Iq>, usize)>, Error> {
    let mut rest = payload;
    let mut parts = Vec::new();

    for entry in metadata.iter().flatten() {
        let points = usize::try_from(entry.frame_data_length)
            .map_err(|_| Error::Protocol("frame length does not fit into usize".into()))?;
        let bytes = points.saturating_mul(crate::iq::IQ_BYTES);
        let (part, tail) = rest.split_at_checked(bytes).ok_or_else(|| {
            Error::Protocol(format!(
                "payload has {} bytes, metadata needs more",
                payload.len()
            ))
        })?;

        let mut data = vec![Iq::default(); points];
        crate::iq::decode_le(part, &mut data);
        let sweep_len = usize::try_from(entry.sweep_data_length)
            .expect("sweep length <= frame length, which fits into usize");
        parts.push((data, sweep_len));
        rest = tail;
    }

    if !rest.is_empty() {
        return Err(Error::Protocol(format!(
            "payload has {} bytes more than the metadata needs",
            rest.len()
        )));
    }

    Ok(parts)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{SensorConfig, SensorEntry};

    /// Builds metadata for frames of `sweeps` sweeps with `sweep_len` points.
    fn layout(sweeps: u32, sweep_len: u32) -> Metadata {
        Metadata {
            frame_data_length: sweeps * sweep_len,
            sweep_data_length: sweep_len,
            subsweep_data_offset: heapless::Vec::from_slice(&[0]).unwrap(),
            subsweep_data_length: heapless::Vec::from_slice(&[sweep_len]).unwrap(),
            calibration_temperature: 25,
            base_step_length_m: 0.0025,
            max_sweep_rate: 1000.0,
            high_speed_mode: None,
            tick_period_us: 0,
        }
    }

    /// Builds a session of 2 groups × 2 sensors: (1, 2) then (3, 1), with point counts 2, 3, 4, 6.
    fn two_by_two() -> (SessionConfig, Vec<Vec<Metadata>>) {
        let mut config = SessionConfig::single(1, SensorConfig::default());
        let entry = |sensor_id| SensorEntry {
            sensor_id,
            config: SensorConfig::default(),
        };
        config.groups[0].push(entry(2)).unwrap();
        let mut second = crate::SensorGroup::new();
        second.push(entry(3)).unwrap();
        second.push(entry(1)).unwrap();
        config.groups.push(second).unwrap();

        let metadata = vec![
            vec![layout(1, 2), layout(1, 3)],
            vec![layout(2, 2), layout(3, 2)],
        ];

        (config, metadata)
    }

    /// Decodes with the 2 × 2 session and a fresh tick unwrapper.
    fn decode(infos: &[Vec<ResultInfo>], payload: &[u8]) -> Result<Measurement, Error> {
        let (config, metadata) = two_by_two();
        decode_measurement(
            &config,
            &metadata,
            infos,
            payload,
            &mut TickUnwrapper::new(),
        )
    }

    /// Encodes points `0..count` as IQ pairs `(i, -i)`, little endian.
    fn payload(count: i16) -> Vec<u8> {
        (0..count)
            .flat_map(|i| [i.to_le_bytes(), (-i).to_le_bytes()].concat())
            .collect()
    }

    /// Builds result infos with the given ticks in group and sensor order.
    fn infos_with(ticks: [u32; 4]) -> Vec<Vec<ResultInfo>> {
        let info = |tick| ResultInfo {
            tick,
            ..ResultInfo::default()
        };
        vec![
            vec![info(ticks[0]), info(ticks[1])],
            vec![info(ticks[2]), info(ticks[3])],
        ]
    }

    /// Builds result infos whose ticks count up in group and sensor order.
    fn infos() -> Vec<Vec<ResultInfo>> {
        infos_with([10, 11, 12, 13])
    }

    #[test]
    fn payload_splits_by_group_then_sensor() {
        let measurement = decode(&infos(), &payload(15)).unwrap();
        let groups = measurement.groups();

        let ids: Vec<Vec<u8>> = groups
            .iter()
            .map(|g| g.iter().map(|r| r.sensor_id).collect())
            .collect();
        assert_eq!(ids, [[1, 2], [3, 1]]);

        let firsts: Vec<i16> = groups
            .iter()
            .flatten()
            .map(|r| r.frame().data()[0].re)
            .collect();
        assert_eq!(firsts, [0, 2, 5, 9]);
        assert_eq!(groups[1][1].frame().num_sweeps(), 3);
        assert_eq!(groups[1][1].frame().sweep(2).unwrap()[1], Iq::new(14, -14));
        assert_eq!(groups[1][0].info.tick, 12);

        assert_eq!(measurement.info().tick, 10);
        assert_eq!(measurement.frame().data().len(), 2);
        assert_eq!(measurement.into_parts().1, [Iq::new(0, 0), Iq::new(1, -1)]);
    }

    #[test]
    fn ticks_unwrap_across_sensors_and_measurements() {
        let (config, metadata) = two_by_two();
        let mut ticks = TickUnwrapper::new();
        let mut decode = |raw| {
            decode_measurement(
                &config,
                &metadata,
                &infos_with(raw),
                &payload(15),
                &mut ticks,
            )
            .unwrap()
        };
        let unwrapped = |m: &Measurement| -> Vec<u64> {
            m.groups()
                .iter()
                .flatten()
                .map(|r| r.unwrapped_tick)
                .collect()
        };
        let wrap = 1_u64 << 32;

        let first = decode([u32::MAX - 1, u32::MAX, 0, 1]);
        assert_eq!(
            unwrapped(&first),
            [u64::from(u32::MAX - 1), u64::from(u32::MAX), wrap, wrap + 1]
        );
        assert_eq!(first.info().tick, u32::MAX - 1);

        let second = decode([5, 6, 7, 8]);
        assert_eq!(second.unwrapped_tick(), wrap + 5);
    }

    #[test]
    fn payload_size_must_match() {
        assert!(matches!(
            decode(&infos(), &payload(14)),
            Err(Error::Protocol(_))
        ));
        assert!(matches!(
            decode(&infos(), &payload(16)),
            Err(Error::Protocol(_))
        ));
    }

    #[test]
    fn result_info_shape_must_match() {
        let mut short = infos();
        short[1].pop();
        assert!(matches!(
            decode(&short, &payload(15)),
            Err(Error::Protocol(_))
        ));
    }

    #[test]
    fn metadata_shape_must_match() {
        let (config, metadata) = two_by_two();
        assert!(check_metadata(&config, &metadata).is_ok());
        assert!(matches!(
            check_metadata(&config, &metadata[..1]),
            Err(Error::Protocol(_))
        ));
    }
}
