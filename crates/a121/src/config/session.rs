//! Configuration of a session: groups of sensors with one sensor config each.

use heapless::Vec;

use super::{SensorConfig, SessionError};

/// Largest number of groups in one session.
///
/// shortcut: fixed capacity so the type stays `no_std` without `alloc`; raise it when a
/// board needs more groups.
pub const MAX_GROUPS: usize = 4;

/// Largest number of sensors in one group.
///
/// shortcut: fixed capacity so the type stays `no_std` without `alloc`; raise it when a
/// board carries more sensors.
pub const MAX_SENSORS_PER_GROUP: usize = 5;

/// The sensors of one group, in measurement order.
pub type SensorGroup = Vec<SensorEntry, MAX_SENSORS_PER_GROUP>;

/// One sensor of a group and its configuration.
#[derive(Debug, Clone, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct SensorEntry {
    /// ID of the sensor on the board. The first sensor has ID 1.
    pub sensor_id: u8,
    /// Configuration of the sensor in this group.
    pub config: SensorConfig,
}

/// Configuration of a session, equal to the `SessionConfig` of the Python Exploration Tool.
///
/// A session holds one or more groups. The server measures the groups one after the
/// other. All sensors of a group measure in parallel. A sensor can occur in more than one
/// group; the server then configures it again before each measurement.
///
/// # Examples
///
/// ```
/// use a121::{SensorConfig, SessionConfig};
///
/// let session = SessionConfig::single(1, SensorConfig::default());
/// assert_eq!(session.validate(), Ok(()));
/// assert_eq!(session.first().map(|entry| entry.sensor_id), Some(1));
/// ```
#[derive(Debug, Clone, PartialEq, Default)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct SessionConfig {
    /// The groups in measurement order. Must hold one group or more.
    ///
    /// Each group must hold one sensor or more, and a sensor ID only once.
    pub groups: Vec<SensorGroup, MAX_GROUPS>,
    /// Upper limit of the frame rate on the server side, in hertz. `None` sets no limit.
    ///
    /// Must be positive and finite. A set update rate needs an unset frame rate in all
    /// sensor configs.
    pub update_rate: Option<f32>,
}

impl SessionConfig {
    /// Returns a session with one group that holds only sensor `sensor_id`.
    ///
    /// # Panics
    ///
    /// Never. Both capacities are 1 or more.
    #[must_use]
    pub fn single(sensor_id: u8, config: SensorConfig) -> Self {
        let mut group = SensorGroup::new();
        group
            .push(SensorEntry { sensor_id, config })
            .unwrap_or_else(|_| unreachable!("MAX_SENSORS_PER_GROUP is 1 or more"));
        let mut groups = Vec::new();
        groups
            .push(group)
            .unwrap_or_else(|_| unreachable!("MAX_GROUPS is 1 or more"));

        Self {
            groups,
            update_rate: None,
        }
    }

    /// Returns the first sensor of the first group, or `None` if there is no sensor.
    #[must_use]
    pub fn first(&self) -> Option<&SensorEntry> {
        self.groups.first()?.first()
    }

    /// Returns all sensors with their group index, in measurement order.
    pub fn entries(&self) -> impl Iterator<Item = (usize, &SensorEntry)> {
        self.groups
            .iter()
            .enumerate()
            .flat_map(|(index, group)| group.iter().map(move |entry| (index, entry)))
    }

    /// Checks the group layout, the update rate and all sensor configs.
    ///
    /// The rules and their order mirror the Python Exploration Tool.
    ///
    /// # Errors
    ///
    /// Returns the first [`SessionError`] that applies.
    pub fn validate(&self) -> Result<(), SessionError> {
        self.validate_layout()?;
        self.validate_update_rate()?;

        for (group, entry) in self.entries() {
            validate_entry(group, entry, self.update_rate.is_some())?;
        }

        Ok(())
    }

    /// Checks that the session has groups, the groups have sensors, and IDs are unique.
    fn validate_layout(&self) -> Result<(), SessionError> {
        if self.groups.is_empty() {
            return Err(SessionError::NoGroups);
        }

        for (index, group) in self.groups.iter().enumerate() {
            if group.is_empty() {
                return Err(SessionError::EmptyGroup { group: index });
            }

            if let Some(sensor_id) = first_duplicate_id(group) {
                return Err(SessionError::DuplicateSensor {
                    group: index,
                    sensor_id,
                });
            }
        }

        Ok(())
    }

    /// Checks that a set update rate is positive and finite.
    fn validate_update_rate(&self) -> Result<(), SessionError> {
        if self
            .update_rate
            .is_some_and(|r| !(r.is_finite() && r > 0.0))
        {
            return Err(SessionError::InvalidUpdateRate);
        }

        Ok(())
    }
}

/// Checks the sensor config of one entry, and that it has no frame rate next to an update rate.
fn validate_entry(
    group: usize,
    entry: &SensorEntry,
    has_update_rate: bool,
) -> Result<(), SessionError> {
    let sensor_id = entry.sensor_id;
    entry
        .config
        .validate()
        .map_err(|error| SessionError::Sensor {
            group,
            sensor_id,
            error,
        })?;

    if has_update_rate && entry.config.frame_rate.is_some() {
        return Err(SessionError::UpdateRateWithFrameRate { group, sensor_id });
    }

    Ok(())
}

/// Returns the first sensor ID that occurs twice in `group`.
fn first_duplicate_id(group: &SensorGroup) -> Option<u8> {
    group.iter().enumerate().find_map(|(index, entry)| {
        group[..index]
            .iter()
            .any(|earlier| earlier.sensor_id == entry.sensor_id)
            .then_some(entry.sensor_id)
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::ConfigError;

    /// Builds a session from groups of sensor IDs, all with the default config.
    fn session(ids: &[&[u8]]) -> SessionConfig {
        let mut config = SessionConfig::default();
        for group_ids in ids {
            let mut group = SensorGroup::new();
            for &sensor_id in *group_ids {
                group
                    .push(SensorEntry {
                        sensor_id,
                        config: SensorConfig::default(),
                    })
                    .unwrap();
            }
            config.groups.push(group).unwrap();
        }
        config
    }

    #[test]
    fn single_is_valid() {
        let config = SessionConfig::single(2, SensorConfig::default());
        assert_eq!(config.validate(), Ok(()));
        assert_eq!(config.first().unwrap().sensor_id, 2);
    }

    #[test]
    fn multi_group_is_valid() {
        let config = session(&[&[1, 2], &[2]]);
        assert_eq!(config.validate(), Ok(()));
        let ids: Vec<_, 8> = config.entries().map(|(g, e)| (g, e.sensor_id)).collect();
        assert_eq!(ids, [(0, 1), (0, 2), (1, 2)]);
    }

    #[test]
    fn layout_errors() {
        assert_eq!(session(&[]).validate(), Err(SessionError::NoGroups));
        assert_eq!(
            session(&[&[1], &[]]).validate(),
            Err(SessionError::EmptyGroup { group: 1 })
        );
        assert_eq!(
            session(&[&[1], &[3, 2, 3]]).validate(),
            Err(SessionError::DuplicateSensor {
                group: 1,
                sensor_id: 3
            })
        );
    }

    #[test]
    fn update_rate_rules() {
        let mut config = session(&[&[1, 2]]);
        config.update_rate = Some(0.0);
        assert_eq!(config.validate(), Err(SessionError::InvalidUpdateRate));
        config.update_rate = Some(f32::NAN);
        assert_eq!(config.validate(), Err(SessionError::InvalidUpdateRate));

        config.update_rate = Some(10.0);
        assert_eq!(config.validate(), Ok(()));
        config.groups[0][1].config.frame_rate = Some(5.0);
        assert_eq!(
            config.validate(),
            Err(SessionError::UpdateRateWithFrameRate {
                group: 0,
                sensor_id: 2
            })
        );
    }

    #[test]
    fn sensor_errors_carry_location() {
        let mut config = session(&[&[1], &[4]]);
        config.groups[1][0].config.sweeps_per_frame = 0;
        assert_eq!(
            config.validate(),
            Err(SessionError::Sensor {
                group: 1,
                sensor_id: 4,
                error: ConfigError::SweepsPerFrameZero
            })
        );
    }
}
