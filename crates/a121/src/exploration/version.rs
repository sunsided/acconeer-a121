//! RSS versions and the protocol features that depend on them.
//!
//! The server reports its RSS version in a `git describe` form:
//! `a121-vA.B.C[-rcD][-E-gSHA][-dirty]`. The Python tool maps it to a PEP 440 version:
//! `E` commits after a tag bump the last release part (`D` if present, else `C`) and become a
//! development release `.devE`. This module uses the same order.

use core::cmp::Ordering;
use core::fmt;
use core::iter::Peekable;
use core::str::Split;

use crate::{Prf, SessionConfig};

use super::Error;

/// Sort key of an [`RssVersion`]: release, then pre-release rank, then development rank.
type SortKey = ((u32, u32, u32), (u8, u32), (u8, u32));

/// An RSS version of the A121 release line, ordered like PEP 440.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct RssVersion {
    /// Major, minor and micro release number.
    pub release: (u32, u32, u32),
    /// Release candidate number, `None` for a final release.
    pub rc: Option<u32>,
    /// Development release number, `None` for a tagged build.
    pub dev: Option<u32>,
}

impl RssVersion {
    /// Creates a version without release candidate and development parts.
    #[must_use]
    pub const fn new(major: u32, minor: u32, micro: u32) -> Self {
        Self {
            release: (major, minor, micro),
            rc: None,
            dev: None,
        }
    }

    /// Returns a copy that is the development release `dev` of this version.
    #[must_use]
    pub const fn with_dev(self, dev: u32) -> Self {
        Self {
            dev: Some(dev),
            ..self
        }
    }

    /// Parses a server version string such as `a121-v1.14.0` or `a121-v1.2.3-rc4-12-gabc`.
    ///
    /// Text after the known parts (for example `-dirty`) is ignored, like the Python tool does.
    ///
    /// # Errors
    ///
    /// Returns [`Error::Unsupported`] if the release line is not `a121`, and
    /// [`Error::Protocol`] if the text does not have the `git describe` form.
    pub fn parse(text: &str) -> Result<Self, Error> {
        let invalid = || Error::Protocol(format!("invalid RSS version {text:?}"));
        let (line, rest) = text.split_once("-v").ok_or_else(invalid)?;
        if line != "a121" {
            return Err(Error::Unsupported(format!(
                "RSS version {text:?} is not of the a121 release line"
            )));
        }

        let mut parts = rest.split('-');
        let release = parse_release(parts.next().unwrap_or_default()).ok_or_else(invalid)?;
        let mut parts = parts.peekable();
        let mut rc = match parts.peek().and_then(|part| part.strip_prefix("rc")) {
            Some(number) => {
                parts.next();
                Some(number.parse().map_err(|_| invalid())?)
            }
            None => None,
        };
        let dev = parse_dev(&mut parts);

        let mut version = Self { release, rc, dev };
        if dev.is_some() {
            match rc.as_mut() {
                Some(rc) => *rc = rc.saturating_add(1),
                None => version.release.2 = version.release.2.saturating_add(1),
            }

            version.rc = rc;
        }

        Ok(version)
    }

    /// Returns the sort key: release, then pre-release rank, then development rank.
    ///
    /// A development release of a final version sorts before all its release candidates.
    /// A version without a development part sorts after all its development releases.
    fn key(&self) -> SortKey {
        let pre = match (self.rc, self.dev) {
            (Some(rc), _) => (1, rc),
            (None, Some(_)) => (0, 0),
            (None, None) => (2, 0),
        };
        let dev = self.dev.map_or((1, 0), |dev| (0, dev));

        (self.release, pre, dev)
    }
}

impl Ord for RssVersion {
    fn cmp(&self, other: &Self) -> Ordering {
        self.key().cmp(&other.key())
    }
}

impl PartialOrd for RssVersion {
    fn partial_cmp(&self, other: &Self) -> Option<Ordering> {
        Some(self.cmp(other))
    }
}

impl fmt::Display for RssVersion {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let (major, minor, micro) = self.release;
        write!(f, "{major}.{minor}.{micro}")?;
        if let Some(rc) = self.rc {
            write!(f, "rc{rc}")?;
        }

        if let Some(dev) = self.dev {
            write!(f, ".dev{dev}")?;
        }

        Ok(())
    }
}

/// Parses `A.B.C` into three numbers.
fn parse_release(text: &str) -> Option<(u32, u32, u32)> {
    let mut numbers = text.split('.').map(str::parse::<u32>);
    let release = (
        numbers.next()?.ok()?,
        numbers.next()?.ok()?,
        numbers.next()?.ok()?,
    );

    numbers.next().is_none().then_some(release)
}

/// Takes the `E-gSHA` part (commits since the tag) if the next two parts have that form.
fn parse_dev(parts: &mut Peekable<Split<'_, char>>) -> Option<u32> {
    let mut ahead = parts.clone();
    let count = ahead.next()?.parse().ok()?;
    ahead.next().filter(|sha| sha.starts_with('g'))?;
    parts.next();
    parts.next();

    Some(count)
}

/// Oldest RSS version that the client supports (exclusive bound, as in the Python tool).
const UNSUPPORTED_UP_TO: RssVersion = RssVersion::new(0, 2, 0);

/// First RSS version that accepts stored calibrations in `setup`.
const CALIBRATION_REUSE: RssVersion = RssVersion::new(0, 4, 3).with_dev(280);

/// First RSS version that supports [`Prf::Prf5_2MHz`].
const PRF_5_2_MHZ: RssVersion = RssVersion::new(0, 4, 3).with_dev(310);

/// First RSS version that supports [`Prf::Prf15_6MHz`].
const PRF_15_6_MHZ: RssVersion = RssVersion::new(0, 7, 1).with_dev(37);

/// First RSS version that knows the `iq_imbalance_compensation` subsweep key.
const IQ_IMBALANCE_COMPENSATION: RssVersion = RssVersion::new(1, 9, 1).with_dev(84);

/// Protocol features of a server, derived from its RSS version.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[expect(
    clippy::struct_excessive_bools,
    reason = "each flag is an independent server feature, not a state of one machine"
)]
pub struct Features {
    /// `setup` accepts a `calibration_info` list.
    pub calibration_reuse: bool,
    /// The sensor supports a PRF of 5.2 MHz.
    pub prf_5_2_mhz: bool,
    /// The sensor supports a PRF of 15.6 MHz.
    pub prf_15_6_mhz: bool,
    /// `setup` accepts the `iq_imbalance_compensation` subsweep key.
    pub iq_imbalance_compensation: bool,
}

impl Features {
    /// All features of the newest server.
    #[cfg(test)]
    pub const LATEST: Self = Self {
        calibration_reuse: true,
        prf_5_2_mhz: true,
        prf_15_6_mhz: true,
        iq_imbalance_compensation: true,
    };

    /// Returns the features of a server with RSS version `version`.
    ///
    /// # Errors
    ///
    /// Returns [`Error::Unsupported`] for RSS 0.2.0 and older.
    pub fn of(version: RssVersion) -> Result<Self, Error> {
        if version <= UNSUPPORTED_UP_TO {
            return Err(Error::Unsupported(format!(
                "RSS version {version} is too old"
            )));
        }

        Ok(Self {
            calibration_reuse: version >= CALIBRATION_REUSE,
            prf_5_2_mhz: version >= PRF_5_2_MHZ,
            prf_15_6_mhz: version >= PRF_15_6_MHZ,
            iq_imbalance_compensation: version >= IQ_IMBALANCE_COMPENSATION,
        })
    }

    /// Checks that the server supports `session` and, if present, stored calibrations.
    ///
    /// # Errors
    ///
    /// Returns [`Error::Unsupported`] that names the first feature the server does not have.
    pub fn check(self, session: &SessionConfig, with_calibration: bool) -> Result<(), Error> {
        let unsupported = |what: &str| {
            Err(Error::Unsupported(format!(
                "the connected Exploration Server does not support {what}"
            )))
        };
        let subsweeps = || {
            session
                .groups
                .iter()
                .flatten()
                .flat_map(|entry| entry.config.subsweeps.iter())
        };

        if with_calibration && !self.calibration_reuse {
            return unsupported("calibration reuse");
        }

        if !self.prf_5_2_mhz && subsweeps().any(|s| s.prf == Prf::Prf5_2MHz) {
            return unsupported("a PRF of 5.2 MHz");
        }

        if !self.prf_15_6_mhz && subsweeps().any(|s| s.prf == Prf::Prf15_6MHz) {
            return unsupported("a PRF of 15.6 MHz");
        }

        if !self.iq_imbalance_compensation && subsweeps().any(|s| s.iq_imbalance_compensation) {
            return unsupported("IQ imbalance compensation");
        }

        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::SensorConfig;

    /// Parses a version string that the test knows to be valid.
    fn v(text: &str) -> RssVersion {
        RssVersion::parse(text).unwrap()
    }

    #[test]
    fn parses_like_the_python_tool() {
        assert_eq!(v("a121-v1.14.0"), RssVersion::new(1, 14, 0));
        assert_eq!(v("a121-v1.2.3-123-g0e03503be1").to_string(), "1.2.4.dev123");
        assert_eq!(v("a121-v1.2.3-rc4").to_string(), "1.2.3rc4");
        assert_eq!(
            v("a121-v1.2.3-rc4-123-g0e03503be1-dirty").to_string(),
            "1.2.3rc5.dev123"
        );
        assert_eq!(v("a121-v1.2.3-dirty"), RssVersion::new(1, 2, 3));
    }

    #[test]
    fn rejects_bad_text() {
        assert!(matches!(
            RssVersion::parse("a111-v2.0.0"),
            Err(Error::Unsupported(_))
        ));
        assert!(matches!(
            RssVersion::parse("1.2.3"),
            Err(Error::Protocol(_))
        ));
        assert!(matches!(
            RssVersion::parse("a121-v1.2"),
            Err(Error::Protocol(_))
        ));
        assert!(matches!(
            RssVersion::parse("a121-v1.2.3-rcX"),
            Err(Error::Protocol(_))
        ));
    }

    #[test]
    fn orders_like_pep_440() {
        let ordered = [
            "a121-v0.4.2",
            "a121-v0.4.2-279-gabc",
            "a121-v0.4.3-rc1",
            "a121-v0.4.3-rc1-5-gabc",
            "a121-v0.4.3-rc2",
            "a121-v0.4.3",
            "a121-v0.4.3-1-gabc",
        ]
        .map(v);
        assert!(
            ordered.windows(2).all(|pair| pair[0] < pair[1]),
            "{ordered:?}"
        );
    }

    #[test]
    fn features_follow_the_version_thresholds() {
        assert!(matches!(
            Features::of(v("a121-v0.2.0")),
            Err(Error::Unsupported(_))
        ));
        assert_eq!(Features::of(v("a121-v1.14.0")).unwrap(), Features::LATEST);

        // PEP 440: a release candidate of 1.9.1 sorts after its dev builds, so it has the key;
        // a dev build on top of a 1.9.0 candidate (1.9.0rc2.dev50) does not.
        assert!(
            Features::of(v("a121-v1.9.1-rc1"))
                .unwrap()
                .iq_imbalance_compensation
        );
        assert!(
            !Features::of(v("a121-v1.9.0-rc1-50-gabc"))
                .unwrap()
                .iq_imbalance_compensation
        );

        let before_iq = Features::of(v("a121-v1.9.0-83-gabc")).unwrap();
        assert!(before_iq.prf_15_6_mhz && !before_iq.iq_imbalance_compensation);
        assert!(
            Features::of(v("a121-v1.9.0-84-gabc"))
                .unwrap()
                .iq_imbalance_compensation
        );
        assert!(
            Features::of(v("a121-v1.9.1"))
                .unwrap()
                .iq_imbalance_compensation
        );

        let before_15_6 = Features::of(v("a121-v0.7.0-36-gabc")).unwrap();
        assert!(before_15_6.prf_5_2_mhz && !before_15_6.prf_15_6_mhz);

        let before_5_2 = Features::of(v("a121-v0.4.2-309-gabc")).unwrap();
        assert!(before_5_2.calibration_reuse && !before_5_2.prf_5_2_mhz);

        assert!(
            !Features::of(v("a121-v0.4.2-279-gabc"))
                .unwrap()
                .calibration_reuse
        );
    }

    #[test]
    fn check_rejects_what_the_server_lacks() {
        let mut config = SensorConfig::default();
        config.subsweeps[0].prf = Prf::Prf13_0MHz;
        let session = SessionConfig::single(1, config);
        let old = Features::of(v("a121-v0.4.0")).unwrap();

        assert!(old.check(&session, false).is_ok());
        assert!(matches!(
            old.check(&session, true),
            Err(Error::Unsupported(_))
        ));

        let default = SessionConfig::single(1, SensorConfig::default());
        assert!(matches!(
            old.check(&default, false),
            Err(Error::Unsupported(_))
        ));
        assert!(Features::LATEST.check(&default, true).is_ok());
    }
}
