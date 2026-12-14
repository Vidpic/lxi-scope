//! Runtime capabilities: which optional parts of [`Oscilloscope`] a family
//! supports.
//!
//! The model is only known after `*IDN?`, so support is decided at run
//! time, per [`Family`]. Ask before connecting with [`Family::features`], or
//! on a connected scope with [`Oscilloscope::supports`]. Calling a method
//! whose feature is missing fails with [`Error::Unsupported`]; calling one
//! whose feature is present can still fail with it for a single variant
//! the family lacks (e.g. one FFT window), and with an instrument error if
//! a licensed option (MSO, segmented memory) is not installed.
//!
//! The core of [`Oscilloscope`] (run control, channels, timebase, edge
//! trigger, sweep, waveforms) has no feature: every driver provides it.
//!
//! [`Oscilloscope`]: crate::Oscilloscope
//! [`Oscilloscope::supports`]: crate::Oscilloscope::supports
//! [`Error::Unsupported`]: crate::Error::Unsupported

use std::fmt;

use crate::Family;

macro_rules! features {
    ($( $(#[$doc:meta])* $variant:ident = $bit:literal, $name:literal; )*) => {
        /// An optional capability. See the [module docs](self).
        #[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, PartialOrd, Ord)]
        #[non_exhaustive]
        pub enum Feature {
            $( $(#[$doc])* $variant, )*
        }

        impl Feature {
            /// Every feature, in declaration order.
            pub const ALL: &'static [Feature] = &[$(Feature::$variant),*];

            const fn bit(self) -> u64 {
                match self { $(Self::$variant => 1 << $bit,)* }
            }

            /// Short human-readable name.
            pub fn name(self) -> &'static str {
                match self { $(Self::$variant => $name,)* }
            }
        }
    };
}

features! {
    /// [`force_trigger`](crate::Oscilloscope::force_trigger).
    ForceTrigger = 0, "force trigger";
    /// [`wait_armed`](crate::Oscilloscope::wait_armed).
    WaitArmed = 1, "wait until armed";
    /// [`configure_acquisition`](crate::Oscilloscope::configure_acquisition)
    /// and [`acquisition`](crate::Oscilloscope::acquisition).
    AcquisitionSettings = 2, "acquisition settings";
    /// [`sample_rate`](crate::Oscilloscope::sample_rate).
    SampleRate = 3, "sample rate";
    /// [`measure`](crate::Oscilloscope::measure).
    Measurements = 4, "measurements";
    /// [`screenshot`](crate::Oscilloscope::screenshot), in at least one format.
    Screenshots = 5, "screenshots";
    /// [`ChannelConfig::current_sense`](crate::ChannelConfig::current_sense).
    CurrentChannels = 6, "current channels";

    /// [`Trigger::PulseWidth`](crate::Trigger::PulseWidth).
    PulseWidthTrigger = 10, "pulse-width trigger";
    /// [`Trigger::Runt`](crate::Trigger::Runt).
    RuntTrigger = 11, "runt trigger";
    /// [`Trigger::Timeout`](crate::Trigger::Timeout).
    TimeoutTrigger = 12, "timeout trigger";
    /// [`Trigger::Window`](crate::Trigger::Window).
    WindowTrigger = 13, "window trigger";
    /// [`Trigger::SlewRate`](crate::Trigger::SlewRate).
    SlewRateTrigger = 14, "slew-rate trigger";
    /// [`set_trigger_holdoff`](crate::Oscilloscope::set_trigger_holdoff).
    TriggerHoldoff = 15, "trigger holdoff";

    /// [`set_math`](crate::Oscilloscope::set_math) with arithmetic functions.
    Math = 20, "math";
    /// [`MathFunction::Fft`](crate::MathFunction::Fft) and
    /// [`read_spectrum`](crate::Oscilloscope::read_spectrum).
    Fft = 21, "FFT";

    /// [`configure_digital`](crate::Oscilloscope::configure_digital),
    /// [`Source::Digital`](crate::Source::Digital) and
    /// [`TriggerSource::Digital`](crate::TriggerSource::Digital). MSO
    /// models only; some need a licence.
    DigitalChannels = 30, "digital channels";

    /// [`save_setup`](crate::Oscilloscope::save_setup) and
    /// [`recall_setup`](crate::Oscilloscope::recall_setup): setups in
    /// numbered slots on the instrument.
    SetupSlots = 40, "setup slots";
    /// [`setup`](crate::Oscilloscope::setup) and
    /// [`restore_setup`](crate::Oscilloscope::restore_setup): the setup as
    /// bytes, to keep on the PC.
    SetupTransfer = 41, "setup transfer";
    /// [`save_reference`](crate::Oscilloscope::save_reference) and
    /// [`show_reference`](crate::Oscilloscope::show_reference).
    References = 42, "reference waveforms";
    /// [`configure_segments`](crate::Oscilloscope::configure_segments) and
    /// [`read_segment`](crate::Oscilloscope::read_segment).
    Segmented = 43, "segmented memory";
}

impl fmt::Display for Feature {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(self.name())
    }
}

/// A set of [`Feature`]s.
#[derive(Clone, Copy, PartialEq, Eq, Hash, Default)]
pub struct Features(u64);

impl Features {
    /// The empty set.
    pub const EMPTY: Features = Features(0);

    /// The set of `features`, usable in `const`.
    pub const fn of(features: &[Feature]) -> Self {
        let mut bits = 0;
        let mut i = 0;
        while i < features.len() {
            bits |= features[i].bit();
            i += 1;
        }
        Features(bits)
    }

    /// Whether `feature` is in the set.
    pub const fn contains(self, feature: Feature) -> bool {
        self.0 & feature.bit() != 0
    }

    /// The set plus `feature`.
    pub const fn with(self, feature: Feature) -> Self {
        Features(self.0 | feature.bit())
    }

    /// The set minus `feature`.
    pub const fn without(self, feature: Feature) -> Self {
        Features(self.0 & !feature.bit())
    }

    /// Every feature in either set.
    pub const fn union(self, other: Features) -> Self {
        Features(self.0 | other.0)
    }

    /// Whether the set has no features.
    pub const fn is_empty(self) -> bool {
        self.0 == 0
    }

    /// Number of features in the set.
    pub fn len(self) -> usize {
        self.0.count_ones() as usize
    }

    /// The features in the set, in [`Feature::ALL`] order.
    pub fn iter(self) -> impl Iterator<Item = Feature> {
        Feature::ALL
            .iter()
            .copied()
            .filter(move |f| self.contains(*f))
    }
}

impl FromIterator<Feature> for Features {
    fn from_iter<I: IntoIterator<Item = Feature>>(iter: I) -> Self {
        iter.into_iter().fold(Features::EMPTY, Features::with)
    }
}

impl fmt::Debug for Features {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_set().entries(self.iter()).finish()
    }
}

impl Family {
    /// What the built-in driver supports on this family, without
    /// connecting. Empty for families without a driver.
    pub fn features(self) -> Features {
        crate::drivers::features(self)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn set_operations() {
        let s = Features::of(&[Feature::Math, Feature::Fft]);
        assert!(s.contains(Feature::Fft));
        assert!(!s.contains(Feature::Segmented));
        assert_eq!(s.without(Feature::Fft).len(), 1);
        assert_eq!(
            s.iter().collect::<Vec<_>>(),
            vec![Feature::Math, Feature::Fft]
        );
        assert_eq!(
            [Feature::Fft].into_iter().collect::<Features>(),
            Features::of(&[Feature::Fft])
        );
    }

    #[test]
    fn bits_are_unique() {
        let all: Features = Feature::ALL.iter().copied().collect();
        assert_eq!(all.len(), Feature::ALL.len());
    }
}
