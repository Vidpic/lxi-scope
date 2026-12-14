//! Vendor-neutral settings and results. All values are SI units
//! (volts, seconds, hertz, ohms) unless a field says otherwise.
//!
//! Setting structs have only `Option` fields: a setter applies the fields that
//! are `Some` and leaves the rest as they are on the instrument. A getter fills
//! in what the instrument reports; a field stays `None` if the model cannot
//! report it.

use std::fmt;

/// A waveform source: analog channel, math, reference or digital channel.
/// Numbers are as printed on the instrument: 1-based, except digital
/// channels, which count from `D0`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
#[non_exhaustive]
pub enum Source {
    /// Analog channel `CH<n>`.
    Channel(u8),
    /// Math channel `MATH<n>`.
    Math(u8),
    /// Reference waveform `REF<n>`.
    Reference(u8),
    /// Digital (logic) channel `D<n>` of an MSO. Waveform values are `0.0`
    /// or `1.0`. Needs [`Feature::DigitalChannels`](crate::Feature::DigitalChannels).
    ///
    /// Scopes with logic probes on analog inputs (Tektronix 4/5/6 Series
    /// FlexChannel) count across probes: `D0`–`D7` are the probe on CH1,
    /// `D8`–`D15` the one on CH2, and so on.
    Digital(u8),
}

impl fmt::Display for Source {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Channel(n) => write!(f, "CH{n}"),
            Self::Math(n) => write!(f, "MATH{n}"),
            Self::Reference(n) => write!(f, "REF{n}"),
            Self::Digital(n) => write!(f, "D{n}"),
        }
    }
}

/// Input coupling of an analog channel.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Coupling {
    /// The whole signal.
    Dc,
    /// DC component blocked.
    Ac,
    /// Input disconnected; shows the 0 V line.
    Ground,
}

/// Input termination of an analog channel.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Impedance {
    /// 50 Ω.
    FiftyOhm,
    /// 1 MΩ.
    OneMegohm,
}

/// Analog bandwidth limit.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum BandwidthLimit {
    /// No limit: the instrument's full bandwidth.
    Full,
    /// Low-pass filter at this frequency in Hz, e.g. `20e6`. Drivers pick
    /// the instrument's filter at this frequency and fail with
    /// [`Error::InvalidArgument`](crate::Error::InvalidArgument) if there is none.
    Hz(f64),
}

/// Analog channel settings. See the [module docs](self) for `Option` semantics.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct ChannelConfig {
    /// Channel shown and acquired.
    pub enabled: Option<bool>,
    /// Vertical scale in V/div (at the probe tip, i.e. after attenuation).
    pub scale: Option<f64>,
    /// Vertical offset in V: the voltage shown at the centre line.
    pub offset: Option<f64>,
    /// Input coupling.
    pub coupling: Option<Coupling>,
    /// Input termination.
    pub impedance: Option<Impedance>,
    /// Bandwidth limit.
    pub bandwidth: Option<BandwidthLimit>,
    /// Probe attenuation as a ratio, `10.0` for a 10:1 probe. Setting it
    /// puts the channel into volts (see [`Self::current_sense`]).
    pub probe_attenuation: Option<f64>,
    /// Current measurement: the sensor's output in V per A, e.g. `0.05` for
    /// a 50 mΩ shunt on a 1:1 probe (`0.005` on a 10:1 probe). The channel
    /// then shows amperes: `scale` is in A/div, `offset` in A, and trigger
    /// levels and waveform values on it are in A. Getters report it when the
    /// channel is in amperes, and `probe_attenuation` when it is in volts.
    /// Drivers that cannot switch the unit fail with
    /// [`Error::Unsupported`](crate::Error::Unsupported). Not together with
    /// `probe_attenuation`.
    pub current_sense: Option<f64>,
}

impl ChannelConfig {
    /// All fields `None`: changes nothing.
    pub fn new() -> Self {
        Self::default()
    }
    /// Set [`Self::enabled`].
    pub fn enabled(mut self, on: bool) -> Self {
        self.enabled = Some(on);
        self
    }
    /// Set [`Self::scale`], in V/div.
    pub fn scale(mut self, volts_per_div: f64) -> Self {
        self.scale = Some(volts_per_div);
        self
    }
    /// Set [`Self::offset`], in V.
    pub fn offset(mut self, volts: f64) -> Self {
        self.offset = Some(volts);
        self
    }
    /// Set [`Self::coupling`].
    pub fn coupling(mut self, coupling: Coupling) -> Self {
        self.coupling = Some(coupling);
        self
    }
    /// Set [`Self::impedance`].
    pub fn impedance(mut self, impedance: Impedance) -> Self {
        self.impedance = Some(impedance);
        self
    }
    /// Set [`Self::bandwidth`].
    pub fn bandwidth(mut self, limit: BandwidthLimit) -> Self {
        self.bandwidth = Some(limit);
        self
    }
    /// Set [`Self::probe_attenuation`], e.g. `10.0` for 10:1.
    pub fn probe_attenuation(mut self, ratio: f64) -> Self {
        self.probe_attenuation = Some(ratio);
        self
    }
    /// Show the channel in amperes; `volts_per_amp` is the shunt resistance
    /// in Ω for a shunt on a 1:1 probe. See [`Self::current_sense`].
    pub fn current_sense(mut self, volts_per_amp: f64) -> Self {
        self.current_sense = Some(volts_per_amp);
        self
    }
}

/// Horizontal settings.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct TimebaseConfig {
    /// Horizontal scale in s/div.
    pub scale: Option<f64>,
    /// Time at the horizontal centre of the screen, relative to the trigger,
    /// in s. `0.0` puts the trigger in the middle; a positive value shows
    /// more of what happens after the trigger. Drivers convert this to the
    /// vendor's convention (trigger position in percent, delay, offset).
    pub delay: Option<f64>,
}

impl TimebaseConfig {
    /// All fields `None`: changes nothing.
    pub fn new() -> Self {
        Self::default()
    }
    /// Set [`Self::scale`], in s/div.
    pub fn scale(mut self, seconds_per_div: f64) -> Self {
        self.scale = Some(seconds_per_div);
        self
    }
    /// Set [`Self::delay`], in s.
    pub fn delay(mut self, seconds: f64) -> Self {
        self.delay = Some(seconds);
        self
    }
}

/// How samples are reduced into waveform points.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[non_exhaustive]
pub enum AcquisitionMode {
    /// Plain sampling (Rigol "Normal", Tek "Sample").
    Sample,
    /// Min/max per interval, catches narrow glitches.
    PeakDetect,
    /// Boxcar averaging within one acquisition, more vertical resolution.
    HighRes,
    /// Average over this many acquisitions.
    Average(u32),
}

/// Acquisition settings.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct AcquisitionConfig {
    /// How samples are reduced into waveform points.
    pub mode: Option<AcquisitionMode>,
    /// Record length in samples per channel. Instruments round to the next
    /// value they offer; read it back to see what was chosen.
    pub record_length: Option<u64>,
}

impl AcquisitionConfig {
    /// All fields `None`: changes nothing.
    pub fn new() -> Self {
        Self::default()
    }
    /// Set [`Self::mode`].
    pub fn mode(mut self, mode: AcquisitionMode) -> Self {
        self.mode = Some(mode);
        self
    }
    /// Set [`Self::record_length`], in samples.
    pub fn record_length(mut self, samples: u64) -> Self {
        self.record_length = Some(samples);
        self
    }
}

/// What a trigger event may come from.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[non_exhaustive]
pub enum TriggerSource {
    /// Analog channel `CH<n>`.
    Channel(u8),
    /// The external trigger input.
    External,
    /// AC mains.
    Line,
    /// Digital channel `D<n>` (edge and timing triggers only). Needs
    /// [`Feature::DigitalChannels`](crate::Feature::DigitalChannels).
    /// The trigger `level` is the channel's logic threshold: drivers either
    /// set that threshold or ignore `level`; getters report the threshold.
    Digital(u8),
}

/// Edge direction.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Slope {
    /// Low to high.
    Rising,
    /// High to low.
    Falling,
    /// Both directions.
    Either,
}

/// Filter in the trigger path.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum TriggerCoupling {
    /// No filter.
    Dc,
    /// DC component blocked.
    Ac,
    /// Low-pass: high frequencies rejected.
    HfReject,
    /// High-pass: low frequencies rejected.
    LfReject,
    /// Wider hysteresis, so noise does not trigger.
    NoiseReject,
}

/// Trigger when the signal crosses `level` in the direction of `slope`.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct EdgeTrigger {
    /// What the trigger watches.
    pub source: TriggerSource,
    /// Threshold in V (at the probe tip).
    pub level: f64,
    /// Edge direction.
    pub slope: Slope,
    /// Filter in the trigger path.
    /// `None`: leave as is when setting; not reported when getting.
    pub coupling: Option<TriggerCoupling>,
}

impl EdgeTrigger {
    /// Edge trigger with the coupling left as it is.
    pub fn new(source: TriggerSource, level: f64, slope: Slope) -> Self {
        Self {
            source,
            level,
            slope,
            coupling: None,
        }
    }
    /// Set [`Self::coupling`].
    pub fn coupling(mut self, coupling: TriggerCoupling) -> Self {
        self.coupling = Some(coupling);
        self
    }
}

/// Pulse polarity: a positive pulse goes up from the level and comes back.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Polarity {
    /// Up from the level, then back down.
    Positive,
    /// Down from the level, then back up.
    Negative,
    /// Either way.
    Either,
}

/// A condition on a duration `t`, in s. Bounds are exclusive.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum TimeCondition {
    /// `t < limit`
    LessThan(f64),
    /// `t > limit`
    GreaterThan(f64),
    /// `min < t < max`
    Within {
        /// Lower bound in s.
        min: f64,
        /// Upper bound in s.
        max: f64,
    },
    /// `t < min` or `t > max`
    Outside {
        /// Lower bound in s.
        min: f64,
        /// Upper bound in s.
        max: f64,
    },
}

/// Trigger on a pulse whose width meets a condition. The width is measured
/// at `level`.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct PulseWidthTrigger {
    /// What the trigger watches.
    pub source: TriggerSource,
    /// Threshold in V.
    pub level: f64,
    /// Which pulses count.
    pub polarity: Polarity,
    /// Condition on the pulse width.
    pub width: TimeCondition,
}

impl PulseWidthTrigger {
    /// Pulse width trigger from all its fields.
    pub fn new(
        source: TriggerSource,
        level: f64,
        polarity: Polarity,
        width: TimeCondition,
    ) -> Self {
        Self {
            source,
            level,
            polarity,
            width,
        }
    }
}

/// Trigger on a runt: a pulse that crosses one threshold but not the other
/// before crossing the first again.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct RuntTrigger {
    /// What the trigger watches.
    pub source: TriggerSource,
    /// Lower threshold in V.
    pub low: f64,
    /// Upper threshold in V.
    pub high: f64,
    /// Positive: crosses `low` upwards, misses `high`.
    pub polarity: Polarity,
    /// Width condition on the runt; `None` for any width.
    pub width: Option<TimeCondition>,
}

impl RuntTrigger {
    /// Runt trigger for runts of any width.
    pub fn new(source: TriggerSource, low: f64, high: f64, polarity: Polarity) -> Self {
        Self {
            source,
            low,
            high,
            polarity,
            width: None,
        }
    }
    /// Set [`Self::width`].
    pub fn width(mut self, width: TimeCondition) -> Self {
        self.width = Some(width);
        self
    }
}

/// Which state must last for a [`TimeoutTrigger`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum LevelState {
    /// Stays above the level.
    High,
    /// Stays below the level.
    Low,
    /// Does not cross the level at all.
    Either,
}

/// Trigger when the signal stays on one side of `level` for longer than
/// `time` (also called dropout or time-out trigger).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct TimeoutTrigger {
    /// What the trigger watches.
    pub source: TriggerSource,
    /// Threshold in V.
    pub level: f64,
    /// Which side of `level` the signal must stay on.
    pub state: LevelState,
    /// How long it must stay there, in s.
    pub time: f64,
}

impl TimeoutTrigger {
    /// Timeout trigger from all its fields.
    pub fn new(source: TriggerSource, level: f64, state: LevelState, time: f64) -> Self {
        Self {
            source,
            level,
            state,
            time,
        }
    }
}

/// When a [`WindowTrigger`] fires.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum WindowCondition {
    /// The signal enters the window between `low` and `high`.
    Enter,
    /// The signal leaves the window.
    Exit,
}

/// Trigger when the signal enters or leaves the band between two levels.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct WindowTrigger {
    /// What the trigger watches.
    pub source: TriggerSource,
    /// Lower level in V.
    pub low: f64,
    /// Upper level in V.
    pub high: f64,
    /// Fire on entering or on leaving.
    pub condition: WindowCondition,
}

impl WindowTrigger {
    /// Window trigger from all its fields.
    pub fn new(source: TriggerSource, low: f64, high: f64, condition: WindowCondition) -> Self {
        Self {
            source,
            low,
            high,
            condition,
        }
    }
}

/// Trigger on an edge whose transition time between `low` and `high`
/// meets a condition (rise/fall time, slew rate).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SlewRateTrigger {
    /// What the trigger watches.
    pub source: TriggerSource,
    /// Lower threshold in V.
    pub low: f64,
    /// Upper threshold in V.
    pub high: f64,
    /// Rising: `low` to `high`; falling: `high` to `low`.
    pub slope: Slope,
    /// Condition on the time from one threshold to the other.
    pub time: TimeCondition,
}

impl SlewRateTrigger {
    /// Slew rate trigger from all its fields.
    pub fn new(
        source: TriggerSource,
        low: f64,
        high: f64,
        slope: Slope,
        time: TimeCondition,
    ) -> Self {
        Self {
            source,
            low,
            high,
            slope,
            time,
        }
    }
}

/// Trigger condition. Every driver supports [`Self::Edge`]; for the others
/// see the matching [`Feature`](crate::Feature).
#[derive(Debug, Clone, Copy, PartialEq)]
#[non_exhaustive]
pub enum Trigger {
    /// Edge trigger, supported by every driver.
    Edge(EdgeTrigger),
    /// [`Feature::PulseWidthTrigger`](crate::Feature::PulseWidthTrigger)
    PulseWidth(PulseWidthTrigger),
    /// [`Feature::RuntTrigger`](crate::Feature::RuntTrigger)
    Runt(RuntTrigger),
    /// [`Feature::TimeoutTrigger`](crate::Feature::TimeoutTrigger)
    Timeout(TimeoutTrigger),
    /// [`Feature::WindowTrigger`](crate::Feature::WindowTrigger)
    Window(WindowTrigger),
    /// [`Feature::SlewRateTrigger`](crate::Feature::SlewRateTrigger)
    SlewRate(SlewRateTrigger),
}

impl Trigger {
    /// The source the trigger watches.
    pub fn source(&self) -> TriggerSource {
        match self {
            Self::Edge(t) => t.source,
            Self::PulseWidth(t) => t.source,
            Self::Runt(t) => t.source,
            Self::Timeout(t) => t.source,
            Self::Window(t) => t.source,
            Self::SlewRate(t) => t.source,
        }
    }
}

/// What the scope does when no trigger comes. Single-shot is run control,
/// see [`Oscilloscope::single`](crate::Oscilloscope::single).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum TriggerSweep {
    /// Acquire anyway after a timeout.
    Auto,
    /// Acquire only on a trigger.
    Normal,
}

/// Whether the scope is acquiring.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum RunState {
    /// Acquiring or armed and waiting for a trigger.
    Running,
    /// Stopped; the last acquisition is complete and can be read.
    Stopped,
}

/// Automatic measurements, computed by the instrument on one source.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
#[non_exhaustive]
pub enum Measurement {
    /// In Hz.
    Frequency,
    /// In s.
    Period,
    /// Maximum minus minimum.
    PeakToPeak,
    /// Top minus base.
    Amplitude,
    /// Highest value.
    Maximum,
    /// Lowest value.
    Minimum,
    /// The high level of a pulse, ignoring overshoot.
    Top,
    /// The low level of a pulse, ignoring undershoot.
    Base,
    /// Arithmetic mean.
    Mean,
    /// RMS, DC component included.
    Rms,
    /// 10 %–90 % unless the instrument is set otherwise.
    RiseTime,
    /// 90 %–10 % unless the instrument is set otherwise.
    FallTime,
    /// Width of a positive pulse in s, at the mid level.
    PositiveWidth,
    /// Width of a negative pulse in s, at the mid level.
    NegativeWidth,
    /// Positive width over period, in the unit the instrument reports.
    PositiveDutyCycle,
    /// Overshoot above top, in the unit the instrument reports.
    Overshoot,
    /// Undershoot below base, in the unit the instrument reports.
    Undershoot,
}

/// Image format of a screenshot.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ImageFormat {
    /// PNG.
    Png,
    /// BMP.
    Bmp,
    /// JPEG.
    Jpeg,
}

/// One captured waveform, scaled to physical units.
#[derive(Debug, Clone, PartialEq)]
pub struct Waveform {
    /// Where the waveform came from.
    pub source: Source,
    /// Time of the first sample relative to the trigger, in s.
    pub t0: f64,
    /// Time between samples, in s.
    pub dt: f64,
    /// Sample values in the source's vertical unit (V for channels).
    pub values: Vec<f64>,
}

impl Waveform {
    /// Number of samples.
    pub fn len(&self) -> usize {
        self.values.len()
    }

    /// Whether there are no samples.
    pub fn is_empty(&self) -> bool {
        self.values.is_empty()
    }

    /// Time of sample `i` relative to the trigger, in s.
    pub fn time(&self, i: usize) -> f64 {
        self.t0 + i as f64 * self.dt
    }

    /// Time axis, one entry per sample.
    pub fn times(&self) -> impl ExactSizeIterator<Item = f64> + '_ {
        (0..self.values.len()).map(|i| self.time(i))
    }

    /// `(time, value)` pairs.
    pub fn points(&self) -> impl ExactSizeIterator<Item = (f64, f64)> + '_ {
        self.values
            .iter()
            .enumerate()
            .map(|(i, v)| (self.time(i), *v))
    }

    /// Sample rate in Sa/s.
    pub fn sample_rate(&self) -> f64 {
        1.0 / self.dt
    }
}

/// Window function of an FFT.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[non_exhaustive]
pub enum FftWindow {
    /// No window: best frequency resolution, most leakage.
    Rectangular,
    /// Hann (Hanning).
    Hann,
    /// Hamming.
    Hamming,
    /// Blackman.
    Blackman,
    /// Blackman-Harris: low leakage.
    BlackmanHarris,
    /// Flat top: accurate amplitudes, poor frequency resolution.
    FlatTop,
}

/// Vertical unit of a spectrum.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[non_exhaustive]
pub enum SpectrumUnit {
    /// dB relative to 1 V RMS.
    Dbv,
    /// dB relative to 1 mW into the instrument's reference impedance
    /// (50 Ω unless set otherwise on the instrument).
    Dbm,
    /// V RMS.
    Linear,
}

/// FFT settings. `Option` fields: see the [module docs](self).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct FftConfig {
    /// The waveform to transform.
    pub source: Source,
    /// Window function.
    pub window: Option<FftWindow>,
    /// Vertical unit.
    pub unit: Option<SpectrumUnit>,
    /// Centre frequency in Hz.
    pub center: Option<f64>,
    /// Frequency span in Hz.
    pub span: Option<f64>,
}

impl FftConfig {
    /// FFT of `source` with everything else left as it is.
    pub fn new(source: Source) -> Self {
        Self {
            source,
            window: None,
            unit: None,
            center: None,
            span: None,
        }
    }
    /// Set [`Self::window`].
    pub fn window(mut self, window: FftWindow) -> Self {
        self.window = Some(window);
        self
    }
    /// Set [`Self::unit`].
    pub fn unit(mut self, unit: SpectrumUnit) -> Self {
        self.unit = Some(unit);
        self
    }
    /// Set [`Self::center`], in Hz.
    pub fn center(mut self, hz: f64) -> Self {
        self.center = Some(hz);
        self
    }
    /// Set [`Self::span`], in Hz.
    pub fn span(mut self, hz: f64) -> Self {
        self.span = Some(hz);
        self
    }
}

/// What a math channel computes.
#[derive(Debug, Clone, Copy, PartialEq)]
#[non_exhaustive]
pub enum MathFunction {
    /// Sum of two sources.
    Add(Source, Source),
    /// First minus second.
    Subtract(Source, Source),
    /// Product of two sources.
    Multiply(Source, Source),
    /// First divided by second.
    Divide(Source, Source),
    /// Spectrum of a source; read it with
    /// [`read_spectrum`](crate::Oscilloscope::read_spectrum).
    Fft(FftConfig),
}

/// Digital channel settings. `Option` fields: see the [module docs](self).
#[derive(Debug, Clone, Default, PartialEq)]
pub struct DigitalConfig {
    /// Channel shown and acquired.
    pub enabled: Option<bool>,
    /// Logic threshold in V. Most scopes share one threshold per group
    /// (pod) of channels; setting it changes the whole group.
    pub threshold: Option<f64>,
}

impl DigitalConfig {
    /// All fields `None`: changes nothing.
    pub fn new() -> Self {
        Self::default()
    }
    /// Set [`Self::enabled`].
    pub fn enabled(mut self, on: bool) -> Self {
        self.enabled = Some(on);
        self
    }
    /// Set [`Self::threshold`], in V.
    pub fn threshold(mut self, volts: f64) -> Self {
        self.threshold = Some(volts);
        self
    }
}

/// A spectrum read from an FFT math channel.
#[derive(Debug, Clone, PartialEq)]
pub struct Spectrum {
    /// The math channel, `Source::Math(n)`.
    pub source: Source,
    /// Frequency of the first bin in Hz.
    pub f0: f64,
    /// Bin spacing in Hz.
    pub df: f64,
    /// Unit of `values`.
    pub unit: SpectrumUnit,
    /// One value per bin.
    pub values: Vec<f64>,
}

impl Spectrum {
    /// Number of bins.
    pub fn len(&self) -> usize {
        self.values.len()
    }

    /// Whether there are no bins.
    pub fn is_empty(&self) -> bool {
        self.values.is_empty()
    }

    /// Frequency of bin `i` in Hz.
    pub fn frequency(&self, i: usize) -> f64 {
        self.f0 + i as f64 * self.df
    }

    /// `(frequency, value)` pairs.
    pub fn points(&self) -> impl ExactSizeIterator<Item = (f64, f64)> + '_ {
        self.values
            .iter()
            .enumerate()
            .map(|(i, v)| (self.frequency(i), *v))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn waveform_time_axis() {
        let w = Waveform {
            source: Source::Channel(1),
            t0: -1e-6,
            dt: 1e-9,
            values: vec![0.0; 3],
        };
        let t: Vec<f64> = w.times().collect();
        let expected = [-1e-6, -0.999e-6, -0.998e-6];
        assert_eq!(t.len(), 3);
        for (a, b) in t.iter().zip(expected) {
            assert!((a - b).abs() < 1e-15, "{a} != {b}");
        }
        assert!((w.sample_rate() - 1e9).abs() < 1e-3);
    }

    #[test]
    fn builders_set_only_what_is_given() {
        let c = ChannelConfig::new().scale(0.5).coupling(Coupling::Dc);
        assert_eq!(c.scale, Some(0.5));
        assert_eq!(c.offset, None);
        assert_eq!(Source::Math(2).to_string(), "MATH2");
    }
}
