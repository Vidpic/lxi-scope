use std::time::Duration;

use async_trait::async_trait;
use lxi_transport::{Identity, Resource, ScpiTransport};

use crate::{
    AcquisitionConfig, ChannelConfig, DigitalConfig, Error, Family, Feature, Features, ImageFormat,
    MathFunction, Measurement, Protocol, Result, RunState, Source, Spectrum, TimebaseConfig,
    Trigger, TriggerSweep, Waveform,
};

/// What is known about a connected instrument.
#[derive(Debug, Clone)]
pub struct ScopeInfo {
    /// The instrument's `*IDN?` response.
    pub identity: Identity,
    /// Detected from `identity` or forced by the caller; selects the driver.
    pub family: Family,
    /// The LAN protocol of the open connection.
    pub protocol: Protocol,
    /// The resource the connection was opened to.
    pub resource: Resource,
    /// Number of analog channels: guessed from the model number, set by the
    /// caller, or asked from the instrument by the driver. `None` if unknown;
    /// channel numbers are then not checked before sending.
    pub analog_channels: Option<u8>,
}

impl ScopeInfo {
    /// Fail with [`Error::InvalidArgument`] unless `channel` exists.
    pub fn check_channel(&self, channel: u8) -> Result<()> {
        let max = self.analog_channels.unwrap_or(u8::MAX);
        if channel == 0 || channel > max {
            return Err(Error::InvalidArgument(format!(
                "channel {channel} does not exist on {} (1..={max})",
                self.identity.model
            )));
        }
        Ok(())
    }

    /// Fail with [`Error::Unsupported`] if `c` asks for a current channel,
    /// for drivers that cannot switch the unit.
    pub fn reject_current_sense(&self, c: &crate::ChannelConfig) -> Result<()> {
        match c.current_sense {
            Some(_) => Err(self.unsupported("current channels (probe unit A)")),
            None => Ok(()),
        }
    }

    /// For drivers that switch a channel to amperes: refuse unless the
    /// detected probe is 1:1. The manual factor would replace the detected
    /// probe's division, so every current would be off by its ratio. In
    /// volts the instrument applies the probe itself.
    pub fn require_one_to_one(&self, ch: u8, detected_attenuation: f64) -> Result<()> {
        if (detected_attenuation - 1.0).abs() > 1e-6 {
            return Err(Error::InvalidArgument(format!(
                "CH{ch} has a {detected_attenuation}:1 probe detected; current channels \
                 (probe unit A) only with a 1:1 connection"
            )));
        }
        Ok(())
    }

    /// For drivers that switch a channel to amperes: the unit the
    /// instrument reports after setting `A`.
    pub fn require_unit_a(&self, ch: u8, unit: &str) -> Result<()> {
        if !unit.trim().trim_matches('"').eq_ignore_ascii_case("A") {
            return Err(Error::InvalidArgument(format!(
                "CH{ch} did not switch to unit A (reports {unit}); a detected probe may lock it"
            )));
        }
        Ok(())
    }

    /// The [`Error::Unsupported`] for `feature` on this instrument.
    pub fn unsupported(&self, feature: &'static str) -> Error {
        Error::Unsupported {
            family: self.family,
            feature,
        }
    }
}

/// Vendor-neutral oscilloscope control.
///
/// One implementation per SCPI dialect; [`Scope`](crate::Scope) holds one as
/// `Box<dyn Oscilloscope>`. Methods without a default implementation are the
/// core every driver must provide. The others default to
/// [`Error::Unsupported`] (or a generic implementation) so drivers can add
/// them one at a time.
///
/// Channel numbers are 1-based. Values are SI units (see [`crate::types`]).
/// [`Self::features`] tells which optional methods work on the connected
/// model; see [`crate::features`].
#[async_trait]
pub trait Oscilloscope: Send {
    /// What is known about the connected instrument.
    fn info(&self) -> &ScopeInfo;

    /// The optional capabilities this driver supports on this instrument.
    /// The default, for drivers that do not say, is none.
    fn features(&self) -> Features {
        Features::EMPTY
    }

    /// Shorthand for `self.features().contains(feature)`.
    fn supports(&self, feature: Feature) -> bool {
        self.features().contains(feature)
    }

    /// Raw SCPI access for anything not wrapped here. Bring
    /// [`ScpiExt`](crate::ScpiExt) into scope for typed queries, blocks and
    /// error-queue checks.
    fn scpi(&mut self) -> &mut dyn ScpiTransport;

    // ---- Run control ----------------------------------------------------

    /// Acquire continuously.
    async fn run(&mut self) -> Result<()>;

    /// Stop acquiring; the last acquisition stays in memory.
    async fn stop(&mut self) -> Result<()>;

    /// Arm for one acquisition, then stop. Returns as soon as the scope is
    /// armed; see [`Self::wait_for_acquisition`].
    async fn single(&mut self) -> Result<()>;

    /// Whether the scope is acquiring or stopped.
    async fn run_state(&mut self) -> Result<RunState>;

    /// Trigger now, whatever the trigger condition.
    async fn force_trigger(&mut self) -> Result<()> {
        Err(self.info().unsupported("force trigger"))
    }

    /// Wait until a [`Self::single`] acquisition is armed: the scope has
    /// filled the pre-trigger part of the record and takes the next
    /// trigger. Returns at once if it has already triggered.
    ///
    /// Arming is not instant: an RTM3002 needs the pre-trigger time on
    /// screen plus about 80 ms. A trigger event before that is lost, so
    /// start the stimulus only after this returns. Fails with
    /// [`Error::AcquisitionTimeout`] if the scope is not armed in time.
    ///
    /// The default fails with [`Error::Unsupported`]; callers must then
    /// allow for the arming time themselves.
    async fn wait_armed(&mut self, timeout: Duration) -> Result<()> {
        let _ = timeout;
        Err(self.info().unsupported("waiting until armed"))
    }

    /// Wait until a [`Self::single`] acquisition is complete.
    ///
    /// The default polls [`Self::run_state`] every 20 ms. Drivers with a
    /// better mechanism (`*OPC?` that waits for the acquisition, a status
    /// register bit) override it.
    async fn wait_for_acquisition(&mut self, timeout: Duration) -> Result<()> {
        let deadline = tokio::time::Instant::now() + timeout;
        loop {
            if self.run_state().await? == RunState::Stopped {
                return Ok(());
            }
            if tokio::time::Instant::now() >= deadline {
                return Err(Error::AcquisitionTimeout(timeout));
            }
            tokio::time::sleep(Duration::from_millis(20)).await;
        }
    }

    // ---- Vertical -------------------------------------------------------

    /// Apply the `Some` fields of `config` to analog channel `channel`.
    async fn configure_channel(&mut self, channel: u8, config: &ChannelConfig) -> Result<()>;

    /// Read back the settings of analog channel `channel`.
    async fn channel(&mut self, channel: u8) -> Result<ChannelConfig>;

    // ---- Horizontal and acquisition --------------------------------------

    /// Apply the `Some` fields of `config` to the timebase.
    async fn configure_timebase(&mut self, config: &TimebaseConfig) -> Result<()>;

    /// Read back the timebase settings.
    async fn timebase(&mut self) -> Result<TimebaseConfig>;

    /// Apply the `Some` fields of `config` to the acquisition settings.
    async fn configure_acquisition(&mut self, config: &AcquisitionConfig) -> Result<()> {
        let _ = config;
        Err(self.info().unsupported("acquisition settings"))
    }

    /// Read back the acquisition settings.
    async fn acquisition(&mut self) -> Result<AcquisitionConfig> {
        Err(self.info().unsupported("acquisition settings"))
    }

    /// Current sample rate in Sa/s.
    async fn sample_rate(&mut self) -> Result<f64> {
        Err(self.info().unsupported("sample rate query"))
    }

    // ---- Trigger --------------------------------------------------------

    /// Set the trigger condition. Trigger types other than
    /// [`Trigger::Edge`] need their [`Feature`] and fail with
    /// [`Error::Unsupported`] without it.
    async fn set_trigger(&mut self, trigger: &Trigger) -> Result<()>;

    /// Read back the trigger condition. Fails with [`Error::Unsupported`]
    /// if the instrument is set to a trigger type this API cannot express.
    async fn trigger(&mut self) -> Result<Trigger>;

    /// Set what the scope does when no trigger comes.
    async fn set_trigger_sweep(&mut self, sweep: TriggerSweep) -> Result<()>;

    /// Read back the trigger sweep mode.
    async fn trigger_sweep(&mut self) -> Result<TriggerSweep>;

    /// Trigger holdoff time in s; `None` switches holdoff off. Instruments
    /// without an off state (Rigol, Tektronix) set their minimum instead,
    /// and [`Self::trigger_holdoff`] reports that minimum as `None`.
    /// Needs [`Feature::TriggerHoldoff`].
    async fn set_trigger_holdoff(&mut self, holdoff: Option<f64>) -> Result<()> {
        let _ = holdoff;
        Err(self.info().unsupported("trigger holdoff"))
    }

    /// Trigger holdoff time in s, `None` if off.
    async fn trigger_holdoff(&mut self) -> Result<Option<f64>> {
        Err(self.info().unsupported("trigger holdoff"))
    }

    // ---- Math -----------------------------------------------------------

    /// Define math channel `math` (1-based) and show it, or switch it off
    /// with `None`. Needs [`Feature::Math`] for arithmetic, [`Feature::Fft`]
    /// for [`MathFunction::Fft`].
    async fn set_math(&mut self, math: u8, function: Option<&MathFunction>) -> Result<()> {
        let _ = (math, function);
        Err(self.info().unsupported("math channels"))
    }

    /// What math channel `math` computes, `None` if it is off.
    async fn math(&mut self, math: u8) -> Result<Option<MathFunction>> {
        let _ = math;
        Err(self.info().unsupported("math channels"))
    }

    /// Read the spectrum of an FFT math channel. Needs [`Feature::Fft`].
    async fn read_spectrum(&mut self, math: u8) -> Result<Spectrum> {
        let _ = math;
        Err(self.info().unsupported("FFT"))
    }

    // ---- Digital channels -----------------------------------------------

    /// Apply the `Some` fields of `config` to digital channel `D<channel>`.
    /// Needs [`Feature::DigitalChannels`].
    async fn configure_digital(&mut self, channel: u8, config: &DigitalConfig) -> Result<()> {
        let _ = (channel, config);
        Err(self.info().unsupported("digital channels"))
    }

    /// Read back the settings of digital channel `D<channel>`.
    async fn digital(&mut self, channel: u8) -> Result<DigitalConfig> {
        let _ = channel;
        Err(self.info().unsupported("digital channels"))
    }

    // ---- Data -----------------------------------------------------------

    /// Read the complete record of `source` from the last acquisition,
    /// scaled to physical units. Stop the scope first (or use
    /// [`Self::single`]) so the record does not change while it is read.
    async fn read_waveform(&mut self, source: Source) -> Result<Waveform>;

    /// One automatic measurement on `source` over the last acquisition.
    async fn measure(&mut self, source: Source, measurement: Measurement) -> Result<f64> {
        let _ = (source, measurement);
        Err(self.info().unsupported("measurements"))
    }

    /// Screenshot of the display.
    async fn screenshot(&mut self, format: ImageFormat) -> Result<Vec<u8>> {
        let _ = format;
        Err(self.info().unsupported("screenshots"))
    }

    // ---- Segmented memory -----------------------------------------------

    /// Record `Some(n)` acquisitions per run into separate segments, or
    /// switch segmented acquisition off with `None`. Needs
    /// [`Feature::Segmented`].
    async fn configure_segments(&mut self, segments: Option<u32>) -> Result<()> {
        let _ = segments;
        Err(self.info().unsupported("segmented memory"))
    }

    /// Number of segments, `None` if segmented acquisition is off.
    async fn segments(&mut self) -> Result<Option<u32>> {
        Err(self.info().unsupported("segmented memory"))
    }

    /// Read segment `index` of `source`: 1 is the first acquired, counting
    /// up in acquisition order. `t0` is relative to that segment's trigger.
    async fn read_segment(&mut self, source: Source, index: u32) -> Result<Waveform> {
        let _ = (source, index);
        Err(self.info().unsupported("segmented memory"))
    }

    // ---- Setups and references ------------------------------------------

    /// Save the complete instrument setup into slot `slot` on the
    /// instrument. Slot numbering is the instrument's. Needs
    /// [`Feature::SetupSlots`].
    async fn save_setup(&mut self, slot: u8) -> Result<()> {
        let _ = slot;
        Err(self.info().unsupported("setup slots"))
    }

    /// Load the setup from slot `slot`.
    async fn recall_setup(&mut self, slot: u8) -> Result<()> {
        let _ = slot;
        Err(self.info().unsupported("setup slots"))
    }

    /// The complete instrument setup as bytes, in the instrument's own
    /// format, to restore later with [`Self::restore_setup`] on the same
    /// family. Needs [`Feature::SetupTransfer`].
    async fn setup(&mut self) -> Result<Vec<u8>> {
        Err(self.info().unsupported("setup transfer"))
    }

    /// Load a setup read with [`Self::setup`].
    async fn restore_setup(&mut self, setup: &[u8]) -> Result<()> {
        let _ = setup;
        Err(self.info().unsupported("setup transfer"))
    }

    /// Copy the current waveform of `source` into reference `reference`
    /// (1-based) and read it back with
    /// `read_waveform(Source::Reference(n))`. Needs [`Feature::References`].
    async fn save_reference(&mut self, source: Source, reference: u8) -> Result<()> {
        let _ = (source, reference);
        Err(self.info().unsupported("reference waveforms"))
    }

    /// Show or hide reference `reference`.
    async fn show_reference(&mut self, reference: u8, on: bool) -> Result<()> {
        let _ = (reference, on);
        Err(self.info().unsupported("reference waveforms"))
    }

    // ---- Housekeeping ---------------------------------------------------

    /// `*RST`, then wait until the reset is done.
    async fn reset(&mut self) -> Result<()> {
        self.scpi().write("*RST").await?;
        self.scpi().query("*OPC?").await?;
        Ok(())
    }
}
