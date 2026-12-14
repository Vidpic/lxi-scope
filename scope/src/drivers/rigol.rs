//! Rigol dialect: DS1000Z, DS2000A, DHO800/900, DHO1000, DHO4000,
//! DHO5000/MHO5000, MSO5000, DS7000, MSO8000, DS8000-R, DS70000.
//!
//! All eleven families share one command tree (`:CHANnel<n>`, `:TIMebase`,
//! `:TRIGger:EDGE`, `:WAVeform`, `:ACQuire`, `:MEASure`, `:DISPlay:DATA?`),
//! so this is one driver that branches on the family where values differ.
//! Commands from the programming guides of each series (DS1000Z, MSO/DS2000A,
//! DHO800/DHO900, DHO1000/DHO4000, MHO/DHO5000, MSO5000, MSO/DS7000,
//! MSO8000 and MSO8000A, DS8000-R, DS70000).
//!
//! Facts the conversions rely on:
//! - `:CHANnel<n>:OFFSet` is added to the signal: every guide gives the
//!   trigger level range as `-5 × scale − OFFSet … 5 × scale − OFFSet`, and
//!   in NORMal mode `YORigin = VerticalOffset / YINCrement`. So the voltage
//!   at the centre line is `−OFFSet`; the driver negates it both ways.
//! - `:TIMebase:MAIN:OFFSet` is the time at the screen centre relative to the
//!   trigger, positive = after the trigger (RUN range: the negative limit is
//!   set by the memory/screen, the positive one goes up to 1 s and more).
//!   That is [`TimebaseConfig::delay`] unchanged. `:TIMebase:HREFerence`
//!   (DHO, MSO8000, DS70000) only sets the point the display expands around
//!   when the scale changes.
//! - `:WAVeform:PREamble?` returns `format,type,points,count,xinc,xorigin,
//!   xref,yinc,yorigin,yref`; a sample is `(raw − YORigin − YREFerence) ×
//!   YINCrement` volts (same formula in every guide), its time
//!   `XORigin + (i − XREFerence) × XINCrement` (XREFerence is documented as
//!   0).
//! - `:WAVeform:MODE RAW` reads the whole memory but only while stopped;
//!   MATH sources only allow NORMal (screen data).
//! - Memory is read in batches with `:WAVeform:STARt`/`:STOP` (1-based,
//!   inclusive). The DS1000Z and DS2000A guides limit one `:WAV:DATA?` to
//!   250 000 points in BYTE and 125 000 in WORD format; the other guides
//!   give no limit, so the same batch size is used for all.
//! - The 8-bit families document WORD as "lower 8 bits valid", so they are
//!   read as BYTE. The 12-bit DHO families are read as WORD; the guides do
//!   not give the byte order, little-endian is assumed (see
//!   [`WORD_LITTLE_ENDIAN`]).
//! - `:TRIGger:STATus?` answers `TD`, `WAIT`, `RUN`, `AUTO` or `STOP`;
//!   `:SINGle` is the same as `:TRIGger:SWEep SINGle` and the scope stops
//!   after one trigger. See [`Rigol::run_state`] for the window right after
//!   `:SINGle`.
//! - The error queue is `:SYSTem:ERRor[:NEXT]?`, answer `<code>,"<text>"`,
//!   so the generic `SYST:ERR?` check applies.
//! - Measurements report an invalid result as 9.9E37.
//!
//! Optional parts, per family in [`features`]:
//! - Trigger types share `:TRIGger:<type>:SOURce/…:ALEVel/…:BLEVel`
//!   (ALEVel = upper, BLEVel = lower level). Width/time conditions come in
//!   three styles, see [`When`]. The pulse and slope polarity is part of
//!   `:WHEN` on DS1000Z/DS2000A and a separate `:POLarity` on the DHO
//!   families, MSO8000 (pulse only) and DS70000; the MSO5000, DS7000 and
//!   DS8000-R guides document no polarity for either, MSO8000 none for the
//!   slope trigger, so those triggers are left out there. DS1000Z/DS2000A
//!   have no timeout level command, so no timeout trigger there.
//! - Holdoff has no off state; `None` sets the family's minimum.
//! - Math: DS2000A `:CALCulate:<op>`, DS1000Z one `:MATH`, the others
//!   `:MATH<n>`. The FFT span is `:FFT:FREQuency:STARt/END` (center ± span/2);
//!   DS1000Z/DS2000A only offer discrete Hz/div steps tied to the sample
//!   rate, so no span there. A spectrum is the math channel's `:WAV` data
//!   with the preamble's X axis in Hz.
//! - Digital: `:LA:POD<n>:THReshold` per 8 channels (DHO5000/MHO: per 4).
//!   With a digital `:WAV:SOURce`, RAW data has one bit per channel of the
//!   8-channel group (bit `n mod 8`), NORMal data one status byte per
//!   point; the DS2000A reads `LA` as 16-bit words, bit `n`.
//! - Segments are the waveform recorder (`:FUNCtion:WRECord`, `:RECord` or
//!   `:RECord:WRECord`). Frames count from 1 in recording order, so segment
//!   `i` is frame `i`; it is selected for playback, then read with `:WAV`.
//! - Setups: `*SAV`/`*RCL` registers 0..=49; `:SYSTem:SETup?` is ASCII in a
//!   block except on DS1000Z/DS2000A (binary, which the text-only transport
//!   cannot send back).
//! - No reference waveforms: no family can read a reference with `:WAV`,
//!   the DHO/DS70000 guides have no reference display command, the others
//!   only one switch for all references.
//!
//! Not verified on hardware yet.

use std::time::Duration;

use async_trait::async_trait;
use lxi_transport::{ScpiExt, ScpiTransport};
use tokio::time::Instant;

use crate::{
    AcquisitionConfig, AcquisitionMode, BandwidthLimit, ChannelConfig, Coupling, DigitalConfig,
    EdgeTrigger, Error, Family, Feature, Features, FftConfig, FftWindow, ImageFormat, Impedance,
    LevelState, MathFunction, Measurement, Oscilloscope, Polarity, PulseWidthTrigger, Result,
    RunState, RuntTrigger, ScopeInfo, SlewRateTrigger, Slope, Source, Spectrum, SpectrumUnit,
    TimeCondition, TimebaseConfig, TimeoutTrigger, Trigger, TriggerCoupling, TriggerSource,
    TriggerSweep, Waveform, WindowCondition, WindowTrigger,
};

/// Poll interval while waiting for an acquisition.
const POLL: Duration = Duration::from_millis(20);
/// After `:SINGle`, how long a `STOP` from `:TRIGger:STATus?` is taken for
/// the state before the command, unless an armed state was seen meanwhile.
const SINGLE_GRACE: Duration = Duration::from_millis(500);
/// Largest batch of one `:WAV:DATA?`, in bytes (DS1000Z/DS2000A guides:
/// 250 000 points in BYTE, 125 000 in WORD).
const MAX_BATCH_BYTES: usize = 250_000;
/// Byte order of WORD waveform data. Not documented in any guide.
const WORD_LITTLE_ENDIAN: bool = true;
/// The instrument reports an invalid measurement as 9.9E37.
const SCPI_NAN: f64 = 9.9e37;

pub(crate) struct Rigol<T> {
    t: T,
    info: ScopeInfo,
    /// `:SINGle` was sent at this time and completion not yet seen.
    single_armed: Option<Instant>,
    /// Since `:SINGle`, `:TRIG:STAT?` reported something other than STOP.
    single_seen_active: bool,
    /// Sweep before `:SINGle` switched it to SINGle; restored by `run`.
    sweep_before_single: Option<TriggerSweep>,
}

impl<T: ScpiTransport> Rigol<T> {
    pub(crate) fn new(t: T, info: ScopeInfo) -> Self {
        Self {
            t,
            info,
            single_armed: None,
            single_seen_active: false,
            sweep_before_single: None,
        }
    }

    async fn w(&mut self, cmd: &str) -> Result<()> {
        Ok(self.t.write(cmd).await?)
    }

    async fn q(&mut self, cmd: &str) -> Result<String> {
        Ok(self.t.query(cmd).await?.trim().to_ascii_uppercase())
    }

    async fn f(&mut self, cmd: &str) -> Result<f64> {
        Ok(self.t.query_f64(cmd).await?)
    }

    /// Surface commands the instrument rejected.
    async fn check(&mut self) -> Result<()> {
        Ok(self.t.check_errors().await?)
    }

    fn parse_err(what: &str, got: &str) -> Error {
        Error::Transport(lxi_transport::Error::Parse(format!(
            "{what}: unexpected '{got}'"
        )))
    }

    /// DS1000Z/DS2000A: older FFT command set, plain Blackman window.
    fn legacy_fft(&self) -> bool {
        matches!(self.family(), Family::Ds1000z | Family::Ds2000a)
    }

    fn family(&self) -> Family {
        self.info.family
    }

    /// Numeric part of the model, e.g. `1104` for DS1104Z.
    fn model_digits(&self) -> String {
        let m = self.info.identity.model.to_ascii_uppercase();
        m.chars()
            .skip_while(|c| !c.is_ascii_digit())
            .take_while(char::is_ascii_digit)
            .collect()
    }

    fn is_dho(&self) -> bool {
        matches!(
            self.family(),
            Family::Dho800 | Family::Dho1000 | Family::Dho4000 | Family::Dho5000
        )
    }

    /// 12-bit families: waveform data as WORD.
    fn word_data(&self) -> bool {
        self.is_dho()
    }

    /// DS1000Z and DS2000A have one math channel, `MATH`; the others
    /// `MATH1..4`.
    fn single_math(&self) -> bool {
        matches!(self.family(), Family::Ds1000z | Family::Ds2000a)
    }

    fn math_node(&self, n: u8) -> Result<String> {
        match n {
            1 if self.single_math() => Ok("MATH".into()),
            1..=4 if !self.single_math() => Ok(format!("MATH{n}")),
            _ => Err(Error::InvalidArgument(format!(
                "MATH{n} does not exist on {}",
                self.family()
            ))),
        }
    }

    /// Source in `:WAV:SOUR` and `:MEAS:ITEM`, and whether RAW mode
    /// (whole memory) is allowed for it.
    fn source_node(&self, source: Source) -> Result<(String, bool)> {
        match source {
            Source::Channel(n) => {
                self.info.check_channel(n)?;
                Ok((format!("CHAN{n}"), true))
            }
            Source::Math(n) => Ok((self.math_node(n)?, false)),
            // No `:WAV:SOURce REF<n>` in any guide; digital channels are
            // read separately (`read_waveform`).
            other => Err(Error::InvalidArgument(format!(
                "{other} cannot be read or measured here on {}",
                self.family()
            ))),
        }
    }

    /// Probe ratios: (smallest, largest, any real value in between). The
    /// discrete ones are the 1-2-5 series.
    fn probe_range(&self) -> (f64, f64, bool) {
        match self.family() {
            Family::Ds1000z | Family::Ds2000a => (0.01, 1000.0, false),
            Family::Ds7000 => (0.01, 50_000.0, false),
            Family::Dho800 | Family::Dho1000 | Family::Dho4000 | Family::Ds70000 => {
                (0.001, 50_000.0, false)
            }
            Family::Dho5000 => (0.001, 50_000.0, true),
            _ => (0.0001, 50_000.0, false), // MSO5000, MSO8000, DS8000-R
        }
    }

    fn check_probe(&self, ratio: f64) -> Result<()> {
        let (min, max, real) = self.probe_range();
        let in_range = ratio >= min * (1.0 - 1e-9) && ratio <= max * (1.0 + 1e-9);
        if in_range && (real || is_125(ratio)) {
            return Ok(());
        }
        let kind = if real { "any value" } else { "1-2-5 steps" };
        Err(Error::InvalidArgument(format!(
            "probe ratio {ratio}: {} takes {kind} from {min} to {max}",
            self.family()
        )))
    }

    /// Families with `:CHANnel<n>:IMPedance` and a 50 Ω input.
    fn has_fifty_ohm(&self) -> bool {
        !matches!(
            self.family(),
            Family::Ds1000z | Family::Dho800 | Family::Dho1000 | Family::Mso5000
        )
    }

    /// Bandwidth filters as (Hz, `:CHAN:BWL` value). Model-dependent lists
    /// follow the guides; for models a guide does not list, all values of
    /// the family are offered and the instrument has the last word.
    /// `impedance` narrows the list where the guide makes it depend on it.
    fn bandwidth_filters(&self, impedance: Option<Impedance>) -> Vec<(f64, &'static str)> {
        const B20: (f64, &str) = (20e6, "20M");
        const B100: (f64, &str) = (100e6, "100M");
        const B200: (f64, &str) = (200e6, "200M");
        const B250: (f64, &str) = (250e6, "250M");
        const B500: (f64, &str) = (500e6, "500M");
        const B1G: (f64, &str) = (1e9, "1G");
        const B2G: (f64, &str) = (2e9, "2G");
        let digits = self.model_digits();
        let fifty = impedance == Some(Impedance::FiftyOhm);
        let one_meg = impedance == Some(Impedance::OneMegohm);
        match self.family() {
            Family::Ds1000z | Family::Dho800 | Family::Dho1000 => vec![B20],
            // "For 100MHz and 70MHz oscilloscopes, the bandwidth limit can only be 20MHz."
            Family::Ds2000a if matches!(digits.get(1..3), Some("07" | "10")) => vec![B20],
            Family::Ds2000a => vec![B20, B100],
            Family::Dho4000 | Family::Dho5000 => vec![B20, B250],
            Family::Mso5000 => match digits.as_str() {
                "5354" => vec![B20, B100, B200],
                "5204" => vec![B20, B100],
                "5072" | "5074" | "5102" | "5104" => vec![B20],
                _ => vec![B20, B100, B200],
            },
            Family::Ds7000 => match digits.as_str() {
                "7014" | "7024" => vec![B20],
                _ => vec![B20, B250],
            },
            Family::Mso8000 if fifty => vec![B20],
            Family::Mso8000 => vec![B20, B250],
            Family::Ds8000r if digits == "8034" => vec![B20, B250],
            Family::Ds8000r => vec![B20, B250, B500],
            Family::Ds70000 if one_meg => vec![B20, B250],
            Family::Ds70000 => vec![B20, B250, B1G, B2G],
            _ => vec![B20],
        }
    }

    /// `:TRIG:EDGE:SOUR` names of the external input and AC line, if any.
    fn ext_line_names(&self) -> (Option<&'static str>, Option<&'static str>) {
        match self.family() {
            Family::Ds1000z => (None, Some("AC")),
            Family::Mso5000 => (None, Some("ACL")),
            // "EXT is only available for DHO812 and DHO802."
            Family::Dho800 => {
                let d = self.model_digits();
                (matches!(d.as_str(), "812" | "802").then_some("EXT"), None)
            }
            _ => (Some("EXT"), Some("ACL")),
        }
    }

    /// Memory depths `:ACQ:MDEP` accepts. DS1000Z and DS2000A: union over
    /// the channel/interleave combinations, including the options.
    fn memory_depths(&self) -> &'static [u64] {
        const K: u64 = 1_000;
        const M: u64 = 1_000_000;
        match self.family() {
            Family::Ds1000z => &[
                3 * K,
                6 * K,
                12 * K,
                30 * K,
                60 * K,
                120 * K,
                300 * K,
                600 * K,
                1_200 * K,
                3 * M,
                6 * M,
                12 * M,
                24 * M,
            ],
            Family::Ds2000a => &[
                7 * K,
                14 * K,
                70 * K,
                140 * K,
                700 * K,
                1_400 * K,
                7 * M,
                14 * M,
                28 * M,
                56 * M,
            ],
            Family::Dho800 => &[K, 10 * K, 100 * K, M, 5 * M, 10 * M, 25 * M, 50 * M],
            Family::Dho1000 | Family::Dho4000 | Family::Dho5000 => &[
                K,
                10 * K,
                100 * K,
                M,
                10 * M,
                25 * M,
                50 * M,
                100 * M,
                125 * M,
                200 * M,
                250 * M,
                500 * M,
            ],
            Family::Mso5000 => &[
                K,
                10 * K,
                100 * K,
                M,
                10 * M,
                25 * M,
                50 * M,
                100 * M,
                200 * M,
            ],
            Family::Ds70000 => &[
                K,
                10 * K,
                100 * K,
                M,
                10 * M,
                100 * M,
                200 * M,
                500 * M,
                1_000 * M,
                2_000 * M,
            ],
            // DS7000, MSO8000, DS8000-R
            _ => &[
                K,
                10 * K,
                100 * K,
                M,
                10 * M,
                25 * M,
                50 * M,
                100 * M,
                125 * M,
                250 * M,
                500 * M,
            ],
        }
    }

    /// Largest `:ACQ:AVER` count, a power of two.
    fn max_average(&self) -> u32 {
        match self.family() {
            Family::Ds1000z => 1 << 10,
            Family::Ds2000a => 1 << 13,
            _ => 1 << 16,
        }
    }

    /// Sends the preamble-scaled batches of the current `:WAV` source.
    async fn read_batches(&mut self, points: usize, word: bool) -> Result<Vec<u16>> {
        let width = if word { 2 } else { 1 };
        let batch = MAX_BATCH_BYTES / width;
        let mut raw = Vec::with_capacity(points);
        let mut start = 1;
        while start <= points {
            let stop = (start + batch - 1).min(points);
            self.w(&format!(":WAV:STAR {start}")).await?;
            self.w(&format!(":WAV:STOP {stop}")).await?;
            let block = self.t.query_block(":WAV:DATA?").await?;
            let expected = (stop - start + 1) * width;
            if block.len() != expected {
                return Err(Error::Transport(lxi_transport::Error::Parse(format!(
                    ":WAV:DATA? for points {start}..={stop} returned {} bytes, expected {expected}",
                    block.len()
                ))));
            }
            if word {
                raw.extend(block.as_chunks::<2>().0.iter().map(|b| {
                    if WORD_LITTLE_ENDIAN {
                        u16::from_le_bytes([b[0], b[1]])
                    } else {
                        u16::from_be_bytes([b[0], b[1]])
                    }
                }));
            } else {
                raw.extend(block.iter().map(|&b| b as u16));
            }
            start = stop + 1;
        }
        Ok(raw)
    }

    /// Selects `node` for `:WAV:DATA?`, reads the preamble and the samples.
    async fn read_raw(
        &mut self,
        node: &str,
        raw: bool,
        word: bool,
    ) -> Result<(Preamble, Vec<u16>)> {
        self.w(&format!(":WAV:SOUR {node}")).await?;
        self.w(if raw {
            ":WAV:MODE RAW"
        } else {
            ":WAV:MODE NORM"
        })
        .await?;
        self.w(if word {
            ":WAV:FORM WORD"
        } else {
            ":WAV:FORM BYTE"
        })
        .await?;
        let pre = self.q(":WAV:PRE?").await?;
        let p: Vec<f64> = pre
            .split(',')
            .filter_map(|v| v.trim().parse().ok())
            .collect();
        let [
            format,
            _type,
            points,
            _count,
            xinc,
            xorig,
            xref,
            yinc,
            yorig,
            yref,
        ] = p[..]
        else {
            return Err(Self::parse_err(":WAV:PRE?", &pre));
        };
        if format != if word { 1.0 } else { 0.0 } {
            return Err(Self::parse_err(":WAV:PRE? format", &pre));
        }
        let p = Preamble {
            x0: xorig - xref * xinc,
            dx: xinc,
            yinc,
            yorig,
            yref,
        };
        let samples = self.read_batches(points.round() as usize, word).await?;
        Ok((p, samples))
    }

    /// Fail with [`Error::Unsupported`] unless `feature` is listed for the
    /// family.
    fn require(&self, feature: Feature) -> Result<()> {
        if features(self.family()).contains(feature) {
            Ok(())
        } else {
            Err(self.info.unsupported(feature.name()))
        }
    }

    // ---- Trigger helpers --------------------------------------------------

    /// Shortest holdoff, which stands for "off" (`:TRIGger:HOLDoff` range:
    /// DS1000Z l.7404, DS2000A l.14270, DS7000 l.8167; 8 ns elsewhere).
    fn min_holdoff(&self) -> f64 {
        match self.family() {
            Family::Ds1000z | Family::Ds7000 => 16e-9,
            Family::Ds2000a => 100e-9,
            _ => 8e-9,
        }
    }

    /// How `:TRIGger:PULSe/SLOPe:WHEN` and their limits work.
    fn when_style(&self) -> When {
        match self.family() {
            Family::Ds1000z => When::SignedOneLimit,
            Family::Ds2000a => When::SignedTwoLimits,
            _ => When::Plain,
        }
    }

    /// The model has digital channels: MSO variants (MSO1000Z, MSO2000A,
    /// DHO900, MHO5000, MSO7000) and all MSO5000/MSO8000.
    fn has_digital(&self) -> bool {
        let model = self.info.identity.model.to_ascii_uppercase();
        features(self.family()).contains(Feature::DigitalChannels)
            && match self.family() {
                Family::Dho800 => self.model_digits().starts_with('9'),
                Family::Dho5000 => model.starts_with("MHO"),
                Family::Mso5000 | Family::Mso8000 => true,
                _ => model.starts_with("MSO"),
            }
    }

    /// Fail unless `D<n>` exists on this model.
    fn check_digital(&self, n: u8) -> Result<()> {
        if !self.has_digital() {
            return Err(self.info.unsupported("digital channels"));
        }
        if n > 15 {
            return Err(Error::InvalidArgument(format!(
                "D{n} does not exist on {} (D0..=D15)",
                self.info.identity.model
            )));
        }
        Ok(())
    }

    /// `:LA:POD<n>` holding `D<n>`: 8 channels per pod, 4 on DHO5000/MHO
    /// (MHO/DHO5000 l.11833).
    fn pod(&self, n: u8) -> u8 {
        if self.family() == Family::Dho5000 {
            n / 4 + 1
        } else {
            n / 8 + 1
        }
    }

    /// Source of a non-edge trigger type and whether a level applies
    /// (analog or EXT). `digital`: the type takes `D0..D15` (pulse and
    /// timeout on MSO models); `ext`: it takes EXT (DS2000A pulse, l.15707).
    fn typed_source(&self, src: TriggerSource, digital: bool, ext: bool) -> Result<(String, bool)> {
        match src {
            TriggerSource::Channel(n) => {
                self.info.check_channel(n)?;
                Ok((format!("CHAN{n}"), true))
            }
            TriggerSource::Digital(n) if digital => {
                self.check_digital(n)?;
                Ok((format!("D{n}"), false))
            }
            TriggerSource::External if ext => Ok(("EXT".into(), true)),
            other => Err(Error::InvalidArgument(format!(
                "{other:?} is no source for this trigger type on {}",
                self.family()
            ))),
        }
    }

    /// `:WHEN` keyword and the limits for a width/time condition. `positive`
    /// is the polarity for the signed styles; `runt` uses the plain style
    /// on every family.
    fn when_limits(
        &self,
        style: When,
        positive: bool,
        cond: TimeCondition,
        names: &LimitNames,
    ) -> Result<(String, Limits)> {
        let sign = if positive { "P" } else { "N" };
        let (kind, limits) = match cond {
            TimeCondition::GreaterThan(t) => (
                0,
                Limits::One(
                    if style == When::SignedOneLimit {
                        names.single
                    } else {
                        names.lower
                    },
                    t,
                ),
            ),
            TimeCondition::LessThan(t) => (
                1,
                Limits::One(
                    if style == When::SignedOneLimit {
                        names.single
                    } else {
                        names.upper
                    },
                    t,
                ),
            ),
            TimeCondition::Within { min, max } => {
                check_order(min, max, "time limits")?;
                (
                    2,
                    Limits::Pair {
                        lower: names.lower,
                        upper: names.upper,
                        min,
                        max,
                    },
                )
            }
            TimeCondition::Outside { .. } => {
                return Err(Error::InvalidArgument(format!(
                    "{} has no 'outside' time condition",
                    self.family()
                )));
            }
        };
        let when = match style {
            When::Plain => ["GRE", "LESS", "GLES"][kind].to_string(),
            _ => format!("{sign}{}", ["GR", "LES", "GL"][kind]),
        };
        Ok((when, limits))
    }

    async fn write_limits(&mut self, prefix: &str, limits: Limits) -> Result<()> {
        match limits {
            Limits::One(name, v) => self.w(&format!("{prefix}:{name} {v}")).await,
            Limits::Pair {
                lower,
                upper,
                min,
                max,
            } => {
                self.set_pair(
                    &format!("{prefix}:{lower}"),
                    &format!("{prefix}:{upper}"),
                    min,
                    max,
                )
                .await
            }
        }
    }

    /// Sets a lower and an upper value whose ranges depend on each other
    /// ("lower limit to …", MSO5000 l.9233): the upper one first if the new
    /// lower value is not below the current upper one.
    async fn set_pair(&mut self, lo_cmd: &str, hi_cmd: &str, lo: f64, hi: f64) -> Result<()> {
        let current_hi = self.f(&format!("{hi_cmd}?")).await?;
        if lo >= current_hi {
            self.w(&format!("{hi_cmd} {hi}")).await?;
            self.w(&format!("{lo_cmd} {lo}")).await
        } else {
            self.w(&format!("{lo_cmd} {lo}")).await?;
            self.w(&format!("{hi_cmd} {hi}")).await
        }
    }

    /// Reads back a width/time condition from its `:WHEN` answer. Returns the
    /// polarity for the signed styles.
    async fn read_condition(
        &mut self,
        prefix: &str,
        style: When,
        names: &LimitNames,
    ) -> Result<(Option<bool>, Option<TimeCondition>)> {
        let when = self.q(&format!("{prefix}:WHEN?")).await?;
        let (positive, rest) = match style {
            When::Plain => (None, when.as_str()),
            _ => match when.split_at_checked(1) {
                Some(("P", r)) => (Some(true), r),
                Some(("N", r)) => (Some(false), r),
                _ => return Err(Self::parse_err(&format!("{prefix}:WHEN?"), &when)),
            },
        };
        let single = style == When::SignedOneLimit;
        let cond = match rest {
            "NONE" => None,
            _ if rest.starts_with("GL") => Some(TimeCondition::Within {
                min: self.f(&format!("{prefix}:{}?", names.lower)).await?,
                max: self.f(&format!("{prefix}:{}?", names.upper)).await?,
            }),
            _ if rest.starts_with("GR") => {
                let n = if single { names.single } else { names.lower };
                Some(TimeCondition::GreaterThan(
                    self.f(&format!("{prefix}:{n}?")).await?,
                ))
            }
            _ if rest.starts_with("LES") => {
                let n = if single { names.single } else { names.upper };
                Some(TimeCondition::LessThan(
                    self.f(&format!("{prefix}:{n}?")).await?,
                ))
            }
            _ => return Err(Self::parse_err(&format!("{prefix}:WHEN?"), &when)),
        };
        Ok((positive, cond))
    }

    /// Source of the current trigger type, with its level: the
    /// `:<type>:LEVel` for analog/EXT, the pod threshold for `D<n>`.
    async fn read_source_level(
        &mut self,
        prefix: &str,
        level_cmd: Option<&str>,
    ) -> Result<(TriggerSource, f64)> {
        let s = self.q(&format!("{prefix}:SOUR?")).await?;
        let Some(source) = parse_trigger_source(&s) else {
            return Err(Self::parse_err(&format!("{prefix}:SOUR?"), &s));
        };
        let level = match (source, level_cmd) {
            (TriggerSource::Digital(n), _) => {
                self.f(&format!(":LA:POD{}:THR?", self.pod(n))).await?
            }
            (TriggerSource::Line, _) | (_, None) => 0.0,
            (_, Some(cmd)) => self.f(&format!("{prefix}:{cmd}?")).await?,
        };
        Ok((source, level))
    }

    /// `:<type>:ALEVel`/`:BLEVel` as (low, high).
    async fn read_levels(&mut self, prefix: &str) -> Result<(f64, f64)> {
        let high = self.f(&format!("{prefix}:ALEV?")).await?;
        let low = self.f(&format!("{prefix}:BLEV?")).await?;
        Ok((low, high))
    }

    async fn set_pulse(&mut self, p: &PulseWidthTrigger) -> Result<()> {
        self.require(Feature::PulseWidthTrigger)?;
        let style = self.when_style();
        let (source, level) =
            self.typed_source(p.source, true, self.family() == Family::Ds2000a)?;
        let positive = polarity_positive(p.polarity, self.family())?;
        let (when, limits) = self.when_limits(style, positive, p.width, &PULSE_LIMITS)?;
        self.w(":TRIG:MODE PULS").await?;
        self.w(&format!(":TRIG:PULS:SOUR {source}")).await?;
        if style == When::Plain {
            self.w(&format!(":TRIG:PULS:POL {}", pos_neg(positive)))
                .await?;
        }
        self.w(&format!(":TRIG:PULS:WHEN {when}")).await?;
        self.write_limits(":TRIG:PULS", limits).await?;
        if level {
            self.w(&format!(":TRIG:PULS:LEV {}", p.level)).await?;
        }
        self.check().await
    }

    async fn set_slope(&mut self, s: &SlewRateTrigger) -> Result<()> {
        self.require(Feature::SlewRateTrigger)?;
        let style = self.when_style();
        let (source, _) = self.typed_source(s.source, false, false)?;
        let positive = match s.slope {
            Slope::Rising => true,
            Slope::Falling => false,
            Slope::Either => {
                return Err(Error::InvalidArgument(format!(
                    "{} has no slope trigger on either edge",
                    self.family()
                )));
            }
        };
        check_order(s.low, s.high, "levels")?;
        let (when, limits) = self.when_limits(style, positive, s.time, &SLOPE_LIMITS)?;
        self.w(":TRIG:MODE SLOP").await?;
        self.w(&format!(":TRIG:SLOP:SOUR {source}")).await?;
        if style == When::Plain {
            self.w(&format!(":TRIG:SLOP:POL {}", pos_neg(positive)))
                .await?;
        }
        self.w(&format!(":TRIG:SLOP:WHEN {when}")).await?;
        self.write_limits(":TRIG:SLOP", limits).await?;
        self.w(":TRIG:SLOP:WIND TAB").await?;
        self.set_pair(":TRIG:SLOP:BLEV", ":TRIG:SLOP:ALEV", s.low, s.high)
            .await?;
        self.check().await
    }

    async fn set_runt(&mut self, r: &RuntTrigger) -> Result<()> {
        self.require(Feature::RuntTrigger)?;
        let (source, _) = self.typed_source(r.source, false, false)?;
        let positive = polarity_positive(r.polarity, self.family())?;
        check_order(r.low, r.high, "levels")?;
        let (when, limits) = match r.width {
            None => ("NONE".to_string(), None),
            Some(c) => {
                let (w, l) = self.when_limits(When::Plain, positive, c, &RUNT_LIMITS)?;
                (w, Some(l))
            }
        };
        self.w(":TRIG:MODE RUNT").await?;
        self.w(&format!(":TRIG:RUNT:SOUR {source}")).await?;
        self.w(&format!(":TRIG:RUNT:POL {}", pos_neg(positive)))
            .await?;
        self.w(&format!(":TRIG:RUNT:WHEN {when}")).await?;
        if let Some(l) = limits {
            self.write_limits(":TRIG:RUNT", l).await?;
        }
        self.set_pair(":TRIG:RUNT:BLEV", ":TRIG:RUNT:ALEV", r.low, r.high)
            .await?;
        self.check().await
    }

    /// `POSitive`: timing starts at a rising edge, so the signal stays high
    /// (DHO1000/4000 l.20900).
    async fn set_timeout(&mut self, t: &TimeoutTrigger) -> Result<()> {
        self.require(Feature::TimeoutTrigger)?;
        let (source, level) = self.typed_source(t.source, true, false)?;
        let slope = match t.state {
            LevelState::High => "POS",
            LevelState::Low => "NEG",
            LevelState::Either => "RFAL",
        };
        self.w(":TRIG:MODE TIM").await?;
        self.w(&format!(":TRIG:TIM:SOUR {source}")).await?;
        self.w(&format!(":TRIG:TIM:SLOP {slope}")).await?;
        self.w(&format!(":TRIG:TIM:TIME {}", t.time)).await?;
        if level {
            self.w(&format!(":TRIG:TIM:LEV {}", t.level)).await?;
        }
        self.check().await
    }

    /// Any edge (`RFALl`) counts, so both window borders are watched.
    async fn set_window(&mut self, t: &WindowTrigger) -> Result<()> {
        self.require(Feature::WindowTrigger)?;
        let (source, _) = self.typed_source(t.source, false, false)?;
        check_order(t.low, t.high, "levels")?;
        let pos = match t.condition {
            WindowCondition::Enter => "ENTER",
            WindowCondition::Exit => "EXIT",
        };
        self.w(":TRIG:MODE WIND").await?;
        self.w(&format!(":TRIG:WIND:SOUR {source}")).await?;
        self.w(":TRIG:WIND:SLOP RFAL").await?;
        self.w(&format!(":TRIG:WIND:POS {pos}")).await?;
        self.set_pair(":TRIG:WIND:BLEV", ":TRIG:WIND:ALEV", t.low, t.high)
            .await?;
        self.check().await
    }

    async fn read_pulse(&mut self) -> Result<Trigger> {
        let style = self.when_style();
        let (source, level) = self.read_source_level(":TRIG:PULS", Some("LEV")).await?;
        let (signed, width) = self
            .read_condition(":TRIG:PULS", style, &PULSE_LIMITS)
            .await?;
        let positive = match signed {
            Some(p) => p,
            None => self.read_pos_neg(":TRIG:PULS:POL?").await?,
        };
        let width = width.ok_or_else(|| Self::parse_err(":TRIG:PULS:WHEN?", "NONE"))?;
        Ok(Trigger::PulseWidth(PulseWidthTrigger {
            source,
            level,
            polarity: polarity(positive),
            width,
        }))
    }

    async fn read_slope(&mut self) -> Result<Trigger> {
        let style = self.when_style();
        let (source, _) = self.read_source_level(":TRIG:SLOP", None).await?;
        let (signed, time) = self
            .read_condition(":TRIG:SLOP", style, &SLOPE_LIMITS)
            .await?;
        let positive = match signed {
            Some(p) => p,
            None => self.read_pos_neg(":TRIG:SLOP:POL?").await?,
        };
        let time = time.ok_or_else(|| Self::parse_err(":TRIG:SLOP:WHEN?", "NONE"))?;
        let (low, high) = self.read_levels(":TRIG:SLOP").await?;
        Ok(Trigger::SlewRate(SlewRateTrigger {
            source,
            low,
            high,
            slope: if positive {
                Slope::Rising
            } else {
                Slope::Falling
            },
            time,
        }))
    }

    async fn read_runt(&mut self) -> Result<Trigger> {
        let (source, _) = self.read_source_level(":TRIG:RUNT", None).await?;
        let positive = self.read_pos_neg(":TRIG:RUNT:POL?").await?;
        let (_, width) = self
            .read_condition(":TRIG:RUNT", When::Plain, &RUNT_LIMITS)
            .await?;
        let (low, high) = self.read_levels(":TRIG:RUNT").await?;
        Ok(Trigger::Runt(RuntTrigger {
            source,
            low,
            high,
            polarity: polarity(positive),
            width,
        }))
    }

    async fn read_timeout(&mut self) -> Result<Trigger> {
        let (source, level) = self.read_source_level(":TRIG:TIM", Some("LEV")).await?;
        let s = self.q(":TRIG:TIM:SLOP?").await?;
        let state = match s.as_str() {
            _ if s.starts_with("POS") => LevelState::High,
            _ if s.starts_with("NEG") => LevelState::Low,
            _ if s.starts_with("RFAL") || s.starts_with("ALT") => LevelState::Either,
            _ => return Err(Self::parse_err(":TRIG:TIM:SLOP?", &s)),
        };
        let time = self.f(":TRIG:TIM:TIME?").await?;
        Ok(Trigger::Timeout(TimeoutTrigger {
            source,
            level,
            state,
            time,
        }))
    }

    /// The window position TIME (hold time inside the window) has no
    /// counterpart and is reported as unsupported.
    async fn read_window(&mut self) -> Result<Trigger> {
        let (source, _) = self.read_source_level(":TRIG:WIND", None).await?;
        let p = self.q(":TRIG:WIND:POS?").await?;
        let condition = match p.as_str() {
            _ if p.starts_with("ENT") => WindowCondition::Enter,
            _ if p.starts_with("EXIT") => WindowCondition::Exit,
            _ if p.starts_with("TIM") => {
                return Err(self
                    .info
                    .unsupported("reading the window trigger position TIME"));
            }
            _ => return Err(Self::parse_err(":TRIG:WIND:POS?", &p)),
        };
        let (low, high) = self.read_levels(":TRIG:WIND").await?;
        Ok(Trigger::Window(WindowTrigger {
            source,
            low,
            high,
            condition,
        }))
    }

    async fn read_pos_neg(&mut self, cmd: &str) -> Result<bool> {
        let s = self.q(cmd).await?;
        match s.as_str() {
            _ if s.starts_with("POS") => Ok(true),
            _ if s.starts_with("NEG") => Ok(false),
            _ => Err(Self::parse_err(cmd, &s)),
        }
    }

    // ---- Math helpers -----------------------------------------------------

    /// An arithmetic source: channels everywhere, `REF1..10` where the
    /// family's `:MATH<n>:SOURce1` lists them (not DS1000Z l.4300, DS2000A
    /// l.3024, DS7000 l.4766).
    fn math_source(&self, s: Source) -> Result<String> {
        match s {
            Source::Channel(n) => {
                self.info.check_channel(n)?;
                Ok(format!("CHAN{n}"))
            }
            Source::Reference(r)
                if (1..=10).contains(&r)
                    && !matches!(
                        self.family(),
                        Family::Ds1000z | Family::Ds2000a | Family::Ds7000
                    ) =>
            {
                Ok(format!("REF{r}"))
            }
            other => Err(Error::InvalidArgument(format!(
                "{other} cannot be a math source on {}",
                self.family()
            ))),
        }
    }

    /// FFT source: analog channels only in every guide.
    fn fft_source(&self, s: Source) -> Result<String> {
        match s {
            Source::Channel(n) => {
                self.info.check_channel(n)?;
                Ok(format!("CHAN{n}"))
            }
            other => Err(Error::InvalidArgument(format!(
                "{other} cannot be an FFT source on {}",
                self.family()
            ))),
        }
    }

    fn fft_window(&self, w: FftWindow) -> Result<&'static str> {
        Ok(match w {
            FftWindow::Rectangular => "RECT",
            FftWindow::Hann => "HANN",
            FftWindow::Hamming => "HAMM",
            // DS1000Z/DS2000A: Blackman (DS1000Z l.4372); the others call
            // BLACkman Blackman-Harris (DHO1000/4000 l.10864).
            FftWindow::Blackman if self.legacy_fft() => "BLAC",
            FftWindow::BlackmanHarris if !self.legacy_fft() => "BLAC",
            // DS2000A: {RECTangle|HANNing|HAMMing|BLACkman} (l.3530).
            FftWindow::FlatTop if self.family() == Family::Ds2000a => {
                return Err(Error::InvalidArgument(
                    "DS2000A has no flat-top FFT window".into(),
                ));
            }
            FftWindow::FlatTop => "FLAT",
            #[allow(unreachable_patterns)]
            _ => {
                return Err(Error::InvalidArgument(format!(
                    "FFT window {w:?} on {}",
                    self.family()
                )));
            }
        })
    }

    /// DS2000A `:CALCulate` (l.2987): one math channel; the mode is the
    /// function, OFF switches it off.
    async fn set_math_calc(&mut self, function: Option<&MathFunction>) -> Result<()> {
        let Some(function) = function else {
            self.w(":CALC:MODE OFF").await?;
            return self.check().await;
        };
        if let MathFunction::Fft(f) = function {
            let src = self.fft_source(f.source)?;
            let window = f.window.map(|w| self.fft_window(w)).transpose()?;
            if f.span.is_some() {
                return Err(self
                    .info
                    .unsupported("FFT span (only Hz/div steps of the sample rate)"));
            }
            self.w(":CALC:MODE FFT").await?;
            self.w(&format!(":CALC:FFT:SOUR {src}")).await?;
            if let Some(w) = window {
                self.w(&format!(":CALC:FFT:WIND {w}")).await?;
            }
            if let Some(u) = f.unit {
                self.w(&format!(":CALC:FFT:VSM {}", fft_unit(u)?)).await?;
            }
            if let Some(c) = f.center {
                self.w(&format!(":CALC:FFT:HCEN {c}")).await?;
            }
            return self.check().await;
        }
        let (op, a, b) = arithmetic(function)?;
        let node = match op {
            "ADD" => "ADD",
            "SUBT" => "SUB",
            "MULT" => "MULT",
            _ => "DIV",
        };
        let (a, b) = (self.math_source(a)?, self.math_source(b)?);
        self.w(&format!(":CALC:MODE {node}")).await?;
        self.w(&format!(":CALC:{node}:SA {a}")).await?;
        self.w(&format!(":CALC:{node}:SB {b}")).await?;
        self.check().await
    }

    async fn math_calc(&mut self) -> Result<Option<MathFunction>> {
        let mode = self.q(":CALC:MODE?").await?;
        let op = match mode.as_str() {
            "OFF" => return Ok(None),
            _ if mode.starts_with("FFT") => {
                let s = self.q(":CALC:FFT:SOUR?").await?;
                let source =
                    parse_source(&s).ok_or_else(|| Self::parse_err(":CALC:FFT:SOUR?", &s))?;
                let window = self.q(":CALC:FFT:WIND?").await?;
                let unit = self.q(":CALC:FFT:VSM?").await?;
                let center = self.f(":CALC:FFT:HCEN?").await?;
                return Ok(Some(MathFunction::Fft(FftConfig {
                    source,
                    window: parse_window(&window, self.legacy_fft()),
                    unit: parse_unit(&unit),
                    center: Some(center),
                    span: None,
                })));
            }
            _ if mode.starts_with("ADD") => "ADD",
            _ if mode.starts_with("SUB") => "SUB",
            _ if mode.starts_with("MULT") => "MULT",
            _ if mode.starts_with("DIV") => "DIV",
            _ => {
                return Err(self
                    .info
                    .unsupported("reading math functions other than + − × ÷ FFT"));
            }
        };
        let a = self.q(&format!(":CALC:{op}:SA?")).await?;
        let b = self.q(&format!(":CALC:{op}:SB?")).await?;
        let (Some(a), Some(b)) = (parse_source(&a), parse_source(&b)) else {
            return Err(Self::parse_err(":CALC:<op>:SA?/SB?", &format!("{a},{b}")));
        };
        Ok(Some(make_arithmetic(op, a, b)))
    }

    /// Segment recorder commands (`enable`, `frames`, `current frame`).
    fn recorder(&self) -> (&'static str, &'static str, &'static str) {
        match self.family() {
            // DS1000Z l.3556, l.3467, l.3735
            Family::Ds1000z => (":FUNC:WREC:ENAB", ":FUNC:WREC:FEND", ":FUNC:WREP:FCUR"),
            // MSO5000 l.6412, l.6475, l.6460 (DS7000, MSO8000, DS8000-R alike)
            Family::Mso5000 | Family::Ds7000 | Family::Mso8000 | Family::Ds8000r => {
                (":REC:ENAB", ":REC:FRAM", ":REC:CURR")
            }
            // DHO1000/4000 l.14062, l.14219, l.14452 (DHO800/5000, DS70000 alike;
            // `:RECord:ENABle` is kept there only for compatibility)
            _ => (":REC:WREC:ENAB", ":REC:WREC:FRAM", ":REC:WREP:FCUR"),
        }
    }
}

/// Scaling and time axis from `:WAV:PRE?`.
struct Preamble {
    /// Time (or frequency) of the first point.
    x0: f64,
    dx: f64,
    yinc: f64,
    yorig: f64,
    yref: f64,
}

impl Preamble {
    fn scale(&self, raw: &[u16]) -> Vec<f64> {
        raw.iter()
            .map(|&r| (r as f64 - self.yorig - self.yref) * self.yinc)
            .collect()
    }
}

/// How `:TRIGger:PULSe:WHEN`/`:SLOPe:WHEN` express a condition.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum When {
    /// DS1000Z (l.7558, l.7693): `PGReater|PLESs|NGReater|NLESs|PGLess|NGLess`,
    /// one `:WIDTh`/`:TIME` for > and <, `LWIDth/UWIDth`/`TLOWer/TUPPer` for
    /// the range.
    SignedOneLimit,
    /// DS2000A (l.15759, l.16593): same keywords; lower limit for >, upper
    /// limit for <.
    SignedTwoLimits,
    /// `GREater|LESS|GLESs` (lower limit for >, upper for <), polarity in
    /// `:POLarity` (DHO1000/4000 l.19443, l.19486).
    Plain,
}

/// Limit commands of one trigger type: (lower, upper, single).
struct LimitNames {
    lower: &'static str,
    upper: &'static str,
    single: &'static str,
}

const PULSE_LIMITS: LimitNames = LimitNames {
    lower: "LWID",
    upper: "UWID",
    single: "WIDT",
};
const SLOPE_LIMITS: LimitNames = LimitNames {
    lower: "TLOW",
    upper: "TUPP",
    single: "TIME",
};
const RUNT_LIMITS: LimitNames = LimitNames {
    lower: "WLOW",
    upper: "WUPP",
    single: "WLOW",
};

enum Limits {
    One(&'static str, f64),
    Pair {
        lower: &'static str,
        upper: &'static str,
        min: f64,
        max: f64,
    },
}

fn check_order(low: f64, high: f64, what: &str) -> Result<()> {
    if low < high {
        Ok(())
    } else {
        Err(Error::InvalidArgument(format!(
            "{what}: lower {low} must be below upper {high}"
        )))
    }
}

fn polarity_positive(p: Polarity, family: Family) -> Result<bool> {
    match p {
        Polarity::Positive => Ok(true),
        Polarity::Negative => Ok(false),
        Polarity::Either => Err(Error::InvalidArgument(format!(
            "{family} triggers on positive or negative pulses, not either"
        ))),
    }
}

fn polarity(positive: bool) -> Polarity {
    if positive {
        Polarity::Positive
    } else {
        Polarity::Negative
    }
}

fn pos_neg(positive: bool) -> &'static str {
    if positive { "POS" } else { "NEG" }
}

/// `CHAN<n>`, `D<n>`, `EXT`, `AC`/`ACL`/`ACLINE`.
fn parse_trigger_source(s: &str) -> Option<TriggerSource> {
    if let Some(n) = s.strip_prefix("CHAN") {
        return n.parse().ok().map(TriggerSource::Channel);
    }
    if let Some(n) = s.strip_prefix('D') {
        return n.parse().ok().map(TriggerSource::Digital);
    }
    match s {
        "EXT" => Some(TriggerSource::External),
        "AC" | "ACL" | "ACLINE" => Some(TriggerSource::Line),
        _ => None,
    }
}

/// `CHAN<n>`, `REF<n>`, `MATH<n>` as a [`Source`].
fn parse_source(s: &str) -> Option<Source> {
    let num = |p: &str| s.strip_prefix(p).and_then(|n| n.parse().ok());
    num("CHAN")
        .map(Source::Channel)
        .or_else(|| num("REF").map(Source::Reference))
        .or_else(|| num("MATH").map(Source::Math))
}

/// `legacy`: `BLAC` is Blackman (DS1000Z/DS2000A), else Blackman-Harris.
fn parse_window(s: &str, legacy: bool) -> Option<FftWindow> {
    Some(match s {
        _ if s.starts_with("RECT") => FftWindow::Rectangular,
        _ if s.starts_with("HANN") => FftWindow::Hann,
        _ if s.starts_with("HAMM") => FftWindow::Hamming,
        _ if s.starts_with("BLAC") && legacy => FftWindow::Blackman,
        _ if s.starts_with("BLAC") => FftWindow::BlackmanHarris,
        _ if s.starts_with("FLAT") => FftWindow::FlatTop,
        _ => return None,
    })
}

fn fft_unit(u: SpectrumUnit) -> Result<&'static str> {
    match u {
        SpectrumUnit::Dbv => Ok("DB"),
        SpectrumUnit::Linear => Ok("VRMS"),
        other => Err(Error::InvalidArgument(format!(
            "Rigol FFT has no {other:?} unit"
        ))),
    }
}

fn parse_unit(s: &str) -> Option<SpectrumUnit> {
    match s {
        "DB" => Some(SpectrumUnit::Dbv),
        "VRMS" => Some(SpectrumUnit::Linear),
        _ => None,
    }
}

/// `:MATH:OPERator` value and sources of an arithmetic function.
fn arithmetic(f: &MathFunction) -> Result<(&'static str, Source, Source)> {
    Ok(match *f {
        MathFunction::Add(a, b) => ("ADD", a, b),
        MathFunction::Subtract(a, b) => ("SUBT", a, b),
        MathFunction::Multiply(a, b) => ("MULT", a, b),
        MathFunction::Divide(a, b) => ("DIV", a, b),
        #[allow(unreachable_patterns)]
        _ => {
            return Err(Error::InvalidArgument(format!(
                "math function {f:?} is not arithmetic"
            )));
        }
    })
}

/// Inverse of [`arithmetic`]; `op` as returned by the query (`SUB` or `SUBT`).
fn make_arithmetic(op: &str, a: Source, b: Source) -> MathFunction {
    match op {
        "ADD" => MathFunction::Add(a, b),
        _ if op.starts_with("SUB") => MathFunction::Subtract(a, b),
        _ if op.starts_with("MULT") => MathFunction::Multiply(a, b),
        _ => MathFunction::Divide(a, b),
    }
}

fn on_off(b: bool) -> &'static str {
    if b { "ON" } else { "OFF" }
}

/// `x` is 1, 2 or 5 times a power of ten.
fn is_125(x: f64) -> bool {
    if x <= 0.0 {
        return false;
    }
    let mantissa = x / 10f64.powf(x.log10().floor());
    [1.0, 2.0, 5.0, 10.0]
        .iter()
        .any(|m| (mantissa - m).abs() < 1e-6)
}

/// A number with an optional `k`/`M`/`G` suffix, as in `20M` or `1.000E+6`.
fn parse_si(s: &str) -> Option<f64> {
    let s = s.trim();
    let (num, mult) = match s.chars().last()? {
        'K' | 'k' => (&s[..s.len() - 1], 1e3),
        'M' => (&s[..s.len() - 1], 1e6),
        'G' => (&s[..s.len() - 1], 1e9),
        _ => (s, 1.0),
    };
    num.parse::<f64>().ok().map(|v| v * mult)
}

fn parse_bandwidth(s: &str) -> Option<BandwidthLimit> {
    if s == "OFF" {
        return Some(BandwidthLimit::Full);
    }
    parse_si(s).map(BandwidthLimit::Hz)
}

/// `:MEAS:ITEM` name (also the `:MEAS:<item>?` header on the DS2000A).
fn measurement_item(m: Measurement) -> Option<&'static str> {
    Some(match m {
        Measurement::Frequency => "FREQ",
        Measurement::Period => "PER",
        Measurement::PeakToPeak => "VPP",
        Measurement::Amplitude => "VAMP",
        Measurement::Maximum => "VMAX",
        Measurement::Minimum => "VMIN",
        Measurement::Top => "VTOP",
        Measurement::Base => "VBAS",
        Measurement::Mean => "VAVG",
        Measurement::Rms => "VRMS",
        Measurement::RiseTime => "RTIM",
        Measurement::FallTime => "FTIM",
        Measurement::PositiveWidth => "PWID",
        Measurement::NegativeWidth => "NWID",
        Measurement::PositiveDutyCycle => "PDUT",
        Measurement::Overshoot => "OVER",
        // No Rigol guide has an undershoot item (PREShoot is something else).
        Measurement::Undershoot => return None,
        #[allow(unreachable_patterns)]
        _ => return None,
    })
}

#[async_trait]
impl<T: ScpiTransport> Oscilloscope for Rigol<T> {
    fn info(&self) -> &ScopeInfo {
        &self.info
    }

    /// The family's features; digital channels only on MSO models.
    fn features(&self) -> Features {
        let f = features(self.info.family);
        if self.has_digital() {
            f
        } else {
            f.without(Feature::DigitalChannels)
        }
    }

    fn scpi(&mut self) -> &mut dyn ScpiTransport {
        &mut self.t
    }

    // ---- Run control ----------------------------------------------------

    /// `:SINGle` left the sweep at SINGle; the sweep from before it is
    /// restored first so the scope acquires continuously again.
    async fn run(&mut self) -> Result<()> {
        self.single_armed = None;
        if let Some(sweep) = self.sweep_before_single.take() {
            self.set_trigger_sweep(sweep).await?;
        }
        self.w(":RUN").await
    }

    async fn stop(&mut self) -> Result<()> {
        self.single_armed = None;
        self.w(":STOP").await
    }

    async fn single(&mut self) -> Result<()> {
        if self.sweep_before_single.is_none() {
            let s = self.q(":TRIG:SWE?").await?;
            self.sweep_before_single = match s.as_str() {
                _ if s.starts_with("AUTO") => Some(TriggerSweep::Auto),
                _ if s.starts_with("NORM") => Some(TriggerSweep::Normal),
                _ => None,
            };
        }
        self.w(":SING").await?;
        self.single_armed = Some(Instant::now());
        self.single_seen_active = false;
        Ok(())
    }

    /// `:TRIGger:STATus?`: `STOP` is stopped, anything else running.
    ///
    /// Right after `:SINGle` the status can still read `STOP` from before
    /// the command. So after `single`, `STOP` only counts once a non-STOP
    /// state (`WAIT`, `TD`, `RUN`, `AUTO`) was seen or [`SINGLE_GRACE`]
    /// has passed since `:SINGle` (an acquisition fast enough to finish
    /// between two polls never shows an armed state).
    async fn run_state(&mut self) -> Result<RunState> {
        let s = self.q(":TRIG:STAT?").await?;
        let stopped = s.starts_with("STOP");
        let Some(armed_at) = self.single_armed else {
            return Ok(if stopped {
                RunState::Stopped
            } else {
                RunState::Running
            });
        };
        if !stopped {
            self.single_seen_active = true;
            return Ok(RunState::Running);
        }
        if self.single_seen_active || armed_at.elapsed() >= SINGLE_GRACE {
            self.single_armed = None;
            return Ok(RunState::Stopped);
        }
        Ok(RunState::Running)
    }

    async fn force_trigger(&mut self) -> Result<()> {
        self.w(":TFOR").await
    }

    /// Polls [`run_state`](Self::run_state); never blocks on `*OPC?`.
    async fn wait_for_acquisition(&mut self, timeout: Duration) -> Result<()> {
        let deadline = Instant::now() + timeout;
        loop {
            if self.run_state().await? == RunState::Stopped {
                return Ok(());
            }
            if Instant::now() >= deadline {
                return Err(Error::AcquisitionTimeout(timeout));
            }
            tokio::time::sleep(POLL).await;
        }
    }

    // ---- Vertical -------------------------------------------------------

    /// DS1000Z, DHO800, DHO1000 and MSO5000 have only a 1 MΩ input;
    /// asking for it there sends nothing.
    async fn configure_channel(&mut self, ch: u8, c: &ChannelConfig) -> Result<()> {
        self.info.reject_current_sense(c)?;
        self.info.check_channel(ch)?;
        if let Some(a) = c.probe_attenuation {
            self.check_probe(a)?;
        }
        let impedance = match c.impedance {
            Some(Impedance::FiftyOhm) if !self.has_fifty_ohm() => {
                return Err(Error::InvalidArgument(format!(
                    "{} has no 50 Ω input",
                    self.family()
                )));
            }
            Some(Impedance::FiftyOhm) => Some("FIFT"),
            Some(Impedance::OneMegohm) if self.has_fifty_ohm() => Some("OMEG"),
            _ => None,
        };
        let bandwidth = match c.bandwidth {
            None => None,
            Some(BandwidthLimit::Full) => Some("OFF"),
            Some(BandwidthLimit::Hz(hz)) => {
                let filters = self.bandwidth_filters(c.impedance);
                match filters.iter().find(|(f, _)| (f - hz).abs() < 1.0) {
                    Some((_, cmd)) => Some(*cmd),
                    None => {
                        let offered: Vec<String> =
                            filters.iter().map(|(_, c)| c.to_string()).collect();
                        return Err(Error::InvalidArgument(format!(
                            "no {hz} Hz filter on {} {}; offered: {}",
                            self.family(),
                            self.info.identity.model,
                            offered.join(", ")
                        )));
                    }
                }
            }
        };
        let coupling = c.coupling.map(|c| match c {
            Coupling::Dc => "DC",
            Coupling::Ac => "AC",
            Coupling::Ground => "GND",
        });

        if let Some(on) = c.enabled {
            self.w(&format!(":CHAN{ch}:DISP {}", on_off(on))).await?;
        }
        // Attenuation first: the scale is given at the probe tip.
        if let Some(a) = c.probe_attenuation {
            self.w(&format!(":CHAN{ch}:PROB {a}")).await?;
        }
        if let Some(i) = impedance {
            self.w(&format!(":CHAN{ch}:IMP {i}")).await?;
        }
        if let Some(cp) = coupling {
            self.w(&format!(":CHAN{ch}:COUP {cp}")).await?;
        }
        if let Some(b) = bandwidth {
            self.w(&format!(":CHAN{ch}:BWL {b}")).await?;
        }
        if let Some(s) = c.scale {
            self.w(&format!(":CHAN{ch}:SCAL {s}")).await?;
        }
        if let Some(o) = c.offset {
            // Rigol's offset is added to the signal: centre voltage = −OFFSet.
            self.w(&format!(":CHAN{ch}:OFFS {}", 0.0 - o)).await?;
        }
        self.check().await
    }

    /// `bandwidth` is `None` for a filter value the driver does not know.
    async fn channel(&mut self, ch: u8) -> Result<ChannelConfig> {
        self.info.check_channel(ch)?;
        let enabled = self.t.query_bool(&format!(":CHAN{ch}:DISP?")).await?;
        let scale = self.f(&format!(":CHAN{ch}:SCAL?")).await?;
        let offset = 0.0 - self.f(&format!(":CHAN{ch}:OFFS?")).await?;
        let coup = self.q(&format!(":CHAN{ch}:COUP?")).await?;
        let coupling = match coup.as_str() {
            "DC" => Coupling::Dc,
            "AC" => Coupling::Ac,
            "GND" => Coupling::Ground,
            _ => return Err(Self::parse_err(":CHAN:COUP?", &coup)),
        };
        let impedance = if self.has_fifty_ohm() {
            let i = self.q(&format!(":CHAN{ch}:IMP?")).await?;
            match i.as_str() {
                _ if i.starts_with("FIFT") => Impedance::FiftyOhm,
                _ if i.starts_with("OMEG") => Impedance::OneMegohm,
                _ => return Err(Self::parse_err(":CHAN:IMP?", &i)),
            }
        } else {
            Impedance::OneMegohm
        };
        let band = self.q(&format!(":CHAN{ch}:BWL?")).await?;
        let probe = self.f(&format!(":CHAN{ch}:PROB?")).await?;
        Ok(ChannelConfig {
            enabled: Some(enabled),
            scale: Some(scale),
            offset: Some(offset),
            coupling: Some(coupling),
            impedance: Some(impedance),
            bandwidth: parse_bandwidth(&band),
            probe_attenuation: Some(probe),
            current_sense: None,
        })
    }

    // ---- Horizontal and acquisition --------------------------------------

    async fn configure_timebase(&mut self, c: &TimebaseConfig) -> Result<()> {
        if let Some(s) = c.scale {
            self.w(&format!(":TIM:MAIN:SCAL {s}")).await?;
        }
        if let Some(d) = c.delay {
            self.w(&format!(":TIM:MAIN:OFFS {d}")).await?;
        }
        self.check().await
    }

    async fn timebase(&mut self) -> Result<TimebaseConfig> {
        let scale = self.f(":TIM:MAIN:SCAL?").await?;
        let delay = self.f(":TIM:MAIN:OFFS?").await?;
        Ok(TimebaseConfig {
            scale: Some(scale),
            delay: Some(delay),
        })
    }

    /// The record length is rounded up to the next memory depth the
    /// family's guide lists. Which depths are allowed also depends on the
    /// number of enabled channels; the instrument rejects the rest.
    async fn configure_acquisition(&mut self, c: &AcquisitionConfig) -> Result<()> {
        let mode = match c.mode {
            None => None,
            Some(AcquisitionMode::Sample) => Some(("NORM", None)),
            Some(AcquisitionMode::PeakDetect) => Some(("PEAK", None)),
            Some(AcquisitionMode::HighRes) if self.family() == Family::Dho800 => {
                return Err(self.info.unsupported("high-resolution acquisition"));
            }
            Some(AcquisitionMode::HighRes) => Some(("HRES", None)),
            Some(AcquisitionMode::Average(n)) => {
                let max = self.max_average();
                if !(n.is_power_of_two() && (2..=max).contains(&n)) {
                    return Err(Error::InvalidArgument(format!(
                        "average count {n}: a power of two in 2..={max}"
                    )));
                }
                Some(("AVER", Some(n)))
            }
        };
        let depth = match c.record_length {
            None => None,
            Some(n) => match self.memory_depths().iter().find(|&&d| d >= n) {
                Some(d) => Some(*d),
                None => {
                    let max = self.memory_depths().last().copied().unwrap_or(0);
                    return Err(Error::InvalidArgument(format!(
                        "record length {n} above the maximum {max}"
                    )));
                }
            },
        };

        if let Some((kind, count)) = mode {
            if let Some(n) = count {
                self.w(&format!(":ACQ:AVER {n}")).await?;
            }
            self.w(&format!(":ACQ:TYPE {kind}")).await?;
        }
        if let Some(d) = depth {
            self.w(&format!(":ACQ:MDEP {d}")).await?;
        }
        self.check().await
    }

    /// `mode` is `None` for the DHO ULTRa mode; `record_length` is `None`
    /// while the memory depth is AUTO and the instrument answers `AUTO`.
    async fn acquisition(&mut self) -> Result<AcquisitionConfig> {
        let t = self.q(":ACQ:TYPE?").await?;
        let mode = match t.as_str() {
            _ if t.starts_with("NORM") => Some(AcquisitionMode::Sample),
            _ if t.starts_with("PEAK") => Some(AcquisitionMode::PeakDetect),
            _ if t.starts_with("HRES") => Some(AcquisitionMode::HighRes),
            _ if t.starts_with("AVER") => Some(AcquisitionMode::Average(
                self.f(":ACQ:AVER?").await?.round() as u32,
            )),
            _ if t.starts_with("ULTR") => None,
            _ => return Err(Self::parse_err(":ACQ:TYPE?", &t)),
        };
        let depth = self.q(":ACQ:MDEP?").await?;
        let record_length = if depth.starts_with("AUTO") {
            None
        } else {
            Some(
                parse_si(&depth)
                    .ok_or_else(|| Self::parse_err(":ACQ:MDEP?", &depth))?
                    .round() as u64,
            )
        };
        Ok(AcquisitionConfig {
            mode,
            record_length,
        })
    }

    async fn sample_rate(&mut self) -> Result<f64> {
        self.f(":ACQ:SRAT?").await
    }

    // ---- Trigger --------------------------------------------------------

    /// Edge on every family; the other types per [`features`]. A digital
    /// source has no level of its own: it switches at its pod's threshold
    /// ([`configure_digital`](Oscilloscope::configure_digital)), so `level`
    /// is not sent for it.
    async fn set_trigger(&mut self, trigger: &Trigger) -> Result<()> {
        let e = match trigger {
            Trigger::Edge(e) => e,
            Trigger::PulseWidth(p) => return self.set_pulse(p).await,
            Trigger::Runt(r) => return self.set_runt(r).await,
            Trigger::Timeout(t) => return self.set_timeout(t).await,
            Trigger::Window(w) => return self.set_window(w).await,
            Trigger::SlewRate(s) => return self.set_slope(s).await,
        };
        let (ext, line) = self.ext_line_names();
        let (source, has_level) = match e.source {
            TriggerSource::Channel(n) => {
                self.info.check_channel(n)?;
                (format!("CHAN{n}"), true)
            }
            TriggerSource::External => match ext {
                Some(s) => (s.to_string(), true),
                None => {
                    return Err(Error::InvalidArgument(format!(
                        "{} has no external trigger input",
                        self.info.identity.model
                    )));
                }
            },
            TriggerSource::Line => match line {
                Some(s) => (s.to_string(), false),
                None => {
                    return Err(Error::InvalidArgument(format!(
                        "{} has no AC line trigger",
                        self.family()
                    )));
                }
            },
            // `:TRIGger:EDGE:SOURce` D0..D15 on MSO models (DS1000Z l.7466).
            TriggerSource::Digital(n) => {
                self.check_digital(n)?;
                (format!("D{n}"), false)
            }
        };
        // Coupling and noise rejection are not available for digital
        // sources (DS1000Z l.7416).
        if matches!(e.source, TriggerSource::Digital(_)) && e.coupling.is_some() {
            return Err(Error::InvalidArgument(
                "no trigger coupling for a digital source".into(),
            ));
        }
        let slope = match e.slope {
            Slope::Rising => "POS",
            Slope::Falling => "NEG",
            Slope::Either => "RFAL",
        };
        self.w(":TRIG:MODE EDGE").await?;
        self.w(&format!(":TRIG:EDGE:SOUR {source}")).await?;
        self.w(&format!(":TRIG:EDGE:SLOP {slope}")).await?;
        if has_level {
            self.w(&format!(":TRIG:EDGE:LEV {}", e.level)).await?;
        }
        if let Some(c) = e.coupling {
            let coupling = match c {
                TriggerCoupling::Ac => "AC",
                TriggerCoupling::LfReject => "LFR",
                TriggerCoupling::HfReject => "HFR",
                TriggerCoupling::Dc | TriggerCoupling::NoiseReject => "DC",
            };
            self.w(&format!(":TRIG:COUP {coupling}")).await?;
            self.w(&format!(
                ":TRIG:NREJ {}",
                on_off(c == TriggerCoupling::NoiseReject)
            ))
            .await?;
        }
        self.check().await
    }

    async fn trigger(&mut self) -> Result<Trigger> {
        let kind = self.q(":TRIG:MODE?").await?;
        match kind.as_str() {
            _ if kind.starts_with("EDGE") => {}
            _ if kind.starts_with("PULS") => return self.read_pulse().await,
            _ if kind.starts_with("RUNT") => return self.read_runt().await,
            _ if kind.starts_with("TIM") => return self.read_timeout().await,
            _ if kind.starts_with("WIND") => return self.read_window().await,
            _ if kind.starts_with("SLOP") => return self.read_slope().await,
            _ => {
                return Err(self.info.unsupported("reading this trigger type"));
            }
        }
        let (source, level) = self.read_source_level(":TRIG:EDGE", Some("LEV")).await?;
        let slope = self.q(":TRIG:EDGE:SLOP?").await?;
        let slope = match slope.as_str() {
            _ if slope.starts_with("POS") => Slope::Rising,
            _ if slope.starts_with("NEG") => Slope::Falling,
            _ if slope.starts_with("RFAL") => Slope::Either,
            _ => return Err(Self::parse_err(":TRIG:EDGE:SLOP?", &slope)),
        };
        if matches!(source, TriggerSource::Digital(_)) {
            return Ok(Trigger::Edge(EdgeTrigger {
                source,
                level,
                slope,
                coupling: None,
            }));
        }
        let coupling = if self.t.query_bool(":TRIG:NREJ?").await? {
            TriggerCoupling::NoiseReject
        } else {
            let c = self.q(":TRIG:COUP?").await?;
            match c.as_str() {
                "DC" => TriggerCoupling::Dc,
                "AC" => TriggerCoupling::Ac,
                _ if c.starts_with("LFR") => TriggerCoupling::LfReject,
                _ if c.starts_with("HFR") => TriggerCoupling::HfReject,
                _ => return Err(Self::parse_err(":TRIG:COUP?", &c)),
            }
        };
        Ok(Trigger::Edge(EdgeTrigger {
            source,
            level,
            slope,
            coupling: Some(coupling),
        }))
    }

    async fn set_trigger_sweep(&mut self, sweep: TriggerSweep) -> Result<()> {
        self.sweep_before_single = None;
        let mode = match sweep {
            TriggerSweep::Auto => "AUTO",
            TriggerSweep::Normal => "NORM",
        };
        self.w(&format!(":TRIG:SWE {mode}")).await
    }

    /// While the sweep is SINGle (set by [`single`](Oscilloscope::single)),
    /// reports the sweep from before; `Normal` if that is unknown.
    async fn trigger_sweep(&mut self) -> Result<TriggerSweep> {
        let s = self.q(":TRIG:SWE?").await?;
        Ok(match s.as_str() {
            _ if s.starts_with("AUTO") => TriggerSweep::Auto,
            _ if s.starts_with("NORM") => TriggerSweep::Normal,
            _ if s.starts_with("SING") => self.sweep_before_single.unwrap_or(TriggerSweep::Normal),
            _ => return Err(Self::parse_err(":TRIG:SWE?", &s)),
        })
    }

    /// Rigol has no holdoff off state: `None` sets the family's minimum
    /// (8 ns, DS1000Z/DS7000 16 ns, DS2000A 100 ns).
    async fn set_trigger_holdoff(&mut self, holdoff: Option<f64>) -> Result<()> {
        self.require(Feature::TriggerHoldoff)?;
        let t = holdoff.unwrap_or(self.min_holdoff());
        self.w(&format!(":TRIG:HOLD {t}")).await?;
        self.check().await
    }

    /// `None` at the family's minimum holdoff.
    async fn trigger_holdoff(&mut self) -> Result<Option<f64>> {
        self.require(Feature::TriggerHoldoff)?;
        let t = self.f(":TRIG:HOLD?").await?;
        Ok((t > self.min_holdoff() * 1.001).then_some(t))
    }

    // ---- Math -----------------------------------------------------------

    /// Arithmetic sources are analog channels, and `REF1..10` except on
    /// DS1000Z, DS2000A and DS7000; FFT sources are analog channels. FFT
    /// span: not on DS1000Z/DS2000A ([`Error::Unsupported`]); elsewhere it
    /// sets `:FFT:FREQuency:STARt/END` around the given or current centre.
    async fn set_math(&mut self, math: u8, function: Option<&MathFunction>) -> Result<()> {
        self.require(Feature::Math)?;
        let node = self.math_node(math)?;
        if self.family() == Family::Ds2000a {
            return self.set_math_calc(function).await;
        }
        let Some(function) = function else {
            self.w(&format!(":{node}:DISP OFF")).await?;
            return self.check().await;
        };
        if let MathFunction::Fft(f) = function {
            self.require(Feature::Fft)?;
            let src = self.fft_source(f.source)?;
            let window = f.window.map(|w| self.fft_window(w)).transpose()?;
            if f.span.is_some() && self.single_math() {
                return Err(self
                    .info
                    .unsupported("FFT span (only Hz/div steps of the sample rate)"));
            }
            if let Some(s) = f.span
                && s <= 0.0
            {
                return Err(Error::InvalidArgument(format!("FFT span {s} Hz")));
            }
            self.w(&format!(":{node}:OPER FFT")).await?;
            self.w(&format!(":{node}:FFT:SOUR {src}")).await?;
            if let Some(w) = window {
                self.w(&format!(":{node}:FFT:WIND {w}")).await?;
            }
            if let Some(u) = f.unit {
                self.w(&format!(":{node}:FFT:UNIT {}", fft_unit(u)?))
                    .await?;
            }
            match (f.center, f.span) {
                (Some(c), None) => self.w(&format!(":{node}:FFT:HCEN {c}")).await?,
                (center, Some(span)) => {
                    let c = match center {
                        Some(c) => c,
                        None => self.f(&format!(":{node}:FFT:HCEN?")).await?,
                    };
                    self.set_pair(
                        &format!(":{node}:FFT:FREQ:STAR"),
                        &format!(":{node}:FFT:FREQ:END"),
                        c - span / 2.0,
                        c + span / 2.0,
                    )
                    .await?;
                }
                (None, None) => {}
            }
            self.w(&format!(":{node}:DISP ON")).await?;
            return self.check().await;
        }
        let (op, a, b) = arithmetic(function)?;
        let (a, b) = (self.math_source(a)?, self.math_source(b)?);
        self.w(&format!(":{node}:OPER {op}")).await?;
        self.w(&format!(":{node}:SOUR1 {a}")).await?;
        self.w(&format!(":{node}:SOUR2 {b}")).await?;
        self.w(&format!(":{node}:DISP ON")).await?;
        self.check().await
    }

    /// Other operators (logic, filters, functions) are reported as
    /// unsupported. The FFT span is `None` on DS1000Z/DS2000A.
    async fn math(&mut self, math: u8) -> Result<Option<MathFunction>> {
        self.require(Feature::Math)?;
        let node = self.math_node(math)?;
        if self.family() == Family::Ds2000a {
            return self.math_calc().await;
        }
        if !self.t.query_bool(&format!(":{node}:DISP?")).await? {
            return Ok(None);
        }
        let op = self.q(&format!(":{node}:OPER?")).await?;
        if op.starts_with("FFT") {
            let s = self.q(&format!(":{node}:FFT:SOUR?")).await?;
            let source = parse_source(&s).ok_or_else(|| Self::parse_err(":MATH:FFT:SOUR?", &s))?;
            let window = self.q(&format!(":{node}:FFT:WIND?")).await?;
            let unit = self.q(&format!(":{node}:FFT:UNIT?")).await?;
            let center = self.f(&format!(":{node}:FFT:HCEN?")).await?;
            let span = if self.single_math() {
                None
            } else {
                let start = self.f(&format!(":{node}:FFT:FREQ:STAR?")).await?;
                let end = self.f(&format!(":{node}:FFT:FREQ:END?")).await?;
                Some(end - start)
            };
            return Ok(Some(MathFunction::Fft(FftConfig {
                source,
                window: parse_window(&window, self.legacy_fft()),
                unit: parse_unit(&unit),
                center: Some(center),
                span,
            })));
        }
        if !["ADD", "SUBT", "MULT", "DIV"].contains(&op.as_str()) {
            return Err(self
                .info
                .unsupported("reading math functions other than + − × ÷ FFT"));
        }
        let a = self.q(&format!(":{node}:SOUR1?")).await?;
        let b = self.q(&format!(":{node}:SOUR2?")).await?;
        let (Some(sa), Some(sb)) = (parse_source(&a), parse_source(&b)) else {
            return Err(Self::parse_err(":MATH:SOUR1?/SOUR2?", &format!("{a},{b}")));
        };
        Ok(Some(make_arithmetic(&op, sa, sb)))
    }

    /// The math channel's screen data (`:WAV:MODE NORM`); the preamble's
    /// X axis is taken as Hz for an FFT.
    async fn read_spectrum(&mut self, math: u8) -> Result<Spectrum> {
        self.require(Feature::Fft)?;
        let node = self.math_node(math)?;
        let (op, unit) = if self.family() == Family::Ds2000a {
            (
                self.q(":CALC:MODE?").await?,
                self.q(":CALC:FFT:VSM?").await?,
            )
        } else {
            let op = self.q(&format!(":{node}:OPER?")).await?;
            (op, self.q(&format!(":{node}:FFT:UNIT?")).await?)
        };
        if !op.starts_with("FFT") {
            return Err(Error::InvalidArgument(format!(
                "MATH{math} is not an FFT ({op})"
            )));
        }
        let unit = parse_unit(&unit).ok_or_else(|| Self::parse_err(":MATH:FFT:UNIT?", &unit))?;
        let word = self.word_data();
        let (p, raw) = self.read_raw(&node, false, word).await?;
        Ok(Spectrum {
            source: Source::Math(math),
            f0: p.x0,
            df: p.dx,
            unit,
            values: p.scale(&raw),
        })
    }

    // ---- Digital channels -----------------------------------------------

    /// Enabling also switches the LA function on. The threshold is set for
    /// the channel's pod (D0–D7, D8–D15; on MHO5000 groups of four).
    async fn configure_digital(&mut self, channel: u8, config: &DigitalConfig) -> Result<()> {
        self.require(Feature::DigitalChannels)?;
        self.check_digital(channel)?;
        let n = channel;
        if let Some(t) = config.threshold {
            self.w(&format!(":LA:POD{}:THR {t}", self.pod(n))).await?;
        }
        if let Some(on) = config.enabled {
            let onoff = on_off(on);
            match self.family() {
                // DS1000Z l.3961, DS2000A l.6587
                Family::Ds1000z | Family::Ds2000a => {
                    if on {
                        self.w(":LA:STAT ON").await?;
                    }
                    self.w(&format!(":LA:DIG{n}:DISP {onoff}")).await?;
                }
                // DHO800/900 l.9490, l.9655; MHO5000 l.11488, l.11677
                Family::Dho800 | Family::Dho5000 => {
                    if on {
                        self.w(":LA:ENAB ON").await?;
                    }
                    self.w(&format!(":LA:DIG:ENAB D{n},{onoff}")).await?;
                }
                // MSO5000 l.4278, l.4346 (DS7000, MSO8000 alike)
                _ => {
                    if on {
                        self.w(":LA:STAT ON").await?;
                    }
                    self.w(&format!(":LA:DIG:DISP D{n},{onoff}")).await?;
                }
            }
        }
        self.check().await
    }

    /// `enabled` is true only while the LA function is on too.
    async fn digital(&mut self, channel: u8) -> Result<DigitalConfig> {
        self.require(Feature::DigitalChannels)?;
        self.check_digital(channel)?;
        let n = channel;
        let (la, ch) = match self.family() {
            Family::Ds1000z | Family::Ds2000a => {
                (":LA:STAT?".to_string(), format!(":LA:DIG{n}:DISP?"))
            }
            Family::Dho800 | Family::Dho5000 => (":LA:ENAB?".into(), format!(":LA:DIG:ENAB? D{n}")),
            _ => (":LA:STAT?".into(), format!(":LA:DIG:DISP? D{n}")),
        };
        let enabled = self.t.query_bool(&la).await? && self.t.query_bool(&ch).await?;
        let threshold = self.f(&format!(":LA:POD{}:THR?", self.pod(n))).await?;
        Ok(DigitalConfig {
            enabled: Some(enabled),
            threshold: Some(threshold),
        })
    }

    // ---- Data -----------------------------------------------------------

    /// Channels while stopped: the whole memory (`:WAV:MODE RAW`), in
    /// batches. While running, and for math: the screen data (NORMal).
    /// Digital channels: 0.0/1.0 from the channel's bit (see the module
    /// docs); the 8-bit groups are always read as BYTE.
    async fn read_waveform(&mut self, source: Source) -> Result<Waveform> {
        if let Source::Digital(n) = source {
            self.require(Feature::DigitalChannels)?;
            self.check_digital(n)?;
            let raw = self.run_state().await? == RunState::Stopped;
            let ds2000a = self.family() == Family::Ds2000a;
            // DS2000A l.17669: source LA, always WORD, D7..D0 in the first
            // byte. Others (DS1000Z l.9584, MSO5000 l.11758): BYTE, RAW = the
            // 8-channel group, NORMal = the channel's status.
            let (node, word, bit) = if ds2000a {
                ("LA".to_string(), true, Some(n))
            } else {
                (format!("D{n}"), false, raw.then_some(n % 8))
            };
            let (p, samples) = self.read_raw(&node, raw, word).await?;
            let values = samples
                .iter()
                .map(|&r| match bit {
                    Some(b) => f64::from((r >> b) & 1),
                    None => f64::from(u8::from(r != 0)),
                })
                .collect();
            return Ok(Waveform {
                source,
                t0: p.x0,
                dt: p.dx,
                values,
            });
        }
        let (node, raw_allowed) = self.source_node(source)?;
        let raw = raw_allowed && self.run_state().await? == RunState::Stopped;
        let word = self.word_data();
        let (p, samples) = self.read_raw(&node, raw, word).await?;
        Ok(Waveform {
            source,
            t0: p.x0,
            dt: p.dx,
            values: p.scale(&samples),
        })
    }

    /// `:MEAS:ITEM? <item>,<src>` (DS2000A: `:MEAS:<item>? <src>`), which
    /// enables the item and returns its value. NaN when the instrument
    /// cannot measure (9.9E37).
    async fn measure(&mut self, source: Source, measurement: Measurement) -> Result<f64> {
        let (src, _) = self.source_node(source)?;
        let Some(item) = measurement_item(measurement) else {
            return Err(self.info.unsupported("this measurement"));
        };
        let cmd = if self.family() == Family::Ds2000a {
            format!(":MEAS:{item}? {src}")
        } else {
            format!(":MEAS:ITEM? {item},{src}")
        };
        let v = self.f(&cmd).await?;
        Ok(if v.abs() >= SCPI_NAN { f64::NAN } else { v })
    }

    async fn screenshot(&mut self, format: ImageFormat) -> Result<Vec<u8>> {
        let cmd = match (self.family(), format) {
            (Family::Ds1000z, ImageFormat::Png) => ":DISP:DATA? ON,OFF,PNG",
            (Family::Ds1000z, ImageFormat::Bmp) => ":DISP:DATA? ON,OFF,BMP24",
            (Family::Ds1000z, ImageFormat::Jpeg) => ":DISP:DATA? ON,OFF,JPEG",
            (
                Family::Dho800
                | Family::Dho1000
                | Family::Dho4000
                | Family::Dho5000
                | Family::Ds70000,
                f,
            ) => match f {
                ImageFormat::Png => ":DISP:DATA? PNG",
                ImageFormat::Bmp => ":DISP:DATA? BMP",
                ImageFormat::Jpeg => ":DISP:DATA? JPG",
            },
            (Family::Mso8000, ImageFormat::Png) => ":DISP:DATA?",
            (Family::Mso8000, _) => {
                return Err(self.info.unsupported("screenshots other than PNG"));
            }
            // DS2000A, MSO5000, DS7000, DS8000-R
            (_, ImageFormat::Bmp) => ":DISP:DATA?",
            (_, _) => return Err(self.info.unsupported("screenshots other than BMP")),
        };
        Ok(self.t.query_block(cmd).await?)
    }

    // ---- Segmented memory -----------------------------------------------

    /// The waveform recorder: enable and frame count. Recording runs with
    /// RUN/STOP once enabled (DS1000Z l.3556).
    async fn configure_segments(&mut self, segments: Option<u32>) -> Result<()> {
        self.require(Feature::Segmented)?;
        let (enable, frames, _) = self.recorder();
        match segments {
            Some(0) => return Err(Error::InvalidArgument("0 segments".into())),
            Some(n) => {
                self.w(&format!("{enable} ON")).await?;
                self.w(&format!("{frames} {n}")).await?;
            }
            None => self.w(&format!("{enable} OFF")).await?,
        }
        self.check().await
    }

    async fn segments(&mut self) -> Result<Option<u32>> {
        self.require(Feature::Segmented)?;
        let (enable, frames, _) = self.recorder();
        if !self.t.query_bool(&format!("{enable}?")).await? {
            return Ok(None);
        }
        let n = self.t.query_i64(&format!("{frames}?")).await?;
        Ok(Some(n.max(0) as u32))
    }

    /// Selects frame `index` for playback (frames count from 1 in
    /// recording order), then reads it like [`read_waveform`](Oscilloscope::read_waveform).
    async fn read_segment(&mut self, source: Source, index: u32) -> Result<Waveform> {
        self.require(Feature::Segmented)?;
        if index == 0 {
            return Err(Error::InvalidArgument("segments count from 1".into()));
        }
        let (_, _, current) = self.recorder();
        self.w(&format!("{current} {index}")).await?;
        self.check().await?;
        self.read_waveform(source).await
    }

    // ---- Setups and references ------------------------------------------

    /// `*SAV <0..49>` (MSO5000 l.4186, DHO1000/4000 l.8896).
    async fn save_setup(&mut self, slot: u8) -> Result<()> {
        self.require(Feature::SetupSlots)?;
        check_slot(slot)?;
        self.w(&format!("*SAV {slot}")).await?;
        self.check().await
    }

    /// `*RCL <0..49>`. The guides print `*RCL` without its register
    /// (DHO1000/4000 l.8869); IEEE 488.2 takes it like `*SAV`.
    async fn recall_setup(&mut self, slot: u8) -> Result<()> {
        self.require(Feature::SetupSlots)?;
        check_slot(slot)?;
        self.w(&format!("*RCL {slot}")).await?;
        self.check().await
    }

    /// `:SYSTem:SETup?` (MSO5000 l.8457): the block's payload, ASCII text.
    async fn setup(&mut self) -> Result<Vec<u8>> {
        self.require(Feature::SetupTransfer)?;
        Ok(self.t.query_block(":SYST:SET?").await?)
    }

    /// `:SYSTem:SETup #9<len><data>`, binary-safe (the DS1000Z and DS2000A
    /// setup is binary).
    async fn restore_setup(&mut self, setup: &[u8]) -> Result<()> {
        self.require(Feature::SetupTransfer)?;
        let mut msg = format!(":SYST:SET #9{:09}", setup.len()).into_bytes();
        msg.extend_from_slice(setup);
        self.t.write_bytes(&msg).await?;
        self.check().await
    }
}

/// `*SAV`/`*RCL` registers: 0 to 49.
fn check_slot(slot: u8) -> Result<()> {
    if slot <= 49 {
        Ok(())
    } else {
        Err(Error::InvalidArgument(format!(
            "setup register {slot}: 0..=49"
        )))
    }
}

/// What this driver supports on `family`.
///
/// - Pulse width: polarity documented on every family except MSO5000,
///   DS7000, DS8000-R (`:TRIGger:PULSe` has no `:POLarity`, `:WHEN` only
///   GREater/LESS/GLESs, MSO5000 l.9047).
/// - Slew rate: same, and not on MSO8000 (`:SLOPe:WHEN` only, l.25015).
/// - Timeout: no `:TIMeout:LEVel` on DS1000Z (l.8200) and DS2000A (l.16990).
/// - Digital channels: families with MSO models.
/// - Segments: no DS2000A (its recorder is a mode switch with separate
///   play/analyse states, `:FUNCtion:WRMode` l.5554).
/// - Setups: DS1000Z has no `*SAV`/`*RCL`, DS2000A only file setups; both
///   send `:SYSTem:SETup?` as binary.
pub(crate) fn features(family: Family) -> Features {
    use Family as F;
    let mut f = Features::of(&[
        Feature::ForceTrigger,
        Feature::AcquisitionSettings,
        Feature::SampleRate,
        Feature::Measurements,
        Feature::Screenshots,
        Feature::RuntTrigger,
        Feature::WindowTrigger,
        Feature::TriggerHoldoff,
        Feature::Math,
        Feature::Fft,
    ]);
    let no_polarity = matches!(family, F::Mso5000 | F::Ds7000 | F::Ds8000r);
    if !no_polarity {
        f = f.with(Feature::PulseWidthTrigger);
    }
    if !no_polarity && family != F::Mso8000 {
        f = f.with(Feature::SlewRateTrigger);
    }
    // :SYSTem:SETup on every family (DS1000Z l.6858, DS2000A l.13523).
    f = f.with(Feature::SetupTransfer);
    let legacy = matches!(family, F::Ds1000z | F::Ds2000a);
    if !legacy {
        f = f.with(Feature::TimeoutTrigger).with(Feature::SetupSlots);
    }
    if family != F::Ds2000a {
        f = f.with(Feature::Segmented);
    }
    if matches!(
        family,
        F::Ds1000z | F::Ds2000a | F::Dho800 | F::Dho5000 | F::Mso5000 | F::Ds7000 | F::Mso8000
    ) {
        f = f.with(Feature::DigitalChannels);
    }
    f
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::drivers::fake::Fake;
    use crate::{Identity, Protocol, Resource};

    fn driver(model: &str, fake: Fake) -> Rigol<Fake> {
        let identity = Identity::parse(&format!("RIGOL TECHNOLOGIES,{model},DS1ZA0000,00.04.05"));
        let info = ScopeInfo {
            family: Family::from_identity(&identity).unwrap(),
            analog_channels: crate::channels_from_model(model),
            identity,
            protocol: Protocol::Vxi11,
            resource: Resource::vxi11("192.0.2.1"),
        };
        Rigol::new(fake, info)
    }

    /// IEEE block with a `#9` header, as Rigol sends it.
    fn block(data: &str) -> String {
        format!("#9{:09}{data}", data.len())
    }

    #[tokio::test]
    async fn configure_channel_sends_documented_commands() {
        let mut d = driver("DHO4804", Fake::new());
        let c = ChannelConfig::new()
            .enabled(true)
            .probe_attenuation(10.0)
            .impedance(Impedance::FiftyOhm)
            .coupling(Coupling::Dc)
            .bandwidth(BandwidthLimit::Hz(250e6))
            .scale(0.5)
            .offset(1.25);
        d.configure_channel(2, &c).await.unwrap();
        assert_eq!(
            d.t.writes(),
            [
                ":CHAN2:DISP ON",
                ":CHAN2:PROB 10",
                ":CHAN2:IMP FIFT",
                ":CHAN2:COUP DC",
                ":CHAN2:BWL 250M",
                ":CHAN2:SCAL 0.5",
                ":CHAN2:OFFS -1.25",
                "SYST:ERR?",
            ]
        );
    }

    #[tokio::test]
    async fn per_family_channel_limits() {
        // DS1000Z: 20 MHz only, no 50 Ω, probe 0.01..1000 in 1-2-5 steps.
        let mut z = driver("DS1104Z", Fake::new());
        let bad = [
            ChannelConfig::new().bandwidth(BandwidthLimit::Hz(100e6)),
            ChannelConfig::new().impedance(Impedance::FiftyOhm),
            ChannelConfig::new().probe_attenuation(3.0),
            ChannelConfig::new().probe_attenuation(10_000.0),
        ];
        for c in &bad {
            assert!(
                matches!(
                    z.configure_channel(1, c).await,
                    Err(Error::InvalidArgument(_))
                ),
                "{c:?}"
            );
        }
        assert!(z.t.writes().is_empty(), "nothing may be sent");
        z.configure_channel(
            1,
            &ChannelConfig::new()
                .impedance(Impedance::OneMegohm)
                .bandwidth(BandwidthLimit::Hz(20e6)),
        )
        .await
        .unwrap();
        assert_eq!(z.t.writes(), [":CHAN1:BWL 20M", "SYST:ERR?"]);

        // DS2000A: 100 MHz filter only above 100 MHz bandwidth.
        let mut a70 = driver("DS2072A", Fake::new());
        let b100 = ChannelConfig::new().bandwidth(BandwidthLimit::Hz(100e6));
        assert!(a70.configure_channel(1, &b100).await.is_err());
        let mut a300 = driver("DS2302A", Fake::new());
        a300.configure_channel(2, &b100).await.unwrap();
        assert!(
            a300.configure_channel(3, &b100).await.is_err(),
            "2-channel model"
        );

        // MSO5000 by model; DHO1000 has no 250 MHz filter and no 50 Ω.
        let b200 = ChannelConfig::new().bandwidth(BandwidthLimit::Hz(200e6));
        assert!(
            driver("MSO5354", Fake::new())
                .configure_channel(1, &b200)
                .await
                .is_ok()
        );
        assert!(
            driver("MSO5104", Fake::new())
                .configure_channel(1, &b200)
                .await
                .is_err()
        );
        let mut dho1 = driver("DHO1204", Fake::new());
        assert!(
            dho1.configure_channel(
                1,
                &ChannelConfig::new().bandwidth(BandwidthLimit::Hz(250e6))
            )
            .await
            .is_err()
        );
        assert!(
            dho1.configure_channel(1, &ChannelConfig::new().impedance(Impedance::FiftyOhm))
                .await
                .is_err()
        );

        // DS70000: 2 GHz filter only at 50 Ω; DHO5000 takes any probe ratio.
        let g2 = ChannelConfig::new().bandwidth(BandwidthLimit::Hz(2e9));
        assert!(
            driver("DS70504", Fake::new())
                .configure_channel(1, &g2.clone().impedance(Impedance::OneMegohm))
                .await
                .is_err()
        );
        let mut d70 = driver("DS70504", Fake::new());
        d70.configure_channel(1, &g2.impedance(Impedance::FiftyOhm))
            .await
            .unwrap();
        assert_eq!(d70.t.writes()[..2], [":CHAN1:IMP FIFT", ":CHAN1:BWL 2G"]);
        assert!(
            driver("DHO5108", Fake::new())
                .configure_channel(8, &ChannelConfig::new().probe_attenuation(3.0))
                .await
                .is_ok()
        );
    }

    #[tokio::test]
    async fn reads_channel_back() {
        let fake = Fake::new()
            .reply(":CHAN1:DISP?", "1")
            .reply(":CHAN1:SCAL?", "5.000000E-01")
            .reply(":CHAN1:OFFS?", "-2.000000E-01")
            .reply(":CHAN1:COUP?", "AC")
            .reply(":CHAN1:IMP?", "OMEG")
            .reply(":CHAN1:BWL?", "20M")
            .reply(":CHAN1:PROB?", "1.000000E+01");
        let c = driver("MSO8204", fake).channel(1).await.unwrap();
        assert_eq!(c.enabled, Some(true));
        assert_eq!(c.scale, Some(0.5));
        assert_eq!(c.offset, Some(0.2), "centre voltage is −OFFSet");
        assert_eq!(c.coupling, Some(Coupling::Ac));
        assert_eq!(c.impedance, Some(Impedance::OneMegohm));
        assert_eq!(c.bandwidth, Some(BandwidthLimit::Hz(20e6)));
        assert_eq!(c.probe_attenuation, Some(10.0));
    }

    #[tokio::test]
    async fn ds1000z_channel_without_impedance_query() {
        let fake = Fake::new()
            .reply(":CHAN3:DISP?", "0")
            .reply(":CHAN3:SCAL?", "1.000000e+00")
            .reply(":CHAN3:OFFS?", "0.000000e+00")
            .reply(":CHAN3:COUP?", "DC")
            .reply(":CHAN3:BWL?", "OFF")
            .reply(":CHAN3:PROB?", "1.000000e+00");
        let mut d = driver("DS1054Z", fake);
        let c = d.channel(3).await.unwrap();
        assert_eq!(c.impedance, Some(Impedance::OneMegohm));
        assert_eq!(c.bandwidth, Some(BandwidthLimit::Full));
        assert!(!d.t.writes().iter().any(|w| w.contains("IMP")));
    }

    #[tokio::test]
    async fn timebase_delay_is_main_offset() {
        let fake = Fake::new()
            .reply(":TIM:MAIN:SCAL?", "1.000000E-06")
            .reply(":TIM:MAIN:OFFS?", "-2.000000E-06");
        let mut d = driver("MSO5074", fake);
        d.configure_timebase(&TimebaseConfig::new().scale(1e-6).delay(2e-6))
            .await
            .unwrap();
        assert_eq!(
            d.t.writes(),
            [
                ":TIM:MAIN:SCAL 0.000001",
                ":TIM:MAIN:OFFS 0.000002",
                "SYST:ERR?"
            ]
        );
        let tb = d.timebase().await.unwrap();
        assert_eq!(tb.delay, Some(-2e-6));
        assert_eq!(tb.scale, Some(1e-6));
    }

    #[tokio::test]
    async fn edge_trigger_set() {
        let mut d = driver("DS7054", Fake::new());
        let t = EdgeTrigger::new(TriggerSource::External, 1.5, Slope::Either)
            .coupling(TriggerCoupling::NoiseReject);
        d.set_trigger(&Trigger::Edge(t)).await.unwrap();
        assert_eq!(
            d.t.writes(),
            [
                ":TRIG:MODE EDGE",
                ":TRIG:EDGE:SOUR EXT",
                ":TRIG:EDGE:SLOP RFAL",
                ":TRIG:EDGE:LEV 1.5",
                ":TRIG:COUP DC",
                ":TRIG:NREJ ON",
                "SYST:ERR?",
            ]
        );
    }

    #[tokio::test]
    async fn trigger_sources_per_family() {
        // DS1000Z: line is "AC", no external input; no level for line.
        let mut z = driver("DS1104Z", Fake::new());
        let ext = Trigger::Edge(EdgeTrigger::new(
            TriggerSource::External,
            0.0,
            Slope::Rising,
        ));
        assert!(matches!(
            z.set_trigger(&ext).await,
            Err(Error::InvalidArgument(_))
        ));
        assert!(z.t.writes().is_empty());
        z.set_trigger(&Trigger::Edge(EdgeTrigger::new(
            TriggerSource::Line,
            0.0,
            Slope::Rising,
        )))
        .await
        .unwrap();
        assert_eq!(
            z.t.writes(),
            [
                ":TRIG:MODE EDGE",
                ":TRIG:EDGE:SOUR AC",
                ":TRIG:EDGE:SLOP POS",
                "SYST:ERR?"
            ]
        );

        // DHO800: EXT only on DHO802/DHO812, no line trigger.
        assert!(
            driver("DHO804", Fake::new())
                .set_trigger(&ext)
                .await
                .is_err()
        );
        assert!(
            driver("DHO812", Fake::new())
                .set_trigger(&ext)
                .await
                .is_ok()
        );
        let line = Trigger::Edge(EdgeTrigger::new(TriggerSource::Line, 0.0, Slope::Rising));
        assert!(
            driver("DHO812", Fake::new())
                .set_trigger(&line)
                .await
                .is_err()
        );
        // MSO5000: line, no external input.
        assert!(
            driver("MSO5074", Fake::new())
                .set_trigger(&ext)
                .await
                .is_err()
        );
        let mut m5 = driver("MSO5074", Fake::new());
        m5.set_trigger(&line).await.unwrap();
        assert_eq!(m5.t.writes()[1], ":TRIG:EDGE:SOUR ACL");
    }

    #[tokio::test]
    async fn edge_trigger_get() {
        let fake = Fake::new()
            .reply(":TRIG:MODE?", "EDGE")
            .reply(":TRIG:EDGE:SOUR?", "CHAN2")
            .reply(":TRIG:EDGE:SLOP?", "NEG")
            .reply(":TRIG:EDGE:LEV?", "2.500000E-01")
            .reply(":TRIG:NREJ?", "0")
            .reply(":TRIG:COUP?", "HFR");
        let Trigger::Edge(e) = driver("DHO1204", fake).trigger().await.unwrap() else {
            panic!("not an edge trigger")
        };
        assert_eq!(e.source, TriggerSource::Channel(2));
        assert_eq!((e.level, e.slope), (0.25, Slope::Falling));
        assert_eq!(e.coupling, Some(TriggerCoupling::HfReject));
    }

    #[tokio::test]
    async fn reads_byte_waveform_in_batches() {
        // 300 000 points in BYTE: batches 1..=250000 and 250001..=300000.
        let first = "\u{7f}".repeat(250_000);
        let second = "\u{0}\u{1}".repeat(25_000);
        let fake = Fake::new()
            .reply(":TRIG:STAT?", "STOP")
            .reply(
                ":WAV:PRE?",
                "0,2,300000,1,1.000000e-09,-1.500000e-04,0,4.000000e-02,-27,127",
            )
            .reply_seq(
                ":WAV:DATA?",
                [block(&first).as_str(), block(&second).as_str()],
            );
        let mut d = driver("DS1104Z", fake);
        let wf = d.read_waveform(Source::Channel(1)).await.unwrap();
        assert_eq!(wf.len(), 300_000);
        assert_eq!((wf.t0, wf.dt), (-1.5e-4, 1e-9));
        // (raw - yorigin - yreference) * yincrement
        assert!((wf.values[0] - (127.0 + 27.0 - 127.0) * 0.04).abs() < 1e-12);
        assert!((wf.values[250_000] - (0.0 + 27.0 - 127.0) * 0.04).abs() < 1e-12);
        assert!((wf.values[250_001] - (1.0 + 27.0 - 127.0) * 0.04).abs() < 1e-12);
        assert_eq!(
            d.t.writes(),
            [
                ":TRIG:STAT?",
                ":WAV:SOUR CHAN1",
                ":WAV:MODE RAW",
                ":WAV:FORM BYTE",
                ":WAV:PRE?",
                ":WAV:STAR 1",
                ":WAV:STOP 250000",
                ":WAV:DATA?",
                ":WAV:STAR 250001",
                ":WAV:STOP 300000",
                ":WAV:DATA?",
            ]
        );
    }

    #[tokio::test]
    async fn dho_reads_word_waveform() {
        // Two 16-bit little-endian samples: 0x0801 = 2049, 0x0700 = 1792.
        let fake = Fake::new()
            .reply(":TRIG:STAT?", "STOP")
            .reply(
                ":WAV:PRE?",
                "1,2,2,1,2.000000E-09,-1.000000E-06,0.000000E-12,1.000000E-03,0,2048",
            )
            .reply(":WAV:DATA?", &block("\u{1}\u{8}\u{0}\u{7}"));
        let mut d = driver("DHO924S", fake);
        let wf = d.read_waveform(Source::Channel(4)).await.unwrap();
        assert_eq!(wf.values.len(), 2);
        assert!((wf.values[0] - 0.001).abs() < 1e-12);
        assert!((wf.values[1] + 0.256).abs() < 1e-12);
        assert_eq!((wf.t0, wf.dt), (-1e-6, 2e-9));
        assert!(d.t.writes().contains(&":WAV:FORM WORD"));
    }

    #[tokio::test]
    async fn running_or_math_reads_screen_data() {
        let fake = Fake::new()
            .reply(":TRIG:STAT?", "WAIT")
            .reply(":WAV:PRE?", "0,0,3,1,1e-8,-6e-6,0,8e-3,0,127")
            .reply(":WAV:DATA?", &block("\u{7f}\u{7f}\u{7f}"));
        let mut d = driver("MSO5074", fake);
        d.read_waveform(Source::Channel(1)).await.unwrap();
        assert!(d.t.writes().contains(&":WAV:MODE NORM"));

        let fake = Fake::new()
            .reply(":WAV:PRE?", "0,0,1,1,1e-8,0,0,1e-2,0,127")
            .reply(":WAV:DATA?", &block("\u{7f}"));
        let mut d = driver("MSO5074", fake);
        d.read_waveform(Source::Math(2)).await.unwrap();
        assert_eq!(d.t.writes()[..2], [":WAV:SOUR MATH2", ":WAV:MODE NORM"]);
        assert!(
            driver("DS1104Z", Fake::new())
                .read_waveform(Source::Math(2))
                .await
                .is_err()
        );
    }

    #[tokio::test]
    async fn short_block_is_an_error() {
        let fake = Fake::new()
            .reply(":TRIG:STAT?", "STOP")
            .reply(":WAV:PRE?", "0,2,5,1,1e-9,0,0,1e-2,0,127")
            .reply(":WAV:DATA?", &block("\u{1}\u{2}"));
        assert!(
            driver("DS7054", fake)
                .read_waveform(Source::Channel(1))
                .await
                .is_err()
        );
    }

    #[tokio::test]
    async fn single_then_wait_ignores_stale_stop() {
        // STOP from before :SINGle, then armed, triggered, done.
        let fake = Fake::new()
            .reply_seq(":TRIG:SWE?", ["AUTO", "SING"])
            .reply_seq(":TRIG:STAT?", ["STOP", "WAIT", "TD", "STOP"]);
        let mut d = driver("DS1104Z", fake);
        d.single().await.unwrap();
        d.wait_for_acquisition(Duration::from_secs(5))
            .await
            .unwrap();
        assert_eq!(
            d.t.writes(),
            [
                ":TRIG:SWE?",
                ":SING",
                ":TRIG:STAT?",
                ":TRIG:STAT?",
                ":TRIG:STAT?",
                ":TRIG:STAT?"
            ]
        );
        // Sweep reads as before the single; run restores it.
        assert_eq!(d.trigger_sweep().await.unwrap(), TriggerSweep::Auto);
        d.run().await.unwrap();
        assert_eq!(
            d.t.writes()[d.t.writes().len() - 2..],
            [":TRIG:SWE AUTO", ":RUN"]
        );
    }

    #[tokio::test(start_paused = true)]
    async fn single_that_never_shows_armed_completes_after_grace() {
        let fake = Fake::new()
            .reply(":TRIG:SWE?", "NORM")
            .reply(":TRIG:STAT?", "STOP");
        let mut d = driver("MSO8204", fake);
        d.single().await.unwrap();
        assert_eq!(d.run_state().await.unwrap(), RunState::Running);
        let start = Instant::now();
        d.wait_for_acquisition(Duration::from_secs(5))
            .await
            .unwrap();
        assert!(start.elapsed() >= SINGLE_GRACE - POLL);
        assert_eq!(d.run_state().await.unwrap(), RunState::Stopped);
    }

    #[tokio::test(start_paused = true)]
    async fn wait_times_out() {
        let fake = Fake::new()
            .reply(":TRIG:SWE?", "NORM")
            .reply(":TRIG:STAT?", "WAIT");
        let mut d = driver("DS2302A", fake);
        d.single().await.unwrap();
        assert!(matches!(
            d.wait_for_acquisition(Duration::from_secs(1)).await,
            Err(Error::AcquisitionTimeout(_))
        ));
    }

    #[tokio::test]
    async fn measure_item_syntax() {
        let fake = Fake::new().reply(":MEAS:ITEM? VPP,CHAN3", "1.230000E+00");
        let mut d = driver("DHO1204", fake);
        assert_eq!(
            d.measure(Source::Channel(3), Measurement::PeakToPeak)
                .await
                .unwrap(),
            1.23
        );

        let fake = Fake::new().reply(":MEAS:ITEM? RTIM,MATH", "9.9E37");
        let v = driver("DS1104Z", fake)
            .measure(Source::Math(1), Measurement::RiseTime)
            .await
            .unwrap();
        assert!(v.is_nan());

        // DS2000A has one query per item.
        let fake = Fake::new().reply(":MEAS:FREQ? CHAN2", "1.000000e+03");
        assert_eq!(
            driver("DS2202A", fake)
                .measure(Source::Channel(2), Measurement::Frequency)
                .await
                .unwrap(),
            1e3
        );

        let mut d = driver("MSO5074", Fake::new());
        assert!(matches!(
            d.measure(Source::Channel(1), Measurement::Undershoot).await,
            Err(Error::Unsupported { .. })
        ));
    }

    #[tokio::test]
    async fn screenshot_formats() {
        let png = block("PNG");
        let mut z = driver("DS1104Z", Fake::new().reply(":DISP:DATA? ON,OFF,PNG", &png));
        assert_eq!(z.screenshot(ImageFormat::Png).await.unwrap(), b"PNG");
        let mut dho = driver("DHO4804", Fake::new().reply(":DISP:DATA? JPG", &png));
        assert!(dho.screenshot(ImageFormat::Jpeg).await.is_ok());
        let mut m5 = driver("MSO5074", Fake::new().reply(":DISP:DATA?", &png));
        assert!(m5.screenshot(ImageFormat::Png).await.is_err());
        assert!(m5.screenshot(ImageFormat::Bmp).await.is_ok());
        let mut m8 = driver("MSO8104", Fake::new().reply(":DISP:DATA?", &png));
        assert!(m8.screenshot(ImageFormat::Bmp).await.is_err());
        assert!(m8.screenshot(ImageFormat::Png).await.is_ok());
    }

    #[tokio::test]
    async fn acquisition_settings() {
        let mut d = driver("MSO5074", Fake::new());
        d.configure_acquisition(
            &AcquisitionConfig::new()
                .mode(AcquisitionMode::Average(16))
                .record_length(2_000_000),
        )
        .await
        .unwrap();
        assert_eq!(
            d.t.writes(),
            [
                ":ACQ:AVER 16",
                ":ACQ:TYPE AVER",
                ":ACQ:MDEP 10000000",
                "SYST:ERR?"
            ]
        );

        let mut z = driver("DS1104Z", Fake::new());
        let bad = [
            AcquisitionConfig::new().mode(AcquisitionMode::Average(2048)),
            AcquisitionConfig::new().mode(AcquisitionMode::Average(12)),
            AcquisitionConfig::new().record_length(50_000_000),
        ];
        for c in &bad {
            assert!(
                matches!(
                    z.configure_acquisition(c).await,
                    Err(Error::InvalidArgument(_))
                ),
                "{c:?}"
            );
        }
        let hres = AcquisitionConfig::new().mode(AcquisitionMode::HighRes);
        assert!(matches!(
            driver("DHO804", Fake::new())
                .configure_acquisition(&hres)
                .await,
            Err(Error::Unsupported { .. })
        ));

        let fake = Fake::new()
            .reply(":ACQ:TYPE?", "AVER")
            .reply(":ACQ:AVER?", "64")
            .reply(":ACQ:MDEP?", "1M");
        let a = driver("DS7054", fake).acquisition().await.unwrap();
        assert_eq!(a.mode, Some(AcquisitionMode::Average(64)));
        assert_eq!(a.record_length, Some(1_000_000));
        let fake = Fake::new()
            .reply(":ACQ:TYPE?", "NORM")
            .reply(":ACQ:MDEP?", "AUTO");
        assert_eq!(
            driver("DS1104Z", fake)
                .acquisition()
                .await
                .unwrap()
                .record_length,
            None
        );
    }

    #[test]
    fn helpers() {
        assert!(is_125(0.001) && is_125(20.0) && is_125(5e4) && !is_125(3.0));
        assert_eq!(parse_si("1.000E+6"), Some(1e6));
        assert_eq!(parse_si("250M"), Some(250e6));
        assert_eq!(parse_si("1G"), Some(1e9));
        assert_eq!(parse_bandwidth("OFF"), Some(BandwidthLimit::Full));
    }

    /// Every write and query after the first `skip` entries.
    fn sent(d: &Rigol<Fake>, skip: usize) -> Vec<&str> {
        d.t.writes()[skip..].to_vec()
    }

    fn is_unsupported<T: std::fmt::Debug>(r: Result<T>) -> bool {
        matches!(r, Err(Error::Unsupported { .. }))
    }

    fn is_invalid<T: std::fmt::Debug>(r: Result<T>) -> bool {
        matches!(r, Err(Error::InvalidArgument(_)))
    }

    #[test]
    fn features_per_family() {
        let f = features(Family::Dho1000);
        assert!(f.contains(Feature::PulseWidthTrigger) && f.contains(Feature::SlewRateTrigger));
        assert!(f.contains(Feature::SetupTransfer) && !f.contains(Feature::DigitalChannels));
        let f = features(Family::Mso5000);
        assert!(!f.contains(Feature::PulseWidthTrigger) && f.contains(Feature::DigitalChannels));
        assert!(!features(Family::Mso8000).contains(Feature::SlewRateTrigger));
        let f = features(Family::Ds1000z);
        assert!(!f.contains(Feature::TimeoutTrigger) && !f.contains(Feature::SetupSlots));
        assert!(f.contains(Feature::Segmented));
        assert!(!features(Family::Ds2000a).contains(Feature::Segmented));
        assert!(
            Family::ALL
                .iter()
                .all(|&f| !features(f).contains(Feature::References)
                    || f.vendor() != crate::Vendor::Rigol)
        );
    }

    #[tokio::test]
    async fn holdoff() {
        let fake = Fake::new().reply_seq(":TRIG:HOLD?", ["1.000000E-06", "8.000000E-09"]);
        let mut d = driver("DHO1204", fake);
        d.set_trigger_holdoff(Some(1e-6)).await.unwrap();
        d.set_trigger_holdoff(None).await.unwrap();
        assert_eq!(
            d.t.writes(),
            [
                ":TRIG:HOLD 0.000001",
                "SYST:ERR?",
                ":TRIG:HOLD 0.000000008",
                "SYST:ERR?"
            ]
        );
        assert_eq!(d.trigger_holdoff().await.unwrap(), Some(1e-6));
        assert_eq!(d.trigger_holdoff().await.unwrap(), None, "minimum = off");
        let mut z = driver("DS1104Z", Fake::new());
        z.set_trigger_holdoff(None).await.unwrap();
        assert_eq!(z.t.writes()[0], ":TRIG:HOLD 0.000000016");
    }

    #[tokio::test]
    async fn pulse_trigger_per_style() {
        // Plain style with :POLarity (DHO).
        let mut d = driver("DHO1204", Fake::new());
        let p = PulseWidthTrigger::new(
            TriggerSource::Channel(2),
            0.5,
            Polarity::Negative,
            TimeCondition::GreaterThan(1e-6),
        );
        d.set_trigger(&Trigger::PulseWidth(p)).await.unwrap();
        assert_eq!(
            d.t.writes(),
            [
                ":TRIG:MODE PULS",
                ":TRIG:PULS:SOUR CHAN2",
                ":TRIG:PULS:POL NEG",
                ":TRIG:PULS:WHEN GRE",
                ":TRIG:PULS:LWID 0.000001",
                ":TRIG:PULS:LEV 0.5",
                "SYST:ERR?",
            ]
        );
        // DS1000Z: sign in :WHEN, one :WIDTh; digital source has no level.
        let mut z = driver("MSO1104Z", Fake::new());
        let p = PulseWidthTrigger::new(
            TriggerSource::Digital(3),
            0.0,
            Polarity::Positive,
            TimeCondition::LessThan(2e-6),
        );
        z.set_trigger(&Trigger::PulseWidth(p)).await.unwrap();
        assert_eq!(
            z.t.writes(),
            [
                ":TRIG:MODE PULS",
                ":TRIG:PULS:SOUR D3",
                ":TRIG:PULS:WHEN PLES",
                ":TRIG:PULS:WIDT 0.000002",
                "SYST:ERR?",
            ]
        );
        // DS2000A range: lower first when it is below the current upper.
        let mut a = driver("DS2202A", Fake::new().reply(":TRIG:PULS:UWID?", "2.0e-6"));
        let p = PulseWidthTrigger::new(
            TriggerSource::External,
            1.0,
            Polarity::Negative,
            TimeCondition::Within {
                min: 1e-6,
                max: 3e-6,
            },
        );
        a.set_trigger(&Trigger::PulseWidth(p)).await.unwrap();
        assert_eq!(
            sent(&a, 2),
            [
                ":TRIG:PULS:WHEN NGL",
                ":TRIG:PULS:UWID?",
                ":TRIG:PULS:LWID 0.000001",
                ":TRIG:PULS:UWID 0.000003",
                ":TRIG:PULS:LEV 1",
                "SYST:ERR?",
            ]
        );

        // Rejections, nothing sent.
        let ok = TimeCondition::GreaterThan(1e-6);
        let mut m5 = driver("MSO5074", Fake::new());
        let p = PulseWidthTrigger::new(TriggerSource::Channel(1), 0.0, Polarity::Positive, ok);
        assert!(is_unsupported(
            m5.set_trigger(&Trigger::PulseWidth(p)).await
        ));
        let mut d = driver("DHO1204", Fake::new());
        let either = PulseWidthTrigger {
            polarity: Polarity::Either,
            ..p
        };
        assert!(is_invalid(
            d.set_trigger(&Trigger::PulseWidth(either)).await
        ));
        let outside = PulseWidthTrigger {
            width: TimeCondition::Outside {
                min: 1e-6,
                max: 2e-6,
            },
            ..p
        };
        assert!(is_invalid(
            d.set_trigger(&Trigger::PulseWidth(outside)).await
        ));
        let digital = PulseWidthTrigger {
            source: TriggerSource::Digital(0),
            ..p
        };
        assert!(is_unsupported(
            d.set_trigger(&Trigger::PulseWidth(digital)).await
        ));
        assert!(m5.t.writes().is_empty() && d.t.writes().is_empty());
    }

    #[tokio::test]
    async fn pulse_trigger_get() {
        let fake = Fake::new()
            .reply(":TRIG:MODE?", "PULS")
            .reply(":TRIG:PULS:SOUR?", "CHAN1")
            .reply(":TRIG:PULS:LEV?", "2.500000E-01")
            .reply(":TRIG:PULS:WHEN?", "NGL")
            .reply(":TRIG:PULS:LWID?", "1.000000E-06")
            .reply(":TRIG:PULS:UWID?", "3.000000E-06");
        let t = driver("DS2202A", fake).trigger().await.unwrap();
        assert_eq!(
            t,
            Trigger::PulseWidth(PulseWidthTrigger::new(
                TriggerSource::Channel(1),
                0.25,
                Polarity::Negative,
                TimeCondition::Within {
                    min: 1e-6,
                    max: 3e-6
                },
            ))
        );
        let fake = Fake::new()
            .reply(":TRIG:MODE?", "PULS")
            .reply(":TRIG:PULS:SOUR?", "D9")
            .reply(":LA:POD2:THR?", "1.400000E+00")
            .reply(":TRIG:PULS:WHEN?", "LESS")
            .reply(":TRIG:PULS:UWID?", "2.000000E-06")
            .reply(":TRIG:PULS:POL?", "POS");
        let Trigger::PulseWidth(p) = driver("MSO8104", fake).trigger().await.unwrap() else {
            panic!()
        };
        assert_eq!(p.source, TriggerSource::Digital(9));
        assert_eq!((p.level, p.polarity), (1.4, Polarity::Positive));
        assert_eq!(p.width, TimeCondition::LessThan(2e-6));
    }

    #[tokio::test]
    async fn runt_trigger() {
        let mut d = driver("MSO5074", Fake::new().reply(":TRIG:RUNT:ALEV?", "0.0"));
        let r = RuntTrigger::new(TriggerSource::Channel(1), 0.5, 2.5, Polarity::Positive)
            .width(TimeCondition::GreaterThan(5e-8));
        d.set_trigger(&Trigger::Runt(r)).await.unwrap();
        assert_eq!(
            d.t.writes(),
            [
                ":TRIG:MODE RUNT",
                ":TRIG:RUNT:SOUR CHAN1",
                ":TRIG:RUNT:POL POS",
                ":TRIG:RUNT:WHEN GRE",
                ":TRIG:RUNT:WLOW 0.00000005",
                ":TRIG:RUNT:ALEV?",
                ":TRIG:RUNT:ALEV 2.5",
                ":TRIG:RUNT:BLEV 0.5",
                "SYST:ERR?",
            ]
        );
        let fake = Fake::new()
            .reply(":TRIG:MODE?", "RUNT")
            .reply(":TRIG:RUNT:SOUR?", "CHAN3")
            .reply(":TRIG:RUNT:POL?", "NEG")
            .reply(":TRIG:RUNT:WHEN?", "NONE")
            .reply(":TRIG:RUNT:ALEV?", "2.0")
            .reply(":TRIG:RUNT:BLEV?", "-1.0");
        let t = driver("DS1104Z", fake).trigger().await.unwrap();
        assert_eq!(
            t,
            Trigger::Runt(RuntTrigger::new(
                TriggerSource::Channel(3),
                -1.0,
                2.0,
                Polarity::Negative
            ))
        );
        let mut d = driver("DS1104Z", Fake::new());
        let either = RuntTrigger::new(TriggerSource::Channel(1), 0.0, 1.0, Polarity::Either);
        assert!(is_invalid(d.set_trigger(&Trigger::Runt(either)).await));
        let swapped = RuntTrigger::new(TriggerSource::Channel(1), 1.0, 0.0, Polarity::Positive);
        assert!(is_invalid(d.set_trigger(&Trigger::Runt(swapped)).await));
        let ext = RuntTrigger::new(TriggerSource::External, 0.0, 1.0, Polarity::Positive);
        assert!(is_invalid(d.set_trigger(&Trigger::Runt(ext)).await));
        assert!(d.t.writes().is_empty());
    }

    #[tokio::test]
    async fn timeout_trigger() {
        let mut d = driver("DS70504", Fake::new());
        let t = TimeoutTrigger::new(TriggerSource::Channel(4), -0.2, LevelState::Low, 1e-3);
        d.set_trigger(&Trigger::Timeout(t)).await.unwrap();
        assert_eq!(
            d.t.writes(),
            [
                ":TRIG:MODE TIM",
                ":TRIG:TIM:SOUR CHAN4",
                ":TRIG:TIM:SLOP NEG",
                ":TRIG:TIM:TIME 0.001",
                ":TRIG:TIM:LEV -0.2",
                "SYST:ERR?",
            ]
        );
        let fake = Fake::new()
            .reply(":TRIG:MODE?", "TIM")
            .reply(":TRIG:TIM:SOUR?", "CHAN4")
            .reply(":TRIG:TIM:LEV?", "-2.000000E-01")
            .reply(":TRIG:TIM:SLOP?", "RFAL")
            .reply(":TRIG:TIM:TIME?", "1.000000E-03");
        let got = driver("DS70504", fake).trigger().await.unwrap();
        assert_eq!(
            got,
            Trigger::Timeout(TimeoutTrigger {
                state: LevelState::Either,
                ..t
            })
        );
        // DS1000Z has no timeout level.
        let mut z = driver("DS1104Z", Fake::new());
        assert!(is_unsupported(z.set_trigger(&Trigger::Timeout(t)).await));
        assert!(z.t.writes().is_empty());
    }

    #[tokio::test]
    async fn window_trigger() {
        let mut d = driver("DS8104-R", Fake::new().reply(":TRIG:WIND:ALEV?", "3.0"));
        let w = WindowTrigger::new(TriggerSource::Channel(2), -1.0, 1.0, WindowCondition::Exit);
        d.set_trigger(&Trigger::Window(w)).await.unwrap();
        assert_eq!(
            d.t.writes(),
            [
                ":TRIG:MODE WIND",
                ":TRIG:WIND:SOUR CHAN2",
                ":TRIG:WIND:SLOP RFAL",
                ":TRIG:WIND:POS EXIT",
                ":TRIG:WIND:ALEV?",
                ":TRIG:WIND:BLEV -1",
                ":TRIG:WIND:ALEV 1",
                "SYST:ERR?",
            ]
        );
        let fake = Fake::new()
            .reply(":TRIG:MODE?", "WIND")
            .reply(":TRIG:WIND:SOUR?", "CHAN2")
            .reply_seq(":TRIG:WIND:POS?", ["ENTER", "TIME"])
            .reply(":TRIG:WIND:ALEV?", "1.0")
            .reply(":TRIG:WIND:BLEV?", "-1.0");
        let mut d = driver("DS1104Z", fake);
        assert_eq!(
            d.trigger().await.unwrap(),
            Trigger::Window(WindowTrigger {
                condition: WindowCondition::Enter,
                ..w
            })
        );
        assert!(is_unsupported(d.trigger().await), "position TIME");
    }

    #[tokio::test]
    async fn slew_rate_trigger() {
        let mut d = driver("DHO924S", Fake::new().reply(":TRIG:SLOP:ALEV?", "0.0"));
        let s = SlewRateTrigger::new(
            TriggerSource::Channel(1),
            0.2,
            1.8,
            Slope::Falling,
            TimeCondition::LessThan(1e-8),
        );
        d.set_trigger(&Trigger::SlewRate(s)).await.unwrap();
        assert_eq!(
            d.t.writes(),
            [
                ":TRIG:MODE SLOP",
                ":TRIG:SLOP:SOUR CHAN1",
                ":TRIG:SLOP:POL NEG",
                ":TRIG:SLOP:WHEN LESS",
                ":TRIG:SLOP:TUPP 0.00000001",
                ":TRIG:SLOP:WIND TAB",
                ":TRIG:SLOP:ALEV?",
                ":TRIG:SLOP:ALEV 1.8",
                ":TRIG:SLOP:BLEV 0.2",
                "SYST:ERR?",
            ]
        );
        let fake = Fake::new()
            .reply(":TRIG:MODE?", "SLOP")
            .reply(":TRIG:SLOP:SOUR?", "CHAN1")
            .reply(":TRIG:SLOP:WHEN?", "NLES")
            .reply(":TRIG:SLOP:TIME?", "1.000000e-08")
            .reply(":TRIG:SLOP:ALEV?", "1.8")
            .reply(":TRIG:SLOP:BLEV?", "0.2");
        assert_eq!(
            driver("DS1104Z", fake).trigger().await.unwrap(),
            Trigger::SlewRate(s)
        );
        let mut m8 = driver("MSO8104", Fake::new());
        assert!(is_unsupported(m8.set_trigger(&Trigger::SlewRate(s)).await));
        let mut d = driver("DHO924S", Fake::new());
        let either = SlewRateTrigger {
            slope: Slope::Either,
            ..s
        };
        assert!(is_invalid(d.set_trigger(&Trigger::SlewRate(either)).await));
        assert!(m8.t.writes().is_empty() && d.t.writes().is_empty());
    }

    #[tokio::test]
    async fn digital_edge_trigger() {
        let mut d = driver("MSO5074", Fake::new());
        let e = EdgeTrigger::new(TriggerSource::Digital(12), 0.0, Slope::Rising);
        d.set_trigger(&Trigger::Edge(e)).await.unwrap();
        assert_eq!(
            d.t.writes(),
            [
                ":TRIG:MODE EDGE",
                ":TRIG:EDGE:SOUR D12",
                ":TRIG:EDGE:SLOP POS",
                "SYST:ERR?"
            ]
        );
        let fake = Fake::new()
            .reply(":TRIG:MODE?", "EDGE")
            .reply(":TRIG:EDGE:SOUR?", "D12")
            .reply(":TRIG:EDGE:SLOP?", "POS")
            .reply(":LA:POD2:THR?", "3.300000E0");
        let got = driver("MSO5074", fake).trigger().await.unwrap();
        assert_eq!(got, Trigger::Edge(EdgeTrigger { level: 3.3, ..e }));
        // DS models, D16 and coupling on a digital source are refused.
        let mut ds = driver("DS1104Z", Fake::new());
        assert!(is_unsupported(ds.set_trigger(&Trigger::Edge(e)).await));
        let mut m = driver("MSO5074", Fake::new());
        let d16 = EdgeTrigger::new(TriggerSource::Digital(16), 0.0, Slope::Rising);
        assert!(is_invalid(m.set_trigger(&Trigger::Edge(d16)).await));
        let coupled = e.coupling(TriggerCoupling::Ac);
        assert!(is_invalid(m.set_trigger(&Trigger::Edge(coupled)).await));
        assert!(ds.t.writes().is_empty() && m.t.writes().is_empty());
    }

    #[tokio::test]
    async fn arithmetic_math() {
        let mut d = driver("MSO5074", Fake::new());
        let f = MathFunction::Subtract(Source::Channel(1), Source::Reference(3));
        d.set_math(2, Some(&f)).await.unwrap();
        d.set_math(4, None).await.unwrap();
        assert_eq!(
            d.t.writes(),
            [
                ":MATH2:OPER SUBT",
                ":MATH2:SOUR1 CHAN1",
                ":MATH2:SOUR2 REF3",
                ":MATH2:DISP ON",
                "SYST:ERR?",
                ":MATH4:DISP OFF",
                "SYST:ERR?",
            ]
        );
        let fake = Fake::new()
            .reply(":MATH2:DISP?", "1")
            .reply(":MATH2:OPER?", "SUBT")
            .reply(":MATH2:SOUR1?", "CHAN1")
            .reply(":MATH2:SOUR2?", "REF3")
            .reply(":MATH3:DISP?", "0");
        let mut d = driver("MSO5074", fake);
        assert_eq!(d.math(2).await.unwrap(), Some(f));
        assert_eq!(d.math(3).await.unwrap(), None);

        // DS2000A: :CALCulate tree.
        let mut a = driver("DS2302A", Fake::new());
        let f = MathFunction::Multiply(Source::Channel(1), Source::Channel(2));
        a.set_math(1, Some(&f)).await.unwrap();
        assert_eq!(
            a.t.writes(),
            [
                ":CALC:MODE MULT",
                ":CALC:MULT:SA CHAN1",
                ":CALC:MULT:SB CHAN2",
                "SYST:ERR?"
            ]
        );
        let fake = Fake::new()
            .reply(":CALC:MODE?", "SUB")
            .reply(":CALC:SUB:SA?", "CHAN2")
            .reply(":CALC:SUB:SB?", "CHAN1");
        assert_eq!(
            driver("DS2302A", fake).math(1).await.unwrap(),
            Some(MathFunction::Subtract(
                Source::Channel(2),
                Source::Channel(1)
            ))
        );

        // DS1000Z: one MATH, no reference sources; operators not mapped.
        let mut z = driver("DS1104Z", Fake::new());
        assert!(is_invalid(z.set_math(2, Some(&f)).await));
        let r = MathFunction::Add(Source::Channel(1), Source::Reference(1));
        assert!(is_invalid(z.set_math(1, Some(&r)).await));
        assert!(z.t.writes().is_empty());
        let fake = Fake::new()
            .reply(":MATH:DISP?", "1")
            .reply(":MATH:OPER?", "INTG");
        assert!(is_unsupported(driver("DS1104Z", fake).math(1).await));
    }

    #[tokio::test]
    async fn fft_math() {
        // Span as start/end around the current centre.
        let fake = Fake::new()
            .reply(":MATH1:FFT:HCEN?", "5.000000E+06")
            .reply(":MATH1:FFT:FREQ:END?", "1.000000E+07");
        let mut d = driver("DHO4804", fake);
        let fft = FftConfig::new(Source::Channel(3))
            .window(FftWindow::FlatTop)
            .unit(SpectrumUnit::Linear)
            .span(2e6);
        d.set_math(1, Some(&MathFunction::Fft(fft))).await.unwrap();
        assert_eq!(
            d.t.writes(),
            [
                ":MATH1:OPER FFT",
                ":MATH1:FFT:SOUR CHAN3",
                ":MATH1:FFT:WIND FLAT",
                ":MATH1:FFT:UNIT VRMS",
                ":MATH1:FFT:HCEN?",
                ":MATH1:FFT:FREQ:END?",
                ":MATH1:FFT:FREQ:STAR 4000000",
                ":MATH1:FFT:FREQ:END 6000000",
                ":MATH1:DISP ON",
                "SYST:ERR?",
            ]
        );
        let fake = Fake::new()
            .reply(":MATH1:DISP?", "ON")
            .reply(":MATH1:OPER?", "FFT")
            .reply(":MATH1:FFT:SOUR?", "CHAN3")
            .reply(":MATH1:FFT:WIND?", "FLAT")
            .reply(":MATH1:FFT:UNIT?", "VRMS")
            .reply(":MATH1:FFT:HCEN?", "5.000000E+06")
            .reply(":MATH1:FFT:FREQ:STAR?", "4.000000E+06")
            .reply(":MATH1:FFT:FREQ:END?", "6.000000E+06");
        let got = driver("DHO4804", fake).math(1).await.unwrap();
        assert_eq!(got, Some(MathFunction::Fft(fft.center(5e6))));

        // DS1000Z: centre only; DS2000A: no flat top.
        let mut z = driver("DS1104Z", Fake::new());
        let f = FftConfig::new(Source::Channel(1))
            .window(FftWindow::Hann)
            .center(1e6);
        z.set_math(1, Some(&MathFunction::Fft(f))).await.unwrap();
        assert_eq!(
            z.t.writes(),
            [
                ":MATH:OPER FFT",
                ":MATH:FFT:SOUR CHAN1",
                ":MATH:FFT:WIND HANN",
                ":MATH:FFT:HCEN 1000000",
                ":MATH:DISP ON",
                "SYST:ERR?",
            ]
        );
        let mut z = driver("DS1104Z", Fake::new());
        assert!(is_unsupported(
            z.set_math(1, Some(&MathFunction::Fft(f.span(1e6)))).await
        ));
        let mut a = driver("DS2302A", Fake::new());
        let flat = MathFunction::Fft(f.window(FftWindow::FlatTop));
        assert!(is_invalid(a.set_math(1, Some(&flat)).await));
        let math_src = MathFunction::Fft(FftConfig::new(Source::Math(1)));
        assert!(is_invalid(a.set_math(1, Some(&math_src)).await));
        assert!(z.t.writes().is_empty() && a.t.writes().is_empty());
    }

    #[tokio::test]
    async fn spectrum_from_math_preamble() {
        let fake = Fake::new()
            .reply(":MATH2:OPER?", "FFT")
            .reply(":MATH2:FFT:UNIT?", "DB")
            .reply(
                ":WAV:PRE?",
                "0,0,3,1,1.000000E+03,0.000000E+00,0,1.000000E-01,0,127",
            )
            .reply(":WAV:DATA?", &block("\u{7f}\u{7e}\u{7d}"));
        let mut d = driver("MSO8104", fake);
        let s = d.read_spectrum(2).await.unwrap();
        assert_eq!((s.f0, s.df, s.unit), (0.0, 1e3, SpectrumUnit::Dbv));
        assert_eq!(s.source, Source::Math(2));
        assert_eq!(s.len(), 3);
        assert!((s.values[1] + 0.1).abs() < 1e-12);
        assert_eq!(
            sent(&d, 2)[..3],
            [":WAV:SOUR MATH2", ":WAV:MODE NORM", ":WAV:FORM BYTE"]
        );
        let fake = Fake::new()
            .reply(":CALC:MODE?", "ADD")
            .reply(":CALC:FFT:VSM?", "DB");
        assert!(is_invalid(driver("DS2302A", fake).read_spectrum(1).await));
    }

    #[tokio::test]
    async fn digital_channels() {
        let mut d = driver("MSO5074", Fake::new());
        let c = DigitalConfig::new().enabled(true).threshold(1.65);
        d.configure_digital(9, &c).await.unwrap();
        assert_eq!(
            d.t.writes(),
            [
                ":LA:POD2:THR 1.65",
                ":LA:STAT ON",
                ":LA:DIG:DISP D9,ON",
                "SYST:ERR?"
            ]
        );
        let mut m = driver("MHO5104", Fake::new());
        m.configure_digital(5, &c.clone().enabled(false))
            .await
            .unwrap();
        assert_eq!(
            m.t.writes(),
            [":LA:POD2:THR 1.65", ":LA:DIG:ENAB D5,OFF", "SYST:ERR?"]
        );
        let mut z = driver("MSO1104Z", Fake::new());
        z.configure_digital(0, &DigitalConfig::new().enabled(true))
            .await
            .unwrap();
        assert_eq!(
            z.t.writes(),
            [":LA:STAT ON", ":LA:DIG0:DISP ON", "SYST:ERR?"]
        );

        let fake = Fake::new()
            .reply(":LA:STAT?", "1")
            .reply(":LA:DIG:DISP? D9", "1")
            .reply(":LA:POD2:THR?", "1.650000E+00");
        let got = driver("MSO8104", fake).digital(9).await.unwrap();
        assert_eq!(got, c);

        // DS model of an MSO family, family without LA, D16.
        assert!(is_unsupported(
            driver("DS1104Z", Fake::new())
                .configure_digital(0, &c)
                .await
        ));
        assert!(is_unsupported(
            driver("DHO1204", Fake::new()).digital(0).await
        ));
        assert!(is_unsupported(
            driver("DHO804", Fake::new()).digital(0).await
        ));
        assert!(is_invalid(driver("MSO5074", Fake::new()).digital(16).await));
    }

    #[tokio::test]
    async fn reads_digital_bits() {
        // RAW: one byte per point for D8..D15; D10 is bit 2.
        let fake = Fake::new()
            .reply(":TRIG:STAT?", "STOP")
            .reply(":WAV:PRE?", "0,2,3,1,1e-9,-1e-6,0,1,0,0")
            .reply(":WAV:DATA?", &block("\u{4}\u{0}\u{7}"));
        let mut d = driver("MSO5074", fake);
        let wf = d.read_waveform(Source::Digital(10)).await.unwrap();
        assert_eq!(wf.values, [1.0, 0.0, 1.0]);
        assert_eq!((wf.t0, wf.dt), (-1e-6, 1e-9));
        assert_eq!(
            sent(&d, 1)[..3],
            [":WAV:SOUR D10", ":WAV:MODE RAW", ":WAV:FORM BYTE"]
        );
        // DHO900 reads digital as BYTE although analog is WORD; NORMal =
        // status of the channel.
        let fake = Fake::new()
            .reply(":TRIG:STAT?", "WAIT")
            .reply(":WAV:PRE?", "0,0,2,1,1e-9,0,0,1,0,0")
            .reply(":WAV:DATA?", &block("\u{1}\u{0}"));
        let wf = driver("DHO924", fake)
            .read_waveform(Source::Digital(3))
            .await
            .unwrap();
        assert_eq!(wf.values, [1.0, 0.0]);
        // DS2000A: LA as words, bit n.
        let fake = Fake::new()
            .reply(":TRIG:STAT?", "STOP")
            .reply(":WAV:PRE?", "1,2,2,1,1e-9,0,0,1,0,0")
            .reply(":WAV:DATA?", &block("\u{0}\u{2}\u{7f}\u{0}"));
        let mut a = driver("MSO2302A", fake);
        let wf = a.read_waveform(Source::Digital(9)).await.unwrap();
        assert_eq!(wf.values, [1.0, 0.0]);
        assert!(a.t.writes().contains(&":WAV:SOUR LA"));
        assert!(is_unsupported(
            driver("DS2302A", Fake::new())
                .read_waveform(Source::Digital(0))
                .await
        ));
    }

    #[tokio::test]
    async fn segments() {
        let mut d = driver("MSO5074", Fake::new());
        d.configure_segments(Some(500)).await.unwrap();
        d.configure_segments(None).await.unwrap();
        assert_eq!(
            d.t.writes(),
            [
                ":REC:ENAB ON",
                ":REC:FRAM 500",
                "SYST:ERR?",
                ":REC:ENAB OFF",
                "SYST:ERR?"
            ]
        );
        let fake = Fake::new()
            .reply(":REC:WREC:ENAB?", "1")
            .reply(":REC:WREC:FRAM?", "1000");
        assert_eq!(
            driver("DHO1204", fake).segments().await.unwrap(),
            Some(1000)
        );
        let fake = Fake::new().reply(":FUNC:WREC:ENAB?", "0");
        assert_eq!(driver("DS1104Z", fake).segments().await.unwrap(), None);

        let fake = Fake::new()
            .reply(":TRIG:STAT?", "STOP")
            .reply(":WAV:PRE?", "0,2,1,1,1e-9,0,0,1e-2,0,127")
            .reply(":WAV:DATA?", &block("\u{7f}"));
        let mut z = driver("DS1104Z", fake);
        z.read_segment(Source::Channel(1), 3).await.unwrap();
        assert_eq!(
            sent(&z, 0)[..3],
            [":FUNC:WREP:FCUR 3", "SYST:ERR?", ":TRIG:STAT?"]
        );

        assert!(is_invalid(
            driver("DS1104Z", Fake::new())
                .read_segment(Source::Channel(1), 0)
                .await
        ));
        assert!(is_invalid(
            driver("DS1104Z", Fake::new())
                .configure_segments(Some(0))
                .await
        ));
        assert!(is_unsupported(
            driver("DS2302A", Fake::new())
                .configure_segments(Some(5))
                .await
        ));
    }

    #[tokio::test]
    async fn setups() {
        let fake = Fake::new().reply_bytes(":SYST:SET?", b"#9000000005a=1\nb".to_vec());
        let mut d = driver("DS7054", fake);
        d.save_setup(3).await.unwrap();
        d.recall_setup(49).await.unwrap();
        let s = d.setup().await.unwrap();
        assert_eq!(s, b"a=1\nb");
        d.restore_setup(&s).await.unwrap();
        assert_eq!(
            d.t.writes(),
            [
                "*SAV 3",
                "SYST:ERR?",
                "*RCL 49",
                "SYST:ERR?",
                ":SYST:SET?",
                ":SYST:SET #9000000005a=1\nb",
                "SYST:ERR?",
            ]
        );
        assert!(is_invalid(d.save_setup(50).await));
        let mut z = driver("DS1104Z", Fake::new());
        assert!(is_unsupported(z.save_setup(1).await));
        // Binary DS1000Z setups go back unchanged.
        z.restore_setup(&[0xff, 0xfe]).await.unwrap();
        assert_eq!(z.t.writes()[0], ":SYST:SET #9000000002\u{fffd}\u{fffd}");
        let mut z = driver("DS1104Z", Fake::new());
        assert!(is_unsupported(
            z.save_reference(Source::Channel(1), 1).await
        ));
        assert!(z.t.writes().is_empty());
    }

    #[test]
    fn digital_feature_follows_the_model() {
        assert!(driver("MSO1104Z", Fake::new()).supports(Feature::DigitalChannels));
        assert!(!driver("DS1104Z", Fake::new()).supports(Feature::DigitalChannels));
        assert!(
            Family::Ds1000z
                .features()
                .contains(Feature::DigitalChannels)
        );
    }
}
