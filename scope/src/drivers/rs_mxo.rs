//! Rohde & Schwarz MXO / RTO dialect: MXO 3, MXO 4, MXO 5, MXO 5C, RTO6, RTP.
//!
//! Commands from the remote-control chapters of the MXO 4 user manual (en_20,
//! chapter 18), checked against MXO 3 (en_08), MXO 5 (en_15) and MXO 5C
//! (en_13), and from the RTO6 (en_14, chapter 27) and RTP (RTP1803 en_10,
//! RTP1320 en_21, chapter 26) manuals. Both lines share run control, timebase,
//! channel, waveform and measurement commands; they differ in the trigger
//! tree, the acquisition mode and a few channel settings, so one driver
//! branches on [`Line`]:
//!
//! | | MXO | RTO6 / RTP |
//! |---|---|---|
//! | trigger | `TRIG:EVEN1:SOUR C1`, `TRIG:EVEN1:LEV1`, `TRIG:EVEN1:EDGE:SLOP` | `TRIG1:SOUR CHAN1`, `TRIG1:LEV1`, `TRIG1:EDGE:SLOP` |
//! | external trigger | level `TRIG:ANED:LEV`, slope `EDGE:SLOP` | level `TRIG1:LEV5`, slope `TRIG1:ANED:SLOP` |
//! | line trigger | yes | RTP only (`TRIG1:POW:SLOP`); not on RTO6 |
//! | channel trigger filter | `TRIG:FILT OFF\|LFR\|RFR` | RTO6 `TRIG:COUP OFF\|RFR`; none on RTP |
//! | acquisition mode | `ACQ:TYPE SAMP\|PDET\|ENV\|AVER` | `CHAN1:TYPE` + `CHAN1:ARIT` (coupled by `ACQ:CDTA ON`) |
//! | record length | `ACQ:POIN:MODE MAN` + `ACQ:POIN` | `ACQ:POIN:AUTO RECL` + `ACQ:POIN` |
//! | bandwidth | `B20 … B1G5` per model; `CHAN:BAND?` answers in Hz | RTO6 `FULL\|B800\|B200\|B20`; RTP `FULL` only |
//! | ground coupling | no | `CHAN:GND ON` |
//! | measurement source | `C1`, `M1`, `R1` | `C1W1`, `M1`, `R1`; needs `MEAS:CAT AMPT` |
//! | screenshot | `HCOP:DATA?` (PNG only) | to file, then `MMEM:DATA?` |
//! | timing triggers | `TRIG:EVEN1:WIDT:…`, `TRIG:EVEN1:LEV1:RUNT:LOW` | `TRIG1:WIDT:…`, `TRIG1:LEV1:RUNT:LOW` |
//! | digital trigger | same tree, source `D0`…`D15` | `TRIG1:SOUR D0` + `TRIG1:PAR:…` tree |
//! | FFT | spectrum `CALC:SPEC<n>` (1–4), next to math | math `CALC:MATH<n> 'fftmag(Ch1Wfm1)'` + `CALC:MATH<n>:FFT:…` |
//! | math sources | `C1`, `M1`, `R1` | `Ch1Wfm1`, `Math1`, `Ref1` |
//! | digital channels | `DIG<n>:STAT`, data per `FORM` | `DIG<n>:DISP`, data always ASCII |
//! | history | `ACQ:HIST:STAT`, `ACQ:HIST:CURR` | `CHAN<n>:HIST:STAT`, `CHAN<n>:HIST:CURR` |
//!
//! Shared: holdoff `TRIG:HOLD:MODE`/`TIME` (the RTO suffix may be omitted),
//! fast segmentation `ACQ:SEGM:STAT` + `ACQ:COUN`, setups `*SAV`/`*RCL` and
//! `MMEM:SAV`/`MMEM:RCL` via a file, references `REFC<n>:SOUR` + `UPD`.
//!
//! Facts the conversions rely on:
//! - `TIM:HOR:POS` is the time of the reference point relative to the
//!   trigger; `TIM:REF` places the reference point in % of the
//!   `TIM:DIV?` divisions (MXO: always 10; RTO: 4 to 20).
//! - `CHAN<n>:DATA:HEAD?` returns `XStart,XStop,points,values per sample`,
//!   XStop being the time of the *last* sample (MXO 4 example:
//!   `-1E-07,9.98E-08,1000,1`). Without arguments `CHAN<n>:DATA?` returns the
//!   complete record.
//! - `FORM REAL,32` gives an IEEE 488.2 block of 32-bit floats in physical
//!   units; byte order from `FORM:BORD`. On RTO/RTP the data also carries
//!   X values unless `EXP:WAV:INCX OFF`, and other channels unless
//!   `EXP:WAV:MULT OFF`.
//! - `CHAN:COUP DC` is 50 Ω, `DCL` (DCLimit) 1 MΩ DC, `AC` 1 MΩ AC.
//! - `STAT:OPER:COND?` bit 4 (MEASuring) is set while an acquisition runs and
//!   always in continuous mode, on both lines.
//! - `*OPC` after `SING` sets ESR bit 0 when the acquisition is done (the
//!   RTO6 programming examples use `SING;*OPC?`). Waiting polls `*ESR?`
//!   instead of blocking in `*OPC?`, see [`Oscilloscope::wait_for_acquisition`].
//!
//! Not verified on hardware yet.

use std::time::Duration;

use async_trait::async_trait;
use lxi_transport::{ScpiExt, ScpiTransport};

use crate::{
    AcquisitionConfig, AcquisitionMode, BandwidthLimit, ChannelConfig, Coupling, DigitalConfig,
    EdgeTrigger, Error, Family, Feature, Features, FftConfig, FftWindow, ImageFormat, Impedance,
    LevelState, MathFunction, Measurement, Oscilloscope, Polarity, PulseWidthTrigger, Result,
    RunState, RuntTrigger, ScopeInfo, SlewRateTrigger, Slope, Source, Spectrum, SpectrumUnit,
    TimeCondition, TimebaseConfig, TimeoutTrigger, Trigger, TriggerCoupling, TriggerSource,
    TriggerSweep, Waveform, WindowCondition, WindowTrigger,
};

/// Measurement place used by [`Oscilloscope::measure`]. MXO has 16 or 24
/// places, RTO/RTP 10; place 8 exists everywhere. It is switched off again
/// afterwards.
const MEAS_PLACE: u8 = 8;
/// Poll interval while waiting for an acquisition.
const POLL: Duration = Duration::from_millis(20);
/// The instrument reports an invalid measurement as 9.91E37 (SCPI NaN).
const SCPI_NAN: f64 = 9.9e37;
/// `STAT:OPER:COND?` bit 4: acquisition running.
const MEASURING: u32 = 1 << 4;
/// Screenshot file on RTO/RTP; the directory is the one of the manual's
/// screenshot example (RTO6 en_14, 27.3.5.1).
const SCREENSHOT_FILE: &str = r"C:\Temp\lxi_scope_screenshot";
/// Temporary saveset file for [`Oscilloscope::setup`]: the MXO user data
/// folder (MXO4 l.20564) and the RTO directory of [`SCREENSHOT_FILE`].
const SETUP_FILE_MXO: &str = "/home/storage/userData/lxi_scope_setup.set";
const SETUP_FILE_RTO: &str = r"C:\Temp\lxi_scope_setup.dfl";
/// Spectra on MXO: `CALC:SPEC<sp>`, 1 to 4 (MXO4 l.56886).
const MXO_SPECTRA: u8 = 4;
/// Digital channels D0..D15 (MXO4 l.47830, RTO6 l.71557).
const DIGITAL_MAX: u8 = 15;
/// `*SAV`/`*RCL` memories, the range of `MMEM:STOR:STAT` (MXO4 l.52934, RTO6 l.86452).
const SETUP_SLOTS: std::ops::RangeInclusive<u8> = 1..=99;
/// `ACQ:COUN` range (MXO4 l.45730).
const MAX_SEGMENTS: u32 = 16_777_215;
/// Range keywords for less / greater / within / outside of the width, runt,
/// interval and window time conditions (MXO4 l.48181, RTO6 l.71829).
const WIDTH_RANGES: [&str; 4] = ["SHOR", "LONG", "WITH", "OUTS"];
/// The same for the slew-rate trigger (MXO4 l.48714, RTO6 l.72344).
const SLEW_RANGES: [&str; 4] = ["LTH", "GTH", "INSR", "OUTR"];

/// The two command trees of this dialect.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Line {
    /// MXO 3/4/5/5C.
    Mxo,
    /// RTO6 and RTP.
    Rto,
}

pub(crate) struct RsMxo<T> {
    t: T,
    info: ScopeInfo,
    line: Line,
    /// `SING;*OPC` was sent: completion shows up as ESR bit 0.
    opc_armed: bool,
}

impl<T: ScpiTransport> RsMxo<T> {
    pub(crate) fn new(t: T, info: ScopeInfo) -> Self {
        let line = match info.family {
            Family::Rto6 | Family::Rtp => Line::Rto,
            _ => Line::Mxo,
        };
        Self {
            t,
            info,
            line,
            opc_armed: false,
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

    async fn b(&mut self, cmd: &str) -> Result<bool> {
        Ok(self.t.query_bool(cmd).await?)
    }

    /// Surface commands the instrument rejected.
    async fn check(&mut self) -> Result<()> {
        Ok(self.t.check_errors().await?)
    }

    fn parse_err(what: &str, got: &str) -> Error {
        parse_err(what, got)
    }

    fn is_rtp(&self) -> bool {
        self.info.family == Family::Rtp
    }

    /// Number of math waveforms: MXO 4 has 5 (MXO4 l.51538), MXO 3/5/5C
    /// and RTO/RTP 8 (MXO5 l.55570, RTO6 l.75343).
    fn math_max(&self) -> u8 {
        match self.info.family {
            Family::Mxo4 => 5,
            _ => 8,
        }
    }

    /// Fail with [`Error::Unsupported`] unless `feature` is listed for the family.
    fn need(&self, feature: Feature, what: &'static str) -> Result<()> {
        if features(self.info.family).contains(feature) {
            Ok(())
        } else {
            Err(self.info.unsupported(what))
        }
    }

    fn check_math(&self, n: u8) -> Result<()> {
        if (1..=self.math_max()).contains(&n) {
            Ok(())
        } else {
            Err(Error::InvalidArgument(format!(
                "math {n} does not exist on {} (1..={})",
                self.info.family,
                self.math_max()
            )))
        }
    }

    /// Digital channels need the MSO feature; D0..D15.
    fn check_digital(&self, n: u8) -> Result<()> {
        self.need(Feature::DigitalChannels, "digital channels")?;
        if n > DIGITAL_MAX {
            return Err(Error::InvalidArgument(format!(
                "digital channel D{n} does not exist (D0..=D{DIGITAL_MAX})"
            )));
        }
        Ok(())
    }

    /// SCPI node of a waveform source, e.g. `CHAN2`, `CALC:MATH1`, `REFC3`, `DIG4`.
    fn data_node(&self, source: Source) -> Result<String> {
        match source {
            Source::Channel(n) => {
                self.info.check_channel(n)?;
                Ok(format!("CHAN{n}"))
            }
            Source::Math(n) if (1..=self.math_max()).contains(&n) => Ok(format!("CALC:MATH{n}")),
            Source::Reference(n @ 1..=4) => Ok(format!("REFC{n}")),
            Source::Digital(n) => {
                self.check_digital(n)?;
                Ok(format!("DIG{n}"))
            }
            other => Err(Error::InvalidArgument(format!(
                "{other} does not exist on this family"
            ))),
        }
    }

    /// Operand of a math expression or spectrum source: MXO `C1`, `M1`,
    /// `R1` (MXO4 l.51538, l.56886); RTO `Ch1Wfm1`, `Math1`, `Ref1` (RTO6
    /// formula editor, l.11700).
    fn math_operand(&self, source: Source) -> Result<String> {
        let (mxo, rto, n) = match source {
            Source::Channel(n) => {
                self.info.check_channel(n)?;
                ("C", "Ch", n)
            }
            Source::Math(n) => {
                self.check_math(n)?;
                ("M", "Math", n)
            }
            Source::Reference(n @ 1..=4) => ("R", "Ref", n),
            other => {
                return Err(Error::InvalidArgument(format!(
                    "{other} cannot be a math source"
                )));
            }
        };
        Ok(match (self.line, source) {
            (Line::Mxo, _) => format!("{mxo}{n}"),
            (Line::Rto, Source::Channel(_)) => format!("Ch{n}Wfm1"),
            (Line::Rto, _) => format!("{rto}{n}"),
        })
    }

    fn setup_file(&self) -> &'static str {
        match self.line {
            Line::Mxo => SETUP_FILE_MXO,
            Line::Rto => SETUP_FILE_RTO,
        }
    }

    /// Trigger node for the type-specific settings of `source`: the A event,
    /// or on RTO/RTP the parallel (digital) tree `TRIG1:PAR` (RTO6 l.136524).
    fn trig_for(&self, source: TriggerSource) -> &'static str {
        match (self.line, source) {
            (Line::Rto, TriggerSource::Digital(_)) => "TRIG1:PAR",
            _ => self.trig(),
        }
    }

    /// Header and data of `node` from the last acquisition: `(t0, dt, values)`.
    /// The data is a REAL,32 block, or ASCII where the instrument ignores
    /// `FORM` (RTO6 digital channels, l.137101).
    async fn fetch(&mut self, node: &str) -> Result<(f64, f64, Vec<f64>)> {
        self.w("FORM REAL,32").await?;
        self.w("FORM:BORD LSBF").await?;
        if self.line == Line::Rto {
            self.w("EXP:WAV:INCX OFF").await?;
            self.w("EXP:WAV:MULT OFF").await?;
        }

        let header = self.q(&format!("{node}:DATA:HEAD?")).await?;
        let fields: Vec<f64> = header
            .split(',')
            .filter_map(|v| v.trim().parse().ok())
            .collect();
        let [x_start, x_stop, points, per_sample] = fields[..] else {
            return Err(Self::parse_err("DATA:HEAD?", &header));
        };
        if per_sample != 1.0 {
            return Err(self.info.unsupported("peak-detect and envelope waveforms"));
        }
        let points = points.round() as usize;

        let raw = self.t.query_bytes(&format!("{node}:DATA?")).await?;
        let values = parse_values(&raw, node, points)?;
        let dt = if points > 1 {
            (x_stop - x_start) / (points - 1) as f64
        } else {
            0.0
        };
        Ok((x_start, dt, values))
    }

    /// [`Self::fetch`] as a [`Waveform`]; digital values become 0.0/1.0.
    async fn read_node(&mut self, source: Source, node: &str) -> Result<Waveform> {
        let (t0, dt, mut values) = self.fetch(node).await?;
        if matches!(source, Source::Digital(_)) {
            values
                .iter_mut()
                .for_each(|v| *v = if *v > 0.5 { 1.0 } else { 0.0 });
        }
        Ok(Waveform {
            source,
            t0,
            dt,
            values,
        })
    }

    /// Source name in `MEAS<m>:SOUR`: `C1` (MXO) or `C1W1` (RTO), `M1`, `R1`.
    fn meas_source(&self, source: Source) -> Result<String> {
        let math_max = self.math_max();
        match source {
            Source::Channel(n) => {
                self.info.check_channel(n)?;
                Ok(match self.line {
                    Line::Mxo => format!("C{n}"),
                    Line::Rto => format!("C{n}W1"),
                })
            }
            Source::Math(n) if (1..=math_max).contains(&n) => Ok(format!("M{n}")),
            Source::Reference(n @ 1..=4) => Ok(format!("R{n}")),
            other => Err(Error::InvalidArgument(format!("cannot measure {other}"))),
        }
    }

    /// `CHAN:BAND` parameter for `limit`, or an error before anything is sent.
    fn bandwidth_cmd(&self, limit: BandwidthLimit) -> Result<&'static str> {
        let hz = match limit {
            BandwidthLimit::Full => return Ok("FULL"),
            BandwidthLimit::Hz(hz) => hz,
        };
        let table: &[(f64, &'static str)] = match self.info.family {
            Family::Mxo3 => &MXO_FILTERS[..7],
            Family::Mxo4 => &MXO_FILTERS[..8],
            Family::Mxo5 | Family::Mxo5c => &MXO_FILTERS[..],
            Family::Rto6 => &[(20e6, "B20"), (200e6, "B200"), (800e6, "B800")],
            _ => &[],
        };
        table
            .iter()
            .find(|(f, _)| (hz - f).abs() < 1.0)
            .map(|(_, c)| *c)
            .ok_or_else(|| {
                let offered: Vec<String> = table
                    .iter()
                    .map(|(f, _)| format!("{} MHz", f / 1e6))
                    .collect();
                Error::InvalidArgument(format!(
                    "no {hz} Hz bandwidth filter on {}; offered: {}",
                    self.info.family,
                    if offered.is_empty() {
                        "none (FULL only)".into()
                    } else {
                        offered.join(", ")
                    }
                ))
            })
    }

    /// Screen-centre time minus reference-point time. `scale` is the
    /// horizontal scale to use.
    async fn centre_minus_reference(&mut self, scale: Option<f64>) -> Result<f64> {
        let reference = self.f("TIM:REF?").await?;
        if (reference - 50.0).abs() < 0.01 {
            return Ok(0.0);
        }
        let divisions = self.f("TIM:DIV?").await?;
        let scale = match scale {
            Some(s) => s,
            None => self.f("TIM:SCAL?").await?,
        };
        Ok((50.0 - reference) / 100.0 * divisions * scale)
    }

    async fn poll_until(
        &mut self,
        timeout: Duration,
        done: impl Fn(&str) -> bool,
        cmd: &str,
    ) -> Result<()> {
        let deadline = tokio::time::Instant::now() + timeout;
        loop {
            if done(&self.q(cmd).await?) {
                return Ok(());
            }
            if tokio::time::Instant::now() >= deadline {
                return Err(Error::AcquisitionTimeout(timeout));
            }
            tokio::time::sleep(POLL).await;
        }
    }

    /// Trigger node prefix for the A event: `TRIG:EVEN1` or `TRIG1`.
    fn trig(&self) -> &'static str {
        match self.line {
            Line::Mxo => "TRIG:EVEN1",
            Line::Rto => "TRIG1",
        }
    }

    /// Commands for the external trigger input's coupling. `current` is
    /// the `ANED:COUP?` answer, needed to keep the termination for DC.
    fn external_coupling_cmds(&self, c: TriggerCoupling, current: &str) -> Result<Vec<String>> {
        let p = match self.line {
            Line::Mxo => "TRIG:ANED",
            Line::Rto => "TRIG1:ANED",
        };
        let rtp = self.is_rtp();
        let (coupling, filter, nrej) = match c {
            // DC keeps the termination (DC = 50 Ω, DCL = 1 MΩ).
            TriggerCoupling::Dc if current.starts_with("AC") => (Some("DCL"), "OFF", "OFF"),
            TriggerCoupling::Dc => (None, "OFF", "OFF"),
            TriggerCoupling::Ac if rtp => {
                return Err(Error::InvalidArgument(
                    "the RTP external trigger input is DC 50 Ω only".into(),
                ));
            }
            TriggerCoupling::Ac => (Some("AC"), "OFF", "OFF"),
            TriggerCoupling::LfReject => (None, "LFR", "OFF"),
            TriggerCoupling::HfReject => (None, "RFR", "OFF"),
            TriggerCoupling::NoiseReject => (None, "OFF", "ON"),
        };
        let mut cmds = Vec::new();
        if let Some(cp) = coupling {
            cmds.push(format!("{p}:COUP {cp}"));
        }
        cmds.push(format!("{p}:FILT {filter}"));
        cmds.push(format!("{p}:NREJ {nrej}"));
        Ok(cmds)
    }

    /// Command for the trigger filter of analog channels.
    fn channel_trigger_coupling_cmd(&self, c: TriggerCoupling) -> Result<String> {
        let unsupported = |what: &str| {
            Err(Error::InvalidArgument(format!(
                "trigger coupling {c:?} on channels is not available on {what}"
            )))
        };
        match (self.line, self.is_rtp(), c) {
            (Line::Mxo, _, TriggerCoupling::Dc) => Ok("TRIG:FILT OFF".into()),
            (Line::Mxo, _, TriggerCoupling::LfReject) => Ok("TRIG:FILT LFR".into()),
            (Line::Mxo, _, TriggerCoupling::HfReject) => Ok("TRIG:FILT RFR".into()),
            (Line::Mxo, _, _) => unsupported("MXO (DC, LF reject, HF reject only)"),
            (Line::Rto, true, _) => unsupported("the RTP"),
            (Line::Rto, false, TriggerCoupling::Dc) => Ok("TRIG:COUP OFF".into()),
            (Line::Rto, false, TriggerCoupling::HfReject) => Ok("TRIG:COUP RFR".into()),
            (Line::Rto, false, _) => unsupported("the RTO6 (DC, HF reject only)"),
        }
    }

    async fn external_coupling(&mut self) -> Result<TriggerCoupling> {
        let p = match self.line {
            Line::Mxo => "TRIG:ANED",
            Line::Rto => "TRIG1:ANED",
        };
        if self.b(&format!("{p}:NREJ?")).await? {
            return Ok(TriggerCoupling::NoiseReject);
        }
        let filter = self.q(&format!("{p}:FILT?")).await?;
        if filter.starts_with("LFR") {
            return Ok(TriggerCoupling::LfReject);
        }
        if filter.starts_with("RFR") {
            return Ok(TriggerCoupling::HfReject);
        }
        let c = self.q(&format!("{p}:COUP?")).await?;
        Ok(if c.starts_with("AC") {
            TriggerCoupling::Ac
        } else {
            TriggerCoupling::Dc
        })
    }

    /// Commands for a pulse-width, runt, timeout, window or slew-rate
    /// trigger, all validated before anything is sent. Both lines use the
    /// same subtree under the A event (MXO4 l.48080–48780, RTO6
    /// l.71817–72420); digital sources (width and timeout only, MXO4
    /// l.7237) use `TRIG1:PAR` on RTO/RTP (RTO6 l.136601–136748), where the
    /// level is the digital threshold and not sent.
    fn timing_trigger_cmds(&self, trigger: &Trigger) -> Result<Vec<String>> {
        let (feature, what) = match trigger {
            Trigger::PulseWidth(_) => (Feature::PulseWidthTrigger, "pulse-width trigger"),
            Trigger::Runt(_) => (Feature::RuntTrigger, "runt trigger"),
            Trigger::Timeout(_) => (Feature::TimeoutTrigger, "timeout trigger"),
            Trigger::Window(_) => (Feature::WindowTrigger, "window trigger"),
            Trigger::SlewRate(_) => (Feature::SlewRateTrigger, "slew-rate trigger"),
            _ => return Err(self.info.unsupported("this trigger type")),
        };
        self.need(feature, what)?;
        let rto = self.line == Line::Rto;
        let source = trigger.source();
        // `n`: analog channel (level suffix) or digital channel number.
        let (n, digital, src) = match source {
            TriggerSource::Channel(n) => {
                self.info.check_channel(n)?;
                (
                    n,
                    false,
                    if rto {
                        format!("CHAN{n}")
                    } else {
                        format!("C{n}")
                    },
                )
            }
            TriggerSource::Digital(n)
                if matches!(trigger, Trigger::PulseWidth(_) | Trigger::Timeout(_)) =>
            {
                self.check_digital(n)?;
                (n, true, format!("D{n}"))
            }
            TriggerSource::Digital(_) => {
                return Err(Error::InvalidArgument(format!(
                    "{what}: digital channels take edge, pulse-width and timeout triggers only"
                )));
            }
            other => {
                return Err(Error::InvalidArgument(format!(
                    "{what}: needs an analog or digital channel as source, not {other:?}"
                )));
            }
        };
        let t = self.trig();
        let p = self.trig_for(source);
        let level = |v: f64| (!digital).then(|| format!("{t}:LEV{n} {v}"));
        let mut c = vec![format!("{t}:SOUR {src}")];
        match trigger {
            Trigger::PulseWidth(w) => {
                // RTO6 l.71817, RTP: analog width polarity POS|NEG only.
                if rto && !digital && w.polarity == Polarity::Either {
                    return Err(Error::InvalidArgument(
                        "pulse-width trigger: RTO6/RTP have no 'either' polarity on analog channels"
                            .into(),
                    ));
                }
                let (range, width, delta) = time_cmds(what, w.width, WIDTH_RANGES)?;
                c.push(format!("{p}:TYPE WIDT"));
                c.push(format!("{p}:WIDT:POL {}", polarity_cmd(w.polarity)));
                c.push(format!("{p}:WIDT:RANG {range}"));
                c.push(format!("{p}:WIDT:WIDT {width}"));
                c.extend(delta.map(|d| format!("{p}:WIDT:DELT {d}")));
                c.extend(level(w.level));
            }
            Trigger::Timeout(to) => {
                if !(to.time.is_finite() && to.time > 0.0) {
                    return Err(Error::InvalidArgument(format!(
                        "timeout trigger: time {} must be > 0",
                        to.time
                    )));
                }
                let state = match to.state {
                    LevelState::High => "HIGH",
                    LevelState::Low => "LOW",
                    LevelState::Either => "EITH",
                };
                c.push(format!("{p}:TYPE TIM"));
                c.push(format!("{p}:TIM:RANG {state}"));
                c.push(format!("{p}:TIM:TIME {}", to.time));
                c.extend(level(to.level));
            }
            Trigger::Runt(r) => {
                check_levels(what, r.low, r.high)?;
                let (range, width, delta) = match r.width {
                    Some(w) => {
                        let (range, width, delta) = time_cmds(what, w, WIDTH_RANGES)?;
                        (range, Some(width), delta)
                    }
                    None => ("ANY", None, None),
                };
                c.push(format!("{t}:TYPE RUNT"));
                c.push(format!("{t}:RUNT:POL {}", polarity_cmd(r.polarity)));
                c.push(format!("{t}:LEV{n}:RUNT:UPP {}", r.high));
                c.push(format!("{t}:LEV{n}:RUNT:LOW {}", r.low));
                c.push(format!("{t}:RUNT:RANG {range}"));
                c.extend(width.map(|w| format!("{t}:RUNT:WIDT {w}")));
                c.extend(delta.map(|d| format!("{t}:RUNT:DELT {d}")));
            }
            Trigger::Window(wi) => {
                check_levels(what, wi.low, wi.high)?;
                let range = match wi.condition {
                    WindowCondition::Enter => "ENT",
                    WindowCondition::Exit => "EXIT",
                };
                c.push(format!("{t}:TYPE WIND"));
                c.push(format!("{t}:LEV{n}:WIND:UPP {}", wi.high));
                c.push(format!("{t}:LEV{n}:WIND:LOW {}", wi.low));
                c.push(format!("{t}:WIND:RANG {range}"));
            }
            Trigger::SlewRate(s) => {
                check_levels(what, s.low, s.high)?;
                let (range, rate, delta) = time_cmds(what, s.time, SLEW_RANGES)?;
                c.push(format!("{t}:TYPE SLEW"));
                c.push(format!("{t}:SLEW:SLOP {}", slope_cmd(s.slope)));
                c.push(format!("{t}:LEV{n}:SLEW:UPP {}", s.high));
                c.push(format!("{t}:LEV{n}:SLEW:LOW {}", s.low));
                c.push(format!("{t}:SLEW:RANG {range}"));
                c.push(format!("{t}:SLEW:RATE {rate}"));
                c.extend(delta.map(|d| format!("{t}:SLEW:DELT {d}")));
            }
            // Rejected by the first match.
            _ => {}
        }
        Ok(c)
    }

    /// Range, width and delta of a time condition under `node`; `None` for
    /// a range keyword outside `ranges` (runt `ANY`).
    async fn read_time(
        &mut self,
        node: &str,
        width_cmd: &str,
        ranges: [&str; 4],
    ) -> Result<Option<TimeCondition>> {
        let range = self.q(&format!("{node}:RANG?")).await?;
        if !ranges.iter().any(|r| range.starts_with(r)) {
            return Ok(None);
        }
        let width = self.f(&format!("{node}:{width_cmd}?")).await?;
        let delta = if range.starts_with(ranges[2]) || range.starts_with(ranges[3]) {
            self.f(&format!("{node}:DELT?")).await?
        } else {
            0.0
        };
        Ok(parse_time(&range, width, delta, ranges))
    }

    /// FFT settings from the four queries (window, unit, centre, span).
    async fn read_fft(
        &mut self,
        source: Source,
        window: &str,
        unit: &str,
        center: &str,
        span: &str,
    ) -> Result<FftConfig> {
        let w = self.q(window).await?;
        let u = self.q(unit).await?;
        let center = self.f(center).await?;
        let span = self.f(span).await?;
        Ok(FftConfig {
            source,
            window: parse_window(&w),
            unit: parse_unit(&u),
            center: Some(center),
            span: Some(span),
        })
    }

    /// Read back a non-edge trigger of type `kind` (the `TYPE?` answer).
    async fn read_timing_trigger(&mut self, source: TriggerSource, kind: &str) -> Result<Trigger> {
        let t = self.trig();
        let p = self.trig_for(source);
        let (n, digital) = match source {
            TriggerSource::Channel(n) => (n, false),
            TriggerSource::Digital(n) => (n, true),
            _ => return Err(self.info.unsupported("reading this trigger source")),
        };
        let level_query = if digital {
            format!("DIG{n}:THR?")
        } else {
            format!("{t}:LEV{n}?")
        };
        let missing = |what: &str| parse_err(what, kind);
        if kind.starts_with("WIDT") {
            let pol = self.q(&format!("{p}:WIDT:POL?")).await?;
            let polarity = parse_polarity(&pol).ok_or_else(|| parse_err("WIDT:POL?", &pol))?;
            let width = self
                .read_time(&format!("{p}:WIDT"), "WIDT", WIDTH_RANGES)
                .await?
                .ok_or_else(|| missing("WIDT:RANG?"))?;
            let level = self.f(&level_query).await?;
            return Ok(Trigger::PulseWidth(PulseWidthTrigger::new(
                source, level, polarity, width,
            )));
        }
        if kind.starts_with("TIM") {
            let r = self.q(&format!("{p}:TIM:RANG?")).await?;
            let state = match r.as_str() {
                "HIGH" => LevelState::High,
                "LOW" => LevelState::Low,
                _ if r.starts_with("EITH") => LevelState::Either,
                _ => return Err(parse_err("TIM:RANG?", &r)),
            };
            let time = self.f(&format!("{p}:TIM:TIME?")).await?;
            let level = self.f(&level_query).await?;
            return Ok(Trigger::Timeout(TimeoutTrigger::new(
                source, level, state, time,
            )));
        }
        if digital {
            return Err(self.info.unsupported("reading this digital trigger type"));
        }
        if kind.starts_with("RUNT") {
            let pol = self.q(&format!("{t}:RUNT:POL?")).await?;
            let polarity = parse_polarity(&pol).ok_or_else(|| parse_err("RUNT:POL?", &pol))?;
            let high = self.f(&format!("{t}:LEV{n}:RUNT:UPP?")).await?;
            let low = self.f(&format!("{t}:LEV{n}:RUNT:LOW?")).await?;
            let width = self
                .read_time(&format!("{t}:RUNT"), "WIDT", WIDTH_RANGES)
                .await?;
            let mut r = RuntTrigger::new(source, low, high, polarity);
            r.width = width;
            return Ok(Trigger::Runt(r));
        }
        if kind.starts_with("WIND") {
            let high = self.f(&format!("{t}:LEV{n}:WIND:UPP?")).await?;
            let low = self.f(&format!("{t}:LEV{n}:WIND:LOW?")).await?;
            let r = self.q(&format!("{t}:WIND:RANG?")).await?;
            let condition = match r.as_str() {
                _ if r.starts_with("ENT") => WindowCondition::Enter,
                "EXIT" => WindowCondition::Exit,
                _ => {
                    return Err(self
                        .info
                        .unsupported("reading window triggers with a time condition"));
                }
            };
            return Ok(Trigger::Window(WindowTrigger::new(
                source, low, high, condition,
            )));
        }
        if kind.starts_with("SLEW") {
            let s = self.q(&format!("{t}:SLEW:SLOP?")).await?;
            let slope = parse_slope(&s).ok_or_else(|| parse_err("SLEW:SLOP?", &s))?;
            let high = self.f(&format!("{t}:LEV{n}:SLEW:UPP?")).await?;
            let low = self.f(&format!("{t}:LEV{n}:SLEW:LOW?")).await?;
            let time = self
                .read_time(&format!("{t}:SLEW"), "RATE", SLEW_RANGES)
                .await?
                .ok_or_else(|| missing("SLEW:RANG?"))?;
            return Ok(Trigger::SlewRate(SlewRateTrigger::new(
                source, low, high, slope, time,
            )));
        }
        Err(self.info.unsupported(
            "reading trigger types other than edge, width, runt, timeout, window, slew rate",
        ))
    }
}

/// MXO bandwidth filters; MXO 3 has the first 7, MXO 4 the first 8,
/// MXO 5/5C all (`CHAN:BAND` parameter lists).
const MXO_FILTERS: [(f64, &str); 9] = [
    (20e6, "B20"),
    (50e6, "B50"),
    (100e6, "B100"),
    (200e6, "B200"),
    (350e6, "B350"),
    (500e6, "B500"),
    (700e6, "B700"),
    (1e9, "B1G"),
    (1.5e9, "B1G5"),
];

/// `STAT:OPER:COND?` answer means no acquisition is running.
fn acquisition_done(cond: &str) -> bool {
    cond.trim().parse::<u32>().is_ok_and(|c| c & MEASURING == 0)
}

fn on_off(b: bool) -> &'static str {
    if b { "ON" } else { "OFF" }
}

fn coupling_cmd(coupling: Coupling, impedance: Impedance) -> Result<&'static str> {
    match (coupling, impedance) {
        (Coupling::Dc, Impedance::FiftyOhm) => Ok("DC"),
        (Coupling::Dc, Impedance::OneMegohm) => Ok("DCL"),
        (Coupling::Ac, Impedance::OneMegohm) => Ok("AC"),
        (Coupling::Ac, Impedance::FiftyOhm) => Err(Error::InvalidArgument(
            "AC coupling is only available at 1 MΩ".into(),
        )),
        (Coupling::Ground, _) => unreachable!("ground is a separate setting"),
    }
}

/// `CHAN:COUP?` answer → coupling and termination.
fn parse_coupling(s: &str) -> Option<(Coupling, Impedance)> {
    Some(match s {
        _ if s.starts_with("DCL") => (Coupling::Dc, Impedance::OneMegohm),
        _ if s.starts_with("AC") => (Coupling::Ac, Impedance::OneMegohm),
        "DC" => (Coupling::Dc, Impedance::FiftyOhm),
        _ => return None,
    })
}

fn parse_slope(s: &str) -> Option<Slope> {
    Some(match s {
        _ if s.starts_with("POS") => Slope::Rising,
        _ if s.starts_with("NEG") => Slope::Falling,
        _ if s.starts_with("EITH") => Slope::Either,
        _ => return None,
    })
}

fn slope_cmd(slope: Slope) -> &'static str {
    match slope {
        Slope::Rising => "POS",
        Slope::Falling => "NEG",
        Slope::Either => "EITH",
    }
}

/// `DATA?` answer → values: a REAL,32 little-endian block, or ASCII
/// comma-separated values. `points` is the count the header announced.
fn parse_values(raw: &[u8], node: &str, points: usize) -> Result<Vec<f64>> {
    let mismatch = |got: usize| {
        Error::Transport(lxi_transport::Error::Parse(format!(
            "{node}:DATA? returned {got} values, header announced {points} samples"
        )))
    };
    let first = raw.iter().find(|b| !b.is_ascii_whitespace());
    if first == Some(&b'#') {
        let block = lxi_transport::parse_block(raw)?;
        if block.len() != points * 4 {
            return Err(Error::Transport(lxi_transport::Error::Parse(format!(
                "{node}:DATA? returned {} bytes, header announced {points} samples",
                block.len()
            ))));
        }
        return Ok(block
            .as_chunks::<4>()
            .0
            .iter()
            .map(|b| f32::from_le_bytes([b[0], b[1], b[2], b[3]]) as f64)
            .collect());
    }
    let text = String::from_utf8_lossy(raw);
    let values = text
        .trim()
        .split(',')
        .filter(|v| !v.trim().is_empty())
        .map(|v| v.trim().parse::<f64>())
        .collect::<std::result::Result<Vec<_>, _>>()
        .map_err(|_| parse_err(&format!("{node}:DATA?"), text.trim()))?;
    if values.len() != points {
        return Err(mismatch(values.len()));
    }
    Ok(values)
}

fn parse_err(what: &str, got: &str) -> Error {
    Error::Transport(lxi_transport::Error::Parse(format!(
        "{what}: unexpected '{got}'"
    )))
}

fn polarity_cmd(p: Polarity) -> &'static str {
    match p {
        Polarity::Positive => "POS",
        Polarity::Negative => "NEG",
        Polarity::Either => "EITH",
    }
}

fn parse_polarity(s: &str) -> Option<Polarity> {
    Some(match s {
        _ if s.starts_with("POS") => Polarity::Positive,
        _ if s.starts_with("NEG") => Polarity::Negative,
        _ if s.starts_with("EITH") => Polarity::Either,
        _ => return None,
    })
}

/// A time condition as `(range keyword, width, delta)`. Within/outside
/// become centre ± delta, as the instrument defines them ("width ±delta",
/// MXO4 l.48181, RTO6 l.71829). `ranges` is [`WIDTH_RANGES`] or
/// [`SLEW_RANGES`]. Fails before anything is sent.
fn time_cmds(
    what: &str,
    c: TimeCondition,
    ranges: [&'static str; 4],
) -> Result<(&'static str, f64, Option<f64>)> {
    let bad = || {
        Err(Error::InvalidArgument(format!(
            "{what}: invalid time condition {c:?} (times > 0, min < max)"
        )))
    };
    let ok = |t: f64| t.is_finite() && t > 0.0;
    match c {
        TimeCondition::LessThan(t) if ok(t) => Ok((ranges[0], t, None)),
        TimeCondition::GreaterThan(t) if ok(t) => Ok((ranges[1], t, None)),
        TimeCondition::Within { min, max } | TimeCondition::Outside { min, max }
            if min.is_finite() && max.is_finite() && min >= 0.0 && min < max =>
        {
            let range = if matches!(c, TimeCondition::Within { .. }) {
                ranges[2]
            } else {
                ranges[3]
            };
            Ok((range, (min + max) / 2.0, Some((max - min) / 2.0)))
        }
        _ => bad(),
    }
}

/// Inverse of [`time_cmds`]; `None` for another range keyword (e.g. `ANY`).
fn parse_time(range: &str, width: f64, delta: f64, ranges: [&str; 4]) -> Option<TimeCondition> {
    let within = || (width - delta, width + delta);
    Some(match range {
        _ if range.starts_with(ranges[0]) => TimeCondition::LessThan(width),
        _ if range.starts_with(ranges[1]) => TimeCondition::GreaterThan(width),
        _ if range.starts_with(ranges[2]) => {
            let (min, max) = within();
            TimeCondition::Within { min, max }
        }
        _ if range.starts_with(ranges[3]) => {
            let (min, max) = within();
            TimeCondition::Outside { min, max }
        }
        _ => return None,
    })
}

/// Lower and upper level of a runt, window or slew-rate trigger.
fn check_levels(what: &str, low: f64, high: f64) -> Result<()> {
    if low.is_finite() && high.is_finite() && low < high {
        Ok(())
    } else {
        Err(Error::InvalidArgument(format!(
            "{what}: low level {low} must be below high level {high}"
        )))
    }
}

/// FFT window keyword (MXO4 l.56776, RTO6 l.82040). The instrument's
/// Blackman window is Blackman-Harris (`BLAC`), its flat top `FLATTOP2`.
/// `None` for the plain Blackman window, which it lacks.
fn window_cmd(w: FftWindow) -> Option<&'static str> {
    Some(match w {
        FftWindow::Rectangular => "RECT",
        FftWindow::Hann => "HANN",
        FftWindow::Hamming => "HAMM",
        FftWindow::BlackmanHarris => "BLAC",
        FftWindow::FlatTop => "FLATTOP2",
        FftWindow::Blackman => return None,
    })
}

/// `None` for Gaussian and Kaiser-Bessel, which the API has no variant for.
fn parse_window(s: &str) -> Option<FftWindow> {
    Some(match s {
        _ if s.starts_with("RECT") => FftWindow::Rectangular,
        _ if s.starts_with("HANN") => FftWindow::Hann,
        _ if s.starts_with("HAMM") => FftWindow::Hamming,
        _ if s.starts_with("BLAC") => FftWindow::BlackmanHarris,
        _ if s.starts_with("FLAT") => FftWindow::FlatTop,
        _ => return None,
    })
}

/// Magnitude unit keyword (MXO4 l.56857, RTO6 l.82388).
fn unit_cmd(u: SpectrumUnit) -> &'static str {
    match u {
        SpectrumUnit::Dbv => "DBV",
        SpectrumUnit::Dbm => "DBM",
        SpectrumUnit::Linear => "LIN",
    }
}

/// `None` for the units the API has no variant for (dBµV, …).
fn parse_unit(s: &str) -> Option<SpectrumUnit> {
    match s {
        "DBV" => Some(SpectrumUnit::Dbv),
        "DBM" => Some(SpectrumUnit::Dbm),
        _ if s.starts_with("LIN") => Some(SpectrumUnit::Linear),
        _ => None,
    }
}

/// One math operand, either line's spelling (upper case): `C1`, `M2`,
/// `R3`, `CH1WFM1`, `MATH2`, `REF3`. Other waveforms of a channel
/// (`CH1WFM2`) are `None`.
fn parse_operand(s: &str) -> Option<Source> {
    let s = s.trim();
    let num = |rest: &str| rest.parse::<u8>().ok();
    if let Some(rest) = s.strip_prefix("CH") {
        let (n, wfm) = rest.split_once("WFM")?;
        return (wfm == "1").then_some(Source::Channel(num(n)?));
    }
    if let Some(rest) = s.strip_prefix("MATH") {
        return Some(Source::Math(num(rest)?));
    }
    if let Some(rest) = s.strip_prefix("REF") {
        return Some(Source::Reference(num(rest)?));
    }
    let (kind, rest) = s.split_at(s.len().min(1));
    let n = num(rest)?;
    match kind {
        "C" => Some(Source::Channel(n)),
        "M" => Some(Source::Math(n)),
        "R" => Some(Source::Reference(n)),
        _ => None,
    }
}

/// `CALC:MATH<m>:EXPR?` answer → arithmetic function, or the source of an
/// RTO `fftmag(...)` as `Err(source)`. `None` for anything else.
fn parse_expression(expr: &str) -> Option<std::result::Result<MathFunction, Source>> {
    let e: String = expr
        .trim()
        .trim_matches(|c| c == '"' || c == '\'')
        .chars()
        .filter(|c| !c.is_whitespace())
        .collect::<String>()
        .to_ascii_uppercase();
    if let Some(inner) = e.strip_prefix("FFTMAG(").and_then(|r| r.strip_suffix(')')) {
        return parse_operand(inner).map(Err);
    }
    let (i, op) = e
        .char_indices()
        .skip(1)
        .find(|(_, c)| "+-*/".contains(*c))?;
    let a = parse_operand(&e[..i])?;
    let b = parse_operand(&e[i + 1..])?;
    Some(Ok(match op {
        '+' => MathFunction::Add(a, b),
        '-' => MathFunction::Subtract(a, b),
        '*' => MathFunction::Multiply(a, b),
        _ => MathFunction::Divide(a, b),
    }))
}

fn measurement_cmd(m: Measurement) -> &'static str {
    match m {
        Measurement::Frequency => "FREQ",
        Measurement::Period => "PER",
        Measurement::PeakToPeak => "PDEL",
        Measurement::Amplitude => "AMPL",
        Measurement::Maximum => "MAX",
        Measurement::Minimum => "MIN",
        Measurement::Top => "HIGH",
        Measurement::Base => "LOW",
        Measurement::Mean => "MEAN",
        Measurement::Rms => "RMS",
        Measurement::RiseTime => "RTIM",
        Measurement::FallTime => "FTIM",
        Measurement::PositiveWidth => "PPUL",
        Measurement::NegativeWidth => "NPUL",
        Measurement::PositiveDutyCycle => "PDCY",
        Measurement::Overshoot => "POV",
        Measurement::Undershoot => "NOV",
    }
}

#[async_trait]
impl<T: ScpiTransport> Oscilloscope for RsMxo<T> {
    fn info(&self) -> &ScopeInfo {
        &self.info
    }

    fn features(&self) -> Features {
        features(self.info.family)
    }

    fn scpi(&mut self) -> &mut dyn ScpiTransport {
        &mut self.t
    }

    // ---- Run control ----------------------------------------------------

    async fn run(&mut self) -> Result<()> {
        self.opc_armed = false;
        self.w("RUN").await
    }

    async fn stop(&mut self) -> Result<()> {
        self.opc_armed = false;
        self.w("STOP").await
    }

    /// One acquisition (`ACQ:COUN` sets how many `SING` takes; left as is).
    async fn single(&mut self) -> Result<()> {
        // Reading *ESR? clears it, so bit 0 afterwards belongs to this *OPC.
        self.q("*ESR?").await?;
        self.w("SING;*OPC").await?;
        self.opc_armed = true;
        Ok(())
    }

    async fn run_state(&mut self) -> Result<RunState> {
        let s = self.q("STAT:OPER:COND?").await?;
        if s.parse::<u32>().is_err() {
            return Err(Self::parse_err("STAT:OPER:COND?", &s));
        }
        Ok(if acquisition_done(&s) {
            RunState::Stopped
        } else {
            RunState::Running
        })
    }

    async fn force_trigger(&mut self) -> Result<()> {
        self.w("TRIG:FORC").await
    }

    /// After [`single`](Oscilloscope::single): poll `*ESR?` for the
    /// operation-complete bit set by `SING;*OPC`. Without a preceding
    /// `single`, poll `STAT:OPER:COND?` until the MEASuring bit clears.
    async fn wait_for_acquisition(&mut self, timeout: Duration) -> Result<()> {
        if self.opc_armed {
            let done = |s: &str| s.trim().parse::<u32>().is_ok_and(|esr| esr & 1 != 0);
            self.poll_until(timeout, done, "*ESR?").await?;
            self.opc_armed = false;
            Ok(())
        } else {
            self.poll_until(timeout, acquisition_done, "STAT:OPER:COND?")
                .await
        }
    }

    // ---- Vertical -------------------------------------------------------

    async fn configure_channel(&mut self, ch: u8, c: &ChannelConfig) -> Result<()> {
        if self.line == Line::Mxo {
            self.info.reject_current_sense(c)?;
        }
        self.info.check_channel(ch)?;
        if c.probe_attenuation.is_some() && c.current_sense.is_some() {
            return Err(Error::InvalidArgument(
                "probe_attenuation and current_sense exclude each other".into(),
            ));
        }
        if let Some(v_per_a) = c.current_sense {
            if !(v_per_a > 0.0 && v_per_a.is_finite()) {
                return Err(Error::InvalidArgument(format!(
                    "current_sense {v_per_a} V/A must be positive"
                )));
            }
            // Only on a 1:1 connection; checked before any change.
            let detected = self.f(&format!("PROB{ch}:SET:ATT?")).await?;
            self.info.require_one_to_one(ch, detected)?;
        }
        // Validate everything before the first command goes out.
        if c.coupling == Some(Coupling::Ground) && self.line == Line::Mxo {
            return Err(Error::InvalidArgument(
                "MXO inputs cannot be grounded".into(),
            ));
        }
        let bandwidth = c.bandwidth.map(|b| self.bandwidth_cmd(b)).transpose()?;
        // Coupling and termination are one setting (DC/DCL/AC); ground is a
        // separate switch on RTO/RTP.
        let ac_dc = c.coupling.filter(|&k| k != Coupling::Ground);
        let coupling = if ac_dc.is_some() || c.impedance.is_some() {
            let (k, i) = match (ac_dc, c.impedance) {
                (Some(k), Some(i)) => (k, i),
                _ => {
                    let s = self.q(&format!("CHAN{ch}:COUP?")).await?;
                    let (k, i) =
                        parse_coupling(&s).ok_or_else(|| Self::parse_err("CHAN:COUP?", &s))?;
                    (ac_dc.unwrap_or(k), c.impedance.unwrap_or(i))
                }
            };
            Some(coupling_cmd(k, i)?)
        } else {
            None
        };
        let ground = match c.coupling {
            Some(Coupling::Ground) => Some(true),
            Some(_) if self.line == Line::Rto => Some(false),
            _ => None,
        };

        if let Some(on) = c.enabled {
            self.w(&format!("CHAN{ch}:STAT {}", on_off(on))).await?;
        }
        // Unit and attenuation first: the scale is given at the probe tip,
        // in its unit.
        if let Some(a) = c.probe_attenuation {
            self.w(&format!("PROB{ch}:SET:ATT:MODE MAN")).await?;
            if self.line == Line::Rto {
                self.w(&format!("PROB{ch}:SET:ATT:UNIT V")).await?;
            }
            self.w(&format!("PROB{ch}:SET:ATT:MAN {a}")).await?;
        }
        // RTO6/RTP: unit A, and the current probe's gain in V/A (manual:
        // GAIN:MAN "Default unit: V/A"). Unlike the RTM3000, whose factor
        // is A/V. Not verified on hardware; `ltr`'s amps_check tells.
        if let Some(v_per_a) = c.current_sense {
            self.w(&format!("PROB{ch}:SET:ATT:MODE MAN")).await?;
            self.w(&format!("PROB{ch}:SET:ATT:UNIT A")).await?;
            self.w(&format!("PROB{ch}:SET:GAIN:MAN {v_per_a}")).await?;
            let unit = self.q(&format!("PROB{ch}:SET:ATT:UNIT?")).await?;
            if let Err(e) = self.info.require_unit_a(ch, &unit) {
                self.w(&format!("PROB{ch}:SET:ATT:UNIT V")).await?;
                return Err(e);
            }
        }
        if let Some(cmd) = coupling {
            self.w(&format!("CHAN{ch}:COUP {cmd}")).await?;
        }
        if let Some(g) = ground {
            self.w(&format!("CHAN{ch}:GND {}", on_off(g))).await?;
        }
        if let Some(s) = c.scale {
            self.w(&format!("CHAN{ch}:SCAL {s}")).await?;
        }
        if let Some(o) = c.offset {
            self.w(&format!("CHAN{ch}:OFFS {o}")).await?;
        }
        if let Some(b) = bandwidth {
            self.w(&format!("CHAN{ch}:BAND {b}")).await?;
        }
        self.check().await
    }

    /// `probe_attenuation` is the manual value in manual mode, else the
    /// detected probe's. On MXO `CHAN:BAND?` answers in Hz, so `bandwidth`
    /// is always [`BandwidthLimit::Hz`] there, also after setting `Full`.
    async fn channel(&mut self, ch: u8) -> Result<ChannelConfig> {
        self.info.check_channel(ch)?;
        let enabled = self.b(&format!("CHAN{ch}:STAT?")).await?;
        let scale = self.f(&format!("CHAN{ch}:SCAL?")).await?;
        let offset = self.f(&format!("CHAN{ch}:OFFS?")).await?;
        let coup = self.q(&format!("CHAN{ch}:COUP?")).await?;
        let (mut coupling, impedance) =
            parse_coupling(&coup).ok_or_else(|| Self::parse_err("CHAN:COUP?", &coup))?;
        if self.line == Line::Rto && self.b(&format!("CHAN{ch}:GND?")).await? {
            coupling = Coupling::Ground;
        }
        let band = self.q(&format!("CHAN{ch}:BAND?")).await?;
        let bandwidth = match (self.line, band.as_str()) {
            (Line::Mxo, b) => {
                BandwidthLimit::Hz(b.parse().map_err(|_| Self::parse_err("CHAN:BAND?", b))?)
            }
            (Line::Rto, "FULL") => BandwidthLimit::Full,
            (Line::Rto, "B20") => BandwidthLimit::Hz(20e6),
            (Line::Rto, "B200") => BandwidthLimit::Hz(200e6),
            (Line::Rto, "B800") => BandwidthLimit::Hz(800e6),
            (Line::Rto, b) => return Err(Self::parse_err("CHAN:BAND?", b)),
        };
        let mode = self.q(&format!("PROB{ch}:SET:ATT:MODE?")).await?;
        let amps = self.line == Line::Rto
            && mode.starts_with("MAN")
            && self
                .q(&format!("PROB{ch}:SET:ATT:UNIT?"))
                .await?
                .starts_with('A');
        let current_sense = if amps {
            Some(self.f(&format!("PROB{ch}:SET:GAIN:MAN?")).await?)
        } else {
            None
        };
        let probe = if amps {
            None
        } else if mode.starts_with("MAN") {
            Some(self.f(&format!("PROB{ch}:SET:ATT:MAN?")).await?)
        } else {
            Some(self.f(&format!("PROB{ch}:SET:ATT?")).await?)
        };
        Ok(ChannelConfig {
            enabled: Some(enabled),
            scale: Some(scale),
            offset: Some(offset),
            coupling: Some(coupling),
            impedance: Some(impedance),
            bandwidth: Some(bandwidth),
            probe_attenuation: probe,
            current_sense,
        })
    }

    // ---- Horizontal and acquisition --------------------------------------

    async fn configure_timebase(&mut self, c: &TimebaseConfig) -> Result<()> {
        if let Some(s) = c.scale {
            self.w(&format!("TIM:SCAL {s}")).await?;
        }
        if let Some(delay) = c.delay {
            let shift = self.centre_minus_reference(c.scale).await?;
            self.w(&format!("TIM:HOR:POS {}", delay - shift)).await?;
        }
        self.check().await
    }

    async fn timebase(&mut self) -> Result<TimebaseConfig> {
        let scale = self.f("TIM:SCAL?").await?;
        let position = self.f("TIM:HOR:POS?").await?;
        let shift = self.centre_minus_reference(Some(scale)).await?;
        Ok(TimebaseConfig {
            scale: Some(scale),
            delay: Some(position + shift),
        })
    }

    /// RTO/RTP: the mode is set on channel 1 with `ACQ:CDTA ON`, which
    /// applies it to all channels. MXO has no high-resolution mode.
    async fn configure_acquisition(&mut self, c: &AcquisitionConfig) -> Result<()> {
        if let Some(AcquisitionMode::Average(n)) = c.mode
            && !(2..=16_777_215).contains(&n)
        {
            return Err(Error::InvalidArgument(format!(
                "average count {n} not in 2..=16777215"
            )));
        }
        if c.mode == Some(AcquisitionMode::HighRes) && self.line == Line::Mxo {
            return Err(self.info.unsupported("high-resolution acquisition"));
        }
        if let Some(mode) = c.mode {
            match self.line {
                Line::Mxo => {
                    let t = match mode {
                        AcquisitionMode::Sample => "SAMP",
                        AcquisitionMode::PeakDetect => "PDET",
                        AcquisitionMode::Average(n) => {
                            self.w(&format!("ACQ:COUN {n}")).await?;
                            "AVER"
                        }
                        _ => return Err(self.info.unsupported("this acquisition mode")),
                    };
                    self.w(&format!("ACQ:TYPE {t}")).await?;
                }
                Line::Rto => {
                    let (decimation, arithmetics) = match mode {
                        AcquisitionMode::Sample => ("SAMP", "OFF"),
                        AcquisitionMode::PeakDetect => ("PDET", "OFF"),
                        AcquisitionMode::HighRes => ("HRES", "OFF"),
                        AcquisitionMode::Average(n) => {
                            self.w(&format!("ACQ:COUN {n}")).await?;
                            ("SAMP", "AVER")
                        }
                    };
                    self.w("ACQ:CDTA ON").await?;
                    self.w(&format!("CHAN1:TYPE {decimation}")).await?;
                    self.w(&format!("CHAN1:ARIT {arithmetics}")).await?;
                }
            }
        }
        if let Some(n) = c.record_length {
            match self.line {
                Line::Mxo => self.w("ACQ:POIN:MODE MAN").await?,
                Line::Rto => self.w("ACQ:POIN:AUTO RECL").await?,
            }
            self.w(&format!("ACQ:POIN {n}")).await?;
        }
        self.check().await
    }

    /// `mode` is `None` for envelope (and RTO RMS decimation), which the
    /// API has no variant for.
    async fn acquisition(&mut self) -> Result<AcquisitionConfig> {
        let mode = match self.line {
            Line::Mxo => {
                let t = self.q("ACQ:TYPE?").await?;
                match t.as_str() {
                    _ if t.starts_with("SAMP") => Some(AcquisitionMode::Sample),
                    _ if t.starts_with("PDET") => Some(AcquisitionMode::PeakDetect),
                    _ if t.starts_with("ENV") => None,
                    _ if t.starts_with("AVER") => {
                        Some(AcquisitionMode::Average(self.f("ACQ:COUN?").await? as u32))
                    }
                    _ => return Err(Self::parse_err("ACQ:TYPE?", &t)),
                }
            }
            Line::Rto => {
                let arithmetics = self.q("CHAN1:ARIT?").await?;
                if arithmetics.starts_with("AVER") {
                    Some(AcquisitionMode::Average(self.f("ACQ:COUN?").await? as u32))
                } else if arithmetics.starts_with("ENV") {
                    None
                } else {
                    let t = self.q("CHAN1:TYPE?").await?;
                    match t.as_str() {
                        _ if t.starts_with("SAMP") => Some(AcquisitionMode::Sample),
                        _ if t.starts_with("PDET") => Some(AcquisitionMode::PeakDetect),
                        _ if t.starts_with("HRES") => Some(AcquisitionMode::HighRes),
                        _ if t.starts_with("RMS") => None,
                        _ => return Err(Self::parse_err("CHAN:TYPE?", &t)),
                    }
                }
            }
        };
        let record_length = self.f("ACQ:POIN?").await?.round() as u64;
        Ok(AcquisitionConfig {
            mode,
            record_length: Some(record_length),
        })
    }

    async fn sample_rate(&mut self) -> Result<f64> {
        self.f("ACQ:SRAT?").await
    }

    // ---- Trigger --------------------------------------------------------

    /// Edge on channels, external input, line and digital channels; on a
    /// digital channel the level is ignored (the threshold of
    /// [`configure_digital`](Oscilloscope::configure_digital) applies) and
    /// there is no coupling. Pulse width and timeout also on digital
    /// channels; runt, window and slew rate on analog channels only. Window
    /// is enter/exit only (the instrument's stay-inside/outside variants are
    /// not mapped). RTO6/RTP have no 'either' polarity for the analog width
    /// trigger.
    async fn set_trigger(&mut self, trigger: &Trigger) -> Result<()> {
        let Trigger::Edge(e) = trigger else {
            let cmds = self.timing_trigger_cmds(trigger)?;
            for cmd in &cmds {
                self.w(cmd).await?;
            }
            return self.check().await;
        };
        let t = self.trig();
        let rto = self.line == Line::Rto;
        // Validate and build everything before the first command goes out.
        let mut cmds: Vec<String> = Vec::new();
        match e.source {
            TriggerSource::Digital(n) => {
                // MXO4 l.47830 (source D0..D15), RTO6 l.136524, l.136588.
                self.check_digital(n)?;
                if e.coupling.is_some() {
                    return Err(Error::InvalidArgument(
                        "digital trigger sources have no coupling setting".into(),
                    ));
                }
                let p = self.trig_for(e.source);
                cmds.push(format!("{t}:SOUR D{n}"));
                cmds.push(format!("{p}:TYPE EDGE"));
                cmds.push(format!("{p}:EDGE:SLOP {}", slope_cmd(e.slope)));
            }
            TriggerSource::Channel(n) => {
                self.info.check_channel(n)?;
                let coupling = e
                    .coupling
                    .map(|c| self.channel_trigger_coupling_cmd(c))
                    .transpose()?;
                let src = if rto {
                    format!("CHAN{n}")
                } else {
                    format!("C{n}")
                };
                cmds.push(format!("{t}:SOUR {src}"));
                cmds.push(format!("{t}:TYPE EDGE"));
                cmds.push(format!("{t}:EDGE:SLOP {}", slope_cmd(e.slope)));
                cmds.push(format!("{t}:LEV{n} {}", e.level));
                cmds.extend(coupling);
            }
            TriggerSource::External => {
                if rto && e.slope == Slope::Either {
                    return Err(Error::InvalidArgument(
                        "the external trigger input has no 'either' slope".into(),
                    ));
                }
                let coupling = match e.coupling {
                    Some(c) => {
                        let node = if rto {
                            "TRIG1:ANED:COUP?"
                        } else {
                            "TRIG:ANED:COUP?"
                        };
                        // Only DC needs the current termination; validate the rest first.
                        let current = if c == TriggerCoupling::Dc {
                            self.q(node).await?
                        } else {
                            String::new()
                        };
                        self.external_coupling_cmds(c, &current)?
                    }
                    None => vec![],
                };
                cmds.push(format!("{t}:SOUR EXT"));
                cmds.push(format!("{t}:TYPE ANED"));
                if rto {
                    cmds.push(format!("TRIG1:ANED:SLOP {}", slope_cmd(e.slope)));
                    cmds.push(format!("TRIG1:LEV5 {}", e.level));
                } else {
                    cmds.push(format!("{t}:EDGE:SLOP {}", slope_cmd(e.slope)));
                    cmds.push(format!("TRIG:ANED:LEV {}", e.level));
                }
                cmds.extend(coupling);
            }
            TriggerSource::Line => {
                if self.info.family == Family::Rto6 {
                    return Err(Error::InvalidArgument(
                        "the RTO6 has no line trigger".into(),
                    ));
                }
                if e.coupling.is_some() {
                    return Err(Error::InvalidArgument(
                        "the line trigger has no coupling setting".into(),
                    ));
                }
                if rto && e.slope == Slope::Either {
                    return Err(Error::InvalidArgument(
                        "the line trigger has no 'either' slope".into(),
                    ));
                }
                cmds.push(format!("{t}:SOUR LINE"));
                if rto {
                    cmds.push(format!("TRIG1:POW:SLOP {}", slope_cmd(e.slope)));
                } else {
                    cmds.push(format!("{t}:TYPE EDGE"));
                    cmds.push(format!("{t}:EDGE:SLOP {}", slope_cmd(e.slope)));
                }
            }
        }
        for cmd in &cmds {
            self.w(cmd).await?;
        }
        self.check().await
    }

    /// `coupling` is `None` where the instrument has no such setting (line
    /// trigger, RTP channels, digital channels). On a digital channel,
    /// `level` is the channel's threshold (`DIG<n>:THR?`).
    async fn trigger(&mut self) -> Result<Trigger> {
        let t = self.trig();
        let rto = self.line == Line::Rto;
        let s = self.q(&format!("{t}:SOUR?")).await?;
        let source = if s.starts_with("EXT") {
            TriggerSource::External
        } else if s.starts_with("LINE") {
            TriggerSource::Line
        } else if let Some(n) = s.strip_prefix('D').and_then(|n| n.parse::<u8>().ok()) {
            TriggerSource::Digital(n)
        } else if let Some(n) = s
            .strip_prefix("CHANNEL")
            .or_else(|| s.strip_prefix("CHAN"))
            .or_else(|| s.strip_prefix('C'))
            .and_then(|n| n.parse::<u8>().ok())
        {
            TriggerSource::Channel(n)
        } else {
            return Err(self.info.unsupported(
                "reading trigger sources other than channels, external, line, digital",
            ));
        };
        let expected_type = match source {
            TriggerSource::Channel(_) | TriggerSource::Digital(_) => {
                let p = self.trig_for(source);
                let kind = self.q(&format!("{p}:TYPE?")).await?;
                if !kind.starts_with("EDGE") {
                    return self.read_timing_trigger(source, &kind).await;
                }
                None
            }
            TriggerSource::External => Some("ANED"),
            _ if rto => None,
            _ => Some("EDGE"),
        };
        if let Some(expected) = expected_type {
            let kind = self.q(&format!("{t}:TYPE?")).await?;
            if !kind.starts_with(expected) {
                return Err(self
                    .info
                    .unsupported("reading trigger types other than edge"));
            }
        }
        let slope_query = match source {
            TriggerSource::External if rto => "TRIG1:ANED:SLOP?".to_string(),
            TriggerSource::Line if rto => "TRIG1:POW:SLOP?".to_string(),
            _ => format!("{}:EDGE:SLOP?", self.trig_for(source)),
        };
        let slope = self.q(&slope_query).await?;
        let slope = parse_slope(&slope).ok_or_else(|| Self::parse_err(&slope_query, &slope))?;
        let level = match source {
            TriggerSource::Channel(n) => self.f(&format!("{t}:LEV{n}?")).await?,
            TriggerSource::Digital(n) => self.f(&format!("DIG{n}:THR?")).await?,
            TriggerSource::External if rto => self.f("TRIG1:LEV5?").await?,
            TriggerSource::External => self.f("TRIG:ANED:LEV?").await?,
            _ => 0.0,
        };
        let coupling = match source {
            TriggerSource::Channel(_) if self.is_rtp() => None,
            TriggerSource::Channel(_) => {
                let q = if rto { "TRIG:COUP?" } else { "TRIG:FILT?" };
                let c = self.q(q).await?;
                Some(match c.as_str() {
                    "OFF" => TriggerCoupling::Dc,
                    _ if c.starts_with("RFR") => TriggerCoupling::HfReject,
                    _ if c.starts_with("LFR") => TriggerCoupling::LfReject,
                    _ => return Err(Self::parse_err(q, &c)),
                })
            }
            TriggerSource::External => Some(self.external_coupling().await?),
            _ => None,
        };
        Ok(Trigger::Edge(EdgeTrigger {
            source,
            level,
            slope,
            coupling,
        }))
    }

    async fn set_trigger_sweep(&mut self, sweep: TriggerSweep) -> Result<()> {
        let mode = match sweep {
            TriggerSweep::Auto => "AUTO",
            TriggerSweep::Normal => "NORM",
        };
        self.w(&format!("TRIG:MODE {mode}")).await
    }

    /// Free run (`FRE`) acquires without trigger too, so it reads as `Auto`.
    async fn trigger_sweep(&mut self) -> Result<TriggerSweep> {
        let s = self.q("TRIG:MODE?").await?;
        Ok(if s.starts_with("NORM") {
            TriggerSweep::Normal
        } else {
            TriggerSweep::Auto
        })
    }

    /// `TRIG:HOLD:MODE TIME` + `TRIG:HOLD:TIME`, or `OFF` (MXO4 l.49095,
    /// l.49208; RTO6 l.73269, l.73315, suffix omitted). Not available with
    /// the external trigger input as source (the instrument reports an
    /// error).
    async fn set_trigger_holdoff(&mut self, holdoff: Option<f64>) -> Result<()> {
        self.need(Feature::TriggerHoldoff, "trigger holdoff")?;
        match holdoff {
            Some(t) if !(t.is_finite() && t > 0.0) => {
                return Err(Error::InvalidArgument(format!(
                    "holdoff {t} s must be > 0 (None switches it off)"
                )));
            }
            Some(t) => {
                self.w("TRIG:HOLD:MODE TIME").await?;
                self.w(&format!("TRIG:HOLD:TIME {t}")).await?;
            }
            None => self.w("TRIG:HOLD:MODE OFF").await?,
        }
        self.check().await
    }

    /// Mode `AUTO` reports the resulting time (`TRIG:HOLD:AUT?`); event and
    /// random holdoff have no single time and fail with
    /// [`Error::Unsupported`].
    async fn trigger_holdoff(&mut self) -> Result<Option<f64>> {
        self.need(Feature::TriggerHoldoff, "trigger holdoff")?;
        let mode = self.q("TRIG:HOLD:MODE?").await?;
        match mode.as_str() {
            "OFF" => Ok(None),
            "TIME" => Ok(Some(self.f("TRIG:HOLD:TIME?").await?)),
            "AUTO" => Ok(Some(self.f("TRIG:HOLD:AUT?").await?)),
            _ if mode.starts_with("EVEN") || mode.starts_with("RAND") => Err(self
                .info
                .unsupported("reading event or random trigger holdoff")),
            _ => Err(Self::parse_err("TRIG:HOLD:MODE?", &mode)),
        }
    }

    // ---- Math -----------------------------------------------------------

    /// Arithmetic: `CALC:MATH<n>:EXPR 'C1+C2'` (RTO: `'Ch1Wfm1+Ch2Wfm1'`)
    /// and `STAT ON` (MXO4 l.51538, RTO6 l.75343).
    ///
    /// FFT on MXO: the instrument computes spectra separately from math
    /// waveforms (`CALC:SPEC<n>`, 1–4, MXO4 chapter 18.16); its math has no
    /// FFT operator. Math `n` with an FFT uses spectrum `n` and switches math
    /// waveform `n` off, so slots 1–4 hold either. On RTO/RTP the FFT is a
    /// math waveform, `'fftmag(Ch1Wfm1)'` with `CALC:MATH<n>:FFT:…` settings
    /// (RTO6 l.11868, l.81852). Windows: `Blackman` is the instrument's
    /// Blackman-Harris. `None` switches math `n` (and on MXO spectrum `n`) off.
    async fn set_math(&mut self, math: u8, function: Option<&MathFunction>) -> Result<()> {
        self.need(Feature::Math, "math channels")?;
        self.check_math(math)?;
        let mxo = self.line == Line::Mxo;
        let m = format!("CALC:MATH{math}");
        let mut cmds = Vec::new();
        match function {
            None => {
                cmds.push(format!("{m}:STAT OFF"));
                if mxo && math <= MXO_SPECTRA {
                    cmds.push(format!("CALC:SPEC{math}:STAT OFF"));
                }
            }
            Some(MathFunction::Fft(f)) => {
                self.need(Feature::Fft, "FFT")?;
                let src = self.math_operand(f.source)?;
                if let Some(span) = f.span
                    && !(span.is_finite() && span > 0.0)
                {
                    return Err(Error::InvalidArgument(format!(
                        "FFT span {span} Hz must be > 0"
                    )));
                }
                if f.center.is_some_and(|c| !c.is_finite()) {
                    return Err(Error::InvalidArgument("FFT centre must be finite".into()));
                }
                let (node, sour, wind, cent) = if mxo {
                    if math > MXO_SPECTRA {
                        return Err(Error::InvalidArgument(format!(
                            "FFT on math {math}: the MXO has spectra 1..={MXO_SPECTRA}"
                        )));
                    }
                    cmds.push(format!("{m}:STAT OFF"));
                    let s = format!("CALC:SPEC{math}");
                    (
                        s.clone(),
                        format!("{s}:SOUR {src}"),
                        format!("{s}:FREQ:WIND:TYPE"),
                        format!("{s}:FREQ:CENT"),
                    )
                } else {
                    (
                        format!("{m}:FFT"),
                        format!("{m}:EXPR 'fftmag({src})'"),
                        format!("{m}:FFT:WIND:TYPE"),
                        format!("{m}:FFT:CFR"),
                    )
                };
                let span = if mxo {
                    format!("{node}:FREQ:SPAN")
                } else {
                    format!("{node}:SPAN")
                };
                cmds.push(sour);
                if let Some(w) = f.window {
                    let cmd = window_cmd(w).ok_or_else(|| {
                        Error::InvalidArgument(format!(
                            "{} has no Blackman FFT window, only Blackman-Harris",
                            self.info.family
                        ))
                    })?;
                    cmds.push(format!("{wind} {cmd}"));
                }
                cmds.extend(f.unit.map(|u| format!("{node}:MAGN:SCAL {}", unit_cmd(u))));
                cmds.extend(f.center.map(|c| format!("{cent} {c}")));
                cmds.extend(f.span.map(|s| format!("{span} {s}")));
                cmds.push(if mxo {
                    format!("{node}:STAT ON")
                } else {
                    format!("{m}:STAT ON")
                });
            }
            Some(function) => {
                let (a, op, b) = match *function {
                    MathFunction::Add(a, b) => (a, '+', b),
                    MathFunction::Subtract(a, b) => (a, '-', b),
                    MathFunction::Multiply(a, b) => (a, '*', b),
                    MathFunction::Divide(a, b) => (a, '/', b),
                    _ => return Err(self.info.unsupported("this math function")),
                };
                let expr = format!("{}{op}{}", self.math_operand(a)?, self.math_operand(b)?);
                cmds.push(format!("{m}:EXPR '{expr}'"));
                cmds.push(format!("{m}:STAT ON"));
            }
        }
        for cmd in &cmds {
            self.w(cmd).await?;
        }
        self.check().await
    }

    /// Expressions other than `a+b`, `a-b`, `a*b`, `a/b` and RTO
    /// `fftmag(x)` fail with [`Error::Unsupported`]. FFT `window` and `unit`
    /// are `None` for instrument settings the API has no variant for
    /// (Gaussian, Kaiser-Bessel; dBm, dBµV, …).
    async fn math(&mut self, math: u8) -> Result<Option<MathFunction>> {
        self.need(Feature::Math, "math channels")?;
        self.check_math(math)?;
        let m = format!("CALC:MATH{math}");
        let on = self.b(&format!("{m}:STAT?")).await?;
        if self.line == Line::Mxo {
            if on {
                let e = self.q(&format!("{m}:EXPR?")).await?;
                return match parse_expression(&e) {
                    Some(Ok(f)) => Ok(Some(f)),
                    _ => Err(self.info.unsupported("reading this math expression")),
                };
            }
            if math > MXO_SPECTRA || !self.b(&format!("CALC:SPEC{math}:STAT?")).await? {
                return Ok(None);
            }
            let s = format!("CALC:SPEC{math}");
            let src = self.q(&format!("{s}:SOUR?")).await?;
            let source = parse_operand(&src).ok_or_else(|| parse_err("CALC:SPEC:SOUR?", &src))?;
            let fft = self
                .read_fft(
                    source,
                    &format!("{s}:FREQ:WIND:TYPE?"),
                    &format!("{s}:MAGN:SCAL?"),
                    &format!("{s}:FREQ:CENT?"),
                    &format!("{s}:FREQ:SPAN?"),
                )
                .await?;
            return Ok(Some(MathFunction::Fft(fft)));
        }
        if !on {
            return Ok(None);
        }
        let e = self.q(&format!("{m}:EXPR?")).await?;
        match parse_expression(&e) {
            Some(Ok(f)) => Ok(Some(f)),
            Some(Err(source)) => {
                let fft = self
                    .read_fft(
                        source,
                        &format!("{m}:FFT:WIND:TYPE?"),
                        &format!("{m}:FFT:MAGN:SCAL?"),
                        &format!("{m}:FFT:CFR?"),
                        &format!("{m}:FFT:SPAN?"),
                    )
                    .await?;
                Ok(Some(MathFunction::Fft(fft)))
            }
            None => Err(self.info.unsupported("reading this math expression")),
        }
    }

    /// MXO: `CALC:SPEC<n>:WAV:NORM:DATA?`, whose header gives the frequency
    /// of the first and last bin (MXO4 l.53920). RTO/RTP:
    /// `CALC:MATH<n>:DATA?` after checking `DATA:STYP?` is `SPEC` (RTO6
    /// l.82556). Fails with [`Error::InvalidArgument`] if the unit is not
    /// dBV or linear.
    async fn read_spectrum(&mut self, math: u8) -> Result<Spectrum> {
        self.need(Feature::Fft, "FFT")?;
        self.check_math(math)?;
        let (node, unit_query) = match self.line {
            Line::Mxo if math > MXO_SPECTRA => {
                return Err(Error::InvalidArgument(format!(
                    "FFT on math {math}: the MXO has spectra 1..={MXO_SPECTRA}"
                )));
            }
            Line::Mxo => (
                format!("CALC:SPEC{math}:WAV:NORM"),
                format!("CALC:SPEC{math}:MAGN:SCAL?"),
            ),
            Line::Rto => {
                let kind = self.q(&format!("CALC:MATH{math}:DATA:STYP?")).await?;
                if !kind.starts_with("SPEC") {
                    return Err(Error::InvalidArgument(format!(
                        "math {math} is not an FFT (signal type {kind})"
                    )));
                }
                (
                    format!("CALC:MATH{math}"),
                    format!("CALC:MATH{math}:FFT:MAGN:SCAL?"),
                )
            }
        };
        let u = self.q(&unit_query).await?;
        let unit = parse_unit(&u).ok_or_else(|| {
            Error::InvalidArgument(format!(
                "spectrum unit {u} is neither dBV nor linear; set it with set_math"
            ))
        })?;
        let (f0, df, values) = self.fetch(&node).await?;
        Ok(Spectrum {
            source: Source::Math(math),
            f0,
            df,
            unit,
            values,
        })
    }

    // ---- Digital channels -----------------------------------------------

    /// MXO `DIG<n>:STAT` (MXO4 l.99683), RTO/RTP `DIG<n>:DISP` (RTO6
    /// l.135871); both enable logic group/bus 1. The threshold
    /// `DIG<n>:THR` applies to the group D0–3, D4–7, D8–11 or D12–15
    /// (MXO4 l.99731, RTO6 l.135965).
    async fn configure_digital(&mut self, channel: u8, config: &DigitalConfig) -> Result<()> {
        self.check_digital(channel)?;
        if config.threshold.is_some_and(|t| !t.is_finite()) {
            return Err(Error::InvalidArgument("threshold must be finite".into()));
        }
        let state = match self.line {
            Line::Mxo => "STAT",
            Line::Rto => "DISP",
        };
        if let Some(on) = config.enabled {
            self.w(&format!("DIG{channel}:{state} {}", on_off(on)))
                .await?;
        }
        if let Some(v) = config.threshold {
            self.w(&format!("DIG{channel}:THR {v}")).await?;
        }
        self.check().await
    }

    async fn digital(&mut self, channel: u8) -> Result<DigitalConfig> {
        self.check_digital(channel)?;
        let state = match self.line {
            Line::Mxo => "STAT",
            Line::Rto => "DISP",
        };
        let enabled = self.b(&format!("DIG{channel}:{state}?")).await?;
        let threshold = self.f(&format!("DIG{channel}:THR?")).await?;
        Ok(DigitalConfig {
            enabled: Some(enabled),
            threshold: Some(threshold),
        })
    }

    // ---- Data -----------------------------------------------------------

    /// Reads the complete record. On RTO/RTP this switches off X values
    /// and multichannel export (`EXP:WAV:INCX OFF`, `EXP:WAV:MULT OFF`).
    /// Digital channels: `DIG<n>:DATA?` (MXO4 l.54016, RTO6 l.137101).
    async fn read_waveform(&mut self, source: Source) -> Result<Waveform> {
        let node = self.data_node(source)?;
        self.read_node(source, &node).await
    }

    /// Uses measurement place 8 and switches it off afterwards. Returns NaN
    /// when the instrument cannot measure (no edge found, …).
    async fn measure(&mut self, source: Source, measurement: Measurement) -> Result<f64> {
        let src = self.meas_source(source)?;
        let m = MEAS_PLACE;
        if self.line == Line::Rto {
            self.w(&format!("MEAS{m}:CAT AMPT")).await?;
        }
        self.w(&format!("MEAS{m}:SOUR {src}")).await?;
        self.w(&format!("MEAS{m}:MAIN {}", measurement_cmd(measurement)))
            .await?;
        self.w(&format!("MEAS{m}:ENAB ON")).await?;
        self.t.wait_complete().await?;
        let result = self.f(&format!("MEAS{m}:RES:ACT?")).await;
        self.w(&format!("MEAS{m}:ENAB OFF")).await?;
        let v = result?;
        Ok(if v.abs() >= SCPI_NAN { f64::NAN } else { v })
    }

    /// MXO: `HCOP:DATA?`, PNG only. RTO/RTP: saves the image to a
    /// temporary file on the instrument, reads it with `MMEM:DATA?` and
    /// deletes it. The image shows what the display shows; in remote state
    /// that may be a static picture unless `SYST:DISP:UPD ON` is set.
    async fn screenshot(&mut self, format: ImageFormat) -> Result<Vec<u8>> {
        match self.line {
            Line::Mxo => {
                if format != ImageFormat::Png {
                    return Err(self.info.unsupported("screenshots other than PNG"));
                }
                Ok(self.t.query_block("HCOP:DATA?").await?)
            }
            Line::Rto => {
                let (lang, ext) = match format {
                    ImageFormat::Png => ("PNG", "png"),
                    ImageFormat::Bmp => ("BMP", "bmp"),
                    ImageFormat::Jpeg => ("JPG", "jpg"),
                };
                let file = format!("'{SCREENSHOT_FILE}.{ext}'");
                self.w("HCOP:DEST 'MMEM'").await?;
                self.w(&format!("HCOP:DEV:LANG {lang}")).await?;
                self.w(&format!("MMEM:NAME {file}")).await?;
                self.t.query("HCOP:IMM;*OPC?").await?;
                let data = self.t.query_block(&format!("MMEM:DATA? {file}")).await;
                self.w(&format!("MMEM:DEL {file}")).await?;
                Ok(data?)
            }
        }
    }

    // ---- Segmented memory -----------------------------------------------

    /// Fast segmentation: `ACQ:SEGM:MAX OFF`, `ACQ:COUN n`, `ACQ:SEGM:STAT
    /// ON` (MXO4 l.47568, l.45730; RTO6 l.68366). `ACQ:COUN` is also the
    /// average count and the number of acquisitions of `SING`.
    async fn configure_segments(&mut self, segments: Option<u32>) -> Result<()> {
        self.need(Feature::Segmented, "segmented memory")?;
        match segments {
            Some(n) if !(1..=MAX_SEGMENTS).contains(&n) => {
                return Err(Error::InvalidArgument(format!(
                    "{n} segments not in 1..={MAX_SEGMENTS}"
                )));
            }
            Some(n) => {
                self.w("ACQ:SEGM:MAX OFF").await?;
                self.w(&format!("ACQ:COUN {n}")).await?;
                self.w("ACQ:SEGM:STAT ON").await?;
            }
            None => self.w("ACQ:SEGM:STAT OFF").await?,
        }
        self.check().await
    }

    /// With `ACQ:SEGM:MAX ON` the count is what the last series acquired
    /// (`ACQ:AVA?`).
    async fn segments(&mut self) -> Result<Option<u32>> {
        self.need(Feature::Segmented, "segmented memory")?;
        if !self.b("ACQ:SEGM:STAT?").await? {
            return Ok(None);
        }
        let n = if self.b("ACQ:SEGM:MAX?").await? {
            self.f("ACQ:AVA?").await?
        } else {
            self.f("ACQ:COUN?").await?
        };
        Ok(Some(n.round() as u32))
    }

    /// Reads from the history: index 1 (oldest) of `n = ACQ:AVA?`
    /// acquisitions is history index `-(n-1)`, index `n` is 0, the newest
    /// (MXO4 l.51762, RTO6 l.75944). MXO: `ACQ:HIST:CURR` for any channel,
    /// math or digital source. RTO/RTP: `CHAN<c>:HIST:CURR`, analog channels
    /// only. History is switched off again afterwards.
    async fn read_segment(&mut self, source: Source, index: u32) -> Result<Waveform> {
        self.need(Feature::Segmented, "segmented memory")?;
        let node = match (self.line, source) {
            (_, Source::Reference(_)) | (Line::Rto, Source::Math(_) | Source::Digital(_)) => {
                return Err(Error::InvalidArgument(format!(
                    "{source} has no history on {}",
                    self.info.family
                )));
            }
            _ => self.data_node(source)?,
        };
        if index == 0 {
            return Err(Error::InvalidArgument(
                "segment index starts at 1 (oldest)".into(),
            ));
        }
        let available = self.f("ACQ:AVA?").await?.round() as i64;
        if i64::from(index) > available {
            return Err(Error::InvalidArgument(format!(
                "segment {index} not acquired ({available} available)"
            )));
        }
        let history = i64::from(index) - available;
        let hist = match source {
            Source::Channel(c) if self.line == Line::Rto => format!("CHAN{c}:HIST"),
            _ => "ACQ:HIST".to_string(),
        };
        self.w(&format!("{hist}:STAT ON")).await?;
        self.w(&format!("{hist}:CURR {history}")).await?;
        self.t.wait_complete().await?;
        let result = self.read_node(source, &node).await;
        self.w(&format!("{hist}:STAT OFF")).await?;
        result
    }

    // ---- Setups and references ------------------------------------------

    /// `*SAV <slot>`, slots 1..=99 (MXO4 l.43293, RTO6 l.65853).
    async fn save_setup(&mut self, slot: u8) -> Result<()> {
        self.need(Feature::SetupSlots, "setup slots")?;
        check_slot(slot)?;
        self.w(&format!("*SAV {slot}")).await?;
        self.check().await
    }

    /// `*RCL <slot>`.
    async fn recall_setup(&mut self, slot: u8) -> Result<()> {
        self.need(Feature::SetupSlots, "setup slots")?;
        check_slot(slot)?;
        self.w(&format!("*RCL {slot}")).await?;
        self.t.wait_complete().await?;
        self.check().await
    }

    /// There is no `*LRN?` or `SYST:SET?`: saves a saveset file with
    /// `MMEM:SAV`, reads it with `MMEM:DATA?` and deletes it (MXO4 l.52904,
    /// l.52859; RTO6 l.86424, l.86370). Waveform generator settings are not
    /// included (MXO4 l.52904).
    async fn setup(&mut self) -> Result<Vec<u8>> {
        self.need(Feature::SetupTransfer, "setup transfer")?;
        let file = format!("'{}'", self.setup_file());
        self.w(&format!("MMEM:SAV {file}")).await?;
        self.t.wait_complete().await?;
        let data = self.t.query_block(&format!("MMEM:DATA? {file}")).await;
        self.w(&format!("MMEM:DEL {file}")).await?;
        Ok(data?)
    }

    /// Writes the file with `MMEM:DATA`, loads it with `MMEM:RCL` and
    /// deletes it. The file is sent binary-safe as a block.
    async fn restore_setup(&mut self, setup: &[u8]) -> Result<()> {
        self.need(Feature::SetupTransfer, "setup transfer")?;
        if setup.is_empty() {
            return Err(Error::InvalidArgument("empty setup".into()));
        }
        let file = format!("'{}'", self.setup_file());
        self.t
            .write_block(&format!("MMEM:DATA {file},"), setup)
            .await?;
        self.w(&format!("MMEM:RCL {file}")).await?;
        self.t.wait_complete().await?;
        self.w(&format!("MMEM:DEL {file}")).await?;
        self.check().await
    }

    /// `REFC<r>:SOUR` + `REFC<r>:UPD` (MXO4 l.52049, l.52100; RTO6 l.74700,
    /// l.74770). Sources as in measurements: `C1`/`C1W1`, `M1`, `R1`.
    async fn save_reference(&mut self, source: Source, reference: u8) -> Result<()> {
        self.need(Feature::References, "reference waveforms")?;
        check_reference(reference)?;
        let src = self.meas_source(source)?;
        self.w(&format!("REFC{reference}:SOUR {src}")).await?;
        self.w(&format!("REFC{reference}:UPD")).await?;
        self.t.wait_complete().await?;
        self.check().await
    }

    /// `REFC<r>:STAT`.
    async fn show_reference(&mut self, reference: u8, on: bool) -> Result<()> {
        self.need(Feature::References, "reference waveforms")?;
        check_reference(reference)?;
        self.w(&format!("REFC{reference}:STAT {}", on_off(on)))
            .await?;
        self.check().await
    }
}

fn check_slot(slot: u8) -> Result<()> {
    if SETUP_SLOTS.contains(&slot) {
        Ok(())
    } else {
        Err(Error::InvalidArgument(format!(
            "setup slot {slot} not in {SETUP_SLOTS:?}"
        )))
    }
}

fn check_reference(r: u8) -> Result<()> {
    if (1..=4).contains(&r) {
        Ok(())
    } else {
        Err(Error::InvalidArgument(format!(
            "reference {r} does not exist (1..=4)"
        )))
    }
}

/// What this driver supports on `family`.
pub(crate) fn features(family: Family) -> Features {
    // All six families document every command used here, both lines
    // (see the module docs); digital channels need the MSO option.
    let f = Features::of(&[
        Feature::ForceTrigger,
        Feature::AcquisitionSettings,
        Feature::SampleRate,
        Feature::Measurements,
        Feature::Screenshots,
        Feature::PulseWidthTrigger,
        Feature::RuntTrigger,
        Feature::TimeoutTrigger,
        Feature::WindowTrigger,
        Feature::SlewRateTrigger,
        Feature::TriggerHoldoff,
        Feature::Math,
        Feature::Fft,
        Feature::DigitalChannels,
        Feature::SetupSlots,
        Feature::SetupTransfer,
        Feature::References,
        Feature::Segmented,
    ]);
    match family {
        Family::Rto6 | Family::Rtp => f.with(Feature::CurrentChannels),
        _ => f,
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::drivers::fake::Fake;
    use crate::{Identity, Protocol, Resource};

    fn driver(model: &str, channels: u8, fake: Fake) -> RsMxo<Fake> {
        let identity = Identity::parse(&format!("Rohde&Schwarz,{model},1335.5050k04/100222,2.0.0"));
        let info = ScopeInfo {
            family: Family::from_identity(&identity).unwrap(),
            analog_channels: Some(channels),
            identity,
            protocol: Protocol::Vxi11,
            resource: Resource::vxi11("192.0.2.1"),
        };
        RsMxo::new(fake, info)
    }

    fn mxo(fake: Fake) -> RsMxo<Fake> {
        driver("MXO4", 4, fake)
    }

    fn rto(fake: Fake) -> RsMxo<Fake> {
        driver("RTO6", 4, fake)
    }

    fn real_block(samples: &[f32]) -> Vec<u8> {
        let len = (samples.len() * 4).to_string();
        let mut block = format!("#{}{len}", len.len()).into_bytes();
        samples
            .iter()
            .for_each(|v| block.extend_from_slice(&v.to_le_bytes()));
        block.push(b'\n');
        block
    }

    #[tokio::test]
    async fn configure_channel_sends_documented_commands() {
        let fake = Fake::new().reply("CHAN2:COUP?", "DCL");
        let mut d = mxo(fake);
        let c = ChannelConfig::new()
            .enabled(true)
            .probe_attenuation(10.0)
            .scale(0.5)
            .offset(-1.25)
            .coupling(Coupling::Ac)
            .bandwidth(BandwidthLimit::Hz(200e6));
        d.configure_channel(2, &c).await.unwrap();
        assert_eq!(
            d.t.writes(),
            [
                "CHAN2:COUP?",
                "CHAN2:STAT ON",
                "PROB2:SET:ATT:MODE MAN",
                "PROB2:SET:ATT:MAN 10",
                "CHAN2:COUP AC",
                "CHAN2:SCAL 0.5",
                "CHAN2:OFFS -1.25",
                "CHAN2:BAND B200",
                "SYST:ERR?",
            ]
        );
    }

    #[tokio::test]
    async fn rto_ground_and_bandwidth() {
        let mut d = rto(Fake::new());
        let c = ChannelConfig::new()
            .coupling(Coupling::Ground)
            .impedance(Impedance::FiftyOhm)
            .bandwidth(BandwidthLimit::Hz(800e6));
        // Ground with an explicit termination still needs the AC/DC part.
        let mut d2 = rto(Fake::new().reply("CHAN1:COUP?", "DCL"));
        d2.configure_channel(1, &c).await.unwrap();
        assert_eq!(
            d2.t.writes(),
            [
                "CHAN1:COUP?",
                "CHAN1:COUP DC",
                "CHAN1:GND ON",
                "CHAN1:BAND B800",
                "SYST:ERR?"
            ]
        );

        d.configure_channel(
            1,
            &ChannelConfig::new()
                .coupling(Coupling::Dc)
                .impedance(Impedance::OneMegohm),
        )
        .await
        .unwrap();
        assert_eq!(
            d.t.writes(),
            ["CHAN1:COUP DCL", "CHAN1:GND OFF", "SYST:ERR?"]
        );
    }

    #[tokio::test]
    async fn family_limits_are_checked_before_sending() {
        let mut m = mxo(Fake::new());
        assert!(matches!(
            m.configure_channel(
                1,
                &ChannelConfig::new().scale(1.0).coupling(Coupling::Ground)
            )
            .await,
            Err(Error::InvalidArgument(_))
        ));
        // 1.5 GHz exists on MXO 5 but not on MXO 4.
        let bw = ChannelConfig::new()
            .scale(1.0)
            .bandwidth(BandwidthLimit::Hz(1.5e9));
        assert!(matches!(
            m.configure_channel(1, &bw).await,
            Err(Error::InvalidArgument(_))
        ));
        assert!(m.t.writes().is_empty(), "nothing may be sent");

        let mut m5 = driver("MXO58", 8, Fake::new());
        m5.configure_channel(8, &bw).await.unwrap();
        assert_eq!(m5.t.writes()[1], "CHAN8:BAND B1G5");

        let mut rtp = driver("RTP", 4, Fake::new());
        let bw20 = ChannelConfig::new().bandwidth(BandwidthLimit::Hz(20e6));
        assert!(matches!(
            rtp.configure_channel(1, &bw20).await,
            Err(Error::InvalidArgument(_))
        ));
        assert!(rtp.t.writes().is_empty());

        let ac50 = ChannelConfig::new()
            .coupling(Coupling::Ac)
            .impedance(Impedance::FiftyOhm);
        assert!(rto(Fake::new()).configure_channel(1, &ac50).await.is_err());
        assert!(matches!(
            mxo(Fake::new()).channel(5).await,
            Err(Error::InvalidArgument(_))
        ));
    }

    #[tokio::test]
    async fn reads_mxo_channel_back() {
        let fake = Fake::new()
            .reply("CHAN1:STAT?", "1")
            .reply("CHAN1:SCAL?", "5.0E-01")
            .reply("CHAN1:OFFS?", "0.1")
            .reply("CHAN1:COUP?", "DC")
            .reply("CHAN1:BAND?", "2E+08")
            .reply("PROB1:SET:ATT:MODE?", "AUTO")
            .reply("PROB1:SET:ATT?", "10");
        let c = mxo(fake).channel(1).await.unwrap();
        assert_eq!(c.enabled, Some(true));
        assert_eq!((c.scale, c.offset), (Some(0.5), Some(0.1)));
        assert_eq!(c.coupling, Some(Coupling::Dc));
        assert_eq!(c.impedance, Some(Impedance::FiftyOhm));
        assert_eq!(c.bandwidth, Some(BandwidthLimit::Hz(200e6)));
        assert_eq!(c.probe_attenuation, Some(10.0));
    }

    #[tokio::test]
    async fn reads_rto_channel_back() {
        let fake = Fake::new()
            .reply("CHAN3:STAT?", "0")
            .reply("CHAN3:SCAL?", "0.05")
            .reply("CHAN3:OFFS?", "0")
            .reply("CHAN3:COUP?", "DCL")
            .reply("CHAN3:GND?", "1")
            .reply("CHAN3:BAND?", "FULL")
            .reply("PROB3:SET:ATT:MODE?", "MAN")
            .reply("PROB3:SET:ATT:MAN?", "100")
            .reply("PROB3:SET:ATT:UNIT?", "V");
        let c = rto(fake).channel(3).await.unwrap();
        assert_eq!(c.coupling, Some(Coupling::Ground));
        assert_eq!(c.impedance, Some(Impedance::OneMegohm));
        assert_eq!(c.bandwidth, Some(BandwidthLimit::Full));
        assert_eq!(c.probe_attenuation, Some(100.0));
    }

    #[tokio::test]
    async fn rto_current_channel_sets_unit_a_and_gain_in_v_per_a() {
        let fake = Fake::new()
            .reply("PROB2:SET:ATT?", "1")
            .reply("PROB2:SET:ATT:UNIT?", "A");
        let mut d = rto(fake);
        d.configure_channel(
            2,
            &ChannelConfig::new()
                .current_sense(0.05)
                .scale(1.0)
                .offset(4.0),
        )
        .await
        .unwrap();
        assert_eq!(
            d.t.writes(),
            [
                "PROB2:SET:ATT?",
                "PROB2:SET:ATT:MODE MAN",
                "PROB2:SET:ATT:UNIT A",
                "PROB2:SET:GAIN:MAN 0.05",
                "PROB2:SET:ATT:UNIT?",
                "CHAN2:SCAL 1",
                "CHAN2:OFFS 4",
                "SYST:ERR?",
            ]
        );

        let fake = Fake::new()
            .reply("CHAN2:STAT?", "1")
            .reply("CHAN2:SCAL?", "1")
            .reply("CHAN2:OFFS?", "4")
            .reply("CHAN2:COUP?", "DC")
            .reply("CHAN2:GND?", "0")
            .reply("CHAN2:BAND?", "B20")
            .reply("PROB2:SET:ATT:MODE?", "MAN")
            .reply("PROB2:SET:ATT:UNIT?", "A")
            .reply("PROB2:SET:GAIN:MAN?", "0.05");
        let c = rto(fake).channel(2).await.unwrap();
        assert_eq!((c.probe_attenuation, c.current_sense), (None, Some(0.05)));
    }

    #[tokio::test]
    async fn rto_current_channel_needs_a_one_to_one_probe() {
        let mut d = rto(Fake::new().reply("PROB2:SET:ATT?", "10"));
        let err = d
            .configure_channel(2, &ChannelConfig::new().current_sense(0.05))
            .await
            .unwrap_err();
        assert!(
            matches!(err, Error::InvalidArgument(ref m) if m.contains("10:1")),
            "{err}"
        );
        assert_eq!(d.t.writes(), ["PROB2:SET:ATT?"], "nothing changed");
    }

    #[tokio::test]
    async fn rto_unit_that_does_not_switch_is_restored() {
        let fake = Fake::new()
            .reply("PROB2:SET:ATT?", "1")
            .reply("PROB2:SET:ATT:UNIT?", "V");
        let mut d = rto(fake);
        assert!(
            d.configure_channel(2, &ChannelConfig::new().current_sense(0.05))
                .await
                .is_err()
        );
        assert_eq!(*d.t.writes().last().unwrap(), "PROB2:SET:ATT:UNIT V");
    }

    #[tokio::test]
    async fn mxo_refuses_current_channels() {
        let mut d = driver("MXO44", 4, Fake::new());
        let err = d
            .configure_channel(1, &ChannelConfig::new().current_sense(0.05))
            .await
            .unwrap_err();
        assert!(matches!(err, Error::Unsupported { .. }));
    }

    #[tokio::test]
    async fn delay_accounts_for_reference_point() {
        // Reference point at 10 % of 10 divisions, 1 µs/div: the screen
        // centre is (50 - 10) % * 10 µs = 4 µs after the reference point.
        let fake = Fake::new().reply("TIM:REF?", "10").reply("TIM:DIV?", "10");
        let mut d = mxo(fake);
        d.configure_timebase(&TimebaseConfig::new().scale(1e-6).delay(1e-6))
            .await
            .unwrap();
        let w = d.t.writes();
        assert_eq!(w[..3], ["TIM:SCAL 0.000001", "TIM:REF?", "TIM:DIV?"]);
        let pos: f64 = w[3].strip_prefix("TIM:HOR:POS ").unwrap().parse().unwrap();
        assert!((pos + 3e-6).abs() < 1e-15, "{pos}");
    }

    #[tokio::test]
    async fn timebase_reads_delay_back() {
        let fake = Fake::new()
            .reply("TIM:SCAL?", "1E-06")
            .reply("TIM:HOR:POS?", "-3E-06")
            .reply("TIM:REF?", "10")
            .reply("TIM:DIV?", "10");
        let tb = rto(fake).timebase().await.unwrap();
        assert_eq!(tb.scale, Some(1e-6));
        assert!((tb.delay.unwrap() - 1e-6).abs() < 1e-15);

        let mut d = mxo(Fake::new().reply("TIM:REF?", "50"));
        d.configure_timebase(&TimebaseConfig::new().delay(2e-6))
            .await
            .unwrap();
        assert_eq!(
            d.t.writes(),
            ["TIM:REF?", "TIM:HOR:POS 0.000002", "SYST:ERR?"]
        );
    }

    #[tokio::test]
    async fn mxo_edge_trigger_set_and_get() {
        let mut d = mxo(Fake::new());
        let t = EdgeTrigger::new(TriggerSource::Channel(2), 0.25, Slope::Falling)
            .coupling(TriggerCoupling::HfReject);
        d.set_trigger(&Trigger::Edge(t)).await.unwrap();
        assert_eq!(
            d.t.writes(),
            [
                "TRIG:EVEN1:SOUR C2",
                "TRIG:EVEN1:TYPE EDGE",
                "TRIG:EVEN1:EDGE:SLOP NEG",
                "TRIG:EVEN1:LEV2 0.25",
                "TRIG:FILT RFR",
                "SYST:ERR?",
            ]
        );

        let fake = Fake::new()
            .reply("TRIG:EVEN1:SOUR?", "C2")
            .reply("TRIG:EVEN1:TYPE?", "EDGE")
            .reply("TRIG:EVEN1:EDGE:SLOP?", "NEG")
            .reply("TRIG:EVEN1:LEV2?", "0.25")
            .reply("TRIG:FILT?", "RFR");
        assert_eq!(mxo(fake).trigger().await.unwrap(), Trigger::Edge(t));
    }

    #[tokio::test]
    async fn rto_edge_trigger_set_and_get() {
        let mut d = rto(Fake::new());
        let t = EdgeTrigger::new(TriggerSource::Channel(1), -0.5, Slope::Either)
            .coupling(TriggerCoupling::Dc);
        d.set_trigger(&Trigger::Edge(t)).await.unwrap();
        assert_eq!(
            d.t.writes(),
            [
                "TRIG1:SOUR CHAN1",
                "TRIG1:TYPE EDGE",
                "TRIG1:EDGE:SLOP EITH",
                "TRIG1:LEV1 -0.5",
                "TRIG:COUP OFF",
                "SYST:ERR?"
            ]
        );

        let fake = Fake::new()
            .reply("TRIG1:SOUR?", "CHAN1")
            .reply("TRIG1:TYPE?", "EDGE")
            .reply("TRIG1:EDGE:SLOP?", "EITH")
            .reply("TRIG1:LEV1?", "-0.5")
            .reply("TRIG:COUP?", "OFF");
        assert_eq!(rto(fake).trigger().await.unwrap(), Trigger::Edge(t));
    }

    #[tokio::test]
    async fn external_trigger_per_line() {
        let t = EdgeTrigger::new(TriggerSource::External, 1.5, Slope::Rising)
            .coupling(TriggerCoupling::Dc);
        let mut m = mxo(Fake::new().reply("TRIG:ANED:COUP?", "AC"));
        m.set_trigger(&Trigger::Edge(t)).await.unwrap();
        assert_eq!(
            m.t.writes(),
            [
                "TRIG:ANED:COUP?",
                "TRIG:EVEN1:SOUR EXT",
                "TRIG:EVEN1:TYPE ANED",
                "TRIG:EVEN1:EDGE:SLOP POS",
                "TRIG:ANED:LEV 1.5",
                "TRIG:ANED:COUP DCL",
                "TRIG:ANED:FILT OFF",
                "TRIG:ANED:NREJ OFF",
                "SYST:ERR?",
            ]
        );

        let mut r = rto(Fake::new());
        let t = EdgeTrigger::new(TriggerSource::External, 0.1, Slope::Falling)
            .coupling(TriggerCoupling::NoiseReject);
        r.set_trigger(&Trigger::Edge(t)).await.unwrap();
        assert_eq!(
            r.t.writes(),
            [
                "TRIG1:SOUR EXT",
                "TRIG1:TYPE ANED",
                "TRIG1:ANED:SLOP NEG",
                "TRIG1:LEV5 0.1",
                "TRIG1:ANED:FILT OFF",
                "TRIG1:ANED:NREJ ON",
                "SYST:ERR?",
            ]
        );

        let fake = Fake::new()
            .reply("TRIG1:SOUR?", "EXT")
            .reply("TRIG1:TYPE?", "ANED")
            .reply("TRIG1:ANED:SLOP?", "NEG")
            .reply("TRIG1:LEV5?", "0.1")
            .reply("TRIG1:ANED:NREJ?", "1");
        assert_eq!(rto(fake).trigger().await.unwrap(), Trigger::Edge(t));
    }

    #[tokio::test]
    async fn trigger_family_limits() {
        let line = Trigger::Edge(EdgeTrigger::new(TriggerSource::Line, 0.0, Slope::Rising));
        let mut r = rto(Fake::new());
        assert!(matches!(
            r.set_trigger(&line).await,
            Err(Error::InvalidArgument(_))
        ));
        assert!(r.t.writes().is_empty());

        let mut rtp = driver("RTP", 4, Fake::new());
        rtp.set_trigger(&line).await.unwrap();
        assert_eq!(
            rtp.t.writes(),
            ["TRIG1:SOUR LINE", "TRIG1:POW:SLOP POS", "SYST:ERR?"]
        );

        let lf = EdgeTrigger::new(TriggerSource::Channel(1), 0.0, Slope::Rising)
            .coupling(TriggerCoupling::LfReject);
        let mut rtp = driver("RTP", 4, Fake::new());
        assert!(matches!(
            rtp.set_trigger(&Trigger::Edge(lf)).await,
            Err(Error::InvalidArgument(_))
        ));
        assert!(matches!(
            rto(Fake::new()).set_trigger(&Trigger::Edge(lf)).await,
            Err(Error::InvalidArgument(_))
        ));
        let mut m = mxo(Fake::new());
        m.set_trigger(&Trigger::Edge(lf)).await.unwrap();
        assert_eq!(m.t.writes()[4], "TRIG:FILT LFR");
    }

    #[tokio::test]
    async fn reads_real_waveform() {
        let fake = Fake::new()
            .reply("CHAN1:DATA:HEAD?", "-1E-07,9.98E-08,3,1")
            .reply_bytes("CHAN1:DATA?", real_block(&[0.5, -0.25, 1.0]));
        let mut d = mxo(fake);
        let wf = d.read_waveform(Source::Channel(1)).await.unwrap();
        assert_eq!(wf.values, [0.5, -0.25, 1.0]);
        assert_eq!(wf.t0, -1e-7);
        assert!((wf.dt - 0.999e-7).abs() < 1e-20, "{}", wf.dt);
        assert_eq!(
            d.t.writes(),
            [
                "FORM REAL,32",
                "FORM:BORD LSBF",
                "CHAN1:DATA:HEAD?",
                "CHAN1:DATA?"
            ]
        );
    }

    #[tokio::test]
    async fn rto_waveform_disables_x_values_and_multichannel() {
        let fake = Fake::new()
            .reply("CALC:MATH7:DATA:HEAD?", "0,1E-09,2,1")
            .reply_bytes("CALC:MATH7:DATA?", real_block(&[2.0, 3.0]));
        let mut d = rto(fake);
        let wf = d.read_waveform(Source::Math(7)).await.unwrap();
        assert_eq!((wf.t0, wf.dt, wf.values), (0.0, 1e-9, vec![2.0, 3.0]));
        assert_eq!(
            &d.t.writes()[2..4],
            ["EXP:WAV:INCX OFF", "EXP:WAV:MULT OFF"]
        );
        // MXO has only 5 math waveforms.
        assert!(
            mxo(Fake::new())
                .read_waveform(Source::Math(7))
                .await
                .is_err()
        );
    }

    #[tokio::test]
    async fn waveform_errors() {
        let fake = Fake::new()
            .reply("REFC1:DATA:HEAD?", "0,1,5,1")
            .reply_bytes("REFC1:DATA?", b"#14\0\0\0\0".to_vec());
        assert!(mxo(fake).read_waveform(Source::Reference(1)).await.is_err());
        let fake = Fake::new().reply("CHAN1:DATA:HEAD?", "0,1,5,2");
        assert!(matches!(
            mxo(fake).read_waveform(Source::Channel(1)).await,
            Err(Error::Unsupported { .. })
        ));
    }

    #[tokio::test]
    async fn single_then_wait_uses_operation_complete_bit() {
        let fake = Fake::new().reply_seq("*ESR?", ["0", "0", "1"]);
        let mut d = mxo(fake);
        d.single().await.unwrap();
        d.wait_for_acquisition(Duration::from_secs(1))
            .await
            .unwrap();
        assert_eq!(d.t.writes(), ["*ESR?", "SING;*OPC", "*ESR?", "*ESR?"]);
    }

    #[tokio::test]
    async fn run_state_from_measuring_bit() {
        let fake = Fake::new().reply_seq("STAT:OPER:COND?", ["16", "48", "0", "32"]);
        let mut d = rto(fake);
        let mut states = vec![];
        for _ in 0..4 {
            states.push(d.run_state().await.unwrap());
        }
        use RunState::*;
        assert_eq!(states, [Running, Running, Stopped, Stopped]);

        // Without single(): wait polls the same bit.
        let mut d = mxo(Fake::new().reply_seq("STAT:OPER:COND?", ["16", "0"]));
        d.wait_for_acquisition(Duration::from_secs(1))
            .await
            .unwrap();
        assert_eq!(d.t.writes(), ["STAT:OPER:COND?", "STAT:OPER:COND?"]);
    }

    #[tokio::test]
    async fn measurement_per_line() {
        let fake = Fake::new()
            .reply("*OPC?", "1")
            .reply("MEAS8:RES:ACT?", "9.91E+37");
        let mut d = mxo(fake);
        let v = d
            .measure(Source::Channel(3), Measurement::PeakToPeak)
            .await
            .unwrap();
        assert!(v.is_nan());
        assert_eq!(
            d.t.writes(),
            [
                "MEAS8:SOUR C3",
                "MEAS8:MAIN PDEL",
                "MEAS8:ENAB ON",
                "*OPC?",
                "MEAS8:RES:ACT?",
                "MEAS8:ENAB OFF"
            ]
        );

        let fake = Fake::new()
            .reply("*OPC?", "1")
            .reply("MEAS8:RES:ACT?", "1.0E+06");
        let mut d = rto(fake);
        assert_eq!(
            d.measure(Source::Channel(2), Measurement::Frequency)
                .await
                .unwrap(),
            1e6
        );
        assert_eq!(
            &d.t.writes()[..3],
            ["MEAS8:CAT AMPT", "MEAS8:SOUR C2W1", "MEAS8:MAIN FREQ"]
        );
    }

    #[tokio::test]
    async fn acquisition_per_line() {
        let cfg = AcquisitionConfig::new()
            .mode(AcquisitionMode::Average(16))
            .record_length(1_000_000);
        let mut m = mxo(Fake::new());
        m.configure_acquisition(&cfg).await.unwrap();
        assert_eq!(
            m.t.writes(),
            [
                "ACQ:COUN 16",
                "ACQ:TYPE AVER",
                "ACQ:POIN:MODE MAN",
                "ACQ:POIN 1000000",
                "SYST:ERR?"
            ]
        );
        let mut r = rto(Fake::new());
        r.configure_acquisition(&cfg).await.unwrap();
        assert_eq!(
            r.t.writes(),
            [
                "ACQ:COUN 16",
                "ACQ:CDTA ON",
                "CHAN1:TYPE SAMP",
                "CHAN1:ARIT AVER",
                "ACQ:POIN:AUTO RECL",
                "ACQ:POIN 1000000",
                "SYST:ERR?",
            ]
        );
        let hres = AcquisitionConfig::new().mode(AcquisitionMode::HighRes);
        let mut m = mxo(Fake::new());
        assert!(matches!(
            m.configure_acquisition(&hres).await,
            Err(Error::Unsupported { .. })
        ));
        assert!(m.t.writes().is_empty());

        let fake = Fake::new()
            .reply("ACQ:TYPE?", "AVER")
            .reply("ACQ:COUN?", "16")
            .reply("ACQ:POIN?", "1000000");
        assert_eq!(mxo(fake).acquisition().await.unwrap(), cfg);
    }

    #[tokio::test]
    async fn screenshot_per_line() {
        let png = b"#14\x89PNG\n".to_vec();
        let mut m = mxo(Fake::new().reply_bytes("HCOP:DATA?", png.clone()));
        assert_eq!(m.screenshot(ImageFormat::Png).await.unwrap(), b"\x89PNG");
        assert!(m.screenshot(ImageFormat::Bmp).await.is_err());

        let file = r"'C:\Temp\lxi_scope_screenshot.bmp'";
        let fake = Fake::new()
            .reply("HCOP:IMM;*OPC?", "1")
            .reply_bytes(&format!("MMEM:DATA? {file}"), b"#12BM\n".to_vec());
        let mut r = rto(fake);
        assert_eq!(r.screenshot(ImageFormat::Bmp).await.unwrap(), b"BM");
        assert_eq!(
            r.t.writes(),
            [
                "HCOP:DEST 'MMEM'".to_string(),
                "HCOP:DEV:LANG BMP".into(),
                format!("MMEM:NAME {file}"),
                "HCOP:IMM;*OPC?".into(),
                format!("MMEM:DATA? {file}"),
                format!("MMEM:DEL {file}"),
            ]
        );
    }

    #[tokio::test]
    async fn sweep_and_force() {
        let mut d = rto(Fake::new().reply_seq("TRIG:MODE?", ["NORM", "FRE"]));
        d.set_trigger_sweep(TriggerSweep::Normal).await.unwrap();
        d.force_trigger().await.unwrap();
        assert_eq!(d.trigger_sweep().await.unwrap(), TriggerSweep::Normal);
        assert_eq!(d.trigger_sweep().await.unwrap(), TriggerSweep::Auto);
        assert_eq!(d.t.writes()[..2], ["TRIG:MODE NORM", "TRIG:FORC"]);
    }

    fn invalid<T: std::fmt::Debug>(r: Result<T>) -> bool {
        matches!(r, Err(Error::InvalidArgument(_)))
    }

    fn close(a: f64, b: f64) -> bool {
        (a - b).abs() <= 1e-12 * b.abs().max(1e-12)
    }

    #[tokio::test]
    async fn mxo_timing_triggers_send_documented_commands() {
        let mut d = mxo(Fake::new());
        let pw = PulseWidthTrigger::new(
            TriggerSource::Channel(2),
            0.5,
            Polarity::Either,
            TimeCondition::Within {
                min: 1e-6,
                max: 2e-6,
            },
        );
        d.set_trigger(&Trigger::PulseWidth(pw)).await.unwrap();
        assert_eq!(
            d.t.writes(),
            [
                "TRIG:EVEN1:SOUR C2",
                "TRIG:EVEN1:TYPE WIDT",
                "TRIG:EVEN1:WIDT:POL EITH",
                "TRIG:EVEN1:WIDT:RANG WITH",
                "TRIG:EVEN1:WIDT:WIDT 0.0000015",
                "TRIG:EVEN1:WIDT:DELT 0.0000005",
                "TRIG:EVEN1:LEV2 0.5",
                "SYST:ERR?",
            ]
        );

        let mut d = mxo(Fake::new());
        let runt = RuntTrigger::new(TriggerSource::Channel(1), -0.25, 0.75, Polarity::Negative);
        d.set_trigger(&Trigger::Runt(runt)).await.unwrap();
        let win = WindowTrigger::new(TriggerSource::Channel(3), -1.0, 1.0, WindowCondition::Exit);
        d.set_trigger(&Trigger::Window(win)).await.unwrap();
        let slew = SlewRateTrigger::new(
            TriggerSource::Channel(4),
            0.0,
            2.0,
            Slope::Rising,
            TimeCondition::LessThan(1e-9),
        );
        d.set_trigger(&Trigger::SlewRate(slew)).await.unwrap();
        let to = TimeoutTrigger::new(TriggerSource::Digital(3), 9.0, LevelState::Low, 1e-3);
        d.set_trigger(&Trigger::Timeout(to)).await.unwrap();
        assert_eq!(
            d.t.writes(),
            [
                "TRIG:EVEN1:SOUR C1",
                "TRIG:EVEN1:TYPE RUNT",
                "TRIG:EVEN1:RUNT:POL NEG",
                "TRIG:EVEN1:LEV1:RUNT:UPP 0.75",
                "TRIG:EVEN1:LEV1:RUNT:LOW -0.25",
                "TRIG:EVEN1:RUNT:RANG ANY",
                "SYST:ERR?",
                "TRIG:EVEN1:SOUR C3",
                "TRIG:EVEN1:TYPE WIND",
                "TRIG:EVEN1:LEV3:WIND:UPP 1",
                "TRIG:EVEN1:LEV3:WIND:LOW -1",
                "TRIG:EVEN1:WIND:RANG EXIT",
                "SYST:ERR?",
                "TRIG:EVEN1:SOUR C4",
                "TRIG:EVEN1:TYPE SLEW",
                "TRIG:EVEN1:SLEW:SLOP POS",
                "TRIG:EVEN1:LEV4:SLEW:UPP 2",
                "TRIG:EVEN1:LEV4:SLEW:LOW 0",
                "TRIG:EVEN1:SLEW:RANG LTH",
                "TRIG:EVEN1:SLEW:RATE 0.000000001",
                "SYST:ERR?",
                // Digital: no level command, the threshold applies.
                "TRIG:EVEN1:SOUR D3",
                "TRIG:EVEN1:TYPE TIM",
                "TRIG:EVEN1:TIM:RANG LOW",
                "TRIG:EVEN1:TIM:TIME 0.001",
                "SYST:ERR?",
            ]
        );
    }

    #[tokio::test]
    async fn rto_timing_and_digital_triggers() {
        let mut d = rto(Fake::new());
        let runt = RuntTrigger::new(TriggerSource::Channel(2), 0.0, 1.0, Polarity::Either)
            .width(TimeCondition::GreaterThan(5e-9));
        d.set_trigger(&Trigger::Runt(runt)).await.unwrap();
        let pw = PulseWidthTrigger::new(
            TriggerSource::Digital(15),
            0.0,
            Polarity::Either,
            TimeCondition::Outside {
                min: 1e-3,
                max: 3e-3,
            },
        );
        d.set_trigger(&Trigger::PulseWidth(pw)).await.unwrap();
        let edge = EdgeTrigger::new(TriggerSource::Digital(0), 0.0, Slope::Falling);
        d.set_trigger(&Trigger::Edge(edge)).await.unwrap();
        assert_eq!(
            d.t.writes(),
            [
                "TRIG1:SOUR CHAN2",
                "TRIG1:TYPE RUNT",
                "TRIG1:RUNT:POL EITH",
                "TRIG1:LEV2:RUNT:UPP 1",
                "TRIG1:LEV2:RUNT:LOW 0",
                "TRIG1:RUNT:RANG LONG",
                "TRIG1:RUNT:WIDT 0.000000005",
                "SYST:ERR?",
                "TRIG1:SOUR D15",
                "TRIG1:PAR:TYPE WIDT",
                "TRIG1:PAR:WIDT:POL EITH",
                "TRIG1:PAR:WIDT:RANG OUTS",
                "TRIG1:PAR:WIDT:WIDT 0.002",
                "TRIG1:PAR:WIDT:DELT 0.001",
                "SYST:ERR?",
                "TRIG1:SOUR D0",
                "TRIG1:PAR:TYPE EDGE",
                "TRIG1:PAR:EDGE:SLOP NEG",
                "SYST:ERR?",
            ]
        );
    }

    #[tokio::test]
    async fn timing_triggers_are_validated_before_sending() {
        let ch = TriggerSource::Channel(1);
        let bad = [
            // RTO analog width trigger has no 'either' polarity.
            (
                "rto",
                Trigger::PulseWidth(PulseWidthTrigger::new(
                    ch,
                    0.0,
                    Polarity::Either,
                    TimeCondition::LessThan(1e-9),
                )),
            ),
            (
                "mxo",
                Trigger::PulseWidth(PulseWidthTrigger::new(
                    ch,
                    0.0,
                    Polarity::Positive,
                    TimeCondition::Within { min: 2.0, max: 1.0 },
                )),
            ),
            (
                "mxo",
                Trigger::Runt(RuntTrigger::new(
                    TriggerSource::Digital(1),
                    0.0,
                    1.0,
                    Polarity::Positive,
                )),
            ),
            (
                "mxo",
                Trigger::Window(WindowTrigger::new(ch, 1.0, 1.0, WindowCondition::Enter)),
            ),
            (
                "rto",
                Trigger::SlewRate(SlewRateTrigger::new(
                    TriggerSource::External,
                    0.0,
                    1.0,
                    Slope::Rising,
                    TimeCondition::GreaterThan(1e-9),
                )),
            ),
            (
                "mxo",
                Trigger::Timeout(TimeoutTrigger::new(ch, 0.0, LevelState::High, 0.0)),
            ),
            (
                "mxo",
                Trigger::Timeout(TimeoutTrigger::new(
                    TriggerSource::Digital(16),
                    0.0,
                    LevelState::High,
                    1e-6,
                )),
            ),
            (
                "mxo",
                Trigger::Edge(
                    EdgeTrigger::new(TriggerSource::Digital(2), 0.0, Slope::Rising)
                        .coupling(TriggerCoupling::Dc),
                ),
            ),
        ];
        for (line, t) in bad {
            let mut d = if line == "rto" {
                rto(Fake::new())
            } else {
                mxo(Fake::new())
            };
            assert!(invalid(d.set_trigger(&t).await), "{t:?}");
            assert!(d.t.writes().is_empty(), "{t:?}");
        }
    }

    #[tokio::test]
    async fn reads_timing_triggers_back() {
        let fake = Fake::new()
            .reply("TRIG:EVEN1:SOUR?", "C2")
            .reply("TRIG:EVEN1:TYPE?", "WIDT")
            .reply("TRIG:EVEN1:WIDT:POL?", "POS")
            .reply("TRIG:EVEN1:WIDT:RANG?", "OUTS")
            .reply("TRIG:EVEN1:WIDT:WIDT?", "2E-06")
            .reply("TRIG:EVEN1:WIDT:DELT?", "1E-06")
            .reply("TRIG:EVEN1:LEV2?", "0.5");
        let Trigger::PulseWidth(pw) = mxo(fake).trigger().await.unwrap() else {
            panic!("not a pulse-width trigger");
        };
        assert_eq!((pw.source, pw.level), (TriggerSource::Channel(2), 0.5));
        assert_eq!(pw.polarity, Polarity::Positive);
        let TimeCondition::Outside { min, max } = pw.width else {
            panic!("{:?}", pw.width);
        };
        assert!(close(min, 1e-6) && close(max, 3e-6), "{min} {max}");

        let fake = Fake::new()
            .reply("TRIG1:SOUR?", "CHAN3")
            .reply("TRIG1:TYPE?", "RUNT")
            .reply("TRIG1:RUNT:POL?", "NEG")
            .reply("TRIG1:LEV3:RUNT:UPP?", "1")
            .reply("TRIG1:LEV3:RUNT:LOW?", "-1")
            .reply("TRIG1:RUNT:RANG?", "ANY");
        assert_eq!(
            rto(fake).trigger().await.unwrap(),
            Trigger::Runt(RuntTrigger::new(
                TriggerSource::Channel(3),
                -1.0,
                1.0,
                Polarity::Negative
            ))
        );

        let fake = Fake::new()
            .reply("TRIG1:SOUR?", "CHAN1")
            .reply("TRIG1:TYPE?", "SLEW")
            .reply("TRIG1:SLEW:SLOP?", "EITH")
            .reply("TRIG1:LEV1:SLEW:UPP?", "2")
            .reply("TRIG1:LEV1:SLEW:LOW?", "0")
            .reply("TRIG1:SLEW:RANG?", "GTH")
            .reply("TRIG1:SLEW:RATE?", "1E-09");
        assert_eq!(
            rto(fake).trigger().await.unwrap(),
            Trigger::SlewRate(SlewRateTrigger::new(
                TriggerSource::Channel(1),
                0.0,
                2.0,
                Slope::Either,
                TimeCondition::GreaterThan(1e-9)
            ))
        );

        let fake = Fake::new()
            .reply("TRIG:EVEN1:SOUR?", "C1")
            .reply("TRIG:EVEN1:TYPE?", "WIND")
            .reply("TRIG:EVEN1:LEV1:WIND:UPP?", "0.1")
            .reply("TRIG:EVEN1:LEV1:WIND:LOW?", "-0.1")
            .reply("TRIG:EVEN1:WIND:RANG?", "ENT");
        assert_eq!(
            mxo(fake).trigger().await.unwrap(),
            Trigger::Window(WindowTrigger::new(
                TriggerSource::Channel(1),
                -0.1,
                0.1,
                WindowCondition::Enter
            ))
        );
        // Stay-inside window (time condition) has no API variant.
        let fake = Fake::new()
            .reply("TRIG:EVEN1:SOUR?", "C1")
            .reply("TRIG:EVEN1:TYPE?", "WIND")
            .reply("TRIG:EVEN1:LEV1:WIND:UPP?", "0.1")
            .reply("TRIG:EVEN1:LEV1:WIND:LOW?", "-0.1")
            .reply("TRIG:EVEN1:WIND:RANG?", "WITH");
        assert!(matches!(
            mxo(fake).trigger().await,
            Err(Error::Unsupported { .. })
        ));
    }

    #[tokio::test]
    async fn reads_digital_triggers_back() {
        let fake = Fake::new()
            .reply("TRIG1:SOUR?", "D5")
            .reply("TRIG1:PAR:TYPE?", "TIM")
            .reply("TRIG1:PAR:TIM:RANG?", "EITH")
            .reply("TRIG1:PAR:TIM:TIME?", "1E-06")
            .reply("DIG5:THR?", "1.4");
        assert_eq!(
            rto(fake).trigger().await.unwrap(),
            Trigger::Timeout(TimeoutTrigger::new(
                TriggerSource::Digital(5),
                1.4,
                LevelState::Either,
                1e-6
            ))
        );
        let fake = Fake::new()
            .reply("TRIG:EVEN1:SOUR?", "D12")
            .reply("TRIG:EVEN1:TYPE?", "EDGE")
            .reply("TRIG:EVEN1:EDGE:SLOP?", "POS")
            .reply("DIG12:THR?", "0.8");
        assert_eq!(
            mxo(fake).trigger().await.unwrap(),
            Trigger::Edge(EdgeTrigger::new(
                TriggerSource::Digital(12),
                0.8,
                Slope::Rising
            ))
        );
    }

    #[tokio::test]
    async fn holdoff_set_and_get() {
        let mut d = rto(Fake::new());
        d.set_trigger_holdoff(Some(1e-3)).await.unwrap();
        d.set_trigger_holdoff(None).await.unwrap();
        assert_eq!(
            d.t.writes(),
            [
                "TRIG:HOLD:MODE TIME",
                "TRIG:HOLD:TIME 0.001",
                "SYST:ERR?",
                "TRIG:HOLD:MODE OFF",
                "SYST:ERR?"
            ]
        );
        let mut d = mxo(Fake::new());
        assert!(invalid(d.set_trigger_holdoff(Some(0.0)).await));
        assert!(d.t.writes().is_empty());

        let fake = Fake::new()
            .reply_seq("TRIG:HOLD:MODE?", ["TIME", "OFF", "AUTO", "EVEN"])
            .reply("TRIG:HOLD:TIME?", "0.002")
            .reply("TRIG:HOLD:AUT?", "0.0005");
        let mut d = mxo(fake);
        assert_eq!(d.trigger_holdoff().await.unwrap(), Some(0.002));
        assert_eq!(d.trigger_holdoff().await.unwrap(), None);
        assert_eq!(d.trigger_holdoff().await.unwrap(), Some(0.0005));
        assert!(matches!(
            d.trigger_holdoff().await,
            Err(Error::Unsupported { .. })
        ));
    }

    #[tokio::test]
    async fn arithmetic_math_per_line() {
        let f = MathFunction::Subtract(Source::Channel(1), Source::Reference(2));
        let mut m = mxo(Fake::new());
        m.set_math(2, Some(&f)).await.unwrap();
        m.set_math(2, None).await.unwrap();
        assert_eq!(
            m.t.writes(),
            [
                "CALC:MATH2:EXPR 'C1-R2'",
                "CALC:MATH2:STAT ON",
                "SYST:ERR?",
                "CALC:MATH2:STAT OFF",
                "CALC:SPEC2:STAT OFF",
                "SYST:ERR?",
            ]
        );
        let mut r = rto(Fake::new());
        let f = MathFunction::Divide(Source::Channel(3), Source::Math(1));
        r.set_math(8, Some(&f)).await.unwrap();
        assert_eq!(
            r.t.writes(),
            [
                "CALC:MATH8:EXPR 'Ch3Wfm1/Math1'",
                "CALC:MATH8:STAT ON",
                "SYST:ERR?"
            ]
        );

        let fake = Fake::new()
            .reply("CALC:MATH1:STAT?", "1")
            .reply("CALC:MATH1:EXPR?", "\"C1*C2\"");
        assert_eq!(
            mxo(fake).math(1).await.unwrap(),
            Some(MathFunction::Multiply(
                Source::Channel(1),
                Source::Channel(2)
            ))
        );
        let fake = Fake::new()
            .reply("CALC:MATH3:STAT?", "1")
            .reply("CALC:MATH3:EXPR?", "'Ch1Wfm1 + Ref4'");
        assert_eq!(
            rto(fake).math(3).await.unwrap(),
            Some(MathFunction::Add(Source::Channel(1), Source::Reference(4)))
        );
        let fake = Fake::new()
            .reply("CALC:MATH3:STAT?", "1")
            .reply("CALC:MATH3:EXPR?", "'abs(Ch1Wfm1)'");
        assert!(matches!(
            rto(fake).math(3).await,
            Err(Error::Unsupported { .. })
        ));
        let fake = Fake::new().reply("CALC:MATH5:STAT?", "0");
        assert_eq!(mxo(fake).math(5).await.unwrap(), None);

        // MXO 4 has 5 math waveforms, MXO 5 has 8; digital is no operand.
        let mut m = mxo(Fake::new());
        assert!(invalid(m.set_math(6, Some(&f)).await));
        let dig = MathFunction::Add(Source::Digital(0), Source::Channel(1));
        assert!(invalid(m.set_math(1, Some(&dig)).await));
        assert!(m.t.writes().is_empty());
        let mut m5 = driver("MXO58", 8, Fake::new());
        m5.set_math(8, None).await.unwrap();
        assert_eq!(m5.t.writes(), ["CALC:MATH8:STAT OFF", "SYST:ERR?"]);
    }

    #[tokio::test]
    async fn fft_math_per_line() {
        let fft = FftConfig::new(Source::Channel(2))
            .window(FftWindow::FlatTop)
            .unit(SpectrumUnit::Dbv)
            .center(1e6)
            .span(2e6);
        let mut m = mxo(Fake::new());
        m.set_math(1, Some(&MathFunction::Fft(fft))).await.unwrap();
        assert_eq!(
            m.t.writes(),
            [
                "CALC:MATH1:STAT OFF",
                "CALC:SPEC1:SOUR C2",
                "CALC:SPEC1:FREQ:WIND:TYPE FLATTOP2",
                "CALC:SPEC1:MAGN:SCAL DBV",
                "CALC:SPEC1:FREQ:CENT 1000000",
                "CALC:SPEC1:FREQ:SPAN 2000000",
                "CALC:SPEC1:STAT ON",
                "SYST:ERR?",
            ]
        );
        let mut r = rto(Fake::new());
        let lin = FftConfig::new(Source::Channel(1))
            .window(FftWindow::Hann)
            .unit(SpectrumUnit::Linear);
        r.set_math(4, Some(&MathFunction::Fft(lin))).await.unwrap();
        assert_eq!(
            r.t.writes(),
            [
                "CALC:MATH4:EXPR 'fftmag(Ch1Wfm1)'",
                "CALC:MATH4:FFT:WIND:TYPE HANN",
                "CALC:MATH4:FFT:MAGN:SCAL LIN",
                "CALC:MATH4:STAT ON",
                "SYST:ERR?",
            ]
        );
        // MXO spectra are 1..=4; spans must be positive.
        let mut m = mxo(Fake::new());
        assert!(invalid(m.set_math(5, Some(&MathFunction::Fft(fft))).await));
        let bad = FftConfig::new(Source::Channel(1)).span(0.0);
        assert!(invalid(m.set_math(1, Some(&MathFunction::Fft(bad))).await));
        assert!(m.t.writes().is_empty());

        let fake = Fake::new()
            .reply("CALC:MATH1:STAT?", "0")
            .reply("CALC:SPEC1:STAT?", "1")
            .reply("CALC:SPEC1:SOUR?", "C2")
            .reply("CALC:SPEC1:FREQ:WIND:TYPE?", "FLATTOP2")
            .reply("CALC:SPEC1:MAGN:SCAL?", "DBV")
            .reply("CALC:SPEC1:FREQ:CENT?", "1E+06")
            .reply("CALC:SPEC1:FREQ:SPAN?", "2E+06");
        assert_eq!(
            mxo(fake).math(1).await.unwrap(),
            Some(MathFunction::Fft(fft))
        );
        let fake = Fake::new()
            .reply("CALC:MATH4:STAT?", "1")
            .reply("CALC:MATH4:EXPR?", "\"FFTmag(Ch1Wfm1)\"")
            .reply("CALC:MATH4:FFT:WIND:TYPE?", "GAUS")
            .reply("CALC:MATH4:FFT:MAGN:SCAL?", "DBM")
            .reply("CALC:MATH4:FFT:CFR?", "5E+08")
            .reply("CALC:MATH4:FFT:SPAN?", "1E+09");
        let Some(MathFunction::Fft(f)) = rto(fake).math(4).await.unwrap() else {
            panic!("not an FFT");
        };
        assert_eq!(f.source, Source::Channel(1));
        assert_eq!((f.window, f.unit), (None, Some(SpectrumUnit::Dbm)));
        assert_eq!((f.center, f.span), (Some(5e8), Some(1e9)));
    }

    #[tokio::test]
    async fn reads_spectrum_per_line() {
        let fake = Fake::new()
            .reply("CALC:SPEC2:MAGN:SCAL?", "DBV")
            .reply("CALC:SPEC2:WAV:NORM:DATA:HEAD?", "0,2000,3,1")
            .reply_bytes(
                "CALC:SPEC2:WAV:NORM:DATA?",
                real_block(&[-10.0, -20.0, -30.0]),
            );
        let mut m = mxo(fake);
        let s = m.read_spectrum(2).await.unwrap();
        assert_eq!((s.source, s.unit), (Source::Math(2), SpectrumUnit::Dbv));
        assert_eq!((s.f0, s.df), (0.0, 1000.0));
        assert_eq!(s.values, [-10.0, -20.0, -30.0]);
        assert_eq!(
            m.t.writes(),
            [
                "CALC:SPEC2:MAGN:SCAL?",
                "FORM REAL,32",
                "FORM:BORD LSBF",
                "CALC:SPEC2:WAV:NORM:DATA:HEAD?",
                "CALC:SPEC2:WAV:NORM:DATA?",
            ]
        );

        let fake = Fake::new()
            .reply("CALC:MATH3:DATA:STYP?", "SPEC")
            .reply("CALC:MATH3:FFT:MAGN:SCAL?", "LIN")
            .reply("CALC:MATH3:DATA:HEAD?", "1E+06,3E+06,2,1")
            .reply_bytes("CALC:MATH3:DATA?", real_block(&[0.5, 0.25]));
        let s = rto(fake).read_spectrum(3).await.unwrap();
        assert_eq!((s.f0, s.df, s.unit), (1e6, 2e6, SpectrumUnit::Linear));

        let fake = Fake::new().reply("CALC:MATH3:DATA:STYP?", "SOUR");
        assert!(invalid(rto(fake).read_spectrum(3).await));
        let fake = Fake::new().reply("CALC:SPEC1:MAGN:SCAL?", "DBUV");
        assert!(invalid(mxo(fake).read_spectrum(1).await));
        assert!(invalid(mxo(Fake::new()).read_spectrum(5).await));
    }

    #[tokio::test]
    async fn digital_channels_per_line() {
        let c = DigitalConfig::new().enabled(true).threshold(1.65);
        let mut m = mxo(Fake::new());
        m.configure_digital(7, &c).await.unwrap();
        let mut r = rto(Fake::new());
        r.configure_digital(0, &c).await.unwrap();
        assert_eq!(m.t.writes(), ["DIG7:STAT ON", "DIG7:THR 1.65", "SYST:ERR?"]);
        assert_eq!(r.t.writes(), ["DIG0:DISP ON", "DIG0:THR 1.65", "SYST:ERR?"]);
        assert!(invalid(m.configure_digital(16, &c).await));

        let fake = Fake::new()
            .reply("DIG3:DISP?", "0")
            .reply("DIG3:THR?", "0.8");
        assert_eq!(
            rto(fake).digital(3).await.unwrap(),
            DigitalConfig::new().enabled(false).threshold(0.8)
        );

        // MXO: data follows FORM (REAL,32 block).
        let fake = Fake::new()
            .reply("DIG2:DATA:HEAD?", "0,2E-09,3,1")
            .reply_bytes("DIG2:DATA?", real_block(&[0.0, 1.0, 1.0]));
        let wf = mxo(fake).read_waveform(Source::Digital(2)).await.unwrap();
        assert_eq!((wf.source, wf.dt), (Source::Digital(2), 1e-9));
        assert_eq!(wf.values, [0.0, 1.0, 1.0]);
        // RTO: comma-separated 0 and 1 whatever the format.
        let fake = Fake::new()
            .reply("DIG9:DATA:HEAD?", "-1E-09,1E-09,3,1")
            .reply("DIG9:DATA?", "1,0,1");
        let wf = rto(fake).read_waveform(Source::Digital(9)).await.unwrap();
        assert_eq!((wf.t0, wf.values), (-1e-9, vec![1.0, 0.0, 1.0]));
        let fake = Fake::new()
            .reply("DIG9:DATA:HEAD?", "0,1,3,1")
            .reply("DIG9:DATA?", "1,0");
        assert!(rto(fake).read_waveform(Source::Digital(9)).await.is_err());
    }

    #[tokio::test]
    async fn segments_configure_and_read() {
        let mut d = mxo(Fake::new());
        d.configure_segments(Some(100)).await.unwrap();
        d.configure_segments(None).await.unwrap();
        assert_eq!(
            d.t.writes(),
            [
                "ACQ:SEGM:MAX OFF",
                "ACQ:COUN 100",
                "ACQ:SEGM:STAT ON",
                "SYST:ERR?",
                "ACQ:SEGM:STAT OFF",
                "SYST:ERR?"
            ]
        );
        assert!(invalid(d.configure_segments(Some(0)).await));

        let fake = Fake::new()
            .reply_seq("ACQ:SEGM:STAT?", ["1", "1", "0"])
            .reply_seq("ACQ:SEGM:MAX?", ["0", "1"])
            .reply("ACQ:COUN?", "100")
            .reply("ACQ:AVA?", "523");
        let mut d = rto(fake);
        assert_eq!(d.segments().await.unwrap(), Some(100));
        assert_eq!(d.segments().await.unwrap(), Some(523));
        assert_eq!(d.segments().await.unwrap(), None);

        // Segment 1 of 5 is the oldest: history index -4.
        let fake = Fake::new()
            .reply("ACQ:AVA?", "5")
            .reply("*OPC?", "1")
            .reply("CHAN2:DATA:HEAD?", "0,1E-09,2,1")
            .reply_bytes("CHAN2:DATA?", real_block(&[1.0, 2.0]));
        let mut m = mxo(fake);
        let wf = m.read_segment(Source::Channel(2), 1).await.unwrap();
        assert_eq!(wf.values, [1.0, 2.0]);
        assert_eq!(
            m.t.writes(),
            [
                "ACQ:AVA?",
                "ACQ:HIST:STAT ON",
                "ACQ:HIST:CURR -4",
                "*OPC?",
                "FORM REAL,32",
                "FORM:BORD LSBF",
                "CHAN2:DATA:HEAD?",
                "CHAN2:DATA?",
                "ACQ:HIST:STAT OFF",
            ]
        );
        let fake = Fake::new()
            .reply("ACQ:AVA?", "5")
            .reply("*OPC?", "1")
            .reply("CHAN1:DATA:HEAD?", "0,1E-09,2,1")
            .reply_bytes("CHAN1:DATA?", real_block(&[1.0, 2.0]));
        let mut r = rto(fake);
        r.read_segment(Source::Channel(1), 5).await.unwrap();
        assert_eq!(
            r.t.writes()[1..3],
            ["CHAN1:HIST:STAT ON", "CHAN1:HIST:CURR 0"]
        );
        assert_eq!(*r.t.writes().last().unwrap(), "CHAN1:HIST:STAT OFF");

        let mut m = mxo(Fake::new().reply("ACQ:AVA?", "5"));
        assert!(invalid(m.read_segment(Source::Channel(1), 6).await));
        assert!(invalid(m.read_segment(Source::Channel(1), 0).await));
        assert!(invalid(
            rto(Fake::new()).read_segment(Source::Math(1), 1).await
        ));
        assert_eq!(m.t.writes(), ["ACQ:AVA?"]);
    }

    #[tokio::test]
    async fn setup_slots_and_transfer() {
        let mut d = mxo(Fake::new().reply("*OPC?", "1"));
        d.save_setup(3).await.unwrap();
        d.recall_setup(3).await.unwrap();
        assert_eq!(
            d.t.writes(),
            ["*SAV 3", "SYST:ERR?", "*RCL 3", "*OPC?", "SYST:ERR?"]
        );
        assert!(invalid(d.save_setup(0).await));
        assert!(invalid(d.recall_setup(100).await));

        let file = r"'C:\Temp\lxi_scope_setup.dfl'";
        let fake = Fake::new()
            .reply("*OPC?", "1")
            .reply_bytes(&format!("MMEM:DATA? {file}"), b"#14<x/>\n".to_vec());
        let mut r = rto(fake);
        let setup = r.setup().await.unwrap();
        assert_eq!(setup, b"<x/>");
        r.restore_setup(&setup).await.unwrap();
        assert_eq!(
            r.t.writes(),
            [
                format!("MMEM:SAV {file}"),
                "*OPC?".into(),
                format!("MMEM:DATA? {file}"),
                format!("MMEM:DEL {file}"),
                format!("MMEM:DATA {file},#14<x/>"),
                format!("MMEM:RCL {file}"),
                "*OPC?".into(),
                format!("MMEM:DEL {file}"),
                "SYST:ERR?".into(),
            ]
        );
        let mut m = mxo(Fake::new());
        assert!(invalid(m.restore_setup(&[]).await));
        assert!(m.t.writes().is_empty());
    }

    #[tokio::test]
    async fn references_per_line() {
        let mut m = mxo(Fake::new().reply("*OPC?", "1"));
        m.save_reference(Source::Math(2), 4).await.unwrap();
        m.show_reference(4, true).await.unwrap();
        assert_eq!(
            m.t.writes(),
            [
                "REFC4:SOUR M2",
                "REFC4:UPD",
                "*OPC?",
                "SYST:ERR?",
                "REFC4:STAT ON",
                "SYST:ERR?"
            ]
        );
        let mut r = rto(Fake::new().reply("*OPC?", "1"));
        r.save_reference(Source::Channel(1), 1).await.unwrap();
        assert_eq!(r.t.writes()[0], "REFC1:SOUR C1W1");
        assert!(invalid(r.show_reference(5, false).await));
        assert!(invalid(r.save_reference(Source::Digital(0), 1).await));
    }

    #[test]
    fn features_per_family() {
        for family in [
            Family::Mxo3,
            Family::Mxo4,
            Family::Mxo5,
            Family::Mxo5c,
            Family::Rto6,
            Family::Rtp,
        ] {
            let f = features(family);
            for feature in [
                Feature::PulseWidthTrigger,
                Feature::RuntTrigger,
                Feature::TimeoutTrigger,
                Feature::WindowTrigger,
                Feature::SlewRateTrigger,
                Feature::TriggerHoldoff,
                Feature::Math,
                Feature::Fft,
                Feature::DigitalChannels,
                Feature::SetupSlots,
                Feature::SetupTransfer,
                Feature::References,
                Feature::Segmented,
            ] {
                assert!(f.contains(feature), "{family} {feature}");
            }
            let rto = matches!(family, Family::Rto6 | Family::Rtp);
            assert_eq!(f.contains(Feature::CurrentChannels), rto, "{family}");
        }
    }
}
