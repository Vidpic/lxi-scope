//! Rohde & Schwarz RT dialect: RTM3000, RTB2000, RTA4000.
//!
//! Commands from the RTM3000 user manual (en_12, chapter 17). The RTB2000 (en_03)
//! and RTA4000 (en_11) manuals document the same commands and parameters,
//! except that the RTB2000 has no 50 Ω input. The RTH1000 is not part of this
//! dialect: it lacks `ACQ:STAT`, `TIM:POS` and the `TRIG:A:EDGE` tree.
//!
//! Facts the conversions rely on:
//! - `TIM:POS` is the time of the reference point relative to the trigger;
//!   `TIM:REF` places the reference point at 8.33, 50 or 91.67 % of the
//!   `TIM:DIV?` (12) divisions.
//! - `CHAN<m>:DATA:HEAD?` returns `XStart,XStop,points,values per sample`,
//!   with XStop the time of the last sample (manual example: −499.8 ns,
//!   500 ns, 5000 points, `XINC?` 200 ps).
//! - `FORM REAL` gives an IEEE 488.2 block of 32-bit floats in volts.
//! - `CHAN:DATA:POIN MAX` (whole memory) only works while stopped; while
//!   running the instrument uses `DEF` (screen points).
//! - `ACQ:STAT?` differs from the manual, see [`acquisition_done`].
//!
//! Verified on an RTM3002 (FW 01.710) over VXI-11 with
//! `tests/hardware.rs`; RTB2000 and RTA4000 only from their manuals.
//!
//! Optional parts, identical in the three manuals (line numbers below are
//! from the RTM3000 manual unless marked):
//! - Trigger types width, runt, rise time (slew rate) and timeout; there is
//!   no window trigger. Width/runt/rise-time limits are `time ± delta`.
//! - The FFT is the single FFT application (`SPECtrum`), not a math
//!   channel: this driver presents it as math 1, see [`FFT_MATH`].
//! - Digital channels D0..D15 need the MSO option; segmented memory and
//!   history need R&S RTM-K15 (RTB/RTA: their history option).
//! - Setup slots are files `/INT/SETTINGS/SLOT<n>.SET` (`MMEM:STOR:STAT`).

use std::time::Duration;

use async_trait::async_trait;
use lxi_transport::{ScpiExt, ScpiTransport};

use crate::{
    AcquisitionConfig, AcquisitionMode, BandwidthLimit, ChannelConfig, Coupling, DigitalConfig,
    EdgeTrigger, Error, Family, Feature, Features, FftConfig, FftWindow, ImageFormat, Impedance,
    LevelState, MathFunction, Measurement, Oscilloscope, Polarity, PulseWidthTrigger, Result,
    RunState, RuntTrigger, ScopeInfo, SlewRateTrigger, Slope, Source, Spectrum, SpectrumUnit,
    TimeCondition, TimebaseConfig, TimeoutTrigger, Trigger, TriggerCoupling, TriggerSource,
    TriggerSweep, Waveform,
};

/// Measurement place used by [`Oscilloscope::measure`]. Places 1..8 exist;
/// the last one is borrowed and switched off again afterwards.
const MEAS_PLACE: u8 = 8;
/// Poll interval while waiting for an acquisition.
const POLL: Duration = Duration::from_millis(20);
/// The instrument reports an invalid measurement as 9.91E37 (SCPI NaN).
const SCPI_NAN: f64 = 9.9e37;
/// Math number under which the FFT application (`SPECtrum`, l.25522) is
/// presented. It is one per instrument and separate from the five
/// `CALC:MATH` equations; math 1 is either an equation or the FFT.
const FFT_MATH: u8 = 1;
/// Directory for setup slots (the instrument's default, l.19360).
const SETUP_DIR: &str = "/INT/SETTINGS";

pub(crate) struct RsRt<T> {
    t: T,
    info: ScopeInfo,
    /// `SING;*OPC` was sent: completion shows up as ESR bit 0.
    opc_armed: bool,
}

impl<T: ScpiTransport> RsRt<T> {
    /// `STAT:OPER:COND?` bit 3 (WTRIgger): armed and waiting.
    async fn waiting_for_trigger(&mut self) -> Result<bool> {
        Ok(self.t.query_i64("STAT:OPER:COND?").await? & 8 != 0)
    }

    pub(crate) fn new(t: T, info: ScopeInfo) -> Self {
        Self {
            t,
            info,
            opc_armed: false,
        }
    }

    async fn w(&mut self, cmd: &str) -> Result<()> {
        Ok(self.t.write(cmd).await?)
    }

    async fn q(&mut self, cmd: &str) -> Result<String> {
        Ok(self.t.query(cmd).await?.to_ascii_uppercase())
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

    /// SCPI node of a waveform source, e.g. `CHAN2`, `CALC:MATH1`, `REFC3`.
    fn data_node(&self, source: Source) -> Result<String> {
        match source {
            Source::Channel(n) => {
                self.info.check_channel(n)?;
                Ok(format!("CHAN{n}"))
            }
            Source::Math(n @ 1..=5) => Ok(format!("CALC:MATH{n}")),
            Source::Reference(n @ 1..=4) => Ok(format!("REFC{n}")),
            other => Err(Error::InvalidArgument(format!(
                "{other} does not exist on this family"
            ))),
        }
    }

    /// Source name in `MEAS<m>:SOUR`: `CH1..4`, `MA1`, `RE1..4`.
    fn meas_source(&self, source: Source) -> Result<String> {
        match source {
            Source::Channel(n) => {
                self.info.check_channel(n)?;
                Ok(format!("CH{n}"))
            }
            Source::Math(1) => Ok("MA1".into()),
            Source::Reference(n @ 1..=4) => Ok(format!("RE{n}")),
            other => Err(Error::InvalidArgument(format!("cannot measure {other}"))),
        }
    }

    /// Screen-centre time minus reference-point time, for the current
    /// reference point. `scale` is the horizontal scale to use.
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
        mut done: impl FnMut(&str) -> bool,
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

    fn invalid(&self, what: impl std::fmt::Display) -> Error {
        Error::InvalidArgument(format!("{what} on {}", self.info.family))
    }

    /// Digital channels `D0..D15` (l.37278).
    fn check_digital(&self, n: u8) -> Result<()> {
        if n > 15 {
            return Err(self.invalid(format_args!(
                "digital channel D{n} does not exist (D0..D15)"
            )));
        }
        Ok(())
    }

    /// Set the FFT span and centre. The RTM3002 (FW 01.710) limits each
    /// by the other (span ≥ about centre / 21, centre ≥ span / 2), clamps
    /// a value outside the limits and reports -222 "Data out of range".
    /// So move both in turn until a round passes without -222, or the
    /// read-back values are within 1 %. Without -222 the scope only rounds:
    /// with a span/RBW ratio of 25 it gives 9540 Hz for 10 kHz, so the
    /// read-back value is then taken as it is.
    async fn fft_span_center(&mut self, span: Option<f64>, center: Option<f64>) -> Result<()> {
        let targets: Vec<(&str, f64)> = [("SPAN", span), ("CENT", center)]
            .into_iter()
            .filter_map(|(n, v)| Some((n, v?)))
            .collect();
        let mut reached = Vec::new();
        for _ in 0..6 {
            reached.clear();
            let mut clamped = false;
            for &(name, target) in &targets {
                self.w(&format!("SPEC:FREQ:{name} {target}")).await?;
                match self.check().await {
                    Ok(()) => {}
                    Err(Error::Transport(lxi_transport::Error::Instrument {
                        code: -222, ..
                    })) => clamped = true,
                    Err(e) => return Err(e),
                }
                let got = self.f(&format!("SPEC:FREQ:{name}?")).await?;
                reached.push((name, target, got));
            }
            if !clamped
                || reached
                    .iter()
                    .all(|(_, t, got)| (got - t).abs() <= 0.01 * t)
            {
                return Ok(());
            }
        }
        let report: Vec<String> = reached
            .iter()
            .map(|(n, t, got)| format!("{n} {t} Hz (reached {got} Hz)"))
            .collect();
        Err(self.invalid(format_args!(
            "FFT out of range at this timebase: {}",
            report.join(", ")
        )))
    }

    fn check_math(&self, n: u8) -> Result<()> {
        if !(1..=5).contains(&n) {
            return Err(self.invalid(format_args!("math {n} does not exist (1..=5)")));
        }
        Ok(())
    }

    fn check_reference(&self, n: u8) -> Result<()> {
        if !(1..=4).contains(&n) {
            return Err(self.invalid(format_args!("reference {n} does not exist (1..=4)")));
        }
        Ok(())
    }

    /// `TRIG:A:SOUR` name and `TRIG:A:LEV<n>` input (1..4 channels, 5
    /// external; l.21311) of a trigger source. Digital sources work for
    /// edge, width and timeout (l.21234) and have no level: their
    /// threshold is the digital channel's ([`Oscilloscope::configure_digital`]).
    fn trigger_input(
        &self,
        source: TriggerSource,
        kind: &str,
        digital: bool,
        line: bool,
    ) -> Result<(String, Option<u8>)> {
        match source {
            TriggerSource::Channel(n) => {
                self.info.check_channel(n)?;
                Ok((format!("CH{n}"), Some(n)))
            }
            TriggerSource::External => Ok(("EXT".to_string(), Some(5))),
            TriggerSource::Line if line => Ok(("LINE".to_string(), None)),
            TriggerSource::Digital(n) if digital => {
                self.check_digital(n)?;
                Ok((format!("D{n}"), None))
            }
            other => Err(self.invalid(format_args!("the {kind} trigger cannot use {other:?}"))),
        }
    }

    /// All commands for `trigger`, validated before anything is sent.
    fn trigger_cmds(&self, trigger: &Trigger) -> Result<Vec<String>> {
        let mut v = Vec::new();
        match trigger {
            Trigger::Edge(e) => {
                let (source, input) = self.trigger_input(e.source, "edge", true, true)?;
                let slope = match e.slope {
                    Slope::Rising => "POS",
                    Slope::Falling => "NEG",
                    Slope::Either => "EITH",
                };
                v.push("TRIG:A:TYPE EDGE".to_string());
                v.push(format!("TRIG:A:SOUR {source}"));
                v.push(format!("TRIG:A:EDGE:SLOP {slope}"));
                if let Some(n) = input {
                    v.push(format!("TRIG:A:LEV{n} {}", e.level));
                }
                if let Some(c) = e
                    .coupling
                    .filter(|_| !matches!(e.source, TriggerSource::Digital(_)))
                {
                    let coupling = match c {
                        TriggerCoupling::Ac => "AC",
                        TriggerCoupling::LfReject => "LFR",
                        TriggerCoupling::Dc
                        | TriggerCoupling::HfReject
                        | TriggerCoupling::NoiseReject => "DC",
                    };
                    v.push(format!("TRIG:A:EDGE:COUP {coupling}"));
                    let hf = on_off(c == TriggerCoupling::HfReject);
                    let noise = on_off(c == TriggerCoupling::NoiseReject);
                    v.push(format!("TRIG:A:EDGE:FILT:HFR {hf}"));
                    v.push(format!("TRIG:A:EDGE:FILT:NREJ {noise}"));
                }
            }
            // l.21490-21542
            Trigger::PulseWidth(t) => {
                let (source, input) = self.trigger_input(t.source, "width", true, false)?;
                let polarity = self.polarity(t.polarity, "width")?;
                let width = self.time_condition(&t.width)?;
                v.push("TRIG:A:TYPE WIDT".to_string());
                v.push(format!("TRIG:A:SOUR {source}"));
                v.push(format!("TRIG:A:WIDT:POL {polarity}"));
                push_time_condition(&mut v, "TRIG:A:WIDT", "WIDT", width);
                if let Some(n) = input {
                    v.push(format!("TRIG:A:LEV{n} {}", t.level));
                }
            }
            // l.21767-21825
            Trigger::Runt(t) => {
                let (source, input) = self.trigger_input(t.source, "runt", false, false)?;
                let n = input.expect("analog trigger input");
                let polarity = self.polarity(t.polarity, "runt")?;
                self.check_band(t.low, t.high)?;
                // No "any width" setting: longer than 0 s.
                let width = match &t.width {
                    Some(c) => self.time_condition(c)?,
                    None => ("LONG", 0.0, None),
                };
                v.push("TRIG:A:TYPE RUNT".to_string());
                v.push(format!("TRIG:A:SOUR {source}"));
                v.push(format!("TRIG:A:RUNT:POL {polarity}"));
                v.push(format!("TRIG:A:LEV{n}:RUNT:UPP {}", t.high));
                v.push(format!("TRIG:A:LEV{n}:RUNT:LOW {}", t.low));
                push_time_condition(&mut v, "TRIG:A:RUNT", "WIDT", width);
            }
            // l.21930-21941
            Trigger::Timeout(t) => {
                let (source, input) = self.trigger_input(t.source, "timeout", true, false)?;
                let range = match t.state {
                    LevelState::High => "HIGH",
                    LevelState::Low => "LOW",
                    LevelState::Either => {
                        return Err(self.invalid("the timeout trigger needs a High or Low state"));
                    }
                };
                self.check_time(t.time)?;
                v.push("TRIG:A:TYPE TIM".to_string());
                v.push(format!("TRIG:A:SOUR {source}"));
                v.push(format!("TRIG:A:TIM:RANG {range}"));
                v.push(format!("TRIG:A:TIM:TIME {}", t.time));
                if let Some(n) = input {
                    v.push(format!("TRIG:A:LEV{n} {}", t.level));
                }
            }
            // Rise-time trigger, l.21842-21912
            Trigger::SlewRate(t) => {
                let (source, input) = self.trigger_input(t.source, "rise-time", false, false)?;
                let n = input.expect("analog trigger input");
                let slope = match t.slope {
                    Slope::Rising => "POS",
                    Slope::Falling => "NEG",
                    Slope::Either => {
                        return Err(
                            self.invalid("the rise-time trigger needs a rising or falling slope")
                        );
                    }
                };
                self.check_band(t.low, t.high)?;
                let time = self.time_condition(&t.time)?;
                v.push("TRIG:A:TYPE RIS".to_string());
                v.push(format!("TRIG:A:SOUR {source}"));
                v.push(format!("TRIG:A:RIS:SLOP {slope}"));
                v.push(format!("TRIG:A:LEV{n}:RIS:UPP {}", t.high));
                v.push(format!("TRIG:A:LEV{n}:RIS:LOW {}", t.low));
                push_time_condition(&mut v, "TRIG:A:RIS", "TIME", time);
            }
            Trigger::Window(_) => return Err(self.info.unsupported("window trigger")),
        }
        Ok(v)
    }

    fn polarity(&self, p: Polarity, kind: &str) -> Result<&'static str> {
        match p {
            Polarity::Positive => Ok("POS"),
            Polarity::Negative => Ok("NEG"),
            Polarity::Either => {
                Err(self.invalid(format_args!("the {kind} trigger has no 'either' polarity")))
            }
        }
    }

    fn check_time(&self, t: f64) -> Result<()> {
        if !(t.is_finite() && t >= 0.0) {
            return Err(self.invalid(format_args!("time {t} s must be finite and >= 0")));
        }
        Ok(())
    }

    fn check_band(&self, low: f64, high: f64) -> Result<()> {
        if !(low.is_finite() && high.is_finite() && low < high) {
            return Err(self.invalid(format_args!("levels need low < high, got {low}, {high}")));
        }
        Ok(())
    }

    /// `RANGe`, nominal time and delta: ranges are `time ± delta`.
    fn time_condition(&self, c: &TimeCondition) -> Result<(&'static str, f64, Option<f64>)> {
        let band = |min: f64, max: f64| -> Result<(f64, Option<f64>)> {
            self.check_time(min)?;
            self.check_time(max)?;
            if min >= max {
                return Err(
                    self.invalid(format_args!("time range needs min < max, got {min}, {max}"))
                );
            }
            Ok(((min + max) / 2.0, Some((max - min) / 2.0)))
        };
        Ok(match *c {
            TimeCondition::LessThan(t) => {
                self.check_time(t)?;
                ("SHOR", t, None)
            }
            TimeCondition::GreaterThan(t) => {
                self.check_time(t)?;
                ("LONG", t, None)
            }
            TimeCondition::Within { min, max } => {
                let (t, d) = band(min, max)?;
                ("WITH", t, d)
            }
            TimeCondition::Outside { min, max } => {
                let (t, d) = band(min, max)?;
                ("OUTS", t, d)
            }
        })
    }

    /// Reads `<prefix>:RANG?`, `<prefix>:<value>?` and, for ranges,
    /// `<prefix>:DELT?`.
    async fn read_time_condition(&mut self, prefix: &str, value: &str) -> Result<TimeCondition> {
        let range = self.q(&format!("{prefix}:RANG?")).await?;
        let t = self.f(&format!("{prefix}:{value}?")).await?;
        Ok(match range.as_str() {
            _ if range.starts_with("SHOR") => TimeCondition::LessThan(t),
            _ if range.starts_with("LONG") => TimeCondition::GreaterThan(t),
            _ if range.starts_with("WITH") || range.starts_with("OUTS") => {
                let d = self.f(&format!("{prefix}:DELT?")).await?;
                let (min, max) = (t - d, t + d);
                if range.starts_with("WITH") {
                    TimeCondition::Within { min, max }
                } else {
                    TimeCondition::Outside { min, max }
                }
            }
            _ => return Err(Self::parse_err("RANG?", &range)),
        })
    }

    /// `TRIG:A:SOUR?` → source and level input.
    async fn read_trigger_source(&mut self) -> Result<(TriggerSource, Option<u8>)> {
        let s = self.q("TRIG:A:SOUR?").await?;
        let num = |rest: &str| {
            rest.parse::<u8>()
                .map_err(|_| Self::parse_err("TRIG:A:SOUR?", &s))
        };
        Ok(match s.as_str() {
            _ if s.starts_with("CH") => {
                let n = num(&s[2..])?;
                (TriggerSource::Channel(n), Some(n))
            }
            _ if s.starts_with("EXT") => (TriggerSource::External, Some(5)),
            _ if s.starts_with("LINE") => (TriggerSource::Line, None),
            _ if s.starts_with('D') => (TriggerSource::Digital(num(&s[1..])?), None),
            _ => {
                return Err(self
                    .info
                    .unsupported("reading trigger sources other than CH/EXT/LINE/D"));
            }
        })
    }

    /// Level of an analog input, or the threshold of a digital channel.
    async fn read_level(&mut self, source: TriggerSource, input: Option<u8>) -> Result<f64> {
        match (source, input) {
            (_, Some(n)) => self.f(&format!("TRIG:A:LEV{n}?")).await,
            (TriggerSource::Digital(d), None) => self.digital_threshold(d).await,
            _ => Ok(0.0),
        }
    }

    async fn read_polarity(&mut self, cmd: &str) -> Result<Polarity> {
        let p = self.q(cmd).await?;
        match p.as_str() {
            _ if p.starts_with("POS") => Ok(Polarity::Positive),
            _ if p.starts_with("NEG") => Ok(Polarity::Negative),
            _ => Err(Self::parse_err(cmd, &p)),
        }
    }

    async fn read_edge(&mut self) -> Result<Trigger> {
        let (source, input) = self.read_trigger_source().await?;
        let slope = self.q("TRIG:A:EDGE:SLOP?").await?;
        let slope = match slope.as_str() {
            _ if slope.starts_with("POS") => Slope::Rising,
            _ if slope.starts_with("NEG") => Slope::Falling,
            _ if slope.starts_with("EITH") => Slope::Either,
            _ => return Err(Self::parse_err("TRIG:A:EDGE:SLOP?", &slope)),
        };
        let level = self.read_level(source, input).await?;
        let coupling = if self.t.query_bool("TRIG:A:EDGE:FILT:HFR?").await? {
            TriggerCoupling::HfReject
        } else if self.t.query_bool("TRIG:A:EDGE:FILT:NREJ?").await? {
            TriggerCoupling::NoiseReject
        } else {
            let c = self.q("TRIG:A:EDGE:COUP?").await?;
            match c.as_str() {
                "DC" => TriggerCoupling::Dc,
                "AC" => TriggerCoupling::Ac,
                _ if c.starts_with("LFR") => TriggerCoupling::LfReject,
                _ => return Err(Self::parse_err("TRIG:A:EDGE:COUP?", &c)),
            }
        };
        Ok(Trigger::Edge(EdgeTrigger {
            source,
            level,
            slope,
            coupling: Some(coupling),
        }))
    }

    /// `DIG<m>:TECH?` presets (l.37288), else the manual `DIG<m>:THR?`.
    async fn digital_threshold(&mut self, n: u8) -> Result<f64> {
        let tech = self.q(&format!("DIG{n}:TECH?")).await?;
        Ok(match tech.as_str() {
            "TTL" => 1.4,
            "ECL" => -1.3,
            "CMOS" => 2.5,
            _ => self.f(&format!("DIG{n}:THR?")).await?,
        })
    }

    /// `DIG<m>:DATA?` in ASCII (`FORM ASC,0`, the manual's example at
    /// l.37468; `FORM REAL` is documented for analog data only).
    async fn read_digital(&mut self, source: Source, n: u8) -> Result<Waveform> {
        self.check_digital(n)?;
        let node = format!("DIG{n}");
        self.w("FORM ASC,0").await?;
        if self.run_state().await? == RunState::Stopped {
            self.w(&format!("{node}:DATA:POIN MAX")).await?;
        }
        let (x_start, dt, points) = self.data_header(&node).await?;
        let text = self.q(&format!("{node}:DATA?")).await?;
        let values = text
            .split(',')
            .map(|v| {
                v.trim()
                    .parse::<f64>()
                    .map(|v| if v > 0.5 { 1.0 } else { 0.0 })
            })
            .collect::<std::result::Result<Vec<f64>, _>>()
            .map_err(|_| Self::parse_err(&format!("{node}:DATA?"), &text[..text.len().min(40)]))?;
        check_points(&node, values.len(), points)?;
        Ok(Waveform {
            source,
            t0: x_start,
            dt,
            values,
        })
    }

    /// `<node>:DATA:HEAD?` → `(XStart, dt, points)` (l.37488).
    async fn data_header(&mut self, node: &str) -> Result<(f64, f64, usize)> {
        let header = self.q(&format!("{node}:DATA:HEAD?")).await?;
        let fields: Vec<f64> = header
            .split(',')
            .filter_map(|v| v.trim().parse().ok())
            .collect();
        let [x_start, x_stop, points, per_sample] = fields[..] else {
            return Err(Self::parse_err("DATA:HEAD?", &header));
        };
        if per_sample != 1.0 {
            return Err(self.info.unsupported("envelope waveforms"));
        }
        let points = points.round() as usize;
        let dt = if points > 1 {
            (x_stop - x_start) / (points - 1) as f64
        } else {
            0.0
        };
        Ok((x_start, dt, points))
    }

    /// Node of the `HIST:CURR` command for `source` (l.23668-23673).
    fn history_node(&self, source: Source) -> Result<String> {
        match source {
            Source::Channel(n) => {
                self.info.check_channel(n)?;
                Ok(format!("CHAN{n}"))
            }
            Source::Math(n) => {
                self.check_math(n)?;
                Ok(format!("CALC:MATH{n}"))
            }
            Source::Digital(n) => {
                self.check_digital(n)?;
                Ok(format!("DIG{n}"))
            }
            other => Err(self.invalid(format_args!("{other} has no history"))),
        }
    }

    async fn read_fft(&mut self) -> Result<FftConfig> {
        let s = self.q("SPEC:SOUR?").await?;
        let source = match s.strip_prefix("CH").and_then(|n| n.parse().ok()) {
            Some(n) => Source::Channel(n),
            None => return Err(Self::parse_err("SPEC:SOUR?", &s)),
        };
        let w = self.q("SPEC:FREQ:WIND:TYPE?").await?;
        let window = FFT_WINDOWS
            .iter()
            .find(|(_, cmd)| w.starts_with(cmd))
            .map(|(win, _)| *win)
            .ok_or_else(|| Self::parse_err("SPEC:FREQ:WIND:TYPE?", &w))?;
        let unit = spectrum_unit(&self.q("SPEC:FREQ:MAGN:SCAL?").await?).map(|(u, _)| u);
        let center = self.f("SPEC:FREQ:CENT?").await?;
        let span = self.f("SPEC:FREQ:SPAN?").await?;
        Ok(FftConfig {
            source,
            window: Some(window),
            unit,
            center: Some(center),
            span: Some(span),
        })
    }
}

/// API window → `SPEC:FREQ:WIND:TYPE` (l.25534). The instrument's
/// Blackman window is Blackman-Harris.
const FFT_WINDOWS: [(FftWindow, &str); 5] = [
    (FftWindow::Rectangular, "RECT"),
    (FftWindow::Hann, "HANN"),
    (FftWindow::Hamming, "HAMM"),
    (FftWindow::BlackmanHarris, "BLAC"),
    (FftWindow::FlatTop, "FLAT"),
];

/// `SPEC:FREQ:MAGN:SCAL?` (l.25576) → unit and the offset to add to the
/// values: dBµV is dBV + 120.
fn spectrum_unit(s: &str) -> Option<(SpectrumUnit, f64)> {
    match s {
        _ if s.starts_with("LIN") => Some((SpectrumUnit::Linear, 0.0)),
        _ if s.starts_with("DBM") => Some((SpectrumUnit::Dbm, 0.0)),
        _ if s.starts_with("DBV") => Some((SpectrumUnit::Dbv, 0.0)),
        _ if s.starts_with("DBUV") => Some((SpectrumUnit::Dbv, -120.0)),
        _ => None,
    }
}

/// `RANG`, value and, for ranges, `DELT` commands under `prefix`.
fn push_time_condition(
    v: &mut Vec<String>,
    prefix: &str,
    value: &str,
    (range, t, delta): (&str, f64, Option<f64>),
) {
    v.push(format!("{prefix}:RANG {range}"));
    v.push(format!("{prefix}:{value} {t}"));
    if let Some(d) = delta {
        v.push(format!("{prefix}:DELT {d}"));
    }
}

fn check_points(node: &str, got: usize, announced: usize) -> Result<()> {
    if got != announced {
        return Err(Error::Transport(lxi_transport::Error::Parse(format!(
            "{node}:DATA? returned {got} samples, header announced {announced}"
        ))));
    }
    Ok(())
}

/// Little-endian 32-bit floats (`FORM REAL`, `FORM:BORD LSBF`).
fn f32_values(block: &[u8]) -> Vec<f64> {
    block
        .as_chunks::<4>()
        .0
        .iter()
        .map(|b| f32::from_le_bytes([b[0], b[1], b[2], b[3]]) as f64)
        .collect()
}

/// Operand name in a math expression. Only analog channels: the manual
/// documents no name for math operands (l.22198).
fn math_operand(info: &ScopeInfo, s: Source) -> Result<String> {
    match s {
        Source::Channel(n) => {
            info.check_channel(n)?;
            Ok(format!("CH{n}"))
        }
        other => Err(Error::InvalidArgument(format!(
            "math operands on {} can only be analog channels, not {other}",
            info.family
        ))),
    }
}

/// `CALC:MATH<m>:EXPR?` → function; `"ADD(CH1,CH2) in V"` and the infix
/// form `CH1+CH2` (both l.22198).
fn parse_math_expr(expr: &str) -> Option<MathFunction> {
    let e = expr.trim().trim_matches('"').trim().to_ascii_uppercase();
    let e = e.split(" IN").next().unwrap_or("").trim();
    let operand = |s: &str| -> Option<Source> {
        let s = s.trim();
        if let Some(n) = s.strip_prefix("CH") {
            n.parse().ok().map(Source::Channel)
        } else {
            s.strip_prefix("MA")?.parse().ok().map(Source::Math)
        }
    };
    let (op, a, b) = if let Some((op, rest)) = e.split_once('(') {
        let (a, b) = rest.strip_suffix(')')?.split_once(',')?;
        (op.trim().to_string(), a, b)
    } else {
        let i = e.find(['+', '-', '*', '/'])?;
        let op = match &e[i..=i] {
            "+" => "ADD",
            "-" => "SUB",
            "*" => "MUL",
            _ => "DIV",
        };
        (op.to_string(), &e[..i], &e[i + 1..])
    };
    let (a, b) = (operand(a)?, operand(b)?);
    Some(match op.as_str() {
        "ADD" => MathFunction::Add(a, b),
        "SUB" => MathFunction::Subtract(a, b),
        "MUL" => MathFunction::Multiply(a, b),
        "DIV" => MathFunction::Divide(a, b),
        _ => return None,
    })
}

/// `ACQ:STAT?` answer means no acquisition is pending.
///
/// The manual reads `STOPping` as "acquisition is stopped", but an RTM3002
/// (FW 01.710) answers `STOP` while a single acquisition is armed and waits
/// for its trigger, `COMP` once it is done, `BRE` after `STOP` and `RUN` in
/// continuous mode. So only `COMP` and `BRE` mean stopped.
fn acquisition_done(state: &str) -> bool {
    state.starts_with("COMP") || state.starts_with("BRE")
}

fn on_off(b: bool) -> &'static str {
    if b { "ON" } else { "OFF" }
}

fn coupling_cmd(family: Family, coupling: Coupling, impedance: Impedance) -> Result<&'static str> {
    match (coupling, impedance) {
        (Coupling::Ground, _) => Ok("GND"),
        (Coupling::Dc, Impedance::OneMegohm) => Ok("DCL"),
        (Coupling::Ac, Impedance::OneMegohm) => Ok("ACL"),
        (Coupling::Dc, Impedance::FiftyOhm) if family != Family::Rtb2000 => Ok("DC"),
        (Coupling::Dc, Impedance::FiftyOhm) => Err(Error::InvalidArgument(
            "the RTB2000 has no 50 Ω input".into(),
        )),
        (Coupling::Ac, Impedance::FiftyOhm) => Err(Error::InvalidArgument(
            "AC coupling is only available at 1 MΩ".into(),
        )),
    }
}

/// `CHAN:COUP?` answer → coupling and, unless grounded, termination.
fn parse_coupling(s: &str) -> Option<(Coupling, Option<Impedance>)> {
    Some(match s {
        _ if s.starts_with("DCL") => (Coupling::Dc, Some(Impedance::OneMegohm)),
        _ if s.starts_with("ACL") => (Coupling::Ac, Some(Impedance::OneMegohm)),
        _ if s.starts_with("GND") => (Coupling::Ground, None),
        "DC" => (Coupling::Dc, Some(Impedance::FiftyOhm)),
        _ => return None,
    })
}

fn measurement_cmd(m: Measurement) -> &'static str {
    match m {
        Measurement::Frequency => "FREQ",
        Measurement::Period => "PER",
        Measurement::PeakToPeak => "PEAK",
        Measurement::Amplitude => "AMPL",
        Measurement::Maximum => "UPE",
        Measurement::Minimum => "LPE",
        Measurement::Top => "HIGH",
        Measurement::Base => "LOW",
        Measurement::Mean => "MEAN",
        Measurement::Rms => "RMS",
        Measurement::RiseTime => "RTIM",
        Measurement::FallTime => "FTIM",
        Measurement::PositiveWidth => "PPW",
        Measurement::NegativeWidth => "NPW",
        Measurement::PositiveDutyCycle => "PDCY",
        Measurement::Overshoot => "POV",
        Measurement::Undershoot => "NOV",
    }
}

#[async_trait]
impl<T: ScpiTransport> Oscilloscope for RsRt<T> {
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

    /// Stops first: in continuous Normal mode the scope is already waiting
    /// for a trigger, which [`Self::wait_armed`] would mistake for armed.
    async fn single(&mut self) -> Result<()> {
        self.w("STOP").await?;
        let deadline = tokio::time::Instant::now() + Duration::from_secs(2);
        while self.waiting_for_trigger().await? {
            if tokio::time::Instant::now() >= deadline {
                return Err(Error::AcquisitionTimeout(Duration::from_secs(2)));
            }
            tokio::time::sleep(Duration::from_millis(5)).await;
        }
        // Reading *ESR? clears it, so bit 0 afterwards belongs to this *OPC.
        self.q("*ESR?").await?;
        self.w("SING;*OPC").await?;
        self.opc_armed = true;
        Ok(())
    }

    /// `STAT:OPER:COND?` bit 3 (WTRIgger), or the acquisition already done.
    async fn wait_armed(&mut self, timeout: Duration) -> Result<()> {
        let deadline = tokio::time::Instant::now() + timeout;
        loop {
            if self.waiting_for_trigger().await? || acquisition_done(&self.q("ACQ:STAT?").await?) {
                return Ok(());
            }
            if tokio::time::Instant::now() >= deadline {
                return Err(Error::AcquisitionTimeout(timeout));
            }
            tokio::time::sleep(Duration::from_millis(5)).await;
        }
    }

    async fn run_state(&mut self) -> Result<RunState> {
        let s = self.q("ACQ:STAT?").await?;
        Ok(if acquisition_done(&s) {
            RunState::Stopped
        } else {
            RunState::Running
        })
    }

    /// `*TRG`. With no acquisition waiting for a trigger (a single that
    /// already completed, e.g. in Auto sweep) the RTM3002 rejects it with
    /// -221 "Settings conflict"; there is nothing to force then, so that
    /// error is dropped instead of surfacing at a later command.
    async fn force_trigger(&mut self) -> Result<()> {
        self.w("*TRG").await?;
        match self.check().await {
            Err(Error::Transport(lxi_transport::Error::Instrument { code: -221, .. })) => Ok(()),
            other => other,
        }
    }

    /// After [`single`](Oscilloscope::single): poll `*ESR?` for the
    /// operation-complete bit set by `SING;*OPC`. Without a preceding
    /// `single`, poll `ACQ:STAT?`.
    async fn wait_for_acquisition(&mut self, timeout: Duration) -> Result<()> {
        if self.opc_armed {
            let done = |s: &str| s.trim().parse::<u32>().is_ok_and(|esr| esr & 1 != 0);
            self.poll_until(timeout, done, "*ESR?").await?;
            self.opc_armed = false;
            Ok(())
        } else {
            self.poll_until(timeout, acquisition_done, "ACQ:STAT?")
                .await
        }
    }

    // ---- Vertical -------------------------------------------------------

    async fn configure_channel(&mut self, ch: u8, c: &ChannelConfig) -> Result<()> {
        self.info.check_channel(ch)?;
        // Coupling and termination are one setting here; resolve before sending.
        let coupling = if c.coupling.is_some() || c.impedance.is_some() {
            let (cur_c, cur_i) = match (c.coupling, c.impedance) {
                (Some(cc), Some(ci)) => (cc, ci),
                _ => {
                    let s = self.q(&format!("CHAN{ch}:COUP?")).await?;
                    let (cc, ci) =
                        parse_coupling(&s).ok_or_else(|| Self::parse_err("CHAN:COUP?", &s))?;
                    (
                        c.coupling.unwrap_or(cc),
                        c.impedance.or(ci).unwrap_or(Impedance::OneMegohm),
                    )
                }
            };
            Some(coupling_cmd(self.info.family, cur_c, cur_i)?)
        } else {
            None
        };
        let bandwidth = match c.bandwidth {
            None => None,
            Some(BandwidthLimit::Full) => Some("FULL"),
            Some(BandwidthLimit::Hz(hz)) if (hz - 20e6).abs() < 1.0 => Some("B20"),
            Some(BandwidthLimit::Hz(hz)) => {
                return Err(Error::InvalidArgument(format!(
                    "no {hz} Hz filter; only 20 MHz (B20)"
                )));
            }
        };

        // Current channel: only on a 1:1 connection (checked before any change).
        if c.current_sense.is_some() && c.probe_attenuation.is_none() {
            let detected = self.f(&format!("PROB{ch}:SET:ATT?")).await?;
            self.info.require_one_to_one(ch, detected)?;
        }
        if let Some(on) = c.enabled {
            self.w(&format!("CHAN{ch}:STAT {}", on_off(on))).await?;
        }
        // Unit and attenuation first: scale and offset are given at the
        // probe tip, in its unit. In unit A the attenuation is a factor in
        // A/V (verified on an RTM3002: 20 for 50 mV/A gives 1 A/div at
        // 50 mV/div), the reciprocal of the sensor's V/A.
        match (c.probe_attenuation, c.current_sense) {
            (Some(_), Some(_)) => {
                return Err(Error::InvalidArgument(
                    "probe_attenuation and current_sense exclude each other".into(),
                ));
            }
            (Some(a), None) => {
                self.w(&format!("PROB{ch}:SET:ATT:UNIT V")).await?;
                self.w(&format!("PROB{ch}:SET:ATT:MAN {a}")).await?;
            }
            (None, Some(v_per_a)) if v_per_a > 0.0 && v_per_a.is_finite() => {
                self.w(&format!("PROB{ch}:SET:ATT:UNIT A")).await?;
                self.w(&format!("PROB{ch}:SET:ATT:MAN {}", 1.0 / v_per_a))
                    .await?;
                let unit = self.q(&format!("PROB{ch}:SET:ATT:UNIT?")).await?;
                if let Err(e) = self.info.require_unit_a(ch, &unit) {
                    self.w(&format!("PROB{ch}:SET:ATT:UNIT V")).await?;
                    return Err(e);
                }
            }
            (None, Some(v_per_a)) => {
                return Err(Error::InvalidArgument(format!(
                    "current_sense {v_per_a} V/A must be positive"
                )));
            }
            (None, None) => {}
        }
        if let Some(cmd) = coupling {
            self.w(&format!("CHAN{ch}:COUP {cmd}")).await?;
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

    /// `probe_attenuation` / `current_sense` come from the manual setting
    /// (`PROB:SET:ATT:MAN?`, `PROB:SET:ATT:UNIT?`).
    async fn channel(&mut self, ch: u8) -> Result<ChannelConfig> {
        self.info.check_channel(ch)?;
        let enabled = self.t.query_bool(&format!("CHAN{ch}:STAT?")).await?;
        let scale = self.f(&format!("CHAN{ch}:SCAL?")).await?;
        let offset = self.f(&format!("CHAN{ch}:OFFS?")).await?;
        let coup = self.q(&format!("CHAN{ch}:COUP?")).await?;
        let (coupling, impedance) =
            parse_coupling(&coup).ok_or_else(|| Self::parse_err("CHAN:COUP?", &coup))?;
        let band = self.q(&format!("CHAN{ch}:BAND?")).await?;
        let bandwidth = match band.as_str() {
            "FULL" => BandwidthLimit::Full,
            "B20" => BandwidthLimit::Hz(20e6),
            _ => return Err(Self::parse_err("CHAN:BAND?", &band)),
        };
        let probe = self.f(&format!("PROB{ch}:SET:ATT:MAN?")).await?;
        let amps = self
            .q(&format!("PROB{ch}:SET:ATT:UNIT?"))
            .await?
            .starts_with('A');
        Ok(ChannelConfig {
            enabled: Some(enabled),
            scale: Some(scale),
            offset: Some(offset),
            coupling: Some(coupling),
            impedance,
            bandwidth: Some(bandwidth),
            probe_attenuation: (!amps).then_some(probe),
            current_sense: amps.then(|| 1.0 / probe),
        })
    }

    // ---- Horizontal and acquisition --------------------------------------

    async fn configure_timebase(&mut self, c: &TimebaseConfig) -> Result<()> {
        if let Some(s) = c.scale {
            self.w(&format!("TIM:SCAL {s}")).await?;
        }
        if let Some(delay) = c.delay {
            let shift = self.centre_minus_reference(c.scale).await?;
            self.w(&format!("TIM:POS {}", delay - shift)).await?;
        }
        self.check().await
    }

    async fn timebase(&mut self) -> Result<TimebaseConfig> {
        let scale = self.f("TIM:SCAL?").await?;
        let position = self.f("TIM:POS?").await?;
        let shift = self.centre_minus_reference(Some(scale)).await?;
        Ok(TimebaseConfig {
            scale: Some(scale),
            delay: Some(position + shift),
        })
    }

    async fn configure_acquisition(&mut self, c: &AcquisitionConfig) -> Result<()> {
        if let Some(mode) = c.mode {
            let (decimation, arithmetics) = match mode {
                AcquisitionMode::Sample => ("SAMP", "OFF"),
                AcquisitionMode::PeakDetect => ("PDET", "OFF"),
                AcquisitionMode::HighRes => ("HRES", "OFF"),
                AcquisitionMode::Average(n) => {
                    if !(2..=100_000).contains(&n) {
                        return Err(Error::InvalidArgument(format!(
                            "average count {n} not in 2..=100000"
                        )));
                    }
                    self.w(&format!("ACQ:AVER:COUN {n}")).await?;
                    ("SAMP", "AVER")
                }
            };
            self.w(&format!("CHAN:TYPE {decimation}")).await?;
            self.w(&format!("CHAN:ARIT {arithmetics}")).await?;
        }
        if let Some(n) = c.record_length {
            self.w(&format!("ACQ:POIN {n}")).await?;
        }
        self.check().await
    }

    /// `mode` is `None` for envelope acquisition, which the API has no
    /// variant for.
    async fn acquisition(&mut self) -> Result<AcquisitionConfig> {
        let arithmetics = self.q("CHAN:ARIT?").await?;
        let mode = if arithmetics.starts_with("AVER") {
            Some(AcquisitionMode::Average(
                self.f("ACQ:AVER:COUN?").await? as u32,
            ))
        } else if arithmetics.starts_with("ENV") {
            None
        } else {
            let t = self.q("CHAN:TYPE?").await?;
            Some(match t.as_str() {
                _ if t.starts_with("SAMP") => AcquisitionMode::Sample,
                _ if t.starts_with("PDET") => AcquisitionMode::PeakDetect,
                _ if t.starts_with("HRES") => AcquisitionMode::HighRes,
                _ => return Err(Self::parse_err("CHAN:TYPE?", &t)),
            })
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

    /// Width, runt, rise-time (`SlewRate`) and timeout triggers exist on
    /// all three families; there is no window trigger. Polarity/slope
    /// `Either` and timeout state `Either` are rejected, as are digital
    /// sources for runt and rise time. A runt without width condition is
    /// sent as "longer than 0 s". Digital sources have no level: their
    /// threshold is set with [`Oscilloscope::configure_digital`].
    async fn set_trigger(&mut self, trigger: &Trigger) -> Result<()> {
        let cmds = self.trigger_cmds(trigger)?;
        for c in &cmds {
            self.w(c).await?;
        }
        self.check().await
    }

    /// For a digital source, `level` is the channel's threshold.
    async fn trigger(&mut self) -> Result<Trigger> {
        let kind = self.q("TRIG:A:TYPE?").await?;
        if kind.starts_with("EDGE") {
            return self.read_edge().await;
        }
        if !["WIDT", "RUNT", "RIS", "TIM"]
            .iter()
            .any(|k| kind.starts_with(k))
        {
            return Err(self.info.unsupported(
                "reading trigger types other than edge/width/runt/rise time/timeout",
            ));
        }
        let (source, input) = self.read_trigger_source().await?;
        if kind.starts_with("WIDT") {
            let polarity = self.read_polarity("TRIG:A:WIDT:POL?").await?;
            let width = self.read_time_condition("TRIG:A:WIDT", "WIDT").await?;
            let level = self.read_level(source, input).await?;
            Ok(Trigger::PulseWidth(PulseWidthTrigger {
                source,
                level,
                polarity,
                width,
            }))
        } else if kind.starts_with("RUNT") {
            let n = input.ok_or_else(|| Self::parse_err("TRIG:A:SOUR?", "no level input"))?;
            let polarity = self.read_polarity("TRIG:A:RUNT:POL?").await?;
            let high = self.f(&format!("TRIG:A:LEV{n}:RUNT:UPP?")).await?;
            let low = self.f(&format!("TRIG:A:LEV{n}:RUNT:LOW?")).await?;
            let width = self.read_time_condition("TRIG:A:RUNT", "WIDT").await?;
            Ok(Trigger::Runt(RuntTrigger {
                source,
                low,
                high,
                polarity,
                // "Longer than 0" is how `width: None` is sent.
                width: (width != TimeCondition::GreaterThan(0.0)).then_some(width),
            }))
        } else if kind.starts_with("RIS") {
            let n = input.ok_or_else(|| Self::parse_err("TRIG:A:SOUR?", "no level input"))?;
            let slope = match self.read_polarity("TRIG:A:RIS:SLOP?").await? {
                Polarity::Negative => Slope::Falling,
                _ => Slope::Rising,
            };
            let high = self.f(&format!("TRIG:A:LEV{n}:RIS:UPP?")).await?;
            let low = self.f(&format!("TRIG:A:LEV{n}:RIS:LOW?")).await?;
            let time = self.read_time_condition("TRIG:A:RIS", "TIME").await?;
            Ok(Trigger::SlewRate(SlewRateTrigger {
                source,
                low,
                high,
                slope,
                time,
            }))
        } else {
            let r = self.q("TRIG:A:TIM:RANG?").await?;
            let state = match r.as_str() {
                "HIGH" => LevelState::High,
                "LOW" => LevelState::Low,
                _ => return Err(Self::parse_err("TRIG:A:TIM:RANG?", &r)),
            };
            let time = self.f("TRIG:A:TIM:TIME?").await?;
            let level = self.read_level(source, input).await?;
            Ok(Trigger::Timeout(TimeoutTrigger {
                source,
                level,
                state,
                time,
            }))
        }
    }

    async fn set_trigger_sweep(&mut self, sweep: TriggerSweep) -> Result<()> {
        let mode = match sweep {
            TriggerSweep::Auto => "AUTO",
            TriggerSweep::Normal => "NORM",
        };
        self.w(&format!("TRIG:A:MODE {mode}")).await
    }

    async fn trigger_sweep(&mut self) -> Result<TriggerSweep> {
        let s = self.q("TRIG:A:MODE?").await?;
        Ok(if s.starts_with("AUTO") {
            TriggerSweep::Auto
        } else {
            TriggerSweep::Normal
        })
    }

    /// `TRIG:A:HOLD:MODE TIME|OFF`, `TRIG:A:HOLD:TIME` (l.21265-21281).
    async fn set_trigger_holdoff(&mut self, holdoff: Option<f64>) -> Result<()> {
        match holdoff {
            Some(t) => {
                if !(t.is_finite() && t > 0.0) {
                    return Err(self.invalid(format_args!("holdoff {t} s must be positive")));
                }
                self.w(&format!("TRIG:A:HOLD:TIME {t}")).await?;
                self.w("TRIG:A:HOLD:MODE TIME").await?;
            }
            None => self.w("TRIG:A:HOLD:MODE OFF").await?,
        }
        self.check().await
    }

    async fn trigger_holdoff(&mut self) -> Result<Option<f64>> {
        if self.q("TRIG:A:HOLD:MODE?").await?.starts_with("OFF") {
            return Ok(None);
        }
        Ok(Some(self.f("TRIG:A:HOLD:TIME?").await?))
    }

    // ---- Math -----------------------------------------------------------

    /// Arithmetic: `CALC:MATH<m>:EXPR:DEF "ADD(CH1,CH2)"` (l.22198) on
    /// math 1..=5; operands must be analog channels. The FFT is the FFT
    /// application (`SPECtrum`, l.25522), only as math 1 ([`FFT_MATH`]):
    /// setting math 1 to one switches the other off. Window `Blackman` is
    /// the instrument's Blackman-Harris.
    async fn set_math(&mut self, math: u8, function: Option<&MathFunction>) -> Result<()> {
        self.check_math(math)?;
        let mut cmds = Vec::new();
        match function {
            None => {
                cmds.push(format!("CALC:MATH{math}:STAT OFF"));
                if math == FFT_MATH {
                    cmds.push("SPEC:STAT OFF".to_string());
                }
            }
            Some(MathFunction::Fft(c)) => {
                if math != FFT_MATH {
                    return Err(
                        self.invalid(format_args!("the FFT is math {FFT_MATH}, not math {math}"))
                    );
                }
                let Source::Channel(ch) = c.source else {
                    return Err(self.invalid(format_args!("FFT of {} (CH1..CH4 only)", c.source)));
                };
                self.info.check_channel(ch)?;
                cmds.push(format!("CALC:MATH{math}:STAT OFF"));
                cmds.push("SPEC:STAT ON".to_string());
                cmds.push(format!("SPEC:SOUR CH{ch}"));
                if let Some(w) = c.window {
                    let (_, cmd) = FFT_WINDOWS
                        .iter()
                        .find(|(win, _)| *win == w)
                        .ok_or_else(|| self.invalid(format_args!("FFT window {w:?}")))?;
                    cmds.push(format!("SPEC:FREQ:WIND:TYPE {cmd}"));
                }
                if let Some(u) = c.unit {
                    let unit = match u {
                        SpectrumUnit::Dbv => "DBV",
                        SpectrumUnit::Dbm => "DBM",
                        SpectrumUnit::Linear => "LIN",
                    };
                    cmds.push(format!("SPEC:FREQ:MAGN:SCAL {unit}"));
                }
                for (name, hz) in [("SPAN", c.span), ("CENT", c.center)] {
                    if let Some(hz) = hz
                        && !(hz.is_finite() && hz > 0.0)
                    {
                        return Err(self.invalid(format_args!("FFT {name} {hz} Hz")));
                    }
                }
                for c in &cmds {
                    self.w(c).await?;
                }
                self.check().await?;
                if c.span.is_some() || c.center.is_some() {
                    self.fft_span_center(c.span, c.center).await?;
                }
                return Ok(());
            }
            Some(f) => {
                let (op, a, b) = match *f {
                    MathFunction::Add(a, b) => ("ADD", a, b),
                    MathFunction::Subtract(a, b) => ("SUB", a, b),
                    MathFunction::Multiply(a, b) => ("MUL", a, b),
                    MathFunction::Divide(a, b) => ("DIV", a, b),
                    _ => return Err(self.info.unsupported("this math function")),
                };
                let (a, b) = (math_operand(&self.info, a)?, math_operand(&self.info, b)?);
                if math == FFT_MATH {
                    cmds.push("SPEC:STAT OFF".to_string());
                }
                cmds.push(format!("CALC:MATH{math}:EXPR:DEF \"{op}({a},{b})\""));
                cmds.push(format!("CALC:MATH{math}:STAT ON"));
            }
        }
        for c in &cmds {
            self.w(c).await?;
        }
        self.check().await
    }

    /// Math 1 reads as the FFT while the FFT application is on; its `unit`
    /// is `None` in dBm. Expressions other than ADD/SUB/MUL/DIV of two
    /// sources are reported as unsupported.
    async fn math(&mut self, math: u8) -> Result<Option<MathFunction>> {
        self.check_math(math)?;
        if math == FFT_MATH && self.t.query_bool("SPEC:STAT?").await? {
            return Ok(Some(MathFunction::Fft(self.read_fft().await?)));
        }
        if !self.t.query_bool(&format!("CALC:MATH{math}:STAT?")).await? {
            return Ok(None);
        }
        let expr = self.q(&format!("CALC:MATH{math}:EXPR:DEF?")).await?;
        match parse_math_expr(&expr) {
            Some(f) => Ok(Some(f)),
            None => Err(self
                .info
                .unsupported("reading math expressions other than ADD/SUB/MUL/DIV")),
        }
    }

    /// `SPEC:WAV:SPEC:DATA?` with `XOR?`/`XINC?` (l.25804-25855). dBµV is
    /// converted to dBV. The data cover the whole computed FFT (0 Hz up),
    /// not only the span shown on screen (checked on an RTM3002).
    async fn read_spectrum(&mut self, math: u8) -> Result<Spectrum> {
        self.check_math(math)?;
        if math != FFT_MATH {
            return Err(self.invalid(format_args!("the FFT is math {FFT_MATH}, not math {math}")));
        }
        let scale = self.q("SPEC:FREQ:MAGN:SCAL?").await?;
        let (unit, offset) = spectrum_unit(&scale).ok_or_else(|| {
            self.info
                .unsupported("this spectrum unit (use dBV, dBm or linear)")
        })?;
        self.w("FORM REAL").await?;
        self.w("FORM:BORD LSBF").await?;
        let f0 = self.f("SPEC:WAV:SPEC:DATA:XOR?").await?;
        let df = self.f("SPEC:WAV:SPEC:DATA:XINC?").await?;
        let block = self.t.query_block("SPEC:WAV:SPEC:DATA?").await?;
        if block.len() % 4 != 0 {
            return Err(Self::parse_err(
                "SPEC:WAV:SPEC:DATA?",
                &format!("{} bytes", block.len()),
            ));
        }
        let values = f32_values(&block).into_iter().map(|v| v + offset).collect();
        Ok(Spectrum {
            source: Source::Math(math),
            f0,
            df,
            unit,
            values,
        })
    }

    // ---- Digital channels -----------------------------------------------

    /// Enabling switches on the pod (`LOG<p>:STAT`, l.37248) and shows the
    /// channel (`DIG<m>:DISP`). The threshold (`DIG<m>:TECH MAN`,
    /// `DIG<m>:THR`, l.37322) is shared per nibble (RTM3000/RTA4000; with
    /// `DIG:THC ON`, the *RST state, D0..D3's applies to all) or per pod
    /// (RTB2000).
    async fn configure_digital(&mut self, channel: u8, c: &DigitalConfig) -> Result<()> {
        self.check_digital(channel)?;
        if let Some(t) = c.threshold.filter(|t| !t.is_finite()) {
            return Err(self.invalid(format_args!("threshold {t} V")));
        }
        let pod = channel / 8 + 1;
        match c.enabled {
            Some(true) => {
                self.w(&format!("LOG{pod}:STAT ON")).await?;
                self.w(&format!("DIG{channel}:DISP ON")).await?;
            }
            Some(false) => self.w(&format!("DIG{channel}:DISP OFF")).await?,
            None => {}
        }
        if let Some(t) = c.threshold {
            self.w(&format!("DIG{channel}:TECH MAN")).await?;
            self.w(&format!("DIG{channel}:THR {t}")).await?;
        }
        self.check().await
    }

    async fn digital(&mut self, channel: u8) -> Result<DigitalConfig> {
        self.check_digital(channel)?;
        let pod = channel / 8 + 1;
        let enabled = self.t.query_bool(&format!("LOG{pod}:STAT?")).await?
            && self.t.query_bool(&format!("DIG{channel}:DISP?")).await?;
        let threshold = self.digital_threshold(channel).await?;
        Ok(DigitalConfig {
            enabled: Some(enabled),
            threshold: Some(threshold),
        })
    }

    // ---- Data -----------------------------------------------------------

    /// While stopped, reads the whole memory (`CHAN:DATA:POIN MAX`); while
    /// running, the instrument only returns the screen points.
    async fn read_waveform(&mut self, source: Source) -> Result<Waveform> {
        if let Source::Digital(n) = source {
            return self.read_digital(source, n).await;
        }
        let node = self.data_node(source)?;
        self.w("FORM REAL").await?;
        self.w("FORM:BORD LSBF").await?;
        if matches!(source, Source::Channel(_)) && self.run_state().await? == RunState::Stopped {
            self.w("CHAN:DATA:POIN MAX").await?;
        }

        let (x_start, dt, points) = self.data_header(&node).await?;
        let block = self.t.query_block(&format!("{node}:DATA?")).await?;
        if block.len() != points * 4 {
            return Err(Error::Transport(lxi_transport::Error::Parse(format!(
                "{node}:DATA? returned {} bytes, header announced {points} samples",
                block.len()
            ))));
        }
        Ok(Waveform {
            source,
            t0: x_start,
            dt,
            values: f32_values(&block),
        })
    }

    /// Uses measurement place 8 and switches it off afterwards. Returns NaN
    /// when the instrument cannot measure (no edge found, …). The scope
    /// measures over the displayed part of the waveform.
    async fn measure(&mut self, source: Source, measurement: Measurement) -> Result<f64> {
        let src = self.meas_source(source)?;
        let m = MEAS_PLACE;
        self.w(&format!("MEAS{m}:SOUR {src}")).await?;
        self.w(&format!("MEAS{m}:MAIN {}", measurement_cmd(measurement)))
            .await?;
        self.w(&format!("MEAS{m} ON")).await?;
        self.t.wait_complete().await?;
        let result = self.f(&format!("MEAS{m}:RES?")).await;
        self.w(&format!("MEAS{m} OFF")).await?;
        let v = result?;
        Ok(if v.abs() >= SCPI_NAN { f64::NAN } else { v })
    }

    async fn screenshot(&mut self, format: ImageFormat) -> Result<Vec<u8>> {
        let f = match format {
            ImageFormat::Png => "PNG",
            ImageFormat::Bmp => "BMP",
            ImageFormat::Jpeg => {
                return Err(self.info.unsupported("JPEG screenshots (PNG, BMP only)"));
            }
        };
        self.w(&format!("HCOP:FORM {f}")).await?;
        Ok(self.t.query_block("HCOP:DATA?").await?)
    }

    // ---- Segmented memory -----------------------------------------------

    /// `ACQ:SEGM:STAT` (fast segmentation, l.23563) and
    /// `ACQ:NSIN:COUN` (acquisitions per single run, l.23546). `None` sets
    /// the count back to 1. Needs the history option.
    async fn configure_segments(&mut self, segments: Option<u32>) -> Result<()> {
        let (state, count) = match segments {
            Some(0) => return Err(self.invalid("segment count 0")),
            Some(n) => ("ON", n),
            None => ("OFF", 1),
        };
        self.w(&format!("ACQ:SEGM:STAT {state}")).await?;
        self.w(&format!("ACQ:NSIN:COUN {count}")).await?;
        self.check().await
    }

    async fn segments(&mut self) -> Result<Option<u32>> {
        if !self.t.query_bool("ACQ:SEGM:STAT?").await? {
            return Ok(None);
        }
        Ok(Some(self.f("ACQ:NSIN:COUN?").await?.round() as u32))
    }

    /// Selects the history segment with `<source>:HIST:CURR` (l.23673) in
    /// its positive count, which is the API's: 1 is the oldest segment in
    /// memory, `ACQ:AVA?` (l.23555) the newest. (The negative count, 0 =
    /// newest, is not used.) Not for references. Stop the scope first.
    async fn read_segment(&mut self, source: Source, index: u32) -> Result<Waveform> {
        let node = self.history_node(source)?;
        if index == 0 {
            return Err(self.invalid("segment 0 (segments count from 1)"));
        }
        let available = self.f("ACQ:AVA?").await?.round() as u32;
        if index > available {
            return Err(self.invalid(format_args!("segment {index}: only {available} in memory")));
        }
        self.w(&format!("{node}:HIST:CURR {index}")).await?;
        self.read_waveform(source).await
    }

    // ---- Setups and references ------------------------------------------

    /// No numbered slots exist: slot `n` is the file
    /// `/INT/SETTINGS/SLOT<n>.SET` (`MMEM:STOR:STAT`, l.28052).
    async fn save_setup(&mut self, slot: u8) -> Result<()> {
        self.w(&format!("MMEM:CDIR \"{SETUP_DIR}\"")).await?;
        self.w(&format!("MMEM:STOR:STAT 1,\"SLOT{slot}.SET\""))
            .await?;
        self.check().await
    }

    /// `SYST:SET?` (l.28463): the complete setup as a block.
    async fn setup(&mut self) -> Result<Vec<u8>> {
        Ok(self.t.query_block("SYST:SET?").await?)
    }

    /// `SYST:SET <block>` (l.28463), binary-safe.
    async fn restore_setup(&mut self, setup: &[u8]) -> Result<()> {
        if setup.is_empty() {
            return Err(Error::InvalidArgument("empty setup".into()));
        }
        self.t.write_block("SYST:SET ", setup).await?;
        self.t.wait_complete().await?;
        self.check().await
    }

    /// `MMEM:LOAD:STAT` (l.28067) of a file written by [`Self::save_setup`].
    async fn recall_setup(&mut self, slot: u8) -> Result<()> {
        self.w(&format!("MMEM:CDIR \"{SETUP_DIR}\"")).await?;
        self.w(&format!("MMEM:LOAD:STAT 1,\"SLOT{slot}.SET\""))
            .await?;
        self.t.wait_complete().await?;
        self.check().await
    }

    /// `REFC<m>:SOUR`, `REFC<m>:UPD` (l.22454-22503). Sources: analog
    /// channels, math 1..5, other references; digital channels only exist
    /// as whole pods there and are refused.
    async fn save_reference(&mut self, source: Source, reference: u8) -> Result<()> {
        self.check_reference(reference)?;
        let src = match source {
            Source::Channel(n) => {
                self.info.check_channel(n)?;
                format!("CH{n}")
            }
            Source::Math(n) => {
                self.check_math(n)?;
                format!("MA{n}")
            }
            Source::Reference(n) if n != reference => {
                self.check_reference(n)?;
                format!("RE{n}")
            }
            other => {
                return Err(self.invalid(format_args!("cannot copy {other} into REF{reference}")));
            }
        };
        self.w(&format!("REFC{reference}:SOUR {src}")).await?;
        self.w(&format!("REFC{reference}:UPD")).await?;
        self.check().await
    }

    async fn show_reference(&mut self, reference: u8, on: bool) -> Result<()> {
        self.check_reference(reference)?;
        self.w(&format!("REFC{reference}:STAT {}", on_off(on)))
            .await?;
        self.check().await
    }
}

/// What this driver supports on `family`. The three manuals document the
/// same commands for all of these. Not listed: window trigger (no such
/// trigger type) and setup transfer (`SYST:SET` takes a binary block,
/// which the text-only `ScpiTransport::write` cannot send).
pub(crate) fn features(family: Family) -> Features {
    let _ = family;
    Features::of(&[
        Feature::ForceTrigger,
        Feature::WaitArmed,
        Feature::AcquisitionSettings,
        Feature::SampleRate,
        Feature::Measurements,
        Feature::Screenshots,
        Feature::CurrentChannels,
        Feature::PulseWidthTrigger,
        Feature::RuntTrigger,
        Feature::TimeoutTrigger,
        Feature::SlewRateTrigger,
        Feature::TriggerHoldoff,
        Feature::Math,
        Feature::Fft,
        Feature::DigitalChannels,
        Feature::Segmented,
        Feature::SetupSlots,
        Feature::SetupTransfer,
        Feature::References,
    ])
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::drivers::fake::Fake;
    use crate::{Identity, Protocol, Resource};

    fn driver(model: &str, fake: Fake) -> RsRt<Fake> {
        let identity = Identity::parse(&format!("Rohde&Schwarz,{model},1335.8794k04/1,01.710"));
        let info = ScopeInfo {
            family: Family::from_identity(&identity).unwrap(),
            analog_channels: crate::channels_from_model(model),
            identity,
            protocol: Protocol::Vxi11,
            resource: Resource::vxi11("192.0.2.1"),
        };
        RsRt::new(fake, info)
    }

    #[tokio::test]
    async fn configure_channel_sends_documented_commands() {
        let fake = Fake::new().reply("CHAN2:COUP?", "DCL");
        let mut d = driver("RTM3004", fake);
        let c = ChannelConfig::new()
            .enabled(true)
            .probe_attenuation(10.0)
            .scale(0.5)
            .offset(-1.25)
            .coupling(Coupling::Ac)
            .bandwidth(BandwidthLimit::Hz(20e6));
        d.configure_channel(2, &c).await.unwrap();
        assert_eq!(
            d.t.writes(),
            [
                "CHAN2:COUP?",
                "CHAN2:STAT ON",
                "PROB2:SET:ATT:UNIT V",
                "PROB2:SET:ATT:MAN 10",
                "CHAN2:COUP ACL",
                "CHAN2:SCAL 0.5",
                "CHAN2:OFFS -1.25",
                "CHAN2:BAND B20",
                "SYST:ERR?",
            ]
        );
    }

    #[tokio::test]
    async fn fifty_ohm_rules() {
        let mut rtb = driver("RTB2004", Fake::new());
        let c = ChannelConfig::new()
            .coupling(Coupling::Dc)
            .impedance(Impedance::FiftyOhm);
        assert!(matches!(
            rtb.configure_channel(1, &c).await,
            Err(Error::InvalidArgument(_))
        ));
        assert!(rtb.t.writes().is_empty(), "nothing may be sent");

        let mut rtm = driver("RTM3004", Fake::new());
        rtm.configure_channel(1, &c).await.unwrap();
        assert_eq!(rtm.t.writes()[0], "CHAN1:COUP DC");

        let ac50 = ChannelConfig::new()
            .coupling(Coupling::Ac)
            .impedance(Impedance::FiftyOhm);
        assert!(rtm.configure_channel(1, &ac50).await.is_err());
    }

    #[tokio::test]
    async fn channel_out_of_range() {
        let mut d = driver("RTM3002", Fake::new());
        assert!(matches!(d.channel(3).await, Err(Error::InvalidArgument(_))));
    }

    #[tokio::test]
    async fn reads_channel_back() {
        let fake = Fake::new()
            .reply("CHAN1:STAT?", "1")
            .reply("CHAN1:SCAL?", "5.0E-01")
            .reply("CHAN1:OFFS?", "0")
            .reply("CHAN1:COUP?", "DC")
            .reply("CHAN1:BAND?", "FULL")
            .reply("PROB1:SET:ATT:MAN?", "10")
            .reply("PROB1:SET:ATT:UNIT?", "V");
        let c = driver("RTM3004", fake).channel(1).await.unwrap();
        assert_eq!(c.scale, Some(0.5));
        assert_eq!(c.coupling, Some(Coupling::Dc));
        assert_eq!(c.impedance, Some(Impedance::FiftyOhm));
        assert_eq!(c.bandwidth, Some(BandwidthLimit::Full));
        assert_eq!((c.probe_attenuation, c.current_sense), (Some(10.0), None));
    }

    #[tokio::test]
    async fn current_channel_uses_unit_a_and_reciprocal_factor() {
        let fake = Fake::new()
            .reply("PROB2:SET:ATT?", "1.00E+00")
            .reply("PROB2:SET:ATT:UNIT?", "A");
        let mut d = driver("RTM3002", fake);
        let c = ChannelConfig::new()
            .current_sense(0.05)
            .scale(1.0)
            .offset(4.0);
        d.configure_channel(2, &c).await.unwrap();
        assert_eq!(
            d.t.writes(),
            [
                "PROB2:SET:ATT?",
                "PROB2:SET:ATT:UNIT A",
                "PROB2:SET:ATT:MAN 20",
                "PROB2:SET:ATT:UNIT?",
                "CHAN2:SCAL 1",
                "CHAN2:OFFS 4",
                "SYST:ERR?"
            ]
        );
        // A detected 10:1 probe: refused before anything changes.
        let mut d = driver("RTM3002", Fake::new().reply("PROB2:SET:ATT?", "1.00E+01"));
        assert!(matches!(
            d.configure_channel(2, &c).await,
            Err(Error::InvalidArgument(_))
        ));
        assert_eq!(d.t.writes(), ["PROB2:SET:ATT?"]);

        let fake = Fake::new()
            .reply("CHAN2:STAT?", "1")
            .reply("CHAN2:SCAL?", "1.00E+00")
            .reply("CHAN2:OFFS?", "4")
            .reply("CHAN2:COUP?", "DCL")
            .reply("CHAN2:BAND?", "B20")
            .reply("PROB2:SET:ATT:MAN?", "2.0000E+01")
            .reply("PROB2:SET:ATT:UNIT?", "A");
        let c = driver("RTM3002", fake).channel(2).await.unwrap();
        assert_eq!((c.probe_attenuation, c.current_sense), (None, Some(0.05)));

        let both = ChannelConfig::new()
            .current_sense(0.05)
            .probe_attenuation(10.0);
        assert!(matches!(
            driver("RTM3002", Fake::new())
                .configure_channel(2, &both)
                .await,
            Err(Error::InvalidArgument(_))
        ));
    }

    #[tokio::test]
    async fn other_drivers_refuse_current_channels() {
        let info = driver("RTM3002", Fake::new()).info.clone();
        assert!(
            info.reject_current_sense(&ChannelConfig::new().current_sense(0.05))
                .is_err()
        );
        assert!(info.reject_current_sense(&ChannelConfig::new()).is_ok());
    }

    #[tokio::test]
    async fn delay_accounts_for_reference_point() {
        // Reference point at the left (8.33 %), 12 divisions, 1 µs/div: the
        // screen centre is (50 - 8.33) % * 12 µs = 5 µs after the reference.
        let fake = Fake::new()
            .reply("TIM:REF?", "8.33")
            .reply("TIM:DIV?", "12");
        let mut d = driver("RTM3004", fake);
        d.configure_timebase(&TimebaseConfig::new().scale(1e-6).delay(0.0))
            .await
            .unwrap();
        let w = d.t.writes();
        assert_eq!(w[0], "TIM:SCAL 0.000001");
        let pos: f64 = w[3].strip_prefix("TIM:POS ").unwrap().parse().unwrap();
        assert!((pos + 5.0004e-6).abs() < 1e-12, "{pos}");
    }

    #[tokio::test]
    async fn delay_is_position_with_centred_reference() {
        let fake = Fake::new().reply("TIM:REF?", "50");
        let mut d = driver("RTM3004", fake);
        d.configure_timebase(&TimebaseConfig::new().delay(2e-6))
            .await
            .unwrap();
        assert_eq!(d.t.writes()[1], "TIM:POS 0.000002");
    }

    #[tokio::test]
    async fn edge_trigger_on_external_input() {
        let mut d = driver("RTM3004", Fake::new());
        let t = EdgeTrigger::new(TriggerSource::External, 1.5, Slope::Falling)
            .coupling(TriggerCoupling::HfReject);
        d.set_trigger(&Trigger::Edge(t)).await.unwrap();
        assert_eq!(
            d.t.writes(),
            [
                "TRIG:A:TYPE EDGE",
                "TRIG:A:SOUR EXT",
                "TRIG:A:EDGE:SLOP NEG",
                "TRIG:A:LEV5 1.5",
                "TRIG:A:EDGE:COUP DC",
                "TRIG:A:EDGE:FILT:HFR ON",
                "TRIG:A:EDGE:FILT:NREJ OFF",
                "SYST:ERR?",
            ]
        );
    }

    #[tokio::test]
    async fn reads_edge_trigger_back() {
        let fake = Fake::new()
            .reply("TRIG:A:TYPE?", "EDGE")
            .reply("TRIG:A:SOUR?", "CH2")
            .reply("TRIG:A:EDGE:SLOP?", "EITH")
            .reply("TRIG:A:LEV2?", "0.25")
            .reply("TRIG:A:EDGE:FILT:HFR?", "0")
            .reply("TRIG:A:EDGE:FILT:NREJ?", "0")
            .reply("TRIG:A:EDGE:COUP?", "LFR");
        let Trigger::Edge(e) = driver("RTM3004", fake).trigger().await.unwrap() else {
            panic!("not an edge trigger")
        };
        assert_eq!(e.source, TriggerSource::Channel(2));
        assert_eq!((e.level, e.slope), (0.25, Slope::Either));
        assert_eq!(e.coupling, Some(TriggerCoupling::LfReject));
    }

    #[tokio::test]
    async fn reads_real_waveform() {
        let samples = [0.5f32, -0.25, 1.0];
        let mut block = b"#212".to_vec();
        samples
            .iter()
            .for_each(|v| block.extend_from_slice(&v.to_le_bytes()));
        block.push(b'\n');
        let fake = Fake::new()
            .reply("ACQ:STAT?", "COMP")
            .reply("CHAN1:DATA:HEAD?", "-1.0E-06,1.0E-06,3,1")
            .reply_bytes("CHAN1:DATA?", block);
        let mut d = driver("RTM3004", fake);
        let wf = d.read_waveform(Source::Channel(1)).await.unwrap();
        assert_eq!(wf.values, [0.5, -0.25, 1.0]);
        assert_eq!((wf.t0, wf.dt), (-1e-6, 1e-6));
        assert_eq!(
            d.t.writes(),
            [
                "FORM REAL",
                "FORM:BORD LSBF",
                "ACQ:STAT?",
                "CHAN:DATA:POIN MAX",
                "CHAN1:DATA:HEAD?",
                "CHAN1:DATA?"
            ]
        );
    }

    #[tokio::test]
    async fn waveform_length_mismatch_is_an_error() {
        let fake = Fake::new()
            .reply("CALC:MATH1:DATA:HEAD?", "0,1,5,1")
            .reply_bytes("CALC:MATH1:DATA?", b"#14\0\0\0\0".to_vec());
        assert!(
            driver("RTM3004", fake)
                .read_waveform(Source::Math(1))
                .await
                .is_err()
        );
    }

    #[tokio::test]
    async fn single_then_wait_uses_operation_complete_bit() {
        let fake = Fake::new()
            .reply_seq("STAT:OPER:COND?", ["8", "0"])
            .reply_seq("*ESR?", ["0", "0", "1"]);
        let mut d = driver("RTM3004", fake);
        d.single().await.unwrap();
        d.wait_for_acquisition(Duration::from_secs(1))
            .await
            .unwrap();
        assert_eq!(
            d.t.writes(),
            [
                "STOP",
                "STAT:OPER:COND?",
                "STAT:OPER:COND?",
                "*ESR?",
                "SING;*OPC",
                "*ESR?",
                "*ESR?"
            ]
        );
    }

    #[tokio::test]
    async fn wait_armed_polls_the_wait_for_trigger_bit() {
        let fake = Fake::new()
            .reply_seq("STAT:OPER:COND?", ["0", "0", "0", "8"])
            .reply("ACQ:STAT?", "STOP")
            .reply("*ESR?", "0");
        let mut d = driver("RTM3004", fake);
        d.single().await.unwrap();
        d.wait_armed(Duration::from_secs(1)).await.unwrap();
        let polls =
            d.t.writes()
                .iter()
                .filter(|w| **w == "STAT:OPER:COND?")
                .count();
        assert_eq!(polls, 4);
    }

    #[tokio::test]
    async fn measurement_uses_place_8_and_maps_nan() {
        let fake = Fake::new()
            .reply("*OPC?", "1")
            .reply("MEAS8:RES?", "9.91E+37");
        let mut d = driver("RTM3004", fake);
        let v = d
            .measure(Source::Channel(3), Measurement::RiseTime)
            .await
            .unwrap();
        assert!(v.is_nan());
        assert_eq!(
            d.t.writes(),
            [
                "MEAS8:SOUR CH3",
                "MEAS8:MAIN RTIM",
                "MEAS8 ON",
                "*OPC?",
                "MEAS8:RES?",
                "MEAS8 OFF"
            ]
        );
    }

    #[tokio::test]
    async fn armed_single_counts_as_running() {
        let fake = Fake::new().reply_seq("ACQ:STAT?", ["STOP", "COMP", "BRE", "RUN"]);
        let mut d = driver("RTM3004", fake);
        let mut states = vec![];
        for _ in 0..4 {
            states.push(d.run_state().await.unwrap());
        }
        use RunState::*;
        assert_eq!(states, [Running, Stopped, Stopped, Running]);
    }

    #[tokio::test]
    async fn acquisition_average() {
        let mut d = driver("RTM3004", Fake::new());
        d.configure_acquisition(
            &AcquisitionConfig::new()
                .mode(AcquisitionMode::Average(16))
                .record_length(1_000_000),
        )
        .await
        .unwrap();
        assert_eq!(
            d.t.writes(),
            [
                "ACQ:AVER:COUN 16",
                "CHAN:TYPE SAMP",
                "CHAN:ARIT AVER",
                "ACQ:POIN 1000000",
                "SYST:ERR?"
            ]
        );
    }

    fn invalid<T: std::fmt::Debug>(r: Result<T>) -> bool {
        matches!(r, Err(Error::InvalidArgument(_)))
    }

    async fn trigger_writes(t: Trigger) -> Vec<String> {
        let mut d = driver("RTM3004", Fake::new());
        d.set_trigger(&t).await.unwrap();
        d.t.writes().iter().map(|s| s.to_string()).collect()
    }

    #[tokio::test]
    async fn timing_triggers_send_documented_commands() {
        let w = PulseWidthTrigger::new(
            TriggerSource::Digital(3),
            9.0,
            Polarity::Positive,
            TimeCondition::LessThan(1e-6),
        );
        assert_eq!(
            trigger_writes(Trigger::PulseWidth(w)).await,
            [
                "TRIG:A:TYPE WIDT",
                "TRIG:A:SOUR D3",
                "TRIG:A:WIDT:POL POS",
                "TRIG:A:WIDT:RANG SHOR",
                "TRIG:A:WIDT:WIDT 0.000001",
                "SYST:ERR?"
            ]
        );
        let r = RuntTrigger::new(TriggerSource::Channel(2), 0.5, 1.5, Polarity::Negative);
        assert_eq!(
            trigger_writes(Trigger::Runt(r)).await,
            [
                "TRIG:A:TYPE RUNT",
                "TRIG:A:SOUR CH2",
                "TRIG:A:RUNT:POL NEG",
                "TRIG:A:LEV2:RUNT:UPP 1.5",
                "TRIG:A:LEV2:RUNT:LOW 0.5",
                "TRIG:A:RUNT:RANG LONG",
                "TRIG:A:RUNT:WIDT 0",
                "SYST:ERR?"
            ]
        );
        let t = TimeoutTrigger::new(TriggerSource::External, 1.0, LevelState::Low, 0.001);
        assert_eq!(
            trigger_writes(Trigger::Timeout(t)).await,
            [
                "TRIG:A:TYPE TIM",
                "TRIG:A:SOUR EXT",
                "TRIG:A:TIM:RANG LOW",
                "TRIG:A:TIM:TIME 0.001",
                "TRIG:A:LEV5 1",
                "SYST:ERR?"
            ]
        );
        let band = TimeCondition::Outside {
            min: 0.25,
            max: 0.75,
        };
        let s = SlewRateTrigger::new(TriggerSource::Channel(1), -1.0, 1.0, Slope::Falling, band);
        assert_eq!(
            trigger_writes(Trigger::SlewRate(s)).await,
            [
                "TRIG:A:TYPE RIS",
                "TRIG:A:SOUR CH1",
                "TRIG:A:RIS:SLOP NEG",
                "TRIG:A:LEV1:RIS:UPP 1",
                "TRIG:A:LEV1:RIS:LOW -1",
                "TRIG:A:RIS:RANG OUTS",
                "TRIG:A:RIS:TIME 0.5",
                "TRIG:A:RIS:DELT 0.25",
                "SYST:ERR?"
            ]
        );
    }

    #[tokio::test]
    async fn trigger_variants_the_family_lacks_are_refused_before_sending() {
        let ch1 = TriggerSource::Channel(1);
        let lt = TimeCondition::LessThan(1e-6);
        let bad = [
            Trigger::PulseWidth(PulseWidthTrigger::new(ch1, 0.0, Polarity::Either, lt)),
            Trigger::PulseWidth(PulseWidthTrigger::new(
                TriggerSource::Line,
                0.0,
                Polarity::Positive,
                lt,
            )),
            Trigger::Runt(RuntTrigger::new(
                TriggerSource::Digital(0),
                0.0,
                1.0,
                Polarity::Positive,
            )),
            Trigger::Runt(RuntTrigger::new(ch1, 1.0, 0.0, Polarity::Positive)),
            Trigger::Timeout(TimeoutTrigger::new(ch1, 0.0, LevelState::Either, 1e-3)),
            Trigger::SlewRate(SlewRateTrigger::new(ch1, 0.0, 1.0, Slope::Either, lt)),
            Trigger::SlewRate(SlewRateTrigger::new(
                ch1,
                0.0,
                1.0,
                Slope::Rising,
                TimeCondition::Within { min: 2.0, max: 1.0 },
            )),
            Trigger::Edge(EdgeTrigger::new(
                TriggerSource::Digital(16),
                0.0,
                Slope::Rising,
            )),
        ];
        for t in bad {
            let mut d = driver("RTM3004", Fake::new());
            assert!(invalid(d.set_trigger(&t).await), "{t:?}");
            assert!(d.t.writes().is_empty(), "{t:?}");
        }
        let window = Trigger::Window(crate::WindowTrigger::new(
            ch1,
            0.0,
            1.0,
            crate::WindowCondition::Enter,
        ));
        let mut d = driver("RTB2004", Fake::new());
        assert!(matches!(
            d.set_trigger(&window).await,
            Err(Error::Unsupported { .. })
        ));
        assert!(d.t.writes().is_empty());
        assert!(!features(Family::Rtb2000).contains(Feature::WindowTrigger));
    }

    #[tokio::test]
    async fn reads_timing_triggers_back() {
        let fake = Fake::new()
            .reply("TRIG:A:TYPE?", "WIDT")
            .reply("TRIG:A:SOUR?", "D9")
            .reply("TRIG:A:WIDT:POL?", "NEG")
            .reply("TRIG:A:WIDT:RANG?", "WITH")
            .reply("TRIG:A:WIDT:WIDT?", "5.0E-01")
            .reply("TRIG:A:WIDT:DELT?", "2.5E-01")
            .reply("DIG9:TECH?", "TTL");
        let t = driver("RTM3004", fake).trigger().await.unwrap();
        assert_eq!(
            t,
            Trigger::PulseWidth(PulseWidthTrigger::new(
                TriggerSource::Digital(9),
                1.4,
                Polarity::Negative,
                TimeCondition::Within {
                    min: 0.25,
                    max: 0.75
                },
            ))
        );

        let fake = Fake::new()
            .reply("TRIG:A:TYPE?", "RUNT")
            .reply("TRIG:A:SOUR?", "CH3")
            .reply("TRIG:A:RUNT:POL?", "POS")
            .reply("TRIG:A:LEV3:RUNT:UPP?", "2")
            .reply("TRIG:A:LEV3:RUNT:LOW?", "1")
            .reply("TRIG:A:RUNT:RANG?", "SHOR")
            .reply("TRIG:A:RUNT:WIDT?", "1E-6");
        let t = driver("RTM3004", fake).trigger().await.unwrap();
        let r = RuntTrigger::new(TriggerSource::Channel(3), 1.0, 2.0, Polarity::Positive)
            .width(TimeCondition::LessThan(1e-6));
        assert_eq!(t, Trigger::Runt(r));

        let fake = Fake::new()
            .reply("TRIG:A:TYPE?", "RIS")
            .reply("TRIG:A:SOUR?", "EXT")
            .reply("TRIG:A:RIS:SLOP?", "POS")
            .reply("TRIG:A:LEV5:RIS:UPP?", "2")
            .reply("TRIG:A:LEV5:RIS:LOW?", "1")
            .reply("TRIG:A:RIS:RANG?", "LONG")
            .reply("TRIG:A:RIS:TIME?", "1E-8");
        let Trigger::SlewRate(s) = driver("RTM3004", fake).trigger().await.unwrap() else {
            panic!("not a rise-time trigger")
        };
        assert_eq!(
            (s.source, s.slope),
            (TriggerSource::External, Slope::Rising)
        );
        assert_eq!(s.time, TimeCondition::GreaterThan(1e-8));

        let fake = Fake::new()
            .reply("TRIG:A:TYPE?", "TIM")
            .reply("TRIG:A:SOUR?", "CH1")
            .reply("TRIG:A:TIM:RANG?", "HIGH")
            .reply("TRIG:A:TIM:TIME?", "1E-3")
            .reply("TRIG:A:LEV1?", "0.5");
        let t = driver("RTM3004", fake).trigger().await.unwrap();
        let expected = TimeoutTrigger::new(TriggerSource::Channel(1), 0.5, LevelState::High, 1e-3);
        assert_eq!(t, Trigger::Timeout(expected));

        let fake = Fake::new().reply("TRIG:A:TYPE?", "TV");
        assert!(matches!(
            driver("RTM3004", fake).trigger().await,
            Err(Error::Unsupported { .. })
        ));
    }

    #[tokio::test]
    async fn holdoff() {
        let mut d = driver("RTA4004", Fake::new());
        d.set_trigger_holdoff(Some(1e-3)).await.unwrap();
        d.set_trigger_holdoff(None).await.unwrap();
        assert_eq!(
            d.t.writes(),
            [
                "TRIG:A:HOLD:TIME 0.001",
                "TRIG:A:HOLD:MODE TIME",
                "SYST:ERR?",
                "TRIG:A:HOLD:MODE OFF",
                "SYST:ERR?"
            ]
        );
        assert!(invalid(d.set_trigger_holdoff(Some(-1.0)).await));

        let fake = Fake::new()
            .reply("TRIG:A:HOLD:MODE?", "TIME")
            .reply("TRIG:A:HOLD:TIME?", "2E-3");
        let mut d = driver("RTA4004", fake);
        assert_eq!(d.trigger_holdoff().await.unwrap(), Some(2e-3));
        let mut d = driver("RTA4004", Fake::new().reply("TRIG:A:HOLD:MODE?", "OFF"));
        assert_eq!(d.trigger_holdoff().await.unwrap(), None);
    }

    #[tokio::test]
    async fn arithmetic_math() {
        let mut d = driver("RTM3004", Fake::new());
        let sub = MathFunction::Subtract(Source::Channel(1), Source::Channel(2));
        d.set_math(2, Some(&sub)).await.unwrap();
        d.set_math(1, Some(&sub)).await.unwrap();
        d.set_math(3, None).await.unwrap();
        assert_eq!(
            d.t.writes(),
            [
                "CALC:MATH2:EXPR:DEF \"SUB(CH1,CH2)\"",
                "CALC:MATH2:STAT ON",
                "SYST:ERR?",
                "SPEC:STAT OFF",
                "CALC:MATH1:EXPR:DEF \"SUB(CH1,CH2)\"",
                "CALC:MATH1:STAT ON",
                "SYST:ERR?",
                "CALC:MATH3:STAT OFF",
                "SYST:ERR?"
            ]
        );
        let on_math = MathFunction::Add(Source::Math(1), Source::Channel(2));
        let mut d = driver("RTM3004", Fake::new());
        assert!(invalid(d.set_math(2, Some(&on_math)).await));
        assert!(invalid(d.set_math(6, None).await));
        assert!(d.t.writes().is_empty());

        let fake = Fake::new()
            .reply("CALC:MATH2:STAT?", "1")
            .reply("CALC:MATH2:EXPR:DEF?", "\"MUL(CH1,CH3) in V\"");
        let f = driver("RTM3004", fake).math(2).await.unwrap();
        assert_eq!(
            f,
            Some(MathFunction::Multiply(
                Source::Channel(1),
                Source::Channel(3)
            ))
        );
        assert_eq!(
            parse_math_expr("\"CH2/CH1\""),
            Some(MathFunction::Divide(Source::Channel(2), Source::Channel(1)))
        );
        assert_eq!(parse_math_expr("\"SQRT(CH1)\""), None);
        let fake = Fake::new()
            .reply("SPEC:STAT?", "0")
            .reply("CALC:MATH1:STAT?", "0");
        assert_eq!(driver("RTM3004", fake).math(1).await.unwrap(), None);
    }

    #[tokio::test]
    async fn fft_is_the_spectrum_application_as_math_1() {
        let c = FftConfig::new(Source::Channel(2))
            .window(FftWindow::FlatTop)
            .unit(SpectrumUnit::Dbv)
            .center(1e6)
            .span(2e6);
        // The first round clamps the span with -222, the second reaches it.
        let fake = Fake::new()
            .reply_seq(
                "SYST:ERR?",
                [
                    r#"0,"No error""#,
                    r#"-222,"Data out of range""#,
                    r#"0,"No error""#,
                ],
            )
            .reply_seq("SPEC:FREQ:SPAN?", ["5E6", "2.0004E6"])
            .reply("SPEC:FREQ:CENT?", "1E6");
        let mut d = driver("RTB2004", fake);
        d.set_math(1, Some(&MathFunction::Fft(c))).await.unwrap();
        assert_eq!(
            d.t.writes(),
            [
                "CALC:MATH1:STAT OFF",
                "SPEC:STAT ON",
                "SPEC:SOUR CH2",
                "SPEC:FREQ:WIND:TYPE FLAT",
                "SPEC:FREQ:MAGN:SCAL DBV",
                "SYST:ERR?",
                "SPEC:FREQ:SPAN 2000000",
                "SYST:ERR?",
                "SYST:ERR?",
                "SPEC:FREQ:SPAN?",
                "SPEC:FREQ:CENT 1000000",
                "SYST:ERR?",
                "SPEC:FREQ:CENT?",
                "SPEC:FREQ:SPAN 2000000",
                "SYST:ERR?",
                "SPEC:FREQ:SPAN?",
                "SPEC:FREQ:CENT 1000000",
                "SYST:ERR?",
                "SPEC:FREQ:CENT?",
            ]
        );
        // Accepted without -222 but rounded (span/RBW ratio 25 on the
        // RTM3002): taken as it is.
        let fake = Fake::new().reply("SPEC:FREQ:SPAN?", "9.54E3");
        let mut d = driver("RTB2004", fake);
        let c = FftConfig::new(Source::Channel(1)).span(1e4);
        d.set_math(1, Some(&MathFunction::Fft(c))).await.unwrap();
        assert_eq!(
            d.t.writes()
                .iter()
                .filter(|w| w.starts_with("SPEC:FREQ:SPAN "))
                .count(),
            1
        );
        // Still clamped with -222 after six rounds: InvalidArgument.
        let clamp = r#"-222,"Data out of range""#;
        let ok = r#"0,"No error""#;
        let mut errs = [ok; 13];
        for e in errs.iter_mut().skip(1).step_by(2) {
            *e = clamp;
        }
        let fake = Fake::new()
            .reply_seq("SYST:ERR?", errs)
            .reply("SPEC:FREQ:SPAN?", "5E6");
        let mut d = driver("RTB2004", fake);
        let c = FftConfig::new(Source::Channel(1)).span(1e3);
        assert!(invalid(d.set_math(1, Some(&MathFunction::Fft(c))).await));
        let mut d = driver("RTB2004", Fake::new());
        assert!(invalid(d.set_math(2, Some(&MathFunction::Fft(c))).await));
        let of_math = FftConfig::new(Source::Math(2));
        assert!(invalid(
            d.set_math(1, Some(&MathFunction::Fft(of_math))).await
        ));
        assert!(d.t.writes().is_empty());

        let fake = Fake::new()
            .reply("SPEC:STAT?", "1")
            .reply("SPEC:SOUR?", "CH2")
            .reply("SPEC:FREQ:WIND:TYPE?", "BLAC")
            .reply("SPEC:FREQ:MAGN:SCAL?", "DBM")
            .reply("SPEC:FREQ:CENT?", "1E6")
            .reply("SPEC:FREQ:SPAN?", "2E6");
        let Some(MathFunction::Fft(r)) = driver("RTB2004", fake).math(1).await.unwrap() else {
            panic!("not an FFT")
        };
        assert_eq!(r.window, Some(FftWindow::BlackmanHarris));
        assert_eq!(
            (r.unit, r.center, r.span),
            (Some(SpectrumUnit::Dbm), Some(1e6), Some(2e6))
        );
    }

    #[tokio::test]
    async fn reads_spectrum() {
        let mut block = b"#18".to_vec();
        for v in [10.0f32, 20.0] {
            block.extend_from_slice(&v.to_le_bytes());
        }
        let fake = Fake::new()
            .reply("SPEC:FREQ:MAGN:SCAL?", "DBUV")
            .reply("SPEC:WAV:SPEC:DATA:XOR?", "0")
            .reply("SPEC:WAV:SPEC:DATA:XINC?", "1E3")
            .reply_bytes("SPEC:WAV:SPEC:DATA?", block);
        let mut d = driver("RTM3004", fake);
        let s = d.read_spectrum(1).await.unwrap();
        assert_eq!((s.f0, s.df, s.unit), (0.0, 1e3, SpectrumUnit::Dbv));
        assert_eq!(s.values, [-110.0, -100.0]);
        assert!(invalid(d.read_spectrum(2).await));
        let fake = Fake::new().reply("SPEC:FREQ:MAGN:SCAL?", "DBW");
        assert!(matches!(
            driver("RTM3004", fake).read_spectrum(1).await,
            Err(Error::Unsupported { .. })
        ));
    }

    #[tokio::test]
    async fn digital_channels() {
        let mut d = driver("RTM3004", Fake::new());
        let c = DigitalConfig::new().enabled(true).threshold(0.8);
        d.configure_digital(9, &c).await.unwrap();
        assert_eq!(
            d.t.writes(),
            [
                "LOG2:STAT ON",
                "DIG9:DISP ON",
                "DIG9:TECH MAN",
                "DIG9:THR 0.8",
                "SYST:ERR?"
            ]
        );
        assert!(invalid(d.configure_digital(16, &c).await));

        let fake = Fake::new()
            .reply("LOG1:STAT?", "1")
            .reply("DIG2:DISP?", "1")
            .reply("DIG2:TECH?", "MAN")
            .reply("DIG2:THR?", "0.8");
        let r = driver("RTM3004", fake).digital(2).await.unwrap();
        assert_eq!(r, DigitalConfig::new().enabled(true).threshold(0.8));

        let fake = Fake::new()
            .reply("ACQ:STAT?", "COMP")
            .reply("DIG2:DATA:HEAD?", "0,2E-6,3,1")
            .reply("DIG2:DATA?", "1,0,1");
        let mut d = driver("RTM3004", fake);
        let w = d.read_waveform(Source::Digital(2)).await.unwrap();
        assert_eq!((w.values, w.t0, w.dt), (vec![1.0, 0.0, 1.0], 0.0, 1e-6));
        assert_eq!(
            d.t.writes(),
            [
                "FORM ASC,0",
                "ACQ:STAT?",
                "DIG2:DATA:POIN MAX",
                "DIG2:DATA:HEAD?",
                "DIG2:DATA?"
            ]
        );
    }

    #[tokio::test]
    async fn segments_use_history_positive_index() {
        let mut d = driver("RTM3004", Fake::new());
        d.configure_segments(Some(100)).await.unwrap();
        d.configure_segments(None).await.unwrap();
        assert_eq!(
            d.t.writes(),
            [
                "ACQ:SEGM:STAT ON",
                "ACQ:NSIN:COUN 100",
                "SYST:ERR?",
                "ACQ:SEGM:STAT OFF",
                "ACQ:NSIN:COUN 1",
                "SYST:ERR?"
            ]
        );
        assert!(invalid(d.configure_segments(Some(0)).await));

        let fake = Fake::new()
            .reply("ACQ:SEGM:STAT?", "1")
            .reply("ACQ:NSIN:COUN?", "100");
        assert_eq!(driver("RTM3004", fake).segments().await.unwrap(), Some(100));

        let fake = Fake::new()
            .reply("ACQ:AVA?", "5")
            .reply("CALC:MATH2:DATA:HEAD?", "0,1,2,1")
            .reply_bytes("CALC:MATH2:DATA?", b"#18\0\0\0\0\0\0\0\0".to_vec());
        let mut d = driver("RTM3004", fake);
        let w = d.read_segment(Source::Math(2), 1).await.unwrap();
        assert_eq!(w.values, [0.0, 0.0]);
        assert_eq!(&d.t.writes()[..2], ["ACQ:AVA?", "CALC:MATH2:HIST:CURR 1"]);
        assert!(invalid(d.read_segment(Source::Math(2), 6).await));
        assert!(invalid(d.read_segment(Source::Reference(1), 1).await));
    }

    #[tokio::test]
    async fn setup_slots_and_references() {
        let fake = Fake::new().reply("*OPC?", "1");
        let mut d = driver("RTM3004", fake);
        d.save_setup(3).await.unwrap();
        d.recall_setup(3).await.unwrap();
        d.save_reference(Source::Math(1), 2).await.unwrap();
        d.show_reference(2, true).await.unwrap();
        assert_eq!(
            d.t.writes(),
            [
                "MMEM:CDIR \"/INT/SETTINGS\"",
                "MMEM:STOR:STAT 1,\"SLOT3.SET\"",
                "SYST:ERR?",
                "MMEM:CDIR \"/INT/SETTINGS\"",
                "MMEM:LOAD:STAT 1,\"SLOT3.SET\"",
                "*OPC?",
                "SYST:ERR?",
                "REFC2:SOUR MA1",
                "REFC2:UPD",
                "SYST:ERR?",
                "REFC2:STAT ON",
                "SYST:ERR?"
            ]
        );
        let mut d = driver("RTM3004", Fake::new());
        assert!(invalid(d.save_reference(Source::Digital(0), 1).await));
        assert!(invalid(d.save_reference(Source::Channel(1), 5).await));
        assert!(invalid(d.show_reference(0, true).await));
        assert!(invalid(d.restore_setup(&[]).await));
        assert!(d.t.writes().is_empty());
    }

    #[tokio::test]
    async fn setup_transfer_is_binary_safe() {
        let fake = Fake::new()
            .reply_bytes("SYST:SET?", b"#13\x00\xff\n\n".to_vec())
            .reply("*OPC?", "1");
        let mut d = driver("RTM3004", fake);
        let setup = d.setup().await.unwrap();
        assert_eq!(setup, [0x00, 0xff, b'\n']);
        d.restore_setup(&setup).await.unwrap();
        assert_eq!(d.t.writes()[1], "SYST:SET #13\0\u{fffd}\n");
        assert_eq!(&d.t.writes()[2..], ["*OPC?", "SYST:ERR?"]);
    }

    #[tokio::test]
    async fn force_trigger_without_pending_acquisition_is_ok() {
        let fake = Fake::new().reply_seq(
            "SYST:ERR?",
            [r#"-221,"Settings conflict""#, r#"0,"No error""#],
        );
        let mut d = driver("RTM3004", fake);
        d.force_trigger().await.unwrap();
        assert_eq!(d.t.writes(), ["*TRG", "SYST:ERR?", "SYST:ERR?"]);
        let fake = Fake::new().reply_seq(
            "SYST:ERR?",
            [r#"-200,"Execution error""#, r#"0,"No error""#],
        );
        assert!(driver("RTM3004", fake).force_trigger().await.is_err());
    }
}
