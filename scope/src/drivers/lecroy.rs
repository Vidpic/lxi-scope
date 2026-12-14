//! Teledyne LeCroy MAUI dialect: WaveSurfer 3000z, WaveSurfer 4000HD,
//! HDO4000A, HDO6000B, HDO8000A, WaveRunner 8000HD, WaveRunner 9000,
//! WavePro HD, LabMaster / WaveMaster.
//!
//! Commands from the *MAUI Oscilloscopes Remote Control and Automation
//! Manual* (February 2026; the 2017 edition documents the same syntax for
//! every command used here). Line numbers (`l.9616`) are those of its
//! `pdftotext -layout` output; `<family> OM l.<n>` cites an operator's
//! manual. The operator's manuals add input coupling limits, the glitch
//! conditions, the holdoff limit, the FFT output units and the six setup
//! panels.
//!
//! # Command route
//!
//! The manual offers two routes: the "legacy" IEEE 488.2 command set (part 7)
//! and Automation CVARs wrapped in `VBS '…'` / `VBS? 'return=…'`. Automation
//! is the "native language" of MAUI, but the manual does not list the CVARs:
//! it defers to the MAUI Studio Browser on the instrument. The 488.2 set is
//! fully documented, "will continue to be" supported, and covers almost
//! everything this driver needs, so the driver uses it. Exceptions, each a
//! CVAR the manual shows in its examples:
//! - [`sample_rate`](Oscilloscope::sample_rate) reads
//!   `app.Acquisition.Horizontal.TimePerPoint` ("the current sample period").
//! - [`show_reference`](Oscilloscope::show_reference) sets
//!   `app.Memory.M<n>.View`: `TRA` takes only C/F traces (l.11562), and
//!   `View` is the display switch of every trace object (`C1.View = True`,
//!   l.3429; `app.measure.p1.view`, l.1928).
//!
//! What the manuals do not cover, and the driver therefore leaves out:
//! - Runt, window and slew-rate triggers need an upper and a lower level
//!   (HDO4000A OM l.2315); `TRLV` sets one level per source and the CVARs
//!   are not documented. Dropout (`TRSE DROP`) restarts its timer on one
//!   edge only ("Ignore Opposite Edge", HDO4000A OM l.2338), which is not
//!   [`TimeoutTrigger`](crate::TimeoutTrigger)'s "stays high/low"; the
//!   switch for both edges is a CVAR only.
//! - Digital channels: `DIGITAL1:WF?` returns a digXML file whose layout
//!   the manual only sketches (l.7980, l.8192), and the
//!   `app.LogicAnalyzer` settings (lines, thresholds) are not documented.
//!
//! # Session setup
//!
//! Before the first command the driver sends, once per session (again after
//! [`reset`](Oscilloscope::reset)):
//! - `CHDR OFF`: responses without the command header and without units
//!   (`200E-3` instead of `C1:VDIV 200E-3 V`).
//! - `CFMT DEF9,WORD,BIN`: waveform samples as 16-bit signed integers. The HD
//!   models digitise with 12 bits; `BYTE` would keep only the upper 8 bits.
//!   `WORD` is lossless on the 8-bit models too.
//! - `CORD LO`: least significant byte first, in the descriptor and the data.
//! - `*CLS`: clear stale command/execution errors.
//!
//! Raw access through [`Oscilloscope::scpi`] does not trigger the setup.
//!
//! # Facts the conversions rely on
//! - `TRDL` (trigger delay) is the trigger position relative to the screen
//!   centre; "positive values move the trigger position to the right … and
//!   increase the portion of the waveform before the trigger point". The
//!   screen centre is then `-TRDL` after the trigger, so
//!   [`TimebaseConfig::delay`] `= -TRDL`.
//! - `TRMD` is both the trigger sweep (`AUTO`, `NORM`) and the run state
//!   (`SINGLE`, `STOP`). The driver remembers the last sweep so that
//!   [`run`](Oscilloscope::run) can restore it.
//! - `INR?` bit 0 (value 1): "a new signal has been acquired in acquisition
//!   memory and read out into the main memory". Reading `INR?` clears it.
//!   [`wait_for_acquisition`](Oscilloscope::wait_for_acquisition) polls this
//!   bit instead of blocking on `WAIT`/`*OPC?`, which would leave a stale
//!   reply behind if the query times out.
//! - Errors: there is no `SYST:ERR?`. `CMR?` (command parser error, codes
//!   1..13) and `EXR?` (execution error, codes 21..64) each hold the last error
//!   and are cleared by reading. See [`LeCroy::check`].
//! - `<trace>:WF? ALL` returns one IEEE 488.2 block: the WAVEDESC descriptor,
//!   then user text, trigger and RIS times, then `DATA_ARRAY_1`. The
//!   descriptor gives the block lengths, see [`WaveDesc`].
//!   Volts = `VERTICAL_GAIN * raw - VERTICAL_OFFSET`;
//!   `t[i] = HORIZ_OFFSET + i * HORIZ_INTERVAL` (seconds from the trigger).
//! - `WFSU SP,0,NP,0,FP,0,SN,0`: all points, no sparsing, all segments.
//!
//! Only verified against the manuals and unit tests, not on hardware.

use std::time::Duration;

use async_trait::async_trait;
use lxi_transport::{ScpiExt, ScpiTransport};

use crate::{
    AcquisitionConfig, BandwidthLimit, ChannelConfig, Coupling, EdgeTrigger, Error, Family,
    Feature, Features, FftConfig, FftWindow, ImageFormat, Impedance, MathFunction, Measurement,
    Oscilloscope, Polarity, PulseWidthTrigger, Result, RunState, ScopeInfo, Slope, Source,
    Spectrum, SpectrumUnit, TimeCondition, TimebaseConfig, Trigger, TriggerCoupling, TriggerSource,
    TriggerSweep, Waveform,
};

/// Poll interval while waiting for an acquisition.
const POLL: Duration = Duration::from_millis(20);
/// After `TRMD SINGLE` the instrument may calibrate for "several seconds"
/// before it answers; the manual asks for an I/O timeout of at least 10 s.
const ARM_IO_TIMEOUT: Duration = Duration::from_secs(10);
/// `INR?` bit 0: new signal acquired.
const INR_NEW_SIGNAL: u32 = 1;
/// `ATTN` accepts only these factors.
const ATTENUATIONS: [f64; 12] = [
    1.0, 2.0, 5.0, 10.0, 20.0, 25.0, 50.0, 100.0, 200.0, 500.0, 1000.0, 10000.0,
];
/// `BWL` filter keywords and their frequency.
const BW_FILTERS: [(&str, f64); 8] = [
    ("20MHZ", 20e6),
    ("200MHZ", 200e6),
    ("500MHZ", 500e6),
    ("1GHZ", 1e9),
    ("2GHZ", 2e9),
    ("3GHZ", 3e9),
    ("4GHZ", 4e9),
    ("6GHZ", 6e9),
];
/// Math (`F1..F4`) and memory (`M1..M4`) traces accepted as sources. The
/// manual promises F1..F4 on every MAUI scope (they replace the legacy
/// TA..TD); higher numbers depend on the model, and a query for a trace that
/// does not exist gets no answer at all.
const MAX_MATH_OR_MEMORY: u8 = 4;
/// Internal setup panels for `*SAV` (1..=6) and `*RCL` (0 = factory
/// default): "the six Recall buttons under Recall From Internal Setup" in
/// every family's operator's manual (HDO4000A OM l.5031, WaveSurfer 3000z
/// OM l.3612); `*SAV` l.12802, `*RCL` l.12688.
const SETUP_PANELS: u8 = 6;
/// Longest holdoff: "The maximum allowed time is 20 seconds" (HDO4000A OM
/// l.2507, the same sentence in every family's manual).
const MAX_HOLDOFF: f64 = 20.0;
/// `PNSU?` ends the setup with this CRC trailer, `PNSU` needs it (l.12629).
const PNSU_TRAILER: &str = "ffffffff";

pub(crate) struct LeCroy<T> {
    t: T,
    info: ScopeInfo,
    /// `CHDR OFF` etc. have been sent, see the module docs.
    setup_done: bool,
    /// Last trigger sweep seen or set; `TRMD` forgets it when stopped.
    sweep: Option<TriggerSweep>,
    /// `single()` cleared `INR?` and armed: completion shows up as INR bit 0.
    single_armed: bool,
}

impl<T: ScpiTransport> LeCroy<T> {
    pub(crate) fn new(t: T, info: ScopeInfo) -> Self {
        Self {
            t,
            info,
            setup_done: false,
            sweep: None,
            single_armed: false,
        }
    }

    /// Session setup, see the module docs.
    async fn session(&mut self) -> Result<()> {
        if !self.setup_done {
            for cmd in ["CHDR OFF", "CFMT DEF9,WORD,BIN", "CORD LO", "*CLS"] {
                self.t.write(cmd).await?;
            }
            self.setup_done = true;
        }
        Ok(())
    }

    async fn w(&mut self, cmd: &str) -> Result<()> {
        Ok(self.t.write(cmd).await?)
    }

    async fn q(&mut self, cmd: &str) -> Result<String> {
        Ok(self.t.query(cmd).await?.trim().to_ascii_uppercase())
    }

    async fn f(&mut self, cmd: &str) -> Result<f64> {
        let s = self.q(cmd).await?;
        parse_num(&s).ok_or_else(|| parse_err(cmd, &s))
    }

    async fn register(&mut self, cmd: &str) -> Result<u32> {
        let s = self.q(cmd).await?;
        parse_num(&s)
            .filter(|v| *v >= 0.0)
            .map(|v| v as u32)
            .ok_or_else(|| parse_err(cmd, &s))
    }

    /// Surface commands the instrument rejected: `CMR?` (parser errors),
    /// then `EXR?` (execution errors). Both registers hold only the last
    /// error and are cleared by reading. Values the instrument clamps to its
    /// range are not errors (they set the VAB bit of `*STB?` instead).
    async fn check(&mut self) -> Result<()> {
        let cmr = self.register("CMR?").await?;
        let exr = self.register("EXR?").await?;
        let (code, message) = if cmr != 0 {
            (cmr, cmr_message(cmr))
        } else if exr != 0 {
            (exr, exr_message(exr))
        } else {
            return Ok(());
        };
        Err(Error::Transport(lxi_transport::Error::Instrument {
            code: code as i32,
            message: message.to_string(),
        }))
    }

    /// Trace name in `WF?`/`PAVA?`: `C1..Cn`, `F1..F4`, `M1..M4`.
    fn trace(&self, source: Source) -> Result<String> {
        match source {
            Source::Channel(n) => {
                self.info.check_channel(n)?;
                Ok(format!("C{n}"))
            }
            Source::Math(n @ 1..=MAX_MATH_OR_MEMORY) => Ok(format!("F{n}")),
            Source::Reference(n @ 1..=MAX_MATH_OR_MEMORY) => Ok(format!("M{n}")),
            Source::Digital(_) => Err(self.info.unsupported("digital channels")),
            other => Err(Error::InvalidArgument(format!(
                "{other}: only math F1..F{MAX_MATH_OR_MEMORY} and memories M1..M{MAX_MATH_OR_MEMORY} are supported"
            ))),
        }
    }

    /// Trigger source name in `TRSE … SR,<src>`, `<src>:TRLV` etc.
    fn trigger_source(&self, source: TriggerSource) -> Result<String> {
        match source {
            TriggerSource::Digital(_) => Err(self.info.unsupported("digital trigger sources")),
            TriggerSource::Channel(n) => {
                self.info.check_channel(n)?;
                Ok(format!("C{n}"))
            }
            TriggerSource::External => Ok("EX".into()),
            TriggerSource::Line => Ok("LINE".into()),
        }
    }

    /// `TRMD?` while acquiring continuously: remember the sweep.
    async fn trigger_mode(&mut self) -> Result<String> {
        let mode = self.q("TRMD?").await?;
        match mode.as_str() {
            "AUTO" => self.sweep = Some(TriggerSweep::Auto),
            "NORM" => self.sweep = Some(TriggerSweep::Normal),
            _ => {}
        }
        Ok(mode)
    }

    /// `F<n>` for math channel `n`, 1..=4 (see [`MAX_MATH_OR_MEMORY`]).
    fn math_trace(&self, n: u8) -> Result<String> {
        self.trace(Source::Math(n))
    }

    /// `M<n>` for reference `n`, 1..=4.
    fn memory(&self, n: u8) -> Result<String> {
        self.trace(Source::Reference(n))
    }

    /// `[<trace>:]DEF` parameters for `function` on math channel `math`:
    /// `EQN,'C1+C2'` or `EQN,'FFT(C1)',TYPE,…,WINDOW,…` (l.11731, operator
    /// table l.11811–11861).
    fn math_definition(&self, math: u8, function: &MathFunction) -> Result<String> {
        let operand = |s: Source| -> Result<String> {
            if s == Source::Math(math) {
                return Err(Error::InvalidArgument(format!(
                    "F{math} cannot use itself as a source"
                )));
            }
            self.trace(s)
        };
        let binary = |a: Source, op: char, b: Source| -> Result<String> {
            Ok(format!("EQN,'{}{op}{}'", operand(a)?, operand(b)?))
        };
        match *function {
            MathFunction::Add(a, b) => binary(a, '+', b),
            MathFunction::Subtract(a, b) => binary(a, '-', b),
            MathFunction::Multiply(a, b) => binary(a, '*', b),
            MathFunction::Divide(a, b) => binary(a, '/', b),
            MathFunction::Fft(c) => {
                if c.center.is_some() || c.span.is_some() {
                    return Err(Error::InvalidArgument(
                        "the MAUI FFT has no centre/span setting (DEFINE l.11812): its span \
                         follows the sample rate, its resolution the record length"
                            .into(),
                    ));
                }
                let mut cmd = format!("EQN,'FFT({})'", operand(c.source)?);
                if let Some(u) = c.unit {
                    cmd += match u {
                        SpectrumUnit::Dbm => ",TYPE,POWERSPECTRUM",
                        SpectrumUnit::Linear => ",TYPE,MAGNITUDE",
                        SpectrumUnit::Dbv => {
                            return Err(Error::InvalidArgument(
                                "the MAUI power spectrum is in dBm (l.11812); use SpectrumUnit::Dbm".into(),
                            ));
                        }
                    };
                }
                if let Some(w) = c.window {
                    cmd += ",WINDOW,";
                    cmd += fft_window_cmd(w)?;
                }
                Ok(cmd)
            }
        }
    }

    /// `TRSE?` → its fields, upper case. `TRSE?` → `EDGE,SR,C1,HT,OFF`.
    async fn trse(&mut self) -> Result<(String, Vec<String>)> {
        let trse = self.q("TRSE?").await?;
        let fields = trse.split(',').map(|f| f.trim().to_string()).collect();
        Ok((trse, fields))
    }

    /// [`Self::check`] with the I/O timeout raised to [`ARM_IO_TIMEOUT`],
    /// for commands that block the parser while a panel loads.
    async fn check_slow(&mut self) -> Result<()> {
        let io_timeout = self.t.timeout();
        self.t.set_timeout(io_timeout.max(ARM_IO_TIMEOUT));
        let result = self.check().await;
        self.t.set_timeout(io_timeout);
        result
    }

    /// See [`set_trigger`](Oscilloscope::set_trigger).
    async fn set_pulse_width(&mut self, p: &PulseWidthTrigger) -> Result<()> {
        if p.source == TriggerSource::Line {
            return Err(Error::InvalidArgument(
                "no pulse-width trigger on the line source".into(),
            ));
        }
        let src = self.trigger_source(p.source)?;
        let polarity = match p.polarity {
            Polarity::Positive => "POS",
            Polarity::Negative => "NEG",
            Polarity::Either => {
                return Err(Error::InvalidArgument(
                    "TRSL offers POS and NEG only, no either polarity".into(),
                ));
            }
        };
        let width = glitch_width_cmd(p.width)?;

        self.session().await?;
        self.w(&format!("TRSE GLIT,SR,{src},{width}")).await?;
        self.w(&format!("{src}:TRSL {polarity}")).await?;
        self.w(&format!("{src}:TRLV {}", p.level)).await?;
        self.check().await
    }

    /// Poll `INR?` until bit 0 is set. Raises the I/O timeout meanwhile,
    /// see [`ARM_IO_TIMEOUT`].
    async fn poll_new_signal(&mut self, timeout: Duration) -> Result<()> {
        let io_timeout = self.t.timeout();
        self.t.set_timeout(io_timeout.max(ARM_IO_TIMEOUT));
        let deadline = tokio::time::Instant::now() + timeout;
        let result = loop {
            match self.register("INR?").await {
                Ok(inr) if inr & INR_NEW_SIGNAL != 0 => break Ok(()),
                Ok(_) => {}
                Err(e) => break Err(e),
            }
            if tokio::time::Instant::now() >= deadline {
                break Err(Error::AcquisitionTimeout(timeout));
            }
            tokio::time::sleep(POLL).await;
        };
        self.t.set_timeout(io_timeout);
        result
    }
}

fn parse_err(what: &str, got: &str) -> Error {
    Error::Transport(lxi_transport::Error::Parse(format!(
        "{what}: unexpected '{got}'"
    )))
}

/// Number in a response. Tolerates a header (`C1:VDIV 0.5`) and a unit
/// suffix (`3.6E-9S`) in case `CHDR OFF` is lost, e.g. after a reboot.
fn parse_num(s: &str) -> Option<f64> {
    let last = s.split_whitespace().last()?;
    let number = last.trim_end_matches(|c: char| c.is_ascii_alphabetic() || c == '%');
    number.parse().ok()
}

fn on_off(b: bool) -> &'static str {
    if b { "ON" } else { "OFF" }
}

/// A time in a response: `2E-08`, `2E-08 S`, or with a multiplier as in
/// commands (`20NS`, "TDIV 5 US", l.7101).
fn parse_seconds(s: &str) -> Option<f64> {
    let t: String = s
        .chars()
        .filter(|c| !c.is_whitespace())
        .collect::<String>()
        .to_ascii_uppercase();
    let t = t.strip_suffix('S').unwrap_or(&t);
    let (number, factor) = match t.chars().last()? {
        'M' => (&t[..t.len() - 1], 1e-3),
        'U' => (&t[..t.len() - 1], 1e-6),
        'N' => (&t[..t.len() - 1], 1e-9),
        'P' => (&t[..t.len() - 1], 1e-12),
        _ => (t, 1.0),
    };
    number.parse::<f64>().ok().map(|v| v * factor)
}

/// Split a response at the commas outside quotes:
/// `EQN,'C1+C2',UNITS,V` → `EQN`, `'C1+C2'`, `UNITS`, `V`.
fn split_fields(s: &str) -> Vec<&str> {
    let mut fields = Vec::new();
    let mut quote = None;
    let mut start = 0;
    for (i, c) in s.char_indices() {
        match (c, quote) {
            ('\'' | '"', None) => quote = Some(c),
            (c, Some(q)) if c == q => quote = None,
            (',', None) => {
                fields.push(s[start..i].trim());
                start = i + 1;
            }
            _ => {}
        }
    }
    fields.push(s[start..].trim());
    fields
}

/// Value after `key` in a list of `<name>,<value>` pairs.
fn pair_value<'a>(pairs: &[&'a str], key: &str) -> Option<&'a str> {
    pairs
        .as_chunks::<2>()
        .0
        .iter()
        .find(|p| p[0] == key)
        .map(|p| p[1])
}

/// `C1`, `F2`, `M3` → source.
fn parse_trace(name: &str) -> Option<Source> {
    let kind = name.get(..1)?;
    let n: u8 = name.get(1..)?.parse().ok()?;
    match kind {
        "C" => Some(Source::Channel(n)),
        "F" => Some(Source::Math(n)),
        "M" => Some(Source::Reference(n)),
        _ => None,
    }
}

/// FFT `WINDOW` keyword (l.11815). MAUI has Blackman-Harris, not the plain
/// Blackman window.
fn fft_window_cmd(w: FftWindow) -> Result<&'static str> {
    Ok(match w {
        FftWindow::Rectangular => "RECTANGULAR",
        FftWindow::Hann => "VONHANN",
        FftWindow::Hamming => "HAMMING",
        FftWindow::BlackmanHarris => "BLACKMANHARRIS",
        FftWindow::FlatTop => "FLATTOP",
        FftWindow::Blackman => {
            return Err(Error::InvalidArgument(
                "MAUI has no Blackman FFT window, only Blackman-Harris".into(),
            ));
        }
    })
}

/// `WINDOW` value in `DEF?` → window. `RECT` is the 2017 manual's spelling.
fn parse_fft_window(s: &str) -> Option<FftWindow> {
    Some(match s {
        "RECTANGULAR" | "RECT" => FftWindow::Rectangular,
        "VONHANN" | "HANN" | "HANNING" => FftWindow::Hann,
        "HAMMING" => FftWindow::Hamming,
        "BLACKMANHARRIS" => FftWindow::BlackmanHarris,
        "FLATTOP" => FftWindow::FlatTop,
        _ => return None,
    })
}

/// `F<n>:DEF?` answer → function, `None` for an equation this driver does
/// not model (e.g. `AVG(C1)`). The answer is formatted like the command
/// (l.11752): `EQN,'C1+C2'` or `EQN,'FFT(C1)',TYPE,MAGNITUDE,WINDOW,…`.
fn parse_math(answer: &str) -> Option<MathFunction> {
    let fields = split_fields(answer);
    let eqn: String = pair_value(&fields, "EQN")?
        .trim_matches(|c| c == '\'' || c == '"')
        .chars()
        .filter(|c| !c.is_whitespace())
        .collect();
    if let Some(inner) = eqn.strip_prefix("FFT(").and_then(|r| r.strip_suffix(')')) {
        let unit = match pair_value(&fields, "TYPE") {
            Some("POWERSPECTRUM") => Some(SpectrumUnit::Dbv),
            Some("MAGNITUDE") => Some(SpectrumUnit::Linear),
            _ => None,
        };
        return Some(MathFunction::Fft(FftConfig {
            source: parse_trace(inner)?,
            window: pair_value(&fields, "WINDOW").and_then(parse_fft_window),
            unit,
            center: None,
            span: None,
        }));
    }
    let (i, op) = eqn.char_indices().find(|(_, c)| "+-*/".contains(*c))?;
    let a = parse_trace(&eqn[..i])?;
    let b = parse_trace(&eqn[i + 1..])?;
    Some(match op {
        '+' => MathFunction::Add(a, b),
        '-' => MathFunction::Subtract(a, b),
        '*' => MathFunction::Multiply(a, b),
        _ => MathFunction::Divide(a, b),
    })
}

/// `HT,…,HV,…[,HV2,…]` of a glitch trigger (`TRSE GLIT`, hold types
/// l.9688–9700). Glitch "triggers upon finding a pulse-width that is less
/// than a specified time or within a specified time range" (HDO4000A OM
/// l.2159): `PS` and `P2` only.
fn glitch_width_cmd(width: TimeCondition) -> Result<String> {
    let positive = |t: f64| t > 0.0 && t.is_finite();
    match width {
        TimeCondition::LessThan(t) if positive(t) => Ok(format!("HT,PS,HV,{t}")),
        TimeCondition::Within { min, max } if positive(min) && max > min && positive(max) => {
            Ok(format!("HT,P2,HV,{min},HV2,{max}"))
        }
        TimeCondition::LessThan(_) | TimeCondition::Within { .. } => Err(Error::InvalidArgument(
            format!("pulse width {width:?}: times must be > 0 and min < max"),
        )),
        TimeCondition::GreaterThan(_) | TimeCondition::Outside { .. } => {
            Err(Error::InvalidArgument(format!(
                "pulse width {width:?}: the MAUI glitch trigger (TRSE GLIT) offers less than \
                 and within a range only"
            )))
        }
    }
}

/// `TRSE?` pairs after the type → width condition. `PL` is accepted for
/// reading although [`glitch_width_cmd`] does not send it.
fn parse_glitch_width(pairs: &[&str]) -> Option<TimeCondition> {
    let hv = || pair_value(pairs, "HV").and_then(parse_seconds);
    Some(match pair_value(pairs, "HT")? {
        "PS" => TimeCondition::LessThan(hv()?),
        "PL" => TimeCondition::GreaterThan(hv()?),
        "P2" => TimeCondition::Within {
            min: hv()?,
            max: pair_value(pairs, "HV2").and_then(parse_seconds)?,
        },
        _ => return None,
    })
}

/// CMR (command error) codes, manual table "CMR Status Register Structure".
fn cmr_message(code: u32) -> &'static str {
    match code {
        1 => "unrecognized command/query header",
        2 => "illegal header path",
        3 => "illegal number",
        4 => "illegal number suffix",
        5 => "unrecognized keyword",
        6 => "string error",
        7 => "GET embedded in another message",
        10 => "arbitrary data block expected",
        11 => "non-digit character in byte count field of arbitrary data block",
        12 => "EOI detected during definite length data block transfer",
        13 => "extra bytes detected during definite length data block transfer",
        _ => "command error",
    }
}

/// EXR (execution error) codes, manual table "EXR Status Register Structure".
fn exr_message(code: u32) -> &'static str {
    match code {
        21 => "permission error: the command cannot be executed in local mode",
        22 => "environment error: the oscilloscope is not configured to process this command",
        23 => "option error: the command applies to an option which is not installed",
        24 => "unresolved parsing error",
        25 => "parameter error: too many parameters",
        26 => "non-implemented command",
        27 => "parameter missing",
        30 => "hex data error",
        31 => "waveform error: data length does not match the descriptor",
        32 => "waveform descriptor error",
        33 => "waveform text error",
        34 => "waveform time error",
        35 => "waveform data error",
        36 => "panel setup error",
        50..=62 => "mass storage error",
        _ => "execution error",
    }
}

/// `CPL` keyword for a coupling/termination pair. The LabMaster/WaveMaster
/// inputs are 50 Ω only ("DC 50 Ω or GND" for every input type, LabMaster
/// operator's manual); all other families offer D50, D1M, A1M and GND.
fn coupling_cmd(family: Family, coupling: Coupling, impedance: Impedance) -> Result<&'static str> {
    let fifty_only = family == Family::LabMaster;
    match (coupling, impedance) {
        (Coupling::Ground, _) => Ok("GND"),
        (Coupling::Dc, Impedance::FiftyOhm) => Ok("D50"),
        (_, Impedance::OneMegohm) if fifty_only => Err(Error::InvalidArgument(
            "LabMaster/WaveMaster inputs are 50 Ω only (DC 50 Ω or GND)".into(),
        )),
        (Coupling::Dc, Impedance::OneMegohm) => Ok("D1M"),
        (Coupling::Ac, Impedance::OneMegohm) => Ok("A1M"),
        (Coupling::Ac, Impedance::FiftyOhm) => Err(Error::InvalidArgument(
            "AC coupling is only available at 1 MΩ".into(),
        )),
    }
}

/// `CPL?` answer → coupling and, unless grounded, termination. `OVL` means
/// the 50 Ω input was overloaded and disconnected; it is reported as DC 50 Ω.
fn parse_coupling(s: &str) -> Option<(Coupling, Option<Impedance>)> {
    Some(match s {
        "A1M" => (Coupling::Ac, Some(Impedance::OneMegohm)),
        "D1M" => (Coupling::Dc, Some(Impedance::OneMegohm)),
        "D50" | "OVL" => (Coupling::Dc, Some(Impedance::FiftyOhm)),
        "GND" => (Coupling::Ground, None),
        _ => return None,
    })
}

/// `BWL` keyword for a filter. The manual lists OFF, 20 MHz … 6 GHz; 500 MHz
/// and 2 GHz only on the HDO9000 (not handled here) and on WaveMaster /
/// LabMaster, which "have more settings". Which of the rest a model has
/// depends on its bandwidth; the instrument rejects the others and
/// [`LeCroy::check`] reports it.
fn bandwidth_cmd(family: Family, limit: BandwidthLimit) -> Result<&'static str> {
    let hz = match limit {
        BandwidthLimit::Full => return Ok("OFF"),
        BandwidthLimit::Hz(hz) => hz,
    };
    let filter = BW_FILTERS
        .iter()
        .find(|(_, f)| (f - hz).abs() < 1.0)
        .map(|(k, _)| *k);
    match filter {
        Some(k @ ("500MHZ" | "2GHZ")) if family != Family::LabMaster => {
            Err(Error::InvalidArgument(format!(
                "no {k} filter on {family}; the manual lists 500 MHz and 2 GHz for HDO9000 and WaveMaster/LabMaster only"
            )))
        }
        Some(k) => Ok(k),
        None => Err(Error::InvalidArgument(format!(
            "no {hz} Hz filter; BWL offers 20 MHz, 200 MHz, 500 MHz, 1, 2, 3, 4 and 6 GHz"
        ))),
    }
}

/// Filter of channel `ch` in a `BWL?` answer such as
/// `C1,200MHZ,C2,OFF,C3,OFF,C4,OFF`.
fn parse_bandwidth(answer: &str, ch: u8) -> Option<BandwidthLimit> {
    let fields: Vec<&str> = answer.split(',').map(str::trim).collect();
    let name = format!("C{ch}");
    let mode = fields.as_chunks::<2>().0.iter().find(|p| p[0] == name)?[1];
    if mode == "OFF" {
        return Some(BandwidthLimit::Full);
    }
    BW_FILTERS
        .iter()
        .find(|(k, _)| *k == mode)
        .map(|(_, hz)| BandwidthLimit::Hz(*hz))
}

/// `PAVA?` parameter for a measurement (manual table "Measurements", all
/// MAUI oscilloscopes). Rise and fall time are 10–90 %; overshoot and duty
/// cycle are returned in percent as the instrument reports them.
fn measurement_cmd(m: Measurement) -> &'static str {
    match m {
        Measurement::Frequency => "FREQ",
        Measurement::Period => "PER",
        Measurement::PeakToPeak => "PKPK",
        Measurement::Amplitude => "AMPL",
        Measurement::Maximum => "MAX",
        Measurement::Minimum => "MIN",
        Measurement::Top => "TOP",
        Measurement::Base => "BASE",
        Measurement::Mean => "MEAN",
        Measurement::Rms => "RMS",
        Measurement::RiseTime => "RISE",
        Measurement::FallTime => "FALL",
        Measurement::PositiveWidth => "WID",
        Measurement::NegativeWidth => "WIDN",
        Measurement::PositiveDutyCycle => "DUTY",
        Measurement::Overshoot => "OVSP",
        Measurement::Undershoot => "OVSN",
    }
}

/// `PAVA?` answer `<parameter>,<value>,<state>` → value. States `IV`
/// (invalid, insufficient data) and `NP` (no pulse) give NaN, as does a
/// value that is not a number (`UNDEF`).
fn parse_pava(answer: &str) -> Option<f64> {
    let fields: Vec<&str> = answer.split(',').map(str::trim).collect();
    let [_, value, state] = fields[..] else {
        return None;
    };
    if matches!(state, "IV" | "NP") {
        return Some(f64::NAN);
    }
    // The value may carry a unit, attached (`3.6E-9S`) or not (`0.15 V`).
    Some(
        value
            .split_whitespace()
            .next()
            .and_then(parse_num)
            .unwrap_or(f64::NAN),
    )
}

/// The fields of a WAVEDESC block this driver needs. Offsets from the
/// manual's WAVEDESC1 table (template LECROY_2_4); the block is 346 bytes.
#[derive(Debug, Clone, PartialEq)]
pub(crate) struct WaveDesc {
    /// `COMM_ORDER` 1: least significant byte first.
    pub little_endian: bool,
    /// `COMM_TYPE` 1: 16-bit samples, 0: 8-bit samples.
    pub word: bool,
    /// Byte offset of `DATA_ARRAY_1` in a `WF? ALL` block.
    pub data_offset: usize,
    /// `WAVE_ARRAY_1`: length of `DATA_ARRAY_1` in bytes.
    pub data_len: usize,
    /// `WAVE_ARRAY_COUNT`: samples per data array.
    pub count: usize,
    pub first_valid: usize,
    pub last_valid: usize,
    /// `NOM_SUBARRAY_COUNT`: segments of a sequence acquisition, else 1.
    pub segments: u32,
    /// `SUBARRAY_COUNT`: segments actually acquired (0..=`segments`).
    pub acquired_segments: u32,
    /// Byte offset and length of the `TRIGTIME` array in a `WF? ALL`
    /// block: `{double TRIGGER_TIME; double TRIGGER_OFFSET}` per segment
    /// (l.7633).
    pub trigtime_offset: usize,
    pub trigtime_len: usize,
    /// `RIS_SWEEPS`: interleaved acquisitions of a RIS waveform, else 1.
    pub ris_sweeps: u32,
    pub vertical_gain: f64,
    pub vertical_offset: f64,
    pub horiz_interval: f64,
    /// Seconds from the trigger to the first sample.
    pub horiz_offset: f64,
    /// `VERTUNIT`, e.g. `V`, `dBm` (l.7787).
    pub vert_unit: String,
    /// `HORUNIT`, `S` for time, `Hz` for spectra (l.7788).
    pub hor_unit: String,
}

impl WaveDesc {
    /// Bytes up to and including `RIS_SWEEPS`, the last field read.
    const MIN_LEN: usize = 324;

    /// Parse a WAVEDESC block (the start of a `WF?` block).
    ///
    /// `COMM_ORDER` (offset 34) tells the byte order of everything else and
    /// is itself a 16-bit value: `00 00` is 0 (high byte first) in either
    /// order, `01 00` is 1 (low byte first) read low byte first.
    pub(crate) fn parse(b: &[u8]) -> Result<Self> {
        let err =
            |msg: String| Error::Transport(lxi_transport::Error::Parse(format!("WAVEDESC: {msg}")));
        if b.len() < Self::MIN_LEN {
            return Err(err(format!(
                "{} bytes, need at least {}",
                b.len(),
                Self::MIN_LEN
            )));
        }
        if !b.starts_with(b"WAVEDESC") {
            return Err(err(format!(
                "starts with {:?}, not WAVEDESC",
                String::from_utf8_lossy(&b[..8])
            )));
        }
        let little_endian = match [b[34], b[35]] {
            [0, 0] => false,
            [1, 0] => true,
            other => return Err(err(format!("COMM_ORDER bytes {other:?}"))),
        };
        let bytes = |o: usize, n: usize| -> Vec<u8> {
            let mut v = b[o..o + n].to_vec();
            if !little_endian {
                v.reverse();
            }
            v
        };
        let short = |o: usize| i16::from_le_bytes(bytes(o, 2).try_into().unwrap());
        let long = |o: usize| i32::from_le_bytes(bytes(o, 4).try_into().unwrap());
        let float = |o: usize| f32::from_le_bytes(bytes(o, 4).try_into().unwrap()) as f64;
        let double = |o: usize| f64::from_le_bytes(bytes(o, 8).try_into().unwrap());
        let len = |o: usize, name: &str| -> Result<usize> {
            usize::try_from(long(o)).map_err(|_| err(format!("negative {name}")))
        };

        let word = match short(32) {
            0 => false,
            1 => true,
            other => return Err(err(format!("COMM_TYPE {other}"))),
        };
        // Blocks follow in this order; absent ones have length 0.
        let trigtime_offset =
            len(36, "WAVE_DESC_LENGTH")? + len(40, "USER_TEXT_LENGTH")? + len(44, "RES_DESC1")?;
        let trigtime_len = len(48, "TRIG_TIME_ARRAY")?;
        let data_offset =
            trigtime_offset + trigtime_len + len(52, "RIS_TIME_ARRAY")? + len(56, "RES_ARRAY_1")?;
        // Fixed-size strings, NUL-padded.
        let string = |o: usize| {
            let raw = &b[o..o + 48];
            let end = raw.iter().position(|&c| c == 0).unwrap_or(raw.len());
            String::from_utf8_lossy(&raw[..end]).trim().to_string()
        };
        Ok(Self {
            little_endian,
            word,
            data_offset,
            data_len: len(60, "WAVE_ARRAY_1")?,
            count: len(116, "WAVE_ARRAY_COUNT")?,
            first_valid: len(124, "FIRST_VALID")?,
            last_valid: len(128, "LAST_VALID")?,
            segments: short(174).max(1) as u32,
            acquired_segments: long(144).max(0) as u32,
            trigtime_offset,
            trigtime_len,
            ris_sweeps: short(322).max(1) as u32,
            vertical_gain: float(156),
            vertical_offset: float(160),
            horiz_interval: float(176),
            horiz_offset: double(180),
            vert_unit: string(196),
            hor_unit: string(244),
        })
    }

    /// `TRIGGER_OFFSET` of entry `i` of the `TRIGTIME` array in `block`:
    /// seconds from that segment's trigger to its first sample.
    fn trigger_offset(&self, block: &[u8], i: usize) -> Option<f64> {
        if (i + 1) * 16 > self.trigtime_len {
            return None;
        }
        let o = self.trigtime_offset + i * 16 + 8;
        let raw: [u8; 8] = block.get(o..o + 8)?.try_into().ok()?;
        Some(if self.little_endian {
            f64::from_le_bytes(raw)
        } else {
            f64::from_be_bytes(raw)
        })
    }

    /// Bytes per sample.
    fn sample_size(&self) -> usize {
        if self.word { 2 } else { 1 }
    }

    /// Raw `DATA_ARRAY_1` samples → physical values.
    fn scale(&self, data: &[u8]) -> Vec<f64> {
        let (g, o) = (self.vertical_gain, self.vertical_offset);
        if self.word {
            data.as_chunks::<2>()
                .0
                .iter()
                .map(|c| {
                    let raw = if self.little_endian {
                        i16::from_le_bytes([c[0], c[1]])
                    } else {
                        i16::from_be_bytes([c[0], c[1]])
                    };
                    g * raw as f64 - o
                })
                .collect()
        } else {
            data.iter().map(|&b| g * (b as i8) as f64 - o).collect()
        }
    }
}

/// Waveform from a complete `WF? ALL` block.
fn waveform_from_block(source: Source, block: &[u8]) -> Result<(Waveform, WaveDesc)> {
    let desc = WaveDesc::parse(block)?;
    let parse = |msg: String| Error::Transport(lxi_transport::Error::Parse(msg));
    if desc.data_len != desc.count * desc.sample_size() {
        return Err(parse(format!(
            "WAVE_ARRAY_1 is {} bytes, WAVE_ARRAY_COUNT {} samples of {} bytes",
            desc.data_len,
            desc.count,
            desc.sample_size()
        )));
    }
    let data = block
        .get(desc.data_offset..desc.data_offset + desc.data_len)
        .ok_or_else(|| {
            parse(format!(
                "WF? block has {} bytes, descriptor announces data at {}..{}",
                block.len(),
                desc.data_offset,
                desc.data_offset + desc.data_len
            ))
        })?;
    let mut values = desc.scale(data);
    let mut t0 = desc.horiz_offset;
    // Normally FIRST_VALID = 0 and LAST_VALID = count - 1; aborted sequence
    // and roll mode acquisitions are padded.
    if desc.first_valid <= desc.last_valid && desc.last_valid < values.len() {
        values.truncate(desc.last_valid + 1);
        values.drain(..desc.first_valid);
        t0 += desc.first_valid as f64 * desc.horiz_interval;
    }
    Ok((
        Waveform {
            source,
            t0,
            dt: desc.horiz_interval,
            values,
        },
        desc,
    ))
}

#[async_trait]
impl<T: ScpiTransport> Oscilloscope for LeCroy<T> {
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

    /// `TRMD AUTO` or `TRMD NORM`: the last sweep seen or set, `AUTO` (the
    /// factory default) if none is known.
    async fn run(&mut self) -> Result<()> {
        self.session().await?;
        self.single_armed = false;
        let sweep = match self.sweep {
            Some(s) => s,
            None => {
                self.trigger_mode().await?;
                self.sweep.unwrap_or(TriggerSweep::Auto)
            }
        };
        let mode = if sweep == TriggerSweep::Auto {
            "AUTO"
        } else {
            "NORM"
        };
        self.w(&format!("TRMD {mode}")).await
    }

    async fn stop(&mut self) -> Result<()> {
        self.session().await?;
        self.single_armed = false;
        // Remember the sweep for run().
        self.trigger_mode().await?;
        self.w("STOP").await
    }

    /// `STOP`, `INR?` (clears the new-signal bit), `TRMD SINGLE`: the
    /// manual's procedure for synchronising on status registers.
    async fn single(&mut self) -> Result<()> {
        self.session().await?;
        self.trigger_mode().await?;
        self.w("STOP").await?;
        self.register("INR?").await?;
        self.w("TRMD SINGLE").await?;
        self.single_armed = true;
        Ok(())
    }

    /// `TRMD?`: `STOP` is stopped, anything else (`AUTO`, `NORM`, `SINGLE`)
    /// running.
    async fn run_state(&mut self) -> Result<RunState> {
        self.session().await?;
        let mode = self.trigger_mode().await?;
        Ok(if mode == "STOP" {
            RunState::Stopped
        } else {
            RunState::Running
        })
    }

    /// `FRTR`. No effect while stopped.
    async fn force_trigger(&mut self) -> Result<()> {
        self.session().await?;
        self.w("FRTR").await
    }

    /// After [`single`](Oscilloscope::single): poll `INR?` for bit 0 (new
    /// signal acquired). Otherwise poll `TRMD?` until `STOP`.
    async fn wait_for_acquisition(&mut self, timeout: Duration) -> Result<()> {
        self.session().await?;
        if self.single_armed {
            self.poll_new_signal(timeout).await?;
            self.single_armed = false;
            return Ok(());
        }
        let deadline = tokio::time::Instant::now() + timeout;
        loop {
            if self.run_state().await? == RunState::Stopped {
                return Ok(());
            }
            if tokio::time::Instant::now() >= deadline {
                return Err(Error::AcquisitionTimeout(timeout));
            }
            tokio::time::sleep(POLL).await;
        }
    }

    // ---- Vertical -------------------------------------------------------

    /// `enabled` is the trace display (`TRA`). `probe_attenuation` must be
    /// one of the factors `ATTN` accepts (1, 2, 5, 10, 20, 25, 50, 100, 200,
    /// 500, 1000, 10000).
    async fn configure_channel(&mut self, ch: u8, c: &ChannelConfig) -> Result<()> {
        self.info.reject_current_sense(c)?;
        self.info.check_channel(ch)?;
        let family = self.info.family;
        // Validate everything before sending anything.
        if let Some(a) = c.probe_attenuation.filter(|a| !ATTENUATIONS.contains(a)) {
            return Err(Error::InvalidArgument(format!(
                "probe attenuation {a}: ATTN accepts {ATTENUATIONS:?}"
            )));
        }
        let bandwidth = c.bandwidth.map(|b| bandwidth_cmd(family, b)).transpose()?;
        if let (Some(cc), Some(ci)) = (c.coupling, c.impedance) {
            coupling_cmd(family, cc, ci)?;
        }
        if c.coupling.is_none() && c.impedance == Some(Impedance::OneMegohm) {
            coupling_cmd(family, Coupling::Dc, Impedance::OneMegohm)?;
        }

        self.session().await?;
        // Coupling and termination are one setting (CPL); fill in the half
        // that was not given from the instrument.
        let coupling = if c.coupling.is_some() || c.impedance.is_some() {
            let (cc, ci) = match (c.coupling, c.impedance) {
                (Some(cc), Some(ci)) => (cc, ci),
                _ => {
                    let s = self.q(&format!("C{ch}:CPL?")).await?;
                    let (cur_c, cur_i) = parse_coupling(&s).ok_or_else(|| parse_err("CPL?", &s))?;
                    let default_i = if family == Family::LabMaster {
                        Impedance::FiftyOhm
                    } else {
                        Impedance::OneMegohm
                    };
                    (
                        c.coupling.unwrap_or(cur_c),
                        c.impedance.or(cur_i).unwrap_or(default_i),
                    )
                }
            };
            Some(coupling_cmd(family, cc, ci)?)
        } else {
            None
        };

        if let Some(on) = c.enabled {
            self.w(&format!("C{ch}:TRA {}", on_off(on))).await?;
        }
        // Attenuation first: VDIV and OFST are given at the probe tip.
        if let Some(a) = c.probe_attenuation {
            self.w(&format!("C{ch}:ATTN {a}")).await?;
        }
        if let Some(cmd) = coupling {
            self.w(&format!("C{ch}:CPL {cmd}")).await?;
        }
        if let Some(s) = c.scale {
            self.w(&format!("C{ch}:VDIV {s}")).await?;
        }
        if let Some(o) = c.offset {
            self.w(&format!("C{ch}:OFST {o}")).await?;
        }
        if let Some(b) = bandwidth {
            self.w(&format!("BWL C{ch},{b}")).await?;
        }
        self.check().await
    }

    async fn channel(&mut self, ch: u8) -> Result<ChannelConfig> {
        self.info.check_channel(ch)?;
        self.session().await?;
        let tra = self.q(&format!("C{ch}:TRA?")).await?;
        let enabled = match tra.as_str() {
            "ON" => true,
            "OFF" => false,
            _ => return Err(parse_err("TRA?", &tra)),
        };
        let scale = self.f(&format!("C{ch}:VDIV?")).await?;
        let offset = self.f(&format!("C{ch}:OFST?")).await?;
        let cpl = self.q(&format!("C{ch}:CPL?")).await?;
        let (coupling, impedance) = parse_coupling(&cpl).ok_or_else(|| parse_err("CPL?", &cpl))?;
        let bwl = self.q("BWL?").await?;
        let bandwidth = parse_bandwidth(&bwl, ch).ok_or_else(|| parse_err("BWL?", &bwl))?;
        let probe = self.f(&format!("C{ch}:ATTN?")).await?;
        Ok(ChannelConfig {
            enabled: Some(enabled),
            scale: Some(scale),
            offset: Some(offset),
            coupling: Some(coupling),
            impedance,
            bandwidth: Some(bandwidth),
            probe_attenuation: Some(probe),
            current_sense: None,
        })
    }

    // ---- Horizontal and acquisition --------------------------------------

    /// `TDIV`, `TRDL` = `-delay` (see the module docs). The instrument
    /// clamps the delay to −10 000 … +10 divisions.
    async fn configure_timebase(&mut self, c: &TimebaseConfig) -> Result<()> {
        self.session().await?;
        if let Some(s) = c.scale {
            self.w(&format!("TDIV {s}")).await?;
        }
        if let Some(delay) = c.delay {
            // `+ 0.0` turns -0 into 0.
            self.w(&format!("TRDL {}", -delay + 0.0)).await?;
        }
        self.check().await
    }

    async fn timebase(&mut self) -> Result<TimebaseConfig> {
        self.session().await?;
        let scale = self.f("TDIV?").await?;
        let trdl = self.f("TRDL?").await?;
        Ok(TimebaseConfig {
            scale: Some(scale),
            delay: Some(-trdl + 0.0),
        })
    }

    /// Only `record_length` (`MSIZ`, the maximum memory length; the
    /// instrument picks the closest valid size). The manual has no 488.2
    /// command for the acquisition mode (averaging and ERes are channel
    /// pre-processing or math on MAUI) and does not document the CVARs.
    async fn configure_acquisition(&mut self, c: &AcquisitionConfig) -> Result<()> {
        if c.mode.is_some() {
            return Err(self
                .info
                .unsupported("acquisition mode (no documented command)"));
        }
        self.session().await?;
        if let Some(n) = c.record_length {
            self.w(&format!("MSIZ {n}")).await?;
        }
        self.check().await
    }

    /// `record_length` from `MSIZ?`; `mode` is not reported (see
    /// [`configure_acquisition`](Oscilloscope::configure_acquisition)).
    async fn acquisition(&mut self) -> Result<AcquisitionConfig> {
        self.session().await?;
        let n = self.f("MSIZ?").await?;
        Ok(AcquisitionConfig {
            mode: None,
            record_length: Some(n.round() as u64),
        })
    }

    /// `1 / app.Acquisition.Horizontal.TimePerPoint` through `VBS?`.
    async fn sample_rate(&mut self) -> Result<f64> {
        self.session().await?;
        let cmd = "VBS? 'return=app.Acquisition.Horizontal.TimePerPoint'";
        let dt = self.f(cmd).await?;
        if dt <= 0.0 {
            return Err(parse_err(cmd, &dt.to_string()));
        }
        Ok(1.0 / dt)
    }

    // ---- Trigger --------------------------------------------------------

    /// Edge: `TRSE EDGE,SR,<src>`, `<src>:TRSL`, `<src>:TRLV`,
    /// `<src>:TRCP`. Slopes are POS/NEG only (no "either"); trigger coupling
    /// is AC, DC, HFREJ or LFREJ (no noise reject). The line source has no
    /// level and no coupling. The manual lists `TRSL` sources as C1..C4 only,
    /// so a slope on C5..C8 of an 8-channel scope may be rejected. The
    /// holdoff (`HT`/`HV`) is left as it is.
    ///
    /// Pulse width: `TRSE GLIT,SR,<src>,HT,PS,HV,<t>` (less than) or
    /// `…,HT,P2,HV,<min>,HV2,<max>` (within), then `<src>:TRSL` (polarity
    /// POS/NEG) and `<src>:TRLV` (l.9644, l.9688). Greater than, outside a
    /// range and either polarity are refused: the glitch trigger has none of
    /// them (HDO4000A OM l.2159). Not on the line source.
    ///
    /// Runt, timeout, window and slew rate are unsupported, see the module
    /// docs.
    async fn set_trigger(&mut self, trigger: &Trigger) -> Result<()> {
        let e = match trigger {
            Trigger::Edge(e) => e,
            Trigger::PulseWidth(p) => return self.set_pulse_width(p).await,
            _ => return Err(self.info.unsupported("this trigger type")),
        };
        let src = self.trigger_source(e.source)?;
        let slope = match e.slope {
            Slope::Rising => "POS",
            Slope::Falling => "NEG",
            Slope::Either => {
                return Err(Error::InvalidArgument(
                    "TRSL offers POS and NEG only, no either-edge slope".into(),
                ));
            }
        };
        let coupling = match e.coupling {
            None => None,
            Some(_) if e.source == TriggerSource::Line => {
                return Err(Error::InvalidArgument(
                    "the line trigger has no coupling setting".into(),
                ));
            }
            Some(TriggerCoupling::Dc) => Some("DC"),
            Some(TriggerCoupling::Ac) => Some("AC"),
            Some(TriggerCoupling::HfReject) => Some("HFREJ"),
            Some(TriggerCoupling::LfReject) => Some("LFREJ"),
            Some(TriggerCoupling::NoiseReject) => {
                return Err(Error::InvalidArgument(
                    "TRCP offers AC, DC, HFREJ, LFREJ; no noise reject".into(),
                ));
            }
        };

        self.session().await?;
        self.w(&format!("TRSE EDGE,SR,{src}")).await?;
        self.w(&format!("{src}:TRSL {slope}")).await?;
        if e.source != TriggerSource::Line {
            self.w(&format!("{src}:TRLV {}", e.level)).await?;
        }
        if let Some(c) = coupling {
            self.w(&format!("{src}:TRCP {c}")).await?;
        }
        self.check().await
    }

    /// Edge and glitch (pulse width) triggers. Level 0 and coupling `None`
    /// for the line source.
    async fn trigger(&mut self) -> Result<Trigger> {
        self.session().await?;
        // TRSE? → EDGE,SR,C1,HT,OFF or GLIT,SR,C1,HT,P2,HV,1E-9,HV2,2E-9
        let (trse, fields) = self.trse().await?;
        let fields: Vec<&str> = fields.iter().map(String::as_str).collect();
        let kind = fields.first().copied().unwrap_or_default();
        if kind != "EDGE" && kind != "GLIT" {
            return Err(self
                .info
                .unsupported("reading trigger types other than edge and glitch"));
        }
        let src = pair_value(&fields[1..], "SR")
            .map(str::to_string)
            .ok_or_else(|| parse_err("TRSE?", &trse))?;
        let source = match src.as_str() {
            "LINE" => TriggerSource::Line,
            "EX" | "EX5" | "EX10" | "ETM10" => TriggerSource::External,
            s if s.starts_with('C') => {
                TriggerSource::Channel(s[1..].parse().map_err(|_| parse_err("TRSE?", &trse))?)
            }
            _ => {
                return Err(self
                    .info
                    .unsupported("reading trigger sources other than C<n>/EX/LINE"));
            }
        };
        let slope = self.q(&format!("{src}:TRSL?")).await?;
        let slope = match slope.as_str() {
            "POS" => Slope::Rising,
            "NEG" => Slope::Falling,
            _ => return Err(parse_err("TRSL?", &slope)),
        };
        if kind == "GLIT" {
            let width =
                parse_glitch_width(&fields[1..]).ok_or_else(|| parse_err("TRSE?", &trse))?;
            let level = if source == TriggerSource::Line {
                0.0
            } else {
                self.f(&format!("{src}:TRLV?")).await?
            };
            return Ok(Trigger::PulseWidth(PulseWidthTrigger {
                source,
                level,
                polarity: if slope == Slope::Rising {
                    Polarity::Positive
                } else {
                    Polarity::Negative
                },
                width,
            }));
        }
        if source == TriggerSource::Line {
            return Ok(Trigger::Edge(EdgeTrigger {
                source,
                level: 0.0,
                slope,
                coupling: None,
            }));
        }
        let level = self.f(&format!("{src}:TRLV?")).await?;
        let c = self.q(&format!("{src}:TRCP?")).await?;
        let coupling = match c.as_str() {
            "DC" => TriggerCoupling::Dc,
            "AC" => TriggerCoupling::Ac,
            "HFREJ" => TriggerCoupling::HfReject,
            "LFREJ" => TriggerCoupling::LfReject,
            _ => return Err(parse_err("TRCP?", &c)),
        };
        Ok(Trigger::Edge(EdgeTrigger {
            source,
            level,
            slope,
            coupling: Some(coupling),
        }))
    }

    /// `TRMD AUTO`/`TRMD NORM` while acquiring continuously. While stopped
    /// or armed for a single acquisition the sweep is only remembered for
    /// the next [`run`](Oscilloscope::run): sending it would start
    /// acquiring.
    async fn set_trigger_sweep(&mut self, sweep: TriggerSweep) -> Result<()> {
        self.session().await?;
        let mode = self.trigger_mode().await?;
        self.sweep = Some(sweep);
        if mode == "AUTO" || mode == "NORM" {
            let m = if sweep == TriggerSweep::Auto {
                "AUTO"
            } else {
                "NORM"
            };
            self.w(&format!("TRMD {m}")).await?;
        }
        Ok(())
    }

    /// From `TRMD?` while acquiring continuously. While stopped or in single
    /// mode the instrument has no sweep setting: the last one seen or set in
    /// this session, else `Auto`, the factory default.
    async fn trigger_sweep(&mut self) -> Result<TriggerSweep> {
        self.session().await?;
        self.trigger_mode().await?;
        Ok(self.sweep.unwrap_or(TriggerSweep::Auto))
    }

    /// Holdoff by time on the edge trigger: `TRSE EDGE,SR,<src>,HT,TI,HV,<t>`,
    /// off with `HT,OFF` (l.9688; "Holdoff … for Edge and Pattern triggers",
    /// HDO4000A OM l.2501). Reads `TRSE?` first for the source; fails with
    /// [`Error::InvalidArgument`] if the trigger is not an edge trigger, or
    /// for more than 20 s. The counter start (acquisition start or last
    /// trigger) has no 488.2 parameter and is left as it is.
    async fn set_trigger_holdoff(&mut self, holdoff: Option<f64>) -> Result<()> {
        if let Some(t) = holdoff.filter(|t| !(*t > 0.0 && *t <= MAX_HOLDOFF)) {
            return Err(Error::InvalidArgument(format!(
                "holdoff {t} s: must be > 0 and at most {MAX_HOLDOFF} s"
            )));
        }
        self.session().await?;
        let (trse, fields) = self.trse().await?;
        let fields: Vec<&str> = fields.iter().map(String::as_str).collect();
        if fields.first() != Some(&"EDGE") {
            return match holdoff {
                None => Ok(()),
                Some(_) => Err(Error::InvalidArgument(format!(
                    "holdoff is only available on the edge trigger; the trigger is {trse}"
                ))),
            };
        }
        let src = pair_value(&fields[1..], "SR").ok_or_else(|| parse_err("TRSE?", &trse))?;
        let ht = match holdoff {
            Some(t) => format!("HT,TI,HV,{t}"),
            None => "HT,OFF".into(),
        };
        self.w(&format!("TRSE EDGE,SR,{src},{ht}")).await?;
        self.check().await
    }

    /// `HV` of `TRSE?` when the edge trigger holds off by time (`HT,TI`);
    /// `None` for `HT,OFF` and for other trigger types, which have no
    /// holdoff. Holdoff by events (`HT,EV`) is unsupported.
    async fn trigger_holdoff(&mut self) -> Result<Option<f64>> {
        self.session().await?;
        let (trse, fields) = self.trse().await?;
        let fields: Vec<&str> = fields.iter().map(String::as_str).collect();
        if fields.first() != Some(&"EDGE") {
            return Ok(None);
        }
        match pair_value(&fields[1..], "HT") {
            None | Some("OFF") => Ok(None),
            Some("TI") => pair_value(&fields[1..], "HV")
                .and_then(parse_seconds)
                .map(Some)
                .ok_or_else(|| parse_err("TRSE?", &trse)),
            Some("EV") => Err(self.info.unsupported("holdoff by events")),
            Some(_) => Err(parse_err("TRSE?", &trse)),
        }
    }

    // ---- Math -----------------------------------------------------------

    /// `F<n>:DEF EQN,'<a><op><b>'` (`+ - * /`, l.11811–11861) or
    /// `F<n>:DEF EQN,'FFT(<src>)'[,TYPE,…][,WINDOW,…]` (l.11812), then
    /// `F<n>:TRA ON`; `None` sends `F<n>:TRA OFF`. Sources are `C<n>`, `F1`..`F4`
    /// and `M1`..`M4`. FFT: [`SpectrumUnit::Dbm`] selects the power
    /// spectrum, [`SpectrumUnit::Linear`] the magnitude (peak volts,
    /// converted to RMS by [`read_spectrum`](Oscilloscope::read_spectrum));
    /// dBV and the plain Blackman window do not exist. `center`/`span` are
    /// refused: the FFT has no such setting.
    async fn set_math(&mut self, math: u8, function: Option<&MathFunction>) -> Result<()> {
        let trace = self.math_trace(math)?;
        let definition = function
            .map(|f| self.math_definition(math, f))
            .transpose()?;
        self.session().await?;
        if let Some(d) = definition {
            self.w(&format!("{trace}:DEF {d}")).await?;
        }
        self.w(&format!("{trace}:TRA {}", on_off(function.is_some())))
            .await?;
        self.check().await
    }

    /// `F<n>:TRA?` (`OFF` → `None`), then `F<n>:DEF?`. Unsupported for
    /// equations other than the ones [`set_math`](Oscilloscope::set_math)
    /// sends.
    async fn math(&mut self, math: u8) -> Result<Option<MathFunction>> {
        let trace = self.math_trace(math)?;
        self.session().await?;
        let tra = self.q(&format!("{trace}:TRA?")).await?;
        match tra.as_str() {
            "OFF" => return Ok(None),
            "ON" => {}
            _ => return Err(parse_err("TRA?", &tra)),
        }
        let def = self.q(&format!("{trace}:DEF?")).await?;
        parse_math(&def).map(Some).ok_or_else(|| {
            self.info
                .unsupported("reading math equations other than + - * / FFT")
        })
    }

    /// `F<n>:WF? ALL` like [`read_waveform`](Oscilloscope::read_waveform):
    /// `f0` = `HORIZ_OFFSET`, `df` = `HORIZ_INTERVAL`. Fails unless
    /// `HORUNIT` is Hz. `VERTUNIT` gives the unit: `dBm` (power spectrum)
    /// stays dBm, `V` (magnitude, "the peak value of a sine", HDO4000A OM
    /// l.3824) becomes V RMS (÷ √2).
    async fn read_spectrum(&mut self, math: u8) -> Result<Spectrum> {
        let trace = self.math_trace(math)?;
        self.session().await?;
        self.w("WFSU SP,0,NP,0,FP,0,SN,0").await?;
        let block = self.t.query_block(&format!("{trace}:WF? ALL")).await?;
        let (wf, desc) = waveform_from_block(Source::Math(math), &block)?;
        if !desc.hor_unit.eq_ignore_ascii_case("Hz") {
            return Err(Error::InvalidArgument(format!(
                "{trace} is not a spectrum (horizontal unit '{}')",
                desc.hor_unit
            )));
        }
        let (unit, values) = match desc.vert_unit.to_ascii_uppercase().as_str() {
            "DBM" => (SpectrumUnit::Dbm, wf.values),
            "DBV" => (SpectrumUnit::Dbv, wf.values),
            "V" => (
                SpectrumUnit::Linear,
                wf.values
                    .iter()
                    .map(|v| v / std::f64::consts::SQRT_2)
                    .collect(),
            ),
            other => {
                return Err(Error::InvalidArgument(format!(
                    "{trace}: spectrum in '{other}'; set the FFT to SpectrumUnit::Dbm or Linear"
                )));
            }
        };
        Ok(Spectrum {
            source: Source::Math(math),
            f0: wf.t0,
            df: wf.dt,
            unit,
            values,
        })
    }

    // ---- Data -----------------------------------------------------------

    /// `WFSU SP,0,NP,0,FP,0,SN,0` (whole record), then `<trace>:WF? ALL`:
    /// one block with descriptor and 16-bit samples. Only `DATA_ARRAY_1` is
    /// returned (for peak-detect/extrema waveforms the second array is
    /// dropped). Sequence-mode and RIS waveforms are not supported: their
    /// samples do not lie on one `t0 + i * dt` axis.
    async fn read_waveform(&mut self, source: Source) -> Result<Waveform> {
        let trace = self.trace(source)?;
        self.session().await?;
        self.w("WFSU SP,0,NP,0,FP,0,SN,0").await?;
        let block = self.t.query_block(&format!("{trace}:WF? ALL")).await?;
        let (wf, desc) = waveform_from_block(source, &block)?;
        if desc.segments > 1 {
            return Err(self.info.unsupported("sequence-mode waveforms"));
        }
        if desc.ris_sweeps > 1 {
            return Err(self.info.unsupported("RIS waveforms"));
        }
        Ok(wf)
    }

    /// `<trace>:PAVA? <parameter>`, a standard parameter computed on the
    /// last acquisition; no measurement slot is used. NaN when the state is
    /// `IV` (insufficient data) or `NP` (no pulse). In AUTO/NORM mode the
    /// value may come from the acquisition before a settings change; use
    /// [`single`](Oscilloscope::single) for a defined result.
    async fn measure(&mut self, source: Source, measurement: Measurement) -> Result<f64> {
        let trace = self.trace(source)?;
        self.session().await?;
        let cmd = format!("{trace}:PAVA? {}", measurement_cmd(measurement));
        let answer = self.q(&cmd).await?;
        parse_pava(&answer).ok_or_else(|| parse_err(&cmd, &answer))
    }

    /// `HCSU DEV,<format>,DEST,REMOTE`, then `SCDP`: the image file is sent
    /// to the controller as the response.
    async fn screenshot(&mut self, format: ImageFormat) -> Result<Vec<u8>> {
        let dev = match format {
            ImageFormat::Png => "PNG",
            ImageFormat::Bmp => "BMP",
            ImageFormat::Jpeg => "JPEG",
        };
        self.session().await?;
        self.w(&format!("HCSU DEV,{dev},DEST,REMOTE")).await?;
        let raw = self.t.query_bytes("SCDP").await?;
        // Raw file bytes; accept an IEEE 488.2 block as well.
        if raw.first() == Some(&b'#') {
            return Ok(lxi_transport::parse_block(&raw)?.to_vec());
        }
        Ok(raw)
    }

    // ---- Segmented memory -----------------------------------------------

    /// `SEQ ON,<n>` (sequence mode; the instrument keeps or adapts the
    /// segment size) or `SEQ OFF` (l.9284). Turning it on turns RIS off.
    async fn configure_segments(&mut self, segments: Option<u32>) -> Result<()> {
        if segments == Some(0) {
            return Err(Error::InvalidArgument("0 segments".into()));
        }
        self.session().await?;
        match segments {
            Some(n) => self.w(&format!("SEQ ON,{n}")).await?,
            None => self.w("SEQ OFF").await?,
        }
        self.check().await
    }

    /// `SEQ?` → `ON,<segments>,<max size>`.
    async fn segments(&mut self) -> Result<Option<u32>> {
        self.session().await?;
        let seq = self.q("SEQ?").await?;
        let fields: Vec<&str> = seq.split(',').map(str::trim).collect();
        match fields[..] {
            ["OFF", ..] => Ok(None),
            ["ON", n, ..] => parse_num(n)
                .filter(|n| *n >= 1.0)
                .map(|n| Some(n as u32))
                .ok_or_else(|| parse_err("SEQ?", &seq)),
            _ => Err(parse_err("SEQ?", &seq)),
        }
    }

    /// `WFSU SP,0,NP,0,FP,0,SN,<index>`, then `<trace>:WF? ALL`. Segment
    /// numbers are the instrument's: `SN` 1 is the first segment (l.14093),
    /// and sequence segments are stored in acquisition order, so `index`
    /// is sent unchanged. `t0` is that segment's `TRIGGER_OFFSET` from the
    /// `TRIGTIME` array (`x[i,n] = HORIZ_INTERVAL * i + TRIGGER_OFFSET[n]`,
    /// l.8060): entry `index - 1` if the array holds every segment, else its
    /// only entry. Fails with [`Error::InvalidArgument`] beyond the segments
    /// acquired.
    async fn read_segment(&mut self, source: Source, index: u32) -> Result<Waveform> {
        let trace = self.trace(source)?;
        if index == 0 {
            return Err(Error::InvalidArgument(
                "segments count from 1 (the first acquired)".into(),
            ));
        }
        self.session().await?;
        self.w(&format!("WFSU SP,0,NP,0,FP,0,SN,{index}")).await?;
        let block = self.t.query_block(&format!("{trace}:WF? ALL")).await?;
        let (mut wf, desc) = waveform_from_block(source, &block)?;
        let acquired = if desc.acquired_segments > 0 {
            desc.acquired_segments.min(desc.segments)
        } else {
            desc.segments
        };
        if index > acquired {
            return Err(Error::InvalidArgument(format!(
                "segment {index}: {trace} holds {acquired} segment(s)"
            )));
        }
        if desc.ris_sweeps > 1 {
            return Err(self.info.unsupported("RIS waveforms"));
        }
        let entries = desc.trigtime_len / 16;
        let entry = if entries > 1 && entries >= index as usize {
            index as usize - 1
        } else {
            0
        };
        if let Some(offset) = desc.trigger_offset(&block, entry) {
            wf.t0 += offset - desc.horiz_offset;
        }
        Ok(wf)
    }

    // ---- Setups and references ------------------------------------------

    /// `*SAV <slot>`, slot 1..=6 (l.12802; six internal setups in every
    /// family's operator's manual).
    async fn save_setup(&mut self, slot: u8) -> Result<()> {
        if !(1..=SETUP_PANELS).contains(&slot) {
            return Err(Error::InvalidArgument(format!(
                "setup slot {slot}: *SAV takes 1..={SETUP_PANELS}"
            )));
        }
        self.session().await?;
        self.w(&format!("*SAV {slot}")).await?;
        self.check().await
    }

    /// `*RCL <slot>`, slot 0..=6; 0 is the factory default (l.12688).
    async fn recall_setup(&mut self, slot: u8) -> Result<()> {
        if slot > SETUP_PANELS {
            return Err(Error::InvalidArgument(format!(
                "setup slot {slot}: *RCL takes 0 (factory default) ..={SETUP_PANELS}"
            )));
        }
        self.session().await?;
        self.w(&format!("*RCL {slot}")).await?;
        self.sweep = None;
        self.single_armed = false;
        self.check_slow().await
    }

    /// `PNSU?` (l.12633): the panel setup file (`.lss`, VBScript text), as
    /// one `#9` block that ends in the `ffffffff` CRC trailer. Returned
    /// without the trailer, i.e. as the file the instrument's "Recall
    /// Setup" loads.
    async fn setup(&mut self) -> Result<Vec<u8>> {
        self.session().await?;
        let mut data = self.t.query_block("PNSU?").await?;
        if data.ends_with(PNSU_TRAILER.as_bytes()) {
            data.truncate(data.len() - PNSU_TRAILER.len());
        }
        Ok(data)
    }

    /// `PNSU #9<len><setup>ffffffff` (l.12613), sent binary-safe; a
    /// trailing `ffffffff` is not doubled.
    async fn restore_setup(&mut self, setup: &[u8]) -> Result<()> {
        let setup = setup.strip_suffix(PNSU_TRAILER.as_bytes()).unwrap_or(setup);
        let len = setup.len() + PNSU_TRAILER.len();
        let mut msg = format!("PNSU #9{len:09}").into_bytes();
        msg.extend_from_slice(setup);
        msg.extend_from_slice(PNSU_TRAILER.as_bytes());
        self.session().await?;
        self.t.write_bytes(&msg).await?;
        self.sweep = None;
        self.single_armed = false;
        self.check_slow().await
    }

    /// `STO <trace>,M<n>` (l.13824): channels and math traces only.
    async fn save_reference(&mut self, source: Source, reference: u8) -> Result<()> {
        let memory = self.memory(reference)?;
        let trace = match source {
            Source::Channel(_) | Source::Math(_) => self.trace(source)?,
            Source::Digital(_) => return Err(self.info.unsupported("digital channels")),
            other => {
                return Err(Error::InvalidArgument(format!(
                    "STO stores channels and math traces, not {other}"
                )));
            }
        };
        self.session().await?;
        self.w(&format!("STO {trace},{memory}")).await?;
        self.check().await
    }

    /// `VBS 'app.Memory.M<n>.View = True|False'`, see the module docs.
    async fn show_reference(&mut self, reference: u8, on: bool) -> Result<()> {
        let memory = self.memory(reference)?;
        let value = if on { "True" } else { "False" };
        self.session().await?;
        self.w(&format!("VBS 'app.Memory.{memory}.View = {value}'"))
            .await?;
        self.check().await
    }

    // ---- Housekeeping ---------------------------------------------------

    /// `*RST` (factory default panel, trigger mode STOP), `*OPC?`. The
    /// session setup is sent again before the next command.
    async fn reset(&mut self) -> Result<()> {
        self.w("*RST").await?;
        self.t.query("*OPC?").await?;
        self.setup_done = false;
        self.sweep = None;
        self.single_armed = false;
        Ok(())
    }
}

/// What this driver supports on `family`.
/// The commands are common to every MAUI family (one remote control
/// manual); every family's operator's manual has the glitch/width trigger,
/// edge holdoff, math with FFT, sequence mode, six internal setups and
/// memories M1..M4. Digital channels: see the module docs.
pub(crate) fn features(family: Family) -> Features {
    let _ = family;
    Features::of(&[
        Feature::ForceTrigger,
        Feature::AcquisitionSettings,
        Feature::SampleRate,
        Feature::Measurements,
        Feature::Screenshots,
        Feature::PulseWidthTrigger,
        Feature::TriggerHoldoff,
        Feature::Math,
        Feature::Fft,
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

    fn driver(model: &str, fake: Fake) -> LeCroy<Fake> {
        let identity = Identity::parse(&format!("LECROY,{model},LCRY0001,9.6.0"));
        let info = ScopeInfo {
            family: Family::from_identity(&identity).unwrap(),
            analog_channels: crate::channels_from_model(model),
            identity,
            protocol: Protocol::Vxi11,
            resource: Resource::vxi11("192.0.2.1"),
        };
        let mut d = LeCroy::new(fake, info);
        d.setup_done = true;
        d
    }

    /// A fake whose error registers are clear.
    fn fake() -> Fake {
        Fake::new().reply("CMR?", "0").reply("EXR?", "0")
    }

    /// Synthetic WAVEDESC (346 bytes) in the given byte order.
    #[allow(clippy::too_many_arguments)]
    fn wavedesc(
        le: bool,
        word: bool,
        count: usize,
        gain: f32,
        offset: f32,
        dt: f32,
        t0: f64,
        text_len: u32,
    ) -> Vec<u8> {
        let mut d = vec![0u8; 346];
        d[..8].copy_from_slice(b"WAVEDESC");
        d[16..26].copy_from_slice(b"LECROY_2_4");
        let put = |d: &mut Vec<u8>, o: usize, mut b: Vec<u8>| {
            if !le {
                b.reverse();
            }
            d[o..o + b.len()].copy_from_slice(&b);
        };
        let size = if word { 2 } else { 1 };
        put(&mut d, 32, (word as i16).to_le_bytes().to_vec());
        put(&mut d, 34, (le as i16).to_le_bytes().to_vec());
        put(&mut d, 36, 346i32.to_le_bytes().to_vec());
        put(&mut d, 40, (text_len as i32).to_le_bytes().to_vec());
        put(&mut d, 60, ((count * size) as i32).to_le_bytes().to_vec());
        put(&mut d, 116, (count as i32).to_le_bytes().to_vec());
        put(&mut d, 124, 0i32.to_le_bytes().to_vec());
        put(&mut d, 128, (count as i32 - 1).to_le_bytes().to_vec());
        put(&mut d, 156, gain.to_le_bytes().to_vec());
        put(&mut d, 160, offset.to_le_bytes().to_vec());
        put(&mut d, 174, 1i16.to_le_bytes().to_vec());
        put(&mut d, 176, dt.to_le_bytes().to_vec());
        put(&mut d, 180, t0.to_le_bytes().to_vec());
        put(&mut d, 322, 1i16.to_le_bytes().to_vec());
        d
    }

    /// `WF? ALL` response: definite block with descriptor, user text, data.
    fn wf_all(desc: Vec<u8>, text_len: usize, data: &[u8]) -> Vec<u8> {
        let mut body = desc;
        body.extend(std::iter::repeat_n(b'x', text_len));
        body.extend_from_slice(data);
        let mut r = format!("#9{:09}", body.len()).into_bytes();
        r.extend(body);
        r.push(b'\n');
        r
    }

    #[tokio::test]
    async fn setup_is_sent_once_before_the_first_command() {
        let mut d = driver("HDO6104B", Fake::new().reply("TRMD?", "STOP"));
        d.setup_done = false;
        d.run_state().await.unwrap();
        d.run_state().await.unwrap();
        assert_eq!(
            d.t.writes(),
            [
                "CHDR OFF",
                "CFMT DEF9,WORD,BIN",
                "CORD LO",
                "*CLS",
                "TRMD?",
                "TRMD?"
            ]
        );
    }

    #[tokio::test]
    async fn configure_channel_sends_documented_commands() {
        let fake = fake().reply("C2:CPL?", "D50");
        let mut d = driver("HDO6104B", fake);
        let c = ChannelConfig::new()
            .enabled(true)
            .probe_attenuation(10.0)
            .scale(0.5)
            .offset(-1.25)
            .coupling(Coupling::Ac)
            .impedance(Impedance::OneMegohm)
            .bandwidth(BandwidthLimit::Hz(20e6));
        d.configure_channel(2, &c).await.unwrap();
        assert_eq!(
            d.t.writes(),
            [
                "C2:TRA ON",
                "C2:ATTN 10",
                "C2:CPL A1M",
                "C2:VDIV 0.5",
                "C2:OFST -1.25",
                "BWL C2,20MHZ",
                "CMR?",
                "EXR?",
            ]
        );
    }

    #[tokio::test]
    async fn coupling_alone_keeps_termination() {
        let mut d = driver("WAVERUNNER9254", fake().reply("C1:CPL?", "D50"));
        d.configure_channel(1, &ChannelConfig::new().coupling(Coupling::Dc))
            .await
            .unwrap();
        assert_eq!(d.t.writes()[..2], ["C1:CPL?", "C1:CPL D50"]);
    }

    #[tokio::test]
    async fn invalid_channel_settings_send_nothing() {
        let mut d = driver("HDO6104B", fake());
        let ac50 = ChannelConfig::new()
            .coupling(Coupling::Ac)
            .impedance(Impedance::FiftyOhm);
        assert!(matches!(
            d.configure_channel(1, &ac50).await,
            Err(Error::InvalidArgument(_))
        ));
        let attn = ChannelConfig::new().probe_attenuation(3.0);
        assert!(matches!(
            d.configure_channel(1, &attn).await,
            Err(Error::InvalidArgument(_))
        ));
        let bw = ChannelConfig::new().bandwidth(BandwidthLimit::Hz(500e6));
        assert!(matches!(
            d.configure_channel(1, &bw).await,
            Err(Error::InvalidArgument(_))
        ));
        assert!(matches!(
            d.configure_channel(5, &ChannelConfig::new()).await,
            Err(Error::InvalidArgument(_))
        ));
        assert!(d.t.writes().is_empty(), "nothing may be sent");

        let mut lab = driver("LABMASTER10ZIA", fake());
        let one_meg = ChannelConfig::new().impedance(Impedance::OneMegohm);
        assert!(matches!(
            lab.configure_channel(1, &one_meg).await,
            Err(Error::InvalidArgument(_))
        ));
        assert!(lab.t.writes().is_empty());
        lab.configure_channel(1, &ChannelConfig::new().bandwidth(BandwidthLimit::Hz(2e9)))
            .await
            .unwrap();
        assert_eq!(lab.t.writes()[0], "BWL C1,2GHZ");
    }

    #[tokio::test]
    async fn reads_channel_back() {
        let fake = Fake::new()
            .reply("C3:TRA?", "ON")
            .reply("C3:VDIV?", "5.0E-02")
            .reply("C3:OFST?", "-1.0E-01")
            .reply("C3:CPL?", "D50")
            .reply("BWL?", "C1,OFF,C2,OFF,C3,200MHZ,C4,OFF")
            .reply("C3:ATTN?", "10");
        let c = driver("WS4104HD", fake).channel(3).await.unwrap();
        assert_eq!(c.enabled, Some(true));
        assert_eq!((c.scale, c.offset), (Some(0.05), Some(-0.1)));
        assert_eq!(
            (c.coupling, c.impedance),
            (Some(Coupling::Dc), Some(Impedance::FiftyOhm))
        );
        assert_eq!(c.bandwidth, Some(BandwidthLimit::Hz(200e6)));
        assert_eq!(c.probe_attenuation, Some(10.0));
    }

    #[tokio::test]
    async fn delay_is_negative_trigger_delay() {
        // TRDL > 0 moves the trigger right of centre: the centre is before
        // the trigger, delay < 0.
        let mut d = driver("HDO6104B", fake());
        d.configure_timebase(&TimebaseConfig::new().scale(1e-6).delay(2e-6))
            .await
            .unwrap();
        assert_eq!(d.t.writes()[..2], ["TDIV 0.000001", "TRDL -0.000002"]);

        let mut d = driver("HDO6104B", fake());
        d.configure_timebase(&TimebaseConfig::new().delay(0.0))
            .await
            .unwrap();
        assert_eq!(d.t.writes()[0], "TRDL 0");

        let fake = Fake::new().reply("TDIV?", "1E-06").reply("TRDL?", "3E-06");
        let tb = driver("HDO6104B", fake).timebase().await.unwrap();
        assert_eq!((tb.scale, tb.delay), (Some(1e-6), Some(-3e-6)));
    }

    #[tokio::test]
    async fn edge_trigger_set_and_get() {
        let mut d = driver("HDO6104B", fake());
        let t = EdgeTrigger::new(TriggerSource::Channel(2), -0.25, Slope::Falling)
            .coupling(TriggerCoupling::HfReject);
        d.set_trigger(&Trigger::Edge(t)).await.unwrap();
        assert_eq!(
            d.t.writes(),
            [
                "TRSE EDGE,SR,C2",
                "C2:TRSL NEG",
                "C2:TRLV -0.25",
                "C2:TRCP HFREJ",
                "CMR?",
                "EXR?"
            ]
        );

        let fake = Fake::new()
            .reply("TRSE?", "EDGE,SR,EX,HT,OFF")
            .reply("EX:TRSL?", "POS")
            .reply("EX:TRLV?", "1.5")
            .reply("EX:TRCP?", "LFREJ");
        let Trigger::Edge(e) = driver("HDO6104B", fake).trigger().await.unwrap() else {
            panic!("not an edge trigger")
        };
        assert_eq!(e.source, TriggerSource::External);
        assert_eq!((e.level, e.slope), (1.5, Slope::Rising));
        assert_eq!(e.coupling, Some(TriggerCoupling::LfReject));
    }

    #[tokio::test]
    async fn unsupported_trigger_settings_send_nothing() {
        let mut d = driver("HDO6104B", fake());
        let either = EdgeTrigger::new(TriggerSource::Channel(1), 0.0, Slope::Either);
        assert!(matches!(
            d.set_trigger(&Trigger::Edge(either)).await,
            Err(Error::InvalidArgument(_))
        ));
        let noise = EdgeTrigger::new(TriggerSource::Channel(1), 0.0, Slope::Rising)
            .coupling(TriggerCoupling::NoiseReject);
        assert!(matches!(
            d.set_trigger(&Trigger::Edge(noise)).await,
            Err(Error::InvalidArgument(_))
        ));
        assert!(d.t.writes().is_empty());
    }

    #[tokio::test]
    async fn line_trigger_has_no_level() {
        let mut d = driver("HDO6104B", fake());
        d.set_trigger(&Trigger::Edge(EdgeTrigger::new(
            TriggerSource::Line,
            0.0,
            Slope::Rising,
        )))
        .await
        .unwrap();
        assert_eq!(
            d.t.writes(),
            ["TRSE EDGE,SR,LINE", "LINE:TRSL POS", "CMR?", "EXR?"]
        );
    }

    #[test]
    fn parses_wavedesc_in_both_byte_orders() {
        for le in [true, false] {
            let raw = wavedesc(le, true, 1000, 1.25e-4, -0.5, 1e-9, -5e-7, 0);
            let d = WaveDesc::parse(&raw).unwrap();
            assert_eq!(d.little_endian, le);
            assert!(d.word);
            assert_eq!((d.count, d.data_len, d.data_offset), (1000, 2000, 346));
            assert_eq!(
                (d.first_valid, d.last_valid, d.segments, d.ris_sweeps),
                (0, 999, 1, 1)
            );
            assert_eq!(d.vertical_gain, 1.25e-4f32 as f64);
            assert_eq!(d.vertical_offset, -0.5);
            assert_eq!(d.horiz_interval, 1e-9f32 as f64);
            assert_eq!(d.horiz_offset, -5e-7);
        }
    }

    #[test]
    fn rejects_bad_wavedesc() {
        assert!(WaveDesc::parse(&[0u8; 100]).is_err());
        let mut raw = wavedesc(true, true, 10, 1.0, 0.0, 1.0, 0.0, 0);
        raw[0] = b'X';
        assert!(WaveDesc::parse(&raw).is_err());
        let mut raw = wavedesc(true, true, 10, 1.0, 0.0, 1.0, 0.0, 0);
        raw[34] = 7;
        assert!(WaveDesc::parse(&raw).is_err());
    }

    #[test]
    fn scales_word_and_byte_data() {
        // value = gain * raw - offset
        let raw: [i16; 3] = [-1000, 0, 2000];
        for le in [true, false] {
            let data: Vec<u8> = raw
                .iter()
                .flat_map(|v| if le { v.to_le_bytes() } else { v.to_be_bytes() })
                .collect();
            let block = wf_all(wavedesc(le, true, 3, 0.001, 0.25, 2e-9, -1e-6, 5), 5, &data);
            let payload = lxi_transport::parse_block(&block).unwrap();
            let (wf, _) = waveform_from_block(Source::Channel(1), payload).unwrap();
            let expected = [-1.25, -0.25, 1.75];
            for (a, b) in wf.values.iter().zip(expected) {
                // VERTICAL_GAIN is an f32.
                assert!((a - b).abs() < 1e-6, "{a} != {b}");
            }
            assert_eq!((wf.t0, wf.dt), (-1e-6, 2e-9f32 as f64));
        }

        let data = [0x80u8, 0xFF, 0x00, 0x7F]; // -128, -1, 0, 127
        let block = wf_all(wavedesc(true, false, 4, 0.5, -1.0, 1e-9, 0.0, 0), 0, &data);
        let (wf, _) =
            waveform_from_block(Source::Math(1), lxi_transport::parse_block(&block).unwrap())
                .unwrap();
        assert_eq!(wf.values, [-63.0, 0.5, 1.0, 64.5]);
    }

    #[test]
    fn truncated_waveform_is_an_error() {
        let mut block = wavedesc(true, true, 10, 1.0, 0.0, 1.0, 0.0, 0);
        block.extend_from_slice(&[0; 8]); // 4 of 10 samples
        assert!(waveform_from_block(Source::Channel(1), &block).is_err());
    }

    #[tokio::test]
    async fn reads_waveform() {
        let data: Vec<u8> = [100i16, -100]
            .iter()
            .flat_map(|v| v.to_le_bytes())
            .collect();
        let block = wf_all(wavedesc(true, true, 2, 0.01, 0.0, 1e-9, -1e-9, 0), 0, &data);
        let mut d = driver("HDO6104B", Fake::new().reply_bytes("C2:WF? ALL", block));
        let wf = d.read_waveform(Source::Channel(2)).await.unwrap();
        assert_eq!(wf.values.len(), 2);
        assert!((wf.values[0] - 1.0).abs() < 1e-6 && (wf.values[1] + 1.0).abs() < 1e-6);
        assert_eq!(d.t.writes(), ["WFSU SP,0,NP,0,FP,0,SN,0", "C2:WF? ALL"]);
        assert!(d.read_waveform(Source::Math(5)).await.is_err());
    }

    #[tokio::test]
    async fn single_then_wait_polls_new_signal_bit() {
        let fake = Fake::new()
            .reply("TRMD?", "NORM")
            .reply_seq("INR?", ["1", "8192", "0", "8193"]);
        let mut d = driver("HDO6104B", fake);
        d.single().await.unwrap();
        d.wait_for_acquisition(Duration::from_secs(1))
            .await
            .unwrap();
        assert_eq!(
            d.t.writes(),
            [
                "TRMD?",
                "STOP",
                "INR?",
                "TRMD SINGLE",
                "INR?",
                "INR?",
                "INR?"
            ]
        );
        // The sweep seen before single() is restored by run().
        d.run().await.unwrap();
        assert_eq!(d.t.writes().last(), Some(&"TRMD NORM"));
    }

    #[tokio::test]
    async fn wait_without_single_polls_trigger_mode() {
        let fake = Fake::new().reply_seq("TRMD?", ["SINGLE", "STOP"]);
        let mut d = driver("HDO6104B", fake);
        d.wait_for_acquisition(Duration::from_secs(1))
            .await
            .unwrap();
        assert_eq!(d.t.writes(), ["TRMD?", "TRMD?"]);
    }

    #[tokio::test]
    async fn sweep_while_stopped_is_only_remembered() {
        let mut d = driver("HDO6104B", Fake::new().reply("TRMD?", "STOP"));
        d.set_trigger_sweep(TriggerSweep::Normal).await.unwrap();
        assert_eq!(d.trigger_sweep().await.unwrap(), TriggerSweep::Normal);
        assert_eq!(d.t.writes(), ["TRMD?", "TRMD?"]);
    }

    #[tokio::test]
    async fn measure_parses_value_and_state() {
        let fake = Fake::new()
            .reply("C1:PAVA? RISE", "RISE,3.6E-9,OK")
            .reply("F1:PAVA? FREQ", "FREQ,UNDEF,IV");
        let mut d = driver("HDO6104B", fake);
        assert_eq!(
            d.measure(Source::Channel(1), Measurement::RiseTime)
                .await
                .unwrap(),
            3.6e-9
        );
        assert!(
            d.measure(Source::Math(1), Measurement::Frequency)
                .await
                .unwrap()
                .is_nan()
        );
        assert_eq!(d.t.writes(), ["C1:PAVA? RISE", "F1:PAVA? FREQ"]);
        assert_eq!(parse_pava("PKPK,1.5E-1 V,AV"), Some(0.15));
    }

    #[tokio::test]
    async fn error_registers_are_reported() {
        let fake = Fake::new().reply("CMR?", "0").reply("EXR?", "22");
        let mut d = driver("HDO6104B", fake);
        match d
            .configure_timebase(&TimebaseConfig::new().scale(1e-3))
            .await
        {
            Err(Error::Transport(lxi_transport::Error::Instrument { code, message })) => {
                assert_eq!(code, 22);
                assert!(message.starts_with("environment error"), "{message}");
            }
            other => panic!("unexpected {other:?}"),
        }

        let fake = Fake::new().reply("CMR?", "1").reply("EXR?", "0");
        let mut d = driver("HDO6104B", fake);
        let e = d
            .configure_acquisition(&AcquisitionConfig::new().record_length(1_000_000))
            .await
            .unwrap_err();
        assert!(e.to_string().contains("unrecognized command"), "{e}");
        assert_eq!(d.t.writes(), ["MSIZ 1000000", "CMR?", "EXR?"]);
    }

    #[tokio::test]
    async fn acquisition_mode_is_unsupported() {
        let mut d = driver("HDO6104B", fake());
        let c = AcquisitionConfig::new().mode(crate::AcquisitionMode::Average(16));
        assert!(matches!(
            d.configure_acquisition(&c).await,
            Err(Error::Unsupported { .. })
        ));
        assert!(d.t.writes().is_empty());
    }

    #[tokio::test]
    async fn sample_rate_from_time_per_point() {
        let fake = Fake::new().reply(
            "VBS? 'return=app.Acquisition.Horizontal.TimePerPoint'",
            "2E-10",
        );
        assert_eq!(driver("HDO6104B", fake).sample_rate().await.unwrap(), 5e9);
    }

    #[tokio::test]
    async fn screenshot_reads_raw_file() {
        let png = b"\x89PNG\r\n\x1a\nrest".to_vec();
        let mut d = driver("HDO6104B", Fake::new().reply_bytes("SCDP", png.clone()));
        assert_eq!(d.screenshot(ImageFormat::Png).await.unwrap(), png);
        assert_eq!(d.t.writes(), ["HCSU DEV,PNG,DEST,REMOTE", "SCDP"]);
    }

    /// Write `v` (already in the descriptor's byte order: little-endian
    /// here) at `o`.
    fn put(d: &mut [u8], o: usize, v: &[u8]) {
        d[o..o + v.len()].copy_from_slice(v);
    }

    #[tokio::test]
    async fn pulse_width_trigger_set_and_get() {
        let mut d = driver("HDO6104B", fake());
        let t = PulseWidthTrigger::new(
            TriggerSource::Channel(1),
            0.5,
            Polarity::Negative,
            TimeCondition::LessThan(2e-8),
        );
        d.set_trigger(&Trigger::PulseWidth(t)).await.unwrap();
        let w = TimeCondition::Within {
            min: 1e-6,
            max: 2e-6,
        };
        let t = PulseWidthTrigger::new(TriggerSource::External, -1.0, Polarity::Positive, w);
        d.set_trigger(&Trigger::PulseWidth(t)).await.unwrap();
        assert_eq!(
            d.t.writes(),
            [
                "TRSE GLIT,SR,C1,HT,PS,HV,0.00000002",
                "C1:TRSL NEG",
                "C1:TRLV 0.5",
                "CMR?",
                "EXR?",
                "TRSE GLIT,SR,EX,HT,P2,HV,0.000001,HV2,0.000002",
                "EX:TRSL POS",
                "EX:TRLV -1",
                "CMR?",
                "EXR?",
            ]
        );

        let fake = Fake::new()
            .reply("TRSE?", "GLIT,SR,C2,HT,P2,HV,1E-9,HV2,2.5 NS")
            .reply("C2:TRSL?", "NEG")
            .reply("C2:TRLV?", "0.25");
        let Trigger::PulseWidth(p) = driver("HDO6104B", fake).trigger().await.unwrap() else {
            panic!("not a pulse-width trigger")
        };
        assert_eq!(p.source, TriggerSource::Channel(2));
        assert_eq!((p.level, p.polarity), (0.25, Polarity::Negative));
        let TimeCondition::Within { min, max } = p.width else {
            panic!("{:?}", p.width)
        };
        assert!((min - 1e-9).abs() < 1e-18 && (max - 2.5e-9).abs() < 1e-18);

        let fake = Fake::new()
            .reply("TRSE?", "GLIT,SR,C1,HT,PS,HV,2E-08 S")
            .reply("C1:TRSL?", "POS")
            .reply("C1:TRLV?", "0");
        let Trigger::PulseWidth(p) = driver("WS3024Z", fake).trigger().await.unwrap() else {
            panic!("not a pulse-width trigger")
        };
        assert_eq!(p.width, TimeCondition::LessThan(2e-8));

        let fake = Fake::new().reply("TRSE?", "DROP,SR,C1,HT,TI,HV,1E-6");
        assert!(matches!(
            driver("HDO6104B", fake).trigger().await,
            Err(Error::Unsupported { .. })
        ));
    }

    #[tokio::test]
    async fn unsupported_pulse_width_variants_send_nothing() {
        let mut d = driver("HDO6104B", fake());
        let pw =
            |src, pol, width| Trigger::PulseWidth(PulseWidthTrigger::new(src, 0.0, pol, width));
        let ch1 = TriggerSource::Channel(1);
        let outside = TimeCondition::Outside {
            min: 1e-9,
            max: 2e-9,
        };
        let backwards = TimeCondition::Within {
            min: 2e-9,
            max: 1e-9,
        };
        for t in [
            pw(ch1, Polarity::Positive, TimeCondition::GreaterThan(1e-6)),
            pw(ch1, Polarity::Positive, outside),
            pw(ch1, Polarity::Positive, backwards),
            pw(ch1, Polarity::Either, TimeCondition::LessThan(1e-6)),
            pw(
                TriggerSource::Line,
                Polarity::Positive,
                TimeCondition::LessThan(1e-6),
            ),
        ] {
            assert!(
                matches!(d.set_trigger(&t).await, Err(Error::InvalidArgument(_))),
                "{t:?}"
            );
        }
        for t in [
            pw(
                TriggerSource::Digital(0),
                Polarity::Positive,
                TimeCondition::LessThan(1e-6),
            ),
            Trigger::Runt(crate::RuntTrigger::new(ch1, 0.0, 1.0, Polarity::Positive)),
        ] {
            assert!(
                matches!(d.set_trigger(&t).await, Err(Error::Unsupported { .. })),
                "{t:?}"
            );
        }
        assert!(d.t.writes().is_empty());
    }

    #[tokio::test]
    async fn trigger_holdoff_on_edge_trigger() {
        let fake = fake().reply("TRSE?", "EDGE,SR,C3,HT,OFF");
        let mut d = driver("HDO6104B", fake);
        d.set_trigger_holdoff(Some(1e-6)).await.unwrap();
        d.set_trigger_holdoff(None).await.unwrap();
        assert_eq!(
            d.t.writes(),
            [
                "TRSE?",
                "TRSE EDGE,SR,C3,HT,TI,HV,0.000001",
                "CMR?",
                "EXR?",
                "TRSE?",
                "TRSE EDGE,SR,C3,HT,OFF",
                "CMR?",
                "EXR?",
            ]
        );
        assert_eq!(d.trigger_holdoff().await.unwrap(), None);

        let fake = Fake::new().reply("TRSE?", "EDGE,SR,C1,HT,TI,HV,1.5E-06");
        let mut d = driver("HDO6104B", fake);
        assert_eq!(d.trigger_holdoff().await.unwrap(), Some(1.5e-6));

        let fake = Fake::new().reply("TRSE?", "EDGE,SR,C1,HT,EV,HV,3");
        assert!(matches!(
            driver("HDO6104B", fake).trigger_holdoff().await,
            Err(Error::Unsupported { .. })
        ));
    }

    #[tokio::test]
    async fn invalid_holdoff_is_refused() {
        let mut d = driver("HDO6104B", fake());
        for h in [0.0, -1.0, 21.0, f64::NAN] {
            assert!(matches!(
                d.set_trigger_holdoff(Some(h)).await,
                Err(Error::InvalidArgument(_))
            ));
        }
        assert!(d.t.writes().is_empty());
        // Holdoff exists on the edge trigger only.
        let mut d = driver(
            "HDO6104B",
            fake().reply("TRSE?", "GLIT,SR,C1,HT,PS,HV,1E-8"),
        );
        assert!(matches!(
            d.set_trigger_holdoff(Some(1e-6)).await,
            Err(Error::InvalidArgument(_))
        ));
        assert_eq!(d.t.writes(), ["TRSE?"]);
        assert_eq!(d.trigger_holdoff().await.unwrap(), None);
    }

    #[tokio::test]
    async fn math_set_and_get() {
        let mut d = driver("HDO6104B", fake());
        let sub = MathFunction::Subtract(Source::Channel(1), Source::Channel(2));
        d.set_math(2, Some(&sub)).await.unwrap();
        let fft = FftConfig::new(Source::Channel(3))
            .window(FftWindow::Hann)
            .unit(SpectrumUnit::Dbm);
        d.set_math(1, Some(&MathFunction::Fft(fft))).await.unwrap();
        d.set_math(4, None).await.unwrap();
        let div = MathFunction::Divide(Source::Math(1), Source::Reference(2));
        d.set_math(3, Some(&div)).await.unwrap();
        assert_eq!(
            d.t.writes(),
            [
                "F2:DEF EQN,'C1-C2'",
                "F2:TRA ON",
                "CMR?",
                "EXR?",
                "F1:DEF EQN,'FFT(C3)',TYPE,POWERSPECTRUM,WINDOW,VONHANN",
                "F1:TRA ON",
                "CMR?",
                "EXR?",
                "F4:TRA OFF",
                "CMR?",
                "EXR?",
                "F3:DEF EQN,'F1/M2'",
                "F3:TRA ON",
                "CMR?",
                "EXR?",
            ]
        );

        let fake = Fake::new()
            .reply("F1:TRA?", "ON")
            .reply("F1:DEF?", "EQN,'C1 * M2'")
            .reply("F2:TRA?", "ON")
            .reply(
                "F2:DEF?",
                "EQN,'FFT(C4)',TYPE,MAGNITUDE,WINDOW,FLATTOP,ALGORITHM,LEASTPRIME",
            )
            .reply("F3:TRA?", "OFF")
            .reply("F4:TRA?", "ON")
            .reply("F4:DEF?", "EQN,'AVG(C1)',AVERAGETYPE,SUMMED");
        let mut d = driver("HDO6104B", fake);
        assert_eq!(
            d.math(1).await.unwrap(),
            Some(MathFunction::Multiply(
                Source::Channel(1),
                Source::Reference(2)
            ))
        );
        let expected = FftConfig::new(Source::Channel(4))
            .window(FftWindow::FlatTop)
            .unit(SpectrumUnit::Linear);
        assert_eq!(d.math(2).await.unwrap(), Some(MathFunction::Fft(expected)));
        assert_eq!(d.math(3).await.unwrap(), None);
        assert!(matches!(d.math(4).await, Err(Error::Unsupported { .. })));
        assert_eq!(
            parse_math("EQN,\"C2+C1\""),
            Some(MathFunction::Add(Source::Channel(2), Source::Channel(1)))
        );
    }

    #[tokio::test]
    async fn invalid_math_sends_nothing() {
        let mut d = driver("HDO6104B", fake());
        let add = MathFunction::Add(Source::Channel(1), Source::Channel(2));
        let centred = MathFunction::Fft(FftConfig::new(Source::Channel(1)).center(1e6));
        let spanned = MathFunction::Fft(FftConfig::new(Source::Channel(1)).span(1e6));
        let recursive = MathFunction::Add(Source::Math(1), Source::Channel(1));
        let channel5 = MathFunction::Add(Source::Channel(5), Source::Channel(1));
        for (n, f) in [
            (5, &add),
            (0, &add),
            (1, &centred),
            (1, &spanned),
            (1, &recursive),
            (1, &channel5),
        ] {
            assert!(
                matches!(d.set_math(n, Some(f)).await, Err(Error::InvalidArgument(_))),
                "F{n} {f:?}"
            );
        }
        let digital = MathFunction::Add(Source::Digital(0), Source::Channel(1));
        assert!(matches!(
            d.set_math(1, Some(&digital)).await,
            Err(Error::Unsupported { .. })
        ));
        assert!(matches!(
            d.read_spectrum(5).await,
            Err(Error::InvalidArgument(_))
        ));
        assert!(d.t.writes().is_empty());
    }

    /// `WF? ALL` of an FFT trace: HORUNIT Hz, the given VERTUNIT.
    fn spectrum_block(vert_unit: &str, hor_unit: &str, raw: &[i16]) -> Vec<u8> {
        let mut desc = wavedesc(true, true, raw.len(), 0.5, 0.0, 1000.0, 0.0, 0);
        put(&mut desc, 196, vert_unit.as_bytes());
        put(&mut desc, 244, hor_unit.as_bytes());
        let data: Vec<u8> = raw.iter().flat_map(|v| v.to_le_bytes()).collect();
        wf_all(desc, 0, &data)
    }

    #[tokio::test]
    async fn read_spectrum_keeps_dbm_converts_peak_to_rms() {
        let fake = Fake::new().reply_bytes("F1:WF? ALL", spectrum_block("dBm", "Hz", &[-20, 0]));
        let mut d = driver("HDO6104B", fake);
        let s = d.read_spectrum(1).await.unwrap();
        assert_eq!(d.t.writes(), ["WFSU SP,0,NP,0,FP,0,SN,0", "F1:WF? ALL"]);
        assert_eq!(
            (s.source, s.unit, s.f0, s.df),
            (Source::Math(1), SpectrumUnit::Dbm, 0.0, 1000.0)
        );
        assert!((s.values[0] + 10.0).abs() < 1e-3, "{:?}", s.values);
        assert!(s.values[1].abs() < 1e-3);

        let fake = Fake::new().reply_bytes("F2:WF? ALL", spectrum_block("V", "Hz", &[2]));
        let s = driver("HDO6104B", fake).read_spectrum(2).await.unwrap();
        assert_eq!(s.unit, SpectrumUnit::Linear);
        assert!((s.values[0] - 1.0 / 2f64.sqrt()).abs() < 1e-9);

        let fake = Fake::new().reply_bytes("F1:WF? ALL", spectrum_block("V", "S", &[2]));
        assert!(matches!(
            driver("HDO6104B", fake).read_spectrum(1).await,
            Err(Error::InvalidArgument(_))
        ));
    }

    #[tokio::test]
    async fn segments_set_and_get() {
        let mut d = driver(
            "HDO6104B",
            fake().reply_seq("SEQ?", ["ON,10,1.0E+03", "OFF,10,1000"]),
        );
        d.configure_segments(Some(10)).await.unwrap();
        d.configure_segments(None).await.unwrap();
        assert_eq!(d.segments().await.unwrap(), Some(10));
        assert_eq!(d.segments().await.unwrap(), None);
        assert_eq!(
            d.t.writes(),
            [
                "SEQ ON,10",
                "CMR?",
                "EXR?",
                "SEQ OFF",
                "CMR?",
                "EXR?",
                "SEQ?",
                "SEQ?"
            ]
        );
        let mut d = driver("HDO6104B", fake());
        assert!(matches!(
            d.configure_segments(Some(0)).await,
            Err(Error::InvalidArgument(_))
        ));
        assert!(d.t.writes().is_empty());
    }

    /// `WF? ALL` of one segment out of `segments`, with a TRIGTIME array of
    /// `offsets` (one `{time, offset}` entry each).
    fn segment_block(segments: i16, offsets: &[f64]) -> Vec<u8> {
        let mut desc = wavedesc(true, true, 2, 0.01, 0.0, 1e-9, -5e-9, 0);
        put(&mut desc, 48, &((offsets.len() * 16) as i32).to_le_bytes());
        put(&mut desc, 144, &(segments as i32).to_le_bytes());
        put(&mut desc, 174, &segments.to_le_bytes());
        let mut body = desc;
        for (i, o) in offsets.iter().enumerate() {
            body.extend((i as f64).to_le_bytes());
            body.extend(o.to_le_bytes());
        }
        body.extend([100i16, -100].iter().flat_map(|v| v.to_le_bytes()));
        let mut r = format!("#9{:09}", body.len()).into_bytes();
        r.extend(body);
        r
    }

    #[tokio::test]
    async fn read_segment_selects_segment_and_its_trigger_offset() {
        let fake = Fake::new().reply_bytes("C1:WF? ALL", segment_block(3, &[-7e-9]));
        let mut d = driver("HDO6104B", fake);
        let wf = d.read_segment(Source::Channel(1), 2).await.unwrap();
        assert_eq!(d.t.writes(), ["WFSU SP,0,NP,0,FP,0,SN,2", "C1:WF? ALL"]);
        assert_eq!((wf.t0, wf.values.len()), (-7e-9, 2));
        assert!((wf.values[0] - 1.0).abs() < 1e-6);
        // read_waveform still refuses sequence waveforms.
        assert!(matches!(
            d.read_waveform(Source::Channel(1)).await,
            Err(Error::Unsupported { .. })
        ));

        // A TRIGTIME array with every segment: entry index - 1.
        let fake = Fake::new().reply_bytes("C1:WF? ALL", segment_block(3, &[-1e-9, -2e-9, -3e-9]));
        let wf = driver("HDO6104B", fake)
            .read_segment(Source::Channel(1), 3)
            .await
            .unwrap();
        assert_eq!(wf.t0, -3e-9);

        let fake = Fake::new().reply_bytes("C1:WF? ALL", segment_block(3, &[0.0]));
        let mut d = driver("HDO6104B", fake);
        assert!(matches!(
            d.read_segment(Source::Channel(1), 4).await,
            Err(Error::InvalidArgument(_))
        ));
        let writes = d.t.writes().len();
        assert!(matches!(
            d.read_segment(Source::Channel(1), 0).await,
            Err(Error::InvalidArgument(_))
        ));
        assert_eq!(d.t.writes().len(), writes, "index 0 sends nothing");
    }

    #[tokio::test]
    async fn setup_slots() {
        let mut d = driver("WS4104HD", fake());
        d.save_setup(3).await.unwrap();
        d.recall_setup(0).await.unwrap();
        assert_eq!(
            d.t.writes(),
            ["*SAV 3", "CMR?", "EXR?", "*RCL 0", "CMR?", "EXR?"]
        );
        let mut d = driver("WS4104HD", fake());
        assert!(matches!(
            d.save_setup(0).await,
            Err(Error::InvalidArgument(_))
        ));
        assert!(matches!(
            d.save_setup(7).await,
            Err(Error::InvalidArgument(_))
        ));
        assert!(matches!(
            d.recall_setup(7).await,
            Err(Error::InvalidArgument(_))
        ));
        assert!(d.t.writes().is_empty());
    }

    #[tokio::test]
    async fn setup_transfer_strips_and_restores_crc_trailer() {
        let pnsu = fake().reply_bytes("PNSU?", b"#9000000012abcdffffffff\n".to_vec());
        let mut d = driver("HDO6104B", pnsu);
        let setup = d.setup().await.unwrap();
        assert_eq!(setup, b"abcd");
        d.restore_setup(&setup).await.unwrap();
        d.restore_setup(b"abcdffffffff").await.unwrap();
        assert_eq!(
            d.t.writes()[1..],
            [
                "PNSU #9000000012abcdffffffff",
                "CMR?",
                "EXR?",
                "PNSU #9000000012abcdffffffff",
                "CMR?",
                "EXR?"
            ]
        );
        // Binary bytes go out unchanged (logged lossily by the fake).
        let mut d = driver("HDO6104B", fake());
        d.restore_setup(&[0xff, 0xfe]).await.unwrap();
        assert!(
            d.t.writes()
                .iter()
                .any(|w| w.starts_with("PNSU #9000000010"))
        );
    }

    #[tokio::test]
    async fn references() {
        let mut d = driver("HDO6104B", fake());
        d.save_reference(Source::Channel(2), 1).await.unwrap();
        d.save_reference(Source::Math(3), 4).await.unwrap();
        d.show_reference(1, true).await.unwrap();
        d.show_reference(4, false).await.unwrap();
        assert_eq!(
            d.t.writes(),
            [
                "STO C2,M1",
                "CMR?",
                "EXR?",
                "STO F3,M4",
                "CMR?",
                "EXR?",
                "VBS 'app.Memory.M1.View = True'",
                "CMR?",
                "EXR?",
                "VBS 'app.Memory.M4.View = False'",
                "CMR?",
                "EXR?",
            ]
        );
        let mut d = driver("HDO6104B", fake());
        for r in [
            d.save_reference(Source::Reference(1), 2).await,
            d.save_reference(Source::Channel(1), 5).await,
            d.show_reference(0, true).await,
        ] {
            assert!(matches!(r, Err(Error::InvalidArgument(_))), "{r:?}");
        }
        assert!(matches!(
            d.save_reference(Source::Digital(0), 1).await,
            Err(Error::Unsupported { .. })
        ));
        assert!(d.t.writes().is_empty());
    }

    #[tokio::test]
    async fn digital_channels_are_unsupported() {
        for model in ["WS3024Z", "HDO6104B", "WAVERUNNER9254", "LABMASTER10ZIA"] {
            let mut d = driver(model, fake());
            assert!(!d.supports(Feature::DigitalChannels));
            for f in [
                Feature::PulseWidthTrigger,
                Feature::TriggerHoldoff,
                Feature::Math,
                Feature::Fft,
                Feature::Segmented,
                Feature::SetupSlots,
                Feature::SetupTransfer,
                Feature::References,
            ] {
                assert!(d.supports(f), "{model} {f}");
            }
            assert!(matches!(
                d.configure_digital(0, &crate::DigitalConfig::new().enabled(true))
                    .await,
                Err(Error::Unsupported { .. })
            ));
            assert!(matches!(d.digital(0).await, Err(Error::Unsupported { .. })));
            assert!(matches!(
                d.read_waveform(Source::Digital(0)).await,
                Err(Error::Unsupported { .. })
            ));
            assert!(matches!(
                d.read_segment(Source::Digital(0), 1).await,
                Err(Error::Unsupported { .. })
            ));
            let edge = EdgeTrigger::new(TriggerSource::Digital(0), 0.0, Slope::Rising);
            assert!(matches!(
                d.set_trigger(&Trigger::Edge(edge)).await,
                Err(Error::Unsupported { .. })
            ));
            assert!(d.t.writes().is_empty());
        }
    }

    #[test]
    fn parses_times_and_fields() {
        assert_eq!(parse_seconds("2E-08"), Some(2e-8));
        assert_eq!(parse_seconds("2E-08 S"), Some(2e-8));
        assert!((parse_seconds("20NS").unwrap() - 2e-8).abs() < 1e-20);
        assert!((parse_seconds("5 US").unwrap() - 5e-6).abs() < 1e-18);
        assert_eq!(parse_seconds("X"), None);
        assert_eq!(
            split_fields("EQN,'A,B',X,\"C,D\""),
            ["EQN", "'A,B'", "X", "\"C,D\""]
        );
    }
}
