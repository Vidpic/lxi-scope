//! Tektronix dialect: 2 Series MSO, 4/5/6 Series MSO, 7 Series DPO
//! ("modern"), 3 Series MDO, TBS2000B and DPO70000 ("legacy").
//!
//! All six share the Tek command style (`ACQuire:STATE`, `CH<x>:SCAle`,
//! `TRIGger:A:EDGE`, `DATa`/`WFMOutpre`/`CURVe?`, `*ESR?` + `ALLEv?`), so one
//! driver serves them with a [`Dialect`] switch where the trees differ.
//! Manuals (pdftotext line numbers in brackets): 4/5/6 Series MSO
//! 077189805 (m456), 2 Series MSO 077177608 (m2), 7 Series DPO 077186004
//! (d7), 3 Series MDO 077149806 (mdo3), TBS2000B 077114904 (tbs),
//! DPO70000 077001026 (d70k).
//!
//! Session setup: `HEADer OFF` is sent once before the first query, so
//! answers carry no command header [m456 35040, mdo3 17536, tbs `HEADer`].
//! `VERBose` is left alone: enumerations are matched on their short form,
//! which is a prefix of the long one. [`Oscilloscope::reset`] sends it again.
//!
//! Facts the conversions rely on:
//! - `HORizontal:POSition` is the trigger position in percent of the screen
//!   width (0 = left edge) while delay mode is off [m456 36589, mdo3 17715,
//!   tbs 5322, d70k 26267]; `HORizontal:DIVisions?` gives the width (10, but
//!   15 on the TBS2000B [tbs 5308]).
//! - With `HORizontal:DELay:MODe ON`, `HORizontal:DELay:TIMe` is the time of
//!   the screen centre after the trigger ("centered 300 ms after the trigger",
//!   [m456 35855, mdo3 17617, tbs 5421]). On the DPO70000 it is the time of
//!   the reference point `HORizontal:DELay:POSition` (percent of the screen)
//!   [d70k 26176, 26208], so the driver adds the reference-to-centre offset.
//! - Waveform scaling for all six: `t[n] = XZEro + XINcr * (n - PT_Off)`
//!   (n = 0 for the point at `DATa:STARt`) and
//!   `y = (raw - YOFf) * YMUlt + YZEro` [mdo3 47437, d70k 69530, tbs 8970].
//!   The modern manuals describe `XZEro` as the sub-sample offset of the
//!   trigger from point `PT_Off` [m456 95641]; MDO3 and TBS give `XZEro` as
//!   the time of the first point and `PT_Off` as always 0 / not present
//!   [mdo3 48267, 48528, tbs 9335]. The formula above holds for both readings.
//! - Transfer: `DATa:ENCdg RIBinary` with 2 bytes per point (`DATa:WIDth`,
//!   `WFMOutpre:BYT_Nr` on the DPO70000), full record `DATa:STARt 1`,
//!   `DATa:STOP <record length>` [m456 12255]. Math waveforms come as 4-byte
//!   floats whatever was asked [m456 12240]; the driver decodes what
//!   `WFMOutpre:BYT_Nr?`/`BN_Fmt?`/`BYT_Or?` announce. The TBS2000B has no
//!   `DATa:ENCdg` and no byte order setting: `WFMOutpre:ENCdg BINary`,
//!   `WFMOutpre:BN_Fmt RI`, `DATa:WIDth 1` [tbs 9132, 9186, 3681].
//! - Single: `ACQuire:STOPAfter SEQuence`, `ACQuire:STATE RUN`, `*OPC`; the
//!   acquisition sets the OPC bit (ESR bit 0) only in single sequence mode
//!   [m456 96019, d70k 36085, tbs 9905]. Waiting polls `*ESR?`, never `*OPC?`.
//!   This needs bit 0 of `DESE` set, the power-on default [m456 27712].
//! - Errors: `*ESR?` bits 2..5 (QYE, DDE, EXE, CME) flag a problem; `ALLEv?`
//!   then returns the events as `<code>,"<message>"` [m456 14442]. Every
//!   `*ESR?` read clears the register, so bits seen while polling are kept
//!   for the next check.
//! - Channel offset: the screen centre shows `OFFSet - POSition * SCAle`
//!   (position in divisions). Setting `offset` therefore also sets
//!   `CH<x>:POSition 0`.
//! - Probe: modern and DPO70000 probes report `CH<x>:PRObe:GAIN?` (0.1 for
//!   10:1) and take an extra `CH<x>:PROBEFunc:EXTAtten` factor
//!   [m456 25576, 25682]; attenuation = EXTAtten / GAIN. MDO3 and TBS set
//!   `CH<x>:PRObe:GAIN` directly [mdo3 11603, tbs 2787]. The 2 Series MSO
//!   has no gain query, so the driver does not handle its attenuation.
//! - Trigger types: the modern scopes select them with `TRIGger:A:TYPe`
//!   [m456 93467], MDO3 and TBS with `TYPe PULSe` + `PULse:CLAss`
//!   [mdo3 44471], the DPO70000 with `TYPe PULse` + `PULse:CLAss` and its
//!   own `TRIGger:A:PULse:<class>` tree [d70k 53895]. Every setter builds
//!   its command list first, so a rejected argument sends nothing.
//! - Digital channels: see [`Tek::digital_name`] for the numbering (4/5/6
//!   Series: `D<n>` = bit `n % 8` of the logic probe on `CH<n/8+1>`).
//! - Setups: `SET?` returns the settings as commands with headers; they are
//!   sent back as one message, after which `HEADer OFF` is sent again.
//!
//! Not verified on hardware.

use std::collections::BTreeSet;
use std::fmt;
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

/// Poll interval while waiting for an acquisition or a file operation.
const POLL: Duration = Duration::from_millis(20);
/// How long to wait for a screenshot file to be written.
const FILE_TIMEOUT: Duration = Duration::from_secs(10);
/// Invalid measurements read 9.91E37 (SCPI NaN).
const SCPI_NAN: f64 = 9.9e37;
/// `*ESR?` operation complete bit.
const ESR_OPC: u32 = 1;
/// `*ESR?` query, device, execution and command error bits.
const ESR_ERRORS: u32 = 0b0011_1100;
/// Screenshot file on the modern scopes' internal drive [m456 64172].
const MODERN_IMAGE: &str = "C:/lxi_scope_screenshot";
/// Screenshot file in the DPO70000's default capture folder [d70k 23412].
const DPO70K_IMAGE: &str =
    "C:/Users/Public/Tektronix/TekScope/Screen Captures/lxi_scope_screenshot";

/// Command tree variant.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Dialect {
    /// 2 Series MSO, 4/5/6 Series MSO, 7 Series DPO.
    Modern,
    /// 3 Series MDO.
    Mdo3,
    /// TBS2000B.
    Tbs,
    /// DPO70000 (and the MSO/DPO5000, DPO7000 the same manual covers).
    Dpo70k,
}

impl Dialect {
    fn of(family: Family) -> Self {
        match family {
            Family::Mdo3 => Self::Mdo3,
            Family::Tbs2000b => Self::Tbs,
            Family::Dpo70000 => Self::Dpo70k,
            _ => Self::Modern,
        }
    }
}

pub(crate) struct Tek<T> {
    t: T,
    info: ScopeInfo,
    dialect: Dialect,
    /// `HEADer OFF` was sent in this session.
    header_off: bool,
    /// `single` sent `*OPC`: completion shows up as ESR bit 0.
    opc_armed: bool,
    /// ESR bit 0 was seen while `opc_armed` (e.g. by an error check).
    opc_seen: bool,
    /// Error bits read from `*ESR?` but not yet reported.
    esr_errors: u32,
}

impl<T: ScpiTransport> Tek<T> {
    pub(crate) fn new(t: T, info: ScopeInfo) -> Self {
        let dialect = Dialect::of(info.family);
        Self {
            t,
            info,
            dialect,
            header_off: false,
            opc_armed: false,
            opc_seen: false,
            esr_errors: 0,
        }
    }

    async fn w(&mut self, cmd: &str) -> Result<()> {
        Ok(self.t.write(cmd).await?)
    }

    /// Switch response headers off before the first query of the session.
    async fn header_off_once(&mut self) -> Result<()> {
        if !self.header_off {
            self.t.write("HEADer OFF").await?;
            self.header_off = true;
        }
        Ok(())
    }

    async fn q_raw(&mut self, cmd: &str) -> Result<String> {
        self.header_off_once().await?;
        Ok(self.t.query(cmd).await?.trim().to_string())
    }

    async fn q(&mut self, cmd: &str) -> Result<String> {
        Ok(self.q_raw(cmd).await?.to_ascii_uppercase())
    }

    async fn f(&mut self, cmd: &str) -> Result<f64> {
        self.header_off_once().await?;
        Ok(self.t.query_f64(cmd).await?)
    }

    async fn flag(&mut self, cmd: &str) -> Result<bool> {
        let s = self.q(cmd).await?;
        parse_flag(&s).ok_or_else(|| parse_err(cmd, &s))
    }

    /// Read (and thereby clear) the Standard Event Status Register,
    /// remembering what matters for later.
    async fn read_esr(&mut self) -> Result<u32> {
        let s = self.q("*ESR?").await?;
        let esr: u32 = s.parse().map_err(|_| parse_err("*ESR?", &s))?;
        if self.opc_armed && esr & ESR_OPC != 0 {
            self.opc_seen = true;
        }
        self.esr_errors |= esr & ESR_ERRORS;
        Ok(esr)
    }

    /// Surface commands the instrument rejected: `*ESR?`, then `ALLEv?`
    /// for the messages if an error bit is set.
    async fn check(&mut self) -> Result<()> {
        self.read_esr().await?;
        let bits = std::mem::take(&mut self.esr_errors);
        if bits == 0 {
            return Ok(());
        }
        let events = self.q_raw("ALLEv?").await?;
        let (code, message) = parse_events(&events)
            .into_iter()
            .find(|(code, _)| is_error_event(*code))
            .unwrap_or((
                -1,
                format!("*ESR? error bits {bits:#04x}, event queue: {events}"),
            ));
        Err(Error::Transport(lxi_transport::Error::Instrument {
            code,
            message,
        }))
    }

    /// `HORizontal:SCAle` or the DPO70000's `HORizontal:MODE:SCAle`.
    fn hscale(&self) -> &'static str {
        match self.dialect {
            Dialect::Dpo70k => "HORizontal:MODE:SCAle",
            _ => "HORizontal:SCAle",
        }
    }

    fn record_length_cmd(&self) -> &'static str {
        match self.dialect {
            Dialect::Dpo70k => "HORizontal:MODE:RECOrdlength",
            _ => "HORizontal:RECOrdlength",
        }
    }

    /// Screen centre minus delay reference point. Zero except on the
    /// DPO70000, whose reference point is `HORizontal:DELay:POSition`.
    async fn delay_reference_shift(&mut self, scale: Option<f64>) -> Result<f64> {
        if self.dialect != Dialect::Dpo70k {
            return Ok(0.0);
        }
        let reference = self.f("HORizontal:DELay:POSition?").await?;
        if (reference - 50.0).abs() < 1e-6 {
            return Ok(0.0);
        }
        let divisions = self.f("HORizontal:DIVisions?").await?;
        let scale = match scale {
            Some(s) => s,
            None => self.f(&format!("{}?", self.hscale())).await?,
        };
        Ok((50.0 - reference) / 100.0 * divisions * scale)
    }

    /// Name of `source` in `DATa:SOUrce`.
    fn data_source(&self, source: Source) -> Result<String> {
        let d = self.dialect;
        match source {
            Source::Channel(n) => {
                self.info.check_channel(n)?;
                Ok(format!("CH{n}"))
            }
            Source::Math(1) if matches!(d, Dialect::Mdo3 | Dialect::Tbs) => Ok("MATH".into()),
            Source::Math(n) if n >= 1 && matches!(d, Dialect::Modern | Dialect::Dpo70k) => {
                Ok(format!("MATH{n}"))
            }
            Source::Reference(n @ 1..=4) if d == Dialect::Mdo3 => Ok(format!("REF{n}")),
            Source::Reference(n @ 1..=2) if d == Dialect::Tbs => Ok(format!("REF{n}")),
            Source::Reference(n) if n >= 1 && matches!(d, Dialect::Modern | Dialect::Dpo70k) => {
                Ok(format!("REF{n}"))
            }
            Source::Digital(n) => self.digital_name(n),
            other => Err(Error::InvalidArgument(format!(
                "{other} does not exist on {}",
                self.info.family
            ))),
        }
    }

    /// Name of `source` in `MEASUrement:...:SOUrce1`.
    fn meas_source(&self, source: Source) -> Result<String> {
        match (self.dialect, source) {
            // MDO3 and TBS measure channels and the math waveform only.
            (Dialect::Mdo3 | Dialect::Tbs, Source::Reference(_)) => Err(Error::InvalidArgument(
                format!("{} cannot measure {source}", self.info.family),
            )),
            _ => self.data_source(source),
        }
    }

    async fn poll(
        &mut self,
        cmd: &str,
        timeout: Duration,
        done: impl Fn(&str) -> bool,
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

    /// Wait until pending operations (a file save) are done. `BUSY?` does
    /// not block, unlike `*OPC?`. A pending single acquisition keeps it at
    /// 1, so then only one `BUSY?` is sent: commands run in order, so its
    /// answer still comes after the preceding command was processed.
    async fn sync(&mut self) -> Result<()> {
        if self.opc_armed && !self.opc_seen {
            self.q("BUSY?").await?;
            return Ok(());
        }
        self.poll("BUSY?", FILE_TIMEOUT, |s| s == "0").await
    }

    /// Read a file from the instrument (`FILESystem:READFile` writes the raw
    /// bytes, no block header) and delete it.
    async fn fetch_file(&mut self, path: &str) -> Result<Vec<u8>> {
        self.w(&format!("FILESystem:READFile \"{path}\"")).await?;
        let data = self.t.read_bytes().await?;
        self.w(&format!("FILESystem:DELEte \"{path}\"")).await?;
        self.check().await?;
        Ok(data)
    }

    async fn probe_attenuation(&mut self, ch: u8) -> Result<Option<f64>> {
        Ok(match (self.dialect, self.info.family) {
            (Dialect::Modern, Family::Mso2) => None,
            (Dialect::Modern | Dialect::Dpo70k, _) => {
                let gain = self.f(&format!("CH{ch}:PRObe:GAIN?")).await?;
                let ext = self.f(&format!("CH{ch}:PROBEFunc:EXTAtten?")).await?;
                Some(ext / gain)
            }
            (Dialect::Mdo3 | Dialect::Tbs, _) => {
                Some(1.0 / self.f(&format!("CH{ch}:PRObe:GAIN?")).await?)
            }
        })
    }

    // ---- Optional features ------------------------------------------------

    /// Fail with [`Error::Unsupported`] unless [`features`] lists `feature`.
    fn need(&self, feature: Feature) -> Result<()> {
        if features(self.info.family).contains(feature) {
            Ok(())
        } else {
            Err(self.info.unsupported(feature.name()))
        }
    }

    fn invalid(&self, what: impl fmt::Display) -> Error {
        Error::InvalidArgument(format!("{}: {what}", self.info.family))
    }

    /// Instrument name of digital channel `D<n>`.
    ///
    /// 4/5/6 Series: digital channels come from a logic probe on a
    /// FlexChannel input, 8 bits per channel, named `CH<x>_D<0..7>`
    /// [m456 939]. `Source::Digital(n)` counts on across the inputs:
    /// `D<n>` is bit `n % 8` of `CH<n / 8 + 1>` (D0..D7 on CH1, D8..D15 on
    /// CH2, ...), so the number says where the probe is plugged in.
    /// 2 Series MSO: `DCH1_D<n>`, D0..D15 [m2 12424]. 3 Series MDO: `D<n>`,
    /// D0..D15 [mdo3 14141].
    fn digital_name(&self, n: u8) -> Result<String> {
        match self.info.family {
            Family::Mso456 => {
                let (ch, bit) = flex_digital(n);
                if self.info.check_channel(ch).is_err() {
                    return Err(self.invalid(format_args!(
                        "D{n} would be bit {bit} of CH{ch}, which {} does not have",
                        self.info.identity.model
                    )));
                }
                Ok(format!("CH{ch}_D{bit}"))
            }
            Family::Mso2 | Family::Mdo3 if n > 15 => {
                Err(self.invalid(format_args!("D{n} does not exist (D0..D15)")))
            }
            Family::Mso2 => Ok(format!("DCH1_D{n}")),
            Family::Mdo3 => Ok(format!("D{n}")),
            _ => Err(self.info.unsupported("digital channels")),
        }
    }

    /// Threshold and display-state commands (without argument) of `D<n>`:
    /// 4/5/6 `DIGGRP<x>:D<b>:THReshold` [m456 27909],
    /// `DISplay:WAVEView1:CH<x>_D<b>:STATE` [m456 31517]; 2 Series
    /// `DCH1_D<n>:THReshold` (D0..D7 and D8..D15 share one) [m2 12628],
    /// `DISplay:WAVEView1:DCH1_D<n>:STATE` [m2 17863]; MDO3
    /// `D<n>:THReshold` [mdo3 15607], `SELect:D<n>` [mdo3 38263].
    fn digital_cmds(&self, n: u8) -> Result<(String, String)> {
        let name = self.digital_name(n)?;
        Ok(match self.info.family {
            Family::Mso456 => {
                let (ch, bit) = flex_digital(n);
                (
                    format!("DIGGRP{ch}:D{bit}:THReshold"),
                    format!("DISplay:WAVEView1:{name}:STATE"),
                )
            }
            Family::Mso2 => (
                format!("{name}:THReshold"),
                format!("DISplay:WAVEView1:{name}:STATE"),
            ),
            _ => (format!("{name}:THReshold"), format!("SELect:{name}")),
        })
    }

    /// Command (without argument) setting the trigger level of `src`;
    /// `None` for the line trigger. Digital channels trigger at their logic
    /// threshold: MDO3 `TRIGger:A:LEVel:D<x>` [mdo3 43882]; the modern
    /// scopes have no trigger level for them, so it is the channel's
    /// threshold.
    fn level_cmd(&self, src: TriggerSource) -> Result<Option<String>> {
        Ok(match src {
            TriggerSource::Channel(n) => Some(format!("TRIGger:A:LEVel:CH{n}")),
            TriggerSource::Digital(n) if self.dialect == Dialect::Mdo3 => {
                self.digital_name(n)?;
                Some(format!("TRIGger:A:LEVel:D{n}"))
            }
            TriggerSource::Digital(n) => Some(self.digital_cmds(n)?.0),
            TriggerSource::External => Some(
                match self.dialect {
                    Dialect::Modern | Dialect::Dpo70k => "TRIGger:AUXLevel",
                    Dialect::Mdo3 => "TRIGger:A:LEVel:AUXin",
                    // The level of the current source [tbs 8119].
                    Dialect::Tbs => "TRIGger:A:LEVel",
                }
                .to_string(),
            ),
            TriggerSource::Line => None,
        })
    }

    /// Source of a non-edge trigger: an analog channel, or a digital one
    /// where the family's `<type>:SOUrce` takes it (pulse width and timeout
    /// on 4/5/6, 2 Series [m456 92943, 93297] and MDO3 [mdo3 44633, 45300]).
    fn pulse_source(&self, src: TriggerSource, kind: Kind) -> Result<String> {
        let digital_ok = matches!(kind, Kind::Width | Kind::Timeout)
            && matches!(self.dialect, Dialect::Modern | Dialect::Mdo3);
        match src {
            TriggerSource::Channel(n) => {
                self.info.check_channel(n)?;
                Ok(format!("CH{n}"))
            }
            TriggerSource::Digital(n) if digital_ok => self.digital_name(n),
            other => Err(self.invalid(format_args!(
                "{} trigger cannot use {other:?} as source",
                kind.name()
            ))),
        }
    }

    /// Command tree of a trigger type: modern, MDO3 and TBS use
    /// `TRIGger:A:<type>` [m456 92836.., mdo3 44536..], the DPO70000
    /// `TRIGger:A:PULse:<class>` [d70k 53853..].
    fn trig_prefix(&self, kind: Kind) -> &'static str {
        match (kind, self.dialect == Dialect::Dpo70k) {
            (Kind::Width, false) => "TRIGger:A:PULSEWidth",
            (Kind::Width, true) => "TRIGger:A:PULse:WIDth",
            (Kind::Runt, false) => "TRIGger:A:RUNT",
            (Kind::Runt, true) => "TRIGger:A:PULse:RUNT",
            (Kind::Timeout, false) => "TRIGger:A:TIMEOut",
            (Kind::Timeout, true) => "TRIGger:A:PULse:TIMEOut",
            (Kind::Window, false) => "TRIGger:A:WINdow",
            (Kind::Window, true) => "TRIGger:A:PULse:WINdow",
            (Kind::Slew, false) => "TRIGger:A:TRANsition",
            (Kind::Slew, true) => "TRIGger:A:PULse:TRANsition",
        }
    }

    /// The DPO70000 has one source for all pulse classes [d70k 54633].
    fn trig_source_cmd(&self, kind: Kind) -> String {
        match self.dialect {
            Dialect::Dpo70k => "TRIGger:A:PULse:SOUrce".into(),
            _ => format!("{}:SOUrce", self.trig_prefix(kind)),
        }
    }

    /// Commands selecting trigger type `kind`. Modern: `TRIGger:A:TYPe`
    /// [m456 93467, m2 39418]; MDO3/TBS: `TYPe PULSe` + `PULse:CLAss`
    /// [mdo3 44471, 45516, tbs 8257]; DPO70000: `TYPe PULse` + `PULse:CLAss
    /// <dpo70k_class>` [d70k 53895, 56055].
    fn type_cmds(&self, kind: Kind, dpo70k_class: &str) -> Result<Vec<String>> {
        self.need(kind.feature())?;
        let tek = match kind {
            Kind::Width => "WIDth",
            Kind::Runt => "RUNt",
            Kind::Timeout => "TIMEOut",
            Kind::Window => "WINdow",
            Kind::Slew => "TRANsition",
        };
        Ok(match self.dialect {
            Dialect::Modern => vec![format!("TRIGger:A:TYPe {tek}")],
            Dialect::Mdo3 | Dialect::Tbs => vec![
                "TRIGger:A:TYPe PULSe".into(),
                format!("TRIGger:A:PULse:CLAss {tek}"),
            ],
            Dialect::Dpo70k => vec![
                "TRIGger:A:TYPe PULse".into(),
                format!("TRIGger:A:PULse:CLAss {dpo70k_class}"),
            ],
        })
    }

    /// Lower and upper threshold commands for runt, window and slew rate:
    /// per channel `TRIGger:A:{LOWer|UPPer}threshold:CH<x>` [m456 92809,
    /// 93498, mdo3 44385, tbs 8171], per class on the DPO70000
    /// `TRIGger:A:PULse:<class>:THReshold:{LOW|HIGH}` [d70k 54486, 55915].
    fn threshold_cmds(&self, kind: Kind, ch: &str) -> (String, String) {
        if self.dialect == Dialect::Dpo70k {
            let p = self.trig_prefix(kind);
            (format!("{p}:THReshold:LOW"), format!("{p}:THReshold:HIGH"))
        } else {
            (
                format!("TRIGger:A:LOWerthreshold:{ch}"),
                format!("TRIGger:A:UPPerthreshold:{ch}"),
            )
        }
    }

    fn polarity_arg(&self, p: Polarity, either_ok: bool, kind: Kind) -> Result<&'static str> {
        let d70k = self.dialect == Dialect::Dpo70k;
        Ok(match p {
            Polarity::Positive if d70k => "POSITIVe",
            Polarity::Negative if d70k => "NEGAtive",
            Polarity::Positive => "POSitive",
            Polarity::Negative => "NEGative",
            Polarity::Either if either_ok => "EITher",
            Polarity::Either => {
                return Err(self.invalid(format_args!(
                    "{} trigger has no polarity Either",
                    kind.name()
                )));
            }
        })
    }

    fn edge_cmds(&self, e: &EdgeTrigger) -> Result<Vec<String>> {
        let d = self.dialect;
        let family = self.info.family;
        let source = match e.source {
            TriggerSource::Digital(n) => self.digital_name(n)?,
            TriggerSource::Channel(n) => {
                self.info.check_channel(n)?;
                format!("CH{n}")
            }
            TriggerSource::External => match d {
                Dialect::Mdo3 | Dialect::Tbs => "AUX".into(),
                Dialect::Modern | Dialect::Dpo70k => "AUXiliary".into(),
            },
            TriggerSource::Line if family == Family::Mso2 => {
                return Err(Error::InvalidArgument(
                    "the 2 Series MSO has no line trigger".into(),
                ));
            }
            TriggerSource::Line => "LINE".into(),
        };
        let slope = match e.slope {
            Slope::Rising => "RISE",
            Slope::Falling => "FALL",
            Slope::Either if d == Dialect::Tbs => {
                return Err(Error::InvalidArgument(
                    "the TBS2000B triggers on rising or falling edges only".into(),
                ));
            }
            Slope::Either => "EITHER",
        };
        let coupling = match e.coupling {
            None => None,
            Some(TriggerCoupling::Dc) => Some("DC"),
            Some(TriggerCoupling::NoiseReject) => Some("NOISErej"),
            Some(TriggerCoupling::Ac) if matches!(d, Dialect::Mdo3 | Dialect::Dpo70k) => Some("AC"),
            Some(TriggerCoupling::HfReject) if family != Family::Dpo7 => Some("HFRej"),
            Some(TriggerCoupling::LfReject) if family != Family::Dpo7 => Some("LFRej"),
            Some(c) => {
                return Err(Error::InvalidArgument(format!(
                    "{family} has no {c:?} trigger coupling"
                )));
            }
        };
        let level = self.level_cmd(e.source)?;

        let mut c = vec![
            "TRIGger:A:TYPe EDGE".to_string(),
            format!("TRIGger:A:EDGE:SOUrce {source}"),
            format!("TRIGger:A:EDGE:SLOpe {slope}"),
        ];
        if let Some(cmd) = level {
            c.push(format!("{cmd} {}", e.level));
        }
        if let Some(cp) = coupling {
            c.push(format!("TRIGger:A:EDGE:COUPling {cp}"));
        }
        Ok(c)
    }

    /// Modern: `PULSEWidth:WHEn`, the single limit in `LOWLimit`
    /// [m456 92886, 92956]. MDO3 and TBS: the single limit in
    /// `PULSEWidth:WIDth` [mdo3 44720, tbs 8384]; the TBS has no range
    /// (`WIThin`/`OUTside`) [tbs 8353]. DPO70000: `<`/`>` is the glitch class
    /// (`TRIGIF ACCept`: narrower, `REJect`: wider [d70k 54170]), ranges the
    /// width class (`WIThin`/`OUTside` only [d70k 55594]).
    fn width_cmds(&self, t: &PulseWidthTrigger) -> Result<Vec<String>> {
        let src = self.pulse_source(t.source, Kind::Width)?;
        check_time(&t.width).map_err(|e| self.invalid(e))?;
        let level = self.level_cmd(t.source)?;
        let range = matches!(
            t.width,
            TimeCondition::Within { .. } | TimeCondition::Outside { .. }
        );
        let mut c;
        if self.dialect == Dialect::Dpo70k {
            let p = if range {
                "TRIGger:A:PULse:WIDth"
            } else {
                "TRIGger:A:PULse:GLItch"
            };
            let pol = self.polarity_arg(t.polarity, !range, Kind::Width)?;
            c = self.type_cmds(Kind::Width, if range { "WIDth" } else { "GLItch" })?;
            c.push(format!("{} {src}", self.trig_source_cmd(Kind::Width)));
            c.push(format!("{p}:POLarity {pol}"));
            match t.width {
                TimeCondition::LessThan(w) => {
                    c.push(format!("{p}:TRIGIF ACCept"));
                    c.push(format!("{p}:WIDth {w}"));
                }
                TimeCondition::GreaterThan(w) => {
                    c.push(format!("{p}:TRIGIF REJect"));
                    c.push(format!("{p}:WIDth {w}"));
                }
                TimeCondition::Within { min, max } => {
                    c.extend(range_cmds(p, "WIThin", min, max));
                }
                TimeCondition::Outside { min, max } => {
                    c.extend(range_cmds(p, "OUTside", min, max));
                }
            }
        } else {
            let p = self.trig_prefix(Kind::Width);
            let single = match self.dialect {
                Dialect::Modern => "LOWLimit",
                _ => "WIDth",
            };
            if range && self.dialect == Dialect::Tbs {
                return Err(self.invalid("pulse-width trigger has no time range, only < or >"));
            }
            let pol = self.polarity_arg(t.polarity, false, Kind::Width)?;
            c = self.type_cmds(Kind::Width, "")?;
            c.push(format!("{p}:SOUrce {src}"));
            c.push(format!("{p}:POLarity {pol}"));
            match t.width {
                TimeCondition::LessThan(w) => {
                    c.push(format!("{p}:WHEn LESSthan"));
                    c.push(format!("{p}:{single} {w}"));
                }
                TimeCondition::GreaterThan(w) => {
                    c.push(format!("{p}:WHEn MOREthan"));
                    c.push(format!("{p}:{single} {w}"));
                }
                TimeCondition::Within { min, max } => {
                    c.extend(range_cmds(p, "WIThin", min, max));
                }
                TimeCondition::Outside { min, max } => {
                    c.extend(range_cmds(p, "OUTside", min, max));
                }
            }
        }
        if let Some(l) = level {
            c.push(format!("{l} {}", t.level));
        }
        Ok(c)
    }

    /// `RUNT:WHEn OCCURS|LESSthan|MOREthan` + `RUNT:WIDth` [m456 93071,
    /// mdo3 44835, tbs 8478]; the DPO70000 only has `OCCurs|WIDERthan`
    /// [d70k 54561]. No polarity Either on the TBS [tbs 8422].
    fn runt_cmds(&self, t: &RuntTrigger) -> Result<Vec<String>> {
        let ch = self.pulse_source(t.source, Kind::Runt)?;
        check_band(t.low, t.high).map_err(|e| self.invalid(e))?;
        if let Some(w) = &t.width {
            check_time(w).map_err(|e| self.invalid(e))?;
        }
        let d70k = self.dialect == Dialect::Dpo70k;
        let pol = self.polarity_arg(t.polarity, self.dialect != Dialect::Tbs, Kind::Runt)?;
        let p = self.trig_prefix(Kind::Runt);
        let when = match (t.width, d70k) {
            (None, true) => vec![format!("{p}:WHEn OCCurs")],
            (None, false) => vec![format!("{p}:WHEn OCCURS")],
            (Some(TimeCondition::GreaterThan(w)), true) => {
                vec![format!("{p}:WHEn WIDERthan"), format!("{p}:WIDth {w}")]
            }
            (Some(TimeCondition::LessThan(w)), false) => {
                vec![format!("{p}:WHEn LESSthan"), format!("{p}:WIDth {w}")]
            }
            (Some(TimeCondition::GreaterThan(w)), false) => {
                vec![format!("{p}:WHEn MOREthan"), format!("{p}:WIDth {w}")]
            }
            (Some(w), _) => {
                return Err(self.invalid(format_args!("runt trigger cannot test width {w:?}")));
            }
        };
        let (lo, hi) = self.threshold_cmds(Kind::Runt, &ch);
        let mut c = self.type_cmds(Kind::Runt, "RUNT")?;
        c.push(format!("{} {ch}", self.trig_source_cmd(Kind::Runt)));
        c.push(format!("{p}:POLarity {pol}"));
        c.extend(when);
        c.push(format!("{lo} {}", t.low));
        c.push(format!("{hi} {}", t.high));
        Ok(c)
    }

    /// `TIMEOut:POLarity STAYSHigh|STAYSLow|EITher`, `TIMEOut:TIMe`
    /// [m456 93268, 93328, mdo3 45259, d70k 54747, 54885].
    fn timeout_cmds(&self, t: &TimeoutTrigger) -> Result<Vec<String>> {
        let src = self.pulse_source(t.source, Kind::Timeout)?;
        if !(t.time > 0.0 && t.time.is_finite()) {
            return Err(self.invalid(format_args!("timeout {} s", t.time)));
        }
        let level = self.level_cmd(t.source)?;
        let state = match t.state {
            LevelState::High => "STAYSHigh",
            LevelState::Low => "STAYSLow",
            LevelState::Either => "EITher",
        };
        let p = self.trig_prefix(Kind::Timeout);
        let mut c = self.type_cmds(Kind::Timeout, "TIMEOut")?;
        c.push(format!("{} {src}", self.trig_source_cmd(Kind::Timeout)));
        c.push(format!("{p}:POLarity {state}"));
        c.push(format!("{p}:TIMe {}", t.time));
        if let Some(l) = level {
            c.push(format!("{l} {}", t.level));
        }
        Ok(c)
    }

    /// Modern `WINdow:WHEn ENTERSWindow|EXITSWindow` [m456 93724]; DPO70000
    /// `PULse:WINdow:EVENT` [d70k 55668].
    fn window_cmds(&self, t: &WindowTrigger) -> Result<Vec<String>> {
        let ch = self.pulse_source(t.source, Kind::Window)?;
        check_band(t.low, t.high).map_err(|e| self.invalid(e))?;
        let p = self.trig_prefix(Kind::Window);
        let when = match self.dialect {
            Dialect::Dpo70k => "EVENT",
            _ => "WHEn",
        };
        let cond = match t.condition {
            WindowCondition::Enter => "ENTERSWindow",
            WindowCondition::Exit => "EXITSWindow",
        };
        let (lo, hi) = self.threshold_cmds(Kind::Window, &ch);
        let mut c = self.type_cmds(Kind::Window, "WINdow")?;
        c.push(format!("{} {ch}", self.trig_source_cmd(Kind::Window)));
        c.push(format!("{p}:{when} {cond}"));
        c.push(format!("{lo} {}", t.low));
        c.push(format!("{hi} {}", t.high));
        Ok(c)
    }

    /// Transition trigger: `WHEn FASTer|SLOWer` than `DELTatime`
    /// [m456 93441, 93352, mdo3 45477]; DPO70000 `FASTERthan|SLOWERthan`,
    /// `DELTATime` [d70k 55273, 54962]. A time range is not possible.
    fn slew_cmds(&self, t: &SlewRateTrigger) -> Result<Vec<String>> {
        let ch = self.pulse_source(t.source, Kind::Slew)?;
        check_band(t.low, t.high).map_err(|e| self.invalid(e))?;
        check_time(&t.time).map_err(|e| self.invalid(e))?;
        let d70k = self.dialect == Dialect::Dpo70k;
        let pol = match t.slope {
            Slope::Rising => Polarity::Positive,
            Slope::Falling => Polarity::Negative,
            Slope::Either => Polarity::Either,
        };
        let pol = self.polarity_arg(pol, true, Kind::Slew)?;
        let (when, dt) = match (t.time, d70k) {
            (TimeCondition::LessThan(dt), false) => ("FASTer", dt),
            (TimeCondition::GreaterThan(dt), false) => ("SLOWer", dt),
            (TimeCondition::LessThan(dt), true) => ("FASTERthan", dt),
            (TimeCondition::GreaterThan(dt), true) => ("SLOWERthan", dt),
            (other, _) => {
                return Err(self.invalid(format_args!(
                    "slew-rate trigger cannot test transition time {other:?}"
                )));
            }
        };
        let p = self.trig_prefix(Kind::Slew);
        let delta = if d70k { "DELTATime" } else { "DELTatime" };
        let (lo, hi) = self.threshold_cmds(Kind::Slew, &ch);
        let mut c = self.type_cmds(Kind::Slew, "TRANsition")?;
        c.push(format!("{} {ch}", self.trig_source_cmd(Kind::Slew)));
        c.push(format!("{p}:POLarity {pol}"));
        c.push(format!("{p}:WHEn {when}"));
        c.push(format!("{p}:{delta} {dt}"));
        c.push(format!("{lo} {}", t.low));
        c.push(format!("{hi} {}", t.high));
        Ok(c)
    }

    async fn read_trig_source(&mut self, kind: Kind) -> Result<TriggerSource> {
        let cmd = format!("{}?", self.trig_source_cmd(kind));
        let s = self.q(&cmd).await?;
        parse_trigger_source(&s).ok_or_else(|| parse_err(&cmd, &s))
    }

    async fn read_level(&mut self, src: TriggerSource) -> Result<f64> {
        match self.level_cmd(src)? {
            Some(cmd) => self.f(&format!("{cmd}?")).await,
            None => Ok(0.0),
        }
    }

    async fn read_band(&mut self, kind: Kind, src: TriggerSource) -> Result<(f64, f64)> {
        let TriggerSource::Channel(n) = src else {
            return Err(parse_err("trigger source", &format!("{src:?}")));
        };
        let (lo, hi) = self.threshold_cmds(kind, &format!("CH{n}"));
        Ok((
            self.f(&format!("{lo}?")).await?,
            self.f(&format!("{hi}?")).await?,
        ))
    }

    async fn read_polarity(&mut self, cmd: &str) -> Result<Polarity> {
        let s = self.q(cmd).await?;
        parse_polarity(&s).ok_or_else(|| parse_err(cmd, &s))
    }

    /// Pulse-width trigger; `dpo70k_class` is the DPO70000's `PULse:CLAss`.
    async fn read_width(&mut self, dpo70k_class: &str) -> Result<Trigger> {
        let source = self.read_trig_source(Kind::Width).await?;
        let width = if self.dialect == Dialect::Dpo70k && dpo70k_class.starts_with("GLI") {
            let p = "TRIGger:A:PULse:GLItch";
            let polarity = self.read_polarity(&format!("{p}:POLarity?")).await?;
            let accept = self.q(&format!("{p}:TRIGIF?")).await?.starts_with("ACC");
            let w = self.f(&format!("{p}:WIDth?")).await?;
            let width = if accept {
                TimeCondition::LessThan(w)
            } else {
                TimeCondition::GreaterThan(w)
            };
            (polarity, width)
        } else {
            let p = self.trig_prefix(Kind::Width);
            let polarity = self.read_polarity(&format!("{p}:POLarity?")).await?;
            let when = self.q(&format!("{p}:WHEn?")).await?;
            let single = match self.dialect {
                Dialect::Modern => "LOWLimit",
                _ => "WIDth",
            };
            let width = if when.starts_with("LESS") {
                TimeCondition::LessThan(self.f(&format!("{p}:{single}?")).await?)
            } else if when.starts_with("MORE") || when.starts_with("GREATER") {
                TimeCondition::GreaterThan(self.f(&format!("{p}:{single}?")).await?)
            } else if when.starts_with("WIT") || when.starts_with("OUT") {
                let min = self.f(&format!("{p}:LOWLimit?")).await?;
                let max = self.f(&format!("{p}:HIGHLimit?")).await?;
                if when.starts_with("WIT") {
                    TimeCondition::Within { min, max }
                } else {
                    TimeCondition::Outside { min, max }
                }
            } else {
                return Err(self
                    .info
                    .unsupported("reading pulse-width conditions other than <, >, range"));
            };
            (polarity, width)
        };
        let level = self.read_level(source).await?;
        Ok(Trigger::PulseWidth(PulseWidthTrigger {
            source,
            level,
            polarity: width.0,
            width: width.1,
        }))
    }

    async fn read_runt(&mut self) -> Result<Trigger> {
        let source = self.read_trig_source(Kind::Runt).await?;
        let p = self.trig_prefix(Kind::Runt);
        let polarity = self.read_polarity(&format!("{p}:POLarity?")).await?;
        let when = self.q(&format!("{p}:WHEn?")).await?;
        let width = if when.starts_with("OCC") {
            None
        } else if when.starts_with("LESS") {
            Some(TimeCondition::LessThan(
                self.f(&format!("{p}:WIDth?")).await?,
            ))
        } else if when.starts_with("MORE") || when.starts_with("WIDER") {
            Some(TimeCondition::GreaterThan(
                self.f(&format!("{p}:WIDth?")).await?,
            ))
        } else {
            return Err(self
                .info
                .unsupported("reading runt conditions other than any, <, >"));
        };
        let (low, high) = self.read_band(Kind::Runt, source).await?;
        Ok(Trigger::Runt(RuntTrigger {
            source,
            low,
            high,
            polarity,
            width,
        }))
    }

    async fn read_timeout(&mut self) -> Result<Trigger> {
        let source = self.read_trig_source(Kind::Timeout).await?;
        let p = self.trig_prefix(Kind::Timeout);
        let cmd = format!("{p}:POLarity?");
        let s = self.q(&cmd).await?;
        let state = if s.starts_with("STAYSH") {
            LevelState::High
        } else if s.starts_with("STAYSL") {
            LevelState::Low
        } else if s.starts_with("EIT") {
            LevelState::Either
        } else {
            return Err(parse_err(&cmd, &s));
        };
        let time = self.f(&format!("{p}:TIMe?")).await?;
        let level = self.read_level(source).await?;
        Ok(Trigger::Timeout(TimeoutTrigger {
            source,
            level,
            state,
            time,
        }))
    }

    async fn read_window(&mut self) -> Result<Trigger> {
        let source = self.read_trig_source(Kind::Window).await?;
        let p = self.trig_prefix(Kind::Window);
        let when = match self.dialect {
            Dialect::Dpo70k => "EVENT",
            _ => "WHEn",
        };
        let s = self.q(&format!("{p}:{when}?")).await?;
        let condition = if s.starts_with("ENTER") {
            WindowCondition::Enter
        } else if s.starts_with("EXIT") {
            WindowCondition::Exit
        } else {
            return Err(self
                .info
                .unsupported("reading window conditions with a time limit"));
        };
        let (low, high) = self.read_band(Kind::Window, source).await?;
        Ok(Trigger::Window(WindowTrigger {
            source,
            low,
            high,
            condition,
        }))
    }

    async fn read_slew(&mut self) -> Result<Trigger> {
        let source = self.read_trig_source(Kind::Slew).await?;
        let p = self.trig_prefix(Kind::Slew);
        let slope = match self.read_polarity(&format!("{p}:POLarity?")).await? {
            Polarity::Positive => Slope::Rising,
            Polarity::Negative => Slope::Falling,
            Polarity::Either => Slope::Either,
        };
        let when = self.q(&format!("{p}:WHEn?")).await?;
        let delta = if self.dialect == Dialect::Dpo70k {
            "DELTATime"
        } else {
            "DELTatime"
        };
        let time = if when.starts_with("FAST") {
            TimeCondition::LessThan(self.f(&format!("{p}:{delta}?")).await?)
        } else if when.starts_with("SLOW") {
            TimeCondition::GreaterThan(self.f(&format!("{p}:{delta}?")).await?)
        } else {
            return Err(self
                .info
                .unsupported("reading transition conditions other than faster/slower"));
        };
        let (low, high) = self.read_band(Kind::Slew, source).await?;
        Ok(Trigger::SlewRate(SlewRateTrigger {
            source,
            low,
            high,
            slope,
            time,
        }))
    }

    async fn read_edge(&mut self) -> Result<Trigger> {
        let s = self.q("TRIGger:A:EDGE:SOUrce?").await?;
        let source = parse_trigger_source(&s).ok_or_else(|| {
            self.info
                .unsupported("reading trigger sources other than CH/D/AUX/LINE")
        })?;
        let slope = self.q("TRIGger:A:EDGE:SLOpe?").await?;
        let slope = match slope.as_str() {
            _ if slope.starts_with("RIS") => Slope::Rising,
            _ if slope.starts_with("FALL") => Slope::Falling,
            _ if slope.starts_with("EIT") => Slope::Either,
            _ => return Err(parse_err("TRIGger:A:EDGE:SLOpe?", &slope)),
        };
        let level = self.read_level(source).await?;
        let c = self.q("TRIGger:A:EDGE:COUPling?").await?;
        let coupling = match c.as_str() {
            "DC" => Some(TriggerCoupling::Dc),
            "AC" => Some(TriggerCoupling::Ac),
            _ if c.starts_with("HFR") => Some(TriggerCoupling::HfReject),
            _ if c.starts_with("LFR") => Some(TriggerCoupling::LfReject),
            _ if c.starts_with("NOISE") => Some(TriggerCoupling::NoiseReject),
            _ => None,
        };
        Ok(Trigger::Edge(EdgeTrigger {
            source,
            level,
            slope,
            coupling,
        }))
    }

    /// Smallest holdoff: 0 s on the modern scopes [m456 93807, m2 39492],
    /// 20 ns on MDO3 and TBS [mdo3 43788, tbs 8092].
    fn min_holdoff(&self) -> f64 {
        match self.dialect {
            Dialect::Mdo3 | Dialect::Tbs => 20e-9,
            _ => 0.0,
        }
    }

    /// `HOLDoff:BY` exists: 4/5/6 and 7 Series `{TIMe|RANDom|USER}`
    /// [m456 93777], DPO70000 `{TIMe|DEFAult|RANDom|AUTO}` [d70k 63914].
    fn holdoff_by(&self) -> bool {
        matches!(
            self.info.family,
            Family::Mso456 | Family::Dpo7 | Family::Dpo70000
        )
    }

    fn check_math_number(&self, n: u8) -> Result<()> {
        let ok = match self.dialect {
            Dialect::Mdo3 | Dialect::Tbs => n == 1,
            // MATH<x>, x 1..4 [d70k 32146].
            Dialect::Dpo70k => (1..=4).contains(&n),
            Dialect::Modern => n >= 1,
        };
        if ok {
            Ok(())
        } else {
            Err(self.invalid(format_args!("MATH{n} does not exist")))
        }
    }

    /// Operand of a math definition: channels on the TBS [tbs 5830],
    /// channels and REF1..4 on the MDO3 (dual math) [mdo3 21054], channels,
    /// math and references on the others [m456 39371, d70k 32146].
    fn math_operand(&self, s: Source) -> Result<String> {
        match (self.dialect, s) {
            (_, Source::Channel(n)) => {
                self.info.check_channel(n)?;
                Ok(format!("CH{n}"))
            }
            (Dialect::Mdo3, Source::Reference(n @ 1..=4)) => Ok(format!("REF{n}")),
            (Dialect::Modern | Dialect::Dpo70k, Source::Math(n) | Source::Reference(n))
                if n >= 1 =>
            {
                Ok(s.to_string())
            }
            (_, other) => Err(self.invalid(format_args!("{other} cannot be a math operand"))),
        }
    }

    /// `MATH` (MDO3, TBS) or `MATH<n>` in `SELect:`/`DATa:SOUrce`.
    fn math_name(&self, n: u8) -> String {
        match self.dialect {
            Dialect::Mdo3 | Dialect::Tbs => "MATH".into(),
            _ => format!("MATH{n}"),
        }
    }

    /// The commands defining math `n` as `f`; nothing is sent.
    fn math_cmds(&self, n: u8, f: &MathFunction) -> Result<Vec<String>> {
        let d = self.dialect;
        if let MathFunction::Fft(c) = f {
            let src = self.math_operand(c.source)?;
            if c.center.is_some() || c.span.is_some() {
                // The span follows the sample rate, the centre the span.
                return Err(self
                    .info
                    .unsupported("FFT centre and span (set by the timebase)"));
            }
            let window = match c.window {
                None => None,
                Some(w) => Some(
                    fft_window(d, w)
                        .ok_or_else(|| self.invalid(format_args!("no {w:?} FFT window")))?,
                ),
            };
            // Modern: dBm into 50 Ω only [m456 39449]; MDO3: dBV [mdo3 21441].
            let unit = match c.unit.map(|u| (u, d == Dialect::Modern)) {
                None => None,
                Some((SpectrumUnit::Linear, _)) => Some("LINEAr"),
                Some((SpectrumUnit::Dbm, true)) => Some("DBM"),
                Some((SpectrumUnit::Dbv, false)) => Some("DB"),
                Some((u, _)) => return Err(self.invalid(format_args!("no {u:?} FFT unit"))),
            };
            let (p, display) = match d {
                Dialect::Modern => (
                    format!("MATH:MATH{n}"),
                    format!("DISplay:WAVEView1:MATH:MATH{n}:STATE ON"),
                ),
                _ => ("MATH".to_string(), "SELect:MATH ON".to_string()),
            };
            let mut cmds = vec![format!("{p}:TYPe FFT")];
            match d {
                // [m456 39770, 39371]
                Dialect::Modern => cmds.push(format!("{p}:SOUrce1 {src}")),
                // [mdo3 21502, 21004]
                _ => cmds.push(format!("{p}:DEFine \"FFT({src})\"")),
            }
            if let Some(w) = window {
                cmds.push(format!("{p}:SPECTral:WINdow {w}"));
            }
            if let Some(u) = unit {
                cmds.push(format!("{p}:SPECTral:MAG {u}"));
            }
            cmds.push(display);
            return Ok(cmds);
        }
        let (a, op, b) = arith(f).ok_or_else(|| self.invalid("unknown math function"))?;
        let (a, b) = (self.math_operand(a)?, self.math_operand(b)?);
        Ok(match d {
            Dialect::Modern => {
                let func = match op {
                    '+' => "ADD",
                    '-' => "SUBtract",
                    '*' => "MULTiply",
                    _ => "DIVide",
                };
                let p = format!("MATH:MATH{n}");
                vec![
                    format!("{p}:TYPe BASic"),
                    format!("{p}:SOUrce1 {a}"),
                    format!("{p}:SOUrce2 {b}"),
                    format!("{p}:FUNCtion {func}"),
                    format!("DISplay:WAVEView1:MATH:MATH{n}:STATE ON"),
                ]
            }
            Dialect::Mdo3 => vec![
                "MATH:TYPe DUAL".into(),
                format!("MATH:DEFine \"{a}{op}{b}\""),
                "SELect:MATH ON".into(),
            ],
            Dialect::Tbs if op == '/' => {
                return Err(self.invalid("math has no division (+, -, * only)"));
            }
            Dialect::Tbs => vec![
                format!("MATH:DEFINE \"{a}{op}{b}\""),
                "SELect:MATH ON".into(),
            ],
            Dialect::Dpo70k => vec![
                format!("MATH{n}:DEFine \"{a}{op}{b}\""),
                format!("SELect:MATH{n} ON"),
            ],
        })
    }

    /// Reference numbers: REF1..4 on MDO3 [mdo3 31340] and DPO70000
    /// [d70k 37233], REF1..2 on the TBS [tbs 3587], `REF<x>` ≥ 1 on the
    /// modern scopes.
    fn check_reference(&self, r: u8) -> Result<()> {
        let ok = match self.dialect {
            Dialect::Mdo3 | Dialect::Dpo70k => (1..=4).contains(&r),
            Dialect::Tbs => (1..=2).contains(&r),
            Dialect::Modern => r >= 1,
        };
        if ok {
            Ok(())
        } else {
            Err(self.invalid(format_args!("REF{r} does not exist")))
        }
    }

    /// `DATa:SOUrce` of `source`, refusing a channel that is switched off:
    /// `WFMOutpre?` queries time out for a source that is not shown.
    async fn waveform_source(&mut self, source: Source) -> Result<String> {
        let src = self.data_source(source)?;
        if let Source::Channel(n) = source
            && !self.flag(&format!("SELect:CH{n}?")).await?
        {
            return Err(Error::InvalidArgument(format!("{source} is switched off")));
        }
        Ok(src)
    }

    /// Transfer the record of `src` with `CURVe?` and scale it. Digital
    /// channels: `DATa:WIDth 1` gives the state in the LSB [m456 27056];
    /// values are 0.0/1.0.
    async fn read_curve(&mut self, source: Source, src: &str) -> Result<Waveform> {
        let record = self
            .f(&format!("{}?", self.record_length_cmd()))
            .await?
            .round() as u64;
        let d = self.dialect;
        let digital = matches!(source, Source::Digital(_));

        self.w(&format!("DATa:SOUrce {src}")).await?;
        match d {
            Dialect::Modern | Dialect::Mdo3 => {
                self.w("DATa:ENCdg RIBinary").await?;
                self.w(if digital {
                    "DATa:WIDth 1"
                } else {
                    "DATa:WIDth 2"
                })
                .await?;
            }
            Dialect::Dpo70k => {
                self.w("DATa:ENCdg RIBinary").await?;
                self.w("WFMOutpre:BYT_Nr 2").await?;
            }
            Dialect::Tbs => {
                self.w("WFMOutpre:ENCdg BINary").await?;
                self.w("WFMOutpre:BN_Fmt RI").await?;
                self.w("DATa:WIDth 1").await?;
            }
        }
        self.w("DATa:STARt 1").await?;
        self.w(&format!("DATa:STOP {record}")).await?;

        let width = self.f("WFMOutpre:BYT_Nr?").await?.round() as usize;
        let fmt = self.q("WFMOutpre:BN_Fmt?").await?;
        let format = match fmt.as_str() {
            "RI" => PointFormat::SignedInt,
            "RP" => PointFormat::UnsignedInt,
            "FP" => PointFormat::Float,
            _ => return Err(parse_err("WFMOutpre:BN_Fmt?", &fmt)),
        };
        // The TBS has no byte order setting; with 1-byte points it does not matter.
        let msb_first = d == Dialect::Tbs || self.q("WFMOutpre:BYT_Or?").await?.starts_with("MSB");
        let points = self.f("WFMOutpre:NR_Pt?").await?.round() as usize;
        let x_incr = self.f("WFMOutpre:XINcr?").await?;
        let x_zero = self.f("WFMOutpre:XZEro?").await?;
        let pt_off = if d == Dialect::Tbs {
            0.0
        } else {
            self.f("WFMOutpre:PT_Off?").await?
        };
        let (y_mult, y_off, y_zero) = if digital {
            (1.0, 0.0, 0.0)
        } else {
            (
                self.f("WFMOutpre:YMUlt?").await?,
                self.f("WFMOutpre:YOFf?").await?,
                self.f("WFMOutpre:YZEro?").await?,
            )
        };

        let block = self.t.query_block("CURVe?").await?;
        if block.len() != points * width {
            return Err(Error::Transport(lxi_transport::Error::Parse(format!(
                "CURVe? returned {} bytes, preamble announced {points} points of {width} bytes",
                block.len()
            ))));
        }
        let values = decode_points(&block, width, format, msb_first)?
            .into_iter()
            .map(|raw| {
                if digital {
                    (raw as i64 & 1) as f64
                } else {
                    (raw - y_off) * y_mult + y_zero
                }
            })
            .collect();
        Ok(Waveform {
            source,
            t0: x_zero - pt_off * x_incr,
            dt: x_incr,
            values,
        })
    }
}

/// Non-edge trigger types.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Kind {
    Width,
    Runt,
    Timeout,
    Window,
    Slew,
}

impl Kind {
    fn feature(self) -> Feature {
        match self {
            Self::Width => Feature::PulseWidthTrigger,
            Self::Runt => Feature::RuntTrigger,
            Self::Timeout => Feature::TimeoutTrigger,
            Self::Window => Feature::WindowTrigger,
            Self::Slew => Feature::SlewRateTrigger,
        }
    }

    fn name(self) -> &'static str {
        self.feature().name()
    }
}

/// 4/5/6 Series `D<n>` → (`CH<x>`, bit), see [`Tek::digital_name`].
fn flex_digital(n: u8) -> (u8, u8) {
    (n / 8 + 1, n % 8)
}

fn check_time(c: &TimeCondition) -> std::result::Result<(), String> {
    let ok = |t: f64| t > 0.0 && t.is_finite();
    let good = match *c {
        TimeCondition::LessThan(t) | TimeCondition::GreaterThan(t) => ok(t),
        TimeCondition::Within { min, max } | TimeCondition::Outside { min, max } => {
            ok(min) && ok(max) && min < max
        }
    };
    if good {
        Ok(())
    } else {
        Err(format!("invalid time condition {c:?}"))
    }
}

fn check_band(low: f64, high: f64) -> std::result::Result<(), String> {
    if low < high {
        Ok(())
    } else {
        Err(format!(
            "lower level {low} V must be below upper level {high} V"
        ))
    }
}

fn range_cmds(p: &str, when: &str, min: f64, max: f64) -> [String; 3] {
    [
        format!("{p}:WHEn {when}"),
        format!("{p}:LOWLimit {min}"),
        format!("{p}:HIGHLimit {max}"),
    ]
}

/// `POSitive`/`NEGative`/`EITher` (DPO70000 `POSITIVe`/`NEGAtive`).
fn parse_polarity(s: &str) -> Option<Polarity> {
    if s.starts_with("POS") {
        Some(Polarity::Positive)
    } else if s.starts_with("NEG") {
        Some(Polarity::Negative)
    } else if s.starts_with("EIT") {
        Some(Polarity::Either)
    } else {
        None
    }
}

/// Trigger source answer: `CH2`, `CH2_D3` (4/5/6: D11), `DCH1_D3`, `D3`,
/// `AUX`/`AUXILIARY`, `LINE`.
fn parse_trigger_source(s: &str) -> Option<TriggerSource> {
    if let Some(bit) = s.strip_prefix("DCH1_D") {
        return bit.parse().ok().map(TriggerSource::Digital);
    }
    if let Some(rest) = s.strip_prefix("CH") {
        if let Some((ch, bit)) = rest.split_once("_D") {
            let ch: u8 = ch.parse().ok()?;
            let bit: u8 = bit.parse().ok()?;
            let n = ch.checked_sub(1)?.checked_mul(8)?.checked_add(bit)?;
            return Some(TriggerSource::Digital(n));
        }
        return rest.parse().ok().map(TriggerSource::Channel);
    }
    if let Some(n) = s.strip_prefix('D') {
        return n.parse().ok().map(TriggerSource::Digital);
    }
    if s.starts_with("AUX") {
        return Some(TriggerSource::External);
    }
    if s.starts_with("LINE") {
        return Some(TriggerSource::Line);
    }
    None
}

/// `(a, op, b)` of an arithmetic math function.
fn arith(f: &MathFunction) -> Option<(Source, char, Source)> {
    match *f {
        MathFunction::Add(a, b) => Some((a, '+', b)),
        MathFunction::Subtract(a, b) => Some((a, '-', b)),
        MathFunction::Multiply(a, b) => Some((a, '*', b)),
        MathFunction::Divide(a, b) => Some((a, '/', b)),
        MathFunction::Fft(_) => None,
    }
}

/// `MATH:MATH<x>:SPECTral:WINdow` arguments [m456 39662] and MDO3's
/// `MATH:SPECTral:WINdow` [mdo3 21459]. Both have Blackman-Harris, not
/// Blackman; the MDO3 has no flat top.
fn fft_window(d: Dialect, w: FftWindow) -> Option<&'static str> {
    let modern = d == Dialect::Modern;
    match w {
        FftWindow::Rectangular if modern => Some("RECTANGular"),
        FftWindow::Rectangular => Some("RECTangular"),
        FftWindow::Hann if modern => Some("HANNing"),
        FftWindow::Hann => Some("HANning"),
        FftWindow::Hamming if modern => Some("HAMMing"),
        FftWindow::Hamming => Some("HAMming"),
        FftWindow::FlatTop if modern => Some("FLATTOP2"),
        FftWindow::BlackmanHarris if modern => Some("BLACKMANHarris"),
        FftWindow::BlackmanHarris => Some("BLAckmanharris"),
        FftWindow::FlatTop | FftWindow::Blackman => None,
    }
}

/// `SPECTral:WINdow?` answer; `None` for windows the API has no variant for.
fn parse_fft_window(s: &str) -> Option<FftWindow> {
    if s.starts_with("RECT") {
        Some(FftWindow::Rectangular)
    } else if s.starts_with("HAN") {
        Some(FftWindow::Hann)
    } else if s.starts_with("HAM") {
        Some(FftWindow::Hamming)
    } else if s.starts_with("FLATTOP") {
        Some(FftWindow::FlatTop)
    } else if s.starts_with("BLA") {
        Some(FftWindow::BlackmanHarris)
    } else {
        None
    }
}

/// `SPECTral:MAG?`: `LINEAR`, `DB` (MDO3, dBV) or `DBM` (modern).
fn parse_spectrum_unit(s: &str) -> Option<SpectrumUnit> {
    if s.starts_with("LIN") {
        Some(SpectrumUnit::Linear)
    } else if s.starts_with("DBM") {
        Some(SpectrumUnit::Dbm)
    } else if s.starts_with("DB") {
        Some(SpectrumUnit::Dbv)
    } else {
        None
    }
}

/// Waveform name `CH1`, `MATH2`, `MATH` (= MATH1), `REF3`.
fn parse_wfm(s: &str) -> Option<Source> {
    if let Some(n) = s.strip_prefix("CH") {
        n.parse().ok().map(Source::Channel)
    } else if let Some(n) = s.strip_prefix("MATH") {
        if n.is_empty() {
            Some(Source::Math(1))
        } else {
            n.parse().ok().map(Source::Math)
        }
    } else if let Some(n) = s.strip_prefix("REF") {
        n.parse().ok().map(Source::Reference)
    } else {
        None
    }
}

/// Math expression `"CH1+CH2"` or `"FFT( CH1 )"` → its parts; `None` for
/// anything else (advanced math).
fn parse_math_expr(s: &str) -> Option<MathExpr> {
    let e: String = s
        .trim()
        .trim_matches('"')
        .chars()
        .filter(|c| !c.is_whitespace())
        .collect::<String>()
        .to_ascii_uppercase();
    if let Some(inner) = e.strip_prefix("FFT(").and_then(|r| r.strip_suffix(')')) {
        return parse_wfm(inner).map(MathExpr::Fft);
    }
    let pos = e.find(['+', '-', '*', '/']).filter(|&p| p > 0)?;
    let (a, b) = (parse_wfm(&e[..pos])?, parse_wfm(&e[pos + 1..])?);
    Some(MathExpr::Arith(match &e[pos..=pos] {
        "+" => MathFunction::Add(a, b),
        "-" => MathFunction::Subtract(a, b),
        "*" => MathFunction::Multiply(a, b),
        _ => MathFunction::Divide(a, b),
    }))
}

#[derive(Debug, PartialEq)]
enum MathExpr {
    Arith(MathFunction),
    Fft(Source),
}

fn parse_err(what: &str, got: &str) -> Error {
    Error::Transport(lxi_transport::Error::Parse(format!(
        "{what}: unexpected '{got}'"
    )))
}

fn on_off(b: bool) -> &'static str {
    if b { "ON" } else { "OFF" }
}

/// `1`/`0`/`ON`/`OFF` answer.
fn parse_flag(s: &str) -> Option<bool> {
    match s {
        "1" | "ON" => Some(true),
        "0" | "OFF" => Some(false),
        _ => s.parse::<f64>().ok().map(|v| v != 0.0),
    }
}

/// `ALLEv?` answer `110,"Command header error; FOO",420,"..."` → events.
fn parse_events(s: &str) -> Vec<(i32, String)> {
    let mut events = Vec::new();
    let mut rest = s.trim();
    while !rest.is_empty() {
        let Some((code, tail)) = rest.split_once(',') else {
            break;
        };
        let Ok(code) = code.trim().trim_start_matches(',').trim().parse::<i32>() else {
            break;
        };
        let tail = tail.trim_start();
        let Some(tail) = tail.strip_prefix('"') else {
            events.push((code, String::new()));
            break;
        };
        let (msg, after) = tail.split_once('"').unwrap_or((tail, ""));
        events.push((code, msg.trim().trim_end_matches(';').trim().to_string()));
        rest = after.trim_start().trim_start_matches(',');
    }
    events
}

/// Event codes 0 and 1 mean "no events"; 4xx are status events (power on,
/// operation complete), 5xx/6xx warnings. Everything else is an error.
fn is_error_event(code: i32) -> bool {
    !matches!(code, 0 | 1 | 400..=699)
}

/// Run state from `ACQuire:STATE?`: `0` (or `OFF`/`STOP`) means stopped.
fn acquisition_stopped(s: &str) -> bool {
    matches!(s, "0" | "OFF") || s.starts_with("STOP")
}

/// `CH<x>:BANdwidth?` answer: a frequency (modern scopes always report the
/// realised bandwidth, also when unlimited), `FULl` or `TWEnty`.
fn parse_bandwidth(s: &str) -> Option<BandwidthLimit> {
    if s.starts_with("FUL") {
        Some(BandwidthLimit::Full)
    } else if s.starts_with("TWE") {
        Some(BandwidthLimit::Hz(20e6))
    } else {
        s.parse().ok().map(BandwidthLimit::Hz)
    }
}

/// `CH<x>:TERmination?` answer: `50.0E+0` / `1.0E+6`, or `FIFTY`/`MEG`.
fn parse_termination(s: &str) -> Option<Impedance> {
    if s.starts_with("FIF") {
        return Some(Impedance::FiftyOhm);
    }
    if s.starts_with("MEG") {
        return Some(Impedance::OneMegohm);
    }
    let ohm: f64 = s.parse().ok()?;
    Some(if ohm < 1000.0 {
        Impedance::FiftyOhm
    } else {
        Impedance::OneMegohm
    })
}

/// Measurement name for `MEASUrement:ADDMEAS` (modern) or
/// `MEASUrement:IMMed:TYPe` (legacy).
fn measurement_cmd(dialect: Dialect, m: Measurement) -> &'static str {
    let modern = dialect == Dialect::Modern;
    match m {
        Measurement::Frequency => "FREQUENCY",
        Measurement::Period => "PERIOD",
        Measurement::PeakToPeak => "PK2PK",
        Measurement::Amplitude => "AMPLITUDE",
        Measurement::Maximum => "MAXIMUM",
        Measurement::Minimum => "MINIMUM",
        Measurement::Top if modern => "TOP",
        Measurement::Top => "HIGH",
        Measurement::Base if modern => "BASE",
        Measurement::Base => "LOW",
        Measurement::Mean => "MEAN",
        Measurement::Rms => "RMS",
        Measurement::RiseTime if modern => "RISETIME",
        Measurement::RiseTime => "RISE",
        Measurement::FallTime if modern => "FALLTIME",
        Measurement::FallTime => "FALL",
        Measurement::PositiveWidth => "PWIDTH",
        Measurement::NegativeWidth => "NWIDTH",
        Measurement::PositiveDutyCycle => "PDUTY",
        Measurement::Overshoot => "POVERSHOOT",
        Measurement::Undershoot => "NOVERSHOOT",
    }
}

/// `MEASUrement:LIST?` answer `MEAS1,MEAS3` (or `NONE`) → numbers.
fn parse_meas_list(s: &str) -> BTreeSet<u32> {
    parse_name_list(s, "MEAS")
}

/// `<prefix>1,<prefix>3` (or `NONE`) → numbers; `MATH:LIST?` [m456 37927].
fn parse_name_list(s: &str, prefix: &str) -> BTreeSet<u32> {
    s.split(',')
        .filter_map(|m| m.trim().strip_prefix(prefix)?.parse().ok())
        .collect()
}

/// `*SAV`/`*RCL` locations 1..10 [mdo3 30894, tbs 7355, d70k 37089].
fn check_slot(slot: u8) -> std::result::Result<(), String> {
    if (1..=10).contains(&slot) {
        Ok(())
    } else {
        Err(format!("setup slot {slot} (1..10)"))
    }
}

/// Binary point format announced by `WFMOutpre:BN_Fmt?`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum PointFormat {
    SignedInt,
    UnsignedInt,
    Float,
}

/// Decode `CURVe?` block data into raw point values (digitising levels, or
/// volts for float data).
fn decode_points(
    data: &[u8],
    width: usize,
    format: PointFormat,
    msb_first: bool,
) -> Result<Vec<f64>> {
    let bad = |msg: String| Error::Transport(lxi_transport::Error::Parse(msg));
    if width == 0 || !data.len().is_multiple_of(width) {
        return Err(bad(format!(
            "CURVe?: {} bytes is not a multiple of {width}-byte points",
            data.len()
        )));
    }
    let point = |b: &[u8]| -> Result<f64> {
        let mut bytes = [0u8; 8];
        let n = b.len();
        // Assemble big-endian into the low bytes.
        for (i, byte) in b.iter().enumerate() {
            let pos = if msb_first { i } else { n - 1 - i };
            bytes[8 - n + pos] = *byte;
        }
        let raw = u64::from_be_bytes(bytes);
        Ok(match (format, n) {
            (PointFormat::Float, 4) => f32::from_bits(raw as u32) as f64,
            // Modern math waveforms are 8-byte doubles [m456 27071].
            (PointFormat::Float, 8) => f64::from_bits(raw),
            (PointFormat::Float, _) => return Err(bad(format!("{n}-byte floating point data"))),
            (PointFormat::UnsignedInt, _) => raw as f64,
            (PointFormat::SignedInt, 1) => raw as u8 as i8 as f64,
            (PointFormat::SignedInt, 2) => raw as u16 as i16 as f64,
            (PointFormat::SignedInt, 4) => raw as u32 as i32 as f64,
            (PointFormat::SignedInt, _) => raw as i64 as f64,
        })
    };
    data.chunks_exact(width).map(point).collect()
}

#[async_trait]
impl<T: ScpiTransport> Oscilloscope for Tek<T> {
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
        self.w("ACQuire:STOPAfter RUNSTop").await?;
        self.w("ACQuire:STATE RUN").await
    }

    async fn stop(&mut self) -> Result<()> {
        self.opc_armed = false;
        self.w("ACQuire:STATE STOP").await
    }

    async fn single(&mut self) -> Result<()> {
        // Reading *ESR? clears it, so bit 0 afterwards belongs to this *OPC.
        self.opc_armed = false;
        self.read_esr().await?;
        self.w("ACQuire:STOPAfter SEQuence").await?;
        self.w("ACQuire:STATE RUN").await?;
        self.w("*OPC").await?;
        self.opc_armed = true;
        self.opc_seen = false;
        Ok(())
    }

    async fn run_state(&mut self) -> Result<RunState> {
        let s = self.q("ACQuire:STATE?").await?;
        Ok(if acquisition_stopped(&s) {
            RunState::Stopped
        } else {
            RunState::Running
        })
    }

    async fn force_trigger(&mut self) -> Result<()> {
        self.w("TRIGger FORCe").await
    }

    /// After [`single`](Oscilloscope::single): poll `*ESR?` for the
    /// operation-complete bit. Otherwise poll `ACQuire:STATE?` until 0.
    async fn wait_for_acquisition(&mut self, timeout: Duration) -> Result<()> {
        if !self.opc_armed {
            return self
                .poll("ACQuire:STATE?", timeout, acquisition_stopped)
                .await;
        }
        let deadline = tokio::time::Instant::now() + timeout;
        loop {
            if self.opc_seen {
                self.opc_armed = false;
                self.opc_seen = false;
                return Ok(());
            }
            if tokio::time::Instant::now() >= deadline {
                return Err(Error::AcquisitionTimeout(timeout));
            }
            self.read_esr().await?;
            if !self.opc_seen {
                tokio::time::sleep(POLL).await;
            }
        }
    }

    // ---- Vertical -------------------------------------------------------

    /// `offset` also sets `CH<x>:POSition 0` (see the module docs). The
    /// instrument rounds a bandwidth limit to the nearest filter it has.
    async fn configure_channel(&mut self, ch: u8, c: &ChannelConfig) -> Result<()> {
        self.info.reject_current_sense(c)?;
        self.info.check_channel(ch)?;
        let d = self.dialect;
        let family = self.info.family;
        // Validate everything before sending anything.
        let coupling = match c.coupling {
            None => None,
            Some(Coupling::Dc) => Some("DC"),
            Some(Coupling::Ac) => Some("AC"),
            Some(Coupling::Ground) if d == Dialect::Dpo70k => Some("GND"),
            Some(Coupling::Ground) => {
                return Err(Error::InvalidArgument(format!(
                    "{family} has no ground coupling"
                )));
            }
        };
        let termination = match c.impedance {
            None => None,
            Some(Impedance::OneMegohm) if d == Dialect::Tbs => None, // the only input
            Some(Impedance::FiftyOhm) if d == Dialect::Tbs => {
                return Err(Error::InvalidArgument(
                    "the TBS2000B has no 50 Ω input".into(),
                ));
            }
            Some(Impedance::FiftyOhm) => Some("50"),
            Some(Impedance::OneMegohm) => Some("1.0E+6"),
        };
        let bandwidth = match c.bandwidth {
            None => None,
            Some(BandwidthLimit::Full) => Some("FULl".to_string()),
            Some(BandwidthLimit::Hz(hz)) if hz > 0.0 => Some(format!("{hz}")),
            Some(BandwidthLimit::Hz(hz)) => {
                return Err(Error::InvalidArgument(format!("bandwidth {hz} Hz")));
            }
        };
        if let Some(a) = c.probe_attenuation {
            if family == Family::Mso2 {
                return Err(self
                    .info
                    .unsupported("probe attenuation (no CH<x>:PRObe:GAIN?)"));
            }
            if a <= 0.0 {
                return Err(Error::InvalidArgument(format!("probe attenuation {a}")));
            }
        }

        if let Some(on) = c.enabled {
            self.w(&format!("SELect:CH{ch} {}", on_off(on))).await?;
        }
        // Attenuation first: the scale is given at the probe tip.
        if let Some(a) = c.probe_attenuation {
            match d {
                Dialect::Modern | Dialect::Dpo70k => {
                    let gain = self.f(&format!("CH{ch}:PRObe:GAIN?")).await?;
                    self.w(&format!("CH{ch}:PROBEFunc:EXTAtten {}", a * gain))
                        .await?;
                }
                Dialect::Mdo3 | Dialect::Tbs => {
                    self.w(&format!("CH{ch}:PRObe:GAIN {}", 1.0 / a)).await?
                }
            }
        }
        if let Some(cmd) = coupling {
            self.w(&format!("CH{ch}:COUPling {cmd}")).await?;
        }
        if let Some(t) = termination {
            self.w(&format!("CH{ch}:TERmination {t}")).await?;
        }
        if let Some(s) = c.scale {
            self.w(&format!("CH{ch}:SCAle {s}")).await?;
        }
        if let Some(o) = c.offset {
            self.w(&format!("CH{ch}:POSition 0")).await?;
            self.w(&format!("CH{ch}:OFFSet {o}")).await?;
        }
        if let Some(b) = bandwidth {
            self.w(&format!("CH{ch}:BANdwidth {b}")).await?;
        }
        self.check().await
    }

    /// `bandwidth` is the realised bandwidth the modern scopes report (also
    /// when unlimited, so never [`BandwidthLimit::Full`] there).
    /// `impedance` is `None` on the TBS2000B (1 MΩ only, not queryable) and
    /// for DC-reject coupling `coupling` is `None`. `probe_attenuation` is
    /// `None` on the 2 Series MSO.
    async fn channel(&mut self, ch: u8) -> Result<ChannelConfig> {
        self.info.check_channel(ch)?;
        let enabled = self.flag(&format!("SELect:CH{ch}?")).await?;
        let scale = self.f(&format!("CH{ch}:SCAle?")).await?;
        let offset = self.f(&format!("CH{ch}:OFFSet?")).await?;
        let position = self.f(&format!("CH{ch}:POSition?")).await?;
        let coup = self.q(&format!("CH{ch}:COUPling?")).await?;
        let coupling = match coup.as_str() {
            "DC" => Some(Coupling::Dc),
            "AC" => Some(Coupling::Ac),
            "GND" => Some(Coupling::Ground),
            _ if coup.starts_with("DCR") => None,
            _ => return Err(parse_err("CH:COUPling?", &coup)),
        };
        let impedance = if self.dialect == Dialect::Tbs {
            None
        } else {
            let t = self.q(&format!("CH{ch}:TERmination?")).await?;
            Some(parse_termination(&t).ok_or_else(|| parse_err("CH:TERmination?", &t))?)
        };
        let band = self.q(&format!("CH{ch}:BANdwidth?")).await?;
        let bandwidth = parse_bandwidth(&band).ok_or_else(|| parse_err("CH:BANdwidth?", &band))?;
        let probe_attenuation = self.probe_attenuation(ch).await?;
        Ok(ChannelConfig {
            enabled: Some(enabled),
            scale: Some(scale),
            offset: Some(offset - position * scale),
            coupling,
            impedance,
            bandwidth: Some(bandwidth),
            probe_attenuation,
            current_sense: None,
        })
    }

    // ---- Horizontal and acquisition --------------------------------------

    /// `delay` switches delay mode on (`HORizontal:DELay:MODe ON`).
    async fn configure_timebase(&mut self, c: &TimebaseConfig) -> Result<()> {
        if let Some(s) = c.scale {
            self.w(&format!("{} {s}", self.hscale())).await?;
        }
        if let Some(delay) = c.delay {
            let shift = self.delay_reference_shift(c.scale).await?;
            self.w("HORizontal:DELay:MODe ON").await?;
            self.w(&format!("HORizontal:DELay:TIMe {}", delay - shift))
                .await?;
        }
        self.check().await
    }

    async fn timebase(&mut self) -> Result<TimebaseConfig> {
        let scale = self.f(&format!("{}?", self.hscale())).await?;
        let delay = if self.flag("HORizontal:DELay:MODe?").await? {
            let time = self.f("HORizontal:DELay:TIMe?").await?;
            time + self.delay_reference_shift(Some(scale)).await?
        } else {
            let position = self.f("HORizontal:POSition?").await?;
            let divisions = self.f("HORizontal:DIVisions?").await?;
            (50.0 - position) / 100.0 * divisions * scale
        };
        Ok(TimebaseConfig {
            scale: Some(scale),
            delay: Some(delay),
        })
    }

    /// On the modern scopes `record_length` switches the horizontal mode to
    /// manual (`HORizontal:MODe MANual`), where record length is settable.
    /// The DPO70000 must already be in manual mode: there the horizontal
    /// scale becomes read-only, so the driver does not switch.
    async fn configure_acquisition(&mut self, c: &AcquisitionConfig) -> Result<()> {
        let d = self.dialect;
        if let Some(AcquisitionMode::Average(n)) = c.mode {
            let ok = match d {
                Dialect::Modern => (2..=10240).contains(&n),
                Dialect::Mdo3 | Dialect::Tbs => (2..=512).contains(&n) && n.is_power_of_two(),
                Dialect::Dpo70k => n >= 2,
            };
            if !ok {
                return Err(Error::InvalidArgument(format!(
                    "average count {n} not supported by {}",
                    self.info.family
                )));
            }
        }
        if c.record_length.is_some() && d == Dialect::Dpo70k {
            let mode = self.q("HORizontal:MODE?").await?;
            if !mode.starts_with("MAN") {
                return Err(Error::InvalidArgument(
                    "DPO70000 record length is read-only unless HORizontal:MODE is MANual".into(),
                ));
            }
        }

        if let Some(mode) = c.mode {
            let m = match mode {
                AcquisitionMode::Sample => "SAMple",
                AcquisitionMode::PeakDetect => "PEAKdetect",
                AcquisitionMode::HighRes => "HIRes",
                AcquisitionMode::Average(n) => {
                    self.w(&format!("ACQuire:NUMAVg {n}")).await?;
                    "AVErage"
                }
            };
            self.w(&format!("ACQuire:MODe {m}")).await?;
        }
        if let Some(n) = c.record_length {
            if d == Dialect::Modern {
                self.w("HORizontal:MODe MANual").await?;
            }
            self.w(&format!("{} {n}", self.record_length_cmd())).await?;
        }
        self.check().await
    }

    /// `mode` is `None` for envelope (and DPO70000 WfmDB) acquisition.
    async fn acquisition(&mut self) -> Result<AcquisitionConfig> {
        let m = self.q("ACQuire:MODe?").await?;
        let mode = match m.as_str() {
            _ if m.starts_with("SAM") => Some(AcquisitionMode::Sample),
            _ if m.starts_with("PEAK") => Some(AcquisitionMode::PeakDetect),
            _ if m.starts_with("HIR") => Some(AcquisitionMode::HighRes),
            _ if m.starts_with("AVE") => Some(AcquisitionMode::Average(
                self.f("ACQuire:NUMAVg?").await? as u32,
            )),
            _ if m.starts_with("ENV") || m.starts_with("WFMDB") => None,
            _ => return Err(parse_err("ACQuire:MODe?", &m)),
        };
        let record_length = self
            .f(&format!("{}?", self.record_length_cmd()))
            .await?
            .round() as u64;
        Ok(AcquisitionConfig {
            mode,
            record_length: Some(record_length),
        })
    }

    async fn sample_rate(&mut self) -> Result<f64> {
        match self.dialect {
            Dialect::Dpo70k => self.f("HORizontal:MODE:SAMPLERate?").await,
            _ => self.f("HORizontal:SAMPLERate?").await,
        }
    }

    // ---- Trigger --------------------------------------------------------

    /// Every type validates its arguments before anything is sent. Pulse
    /// width, runt, timeout, window and slew rate need the matching
    /// [`Feature`]; the instrument's trigger types: see [`features`].
    async fn set_trigger(&mut self, trigger: &Trigger) -> Result<()> {
        let cmds = match trigger {
            Trigger::Edge(e) => self.edge_cmds(e)?,
            Trigger::PulseWidth(t) => self.width_cmds(t)?,
            Trigger::Runt(t) => self.runt_cmds(t)?,
            Trigger::Timeout(t) => self.timeout_cmds(t)?,
            Trigger::Window(t) => self.window_cmds(t)?,
            Trigger::SlewRate(t) => self.slew_cmds(t)?,
        };
        for c in &cmds {
            self.w(c).await?;
        }
        self.check().await
    }

    /// Edge `coupling` is `None` for couplings the API has no variant for
    /// (DPO70000 `ATRIGger`). The level of a line trigger reads 0; that of a
    /// digital source is its logic threshold. Conditions the API cannot
    /// express (equal/unequal widths, window with time limit, logic, bus,
    /// ...) fail with [`Error::Unsupported`].
    async fn trigger(&mut self) -> Result<Trigger> {
        let kind = self.q("TRIGger:A:TYPe?").await?;
        if kind.starts_with("EDG") {
            return self.read_edge().await;
        }
        // MDO3, TBS, DPO70000: the pulse class names the type [mdo3 44471].
        let kind = if self.dialect != Dialect::Modern && kind.starts_with("PUL") {
            self.q("TRIGger:A:PULse:CLAss?").await?
        } else {
            kind
        };
        match kind.as_str() {
            k if k.starts_with("WID") || k.starts_with("GLI") => self.read_width(k).await,
            k if k.starts_with("RUN") => self.read_runt().await,
            k if k.starts_with("TIMEO") => self.read_timeout().await,
            k if k.starts_with("WIN") => self.read_window().await,
            k if k.starts_with("TRAN") || k.starts_with("RISEF") => self.read_slew().await,
            _ => Err(self
                .info
                .unsupported("reading this trigger type (logic, bus, video, ...)")),
        }
    }

    /// Tek has no holdoff "off": `None` sets the smallest holdoff, 0 s on
    /// 2/4/5/6/7 Series, 20 ns on MDO3 and TBS; DPO70000 `HOLDoff:BY
    /// DEFAult`, the automatic minimum [d70k 63914]. Where `HOLDoff:BY`
    /// exists, a time also sets `BY TIMe`.
    async fn set_trigger_holdoff(&mut self, holdoff: Option<f64>) -> Result<()> {
        self.need(Feature::TriggerHoldoff)?;
        if let Some(t) = holdoff
            && !(t >= 0.0 && t.is_finite())
        {
            return Err(self.invalid(format_args!("holdoff {t} s")));
        }
        if holdoff.is_none() && self.dialect == Dialect::Dpo70k {
            self.w("TRIGger:A:HOLDoff:BY DEFAult").await?;
        } else {
            if self.holdoff_by() {
                self.w("TRIGger:A:HOLDoff:BY TIMe").await?;
            }
            let t = holdoff.unwrap_or(self.min_holdoff());
            self.w(&format!("TRIGger:A:HOLDoff:TIMe {t}")).await?;
        }
        self.check().await
    }

    /// `None` at the smallest holdoff (see
    /// [`set_trigger_holdoff`](Oscilloscope::set_trigger_holdoff)) and for
    /// the DPO70000's automatic holdoff. Random or user holdoff fails with
    /// [`Error::Unsupported`].
    async fn trigger_holdoff(&mut self) -> Result<Option<f64>> {
        self.need(Feature::TriggerHoldoff)?;
        if self.holdoff_by() {
            let by = self.q("TRIGger:A:HOLDoff:BY?").await?;
            if self.dialect == Dialect::Dpo70k && (by.starts_with("DEF") || by.starts_with("AUTO"))
            {
                return Ok(None);
            }
            if !by.starts_with("TIM") {
                return Err(self.info.unsupported("reading random or user holdoff"));
            }
        }
        let t = self.f("TRIGger:A:HOLDoff:TIMe?").await?;
        Ok(if t <= self.min_holdoff() * (1.0 + 1e-6) {
            None
        } else {
            Some(t)
        })
    }
    async fn set_trigger_sweep(&mut self, sweep: TriggerSweep) -> Result<()> {
        let mode = match sweep {
            TriggerSweep::Auto => "AUTO",
            TriggerSweep::Normal => "NORMal",
        };
        self.w(&format!("TRIGger:A:MODe {mode}")).await
    }

    async fn trigger_sweep(&mut self) -> Result<TriggerSweep> {
        let s = self.q("TRIGger:A:MODe?").await?;
        Ok(if s.starts_with("AUTO") {
            TriggerSweep::Auto
        } else {
            TriggerSweep::Normal
        })
    }

    // ---- Data -----------------------------------------------------------

    /// Reads points 1 to the acquisition record length. A channel that is
    /// switched off fails with [`Error::InvalidArgument`] before any
    /// `WFMOutpre?` query (those time out for a source that is not shown).
    /// With FastFrame on, the frames `DATa:FRAMESTARt`..`FRAMESTOP` are
    /// selected (see [`read_segment`](Oscilloscope::read_segment)).
    async fn read_waveform(&mut self, source: Source) -> Result<Waveform> {
        let src = self.waveform_source(source).await?;
        self.read_curve(source, &src).await
    }
    /// Modern scopes: adds a measurement (`MEASUrement:ADDMEAS`), reads its
    /// current-acquisition value and deletes it again. Legacy scopes: the
    /// immediate measurement (`MEASUrement:IMMed`), which is not displayed.
    /// Returns NaN when the instrument cannot measure.
    async fn measure(&mut self, source: Source, measurement: Measurement) -> Result<f64> {
        let src = self.meas_source(source)?;
        let kind = measurement_cmd(self.dialect, measurement);
        let v = if self.dialect == Dialect::Modern {
            let before = parse_meas_list(&self.q("MEASUrement:LIST?").await?);
            self.w(&format!("MEASUrement:ADDMEAS {kind}")).await?;
            let after = self.q("MEASUrement:LIST?").await?;
            let Some(&n) = parse_meas_list(&after).difference(&before).next() else {
                self.check().await?;
                return Err(parse_err("MEASUrement:LIST? after ADDMEAS", &after));
            };
            self.w(&format!("MEASUrement:MEAS{n}:SOUrce1 {src}"))
                .await?;
            // Measurements generate OPC on a stopped record [m456 96019]; a
            // stopped scope has no pending acquisition, so *OPC? cannot hang.
            if acquisition_stopped(&self.q("ACQuire:STATE?").await?) {
                self.t.wait_complete().await?;
            }
            let result = self
                .f(&format!("MEASUrement:MEAS{n}:RESUlts:CURRentacq:MEAN?"))
                .await;
            self.w(&format!("MEASUrement:DELete \"MEAS{n}\"")).await?;
            result?
        } else {
            self.w(&format!("MEASUrement:IMMed:TYPe {kind}")).await?;
            self.w(&format!("MEASUrement:IMMed:SOUrce1 {src}")).await?;
            self.f("MEASUrement:IMMed:VALue?").await?
        };
        Ok(if v.abs() >= SCPI_NAN { f64::NAN } else { v })
    }

    /// Modern scopes and DPO70000: the image is saved to a file on the
    /// instrument's C: drive, read back and deleted. 3 Series MDO:
    /// `HARDCopy STARt` sends it directly (PNG and BMP only). The TBS2000B
    /// can only save to a USB stick and is not supported.
    async fn screenshot(&mut self, format: ImageFormat) -> Result<Vec<u8>> {
        let ext = match format {
            ImageFormat::Png => "png",
            ImageFormat::Bmp => "bmp",
            ImageFormat::Jpeg => "jpg",
        };
        match self.dialect {
            Dialect::Tbs => Err(self
                .info
                .unsupported("screenshots (TBS2000B saves images to USB only)")),
            Dialect::Modern => {
                let path = format!("{MODERN_IMAGE}.{ext}");
                self.w(&format!("SAVe:IMAGe \"{path}\"")).await?;
                self.sync().await?;
                self.fetch_file(&path).await
            }
            Dialect::Dpo70k => {
                let f = match format {
                    ImageFormat::Png => "PNG",
                    ImageFormat::Bmp => "BMP",
                    ImageFormat::Jpeg => "JPEG",
                };
                let path = format!("{DPO70K_IMAGE}.{ext}");
                self.w(&format!("EXPort:FORMat {f}")).await?;
                self.w(&format!("EXPort:FILEName \"{path}\"")).await?;
                self.w("EXPort STARt").await?;
                self.sync().await?;
                self.fetch_file(&path).await
            }
            Dialect::Mdo3 => {
                let f = match format {
                    ImageFormat::Png => "PNG",
                    ImageFormat::Bmp => "BMP",
                    ImageFormat::Jpeg => {
                        return Err(self.info.unsupported("JPEG screenshots (PNG, BMP only)"));
                    }
                };
                self.w(&format!("SAVe:IMAGe:FILEFormat {f}")).await?;
                self.w("HARDCopy STARt").await?;
                let data = self.t.read_bytes().await?;
                // "a block of data" [mdo3 17174]: accept a 488.2 block or raw bytes.
                Ok(match data.first() {
                    Some(b'#') => lxi_transport::parse_block(&data)?.to_vec(),
                    _ => data,
                })
            }
        }
    }

    // ---- Math -----------------------------------------------------------

    /// 2/4/5/6/7 Series: math `n` is created with `MATH:ADDNew` if
    /// `MATH:LIST?` lacks it [m456 37852, 37927], arithmetic as basic math
    /// (`TYPe BASic`, `SOUrce1/2`, `FUNCtion`) [m456 39770, 39371, 38789],
    /// FFT as `TYPe FFT`; `None` deletes it (`MATH:DELete`). MDO3: `MATH:TYPe
    /// DUAL|FFT` + `MATH:DEFine` [mdo3 21502, 21004]. TBS2000B: `MATH:DEFINE
    /// "CH1+CH2"`, channels only, no division [tbs 5830]. DPO70000:
    /// `MATH<n>:DEFine` [d70k 32146]. MDO3, TBS, DPO70000 switch math on and
    /// off with `SELect:MATH[<n>]`.
    ///
    /// FFT: no Blackman window (the scopes have Blackman-Harris) and no
    /// flat top on the MDO3; centre and span follow the timebase and are
    /// [`Error::Unsupported`]. [`SpectrumUnit::Dbv`] is `DB` on the MDO3
    /// and `DBM` (1 mW into 50 Ω) on the modern scopes, which
    /// [`read_spectrum`](Oscilloscope::read_spectrum) converts to dBV.
    async fn set_math(&mut self, math: u8, function: Option<&MathFunction>) -> Result<()> {
        self.need(match function {
            Some(MathFunction::Fft(_)) => Feature::Fft,
            _ => Feature::Math,
        })?;
        self.check_math_number(math)?;
        let cmds = match function {
            Some(f) => Some(self.math_cmds(math, f)?),
            None => None,
        };
        if self.dialect == Dialect::Modern {
            let list = self.q("MATH:LIST?").await?;
            let exists = parse_name_list(&list, "MATH").contains(&u32::from(math));
            match &cmds {
                None if !exists => return Ok(()),
                None => self.w(&format!("MATH:DELete \"MATH{math}\"")).await?,
                Some(_) if !exists => self.w(&format!("MATH:ADDNew \"MATH{math}\"")).await?,
                Some(_) => {}
            }
        }
        match cmds {
            Some(cmds) => {
                for c in &cmds {
                    self.w(c).await?;
                }
            }
            None if self.dialect != Dialect::Modern => {
                self.w(&format!("SELect:{} OFF", self.math_name(math)))
                    .await?
            }
            None => {}
        }
        self.check().await
    }

    /// `None` if the math waveform does not exist (modern) or is not shown.
    /// Advanced or filter math fails with [`Error::Unsupported`]. An FFT
    /// reports `window: None` for windows the API lacks (Blackman-Harris,
    /// Kaiser, ...), and no centre or span.
    async fn math(&mut self, math: u8) -> Result<Option<MathFunction>> {
        self.need(Feature::Math)?;
        self.check_math_number(math)?;
        let family = self.info.family;
        let advanced = move || Error::Unsupported {
            family,
            feature: "reading advanced math definitions",
        };
        if self.dialect == Dialect::Modern {
            let list = self.q("MATH:LIST?").await?;
            if !parse_name_list(&list, "MATH").contains(&u32::from(math)) {
                return Ok(None);
            }
            let p = format!("MATH:MATH{math}");
            let ty = self.q(&format!("{p}:TYPe?")).await?;
            let src = |s: &str| parse_wfm(s).ok_or_else(|| parse_err("MATH:SOUrce?", s));
            let a = src(&self.q(&format!("{p}:SOUrce1?")).await?)?;
            if ty.starts_with("FFT") {
                let window = parse_fft_window(&self.q(&format!("{p}:SPECTral:WINdow?")).await?);
                let unit = parse_spectrum_unit(&self.q(&format!("{p}:SPECTral:MAG?")).await?);
                let mut c = FftConfig::new(a);
                c.window = window;
                c.unit = unit;
                return Ok(Some(MathFunction::Fft(c)));
            }
            if !ty.starts_with("BAS") {
                return Err(self.info.unsupported("reading advanced or filter math"));
            }
            let b = src(&self.q(&format!("{p}:SOUrce2?")).await?)?;
            let func = self.q(&format!("{p}:FUNCtion?")).await?;
            return Ok(Some(match func.as_str() {
                f if f.starts_with("ADD") => MathFunction::Add(a, b),
                f if f.starts_with("SUB") => MathFunction::Subtract(a, b),
                f if f.starts_with("MULT") => MathFunction::Multiply(a, b),
                f if f.starts_with("DIV") => MathFunction::Divide(a, b),
                _ => return Err(parse_err("MATH:FUNCtion?", &func)),
            }));
        }
        let name = self.math_name(math);
        if !self.flag(&format!("SELect:{name}?")).await? {
            return Ok(None);
        }
        let mdo3 = self.dialect == Dialect::Mdo3;
        let fft = mdo3 && {
            let ty = self.q("MATH:TYPe?").await?;
            if !(ty.starts_with("DUAL") || ty.starts_with("FFT")) {
                return Err(advanced());
            }
            ty.starts_with("FFT")
        };
        let def = self.q_raw(&format!("{name}:DEFine?")).await?;
        match parse_math_expr(&def) {
            Some(MathExpr::Arith(f)) if !fft => Ok(Some(f)),
            Some(MathExpr::Fft(src)) if fft => {
                let mut c = FftConfig::new(src);
                c.window = parse_fft_window(&self.q("MATH:SPECTral:WINdow?").await?);
                c.unit = parse_spectrum_unit(&self.q("MATH:SPECTral:MAG?").await?);
                Ok(Some(MathFunction::Fft(c)))
            }
            _ => Err(advanced()),
        }
    }

    /// The FFT math waveform from `CURVe?`: `f0` = `XZEro`, `df` = `XINcr`
    /// as for time records. Modern `DBM` values are converted to dBV
    /// (−13.01 dB). Fails with [`Error::InvalidArgument`] if the math
    /// waveform is not an FFT.
    async fn read_spectrum(&mut self, math: u8) -> Result<Spectrum> {
        self.need(Feature::Fft)?;
        self.check_math_number(math)?;
        let p = match self.dialect {
            Dialect::Modern => format!("MATH:MATH{math}"),
            _ => "MATH".to_string(),
        };
        let ty = self.q(&format!("{p}:TYPe?")).await?;
        if !ty.starts_with("FFT") {
            return Err(self.invalid(format_args!("MATH{math} is not an FFT ({ty})")));
        }
        let cmd = format!("{p}:SPECTral:MAG?");
        let mag = self.q(&cmd).await?;
        let unit = parse_spectrum_unit(&mag).ok_or_else(|| parse_err(&cmd, &mag))?;
        let source = Source::Math(math);
        let src = self.data_source(source)?;
        let wf = self.read_curve(source, &src).await?;
        Ok(Spectrum {
            source,
            f0: wf.t0,
            df: wf.dt,
            unit,
            values: wf.values,
        })
    }

    // ---- Digital channels -----------------------------------------------

    /// For the channel numbering see [`Tek::digital_name`]: on 4/5/6 Series
    /// `D<n>` is bit `n % 8` of the logic probe on `CH<n/8+1>`. The 2 Series
    /// shares one threshold among D0..D7 and one among D8..D15.
    async fn configure_digital(&mut self, channel: u8, config: &DigitalConfig) -> Result<()> {
        self.need(Feature::DigitalChannels)?;
        let (threshold, display) = self.digital_cmds(channel)?;
        if let Some(v) = config.threshold
            && !v.is_finite()
        {
            return Err(self.invalid(format_args!("threshold {v} V")));
        }
        if let Some(on) = config.enabled {
            self.w(&format!("{display} {}", on_off(on))).await?;
        }
        if let Some(v) = config.threshold {
            self.w(&format!("{threshold} {v}")).await?;
        }
        self.check().await
    }

    async fn digital(&mut self, channel: u8) -> Result<DigitalConfig> {
        self.need(Feature::DigitalChannels)?;
        let (threshold, display) = self.digital_cmds(channel)?;
        Ok(DigitalConfig {
            enabled: Some(self.flag(&format!("{display}?")).await?),
            threshold: Some(self.f(&format!("{threshold}?")).await?),
        })
    }

    // ---- Segmented memory -----------------------------------------------

    /// FastFrame: `HORizontal:FASTframe:COUNt`, `:STATE` [m456 35912, 36038,
    /// d70k 25207, 25640].
    async fn configure_segments(&mut self, segments: Option<u32>) -> Result<()> {
        self.need(Feature::Segmented)?;
        match segments {
            Some(0) => return Err(self.invalid("0 segments")),
            Some(n) => {
                self.w(&format!("HORizontal:FASTframe:COUNt {n}")).await?;
                self.w("HORizontal:FASTframe:STATE ON").await?;
            }
            None => self.w("HORizontal:FASTframe:STATE OFF").await?,
        }
        self.check().await
    }

    async fn segments(&mut self) -> Result<Option<u32>> {
        self.need(Feature::Segmented)?;
        if !self.flag("HORizontal:FASTframe:STATE?").await? {
            return Ok(None);
        }
        Ok(Some(
            self.f("HORizontal:FASTframe:COUNt?").await?.round() as u32
        ))
    }

    /// FastFrame frames are numbered from 1 in acquisition order, so
    /// `index` is the frame number. Selects it with `DATa:FRAMESTARt` and
    /// `DATa:FRAMESTOP` [m456 27360, 27391, d70k 15683] and reads it like
    /// [`read_waveform`](Oscilloscope::read_waveform); the selection stays.
    async fn read_segment(&mut self, source: Source, index: u32) -> Result<Waveform> {
        self.need(Feature::Segmented)?;
        let src = self.data_source(source)?;
        if index == 0 {
            return Err(self.invalid("segment 0 (the first is 1)"));
        }
        if !self.flag("HORizontal:FASTframe:STATE?").await? {
            return Err(self.invalid("FastFrame is off"));
        }
        let count = self.f("HORizontal:FASTframe:COUNt?").await?.round() as u32;
        if index > count {
            return Err(self.invalid(format_args!("segment {index} of {count}")));
        }
        self.waveform_source(source).await?;
        self.w(&format!("DATa:FRAMESTARt {index}")).await?;
        self.w(&format!("DATa:FRAMESTOP {index}")).await?;
        self.read_curve(source, &src).await
    }

    // ---- Setups and references ------------------------------------------

    /// `*SAV <1..10>` [mdo3 30894, tbs 7355, d70k 37089].
    async fn save_setup(&mut self, slot: u8) -> Result<()> {
        self.need(Feature::SetupSlots)?;
        check_slot(slot).map_err(|e| self.invalid(e))?;
        self.w(&format!("*SAV {slot}")).await?;
        self.check().await
    }

    /// `*RCL <1..10>` [mdo3 28129, tbs 7094]. The setup may switch headers
    /// back on, so `HEADer OFF` is sent again before the next query.
    async fn recall_setup(&mut self, slot: u8) -> Result<()> {
        self.need(Feature::SetupSlots)?;
        check_slot(slot).map_err(|e| self.invalid(e))?;
        self.w(&format!("*RCL {slot}")).await?;
        self.header_off = false;
        self.check().await
    }

    /// `SET?`: the settings as a command string, always with headers
    /// [m456 85482, mdo3 38456, tbs 7726].
    async fn setup(&mut self) -> Result<Vec<u8>> {
        self.need(Feature::SetupTransfer)?;
        self.header_off_once().await?;
        let mut data = self.t.query_bytes("SET?").await?;
        while data.last().is_some_and(|b| b.is_ascii_whitespace()) {
            data.pop();
        }
        Ok(data)
    }

    /// Sends the `SET?` string back as one command message. It contains
    /// `HEADer 1`, so `HEADer OFF` is sent again before the next query.
    async fn restore_setup(&mut self, setup: &[u8]) -> Result<()> {
        self.need(Feature::SetupTransfer)?;
        let text = std::str::from_utf8(setup)
            .map_err(|_| self.invalid("setup is not the text SET? returns"))?
            .trim_end();
        if text.is_empty() {
            return Err(self.invalid("empty setup"));
        }
        self.w(text).await?;
        self.header_off = false;
        self.check().await
    }

    /// `SAVe:WAVEform <src>,REF<n>` [m456 96052, mdo3 31340, tbs 7530,
    /// d70k 37233], then waits for the save (`BUSY?`). The TBS saves
    /// channels and math only, no source is digital.
    async fn save_reference(&mut self, source: Source, reference: u8) -> Result<()> {
        self.need(Feature::References)?;
        self.check_reference(reference)?;
        let src = match source {
            Source::Digital(_) => {
                return Err(self.invalid("digital channels cannot be saved to a reference"));
            }
            Source::Reference(_) if self.dialect == Dialect::Tbs => {
                return Err(self.invalid("references cannot be copied to references"));
            }
            other => self.data_source(other)?,
        };
        self.w(&format!("SAVe:WAVEform {src},REF{reference}"))
            .await?;
        self.sync().await?;
        self.check().await
    }

    /// Modern `DISplay:WAVEView1:REF:REF<n>:STATE` [m456 32639, m2 18206];
    /// others `SELect:REF<n>` [mdo3 38325, tbs 7697, d70k 51705].
    async fn show_reference(&mut self, reference: u8, on: bool) -> Result<()> {
        self.need(Feature::References)?;
        self.check_reference(reference)?;
        let cmd = match self.dialect {
            Dialect::Modern => format!("DISplay:WAVEView1:REF:REF{reference}:STATE"),
            _ => format!("SELect:REF{reference}"),
        };
        self.w(&format!("{cmd} {}", on_off(on))).await?;
        self.check().await
    }

    // ---- Housekeeping ---------------------------------------------------

    /// `*RST`, then `*OPC?`; `HEADer OFF` is sent again before the next query.
    async fn reset(&mut self) -> Result<()> {
        self.opc_armed = false;
        self.header_off = false;
        self.t.write("*RST").await?;
        self.t.query("*OPC?").await?;
        Ok(())
    }
}

/// What this driver supports on `family`. Every family has pulse-width
/// and runt triggers, holdoff, arithmetic math, `SET?` setup transfer and
/// references. Window trigger: 4/5/6, 7 Series [m456 93467, d7 86999] and
/// DPO70000 [d70k 53895]; FFT read-back: 2/4/5/6/7 Series and MDO3 (the
/// TBS cannot transfer its FFT [tbs 3587], the DPO70000 manual does not
/// document the spectral math expression); digital channels: 2 Series MSO,
/// 4/5/6 Series and MDO3; FastFrame: 4/5/6, 7 Series and DPO70000;
/// `*SAV`/`*RCL`: MDO3, TBS, DPO70000.
pub(crate) fn features(family: Family) -> Features {
    let f = Features::of(&[
        Feature::ForceTrigger,
        Feature::AcquisitionSettings,
        Feature::SampleRate,
        Feature::Measurements,
        Feature::PulseWidthTrigger,
        Feature::RuntTrigger,
        Feature::TriggerHoldoff,
        Feature::Math,
        Feature::SetupTransfer,
        Feature::References,
    ]);
    let timing = Features::of(&[
        Feature::Screenshots,
        Feature::TimeoutTrigger,
        Feature::SlewRateTrigger,
    ]);
    let modern = f.union(timing).union(Features::of(&[
        Feature::WindowTrigger,
        Feature::Fft,
        Feature::Segmented,
    ]));
    match family {
        Family::Tbs2000b => f.with(Feature::SetupSlots),
        Family::Mso2 => f
            .union(timing)
            .with(Feature::Fft)
            .with(Feature::DigitalChannels),
        Family::Mdo3 => f.union(timing).union(Features::of(&[
            Feature::Fft,
            Feature::DigitalChannels,
            Feature::SetupSlots,
        ])),
        Family::Mso456 => modern.with(Feature::DigitalChannels),
        Family::Dpo7 => modern,
        Family::Dpo70000 => modern.without(Feature::Fft).with(Feature::SetupSlots),
        _ => f.with(Feature::Screenshots),
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::drivers::fake::Fake;
    use crate::{Identity, Protocol, Resource};

    /// Driver for `model` with `HEADer OFF` already sent, so the command
    /// lists stay short; see [`header_off_before_first_query`].
    fn driver(model: &str, fake: Fake) -> Tek<Fake> {
        let mut d = fresh(model, fake);
        d.header_off = true;
        d
    }

    fn fresh(model: &str, fake: Fake) -> Tek<Fake> {
        let identity = Identity::parse(&format!("TEKTRONIX,{model},C012345,CF:91.1CT FV:1.0"));
        let info = ScopeInfo {
            family: Family::from_identity(&identity).unwrap(),
            analog_channels: crate::channels_from_model(model),
            identity,
            protocol: Protocol::Vxi11,
            resource: Resource::vxi11("192.0.2.1"),
        };
        Tek::new(fake, info)
    }

    /// Fake with a clean `*ESR?`.
    fn ok() -> Fake {
        Fake::new().reply("*ESR?", "0")
    }

    #[tokio::test]
    async fn header_off_before_first_query() {
        let mut d = fresh("MSO54", Fake::new().reply("ACQuire:STATE?", "1"));
        d.run_state().await.unwrap();
        d.run_state().await.unwrap();
        assert_eq!(
            d.t.writes(),
            ["HEADer OFF", "ACQuire:STATE?", "ACQuire:STATE?"]
        );
    }

    #[tokio::test]
    async fn configure_channel_modern() {
        let fake = ok().reply("CH2:PRObe:GAIN?", "100.0000E-3");
        let mut d = driver("MSO54", fake);
        let c = ChannelConfig::new()
            .enabled(true)
            .probe_attenuation(10.0)
            .coupling(Coupling::Ac)
            .impedance(Impedance::OneMegohm)
            .scale(0.5)
            .offset(-1.25)
            .bandwidth(BandwidthLimit::Hz(20e6));
        d.configure_channel(2, &c).await.unwrap();
        assert_eq!(
            d.t.writes(),
            [
                "SELect:CH2 ON",
                "CH2:PRObe:GAIN?",
                "CH2:PROBEFunc:EXTAtten 1",
                "CH2:COUPling AC",
                "CH2:TERmination 1.0E+6",
                "CH2:SCAle 0.5",
                "CH2:POSition 0",
                "CH2:OFFSet -1.25",
                "CH2:BANdwidth 20000000",
                "*ESR?",
            ]
        );
    }

    #[tokio::test]
    async fn configure_channel_legacy_probe_gain() {
        let mut d = driver("TBS2104B", ok());
        d.configure_channel(
            1,
            &ChannelConfig::new()
                .probe_attenuation(10.0)
                .bandwidth(BandwidthLimit::Full),
        )
        .await
        .unwrap();
        assert_eq!(
            d.t.writes(),
            ["CH1:PRObe:GAIN 0.1", "CH1:BANdwidth FULl", "*ESR?"]
        );
    }

    #[tokio::test]
    async fn family_specific_channel_rules() {
        let fifty = ChannelConfig::new().impedance(Impedance::FiftyOhm);
        let mut tbs = driver("TBS2104B", ok());
        assert!(matches!(
            tbs.configure_channel(1, &fifty).await,
            Err(Error::InvalidArgument(_))
        ));
        let gnd = ChannelConfig::new().coupling(Coupling::Ground);
        assert!(matches!(
            tbs.configure_channel(1, &gnd).await,
            Err(Error::InvalidArgument(_))
        ));
        let mut mso2 = driver("MSO24", ok());
        let probe = ChannelConfig::new().probe_attenuation(10.0);
        assert!(matches!(
            mso2.configure_channel(1, &probe).await,
            Err(Error::Unsupported { .. })
        ));
        assert!(
            tbs.t.writes().is_empty() && mso2.t.writes().is_empty(),
            "nothing may be sent"
        );

        let mut dpo = driver("DPO71254SX", ok());
        dpo.configure_channel(1, &gnd).await.unwrap();
        assert_eq!(dpo.t.writes()[0], "CH1:COUPling GND");
    }

    #[tokio::test]
    async fn reads_channel_back() {
        let fake = Fake::new()
            .reply("SELect:CH1?", "1")
            .reply("CH1:SCAle?", "500.0000E-3")
            .reply("CH1:OFFSet?", "1.0")
            .reply("CH1:POSition?", "-2.0")
            .reply("CH1:COUPling?", "DC")
            .reply("CH1:TERmination?", "50.0E+0")
            .reply("CH1:BANdwidth?", "20.0000E+6")
            .reply("CH1:PRObe:GAIN?", "0.1")
            .reply("CH1:PROBEFunc:EXTAtten?", "1.0");
        let c = driver("MSO64", fake).channel(1).await.unwrap();
        assert_eq!(c.enabled, Some(true));
        // Centre shows OFFSet - POSition * SCAle = 1 - (-2 * 0.5) = 2 V.
        assert_eq!(c.offset, Some(2.0));
        assert_eq!(c.coupling, Some(Coupling::Dc));
        assert_eq!(c.impedance, Some(Impedance::FiftyOhm));
        assert_eq!(c.bandwidth, Some(BandwidthLimit::Hz(20e6)));
        assert_eq!(c.probe_attenuation, Some(10.0));
    }

    #[tokio::test]
    async fn reads_tbs_channel_back() {
        let fake = Fake::new()
            .reply("SELect:CH3?", "0")
            .reply("CH3:SCAle?", "1.0")
            .reply("CH3:OFFSet?", "0")
            .reply("CH3:POSition?", "0")
            .reply("CH3:COUPling?", "AC")
            .reply("CH3:BANdwidth?", "FUL")
            .reply("CH3:PRObe:GAIN?", "0.1000E+00");
        let mut d = driver("TBS2104B", fake);
        let c = d.channel(3).await.unwrap();
        assert_eq!(c.impedance, None);
        assert_eq!(c.bandwidth, Some(BandwidthLimit::Full));
        assert_eq!(c.probe_attenuation, Some(10.0));
        assert!(!d.t.writes().iter().any(|w| w.contains("TERmination")));
    }

    #[tokio::test]
    async fn delay_sets_delay_mode() {
        let mut d = driver("MSO54", ok());
        d.configure_timebase(&TimebaseConfig::new().scale(1e-6).delay(2e-6))
            .await
            .unwrap();
        assert_eq!(
            d.t.writes(),
            [
                "HORizontal:SCAle 0.000001",
                "HORizontal:DELay:MODe ON",
                "HORizontal:DELay:TIMe 0.000002",
                "*ESR?"
            ]
        );
    }

    #[tokio::test]
    async fn delay_from_trigger_position() {
        // Delay mode off, trigger at 10 % of 10 divisions at 1 µs/div: the
        // centre is 40 % * 10 µs = 4 µs after the trigger.
        let fake = Fake::new()
            .reply("HORizontal:SCAle?", "1.0E-6")
            .reply("HORizontal:DELay:MODe?", "0")
            .reply("HORizontal:POSition?", "10")
            .reply("HORizontal:DIVisions?", "10");
        let tb = driver("MDO34", fake).timebase().await.unwrap();
        assert!((tb.delay.unwrap() - 4e-6).abs() < 1e-15, "{tb:?}");

        // TBS2000B: 15 divisions, trigger at the left edge → 7.5 divisions.
        let fake = Fake::new()
            .reply("HORizontal:SCAle?", "2.0E-6")
            .reply("HORizontal:DELay:MODe?", "OFF")
            .reply("HORizontal:POSition?", "0")
            .reply("HORizontal:DIVisions?", "15.0000");
        let tb = driver("TBS2104B", fake).timebase().await.unwrap();
        assert!((tb.delay.unwrap() - 15e-6).abs() < 1e-15, "{tb:?}");
    }

    #[tokio::test]
    async fn dpo70000_delay_accounts_for_reference_point() {
        // Reference point at 10 %, 10 divisions, 1 µs/div: the centre is
        // 4 µs after the reference point.
        let fake = ok()
            .reply("HORizontal:DELay:POSition?", "10")
            .reply("HORizontal:DIVisions?", "10");
        let mut d = driver("DPO71254SX", fake);
        d.configure_timebase(&TimebaseConfig::new().scale(1e-6).delay(0.0))
            .await
            .unwrap();
        let w = d.t.writes();
        assert_eq!(w[0], "HORizontal:MODE:SCAle 0.000001");
        assert_eq!(w[3], "HORizontal:DELay:MODe ON");
        let t: f64 = w[4]
            .strip_prefix("HORizontal:DELay:TIMe ")
            .unwrap()
            .parse()
            .unwrap();
        assert!((t + 4e-6).abs() < 1e-15, "{t}");

        let fake = Fake::new()
            .reply("HORizontal:MODE:SCAle?", "1.0E-6")
            .reply("HORizontal:DELay:MODe?", "1")
            .reply("HORizontal:DELay:TIMe?", "-4.0E-6")
            .reply("HORizontal:DELay:POSition?", "10")
            .reply("HORizontal:DIVisions?", "10");
        let tb = driver("DPO71254SX", fake).timebase().await.unwrap();
        assert!(tb.delay.unwrap().abs() < 1e-15, "{tb:?}");
    }

    #[tokio::test]
    async fn edge_trigger_on_channel() {
        let mut d = driver("MSO54", ok());
        let t = EdgeTrigger::new(TriggerSource::Channel(3), 0.5, Slope::Either)
            .coupling(TriggerCoupling::HfReject);
        d.set_trigger(&Trigger::Edge(t)).await.unwrap();
        assert_eq!(
            d.t.writes(),
            [
                "TRIGger:A:TYPe EDGE",
                "TRIGger:A:EDGE:SOUrce CH3",
                "TRIGger:A:EDGE:SLOpe EITHER",
                "TRIGger:A:LEVel:CH3 0.5",
                "TRIGger:A:EDGE:COUPling HFRej",
                "*ESR?",
            ]
        );
    }

    #[tokio::test]
    async fn external_trigger_level_per_family() {
        let ext = Trigger::Edge(EdgeTrigger::new(
            TriggerSource::External,
            1.5,
            Slope::Falling,
        ));
        for (model, source, level) in [
            ("MSO54", "AUXiliary", "TRIGger:AUXLevel 1.5"),
            ("MDO34", "AUX", "TRIGger:A:LEVel:AUXin 1.5"),
            ("TBS2104B", "AUX", "TRIGger:A:LEVel 1.5"),
            ("DPO71254SX", "AUXiliary", "TRIGger:AUXLevel 1.5"),
        ] {
            let mut d = driver(model, ok());
            d.set_trigger(&ext).await.unwrap();
            let w = d.t.writes();
            assert_eq!(w[1], format!("TRIGger:A:EDGE:SOUrce {source}"), "{model}");
            assert_eq!(w[3], level, "{model}");
        }
    }

    #[tokio::test]
    async fn trigger_rules_per_family() {
        let line = Trigger::Edge(EdgeTrigger::new(TriggerSource::Line, 0.0, Slope::Rising));
        assert!(driver("MSO24", ok()).set_trigger(&line).await.is_err());
        let either = Trigger::Edge(EdgeTrigger::new(
            TriggerSource::Channel(1),
            0.0,
            Slope::Either,
        ));
        assert!(driver("TBS2104B", ok()).set_trigger(&either).await.is_err());
        let ac = Trigger::Edge(
            EdgeTrigger::new(TriggerSource::Channel(1), 0.0, Slope::Rising)
                .coupling(TriggerCoupling::Ac),
        );
        assert!(driver("MSO54", ok()).set_trigger(&ac).await.is_err());
        let hf = Trigger::Edge(
            EdgeTrigger::new(TriggerSource::Channel(1), 0.0, Slope::Rising)
                .coupling(TriggerCoupling::HfReject),
        );
        let mut dpo7 = driver("DPO714AX", ok());
        assert!(dpo7.set_trigger(&hf).await.is_err());
        assert!(dpo7.t.writes().is_empty(), "nothing may be sent");

        let mut mdo = driver("MDO34", ok());
        mdo.set_trigger(&ac).await.unwrap();
        assert_eq!(mdo.t.writes()[4], "TRIGger:A:EDGE:COUPling AC");
    }

    #[tokio::test]
    async fn reads_edge_trigger_back() {
        let fake = Fake::new()
            .reply("TRIGger:A:TYPe?", "EDGE")
            .reply("TRIGger:A:EDGE:SOUrce?", "CH2")
            .reply("TRIGger:A:EDGE:SLOpe?", "FALL")
            .reply("TRIGger:A:LEVel:CH2?", "250.0000E-3")
            .reply("TRIGger:A:EDGE:COUPling?", "NOISEREJ");
        let Trigger::Edge(e) = driver("MSO54", fake).trigger().await.unwrap() else {
            panic!("not an edge trigger")
        };
        assert_eq!(e.source, TriggerSource::Channel(2));
        assert_eq!((e.level, e.slope), (0.25, Slope::Falling));
        assert_eq!(e.coupling, Some(TriggerCoupling::NoiseReject));

        let fake = Fake::new()
            .reply("TRIGger:A:TYPe?", "EDG")
            .reply("TRIGger:A:EDGE:SOUrce?", "AUX")
            .reply("TRIGger:A:EDGE:SLOpe?", "RIS")
            .reply("TRIGger:A:LEVel:AUXin?", "1.4")
            .reply("TRIGger:A:EDGE:COUPling?", "DC");
        let Trigger::Edge(e) = driver("MDO34", fake).trigger().await.unwrap() else {
            panic!("not an edge trigger")
        };
        assert_eq!(
            (e.source, e.level, e.slope),
            (TriggerSource::External, 1.4, Slope::Rising)
        );
    }

    fn i16_block(samples: &[i16]) -> Vec<u8> {
        let payload: Vec<u8> = samples.iter().flat_map(|v| v.to_be_bytes()).collect();
        let len = payload.len().to_string();
        let mut block = format!("#{}{len}", len.len()).into_bytes();
        block.extend(payload);
        block.push(b'\n');
        block
    }

    #[tokio::test]
    async fn reads_binary_waveform() {
        let fake = Fake::new()
            .reply("SELect:CH1?", "1")
            .reply("HORizontal:RECOrdlength?", "3")
            .reply("WFMOutpre:BYT_Nr?", "2")
            .reply("WFMOutpre:BN_Fmt?", "RI")
            .reply("WFMOutpre:BYT_Or?", "MSB")
            .reply("WFMOutpre:NR_Pt?", "3")
            .reply("WFMOutpre:XINcr?", "1.0E-9")
            .reply("WFMOutpre:XZEro?", "-0.5E-9")
            .reply("WFMOutpre:PT_Off?", "1")
            .reply("WFMOutpre:YMUlt?", "1.0E-3")
            .reply("WFMOutpre:YOFf?", "0.0")
            .reply("WFMOutpre:YZEro?", "-100.0E-3")
            .reply_bytes("CURVe?", i16_block(&[0, 1000, -1000]));
        let mut d = driver("MSO54", fake);
        let wf = d.read_waveform(Source::Channel(1)).await.unwrap();
        let expected = [-0.1, 0.9, -1.1];
        for (v, e) in wf.values.iter().zip(expected) {
            assert!((v - e).abs() < 1e-12, "{:?}", wf.values);
        }
        // Point 1 is the trigger sample, XZEro after it: t0 = XZEro - 1 * XINcr.
        assert!((wf.t0 + 1.5e-9).abs() < 1e-21, "{}", wf.t0);
        assert_eq!(wf.dt, 1e-9);
        assert_eq!(
            &d.t.writes()[..7],
            [
                "SELect:CH1?",
                "HORizontal:RECOrdlength?",
                "DATa:SOUrce CH1",
                "DATa:ENCdg RIBinary",
                "DATa:WIDth 2",
                "DATa:STARt 1",
                "DATa:STOP 3",
            ]
        );
        assert_eq!(d.t.writes().last(), Some(&"CURVe?"));
    }

    #[tokio::test]
    async fn reads_tbs_waveform_with_offset_levels() {
        let fake = Fake::new()
            .reply("HORizontal:RECOrdlength?", "2")
            .reply("WFMOutpre:BYT_Nr?", "1")
            .reply("WFMOutpre:BN_Fmt?", "RI")
            .reply("WFMOutpre:NR_Pt?", "2")
            .reply("WFMOutpre:XINcr?", "4.0E-9")
            .reply("WFMOutpre:XZEro?", "-2.0E-6")
            .reply("WFMOutpre:YMUlt?", "0.04")
            .reply("WFMOutpre:YOFf?", "-25")
            .reply("WFMOutpre:YZEro?", "0")
            .reply_bytes("CURVe?", vec![b'#', b'1', b'2', 0xE7, 0x00, b'\n']);
        let mut d = driver("TBS2104B", fake);
        let wf = d.read_waveform(Source::Math(1)).await.unwrap();
        // (-25 - -25) * 0.04 = 0, (0 - -25) * 0.04 = 1.
        assert_eq!(wf.values, [0.0, 1.0]);
        assert_eq!((wf.t0, wf.dt), (-2e-6, 4e-9));
        let w = d.t.writes();
        assert_eq!(
            w[1..4],
            [
                "DATa:SOUrce MATH",
                "WFMOutpre:ENCdg BINary",
                "WFMOutpre:BN_Fmt RI"
            ]
        );
        assert!(
            !w.iter()
                .any(|c| c.contains("BYT_Or") || c.contains("PT_Off"))
        );
    }

    #[test]
    fn decodes_float_and_lsb_points() {
        let data: Vec<u8> = 1.5f32
            .to_le_bytes()
            .into_iter()
            .chain((-2.0f32).to_le_bytes())
            .collect();
        assert_eq!(
            decode_points(&data, 4, PointFormat::Float, false).unwrap(),
            [1.5, -2.0]
        );
        assert_eq!(
            decode_points(&[0xFF, 0x7F], 2, PointFormat::SignedInt, false).unwrap(),
            [32767.0]
        );
        assert_eq!(
            decode_points(&[0xFF, 0xFE], 2, PointFormat::UnsignedInt, true).unwrap(),
            [65534.0]
        );
        assert!(decode_points(&[0, 0, 0], 2, PointFormat::SignedInt, true).is_err());
    }

    #[tokio::test]
    async fn switched_off_channel_is_not_read() {
        let mut d = driver("MDO34", Fake::new().reply("SELect:CH2?", "0"));
        assert!(matches!(
            d.read_waveform(Source::Channel(2)).await,
            Err(Error::InvalidArgument(_))
        ));
        assert!(matches!(
            d.read_waveform(Source::Math(2)).await,
            Err(Error::InvalidArgument(_))
        ));
    }

    #[tokio::test]
    async fn single_then_wait_uses_operation_complete_bit() {
        let fake = Fake::new().reply_seq("*ESR?", ["0", "0", "1"]);
        let mut d = driver("MSO54", fake);
        d.single().await.unwrap();
        d.wait_for_acquisition(Duration::from_secs(1))
            .await
            .unwrap();
        assert_eq!(
            d.t.writes(),
            [
                "*ESR?",
                "ACQuire:STOPAfter SEQuence",
                "ACQuire:STATE RUN",
                "*OPC",
                "*ESR?",
                "*ESR?"
            ]
        );
    }

    #[tokio::test]
    async fn opc_bit_consumed_by_error_check_still_counts() {
        // single, then a setting whose error check reads the OPC bit.
        let fake = Fake::new().reply_seq("*ESR?", ["0", "1"]);
        let mut d = driver("MDO34", fake);
        d.single().await.unwrap();
        d.set_trigger_sweep(TriggerSweep::Normal).await.unwrap();
        d.configure_timebase(&TimebaseConfig::new().scale(1e-3))
            .await
            .unwrap();
        d.wait_for_acquisition(Duration::from_millis(100))
            .await
            .unwrap();
        assert_eq!(d.t.writes().last(), Some(&"*ESR?"));
        assert!(d.t.writes().contains(&"TRIGger:A:MODe NORMal"));
    }

    #[tokio::test]
    async fn wait_without_single_polls_state() {
        let fake = Fake::new().reply_seq("ACQuire:STATE?", ["1", "0"]);
        let mut d = driver("TBS2104B", fake);
        d.wait_for_acquisition(Duration::from_secs(1))
            .await
            .unwrap();
        assert_eq!(d.t.writes(), ["ACQuire:STATE?", "ACQuire:STATE?"]);
    }

    #[tokio::test]
    async fn error_check_reports_first_error_event() {
        let fake = Fake::new().reply("*ESR?", "32").reply(
            "ALLEv?",
            r#"402,"Operation complete; ",113,"Undefined header; command not found; CH1:FOO 1""#,
        );
        let mut d = driver("MSO54", fake);
        match d
            .configure_timebase(&TimebaseConfig::new().scale(1.0))
            .await
        {
            Err(Error::Transport(lxi_transport::Error::Instrument { code, message })) => {
                assert_eq!(code, 113);
                assert!(message.starts_with("Undefined header"), "{message}");
            }
            other => panic!("unexpected {other:?}"),
        }
    }

    #[test]
    fn parses_event_lists() {
        assert_eq!(
            parse_events(r#"0,"No events to report - queue empty""#)[0].0,
            0
        );
        let e = parse_events(
            r#"2225,"Measurement error, No waveform to measure; ",420,"Query UNTERMINATED;""#,
        );
        assert_eq!(
            e,
            [
                (2225, "Measurement error, No waveform to measure".into()),
                (420, "Query UNTERMINATED".into())
            ]
        );
        assert!(is_error_event(2225) && !is_error_event(402));
    }

    #[tokio::test]
    async fn modern_measurement_adds_and_deletes() {
        let fake = Fake::new()
            .reply_seq("MEASUrement:LIST?", ["MEAS1,MEAS2", "MEAS1,MEAS2,MEAS3"])
            .reply("ACQuire:STATE?", "0")
            .reply("*OPC?", "1")
            .reply("MEASUrement:MEAS3:RESUlts:CURRentacq:MEAN?", "1.0E+6");
        let mut d = driver("MSO54", fake);
        let v = d
            .measure(Source::Channel(2), Measurement::Frequency)
            .await
            .unwrap();
        assert_eq!(v, 1e6);
        assert_eq!(
            d.t.writes(),
            [
                "MEASUrement:LIST?",
                "MEASUrement:ADDMEAS FREQUENCY",
                "MEASUrement:LIST?",
                "MEASUrement:MEAS3:SOUrce1 CH2",
                "ACQuire:STATE?",
                "*OPC?",
                "MEASUrement:MEAS3:RESUlts:CURRentacq:MEAN?",
                "MEASUrement:DELete \"MEAS3\"",
            ]
        );
    }

    #[tokio::test]
    async fn legacy_immediate_measurement_maps_nan() {
        let fake = Fake::new().reply("MEASUrement:IMMed:VALue?", "9.91E+37");
        let mut d = driver("DPO71254SX", fake);
        let v = d.measure(Source::Math(2), Measurement::Top).await.unwrap();
        assert!(v.is_nan());
        assert_eq!(
            d.t.writes(),
            [
                "MEASUrement:IMMed:TYPe HIGH",
                "MEASUrement:IMMed:SOUrce1 MATH2",
                "MEASUrement:IMMed:VALue?"
            ]
        );
        let mut tbs = driver("TBS2104B", Fake::new());
        assert!(
            tbs.measure(Source::Reference(1), Measurement::Mean)
                .await
                .is_err()
        );
    }

    #[tokio::test]
    async fn modern_screenshot_via_file() {
        let fake = ok().reply("BUSY?", "0").reply_bytes(
            "FILESystem:READFile \"C:/lxi_scope_screenshot.png\"",
            b"\x89PNG".to_vec(),
        );
        let mut d = driver("MSO54", fake);
        assert_eq!(d.screenshot(ImageFormat::Png).await.unwrap(), b"\x89PNG");
        assert_eq!(
            d.t.writes(),
            [
                "SAVe:IMAGe \"C:/lxi_scope_screenshot.png\"",
                "BUSY?",
                "FILESystem:READFile \"C:/lxi_scope_screenshot.png\"",
                "FILESystem:DELEte \"C:/lxi_scope_screenshot.png\"",
                "*ESR?",
            ]
        );
    }

    #[tokio::test]
    async fn screenshot_per_family() {
        let fake = Fake::new().reply_bytes("HARDCopy STARt", b"BM\x00\n".to_vec());
        let mut mdo = driver("MDO34", fake);
        assert_eq!(mdo.screenshot(ImageFormat::Bmp).await.unwrap(), b"BM\x00\n");
        assert_eq!(
            mdo.t.writes(),
            ["SAVe:IMAGe:FILEFormat BMP", "HARDCopy STARt"]
        );
        assert!(mdo.screenshot(ImageFormat::Jpeg).await.is_err());
        assert!(matches!(
            driver("TBS2104B", Fake::new())
                .screenshot(ImageFormat::Png)
                .await,
            Err(Error::Unsupported { .. })
        ));
    }

    #[tokio::test]
    async fn acquisition_settings_per_family() {
        let mut d = driver("MSO54", ok());
        d.configure_acquisition(
            &AcquisitionConfig::new()
                .mode(AcquisitionMode::Average(16))
                .record_length(10_000),
        )
        .await
        .unwrap();
        assert_eq!(
            d.t.writes(),
            [
                "ACQuire:NUMAVg 16",
                "ACQuire:MODe AVErage",
                "HORizontal:MODe MANual",
                "HORizontal:RECOrdlength 10000",
                "*ESR?",
            ]
        );
        let avg = AcquisitionConfig::new().mode(AcquisitionMode::Average(100));
        assert!(
            driver("TBS2104B", ok())
                .configure_acquisition(&avg)
                .await
                .is_err()
        );
        let mut dpo = driver("DPO71254SX", Fake::new().reply("HORizontal:MODE?", "AUTO"));
        assert!(
            dpo.configure_acquisition(&AcquisitionConfig::new().record_length(1000))
                .await
                .is_err()
        );
        assert_eq!(dpo.t.writes(), ["HORizontal:MODE?"]);
    }

    #[tokio::test]
    async fn run_stop_and_sweep() {
        let mut d = driver("MSO24", Fake::new().reply("TRIGger:A:MODe?", "NORMAL"));
        d.run().await.unwrap();
        d.stop().await.unwrap();
        d.force_trigger().await.unwrap();
        assert_eq!(d.trigger_sweep().await.unwrap(), TriggerSweep::Normal);
        assert_eq!(
            d.t.writes(),
            [
                "ACQuire:STOPAfter RUNSTop",
                "ACQuire:STATE RUN",
                "ACQuire:STATE STOP",
                "TRIGger FORCe",
                "TRIGger:A:MODe?"
            ]
        );
    }

    // ---- Trigger types ----------------------------------------------------

    fn pw(source: TriggerSource, polarity: Polarity, width: TimeCondition) -> Trigger {
        Trigger::PulseWidth(PulseWidthTrigger::new(source, 0.5, polarity, width))
    }

    #[tokio::test]
    async fn pulse_width_per_dialect() {
        let ch1 = TriggerSource::Channel(1);
        let range = TimeCondition::Within {
            min: 1e-6,
            max: 2e-6,
        };
        let mut d = driver("MSO54", ok());
        d.set_trigger(&pw(ch1, Polarity::Negative, range))
            .await
            .unwrap();
        assert_eq!(
            d.t.writes(),
            [
                "TRIGger:A:TYPe WIDth",
                "TRIGger:A:PULSEWidth:SOUrce CH1",
                "TRIGger:A:PULSEWidth:POLarity NEGative",
                "TRIGger:A:PULSEWidth:WHEn WIThin",
                "TRIGger:A:PULSEWidth:LOWLimit 0.000001",
                "TRIGger:A:PULSEWidth:HIGHLimit 0.000002",
                "TRIGger:A:LEVel:CH1 0.5",
                "*ESR?",
            ]
        );

        let less = TimeCondition::LessThan(1e-3);
        let mut d = driver("MDO34", ok());
        d.set_trigger(&pw(TriggerSource::Digital(3), Polarity::Positive, less))
            .await
            .unwrap();
        assert_eq!(
            d.t.writes()[..6],
            [
                "TRIGger:A:TYPe PULSe",
                "TRIGger:A:PULse:CLAss WIDth",
                "TRIGger:A:PULSEWidth:SOUrce D3",
                "TRIGger:A:PULSEWidth:POLarity POSitive",
                "TRIGger:A:PULSEWidth:WHEn LESSthan",
                "TRIGger:A:PULSEWidth:WIDth 0.001",
            ]
        );
        assert_eq!(d.t.writes()[6], "TRIGger:A:LEVel:D3 0.5");

        // DPO70000: < and > are the glitch class, which has Either.
        let mut d = driver("DPO71254SX", ok());
        d.set_trigger(&pw(ch1, Polarity::Either, TimeCondition::GreaterThan(1e-3)))
            .await
            .unwrap();
        assert_eq!(
            d.t.writes()[..6],
            [
                "TRIGger:A:TYPe PULse",
                "TRIGger:A:PULse:CLAss GLItch",
                "TRIGger:A:PULse:SOUrce CH1",
                "TRIGger:A:PULse:GLItch:POLarity EITher",
                "TRIGger:A:PULse:GLItch:TRIGIF REJect",
                "TRIGger:A:PULse:GLItch:WIDth 0.001",
            ]
        );
    }

    #[tokio::test]
    async fn runt_timeout_window_slew_commands() {
        let mut d = driver("MSO54", ok());
        let runt = RuntTrigger::new(TriggerSource::Channel(2), 0.5, 2.0, Polarity::Either)
            .width(TimeCondition::GreaterThan(1e-3));
        d.set_trigger(&Trigger::Runt(runt)).await.unwrap();
        // D9 is bit 1 of the logic probe on CH2; its level is the threshold.
        let to = TimeoutTrigger::new(TriggerSource::Digital(9), 1.5, LevelState::Low, 1e-3);
        d.set_trigger(&Trigger::Timeout(to)).await.unwrap();
        let win = WindowTrigger::new(TriggerSource::Channel(1), -1.0, 1.0, WindowCondition::Exit);
        d.set_trigger(&Trigger::Window(win)).await.unwrap();
        assert_eq!(
            d.t.writes(),
            [
                "TRIGger:A:TYPe RUNt",
                "TRIGger:A:RUNT:SOUrce CH2",
                "TRIGger:A:RUNT:POLarity EITher",
                "TRIGger:A:RUNT:WHEn MOREthan",
                "TRIGger:A:RUNT:WIDth 0.001",
                "TRIGger:A:LOWerthreshold:CH2 0.5",
                "TRIGger:A:UPPerthreshold:CH2 2",
                "*ESR?",
                "TRIGger:A:TYPe TIMEOut",
                "TRIGger:A:TIMEOut:SOUrce CH2_D1",
                "TRIGger:A:TIMEOut:POLarity STAYSLow",
                "TRIGger:A:TIMEOut:TIMe 0.001",
                "DIGGRP2:D1:THReshold 1.5",
                "*ESR?",
                "TRIGger:A:TYPe WINdow",
                "TRIGger:A:WINdow:SOUrce CH1",
                "TRIGger:A:WINdow:WHEn EXITSWindow",
                "TRIGger:A:LOWerthreshold:CH1 -1",
                "TRIGger:A:UPPerthreshold:CH1 1",
                "*ESR?",
            ]
        );

        let slew = SlewRateTrigger::new(
            TriggerSource::Channel(1),
            0.2,
            0.8,
            Slope::Falling,
            TimeCondition::LessThan(1e-6),
        );
        let mut d = driver("MDO34", ok());
        d.set_trigger(&Trigger::SlewRate(slew)).await.unwrap();
        assert_eq!(
            d.t.writes()[..6],
            [
                "TRIGger:A:TYPe PULSe",
                "TRIGger:A:PULse:CLAss TRANsition",
                "TRIGger:A:TRANsition:SOUrce CH1",
                "TRIGger:A:TRANsition:POLarity NEGative",
                "TRIGger:A:TRANsition:WHEn FASTer",
                "TRIGger:A:TRANsition:DELTatime 0.000001",
            ]
        );

        let mut d = driver("DPO71254SX", ok());
        d.set_trigger(&Trigger::Window(win)).await.unwrap();
        assert_eq!(
            d.t.writes()[2..6],
            [
                "TRIGger:A:PULse:SOUrce CH1",
                "TRIGger:A:PULse:WINdow:EVENT EXITSWindow",
                "TRIGger:A:PULse:WINdow:THReshold:LOW -1",
                "TRIGger:A:PULse:WINdow:THReshold:HIGH 1",
            ]
        );
    }

    #[tokio::test]
    async fn trigger_types_rejected_before_sending() {
        let ch1 = TriggerSource::Channel(1);
        let win = Trigger::Window(WindowTrigger::new(ch1, 0.0, 1.0, WindowCondition::Enter));
        for model in ["TBS2104B", "MSO24", "MDO34"] {
            let mut d = driver(model, ok());
            assert!(
                matches!(d.set_trigger(&win).await, Err(Error::Unsupported { .. })),
                "{model}"
            );
            assert!(d.t.writes().is_empty(), "{model}");
        }
        let gt = TimeCondition::GreaterThan(1e-6);
        let invalid = [
            ("MSO54", pw(ch1, Polarity::Either, gt)),
            (
                "TBS2104B",
                pw(
                    ch1,
                    Polarity::Positive,
                    TimeCondition::Outside {
                        min: 1e-6,
                        max: 2e-6,
                    },
                ),
            ),
            (
                "DPO71254SX",
                Trigger::Runt(
                    RuntTrigger::new(ch1, 0.0, 1.0, Polarity::Positive)
                        .width(TimeCondition::LessThan(1e-6)),
                ),
            ),
            (
                "MSO54",
                Trigger::Runt(RuntTrigger::new(ch1, 1.0, 0.0, Polarity::Positive)),
            ),
            (
                "TBS2104B",
                Trigger::Runt(RuntTrigger::new(ch1, 0.0, 1.0, Polarity::Either)),
            ),
            (
                "MSO54",
                Trigger::Runt(RuntTrigger::new(
                    TriggerSource::Digital(0),
                    0.0,
                    1.0,
                    Polarity::Positive,
                )),
            ),
            (
                "MDO34",
                Trigger::SlewRate(SlewRateTrigger::new(
                    ch1,
                    0.0,
                    1.0,
                    Slope::Rising,
                    TimeCondition::Within {
                        min: 1e-6,
                        max: 2e-6,
                    },
                )),
            ),
            (
                "MDO34",
                pw(TriggerSource::Digital(16), Polarity::Positive, gt),
            ),
        ];
        for (model, t) in invalid {
            let mut d = driver(model, ok());
            let r = d.set_trigger(&t).await;
            assert!(
                matches!(r, Err(Error::InvalidArgument(_))),
                "{model} {t:?}: {r:?}"
            );
            assert!(d.t.writes().is_empty(), "{model}");
        }
        let dig = Trigger::Edge(EdgeTrigger::new(
            TriggerSource::Digital(0),
            1.0,
            Slope::Rising,
        ));
        let mut d = driver("DPO714AX", ok());
        assert!(matches!(
            d.set_trigger(&dig).await,
            Err(Error::Unsupported { .. })
        ));
    }

    #[tokio::test]
    async fn edge_on_digital_channel() {
        let dig = Trigger::Edge(EdgeTrigger::new(
            TriggerSource::Digital(12),
            1.5,
            Slope::Rising,
        ));
        let mut d = driver("MSO24", ok());
        d.set_trigger(&dig).await.unwrap();
        assert_eq!(
            d.t.writes()[1..4],
            [
                "TRIGger:A:EDGE:SOUrce DCH1_D12",
                "TRIGger:A:EDGE:SLOpe RISE",
                "DCH1_D12:THReshold 1.5"
            ]
        );
        let fake = Fake::new()
            .reply("TRIGger:A:TYPe?", "EDGE")
            .reply("TRIGger:A:EDGE:SOUrce?", "D5")
            .reply("TRIGger:A:EDGE:SLOpe?", "FALL")
            .reply("TRIGger:A:LEVel:D5?", "1.4")
            .reply("TRIGger:A:EDGE:COUPling?", "DC");
        let t = driver("MDO34", fake).trigger().await.unwrap();
        let Trigger::Edge(e) = t else { panic!("{t:?}") };
        assert_eq!((e.source, e.level), (TriggerSource::Digital(5), 1.4));
    }

    #[tokio::test]
    async fn reads_trigger_types_back() {
        let fake = Fake::new()
            .reply("TRIGger:A:TYPe?", "WIDTH")
            .reply("TRIGger:A:PULSEWidth:SOUrce?", "CH1")
            .reply("TRIGger:A:PULSEWidth:POLarity?", "POSITIVE")
            .reply("TRIGger:A:PULSEWidth:WHEn?", "OUTSIDE")
            .reply("TRIGger:A:PULSEWidth:LOWLimit?", "1.0E-6")
            .reply("TRIGger:A:PULSEWidth:HIGHLimit?", "2.0E-6")
            .reply("TRIGger:A:LEVel:CH1?", "0.5");
        let t = driver("MSO54", fake).trigger().await.unwrap();
        assert_eq!(
            t,
            pw(
                TriggerSource::Channel(1),
                Polarity::Positive,
                TimeCondition::Outside {
                    min: 1e-6,
                    max: 2e-6
                }
            )
        );

        let fake = Fake::new()
            .reply("TRIGger:A:TYPe?", "PULSE")
            .reply("TRIGger:A:PULse:CLAss?", "RUNT")
            .reply("TRIGger:A:RUNT:SOUrce?", "CH2")
            .reply("TRIGger:A:RUNT:POLarity?", "NEGATIVE")
            .reply("TRIGger:A:RUNT:WHEn?", "OCCURS")
            .reply("TRIGger:A:LOWerthreshold:CH2?", "0.2")
            .reply("TRIGger:A:UPPerthreshold:CH2?", "0.8");
        let t = driver("MDO34", fake).trigger().await.unwrap();
        assert_eq!(
            t,
            Trigger::Runt(RuntTrigger::new(
                TriggerSource::Channel(2),
                0.2,
                0.8,
                Polarity::Negative
            ))
        );

        let fake = Fake::new()
            .reply("TRIGger:A:TYPe?", "PULSE")
            .reply("TRIGger:A:PULse:CLAss?", "GLITCH")
            .reply("TRIGger:A:PULse:SOUrce?", "CH3")
            .reply("TRIGger:A:PULse:GLItch:POLarity?", "EITHER")
            .reply("TRIGger:A:PULse:GLItch:TRIGIF?", "ACCEPT")
            .reply("TRIGger:A:PULse:GLItch:WIDth?", "2.0E-9")
            .reply("TRIGger:A:LEVel:CH3?", "0.5");
        let t = driver("DPO71254SX", fake).trigger().await.unwrap();
        assert_eq!(
            t,
            pw(
                TriggerSource::Channel(3),
                Polarity::Either,
                TimeCondition::LessThan(2e-9)
            )
        );

        let fake = Fake::new()
            .reply("TRIGger:A:TYPe?", "TIMEOUT")
            .reply("TRIGger:A:TIMEOut:SOUrce?", "CH2_D1")
            .reply("TRIGger:A:TIMEOut:POLarity?", "STAYSHIGH")
            .reply("TRIGger:A:TIMEOut:TIMe?", "1.0E-3")
            .reply("DIGGRP2:D1:THReshold?", "1.5");
        let t = driver("MSO54", fake).trigger().await.unwrap();
        assert_eq!(
            t,
            Trigger::Timeout(TimeoutTrigger::new(
                TriggerSource::Digital(9),
                1.5,
                LevelState::High,
                1e-3
            ))
        );

        let fake = Fake::new()
            .reply("TRIGger:A:TYPe?", "TRANSITION")
            .reply("TRIGger:A:TRANsition:SOUrce?", "CH1")
            .reply("TRIGger:A:TRANsition:POLarity?", "EITHER")
            .reply("TRIGger:A:TRANsition:WHEn?", "SLOWER")
            .reply("TRIGger:A:TRANsition:DELTatime?", "1.0E-6")
            .reply("TRIGger:A:LOWerthreshold:CH1?", "0.2")
            .reply("TRIGger:A:UPPerthreshold:CH1?", "0.8");
        let t = driver("MSO54", fake).trigger().await.unwrap();
        assert_eq!(
            t,
            Trigger::SlewRate(SlewRateTrigger::new(
                TriggerSource::Channel(1),
                0.2,
                0.8,
                Slope::Either,
                TimeCondition::GreaterThan(1e-6)
            ))
        );

        let fake = Fake::new()
            .reply("TRIGger:A:TYPe?", "WINDOW")
            .reply("TRIGger:A:WINdow:SOUrce?", "CH1")
            .reply("TRIGger:A:WINdow:WHEn?", "INSIDEGREATER");
        assert!(matches!(
            driver("MSO54", fake).trigger().await,
            Err(Error::Unsupported { .. })
        ));
    }

    #[tokio::test]
    async fn trigger_holdoff_per_family() {
        let mut d = driver("MSO54", ok());
        d.set_trigger_holdoff(Some(1e-6)).await.unwrap();
        let mut mdo = driver("MDO34", ok());
        mdo.set_trigger_holdoff(None).await.unwrap();
        let mut dpo = driver("DPO71254SX", ok());
        dpo.set_trigger_holdoff(None).await.unwrap();
        assert_eq!(
            d.t.writes(),
            [
                "TRIGger:A:HOLDoff:BY TIMe",
                "TRIGger:A:HOLDoff:TIMe 0.000001",
                "*ESR?"
            ]
        );
        assert_eq!(mdo.t.writes()[0], "TRIGger:A:HOLDoff:TIMe 0.00000002");
        assert_eq!(dpo.t.writes()[0], "TRIGger:A:HOLDoff:BY DEFAult");
        assert!(
            driver("MSO24", ok())
                .set_trigger_holdoff(Some(-1.0))
                .await
                .is_err()
        );

        let fake = Fake::new()
            .reply("TRIGger:A:HOLDoff:BY?", "TIME")
            .reply("TRIGger:A:HOLDoff:TIMe?", "1.2E-6");
        assert_eq!(
            driver("MSO54", fake).trigger_holdoff().await.unwrap(),
            Some(1.2e-6)
        );
        let fake = Fake::new().reply("TRIGger:A:HOLDoff:TIMe?", "20.0E-9");
        assert_eq!(
            driver("TBS2104B", fake).trigger_holdoff().await.unwrap(),
            None
        );
        let fake = Fake::new().reply("TRIGger:A:HOLDoff:BY?", "DEFAULT");
        assert_eq!(
            driver("DPO71254SX", fake).trigger_holdoff().await.unwrap(),
            None
        );
    }

    // ---- Math -------------------------------------------------------------

    #[tokio::test]
    async fn modern_math_adds_defines_and_deletes() {
        let fake = ok().reply_seq("MATH:LIST?", ["MATH1", "MATH1,MATH2"]);
        let mut d = driver("MSO54", fake);
        let sub = MathFunction::Subtract(Source::Channel(1), Source::Reference(2));
        d.set_math(2, Some(&sub)).await.unwrap();
        d.set_math(2, None).await.unwrap();
        assert_eq!(
            d.t.writes(),
            [
                "MATH:LIST?",
                "MATH:ADDNew \"MATH2\"",
                "MATH:MATH2:TYPe BASic",
                "MATH:MATH2:SOUrce1 CH1",
                "MATH:MATH2:SOUrce2 REF2",
                "MATH:MATH2:FUNCtion SUBtract",
                "DISplay:WAVEView1:MATH:MATH2:STATE ON",
                "*ESR?",
                "MATH:LIST?",
                "MATH:DELete \"MATH2\"",
                "*ESR?",
            ]
        );

        let fake = ok().reply("MATH:LIST?", "MATH1");
        let mut d = driver("MSO54", fake);
        let fft = FftConfig::new(Source::Channel(1))
            .window(FftWindow::FlatTop)
            .unit(SpectrumUnit::Dbm);
        d.set_math(1, Some(&MathFunction::Fft(fft))).await.unwrap();
        assert_eq!(
            d.t.writes()[1..6],
            [
                "MATH:MATH1:TYPe FFT",
                "MATH:MATH1:SOUrce1 CH1",
                "MATH:MATH1:SPECTral:WINdow FLATTOP2",
                "MATH:MATH1:SPECTral:MAG DBM",
                "DISplay:WAVEView1:MATH:MATH1:STATE ON",
            ]
        );
    }

    #[tokio::test]
    async fn math_rejected_before_sending() {
        let blackman =
            MathFunction::Fft(FftConfig::new(Source::Channel(1)).window(FftWindow::Blackman));
        let span = MathFunction::Fft(FftConfig::new(Source::Channel(1)).span(1e6));
        let div = MathFunction::Divide(Source::Channel(1), Source::Channel(2));
        let dig = MathFunction::Add(Source::Digital(0), Source::Channel(2));
        let cases: [(&str, u8, &MathFunction, bool); 7] = [
            ("MSO54", 1, &blackman, false),
            ("MSO54", 1, &span, true),
            ("MSO54", 1, &dig, false),
            ("TBS2104B", 1, &div, false),
            ("TBS2104B", 1, &span, true),
            ("MDO34", 2, &div, false),
            ("DPO71254SX", 1, &span, true),
        ];
        for (model, n, f, unsupported) in cases {
            let mut d = driver(model, ok());
            let r = d.set_math(n, Some(f)).await;
            if unsupported {
                assert!(
                    matches!(r, Err(Error::Unsupported { .. })),
                    "{model}: {r:?}"
                );
            } else {
                assert!(
                    matches!(r, Err(Error::InvalidArgument(_))),
                    "{model}: {r:?}"
                );
            }
            assert!(d.t.writes().is_empty(), "{model}");
        }
    }

    #[tokio::test]
    async fn legacy_math_commands() {
        let add = MathFunction::Add(Source::Channel(1), Source::Channel(2));
        let mut tbs = driver("TBS2104B", ok());
        tbs.set_math(1, Some(&add)).await.unwrap();
        tbs.set_math(1, None).await.unwrap();
        assert_eq!(
            tbs.t.writes(),
            [
                "MATH:DEFINE \"CH1+CH2\"",
                "SELect:MATH ON",
                "*ESR?",
                "SELect:MATH OFF",
                "*ESR?"
            ]
        );
        let mut dpo = driver("DPO71254SX", ok());
        dpo.set_math(
            3,
            Some(&MathFunction::Multiply(
                Source::Math(1),
                Source::Reference(4),
            )),
        )
        .await
        .unwrap();
        assert_eq!(
            dpo.t.writes()[..2],
            ["MATH3:DEFine \"MATH1*REF4\"", "SELect:MATH3 ON"]
        );
        let mut mdo = driver("MDO34", ok());
        let fft = FftConfig::new(Source::Channel(2))
            .window(FftWindow::Hann)
            .unit(SpectrumUnit::Linear);
        mdo.set_math(1, Some(&MathFunction::Fft(fft)))
            .await
            .unwrap();
        assert_eq!(
            mdo.t.writes()[..5],
            [
                "MATH:TYPe FFT",
                "MATH:DEFine \"FFT(CH2)\"",
                "MATH:SPECTral:WINdow HANning",
                "MATH:SPECTral:MAG LINEAr",
                "SELect:MATH ON",
            ]
        );
    }

    #[tokio::test]
    async fn reads_math_back() {
        let fake = Fake::new()
            .reply("MATH:LIST?", "MATH1,MATH3")
            .reply("MATH:MATH3:TYPe?", "BASIC")
            .reply("MATH:MATH3:SOUrce1?", "CH1")
            .reply("MATH:MATH3:SOUrce2?", "MATH1")
            .reply("MATH:MATH3:FUNCtion?", "DIVIDE");
        let mut d = driver("MSO54", fake);
        assert_eq!(
            d.math(3).await.unwrap(),
            Some(MathFunction::Divide(Source::Channel(1), Source::Math(1)))
        );
        assert_eq!(d.math(2).await.unwrap(), None);

        let fake = Fake::new()
            .reply("MATH:LIST?", "MATH1")
            .reply("MATH:MATH1:TYPe?", "FFT")
            .reply("MATH:MATH1:SOUrce1?", "CH2")
            .reply("MATH:MATH1:SPECTral:WINdow?", "BLACKMANHARRIS")
            .reply("MATH:MATH1:SPECTral:MAG?", "DBM");
        let Some(MathFunction::Fft(c)) = driver("MSO54", fake).math(1).await.unwrap() else {
            panic!("not an FFT")
        };
        assert_eq!(
            (c.source, c.window, c.unit),
            (
                Source::Channel(2),
                Some(FftWindow::BlackmanHarris),
                Some(SpectrumUnit::Dbm)
            )
        );

        let fake = Fake::new()
            .reply("SELect:MATH?", "1")
            .reply("MATH:TYPe?", "FFT")
            .reply("MATH:DEFine?", "\"FFT( CH1 )\"")
            .reply("MATH:SPECTral:WINdow?", "HAMMING")
            .reply("MATH:SPECTral:MAG?", "DB");
        let Some(MathFunction::Fft(c)) = driver("MDO34", fake).math(1).await.unwrap() else {
            panic!("not an FFT")
        };
        assert_eq!(
            (c.source, c.window),
            (Source::Channel(1), Some(FftWindow::Hamming))
        );

        let fake = Fake::new()
            .reply("SELect:MATH?", "1")
            .reply("MATH:DEFine?", "\"CH2-CH1\"");
        assert_eq!(
            driver("TBS2104B", fake).math(1).await.unwrap(),
            Some(MathFunction::Subtract(
                Source::Channel(2),
                Source::Channel(1)
            ))
        );
        let fake = Fake::new().reply("SELect:MATH2?", "0");
        assert_eq!(driver("DPO71254SX", fake).math(2).await.unwrap(), None);
    }

    fn f64_block(samples: &[f64]) -> Vec<u8> {
        let payload: Vec<u8> = samples.iter().flat_map(|v| v.to_be_bytes()).collect();
        let len = payload.len().to_string();
        let mut block = format!("#{}{len}", len.len()).into_bytes();
        block.extend(payload);
        block
    }

    #[tokio::test]
    async fn reads_spectrum_in_dbm() {
        let fake = Fake::new()
            .reply("MATH:MATH1:TYPe?", "FFT")
            .reply("MATH:MATH1:SPECTral:MAG?", "DBM")
            .reply("HORizontal:RECOrdlength?", "2")
            .reply("WFMOutpre:BYT_Nr?", "8")
            .reply("WFMOutpre:BN_Fmt?", "FP")
            .reply("WFMOutpre:BYT_Or?", "MSB")
            .reply("WFMOutpre:NR_Pt?", "2")
            .reply("WFMOutpre:XINcr?", "1.0E3")
            .reply("WFMOutpre:XZEro?", "0")
            .reply("WFMOutpre:PT_Off?", "0")
            .reply("WFMOutpre:YMUlt?", "1")
            .reply("WFMOutpre:YOFf?", "0")
            .reply("WFMOutpre:YZEro?", "0")
            .reply_bytes("CURVe?", f64_block(&[13.0103, -6.9897]));
        let s = driver("MSO54", fake).read_spectrum(1).await.unwrap();
        assert_eq!((s.f0, s.df, s.unit), (0.0, 1e3, SpectrumUnit::Dbm));
        assert_eq!(s.values, [13.0103, -6.9897]);

        let fake = Fake::new().reply("MATH:MATH1:TYPe?", "BASIC");
        assert!(matches!(
            driver("MSO54", fake).read_spectrum(1).await,
            Err(Error::InvalidArgument(_))
        ));
        assert!(matches!(
            driver("DPO71254SX", Fake::new()).read_spectrum(1).await,
            Err(Error::Unsupported { .. })
        ));
    }

    // ---- Digital channels ------------------------------------------------

    #[tokio::test]
    async fn digital_channels_per_family() {
        let cfg = DigitalConfig::new().enabled(true).threshold(1.4);
        let mut d = driver("MSO54", ok());
        d.configure_digital(10, &cfg).await.unwrap();
        let mut m2 = driver("MSO24", ok());
        m2.configure_digital(15, &cfg).await.unwrap();
        let mut mdo = driver("MDO34", ok());
        mdo.configure_digital(3, &cfg).await.unwrap();
        assert_eq!(
            d.t.writes()[..2],
            [
                "DISplay:WAVEView1:CH2_D2:STATE ON",
                "DIGGRP2:D2:THReshold 1.4"
            ]
        );
        assert_eq!(
            m2.t.writes()[..2],
            [
                "DISplay:WAVEView1:DCH1_D15:STATE ON",
                "DCH1_D15:THReshold 1.4"
            ]
        );
        assert_eq!(mdo.t.writes()[..2], ["SELect:D3 ON", "D3:THReshold 1.4"]);

        // MSO54 has 4 inputs: D32 would be on CH5.
        assert!(matches!(
            driver("MSO54", ok()).configure_digital(32, &cfg).await,
            Err(Error::InvalidArgument(_))
        ));
        assert!(matches!(
            driver("MDO34", ok()).configure_digital(16, &cfg).await,
            Err(Error::InvalidArgument(_))
        ));
        for model in ["DPO714AX", "TBS2104B", "DPO71254SX"] {
            assert!(matches!(
                driver(model, ok()).configure_digital(0, &cfg).await,
                Err(Error::Unsupported { .. })
            ));
        }

        let fake = Fake::new()
            .reply("SELect:D7?", "0")
            .reply("D7:THReshold?", "1.25");
        let c = driver("MDO34", fake).digital(7).await.unwrap();
        assert_eq!((c.enabled, c.threshold), (Some(false), Some(1.25)));
    }

    #[tokio::test]
    async fn reads_digital_waveform_as_states() {
        let fake = Fake::new()
            .reply("HORizontal:RECOrdlength?", "3")
            .reply("WFMOutpre:BYT_Nr?", "1")
            .reply("WFMOutpre:BN_Fmt?", "RP")
            .reply("WFMOutpre:BYT_Or?", "MSB")
            .reply("WFMOutpre:NR_Pt?", "3")
            .reply("WFMOutpre:XINcr?", "1.0E-9")
            .reply("WFMOutpre:XZEro?", "0")
            .reply("WFMOutpre:PT_Off?", "0")
            .reply_bytes("CURVe?", b"#13\x00\x01\x01\n".to_vec());
        let mut d = driver("MSO54", fake);
        let wf = d.read_waveform(Source::Digital(3)).await.unwrap();
        assert_eq!(wf.values, [0.0, 1.0, 1.0]);
        let w = d.t.writes();
        assert_eq!(
            w[1..4],
            ["DATa:SOUrce CH1_D3", "DATa:ENCdg RIBinary", "DATa:WIDth 1"]
        );
        assert!(!w.iter().any(|c| c.contains("YMUlt")));
    }

    // ---- Segments, setups, references --------------------------------------

    #[tokio::test]
    async fn fastframe_segments() {
        let mut d = driver("MSO54", ok());
        d.configure_segments(Some(100)).await.unwrap();
        d.configure_segments(None).await.unwrap();
        assert_eq!(
            d.t.writes(),
            [
                "HORizontal:FASTframe:COUNt 100",
                "HORizontal:FASTframe:STATE ON",
                "*ESR?",
                "HORizontal:FASTframe:STATE OFF",
                "*ESR?"
            ]
        );
        let fake = Fake::new()
            .reply("HORizontal:FASTframe:STATE?", "1")
            .reply("HORizontal:FASTframe:COUNt?", "100")
            .reply("SELect:CH1?", "1")
            .reply("HORizontal:MODE:RECOrdlength?", "1")
            .reply("WFMOutpre:BYT_Nr?", "2")
            .reply("WFMOutpre:BN_Fmt?", "RI")
            .reply("WFMOutpre:BYT_Or?", "MSB")
            .reply("WFMOutpre:NR_Pt?", "1")
            .reply("WFMOutpre:XINcr?", "1.0E-9")
            .reply("WFMOutpre:XZEro?", "0")
            .reply("WFMOutpre:PT_Off?", "0")
            .reply("WFMOutpre:YMUlt?", "1.0E-3")
            .reply("WFMOutpre:YOFf?", "0")
            .reply("WFMOutpre:YZEro?", "0")
            .reply_bytes("CURVe?", i16_block(&[500]));
        let mut d = driver("DPO71254SX", fake);
        assert_eq!(d.segments().await.unwrap(), Some(100));
        let wf = d.read_segment(Source::Channel(1), 7).await.unwrap();
        assert_eq!(wf.values, [0.5]);
        let w = d.t.writes();
        let i = w.iter().position(|c| *c == "DATa:FRAMESTARt 7").unwrap();
        assert_eq!(w[i + 1], "DATa:FRAMESTOP 7");
        assert!(matches!(
            d.read_segment(Source::Channel(1), 101).await,
            Err(Error::InvalidArgument(_))
        ));
        assert!(matches!(
            driver("MSO24", ok()).configure_segments(Some(2)).await,
            Err(Error::Unsupported { .. })
        ));
    }

    #[tokio::test]
    async fn setup_slots_and_transfer() {
        let mut d = driver("MDO34", ok());
        d.save_setup(3).await.unwrap();
        d.recall_setup(3).await.unwrap();
        assert_eq!(
            d.t.writes(),
            ["*SAV 3", "*ESR?", "*RCL 3", "HEADer OFF", "*ESR?"]
        );
        assert!(matches!(
            driver("TBS2104B", ok()).save_setup(11).await,
            Err(Error::InvalidArgument(_))
        ));
        assert!(matches!(
            driver("MSO54", ok()).save_setup(1).await,
            Err(Error::Unsupported { .. })
        ));

        let set = ":ACQUIRE:STATE 1;:HEADER 1;:CH1:SCALE 1.0E0";
        let mut d = driver("MSO54", ok().reply("SET?", set));
        let bytes = d.setup().await.unwrap();
        assert_eq!(bytes, set.as_bytes());
        d.restore_setup(&bytes).await.unwrap();
        assert_eq!(d.t.writes(), ["SET?", set, "HEADer OFF", "*ESR?"]);
        assert!(d.restore_setup(&[0xFF, 0xFE]).await.is_err());
    }

    #[tokio::test]
    async fn references_per_family() {
        let mut d = driver("MSO54", ok().reply("BUSY?", "0"));
        d.save_reference(Source::Math(2), 5).await.unwrap();
        d.show_reference(5, true).await.unwrap();
        assert_eq!(
            d.t.writes(),
            [
                "SAVe:WAVEform MATH2,REF5",
                "BUSY?",
                "*ESR?",
                "DISplay:WAVEView1:REF:REF5:STATE ON",
                "*ESR?"
            ]
        );
        let mut tbs = driver("TBS2104B", ok());
        tbs.show_reference(2, false).await.unwrap();
        assert_eq!(tbs.t.writes()[0], "SELect:REF2 OFF");
        for (model, src, r) in [
            ("TBS2104B", Source::Channel(1), 3),
            ("TBS2104B", Source::Reference(1), 2),
            ("MDO34", Source::Digital(0), 1),
            ("DPO71254SX", Source::Channel(1), 5),
        ] {
            let mut d = driver(model, ok());
            assert!(matches!(
                d.save_reference(src, r).await,
                Err(Error::InvalidArgument(_))
            ));
            assert!(d.t.writes().is_empty(), "{model}");
        }
    }

    #[test]
    fn features_per_family() {
        use Feature::*;
        let has = |f: Family, x: Feature| features(f).contains(x);
        for f in [
            Family::Mso2,
            Family::Mso456,
            Family::Dpo7,
            Family::Mdo3,
            Family::Tbs2000b,
            Family::Dpo70000,
        ] {
            for x in [
                PulseWidthTrigger,
                RuntTrigger,
                TriggerHoldoff,
                Math,
                SetupTransfer,
                References,
            ] {
                assert!(has(f, x), "{f} {x}");
            }
        }
        assert!(has(Family::Mso456, WindowTrigger) && !has(Family::Mso2, WindowTrigger));
        assert!(!has(Family::Tbs2000b, TimeoutTrigger) && !has(Family::Tbs2000b, Fft));
        assert!(has(Family::Mdo3, DigitalChannels) && !has(Family::Dpo7, DigitalChannels));
        assert!(has(Family::Dpo70000, Segmented) && !has(Family::Dpo70000, Fft));
        assert!(has(Family::Mdo3, SetupSlots) && !has(Family::Mso456, SetupSlots));
    }

    #[test]
    fn parses_sources_and_expressions() {
        assert_eq!(
            parse_trigger_source("CH3_D7"),
            Some(TriggerSource::Digital(23))
        );
        assert_eq!(
            parse_trigger_source("DCH1_D12"),
            Some(TriggerSource::Digital(12))
        );
        assert_eq!(
            parse_trigger_source("AUXILIARY"),
            Some(TriggerSource::External)
        );
        assert_eq!(
            parse_math_expr("\"REF1 * MATH\""),
            Some(MathExpr::Arith(MathFunction::Multiply(
                Source::Reference(1),
                Source::Math(1)
            )))
        );
        assert_eq!(parse_math_expr("\"INTG(CH1)\""), None);
    }
}
