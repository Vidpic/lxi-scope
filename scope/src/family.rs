//! Supported instrument families, their LAN protocols, and `*IDN?` detection.
//!
//! The list follows `docs/manuals.md`: families that are still sold (or
//! that we own) and speak VXI-11 or HiSLIP.

use std::fmt;

use lxi_transport::Identity;

/// LAN protocol. Raw sockets are not supported: they cannot frame binary
/// waveform data.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum Protocol {
    /// VXI-11, `TCPIP::<host>::inst0::INSTR`. Every LXI scope has it.
    Vxi11,
    /// HiSLIP, `TCPIP::<host>::hislip0::INSTR`, TCP port 4880. Faster.
    Hislip,
}

impl fmt::Display for Protocol {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(match self {
            Self::Vxi11 => "VXI-11",
            Self::Hislip => "HiSLIP",
        })
    }
}

/// Instrument manufacturer.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum Vendor {
    /// Rohde & Schwarz.
    RohdeSchwarz,
    /// Rigol.
    Rigol,
    /// Tektronix.
    Tektronix,
    /// Teledyne LeCroy.
    TeledyneLecroy,
}

impl Vendor {
    /// Vendor from the manufacturer field of `*IDN?`.
    pub fn from_manufacturer(manufacturer: &str) -> Option<Self> {
        let m = manufacturer.to_ascii_uppercase();
        if m.contains("ROHDE") || m.starts_with("R&S") {
            Some(Self::RohdeSchwarz)
        } else if m.contains("RIGOL") {
            Some(Self::Rigol)
        } else if m.contains("TEKTRONIX") {
            Some(Self::Tektronix)
        } else if m.contains("LECROY") {
            Some(Self::TeledyneLecroy)
        } else {
            None
        }
    }
}

impl fmt::Display for Vendor {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(match self {
            Self::RohdeSchwarz => "Rohde & Schwarz",
            Self::Rigol => "Rigol",
            Self::Tektronix => "Tektronix",
            Self::TeledyneLecroy => "Teledyne LeCroy",
        })
    }
}

const VXI: &[Protocol] = &[Protocol::Vxi11];
const BOTH: &[Protocol] = &[Protocol::Hislip, Protocol::Vxi11];

macro_rules! families {
    ($( $(#[$doc:meta])* $variant:ident => $vendor:ident, $name:literal, $protocols:ident, $manual:literal; )*) => {
        /// An instrument family: models that share one programming manual
        /// and SCPI dialect.
        #[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
        #[non_exhaustive]
        pub enum Family {
            $( $(#[$doc])* $variant, )*
        }

        impl Family {
            /// Every supported family.
            pub const ALL: &'static [Family] = &[$(Family::$variant),*];

            /// Manufacturer of the family.
            pub fn vendor(self) -> Vendor {
                match self { $(Self::$variant => Vendor::$vendor,)* }
            }

            /// Marketing name, e.g. `"RTM3000"`.
            pub fn name(self) -> &'static str {
                match self { $(Self::$variant => $name,)* }
            }

            /// LAN protocols the programming manual documents, preferred first.
            pub fn protocols(self) -> &'static [Protocol] {
                match self { $(Self::$variant => $protocols,)* }
            }

            /// Programming manual, relative to `docs/manuals/`.
            pub fn manual(self) -> &'static str {
                match self { $(Self::$variant => $manual,)* }
            }
        }
    };
}

families! {
    // ---- Rohde & Schwarz ------------------------------------------------
    /// RTH1000 Scope Rider (handheld).
    Rth1000 => RohdeSchwarz, "RTH1000", VXI, "rohde-schwarz/rth1000-en21.pdf";
    /// RTB2000 and its successor RTB 2.
    Rtb2000 => RohdeSchwarz, "RTB2000", VXI, "rohde-schwarz/rtb2-en03.pdf";
    /// RTM3000.
    Rtm3000 => RohdeSchwarz, "RTM3000", VXI, "rohde-schwarz/rtm3000-en12.pdf";
    /// RTA4000.
    Rta4000 => RohdeSchwarz, "RTA4000", VXI, "rohde-schwarz/rta4000-en11.pdf";
    /// MXO 3.
    Mxo3 => RohdeSchwarz, "MXO 3", BOTH, "rohde-schwarz/mxo3-en08.pdf";
    /// MXO 4.
    Mxo4 => RohdeSchwarz, "MXO 4", BOTH, "rohde-schwarz/mxo4-en20.pdf";
    /// MXO 5.
    Mxo5 => RohdeSchwarz, "MXO 5", BOTH, "rohde-schwarz/mxo5-en15.pdf";
    /// MXO 5C.
    Mxo5c => RohdeSchwarz, "MXO 5C", BOTH, "rohde-schwarz/mxo5c-en13.pdf";
    /// RTO6.
    Rto6 => RohdeSchwarz, "RTO6", BOTH, "rohde-schwarz/rto6-en14.pdf";
    /// RTP.
    Rtp => RohdeSchwarz, "RTP", BOTH, "rohde-schwarz/rtp1803-en10.pdf";

    // ---- Rigol (all: VXI-11 only, the guides document "LXI" only) -------
    /// DS1000Z / MSO1000Z.
    Ds1000z => Rigol, "DS1000Z", VXI, "rigol/ds1000z-2015-12.pdf";
    /// DS2000A / MSO2000A.
    Ds2000a => Rigol, "DS2000A", VXI, "rigol/ds2000a-2019-05.pdf";
    /// DHO800 / DHO900.
    Dho800 => Rigol, "DHO800/900", VXI, "rigol/dho800-dho900-2025-04.pdf";
    /// DHO1000.
    Dho1000 => Rigol, "DHO1000", VXI, "rigol/dho1000-dho4000-2022-12.pdf";
    /// DHO4000.
    Dho4000 => Rigol, "DHO4000", VXI, "rigol/dho1000-dho4000-2022-12.pdf";
    /// DHO5000 / MHO5000.
    Dho5000 => Rigol, "DHO5000/MHO5000", VXI, "rigol/dho5000-mho5000-2024-12.pdf";
    /// MSO5000.
    Mso5000 => Rigol, "MSO5000", VXI, "rigol/mso5000-2025-05.pdf";
    /// DS7000 / MSO7000.
    Ds7000 => Rigol, "DS7000", VXI, "rigol/ds7000-2019-09.pdf";
    /// MSO8000 and MSO8000A.
    Mso8000 => Rigol, "MSO8000", VXI, "rigol/mso8000-2024-06.pdf";
    /// DS8000-R.
    Ds8000r => Rigol, "DS8000-R", VXI, "rigol/ds8000-r-2020-11.pdf";
    /// DS70000.
    Ds70000 => Rigol, "DS70000", VXI, "rigol/ds70000-2024-10.pdf";

    // ---- Tektronix ------------------------------------------------------
    // HiSLIP is off by default where it exists (`HISLip:ENABle`), so
    // automatic negotiation falls back to VXI-11 unless the user enabled it.
    /// TBS2000B. VXI-11 support is not clearly documented; verify on hardware.
    Tbs2000b => Tektronix, "TBS2000B", VXI, "tektronix/tbs2000b-077114904.pdf";
    /// 2 Series MSO.
    Mso2 => Tektronix, "2 Series MSO", BOTH, "tektronix/mso2-077177608.pdf";
    /// 3 Series MDO.
    Mdo3 => Tektronix, "3 Series MDO", VXI, "tektronix/mdo3-077149806.pdf";
    /// 4/5/6 Series MSO, including B models, MSO58LP and LPD64.
    Mso456 => Tektronix, "4/5/6 Series MSO", BOTH, "tektronix/mso456-077189805.pdf";
    /// 7 Series DPO.
    Dpo7 => Tektronix, "7 Series DPO", BOTH, "tektronix/dpo7-077186004.pdf";
    /// DPO70000SX, MSO/DPO70000DX and C.
    Dpo70000 => Tektronix, "DPO70000", VXI, "tektronix/dpo70000-077001026.pdf";

    // ---- Teledyne LeCroy ------------------------------------------------
    // All MAUI scopes share one command set (one MAUI manual). VXI-11
    // needs the remote interface set to "LXI" on the scope (default: VICP).
    /// WaveSurfer 3000z.
    WaveSurfer3000z => TeledyneLecroy, "WaveSurfer 3000z", VXI, "teledyne-lecroy/maui-2026-02.pdf";
    /// WaveSurfer 4000HD.
    WaveSurfer4000hd => TeledyneLecroy, "WaveSurfer 4000HD", VXI, "teledyne-lecroy/maui-2026-02.pdf";
    /// HDO4000 / HDO4000A.
    Hdo4000a => TeledyneLecroy, "HDO4000A", VXI, "teledyne-lecroy/maui-2026-02.pdf";
    /// HDO6000B.
    Hdo6000b => TeledyneLecroy, "HDO6000B", VXI, "teledyne-lecroy/maui-2026-02.pdf";
    /// HDO8000A and MDA800A.
    Hdo8000a => TeledyneLecroy, "HDO8000A", VXI, "teledyne-lecroy/maui-2026-02.pdf";
    /// WaveRunner 8000HD.
    WaveRunner8000hd => TeledyneLecroy, "WaveRunner 8000HD", VXI, "teledyne-lecroy/maui-2026-02.pdf";
    /// WaveRunner 9000 and 8000-R.
    WaveRunner9000 => TeledyneLecroy, "WaveRunner 9000", VXI, "teledyne-lecroy/maui-2026-02.pdf";
    /// WavePro HD.
    WaveProHd => TeledyneLecroy, "WavePro HD", VXI, "teledyne-lecroy/maui-2026-02.pdf";
    /// LabMaster 10Zi-A and WaveMaster 8Zi-B.
    LabMaster => TeledyneLecroy, "LabMaster / WaveMaster", VXI, "teledyne-lecroy/maui-2026-02.pdf";
}

impl Family {
    /// Whether the programming manual documents `protocol`; see
    /// [`Self::protocols`].
    pub fn supports(self, protocol: Protocol) -> bool {
        self.protocols().contains(&protocol)
    }

    /// Family of the instrument that sent this `*IDN?` response.
    ///
    /// Matches on the model number prefix. LeCroy model strings are not
    /// shown in the collected manuals; both the short (`WR8208HD`) and the
    /// long form (`WAVERUNNER8208HD`) are accepted.
    pub fn from_identity(id: &Identity) -> Option<Self> {
        let model = normalize_model(&id.model);
        let m = ModelNumber::parse(&model);
        match Vendor::from_manufacturer(&id.manufacturer)? {
            Vendor::RohdeSchwarz => rohde_schwarz(&model),
            Vendor::Rigol => rigol(&m),
            Vendor::Tektronix => tektronix(&m),
            Vendor::TeledyneLecroy => lecroy(&m),
        }
    }
}

impl fmt::Display for Family {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "{} {}", self.vendor(), self.name())
    }
}

/// Number of analog channels, guessed from the model number.
///
/// All four vendors end the numeric part of the model with the channel
/// count: DS110**4**Z, RTM300**4**, MSO5**8**, HDO410**4**A, WR820**8**HD.
/// Returns `None` when the model string has no such digit (`RTO6`, `MXO4`,
/// `RTP`); drivers then ask the instrument or the caller sets it.
pub fn channels_from_model(model: &str) -> Option<u8> {
    let model = normalize_model(model);
    let m = ModelNumber::parse(&model);
    if m.digits.len() < 2 {
        return None;
    }
    let last = m.digits.as_bytes()[m.digits.len() - 1] - b'0';
    matches!(last, 1 | 2 | 4 | 6 | 8).then_some(last)
}

fn normalize_model(model: &str) -> String {
    model
        .chars()
        .filter(|c| !c.is_whitespace())
        .collect::<String>()
        .to_ascii_uppercase()
}

/// A model string split as `<letters><digits><suffix>`, e.g. `DS` `1104` `Z`.
struct ModelNumber<'a> {
    prefix: &'a str,
    digits: &'a str,
    suffix: &'a str,
}

impl<'a> ModelNumber<'a> {
    fn parse(model: &'a str) -> Self {
        let p = model
            .find(|c: char| c.is_ascii_digit())
            .unwrap_or(model.len());
        let rest = &model[p..];
        let d = rest
            .find(|c: char| !c.is_ascii_digit())
            .unwrap_or(rest.len());
        Self {
            prefix: &model[..p],
            digits: &rest[..d],
            suffix: &rest[d..],
        }
    }

    fn first_digit(&self) -> Option<char> {
        self.digits.chars().next()
    }
}

fn rohde_schwarz(model: &str) -> Option<Family> {
    use Family::*;
    // Order matters: MXO5C before MXO5.
    const TABLE: &[(&str, Family)] = &[
        ("RTH", Rth1000),
        ("RTB2", Rtb2000),
        ("RTM3", Rtm3000),
        ("RTA4", Rta4000),
        ("MXO5C", Mxo5c),
        ("MXO5", Mxo5),
        ("MXO4", Mxo4),
        ("MXO3", Mxo3),
        ("RTO6", Rto6),
        ("RTP", Rtp),
    ];
    // MXO 5C models are e.g. "MXO54C": the C comes after the channel digit.
    if model.starts_with("MXO5") && model.ends_with('C') {
        return Some(Mxo5c);
    }
    TABLE
        .iter()
        .find(|(p, _)| model.starts_with(p))
        .map(|(_, f)| *f)
}

fn rigol(m: &ModelNumber) -> Option<Family> {
    use Family::*;
    let n = m.digits.len();
    let first = m.first_digit()?;
    match (m.prefix, first, n) {
        ("DS" | "MSO", '1', 4) if m.suffix.starts_with('Z') => Some(Ds1000z),
        ("DS" | "MSO", '2', 4) if m.suffix.starts_with('A') => Some(Ds2000a),
        ("DHO", '8' | '9', 3) => Some(Dho800),
        ("DHO", '1', 4) => Some(Dho1000),
        ("DHO", '4', 4) => Some(Dho4000),
        ("DHO" | "MHO", '5', 4) => Some(Dho5000),
        ("MSO", '5', 4) => Some(Mso5000),
        ("DS" | "MSO", '7', 4) => Some(Ds7000),
        ("DS", '7', 5) => Some(Ds70000),
        ("MSO", '8', 4) => Some(Mso8000),
        ("DS", '8', 4) if m.suffix.starts_with("-R") => Some(Ds8000r),
        _ => None,
    }
}

fn tektronix(m: &ModelNumber) -> Option<Family> {
    use Family::*;
    let n = m.digits.len();
    let first = m.first_digit()?;
    match (m.prefix, first, n) {
        ("TBS", '2', 4) => Some(Tbs2000b),
        ("MSO", '2', 2) => Some(Mso2),
        ("MDO", '3', 2) => Some(Mdo3),
        ("MSO", '4' | '5' | '6', 2) | ("LPD", '6', 2) => Some(Mso456),
        ("DPO", '7', 3) if m.suffix.starts_with("AX") => Some(Dpo7),
        ("DPO" | "MSO", '7', 5) => Some(Dpo70000),
        _ => None,
    }
}

fn lecroy(m: &ModelNumber) -> Option<Family> {
    use Family::*;
    let prefix = match m.prefix {
        "WAVESURFER" => "WS",
        "WAVERUNNER" => "WR",
        "WAVEPRO" => "WP",
        "WAVEMASTER" => "WM",
        "LABMASTER" => "LM",
        p => p,
    };
    let first = m.first_digit();
    match (prefix, first) {
        ("WS", Some('3')) => Some(WaveSurfer3000z),
        ("WS", Some('4')) => Some(WaveSurfer4000hd),
        ("HDO", Some('4')) => Some(Hdo4000a),
        ("HDO", Some('6')) => Some(Hdo6000b),
        ("HDO", Some('8')) | ("MDA", Some('8')) => Some(Hdo8000a),
        ("WR", Some('8')) if m.suffix.starts_with("HD") => Some(WaveRunner8000hd),
        ("WR", Some('8')) if m.suffix.starts_with("-R") => Some(WaveRunner9000),
        ("WR", Some('9')) => Some(WaveRunner9000),
        ("WP", _) if m.suffix.starts_with("HD") => Some(WaveProHd),
        // MCM-Zi-A is the LabMaster acquisition module.
        ("LM" | "WM" | "SDA" | "DDA" | "MCM", _) => Some(LabMaster),
        _ => None,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn detect(idn: &str) -> Option<Family> {
        Family::from_identity(&Identity::parse(idn))
    }

    #[test]
    fn rohde_schwarz_models() {
        assert_eq!(
            detect("Rohde&Schwarz,RTM3004,1335.8794k04/1,01.710"),
            Some(Family::Rtm3000)
        );
        assert_eq!(
            detect("Rohde&Schwarz,RTB2004,1333.1005k04/1,02.300"),
            Some(Family::Rtb2000)
        );
        assert_eq!(
            detect("Rohde&Schwarz,RTB24,1333.1005k04/1,02.300"),
            Some(Family::Rtb2000)
        );
        assert_eq!(
            detect("Rohde&Schwarz,RTA4004,1335.7700k04/1,1.0"),
            Some(Family::Rta4000)
        );
        assert_eq!(
            detect("Rohde&Schwarz,MXO4,1335.5050k04/1,2.0"),
            Some(Family::Mxo4)
        );
        assert_eq!(
            detect("Rohde&Schwarz,MXO5C,1802.1008k08/1,2.0"),
            Some(Family::Mxo5c)
        );
        assert_eq!(
            detect("Rohde&Schwarz,MXO54C,1802.1008k08/1,2.0"),
            Some(Family::Mxo5c)
        );
        assert_eq!(
            detect("Rohde&Schwarz,MXO58,1802.1008k08/1,2.0"),
            Some(Family::Mxo5)
        );
        assert_eq!(
            detect("Rohde&Schwarz,RTO6,1802.0001k04/1,5.30"),
            Some(Family::Rto6)
        );
        assert_eq!(
            detect("Rohde&Schwarz,RTP,1320.5007k16/1,4.0"),
            Some(Family::Rtp)
        );
        assert_eq!(detect("Rohde&Schwarz,HMO3004,1,1"), None);
    }

    #[test]
    fn rigol_models() {
        assert_eq!(
            detect("RIGOL TECHNOLOGIES,DS1104Z,DS1ZA1,00.04.04"),
            Some(Family::Ds1000z)
        );
        assert_eq!(
            detect("RIGOL TECHNOLOGIES,MSO1104Z-S,X,1"),
            Some(Family::Ds1000z)
        );
        assert_eq!(
            detect("RIGOL TECHNOLOGIES,MSO2302A,X,1"),
            Some(Family::Ds2000a)
        );
        assert_eq!(
            detect("RIGOL TECHNOLOGIES,DHO924S,X,1"),
            Some(Family::Dho800)
        );
        assert_eq!(
            detect("RIGOL TECHNOLOGIES,DHO804,X,1"),
            Some(Family::Dho800)
        );
        assert_eq!(
            detect("RIGOL TECHNOLOGIES,DHO1204,X,1"),
            Some(Family::Dho1000)
        );
        assert_eq!(
            detect("RIGOL TECHNOLOGIES,DHO4804,X,1"),
            Some(Family::Dho4000)
        );
        assert_eq!(
            detect("RIGOL TECHNOLOGIES,MHO5104,X,1"),
            Some(Family::Dho5000)
        );
        assert_eq!(
            detect("RIGOL TECHNOLOGIES,MSO5074,X,1"),
            Some(Family::Mso5000)
        );
        assert_eq!(
            detect("RIGOL TECHNOLOGIES,DS7054,X,1"),
            Some(Family::Ds7000)
        );
        assert_eq!(
            detect("RIGOL TECHNOLOGIES,DS70504,X,1"),
            Some(Family::Ds70000)
        );
        assert_eq!(
            detect("RIGOL TECHNOLOGIES,MSO8204,X,1"),
            Some(Family::Mso8000)
        );
        assert_eq!(
            detect("RIGOL TECHNOLOGIES,DS8204-R,X,1"),
            Some(Family::Ds8000r)
        );
    }

    #[test]
    fn tektronix_models() {
        assert_eq!(
            detect("TEKTRONIX,TBS2104B,C0,CF:91.1CT FV:v1.0"),
            Some(Family::Tbs2000b)
        );
        assert_eq!(detect("TEKTRONIX,MSO24,C0,FV:1.0"), Some(Family::Mso2));
        assert_eq!(detect("TEKTRONIX,MDO34,C0,FV:1.0"), Some(Family::Mdo3));
        assert_eq!(detect("TEKTRONIX,MSO54,C0,FV:1.0"), Some(Family::Mso456));
        assert_eq!(detect("TEKTRONIX,MSO58LP,C0,FV:1.0"), Some(Family::Mso456));
        assert_eq!(detect("TEKTRONIX,LPD64,C0,FV:1.0"), Some(Family::Mso456));
        assert_eq!(detect("TEKTRONIX,DPO714AX,C0,FV:1.0"), Some(Family::Dpo7));
        assert_eq!(
            detect("TEKTRONIX,DPO73304SX,C0,FV:1.0"),
            Some(Family::Dpo70000)
        );
        // MDO3000 (4-digit) is a discontinued family, not the 3 Series.
        assert_eq!(detect("TEKTRONIX,MDO3054,C0,FV:1.0"), None);
    }

    #[test]
    fn lecroy_models() {
        assert_eq!(
            detect("LECROY,WS3024Z,LCRY1,9.0"),
            Some(Family::WaveSurfer3000z)
        );
        assert_eq!(
            detect("LECROY,WAVESURFER4104HD,LCRY1,9.0"),
            Some(Family::WaveSurfer4000hd)
        );
        assert_eq!(detect("LECROY,HDO6104B,LCRY1,9.0"), Some(Family::Hdo6000b));
        assert_eq!(detect("LECROY,MDA810A,LCRY1,9.0"), Some(Family::Hdo8000a));
        assert_eq!(
            detect("LECROY,WR8208HD,LCRY1,9.0"),
            Some(Family::WaveRunner8000hd)
        );
        assert_eq!(
            detect("LECROY,WAVERUNNER9254,LCRY1,9.0"),
            Some(Family::WaveRunner9000)
        );
        assert_eq!(
            detect("LECROY,WAVEMASTER,LCRY1,9.0"),
            Some(Family::LabMaster)
        );
    }

    #[test]
    fn channel_count_from_model() {
        assert_eq!(channels_from_model("DS1104Z"), Some(4));
        assert_eq!(channels_from_model("MSO58LP"), Some(8));
        assert_eq!(channels_from_model("RTB24"), Some(4));
        assert_eq!(channels_from_model("DHO924S"), Some(4));
        assert_eq!(channels_from_model("DS8204-R"), Some(4));
        assert_eq!(channels_from_model("HDO6104B"), Some(4));
        assert_eq!(channels_from_model("RTO6"), None);
        assert_eq!(channels_from_model("RTP"), None);
    }

    #[test]
    fn registry_is_consistent() {
        for f in Family::ALL {
            assert!(
                f.supports(Protocol::Vxi11),
                "{f}: every supported family must have VXI-11"
            );
            let manual = std::path::Path::new(env!("CARGO_MANIFEST_DIR"))
                .join("../docs/manuals")
                .join(f.manual());
            assert!(
                manual.is_file(),
                "{f}: manual {} not found",
                manual.display()
            );
        }
    }
}
