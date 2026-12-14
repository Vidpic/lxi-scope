//! One driver per SCPI dialect. Several families share a dialect; the
//! mapping lives in [`create`].
//!
//! | Dialect | Families |
//! |---|---|
//! | R&S RT ([`rs_rt`]) | RTM3000, RTB2000, RTA4000 |
//! | R&S RTH (none) | RTH1000 (own command tree, no `ACQ:STAT`/`TIM:POS`) |
//! | R&S MXO / RTO ([`rs_mxo`]; trigger and acquisition trees differ per line) | MXO 3/4/5/5C, RTO6, RTP |
//! | Rigol ([`rigol`]; `:WAV:PRE?`, per-family value tables) | DS1000Z, DS2000A, DHO800/900, DHO1000, DHO4000, DHO5000/MHO5000, MSO5000, DS7000, MSO8000, DS8000-R, DS70000 |
//! | Tektronix ([`tek`]; `WFMOutpre`/`CURVe?`, `*ESR?`/`ALLEv?`) | modern: 2 Series MSO, 4/5/6 Series MSO, 7 Series DPO (`MEASUrement:ADDMEAS`, `SAVe:IMAGe`); legacy: 3 Series MDO, TBS2000B, DPO70000 (`MEASUrement:IMMed`, own horizontal/screenshot commands) |
//! | LeCroy MAUI ([`lecroy`]; `WF? ALL` + WAVEDESC, `PAVA?`) | WaveSurfer 3000z, WaveSurfer 4000HD, HDO4000A, HDO6000B, HDO8000A, WaveRunner 8000HD, WaveRunner 9000, WavePro HD, LabMaster / WaveMaster |

mod lecroy;
mod rigol;
mod rs_mxo;
mod rs_rt;
mod tek;

#[cfg(test)]
pub(crate) mod fake;

use lxi_transport::Connection;

use crate::{Error, Family, Features, Oscilloscope, Result, ScopeInfo};

/// Create the driver for `info.family`, taking over the connection.
pub(crate) fn create(info: ScopeInfo, conn: Connection) -> Result<Box<dyn Oscilloscope>> {
    match info.family {
        Family::Rtm3000 | Family::Rtb2000 | Family::Rta4000 => {
            Ok(Box::new(rs_rt::RsRt::new(conn, info)))
        }
        Family::Mxo3 | Family::Mxo4 | Family::Mxo5 | Family::Mxo5c | Family::Rto6 | Family::Rtp => {
            Ok(Box::new(rs_mxo::RsMxo::new(conn, info)))
        }
        Family::Ds1000z
        | Family::Ds2000a
        | Family::Dho800
        | Family::Dho1000
        | Family::Dho4000
        | Family::Dho5000
        | Family::Mso5000
        | Family::Ds7000
        | Family::Mso8000
        | Family::Ds8000r
        | Family::Ds70000 => Ok(Box::new(rigol::Rigol::new(conn, info))),
        Family::Mso2
        | Family::Mso456
        | Family::Dpo7
        | Family::Mdo3
        | Family::Tbs2000b
        | Family::Dpo70000 => Ok(Box::new(tek::Tek::new(conn, info))),
        Family::WaveSurfer3000z
        | Family::WaveSurfer4000hd
        | Family::Hdo4000a
        | Family::Hdo6000b
        | Family::Hdo8000a
        | Family::WaveRunner8000hd
        | Family::WaveRunner9000
        | Family::WaveProHd
        | Family::LabMaster => Ok(Box::new(lecroy::LeCroy::new(conn, info))),
        family => {
            // Close the session so the instrument is free for another client.
            drop(conn);
            Err(Error::NoDriver(family))
        }
    }
}

/// What the built-in driver supports on `family`; see [`Family::features`].
pub(crate) fn features(family: Family) -> Features {
    match family {
        Family::Rtm3000 | Family::Rtb2000 | Family::Rta4000 => rs_rt::features(family),
        Family::Mxo3 | Family::Mxo4 | Family::Mxo5 | Family::Mxo5c | Family::Rto6 | Family::Rtp => {
            rs_mxo::features(family)
        }
        Family::Ds1000z
        | Family::Ds2000a
        | Family::Dho800
        | Family::Dho1000
        | Family::Dho4000
        | Family::Dho5000
        | Family::Mso5000
        | Family::Ds7000
        | Family::Mso8000
        | Family::Ds8000r
        | Family::Ds70000 => rigol::features(family),
        Family::Mso2
        | Family::Mso456
        | Family::Dpo7
        | Family::Mdo3
        | Family::Tbs2000b
        | Family::Dpo70000 => tek::features(family),
        Family::WaveSurfer3000z
        | Family::WaveSurfer4000hd
        | Family::Hdo4000a
        | Family::Hdo6000b
        | Family::Hdo8000a
        | Family::WaveRunner8000hd
        | Family::WaveRunner9000
        | Family::WaveProHd
        | Family::LabMaster => lecroy::features(family),
        _ => Features::EMPTY,
    }
}
