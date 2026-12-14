use crate::{Error, Result};

/// A parsed VISA-style resource string (LAN only: VXI-11 or HiSLIP).
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum Resource {
    /// `TCPIP[n]::<host>[::<device>][::INSTR]`, device not starting with `hislip`
    Vxi11 {
        /// Host name or IP address.
        host: String,
        /// Device name, e.g. `inst0`.
        device: String,
    },
    /// `TCPIP[n]::<host>::hislip<n>[,<port>][::INSTR]`
    Hislip {
        /// Host name or IP address.
        host: String,
        /// HiSLIP sub-address, e.g. `hislip0`.
        sub_address: String,
        /// TCP port, 4880 unless given.
        port: u16,
    },
}

impl Resource {
    /// VXI-11 `inst0` on `host`.
    pub fn vxi11(host: &str) -> Self {
        Self::Vxi11 {
            host: host.to_string(),
            device: "inst0".into(),
        }
    }

    /// HiSLIP `hislip0` on `host`, default port 4880.
    pub fn hislip(host: &str) -> Self {
        Self::Hislip {
            host: host.to_string(),
            sub_address: "hislip0".into(),
            port: crate::hislip::DEFAULT_PORT,
        }
    }

    /// Host name or IP address.
    pub fn host(&self) -> &str {
        match self {
            Self::Vxi11 { host, .. } | Self::Hislip { host, .. } => host,
        }
    }

    /// Parse a VISA-style resource string. Matching is case-insensitive.
    /// Only LAN (`TCPIP…`) resources are supported.
    pub fn parse(s: &str) -> Result<Self> {
        let invalid = || Error::Protocol(format!("invalid resource string: {s}"));
        let parts: Vec<&str> = s.trim().split("::").collect();

        let iface = parts[0].to_ascii_uppercase();
        let is_tcpip = iface
            .strip_prefix("TCPIP")
            .is_some_and(|board| board.chars().all(|c| c.is_ascii_digit()));
        if !is_tcpip {
            return Err(Error::Protocol(format!(
                "unsupported resource {s}: only LAN (TCPIP::…) resources are supported"
            )));
        }

        let host = parts.get(1).filter(|h| !h.is_empty()).ok_or_else(invalid)?;
        let host = host
            .trim_start_matches('[')
            .trim_end_matches(']')
            .to_string();
        let rest = &parts[2..];

        match rest {
            [_, class] if class.eq_ignore_ascii_case("SOCKET") => Err(Error::Protocol(format!(
                "unsupported resource {s}: raw sockets cannot frame binary data; use VXI-11 or HiSLIP"
            ))),
            [] => Ok(Resource::Vxi11 {
                host,
                device: "inst0".into(),
            }),
            [class] if class.eq_ignore_ascii_case("INSTR") => Ok(Resource::Vxi11 {
                host,
                device: "inst0".into(),
            }),
            [device] | [device, _] if rest.len() == 1 || rest[1].eq_ignore_ascii_case("INSTR") => {
                if device.to_ascii_lowercase().starts_with("hislip") {
                    let (sub_address, port) = match device.split_once(',') {
                        Some((sub, port)) => (sub, port.parse().map_err(|_| invalid())?),
                        None => (*device, crate::hislip::DEFAULT_PORT),
                    };
                    Ok(Resource::Hislip {
                        host,
                        sub_address: sub_address.to_string(),
                        port,
                    })
                } else {
                    Ok(Resource::Vxi11 {
                        host,
                        device: device.to_string(),
                    })
                }
            }
            _ => Err(invalid()),
        }
    }
}

impl std::fmt::Display for Resource {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::Vxi11 { host, device } => write!(f, "TCPIP::{host}::{device}::INSTR"),
            Self::Hislip {
                host,
                sub_address,
                port,
            } if *port == crate::hislip::DEFAULT_PORT => {
                write!(f, "TCPIP::{host}::{sub_address}::INSTR")
            }
            Self::Hislip {
                host,
                sub_address,
                port,
            } => {
                write!(f, "TCPIP::{host}::{sub_address},{port}::INSTR")
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn parses_tcpip_forms() {
        assert_eq!(
            Resource::parse("TCPIP::192.168.178.40::inst0::INSTR").unwrap(),
            Resource::Vxi11 {
                host: "192.168.178.40".into(),
                device: "inst0".into()
            }
        );
        assert_eq!(
            Resource::parse("tcpip0::scope.lan::INSTR").unwrap(),
            Resource::Vxi11 {
                host: "scope.lan".into(),
                device: "inst0".into()
            }
        );
        assert_eq!(
            Resource::parse("TCPIP::10.0.0.1").unwrap(),
            Resource::Vxi11 {
                host: "10.0.0.1".into(),
                device: "inst0".into()
            }
        );
        assert_eq!(
            Resource::parse("TCPIP::10.0.0.1::hislip0::INSTR").unwrap(),
            Resource::Hislip {
                host: "10.0.0.1".into(),
                sub_address: "hislip0".into(),
                port: 4880
            }
        );
        assert_eq!(
            Resource::parse("TCPIP::10.0.0.1::hislip0,5000").unwrap(),
            Resource::Hislip {
                host: "10.0.0.1".into(),
                sub_address: "hislip0".into(),
                port: 5000
            }
        );
    }

    #[test]
    fn display_round_trips() {
        for s in [
            "TCPIP::10.0.0.1::inst0::INSTR",
            "TCPIP::10.0.0.1::hislip0::INSTR",
            "TCPIP::h::hislip0,5000::INSTR",
        ] {
            assert_eq!(Resource::parse(s).unwrap().to_string(), s);
        }
    }

    #[test]
    fn rejects_non_lan() {
        assert!(Resource::parse("USB0::0x0AAD::0x01D6::123456::INSTR").is_err());
        assert!(Resource::parse("GPIB0::20::INSTR").is_err());
        assert!(Resource::parse("TCPIP::10.0.0.1::5025::SOCKET").is_err());
    }

    #[test]
    fn rejects_garbage() {
        assert!(Resource::parse("TCPIP::").is_err());
        assert!(Resource::parse("TCPIP::host::abc::SOCKET").is_err());
        assert!(Resource::parse("TCPIP::host::inst0::INSTR::extra").is_err());
    }
}
