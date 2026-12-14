//! IEEE 488.2 / SCPI helpers available on every [`ScpiTransport`].

use async_trait::async_trait;

use crate::{Error, Result, ScpiTransport};

/// Parsed `*IDN?` response: `<manufacturer>,<model>,<serial>,<firmware>`.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Identity {
    /// Manufacturer, e.g. `Rohde&Schwarz`.
    pub manufacturer: String,
    /// Model number, e.g. `RTM3002`.
    pub model: String,
    /// Serial number.
    pub serial: String,
    /// Firmware version.
    pub firmware: String,
}

impl Identity {
    /// Parse an `*IDN?` response. Missing fields are left empty.
    pub fn parse(idn: &str) -> Self {
        let mut f = idn.splitn(4, ',').map(|s| s.trim().to_string());
        Self {
            manufacturer: f.next().unwrap_or_default(),
            model: f.next().unwrap_or_default(),
            serial: f.next().unwrap_or_default(),
            firmware: f.next().unwrap_or_default(),
        }
    }
}

impl std::fmt::Display for Identity {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(
            f,
            "{} {} (serial {}, firmware {})",
            self.manufacturer, self.model, self.serial, self.firmware
        )
    }
}

/// Common commands and typed queries for any SCPI instrument.
///
/// Implemented for every [`ScpiTransport`]; bring it into scope with
/// `use lxi_transport::ScpiExt;`.
#[async_trait]
pub trait ScpiExt: ScpiTransport {
    /// `*IDN?`, parsed.
    async fn identify(&mut self) -> Result<Identity> {
        Ok(Identity::parse(&self.query("*IDN?").await?))
    }

    /// `*RST`: reset to factory defaults.
    async fn reset(&mut self) -> Result<()> {
        self.write("*RST").await
    }

    /// `*CLS`: clear the status registers and the error queue.
    async fn clear_status(&mut self) -> Result<()> {
        self.write("*CLS").await
    }

    /// `*OPC?`: wait until all pending operations are complete.
    async fn wait_complete(&mut self) -> Result<()> {
        self.query("*OPC?").await.map(drop)
    }

    /// Query a floating-point value, e.g. `query_f64("TIM:SCAL?")`.
    async fn query_f64(&mut self, cmd: &str) -> Result<f64> {
        let s = self.query(cmd).await?;
        s.parse()
            .map_err(|e| Error::Parse(format!("{cmd} -> '{s}': {e}")))
    }

    /// Query an integer value.
    async fn query_i64(&mut self, cmd: &str) -> Result<i64> {
        let s = self.query(cmd).await?;
        s.parse()
            .map_err(|e| Error::Parse(format!("{cmd} -> '{s}': {e}")))
    }

    /// Query a boolean (`1`/`0`/`ON`/`OFF`).
    async fn query_bool(&mut self, cmd: &str) -> Result<bool> {
        let s = self.query(cmd).await?;
        match s.to_ascii_uppercase().as_str() {
            "1" | "ON" => Ok(true),
            "0" | "OFF" => Ok(false),
            _ => Err(Error::Parse(format!("{cmd} -> '{s}': not a boolean"))),
        }
    }

    /// Query an IEEE 488.2 block (`#<n><len><data>`) and return its payload,
    /// e.g. `CURV?` or `:WAV:DATA?`. See [`parse_block`](crate::parse_block).
    async fn query_block(&mut self, cmd: &str) -> Result<Vec<u8>> {
        let raw = self.query_bytes(cmd).await?;
        Ok(crate::parse_block(&raw)?.to_vec())
    }

    /// Send `prefix` followed by `data` as an IEEE 488.2 definite-length
    /// block (`#<n><len><data>`), e.g. `write_block("SYST:SET ", &setup)`.
    async fn write_block(&mut self, prefix: &str, data: &[u8]) -> Result<()> {
        self.write_bytes(&crate::block::encode_block(prefix, data))
            .await
    }

    /// Pop one entry from the error queue (`SYST:ERR?`). `None` when empty.
    async fn next_error(&mut self) -> Result<Option<(i32, String)>> {
        let s = self.query("SYST:ERR?").await?;
        let (code, msg) = s.split_once(',').unwrap_or((&s, ""));
        let code: i32 = code
            .trim()
            .parse()
            .map_err(|e| Error::Parse(format!("SYST:ERR? -> '{s}': {e}")))?;
        let msg = msg.trim().trim_matches('"').to_string();
        Ok((code != 0).then_some((code, msg)))
    }

    /// Drain the error queue and fail with the first error, if any.
    async fn check_errors(&mut self) -> Result<()> {
        let mut first = None;
        // Bounded: a broken instrument must not keep us looping forever.
        for _ in 0..64 {
            match self.next_error().await? {
                Some(err) => {
                    first.get_or_insert(err);
                }
                None => break,
            }
        }
        match first {
            Some((code, message)) => Err(Error::Instrument { code, message }),
            None => Ok(()),
        }
    }

    /// Send a command, then check the error queue so a rejected command
    /// surfaces as an error instead of being silently ignored.
    async fn write_checked(&mut self, cmd: &str) -> Result<()> {
        self.write(cmd).await?;
        self.check_errors().await
    }
}

impl<T: ScpiTransport + ?Sized> ScpiExt for T {}

#[cfg(test)]
mod tests {
    use super::*;
    use std::collections::VecDeque;

    struct Scripted(VecDeque<&'static str>);

    #[async_trait]
    impl ScpiTransport for Scripted {
        async fn write(&mut self, _: &str) -> Result<()> {
            Ok(())
        }
        async fn read_bytes(&mut self) -> Result<Vec<u8>> {
            Ok(self
                .0
                .pop_front()
                .expect("unexpected read")
                .as_bytes()
                .to_vec())
        }
        fn set_timeout(&mut self, _: std::time::Duration) {}
        fn timeout(&self) -> std::time::Duration {
            std::time::Duration::ZERO
        }
    }

    #[tokio::test]
    async fn parses_identity() {
        let mut t = Scripted(["Rohde&Schwarz,RTM3002,1335.8794k02/110036,01.710"].into());
        let id = t.identify().await.unwrap();
        assert_eq!(id.model, "RTM3002");
        assert_eq!(id.firmware, "01.710");
    }

    #[tokio::test]
    async fn check_errors_reports_first_and_drains() {
        let mut t = Scripted(
            [
                r#"-113,"Undefined header""#,
                r#"-222,"Data out of range""#,
                r#"0,"No error""#,
            ]
            .into(),
        );
        match t.check_errors().await {
            Err(Error::Instrument { code, message }) => {
                assert_eq!((code, message.as_str()), (-113, "Undefined header"));
            }
            other => panic!("unexpected {other:?}"),
        }
        assert!(t.0.is_empty());
    }

    #[tokio::test]
    async fn block_query() {
        let mut t = Scripted(["#14\x01\x02\n\x04\n"].into());
        assert_eq!(t.query_block("CURV?").await.unwrap(), b"\x01\x02\n\x04");
    }

    #[tokio::test]
    async fn typed_queries() {
        let mut t = Scripted(["1.5E-3", "ON", "42"].into());
        assert_eq!(t.query_f64("X?").await.unwrap(), 1.5e-3);
        assert!(t.query_bool("Y?").await.unwrap());
        assert_eq!(t.query_i64("Z?").await.unwrap(), 42);
    }
}
