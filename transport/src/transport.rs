use std::time::Duration;

use async_trait::async_trait;

use crate::Result;

/// Async SCPI message transport.
///
/// One *message* is one SCPI command or response, framed by the protocol
/// (VXI-11 END flag, HiSLIP `DataEnd`), so binary responses arrive intact.
/// Implement it to plug in another transport or a mock.
#[async_trait]
pub trait ScpiTransport: Send {
    /// Send one command. A trailing `\n` is appended.
    async fn write(&mut self, cmd: &str) -> Result<()>;

    /// Send one message that may contain arbitrary bytes, e.g. a command
    /// with a binary block argument. A trailing `\n` is appended.
    ///
    /// The default passes UTF-8 data to [`Self::write`] and fails with
    /// [`Error::Protocol`](crate::Error::Protocol) otherwise; the VXI-11 and
    /// HiSLIP transports send any bytes.
    async fn write_bytes(&mut self, data: &[u8]) -> Result<()> {
        let cmd = std::str::from_utf8(data)
            .map_err(|_| crate::Error::Protocol("this transport cannot send binary data".into()))?;
        self.write(cmd).await
    }

    /// Read one complete response message, unmodified.
    async fn read_bytes(&mut self) -> Result<Vec<u8>>;

    /// Send `cmd` and return the raw response (binary-safe).
    async fn query_bytes(&mut self, cmd: &str) -> Result<Vec<u8>> {
        self.write(cmd).await?;
        self.read_bytes().await
    }

    /// Send `cmd` and return the response as text, trailing whitespace stripped.
    async fn query(&mut self, cmd: &str) -> Result<String> {
        crate::util::decode_response(self.query_bytes(cmd).await?)
    }

    /// I/O timeout for one operation. Raise it before long transfers or
    /// operations (`*OPC?` after a slow acquisition, a full-memory waveform).
    fn set_timeout(&mut self, timeout: Duration);

    /// The current I/O timeout; see [`Self::set_timeout`].
    fn timeout(&self) -> Duration;
}
