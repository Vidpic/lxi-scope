use std::future::Future;
use std::time::Duration;

use tokio::net::TcpStream;

use crate::{Error, Result};

/// Timeout for opening TCP connections.
pub(crate) const CONNECT_TIMEOUT: Duration = Duration::from_secs(5);
/// Default timeout for one I/O operation.
pub const DEFAULT_IO_TIMEOUT: Duration = Duration::from_secs(10);

pub(crate) async fn connect_tcp(host: &str, port: u16) -> Result<TcpStream> {
    let stream = tokio::time::timeout(CONNECT_TIMEOUT, TcpStream::connect((host, port)))
        .await
        .map_err(|_| Error::Timeout)?
        .map_err(|e| Error::Connect {
            host: host.to_string(),
            port,
            source: e,
        })?;
    stream.set_nodelay(true)?;
    Ok(stream)
}

pub(crate) async fn with_timeout<T>(
    timeout: Duration,
    fut: impl Future<Output = std::io::Result<T>>,
) -> Result<T> {
    Ok(tokio::time::timeout(timeout, fut)
        .await
        .map_err(|_| Error::Timeout)??)
}

/// UTF-8 decode an instrument response and strip trailing whitespace/terminator.
pub(crate) fn decode_response(buf: Vec<u8>) -> Result<String> {
    let s = String::from_utf8(buf)
        .map_err(|e| Error::Parse(format!("invalid UTF-8 in response: {e}")))?;
    Ok(s.trim().to_string())
}
