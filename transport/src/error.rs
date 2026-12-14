use thiserror::Error;

/// Errors of the transport layer.
#[derive(Debug, Error)]
pub enum Error {
    /// I/O failure on an open connection.
    #[error("I/O: {0}")]
    Io(#[from] std::io::Error),

    /// The TCP connection could not be opened (refused, unreachable, ...).
    /// A refused HiSLIP port usually means HiSLIP is off or not offered.
    #[error("failed to connect to {host}:{port}: {source}")]
    Connect {
        /// Host as given in the resource.
        host: String,
        /// TCP port.
        port: u16,
        /// The underlying error.
        source: std::io::Error,
    },

    /// Protocol-level failure (VXI-11/HiSLIP error, bad resource string).
    #[error("protocol: {0}")]
    Protocol(String),

    /// The instrument did not answer in time.
    #[error("timed out waiting for the instrument")]
    Timeout,

    /// The instrument reported an entry in its error queue (`SYST:ERR?`).
    #[error("instrument error {code}: {message}")]
    Instrument {
        /// SCPI error number, negative for standard errors.
        code: i32,
        /// The instrument's error text.
        message: String,
    },

    /// A response that does not have the expected form.
    #[error("SCPI parse: {0}")]
    Parse(String),
}

/// `Result` with this crate's [`Error`](enum@Error).
pub type Result<T> = std::result::Result<T, Error>;
