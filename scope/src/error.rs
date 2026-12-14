use lxi_transport::Identity;

use crate::{Family, Protocol};

/// Errors of this crate.
#[derive(Debug, thiserror::Error)]
#[non_exhaustive]
pub enum Error {
    /// Connection, protocol, timeout, instrument error queue or parse failure.
    #[error(transparent)]
    Transport(#[from] lxi_transport::Error),

    /// `*IDN?` matched no supported family. If it is a close relative of a
    /// supported one, force it with [`ScopeBuilder::family`](crate::ScopeBuilder::family).
    #[error("unsupported instrument: {0}")]
    UnknownInstrument(Identity),

    /// The family's manual does not document this protocol.
    #[error("{family} does not support {protocol} (supported: {supported:?})")]
    ProtocolNotSupported {
        /// The instrument family.
        family: Family,
        /// The protocol that was asked for.
        protocol: Protocol,
        /// The protocols the family does support.
        supported: &'static [Protocol],
    },

    /// No driver for this family exists yet.
    #[error("no driver for {0} yet")]
    NoDriver(Family),

    /// The instrument (or its driver) cannot do this.
    #[error("{family}: {feature} is not supported")]
    Unsupported {
        /// The instrument family.
        family: Family,
        /// What was asked for, in words, e.g. `"trigger holdoff"`.
        feature: &'static str,
    },

    /// A value outside what the API or the instrument accepts.
    #[error("invalid argument: {0}")]
    InvalidArgument(String),

    /// The acquisition did not complete within the given time.
    #[error("acquisition did not complete within {0:?}")]
    AcquisitionTimeout(std::time::Duration),
}

/// `Result` with this crate's [`Error`].
pub type Result<T> = std::result::Result<T, Error>;
