//! SCPI over LAN: VXI-11 and HiSLIP, written in Rust on tokio. No VISA.
//!
//! - [`Connection`]: opens the right transport for a VISA-style resource string.
//! - [`Vxi11Transport`], [`HislipTransport`]: the two LXI protocols.
//! - [`ScpiTransport`]: binary-safe message transport trait.
//! - [`ScpiExt`]: IEEE 488.2 commands, typed queries, definite-length blocks
//!   and error-queue checks on any transport.
//!
//! Derived from the `transport` crate of `scpi-rs`. Raw sockets are left out
//! on purpose: they cannot frame binary responses.

mod block;
mod connection;
mod error;
mod hislip;
mod resource;
mod scpi;
mod transport;
mod util;
mod vxi11;

pub use block::parse_block;
pub use connection::Connection;
pub use error::{Error, Result};
pub use hislip::{DEFAULT_PORT as HISLIP_PORT, HislipTransport};
pub use resource::Resource;
pub use scpi::{Identity, ScpiExt};
pub use transport::ScpiTransport;
pub use util::DEFAULT_IO_TIMEOUT;
pub use vxi11::Vxi11Transport;
