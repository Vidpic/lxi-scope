//! Vendor-neutral control of LXI oscilloscopes over VXI-11 or HiSLIP.
//!
//! Supported vendors: Rohde & Schwarz, Rigol, Tektronix, Teledyne LeCroy.
//! See [`Family`] for the list of families and the protocols each supports.
//!
//! ```no_run
//! use std::time::Duration;
//! use lxi_scope::{Scope, Source};
//!
//! #[tokio::main]
//! async fn main() -> lxi_scope::Result<()> {
//!     let mut scope = Scope::connect("192.168.1.50").await?;
//!     scope.single().await?;
//!     scope.wait_for_acquisition(Duration::from_secs(5)).await?;
//!     let wf = scope.read_waveform(Source::Channel(1)).await?;
//!     println!("{} samples, first at {} s", wf.len(), wf.t0);
//!     Ok(())
//! }
//! ```
//!
//! | Layer | Where | What it does |
//! |---|---|---|
//! | [`Scope`] / [`Oscilloscope`] | this crate | vendor-neutral settings, run control, waveforms |
//! | `drivers` | this crate | one SCPI dialect per vendor line |
//! | [`ScpiExt`] | `lxi-transport` | `*IDN?`, `*OPC?`, typed queries, blocks, `SYST:ERR?` |
//! | [`Connection`] | `lxi-transport` | VXI-11 / HiSLIP |

mod drivers;
mod error;
mod family;
pub mod features;
mod oscilloscope;
mod scope;
pub mod types;

pub use error::{Error, Result};
pub use family::{Family, Protocol, Vendor, channels_from_model};
pub use features::{Feature, Features};
pub use oscilloscope::{Oscilloscope, ScopeInfo};
pub use scope::{Probe, Scope, ScopeBuilder};
pub use types::*;

/// The transport crate, for its error type and anything else not re-exported above.
pub use lxi_transport;
pub use lxi_transport::{Connection, Identity, Resource, ScpiExt, ScpiTransport};
