<h1 align="center">lxi-scope</h1>

<p align="center">
  Vendor-neutral Rust API for <b>LXI oscilloscopes</b>:<br>
  Rohde &amp; Schwarz, Rigol, Tektronix and Teledyne LeCroy
</p>

<p align="center">
  <a href="Cargo.toml"><img alt="MSRV 1.85" src="https://img.shields.io/badge/MSRV-1.85-dea584?style=flat-square&logo=rust&logoColor=white"></a>
  <a href="Cargo.toml"><img alt="edition 2024" src="https://img.shields.io/badge/edition-2024-e43716?style=flat-square&logo=rust&logoColor=white"></a>
  <a href="https://tokio.rs"><img alt="async: tokio" src="https://img.shields.io/badge/async-tokio-8b5cf6?style=flat-square"></a>
  <br>
  <a href="transport/"><img alt="VXI-11 | HiSLIP" src="https://img.shields.io/badge/protocol-VXI--11%20%7C%20HiSLIP-0091bd?style=flat-square"></a>
  <a href="transport/"><img alt="no VISA" src="https://img.shields.io/badge/VISA-not%20needed-22c55e?style=flat-square"></a>
  <a href="docs/drivers.md"><img alt="35 families" src="https://img.shields.io/badge/families-35-0ea5e9?style=flat-square"></a>
</p>

<p align="center">
  <a href="#usage">Usage</a> ·
  <a href="docs/drivers.md">Drivers</a> ·
  <a href="docs/design.md">Design</a> ·
  <a href="docs/hardware-checks.md">Hardware checks</a> ·
  <a href="docs/manuals.md">Manuals</a>
</p>

- one `Oscilloscope` trait, five drivers: R&S RT, R&S MXO/RTO, Rigol,
  Tektronix, Teledyne LeCroy MAUI
- VXI-11 and HiSLIP in pure Rust on tokio, binary-safe; no raw socket, no VISA
- model detection from `*IDN?`, HiSLIP with VXI-11 fallback
- settings in SI units with vendor-neutral meaning; raw SCPI for the rest
- hardware-tested on an R&S RTM3002, other drivers built from the manuals

## Usage

```rust
use std::time::Duration;
use lxi_scope::*;

let mut scope = Scope::connect("192.168.1.50").await?;   // HiSLIP, else VXI-11

scope.configure_channel(1, &ChannelConfig::new().enabled(true).scale(0.5)).await?;
scope.configure_timebase(&TimebaseConfig::new().scale(1e-6)).await?;
scope.set_trigger(&Trigger::Edge(
    EdgeTrigger::new(TriggerSource::Channel(1), 0.2, Slope::Rising))).await?;

scope.single().await?;
scope.wait_for_acquisition(Duration::from_secs(5)).await?;
let wf = scope.read_waveform(Source::Channel(1)).await?;   // volts, t0/dt in s
let vpp = scope.measure(Source::Channel(1), Measurement::PeakToPeak).await?;

let idn = scope.scpi().query("*IDN?").await?;              // raw SCPI
```

Identify a scope without a driver:

```sh
cargo run -p lxi-scope --example probe -- 192.168.1.50
```

## Tests

```sh
cargo test                                   # unit + mock-driver tests
LXI_HOST=<ip> cargo test -p lxi-scope --test hardware -- --ignored --nocapture --test-threads=1
```

The hardware tests reset the scope.

## Documentation

| | |
|---|---|
| [Drivers](docs/drivers.md) | families per driver, which methods each supports |
| [Design](docs/design.md) | crates, API principles |
| [Hardware checks](docs/hardware-checks.md) | what to verify per driver on a real scope, API gaps |
| [Manuals](docs/manuals.md) | which families are in scope, protocols, PDF sources |

API docs: `cargo doc --open`.
