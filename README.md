<h1 align="center">lxi-scope</h1>

<p align="center">
  Vendor-neutral Rust API for <b>LXI oscilloscopes</b>:<br>
  Rohde &amp; Schwarz, Rigol, Tektronix and Teledyne LeCroy
</p>

<p align="center">
  <a href="https://crates.io/crates/lxi-scope"><img alt="crates.io" src="https://img.shields.io/crates/v/lxi-scope?style=flat-square&logo=rust&logoColor=white"></a>
  <a href="https://docs.rs/lxi-scope"><img alt="docs.rs" src="https://img.shields.io/docsrs/lxi-scope?style=flat-square&logo=docsdotrs&logoColor=white"></a>
  <a href="LICENSE-MIT"><img alt="license: MIT" src="https://img.shields.io/crates/l/lxi-scope?style=flat-square"></a>
  <br>
  <a href="Cargo.toml"><img alt="MSRV 1.88" src="https://img.shields.io/badge/MSRV-1.88-dea584?style=flat-square&logo=rust&logoColor=white"></a>
  <a href="Cargo.toml"><img alt="edition 2024" src="https://img.shields.io/badge/edition-2024-e43716?style=flat-square&logo=rust&logoColor=white"></a>
  <a href="https://tokio.rs"><img alt="async: tokio" src="https://img.shields.io/badge/async-tokio-8b5cf6?style=flat-square"></a>
  <br>
  <a href="transport/"><img alt="VXI-11 | HiSLIP" src="https://img.shields.io/badge/protocol-VXI--11%20%7C%20HiSLIP-0091bd?style=flat-square"></a>
  <a href="transport/"><img alt="no VISA" src="https://img.shields.io/badge/VISA-not%20needed-22c55e?style=flat-square"></a>
  <a href="docs/drivers.md"><img alt="35 families" src="https://img.shields.io/badge/families-35-0ea5e9?style=flat-square"></a>
</p>

- one `Oscilloscope` trait, five drivers: R&S RT, R&S MXO/RTO, Rigol,
  Tektronix, Teledyne LeCroy MAUI
- VXI-11 and HiSLIP in Rust on tokio, no VISA
- model detected from `*IDN?`; HiSLIP first, VXI-11 as fallback
- optional capabilities checked at runtime: `scope.supports(Feature::RuntTrigger)`
- SI units; raw SCPI for anything else
- tested on an R&S RTM3002; the other drivers are written from the manuals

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

Identify a scope:

```sh
cargo run -p lxi-scope --example probe -- 192.168.1.50
```

## Tests

```sh
cargo test                                   # unit + mock-driver tests
LXI_HOST=<ip> cargo test -p lxi-scope --test hardware --test hardware_features -- --ignored --nocapture --test-threads=1
```

The hardware tests reset the scope.

## Documentation

- [Drivers](docs/drivers.md): families and features per driver
- [Design](docs/design.md): crates and API rules
- [Hardware checks](docs/hardware-checks.md): open bench checks, API gaps
- [Manuals](docs/manuals.md): families, protocols, PDF sources
- API: `cargo doc --open`

## License

[MIT](LICENSE-MIT). Changes: [CHANGELOG.md](CHANGELOG.md); checks and releases:
[CONTRIBUTING.md](CONTRIBUTING.md).
