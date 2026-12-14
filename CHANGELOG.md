# Changelog

All notable changes to `lxi-scope` and `lxi-transport` (released together,
same version). The format follows
[Keep a Changelog](https://keepachangelog.com/en/1.1.0/) and the crates use
[Semantic Versioning](https://semver.org/spec/v2.0.0.html) (pre-1.0: minor
versions may break the API).

## [Unreleased]

## [0.1.0] - 2026-12-14

### Added

- `lxi-transport`: VXI-11 and HiSLIP on tokio, VISA-style resource strings,
  `ScpiExt` for `*IDN?`/`*OPC?`, typed queries, IEEE 488.2 blocks and
  `SYST:ERR?` checks.
- `lxi-scope`: `Scope` and the `Oscilloscope` trait with drivers for R&S RT
  (RTM3000, RTB2000, RTA4000), R&S MXO/RTO, Rigol, Tektronix and Teledyne
  LeCroy MAUI; family detection from `*IDN?`, HiSLIP with VXI-11 fallback.
- Optional capabilities as runtime `Feature`s: extra triggers, holdoff,
  math and FFT, digital channels, measurements, screenshots, setups,
  references, segmented memory, current channels.

[Unreleased]: https://github.com/Vidpic/lxi-scope/compare/v0.1.0...HEAD
[0.1.0]: https://github.com/Vidpic/lxi-scope/releases/tag/v0.1.0
