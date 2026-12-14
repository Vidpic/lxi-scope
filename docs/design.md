# API design

## Crates

| Crate | Path | What it does |
|---|---|---|
| `lxi-scope` | `scope/` | `Scope`, `Oscilloscope` trait, settings and waveform types, family detection |
| `lxi-transport` | `transport/` | VXI-11 and HiSLIP on tokio; `ScpiExt` for typed queries, IEEE 488.2 blocks and `SYST:ERR?` |

## Rules

- One trait, one driver per dialect. `Scope` holds a `Box<dyn Oscilloscope>`
  and derefs to it. Several families share a driver (all LeCroy MAUI scopes
  use one).
- Run control, channels, timebase, edge trigger and waveform read are
  required. Every other method defaults to `Error::Unsupported` and is listed
  as a `Feature`.
- Features are checked at runtime, not with Cargo features, because the
  model is only known after `*IDN?`. `Family::features()` works before
  connecting, `scope.supports(f)` after. Unsupported calls fail before
  anything is sent.
- Config structs have only `Option` fields. Setters apply what is `Some`;
  getters return what the scope reports.
- Values are SI units with one meaning for every vendor.
  `TimebaseConfig::delay` is the time at screen centre relative to the
  trigger; each driver converts it (Tek percent, LeCroy `TRDL`, Rigol
  `:TIM:OFFS`, R&S `TIM:POS`).
- `Scope::connect` tries HiSLIP on port 4880, then VXI-11;
  `ScopeBuilder::protocol` pins one. HiSLIP is not yet tested on hardware.
- `*IDN?` model prefix → `Family`; `ScopeBuilder::family` forces one. The
  channel count comes from the model number's last digit;
  `.analog_channels(n)` overrides it.
