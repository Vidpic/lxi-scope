# Drivers and feature support

Five drivers, 35 families. Only R&S RT has run on hardware (RTM3002); the
rest are written from the manuals and tested against a scripted transport.
Open bench checks: [hardware-checks.md](hardware-checks.md).

| Driver | Families |
|---|---|
| R&S RT (`rs_rt.rs`) | RTM3000, RTB2000, RTA4000 |
| R&S MXO / RTO (`rs_mxo.rs`) | MXO 3/4/5/5C, RTO6, RTP |
| Rigol (`rigol.rs`) | DS1000Z, DS2000A, DHO800/900, DHO1000, DHO4000, DHO5000/MHO5000, MSO5000, DS7000, MSO8000, DS8000-R, DS70000 |
| Tektronix (`tek.rs`) | 2 Series MSO, 3 Series MDO, 4/5/6 Series MSO, 7 Series DPO, DPO70000, TBS2000B |
| Teledyne LeCroy (`lecroy.rs`) | all MAUI families |
| — | R&S RTH1000: no driver (own command tree); detection and `probe` work |

## Features

Every driver has run control, channels, timebase, edge trigger, sweep and
waveform read. The rest is a [`Feature`](../scope/src/features.rs), set per
family:

```rust
if scope.supports(Feature::RuntTrigger) {
    scope.set_trigger(&Trigger::Runt(RuntTrigger::new(TriggerSource::Channel(1), 0.2, 0.8, Polarity::Positive))).await?;
}
let before_connecting = Family::Mso5000.features();
```

Without the feature a method returns `Error::Unsupported`; with it, values
the instrument lacks (an FFT window, `Polarity::Either`) return
`Error::InvalidArgument`. Neither sends anything. Licensed options are not
queried; a missing one shows up as an instrument error. A connected Rigol
reports digital channels only on MSO models.

Tables from `cargo run -p lxi-scope --example features`.

### Rohde & Schwarz

| Feature | RTH1000 (no driver) | RTB2000, RTM3000, RTA4000 | MXO 3, MXO 4, MXO 5, MXO 5C | RTO6, RTP |
|---|:-:|:-:|:-:|:-:|
| force trigger |  | ✓ | ✓ | ✓ |
| wait until armed |  | ✓ |  |  |
| acquisition settings |  | ✓ | ✓ | ✓ |
| sample rate |  | ✓ | ✓ | ✓ |
| measurements |  | ✓ | ✓ | ✓ |
| screenshots |  | ✓ | ✓ | ✓ |
| current channels |  | ✓ |  | ✓ |
| pulse-width trigger |  | ✓ | ✓ | ✓ |
| runt trigger |  | ✓ | ✓ | ✓ |
| timeout trigger |  | ✓ | ✓ | ✓ |
| window trigger |  |  | ✓ | ✓ |
| slew-rate trigger |  | ✓ | ✓ | ✓ |
| trigger holdoff |  | ✓ | ✓ | ✓ |
| math |  | ✓ | ✓ | ✓ |
| FFT |  | ✓ | ✓ | ✓ |
| digital channels |  | ✓ | ✓ | ✓ |
| setup slots |  | ✓ | ✓ | ✓ |
| setup transfer |  | ✓ | ✓ | ✓ |
| reference waveforms |  | ✓ | ✓ | ✓ |
| segmented memory |  | ✓ | ✓ | ✓ |

### Rigol

| Feature | DS1000Z | DS2000A | DHO800/900, DHO5000/MHO5000 | DHO1000, DHO4000, DS70000 | MSO5000, DS7000 | MSO8000 | DS8000-R |
|---|:-:|:-:|:-:|:-:|:-:|:-:|:-:|
| force trigger | ✓ | ✓ | ✓ | ✓ | ✓ | ✓ | ✓ |
| wait until armed |  |  |  |  |  |  |  |
| acquisition settings | ✓ | ✓ | ✓ | ✓ | ✓ | ✓ | ✓ |
| sample rate | ✓ | ✓ | ✓ | ✓ | ✓ | ✓ | ✓ |
| measurements | ✓ | ✓ | ✓ | ✓ | ✓ | ✓ | ✓ |
| screenshots | ✓ | ✓ | ✓ | ✓ | ✓ | ✓ | ✓ |
| current channels |  |  |  |  |  |  |  |
| pulse-width trigger | ✓ | ✓ | ✓ | ✓ |  | ✓ |  |
| runt trigger | ✓ | ✓ | ✓ | ✓ | ✓ | ✓ | ✓ |
| timeout trigger |  |  | ✓ | ✓ | ✓ | ✓ | ✓ |
| window trigger | ✓ | ✓ | ✓ | ✓ | ✓ | ✓ | ✓ |
| slew-rate trigger | ✓ | ✓ | ✓ | ✓ |  |  |  |
| trigger holdoff | ✓ | ✓ | ✓ | ✓ | ✓ | ✓ | ✓ |
| math | ✓ | ✓ | ✓ | ✓ | ✓ | ✓ | ✓ |
| FFT | ✓ | ✓ | ✓ | ✓ | ✓ | ✓ | ✓ |
| digital channels | ✓ | ✓ | ✓ |  | ✓ | ✓ |  |
| setup slots |  |  | ✓ | ✓ | ✓ | ✓ | ✓ |
| setup transfer | ✓ | ✓ | ✓ | ✓ | ✓ | ✓ | ✓ |
| reference waveforms |  |  |  |  |  |  |  |
| segmented memory | ✓ |  | ✓ | ✓ | ✓ | ✓ | ✓ |

### Tektronix

| Feature | TBS2000B | 2 Series MSO | 3 Series MDO | 4/5/6 Series MSO | 7 Series DPO | DPO70000 |
|---|:-:|:-:|:-:|:-:|:-:|:-:|
| force trigger | ✓ | ✓ | ✓ | ✓ | ✓ | ✓ |
| wait until armed |  |  |  |  |  |  |
| acquisition settings | ✓ | ✓ | ✓ | ✓ | ✓ | ✓ |
| sample rate | ✓ | ✓ | ✓ | ✓ | ✓ | ✓ |
| measurements | ✓ | ✓ | ✓ | ✓ | ✓ | ✓ |
| screenshots |  | ✓ | ✓ | ✓ | ✓ | ✓ |
| current channels |  |  |  |  |  |  |
| pulse-width trigger | ✓ | ✓ | ✓ | ✓ | ✓ | ✓ |
| runt trigger | ✓ | ✓ | ✓ | ✓ | ✓ | ✓ |
| timeout trigger |  | ✓ | ✓ | ✓ | ✓ | ✓ |
| window trigger |  |  |  | ✓ | ✓ | ✓ |
| slew-rate trigger |  | ✓ | ✓ | ✓ | ✓ | ✓ |
| trigger holdoff | ✓ | ✓ | ✓ | ✓ | ✓ | ✓ |
| math | ✓ | ✓ | ✓ | ✓ | ✓ | ✓ |
| FFT |  | ✓ | ✓ | ✓ | ✓ |  |
| digital channels |  | ✓ | ✓ | ✓ |  |  |
| setup slots | ✓ |  | ✓ |  |  | ✓ |
| setup transfer | ✓ | ✓ | ✓ | ✓ | ✓ | ✓ |
| reference waveforms | ✓ | ✓ | ✓ | ✓ | ✓ | ✓ |
| segmented memory |  |  |  | ✓ | ✓ | ✓ |

### Teledyne LeCroy

| Feature | all MAUI families |
|---|:-:|
| force trigger | ✓ |
| wait until armed |  |
| acquisition settings | ✓ |
| sample rate | ✓ |
| measurements | ✓ |
| screenshots | ✓ |
| current channels |  |
| pulse-width trigger | ✓ |
| runt trigger |  |
| timeout trigger |  |
| window trigger |  |
| slew-rate trigger |  |
| trigger holdoff | ✓ |
| math | ✓ |
| FFT | ✓ |
| digital channels |  |
| setup slots | ✓ |
| setup transfer | ✓ |
| reference waveforms | ✓ |
| segmented memory | ✓ |

## Notes per driver

- R&S RT: FFT is the spectrum application, shown as math 1; its data cover
  the whole FFT from 0 Hz, not only the span. Setup slots are files
  `/INT/SETTINGS/SLOT<n>.SET`. Digital channels and segmented memory are
  unverified (the RTM3002 lacks the options).
- R&S MXO / RTO: on MXO an FFT is a spectrum `CALC:SPEC<n>` (n 1–4),
  sharing slots 1–4 with math; on RTO/RTP it is a math expression. MXO 3/5/5C
  have math 1–8, MXO 4 has 1–5.
- Rigol: no off state for holdoff (the minimum reads back as `None`).
  `BLAC` is Blackman on DS1000Z/DS2000A and Blackman-Harris elsewhere. No
  guide documents reading a reference back.
- Tektronix: 4/5/6 Series digital channels are numbered across FlexChannel
  probes (`D0`–`D7` = probe on CH1, …). FFT unit on the modern scopes is dBm
  only. TBS2000B has no screenshots and no FFT readback.
- LeCroy: pulse width is the glitch trigger; MAUI documents no usable
  commands for the other triggers or digital channels. The power spectrum
  is dBm only.
- Spectra are returned in the instrument's unit (`Dbv`, `Dbm`, `Linear`);
  no driver converts dBm to dBV.

## Not covered by any driver

Protocol decoding and bus triggers, pattern/state/setup-and-hold triggers,
cursors, statistics, histograms, mask tests, search, the built-in generator
and DVM, display settings. Use raw SCPI through `scope.scpi()`.
