# Hardware checks

What the manuals leave open, per driver. Line numbers refer to
`pdftotext -layout` output of the manual named.

Start with `cargo run -p lxi-scope --example probe -- <ip>`. The test
commands are in the [README](../README.md#tests); `hardware` and
`hardware_features` set and read back with nothing connected.

`hardware_signal` uses the scope's own probe-compensation square wave: CH1
on the [Probe Comp.] pin, CH2 too for `math_on_real_data` (skipped
otherwise). `LXI_PROBE` is the probe factor, default 10; use 1 for a 1:1
probe or a BNC lead. Compensate a 10:1 probe first. Frequency and amplitude
are measured from the samples, since the manual gives neither.

```sh
LXI_HOST=<ip> LXI_PROBE=10 cargo test -p lxi-scope --test hardware_signal -- --ignored --nocapture --test-threads=1
```

| Test | Checks |
|---|---|
| `edge_trigger_fires` | rising and falling edge fire at mid-level with the right edge at t = 0; no trigger above the signal |
| `wait_armed_then_trigger` | `wait_armed` returns and the signal then triggers without `force_trigger`, five times |
| `waveform_scaling` | `measure` Top/Base/Amplitude agree with the samples; levels stay put after a scale/offset change; record covers the 12 divisions, trigger in the middle |
| `measurements` | frequency, period, widths, duty cycle against the period found in the samples |
| `width_triggers_fire` | pulse width `>`, `<`, within and timeout fire on one side of the high time only |
| `fft_peak` | largest peak at the fundamental; 3rd harmonic ≈ −9.5 dB, well above the 2nd |
| `math_on_real_data` | CH1 − CH2 flat at 0 V; CH1 + CH2 printed only (math scale may clip) |

All seven pass on the RTM3002 (2026-12-14, 10:1 probe, CH2 empty): the pin
gives 1.000 kHz, 0.016 … 1.510 V, 50.0 % duty; armed after 65–155 ms; FFT
fundamental −3.5 dBV, 3rd harmonic 9.5 dB below, 2nd 26 dB below. Runt,
slew-rate and digital checks would need the pattern generator (option
R&S RTM-B6).

## Common to all drivers

- Run state while armed: the RTM3002 answers `ACQ:STAT?` with `STOP`,
  not `RUN` as its manual implies. `single_waits_for_trigger` checks this
  per driver.
- `*OPC` after single sets ESR bit 0 only when the acquisition is done
  (R&S MXO/RTO, Tektronix). Confirmed on the RTM3002 only.
- Current channels (`ChannelConfig::current_sense`). R&S RT: unit A,
  `ATT:MAN` = 1/shunt, verified. RTO6/RTP: `GAIN:MAN` = shunt in V/A (RTO6
  en_14 l.69290), not verified; check with
  `cargo run -p lxi-scope --example amps_check -- <ip>` on the probe-adjust
  output. MXO's manual says the gain multiplies (MXO4 l.6619), so MXO
  refuses until checked. Both need a 1:1 probe and unit A read back. Rigol
  and Tek refuse.
- Arming latency: after `SING` the RTM3002 needs the pre-trigger time
  plus ~80 ms before it takes a trigger. `wait_armed` handles it on R&S RT
  (`STAT:OPER:COND?` bit 3). Other drivers return `Unsupported`;
  candidates: MXO/RTO `STAT:OPER:COND?` bit 3, Rigol `:TRIG:STAT?` = WAIT,
  Tek `TRIGger:STATE?` = READY, LeCroy `INR?` bit 13.
- Channel count for models whose `*IDN?` has no channel digit (`MXO4`,
  `RTO6`, `RTP`): pass `.analog_channels(n)` until a query is found.

## R&S RT (`rs_rt.rs`)

Run on an RTM3002 (FW 01.710, VXI-11, no options: `*OPT?` = `0`) on
2026-12-08 with `hardware` and `hardware_features`. Line numbers: RTM3000
en_12.

| # | Check | Result | Manual |
|---|---|---|---|
| 1 | Pulse width (<, >, within, outside), runt, timeout, slew rate: set and read back | ok | l.21503–21825 |
| 2 | Runt without width sent as `RANG LONG` + `WIDT 0` | ok, reads back as `width: None` | l.21767 |
| 3 | Trigger holdoff set/read/off | ok (1 ms reads 1.00000005 ms) | — |
| 4 | Math ADD/SUB/MUL/DIV set, read back, waveform | ok | l.22198 |
| 5 | FFT = `SPEC` application as math 1; window, unit, centre, span round trip | ok after a fix: span and centre limit each other (span ≥ ~centre/21, centre ≥ span/2), out-of-range values are clamped with -222, so the driver moves both in turn | l.25522–25700 |
| 6 | `read_spectrum`: `XOR?`/`XINC?` = f0/df; `FORM REAL` applies | ok; the data cover the whole FFT from 0 Hz (32768 bins), not only the span | l.25804–25855 |
| 7 | Setup slots `/INT/SETTINGS/SLOT<n>.SET` | ok | l.28052–28067 |
| 8 | `SYST:SET?` / `SYST:SET <block>` round trip | ok (6994-byte binary block) | l.28463 |
| 9 | References: `REFC1:SOUR CH1` + `UPD`, read REF1 | ok (REF1 holds 130432 points of a 6 M record) | l.22454–22503 |
| 10 | `*TRG` with no acquisition waiting | gives -221; the driver now ignores it | — |
| 11 | Digital channels (`LOG`/`DIG` commands, `FORM ASC,0`, thresholds) | open: needs the MSO option; without it `-221 Settings conflict` | l.37248–37523 |
| 12 | Digital edge trigger level | open: accepted without the option, threshold reads back 0.5 V after setting 1.0 V | l.21234 |
| 13 | Segmented memory (`ACQ:SEGM:STAT`, `HIST:CURR`) | open: needs the option; without it `-221 Settings conflict` | l.23546–23680 |
| 14 | FFT span/centre with the acquisition running | ok after a fix: the span/RBW ratio can drop to 25, then `SPAN 10000` is accepted without -222 but rounded to 9540 Hz; the driver now takes the read-back value once a round passes without -222. With the FFT on, the scope sets its own timebase (0.46 s/div for a 10 kHz span) | l.7800–7810, l.25600–25690 |

## R&S MXO / RTO / RTP (`rs_mxo.rs`)

| # | Check | Manual |
|---|---|---|
| 1 | `*ESR?` works on MXO (not in its common-command list) | MXO4 en_20 l.43180, l.42413 |
| 2 | `STAT:OPER:COND?` bit 4 set while armed and waiting | MXO4 l.42488, RTO6 en_14 l.63143 |
| 3 | `MEAS<m>:ENAB` vs `MEAS<m>:ACTive` | MXO4 l.54220–54245 |
| 4 | MXO `PDELta` is peak-to-peak | MXO4 l.54336, RTO6 l.77310 |
| 5 | MXO `HCOP:DATA?` returns an IEEE block | MXO4 l.53659 |
| 6 | RTO6 `TRIG:ANED:FILT` LF/RF swapped in the description | RTO6 l.74064–74075 |
| 7 | RTO6 `TRIG:COUP` depends on the DSP filter | RTO6 l.71232 |
| 8 | RTO `FORM REAL,32` byte order is little-endian | RTO6 l.66016 |
| 9 | Blocks ≥ 1 GB use `#(len)`, which `parse_block` can't read | MXO4 l.43413, RTO6 l.65982 |
| 10 | MXO external trigger slope via `TRIG:EVEN1:EDGE:SLOP` | MXO4 l.7440 |
| 11 | `C:\Temp` exists on the RTO6 (screenshot temp file) | RTO6 l.64307 |
| 12 | RTP DCL/AC need the 1 MΩ adapter | RTP1803 en_10 l.63697 |
| 13 | Width/runt/window/slew `±Delta` is the half range (`Within` → centre, half width) | MXO4 l.48181, l.48312; RTO6 l.71829 |
| 14 | MXO edge/width/timeout on `D0…D15` use the `TRIG:EVEN1` tree | MXO4 l.7237, l.47830 |
| 15 | RTO digital trigger: `TRIG1:SOUR D<n>` + `TRIG1:PAR:TYPE` | RTO6 l.136524–136697 |
| 16 | `TRIG:HOLD:MODE`/`TIME`/`AUT?` without suffix on RTO6/RTP | RTO6 l.73269, l.73315 |
| 17 | `TYPE?`/`RANG?`/`POL?` answer in short form | MXO4 l.47761; RTO6 l.71610 |
| 18 | `CALC:MATH<n>:EXPR?` answers in the syntax that was set; RTO accepts `'fftmag(Ch1Wfm1)'` | MXO4 l.51538; RTO6 l.75343, l.11868 |
| 19 | RTO FFT `DATA:HEAD?` gives start/stop frequency | RTO6 l.82581 |
| 20 | MXO spectrum `MAGN:SCAL LIN` is V RMS | MXO4 l.56857 |
| 21 | MXO `DIG<n>:DATA?` follows `FORM REAL,32`; RTO `DIG<n>:DATA?` is ASCII 0/1 | MXO4 l.54016; RTO6 l.137101 |
| 22 | `DIG<n>:THR` works without `DIG:TECH MAN` | MXO4 l.99731; RTO6 l.135965 |
| 23 | History: `ACQ:HIST:CURR` (MXO) / `CHAN<n>:HIST:CURR` (RTO) selects the segment; `ACQ:AVA?` = segments acquired | MXO4 l.51762, l.45698; RTO6 l.75944 |
| 24 | RTO `ACQ:SEGM:STAT ON` starts a series by itself or needs `SING` | RTO6 l.64600 |
| 25 | `*SAV`/`*RCL` accept 1..99 | MXO4 l.43293; RTO6 l.65853 |
| 26 | Saveset via `MMEM:SAV`/`MMEM:DATA`/`MMEM:RCL`; `/home/storage/userData` writable on MXO | MXO4 l.52859, l.20564; RTO6 l.86370 |
| 27 | `REFC<r>:UPD` completes before `*OPC?` | MXO4 l.52100; RTO6 l.74770 |

Side effect: waveform reads on RTO/RTP set `EXP:WAV:INCX OFF` and
`EXP:WAV:MULT OFF`.

## Rigol (`rigol.rs`)

| # | Check | Guide |
|---|---|---|
| 1 | WORD byte order is little-endian (all DHO families) | DHO1000/4000 l.27676, DHO800 l.27641, DHO5000 l.33808 |
| 2 | 250 kB per `:WAV:DATA?` batch is accepted (documented for DS1000Z/DS2000A only) | DS1000Z l.9678, DS2000A l.17879 |
| 3 | Preamble `<points>` in RAW mode is the memory depth, not `:WAV:POIN` | DS2000A l.18264, l.18143 |
| 4 | `:TIM:MAIN:OFFS` positive = screen centre after the trigger | DS1000Z l.7213, DHO1000 l.18389 |
| 5 | Channel offset sign (API offset = −`:CHAN:OFFS`) | DS1000Z l.7503 |
| 6 | `:MEAS:ITEM?` without enabling the item first returns a fresh value | DS1000Z l.5875 |
| 7 | DS70000 `:CHAN:BWL` 1G/2G at 50 Ω | DS70000 l.5580 |
| 8 | Sweep after `:SINGle` + `:RUN`; 500 ms grace window | — |
| 9 | Memory depths depend on enabled channels (DS1000Z, DS2000A) | — |
| 10 | Digital `:WAV:DATA?` layout (RAW bit per group, NORMal status byte); undocumented on MSO8000, DHO900, MHO5000 | DS1000Z l.9584, MSO5000 l.11758 |
| 11 | DS2000A `:WAV:SOUR LA` is WORD, D7..D0 in the first byte | DS2000A l.17669 |
| 12 | FFT math `:WAV:PRE?` X values are Hz | MSO5000 l.11758 |
| 13 | Recorder frame selection (`:REC:CURR`, `:FUNC:WREP:FCUR`) is what `:WAV:DATA?` reads; frame 1 oldest | MSO5000 l.6460, DHO1000 l.14452, DS1000Z l.3735 |
| 14 | `:RUN` starts recording when the recorder is on (else `:RECord:STARt`) | DS1000Z l.3556, MSO5000 l.6426 |
| 15 | `*RCL <n>` takes a register | DHO1000 l.8869, MSO5000 l.4195 |
| 16 | `:SYST:SET #9…` restores, also binary setups (DS1000Z, DS2000A) | MSO5000 l.8457, DS1000Z l.6858 |
| 17 | Undocumented `:TRIG:PULS:POL`/`:TRIG:SLOP:POL` on MSO5000/DS7000/DS8000-R/MSO8000 (would enable more triggers) | MSO5000 l.9047, MSO8000 l.25015 |
| 18 | `:TRIG:HOLD?` returns exactly the minimum after it was set | DS1000Z l.7399 |
| 19 | `:TRIG:WIND:POS ENTER` accepted; answer `ENT` or `ENTER` | DHO1000 l.21461 |
| 20 | MSO5000 FFT span via `:FFT:FREQ:STAR/END` | MSO5000 l.5339 |
| 21 | Enabling a D channel needs `:LA:STAT ON` and leaves others alone | DS1000Z l.4137, DHO800 l.9490 |
| 22 | DS1000Z math readback `:MATH:DISP?`, `SUBT` | DS1000Z l.4267 |

## Tektronix (`tek.rs`)

| # | Check | Manual |
|---|---|---|
| 1 | `t0` from `XZEro`/`PT_Off` (MSO5, DPO70000) | 4/5/6 l.95641, l.95376; DPO70000 l.70281 |
| 2 | `ACQuire:STATE?` 1 while armed, 0 when done | 4/5/6 l.12990 |
| 3 | `ACQuire:STATE RUN` in single mode sets the OPC bit; `DESE` bit 0 on | 4/5/6 l.96019, l.27712; DPO70000 l.36085 |
| 4 | TBS2000B / DPO70000 `HORizontal:POSition` = trigger at P % of screen | TBS2000B l.5322, l.5308; DPO70000 l.26267, l.26176 |
| 5 | Modern measurements: `MEASUrement:LIST?` diff, `RESUlts:CURRentacq:MEAN?` | 4/5/6 l.42079, l.39910, l.48637 |
| 6 | MDO3 `HARDCopy STARt` sends the image to the interface | MDO3 l.17174 |
| 7 | DPO70000 screenshot via `EXPort STARt` + `BUSY?` | DPO70000 l.23412 |
| 8 | `FILESystem:READFile` raw bytes over VXI-11 and HiSLIP | DPO70000 l.23934 |
| 9 | `CH<x>:BANdwidth` takes Hz (example says MHz) | 4/5/6 l.24991 |
| 10 | TBS2000B external trigger level and CH3/CH4 as source | TBS2000B l.8119, l.8037 |
| 11 | DPO70000 `ACQuire:NUMAVg` range | — |
| 12 | 4/5/6 Series `AUXiliary` trigger only on models with an aux input | 4/5/6 l.93876 |
| 13 | TBS2000B speaks VXI-11 at all | [manuals.md](manuals.md) |
| 14 | TBS pulse-width tree `PULSEWidth` vs `PULse:WIDth` | TBS2000B l.8303–8384 |
| 15 | Modern timeout/pulse level is `TRIGger:A:LEVel:CH<x>` | 4/5/6 l.92617 |
| 16 | Digital trigger level = bit threshold (`DIGGRP<x>:D<b>:THReshold`, `DCH1_D<n>:THReshold`) | 4/5/6 l.27909; 2 Series l.12628 |
| 17 | 4/5/6 digital numbering `CH<n/8+1>_D<n%8>`; `DATa:WIDth 1` gives the state in the LSB | 4/5/6 l.939, l.27056 |
| 18 | MDO3 `D<x>` as `DATa:SOUrce`, one byte 0/1 per sample | MDO3 l.14141 |
| 19 | DPO70000 pulse thresholds and glitch `TRIGIF ACCept`/`REJect` | DPO70000 l.54170, l.54486 |
| 20 | Holdoff minimum: modern `TIMe 0`, MDO3/TBS 20 ns | 4/5/6 l.93807; MDO3 l.43788 |
| 21 | Modern `MATH:ADDNew` shows the math; FFT `XZEro`/`XINcr` are f0/df in Hz | 4/5/6 l.37852, l.39449 |
| 22 | MDO3 `SPECTral:MAG DB` is dBV RMS | MDO3 l.21441 |
| 23 | MDO3 math `/`; TBS `MATH:DEFINE` with CH3/CH4 | MDO3 l.21004; TBS l.5830 |
| 24 | FastFrame frame 1 = first acquired; `XZEro` relative to that frame | 4/5/6 l.27360; DPO70000 l.15683 |
| 25 | `SET?` written back as one message restores the setup | 4/5/6 l.85482; TBS l.7726 |
| 26 | `*RCL` may restore `HEADer ON` (driver re-sends `HEADer OFF`) | MDO3 l.28129 |
| 27 | `SAVe:WAVEform <src>,REF<n>` without `REF:ADDNew`; `BUSY?` covers it | 4/5/6 l.96052 |

## Teledyne LeCroy (`lecroy.rs`)

Set Remote to LXI first ([manuals.md](manuals.md#teledyne-lecroy)).
Line numbers: 2026 MAUI remote control manual.

| # | Check | Manual |
|---|---|---|
| 1 | `TRDL?` returns the value that was set | l.9439, l.9442–9445 |
| 2 | `TRMD?` reads `STOP` after a finished single | l.9535 |
| 3 | `INR?` bit 0 set once per completed single | l.13287 |
| 4 | `HCSU …DEST,REMOTE` + `SCDP` image transfer | l.12146, l.12209 |
| 5 | `PAVA?` format under `CHDR OFF` (units stripped?) | l.10959 |
| 6 | WAVEDESC1 size 344 vs 346 bytes | l.7621 |
| 7 | `VBS? 'return=app.Acquisition.Horizontal.TimePerPoint'` returns a bare number | l.3623 |
| 8 | `CMR?`/`EXR?` read 0 after `*CLS`; a bad `BWL` sets one | — |
| 9 | WaveSurfer 3000z speaks VXI-11 at all (its manual lists only VICP, USBTMC, GPIB) | WaveSurfer 3000z OM l.4020 |
| 10 | HDO8000A edge trigger on C5–C8 | l.9785 |
| 11 | `TRSE GLIT` on WaveSurfer 3000z/4000HD (their OM lists Width, not Glitch) | l.9667; WS3000z OM l.1751 |
| 12 | Glitch `HT,PL` (greater than) really refused | l.9688–9700; HDO4000A OM l.2159 |
| 13 | `TRSE?` `HV`/`HV2` format under `CHDR OFF`; `TRSE EDGE` after GLIT clears `HT,PS` | l.9619, l.9757 |
| 14 | Edge holdoff `TRSE EDGE,…,HT,TI,HV,<t>` | l.9688; HDO4000A OM l.2500 |
| 15 | `F1:DEF?` answer format under `CHDR OFF` | l.11743 |
| 16 | FFT `TYPE`/`WINDOW` keywords (2026 table vs 2017 example) | l.11812; 2017 l.11018 |
| 17 | FFT `VERTUNIT` `dBm`/`V`, `HORUNIT` `Hz` | l.7787; HDO4000A OM l.3824 |
| 18 | `WFSU …,SN,n` + `WF? ALL`: TRIGTIME content; `SEQ ON,<n>` and `SEQ?` | l.7633, l.9284, l.14087 |
| 19 | `PNSU?`/`PNSU #9…` round trip | l.12613–12655 |
| 20 | `*SAV`/`*RCL` panels 1..6 on every family | l.12688, l.12802 |
| 21 | `VBS 'app.Memory.M1.View = True'` shows a memory; `STO F<n>,M<m>` | l.3429, l.13824 |

## API gaps the drivers ran into

- `BandwidthLimit` can't say "full" when the scope only reports the bandwidth
  in effect (MXO, Tektronix), or "ON" (Rigol DHO, MSO8000, DS70000).
- `AcquisitionMode` has no envelope, ULTRa (Rigol), RMS (RTO) or WfmDB (Tek);
  getters return `mode: None` for these.
- `AcquisitionConfig::record_length` can't express "auto".
- `Waveform` has no vertical unit and no second data array (peak detect).
- LeCroy `TRMD` mixes sweep and run state; the driver caches the sweep.
- Measurement units for duty cycle/overshoot (ratio vs percent) are not defined.
- `WindowCondition` has no "stays inside/outside for a time" (R&S, Tek).
- `TimeoutTrigger` can't express dropout ("no edge of one slope for t",
  LeCroy) and needs a level the DS1000Z/DS2000A timeout trigger lacks.
- `RuntTrigger::width = None` is sent as "longer than 0" where the instrument
  always compares the width (R&S RT).
- `Feature::References` bundles save, show and read back; Rigol can save but
  not read back, and shows all references with one switch.
- MXO spectra are not a `Source`, so they can't feed measurements or math.
- Interval, pattern, state, setup-and-hold and serial triggers; holdoff by
  events; protocol decoding: no API.
