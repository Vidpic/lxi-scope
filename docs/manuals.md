# Remote-control manuals

PDFs in [`manuals/`](manuals), one folder per vendor, named
`<family>[-om]-<edition>.pdf`; the edition is the vendor's (`en14`), the
Tektronix part number or the release month.

## Which families are in

A family is in if it is still sold (or we own one) and speaks VXI-11 or
HiSLIP. Left out:

| Family | Reason |
|---|---|
| R&S RTE1000, RTO2000 | discontinued (RTO6 replaces RTO2000) |
| R&S HMO series, RTC1000 | no VXI-11 or HiSLIP |
| Tektronix TBS1000C | no LAN protocol documented, USB only |

Sales status not yet confirmed: R&S RTH1000; Rigol DS8000-R, DS70000,
MSO8000; LeCroy HDO8000A, LabMaster 10Zi-A, WaveRunner 9000.

## Rohde & Schwarz

The SCPI reference is a chapter of the user manual.
Source: `https://scdn.rohde-schwarz.com/ur/pws/dl_downloads/pdm/cl_manuals/...`

| Family | File | HiSLIP | VXI-11 |
|---|---|---|---|
| RTH1000 Scope Rider | rth1000-en21.pdf | – | yes |
| RTB2000 / RTB 2 | rtb2-en03.pdf (newest English) | – | yes |
| RTM3000 | rtm3000-en12.pdf | – | yes |
| RTA4000 | rta4000-en11.pdf | – | yes |
| MXO 3 | mxo3-en08.pdf | yes | yes |
| MXO 4 | mxo4-en20.pdf | yes | yes |
| MXO 5 / MXO 5C | mxo5-en15.pdf, mxo5c-en13.pdf | yes | yes |
| RTO6 | rto6-en14.pdf | yes | yes |
| RTP (1320 and newer 1803 hardware) | rtp1320-en21.pdf, rtp1803-en10.pdf | yes | yes |

## Rigol

One Programming Guide per series.
Source: `https://www.rigol.com/dam/global/downloads/brochures/en/program-guide/oscilloscopes/`

| Series | File |
|---|---|
| DS1000Z / MSO1000Z (DS1000Z-E not named) | ds1000z-2015-12.pdf |
| DHO800 / DHO900 | dho800-dho900-2025-04.pdf |
| DHO1000 / DHO4000 | dho1000-dho4000-2022-12.pdf |
| MHO5000 / DHO5000 | dho5000-mho5000-2024-12.pdf |
| DS2000A / MSO2000A | ds2000a-2019-05.pdf |
| MSO5000 | mso5000-2025-05.pdf |
| DS7000 / MSO7000 | ds7000-2019-09.pdf |
| MSO8000, MSO8000A | mso8000-2024-06.pdf, mso8000a-2022-12.pdf |
| DS8000-R | ds8000-r-2020-11.pdf |
| DS70000 | ds70000-2024-10.pdf |

Protocol: VXI-11 only. The guides say "LXI" and use `TCPIP::<ip>::INSTR`;
none mentions HiSLIP.

## Teledyne LeCroy

All MAUI scopes share one command manual (two editions), plus one
operator's manual (`-om`) per family.
Source: `https://cdn.teledynelecroy.com/files/manuals/`

| Family | File |
|---|---|
| all MAUI families | maui-2026-02.pdf, maui-2017-01.pdf |
| WaveSurfer 3000z | wavesurfer3000z-om-2023-10.pdf |
| WaveSurfer 4000HD | wavesurfer4000hd-om-2023-11.pdf |
| HDO4000 / HDO4000A | hdo4000a-om-2025-11.pdf |
| HDO6000B | hdo6000b-om-2025-11.pdf |
| HDO8000A / MDA800A | hdo8000a-om-2019-01.pdf |
| WaveRunner 8000HD | waverunner8000hd-om-2023-11.pdf |
| WaveRunner 9000 / 8000-R | waverunner9000-om-2025-11.pdf |
| WavePro HD | waveprohd-om-2025-11.pdf |
| LabMaster 10Zi-A | labmaster-om-2025-11.pdf |

Missing: WaveMaster 8Zi-B operator's manual (CDN refuses every name; get it
from https://teledynelecroy.com/oscilloscope/wavemaster-sda-dda-8-zi-b-oscilloscopes/sda-816zi-b).

Protocol: VXI-11 only. Set Utilities > Utilities Setup > Remote to LXI
(default VICP is not supported); Windows-based scopes ask for the admin
password.

## Tektronix

One programmer manual per family. Source: `https://download.tek.com/manual/`
unless marked *mirror*.

| Family | File | VXI-11 | HiSLIP | Status |
|---|---|---|---|---|
| TBS2000B | tbs2000b-077114904.pdf | *unclear* (only in reset list) | – | current; verify on hardware |
| 2 Series MSO | mso2-077177608.pdf | yes | yes (4880) | current |
| 3 Series MDO | mdo3-077149806.pdf | yes (named as the Ethernet 488.2 interface, no `VXI:` commands) | – | current |
| 4/5/6 Series MSO incl. B, 58LP, LPD64 | mso456-077189805.pdf | yes | yes, off by default | current (B models) |
| 7 Series DPO | dpo7-077186004.pdf (*mirror*: calplus.de) | yes | yes, off by default | current |
| DPO70000SX / MSO/DPO70000DX | dpo70000-077001026.pdf | yes (python-vxi11 examples) | – | current |

Switch HiSLIP on with `HISLip:ENABle`.

Discontinued, left out: MSO/DPO2000B, MSO/DPO3000, MSO/DPO4000(B),
MDO4000C, MSO/DPO5000B, DPO7000C, TPS2000B. MDO3000 possibly still sold
(unconfirmed).
