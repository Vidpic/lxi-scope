# lxi-transport

[![crates.io](https://img.shields.io/crates/v/lxi-transport?style=flat-square&logo=rust&logoColor=white)](https://crates.io/crates/lxi-transport)
[![docs.rs](https://img.shields.io/docsrs/lxi-transport?style=flat-square&logo=docsdotrs&logoColor=white)](https://docs.rs/lxi-transport)
[![license: MIT](https://img.shields.io/crates/l/lxi-transport?style=flat-square)](LICENSE-MIT)

SCPI over LAN for LXI instruments: VXI-11 and HiSLIP in Rust on tokio, no
VISA. Used by [`lxi-scope`](https://github.com/Vidpic/lxi-scope).

```rust
use lxi_transport::{Connection, ScpiExt, ScpiTransport};

let mut inst = Connection::connect("TCPIP::192.168.1.50::hislip0::INSTR").await?;
println!("{}", inst.identify().await?);
let setup = inst.query_block("SYST:SET?").await?;   // IEEE 488.2 block
inst.check_errors().await?;                          // SYST:ERR?
```

Resource strings: `TCPIP::<host>[::inst0][::INSTR]` (VXI-11),
`TCPIP::<host>::hislip0[,<port>][::INSTR]` (HiSLIP).

License: [MIT](LICENSE-MIT).
