//! VXI-11 transport (`TCPIP::<host>::inst0::INSTR`), implemented directly on
//! ONC RPC over TCP.

use async_trait::async_trait;
use tokio::io::{AsyncReadExt, AsyncWriteExt};
use tokio::net::TcpStream;

use std::time::Duration;

use crate::util::{DEFAULT_IO_TIMEOUT, connect_tcp, with_timeout};
use crate::{Error, Result};

const PORTMAP_PORT: u16 = 111;
const PORTMAP_PROG: u32 = 100_000;
const PORTMAP_VERS: u32 = 2;
const PORTMAP_GETPORT: u32 = 3;
const IPPROTO_TCP: u32 = 6;

const CORE_PROG: u32 = 0x0607AF;
const CORE_VERS: u32 = 1;
const CREATE_LINK: u32 = 10;
const DEVICE_WRITE: u32 = 11;
const DEVICE_READ: u32 = 12;
const DESTROY_LINK: u32 = 23;

/// `Device_Flags` END bit: the last chunk of a message.
const FLAG_END: u32 = 0x08;
/// `Device_ReadResp.reason` END bit: the device finished the response.
const REASON_END: u32 = 0x04;

/// Extra time the RPC layer waits beyond the instrument-side timeout.
const RPC_GRACE: Duration = Duration::from_secs(2);

/// Size we request per `device_read` call.
const READ_CHUNK: u32 = 1 << 20;

// ---- XDR encoding -------------------------------------------------------

struct Xdr(Vec<u8>);

impl Xdr {
    fn u32(&mut self, v: u32) -> &mut Self {
        self.0.extend_from_slice(&v.to_be_bytes());
        self
    }
    fn opaque(&mut self, data: &[u8]) -> &mut Self {
        self.u32(data.len() as u32);
        self.0.extend_from_slice(data);
        self.0.resize(self.0.len() + (4 - data.len() % 4) % 4, 0);
        self
    }
}

struct XdrReader<'a>(&'a [u8]);

impl XdrReader<'_> {
    fn u32(&mut self) -> Result<u32> {
        if self.0.len() < 4 {
            return Err(Error::Protocol("VXI-11: truncated RPC reply".into()));
        }
        let (head, rest) = self.0.split_at(4);
        self.0 = rest;
        Ok(u32::from_be_bytes(head.try_into().unwrap()))
    }
    fn opaque(&mut self) -> Result<Vec<u8>> {
        let len = self.u32()? as usize;
        let padded = len + (4 - len % 4) % 4;
        if self.0.len() < padded {
            return Err(Error::Protocol("VXI-11: truncated RPC reply".into()));
        }
        let data = self.0[..len].to_vec();
        self.0 = &self.0[padded..];
        Ok(data)
    }
}

// ---- ONC RPC client over TCP -------------------------------------------

struct RpcClient {
    stream: TcpStream,
    /// Network timeout per RPC read/write. Kept a little above the
    /// instrument-side timeout so the device reports its own timeout first.
    timeout: Duration,
    prog: u32,
    vers: u32,
    xid: u32,
}

impl RpcClient {
    async fn connect(host: &str, port: u16, prog: u32, vers: u32) -> Result<Self> {
        Ok(Self {
            stream: connect_tcp(host, port).await?,
            timeout: DEFAULT_IO_TIMEOUT + RPC_GRACE,
            prog,
            vers,
            xid: 1,
        })
    }

    /// Make one call and return the procedure's result bytes.
    async fn call(&mut self, procedure: u32, args: &[u8]) -> Result<Vec<u8>> {
        self.xid = self.xid.wrapping_add(1);
        let mut msg = Xdr(Vec::with_capacity(44 + args.len()));
        msg.u32(0) // record mark placeholder
            .u32(self.xid)
            .u32(0) // CALL
            .u32(2) // RPC version
            .u32(self.prog)
            .u32(self.vers)
            .u32(procedure)
            .u32(0) // cred: AUTH_NULL
            .u32(0)
            .u32(0) // verf: AUTH_NULL
            .u32(0);
        msg.0.extend_from_slice(args);
        let mark = 0x8000_0000 | (msg.0.len() as u32 - 4);
        msg.0[..4].copy_from_slice(&mark.to_be_bytes());

        with_timeout(self.timeout, self.stream.write_all(&msg.0)).await?;

        loop {
            let reply = self.read_record().await?;
            let mut r = XdrReader(&reply);
            if r.u32()? != self.xid {
                continue; // stale reply from an earlier, timed-out call
            }
            if r.u32()? != 1 {
                return Err(Error::Protocol("VXI-11: expected RPC reply".into()));
            }
            if r.u32()? != 0 {
                return Err(Error::Protocol("VXI-11: RPC call denied".into()));
            }
            r.u32()?; // verf flavor
            r.opaque()?; // verf body
            let accept = r.u32()?;
            if accept != 0 {
                return Err(Error::Protocol(format!(
                    "VXI-11: RPC call not accepted (accept_stat {accept})"
                )));
            }
            return Ok(r.0.to_vec());
        }
    }

    async fn read_record(&mut self) -> Result<Vec<u8>> {
        let mut record = Vec::new();
        loop {
            let mut hdr = [0u8; 4];
            with_timeout(self.timeout, self.stream.read_exact(&mut hdr)).await?;
            let mark = u32::from_be_bytes(hdr);
            let start = record.len();
            record.resize(start + (mark & 0x7FFF_FFFF) as usize, 0);
            with_timeout(self.timeout, self.stream.read_exact(&mut record[start..])).await?;
            if mark & 0x8000_0000 != 0 {
                return Ok(record);
            }
        }
    }
}

// ---- VXI-11 core channel -----------------------------------------------

/// SCPI over VXI-11, addressed as `TCPIP::<host>::inst0::INSTR`.
///
/// Every LXI instrument supports it, so it is the safest default for LAN.
pub struct Vxi11Transport {
    rpc: RpcClient,
    io_timeout: Duration,
    link_id: u32,
    max_recv_size: usize,
}

impl Vxi11Transport {
    /// Ask the portmapper for the core channel port, then create a link to
    /// `device` (usually `inst0`).
    pub async fn connect(host: &str, device: &str) -> Result<Self> {
        let port = {
            let mut pm = RpcClient::connect(host, PORTMAP_PORT, PORTMAP_PROG, PORTMAP_VERS).await?;
            let mut args = Xdr(Vec::new());
            args.u32(CORE_PROG).u32(CORE_VERS).u32(IPPROTO_TCP).u32(0);
            let res = pm.call(PORTMAP_GETPORT, &args.0).await?;
            let port = XdrReader(&res).u32()?;
            u16::try_from(port)
                .ok()
                .filter(|p| *p != 0)
                .ok_or_else(|| Error::Protocol(format!("VXI-11: no core channel on {host}")))?
        };

        let mut rpc = RpcClient::connect(host, port, CORE_PROG, CORE_VERS).await?;
        let mut args = Xdr(Vec::new());
        args.u32(std::process::id()) // clientId
            .u32(0) // lockDevice = false
            .u32(0) // lock_timeout
            .opaque(device.as_bytes());
        let res = rpc.call(CREATE_LINK, &args.0).await?;
        let mut r = XdrReader(&res);
        check(r.u32()?, "create_link")?;
        let link_id = r.u32()?;
        r.u32()?; // abortPort
        let max_recv_size = r.u32()?.max(1024) as usize;

        Ok(Self {
            rpc,
            io_timeout: DEFAULT_IO_TIMEOUT,
            link_id,
            max_recv_size,
        })
    }

    fn io_timeout_ms(&self) -> u32 {
        u32::try_from(self.io_timeout.as_millis()).unwrap_or(u32::MAX)
    }

    async fn send(&mut self, msg: &[u8]) -> Result<()> {
        let mut data = Vec::with_capacity(msg.len() + 1);
        data.extend_from_slice(msg);
        data.push(b'\n');

        let mut rest = &data[..];
        while !rest.is_empty() {
            let n = rest.len().min(self.max_recv_size);
            let flags = if n == rest.len() { FLAG_END } else { 0 };
            let mut args = Xdr(Vec::with_capacity(24 + n));
            args.u32(self.link_id)
                .u32(self.io_timeout_ms())
                .u32(0) // lock_timeout
                .u32(flags)
                .opaque(&rest[..n]);
            let res = self.rpc.call(DEVICE_WRITE, &args.0).await?;
            let mut r = XdrReader(&res);
            check(r.u32()?, "device_write")?;
            let written = (r.u32()? as usize).min(n);
            if written == 0 {
                return Err(Error::Protocol(
                    "VXI-11: device_write accepted 0 bytes".into(),
                ));
            }
            rest = &rest[written..];
        }
        Ok(())
    }

    async fn receive(&mut self) -> Result<Vec<u8>> {
        let mut out = Vec::new();
        loop {
            let mut args = Xdr(Vec::with_capacity(24));
            args.u32(self.link_id)
                .u32(READ_CHUNK)
                .u32(self.io_timeout_ms())
                .u32(0) // lock_timeout
                .u32(0) // flags: no termChar
                .u32(0); // termChar
            let res = self.rpc.call(DEVICE_READ, &args.0).await?;
            let mut r = XdrReader(&res);
            check(r.u32()?, "device_read")?;
            let reason = r.u32()?;
            out.extend_from_slice(&r.opaque()?);
            if reason & REASON_END != 0 {
                return Ok(out);
            }
        }
    }
}

impl Drop for Vxi11Transport {
    fn drop(&mut self) {
        // Best effort: tell the instrument to release the link. We cannot
        // await in Drop, so this only goes out if the socket accepts it
        // without blocking; otherwise the instrument times the link out
        // when the TCP connection closes.
        let mut args = Xdr(Vec::new());
        args.u32(0)
            .u32(self.rpc.xid.wrapping_add(1))
            .u32(0)
            .u32(2)
            .u32(CORE_PROG)
            .u32(CORE_VERS)
            .u32(DESTROY_LINK)
            .u32(0)
            .u32(0)
            .u32(0)
            .u32(0)
            .u32(self.link_id);
        let mark = 0x8000_0000 | (args.0.len() as u32 - 4);
        args.0[..4].copy_from_slice(&mark.to_be_bytes());
        let _ = self.rpc.stream.try_write(&args.0);
    }
}

fn check(code: u32, op: &str) -> Result<()> {
    match code {
        0 => Ok(()),
        15 => Err(Error::Timeout),
        _ => Err(Error::Protocol(format!(
            "VXI-11 {op} failed: {} (error {code})",
            describe(code)
        ))),
    }
}

fn describe(code: u32) -> &'static str {
    match code {
        1 => "syntax error",
        3 => "device not accessible",
        4 => "invalid link identifier",
        5 => "parameter error",
        6 => "channel not established",
        8 => "operation not supported",
        9 => "out of resources",
        11 => "device locked by another link",
        12 => "no lock held by this link",
        17 => "I/O error",
        21 => "invalid address",
        23 => "abort",
        29 => "channel already established",
        _ => "unknown error",
    }
}

#[async_trait]
impl crate::ScpiTransport for Vxi11Transport {
    async fn write(&mut self, cmd: &str) -> Result<()> {
        self.send(cmd.as_bytes()).await
    }

    async fn write_bytes(&mut self, data: &[u8]) -> Result<()> {
        self.send(data).await
    }

    async fn read_bytes(&mut self) -> Result<Vec<u8>> {
        self.receive().await
    }

    fn set_timeout(&mut self, timeout: Duration) {
        self.io_timeout = timeout;
        self.rpc.timeout = timeout + RPC_GRACE;
    }

    fn timeout(&self) -> Duration {
        self.io_timeout
    }
}
