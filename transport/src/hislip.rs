//! HiSLIP transport (IVI-6.1), `TCPIP::<host>::hislip0::INSTR`.
//!
//! Runs in synchronized mode over the two TCP connections the protocol
//! defines (synchronous and asynchronous channel).

use async_trait::async_trait;
use tokio::io::{AsyncReadExt, AsyncWriteExt};
use tokio::net::TcpStream;

use std::time::Duration;

use crate::util::{DEFAULT_IO_TIMEOUT, connect_tcp, with_timeout};
use crate::{Error, Result};

/// Default HiSLIP port.
pub const DEFAULT_PORT: u16 = 4880;

const PROTOCOL_VERSION: u16 = 0x0100; // 1.0
/// Client vendor ID sent in `Initialize`; servers only log it.
const VENDOR_ID: [u8; 2] = *b"LX";
const FIRST_MESSAGE_ID: u32 = 0xFFFF_FF00;
/// Largest message we accept from the server.
const OUR_MAX_MESSAGE: u64 = 1 << 24;

mod msg {
    pub const INITIALIZE: u8 = 0;
    pub const INITIALIZE_RESPONSE: u8 = 1;
    pub const FATAL_ERROR: u8 = 2;
    pub const ERROR: u8 = 3;
    pub const DATA: u8 = 6;
    pub const DATA_END: u8 = 7;
    pub const INTERRUPTED: u8 = 13;
    pub const ASYNC_MAXIMUM_MESSAGE_SIZE: u8 = 15;
    pub const ASYNC_MAXIMUM_MESSAGE_SIZE_RESPONSE: u8 = 16;
    pub const ASYNC_INITIALIZE: u8 = 17;
    pub const ASYNC_INITIALIZE_RESPONSE: u8 = 18;
}

struct Message {
    kind: u8,
    control: u8,
    param: u32,
    payload: Vec<u8>,
}

async fn send(
    stream: &mut TcpStream,
    timeout: Duration,
    kind: u8,
    control: u8,
    param: u32,
    payload: &[u8],
) -> Result<()> {
    let mut buf = Vec::with_capacity(16 + payload.len());
    buf.extend_from_slice(b"HS");
    buf.push(kind);
    buf.push(control);
    buf.extend_from_slice(&param.to_be_bytes());
    buf.extend_from_slice(&(payload.len() as u64).to_be_bytes());
    buf.extend_from_slice(payload);
    with_timeout(timeout, stream.write_all(&buf)).await
}

async fn recv(stream: &mut TcpStream, timeout: Duration) -> Result<Message> {
    let mut hdr = [0u8; 16];
    with_timeout(timeout, stream.read_exact(&mut hdr)).await?;
    if &hdr[..2] != b"HS" {
        return Err(Error::Protocol("HiSLIP: bad message prologue".into()));
    }
    let len = u64::from_be_bytes(hdr[8..16].try_into().unwrap());
    if len > OUR_MAX_MESSAGE {
        return Err(Error::Protocol(format!(
            "HiSLIP: message of {len} bytes exceeds limit"
        )));
    }
    let mut payload = vec![0u8; len as usize];
    with_timeout(timeout, stream.read_exact(&mut payload)).await?;
    let msg = Message {
        kind: hdr[2],
        control: hdr[3],
        param: u32::from_be_bytes(hdr[4..8].try_into().unwrap()),
        payload,
    };
    match msg.kind {
        msg::ERROR | msg::FATAL_ERROR => Err(Error::Protocol(format!(
            "HiSLIP {} (code {}): {}",
            if msg.kind == msg::FATAL_ERROR {
                "fatal error"
            } else {
                "error"
            },
            msg.control,
            String::from_utf8_lossy(&msg.payload)
        ))),
        _ => Ok(msg),
    }
}

async fn expect(stream: &mut TcpStream, kind: u8) -> Result<Message> {
    let m = recv(stream, DEFAULT_IO_TIMEOUT).await?;
    if m.kind != kind {
        return Err(Error::Protocol(format!(
            "HiSLIP: expected message type {kind}, got {}",
            m.kind
        )));
    }
    Ok(m)
}

/// SCPI over HiSLIP (IVI-6.1), the faster successor of VXI-11.
pub struct HislipTransport {
    sync: TcpStream,
    timeout: Duration,
    // Never used after the handshake, but the session ends when it closes.
    _async: TcpStream,
    message_id: u32,
    max_message: usize,
    rmt_delivered: bool,
}

impl HislipTransport {
    /// Open a session to the HiSLIP `sub_address` (usually `hislip0`).
    pub async fn connect(host: &str, port: u16, sub_address: &str) -> Result<Self> {
        let mut sync = connect_tcp(host, port).await?;
        let param = (u32::from(PROTOCOL_VERSION) << 16) | u32::from(u16::from_be_bytes(VENDOR_ID));
        send(
            &mut sync,
            DEFAULT_IO_TIMEOUT,
            msg::INITIALIZE,
            0,
            param,
            sub_address.as_bytes(),
        )
        .await?;
        let resp = expect(&mut sync, msg::INITIALIZE_RESPONSE).await?;
        let session_id = resp.param & 0xFFFF;

        let mut async_ch = connect_tcp(host, port).await?;
        send(
            &mut async_ch,
            DEFAULT_IO_TIMEOUT,
            msg::ASYNC_INITIALIZE,
            0,
            session_id,
            &[],
        )
        .await?;
        expect(&mut async_ch, msg::ASYNC_INITIALIZE_RESPONSE).await?;

        send(
            &mut async_ch,
            DEFAULT_IO_TIMEOUT,
            msg::ASYNC_MAXIMUM_MESSAGE_SIZE,
            0,
            0,
            &OUR_MAX_MESSAGE.to_be_bytes(),
        )
        .await?;
        let resp = expect(&mut async_ch, msg::ASYNC_MAXIMUM_MESSAGE_SIZE_RESPONSE).await?;
        let server_max = resp
            .payload
            .get(..8)
            .map(|b| u64::from_be_bytes(b.try_into().unwrap()))
            .unwrap_or(u64::MAX);
        // The limit counts the 16-byte header too.
        let max_message = server_max.saturating_sub(16).clamp(256, 1 << 20) as usize;

        Ok(Self {
            sync,
            timeout: DEFAULT_IO_TIMEOUT,
            _async: async_ch,
            message_id: FIRST_MESSAGE_ID,
            max_message,
            rmt_delivered: false,
        })
    }

    async fn send_data(&mut self, msg: &[u8]) -> Result<()> {
        let mut data = Vec::with_capacity(msg.len() + 1);
        data.extend_from_slice(msg);
        data.push(b'\n');

        let mut chunks = data.chunks(self.max_message).peekable();
        while let Some(chunk) = chunks.next() {
            let kind = if chunks.peek().is_none() {
                msg::DATA_END
            } else {
                msg::DATA
            };
            let control = u8::from(std::mem::take(&mut self.rmt_delivered));
            send(
                &mut self.sync,
                self.timeout,
                kind,
                control,
                self.message_id,
                chunk,
            )
            .await?;
            self.message_id = self.message_id.wrapping_add(2);
        }
        Ok(())
    }

    async fn receive(&mut self) -> Result<Vec<u8>> {
        // The response belongs to the last message we sent.
        let expected_id = self.message_id.wrapping_sub(2);
        let mut out = Vec::new();
        loop {
            let m = recv(&mut self.sync, self.timeout).await?;
            match m.kind {
                msg::DATA | msg::DATA_END if m.param != expected_id => {
                    // Leftover from an earlier, interrupted exchange.
                    out.clear();
                }
                msg::DATA => out.extend_from_slice(&m.payload),
                msg::DATA_END => {
                    out.extend_from_slice(&m.payload);
                    self.rmt_delivered = true;
                    return Ok(out);
                }
                msg::INTERRUPTED => out.clear(),
                other => {
                    return Err(Error::Protocol(format!(
                        "HiSLIP: unexpected message type {other} (control {})",
                        m.control
                    )));
                }
            }
        }
    }
}

#[async_trait]
impl crate::ScpiTransport for HislipTransport {
    async fn write(&mut self, cmd: &str) -> Result<()> {
        self.send_data(cmd.as_bytes()).await
    }

    async fn write_bytes(&mut self, data: &[u8]) -> Result<()> {
        self.send_data(data).await
    }

    async fn read_bytes(&mut self) -> Result<Vec<u8>> {
        self.receive().await
    }

    fn set_timeout(&mut self, timeout: Duration) {
        self.timeout = timeout;
    }

    fn timeout(&self) -> Duration {
        self.timeout
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::ScpiTransport;
    use tokio::net::TcpListener;

    /// Minimal HiSLIP server: answers `*IDN?` and checks message IDs and
    /// the RMT-delivered flag.
    async fn fake_server(listener: TcpListener) {
        let (mut sync, _) = listener.accept().await.unwrap();
        let init = recv(&mut sync, DEFAULT_IO_TIMEOUT).await.unwrap();
        assert_eq!(init.kind, msg::INITIALIZE);
        assert_eq!(init.payload, b"hislip0");
        send(
            &mut sync,
            DEFAULT_IO_TIMEOUT,
            msg::INITIALIZE_RESPONSE,
            0,
            0x0100_0007,
            &[],
        )
        .await
        .unwrap();

        let (mut async_ch, _) = listener.accept().await.unwrap();
        let m = recv(&mut async_ch, DEFAULT_IO_TIMEOUT).await.unwrap();
        assert_eq!((m.kind, m.param), (msg::ASYNC_INITIALIZE, 7));
        send(
            &mut async_ch,
            DEFAULT_IO_TIMEOUT,
            msg::ASYNC_INITIALIZE_RESPONSE,
            0,
            0,
            &[],
        )
        .await
        .unwrap();
        let m = recv(&mut async_ch, DEFAULT_IO_TIMEOUT).await.unwrap();
        assert_eq!(m.kind, msg::ASYNC_MAXIMUM_MESSAGE_SIZE);
        send(
            &mut async_ch,
            DEFAULT_IO_TIMEOUT,
            msg::ASYNC_MAXIMUM_MESSAGE_SIZE_RESPONSE,
            0,
            0,
            &4096u64.to_be_bytes(),
        )
        .await
        .unwrap();

        let mut expected_id = FIRST_MESSAGE_ID;
        let mut rmt_expected = 0;
        loop {
            let Ok(m) = recv(&mut sync, DEFAULT_IO_TIMEOUT).await else {
                return;
            };
            assert_eq!(m.kind, msg::DATA_END);
            assert_eq!(m.param, expected_id);
            assert_eq!(m.control, rmt_expected);
            expected_id = expected_id.wrapping_add(2);
            rmt_expected = 0;
            if m.payload == b"*IDN?\n" {
                // Split the answer over two messages to exercise reassembly.
                send(
                    &mut sync,
                    DEFAULT_IO_TIMEOUT,
                    msg::DATA,
                    0,
                    m.param,
                    b"Fake,HiSLIP,",
                )
                .await
                .unwrap();
                send(
                    &mut sync,
                    DEFAULT_IO_TIMEOUT,
                    msg::DATA_END,
                    0,
                    m.param,
                    b"0,1.0\n",
                )
                .await
                .unwrap();
                rmt_expected = 1;
            }
        }
    }

    #[tokio::test]
    async fn handshake_and_query() {
        let listener = TcpListener::bind("127.0.0.1:0").await.unwrap();
        let port = listener.local_addr().unwrap().port();
        let server = tokio::spawn(fake_server(listener));

        let mut t = HislipTransport::connect("127.0.0.1", port, "hislip0")
            .await
            .unwrap();
        assert_eq!(t.query("*IDN?").await.unwrap(), "Fake,HiSLIP,0,1.0");
        t.write("*CLS").await.unwrap();
        assert_eq!(t.query("*IDN?").await.unwrap(), "Fake,HiSLIP,0,1.0");
        drop(t);
        server.await.unwrap();
    }
}
