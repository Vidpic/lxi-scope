use std::time::Duration;

use async_trait::async_trait;

use crate::{HislipTransport, Resource, Result, ScpiTransport, Vxi11Transport};

/// A transport picked at runtime from a VISA-style resource string.
///
/// | Resource string                         | Protocol |
/// |-----------------------------------------|----------|
/// | `TCPIP::<host>[::inst0][::INSTR]`       | VXI-11   |
/// | `TCPIP::<host>::hislip0[,<port>][::INSTR]` | HiSLIP |
pub enum Connection {
    /// A VXI-11 connection.
    Vxi11(Vxi11Transport),
    /// A HiSLIP connection.
    Hislip(HislipTransport),
}

impl Connection {
    /// Parse `resource` and open a connection with the matching protocol.
    ///
    /// ```no_run
    /// # async fn demo() -> lxi_transport::Result<()> {
    /// use lxi_transport::{Connection, ScpiTransport};
    /// let mut scope = Connection::connect("TCPIP::192.168.1.1::hislip0::INSTR").await?;
    /// println!("{}", scope.query("*IDN?").await?);
    /// # Ok(())
    /// # }
    /// ```
    pub async fn connect(resource: &str) -> Result<Self> {
        Self::open(&Resource::parse(resource)?).await
    }

    /// Open a connection to an already parsed resource.
    pub async fn open(resource: &Resource) -> Result<Self> {
        match resource {
            Resource::Vxi11 { host, device } => {
                Ok(Self::Vxi11(Vxi11Transport::connect(host, device).await?))
            }
            Resource::Hislip {
                host,
                sub_address,
                port,
            } => Ok(Self::Hislip(
                HislipTransport::connect(host, *port, sub_address).await?,
            )),
        }
    }

    fn inner(&mut self) -> &mut dyn ScpiTransport {
        match self {
            Self::Vxi11(t) => t,
            Self::Hislip(t) => t,
        }
    }
}

#[async_trait]
impl ScpiTransport for Connection {
    async fn write(&mut self, cmd: &str) -> Result<()> {
        self.inner().write(cmd).await
    }

    async fn write_bytes(&mut self, data: &[u8]) -> Result<()> {
        self.inner().write_bytes(data).await
    }

    async fn read_bytes(&mut self) -> Result<Vec<u8>> {
        self.inner().read_bytes().await
    }

    fn set_timeout(&mut self, timeout: Duration) {
        self.inner().set_timeout(timeout)
    }

    fn timeout(&self) -> Duration {
        match self {
            Self::Vxi11(t) => t.timeout(),
            Self::Hislip(t) => t.timeout(),
        }
    }
}
