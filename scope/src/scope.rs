use std::ops::{Deref, DerefMut};
use std::time::Duration;

use lxi_transport::{Connection, Identity, Resource, ScpiExt, ScpiTransport};

use crate::family::channels_from_model;
use crate::{Error, Family, Oscilloscope, Protocol, Result, ScopeInfo, drivers};

/// A connected oscilloscope of any supported family.
///
/// Derefs to [`Oscilloscope`], so every trait method is available directly.
///
/// ```no_run
/// use std::time::Duration;
/// use lxi_scope::{ChannelConfig, EdgeTrigger, Scope, Slope, Source, TimebaseConfig, Trigger, TriggerSource};
///
/// # async fn demo() -> lxi_scope::Result<()> {
/// // HiSLIP if the scope offers it, VXI-11 otherwise; family from *IDN?.
/// let mut scope = Scope::connect("192.168.1.50").await?;
/// println!("{} over {}", scope.info().identity, scope.info().protocol);
///
/// scope.configure_channel(1, &ChannelConfig::new().enabled(true).scale(0.5).offset(0.0)).await?;
/// scope.configure_timebase(&TimebaseConfig::new().scale(1e-6).delay(0.0)).await?;
/// scope.set_trigger(&Trigger::Edge(EdgeTrigger::new(TriggerSource::Channel(1), 0.2, Slope::Rising))).await?;
///
/// scope.single().await?;
/// scope.wait_for_acquisition(Duration::from_secs(5)).await?;
/// let wf = scope.read_waveform(Source::Channel(1)).await?;
/// println!("{} samples at {} Sa/s", wf.len(), wf.sample_rate());
/// # Ok(())
/// # }
/// ```
pub struct Scope {
    inner: Box<dyn Oscilloscope>,
}

impl Scope {
    /// Connect to the scope at `host` (IP address or hostname) with default
    /// settings. See [`ScopeBuilder`].
    pub async fn connect(host: &str) -> Result<Self> {
        Self::builder(host).connect().await
    }

    /// Start configuring a connection to `host`.
    pub fn builder(host: &str) -> ScopeBuilder {
        ScopeBuilder::new(Target::Host(host.to_string()))
    }

    /// Start configuring a connection to a VISA resource string such as
    /// `TCPIP::10.0.0.5::hislip0::INSTR`. The string fixes the protocol.
    pub fn builder_for_resource(resource: &str) -> Result<ScopeBuilder> {
        Ok(ScopeBuilder::new(Target::Resource(Resource::parse(
            resource,
        )?)))
    }

    /// Wrap a driver created elsewhere, e.g. a custom or mock implementation.
    pub fn from_driver(driver: Box<dyn Oscilloscope>) -> Self {
        Self { inner: driver }
    }

    /// Unwrap the driver; the inverse of [`Self::from_driver`].
    pub fn into_driver(self) -> Box<dyn Oscilloscope> {
        self.inner
    }
}

impl Deref for Scope {
    type Target = dyn Oscilloscope;
    fn deref(&self) -> &Self::Target {
        self.inner.as_ref()
    }
}

impl DerefMut for Scope {
    fn deref_mut(&mut self) -> &mut Self::Target {
        self.inner.as_mut()
    }
}

/// Result of [`ScopeBuilder::probe`]: who answered and how.
#[derive(Debug, Clone)]
pub struct Probe {
    /// The `*IDN?` response.
    pub identity: Identity,
    /// `None` if the model matched no supported family.
    pub family: Option<Family>,
    /// The protocol that answered.
    pub protocol: Protocol,
    /// The resource that answered.
    pub resource: Resource,
}

enum Target {
    Host(String),
    Resource(Resource),
}

/// Connection options. Created by [`Scope::builder`].
///
/// Protocol choice, unless fixed by [`Self::protocol`] or a resource string:
/// try HiSLIP (`hislip0`, port 4880) first and fall back to VXI-11 (`inst0`)
/// if that fails. Scopes without HiSLIP refuse port 4880 at once, so the
/// fallback costs one TCP round trip. Tektronix scopes ship with HiSLIP
/// disabled and end up on VXI-11 until it is enabled.
pub struct ScopeBuilder {
    target: Target,
    protocol: Option<Protocol>,
    family: Option<Family>,
    timeout: Option<Duration>,
    analog_channels: Option<u8>,
    reset: bool,
}

impl ScopeBuilder {
    fn new(target: Target) -> Self {
        Self {
            target,
            protocol: None,
            family: None,
            timeout: None,
            analog_channels: None,
            reset: false,
        }
    }

    /// Use this protocol instead of negotiating. Ignored when the builder
    /// was made from a resource string.
    pub fn protocol(mut self, protocol: Protocol) -> Self {
        self.protocol = Some(protocol);
        self
    }

    /// Skip `*IDN?` detection and use this family's driver. For models that
    /// detection does not know but that speak a supported dialect.
    pub fn family(mut self, family: Family) -> Self {
        self.family = Some(family);
        self
    }

    /// I/O timeout per operation (default 10 s). Raise it for long records.
    pub fn timeout(mut self, timeout: Duration) -> Self {
        self.timeout = Some(timeout);
        self
    }

    /// Number of analog channels, when the model number does not tell.
    pub fn analog_channels(mut self, n: u8) -> Self {
        self.analog_channels = Some(n);
        self
    }

    /// Send `*RST` after connecting (default: `false`, keep the front-panel state).
    pub fn reset(mut self, reset: bool) -> Self {
        self.reset = reset;
        self
    }

    /// Connect, identify the instrument and close again. Needs no driver,
    /// so it works for every family; use it to check a setup.
    pub async fn probe(self) -> Result<Probe> {
        let (_conn, probe) = self.open().await?;
        Ok(probe)
    }

    /// Connect, identify the instrument, clear its status (`*CLS`) and
    /// create the driver for its family.
    pub async fn connect(self) -> Result<Scope> {
        let forced = self.family;
        let channels = self.analog_channels;
        let reset = self.reset;
        let (mut conn, probe) = self.open().await?;

        let family = match forced.or(probe.family) {
            Some(f) => f,
            None => return Err(Error::UnknownInstrument(probe.identity)),
        };
        conn.clear_status().await?;

        let info = ScopeInfo {
            analog_channels: channels.or_else(|| channels_from_model(&probe.identity.model)),
            identity: probe.identity,
            family,
            protocol: probe.protocol,
            resource: probe.resource,
        };
        let mut scope = Scope {
            inner: drivers::create(info, conn)?,
        };
        if reset {
            scope.reset().await?;
        }
        Ok(scope)
    }

    /// Open the transport and read `*IDN?`.
    async fn open(self) -> Result<(Connection, Probe)> {
        let (mut conn, resource) = match &self.target {
            Target::Resource(r) => (Connection::open(r).await?, r.clone()),
            Target::Host(host) => self.negotiate(host).await?,
        };
        if let Some(t) = self.timeout {
            conn.set_timeout(t);
        }
        let protocol = match conn {
            Connection::Vxi11(_) => Protocol::Vxi11,
            Connection::Hislip(_) => Protocol::Hislip,
        };
        let identity = conn.identify().await?;
        let family = Family::from_identity(&identity);
        Ok((
            conn,
            Probe {
                identity,
                family,
                protocol,
                resource,
            },
        ))
    }

    async fn negotiate(&self, host: &str) -> Result<(Connection, Resource)> {
        if let (Some(family), Some(protocol)) = (self.family, self.protocol)
            && !family.supports(protocol)
        {
            return Err(Error::ProtocolNotSupported {
                family,
                protocol,
                supported: family.protocols(),
            });
        }
        let try_hislip = match (self.protocol, self.family) {
            (Some(p), _) => p == Protocol::Hislip,
            (None, Some(f)) => f.supports(Protocol::Hislip),
            (None, None) => true,
        };

        if try_hislip {
            let r = Resource::hislip(host);
            match Connection::open(&r).await {
                Ok(conn) => return Ok((conn, r)),
                // Forced: report the HiSLIP failure as is.
                Err(e) if self.protocol.is_some() => return Err(e.into()),
                Err(_) => {} // not offered or disabled: fall back
            }
        }
        let r = Resource::vxi11(host);
        Ok((Connection::open(&r).await?, r))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[tokio::test]
    async fn rejects_protocol_the_family_lacks_before_connecting() {
        // 192.0.2.1 is TEST-NET-1: reaching the network would time out.
        let err = Scope::builder("192.0.2.1")
            .family(Family::Ds1000z)
            .protocol(Protocol::Hislip)
            .probe()
            .await
            .unwrap_err();
        assert!(matches!(err, Error::ProtocolNotSupported { .. }), "{err}");
    }

    #[test]
    fn rejects_socket_resource() {
        assert!(Scope::builder_for_resource("TCPIP::10.0.0.1::5025::SOCKET").is_err());
    }
}
