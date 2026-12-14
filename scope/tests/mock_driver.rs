//! Exercises the trait defaults and `Scope` through a driver that records
//! state in memory.

use std::time::Duration;

use async_trait::async_trait;
use lxi_scope::*;

struct Mock {
    info: ScopeInfo,
    state: RunState,
    polls_until_stop: u32,
    channel: ChannelConfig,
    scpi: NoScpi,
}

struct NoScpi;

#[async_trait]
impl ScpiTransport for NoScpi {
    async fn write(&mut self, _: &str) -> lxi_transport::Result<()> {
        Ok(())
    }
    async fn read_bytes(&mut self) -> lxi_transport::Result<Vec<u8>> {
        Ok(b"1\n".to_vec())
    }
    fn set_timeout(&mut self, _: Duration) {}
    fn timeout(&self) -> Duration {
        Duration::ZERO
    }
}

#[async_trait]
impl Oscilloscope for Mock {
    fn info(&self) -> &ScopeInfo {
        &self.info
    }
    fn scpi(&mut self) -> &mut dyn ScpiTransport {
        &mut self.scpi
    }
    async fn run(&mut self) -> Result<()> {
        self.state = RunState::Running;
        Ok(())
    }
    async fn stop(&mut self) -> Result<()> {
        self.state = RunState::Stopped;
        Ok(())
    }
    async fn single(&mut self) -> Result<()> {
        self.state = RunState::Running;
        self.polls_until_stop = 3;
        Ok(())
    }
    async fn run_state(&mut self) -> Result<RunState> {
        if self.polls_until_stop > 0 {
            self.polls_until_stop -= 1;
            if self.polls_until_stop == 0 {
                self.state = RunState::Stopped;
            }
        }
        Ok(self.state)
    }
    async fn configure_channel(&mut self, channel: u8, c: &ChannelConfig) -> Result<()> {
        self.info.check_channel(channel)?;
        if let Some(s) = c.scale {
            self.channel.scale = Some(s);
        }
        if let Some(o) = c.offset {
            self.channel.offset = Some(o);
        }
        Ok(())
    }
    async fn channel(&mut self, channel: u8) -> Result<ChannelConfig> {
        self.info.check_channel(channel)?;
        Ok(self.channel.clone())
    }
    async fn configure_timebase(&mut self, _: &TimebaseConfig) -> Result<()> {
        Ok(())
    }
    async fn timebase(&mut self) -> Result<TimebaseConfig> {
        Ok(TimebaseConfig::new().scale(1e-6).delay(0.0))
    }
    async fn set_trigger(&mut self, _: &Trigger) -> Result<()> {
        Ok(())
    }
    async fn trigger(&mut self) -> Result<Trigger> {
        Ok(Trigger::Edge(EdgeTrigger::new(
            TriggerSource::Channel(1),
            0.0,
            Slope::Rising,
        )))
    }
    async fn set_trigger_sweep(&mut self, _: TriggerSweep) -> Result<()> {
        Ok(())
    }
    async fn trigger_sweep(&mut self) -> Result<TriggerSweep> {
        Ok(TriggerSweep::Auto)
    }
    async fn read_waveform(&mut self, source: Source) -> Result<Waveform> {
        Ok(Waveform {
            source,
            t0: 0.0,
            dt: 1e-9,
            values: vec![0.0; 10],
        })
    }
}

fn scope() -> Scope {
    let identity = Identity::parse("RIGOL TECHNOLOGIES,DS1104Z,DS1ZA0000,00.04.04");
    let info = ScopeInfo {
        family: Family::from_identity(&identity).unwrap(),
        analog_channels: channels_from_model(&identity.model),
        identity,
        protocol: Protocol::Vxi11,
        resource: Resource::vxi11("192.0.2.1"),
    };
    Scope::from_driver(Box::new(Mock {
        info,
        state: RunState::Stopped,
        polls_until_stop: 0,
        channel: ChannelConfig::default(),
        scpi: NoScpi,
    }))
}

#[tokio::test(start_paused = true)]
async fn single_then_wait_polls_until_stopped() {
    let mut s = scope();
    s.single().await.unwrap();
    s.wait_for_acquisition(Duration::from_secs(1))
        .await
        .unwrap();
    assert_eq!(s.run_state().await.unwrap(), RunState::Stopped);
}

#[tokio::test(start_paused = true)]
async fn wait_times_out_while_running() {
    let mut s = scope();
    s.run().await.unwrap();
    let err = s
        .wait_for_acquisition(Duration::from_millis(100))
        .await
        .unwrap_err();
    assert!(matches!(err, Error::AcquisitionTimeout(_)), "{err}");
}

#[tokio::test]
async fn partial_channel_config_keeps_other_fields() {
    let mut s = scope();
    s.configure_channel(1, &ChannelConfig::new().scale(0.5).offset(1.0))
        .await
        .unwrap();
    s.configure_channel(1, &ChannelConfig::new().scale(0.2))
        .await
        .unwrap();
    let c = s.channel(1).await.unwrap();
    assert_eq!((c.scale, c.offset), (Some(0.2), Some(1.0)));
}

#[tokio::test]
async fn channel_numbers_are_checked() {
    let mut s = scope();
    assert!(matches!(s.channel(5).await, Err(Error::InvalidArgument(_))));
    assert!(matches!(s.channel(0).await, Err(Error::InvalidArgument(_))));
}

#[tokio::test]
async fn optional_features_report_unsupported() {
    let mut s = scope();
    let err = s.screenshot(ImageFormat::Png).await.unwrap_err();
    assert!(
        matches!(
            err,
            Error::Unsupported {
                family: Family::Ds1000z,
                ..
            }
        ),
        "{err}"
    );
}

#[tokio::test]
async fn default_reset_waits_for_opc() {
    let mut s = scope();
    s.reset().await.unwrap();
}
