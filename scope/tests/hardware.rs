//! Needs a real scope, so ignored by default:
//!
//! ```text
//! LXI_HOST=192.168.1.50 cargo test -p lxi-scope --test hardware -- --ignored --nocapture --test-threads=1
//! ```

fn host() -> String {
    std::env::var("LXI_HOST").expect("set LXI_HOST to the scope's address")
}

#[tokio::test]
#[ignore = "requires a real instrument"]
async fn probe_identifies_the_scope() {
    let p = lxi_scope::Scope::builder(&host())
        .probe()
        .await
        .expect("probe failed");
    println!("{} via {} -> {:?}", p.identity, p.protocol, p.family);
    assert!(p.family.is_some(), "model not recognised: {}", p.identity);
}

/// Full round trip on a scope with a driver (RTM3000 / RTB2000 / RTA4000).
/// Changes the scope's settings.
#[tokio::test]
#[ignore = "requires a real instrument"]
async fn driver_round_trip() {
    use lxi_scope::*;
    use std::time::Duration;

    let mut s = Scope::builder(&host())
        .reset(true)
        .connect()
        .await
        .expect("connect failed");
    println!("{} via {}", s.info().identity, s.info().protocol);

    s.configure_channel(
        1,
        &ChannelConfig::new().enabled(true).scale(0.5).offset(0.0),
    )
    .await
    .unwrap();
    let c = s.channel(1).await.unwrap();
    println!("CH1: {c:?}");
    assert_eq!(c.scale, Some(0.5));

    s.configure_timebase(&TimebaseConfig::new().scale(1e-6).delay(2e-6))
        .await
        .unwrap();
    let tb = s.timebase().await.unwrap();
    println!("timebase: {tb:?}");
    assert!((tb.delay.unwrap() - 2e-6).abs() < 1e-8);

    let edge = EdgeTrigger::new(TriggerSource::Channel(1), 0.1, Slope::Rising);
    s.set_trigger(&Trigger::Edge(edge)).await.unwrap();
    println!("trigger: {:?}", s.trigger().await.unwrap());
    s.set_trigger_sweep(TriggerSweep::Auto).await.unwrap();

    s.single().await.unwrap();
    s.wait_for_acquisition(Duration::from_secs(10))
        .await
        .unwrap();
    assert_eq!(s.run_state().await.unwrap(), RunState::Stopped);

    let wf = s.read_waveform(Source::Channel(1)).await.unwrap();
    println!("{} samples, t0 {} s, dt {} s", wf.len(), wf.t0, wf.dt);
    assert!(!wf.is_empty());

    let mean = s
        .measure(Source::Channel(1), Measurement::Mean)
        .await
        .unwrap();
    println!("mean: {mean} V");
    let png = s.screenshot(ImageFormat::Png).await.unwrap();
    assert!(png.starts_with(b"\x89PNG"), "not a PNG");
    s.scpi().check_errors().await.unwrap();
}

/// `single` + `wait_for_acquisition` must wait for a real trigger: with
/// Normal sweep and an unreachable level it times out, and a forced
/// trigger then completes it. Needs nothing connected to CH1.
#[tokio::test]
#[ignore = "requires a real instrument"]
async fn single_waits_for_trigger() {
    use lxi_scope::*;
    use std::time::Duration;

    let mut s = Scope::builder(&host())
        .reset(true)
        .connect()
        .await
        .expect("connect failed");
    s.configure_channel(1, &ChannelConfig::new().enabled(true).scale(0.1))
        .await
        .unwrap();
    s.configure_timebase(&TimebaseConfig::new().scale(1e-6))
        .await
        .unwrap();
    let edge = EdgeTrigger::new(TriggerSource::Channel(1), 0.4, Slope::Rising);
    s.set_trigger(&Trigger::Edge(edge)).await.unwrap();
    s.set_trigger_sweep(TriggerSweep::Normal).await.unwrap();

    s.single().await.unwrap();
    let err = s
        .wait_for_acquisition(Duration::from_millis(1500))
        .await
        .unwrap_err();
    assert!(matches!(err, Error::AcquisitionTimeout(_)), "{err}");
    assert_eq!(s.run_state().await.unwrap(), RunState::Running);

    s.force_trigger().await.unwrap();
    s.wait_for_acquisition(Duration::from_secs(5))
        .await
        .unwrap();
    assert_eq!(s.run_state().await.unwrap(), RunState::Stopped);
    s.scpi().check_errors().await.unwrap();
}
