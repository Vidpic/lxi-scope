//! Optional features on a real scope. Every test resets the scope, skips
//! what [`Oscilloscope::supports`] does not list, and checks the error
//! queue after each step. Needs nothing connected.
//!
//! ```text
//! LXI_HOST=192.168.1.50 cargo test -p lxi-scope --test hardware_features -- --ignored --nocapture --test-threads=1
//! ```

use std::time::Duration;

use lxi_scope::*;

fn host() -> String {
    std::env::var("LXI_HOST").expect("set LXI_HOST to the scope's address")
}

/// Connect with `*RST`; `None` (test skipped) if `feature` is missing.
async fn scope_with(feature: Feature) -> Option<Scope> {
    let s = Scope::builder(&host())
        .reset(true)
        .connect()
        .await
        .expect("connect failed");
    if s.supports(feature) {
        Some(s)
    } else {
        println!("skipped: {} has no {feature}", s.info().family);
        None
    }
}

async fn no_errors(s: &mut Scope, step: &str) {
    if let Err(e) = s.scpi().check_errors().await {
        panic!("{step}: {e}");
    }
}

fn close(a: f64, b: f64) -> bool {
    (a - b).abs() <= 1e-9 + 1e-3 * b.abs()
}

/// Set `t`, read it back, compare.
async fn round_trip(s: &mut Scope, t: Trigger) {
    s.set_trigger(&t)
        .await
        .unwrap_or_else(|e| panic!("set {t:?}: {e}"));
    no_errors(s, &format!("set {t:?}")).await;
    let back = s
        .trigger()
        .await
        .unwrap_or_else(|e| panic!("read back {t:?}: {e}"));
    println!("set  {t:?}\nread {back:?}");
    assert_eq!(format!("{:?}", t.source()), format!("{:?}", back.source()));
    assert_eq!(
        std::mem::discriminant(&t),
        std::mem::discriminant(&back),
        "trigger type"
    );
}

#[tokio::test]
#[ignore = "requires a real instrument"]
async fn trigger_types() {
    let ch1 = TriggerSource::Channel(1);
    let mut s = Scope::builder(&host()).reset(true).connect().await.unwrap();
    let f = s.features();
    if f.contains(Feature::PulseWidthTrigger) {
        for width in [
            TimeCondition::LessThan(1e-6),
            TimeCondition::GreaterThan(2e-6),
            TimeCondition::Within {
                min: 1e-6,
                max: 3e-6,
            },
            TimeCondition::Outside {
                min: 1e-6,
                max: 3e-6,
            },
        ] {
            round_trip(
                &mut s,
                Trigger::PulseWidth(PulseWidthTrigger::new(ch1, 0.1, Polarity::Positive, width)),
            )
            .await;
            let Trigger::PulseWidth(back) = s.trigger().await.unwrap() else {
                unreachable!()
            };
            assert_eq!(
                std::mem::discriminant(&back.width),
                std::mem::discriminant(&width)
            );
        }
    }
    if f.contains(Feature::RuntTrigger) {
        round_trip(
            &mut s,
            Trigger::Runt(RuntTrigger::new(ch1, 0.1, 0.5, Polarity::Negative)),
        )
        .await;
        let w = TimeCondition::Within {
            min: 1e-6,
            max: 3e-6,
        };
        round_trip(
            &mut s,
            Trigger::Runt(RuntTrigger::new(ch1, 0.1, 0.5, Polarity::Positive).width(w)),
        )
        .await;
    }
    if f.contains(Feature::TimeoutTrigger) {
        let t = TimeoutTrigger::new(ch1, 0.2, LevelState::High, 5e-6);
        round_trip(&mut s, Trigger::Timeout(t)).await;
        let Trigger::Timeout(back) = s.trigger().await.unwrap() else {
            unreachable!()
        };
        assert!(
            close(back.time, 5e-6) && back.state == LevelState::High,
            "{back:?}"
        );
    }
    if f.contains(Feature::WindowTrigger) {
        round_trip(
            &mut s,
            Trigger::Window(WindowTrigger::new(ch1, -0.1, 0.3, WindowCondition::Exit)),
        )
        .await;
    }
    if f.contains(Feature::SlewRateTrigger) {
        let t = SlewRateTrigger::new(ch1, 0.1, 0.4, Slope::Rising, TimeCondition::LessThan(50e-9));
        round_trip(&mut s, Trigger::SlewRate(t)).await;
    }
    if f.contains(Feature::TriggerHoldoff) {
        s.set_trigger(&Trigger::Edge(EdgeTrigger::new(ch1, 0.1, Slope::Rising)))
            .await
            .unwrap();
        s.set_trigger_holdoff(Some(1e-3)).await.unwrap();
        no_errors(&mut s, "holdoff").await;
        let h = s.trigger_holdoff().await.unwrap();
        println!("holdoff 1 ms -> {h:?}");
        assert!(h.is_some_and(|h| close(h, 1e-3)), "{h:?}");
        s.set_trigger_holdoff(None).await.unwrap();
        assert_eq!(s.trigger_holdoff().await.unwrap(), None);
    }
    if f.contains(Feature::DigitalChannels) {
        let d = TriggerSource::Digital(0);
        match s
            .set_trigger(&Trigger::Edge(EdgeTrigger::new(d, 1.0, Slope::Rising)))
            .await
        {
            Ok(()) => {
                no_errors(&mut s, "digital edge").await;
                println!("digital edge -> {:?}", s.trigger().await.unwrap());
            }
            Err(e) => println!("digital edge trigger failed (MSO option?): {e}"),
        }
    }
    no_errors(&mut s, "end").await;
}

#[tokio::test]
#[ignore = "requires a real instrument"]
async fn math_and_fft() {
    let Some(mut s) = scope_with(Feature::Math).await else {
        return;
    };
    s.configure_channel(1, &ChannelConfig::new().enabled(true).scale(0.5))
        .await
        .unwrap();
    s.configure_channel(2, &ChannelConfig::new().enabled(true).scale(0.5))
        .await
        .unwrap();
    s.configure_timebase(&TimebaseConfig::new().scale(1e-3))
        .await
        .unwrap();
    let (c1, c2) = (Source::Channel(1), Source::Channel(2));
    for f in [
        MathFunction::Add(c1, c2),
        MathFunction::Subtract(c1, c2),
        MathFunction::Multiply(c1, c2),
        MathFunction::Divide(c1, c2),
    ] {
        s.set_math(1, Some(&f))
            .await
            .unwrap_or_else(|e| panic!("{f:?}: {e}"));
        no_errors(&mut s, &format!("{f:?}")).await;
        let back = s.math(1).await.unwrap();
        println!("set {f:?} -> {back:?}");
        assert_eq!(back, Some(f));
    }
    s.set_math(1, Some(&MathFunction::Subtract(c1, c2)))
        .await
        .unwrap();
    s.single().await.unwrap();
    s.force_trigger().await.unwrap();
    s.wait_for_acquisition(Duration::from_secs(10))
        .await
        .unwrap();
    let wf = s.read_waveform(Source::Math(1)).await.unwrap();
    println!("math 1: {} samples, dt {}", wf.len(), wf.dt);
    assert!(!wf.is_empty());
    s.set_math(1, None).await.unwrap();
    assert_eq!(s.math(1).await.unwrap(), None);
    no_errors(&mut s, "math off").await;

    if !s.supports(Feature::Fft) {
        return;
    }
    s.run().await.unwrap();
    let fft = FftConfig::new(c1)
        .window(FftWindow::Hann)
        .unit(SpectrumUnit::Dbv)
        .center(1e6)
        .span(500e3);
    s.set_math(1, Some(&MathFunction::Fft(fft))).await.unwrap();
    no_errors(&mut s, "fft").await;
    let back = s.math(1).await.unwrap();
    println!("fft set {fft:?}\n    read {back:?}");
    let Some(MathFunction::Fft(b)) = back else {
        panic!("not an FFT: {back:?}")
    };
    assert_eq!(
        (b.source, b.window, b.unit),
        (c1, Some(FftWindow::Hann), Some(SpectrumUnit::Dbv))
    );
    tokio::time::sleep(Duration::from_millis(1500)).await;
    s.stop().await.unwrap();
    let sp = s.read_spectrum(1).await.unwrap();
    let max = sp.values.iter().cloned().fold(f64::NEG_INFINITY, f64::max);
    println!(
        "spectrum: {} bins, f0 {} Hz, df {} Hz, {:?}, max {max}",
        sp.len(),
        sp.f0,
        sp.df,
        sp.unit
    );
    assert!(sp.len() > 10 && sp.df > 0.0 && sp.f0 >= -1.0);
    assert!(sp.frequency(sp.len() - 1) <= 2e6, "span not applied");
    no_errors(&mut s, "spectrum").await;
}

#[tokio::test]
#[ignore = "requires a real instrument"]
async fn digital_channels() {
    let Some(mut s) = scope_with(Feature::DigitalChannels).await else {
        return;
    };
    let opt = s.scpi().query("*OPT?").await.unwrap_or_default();
    println!("*OPT? {opt}");
    match s
        .configure_digital(0, &DigitalConfig::new().enabled(true).threshold(1.4))
        .await
    {
        Ok(()) => {}
        Err(e) => {
            println!("configure_digital failed (MSO option missing?): {e}");
            return;
        }
    }
    no_errors(&mut s, "configure_digital").await;
    let d = s.digital(0).await.unwrap();
    println!("D0: {d:?}");
    assert_eq!(d.enabled, Some(true));
    assert!(d.threshold.is_some_and(|t| close(t, 1.4)), "{d:?}");
    s.single().await.unwrap();
    s.force_trigger().await.unwrap();
    s.wait_for_acquisition(Duration::from_secs(10))
        .await
        .unwrap();
    let wf = s.read_waveform(Source::Digital(0)).await.unwrap();
    println!("D0: {} samples, dt {}", wf.len(), wf.dt);
    assert!(!wf.is_empty() && wf.values.iter().all(|v| *v == 0.0 || *v == 1.0));
    no_errors(&mut s, "digital read").await;
}

#[tokio::test]
#[ignore = "requires a real instrument"]
async fn segmented_memory() {
    let Some(mut s) = scope_with(Feature::Segmented).await else {
        return;
    };
    s.configure_channel(1, &ChannelConfig::new().enabled(true))
        .await
        .unwrap();
    s.configure_timebase(&TimebaseConfig::new().scale(1e-6))
        .await
        .unwrap();
    s.set_trigger_sweep(TriggerSweep::Auto).await.unwrap();
    if let Err(e) = s.configure_segments(Some(5)).await {
        println!("configure_segments failed (option missing?): {e}");
        return;
    }
    no_errors(&mut s, "segments on").await;
    println!("segments: {:?}", s.segments().await.unwrap());
    assert_eq!(s.segments().await.unwrap(), Some(5));
    s.single().await.unwrap();
    s.wait_for_acquisition(Duration::from_secs(20))
        .await
        .unwrap();
    for i in [1, 3, 5] {
        let wf = s
            .read_segment(Source::Channel(1), i)
            .await
            .unwrap_or_else(|e| panic!("segment {i}: {e}"));
        println!("segment {i}: {} samples, t0 {}", wf.len(), wf.t0);
        assert!(!wf.is_empty());
    }
    no_errors(&mut s, "segments read").await;
    s.configure_segments(None).await.unwrap();
    assert_eq!(s.segments().await.unwrap(), None);
}

#[tokio::test]
#[ignore = "requires a real instrument"]
async fn setups() {
    let mut s = Scope::builder(&host()).reset(true).connect().await.unwrap();
    let marker = 2e-3;
    if s.supports(Feature::SetupSlots) {
        s.configure_timebase(&TimebaseConfig::new().scale(marker))
            .await
            .unwrap();
        s.save_setup(1).await.unwrap();
        no_errors(&mut s, "save_setup").await;
        s.configure_timebase(&TimebaseConfig::new().scale(1e-6))
            .await
            .unwrap();
        s.recall_setup(1).await.unwrap();
        no_errors(&mut s, "recall_setup").await;
        let tb = s.timebase().await.unwrap();
        println!("after recall: {tb:?}");
        assert_eq!(tb.scale, Some(marker));
    }
    if s.supports(Feature::SetupTransfer) {
        s.configure_timebase(&TimebaseConfig::new().scale(marker))
            .await
            .unwrap();
        let setup = s.setup().await.unwrap();
        println!(
            "setup: {} bytes, starts {:?}",
            setup.len(),
            String::from_utf8_lossy(&setup[..setup.len().min(24)])
        );
        s.configure_timebase(&TimebaseConfig::new().scale(1e-6))
            .await
            .unwrap();
        s.restore_setup(&setup).await.unwrap();
        no_errors(&mut s, "restore_setup").await;
        let tb = s.timebase().await.unwrap();
        println!("after restore: {tb:?}");
        assert_eq!(tb.scale, Some(marker));
    }
}

#[tokio::test]
#[ignore = "requires a real instrument"]
async fn references() {
    let Some(mut s) = scope_with(Feature::References).await else {
        return;
    };
    s.configure_channel(1, &ChannelConfig::new().enabled(true))
        .await
        .unwrap();
    s.single().await.unwrap();
    s.force_trigger().await.unwrap();
    s.wait_for_acquisition(Duration::from_secs(10))
        .await
        .unwrap();
    no_errors(&mut s, "wait").await;
    let ch = s.read_waveform(Source::Channel(1)).await.unwrap();
    no_errors(&mut s, "read CH1").await;
    s.save_reference(Source::Channel(1), 1).await.unwrap();
    s.show_reference(1, true).await.unwrap();
    no_errors(&mut s, "save/show reference").await;
    let r = s.read_waveform(Source::Reference(1)).await.unwrap();
    println!("CH1 {} samples, REF1 {} samples", ch.len(), r.len());
    assert!(!r.is_empty());
    s.show_reference(1, false).await.unwrap();
    no_errors(&mut s, "hide reference").await;
}
