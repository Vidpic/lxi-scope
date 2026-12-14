//! Checks against a real signal: the scope's own probe-compensation square
//! wave. Connect CH1 to the [Probe Comp.] pin. The tests set the probe
//! factor from `LXI_PROBE` (default 10 for a 10:1 probe; 1 for a 1:1 probe
//! or a plain BNC lead). Compensate a 10:1 probe on that pin first, or the
//! edges overshoot or round off. `math_on_real_data` also wants CH2 on the
//! same pin and skips without it. Every test resets the scope.
//!
//! The manual gives neither the frequency nor the amplitude of that pin, so
//! each test measures the signal from the raw samples first ([`learn`]) and
//! checks the scope against that, not against fixed numbers.
//!
//! ```text
//! LXI_HOST=192.168.1.50 LXI_PROBE=10 cargo test -p lxi-scope --test hardware_signal -- --ignored --nocapture --test-threads=1
//! ```

use std::time::{Duration, Instant};

use lxi_scope::*;

const CH1: TriggerSource = TriggerSource::Channel(1);

fn host() -> String {
    std::env::var("LXI_HOST").expect("set LXI_HOST to the scope's address")
}

/// Probe attenuation from `LXI_PROBE`, default 10.
fn probe() -> f64 {
    std::env::var("LXI_PROBE").map_or(10.0, |p| {
        p.parse().expect("LXI_PROBE must be a number, e.g. 10 or 1")
    })
}

async fn no_errors(s: &mut Scope, step: &str) {
    if let Err(e) = s.scpi().check_errors().await {
        panic!("{step}: {e}");
    }
}

/// `a` within `rel` of `b`.
fn near(a: f64, b: f64, rel: f64) -> bool {
    (a - b).abs() <= rel * b.abs()
}

/// The square wave as the raw samples show it.
#[derive(Debug, Clone, Copy)]
struct Signal {
    /// Median of the samples below mid-level, in V.
    base: f64,
    /// Median of the samples above mid-level, in V.
    top: f64,
    /// From rising mid-level crossings, in s.
    period: f64,
    /// Mean high time, in s.
    high_time: f64,
}

impl Signal {
    fn mid(&self) -> f64 {
        (self.base + self.top) / 2.0
    }
    fn amplitude(&self) -> f64 {
        self.top - self.base
    }
}

fn median(mut v: Vec<f64>) -> f64 {
    v.sort_by(f64::total_cmp);
    v[v.len() / 2]
}

/// Levels, period and high time of a square wave from its samples. `None`
/// without a full period (two rising mid-level crossings). At 200 µs/div a
/// 1 kHz wave gives 2 or 3, depending on where an untriggered capture
/// starts.
fn analyse(w: &Waveform) -> Option<Signal> {
    let lo = w.values.iter().cloned().fold(f64::INFINITY, f64::min);
    let hi = w.values.iter().cloned().fold(f64::NEG_INFINITY, f64::max);
    let mid = (lo + hi) / 2.0;
    let base = median(w.values.iter().cloned().filter(|v| *v < mid).collect());
    let top = median(w.values.iter().cloned().filter(|v| *v >= mid).collect());
    let mid = (base + top) / 2.0;
    let (mut rises, mut falls) = (Vec::new(), Vec::new());
    for i in 1..w.len() {
        let (a, b) = (w.values[i - 1], w.values[i]);
        if a < mid && b >= mid {
            rises.push(w.time(i));
        } else if a >= mid && b < mid {
            falls.push(w.time(i));
        }
    }
    if rises.len() < 2 || !falls.iter().any(|f| *f > rises[0]) {
        return None;
    }
    let period = (rises[rises.len() - 1] - rises[0]) / (rises.len() - 1) as f64;
    let highs: Vec<f64> = rises
        .iter()
        .filter_map(|r| falls.iter().find(|f| *f > r).map(|f| f - r))
        .collect();
    let high_time = highs.iter().sum::<f64>() / highs.len() as f64;
    Some(Signal {
        base,
        top,
        period,
        high_time,
    })
}

/// Reset, CH1 DC with the probe factor from [`probe`], 0.5 V/div with 1 V
/// offset (−1.5 … 3.5 V on a 10-division screen), 200 µs/div, trigger in
/// the middle, Normal sweep.
async fn setup() -> Scope {
    let mut s = Scope::builder(&host())
        .reset(true)
        .connect()
        .await
        .expect("connect failed");
    let ch = ChannelConfig::new()
        .enabled(true)
        .coupling(Coupling::Dc)
        .probe_attenuation(probe())
        .scale(0.5)
        .offset(1.0);
    s.configure_channel(1, &ch).await.unwrap();
    s.configure_timebase(&TimebaseConfig::new().scale(200e-6).delay(0.0))
        .await
        .unwrap();
    s.configure_acquisition(&AcquisitionConfig::new().record_length(10_000))
        .await
        .unwrap();
    s.set_trigger_sweep(TriggerSweep::Normal).await.unwrap();
    no_errors(&mut s, "setup").await;
    s
}

/// Single acquisition without a forced trigger. `None` if nothing
/// triggered within `timeout`; the scope is stopped then.
async fn capture(s: &mut Scope, timeout: Duration) -> Option<()> {
    s.single().await.unwrap();
    match s.wait_armed(Duration::from_secs(5)).await {
        Ok(()) => {}
        Err(Error::Unsupported { .. }) => tokio::time::sleep(Duration::from_millis(300)).await,
        Err(e) => panic!("wait_armed: {e}"),
    }
    match s.wait_for_acquisition(timeout).await {
        Ok(()) => Some(()),
        Err(Error::AcquisitionTimeout(_)) => {
            s.stop().await.unwrap();
            None
        }
        Err(e) => panic!("wait_for_acquisition: {e}"),
    }
}

/// Does `t` fire on the signal within a second?
async fn fires(s: &mut Scope, t: Trigger) -> bool {
    s.set_trigger(&t)
        .await
        .unwrap_or_else(|e| panic!("set {t:?}: {e}"));
    no_errors(s, &format!("set {t:?}")).await;
    let fired = capture(s, Duration::from_secs(1)).await.is_some();
    println!("{t:?}: {}", if fired { "fired" } else { "no trigger" });
    fired
}

/// Trigger on a rising edge at a level found from a free-running capture,
/// then analyse the triggered capture. Panics if CH1 shows no square wave.
async fn learn(s: &mut Scope) -> Signal {
    s.set_trigger_sweep(TriggerSweep::Auto).await.unwrap();
    s.single().await.unwrap();
    s.wait_for_acquisition(Duration::from_secs(5))
        .await
        .unwrap();
    let w = s.read_waveform(Source::Channel(1)).await.unwrap();
    let rough = analyse(&w).unwrap_or_else(|| {
        panic!(
            "no square wave on CH1: is it on the probe-comp pin? ({} samples)",
            w.len()
        )
    });
    assert!(
        rough.amplitude() > 0.2,
        "CH1 amplitude {:.3} V: is it on the probe-comp pin? LXI_PROBE = {} right?",
        rough.amplitude(),
        probe()
    );
    assert!(
        rough.top < 3.3 && rough.base > -1.3,
        "{rough:?} is near the screen edge: the tests assume less than 3 V. \
         LXI_PROBE = {} right for the probe on CH1?",
        probe()
    );
    s.set_trigger_sweep(TriggerSweep::Normal).await.unwrap();
    s.set_trigger(&Trigger::Edge(EdgeTrigger::new(
        CH1,
        rough.mid(),
        Slope::Rising,
    )))
    .await
    .unwrap();
    capture(s, Duration::from_secs(2))
        .await
        .expect("no trigger at mid-level");
    let w = s.read_waveform(Source::Channel(1)).await.unwrap();
    let sig = analyse(&w).unwrap();
    println!(
        "probe comp: {:.3} … {:.3} V, {:.2} Hz, high {:.1} % of the period",
        sig.base,
        sig.top,
        1.0 / sig.period,
        100.0 * sig.high_time / sig.period
    );
    sig
}

/// Mean of the samples in `[t - win, t + win]`.
fn mean_around(w: &Waveform, t: f64, win: f64) -> f64 {
    let v: Vec<f64> = (0..w.len())
        .filter(|i| (w.time(*i) - t).abs() <= win)
        .map(|i| w.values[i])
        .collect();
    assert!(!v.is_empty(), "no samples near t = {t}");
    v.iter().sum::<f64>() / v.len() as f64
}

/// 1. The edge trigger fires on the right edge at mid-level and not above
/// the signal.
#[tokio::test]
#[ignore = "requires a real instrument and CH1 on the probe-comp pin"]
async fn edge_trigger_fires() {
    let mut s = setup().await;
    let sig = learn(&mut s).await;
    let q = sig.period / 8.0;
    for slope in [Slope::Rising, Slope::Falling] {
        let t = Trigger::Edge(EdgeTrigger::new(CH1, sig.mid(), slope));
        assert!(fires(&mut s, t).await, "{slope:?} edge at mid-level");
        let w = s.read_waveform(Source::Channel(1)).await.unwrap();
        assert!(
            w.t0 < 0.0 && w.time(w.len() - 1) > 0.0,
            "trigger not in the record: t0 {}, end {}",
            w.t0,
            w.time(w.len() - 1)
        );
        let (before, after) = (mean_around(&w, -q, q / 4.0), mean_around(&w, q, q / 4.0));
        println!("  {slope:?}: {before:.3} V before, {after:.3} V after the trigger");
        match slope {
            Slope::Rising => assert!(before < sig.mid() && after > sig.mid()),
            _ => assert!(before > sig.mid() && after < sig.mid()),
        }
    }
    let above = sig.top + sig.amplitude() / 2.0;
    let t = Trigger::Edge(EdgeTrigger::new(CH1, above, Slope::Rising));
    assert!(
        !fires(&mut s, t).await,
        "fired at {above} V, above the signal"
    );
    no_errors(&mut s, "end").await;
}

/// 2. `wait_armed` returns, and the signal then triggers without help.
#[tokio::test]
#[ignore = "requires a real instrument and CH1 on the probe-comp pin"]
async fn wait_armed_then_trigger() {
    let mut s = setup().await;
    let sig = learn(&mut s).await;
    s.set_trigger(&Trigger::Edge(EdgeTrigger::new(
        CH1,
        sig.mid(),
        Slope::Rising,
    )))
    .await
    .unwrap();
    for _ in 0..5 {
        let start = Instant::now();
        s.single().await.unwrap();
        match s.wait_armed(Duration::from_secs(5)).await {
            Ok(()) => {}
            Err(Error::Unsupported { .. }) => {
                println!("skipped: wait_armed unsupported on {}", s.info().family);
                return;
            }
            Err(e) => panic!("wait_armed: {e}"),
        }
        let armed = start.elapsed();
        s.wait_for_acquisition(Duration::from_secs(1))
            .await
            .expect("armed but no trigger");
        println!("armed after {armed:?}, done after {:?}", start.elapsed());
        assert_eq!(s.run_state().await.unwrap(), RunState::Stopped);
    }
    no_errors(&mut s, "end").await;
}

/// 3. Volts and time come out right: the levels stay put when scale and
/// offset change, the scope's own levels agree with the samples, and the
/// record covers the 12 divisions around the trigger.
#[tokio::test]
#[ignore = "requires a real instrument and CH1 on the probe-comp pin"]
async fn waveform_scaling() {
    let mut s = setup().await;
    let sig = learn(&mut s).await;
    let tol = 0.03 * sig.amplitude();

    for m in [Measurement::Top, Measurement::Base, Measurement::Amplitude] {
        let v = s.measure(Source::Channel(1), m).await.unwrap();
        let want = match m {
            Measurement::Top => sig.top,
            Measurement::Base => sig.base,
            _ => sig.amplitude(),
        };
        println!("{m:?}: scope {v:.4} V, samples {want:.4} V");
        assert!((v - want).abs() <= tol, "{m:?}: {v} vs {want}");
    }

    // Fill four divisions instead of ~1 V/div steps around 1 V.
    let ch = ChannelConfig::new()
        .scale(sig.amplitude() / 4.0)
        .offset(sig.mid());
    s.configure_channel(1, &ch).await.unwrap();
    capture(&mut s, Duration::from_secs(2))
        .await
        .expect("no trigger after rescaling");
    let w = s.read_waveform(Source::Channel(1)).await.unwrap();
    let again = analyse(&w).unwrap();
    println!(
        "at {:.3} V/div, {:.3} V offset: {:.4} … {:.4} V",
        sig.amplitude() / 4.0,
        sig.mid(),
        again.base,
        again.top
    );
    assert!((again.top - sig.top).abs() <= tol, "top moved: {again:?}");
    assert!(
        (again.base - sig.base).abs() <= tol,
        "base moved: {again:?}"
    );

    let tb = s.timebase().await.unwrap();
    let span = w.dt * w.len() as f64;
    let screen = 12.0 * tb.scale.unwrap();
    println!(
        "{} samples × {} s = {span} s, screen {screen} s, t0 {}",
        w.len(),
        w.dt,
        w.t0
    );
    assert!(span >= 0.95 * screen, "record shorter than the screen");
    assert!(
        w.t0 <= -0.45 * screen && w.time(w.len() - 1) >= 0.45 * screen,
        "trigger not in the middle: t0 {}",
        w.t0
    );
    no_errors(&mut s, "end").await;
}

/// 4. Time measurements agree with the period found in the samples.
#[tokio::test]
#[ignore = "requires a real instrument and CH1 on the probe-comp pin"]
async fn measurements() {
    let mut s = setup().await;
    let sig = learn(&mut s).await;
    let ch1 = Source::Channel(1);
    let f = s.measure(ch1, Measurement::Frequency).await.unwrap();
    let p = s.measure(ch1, Measurement::Period).await.unwrap();
    let pw = s.measure(ch1, Measurement::PositiveWidth).await.unwrap();
    let nw = s.measure(ch1, Measurement::NegativeWidth).await.unwrap();
    let duty = s
        .measure(ch1, Measurement::PositiveDutyCycle)
        .await
        .unwrap();
    println!(
        "frequency {f} Hz, period {p} s, +width {pw} s, -width {nw} s, duty {duty}\n\
         samples: period {} s, high {} s",
        sig.period, sig.high_time
    );
    assert!(near(f, 1.0 / sig.period, 0.01), "frequency {f}");
    assert!(near(p, sig.period, 0.01), "period {p}");
    assert!(near(pw, sig.high_time, 0.05), "positive width {pw}");
    assert!(near(pw + nw, sig.period, 0.02), "widths {pw} + {nw}");
    // Percent or a ratio, depending on the instrument.
    let ratio = if duty > 1.0 { duty / 100.0 } else { duty };
    assert!(
        near(ratio, sig.high_time / sig.period, 0.05),
        "duty cycle {duty}"
    );
    no_errors(&mut s, "end").await;
}

/// 5. Pulse-width and timeout triggers fire on one side of the high time
/// and not on the other.
#[tokio::test]
#[ignore = "requires a real instrument and CH1 on the probe-comp pin"]
async fn width_triggers_fire() {
    let mut s = setup().await;
    let sig = learn(&mut s).await;
    let (mid, w) = (sig.mid(), sig.high_time);
    let f = s.features();
    if f.contains(Feature::PulseWidthTrigger) {
        let pulse =
            |c| Trigger::PulseWidth(PulseWidthTrigger::new(CH1, mid, Polarity::Positive, c));
        use TimeCondition::*;
        assert!(fires(&mut s, pulse(GreaterThan(0.8 * w))).await);
        assert!(!fires(&mut s, pulse(GreaterThan(1.2 * w))).await);
        assert!(fires(&mut s, pulse(LessThan(1.2 * w))).await);
        assert!(!fires(&mut s, pulse(LessThan(0.8 * w))).await);
        assert!(
            fires(
                &mut s,
                pulse(Within {
                    min: 0.8 * w,
                    max: 1.2 * w
                })
            )
            .await
        );
        assert!(
            !fires(
                &mut s,
                pulse(Within {
                    min: 1.2 * w,
                    max: 1.5 * w
                })
            )
            .await
        );
    } else {
        println!("skipped pulse width: {} has none", s.info().family);
    }
    if f.contains(Feature::TimeoutTrigger) {
        let timeout = |t| Trigger::Timeout(TimeoutTrigger::new(CH1, mid, LevelState::High, t));
        assert!(fires(&mut s, timeout(0.5 * w)).await);
        assert!(!fires(&mut s, timeout(1.5 * w)).await);
    } else {
        println!("skipped timeout: {} has none", s.info().family);
    }
    no_errors(&mut s, "end").await;
}

/// 6. The FFT peaks at the fundamental, and the third harmonic stands well
/// above the second (a square wave has no even harmonics).
#[tokio::test]
#[ignore = "requires a real instrument and CH1 on the probe-comp pin"]
async fn fft_peak() {
    let mut s = setup().await;
    if !s.supports(Feature::Fft) {
        println!("skipped: {} has no FFT", s.info().family);
        return;
    }
    let sig = learn(&mut s).await;
    let f1 = 1.0 / sig.period;
    // The RTM3000 sets its own timebase for the FFT from the span (0.46 s/div
    // for 10 kHz, so ~5.5 s per acquisition): take one single acquisition.
    let fft = FftConfig::new(Source::Channel(1))
        .window(FftWindow::Hann)
        .unit(SpectrumUnit::Dbv)
        .center(5.0 * f1)
        .span(10.0 * f1);
    s.set_math(1, Some(&MathFunction::Fft(fft))).await.unwrap();
    no_errors(&mut s, "fft").await;
    println!("fft: {:?}", s.math(1).await.unwrap());
    s.set_trigger_sweep(TriggerSweep::Auto).await.unwrap();
    s.single().await.unwrap();
    s.wait_for_acquisition(Duration::from_secs(30))
        .await
        .expect("FFT acquisition did not finish");
    let sp = s.read_spectrum(1).await.unwrap();
    println!(
        "spectrum: {} bins, f0 {} Hz, df {} Hz",
        sp.len(),
        sp.f0,
        sp.df
    );
    assert!(
        sp.df < f1 / 5.0,
        "bins too coarse: {} Hz for {f1} Hz",
        sp.df
    );

    // Highest bin within ±25 % of `f`.
    let peak = |f: f64| {
        (0..sp.len())
            .filter(|i| (sp.frequency(*i) - f).abs() <= 0.25 * f1)
            .map(|i| (sp.frequency(i), sp.values[i]))
            .max_by(|a, b| a.1.total_cmp(&b.1))
            .unwrap_or_else(|| panic!("no bins near {f} Hz"))
    };
    let (p1, p2, p3) = (peak(f1), peak(2.0 * f1), peak(3.0 * f1));
    println!("peaks: {p1:?} {p2:?} {p3:?} (Hz, dBV)");
    let above_dc = (0..sp.len())
        .filter(|i| sp.frequency(*i) > f1 / 2.0)
        .map(|i| (sp.frequency(i), sp.values[i]))
        .max_by(|a, b| a.1.total_cmp(&b.1))
        .unwrap();
    assert!(
        (above_dc.0 - f1).abs() <= 2.0 * sp.df + 0.01 * f1,
        "largest peak at {} Hz, expected {f1} Hz",
        above_dc.0
    );
    assert!(p3.1 > p2.1 + 6.0, "3rd harmonic {p3:?} vs 2nd {p2:?}");
    // 3rd harmonic of a square wave: 1/3 of the fundamental, −9.5 dB.
    assert!((p1.1 - p3.1 - 9.5).abs() < 3.0, "1st {p1:?} vs 3rd {p3:?}");
    s.set_math(1, None).await.unwrap();
    no_errors(&mut s, "end").await;
}

/// 7. Math on two channels fed with the same signal: CH1 − CH2 is flat at
/// 0 V. ADD is only printed: the math channel's own scale may clip the sum.
/// Skips if CH2 carries no signal.
#[tokio::test]
#[ignore = "requires a real instrument and CH1 + CH2 on the probe-comp pin"]
async fn math_on_real_data() {
    let mut s = setup().await;
    if !s.supports(Feature::Math) {
        println!("skipped: {} has no math", s.info().family);
        return;
    }
    let sig = learn(&mut s).await;
    let ch = ChannelConfig::new()
        .enabled(true)
        .coupling(Coupling::Dc)
        .probe_attenuation(probe())
        .scale(0.5)
        .offset(1.0);
    s.configure_channel(2, &ch).await.unwrap();
    let (c1, c2) = (Source::Channel(1), Source::Channel(2));
    s.set_math(1, Some(&MathFunction::Subtract(c1, c2)))
        .await
        .unwrap();
    capture(&mut s, Duration::from_secs(2))
        .await
        .expect("no trigger");
    let w2 = s.read_waveform(c2).await.unwrap();
    let Some(sig2) = analyse(&w2).filter(|g| g.amplitude() > 0.5 * sig.amplitude()) else {
        println!("skipped: no signal on CH2");
        return;
    };
    println!("CH2: {sig2:?}");
    let d = s.read_waveform(Source::Math(1)).await.unwrap();
    let worst = median(d.values.iter().map(|v| v.abs()).collect());
    println!(
        "CH1 − CH2: {} samples, median |value| {worst:.4} V",
        d.len()
    );
    assert!(
        worst < 0.05 * sig.amplitude(),
        "CH1 − CH2 not flat: median |value| {worst} V"
    );

    s.set_math(1, Some(&MathFunction::Add(c1, c2)))
        .await
        .unwrap();
    capture(&mut s, Duration::from_secs(2))
        .await
        .expect("no trigger");
    let sum = s.read_waveform(Source::Math(1)).await.unwrap();
    match analyse(&sum) {
        Some(g) => println!(
            "CH1 + CH2: {:.3} … {:.3} V (expected about {:.3} … {:.3})",
            g.base,
            g.top,
            sig.base + sig2.base,
            sig.top + sig2.top
        ),
        None => println!("CH1 + CH2: no square wave in {} samples", sum.len()),
    }
    s.set_math(1, None).await.unwrap();
    no_errors(&mut s, "end").await;
}
