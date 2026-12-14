//! Does triggering and readback work with the current channel in amperes?
//!
//! Connect the current channel's probe to the scope's probe-adjust output
//! (square wave), then:
//!
//! ```sh
//! cargo run -p lxi-scope --example amps_check -- 192.168.178.40 [channel]
//! ```
//!
//! Measures the square wave in volts, switches the channel to amperes for a
//! 50 mΩ shunt (20 A per V) and checks that the data scales by 20 and that
//! the trigger fires at mid-level and not above the signal. Resets the scope.

use std::time::Duration;

use lxi_scope::*;

const SHUNT: f64 = 0.05;

async fn capture(s: &mut Scope, ch: u8, level: f64) -> Result<Option<(f64, f64)>> {
    let edge = EdgeTrigger::new(TriggerSource::Channel(ch), level, Slope::Rising);
    s.set_trigger(&Trigger::Edge(edge)).await?;
    s.single().await?;
    s.wait_armed(Duration::from_secs(5)).await?;
    match s.wait_for_acquisition(Duration::from_secs(2)).await {
        Ok(()) => {}
        Err(Error::AcquisitionTimeout(_)) => {
            s.stop().await?;
            return Ok(None);
        }
        Err(e) => return Err(e),
    }
    let w = s.read_waveform(Source::Channel(ch)).await?;
    let lo = w.values.iter().cloned().fold(f64::INFINITY, f64::min);
    let hi = w.values.iter().cloned().fold(f64::NEG_INFINITY, f64::max);
    Ok(Some((lo, hi)))
}

#[tokio::main]
async fn main() -> std::result::Result<(), Box<dyn std::error::Error>> {
    let mut args = std::env::args().skip(1);
    let host = args.next().ok_or("usage: amps_check <address> [channel]")?;
    let ch: u8 = args.next().map_or(Ok(2), |c| c.parse())?;

    let mut s = Scope::builder(&host).reset(true).connect().await?;
    s.configure_timebase(&TimebaseConfig::new().scale(200e-6).delay(0.0))
        .await?;
    s.configure_acquisition(&AcquisitionConfig::new().record_length(10_000))
        .await?;
    s.set_trigger_sweep(TriggerSweep::Normal).await?;

    // Volts: find the square wave.
    let volts = ChannelConfig::new()
        .enabled(true)
        .coupling(Coupling::Dc)
        .probe_attenuation(1.0);
    s.configure_channel(ch, &volts.scale(0.5).offset(1.0))
        .await?;
    let Some((vlo, vhi)) = capture(&mut s, ch, 0.1).await? else {
        return Err(
            "no trigger in volts at 0.1 V: is the probe on the probe-adjust output?".into(),
        );
    };
    println!("volts:   {vlo:.3} … {vhi:.3} V");
    let vmid = (vlo + vhi) / 2.0;

    // Amperes: same signal, ×20.
    let (alo_exp, ahi_exp, amid) = (vlo / SHUNT, vhi / SHUNT, vmid / SHUNT);
    let span = ahi_exp - alo_exp;
    let amps = ChannelConfig::new()
        .current_sense(SHUNT)
        .scale(span / 4.0)
        .offset(amid);
    if let Err(e) = s.configure_channel(ch, &amps).await {
        println!("amperes refused: {e}");
        println!("FAIL");
        return Ok(());
    }
    println!("channel: {:?}", s.channel(ch).await?);

    let mid = capture(&mut s, ch, amid).await?;
    let above = capture(&mut s, ch, ahi_exp + span).await?;
    let mut ok = true;
    match mid {
        Some((lo, hi)) => {
            let scaled = (hi - lo) / (ahi_exp - alo_exp);
            println!(
                "amperes: {lo:.2} … {hi:.2} A (expected {alo_exp:.2} … {ahi_exp:.2}), ratio {scaled:.3}"
            );
            ok &= (scaled - 1.0).abs() < 0.05;
            let k = 1.0 / SHUNT;
            if (scaled - k * k).abs() / (k * k) < 0.1 || (scaled * k * k - 1.0).abs() < 0.1 {
                println!("         the factor is inverted (A/V vs V/A): swap it in the driver");
            }
        }
        None => {
            println!("amperes: NO TRIGGER at mid-level {amid:.2} A");
            ok = false;
        }
    }
    println!(
        "trigger above the signal ({:.2} A): {}",
        ahi_exp + span,
        if above.is_some() {
            "fired (WRONG)"
        } else {
            "no trigger (right)"
        }
    );
    ok &= above.is_none();
    println!("{}", if ok { "PASS" } else { "FAIL" });
    Ok(())
}
