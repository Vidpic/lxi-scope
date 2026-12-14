//! Send SCPI commands one by one and show each answer and the error queue
//! after it. Commands ending in `?` are queried.
//!
//! ```text
//! cargo run -p lxi-scope --example scpi -- 192.168.1.50 '*RST' 'TIM:SCAL 1e-3' 'TIM:SCAL?'
//! ```

use lxi_scope::{Connection, Resource, ScpiExt, ScpiTransport};

#[tokio::main]
async fn main() -> lxi_scope::Result<()> {
    let mut args = std::env::args().skip(1);
    let host = args.next().expect("usage: scpi <host> <command>...");
    let mut conn = Connection::open(&Resource::vxi11(&host)).await?;
    for cmd in args {
        let answer = if cmd.trim_end().ends_with('?') {
            match conn.query_bytes(&cmd).await {
                Ok(b) if b.len() > 200 => format!("<{} bytes>", b.len()),
                Ok(b) => String::from_utf8_lossy(&b).trim_end().to_string(),
                Err(e) => format!("ERROR {e}"),
            }
        } else {
            match conn.write(&cmd).await {
                Ok(()) => String::new(),
                Err(e) => format!("ERROR {e}"),
            }
        };
        let err = match conn.check_errors().await {
            Ok(()) => String::new(),
            Err(e) => format!("  [{e}]"),
        };
        println!("{cmd:<40} {answer}{err}");
    }
    Ok(())
}
