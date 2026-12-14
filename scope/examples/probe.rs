//! Connect to a scope, print who it is and which protocol was used.
//!
//! ```text
//! cargo run -p lxi-scope --example probe -- 192.168.1.50
//! ```

#[tokio::main]
async fn main() -> lxi_scope::Result<()> {
    let host = std::env::args().nth(1).expect("usage: probe <host>");
    let p = lxi_scope::Scope::builder(&host).probe().await?;
    println!("identity: {}", p.identity);
    println!("resource: {} ({})", p.resource, p.protocol);
    match p.family {
        Some(f) => {
            println!("family:   {f} (manual: docs/manuals/{})", f.manual());
            if let Some(n) = lxi_scope::channels_from_model(&p.identity.model) {
                println!("channels: {n}");
            }
            let features: Vec<_> = f.features().iter().map(|x| x.name()).collect();
            println!(
                "features: {}",
                if features.is_empty() {
                    "none (no driver)".into()
                } else {
                    features.join(", ")
                }
            );
        }
        None => println!("family:   not supported"),
    }
    Ok(())
}
