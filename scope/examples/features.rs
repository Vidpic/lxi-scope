//! Print which optional features the built-in drivers support, one
//! Markdown table per vendor. Families with the same features share a
//! column. Needs no instrument.
//!
//! ```text
//! cargo run -p lxi-scope --example features
//! ```

use lxi_scope::{Family, Feature, Features};

fn main() {
    let mut vendors = Vec::new();
    for f in Family::ALL {
        if !vendors.contains(&f.vendor()) {
            vendors.push(f.vendor());
        }
    }
    for vendor in vendors {
        // (feature set, family names), in registry order.
        let mut groups: Vec<(Features, Vec<&str>)> = Vec::new();
        for family in Family::ALL.iter().filter(|f| f.vendor() == vendor) {
            let set = family.features();
            match groups.iter_mut().find(|(s, _)| *s == set) {
                Some((_, names)) => names.push(family.name()),
                None => groups.push((set, vec![family.name()])),
            }
        }
        println!("### {vendor}\n");
        print!("| Feature |");
        for (set, names) in &groups {
            let label = names.join(", ");
            print!(
                " {} |",
                if set.is_empty() {
                    format!("{label} (no driver)")
                } else {
                    label
                }
            );
        }
        print!("\n|---|");
        for _ in &groups {
            print!(":-:|");
        }
        println!();
        for feature in Feature::ALL {
            print!("| {} |", feature.name());
            for (set, _) in &groups {
                print!(" {} |", if set.contains(*feature) { "✓" } else { "" });
            }
            println!();
        }
        println!();
    }
}
