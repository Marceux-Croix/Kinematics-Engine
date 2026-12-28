//! Writes three small plugins into a folder, to try the workbench with them:
//! `cargo run -p plugins --example write_sample -- plugins`.

#[path = "../tests/common/mod.rs"]
mod common;

use std::{env, fs, path::Path};

fn main() -> std::io::Result<()> {
    let folder = env::args().nth(1).unwrap_or_else(|| "plugins".into());
    let samples = [
        (
            "exporter",
            common::exporter("written by the sample exporter"),
        ),
        ("explorer", common::explorer()),
        ("tracker", common::tracker(0.0, "")),
    ];
    for (kind, code) in samples {
        let place = Path::new(&folder).join(format!("sample-{kind}"));
        fs::create_dir_all(&place)?;
        common::write(&place, kind, "1", &code);
        println!("Wrote {}.", place.display());
    }
    Ok(())
}
