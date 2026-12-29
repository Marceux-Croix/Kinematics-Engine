//! Writes MuJoCo models of simulated machines, with the true joint positions for a
//! few motor positions, for `scripts/check_mjcf.py`.

use mechanism::to_mjcf;
use sim::{Coupling, design_by_name};
use std::{env, error::Error, fmt::Write, fs, path::PathBuf};

fn main() -> Result<(), Box<dyn Error>> {
    let folder = PathBuf::from(env::args().nth(1).ok_or("name a folder")?);
    fs::create_dir_all(&folder)?;
    for name in ["fourbar:1", "fourbar:2", "fourbar:7", "unit-7"] {
        let design = design_by_name(name)?;
        let Coupling::Linked(linkage) = &design.coupling else {
            return Err("not a linked machine".into());
        };
        let file = name.replace(':', "-");
        fs::write(
            folder.join(format!("{file}.xml")),
            to_mjcf(&design.mechanism)?,
        )?;
        // One line for each pose: the motor positions, then the joint positions.
        let mut truth = String::new();
        for share in [0.5, 0.0, 0.2, 0.8, 1.0, 0.5] {
            let motors: Vec<f64> = linkage
                .stops
                .iter()
                .map(|[low, high]| low + share * (high - low))
                .collect();
            let words = |values: &[f64]| {
                let words: Vec<String> = values.iter().map(f64::to_string).collect();
                words.join(" ")
            };
            writeln!(
                truth,
                "{};{}",
                words(&motors),
                words(&linkage.joints(&motors))
            )?;
        }
        fs::write(folder.join(format!("{file}.truth")), truth)?;
    }
    Ok(())
}
