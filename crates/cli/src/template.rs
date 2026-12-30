//! Makes a plugin project from a template, builds it and runs its test.

use anyhow::{Context, bail, ensure};
use clap::{Args, ValueEnum};
use std::{
    env,
    env::consts::EXE_SUFFIX,
    fs,
    path::{Path, PathBuf},
    process::Command,
};

// The arguments of `arm new-plugin`. A plain comment, because clap can show a doc
// comment as help text.
#[derive(Args)]
pub struct NewPlugin {
    /// What the plugin does.
    pub kind: Kind,
    /// Small letters, digits, "-" and "_".
    pub name: String,
    /// The folder that gets the folder of the plugin.
    #[arg(long, default_value = ".")]
    pub into: PathBuf,
    /// The source folder of this program, which the plugin builds with.
    #[arg(long)]
    pub sdk: Option<PathBuf>,
    /// Where the compiled files go. The default is "target" in the plugin's folder.
    #[arg(long)]
    pub target_dir: Option<PathBuf>,
}

// The type of plugin to make.
#[derive(Clone, Copy, ValueEnum)]
pub enum Kind {
    /// Writes the learned model as a file.
    Exporter,
    /// Chooses the poses to look at while the machine is learned.
    Explorer,
    /// Follows points from picture to picture.
    Tracker,
    /// Talks to motors, outputs and inputs.
    Driver,
}

/// What differs between the templates of the plugin types.
struct Template {
    /// Name of the type, as it stands in `plugin.toml`.
    word: &'static str,
    /// What the plugin asks to reach.
    permission: &'static str,
    /// The text of `src/main.rs`.
    code: &'static str,
    /// Recorded calls for the test of the plugin.
    sample: &'static str,
}

/// The template of a plugin type. The files are built into the program.
fn template(kind: Kind) -> Template {
    macro_rules! of {
        ($word:literal, $permission:literal) => {
            Template {
                word: $word,
                permission: $permission,
                code: include_str!(concat!("../templates/", $word, ".rs")),
                sample: include_str!(concat!("../templates/", $word, ".json")),
            }
        };
    }
    match kind {
        Kind::Exporter => of!("exporter", "model"),
        Kind::Explorer => of!("explorer", "motors"),
        Kind::Tracker => of!("tracker", "frames"),
        Kind::Driver => of!("driver", "devices"),
    }
}

const TEST: &str = include_str!("../templates/test.rs");

/// Writes the plugin folder, builds and tests it, and copies the program into the
/// folder. It fails when the name is not allowed or the folder exists already.
pub fn make(wanted: &NewPlugin) -> anyhow::Result<()> {
    let name = &wanted.name;
    let good = |c: char| c.is_ascii_lowercase() || c.is_ascii_digit() || "-_".contains(c);
    ensure!(
        name.starts_with(|c: char| c.is_ascii_lowercase())
            && name.chars().all(good)
            && !["plugins", "device", "serde_json", "tempfile", "test"].contains(&name.as_str()),
        "{name:?} cannot be the name of a plugin"
    );
    // Right for a program that runs where it was built.
    let built_from = Path::new(env!("CARGO_MANIFEST_DIR")).join("../..");
    let sdk = wanted.sdk.clone().unwrap_or(built_from);
    let sdk = std::path::absolute(&sdk)?;
    ensure!(
        sdk.join("crates/plugins").is_dir(),
        "{} is not the source folder of this program; name it with --sdk",
        sdk.display()
    );
    let folder = std::path::absolute(wanted.into.join(name))?;
    ensure!(!folder.exists(), "{} exists already", folder.display());
    write(&folder, &sdk, name, &template(wanted.kind))?;
    let target = match &wanted.target_dir {
        Some(target) => std::path::absolute(target)?,
        None => folder.join("target"),
    };
    build(&folder, &target).with_context(|| {
        format!(
            "the plugin is in {}, but it does not build",
            folder.display()
        )
    })?;
    let program = target.join("release").join(format!("{name}{EXE_SUFFIX}"));
    fs::copy(&program, folder.join(format!("program{EXE_SUFFIX}")))?;
    println!(
        "The plugin {name} is ready in {}. Copy the folder into the plugins folder, \
         and start the workbench with --allow-program {name}.",
        folder.display()
    );
    Ok(())
}

/// Writes the files of a new plugin project into `folder`.
fn write(folder: &Path, sdk: &Path, name: &str, template: &Template) -> anyhow::Result<()> {
    for part in ["src", "tests", "sample"] {
        fs::create_dir_all(folder.join(part))?;
    }
    // A TOML literal string takes the backslashes of Windows as they are.
    let path = |part: &str| format!("'{}'", sdk.join("crates").join(part).display());
    let cargo = format!(
        "[package]\nname = \"{name}\"\nversion = \"0.1.0\"\nedition = \"2024\"\npublish = false\n\n\
         [dependencies]\ndevice = {{ path = {} }}\nplugins = {{ path = {} }}\n\n\
         [dev-dependencies]\nserde_json = \"1\"\ntempfile = \"3\"\n\n\
         # The plugin is a project of its own.\n[workspace]\n",
        path("device"),
        path("plugins"),
    );
    let manifest = format!(
        "name = \"{name}\"\nversion = \"0.1.0\"\ntype = \"{}\"\napi = \"1\"\n\
         run = \"process\"\nfile = \"program\"\npermissions = [\"{}\"]\n",
        template.word, template.permission
    );
    let files = [
        ("Cargo.toml", cargo),
        ("plugin.toml", manifest),
        ("src/main.rs", template.code.into()),
        ("tests/sample.rs", TEST.replace("{{name}}", name)),
        ("sample/calls.json", template.sample.into()),
    ];
    for (file, text) in files {
        fs::write(folder.join(file), text)?;
    }
    // The versions that this program was built with are on this computer, so the
    // plugin builds without a network.
    fs::copy(sdk.join("Cargo.lock"), folder.join("Cargo.lock"))?;
    Ok(())
}

/// Builds and tests the plugin with cargo in release mode, without the network.
fn build(folder: &Path, target: &Path) -> anyhow::Result<()> {
    let cargo = env::var_os("CARGO").unwrap_or_else(|| "cargo".into());
    let status = Command::new(cargo)
        .current_dir(folder)
        .args(["test", "--release", "--offline", "--target-dir"])
        .arg(target)
        .status()
        .context("cargo cannot be started")?;
    if !status.success() {
        bail!("its build or its test failed");
    }
    Ok(())
}
