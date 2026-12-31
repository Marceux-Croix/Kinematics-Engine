//! The camera interface of each system. Each gives `list` and `open`.

#[cfg(target_os = "linux")]
mod linux;
#[cfg(target_os = "linux")]
pub(crate) use linux::{list, open};

#[cfg(any(target_os = "linux", test))]
mod sysfs;

#[cfg(target_os = "macos")]
mod macos;
#[cfg(target_os = "macos")]
pub(crate) use macos::{list, open};

#[cfg(windows)]
mod windows;
#[cfg(windows)]
pub(crate) use windows::{list, open};

#[cfg(not(any(target_os = "linux", target_os = "macos", windows)))]
mod none;
#[cfg(not(any(target_os = "linux", target_os = "macos", windows)))]
pub(crate) use none::{list, open};
