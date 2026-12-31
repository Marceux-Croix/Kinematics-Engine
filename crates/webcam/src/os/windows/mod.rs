//! Webcams of Windows through Media Foundation.

mod controls;
mod devices;
mod reader;

pub(crate) use devices::list;
pub(crate) use reader::open;
