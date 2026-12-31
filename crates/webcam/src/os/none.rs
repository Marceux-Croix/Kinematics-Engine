//! A system without webcam support.

use crate::{Listed, source::Source};

const WHY: &str = "webcams are not supported on this system";

pub(crate) fn list() -> Result<Vec<Listed>, String> {
    Err(WHY.into())
}

pub(crate) fn open(_id: &str) -> Result<Box<dyn Source>, String> {
    Err(WHY.into())
}
