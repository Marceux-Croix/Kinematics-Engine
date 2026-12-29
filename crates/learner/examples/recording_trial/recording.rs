//! A recording on disk: pictures and the motor positions for each.

use std::{
    collections::BTreeMap,
    fs,
    path::{Path, PathBuf},
};
use vision::Gray;

pub struct Recording {
    pictures: Vec<PathBuf>,
    /// Motor positions in radians, in the order of the picture names.
    pub motors: Vec<Vec<f64>>,
}

impl Recording {
    /// `per_unit` turns the unit of the positions file into radians.
    pub fn open(folder: &Path, positions: &Path, per_unit: f64) -> Self {
        let text = fs::read_to_string(positions).expect("the positions file");
        let all: BTreeMap<String, Vec<f64>> =
            serde_json::from_str(&text).expect("an object from name to positions");
        let pictures = all
            .keys()
            .map(|name| folder.join(name).with_extension("ppm"))
            .collect();
        let motors = all
            .values()
            .map(|pose| pose.iter().map(|value| value * per_unit).collect())
            .collect();
        Self { pictures, motors }
    }

    pub fn picture(&self, pose: usize) -> Gray {
        let path = &self.pictures[pose];
        let bytes = fs::read(path).unwrap_or_else(|error| panic!("{path:?}: {error}"));
        from_ppm(&bytes).unwrap_or_else(|| panic!("{path:?} is not a P6 picture of 8 bits"))
    }
}

/// Brightness of a binary PPM picture without comments, as `ffmpeg` writes it.
fn from_ppm(bytes: &[u8]) -> Option<Gray> {
    let mut parts = bytes.splitn(4, |byte| *byte == b'\n');
    let (magic, size, top) = (parts.next()?, parts.next()?, parts.next()?);
    let pixels = parts.next()?;
    let mut size = std::str::from_utf8(size).ok()?.split(' ');
    let width: usize = size.next()?.parse().ok()?;
    let height: usize = size.next()?.parse().ok()?;
    if magic != b"P6" || top != b"255" || pixels.len() != 3 * width * height {
        return None;
    }
    let values = pixels.as_chunks::<3>().0.iter().map(|rgb| {
        let [red, green, blue] = rgb.map(f32::from);
        0.30 * red + 0.59 * green + 0.11 * blue
    });
    Some(Gray {
        width,
        height,
        values: values.collect(),
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_ppm_picture_gives_its_brightness() {
        let picture = from_ppm(b"P6\n2 1\n255\n\x64\x64\x64\x00\x00\x00").unwrap();
        assert_eq!((picture.width, picture.height), (2, 1));
        assert!((picture.values[0] - 100.0).abs() < 1e-3 && picture.values[1] == 0.0);
        assert!(from_ppm(b"P6\n2 1\n255\n\x00").is_none());
    }
}
