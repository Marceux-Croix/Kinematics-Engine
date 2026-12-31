//! How a `Steady` is written to a file and read again.
//!
//! The picture is kept with one byte for each pixel. The rounding error is smaller than the noise
//! of a webcam. As base64 text it needs a third of the space of a list of numbers.

use super::{LEVELS, Steady};
use crate::Gray;
use base64::{Engine, engine::general_purpose::STANDARD};
use serde::{Deserialize, Deserializer, Serialize, Serializer, de::Error};

/// The content of the file.
#[derive(Serialize, Deserialize)]
struct Stored {
    width: usize,
    height: usize,
    /// The brightness of each pixel, row by row from the top.
    picture: String,
    still: Vec<[f32; 2]>,
    background: Vec<[f32; 2]>,
}

impl Serialize for Steady {
    fn serialize<S: Serializer>(&self, serializer: S) -> Result<S::Ok, S::Error> {
        let first = self.first();
        let bytes = first
            .values
            .iter()
            .map(|v| v.round().clamp(0.0, 255.0) as u8);
        Stored {
            width: first.width,
            height: first.height,
            picture: STANDARD.encode(bytes.collect::<Vec<_>>()),
            still: self.still.clone(),
            background: self.background.clone(),
        }
        .serialize(serializer)
    }
}

impl<'de> Deserialize<'de> for Steady {
    fn deserialize<D: Deserializer<'de>>(deserializer: D) -> Result<Self, D::Error> {
        let stored = Stored::deserialize(deserializer)?;
        let bytes = STANDARD.decode(&stored.picture).map_err(D::Error::custom)?;
        // The smallest picture must still have a pixel.
        let least = 1 << (LEVELS - 1);
        let is_whole = stored.width.checked_mul(stored.height) == Some(bytes.len());
        if !is_whole || stored.width < least || stored.height < least {
            return Err(D::Error::custom("the stored picture is damaged"));
        }
        let first = Gray {
            width: stored.width,
            height: stored.height,
            values: bytes.into_iter().map(f32::from).collect(),
        };
        Ok(Self {
            first: first.pyramid(LEVELS),
            still: stored.still,
            background: stored.background,
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A wall with marks at uneven places, moved to the right.
    fn wall(moved: usize) -> Gray {
        let (width, height) = (640, 480);
        let value = |index: usize| {
            let (x, y) = (index % width + 40 - moved, index / width);
            let own = (x / 40 * 7 + y / 40 * 11) % 23;
            let is_mark = (own..own + 8).contains(&(x % 40)) && (own..own + 8).contains(&(y % 40));
            if is_mark { 90.4 } else { 180.3 }
        };
        Gray {
            width,
            height,
            values: (0..width * height).map(value).collect(),
        }
    }

    #[test]
    fn a_stored_view_notices_a_moved_camera_as_before() {
        let steady = Steady::new(wall(0), |_, _| false);
        let text = serde_json::to_string(&steady).unwrap();
        let back: Steady = serde_json::from_str(&text).unwrap();
        assert!(back.shift(&wall(0)).unwrap() < 0.1);
        let [was, is] = [&steady, &back].map(|view| view.shift(&wall(5)).unwrap());
        assert!((was - is).abs() < 0.1 && is > 2.0, "{was} {is}");
    }

    #[test]
    fn a_damaged_picture_is_an_error() {
        let steady = Steady::new(wall(0), |_, _| false);
        let mut stored = serde_json::to_value(&steady).unwrap();
        stored["width"] = 639.into();
        assert!(serde_json::from_value::<Steady>(stored).is_err());
    }
}
