//! Keeps small copies of the pictures of one camera, with the joint positions they show.

use std::sync::Arc;
use vision::Gray;

/// A picture is made smaller by a whole number until it is at most this many pixels wide. At
/// the usual distance, one pixel is then about 0.2% of the machine's size.
const WIDEST: usize = 960;
/// Most pictures that are kept. At 960 x 540 pixels they need 156 MB.
const MOST: usize = 300;

/// A small picture and the joint positions at that time.
#[derive(Clone)]
pub(crate) struct Page {
    pub positions: Vec<f64>,
    /// Brightness from 0 to 255, row by row from the top.
    pub values: Arc<Vec<u8>>,
}

/// The pictures of one camera that did not move. A camera that was moved counts as a new one
/// and needs an album of its own.
#[derive(Clone)]
pub struct Album {
    /// Index of the camera in `Mechanism::cameras`.
    pub(crate) camera: usize,
    pub(crate) width: usize,
    pub(crate) height: usize,
    /// Pixels of the camera for each pixel of the small pictures, along one side.
    pub(crate) shrink: usize,
    pub(crate) pages: Vec<Page>,
}

impl Album {
    /// Makes an empty album. `camera` is the index in `Mechanism::cameras`.
    pub fn new(camera: usize) -> Self {
        Self {
            camera,
            width: 0,
            height: 0,
            shrink: 1,
            pages: vec![],
        }
    }

    /// Adds a picture of the machine at rest. `positions` has one entry for each joint. All
    /// pictures must have the same size. When the album is full, one of the two pictures with
    /// the most similar positions goes.
    pub fn add(&mut self, picture: &Gray, positions: &[f64]) {
        if self.pages.is_empty() {
            self.shrink = picture.width.div_ceil(WIDEST).max(1);
            self.width = picture.width / self.shrink;
            self.height = picture.height / self.shrink;
        }
        assert_eq!(
            [picture.width / self.shrink, picture.height / self.shrink],
            [self.width, self.height],
            "all pictures of a camera have the same size"
        );
        self.pages.push(Page {
            positions: positions.to_vec(),
            values: Arc::new(self.small(picture)),
        });
        if self.pages.len() > MOST {
            self.drop_one();
        }
    }

    /// Removes the newest pictures, when they turn out to be wrong. When the album is full, this
    /// can also remove a few older ones.
    pub fn drop_newest(&mut self, count: usize) {
        self.pages.truncate(self.pages.len().saturating_sub(count));
    }

    /// Returns the same pictures with other positions. `convert` gives the joint positions, for
    /// example from the positions of the motors. The pictures themselves are not copied.
    pub fn with_positions(&self, convert: impl Fn(&[f64]) -> Vec<f64>) -> Self {
        let page = |page: &Page| Page {
            positions: convert(&page.positions),
            values: Arc::clone(&page.values),
        };
        Self {
            pages: self.pages.iter().map(page).collect(),
            ..*self
        }
    }

    /// The number of pictures that are kept.
    pub fn len(&self) -> usize {
        self.pages.len()
    }

    /// Whether there is no picture.
    pub fn is_empty(&self) -> bool {
        self.pages.is_empty()
    }

    /// Averages blocks of pixels, which also lowers the noise.
    fn small(&self, picture: &Gray) -> Vec<u8> {
        let count = (self.shrink * self.shrink) as f32;
        let block = |x: usize, y: usize| {
            let rows = (y * self.shrink..(y + 1) * self.shrink).map(|row| {
                let start = row * picture.width + x * self.shrink;
                picture.values[start..start + self.shrink]
                    .iter()
                    .sum::<f32>()
            });
            (rows.sum::<f32>() / count).round() as u8
        };
        let places = (0..self.height).flat_map(|y| (0..self.width).map(move |x| (x, y)));
        places.map(|(x, y)| block(x, y)).collect()
    }

    /// Removes the later one of the two pictures with the most similar joint positions.
    fn drop_one(&mut self) {
        let mut closest = (f64::INFINITY, 0);
        for (index, page) in self.pages.iter().enumerate() {
            for other in &self.pages[..index] {
                let pairs = page.positions.iter().zip(&other.positions);
                let apart = pairs.map(|(a, b)| (a - b).powi(2)).sum::<f64>();
                if apart < closest.0 {
                    closest = (apart, index);
                }
            }
        }
        self.pages.remove(closest.1);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_wide_picture_is_averaged_in_blocks() {
        let values = (0..1920 * 4).map(|index| if index % 2 == 0 { 10.0 } else { 30.0 });
        let picture = Gray {
            width: 1920,
            height: 4,
            values: values.collect(),
        };
        let mut album = Album::new(0);
        album.add(&picture, &[0.0]);
        assert_eq!([album.width, album.height, album.shrink], [960, 2, 2]);
        assert!(album.pages[0].values.iter().all(|&value| value == 20));
    }

    #[test]
    fn the_newest_pictures_can_go_and_positions_can_change() {
        let picture = Gray {
            width: 2,
            height: 2,
            values: vec![5.0; 4],
        };
        let mut album = Album::new(3);
        for index in 0..4 {
            album.add(&picture, &[index as f64]);
        }
        album.drop_newest(1);
        let twice = album.with_positions(|positions| vec![2.0 * positions[0], 1.0]);
        let positions: Vec<_> = twice.pages.iter().map(|page| &page.positions[..]).collect();
        assert_eq!(positions, [[0.0, 1.0], [2.0, 1.0], [4.0, 1.0]]);
        assert_eq!((twice.camera, twice.width), (3, 2));
        assert!(Arc::ptr_eq(&twice.pages[0].values, &album.pages[0].values));
    }

    #[test]
    fn a_full_album_drops_a_repeated_position() {
        let picture = Gray {
            width: 2,
            height: 2,
            values: vec![0.0; 4],
        };
        let mut album = Album::new(0);
        for index in 0..MOST {
            album.add(&picture, &[index as f64]);
        }
        album.add(&picture, &[7.1]);
        assert_eq!(album.len(), MOST);
        assert!(album.pages.iter().all(|page| page.positions != [7.1]));
    }
}
