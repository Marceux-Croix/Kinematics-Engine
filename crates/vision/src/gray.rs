//! Brightness pictures at several sizes.

use device::Frame;

/// A picture of brightness only, from 0 to 255, row by row from the top.
#[derive(Clone, Debug)]
pub struct Gray {
    pub width: usize,
    pub height: usize,
    /// The brightness of pixel `(x, y)` is at `y * width + x`.
    pub values: Vec<f32>,
}

/// Averages pictures of a still scene, which lowers the sensor noise.
pub fn average(frames: &[Frame]) -> Gray {
    let (width, height) = (frames[0].width as usize, frames[0].height as usize);
    let mut values = vec![0.0; width * height];
    let share = 1.0 / frames.len() as f32;
    for frame in frames {
        for (value, rgb) in values.iter_mut().zip(frame.rgb.as_chunks::<3>().0) {
            let [red, green, blue] = [rgb[0], rgb[1], rgb[2]].map(f32::from);
            *value += share * (0.30 * red + 0.59 * green + 0.11 * blue);
        }
    }
    Gray {
        width,
        height,
        values,
    }
}

impl Gray {
    /// The brightness of one pixel. Panics outside the picture.
    pub fn at(&self, x: usize, y: usize) -> f32 {
        self.values[y * self.width + x]
    }

    /// Brightness between pixels. Pixel centers are at whole numbers here.
    pub fn sample(&self, x: f32, y: f32) -> f32 {
        let x = x.clamp(0.0, self.width as f32 - 1.001);
        let y = y.clamp(0.0, self.height as f32 - 1.001);
        let (left, top) = (x as usize, y as usize);
        let (dx, dy) = (x - left as f32, y - top as f32);
        let row = |y: usize| self.at(left, y) * (1.0 - dx) + self.at(left + 1, y) * dx;
        row(top) * (1.0 - dy) + row(top + 1) * dy
    }

    /// How the brightness changes from one pixel to the next, across and down.
    pub fn slope(&self, x: f32, y: f32) -> [f32; 2] {
        [
            0.5 * (self.sample(x + 1.0, y) - self.sample(x - 1.0, y)),
            0.5 * (self.sample(x, y + 1.0) - self.sample(x, y - 1.0)),
        ]
    }

    /// The picture at half size.
    fn halved(&self) -> Self {
        let (width, height) = (self.width / 2, self.height / 2);
        let values = (0..height)
            .flat_map(|y| (0..width).map(move |x| (2 * x, 2 * y)))
            .map(|(x, y)| {
                let rows = self.at(x, y) + self.at(x + 1, y);
                0.25 * (rows + self.at(x, y + 1) + self.at(x + 1, y + 1))
            })
            .collect();
        Self {
            width,
            height,
            values,
        }
    }

    /// This picture and `levels - 1` smaller ones, each half the size of the last.
    pub fn pyramid(self, levels: usize) -> Vec<Self> {
        let mut pyramid = vec![self];
        for _ in 1..levels {
            pyramid.push(pyramid[pyramid.len() - 1].halved());
        }
        pyramid
    }
}
