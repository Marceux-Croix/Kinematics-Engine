//! Makes a clean picture look like one from a cheap webcam: autofocus that drifts
//! and changes the picture size with it, sensor noise, block compression and
//! repeated frames.

use device::Frame;
use rand::{RngExt, SeedableRng, rngs::StdRng};
use std::thread;

/// The faults of one simulated webcam and their present state.
pub struct WebcamFaults {
    rng: StdRng,
    /// Brightness noise, in steps of 255.
    noise: f32,
    /// Blur radius in pixels: the best focus and how far it drifts.
    blur: [f64; 2],
    /// Autofocus changes the size of the picture by up to this share as it drifts.
    breathing: f32,
    /// Rounding step of the compression. Larger is worse.
    compression: f64,
    /// Chance that the camera repeats its last picture.
    repeat: f64,
    phase: f64,
    last: Option<Vec<u8>>,
    /// Noise made once and read from a random place each time, for speed.
    grain: Vec<f32>,
}

/// A prime length, so that rows of the picture never line up with the grain.
const GRAIN: usize = 1_000_003;

impl WebcamFaults {
    /// A poor webcam in ordinary room light.
    pub fn poor(seed: u64) -> Self {
        let mut rng = StdRng::seed_from_u64(seed);
        Self {
            grain: (0..GRAIN).map(|_| bell(&mut rng)).collect(),
            rng,
            noise: 6.0,
            blur: [0.7, 0.4],
            breathing: 0.002,
            compression: 14.0,
            repeat: 0.05,
            phase: 0.0,
            last: None,
        }
    }

    /// The same lens and the same light on pixels that are `share` times as many across. The lens
    /// blurs as much of the scene as before, so its blur covers more pixels, and each smaller
    /// pixel gets less light, so it has more noise.
    pub fn with_smaller_pixels(mut self, share: f64) -> Self {
        self.blur = self.blur.map(|radius| radius * share);
        self.noise *= share as f32;
        self
    }

    /// Changes a clean picture into a faulty one, in place. Sometimes puts the previous
    /// picture there instead.
    pub fn spoil(&mut self, frame: &mut Frame) {
        if let Some(last) = &self.last
            && self.rng.random_bool(self.repeat)
        {
            frame.rgb.clone_from(last);
            return;
        }
        let size = [frame.width as usize, frame.height as usize];
        self.phase += 0.13;
        let radius = self.blur[0] + self.blur[1] * self.phase.sin().abs();
        let factor = 1.0 + self.breathing * self.phase.sin() as f32;
        let from = [0; 3].map(|_| self.rng.random_range(0..GRAIN));
        let (clean, spoiler) = (&frame.rgb, &*self);
        let planes = thread::scope(|scope| {
            let own = |channel: usize| {
                let from = from[channel];
                scope.spawn(move || spoiler.plane(clean, channel, size, factor, radius, from))
            };
            [0, 1, 2]
                .map(own)
                .map(|plane| plane.join().expect("plain arithmetic"))
        });
        for (pixel, colors) in frame.rgb.as_chunks_mut::<3>().0.iter_mut().enumerate() {
            for (color, plane) in colors.iter_mut().zip(&planes) {
                *color = plane[pixel].clamp(0.0, 255.0) as u8;
            }
        }
        self.last = Some(frame.rgb.clone());
    }

    /// One color of the spoiled picture. The grain is read from place `from`.
    fn plane(
        &self,
        clean: &[u8],
        channel: usize,
        size: [usize; 2],
        factor: f32,
        radius: f64,
        from: usize,
    ) -> Vec<f32> {
        let own = clean.iter().skip(channel).step_by(3);
        let mut plane: Vec<f32> = own.map(|&value| f32::from(value)).collect();
        zoom(&mut plane, size, factor);
        blur(&mut plane, size, radius as f32);
        let grain = self.grain.iter().cycle().skip(from);
        for (value, grain) in plane.iter_mut().zip(grain) {
            *value += self.noise * grain;
        }
        compress(&mut plane, size, self.compression as f32);
        plane
    }
}

/// A random value with an average of zero and a spread of one.
fn bell(rng: &mut StdRng) -> f32 {
    let sum: f32 = (0..4).map(|_| rng.random_range(-1.0..1.0)).sum();
    sum * (3.0_f32 / 4.0).sqrt()
}

/// Enlarges a picture about its center.
fn zoom(plane: &mut [f32], [width, height]: [usize; 2], factor: f32) {
    let old = plane.to_vec();
    let place = |index: usize, side: usize| {
        let middle = (side as f32 - 1.0) / 2.0;
        let from = middle + (index as f32 - middle) / factor;
        let from = from.clamp(0.0, side as f32 - 1.001);
        (from as usize, from.fract())
    };
    let columns: Vec<_> = (0..width).map(|x| place(x, width)).collect();
    for (y, row) in plane.chunks_exact_mut(width).enumerate() {
        let (top, down) = place(y, height);
        let (above, below) = (&old[top * width..], &old[(top + 1) * width..]);
        for (value, (left, right)) in row.iter_mut().zip(&columns) {
            let mix = |line: &[f32]| line[*left] * (1.0 - right) + line[left + 1] * right;
            *value = mix(above) * (1.0 - down) + mix(below) * down;
        }
    }
}

/// Softens the picture: a Gaussian blur (a weighted average of neighbor pixels) with
/// `radius` in pixels.
fn blur(plane: &mut [f32], [width, height]: [usize; 2], radius: f32) {
    let weight = |offset: f32| (-offset * offset / (2.0 * radius * radius)).exp();
    let kernel = [weight(0.0), weight(1.0), weight(2.0), weight(3.0)];
    let total = kernel[0] + 2.0 * (kernel[1] + kernel[2] + kernel[3]);
    let mut line = vec![0.0; width];
    for row in plane.chunks_exact_mut(width) {
        line.copy_from_slice(row);
        for (index, value) in row.iter_mut().enumerate() {
            let mut sum = kernel[0] * line[index];
            for (offset, weight) in kernel.iter().enumerate().skip(1) {
                let before = line[index.saturating_sub(offset)];
                let after = line[(index + offset).min(width - 1)];
                sum += weight * (before + after);
            }
            *value = sum / total;
        }
    }
    // Whole rows at a time, because a walk down each column is slow.
    let old = plane.to_vec();
    let old_row = |y: usize| &old[y * width..][..width];
    for (y, row) in plane.chunks_exact_mut(width).enumerate() {
        for (value, own) in row.iter_mut().zip(old_row(y)) {
            *value = kernel[0] * own;
        }
        for (offset, weight) in kernel.iter().enumerate().skip(1) {
            let above = old_row(y.saturating_sub(offset));
            let below = old_row((y + offset).min(height - 1));
            for ((value, above), below) in row.iter_mut().zip(above).zip(below) {
                *value += weight * (above + below);
            }
        }
        for value in row {
            *value /= total;
        }
    }
}

/// Rounds the fine detail of each 8 by 8 block, as JPEG and webcam video do.
fn compress(plane: &mut [f32], [width, height]: [usize; 2], step: f32) {
    let wave: [[f32; 8]; 8] = std::array::from_fn(|frequency| {
        let scale = if frequency == 0 { 0.125_f32 } else { 0.25 }.sqrt();
        std::array::from_fn(|at| {
            let angle = (2 * at + 1) as f32 * frequency as f32 * std::f32::consts::PI / 16.0;
            scale * angle.cos()
        })
    });
    let along_rows = |block: &[[f32; 8]; 8], forward: bool| -> [[f32; 8]; 8] {
        // The result is turned on its side, so two calls handle both directions.
        std::array::from_fn(|out| {
            std::array::from_fn(|line| {
                (0..8)
                    .map(|at| {
                        let factor = if forward {
                            wave[out][at]
                        } else {
                            wave[at][out]
                        };
                        block[line][at] * factor
                    })
                    .sum()
            })
        })
    };
    let squash = |band: &mut [f32]| {
        for left in (0..width.saturating_sub(7)).step_by(8) {
            let block: [[f32; 8]; 8] = std::array::from_fn(|row| {
                std::array::from_fn(|column| band[row * width + left + column])
            });
            let mut waves = along_rows(&along_rows(&block, true), true);
            for (row, line) in waves.iter_mut().enumerate() {
                for (column, value) in line.iter_mut().enumerate() {
                    let step = step * (1.0 + 0.5 * (row + column) as f32);
                    *value = (*value / step).round() * step;
                }
            }
            let block = along_rows(&along_rows(&waves, false), false);
            for (row, line) in block.iter().enumerate() {
                let start = row * width + left;
                band[start..start + 8].copy_from_slice(line);
            }
        }
    };
    // Bands of eight rows do not depend on each other.
    let share = width * 8 * (height / 8).div_ceil(4).max(1);
    thread::scope(|scope| {
        for part in plane.chunks_mut(share) {
            let squash = &squash;
            scope.spawn(move || part.chunks_exact_mut(width * 8).for_each(squash));
        }
    });
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn compression_with_a_tiny_step_changes_nothing() {
        let picture: Vec<f32> = (0..256).map(|i| ((i * 37) % 251) as f32).collect();
        let mut squeezed = picture.clone();
        compress(&mut squeezed, [16, 16], 1e-3);
        for (before, after) in picture.iter().zip(&squeezed) {
            assert!((before - after).abs() < 0.05);
        }
    }

    #[test]
    fn smaller_pixels_give_more_blur_and_noise() {
        let usual = WebcamFaults::poor(1);
        let smaller = WebcamFaults::poor(1).with_smaller_pixels(1.5);
        assert_eq!(smaller.blur, usual.blur.map(|radius| 1.5 * radius));
        assert_eq!(smaller.noise, 1.5 * usual.noise);
        assert_eq!(smaller.compression, usual.compression);
    }

    #[test]
    fn blur_keeps_the_brightness_and_spreads_a_dot() {
        let mut plane = vec![0.0; 21 * 21];
        plane[10 * 21 + 10] = 100.0;
        blur(&mut plane, [21, 21], 1.0);
        assert!((plane.iter().sum::<f32>() - 100.0).abs() < 0.01);
        assert!(plane[10 * 21 + 10] < 20.0);
        assert!((plane[10 * 21 + 11] - plane[11 * 21 + 10]).abs() < 1e-4);
    }
}
