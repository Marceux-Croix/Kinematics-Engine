//! The shape of a table that stops the machine: tilted a little and not perfectly flat.

use nalgebra::Vector3;
use std::f64::consts::TAU;

/// A table top. Lengths are in meters.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct HardTable {
    /// Height at the origin of the machine.
    pub height: f64,
    /// Rise for each meter along x and along y.
    pub slope: [f64; 2],
    /// Height of the waves above and below the plane, and the way from one to the next.
    pub waves: f64,
    pub wave_length: f64,
    /// Push back in newtons for each meter that something is pressed in.
    pub stiffness: f64,
}

impl HardTable {
    /// Returns a desk: tilted by about half a degree, with waves of 0.3 mm.
    pub fn desk() -> Self {
        Self {
            height: 0.0,
            slope: [0.008, -0.005],
            waves: 0.0003,
            wave_length: 0.35,
            stiffness: 2e4,
        }
    }

    /// Returns the height of the top at a place.
    pub fn height_at(&self, x: f64, y: f64) -> f64 {
        let wave = |along: f64| (TAU * along / self.wave_length).sin();
        let flat = self.height + self.slope[0] * x + self.slope[1] * y;
        // The two directions differ, so that the waves form no regular pattern of the axes.
        flat + self.waves * wave(x + 0.4 * y) * wave(y - 0.3 * x + 0.1)
    }

    /// Returns the direction square to the top, without the waves, which are too low to matter.
    pub fn normal(&self) -> Vector3<f64> {
        Vector3::new(-self.slope[0], -self.slope[1], 1.0).normalize()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_top_is_tilted_and_a_little_uneven() {
        let desk = HardTable::desk();
        let misses: Vec<f64> = (0..200)
            .map(|n| (f64::from(n % 20) * 0.05, f64::from(n / 20) * 0.05))
            .map(|(x, y)| desk.height_at(x, y) - 0.008 * x + 0.005 * y)
            .collect();
        let most = misses
            .iter()
            .fold(0.0_f64, |most, miss| most.max(miss.abs()));
        assert!(most > 1e-4 && most <= desk.waves, "{most}");
        assert!((desk.normal().z.acos().to_degrees() - 0.54).abs() < 0.01);
    }
}
