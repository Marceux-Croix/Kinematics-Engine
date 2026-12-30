//! A smooth curve near a row of poses: a uniform cubic B-spline (a curve that is
//! pulled toward evenly spaced guide points). Its speed and acceleration have no jumps,
//! and it begins and ends at the outer points.

/// The curve, held as its guide points.
#[derive(Clone, Debug)]
pub(crate) struct Curve {
    /// Evenly spaced along the way, with the outer points three times.
    guides: Vec<Vec<f64>>,
}

/// Distance between guides, in radians. A small value stays close to the points.
const SPACING: f64 = 0.015;

impl Curve {
    /// Builds the curve from a row of poses (one number per joint).
    pub fn near(points: &[Vec<f64>]) -> Self {
        let mut guides = rounded(spread_evenly(points));
        if let (Some(first), Some(last)) = (guides.first().cloned(), guides.last().cloned()) {
            for _ in 0..2 {
                guides.insert(0, first.clone());
                guides.push(last.clone());
            }
        }
        Self { guides }
    }

    /// The place at a share of the way, from 0 to 1.
    pub fn at(&self, share: f64) -> Vec<f64> {
        let pieces = self.guides.len() - 3;
        let along = share.clamp(0.0, 1.0) * pieces as f64;
        let piece = (along as usize).min(pieces - 1);
        let t = along - piece as f64;
        let weights = [
            (1.0 - t).powi(3),
            3.0 * t.powi(3) - 6.0 * t * t + 4.0,
            -3.0 * t.powi(3) + 3.0 * t * t + 3.0 * t + 1.0,
            t.powi(3),
        ];
        (0..self.guides[0].len())
            .map(|joint| {
                let parts = weights.iter().zip(&self.guides[piece..]);
                parts.map(|(w, guide)| w / 6.0 * guide[joint]).sum()
            })
            .collect()
    }
}

/// Takes the edges off a row of evenly spaced points. The outer points stay.
fn rounded(mut guides: Vec<Vec<f64>>) -> Vec<Vec<f64>> {
    const PASSES: usize = 8;
    for _ in 0..PASSES {
        let middles: Vec<Vec<f64>> = guides
            .windows(3)
            .map(|near| {
                let joints = 0..near[1].len();
                joints
                    .map(|j| 0.25 * near[0][j] + 0.5 * near[1][j] + 0.25 * near[2][j])
                    .collect()
            })
            .collect();
        for (guide, middle) in guides.iter_mut().skip(1).zip(middles) {
            *guide = middle;
        }
    }
    guides
}

/// Points at equal distances along the straight lines between the given points.
fn spread_evenly(points: &[Vec<f64>]) -> Vec<Vec<f64>> {
    let distance = |a: &[f64], b: &[f64]| -> f64 {
        let squares = a.iter().zip(b).map(|(a, b)| (a - b).powi(2));
        squares.sum::<f64>().sqrt()
    };
    let lengths: Vec<f64> = points.windows(2).map(|p| distance(&p[0], &p[1])).collect();
    let total: f64 = lengths.iter().sum();
    let count = (total / SPACING).ceil().max(1.0) as usize;
    let mut spread = Vec::with_capacity(count + 1);
    let (mut part, mut before) = (0, 0.0);
    for index in 0..=count {
        let along = total * index as f64 / count as f64;
        while part + 1 < lengths.len() && before + lengths[part] < along {
            before += lengths[part];
            part += 1;
        }
        let Some(length) = lengths.get(part) else {
            return vec![points[0].clone(), points[0].clone()];
        };
        let share = ((along - before) / length.max(1e-12)).clamp(0.0, 1.0);
        let pairs = points[part].iter().zip(&points[part + 1]);
        spread.push(pairs.map(|(a, b)| a + (b - a) * share).collect());
    }
    spread
}
