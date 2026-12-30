//! Where a tip really is, from the pixels at which the cameras see the learned points
//! of its part. The part is taken to be a little off its modeled place, and that small
//! shift and turn are fitted to the pixels. What the cameras cannot tell stays at the
//! model, because a small shift is held to be more likely than a large one.

use crate::Tip;
use mechanism::{Mechanism, link_poses, solve_passive};
use nalgebra::{DMatrix, DVector, Matrix6, Point3, Rotation3, SMatrix, Vector3, Vector6};

/// One learned point of the tip's part, as one camera sees it now.
#[derive(Clone, Copy, Debug)]
pub struct Sighting {
    /// Number of the camera in the model.
    pub camera: usize,
    /// Place of the point in the frame of the part.
    pub point: Point3<f64>,
    pub pixel: [f64; 2],
    /// How many times less exact than a sharp place the pixel is.
    pub blur: f64,
}

/// Where the cameras see the tip.
#[derive(Clone, Copy, Debug)]
pub struct Sighted {
    /// Place of the tip in the root frame.
    pub place: Point3<f64>,
    /// Usual error of that place, in the units of the model.
    pub spread: f64,
    /// Sightings that agree with it.
    pub used: usize,
}

/// With fewer sightings than this that agree, nothing is said.
const FEWEST: usize = 12;
/// Usual error of a sharp pixel against the model, in pixels.
const PIXEL: f64 = 1.0;
/// Usual shift of a part against the model, as a share of the machine's size.
const SHIFT: f64 = 0.008;
/// Usual turn of a part against the model, in radians.
const TURN: f64 = 0.02;
/// Sightings farther off than this many usual errors count less.
const FAR: f64 = 2.0;
/// Sightings farther off than this many usual errors are left out in the last rounds.
const WRONG: f64 = 4.0;
const ROUNDS: usize = 8;

/// `size` is the size of the machine in the units of the model. `None` when too few
/// sightings agree with any place of the part.
pub fn sight_tip(
    model: &Mechanism,
    tip: &Tip,
    joints: &[f64],
    sightings: &[Sighting],
    size: f64,
) -> Option<Sighted> {
    let pose = link_poses(model, &solve_passive(model, joints)).ok()?[tip.link.0];
    if sightings.len() < FEWEST {
        return None;
    }
    let places: Vec<Point3<f64>> = sightings.iter().map(|s| pose * s.point).collect();
    let middle = places.iter().map(|p| p.coords).sum::<Vector3<f64>>() / places.len() as f64;
    let moved = |change: &Vector6<f64>, place: &Point3<f64>| {
        let turn = Rotation3::new(change.fixed_rows::<3>(0).into_owned());
        let around = place.coords - middle;
        Point3::from(middle + turn * around + change.fixed_rows::<3>(3))
    };
    // Each pixel error in usual errors. `None` behind the camera.
    let off = |change: &Vector6<f64>, number: usize| -> Option<[f64; 2]> {
        let seen = &sightings[number];
        let camera = model.cameras.get(seen.camera)?;
        let pixel = camera.project(&moved(change, &places[number]))?;
        let usual = PIXEL * seen.blur;
        Some([
            (pixel.x - seen.pixel[0]) / usual,
            (pixel.y - seen.pixel[1]) / usual,
        ])
    };
    let prior = Matrix6::from_diagonal(&Vector6::from_fn(|row, _| {
        let usual = if row < 3 { TURN } else { SHIFT * size };
        usual.powi(-2)
    }));
    let mut change = Vector6::zeros();
    let mut information = prior;
    let mut used = 0;
    // The first rounds weigh far sightings less; the last ones leave wrong ones out.
    for round in 0..2 * ROUNDS {
        let mut pull = -prior * change;
        information = prior;
        used = 0;
        for number in 0..sightings.len() {
            let Some(error) = off(&change, number) else {
                continue;
            };
            let far = error[0].hypot(error[1]);
            if round >= ROUNDS && far > WRONG {
                continue;
            }
            used += 1;
            let weight = (FAR / far.max(FAR)).min(1.0);
            const LITTLE: f64 = 1e-6;
            let mut slope = SMatrix::<f64, 2, 6>::zeros();
            for axis in 0..6 {
                let mut near = change;
                near[axis] += LITTLE;
                if let Some(there) = off(&near, number) {
                    slope[(0, axis)] = (there[0] - error[0]) / LITTLE;
                    slope[(1, axis)] = (there[1] - error[1]) / LITTLE;
                }
            }
            information += weight * slope.transpose() * slope;
            pull -= weight * slope.transpose() * nalgebra::Vector2::from(error);
        }
        change += information.cholesky()?.solve(&pull);
    }
    if used < FEWEST || used * 2 < sightings.len() {
        return None;
    }
    let tip_place = pose * tip.point;
    let place = moved(&change, &tip_place);
    let mut effect = DMatrix::zeros(3, 6);
    for axis in 0..6 {
        const LITTLE: f64 = 1e-6;
        let mut near = change;
        near[axis] += LITTLE;
        let way = (moved(&near, &tip_place) - place) / LITTLE;
        effect.set_column(axis, &DVector::from_column_slice(way.as_slice()));
    }
    let doubt = information.cholesky()?.inverse();
    let doubt = DMatrix::from_column_slice(6, 6, doubt.as_slice());
    let spread = (&effect * doubt * effect.transpose())
        .trace()
        .max(0.0)
        .sqrt();
    Some(Sighted {
        place,
        spread,
        used,
    })
}
