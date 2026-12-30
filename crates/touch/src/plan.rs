//! Chooses the positions above the surface from which the tip goes down.
//!
//! Many random positions are tried. One stays when the tip is the lowest part all the way down,
//! nothing touches there, and the motors can lower the tip straight. From these, the ones that
//! together tell the most about the axes are taken one after another.

use crate::{
    machine::Machine,
    worth::{Knowledge, row},
};
use motion::ContactChecker;
use nalgebra::{Point3, Vector3};
use rand::{RngExt, SeedableRng, rngs::StdRng};

/// Random positions that are tried, and good ones that are enough.
const TRIES: usize = 6000;
const ENOUGH: usize = 250;
/// Two contacts are at least this far apart, as a share of the size of the machine.
const APART: f64 = 0.04;
/// The largest angle (radians, 25 degrees) of an approach from the middle one, as the tip sees it.
/// A real tip is not a point. From very different directions, another spot of it touches first.
const CONE: f64 = 0.44;
/// The tip must rise by at least this for one radian of the motors together, as a share of the size.
/// With less, the motors press hard on the surface before they feel it.
const RISE: f64 = 0.45;
/// The way down is checked in steps of this share of the room under the other parts.
const STEP: f64 = 0.7;

/// Heights of the tip in the model, for one plan.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Heights {
    /// Where the way down begins.
    pub hover: f64,
    /// Where the surface is expected.
    pub surface: f64,
    /// Where the way down ends when nothing was met.
    pub deepest: f64,
    /// Above this height nothing is around the machine.
    pub free: f64,
    /// Space to keep between the surface and all parts but the tip.
    pub room: f64,
}

/// One planned contact.
#[derive(Clone, Debug)]
pub(crate) struct Approach {
    /// Joint positions above the surface.
    pub hover: Vec<f64>,
    /// Place of the tip where the surface is expected, and the way up as the tip sees it there.
    pub place: Point3<f64>,
    pub up: Vector3<f64>,
    /// Lowest height to which the tip can go straight down.
    lowest: f64,
    row: nalgebra::DVector<f64>,
}

/// Returns up to `count` positions, in an order with short ways. `sizes` holds the size of the
/// machine and the usual error of a contact.
pub(crate) fn plan(
    machine: &Machine,
    checker: &ContactChecker,
    heights: Heights,
    count: usize,
    sizes: [f64; 2],
) -> Vec<Approach> {
    let mut found = candidates(machine, checker, heights, sizes);
    found.retain(|one| one.lowest <= heights.deepest);
    in_short_order(choose(found, count, APART * sizes[0]))
}

/// Returns up to `count` positions apart from each other, those with the longest way down first.
/// They serve to find a surface whose height is not known.
pub(crate) fn plan_first(
    machine: &Machine,
    checker: &ContactChecker,
    heights: Heights,
    count: usize,
    sizes: [f64; 2],
) -> Vec<Approach> {
    let mut found = candidates(machine, checker, heights, sizes);
    // A tip that never comes below the places that are free anyway cannot find a surface.
    found.retain(|one| one.lowest < heights.free - heights.room);
    found.sort_by(|a, b| a.lowest.total_cmp(&b.lowest));
    let mut chosen: Vec<Approach> = vec![];
    for one in found {
        let mut others = chosen.iter();
        if others.all(|other| (other.place - one.place).norm() > APART * sizes[0]) {
            chosen.push(one);
        }
    }
    chosen.truncate(count);
    chosen
}

/// Returns positions above the surface in which the machine is free and the tip the lowest part.
fn candidates(
    machine: &Machine,
    checker: &ContactChecker,
    heights: Heights,
    sizes: [f64; 2],
) -> Vec<Approach> {
    let mut rng = StdRng::seed_from_u64(3);
    let zero = vec![0.0; machine.ranges.len()];
    let mut found = vec![];
    for _ in 0..TRIES {
        let any = machine.ranges.iter().map(|[low, high]| match low < high {
            true => rng.random_range(*low..*high),
            false => *low,
        });
        let any = machine.drives.possible(&zero, &any.collect::<Vec<_>>());
        found.extend(approach(machine, checker, heights, &any, sizes));
        if found.len() == ENOUGH {
            break;
        }
    }
    found
}

/// Returns the contact near a position, when the machine can make it.
fn approach(
    machine: &Machine,
    checker: &ContactChecker,
    heights: Heights,
    near: &[f64],
    [size, error]: [f64; 2],
) -> Option<Approach> {
    let hover = machine.at_height(near, heights.hover, 1e-3 * size)?;
    let is_lowest = |joints: &[f64]| machine.is_tip_lowest(joints, heights.room, heights.free);
    if !is_lowest(&hover) || !checker.is_free(&hover) {
        return None;
    }
    let step = -STEP * heights.room;
    let mut joints = hover.clone();
    let mut contact = hover.clone();
    while machine.height(&joints) > heights.deepest {
        let Some(next) = machine.raised(&joints, step).filter(|next| is_lowest(next)) else {
            break;
        };
        joints = next;
        let nearer = |pose: &[f64]| (machine.height(pose) - heights.surface).abs();
        if nearer(&joints) < nearer(&contact) {
            contact.clone_from(&joints);
        }
    }
    let rise = machine.rise(&machine.motors(&contact));
    if rise.iter().map(|rise| rise * rise).sum::<f64>().sqrt() < RISE * size {
        return None;
    }
    Some(Approach {
        place: machine.place(&contact)?,
        up: machine.direction(&contact),
        lowest: machine.height(&joints),
        row: row(machine, &contact, size, error),
        hover,
    })
}

/// Takes the contacts that tell the most together. All of them come from directions inside one
/// cone, the one with the most possible contacts.
fn choose(mut all: Vec<Approach>, count: usize, apart: f64) -> Vec<Approach> {
    let near = |middle: &Vector3<f64>, one: &Approach| middle.angle(&one.up) < CONE;
    let inside = |middle: &Vector3<f64>| all.iter().filter(|one| near(middle, one)).count();
    let Some(middle) = all.iter().map(|one| one.up).max_by_key(|up| inside(up)) else {
        return vec![];
    };
    all.retain(|one| near(&middle, one));
    let mut known = Knowledge::new(all[0].row.len());
    let mut chosen: Vec<Approach> = vec![];
    while chosen.len() < count {
        let best = (0..all.len())
            .max_by(|&a, &b| known.gain(&all[a].row).total_cmp(&known.gain(&all[b].row)));
        let Some(best) = best else {
            break;
        };
        let best = all.swap_remove(best);
        known.add(&best.row);
        all.retain(|one| (one.place - best.place).norm() > apart);
        chosen.push(best);
    }
    chosen
}

/// Goes from each position to the nearest one that is left.
fn in_short_order(mut rest: Vec<Approach>) -> Vec<Approach> {
    let mut ordered: Vec<Approach> = vec![];
    while !rest.is_empty() {
        let way = |one: &Approach| {
            let from = ordered.last().map(|last| &last.hover);
            let turns = from
                .into_iter()
                .flat_map(|from| from.iter().zip(&one.hover));
            turns.map(|(a, b)| (a - b).abs()).fold(0.0, f64::max)
        };
        let nearest = (0..rest.len()).min_by(|&a, &b| way(&rest[a]).total_cmp(&way(&rest[b])));
        ordered.push(rest.swap_remove(nearest.expect("one is left")));
    }
    ordered
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::machine::tests::with_machine;
    use motion::Surroundings;

    #[test]
    fn planned_contacts_are_apart_tilted_and_have_the_tip_lowest() {
        with_machine(|machine| {
            let around = Surroundings {
                table: Some(-0.012),
                ..Default::default()
            };
            let checker = ContactChecker::new(machine.model, &around, 0.01);
            let heights = Heights {
                hover: 0.022,
                surface: 0.0,
                deepest: -0.02,
                free: 0.5,
                room: 0.01,
            };
            let all = plan(machine, &checker, heights, 12, [0.44, 0.002]);
            assert_eq!(all.len(), 12);
            let angles = all
                .iter()
                .flat_map(|a| all.iter().map(|b| a.up.angle(&b.up)));
            let widest = angles.fold(0.0, f64::max).to_degrees();
            assert!((15.0..=50.1).contains(&widest), "{widest}");
            for (number, one) in all.iter().enumerate() {
                assert!(checker.is_free(&one.hover));
                assert!(machine.is_tip_lowest(&one.hover, 0.01, 0.5));
                assert!((machine.height(&one.hover) - 0.022).abs() < 1e-3);
                let mut others = all[..number].iter();
                assert!(others.all(|other| (other.place - one.place).norm() > 0.017));
            }
        });
    }

    #[test]
    fn there_is_no_plan_where_the_tip_cannot_go() {
        with_machine(|machine| {
            let around = Surroundings::default();
            let checker = ContactChecker::new(machine.model, &around, 0.01);
            let heights = Heights {
                hover: 1.5,
                surface: 1.4,
                deepest: 1.3,
                free: 2.0,
                room: 0.01,
            };
            assert!(plan(machine, &checker, heights, 5, [0.44, 0.002]).is_empty());
        });
    }
}
