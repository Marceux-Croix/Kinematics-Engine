//! Facts from outside the pictures make a poorly seen machine better, and wrong facts do no harm.

mod common;

use common::{
    machine::{machine, part},
    outside::*,
    *,
};
use estimator::*;
use mechanism::JointKind::Rotating;
use rand::{RngExt, SeedableRng, rngs::StdRng};
use sim::ArmDesign;
use std::sync::LazyLock;

const NOISE: f64 = 0.5;
const JOINTS: usize = 5;

/// Few poses with small turns show the axes poorly.
fn small_moves(rng: &mut StdRng, joints: usize) -> Vec<Vec<f64>> {
    let mut moves = vec![];
    for joint in 0..joints {
        for step in [-0.25, -0.12, 0.12, 0.25] {
            let mut pose = vec![0.0; joints];
            pose[joint] = step;
            moves.push(pose);
        }
    }
    let mut mixed = || (0..joints).map(|_| rng.random_range(-0.25..0.25)).collect();
    moves.extend((0..8).map(|_| mixed()));
    moves
}

/// Shifts all points of each link together by up to `pixels`, in a way that depends smoothly on
/// its joint, as on a surface along which the tracker slips.
fn slip(case: &mut Case, seed: u64, pixels: f64) {
    let mut rng = StdRng::seed_from_u64(seed ^ 0x511F);
    let start = case.seen.motors[0].clone();
    for link in 1..=JOINTS {
        let angle: f64 = rng.random_range(0.0..std::f64::consts::TAU);
        let own = case.seen.tracks.iter_mut().zip(&case.true_links);
        for (track, _) in own.filter(|(_, on)| **on == link) {
            for (pose, pixel) in track.pixels.iter_mut().enumerate() {
                let turn = case.seen.motors[pose][link - 1] - start[link - 1];
                if let Some([x, y]) = pixel {
                    let by = pixels * (turn / 0.15).tanh();
                    (*x, *y) = (*x + by * angle.cos(), *y + by * angle.sin());
                }
            }
        }
    }
}

struct Learned {
    seed: u64,
    case: Case,
    fit: Fit,
}

impl Learned {
    /// Returns `None` when the pictures do not lead to an arm with all joints in order.
    fn new(design: ArmDesign, seed: u64, slipped: f64) -> Option<Self> {
        let mut case = watch_moves(design, seed, 1, NOISE, small_moves);
        slip(&mut case, seed, slipped);
        let fit = fit(&case.seen, &find_structure(&case.seen, NOISE), NOISE).ok()?;
        let in_order = (0..JOINTS).all(|motor| solved_joint(&fit, motor) == Some(motor));
        let fit = examine(&fit, &case.seen, NOISE);
        (in_order && fit.structure.parent == [None, Some(0), Some(1), Some(2), Some(3)])
            .then_some(Self { seed, case, fit })
    }

    fn with(&self, evidence: &OutsideEvidence) -> Assisted {
        refine_with(&self.fit, &self.case.seen, NOISE, evidence)
    }

    fn known(&self, fit: &Fit) -> usize {
        (0..JOINTS)
            .filter(|&joint| fit.doubt(joint).is_none())
            .count()
    }

    /// Prints the errors before and after, and returns both: the mean axis error of the last two
    /// joints in degrees, and the error of the tip in millimeters.
    fn compare(&self, name: &str, after: &Assisted) -> [[f64; 2]; 2] {
        let errors = |fit: &Fit| {
            let axes = axis_errors(&self.case, fit);
            let tip = tip_error(&self.case, self.seed, fit);
            println!(
                "{name} arm {}: axes {axes:.2?} deg, tip {tip:.1} mm, {} known",
                self.seed,
                self.known(fit)
            );
            let is_wrong = |joint: usize| fit.doubt(joint).is_none() && axes[joint] > 5.0;
            assert!(
                !(0..JOINTS).any(is_wrong),
                "a joint that counts as known is wrong"
            );
            [(axes[3] + axes[4]) / 2.0, tip]
        };
        let both = [errors(&self.fit), errors(&after.fit)];
        println!("   {}", told(&after.verdicts));
        both
    }
}

/// An arm of random size: joint 0 stands upright, joints 1 to 3 are parallel and square to it, and
/// joint 4 is square to joint 3 and meets it.
fn exact_arm(seed: u64) -> ArmDesign {
    let mut rng = StdRng::seed_from_u64(seed ^ 0xE3AC);
    let mut length = || rng.random_range(0.07..0.14);
    let [a, b, c, d] = [length(), length(), length(), 0.5 * length()];
    let parts = [
        part(0, Rotating, [0.0, 0.0, 0.03], [0.0, 0.0, 1.0], a),
        part(1, Rotating, [0.0, 0.0, a], [0.0, 1.0, 0.0], b),
        part(2, Rotating, [0.0, 0.0, b], [0.0, 1.0, 0.0], c),
        part(3, Rotating, [0.0, 0.0, c], [0.0, 1.0, 0.0], d),
        part(4, Rotating, [0.0, 0.0, d], [0.0, 0.0, 1.0], 0.06),
    ];
    let own = |joint: usize| (joint, joint, 1.0);
    machine(&parts, &[0, 1, 2, 3, 4].map(own))
}

fn true_relations() -> OutsideEvidence {
    use RelationKind::*;
    let relations = [
        ([0, 1], RightAngle),
        ([1, 2], Parallel),
        ([2, 3], Parallel),
        ([3, 4], RightAngle),
        ([3, 4], Meeting),
    ];
    OutsideEvidence {
        relations: relations
            .map(|(joints, kind)| AxisRelation::new(joints, kind))
            .to_vec(),
        ..Default::default()
    }
}

/// The verdicts in a short form.
fn told(verdicts: &Verdicts) -> String {
    let all = [
        &verdicts.lengths,
        &verdicts.marks,
        &verdicts.surfaces,
        &verdicts.relations,
    ];
    let one = |verdict: &Verdict| match verdict {
        Verdict::Fits { misfit, left_out } => format!("fits {:.4} {left_out:?}", misfit.amount),
        Verdict::DoesNotFit(misfit) => format!("WRONG {:.4}", misfit.amount),
        Verdict::Unsettles(misfit) => format!("UNSETTLES {:.4}", misfit.amount),
        Verdict::Unusable(why) => why.clone(),
    };
    let all: Vec<String> = all.into_iter().flatten().map(one).collect();
    all.join(", ")
}

/// Ten arms of random size, learned from pictures in which the points of each link slip together
/// by up to one pixel. They are learned once for all tests.
static ARMS: LazyLock<Vec<Learned>> = LazyLock::new(|| {
    let learned = |seed| Learned::new(exact_arm(seed), seed, 1.0);
    (0..10).filter_map(learned).collect()
});

/// Prints the median errors, and returns them in the form `[before, after]`.
fn medians(name: &str, all: &[[[f64; 2]; 2]]) -> [[f64; 2]; 2] {
    let of = |when: usize, what: usize| median(all.iter().map(|one| one[when][what]).collect());
    let both = [0, 1].map(|when| [0, 1].map(|what| of(when, what)));
    println!(
        "SUM {name}: {} arms, [axis deg, tip mm] before and after {both:.2?}",
        all.len()
    );
    both
}

/// Lengths between the parallel axes of `exact_arm` with an error of 0.5 mm.
fn lengths(arm: &Learned, count: usize) -> OutsideEvidence {
    let mut rng = StdRng::seed_from_u64(arm.seed);
    let pairs = [[1, 2], [2, 3], [1, 3]].into_iter().take(count);
    OutsideEvidence {
        lengths: pairs
            .map(|pair| ruler(&arm.case, pair, 0.5, &mut rng))
            .collect(),
        ..Default::default()
    }
}

fn mark(arm: &Learned) -> OutsideEvidence {
    OutsideEvidence {
        marks: vec![touch_mark(&arm.case, 5, 1.0, arm.seed)],
        ..lengths(arm, 1)
    }
}

fn table(arm: &Learned, heights: &[f64]) -> OutsideEvidence {
    OutsideEvidence {
        surfaces: vec![touch_table(&arm.case, heights, 1.0, arm.seed)],
        ..lengths(arm, 1)
    }
}

type Collect<'a> = &'a dyn Fn(&Learned) -> OutsideEvidence;

/// Returns the median errors before and after, over all arms.
fn helped(name: &str, evidence: Collect) -> [[f64; 2]; 2] {
    let compared = |arm: &Learned| arm.compare(name, &arm.with(&evidence(arm)));
    medians(name, &ARMS.iter().map(compared).collect::<Vec<_>>())
}

#[test]
fn measured_lengths_do_no_harm() {
    let [before, after] = helped("lengths", &|arm| lengths(arm, 3));
    assert!(after[1] < 1.05 * before[1] && after[0] < 1.1 * before[0]);
}

#[test]
fn a_touched_mark_helps() {
    let [before, after] = helped("mark", &mark);
    assert!(after[0] < 0.85 * before[0]);
}

#[test]
fn a_touched_table_helps() {
    let [before, after] = helped("table", &|arm| table(arm, &[0.0; 24]));
    assert!(after[0] < 0.85 * before[0]);
}

#[test]
fn true_relations_help() {
    let [before, after] = helped("relations", &|_| true_relations());
    assert!(after[0] < 0.6 * before[0] && after[1] < before[1]);
}

#[test]
fn one_length_changes_only_the_scale_and_no_fact_changes_nothing() {
    let arm = &ARMS[0];
    let plain = examine(&arm.fit, &arm.case.seen, NOISE);
    let none = arm.with(&OutsideEvidence::default());
    assert_eq!(format!("{:?}", none.fit), format!("{plain:?}"));
    assert!(none.scale.is_none());
    let one = arm.with(&lengths(arm, 1));
    assert_eq!(format!("{:?}", one.fit), format!("{plain:?}"));
    let share = one.scale.unwrap().millimeters_per_unit / true_scale(&arm.case, &plain);
    println!("scale x{share:.3}, {:?}", one.scale);
    assert!((share - 1.0).abs() < 0.15);
}

/// Checks that a wrong fact is reported and leaves the answer about as good as before.
fn do_no_harm(name: &str, evidence: Collect, is_reported: fn(&Verdicts) -> bool) {
    for arm in &ARMS[..4] {
        let after = arm.with(&evidence(arm));
        let [before, now] = arm.compare(name, &after);
        assert!(is_reported(&after.verdicts), "{name}: {:?}", after.verdicts);
        assert!(
            now[0] < before[0] + 0.7 && now[1] < 1.3 * before[1],
            "{name}"
        );
    }
}

#[test]
fn a_wrong_length_is_reported() {
    let evidence = |arm: &Learned| {
        let mut evidence = lengths(arm, 3);
        evidence.lengths[1].millimeters *= 1.1;
        evidence
    };
    do_no_harm("wrong length", &evidence, |verdicts| {
        !matches!(verdicts.lengths[1], Verdict::Fits { .. })
    });
}

#[test]
fn a_wrong_mark_is_reported() {
    let evidence = |arm: &Learned| {
        let mut evidence = mark(arm);
        // Two of the five touches were on another mark.
        let other = touch_mark(&arm.case, 2, 1.0, arm.seed + 100);
        evidence.marks[0].touches[..2].clone_from_slice(&other.touches);
        evidence
    };
    do_no_harm("wrong mark", &evidence, |verdicts| {
        !matches!(verdicts.marks[0], Verdict::Fits { .. })
    });
}

/// When the pictures are too poor, the whole table is left out.
#[test]
fn one_wrong_contact_of_many_is_left_out() {
    let evidence = |arm: &Learned| {
        let mut heights = [0.0; 24];
        heights[5] = 20.0;
        table(arm, &heights)
    };
    let mut found = 0;
    for arm in &ARMS[..4] {
        let after = arm.with(&evidence(arm));
        arm.compare("wrong contact", &after);
        if let Verdict::Fits { left_out, .. } = &after.verdicts.surfaces[0] {
            assert_eq!(*left_out, [5]);
            found += 1;
        }
    }
    assert!(found >= 3, "found in only {found} of 4 arms");
}

#[test]
fn a_wrong_relation_is_reported() {
    let evidence = |_: &Learned| {
        let mut evidence = true_relations();
        evidence
            .relations
            .push(AxisRelation::new([1, 4], RelationKind::Parallel));
        evidence
    };
    do_no_harm("wrong relation", &evidence, |verdicts| {
        let fits = |verdict: &Verdict| matches!(verdict, Verdict::Fits { .. });
        verdicts.relations[..5].iter().all(fits)
            && matches!(verdicts.relations[5], Verdict::DoesNotFit(_))
    });
}
