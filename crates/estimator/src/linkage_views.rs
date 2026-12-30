//! Learns a linkage with one camera or with several.
//!
//! What goes in: the observations, and the points that one motor moves. What comes out:
//! machines with a closed ring or with gears, the best first, in the frame of the first camera.
//! Each camera first learns the machine alone. Then each camera leads once, the others join its
//! answer, and the machine is solved with the points of all cameras. A camera whose points the
//! machine does not explain is left out.

use crate::{
    Fit, Observations, Structure,
    bodies::group_of_link,
    cameras::{put_back, swapped, with_first},
    linkage_check::{Look, suits},
    linkage_contest::Contest,
    linkage_parts::Parts,
    linkage_search::{Answer, answers, thinned, with_all},
    mirror::mirrored,
    parallel::side_by_side,
    second_view::{Shown, join_view},
    settle_linkage::with_columns,
};

/// The data as one camera needs it. In `seen`, `few` and `few_single` this camera is the first
/// one.
pub(crate) struct Eye {
    /// The number of this camera in the original data.
    camera: usize,
    /// The joint whose motor moves the linkage.
    joint: usize,
    /// All poses.
    seen: Observations,
    /// A few poses, which are enough to find the first machines.
    few: Observations,
    /// A few poses from the data in which each motor moves alone. They are enough to find the
    /// parts.
    few_single: Observations,
    /// The points that this camera saw and the motor moves.
    own: Vec<usize>,
}

impl Eye {
    /// Prepares the data for one camera. `single` has poses in which each joint moves alone,
    /// and `own` are the points of all cameras that the motor moves.
    pub fn new(
        [seen, single]: [&Observations; 2],
        camera: usize,
        joint: usize,
        own: &[usize],
    ) -> Self {
        let of_camera = |track: &usize| seen.tracks[*track].camera == camera;
        let [seen, single] = [seen, single].map(|data| with_first(data, camera));
        Self {
            camera,
            joint,
            few: thinned(&seen, joint),
            few_single: thinned(&single, joint),
            own: own.iter().copied().filter(of_camera).collect(),
            seen,
        }
    }
}

/// What one camera learned alone.
struct Learned<'a> {
    eye: &'a Eye,
    /// Best first.
    answers: Vec<Answer<'a>>,
    /// All parts that were tried.
    parts: Vec<Parts<'a>>,
}

/// A machine with its error, in the frame of the first camera, and the cameras whose points it
/// explains.
struct Machine {
    cost: f64,
    fit: Fit,
    cameras: Vec<usize>,
}

/// Returns the machines with their errors, best first, in the frame of the first camera, and
/// the parts that each camera shows. All returned machines explain the points of the same
/// cameras, so their errors can be compared. `blank` holds what is known of the lens and of the
/// other joints.
pub(crate) fn machines<'a>(
    eyes: &'a [Eye],
    structure: &Structure,
    blank: &Fit,
    noise: f64,
) -> (Vec<(f64, Fit)>, Vec<Look<'a>>) {
    let alone = |eye: &&'a Eye| -> Learned<'a> {
        let blank = put_back(blank.clone(), eye.camera);
        let data = [&eye.seen, &eye.few, &eye.few_single];
        let (answers, parts) = answers(data, eye.joint, &eye.own, structure, &blank, noise);
        Learned {
            eye,
            answers,
            parts,
        }
    };
    let found = side_by_side(&eyes.iter().collect::<Vec<_>>(), alone);
    // A camera that sees too little cannot help, but the others still can.
    let can_help: Vec<&Learned> = found.iter().filter(|own| !own.answers.is_empty()).collect();
    let mut machines = match can_help[..] {
        [_, _, ..] => joined(&can_help, noise),
        _ => vec![],
    };
    let most = machines.iter().map(|machine| machine.cameras.len()).max();
    if most.is_none_or(|most| most < 2) {
        // When no machine explains the points of two cameras, the answer of one camera counts:
        // the one that explains the most points.
        let explained = |learned: &&&Learned| {
            let fit = &learned.answers[0].fit;
            let own = learned.eye.own.iter();
            own.filter(|&&track| fit.uses(track)).count()
        };
        let own = can_help.iter().rev().max_by_key(explained).map(|learned| {
            learned.answers.iter().map(|answer| Machine {
                cost: answer.cost,
                fit: put_back(answer.fit.clone(), learned.eye.camera),
                cameras: vec![learned.eye.camera],
            })
        });
        machines = own.into_iter().flatten().collect();
    }
    machines.sort_by(|a, b| {
        let cameras = b.cameras.len().cmp(&a.cameras.len());
        cameras.then(a.cost.total_cmp(&b.cost))
    });
    let cameras = machines.first().map_or(vec![], |best| best.cameras.clone());
    machines.retain(|machine| machine.cameras == cameras);
    let looks = can_help
        .iter()
        .filter(|own| cameras.contains(&own.eye.camera));
    let looks = looks.map(|learned| Look {
        camera: learned.eye.camera,
        parts: learned.answers[0].parts.clone(),
        own: &learned.eye.own,
    });
    let machines = machines.into_iter().map(|own| (own.cost, own.fit));
    (machines.collect(), looks.collect())
}

/// Returns the best answer with a closed ring and the best one with gears.
fn best_of_kinds<'a, 'b>(answers: &'b [Answer<'a>]) -> impl Iterator<Item = &'b Answer<'a>> {
    let kind = |closed: bool| {
        let mut answers = answers.iter();
        answers.find(move |answer| answer.fit.pins.is_empty() != closed)
    };
    [true, false].into_iter().filter_map(kind)
}

/// Lets each camera lead once with each kind of machine, and lets the others join it. A camera
/// joins only when the machine explains most of its points and suits the turns of its parts.
/// One that sees the plane of the machine from its edge may show the parts so poorly that
/// nothing fits them.
fn joined(found: &[&Learned], noise: f64) -> Vec<Machine> {
    let of_lead = |lead: usize| best_of_kinds(&found[lead].answers).map(move |a| (lead, a));
    let starts: Vec<(usize, &Answer)> = (0..found.len()).flat_map(of_lead).collect();
    let with_others = |(lead, start): &(usize, &Answer)| -> Machine {
        let eye = found[*lead].eye;
        let links = start.parts.links(&start.fit);
        let mut fit = start.fit.clone();
        let mut own = eye.own.clone();
        let mut cameras = vec![eye.camera];
        for other in (0..found.len()).filter(|at| at != lead) {
            let theirs = found[other].eye;
            let camera = swapped(theirs.camera, eye.camera);
            let ours = shown(&fit, eye, &links, &start.parts);
            let joins: Vec<Fit> = views(found[other])
                .iter()
                .filter_map(|theirs| join_view(&fit, &links, &ours, theirs, &eye.few, camera))
                .collect();
            let both: Vec<usize> = own.iter().chain(&theirs.own).copied().collect();
            let contest = Contest {
                seen: &eye.few,
                parts: start.parts.clone(),
                own: &both,
                noise,
            };
            let solved = side_by_side(&joins, |fit| contest.solve(fit)).into_iter();
            let best = solved.min_by(|a, b| a.0.total_cmp(&b.0));
            let look = Look {
                camera,
                parts: found[other].answers[0].parts.clone(),
                own: &theirs.own,
            };
            if let Some((_, best)) = best.filter(|(_, fit)| suits(fit, &look)) {
                (fit, own) = (best, both);
                cameras.push(theirs.camera);
            }
        }
        cameras.sort_unstable();
        let answer = with_all(fit, &eye.seen, &start.parts, noise);
        Machine {
            cost: answer.cost,
            fit: put_back(answer.fit, eye.camera),
            cameras,
        }
    };
    side_by_side(&starts, with_others)
}

/// Returns every way in which a camera sees the parts: in its answers, in these with near and
/// far swapped, and as the parts were first found.
fn views(learned: &Learned) -> Vec<Shown> {
    let eye = learned.eye;
    let in_answers = best_of_kinds(&learned.answers).flat_map(|answer| {
        let twin = mirrored(&answer.fit, eye.joint);
        let fits = twin.into_iter().chain([answer.fit.clone()]);
        fits.map(|fit| shown(&fit, eye, &answer.parts.links(&fit), &answer.parts))
    });
    let as_found = learned.parts.iter().map(|parts| Shown {
        lens: parts.crank.lenses[0],
        axis: parts.crank.screws[eye.joint],
        parts: parts.with_crank(),
    });
    in_answers.chain(as_found).collect()
}

/// Returns the parts of an answer as the camera of `eye` sees them. `links` are the joints of
/// the linkage.
fn shown(fit: &Fit, eye: &Eye, links: &[usize], parts: &Parts) -> Shown {
    let data = with_columns(&eye.few_single, fit);
    let poses = &parts.scene.poses;
    let group = |&link: &usize| group_of_link(fit, &data, poses, eye.joint, link);
    Shown {
        lens: fit.lenses[0],
        axis: fit.screws[eye.joint],
        parts: links.iter().map(group).collect(),
    }
}
