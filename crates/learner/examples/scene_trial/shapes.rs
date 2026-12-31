//! Builds the solid shapes from the pictures of a learning run and compares them with the true
//! parts. Works only when the variable `SHAPES` names a folder. The learned model goes there.

use super::{
    true_places::{Run, TruePlaces, in_meters},
    truth::{
        judge::{Fit, Verdict, judge},
        learned::Model,
        saved::Saved,
        touch::Touch,
    },
};
use body::{Album, Body, attach, bodies, outlines};
use estimator::to_mechanism;
use learner::Rest;
use mechanism::JointId;
use nalgebra::Point3;
use sim::Mesh;
use std::{collections::BTreeMap, env, path::PathBuf, sync::Arc, time::Instant};

/// The pictures of each view while the machine rested.
pub struct Shapes {
    folder: PathBuf,
    albums: BTreeMap<usize, Album>,
}

impl Shapes {
    /// `None` when the variable `SHAPES` is not set.
    pub fn asked() -> Option<Self> {
        Some(Self {
            folder: env::var_os("SHAPES")?.into(),
            albums: BTreeMap::new(),
        })
    }

    pub fn hear(&mut self, news: Rest) {
        match news {
            Rest::Seen {
                view,
                motors,
                picture,
            } => self.album(view).add(picture, motors),
            Rest::Moved { view, pictures } | Rest::Dropped { view, pictures } => {
                self.album(view).drop_newest(pictures);
            }
            // The motors of this trial measure their positions.
            Rest::Counted { .. } => {}
        }
    }

    fn album(&mut self, view: usize) -> &mut Album {
        let new = || Album::new(view);
        self.albums.entry(view).or_insert_with(new)
    }

    /// Prints one line for each part and one for all, and keeps the model. `start` has the true
    /// joint positions in the first picture.
    pub fn compare(&self, run: &Run, start: &[f64], arm: &str, name: &str) {
        let begun = Instant::now();
        let design = run.world.design();
        let names = design.mechanism.actuators.iter();
        let names: Vec<_> = names.map(|actuator| actuator.address.clone()).collect();
        let mut saved = Saved {
            arm: arm.into(),
            start: start.to_vec(),
            motors: run.seen.motors[0].clone(),
            model: to_mechanism(run.fit, run.seen, &names),
            visited: vec![],
        };
        let model = &saved.model;
        let joints = |motors: &[f64]| -> Vec<f64> {
            let motor = |address: &_| Some(motors[names.iter().position(|n| n == address)?]);
            (0..model.joints.len())
                .map(|joint| model.actuation.joint_position(JointId(joint), motor))
                .map(Option::unwrap_or_default)
                .collect()
        };
        let visited: Vec<_> = run.seen.motors.iter().map(|at| joints(at)).collect();
        let sights: Vec<_> = self
            .albums
            .values()
            .flat_map(|album| outlines(model, &album.with_positions(joints)))
            .collect();
        let found = bodies(model, &sights).expect("a learned model is valid");
        let seconds = begun.elapsed().as_secs_f64();
        saved.visited = visited;

        let mesh = design.mesh.as_ref().expect("an arm with a mesh");
        let touch = Touch::new(&design.mechanism, mesh);
        let truly = run.seen.motors.iter();
        let touching = truly
            .map(|at| touch.pairs_at(&saved.to_true(&design.mechanism, at)))
            .filter(|pairs| !pairs.is_empty())
            .count();
        println!(
            "{name}: {} visited positions, parts truly touch at {touching}; shapes {seconds:.0} s",
            run.seen.motors.len()
        );
        self.print(run, &saved, &found, name);
        attach(&mut saved.model, found);
        saved.write(&self.folder.join(format!("{name}.json")));
    }

    fn print(&self, run: &Run, saved: &Saved, found: &[Body], name: &str) {
        let design = run.world.design();
        let mesh = design.mesh.as_ref().expect("an arm with a mesh");
        let places = TruePlaces::find(run, saved);
        let none = |link: usize| places.links[link].is_none();
        // The true parts in the order of the learned ones.
        let of_link = |link: &Option<super::true_places::Match>| {
            let facets = link.as_ref().map(|found| mesh.0[found.link].clone());
            facets.unwrap_or_default()
        };
        let ordered = Mesh(Arc::new(places.links.iter().map(of_link).collect()));
        let truth = places.links.iter().map(|link| {
            let truth = link.iter().flat_map(|found| found.truth.clone());
            truth.collect()
        });
        let model = Model {
            mechanism: in_meters(&saved.model, &places),
            truth: truth.collect(),
        };
        let mut scaled = found.to_vec();
        for body in &mut scaled {
            if none(body.link) {
                body.surface = Default::default();
            }
            grow(body, places.unit);
        }
        let verdicts = judge(&ordered, &model, &scaled, design.reach());
        for v in &verdicts {
            let matched = places.links[v.link].as_ref().expect("only matched parts");
            println!(
                "{name}: part {} is {} by {} | {} | seen {:.0}",
                v.link,
                matched.link,
                match matched.apart {
                    Some(apart) => {
                        let count = matched.learned.len();
                        format!("{count} points, first picture {:.1} away", 100.0 * apart)
                    }
                    None => "the first picture".into(),
                },
                show([v.surface, v.cover, v.today]),
                100.0 * v.seen
            );
        }
        if !verdicts.is_empty() {
            println!(
                "{name}: all {} | {}",
                verdicts.len(),
                show(means(&verdicts))
            );
        }
    }
}

/// Changes the unit of length of a shape.
fn grow(body: &mut Body, unit: f64) {
    let grown = |place: &mut Point3<f64>| *place *= unit;
    body.surface.corners.iter_mut().for_each(grown);
    for (start, end, radius) in &mut body.cover {
        grown(start);
        grown(end);
        *radius *= unit;
    }
}

/// The means over all parts, for the surface, its capsules and the bars.
fn means(verdicts: &[Verdict]) -> [Fit; 3] {
    let picks: [fn(&Verdict) -> Fit; 3] = [|v| v.surface, |v| v.cover, |v| v.today];
    picks.map(|pick| {
        let mean = |value: &dyn Fn(Fit) -> f64| {
            verdicts.iter().map(|v| value(pick(v))).sum::<f64>() / verdicts.len() as f64
        };
        Fit {
            inside: mean(&|fit| fit.inside),
            sticks_out: mean(&|fit| fit.sticks_out),
            away: [mean(&|fit| fit.away[0]), mean(&|fit| fit.away[1])],
        }
    })
}

/// For each shape in percent: the share inside, how far the truth sticks out (99%), and the
/// median and the 95% value of the distance.
fn show(fits: [Fit; 3]) -> String {
    let one = |fit: Fit| {
        let [median, most] = fit.away.map(|away| 100.0 * away);
        let [inside, out] = [fit.inside, fit.sticks_out].map(|share| 100.0 * share);
        format!("{inside:.1} {out:.1} {median:.1} {most:.1}")
    };
    fits.map(one).join(" | ")
}
