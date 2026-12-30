//! Tells whether something about the parts of a linkage is still not explained.
//!
//! An answer can have a small pixel error and still be wrong, because the lens and the axis can
//! hide a wrong crank. So each part is also calculated on its own, and points that no part
//! explains are searched for parts that were missed.

use crate::{
    Fit,
    bodies::Scene,
    cameras::put_back,
    linkage_parts::{MOST_LEFT_OUT, Parts},
    own_motion::strayed,
    settle_linkage::with_columns,
};

/// What one camera shows of the parts.
pub(crate) struct Look<'a> {
    /// The number of the camera in the answer.
    pub camera: usize,
    /// The parts, as this camera shows them alone. In their data this camera comes first.
    pub parts: Parts<'a>,
    /// The points that this camera saw and the motor moves.
    pub own: &'a [usize],
}

/// Returns whether too many points are left over, some of them still move together, or a part
/// of the answer is only a guess.
pub(crate) fn has_unknown_part(fit: &Fit, looks: &[Look]) -> bool {
    let links = looks
        .first()
        .map_or(vec![], |look| linkage_of(fit, look.parts.scene.joint));
    looks.iter().any(|look| look.parts.has_more(fit, look.own))
        || links.iter().any(|link| is_guessed(fit, *link, looks))
}

/// Returns the joints of the linkage: all with the same motors as `joint`, itself included, and
/// all passive ones.
fn linkage_of(fit: &Fit, joint: usize) -> Vec<usize> {
    let drives = &fit.structure.drives;
    let with_it = |&other: &usize| fit.is_passive(other) || drives[other] == drives[joint];
    (0..fit.screws.len()).filter(with_it).collect()
}

/// Returns whether no camera shows the part with enough points, or some camera shows that it
/// turns differently from what the machine says. This finds a wrong crank: its axis and its
/// lens do not suit the other parts.
fn is_guessed(fit: &Fit, link: usize, looks: &[Look]) -> bool {
    let turns = looks.iter().filter_map(|look| agrees(fit, link, look));
    let agree: Vec<bool> = turns.collect();
    agree.is_empty() || agree.contains(&false)
}

/// Returns whether a part turns in the pictures of one camera as the machine says. `None` when
/// the camera shows too little of it.
fn agrees(fit: &Fit, link: usize, look: &Look) -> Option<bool> {
    let scene: &Scene = &look.parts.scene;
    let fit = put_back(fit.clone(), look.camera);
    let turn = strayed(&fit, &with_columns(scene.seen, &fit), scene, link)?;
    Some(turn.by <= turn.allowed)
}

/// Returns whether the machine explains most points that the camera saw, and no part turns
/// differently in its pictures.
pub(crate) fn suits(fit: &Fit, look: &Look) -> bool {
    let used = look.own.iter().filter(|&&track| fit.uses(track)).count();
    let links = linkage_of(fit, look.parts.scene.joint);
    used as f64 >= (1.0 - MOST_LEFT_OUT) * look.own.len() as f64
        && links
            .iter()
            .all(|link| agrees(fit, *link, look) != Some(false))
}
