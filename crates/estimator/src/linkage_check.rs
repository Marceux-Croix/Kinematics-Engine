//! Tells whether something about the parts of a linkage is still not explained.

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
    pub camera: usize,
    pub parts: Parts<'a>,
    /// The points that this camera saw and the motor moves.
    pub own: &'a [usize],
}

/// Whether points are left over that still move together, or a part of the answer is a guess.
pub(crate) fn has_unknown_part(fit: &Fit, looks: &[Look]) -> bool {
    let links = looks
        .first()
        .map_or(vec![], |look| linkage_of(fit, look.parts.scene.joint));
    looks.iter().any(|look| look.parts.has_more(fit, look.own))
        || links.iter().any(|link| is_guessed(fit, *link, looks))
}

/// The joint with the motor, and all joints that turn with it.
fn linkage_of(fit: &Fit, joint: usize) -> Vec<usize> {
    let drives = &fit.structure.drives;
    let with_it = |&other: &usize| fit.is_passive(other) || drives[other] == drives[joint];
    (0..fit.screws.len()).filter(with_it).collect()
}

/// Whether no camera shows the part with enough points, or one shows that it turns otherwise
/// than the machine says. A wrong crank shows itself here, because its axis and its lens suit no
/// other part.
fn is_guessed(fit: &Fit, link: usize, looks: &[Look]) -> bool {
    let turns = looks.iter().filter_map(|look| agrees(fit, link, look));
    let agree: Vec<bool> = turns.collect();
    agree.is_empty() || agree.contains(&false)
}

/// Whether a part turns in the pictures of one camera as the machine says. `None` when the camera
/// shows too little of it.
fn agrees(fit: &Fit, link: usize, look: &Look) -> Option<bool> {
    let scene: &Scene = &look.parts.scene;
    let fit = put_back(fit.clone(), look.camera);
    let turn = strayed(&fit, &with_columns(scene.seen, &fit), scene, link)?;
    Some(turn.by <= turn.allowed)
}

/// Whether the machine explains most points that the camera saw, and no part turns otherwise
/// there.
pub(crate) fn suits(fit: &Fit, look: &Look) -> bool {
    let used = look.own.iter().filter(|&&track| fit.uses(track)).count();
    let links = linkage_of(fit, look.parts.scene.joint);
    used as f64 >= (1.0 - MOST_LEFT_OUT) * look.own.len() as f64
        && links
            .iter()
            .all(|link| agrees(fit, *link, look) != Some(false))
}
