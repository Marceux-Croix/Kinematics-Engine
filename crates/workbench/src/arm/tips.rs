//! The tips of the machine: where they are, where a click in a picture means, and
//! the moves that bring them there.

use super::*;
use mechanism::passive_joints;
use motion::{find_tips, point_under_pixel};
use protocol::TipMark;
use sequence::TipTarget;

/// The tip that a command means when it names none: the one of `find_tip`.
fn usual(model: &Mechanism) -> usize {
    let usual = find_tip(model);
    let tips = find_tips(model);
    let found = tips.iter().position(|tip| Some(*tip) == usual);
    found.unwrap_or_default()
}

/// A step that holds where every tip is now. A machine with one tip gets the step
/// for a single tip. `None` when the model has no tip.
pub(super) fn tips_here(model: &Mechanism, present: &[f64]) -> Option<Action> {
    let places = find_tips(model).into_iter().map(|tip| {
        let place = tip.place(model, present)?;
        Some([place.x, place.y, place.z])
    });
    let places: Vec<[f64; 3]> = places.collect::<Option<_>>()?;
    match places[..] {
        [] => None,
        [place] => Some(Action::Tip { place }),
        _ => {
            let targets = places.into_iter().enumerate();
            Some(Action::Tips {
                targets: targets
                    .map(|(tip, place)| TipTarget { tip, place })
                    .collect(),
            })
        }
    }
}

impl Arm {
    /// Moves one tip, or the usual one, to a place. Moves motors.
    pub(super) fn move_tip(&mut self, tip: Option<usize>, place: [f64; 3]) -> Done {
        let model = self.knowledge.model.as_ref().ok_or(NOT_LEARNED)?;
        if find_tips(model).len() <= 1 && tip.is_none_or(|tip| tip == 0) {
            return self.go(Action::Tip { place });
        }
        let tip = tip.unwrap_or_else(|| usual(model));
        let targets = vec![TipTarget { tip, place }];
        self.go(Action::Tips { targets })
    }

    /// The place of each tip and where each camera sees it.
    pub(super) fn tip_marks(&self, present: Option<&[f64]>) -> Vec<TipMark> {
        let model = self.knowledge.model.as_ref();
        let Some((model, present)) = model.zip(present) else {
            return vec![];
        };
        let marks = find_tips(model).into_iter().filter_map(|tip| {
            let place = tip.place(model, present)?;
            let seen = self.views.iter().enumerate().map(|(camera, view)| {
                let eye = model.cameras.get(camera)?;
                let sees =
                    self.knowledge.learned && eye.pose.is_known() && !self.bumped.contains(&camera);
                let pixel = eye.project(&place).filter(|_| sees)?;
                let size = [f64::from(view.width), f64::from(view.height)];
                Some([pixel.x / size[0], pixel.y / size[1]])
            });
            Some(TipMark {
                place: [place.x, place.y, place.z],
                seen: seen.collect(),
            })
        });
        marks.collect()
    }

    /// The goals for the ghost arm. Passive joints of closed loops follow the
    /// driven ones.
    pub(super) fn ghost_goals(&self) -> Vec<Option<f64>> {
        let Some(model) = &self.knowledge.model else {
            return self.goals.clone();
        };
        if passive_joints(model).is_empty() || self.goals.iter().all(Option::is_none) {
            return self.goals.clone();
        }
        let wanted = self.goals.iter().zip(&self.joints);
        let wanted = wanted.map(|(goal, here)| goal.or(*here)).collect();
        with_passive(model, wanted)
    }

    /// The place in space of a click, as far from the camera as the tip is now.
    pub(super) fn clicked(
        &self,
        camera: usize,
        at: [f64; 2],
        tip: Option<usize>,
    ) -> Result<[f64; 3], String> {
        let model = self.knowledge.model.as_ref();
        let model = model
            .filter(|_| self.knowledge.learned)
            .ok_or(NOT_LEARNED)?;
        if self.bumped.contains(&camera) {
            return Err("This camera was moved. Press Look again.".into());
        }
        let present = self.present()?;
        let place = || {
            let view = self.views.get(camera)?;
            let pixel = [
                at[0] * f64::from(view.width),
                at[1] * f64::from(view.height),
            ];
            let eye = model
                .cameras
                .get(camera)
                .filter(|eye| eye.pose.is_known())?;
            let tips = find_tips(model);
            let tip = tips.get(tip.unwrap_or_else(|| usual(model)))?;
            point_under_pixel(eye, pixel, &tip.place(model, &present)?)
        };
        let place = place().ok_or("This camera does not see the machine well enough.")?;
        Ok([place.x, place.y, place.z])
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use sim::design_by_name;

    #[test]
    fn a_step_holds_every_tip_and_one_tip_is_saved_as_before() {
        let arm = design_by_name("desktop").unwrap();
        let step = tips_here(&arm.mechanism, &arm.start);
        assert!(matches!(step, Some(Action::Tip { .. })), "{step:?}");
        let hand = design_by_name("leap").unwrap();
        let Some(Action::Tips { targets }) = tips_here(&hand.mechanism, &hand.start) else {
            panic!("the hand has several tips");
        };
        let numbers: Vec<usize> = targets.iter().map(|target| target.tip).collect();
        assert_eq!(numbers, [0, 1, 2, 3]);
        // The tip of the longest branch is among them.
        assert!(usual(&hand.mechanism) < 4);
    }
}
