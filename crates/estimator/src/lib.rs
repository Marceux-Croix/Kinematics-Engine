//! Learns how an unknown machine is built, from points that a camera followed on it and from
//! the positions that its motors reported.
//!
//! What goes in: `Observations`, the pixel of each followed point and the position of each
//! motor in every pose. What comes out: a `Fit`, which has the joints, the lens and place of
//! each camera, and the places of the points on the parts. No camera has to be calibrated
//! before: its lens and its place are unknowns of the same calculation as the joints.
//!
//! The steps:
//!
//! - `find_structure` finds which motors drive a joint, and which joint carries which other
//!   joint.
//! - `fit` calculates the numbers. It searches for a start (`init`), improves all numbers
//!   together until the predicted pixels agree with the seen ones (`solver`), and checks the
//!   answer against other possible ones (`mirror`, `kinds`, `agreement`, and the `linkage`
//!   modules).
//! - `best_next`, `best_for_motor` and `most_telling` tell which pose would teach the most.
//! - `refine` and `examine` add new data to an answer. `refine_with` also adds facts from
//!   outside the pictures, such as measured lengths and touches.
//! - `to_mechanism` changes the answer to the machine model that the rest of the program uses.
//!
//! Words that the whole crate uses:
//!
//! - Pose: one position of the whole machine at which pictures were taken. Pose 0 is the
//!   reference pose: all movements count from there.
//! - Track: one surface point that one camera followed through the poses.
//! - Link: a rigid part. Each joint moves one link, so a link has the number of its joint.
//! - Chain: the joints from the base of the machine to a link.
//! - Branch: a joint on the base with all that it carries, for example a finger of a hand.
//! - Screw: the axis of a joint, together with its kind of motion (turn or slide).
//! - Passive joint: a joint without a motor, which only a closed ring of links (a loop) moves.
//! - Noise: the usual error of the point tracker, in pixels.
//! - Usual: the middle value (median) of a list, unless a comment says otherwise. A few wrong
//!   values do not change it.

mod agreement;
mod align;
mod answer;
mod assisted;
mod axis_gap;
mod axis_start;
mod best_branches;
mod best_leader;
mod bodies;
mod both_moved;
mod cameras;
mod choose_facts;
mod common_slip;
mod coupled;
mod decided;
mod dolly;
mod drives;
mod evidence;
mod expected_places;
mod fact;
mod fact_reach;
mod facts;
mod far_view;
mod flat_ring;
mod front;
mod gears;
mod init;
mod join_branches;
mod kinds;
mod lend_branch;
mod linkage;
mod linkage_check;
mod linkage_contest;
mod linkage_parts;
mod linkage_search;
mod linkage_views;
mod loops;
mod loose_branches;
mod merge;
mod mirror;
mod model;
mod next_pose;
mod observations;
mod one_view;
mod order;
mod outside_evidence;
mod own_motion;
mod parallel;
mod part_motion;
mod patch_shapes;
mod path;
mod picture_size;
mod pins;
mod pixel_trust;
mod place_errors;
mod promising;
mod reassign;
mod relocate;
mod residuals;
mod result;
mod rough_shape;
mod same_machine;
mod same_part;
mod screw;
mod second_part;
mod second_view;
mod separate;
mod settle_linkage;
mod settle_order;
mod shared_drift;
mod solver;
mod split_view;
mod straight;
mod structure;
mod sums;
mod telling_pose;
#[cfg(test)]
mod test_arm;
mod touched_mark;
mod touched_surface;
mod touches;
mod upright;
mod usable;
mod weak_axes;
mod wild_points;
mod yardstick;

pub use answer::{FitError, examine, fit, refine};
pub use assisted::{Assisted, Scale, refine_with};
pub use drives::Share;
pub use expected_places::expected_places;
pub use loops::Pin;
pub use model::Fit;
pub use next_pose::{NextPose, best_for_motor, best_next};
pub use observations::{Observations, Track};
pub use outside_evidence::{
    AxisRelation, MeasuredLength, Misfit, OutsideEvidence, RelationKind, TouchedMark,
    TouchedSurface, Unit, Verdict, Verdicts,
};
pub use patch_shapes::{PatchShape, patch_shapes};
pub use relocate::{Sighting, relocate};
pub use result::to_mechanism;
pub use screw::Screw;
pub use structure::{Structure, find_structure};
pub use telling_pose::{TellingPose, most_telling};
