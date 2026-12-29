//! Tells which real part each learned part is, from the places where its points were first
//! seen.
//!
//! The motion alone does not tell it. A crank with all its points near a pin moves them just as
//! the next part does.

use estimator::{Fit, Observations};
use mechanism::CameraModel;
use sim::{ArmDesign, Clock, SimCamera, SimWorld};

/// A point on an edge may lie this many pixels beside its part.
const BESIDE: i64 = 8;

/// The real link under each track in the first picture. `None` beside the machine, and for
/// every track when the machine is drawn without real shapes.
pub fn real_links(
    design: &ArmDesign,
    views: &[CameraModel],
    size: [u32; 2],
    seen: &Observations,
) -> Vec<Option<usize>> {
    let world = SimWorld::new(design.clone(), Clock::manual());
    let hits: Vec<_> = views
        .iter()
        .map(|view| SimCamera::new(world.clone(), view.clone(), size).true_hits())
        .collect();
    let under = |track: &estimator::Track| {
        let [x, y] = track.pixels[0]?;
        let hits = hits[track.camera].as_ref()?;
        let [wide, high] = size.map(i64::from);
        let around = (-BESIDE..=BESIDE).flat_map(|v| (-BESIDE..=BESIDE).map(move |u| (u, v)));
        let near = around.filter_map(|(u, v)| {
            let (x, y) = (x as i64 + u, y as i64 + v);
            let is_inside = (0..wide).contains(&x) && (0..high).contains(&y);
            let hit = is_inside.then(|| hits[(y * wide + x) as usize]).flatten()?;
            // The base never moves, so no moving point is on it.
            (hit.link > 0).then_some((u * u + v * v, hit.link))
        });
        near.min().map(|(_, link)| link)
    };
    seen.tracks.iter().map(under).collect()
}

/// For each learned joint, the real link that holds most points of its part.
pub fn matches(fit: &Fit, real: &[Option<usize>]) -> Vec<Option<usize>> {
    let holds = |joint: usize, link: usize| {
        let own = (0..real.len()).filter(|&t| fit.points[t].is_some());
        own.filter(|&t| fit.structure.link_of_track[t] == Some(joint) && real[t] == Some(link))
            .count()
    };
    let last = real.iter().flatten().max().copied().unwrap_or(0);
    (0..fit.screws.len())
        .map(|joint| {
            let counts = (1..=last).map(|link| (holds(joint, link), link));
            let (count, link) = counts.max()?;
            (count > 0).then_some(link)
        })
        .collect()
}
