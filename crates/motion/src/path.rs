//! Finds a free path between two poses. The straight move is tried first. If it
//! is blocked, two trees of random moves grow toward each other (RRT-Connect,
//! Kuffner and LaValle, 2000), and the result is shortened.

use crate::ContactChecker;
use rand::{RngExt, SeedableRng, rngs::StdRng};
use thiserror::Error;

/// Largest unchecked move, in radians.
const CHECK: f64 = 0.02;
/// Length of one new branch, in radians.
const BRANCH: f64 = 0.25;
const MOST_BRANCHES: usize = 4000;
const SHORTCUTS: usize = 150;

#[derive(Clone, Copy, Debug, Error, PartialEq, Eq)]
pub enum NoPath {
    #[error("the machine touches something where it is now")]
    StartBlocked,
    #[error("the machine would touch something at the target")]
    GoalBlocked,
    #[error("there is no free way to the target")]
    NotFound,
}

struct Tree {
    poses: Vec<Vec<f64>>,
    parent: Vec<usize>,
}

/// `ranges` holds the lowest and highest position of each joint. The same input
/// always gives the same path.
pub fn find_path(
    checker: &ContactChecker,
    ranges: &[[f64; 2]],
    start: &[f64],
    goal: &[f64],
) -> Result<Vec<Vec<f64>>, NoPath> {
    if !checker.is_free(start) {
        return Err(NoPath::StartBlocked);
    }
    if !checker.is_free(goal) {
        return Err(NoPath::GoalBlocked);
    }
    if checker.is_move_free(start, goal, CHECK) {
        return Ok(vec![start.to_vec(), goal.to_vec()]);
    }
    let mut rng = StdRng::seed_from_u64(7);
    let mut trees = [Tree::from(start), Tree::from(goal)];
    for turn in 0..MOST_BRANCHES {
        let [near, far] = &mut trees;
        let (grow, reach) = if turn % 2 == 0 {
            (near, far)
        } else {
            (far, near)
        };
        let target: Vec<f64> = ranges
            .iter()
            .map(|[low, high]| low + (high - low) * rng.random_range(0.0..=1.0))
            .collect();
        let Some(new) = grow.extend(checker, &target) else {
            continue;
        };
        let meeting = grow.poses[new].clone();
        while let Some(next) = reach.extend(checker, &meeting) {
            if distance(&reach.poses[next], &meeting) < 1e-9 {
                let (mut first, mut second) = (grow.back_to_root(new), reach.back_to_root(next));
                if turn % 2 == 1 {
                    std::mem::swap(&mut first, &mut second);
                }
                first.reverse();
                first.extend(second.into_iter().skip(1));
                return Ok(shorten(checker, first, &mut rng));
            }
        }
    }
    Err(NoPath::NotFound)
}

impl Tree {
    fn from(root: &[f64]) -> Self {
        Self {
            poses: vec![root.to_vec()],
            parent: vec![0],
        }
    }

    /// Adds one branch from the nearest pose toward the target.
    fn extend(&mut self, checker: &ContactChecker, target: &[f64]) -> Option<usize> {
        let nearest = (0..self.poses.len()).min_by(|&a, &b| {
            distance(&self.poses[a], target).total_cmp(&distance(&self.poses[b], target))
        })?;
        let from = &self.poses[nearest];
        let length = distance(from, target);
        if length < 1e-9 {
            return Some(nearest);
        }
        let part = (BRANCH / length).min(1.0);
        let pose: Vec<f64> = if part == 1.0 {
            target.to_vec()
        } else {
            from.iter()
                .zip(target)
                .map(|(a, b)| a + (b - a) * part)
                .collect()
        };
        if !checker.is_move_free(from, &pose, CHECK) {
            return None;
        }
        self.poses.push(pose);
        self.parent.push(nearest);
        Some(self.poses.len() - 1)
    }

    fn back_to_root(&self, mut index: usize) -> Vec<Vec<f64>> {
        let mut path = vec![self.poses[index].clone()];
        while index != 0 {
            index = self.parent[index];
            path.push(self.poses[index].clone());
        }
        path
    }
}

/// Replaces parts of the path with straight moves where these are free.
fn shorten(checker: &ContactChecker, mut path: Vec<Vec<f64>>, rng: &mut StdRng) -> Vec<Vec<f64>> {
    for _ in 0..SHORTCUTS {
        if path.len() < 3 {
            break;
        }
        let from = rng.random_range(0..path.len() - 2);
        let to = rng.random_range(from + 2..path.len());
        if checker.is_move_free(&path[from], &path[to], CHECK) {
            path.drain(from + 1..to);
        }
    }
    path
}

fn distance(a: &[f64], b: &[f64]) -> f64 {
    a.iter()
        .zip(b)
        .map(|(a, b)| (a - b).powi(2))
        .sum::<f64>()
        .sqrt()
}
