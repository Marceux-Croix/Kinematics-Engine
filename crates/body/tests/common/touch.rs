//! Finds true contact between the meshes of a simulated arm.

use mechanism::{Mechanism, link_poses};
use nalgebra::{Isometry3, Point3};
use sim::{Facet, Mesh};

type Face = [Point3<f64>; 3];

/// Most triangles in one end of the tree.
const FEW: usize = 4;

/// Balls around groups of triangles, so that far groups are left out at once.
struct Tree {
    middle: Point3<f64>,
    radius: f64,
    inside: Inside,
}

enum Inside {
    Faces(Vec<Face>),
    Halves(Box<[Tree; 2]>),
}

/// The meshes of all links, ready for contact checks.
pub struct Touch<'a> {
    mechanism: &'a Mechanism,
    links: Vec<Tree>,
    /// Pairs of links that are not joined. The two sides of a joint always touch.
    pub pairs: Vec<[usize; 2]>,
}

impl<'a> Touch<'a> {
    /// The base is left out: it never moves, so neither the followed points nor the pictures
    /// show it to the program.
    pub fn new(mechanism: &'a Mechanism, mesh: &Mesh) -> Self {
        let joined = |a: usize, b: usize| {
            let mut joints = mechanism.joints.iter();
            joints.any(|j| [j.parent.0, j.child.0] == [a, b] || [j.child.0, j.parent.0] == [a, b])
        };
        let links = mesh.0.len();
        let pairs = (1..links).flat_map(|a| (a + 1..links).map(move |b| [a, b]));
        Self {
            mechanism,
            links: mesh.0.iter().map(|facets| Tree::new(facets)).collect(),
            pairs: pairs.filter(|&[a, b]| !joined(a, b)).collect(),
        }
    }

    /// The pairs of links whose surfaces cut each other at a pose.
    pub fn pairs_at(&self, positions: &[f64]) -> Vec<[usize; 2]> {
        let poses = link_poses(self.mechanism, positions).expect("a valid design");
        let cuts = |&[a, b]: &[usize; 2]| {
            let to_a = poses[a].inv_mul(&poses[b]);
            self.links[a].cuts(&self.links[b], &to_a)
        };
        self.pairs.iter().copied().filter(cuts).collect()
    }
}

impl Tree {
    fn new(facets: &[Facet]) -> Self {
        let faces = facets.iter().map(|facet| facet.corners.map(|c| c.cast()));
        Self::around(faces.collect())
    }

    fn around(mut faces: Vec<Face>) -> Self {
        let corners = || faces.iter().flatten();
        let first = faces[0][0];
        let (low, high) = corners().fold((first, first), |(low, high), corner| {
            (low.inf(corner), high.sup(corner))
        });
        let middle = nalgebra::center(&low, &high);
        let radius = corners().map(|c| (c - middle).norm()).fold(0.0, f64::max);
        let inside = if faces.len() <= FEW {
            Inside::Faces(faces)
        } else {
            let axis = (high - low).imax();
            let at = |face: &Face| face.iter().map(|corner| corner[axis]).sum::<f64>();
            faces.sort_by(|a, b| at(a).total_cmp(&at(b)));
            let rest = faces.split_off(faces.len() / 2);
            Inside::Halves(Box::new([faces, rest].map(Self::around)))
        };
        Self {
            middle,
            radius,
            inside,
        }
    }

    /// Whether a triangle of this tree cuts one of the other. `place` brings the other tree
    /// into the frame of this one.
    fn cuts(&self, other: &Self, place: &Isometry3<f64>) -> bool {
        if (place * other.middle - self.middle).norm() > self.radius + other.radius {
            return false;
        }
        match (&self.inside, &other.inside) {
            (Inside::Faces(own), Inside::Faces(others)) => others.iter().any(|other| {
                let other = other.map(|corner| place * corner);
                own.iter()
                    .any(|own| pierces(own, &other) || pierces(&other, own))
            }),
            (Inside::Halves(halves), _) if self.radius >= other.radius => {
                halves.iter().any(|half| half.cuts(other, place))
            }
            (_, Inside::Halves(halves)) => halves.iter().any(|half| self.cuts(half, place)),
            (Inside::Halves(halves), _) => halves.iter().any(|half| half.cuts(other, place)),
        }
    }
}

/// Whether an edge of the first triangle goes through the second (T. Moeller and B. Trumbore,
/// 1997).
fn pierces(edges: &Face, [a, b, c]: &Face) -> bool {
    let (ab, ac) = (b - a, c - a);
    [[0, 1], [1, 2], [2, 0]].iter().any(|&[from, to]| {
        let along = edges[to] - edges[from];
        let across = along.cross(&ac);
        let size = ab.dot(&across);
        if size.abs() < 1e-18 {
            return false;
        }
        let away = edges[from] - a;
        let u = away.dot(&across) / size;
        let turned = away.cross(&ab);
        let v = along.dot(&turned) / size;
        let at = ac.dot(&turned) / size;
        u >= 0.0 && v >= 0.0 && u + v <= 1.0 && (0.0..=1.0).contains(&at)
    })
}
