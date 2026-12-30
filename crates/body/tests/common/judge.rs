//! Compares shapes with the true mesh of a simulated arm.

use super::learned::{Model, samples};
use body::{Body, Capsule, Surface};
use nalgebra::{Isometry3, Matrix3, Point3, Rotation3, Vector3};
use rand::{RngExt, SeedableRng, rngs::StdRng};
use sim::{Facet, Mesh};

const SAMPLES: usize = 2000;
const OUTER_SAMPLES: usize = 600;

/// How well one shape fits one part.
#[derive(Clone, Copy, Debug)]
pub struct Fit {
    /// Share of the true surface that is inside the shape.
    pub inside: f64,
    /// How far the worst of the best 99% of the true surface sticks out, as a share of the arm.
    pub sticks_out: f64,
    /// Median and 95% distance of the shape from the true surface, as shares of the arm.
    pub away: [f64; 2],
}

/// The fits of one part: the new surface, its capsules, and the capsules of today.
#[derive(Debug)]
pub struct Verdict {
    pub link: usize,
    pub surface: Fit,
    pub cover: Fit,
    pub today: Fit,
    pub seen: f64,
}

/// Judges every part that got a surface.
pub fn judge(mesh: &Mesh, model: &Model, bodies: &[Body], reach: f64) -> Vec<Verdict> {
    let shaped = bodies
        .iter()
        .filter(|body| !body.surface.triangles.is_empty());
    shaped
        .map(|body| {
            let link = body.link;
            let learned = &model.mechanism.links[link];
            // The frame of a learned part is only a convention, so the points say where the
            // true part is in it.
            let points: Vec<_> = learned.points.iter().map(|point| point.value).collect();
            let to_model = align(&model.truth[link], &points);
            let mut rng = StdRng::seed_from_u64(link as u64);
            let truth = Truth {
                corners: corners(&mesh.0[link], &to_model),
                places: samples(&mesh.0[link], SAMPLES, &mut rng)
                    .iter()
                    .map(|place| to_model * place)
                    .collect(),
                reach,
            };
            let surface = &body.surface;
            let own = truth.fit(
                |place| surface.contains(place),
                |place| distance_to(place, &faces(surface)),
                &on_surface(surface, &mut rng),
            );
            let mut capsules = |capsules: &[Capsule]| {
                let outer = on_capsules(capsules, &mut rng);
                truth.fit(
                    |place| outside(place, capsules) <= 0.0,
                    |place| outside(place, capsules).max(0.0),
                    &outer,
                )
            };
            Verdict {
                link,
                surface: own,
                cover: capsules(&body.cover),
                today: capsules(&learned.shape),
                seen: body.seen,
            }
        })
        .collect()
}

type Face = [Point3<f64>; 3];

struct Truth {
    corners: Vec<Face>,
    places: Vec<Point3<f64>>,
    reach: f64,
}

impl Truth {
    fn fit(
        &self,
        contains: impl Fn(&Point3<f64>) -> bool,
        away: impl Fn(&Point3<f64>) -> f64,
        outer: &[Point3<f64>],
    ) -> Fit {
        let out: Vec<_> = self
            .places
            .iter()
            .filter(|place| !contains(place))
            .collect();
        let mut sticks_out = vec![0.0; self.places.len() - out.len()];
        sticks_out.extend(out.iter().map(|place| away(place)));
        let far = outer
            .iter()
            .map(|place| distance_to(place, &self.corners))
            .collect::<Vec<_>>();
        Fit {
            inside: 1.0 - out.len() as f64 / self.places.len() as f64,
            sticks_out: quantile(&mut sticks_out, 0.99) / self.reach,
            away: [0.5, 0.95].map(|share| quantile(&mut far.clone(), share) / self.reach),
        }
    }
}

pub fn quantile(values: &mut [f64], share: f64) -> f64 {
    values.sort_by(f64::total_cmp);
    values[((values.len() - 1) as f64 * share) as usize]
}

fn corners(facets: &[Facet], to_model: &Isometry3<f64>) -> Vec<Face> {
    let place = |facet: &Facet| facet.corners.map(|corner| to_model * corner.cast::<f64>());
    facets.iter().map(place).collect()
}

fn faces(surface: &Surface) -> Vec<Face> {
    let face = |triangle: &[usize; 3]| triangle.map(|corner| surface.corners[corner]);
    surface.triangles.iter().map(face).collect()
}

fn on_surface(surface: &Surface, rng: &mut StdRng) -> Vec<Point3<f64>> {
    let facets: Vec<Facet> = faces(surface)
        .into_iter()
        .map(|face| Facet {
            corners: face.map(|corner| corner.cast()),
            normals: [Vector3::z(); 3],
            color: [0.0; 3],
        })
        .collect();
    samples(&facets, OUTER_SAMPLES, rng)
}

/// Places on the outside of some capsules together.
fn on_capsules(capsules: &[Capsule], rng: &mut StdRng) -> Vec<Point3<f64>> {
    let area = |(a, b, r): &Capsule| r * ((b - a).norm() + 2.0 * r);
    let all = capsules.iter().map(area).sum::<f64>();
    let mut places = vec![];
    for _ in 0..50 * OUTER_SAMPLES {
        if places.len() == OUTER_SAMPLES {
            break;
        }
        let mut pick = rng.random_range(0.0..all);
        let chosen = capsules.iter().find(|capsule| {
            pick -= area(capsule);
            pick <= 0.0
        });
        let (a, b, r) = chosen.unwrap_or(&capsules[0]);
        let side = Vector3::from([0; 3].map(|_| rng.random_range(-1.0..1.0_f64)));
        if side.norm() > 1.0 || side.norm() < 0.01 {
            continue;
        }
        let along = b - a;
        // A place on the round ends, or on the side between them.
        let ball = 2.0 * r / (along.norm() + 2.0 * r);
        let place = if rng.random_range(0.0..1.0) < ball {
            let end = if side.dot(&along) > 0.0 { b } else { a };
            end + side.normalize() * *r
        } else {
            let along = along.normalize();
            let across = (side - along * side.dot(&along)).normalize();
            a + (b - a) * rng.random_range(0.0..1.0) + across * *r
        };
        if outside(&place, capsules) > -1e-9 {
            places.push(place);
        }
    }
    places
}

/// Distance of a place from the nearest capsule. Negative inside.
fn outside(place: &Point3<f64>, capsules: &[Capsule]) -> f64 {
    let away = |(a, b, r): &Capsule| {
        let along = b - a;
        let share = (place - a).dot(&along) / along.norm_squared().max(1e-18);
        (place - (a + along * share.clamp(0.0, 1.0))).norm() - r
    };
    capsules.iter().map(away).fold(f64::INFINITY, f64::min)
}

/// Distance of a place from the nearest triangle.
fn distance_to(place: &Point3<f64>, faces: &[Face]) -> f64 {
    let mut best = f64::INFINITY;
    for [a, b, c] in faces {
        let longest = (b - a).norm().max((c - a).norm());
        if (place - a).norm() - longest < best {
            best = best.min(distance_to_face(place, [a, b, c]));
        }
    }
    best
}

fn distance_to_face(place: &Point3<f64>, [a, b, c]: [&Point3<f64>; 3]) -> f64 {
    let (ab, ac, ap) = (b - a, c - a, place - a);
    let normal = ab.cross(&ac);
    let size = normal.norm_squared();
    if size > 1e-24 {
        let v = ap.cross(&ac).dot(&normal) / size;
        let w = ab.cross(&ap).dot(&normal) / size;
        if v >= 0.0 && w >= 0.0 && v + w <= 1.0 {
            return ap.dot(&normal).abs() / size.sqrt();
        }
    }
    let edge = |from: &Point3<f64>, to: &Point3<f64>| {
        let along = to - from;
        let share = (place - from).dot(&along) / along.norm_squared().max(1e-24);
        (place - (from + along * share.clamp(0.0, 1.0))).norm()
    };
    edge(a, b).min(edge(b, c)).min(edge(c, a))
}

/// The motion that brings the first places closest to the second ones (W. Kabsch, 1976).
pub fn align(from: &[Point3<f64>], to: &[Point3<f64>]) -> Isometry3<f64> {
    let middle = |places: &[Point3<f64>]| {
        places.iter().map(|p| p.coords).sum::<Vector3<f64>>() / places.len() as f64
    };
    let (a, b) = (middle(from), middle(to));
    let pairs = from.iter().zip(to);
    let mixed: Matrix3<f64> = pairs
        .map(|(p, q)| (q.coords - b) * (p.coords - a).transpose())
        .sum();
    let parts = mixed.svd(true, true);
    let (u, v) = (parts.u.expect("asked for"), parts.v_t.expect("asked for"));
    let mirror = Matrix3::from_diagonal(&Vector3::new(1.0, 1.0, (u * v).determinant().signum()));
    let turn = Rotation3::from_matrix_unchecked(u * mirror * v);
    Isometry3::from_parts((b - turn * a).into(), turn.into())
}
