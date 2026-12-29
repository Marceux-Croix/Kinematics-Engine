//! The pictures of the TM12, with and without its gripper, agree with the truth.

use nalgebra::Point3;
use sim::*;

const SIZE: [u32; 2] = [640, 360];
/// Two views from opposite sides, so that no link stays hidden behind another.
const VIEWS: [[f64; 3]; 2] = [[20.0, 25.0, 2.0], [200.0, 25.0, 2.0]];

/// For each link, how many of its triangles are drawn where the true joints put them.
fn shown(name: &str, view: [f64; 3]) -> Vec<usize> {
    let world = SimWorld::new(design_by_name(name).unwrap(), Clock::manual());
    let camera = SimCamera::new(world.clone(), webcam_around(&world, view, 55.0, SIZE), SIZE);
    let model = camera.true_model();
    let hits = camera.true_hits().unwrap();
    let poses = world.truth().link_poses;
    let from_world = model.pose.value.inverse();
    let mesh = world.design().mesh.clone().unwrap();
    let [width, height] = SIZE.map(f64::from);
    let links = mesh.0.iter().zip(poses).enumerate();
    links
        .map(|(link, (facets, pose))| {
            let drawn = facets.iter().filter(|facet| {
                let [a, b, c] = facet.corners.map(|corner| corner.coords);
                let place = pose * Point3::from(((a + b + c) / 3.0).cast::<f64>());
                model.project(&place).is_some_and(|pixel| {
                    let depth = (from_world * place).z as f32;
                    (0.0..width).contains(&pixel.x)
                        && (0.0..height).contains(&pixel.y)
                        && hits[pixel.y as usize * SIZE[0] as usize + pixel.x as usize]
                            .is_some_and(|hit| hit.link == link && (hit.depth - depth).abs() < 0.01)
                })
            });
            drawn.count()
        })
        .collect()
}

#[test]
fn every_link_is_drawn_where_the_truth_says() {
    for name in ["tm12", "tm12+gripper"] {
        let [front, back] = VIEWS.map(|view| shown(name, view));
        assert_eq!(front.len(), 7);
        for (link, (front, back)) in front.iter().zip(&back).enumerate() {
            assert!(front + back >= 20, "{name} link {link}: {front} {back}");
        }
    }
}

/// The four places of the scene trial that are nearest to the arm: direction, height
/// and distance.
const NEAREST: [[f64; 3]; 4] = [
    [20.0, 5.0, 1.3],
    [110.0, 50.0, 1.3],
    [200.0, 25.0, 1.3],
    [290.0, 5.0, 1.3],
];

/// The share of the corners of the shape that are inside the picture at the start.
fn in_picture(name: &str, view: [f64; 3]) -> f64 {
    let size = [1280, 720];
    let world = SimWorld::new(design_by_name(name).unwrap(), Clock::manual());
    let model = webcam_around(&world, view, 55.0, size);
    let mesh = world.design().mesh.clone().unwrap();
    let [width, height] = size.map(f64::from);
    let (mut inside, mut all) = (0, 0);
    for (facets, pose) in mesh.0.iter().zip(world.truth().link_poses) {
        for corner in facets.iter().flat_map(|facet| facet.corners) {
            all += 1;
            let pixel = model.project(&(pose * corner.cast::<f64>()));
            inside += u32::from(pixel.is_some_and(|pixel| {
                (0.0..width).contains(&pixel.x) && (0.0..height).contains(&pixel.y)
            }));
        }
    }
    f64::from(inside) / f64::from(all)
}

/// The rule for the start pose in `assets/tm12/README.md`.
#[test]
fn the_start_shows_as_much_of_the_arm_as_the_cr10_does() {
    for view in NEAREST {
        let [own, other] = ["tm12+gripper", "cr10+gripper"].map(|name| in_picture(name, view));
        println!("{view:?}: tm12 {own:.4}, cr10 {other:.4}");
        assert!(own >= other, "{view:?}: {own} against {other}");
    }
}
