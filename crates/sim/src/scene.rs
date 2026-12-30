//! What is around the arm in the pictures: the table, the wall and things on them. The
//! wall stands all around the arm, so every camera place sees it.

use crate::{
    Bar,
    cell_noise::cell_value,
    clutter::desk_clutter,
    exam_scenes::{brick_wall, checked_cloth, screens, tiles},
    fifth_exam_scenes::{
        grid_mat, lab_shelves, pegboard, scratched_bench, window_with_blinds, woven_runner,
    },
    film::film,
    fourth_exam_scenes::{
        bookshelf, countertop, parquet, pinboard_with_plants, tablecloth, tiled_kitchen,
    },
    render::hit_capsule,
    second_exam_scenes::{carpet, curtain, posters},
    third_exam_scenes::{cutting_mat, granite, striped_cloth, tool_board, wallpaper, windows},
};
use nalgebra::{Point3, Vector3};

/// The kind of table and wall that is drawn around the arm.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Scene {
    /// A light table in front of a plain wall.
    #[default]
    Plain,
    /// A table with wood grain.
    Wood,
    /// Forty things around the arm.
    FullDesk,
    /// Shelves with colored books on the wall.
    Shelf,
    /// Table and wall have blotches in the color of the arm.
    ArmColored,
    /// Three people walk along the wall, so every camera place sees one most of the time.
    Walker,
    /// A film is shown on the whole wall.
    Film,
    /// A brick wall. Used only in the first final test, as the next two.
    Brick,
    /// A tiled table in two colors.
    Tiles,
    /// A checked cloth on the table and screens on the wall that change their pictures.
    Screens,
    /// A curtain that sways in the draft. Used only in the second final test, as the next two.
    Curtain,
    /// A speckled carpet under the machine.
    Carpet,
    /// Posters with print on the wall, and a table with wood grain.
    Posters,
    /// A cutting mat, and a wall with tools. Used only in the third final test, as the next two.
    Workshop,
    /// A stone table, and windows with leaves that move in the wind.
    Windows,
    /// A striped cloth, and wallpaper that repeats one flower.
    Wallpaper,
    /// Bookshelves, and a parquet table. Used only in the fourth final test, as the next two.
    Bookshelf,
    /// A speckled countertop, and a tiled wall with utensils.
    Kitchen,
    /// A checked cloth, and a pinboard with plants whose leaves sway.
    Plants,
    /// A scratched workbench, and a pegboard with tools. Used only in the fifth final test, as
    /// the next two.
    Workbench,
    /// A woven runner on a table, and windows with blinds and leaves that move outside.
    Window,
    /// A rubber mat with a printed grid, and shelves with bottles, boxes and cables.
    Lab,
}

impl Scene {
    /// Returns the scene with this name, or `None` for an unknown name.
    pub fn by_name(name: &str) -> Option<Self> {
        Some(match name {
            "plain" => Self::Plain,
            "wood" => Self::Wood,
            "desk" => Self::FullDesk,
            "shelf" => Self::Shelf,
            "arm-colored" => Self::ArmColored,
            "walker" => Self::Walker,
            "film" => Self::Film,
            "brick" => Self::Brick,
            "tiles" => Self::Tiles,
            "screens" => Self::Screens,
            "curtain" => Self::Curtain,
            "carpet" => Self::Carpet,
            "posters" => Self::Posters,
            "workshop" => Self::Workshop,
            "windows" => Self::Windows,
            "wallpaper" => Self::Wallpaper,
            "bookshelf" => Self::Bookshelf,
            "kitchen" => Self::Kitchen,
            "plants" => Self::Plants,
            "workbench" => Self::Workbench,
            "window" => Self::Window,
            "lab" => Self::Lab,
            _ => return None,
        })
    }
}

/// A scene in the size of the arm.
pub(crate) struct Surroundings {
    scene: Scene,
    /// Length of the stretched arm in meters.
    reach: f64,
    arm_color: [f32; 3],
    things: Vec<Bar>,
}

/// Color and distance from the eye.
pub(crate) type Seen = ([f32; 3], f64);

const TABLE: [f32; 3] = [0.74, 0.74, 0.76];
const WALL: [f32; 3] = [0.62, 0.65, 0.65];
/// Distance of the wall from the arm, in lengths of the arm.
pub(crate) const WALL_AWAY: f64 = 1.7;
/// The clutter is made for an arm of this length.
const USUAL_REACH: f64 = 0.4;
const THINGS: usize = 40;

impl Surroundings {
    /// Makes a scene sized for an arm of length `reach`, in meters.
    pub fn new(scene: Scene, reach: f64, arm_color: [f32; 3]) -> Self {
        let grow = reach / USUAL_REACH;
        let things = match scene {
            Scene::FullDesk => desk_clutter(23, 80),
            _ => vec![],
        };
        let grown = |(a, b, radius): Bar| (a * grow, b * grow, radius * grow);
        let before_wall = |(a, b, radius): &Bar| {
            let away = |end: &Point3<f64>| end.coords.xy().norm() + radius;
            away(a).max(away(b)) < WALL_AWAY * reach
        };
        Self {
            scene,
            reach,
            arm_color,
            things: things
                .into_iter()
                .map(grown)
                .filter(before_wall)
                .take(THINGS)
                .collect(),
        }
    }

    /// Whether the picture without the arm changes with time.
    pub fn moves(&self) -> bool {
        matches!(
            self.scene,
            Scene::Walker
                | Scene::Film
                | Scene::Screens
                | Scene::Curtain
                | Scene::Windows
                | Scene::Plants
                | Scene::Window
        )
    }

    /// What a ray from the eye meets, without the arm. `time` is in seconds.
    pub fn look(&self, eye: &Point3<f64>, ray: &Vector3<f64>, time: f64) -> Seen {
        let ground = -eye.z / ray.z;
        let wall = self.wall_distance(eye, ray);
        let behind = if ray.z < 0.0 && ground < wall {
            (self.table(&(eye + ray * ground)), ground)
        } else {
            (self.wall(&(eye + ray * wall), time), wall)
        };
        let things = self.things.iter().enumerate();
        things
            .filter_map(|(index, (start, end, radius))| {
                let along = end - start;
                let distance = hit_capsule(eye, ray, start, &along, *radius)?;
                let light = 0.7 + 0.3 * (index % 3) as f32 / 2.0;
                Some((hue(index as i64).map(|channel| channel * light), distance))
            })
            .chain([behind])
            .min_by(|a, b| a.1.total_cmp(&b.1))
            .expect("there is always a table or a wall")
    }

    /// Distance to a round wall about the arm.
    fn wall_distance(&self, eye: &Point3<f64>, ray: &Vector3<f64>) -> f64 {
        let radius = WALL_AWAY * self.reach;
        let a = ray.x * ray.x + ray.y * ray.y;
        let b = eye.x * ray.x + eye.y * ray.y;
        let c = eye.x * eye.x + eye.y * eye.y - radius * radius;
        if a < 1e-9 {
            return f64::INFINITY;
        }
        (-b + (b * b - a * c).max(0.0).sqrt()) / a
    }

    /// Returns the color of the table at a place.
    fn table(&self, place: &Point3<f64>) -> [f32; 3] {
        let (x, y) = (place.x / self.reach, place.y / self.reach);
        match self.scene {
            Scene::Carpet => carpet([x, y]),
            Scene::Wood | Scene::Posters => {
                let bend = 0.5 * (1.3 * x + 0.8 * y).sin() + 0.06 * (9.0 * x + 2.0).sin();
                let grain =
                    (90.0 * y + 3.0 * bend).sin() * 0.45 + (263.0 * y + 7.0 * bend).sin() * 0.35;
                let plank = cell_value([(y / 0.45).floor() as i64, 0, 3]);
                let light = (0.86 + 0.09 * grain) as f32 * (0.88 + 0.2 * plank as f32);
                [0.60, 0.43, 0.28].map(|channel| channel * light)
            }
            Scene::ArmColored => self.blotch([x, y], TABLE),
            Scene::Tiles => tiles([x, y]),
            Scene::Screens => checked_cloth([x, y]),
            Scene::Workshop => cutting_mat([x, y]),
            Scene::Windows => granite([x, y]),
            Scene::Wallpaper => striped_cloth([x, y]),
            Scene::Bookshelf => parquet([x, y]),
            Scene::Kitchen => countertop([x, y]),
            Scene::Plants => tablecloth([x, y]),
            Scene::Workbench => scratched_bench([x, y]),
            Scene::Window => woven_runner([x, y]),
            Scene::Lab => grid_mat([x, y]),
            _ => {
                let away = (x * x + y * y).sqrt().min(3.0) as f32;
                TABLE.map(|channel| channel * (1.03 - 0.05 * away))
            }
        }
    }

    /// Returns the color of the wall at a place, at a time in seconds.
    fn wall(&self, place: &Point3<f64>, time: f64) -> [f32; 3] {
        let (angle, height) = (place.y.atan2(place.x), place.z / self.reach);
        match self.scene {
            Scene::Shelf => {
                let board = (height / 0.7).rem_euclid(1.0) < 0.06;
                let shelf = (height / 0.7).floor() as i64;
                let book = (angle / 0.045).floor() as i64;
                let top = 0.55 + 0.35 * cell_value([book, shelf, 1]);
                match (board, (height / 0.7).rem_euclid(1.0) < top) {
                    (true, _) => [0.42, 0.32, 0.22],
                    (_, true) => hue(book * 7 + shelf),
                    _ => [0.16, 0.14, 0.12],
                }
            }
            Scene::ArmColored => self.blotch([4.0 * angle, height], WALL),
            Scene::Film => film([angle, height], time),
            Scene::Brick => brick_wall([angle, height]),
            Scene::Screens => screens([angle, height], WALL, time),
            Scene::Curtain => curtain([angle, height], time),
            Scene::Posters => posters([angle, height], WALL),
            Scene::Workshop => tool_board([angle, height]),
            Scene::Windows => windows([angle, height], WALL, time),
            Scene::Wallpaper => wallpaper([angle, height]),
            Scene::Bookshelf => bookshelf([angle, height]),
            Scene::Kitchen => tiled_kitchen([angle, height]),
            Scene::Plants => pinboard_with_plants([angle, height], time),
            Scene::Workbench => pegboard([angle, height]),
            Scene::Window => window_with_blinds([angle, height], time),
            Scene::Lab => lab_shelves([angle, height]),
            Scene::Walker => {
                // One walk around takes 40 seconds.
                let person = std::f64::consts::TAU * time / 40.0;
                let apart = std::f64::consts::TAU / 3.0;
                let turn = (angle - person + 0.5 * apart).rem_euclid(apart) - 0.5 * apart;
                let body = (turn / 0.16).powi(2) + ((height - 0.9) / 1.5).powi(2) < 1.0;
                if body { [0.20, 0.23, 0.33] } else { WALL }
            }
            _ => WALL,
        }
    }

    /// Soft blotches between the usual color and the color of the arm.
    fn blotch(&self, place: [f64; 2], usual: [f32; 3]) -> [f32; 3] {
        let [x, y] = place.map(|value| value / 0.16);
        let corner =
            |dx: i64, dy: i64| cell_value([x.floor() as i64 + dx, y.floor() as i64 + dy, 7]);
        let (u, v) = (x.rem_euclid(1.0), y.rem_euclid(1.0));
        let low = corner(0, 0) * (1.0 - u) + corner(1, 0) * u;
        let high = corner(0, 1) * (1.0 - u) + corner(1, 1) * u;
        let share = ((low * (1.0 - v) + high * v - 0.35) * 4.0).clamp(0.0, 1.0) as f32;
        [0, 1, 2].map(|c| usual[c] * (1.0 - share) + self.arm_color[c] * share)
    }
}

/// One of a few ordinary colors for each number.
fn hue(number: i64) -> [f32; 3] {
    const COLORS: [[f32; 3]; 6] = [
        [0.70, 0.20, 0.17],
        [0.18, 0.36, 0.60],
        [0.86, 0.80, 0.66],
        [0.22, 0.45, 0.30],
        [0.85, 0.62, 0.18],
        [0.30, 0.28, 0.30],
    ];
    COLORS[(cell_value([number, 5, 5]) * COLORS.len() as f64) as usize]
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_thing_on_the_desk_hides_the_table_behind_it() {
        let desk = Surroundings::new(Scene::FullDesk, 0.4, [0.1; 3]);
        let plain = Surroundings::new(Scene::Plain, 0.4, [0.1; 3]);
        assert_eq!(desk.things.len(), THINGS);
        let (start, ..) = desk.things[0];
        let eye = Point3::new(0.0, 0.0, 0.6);
        let ray = (start - eye).normalize();
        assert!(desk.look(&eye, &ray, 0.0).1 < plain.look(&eye, &ray, 0.0).1);
    }

    #[test]
    fn only_scenes_with_movement_change_with_time() {
        let eye = Point3::new(0.5, 0.0, 0.4);
        for scene in [
            Scene::Brick,
            Scene::Shelf,
            Scene::Walker,
            Scene::Film,
            Scene::Screens,
            Scene::Curtain,
            Scene::Workshop,
            Scene::Windows,
            Scene::Wallpaper,
            Scene::Bookshelf,
            Scene::Kitchen,
            Scene::Plants,
            Scene::Workbench,
            Scene::Window,
            Scene::Lab,
        ] {
            let around = Surroundings::new(scene, 0.4, [0.1; 3]);
            let changed = (0..60).any(|step| {
                let angle = f64::from(step) * 0.1;
                let ray = Vector3::new(angle.cos(), angle.sin(), -0.1).normalize();
                around.look(&eye, &ray, 0.0).0 != around.look(&eye, &ray, 9.0).0
            });
            assert_eq!(changed, around.moves(), "{scene:?}");
        }
    }
}
