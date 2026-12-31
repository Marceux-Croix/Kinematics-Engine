//! The choice of picture size, rate and pixel format among those that a camera offers.

/// A larger picture costs time and gains nothing for the program.
const LARGEST: [u32; 2] = [1920, 1080];
/// A slower camera makes each look at the machine slow.
const USEFUL_RATE: f64 = 10.0;

/// How a camera packs its pixels, best first: raw pixels have no compression marks.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
#[allow(dead_code)] // Each system makes only some of these.
pub(crate) enum Packing {
    Nv12,
    Yuyv,
    Mjpeg,
}

/// One way in which a camera can give pictures.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) struct Mode {
    pub width: u32,
    pub height: u32,
    /// Pictures each second. 0 when the camera does not say.
    pub rate: f64,
    pub packing: Packing,
}

/// The modes in the order in which to try them: first the largest size up to 1920 x 1080 with a
/// useful rate, then slower ones, then sizes above the limit, smallest first.
pub(crate) fn preferred(mut modes: Vec<Mode>) -> Vec<Mode> {
    let fits = |m: &Mode| m.width <= LARGEST[0] && m.height <= LARGEST[1];
    let useful = |m: &Mode| m.rate == 0.0 || m.rate >= USEFUL_RATE;
    let group = |m: &Mode| match (fits(m), useful(m)) {
        (true, true) => 0,
        (true, false) => 1,
        (false, _) => 2,
    };
    let area = |m: &Mode| u64::from(m.width) * u64::from(m.height);
    modes.sort_by(|a, b| {
        let size = match group(a) {
            2 => area(a).cmp(&area(b)),
            _ => area(b).cmp(&area(a)),
        };
        // A slow camera: the rate first, then the size.
        let slow = match group(a) {
            1 => b.rate.total_cmp(&a.rate),
            _ => std::cmp::Ordering::Equal,
        };
        group(a)
            .cmp(&group(b))
            .then(slow)
            .then(size)
            .then(a.packing.cmp(&b.packing))
            .then(b.rate.total_cmp(&a.rate))
    });
    modes
}

#[cfg(test)]
mod tests {
    use super::*;

    fn mode(width: u32, height: u32, rate: f64, packing: Packing) -> Mode {
        Mode {
            width,
            height,
            rate,
            packing,
        }
    }

    #[test]
    fn the_largest_useful_size_comes_first() {
        let slow_full = mode(1920, 1080, 5.0, Packing::Yuyv);
        let packed_full = mode(1920, 1080, 30.0, Packing::Mjpeg);
        let small = mode(1280, 720, 30.0, Packing::Yuyv);
        let huge = mode(3840, 2160, 30.0, Packing::Mjpeg);
        let order = preferred(vec![huge, small, slow_full, packed_full]);
        assert_eq!(order, [packed_full, small, slow_full, huge]);
    }

    #[test]
    fn raw_pixels_win_at_the_same_size_when_fast_enough() {
        let raw = mode(1280, 720, 10.0, Packing::Yuyv);
        let packed = mode(1280, 720, 30.0, Packing::Mjpeg);
        assert_eq!(preferred(vec![packed, raw]), [raw, packed]);
    }

    #[test]
    fn a_slow_camera_gives_its_fastest_mode_first() {
        let faster = mode(640, 480, 9.0, Packing::Yuyv);
        let larger = mode(1920, 1080, 5.0, Packing::Yuyv);
        assert_eq!(preferred(vec![larger, faster]), [faster, larger]);
    }
}
