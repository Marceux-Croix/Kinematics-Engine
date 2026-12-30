//! Makes the small picture that the network looks at, and turns places between the two.

use vision::Gray;

/// Size of the small picture, in pixels.
pub const WIDTH: usize = 512;
/// Height of the small picture, in pixels.
pub const HEIGHT: usize = 384;

/// Blends the pixels around each small pixel, so that fine detail does not flicker. This is
/// how the network got its pictures when it was measured. Values go from -1 to 1.
pub fn shrink(picture: &Gray) -> Vec<f32> {
    let rows = shares(picture.height, HEIGHT);
    let columns = shares(picture.width, WIDTH);
    let mut small = Vec::with_capacity(WIDTH * HEIGHT);
    let mut row = vec![0.0; picture.width];
    for shares in rows {
        row.fill(0.0);
        for (y, share) in shares {
            let line = &picture.values[y * picture.width..][..picture.width];
            for (sum, value) in row.iter_mut().zip(line) {
                *sum += share * value;
            }
        }
        small.extend(columns.iter().map(|shares| {
            let value: f32 = shares.iter().map(|(x, share)| share * row[*x]).sum();
            value / 127.5 - 1.0
        }));
    }
    small
}

/// For each small pixel, the large pixels around it and how much each one counts. The share
/// falls evenly to zero at the middle of the next small pixel.
fn shares(large: usize, small: usize) -> Vec<Vec<(usize, f32)>> {
    let scale = large as f32 / small as f32;
    let reach = scale.max(1.0);
    (0..small)
        .map(|index| {
            let middle = (index as f32 + 0.5) * scale;
            let from = (middle - reach).max(0.0) as usize;
            let to = ((middle + reach).ceil() as usize).min(large);
            let share = |pixel: usize| 1.0 - (pixel as f32 + 0.5 - middle).abs() / reach;
            let around = (from..to).map(|pixel| (pixel, share(pixel).max(0.0)));
            let all: f32 = around.clone().map(|(_, share)| share).sum();
            around.map(|(pixel, share)| (pixel, share / all)).collect()
        })
        .collect()
}

/// From places with pixel centers at whole numbers to places with the corner of the small
/// picture at zero.
pub fn to_small([x, y]: [f32; 2], picture: &Gray) -> [f32; 2] {
    [
        (x + 0.5) * WIDTH as f32 / picture.width as f32,
        (y + 0.5) * HEIGHT as f32 / picture.height as f32,
    ]
}

/// The opposite of `to_small`: from the small picture to a picture of `width` by
/// `height` pixels, with pixel centers at whole numbers.
pub fn to_large([x, y]: [f32; 2], [width, height]: [usize; 2]) -> [f32; 2] {
    [
        x * width as f32 / WIDTH as f32 - 0.5,
        y * height as f32 / HEIGHT as f32 - 0.5,
    ]
}

#[cfg(test)]
mod tests {
    use super::*;

    fn picture() -> Gray {
        let (width, height) = (1280, 720);
        Gray {
            width,
            height,
            values: (0..width * height)
                .map(|i| (i % width) as f32 / 10.0)
                .collect(),
        }
    }

    #[test]
    fn a_ramp_stays_a_ramp() {
        let small = shrink(&picture());
        assert_eq!(small.len(), WIDTH * HEIGHT);
        for x in [3, 100, 500] {
            let middle = (x as f32 + 0.5) * 2.5 - 0.5;
            let value = (small[200 * WIDTH + x] + 1.0) * 127.5;
            assert!((value - middle / 10.0).abs() < 0.01);
        }
    }

    #[test]
    fn a_place_survives_the_way_there_and_back() {
        let picture = picture();
        let place = [417.3, 96.8];
        let back = to_large(to_small(place, &picture), [1280, 720]);
        assert!((back[0] - place[0]).abs() < 1e-3 && (back[1] - place[1]).abs() < 1e-3);
    }
}
