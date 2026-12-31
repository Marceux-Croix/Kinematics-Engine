//! Turns raw YUYV and NV12 pixels into RGB (ITU-R BT.601 colors, as webcams use them).

/// Which numbers mean black and white.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[allow(dead_code)] // Each system makes only some of these.
pub(crate) enum Range {
    /// Brightness from 16 to 235, color from 16 to 240: the usual one for raw webcam pixels.
    Limited,
    /// All numbers from 0 to 255.
    Full,
}

/// Two pixels in four bytes: Y0 U Y1 V. `stride` is the number of bytes from one row to the
/// next, which can be more than the pixels need. `None` when `data` is too short or the width is
/// odd.
pub(crate) fn yuyv_to_rgb(
    data: &[u8],
    [width, height]: [usize; 2],
    stride: usize,
    range: Range,
) -> Option<Vec<u8>> {
    let row = width * 2;
    let needed = stride
        .checked_mul(height.checked_sub(1)?)?
        .checked_add(row)?;
    if width % 2 != 0 || width == 0 || stride < row || data.len() < needed {
        return None;
    }
    let mut rgb = Vec::with_capacity(width * height * 3);
    for line in data.chunks(stride).take(height) {
        for &[y0, u, y1, v] in line[..row].as_chunks::<4>().0 {
            rgb.extend(pixel(y0, u, v, range));
            rgb.extend(pixel(y1, u, v, range));
        }
    }
    Some(rgb)
}

/// A plane of brightness, then a plane with one U and V pair for each 2 x 2 pixels. Both planes
/// have `stride` bytes in a row, and the second starts after `rows` rows of the first, which can
/// be more than `height`.
pub(crate) fn nv12_to_rgb(
    data: &[u8],
    [width, height]: [usize; 2],
    stride: usize,
    rows: usize,
    range: Range,
) -> Option<Vec<u8>> {
    if width % 2 != 0 || height % 2 != 0 || width == 0 || height == 0 {
        return None;
    }
    if stride < width || rows < height {
        return None;
    }
    let color_start = stride.checked_mul(rows)?;
    let needed = color_start.checked_add(stride.checked_mul(height / 2 - 1)? + width)?;
    if data.len() < needed {
        return None;
    }
    let mut rgb = Vec::with_capacity(width * height * 3);
    for line in 0..height {
        let bright = &data[line * stride..][..width];
        let color = &data[color_start + line / 2 * stride..][..width];
        for (place, &y) in bright.iter().enumerate() {
            let pair = place & !1;
            rgb.extend(pixel(y, color[pair], color[pair + 1], range));
        }
    }
    Some(rgb)
}

/// One pixel, in whole numbers of 1/65536.
fn pixel(y: u8, u: u8, v: u8, range: Range) -> [u8; 3] {
    let [y, u, v] = [i32::from(y), i32::from(u) - 128, i32::from(v) - 128];
    // Brightness factor, then red from V, green from U and V, blue from U.
    let (base, [gain, rv, gu, gv, bu]) = match range {
        Range::Full => (0, [65536, 91881, 22554, 46802, 116130]),
        Range::Limited => (16, [76309, 104597, 25675, 53279, 132201]),
    };
    let y = (y - base) * gain + 32768;
    [y + rv * v, y - gu * u - gv * v, y + bu * u].map(|value| (value >> 16).clamp(0, 255) as u8)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn known_colors_come_out_in_both_ranges() {
        use Range::{Full, Limited};
        assert_eq!(pixel(16, 128, 128, Limited), [0, 0, 0]);
        assert_eq!(pixel(235, 128, 128, Limited), [255, 255, 255]);
        assert_eq!(pixel(0, 128, 128, Full), [0, 0, 0]);
        assert_eq!(pixel(255, 128, 128, Full), [255, 255, 255]);
        // Pure red, green and blue of BT.601, within one step of rounding.
        for (range, yuv, rgb) in [
            (Full, [76, 85, 255], [255, 0, 0]),
            (Full, [150, 44, 21], [0, 255, 0]),
            (Full, [29, 255, 107], [0, 0, 255]),
            (Limited, [81, 90, 240], [255, 0, 0]),
            (Limited, [145, 54, 34], [0, 255, 0]),
            (Limited, [41, 240, 110], [0, 0, 255]),
        ] {
            let got = pixel(yuv[0], yuv[1], yuv[2], range);
            let near = got.iter().zip(rgb).all(|(a, b)| a.abs_diff(b) <= 2);
            assert!(near, "{range:?} {yuv:?}: {got:?}");
        }
    }

    #[test]
    fn yuyv_rows_with_padding() {
        // Two rows of two pixels, with two bytes of padding after each.
        let data = [0, 128, 255, 128, 9, 9, 76, 85, 76, 255];
        let rgb = yuyv_to_rgb(&data, [2, 2], 6, Range::Full).unwrap();
        assert_eq!(rgb[..6], [0, 0, 0, 255, 255, 255]);
        assert_eq!(rgb[6..9], rgb[9..]);
        assert!(rgb[6] > 250 && rgb[7] < 3 && rgb[8] < 3);
    }

    #[test]
    fn nv12_with_padding_of_rows_and_lines() {
        // 2 x 2 pixels, a stride of 4, and one padding row before the colors.
        let mut data = [9; 16];
        data[..2].copy_from_slice(&[16, 235]);
        data[4..6].copy_from_slice(&[235, 16]);
        data[12..14].copy_from_slice(&[128, 128]);
        let rgb = nv12_to_rgb(&data[..14], [2, 2], 4, 3, Range::Limited).unwrap();
        let [black, white] = [[0; 3], [255; 3]];
        assert_eq!(rgb, [black, white, white, black].concat());
    }

    #[test]
    fn short_or_odd_data_is_refused() {
        assert_eq!(yuyv_to_rgb(&[0; 7], [2, 2], 4, Range::Full), None);
        assert_eq!(yuyv_to_rgb(&[0; 8], [1, 2], 4, Range::Full), None);
        assert_eq!(yuyv_to_rgb(&[], [2, 0], 4, Range::Full), None);
        assert_eq!(nv12_to_rgb(&[0; 5], [2, 2], 2, 2, Range::Full), None);
        assert_eq!(nv12_to_rgb(&[0; 9], [2, 2], 2, 1, Range::Full), None);
    }
}
