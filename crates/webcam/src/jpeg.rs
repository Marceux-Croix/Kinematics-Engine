//! Turns one Motion JPEG picture into RGB. A webcam may leave out the Huffman tables, which the
//! decoder then fills in.

use zune_jpeg::{
    JpegDecoder,
    zune_core::{bytestream::ZCursor, colorspace::ColorSpace, options::DecoderOptions},
};

/// The pixels of a JPEG of the expected size.
pub(crate) fn to_rgb(data: &[u8], size: [usize; 2]) -> Result<Vec<u8>, String> {
    let options = DecoderOptions::default().jpeg_set_out_colorspace(ColorSpace::RGB);
    let mut decoder = JpegDecoder::new_with_options(ZCursor::new(data), options);
    decoder.decode_headers().map_err(|why| why.to_string())?;
    let found = decoder.dimensions().map(|(width, height)| [width, height]);
    if found != Some(size) {
        return Err(format!("a picture of {found:?} pixels instead of {size:?}"));
    }
    decoder.decode().map_err(|why| why.to_string())
}

#[cfg(test)]
pub(crate) mod tests {
    use super::*;

    /// A gray JPEG of 8 x 8 pixels, written by hand: quantization by 1, one Huffman code of one
    /// bit for "no difference" and one for "end of block".
    pub(crate) fn flat_gray() -> Vec<u8> {
        let mut jpeg = vec![0xff, 0xd8, 0xff, 0xdb, 0, 67, 0];
        jpeg.extend([1; 64]);
        jpeg.extend([0xff, 0xc0, 0, 11, 8, 0, 8, 0, 8, 1, 1, 0x11, 0]);
        for class in [0x00, 0x10] {
            jpeg.extend([0xff, 0xc4, 0, 20, class, 1]);
            jpeg.extend([0; 15]);
            jpeg.push(0);
        }
        jpeg.extend([0xff, 0xda, 0, 8, 1, 1, 0, 0, 63, 0, 0x3f, 0xff, 0xd9]);
        jpeg
    }

    #[test]
    fn a_flat_picture_decodes_to_its_gray() {
        assert_eq!(to_rgb(&flat_gray(), [8, 8]).unwrap(), [128; 8 * 8 * 3]);
    }

    #[test]
    fn a_wrong_size_or_a_broken_picture_is_an_error() {
        assert!(to_rgb(&flat_gray(), [16, 8]).is_err());
        assert!(to_rgb(&[1, 2, 3], [8, 8]).is_err());
    }
}
