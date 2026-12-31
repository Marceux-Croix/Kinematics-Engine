//! The frames of the MKS closed-loop steppers.
//!
//! Source: Makerbase, "MKS SERVO42/57D RS485 User Manual V1.0.9", part 4 and section 1.11,
//! <https://github.com/makerbase-motor/MKS-SERVO57D/tree/master/User%20Manual/V1.0.9>. A request is
//! FA, address, function code, data, checksum, and an answer starts with FB. Values have the high
//! byte first. The checksum is the low byte of the sum of all bytes before it.

/// Builds a request.
pub fn request(address: u8, code: u8, data: &[u8]) -> Vec<u8> {
    let mut frame = vec![0xFA, address, code];
    frame.extend_from_slice(data);
    frame.push(checksum(&frame));
    frame
}

/// Returns the data of the last whole and undamaged answer with `length` bytes of data that this
/// motor gave to this code. The echo of a request is no answer.
pub fn answer(bytes: &[u8], address: u8, code: u8, length: usize) -> Option<Vec<u8>> {
    let frame = bytes.windows(length + 4).rfind(|frame| {
        frame[..3] == [0xFB, address, code] && frame[length + 3] == checksum(&frame[..length + 3])
    })?;
    Some(frame[3..length + 3].to_vec())
}

pub fn checksum(bytes: &[u8]) -> u8 {
    bytes
        .iter()
        .fold(0, |sum: u8, byte| sum.wrapping_add(*byte))
}

#[cfg(test)]
mod tests {
    use super::*;

    // The numbers are the examples of the manual, sections 1.11.1, 5.1.10 and 11.4.1.
    #[test]
    fn frames_match_the_manual() {
        assert_eq!(request(1, 0x80, &[0]), [0xFA, 1, 0x80, 0, 0x7B]);
        assert_eq!(request(1, 0, &[0x82]), [0xFA, 1, 0, 0x82, 0x7D]);
        let go = [0xFA, 1, 0xF5, 2, 0x58, 2, 0, 0, 0x40, 0, 0x8C];
        assert_eq!(request(1, 0xF5, &go[3..10]), go);
        let back = [0xFA, 1, 0xF5, 2, 0x58, 2, 0xFF, 0xFF, 0xC0, 0, 0x0A];
        assert_eq!(request(1, 0xF5, &back[3..10]), back);
        let mode = [0xFB, 1, 0x82, 5, 0x83];
        assert_eq!(answer(&mode, 1, 0x82, 1), Some(vec![5]));
    }

    #[test]
    fn only_a_whole_answer_of_the_asked_motor_counts() {
        let good = [0xFB, 1, 0x31, 0, 0, 0, 0, 0x3F, 0xF0, 0x5C];
        assert_eq!(
            answer(&good, 1, 0x31, 6),
            Some(vec![0, 0, 0, 0, 0x3F, 0xF0])
        );
        assert_eq!(answer(&good, 2, 0x31, 6), None);
        assert_eq!(answer(&good[..9], 1, 0x31, 6), None);
        let mut damaged = good;
        damaged[7] ^= 1;
        assert_eq!(answer(&damaged, 1, 0x31, 6), None);
        let with_noise = [&[0xFB, 1, 0xF5, 2, 0xF3][..], &good].concat();
        assert!(answer(&with_noise, 1, 0x31, 6).is_some());
        assert_eq!(answer(&request(1, 0x31, &[]), 1, 0x31, 0), None);
    }
}
