//! The frames of the Feetech serial bus.
//!
//! Source: Feetech, "Communication Protocol User Manual", sections 1.1 to 1.3.7,
//! <https://files.waveshare.com/upload/2/27/Communication_Protocol_User_Manual-EN%28191218-0923%29.pdf>.
//! An instruction is FF FF, id, length, instruction, parameters, checksum. A reply is the same with
//! the error byte in place of the instruction. The length counts the parameters plus 2. The checksum
//! is the inverted low byte of the sum of all bytes after the header.

/// The address that all motors listen to. They do not answer it, except to `PING`.
pub const BROADCAST: u8 = 0xFE;
pub const PING: u8 = 0x01;
pub const READ: u8 = 0x02;
pub const SYNC_READ: u8 = 0x82;
pub const SYNC_WRITE: u8 = 0x83;

/// The answer of one motor.
#[derive(Clone, Debug, PartialEq)]
pub struct Reply {
    pub id: u8,
    pub error: u8,
    pub data: Vec<u8>,
}

/// Builds an instruction.
pub fn instruction(id: u8, kind: u8, parameters: &[u8]) -> Vec<u8> {
    let mut frame = vec![0xFF, 0xFF, id, parameters.len() as u8 + 2, kind];
    frame.extend_from_slice(parameters);
    frame.push(checksum(&frame[2..]));
    frame
}

/// Returns every whole and undamaged frame in the bytes that carries `length` bytes of data.
///
/// An adapter that joins the two directions on one wire returns what was sent. A returned `READ` is
/// built like a reply with 2 bytes of data, so data of that length must never be asked for.
pub fn replies(bytes: &[u8], length: usize) -> Vec<Reply> {
    let size = length + 6;
    let mut found = vec![];
    let mut at = 0;
    while let Some(frame) = bytes.get(at..at + size) {
        let is_reply = frame[..2] == [0xFF, 0xFF]
            && frame[2] < BROADCAST
            && usize::from(frame[3]) == length + 2
            && frame[size - 1] == checksum(&frame[2..size - 1]);
        if is_reply {
            found.push(Reply {
                id: frame[2],
                error: frame[4],
                data: frame[5..size - 1].to_vec(),
            });
        }
        at += if is_reply { size } else { 1 };
    }
    found
}

pub fn checksum(bytes: &[u8]) -> u8 {
    !bytes
        .iter()
        .fold(0, |sum: u8, byte| sum.wrapping_add(*byte))
}

#[cfg(test)]
mod tests {
    use super::*;

    // The numbers are the examples of the manual.
    #[test]
    fn instructions_match_the_manual() {
        let read = [0xFF, 0xFF, 0x01, 0x04, 0x02, 0x38, 0x02, 0xBE];
        assert_eq!(instruction(1, READ, &[0x38, 2]), read);
        let sync_read = [0xFF, 0xFF, 0xFE, 6, 0x82, 0x38, 8, 1, 2, 0x36];
        assert_eq!(
            instruction(BROADCAST, SYNC_READ, &[0x38, 8, 1, 2]),
            sync_read
        );
        let mut parameters = vec![0x2A, 6];
        for id in 1..=4 {
            parameters.extend([id, 0x00, 0x08, 0x00, 0x00, 0xE8, 0x03]);
        }
        let sync_write = instruction(BROADCAST, SYNC_WRITE, &parameters);
        assert_eq!(sync_write[..5], [0xFF, 0xFF, 0xFE, 0x20, 0x83]);
        assert_eq!(sync_write.last(), Some(&0x58));
    }

    #[test]
    fn replies_match_the_manual() {
        let bytes = [
            0xFF, 0xFF, 1, 0x0A, 0, 0, 8, 0, 0, 0, 0, 0x79, 0x1E, 0x55, //
            0xFF, 0xFF, 2, 0x0A, 0, 0xFF, 7, 0, 0, 0, 0, 0x77, 0x23, 0x53,
        ];
        let found = replies(&bytes, 8);
        assert_eq!(found.len(), 2);
        assert_eq!((found[0].id, &found[0].data[..2]), (1, &[0, 8][..]));
        assert_eq!((found[1].id, &found[1].data[..2]), (2, &[0xFF, 7][..]));
    }

    #[test]
    fn a_damaged_reply_does_not_hide_the_next_one() {
        let mut bytes = vec![
            0xFF, 0xFF, 1, 0x0A, 0, 0, 9, 0, 0, 0, 0, 0x79, 0x1E, 0x55, 0xFF,
        ];
        bytes.extend([
            0xFF, 0xFF, 2, 0x0A, 0, 0xFF, 7, 0, 0, 0, 0, 0x77, 0x23, 0x53,
        ]);
        let found = replies(&bytes, 8);
        assert_eq!(found.iter().map(|reply| reply.id).collect::<Vec<_>>(), [2]);
        assert!(replies(&bytes[15..28], 8).is_empty(), "a short reply");
    }

    #[test]
    fn the_echo_of_a_request_is_no_reply() {
        let echo = instruction(1, READ, &[56, 15]);
        assert!(replies(&echo, 15).is_empty());
        let echo = instruction(BROADCAST, SYNC_READ, &[56, 15, 1, 2, 3]);
        assert!(replies(&echo, 5).is_empty());
    }
}
