//! The packets of Dynamixel protocol 2.0.
//!
//! Sources: ROBOTIS e-Manual, "DYNAMIXEL Protocol 2.0",
//! <https://emanual.robotis.com/docs/en/dxl/protocol2/>, and "CRC Calculation",
//! <https://emanual.robotis.com/docs/en/dxl/crc/>. A packet is FF FF FD 00, id, length (2),
//! instruction, parameters, CRC (2). The length counts the instruction, the parameters and the CRC.
//! A status packet has the instruction 55 and an error byte before its parameters. Where the header
//! pattern FF FF FD stands inside, a second FD follows it.

/// The address that all motors listen to. They answer it only for `PING` and `SYNC_READ`.
pub const BROADCAST: u8 = 0xFE;
pub const PING: u8 = 0x01;
pub const READ: u8 = 0x02;
pub const SYNC_READ: u8 = 0x82;
pub const SYNC_WRITE: u8 = 0x83;
const STATUS: u8 = 0x55;
const HEADER: [u8; 4] = [0xFF, 0xFF, 0xFD, 0x00];
const PATTERN: [u8; 3] = [0xFF, 0xFF, 0xFD];

/// The answer of one motor.
#[derive(Clone, Debug, PartialEq)]
pub struct Status {
    pub id: u8,
    /// The motor has a hardware error.
    pub alert: bool,
    /// Why the instruction failed, or 0.
    pub error: u8,
    pub data: Vec<u8>,
}

/// Builds an instruction packet.
pub fn instruction(id: u8, kind: u8, parameters: &[u8]) -> Vec<u8> {
    let mut body = vec![];
    for byte in std::iter::once(&kind).chain(parameters) {
        body.push(*byte);
        if body.ends_with(&PATTERN) {
            body.push(0xFD);
        }
    }
    let mut packet = HEADER.to_vec();
    packet.push(id);
    packet.extend((body.len() as u16 + 2).to_le_bytes());
    packet.extend(body);
    packet.extend(crc(&packet).to_le_bytes());
    packet
}

/// Returns every whole and undamaged status packet in the bytes. The echo of an instruction is none.
pub fn statuses(bytes: &[u8]) -> Vec<Status> {
    let mut found = vec![];
    let mut at = 0;
    while at < bytes.len() {
        match status(&bytes[at..]) {
            Some((packet, size)) => {
                found.push(packet);
                at += size;
            }
            None => at += 1,
        }
    }
    found
}

/// Reads the status packet at the start of the bytes. Returns it with its size.
fn status(bytes: &[u8]) -> Option<(Status, usize)> {
    if !bytes.starts_with(&HEADER) {
        return None;
    }
    let length = usize::from(u16::from_le_bytes([*bytes.get(5)?, *bytes.get(6)?]));
    let packet = bytes.get(..7 + length)?;
    if length < 4 || packet[7] != STATUS {
        return None;
    }
    let (content, sum) = packet.split_at(5 + length);
    if crc(content).to_le_bytes() != sum {
        return None;
    }
    let mut body = vec![];
    let mut inside = content[7..].iter();
    while let Some(byte) = inside.next() {
        body.push(*byte);
        if body.ends_with(&PATTERN) {
            inside.next();
        }
    }
    let status = Status {
        id: packet[4],
        alert: body[1] & 0x80 != 0,
        error: body[1] & 0x7F,
        data: body[2..].to_vec(),
    };
    Some((status, packet.len()))
}

/// CRC-16 with the polynomial 8005, highest bit first, from 0.
pub fn crc(bytes: &[u8]) -> u16 {
    bytes.iter().fold(0, |crc, byte| {
        (0..8).fold(crc ^ u16::from(*byte) << 8, |crc, _| {
            let carry = crc & 0x8000 != 0;
            (crc << 1) ^ if carry { 0x8005 } else { 0 }
        })
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    const STATUS_1: [u8; 15] = [
        0xFF, 0xFF, 0xFD, 0, 1, 8, 0, 0x55, 0, 0xA6, 0, 0, 0, 0x8C, 0xC0,
    ];
    const STATUS_2: [u8; 15] = [
        0xFF, 0xFF, 0xFD, 0, 2, 8, 0, 0x55, 0, 0x1F, 8, 0, 0, 0xBA, 0xBE,
    ];

    // The numbers are the examples of the manual for "Sync Read".
    #[test]
    fn packets_match_the_manual() {
        let packet = [
            0xFF, 0xFF, 0xFD, 0, 0xFE, 9, 0, 0x82, 0x84, 0, 4, 0, 1, 2, 0xCE, 0xFA,
        ];
        assert_eq!(
            instruction(BROADCAST, SYNC_READ, &[0x84, 0, 4, 0, 1, 2]),
            packet
        );
        let found = statuses(&[STATUS_1, STATUS_2].concat());
        assert_eq!(found[0].data, [0xA6, 0, 0, 0]);
        assert_eq!((found[1].id, found[1].data[1]), (2, 8));
    }

    #[test]
    fn damage_an_echo_and_a_short_packet_give_nothing() {
        for at in 0..STATUS_1.len() {
            let mut damaged = STATUS_1;
            damaged[at] ^= 0x10;
            assert!(statuses(&damaged).is_empty(), "byte {at}");
            assert!(statuses(&STATUS_1[..at]).is_empty());
        }
        assert!(statuses(&instruction(1, READ, &[0x84, 0, 4, 0])).is_empty());
        let after = [&[0xFF, 0xFF, 0xFD][..], &STATUS_2].concat();
        assert_eq!(statuses(&after).len(), 1);
    }

    #[test]
    fn a_header_inside_the_data_is_marked_and_unmarked() {
        let packet = instruction(1, 0x03, &[0xFF, 0xFF, 0xFD, 7]);
        assert_eq!(packet[8..13], [0xFF, 0xFF, 0xFD, 0xFD, 7]);
        let mut reply = HEADER.to_vec();
        reply.extend([1, 9, 0, 0x55, 0, 0xFF, 0xFF, 0xFD, 0xFD, 7]);
        reply.extend(crc(&reply).to_le_bytes());
        assert_eq!(statuses(&reply)[0].data, [0xFF, 0xFF, 0xFD, 7]);
    }
}
