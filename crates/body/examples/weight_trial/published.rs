//! Weight (kilograms) and center of the weight (meters, in the frame of the part) of each part of
//! two real arms, base first, from the robot files named in the READMEs of `crates/sim/assets`.

type Part = (f64, [f64; 3]);

const SO101: [Part; 7] = [
    (0.147, [0.0137, -0.0001, 0.0335]),
    (0.100, [-0.0308, 0.0, -0.0253]),
    (0.103, [-0.0898, -0.0084, 0.0184]),
    (0.104, [-0.0981, 0.0032, 0.0183]),
    (0.079, [-0.0001, -0.0386, 0.0281]),
    (0.087, [0.0002, 0.0002, -0.0252]),
    (0.012, [-0.0016, -0.0300, 0.0193]),
];

const CR10: [Part; 7] = [
    (1.8265, [-0.0017, 0.0, 0.0328]),
    (4.1649, [0.0, -0.0108, 0.0028]),
    (11.314, [-0.2463, 0.0, 0.1952]),
    (4.8919, [-0.2709, 0.0, 0.0623]),
    (1.1688, [0.0, 0.0080, -0.0059]),
    (1.2230, [0.0, -0.0145, -0.0045]),
    (0.2054, [0.0, 0.0, -0.0205]),
];

pub fn parts(arm: &str) -> &'static [Part] {
    match arm {
        "so101" => &SO101,
        "cr10" => &CR10,
        _ => panic!("weights are published for so101 and cr10"),
    }
}
