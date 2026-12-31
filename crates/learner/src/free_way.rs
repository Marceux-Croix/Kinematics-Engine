//! How far each motor can go before something blocks it, as far as lost steps showed it.
//!
//! A motor that only counts its steps feels nothing. When it loses steps on the same way again,
//! something is probably there. Without this memory, every later move would push against it.

/// Kept free before the place where a motor was blocked, in radians. A blocked rotor can stand half
/// a cycle of 4 full steps behind its count, which is 3.6 degrees, before it loses that cycle.
const MARGIN: f64 = 0.07;

/// The free way of each motor, as distances from the reference pose in radians.
#[derive(Clone, Debug)]
pub(crate) struct FreeWay {
    ends: Vec<[f64; 2]>,
}

impl FreeWay {
    /// Nothing is in the way of any motor yet.
    pub fn new(motors: usize) -> Self {
        Self {
            ends: vec![[f64::NEG_INFINITY, f64::INFINITY]; motors],
        }
    }

    /// Notes that a motor lost steps on a way of this length, and stood `off` from the reference pose
    /// when its count was back there. A motor that went up and was blocked stands below it.
    pub fn blocked(&mut self, motor: usize, way: f64, off: f64) {
        if way * off >= 0.0 {
            // It did not stay behind, so nothing blocked it.
            return;
        }
        let end = way + off - MARGIN * way.signum();
        let [low, high] = &mut self.ends[motor];
        // The reference pose itself is always free.
        if way > 0.0 {
            *high = high.min(end.max(0.0));
        } else {
            *low = low.max(end.min(0.0));
        }
    }

    /// Cuts the way of a motor to the free part.
    pub fn cut(&self, motor: usize, way: f64) -> f64 {
        let [low, high] = self.ends[motor];
        way.clamp(low, high)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_way_ends_before_the_thing_that_blocked_it() {
        let mut free = FreeWay::new(2);
        assert_eq!(free.cut(0, 0.45), 0.45);
        // It was blocked at 0.3 and stood 0.15 too low afterward.
        free.blocked(0, 0.45, -0.15);
        assert!((free.cut(0, 0.45) - 0.23).abs() < 1e-9);
        assert_eq!((free.cut(0, -0.45), free.cut(1, 0.45)), (-0.45, 0.45));
        free.blocked(0, -0.45, 0.2);
        assert!((free.cut(0, -0.45) + 0.18).abs() < 1e-9);
    }

    #[test]
    fn a_motor_that_ran_ahead_was_not_blocked() {
        let mut free = FreeWay::new(1);
        free.blocked(0, 0.45, 0.126);
        assert_eq!(free.cut(0, 0.45), 0.45);
    }

    #[test]
    fn the_reference_pose_stays_free() {
        let mut free = FreeWay::new(1);
        free.blocked(0, 0.09, -0.08);
        assert_eq!(free.cut(0, 0.45), 0.0);
    }
}
