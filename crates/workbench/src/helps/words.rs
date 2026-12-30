//! The verdict on a fact in plain words.

use estimator::{Misfit, Unit, Verdict};
use protocol::FactStatus;

fn amount(misfit: &Misfit) -> String {
    match misfit.unit {
        Unit::Millimeters => format!("{:.1} mm", misfit.amount),
        Unit::Degrees => format!("{:.1} degrees", misfit.amount),
        Unit::ShareOfSize => format!("{:.1}% of the size of the machine", 100.0 * misfit.amount),
    }
}

/// Whether the fact is used, and why.
pub fn verdict(verdict: &Verdict) -> (FactStatus, String) {
    match verdict {
        Verdict::Fits { misfit, left_out } => {
            let mut words = format!("Fits, within {}.", amount(misfit));
            if !left_out.is_empty() {
                let numbers: Vec<_> = left_out.iter().map(|n| (n + 1).to_string()).collect();
                words = format!(
                    "{words} These touches did not fit and are not used: {}.",
                    numbers.join(", ")
                );
            }
            (FactStatus::Used, words)
        }
        Verdict::DoesNotFit(misfit) => (
            FactStatus::NotUsed,
            format!(
                "Does not fit: it is off by {}. It is not used.",
                amount(misfit)
            ),
        ),
        Verdict::Unsettles(misfit) => (
            FactStatus::NotUsed,
            format!(
                "Does not fit: with it, well seen joints would be in doubt. It is off by {}. It is not used.",
                amount(misfit)
            ),
        ),
        Verdict::Unusable(reason) => (FactStatus::NotUsed, format!("Cannot be used: {reason}.")),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_misfit_is_told_in_its_unit() {
        let off = |amount, unit| verdict(&Verdict::DoesNotFit(Misfit { amount, unit }));
        let (status, words) = off(12.34, Unit::Millimeters);
        assert_eq!(status, FactStatus::NotUsed);
        assert!(words.contains("off by 12.3 mm"), "{words}");
        assert!(off(0.02, Unit::ShareOfSize).1.contains("2.0% of the size"));
    }

    #[test]
    fn touches_that_are_left_out_are_counted_from_one() {
        let misfit = Misfit {
            amount: 0.5,
            unit: Unit::Millimeters,
        };
        let fits = Verdict::Fits {
            misfit,
            left_out: vec![1],
        };
        let (status, words) = verdict(&fits);
        assert_eq!(status, FactStatus::Used);
        assert!(words.ends_with("not used: 2."), "{words}");
    }
}
