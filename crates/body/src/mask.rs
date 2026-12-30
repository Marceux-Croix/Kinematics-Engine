//! A picture that says for each pixel whether the machine is there, stored in little memory.

/// What a pixel shows.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Mark {
    /// The things behind the machine.
    Free,
    /// The machine, or something else that is not always there.
    Machine,
    /// The picture does not tell. Such a pixel never removes anything from a shape.
    Unknown,
}

/// The marks of one picture as runs of equal marks, row by row from the top.
#[derive(Clone, Debug, PartialEq)]
pub struct Mask {
    pub width: usize,
    pub height: usize,
    runs: Vec<(Mark, u32)>,
}

impl Mask {
    /// Packs one mark for each pixel, row by row from the top.
    pub fn new(width: usize, marks: &[Mark]) -> Self {
        assert!(width > 0 && marks.len().is_multiple_of(width), "whole rows");
        let mut runs: Vec<(Mark, u32)> = vec![];
        for &mark in marks {
            match runs.last_mut() {
                Some((last, count)) if *last == mark => *count += 1,
                _ => runs.push((mark, 1)),
            }
        }
        Self {
            width,
            height: marks.len() / width,
            runs,
        }
    }

    /// Unpacks the marks.
    pub fn marks(&self) -> Vec<Mark> {
        let mut marks = Vec::with_capacity(self.width * self.height);
        for &(mark, count) in &self.runs {
            marks.resize(marks.len() + count as usize, mark);
        }
        marks
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn packed_marks_come_back() {
        use Mark::*;
        let marks = [Free, Free, Machine, Unknown, Unknown, Free];
        let mask = Mask::new(3, &marks);
        assert_eq!([mask.width, mask.height, mask.runs.len()], [3, 2, 4]);
        assert_eq!(mask.marks(), marks);
    }
}
