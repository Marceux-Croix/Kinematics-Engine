//! A tracker: it picks points in the first picture and follows them. This one follows
//! the brightest pixel.

use plugins::{Answer, Call, Picture, Place, serve};

/// The center of the brightest pixel, in pixels from the top left corner.
fn brightest(picture: &Picture) -> Place {
    let best = (0..picture.pixels.len())
        .max_by_key(|&index| picture.pixels[index])
        .unwrap_or(0);
    let width = (picture.width as usize).max(1);
    Place {
        x: (best % width) as f64 + 0.5,
        y: (best / width) as f64 + 0.5,
    }
}

fn main() -> std::io::Result<()> {
    serve(|call| match call {
        Call::Start { first, .. } => Answer::Points(vec![brightest(&first)]),
        // One answer for each point. `None` means "not seen".
        Call::Next { now } => Answer::Seen(vec![Some(brightest(&now))]),
        Call::Restart => Answer::Done,
        _ => Answer::Failed("this is a tracker".into()),
    })
}
