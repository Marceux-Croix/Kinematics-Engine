//! What the learning run tells about its pictures, for a listener that uses them for something
//! else than following points, such as the shapes of the parts.

use vision::Gray;

/// News about the pictures of one view. A view is one place where a camera stood, and its number
/// is that of the camera in `Watched::seen`.
pub enum Rest<'a> {
    /// The machine rested at these motor positions, and the view showed this picture.
    Seen {
        view: usize,
        motors: &'a [f64],
        picture: &'a Gray,
    },
    /// The camera was moved. The last `pictures` of this view may show another place.
    Moved { view: usize, pictures: usize },
}
