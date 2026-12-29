//! An exporter: it gets the learned model and gives a file.

use plugins::{Answer, Call, Document, serve};

fn main() -> std::io::Result<()> {
    serve(|call| match call {
        // `model` is a mechanism file in JSON.
        Call::Save { model, .. } => Answer::Saved(Ok(Document {
            name: "model.txt".into(),
            text: format!("The model has {} characters.\n", model.len()),
        })),
        _ => Answer::Failed("this is an exporter".into()),
    })
}
