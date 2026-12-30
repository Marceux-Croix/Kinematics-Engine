//! The same commands and reports over HTTP, for the command line and for other
//! programs on this computer.

use crate::{
    archive::zip,
    server::{Shared, comes_from_our_window},
};
use axum::{
    Json, Router,
    extract::{Request, State},
    http::{HeaderMap, StatusCode, header},
    middleware::{self, Next},
    response::{IntoResponse, Response},
    routing::{get, post},
};
use plugins::save_with;
use protocol::{ArmState, Command, Hello, PluginKind};

/// The HTTP routes under `/api`. Every request passes `admit` first.
pub fn routes(shared: &Shared) -> Router<Shared> {
    Router::new()
        .route("/api/command", post(command))
        .route("/api/state", get(state))
        .route("/api/hello", get(hello))
        .route("/api/model.urdf", get(urdf))
        .route("/api/model.mjcf", get(mjcf))
        .route("/api/export", get(export))
        .layer(middleware::from_fn_with_state(shared.clone(), admit))
}

/// Refuses a request with status 403 when it may come from a web page of someone else.
async fn admit(State(shared): State<Shared>, request: Request, next: Next) -> Response {
    if may_ask(request.headers(), shared.port) {
        next.run(request).await
    } else {
        StatusCode::FORBIDDEN.into_response()
    }
}

/// A web page always tells its origin when it sends something, and a page that
/// found another name for this computer has that name in `Host`. A program on this
/// computer has no origin.
fn may_ask(headers: &HeaderMap, port: u16) -> bool {
    let host = headers.get(header::HOST).and_then(|v| v.to_str().ok());
    let ours = ["localhost", "127.0.0.1"]
        .iter()
        .any(|name| host == Some(&format!("{name}:{port}")));
    let no_page = !headers.contains_key(header::ORIGIN);
    ours && (no_page || comes_from_our_window(headers, port))
}

/// The JSON body type also keeps out plain forms of other pages.
async fn command(State(shared): State<Shared>, Json(command): Json<Command>) -> Response {
    match shared.control.ask(command).await {
        Some(answer) => Json(answer).into_response(),
        None => StatusCode::SERVICE_UNAVAILABLE.into_response(),
    }
}

/// Answers with what the arm does now.
async fn state(State(shared): State<Shared>) -> Json<ArmState> {
    Json(shared.control.state.borrow().clone())
}

/// Answers with the model, the sequence and the plugins.
async fn hello(State(shared): State<Shared>) -> Json<Hello> {
    Json(shared.control.hello.borrow().clone())
}

/// The learned model as a URDF file to download. With solid shapes it is a ZIP file, which
/// also holds the mesh files that the URDF file names.
async fn urdf(State(shared): State<Shared>) -> Response {
    let model = shared.control.hello.borrow().model.clone();
    match model.map(|model| mechanism::to_urdf(&model, "machine")) {
        Some(Ok(files)) if !files.meshes.is_empty() => {
            let meshes = files.meshes.iter();
            let meshes = meshes.map(|mesh| (mesh.name.as_str(), &mesh.bytes[..]));
            let robot = [("machine.urdf", files.text.as_bytes())];
            let all: Vec<_> = robot.into_iter().chain(meshes).collect();
            download("machine.zip", "application/zip", zip(&all))
        }
        files => model_file("machine.urdf", files.map(|files| files.map(|f| f.text))),
    }
}

/// The learned model as a file for the MuJoCo simulator (MJCF), which can hold closed
/// loops.
async fn mjcf(State(shared): State<Shared>) -> Response {
    let model = shared.control.hello.borrow().model.clone();
    let text = model.as_ref().map(mechanism::to_mjcf);
    model_file("machine.xml", text)
}

/// A model file to save. `None` before the machine is learned.
fn model_file<E: ToString>(name: &str, text: Option<Result<String, E>>) -> Response {
    match text {
        Some(Ok(text)) => download(name, "application/xml", text.into_bytes()),
        Some(Err(reason)) => (StatusCode::CONFLICT, reason.to_string()).into_response(),
        None => (StatusCode::CONFLICT, "Learn the machine first.").into_response(),
    }
}

/// A file that the browser saves under this name.
fn download(name: &str, kind: &str, bytes: Vec<u8>) -> Response {
    let kind = (header::CONTENT_TYPE, kind.to_string());
    let file = format!("attachment; filename=\"{name}\"");
    ([kind, (header::CONTENT_DISPOSITION, file)], bytes).into_response()
}

/// The model as the exporter plugin in use writes it.
async fn export(State(shared): State<Shared>) -> Response {
    let refuse = |words: String| (StatusCode::CONFLICT, words).into_response();
    let Some(slot) = shared.plugins.slot(PluginKind::Exporter) else {
        return refuse("Choose an exporter plugin first.".into());
    };
    let model = shared.control.hello.borrow().model.clone();
    let Some(Ok(model)) = model.as_ref().map(mechanism::to_json) else {
        return refuse("Learn the machine first.".into());
    };
    let work = tokio::task::spawn_blocking(move || save_with(&slot, model));
    match work.await {
        Ok(Ok(document)) => {
            // The plugin's file name has only letters, numbers, dots and dashes.
            let name = format!("attachment; filename=\"{}\"", document.name);
            let kind = (header::CONTENT_TYPE, "application/octet-stream".to_string());
            ([kind, (header::CONTENT_DISPOSITION, name)], document.text).into_response()
        }
        Ok(Err(reason)) => refuse(reason),
        Err(_) => StatusCode::INTERNAL_SERVER_ERROR.into_response(),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn asked(host: &str, origin: Option<&str>) -> bool {
        let mut headers = HeaderMap::new();
        headers.insert(header::HOST, host.parse().unwrap());
        if let Some(origin) = origin {
            headers.insert(header::ORIGIN, origin.parse().unwrap());
        }
        may_ask(&headers, 8740)
    }

    #[test]
    fn programs_and_our_window_may_ask_but_no_other_page() {
        assert!(asked("localhost:8740", None));
        assert!(asked("127.0.0.1:8740", Some("http://127.0.0.1:8740")));
        assert!(!asked("localhost:8740", Some("https://example.com")));
        assert!(!asked("localhost:8740", Some("null")));
        assert!(!asked("example.com:8740", None));
        assert!(!asked("example.com:8740", Some("http://example.com:8740")));
    }
}
