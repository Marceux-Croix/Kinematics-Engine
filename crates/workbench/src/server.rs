//! Serves the window and its live connection, to this computer only.

use crate::api;
use crate::{control::Control, pictures::Pictures, plugin_desk::PluginDesk};
use axum::{
    Router,
    extract::{
        State, WebSocketUpgrade,
        ws::{Message, WebSocket},
    },
    http::{HeaderMap, StatusCode, header},
    response::{IntoResponse, Response},
    routing::get,
};
use futures_util::{SinkExt, StreamExt, stream};
use protocol::ToWindow;
use std::{net::SocketAddr, path::PathBuf};
use tokio::sync::mpsc;
use tower_http::services::ServeDir;

/// What every request handler can reach.
#[derive(Clone)]
pub struct Shared {
    pub control: Control,
    pictures: Pictures,
    pub plugins: PluginDesk,
    pub port: u16,
}

/// Serves the window and the HTTP interface until Ctrl-C.
pub async fn run(
    address: SocketAddr,
    ui: PathBuf,
    control: Control,
    pictures: Pictures,
    plugins: PluginDesk,
) -> anyhow::Result<()> {
    let listener = tokio::net::TcpListener::bind(address).await?;
    let shared = Shared {
        control,
        pictures,
        plugins,
        port: address.port(),
    };
    let app = Router::new()
        .route("/live", get(connect))
        .merge(api::routes(&shared))
        .with_state(shared)
        .fallback_service(ServeDir::new(ui));
    let interrupted = async {
        let _ = tokio::signal::ctrl_c().await;
    };
    tokio::select! {
        result = axum::serve(listener, app) => Ok(result?),
        () = interrupted => Ok(()),
    }
}

/// Opens the live connection (WebSocket) of a window, if it is our own window.
async fn connect(
    State(shared): State<Shared>,
    headers: HeaderMap,
    upgrade: WebSocketUpgrade,
) -> Response {
    if !comes_from_our_window(&headers, shared.port) {
        return StatusCode::FORBIDDEN.into_response();
    }
    upgrade.on_upgrade(move |socket| talk(socket, shared))
}

/// Any web page may open a connection to this computer, so the browser's account
/// of which page is asking decides who may move the arm.
pub fn comes_from_our_window(headers: &HeaderMap, port: u16) -> bool {
    let origin = headers.get(header::ORIGIN).and_then(|v| v.to_str().ok());
    ["localhost", "127.0.0.1"]
        .iter()
        .any(|host| origin == Some(&format!("http://{host}:{port}")))
}

/// Sends the window the model, states, drafts, plans and pictures, and takes its
/// commands, until the connection ends.
async fn talk(socket: WebSocket, shared: Shared) {
    let _viewer = shared.pictures.watch();
    let (mut to_window, mut from_window) = socket.split();
    let (queue, mut queued) = mpsc::channel::<Message>(4);

    let mut hello = shared.control.hello.clone();
    let first = ToWindow::Hello(Box::new(hello.borrow_and_update().clone()));
    if to_window.send(text(&first)).await.is_err() {
        return;
    }

    // A window that opens during a learning run gets the present draft.
    let mut draft = shared.control.draft.clone();
    let present = draft.borrow_and_update().clone();
    if present.model.is_some()
        && to_window
            .send(text(&ToWindow::Draft(present)))
            .await
            .is_err()
    {
        return;
    }

    let has_cameras = !shared.pictures.cameras.is_empty();
    let mut state = shared.control.state.clone();
    let mut preview = shared.control.preview.clone();
    let states = queue.clone();
    let send_states = async move {
        while state.changed().await.is_ok() {
            // A new model goes first, so that no state arrives for an unknown one.
            if hello.has_changed().unwrap_or(false) {
                let model = ToWindow::Hello(Box::new(hello.borrow_and_update().clone()));
                if states.send(text(&model)).await.is_err() {
                    return;
                }
            }
            if draft.has_changed().unwrap_or(false) {
                let shown = ToWindow::Draft(draft.borrow_and_update().clone());
                if states.send(text(&shown)).await.is_err() {
                    return;
                }
            }
            if preview.has_changed().unwrap_or(false) {
                let shown = ToWindow::Preview(preview.borrow_and_update().clone());
                if states.send(text(&shown)).await.is_err() {
                    return;
                }
            }
            let message = text(&ToWindow::State(Box::new(
                state.borrow_and_update().clone(),
            )));
            if states.send(message).await.is_err() {
                return;
            }
        }
    };
    let refusals = queue.clone();
    let send_pictures = stream::iter(shared.pictures.newest.clone()).for_each_concurrent(
        None,
        move |mut newest| {
            let queue = queue.clone();
            async move {
                while newest.changed().await.is_ok() {
                    let picture = newest.borrow_and_update().clone();
                    if queue.send(Message::Binary(picture)).await.is_err() {
                        return;
                    }
                }
            }
        },
    );
    let write = async move {
        while let Some(message) = queued.recv().await {
            if to_window.send(message).await.is_err() {
                return;
            }
        }
    };
    let control = shared.control.clone();
    let read = async move {
        while let Some(Ok(message)) = from_window.next().await {
            if let Message::Text(asked) = message
                && let Ok(command) = serde_json::from_str(&asked)
                && let Some(answer) = control.ask(command).await
                && let Some(reason) = answer.reason
                && refusals
                    .send(text(&ToWindow::Refused { reason }))
                    .await
                    .is_err()
            {
                return;
            }
        }
    };
    tokio::select! {
        () = send_states => {}
        () = send_pictures, if has_cameras => {}
        () = write => {}
        () = read => {}
    }
}

/// One message as a WebSocket text message.
fn text(message: &ToWindow) -> Message {
    let json = serde_json::to_string(message).expect("messages are plain data");
    Message::Text(json.into())
}

#[cfg(test)]
mod tests {
    use super::*;

    fn asked_by(origin: Option<&str>) -> bool {
        let mut headers = HeaderMap::new();
        if let Some(origin) = origin {
            headers.insert(header::ORIGIN, origin.parse().unwrap());
        }
        comes_from_our_window(&headers, 8740)
    }

    #[test]
    fn only_our_own_window_may_connect() {
        assert!(asked_by(Some("http://localhost:8740")));
        assert!(asked_by(Some("http://127.0.0.1:8740")));
        for stranger in [
            None,
            Some("null"),
            Some("https://localhost.example.com"),
            Some("http://localhost:8740.example.com"),
            Some("http://localhost:9999"),
        ] {
            assert!(!asked_by(stranger), "{stranger:?} was let in");
        }
    }
}
