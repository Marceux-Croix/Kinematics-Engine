//! Serves the window and its live connection, to this computer only.

use crate::{control::Control, pictures::Pictures, protocol::ToWindow};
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
use std::{net::SocketAddr, path::PathBuf};
use tokio::sync::mpsc;
use tower_http::services::ServeDir;

#[derive(Clone)]
struct Shared {
    control: Control,
    pictures: Pictures,
    port: u16,
}

pub async fn run(
    address: SocketAddr,
    ui: PathBuf,
    control: Control,
    pictures: Pictures,
) -> anyhow::Result<()> {
    let listener = tokio::net::TcpListener::bind(address).await?;
    let shared = Shared {
        control,
        pictures,
        port: address.port(),
    };
    let app = Router::new()
        .route("/live", get(connect))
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
fn comes_from_our_window(headers: &HeaderMap, port: u16) -> bool {
    let origin = headers.get(header::ORIGIN).and_then(|v| v.to_str().ok());
    ["localhost", "127.0.0.1"]
        .iter()
        .any(|host| origin == Some(&format!("http://{host}:{port}")))
}

async fn talk(socket: WebSocket, shared: Shared) {
    let _viewer = shared.pictures.watch();
    let (mut to_window, mut from_window) = socket.split();
    let (queue, mut queued) = mpsc::channel::<Message>(4);

    let mut hello = shared.control.hello.clone();
    let first = ToWindow::Hello(hello.borrow_and_update().clone());
    if to_window.send(text(&first)).await.is_err() {
        return;
    }

    let has_cameras = !shared.pictures.cameras.is_empty();
    let mut state = shared.control.state.clone();
    let states = queue.clone();
    let send_states = async move {
        while state.changed().await.is_ok() {
            // A new model goes first, so that no state arrives for an unknown one.
            if hello.has_changed().unwrap_or(false) {
                let model = ToWindow::Hello(hello.borrow_and_update().clone());
                if states.send(text(&model)).await.is_err() {
                    return;
                }
            }
            let message = text(&ToWindow::State(state.borrow_and_update().clone()));
            if states.send(message).await.is_err() {
                return;
            }
        }
    };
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
    let commands = shared.control.commands.clone();
    let read = async move {
        while let Some(Ok(message)) = from_window.next().await {
            if let Message::Text(text) = message
                && let Ok(command) = serde_json::from_str(&text)
                && commands.send(command).is_err()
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
