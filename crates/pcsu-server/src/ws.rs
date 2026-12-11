//! WebSocket /ws — бинарные кадры без троттлинга на сервере: broadcast
//! capacity=1 («последний кадр побеждает»), медленный клиент не копит очередь,
//! а сразу получает свежий. Первым сообщением новый клиент немедленно получает
//! последний кадр из слота, если он есть.

use axum::extract::ws::{Message, WebSocket, WebSocketUpgrade};
use axum::extract::State;
use axum::response::Response;
use std::sync::Arc;

use crate::state::{Shared, ws_binary_message};
use crate::api::App;

/// Подъём сокета.
pub async fn upgrade(ws: WebSocketUpgrade, State(app): State<App>) -> Response {
    ws.on_upgrade(move |socket| handle(socket, app))
}

async fn handle(mut socket: WebSocket, app: App) {
    let mut rx = app.bus.subscribe();

    // сразу отдать свежему клиенту последний кадр — страница оживает мгновенно
    let slot = app.last_frame.lock().unwrap().clone();
    if let Some(f) = slot {
        let ets = app.settings_now().is_ets();
        if socket.send(ws_binary_message(&f, ets)).await.is_err() {
            return;
        }
    }

    loop {
        tokio::select! {
            recv = rx.recv() => match recv {
                Ok(frame) => {
                    let ets = app.settings_now().is_ets();
                    let msg = ws_binary_message(&frame, ets);
                    if socket.send(msg).await.is_err() {
                        break;
                    }
                }
                Err(tokio::sync::broadcast::error::RecvError::Lagged(_)) => {
                    // отстали — следующий кадр всё равно свежий, очередь не копим
                    continue;
                }
                Err(tokio::sync::broadcast::error::RecvError::Closed) => break,
            },
            // следим за закрытием/пингами со стороны клиента
            msg = socket.recv() => match msg {
                Some(Ok(Message::Close(_))) | None => break,
                Some(Ok(Message::Ping(p))) => { let _ = socket.send(Message::Pong(p)).await; }
                Some(Err(_)) => break,
                _ => {}
            },
        }
    }
}

/// Задача-читатель: непрерывно снимает кадры с прибора (сразу после
/// предыдущего, без пауз и без привязки к HTTP) и кладёт в слот + broadcast.
pub async fn acquisition_loop(app: Arc<Shared>) {
    use pcsu_core::device::RunState;
    loop {
        if app.is_offline() {
            tokio::time::sleep(std::time::Duration::from_millis(500)).await;
            continue;
        }
        let st = app.state_now();
        match st {
            RunState::Stopped => {
                app.wake.notified().await;
            }
            RunState::Running | RunState::Single => {
                let dev = app.dev.clone().unwrap();
                // 8 с: на 100 ms/div запись ~1 с, потолок capture_once до 3 с
                match dev.read_frame(std::time::Duration::from_secs(40)).await {
                    Ok(mut frame) => {
                        frame.seq = app.stats.lock().unwrap().record();
                        let frame = Arc::new(frame);
                        *app.last_frame.lock().unwrap() = Some(Arc::clone(&frame));
                        let _ = app.bus.send(Arc::clone(&frame));
                        if st == RunState::Single {
                            *app.state.lock().unwrap() = RunState::Stopped;
                        }
                    }
                    Err(_) => {
                        // Stop/таймаут — пауза и пересмотр состояния
                        tokio::time::sleep(std::time::Duration::from_millis(50)).await;
                    }
                }
            }
        }
    }
}
