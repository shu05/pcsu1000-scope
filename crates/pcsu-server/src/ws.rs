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
    // сторож залипания: если в Running кадры не идут дольше порога — сами дёргаем
    // recover (тот же путь, что POST /api/recover). На Win7 поток осыпается
    // заметно чаще, чем на Linux, и без автолечения экран «превращается в мусор».
    const STALL_MS: u128 = 5_000;
    let recovering = std::sync::Arc::new(std::sync::atomic::AtomicBool::new(false));
    loop {
        if app.is_offline() {
            tokio::time::sleep(std::time::Duration::from_millis(500)).await;
            continue;
        }
        let st = app.state_now();
        match st {
            RunState::Stopped => {
                if let Some(dev) = app.dev.clone() {
                    // поток остановлен — команды снова идут прямо на шину
                    dev.set_streaming(false);
                }
                app.wake.notified().await;
            }
            RunState::Running | RunState::Single => {
                let dev = app.dev.clone().unwrap();
                dev.set_streaming(true);
                // Очередь команд как у вендора: всё, что накопилось от панели,
                // уходит СЕЙЧАС — на границе волны, по одной пачке за раз.
                // read_frame ниже начнёт новую волну уже с новыми настройками.
                if let Err(e) = dev.drain_cmds().await {
                    pcsu_core::ftdi::note(format_args!(
                        "поток: команда из очереди не прошла: {}",
                        e.reason()
                    ));
                }
                // 8 с: две волны с запасом (на 100 ms/div волна до ~2,8 с).
                // Больше нельзя: capture_once держит замок прибора, а под
                // ним копятся кнопки; при молчании ПЛИс 8 с — отдавать замок
                // сторожу-рекаверу (замер 13.12: 42 с молчаливого перебора
                // вешали всю панель).
                match dev.read_frame(std::time::Duration::from_secs(8)).await {
                    Ok(mut frame) => {
                        frame.seq = app.stats.lock().unwrap().record();
                        let frame = Arc::new(frame);
                        *app.last_frame.lock().unwrap() = Some(Arc::clone(&frame));
                        let _ = app.bus.send(Arc::clone(&frame));
                        if st == RunState::Single {
                            *app.state.lock().unwrap() = RunState::Stopped;
                        }
                    }
                    Err(e) => {
                        // Stop/таймаут — пауза и пересмотр состояния
                        pcsu_core::ftdi::note(format_args!(
                            "поток: read_frame -> {} (перекур 50 мс)",
                            e.reason()
                        ));
                        // после пустых переборов уступаем дорогу командам и
                        // сторожу: без паузы read_frame толкается за замок
                        // каждую миллисекунду и не даёт пролезть recover
                        let pause = if e.reason().contains("не подняла") { 400 } else { 50 };
                        tokio::time::sleep(std::time::Duration::from_millis(pause)).await;
                    }
                }
                if !recovering.load(std::sync::atomic::Ordering::Relaxed)
                    && matches!(app.state_now(), RunState::Running | RunState::Single)
                {
                    let age_ms = {
                        let s = app.stats.lock().unwrap();
                        // никогда не было кадров — не дёргаем recover: лестница
                        // внутри read_frame сама лечит «прибор молчит с нуля»
                        s.last_frame_at
                            .map(|t| t.elapsed().as_millis())
                            .unwrap_or(0)
                    };
                    if age_ms > STALL_MS {
                        recovering.store(true, std::sync::atomic::Ordering::Relaxed);
                        pcsu_core::ftdi::note(format_args!(
                            "watchdog: кадры молчат {age_ms} мс в running — авто-recover"
                        ));
                        let app2 = Arc::clone(&app);
                        let rec = Arc::clone(&recovering);
                        tokio::spawn(async move {
                            let dev = app2.dev.clone().unwrap();
                            match dev.recover().await {
                                Ok(()) => {
                                    *app2.state.lock().unwrap() = RunState::Running;
                                    app2.wake.notify_waiters();
                                    pcsu_core::ftdi::note("watchdog: авто-recover завершился");
                                }
                                Err(e) => pcsu_core::ftdi::note(format_args!("watchdog: авто-recover не смог: {}", e.reason())),
                            }
                            rec.store(false, std::sync::atomic::Ordering::Relaxed);
                        });
                    }
                }
            }
        }
    }
}
