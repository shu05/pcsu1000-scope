//! `pcsu` — сервер + CLI для Velleman PCSU1000.
//!
//! * `serve` — HTTP+WebSocket API и встроенная веб-страница (headless-сервер
//!   на Ubuntu; под Windows сам открывает браузер на localhost);
//! * `frame` — одноразовый съём кадра в stdout (JSON или raw) для агента;
//! * `status` — состояние/настройки прибора в stdout.
//!
//! Порты: дефолт 8080; `PCSU_PORT` перебивает дефолт; `--port`/`--listen` —
//! явный выбор (строгий). Если дефолт занят — автоподбор до +20 с явной
//! печатью; `--strict-port` отключает подбор.

mod api;
mod assets;
mod port;
mod state;
mod mcp;
mod ui;
mod ws;

use std::sync::Arc;

use anyhow::Context;
use clap::{Parser, Subcommand};
use pcsu_core::AsyncDevice;
use tokio::net::TcpListener;

use crate::state::Shared;

#[derive(Parser)]
#[command(name = "pcsu", version, about = "Velleman PCSU1000: headless-сервер, веб-осциллограф, API для агента")]
struct Cli {
    #[command(subcommand)]
    command: Cmd,
}

#[derive(Subcommand)]
enum Cmd {
    /// Поднять HTTP+WS сервер со встроенной веб-страницей.
    Serve {
        /// Явный host:port (строгий порт).
        #[arg(long)]
        listen: Option<String>,
        /// Явный порт (строгий), хост по умолчанию 0.0.0.0.
        #[arg(long)]
        port: Option<u16>,
        /// Не подбирать свободный порт при занятости дефолта.
        #[arg(long)]
        strict_port: bool,
        /// Работать на симуляторе (без железа).
        #[arg(long)]
        sim: bool,
        /// Не открывать браузер (по умолчанию на Windows открывается).
        #[arg(long)]
        no_browser: bool,
        /// Принудительно открыть браузер (и на Linux тоже).
        #[arg(long)]
        browser: bool,
        /// Путь к готовому CONVERTED-образу прошивки (.cw из дампа RAM);
        /// по умолчанию драйвер генерирует образ из встроенного st_m.bit.
        #[arg(long)]
        firmware: Option<String>,
    },
    /// Одноразовый съём кадра в stdout (для агента).
    Frame {
        #[arg(long)]
        sim: bool,
        /// Снять кадр одиночным захватом (single).
        #[arg(long)]
        single: bool,
        /// json (default) | raw (бинарный конверт как в WS).
        #[arg(long, default_value = "json")]
        format: String,
    },
    /// Состояние и настройки прибора в stdout (JSON).
    Status {
        #[arg(long)]
        sim: bool,
    },
}

#[tokio::main]
async fn main() -> anyhow::Result<()> {
    let cli = Cli::parse();
    match cli.command {
        Cmd::Serve {
            listen,
            port,
            strict_port,
            sim,
            no_browser,
            browser,
            firmware,
        } => serve(listen, port, strict_port, sim, no_browser, browser, firmware).await,
        Cmd::Frame { sim, single, format } => frame_once(sim, single, &format).await,
        Cmd::Status { sim } => status_once(sim).await,
    }
}

/// Открыть прибор (или сим) без паники: ошибка превращается в offline-режим.
fn open_device_soft(sim: bool) -> (Option<AsyncDevice>, Option<String>) {
    match pcsu_core::open(sim) {
        Ok(dev) => (Some(AsyncDevice::new(dev)), None),
        Err(e) => (None, Some(e.reason())),
    }
}

async fn serve(
    listen: Option<String>,
    port: Option<u16>,
    strict_port: bool,
    sim: bool,
    no_browser: bool,
    browser: bool,
    firmware: Option<String>,
) -> anyhow::Result<()> {
    if let Some(fw) = &firmware {
        // драйвер подхватит при каждом открытии: после перетыка USB FPGA без
        // образа, загрузка обязательна всегда; env лишь переопределяет путь
        // к готовому .cw (по умолчанию образ генерится из встроенного st_m.bit)
        std::env::set_var("PCSU_FIRMWARE_CW", fw);
        eprintln!(
            "pcsu: --firmware {fw}: CONVERTED-образ будет загружен при каждом \
             открытии прибора (путь переопределён)"
        );
    }
    let (dev, offline_error) = open_device_soft(sim);
    let mut shared = Shared::new(dev, offline_error.clone());
    if let Some(err) = &offline_error {
        eprintln!("pcsu: прибор не открыт ({err}) — сервер работает в offline-режиме");
    }
    shared.fetch_info().await;

    // --- порт: явный строго, дефолт с автоподбором до +20
    let plan = port::resolve(listen.as_deref(), port, strict_port)?;
    let listener: TcpListener = if plan.explicit && plan.strict {
        TcpListener::bind((plan.host.as_str(), plan.port))
            .await
            .with_context(|| format!("порт занят, укажите другой: {}:{}", plan.host, plan.port))?
    } else {
        let mut last_err: Option<std::io::Error> = None;
        let mut bound = None;
        for p in plan.port..=plan.port.saturating_add(20) {
            match TcpListener::bind((plan.host.as_str(), p)).await {
                Ok(l) => {
                    if p != plan.port {
                        println!("порт {} занят, работаю на {}", plan.port, p);
                    }
                    bound = Some(l);
                    break;
                }
                Err(e) if e.kind() == std::io::ErrorKind::AddrInUse => last_err = Some(e),
                Err(e) => {
                    return Err(anyhow::Error::new(e).context(format!(
                        "не могу слушать {}:{}",
                        plan.host, p
                    )));
                }
            }
        }
        bound.ok_or_else(|| {
            anyhow::Error::new(last_err.unwrap_or_else(|| {
                std::io::Error::new(std::io::ErrorKind::AddrInUse, "port busy")
            }))
            .context(format!(
                "порты {}..{} заняты, укажите другой (--port N)",
                plan.port,
                plan.port + 20
            ))
        })?
    };
    let actual_port = listener.local_addr()?.port();
    shared.port = actual_port;
    shared.host = plan.host.clone();

    let app = Arc::new(shared);
    // Единственный в мире применитель настроек: ждёт, пока поток событий от
    // ползунков/кнопок утихнет (или пройдёт 600 мс), и пишет в прибор ОДНУ
    // финальную конфигурацию. Иначе drag за 1 секунду = 30 циклов OFF→ON,
    // очередь на device-локе и «зависание» с петлёй реабилитации.
    {
        let applier = Arc::clone(&app);
        tokio::spawn(async move {
            use std::sync::atomic::Ordering;
            loop {
                tokio::time::sleep(std::time::Duration::from_millis(60)).await;
                if !applier.cfg_pending.swap(false, Ordering::AcqRel) {
                    continue;
                }
                // Окно склейки: пока события идут, копим их; принудительная
                // запись — не раньше чем через 2.5 с непрерывного потока
                // (вендорский аналог — применение по отпусканию ручки).
                let t0 = std::time::Instant::now();
                while applier.cfg_pending.swap(false, Ordering::AcqRel)
                    && t0.elapsed() < std::time::Duration::from_millis(2500)
                {
                    tokio::time::sleep(std::time::Duration::from_millis(90)).await;
                }
                // Глобальная выдержка между записями в прибор: непрерывный
                // поток изменений (drag, sweep агента) не должен превращаться
                // в конвейер OFF→ON — каждый цикл обрывает текущий захват, и
                // записи начинают пожирать кадры (наблюдено 11.12: редкие
                // кадры и «лестница» из обрывков вместо сигнала).
                let Some(dev) = applier.dev.clone() else { continue };
                let want = applier.settings_now();
                if *applier.cfg_applied.lock().unwrap() == Some(want.clone()) {
                    continue; // прибор уже в этом состоянии
                }
                // Оцифровка идёт: OFF/ON-стробов вообще нет — настройки уходят
                // в межкадровое окно читателя (OFF посреди записи вешает FPGA,
                // замер полётным самописцем 11.12). На останове — полный цикл.
                const GAP: std::time::Duration = std::time::Duration::from_millis(700);
                while applier.cfg_last_apply.lock().unwrap().elapsed() < GAP {
                    tokio::time::sleep(std::time::Duration::from_millis(50)).await;
                    applier.cfg_pending.swap(false, Ordering::AcqRel);
                }
                let st = dev.state().await;
                if matches!(st, pcsu_core::device::RunState::Running | pcsu_core::device::RunState::Single) {
                    // Смена панели на идущей оцифровке — только как клик RUN
                    // у вендора: «стоп → применить → старт». Любые слова
                    // панели посреди захвата глушат ПЛИС (ночные замеры
                    // 11.12: живая пачка валит поток через клик на обеих
                    // транспортных дорожках; остановочный путь — ноль из 60).
                    let _ = dev.stop().await;
                    match dev.apply_settings(want.clone()).await {
                        Ok(applied) => { *applier.cfg_applied.lock().unwrap() = Some(applied); }
                        Err(e) => eprintln!("pcsu: применение настроек не прошло: {}", e.reason()),
                    }
                    if let Err(e) = dev.run().await {
                        eprintln!("pcsu: автозапуск после применения не прошёл: {}", e.reason());
                    }
                    *applier.cfg_last_apply.lock().unwrap() = std::time::Instant::now();
                    continue;
                }
                match dev.apply_settings(want).await {
                    Ok(applied) => { *applier.cfg_applied.lock().unwrap() = Some(applied); }
                    Err(e) => eprintln!("pcsu: применение настроек не прошло: {}", e.reason()),
                }
                *applier.cfg_last_apply.lock().unwrap() = std::time::Instant::now();
            }
        });
    }
    let router = assets::router(app.clone());

    // непрерывный читатель кадров: без пауз, без привязки к HTTP
    tokio::spawn(ws::acquisition_loop(app.clone()));

    let url = format!("http://localhost:{actual_port}/");
    println!("pcsu: веб-интерфейс на http://{}:{actual_port}/ (LAN)", plan.host);
    if (browser || cfg!(windows)) && !no_browser {
        let _ = open::that(&url);
    }

    let shutdown = async {
        let _ = tokio::signal::ctrl_c().await;
    };
    axum::serve(listener, router)
        .with_graceful_shutdown(shutdown)
        .await
        .context("сервер остановлен ошибкой")?;
    Ok(())
}

async fn frame_once(sim: bool, single: bool, format: &str) -> anyhow::Result<()> {
    let dev = pcsu_core::open(sim).context("прибор не открыт")?;
    let mut dev = dev;
    if single {
        dev.single().context("single не удалось")?;
    }
    let frame = tokio::task::spawn_blocking(move || -> pcsu_core::Result<pcsu_core::Frame> {
        let mut d = dev;
        d.read_frame(std::time::Duration::from_secs(8))
    })
    .await??;
    if format == "raw" {
        let mut out = std::io::stdout();
        use std::io::Write;
        out.write_all(&Shared::encode_binary(&frame, false))?;
    } else {
        println!(
            "{}",
            serde_json::to_string_pretty(&Shared::frame_json(&frame))?
        );
    }
    Ok(())
}

async fn status_once(sim: bool) -> anyhow::Result<()> {
    let dev = pcsu_core::open(sim).context("прибор не открыт")?;
    let info = tokio::task::spawn_blocking(move || -> serde_json::Value {
        let d = dev;
        serde_json::json!({
            "info": d.info(),
            "state": d.state(),
            "settings": d.settings(),
        })
    })
    .await?;
    println!("{}", serde_json::to_string_pretty(&info)?);
    Ok(())
}
