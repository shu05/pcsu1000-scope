//! Статика веб-страницы из rust-embed (без CDN — офлайн-LAN) + маршруты.

use axum::extract::Path;
use axum::http::{header, StatusCode};
use axum::response::{IntoResponse, Response};
use axum::routing::{any, get, post};
use axum::Router;
use rust_embed::RustEmbed;
use tower_http::cors::CorsLayer;

use crate::api;
use crate::mcp;
use crate::api::App;

#[derive(RustEmbed)]
#[folder = "static"]
struct Assets;

fn content_type(path: &str) -> &'static str {
    match path.rsplit('.').next().unwrap_or("") {
        "html" => "text/html; charset=utf-8",
        "js" => "application/javascript; charset=utf-8",
        "css" => "text/css; charset=utf-8",
        "json" => "application/json",
        "svg" => "image/svg+xml",
        "png" => "image/png",
        "ico" => "image/x-icon",
        "woff2" => "font/woff2",
        _ => "application/octet-stream",
    }
}

async fn static_file(Path(path): Path<String>) -> Response {
    let path = if path.is_empty() { "index.html".to_string() } else { path };
    match Assets::get(&path) {
        Some(file) => (
            StatusCode::OK,
            [(header::CONTENT_TYPE, content_type(&path))],
            file.data.to_vec(),
        )
            .into_response(),
        None => (StatusCode::NOT_FOUND, "404: файл не найден").into_response(),
    }
}

pub fn router(app: App) -> Router {
    Router::new()
        // API — всегда отвечает, даже offline
        .route("/api/status", get(api::status))
        .route("/api/info", get(api::info))
        .route("/api/config", post(api::config))
        .route("/api/run", post(api::run))
        .route("/api/stop", post(api::stop))
        .route("/api/single", post(api::single))
        .route("/api/recover", post(api::recover))
        .route("/api/diag", get(api::diag))
        .route("/api/wrench", post(api::wrench))
        .route("/api/frame", get(api::frame))
        .route("/api/ui", get(api::get_ui).post(api::post_ui))
        .route("/ws", get(crate::ws::upgrade))
        .route("/mcp", post(mcp::handle).get(mcp::describe))
        .route("/", any(|| async { static_file(Path("index.html".into())).await }))
        .route("/{*path}", get(static_file))
        // LAN-клиенты: CORS разрешить всё
        .layer(CorsLayer::permissive())
        .with_state(app)
}
