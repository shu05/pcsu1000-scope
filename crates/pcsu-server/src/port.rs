//! Разбор порта запуска: приоритет `--listen` > `--port` > `PCSU_PORT` > 8080.
//! Явный порт (`--port`/`--listen`) — строгий; дефолт/env — с автоподбором,
//! если не задан `--strict-port`.

pub struct PortPlan {
    pub host: String,
    pub port: u16,
    /// Порт указан явно (--port/--listen).
    pub explicit: bool,
    /// Строгий режим (без автоподбора): явный порт или --strict-port.
    pub strict: bool,
}

pub const DEFAULT_PORT: u16 = 8080;

pub fn resolve(listen: Option<&str>, port: Option<u16>, strict_port: bool) -> anyhow::Result<PortPlan> {
    if let Some(l) = listen {
        let (host, p) = l.rsplit_once(':').unwrap_or(("0.0.0.0", l));
        let host = if host.is_empty() { "0.0.0.0".to_string() } else { host.to_string() };
        let port: u16 = p
            .parse()
            .map_err(|_| anyhow::anyhow!("некорректный порт в --listen {l:?}"))?;
        return Ok(PortPlan {
            host,
            port,
            explicit: true,
            strict: true || strict_port,
        });
    }
    if let Some(p) = port {
        return Ok(PortPlan {
            host: "0.0.0.0".into(),
            port: p,
            explicit: true,
            strict: true, // явный --port — строгая ошибка «порт занят»
        });
    }
    // PCSU_PORT перебивает дефолт (удобно для systemd), но остаётся «дефолтным»:
    // автоподбор сохраняется, если не попросили строгость.
    let env_port = std::env::var("PCSU_PORT")
        .ok()
        .filter(|s| !s.trim().is_empty())
        .map(|s| {
            s.trim().parse::<u16>().map_err(|_| {
                anyhow::anyhow!("PCSU_PORT={s:?} — не число 1..65535")
            })
        })
        .transpose()?;
    let base = env_port.unwrap_or(DEFAULT_PORT);
    Ok(PortPlan {
        host: "0.0.0.0".into(),
        port: base,
        explicit: false,
        strict: strict_port,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn explicit_port_is_strict() {
        std::env::remove_var("PCSU_PORT");
        let p = resolve(None, Some(9000), false).unwrap();
        assert!(p.explicit && p.strict && p.port == 9000);
    }

    #[test]
    fn listen_parsed_and_strict() {
        std::env::remove_var("PCSU_PORT");
        let p = resolve(Some("127.0.0.1:8090"), None, false).unwrap();
        assert_eq!((p.host.as_str(), p.port), ("127.0.0.1", 8090));
        assert!(p.explicit && p.strict);
    }

    #[test]
    fn default_is_8080_autoselect() {
        std::env::remove_var("PCSU_PORT");
        let p = resolve(None, None, false).unwrap();
        assert_eq!(p.port, 8080);
        assert!(!p.explicit && !p.strict);
        let s = resolve(None, None, true).unwrap();
        assert!(s.strict);
    }

    #[test]
    fn env_overrides_default_but_stays_auto() {
        std::env::set_var("PCSU_PORT", "8123");
        let p = resolve(None, None, false).unwrap();
        assert_eq!(p.port, 8123);
        assert!(!p.explicit && !p.strict);
        // явный --port всё равно главнее env
        let q = resolve(None, Some(7000), false).unwrap();
        assert_eq!(q.port, 7000);
        std::env::remove_var("PCSU_PORT");
    }
}
