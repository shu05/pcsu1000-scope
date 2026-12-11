# pcsu-scope-mcp — DSH plugin / плагин DeepSeek Harness

[en] Registers the PCSU1000 web scope as an MCP server in DeepSeek Harness:
the oscilloscope tools appear to the agent as `mcp__pcsu__scope_*`. The plugin
settings hold two fields — **IP** and **port** of the scope server; on change
it rewrites the MCP connection URL and reconnects automatically.

Install: Plugin Manager → install bundle from this folder (or point
`plugin_manager install_bundle` at it), then set IP/port in its settings.
Requires `pcsu serve` running (see the repository README).

Details (RU): [docs/DETAIL.md](docs/DETAIL.md) · MCP guide:
[ru](../docs/mcp-guide.ru.md) / [en](../docs/mcp-guide.en.md)

---

[ru] Регистрирует веб-осциллограф PCSU1000 как MCP-сервер в DeepSeek Harness:
инструменты бора становятся видны агенту как `mcp__pcsu__scope_*`. В
настройках плагина два поля — **IP** и **порт** сервера осциллографа; после
изменения плагин сам переписывает URL MCP-подключения и переподключается.

Установка: Plugin Manager → установить бандл из этой папки, затем указать
IP/порт в его настройках. Требуется запущенный `pcsu serve` (см. README).
