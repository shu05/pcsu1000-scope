/*
 * PCSU1000 scope MCP bridge.
 *
 * Configuration-only plugin with a user-facing Config (ip/port of the scope
 * server). On activation it rewrites the `url` of the sibling
 * dsh-mcp-client row (`pcsu-scope-conn`) so the MCP connection always points
 * at http://<ip>:<port>/mcp. Editing that field restarts only the connection
 * row; tools appear as mcp__pcsu__scope_*.
 */
import z from '@deepseek-ai/schemastery';
import { appendFileSync } from 'node:fs';
const dbg = (m) => { try { appendFileSync('/tmp/pcsu-bridge.log', new Date().toISOString() + ' ' + m + '\n'); } catch {} };

export const Config = z.object({
  ip: z.string().default('192.168.0.110'),
  port: z.natural().min(1).max(65535).default(8092),
});

export const inject = ['loader', 'configEditor'];

const CONN_ID = 'pcsu-scope-conn';

function log(ctx, level, msg) {
  try { ctx[level]?.('[pcsu-scope-mcp]', msg); } catch { /* logger shape varies */ }
}

async function syncConnection(ctx, config) {
  const desired = `http://${config.ip}:${config.port}/mcp`;
  const all = typeof ctx.loader?.entries === "function" ? Array.from(ctx.loader.entries()) : [];
  const entries = all.filter((e) => e && (e.id === CONN_ID || e.id === `include:${CONN_ID}`));
  dbg('loader entries: ' + (ctx.loader ? entries.map((e) => e.id).join(',') : 'no ctx.loader'));
  for (const entry of entries) {
    const cur = entry.options?.config ?? {};
    if (cur.url === desired) continue;
    try {
      await entry.update({ config: { ...cur, url: desired } }, false, true);
      dbg(`entry.update ok ${desired}`);
    } catch (e) {
      dbg(`entry.update fail: ${String(e?.message || e)}`);
    }
  }
}

export function apply(ctx, config) {
  dbg(`apply ip=${config.ip} port=${config.port}`);
  let dead = false;
  let timer;
  const attempt = async (n) => {
    if (dead) return;
    try {
      await syncConnection(ctx, config);
      dbg(`sync ok attempt ${n}`);
    } catch (e) {
      dbg(`sync fail ${n}: ${String(e?.message || e)}`);
      if (!dead) timer = setTimeout(() => attempt(n + 1), Math.min(30000, 5000 * n));
    }
  };
  timer = setTimeout(() => attempt(1), 1500);
  ctx.effect(() => () => { dead = true; clearTimeout(timer); });
}
