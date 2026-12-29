// Headless Firefox check over WebDriver BiDi: load the page, print console errors for <secs>, then the
// status line and page log, and save a screenshot.  node test-firefox.mjs <secs> [url] [shot.png]
import { spawn } from 'node:child_process';
import fs from 'node:fs'; import os from 'node:os'; import path from 'node:path';
const secs = +(process.argv[2] || 60), url = process.argv[3] || 'http://127.0.0.1:8090/index.html';
const prof = fs.mkdtempSync(path.join(os.tmpdir(), 'k10d-ff-'));
/* FF_WEBGL=1: force WebGL on (software) so the test sees what a desktop browser with a GPU does */
if (process.env.FF_WEBGL) fs.writeFileSync(path.join(prof, 'user.js'),
  'user_pref("webgl.force-enabled", true);\nuser_pref("webgl.disabled", false);\nuser_pref("gfx.webrender.software", true);\n');
const ff = spawn('firefox', ['--headless', '--remote-debugging-port=9334', '--profile', prof, '--window-size=900,820'], { stdio: 'ignore' });
let ws;
for (let i = 0; i < 100 && !ws; i++) { await new Promise(r => setTimeout(r, 300));
  try { const w = new WebSocket('ws://127.0.0.1:9334/session'); await new Promise((ok, no) => { w.onopen = ok; w.onerror = no; }); ws = w; } catch {} }
let id = 0; const pend = new Map(); const t0 = Date.now(), ts = () => ((Date.now() - t0) / 1000).toFixed(1) + 's';
const send = (method, params = {}) => new Promise((ok, no) => { const i = ++id; pend.set(i, { ok, no }); ws.send(JSON.stringify({ id: i, method, params })); });
const seen = new Map();
ws.onmessage = (e) => { const m = JSON.parse(e.data);
  if (m.id && pend.has(m.id)) { const p = pend.get(m.id); pend.delete(m.id); m.error ? p.no(new Error(m.error + ': ' + m.message)) : p.ok(m.result); return; }
  if (m.method === 'log.entryAdded') { const s = (m.params.text || '').slice(0, 200);
    if (s.includes('unsupported syscall')) return;
    const n = (seen.get(s) || 0) + 1; seen.set(s, n); if (n <= 2) console.log(ts(), 'log', m.params.level, s); } };
await send('session.new', { capabilities: { alwaysMatch: { acceptInsecureCerts: true } } });
await send('session.subscribe', { events: ['log.entryAdded'] });
const ctx = (await send('browsingContext.getTree', {})).contexts[0].context;
await send('browsingContext.navigate', { context: ctx, url, wait: 'complete' });
await new Promise(r => setTimeout(r, secs * 1000));
const ev = await send('script.evaluate', { target: { context: ctx }, awaitPromise: false, expression:
  `document.getElementById("status").textContent + " | isolated=" + crossOriginIsolated + " webgl=" + !!document.createElement("canvas").getContext("webgl2") + "\\nLOG:\\n" + document.getElementById("log").textContent.slice(-800)` });
console.log(ts(), 'STATUS', ev.result.value);
for (const [s, n] of seen) if (n > 2) console.log('  (repeated x' + n + ')', s.slice(0, 120));
const shot = await send('browsingContext.captureScreenshot', { context: ctx });
const out = process.argv[4] || 'k10d-web-ff.png'; fs.writeFileSync(out, Buffer.from(shot.data, 'base64')); console.log('screenshot', out);
ff.kill(); process.exit(0);
