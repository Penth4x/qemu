// Headless check of the browser build: load the page in Chromium over CDP, print console errors for
// <secs>, optionally type keys, then print the status line, canvas size and page log, and save a screenshot.
//   node test-headless.mjs <secs> [url] [Key,Key,...] [shot.png]    (needs server.py running)
import os from 'node:os'; import path from 'node:path';
import { spawn } from 'node:child_process';
import fs from 'node:fs';
const secs = +(process.argv[2] || 60), url = process.argv[3] || 'http://127.0.0.1:8090/index.html';
const ch = spawn('chromium', ['--headless=new', '--no-sandbox', '--disable-gpu', '--remote-debugging-port=9333',
  '--user-data-dir=' + fs.mkdtempSync(path.join(os.tmpdir(), 'k10d-chrome-')), '--window-size=900,820', 'about:blank'], { stdio: 'ignore' });
let tabs; for (let i = 0; i < 50 && !tabs; i++) { await new Promise(r => setTimeout(r, 200));
  try { tabs = await (await fetch('http://127.0.0.1:9333/json')).json(); } catch {} }
const ws = new WebSocket(tabs.find(t => t.type === 'page').webSocketDebuggerUrl);
let id = 0; const pend = new Map();
const send = (method, params = {}) => new Promise(r => { const i = ++id; pend.set(i, r); ws.send(JSON.stringify({ id: i, method, params })); });
const t0 = Date.now(), ts = () => ((Date.now() - t0) / 1000).toFixed(1) + 's';
ws.onmessage = (e) => { const m = JSON.parse(e.data);
  if (m.id && pend.has(m.id)) { pend.get(m.id)(m.result); pend.delete(m.id); return; }
  if (m.method === 'Runtime.consoleAPICalled') { const s = m.params.args.map(a => a.value ?? a.description).join(' ');
    if (!s.includes('unsupported syscall')) console.log(ts(), 'console.' + m.params.type, s.slice(0, 300)); }
  if (m.method === 'Runtime.exceptionThrown') console.log(ts(), 'EXCEPTION', JSON.stringify(m.params.exceptionDetails).slice(0, 600));
  if (m.method === 'Log.entryAdded') console.log(ts(), 'log', m.params.entry.level, m.params.entry.text.slice(0, 300), m.params.entry.url || ''); };
await new Promise(r => ws.onopen = r);
await send('Runtime.enable'); await send('Log.enable'); await send('Page.enable');
await send('Page.navigate', { url });
await new Promise(r => setTimeout(r, secs * 1000));
const keys = (process.argv[4] || '').split(',').filter(Boolean);
const kc = { ArrowDown: 40, ArrowUp: 38, ArrowLeft: 37, ArrowRight: 39, Enter: 13 };
if (keys.length) { await send('Runtime.evaluate', { expression: 'window.__k=0; addEventListener("keydown", () => window.__k++, true); document.getElementById("canvas").focus()' });
    for (const k of keys) { const p = { key: k, code: k, windowsVirtualKeyCode: kc[k] || 0 };
    await send('Input.dispatchKeyEvent', { type: 'rawKeyDown', ...p }); await new Promise(r => setTimeout(r, 300));
    await send('Input.dispatchKeyEvent', { type: 'keyUp', ...p }); await new Promise(r => setTimeout(r, 1500)); console.log(ts(), 'key', k); }
  await new Promise(r => setTimeout(r, 3000)); }
if (process.env.SAMPLE) { const seen = {};
  for (let i = 0; i < 40; i++) { const r = await send('Runtime.evaluate', { returnByValue: true, expression:
    `(()=>{const c=document.getElementById("canvas"),t=document.createElement("canvas");t.width=c.width;t.height=c.height;const x=t.getContext("2d");x.drawImage(c,0,0);const d=x.getImageData(0,0,c.width,c.height).data;let h=0;for(let i=0;i<d.length;i+=97)h=(h*31+d[i])|0;return h})()` });
    seen[r.result.value] = (seen[r.result.value] || 0) + 1; await new Promise(r => setTimeout(r, 150)); }
  console.log(ts(), 'SAMPLES distinct canvas images over 6 s:', JSON.stringify(seen)); }
const ev = await send('Runtime.evaluate', { expression: `document.getElementById("status").textContent + " | isolated=" + crossOriginIsolated + " keydowns=" + window.__k + " hasFocus=" + document.hasFocus() + " canvas=" + (c=>c.width+"x"+c.height+" css "+c.clientWidth+"x"+c.clientHeight+" style "+c.style.cssText)(document.getElementById("canvas")) + "\\nLOG:\\n" + document.getElementById("log").textContent.slice(-1500)`, returnByValue: true });
console.log(ts(), 'STATUS', ev.result.value);
const shot = await send('Page.captureScreenshot', { format: 'png' });
const out = process.argv[5] || 'k10d-web-shot.png'; fs.writeFileSync(out, Buffer.from(shot.data, 'base64')); console.log('screenshot', out);
ch.kill(); process.exit(0);
