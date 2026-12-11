/*
 * ESP CSI motion server
 *
 *   /ws/device   ESP boards connect here (header "Authorization: Bearer <DEVICE_KEY>")
 *                and send their motion levels 5 times per second.
 *   /ws/view     The dashboard connects here (needs a login cookie) and gets the live
 *                room state 5 times per second. It can send {"t":"recal"}.
 *   /login       Password page (VIEW_PASSWORD).
 *   /healthz     Health check for Render.
 *
 * Environment variables:
 *   PORT            set by Render (default 10000)
 *   DEVICE_KEY      shared secret the boards use
 *   VIEW_PASSWORD   password for the website
 *   SESSION_SECRET  random string used to sign login cookies
 *   NODES_JSON      optional: {"a4:f0:...": {"name": "Door wall", "x": 0, "y": 2, "z": 1.2}, "router": {...}}
 *                   x = metres along the width, y = metres along the depth, z = height
 *   ROOM_JSON       optional room size in metres: {"w": 4, "d": 4, "h": 2.8}
 */
'use strict';

const http = require('http');
const crypto = require('crypto');
const fs = require('fs');
const path = require('path');
const { WebSocketServer } = require('ws');

const PORT = parseInt(process.env.PORT || '10000', 10);
const DEVICE_KEY = process.env.DEVICE_KEY || '';
const VIEW_PASSWORD = process.env.VIEW_PASSWORD || '';
const SESSION_SECRET = process.env.SESSION_SECRET || crypto.randomBytes(32).toString('hex');
const SESSION_HOURS = 24 * 7;
const HOLD_MS = 1500;          // keep a beam "motion" this long after the last trigger
const STALE_MS = 5000;         // a board or beam with no data for this long is offline
const HISTORY = 300;           // graph points per beam (60 s at 5 per second)

if (DEVICE_KEY.length < 16 || VIEW_PASSWORD.length < 8) {
  console.error('Set DEVICE_KEY (16+ characters) and VIEW_PASSWORD (8+ characters).');
  process.exit(1);
}

let ROOM = { w: 4, d: 4, h: 2.8 };
try {
  const r = JSON.parse(process.env.ROOM_JSON || '{}');
  for (const k of ['w', 'd', 'h']) if (typeof r[k] === 'number' && r[k] > 0.5 && r[k] < 50) ROOM[k] = r[k];
} catch (e) {
  console.warn('ROOM_JSON is not valid JSON, ignoring it');
}

let NODES = {};
try {
  NODES = Object.fromEntries(Object.entries(JSON.parse(process.env.NODES_JSON || '{}'))
    .map(([k, v]) => [k.toLowerCase(), v]));
} catch (e) {
  console.warn('NODES_JSON is not valid JSON, ignoring it');
}

// ------------------------------------------------------------------ helpers

function safeEqual(a, b) {
  const x = Buffer.from(String(a)), y = Buffer.from(String(b));
  return x.length === y.length && crypto.timingSafeEqual(x, y);
}

function sign(value) {
  return crypto.createHmac('sha256', SESSION_SECRET).update(value).digest('hex');
}

function makeSession() {
  const expires = Date.now() + SESSION_HOURS * 3600 * 1000;
  return `${expires}.${sign(String(expires))}`;
}

function validSession(token) {
  if (!token) return false;
  const [expires, sig] = token.split('.');
  return sig && safeEqual(sig, sign(expires)) && Number(expires) > Date.now();
}

function cookies(req) {
  const out = {};
  for (const part of (req.headers.cookie || '').split(';')) {
    const i = part.indexOf('=');
    if (i > 0) out[part.slice(0, i).trim()] = decodeURIComponent(part.slice(i + 1).trim());
  }
  return out;
}

const MAC_RE = /^([0-9a-f]{2}:){5}[0-9a-f]{2}$/;
const num = (v, lo, hi) => (typeof v === 'number' && Number.isFinite(v) ? Math.min(hi, Math.max(lo, v)) : 0);

// Basic brute-force protection for the login form
const loginFails = new Map();   // ip -> { count, until }
function loginBlocked(ip) {
  const f = loginFails.get(ip);
  return f && f.until > Date.now();
}
function loginFailed(ip) {
  const f = loginFails.get(ip) || { count: 0, until: 0 };
  f.count += 1;
  if (f.count >= 5) { f.until = Date.now() + 5 * 60 * 1000; f.count = 0; }
  loginFails.set(ip, f);
}

// -------------------------------------------------------------------- state

const nodes = new Map();   // mac -> { mac, chip, ch, up, heap, lastSeen, links: [] }
const beams = new Map();   // key -> { key, a, b, kind, lastMotion, history: [] }
const devices = new Set(); // open board sockets

function label(mac) {
  if (NODES[mac] && NODES[mac].name) return NODES[mac].name;
  if (mac === 'router') return 'Router';
  const chip = (nodes.get(mac) || {}).chip || '?';
  return `${chip.toUpperCase().replace('ESP32S3', 'ESP32-S3')} …${mac.slice(-5)}`;
}

function handleDeviceMessage(msg) {
  if (msg.t !== 'm' || !MAC_RE.test(msg.node) || !Array.isArray(msg.links)) return;
  const links = msg.links.slice(0, 8).filter(l => l && MAC_RE.test(l.src) && (l.k === 'P' || l.k === 'R'))
    .map(l => ({
      src: l.src, kind: l.k, level: num(l.lvl, 0, 1000), metric: num(l.m, 0, 1e6),
      threshold: num(l.thr, 0, 1e6), rssi: num(l.rssi, -127, 0), pps: num(l.pps, 0, 1000),
      calLeft: typeof l.cal === 'number' && l.cal >= 0 ? l.cal : null,
    }));
  nodes.set(msg.node, {
    mac: msg.node, chip: String(msg.chip || '').slice(0, 16), ch: num(msg.ch, 0, 196),
    up: num(msg.up, 0, 1e9), heap: num(msg.heap, 0, 1e9), lastSeen: Date.now(), links,
  });
}

function computeState() {
  const now = Date.now();
  // Collect both directions of each beam
  const dirs = new Map();
  for (const n of nodes.values()) {
    if (now - n.lastSeen > STALE_MS) continue;
    for (const l of n.links) {
      // Only beams between our own boards (anything else nearby is ignored)
      if (l.kind === 'P' && !nodes.has(l.src)) continue;
      let key, a, b;
      if (l.kind === 'R') { key = `router|${n.mac}`; a = 'router'; b = n.mac; }
      else { [a, b] = [n.mac, l.src].sort(); key = `${a}|${b}`; }
      if (!dirs.has(key)) dirs.set(key, { a, b, kind: l.kind === 'R' ? 'router' : 'peer', list: [] });
      dirs.get(key).list.push(l);
    }
  }
  for (const [key, d] of dirs) {
    if (!beams.has(key)) beams.set(key, { key, a: d.a, b: d.b, kind: d.kind, lastMotion: 0, history: [] });
  }

  const out = [];
  for (const beam of beams.values()) {
    const d = dirs.get(beam.key);
    let status, value = 0, calLeft = null, rssi = [], rate = 0;
    if (!d) {
      status = 'offline';
    } else {
      rssi = d.list.map(l => l.rssi);
      rate = d.list.reduce((s, l) => s + l.pps, 0);
      const ready = d.list.filter(l => l.calLeft === null && l.threshold > 0);
      const cals = d.list.filter(l => l.calLeft !== null).map(l => l.calLeft);
      if (cals.length) calLeft = Math.max(...cals);
      if (!ready.length) {
        status = 'calibrating';
      } else {
        // Both directions cross the same air, so real movement raises both.
        // Taking the lower one stops noise in one direction (e.g. the ESP32's
        // missing gain correction) from triggering on its own.
        value = Math.min(...ready.map(l => l.level));
        if (value > 1) beam.lastMotion = now;
        status = now - beam.lastMotion < HOLD_MS ? 'motion' : 'still';
        beam.history.push(Math.round(value * 1000) / 1000);
        if (beam.history.length > HISTORY) beam.history.shift();
      }
    }
    out.push({
      key: beam.key, a: beam.a, b: beam.b, kind: beam.kind, status,
      value: Math.round(value * 1000) / 1000, cal_left: calLeft,
      label: `${label(beam.a)} ↔ ${label(beam.b)}`, rssi, rate: Math.round(rate), history: beam.history,
      dirs: d ? d.list.map(l => ({ metric: l.metric, threshold: l.threshold, pps: l.pps, cal: l.calLeft })) : [],
    });
  }
  out.sort((x, y) => x.key.localeCompare(y.key));

  const nodeList = [...nodes.values()].map(n => ({
    mac: n.mac, label: label(n.mac), chip: n.chip, channel: n.ch, online: now - n.lastSeen < STALE_MS,
    uptime: n.up, heap: n.heap, x: NODES[n.mac]?.x ?? null, y: NODES[n.mac]?.y ?? null, z: NODES[n.mac]?.z ?? null,
  }));
  if (out.some(b => b.kind === 'router')) {
    nodeList.push({ mac: 'router', label: label('router'), chip: 'router', online: true,
                    x: NODES.router?.x ?? null, y: NODES.router?.y ?? null, z: NODES.router?.z ?? null });
  }

  const st = out.map(b => b.status);
  const room = st.includes('motion') ? 'motion'
    : !st.length || st.every(s => s === 'offline') ? 'offline'
    : st.includes('calibrating') ? 'calibrating' : 'still';
  const channels = new Set(nodeList.filter(n => n.online && n.channel).map(n => n.channel));
  const warning = channels.size > 1 ? `Boards are on different Wi-Fi channels (${[...channels].join(', ')}).` : null;
  return { room, nodes: nodeList, paths: out, warning, time: now, size: ROOM };
}

// --------------------------------------------------------------------- http

const PUBLIC = path.join(__dirname, 'public');
const pages = {
  dashboard: fs.readFileSync(path.join(PUBLIC, 'index.html')),
  room: fs.readFileSync(path.join(PUBLIC, 'room.html')),
  login: fs.readFileSync(path.join(PUBLIC, 'login.html')),
};

const SECURITY_HEADERS = {
  'X-Content-Type-Options': 'nosniff',
  'X-Frame-Options': 'DENY',
  'Referrer-Policy': 'no-referrer',
};

function send(res, code, type, body, extra = {}) {
  res.writeHead(code, { 'Content-Type': type, 'Cache-Control': 'no-store', ...SECURITY_HEADERS, ...extra });
  res.end(body);
}

function clientIp(req) {
  return (req.headers['x-forwarded-for'] || '').split(',')[0].trim() || req.socket.remoteAddress;
}

const server = http.createServer((req, res) => {
  const url = new URL(req.url, 'http://x');
  const secure = req.headers['x-forwarded-proto'] === 'https';

  if (url.pathname === '/healthz') return send(res, 200, 'text/plain', 'ok');

  if (url.pathname === '/login' && req.method === 'POST') {
    const ip = clientIp(req);
    if (loginBlocked(ip)) return send(res, 429, 'text/plain', 'Too many attempts. Try again in 5 minutes.');
    let body = '';
    req.on('data', c => { body += c; if (body.length > 2048) req.destroy(); });
    req.on('end', () => {
      const password = new URLSearchParams(body).get('password') || '';
      if (!safeEqual(password, VIEW_PASSWORD)) {
        loginFailed(ip);
        return send(res, 303, 'text/plain', '', { Location: '/login?error=1' });
      }
      loginFails.delete(ip);
      const cookie = `session=${makeSession()}; HttpOnly; SameSite=Strict; Path=/; Max-Age=${SESSION_HOURS * 3600}`
        + (secure ? '; Secure' : '');
      send(res, 303, 'text/plain', '', { Location: '/', 'Set-Cookie': cookie });
    });
    return;
  }
  if (url.pathname === '/login') return send(res, 200, 'text/html; charset=utf-8', pages.login);
  if (url.pathname === '/logout') {
    return send(res, 303, 'text/plain', '', { Location: '/login', 'Set-Cookie': 'session=; Path=/; Max-Age=0' });
  }
  if (url.pathname === '/room') {
    if (!validSession(cookies(req).session)) return send(res, 303, 'text/plain', '', { Location: '/login' });
    return send(res, 200, 'text/html; charset=utf-8', pages.room);
  }
  if (url.pathname === '/') {
    if (!validSession(cookies(req).session)) return send(res, 303, 'text/plain', '', { Location: '/login' });
    return send(res, 200, 'text/html; charset=utf-8', pages.dashboard);
  }
  send(res, 404, 'text/plain', 'not found');
});

// ---------------------------------------------------------------- websockets

const deviceWss = new WebSocketServer({ noServer: true, maxPayload: 8 * 1024 });
const viewWss = new WebSocketServer({ noServer: true, maxPayload: 1024 });

server.on('upgrade', (req, socket, head) => {
  const { pathname } = new URL(req.url, 'http://x');
  if (pathname === '/ws/device') {
    const auth = req.headers.authorization || '';
    const key = auth.startsWith('Bearer ') ? auth.slice(7) : '';
    if (!safeEqual(key, DEVICE_KEY)) {
      socket.write('HTTP/1.1 401 Unauthorized\r\n\r\n');
      return socket.destroy();
    }
    return deviceWss.handleUpgrade(req, socket, head, ws => deviceWss.emit('connection', ws, req));
  }
  if (pathname === '/ws/view') {
    if (!validSession(cookies(req).session)) {
      socket.write('HTTP/1.1 401 Unauthorized\r\n\r\n');
      return socket.destroy();
    }
    return viewWss.handleUpgrade(req, socket, head, ws => viewWss.emit('connection', ws, req));
  }
  socket.destroy();
});

deviceWss.on('connection', (ws, req) => {
  devices.add(ws);
  ws.alive = true;
  ws.on('pong', () => { ws.alive = true; });
  console.log(`board connected from ${clientIp(req)} (${devices.size} online)`);
  ws.on('message', data => {
    ws.alive = true;
    try { handleDeviceMessage(JSON.parse(data)); } catch (e) { /* ignore bad message */ }
  });
  ws.on('close', () => { devices.delete(ws); console.log(`board disconnected (${devices.size} online)`); });
  ws.on('error', () => {});
});

viewWss.on('connection', ws => {
  ws.on('message', data => {
    try {
      if (JSON.parse(data).t === 'recal') {
        for (const d of devices) d.send('{"t":"recal"}');
        for (const b of beams.values()) { b.history = []; b.lastMotion = 0; }
        console.log('recalibrate sent to boards');
      }
    } catch (e) { /* ignore */ }
  });
  ws.on('error', () => {});
});

// Drop board connections that stopped answering (e.g. the board restarted)
setInterval(() => {
  for (const ws of devices) {
    if (!ws.alive) { ws.terminate(); continue; }
    ws.alive = false;
    ws.ping();
  }
}, 15000);

// Push the room state to every open dashboard 5 times per second
setInterval(() => {
  if (!viewWss.clients.size) { computeState(); return; }
  const msg = JSON.stringify(computeState());
  for (const c of viewWss.clients) if (c.readyState === 1) c.send(msg);
}, 200);

server.listen(PORT, () => console.log(`listening on port ${PORT}`));
