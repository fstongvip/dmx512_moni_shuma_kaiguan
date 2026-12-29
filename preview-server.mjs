import http from 'node:http';
import fs from 'node:fs';
import path from 'node:path';
import { fileURLToPath } from 'node:url';

const __dirname = path.dirname(fileURLToPath(import.meta.url));
const WEB_SERVER_C = path.join(__dirname, 'User', 'web_server.c');
const PORT = Number(process.env.PORT || 3000);
const HOST = '0.0.0.0';

const MOTOR_NUM = 8;
const DEV_ST_OK = 0;
const DEV_ST_NEED_REBOOT = 1;
const DEV_ST_BAD_IP = 2;
const DEV_ST_BAD_RANGE = 3;

const SHEBEI_TYPE_SWITCH = 1;
const SHEBEI_TYPE_ANALOG = 2;
const SHEBEI_TYPE_DIGITAL = 3;
const SHEBEI_TYPE_TIAOQUAN = 4;

/**
 * Extract and unescape the C string literal array `s_index_html[]` directly
 * from User/web_server.c so the preview always matches the firmware UI.
 */
function loadEmbeddedHtml() {
  const src = fs.readFileSync(WEB_SERVER_C, 'utf8');
  const marker = 'static const char s_index_html[] =';
  const startIdx = src.indexOf(marker);
  if (startIdx === -1) {
    throw new Error('Could not find s_index_html in User/web_server.c');
  }

  let i = startIdx + marker.length;
  let out = '';

  while (i < src.length) {
    // Skip whitespace and C comments between concatenated literals
    while (i < src.length && /\s/.test(src[i])) i++;
    if (src[i] === '/' && src[i + 1] === '*') {
      const endComment = src.indexOf('*/', i + 2);
      if (endComment === -1) break;
      i = endComment + 2;
      continue;
    }
    if (src[i] === '/' && src[i + 1] === '/') {
      const endLine = src.indexOf('\n', i + 2);
      i = endLine === -1 ? src.length : endLine + 1;
      continue;
    }
    if (src[i] === ';') break;
    if (src[i] !== '"') {
      throw new Error(`Unexpected token '${src[i]}' parsing s_index_html at index ${i}`);
    }
    i++; // consume opening quote

    while (i < src.length && src[i] !== '"') {
      if (src[i] === '\\' && i + 1 < src.length) {
        const next = src[i + 1];
        if (next === 'n') out += '\n';
        else if (next === 'r') out += '\r';
        else if (next === 't') out += '\t';
        else if (next === '\\') out += '\\';
        else if (next === '"') out += '"';
        else if (next === "'") out += "'";
        else if (next === '0') out += '\0';
        else out += next;
        i += 2;
      } else {
        out += src[i++];
      }
    }
    i++; // consume closing quote
  }

  const banner =
    "<div style='background:#0c2d48;border-bottom:1px solid #0284c7;color:#bae6fd;" +
    "font:12px/1.4 -apple-system,BlinkMacSystemFont,Segoe UI,PingFang SC,sans-serif;" +
    "padding:6px 14px;text-align:center'>" +
    "固件内置 Web 上位机本地模拟预览（直接加载自 <code>User/web_server.c</code>，当前使用内存仿真数据，未连接实机）" +
    "</div>";

  return out.replace('<body>', `<body>${banner}`);
}

function isValidIpv4(str) {
  if (typeof str !== 'string') return false;
  const parts = str.trim().split('.');
  if (parts.length !== 4) return false;
  return parts.every((p) => /^\d{1,3}$/.test(p) && Number(p) >= 0 && Number(p) <= 255);
}

function makeDefaultState() {
  const dmx = new Uint8Array(512);
  for (let i = 0; i < MOTOR_NUM; i++) {
    dmx[i * 6 + 4] = 128; // speed channel neutral
  }
  const now = Date.now();
  return {
    bootMs: now,
    cfg: {
      name: 'DMX-Board-SIM',
      mac: '84:C2:E4:01:02:03',
      ip: '192.168.1.10',
      mask: '255.255.255.0',
      gw: '192.168.1.1',
      dest: '192.168.1.255',
      dmx_start: 1,
      work_mode: 0,
      type: SHEBEI_TYPE_DIGITAL,
    },
    pendingType: null,
    pendingCfg: null,
    dmx,
    hasActivity: false,
    failsafe: 0,
    resetCause: 'POR',
    motors: Array.from({ length: MOTOR_NUM }, () => ({
      p: 0,
      t: 0,
      s: 0,
      z: 0, // homed = 0 initially to simulate power-on homing
      r: 1,
      m: 0,
      homingUntil: now + 1800,
      stopHold: false,
    })),
    digitalParams: Array.from({ length: MOTOR_NUM }, () => ({
      xf: 3200,
      ms: 4000,
      ac: 8000,
      zs: 800,
      zo: 0,
      po: 0,
      az: 1,
    })),
    tqParams: Array.from({ length: MOTOR_NUM }, () => ({
      n: 3200,
      v: 4000,
    })),
  };
}

let state = makeDefaultState();
let lastTickMs = Date.now();

function stepSimulation() {
  const now = Date.now();
  const dt = Math.min(0.2, Math.max(0.001, (now - lastTickMs) / 1000));
  lastTickMs = now;

  if (state.cfg.type === SHEBEI_TYPE_DIGITAL) {
    const base = Math.max(0, state.cfg.dmx_start - 1);
    for (let i = 0; i < MOTOR_NUM; i++) {
      const m = state.motors[i];
      const prm = state.digitalParams[i];
      if (m.stopHold) {
        m.r = 0;
        m.s = 0;
        continue;
      }
      if (m.homingUntil > 0) {
        if (now >= m.homingUntil) {
          m.homingUntil = 0;
          m.z = 1;
          m.r = 0;
          m.s = 0;
          m.p = 0;
          m.t = 0;
        } else {
          m.z = 0;
          m.r = 1;
          m.s = prm.zs;
          m.p = Math.round(((m.homingUntil - now) / 1800) * prm.xf * 0.25);
        }
        continue;
      }
      if (!state.hasActivity || state.failsafe) {
        m.r = 0;
        m.s = 0;
        continue;
      }
      const chIdx = base + i * 6;
      const modeVal = chIdx + 1 < 512 ? state.dmx[chIdx + 1] : 0;
      const posVal = chIdx + 2 < 512 ? state.dmx[chIdx + 2] : 0;
      const fineVal = chIdx + 3 < 512 ? state.dmx[chIdx + 3] : 0;
      const spdVal = chIdx + 4 < 512 ? state.dmx[chIdx + 4] : 128;

      const mode = modeVal < 64 ? 0 : modeVal < 128 ? 1 : modeVal < 192 ? 2 : 3;
      m.m = mode;

      if (mode === 1 || mode === 2) {
        const dir = mode === 1 ? 1 : -1;
        const speed = Math.round((prm.ms * Math.max(10, spdVal)) / 255);
        m.s = speed * dir;
        m.r = 1;
        m.p = ((m.p + Math.round(m.s * dt)) % prm.xf + prm.xf) % prm.xf;
        m.t = m.p;
      } else if (mode === 3) {
        const target = Math.round(((posVal * 256 + fineVal) / 65535) * prm.xf);
        m.t = target;
        const diff = target - m.p;
        if (Math.abs(diff) <= 2) {
          m.p = target;
          m.s = 0;
          m.r = 0;
        } else {
          const maxStep = Math.max(1, Math.round(prm.ms * dt));
          const step = Math.sign(diff) * Math.min(Math.abs(diff), maxStep);
          m.p += step;
          m.s = Math.round(Math.sign(diff) * prm.ms);
          m.r = 1;
        }
      } else {
        m.s = 0;
        m.r = 0;
      }
    }
  } else if (state.cfg.type === SHEBEI_TYPE_TIAOQUAN) {
    for (let i = 0; i < MOTOR_NUM; i++) {
      const m = state.motors[i];
      const prm = state.tqParams[i];
      if (m.m === 1 || m.m === 2) {
        const diff = m.t - m.p;
        if (Math.abs(diff) <= 2) {
          m.p = m.t;
          m.r = 0;
          m.s = 0;
          m.m = 0;
        } else {
          const step = Math.sign(diff) * Math.min(Math.abs(diff), Math.max(1, Math.round(prm.v * dt)));
          m.p += step;
          m.r = 1;
          m.s = Math.sign(diff) * prm.v;
        }
      } else {
        m.r = 0;
        m.s = 0;
      }
    }
  }
}

function sendJson(res, status, obj) {
  const body = JSON.stringify(obj);
  res.writeHead(status, {
    'Content-Type': 'application/json; charset=utf-8',
    'Cache-Control': 'no-store',
  });
  res.end(body);
}

function readJsonBody(req) {
  return new Promise((resolve, reject) => {
    let raw = '';
    req.on('data', (chunk) => {
      raw += chunk;
      if (raw.length > 65536) {
        reject(new Error('Body too large'));
        req.destroy();
      }
    });
    req.on('end', () => {
      if (!raw.trim()) return resolve({});
      try {
        resolve(JSON.parse(raw));
      } catch {
        reject(new Error('Invalid JSON'));
      }
    });
    req.on('error', reject);
  });
}

function handleGetStatus(res) {
  stepSimulation();
  const t = state.cfg.type;
  const base = Math.max(0, state.cfg.dmx_start - 1);
  const dmxCnt = Math.min(
    Math.max(0, 512 - base),
    t === SHEBEI_TYPE_DIGITAL ? MOTOR_NUM * 6 : t === SHEBEI_TYPE_TIAOQUAN ? MOTOR_NUM : 16
  );

  const payload = {
    name: state.cfg.name,
    mac: state.cfg.mac,
    ip: state.cfg.ip,
    type: t,
    dmx_start: base + 1,
    mode: state.cfg.work_mode,
    uptime_ms: Date.now() - state.bootMs,
    failsafe: state.failsafe,
    reset: state.resetCause,
    dmx: Array.from(state.dmx.subarray(base, base + dmxCnt)),
  };

  if (t === SHEBEI_TYPE_DIGITAL || t === SHEBEI_TYPE_TIAOQUAN) {
    payload.motors = state.motors.map((m, i) => ({
      p: m.p,
      t: m.t,
      s: m.s,
      z: t === SHEBEI_TYPE_TIAOQUAN ? (m.p > 0 ? 1 : 0) : m.z,
      r: m.r,
      m: m.m,
      x: t === SHEBEI_TYPE_TIAOQUAN ? state.tqParams[i].n : state.digitalParams[i].xf,
    }));
  }

  sendJson(res, 200, payload);
}

function handleGetCfg(res) {
  const c = state.cfg;
  sendJson(res, 200, {
    name: c.name,
    ip: c.ip,
    mask: c.mask,
    gw: c.gw,
    dest: c.dest,
    dmx_start: c.dmx_start,
    work_mode: c.work_mode,
    type: c.type,
  });
}

function handleSetCfg(body, res) {
  let needReboot = false;
  const next = { ...state.cfg };

  if (typeof body.name === 'string') {
    next.name = body.name.slice(0, 20);
  }
  for (const k of ['ip', 'mask', 'gw', 'dest']) {
    if (body[k] !== undefined) {
      if (!isValidIpv4(body[k])) return sendJson(res, 200, { st: DEV_ST_BAD_IP });
      if (next[k] !== body[k].trim()) needReboot = true;
      next[k] = body[k].trim();
    }
  }
  if (body.dmx_start !== undefined) {
    const v = Number(body.dmx_start);
    if (!Number.isInteger(v) || v < 1 || v > 512) return sendJson(res, 200, { st: DEV_ST_BAD_RANGE });
    next.dmx_start = v;
  }
  if (body.work_mode !== undefined) {
    const v = Number(body.work_mode);
    if (!Number.isInteger(v) || v < 0 || v > 2) return sendJson(res, 200, { st: DEV_ST_BAD_RANGE });
    if (next.work_mode !== v) needReboot = true;
    next.work_mode = v;
  }

  state.cfg = next;
  sendJson(res, 200, { st: needReboot ? DEV_ST_NEED_REBOOT : DEV_ST_OK });
}

function handleSetType(body, res) {
  const nt = Number(body.type);
  if (!Number.isInteger(nt) || nt < SHEBEI_TYPE_SWITCH || nt > SHEBEI_TYPE_TIAOQUAN) {
    return sendJson(res, 200, { st: DEV_ST_BAD_RANGE });
  }
  const changed = state.cfg.type !== nt;
  state.pendingType = nt;
  if (!changed) return sendJson(res, 200, { st: DEV_ST_OK });
  setTimeout(() => {
    const prevCfg = state.cfg;
    state = makeDefaultState();
    state.cfg = { ...prevCfg, type: nt };
    state.resetCause = 'SW';
  }, 350);
  sendJson(res, 200, { st: DEV_ST_NEED_REBOOT });
}

function handleGetParams(res) {
  const t = state.cfg.type;
  if (t === SHEBEI_TYPE_DIGITAL) {
    sendJson(res, 200, { type: t, items: state.digitalParams });
  } else if (t === SHEBEI_TYPE_TIAOQUAN) {
    sendJson(res, 200, { type: t, items: state.tqParams });
  } else {
    sendJson(res, 200, { type: t, items: [] });
  }
}

function handleSetParams(body, res) {
  const t = state.cfg.type;
  if (body.action === 'save') {
    return sendJson(res, 200, { st: DEV_ST_OK });
  }
  if (body.action === 'reinit') {
    const rid = body.id === undefined ? 255 : Number(body.id);
    const now = Date.now();
    for (let i = 0; i < MOTOR_NUM; i++) {
      if (rid === 255 || rid === i) {
        state.motors[i].homingUntil = now + 1800;
        state.motors[i].z = 0;
        state.motors[i].stopHold = false;
      }
    }
    return sendJson(res, 200, { st: DEV_ST_OK });
  }

  const id = Number(body.id);
  if (!Number.isInteger(id) || id < 0 || id >= MOTOR_NUM) {
    return sendJson(res, 200, { st: DEV_ST_BAD_RANGE });
  }

  if (t === SHEBEI_TYPE_TIAOQUAN) {
    const cur = state.tqParams[id];
    const n = body.n !== undefined ? Number(body.n) : cur.n;
    const v = body.v !== undefined ? Number(body.v) : cur.v;
    if (!Number.isFinite(n) || n < 1 || n > 65535 || !Number.isFinite(v) || v < 500 || v > 25000) {
      return sendJson(res, 200, { st: DEV_ST_BAD_RANGE });
    }
    state.tqParams[id] = { n: Math.round(n), v: Math.round(v) };
    return sendJson(res, 200, { st: DEV_ST_OK });
  }

  if (t === SHEBEI_TYPE_DIGITAL) {
    const cur = state.digitalParams[id];
    const next = {
      xf: body.xf !== undefined ? Number(body.xf) : cur.xf,
      ms: body.ms !== undefined ? Number(body.ms) : cur.ms,
      ac: body.ac !== undefined ? Number(body.ac) : cur.ac,
      zs: body.zs !== undefined ? Number(body.zs) : cur.zs,
      zo: body.zo !== undefined ? Number(body.zo) : cur.zo,
      po: body.po !== undefined ? Number(body.po) : cur.po,
      az: body.az !== undefined ? Number(body.az) : cur.az,
    };
    if (
      next.xf < 800 || next.xf > 25600 ||
      next.ms < 500 || next.ms > 25000 ||
      next.ac < 1000 || next.ac > 50000 ||
      next.zs < 300 || next.zs > 2500 ||
      next.zo < -3200 || next.zo > 3200 ||
      next.po < 0 || next.po > 2000 ||
      (next.az !== 0 && next.az !== 1)
    ) {
      return sendJson(res, 200, { st: DEV_ST_BAD_RANGE });
    }
    state.digitalParams[id] = next;
    return sendJson(res, 200, { st: DEV_ST_OK });
  }

  sendJson(res, 200, { st: DEV_ST_BAD_RANGE });
}

function handleCmd(body, res) {
  const t = state.cfg.type;
  const base = Math.max(0, state.cfg.dmx_start - 1);
  const cmd = body.cmd;

  if (cmd === 'd') {
    const ch = Number(body.ch);
    const val = Number(body.val);
    if (!Number.isInteger(ch) || ch < 1 || ch > 512 || !Number.isInteger(val) || val < 0 || val > 255 || base + ch - 1 >= 512) {
      return sendJson(res, 200, { st: DEV_ST_BAD_RANGE });
    }
    state.dmx[base + ch - 1] = val;
    state.hasActivity = true;
    state.failsafe = 0;
    return sendJson(res, 200, { st: DEV_ST_OK });
  }

  if (cmd === 'all') {
    const val = Number(body.val);
    if (!Number.isInteger(val) || val < 0 || val > 255) {
      return sendJson(res, 200, { st: DEV_ST_BAD_RANGE });
    }
    for (let i = 0; i < 16 && base + i < 512; i++) {
      state.dmx[base + i] = val;
    }
    state.hasActivity = true;
    state.failsafe = 0;
    return sendJson(res, 200, { st: DEV_ST_OK });
  }

  if (cmd === 'm') {
    const id = Number(body.id);
    const val = Number(body.val);
    if (!Number.isInteger(val) || val < 0 || val > 2 || !Number.isInteger(id) || id < 0 || (id >= MOTOR_NUM && id !== 255)) {
      return sendJson(res, 200, { st: DEV_ST_BAD_RANGE });
    }
    state.hasActivity = true;
    state.failsafe = 0;
    for (let i = 0; i < MOTOR_NUM; i++) {
      if (id !== 255 && id !== i) continue;
      const m = state.motors[i];
      if (t === SHEBEI_TYPE_TIAOQUAN) {
        m.m = val;
        if (val === 0) {
          m.r = 0;
          m.s = 0;
        } else {
          m.t = val === 1 ? state.tqParams[i].n : 0;
          m.r = 1;
        }
      } else if (t === SHEBEI_TYPE_DIGITAL) {
        if (base + i * 6 + 1 < 512) state.dmx[base + i * 6 + 1] = val === 0 ? 0 : val === 1 ? 96 : 160;
        if (val === 0) {
          m.stopHold = true;
          m.homingUntil = 0;
          m.z = 1;
          m.r = 0;
          m.s = 0;
        } else {
          m.stopHold = false;
        }
      }
    }
    return sendJson(res, 200, { st: DEV_ST_OK });
  }

  if (cmd === 'z') {
    const id = Number(body.id);
    if (!Number.isInteger(id) || id < 0 || (id >= MOTOR_NUM && id !== 255)) {
      return sendJson(res, 200, { st: DEV_ST_BAD_RANGE });
    }
    const now = Date.now();
    for (let i = 0; i < MOTOR_NUM; i++) {
      if (id !== 255 && id !== i) continue;
      if (t === SHEBEI_TYPE_TIAOQUAN) {
        state.motors[i].m = 0;
        state.motors[i].r = 0;
        state.motors[i].s = 0;
      } else if (t === SHEBEI_TYPE_DIGITAL) {
        state.motors[i].stopHold = false;
        state.motors[i].z = 0;
        state.motors[i].homingUntil = now + 1800;
        state.motors[i].r = 1;
      }
    }
    return sendJson(res, 200, { st: DEV_ST_OK });
  }

  sendJson(res, 400, { st: DEV_ST_BAD_RANGE });
}

const server = http.createServer(async (req, res) => {
  const url = new URL(req.url || '/', `http://${req.headers.host || 'localhost'}`);
  const pathname = url.pathname;

  try {
    if (req.method === 'GET') {
      if (pathname === '/' || pathname === '/index.html') {
        const html = loadEmbeddedHtml();
        res.writeHead(200, {
          'Content-Type': 'text/html; charset=utf-8',
          'Cache-Control': 'no-store',
        });
        return res.end(html);
      }
      if (pathname === '/favicon.ico') {
        res.writeHead(204);
        return res.end();
      }
      if (pathname === '/api/status') return handleGetStatus(res);
      if (pathname === '/api/cfg') return handleGetCfg(res);
      if (pathname === '/api/params') return handleGetParams(res);
    } else if (req.method === 'POST') {
      const body = await readJsonBody(req);
      if (pathname === '/api/cfg') return handleSetCfg(body, res);
      if (pathname === '/api/type') return handleSetType(body, res);
      if (pathname === '/api/params') return handleSetParams(body, res);
      if (pathname === '/api/cmd') return handleCmd(body, res);
      if (pathname === '/api/reboot') {
        const prevCfg = state.cfg;
        setTimeout(() => {
          state = makeDefaultState();
          state.cfg = { ...prevCfg };
          state.resetCause = 'SW';
        }, 350);
        return sendJson(res, 200, { st: DEV_ST_OK });
      }
      if (pathname === '/api/factory') {
        setTimeout(() => {
          state = makeDefaultState();
          state.resetCause = 'SW';
        }, 350);
        return sendJson(res, 200, { st: DEV_ST_NEED_REBOOT });
      }
    }

    res.writeHead(404, { 'Content-Type': 'text/plain; charset=utf-8' });
    res.end('Not Found');
  } catch (err) {
    res.writeHead(500, { 'Content-Type': 'text/plain; charset=utf-8' });
    res.end(err instanceof Error ? err.message : 'Internal Server Error');
  }
});

server.listen(PORT, HOST, () => {
  console.log(`DMX512 embedded Web UI preview listening on http://${HOST}:${PORT}`);
});
