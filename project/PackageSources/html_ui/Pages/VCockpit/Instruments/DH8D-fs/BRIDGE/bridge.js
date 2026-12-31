(function () {
  'use strict';
  const ROOT = '/Pages/VCockpit/Instruments/DH8D_COVERS/', PIECE = 24576, A = 'ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/';
  let bus = null, queue = [], started = false, fac = null, facUp = false, facT = 0;
  const text = s => { const i = s.indexOf('\0'); return i < 0 ? s : s.slice(0, i); };
  function b64(u, a, e) {
    const o = [];
    for (let i = a; i < e; i += 3) {
      const l = e - i, v = (u[i] << 16) | ((l > 1 ? u[i + 1] : 0) << 8) | (l > 2 ? u[i + 2] : 0);
      o.push(A[v >> 18], A[(v >> 12) & 63], l > 1 ? A[(v >> 6) & 63] : '=', l > 2 ? A[v & 63] : '=');
    }
    return o.join('');
  }
  const ready = () => bus.callWasm('DH8D_COV_DATA', '0 0 0 ');
  // the simulator's facility listener, one for everything here: f() runs as soon as it is there
  const facWait = [];
  let hooked = false;
  function hook() { if (hooked || !fac || !fac.on) return; hooked = true; for (const ev of ['SendIntersection', 'SendVor', 'SendNdb']) fac.on(ev, arrived); }
  function facility(f) {
    if (facUp) { f(); return; }
    facWait.push(f);
    if (!fac) fac = RegisterViewListener('JS_LISTENER_FACILITY', () => {
      if (facUp) return;
      facUp = true; facT = Date.now();
      hook();
      facWait.splice(0).forEach(g => g());
    }, true);
    if (facUp) hook();   // it was there at once
  }

  // ---- search for an ident in the simulator's navigation data of the whole world
  // question DH8D_NAVQ: "<ident>" or "<ident>|<region>|<airport>|<type W V N>" (exactly that one first, then every one with this ident)
  // answer DH8D_NAVR: "R|<question>", then one line per match: "<T>|<region>|<lat>|<lon>|<frequency>|<name>"
  // names of the simulator: type (1 character), region (2), airport (4), ident (5)
  const LOADS = { W: 'LOAD_INTERSECTION', V: 'LOAD_VOR', N: 'LOAD_NDB' }, MAX_MATCH = 12, waiting = new Map();
  const pad = v => String(v || '').padEnd(12, ' '), num = v => typeof v === 'number' && isFinite(v) ? v : null;
  const name12 = (t, rg, ap, id) => pad(t + rg.padEnd(2, ' ') + ap.padEnd(4, ' ') + id);
  const nameOf = f => { const s = f && f.icaoStruct; return s && s.ident ? name12(s.type, String(s.region || ''), String(s.airport || ''), s.ident) : pad(f && f.icao); };
  const placed = f => f && num(f.lat) !== null && num(f.lon) !== null && (f.lat !== 0 || f.lon !== 0);
  function arrived(f) {
    const k = nameOf(f), w = f && waiting.get(k);
    if (w) { waiting.delete(k); w.forEach(g => g(f)); }
  }
  function load(icao, ms) {
    const kind = LOADS[icao.charAt(0)]; if (!kind) return Promise.resolve(null);
    return new Promise(done => {
      let over = false, no = 0;
      const fin = f => { if (!over) { over = true; done(f || null); } }, nope = () => { if (++no >= 2) fin(null); };
      if (!waiting.has(icao)) waiting.set(icao, []);
      waiting.get(icao).push(fin); setTimeout(() => fin(null), ms);
      const st = { __Type: 'JS_ICAO', type: icao.charAt(0), region: icao.substr(1, 2).trim(), airport: icao.substr(3, 4).trim(), ident: icao.substr(7).trim() };
      for (const [k, a] of [[kind, icao], [kind + '_FROM_STRUCT', st]])   // the second form is unknown to MSFS 2020: ignored there
        try { Promise.resolve(Coherent.call(k, a)).then(ok => { if (!ok) nope(); }, nope); } catch (e) { nope(); }
    });
  }
  function line(icao, f) {
    let t = icao.charAt(0), fr = '';
    if (f && t === 'V') { const m = num(f.freqMHz); fr = m !== null ? m.toFixed(2) : ''; if (f.type === 6) t = 'I'; else if (f.type === 3 || f.type === 4) t = 'D'; }
    if (f && t === 'N') { let k = num(f.freqMHz); if (k !== null && k > 0 && k < 2) k *= 1000; fr = k !== null ? String(Math.round(k * 10) / 10) : ''; }   // kHz
    const ok = placed(f), nm = String(f && f.name || '').replace(/[|\r\n]/g, ' ').slice(0, 40);
    return [t, icao.substr(1, 2).trim(), ok ? f.lat.toFixed(7) : '', ok ? f.lon.toFixed(7) : '', fr, nm].join('|');
  }
  async function search(q) {
    const m = /^([A-Z0-9]{1,7})(?:\|([A-Z0-9]{0,2})\|([A-Z0-9]{0,4})\|([WVN]))?$/.exec(q); if (!m) return;
    const id = m[1], rg = m[2] || '', ap = m[3] || '', t = m[4] || 'W', answer = l => bus.callWasm('DH8D_NAVR', ['R|' + q].concat(l).join('\n'));
    if (rg && id.length <= 5) {
      const ic = (ap ? [name12(t, rg, ap, id)] : []).concat(name12(t, rg, '', id)), fs = await Promise.all(ic.map(i => load(i, 2000))), k = fs.findIndex(placed);
      if (k >= 0) { answer([line(ic[k], fs[k])]); return; }
    }
    let all = [];
    try { all = await Coherent.call('SEARCH_BY_IDENT', id, 0, 40); } catch (e) { all = []; }
    const hit = [];
    for (const a of Array.isArray(all) ? all : []) {
      const s = pad(typeof a === 'string' ? a : a && a.__icao);
      if (s.substr(7).trim() === id && 'WVNA'.includes(s.charAt(0)) && !hit.includes(s) && hit.length < MAX_MATCH) hit.push(s);
    }
    const fs = await Promise.all(hit.map(i => load(i, 3000)));
    answer(hit.map((i, k) => line(i, fs[k])));
  }
  // magnetic variation of the whole world from the simulator, every 2 degrees, tenths of a degree, east positive: question "+",
  // answers "M|<row>|<180 values from 180 W to 178 E>;<next row>;...", row 0 = 90 S, row 90 = 90 N
  function variation() {
    if (typeof Facilities === 'undefined' || typeof Facilities.getMagVar !== 'function') return;
    let k = 0;
    const part = () => {
      const k0 = k, rows = [];
      for (; k <= 90 && k < k0 + 13; k++) {
        const la = Math.max(-89, Math.min(89, k * 2 - 90)), r = [];
        for (let lo = -180; lo < 180; lo += 2) { const v = Number(Facilities.getMagVar(la, lo)); if (!isFinite(v)) return; r.push(Math.round((((v % 360) + 540) % 360 - 180) * 10)); }
        rows.push(r.join(','));
      }
      bus.callWasm('DH8D_NAVR', 'M|' + k0 + '|' + rows.join(';'));
      if (k <= 90) setTimeout(part, 40);
    };
    part();
  }
  function find(msg) {
    const q = text(String(msg)).trim().toUpperCase();
    if (q === '+') { try { variation(); } catch (e) { /* no answer: the module goes on with the variation at the aircraft */ } return; }
    // the listener needs a moment after it is registered
    const f = q === '-' ? () => bus.callWasm('DH8D_NAVR', 'R|-') : () => search(q);   // "-": is the search there?
    try { facility(() => { const w = facT + 2000 - Date.now(); if (w > 0) setTimeout(f, w); else f(); }); } catch (e) { /* no answer: the module goes on without it */ }
  }

  function report(tok, icao) {
    const none = () => bus.callWasm('DH8D_COV_DATA', tok + ' 0 -1 ');
    const ask = () => Coherent.call('GET_METAR_BY_IDENT', icao).then(r => {
      const s = String(r && r.metarString || '').replace(/[^\x20-\x7e]+/g, ' ').trim().slice(0, 900);
      if (!s) { none(); return; }
      const u = new Uint8Array(s.length); for (let i = 0; i < s.length; i++) u[i] = s.charCodeAt(i);
      queue.push([tok, 0, u]);
    }).catch(none);
    try { facility(ask); } catch (e) { none(); }
  }
  // first and last day of the simulator's navigation data, "NOV26DEC23/26"
  function dates(tok) {
    let s = '';
    try { s = String(SimVar.GetGameVarValue('FLIGHT NAVDATA DATE RANGE', 'string') || '').replace(/[^\x20-\x7e]+/g, '').trim().slice(0, 40); } catch (e) { s = ''; }
    if (!s) { bus.callWasm('DH8D_COV_DATA', tok + ' 0 -1 '); return; }
    const u = new Uint8Array(s.length); for (let i = 0; i < s.length; i++) u[i] = s.charCodeAt(i);
    queue.push([tok, 0, u]);
  }
  function get(msg) {
    if (/^0 /.test(String(msg))) { ready(); return; }
    const w = /^(\d+) wx\/([A-Z0-9]{3,4})$/.exec(text(String(msg))); if (w) { report(w[1], w[2]); return; }
    const n = /^(\d+) nav\/dates$/.exec(text(String(msg))); if (n) { dates(n[1]); return; }
    const m = /^(\d+) (\d{3}\/[a-z]+\d?\.(?:json|png))$/.exec(text(String(msg))); if (!m) return;
    const x = new XMLHttpRequest(), none = () => bus.callWasm('DH8D_COV_DATA', m[1] + ' 0 -1 ');
    x.open('GET', ROOT + m[2]); x.responseType = 'arraybuffer';
    x.onload = () => {
      if (x.status !== 200 && x.status !== 0 || !x.response || !x.response.byteLength) { none(); return; }
      const u = new Uint8Array(x.response);
      for (let a = 0; a < u.length; a += PIECE) queue.push([m[1], a, u]);
    };
    x.onerror = none; x.send();
  }
  function tick() {
    for (let k = 0; k < 4 && queue.length; k++) {
      const q = queue.shift();
      bus.callWasm('DH8D_COV_DATA', q[0] + ' ' + q[1] + ' ' + q[2].length + ' ' + b64(q[2], q[1], Math.min(q[1] + PIECE, q[2].length)));
    }
  }
  const COL = { b: 'green', c: 'cyan', d: 'white', e: 'yellow', f: 'magenta', g: 'yellow', h: 'red', i: 'disabled', j: 'yellow', k: 'disabled', l: 'yellow', m: 'yellow', n: 'yellow', o: 'disabled', p: 'blue' };
  const KEY = {
    L1: 'lsk_l1', L2: 'lsk_l2', L3: 'lsk_l3', L4: 'lsk_l4', L5: 'lsk_l5',
    R1: 'lsk_r1', R2: 'lsk_r2', R3: 'lsk_r3', R4: 'lsk_r4', R5: 'lsk_r5',
    DATA: 'data', NAV: 'nav', VNAV: 'vnav', DTO: 'dto', LIST: 'list', PREV: 'prev',
    FUEL: 'fuel', FPL: 'fpl', PERF: 'perf', TUNE: 'tune', MENU: 'menu', NEXT: 'next',
    BACK: 'back', CLR: 'back', MSG: 'msg', ENTER: 'enter',
    PLUSMINUS: 'plus_minus', PLUS: 'plus_minus', MINUS: 'minus',
    DOT: 'dot', SLASH: 'slash', DIV: 'slash',
    PWR: 'pwr_dim', DIM: 'pwr_dim'
  };
  let sock = null, sockWait = 0, lastSent = ['', ''], pending = 0, aircraft = 'DH8D';
  let cfgOn = false, cfgIp = '127.0.0.1', cfgPort = 8088, cfgKey = '0 127.0.0.1 8088', idle = 0;
  function mapKey(name) {
    const k = String(name || '');
    if (KEY[k]) return KEY[k];
    if (/^[A-Z]$/.test(k)) return 'key_' + k;
    if (/^[0-9]$/.test(k)) return 'key_' + k;
    return '';
  }
  function cellOf(body, at) {
    let ch = body.charAt(at) || ' ';
    if (ch === '{') ch = '\u2190';
    else if (ch === '}') ch = '\u2192';
    else if (ch === '~') ch = ' ';
    const col = body.charAt(at + 1) || 'b';
    const flags = (body.charCodeAt(at + 2) || 48) - 48;
    let styles = COL[col] || 'green';
    if (flags & 1) styles += ' r-white';
    if (flags & 2) styles += ' s-text';
    return { content: ch, styles: styles, raw: body.charAt(at) || ' ' };
  }
  function paintCells(body, overlay) {
    const lines = [];
    const stride = 11 * 24 * 3;
    for (let r = 0; r < 11; r++) {
      const cols = [];
      for (let c = 0; c < 24; c++) {
        const at = (r * 24 + c) * 3;
        let cell = cellOf(body, at);
        if (overlay && body.length >= stride * 2) {
          const over = cellOf(body, stride + at);
          if (over.raw !== ' ' && over.raw !== '~' && over.raw !== '\0') cell = over;
        }
        cols.push({ content: cell.content, styles: cell.styles });
      }
      lines.push({ rowStyle: 'fmc-row d-text', cols: cols });
    }
    return lines;
  }
  function screenOf(raw) {
    const textRaw = text(String(raw || ''));
    const nl = textRaw.indexOf('\n');
    if (nl < 0) return null;
    const unit = textRaw.slice(0, nl) === '2' ? 2 : 1;
    const rest = textRaw.slice(nl + 1);
    const split = rest.indexOf('\n');
    if (split < 0) return null;
    const head = rest.slice(0, split).split('|');
    const body = rest.slice(split + 1);
    const flags = head[7] || '0000';
    const on = flags.charAt(0) === '1';
    const overlay = flags.charAt(2) === '1';
    return {
      unit: unit,
      screen: {
        lines: paintCells(body, overlay),
        scratchpad: head[4] || '',
        message: head[5] || '',
        title: head[6] || head[0] || '',
        power: on,
        exec: false
      }
    };
  }
  function sendRaw(message) {
    if (sock && sock.readyState === 1) sock.send(message);
  }
  function publish(raw) {
    const parsed = screenOf(raw);
    if (!parsed) return;
    if (lastSent[parsed.unit - 1] === String(raw)) return;
    lastSent[parsed.unit - 1] = String(raw);
    const json = { aircraft: aircraft };
    json[parsed.unit === 2 ? 'right' : 'left'] = parsed.screen;
    sendRaw('update:wt737/dh8d:' + JSON.stringify(json));
  }
  function ask(unit) {
    if (!bus) return;
    pending = unit;
    bus.callWasm('DH8D_CDU_GET', String(unit));
  }
  function onState(msg) { publish(msg); }
  function dropSock() {
    if (!sock) return;
    const old = sock;
    sock = null;
    try { old.close(); } catch (e) { /* ignore */ }
  }
  function onCfg(msg) {
    const t = text(String(msg || '')).trim().split(/\s+/);
    const on = t[0] === '1';
    const ip = t[1] || '127.0.0.1';
    const port = parseInt(t[2], 10);
    if (!/^\d{1,3}(\.\d{1,3}){3}$/.test(ip) || !Number.isFinite(port) || port < 1 || port > 65535) return;
    const key = (on ? '1' : '0') + ' ' + ip + ' ' + port;
    if (key === cfgKey) return;
    cfgKey = key;
    cfgOn = on;
    cfgIp = ip;
    cfgPort = port;
    dropSock();
    sockWait = 0;
  }
  function askCfg() {
    if (bus) bus.callWasm('DH8D_CDU_CFG', '0');
  }
  function maintain() {
    const now = Date.now();
    if (!cfgOn) { dropSock(); return; }
    if (sock && sock.readyState === 0) {
      if (now - sockWait < 8000) return;
      try { sock.close(); } catch (e) { /* ignore */ }
      sock = null;
      sockWait = now + 30000;
      return;
    }
    if (sock && sock.readyState !== 3) return;
    if (sockWait && now < sockWait) return;
    sockWait = now;
    let next;
    try { next = new WebSocket('ws://' + cfgIp + ':' + cfgPort); } catch (e) { sock = null; sockWait = now + 30000; return; }
    sock = next;
    next.onopen = function () {
      sockWait = 0;
      lastSent[0] = '';
      lastSent[1] = '';
      sendRaw('mcduConnected');
      ask(1); ask(2);
    };
    next.onclose = function () {
      if (sock === next) sock = null;
      sockWait = Date.now() + 30000;
    };
    next.addEventListener('message', function (event) {
      const msg = String(event.data || '');
      if (msg === 'requestUpdate') {
        lastSent[0] = '';
        lastSent[1] = '';
        ask(1);
        ask(2);
        return;
      }
      const m = /^event:wt737\/dh8d:([12]):(.+)$/.exec(msg);
      if (!m || !bus) return;
      const mapped = mapKey(m[2]);
      if (mapped) bus.callWasm('DH8D_CDU_KEY', m[1] + ' ' + mapped);
    });
  }
  function start() {
    if (started || typeof RegisterCommBusListener !== 'function') return;
    started = true;
    bus = RegisterCommBusListener(ready);
    bus.on('DH8D_COV_GET', get);
    bus.on('DH8D_NAVQ', find);
    bus.on('DH8D_CDU_STATE', onState);
    bus.on('DH8D_CDU_CFG_STATE', onCfg);
    try { facility(() => {}); } catch (e) { /* asked for again with the first question */ }
    setInterval(tick, 30);
    try { aircraft = String(SimVar.GetSimVarValue('TITLE', 'string') || SimVar.GetSimVarValue('ATC MODEL', 'string') || 'DH8D'); } catch (e) { /* keep DH8D */ }
    askCfg();
    setInterval(function () {
      if (cfgOn || ++idle % 8 === 0) askCfg();   // every 2 s while the export is off
      maintain();
      if (cfgOn && sock && sock.readyState === 1) { ask(1); ask(2); }
    }, 250);
  }
  const t = setInterval(() => { start(); if (started) clearInterval(t); }, 500);
  if (typeof BaseInstrument === 'function' && typeof registerInstrument === 'function')
    registerInstrument('dh8dfs-bridge', class extends BaseInstrument { get templateID() { return 'DH8D_BRIDGE'; } get isInteractive() { return false; } });
})();
