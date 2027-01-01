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
  function start() {
    if (started || typeof RegisterCommBusListener !== 'function') return;
    started = true;
    bus = RegisterCommBusListener(ready);
    bus.on('DH8D_COV_GET', get);
    bus.on('DH8D_NAVQ', find);
    try { facility(() => {}); } catch (e) { /* asked for again with the first question */ }
    setInterval(tick, 30);
  }
  const t = setInterval(() => { start(); if (started) clearInterval(t); }, 500);
  if (typeof BaseInstrument === 'function' && typeof registerInstrument === 'function')
    registerInstrument('dh8dfs-bridge', class extends BaseInstrument { get templateID() { return 'DH8D_BRIDGE'; } get isInteractive() { return false; } });
})();
