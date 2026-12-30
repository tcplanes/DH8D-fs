(function () {
  'use strict';
  const ROOT = '/Pages/VCockpit/Instruments/DH8D_COVERS/', PIECE = 24576, A = 'ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/';
  let bus = null, queue = [], started = false, fac = null, facUp = false;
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
  function report(tok, icao) {
    const none = () => bus.callWasm('DH8D_COV_DATA', tok + ' 0 -1 ');
    const ask = () => Coherent.call('GET_METAR_BY_IDENT', icao).then(r => {
      const s = String(r && r.metarString || '').replace(/[^\x20-\x7e]+/g, ' ').trim().slice(0, 900);
      if (!s) { none(); return; }
      const u = new Uint8Array(s.length); for (let i = 0; i < s.length; i++) u[i] = s.charCodeAt(i);
      queue.push([tok, 0, u]);
    }).catch(none);
    try { if (facUp) ask(); else fac = RegisterViewListener('JS_LISTENER_FACILITY', () => { if (!facUp) { facUp = true; ask(); } }); } catch (e) { none(); }
  }
  function get(msg) {
    if (/^0 /.test(String(msg))) { ready(); return; }
    const w = /^(\d+) wx\/([A-Z0-9]{3,4})$/.exec(text(String(msg))); if (w) { report(w[1], w[2]); return; }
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
    setInterval(tick, 30);
  }
  const t = setInterval(() => { start(); if (started) clearInterval(t); }, 500);
  if (typeof BaseInstrument === 'function' && typeof registerInstrument === 'function')
    registerInstrument('dh8dfs-bridge', class extends BaseInstrument { get templateID() { return 'DH8D_BRIDGE'; } get isInteractive() { return false; } });
})();
