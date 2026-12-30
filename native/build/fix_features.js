// Rewrite the target_features custom section to exactly what the MSFS SDK clang writes ("+bulk-memory"). Binaryen
// labels memory.copy / memory.fill as "+bulk-memory-opt" too; the opcodes are the same ones SDK builds use.
//   node fix_features.js <in.wasm> <out.wasm>
'use strict';
const fs = require('fs');
const [inp, out] = process.argv.slice(2);
const b = fs.readFileSync(inp);
const leb = (buf, p) => { let r = 0, sh = 0, x; do { x = buf[p++]; r |= (x & 0x7f) << sh; sh += 7; } while (x & 0x80); return [r >>> 0, p]; };
const enc = n => { const o = []; do { let x = n & 0x7f; n >>>= 7; if (n) x |= 0x80; o.push(x); } while (n); return Buffer.from(o); };
const parts = [b.slice(0, 8)];
let p = 8;
while (p < b.length) {
  const id = b[p]; let [sz, q] = leb(b, p + 1);
  const end = q + sz;
  let keep = true;
  if (id === 0) { const [nl, r] = leb(b, q); if (b.slice(r, r + nl).toString() === 'target_features') keep = false; }
  if (keep) parts.push(b.slice(p, end));
  p = end;
}
const name = Buffer.from('target_features'), feat = Buffer.from('bulk-memory');
const payload = Buffer.concat([enc(name.length), name, enc(1), Buffer.from('+'), enc(feat.length), feat]);
parts.push(Buffer.concat([Buffer.from([0]), enc(payload.length), payload]));
fs.writeFileSync(out, Buffer.concat(parts));
new WebAssembly.Module(fs.readFileSync(out));   // still valid
