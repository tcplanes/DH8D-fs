// Puts the ground services profile + script into a built aircraft or livery package and lists them in layout.json. The packager drops
// files it does not know. 2024: beside the preset's and the common aircraft.cfg; 2020 (also its livery packages): beside each aircraft.cfg.
// usage: node project/gsx/place.js <package folder> [--check]
'use strict';
const fs = require('fs'), path = require('path');
const pkg = process.argv[2], check = process.argv.includes('--check');
const L = path.join(pkg || '', 'layout.json');
if (!pkg || !fs.existsSync(L)) { console.error('no package at ' + pkg); process.exit(2); }
const files = ['gsx.cfg', 'gsx_handler.py'].map(n => [n, fs.readFileSync(path.join(__dirname, n))]);
const dirs = [], air = path.join(pkg, 'SimObjects', 'Airplanes');
(function walk(d) {
  for (const e of fs.readdirSync(d, { withFileTypes: true })) {
    if (e.isDirectory()) { if (!/^(model|texture|sound|panel|effects|liveries)/i.test(e.name)) walk(path.join(d, e.name)); }
    else if (e.name.toLowerCase() === 'aircraft.cfg') dirs.push(d);
  }
})(air);
if (!dirs.length) { console.error('no aircraft.cfg under ' + air); process.exit(2); }
const lay = JSON.parse(fs.readFileSync(L, 'utf8')); let bad = 0;
for (const d of dirs) for (const [n, b] of files) {
  const f = path.join(d, n), rel = path.relative(pkg, f).replace(/\\/g, '/'), at = lay.content.findIndex(c => c.path.toLowerCase() === rel.toLowerCase());
  if (check) {
    const ok = fs.existsSync(f) && fs.readFileSync(f).equals(b) && at >= 0 && lay.content[at].size === b.length;
    if (!ok) { bad++; console.log('MISSING ' + rel); }
    continue;
  }
  fs.writeFileSync(f, b);
  const rec = { path: rel, size: b.length, date: Number((BigInt(Math.round(fs.statSync(f).mtimeMs)) + 11644473600000n) * 10000n) };
  if (at >= 0) lay.content[at] = rec; else lay.content.push(rec);
}
if (!check) fs.writeFileSync(L, JSON.stringify(lay, null, 2));
console.log(`GROUND PROFILE ${bad ? 'FAIL' : 'PASS'} ${path.basename(pkg)}: ${dirs.length} folder(s)`);
process.exit(bad ? 1 : 0);
