'use strict';
const fs = require('fs'), path = require('path'), cr = require('crypto'), { spawn } = require('child_process');
const cut = process.argv.indexOf('--'), [root, list, od, clang] = process.argv.slice(2, cut), flags = process.argv.slice(cut + 1);
const J = +(process.env.JOBS || 12), CACHE = path.join(__dirname, 'objcache'), t0 = Date.now();
const rx = (s) => new RegExp('^' + s.replace(/[.+?^${}()|[\]\\]/g, '\\$&').replace(/\*/g, '[^/]*') + '$');
const glob = (g) => g.split('/').reduce((dirs, part, k, all) => dirs.flatMap((d) => { const abs = path.join(root, d); if (!fs.existsSync(abs)) return [];
  return fs.readdirSync(abs, { withFileTypes: true }).filter((e) => rx(part).test(e.name) && (k === all.length - 1 ? e.isFile() : e.isDirectory())).map((e) => (d ? d + '/' : '') + e.name); }), ['']);
const src = [...new Set(fs.readFileSync(list, 'utf8').split(/\r?\n/).filter((l) => l.trim() && !l.startsWith('#')).flatMap((l) => l.trim().split(/\s+/)).flatMap(glob))].sort();
if (src.length < 20) { console.log(`only ${src.length} source files found for ${list}: stopped`); process.exit(1); }
const memo = new Map(), hash = (f) => { if (!memo.has(f)) { try { memo.set(f, cr.createHash('sha1').update(fs.readFileSync(f)).digest('hex')); } catch (e) { memo.set(f, null); } } return memo.get(f); };
const st = fs.statSync(clang), key = cr.createHash('sha1').update(JSON.stringify([flags, clang, st.size, st.mtimeMs, root])).digest('hex').slice(0, 12);
// EXTRA_DEFS (/DDH8D_EFB_SMOKE of the test build) only matters for files that name the macro: the others come from the cache of the plain build
const xdef = (process.env.EXTRA_DEFS || '').split(/\s+/).filter(Boolean), xname = xdef.map((d) => d.replace(/^[/-]D/, '').replace(/=.*/, ''));
const key0 = cr.createHash('sha1').update(JSON.stringify([flags.filter((f) => !xdef.includes(f)), clang, st.size, st.mtimeMs, root])).digest('hex').slice(0, 12), cd0 = path.join(CACHE, key0);
const names = new Map(), hasX = (f) => { if (!names.has(f)) { const s = fs.readFileSync(f, 'latin1'); names.set(f, xname.some((n) => s.includes(n))); } return names.get(f); };
const cd = path.join(CACHE, key); fs.mkdirSync(cd, { recursive: true }); fs.mkdirSync(od, { recursive: true });
const deps = (d) => fs.readFileSync(d, 'utf8').replace(/\\\r?\n/g, ' ').replace(/^.*?\.o:\s/s, '').split(/(?<!\\)\s+/).filter(Boolean).map((x) => x.replace(/\\ /g, ' '));
let hit = 0, fail = 0, i = 0, run = 0; const objs = [];
const dated = (s) => /__DATE__|__TIME__/.test(fs.readFileSync(path.join(root, s), "latin1"));
function one(s, done) {
  const n = s.replace(/\//g, '_').replace(/\.cpp$/, '.o'), o = path.join(od, n), co = path.join(cd, n), js = co + '.json'; objs.push(o);
  const take = (dir, plain) => { try { const c = path.join(dir, n), m = JSON.parse(fs.readFileSync(c + '.json', 'utf8')); if (m.o !== hash(c) || !m.d.every(([f, h]) => hash(f) === h) || (plain && m.d.some(([f]) => hasX(f)))) return false;
    fs.copyFileSync(c, o); fs.writeFileSync(o + '.err', m.err || ''); hit++; return true; } catch (e) { return false; } };
  if (!process.env.CCNOCACHE && !dated(s) && (take(cd, false) || (xdef.length && take(cd0, true)))) return done();
  const dep = co + '.d', go = (tries) => { let err = ''; const ts = Date.now();
    const p = spawn(clang, [...flags, '/clang:-MD', '/clang:-MF' + dep.replace(/\\/g, '/'), '/c', root + '/' + s, '/Fo' + o.replace(/\\/g, '/')], { windowsHide: true });
    p.stderr.on('data', (d) => { err += d; }); p.stdout.on('data', () => {});
    p.on('close', (c) => {
      // the shared memory limit of cool.sh makes clang die without a real error: try again, up to three times
      if (c && tries < 3 && !/error:/.test(err.replace(/clang[^\n]*error: (clang frontend|unable to execute|linker)[^\n]*/g, ''))) return setTimeout(() => go(tries + 1), 1500 * (tries + 1));
      fs.writeFileSync(o + '.err', err);
      if (c) { fail++; console.log('== ' + o + '\n' + err.split('\n').filter((l) => /error/.test(l)).slice(0, 5).join('\n')); return done(); }
      try { const m = { err, d: deps(dep).map((f) => [f, hash(f)]) }; fs.copyFileSync(o, co); m.o = cr.createHash('sha1').update(fs.readFileSync(co)).digest('hex'); memo.set(co, m.o); if (m.d.length && m.d.every(([f, h]) => h && fs.statSync(f).mtimeMs < ts - 500)) fs.writeFileSync(js, JSON.stringify(m)); else fs.rmSync(js, { force: true }); } catch (e) {}
      done(); }); };
  go(0);
}
(function next() { while (run < J && i < src.length) { run++; one(src[i++], () => { run--; setImmediate(next); }); }
  if (!run && i >= src.length) { fs.writeFileSync(path.join(od, 'objs.rsp'), objs.sort().map((o) => '"' + o.replace(/\\/g, '/') + '"').join('\n')); console.log(`compiled ${src.length - hit - fail}, from cache ${hit}, failed ${fail}, ${((Date.now() - t0) / 1000).toFixed(0)} s`); process.exit(fail ? 1 : 0); } })();
