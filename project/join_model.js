'use strict';   // node project/join_model.js   GitHub takes no file over 100 MB, so two files of the 3D model lie here in parts: this puts them together in their place
const fs = require('fs'), path = require('path'), crypto = require('crypto');
const parts = path.join(__dirname, 'model_parts'), model = path.join(__dirname, 'PackageSources/SimObjects/Airplanes/DH8D-fs/common/model');
let bad = 0;
for (const [name, sha] of Object.entries(JSON.parse(fs.readFileSync(path.join(parts, 'sha256.json'), 'utf8')))) {
  const data = Buffer.concat(fs.readdirSync(parts).filter((f) => f.startsWith(name + '.')).sort().map((f) => fs.readFileSync(path.join(parts, f))));
  const ok = crypto.createHash('sha256').update(data).digest('hex') === sha;
  if (ok) fs.writeFileSync(path.join(model, name), data); else bad++;
  console.log(name, ok ? 'joined, ' + data.length + ' bytes' : 'NOT WRITTEN: a part is missing or damaged');
}
process.exit(bad ? 1 : 0);
