// dh8d-fs own terrain database (see terr_db.h), with an index file
// (a missing block = all sea only when the index says so; no index = no data) and a per-tile sample count.
// Files (build_tdb.js): tdb/index.bin "TDBI" + uint8[18 * 36] (1 = block file exists), tdb/B<lat0>_<lon0>.bin "TDB1" +
// uint32 offset[100] + tiles; tile = int16 base m, uint8 step m, uint8 n (intervals per side, 0 = 60), (n+1)^2 uint8,
// row 0 = south edge, elevation = base + q * step. Blocks load asynchronously on first use, at most MAX_BLOCKS resident.
#include "terr_db.h"
#include "../core/dh8.h"
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <vector>

namespace dh8 {
namespace terr {
namespace {
struct Block { int key = -1; int state = 0; std::vector<uint8_t> data; double used = 0; };   // 0 none, 1 loading, 2 ok, 3 sea, 4 bad
const int MAX_BLOCKS = 16;
Block gB[MAX_BLOCKS];
double gClock = 0;
int gIdxState = 0;
uint8_t gIdx[18 * 36];
// last tile (lookups come in long runs inside one tile)
int cTileKey = -1; const uint8_t *cTile = nullptr; int cN = 60; int cBase = 0; int cStep = 1; bool cSea = false;

int key_of(int la0, int lo0) { return (la0 + 90) * 1000 + (lo0 + 180); }

void on_index(const char *, const char *data, size_t len, void *) {
  if (data && len >= 4 + sizeof gIdx && std::memcmp(data, "TDBI", 4) == 0) { std::memcpy(gIdx, data + 4, sizeof gIdx); gIdxState = 2; }
  else gIdxState = 3;
  dh8::log("tdb: index %s (%u bytes)", gIdxState == 2 ? "loaded" : "MISSING - terrain shown as no data", (unsigned)len);
}

void on_file(const char *, const char *data, size_t len, void *ud) {
  const int k = (int)(intptr_t)ud;
  for (Block &b : gB) if (b.key == k && b.state == 1) {
    if (data && len >= 404 && std::memcmp(data, "TDB1", 4) == 0) { b.data.assign((const uint8_t *)data, (const uint8_t *)data + len); b.state = 2; }
    else { b.data.clear(); b.state = 4; }
    dh8::log("tdb: block %d %s (%u bytes)", k, b.state == 2 ? "loaded" : "unreadable", (unsigned)len);
  }
  cTileKey = -1;
}

Block *block(int la0, int lo0) {
  const int k = key_of(la0, lo0);
  Block *lru = nullptr;
  for (Block &b : gB) {
    if (b.key == k) { b.used = ++gClock; return &b; }
    if (b.state != 1 && (!lru || b.used < lru->used)) lru = &b;
  }
  if (!lru) return nullptr;   // every slot loading: try again later
  if (lru->key >= 0) cTileKey = -1;
  lru->key = k; lru->data.clear(); lru->used = ++gClock;
  const int bi = ((la0 + 90) / 10) * 36 + (lo0 + 180) / 10;
  if (!gIdx[bi]) { lru->state = 3; return lru; }   // no file: all sea
  lru->state = 1;
  char rel[48]; std::snprintf(rel, sizeof rel, "tdb/B%d_%d.bin", la0, lo0);
  ::dh8::read_file(rel, on_file, (void *)(intptr_t)k);
  return lru;
}
}  // namespace

bool index_state(int *st) {
  if (gIdxState == 0) { gIdxState = 1; ::dh8::read_file("tdb/index.bin", on_index, nullptr); }
  if (st) *st = gIdxState == 2 ? T_OK : T_NODATA;
  return gIdxState >= 2;
}

void forget() {
  for (Block &b : gB) b = Block();
  cTileKey = -1; gIdxState = 0;
}

int lookup(double lat, double lon, double *elev_m, bool *water, double *relief_m) {
  if (water) *water = false;
  if (relief_m) *relief_m = 0;
  int ist;
  if (!index_state(&ist)) return T_PENDING;
  if (ist != T_OK || !(lat > -89.99 && lat < 89.99) || !std::isfinite(lon)) return T_NODATA;
  while (lon >= 180) lon -= 360;
  while (lon < -180) lon += 360;
  const int la = (int)std::floor(lat), lo = (int)std::floor(lon);
  const int tk = (la + 90) * 1000 + (lo + 180);
  if (tk != cTileKey) {
    const int la0 = (int)std::floor(la / 10.0) * 10, lo0 = (int)std::floor(lo / 10.0) * 10;
    Block *b = block(la0, lo0);
    if (!b || b->state == 1) return T_PENDING;
    if (b->state == 4) return T_NODATA;
    cTile = nullptr; cSea = true;
    if (b->state == 2) {
      uint32_t off;
      std::memcpy(&off, &b->data[4 + 4 * ((la - la0) * 10 + (lo - lo0))], 4);
      if (off) {
        const int n = b->data.size() > off + 3 && b->data[off + 3] ? b->data[off + 3] : 60;
        if ((size_t)off + 4 + (size_t)(n + 1) * (n + 1) > b->data.size()) return T_NODATA;
        cTile = &b->data[off]; cN = n; cSea = false;
        int16_t base; std::memcpy(&base, cTile, 2); cBase = base; cStep = cTile[2];
      }
    }
    cTileKey = tk;
  }
  if (cSea) { *elev_m = 0; if (water) *water = true; return T_OK; }
  const uint8_t *q = cTile + 4;
  const int n = cN, w = n + 1;
  const double y = (lat - la) * n, x = (lon - lo) * n;
  int i = (int)y, j = (int)x; if (i > n - 1) i = n - 1; if (j > n - 1) j = n - 1;
  const double fy = y - i, fx = x - j;
  const uint8_t *r0 = q + i * w + j, *r1 = r0 + w;
  const double v = (1 - fy) * ((1 - fx) * r0[0] + fx * r0[1]) + fy * ((1 - fx) * r1[0] + fx * r1[1]);
  *elev_m = cBase + v * cStep;
  if (relief_m) {
    int lo4 = r0[0], hi4 = r0[0];
    for (int p : {(int)r0[1], (int)r1[0], (int)r1[1]}) { if (p < lo4) lo4 = p; if (p > hi4) hi4 = p; }
    *relief_m = (hi4 - lo4) * cStep;
  }
  if (water && cBase == 0 && r0[0] == 0 && r0[1] == 0 && r1[0] == 0 && r1[1] == 0) *water = true;   // sea cell (clamped 0)
  return T_OK;
}

}  // namespace terr
}  // namespace dh8
