#include <MSFS/MSFS.h>
#include <MSFS/MSFS_Render.h>
#include <MSFS/Render/nanovg.h>
#include <cmath>
#include <cstring>
#include <vector>
#include "gfx.h"
#include "mapview.h"
#include "screens.h"
#include "../core/dh8.h"

namespace dh8 {
namespace g {

namespace {
struct Cmd { int kind; NVGpaint paint; NVGcompositeOperationState op; NVGscissor sc; float fringe, sw, bounds[4]; bool hasb; int p0, np, v0, nv; };
struct Rec {
  bool valid = false; double t = -1, sent = -9; uint64_t sum = 0; uint64_t key = 0; unsigned epoch = 0; unsigned views = 0;
  std::vector<Cmd> cmd; std::vector<NVGpath> path; std::vector<NVGvertex> vert; std::vector<int> vf, vs;   // vf / vs: vertex offsets of a path
};
Rec RC[CACHE_MAX]; Rec *cur = nullptr;
unsigned gEpoch = 1;
int gSlow = 0, gMed = 0; double gTouch = -9;
unsigned long long gUser = 0;

int put(const NVGvertex *v, int n) { const int o = (int)cur->vert.size(); if (n > 0) cur->vert.insert(cur->vert.end(), v, v + n); return o; }
void put_paths(Cmd &c, const NVGpath *p, int n) {
  c.p0 = (int)cur->path.size(); c.np = n;
  for (int i = 0; i < n; i++) { cur->path.push_back(p[i]); cur->vf.push_back(put(p[i].fill, p[i].fill ? p[i].nfill : 0)); cur->vs.push_back(put(p[i].stroke, p[i].stroke ? p[i].nstroke : 0)); }
}
void w_fill(unsigned long long u, NVGpaint *pt, NVGcompositeOperationState op, NVGscissor *sc, float fr, const float *b, const NVGpath *p, int n) {
  if (cur) { Cmd c{}; c.kind = 0; c.paint = *pt; c.op = op; c.sc = *sc; c.fringe = fr; c.hasb = b != nullptr; if (b) for (int i = 0; i < 4; i++) c.bounds[i] = b[i]; put_paths(c, p, n); cur->cmd.push_back(c); return; }
  fsRenderFill(u, pt, op, sc, fr, b, p, n);
}
void w_stroke(unsigned long long u, NVGpaint *pt, NVGcompositeOperationState op, NVGscissor *sc, float fr, float sw, const NVGpath *p, int n) {
  if (cur) { Cmd c{}; c.kind = 1; c.paint = *pt; c.op = op; c.sc = *sc; c.fringe = fr; c.sw = sw; put_paths(c, p, n); cur->cmd.push_back(c); return; }
  fsRenderStroke(u, pt, op, sc, fr, sw, p, n);
}
void w_tri(unsigned long long u, NVGpaint *pt, NVGcompositeOperationState op, NVGscissor *sc, const NVGvertex *v, int n) {
  if (cur) { Cmd c{}; c.kind = 2; c.paint = *pt; c.op = op; c.sc = *sc; c.v0 = put(v, n); c.nv = n; cur->cmd.push_back(c); return; }
  fsRenderTriangles(u, pt, op, sc, v, n);
}
bool same(const Cmd &a, const Cmd &b) {
  return a.kind == b.kind && !std::memcmp(&a.paint, &b.paint, sizeof a.paint) && !std::memcmp(&a.op, &b.op, sizeof a.op) && !std::memcmp(a.sc.xform, b.sc.xform, sizeof a.sc.xform) &&
         !std::memcmp(a.sc.extent, b.sc.extent, sizeof a.sc.extent) && a.sc.use == b.sc.use && a.sc.set == b.sc.set && a.sc.mode == b.sc.mode && a.fringe == b.fringe && a.sw == b.sw;
}
bool solid(const Cmd &c) { return c.paint.image == 0 && c.paint.innerColor.a >= 0.999f && c.paint.outerColor.a >= 0.999f; }
// vertices and paths of neighbours follow each other in the pools, so joining is a longer count. Strokes and text always; single convex
// shapes from four on (a joined fill goes through the stencil, three passes). Only opaque colours: overlaps look the same
void join(Rec &r) {
  size_t o = 0; const size_t n = r.cmd.size();
  for (size_t i = 0; i < n;) {
    Cmd c = r.cmd[i]; size_t j = i + 1;
    if (c.kind == 2) { while (j < n && same(c, r.cmd[j]) && r.cmd[j].v0 == c.v0 + c.nv) c.nv += r.cmd[j++].nv; }
    else if (solid(c)) {
      const bool one = c.kind == 1 || (c.np == 1 && c.hasb && r.path[c.p0].convex);
      if (one) while (j < n && same(c, r.cmd[j]) && (c.kind == 1 || (r.cmd[j].np == 1 && r.cmd[j].hasb && r.path[r.cmd[j].p0].convex))) j++;
      if (c.kind == 0 && j - i < 4) j = i + 1;
      for (size_t k = i + 1; k < j; k++) { const Cmd &d = r.cmd[k]; c.np += d.np;
        if (c.kind == 0) { c.bounds[0] = std::fmin(c.bounds[0], d.bounds[0]); c.bounds[1] = std::fmin(c.bounds[1], d.bounds[1]); c.bounds[2] = std::fmax(c.bounds[2], d.bounds[2]); c.bounds[3] = std::fmax(c.bounds[3], d.bounds[3]); } }
    }
    r.cmd[o++] = c; i = j;
  }
  r.cmd.resize(o);
}
void fix(Rec &r) {
  for (size_t i = 0; i < r.path.size(); i++) { if (r.path[i].fill) r.path[i].fill = r.vert.data() + r.vf[i]; if (r.path[i].stroke) r.path[i].stroke = r.vert.data() + r.vs[i]; }
}
void send(Rec &r) {
  for (Cmd &c : r.cmd) {
    if (c.kind == 2) fsRenderTriangles(gUser, &c.paint, c.op, &c.sc, r.vert.data() + c.v0, c.nv);
    else if (c.kind == 1) fsRenderStroke(gUser, &c.paint, c.op, &c.sc, c.fringe, c.sw, r.path.data() + c.p0, c.np);
    else fsRenderFill(gUser, &c.paint, c.op, &c.sc, c.fringe, c.hasb ? c.bounds : nullptr, r.path.data() + c.p0, c.np);
  }
}
void clear(Rec &r) { r.cmd.clear(); r.path.clear(); r.vert.clear(); r.vf.clear(); r.vs.clear(); }
int w_del(unsigned long long u, int img) {
  if (cur) { gUser = u; fix(*cur); send(*cur); clear(*cur); }
  gEpoch++; return fsRenderDeleteTexture(u, img);
}
}  // namespace

void cache_install(NVGcontext *vg) {
  NVGparams *p = nvgInternalParams(vg);
  p->renderFill = w_fill; p->renderStroke = w_stroke; p->renderTriangles = w_tri; p->renderDeleteTexture = w_del;
}
static unsigned gCtxs = 0;
void cache_reset() { gEpoch++; gCtxs++; }
unsigned cache_ctx() { return gCtxs; }
void cache_frame() { gSlow = gMed = 0; }
static int mode() {
  static int l = -1; if (l < 0) l = lvar_id("DH8D_DRAW_CACHE");
  const int m = (int)lvar_get(l);
#ifdef DH8_MSFS2020
  return m ? m : 3;
#else
  return m ? m : 2;
#endif
}
bool cache_keeps(int gauge) {
  static int n[4] = {0, 0, 0, 0}; static unsigned c[4] = {0, 0, 0, 0}; gauge &= 3;
  if (mode() != 2 || c[gauge] != gCtxs) { n[gauge] = 0; c[gauge] = gCtxs; for (Rec &r : RC) r.sent = -9; return false; }
  if (n[gauge] <= 10) { n[gauge]++; for (Rec &r : RC) r.sent = -9; return false; }
  return true;
}
static uint64_t mix(uint64_t h, const void *p, size_t n) {
  const unsigned char *b = (const unsigned char *)p; for (; n >= 8; n -= 8, b += 8) { uint64_t v; std::memcpy(&v, b, 8); h = (h ^ v) * 0x9E3779B97F4A7C15ull; h ^= h >> 29; }
  for (; n; n--, b++) h = (h ^ *b) * 0x100000001b3ull; return h;
}
static uint64_t content(const Rec &r) {
  if (r.views) return 0;
  uint64_t h = 1469598103934665603ull;
  for (const Cmd &c : r.cmd) { if (c.kind != 2 && c.paint.image) return 0; h = mix(h, &c.paint, sizeof c.paint); h = mix(h, &c.sc.xform, sizeof c.sc.xform); h = mix(h, &c.sc.extent, sizeof c.sc.extent); const float f[4] = {c.fringe, c.sw, (float)c.kind, (float)c.np}; h = mix(h, f, sizeof f); }
  h = mix(h, r.vert.data(), r.vert.size() * sizeof(NVGvertex)); return h ? h : 1;
}
static double again(int id) { return 1.0 + 0.043 * id; }      // not all in one frame
void cache_touch() { gTouch = run_time(); }
bool cache_touched(double s) { return run_time() - gTouch < s; }

bool cache_send(int id, double period, uint64_t key) {
  if (id < 0 || id >= CACHE_MAX || !vg()) return false;
  Rec &r = RC[id]; const double t = run_time(), age = t - r.t;
  if (!r.valid || r.key != key || r.epoch != gEpoch || age < 0 || mode() == 1) return false;
  int none = 0, &n = period > 0.08 ? gSlow : period > 0.03 ? gMed : none;
  if (age >= period - 0.002 && (&n == &none || n < 1 || age > 2.5 * period)) { n++; return false; }
  gUser = nvgInternalParams(vg())->userPtr;
  mapview::keep(r.views); if (mode() != 2 || t - r.sent > again(id)) { send(r); r.sent = t; }
  return true;
}
void cache_begin(int id, uint64_t key) {
  if (cur || id < 0 || id >= CACHE_MAX) return;
  Rec &r = RC[id]; r.valid = false; r.key = key; r.epoch = gEpoch; r.t = run_time(); r.views = 0;
  clear(r); cur = &r; mapview::watch(true);
}
void cache_end(int id) {
  if (cur != &RC[id < 0 || id >= CACHE_MAX ? 0 : id]) return;
  Rec &r = *cur; cur = nullptr; r.views = mapview::watch(false);
  join(r); fix(r); gUser = vg() ? nvgInternalParams(vg())->userPtr : gUser;
  const uint64_t h = mode() == 2 ? content(r) : 0;
  if (!h || h != r.sum || r.t - r.sent > again(id) || r.t < r.sent) { send(r); r.sent = r.t; }
  r.sum = h;
  r.valid = r.epoch == gEpoch && images_loading() == 0;
}

}  // namespace g
}  // namespace dh8
