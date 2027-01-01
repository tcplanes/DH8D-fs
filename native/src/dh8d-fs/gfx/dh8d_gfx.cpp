#include <MSFS/MSFS.h>
#include <MSFS/MSFS_Render.h>
#include <MSFS/Render/nanovg.h>
#include <MSFS/Legacy/gauges.h>
#include <cstring>
#include <vector>
#include "../../gfx/screens.h"
#include "../../gfx/mapview.h"
#include "../efb/efb.h"
#include "../covers.h"

namespace dh8 {
namespace scr {

static std::vector<Screen> &screens() { static std::vector<Screen> v; return v; }
static std::vector<Device> &devices() { static std::vector<Device> v; return v; }
void register_screen(const Screen &s) { screens().push_back(s); }
void register_device(const Device &d) { devices().push_back(d); }
static int gFrames[GAUGES];
static int gCur = 0;
double now() { return run_time(); }
int frame_no() { return gFrames[gCur]; }
void stats(void (*)(const char *, double)) {}

static bool gInit = false;
static void init_all() {
  if (gInit) return;
  gInit = true;
  for (auto &s : screens()) if (s.init) s.init();
  for (auto &d : devices()) if (d.init) d.init();
}

void draw_gauge(int gauge, NVGcontext *vg, int w, int h) {
  gCur = gauge;
  const float LW = gauge == PANEL ? 4096.f : REG_W, LH = gauge == PANEL ? 3096.f : REG_H;
  g::begin(vg, gauge, w, h, LW, LH); g::cache_frame();
  if (!g::cache_keeps(gauge)) {
    nvgSave(vg);
    nvgGlobalCompositeOperation(vg, NVG_COPY);
    nvgBeginPath(vg); nvgRect(vg, 0, 0, LW, LH); nvgFillColor(vg, nvgRGBAf(0, 0, 0, 1)); nvgFill(vg);
    nvgRestore(vg);
  }
  for (auto &s : screens()) {
    if (s.gauge != gauge || !s.draw) continue;
    if (!std::strcmp(s.name, "fms_mfd")) continue;
    g::save(); if (gauge == REG) g::cached(47, 1, 0, s.draw); else s.draw(); g::restore(); g::unclip();
  }
  g::end();
  gFrames[gauge]++;
}

}  // namespace scr
}  // namespace dh8

using namespace dh8;
using namespace dh8::scr;

struct Ctx { NVGcontext *vg = nullptr; };
static Ctx gCtx[GAUGES];

static void gfx_init(int gauge, GfxCtx vctx) {
  FsContext ctx = (FsContext)vctx;
  if (gauge < 0 || gauge >= GAUGES) return;
  init_all();
  if (!gCtx[gauge].vg) {
    NVGparams p;
    memset(&p, 0, sizeof p);
    p.userPtr = ctx;               // the 64-bit FsContext itself (never through a 32-bit pointer)
    p.edgeAntiAlias = true;
    gCtx[gauge].vg = nvgCreateInternal(&p);
    if (gCtx[gauge].vg) g::cache_install(gCtx[gauge].vg);
  }
}
static void gfx_draw(int gauge, GfxCtx ctx, void *dd) {
  if (gauge < 0 || gauge >= GAUGES) return;
  if (!gCtx[gauge].vg) gfx_init(gauge, ctx);
  NVGcontext *vg = gCtx[gauge].vg;
  if (!vg) return;
  sGaugeDrawData *d = (sGaugeDrawData *)dd;
  static const int DW[GAUGES] = {4096, 1536, (int)REG_W, (int)COVER_S}, DH[GAUGES] = {3096, 1024, (int)REG_H, (int)COVER_S};
  const int w = d && d->winWidth > 0 ? d->winWidth : DW[gauge];
  const int h = d && d->winHeight > 0 ? d->winHeight : DH[gauge];
  if (gauge == EFB) { dh8d::efb::gauge_draw(vg, w, h); dh8::mapview::end_frame(gauge, vg); return; }   // EFB tablet (VCockpit02)
  if (gauge == COVER) { dh8d::covers::draw(vg, w, h); return; }
  draw_gauge(gauge, vg, w, h);
  if (gauge == PANEL) dh8::mapview::end_frame(gauge, vg);
}
static void gfx_kill(int gauge, GfxCtx) {
  if (gauge < 0 || gauge >= GAUGES || !gCtx[gauge].vg) return;
  dh8::mapview::kill_slot(gauge, gCtx[gauge].vg);
  if (gauge == EFB) dh8d::efb::charts_context(nullptr);
  g::forget_slot(gauge);
  nvgDeleteInternal(gCtx[gauge].vg);
  gCtx[gauge].vg = nullptr;
}
static void gfx_mouse(int gauge, GfxCtx, float x, float y, unsigned int f) { if (gauge == EFB) dh8d::efb::gauge_mouse(x, y, f); }

static const GfxHooks kHooks = {gfx_init, gfx_draw, gfx_kill, gfx_mouse};
static struct gfx_reg { gfx_reg() { gfx_register(&kHooks); } } gfx_reg_inst;
