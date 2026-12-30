#include "mapview.h"
#include "terr_disp.h"
#include "wx_disp.h"
#include <cmath>
#include <cstring>
#ifdef _MSFS_WASM
#include <MSFS/MSFS.h>
#include <MSFS/MSFS_Render.h>
#include <MSFS/MSFS_MapView.h>
#include <MSFS/Legacy/gauges.h>
#include <MSFS/Render/nanovg.h>
#define DH8_MAPVIEW 1
#endif

namespace dh8 {
namespace mapview {

enum { WXR = 0, TERR = 1, WXR2 = 2, KINDS = 3, SLOTS = 2 };
struct View {
  int id = 0;            // FsTextureId (> 0 valid)
  bool failed = false;   // creation failed once: do not retry every frame
  bool visible = false, used = false;
  // last applied settings (the API is only called on change)
  double range = -1, tilt = -99, gain = -1; int stab = -1; float cone = -1; int map = -1;
  double band_ft = -1e9;   // terrain: aircraft altitude the colour bands were last centred on
};
static View gV[SLOTS][KINDS];
static unsigned gWatch = 0;
unsigned watch(bool on) { const unsigned w = gWatch; if (on) gWatch = 0; return w; }
void keep(unsigned views) { for (int k = 0; k < KINDS; k++) if (views >> k & 1) gV[0][k].used = true; }

#ifdef DH8_MAPVIEW
static FsContext ctx_of(NVGcontext *vg) {
  if (!vg) return 0;
  NVGparams *p = nvgInternalParams(vg);
  return p ? (FsContext)p->userPtr : 0;
}
static FsContext ctx_of_current() { return ctx_of(g::vg()); }
static int cur_slot() { return 0; }   // MapViews are only used on the PANEL gauge
static const double NM = 1852.0, D2R = M_PI / 180;

static FsColor col(float r, float g, float b, float a = 1) { FsColor c; c.r = r; c.g = g; c.b = b; c.a = a; return c; }

static void wx_colors(FsContext ctx, int id, double gain, bool map) {
  // radar levels (Z: 1 / 4 / 12 / 50 mm/h = level 1 .. 4), stepped (each level duplicated so the map does not blend
  // between them), MFD palette; MAP: cyan / yellow / magenta / magenta. Rates in mm/h, gain divides them.
  const double k = 1.0 / std::fmax(0.25, std::fmin(4.0, gain));
  const FsColor face = col(0, 0, 0), gr = map ? col(0.20f, 0.86f, 1.00f) : col(0.10f, 0.90f, 0.10f), ye = col(1.00f, 0.92f, 0.10f),
                rd = map ? col(1.00f, 0.40f, 1.00f) : col(1.00f, 0.15f, 0.10f), mg = col(1.00f, 0.40f, 1.00f);
  FsRainRateColor c[9] = {{face, 0.0f},           {face, (float)(0.99 * k)}, {gr, (float)(1.0 * k)},
                          {gr, (float)(3.99 * k)}, {ye, (float)(4.0 * k)},   {ye, (float)(11.99 * k)},
                          {rd, (float)(12 * k)},  {rd, (float)(49.99 * k)},    {mg, (float)(50 * k)}};
  fsMapViewSetWeatherRadarRainColors(ctx, id, c, 9);
}

static void terr_colors(FsContext ctx, int id) {
  // altitude relative to the aircraft over -4000 .. +4000 ft, 32 steps of 250 ft (EGPWS style):
  // < -2000 black, -2000 .. -500 green, -500 .. +2000 amber, > +2000 red
  FsColor c[32];
  for (int i = 0; i < 32; i++) {
    double ft = -4000 + (i + 0.5) * 250;
    if (ft < -2000) c[i] = col(0, 0, 0);
    else if (ft < -500) c[i] = col(0.10f, 0.62f, 0.14f);
    else if (ft < 2000) c[i] = col(0.88f, 0.70f, 0.08f);
    else c[i] = col(0.90f, 0.12f, 0.08f);
  }
  fsMapViewSetAltitudeColorList(ctx, id, c, 32);
}

static View *get(int kind, FsContext ctx) {
  View &v = gV[cur_slot()][kind];
  if (!ctx) return nullptr;
  const bool wx = kind == WXR || kind == WXR2;
  if (v.id <= 0) {
    if (v.failed) return nullptr;
    unsigned w = wx ? 512 : 640, h = wx ? 512 : 640;
    int id = (int)fsMapViewCreate(ctx, w, h, wx ? FS_RENDER_IMAGE_NEAREST : 0);
    if (id <= 0) { v.failed = true; dh8::log("mapview: create %s failed (%d)", wx ? "wxr" : "terr", id); return nullptr; }
    v = View(); v.id = id;
    dh8::log("mapview: %s view %d created %ux%u", wx ? "wxr" : "terr", id, w, h);
    fsMapViewSet3D(ctx, id, false);
    fsMapViewSet2DViewFollowMode(ctx, id, true);
    fsMapViewSetBackgroundColor(ctx, id, col(0, 0, 0));
    if (wx) {
      fsMapViewSetViewMode(ctx, id, FS_MAP_VIEW_MODE_ALTITUDE);
      fsMapViewSetWeatherRadarVisibility(ctx, id, true);
      fsMapViewSetWeatherRadarMode(ctx, id, FS_MAP_VIEW_WEATHER_RADAR_MODE_HORIZONTAL);
#ifndef DH8_MSFS2020
      fsMapViewSetWeatherRadarV2(ctx, id, true);
      fsMapViewSetWeatherRadarClearColor(ctx, id, col(0, 0, 0));
      fsMapViewSetWeatherRadarScanRate(ctx, id, 120);   // data only: as live as the sim gives it, our own sweep paints
#endif
    } else {
      fsMapViewSetViewMode(ctx, id, FS_MAP_VIEW_MODE_ALTITUDE);
      fsMapViewSetWeatherRadarVisibility(ctx, id, false);
      fsMapViewSetAltitudeReference(ctx, id, FS_MAP_VIEW_ALTITUDE_REFERENCE_GEOID);
      fsMapViewSetAltitudeRangeInFeet(ctx, id, -4000, 4000);
      fsMapViewSetMapIsolinesVisibility(ctx, id, false);
      terr_colors(ctx, id);
#ifndef DH8_MSFS2020
      fsMapViewShowAirportLayer(ctx, id, false);
      fsMapViewSetMapHillShadeStrength(ctx, id, 0);
#endif
    }
  }
  if (!v.visible) { fsMapViewSetVisibility(ctx, v.id, true); v.visible = true; }
  v.used = true; gWatch |= 1u << kind;
  return &v;
}
#endif

int wxr(const WxCfg &c, int unit) {
#ifdef DH8_MAPVIEW
  FsContext ctx = ctx_of_current();
  View *v = get(unit == 1 ? WXR2 : WXR, ctx);
  if (!v) return 0;
  const int id = v->id;
  if (c.range_nm != v->range) { v->range = c.range_nm; fsMapViewSet2DViewRadiusInMeters(ctx, id, (float)std::fmin(5e6, c.range_nm * NM)); }
  if (c.gain != v->gain || (int)c.map_mode != v->map) { v->gain = c.gain; v->map = (int)c.map_mode; wx_colors(ctx, id, c.gain, c.map_mode); }
  if (c.cone_deg != v->cone) { v->cone = c.cone_deg; fsMapViewSetWeatherRadarConeAngleInRadians(ctx, id, (float)(c.cone_deg * D2R)); }
#ifndef DH8_MSFS2020
  if (c.tilt_deg != v->tilt) { v->tilt = c.tilt_deg; fsMapViewSetWeatherRadarTiltInRadians(ctx, id, c.tilt_deg * D2R, 0, 0); }
  if ((int)c.stab != v->stab) { v->stab = (int)c.stab; fsMapViewSetWeatherRadarStabilization(ctx, id, c.stab, c.stab); }
#endif
  return id;
#else
  (void)c; (void)unit;
  return 0;
#endif
}

int terr(const TerrCfg &c) {
#ifdef DH8_MAPVIEW
  FsContext ctx = ctx_of_current();
  View *v = get(TERR, ctx);
  if (!v) return 0;
  if (c.range_nm != v->range) { v->range = c.range_nm; fsMapViewSet2DViewRadiusInMeters(ctx, v->id, (float)std::fmin(5e6, c.range_nm * NM)); }
  double acf = c.acf_ft;
  if (acf < -1e8) {
    static ENUM a_alt = -1, u_ft = -1;
    if (a_alt < 0) { a_alt = get_aircraft_var_enum("PLANE ALTITUDE"); u_ft = get_units_enum("feet"); }
    acf = aircraft_varget(a_alt, u_ft, 0);
  }
  if (std::isfinite(acf) && std::fabs(acf - v->band_ft) >= 100) {
    v->band_ft = acf;
    fsMapViewSetAltitudeRangeInFeet(ctx, v->id, acf - 4000, acf + 4000);
  }
  return v->id;
#else
  (void)c;
  return 0;
#endif
}

void end_frame(int slot, NVGcontext *vg) {
  if (slot < 0 || slot >= SLOTS) return;
#ifdef DH8_MAPVIEW
  FsContext ctx = ctx_of(vg);
  for (View &v : gV[slot]) {
    if (v.id > 0 && v.visible && !v.used && ctx) { fsMapViewSetVisibility(ctx, v.id, false); v.visible = false; }
    v.used = false;
  }
#else
  (void)vg;
#endif
}

void kill_slot(int slot, NVGcontext *vg) {
  if (slot < 0 || slot >= SLOTS) return;
  g::cache_reset(); terr_disp::kill(vg); wx_disp::kill(vg);
#ifdef DH8_MAPVIEW
  FsContext ctx = ctx_of(vg);
  for (View &v : gV[slot]) {
    if (v.id > 0 && ctx) fsMapViewDelete(ctx, v.id);
    v = View();
  }
#else
  (void)vg;
  for (View &v : gV[slot]) v = View();
#endif
}

void draw(int id, float cx, float cy, float w, float h, float rot_deg, g::Col c) {
  if (id <= 0) return;
#ifdef DH8_MAPVIEW
  NVGcontext *vg = g::vg();
  if (!vg) return;
  nvgSave(vg);
  nvgTranslate(vg, cx, cy);
  g::rotate(rot_deg);
  nvgScale(vg, 1, -1);   // local: y down (texture row 0 at the top)
  NVGpaint p = nvgImagePattern(vg, -w / 2, -h / 2, w, h, 0, id, c.a);
  p.innerColor = p.outerColor = nvgRGBAf(c.r, c.g, c.b, c.a);
  nvgBeginPath(vg);
  nvgRect(vg, -w / 2, -h / 2, w, h);
  nvgFillPaint(vg, p);
  nvgFill(vg);
  nvgRestore(vg);
#else
  (void)cx; (void)cy; (void)w; (void)h; (void)rot_deg; (void)c;
#endif
}

}  // namespace mapview
}  // namespace dh8
