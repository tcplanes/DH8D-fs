#include "wx_disp.h"
#include "terr_db.h"
#include <cmath>
#include <cstdint>
#include <cstring>
#include <vector>
#ifdef _MSFS_WASM
#include <MSFS/Render/nanovg.h>
#endif

namespace dh8 {
namespace wx_disp {
namespace {
const int NRAD = 90, NB = 128, NSEG = 8, GW = 512, GH = 256;
const double HALF = wx_disp::SCAN_HALF, HALF_SECT = wx_disp::SCAN_HALF_SECT, SCAN_DPS = 30, BEAM_DEG = 8, FT = 3.28084, RE43 = 8495000.0;
const double DEG = M_PI / 180;

struct Radial {
  bool valid = false;
  double lat = 0, lon = 0, hdg = 0;
  float jp[NSEG], ja[NSEG];        // jitter: perpendicular (fraction of the radial width), along (fraction of a segment)
  uint8_t gl[NB];
};
struct Unit {
  Radial r[NRAD];
  double th = -HALF, dir = 1, t_last = -1, t_up = -1;
  int last_k = -1;
  double g_range = -1; int g_mode = -1; bool g_sect = false;
  std::vector<uint8_t> px;
  int img = 0; void *vg = nullptr; bool dirty = false;
  In cur;
  uint32_t rng = 12345;
};
Unit gU[2];

// texel -> radial / bin (the same for every unit and range)
struct Map { bool built = false; std::vector<int16_t> rad; std::vector<uint8_t> bin; std::vector<int> start; std::vector<uint32_t> idx; };
Map gM;
const Map &tmap() {
  if (gM.built) return gM;
  gM.built = true; gM.rad.assign(GW * GH, -1); gM.bin.assign(GW * GH, 0);
  std::vector<int> cnt(NRAD, 0);
  for (int j = 0; j < GH; j++) for (int i = 0; i < GW; i++) {
    const double x = (i + 0.5 - GW / 2.0) / (GW / 2.0), y = (GH - j - 0.5) / GH;   // R = 1, row 0 at the top
    const double r = std::sqrt(x * x + y * y), az = std::atan2(x, y) / DEG;
    if (r > 1 || az < -HALF || az >= HALF) continue;
    const int k = (int)std::floor(az + HALF);
    gM.rad[j * GW + i] = (int16_t)k; gM.bin[j * GW + i] = (uint8_t)std::fmin(NB - 1, r * NB); cnt[k]++;
  }
  gM.start.assign(NRAD + 1, 0);
  for (int k = 0; k < NRAD; k++) gM.start[k + 1] = gM.start[k] + cnt[k];
  gM.idx.assign(gM.start[NRAD], 0);
  std::vector<int> f(gM.start.begin(), gM.start.end());
  for (int t = 0; t < GW * GH; t++) if (gM.rad[t] >= 0) gM.idx[f[gM.rad[t]]++] = (uint32_t)t;
  return gM;
}

inline double urand(Unit &u) { u.rng = u.rng * 1664525u + 1013904223u; return ((u.rng >> 8) + 0.5) / 16777216.0; }

void level_rgb(int lv, int mode, uint8_t *p) {
  static const uint8_t WX[5][3] = {{0, 0, 0}, {26, 230, 26}, {255, 235, 26}, {255, 38, 26}, {255, 102, 255}};
  static const uint8_t MP[5][3] = {{0, 0, 0}, {51, 219, 255}, {255, 235, 26}, {255, 102, 255}, {255, 102, 255}};
  const uint8_t *c = mode == 4 ? MP[lv] : WX[lv];
  p[0] = c[0]; p[1] = c[1]; p[2] = c[2]; p[3] = lv ? 255 : 0;
}

void raster(Unit &u, int k) {
  const Map &m = tmap();
  const Radial &rd = u.r[k];
  for (int q = m.start[k]; q < m.start[k + 1]; q++) {
    const uint32_t t = m.idx[q];
    level_rgb(rd.valid ? rd.gl[m.bin[t]] : 0, u.cur.mode, &u.px[(size_t)t * 4]);
  }
  u.dirty = true;
}

// Reflectivity of the land, fixed to the ground (dB about its mean): smooth noise over cells of c NM (n / e = NM north / east), so that fields, woods and
// towns come out as patches that stay where they are from sweep to sweep.
double cell(int i, int j, uint32_t s) { uint32_t h = (uint32_t)i * 374761393u + (uint32_t)j * 668265263u + s * 2246822519u; h = (h ^ (h >> 13)) * 1274126177u; h ^= h >> 16; return (h & 0xFFFFFF) / 8388607.5 - 1; }
double land(double n, double e, double c, uint32_t s) {
  const double a = n / c, b = e / c; const int i = (int)std::floor(a), j = (int)std::floor(b);
  double u = a - i, v = b - j; u = u * u * (3 - 2 * u); v = v * v * (3 - 2 * v);
  return (cell(i, j, s) * (1 - v) + cell(i, j + 1, s) * v) * (1 - u) + (cell(i + 1, j, s) * (1 - v) + cell(i + 1, j + 1, s) * v) * u;
}

// one antenna pass over radial k with the current inputs
void sweep_radial(Unit &u, int k) {
  const In &in = u.cur;
  Radial &rd = u.r[k];
  rd.valid = true; rd.lat = in.lat; rd.lon = in.lon; rd.hdg = in.hdg_true;
  for (int m = 0; m < NSEG; m++) { rd.jp[m] = (float)(urand(u) - 0.5) * 0.7f; rd.ja[m] = (float)(urand(u) - 0.5) * 0.25f; }
  const double az = -HALF + k + 0.5, brg = (in.hdg_true + az) * DEG;
  const double cb = std::cos(brg), sb = std::sin(brg), klon = 1.0 / (60.0 * std::fmax(0.01, std::cos(in.lat * DEG)));
  const double h = in.alt_ft / FT;
  const double beam = in.tilt + (in.stab ? 0 : in.pitch * std::cos(az * DEG) - in.bank * std::sin(az * DEG));
  const double g_db = 20 * std::log10(std::fmax(0.01, in.gain));
  double maxel = -90, eprev = 0; bool have_prev = false;
  const double land_db = in.mode == 4 ? -8 : -14, kl = 60 * std::cos(std::floor(in.lat) * DEG);
  for (int b = 0; b < NB; b++) {
    rd.gl[b] = 0;
    const double dnm = (b + 0.5) / NB * in.range_nm, dm = dnm * 1852;
    double e = 0; bool water = false;
    if (terr::lookup(in.lat + dnm * cb / 60.0, in.lon + dnm * sb * klon, &e, &water) != terr::T_OK) { have_prev = false; continue; }
    const double el = std::atan2(e - dm * dm / (2 * RE43) - h, dm) / DEG;
    const double slope = have_prev ? std::atan((e - eprev) / (in.range_nm * 1852 / NB)) / DEG : 0;
    eprev = e; have_prev = true;
    if (el < maxel - 0.02) continue;     // shadowed by nearer terrain
    maxel = el;
    const double psi = std::fmin(90, std::fmax(0.3, slope - el));   // grazing angle on the local surface
    double sigma = (water ? -42 : land_db) + 10 * std::log10(std::sin(psi * DEG));
    if (!water) {   // patches smaller than the beam is wide there blur away
      const double n = in.lat * 60 + dnm * cb, ea = in.lon * kl + dnm * sb, w = 0.14 * dnm;
      sigma += 6.5 * land(n, ea, 5.0, 1) * std::fmin(1, 6 / (w + 1)) + 6 * land(n, ea, 1.9, 2) * std::fmin(1, 1.9 / (w + 0.4)) + 3 * land(n, ea, 0.7, 3) * std::fmin(1, 0.7 / (w + 0.2));
    }
    const double x = (el - beam) / BEAM_DEG;
    const double speckle = 2.0 * (urand(u) + urand(u) + urand(u) - 1.5);   // what is left of the fading
    rd.gl[b] = (uint8_t)ground_level(-24.06 * x * x + sigma + 5 + g_db + speckle);
  }
  raster(u, k);
}

void test_pattern(Unit &u) {
  for (int k = 0; k < NRAD; k++) {
    Radial &rd = u.r[k];
    rd.valid = true; rd.lat = u.cur.lat; rd.lon = u.cur.lon; rd.hdg = u.cur.hdg_true;
    for (int b = 0; b < NB; b++) {
      const int band = b * 8 / NB;   // 8 range bands: black, green, yellow, red, magenta, red, yellow, green
      static const uint8_t L[8] = {0, 1, 2, 3, 4, 3, 2, 1};
      rd.gl[b] = L[band];
    }
    raster(u, k);
  }
}

#ifdef _MSFS_WASM
NVGscissor gCapSc; NVGcompositeOperationState gCapCo; bool gCap = false;
void cap_fill(unsigned long long, NVGpaint *, NVGcompositeOperationState co, NVGscissor *sc, float, const float *, const NVGpath *, int) {
  if (sc) gCapSc = *sc;
  gCapCo = co; gCap = true;
}
std::vector<NVGvertex> gV;
#endif
}  // namespace

int ground_level(double p) { return p >= -12 ? 4 : p >= -18 ? 3 : p >= -24 ? 2 : p >= -30 ? 1 : 0; }

double sweep_angle(int s) { return s >= 0 && s < 2 ? gU[s].th : 0; }

void frame(int s, const In &in) {
  if (s < 0 || s > 1) return;
  Unit &u = gU[s];
  const Map &m = tmap(); (void)m;
  if ((int)u.px.size() != GW * GH * 4) u.px.assign(GW * GH * 4, 0);
  u.cur = in;
  if (std::fabs(in.range_nm - u.g_range) > 1e-6 || in.mode != u.g_mode || in.sect != u.g_sect) {
    const bool was_test = u.g_mode == 5;
    u.g_range = in.range_nm; u.g_mode = in.mode; u.g_sect = in.sect;
    for (Radial &r : u.r) r.valid = false;
    std::fill(u.px.begin(), u.px.end(), 0); u.dirty = true;
    if (in.mode == 5) test_pattern(u);
    else if (was_test) { u.th = -(in.sect ? HALF_SECT : HALF); u.dir = 1; }
    u.last_k = -1;
  }
  const double dt = u.t_last < 0 ? 0 : std::fmax(0, std::fmin(0.25, in.now - u.t_last));
  u.t_last = in.now;
  if (in.mode != 5) {
    const double lim = in.sect ? HALF_SECT : HALF;
    if (u.th < -lim || u.th > lim) { u.th = std::fmax(-lim, std::fmin(lim, u.th)); }
    double left = SCAN_DPS * dt;
    while (left > 1e-9) {   // walk the antenna in <= 0.5 deg steps, bouncing at the scan limits
      const double st = std::fmin(0.5, left); left -= st;
      u.th += u.dir * st;
      if (u.th >= lim) { u.th = lim; u.dir = -1; }
      if (u.th <= -lim) { u.th = -lim; u.dir = 1; }
      const int k = (int)std::fmin(NRAD - 1, std::floor(u.th + HALF));
      if (k != u.last_k) { sweep_radial(u, k); u.last_k = k; }
    }
    if (in.sect) for (int k = 0; k < NRAD; k++) if (std::fabs(-HALF + k + 0.5) > HALF_SECT && u.r[k].valid) { u.r[k].valid = false; raster(u, k); }
  }
#ifdef _MSFS_WASM
  NVGcontext *vg = g::vg();
  if (!vg) return;
  if (u.vg != (void *)vg) { u.img = 0; u.vg = vg; }
  if (!u.img) { u.img = nvgCreateImageRGBA(vg, GW, GH, NVG_IMAGE_NEAREST, u.px.data()); u.t_up = in.now; u.dirty = false; }
  else if (u.dirty && (in.now - u.t_up >= 0.1 || in.now < u.t_up)) { nvgUpdateImage(vg, u.img, u.px.data()); u.t_up = in.now; u.dirty = false; }
#endif
}

#ifdef _MSFS_WASM
// scan sector as one shape, a hair larger than the radials
static void sector(NVGcontext *vg, float cx, float cy, float R, double half, NVGcolor c) {
  nvgBeginPath(vg); nvgMoveTo(vg, cx, cy - 1);
  for (double a = -half - 0.4; a <= half + 0.41; a += (2 * half + 0.8) / 60) nvgLineTo(vg, cx + (R + 1) * (float)std::sin(a * DEG), cy + (R + 1) * (float)std::cos(a * DEG));
  nvgClosePath(vg); nvgFillColor(vg, c); nvgFill(vg);
}
#endif
void draw(int s, float cx, float cy, float R, float bright, g::Col bg) {
  if (s < 0 || s > 1) return;
  Unit &u = gU[s];
#ifdef _MSFS_WASM
  NVGcontext *vg = g::vg();
  if (!vg || u.vg != (void *)vg) return;
  const In &in = u.cur;
  const bool rain = in.src > 0 && in.src_range_nm > 0 && in.mode != 5; const double half = in.sect ? HALF_SECT : HALF;
  if (rain) sector(vg, cx, cy, R, half, nvgRGBAf(0, 0, 0, 1));
  if (rain) {
    NVGparams *pp = nvgInternalParams(vg);
    if (pp && pp->renderTriangles && pp->renderFill) {
      auto real_fill = pp->renderFill;
      gCap = false; pp->renderFill = cap_fill;
      nvgBeginPath(vg); nvgRect(vg, cx, cy, 0.5f, 0.5f); nvgFillColor(vg, nvgRGBAf(0, 0, 0, 0)); nvgFill(vg);
      pp->renderFill = real_fill; nvgBeginPath(vg);
      if (gCap) {
        float xf[6]; nvgCurrentTransform(vg, xf);
        gV.clear(); gV.reserve(NRAD * NSEG * 6);
        const double klon = 60.0 * std::cos(in.lat * DEG), Rs = in.src_range_nm;
        const double hw = 0.5 * DEG;
        for (int k = 0; k < NRAD; k++) {
          const Radial &rd = u.r[k];
          if (!rd.valid) continue;
          const double az = -HALF + k + 0.5;
          // radial origin and direction in the CURRENT aircraft frame (x right, y forward, NM)
          const double dn = (rd.lat - in.lat) * 60, de = (rd.lon - in.lon) * klon, H = in.hdg_true * DEG;
          const double ax = de * std::cos(H) - dn * std::sin(H), ay = dn * std::cos(H) + de * std::sin(H);
          const double a = (rd.hdg + az - in.hdg_true) * DEG, bx = std::sin(a), by = std::cos(a);
          const double sa0 = std::sin(az * DEG - hw), ca0 = std::cos(az * DEG - hw), sa1 = std::sin(az * DEG + hw), ca1 = std::cos(az * DEG + hw);
          for (int sg = 0; sg < NSEG; sg++) {
            const double f0 = (double)sg / NSEG, f1 = (double)(sg + 1) / NSEG;
            const double sh = rd.ja[sg] / NSEG, r0 = (f0 + sh) * in.range_nm, r1 = (f1 + sh) * in.range_nm;
            const double jp = rd.jp[sg] * ((f0 + f1) / 2 * in.range_nm) * 2 * hw;   // NM across the radial
            const double u0x = ax + r0 * bx + jp * by, u0y = ay + r0 * by - jp * bx, u1x = ax + r1 * bx + jp * by, u1y = ay + r1 * by - jp * bx;
            const float U0 = (float)(0.5 + u0x / (2 * Rs)), V0 = (float)(0.5 - u0y / (2 * Rs));
            const float U1 = (float)(0.5 + u1x / (2 * Rs)), V1 = (float)(0.5 - u1y / (2 * Rs));
            const float p0 = (float)(f0 * R), p1 = (float)(f1 * R);
            float X[4], Y[4];
            nvgTransformPoint(&X[0], &Y[0], xf, cx + p0 * (float)sa0, cy + p0 * (float)ca0);
            nvgTransformPoint(&X[1], &Y[1], xf, cx + p0 * (float)sa1, cy + p0 * (float)ca1);
            nvgTransformPoint(&X[2], &Y[2], xf, cx + p1 * (float)sa0, cy + p1 * (float)ca0);
            nvgTransformPoint(&X[3], &Y[3], xf, cx + p1 * (float)sa1, cy + p1 * (float)ca1);
            const NVGvertex v0{X[0], Y[0], U0, V0}, v1{X[1], Y[1], U0, V0}, v2{X[2], Y[2], U1, V1}, v3{X[3], Y[3], U1, V1};
            gV.push_back(v0); gV.push_back(v2); gV.push_back(v1);
            gV.push_back(v1); gV.push_back(v2); gV.push_back(v3);
          }
        }
        if (!gV.empty()) {
          NVGpaint p; std::memset(&p, 0, sizeof p);
          nvgTransformIdentity(p.xform); p.feather = 1;
          p.innerColor = p.outerColor = nvgRGBAf(bright, bright, bright, 1); p.image = in.src;
          pp->renderTriangles(pp->userPtr, &p, gCapCo, &gCapSc, gV.data(), (int)gV.size());
        }
      }
    }
  }
  if (rain) { const float a = 0.03f; sector(vg, cx, cy, R, half, nvgRGBAf(bg.r / a, bg.g / a, bg.b / a, a)); }
  // ---- ground returns / test pattern
  if (u.img) {
    nvgSave(vg);
    nvgTranslate(vg, cx, cy);
    nvgScale(vg, 1, -1);
    NVGpaint p = nvgImagePattern(vg, -R, -R, 2 * R, R, 0, u.img, bright);
    nvgBeginPath(vg); nvgRect(vg, -R, -R, 2 * R, R); nvgFillPaint(vg, p); nvgFill(vg);
    nvgRestore(vg);
  }
#else
  (void)u; (void)cx; (void)cy; (void)R; (void)bright; (void)bg;
#endif
}

void kill(NVGcontext *vg) {
  for (Unit &u : gU) {
    if (u.vg != (void *)vg) continue;
#ifdef _MSFS_WASM
    if (u.img && vg) nvgDeleteImage(vg, u.img);
#endif
    u.img = 0; u.vg = nullptr;
  }
}

void reset(int s) { if (s >= 0 && s < 2) gU[s].g_range = -1; }

}  // namespace wx_disp
}  // namespace dh8
