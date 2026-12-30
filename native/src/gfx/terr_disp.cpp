#include "terr_disp.h"
#include "terr_db.h"
#include <cmath>
#include <cstdint>
#include <cstring>
#include <vector>
#ifdef _MSFS_WASM
#include <MSFS/Render/nanovg.h>
#endif

namespace dh8 {
namespace terr_disp {
namespace {
const double SWEEP_DPS = 60;      // half-angle sweep rate: +-180 deg in 3 s (ARC: the visible +-90 deg in 1.5 s)
const double FT = 3.28084;
const int SBUCKETS = 720;          // 0.5 deg buckets of the one-sided sweep
const int BUCKETS = 360;           // 0.5 deg |bearing| buckets 0 .. 180
const int P = 10;                  // cell pitch, texels (ARC 11.7 / FULL 11.3 panel units)
const int ARC_H = 384, FULL_N = 480;
const float DOT_R[3] = {1.9f, 2.3f, 2.8f};   // dot radius, texels (small / medium / large)

// class looks (dim tints, brighter dots; caution / warning solid and bright)
const Style STY[C_COUNT] = {
  {{0, 0, 0}, {0, 0, 0}, 0, false},            // C_NONE
  {{6, 40, 15}, {12, 82, 31}, 0, false},       // C_G16
  {{10, 70, 25}, {17, 115, 42}, 2, false},     // C_G50
  {{20, 110, 40}, {20, 110, 40}, 0, true},     // C_GSOL (peaks top band)
  {{50, 58, 22}, {98, 102, 40}, 1, false},     // C_Y25
  {{80, 74, 22}, {155, 144, 42}, 2, false},    // C_Y50
  {{80, 18, 12}, {165, 42, 30}, 2, false},     // C_R50
  {{240, 220, 40}, {240, 220, 40}, 0, true},   // C_YSOL caution
  {{240, 40, 30}, {240, 40, 30}, 0, true},     // C_RSOL warning
  {{45, 15, 45}, {112, 46, 112}, 0, false},    // C_M16 unknown terrain
  {{9, 58, 80}, {28, 105, 140}, 1, false},     // C_C16 water at sea level
  {{62, 24, 72}, {160, 82, 188}, 2, false},    // C_TMAG
  {{12, 52, 104}, {28, 108, 192}, 2, false},   // C_TBLU
};

uint8_t gDot[3][P * P];            // dot coverage per brick texel, per size
void dots_init() {
  static bool done = false;
  if (done) return;
  done = true;
  for (int s = 0; s < 3; s++)
    for (int j = 0; j < P; j++) for (int i = 0; i < P; i++) {
      const double d = std::hypot(i + 0.5 - P / 2.0, j + 0.5 - P / 2.0);
      const double w = (DOT_R[s] + 0.6 - d) / 1.2;
      gDot[s][j * P + i] = (uint8_t)std::lround(255 * std::fmin(1.0, std::fmax(0.0, w)));
    }
}

struct Cell { int16_t x0, y0; float ux, uy; uint8_t part; int mask; };   // brick origin (texels), dot centre (radii, y up),
                                                                         // 1 inside / 2 edge (mask = bit offset)
struct Layout {
  int key = -9999;
  int w = 0, h = 0; double rt = 1, ax = 0, ay = 0;
  bool arc = false; ArcShape sh{1, 0, 1};
  float ex0 = -1, ex1 = 1, ey0 = -1, ey1 = 1;
  std::vector<Cell> cells;
  std::vector<uint8_t> bits;       // inside bits of the edge cells (P * P per edge cell)
  std::vector<int> bstart, order;  // cells by |bearing| bucket
  std::vector<int> sstart, sorder;
};
Layout gL[2];                      // [0] ARC, [1] FULL

bool inside(const Layout &L, double x, double y) {
  if (!L.arc) return x * x + y * y <= 1.0;
  const double a = std::fabs(x);
  return y >= 0 && x * x + y * y <= 1.0 && a <= L.sh.xs && a <= L.sh.xb + y * (L.sh.xs - L.sh.xb) / L.sh.yc;
}

const Layout &layout(bool arc, double half) {
  Layout &L = gL[arc ? 0 : 1];
  const int key = arc ? (int)std::lround(half * 10) : -1;
  if (L.key == key) return L;
  L = Layout(); L.key = key; L.arc = arc;
  if (arc) {
    L.sh = arc_shape(half);
    L.rt = ARC_H; L.h = ARC_H; L.w = 2 * (int)std::ceil(L.sh.xs * L.rt);
    L.ax = L.w / 2.0; L.ay = L.h;
    L.ex0 = (float)(-L.ax / L.rt); L.ex1 = -L.ex0; L.ey0 = 0; L.ey1 = 1;
  } else {
    L.rt = FULL_N / 2.0; L.w = L.h = FULL_N; L.ax = L.ay = FULL_N / 2.0;
  }
  // rows of bricks counted up from the aircraft line (row k: texel rows ay - (k+1) P .. ay - k P - 1)
  const int k0 = -(int)std::ceil((L.h - L.ay) / P), k1 = (int)std::ceil(L.ay / P) - 1;
  for (int k = k0; k <= k1; k++) {
    const int off = (k & 1) ? P / 2 : 0, ytop = (int)L.ay - (k + 1) * P;
    const int m0 = -(int)std::ceil((L.ax + off) / P) - 1, m1 = (int)std::ceil((L.w - L.ax + off) / P) + 1;
    for (int m = m0; m <= m1; m++) {
      const int xl = (int)L.ax + m * P - off;
      if (xl + P <= 0 || xl >= L.w) continue;
      int nin = 0, nall = 0; uint8_t b[P * P];
      for (int j = 0; j < P; j++) for (int i = 0; i < P; i++) {
        const int x = xl + i, y = ytop + j;
        const bool ok = x >= 0 && x < L.w && y >= 0 && y < L.h && inside(L, (x + 0.5 - L.ax) / L.rt, (L.ay - y - 0.5) / L.rt);
        b[j * P + i] = ok; nin += ok; nall++;
      }
      if (!nin) continue;
      Cell c{(int16_t)xl, (int16_t)ytop, (float)((xl + P / 2.0 - L.ax) / L.rt), (float)((L.ay - ytop - P / 2.0) / L.rt), 1, -1};
      if (nin < nall) { c.part = 2; c.mask = (int)L.bits.size(); L.bits.insert(L.bits.end(), b, b + P * P); }
      L.cells.push_back(c);
    }
  }
  // sweep order: |bearing| of the dot centre from the up direction
  std::vector<int> bk(L.cells.size()), cnt(BUCKETS + 1, 0);
  for (size_t i = 0; i < L.cells.size(); i++) {
    int b = (int)(std::fabs(std::atan2(L.cells[i].ux, L.cells[i].uy)) * 180 / M_PI * 2); if (b > BUCKETS) b = BUCKETS;
    bk[i] = b; cnt[b]++;
  }
  L.bstart.assign(BUCKETS + 2, 0);
  for (int b = 0; b <= BUCKETS; b++) L.bstart[b + 1] = L.bstart[b] + cnt[b];
  std::vector<int> fill(L.bstart.begin(), L.bstart.end());
  L.order.assign(L.cells.size(), 0);
  for (size_t i = 0; i < L.cells.size(); i++) L.order[fill[bk[i]]++] = (int)i;
  L.sstart.assign(SBUCKETS + 1, 0);
  for (size_t i = 0; i < L.cells.size(); i++) {
    double a = std::atan2(L.cells[i].uy, L.cells[i].ux) * 180 / M_PI; if (a < 0) a = L.arc ? (L.cells[i].ux > 0 ? 0 : 180) : a + 360;
    bk[i] = std::min(SBUCKETS - 1, (int)(a * 2)); L.sstart[bk[i] + 1]++;
  }
  for (int b = 0; b < SBUCKETS; b++) L.sstart[b + 1] += L.sstart[b];
  fill.assign(L.sstart.begin(), L.sstart.end() - 1); L.sorder.assign(L.cells.size(), 0);
  for (size_t i = 0; i < L.cells.size(); i++) L.sorder[fill[bk[i]]++] = (int)i;
  return L;
}

struct Unit {
  int key = -9999, img = 0; void *vg = nullptr;
  std::vector<uint8_t> px, cls;    // texels, cell classes as stamped
  double sweep = 0, side = -1, t_last = -1, t_up = -1;   // side = angle of the one-sided sweep (-1 none)
  bool dirty = false, painted = false;
  double g_range = -1; bool g_test = false;
  In snap; Bands bands{};
  double acc_hi = -1e9, acc_lo = 1e9, hi = -1e9, lo = 1e9; bool acc_any = false, st_valid = false;
  double cu = 1, su = 0, klon = 1.0 / 60, ct = 1, sn = 0;   // sweep constants (up direction, lon scale, track)
};
Unit gU[2];

// stamp quad q (0 top left, 1 top right, 2 bottom left, 3 bottom right) of a cell with the look of class k
void stamp(Unit &u, const Layout &L, const Cell &c, int q, Cls k) {
  const Style &st = STY[k];
  const uint8_t *wt = gDot[st.size];
  const int i0 = (q & 1) * (P / 2), j0 = (q >> 1) * (P / 2);
  for (int j = j0; j < j0 + P / 2; j++) {
    const int y = c.y0 + j;
    if (y < 0 || y >= L.h) continue;
    for (int i = i0; i < i0 + P / 2; i++) {
      const int x = c.x0 + i;
      if (x < 0 || x >= L.w) continue;
      if (c.part == 2 && !L.bits[c.mask + j * P + i]) continue;
      uint8_t *p = &u.px[((size_t)y * L.w + x) * 4];
      if (k == C_NONE) { p[0] = p[1] = p[2] = p[3] = 0; continue; }
      if (st.solid) { p[0] = st.dot[0]; p[1] = st.dot[1]; p[2] = st.dot[2]; p[3] = 255; continue; }
      const int w = wt[j * P + i];
      for (int n = 0; n < 3; n++) p[n] = (uint8_t)(st.tint[n] + ((st.dot[n] - st.tint[n]) * w + 127) / 255);
      p[3] = 255;
    }
  }
}

void prescan(Unit &u, const Layout &L, const In &in) {
  double hi = -1e9, lo = 1e9; bool any = false;
  for (size_t i = 0; i < L.cells.size(); i += 7) {
    const Cell &c = L.cells[i];
    const double x = c.ux * in.range_nm, y = c.uy * in.range_nm;
    const double nn = y * u.cu - x * u.su, ee = x * u.cu + y * u.su;
    double em = 0; bool w = false;
    const int st = terr::lookup(in.lat + nn / 60.0, in.lon + ee * u.klon, &em, &w);
    if (st == terr::T_PENDING) return;
    if (st == terr::T_NODATA) continue;
    if (!any || em > hi) hi = em;
    if (!any || em < lo) lo = em;
    any = true;
  }
  if (any) { u.hi = hi; u.lo = lo; u.st_valid = true; }
}

Bands make_bands(const In &in, const Unit &u) {
  Bands b{};
  b.ref_ft = in.alt_ft + (in.vs_fpm < -1000 ? 0.5 * in.vs_fpm : 0);   // descending more than 1000 fpm: the altitude in 30 s
  b.low_ft = in.gear_down ? 250 : 500;
  b.rwy_ft = in.rwy_elev_ft;
  b.pk_on = false; b.pk_en = in.peaks;
  if (in.peaks && u.st_valid) {
    const double hi_ft = u.hi * FT, lo_ft = u.lo * FT;
    if (hi_ft < b.ref_ft - b.low_ft) {          // more than 500 (250) ft above every terrain in view
      b.pk_on = true; b.pk_top = hi_ft;
      b.pk_s = hi_ft - lo_ft;                    // elevation range in view (bands: see classify)
    }
  }
  return b;
}
double test_xs() { static const double xs = arc_shape(45).xs; return xs; }
Cls test_class(double x, double y) {
  const double f = x / test_xs();
  if (f < -0.869 || f > 0.878 || y < 0 || y > 0.843) return C_NONE;
  static const Cls T[3][3] = {{C_TMAG, C_R50, C_TBLU}, {C_RSOL, C_Y50, C_YSOL}, {C_G50, C_Y25, C_G16}};
  return T[y > 0.561 ? 0 : y > 0.273 ? 1 : 2][f < -0.257 ? 0 : f < 0.309 ? 1 : 2];
}
const char *const TDB[13] = {
  "111111111001111100001111100000011110001111111000011100000001100",
  "111111111001111110001111110000111111001111111000111110000011100",
  "000111000001100111001100011001100011000000011001000111000111100",
  "000111000001100011001100011001100011000000011001000011001101100",
  "000111000001100011001100011000000011000000110001000001000001100",
  "000111000001100011001111110000000110000000110001000001000001100",
  "000111000001100011001111110000001100000001100001000001000001100",
  "000111000001100011001100011000011000000001100001000001000001100",
  "000111000001100011001100011000110000000001100001000001000001100",
  "000111000001100011001100011001110000000011000001100001000001100",
  "000111000001100111001100011001111000000011000001110001000001100",
  "000111000001111110001111110001111111000011000000111110001111111",
  "000111000001111100001111100001111111000011000000011100001111111",
};
bool test_text(Unit &u, const Layout &L, const Cell &c) {   // the part of the box inside this cell
  bool hit = false;
  for (int j = 0; j < P; j++) for (int i = 0; i < P; i++) {
    const int x = c.x0 + i, y = c.y0 + j;
    if (x < 0 || x >= L.w || y < 0 || y >= L.h) continue;
    const double f = (x + 0.5 - L.ax) / L.rt / test_xs(), v = (L.ay - y - 0.5) / L.rt;
    if (f < -0.354 || f > 0.431 || v > 0.627 || v < 0.496) continue;
    const int col = (int)std::floor((f + 0.335) / 0.01175), row = (int)std::floor((0.618 - v) / 0.00793);
    const bool on = col >= 0 && col < 63 && row >= 0 && row < 13 && TDB[row][col] == '1';
    uint8_t *p = &u.px[((size_t)y * L.w + x) * 4];
    p[0] = on ? 190 : 0; p[1] = on ? 92 : 0; p[2] = on ? 214 : 0; p[3] = 255; hit = true;
  }
  return hit;
}

// classify the 4 quads of a cell (half the lattice pitch: smoother class boundaries; the dot keeps the lattice pitch)
// and stamp the quads that changed
void paint_cell(Unit &u, const Layout &L, int ci) {
  const Cell &c = L.cells[ci];
  const In &s = u.snap;
  const double hq = P / 4.0 / L.rt;
  const double qnm = P / 2.0 / L.rt * s.range_nm;    // quad size, NM
  const int ns = qnm > 1.2 ? 4 : 1;                  // long ranges: highest of 4 samples (database spacing ~1 NM)
  for (int q = 0; q < 4; q++) {
    const double qx = c.ux + ((q & 1) ? hq : -hq), qy = c.uy + ((q >> 1) ? -hq : hq);
    Cls k = C_NONE;
    if (s.test) k = test_class(qx, qy);
    else {
      double emax = -1e9, emin = 1e9; bool any = false, pend = false, water = true, nodata = false;
      for (int n = 0; n < ns; n++) {
        const double ox = ns > 1 ? ((n & 1) ? 0.5 : -0.5) * hq : 0, oy = ns > 1 ? ((n >> 1) ? 0.5 : -0.5) * hq : 0;
        const double x = (qx + ox) * s.range_nm, y = (qy + oy) * s.range_nm;   // NM right / up
        const double nn = y * u.cu - x * u.su, ee = x * u.cu + y * u.su;        // NM north / east
        double em = 0; bool w = false;
        const int st = terr::lookup(s.lat + nn / 60.0, s.lon + ee * u.klon, &em, &w);
        if (st == terr::T_PENDING) { pend = true; break; }
        if (st == terr::T_NODATA) { nodata = true; continue; }
        any = true; water = water && w;
        if (em > emax) emax = em;
        if (em < emin) emin = em;
      }
      if (!pend) {
        if (nodata && !any) k = C_M16;
        else {
          k = classify(u.bands, emax * FT, water, false);
          if (!u.acc_any || emax > u.acc_hi) u.acc_hi = emax;
          if (!u.acc_any || emin < u.acc_lo) u.acc_lo = emin;
          u.acc_any = true;
          // terrain alert: threatening terrain in the look-ahead area along the track turns solid; the area is widened by one cell
          // and so does terrain near or above the path up to 90 degrees off the track
          if (s.alert && k >= C_G50 && k <= C_R50 && k != C_GSOL && s.gs_kt > 30) {
            const double x = qx * s.range_nm, y = qy * s.range_nm;
            const double nn = y * u.cu - x * u.su, ee = x * u.cu + y * u.su;
            const double along = nn * u.ct + ee * u.sn, cross = -nn * u.sn + ee * u.ct;
            const double cell = 2 * qnm;
            const double la60 = s.gs_kt * 60 / 3600, la30 = la60 / 2;
            if (along > -cell && along <= la60 + cell && std::fabs(cross) <= 0.25 + std::fmax(0.0, along) * 0.06 + cell)
              k = (s.alert == 2 && along <= la30 + cell) ? C_RSOL : C_YSOL;
            else if (along >= 0 && k >= C_Y25 && std::hypot(along, cross) <= la60)
              k = (s.alert == 2 && std::hypot(along, cross) <= la30) ? C_RSOL : C_YSOL;
          } else if (s.alert && k <= C_G16 && s.alert_x > 0 && s.gs_kt > 30) {
            // a path that comes down short of the runway or into low ground: the terrain of the conflict itself is black
            // (runway floor) or far below the aircraft now, it turns solid all the same
            const double x = qx * s.range_nm, y = qy * s.range_nm;
            const double nn = y * u.cu - x * u.su, ee = x * u.cu + y * u.su;
            const double along = nn * u.ct + ee * u.sn, cross = -nn * u.sn + ee * u.ct, cell = 2 * qnm;
            if (std::fabs(along - s.alert_x) <= 0.5 + cell && std::fabs(cross) <= 0.25 + s.alert_x * 0.06 + cell)
              k = s.alert == 2 ? C_RSOL : C_YSOL;
          }
        }
      }
    }
    uint8_t &cur = u.cls[(size_t)ci * 4 + q];
    if (cur == k) continue;
    cur = (uint8_t)k;
    stamp(u, L, c, q, k);
    u.dirty = true;
  }
  if (s.test && test_text(u, L, c)) { for (int q = 0; q < 4; q++) u.cls[(size_t)ci * 4 + q] = 255; u.dirty = true; }
}
}  // namespace

ArcShape arc_shape(double half_deg) {
  // vertical sides below the arc ends; lower corners chamfered 0.253 R in and 0.274 R up (the wind readout of the left
  // data block stays clear of the boundary); bottom = the aircraft line
  const float xs = (float)std::sin(half_deg * M_PI / 180);
  return {xs, 0.274f, xs - 0.253f};
}

const Style &style(Cls c) { return STY[(int)c >= 0 && c < C_COUNT ? c : C_NONE]; }

Cls classify(const Bands &b, double e, bool water, bool nodata) {
  if (nodata) return C_M16;
  const double rel = e - b.ref_ft;
  Cls c = C_NONE;
  if (rel > 2000) c = C_R50;
  else if (rel > 1000) c = C_Y50;
  else if (rel > -b.low_ft) c = C_Y25;
  else if (rel > -1000) c = C_G50;
  else if (rel > -2000) c = C_G16;
  // runway field floor: terrain within 400 ft of the nearest runway elevation is not displayed;
  // terrain more than 1000 ft above the aircraft stays
  if (c <= C_Y25 && b.rwy_ft > -1e8 && std::fabs(e - b.rwy_ft) <= 400) c = C_NONE;
  // sea level: water shown cyan where the
  // standard display would be black or green; within 500 (250) ft below and above the aircraft the standard colours stay
  if (b.pk_en && water && c <= C_G50) return C_C16;
  if (b.pk_on) {
    Cls p = C_NONE;
    // bands over the elevation range in view: solid green the top 5 %, high density green
    // the top 35 %, low density green the top half
    if (b.pk_s > 200) {
      if (e >= b.pk_top - 0.05 * b.pk_s) p = C_GSOL;
      else if (e >= b.pk_top - 0.35 * b.pk_s) p = C_G50;
      else if (e >= b.pk_top - 0.5 * b.pk_s) p = C_G16;
    } else if (!water) p = C_G16;               // flat: one low-density band
    if (c == C_NONE || (c <= C_GSOL && p > c)) c = p;
  }
  return c;
}

Out frame(int s, const In &in) {
  Out o;
  if (s < 0 || s > 1) return o;
  Unit &u = gU[s];
  dots_init();
  const Layout &L = layout(in.arc, in.arc_half_deg);
  void *vg = nullptr;
#ifdef _MSFS_WASM
  vg = g::vg();
  if (!vg) return o;
  if (u.vg != vg) { u.img = 0; u.vg = vg; }
#endif
  if (u.key != L.key) {   // layout change (ARC <-> FULL): new texture
#ifdef _MSFS_WASM
    if (u.img) nvgDeleteImage((NVGcontext *)vg, u.img);
#endif
    u.img = 0; u.key = L.key; u.px.assign((size_t)L.w * L.h * 4, 0); u.cls.assign(L.cells.size() * 4, C_NONE); u.painted = false;
    u.g_range = -1;
  }
  const bool geo = std::fabs(in.range_nm - u.g_range) > 1e-6;
  const bool turn = in.test != u.g_test;
  if (geo) {
    std::fill(u.px.begin(), u.px.end(), 0);
    std::fill(u.cls.begin(), u.cls.end(), C_NONE);
    u.g_range = in.range_nm; u.g_test = in.test;
    u.sweep = 360;   // forces a new sweep below
    u.st_valid = false; u.dirty = true; u.side = -1;
  }
  if (turn || (geo && in.test)) { u.g_test = in.test; u.side = 0; u.sweep = 360; }
  const double dt = u.t_last < 0 ? 0 : std::fmax(0, std::fmin(0.25, in.now - u.t_last));
  u.t_last = in.now;
  if (u.sweep >= 180) {   // new sweep: inputs and band limits frozen for its duration
    if (u.acc_any) { u.hi = u.acc_hi; u.lo = u.acc_lo; u.st_valid = true; }
    u.acc_any = false; u.acc_hi = -1e9; u.acc_lo = 1e9;
    u.cu = std::cos(in.up_true * M_PI / 180); u.su = std::sin(in.up_true * M_PI / 180);
    u.ct = std::cos(in.trk_true * M_PI / 180); u.sn = std::sin(in.trk_true * M_PI / 180);
    u.klon = 1.0 / (60.0 * std::fmax(0.01, std::cos(in.lat * M_PI / 180)));
    if (!u.st_valid && in.peaks && !in.test) prescan(u, L, in);
    u.snap = in; u.bands = make_bands(in, u);
    u.sweep = 0;
  }
  if (u.side >= 0) {   // one-sided sweep
    const double full = L.arc ? 180 : 360, e = std::fmin(full, u.side + full / 3.0 * dt);
    const int s0 = (int)(u.side * 2), s1 = e >= full ? SBUCKETS : (int)(e * 2);
    for (int q = L.sstart[s0]; q < L.sstart[s1]; q++) paint_cell(u, L, L.sorder[q]);
    u.side = e >= full ? -1 : e; u.sweep = 360; u.painted = in.test && u.side < 0;
    if (u.side < 0 && u.acc_any) { u.hi = u.acc_hi; u.lo = u.acc_lo; u.st_valid = true; }
  }
  const bool hold = in.test || u.sweep >= 360;
  const double a0 = hold ? 180.0001 : u.sweep, a1 = hold ? 180.0001 : std::fmin(180, u.sweep + SWEEP_DPS * dt);
  const int b0 = (int)(a0 * 2), b1 = hold ? 0 : a1 >= 180 ? BUCKETS + 1 : (int)(a1 * 2);
  for (int b = b0; b < b1; b++)
    for (int q = L.bstart[b]; q < L.bstart[b + 1]; q++) paint_cell(u, L, L.order[q]);
  if (!hold) u.sweep = a1 >= 180 ? 180.0001 : a1;
  if (u.sweep >= 180 && u.acc_any) { u.hi = u.acc_hi; u.lo = u.acc_lo; u.st_valid = true; }
#ifdef _MSFS_WASM
  NVGcontext *c = (NVGcontext *)vg;
  if (!u.img) { u.img = nvgCreateImageRGBA(c, L.w, L.h, 0, u.px.data()); u.t_up = in.now; u.dirty = false; }
  else if (u.dirty && (in.now - u.t_up >= 0.1 || in.now < u.t_up)) { nvgUpdateImage(c, u.img, u.px.data()); u.t_up = in.now; u.dirty = false; }
#endif
  o.img = u.img;
  o.ex0 = L.ex0; o.ex1 = L.ex1; o.ey0 = L.ey0; o.ey1 = L.ey1;
  o.peaks_on = u.bands.pk_on && !in.test;
  if (in.peaks && !in.test && u.st_valid) {   // highest and lowest terrain shown
    const double hi_ft = u.hi * FT, bot = std::fmax(u.lo * FT, o.peaks_on ? u.bands.pk_top - 0.5 * u.bands.pk_s : u.bands.ref_ft - 2000);
    o.hi_100ft = (int)std::lround(hi_ft / 100); o.lo_100ft = (int)std::lround(bot / 100);
    o.hi_valid = true; o.lo_valid = hi_ft - u.lo * FT > 200 && o.lo_100ft < o.hi_100ft;
    Bands nb = u.bands; nb.rwy_ft = -1e9;
    o.hi_cls = classify(nb, hi_ft, false, false); o.lo_cls = o.peaks_on ? C_G16 : classify(nb, bot + 1, false, false);
  }
  return o;
}

void draw(const Out &o, float cx, float cy, float R, float alpha) {
  if (o.img <= 0) return;
#ifdef _MSFS_WASM
  NVGcontext *vg = g::vg();
  if (!vg) return;
  nvgSave(vg);
  nvgTranslate(vg, cx, cy);
  nvgScale(vg, 1, -1);   // local: y down (texture row 0 at the top)
  const float x0 = o.ex0 * R, x1 = o.ex1 * R, y0 = -o.ey1 * R, y1 = -o.ey0 * R;
  NVGpaint p = nvgImagePattern(vg, x0, y0, x1 - x0, y1 - y0, 0, o.img, alpha);
  nvgBeginPath(vg);
  nvgRect(vg, x0, y0, x1 - x0, y1 - y0);
  nvgFillPaint(vg, p);
  nvgFill(vg);
  nvgRestore(vg);
#else
  (void)o; (void)cx; (void)cy; (void)R; (void)alpha;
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

void reset(int s) {
  if (s < 0 || s > 1) return;
  gU[s].g_range = -1;   // next frame() clears and restarts
}

}  // namespace terr_disp
}  // namespace dh8
