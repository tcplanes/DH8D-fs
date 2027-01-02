// dh8d-fs MFD: a top and a bottom zone, both combined when one MFD is lost.
// 760 x 960 units, y up; the bottom zone is y 0..272.
#include "../cb.h"
#include "../sys.h"
#include <initializer_list>
#include <algorithm>
#include <cstring>
#include <MSFS/Render/nanovg.h>
#include "../dh8d_radio.h"
#include "../pwr.h"
#include "../ahrs.h"
#include "../rec.h"
#include "../units.h"
#include "dh8d_disp.h"
#include "disp_api.h"
#include "../afcs.h"
#include "../../gfx/mapview.h"
#include "../../gfx/terr_disp.h"
#include "../../gfx/wx_disp.h"
#include "../../sys/avx/navdb.h"

namespace dh8d {
namespace disp { TcasSource tcas_source(); FmsSource fms_source(); }
namespace gfx {
using namespace dh8;

static const float ZY = 268;   // separator: top of the permanent systems data area
static const double LB = 2.20462;

// ---- MFD lettering: the character generator is
// fixed pitch. Every character sits in its own cell (large legends / values: cap height ~21 u in an 18 u cell, row legends ~17.5 u
// in a 14.6 u cell, small unit words ~13.5 u in a 13 u cell), glyphs at their natural width, single stroke. cells of a string: a
// decimal point or colon between digits takes half a cell (also the small decimals drawn as their own ".5" string behind the whole
// number)
static bool m_half(const char *s, const char *q, float sz) {
  return (*q == '.' || *q == ':') && ((q > s && q[-1] >= '0' && q[-1] <= '9') || (q == s && sz < 28));
}
static float m_cells(const char *s, float sz) {
  float n = 0;
  for (const char *q = s; *q; q++) if (((unsigned char)*q & 0xC0) != 0x80) n += m_half(s, q, sz) ? 0.5f : 1.f;
  return n;
}
static float m_pitch(float sz) { return 3.8f + 0.457f * sz; }
static float m_tw(const char *s, float sz) { const float p = m_pitch(sz); return m_cells(s, sz) * p - p * 0.2f; }
static void m_T(float x, float y, const char *s, float sz, Col c, int al = g::LEFT) {
  if (!s || !*s) return;
  text_rec(x, y, s, sz, c, al);
  const float p = m_pitch(sz), w = m_cells(s, sz) * p - p * 0.2f, sx = sz < 22 ? 1.12f : 1.0f;
  float x0 = (al == g::CENTER ? x - w / 2 : al == g::RIGHT ? x - w : x) - p * 0.1f;   // left edge of the first cell
  bool lead = true;
  for (const char *q = s; *q;) {
    const float cw = m_half(s, q, sz) ? 0.5f * p : p;
    char ch[5]; int k = 0; ch[k++] = *q++;
    while (*q && ((unsigned char)*q & 0xC0) == 0x80 && k < 4) ch[k++] = *q++;
    ch[k] = 0;
    const float dx = (ch[0] == '.' && lead && sz >= 28) ? -0.5f * p : 0;
    if (ch[0] != ' ') { g::save(); g::translate(x0 + cw / 2 + dx, y); g::scale(sx, 1); g::text(F, 0, 0, ch, sz, c, g::CENTER); g::restore(); }
    lead = ch[0] == ' ' || ch[0] == '+' || ch[0] == '-';
    x0 += cw;
  }
}
static void m_TF(float x, float y, float sz, Col c, int al, const char *fmt, ...) __attribute__((format(printf, 6, 7)));
static void m_TF(float x, float y, float sz, Col c, int al, const char *fmt, ...) {
  char b[96]; va_list ap; va_start(ap, fmt); std::vsnprintf(b, sizeof b, fmt, ap); va_end(ap); no_neg_zero(b, std::strstr(fmt, "%+") != nullptr); m_T(x, y, b, sz, c, al);
}
// boxed page title: box 1.04 x the size high, legend centred
static void m_title_box(float cx, float y, const char *s, float sz, Col c, bool inv = false) {
  const float w = m_tw(s, sz) + sz * 0.42f, h = sz * 1.04f, yb = y - sz * 0.19f;
  if (inv) g::rect(cx - w / 2, yb, w, h, c);
  box(cx - w / 2, yb, w, h, c, 2.2f);
  m_T(cx, y, s, sz, inv ? BLK : c, g::CENTER);
}
#define T m_T
#define TF m_TF
#define tw m_tw
#define title_box m_title_box

static const int RNG[] = {10, 20, 40, 80, 160, 240};
static AV a_hdg_true{"PLANE HEADING DEGREES TRUE", "degrees", 0};
int pfd_msg_bits(int s);

struct NavGeo { float cx, cy, R; bool arc; float half; };
static const float NL = 32, NR = 728;
static NavGeo nav_geo(bool arc) { return arc ? NavGeo{380, 428, 450, true, 45} : NavGeo{380, 618, 272, false, 180}; }

// dashed straight line (dash / gap in units)
static void dashed(float x0, float y0, float x1, float y1, Col c, float lw, float dash, float gap) {
  const float dx = x1 - x0, dy = y1 - y0, L = std::sqrt(dx * dx + dy * dy);
  if (L < 1) return;
  const float ux = dx / L, uy = dy / L;
  NVGcontext *vg = g::vg();
  nvgBeginPath(vg);
  for (float t = 0; t < L; t += dash + gap) {
    const float e = std::fmin(t + dash, L);
    nvgMoveTo(vg, x0 + ux * t, y0 + uy * t); nvgLineTo(vg, x0 + ux * e, y0 + uy * e);
  }
  nvgStrokeWidth(vg, lw); nvgStrokeColor(vg, nvgRGBAf(c.r, c.g, c.b, c.a)); nvgStroke(vg);
}
// part of segment p0-p1 inside the circle (cx, cy, r); false when none
static bool clip_circle(float cx, float cy, float r, float &x0, float &y0, float &x1, float &y1) {
  const float px = x0 - cx, py = y0 - cy, dx = x1 - x0, dy = y1 - y0;
  const float a = dx * dx + dy * dy, b = 2 * (px * dx + py * dy), c = px * px + py * py - r * r;
  if (a < 1e-6f) return c <= 0;
  const float disc = b * b - 4 * a * c;
  if (disc <= 0) return false;
  const float s = std::sqrt(disc), t0 = std::fmax((-b - s) / (2 * a), 0.f), t1 = std::fmin((-b + s) / (2 * a), 1.f);
  if (t0 >= t1) return false;
  const float ox = x0, oy = y0;
  x0 = ox + dx * t0; y0 = oy + dy * t0; x1 = ox + dx * t1; y1 = oy + dy * t1;
  return true;
}

// text centred vertically on yc
static void TC(float x, float yc, const char *s, float sz, Col c, int al = g::LEFT) { T(x, yc - sz * 0.33f, s, sz, c, al); }
// "label VALUE" pair, one text size
static float LV(float x, float yc, const char *lbl, const char *val, Col vc, float sz = 26) {
  const float lsz = sz, vsz = sz;
  TC(x, yc, lbl, lsz, WHT);
  const float vx = x + tw(lbl, lsz) + sz * 0.5f;
  TC(vx, yc, val, vsz, vc);
  return vx + tw(val, vsz);
}
// distance with a white NM right-aligned at xr, all in one size: 12 u between a decimal value and NM, 24 u for whole miles and
// dashes, as on the PFD
static void dist_nm(float xr, float yc, bool valid, double nm, Col c, float sz = 26) {
  TC(xr, yc, "NM", sz, WHT, g::RIGHT);
  const float x = xr - tw("NM", sz);
  if (!valid) { TC(x - 24, yc, "---", sz, c, g::RIGHT); return; }
  nm = std::fmax(nm, 0);
  char a[12]; const bool whole = nm >= 99.95;
  std::snprintf(a, sizeof a, whole ? "%.0f" : "%.1f", nm);
  TC(x - (whole ? 24 : 12), yc, a, sz, c, g::RIGHT);
}

// ARC compass: ticks outward every 5 deg (10 deg long), labels every 30 deg outside the ring turned with it
static void nd_rose(const NavGeo &G, double hdg) {
  const float R = G.R;
  g::save(); g::translate(G.cx, G.cy);
  g::arc_line(0, 0, R, 90 - G.half, 2 * G.half, WHT, 2.8f);
  NVGcontext *vg = g::vg();
  nvgBeginPath(vg);
  for (int d = 0; d < 360; d += 5) {
    const double rel = wrap180(d - hdg);
    if (std::fabs(rel) > G.half - 0.5) continue;
    const float a = rad(90 - (float)rel), r1 = R + (d % 10 == 0 ? 17.f : 11.f);
    nvgMoveTo(vg, std::cos(a) * R, std::sin(a) * R); nvgLineTo(vg, std::cos(a) * r1, std::sin(a) * r1);
  }
  nvgStrokeWidth(vg, 2.4f); nvgStrokeColor(vg, nvgRGBAf(WHT.r, WHT.g, WHT.b, 1)); nvgStroke(vg);
  for (int d = 0; d < 360; d += 30) {
    const double rel = wrap180(d - hdg);
    if (std::fabs(rel) > G.half - 3 || std::fabs(rel) < 7) continue;   // none under the heading box
    const float a = rad(90 - (float)rel), rl = R + 31;
    char b[4]; std::snprintf(b, sizeof b, "%d", d / 10);
    if (d % 90 == 0) { b[0] = "NESW"[d / 90]; b[1] = 0; }
    g::save(); g::translate(std::cos(a) * rl, std::sin(a) * rl); g::rotate((float)rel);
    T(0, -9, b, 25, WHT, g::CENTER);
    g::restore();
  }
  g::restore();
}

// heading readout: small box above the arc with a V pointer down to it, short lubber line inside the arc
static void nd_hdg_box(const NavGeo &G, double hdg) {
  const float top = G.cy + G.R, by = top + 24;
  g::line(G.cx, top, G.cx, top - 36, WHT, 2.6f);
  g::line(G.cx - 9, by, G.cx, top + 2, WHT, 2.4f); g::line(G.cx + 9, by, G.cx, top + 2, WHT, 2.4f);
  black_box(G.cx - 34, by, 68, 31, WHT, 2.4f);
  const int h = (int)wrap360(std::round(hdg));
  TF(G.cx, by + 6, 28, PURE_W, g::CENTER, "%03d", h == 0 ? 360 : h);
}

// cyan heading bug outside the arc with a thin dashed line from the aircraft (parks at the arc end, no line, when the
// selected heading is outside the arc) + track pointer (small inverted triangle on the arc)
static float sym_floor = 306;
static void nd_bugs(const NavGeo &G, double hdg) {
  const double rel0 = wrap180(S.ap.hdg_bug - hdg), rel = clamp(rel0, -G.half, G.half);
  const float R = G.R;
  // Outside the arc it runs on to the map edge (clipped like the map symbols, clear of the side data blocks) while the bug stays
  // parked at the arc end.
  if (std::fabs(rel0) > G.half) {
    for (int k = 0; k < 2; k++) {
      g::save(); if (k == 0) g::clip(0, 470, 760, 960 - 470); else g::clip(178, sym_floor, 582 - 178, 470 - sym_floor);
      g::translate(G.cx, G.cy); g::rotate((float)rel0); dashed(0, 34, 0, R * 1.6f, CYN, 1.8f, 15, 11); g::restore();
    }
  }
  g::save(); g::translate(G.cx, G.cy); g::rotate((float)rel);
  if (std::fabs(rel0) <= G.half) dashed(0, 34, 0, R - 3, CYN, 1.8f, 15, 11);
  float hb[14] = {-15, R + 1, -15, R + 13, -6, R + 13, 0, R + 4, 6, R + 13, 15, R + 13, 15, R + 1};
  g::poly(hb, 7, CYN); g::restore();
  const double trk_rel = D.gs > 30 ? wrap180(D.trk - hdg) : 0;
  if (std::fabs(trk_rel) <= G.half) {
    g::save(); g::translate(G.cx, G.cy); g::rotate((float)trk_rel);
    float tp[6] = {0, R + 2, -8, R + 15, 8, R + 15}; g::polyline(tp, 3, MAG, 2.4f, true);
    g::restore();
  }
}

// aircraft symbol: fuselage, wings, short tail bar (turned to the heading in the north-up FULL format).
static void nd_aircraft(float cx, float cy, float rot = 0) {
  g::save(); g::translate(cx, cy); g::rotate(rot);
  g::line(0, 21, 0, -26, PURE_W, 5); g::line(-24.5f, 0, 24.5f, 0, PURE_W, 5); g::line(-9, -25, 9, -25, PURE_W, 4.5f);
  g::restore();
}

// projection: aircraft position -> (x, y) of a lat / lon, heading-up on the true heading
struct NdProj {
  double lat, lon, hdg_t; float cx, cy, ppn;
  void operator()(double la, double lo, float &x, float &y) const {
    const double k = 3.14159265358979 / 180, p1 = lat * k, p2 = la * k, dl = (lo - lon) * k;
    const double h = std::sin((p2 - p1) / 2) * std::sin((p2 - p1) / 2) + std::cos(p1) * std::cos(p2) * std::sin(dl / 2) * std::sin(dl / 2);
    const double nm = 2 * std::asin(std::sqrt(std::fmin(h, 1.0))) * 3440.065;
    const double brg = std::atan2(std::sin(dl) * std::cos(p2), std::cos(p1) * std::sin(p2) - std::sin(p1) * std::cos(p2) * std::cos(dl)) / k;
    const double r = (brg - hdg_t) * k;
    x = cx + (float)(std::sin(r) * nm) * ppn; y = cy + (float)(std::cos(r) * nm) * ppn;
  }
};

static bool in_side_block(float x, float y) { return y < 365 || (y < 470 && (x < 178 || x > 582)); }

static int fms_to_index(const scr::NdFms *f, int n) {
  if (FMSV.to_id[0])
    for (int i = 0; i < n; i++) { double la, lo; const char *nm = nullptr; if (f->entry(i, &la, &lo, &nm) && nm && !std::strcmp(nm, FMSV.to_id)) return i; }
  return n > 1 ? 1 : 0;
}

static void wpt_star(float x, float y, Col c) {
  float sp[16] = {x, y + 12, x + 3.5f, y + 3.5f, x + 12, y, x + 3.5f, y - 3.5f, x, y - 12, x - 3.5f, y - 3.5f, x - 12, y, x - 3.5f, y + 3.5f};
  g::polyline(sp, 8, c, 2.4f, true);
}

static int fpl_drawn[2];
static int fpl_stars;
static float leg_gap; static int dto_segs;
static void gap_to(float x, float y, float x0, float y0, float x1, float y1) {
  const float dx = x1 - x0, dy = y1 - y0, q = dx * dx + dy * dy, t = q > 0 ? std::fmax(0.f, std::fmin(1.f, ((x - x0) * dx + (y - y0) * dy) / q)) : 0;
  leg_gap = std::fmin(leg_gap, std::sqrt((x0 + dx * t - x) * (x0 + dx * t - x) + (y0 + dy * t - y) * (y0 + dy * t - y)));
}
static bool seg_clip(const NavGeo &G, float x0, float y0, float x1, float y1, Col c, float lw, bool dash) {
  if (!clip_circle(G.cx, G.cy, G.R, x0, y0, x1, y1)) return false;
  if (dash) dashed(x0, y0, x1, y1, c, lw, 16, 11); else g::line(x0, y0, x1, y1, c, lw);
  return true;
}
// (acx, acy) = the aircraft on the map: the compass centre, or off it in a PLAN format centred on a waypoint
static void nd_fpl(const NavGeo &G, const NdProj &P, int rng, float acx, float acy, const FmsMap &M) {   // M: the side's FMS map (FMSMN)
  static float X[160], Y[160]; static const char *N[160]; static bool ok[160]; static unsigned FL[160];
  int n = 0, to = -1;
  const bool fm = M.n > 0;
  if (fm) {
    n = std::min(M.n, 160); to = M.to_idx;
    for (int i = 0; i < n; i++) { const FmsMapPt &p = M.pt[i]; ok[i] = true; N[i] = p.id; FL[i] = p.flags; P(p.lat, p.lon, X[i], Y[i]); }
  } else {
    if (FMSMN[0].n > 0 || FMSMN[1].n > 0) return;
    const scr::NdFms *f = scr::nd_fms();
    if (!f || !f->count) return;
    n = std::min(f->count(), 160);
    if (n <= 0) return;
    to = fms_to_index(f, n);
    for (int i = 0; i < n; i++) { double la, lo; N[i] = nullptr; FL[i] = 0; ok[i] = f->entry(i, &la, &lo, &N[i]); if (ok[i]) P(la, lo, X[i], Y[i]); }
  }
  const float Rc = G.R;
  for (int pass = 0; pass < 2; pass++)   // white legs first, the active leg on top
    for (int i = 1; i < n; i++) {
      if (!ok[i] || !ok[i - 1] || (FL[i] & FMF_GAP_BEFORE) || ((FL[i] | FL[i - 1]) & FMF_BYP)) continue;
      const bool act = i == to;
      if (act != (pass == 1)) continue;
      const bool missed = (FL[i] & FMF_MISSED) && !(fm && M.missed) && !act;
      const Col c = act ? MAG : missed ? CYN : WHT; const float lw = act ? 3.2f : 2.6f;
      if (fm && (FL[i] & FMF_ARC) && M.pt[i].arc_r_nm > 0.05) {   // arc leg about its centre, FROM -> TO in the turn direction
        float ax, ay; P(M.pt[i].arc_lat, M.pt[i].arc_lon, ax, ay);
        const float r = (float)M.pt[i].arc_r_nm * P.ppn;
        float a0 = std::atan2(Y[i - 1] - ay, X[i - 1] - ax), a1 = std::atan2(Y[i] - ay, X[i] - ax);
        const bool right = M.pt[i].arc_dir == 'R';   // right turn = clockwise on the map = decreasing angle (y up)
        if (right) { while (a1 > a0) a1 -= 2 * PI_F; } else { while (a1 < a0) a1 += 2 * PI_F; }
        const int ns = std::max(4, (int)(std::fabs(a1 - a0) * 12));
        for (int k = 0; k < ns; k++) {
          const float b0 = a0 + (a1 - a0) * k / ns, b1 = a0 + (a1 - a0) * (k + 1) / ns;
          if (missed && (k & 1)) continue;
          if (seg_clip(G, ax + std::cos(b0) * r, ay + std::sin(b0) * r, ax + std::cos(b1) * r, ay + std::sin(b1) * r, c, lw, false)) fpl_drawn[0] |= act ? 2 : 1;
        }
      } else if (seg_clip(G, X[i - 1], Y[i - 1], X[i], Y[i], c, lw, missed)) { fpl_drawn[0] |= act ? 2 : 1; if (act) gap_to(acx, acy, X[i - 1], Y[i - 1], X[i], Y[i]); }
    }
  if (fm && to > 0 && (FL[to - 1] & FMF_DTO) && M.n_turn > 1) {
    float lx, ly; P(M.turn[0], M.turn[1], lx, ly);
    for (int k = 1; k < M.n_turn; k++) { float nx, ny; P(M.turn[2 * k], M.turn[2 * k + 1], nx, ny); if (seg_clip(G, lx, ly, nx, ny, MAG, 3.2f, false)) { fpl_drawn[0] |= 2; dto_segs++; gap_to(acx, acy, lx, ly, nx, ny); } lx = nx; ly = ny; }
  }
  // holding pattern: racetrack on the turn side of the inbound course, the fix at the end of the inbound leg
  if (fm && M.hold) {
    float fx, fy; P(M.hold_lat, M.hold_lon, fx, fy);
    const float b = rad((float)(M.hold_inbd_true - P.hdg_t)), ux = std::sin(b), uy = std::cos(b);
    const float sd = M.hold_turn == 'L' ? -1.f : 1.f, px = uy * sd, py = -ux * sd;   // towards the pattern side
    const float L = (float)(M.hold_len_nm > 0.2 ? M.hold_len_nm : 4.0) * P.ppn, r = (float)(M.hold_r_nm > 0.1 ? M.hold_r_nm : 1.5) * P.ppn;
    const Col c = M.hold_active ? MAG : WHT;
    const float sx = fx - ux * L, sy = fy - uy * L;
    seg_clip(G, sx, sy, fx, fy, c, 2.6f, false);
    seg_clip(G, fx + px * 2 * r, fy + py * 2 * r, sx + px * 2 * r, sy + py * 2 * r, c, 2.6f, false);
    for (int e = 0; e < 2; e++) {   // end turns: half circles about (fix | start) + r * p
      const float cx = (e ? sx : fx) + px * r, cy = (e ? sy : fy) + py * r, dir = e ? -1.f : 1.f;
      float lx = cx - px * r, ly = cy - py * r;
      for (int k = 1; k <= 12; k++) {
        const float t = PI_F * k / 12, co = std::cos(t), si = std::sin(t);
        const float nx = cx + (-px * co + ux * dir * si) * r, ny = cy + (-py * co + uy * dir * si) * r;
        seg_clip(G, lx, ly, nx, ny, c, 2.6f, false); lx = nx; ly = ny;
      }
    }
  }
  // top of descent: distance ahead along the route (aircraft -> TO -> following points).
  const FmsView &TV = FMSVN[&M == &FMSMN[1] ? 1 : 0];
  const bool tod_ok = M.tod_valid || (TV.on && TV.tod_nm > 0.05 && M.appr != 2);
  const double tod_nm = M.tod_valid ? M.tod_nm : TV.tod_nm;
  if (fm && tod_ok && to >= 0 && to < n) {
    float rem = (float)tod_nm * P.ppn, lx = acx, ly = acy; bool hit = false; float tx = 0, ty = 0;
    for (int i = to; i < n && !hit; i++) {
      if (i > to && (FL[i] & FMF_GAP_BEFORE)) break;
      const float dx = X[i] - lx, dy = Y[i] - ly, l = std::sqrt(dx * dx + dy * dy);
      if (l >= rem && l > 0.5f) { tx = lx + dx * rem / l; ty = ly + dy * rem / l; hit = true; }
      rem -= l; lx = X[i]; ly = Y[i];
    }
    if (hit && (tx - G.cx) * (tx - G.cx) + (ty - G.cy) * (ty - G.cy) < Rc * Rc && !in_side_block(tx, ty)) {
      g::circle(tx, ty, 11, false, MAG, 2.4f); T(tx + 15, ty + 13, "TOD", 20, MAG);
    }
  }
  // idents: placed on the side away from the legs (sum of the unit vectors to the neighbours), trying 8 slots around
  // the star in order of preference and skipping slots whose box collides with an ident already placed
  struct Bx { float x0, y0, x1, y1; };
  static Bx placed[320]; int np = 0;
  for (int i = 0; i < n; i++)   // every visible star is an obstacle for the idents
    if (ok[i] && !(FL[i] & (FMF_DTO | FMF_BYP)) && (X[i] - G.cx) * (X[i] - G.cx) + (Y[i] - G.cy) * (Y[i] - G.cy) <= Rc * Rc) placed[np++] = {X[i] - 12, Y[i] - 12, X[i] + 12, Y[i] + 12};
  static const float SX8[8] = {1, 0.7f, 0, -0.7f, -1, -0.7f, 0, 0.7f}, SY8[8] = {0, 0.7f, 1, 0.7f, 0, -0.7f, -1, -0.7f};
  for (int i = 0; i < n; i++) {
    if (!ok[i]) continue;
    const float dx = X[i] - G.cx, dy = Y[i] - G.cy;
    if (dx * dx + dy * dy > Rc * Rc || in_side_block(X[i], Y[i]) || (FL[i] & (FMF_DTO | FMF_BYP))) continue;
    const Col c = i == to ? MAG : ((FL[i] & FMF_MISSED) && !(fm && M.missed)) ? CYN : WHT;
    wpt_star(X[i], Y[i], c); fpl_stars++;
    if (FL[i] & FMF_OVERFLY) g::circle(X[i], Y[i], 14, false, c, 2.2f);
    if (!N[i] || !*N[i]) continue;
    char alt[12]; alt[0] = 0;
    if (fm && rng <= 40 && M.pt[i].alt_kind) {
      const char k = M.pt[i].alt_kind; const double a = M.pt[i].alt_ft;
      if (a >= 18000) std::snprintf(alt, sizeof alt, "%sFL%03.0f", k == '+' ? "+" : k == '-' ? "-" : "", a / 100);
      else std::snprintf(alt, sizeof alt, "%s%.0f", k == '+' ? "+" : k == '-' ? "-" : "", a);
    }
    float vx = 0, vy = 0;
    for (int j : {i - 1, i + 1}) {
      if (j < 0 || j >= n || !ok[j] || (FL[j] & FMF_BYP)) continue;
      const float ex = X[j] - X[i], ey = Y[j] - Y[i], l = std::sqrt(ex * ex + ey * ey);
      if (l > 1) { vx += ex / l; vy += ey / l; }
    }
    if (vx * vx + vy * vy < 0.01f) { vx = -1; vy = -0.4f; }   // no leg direction: label right, slightly up
    int ord[8]; float sc[8];
    for (int k = 0; k < 8; k++) { ord[k] = k; sc[k] = -(SX8[k] * vx + SY8[k] * vy) + (k == 0 ? 0.05f : 0); }
    std::sort(ord, ord + 8, [&](int p, int q) { return sc[p] > sc[q]; });
    const float w = std::fmax(tw(N[i], 22), alt[0] ? tw(alt, 17) : 0), h = alt[0] ? 33.f : 17.f;
    Bx best{}; bool found = false;
    for (int t = 0; t < 8 && !found; t++) {
      const int k = ord[t];
      const float ax = X[i] + SX8[k] * 16, ay = Y[i] + SY8[k] * 16;   // anchor 16 units off the star centre
      const float x0 = SX8[k] > 0.3f ? ax : SX8[k] < -0.3f ? ax - w : ax - w / 2;
      const float y0 = SY8[k] > 0.3f ? ay : SY8[k] < -0.3f ? ay - h : ay - h / 2;
      Bx bx{x0 - 2, y0 - 2, x0 + w + 2, y0 + h + 2};
      bool hit = bx.x0 < 4 || bx.x1 > 756 || bx.y1 > G.cy + G.R + 20;   // stay on the screen, below the heading box
      hit = hit || (bx.y0 < 470 && (bx.x0 < 178 || bx.x1 > 582)) || bx.y0 < sym_floor;
      for (int m = 0; m < np && !hit; m++) hit = bx.x0 < placed[m].x1 && placed[m].x0 < bx.x1 && bx.y0 < placed[m].y1 && placed[m].y0 < bx.y1;
      if (!hit) { best = bx; found = true; }
    }
    if (!found) continue;   // no free slot: the star stays, the ident is dropped (declutter)
    if (np < 320) placed[np++] = best;
    T(best.x0 + 2, best.y1 - 19, N[i], 22, c);
    if (alt[0]) T(best.x0 + 2, best.y0 + 2, alt, 17, c);
  }
}

static void nd_course(const NavGeo &G, const NavSrc &ns, double hdg, Col c) {
  const float k = G.R / 450.f, w = 8.5f, dot = 60.5f * k;
  g::save(); g::translate(G.cx, G.cy); g::rotate((float)wrap180(ns.crs - hdg));
  for (int i = -2; i <= 2; i++) if (i) g::circle(i * dot, 0, 4.5f, false, WHT, 2.2f);
  float hp[12] = {0, 416 * k, w, 404 * k, w, 94 * k, 0, 106 * k, -w, 94 * k, -w, 404 * k};
  g::polyline(hp, 6, c, 2.4f, true);
  float tl[10] = {-w, -120 * k, -w, -92 * k, 0, -81 * k, w, -92 * k, w, -120 * k};
  g::polyline(tl, 5, c, 2.4f);
  if (ns.valid) {
    const float dv = (float)clamp(ns.dev, -1.15, 1.15) * 2 * dot;
    float db[12] = {dv, 98 * k, dv + w, 86 * k, dv + w, -87 * k, dv, -75 * k, dv - w, -87 * k, dv - w, 86 * k};
    g::polyline(db, 6, c, 2.4f, true);
    if (ns.tofrom == 1 || ns.tofrom == 2) {
      const float s = ns.tofrom == 1 ? 1.f : -1.f;
      float tf[6] = {0, 73 * k * s, -11, 53 * k * s, 11, 53 * k * s}; g::polyline(tf, 3, WHT, 2.4f, true);
    }
  }
  g::restore();
}

// magenta arc across the ground track where the selected altitude is reached at the present vertical and ground speed
static void nd_alt_arc(int s, const NavGeo &G, double rng, double up_deg) {
  static double vs_f[2]; static double t_l[2]; static int l_a[2] = {-1, -1};
  if (l_a[0] < 0) { l_a[0] = lv("DH8D_MFD1_ALT_ARC"); l_a[1] = lv("DH8D_MFD2_ALT_ARC"); }
  const int k = s & 1; const double dt = clamp(now() - t_l[k], 0, 5); t_l[k] = now();
  vs_f[k] += (D.vs - vs_f[k]) * (1 - std::exp(-dt / 1.5));
  const double dh = S.ap.alt_sel - D.alt[k]; double nm = -1;
  if (!D.on_ground && std::fabs(vs_f[k]) >= 200 && std::fabs(dh) >= 50 && dh * vs_f[k] > 0 && D.gs > 60) nm = dh / vs_f[k] * D.gs / 60;
  if (!(nm > 0 && nm <= rng)) { lvs(l_a[k], -1); return; }
  lvs(l_a[k], std::round(nm * 10) / 10);
  const float r = G.R * 0.0836f, h = 36.7f, d = (float)(nm / rng) * G.R;   // chord 0.1 R, rise 0.0166 R
  g::save(); g::translate(G.cx, G.cy); g::rotate((float)wrap180(D.trk + D.magvar - up_deg));
  g::arc_line(0, d - r, r, 90 - h, 2 * h, MAG, 2.6f); g::restore();
}
// bearing pointers + legends: dh8d_screens.cpp nd_bearing_ptrs / brg_legends
static int nd_ptr_bits[2];   // pointers with a valid bearing (bit 0 circle, bit 1 diamond), L:DH8D_MFDn_BRGV for tests

// navaid symbols: VOR/DME = square with a hexagon inside / airport symbol (circle with four ticks)
static void sym_vordme(float x, float y, Col c) {
  float h[12];
  for (int i = 0; i < 6; i++) { const float a = rad(i * 60.f); h[i * 2] = x + std::cos(a) * 9; h[i * 2 + 1] = y + std::sin(a) * 9; }
  const float q[8] = {x - 10, y - 9, x + 10, y - 9, x + 10, y + 9, x - 10, y + 9};
  g::polyline(q, 4, c, 2.2f, true); g::polyline(h, 6, c, 2.2f, true);
}
static void sym_airport(float x, float y, Col c) {
  g::circle(x, y, 8, false, c, 2.2f);
  g::line(x - 13, y, x - 8, y, c, 2.2f); g::line(x + 8, y, x + 13, y, c, 2.2f);
  g::line(x, y - 13, x, y - 8, c, 2.2f); g::line(x, y + 8, x, y + 13, c, 2.2f);
}

// DATA: nearest navaids (VOR, with ident) and airports from the navigation database inside the displayed range.
// The database scan is spread out: one rescan per side every 2 s, the 10 nearest of each kind are kept.
static const int N_DATA = 10;
struct DataPt { float lat, lon, d2; char id[8]; };
struct DataSet { DataPt nav[N_DATA], apt[N_DATA]; int nn = 0, na = 0; double t = -100, lat = 0, lon = 0; int rng = 0; };
static void data_keep(DataPt *a, int &n, const DataPt &p) {
  int i = n < N_DATA ? n++ : N_DATA - 1;
  while (i > 0 && a[i - 1].d2 > p.d2) { a[i] = a[i - 1]; i--; }
  a[i] = p;
}
static void data_scan(DataSet &ds, double lat, double lon, int rng) {
  namespace nd = dh8::avx::navdb;
  ds.nn = ds.na = 0; ds.lat = lat; ds.lon = lon; ds.rng = rng;
  if (!nd::xplm_ready()) return;
  const double dlat = rng * 1.25 / 60.0, clat = std::fmax(0.1, std::cos(lat * 3.14159265 / 180)), dlon = dlat / clat;
  for (int pass = 0; pass < 2; pass++) {
    const int ty = pass ? nd::T_AIRPORT : nd::T_VOR, a = nd::first_of_type(ty), b = nd::last_of_type(ty);
    const int ranged = a < 0 || b < a ? 0 : b - a + 1, late = pass ? 0 : nd::late_count();   // + the stations that came after the load
    for (int k = 0; k < ranged + late; k++) {
      const nd::Rec *q = nd::rec(k < ranged ? a + k : nd::late_ref(k - ranged));
      if (!q || (k >= ranged && q->type != ty) || std::fabs(q->lat - lat) > dlat || std::fabs(q->lon - lon) > dlon) continue;
      DataPt p; p.lat = (float)q->lat; p.lon = (float)q->lon;
      const double dy = (q->lat - lat) * 60, dx = (q->lon - lon) * 60 * clat; p.d2 = (float)(dx * dx + dy * dy);
      std::memset(p.id, 0, 8); std::strncpy(p.id, q->id, 7);
      DataPt *arr = pass ? ds.apt : ds.nav; int &n = pass ? ds.na : ds.nn;
      if (n == N_DATA && arr[N_DATA - 1].d2 <= p.d2) continue;
      bool twice = false;                               // the database can hold a station more than once: one place of the ten
      for (int i = 0; i < n && !twice; i++) twice = !std::strcmp(arr[i].id, p.id) && std::fabs(arr[i].lat - p.lat) < 0.02f && std::fabs(arr[i].lon - p.lon) < 0.02f;
      if (twice) continue;
      data_keep(arr, n, p);
    }
  }
}
static void nd_data(int s, const NavGeo &G, const NdProj &P, int rng, int what) {   // what: bit 0 navaids, bit 1 airports
  static DataSet DS[2]; DataSet &ds = DS[s & 1];
  const double t = now();
  const double jump = std::hypot((P.lat - ds.lat) * 60, (P.lon - ds.lon) * 60 * std::cos(P.lat * 3.14159265 / 180));
  if (t - ds.t > 2.0 || t < ds.t || ds.rng != rng || jump > rng * 0.25) { data_scan(ds, P.lat, P.lon, rng); ds.t = t; }
  const float Rc = G.R * G.R;
  for (int pass = 0; pass < 2; pass++) {
    const DataPt *a = pass ? ds.nav : ds.apt; const int n = !(what & (pass ? 1 : 2)) ? 0 : pass ? ds.nn : ds.na;
    for (int i = 0; i < n; i++) {
      float x, y; P(a[i].lat, a[i].lon, x, y);
      const float dx = x - G.cx, dy = y - G.cy, r2 = dx * dx + dy * dy;
      if (r2 > Rc || in_side_block(x, y)) continue;
      if (G.arc && r2 > Rc / 4 && std::fabs(std::atan2(dx, dy)) > rad(G.half - 3)) continue;   // outside the displayed sector
      if (pass) sym_vordme(x, y, UBL); else sym_airport(x, y, UBL);
      T(x + 15, y + 3, a[i].id, 22, UBL); mark(pass ? "NAVAID" : "AIRPORT", x, y, UBL);
    }
  }
}

// Traffic: other = open diamond, proximate = filled diamond (cyan), TA = filled yellow circle, RA = filled red square; altitude tag in
// hundreds of ft above / below the symbol (difference with its sign, or the altitude of the traffic), trend arrow beyond +-500 fpm
static void tcas_traffic(const NavGeo &G, float ppn, const disp::TcasTgt *t, int n, double rot, bool abs_alt, double own_ft) {
  for (int pass = 0; pass < 4; pass++)   // draw order: others first, RA last
    for (int i = 0; i < n; i++) {
      const disp::TcasTgt &k = t[i];
      if ((int)clamp(k.level, 0, 3) != pass) continue;
      const float a = rad(90 - (float)(k.brg_rel + rot)), d = (float)k.dist_nm * ppn;
      if (d > G.R) continue;
      const float x = G.cx + std::cos(a) * d, y = G.cy + std::sin(a) * d, s = 12;
      if (in_side_block(x, y)) continue;
      const Col c = k.level == 3 ? RED : k.level == 2 ? YEL : CYN;
      mark(k.level == 3 ? "RA" : k.level == 2 ? "TA" : k.level == 1 ? "PROX" : "OTHER", x, y, c);
      if (k.level == 3) g::rect(x - s * 0.8f, y - s * 0.8f, s * 1.6f, s * 1.6f, c);
      else if (k.level == 2) g::circle(x, y, s * 0.85f, true, c);
      else { float dp[8] = {x, y + s, x + s, y, x, y - s, x - s, y}; if (k.level == 1) g::poly(dp, 4, c); else g::polyline(dp, 4, c, 2.5f, true); }
      char b[8]; const int h = (int)std::lround(std::fabs(k.rel_alt_ft) / 100);
      if (abs_alt) std::snprintf(b, sizeof b, "%03d", (int)std::lround(std::fmax(0, own_ft + k.rel_alt_ft) / 100));
      else std::snprintf(b, sizeof b, "%c%02d", k.rel_alt_ft >= 0 ? '+' : '-', h);
      T(x, k.rel_alt_ft >= 0 ? y + s + 4 : y - s - 20, b, 20, c, g::CENTER);
      if (std::fabs(k.vs_fpm) >= 500) {
        const float dir = k.vs_fpm > 0 ? 1.f : -1.f;
        g::line(x + s + 7, y - 9 * dir, x + s + 7, y + 7 * dir, c, 2.5f);
        g::tri(x + s + 7, y + 15 * dir, x + s + 1, y + 5 * dir, x + s + 13, y + 5 * dir, c);
      }
    }
}

// glideslope scale at the right edge of the ILS format, two marks each way
static void nd_glideslope(const NavSrc &n) {
  const float x = 721, yc = 577, dot = 45;
  T(x, yc + 122, "G", 26, WHT, g::CENTER);
  for (int i = -2; i <= 2; i++) if (i) g::circle(x, yc + i * dot, 4.5f, false, WHT, 2.2f);
  g::line(x - 11, yc, x + 11, yc, WHT, 2.6f);
  if (!n.gs_valid) return;
  const Col c = nav_col(n);
  const float y = yc + (float)clamp(n.gs_dev, -1.15, 1.15) * 2 * dot;
  float d[8] = {x, y + 11, x + 11, y, x, y - 11, x - 11, y}; g::poly(d, 4, c); mark("GS PTR", x, y, c);
}
// ground speed and time to the station from the DME of a receiver: change of the distance, 25 .. 800 kt, 0 .. 99 min
struct DmeRate { double nm = -1, t = 0, kt = 0; int n = 0; };
static bool dme_rate(int s, const NavSrc &ns, double &kt, double &min_to) {
  static DmeRate R[2]; DmeRate &r = R[s & 1]; const double t = now();
  if (!ns.dme_valid || ns.dme_hold || t < r.t || t - r.t > 5) { r = DmeRate{}; if (ns.dme_valid) r.nm = ns.dme_nm; r.t = t; return false; }
  if (t - r.t >= 1) {
    if (r.nm >= 0) { const double v = std::fabs(ns.dme_nm - r.nm) / (t - r.t) * 3600; if (v < 1200) { r.kt = r.n ? r.kt + (v - r.kt) * 0.25 : v; r.n++; } else r.n = 0; }
    r.nm = ns.dme_nm; r.t = t;
  }
  kt = r.kt; min_to = r.kt > 1 ? ns.dme_nm / r.kt * 60 : 1e9;
  return r.n >= 3 && kt >= 25 && kt <= 800;
}
static AV a_alt_true{"PLANE ALTITUDE", "feet", 0};
static void nav_page(int s) {
  nd_ptr_bits[s & 1] = 0;
  const Disp &d = S.di;
  const bool hdg_fail = pfd_msg_bits(s) & disp::PM_HDG_FAIL;
  disp::TcasState ts{}; static disp::TcasTgt tg[24]; int nt = 0;
  disp::TcasSource tsrc = disp::tcas_source();
  if (tsrc) nt = tsrc(tg, 24, &ts);
  const bool advisory = tsrc && (ts.ta || ts.ra);
  const bool terr_pop = d.terr_auto[s];   // EGPWS auto-range: 10 NM during an alert that popped the terrain up
  const int rng = terr_pop ? 10 : RNG[(int)clamp(d.range[s], 0, 5)];
  const bool arc = d.arc[s];
  const NavGeo G = nav_geo(arc);
  const double hdg = D.hdg;
  double hdg_t = a_hdg_true.get();
  if (hdg_t != 0) hdg_t += D.hdg_err;
  if (!std::isfinite(hdg_t) || (hdg_t == 0 && hdg != 0)) hdg_t = hdg + D.magvar;
  const float ppn = G.R / rng;
  // ARC: heading up. FULL: plan view, magnetic north up, aircraft symbol turned to the heading.
  const double map_up_t = arc ? hdg_t : hdg_t - hdg, rot = arc ? 0 : hdg;
  const bool ils_fmt = d.nd_ils[s];
  const NdPlanRef &pref = NDPR[s & 1];
  const bool wc = !arc && !ils_fmt && pref.k > 0 && !advisory && !terr_pop && !hdg_fail;
  const NdProj P{wc ? pref.lat : D.lat, wc ? pref.lon : D.lon, map_up_t, G.cx, G.cy, ppn};
  float acx = G.cx, acy = G.cy;
  if (wc) P(D.lat, D.lon, acx, acy);
  const bool ac_in = !wc || (acx - G.cx) * (acx - G.cx) + (acy - G.cy) * (acy - G.cy) <= G.R * G.R;
  // radar state from the radar panel logic (wxr.cpp, rec.h WXR): 0 OFF, 1 WAIT (warm-up), 2 SBY, 3 WX, 4 MAP, 5 TST
  const int wxs = WXR.state;
  const bool wx_var = WXR.var_gain && !WXR.rct && !WXR.tgt, wx_act = wxs == 3 || wxs == 4;
  const bool tcas_disp = tsrc && ts.mode > 0 && ((d.tcas[s] && rng <= 40) || advisory || ts.mode == 3) && !wc;   // (the self test shows its four targets)
  Col lc; const char *nm = nd_src_name(s, lc);
  const NavSrc &ns = NDS[s]; const Col col = nav_col(ns);
  const bool fms = ns.kind == NK_FMS || ns.rx >= 2;
  const bool wx_pic = arc && !d.terr[s] && d.wx[s] && (wxs == 3 || wxs == 4);
  const bool wx_tst = arc && !d.terr[s] && d.wx[s] && wxs == 5;   // radar test pattern
  static int lv_rule = -2; if (lv_rule == -2) lv_rule = lv("DH8D_OPT_GND_STBY");
  const bool gnd_rule = lvg(lv_rule) > 0.5;   // tablet > Realism: radar and terrain on the ground as on the aircraft
  const bool terr_pic = d.terr[s] && W2.gpws_pwr && !W2.terr_inhibit && !wc && !(gnd_rule && S.on_ground && wxs && std::lround(ctl(WX_MODE)) / 2 == 1 && !W2.terr_tst_lbl);
  terr_disp::Out tout;
  const float ov_b = 0.12f + 0.88f * (float)clamp(d.wx_brt[s], 0, BRT_N) / BRT_N;
  { static int l_b[2] = {-2, -2}; if (l_b[0] == -2) { l_b[0] = lv("DH8D_MFD1_OVL_BRT"); l_b[1] = lv("DH8D_MFD2_OVL_BRT"); } lvs(l_b[s & 1], std::lround(ov_b * 100)); }

  static double nav_in[2] = {-9, -9};
  if (nav_in[s & 1] != nd_shown_at[s & 1]) { nav_in[s & 1] = nd_shown_at[s & 1]; terr_disp::reset(s); }
  // ---- map area (clipped to the NAV zone above the DME row)
  g::save(); g::clip(0, ZY + 38, 760, 960 - ZY - 38);
  {
    if (terr_pic && !hdg_fail) {
      terr_disp::In ti;
      ti.lat = D.lat; ti.lon = D.lon; ti.alt_ft = a_alt_true.get(); ti.vs_fpm = D.vs; ti.gs_kt = D.gs;
      ti.trk_true = wrap360(D.trk + D.magvar); ti.up_true = map_up_t; ti.range_nm = rng; ti.arc = arc; ti.arc_half_deg = G.half;
      ti.gear_down = D.gear_handle > 0.5; ti.alert = W2.terr_warning ? 2 : W2.terr_caution ? 1 : 0; ti.test = W2.terr_tst_pat;
      ti.rwy_elev_ft = W2.terr_rwy_ft; ti.alert_x = W2.terr_x; ti.now = now();
      if (!std::isfinite(ti.alt_ft)) ti.alt_ft = D.alt[0];
      tout = terr_disp::frame(s, ti);
      terr_disp::draw(tout, G.cx, G.cy, G.R, ov_b);
    } else terr_disp::reset(s);
    if (wx_pic || wx_tst) {
      const double gain = wx_var ? 0.3 + 1.4 * WXR.gain : 1.0;
      mapview::WxCfg wc; wc.range_nm = rng;
      wc.tilt_deg = WXR.tilt; wc.gain = gain; wc.stab = !WXR.stab_off; wc.cone_deg = (float)(2 * (WXR.sect ? wx_disp::SCAN_HALF_SECT : wx_disp::SCAN_HALF) + 30);
      wc.map_mode = wxs == 4;
      wx_disp::In wi;
      wi.lat = D.lat; wi.lon = D.lon; wi.alt_ft = a_alt_true.get(); wi.hdg_true = hdg_t; wi.pitch = D.pitch; wi.bank = D.bank;
      if (!std::isfinite(wi.alt_ft)) wi.alt_ft = D.alt[0];
      wi.range_nm = rng; wi.mode = wx_tst ? 5 : wxs == 4 ? 4 : 3; wi.sect = WXR.sect; wi.stab = !WXR.stab_off; wi.tilt = WXR.tilt;
      wi.gain = gain; wi.now = now();
      wi.src = wx_tst ? 0 : mapview::wxr(wc, s); wi.src_range_nm = rng;   // simulator rain = data texture only
      // L:DH8D_WXR_PLAIN = 1: fallback, the data texture drawn as it comes (no radials) under our ground returns
      static int lv_plain = -1; if (lv_plain < 0) lv_plain = lv("DH8D_WXR_PLAIN");
      if (wi.src && lvg(lv_plain) > 0.5) { mapview::draw(wi.src, G.cx, G.cy, 2 * G.R, 2 * G.R, 0); wi.src = 0; }
      wx_disp::frame(s, wi);
      wx_disp::draw(s, G.cx, G.cy, G.R, ov_b, BG);
    } else wx_disp::reset(s);
    if (arc) {
      g::arc_line(G.cx, G.cy, G.R / 2, 4.3f, 171.4f, WHT, 2.6f);
      if (wx_pic || wx_tst) for (int sd = -1; sd <= 1; sd += 2) {
        const float a = rad(90 + sd * (float)(WXR.sect ? wx_disp::SCAN_HALF_SECT : wx_disp::SCAN_HALF));
        dashed(G.cx + std::cos(a) * 34, G.cy + std::sin(a) * 34, G.cx + std::cos(a) * G.R, G.cy + std::sin(a) * G.R, WHT, 2.4f, 24, 14);
      }
      if (terr_pic && !hdg_fail) {
        const terr_disp::ArcShape a = terr_disp::arc_shape(G.half);
        const float xs = a.xs * G.R, yt = std::cos(rad(G.half)) * G.R, yc = a.yc * G.R, xb = a.xb * G.R;
        for (int sd = -1; sd <= 1; sd += 2) {
          dashed(G.cx + sd * xs, G.cy + yt, G.cx + sd * xs, G.cy + yc, WHT, 2.4f, 24, 14);
          dashed(G.cx + sd * xs, G.cy + yc, G.cx + sd * xb, G.cy, WHT, 2.4f, 24, 14);
        }
        dashed(G.cx - xb, G.cy, G.cx + xb, G.cy, WHT, 2.4f, 24, 14);
      }
    } else if (!hdg_fail) {
      g::circle(G.cx, G.cy, G.R, false, WHT, 2.6f); g::circle(G.cx, G.cy, G.R / 2, false, WHT, 2.6f);
    }
    // TCAS range ring = the sign that the traffic overlay is selected.
    if (tcas_disp) for (int k = 0; k < 12; k++) {
      const float a = rad(k * 30.f - (float)rot), r = 55, h = 6.0f, c = std::cos(a), q = std::sin(a);
      g::line(G.cx + c * (r - h), G.cy + q * (r - h), G.cx + c * (r + h), G.cy + q * (r + h), WHT, 2.8f);
    }
    const FmsMap &M = FMSMN[s & 1];
    const float yb = ZY + 38;
    int fp_d = 0, fp_s = 0, fp_t = 0; float fp_g = 9999; sym_floor = yb;
    auto symbols = [&](bool first) {
      if (hdg_fail) {   // without a heading only the relative bearings remain: ADF pointers, traffic
        if (arc) nd_ptr_bits[s & 1] = nd_bearing_ptrs(s, G.cx, G.cy, G.R, G.half, false);
        if (tcas_disp && arc) tcas_traffic(G, ppn, tg, nt, 0, ts.abs_alt, D.alt[0]);
        return;
      }
      if (d.data[s] && !ils_fmt) nd_data(s, G, P, rng, d.data[s]);
      fpl_drawn[0] = 0; fpl_stars = 0; leg_gap = 9999; dto_segs = 0;
      if (!ils_fmt) nd_fpl(G, P, rng, acx, acy, M);
        if (first) { fp_d = fpl_drawn[0]; fp_s = fpl_stars; fp_g = leg_gap; fp_t = dto_segs; }
      if (arc) {
        nd_alt_arc(s, G, rng, map_up_t);
        if (!fms) nd_course(G, ns, hdg, col);
        nd_ptr_bits[s & 1] = nd_bearing_ptrs(s, G.cx, G.cy, G.R, G.half);
      } else {
        // tuned VOR / DME stations (bearing + distance known): navaid symbol + ident, course line through the selected one
        for (int i = 0; i < 2; i++) {
          if (!(RX[i].valid && RX[i].kind == NK_VOR && RX[i].dme_valid)) continue;
          const float b = rad((float)wrap360(D.nav[i].radial + 180)), dd0 = (float)RX[i].dme_nm * ppn;
          const float x = acx + std::sin(b) * dd0, y = acy + std::cos(b) * dd0;
          const float dd = std::sqrt((x - G.cx) * (x - G.cx) + (y - G.cy) * (y - G.cy));
          if (!fms && (ns.rx & 1) == i) {
            const float c = rad((float)ns.crs);
            float x0 = x - std::sin(c) * 3 * G.R, y0 = y - std::cos(c) * 3 * G.R, x1 = x + std::sin(c) * 3 * G.R, y1 = y + std::cos(c) * 3 * G.R;
            if (clip_circle(G.cx, G.cy, G.R * 1.08f, x0, y0, x1, y1)) g::line(x0, y0, x1, y1, WHT, 2.4f);
          }
          if (dd <= G.R) { sym_vordme(x, y, WHT); if (D.nav[i].ident[0]) T(x + 18, y - 2, D.nav[i].ident, 22, WHT); }
        }
      }
      if (tcas_disp) tcas_traffic(G, ppn, tg, nt, rot, ts.abs_alt, D.alt[0]);
    };
    if (now() - nav_in[s & 1] >= 1.0) {
      g::save(); g::clip(0, 470, 760, 960 - 470); symbols(true); g::restore();
      g::save(); g::clip(178, yb, 582 - 178, 470 - yb); symbols(false); g::restore();
    }
    fpl_drawn[0] = fp_d; fpl_stars = fp_s;
    { static int l_fp[2] = {-1, -1}; if (l_fp[0] < 0) { l_fp[0] = lv("DH8D_MFD1_FPL"); l_fp[1] = lv("DH8D_MFD2_FPL"); } lvs(l_fp[s & 1], fpl_drawn[0]); }
    { static int l_g[2] = {-1, -1}, l_t[2]; if (l_g[0] < 0) { l_g[0] = lv("DH8D_MFD1_LEG_GAP"); l_g[1] = lv("DH8D_MFD2_LEG_GAP"); l_t[0] = lv("DH8D_MFD1_DTO"); l_t[1] = lv("DH8D_MFD2_DTO"); }
      lvs(l_g[s & 1], std::round(fp_g)); lvs(l_t[s & 1], fp_t); }
    // DH8D_MFDn_PLAN_K = FPL line the PLAN map is centred on (0 = the aircraft), _HOW (1 first waypoint of the FPL page, 2 selected
    // line), _LAT / _LON = map centre
    { static int l_w[2] = {-1, -1}, l_k[2], l_h[2], l_la[2], l_lo[2];
      if (l_w[0] < 0) for (int i = 0; i < 2; i++) { char b[24]; std::snprintf(b, sizeof b, "DH8D_MFD%d_WPTS", i + 1); l_w[i] = lv(b);
        std::snprintf(b, sizeof b, "DH8D_MFD%d_PLAN_K", i + 1); l_k[i] = lv(b); std::snprintf(b, sizeof b, "DH8D_MFD%d_PLAN_HOW", i + 1); l_h[i] = lv(b);
        std::snprintf(b, sizeof b, "DH8D_MFD%d_PLAN_LAT", i + 1); l_la[i] = lv(b); std::snprintf(b, sizeof b, "DH8D_MFD%d_PLAN_LON", i + 1); l_lo[i] = lv(b); }
      lvs(l_w[s & 1], fpl_stars); lvs(l_k[s & 1], wc ? pref.k : 0); lvs(l_h[s & 1], wc ? pref.how : 0);
      lvs(l_la[s & 1], std::round(P.lat * 1e5) / 1e5); lvs(l_lo[s & 1], std::round(P.lon * 1e5) / 1e5); }
    { static int l_rn[2] = {-1, -1}, l_rl[2]; if (l_rn[0] < 0) { l_rn[0] = lv("DH8D_MFD1_RT_N"); l_rn[1] = lv("DH8D_MFD2_RT_N"); l_rl[0] = lv("DH8D_MFD1_RT_LAT1"); l_rl[1] = lv("DH8D_MFD2_RT_LAT1"); }
      const bool rt = !ils_fmt && M.n > 0; lvs(l_rn[s & 1], rt ? M.n : 0); lvs(l_rl[s & 1], rt ? std::round(M.pt[0].lat * 1e5) / 1e5 : 0); }
    navsrc_probe(1, s, ns.rx + 1, ns.crs, arc && !fms && ns.valid && !hdg_fail ? clamp(ns.dev, -1.15, 1.15) : -9, arc && !fms && !hdg_fail);
  }
  g::unclip(); g::restore();

  if (hdg_fail) {
    const float y = G.cy + G.R * (arc ? 0.6f : 0.2f);
    if (arc) g::arc_line(G.cx, G.cy, G.R, 90 - G.half, 2 * G.half, WHT, 2.8f);
    T(G.cx, y + 34, "HDG", 38, RED, g::CENTER); T(G.cx, y - 8, "FAIL", 38, RED, g::CENTER); mark("HDG FAIL", G.cx, y, RED);
  }
  if (arc) {
    if (!hdg_fail) { nd_rose(G, hdg); nd_bugs(G, hdg); nd_hdg_box(G, hdg); }
    // range labels under the left end of the arc and of the half ring
    const float a = rad(90 + G.half);
    char rb[12]; std::snprintf(rb, sizeof rb, "%d", rng); TC(G.cx + std::cos(a) * G.R + 12, G.cy + std::sin(a) * G.R - 19, rb, 24, WHT, g::CENTER);
    std::snprintf(rb, sizeof rb, "%g", rng / 2.0); TC(G.cx - G.R / 2 + 9, G.cy + 4, rb, 24, WHT, g::CENTER);
    if (ils_fmt && nav_src_ils(ns)) nd_glideslope(ns);
  } else if (!hdg_fail) {
    static const char *NESW[4] = {"N", "E", "S", "W"};
    for (int k = 0; k < 4; k++) { const float a = rad(90.f - k * 90); TC(G.cx + std::cos(a) * (G.R + 20), G.cy + std::sin(a) * (G.R + 19), NESW[k], 24, WHT, g::CENTER); }
    for (int k = 0; k < 2; k++) {   // range labels break the circles at about the 7:30 position
      const float r = k ? G.R / 2 : G.R, a = rad(90.f - 232), x = G.cx + std::cos(a) * r, y = G.cy + std::sin(a) * r;
      char b[8]; std::snprintf(b, sizeof b, "%g", k ? rng / 2.0 : (double)rng);
      const float w = tw(b, 22) + 10;
      g::rect(x - w / 2, y - 12, w, 24, BG); TC(x, y, b, 22, WHT, g::CENTER);
    }
  }
  if (ac_in) nd_aircraft(acx, acy, hdg_fail ? 0.f : (float)rot);

  // ---- top left: radar / terrain status (row 1), radar sub-status (row 2), selected heading (ARC)
  if (d.terr[s]) {
    const bool tst = terr_pic && W2.terr_tst_lbl;
    if (tst) { TC(NL, 938, "TERR", 26, WHT); TC(NL + tw("TERR", 26) * 1.14f, 938, "TEST", 26, YEL); }
    else TC(NL, 938, "TERR ON", 26, WHT);
    if (terr_pic && W2.terr_tst_fail) T(G.cx - 52, G.cy + G.R + 24, "TERR FAIL", 26, YEL, g::RIGHT);
    if (W2.terr_inhibit && W2.gpws_pwr) TC(NL, 909, "TERRAIN INHIBIT", 21, YEL);
    else if (tout.hi_valid || tst) {   // highest / lowest terrain shown, hundreds of ft MSL, in the colours of their bands
      auto pc = [](terr_disp::Cls c) { return c >= terr_disp::C_R50 && c != terr_disp::C_YSOL ? RED : c >= terr_disp::C_Y25 ? YEL : GRN; };
      const float px = G.cx + G.R * 0.68f, ph = G.cy + G.R * (arc ? 0.681f : 0.66f);
      if (tout.hi_valid || tst) g::rect(px - tw("000", 28) - 3, ph - G.R * 0.073f - 3, tw("000", 28) + 6, G.R * 0.073f + 27, BG);
      if (tout.hi_valid && !tst) TF(px, ph, 28, pc(tout.hi_cls), g::RIGHT, "%03d", std::max(0, tout.hi_100ft));
      if (tout.lo_valid && !tst) TF(px, ph - G.R * 0.073f, 28, pc(tout.lo_cls), g::RIGHT, "%03d", std::max(0, tout.lo_100ft));
    }
  }
  else {
    static double gnd_t[2] = {-1, -1}; double &gt = gnd_t[s & 1];
    if (!(gnd_rule && wx_act && D.on_ground)) gt = -1; else if (gt < 0 || gt > now()) gt = now();
    const bool rad_gnd = gt >= 0 && now() - gt > 30;
    if (wxs == 5) { TC(NL, 938, "WX", 26, WHT); TC(NL + tw("WX", 26) * 1.24f, 938, "TEST", 26, YEL); }
    else if (wxs == 1) TC(NL, 938, "WAIT", 26, WHT);
    else {
      const char *m = wxs == 0 ? "WX OFF" : wxs == 2 ? "WX STBY" : wxs == 6 ? "WX FAIL" : wxs == 4 ? "WX GMAP"
                    : WXR.rct && WXR.tgt ? "WX RCT/TGT" : WXR.rct ? "WX RCT" : WXR.tgt ? "WX TGT" : "WX ON";
      if (!rad_gnd || blink(1.0, 0.5)) TC(NL, 938, m, 26, wxs == 6 || rad_gnd ? YEL : WHT);
    }
    auto two = [](float x, const char *a, const char *b, Col c) { TC(x, 912, a, 20, c); TC(x, 892, b, 20, c); };
    if (arc && wx_act && !d.wx[s]) two(NL, "DSPLY", "OFF", YEL);
    else if (arc && d.wx[s] && (wx_act || wxs == 5)) {
      char tb[16]; std::snprintf(tb, sizeof tb, "%+.1f\xc2\xb0", WXR.tilt); TC(NL, 903, tb, 24, CYN);
      float x = NL + 100;
      if (WXR.stab_off) { two(x, "STAB", "OFF", YEL); x += 62; }
      else if (pfd_msg_bits(0) & disp::PM_ATT_FAIL) { two(x, "STAB", "FAIL", YEL); x += 62; }
      if (wx_var && wx_act) two(x, "GAIN", "MAN", WHT);
    }
    if (gnd_rule && wx_act && D.on_ground && blink(1.0, 0.5)) TC(G.cx, ZY + 50, "WX TRANSMITTING", 22, YEL, g::CENTER);
  }
  // range set to 10 NM by the terrain alert
  if (terr_pop) { TC(NL, 706, "AUTO", 24, WHT); TC(NL, 681, "RANGE", 24, WHT); }
  if (arc) { char b[12]; std::snprintf(b, sizeof b, "%03.0f", wrap360(std::round(S.ap.hdg_bug))); TC(LV(NL, 869, "HDG", b, CYN, 24), 869, "\xc2\xb0", 24, WHT); }
  double dme_kt = 0, dme_min = 0; const bool dme_ok = !fms && dme_rate(s, ns, dme_kt, dme_min);
  { char b[24]; std::snprintf(b, sizeof b, " %03.0f", wrap360(std::round(ns.crs))); const float xd = NR - tw("\xc2\xb0", 26), xc = xd - tw(b, 26);
    TC(NR, 938, "\xc2\xb0", 26, WHT, g::RIGHT); TC(xd, 938, b + 1, 26, col, g::RIGHT); TC(xc, 938, nm, 26, lc, g::RIGHT); }
  if (fms) {
    disp::FmsExtra fx{}; const disp::FmsSource fs = disp::fms_source(); const bool have = fs && fs(&fx);
    const FmsView &FV = FMSVN[s & 1];
    const bool no_maps = FMSMN[0].n <= 0 && FMSMN[1].n <= 0;
    if (FV.to_id[0]) TC(668, 908, FV.to_id, 26, MAG, g::CENTER); else if (no_maps && have && fx.to_wpt) TC(668, 908, fx.to_wpt, 26, MAG, g::CENTER);
    dist_nm(NR, 880, FV.lnav_valid, FV.dist_nm, MAG);
    const double ete = FV.ete_min;
    if (FV.lnav_valid && ete > 0 && ete < 1440) { const int m = (int)std::fmod(D.zulu_s / 60 + ete, 1440.0); char b[12]; std::snprintf(b, sizeof b, "%02d:%02d", m / 60, m % 60); TC(NR, 852, b, 26, MAG, g::RIGHT); }
    else TC(NR, 852, "--:--", 26, WHT, g::RIGHT);
  } else {
    char b[12]; const bool dead = nav_no_data(ns);
    if (dead) std::snprintf(b, sizeof b, "---.--"); else std::snprintf(b, sizeof b, "%.2f", ns.freq_mhz > 100 ? ns.freq_mhz : D.nav[ns.rx & 1].freq);
    TC(NR, 908, b, 26, dead ? WHT : col, g::RIGHT);
    dist_nm(NR, 880, ns.dme_valid && !dead, ns.dme_nm, ns.dme_valid && !dead ? col : WHT);
    if (ns.dme_hold && !dead && !(s == 1 && ns.rx == 0)) TC(NR - tw("NM", 26) - 82, 880, "H", 26, YEL, g::RIGHT);
    TC(NR, 850, "MIN", 20, WHT, g::RIGHT);
    if (dme_ok && dme_min < 99.5) std::snprintf(b, sizeof b, "%.0f", dme_min); else std::snprintf(b, sizeof b, "---");
    TC(NR - tw("MIN", 20) - 8, 852, b, 26, WHT, g::RIGHT);
  }
  { static int l_nb[2] = {-1, -1}; if (l_nb[0] < 0) { l_nb[0] = lv("DH8D_MFD1_NAVBLK"); l_nb[1] = lv("DH8D_MFD2_NAVBLK"); } lvs(l_nb[s & 1], fms ? 2 : 1); }
  // ---- left: wind (arrow = direction the wind blows to, map-relative; ARC only), TAS / GS
  const float y_tas = arc ? 410 : 413, y_gs = arc ? 383 : 386;
  if (arc && D.wvel < 3.5 && !D.on_ground) TC(NL, 441, "LGT/VAR", 24, GRN);
  else if (arc && !D.on_ground) {
    g::save(); g::translate(NL + 26, 441); g::rotate((float)wrap180(D.wdir + 180 - hdg_t));
    g::line(0, -13, 0, 11, GRN, 2.6f); g::line(0, 13, -6, 3, GRN, 2.6f); g::line(0, 13, 6, 3, GRN, 2.6f); g::restore();
    char b[8]; std::snprintf(b, sizeof b, "%.0f", D.wvel); TC(NL + 112 - tw("000", 26), 441, b, 26, WHT);
  } else if (arc && D.on_ground) TC(NL + 70, 441, "---", 26, WHT, g::CENTER);
  { char b[8]; std::snprintf(b, sizeof b, "%.0f", std::fmax(D.tas, 0)); if (pfd_msg_bits(s) & disp::PM_IAS_FAIL) std::strcpy(b, "---");
    TC(NL, y_tas, "TAS", 26, WHT); TC(NL + 112, y_tas, b, 26, WHT, g::RIGHT);
    const bool gok = fms ? FMSVN[s & 1].on : dme_ok;
    if (gok) std::snprintf(b, sizeof b, "%.0f", std::fmax(fms ? D.gs : dme_kt, 0)); else std::strcpy(b, "---");
    TC(NL, y_gs, "GS", 26, WHT); TC(NL + 112, y_gs, b, 26, fms && gok ? MAG : WHT, g::RIGHT); }
  if (arc) brg_legends(1, s, 321, NL, NR, 23);
  // ---- right: TCAS status
  const float y_t1 = arc ? 407 : 411, y_t2 = arc ? 380 : 384;
  if (W2.tcas_fail) { TC(NR - 80, y_t1, "TCAS", 26, RED); TC(NR - 80, y_t2, "FAIL", 26, RED); }
  else {
    const int tm = tsrc ? ts.mode : W2.tcas_mode;
    const char *l2 = tm == 0 ? "STBY" : tm == 1 ? "TA ONLY" : tm == 3 ? "TEST" : "TA/RA";
    const float tx = tm == 1 ? NR - 3 - tw(l2, 26) : NR - 80;
    if (tm == 0 || tm == 3) { const Col tc = tm == 3 ? YEL : WHT; TC(tx, y_t1, "TCAS", 26, tc); TC(tx, y_t2, l2, 26, tc); }
    else {   // below the mode: altitude band other than normal, altitude tags as altitudes
      TC(tx, y_t1, l2, 26, WHT);
      char r2[12]; std::snprintf(r2, sizeof r2, "%s%s%s", RV.tcas_vert == 0 ? "ABV" : RV.tcas_vert == 2 ? "BLW" : "", RV.tcas_vert != 1 && RV.tcas_abs ? " " : "", RV.tcas_abs ? "ABS" : "");
      if (r2[0]) TC(NR - 3, y_t2, r2, 26, WHT, g::RIGHT);
    }
  }
  // ---- bottom row of the NAV zone: DME 1 / 2, FMS cross-track
  const float yd = ZY + 19;
  for (int i = 0; i < 2; i++) {
    char l[8]; std::snprintf(l, sizeof l, "DME%d", i + 1);
    TC(i ? NR - 195 : NL, yd, l, 24, WHT);
    if (RX[i].dme_hold && !(s == 1 && i == 0)) TC(i ? NR - 129 : NL + 68, yd, "H", 22, YEL, g::CENTER);
    dist_nm(i ? NR : NL + 190, yd, RX[i].dme_valid, RX[i].dme_nm, WHT, 25);
  }
  const bool xtk_on = fms && FMSVN[s & 1].lnav_valid;
  if (xtk_on) {
    const double xtk = FMSVN[s & 1].hsi_xtk_nm;
    if (std::fabs(xtk) >= 0.01) TC(342, yd, xtk > 0 ? "R" : "L", 25, MAG, g::RIGHT);
    dist_nm(452, yd, true, std::fabs(xtk), MAG, 25);
  }
  // DATA reminders on the left above the wind (none in the ILS format)
  if (efcp_no_data(s) > 0) { if (blink(1.0, 0.5)) TC(NL, 505, "NO DATA", 24, WHT); }
  else if (d.data[s] && !ils_fmt) { if (d.data[s] & 1) TC(NL, 505, "NAV", 24, UBL); if (d.data[s] & 2) TC(NL, 482, "APT", 24, UBL); }
  if (att_one()) TF(275, 933, 22, YEL, g::CENTER, AH[att_of(s) & 1].dg ? "DG%d" : "HDG%d", att_of(s) + 1);   // one heading unit on both sides
  else if (AH[att_of(s) & 1].dg) T(275, 933, "DG", 22, WHT, g::CENTER);
}

static bool sys_data_ok() {   // input / output processor data valid (pointers and digits are removed without it)
  static int id = -1, i1 = -1, i2 = -1; if (id < 0) { id = lv("DH8D_FAIL_IOP"); i1 = lv("DH8D_FAIL_IOP1"); i2 = lv("DH8D_FAIL_IOP2"); }
  // failure hook: input / output processors lost (L:DH8D_FAIL_IOP = both; one IOP alone keeps the data, the
  // other processor still feeds the pages, IOPS FAIL = both IOP1 and IOP2 hooks)
  return lvg(id) < 0.5 && !(lvg(i1) > 0.5 && lvg(i2) > 0.5);
}
static void ld(char *b, size_t n, double frac, char sign = 0) {   // load: 1.00 = 100 %, leading zero suppressed, + above 100 %
  const int v = (int)std::lround(clamp(std::fabs(frac), 0, 1.99) * 100);
  const char *sg = sign == '-' ? "-" : v > 100 ? "+" : "";
  if (v >= 100) std::snprintf(b, n, "%s%d.%02d", sg, v / 100, v % 100); else std::snprintf(b, n, "%s.%02d", sg, v);
}
// value group: outer box x0..x2, one divider at x1 (0 = none), rows centred on yc[]
static void grp(float x0, float x1, float x2, float ytop, float ybot) {
  box(x0, ybot, x2 - x0, ytop - ybot, WHT, 2.4f);
  if (x1 > 0) g::line(x1, ybot, x1, ytop, WHT, 2.4f);
}
static void val(float xr, float yc, const char *s, Col c) {
  const char *dot = std::strchr(s, '.');
  if (!dot) { TC(xr - 13, yc, s, 31, c, g::RIGHT); return; }
  char head[16]; const size_t n = std::min((size_t)(dot - s), sizeof head - 1); std::memcpy(head, s, n); head[n] = 0;
  const float xf = xr - 13 - tw(dot + 1, 31);   // left end of the fraction
  TC(xr - 13, yc, dot + 1, 31, c, g::RIGHT); TC(xf + 4, yc, ".", 31, c, g::RIGHT);
  if (n) TC(xf - tw(".", 31), yc, head, 31, c, g::RIGHT);
}
// bus voltage: whole volts in full size, a decimal point on the base line, the tenth as a small digit
static void val_volt(float xr, float yc, double v, Col c) {   // xr = left edge of the whole volts
  const double r = std::round(std::fmax(v, 0) * 10) / 10; char a[8], d[4];
  std::snprintf(a, sizeof a, "%d", (int)r); std::snprintf(d, sizeof d, "%d", (int)std::lround((r - (int)r) * 10));
  const float xe = xr + tw(a, 31);
  TC(xr, yc, a, 31, c); g::circle(xe + 3.5f, yc - 31 * 0.33f + 2, 2, true, c); TC(xe + 8, yc - 4.3f, d, 18, c);
}

// ------------------------------------------------------------------ ELECTRICAL
static void sys_elec() {
  const Elec &e = S.el;
  const bool ok = sys_data_ok();
  char b[16];
  title_box(381, 904, "ELECTRICAL", 31, WHT);
  if (e.dc_ext) { TC(96, 906, "DC EXT", 26, GRN); TC(96, 877, "PWR ON", 26, GRN); }
  if (e.ac_ext) { TC(575, 906, "AC EXT", 26, GRN); TC(575, 877, "PWR ON", 26, GRN); }
  static const float RY1[3] = {771.5, 736, 701}, RY2[3] = {571, 537.5, 504};
  // BATT: load + temperature (yellow from 50 C, red above 65 C)
  TC(188, 834, "BATT", 31, WHT, g::CENTER);
  TC(152, 807, "LOAD", 20.5f, UBL, g::CENTER); TC(238, 807, "\xc2\xb0" "C", 20.5f, UBL, g::CENTER);
  grp(99, 205, 272, 791.5f, 684);
  static const char *bn[3] = {"MAIN", "AUX", "STBY"};
  const double bl[3] = {e.a_main, e.a_aux, e.a_stby};
  for (int i = 0; i < 3; i++) {
    TC(95, RY1[i] - 2, bn[i], 26, WHT, g::RIGHT);
    if (!ok) { val(205, RY1[i], "---", WHT); val(272, RY1[i], "---", WHT); continue; }
    ld(b, sizeof b, bl[i] / 100.0, bl[i] > 0.5 ? '-' : 0); val(205, RY1[i], b, WHT);
    const double t = SX.batt_t[i];
    std::snprintf(b, sizeof b, "%+.0f", t); val(272, RY1[i], b, t > 65 ? RED : t >= 50 ? YEL : WHT);
  }
  // DC BUS volts
  TC(185, 632, "DC BUS", 31, WHT, g::CENTER);
  TC(125, 604, "L", 20.5f, WHT, g::CENTER); TC(182, 604, "VOLT", 20.5f, UBL, g::CENTER); TC(240, 604, "R", 20.5f, WHT, g::CENTER);
  grp(99, 181, 264, 591, 484);
  static const char *dn[3] = {"ESS", "MAIN", "SEC"};
  const double vl[3] = {e.v_l_ess, e.v_l_main, e.v_l_sec}, vr[3] = {e.v_r_ess, e.v_r_main, e.v_r_sec};
  for (int i = 0; i < 3; i++) {
    TC(95, RY2[i] - 2, dn[i], 26, WHT, g::RIGHT);
    if (!ok) { val(181, RY2[i], "---", WHT); val(264, RY2[i], "---", WHT); continue; }
    static const int VB[3][2] = {{CB_PWR_MON_L, CB_PWR_MON_R}, {CB_VOLT_LM, CB_VOLT_RM}, {CB_VOLT_LS, CB_VOLT_RS}};
    if (cb_off(VB[i][0])) val(181, RY2[i], "---", WHT); else val_volt(111, RY2[i], vl[i], WHT);
    if (cb_off(VB[i][1])) val(264, RY2[i], "---", WHT); else val_volt(187, RY2[i], vr[i], WHT);
  }
  // APU GEN / DC GEN / TRU loads
  TC(390, 834, "APU GEN", 31, WHT, g::CENTER); TC(394, 807, "LOAD", 20.5f, UBL, g::CENTER);
  grp(343, 0, 446, 791.5f, 754);
  ld(b, sizeof b, S.en.apu_gen ? e.a_apu_gen / 400.0 : 0); val(446, 773, ok ? b : "---", WHT);
  TC(391, 704, "DC GEN", 31, WHT, g::CENTER);
  TC(340, 676, "1", 31, WHT, g::CENTER); TC(393, 675, "LOAD", 20.5f, UBL, g::CENTER); TC(448, 676, "2", 31, WHT, g::CENTER);
  grp(290, 391, 492, 656.5f, 619);
  ld(b, sizeof b, e.a_gen1 / 400.0); val(391, 638, ok ? b : "---", WHT);
  ld(b, sizeof b, e.a_gen2 / 400.0); val(492, 638, ok ? b : "---", WHT);
  TC(388, 564, "TRU", 31, WHT, g::CENTER);
  TC(340, 540, "1", 31, WHT, g::CENTER); TC(393, 539, "LOAD", 20.5f, UBL, g::CENTER); TC(448, 540, "2", 31, WHT, g::CENTER);
  grp(290, 391, 492, 521.5f, 484.5f);
  const double tru[2] = {e.a_tru[0] / 300.0, e.a_tru[1] / 300.0};
  ld(b, sizeof b, tru[0]); val(391, 503, ok ? b : "---", WHT);
  ld(b, sizeof b, tru[1]); val(492, 503, ok ? b : "---", WHT);
  // AC GEN 1 / 2: phase volts + load
  for (int gnr = 0; gnr < 2; gnr++) {
    const float *ry = gnr ? RY2 : RY1; const float yt = gnr ? 632.f : 834.f;
    char t[12]; std::snprintf(t, sizeof t, "AC GEN %d", gnr + 1);
    TC(627, yt, t, 31, WHT, g::CENTER);
    TC(572, yt - 27, "VOLT", 20.5f, UBL, g::CENTER); TC(668, yt - 27, "LOAD", 20.5f, UBL, g::CENTER);
    grp(534, 610, 722, gnr ? 591.f : 791.5f, gnr ? 484.f : 684.f);
    const double v = gnr ? e.v_ac_r : e.v_ac_l, l = gnr ? e.load_ac2 : e.load_ac1;
    const bool gen = e.ac_gen_on[gnr] && !e.ac_ext;
    for (int k = 0; k < 3; k++) {
      const char pl[2] = {"ABC"[k], 0}; TC(525, ry[k] - 2, pl, 26, WHT, g::RIGHT);
      if (!ok) { val(608, ry[k], "---", WHT); val(715, ry[k], "---", WHT); continue; }
      static const int VM[2][3] = {{CB_ACVM_LA, CB_ACVM_LB, CB_ACVM_LC}, {CB_ACVM_RA, CB_ACVM_RB, CB_ACVM_RC}};
      static const float SH[2][3] = {{0.5f, 1.6f, 0.9f}, {0.5f, 1.0f, 1.5f}}, DV[2][3] = {{1, -1, 0}, {1, 0, -1}};
      std::snprintf(b, sizeof b, "%.0f", gen ? v + DV[gnr][k] : 0); val(608, ry[k], cb_off(VM[gnr][k]) ? "---" : b, WHT);
      ld(b, sizeof b, gen ? l * SH[gnr][k] : 0); val(715, ry[k], b, WHT);
    }
  }
}

// ------------------------------------------------------------------ FUEL
// the quantity dials keep their 0..7 x1000 scale in either unit
static double wu_k() { return units_lb() ? LB : 1; }
static const char *wu_q() { return units_lb() ? "LBS" : "KG"; }
static char g_fuel_probe[96], g_eng_probe[96];
static void fuel_dial(float cx, float cy, float r, double q, bool valid, Col pc) {
  g::circle(cx, cy, r, false, WHT, 3);
  T(cx + 2, cy + 23, "QTY", 24, WHT, g::CENTER);
  T(cx, cy - 27, wu_q(), 19, UBL, g::CENTER); T(cx, cy - 47, "x1000", 19, UBL, g::CENTER);
  if (!valid) return;   // scale and pointer removed without valid data
  for (int k = 0; k <= 14; k++) {
    const float a = rad(245 - k * 22.5f), l = k % 2 ? 8.f : 14.f;
    g::line(cx + std::cos(a) * r, cy + std::sin(a) * r, cx + std::cos(a) * (r - l), cy + std::sin(a) * (r - l), WHT, 2.4f);
    if (k % 2 == 0) TF(cx + std::cos(a) * (r - 30), cy + std::sin(a) * (r - 30) - 9, 25, WHT, g::CENTER, "%d", k / 2);
  }
  const float a = rad(245 - (float)clamp(q / 1000.0, 0, 7.1) * 45.f), px = -std::sin(a), py = std::cos(a);
  float p[10] = {cx + std::cos(a) * (r - 4), cy + std::sin(a) * (r - 4), cx + std::cos(a) * (r - 20) + px * 6, cy + std::sin(a) * (r - 20) + py * 6,
                 cx + px * 6, cy + py * 6, cx - px * 6, cy - py * 6, cx + std::cos(a) * (r - 20) - px * 6, cy + std::sin(a) * (r - 20) - py * 6};
  g::poly(p, 5, pc);
}
// two-row annunciator: upper row white text, lower row black on green
static void onoff(float x, float ytop, float w, const char *up, const char *lo, int st) {   // st 0 upper, 1 lower, -1 transit, -2 no data
  box(x, ytop - 78, w, 78, WHT, 2.4f); g::line(x, ytop - 39, x + w, ytop - 39, WHT, 2);
  if (st == 0) TC(x + w / 2, ytop - 19, up, 26, WHT, g::CENTER);
  else if (st == 1) { g::rect(x + 2, ytop - 77, w - 4, 37, GRN); TC(x + w / 2, ytop - 58, lo, 26, BLK, g::CENTER); }
  else if (st == -2) TC(x + w / 2, ytop - 19, "---", 23, WHT, g::CENTER);
}
static void sys_fuel() {
  const Fuel &f = S.fu;
  const bool ok = sys_data_ok();
  title_box(380, 918, "FUEL", 28, WHT);
  const int xfer = (int)std::lround(ctl(FUEL_XFER));   // 0 = to tank 2, 1 = OFF, 2 = to tank 1
  const bool vopen = SX.xfer_valve_open || f.xfer;
  for (int i = 0; i < 2; i++) {
    const float x = i ? 575 : 66;
    TC(x + 58, 906, "VALVE", 21, WHT, g::CENTER);
    onoff(x, 887, 116, "CLOSED", "OPEN", !ok ? -2 : SX.xfer_fail ? -1 : vopen ? 1 : 0);
  }
  TC(381, 870, "TRANSFER SW", 21, WHT, g::CENTER);
  box(306, 808, 150, 44, WHT, 2.4f);
  if (xfer == 1) TC(381, 830, "OFF", 23, WHT, g::CENTER);
  else { const float sd = xfer == 0 ? 1.f : -1.f; g::tri(381 + sd * 30, 830, 381 - sd * 18, 843, 381 - sd * 18, 817, WHT); }   // points to the receiving tank
  TC(248, 844, "TO", 19, WHT, g::CENTER); TC(248, 822, "TANK1", 19, WHT, g::CENTER);
  TC(516, 844, "TO", 19, WHT, g::CENTER); TC(516, 822, "TANK2", 19, WHT, g::CENTER);
  // aux pumps: pressure circle (green = pressure), switch state
  g::line(382, 602, 382, 778, WHT, 2.4f);
  for (int i = 0; i < 2; i++) {
    const float x = i ? 452 : 312;
    if (f.aux_pump[i]) g::circle(x, 754, 23, true, GRN);
    g::circle(x, 754, 23, false, WHT, 2.6f);
    char t[8]; std::snprintf(t, sizeof t, "TANK%d", i + 1);
    TC(x, 704, t, 19, WHT, g::CENTER); TC(x, 682, "AUX PUMP", 19, WHT, g::CENTER);
    TC(x, 648, "SW", 19, WHT, g::CENTER);
    const bool sw = on(i ? AUX_PUMP2 : AUX_PUMP1);
    if (!ok) TC(x, 618, "---", 22, WHT, g::CENTER);
    else if (sw) { g::rect(x - 29, 604, 58, 28, GRN); TC(x, 618, "ON", 22, BLK, g::CENTER); }
    else { box(x - 29, 604, 58, 28, WHT, 2.2f); TC(x, 618, "OFF", 22, WHT, g::CENTER); }
  }
  const Col pc = SX.imbalance ? YEL : PURE_W;
  fuel_dial(131, 643, 102, f.tank_kg[0] * wu_k(), ok, pc);
  fuel_dial(628, 643, 102, f.tank_kg[1] * wu_k(), ok, pc);
  { char tb[12]; float x = 34; TC(x, 509, "TANK", 26, WHT); x += tw("TANK", 26) + 12;
    if (ok) std::snprintf(tb, sizeof tb, "%+.0f", f.temp_c[0]); else std::snprintf(tb, sizeof tb, "---");
    TC(x, 510, tb, 31, WHT); TC(x + tw(tb, 31) + 4, 509, "\xc2\xb0" "C", 22, UBL); }
  TC(381, 544, "TOTAL FUEL", 24, WHT, g::CENTER);
  { char tb[12]; if (ok) std::snprintf(tb, sizeof tb, "%.0f", std::round((f.tank_kg[0] + f.tank_kg[1]) * wu_k() / 10) * 10); else std::snprintf(tb, sizeof tb, "----");
    TC(392, 511, tb, 31, WHT, g::RIGHT); TC(398, 509, wu_q(), 21, UBL);
    std::snprintf(g_fuel_probe, sizeof g_fuel_probe, "qty=%s total=%s d1=%.0f d2=%.0f", wu_q(), tb, f.tank_kg[0] * wu_k(), f.tank_kg[1] * wu_k()); }
}

// ------------------------------------------------------------------ ENGINE (digital)
static Col stc(int st) { return st >= 2 ? RED : st == 1 ? YEL : WHT; }
static void chevrons(float yc) {
  float l[6] = {332, yc + 13, 319, yc, 332, yc - 13}, r[6] = {428, yc + 13, 441, yc, 428, yc - 13};
  g::polyline(l, 3, WHT, 2.2f); g::polyline(r, 3, WHT, 2.2f);
}
void eng_page() {
  const Eng &e = S.en;
  const bool ok = sys_data_ok(), bus = S.el.v_l_ess > 18 || S.el.v_r_ess > 18;
  static const char *RT[6] = {"", "MCR", "MCL", "NTOP", "RDC TOP", "MTOP"};
  char b[16];
  title_box(380, 924, "ENGINE", 28, WHT);
  { static double up_t = -1; const bool up = PW.uptrim[0] || PW.uptrim[1] || PW.af_test_up;
    if (!up) up_t = -1; else if (up_t < 0) up_t = now();
    if (up && now() - up_t < 5) title_box(380, 873, "UPTRIM", 26, WHT, true); else if (up) TC(380, 882, "UPTRIM", 26, WHT, g::CENTER); }
  static bool arm_p = false; static double arm_t = 0;
  if (PW.af_arm && !arm_p) arm_t = now(); arm_p = PW.af_arm;
  if (PW.af_arm && now() - arm_t >= 2) TC(380, 771, "A/F ARM", 25, WHT, g::CENTER);
  else if (PW.af_arm) title_box(380, 762, "A/F ARM", 25, WHT, true);
  else if (PW.af_select) TC(380, 771, "A/F SELECT", 25, WHT, g::CENTER);
  // centre: TRQ / PROP RPM / ITT pairs around the legend
  TC(380, 846, "TRQ", 20, WHT, g::CENTER); TC(380, 823, "%", 20, UBL, g::CENTER); chevrons(834);
  TC(380, 733, "PROP", 20, WHT, g::CENTER); TC(380, 711, "RPM", 20, UBL, g::CENTER); chevrons(721);
  TC(380, 627, "ITT", 20, WHT, g::CENTER); TC(380, 604, "\xc2\xb0" "C", 20, UBL, g::CENTER); chevrons(615);
  TC(380, 530, "FUEL", 21, WHT, g::CENTER); TC(380, 498, wu_q(), 19, UBL, g::CENTER);
  TC(380, 456, "\xc2\xb0" "C", 20, UBL, g::CENTER);
  TC(296, 394, "SAT", 23, WHT);
  if (ok) { std::snprintf(b, sizeof b, "%+.0f", D.sat); TC(360, 395, b, 29, WHT); TC(362 + tw(b, 29), 394, "\xc2\xb0" "C", 21, UBL); }
  for (int i = 0; i < 2; i++) {
    const float cx = i ? 660.f : 100.f;   // side column centre
    const int al = i ? g::LEFT : g::RIGHT; const float vx = i ? 474.f : 293.f, fx = i ? 408.f : 352.f;
    static int l_mcp[2] = {-1, -1}; if (l_mcp[i] < 0) l_mcp[i] = lv(i ? "DH8D_ENG_RATING_MCP2" : "DH8D_ENG_RATING_MCP1");
    const bool val_ok = ok && (bus || e.nh[i] > 20) && !PW.fadec_fail[i], mcp = lvg(l_mcp[i]) > 0.5;   // data of this engine valid
    const int rt = val_ok ? (int)clamp(PW.rating[i], 0, 5) : 0;
    if (rt) TC(cx, 936, mcp ? "MCP" : RT[rt], 29, WHT, g::CENTER);
    if (rt) { std::snprintf(b, sizeof b, "%.0f", PW.trq_bug[i]); TC(cx + 8, 897, b, 27, CYN, g::RIGHT); TC(cx + 11, 895, "%", 19, CYN); }
    if (const int bl = rt && !mcp ? bleed_legend(i) : 0) TC(cx, 865, "BLEED", 25, bl == 2 ? YEL : WHT, g::CENTER);
    TC(cx - 14, 821, "NH", 25, WHT, g::CENTER); TC(cx, 796, "%RPM", 19, UBL, g::CENTER);
    TC(cx - 14, 714, "FF", 25, WHT, g::CENTER); TC(cx - 8, 690, units_lb() ? "PPH" : "KG/H", 19, UBL, g::CENTER);
    TC(cx - 14, 607, "NL", 25, WHT, g::CENTER); TC(cx, 583, "%RPM", 19, UBL, g::CENTER);
    TC(cx + 5, 446, "OIL", 22, WHT, g::CENTER); TC(cx - 45, 423, "\xc2\xb0" "C", 20, UBL, g::CENTER); TC(cx + 53, 423, "PSI", 20, UBL, g::CENTER);
    if (!val_ok) {
      TC(cx, 765, "---", 29, WHT, g::CENTER); TC(cx, 662, "----", 29, WHT, g::CENTER); TC(cx, 555, "---", 29, WHT, g::CENTER);
      TC(vx, 834, "---", 30, WHT, al); TC(vx, 721, "----", 30, WHT, al); TC(vx, 615, "----", 30, WHT, al);
      if (ok && FI.qty_valid[i]) { std::snprintf(b, sizeof b, "%.0f", std::round(S.fu.tank_kg[i] * wu_k() / 10) * 10); TC(fx, 499, b, 29, SX.imbalance ? YEL : WHT, al); }
      else TC(fx, 499, "----", 29, WHT, al);
      TC(cx - 45, 395, "--", 22, WHT, g::CENTER); TC(cx + 55, 395, "--", 22, WHT, g::CENTER);
      continue;
    }
    // NH with a small decimal
    { const double v = std::round(std::fmax(e.nh[i], 0) * 10) / 10; char a[8], dcm[4];
      std::snprintf(a, sizeof a, "%d", (int)v); std::snprintf(dcm, sizeof dcm, ".%d", (int)std::lround((v - (int)v) * 10));
      const float w = tw(a, 29) + tw(dcm, 21), x0 = cx - w / 2;
      TC(x0, 765, a, 29, stc(PW.nh_state[i])); TC(x0 + tw(a, 29), 763, dcm, 21, stc(PW.nh_state[i])); }
    std::snprintf(b, sizeof b, "%.0f", ff_readout(e.ff[i] * wu_k())); TC(cx - 6, 662, b, 29, WHT, g::CENTER);
    std::snprintf(b, sizeof b, "%.0f", clamp(e.nl[i], 0, 199)); TC(cx - 6, 555, b, 29, WHT, g::CENTER);
    std::snprintf(b, sizeof b, "%.0f", clamp(e.trq[i], 0, 199)); TC(vx, 834, b, 30, stc(PW.trq_state[i]), al);
    std::snprintf(b, sizeof b, "%.0f", clamp(np_readout(e.np[i]), 0, 1990)); TC(vx, 721, b, 30, stc(PW.np_state[i]), al);
    std::snprintf(b, sizeof b, "%.0f", clamp(e.itt[i], -99, 1999)); TC(vx, 615, b, 30, stc(PW.itt_state[i]), al);
    std::snprintf(b, sizeof b, "%.0f", std::round(S.fu.tank_kg[i] * wu_k() / 10) * 10); TC(fx, 499, b, 29, SX.imbalance ? YEL : WHT, al);
    { char fb[16]; std::snprintf(fb, sizeof fb, "%.0f", ff_readout(e.ff[i] * wu_k()));
      const size_t n = i ? std::strlen(g_eng_probe) : 0;
      std::snprintf(g_eng_probe + n, sizeof g_eng_probe - n, "%sfuel=%s ff=%s q%d=%s ff%d=%s", i ? " " : "", wu_q(), units_lb() ? "PPH" : "KG/H", i + 1, b, i + 1, fb); }
    std::snprintf(b, sizeof b, "%+.0f", S.fu.temp_c[i]); TC(fx, 457, b, 27, SX.fuel_temp_abn[i] ? YEL : WHT, al);
    std::snprintf(b, sizeof b, "%.0f", e.oil_t[i]); TC(cx - 45, 395, b, 22, stc(PW.oilt_state[i]), g::CENTER);
    if (oilp_ind(i)) { std::snprintf(b, sizeof b, "%.0f", e.oil_p[i]); TC(cx + 55, 395, b, 22, stc(PW.oilp_state[i]), g::CENTER); } else TC(cx + 55, 395, "---", 22, WHT, g::CENTER);
  }
}

// ------------------------------------------------------------------ DOORS
// Plan view, nose up. Exits: 0 forward passenger (airstair), 1 aft passenger, 2 aft baggage, 3 forward baggage; the two
// right-hand doors come from the model (forward emergency exit, aft service door).
static void sys_doors() {
  static int l_fwd = -1, l_aft = -1, l_inv = -1, l_out = -1;
  if (l_fwd < 0) { l_fwd = lv("DH8D_DOOR_SVC_FWD"); l_aft = lv("DH8D_DOOR_SVC_AFT"); l_inv = lv("DH8D_FAIL_DOOR_DATA"); l_out = lv("DH8D_DOOR_INVALID"); }
  // the door switches come through the sensor unit of the landing gear: without it, or with its door data bad, one message for the whole page
  const bool inv = lvg(l_inv) > 0.5 || (cb_off(CB_WOW1_E, CB_WOW1_M) && cb_off(CB_WOW2_E, CB_WOW2_M));
  lvs(l_out, inv ? 1 : 0);
  title_box(107, 913, "DOORS", 28, WHT);
  const float cx = 372, hw = 37;
  { NVGcontext *vg = g::vg();   // fuselage: ogive nose, parallel sides open at the bottom; wing stubs
    nvgBeginPath(vg);
    nvgMoveTo(vg, cx - hw, 493); nvgLineTo(vg, cx - hw, 835);
    nvgBezierTo(vg, cx - hw + 4, 880, cx - 14, 920, cx, 920);
    nvgBezierTo(vg, cx + 14, 920, cx + hw - 4, 880, cx + hw, 835);
    nvgLineTo(vg, cx + hw, 493);
    nvgStrokeWidth(vg, 2.6f); nvgStrokeColor(vg, nvgRGBAf(WHT.r, WHT.g, WHT.b, 1)); nvgStroke(vg); }
  for (int sd = -1; sd <= 1; sd += 2) {
    g::line(cx + sd * hw, 705, cx + sd * 183, 694, WHT, 2.4f); g::line(cx + sd * hw, 660, cx + sd * 183, 660, WHT, 2.4f);
  }
  if (inv) TC(cx, 610, "INVALID DATA", 28, WHT, g::CENTER);
  const bool ok = sys_data_ok() && !inv;
  struct DoorDef { float y; bool right; const char *n1, *n2; double open; };
  const DoorDef DD[6] = {
    {796, false, "PAX", nullptr, D.door_v[0]}, {796, true, "BAGGAGE", nullptr, D.door_v[3]},
    {747, true, "EMERG", "EXIT", std::fmax(lvg(l_fwd), D.door_v[4])}, {574, false, "PAX", nullptr, D.door_v[1]},
    {574, true, "SERVICE", nullptr, std::fmax(lvg(l_aft), D.door_v[5])}, {526, false, "BAGGAGE", nullptr, D.door_v[2]}};
  for (const DoorDef &d : DD) {
    const bool open = d.open > 0.05;
    const float x = d.right ? cx + hw - 22 : cx - hw;
    if (!ok) box(x + 1, d.y + 1, 20, 30, WHT, 2);          // no data: empty outline
    else g::rect(x, d.y, 22, 32, open ? RED : GRN);
    const float lx = d.right ? cx + hw + 17 : cx - hw - 17;
    g::line(lx, d.y + 20, lx + (d.right ? 20 : -20), d.y + 20, WHT, 2.4f);
    const float tx = d.right ? cx + hw + 51 : cx - hw - 47;
    const Col tc = ok && open ? RED : WHT;
    TC(tx, d.y + 19, d.n1, 26, tc, d.right ? g::LEFT : g::RIGHT);
    if (d.n2) TC(tx, d.y - 8, d.n2, 26, tc, g::LEFT);
  }
}

// ================================================================== permanent systems data area (bottom zone)
static void ptr(float x, float y, float a_deg, float r0, float r1, float hw, Col c) {
  const float a = rad(a_deg), ux = std::cos(a), uy = std::sin(a);
  g::tri(x + ux * r0 - uy * hw, y + uy * r0 + ux * hw, x + ux * r0 + uy * hw, y + uy * r0 - ux * hw, x + ux * r1, y + uy * r1, c);
}
static void hub(float x, float y, float r) { g::circle(x, y, r, true, BG); g::circle(x, y, r, false, WHT, 2.5f); }
static void rtick(float x, float y, float a_deg, float r0, float r1) {
  const float a = rad(a_deg); g::line(x + std::cos(a) * r0, y + std::sin(a) * r0, x + std::cos(a) * r1, y + std::sin(a) * r1, WHT, 2.5f);
}
// spoiler: hub, pointer horizontal outboard when retracted, quarter arc from the pointer tip up and inboard, end tick
static void spoiler_ind(float x, float y, float sgn, double v, bool valid, const char *lbl, float lx) {
  if (sgn < 0) { g::arc_line(x, y, 48, 100, 80, WHT, 2.6f); rtick(x, y, 100, 48, 55); }
  else { g::arc_line(x, y, 48, 0, 80, WHT, 2.6f); rtick(x, y, 80, 48, 55); }
  const float full = 80.f - 2.6f / 48.f * 57.2958f;
  if (valid) ptr(x, y, sgn < 0 ? 180 - (float)clamp(v, 0, 1) * full : (float)clamp(v, 0, 1) * full, 10, 47, 6.5f, PURE_W);
  hub(x, y, 11.5f);
  TC(lx, y - 28.5f, lbl, 26, WHT, g::CENTER);
}
// PFCS group (spoilers LO LI RI RO, elevators, rudder); the composite format moves it right and up without the title
static void pfcs(float ox, float oy, bool title) {
  const bool ok = sys_data_ok();
  g::save(); g::translate(ox, oy);
  if (title) { box(335.5f, 202.5f, 89, 40, WHT, 2.2f); TC(380, 222.5f, "PFCS", 31, WHT, g::CENTER); }
  TC(381, 171, "SPOILERS", 20.5f, WHT, g::CENTER);
  { float br[8] = {244.7f, 127.6f, 275, 143.5f, 485, 143.5f, 515.3f, 127.6f}; g::polyline(br, 4, WHT, 2.6f); }
  g::line(380, 143.5f, 380, 125, WHT, 2.6f);
  const bool spl_ok = !cb_off(CB_SPLR_IND);
  spoiler_ind(176.6f, 127.6f, -1, SX.splr[0], ok && spl_ok, "LO", 167.5f);
  spoiler_ind(244.7f, 127.6f, -1, SX.splr[1], ok && spl_ok, "LI", 230);
  spoiler_ind(515.3f, 127.6f, 1, SX.splr[2], ok && spl_ok, "RI", 531.5f);
  spoiler_ind(583.4f, 127.6f, 1, SX.splr[3], ok && spl_ok, "RO", 591);
  TC(380, 112.5f, "RUD", 26, WHT, g::CENTER);
  const float ev = (float)clamp(D.elev, -1, 1) * (D.elev >= 0 ? 46.f : 30.f);
  for (int sd = -1; sd <= 1; sd += 2) {
    const float x = 380 + sd * 38.7f, y = 83.2f;
    g::arc_line(x, y, 59.5f, sd < 0 ? 131 : -33, 82, WHT, 2.6f);
    rtick(x, y, sd < 0 ? 131 : 49, 59.5f, 67.5f); rtick(x, y, sd < 0 ? 213 : -33, 59.5f, 67.5f);
    if (ok) ptr(x, y, sd < 0 ? 180 - ev : ev, 10, 57.5f, 7, PURE_W);
    hub(x, y, 11.5f);
    TC(380 + sd * 117, 57.5f, sd < 0 ? "L" : "R", 26, WHT, g::CENTER); TC(380 + sd * 117, 30, "ELEV", 26, WHT, g::CENTER);
  }
  // rudder: pointer down, arc below with index marks
  g::arc_line(380, 83.2f, 62, 224, 92, WHT, 2.6f);
  for (int k = 0; k <= 6; k++) rtick(380, 83.2f, 224 + k * 92.f / 6, k % 3 == 0 ? 53.f : 56.f, 62);
  rtick(380, 83.2f, 224, 62, 70); rtick(380, 83.2f, 316, 62, 70);
  if (ok) ptr(380, 83.2f, -90 + (float)clamp(D.rud, -1, 1) * 44, 13, 60, 8, PURE_W);
  hub(380, 83.2f, 15);
  g::restore();
}
// flap position dial (right MFD / composite): marks 0 5 10 15 35, bar pointer
static float flap_ang(double deg) {
  static const float D0[5] = {0, 5, 10, 15, 35}, A0[5] = {90, 60, 30, 0, -120};
  if (deg <= 0) return A0[0];
  for (int i = 1; i < 5; i++) if (deg <= D0[i]) return A0[i - 1] + (float)(deg - D0[i - 1]) / (D0[i] - D0[i - 1]) * (A0[i] - A0[i - 1]);
  return A0[4];
}
static void flap_dial() {
  const float fx = 113, fy = 178.5f, fr = 79;
  g::arc_line(fx, fy, fr, -120, 210, WHT, 2.6f);
  static const int FLP[5] = {0, 5, 10, 15, 35};
  for (int i = 0; i < 5; i++) {
    const float a = flap_ang(FLP[i]);
    if (i < 4) rtick(fx, fy, a, fr - 8, fr);
    else {
      const float ra = rad(a), ux = std::cos(ra), uy = std::sin(ra), cx = fx + ux * (fr - 9), cy = fy + uy * (fr - 9);
      g::line(cx - uy * 18, cy + ux * 18, cx + uy * 18, cy - ux * 18, WHT, 4.5f);
    }
    // "0" sits under its mark like "5", so the flaps-up pointer covers it
    const float la = rad(i == 4 ? a + 4 : a), lr = i == 4 ? fr - 28 : i == 3 ? fr - 26 : fr - 23;
    TF(fx + std::cos(la) * lr, fy + std::sin(la) * lr - 8, 24, WHT, g::CENTER, "%d", FLP[i]);
  }
  if (sys_data_ok() && !cb_off(CB_FLAPS_IND_L, CB_FLAPS_IND_R)) {
    const float a = rad(flap_ang(D.flaps_deg)), ux = std::cos(a), uy = std::sin(a), w = 5.5f, wc = 8, r0 = 12, r1 = fr - 2, rc = fr - 6;
    float p[8] = {fx + ux * r0 - uy * w, fy + uy * r0 + ux * w, fx + ux * r1 - uy * w, fy + uy * r1 + ux * w,
                  fx + ux * r1 + uy * w, fy + uy * r1 - ux * w, fx + ux * r0 + uy * w, fy + uy * r0 - ux * w};
    g::poly(p, 4, PURE_W);
    float c[8] = {fx + ux * rc - uy * wc, fy + uy * rc + ux * wc, fx + ux * (fr + 1) - uy * wc, fy + uy * (fr + 1) + ux * wc,
                  fx + ux * (fr + 1) + uy * wc, fy + uy * (fr + 1) - ux * wc, fx + ux * rc + uy * wc, fy + uy * rc - ux * wc};
    g::poly(c, 4, PURE_W);
  }
  hub(fx, fy, 13.5f);
  TC(35, 205, "FLAP", 31, WHT); TC(57, 180, "DEG", 20.5f, UBL, g::CENTER);
}
// vertical "[" scale with ticks to the right and a flag pointer on its left (kind 0 pentagon, 1 pennant)
static void vscale(float x, double frac, bool valid, int kind) {
  const float y0 = 24, h = 125.5f;
  g::line(x, y0, x, y0 + h, WHT, 2.5f);
  for (int k = 0; k <= 4; k++) g::line(x, y0 + h * k / 4, x + (k % 4 ? 10.f : 12.f), y0 + h * k / 4, WHT, 2.3f);
  if (!valid) return;   // pointer removed: plain white line
  const float py = y0 + (float)clamp(frac, 0, 1.03) * h;
  if (kind == 0) { float p[10] = {x - 1, py, x - 9, py + 6.5f, x - 25, py + 6.5f, x - 25, py - 6.5f, x - 9, py - 6.5f}; g::poly(p, 5, PURE_W); }
  else { float p[6] = {x - 1, py, x - 23, py, x - 23, py + 11}; g::poly(p, 3, PURE_W); }
}
static void hyd_press_vals(double out[5]) {
  out[0] = S.hy.park_acc > 0 ? S.hy.park_acc : D.brake_psi; out[1] = SX.p_stby; out[2] = S.hy.p[0]; out[3] = S.hy.p[1]; out[4] = S.hy.p[2];
}
// No. 1 and No. 3 quantity through I/O processor 1, No. 2 through 2; on the battery essential services only No. 1 and No. 3
static bool hyd_qty_ok(int i) { return iop_lost(i == 1 ? 1 : 0) <= 1.2 && (i != 1 || S.el.v_r_main > 18) && !cb_off(i ? CB_HYD_IND2 : CB_HYD_IND1); }
// indication breakers: No. 1, No. 2 + 3, standby (PK BRK: accumulator, with No. 1)
static bool hyd_prs_ok(int i) { return !cb_off(i == 1 ? CB_STBY_HYD_IND : i >= 3 ? CB_HYD_IND2 : CB_HYD_IND1); }
static void hyd_analog() {
  const bool ok = sys_data_ok();
  g::line(217, 203, 217, 226, WHT, 2.3f); g::line(217, 226, 284, 226, WHT, 2.3f);
  g::line(437, 226, 505, 226, WHT, 2.3f); g::line(505, 226, 505, 203, WHT, 2.3f);
  TC(357, 226, "HYD PRESS", 26, WHT, g::CENTER);
  TC(344, 201, "PSI", 20.5f, UBL, g::RIGHT); TC(350.5f, 199.5f, "X", 15, UBL, g::CENTER); TC(357, 201, "1000", 20.5f, UBL);
  double p[5]; hyd_press_vals(p);
  static const float PX[5] = {241, 299, 357.5f, 416, 474};
  TC(213, 188, "PK", 20, WHT); TC(213, 166, "BRK", 20, WHT);
  TC(298.5f, 167, "STBY", 24, WHT, g::CENTER);
  for (int i = 0; i < 5; i++) {
    if (i >= 2) { const char n[2] = {(char)('1' + i - 2), 0}; TC(PX[i] + 1, 169, n, 29, WHT, g::CENTER); }
    vscale(PX[i], p[i] / 4000.0, ok && hyd_prs_ok(i), 0);
  }
  TC(491, 145, "4", 20.5f, WHT); TC(491, 86, "2", 20.5f, WHT); TC(491, 24, "0", 20.5f, WHT);
  g::line(535, 203, 535, 226, WHT, 2.3f); g::line(535, 226, 568, 226, WHT, 2.3f);
  g::line(687, 226, 714, 226, WHT, 2.3f); g::line(714, 226, 714, 203, WHT, 2.3f);
  TC(625.5f, 226, "HYD QTY", 26, WHT, g::CENTER);
  TC(614, 201, "%", 20.5f, UBL, g::RIGHT); TC(620.5f, 199.5f, "X", 15, UBL, g::CENTER); TC(627, 201, "100", 20.5f, UBL);
  static const float QX[3] = {560.5f, 619.5f, 678.5f};
  for (int i = 0; i < 3; i++) {
    const char n[2] = {(char)('1' + i), 0}; TC(QX[i] - 3, 169, n, 29, WHT, g::CENTER);
    vscale(QX[i], S.hy.qty[i], ok && hyd_qty_ok(i), 1);
  }
  TC(695, 143.5f, "1", 20.5f, WHT); TC(695, 24, "0", 20.5f, WHT);
}
// composite format: digital hydraulic table under the FLAP dial + PFCS group
static void hyd_digital() {
  const bool ok = sys_data_ok();
  g::line(27, 97, 733, 97, WHT, 2.3f); g::line(27, 44, 733, 44, WHT, 2.3f); g::line(482, 97, 482, 6, WHT, 2.3f);
  TC(259, 82, "HYD PRESS PSI", 22, WHT, g::CENTER); TC(617, 82, "HYD QTY %", 22, WHT, g::CENTER);
  static const char *HN[8] = {"PK BRK", "STBY", "1", "2", "3", "1", "2", "3"};
  static const float HX[8] = {63, 154, 248, 345, 440, 524, 617, 707}, VX[8] = {88, 183, 282, 378, 472, 548, 635, 723};
  static const float DV[6] = {106, 200, 294, 391, 571, 660};
  for (float x : DV) g::line(x, 63, x, 17, WHT, 2);
  double p[5]; hyd_press_vals(p);
  for (int i = 0; i < 8; i++) {
    TC(HX[i], 59, HN[i], 18, WHT, g::CENTER);
    char b[8];
    if (!ok || (i >= 5 ? !hyd_qty_ok(i - 5) : !hyd_prs_ok(i))) std::snprintf(b, sizeof b, "---");
    else if (i < 5) std::snprintf(b, sizeof b, "%.0f", std::round(clamp(p[i], 0, 9990) / 50) * 50);
    else std::snprintf(b, sizeof b, "%.0f", std::round(clamp(S.hy.qty[i - 5], 0, 1.2) * 100));
    TC(VX[i], 25, b, 25, WHT, g::RIGHT);
  }
}

void sys_bottom(int s, bool combined, bool nav) {
  if (nav) g::line(NL, ZY, 718, ZY, WHT, 2.6f); else g::line(45, ZY, 715, ZY, Col{0.30f, 0.33f, 0.32f, 1}, 2.0f);
  if (combined) { flap_dial(); pfcs(101, 83, false); hyd_digital(); return; }
  if (s == 0) pfcs(0, 0, true); else { flap_dial(); hyd_analog(); }
}

// ================================================================== MFD frame
// Composite bottom zone: at once when the other MFD is selected to PFD / ENG, after 1 s when it is not valid (unpowered);
// back to the normal split 15 s after the other MFD is valid again.
static bool composite(int s) {
  static bool comp[2] = {false, false}, manual[2] = {false, false}; static double t_bad[2] = {-1, -1}, t_good[2] = {-1, -1};
  const int o = 1 - s; const double t = now();
  const bool valid = U[o ? U_MFD2 : U_MFD1].pwr;
  const int f = mfd_shown(o);
  const bool sel = f == 1 || f == 3;
  if (!valid) {
    t_good[s] = -1; if (t_bad[s] < 0) t_bad[s] = t;
    if (t - t_bad[s] >= 1.0) { comp[s] = true; manual[s] = false; }
  } else if (!sel) { t_bad[s] = t_good[s] = -1; comp[s] = true; manual[s] = true; }
  else {
    t_bad[s] = -1;
    if (comp[s] && manual[s]) comp[s] = false;
    if (comp[s]) { if (t_good[s] < 0) t_good[s] = t; if (t - t_good[s] >= 15.0) comp[s] = false; }
  }
  return comp[s];
}
// a system page on the ED while a page key is held with no MFD in SYS (afcs.cpp escp_sys); the page takes the top zone as on an
// MFD, the ED's lower part stays dark
void ed_sys_page(int pg) {
  switch (pg) { case 0: sys_elec(); break; case 1: eng_page(); break; case 2: sys_fuel(); break; default: sys_doors(); break; }
}
void mfd(int s) {
  const int fmt = (int)clamp(S.di.mfd_fmt[s], 0, 3);
  if (fmt == 3) {
    switch (L.sys_page[s]) {
      case 0: sys_elec(); break;
      case 1: eng_page(); break;
      case 2: sys_fuel(); break;
      default: sys_doors(); break;
    }
  } else { const SideAhrs own_ahrs(att_of(s)); nav_page(s); }
  const bool comp = composite(s);
  sys_bottom(s, comp, fmt != 3);
  static int l_page[2] = {-1, -1}, l_rng[2], l_comp[2], l_ok, l_brg[2], l_brgv[2], l_ovl[2];
  if (l_page[0] < 0) {
    l_page[0] = lv("DH8D_MFD1_PAGE"); l_page[1] = lv("DH8D_MFD2_PAGE"); l_rng[0] = lv("DH8D_MFD1_RNG"); l_rng[1] = lv("DH8D_MFD2_RNG");
    l_comp[0] = lv("DH8D_MFD1_COMP"); l_comp[1] = lv("DH8D_MFD2_COMP"); l_ok = lv("DH8D_MFD_DATA_OK");
    l_brg[0] = lv("DH8D_MFD1_BRG"); l_brg[1] = lv("DH8D_MFD2_BRG"); l_brgv[0] = lv("DH8D_MFD1_BRGV"); l_brgv[1] = lv("DH8D_MFD2_BRGV");
    l_ovl[0] = lv("DH8D_MFD1_OVL"); l_ovl[1] = lv("DH8D_MFD2_OVL");
  }
  lvs(l_page[s], fmt == 3 ? 10 + (int)clamp(L.sys_page[s], 0, 3) : S.di.arc[s] ? 0 : 1);
  lvs(l_rng[s], fmt == 3 ? 0 : S.di.terr_auto[s] ? 10 : RNG[(int)clamp(S.di.range[s], 0, 5)]);
  lvs(l_brg[s], S.di.brg[s][0] + 10 * S.di.brg[s][1]); lvs(l_brgv[s], fmt != 3 && S.di.arc[s] ? nd_ptr_bits[s & 1] : 0);
  lvs(l_ovl[s], S.di.terr[s] ? 2 : S.di.wx[s] ? 1 : 0);
  lvs(l_comp[s], comp); lvs(l_ok, sys_data_ok());
  // L:DH8D_IND_OFF: indications of the system pages without supply (tests): 1 flaps, 2 spoilers, 4 / 8 / 16 hydraulic No. 1 / 2 + 3 / standby,
  // 32 / 64 ESS, 128 / 256 MAIN, 512 / 1024 SEC volts, 2048.. AC volts left A B C, right A B C
  static int l_io = -1; if (l_io < 0) l_io = lv("DH8D_IND_OFF");
  static const int IO1[9] = {CB_HYD_IND1, CB_HYD_IND2, CB_STBY_HYD_IND, CB_PWR_MON_L, CB_PWR_MON_R, CB_VOLT_LM, CB_VOLT_RM, CB_VOLT_LS, CB_VOLT_RS};
  static const int IO2[6] = {CB_ACVM_LA, CB_ACVM_LB, CB_ACVM_LC, CB_ACVM_RA, CB_ACVM_RB, CB_ACVM_RC};
  int io = (cb_off(CB_FLAPS_IND_L, CB_FLAPS_IND_R) ? 1 : 0) | (cb_off(CB_SPLR_IND) ? 2 : 0);
  for (int i = 0; i < 9; i++) io |= cb_off(IO1[i]) ? 4 << i : 0;
  for (int i = 0; i < 6; i++) io |= cb_off(IO2[i]) ? 2048 << i : 0;
  lvs(l_io, io);
}

}  // namespace gfx
}  // namespace dh8d

extern "C" __attribute__((export_name("dh8d_mfd_fuel_probe"))) const char *dh8d_mfd_fuel_probe() { return dh8d::gfx::g_fuel_probe; }
extern "C" __attribute__((export_name("dh8d_mfd_eng_probe"))) const char *dh8d_mfd_eng_probe() { return dh8d::gfx::g_eng_probe; }
