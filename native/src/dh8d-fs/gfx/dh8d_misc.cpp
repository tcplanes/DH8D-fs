// dh8d-fs small displays
#include <cstring>
#include <initializer_list>
#include <cstdarg>
#include "dh8d_disp.h"
#include "../dh8d_radio.h"
#include "../nav.h"
#include <MSFS/Render/nanovg.h>

namespace dh8d {
namespace gfx {
using namespace dh8;

// ================================================================== ESID (480 x 480)
static float lc_glyph(float x, float y, char ch, float sz, Col c) {
  NVGcontext *vg = g::vg();
  const float k = sz, lw = 0.10f * sz, xh = 0.50f * k - lw / 2, cp = 0.70f * k - lw / 2, s0 = lw / 2;
  nvgSave(vg); nvgTranslate(vg, x, y);
  nvgBeginPath(vg); nvgLineCap(vg, NVG_ROUND); nvgLineJoin(vg, NVG_ROUND);
  float adv = 0.50f * k;
  if (ch == 'h' || ch == 'n') {
    const float r = 0.40f * k;   // right stem x
    nvgMoveTo(vg, s0, 0); nvgLineTo(vg, s0, ch == 'h' ? cp : xh);
    nvgMoveTo(vg, s0, xh - 0.13f * k);
    nvgBezierTo(vg, s0 + 0.06f * k, xh + 0.01f * k, r, xh + 0.02f * k, r, xh - 0.16f * k);
    nvgLineTo(vg, r, 0);
    adv = 0.52f * k;
  } else if (ch == 'a') {
    const float r = 0.36f * k;
    nvgMoveTo(vg, 0.05f * k, xh - 0.06f * k);
    nvgBezierTo(vg, 0.12f * k, xh + 0.03f * k, r, xh + 0.02f * k, r, xh - 0.14f * k);
    nvgLineTo(vg, r, 0);
    nvgMoveTo(vg, r, 0.24f * k);
    nvgBezierTo(vg, 0.12f * k, 0.30f * k, s0, 0.20f * k, s0, 0.12f * k);
    nvgBezierTo(vg, s0, 0.02f * k, 0.18f * k, -0.03f * k, r, 0.08f * k);
    adv = 0.48f * k;
  }
  nvgStrokeWidth(vg, lw); nvgStrokeColor(vg, nvgRGBAf(c.r, c.g, c.b, c.a)); nvgStroke(vg);
  nvgRestore(vg);
  return adv * TX_SQ;
}
// U+E001 = the footless 1 of the altitude window (mkfont.py g_one_alt)
static const char *plain1(const char *s) {
  static char b[96]; size_t n = 0;
  for (; *s && n + 4 < sizeof b; s++) { if (*s == '1') { b[n++] = '\xee'; b[n++] = '\x80'; b[n++] = '\x81'; } else b[n++] = *s; }
  b[n] = 0; return b;
}
static void EF(float x, float y, float sz, Col c, int al, const char *fmt, ...) __attribute__((format(printf, 6, 7)));
static void EF(float x, float y, float sz, Col c, int al, const char *fmt, ...) {
  char b[32]; va_list ap; va_start(ap, fmt); std::vsnprintf(b, sizeof b, fmt, ap); va_end(ap); TF(x, y, sz, c, al, "%s", plain1(b));
}
static void lc_text(float x, float y, const char *s, float sz, Col c) {   // left aligned, mixed case
  for (const char *q = s; *q; q++) {
    if (*q == 'h' || *q == 'a' || *q == 'n') x += lc_glyph(x, y, *q, sz, c);
    else { const char b[2] = {*q, 0}; T(x, y, b, sz, c); x += tw(b, sz); }
  }
}
static void esid_sphere(float cx, float ci, float x0, float y0, float w, float h, float ppd, double pitch, double bank) {
  g::save();
  g::clip(x0, y0, w, h);
  g::translate(cx, ci);
  g::rotate((float)-bank);
  g::translate(0, (float)-pitch * ppd);
  const float big = (w + h) * 3;
  g::rect(-big, 0, 2 * big, big, SKY_E);
  g::rect(-big, -big, 2 * big, big, GND_E);
  g::line(-big, 0, big, 0, WHT, 2.5f);
  g::restore(); g::save();
  g::clip(x0, y0, w, ci + 124 - y0);
  g::translate(cx, ci); g::rotate((float)-bank); g::translate(0, (float)-pitch * ppd);
  static const int LAD[] = {-90, -60, -40, -30, -25, -20, -15, -10, -5, 5, 10, 15, 20, 25, 30, 40, 60, 90};   // 5 deg steps to 30, then 40, 60, 90
  for (int p : LAD) {
    if (std::fabs(p - (float)pitch) > h / ppd + 4) continue;
    const float y = p * ppd, hl = p % 10 == 0 ? 45.0f : 20.0f;
    g::line(-hl, y, hl, y, WHT, 3);
    if (p % 10 == 0) { EF(-hl - 2, y - 12, 34, WHT, g::RIGHT, "%d", std::abs(p)); EF(hl + 2, y - 12, 34, WHT, g::LEFT, "%d", std::abs(p)); }
  }
  g::restore();
  g::unclip();
}
void esid() {
  const float cx = 239.5f, cy = 242.5f, hw = 163.5f, hh = 173.5f;   // attitude window (y up)
  const float ci = 228;                                              // aircraft symbol / tape indices (y up)
  // alignment (L.isi_end, dh8d_screens.cpp): ALIGNING and the aircraft symbol alone.
  // Failures (tests, failure list): L:DH8D_FAIL_ISI_ATT / _IAS / _ALT / _SSEC. CAGE (L:DH8D_ISIS_CAGE) held 2 s: pitch and roll to zero.
  static int lf[5] = {-1}; static double cage_t = 0, cage_l = 0;
  if (lf[0] < 0) { static const char *N[5] = {"DH8D_FAIL_ISI_ATT", "DH8D_FAIL_ISI_IAS", "DH8D_FAIL_ISI_ALT", "DH8D_FAIL_ISI_SSEC", "DH8D_ISIS_CAGE"}; for (int i = 0; i < 5; i++) lf[i] = lv(N[i]); }
  const bool al_done = scr::now() >= L.isi_end;
  const bool f_att = lvg(lf[0]) > 0.5, f_ias = lvg(lf[1]) > 0.5, f_alt = lvg(lf[2]) > 0.5;
  { const double t = scr::now(); if (lvg(lf[4]) < 0.5 || t < cage_l) cage_t = t; cage_l = t; }
  const bool caged = scr::now() - cage_t > 2;
  const double i_pitch = caged ? 0 : D.pitch, i_bank = caged ? 0 : D.bank, i_slip = caged ? 0 : D.slip;
  if (!al_done) {
    T(cx, cy - 90, "ALIGNING", 30, YEL, g::CENTER);
  } else if (f_att) { black_box(cx + 50, cy + 110, 70, 38, RED, 2.5f); T(cx + 85, cy + 119, "ATT", 30, RED, g::CENTER); }
  else {
    esid_sphere(cx, ci, cx - hw, cy - hh, 2 * hw, 2 * hh, 7.75f, i_pitch, i_bank);
    if (caged) { black_box(cx + 40, cy + 110, 90, 38, RED, 2.5f); T(cx + 85, cy + 119, "CAGE", 30, RED, g::CENTER); }
  }
  if (al_done && !f_att) {
    g::save(); g::translate(cx, ci);
    // roll scale: marks from radius 160 outwards, 17 long at 30 / 60 deg, 11 at 10 / 20; at 0 and 45 deg triangles, the bank pointer
    // and the slip bar below it: black with a white outline like the aircraft symbol.
    const float R = 160;
    auto tri = [](float yt, float yb, float hw) { float p[6] = {0, yt, -hw, yb, hw, yb}; g::poly(p, 3, BLK); g::polyline(p, 3, PURE_W, 2.5f, true); };
    for (int b : {-60, -45, -30, -20, -10, 0, 10, 20, 30, 45, 60}) {
      g::save(); g::rotate((float)b);
      if (b == 0) tri(R, R + 17, 10); else if (std::abs(b) == 45) tri(R, R + 13, 8);
      else g::line(0, R, 0, R + (std::abs(b) % 30 == 0 ? 17.f : 11.f), PURE_W, 3);
      g::restore();
    }
    g::rotate((float)-i_bank);
    tri(R - 1, R - 18, 10);
    const float sl = (float)clamp(i_slip, -1, 1) * 20;
    g::rect(sl - 12, R - 31, 24, 7, BLK); box(sl - 12, R - 31, 24, 7, PURE_W, 2.2f);
    g::restore();
  }
  if (!f_att) {   // aircraft symbol: black-filled bars with a white outline
    for (int sd = -1; sd <= 1; sd += 2) {
      float p[12] = {cx + sd * 36, ci + 5, cx + sd * 98, ci + 5, cx + sd * 98, ci - 5, cx + sd * 48, ci - 5, cx + sd * 48, ci - 18, cx + sd * 36, ci - 18};
      g::poly(p, 6, BLK); g::polyline(p, 6, PURE_W, 2.5f, true);
    }
    g::rect(cx - 6, ci - 6, 12, 12, BLK); box(cx - 6, ci - 6, 12, 12, PURE_W, 2.5f);
  }
  if (!al_done) return;
  // speed scale (left) + altitude scale (right), on the black background either side of the window
  const float ppk = 3.9f, ppf = 0.312f;
  const double vs = clamp(D.iasn[2], 40.0, 520.0), alt = clamp(D.alt[2], -2000, 50000);   // ends of the tapes
  g::save(); g::clip(0, cy - hh, 480, 2 * hh);
  if (!f_ias) for (int k = (int)(vs / 5) * 5 - 60; k <= vs + 60; k += 5) {   // every 5 kt up to 250, then every 10 kt
    if (k < 40 || k > 520 || (k > 250 && k % 10)) continue;
    const float y = ci + (float)(k - vs) * ppk;
    g::line(k % 10 == 0 && k % 20 != 0 ? 62.0f : 72.0f, y, cx - hw, y, PURE_W, 2.5f);
    if (k % 20 == 0) EF(67, y - 12.5f, 35, PURE_W, g::RIGHT, "%d", k);
  }
  // The standby unit has only its own air data: VMO by its altitude, no flap or gear limit
  { static int l_v = -2; if (l_v == -2) l_v = lv("DH8D_ESID_VMO");
    const double vmo = vmo_kias(D.alt[2]); lvs(l_v, vmo);
    const float vy = ci + (float)(vmo - vs) * ppk, top = cy + hh, bx = cx - hw - 9;
    if (vy < top && !f_ias) { g::rect(bx, vy, 8, top - vy, RED); for (float yy = vy + 9; yy < top; yy += 18) g::rect(bx, yy, 8, 9, BLK); } }
  if (!f_alt) for (int k = (int)(alt / 100) * 100 - 700; k <= alt + 700; k += 100) {
    if (k < -2000 || k > 50000) continue;
    const float y = ci + (float)(k - alt) * ppf;
    g::line(cx + hw, y, 419, y, PURE_W, 2.5f);
    if (k % 500 == 0) { const bool w3 = std::abs(k) >= 10000; EF(473, y - (w3 ? 10 : 12.5f), w3 ? 28.0f : 35.0f, PURE_W, g::RIGHT, "%d", k / 100); }
  }
  g::unclip(); g::restore();
  auto flag = [](float x, float y, const char *t) { const float w = tw(t, 30) + 12; black_box(x - w / 2, y - 19, w, 38, RED, 2.5f); T(x, y - 10, t, 30, RED, g::CENTER); };
  if (f_ias) flag(40, ci, "IAS");
  else {
    // outline over the window's left edge, as tall as the altitude box, and a white pointer from inside it to the speed ticks
    black_box(88, ci - 35, 23, 65, PURE_W, 2.5f);
    float pt[6] = {68, ci - 2.5f, 108, ci + 8.5f, 108, ci - 13.5f}; g::poly(pt, 3, PURE_W);
    mark("ISI IAS", (float)vs, ci, PURE_W);
  }
  if (lvg(lf[3]) > 0.5) flag(44, 452, "SSEC");
  // altitude box + drum window
  if (f_alt) flag(440, ci, "ALT");
  else {
  const float dwx = 428, dtop = ci + 30 + 13;
  g::rect(348, ci - 35, 127, 65, BLK); g::rect(dwx, ci + 30, 475 - dwx, dtop - (ci + 30), BLK);
  { float o[10] = {dwx, ci + 30, 348, ci + 30, 348, ci - 35, 475, ci - 35, 475, ci + 30}; g::polyline(o, 5, PURE_W, 2.5f, false); }
  { const int a = (int)std::lround(alt / 20) * 20, hi = std::abs(a / 100), lo = std::abs(a % 100);   // last two digits in 20 ft steps
    { const float k = 24.5f / tw("0", 50);
      g::save(); g::translate(430, ci - 11); g::scale(k, 1); EF(0, 0, 50, PURE_W, g::RIGHT, "%d", hi); g::restore();
      if (a < 0) { g::save(); g::translate(381, ci - 11); g::scale(k, 1); T(0, 0, "N", 50, PURE_W, g::RIGHT); g::restore(); }   // below sea level
      else if (a < 10000) {
        g::save(); g::clip(355, ci - 22, 27, 44);
        for (int q = -2; q < 4; q++) g::line(348 + q * 13, ci - 22, 348 + q * 13 + 30, ci + 22, PURE_W, 4);
        g::unclip(); g::restore();
      } }
    g::save(); g::clip(dwx + 1, ci - 34, 475 - dwx - 2, dtop - (ci - 34));
    EF(472, ci - 23, 33, PURE_W, g::RIGHT, "%02d", lo);
    EF(472, ci - 23 + 46, 33, PURE_W, g::RIGHT, "%02d", std::abs((a + 20) % 100));   // drum pitch 46 units
    EF(472, ci - 23 - 46, 33, PURE_W, g::RIGHT, "%02d", std::abs((a - 20) % 100));   // below: hidden by the box foot
    g::unclip(); g::restore(); }
  }
  // baro: numbers right-aligned at x 328, unit after them
  auto baro = [](float y, const char *num, const char *unit) {
    g::save(); g::translate(328, y); g::scale(1.2f, 1); T(0, 0, plain1(num), 37, CYN, g::RIGHT); g::restore();
    g::save(); g::translate(335, y); g::scale(1.18f, 1); lc_text(0, 0, unit, 37, WHT); g::restore();
  };
  char b[16];
  std::snprintf(b, sizeof b, "%.0f", D.baro_mb[2]); baro(433, b, "hPa");
  std::snprintf(b, sizeof b, "%.2f", D.baro_mb[2] * 0.02953); baro(26, b, "In");
}

// localizer channel: 108.10 .. 111.95 with an odd 100 kHz digit, counted in kHz.
bool ils_freq(double hz) { const long k = std::lround(hz / 1e3); return k >= 108000 && k < 112000 && ((k / 100) & 1); }
// the ARCDU pages are in dh8d_arcdu.cpp

// ================================================================== clocks (480 x 316)
// own 7-segment LCD digits (hexagonal bars, slight slant), digit box w = 0.5 h, x = left, y = bottom
static float g_seg_t = 0.11f;   // bar thickness / height
static void seg7(float x, float y, float h, char ch, Col c) {
  static const unsigned char M[10] = {0x3F, 0x06, 0x5B, 0x4F, 0x66, 0x6D, 0x7D, 0x07, 0x7F, 0x6F};
  int m = 0;
  if (ch >= '0' && ch <= '9') m = M[ch - '0']; else if (ch == '-') m = 0x40; else return;
  const float w = h * 0.50f, t = h * g_seg_t, gp = h * 0.025f, k = 0.08f;   // width, bar thickness, end gap, slant
  auto bar = [&](float x0, float y0, float x1, float y1) {   // horizontal (y0 == y1) or vertical bar, ends pointed
    const bool hz = y0 == y1; const float e = t / 2;
    float p[12];
    if (t > h * 0.15f) {   // bold: square-ended blocks (glareshield clock style), inner ends trimmed by the gap
      float q[8];
      if (hz) { const float a0 = x0 - e + gp * 2, a1 = x1 + e - gp * 2; const float r[8] = {a0, y0 - e, a1, y0 - e, a1, y0 + e, a0, y0 + e}; std::memcpy(q, r, sizeof q); }
      else { const float b0 = y0 - gp, b1 = y1 + gp; const float r[8] = {x0 - e, b0, x0 + e, b0, x0 + e, b1, x0 - e, b1}; std::memcpy(q, r, sizeof q); }
      for (int i = 0; i < 4; i++) q[2 * i] += (q[2 * i + 1] - y) * k + x;
      g::poly(q, 4, c); return;
    }
    if (hz) { x0 += gp; x1 -= gp; const float q[12] = {x0, y0, x0 + e, y0 + e, x1 - e, y0 + e, x1, y0, x1 - e, y0 - e, x0 + e, y0 - e}; std::memcpy(p, q, sizeof p); }
    else { y0 -= gp; y1 += gp; const float q[12] = {x0, y0, x0 + e, y0 - e, x0 + e, y1 + e, x0, y1, x0 - e, y1 + e, x0 - e, y0 - e}; std::memcpy(p, q, sizeof p); }
    for (int i = 0; i < 6; i++) p[2 * i] += (p[2 * i + 1] - y) * k + x;   // slant + place
    g::poly(p, 6, c);
  };
  const float yt = y + h - t / 2, ym = y + h / 2, yb = y + t / 2, xl = t / 2, xr = w - t / 2;
  if (m & 0x01) bar(xl, yt, xr, yt);      // a
  if (m & 0x02) bar(xr, yt, xr, ym);      // b
  if (m & 0x04) bar(xr, ym, xr, yb);      // c
  if (m & 0x08) bar(xl, yb, xr, yb);      // d
  if (m & 0x10) bar(xl, ym, xl, yb);      // e
  if (m & 0x20) bar(xl, yt, xl, ym);      // f
  if (m & 0x40) bar(xl, ym, xr, ym);      // g
}
static float seg7_w(const char *t, float h) { float w = 0; for (; *t; t++) w += (*t == ':' || *t == '.') ? h * 0.20f : *t == ' ' ? h * 0.3f : h * 0.62f; return w; }
static void seg7_text(float x, float y, const char *t, float h, Col c, int al = g::LEFT) {
  const float W = seg7_w(t, h);
  if (al == g::RIGHT) x -= W; else if (al == g::CENTER) x -= W / 2;
  for (; *t; t++) {
    if (*t == ':') { g::rect(x + h * 0.04f, y + h * 0.22f, h * 0.11f, h * 0.11f, c); g::rect(x + h * 0.08f, y + h * 0.62f, h * 0.11f, h * 0.11f, c); x += h * 0.20f; continue; }
    if (*t == '.') { g::rect(x + h * 0.04f, y, h * 0.1f, h * 0.1f, c); x += h * 0.20f; continue; }
    if (*t == ' ') { x += h * 0.3f; continue; }
    seg7(x + h * 0.04f, y, h, *t, c); x += h * 0.62f;
  }
}
static const Col LCD_BG = {0.106f, 0.125f, 0.247f, 1}, LCD_FG = {0.80f, 0.78f, 0.84f, 1};

static const Col CLK_BG = {0.030f, 0.030f, 0.055f, 1}, CLK_FG = {0.90f, 0.87f, 0.94f, 1};
static const float CK_W = 480, CK_H = 316, CK_K = 480.0f / 35.2f;
static void ck_box(float x0, float y0, float x1, float y1, Col c) { g::rect(x0 * CK_K, CK_H - y1 * CK_K, (x1 - x0) * CK_K, (y1 - y0) * CK_K, c); }
// one digit in the box x .. x + w, y .. y + h (mm); st = stroke; square corners, a fine joint where two uprights meet
static void ck_digit(float x, float y, float w, float h, float st, char ch) {
  static const unsigned char M[10] = {0x3F, 0x06, 0x5B, 0x4F, 0x66, 0x6D, 0x7D, 0x07, 0x7F, 0x6F};
  const int m = ch >= '0' && ch <= '9' ? M[ch - '0'] : ch == '-' ? 0x40 : 0;
  const float j = m & 0x40 ? 0.0f : 0.05f, ym = y + h / 2, x1 = x + w, y1 = y + h;
  if (m & 0x01) ck_box(x, y, x1, y + st, CLK_FG);                  // a
  if (m & 0x08) ck_box(x, y1 - st, x1, y1, CLK_FG);                // d
  if (m & 0x40) ck_box(x, ym - st / 2, x1, ym + st / 2, CLK_FG);   // g
  if (m & 0x02) ck_box(x1 - st, y, x1, ym - j, CLK_FG);            // b
  if (m & 0x04) ck_box(x1 - st, ym + j, x1, y1, CLK_FG);           // c
  if (m & 0x10) ck_box(x, ym + j, x + st, y1, CLK_FG);             // e
  if (m & 0x20) ck_box(x, y, x + st, ym - j, CLK_FG);              // f
}
static void ck_row(const char *t, const float *left, float w, float y, float h, float st) { for (int i = 0; t[i]; i++) ck_digit(left[i], y, w, h, st, t[i]); }
static void ck_dot(float x, float y, float d) { ck_box(x - d / 2, y - d / 2, x + d / 2, y + d / 2, CLK_FG); }
// words of the display: plain block capitals in the box x0 .. x1, y0 .. y1 (mm), strokes 0.235 of the height, drawn once as lines
static void ck_word(float x0, float x1, float y0, float y1, const char *t) {
  struct Gl { char c; float w; int n; float p[26]; };            // width / height, points (x, y down, 0 .. 1 between the stroke middles); x < -8 = pen up
  static const Gl GL[] = {{'I', 0.21f, 2, {0, 0, 0, 1}}, {'N', 0.80f, 4, {0, 1, 0, 0, 1, 1, 1, 0}}, {'T', 0.72f, 5, {0, 0, 1, 0, -9, 0, .5f, 0, .5f, 1}},
    {'C', 0.80f, 13, {1, 0.14f, 0.83f, 0.04f, 0.60f, 0, 0.33f, 0.03f, 0.15f, 0.12f, 0.04f, 0.28f, 0, 0.50f, 0.04f, 0.72f, 0.15f, 0.88f, 0.33f, 0.97f, 0.60f, 1, 0.83f, 0.96f, 1, 0.86f}},
    {'H', 0.80f, 8, {0, 0, 0, 1, -9, 0, 1, 0, 1, 1, -9, 0, 0, .5f, 1, .5f}},
    {'R', 0.76f, 11, {0, 1, 0, 0, .66f, 0, .92f, .10f, 1, .27f, .92f, .44f, .66f, .54f, 0, .54f, -9, 0, .55f, .54f, 1, 1}},
    {'L', 0.62f, 3, {0, 0, 0, 1, 1, 1}}, {'E', 0.66f, 7, {1, 0, 0, 0, 0, 1, 1, 1, -9, 0, 0, .5f, .9f, .5f}},
    {'G', 0.80f, 13, {1, .14f, .80f, .03f, .50f, 0, .18f, .10f, .03f, .30f, 0, .50f, .03f, .70f, .18f, .90f, .50f, 1, .80f, .97f, 1, .88f, 1, .55f, .60f, .55f}},
    {'P', 0.72f, 8, {0, 1, 0, 0, .66f, 0, .92f, .10f, 1, .27f, .92f, .44f, .66f, .54f, 0, .54f}},
    {'S', 0.74f, 12, {1, .13f, .78f, .02f, .45f, 0, .15f, .05f, .02f, .20f, .10f, .40f, .90f, .60f, .98f, .80f, .85f, .95f, .55f, 1, .22f, .98f, 0, .87f}},
    {'D', 0.80f, 9, {0, 0, 0, 1, .55f, 1, .88f, .82f, 1, .5f, .88f, .18f, .55f, 0, 0, 0, 0, .1f}}, {'A', 0.82f, 6, {0, 1, .5f, 0, 1, 1, -9, 0, .18f, .66f, .82f, .66f}}};
  const float h = y1 - y0, st = 0.235f * h, gap = 0.16f * h;
  float W = -gap;
  for (const char *q = t; *q; q++) for (const Gl &g_ : GL) if (g_.c == *q) W += g_.w * h + gap;
  if (W <= 0) return;
  const float k = (x1 - x0) / W;
  float x = x0;
  for (const char *q = t; *q; q++) for (const Gl &g_ : GL) if (g_.c == *q) {
    const float w = g_.w * h * k - st;
    float v[26]; int n = 0;
    for (int i = 0; i <= g_.n; i++) {
      if (i == g_.n || g_.p[2 * i] < -8) { if (n > 1) g::polyline(v, n, CLK_FG, st * CK_K, false); n = 0; continue; }
      float px = x + st / 2 + g_.p[2 * i] * w, py = y0 + st / 2 + g_.p[2 * i + 1] * (h - st);
      const bool a0 = i == 0 || g_.p[2 * i - 2] < -8, a1 = i == g_.n - 1 || g_.p[2 * i + 2] < -8;
      if ((a0 || a1) && g_.c != 'C') {                             // butt ends: half a stroke longer, up to the edge of the box
        const int o = a0 ? i + 1 : i - 1;
        const float ox = x + st / 2 + g_.p[2 * o] * w, oy = y0 + st / 2 + g_.p[2 * o + 1] * (h - st), l = std::sqrt((px - ox) * (px - ox) + (py - oy) * (py - oy));
        if (l > 1e-4f) { px += (px - ox) / l * st / 2; py += (py - oy) / l * st / 2; }
      }
      v[2 * n] = px * CK_K; v[2 * n + 1] = CK_H - py * CK_K; n++;
    }
    x += g_.w * h * k + gap * k;
  }
}
void clock(int s) {
  g::rect(0, 0, CK_W, CK_H, CLK_BG);
  const int md = L.clk_mode[s], f = L.clk_set[s];   // upper row (MODE): INT / GPS = UTC, LT = local time, DT = month, day, year without the colon
  const ClkTime c = clk_time(s, md == 1);
  const bool hide = f && std::fmod(scr::now(), 1.0) >= 0.5;   // setting: field and colon flash
  char b[16];
  std::snprintf(b, sizeof b, "%02d%02d", md == 2 ? c.mo : c.h, md == 2 ? c.d : c.mi);
  if (hide && (f == CLK_HOUR || f == CLK_LHOUR || f == CLK_MONTH)) b[0] = b[1] = ' ';
  if (hide && (f == CLK_MIN || f == CLK_LMIN || f == CLK_DAY)) b[2] = b[3] = ' ';
  static const float HM[4] = {1.95f, 7.03f, 13.20f, 18.35f}, SS[2] = {24.40f, 28.90f};
  ck_row(b, HM, 4.50f, 1.65f, 6.50f, 1.00f);
  if (md != 2 && !hide) { ck_dot(12.37f, 3.40f, 0.9f); ck_dot(12.37f, 6.30f, 0.9f); }
  std::snprintf(b, sizeof b, "%02d", md == 2 ? c.y % 100 : c.s); if (!(hide && f == CLK_YEAR)) ck_row(b, SS, 3.65f, 2.27f, 5.13f, 0.80f);
  if (md == 0 && L.clk_gps[s]) ck_word(18.20f, 27.00f, 9.45f, 12.50f, "GPS");
  else if (md == 0) ck_word(19.00f, 26.20f, 9.45f, 12.50f, "INT");
  if (md == 1) ck_word(3.40f, 7.70f, 9.45f, 12.50f, "LT");
  if (md == 2) ck_word(10.20f, 14.60f, 9.45f, 12.50f, "DT");
  const double t = scr::now();
  // lower row: 0 CHR minutes : seconds, 1 ET hours : minutes
  const int row = L.clk_row[s];
  int e = -1;
  if (row == 0 && L.chr_state[s]) { e = (int)(L.chr_state[s] == 1 ? t - L.chr_t0[s] : L.chr_hold[s]); e = e / 60 % 100 * 100 + e % 60; }
  else if (row == 1) { e = (int)(L.et_acc[s] + (L.et_t0[s] >= 0 ? t - L.et_t0[s] : 0)); e = e / 3600 % 100 * 100 + e / 60 % 60; }
  ck_word(2.00f, row == 1 ? 6.00f : 9.05f, 18.00f, 20.95f, row == 1 ? "ET" : "CHR");
  if (e >= 0) {
    static const float TM[4] = {13.20f, 17.40f, 22.70f, 26.90f};
    std::snprintf(b, sizeof b, "%04d", e); ck_row(b, TM, 3.65f, 16.90f, 5.13f, 0.80f);
    ck_dot(21.87f, 18.30f, 0.8f); ck_dot(21.87f, 20.60f, 0.8f);
  }
  if (L.clk_dim[s]) g::rect(0, 0, CK_W, CK_H, g::rgba(0, 0, 0, L.clk_dim[s] == 1 ? 0.45f : 0.75f));   // small button: brightness
}

// standby COM display (400 x 130): the active COM 1 frequency above the preset one. The "ACT" print of the head stands beside the
// upper half of the window. TEST lights every segment.
void scom_disp() {
  g::rect(0, 0, 400, 130, LCD_BG);
  g_seg_t = 0.13f;
  for (int i = 0; i < 2; i++) {
    char a[16];
    if (i && RV.scom_direct && RV.scom_mode != 2) continue;   // panel without a preset: no lower line
    if (RV.scom_mode == 2) std::strcpy(a, "888.888"); else std::snprintf(a, sizeof a, "%.3f", (i ? RV.scom_s : RV.com_a[RS_VHF1]) / 1e6);
    seg7_text(200, i ? 11.0f : 71.0f, a, 48, LCD_FG, g::CENTER);   // y counts upwards
  }
  g_seg_t = 0.11f;
}

// ================================================================== readouts + brake pressure
void readouts() {
  const Col SEG = {1, 0.55f, 0.1f, 1};
  const bool dc = S.el.dc_any();
  g::save(); g::translate(3600, 1024); g::rect(0, 0, 400, 160, BLK);
  static int lv_cab_ind = -1; if (lv_cab_ind < 0) lv_cab_ind = lv("DH8D_CAB_ALT");
  if (dc) { TF(390, 80, 60, SEG, g::RIGHT, "%5.0f", S.ai.ldg_alt); TF(390, 15, 40, SEG, g::RIGHT, "C %5.0f", lvg(lv_cab_ind)); }   // as indicated: zero with the indication failed
  g::restore();
  g::save(); g::translate(3600, 1200); g::rect(0, 0, 400, 160, BLK);
  if (dc) {
    const int sel = (int)std::lround(ctl(ELEC_METER));
    const Elec &e = S.el;
    double v = 0, a = 0;
    switch (sel) {
      case 0: v = std::fmax(e.v_bat_bus, 0); a = e.a_main; break; case 1: v = e.v_bat_bus; a = e.a_aux; break;
      case 2: v = e.v_stby; a = e.a_stby; break; case 3: v = e.v_l_main; a = e.a_gen1; break;
      case 4: v = e.v_r_main; a = e.a_gen2; break; default: v = e.v_l_sec; a = 0;
    }
    TF(390, 85, 56, SEG, g::RIGHT, "%.1f V", v);
    TF(390, 15, 48, SEG, g::RIGHT, "%+.0f A", -a);
  }
  g::restore();
}
void brake_gauge() {
  // analog park / emergency brake accumulator pressure, 0..4000 PSI (mechanical: always reads)
  g::save(); g::translate(0, 560);
  g::rect(0, 0, 720, 520, g::rgba(0.04f, 0.04f, 0.045f));
  const float cx = 360, cy = 200, r = 210;
  g::arc_line(cx, cy, r, 0, 180, PURE_W, 6);
  g::arc(cx, cy, r - 14, r - 2, 180 - 2400.f / 4000 * 180, -(800.f / 4000 * 180), ARC_G);
  for (int k = 0; k <= 8; k++) {
    const float a = rad(180 - k * 22.5f);
    g::line(cx + std::cos(a) * r, cy + std::sin(a) * r, cx + std::cos(a) * (r - (k % 2 ? 18 : 32)), cy + std::sin(a) * (r - (k % 2 ? 18 : 32)), PURE_W, 5);
    if (k % 2 == 0) TF(cx + std::cos(a) * (r - 62), cy + std::sin(a) * (r - 62) - 16, 40, PURE_W, g::CENTER, "%d", k / 2);
  }
  const float ang = rad(180 - (float)clamp(D.brake_psi / 4000, 0, 1.02) * 180);
  g::line(cx, cy, cx + std::cos(ang) * (r - 20), cy + std::sin(ang) * (r - 20), PURE_W, 12);
  g::circle(cx, cy, 18, true, GRY);
  T(cx, 100, "BRAKE PRESS", 40, PURE_W, g::CENTER);
  T(cx, 50, "PSI x 1000", 32, PURE_W, g::CENTER);
  g::restore();
}

}  // namespace gfx
}  // namespace dh8d
