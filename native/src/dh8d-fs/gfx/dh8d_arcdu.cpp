#include <cstring>
#include <cstdlib>
#include <vector>
#include "dh8d_disp.h"
#include "../dh8d_radio.h"
#include "../pwr.h"
#include "../cb.h"
#include <MSFS/Render/nanovg.h>

namespace dh8d {
namespace gfx {
using namespace dh8;

static const float KY = 460.f / 720.f;
struct ACol { Col c; char id; };   // id = letter in the test dump
static const ACol A_GRN = {{0.45f, 0.84f, 0.40f, 1}, 'G'},
                  A_CYN = {{0.50f, 0.90f, 0.77f, 1}, 'C'},
                  A_WHT = {{0.93f, 0.96f, 0.91f, 1}, 'W'},    // titles / bar outlines #e2e7dd .. #f9fef4
                  A_YEL = {{1.00f, 0.88f, 0.12f, 1}, 'Y'},
                  A_MAG = {{1.00f, 0.35f, 1.00f, 1}, 'M'}, A_RED = {{1.00f, 0.16f, 0.10f, 1}, 'R'}, A_AMB = {{1.00f, 0.70f, 0.05f, 1}, 'A'}, A_BLK = {{0.01f, 0.012f, 0.011f, 1}, 'K'};
static const Col C_FILL = {0.21f, 0.70f, 0.15f, 1},           // volume bar on: solid-area median #30af21
                 C_WFILL = {0.81f, 0.84f, 0.80f, 1},          // volume bar off: pale grey-white
                 C_LINE = {0.70f, 0.76f, 0.68f, 1};           // section dividers (pale grey-green, band median #95ab8e)

// ---- test dump: every text / volume bar of the page drawn last, one per line "colour|background|x|y|w|h|text" (glass units)
static char g_dump[2][4096]; static int g_dn = 0, g_du = 0;
static void dump(char col, char bg, float x, float y, float w, float h, const char *t) {
  if (g_dn > 4000) return;
  g_dn += std::snprintf(g_dump[g_du] + g_dn, sizeof g_dump[0] - (size_t)g_dn, "%c|%c|%.0f|%.0f|%.0f|%.0f|%s\n", col, bg, x, y, w, h, t);
}

// ================================================================== stroke font
// glyph cell 0 .. 4 x 0 .. 6 (y down) = the centre lines of the strokes; "x,y,r" in tenths, r = corner radius; O = closed, M = open
struct GDef { char ch; const char *d; };
static const GDef GL[] = {
  {'0', "O 0,0,15 40,0,15 40,60,15 0,60,15"}, {'1', "M 9,6,0 24,0,0 24,60,0"},
  {'2', "M 0,16,0 0,0,15 40,0,15 40,27,12 0,60,0 40,60,0"},
  {'3', "M 0,14,0 0,0,14 40,0,14 40,28,13 16,28,0 M 16,28,0 40,28,13 40,60,15 0,60,15 0,45,0"},
  {'4', "M 30,60,0 30,0,0 0,42,0 40,42,0"}, {'5', "M 39,0,0 1,0,0 0,25,0 40,23,15 40,60,16 0,60,14 0,48,0"},
  {'6', "M 34,0,0 0,0,28 0,42,0 O 0,24,14 40,24,14 40,60,15 0,60,15"}, {'7', "M 0,0,0 40,0,0 14,60,0"},
  {'8', "O 1,0,13 39,0,13 39,28,12 1,28,12 O 0,28,13 40,28,13 40,60,15 0,60,15"},
  {'9', "M 6,60,0 40,60,28 40,18,0 O 0,0,15 40,0,15 40,36,14 0,36,14"},
  {'A', "M 0,60,0 0,20,3 20,0,0 40,20,3 40,60,0 M 0,38,0 40,38,0"}, {'B', "O 0,0,0 38,0,13 38,28,12 0,28,0 O 0,28,0 40,28,12 40,60,14 0,60,0"},
  {'C', "M 40,14,0 40,0,14 0,0,14 0,60,14 40,60,14 40,46,0"}, {'D', "O 0,0,0 40,0,17 40,60,17 0,60,0"},
  {'E', "M 40,0,0 0,0,0 0,60,0 40,60,0 M 0,29,0 33,29,0"}, {'F', "M 40,0,0 0,0,0 0,60,0 M 0,29,0 33,29,0"},
  {'G', "M 40,14,0 40,0,14 0,0,14 0,60,14 40,60,14 40,34,0 23,34,0"}, {'H', "M 0,0,0 0,60,0 M 40,0,0 40,60,0 M 0,29,0 40,29,0"},
  {'I', "M 20,0,0 20,60,0"}, {'J', "M 40,0,0 40,60,15 0,60,15 0,44,0"}, {'K', "M 0,0,0 0,60,0 M 40,0,0 0,36,0 M 14,24,0 40,60,0"},
  {'L', "M 0,0,0 0,60,0 40,60,0"}, {'M', "M 0,60,0 0,0,0 20,27,0 40,0,0 40,60,0"}, {'N', "M 0,60,0 0,0,0 40,60,0 40,0,0"},
  {'O', "O 0,0,15 40,0,15 40,60,15 0,60,15"}, {'P', "M 0,60,0 0,0,0 40,0,14 40,31,14 0,31,0"},
  {'Q', "O 0,0,15 40,0,15 40,60,15 0,60,15 M 24,42,0 40,60,0"}, {'R', "M 0,60,0 0,0,0 40,0,14 40,31,14 0,31,0 M 20,31,0 40,60,0"},
  {'S', "M 40,13,0 40,0,13 0,0,13 0,29,13 40,29,13 40,60,14 0,60,14 0,47,0"}, {'T', "M 0,0,0 40,0,0 M 20,0,0 20,60,0"},
  {'U', "M 0,0,0 0,60,16 40,60,16 40,0,0"}, {'V', "M 0,0,0 0,36,8 20,60,0 40,36,8 40,0,0"}, {'W', "M 0,0,0 7,60,0 20,30,0 33,60,0 40,0,0"},
  {'X', "M 0,0,0 40,60,0 M 40,0,0 0,60,0"}, {'Y', "M 0,0,0 20,29,0 40,0,0 M 20,29,0 20,60,0"}, {'Z', "M 0,0,0 40,0,0 0,60,0 40,60,0"},
  {'/', "M 2,60,0 38,0,0"}, {'-', "M 5,30,0 35,30,0"}, {'+', "M 4,30,0 36,30,0 M 20,14,0 20,46,0"}, {'.', "M 15,60,0 21,60,0"},
  {'x', "M 3,22,0 37,60,0 M 37,22,0 3,60,0"},
  {':', "M 17,18,0 23,18,0 M 17,45,0 23,45,0"}, {'%', "M 2,60,0 38,0,0 O 0,0,5 11,0,5 11,16,5 0,16,5 O 29,44,5 40,44,5 40,60,5 29,60,5"}};
struct Pt { float x, y; };
struct Ring { std::vector<Pt> p; bool hole; };
struct AFont { float w, h, pitch, s; int id; };       // glyph width / height, character pitch, stroke width (glass units)
enum { NF = 9 };
static const AFont F_ACT = {28, 42.5f, 35.3f, 6.2f, 0},
                   F_SBY = {27, 38.5f, 32.6f, 6.0f, 1},    // standby values, transponder mode (27 x 38.5, pitch 32.6)
                   F_TTL = {27, 36, 43, 5.4f, 2},          // vertical titles (27 x 36); pitch = vertical
                   F_CND = {21.5f, 35, 26.5f, 5.0f, 3},    // INT section, condensed (21.5 x 35, pitch 26.5)
                   F_OPT = {23.5f, 35, 28.5f, 5.0f, 4},    // options, channels
                   F_SUM = {20, 27, 39, 4.2f, 5},          // volume summary titles (20 x 27); pitch = vertical
                   F_TST = {34.6f, 43.2f, 44.3f, 6.6f, 6}, // power-up test (0.06 of the glass height)
                   F_HLD = {20, 35, 24.5f, 4.8f, 7},       // held DME frequency
                   F_LEG = {21.5f, 27, 28.5f, 4.4f, 8};    // its legend DME
static std::vector<Ring> g_gl[NF][2][128]; static bool g_built[NF];

static Pt sub(Pt a, Pt b) { return {a.x - b.x, a.y - b.y}; }
static float len(Pt a) { return std::sqrt(a.x * a.x + a.y * a.y); }
static Pt unit(Pt a) { const float l = len(a); return l > 1e-6f ? Pt{a.x / l, a.y / l} : Pt{1, 0}; }
// one side of a joint: offset o (+ left / - right of the way in -> out)
static void joint(std::vector<Pt> &out, Pt p, Pt d0, Pt d1, float o) {
  const Pt n0 = {-d0.y * o, d0.x * o}, n1 = {-d1.y * o, d1.x * o};
  const Pt m = {n0.x + n1.x, n0.y + n1.y};
  const float ml = len(m), h = std::fabs(o);
  if (ml < 1e-4f) { out.push_back({p.x + n0.x, p.y + n0.y}); out.push_back({p.x + n1.x, p.y + n1.y}); return; }
  const Pt b = {m.x / ml, m.y / ml};
  const float c = (n0.x * b.x + n0.y * b.y) / h, L = h / std::fmax(c, 0.05f);     // miter length
  const bool outer = (d0.x * d1.y - d0.y * d1.x) * o < 0;
  const float lim = 1.35f * h;
  if (!outer || L <= lim) { out.push_back({p.x + b.x * L, p.y + b.y * L}); return; }
  // sharp outer corner: cut the tip off square to the bisector
  const float s0 = d0.x * b.x + d0.y * b.y, s1 = -(d1.x * b.x + d1.y * b.y), t = std::fmax(0.f, lim - h * c);
  const float t0 = s0 > 0.05f ? t / s0 : 0, t1 = s1 > 0.05f ? t / s1 : 0;
  out.push_back({p.x + n0.x + d0.x * t0, p.y + n0.y + d0.y * t0});
  out.push_back({p.x + n1.x - d1.x * t1, p.y + n1.y - d1.y * t1});
}
static void stroke(std::vector<Ring> &g, const std::vector<Pt> &p, bool closed, float s) {
  const float h = s / 2; const int n = (int)p.size();
  if (n < 2) return;
  if (closed) {
    float ar = 0; for (int i = 0; i < n; i++) { const Pt a = p[(size_t)i], b = p[(size_t)((i + 1) % n)]; ar += a.x * b.y - b.x * a.y; }
    for (int k = 0; k < 2; k++) {                 // k 0 = outside, 1 = the hole
      Ring r; r.hole = k == 1; const float o = (ar > 0 ? -h : h) * (k ? -1.f : 1.f);
      for (int i = 0; i < n; i++) { const Pt q = p[(size_t)i]; joint(r.p, q, unit(sub(q, p[(size_t)((i + n - 1) % n)])), unit(sub(p[(size_t)((i + 1) % n)], q)), o); }
      g.push_back(r);
    }
    return;
  }
  Ring r; r.hole = false;
  auto cap = [&](Pt q, Pt d) {                    // square end with cut corners
    r.p.push_back({q.x - d.y * h + d.x * h * 0.45f, q.y + d.x * h + d.y * h * 0.45f}); r.p.push_back({q.x - d.y * h * 0.5f + d.x * h, q.y + d.x * h * 0.5f + d.y * h});
    r.p.push_back({q.x + d.y * h * 0.5f + d.x * h, q.y - d.x * h * 0.5f + d.y * h}); r.p.push_back({q.x + d.y * h + d.x * h * 0.45f, q.y - d.x * h + d.y * h * 0.45f});
  };
  for (int i = 1; i < n - 1; i++) joint(r.p, p[(size_t)i], unit(sub(p[(size_t)i], p[(size_t)i - 1])), unit(sub(p[(size_t)i + 1], p[(size_t)i])), h);
  cap(p[(size_t)n - 1], unit(sub(p[(size_t)n - 1], p[(size_t)n - 2])));
  for (int i = n - 2; i > 0; i--) joint(r.p, p[(size_t)i], unit(sub(p[(size_t)i], p[(size_t)i + 1])), unit(sub(p[(size_t)i - 1], p[(size_t)i])), h);
  cap(p[0], unit(sub(p[0], p[1])));
  g.push_back(r);
}
static void build(const AFont &f) {
  g_built[f.id] = true;
  const float ux = (f.w - f.s) / 40, uy = (f.h - f.s) / 60, o = f.s / 2;
  for (const GDef &d : GL) {
    const char *q = d.d;
    std::vector<Pt> v; std::vector<float> rr; bool closed = false;
    auto flush = [&]() {
      const int n = (int)v.size(); if (n < 2) { v.clear(); rr.clear(); return; }
      std::vector<Pt> p;
      for (int i = 0; i < n; i++) {
        const Pt c = v[(size_t)i]; const float r = rr[(size_t)i] * ux;
        if (r <= 0 || (!closed && (i == 0 || i == n - 1))) { p.push_back(c); continue; }
        const Pt a = sub(v[(size_t)((i + n - 1) % n)], c), b = sub(v[(size_t)((i + 1) % n)], c);
        // the fillets of both ends share an edge that is too short for them (cell not scaled equally in x and y)
        const float r0 = rr[(size_t)((i + n - 1) % n)] * ux, r1 = rr[(size_t)((i + 1) % n)] * ux;
        const float ra = r * std::fmin(1.f, 0.98f * len(a) / (r + r0)), rb = r * std::fmin(1.f, 0.98f * len(b) / (r + r1));
        const Pt ua = unit(a), ub = unit(b), A = {c.x + ua.x * ra, c.y + ua.y * ra}, B = {c.x + ub.x * rb, c.y + ub.y * rb};
        for (int k = 0; k <= 4; k++) {            // near-circular corner: conic with weight 0.7
          const float t = k / 4.f, w0 = (1 - t) * (1 - t), w1 = 2 * t * (1 - t) * 0.7f, w2 = t * t, w = w0 + w1 + w2;
          p.push_back({(A.x * w0 + c.x * w1 + B.x * w2) / w, (A.y * w0 + c.y * w1 + B.y * w2) / w});
        }
      }
      stroke(g_gl[f.id][0][(int)d.ch], p, closed, f.s);
      stroke(g_gl[f.id][1][(int)d.ch], p, closed, f.s + 3.6f);
      v.clear(); rr.clear();
    };
    while (*q) {
      if (*q == 'M' || *q == 'O') { flush(); closed = *q == 'O'; q++; continue; }
      if (*q == ' ') { q++; continue; }
      char *e; const float x = (float)std::strtol(q, &e, 10), y = (float)std::strtol(e + 1, &e, 10), r = (float)std::strtol(e + 1, &e, 10);
      q = e; v.push_back({o + x * ux, o + y * uy}); rr.push_back(r);
    }
    flush();
  }
}
static float gw(const char *t, const AFont &f) { const int n = (int)std::strlen(t); return n ? (n - 1) * f.pitch + f.w : 0; }
// add the outlines of one character with its cell at (x, y top) to the current path
static void glyph(NVGcontext *vg, const AFont &f, int halo, char ch, float x, float y) {
  if (ch >= 'a' && ch <= 'z') ch = (char)(ch - 32);
  if (ch < 0) return;
  for (const Ring &r : g_gl[f.id][halo][(int)ch]) {
    for (size_t i = 0; i < r.p.size(); i++) {
      const float X = x + r.p[i].x, Y = 460 - (y + r.p[i].y) * KY;
      if (i) nvgLineTo(vg, X, Y); else nvgMoveTo(vg, X, Y);
    }
    nvgClosePath(vg); nvgPathWinding(vg, r.hole ? NVG_HOLE : NVG_SOLID);
  }
}
struct Txt { float x, y, dx, dy; char s[28]; AFont f; ACol c; bool halo; };
static Txt g_q[200]; static int g_qn = 0; static bool g_collect = false;
static void flush_text() {
  NVGcontext *vg = g::vg();
  for (int k = 1; k >= 0; k--) {
    bool done[200] = {};
    for (int i = 0; i < g_qn; i++) {
      if (done[i] || (k && !g_q[i].halo)) continue;
      nvgBeginPath(vg);
      for (int j = i; j < g_qn; j++) if (!done[j] && !std::memcmp(&g_q[j].c.c, &g_q[i].c.c, sizeof(Col)) && (!k || g_q[j].halo)) {
        done[j] = true; float X = g_q[j].x, Y = g_q[j].y; for (const char *q = g_q[j].s; *q; q++, X += g_q[j].dx, Y += g_q[j].dy) glyph(vg, g_q[j].f, k, *q, X, Y); }
      const Col &c = g_q[i].c.c; nvgFillColor(vg, nvgRGBAf(c.r, c.g, c.b, k ? 0.30f : 1.f)); nvgFill(vg);
    }
  }
  g_qn = 0;
}
static void run_text(float x, float y, float dx, float dy, const char *t, const AFont &f, const ACol &c, bool halo) {
  if (!g_built[f.id]) build(f);
  if (g_collect && g_qn < 200 && std::strlen(t) < sizeof g_q[0].s) { Txt &q = g_q[g_qn++]; q.x = x; q.y = y; q.dx = dx; q.dy = dy; std::strcpy(q.s, t); q.f = f; q.c = c; q.halo = halo; return; }
  NVGcontext *vg = g::vg();
  for (int k = halo ? 1 : 0; k >= 0; k--) {
    nvgBeginPath(vg);
    float X = x, Y = y; for (const char *q = t; *q; q++, X += dx, Y += dy) glyph(vg, f, k, *q, X, Y);
    nvgFillColor(vg, nvgRGBAf(c.c.r, c.c.g, c.c.b, k ? 0.30f : 1.f)); nvgFill(vg);
  }
}
enum { LEFT, RIGHT, CENTER };
// horizontal text: x = left edge / right edge / centre, y = top of the glyphs
static void txt(float x, float y, const char *t, const AFont &f, const ACol &c, int al = LEFT) {
  if (!*t) return;
  const float w = gw(t, f);
  if (al == RIGHT) x -= w; else if (al == CENTER) x -= w / 2;
  dump(c.id, '-', x, y, w, f.h, t);
  run_text(x, y, f.pitch, 0, t, f, c, true);
}
static void rc(float x, float y, float w, float h, Col c) { g::rect(x, 460 - (y + h) * KY, w, h * KY, c); }
static void frame(float x, float y, float w, float h, float t, Col c) { rc(x, y, t, h, c); rc(x + w - t, y, t, h, c); rc(x, y, w, t, c); rc(x, y + h - t, w, t, c); }
// text in a filled box, black letters ("inverse")
static void inv(float x, float y, const char *t, const AFont &f, const ACol &bg, int al = LEFT, float mx = 7, float my = 5) {
  const float w = gw(t, f);
  if (al == RIGHT) x -= w; else if (al == CENTER) x -= w / 2;
  dump('K', bg.id, x, y, w, f.h, t);
  rc(x - mx, y - my, w + 2 * mx, f.h + 2 * my, bg.c);
  run_text(x, y, f.pitch, 0, t, f, A_BLK, false);
}
static void hdiv(float y) { rc(0, y - 2.25f, 720, 4.5f, C_LINE); }
static void vdiv(float y0, float y1) { rc(359, y0, 3.6f, y1 - y0, C_LINE); }
static void vtitle(float x, float y, const char *s, bool iv = false, int sec = -1) {
  if (sec >= 0 && RV.flash_t[sec] > 0 && RV.flash_off) return;   // key not allowed: the title flashes
  const int n = (int)std::strlen(s); const float vp = n > 3 ? 43.f : 41.f, top = y + (n > 3 ? 6.f : 30.f);
  if (iv) rc(x + 13, y + 1, 41, 176, A_WHT.c);
  dump(iv ? 'K' : 'W', iv ? 'W' : '-', x + 20, top, F_TTL.w, (n - 1) * vp + F_TTL.h, s);
  run_text(x + 20, top, 0, vp, s, F_TTL, iv ? A_BLK : A_WHT, !iv);
}
static void bar(float x, float y, float w, float h, float t, double level, bool on) {
  frame(x, y, w, h, t, on ? A_GRN.c : A_WHT.c);
  const float f = (h - 2 * t) * fclamp((float)level, 0, 1);
  char b[16]; std::snprintf(b, sizeof b, "<BAR %d>", (int)std::lround(100 * level)); dump(on ? 'G' : 'W', '-', x, y, w, h, b);
  if (f > 0.5f) rc(x + t - 0.3f, y + h - t - f, w - 2 * t + 0.6f, f + 0.3f, on ? C_FILL : C_WFILL);
}
static void vol(int u, float x, float y, int v) { bar(x + 61, y + 67, 31, 104, 3.6f, RV.vol[u][v], RV.vol_on[u][v]); }

// ================================================================== sections
static void freq_str(int sec, double hz, char *b, int n) {
  if (sec == RS_ADF1 || sec == RS_ADF2) {
    const bool half = std::fabs(hz / 1e3 - std::round(hz / 1e3)) > 0.05;
    std::snprintf(b, (size_t)n, half ? "%.1f" : "%.0f", hz / 1e3);
  } else std::snprintf(b, (size_t)n, "%.3f", hz / 1e6);
}
static double sec_hz(int sec, bool act) {
  switch (sec) {
    case RS_VHF1: case RS_VHF2: return act ? RV.com_a[sec] : RV.com_s[sec];
    case RS_VHF3: return act ? RV.com3_a : RV.com3_s;
    case RS_VOR1: case RS_VOR2: return act ? RV.nav_a[sec - RS_VOR1] : RV.nav_s[sec - RS_VOR1];
    case RS_ADF1: case RS_ADF2: return act ? RV.adf_a[sec - RS_ADF1] : RV.adf_s[sec - RS_ADF1];
  }
  return 0;
}
static const char *sec_name(int sec) {   // the title follows the ACTIVE frequency: localizer channel = ILS
  static const char *N[RS_NSEC] = {"VHF1", "VHF2", "VOR1", "VOR2", "ADF1", "ADF2", "VHF3"};
  if ((sec == RS_VOR1 || sec == RS_VOR2) && ils_freq(RV.nav_a[sec - RS_VOR1])) return sec == RS_VOR1 ? "ILS1" : "ILS2";
  return sec >= 0 && sec < RS_NSEC ? N[sec] : "";
}
static int sec_vol(int s) { static const int V[RS_NSEC] = {VS_VHF1, VS_VHF2, VS_VOR1, VS_VOR2, VS_ADF1, VS_ADF2, VS_VHF3}; return V[s]; }
static float freq_x(float x, const char *t, const AFont &f, bool adf, float xr) {
  if (!adf) return x + xr - gw(t, f);
  int n = 0; while (t[n] && t[n] != '.') n++;
  return x + 241 - ((n - 1) * f.pitch + f.w);
}
static const float YA = 14, YS = 125, YM = 73;               // tops of the active line, the standby line, the line between
static void radio_sec(int u, float x, float y, int sec, bool iv = false) {
  const RadioUnit &ru = RV.u[u];
  const bool adf = sec == RS_ADF1 || sec == RS_ADF2, vor = sec == RS_VOR1 || sec == RS_VOR2, vhf = !adf && !vor;
  const bool ok = RV.rad_ok[sec], hold = vor && NAUX.dme_hold[sec - RS_VOR1];
  const int r = vor ? sec - RS_VOR1 : 0;
  char a[16], b[16];
  vtitle(x, y, sec_name(sec), iv, sec);
  vol(u, x, y, sec_vol(sec));
  // active line: green; white = receiver silent; AUTO = just tuned by the FMS. scom_mode: VHF1 is run from the standby control panel, so its
  // section only says SBY CTL
  freq_str(sec, sec_hz(sec, true), a, sizeof a);
  if (sec == RS_VHF1 && RV.scom_mode) { txt(x + 104, y + YA + 4, "SBY CTL", F_OPT, A_GRN); return; }
  if (vor && ok && RV.auto_t[r] > 0) txt(x + 112, y + YA, "AUTO", F_ACT, A_GRN);
  else if (hold && ok && ru.sel == sec) inv(freq_x(x, a, F_ACT, adf, 352), y + YA, a, F_ACT, A_CYN, LEFT, 5, 4);   // tuned directly
  else if (sec_hz(sec, true) > 0) txt(freq_x(x, a, F_ACT, adf, 352), y + YA, a, F_ACT, ok ? A_GRN : A_WHT);
  // second line, left: Tx, SQL struck through while the squelch test runs, MKR HI (marker sensitivity, NAV 1), the ADF mode in white
  if (ok) {
    const int c = sec == RS_VHF3 ? 2 : sec;
    const char *m = vhf ? (RV.tx[c] ? "Tx" : RV.sql_t[c] > 0 ? "SQL" : "") : sec == RS_VOR1 && NAUX.mkr_hi ? "MKR HI" : adf ? (RV.adf_bfo[sec - RS_ADF1] ? "BFO" : RV.adf_mode[sec - RS_ADF1] ? "ANT" : "ADF") : "";
    if (m[0]) txt(x + 106, y + YM, m, F_CND, adf ? A_WHT : A_GRN);
    if (m[0] == 'S') {
      NVGcontext *vg = g::vg(); const float x0 = x + 102, x1 = x + 106 + gw(m, F_CND) + 4;
      nvgBeginPath(vg); nvgMoveTo(vg, x0, 460 - (y + YM + 39) * KY); nvgLineTo(vg, x1, 460 - (y + YM - 4) * KY);
      nvgStrokeWidth(vg, 3.2f); nvgStrokeColor(vg, nvgRGBAf(A_GRN.c.r, A_GRN.c.g, A_GRN.c.b, 1)); nvgStroke(vg);
    }
  }
  // DME HOLD: the held frequency in a frame in place of the standby line, yellow H, legend DME in the top edge of the frame
  if (hold && ok) {
    char h[16]; std::snprintf(h, sizeof h, "%.3f", NAUX.dme_hold_mhz[r]);
    const float fx = x + 136, fy = y + 118, fw = 219, fh = 57, t = 3.6f;
    rc(fx, fy, t, fh, A_WHT.c); rc(fx + fw - t, fy, t, fh, A_WHT.c); rc(fx, fy + fh - t, fw, t, A_WHT.c); rc(fx, fy, 128, t, A_WHT.c);
    txt(x + 272, y + 94, "DME", F_LEG, A_WHT);
    txt(x + 145, y + 131, h, F_HLD, A_GRN); txt(x + 327, y + 131, "H", F_HLD, A_YEL);
    return;
  }
  if (!ok) { txt(x + 350, y + YS, "FAIL", F_SBY, A_RED, RIGHT); return; }
  if (sec_hz(sec, false) <= 0) return;
  freq_str(sec, sec_hz(sec, false), b, sizeof b);
  const float sx = freq_x(x, b, F_SBY, adf, 350);
  if (ru.sel == sec) inv(sx, y + YS, b, F_SBY, A_CYN, LEFT, adf ? 7.f : 6.f); else txt(sx, y + YS, b, F_SBY, A_CYN);
  if (RV.chan_mode[sec]) {   // channel mode: the number of the preset while its window is open, else of the active frequency when it is a stored one
    int k = RV.chan_idx[sec];
    if (ru.sel != sec) for (int i = 0; i < 8; i++) if (RV.chan[sec][i] > 0 && std::fabs(RV.chan[sec][i] - sec_hz(sec, true)) < 1) { k = i; break; }
    char cb[8]; std::snprintf(cb, sizeof cb, "CH%d", k + 1); txt(x + 350, y + YM, cb, F_CND, A_GRN, RIGHT);
  }
}
static void speaker(float x, float yc) {
  const float t = 3.2f;
  rc(x, yc - 14, t, 28, A_GRN.c); rc(x, yc - 14, 22, t, A_GRN.c); rc(x, yc + 14 - t, 22, t, A_GRN.c); rc(x + 20, yc - 14, t, 28, A_GRN.c);
  NVGcontext *vg = g::vg(); nvgBeginPath(vg);
  auto q = [&](float x0, float y0, float x1, float y1, float x2, float y2, float x3, float y3) {
    nvgMoveTo(vg, x0, 460 - y0 * KY); nvgLineTo(vg, x1, 460 - y1 * KY); nvgLineTo(vg, x2, 460 - y2 * KY); nvgLineTo(vg, x3, 460 - y3 * KY); nvgClosePath(vg); nvgPathWinding(vg, NVG_SOLID); };
  const float x0 = x + 21, x1 = x + 56, h = 29;
  q(x0, yc - 14, x1, yc - h, x1, yc - h + t * 1.3f, x0, yc - 14 + t * 1.3f); q(x0, yc + 14, x1, yc + h, x1, yc + h - t * 1.3f, x0, yc + 14 - t * 1.3f);
  q(x1 - t, yc - h, x1, yc - h, x1, yc + h, x1 - t, yc + h);
  nvgFillColor(vg, nvgRGBAf(A_GRN.c.r, A_GRN.c.g, A_GRN.c.b, 1)); nvgFill(vg);
  dump('G', '-', x, yc - 29, 56, 58, "<SPKR>");
}
static void int_sec(int u) {
  const RadioUnit &ru = RV.u[u];
  const float y = 540;
  vtitle(0, y, "INT");
  vol(u, 0, y, VS_INT);
  static const char *MIC[MIC_N] = {"VHF1", "VHF2", "VHF3", "INT", "PA", "AUX1", "AUX2"};
  const char *m = ru.emer ? MIC[u] : MIC[(int)fclamp((float)ru.mic, 0, MIC_N - 1)];
  if (ru.dim_t > 0) inv(107, y + 13, "DIM/BRT", F_CND, A_WHT, LEFT, 5, 5);
  else txt(102, y + 13, ru.pa_tx ? "PA Tx" : ru.int_tx ? "INT Tx" : m, F_CND, A_GRN);
  if (RV.bad_conf[u]) txt(102, y + YM, "BAD CONF", F_CND, A_AMB);
  else if (RV.call_aux) txt(102, y + YM, "CALL AUX 1", F_HLD, A_MAG);   // place on the unit: estimate
  else if (ru.mode == 3) txt(102, y + YM, "FMS TUNE", F_CND, A_GRN);
  if (ru.emer) txt(102, y + 131, "EMER", F_CND, A_RED);
  if (RV.vol_on[u][VS_SPKR]) speaker(295, y + 144);
}
static void atc_sec(int u) {
  const RadioUnit &ru = RV.u[u];
  const float x = 360, y = 540;
  char t[8];
  if (RV.xpdr_on) std::snprintf(t, sizeof t, "ATC%d", RV.atc_unit); else std::snprintf(t, sizeof t, "ATC");
  vtitle(x, y, t, false, RS_ATC);
  const bool pw = eqp(EQ_XPDR), dead = RV.atc_fail || !pw;
  std::snprintf(t, sizeof t, "%02d %02d", RV.xpdr / 100, RV.xpdr % 100); txt(x + 99, y + YA + 2, t, F_ACT, dead ? A_WHT : A_GRN);
  if (RV.ident && !dead) txt(x + 352, y + YA + 6, "ID", F_CND, A_GRN, RIGHT);   // place: estimate
  if (dead) txt(x + 99, y + 76, "FAIL", F_SBY, A_RED);
  else if (!RV.xpdr_on) txt(x + 99, y + 76, "SBY", F_SBY, A_GRN);
  else {
    txt(x + 99, y + 76, "ON", F_SBY, A_GRN);
    if (RV.alt_rep_fail) txt(x + 99 + 3 * F_SBY.pitch, y + 76, "ALT", F_SBY, A_RED);
    else if (RV.alt_src) txt(x + 99 + 3 * F_SBY.pitch, y + 76, "ALT", F_SBY, A_GRN);
  }
  std::snprintf(t, sizeof t, "%02d %02d", RV.xpdr_sby / 100, RV.xpdr_sby % 100);
  if (ru.sel == RS_ATC) inv(x + 119, y + 130, t, F_SBY, A_CYN); else txt(x + 119, y + 130, t, F_SBY, A_CYN);
}
static void opt(float x, float yc, const char *t, bool act, int al = LEFT) {   // choice: the active one in a green box
  if (act) inv(x, yc - F_OPT.h / 2, t, F_OPT, A_GRN, al); else txt(x, yc - F_OPT.h / 2, t, F_OPT, A_WHT, al);
}

// ================================================================== pages
static void page_main2(int u) {
  vdiv(0, 720); for (int i = 1; i < 4; i++) hdiv(i * 180.f);
  radio_sec(u, 0, 0, RS_VHF3);
  // row 3: all volumes: six on the left, ADF 1 / 2 and MKR beside them, SPKR at the right edge
  static const int V[10] = {VS_VHF1, VS_VHF2, VS_VOR1, VS_VOR2, VS_DME1, VS_DME2, VS_ADF1, VS_ADF2, VS_MKR, VS_SPKR};
  for (int i = 0; i < 10; i++) {
    static const float XC[10] = {46, 98, 150, 200, 252, 303, 380, 434, 484, 636};
    const float xc = XC[i], y = 360;
    const char *t = V[i] == VS_VOR1 ? sec_name(RS_VOR1) : V[i] == VS_VOR2 ? sec_name(RS_VOR2) : V[i] == VS_VHF1 ? "VHF1" : V[i] == VS_VHF2 ? "VHF2" :
                    V[i] == VS_DME1 ? "DME1" : V[i] == VS_DME2 ? "DME2" : V[i] == VS_ADF1 ? "ADF1" : V[i] == VS_ADF2 ? "ADF2" : V[i] == VS_MKR ? "MKR" : "SPKR";
    dump('W', '-', xc - F_SUM.w / 2, y + 16.5f, F_SUM.w, ((float)std::strlen(t) - 1) * F_SUM.pitch + F_SUM.h, t);
    run_text(xc - F_SUM.w / 2, y + 16.5f, 0, F_SUM.pitch, t, F_SUM, A_WHT, true);
    bar(xc + 14, y + 56, 15, 100, 3.f, RV.vol[u][V[i]], RV.vol_on[u][V[i]]);
  }
}
static void page_chan(int u) {
  const RadioUnit &ru = RV.u[u];
  const int s = ru.exp;
  vdiv(0, 720); for (int i = 1; i < 4; i++) hdiv(i * 180.f);
  {
    auto name = [&](float x, float yc, const char *t, int sec) { if (sec == s) inv(x, yc - F_OPT.h / 2, t, F_OPT, A_WHT); else txt(x, yc - F_OPT.h / 2, t, F_OPT, A_WHT); };
    name(229, 28, "VHF3", RS_VHF3);
    static const char *N[2][3] = {{"VHF1", "VOR1/ILS1", "ADF1"}, {"VHF2", "VOR2/ILS2", "ADF2"}};
    static const int R[2][3] = {{RS_VHF1, RS_VOR1, RS_ADF1}, {RS_VHF2, RS_VOR2, RS_ADF2}};
    static const float YC[3] = {28, 86, 138};
    for (int c = 0; c < 2; c++) for (int i = 0; i < 3; i++) name(c ? 374.f : 26.f, YC[i], N[c][i], R[c][i]);
  }
  for (int c = 0; c < 8 && s >= 0 && s < RS_NSEC; c++) {
    const float x = c < 4 ? 26.f : 380.f, y = 180.f + (c % 4) / 2 * 180 + (c & 1 ? 127.5f : 7.5f);
    char b[16]; std::snprintf(b, sizeof b, "CH%d", c + 1);
    txt(x, y, b, F_OPT, A_WHT);
    freq_str(s, RV.chan[s][c], b, sizeof b);
    if (ru.exp_line == c) inv(x + 287, y, b, F_OPT, A_CYN, RIGHT, 7, 4.5f); else txt(x + 287, y, b, F_OPT, A_CYN, RIGHT);
  }
}
static void page_atc(int u) {
  vdiv(62, 720); for (int i = 1; i < 4; i++) hdiv(i * 180.f);
  rc(236, 7, 251, 52, A_WHT.c);
  dump('K', 'W', 250, 15, gw("TCAS/ATC", F_OPT), F_OPT.h, "TCAS/ATC"); run_text(250, 15, F_OPT.pitch, 0, "TCAS/ATC", F_OPT, A_BLK, false);
  opt(43, 51, "REL", !RV.tcas_abs); opt(43, 121, "ABS", RV.tcas_abs);
  opt(43, 211, "ABOVE", RV.tcas_vert == 0); opt(43, 262.5f, "NORM", RV.tcas_vert == 1); opt(43, 319, "BELOW", RV.tcas_vert == 2);
  opt(43, 393, "TA/RA", RV.tcas_mode == 2); opt(43, 447, "TA ONLY", RV.tcas_mode == 1); opt(43, 495, "STBY", RV.tcas_mode == 0);
  opt(567, 84, "TEST", W2.tcas_test || RV.atc_test_t > 0);
  opt(571, 209, "ALT1", RV.alt_src == 1); opt(571, 262, "OFF", RV.alt_src == 0); opt(571, 318, "ALT2", RV.alt_src == 2);
  opt(571, 393, "ATC1", RV.xpdr_on && RV.atc_unit == 1); opt(571, 445, "SBY", !RV.xpdr_on); opt(571, 497, "ATC2", RV.xpdr_on && RV.atc_unit == 2);
  for (int k = 0; k < 2; k++) if (RV.atc_res[k]) txt(450, (k ? 497 : 393) - 17.5f, RV.atc_res[k] == 1 ? "OK" : "FAIL", F_OPT, RV.atc_res[k] == 1 ? A_GRN : A_RED);
  if (RV.alt_rep_fail) txt(450, (RV.alt_src == 2 ? 318 : 209) - 17.5f, "FAIL", F_OPT, A_RED);
  if (RV.alt_rep_fail || RV.atc_fail || W2.tcas_fail) txt(236, 393 - 17.5f, "FAIL", F_OPT, A_RED);
}
static void page_exp(int u) {
  const RadioUnit &ru = RV.u[u];
  const int s = ru.exp;
  vdiv(0, 720); for (int i = 1; i < 4; i++) hdiv(i * 180.f);
  if (s < 0 || s >= RS_NSEC) return;
  radio_sec(u, 0, 0, s, true);
  txt(193, 447 - 17.5f, "CHANNELS", F_OPT, A_WHT, CENTER);
  if (ru.pg == PG_EXP_VHF) {
    opt(594, 266.5f, "TEST", RV.sql_t[s == RS_VHF1 ? 0 : s == RS_VHF2 ? 1 : 2] > 0, CENTER);
  } else if (ru.pg == PG_EXP_VOR) {
    const int r = s == RS_VOR2 ? 1 : 0;
    vtitle(360, 0, r ? "DME2" : "DME1"); vol(u, 360, 0, r ? VS_DME2 : VS_DME1);
    opt(210, 269.5f, "FMS TUNE", RV.fms_tune[r], CENTER);
    opt(556, 272, "MKR TEST", NAUX.mkr_test_t > 0, CENTER);
    txt(556, 388 - 17.5f, "MKR SENS", F_OPT, A_WHT, CENTER);
    opt(476, 503.5f, "HI", NAUX.mkr_hi, CENTER); opt(664, 501, "LO", !NAUX.mkr_hi, CENTER);
  } else {
    const int r = s == RS_ADF2 ? 1 : 0;
    opt(555, 30, "ADF", !RV.adf_mode[r], CENTER); opt(555, 143, "ANT", RV.adf_mode[r], CENTER);
    opt(119, 210, "0.5 KHZ", RV.adf_half[r]); opt(119, 324, "1 KHZ", !RV.adf_half[r]);
    opt(610, 272, "TEST", RV.adf_test_t[r] > 0, CENTER);
    if (RV.adf_ok_t[r] > 0) txt(530, 272 - 17.5f, "OK", F_OPT, A_GRN, RIGHT);
    opt(446, 390, "BFO ON", RV.adf_bfo[r]); opt(446, 501, "BFO OFF", !RV.adf_bfo[r]);
  }
}
static void page_cds(int u) {
  const CdsView &v = cds_view(u);
  inv(360, 12, v.title, F_OPT, A_WHT, CENTER, 12, 7);
  if (v.menu) {
    static const float Y[4] = {90, 270, 450, 630};
    for (int i = 0; i < 8; i++) if (v.ln[i].l[0]) txt(i < 4 ? 17.f : 703.f, Y[i % 4] - 17.5f, v.ln[i].l, F_OPT, A_WHT, i < 4 ? LEFT : RIGHT);
    return;
  }
  for (int i = 0; i < v.n; i++) {
    const float y = 82 + i * 66.f;
    const CdsLine &l = v.ln[i];
    txt(17, y, l.l, F_CND, A_WHT);
    txt(703, y, l.r, F_CND, l.st == CS_ACTIVE ? A_RED : l.st == CS_LOGGED ? A_AMB : A_GRN, RIGHT);
  }
  char b[20]; std::snprintf(b, sizeof b, "PAGE %d/%d", v.page + 1, v.pages); txt(703, 656, b, F_CND, A_WHT, RIGHT);
}

static void page(int u);
void arcdu(int u) { g_collect = true; g_qn = 0; page(u); g_collect = false; flush_text(); }
static void page(int u) {
  const RadioUnit &ru = RV.u[u];
  g_du = u; g_dn = 0; g_dump[u][0] = 0;
  if (ru.mode == 0) return;
  switch (ru.pg) {
    case PG_CDS: page_cds(u); return;
    case PG_MAIN1:
      vdiv(0, 720); for (int i = 1; i < 4; i++) hdiv(i * 180.f);
      for (int r = 0; r < 3; r++) { static const int L_[3] = {RS_VHF1, RS_VOR1, RS_ADF1}; radio_sec(u, 0, r * 180.f, L_[r]); radio_sec(u, 360, r * 180.f, L_[r] + 1); }
      break;
    case PG_MAIN2: page_main2(u); break;
    case PG_CHAN: page_chan(u); break;
    case PG_EXP_ATC: page_atc(u); break;
    default: page_exp(u);
  }
  int_sec(u); atc_sec(u);
}
// brightness from the DIM / RTN key (0.1 .. 1); dh8d_screens.cpp darkens the box with it
float arcdu_brt(int u) { return (float)RV.u[u].brt; }

void arcdu_selftest(float w, float h) {
  static const char *R[3] = {"TEST", "IN", "PROGRESS"}; static const float Y[3] = {0.33f, 0.51f, 0.68f};
  g::save(); g::scale(w / 720, h / 460);
  for (int i = 0; i < 3; i++) run_text(360 - gw(R[i], F_TST) / 2, Y[i] * 720 - F_TST.h / 2, F_TST.pitch, 0, R[i], F_TST, A_WHT, true);
  g::restore();
}

#if defined(DH8D_EFB_SMOKE)
extern "C" __attribute__((visibility("default"), export_name("dh8darc_smoke_text"))) const char *dh8darc_smoke_text(int u) { return g_dump[u & 1]; }
#endif

}  // namespace gfx
}  // namespace dh8d
