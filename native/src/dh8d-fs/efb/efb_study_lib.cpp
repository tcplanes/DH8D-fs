#include "efb_study.h"
#include <cmath>
#include <cstdarg>
#include <cstring>

namespace dh8d {
namespace efb {
namespace st {

static Col H(unsigned x, float a = 1) { return ui::rgb(x, a); }
// dark schematic palette on the tcplanes brand (forest #1F3B2D, lime #D9F26B, sage #4E7A5C, paper #F4F6EC)
const SPal K = {
  H(0x0B1510), H(0x12211A), H(0x182B22), H(0x1F3B2D), H(0x2E4D3D), H(0x223A2E), H(0xF4F6EC), H(0x9DB0A4), H(0x5E7366),
  H(0xD9F26B), H(0x4ADE80), H(0xFFB547), H(0xFF5A4E), H(0x5CC8FF), H(0xFFFFFF), H(0x000000), H(0x3A4A42),
  H(0xC6E85A), H(0x5CC8FF), H(0xF7C948), H(0x5B9BFF), H(0x46D483), H(0xC08BFF), H(0x7FD8F0), H(0xFF8A4C), H(0xE0B070),
};
float phase = 0;
double t_now = 0;

static char RB[48][224];
static int RBN = 0;
const char *fm(const char *f, ...) {
  RBN = (RBN + 1) % 48;
  va_list a; va_start(a, f); std::vsnprintf(RB[RBN], sizeof RB[0], f, a); va_end(a);
  return RB[RBN];
}
void T(float x, float y, const char *s, float size, Col c, int align, bool bold) { ui::text(x, y, s, size, c, align, bold); }
void M(float x, float y, const char *s, float size, Col c, int align) { ui::mono(x, y, s, size, c, align); }
float para(float x, float y, float w, const char *s, float size, Col c, float lh) {
  char ln[200];
  while (*s) {
    int len = 0, cut = 0;
    for (;;) {
      while (s[len] && s[len] != ' ') len++;
      std::snprintf(ln, sizeof ln, "%.*s", len, s);
      if (cut && ui::text_w(ln, size) > w) break;
      cut = len;
      if (!s[len] || len > 190) break;
      len++;
    }
    std::snprintf(ln, sizeof ln, "%.*s", cut, s);
    T(x, y, ln, size, c);
    y += lh;
    s += cut;
    while (*s == ' ') s++;
  }
  return y;
}
void box(float x, float y, float w, float h, const char *title, Col accent, const char *right) {
  ui::rrect(x, y, w, h, 12, K.panel);
  ui::rframe(x, y, w, h, 12, K.edge, 1.5f);
  if (!title) return;
  ui::rect(x + 14, y + 12, 4, 22, accent);
  T(x + 26, y + 31, title, 20, K.txt, ui::L, true);
  if (right) T(x + w - 16, y + 31, right, 17, K.dim, ui::R);
}

static Col flow_col(int st, Col c) { return st == F_DEAD ? K.off : st == F_FAULT ? K.red : c; }
void pipe(const float *p, int n, int st, Col c, float w) {
  const Col lc = flow_col(st, c);
  const float lw = st == F_DEAD ? w * 0.6f : w;
  for (int i = 0; i + 1 < n; i++) ui::line(p[2 * i], p[2 * i + 1], p[2 * i + 2], p[2 * i + 3], lc, lw);
  for (int i = 1; i + 1 < n; i++) ui::circle(p[2 * i], p[2 * i + 1], lw / 2, lc);
  if (st != F_FLOW) return;
  // moving flow marks, continuous along the whole run
  const Col mc = mix(c, K.white, 0.6f);
  const float sp = 28, ml = 9;
  float run = 0;
  for (int i = 0; i + 1 < n; i++) {
    const float ax = p[2 * i], ay = p[2 * i + 1], bx = p[2 * i + 2], by = p[2 * i + 3];
    const float L = std::sqrt((bx - ax) * (bx - ax) + (by - ay) * (by - ay));
    if (L < 1) continue;
    const float ux = (bx - ax) / L, uy = (by - ay) / L;
    float s0 = std::fmod(phase * sp - run, sp);
    if (s0 < 0) s0 += sp;
    for (float s = s0; s + ml <= L; s += sp) {
      ui::line(ax + ux * s, ay + uy * s, ax + ux * (s + ml), ay + uy * (s + ml), mc, lw * 0.55f);
    }
    run += L;
  }
}
void seg(float x1, float y1, float x2, float y2, int st, Col c, float w) { const float p[4] = {x1, y1, x2, y2}; pipe(p, 2, st, c, w); }
void dot(float x, float y, int st, Col c, float r) { ui::circle(x, y, r, flow_col(st, c)); }

void valve(float x, float y, float r, bool open, bool horiz, Col c, const char *label, bool fail, float travel) {
  const Col oc = fail ? K.red : open ? c : K.dim;
  ui::circle(x, y, r, K.panel2);
  ui::circle(x, y, r, oc, false, 3);
  // bar along the flow when open, across it when closed; travel 0..1 animates a moving valve
  const float tr = (float)clamp(travel >= 0 ? travel : open ? 1 : 0, 0, 1);
  const float ang = (horiz ? 0.f : 1.5708f) + (1.f - tr) * 1.5708f;
  const float ex = std::cos(ang) * r * 0.78f, ey = std::sin(ang) * r * 0.78f;
  ui::line(x - ex, y - ey, x + ex, y + ey, oc, 4);
  if (label) T(x, y - r - 7, label, 15, K.dim, ui::C);
}
void pump(float x, float y, float r, int st, const char *label, Col c, const char *sub) {
  const Col oc = st == 3 ? K.red : st == 2 ? K.amber : st == 1 ? c : K.off;
  ui::circle(x, y, r, K.panel2);
  ui::circle(x, y, r, oc, false, 3);
  // impeller: three blades turning while running
  const float a0 = st == 1 ? (float)std::fmod(t_now * 6.0, 6.2832) : 0.4f;
  for (int k = 0; k < 3; k++) {
    const float a = a0 + k * 2.0944f;
    ui::line(x, y, x + std::cos(a) * r * 0.72f, y + std::sin(a) * r * 0.72f, oc, 3);
  }
  ui::circle(x, y, 3.5f, oc);
  if (label) T(x, y + r + 20, label, 15, st ? K.txt : K.dim, ui::C, true);
  if (sub) T(x, y + r + 38, sub, 14, oc, ui::C);
}
void tank(float x, float y, float w, float h, double frac, Col c, const char *title, const char *l1, const char *l2, bool warn) {
  frac = clamp(frac, 0, 1);
  ui::rrect(x, y, w, h, 10, K.bg);
  const float fh = (float)(h - 8) * (float)frac;
  if (fh > 1) {
    ui::rrect(x + 4, y + h - 4 - fh, w - 8, fh, 7, A(warn ? K.amber : c, 0.55f));
    // surface ripple
    const float sy = y + h - 4 - fh;
    for (float xx = x + 8; xx < x + w - 12; xx += 18) {
      const float o = (float)std::sin(t_now * 2 + xx * 0.08) * 1.5f;
      ui::line(xx, sy + o, xx + 9, sy - o, A(K.white, 0.35f), 1.5f);
    }
  }
  ui::rframe(x, y, w, h, 10, warn ? K.amber : mix(c, K.edge, 0.4f), 2);
  if (title) T(x + w / 2, y - 8, title, 16, K.dim, ui::C, true);
  if (l1) T(x + w / 2, y + h / 2 + 4, l1, 20, K.txt, ui::C, true);
  if (l2) T(x + w / 2, y + h / 2 + 26, l2, 15, K.dim, ui::C);
}
void dial(float cx, float cy, float r, double v, double vmin, double vmax, const Band *b, int nb, const char *label, const char *val, Col col, double bug) {
  auto ang = [&](double x) { return 135.f + 270.f * (float)clamp((x - vmin) / (vmax - vmin), 0, 1); };
  ui::circle(cx, cy, r + 4, K.bg);
  arc(cx, cy, r, 135, 270, K.off, 5);
  for (int i = 0; i < nb; i++) { const float a0 = ang(b[i].v0), a1 = ang(b[i].v1); arc(cx, cy, r, a0, a1 - a0, b[i].c, 5); }
  if (!std::isnan(v)) {
    const float a0 = ang(vmin), a1 = ang(v);
    if (a1 > a0 + 0.5f) arc(cx, cy, r - 9, a0, a1 - a0, A(col, 0.5f), 7);
    const float a = a1 * 0.0174533f;
    ui::line(cx, cy, cx + std::cos(a) * (r - 4), cy + std::sin(a) * (r - 4), K.white, 3);
  }
  if (!std::isnan(bug)) {
    const float a = ang(bug) * 0.0174533f;
    ui::line(cx + std::cos(a) * (r + 2), cy + std::sin(a) * (r + 2), cx + std::cos(a) * (r + 12), cy + std::sin(a) * (r + 12), K.cyan, 4);
  }
  ui::circle(cx, cy, 4, K.dim);
  if (val) T(cx, cy + r * 0.62f, val, r > 50 ? 22 : 18, col, ui::C, true);
  if (label) T(cx, cy + r + 20, label, 15, K.dim, ui::C);
}
void vbar(float x, float y, float w, float h, double frac, Col c, Col bg) {
  ui::rect(x, y, w, h, bg);
  const float f = (float)clamp(frac, 0, 1) * h;
  if (f > 0) ui::rect(x, y + h - f, w, f, c);
}
void hbar(float x, float y, float w, float h, double frac, Col c, Col bg) {
  ui::rrect(x, y, w, h, h / 2, bg);
  const float f = (float)clamp(frac, 0, 1) * w;
  if (f > 1) ui::rrect(x, y, f, h, h / 2, c);
}
void cbar(float x, float y, float w, float h, double v, Col c) {
  ui::rrect(x, y, w, h, h / 2, K.off);
  const float m = x + w / 2, e = m + (float)clamp(v, -1, 1) * w / 2;
  ui::rect(e < m ? e : m, y, std::fabs(e - m), h, c);
  ui::line(m, y - 3, m, y + h + 3, K.txt, 2);
}
void lamp(float x, float y, float w, float h, const char *s, bool on, Col c, float size) {
  ui::rrect(x, y, w, h, 6, on ? c : K.bg);
  ui::rframe(x, y, w, h, 6, on ? c : K.edge, 1.5f);
  T(x + w / 2, y + h / 2 + size * 0.36f, s, size, on ? K.black : K.faint, ui::C, true);
}
void bus(float x1, float x2, float y, bool on, Col c, const char *label, const char *val, bool fault) {
  const Col bc = fault ? K.red : on ? c : K.off;
  ui::rrect(x1, y - 7, x2 - x1, 14, 4, bc);
  if (label) { ui::rect(x1 + 2, y - 28, ui::text_wb(label, 15) + 8, 19, K.panel); T(x1 + 6, y - 13, label, 15, on ? K.txt : K.dim, ui::L, true); }
  if (val) T(x2 - 4, y - 13, val, 15, on ? c : K.dim, ui::R);
}
void unit(float x, float y, float w, float h, const char *name, const char *sub, int st, Col c) {
  const Col oc = st == 3 ? K.red : st == 2 ? K.amber : st == 1 ? c : K.off;
  ui::rrect(x, y, w, h, 8, st == 1 ? mix(c, K.panel, 0.82f) : K.panel2);
  ui::rframe(x, y, w, h, 8, oc, 2.5f);
  float fs = 18;
  while (fs > 12 && ui::text_wb(name, fs) > w - 12) fs -= 1;
  T(x + w / 2, y + (sub ? h / 2 - 2 : h / 2 + 7), name, fs, st ? K.txt : K.dim, ui::C, true);
  if (sub) T(x + w / 2, y + h / 2 + 19, sub, 15, oc, ui::C);
}
void chip(float x, float y, const char *s, Col c, bool fill, float size) {
  const float w = ui::text_wb(s, size) + 18;
  ui::rrect(x, y, w, size + 10, (size + 10) / 2, fill ? c : K.bg);
  if (!fill) ui::rframe(x, y, w, size + 10, (size + 10) / 2, c, 1.5f);
  T(x + w / 2, y + size * 0.36f + (size + 10) / 2, s, size, fill ? K.black : c, ui::C, true);
}
float kvr(float x, float y, float w, const char *k, const char *v, Col vc, float size) {
  T(x, y, k, size, K.dim);
  T(x + w, y, v, size, vc, ui::R, true);
  return y + size + 9;
}
Col sev_col(int sev) { return sev >= 3 ? K.red : sev == 2 ? K.amber : sev == 1 ? K.green : K.cyan; }

// ---- right panel ----------------------------------------------------------------------------------------------------------
struct KeyRow { char k[48], v[40]; Col c; };
static KeyRow KR[16];
static int KN = 0;
struct Say { int sev; char s[240]; };
static Say SY[22];
static int SN = 0;
void key(const char *k, const char *v, Col c) {
  if (KN >= 16) return;
  std::snprintf(KR[KN].k, sizeof KR[0].k, "%s", k); std::snprintf(KR[KN].v, sizeof KR[0].v, "%s", v); KR[KN].c = c; KN++;
}
void say(int sev, const char *f, ...) {
  if (SN >= 22) return;
  va_list a; va_start(a, f); std::vsnprintf(SY[SN].s, sizeof SY[0].s, f, a); va_end(a);
  SY[SN].sev = sev; SN++;
}
static void panel() {
  const float x = PX, y = Y0, w = PW_, h = Y1 - Y0;
  int worst = 0;
  for (int i = 0; i < SN; i++) if (SY[i].sev > worst) worst = SY[i].sev;
  box(x, y, w, h, "WHAT'S HAPPENING", worst >= 2 ? sev_col(worst) : K.lime);
  ui::clip(x + 4, y + 44, w - 8, h - 50);
  float yy = y + 70;
  for (int i = 0; i < KN; i++) {
    if (i % 2 == 0) ui::rect(x + 10, yy - 20, w - 20, 27, A(K.white, 0.03f));
    yy = kvr(x + 18, yy, w - 36, KR[i].k, KR[i].v, KR[i].c, 18);
  }
  if (KN) { ui::line(x + 14, yy - 6, x + w - 14, yy - 6, K.edge, 1.5f); yy += 16; }
  for (int i = 0; i < SN && yy < y + h - 20; i++) {
    ui::circle(x + 24, yy - 6, 6, sev_col(SY[i].sev));
    yy = para(x + 40, yy, w - 58, SY[i].s, 18, SY[i].sev >= 2 ? mix(sev_col(SY[i].sev), K.txt, 0.35f) : K.txt, 24) + 8;
  }
  ui::unclip();
}

// ---- app frame ---------------------------------------------------------------------------------------------------------------
struct Tab { const char *name; void (*fn)(); };
static const Tab kTabs[13] = {{"ELEC", page_elec}, {"FUEL", page_fuel}, {"HYD", page_hyd}, {"ENGINE", page_eng},
                              {"PROPS", page_prop}, {"AIR", page_air}, {"ICE", page_ice}, {"GEAR", page_gear},
                              {"F/CTL", page_fctl}, {"AFCS", page_afcs}, {"FIRE", page_fire}, {"CWP", page_cwp}, {"AUDIO", page_audio}};
static int g_tab = 0;

}  // namespace st

void draw_systems() {
  using namespace st;
  t_now = now();
  phase = (float)std::fmod(t_now * 1.4, 1.0);
  KN = SN = 0;
  ui::rect(0, 64, FW, FH - 64, K.bg);
  // tabs
  const float tw = (FW - 28) / 13.f;
  for (int i = 0; i < 13; i++) {
    const float x = 14 + i * tw;
    const bool on = i == g_tab;
    ui::rrect(x + 2, 74, tw - 4, 50, 10, on ? K.lime : K.panel);
    if (!on) ui::rframe(x + 2, 74, tw - 4, 50, 10, K.edge, 1.5f);
    T(x + tw / 2, 107, kTabs[i].name, 20, on ? K.head : K.txt, ui::C, true);
    char tag[24]; std::snprintf(tag, sizeof tag, "sys:%s", kTabs[i].name);
    if (ui::hit(x + 2, 74, tw - 4, 50, tag)) g_tab = i;
  }
  kTabs[g_tab].fn();
  panel();
}

}  // namespace efb
}  // namespace dh8d
