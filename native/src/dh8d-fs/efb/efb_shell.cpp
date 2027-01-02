#include <cmath>
#include <cstdio>
#include <cstring>
#include "efb.h"
#include "efb_study.h"
#include "../../core/core_int.h"

namespace dh8d {
namespace efb {
using namespace ui;

struct Toast { char msg[160]; int kind; double t; };
extern Toast TOASTS[3];
extern int TOAST_N;

enum { TASKBAR_H = 60, TITLE_H = 46, CAP_W = 58 };
static float desk_h() { return SH - TASKBAR_H; }
static float g_page_h = FH - 64;
void app_page(float h) { g_page_h = upright() && h > FH - 64 ? h : FH - 64; }
float app_bottom() { return 64 + g_page_h; }
// part of the 1536 wide page frame that fills the width of the window. Upright: pages that lay themselves out for a narrow screen
static void app_frame(int p, float &x0, float &w) {
  x0 = 0; w = FW;
  if (upright() && p == P_CHARTS) w = FH;
  if (upright() && p == P_KNEE) { x0 = 216; w = 1104; }
}

struct Th { Col text, text2, text3, win_bg, title, title_in, bar, bar_sel, start_bg, red, white, lime, sage, forest, paper; };
static Th T;
static Col rgba(float r, float g, float b, float a = 1) { return Col{r, g, b, a}; }
static Col mul(Col c, float k) { return Col{c.r * k, c.g * k, c.b * k, c.a}; }
static Col alpha(Col c, float a) { return Col{c.r, c.g, c.b, a}; }
static void theme() {
  const bool d = SET.dark != 0;
  T.white = rgba(1, 1, 1); T.red = rgba(0.91f, 0.07f, 0.14f);
  T.bar = rgba(0.10f, 0.10f, 0.11f, 0.93f); T.bar_sel = rgba(1, 1, 1, 0.16f); T.start_bg = rgba(0.13f, 0.13f, 0.14f, 0.96f);
  T.lime = rgb(0xD9F26B); T.sage = rgb(0x4E7A5C); T.forest = rgb(0x1F3B2D); T.paper = rgb(0xF4F6EC);
  T.text = d ? rgba(0.95f, 0.95f, 0.95f) : rgba(0.11f, 0.11f, 0.11f);
  T.text2 = d ? rgba(0.76f, 0.76f, 0.78f) : rgba(0.38f, 0.38f, 0.40f);
  T.text3 = d ? rgba(0.56f, 0.56f, 0.59f) : rgba(0.58f, 0.58f, 0.60f);
  T.win_bg = P().bg;
  T.title = d ? rgba(0.10f, 0.10f, 0.11f) : rgba(1, 1, 1);
  T.title_in = d ? rgba(0.15f, 0.15f, 0.16f) : rgba(0.97f, 0.97f, 0.97f);
}

static void tc(float x, float y, const char *s, float size, bool bold, int align, Col c) { text(x, y + size * 0.36f, s, size, c, align, bold); }
static const char *fit(const char *s, float size, bool bold, float w) {
  static char b[8][160]; static int k = 0;
  char *o = b[k++ & 7];
  std::snprintf(o, 160, "%s", s ? s : "");
  if ((bold ? text_wb(o, size) : text_w(o, size)) <= w) return o;
  int n = (int)std::strlen(o);
  while (n > 1) {
    n--;
    while (n > 0 && ((unsigned char)o[n] & 0xC0) == 0x80) n--;
    std::snprintf(o + n, 160 - n, "...");
    if ((bold ? text_wb(o, size) : text_w(o, size)) <= w) return o;
  }
  return o;
}
// greedy word wrap into at most `max` lines of width w (the last line is shortened with "..." when text is left over)
static int wrap(const char *s, float size, float w, char out[][96], int max) {
  int n = 0;
  while (*s && n < max) {
    int len = 0, cut = 0;
    for (;;) {
      while (s[len] && s[len] != ' ') len++;
      char tmp[96]; std::snprintf(tmp, sizeof tmp, "%.*s", len < 95 ? len : 95, s);
      if (cut && text_w(tmp, size) > w) break;
      cut = len;
      if (!s[len] || len >= 90) break;
      len++;
    }
    if (n == max - 1 && s[cut]) { std::snprintf(out[n++], 96, "%s", fit(s, size, false, w)); return n; }
    std::snprintf(out[n++], 96, "%.*s", cut < 95 ? cut : 95, s);
    s += cut; while (*s == ' ') s++;
  }
  return n;
}

struct GlyphBox {   // every glyph is one batch (one stroke call + one fill call), see ui::batch_begin
  float cx, cy, r, lw;
  void L(float u1, float v1, float u2, float v2, float = 1) const { b_line(cx + u1 * r, cy + v1 * r, cx + u2 * r, cy + v2 * r); }
  void Q(float u1, float v1, float u2, float v2, float k) const { b_quad_line(cx + u1 * r, cy + v1 * r, cx + u2 * r, cy + v2 * r, lw * k); }
  void R(float u1, float v1, float u2, float v2, float rad = 0.08f, float = 1) const { b_rframe(cx + u1 * r, cy + v1 * r, (u2 - u1) * r, (v2 - v1) * r, rad * r); }
  void F(float u1, float v1, float u2, float v2, float rad = 0) const { b_rrect(cx + u1 * r, cy + v1 * r, (u2 - u1) * r, (v2 - v1) * r, rad * r); }
  void O(float u, float v, float rr, bool fill = false) const { if (fill) b_dot(cx + u * r, cy + v * r, rr * r); else b_circle(cx + u * r, cy + v * r, rr * r); }
  void A(float u, float v, float rr, float a0, float sw) const { b_arc(cx + u * r, cy + v * r, rr * r, a0, sw); }
};
static float glyph_lw(float s) { return fmaxf(1.6f, s * 0.075f); }
// glyph g in the box s x s at x, y. Inside an open batch of the same colour it only adds to it (many glyphs, one call).
static void glyph(int g, float x, float y, float s, Col c, Col bg = Col{0, 0, 0, 1}) {
  const float r = s / 2, cx = x + r, cy = y + r;
  const Col white{1, 1, 1, 1};
  const Col fillc = g == G_SHORTCUT ? white : c;
  const bool own = !batch_is(c, fillc);
  if (own) batch_begin(c, glyph_lw(s), fillc);
  const GlyphBox B{cx, cy, r, glyph_lw(s)};
  switch (g) {
    case G_SB:   // paper plane
      B.L(-0.85f, 0.0f, 0.85f, -0.7f); B.L(0.85f, -0.7f, 0.3f, 0.75f); B.L(0.3f, 0.75f, -0.1f, 0.25f); B.L(-0.1f, 0.25f, -0.85f, 0.0f);
      B.L(-0.1f, 0.25f, 0.85f, -0.7f); B.L(-0.1f, 0.25f, -0.1f, 0.75f); B.L(-0.1f, 0.75f, 0.12f, 0.45f); break;
    case G_OFP:
      B.L(-0.6f, -0.85f, 0.25f, -0.85f); B.L(0.25f, -0.85f, 0.6f, -0.5f); B.L(0.6f, -0.5f, 0.6f, 0.85f); B.L(0.6f, 0.85f, -0.6f, 0.85f); B.L(-0.6f, 0.85f, -0.6f, -0.85f);
      B.L(0.25f, -0.85f, 0.25f, -0.5f); B.L(0.25f, -0.5f, 0.6f, -0.5f);
      for (int i = 0; i < 3; i++) B.L(-0.35f, -0.15f + i * 0.3f, 0.35f, -0.15f + i * 0.3f);
      break;
    case G_LOAD:   // balance
      B.L(0, -0.75f, 0, 0.75f); B.L(-0.45f, 0.78f, 0.45f, 0.78f); B.L(-0.85f, -0.5f, 0.85f, -0.5f); B.O(0, -0.75f, 0.09f, true);
      for (int k = -1; k <= 1; k += 2) { B.L(k * 0.7f, -0.5f, k * 0.95f, 0.15f); B.L(k * 0.7f, -0.5f, k * 0.45f, 0.15f); B.A(k * 0.7f, 0.15f, 0.25f, 0, 180); B.L(k * 0.95f, 0.15f, k * 0.45f, 0.15f); }
      break;
    case G_PERF:   // speed dial
      B.A(0, 0.1f, 0.85f, 150, 240);
      for (int i = 0; i <= 4; i++) { const float a = (150 + i * 60) * 0.0174533f; B.L(std::cos(a) * 0.62f, 0.1f + std::sin(a) * 0.62f, std::cos(a) * 0.82f, 0.1f + std::sin(a) * 0.82f); }
      B.Q(0, 0.1f, 0.45f, -0.38f, 1.2f); B.O(0, 0.1f, 0.12f, true);
      break;
    case G_GROUND:   // stairs truck
      B.R(-0.9f, -0.05f, 0.25f, 0.45f, 0.05f); B.R(0.25f, 0.1f, 0.88f, 0.45f, 0.05f); B.L(0.4f, 0.1f, 0.4f, -0.05f); B.L(0.4f, -0.05f, 0.7f, -0.05f); B.L(0.7f, -0.05f, 0.88f, 0.1f);
      B.O(-0.55f, 0.62f, 0.17f); B.O(0.55f, 0.62f, 0.17f);
      B.L(-0.75f, -0.05f, 0.05f, -0.85f);
      for (int i = 1; i <= 3; i++) { const float t = i / 4.f; B.L(-0.75f + 0.8f * t, -0.05f - 0.8f * t, -0.55f + 0.8f * t, -0.05f - 0.8f * t); }
      break;
    case G_STATE: case G_POWER:   // power symbol
      B.A(0, 0.05f, 0.72f, -60, 300); B.L(0, -0.9f, 0, -0.05f); break;
    case G_FAIL: case G_WARN:   // warning triangle
      B.L(0, -0.85f, -0.92f, 0.75f); B.L(-0.92f, 0.75f, 0.92f, 0.75f); B.L(0.92f, 0.75f, 0, -0.85f); B.L(0, -0.3f, 0, 0.25f); B.O(0, 0.5f, 0.08f, true); break;
    case G_SET:   // gear: ring + 8 teeth (thick: filled quads)
      B.O(0, 0, 0.42f);
      for (int i = 0; i < 8; i++) { const float a = i * 0.785398f; B.Q(std::cos(a) * 0.5f, std::sin(a) * 0.5f, std::cos(a) * 0.88f, std::sin(a) * 0.88f, 1.8f); }
      break;
    case G_SYS:   // schematic: pipe, pump, branches
      B.L(-0.9f, 0, -0.38f, 0); B.O(-0.18f, 0, 0.2f); B.L(0.02f, 0, 0.45f, 0); B.L(0.45f, -0.6f, 0.45f, 0.6f);
      B.L(0.45f, -0.6f, 0.9f, -0.6f); B.L(0.45f, 0.6f, 0.9f, 0.6f); B.L(-0.3f, -0.12f, -0.06f, 0.12f); break;
    case G_CALC:   // calculator
      B.R(-0.62f, -0.88f, 0.62f, 0.88f, 0.12f); B.F(-0.42f, -0.66f, 0.42f, -0.32f, 0.05f);
      for (int i = 0; i < 3; i++) for (int j = 0; j < 3; j++) B.O((j - 1) * 0.36f, 0.08f + i * 0.3f, 0.085f, true);
      break;
    case G_KNEE:   // notepad with rings
      B.R(-0.65f, -0.72f, 0.65f, 0.9f, 0.08f);
      for (int i = 0; i < 3; i++) { B.O((i - 1) * 0.4f, -0.72f, 0.12f, true); B.L((i - 1) * 0.4f, -0.95f, (i - 1) * 0.4f, -0.72f); }
      for (int i = 0; i < 3; i++) B.L(-0.4f, -0.25f + i * 0.35f, 0.4f, -0.25f + i * 0.35f);
      break;
    case G_CHARTS: {   // folded map
      const float m[16] = {-0.9f, -0.6f, -0.3f, -0.8f, 0.3f, -0.6f, 0.9f, -0.8f, 0.9f, 0.6f, 0.3f, 0.8f, -0.3f, 0.6f, -0.9f, 0.8f};
      for (int i = 0; i < 8; i++) { const int j = (i + 1) % 8; B.L(m[2 * i], m[2 * i + 1], m[2 * j], m[2 * j + 1]); }
      B.L(-0.3f, -0.8f, -0.3f, 0.6f); B.L(0.3f, -0.6f, 0.3f, 0.8f);
      break; }
    case G_TABLET: B.R(-0.88f, -0.62f, 0.88f, 0.62f, 0.12f); B.R(-0.7f, -0.45f, 0.6f, 0.45f, 0.02f); B.O(0.75f, 0, 0.06f, true); break;
    case G_SEARCH: B.O(-0.15f, -0.15f, 0.5f); B.Q(0.22f, 0.22f, 0.8f, 0.8f, 1.2f); break;
    case G_TASK: B.R(-0.6f, -0.55f, 0.6f, 0.55f, 0.02f); B.L(-0.85f, -0.4f, -0.85f, 0.4f); B.L(0.85f, -0.4f, 0.85f, 0.4f); break;
    case G_SUN: B.O(0, 0, 0.34f);
      for (int i = 0; i < 8; i++) { const float a = i * 0.785398f; B.L(std::cos(a) * 0.55f, std::sin(a) * 0.55f, std::cos(a) * 0.85f, std::sin(a) * 0.85f); }
      break;
    case G_BATT: B.R(-0.85f, -0.36f, 0.65f, 0.36f, 0.05f); B.F(0.68f, -0.16f, 0.85f, 0.16f); B.F(-0.72f, -0.24f, 0.52f, 0.24f); break;
    case G_PLUG: B.L(-0.25f, -0.9f, -0.25f, -0.45f); B.L(0.25f, -0.9f, 0.25f, -0.45f); B.R(-0.5f, -0.45f, 0.5f, 0.2f, 0.15f); B.L(0, 0.2f, 0, 0.9f); break;
    case G_BELL: B.A(0, -0.1f, 0.5f, 180, 180); B.L(-0.5f, -0.1f, -0.6f, 0.5f); B.L(0.5f, -0.1f, 0.6f, 0.5f); B.L(-0.8f, 0.5f, 0.8f, 0.5f);
      B.L(0, -0.6f, 0, -0.85f); B.A(0, 0.6f, 0.18f, 0, 180); break;
    case G_CLOSE: B.L(-0.55f, -0.55f, 0.55f, 0.55f); B.L(0.55f, -0.55f, -0.55f, 0.55f); break;
    case G_MAX: B.R(-0.5f, -0.5f, 0.5f, 0.5f, 0); break;
    case G_RESTORE: B.R(-0.55f, -0.3f, 0.3f, 0.55f, 0); B.L(-0.3f, -0.55f, 0.55f, -0.55f); B.L(0.55f, -0.55f, 0.55f, 0.3f); break;
    case G_MIN: B.L(-0.55f, 0.05f, 0.55f, 0.05f); break;
    case G_USER: B.O(0, -0.35f, 0.36f); B.A(0, 0.85f, 0.75f, 180, 180); break;
    case G_MOON: B.O(0, 0, 0.7f, true); break;   // the bite is drawn below in the background colour
    case G_RESTART: { B.A(0, 0, 0.7f, -60, 300); const float t3[6] = {cx + 0.35f * r, cy - 0.98f * r, cx + 0.35f * r, cy - 0.25f * r, cx + 0.95f * r, cy - 0.62f * r}; b_poly(t3, 3); break; }
    case G_CHEV_R: B.L(-0.2f, -0.55f, 0.35f, 0); B.L(0.35f, 0, -0.2f, 0.55f); break;
    case G_CHECK: B.L(-0.65f, 0.05f, -0.2f, 0.5f); B.L(-0.2f, 0.5f, 0.7f, -0.5f); break;
    case G_INFO: B.O(0, 0, 0.85f); B.L(0, -0.1f, 0, 0.5f); B.O(0, -0.42f, 0.08f, true); break;
    case G_SHORTCUT: b_rrect(x, y, s, s, s * 0.12f); B.L(-0.5f, 0.5f, 0.45f, -0.45f); B.L(-0.05f, -0.45f, 0.45f, -0.45f); B.L(0.45f, -0.45f, 0.45f, 0.05f); break;
    case G_THR:
      B.R(-0.85f, 0.32f, 0.85f, 0.88f, 0.12f);
      B.L(-0.32f, 0.5f, -0.32f, -0.55f); B.L(0.32f, 0.5f, 0.32f, -0.12f);
      B.R(-0.62f, -0.88f, -0.02f, -0.55f, 0.1f); B.R(0.02f, -0.45f, 0.62f, -0.12f, 0.1f);
      B.L(-0.88f, 0.02f, -0.62f, 0.02f); B.L(0.62f, 0.02f, 0.88f, 0.02f); break;
    case G_IMAGE: B.R(-0.88f, -0.7f, 0.88f, 0.7f, 0.08f); B.O(0.4f, -0.3f, 0.16f); B.L(-0.88f, 0.55f, -0.3f, -0.05f); B.L(-0.3f, -0.05f, 0.3f, 0.55f);
      B.L(0.1f, 0.35f, 0.4f, 0.1f); B.L(0.4f, 0.1f, 0.88f, 0.5f); break;
    case G_MUTE: B.L(-0.85f, -0.3f, -0.45f, -0.3f); B.L(-0.45f, -0.3f, 0.05f, -0.8f); B.L(0.05f, -0.8f, 0.05f, 0.8f); B.L(0.05f, 0.8f, -0.45f, 0.3f);
      B.L(-0.45f, 0.3f, -0.85f, 0.3f); B.L(-0.85f, 0.3f, -0.85f, -0.3f); B.L(0.35f, -0.3f, 0.9f, 0.3f); B.L(0.9f, -0.3f, 0.35f, 0.3f); break;
    case G_VOLUME: B.L(-0.85f, -0.3f, -0.45f, -0.3f); B.L(-0.45f, -0.3f, 0.05f, -0.8f); B.L(0.05f, -0.8f, 0.05f, 0.8f); B.L(0.05f, 0.8f, -0.45f, 0.3f);
      B.L(-0.45f, 0.3f, -0.85f, 0.3f); B.L(-0.85f, 0.3f, -0.85f, -0.3f); B.A(0.05f, 0, 0.45f, -45, 90); B.A(0.05f, 0, 0.8f, -45, 90); break;
    case G_SEND: B.L(-0.85f, -0.75f, 0.9f, 0); B.L(0.9f, 0, -0.85f, 0.75f); B.L(-0.85f, 0.75f, -0.55f, 0); B.L(-0.55f, 0, -0.85f, -0.75f);
      B.L(-0.55f, 0, 0.2f, 0); break;
    case G_ROTATE: { B.A(0, 0, 0.72f, -150, 280); const float t3[6] = {cx + 0.5f * r, cy - 0.95f * r, cx + 0.55f * r, cy - 0.3f * r, cx + 1.0f * r, cy - 0.65f * r}; b_poly(t3, 3); break; }
    case G_PLANE: B.L(0, -0.92f, 0, 0.75f); B.L(-0.9f, 0.1f, 0, -0.3f); B.L(0, -0.3f, 0.9f, 0.1f); B.L(-0.38f, 0.82f, 0, 0.6f); B.L(0, 0.6f, 0.38f, 0.82f); break;
    case G_TUG: B.R(-0.9f, -0.1f, 0.5f, 0.45f, 0.06f); B.L(-0.5f, -0.1f, -0.35f, -0.55f); B.L(-0.35f, -0.55f, 0.15f, -0.55f); B.L(0.15f, -0.55f, 0.3f, -0.1f);
      B.L(0.5f, 0.2f, 0.92f, 0.2f); B.O(-0.55f, 0.62f, 0.18f); B.O(0.25f, 0.62f, 0.18f); break;
    case G_CHEV_D: B.L(-0.55f, -0.2f, 0, 0.35f); B.L(0, 0.35f, 0.55f, -0.2f); break;
    case G_CHEV_U: B.L(-0.55f, 0.2f, 0, -0.35f); B.L(0, -0.35f, 0.55f, 0.2f); break;
    case G_TURN_UP: case G_TURN_DN:   // the tablet in its other position and a turning arrow
      if (g == G_TURN_UP) B.R(-0.85f, -0.5f, 0.0f, 0.85f, 0.12f); else B.R(-0.9f, 0.05f, 0.4f, 0.85f, 0.12f);
      B.A(0.1f, 0.0f, 0.68f, g == G_TURN_UP ? -75.f : -110.f, g == G_TURN_UP ? 75.f : 110.f);
      { const float t3[6] = {cx + 0.55f * r, cy - 0.02f * r, cx + 1.01f * r, cy - 0.02f * r, cx + 0.78f * r, cy + 0.36f * r}; b_poly(t3, 3); } break;
    case G_MINUS: B.L(-0.55f, 0, 0.55f, 0); break;
    case G_PLUS: B.L(-0.55f, 0, 0.55f, 0); B.L(0, -0.55f, 0, 0.55f); break;
    case G_CLIST:   // clipboard with ticks
      B.R(-0.62f, -0.7f, 0.62f, 0.88f, 0.08f); B.R(-0.22f, -0.92f, 0.22f, -0.62f, 0.08f);
      B.L(-0.38f, -0.28f, -0.22f, -0.12f); B.L(-0.22f, -0.12f, -0.02f, -0.38f); B.L(0.08f, -0.24f, 0.4f, -0.24f);
      B.L(-0.38f, 0.12f, -0.22f, 0.28f); B.L(-0.22f, 0.28f, -0.02f, 0.02f); B.L(0.08f, 0.16f, 0.4f, 0.16f);
      B.L(-0.38f, 0.52f, -0.22f, 0.68f); B.L(-0.22f, 0.68f, -0.02f, 0.42f); B.L(0.08f, 0.56f, 0.4f, 0.56f);
      break;
    default: break;
  }
  if (own) batch_end();
  if (g == G_MOON) circle(cx + 0.38f * r, cy - 0.3f * r, 0.62f * r, bg);
}
// the tablet logo: a letter Q - start button, Start menu, boot screen, wallpaper (one stroke call)
static void q_logo(float x, float y, float s, Col c) {
  const float r = s / 2, cx = x + r, cy = y + r;
  batch_begin(c, s * 0.13f, c);
  b_circle(cx - 0.04f * r, cy - 0.04f * r, 0.66f * r);
  b_line(cx + 0.18f * r, cy + 0.2f * r, cx + 0.78f * r, cy + 0.82f * r);
  batch_end();
}
void shell_glyph(int g, float x, float y, float s, Col c) { glyph(g, x, y, s, c); }
void shell_q_logo(float x, float y, float s, Col c) { q_logo(x, y, s, c); }

// ---- apps ---------------------------------------------------------------------------------------------------------------------
struct App { int page; unsigned col; int gl; float minw, minh; bool max0; };
static const App APPS[] = {
  {P_LOAD, 0x0063B1, G_LOAD, 560, 420, false},     {P_CALC, 0x5D5A58, G_CALC, 560, 420, false},
  {P_PERF, 0xD9531E, G_PERF, 560, 420, false},    {P_GROUND, 0xC69100, G_GROUND, 560, 420, false},
  {P_SB, 0x00828A, G_SB, 560, 420, false},        {P_SET, 0x4C4A48, G_SET, 560, 420, false},       {P_FAIL, 0xC42B1C, G_FAIL, 560, 420, false},
  {P_KNEE, 0x6B6B70, G_KNEE, 560, 420, false},    {P_SYS, 0x34495E, G_SYS, 560, 420, true},        {P_CHARTS, 0x107C10, G_CHARTS, 560, 420, false},
  {P_THR, 0x2D6A87, G_THR, 560, 420, false},
  {P_CLIST, 0x0B6A4A, G_CLIST, 560, 420, false},
};
static const int NAPP = (int)(sizeof APPS / sizeof APPS[0]);
static const App *app_of(int page) { for (int i = 0; i < NAPP; i++) if (APPS[i].page == page) return &APPS[i]; return nullptr; }
static bool app_shown(const App &a) { return a.page != P_CHARTS || charts_available(); }
const char *app_disabled(int page) {
  if (page == P_CHARTS && !charts_available()) return "Charts: not on this tablet yet.";
  return nullptr;
}
static void app_refuse(int page) { toast(T_INFO, "%s", app_disabled(page)); }
static int TAB[P_COUNT];
void app_tab(int page, int tab) { if (page > 0 && page < P_COUNT) TAB[page] = tab; }
int app_tab_get(int page) { return page > 0 && page < P_COUNT ? TAB[page] : 0; }
// n icons of size s: one fill per background colour, one call for all the gloss tops, one for all the glyphs
static void icons_draw(const int *pages, const float *xs, const float *ys, int n, float s) {
  for (int i = 0; i < n; i++) { const App *a = app_of(pages[i]); if (a) rrect(xs[i], ys[i], s, s, s * 0.16f, rgb(a->col, app_disabled(pages[i]) ? 0.45f : 1)); }
  batch_begin(Col{0, 0, 0, 0}, 0, Col{1, 1, 1, 0.07f});
  for (int i = 0; i < n; i++) b_rrect(xs[i], ys[i], s, s * 0.5f, s * 0.16f);
  batch_end();
  for (int pass = 0; pass < 2; pass++) {
    const Col gc = pass ? alpha(T.white, 0.5f) : T.white;
    batch_begin(gc, glyph_lw(s * 0.66f), gc);
    for (int i = 0; i < n; i++) {
      const App *a = app_of(pages[i]);
      if (a && (app_disabled(pages[i]) != nullptr) == (pass == 1)) glyph(a->gl, xs[i] + s * 0.17f, ys[i] + s * 0.17f, s * 0.66f, gc);
    }
    batch_end();
  }
}
static void app_icon(int page, float x, float y, float s) { icons_draw(&page, &x, &y, 1, s); }

// ---- window state ---------------------------------------------------------------------------------------------------------------
struct Win { int st, z, max; float r[4]; };   // st 0 closed, 1 open, 2 minimised; r = x, y, w, h as fractions of the desk
static Win W[P_COUNT];
static int g_ztop = 0;
struct Sh { bool start, power, bright, vol, tview; int desk_sel; double boot_t, shut_t; int shut_kind; };   // shut_kind 1 off, 2 restart
static Sh SHL = {false, false, false, false, 0, -10, -10, 0};
static bool g_was_off = false;

static void win_rect(int p, float &x, float &y, float &w, float &h) {
  const float Wd = SW, Hd = desk_h();
  if (W[p].max) { x = 0; y = 0; w = Wd; h = Hd; return; }
  const App *a = app_of(p);
  float pw = fmaxf(a ? a->minw : 560, W[p].r[2] * Wd), ph = fmaxf(a ? a->minh : 420, W[p].r[3] * Hd);
  pw = fminf(pw, Wd); ph = fminf(ph, Hd);
  x = fmaxf(-pw + 120, fminf(Wd - 120, W[p].r[0] * Wd));
  y = fmaxf(0, fminf(Hd - TITLE_H, W[p].r[1] * Hd));
  w = pw; h = ph;
}
static int win_order(int out[P_COUNT]) {   // open windows, bottom to top
  int n = 0;
  for (int p = 1; p < P_COUNT; p++) if (W[p].st == 1) out[n++] = p;
  for (int a = 1; a < n; a++) { int v = out[a], b = a - 1; while (b >= 0 && W[out[b]].z > W[v].z) { out[b + 1] = out[b]; b--; } out[b + 1] = v; }
  return n;
}
static int win_focused() { int o[P_COUNT]; const int n = win_order(o); return n ? o[n - 1] : 0; }
static void win_front(int p) { if (W[p].z != g_ztop || !g_ztop) W[p].z = ++g_ztop; }
int win_state(int p) { return p > 0 && p < P_COUNT ? W[p].st : 0; }
bool win_maxed(int p) { return p > 0 && p < P_COUNT && W[p].max; }
void win_open(int p) {
  if (p == P_OFP) { TAB[P_SB] = plan_sim() ? 1 : 3; p = P_SB; }
  else if (p == P_STATES) { TAB[P_GROUND] = 2; p = P_GROUND; }   // Ground Services > Aircraft state
  if (p <= P_HOME || p >= P_COUNT) return;
  if (app_disabled(p)) { app_refuse(p); return; }
  const App *a = app_of(p);
  if (!a || !app_shown(*a)) return;
  if (W[p].st == 0 && W[p].r[2] <= 0.05f) {
    int n = 0;
    for (int k = 1; k < P_COUNT; k++) if (W[k].st == 1) n++;
    W[p].r[0] = 0.04f + 0.03f * (n % 5); W[p].r[1] = 0.03f + 0.025f * (n % 5); W[p].r[2] = 0.80f; W[p].r[3] = 0.86f;
    W[p].max = a->max0 ? 1 : 0;
  }
  W[p].st = 1;
  SHL.start = SHL.power = SHL.tview = SHL.bright = SHL.vol = false;
  win_front(p);
}
void win_close(int p) { if (p > 0 && p < P_COUNT) W[p].st = 0; }
void win_min(int p) { if (p > 0 && p < P_COUNT && W[p].st == 1) W[p].st = 2; }
void win_max(int p, bool on) { if (p > 0 && p < P_COUNT) W[p].max = on ? 1 : 0; }
static void win_taskbar(int p) {
  if (W[p].st == 1 && win_focused() == p) win_min(p);
  else win_open(p);
}

static void start_rect(float &x, float &y, float &w, float &h) { w = 720; h = fminf(760, desk_h() - 4); x = 0; y = desk_h() - h; }
static void power_rect(float &x, float &y, float &w, float &h) { float sx, sy, sw, sh; start_rect(sx, sy, sw, sh); w = 250; h = 3 * 52 + 12; x = sx + 8; y = sy + sh - 60 - h; }
static void vol_rect(float &x, float &y, float &w, float &h) { w = 420; h = 322; x = SW - w - 10; y = desk_h() - h - 8; }
static void fly_rect(float &x, float &y, float &w, float &h) { w = 420; h = 150 + 58; x = SW - w - 10; y = desk_h() - h - 8; }
static void toast_rects(float out[3][4]) {
  float y = desk_h() - 16;
  for (int k = TOAST_N - 1; k >= 0; k--) {
    const double age = now() - TOASTS[k].t;
    char ln[3][96];
    const int nl = wrap(TOASTS[k].msg, 18, 330, ln, 3);
    const float w = 420, h = fmaxf(96, 52 + nl * 23), slide = (float)fmin(1, fmax(0, age) / 0.25);
    y -= h + 10;
    out[k][0] = SW - 16 - w * slide; out[k][1] = y; out[k][2] = w; out[k][3] = h;
  }
}
static bool in(float px, float py, float x, float y, float w, float h) { return px >= x && px < x + w && py >= y && py < y + h; }
static void toast_x(const float r[4], float &x, float &y, float &s) { s = 40; x = r[0] + r[2] - s - 6; y = r[1] + 6; }
static bool booting() { return now() - SHL.boot_t < 1.8; }
static bool shutting() { return SHL.shut_kind != 0; }

int shell_layer_at(float px, float py) {
  if (keyboard_active()) return LY_KB;
  if (!SCREEN_ON) return LY_OFF;
  if (booting() || shutting()) return LY_BOOT;
  { float tr[3][4], x, y, s; toast_rects(tr); for (int k = 0; k < TOAST_N; k++) { toast_x(tr[k], x, y, s); if (in(px, py, x, y, s, s)) return LY_TOAST; } }
  if (py >= desk_h()) return LY_TASKBAR;
  float x, y, w, h;
  if (SHL.start) {
    if (SHL.power) { power_rect(x, y, w, h); if (in(px, py, x, y, w, h)) return LY_POWER; }
    start_rect(x, y, w, h);
    return in(px, py, x, y, w, h) ? LY_START : LY_DISMISS;
  }
  if (SHL.vol) { vol_rect(x, y, w, h); return in(px, py, x, y, w, h) ? LY_FLY : LY_DISMISS; }
  if (SHL.bright) { fly_rect(x, y, w, h); return in(px, py, x, y, w, h) ? LY_FLY : LY_DISMISS; }
  if (SHL.tview) return LY_TASKVIEW;
  int o[P_COUNT];
  const int n = win_order(o);
  for (int k = n - 1; k >= 0; k--) { win_rect(o[k], x, y, w, h); if (in(px, py, x, y, w, h)) return LY_WIN + o[k]; }
  return LY_DESK;
}

// ---- input of this frame: layers, window drag / resize (held position, 6 px dead band) ------------------------------------------
struct Drag { int kind, page; float px, py, r0[4]; bool moved; };   // kind 1 move, 2 resize
static Drag DRG = {0, 0, 0, 0, {0, 0, 0, 0}, false};
static int g_press_layer = -1;
void shell_input() {
  theme();
  TAP_LAYER = INP.tap ? shell_layer_at(INP.tx, INP.ty) : -1;
  WHEEL_LAYER = INP.wheel ? shell_layer_at(INP.wx, INP.wy) : -1;
  if (INP.tap) g_press_layer = TAP_LAYER;
  HELD_LAYER = INP.held ? g_press_layer : -1;
  if (INP.tap && TAP_LAYER >= LY_WIN && TAP_LAYER < LY_WIN + P_COUNT) win_front(TAP_LAYER - LY_WIN);
  if (DRG.kind) {
    if (!INP.held) DRG.kind = 0;
    else {
      const float dx = INP.hx - DRG.px, dy = INP.hy - DRG.py;
      if (!DRG.moved && std::fabs(dx) + std::fabs(dy) > 6) DRG.moved = true;
      if (DRG.moved) {
        Win &w = W[DRG.page];
        const float Wd = SW, Hd = desk_h();
        if (DRG.kind == 1) { w.r[0] = fmaxf(-0.4f, fminf(0.92f, DRG.r0[0] + dx / Wd)); w.r[1] = fmaxf(0, fminf(0.92f, DRG.r0[1] + dy / Hd)); }
        else {
          const App *a = app_of(DRG.page);
          w.r[2] = fmaxf((a ? a->minw : 560) / Wd, fminf(1, DRG.r0[2] + dx / Wd));
          w.r[3] = fmaxf((a ? a->minh : 420) / Hd, fminf(1, DRG.r0[3] + dy / Hd));
        }
      }
    }
  }
}
void shell_turned() { DRG.kind = 0; g_press_layer = -1; SHL.start = SHL.power = SHL.bright = SHL.vol = SHL.tview = false; }
static void drag_start(int kind, int p) {
  float x, y, w, h; win_rect(p, x, y, w, h);
  W[p].r[0] = x / SW; W[p].r[1] = y / desk_h(); W[p].r[2] = w / SW; W[p].r[3] = h / desk_h();
  DRG.kind = kind; DRG.page = p; DRG.px = INP.tx; DRG.py = INP.ty; DRG.moved = false;
  for (int k = 0; k < 4; k++) DRG.r0[k] = W[p].r[k];
}

// ---- app content --------------------------------------------------------------------------------------------------------------
void draw_app(int p) {
  switch (p) {
    case P_SB: {
      tu_begin(nullptr);
      if (plan_sim()) {
        static const char *const tl_sim[1] = {"Flight"};
        if (app_tab_get(P_SB) != 1) app_tab(P_SB, 1);
        app_tabs(P_SB, tl_sim, 1, 0, nullptr);
        below_tabs();
        draw_simbrief();
      } else {
        static const char *const tl[3] = {"Flight", "Load sheet", "Briefing (OFP)"};
        const int t = app_tabs(P_SB, tl, 3, 0, nullptr);
        below_tabs();
        if (t == 1) draw_simbrief(); else if (t == 2) draw_load_sheet(); else draw_ofp();
      }
      break;
    }
    case P_LOAD: draw_load(); break;
    case P_PERF: draw_perf(); break;
    case P_GROUND: {
      static const char *const tl[3] = {"Services", "Aircraft state", "Refuel panel"};
      tu_begin(nullptr);
      const int t = app_tabs(P_GROUND, tl, 3, 0, nullptr);
      const bool air = !S.on_ground && t != 2; const Input keep = INP;   // the pilot's own states are saved and loaded in flight too
      if (air) { INP.tap = INP.held = false; INP.wheel = 0; }
      if (t == 2) draw_state_tab(); else { below_tabs(); if (t == 3) draw_refuel(); else draw_ground(); }
      if (air) {
        INP = keep; const Pal &p = P();
        rrect(0, 64, 1536, 960, 0, Col{0.42f, 0.43f, 0.44f, 0.72f}); rrect(488, 452, 560, 120, 24, Col{0.10f, 0.12f, 0.11f, 0.96f});
        text(768, 528, "On ground only", 44, Col{0.957f, 0.965f, 0.925f, 1}, C, true); (void)p;
        if (hit(0, 64, 1536, 960, "ground:air")) toast(T_WARN, "On ground only");
      }
      break;
    }
    case P_FAIL: {
      static const char *const tl[2] = {"Failures", "Maintenance"};
      const float sw = tu_begin(nullptr);
      const int t = app_tabs(P_FAIL, tl, 2, 0, nullptr);
      if (t == 2) maint_sections(sw);   // section switch (Tech log / Logbook / ... list in efb_maint.cpp)
      below_tabs();
      if (t == 2) draw_maint(); else draw_failures();
      break;
    }
    case P_SET: draw_settings(); break;
    case P_SYS: draw_systems(); break;
    case P_CALC: draw_calc(); break;
    case P_KNEE: draw_kneeboard(); break;
    case P_CHARTS: draw_charts(); break;
    case P_CLIST: draw_checklist(); break;
    case P_THR: {
      static const char *const tl[2] = {"POWER LEVERS", "CONDITION LEVERS"};
      tu_begin(nullptr);
      const int t = app_tabs(P_THR, tl, 2, 0, nullptr);
      below_tabs();
      if (t == 2) draw_clcal(); else draw_thrcal();
      break;
    }
    default: break;
  }
}

static Col lerpc(Col a, Col b, float t) { return Col{a.r + (b.r - a.r) * t, a.g + (b.g - a.g) * t, a.b + (b.b - a.b) * t, 1}; }
const char *wallpaper_name(int k) { static const char *const N[6] = {"", "Dusk runway", "Night runway", "Day runway", "Plain forest", "Blueprint"}; return k >= 1 && k <= 5 ? N[k] : ""; }
static void wallpaper_k(int k, const float SW, const float SH) {   // in a screen of this size; ~10 render calls (gradients + batched shapes)
  const float H = SH, hz = H * 0.60f;
  if (k == 5) { rect(0, 0, SW, H, rgb(0x1F3A2C)); picture(H > SW ? "extra/efb/wall_blueprint_up.jpg" : "extra/efb/wall_blueprint.jpg", 0, 0, SW, H); return; }   // tools/efb_wall.py; its own green until it is loaded
  if (k == 4) { grad_rect(0, 0, SW, H, rgb(0x1F3B2D), rgb(0x10201A)); q_logo(SW - 196, 70, 120, alpha(T.lime, 0.16f)); text(SW - 136, 222, "tcplanes", 22, alpha(T.paper, 0.35f), C, true); return; }
  static const unsigned K[4][5] = {{0x0B1711, 0x24493A, 0x5E8C6C, 0x1A3327, 0x0C1913}, {0x02060A, 0x0A1620, 0x1C3442, 0x0A1410, 0x040A08},
                                   {0x3B7FC4, 0x8CC1E8, 0xDCEBF2, 0x4F7A45, 0x2E4A2A}};
  const unsigned *q = K[k == 2 ? 1 : k == 3 ? 2 : 0];
  const Col top = rgb(q[0]), mid = rgb(q[1]), horiz = rgb(q[2]), g0 = rgb(q[3]), g1 = rgb(q[4]);
  grad_rect(0, 0, SW, hz * 0.7f + 1, top, mid);
  grad_rect(0, hz * 0.7f, SW, hz * 0.3f + 1, mid, horiz);
  grad_rect(0, hz, SW, H - hz, g0, g1);
  rect(0, hz - 14, SW, 12, alpha(T.lime, 0.06f));
  rect(0, hz - 2, SW, 3, alpha(T.lime, 0.55f));
  const float vx = SW * 0.58f;
  const float rw[8] = {vx - 8, hz + 1, vx + 8, hz + 1, vx + 520, H, vx - 520, H};
  poly(rw, 4, rgb(0x22302A));
  // edges, centreline dashes, threshold bars: one fill call
  batch_begin(Col{0, 0, 0, 0}, 0, alpha(T.paper, 0.55f));
  b_quad_line(vx - 8, hz + 1, vx - 520, H, 3);
  b_quad_line(vx + 8, hz + 1, vx + 520, H, 3);
  for (int i = 0; i < 7; i++) {
    const float t0 = 0.08f + i * 0.13f, t1 = t0 + 0.06f;
    b_quad_line(vx, hz + (H - hz) * t0 * t0, vx, hz + (H - hz) * t1 * t1, 2 + 6 * t0);
  }
  {
    const float ya = H - 150, yb = H - 96;
    auto hw = [&](float yy) { return 8 + 512 * (yy - hz) / (H - hz); };
    for (int k = 0; k < 12; k++) {
      const float u0 = (k < 6 ? -0.88f + k * 0.12f : 0.16f + (k - 6) * 0.12f), u1 = u0 + 0.075f;
      const float q[8] = {vx + u0 * hw(ya), ya, vx + u1 * hw(ya), ya, vx + u1 * hw(yb), yb, vx + u0 * hw(yb), yb};
      b_poly(q, 4);
    }
  }
  batch_end();
  // edge lights: one fill call
  batch_begin(Col{0, 0, 0, 0}, 0, alpha(T.lime, 0.8f));
  for (int i = 0; i < 9; i++) {
    const float t = 0.2f + i * 0.09f, yy = hz + (H - hz) * t * t, half = 8 + 512 * t * t;
    b_dot(vx - half - 14, yy, 2 + 3 * t); b_dot(vx + half + 14, yy, 2 + 3 * t);
  }
  batch_end();
  q_logo(SW - 196, 70, 120, alpha(T.lime, 0.16f));
  text(SW - 136, 222, "tcplanes", 22, alpha(T.paper, 0.35f), C, true);
}
static void wallpaper() { wallpaper_k(SET.wallpaper, SW, SH); }
void wallpaper_draw(int k) { wallpaper_k(k, FW, FH); }

// ---- boot / shutdown ------------------------------------------------------------------------------------------------------------
static void spinner(float cx, float cy, float r, Col c) {
  const double t = now();
  for (int i = 0; i < 6; i++) { const float a = (float)(t * 4.2 - i * 0.42); circle(cx + std::cos(a) * r, cy + std::sin(a) * r, 3.2f - i * 0.3f, alpha(c, 1 - i * 0.14f)); }
}
static void draw_boot() {
  rect(0, 0, SW, SH, rgba(0, 0, 0));
  const double t = now() - SHL.boot_t;
  if (t < 0.4) return;
  const float s = 200;
  rrect(SW / 2 - s / 2, SH * 0.40f - s / 2, s, s, 36, T.forest);
  q_logo(SW / 2 - s * 0.36f, SH * 0.40f - s * 0.36f, s * 0.72f, T.lime);
  tc(SW / 2, SH * 0.40f + s / 2 + 44, DH8D_OS_NAME, 26, false, C, alpha(T.white, 0.8f));
  if (t > 0.8) spinner(SW / 2, SH * 0.74f, 22, T.white);
}
static void draw_shutdown() {
  rect(0, 0, SW, SH, T.forest);
  spinner(SW / 2 - 130, SH / 2, 18, T.white);
  tc(SW / 2 - 90, SH / 2, SHL.shut_kind == 2 ? "Restarting" : "Shutting down", 28, false, L, T.white);
}

// ---- desktop icons ------------------------------------------------------------------------------------------------------------------
static void draw_desktop_icons() {   // drawn in passes so same-colour parts share one render call
  layer(LY_DESK);
  const float cw = 132, ch = 128;
  struct Item { int kind, page; float x, y; const char *title; };   // kind 0 app, 2 theme (no recycle bin)
  // Rows from the top left, left to right, with a blank row between groups. 7 rows fit; this layout uses 5.
  static const int R1[] = {-1, P_SET, P_THR};
  static const int R2[] = {P_FAIL, P_SYS, P_CALC, P_GROUND};
  static const int R3[] = {P_SB, P_LOAD, P_PERF, P_KNEE, P_CLIST, P_CHARTS};
  static const int *const GROUPS[] = {R1, R2, R3};
  static const int GN[] = {3, 4, 6};
  Item it[24]; int n = 0;
  int grid_row = 0;
  for (int g = 0; g < 3; g++) {
    if (g) grid_row++;   // blank row between groups
    int col = 0;
    for (int i = 0; i < GN[g]; i++) {
      const int p = GROUPS[g][i];
      if (p < 0) {
        it[n++] = {2, 0, 10 + col * cw, 12 + grid_row * ch, SET.dark ? "Light mode" : "Dark mode"};
        col++;
        continue;
      }
      const App *a = app_of(p);
      if (!a || !app_shown(*a)) continue;
      it[n++] = {0, p, 10 + col * cw, 12 + grid_row * ch, page_title(p)};
      col++;
    }
    grid_row++;
  }
  // selection, special items
  for (int k = 0; k < n; k++) {
    const Item &e = it[k];
    if (SHL.desk_sel == k + 1) { rect(e.x + 4, e.y, cw - 8, ch - 6, rgba(0.6f, 0.8f, 1, 0.25f)); rframe(e.x + 4, e.y, cw - 8, ch - 6, 0, rgba(0.6f, 0.8f, 1, 0.5f), 1); }
    if (e.kind == 2) {
      const float cx = e.x + cw / 2, cy = e.y + 42;
      circle(cx, cy, 31, rgba(0.12f, 0.12f, 0.14f));
      batch_begin(rgba(1, 1, 1, 0.9f), 3, rgba(0.98f, 0.98f, 0.98f));
      const float q1[8] = {cx, cy - 31, cx + 22, cy - 22, cx + 31, cy, cx, cy};
      const float q2[8] = {cx, cy, cx + 31, cy, cx + 22, cy + 22, cx, cy + 31};
      b_poly(q1, 4); b_poly(q2, 4); b_circle(cx, cy, 33);
      batch_end();
    }
  }
  // app icons
  int pg[24]; float xs[24], ys[24]; int na = 0;
  for (int k = 0; k < n; k++) if (it[k].kind == 0) { pg[na] = it[k].page; xs[na] = it[k].x + 30; ys[na] = it[k].y + 6; na++; }
  icons_draw(pg, xs, ys, na, 72);
  // shortcut badges: one fill + one stroke call
  batch_begin(rgb(0x0063B1), glyph_lw(22), T.white);
  for (int i = 0; i < na; i++) glyph(G_SHORTCUT, xs[i], ys[i] + 50, 22, rgb(0x0063B1));
  batch_end();
  // label pills: one call, then the label text
  char ln[24][2][96]; int nls[24]; float lsz[24];
  batch_begin(Col{0, 0, 0, 0}, 0, rgba(0, 0, 0, 0.55f));
  for (int k = 0; k < n; k++) {
    float tw = 0;
    for (lsz[k] = 18;; lsz[k] -= 1) {
      nls[k] = wrap(it[k].title, lsz[k], cw - 4, ln[k], 2);
      tw = 0; bool cut = nls[k] > 0 && std::strstr(ln[k][nls[k] - 1], "...");
      for (int q = 0; q < nls[k]; q++) { const float lw = text_w(ln[k][q], lsz[k]); tw = fmaxf(tw, lw); cut = cut || lw > cw - 4; }
      if (!cut || lsz[k] <= 14) break;
    }
    if (nls[k] > 0) { const float pw = fminf(cw - 2, tw + 14); b_rrect(it[k].x + cw / 2 - pw / 2, it[k].y + 80, pw, nls[k] * 21 + 3, 6); }
  }
  batch_end();
  for (int k = 0; k < n; k++) for (int q = 0; q < nls[k]; q++) tc(it[k].x + cw / 2, it[k].y + 92 + q * 21, ln[k][q], lsz[k], false, C, T.white);
  for (int k = 0; k < n; k++) {
    const Item &e = it[k];
    if (hit(e.x, e.y, cw, ch - 4, e.title)) {
      SHL.desk_sel = k + 1;
      if (e.kind == 2) { SET.dark = !SET.dark; save_settings(); }
      else win_open(e.page);
    }
  }
}

// ---- windows ---------------------------------------------------------------------------------------------------------------------
static float APP_CLIENT[4] = {0, 64, FW, FH - 124};
void app_client(float &x, float &y, float &w, float &h) { x = APP_CLIENT[0]; y = APP_CLIENT[1]; w = APP_CLIENT[2]; h = APP_CLIENT[3]; }
static void draw_window(int p, bool focused) {
  float x, y, w, h;
  win_rect(p, x, y, w, h);
  const bool maxed = W[p].max != 0;
  layer(LY_WIN + p);
  view_reset(); base_clip(0, 0, 0, 0);
  if (!maxed) shadow(x, y, w, h, 0, focused ? 2.2f : 1.2f);
  rect(x, y, w, h, T.win_bg);
  rect(x, y, w, TITLE_H, focused ? T.title : T.title_in);
  app_icon(p, x + 12, y + 9, 28);
  const Col tcol = focused ? T.text : T.text3;
  const char *name = page_title(p);
  tc(x + 50, y + TITLE_H / 2, fit(name, 20, false, w - 50 - 3 * CAP_W), 20, false, L, tcol);
  char tag[64];
  static const char *const nm[3] = {"close", "max", "min"};
  bool dn[3];
  for (int k = 0; k < 3; k++) {
    const float bx = x + w - (k + 1) * CAP_W;
    dn[k] = pressing(bx, y, CAP_W, TITLE_H);
    if (dn[k]) rect(bx, y, CAP_W, TITLE_H, k == 0 ? T.red : rgba(0, 0, 0, 0.12f));
  }
  batch_begin(tcol, glyph_lw(24), tcol);   // the three caption glyphs: one call
  for (int k = 0; k < 3; k++)
    glyph(k == 0 ? G_CLOSE : k == 1 ? (maxed ? G_RESTORE : G_MAX) : G_MIN, x + w - (k + 1) * CAP_W + 17, y + 11, 24, (dn[k] && k == 0) ? T.white : tcol);
  batch_end();
  for (int k = 0; k < 3; k++) {
    const float bx = x + w - (k + 1) * CAP_W;
    std::snprintf(tag, sizeof tag, "%s:%s", nm[k], name);
    if (hit(bx, y, CAP_W, TITLE_H, tag)) { if (k == 0) win_close(p); else if (k == 1) win_max(p, !maxed); else win_min(p); }
  }
  std::snprintf(tag, sizeof tag, "title:%s", name);
  if (hit(x, y, w - 3 * CAP_W, TITLE_H, tag) && !maxed) drag_start(1, p);
  if (!maxed) rframe(x, y, w, h, 0, focused ? alpha(T.sage, 0.95f) : rgba(0.6f, 0.6f, 0.6f, 0.6f), 1);
  // content: the app's 1536 x 960 design frame, letterboxed (top aligned, centred horizontally); upright the page may be higher (app_bottom)
  const float cx = x, cy = y + TITLE_H, cw = w, chh = h - TITLE_H;
  float fx, fw; app_frame(p, fx, fw);
  const float s = fminf(cw / fw, chh / (FH - 64));
  app_page(chh / s);
  APP_CLIENT[0] = cx; APP_CLIENT[1] = cy; APP_CLIENT[2] = cw; APP_CLIENT[3] = chh;
  base_clip(cx, cy, cw, chh);
  view(cx + (cw - fw * s) / 2 - fx * s, cy - 64 * s, s);
  rect(-FW, 64, 3 * FW, fmaxf(FH, app_bottom()), p == P_SYS ? st::K.bg : P().bg);   // letterbox in the app's own background (Systems is dark)
  draw_app(p);
  view_reset();
  base_clip(0, 0, 0, 0);
  if (!maxed) {   // resize grip on top of the content
    batch_begin(Col{0, 0, 0, 0}, 0, T.text3);
    for (int k = 0; k <= 2; k++) { b_rrect(x + w - 8 - k * 6, y + h - 8, 3, 3, 0); if (k > 0) b_rrect(x + w - 8, y + h - 8 - k * 6, 3, 3, 0); }
    batch_end();
    std::snprintf(tag, sizeof tag, "grip:%s", name);
    if (hit(x + w - 28, y + h - 28, 28, 28, tag)) drag_start(2, p);
  }
}

// ---- taskbar -----------------------------------------------------------------------------------------------------------------------
static void draw_taskbar() {
  layer(LY_TASKBAR);
  const float y = desk_h();
  rect(0, y, SW, TASKBAR_H, T.bar);
  rect(0, y, SW, 1, rgba(1, 1, 1, 0.06f));
  if (SHL.start) rect(0, y, 64, TASKBAR_H, T.bar_sel);
  q_logo(18, y + 16, 28, SHL.start ? T.lime : T.white);
  if (hit(0, y, 64, TASKBAR_H, "Start")) { SHL.start = !SHL.start; SHL.power = false; SHL.bright = SHL.vol = false; SHL.tview = false; }
  const bool wide = SW > 1200;
  const float sx = 64, sw = wide ? 300 : 54;
  if (wide) {
    rect(sx, y + 8, sw, TASKBAR_H - 16, rgba(0.95f, 0.95f, 0.95f, 0.95f));
    glyph(G_SEARCH, sx + 12, y + 18, 24, rgba(0.38f, 0.38f, 0.40f));
    tc(sx + 46, y + TASKBAR_H / 2, "Type here to search", 19, false, L, rgba(0.38f, 0.38f, 0.40f));
  } else glyph(G_SEARCH, sx + 14, y + 17, 26, T.white);
  if (hit(sx, y, sw, TASKBAR_H, "Search")) { SHL.start = true; SHL.power = false; SHL.bright = SHL.vol = false; SHL.tview = false; }
  const float tvx = sx + sw;
  if (SHL.tview) rect(tvx, y, 54, TASKBAR_H, T.bar_sel);
  if (hit(tvx, y, 54, TASKBAR_H, "Task View")) { SHL.tview = !SHL.tview; SHL.start = false; SHL.bright = SHL.vol = false; }
  // tray, right to left: show-desktop strip, notifications, clock, battery, brightness, sound, rotate
  float rx = SW - 10;
  rect(rx, y, 10, TASKBAR_H, rgba(1, 1, 1, 0.04f)); rect(rx, y + 12, 1, TASKBAR_H - 24, rgba(1, 1, 1, 0.25f));
  if (hit(rx, y, 10, TASKBAR_H, "< Home")) {   // show desktop
    for (int p = 1; p < P_COUNT; p++) if (W[p].st == 1) W[p].st = 2;
    SHL.start = SHL.tview = SHL.bright = SHL.vol = false;
  }
  rx -= 50;
  const float bell_x = rx;
  if (hit(rx, y, 50, TASKBAR_H, "Notifications") && !toast_recall()) toast(T_INFO, "No messages yet");   // the last message again
  rx -= 116;
  const double z = utc_sec();
  const int hh = (int)(z / 3600) % 24, mm = (int)(z / 60) % 60;
  char clk[16]; std::snprintf(clk, sizeof clk, "%d:%02d", hh, mm);
  tc(rx + 58, y + 19, clk, 18, false, C, T.white);
  tc(rx + 58, y + 41, "UTC", 16, false, C, T.white);
  rx -= 40;   // battery (the mounted tablet charges)
  const float batt_x = rx;
  rx -= 44;
  if (SHL.bright) rect(rx, y, 44, TASKBAR_H, T.bar_sel);
  const float sun_x = rx;
  if (hit(rx, y, 44, TASKBAR_H, "Brightness")) { SHL.bright = !SHL.bright; SHL.vol = SHL.start = SHL.tview = false; }
  rx -= 44;
  if (SHL.vol) rect(rx, y, 44, TASKBAR_H, T.bar_sel);
  const float vol_x = rx;
  { const int n = wheel(rx, y, 44, TASKBAR_H); if (n) { SET.vol_all = clamp(std::floor(SET.vol_all * 20 + 0.5 + n) / 20, 0, 1); save_settings(); } }
  if (hit(rx, y, 44, TASKBAR_H, "Volume")) { SHL.vol = !SHL.vol; SHL.bright = SHL.start = SHL.tview = false; }
  rx -= 44;
  const float turn_x = rx;
  if (pressing(rx, y, 44, TASKBAR_H)) rect(rx, y, 44, TASKBAR_H, T.bar_sel);
  if (hit(rx, y, 44, TASKBAR_H, "Rotate")) { SET.tab_up = !SET.tab_up; SHL.vol = SHL.bright = SHL.start = SHL.tview = false; save_settings(); }   // efb_core.cpp moves the tablet
  // white tray glyphs: one call
  batch_begin(T.white, glyph_lw(28), T.white);
  glyph(G_TASK, tvx + 13, y + 16, 28, T.white);
  glyph(G_BELL, bell_x + 11, y + 16, 28, T.white);
  glyph(G_BATT, batt_x + 4, y + 16, 28, T.white);
  glyph(G_SUN, sun_x + 8, y + 16, 28, T.white);
  glyph(SET.vol_all > 0 ? G_VOLUME : G_MUTE, vol_x + 8, y + 16, 28, T.white);
  glyph(SET.tab_up ? G_TURN_DN : G_TURN_UP, turn_x + 8, y + 16, 28, T.white);
  batch_end();
  glyph(G_PLUG, batt_x + 26, y + 32, 14, T.lime);
  // app buttons: one fixed slot per place that fits. An empty slot stays blank and keeps its place.
  const int foc = win_focused();
  const float bx0 = tvx + 54 + 4;
  const float bw = fminf(62, std::floor((rx - bx0 - 4) / TASK_SLOT_N));
  int pg[TASK_SLOT_N]; float xs[TASK_SLOT_N], ys[TASK_SLOT_N]; int slot_of[TASK_SLOT_N]; int n = 0;
  for (int k = 0; k < TASK_SLOT_N; k++) {
    const int p = SET.task_slot[k];
    const App *a = app_of(p);
    if (!a || !app_shown(*a)) continue;
    const float bx = bx0 + k * bw;
    if (W[p].st == 1 && foc == p) rect(bx, y, bw, TASKBAR_H, T.bar_sel);
    pg[n] = p; xs[n] = bx + (bw - 32) / 2; ys[n] = y + 14; slot_of[n] = k; n++;
  }
  icons_draw(pg, xs, ys, n, 32);
  for (int pass = 0; pass < 2; pass++) {   // running indicators: focused (lime) / other (grey), one call each
    batch_begin(Col{0, 0, 0, 0}, 0, pass ? T.lime : rgba(0.7f, 0.7f, 0.72f));
    for (int i = 0; i < n; i++) {
      const int st = W[pg[i]].st;
      const bool f = foc == pg[i] && st == 1;
      if (st != 0 && f == (pass == 1)) b_rrect(bx0 + slot_of[i] * bw + 6, y + TASKBAR_H - 4, bw - 12, 3, 0);
    }
    batch_end();
  }
  for (int i = 0; i < n; i++) {
    char tag[64]; std::snprintf(tag, sizeof tag, "task:%s", page_title(pg[i]));
    if (hit(bx0 + slot_of[i] * bw, y, bw, TASKBAR_H, tag)) win_taskbar(pg[i]);
  }
}

// ---- Start menu --------------------------------------------------------------------------------------------------------------------
static void power_do(int k) {
  SHL.power = false; SHL.start = false;
  if (k == 0) { SCREEN_ON = false; g_was_off = false; }   // sleep: a tap wakes straight to the desktop
  else { SHL.shut_kind = k == 1 ? 1 : 2; SHL.shut_t = now(); }
}
static void draw_start() {
  float x, y, w, h;
  start_rect(x, y, w, h);
  layer(LY_DISMISS);
  if (hit(0, 0, SW, desk_h(), "dismiss")) { SHL.start = false; SHL.power = false; }
  layer(LY_START);
  rect(x, y, w, h, T.start_bg);
  static const int RG[3] = {G_POWER, G_SET, G_USER};
  static const char *const RT[3] = {"Power", "rail:Settings", "rail:Route"};
  batch_begin(T.white, glyph_lw(28), T.white);   // rail glyphs: one call
  for (int k = 0; k < 3; k++) glyph(RG[k], x + 14, y + h - 4 - 56 * (k + 1) + 14, 28, T.white);
  batch_end();
  for (int k = 0; k < 3; k++) {
    const float ry = y + h - 4 - 56 * (k + 1);
    if (hit(x, ry, 56, 56, RT[k])) { if (k == 0) SHL.power = !SHL.power; else win_open(k == 1 ? P_SET : P_SB); }
  }
  q_logo(x + 14, y + 16, 28, T.lime);
  const float lx = x + 64;
  float ly = y + 18;
  tc(lx + 10, ly + 14, "Apps", 18, true, L, T.white);
  ly += 36;
  int sorted[32], n = 0;
  for (int i = 0; i < NAPP; i++) if (app_shown(APPS[i])) sorted[n++] = APPS[i].page;
  for (int a = 1; a < n; a++) { int v = sorted[a], b = a - 1; while (b >= 0 && std::strcmp(page_title(sorted[b]), page_title(v)) > 0) { sorted[b + 1] = sorted[b]; b--; } sorted[b + 1] = v; }
  int nh = 0;
  for (int k = 0; k < n; k++) if (k == 0 || page_title(sorted[k])[0] != page_title(sorted[k - 1])[0]) nh++;
  const float lw = 300, sq = fminf(1.f, (y + h - 8 - ly) / (nh * 36.f + n * 50.f)), hs = 36 * sq, is = 50 * sq, ics = fminf(36, is - 4);
  float rowy[32], ixs[32], iys[32];
  for (int k = 0; k < n; k++) {   // layout + headers
    const char *t = page_title(sorted[k]);
    if (k == 0 || t[0] != page_title(sorted[k - 1])[0]) { const char l[2] = {t[0], 0}; tc(lx + 16, ly + hs / 2, l, 18, false, L, T.white); ly += hs; }
    rowy[k] = ly; ixs[k] = lx + 8 + (36 - ics) / 2; iys[k] = ly + is / 2 - ics / 2 - 1;
    if (pressing(lx, ly, lw, is - 2)) rect(lx, ly, lw, is - 2, rgba(1, 1, 1, 0.08f));
    ly += is;
  }
  icons_draw(sorted, ixs, iys, n, ics);
  for (int k = 0; k < n; k++) {
    const char *t = page_title(sorted[k]);
    float sz = 19; while (sz > 14 && text_w(t, sz) > lw - 62) sz -= 0.5f;   // a long name a little smaller, before it is cut
    tc(lx + 56, rowy[k] + is / 2 - 1, fit(t, sz, false, lw - 60), sz, false, L, T.white);
    char tag[64]; std::snprintf(tag, sizeof tag, "start:%s", t);
    if (hit(lx, rowy[k], lw, is - 2, tag)) win_open(sorted[k]);
  }
  const float tx0 = x + 64 + lw + 14, ty0 = y + 18;
  tc(tx0 + 4, ty0 + 14, "DH8D-fs", 18, true, L, T.white);
  static const int TILES[] = {P_SB, P_LOAD, P_PERF, P_GROUND, P_KNEE, P_CLIST, P_CALC, P_FAIL, P_SYS, P_CHARTS, P_THR, P_SET};
  const float ts = 160, gap = 8, th = ts * 0.62f;
  int tp[16]; float tx[16], ty[16]; int nt = 0;
  for (int p : TILES) {
    const App *a = app_of(p);
    if (!a || !app_shown(*a) || app_disabled(p)) continue;
    const int k = nt;
    const float xx = tx0 + (k % 2) * (ts + gap), yy = ty0 + 36 + (k / 2) * (th + gap);
    if (yy + th >= y + h - 8) continue;
    tp[nt] = p; tx[nt] = xx; ty[nt] = yy; nt++;
  }
  batch_begin(Col{0, 0, 0, 0}, 0, T.sage);   // tile faces: one call (a pressed tile darker on top)
  for (int k = 0; k < nt; k++) b_rrect(tx[k], ty[k], ts, th, 0);
  batch_end();
  for (int k = 0; k < nt; k++) if (pressing(tx[k], ty[k], ts, th)) rect(tx[k], ty[k], ts, th, mul(T.sage, 0.8f));
  batch_begin(T.white, glyph_lw(40), T.white);   // tile glyphs: one call
  for (int k = 0; k < nt; k++) glyph(app_of(tp[k])->gl, tx[k] + ts / 2 - 20, ty[k] + 12, 40, T.white);
  batch_end();
  for (int k = 0; k < nt; k++) {
    char ln[2][96]; const int nl = wrap(page_title(tp[k]), 16, ts - 18, ln, 2);
    for (int q = 0; q < nl; q++) tc(tx[k] + 10, ty[k] + th - 16 - (nl - 1 - q) * 18, ln[q], 16, false, L, T.white);
    char tag[64]; std::snprintf(tag, sizeof tag, "tile:%s", page_title(tp[k]));
    if (hit(tx[k], ty[k], ts, th, tag)) win_open(tp[k]);
  }
  hit(x, y, w, h, "start:bg");   // swallows taps on the empty parts of the menu
  if (SHL.power) {   // own layer: the list rows under the popup take no tap
    layer(LY_POWER);
    float px, py, pw, ph;
    power_rect(px, py, pw, ph);
    shadow(px, py, pw, ph, 0, 2);
    const Col pbg = rgba(0.17f, 0.17f, 0.18f);
    rect(px, py, pw, ph, pbg);
    static const int G3[3] = {G_MOON, G_POWER, G_RESTART};
    static const char *const T3[3] = {"Sleep", "Shut down", "Restart"};
    for (int i = 0; i < 3; i++) {
      const float iy = py + 6 + i * 52;
      const bool dn = pressing(px, iy, pw, 52);
      if (dn) rect(px, iy, pw, 52, rgba(1, 1, 1, 0.08f));
      glyph(G3[i], px + 16, iy + 12, 26, T.white, dn ? rgba(0.25f, 0.25f, 0.26f) : pbg);
      tc(px + 56, iy + 26, T3[i], 19, false, L, T.white);
      if (hit(px, iy, pw, 52, T3[i])) power_do(i);
    }
    hit(px, py, pw, ph, "power:bg");
  }
}

static void draw_brightness() {
  layer(LY_DISMISS);
  if (hit(0, 0, SW, desk_h(), "dismiss")) SHL.bright = SHL.vol = false;
  float x, y, w, h;
  fly_rect(x, y, w, h);
  layer(LY_FLY);
  shadow(x, y, w, h, 0, 2);
  const Col fbg = rgba(0.15f, 0.15f, 0.16f, 0.98f);
  rect(x, y, w, h, fbg);
  tc(x + 20, y + 30, "Brightness", 20, false, L, T.white);
  char b[16]; std::snprintf(b, sizeof b, "%d %%", (int)std::floor(bright_eff() * 100 + 0.5));
  tc(x + w - 20, y + 30, b, 20, false, R, T.white);
  glyph(G_SUN, x + 18, y + 78, 30, T.white);
  const float sx = x + 64, sw = w - 90, f = (float)((bright_eff() - 0.05) / 0.95);
  rrect(sx, y + 90, sw, 6, 3, rgba(0.5f, 0.5f, 0.52f)); rrect(sx, y + 90, sw * f, 6, 3, T.lime);
  circle(sx + sw * f, y + 93, 12, T.lime); circle(sx + sw * f, y + 93, 5, T.forest);
  const bool tp = hit(sx - 16, y + 62, sw + 32, 60, "fly:brightness");
  if (tp || pressing(sx - 30, y + 40, sw + 60, 100)) {
    const float px = tp ? INP.tx : INP.hx;
    const double nv = 0.05 + 0.95 * fmax(0, fmin(1, (px - sx) / sw));
    if (std::fabs(nv - SET.bright) > 1e-4 || SET.bright_auto) { SET.bright = nv; SET.bright_auto = 0; save_settings(); }   // moving it ends auto
  }
  const float yy = y + 142;
  rect(x + 16, yy - 6, w - 32, 1, rgba(1, 1, 1, 0.10f));
  glyph(G_MOON, x + 18, yy + 10, 26, T.white, fbg);
  tc(x + 58, yy + 23, "Dark mode", 18, false, L, T.white);
  const float tx = x + w - 76, ty = yy + 11;
  if (SET.dark) { rrect(tx, ty, 50, 24, 12, T.lime); circle(tx + 38, ty + 12, 6, T.forest); }
  else { rframe(tx, ty, 50, 24, 12, T.white, 2); circle(tx + 12, ty + 12, 6, T.white); }
  if (hit(x + 10, yy - 4, w - 20, 54, "fly:Dark mode")) { SET.dark = !SET.dark; save_settings(); }
  hit(x, y, w, h, "fly:bg");
}

// ---- volume flyout: overall / engines / environment, each with a mute speaker, and the way to Settings > Sound -------------------------
static void vol_step(double &v, int n) {   // mouse wheel: 5 % per click
  if (n) { v = clamp(std::floor(v * 20 + 0.5 + n) / 20, 0, 1); save_settings(); }
}
static float vol_row(float x, float y, float w, const char *name, const char *tag, double &v, double &back) {
  const Col fbg = rgba(0.15f, 0.15f, 0.16f, 0.98f);
  char b[16], t[40];
  tc(x + 64, y + 14, name, 18, false, L, T.white);
  std::snprintf(b, sizeof b, "%d %%", (int)std::floor(v * 100 + 0.5));
  tc(x + w - 20, y + 14, b, 18, false, R, T.white);
  glyph(v > 0 ? G_VOLUME : G_MUTE, x + 18, y + 24, 30, T.white, fbg);
  std::snprintf(t, sizeof t, "mute:%s", tag);
  if (hit(x + 8, y + 14, 46, 50, t)) { if (v > 0) { back = v; v = 0; } else v = back > 0 ? back : 1; save_settings(); }
  const float sx = x + 64, sw = w - 90, f = (float)v;
  rrect(sx, y + 41, sw, 6, 3, rgba(0.5f, 0.5f, 0.52f)); rrect(sx, y + 41, sw * f, 6, 3, T.lime);
  circle(sx + sw * f, y + 44, 12, T.lime); circle(sx + sw * f, y + 44, 5, T.forest);
  std::snprintf(t, sizeof t, "vol:%s", tag);
  const bool tp = hit(sx - 8, y + 26, sw + 24, 38, t);
  if (tp || pressing(sx - 8, y + 26, sw + 24, 38)) {
    const float px = tp ? INP.tx : INP.hx;
    const double nv = std::floor(fmax(0, fmin(1, (px - sx) / sw)) * 100 + 0.5) / 100;
    if (std::fabs(nv - v) > 1e-4) { v = nv; save_settings(); }
  }
  vol_step(v, wheel(x, y, w, 72));
  return y + 72;
}
static void draw_volume() {
  static double back[3] = {1, 1, 1};
  layer(LY_DISMISS);
  if (hit(0, 0, SW, desk_h(), "dismiss")) SHL.vol = false;
  float x, y, w, h;
  vol_rect(x, y, w, h);
  layer(LY_FLY);
  shadow(x, y, w, h, 0, 2);
  rect(x, y, w, h, rgba(0.15f, 0.15f, 0.16f, 0.98f));
  tc(x + 20, y + 28, "Sound", 20, false, L, T.white);
  float yy = y + 50;
  yy = vol_row(x, yy, w, "Volume", "all", SET.vol_all, back[0]);
  yy = vol_row(x, yy, w, "Engine sounds", "engines", SET.vol_eng, back[1]);
  yy = vol_row(x, yy, w, "Environment sounds", "environment", SET.vol_env, back[2]);
  rect(x + 16, yy + 2, w - 32, 1, rgba(1, 1, 1, 0.10f));
  tc(x + 20, yy + 29, "Sound settings", 18, false, L, T.lime);
  if (hit(x + 10, yy + 6, w - 20, 46, "vol:settings")) { app_tab(P_SET, SET_TAB_SOUND); win_open(P_SET); }
  hit(x, y, w, h, "fly:bg");
}

// ---- Task View --------------------------------------------------------------------------------------------------------------------------
static void draw_task_view() {
  layer(LY_TASKVIEW);
  rect(0, 0, SW, desk_h(), rgba(0.05f, 0.05f, 0.06f, 0.88f));
  int list[P_COUNT], n = 0;
  for (int i = 0; i < NAPP; i++) if (W[APPS[i].page].st != 0 && app_shown(APPS[i])) list[n++] = APPS[i].page;
  const int cols = n < 4 ? (n ? n : 1) : 4;
  const float cw = fminf(330, (SW - 80) / cols - 24), chh = cw * 0.66f;
  const int rows = (n + cols - 1) / cols;
  const float y0 = fmaxf(40, (desk_h() - rows * (chh + 70)) / 2);
  for (int k = 0; k < n; k++) {
    const int p = list[k], col = k % cols, rw = k / cols;
    const float x = (SW - cols * (cw + 24)) / 2 + 12 + col * (cw + 24), y = y0 + rw * (chh + 70);
    app_icon(p, x, y, 30);
    tc(x + 40, y + 15, fit(page_title(p), 19, false, cw - 80), 19, false, L, T.white);
    glyph(G_CLOSE, x + cw - 34, y + 2, 28, T.white);
    char tag[64]; std::snprintf(tag, sizeof tag, "tvclose:%s", page_title(p));
    if (hit(x + cw - 40, y, 40, 34, tag)) { win_close(p); continue; }
    shadow(x, y + 40, cw, chh, 0, 2);
    rect(x, y + 40, cw, chh, T.win_bg);
    rect(x, y + 40, cw, 26, T.title);
    app_icon(p, x + cw / 2 - chh * 0.22f, y + 40 + chh * 0.25f, chh * 0.44f);
    std::snprintf(tag, sizeof tag, "tv:%s", page_title(p));
    if (hit(x, y + 36, cw, chh + 4, tag)) { SHL.tview = false; W[p].st = 1; win_front(p); }
  }
  if (!n) tc(SW / 2, desk_h() / 2, "No open apps", 24, false, C, T.white);
  if (hit(0, 0, SW, desk_h(), "tv:bg")) SHL.tview = false;
}

static void toast_close(int k) { for (int i = k + 1; i < TOAST_N; i++) TOASTS[i - 1] = TOASTS[i]; if (TOAST_N > 0) TOAST_N--; }
static void draw_toasts() {
  layer(LY_TOAST);
  float tr[3][4];
  toast_rects(tr);
  for (int k = TOAST_N - 1; k >= 0; k--) {
    const float x = tr[k][0], y = tr[k][1], w = tr[k][2], h = tr[k][3];
    const Toast &t = TOASTS[k];
    shadow(x, y, w, h, 2, 1.4f);
    rect(x, y, w, h, rgba(0.17f, 0.17f, 0.18f, 0.97f));
    const Col kc = t.kind == T_OK ? rgb(0x0F8C33) : t.kind == T_WARN ? rgb(0xC77C02) : T.sage;
    rrect(x + 16, y + 18, 40, 40, 4, kc);
    glyph(t.kind == T_OK ? G_CHECK : t.kind == T_WARN ? G_WARN : G_INFO, x + 22, y + 24, 28, T.white);
    tc(x + 72, y + 30, t.kind == T_OK ? "Done" : t.kind == T_WARN ? "Attention" : "DH8D-fs EFB", 21, true, L, T.white);
    char ln[3][96];
    const int nl = wrap(t.msg, 18, w - 90, ln, 3);
    for (int q = 0; q < nl; q++) tc(x + 72, y + 34 + (q + 1) * 23, ln[q], 18, false, L, rgba(0.8f, 0.8f, 0.82f));
    float cx, cy, cs;
    toast_x(tr[k], cx, cy, cs);
    if (pressing(cx, cy, cs, cs)) rrect(cx, cy, cs, cs, 4, rgba(1, 1, 1, 0.12f));
    glyph(G_CLOSE, cx + 11, cy + 11, 18, rgba(0.85f, 0.85f, 0.87f));
    if (hit(cx, cy, cs, cs, "toast:close")) { toast_close(k); break; }
  }
}

// ---- frame ----------------------------------------------------------------------------------------------------------------------------
void shell_draw() {
  view_reset(); base_clip(0, 0, 0, 0);
  if (!SCREEN_ON) {
    layer(LY_OFF);
    rect(0, 0, SW, SH, rgba(0, 0, 0));
    if (hit(0, 0, SW, SH, "wake")) { SCREEN_ON = true; if (g_was_off) { g_was_off = false; SHL.boot_t = now(); } }
    PAGE = P_HOME;
    return;
  }
  if (shutting()) {
    layer(LY_BOOT);
    draw_shutdown();
    if (now() - SHL.shut_t > 1.6) {
      if (SHL.shut_kind == 2) SHL.boot_t = now();
      else { SCREEN_ON = false; g_was_off = true; }
      SHL.shut_kind = 0;
      for (int p = 1; p < P_COUNT; p++) W[p].st = 0;   // shut down / restart closes the apps (sleep keeps them)
      SHL.desk_sel = 0;
    }
    return;
  }
  if (booting()) { layer(LY_BOOT); draw_boot(); return; }
  int order[P_COUNT];
  const int n = win_order(order);
  const int foc = n ? order[n - 1] : 0;
  PAGE = foc ? foc : P_HOME;
  int first = -1;
  for (int k = n - 1; k >= 0; k--) if (W[order[k]].max) { first = k; break; }
  if (first < 0) {
    layer(LY_DESK);
    wallpaper();
    draw_desktop_icons();
    if (hit(0, 0, SW, desk_h(), "desk")) SHL.desk_sel = 0;   // after the icons: the first widget drawn takes a tap
    first = 0;
  }
  for (int k = first; k < n; k++) {
    // a window wholly inside one window above it is not drawn (windows opened from the desktop share the cascade spot)
    float x, y, w, h, X, Y, Wd, Hd;
    win_rect(order[k], x, y, w, h);
    bool hidden = false;
    for (int j = k + 1; j < n && !hidden; j++) { win_rect(order[j], X, Y, Wd, Hd); hidden = X <= x && Y <= y && X + Wd >= x + w && Y + Hd >= y + h; }
    if (!hidden) draw_window(order[k], order[k] == foc && !SHL.start);
  }
  view_reset(); base_clip(0, 0, 0, 0);
  if (SHL.tview) draw_task_view();
  if (SHL.start) draw_start();
  if (SHL.bright) draw_brightness();
  if (SHL.vol) draw_volume();
  draw_taskbar();
  draw_toasts();
}

#ifdef DH8D_EFB_SMOKE
void shell_dump() {
  for (int p = 1; p < P_COUNT; p++) {
    if (!W[p].st) continue;
    float x, y, w, h; win_rect(p, x, y, w, h);
    dh8::log("EFBWIN|%d|%s|%d|%d|%d|%.0f|%.0f|%.0f|%.0f", p, page_title(p), W[p].st, W[p].z, W[p].max, x, y, w, h);
  }
  { float tr[3][4]; toast_rects(tr); for (int k = 0; k < TOAST_N; k++) dh8::log("EFBTOAST|%d|%.0f|%.0f|%.0f|%.0f", k, tr[k][0], tr[k][1], tr[k][2], tr[k][3]); }
  dh8::log("EFBSHELL|start=%d|power=%d|bright=%d|vol=%d|tview=%d|toasts=%d|focus=%d|boot=%d|dark=%d|lum=%.2f|eff=%.3f|tab=%d|gtab=%d|sbtab=%d|acc=%d|wall=%d|bauto=%d|sscr=%.1f|gscr=%.1f",
            SHL.start, SHL.power, SHL.bright, SHL.vol, SHL.tview, TOAST_N, win_focused(), booting() || shutting() ? 1 : 0, SET.dark, SET.bright, bright_eff(),
            TAB[P_SET], TAB[P_GROUND], TAB[P_SB], (int)(P().accent.r * 255 + 0.5) * 65536 + (int)(P().accent.g * 255 + 0.5) * 256 + (int)(P().accent.b * 255 + 0.5),
            SET.wallpaper, SET.bright_auto, settings_scroll(), state_scroll());
}
#endif

}  // namespace efb
}  // namespace dh8d
