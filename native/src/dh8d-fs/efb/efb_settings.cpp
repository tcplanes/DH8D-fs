#include <cmath>
#include <cstdarg>
#include <cstdio>
#include <cstring>
#include "efb.h"
#include "../snddbg.h"
#include "../rec.h"
#include "../covers.h"
#include "../cabin.h"
#include "../../sys/avx/fms_ctx.h"
#include "../../core/core_int.h"
#include "../walk.h"

namespace dh8d {
namespace efb {
using namespace ui;

static float g_cx = 0, g_cy = 0, g_tw = FW, g_th = FH - 64;
float tu_begin(float *h) {
  app_client(g_cx, g_cy, g_tw, g_th);
  view(g_cx, g_cy, 1);
  if (h) *h = g_th;
  return g_tw;
}
static void tu_view() { view(g_cx, g_cy, 1); }
void below_tabs() {   // the app's 1536 x 960 design frame under the 57 px tab strip, letterboxed like a window (shell draw_window)
  const float ch = fmaxf(1, g_th - 57), s2 = fminf(g_tw / FW, ch / (FH - 64));
  app_page(ch / s2);
  view(g_cx + (g_tw - FW * s2) / 2, g_cy + 57 - 64 * s2, s2);
}
static float tu_scale() { return 1; }

struct SP { Col text, text2, text3, nav, line, line2, field, field_line, btn, btn_dn, btn_off, panel, accent, on_acc, green, amber, warn_bg, track; };
static Col rgbaf(float r, float g, float b, float a = 1) { return Col{r, g, b, a}; }
static Col withA(Col c, float a) { return Col{c.r, c.g, c.b, a}; }
static const SP &sp() {
  static SP c;
  const bool d = SET.dark != 0;
  if (d) {
    c.text = rgbaf(0.95f, 0.95f, 0.95f); c.text2 = rgbaf(0.76f, 0.76f, 0.78f); c.text3 = rgbaf(0.56f, 0.56f, 0.59f);
    c.nav = rgbaf(0.15f, 0.15f, 0.16f); c.line = rgbaf(0.30f, 0.30f, 0.32f); c.line2 = rgbaf(0.24f, 0.24f, 0.26f);
    c.field = rgbaf(0.12f, 0.12f, 0.13f); c.field_line = rgbaf(0.55f, 0.55f, 0.58f); c.btn = rgbaf(0.26f, 0.26f, 0.28f);
    c.btn_dn = rgbaf(0.34f, 0.34f, 0.36f); c.btn_off = rgbaf(0.20f, 0.20f, 0.21f); c.panel = rgbaf(0.17f, 0.17f, 0.18f);
    c.warn_bg = rgbaf(0.30f, 0.24f, 0.08f); c.track = rgbaf(0.30f, 0.30f, 0.32f);
  } else {
    c.text = rgbaf(0.11f, 0.11f, 0.11f); c.text2 = rgbaf(0.38f, 0.38f, 0.40f); c.text3 = rgbaf(0.58f, 0.58f, 0.60f);
    c.nav = rgbaf(0.93f, 0.93f, 0.94f); c.line = rgbaf(0.86f, 0.86f, 0.87f); c.line2 = rgbaf(0.92f, 0.92f, 0.93f);
    c.field = rgbaf(1, 1, 1); c.field_line = rgbaf(0.55f, 0.55f, 0.57f); c.btn = rgbaf(0.90f, 0.90f, 0.91f);
    c.btn_dn = rgbaf(0.80f, 0.80f, 0.82f); c.btn_off = rgbaf(0.93f, 0.93f, 0.94f); c.panel = rgbaf(1, 1, 1);
    c.warn_bg = rgbaf(1.0f, 0.95f, 0.82f); c.track = rgbaf(0.90f, 0.90f, 0.92f);
  }
  c.accent = P().accent; c.on_acc = P().accent_txt;
  c.green = d ? rgbaf(0.40f, 0.80f, 0.47f) : rgbaf(0.06f, 0.55f, 0.20f);
  c.amber = d ? rgbaf(0.95f, 0.70f, 0.25f) : rgbaf(0.72f, 0.45f, 0.05f);
  return c;
}

// ---- text helpers (y = vertical centre) -------------------------------------------------------------------------------------
static float tw(const char *s, float size, bool bold) { return bold ? text_wb(s, size) : text_w(s, size); }
static void T(float x, float cy, const char *s, float size, bool bold, int align, Col c) { text(x, cy + size * 0.36f, s, size, c, align, bold); }
static const char *fit(const char *s, float size, bool bold, float w) {
  static char b[8][200]; static int k = 0;
  char *o = b[k++ & 7];
  std::snprintf(o, 200, "%s", s ? s : "");
  if (tw(o, size, bold) <= w) return o;
  int n = (int)std::strlen(o);
  while (n > 1) {
    n--;
    while (n > 0 && ((unsigned char)o[n] & 0xC0) == 0x80) n--;
    std::snprintf(o + n, 200 - n, "...");
    if (tw(o, size, bold) <= w) return o;
  }
  return o;
}
struct Lines { int n; char s[12][200]; };
static void wrap(const char *s, float size, bool bold, float w, Lines &L, int max = 12) {
  L.n = 0;
  if (!s) return;
  while (*s && L.n < max) {
    int len = 0, cut = 0;
    for (;;) {
      while (s[len] && s[len] != ' ') len++;
      char tmp[200]; std::snprintf(tmp, sizeof tmp, "%.*s", len < 199 ? len : 199, s);
      if (cut && tw(tmp, size, bold) > w) break;
      cut = len;
      if (!s[len] || len >= 190) break;
      len++;
    }
    std::snprintf(L.s[L.n++], 200, "%.*s", cut < 199 ? cut : 199, s);
    s += cut; while (*s == ' ') s++;
  }
}
static const char *fmt(const char *f, ...) __attribute__((format(printf, 1, 2)));
static const char *fmt(const char *f, ...) {
  static char b[8][200]; static int k = 0;
  char *o = b[k++ & 7];
  va_list a; va_start(a, f); std::vsnprintf(o, 200, f, a); va_end(a);
  return o;
}

static void card_t(float x, float y, float w, float h, const char *title, const Col *tint = nullptr) {
  const SP &c = sp();
  rrect(x, y + 1, w, h, 8, Col{0, 0, 0, 0.06f});
  rrect(x, y, w, h, 8, tint ? *tint : c.panel);
  if (title) T(x + 18, y + 26, fit(title, 21, true, w - 36), 21, true, L, c.text);
}
static bool tbtn(float x, float y, float w, float h, const char *label, const char *tag, bool primary, bool dis, float size = 18, const Col *bg = nullptr,
                 const Col *outline = nullptr) {
  const SP &c = sp();
  Col b = primary ? c.accent : c.btn, f = primary ? c.on_acc : c.text;
  if (bg) { b = *bg; f = Col{1, 1, 1, 1}; }
  if (dis) { b = c.btn_off; f = c.text3; }
  else if (pressing(x, y, w, h)) b = primary ? Col{b.r * 0.85f, b.g * 0.85f, b.b * 0.85f, 1} : c.btn_dn;
  rrect(x, y, w, h, 4, b);
  if (outline) rframe(x + 1, y + 1, w - 2, h - 2, 4, *outline, 2);
  while (size > 14 && tw(label, size, primary) > w - 12) size -= 1;   // a long label ("Tap again to confirm") shrinks first
  T(x + w / 2, y + h / 2, fit(label, size, primary, w - 12), size, primary, C, f);
  if (dis) return false;
  return hit(x, y, w, h, tag ? tag : label);
}
static void tgl_draw(float x, float y, bool on, bool dis) {
  const SP &c = sp();
  if (on) { rrect(x, y, 50, 24, 12, dis ? c.text3 : c.accent); circle(x + 38, y + 12, 6, dis ? c.btn_off : c.on_acc); }
  else { rframe(x + 1, y + 1, 48, 22, 11, dis ? c.text3 : c.text, 2); circle(x + 12, y + 12, 6, dis ? c.text3 : c.text); }
}
static bool tgl(float x, float y, bool on, const char *label) {
  tgl_draw(x, y, on, false);
  char t[96]; std::snprintf(t, sizeof t, "toggle:%s", label);
  return hit(x - 6, y - 8, 62, 40, t);
}
static void na_hit(float x, float y, float w, float h, const char *label, const char *why) {   // a greyed slot: a tap tells why
  char t[96]; std::snprintf(t, sizeof t, "na:%s", label);
  if (hit(x, y, w, h, t)) toast(T_INFO, "%s - %s", label, why ? why : "Not on this aircraft.");
}
static unsigned g_slide = 0;
static unsigned hstr(const char *s) { unsigned h = 2166136261u; while (*s) h = (h ^ (unsigned char)*s++) * 16777619u; return h; }
static bool slider_t(float sx, float cy, float sw, double v, const char *tag, double *out, bool dis = false) {
  const SP &c = sp();
  const float f = (float)clamp(v, 0, 1);
  rrect(sx, cy - 3, sw, 6, 3, dis ? c.line2 : c.line);
  rrect(sx, cy - 3, sw * f, 6, 3, dis ? c.text3 : c.accent);
  circle(sx + sw * f, cy, 11, dis ? c.text3 : c.accent);
  if (dis) return false;
  const unsigned id = hstr(tag);
  float ox, oy, s; view_get(ox, oy, s);
  if (hit(sx - 12, cy - 22, sw + 24, 44, tag)) { g_slide = id; *out = clamp(((INP.tx - ox) / s - sx) / sw, 0, 1); return true; }
  if (g_slide == id) {
    if (!INP.held || HELD_LAYER != cur_layer()) { g_slide = 0; return false; }
    const double nv = clamp(((INP.hx - ox) / s - sx) / sw, 0, 1);
    if (std::fabs(nv - v) > 1e-4) { *out = nv; return true; }
  }
  return false;
}

// ---- scroll areas (wheel, drag on the background, draggable scrollbar) ---------------------------------------------------------
struct Scroll { float s, maxs, ch; int drag; float y0, s0, th; };
static void scroll_begin(Scroll &sc, float x, float y, float w, float h) {
  sc.maxs = fmaxf(0, sc.ch - h);
  const int n = wheel(x, y, w, h);
  if (n) sc.s -= n * 60;
  if (sc.drag) {
    if (!INP.held || HELD_LAYER != cur_layer()) sc.drag = 0;
    else {
      const float dy = (INP.hy - sc.y0) / tu_scale();
      sc.s = sc.drag == 1 ? sc.s0 - dy : sc.s0 + dy * sc.maxs / fmaxf(1, h - 8 - sc.th);
    }
  }
  sc.s = fmaxf(0, fminf(sc.maxs, sc.s));
}
static void scroll_bar(Scroll &sc, float x, float y, float w, float h, const char *tag) {
  if (sc.maxs <= 0) return;
  char t[64]; const float bx = x + w - 19, by = y + 4, bh = h - 8;
  sc.th = fmaxf(56, bh * h / (h + sc.maxs));
  const float ty = by + (bh - sc.th) * (sc.s / sc.maxs);
  rrect(bx, by, 16, bh, 8, Col{0.5f, 0.5f, 0.5f, 0.14f});
  rrect(bx + 2, ty, 12, sc.th, 6, Col{0.5f, 0.5f, 0.5f, 0.70f});
  std::snprintf(t, sizeof t, "scrollbar:%s", tag);
  if (hit(bx - 6, by, 26, bh, t)) {
    const float ay = (INP.ty - g_cy) / tu_scale();
    if (ay < ty) sc.s = fmaxf(0, sc.s - h);
    else if (ay > ty + sc.th) sc.s = fminf(sc.maxs, sc.s + h);
    else { sc.drag = 2; sc.y0 = INP.ty; sc.s0 = sc.s; }
  }
}
static void scroll_end(Scroll &sc, float x, float y, float w, float h, const char *tag) {
  char t[64];
  scroll_bar(sc, x, y, w, h, tag);              // before the background: that one takes every tap that is left
  std::snprintf(t, sizeof t, "scroll:%s", tag);
  if (hit(x, y, w, h, t)) { sc.drag = 1; sc.y0 = INP.ty; sc.s0 = sc.s; }
}

int app_tabs(int page, const char *const *labels, int n, unsigned off, const char *const *why) {
  const SP &c = sp();
  const float w = g_tw;
  int sel = app_tab_get(page);
  if (sel < 1 || sel > n || ((off >> (sel - 1)) & 1)) sel = 1;
  rect(0, 0, w, 56, c.panel);
  float cx = 16;
  for (int k = 1; k <= n; k++) {
    const bool dis = (off >> (k - 1)) & 1, on = k == sel;
    const float tws = tw(labels[k - 1], 23, on) + 30;
    T(cx + 15, 4 + 22, labels[k - 1], 23, on, L, dis ? c.text3 : on ? c.text : c.text2);
    if (on) rect(cx + 15, 4 + 42, tws - 30, 3, c.accent);
    char tag[64]; std::snprintf(tag, sizeof tag, "tab:%s", labels[k - 1]);
    if (hit(cx, 4, tws, 48, tag)) {
      if (dis) toast(T_INFO, "%s", why && why[k - 1] ? why[k - 1] : "Not available on this aircraft.");
      else { app_tab(page, k); sel = k; }
    }
    cx += tws;
  }
  rect(16, 4 + 47, w - 32, 1, c.line);
  return sel;
}

// ================================================================ Settings: popups
struct Opt { int v; const char *label; bool dis; };
typedef void (*SetFn)(int);
struct SelPop { bool on; char key[64]; const Opt *opts; int n, cur; SetFn fn; float x, y, w, h, s; };
struct InfoPop { bool on; char key[64]; const char *title, *text; float x, y, s; };
static SelPop SELP;
static InfoPop INFO;
static float g_cur_s = 0;   // scroll of the page being drawn (popups close when it changes)
static float g_w = 0, g_h = 0;
static void sel_geom(float &px, float &py, float &pw, float &ph, float &ih) {
  const SelPop &p = SELP;
  ih = 48; pw = fminf(g_w - 16, p.w); ph = p.n * ih + 8;
  px = fmaxf(8, fminf(p.x + p.w - pw, g_w - pw - 8)); py = p.y + p.h + 4;
  if (py + ph > g_h - 8) py = p.y - ph - 4;
  if (py < 8) py = fmaxf(8, g_h - 8 - ph);
}
static void info_geom(float &px, float &py, float &pw, float &ph, Lines &LL) {
  pw = fminf(540, g_w - 24);
  wrap(INFO.text, 17, false, pw - 40, LL);
  ph = 58 + LL.n * 24.f + 16;
  px = fmaxf(8, fminf(INFO.x - 24, g_w - pw - 8)); py = INFO.y + 34;
  if (py + ph > g_h - 8) py = INFO.y - ph - 10;
  if (py < 8) py = 8;
}
static void pops_prepass() {   // the popups are on top: their taps are taken before anything under them is drawn
  if (SELP.on) {
    float px, py, pw, ph, ih;
    sel_geom(px, py, pw, ph, ih);
    for (int k = 0; k < SELP.n; k++) {
      char t[96]; std::snprintf(t, sizeof t, "opt:%s", SELP.opts[k].label);
      if (hit(px + 4, py + 4 + k * ih, pw - 8, ih, t)) {
        const Opt &o = SELP.opts[k];
        SELP.on = false;
        if (o.dis) toast(T_INFO, "%s: not available on this aircraft.", o.label);
        else if (o.v != SELP.cur && SELP.fn) SELP.fn(o.v);
      }
    }
    if (SELP.on && hit(0, 0, g_w, g_h, "pop:close")) SELP.on = false;
  }
  if (INFO.on && hit(0, 0, g_w, g_h, "pop:close")) INFO.on = false;
}
static void pops_draw() {
  const SP &c = sp();
  if (SELP.on) {
    float px, py, pw, ph, ih;
    sel_geom(px, py, pw, ph, ih);
    shadow(px, py, pw, ph, 6, 1.6f);
    rrect(px, py, pw, ph, 6, c.panel); rframe(px, py, pw, ph, 6, c.line, 1);
    for (int k = 0; k < SELP.n; k++) {
      const Opt &it = SELP.opts[k];
      const float iy = py + 4 + k * ih;
      const bool sel = it.v == SELP.cur;
      if (sel) { rect(px + 4, iy, pw - 8, ih, withA(c.accent, 0.13f)); rect(px + 4, iy + 10, 3, ih - 20, c.accent); }
      T(px + 20, iy + ih / 2, fit(it.label, 19, sel, pw - 64), 19, sel, L, it.dis ? c.text3 : c.text);
      if (sel) shell_glyph(G_CHECK, px + pw - 36, iy + (ih - 20) / 2, 20, c.accent);
    }
  }
  if (INFO.on) {
    float px, py, pw, ph; Lines LL;
    info_geom(px, py, pw, ph, LL);
    shadow(px, py, pw, ph, 8, 1.8f);
    rrect(px, py, pw, ph, 8, c.panel); rframe(px, py, pw, ph, 8, c.line, 1);
    shell_glyph(G_INFO, px + 18, py + 16, 24, c.accent);
    T(px + 52, py + 28, fit(INFO.title, 20, true, pw - 72), 20, true, L, c.text);
    for (int n = 0; n < LL.n; n++) T(px + 20, py + 58 + n * 24 + 10, LL.s[n], 17, false, L, c.text2);
  }
}
static void info_icon(float x, float y, const char *label, const char *txt) {
  const SP &c = sp();
  const bool on = INFO.on && !std::strcmp(INFO.key, label);
  shell_glyph(G_INFO, x, y, 22, on ? c.accent : c.text3);
  char t[96]; std::snprintf(t, sizeof t, "info:%s", label);
  if (hit(x - 8, y - 10, 38, 42, t)) {
    if (on) INFO.on = false;
    else { INFO.on = true; std::snprintf(INFO.key, sizeof INFO.key, "%s", label); INFO.title = label; INFO.text = txt; INFO.x = x; INFO.y = y; INFO.s = g_cur_s; SELP.on = false; }
  }
}

struct RowHead { float h, cx, cy, ctl; };
static RowHead row_head(float x, float y, float w, float ctl, const char *label, const char *desc, const char *info, bool dis, const char *why) {
  const SP &c = sp();
  const float lw = w - ctl - 28;
  const char *lab = fit(label, 20, false, lw - (info ? 36 : 0));
  T(x, y + 24, lab, 20, false, L, dis ? c.text3 : c.text);
  if (info) info_icon(x + tw(lab, 20, false) + 10, y + 13, label, info);
  Lines LL, LW; LL.n = LW.n = 0;
  if (desc) wrap(desc, 15, false, lw, LL);
  if (dis && why) wrap(why, 15, false, lw, LW, 3);
  for (int n = 0; n < LL.n; n++) T(x, y + 30 + (n + 1) * 19, LL.s[n], 15, false, L, c.text3);
  for (int n = 0; n < LW.n; n++) T(x, y + 30 + (LL.n + n + 1) * 19, LW.s[n], 15, false, L, c.amber);
  const int nl = LL.n + LW.n;
  const float h = fmaxf(66, 46 + nl * 19.f + 12);
  rect(x, y + h - 1, w, 1, c.line2);
  return {h, x + w - ctl, y + h / 2, ctl};
}
static float ctl_w(float w) { return fminf(320, std::floor(w * 0.44f)); }
static void select_box(float x, float y, float w, float h, const char *label, const Opt *opts, int n, int cur, SetFn fn, bool dis) {
  const SP &c = sp();
  const char *lab = "-";
  for (int k = 0; k < n; k++) if (opts[k].v == cur) lab = opts[k].label;
  const bool open = SELP.on && !std::strcmp(SELP.key, label);
  rrect(x, y, w, h, 4, dis ? c.btn_off : c.field);
  rframe(x, y, w, h, 4, open ? c.accent : c.field_line, open ? 2 : 1);
  T(x + 14, y + h / 2, fit(lab, 19, false, w - 54), 19, false, L, dis ? c.text3 : c.text);
  shell_glyph(open ? G_CHEV_U : G_CHEV_D, x + w - 34, y + (h - 20) / 2, 20, dis ? c.text3 : c.text2);
  if (dis) return;
  char t[96]; std::snprintf(t, sizeof t, "sel:%s", label);
  if (hit(x, y, w, h, t)) {
    if (open) SELP.on = false;
    else {
      SELP.on = true; std::snprintf(SELP.key, sizeof SELP.key, "%s", label);
      SELP.opts = opts; SELP.n = n; SELP.cur = cur; SELP.fn = fn; SELP.x = x; SELP.y = y; SELP.w = w; SELP.h = h; SELP.s = g_cur_s;
      INFO.on = false;
    }
  }
}
static float row_list(float x, float y, float w, const char *label, const char *desc, const char *info, const Opt *opts, int n, int cur, SetFn fn,
                      bool dis = false, const char *why = nullptr) {
  const RowHead r = row_head(x, y, w, ctl_w(w), label, desc, info, dis, why);
  select_box(r.cx, r.cy - 21, r.ctl, 42, label, opts, n, cur, fn, dis);
  if (dis) na_hit(x, y, w, r.h, label, why);
  return y + r.h;
}
static float row_toggle(float x, float y, float w, const char *label, const char *desc, const char *info, bool on, bool *tap, bool dis = false,
                        const char *why = nullptr) {
  const SP &c = sp();
  const RowHead r = row_head(x, y, w, 140, label, desc, info, dis, why);
  T(x + w - 66, r.cy, on ? "On" : "Off", 18, false, R, dis ? c.text3 : c.text2);
  if (dis) { tgl_draw(x + w - 52, r.cy - 12, on, true); na_hit(x, y, w, r.h, label, why); if (tap) *tap = false; }
  else { const bool t = tgl(x + w - 52, r.cy - 12, on, label); if (tap) *tap = t; }
  return y + r.h;
}
static float row_stepper(float x, float y, float w, const char *label, const char *desc, const char *info, const char *val, int *delta, bool dis = false,
                         const char *why = nullptr) {
  const SP &c = sp();
  const RowHead r = row_head(x, y, w, ctl_w(w), label, desc, info, dis, why);
  const float sx = r.cx, sy = r.cy - 21, sw = r.ctl, sh = 42;
  rrect(sx, sy, sw, sh, 4, dis ? c.btn_off : c.field); rframe(sx, sy, sw, sh, 4, c.field_line, 1);
  if (delta) *delta = 0;
  for (int k = 0; k < 2; k++) {
    const float bx = k ? sx + sw - sh + 2 : sx + 2;
    const bool dn = !dis && pressing(bx, sy + 2, sh - 4, sh - 4);
    rrect(bx, sy + 2, sh - 4, sh - 4, 4, dn ? c.btn_dn : dis ? c.btn_off : c.btn);
    shell_glyph(k ? G_PLUS : G_MINUS, bx + (sh - 4) / 2 - 11, sy + 2 + (sh - 4) / 2 - 11, 22, dis ? c.text3 : c.text);
    if (!dis) { char t[96]; std::snprintf(t, sizeof t, "%s %s", label, k ? "+" : "-"); if (hit(bx, sy + 2, sh - 4, sh - 4, t) && delta) *delta = k ? 1 : -1; }
  }
  T(sx + sw / 2, sy + sh / 2, fit(val, 22, true, sw - 2 * sh), 22, true, C, dis ? c.text3 : c.text);
  if (dis) na_hit(x, y, w, r.h, label, why);
  return y + r.h;
}
static float row_value(float x, float y, float w, const char *label, const char *desc, const char *info, const char *val, bool dis = false,
                       const char *why = nullptr) {
  const SP &c = sp();
  const RowHead r = row_head(x, y, w, fminf(260, std::floor(w * 0.4f)), label, desc, info, dis, why);
  T(x + w, r.cy, fit(val, 20, true, r.ctl), 20, true, R, dis ? c.text3 : c.text);
  if (dis) na_hit(x, y, w, r.h, label, why);
  else { char t[96]; std::snprintf(t, sizeof t, "val:%s=%s", label, val); hit(x + w - r.ctl, y, r.ctl, r.h, t); }   // read-only (the smoke reads it)
  return y + r.h;
}
static float row_tiles(float x, float y, float w, const char *label, const char *desc, const Opt *opts, int n, int cur, SetFn fn, bool dis = false,
                       const char *why = nullptr) {
  const SP &c = sp();
  T(x, y + 24, fit(label, 20, false, w), 20, false, L, dis ? c.text3 : c.text);
  Lines LL, LW; LL.n = LW.n = 0;
  if (desc) wrap(desc, 15, false, w, LL);
  if (dis && why) wrap(why, 15, false, w, LW, 3);
  for (int k = 0; k < LL.n; k++) T(x, y + 30 + (k + 1) * 19, LL.s[k], 15, false, L, c.text3);
  for (int k = 0; k < LW.n; k++) T(x, y + 30 + (LL.n + k + 1) * 19, LW.s[k], 15, false, L, c.amber);
  float ty = y + 46 + (LL.n + LW.n) * 19.f + 8, tx = x;
  const float th = 38, gap = 8;
  for (int k = 0; k < n; k++) {
    const float tws = fmaxf(96, tw(opts[k].label, 17, true) + 32);
    if (tx > x && tx + tws > x + w) { tx = x; ty += th + gap; }
    const bool sel = opts[k].v == cur, od = dis || opts[k].dis;
    rrect(tx, ty, tws, th, 6, sel ? (od ? c.text3 : c.accent) : od ? c.btn_off : c.field);
    rframe(tx, ty, tws, th, 6, sel ? (od ? c.text3 : c.accent) : c.field_line, 1);
    T(tx + tws / 2, ty + th / 2, opts[k].label, 17, true, C, sel ? c.on_acc : od ? c.text3 : c.text);
    if (!od) {
      char t[96]; std::snprintf(t, sizeof t, "pick:%s=%s", label, opts[k].label);
      if (hit(tx, ty, tws, th, t) && fn) fn(opts[k].v);
    }
    tx += tws + gap;
  }
  const float h = ty + th + 14 - y;
  rect(x, y + h - 1, w, 1, c.line2);
  if (dis) na_hit(x, y, w, h, label, why);
  return y + h;
}
static float row_slider(float x, float y, float w, const char *label, const char *desc, double v, double *out, bool *ch, bool dis = false,
                        const char *why = nullptr) {
  const SP &c = sp();
  const RowHead r = row_head(x, y, w, ctl_w(w), label, desc, nullptr, dis, why);
  const float sx = r.cx + 6, sws = r.ctl - 76;
  char t[96]; std::snprintf(t, sizeof t, "slider:%s", label);
  const bool changed = slider_t(sx, r.cy, sws, v, t, out, dis);
  if (ch) *ch = changed;
  T(x + w, r.cy, fmt("%d %%", (int)std::floor(clamp(v, 0, 1) * 100 + 0.5)), 18, false, R, dis ? c.text3 : c.text2);
  if (dis) na_hit(x, y, w, r.h, label, why);
  return y + r.h;
}
static float sec_title(float x, float y, float w, const char *title, const char *sub) {
  const SP &c = sp();
  T(x, y + 20, title, 30, false, L, c.text);
  y += 50;
  if (sub) {
    Lines LL; wrap(sub, 16, false, fminf(w, 760), LL);
    for (int n = 0; n < LL.n; n++) T(x, y + n * 22 + 8, LL.s[n], 16, false, L, c.text2);
    y += LL.n * 22 + 10;
  }
  return y;
}
static float group(float x, float y, const char *title) { T(x, y + 30, title, 19, true, L, sp().text2); return y + 50; }
static float hint(float x, float y, float w, const char *s, bool warn = false) {
  Lines LL; wrap(s, 16, false, w, LL);
  for (int n = 0; n < LL.n; n++) T(x, y + (n + 1) * 22, LL.s[n], 16, false, L, warn ? sp().amber : sp().text3);
  return LL.n * 22.f;
}
static float save_row(float x, float y, float w) {
  y += 22;
  const float bw = 240;
  Lines LL; wrap("Save to keep this page's options at the next aircraft load (they are also saved when changed).", 15, false, fmaxf(200, w - bw - 24), LL);
  for (int n = 0; n < LL.n; n++) T(x, y + n * 19 + 10, LL.s[n], 15, false, L, sp().text3);
  if (tbtn(x + w - bw, y, bw, 44, "Save", "Save", true, false)) { save_settings(); toast(T_OK, "Settings saved."); }
  return y + fmaxf(44, LL.n * 19.f) + 24;
}
static void field_t(float x, float y, float w, const char *label, char *buf, int cap, const char *placeholder, bool dis, const char *why, bool mask = false) {
  const SP &c = sp();
  rrect(x, y, w, 44, 4, dis ? c.btn_off : c.field);
  rframe(x, y, w, 44, 4, c.field_line, 1);
  if (!buf[0]) T(x + 12, y + 22, fit(placeholder, 20, false, w - 24), 20, false, L, c.text3);
  else if (mask) T(x + 12, y + 22, "********", 22, false, L, dis ? c.text3 : c.text);
  else T(x + 12, y + 22, fit(buf, 22, false, w - 30), 22, false, L, dis ? c.text3 : c.text);
  if (dis) { na_hit(x, y, w, 44, label, why); return; }
  char t[96]; std::snprintf(t, sizeof t, "field:%s", label);
  if (mask) { na_hit(x, y, w, 44, label, "Show the value before editing."); return; }
  if (hit(x, y, w, 44, t)) keyboard_open(buf, cap, label);
}
static void set_save() { save_settings(); }
static void set_task_slot(int slot, int v) {
  if (slot < 0 || slot >= TASK_SLOT_N) return;
  if (v != 0 && (v <= P_HOME || v >= P_COUNT || v == P_OFP || v == P_STATES)) return;
  if (v == P_CHARTS && !charts_available()) return;
  if (v) for (int i = 0; i < TASK_SLOT_N; i++) if (i != slot && SET.task_slot[i] == v) SET.task_slot[i] = 0;
  SET.task_slot[slot] = v;
  set_save();
}

// ================================================================ Settings: LAPTOP pages
static float st_display(float x, float y, float w) {
  const SP &c = sp();
  T(x, y + 20, "Display", 30, false, L, c.text);
  y += 70;
  T(x, y + 14, "Brightness", 19, false, L, c.text);
  double nv;
  if (slider_t(x, y + 49, fminf(w, 460), bright_eff(), "slider:Brightness", &nv)) {
    SET.bright = clamp(std::floor(nv * 100 + 0.5) / 100, 0.05, 1); SET.bright_auto = 0; set_save();
  }
  y += 84;
  if (tgl(x, y, SET.bright_auto != 0, "Automatic (light sensor)")) { SET.bright_auto = !SET.bright_auto; set_save(); }
  T(x + 66, y + 12, "Automatic (light sensor)", 19, false, L, c.text);
  y += 40;
  y += hint(x, y, w, "Automatic follows the daylight outside (sun elevation); moving the slider switches it off.");
  return y + 30;
}
static float st_personal(float x, float y, float w) {
  const SP &c = sp();
  T(x, y + 20, "Personalization", 30, false, L, c.text);
  y += 64;
  T(x, y + 14, "Background", 19, false, L, c.text2);
  y += 36;
  const int n = 5; static const int kOrd[n] = {5, 1, 2, 3, 4};
  const float tws = fminf(200, std::floor((w - 3 * 12) / 4)), th = std::floor(tws * 0.66f);
  for (int i = 0; i < n; i++) {
    const int k = kOrd[i], col = i % 4, rw = i / 4;
    const float tx = x + col * (tws + 12), ty = y + rw * (th + 40);
    // the wallpaper itself, scaled into the thumbnail (clipped to it and to the page pane)
    float ox, oy, s; view_get(ox, oy, s);
    const float y0 = fmaxf(ty, 0.f), y1 = fminf(ty + th, g_h);
    if (y1 > y0) {
      clip(tx, y0, tws, y1 - y0);
      view(ox + tx * s, oy + ty * s, s * tws / FW);
      wallpaper_draw(k);
      view(ox, oy, s);
      unclip();
      clip(x - 36, 0, g_w - (x - 36), g_h);
    }
    if (k == SET.wallpaper) rframe(tx - 3, ty - 3, tws + 6, th + 6, 0, c.accent, 3);
    T(tx + tws / 2, ty + th + 16, fit(wallpaper_name(k), 15, false, tws), 15, false, C, c.text2);
    char t[64]; std::snprintf(t, sizeof t, "wall:%s", wallpaper_name(k));
    if (hit(tx, ty, tws, th + 30, t)) { SET.wallpaper = k; set_save(); }
  }
  y += ((n + 3) / 4) * (th + 40) + 10;
  T(x, y + 14, "Accent colour", 19, false, L, c.text2);
  static const unsigned kSw[6] = {0x0078D7, 0x1F3B2D, 0xCA5010, 0x881798, 0xC239B3, 0x5F5F5F};
  for (int k = 1; k <= 6; k++) {
    const float ax = x + (k - 1) * 64;
    rect(ax, y + 40, 52, 52, rgb(kSw[k - 1]));
    if (k == 2) rect(ax + 26, y + 40, 26, 52, rgb(0xD9F26B));
    if (SET.accent == k) rframe(ax - 3, y + 37, 58, 58, 0, c.text, 2);
    char t[32]; std::snprintf(t, sizeof t, "accent:%d", k);
    if (hit(ax, y + 40, 52, 52, t)) { SET.accent = k; set_save(); }
  }
  y += 110;
  T(x, y + 14, "App mode", 19, false, L, c.text2);
  if (tgl(x, y + 40, SET.dark != 0, "App mode")) { SET.dark = !SET.dark; set_save(); }
  T(x + 66, y + 52, SET.dark ? "Dark" : "Light", 19, false, L, c.text);
  y += 90;
  y = group(x, y, "Task bar");
  y += hint(x, y, w, "Each slot is one place on the task bar, from the left. A slot can be left empty. The same app is moved if it is already in another slot.");
  y += 16;
  static Opt TASK_OPT[13];
  static const SetFn TASK_SET[TASK_SLOT_N] = {
    [](int v) { set_task_slot(0, v); }, [](int v) { set_task_slot(1, v); }, [](int v) { set_task_slot(2, v); },
    [](int v) { set_task_slot(3, v); }, [](int v) { set_task_slot(4, v); }, [](int v) { set_task_slot(5, v); },
    [](int v) { set_task_slot(6, v); }, [](int v) { set_task_slot(7, v); }, [](int v) { set_task_slot(8, v); },
    [](int v) { set_task_slot(9, v); }, [](int v) { set_task_slot(10, v); }, [](int v) { set_task_slot(11, v); },
    [](int v) { set_task_slot(12, v); },
  };
  TASK_OPT[0] = {0, "Empty", false};
  int no = 1;
  static const int TASK_APPS[] = {P_SET, P_THR, P_FAIL, P_SYS, P_CALC, P_GROUND, P_SB, P_LOAD, P_PERF, P_KNEE, P_CLIST, P_CHARTS};
  int apps[12];
  const int napp = (int)(sizeof TASK_APPS / sizeof TASK_APPS[0]);
  for (int i = 0; i < napp; i++) apps[i] = TASK_APPS[i];
  for (int a = 1; a < napp; a++) {
    const int v = apps[a]; int b = a - 1;
    while (b >= 0 && std::strcmp(page_title(apps[b]), page_title(v)) > 0) { apps[b + 1] = apps[b]; b--; }
    apps[b + 1] = v;
  }
  for (int i = 0; i < napp; i++) TASK_OPT[no++] = {apps[i], page_title(apps[i]), apps[i] == P_CHARTS && !charts_available()};
  for (int i = 0; i < TASK_SLOT_N; i++) {
    char lab[16]; std::snprintf(lab, sizeof lab, "Slot %d", i + 1);
    y = row_list(x, y, w, lab, nullptr, nullptr, TASK_OPT, no, SET.task_slot[i], TASK_SET[i]);
  }
  return y + 20;
}
static void set_units(int v) { SET.units_lb = v; set_save(); toast(T_OK, "Weight unit: %s (tablet, engine display, MFD and FMS)", v ? "lb" : "kg"); }
static void set_baro_in(int v) { SET.baro_in = v; set_save(); }
static int g_snd_cat = -1;
static float snd_list(float x, float y, float w) {
  const SP &c = sp();
  static Opt O[24]; const int nc = sdbg::cats() < 22 ? sdbg::cats() : 22;
  O[0] = {-1, "Playing now", false};
  for (int k = 0; k < nc; k++) O[k + 1] = {k, sdbg::cat_name(k), false};
  y = row_tiles(x, y, w, "Show", "Playing now lists the sounds you hear at this moment and those of the last 30 seconds.", O, nc + 1, g_snd_cat, [](int v) { g_snd_cat = v; });
  y += 10;
  const int ch = sdbg::changed();
  T(x, y + 22, ch ? fmt("%d of %d sounds changed", ch, sdbg::count()) : fmt("%d sounds, all at 100 %%", sdbg::count()), 17, false, L, c.text2);
  if (tbtn(x + w - 170, y, 170, 42, "Reset all", "snd reset", false, ch == 0)) sdbg::reset();
  y += 56;
  const bool two = w < 640; const float rh = two ? 104 : 62; int shown = 0;
  for (int i = 0; i < sdbg::count(); i++) {
    const double lvl = sdbg::level(i);
    if (g_snd_cat >= 0 ? sdbg::cat(i) != g_snd_cat : lvl <= 0 && sdbg::heard_ago(i) > 30 && !sdbg::playing_test(i)) continue;
    shown++;
    if (y + rh < 0 || y > g_h) { y += rh; continue; }        // outside the page
    const bool mu = sdbg::muted(i), act = lvl > 0;
    const float cx = two ? x : x + w - 372, cy = y + (two ? 78 : 30), nw = two ? w - 20 : w - 392;
    circle(x + 6, y + 20, 5, act ? (mu ? c.amber : c.accent) : c.line);
    T(x + 20, y + 20, fit(sdbg::name(i), 18, true, nw - 20), 18, true, L, mu ? c.text3 : c.text);
    const char *vw = sdbg::view(i) == 1 ? "cockpit" : sdbg::view(i) == 2 ? "outside view" : "cockpit and outside";
    T(x + 20, y + 42, fit(fmt("%s  |  %s", vw, sdbg::file(i)), 14, false, nw - 20), 14, false, L, c.text3);
    char t[96]; double nv;
    std::snprintf(t, sizeof t, "slider:snd %s", sdbg::key(i));
    if (slider_t(cx + 14, cy, 128, sdbg::gain(i), t, &nv)) sdbg::set_gain(i, std::floor(nv * 20 + 0.5) / 20);
    T(cx + 204, cy, fmt("%d %%", (int)std::lround(sdbg::gain(i) * 100)), 16, false, R, mu ? c.text3 : c.text2);
    std::snprintf(t, sizeof t, "snd mute %s", sdbg::key(i));
    if (tbtn(cx + 214, cy - 20, 76, 40, mu ? "Muted" : "Mute", t, mu, false, 16)) sdbg::set_mute(i, !mu);
    std::snprintf(t, sizeof t, "snd play %s", sdbg::key(i));
    if (sdbg::can_play(i)) { if (tbtn(cx + 296, cy - 20, 76, 40, sdbg::playing_test(i) ? "Stop" : "Play", t, false, false, 16)) sdbg::play(i); }
    else { tbtn(cx + 296, cy - 20, 76, 40, "Play", t, false, true, 16); na_hit(cx + 296, cy - 20, 76, 40, sdbg::name(i), "The simulator plays this one itself at the touchdown."); }
    rect(x, y + rh - 1, w, 1, c.line2);
    y += rh;
  }
  if (!shown) { T(x, y + 24, "Nothing is playing.", 17, false, L, c.text3); y += 48; }
  return y;
}
static float st_sound(float x, float y, float w) {
  const SP &c = sp();
  T(x, y + 20, "Sound", 30, false, L, c.text);
  y += 50;
  y = group(x, y, "Aircraft sounds");
  double nv;
  bool ch;
  y = row_slider(x, y, w, "Volume", "Overall volume of the aircraft sounds.", SET.vol_all, &nv, &ch);
  if (ch) { SET.vol_all = std::floor(nv * 20 + 0.5) / 20; set_save(); }
  y = row_slider(x, y, w, "Engine sounds", "Loudness of the two engines and engine starts", SET.vol_eng, &nv, &ch);
  if (ch) { SET.vol_eng = std::floor(nv * 20 + 0.5) / 20; set_save(); }
  y = row_slider(x, y, w, "Environment sounds", "Wind and runway roll noise", SET.vol_env, &nv, &ch);
  if (ch) { SET.vol_env = std::floor(nv * 20 + 0.5) / 20; set_save(); }
  y = group(x, y, "Debug");
  bool tap;
  y = row_toggle(x, y, w, "Sound debug mode", "Lists every sound of the aircraft: play it, mute it or change its volume. Mutes and volumes act only while this is on.", nullptr, sdbg::mode(), &tap);
  if (tap) sdbg::set_mode(!sdbg::mode());
  if (sdbg::mode()) y = snd_list(x, y, w);
  return y + 20;
}
static float st_accounts(float x, float y, float w) {
  const SP &c = sp();
  T(x, y + 20, "Accounts", 30, false, L, c.text);
  y += 70;
  T(x, y + 14, "User name / Pilot ID", 19, false, L, c.text2);
  const float fw = fminf(fmaxf(180, w - 124), 460);
  const bool sb_mask = SET.sb_hide && SET.sb_id[0];
  field_t(x, y + 36, fw, "User name / Pilot ID", SET.sb_id, sizeof SET.sb_id, "SimBrief user name or number", false, nullptr, sb_mask);
  if (SET.sb_id[0] && tbtn(x + fw + 12, y + 36, 100, 44, sb_mask ? "Show" : "Hide", "sb:hide", false, false)) {
    SET.sb_hide = sb_mask ? 0 : 1;
    set_save();
  }
  y += 110 + hint(x, y + 90, w, "Used to download your latest SimBrief OFP (SimBrief app, and the FMS DATALINK when its own ID is empty). "
                                "The Pilot ID is in your SimBrief account settings. Hide keeps it off the tablet for video.");
  const int ls = dh8::avx::fms::dl_link_state();
  T(x, y + 14, "Hoppie logon code", 19, false, L, c.text2);
  T(x, y + 48, ls == 1 ? "Not set" : ls == 0 ? "Data link off" : ls == 5 ? "Set, no answer from the network" : "Set", 22, true, L, ls >= 2 && ls <= 4 ? c.green : ls == 0 ? c.text : c.amber);
  y += 90 + hint(x, y + 74, w, "Enter or paste it in the simulator's toolbar at the top of the screen: DH8D-fs > Data link. You can also type it on the FMS DATALINK page.");
  y = group(x, y, "Sources");
#ifdef DH8_MSFS2020
  static const Opt O_PLAN[2] = {{0, "Sim", true}, {1, "SimBrief", false}};
  y = row_list(x, y, w, "Flight Planner", "Where the Route & OFP app takes the flight plan from.",
               "Sim reads the simulator flight planner on MSFS 2024 and is not available on MSFS 2020. SimBrief stays available.",
               O_PLAN, 2, 1, +[](int v) { SET.fp_src = v ? 1 : 0; set_save(); });
#else
  static const Opt O_PLAN[2] = {{0, "Sim", false}, {1, "SimBrief", false}};
  y = row_list(x, y, w, "Flight Planner", "Where the Route & OFP app takes the flight plan from.",
               "Sim imports the simulator flight planner. SimBrief fetches the latest OFP, weights, and fuel.",
               O_PLAN, 2, SET.fp_src, +[](int v) { SET.fp_src = v ? 1 : 0; set_save(); });
#endif
#ifdef DH8_MSFS2020
  static const Opt O_CHARTS[1] = {{0, "LIDO", true}};
  y = row_list(x, y, w, "Charts source", "Which chart provider the Charts app uses.",
               "LIDO is the simulator Charts API on MSFS 2024 and is not available on MSFS 2020.",
               O_CHARTS, 1, 0, +[](int) {});
#else
  static const Opt O_CHARTS[1] = {{0, "LIDO", false}};
  y = row_list(x, y, w, "Charts source", "Which chart provider the Charts app uses.",
               "LIDO uses the simulator Charts API.",
               O_CHARTS, 1, 0, +[](int) {});
#endif
  checklist_update();
  static Opt PROV_OPT[16];
  const int pn = checklist_provider_n() < 16 ? checklist_provider_n() : 16;
  for (int i = 0; i < pn; i++) PROV_OPT[i] = {i, checklist_provider_name(i), false};
  y = row_list(x, y, w, "Checklist provider", "Normal checklist used by the Checklist app. Kept for the livery you fly now.",
               "Put extra lists in the work/checklists folder, then tap Reload files.",
               PROV_OPT, pn, checklist_provider_cur(), [](int v) { checklist_provider_choose(v); });
  y += 8;
  if (tbtn(x, y, 200, 42, "Reload files", "chk reload", false, false)) {
    checklist_reload();
    toast(T_OK, "Checklist files reloaded");
  }
  return y + 62;
}
static float st_about(float x, float y, float w) {
  const SP &c = sp();
  T(x, y + 20, "About", 30, false, L, c.text);
  y += 70;
  rrect(x, y, 70, 70, 12, c.accent);
  shell_q_logo(x + 10, y + 10, 50, c.on_acc);
  T(x + 96, y + 20, "Q System", 26, false, L, c.text);
  T(x + 96, y + 54, "Version 4.00 (build 400)", 17, false, L, c.text2);
  y += 110;
  const float rw = fminf(w, 640);
  auto row = [&](const char *k, const char *v, float step) {
    T(x, y + 20, fit(k, 20, false, rw * 0.62f), 20, false, L, c.text2);
    T(x + rw, y + 20, v, 22, true, R, c.text);
    rect(x, y + 40, rw, 1, c.line2);
    y += step;
  };
  row("Aircraft", "DH8D-fs", 44);
#ifdef DH8_MSFS2020
  row("Simulator", "MSFS 2020 native", 44);
#else
  row("Simulator", "MSFS 2024 native", 44);
#endif
  row("Build", __DATE__, 44);
  row("Based on", "tcplanes native systems", 68);
  row("Device name", "DH8D-EFB-01", 44);
  row("Screen", "12.3\" 1536\xC3\x97" "1024", 44);
  row("Wallpapers", "tcplanes artwork", 44);
  return y + 20;
}

// ================================================================ Settings: AIRCRAFT pages
static const Opt O_SYNC[3] = {{0, "Off", false}, {1, "From the captain", false}, {2, "From the first officer", false}};
static void set_sync_baro(int v) { SET.sync_baro = v; set_save(); }
static void set_sync_mins(int v) { SET.sync_mins = v; set_save(); }
static void set_sync_lights(int v) { SET.sync_lights = v; set_save(); }
static const char *wx_warm_text() {   // DH8D weather radar transmitter warm-up (wxr.cpp: 60 s after leaving OFF, WAIT on the MFD)
  if (WXR.state == 0) return "Off";
  if (WXR.warm_t > 0) { const int sec = (int)std::ceil(WXR.warm_t); return fmt("Warming up %d:%02d", sec / 60, sec % 60); }
  return "Ready";
}
static float cust_avio(float x, float y, float w) {
  y = group(x, y, "Weather radar");
  y = row_value(x, y, w, "Weather radar warm-up", "About 60 s after the radar is switched on from OFF (WAIT on the MFD); nothing is painted meanwhile.", nullptr,
                wx_warm_text());
  static const Opt O_FDC[2] = {{0, "Dual cue", false}, {1, "Single cue", false}};
  y = group(x, y, "Displays");
  y = row_list(x, y, w, "Flight director", "Command cue and aircraft symbol on both PFDs.",
               "Dual cue: magenta pitch and roll bars with the split aircraft symbol. Single cue: one magenta V-bar with a delta "
               "aircraft symbol; fly the delta into the V. Changes at once and is kept between aircraft loads.",
               O_FDC, 2, SET.fd_single, +[](int v) { SET.fd_single = v ? 1 : 0; set_save(); });
  static const Opt O_STP[2] = {{0, "Not installed", false}, {1, "Installed", false}};
  y = group(x, y, "Aircraft options");
  y = row_list(x, y, w, "Steep approach", "FLAP 35 APPROACH switchlight beside the GPWS LANDING FLAP selector.",
               "Installed: the switchlight (STD / STEEP) is on the panel left of the GPWS LANDING FLAP selector; press it to STEEP for a steep "
               "approach with flap 35 and the GPWS sink rate alert is less sensitive, back to STD afterwards. Not installed: the plate is plain, "
               "as on most aircraft. The panel changes at once and the choice is kept between aircraft loads.",
               O_STP, 2, SET.steep, +[](int v) { SET.steep = v ? 1 : 0; set_save(); });
  y = row_list(x, y, w, "MTOP key", "Maximum takeoff power key on the engine control panel.",
               "Installed: the MTOP key is on the engine control panel above RDC Np LDG. Not installed: a blank plate, as on most aircraft; "
               "the engine controls still give MTOP by themselves on an uptrim. The panel changes at once and the choice is kept between "
               "aircraft loads.",
               O_STP, 2, SET.mtop, +[](int v) { SET.mtop = v ? 1 : 0; set_save(); });
  static const Opt O_APU[2] = {{0, "Off", false}, {1, "On", false}};
  y = row_list(x, y, w, "APU on the FMS fuel page", "Fuel flow and fuel used of the APU on FUEL 5/5.",
               "On: the APU has a line of its own below the engines, and TOTAL counts it. Off: FUEL 5/5 shows the two engines and their total. "
               "Changes at once on both FMS and is kept between aircraft loads.",
               O_APU, 2, SET.fms_apu, +[](int v) { SET.fms_apu = v ? 1 : 0; set_save(); });
  y = group(x, y, "Captain / FO sync");
  y = row_list(x, y, w, "Altimeters sync", "The pressure set on one altimeter is copied to the others.",
               "Handy when flying alone: set the pressure on the selected pilot's altimeter only (the other BARO knob follows, STD included). "
               "Off = each altimeter is set on its own, as in the real aircraft.",
               O_SYNC, 3, SET.sync_baro, set_sync_baro);
  y = row_list(x, y, w, "Minima sync", "DH, MDA and the DH / MDA selector are copied to the other display.",
               "Set the decision height or minimum descent altitude on the selected pilot's panel only; the other PFD shows the same value. "
               "Off = each side has its own minima, as in the real aircraft.",
               O_SYNC, 3, SET.sync_mins, set_sync_mins);
  y = row_list(x, y, w, "Cockpit light sync", "One pilot's panel light knobs also set the other side.",
               "The left and right side panel and map lights have their own knobs. Sync copies the selected pilot's knob positions to the other side.",
               O_SYNC, 3, SET.sync_lights, set_sync_lights);
  static const Opt O_FMS[2] = {{0, "Off", false}, {1, "On", false}};
  y = row_list(x, y, w, "FMS sync", "Keep the flight plans of FMS 1 and FMS 2 the same.",
               "Off: two independent units, as in the real aircraft. What is entered on one CDU stays there; send it across with XFILL on the "
               "other CDU (flight plan, fuel or all). On: entries and uplinked routes go to both units at once, handy when flying alone.",
               O_FMS, 2, dh8::avx::fms::SETTINGS.dual_sync ? 1 : 0, +[](int v) { dh8::avx::fms::fms_sync_option(v != 0); });
  return y;
}
static float sec_controls(float x, float y, float w) {
  const SP &c = sp();
  y = sec_title(x, y, w, "Controls", "How your hardware controls act on the aircraft.");
  y = row_value(x, y, w, "Throttle calibration", "Hardware power lever axes: detent points and dead zones (Throttle calibration app).", nullptr, thrcal_status());
  y = row_value(x, y, w, "Condition lever axes", "Hardware propeller axes move the condition levers (Throttle calibration app, second tab).", nullptr, clcal_status());
  y += 14;
  if (tbtn(x, y, fminf(w, 360), 46, "Open Throttle calibration", "open:Throttle calibration", true, false)) win_open(P_THR);
  y += 46 + 8;
  y += hint(x, y, w, "Without a calibration the simulator's own axis mapping drives the power levers, as before.");
  (void)c;
  static const Opt O_NWS[2] = {{0, "Tiller axis", false}, {1, "Yaw axis", false}};
  y = group(x, y + 10, "Steering");
  y = row_list(x, y, w, "Nose-wheel steering", "Hardware axis that turns the nose wheel on the ground.",
               "Tiller axis: the steering tiller turns the nose wheel up to 70 degrees, the rudder pedals up to 8 degrees, as on the aircraft. "
               "Yaw axis: rudder pedals or a twist grip turn it up to 70 degrees at walking pace. The angle gets smaller with speed, "
               "from 24 kt on it is the same with both. The STEERING switch has to be on.",
               O_NWS, 2, SET.nws_yaw, +[](int v) { SET.nws_yaw = v ? 1 : 0; set_save(); });
  return y + 30;
}
static const struct { const char *lv; signed char v[4]; } kCabSw[] = {   // boarding, cruise, night, off
  {"DH8D_CAB_CEIL", {2, 1, 1, 0}}, {"DH8D_CAB_SIDE", {2, 2, 1, 0}}, {"DH8D_CAB_READ", {0, 1, 1, 0}}, {"DH8D_CAB_BOARD", {1, 0, 0, 0}}, {"DH8D_CAB_AIRSTAIR", {1, 0, 0, 0}},
  {"DH8D_CAB_GALLEY_LT", {1, 1, 1, 0}}, {"DH8D_CAB_LAV_LT", {1, 1, 1, 0}}, {"DH8D_CAB_ACCENT", {1, 1, 1, 0}}};
static int cab_scene() {
  for (int s = 0; s < 4; s++) { bool eq = true; for (const auto &k : kCabSw) eq = eq && std::lround(lget(k.lv)) == k.v[s]; if (eq) return s; }
  return -1;
}
static void cab_set(int s) { if (s < 0 || s > 3) return; for (const auto &k : kCabSw) lset(k.lv, k.v[s]); lset("DH8D_CAB_NIGHT", s == 2 || SET.cab_warm ? 1 : 0); }   // night: always warm
static const char *const kCover[11] = {"Match the livery", "None", "Grey", "White", "Sky blue", "Navy", "Red", "tcplanes", "Mewa Air", "Bursztyn Regional", "Plain cloth"};
struct CoverGrid { float x, y, tw; int nc, k = 0; };
static bool cover_tile(CoverGrid &q, const char *name, const char *tag, const char *pic, bool of_set, bool on) {
  const SP &c = sp();
  const float tw = q.tw, tx = q.x + (q.k % q.nc) * (tw + 12), ty = q.y + 6 + (q.k / q.nc) * (tw + 40); q.k++;
  if (ty < g_h && ty + tw > 0 && !picture(pic, tx, ty, tw, tw, of_set)) { rect(tx, ty, tw, tw, c.field); shell_glyph(G_IMAGE, tx + tw / 2 - 20, ty + tw / 2 - 20, 40, c.text3); }
  rframe(tx, ty, tw, tw, 0, c.field_line, 1);
  if (on) rframe(tx - 3, ty - 3, tw + 6, tw + 6, 0, c.accent, 3);
  T(tx + tw / 2, ty + tw + 17, fit(name, 15, on, tw + 8), 15, on, C, on ? c.text : c.text2);
  char t[128]; std::snprintf(t, sizeof t, "cover:%s", tag);
  return hit(tx, ty, tw, tw + 30, t);
}
static float cover_end(const CoverGrid &q) { return q.y + 6 + ((q.k + q.nc - 1) / q.nc) * (q.tw + 40); }
static float cover_grid(float x, float y, float w) {
  const auto &sets = covers::sets(); const int m = covers::matched(), nc = w >= 760 ? 6 : w >= 480 ? 4 : 3;
  const float tw = fminf(150, std::floor((w - (nc - 1) * 12) / nc));
  { static unsigned seen = 0; if (pictures - seen > 1) covers::search(); seen = pictures; }   // the page was opened
  int cs = -1, co = 0; const bool own = covers::chosen(cs, co), gone = SET.cab_cover == 10 && !own;
  int ps = -1, po = 0; char pic[48];                                      // pressed tile
  auto of_set = [&](int s, int o, const char *f) { std::snprintf(pic, sizeof pic, "%03d/%s%d.png", sets[(size_t)s].slot, f, o + 1); return pic; };
  auto fixed = [&](int k) { std::snprintf(pic, sizeof pic, "extra/covers/cover_%d.png", k); return pic; };
  CoverGrid q{x, y, tw, nc};
  int m1 = 0; if (m >= 0) while (m1 < 2 && sets[(size_t)m].cov[m1].empty()) m1++;
  if (cover_tile(q, kCover[0], kCover[0], m >= 0 ? of_set(m, m1, "preview") : fixed(covers::builtin()), m >= 0, SET.cab_cover == 0 || (gone && !covers::searching()))) { SET.cab_cover = 0; set_save(); }
  if (m >= 0) for (int o = 0; o < 3; o++) if (!sets[(size_t)m].cov[o].empty()) {
    char n[24]; std::snprintf(n, sizeof n, "Livery option %d", o + 1);
    if (cover_tile(q, n, n, of_set(m, o, "preview"), true, own && cs == m && co == o)) { ps = m; po = o; }
  }
  for (int k = 1; k <= 9; k++) if (cover_tile(q, kCover[k], kCover[k], fixed(k), false, SET.cab_cover == k)) { SET.cab_cover = k; set_save(); }
  y = cover_end(q);
  int others = 0; for (int s = 0; s < (int)sets.size(); s++) if (s != m) for (const auto &n : sets[(size_t)s].cov) others += !n.empty();
  if (others) {
    static int page = 0; const int per = nc * 2, np = (others + per - 1) / per; page = page < 0 ? 0 : page >= np ? np - 1 : page;
    y = group(x, y, "Other installed covers");
    q = CoverGrid{x, y, tw, nc}; int i = 0;
    for (int s = 0; s < (int)sets.size(); s++) if (s != m) for (int o = 0; o < 3; o++) {
      const std::string &n = sets[(size_t)s].cov[o]; if (n.empty() || i++ / per != page) continue;
      if (cover_tile(q, n.c_str(), (sets[(size_t)s].name + "/" + n).c_str(), of_set(s, o, "preview"), true, own && cs == s && co == o)) { ps = s; po = o; }
    }
    y = cover_end(q);
    if (np > 1) {
      if (tbtn(x, y, 120, 42, "Previous", "covers:previous", false, page == 0)) page--;
      if (tbtn(x + 132, y, 120, 42, "Next", "covers:next", false, page >= np - 1)) page++;
      T(x + 268, y + 21, fmt("Page %d of %d", page + 1, np), 16, false, L, sp().text2); y += 56;
    }
  }
  if (ps >= 0) { covers::choose(ps, po); set_save(); }
  y += 4;
  if (tbtn(x, y, 160, 42, "Search again", "covers:search", false, covers::searching())) covers::search();
  T(x + 176, y + 21, covers::searching() ? "Searching for cover sets ..." : sets.empty() ? "No cover sets installed." : fmt("%d cover set%s installed.", (int)sets.size(), sets.size() == 1 ? "" : "s"), 16, false, L, sp().text2);
  y += 50;
  y += hint(x, y - 6, w, gone && !covers::searching() ? "The chosen cover is not installed any more: the covers match the livery."
                                                      : "Cover sets are add-ons of their own or part of a livery. A new one is found after the simulator was restarted.");
  return y + 14;
}
enum { CUS_EXT, CUS_CAB, CUS_DECK, CUS_AVIO, CUS_PLAC, CUS_N };
static int g_cust = CUS_EXT;
static bool g_page_top = false;                  // another tab inside a page was chosen: show it from its top
static float g_cust_pin = 0;                     // scroll at which the tab row reaches the top edge and stays there
static void cust_tabs(float x, float y, float w) {
  static const char *const N[CUS_N] = {"Exterior", "Cabin", "Flight deck", "Avionics", "Placards"};
  const SP &c = sp();
  const float fs = w < 520 ? 19 : 22;
  float cx = x;
  for (int k = 0; k < CUS_N; k++) {
    const bool on = k == g_cust;
    const float lw = tw(N[k], fs, on), bw = lw + (w < 520 ? 22 : 34);
    char tag[32]; std::snprintf(tag, sizeof tag, "cust:%s", N[k]);
    if (hit(cx, y, bw, 48, tag) && k != g_cust) { g_cust = k; g_page_top = true; SELP.on = false; INFO.on = false; }
    T(cx, y + 22, N[k], fs, on, L, on ? c.text : c.text2);
    if (on) rect(cx, y + 42, lw, 3, c.accent);
    cx += bw;
  }
  rect(x, y + 47, w, 1, c.line);
}
static float cust_ext(float x, float y, float w);
static float cust_deck(float x, float y, float w);
static float cust_plac(float x, float y, float w);
static float cust_cab(float x, float y, float w);
static float sec_custom(float x, float y, float w) {
  y = sec_title(x, y, w, "Customisation", "How this aircraft looks and what it is equipped with. Kept between aircraft loads.");
  g_cust_pin = y - 4 + g_cur_s;
  const float ty = fmaxf(y, 4), px = x - 36;      // the tab row stays in view; the page scrolls under its line
  cust_tabs(x, ty, w); y += 60;
  clip(px, ty + 48, g_w - px, g_h - ty - 48);
  y = g_cust == CUS_EXT ? cust_ext(x, y, w) : g_cust == CUS_CAB ? cust_cab(x, y, w) : g_cust == CUS_DECK ? cust_deck(x, y, w) : g_cust == CUS_AVIO ? cust_avio(x, y, w) : cust_plac(x, y, w);
  y = save_row(x, y, w);
  clip(px, 0, g_w - px, g_h);
  return y;
}
// accent light over the windows: colour of the loaded livery, a strip with every colour under the three plain choices
static float accent_rows(float x, float y, float w) {
  const SP &c = sp(); bool tap;
  y = row_toggle(x, y, w, "Accent light", "Coloured light along the side walls, over the windows.", nullptr, lget("DH8D_CAB_ACCENT") > 0.5, &tap);
  if (tap) lset("DH8D_CAB_ACCENT", lget("DH8D_CAB_ACCENT") > 0.5 ? 0 : 1);
  { double v; bool ch; y = row_slider(x, y, w, "Accent brightness", nullptr, SET.cab_acc_lvl, &v, &ch); if (ch) { SET.cab_acc_lvl = clamp(v, 0.1, 1); set_save(); } }
  auto swatch = [](int v) { double k[3]; cabaud::accent_rgb(v, k); Col q; q.r = (float)std::pow(k[0], 1 / 2.2); q.g = (float)std::pow(k[1], 1 / 2.2); q.b = (float)std::pow(k[2], 1 / 2.2); q.a = 1; return q; };
  const int cur = cabaud::accent_choice(); int pick = -1;
  T(x, y + 24, "Accent colour", 20, false, L, c.text);
  T(x, y + 49, "Kept for the livery you fly now: every livery has its own.", 15, false, L, c.text3);
  y += 68;
  static const char *const N[3] = {"Match the livery", "White", "Warm white"};
  const float bw = std::floor((w - 24) / 3);
  for (int k = 0; k < 3; k++) {
    const float bx = x + k * (bw + 12);
    rrect(bx, y, bw, 48, 6, c.field); rframe(bx, y, bw, 48, 6, k == cur ? c.accent : c.field_line, k == cur ? 3 : 1);
    rrect(bx + 10, y + 10, 28, 28, 4, swatch(k));
    T(bx + 48, y + 24, fit(N[k], 17, k == cur, bw - 56), 17, k == cur, L, c.text);
    char t[64]; std::snprintf(t, sizeof t, "accent:%s", N[k]); if (hit(bx, y, bw, 48, t)) pick = k;
  }
  y += 62;
  const float cw = w / 36;
  for (int k = 0; k < 36; k++) {
    rect(x + k * cw, y, cw + 0.6f, 46, swatch(10 + k));
    char t[32]; std::snprintf(t, sizeof t, "accent:hue%d", k * 10); if (hit(x + k * cw, y, cw, 46, t)) pick = 10 + k;
  }
  if (cur >= 10) rframe(x + (cur - 10) * cw - 3, y - 4, cw + 6, 54, 4, c.text, 3);
  y += 62;
  if (pick >= 0) { cabaud::accent_choose(pick); lset("DH8D_CAB_ACCENT", 1); set_save(); }
  rect(x, y - 1, w, 1, c.line2);
  return y;
}
static float speaker_rows(float x, float y, float w) {
  const SP &c = sp(); const bool pw = cabaud::powered(); const int p = cabaud::playing();
  static const Opt O_MODE[] = {{cabaud::MUS_ON, "On", false}, {cabaud::MUS_AUTO, "Auto", false}, {cabaud::MUS_OFF, "Off", false}};
  y = row_list(x, y, w, "Boarding music", "On: plays. Auto: plays while passengers board, called here or in the ground services. Same as the key on the attendant panel.", nullptr, O_MODE, 3, cabaud::mode(), +[](int v) { cabaud::mode_set(v); });
  static Opt O_MUS[8]; O_MUS[0] = {0, "All in turn", false}; const int nm = 1 + (cabaud::pieces() < 7 ? cabaud::pieces() : 7);
  for (int i = 1; i < nm; i++) O_MUS[i] = {i, cabaud::piece(i - 1), false};
  y = row_list(x, y, w, "Music", SET.cab_mus == 1 ? "By Kevin MacLeod (incompetech.com), licence CC BY 4.0." : "Boarding music of the passenger cabin.", nullptr, O_MUS, nm, SET.cab_mus, +[](int v) { SET.cab_mus = v; set_save(); if (cabaud::playing() >= 0) cabaud::play(v); });
  { double v; bool ch; y = row_slider(x, y, w, "Music volume", nullptr, SET.cab_mus_vol, &v, &ch); if (ch) { SET.cab_mus_vol = clamp(v, 0, 1); set_save(); } }
  y += 12;
  T(x, y + 14, !pw ? "The passenger address system has no power." : p >= 0 ? fmt("Playing: %s", cabaud::piece(p)) : "Silent", 17, false, L, pw ? c.text2 : c.amber);
  y += 42;
  y += hint(x, y - 8, w, "Heard in the whole cabin, and faintly on the flight deck. The music gets quieter while the crew speaks to the passengers.");
  return y + 8;
}
static float cust_cab(float x, float y, float w) {
  y = group(x, y, "Passenger cabin");
  { bool tap; y = row_toggle(x, y, w, "Passenger cabin", "Off saves graphics performance.", nullptr, SET.cab_enable != 0, &tap); if (tap) { SET.cab_enable = !SET.cab_enable; set_save(); } }
  static const Opt O_CBS[4] = {{0, "Boarding", false}, {1, "Cruise", false}, {2, "Night", false}, {3, "Off", false}};
  y = row_list(x, y, w, "Cabin lights", "Light scene: moves the switches on the forward attendant panel.",
               "Boarding: everything bright, with entrance and airstair lights. Cruise: ceiling dimmed, side walls bright. Night: warm, dim light with reading "
               "lights. Off: all cabin lights off. The lights need power: ceiling, side wall and reading lights go out when only one generator or the "
               "batteries feed the aircraft. The switches on the panel beside the entrance door do the same one by one.",
               O_CBS, 4, cab_scene(), cab_set);
  static const Opt O_CBD[2] = {{0, "When visible", false}, {1, "Always", false}};
  y = row_list(x, y, w, "Draw the cabin", "When visible saves computer power while the flight deck door is closed.",
               "When visible: the cabin is drawn in outside views, in the cabin views and while the flight deck door is open. Always: also with the door closed, "
               "for moving the camera through the closed door by hand. The choice is kept between aircraft loads.",
               O_CBD, 2, SET.cab_always, +[](int v) { SET.cab_always = v ? 1 : 0; set_save(); }, !SET.cab_enable, "The passenger cabin is switched off.");
  y = group(x, y, "Light colour");
  static const Opt O_CBW[2] = {{0, "White", false}, {1, "Warm orange", false}};
  y = row_list(x, y, w, "Cabin light", "White, or cosy warm orange. The night scene is always warm.", nullptr, O_CBW, 2, lget("DH8D_CAB_NIGHT") > 0.5 ? 1 : 0,
               +[](int v) { SET.cab_warm = v ? 1 : 0; lset("DH8D_CAB_NIGHT", SET.cab_warm); set_save(); });
  y = accent_rows(x, y, w);
  y = group(x, y, "Music");
  y = speaker_rows(x, y, w);
  y = group(x, y, "Head rest covers");
  return cover_grid(x, y, w);
}
static float cust_deck(float x, float y, float w) {
  y = group(x, y, "Control wheels");
  static const char *const yk[2] = {"Hide captain yoke", "Hide F/O yoke"};
  for (int i = 0; i < 2; i++) {
    bool tap;
    y = row_toggle(x, y, w, yk[i], "Hides the control wheel (a click on the column base in the cockpit does the same).", nullptr, SET.yoke_hide[i] != 0, &tap);
    if (tap) {
      SET.yoke_hide[i] = !SET.yoke_hide[i];
      lset(i ? "XMLVAR_YokeHidden2" : "XMLVAR_YokeHidden1", SET.yoke_hide[i]);
      set_save();
    }
  }
  static const Opt O_YWR[3] = {{0, "Off", false}, {1, "Light", false}, {2, "Strong", false}};
  y = row_list(x, y, w, "Yoke wear", "Scratches, polish from the hands and chipped paint on both control wheels.",
               "Off: paint like new. Light: hand polish, fine scratches and a few small chips, as on an aircraft in daily service. Strong: more and "
               "longer scratches and bare metal at the edges. Each wheel has its own marks. The change is visible at once and the choice is kept "
               "between aircraft loads.",
               O_YWR, 3, SET.yoke_wear, +[](int v) { SET.yoke_wear = v; set_save(); });
  static const Opt O_YCL[2] = {{0, "Shown", false}, {1, "Removed", false}};
  y = row_list(x, y, w, "Yoke clipboards", "Metal chart plate with its clip in the middle of both control wheels.",
               "Removed takes the plate, the clip and their brackets off both control wheels, which leaves a free view of the hub and the panel "
               "behind it. The change is visible at once and the choice is kept between aircraft loads.",
               O_YCL, 2, SET.clip_hide, +[](int v) { SET.clip_hide = v ? 1 : 0; set_save(); });
  static const Opt O_YHB[2] = {{0, "Silver", false}, {1, "Black", false}};
  y = row_list(x, y, w, "Yoke hub covers", "Round cover in the middle of both control wheels.",
               "Silver: turned metal. Black: black plastic. With the clipboards shown the covers sit behind the plates and are hardly seen. The "
               "change is visible at once and the choice is kept between aircraft loads.",
               O_YHB, 2, SET.hub_blk, +[](int v) { SET.hub_blk = v ? 1 : 0; set_save(); });
  y = group(x, y, "Speed card");
  static const Opt O_CRD[2] = {{0, "Shown", false}, {1, "Removed", false}};
  y = row_list(x, y, w, "Speed card", "Printed speed booklet in the holder under the standby instrument.",
               "Removed takes the booklet away with its holder and lamp; two plain plates cover the column, as in an aircraft without the card. The "
               "take-off and landing speeds of this tablet are not affected. The change is visible at once and the choice is kept between "
               "aircraft loads.",
               O_CRD, 2, SET.card_hide, +[](int v) { SET.card_hide = v ? 1 : 0; set_save(); });
  return y;
}
static float cust_ext(float x, float y, float w) {
  y = group(x, y, "Exterior lights");
  static const Opt O_LMP[2] = {{0, "LED", false}, {1, "Halogen", false}};
  y = row_list(x, y, w, "Landing and taxi lights", "Light source of the lamps in the wings and on the nose gear.",
               "LED: cool white, on and off at once. Halogen: warm white bulbs behind a clear lens; they take a moment to come up, glow orange as "
               "they go out and are a little less bright. The change is visible at once and the choice is kept between aircraft loads.",
               O_LMP, 2, SET.ext_hal, +[](int v) { SET.ext_hal = v ? 1 : 0; set_save(); });
  static const Opt O_POS[2] = {{0, "Primary", false}, {1, "Secondary", false}};
  y = row_list(x, y, w, "Position lights", "IRL this switch is in the aft equipment bay which is not yet modelled.",
               "Selects the lamps in the wing tips and at the tail. Both lamps of each pair come on with the POSN switch; after about one second only "
               "the selected one stays on. The change is visible at once and the choice is kept between aircraft loads.",
               O_POS, 2, SET.pos_sec, +[](int v) { SET.pos_sec = v ? 1 : 0; set_save(); });
  return y;
}
static float cust_plac(float x, float y, float w) {
  y = group(x, y, "Placards");
  static const Opt O_PLT[3] = {{0, "By registration", false}, {1, "Label strip", false}, {2, "Engraved plate", false}};
  y = row_list(x, y, w, "Registration placard", "Style of the registration plates at both ends of the guidance panel.",
               "Label strip: cream strip with thin red-brown print, as seen on OE- aircraft. Engraved plate: small dark plate with white letters, "
               "as seen on SP- aircraft. By registration picks the style from the first letters. The text is always the aircraft's own "
               "registration (livery or simulator tail number).",
               O_PLT, 3, SET.plate, +[](int v) { SET.plate = v; set_save(); });
  static const Opt O_SPL[2] = {{0, "Shown", false}, {1, "Hidden", false}};
  y = row_list(x, y, w, "Airspeed limitations placard", "Black placard on the hood beside the guidance panel, both sides.",
               "Some aircraft carry the AIRSPEED LIMITATIONS placard at both ends of the hood, others do not. Hidden takes both placards away at "
               "once; the choice is kept between aircraft loads.",
               O_SPL, 2, SET.spd_hide, +[](int v) { SET.spd_hide = v ? 1 : 0; set_save(); });
  return y;
}
static const int kFailLv[4] = {0, 2, 1, 3};
static int fail_level() { for (int k = 0; k < 4; k++) if (kFailLv[k] == SET.rnd_fail) return k; return 0; }
static void set_fail(int v) { SET.rnd_fail = kFailLv[v < 0 ? 0 : v > 3 ? 3 : v]; set_save(); }
static float sec_realism(float x, float y, float w) {
  y = sec_title(x, y, w, "Realism", "Failures and effects that make the flight closer to the real thing.");
  static const Opt O_GST[2] = {{0, "Always", false}, {1, "Real aircraft", false}};
  static const Opt O_FAIL[4] = {{0, "Off", false}, {1, "Low", false}, {2, "Medium", false}, {3, "High", false}};
  y = row_list(x, y, w, "Failures", "How often random system failures happen.",
               "Random system failures during the flight. Single failures can be set in the Failures app. "
               "Low: one failure within 2 h, Medium: within 30 min, High: within 10 min (not while parked or taxiing).",
               O_FAIL, 4, fail_level(), set_fail);
  y = row_list(x, y, w, "Radar and terrain on the ground", "Weather radar and terrain picture before take-off.",
               "Always: both pictures work on the ground as soon as they are selected and the radar is warm. Real aircraft: with the weight on the wheels the "
               "radar stays in standby until STAB is pushed four times within 3 seconds, and there is no terrain picture on the ground while the radar is "
               "set to WX or MAP.",
               O_GST, 2, SET.gnd_stby, +[](int v) { SET.gnd_stby = v ? 1 : 0; set_save(); });
  return save_row(x, y, w);
}
static void set_wt(int v) { SET.wt_var = v; set_save(); }
static float st_units(float x, float y, float w) {
  y = sec_title(x, y, w, "Units & Weights", "Units of the whole aircraft, the standard masses of the load sheet and the certified weights.");
  static const Opt O_U[2] = {{0, "kg", false}, {1, "lb", false}};
  y = row_tiles(x, y, w, "Weight unit", "Every weight and fuel figure: tablet, engine display, MFD and FMS.", O_U, 2, SET.units_lb, set_units);
  static const Opt O_BARO[2] = {{0, "hPa", false}, {1, "inHg", false}};
  y = row_tiles(x, y, w, "PFD baro unit", "Unit of the altimeter setting on both PFDs (BARO knobs: 1 hPa or 0.01 inHg per click).", O_BARO, 2, SET.baro_in,
                set_baro_in);
  int d;
  y = row_stepper(x, y, w, "Passenger mass", "Standard mass of one passenger with carry-on bags (1 kg steps).", nullptr, wfmt(SET.pax_kg), &d);
  if (d) { SET.pax_kg = (int)clamp(SET.pax_kg + d, 60, 110); set_save(); }
  y = row_stepper(x, y, w, "Bag per passenger", "Checked baggage per passenger (1 kg steps).", nullptr, wfmt(SET.bag_kg), &d);
  if (d) { SET.bag_kg = (int)clamp(SET.bag_kg + d, 0, 30); set_save(); }
  static const Opt O_WT[kWtVarN] = {{4, "Low", false}, {0, "Basic", false}, {1, "Interm.", false}, {2, "High", false}, {3, "Enh. high", false}};
  y = row_tiles(x, y, w, "Certified weight variant", fmt("MTOW %s  MLW %s  MZFW %s", wfmt(MTOW()), wfmt(MLW()), wfmt(MZFW())), O_WT, kWtVarN, SET.wt_var, set_wt);
  return save_row(x, y, w);
}
typedef float (*PageFn)(float x, float y, float w);
struct Nav { const char *title; int glyph; const char *head; PageFn fn; };
enum { SET_N = 9 };
static const Nav SET_NAV[SET_N] = {
  {"Display", G_SUN, nullptr, st_display}, {"Personalization", G_IMAGE, nullptr, st_personal},
  {"Sound", G_VOLUME, nullptr, st_sound}, {"Accounts", G_USER, nullptr, st_accounts}, {"Units & Weights", G_LOAD, "AIRCRAFT", st_units},
  {"Controls", G_ROTATE, nullptr, sec_controls}, {"Customisation", G_PLANE, nullptr, sec_custom}, {"Realism", G_WARN, nullptr, sec_realism},
  {"About", G_INFO, nullptr, st_about}};
static_assert(SET_TAB_UNITS == 5 && SET_TAB_CONTROLS == 6 && SET_TAB_ABOUT == SET_N, "efb.h SET_TAB_* = SET_NAV positions");
static Scroll SCR[SET_N];
static Scroll SCR_ST;
float settings_scroll() {
  const int sel = app_tab_get(P_SET);
  return sel >= 1 && sel <= SET_N ? SCR[sel - 1].s : 0;
}
float state_scroll() { return SCR_ST.s; }
void draw_settings() {
  const SP &c = sp();
  float h;
  const float w = tu_begin(&h);
  g_w = w; g_h = h;
  int sel = app_tab_get(P_SET);
  if (sel < 1 || sel > SET_N) sel = 1;
  const bool narrow = w < 820;
  const float navw = narrow ? 70 : 280;
  Scroll &sc = SCR[sel - 1];
  scroll_begin(sc, navw, 0, w - navw, h);
  if ((SELP.on && SELP.s != sc.s) || (INFO.on && INFO.s != sc.s)) { SELP.on = false; INFO.on = false; }
  g_cur_s = sc.s;
  pops_prepass();
  // navigation
  rect(0, 0, navw, h, c.nav);
  clip(0, 0, navw, h);
  float yy = 14;
  for (int k = 1; k <= SET_N; k++) {
    const Nav &n = SET_NAV[k - 1];
    if (n.head || k == 1) {
      if (narrow) { rect(14, yy + 6, navw - 28, 1, c.line); yy += 14; }
      else { T(20, yy + 22, n.head ? n.head : "TABLET", 14, true, L, c.text3); yy += 38; }
    }
    if (k == sel) { rect(0, yy, navw, 48, Col{0, 0, 0, 0.06f}); rect(0, yy + 9, 4, 30, c.accent); }
    shell_glyph(n.glyph, 20, yy + 11, 26, c.text);
    if (!narrow) T(62, yy + 24, fit(n.title, 19, k == sel, navw - 72), 19, k == sel, L, c.text);
    char t[64]; std::snprintf(t, sizeof t, "nav:%s", n.title);
    if (hit(0, yy, navw, 48, t)) { app_tab(P_SET, k); SELP.on = false; INFO.on = false; }
    yy += 50;
  }
  unclip();
  // page (scrollable)
  sel = app_tab_get(P_SET);
  if (sel < 1 || sel > SET_N) sel = 1;
  Scroll &ps = SCR[sel - 1];
  clip(navw, 0, w - navw, h);
  const float y0 = 20 - ps.s;
  ps.ch = SET_NAV[sel - 1].fn(navw + 36, y0, w - navw - 72) - y0 + 40;
  scroll_end(ps, navw, 0, w - navw, h, "settings");
  if (g_page_top) { g_page_top = false; ps.drag = 0; ps.s = fminf(ps.s, g_cust_pin); }
  unclip();
  pops_draw();
  tu_view();
}

static int g_armed = -1;
static double g_armed_t = 0;
static void set_load_state(int v) {
  SET.def_state = v; save_settings();
  if (v >= LOAD_SLOT) toast(T_INFO, slot_info(v - LOAD_SLOT).pos ? "%s is loaded at the next aircraft load and moves the aircraft to its saved position." : "%s is loaded at the next aircraft load.", slot_name(v - LOAD_SLOT));
  else if (v < 0) toast(T_INFO, "When the aircraft loads: nothing is applied (the simulator / saved state decides).");
  else toast(T_INFO, "%s will be applied at the next aircraft load. To set the aircraft up now, use Apply now.", kStateName[v]);
}
static void info_row(float x, float y, float w, const char *label, const char *value, Col col) {
  T(x, y + 16, fit(label, 18, false, w * 0.5f), 18, false, L, sp().text2);
  T(x + w, y + 16, fit(value, 18, true, w * 0.5f), 18, true, R, col);
}
static const int kStGlyph[ST_N] = {G_POWER, G_PLUG, G_PLANE, G_PLANE};
static const char *const kColdAsk = "Covers and ties on in Cold & Dark:";
static float state_body(int kind, float cw) {        // text of a state, and its choice
  Lines LL; wrap(kStateDesc[kind], 17, false, cw - 36, LL);
  if (kind != ST_COLD) return LL.n * 23.f;
  Lines Q; wrap(kColdAsk, 17, true, cw - 36, Q);
  return (LL.n + Q.n) * 23.f + 50;
}
static float state_card(float x, float y, float cw, int kind, float h_min, bool with_default) {
  const SP &c = sp();
  Lines LL; wrap(kStateDesc[kind], 17, false, cw - 36, LL);
  const float h = fmaxf(h_min, 74 + state_body(kind, cw) + 72);
  const bool is_def = with_default && SET.def_state == kind;
  const Col tint = withA(c.accent, SET.dark ? 0.22f : 0.10f);
  card_t(x, y, cw, h, nullptr, is_def ? &tint : nullptr);
  circle(x + 38, y + 38, 20, c.accent);
  shell_glyph(kStGlyph[kind], x + 25, y + 25, 26, c.on_acc);
  T(x + 70, y + 38, fit(kStateName[kind], 22, true, cw - 90), 22, true, L, c.text);
  for (int n = 0; n < LL.n; n++) T(x + 18, y + 70 + n * 23, LL.s[n], 17, false, L, c.text2);
  if (kind == ST_COLD) {
    Lines Q; wrap(kColdAsk, 17, true, cw - 36, Q);
    const float yq = y + 74 + LL.n * 23, w2 = (cw - 36 - 12) / 2;
    for (int n = 0; n < Q.n; n++) T(x + 18, yq + 4 + n * 23, Q.s[n], 17, true, L, c.text);
    if (tbtn(x + 18, yq + Q.n * 23, w2, 40, "YES", "cold:covers:yes", SET.covers, false)) { walk::cold_covers(true); save_settings(); }
    if (tbtn(x + 30 + w2, yq + Q.n * 23, w2, 40, "NO", "cold:covers:no", !SET.covers, false)) { walk::cold_covers(false); save_settings(); }
  }
  const float by = y + h - 60;
  const char *why = nullptr;
  const bool ok = state_can_apply(kind, &why), busy = state_busy();
  const bool arm = g_armed == kind && now() - g_armed_t < 4;
  if (g_armed == kind && !arm) g_armed = -1;
  const float bw = with_default ? (cw - 36 - 12) / 2 : cw - 36;
  char tag[64]; std::snprintf(tag, sizeof tag, "apply:%s", kStateName[kind]);
  const Col amber = c.amber;
  if (tbtn(x + 18, by, bw, 44, arm ? "Tap again to confirm" : "Apply now", tag, !arm, !ok || busy, 18, arm ? &amber : nullptr)) {
    if (arm) { g_armed = -1; state_apply(kind); }
    else { g_armed = kind; g_armed_t = now(); }
  }
  if ((!ok || busy) && hit(x + 18, by, bw, 44, tag))   // greyed: a tap says why (no silent dead button)
    toast(T_INFO, "%s: %s", kStateName[kind], busy ? "another job is running - wait for it or Cancel it" : why ? why : "not possible now");
  if (!ok && !busy && why) T(x + 18, by - 14, fit(why, 14, false, cw - 36), 14, false, L, c.amber);
  if (with_default) {
    std::snprintf(tag, sizeof tag, "default:%s", kStateName[kind]);
    if (tbtn(x + 30 + bw, by, bw, 44, is_def ? "Default" : "Set as default", tag, false, false, 18, nullptr, is_def ? &c.accent : nullptr))
      set_load_state(is_def ? -1 : kind);
  }
  return h;
}
// a saved state: name, what it holds, position option, Load / Save / Default / Rename / Clear
static char g_nm[SLOT_NAME] = ""; static int g_nm_slot = -1;
static bool twice(int id) {              // the second tap within 4 s does it
  if (g_armed == id && now() - g_armed_t < 4) { g_armed = -1; return true; }
  g_armed = id; g_armed_t = now();
  return false;
}
static float slot_card(float x, float y, float cw, int n) {
  const SP &c = sp();
  const SlotInfo &s = slot_info(n);
  char tag[48];
  const bool busy = state_busy(), is_def = s.used && SET.def_state == LOAD_SLOT + n;
  const Col tint = withA(c.accent, SET.dark ? 0.22f : 0.10f), amber = c.amber;
  const char *why = nullptr;
  if (!s.used) {
    card_t(x, y, cw, 76, nullptr);
    circle(x + 38, y + 38, 20, c.accent, false, 2);
    T(x + 38, y + 38, fmt("%d", n + 1), 20, true, C, c.accent);
    T(x + 70, y + 38, "Empty", 20, false, L, c.text3);
    const bool ok = slot_can_save(&why);
    std::snprintf(tag, sizeof tag, "slot:%d:save", n + 1);
    if (tbtn(x + cw - 238, y + 16, 220, 44, "Save this state", tag, true, !ok)) slot_save(n);
    if (!ok && hit(x + cw - 238, y + 16, 220, 44, tag)) toast(T_INFO, "Not saved: %s", why ? why : "not possible now");
    return 76;
  }
  Lines LL; wrap(slot_text(n), 17, false, cw - 36, LL);
  const float h = 74 + LL.n * 23.f + 116;
  card_t(x, y, cw, h, nullptr, is_def ? &tint : nullptr);
  circle(x + 38, y + 38, 20, c.accent);
  T(x + 38, y + 38, fmt("%d", n + 1), 20, true, C, c.on_acc);
  T(x + 70, y + 38, fit(slot_name(n), 22, true, cw - 90), 22, true, L, c.text);
  for (int k = 0; k < LL.n; k++) T(x + 18, y + 70 + k * 23, LL.s[k], 17, false, L, c.text2);
  float yy = y + 64 + LL.n * 23;
  std::snprintf(tag, sizeof tag, "slot:%d:position", n + 1);
  T(x + 18, yy + 20, fit(s.pos ? "Position: loading moves the aircraft to where it was saved" : s.gnd ? "Position off: loading leaves the aircraft where it stands" : "Position off: loads in flight only, place and speed stay as they are", 17, s.pos, cw - 120), 17, s.pos, L, c.text);
  if (tgl(x + cw - 80, yy + 8, s.pos, tag)) slot_pos_set(n, !s.pos);
  yy += 52;
  const bool can = slot_can_load(n, &why);
  const float bw = (cw - 36 - 4 * 10) / 5;
  float bx = x + 18;
  auto arm = [&](int id) { return g_armed == id && now() - g_armed_t < 4; };
  const int a_load = 200 + n, a_save = 300 + n, a_clear = 400 + n;
  std::snprintf(tag, sizeof tag, "slot:%d:load", n + 1);
  if (tbtn(bx, yy, bw, 44, arm(a_load) ? "Confirm" : "Load now", tag, !arm(a_load), !can, 18, arm(a_load) ? &amber : nullptr) && twice(a_load)) slot_load(n);
  if (!can && hit(bx, yy, bw, 44, tag)) toast(T_INFO, "%s: %s", slot_name(n), why ? why : "not possible now");
  bx += bw + 10;
  const char *wsave = nullptr; const bool cs = slot_can_save(&wsave);
  std::snprintf(tag, sizeof tag, "slot:%d:save", n + 1);
  if (tbtn(bx, yy, bw, 44, arm(a_save) ? "Overwrite?" : "Save again", tag, false, !cs, 18, arm(a_save) ? &amber : nullptr) && twice(a_save)) slot_save(n);
  if (!cs && hit(bx, yy, bw, 44, tag)) toast(T_INFO, "Not saved: %s", wsave ? wsave : "not possible now");
  bx += bw + 10;
  std::snprintf(tag, sizeof tag, "slot:%d:default", n + 1);
  if (tbtn(bx, yy, bw, 44, is_def ? "Default" : "Set as default", tag, false, false, 18, nullptr, is_def ? &c.accent : nullptr)) set_load_state(is_def ? -1 : LOAD_SLOT + n);
  bx += bw + 10;
  std::snprintf(tag, sizeof tag, "slot:%d:rename", n + 1);
  if (tbtn(bx, yy, bw, 44, "Rename", tag, false, busy)) {
    std::snprintf(g_nm, sizeof g_nm, "%s", s.name); for (char *p = g_nm; *p; p++) if (*p == ' ') *p = '_'; else if (*p >= 'A' && *p <= 'Z') *p = (char)(*p + 32);
    g_nm_slot = n; keyboard_open(g_nm, SLOT_NAME, "Name of the saved state (_ = space)");
  }
  bx += bw + 10;
  std::snprintf(tag, sizeof tag, "slot:%d:clear", n + 1);
  if (tbtn(bx, yy, bw, 44, arm(a_clear) ? "Delete?" : "Clear", tag, false, busy, 18, arm(a_clear) ? &amber : nullptr) && twice(a_clear)) slot_clear(n);
  return h;
}
bool panel_restore_on();
void panel_restore_set(bool on);
bool panel_save_now();
bool panel_restore_now(const char **why);
double panel_saved_ago();
void draw_state_tab() {
  const SP &c = sp();
  const float W = g_tw, H = g_th, top = 57;
  g_w = W; g_h = H;
  Scroll &sc = SCR_ST;
  scroll_begin(sc, 0, top, W, H - top);
  clip(0, top, W, H - top);
  float y = top + 16 - sc.s;
  const float y_start = y, cw = W - 40;
  const int nr = (S.en.running[0] ? 1 : 0) + (S.en.running[1] ? 1 : 0);
  const bool gnd = S.on_ground, stp = stopped_on_ground(), job = state_busy();
  double lt; int lkind;
  const int last = state_last(&lt, &lkind);
  const bool show_last = !job && last > 0 && now() - lt < (last == 2 ? 120 : 20);
  const float hs = 50 + 4 * 34 + (job ? 78 : 0) + (show_last ? 34 : 0) + 10;
  card_t(20, y, cw, hs, "Now");
  const float rx = 38, rw = cw - 36;
  float ry = y + 46;
  info_row(rx, ry, rw, "Engines", fmt("%d of 2 running", nr), nr == 2 ? c.green : nr > 0 ? c.amber : c.text); ry += 34;
  info_row(rx, ry, rw, "APU", S.en.apu_run ? "running" : "off", S.en.apu_run ? c.green : c.text); ry += 34;
  const bool bats = lget("DH8D_BATT_MASTER") > 0.5;
  info_row(rx, ry, rw, "Batteries", bats ? "on" : "off", bats ? c.green : c.text); ry += 34;
  info_row(rx, ry, rw, "Position", !gnd ? "airborne" : stp ? "on the ground, stopped" : "moving", (gnd && stp) ? c.text : c.amber); ry += 34;
  if (g_nm_slot >= 0 && !keyboard_active()) {            // the keyboard was closed: OK leaves the new name here
    char was[SLOT_NAME]; std::snprintf(was, sizeof was, "%s", slot_info(g_nm_slot).name); for (char *p = was; *p; p++) if (*p == ' ') *p = '_'; else if (*p >= 'A' && *p <= 'Z') *p = (char)(*p + 32);
    if (std::strcmp(was, g_nm)) slot_rename(g_nm_slot, g_nm);
    g_nm_slot = -1;
  }
  if (job && slot_running()) {
    rect(rx, ry + 4, rw, 1, c.line2);
    T(rx, ry + 26, fit(fmt("Loading: %s", slot_name(slot_run_n())), 18, true, rw), 18, true, L, c.accent);
    rrect(rx, ry + 48, rw, 10, 5, c.track); rrect(rx, ry + 48, fmaxf(10, rw * slot_progress()), 10, 5, c.accent);
  } else if (job) {
    const int kind = state_kind();
    rect(rx, ry + 4, rw, 1, c.line2);
    T(rx, ry + 26, fit(fmt("In progress: %s  \xC2\xB7  %s", kStateName[kind < 0 ? 0 : kind], state_step()), 18, true, rw - 150), 18, true, L, c.accent);
    rrect(rx, ry + 48, rw - 150, 10, 5, c.track); rrect(rx, ry + 48, fmaxf(10, (rw - 150) * state_progress()), 10, 5, c.accent);
    if (tbtn(rx + rw - 130, ry + 14, 130, 42, "Cancel", "Cancel", false, false)) state_cancel();
  } else if (show_last) {
    const char *res = last == 1 ? "Done" : last == 2 ? fmt("incomplete - %s", state_last_note()) : state_last_note()[0] ? state_last_note() : "Cancelled";
    T(rx, ry + 18, fit(fmt("%s: %s", kStateName[lkind < 0 || lkind >= ST_N ? 0 : lkind], res), 18, true, rw), 18, true, L, last == 1 ? c.green : c.amber);
  }
  y += hs + 16;
  if (!(gnd && stp)) {
    rrect(20, y, cw, 50, 6, c.warn_bg); shell_glyph(G_WARN, 32, y + 11, 28, c.amber);
    T(72, y + 25, fit("These states: on the ground and stopped only", 18, false, cw - 70), 18, false, L, c.text);
    y += 66;
  }
  {
    const float cwi = (cw - 2 * 16) / 3;
    if (cwi < 320) for (int k = 0; k < 3; k++) y += state_card(20, y, cw, k, 0, true) + 16;      // tablet upright: one below the other
    else {
      float hmax = 0;
      for (int k = 0; k < 3; k++) hmax = fmaxf(hmax, 74 + state_body(k, cwi) + 72);
      for (int k = 0; k < 3; k++) state_card(20 + k * (cwi + 16), y, cwi, k, hmax, true);
      y += hmax + 16;
    }
    y += state_card(20, y, cw, ST_TAKEOFF, 0, false) + 16;
  }
  {
    Lines sn; wrap("Save the aircraft as it is now and go back to it later: switches, knobs and levers, systems, displays, FMS, load and balance, fuel, engines and their rating. "
                   "With Position on, loading also moves the aircraft to where it was saved, for example to an approach.", 16, false, cw - 36, sn);
    const float hn = 50 + sn.n * 21.f + 14;
    card_t(20, y, cw, hn, "My states");
    for (int n = 0; n < sn.n; n++) T(38, y + 56 + n * 21, sn.s[n], 16, false, L, c.text3);
    y += hn + 12;
    for (int n = 0; n < SLOT_N; n++) y += slot_card(20, y, cw, n) + 12;
    y += 8;
  }
  Lines note, note2;
  wrap("The chosen state is applied every time the aircraft loads, instead of the simulator's start state (about 4 s after loading). "
       "On the ground and stopped only. Running engines are shut down for Cold & dark and Turnaround. A start on the runway stays ready for takeoff. "
       "One of your own states with Position on moves the aircraft to where it was saved, whatever start was chosen.", 16, false, cw - 36, note);
  wrap("Choosing it here changes nothing now. To set the aircraft up now, use Apply now on a state above.", 16, false, cw - 36, note2);
  int kvs[4 + SLOT_N], n_kv = 0;
  for (int n = 0; n < 4; n++) kvs[n_kv++] = n - 1;
  for (int n = 0; n < SLOT_N; n++) if (slot_info(n).used) kvs[n_kv++] = LOAD_SLOT + n;
  const float hd = 50 + n_kv * 48 + 10 + (note.n + note2.n) * 21.f + 20;
  card_t(20, y, cw, hd, "When the aircraft loads");
  T(20 + cw - 18, y + 26, "applies at the next aircraft load", 16, true, R, c.accent);
  for (int n = 0; n < n_kv; n++) {
    const int kv = kvs[n];
    const float yy = y + 46 + n * 48;
    const bool on = SET.def_state == kv;
    circle(50, yy + 20, 11, on ? c.accent : c.text, false, 2); if (on) circle(50, yy + 20, 6, c.accent);
    const char *lab = kv < 0 ? "None (simulator / saved state decides)" : kv >= LOAD_SLOT ? fmt("%d  %s%s", kv - LOAD_SLOT + 1, slot_name(kv - LOAD_SLOT), slot_info(kv - LOAD_SLOT).pos ? "  (with position)" : "") : kStateName[kv];
    T(74, yy + 20, fit(lab, 20, on, cw - 100), 20, on, L, c.text);
    char t[64]; if (kv >= LOAD_SLOT) std::snprintf(t, sizeof t, "load:slot%d", kv - LOAD_SLOT + 1); else std::snprintf(t, sizeof t, "load:%s", kv < 0 ? "None" : kStateName[kv]);
    if (hit(30, yy, cw - 20, 44, t) && !on) set_load_state(kv);
  }
  float ty = y + 46 + n_kv * 48 + 8;
  for (int n = 0; n < note.n; n++) { T(38, ty + 10, note.s[n], 16, false, L, c.text3); ty += 21; }
  for (int n = 0; n < note2.n; n++) { T(38, ty + 10, note2.s[n], 16, true, L, c.text2); ty += 21; }
  y += hd + 20;
  {
    Lines pn;
    wrap("The cockpit is saved every 30 s: switches, fuel, radios, transponder code and failures. With this option on, the "
         "next load restores it - the last parked state (fuel included) when the aircraft loads parked with the engines off, "
         "or the last state when a saved flight loads at the same place.", 16, false, cw - 36, pn);
    const float hp = 50 + 44 + pn.n * 21.f + 12 + 40 + 60;
    card_t(20, y, cw, hp, "Panel state");
    const bool pon = panel_restore_on();
    T(38, y + 70, fit("Restore the cockpit at load", 20, pon, cw - 140), 20, pon, L, c.text);
    if (tgl(20 + cw - 80, y + 58, pon, "panel restore")) {
      panel_restore_set(!pon);
      toast(T_INFO, !pon ? "The saved cockpit is restored at the next load" : "The cockpit is no longer restored at load");
    }
    float py = y + 94;
    for (int n = 0; n < pn.n; n++) { T(38, py + 10, pn.s[n], 16, false, L, c.text3); py += 21; }
    py += 12;
    const double ago = panel_saved_ago();
    info_row(38, py, cw - 36, "Last saved", ago < 0 ? "not yet in this flight" : ago < 90 ? fmt("%.0f s ago", ago) : fmt("%.0f min ago", ago / 60),
             ago < 0 ? c.text3 : c.text);
    py += 40;
    const float pbw = (cw - 36 - 12) / 2;
    if (tbtn(38, py, pbw, 44, "Save now", "panel:save", false, false)) {
      const bool sv = panel_save_now();
      toast(sv ? T_OK : T_WARN, sv ? "Panel state saved" : "Panel state not saved: the work folder is not writable");
    }
    const bool pbusy = state_busy();
    if (tbtn(38 + pbw + 12, py, pbw, 44, "Restore now", "panel:restore", false, pbusy)) {
      const char *why = nullptr;
      if (panel_restore_now(&why)) toast(T_OK, "Panel state restored");
      else toast(T_INFO, "Panel state not restored: %s", why ? why : "not possible now");
    }
    if (pbusy && hit(38 + pbw + 12, py, pbw, 44, "panel:restore")) toast(T_INFO, "Restore now: an aircraft state job is running");
    y += hp + 20;
  }
  sc.ch = y - y_start + 16;
  scroll_end(sc, 0, top, W, H - top, "state");
  unclip();
}

}  // namespace efb
}  // namespace dh8d
