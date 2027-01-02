#include <MSFS/MSFS.h>
#include <MSFS/MSFS_Render.h>
#include <MSFS/Render/nanovg.h>
#include <MSFS/Legacy/gauges.h>
#include <cmath>
#include <cstdarg>
#include <cstdlib>
#include <cstring>
#include "efb.h"
#include "../../core/core_int.h"
#include "../../gfx/gfx.h"
#ifdef DH8D_EFB_SMOKE
#include "../clcal.h"
#include "../thrcal.h"
#include "../sys.h"
#include "../pwr.h"
#include "../afcs.h"
#include "../warn.h"
#include "../../sys/avx/fms_ctx.h"
#include <cstring>
#endif

namespace dh8d {
namespace efb {

// ---- input queue -----------------------------------------------------------------------------------------------------
Input INP;
struct Ev { int kind; float x, y; int n; };    // 1 tap, 2 wheel
static Ev Q[16];
static int QN = 0;
static bool g_held = false;
static float g_hx = 0, g_hy = 0;
static double g_used = -9;
void touch_clear() { g_used = dh8::run_time(); QN = 0; g_held = false; }              
void push_tap(float x, float y) { if (SET.tab_hide) return; g_used = dh8::run_time(); if (QN < 16) Q[QN++] = {1, x, y, 0}; }
void push_wheel(float x, float y, int n) { if (SET.tab_hide) return; g_used = dh8::run_time(); if (n && QN < 16) Q[QN++] = {2, x, y, n}; }
void set_held(bool h, float x, float y) { g_held = h && !SET.tab_hide; g_hx = x; g_hy = y; }
void screen_xy(float tx, float ty, float &x, float &y) { if (upright()) { x = SW - ty; y = tx; } else { x = tx; y = ty; } }   // upright: turned clockwise, the top of the texture is on the right
void screen_turn(bool up) {
  if (up == upright()) return;
  SW = up ? FH : FW; SH = up ? FW : FH;
  touch_clear(); shell_turned();
}
static void next_input() {
  INP.tap = false; INP.wheel = 0;
  INP.held = g_held; INP.hx = g_hx; INP.hy = g_hy;
  if (!QN) return;
  Ev e = Q[0];
  for (int i = 1; i < QN; i++) Q[i - 1] = Q[i];
  QN--;
  if (e.kind == 1) { INP.tap = true; INP.tx = e.x; INP.ty = e.y; }
  else { INP.wheel = e.n; INP.wx = e.x; INP.wy = e.y; }
}

void gauge_mouse(float tx, float ty, unsigned flags) {
  static bool down = false;
  float x, y; screen_xy(tx, ty, x, y);
  if (flags & MOUSE_LEFTSINGLE) return;   // arrives after the release: the press was already taken
  if (flags & MOUSE_LEFTDRAG) { if (!down) { down = true; push_tap(x, y); } set_held(true, x, y); return; }
  if (flags & MOUSE_LEFTRELEASE) { down = false; set_held(false, x, y); return; }
  if (flags & MOUSE_MOVE) { if (down) set_held(true, x, y); return; }
  if (flags & MOUSE_WHEEL_UP) push_wheel(x, y, 1);
  else if (flags & MOUSE_WHEEL_DOWN) push_wheel(x, y, -1);
}

// ---- hit list (taps resolve against widgets drawn this frame; also dumped by the smoke test) -------------------------------
// every record keeps its input layer and is clipped to the clip in force (a scrolled-out row is not a target); the
// smoke dump lists only the widgets that are really on top at their centre (shell_layer_at).
struct Hit { char tag[48]; float x, y, w, h; int layer; };
static Hit HITS[600];
static int HITN = 0;

namespace ui {
static int g_layer = LY_DESK;
int TAP_LAYER = -1, HELD_LAYER = -1, WHEEL_LAYER = -1;
static float VX = 0, VY = 0, VS = 1;                      // view transform: screen = V + local * VS
static bool g_bclip = false; static float g_bc[4];        // window content clip (screen px)
static bool g_clip = false; static float g_cc[4];         // effective clip (screen px)
static inline float SXf(float x) { return VX + x * VS; }
static inline float SYf(float y) { return VY + y * VS; }
}  // namespace ui
static void add_hit(const char *tag, float x, float y, float w, float h) {   // local rect
  using namespace ui;
  if (HITN >= 600) return;
  float X0 = SXf(x), Y0 = SYf(y), X1 = X0 + w * VS, Y1 = Y0 + h * VS;
  if (g_clip) { X0 = fmaxf(X0, g_cc[0]); Y0 = fmaxf(Y0, g_cc[1]); X1 = fminf(X1, g_cc[0] + g_cc[2]); Y1 = fminf(Y1, g_cc[1] + g_cc[3]); }
  if (X1 - X0 < 1 || Y1 - Y0 < 1) return;
  Hit &e = HITS[HITN++];
  std::snprintf(e.tag, sizeof e.tag, "%s", tag ? tag : "");
  e.x = X0; e.y = Y0; e.w = X1 - X0; e.h = Y1 - Y0; e.layer = g_layer;
}

namespace ui {

static int F_REG = 0, F_BOLD = 0, F_MONO = 0;
static bool g_input_on = true;

void layer(int l) { g_layer = l; }
int cur_layer() { return g_layer; }
void view(float ox, float oy, float s) { VX = ox; VY = oy; VS = s > 0 ? s : 1; }
void view_reset() { VX = 0; VY = 0; VS = 1; }
float view_s() { return VS; }
void view_get(float &ox, float &oy, float &s) { ox = VX; oy = VY; s = VS; }

Col rgb(unsigned hex, float a) { return Col{((hex >> 16) & 255) / 255.f, ((hex >> 8) & 255) / 255.f, (hex & 255) / 255.f, a}; }
const Pal &P() {
  static Pal dark, light; static bool init = false;
  if (!init) {
    init = true;
    dark = Pal{rgb(0x202021), rgb(0x2B2B2E), rgb(0x424247), rgb(0xF2F2F2), rgb(0xC2C2C7), rgb(0xD9F26B), rgb(0x1F3B2D),
               rgb(0x4D4D52), rgb(0x7FD38A), rgb(0xF2C14E), rgb(0xF0645A), rgb(0x4E7A5C)};
    light = Pal{rgb(0xF9F9F9), rgb(0xFFFFFF), rgb(0xE6E6E8), rgb(0x1C1C1C), rgb(0x616166), rgb(0x1F3B2D), rgb(0xF4F6EC),
                rgb(0xDBDBDE), rgb(0x0F8C33), rgb(0xB7791F), rgb(0xE81224), rgb(0x4E7A5C)};
  }
  if (SET.accent < 1 || SET.accent > 6 || SET.accent == 2) return SET.dark ? dark : light;
  static const unsigned kAcc[7] = {0, 0x0078D7, 0, 0xCA5010, 0x881798, 0xC239B3, 0x5F5F5F};
  static Pal out;
  out = SET.dark ? dark : light;
  out.accent = rgb(kAcc[SET.accent]); out.accent_txt = rgb(0xFFFFFF);
  return out;
}
static NVGcolor nc(Col c) { return nvgRGBAf(c.r, c.g, c.b, c.a); }
// ---- offline SVG recorder (smoke builds only: dh8defb_smoke_svg) ---------------------------------------------------------------
#ifdef DH8D_EFB_SMOKE
static bool g_svg = false;
static char *g_svgb = nullptr;
static int g_svgn = 0, g_svgcap = 0, g_svgclip = 0, g_svgdepth = 0;
static void svgf(const char *f, ...) __attribute__((format(printf, 1, 2)));
static void svgf(const char *f, ...) {
  if (!g_svg) return;
  if (g_svgcap - g_svgn < 2048) {
    int nc = g_svgcap ? g_svgcap * 2 : 1 << 20;
    char *nb = (char *)std::realloc(g_svgb, nc);
    if (!nb) return;
    g_svgb = nb; g_svgcap = nc;
  }
  va_list a; va_start(a, f);
  int n = std::vsnprintf(g_svgb + g_svgn, g_svgcap - g_svgn, f, a);
  va_end(a);
  if (n > 0 && n < g_svgcap - g_svgn) g_svgn += n;
}
static const char *svgc(Col c) {
  static char b[8][48]; static int k = 0; k = (k + 1) & 7;
  std::snprintf(b[k], 48, "rgba(%d,%d,%d,%.3f)", (int)(c.r * 255), (int)(c.g * 255), (int)(c.b * 255), c.a);
  return b[k];
}
static void svgtext(float x, float y, const char *s, float size, Col c, int align, int face) {
  if (!g_svg) return;
  svgf("<text x='%.1f' y='%.1f' font-size='%.1f' fill='%s' text-anchor='%s' font-family='%s' font-weight='%s'>", x, y, size, svgc(c),
       align == C ? "middle" : align == R ? "end" : "start", face == 2 ? "Consolas,monospace" : "Inter,Segoe UI,Arial", face == 1 ? "600" : "400");
  for (const char *p = s; *p; p++) {
    if (*p == '<') svgf("&lt;"); else if (*p == '>') svgf("&gt;"); else if (*p == '&') svgf("&amp;"); else if (*p == '\'') svgf("&apos;");
    else svgf("%c", *p);
  }
  svgf("</text>\n");
}
static void svg_clip_apply() {
  if (!g_svg) return;
  if (g_svgdepth) { svgf("</g>\n"); g_svgdepth = 0; }
  if (!g_clip) return;
  g_svgclip++;
  svgf("<clipPath id='c%d'><rect x='%.1f' y='%.1f' width='%.1f' height='%.1f'/></clipPath><g clip-path='url(#c%d)'>\n", g_svgclip, g_cc[0], g_cc[1], g_cc[2], g_cc[3], g_svgclip);
  g_svgdepth = 1;
}
#define SVG(...) svgf(__VA_ARGS__)
#else
#define SVG(...) ((void)0)
#define svgtext(...) ((void)0)
#define svg_clip_apply() ((void)0)
#endif

// ---- batches: in the SDK NanoVG every nvgFill / nvgStroke is one host render call, so a glyph (or all the glyphs /
// pills / badges of the desktop) is built as one path: one fill call + one stroke call. Any immediate primitive, text or
// clip change while a batch is open flushes it first (draw order is kept).
namespace {
enum { BK_LINE = 1, BK_CIRCLE, BK_ARC, BK_RFRAME, BK_DOT, BK_RRECT, BK_POLY };
struct BCmd { unsigned char k, n; float a[5]; int p; };   // device px, y up (the g:: frame)
BCmd g_bs[320], g_bf[320];
int g_bsn = 0, g_bfn = 0, g_bpn = 0;
float g_bpts[1280];
bool g_bon = false;
Col g_bsc, g_bfc;
float g_blw = 1;
}  // namespace
static void batch_replay() {
  NVGcontext *vg = dh8::g::vg();
  if (vg && g_bfn && g_bfc.a > 0) {
    nvgBeginPath(vg);
    for (int i = 0; i < g_bfn; i++) {
      const BCmd &c = g_bf[i];
      if (c.k == BK_DOT) nvgCircle(vg, c.a[0], c.a[1], c.a[2]);
      else if (c.k == BK_RRECT) { if (c.a[4] > 0.5f) nvgRoundedRect(vg, c.a[0], c.a[1], c.a[2], c.a[3], c.a[4]); else nvgRect(vg, c.a[0], c.a[1], c.a[2], c.a[3]); }
      else if (c.k == BK_POLY) {
        nvgMoveTo(vg, g_bpts[c.p], g_bpts[c.p + 1]);
        for (int j = 1; j < c.n; j++) nvgLineTo(vg, g_bpts[c.p + 2 * j], g_bpts[c.p + 2 * j + 1]);
        nvgClosePath(vg);
      }
    }
    nvgFillColor(vg, nc(g_bfc)); nvgFill(vg);
  }
  if (vg && g_bsn && g_bsc.a > 0) {
    nvgSave(vg);
    nvgBeginPath(vg);
    for (int i = 0; i < g_bsn; i++) {
      const BCmd &c = g_bs[i];
      if (c.k == BK_LINE) { nvgMoveTo(vg, c.a[0], c.a[1]); nvgLineTo(vg, c.a[2], c.a[3]); }
      else if (c.k == BK_CIRCLE) nvgCircle(vg, c.a[0], c.a[1], c.a[2]);
      else if (c.k == BK_ARC) {   // a[3] = start, a[4] = end (radians, y-up), increasing
        nvgMoveTo(vg, c.a[0] + std::cos(c.a[3]) * c.a[2], c.a[1] + std::sin(c.a[3]) * c.a[2]);
        nvgArc(vg, c.a[0], c.a[1], c.a[2], c.a[3], c.a[4], NVG_CW);
      } else if (c.k == BK_RFRAME) nvgRoundedRect(vg, c.a[0], c.a[1], c.a[2], c.a[3], c.a[4]);
    }
    nvgLineCap(vg, NVG_ROUND); nvgLineJoin(vg, NVG_ROUND);
    nvgStrokeWidth(vg, g_blw); nvgStrokeColor(vg, nc(g_bsc)); nvgStroke(vg);
    nvgRestore(vg);
  }
  g_bsn = g_bfn = g_bpn = 0;
}
void batch_end() { if (!g_bon) return; g_bon = false; batch_replay(); }
void batch_begin(Col stroke, float lw, Col fill) {
  batch_end();
  g_bon = true; g_bsc = stroke; g_bfc = fill; g_blw = fmaxf(1, lw * VS);
}
bool batch_open() { return g_bon; }
bool batch_is(Col stroke, Col fill) {
  return g_bon && g_bsc.r == stroke.r && g_bsc.g == stroke.g && g_bsc.b == stroke.b && g_bsc.a == stroke.a && g_bfc.r == fill.r && g_bfc.g == fill.g &&
         g_bfc.b == fill.b && g_bfc.a == fill.a;
}
static BCmd *bs_add(int k) { if (g_bsn >= 320) batch_replay(); BCmd &c = g_bs[g_bsn++]; c.k = (unsigned char)k; c.n = 0; c.p = 0; return &c; }
static BCmd *bf_add(int k) { if (g_bfn >= 320) batch_replay(); BCmd &c = g_bf[g_bfn++]; c.k = (unsigned char)k; c.n = 0; c.p = 0; return &c; }
void b_line(float x1, float y1, float x2, float y2) {
  if (!g_bon) return;
  BCmd *c = bs_add(BK_LINE);
  c->a[0] = SXf(x1); c->a[1] = SH - SYf(y1); c->a[2] = SXf(x2); c->a[3] = SH - SYf(y2);
  SVG("<line x1='%.1f' y1='%.1f' x2='%.1f' y2='%.1f' stroke='%s' stroke-width='%.1f' stroke-linecap='round'/>\n", c->a[0], SH - c->a[1], c->a[2], SH - c->a[3], svgc(g_bsc), g_blw);
}
void b_circle(float x, float y, float r) {
  if (!g_bon) return;
  BCmd *c = bs_add(BK_CIRCLE);
  c->a[0] = SXf(x); c->a[1] = SH - SYf(y); c->a[2] = r * VS;
  SVG("<circle cx='%.1f' cy='%.1f' r='%.1f' fill='none' stroke='%s' stroke-width='%.1f'/>\n", c->a[0], SH - c->a[1], c->a[2], svgc(g_bsc), g_blw);
}
void b_arc(float x, float y, float r, float a0, float sweep) {   // screen degrees as arc()
  if (!g_bon || sweep <= 0) return;
  BCmd *c = bs_add(BK_ARC);
  c->a[0] = SXf(x); c->a[1] = SH - SYf(y); c->a[2] = r * VS;
  c->a[3] = -(a0 + sweep) * 0.0174533f; c->a[4] = -a0 * 0.0174533f;
#ifdef DH8D_EFB_SMOKE
  if (g_svg) {
    const float a = a0 * 0.0174533f, b = (a0 + sweep) * 0.0174533f, X = c->a[0], Y = SH - c->a[1], R = c->a[2];
    svgf("<path d='M %.1f %.1f A %.1f %.1f 0 %d 1 %.1f %.1f' fill='none' stroke='%s' stroke-width='%.1f' stroke-linecap='round'/>\n", X + std::cos(a) * R,
         Y + std::sin(a) * R, R, R, sweep > 180 ? 1 : 0, X + std::cos(b) * R, Y + std::sin(b) * R, svgc(g_bsc), g_blw);
  }
#endif
}
void b_rframe(float x, float y, float w, float h, float r) {
  if (!g_bon) return;
  BCmd *c = bs_add(BK_RFRAME);
  const float X = SXf(x), Y = SYf(y), W = w * VS, H = h * VS;
  c->a[0] = X; c->a[1] = SH - Y - H; c->a[2] = W; c->a[3] = H; c->a[4] = r * VS;
  SVG("<rect x='%.1f' y='%.1f' width='%.1f' height='%.1f' rx='%.1f' fill='none' stroke='%s' stroke-width='%.1f'/>\n", X, Y, W, H, r * VS, svgc(g_bsc), g_blw);
}
void b_dot(float x, float y, float r) {
  if (!g_bon) return;
  BCmd *c = bf_add(BK_DOT);
  c->a[0] = SXf(x); c->a[1] = SH - SYf(y); c->a[2] = r * VS;
  SVG("<circle cx='%.1f' cy='%.1f' r='%.1f' fill='%s'/>\n", c->a[0], SH - c->a[1], c->a[2], svgc(g_bfc));
}
void b_rrect(float x, float y, float w, float h, float r) {
  if (!g_bon) return;
  BCmd *c = bf_add(BK_RRECT);
  const float X = SXf(x), Y = SYf(y), W = w * VS, H = h * VS;
  c->a[0] = X; c->a[1] = SH - Y - H; c->a[2] = W; c->a[3] = H; c->a[4] = r * VS;
  SVG("<rect x='%.1f' y='%.1f' width='%.1f' height='%.1f' rx='%.1f' fill='%s'/>\n", X, Y, W, H, r * VS, svgc(g_bfc));
}
void b_poly(const float *xy, int n) {
  if (!g_bon || n < 3 || n > 32) return;
  if (g_bpn + 2 * n > 1280) batch_replay();
  BCmd *c = bf_add(BK_POLY);
  c->n = (unsigned char)n; c->p = g_bpn;
  for (int i = 0; i < n; i++) { g_bpts[g_bpn++] = SXf(xy[2 * i]); g_bpts[g_bpn++] = SH - SYf(xy[2 * i + 1]); }
#ifdef DH8D_EFB_SMOKE
  if (g_svg) { svgf("<polygon points='"); for (int i = 0; i < n; i++) svgf("%.1f,%.1f ", g_bpts[c->p + 2 * i], SH - g_bpts[c->p + 2 * i + 1]); svgf("' fill='%s'/>\n", svgc(g_bfc)); }
#endif
}
void b_quad_line(float x1, float y1, float x2, float y2, float w) {   // a thick line as a filled quad (joins the fill batch)
  const float dx = x2 - x1, dy = y2 - y1, l = std::sqrt(dx * dx + dy * dy);
  if (l <= 0) return;
  const float nx = -dy / l * w / 2, ny = dx / l * w / 2;
  const float q[8] = {x1 + nx, y1 + ny, x2 + nx, y2 + ny, x2 - nx, y2 - ny, x1 - nx, y1 - ny};
  b_poly(q, 4);
}
#define BFLUSH() do { if (g_bon) batch_end(); } while (0)

// ---- clip (local rect; always inside the window content clip) ------------------------------------------------------------
static float g_dev[6] = {1, 0, 0, 1, 0, 0};                
void scissor(NVGcontext *vg, float x, float y, float w, float h, bool inside) {   // screen px, y down. Set in the axes of the texture: the clip itself is never a turned one
  float m[6]; nvgCurrentTransform(vg, m);
  nvgResetTransform(vg); nvgTransform(vg, g_dev[0], g_dev[1], g_dev[2], g_dev[3], g_dev[4], g_dev[5]);
  const float X = upright() ? y : x, Y = upright() ? x : SH - y - h, W = upright() ? h : w, H = upright() ? w : h;
  if (inside) nvgIntersectScissor(vg, X, Y, W, H); else nvgScissor(vg, X, Y, W, H);
  nvgResetTransform(vg); nvgTransform(vg, m[0], m[1], m[2], m[3], m[4], m[5]);
}
static void clip_set(bool on, float x, float y, float w, float h) {   // screen px
  BFLUSH();
  if (on && g_bclip) {
    const float x1 = fminf(x + w, g_bc[0] + g_bc[2]), y1 = fminf(y + h, g_bc[1] + g_bc[3]);
    x = fmaxf(x, g_bc[0]); y = fmaxf(y, g_bc[1]); w = fmaxf(0, x1 - x); h = fmaxf(0, y1 - y);
  } else if (!on && g_bclip) { on = true; x = g_bc[0]; y = g_bc[1]; w = g_bc[2]; h = g_bc[3]; }
  g_clip = on;
  if (on) { g_cc[0] = x; g_cc[1] = y; g_cc[2] = w; g_cc[3] = h; if (dh8::g::vg()) scissor(dh8::g::vg(), x, y, w, h, false); }
  else dh8::g::unclip();
  svg_clip_apply();
}
void base_clip(float x, float y, float w, float h) {
  g_bclip = w > 0 && h > 0;
  if (g_bclip) { g_bc[0] = x; g_bc[1] = y; g_bc[2] = w; g_bc[3] = h; }
  clip_set(false, 0, 0, 0, 0);
}
void clip(float x, float y, float w, float h) { clip_set(true, SXf(x), SYf(y), w * VS, h * VS); }
void unclip() { clip_set(false, 0, 0, 0, 0); }

// ---- primitives (local px through the view) -------------------------------------------------------------------------------
void rect(float x, float y, float w, float h, Col c) {
  BFLUSH();
  const float X = SXf(x), Y = SYf(y), W = w * VS, H = h * VS;
  dh8::g::rect(X, SH - Y - H, W, H, c);
  SVG("<rect x='%.1f' y='%.1f' width='%.1f' height='%.1f' fill='%s'/>\n", X, Y, W, H, svgc(c));
}
void rrect(float x, float y, float w, float h, float r, Col c) {
  BFLUSH();
  const float X = SXf(x), Y = SYf(y), W = w * VS, H = h * VS, Rr = r * VS;
  SVG("<rect x='%.1f' y='%.1f' width='%.1f' height='%.1f' rx='%.1f' fill='%s'/>\n", X, Y, W, H, Rr, svgc(c));
  NVGcontext *vg = dh8::g::vg();
  if (!vg || c.a <= 0) return;
  nvgBeginPath(vg); nvgRoundedRect(vg, X, SH - Y - H, W, H, Rr); nvgFillColor(vg, nc(c)); nvgFill(vg);
}
unsigned pictures = 0;
bool picture(const char *rel, float x, float y, float w, float h, bool covers) {
  BFLUSH();
  const float X = SXf(x), Y = SYf(y), W = w * VS, H = h * VS;
  SVG("<image x='%.1f' y='%.1f' width='%.1f' height='%.1f' href='%s'/>\n", X, Y, W, H, rel);
  int iw, ih; const int im = dh8::g::image(rel, covers ? dh8::g::COVERS : dh8::g::ASSETS);
  if (!dh8::g::tex_size(im, iw, ih)) return false;
  dh8::g::tex(im, X, SH - Y - H, W, H);
  return true;
}
void rframe(float x, float y, float w, float h, float r, Col c, float lw) {
  BFLUSH();
  const float X = SXf(x), Y = SYf(y), W = w * VS, H = h * VS, Rr = r * VS, LW = fmaxf(1, lw * VS);
  SVG("<rect x='%.1f' y='%.1f' width='%.1f' height='%.1f' rx='%.1f' fill='none' stroke='%s' stroke-width='%.1f'/>\n", X, Y, W, H, Rr, svgc(c), LW);
  NVGcontext *vg = dh8::g::vg();
  if (!vg || c.a <= 0) return;
  nvgBeginPath(vg); nvgRoundedRect(vg, X, SH - Y - H, W, H, Rr); nvgStrokeColor(vg, nc(c)); nvgStrokeWidth(vg, LW); nvgStroke(vg);
}
void line(float x1, float y1, float x2, float y2, Col c, float lw) {
  BFLUSH();
  const float X1 = SXf(x1), Y1 = SYf(y1), X2 = SXf(x2), Y2 = SYf(y2), LW = fmaxf(1, lw * VS);
  dh8::g::line(X1, SH - Y1, X2, SH - Y2, c, LW);
  SVG("<line x1='%.1f' y1='%.1f' x2='%.1f' y2='%.1f' stroke='%s' stroke-width='%.1f' stroke-linecap='round'/>\n", X1, Y1, X2, Y2, svgc(c), LW);
}
void circle(float x, float y, float r, Col c, bool fill, float lw) {
  BFLUSH();
  const float X = SXf(x), Y = SYf(y), Rr = r * VS, LW = fmaxf(1, lw * VS);
  dh8::g::circle(X, SH - Y, Rr, fill, c, LW);
  if (fill) SVG("<circle cx='%.1f' cy='%.1f' r='%.1f' fill='%s'/>\n", X, Y, Rr, svgc(c));
  else SVG("<circle cx='%.1f' cy='%.1f' r='%.1f' fill='none' stroke='%s' stroke-width='%.1f'/>\n", X, Y, Rr, svgc(c), LW);
}
void tri(float x1, float y1, float x2, float y2, float x3, float y3, Col c) {
  BFLUSH();
  const float X1 = SXf(x1), Y1 = SYf(y1), X2 = SXf(x2), Y2 = SYf(y2), X3 = SXf(x3), Y3 = SYf(y3);
  dh8::g::tri(X1, SH - Y1, X2, SH - Y2, X3, SH - Y3, c);
  SVG("<polygon points='%.1f,%.1f %.1f,%.1f %.1f,%.1f' fill='%s'/>\n", X1, Y1, X2, Y2, X3, Y3, svgc(c));
}
void poly(const float *xy, int n, Col c) {
  BFLUSH();
  if (n < 3 || n > 32) return;
  float b[64];
  for (int i = 0; i < n; i++) { b[2 * i] = SXf(xy[2 * i]); b[2 * i + 1] = SH - SYf(xy[2 * i + 1]); }
  dh8::g::poly(b, n, c);
#ifdef DH8D_EFB_SMOKE
  if (g_svg) { svgf("<polygon points='"); for (int i = 0; i < n; i++) svgf("%.1f,%.1f ", b[2 * i], SH - b[2 * i + 1]); svgf("' fill='%s'/>\n", svgc(c)); }
#endif
}
void grad_rect(float x, float y, float w, float h, Col top, Col bot) {   // vertical gradient, one render call
  BFLUSH();
  const float X = SXf(x), Y = SYf(y), W = w * VS, H = h * VS;
#ifdef DH8D_EFB_SMOKE
  if (g_svg) {
    static int gid = 0; gid++;
    svgf("<defs><linearGradient id='lg%d' x1='0' y1='0' x2='0' y2='1'><stop offset='0' stop-color='%s'/><stop offset='1' stop-color='%s'/></linearGradient></defs>", gid, svgc(top), svgc(bot));
    svgf("<rect x='%.1f' y='%.1f' width='%.1f' height='%.1f' fill='url(#lg%d)'/>\n", X, Y, W, H, gid);
  }
#endif
  NVGcontext *vg = dh8::g::vg();
  if (!vg) return;
  NVGpaint pt = nvgLinearGradient(vg, X, SH - Y, X, SH - Y - H, nc(top), nc(bot));
  nvgBeginPath(vg); nvgRect(vg, X, SH - Y - H, W, H); nvgFillPaint(vg, pt); nvgFill(vg);
}
void arc(float x, float y, float r, float a0, float sweep, Col c, float lw) {
  BFLUSH();
  const float X = SXf(x), Y = SYf(y), Rr = r * VS, LW = fmaxf(1, lw * VS);
  dh8::g::arc_line(X, SH - Y, Rr, -(a0 + sweep), sweep, c, LW);
#ifdef DH8D_EFB_SMOKE
  if (g_svg) {
    const float a = a0 * 0.0174533f, b = (a0 + sweep) * 0.0174533f;
    SVG("<path d='M %.1f %.1f A %.1f %.1f 0 %d 1 %.1f %.1f' fill='none' stroke='%s' stroke-width='%.1f'/>\n", X + std::cos(a) * Rr, Y + std::sin(a) * Rr,
        Rr, Rr, sweep > 180 ? 1 : 0, X + std::cos(b) * Rr, Y + std::sin(b) * Rr, svgc(c), LW);
  }
#endif
}
void shadow(float x, float y, float w, float h, float r, float strength) {   // soft drop shadow (3 rings)
  for (int k = 3; k >= 1; k--) rrect(x - k * 2, y - k * 2 + 3, w + k * 4, h + k * 4, r + k * 2, Col{0, 0, 0, 0.045f * strength});
}
void text(float x, float y, const char *s, float size, Col c, int align, bool bold) {
  BFLUSH();
  const float X = SXf(x), Y = SYf(y), Z = size * VS;
  dh8::g::text(bold ? F_BOLD : F_REG, X, SH - Y, s, Z, c, align);
  svgtext(X, Y, s, Z, c, align, bold ? 1 : 0);
}
void textf(float x, float y, float size, Col c, int align, const char *fmt, ...) {
  char b[256]; va_list a; va_start(a, fmt); std::vsnprintf(b, sizeof b, fmt, a); va_end(a);
  text(x, y, b, size, c, align);
}
void mono(float x, float y, const char *s, float size, Col c, int align) {
  BFLUSH();
  const float X = SXf(x), Y = SYf(y), Z = size * VS;
  dh8::g::text(F_MONO, X, SH - Y, s, Z, c, align); svgtext(X, Y, s, Z, c, align, 2);
}
#ifdef DH8D_EFB_SMOKE   // fonts are not loaded offline: estimate widths so wrapping / fitting behaves like the sim
static float est_w(const char *s, float size, float k) { return (float)std::strlen(s) * size * k; }
float text_w(const char *s, float size) { float w = dh8::g::text_w(F_REG, s, size); return w > 0 ? w : est_w(s, size, 0.52f); }
float text_wb(const char *s, float size) { float w = dh8::g::text_w(F_BOLD, s, size); return w > 0 ? w : est_w(s, size, 0.56f); }
#else
float text_w(const char *s, float size) { return dh8::g::text_w(F_REG, s, size); }
float text_wb(const char *s, float size) { return dh8::g::text_w(F_BOLD, s, size); }
#endif

static bool inside_clip(float X, float Y) { return !g_clip || (X >= g_cc[0] && X < g_cc[0] + g_cc[2] && Y >= g_cc[1] && Y < g_cc[1] + g_cc[3]); }
static bool tapped(float x, float y, float w, float h) {
  if (!g_input_on || !INP.tap || g_layer != TAP_LAYER) return false;
  const float X = SXf(x), Y = SYf(y);
  if (INP.tx >= X && INP.tx < X + w * VS && INP.ty >= Y && INP.ty < Y + h * VS && inside_clip(INP.tx, INP.ty)) { INP.tap = false; return true; }
  return false;
}
bool pressing(float x, float y, float w, float h) {
  if (!INP.held || g_layer != HELD_LAYER) return false;
  const float X = SXf(x), Y = SYf(y);
  return INP.hx >= X && INP.hx < X + w * VS && INP.hy >= Y && INP.hy < Y + h * VS;
}
static Col shade(Col c, float k) { return Col{c.r * k, c.g * k, c.b * k, c.a}; }
bool hit(float x, float y, float w, float h, const char *tag) { add_hit(tag, x, y, w, h); return tapped(x, y, w, h); }
bool button(float x, float y, float w, float h, const char *label, int style, bool enabled, float size) {
  return button_t(x, y, w, h, label, label, style, enabled, size);
}
bool button_t(float x, float y, float w, float h, const char *label, const char *tag, int style, bool enabled, float size) {   // own hit tag
  const Pal &p = P();
  Col bg = p.card2, fg = p.text;
  bool bold = false;
  if (style == B_ACCENT) { bg = p.accent; fg = p.accent_txt; bold = true; }
  else if (style == B_WARN) { bg = p.bad; fg = rgb(0xFFFFFF); bold = true; }
  else if (style == B_ON) { bg = p.mid; fg = rgb(0xFFFFFF); bold = true; }
  else if (style == B_GHOST) { bg = Col{0, 0, 0, 0}; }
  if (!enabled) { bg.a *= 0.45f; fg.a *= 0.45f; }
  else if (pressing(x, y, w, h)) bg = style == B_GHOST ? Col{p.line.r, p.line.g, p.line.b, 0.6f} : shade(bg, 0.85f);
  if (bg.a > 0) rrect(x, y, w, h, 6, bg);
  if (style == B_GHOST) rframe(x + 1, y + 1, w - 2, h - 2, 6, enabled ? p.sub : p.line, 2);
  text(x + w / 2, y + h / 2 + size * 0.36f, label, size, fg, C, bold);
  if (!enabled) return false;
  add_hit(tag, x, y, w, h);
  return tapped(x, y, w, h);
}
bool toggle(float x, float y, float w, const char *label, bool on, bool enabled, float size) {
  const Pal &p = P();
  const float room = w - 96 - 10, tw = text_w(label, size), fs = tw > room && room > 0 ? std::fmax(20, size * room / tw) : size;   // a long label gets smaller, never runs under the switch
  text(x, y + 40, label, fs, enabled ? p.text : p.sub);
  const float sx = x + w - 96, sy = y + 10;
  if (on) { rrect(sx, sy, 96, 44, 22, enabled ? p.accent : p.line); circle(sx + 74, sy + 22, 12, p.accent_txt); }
  else { rframe(sx + 1.5f, sy + 1.5f, 93, 41, 20.5f, enabled ? p.text : p.sub, 3); circle(sx + 22, sy + 22, 12, enabled ? p.text : p.sub); }
  if (!enabled) return false;
  char t[64]; std::snprintf(t, sizeof t, "toggle:%s", label);
  add_hit(t, x, y, w, 64);
  return tapped(x, y, w, 64);
}
static void pm_glyph(float cx, float cy, int step) {   // - / + / -- / ++ as strokes into the open batch (crisp at any scale)
  const int n = step == 10 || step == -10 ? 2 : 1;
  for (int k = 0; k < n; k++) {
    const float x = cx + (n == 2 ? (k ? 9 : -9) : 0), r = n == 2 ? 7 : 10;
    b_line(x - r, cy, x + r, cy);
    if (step > 0) b_line(x, cy - r, x, cy + r);
  }
}
bool stepper(float x, float y, float w, const char *label, const char *value, int *delta, bool big) {
  const Pal &p = P();
  *delta = 0;
  text(x, y + 40, label, 28, p.sub);
  const float bw = 64, vx = x + w - (big ? 4 : 2) * (bw + 8) - 200;
  text(vx + 190, y + 42, value, 32, p.text, R, true);
  char t[80];
  const int steps[4] = {-10, -1, 1, 10};
  const int k0 = big ? 0 : 1, k1 = big ? 4 : 3;
  // the button faces in one fill call (a pressed one on top), the -/+ glyphs in one stroke call
  batch_begin(p.text, 0, p.card2);
  for (int k = k0; k < k1; k++) b_rrect(vx + 208 + (k - k0) * (bw + 8), y + 4, bw, 54, 6);
  batch_end();
  for (int k = k0; k < k1; k++) { const float bx = vx + 208 + (k - k0) * (bw + 8); if (pressing(bx, y + 4, bw, 54)) rrect(bx, y + 4, bw, 54, 6, shade(p.card2, 0.85f)); }
  batch_begin(p.text, 4, p.text);
  for (int k = k0; k < k1; k++) pm_glyph(vx + 208 + (k - k0) * (bw + 8) + bw / 2, y + 31, steps[k]);
  batch_end();
  for (int k = k0; k < k1; k++) {
    const float bx = vx + 208 + (k - k0) * (bw + 8);
    const char *lab = steps[k] == -10 ? "--" : steps[k] == -1 ? "-" : steps[k] == 1 ? "+" : "++";
    std::snprintf(t, sizeof t, "%s %s", label, lab);
    add_hit(t, bx, y + 4, bw, 54);
    if (tapped(bx, y + 4, bw, 54)) *delta = steps[k];
  }
  return *delta != 0;
}
bool slider(float x, float y, float w, double *v, double lo, double hi) {
  const Pal &p = P();
  const double f = clamp((*v - lo) / (hi - lo), 0, 1);
  rrect(x, y + 28, w, 8, 4, p.line);
  rrect(x, y + 28, (float)(w * f), 8, 4, p.accent);
  circle((float)(x + w * f), y + 32, 18, p.accent);
  circle((float)(x + w * f), y + 32, 7, p.accent_txt);
  add_hit("slider", x - 20, y, w + 40, 64);
  bool ch = false;
  const bool tp = tapped(x - 20, y, w + 40, 64);
  const bool hd = pressing(x - 30, y - 20, w + 60, 104);
  if (tp || hd) {
    const float px = ((hd ? INP.hx : INP.tx) - SXf(0)) / VS;
    double nv = lo + clamp((px - x) / w, 0, 1) * (hi - lo);
    if (nv != *v) { *v = nv; ch = true; }
  }
  return ch;
}
void card(float x, float y, float w, float h, const char *title) {
  const Pal &p = P();
  rrect(x, y + 2, w, h, 10, Col{0, 0, 0, SET.dark ? 0.25f : 0.07f});
  rrect(x, y, w, h, 10, p.card);
  if (title) text(x + 24, y + 44, title, 29, p.text, L, true);
}
void kv(float x, float y, float w, const char *k, const char *v, Col vc, float size) {
  const Pal &p = P();
  text(x, y, k, size, p.sub);
  text(x + w, y, v, size, vc, R, true);
}
void bar(float x, float y, float w, float h, double frac, Col c) {
  rrect(x, y, w, h, h / 2, P().line);
  if (frac > 0) rrect(x, y, (float)(w * clamp(frac, 0, 1)), h, h / 2, c);
}
int wheel(float x, float y, float w, float h) {
  if (!g_input_on || !INP.wheel || g_layer != WHEEL_LAYER) return 0;
  const float X = SXf(x), Y = SYf(y);
  if (INP.wx >= X && INP.wx < X + w * VS && INP.wy >= Y && INP.wy < Y + h * VS) { int n = INP.wheel; INP.wheel = 0; return n; }
  return 0;
}

static char *KB_BUF = nullptr; static int KB_CAP = 0; static char KB_TMP[64]; static const char *KB_TITLE = "";
void keyboard_open(char *buf, int cap, const char *title) {
  KB_BUF = buf; KB_CAP = cap < (int)sizeof KB_TMP ? cap : (int)sizeof KB_TMP; KB_TITLE = title;
  std::snprintf(KB_TMP, KB_CAP, "%s", buf);
}
bool keyboard_active() { return KB_BUF != nullptr; }
void keyboard_draw() {
  if (!KB_BUF) return;
  view_reset(); base_clip(0, 0, 0, 0); layer(LY_KB);
  const float desk = SH - 60, kh = 380, y0 = desk - kh;
  rect(0, 0, SW, y0 - 56, Col{0, 0, 0, 0.30f});
  rect(0, y0 - 56, SW, kh + 56, Col{0.16f, 0.16f, 0.17f, 0.98f});
  rect(10, y0 - 48, SW - 20, 42, Col{1, 1, 1, 0.95f});
  const Col ink{0.11f, 0.11f, 0.11f, 1};
  text(24, y0 - 18, KB_TMP, 24, ink);
  if (std::fmod(now(), 1.0) < 0.5) rect(26 + text_w(KB_TMP, 24), y0 - 42, 2, 30, ink);
  text(SW - 24, y0 - 20, KB_TITLE, 19, Col{0.45f, 0.45f, 0.47f, 1}, R);
  static const char *const rows[4] = {"1234567890", "QWERTYUIOP", "ASDFGHJKL_", "ZXCVBNM.-@"};
  static const char *const extra[4] = {"Delete", nullptr, "OK", "Cancel"};
  const float rh = (kh - 16) / 4;
  for (int r = 0; r < 4; r++) {
    const int nk = (int)std::strlen(rows[r]);
    const float units = nk + (extra[r] ? 1.6f : 0.f), uw = (SW - 16) / (extra[r] ? units : 11.6f);
    float kx = 8 + (extra[r] ? 0 : uw * 0.8f);
    const float ky = y0 + 8 + r * rh;
    for (int c = 0; c < nk; c++) {
      char k[4] = {rows[r][c], 0};
      if (k[0] >= 'A' && k[0] <= 'Z') k[0] = (char)(k[0] + 32);
      const bool dn = pressing(kx, ky, uw, rh);
      rect(kx + 3, ky + 3, uw - 6, rh - 6, dn ? P().mid : Col{0.30f, 0.30f, 0.31f, 1});
      text(kx + uw / 2, ky + rh / 2 + 9, k, 26, Col{1, 1, 1, 1}, C);
      char t[16]; std::snprintf(t, sizeof t, "key:%s", k);
      if (hit(kx, ky, uw, rh, t)) { int l = (int)std::strlen(KB_TMP); if (l < KB_CAP - 1) { KB_TMP[l] = k[0]; KB_TMP[l + 1] = 0; } }
      kx += uw;
    }
    if (extra[r]) {
      const float ew = SW - 8 - kx;
      const bool dn = pressing(kx, ky, ew, rh), ok = r == 2;
      rect(kx + 3, ky + 3, ew - 6, rh - 6, dn || ok ? P().mid : Col{0.24f, 0.24f, 0.25f, 1});
      text(kx + ew / 2, ky + rh / 2 + 8, extra[r], 22, Col{1, 1, 1, 1}, C, ok);
      if (hit(kx, ky, ew, rh, extra[r])) {
        if (r == 0) { int l = (int)std::strlen(KB_TMP); if (l) KB_TMP[l - 1] = 0; }
        else if (r == 3) KB_BUF = nullptr;
        else { std::snprintf(KB_BUF, KB_CAP, "%s", KB_TMP); KB_BUF = nullptr; save_settings(); }
      }
    }
  }
}

}  // namespace ui

// ---- frame -----------------------------------------------------------------------------------------------------------------
using namespace ui;

static NVGcontext *g_vg = nullptr;
void gauge_draw(NVGcontext *vg, int w, int h) {
  static bool fonts = false;
  if (!fonts) {
    fonts = true;
    ui::F_REG = dh8::g::font("fonts/Inter.ttf", dh8::g::ASSETS);
    ui::F_BOLD = dh8::g::font("fonts/Inter-SemiBold.ttf", dh8::g::ASSETS);
    ui::F_MONO = dh8::g::font("fonts/JetBrainsMono-Regular.ttf", dh8::g::ASSETS);
  }
  g_vg = vg;
  charts_context(vg);
  dh8::g::begin(vg, 1, w > 0 ? w : (int)FW, h > 0 ? h : (int)FH, FW, FH);
  nvgCurrentTransform(vg, ui::g_dev);
  const uint64_t key = ((uint64_t)w << 32) | ((uint64_t)upright() << 31) | (unsigned)h;
  if (g_held) g_used = dh8::run_time();
  const double per = dh8::run_time() - g_used < 1.5 || QN > 0 ? 0 : SET.tab_hide ? 2.0 : 0.12;
  if (dh8::g::cache_send(46, per, key)) { dh8::g::end(); return; }
  dh8::g::cache_begin(46, key);
  nvgSave(vg);
  nvgGlobalCompositeOperation(vg, NVG_COPY);
  nvgBeginPath(vg); nvgRect(vg, 0, 0, FW, FH); nvgFillColor(vg, nvgRGBAf(0, 0, 0, 1)); nvgFill(vg);
  nvgRestore(vg);
  if (upright()) nvgTransform(vg, 0, 1, -1, 0, FW, 0);   // screen x right, y up -> texture
  HITN = 0; ui::pictures++;
  next_input();
  ui::view_reset(); ui::base_clip(0, 0, 0, 0); ui::g_input_on = true;
  shell_input();        // which layer takes this frame's tap / wheel / hold
  shell_draw();         // desktop, windows (the apps), taskbar, menus, toasts
  keyboard_draw();
  ui::view_reset(); ui::base_clip(0, 0, 0, 0);
  { const double b = bright_eff(); if (b < 0.999) rect(0, 0, SW, SH, ui::Col{0, 0, 0, (float)(1 - b) * 0.85f}); }   // slider or light sensor
  ui::batch_end();
  dh8::g::cache_end(46);
  dh8::g::end();
}

}  // namespace efb
}  // namespace dh8d

// ---- offline smoke test hooks (only with EXTRA_DEFS=/DDH8D_EFB_SMOKE; never in the shipped module) --------------------------------
#ifdef DH8D_EFB_SMOKE
extern "C" {
__attribute__((visibility("default"), export_name("dh8defb_smoke_draw"))) void dh8defb_smoke_draw(unsigned long long ctx) {
  static NVGcontext *vg = nullptr;
  if (!vg) {
    NVGparams p;
    std::memset(&p, 0, sizeof p);
    p.userPtr = (FsContext)ctx;
    p.edgeAntiAlias = true;
    vg = nvgCreateInternal(&p);
  }
  if (vg) dh8d::efb::gauge_draw(vg, 1536, 1024);
}
__attribute__((visibility("default"), export_name("dh8defb_smoke_tap"))) void dh8defb_smoke_tap(float x, float y) { dh8d::efb::push_tap(x, y); }
__attribute__((visibility("default"), export_name("dh8defb_smoke_mouse"))) void dh8defb_smoke_mouse(float x, float y, unsigned f) { dh8d::efb::gauge_mouse(x, y, f); }
// demo state for offline snapshots of the Systems app (smoke only): a climbing aircraft with everything running, the gear
// retracting and a few cautions. Drawn without stepping the systems, so the values stay as set here.
__attribute__((visibility("default"), export_name("dh8defb_smoke_demo"))) void dh8defb_smoke_demo() {
  using namespace dh8d;
  DH8D &s = S;
  s.on_ground = false; s.ias = 190; s.alt = 9000; s.vs = 1500; s.pitch = 6; s.bank = 12; s.oat = -4; s.tat = 2;
  for (int i = 0; i < 2; i++) {
    s.en.running[i] = true; s.en.nh[i] = 92; s.en.nl[i] = 88; s.en.np[i] = 1020; s.en.trq[i] = 82 + i; s.en.itt[i] = 720 + 9 * i;
    s.en.ff[i] = 690; s.en.oil_p[i] = 62; s.en.oil_t[i] = 78; s.en.cl[i] = 4; s.en.ign_on[i] = false; s.en.feathered[i] = false;
    s.el.dc_gen_on[i] = s.el.ac_gen_on[i] = true; s.el.tru_on[i] = true; s.el.a_tru[i] = 60;
    s.fu.tank_kg[i] = 2100 - 150 * i; s.fu.temp_c[i] = 9; s.fu.aux_pump[i] = false; s.fu.lo_press[i] = false;
    s.hy.edp[i] = true; s.ai.bleed[i] = true; s.ic.prop_heat[i] = i == 0; s.ic.intake_htr[i] = true; s.ic.wshld[i] = true;
    s.hy.gear[i + 1] = 0.55; s.hy.door[i + 1] = 1; s.hy.gear_locked[i + 1] = false;
    PW.rating[i] = 2; PW.zone[i] = Z_RATING; PW.pl[i] = 0.88; PW.trq_bug[i] = 84; PW.trq_tgt[i] = 82; PW.np_tgt[i] = 1020; PW.itt_red[i] = 880;
    SX.deice_psi[i] = 18; SX.fuel_htr_t[i] = 21;
  }
  s.hy.gear[0] = 0.4; s.hy.door[0] = 1; s.hy.gear_locked[0] = false; s.hy.gear_seq = 2; s.hy.wow = false;
  s.el.v_l_ess = s.el.v_r_ess = s.el.v_l_main = s.el.v_r_main = s.el.v_l_sec = s.el.v_r_sec = s.el.v_stby = 28.2; s.el.v_bat_bus = 28;
  s.el.v_ac_l = s.el.v_ac_r = 115; s.el.f_ac_l = s.el.f_ac_r = 476;
  s.el.a_gen1 = 142; s.el.a_gen2 = 131; s.el.a_main = -4; s.el.a_aux = -3; s.el.a_stby = -1; s.el.soc_main = s.el.soc_aux = 0.95; s.el.soc_stby = 0.97;
  s.el.load_ac1 = 0.42; s.el.load_ac2 = 0.47; s.el.tied = false;
  s.fu.ff_total = 1380; s.fu.used_kg = 610; s.fu.xfer = true; s.fu.xfer_run = true; s.fu.xfer_dir = -1; SX.xfer_valve_open = true;
  s.hy.p[0] = 3010; s.hy.p[1] = 2990; s.hy.p[2] = 0; s.hy.qty[0] = 0.82; s.hy.qty[1] = 0.78; s.hy.qty[2] = 0.9; s.hy.temp[0] = 54; s.hy.temp[1] = 57;
  s.hy.park_acc = 2900; s.hy.brk_p[0] = s.hy.brk_p[1] = 0; SX.p_gear = 2990; SX.p_brk = 3000;
  s.ai.packs = true; s.ai.flow = 0.8; s.ai.pack_mode = 1; s.ai.duct_t[0] = 31; s.ai.duct_t[1] = 27; s.ai.cab_t = 22.5; s.ai.fd_t = 21.8;
  s.ai.cab_alt = 2600; s.ai.cab_rate = 450; s.ai.diff = 3.9; s.ai.outflow = 0.35; s.ai.ldg_alt = 300; s.ai.recirc = true;
  s.ic.af_on = true; s.ic.af_phase = 3; s.ic.boot_mask = 1u << 2; s.ic.prop_on = true; s.ic.ice_det = true; s.ic.ref_spd = true;
  s.ic.pitot_on[0] = s.ic.pitot_on[1] = s.ic.pitot_on[2] = true; s.ic.aoa_heat = true; s.ic.wiper[0] = 0.4;
  s.ap.fd = true; s.ap.hdg_bug = 275; s.ap.alt_sel = 16000; s.ap.fd_pitch = 7; s.ap.fd_bank = 18; s.ap.crs[0] = 274;
  FMA.ap = FMA.yd = FMA.fd = true; std::snprintf(FMA.lat_txt, 20, "HDG SEL"); std::snprintf(FMA.vert_txt, 20, "IAS 190");
  std::snprintf(FMA.vert_arm_txt, 20, "ALT SEL"); FMA.vert = V_IAS; FMA.ias_tgt = 190; FMA.vert_arm = VA_ALTSEL; SRV.on = true; SRV.elev = 0.12; SRV.ail = 0.2;
  PW.af_select = true; PW.af_arm = false;
  { const SysFlags k = SX; SX = SysFlags{};
    for (int i = 0; i < 2; i++) { SX.deice_psi[i] = k.deice_psi[i]; SX.fuel_htr_t[i] = 21; SX.intake_open[i] = true; }
    SX.batt_t[0] = 17; SX.batt_t[1] = 16; SX.batt_t[2] = 14; SX.p_stby = 0; SX.p_gear = 2990; SX.p_brk = 3000; SX.xfer_valve_open = true; }
  for (int i = 0; i < 2; i++) { s.fu.lo_press[i] = false; SX.deice_psi[i] = 18; }
  s.hy.temp[2] = 31;
  for (int i = 0; i < W_COUNT; i++) WS.raw[i] = WS.on[i] = WS.flash[i] = false;
  WS.live = true; WS.test_caut = WS.test_advsy = false; s.wa.master_warn = s.wa.master_caution = false;
  for (int i = 0; i < W_COUNT; i++)   // advisories this state really shows: intake doors open + heated
    if (kWarn[i].kind == WK_A && std::strstr(kWarn[i].legend, "OPN")) WS.on[i] = true;
  s.el.shed_dc = s.el.shed_ac = false; PW.feather_cmd[0] = PW.feather_cmd[1] = false;
  W2.aoa = 4.2; W2.aoa_shaker = 11.5;
}
__attribute__((visibility("default"), export_name("dh8defb_smoke_svg"))) void dh8defb_smoke_svg(int start) {
  using namespace dh8d::efb::ui;
  if (start) { g_svg = true; g_svgn = 0; g_svgclip = 0; g_svgdepth = 0;
    svgf("<svg xmlns='http://www.w3.org/2000/svg' width='%.0f' height='%.0f' viewBox='0 0 %.0f %.0f'><rect width='%.0f' height='%.0f' fill='black'/>\n", dh8d::efb::SW, dh8d::efb::SH, dh8d::efb::SW, dh8d::efb::SH, dh8d::efb::SW, dh8d::efb::SH); }
  else { if (g_svgdepth) svgf("</g>\n"); svgf("</svg>\n"); g_svg = false; }
}
__attribute__((visibility("default"), export_name("dh8defb_smoke_svg_ptr"))) const char *dh8defb_smoke_svg_ptr() { return dh8d::efb::ui::g_svgb; }
__attribute__((visibility("default"), export_name("dh8defb_smoke_svg_len"))) int dh8defb_smoke_svg_len() { return dh8d::efb::ui::g_svgn; }
__attribute__((visibility("default"), export_name("dh8defb_smoke_dump"))) void dh8defb_smoke_dump() {
  dh8::log("EFBPAGE|%d|%s|sb=%s|pax=%d|fuel=%.0f|busy=%d|kb=%d|on=%d|yk=%d%d", dh8d::efb::PAGE, dh8d::efb::page_title(dh8d::efb::PAGE), dh8d::efb::SET.sb_id,
            dh8d::efb::PLAN.pax, dh8d::efb::PLAN.fuel, dh8d::efb::state_busy() ? 1 : 0, dh8d::efb::ui::keyboard_active() ? 1 : 0, dh8d::efb::SCREEN_ON ? 1 : 0,
            dh8d::efb::SET.yoke_hide[0], dh8d::efb::SET.yoke_hide[1]);
  for (int i = 0; i < dh8d::efb::HITN; i++) {   // only widgets that are on top at their centre (what a click there reaches)
    const dh8d::efb::Hit &h = dh8d::efb::HITS[i];
    const float cx = h.x + h.w / 2, cy = h.y + h.h / 2;
    if (dh8d::efb::shell_layer_at(cx, cy) != h.layer) continue;
    dh8::log("EFBHIT|%s|%.0f|%.0f|%d|%.0f|%.0f", h.tag, cx, cy, h.layer, h.w, h.h);
  }
  dh8d::efb::shell_dump();
}
__attribute__((visibility("default"), export_name("dh8defb_smoke_cfg"))) void dh8defb_smoke_cfg(int mode) {
  static char b[3072];
  if (mode == 0) {
    dh8d::efb::settings_text(b, sizeof b);
    char o[3072]; int j = 0;
    for (int i = 0; b[i] && j < (int)sizeof o - 1; i++) o[j++] = b[i] == '\n' ? ';' : b[i];
    o[j] = 0;
    char pre[3084]; std::snprintf(pre, sizeof pre, "EFBCFG|%s", o); dh8::plat::logmsg(pre);   // dh8::log cuts at 511 characters: the text is longer
    return;
  }
  dh8d::efb::SET.yoke_hide[0] = dh8d::efb::SET.yoke_hide[1] = 0;
  if (mode == 2) {
    dh8d::efb::Settings &s = dh8d::efb::SET;
    s.sb_id[0] = 0; s.units_lb = 0; s.def_state = -1; s.dark = 0; s.bright = 1; s.pax_kg = 84; s.bag_kg = 13; s.rnd_fail = 0; s.wt_var = 2;
    s.baro_in = 0; s.bright_auto = 0; s.wallpaper = 5; s.accent = 2; s.vol_all = s.vol_eng = s.vol_env = 1; s.sync_baro = s.sync_lights = s.sync_mins = 0; s.cab_enable = 1; s.cab_cover = 0; s.cab_pack[0] = 0; s.cab_warm = 0; s.cab_accent[0] = 0; s.cab_acc_lvl = 0.7; s.cab_mus_auto = 1; s.cab_mus = 1; s.cab_mus_vol = 0.5; s.nws_yaw = 0; s.pos_sec = 0;
    s.tab_up = 0; s.rnd_excl = 0; s.rnd_multi = 0; s.fail_instr = 0; s.fail_escal = 0;
    { using namespace dh8d::efb; Settings d; for (int i = 0; i < TASK_SLOT_N; i++) s.task_slot[i] = d.task_slot[i]; }
    dh8d::thr::defaults(); dh8d::clv::defaults();
  }
  char l[256]; int k = 0;
  for (int i = 0; b[i]; i++) {
    if (k < (int)sizeof l - 1) l[k++] = b[i];
    if (b[i] == '\n') { l[k] = 0; dh8d::efb::settings_line(l); k = 0; }
  }
  dh8d::efb::sb_publish();
  dh8d::efb::yokes_restart();
  dh8d::efb::spawn_rearm();   // Ground Services > Aircraft state > "When the aircraft loads" runs again, 4 s later
}
static char g_smoke_buf[4096];
__attribute__((visibility("default"), export_name("dh8defb_smoke_buf"))) char *dh8defb_smoke_buf() { return g_smoke_buf; }
__attribute__((visibility("default"), export_name("dh8defb_smoke_cfgload"))) void dh8defb_smoke_cfgload(int n) {
  if (n > (int)sizeof g_smoke_buf) n = (int)sizeof g_smoke_buf;
  dh8d::efb::settings_defaults();
  dh8d::efb::settings_boot(n < 0 ? nullptr : g_smoke_buf, n < 0 ? 0 : n);
}
__attribute__((visibility("default"), export_name("dh8defb_smoke_thr"))) void dh8defb_smoke_thr(int lever, double raw) { dh8d::thr::axis(lever, raw); }
__attribute__((visibility("default"), export_name("dh8defb_smoke_sbid"))) void dh8defb_smoke_sbid() {
  dh8::log("EFBSBID|efb=%s|fms=%s", dh8d::efb::SET.sb_id, dh8::avx::fms::sb_efb_id());
}
__attribute__((visibility("default"), export_name("dh8defb_smoke_reply"))) void dh8defb_smoke_reply(int ok, int n, int http) {
  if (n < 0) n = 0;
  if (n > (int)sizeof g_smoke_buf) n = (int)sizeof g_smoke_buf;
  dh8d::efb::smoke_reply(ok != 0, g_smoke_buf, (unsigned)n, http);
}
}
#endif
