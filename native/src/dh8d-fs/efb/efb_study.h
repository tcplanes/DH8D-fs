#pragma once
#include "efb.h"

namespace dh8d {
namespace efb {
namespace st {

using ui::Col;
struct SPal {
  Col bg, panel, panel2, head, edge, grid, txt, dim, faint, lime, green, amber, red, cyan, white, black, off,
      dc, ac, fuel, hyd1, hyd2, hyd3, air, hot, oil;
};
extern const SPal K;
inline Col A(Col c, float a) { return Col{c.r, c.g, c.b, a}; }
inline Col mix(Col a, Col b, float t) { return Col{a.r + (b.r - a.r) * t, a.g + (b.g - a.g) * t, a.b + (b.b - a.b) * t, 1}; }

// schematic area of a page (right of it: the "What's happening" panel)
constexpr float X0 = 14, Y0 = 136, X1 = 1066, Y1 = 1012, PX = 1078, PW_ = 444;
extern float phase;                       // flow-mark phase 0..1 (about 1.4 cycles per second)
extern double t_now;

const char *fm(const char *f, ...) __attribute__((format(printf, 1, 2)));   // ring buffer of 48 strings
void T(float x, float y, const char *s, float size, Col c, int align = ui::L, bool bold = false);
void M(float x, float y, const char *s, float size, Col c, int align = ui::L);   // mono
float para(float x, float y, float w, const char *s, float size, Col c, float lh);   // wrapped, returns y after
void box(float x, float y, float w, float h, const char *title, Col accent, const char *right = nullptr);
using ui::tri;
using ui::arc;   // screen degrees, 0 = +x, + = clockwise

// flow states: 0 dead / empty, 1 powered / pressurised without flow, 2 flowing (moving marks), 3 fault / low
enum Flow { F_DEAD = 0, F_PRESS = 1, F_FLOW = 2, F_FAULT = 3 };
void pipe(const float *pts, int n, int st, Col c, float w = 6);
void seg(float x1, float y1, float x2, float y2, int st, Col c, float w = 6);
void dot(float x, float y, int st, Col c, float r = 6);
void valve(float x, float y, float r, bool open, bool horiz, Col c, const char *label = nullptr, bool fail = false, float travel = -1);
void pump(float x, float y, float r, int st, const char *label, Col c, const char *sub = nullptr);   // st 0 off 1 run 2 selected-no-output 3 failed
void tank(float x, float y, float w, float h, double frac, Col c, const char *title, const char *l1, const char *l2, bool warn = false);
struct Band { float v0, v1; Col c; };
void dial(float cx, float cy, float r, double v, double vmin, double vmax, const Band *b, int nb, const char *label, const char *val, Col col, double bug = NAN);
void vbar(float x, float y, float w, float h, double frac, Col c, Col bg);
void hbar(float x, float y, float w, float h, double frac, Col c, Col bg);
void cbar(float x, float y, float w, float h, double v, Col c);   // centred -1..+1
void lamp(float x, float y, float w, float h, const char *s, bool on, Col c, float size = 17);
void bus(float x1, float x2, float y, bool on, Col c, const char *label, const char *val = nullptr, bool fault = false);
void unit(float x, float y, float w, float h, const char *name, const char *sub, int st, Col c);   // box: 0 off 1 on 2 caution 3 fail
void chip(float x, float y, const char *s, Col c, bool fill = true, float size = 16);   // rounded tag, returns nothing
float kvr(float x, float y, float w, const char *k, const char *v, Col vc, float size = 19);
Col sev_col(int sev);

// right panel content, collected while the page draws and rendered by the frame afterwards
void key(const char *k, const char *v, Col c);           // key numbers (up to 14)
void say(int sev, const char *f, ...) __attribute__((format(printf, 2, 3)));   // 0 info, 1 normal, 2 caution, 3 warning

// pages
void page_elec(); void page_fuel(); void page_hyd();
void page_eng(); void page_prop(); void page_air(); void page_ice();
void page_gear(); void page_fctl(); void page_afcs(); void page_fire(); void page_cwp();
void page_audio();

}  // namespace st
}  // namespace efb
}  // namespace dh8d
