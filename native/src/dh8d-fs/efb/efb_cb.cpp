#include <cctype>
#include <cstdio>
#include <cstring>
#include "efb.h"
#include "../cb.h"

namespace dh8d {
namespace efb {
using namespace ui;

static int g_cbp = 0, g_half = 0, g_sel = 0, g_pg = 0;   // panel, half (0 left, 1 right, 2 whole), breaker explained below, list page
static bool g_only = false;
static char g_find[24] = "";
static const char *const kPanel[4] = {"Left", "Right", "Avionics", "AC"};
static const char *const kPanelLong[4] = {"Left panel, behind the captain", "Right panel, behind the first officer", "Avionics panel, behind the captain", "115 V AC panel, behind the first officer"};
static const char kCol[] = "ABCDEFGHJKLMNPQRS";
static const int kCols[4] = {17, 17, 15, 6}, kRows[4] = {10, 10, 11, 7};
static const Col kFace{0.10f, 0.11f, 0.12f, 1}, kRim{0.42f, 0.44f, 0.46f, 1}, kWhite{0.95f, 0.95f, 0.93f, 1};

static const char *amps(double a, char *b, size_t n) { if (a > 0.45 && a < 0.55) std::snprintf(b, n, "1/2"); else std::snprintf(b, n, "%g", a); return b; }
static void flip(int i) {
  const bool in = cb_in(i);
  g_sel = i;
  cb_set(i, !in);                                               // the page shows it: no message over its buttons
}
static bool has(const char *s, const char *f) {   // f in s, any case
  for (; *s; s++) {
    int k = 0;
    while (f[k] && s[k] && std::tolower((unsigned char)s[k]) == std::tolower((unsigned char)f[k])) k++;
    if (!f[k]) return true;
  }
  return !*f;
}

// one half or the whole of a panel; words in up to three lines beside every breaker
static void grid(int pn) {
  const Pal &p = P();
  const bool wide = pn < 3;
  const int c0 = wide && g_half == 1 ? 9 : 0, c1 = wide && g_half == 0 ? 9 : kCols[pn], nc = c1 - c0, nr = kRows[pn];
  const float x0 = 78, y0 = 186, cw = (1488.f - x0) / nc, ch = (740.f - y0) / nr, rb = cw < 100 ? 13.f : 16.f;
  const float ts = cw < 100 ? 10.5f : ch < 53 ? 14.f : 15.f, tw = cw - 2 * rb - 13;
  char b[64];
  for (int c = c0; c < c1; c++) {
    if (pn == 3) std::snprintf(b, sizeof b, "%d", c + 1); else std::snprintf(b, sizeof b, "%c", kCol[c]);
    text(x0 + (c - c0) * cw + rb + 4, y0 - 8, b, 18, p.sub, C, true);
  }
  for (int r = 0; r < nr; r++) { std::snprintf(b, sizeof b, "%d", pn == 3 ? r + 1 : nr - r); text(58, y0 + (r + 0.5f) * ch + 6, b, 18, p.sub, C, true); }
  auto at = [&](int col, int row, float &x, float &y) {
    if (col < c0 || col >= c1) return false;
    const int r = pn == 3 ? row : nr - row;                     // AC rows count from the top, the others from the bottom
    x = x0 + (col - c0) * cw; y = y0 + r * ch;
    return true;
  };
  float x, y;
  // closed holes, then the breakers that are in (one batch), then the ones that are out
  batch_begin(p.line, 1.5f, p.line);
  for (int i = 0; i < CBPLUG_N; i++) if (CBPLUG[i].panel == pn && at(CBPLUG[i].col, CBPLUG[i].row, x, y)) b_circle(x + rb + 4, y + ch / 2, rb * 0.55f);
  batch_end();
  for (int i = 0; i < CB_PLACES; i++)
    if (CBD[i].panel == pn && at(CBD[i].col, CBD[i].row, x, y)) {
      if (i == g_sel) rframe(x, y + 2, cw - 4, ch - 4, 6, p.accent, 2);
      if (pressing(x, y + 1, cw - 3, ch - 2)) rrect(x, y + 1, cw - 3, ch - 2, 6, Col{p.line.r, p.line.g, p.line.b, 0.5f});
    }
  batch_begin(kRim, 2, kFace);
  for (int i = 0; i < CB_PLACES; i++) if (CBD[i].panel == pn && cb_in(i) && at(CBD[i].col, CBD[i].row, x, y)) { b_dot(x + rb + 4, y + ch / 2, rb); b_circle(x + rb + 4, y + ch / 2, rb); }
  batch_end();
  for (int i = 0; i < CB_PLACES; i++) {
    const CbDef &d = CBD[i];
    if (d.panel != pn || !at(d.col, d.row, x, y)) continue;
    const bool in = cb_in(i);
    const float cx = x + rb + 4, cy = y + ch / 2;
    if (!in) {                                                  // out: the white collar shows, raised button
      circle(cx, cy, rb + 1, cb_tripped(i) ? p.bad : p.warn); circle(cx, cy, rb - 2, kWhite); circle(cx, cy, rb - 5, kFace);
    } else text(cx, cy + rb * 0.36f, amps(d.rating, b, sizeof b), rb * (d.rating >= 10 ? 0.95f : 1.05f), kWhite, C, true);
    // legend: the lines of the panel, narrower size where a line is too long
    const Col tc = !in ? (cb_tripped(i) ? p.bad : p.warn) : bus_live(d.bus) ? p.text : p.sub;
    int n = 1; for (const char *q = d.leg; *q; q++) n += *q == '\n';
    const float lh = ts * 1.08f; float ty = cy - lh * n / 2 + ts * 0.86f;
    for (const char *q = d.leg; *q; ty += lh) {
      const char *e = std::strchr(q, '\n'); const int k = e ? (int)(e - q) : (int)std::strlen(q);
      std::snprintf(b, sizeof b, "%.*s", k, q);
      const float w = text_w(b, ts);
      text(x + 2 * rb + 9, ty, b, w > tw ? ts * tw / w : ts, tc);
      q = e ? e + 1 : q + k;
    }
    char tag[48]; std::snprintf(tag, sizeof tag, "cb:%s", d.key);
    if (hit(x, y + 1, cw - 3, ch - 2, tag)) flip(i);
  }
}

// list over all panels: what was looked for, or everything that is out
static void list() {
  const Pal &p = P();
  char b[160];
  int idx[CB_COUNT], n = 0;
  for (int i = 0; i < CB_COUNT; i++) {
    if (g_only && cb_in(i)) continue;
    if (g_find[0] && !has(CBD[i].name, g_find) && !has(CBD[i].sys, g_find) && !has(CBD[i].grid, g_find)) continue;
    idx[n++] = i;
  }
  const int per = 14, np = n ? (n + per - 1) / per : 1;
  if (g_pg >= np) g_pg = 0;
  if (!n) { text(768, 440, g_only && !g_find[0] ? "All circuit breakers are in" : "No circuit breaker found", 28, p.sub, C); return; }
  for (int r = 0; r < per && g_pg * per + r < n; r++) {
    const int i = idx[g_pg * per + r];
    const CbDef &d = CBD[i];
    const float x = 60 + (r % 2) * 716, y = 206 + (r / 2) * 76, w = 700, h = 70;
    const bool in = cb_in(i), tr = cb_tripped(i);
    if (pressing(x - 8, y, w, h)) rrect(x - 8, y, w, h, 6, Col{p.line.r, p.line.g, p.line.b, 0.5f});
    if (d.panel >= 0) std::snprintf(b, sizeof b, "%s  (%s %s)", d.name, kPanel[d.panel], d.grid); else std::snprintf(b, sizeof b, "%s  (no place on the panels)", d.name);
    text(x, y + 30, b, 23, in ? p.text : tr ? p.bad : p.warn, L, !in);
    std::snprintf(b, sizeof b, "%s", d.sys);
    const float sw = text_w(b, 17);
    text(x, y + 57, b, sw > w - 170 ? 17 * (w - 170) / sw : 17, p.sub);
    const Col sc = in ? p.ok : tr ? p.bad : p.warn;
    rframe(x + w - 148, y + 15, 128, 40, 20, sc, 3);
    text(x + w - 84, y + 43, in ? "IN" : tr ? "TRIPPED" : "PULLED", 19, sc, C, true);
    char tag[48]; std::snprintf(tag, sizeof tag, "cb:%s", d.key);
    if (hit(x - 8, y, w, h, tag)) flip(i);
  }
  if (np > 1) {
    std::snprintf(b, sizeof b, "Page %d of %d", g_pg + 1, np);
    if (button_t(1276, 150, 204, 44, b, "cb:more", B_NORMAL, true, 20)) g_pg = (g_pg + 1) % np;
  }
}

static int hook(int cb) { static int c = -1, id = -1; if (cb != c) { c = cb; id = lv(CBD[cb].fail); } return id; }   // not in the lvid() table (357 names)

void draw_cb_maint() {
  const Pal &p = P();
  char b[200];
  int out[4] = {0, 0, 0, 0}, trp[4] = {0, 0, 0, 0}, nout = 0, ntr = 0;
  for (int i = 0; i < CB_COUNT; i++) if (!cb_in(i)) {
    const int k = CBD[i].panel, t = cb_tripped(i);
    nout++; ntr += t;
    if (k >= 0) { out[k]++; trp[k] += t; }
  }
  const bool ls = g_only || g_find[0];
  // panels, halves, find
  for (int k = 0; k < 4; k++) {
    if (out[k]) std::snprintf(b, sizeof b, "%s (%d out)", kPanel[k], out[k]); else std::snprintf(b, sizeof b, "%s", kPanel[k]);
    char tag[32]; std::snprintf(tag, sizeof tag, "cb:panel:%d", k);
    if (button_t(40 + k * 196.f, 84, 188, 52, b, tag, !ls && k == g_cbp ? B_ON : trp[k] ? B_WARN : B_NORMAL, true, 21)) { g_cbp = k; g_only = false; g_find[0] = 0; }
  }
  static const char *const kHalf[3] = {"A-J", "K-S", "All"};
  for (int k = 0; k < 3; k++) {
    char tag[32]; std::snprintf(tag, sizeof tag, "cb:half:%d", k);
    if (button_t(840 + k * 82.f, 84, 76, 52, kHalf[k], tag, !ls && g_cbp < 3 && k == g_half ? B_ON : B_NORMAL, !ls && g_cbp < 3, 21)) g_half = k;
  }
  if (g_find[0]) std::snprintf(b, sizeof b, "Find: %s  x", g_find); else std::snprintf(b, sizeof b, "Find");
  if (button_t(1102, 84, 236, 52, b, "cb:find", g_find[0] ? B_ON : B_NORMAL, true, 21)) { g_pg = 0; if (g_find[0]) g_find[0] = 0; else keyboard_open(g_find, sizeof g_find, "Name, place or system of the breaker"); }
  if (button_t(1346, 84, 150, 52, "Out only", "cb:out", g_only ? B_ON : B_NORMAL, true, 21)) { g_only = !g_only; g_pg = 0; }
  // grid or list
  card(40, 142, 1456, 608);
  if (ls) std::snprintf(b, sizeof b, "%s", g_only ? "Circuit breakers that are out" : "Circuit breakers found"); else std::snprintf(b, sizeof b, "%s", kPanelLong[g_cbp]);
  if (ls) text(60, 180, b, 24, p.text, L, true);
  if (ls) list(); else grid(g_cbp);
  // the breaker touched last: what it feeds, its load, what a reset means
  card(40, 758, 1456, 122);
  {
    const CbDef &d = CBD[g_sel];
    const bool in = cb_in(g_sel), tr = cb_tripped(g_sel);
    const int hk = hook(g_sel), fl = (int)lvg_raw(hk);
    char a[12];
    if (d.panel >= 0) std::snprintf(b, sizeof b, "%s   %s %s, %s A", d.name, kPanel[d.panel], d.grid, amps(d.rating, a, sizeof a)); else std::snprintf(b, sizeof b, "%s   %s A", d.name, amps(d.rating, a, sizeof a));
    text(60, 792, b, 25, in ? p.text : tr ? p.bad : p.warn, L, true);
    if (hit(52, 762, 880, 112, "cb:sel") && d.panel >= 0) { g_cbp = d.panel; g_half = d.col >= 9 ? 1 : 0; g_only = false; g_find[0] = 0; }
    std::snprintf(b, sizeof b, "Feeds: %s%s%s", d.sys, d.lo ? " (no indication in this aircraft)" : "", d.panel >= 0 && d.est ? ". Position estimated." : "");
    const float w = text_w(b, 20);
    text(60, 824, b, w > 880 ? 20 * 880 / w : 20, p.text);
    if (in) std::snprintf(b, sizeof b, "%s bus %s, %.1f A", bus_name(d.bus), bus_live(d.bus) ? "powered" : "without power", cb_amps(g_sel));
    else if (tr) std::snprintf(b, sizeof b, "Tripped. %s", cb_resets(g_sel) >= 1 ? "It has been reset once already: leave it out." : cb_heat(g_sel) > 1.0 ? "Still hot: wait before the one reset." : "One reset is allowed: out fully, then in.");
    else std::snprintf(b, sizeof b, "Pulled. %s bus %s.", bus_name(d.bus), bus_live(d.bus) ? "powered" : "without power");
    text(60, 856, b, 20, tr ? p.bad : p.sub);
    if (button_t(948, 776, 170, 86, in ? "Pull" : "Push in", "cb:flip", in ? B_NORMAL : B_ACCENT, true, 24)) flip(g_sel);
    if (button_t(1130, 776, 170, 40, "Short circuit", "cb:short", fl == 1 ? B_WARN : B_NORMAL, true, 19)) lvs(hk, fl == 1 ? 0 : 1);
    if (button_t(1130, 822, 170, 40, "Overload", "cb:over", fl == 2 ? B_WARN : B_NORMAL, true, 19)) lvs(hk, fl == 2 ? 0 : 2);
    if (button_t(1312, 776, 168, 86, "Repair", "cb:fix", B_NORMAL, fl != 0, 24)) { lvs(hk, 0); toast(T_OK, "%s circuit repaired", d.name); }
  }
  // status: counts + push all in
  card(40, 888, 1456, 72);
  std::snprintf(b, sizeof b, "%d out", nout);
  text(64, 934, b, 28, nout ? p.warn : p.sub, L, true);
  std::snprintf(b, sizeof b, "%d tripped", ntr);
  text(64 + text_wb("000 out", 28) + 24, 934, b, 28, ntr ? p.bad : p.sub, L, true);
  text(400, 931, "Tap a breaker to pull it or push it in. A breaker that has tripped may be reset once.", 19, p.sub);
  if (button_t(1240, 896, 240, 56, "Push all in", "cb:all", B_NORMAL, nout > 0, 24)) {
    for (int i = 0; i < CB_COUNT; i++) if (!cb_in(i)) cb_set(i, true);
    toast(T_OK, "All circuit breakers pushed in");
  }
}

}  // namespace efb
}  // namespace dh8d
