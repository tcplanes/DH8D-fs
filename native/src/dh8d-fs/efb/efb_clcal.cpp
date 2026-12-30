#include <cmath>
#include <cstdio>
#include "efb.h"
#include "../clcal.h"
#include "../thrcal.h"

// Throttle calibration app, tab CONDITION LEVERS (tab POWER LEVERS: efb_thrcal.cpp)
namespace dh8d {
namespace efb {
using namespace ui;

static clv::Cal g_edit[2];
static bool g_link = true, g_inited = false;
static int g_sel = 0;
static double g_reset_t = -10;
static const char *const kName[clv::C_N] = {"FUEL OFF", "START & FEATHER", "MIN 850", "900", "MAX 1020"};
static const char *const kSub[clv::C_N] = {"fuel cut, engine off", "propeller feathered", "850 rpm", "900 rpm", "1020 rpm"};

static void edit_from_active() { const clv::State &s = clv::st(); g_edit[0] = s.cal[0]; g_edit[1] = s.cal[1]; g_link = s.link; if (g_link) g_sel = 0; }
static bool cal_eq(const clv::Cal &a, const clv::Cal &b) {
  for (int k = 0; k < clv::C_N; k++) if (std::fabs(a.pt[k] - b.pt[k]) > 1e-4) return false;
  return a.fuel == b.fuel;
}
static bool edited() { const clv::State &s = clv::st(); return g_link != s.link || !cal_eq(g_edit[0], s.cal[0]) || (!g_link && !cal_eq(g_edit[1], s.cal[1])); }
const char *clcal_status() { const clv::State &s = clv::st(); return !s.on ? "Off" : s.link ? "On (both levers)" : "On (per lever)"; }

static const float SC_TOP = 246, SC_BOT = 796;
static float sy(double k) { return (float)(SC_BOT - k / 4.0 * (SC_BOT - SC_TOP)); }
static void lever_col(int i, float cx) {
  const Pal &p = P();
  const bool seen = clv::seen(i);
  const double raw = clv::raw(i);
  const int cl = (int)std::lround(ctl(i ? CL2 : CL1));
  rrect(cx - 9, SC_TOP - 16, 18, SC_BOT - SC_TOP + 32, 9, p.card2);
  rframe(cx - 9, SC_TOP - 16, 18, SC_BOT - SC_TOP + 32, 9, p.line, 2);
  if (seen) {   // where the edited points put the hardware lever (hollow handle)
    const int k = clv::detent(g_edit[g_link ? 0 : i], raw, -1);
    rframe(cx - 46, sy(k) - 15, 92, 30, 6, p.mid, 3);
  }
  rrect(cx - 38, sy(cl) - 9, 76, 18, 5, p.accent);
  char b[64];
  std::snprintf(b, sizeof b, "Lever %d", i + 1);
  text(cx, 128, b, 28, p.text, C, true);
  text(cx, 176, kName[cl < 0 ? 0 : cl > 4 ? 4 : cl], 22, p.text, C);
  const float bw = 190, bx = cx - bw / 2, by = 852;
  bar(bx, by, bw, 12, clv::wide(i) ? (raw + 1) / 2 : raw, p.mid);   // "0 TO 100%" axis: -100 .. 100 %
  if (seen) std::snprintf(b, sizeof b, "Axis %.1f %%", raw * 100);
  else std::snprintf(b, sizeof b, "Axis: move the lever");
  text(cx, by + 46, b, 22, seen ? p.text : p.sub, C);
  if (clv::picking(i)) text(cx, by + 80, "Pick-up: move to the lever", 18, p.warn, C, true);
  else if (seen && clv::st().on && !thr::test_on()) text(cx, by + 80, "connected", 18, p.ok, C, true);
}
static void point_row(clv::Cal &c, int k, float x, float y, float w) {
  const Pal &p = P();
  const bool used = k != clv::C_OFF || c.fuel;
  text(x, y + 30, kName[k], 26, used ? p.text : p.sub, L, true);
  text(x, y + 60, used ? kSub[k] : "not on the axis", 19, p.sub);
  char b[48], tag[48];
  std::snprintf(b, sizeof b, "%.1f %%", c.pt[k] * 100);
  text(x + 400, y + 44, used ? b : "-", 26, used ? p.text : p.sub, R, true);
  std::snprintf(tag, sizeof tag, "ccap:%s", kName[k]);
  if (button_t(x + 420, y + 10, 160, 56, "Capture", tag, B_GHOST, used, 22)) {
    const int l = g_link ? (!clv::seen(0) && clv::seen(1) ? 1 : 0) : g_sel;   // linked: lever 1, or lever 2 when only that one has an axis
    const double r = clv::raw(l);
    if (!clv::seen(l)) toast(T_INFO, "Move hardware lever %d first: no axis input seen yet", l + 1);
    else { c.pt[k] = std::round(r * 10000) / 10000; toast(T_OK, "%s: axis %.1f %%", kName[k], r * 100); }
  }
  if (used && clv::valid(c, nullptr)) {
    double lo, hi; clv::range(c, k, &lo, &hi);
    std::snprintf(b, sizeof b, "%.0f to %.0f %%", lo * 100, hi * 100);
  } else std::snprintf(b, sizeof b, "-");
  text(x + w, y + 46, b, 24, p.sub, R, true);
  rect(x, y + 82, w, 1, p.line);
}

void draw_clcal() {
  const Pal &p = P();
  thr::app_seen();   // the test view belongs to the open app
  if (!g_inited) { edit_from_active(); g_inited = true; }
  const clv::State &s = clv::st();
  // ---- live levers
  card(40, 84, 560, 920, nullptr);
  for (int k = 0; k < clv::C_N; k++) {
    line(64, sy(k), 576, sy(k), p.line, 2);
    if (k == clv::C_SF) { text(320, sy(k) - 6, "START &", 20, p.sub, C, true); text(320, sy(k) + 20, "FEATHER", 20, p.sub, C, true); }
    else text(320, sy(k) + 8, kName[k], 20, p.sub, C, true);
  }
  lever_col(0, 160);
  lever_col(1, 480);
  // ---- calibration
  card(620, 84, 876, 920, "Calibration");
  text(1472, 128, thr::test_on() ? "TEST VIEW - levers frozen, hardware not applied" : s.on ? "ON - propeller axes move the condition levers" : "OFF - propeller axes are ignored", 21,
       thr::test_on() ? p.warn : s.on ? p.ok : p.sub, R, true);
  float y = 150;
  if (toggle(644, y, 420, "Same values for both", g_link)) { g_link = !g_link; if (g_link) g_sel = 0; else g_edit[1] = g_edit[0]; }
  for (int i = 0; i < 2; i++) {
    char lb[16], tg[16]; std::snprintf(lb, sizeof lb, "Lever %d", i + 1); std::snprintf(tg, sizeof tg, "clever:%d", i + 1);
    if (button_t(1100 + i * 186, y + 6, 176, 54, lb, tg, !g_link && g_sel == i ? B_ON : B_NORMAL, !g_link, 22)) g_sel = i;
  }
  y += 78;
  clv::Cal &c = g_edit[g_link ? 0 : g_sel];
  if (toggle(644, y, 828, "FUEL OFF on the axis", c.fuel)) c.fuel = !c.fuel;
  y += 72;
  for (int k = 0; k < clv::C_N; k++) { point_row(c, k, 644, y, 828); y += 86; }
  const char *why = nullptr;
  bool ok = clv::valid(g_edit[0], &why);
  if (ok && !g_link) ok = clv::valid(g_edit[1], &why);
  if (!ok) text(644, y + 26, why ? why : "points not in order", 20, p.bad, L, true);
  else if (edited()) text(644, y + 26, "Changes not applied yet", 20, p.warn, L, true);
  else text(644, y + 26, "Applied values shown", 20, p.sub);
  y += 44;
  const float bw = 196, gap = 14;
  if (button_t(644, y, bw, 64, "Apply", "cl:Apply", B_ACCENT, ok, 24)) {
    clv::apply(g_edit[0], g_link ? g_edit[0] : g_edit[1], g_link, true);
    save_settings();
    toast(T_OK, "Condition lever calibration applied (%s)", g_link ? "both levers" : "per lever");
  }
  if (button_t(644 + bw + gap, y, bw, 64, s.on ? "Turn off" : "Turn on", "cl:OnOff", B_NORMAL, true, 24)) {
    clv::apply(s.cal[0], s.cal[1], s.link, !s.on);
    save_settings();
    toast(T_INFO, s.on ? "Propeller axes move the condition levers" : "Propeller axes are ignored");
  }
  {
    const bool gnd = S.on_ground, t = thr::test_on();
    if (button_t(644 + 2 * (bw + gap), y, bw, 64, t ? "End test" : "Test view", "cl:Test", t ? B_ON : B_NORMAL, gnd, 24)) {
      thr::test_set(!t);
      toast(T_INFO, !t ? "Test view: the levers stay put, move the hardware to see the calibrated position" : "Test view ended");
    }
    if (!gnd && hit(644 + 2 * (bw + gap), y, bw, 64, "cl:Test")) toast(T_INFO, "Test view: on the ground only (it freezes the levers)");
  }
  {
    const bool arm = now() - g_reset_t < 4;
    if (button_t(644 + 3 * (bw + gap), y, bw, 64, arm ? "Tap again" : "Reset", "cl:Reset", arm ? B_WARN : B_GHOST, true, 24)) {
      if (arm) {
        g_reset_t = -10;
        clv::defaults(); edit_from_active(); save_settings();
        toast(T_INFO, "Condition lever calibration reset: on, default points");
      } else g_reset_t = now();
    }
  }
  y += 84;
  text(644, y + 20, "Capture: put the hardware lever on the point, tap Capture. The lever goes to the nearest detent. After", 18, p.sub);
  text(644, y + 46, "loading or a mouse click, move the hardware lever to the cockpit lever's position first (pick-up).", 18, p.sub);
}

}  // namespace efb
}  // namespace dh8d
