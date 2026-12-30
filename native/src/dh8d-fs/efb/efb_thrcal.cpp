#include <cmath>
#include <cstdio>
#include <cstring>
#include "efb.h"
#include "../pwr.h"
#include "../thrcal.h"

namespace dh8d {
namespace efb {
using namespace ui;

static thr::Cal g_edit[2];
static bool g_link = true, g_inited = false;
static int g_sel = 0;                          // lever being edited (0 / 1; linked: 0)
static double g_reset_t = -10;
static const char *const kPtName[thr::T_N] = {"Full aft", "DISC", "FLT IDLE", "RATING notch", "Full forward"};
static const char *const kPtSub[thr::T_N] = {"MAX REV (-0.20)", "idle stop (0.00)", "flight idle (0.20)", "rating detent (0.88)", "over-travel (1.00)"};

static void edit_from_active() {
  const thr::State &s = thr::st();
  g_edit[0] = s.cal[0]; g_edit[1] = s.cal[1]; g_link = s.link;
  if (g_link) g_sel = 0;
}
static bool cal_eq(const thr::Cal &a, const thr::Cal &b) {
  for (int k = 0; k < thr::T_N; k++) if (std::fabs(a.pt[k] - b.pt[k]) > 1e-4 || std::fabs(a.dz[k] - b.dz[k]) > 1e-4) return false;
  return a.rev == b.rev;
}
static bool edited() {
  const thr::State &s = thr::st();
  return g_link != s.link || !cal_eq(g_edit[0], s.cal[0]) || (!g_link && !cal_eq(g_edit[1], s.cal[1]));
}
static const thr::Cal &edit_of(int lever) { return g_edit[g_link ? 0 : lever]; }
static const char *zone_name(double pl) {
  if (pl < -0.15) return "MAX REV";
  if (pl < -0.01) return "REVERSE";
  if (pl < 0.01) return "DISC";
  if (pl < PL_FI - 0.005) return "BETA";
  if (pl < PL_FI + 0.005) return "FLT IDLE";
  if (pl < PL_DET_LO) return "FLIGHT";
  if (pl <= PL_DET_HI) return "RATING";
  return "OVER";
}
const char *thrcal_status() {
  const thr::State &s = thr::st();
  if (!s.on) return "Off";   // (short: the smoke reads it from the 48-character hit tag)
  return s.link ? "On (both levers)" : "On (per lever)";
}

// ---- lever scale ------------------------------------------------------------------------------------------------------------
static const float SC_TOP = 236, SC_BOT = 806;
static float sy(double pl) { return (float)(SC_BOT - (pl - PL_MAXREV) / (1.0 - PL_MAXREV) * (SC_BOT - SC_TOP)); }
static void scale_marks(float x0, float x1, float lx) {   // detent lines across both scales, names in the middle column
  const Pal &p = P();
  struct M { double v; const char *n; };
  static const M m[5] = {{PL_MAXREV, "MAX REV"}, {PL_DISC, "DISC"}, {PL_FI, "FLT IDLE"}, {0.88, "RATING"}, {1.0, "OVER"}};
  rect(x0, sy(PL_DET_HI), x1 - x0, sy(PL_DET_LO) - sy(PL_DET_HI), Col{p.accent.r, p.accent.g, p.accent.b, 0.10f});   // RATING band 0.84..0.92
  rect(x0, sy(1.0), x1 - x0, sy(PL_DET_HI) - sy(1.0), Col{p.bad.r, p.bad.g, p.bad.b, 0.08f});                          // over-travel
  rect(x0, sy(PL_DISC), x1 - x0, sy(PL_MAXREV) - sy(PL_DISC), Col{p.warn.r, p.warn.g, p.warn.b, 0.08f});                // reverse
  for (const M &k : m) {
    line(x0, sy(k.v), x1, sy(k.v), p.line, 2);
    text(lx, sy(k.v) + 8, k.n, 20, p.sub, C, true);
  }
}
static void lever_col(int i, float cx, bool show_edit) {
  const Pal &p = P();
  const bool seen = thr::seen(i);
  const double raw = thr::raw(i), pl = pl_get(i);
  // slot
  rrect(cx - 9, SC_TOP - 6, 18, SC_BOT - SC_TOP + 12, 9, p.card2);
  rframe(cx - 9, SC_TOP - 6, 18, SC_BOT - SC_TOP + 12, 9, p.line, 2);
  // what the edited calibration gives for the hardware (hollow handle)
  if (show_edit && seen) {
    const double m = thr::map(edit_of(i), raw);
    rframe(cx - 46, sy(m) - 11, 92, 22, 6, p.mid, 3);
    char t[40]; std::snprintf(t, sizeof t, "%.2f", m);
    text(cx + 54, sy(m) + 8, t, 20, p.mid, L, true);
  }
  // the power lever itself (MSFS throttle)
  rrect(cx - 38, sy(pl) - 9, 76, 18, 5, p.accent);
  char b[64];
  std::snprintf(b, sizeof b, "Lever %d", i + 1);
  text(cx, 128, b, 28, p.text, C, true);
  std::snprintf(b, sizeof b, "%.2f %s", pl, zone_name(pl));
  text(cx, 176, b, 22, p.text, C);
  // raw axis
  const float bw = 190, bx = cx - bw / 2, by = 852;
  bar(bx, by, bw, 12, thr::wide(i) ? (raw + 1) / 2 : raw, p.mid);   // "0 TO 100%" axis: -100 .. 100 %
  if (seen) std::snprintf(b, sizeof b, "Axis %.1f %%", raw * 100);
  else std::snprintf(b, sizeof b, "Axis: move the lever");
  text(cx, by + 46, b, 22, seen ? p.text : p.sub, C);
  if (thr::picking(i)) text(cx, by + 80, "Pick-up: move to the lever", 18, p.warn, C, true);
  else if (thr::st().on && !thr::test_on()) text(cx, by + 80, "calibrated", 18, p.ok, C, true);
}

// ---- points table -----------------------------------------------------------------------------------------------------------
static void point_row(thr::Cal &c, int k, float x, float y, float w) {
  const Pal &p = P();
  const bool used = k != thr::T_AFT || c.rev;
  text(x, y + 30, kPtName[k], 26, used ? p.text : p.sub, L, true);
  text(x, y + 60, used ? kPtSub[k] : "not used (no reverse range)", 19, p.sub);
  char b[48], tag[48];
  std::snprintf(b, sizeof b, "%.1f %%", c.pt[k] * 100);
  text(x + 400, y + 44, used ? b : "-", 26, used ? p.text : p.sub, R, true);
  std::snprintf(tag, sizeof tag, "cap:%s", kPtName[k]);
  if (button_t(x + 420, y + 10, 160, 56, "Capture", tag, B_GHOST, used, 22)) {
    const int l = g_link ? (!thr::seen(0) && thr::seen(1) ? 1 : 0) : g_sel;   // linked: lever 1, or lever 2 when only that one has an axis
    const double r = thr::raw(l);
    if (!thr::seen(l)) toast(T_INFO, "Move hardware lever %d first: no axis input seen yet", l + 1);
    else { c.pt[k] = std::round(r * 10000) / 10000; toast(T_OK, "%s: axis %.1f %%", kPtName[k], r * 100); }
  }
  // dead zone -/+ (0.5 % steps)
  const float dx = x + w - 250;
  std::snprintf(tag, sizeof tag, "dz:%s -", kPtName[k]);
  if (button_t(dx, y + 10, 56, 56, "-", tag, B_NORMAL, used && c.dz[k] > 0, 30)) c.dz[k] = std::fmax(0, std::round((c.dz[k] - 0.005) * 1000) / 1000);
  std::snprintf(b, sizeof b, "\xC2\xB1%.1f %%", c.dz[k] * 100);
  text(dx + 125, y + 46, used ? b : "-", 24, used ? (c.dz[k] > 0 ? p.text : p.sub) : p.sub, C, true);
  std::snprintf(tag, sizeof tag, "dz:%s +", kPtName[k]);
  if (button_t(dx + 194, y + 10, 56, 56, "+", tag, B_NORMAL, used && c.dz[k] < thr::DZ_MAX - 1e-6, 30))
    c.dz[k] = std::fmin(thr::DZ_MAX, std::round((c.dz[k] + 0.005) * 1000) / 1000);
  rect(x, y + 82, w, 1, p.line);
}

void draw_thrcal() {
  const Pal &p = P();
  thr::app_seen();
  if (!g_inited) { edit_from_active(); g_inited = true; }
  const thr::State &s = thr::st();
  // ---- live levers
  card(40, 84, 560, 920, nullptr);
  scale_marks(64, 576, 320);
  lever_col(0, 160, true);
  lever_col(1, 480, true);
  // ---- calibration
  card(620, 84, 876, 920, "Calibration");
  {
    const char *st = thr::test_on() ? "TEST VIEW - levers frozen, hardware not applied" : s.on ? "ON - the levers follow this calibration"
                                                                                          : "OFF - the simulator maps the axis (default)";
    text(1472, 128, st, 21, thr::test_on() ? p.warn : s.on ? p.ok : p.sub, R, true);
  }
  float y = 150;
  // lever choice + link
  if (toggle(644, y, 420, "Same values for both", g_link)) {
    g_link = !g_link;
    if (g_link) g_sel = 0; else g_edit[1] = g_edit[0];
  }
  for (int i = 0; i < 2; i++) {
    char lb[16], tg[16]; std::snprintf(lb, sizeof lb, "Lever %d", i + 1); std::snprintf(tg, sizeof tg, "lever:%d", i + 1);
    const bool sel = !g_link && g_sel == i;
    if (button_t(1100 + i * 186, y + 6, 176, 54, lb, tg, sel ? B_ON : B_NORMAL, !g_link, 22)) g_sel = i;
  }
  y += 78;
  thr::Cal &c = g_edit[g_link ? 0 : g_sel];
  if (toggle(644, y, 828, "Reverse range on the axis", c.rev)) c.rev = !c.rev;
  y += 72;
  for (int k = 0; k < thr::T_N; k++) { point_row(c, k, 644, y, 828); y += 86; }
  // validation / state of the edit
  const char *why = nullptr;
  bool ok = thr::valid(g_edit[0], &why);
  if (ok && !g_link) { ok = thr::valid(g_edit[1], &why); }
  if (!ok) text(644, y + 26, why ? why : "points not in order", 20, p.bad, L, true);
  else if (edited()) text(644, y + 26, "Changes not applied yet", 20, p.warn, L, true);
  else text(644, y + 26, "Applied values shown", 20, p.sub);
  y += 44;
  // buttons
  const float bw = 196, gap = 14;
  if (button_t(644, y, bw, 64, "Apply", "thr:Apply", B_ACCENT, ok, 24)) {
    thr::apply(g_edit[0], g_link ? g_edit[0] : g_edit[1], g_link, true);
    save_settings();
    toast(T_OK, "Throttle calibration applied (%s)", g_link ? "both levers" : "per lever");
  }
  if (button_t(644 + bw + gap, y, bw, 64, s.on ? "Turn off" : "Turn on", "thr:OnOff", B_NORMAL, s.on || (thr::valid(s.cal[0], nullptr) && thr::valid(s.cal[1], nullptr)), 24)) {
    thr::apply(s.cal[0], s.cal[1], s.link, !s.on);
    save_settings();
    toast(T_INFO, "Throttle calibration %s", s.on ? "on" : "off - the simulator maps the axis");
  }
  {
    const bool gnd = S.on_ground, t = thr::test_on();
    if (button_t(644 + 2 * (bw + gap), y, bw, 64, t ? "End test" : "Test view", "thr:Test", t ? B_ON : B_NORMAL, gnd, 24)) {
      thr::test_set(!t);
      toast(T_INFO, !t ? "Test view: the levers stay put, move the hardware to see the calibrated position" : "Test view ended");
    }
    if (!gnd && hit(644 + 2 * (bw + gap), y, bw, 64, "thr:Test")) toast(T_INFO, "Test view: on the ground only (it freezes the levers)");
  }
  {
    const bool arm = now() - g_reset_t < 4;
    if (button_t(644 + 3 * (bw + gap), y, bw, 64, arm ? "Tap again" : "Reset", "thr:Reset", arm ? B_WARN : B_GHOST, true, 24)) {
      if (arm) {
        g_reset_t = -10;
        thr::defaults(); edit_from_active(); save_settings();
        toast(T_INFO, "Throttle calibration reset: off, default points (the simulator maps the axis)");
      } else g_reset_t = now();
    }
  }
  y += 84;
  text(644, y + 20, "Capture: put the hardware lever on the point, tap Capture. Dead zone: the lever snaps to that point", 18, p.sub);
  text(644, y + 46, "within the band. Apply saves and switches the calibration on.", 18, p.sub);
}

}  // namespace efb
}  // namespace dh8d
