#include <cmath>
#include <cstdio>
#include <cstring>
#include "efb.h"
#include "../walk.h"
#include "../rec.h"
#include "../sys.h"
#include "../coldsoak.h"
#include "../pwr.h"
#include "../refuel.h"

namespace dh8d {
namespace efb {
using namespace ui;

static Col lime() { const Pal &p = P(); return SET.dark ? p.accent : p.mid; }

static bool g_push_ui = false, g_cov_ui = false;
static void draw_pushback() {
  const Pal &p = P();
  card(780, 490, 716, 514, "Pushback");
  char b[128];
  if (!TUG.state) std::snprintf(b, sizeof b, "Tug not connected");
  else if (std::fabs(TUG.v) > 0.05) std::snprintf(b, sizeof b, "%s %.1f kt", TUG.v < 0 ? "Pushing back" : "Towing forward", std::fabs(TUG.v));
  else std::snprintf(b, sizeof b, "Tug connected, %s", TUG.moving ? "waiting (parking brake?)" : "stopped");
  text(1472, 534, b, 25, TUG.state ? p.text : p.sub, R, true);
  if (!TUG.state) { if (button_t(804, 552, 320, 58, "Connect tug", "push:connect", B_ACCENT, true, 25)) tug_connect(true); }
  else if (button_t(804, 552, 320, 58, "Disconnect", "push:disconnect", B_NORMAL, std::fabs(TUG.v) < 0.05, 25)) tug_connect(false);
  if (button_t(1152, 552, 320, 58, "MSFS tug", "push:msfs", B_GHOST, !TUG.state, 25)) pushback_toggle();
  if (button_t(804, 622, 158, 56, "Push back", "push:back", !TUG.fwd ? B_ON : B_NORMAL, true, 23)) TUG.fwd = false;
  if (button_t(968, 622, 158, 56, "Tow forward", "push:fwd", TUG.fwd ? B_ON : B_NORMAL, true, 23)) TUG.fwd = true;
  if (button_t(1152, 622, 157, 56, "Slow", "push:slow", TUG.slow ? B_ON : B_NORMAL, true, 23)) TUG.slow = true;
  if (button_t(1315, 622, 157, 56, "Normal", "push:normal", !TUG.slow ? B_ON : B_NORMAL, true, 23)) TUG.slow = false;
  int d = 0;
  const int deg = (int)std::lround(TUG.steer_set * 60);
  if (deg == 0) std::snprintf(b, sizeof b, "straight"); else std::snprintf(b, sizeof b, "tail %s %d", deg < 0 ? "left" : "right", std::abs(deg));
  if (stepper(804, 682, 668, "Turn", b, &d, true)) TUG.steer_set = clamp(std::round((TUG.steer_set + (d == 1 || d == -1 ? d * 0.1 : d / 10 * 0.5)) * 10) / 10, -1, 1);
  if (toggle(804, 744, 668, "Steer with rudder pedals", TUG.pedals)) TUG.pedals = !TUG.pedals;
  if (button_t(804, 818, 320, 72, "Start", "push:start", B_ACCENT, !TUG.moving || std::fabs(TUG.v) < 0.05, 30)) tug_start();
  if (button_t(1152, 818, 320, 72, "STOP", "push:stop", B_WARN, TUG.state != 0, 30)) tug_stop();
  text(804, 918, "Turn = where the tail goes. Chocks away, parking brake off to push.", 19, p.sub);
  if (button_t(804, 934, 668, 56, "Back to fuel and passengers", "push:close", B_GHOST, true, 25)) g_push_ui = false;
}
static void draw_covers() {              // covers of the parked aircraft, one switch each, in the order of a walk round the nose and to both engines
  const Pal &p = P();
  const int n = walk::fitted();
  card(780, 490, 716, 514, "Covers");
  if (n) textf(1472, 534, 25, p.warn, R, "%d of %d fitted", n, (int)walk::N); else text(1472, 534, "all removed", 25, p.sub, R, true);
  static const char *kLab[3][2] = {{"Left pitot", "Right pitot"}, {"Left stall vane", "Right stall vane"}, {"Eng 1 + prop tie", "Eng 2 + prop tie"}};
  static const int kRow[3][2] = {{walk::PIT_L, walk::PIT_R}, {walk::AOA_L, walk::AOA_R}, {walk::INT_L, walk::INT_R}};
  for (int r = 0; r < 3; r++) for (int s = 0; s < 2; s++) {
    const int i = kRow[r][s]; const bool f = walk::on(i);
    if (!toggle(804.f + s * 354, 556.f + r * 64, 314, kLab[r][s], f, true, 25)) continue;
    if (const char *why = walk::set(i, !f)) toast(T_WARN, "%s cover: %s", walk::name(i), why);
  }
  if (button_t(804, 752, 320, 50, "Fit all", "cov:fit", B_NORMAL, n < walk::N, 27)) if (const char *why = walk::set_all(true)) toast(T_WARN, "Covers: %s", why);
  if (button_t(1152, 752, 320, 50, "Remove all", "cov:off", B_ACCENT, n > 0, 27)) { if (const char *why = walk::set_all(false)) toast(T_WARN, "Covers: %s", why); else toast(T_OK, "All covers removed"); }
  text(804, 846, "Covers and ties on in Cold & Dark:", 24, p.text);          // the same choice as on the Cold & dark state
  if (button_t(1236, 814, 112, 46, "YES", "cov:cold:yes", SET.covers ? B_ON : B_NORMAL, true, 23)) { walk::cold_covers(true); save_settings(); }
  if (button_t(1360, 814, 112, 46, "NO", "cov:cold:no", SET.covers ? B_NORMAL : B_ON, true, 23)) { walk::cold_covers(false); save_settings(); }
  text(804, 888, "Lack of instrument readouts and engine faults when covers are not removed", 18, p.sub);
  text(804, 914, "are simulated. Remember to remove the covers during walkaround.", 18, p.sub);
#ifdef DH8_MSFS2020
  if (button_t(804, 934, 668, 56, "Back to fuel and passengers", "cov:close", B_GHOST, true, 25)) g_cov_ui = false;
#else
  if (button_t(804, 934, 320, 56, "Back", "cov:close", B_GHOST, true, 25)) g_cov_ui = false;
  if (button_t(1152, 934, 320, 56, "Get out and walk around", "cov:walk", B_NORMAL, true, 24)) if (const char *why = walk::get_out()) toast(T_WARN, "Walk around: %s", why);
#endif
}
static const char *power_line(bool *warn) {
  static char b[96];
  const Elec &e = S.el;
  *warn = false;
  if (e.dc_gen_on[0] || e.dc_gen_on[1]) return "Power: engine generators";
  if (e.dc_ext || e.ac_ext) return e.dc_ext && e.ac_ext ? "Power: DC and AC ground power on line" : e.dc_ext ? "Power: DC ground power on line" : "Power: AC ground power on line";
  if (SX.ext_dc_trip || SX.ext_ac_rej) { *warn = true; return SX.ext_dc_trip ? "DC GPU voltage out of limits: not on line" : "AC GPU out of limits: not on line"; }
  if (e.apu_gen_on) return "Power: APU generator";
  if (!e.dc_any()) return gpu_on(0) ? gpu_on(1) ? "GPUs ready: select DC and AC EXT PWR on the overhead" : "DC GPU ready: select DC EXT PWR on the overhead" : gpu_on(1) ? "AC GPU ready: select AC EXT PWR on the overhead" : "Aircraft not powered";
  const double soc = std::fmin(e.soc_main, e.soc_aux);
  *warn = soc < 0.5;
  std::snprintf(b, sizeof b, gpu_on() ? gpu_on(0) ? "On batteries, %.0f %%: select DC EXT PWR on the overhead" : "On batteries, %.0f %%: select AC EXT PWR on the overhead" : "On batteries, %.0f %% left: use ground power or the APU", soc * 100);
  return b;
}
void draw_ground() {
  const Pal &p = P();
  if (draw_ac_map() == 1) { g_push_ui = !g_push_ui; g_cov_ui = false; }

  card(40, 490, 720, 514, "Doors");
  float y = 542;
  for (int i = 0; i < N_DOOR_ROWS; i++) {
    const double d = door_pos(i);
    const bool f = door_failed(i);
    text(64, y + 24, door_label(i), 24, p.text);
    const char *st = f ? (d > 0.05 ? "open, not locked" : "NOT LOCKED") : d > 0.95 ? "open" : d < 0.05 ? "closed" : "moving";
    text(64, y + 47, st, 19, f ? p.bad : d > 0.05 ? p.warn : p.sub, L, f);
    const char *lab = f && d <= 0.5 ? "Secure" : door_wanted(i) ? "Close" : "Open";
    char tag[40]; std::snprintf(tag, sizeof tag, "door:%d:%s", i, lab);
    if (button_t(568, y + 5, 168, 47, lab, tag, f ? B_WARN : B_NORMAL, true, 24)) door_toggle(i);
    y += 57;
  }
  // nose compartments (battery, oxygen, equipment): four small doors, one button each, lit while open
  {
    int open = 0; bool mov = false;
    for (int i = N_DOOR_ROWS; i < N_DOORS; i++) { const double d = door_pos(i); open += d > 0.95; mov = mov || (d >= 0.05 && d <= 0.95); }
    char st[24]; std::snprintf(st, sizeof st, open ? "%d open" : "closed", open);
    text(64, y + 24, "Nose compartments", 24, p.text);
    text(64, y + 47, mov ? "moving" : st, 19, open || mov ? p.warn : p.sub);
    static const char *const kLab[4] = {"L up", "L low", "R up", "R low"};
    for (int k = 0; k < 4; k++) {
      const int i = N_DOOR_ROWS + k; char tag[24]; std::snprintf(tag, sizeof tag, "door:%d", i);
      if (button_t(316.f + k * 106, y + 5, 102, 47, kLab[k], tag, door_wanted(i) ? B_ON : B_NORMAL, true, 22)) door_toggle(i);
    }
  }
  if (g_push_ui) { draw_pushback(); return; }
  if (g_cov_ui) { draw_covers(); return; }

  card(780, 490, 716, 160, "Equipment");
  { char cb[24]; const int nc = walk::fitted(); std::snprintf(cb, sizeof cb, nc ? "Covers (%d)" : "Covers", nc); if (button_t(976, 502, 138, 46, cb, "cov:open", nc ? B_ON : B_NORMAL, true, 22)) g_cov_ui = true; }
  if (button_t(1122, 502, 176, 46, "Nose gear lock", "nose:lock", nose_lock_on() ? B_ON : B_NORMAL, stopped_on_ground(), 23)) nose_lock_set(!nose_lock_on());
  if (button_t(1306, 502, 166, 46, TUG.state ? "Tug connected" : "Pushback", "push:open", TUG.state ? B_ON : B_NORMAL, true, 24)) g_push_ui = true;
  if (toggle(804, 550, 218, "DC GPU", gpu_on(0))) gpu_set(0, !gpu_on(0));
  if (toggle(1036, 550, 218, "AC GPU", gpu_on(1))) gpu_set(1, !gpu_on(1));
  if (toggle(1268, 550, 204, "Chocks", chocks_on())) chocks_set(!chocks_on());
  if (lget("DH8D_GND_CHOCK_HOLD") > 0.5) text(804, 636, "Chocks holding the aircraft", 22, p.warn, L, true);
  else if (nose_lock_on()) text(804, 636, "Nose gear ground lock engaged: the nose gear cannot retract", 22, p.warn, L, true);
  else if (CSK.heat > 0) { char hb[64]; std::snprintf(hb, sizeof hb, "Ground heater on: %.0f s left", std::ceil(CSK.heat)); text(804, 636, hb, 22, p.warn); }
  else if (cold_left() > 0 || CSK.apu) {
    char cb[96]; std::snprintf(cb, sizeof cb, cold_left() > 0 ? "Stood in the cold: displays need %.0f s of warm-up" : "Stood in the cold: preheat the APU", cold_left()); text(804, 636, cb, 21, p.warn);
    if (button_t(1330, 606, 142, 38, "Preheat", "cold:heat", B_ACCENT, stopped_on_ground(), 21)) { cold_heat(true); toast(T_INFO, "Ground heater connected: 3 minutes"); }
  }
  else if (fueling_panel() || RFL.door) text(804, 636, "Refuel panel open: FUELING ON", 22, p.warn);
  else if (walk::fitted()) text(804, 636, "Covers fitted: remove them before the start", 22, p.warn);
  else { bool w; const char *s = power_line(&w); text(804, 636, s, 22, w ? p.warn : p.sub, L, w); }

  const bool gnd = stopped_on_ground();
  char b[96];
  card(780, 662, 716, 202, "Fuel");
  std::snprintf(b, sizeof b, "%s on board", wfmt(fuel_now())); text(1472, 706, b, 26, p.text, R, true);
  { char mx[64]; std::snprintf(mx, sizeof mx, "max. %s, never defuels", wfmt(FUEL_MAX)); text(884, 706, mx, 20, p.sub); }
  bar(804, 722, 668, 14, fuel_now() / FUEL_MAX, lime());
  int d;
  if (stepper(804, 740, 668, "Target", wfmt(FUEL_TGT), &d, true)) FUEL_TGT = clamp(FUEL_TGT + (d == 1 || d == -1 ? d * 50 : d / 10 * 500), 0, FUEL_MAX);
  if (button(804, 804, 320, 50, refueling() ? "Refuelling ..." : "Refuel", B_ACCENT, gnd && !refueling(), 26)) refuel_start(false);
  if (button(1152, 804, 320, 50, "Instant", B_NORMAL, gnd, 26)) refuel_start(true);

  card(780, 876, 716, 128, "Passengers & baggage");
  LbLive l; lb_live(l);
  std::snprintf(b, sizeof b, "%d on board, %d planned", l.pax, PLAN.pax);
  text(1472, 920, b, 23, p.text, R);
  if (button(804, 936, 210, 52, lb_boarding() == 1 ? "Boarding ..." : "Board (+ fuel)", B_ACCENT, gnd && !lb_boarding(), 24)) lb_board_start();
  if (button(1026, 936, 210, 52, lb_boarding() == 2 ? "Deboarding ..." : "Deboard", B_NORMAL, gnd && !lb_boarding(), 24)) lb_deboard_start();
  if (lb_boarding()) bar(1256, 956, 216, 14, lb_board_progress(), p.ok);
  else { text(1472, 958, wfmt(l.payload), 24, p.text, R, true); text(1472, 982, "payload on board", 19, p.sub, R); }
}

static constexpr int FT_NONE = 0, FT_IAS = 1, FT_V1 = 2, FT_ALT = 3, FT_TIME = 4, FT_PHASE = 5, FT_RANDOM = 6, FT_N = 7;
static constexpr int PH_N = 7;

static int g_fcat = 15;                 // group shown (Engines first)
static int g_fview = 0;
static const char *rnd_text();
static int g_fpage = 0;                 // page of the group / overview
static int g_ed = -1;                   // item in the arm editor (-1 none)
static int g_ed_trig = FT_IAS;
static double g_ed_val[FT_N] = {0, 100, 0, 3000, 5, 0, 30};
static int g_ed_phase = 1;              // lift-off

static Col fwhite(float a = 1) { return Col{1, 1, 1, a}; }
static Col fdim(Col c, float k) { return Col{c.r * k, c.g * k, c.b * k, c.a}; }
// text that fits w: shrinks down to min size, then ends in "..."
static void fit_text(float x, float y, const char *s, float size, float min_size, float w, Col c, bool bold = false) {
  float z = size;
  auto W = [&](const char *t, float sz) { return bold ? text_wb(t, sz) : text_w(t, sz); };
  while (z > min_size && W(s, z) > w) z -= 1;
  if (W(s, z) <= w) { text(x, y, s, z, c, L, bold); return; }
  char b[160]; std::snprintf(b, sizeof b, "%s", s);
  int n = (int)std::strlen(b);
  while (n > 4) { n--; b[n] = 0; char t[164]; std::snprintf(t, sizeof t, "%s...", b); if (W(t, z) <= w) { text(x, y, t, z, c, L, bold); return; } }
  text(x, y, s, z, c, L, bold);
}
static void badge(float cx, float cy, int n, Col bg) {
  char b[8]; std::snprintf(b, sizeof b, "%d", n);
  circle(cx, cy, 12, bg);
  text(cx, cy + 5.5f, b, 15, fwhite(), C, true);
}
static void fail_counts(int cat, int *act, int *arm) {
  *act = *arm = 0;
  for (int k = 0; k < kFailN; k++) if (cat < 0 || kFail[k].cat == cat) { *act += fail_is(k); *arm += fail_trig(k) != FT_NONE; }
}
// a category / overview tile: small top line, name, red (active) and amber (armed) count badges
static bool fail_tile(float x, float y, float w, float h, const char *top, const char *name, const char *tag, bool sel, int act, int arm) {
  const Pal &p = P();
  Col bg = sel ? p.mid : p.card2;
  if (pressing(x, y, w, h)) bg = fdim(bg, 0.85f);
  rrect(x, y, w, h, 6, bg);
  text(x + 12, y + 22, top, 15, sel ? fwhite(0.75f) : p.sub);
  fit_text(x + 12, y + 48, name, 21, 16, w - 20, sel ? fwhite() : p.text, sel);
  float bx = x + w - 16;
  if (act) { badge(bx, y + 16, act, p.bad); bx -= 28; }
  if (arm) badge(bx, y + 16, arm, p.warn);
  return hit(x, y, w, h, tag);
}
static void ed_open(int k) {
  g_ed = k;
  const int t = fail_trig(k);
  if (t != FT_NONE) {
    g_ed_trig = t;
    if (t == FT_PHASE) g_ed_phase = (int)fail_trig_val(k); else g_ed_val[t] = fail_trig_val(k);
  } else {
    const double v1 = fail_v1();
    g_ed_val[FT_IAS] = v1 > 0 ? v1 : 100;
  }
}
// one item row (category page): name + cue / state line, switch (fail now / repair), Arm button
static void fail_row(float x, float y, int k) {
  const Pal &p = P();
  const bool on = fail_is(k);
  const int tr = fail_trig(k);
  const float tw = 596;
  if (pressing(x - 8, y, tw + 8, 64)) rrect(x - 8, y, tw + 8, 64, 6, Col{p.line.r, p.line.g, p.line.b, 0.5f});
  fit_text(x, y + 30, kFail[k].name, 26, 20, tw - 108, on ? p.bad : p.text, on);
  char sub[160];
  Col sc = p.sub;
  if (on) { std::snprintf(sub, sizeof sub, "ACTIVE - %s", fail_cue(k)); sc = p.bad; }
  else if (tr != FT_NONE) { std::snprintf(sub, sizeof sub, "ARMED - %s", fail_trig_text(k)); sc = p.warn; }
  else std::snprintf(sub, sizeof sub, "%s%s", fail_ind_only(k) ? "Indication only: " : "", fail_cue(k));
  fit_text(x, y + 57, sub, 19, 15, tw - 108, sc);
  const float sx = x + tw - 96, sy = y + 10;   // switch (the toggle widget's look)
  if (on) { rrect(sx, sy, 96, 44, 22, p.bad); circle(sx + 74, sy + 22, 12, fwhite()); }
  else { rframe(sx + 1.5f, sy + 1.5f, 93, 41, 20.5f, p.text, 3); circle(sx + 22, sy + 22, 12, p.text); }
  char t[64];
  std::snprintf(t, sizeof t, "toggle:%s", kFail[k].name);
  if (hit(x - 8, y, tw + 8, 64, t)) fail_set(k, !on);
  // Arm (amber when armed; greyed while the failure is active)
  const float ax = x + tw + 12, ay = y + 6, aw = 92, ah = 52;
  if (on) { rframe(ax + 1, ay + 1, aw - 2, ah - 2, 6, p.line, 2); text(ax + aw / 2, ay + 34, "Arm", 22, p.line, C); return; }
  if (tr != FT_NONE) rrect(ax, ay, aw, ah, 6, pressing(ax, ay, aw, ah) ? fdim(p.warn, 0.85f) : p.warn);
  else { if (pressing(ax, ay, aw, ah)) rrect(ax, ay, aw, ah, 6, Col{p.line.r, p.line.g, p.line.b, 0.6f}); rframe(ax + 1, ay + 1, aw - 2, ah - 2, 6, p.sub, 2); }
  text(ax + aw / 2, ay + 34, tr != FT_NONE ? "Armed" : "Arm", 22, tr != FT_NONE ? fwhite() : p.text, C, tr != FT_NONE);
  std::snprintf(t, sizeof t, "arm:%s", kFail[k].name);
  if (hit(ax, ay, aw, ah, t)) ed_open(k);
}
// page control in a card header (only with more than one page): "<  2 / 3  >"
static void fail_pager(float y, int pages) {
  const Pal &p = P();
  if (g_fpage >= pages) g_fpage = pages - 1;
  if (g_fpage < 0) g_fpage = 0;
  if (pages <= 1) return;
  if (button_t(1250, y, 56, 52, "<", "page:prev", B_NORMAL, g_fpage > 0, 28)) g_fpage--;
  textf(1368, y + 36, 24, p.text, C, "%d / %d", g_fpage + 1, pages);
  if (button_t(1430, y, 56, 52, ">", "page:next", B_NORMAL, g_fpage < pages - 1, 28)) g_fpage++;
}
static void draw_fail_group() {
  const Pal &p = P();
  card(40, 218, 1456, 656);
  textf(64, 262, 26, p.text, L, "ATA %s  %s", kFailAta[g_fcat], kFailCatLong[g_fcat]);
  int idx[64], n = 0;
  for (int k = 0; k < kFailN && n < 64; k++) if (kFail[k].cat == g_fcat) idx[n++] = k;
  const int per = 16, pages = (n + per - 1) / per;
  fail_pager(222, pages);
  if (pages <= 1) text(1472, 262, "Switch: fail now  -  Arm: fail later", 20, p.sub, R);
  for (int i = g_fpage * per; i < n && i < (g_fpage + 1) * per; i++) {
    const int r = i - g_fpage * per;
    fail_row(68 + (r % 2) * 712, 282 + (r / 2) * 72, idx[i]);
  }
}
static void draw_fail_overview() {
  const Pal &p = P();
  card(40, 218, 1456, 656);
  text(64, 262, "Active and armed failures", 26, p.text, L, true);
  if (fail_rnd_at() > 0) {
    const float x = 64 + text_wb("Active and armed failures", 26) + 28;
    fit_text(x, 262, rnd_text(), 20, 15, 1236 - x, p.warn);
  }
  int idx[256], n = 0;
  for (int k = 0; k < kFailN && n < 256; k++) if (fail_is(k)) idx[n++] = k;            // active first, then armed
  for (int k = 0; k < kFailN && n < 256; k++) if (!fail_is(k) && fail_trig(k) != FT_NONE) idx[n++] = k;
  const int nl = lock_count(), per = 8, tot = 2 * nl + n, pages = tot ? (tot + per - 1) / per : 1;
  fail_pager(222, pages);
  if (!tot) {
    text(768, 520, "No failure is active or armed.", 30, p.sub, C);
    text(768, 566, "Pick a group above: the switch fails an item now, Arm sets it to fail later.", 22, p.sub, C);
    return;
  }
  char t[64], sub[200];
  for (int j = 0; j < nl; j++) {
    const int r = 2 * j - g_fpage * per; int id = -1;
    if (r < 0 || r >= per) continue;
    const LockItem *l = lock_get(j, &id); if (!l) break;
    const float y = 282 + r * 72;
    if (r) rect(64, y - 4, 1408, 1, p.line);
    fit_text(64, y + 30, l->name, 26, 20, 1240, p.bad, true);
    std::snprintf(sub, sizeof sub, "LOCKED - %s", l->what);
    fit_text(64, y + 57, sub, 19, 15, 1240, p.bad);
    fit_text(64, y + 88, l->hand1, 21, 15, 1400, p.text);
    fit_text(64, y + 116, l->hand2, 21, 15, 1400, p.text);
    std::snprintf(t, sizeof t, "clear:%d", id);
    if (button_t(1336, y + 6, 136, 52, "Clear", t, B_ACCENT, true, 22)) { lock_clear(id); toast(T_OK, l->done); }
  }
  for (int i = g_fpage * per > 2 * nl ? g_fpage * per - 2 * nl : 0; i < n && 2 * nl + i < (g_fpage + 1) * per; i++) {
    const int k = idx[i], r = 2 * nl + i - g_fpage * per;
    const float y = 282 + r * 72;
    const bool on = fail_is(k);
    if (r) rect(64, y - 4, 1408, 1, p.line);
    fit_text(64, y + 30, kFail[k].name, 26, 20, 1050, on ? p.bad : p.text, true);
    if (on) std::snprintf(sub, sizeof sub, "ACTIVE - ATA %s %s - %s", kFailAta[kFail[k].cat], kFailCat[kFail[k].cat], fail_cue(k));
    else std::snprintf(sub, sizeof sub, "ARMED %s - ATA %s %s", fail_trig_text(k), kFailAta[kFail[k].cat], kFailCat[kFail[k].cat]);
    fit_text(64, y + 57, sub, 19, 15, 1050, on ? p.bad : p.warn);
    if (on) {
      std::snprintf(t, sizeof t, "repair:%s", kFail[k].name);
      if (button_t(1336, y + 6, 136, 52, "Repair", t, B_NORMAL, true, 22)) fail_set(k, false);
    } else {
      std::snprintf(t, sizeof t, "edit:%s", kFail[k].name);
      if (button_t(1188, y + 6, 136, 52, "Change", t, B_NORMAL, true, 22)) { ed_open(k); g_fview = 0; g_fcat = kFail[k].cat; }
      std::snprintf(t, sizeof t, "disarm:%s", kFail[k].name);
      if (button_t(1336, y + 6, 136, 52, "Disarm", t, B_NORMAL, true, 22)) fail_disarm(k);
    }
  }
}
// arm editor (replaces the group list): trigger, its value, a preview, Arm / Fail now / Disarm / Back
static void draw_fail_editor() {
  const Pal &p = P();
  const int k = g_ed;
  card(40, 218, 1456, 656);
  text(64, 258, fail_trig(k) != FT_NONE ? "Armed failure" : "Arm failure", 20, p.sub);
  fit_text(64, 298, kFail[k].name, 32, 24, 1400, p.text, true);
  char b[200];
  std::snprintf(b, sizeof b, "ATA %s %s - %s%s", kFailAta[kFail[k].cat], kFailCatLong[kFail[k].cat], fail_ind_only(k) ? "indication only: " : "", fail_cue(k));
  fit_text(64, 334, b, 20, 16, 1400, p.sub);
  static const char *const TN[FT_N] = {"", "Airspeed", "At V1", "Altitude", "Timer", "Flight phase", "Random"};
  static const char *const TT[FT_N] = {"", "trig:Airspeed", "trig:At V1", "trig:Altitude", "trig:Timer", "trig:Flight phase", "trig:Random"};
  text(64, 386, "Fails", 22, p.sub);
  for (int t = 1; t < FT_N; t++)
    if (button_t(160 + (t - 1) * 222, 352, 210, 60, TN[t], TT[t], t == g_ed_trig ? B_ON : B_NORMAL, true, 23)) g_ed_trig = t;
  const float y = 436;
  int d = 0;
  double &v = g_ed_val[g_ed_trig];
  switch (g_ed_trig) {
    case FT_IAS:
      std::snprintf(b, sizeof b, "%.0f kt", v);
      if (stepper(64, y, 940, "Indicated airspeed", b, &d, true)) v = clamp(v + d, 40, 300);
      std::snprintf(b, sizeof b, "Fails when the airspeed passes this value, rising or falling from now (now %.0f kt).", S.ias);
      text(64, y + 112, b, 21, p.sub);
      break;
    case FT_V1: {
      const double v1 = fail_v1();
      if (v1 > 0) std::snprintf(b, sizeof b, "V1 now: %.0f kt (captain's PFD bug, else the speeds sent from the tablet).", v1);
      else std::snprintf(b, sizeof b, "V1 is not set yet: set it with Take-off and Landing Speeds or the PFD speed bugs.");
      text(64, y + 40, b, 24, v1 > 0 ? p.text : p.warn);
      text(64, y + 84, "Fails on the take-off roll when the airspeed reaches the V1 set at that moment.", 21, p.sub);
      break;
    }
    case FT_ALT: {
      const int ft = (int)std::lround(v);
      std::snprintf(b, sizeof b, "%d ft", ft);
      if (stepper(64, y, 940, "Altitude", b, &d, true)) v = clamp(v + (d == 1 || d == -1 ? d * 100 : d / 10 * 1000), -1000, 27000);
      std::snprintf(b, sizeof b, "Fails when the indicated altitude passes this value, climbing or descending from now (now %.0f ft).", S.alt);
      text(64, y + 112, b, 21, p.sub);
      break;
    }
    case FT_TIME:
      std::snprintf(b, sizeof b, "%.0f min", v);
      if (stepper(64, y, 940, "Delay", b, &d, true)) v = clamp(v + d, 1, 600);
      text(64, y + 112, "Fails this long after arming (simulator time).", 21, p.sub);
      break;
    case FT_RANDOM:
      std::snprintf(b, sizeof b, "%.0f min", v);
      if (stepper(64, y, 940, "Within", b, &d, true)) v = clamp(v + d, 1, 600);
      text(64, y + 112, "Fails at a random moment inside this window from arming.", 21, p.sub);
      break;
    case FT_PHASE: {
      static const char *const PT[PH_N] = {"phase:Take-off roll", "phase:Lift-off", "phase:Climb", "phase:Cruise", "phase:Descent", "phase:Approach", "phase:Touchdown"};
      static const char *const PD[PH_N] = {"On the ground above 40 kt ground speed.", "When the wheels leave the ground.",
                                           "Climbing more than 500 fpm above 400 ft radio height for 5 s.",
                                           "Level (within 300 fpm) above 3,000 ft radio height for 1 min.",
                                           "Descending more than 500 fpm above 1,500 ft radio height for 10 s.",
                                           "Descending below 2,000 ft radio height for 5 s.", "When the wheels touch the ground after flying."};
      for (int ph = 0; ph < PH_N; ph++)
        if (button_t(64 + (ph % 4) * 352, y + (ph / 4) * 72, 340, 60, fail_phase_name(ph), PT[ph], ph == g_ed_phase ? B_ON : B_NORMAL, true, 23)) g_ed_phase = ph;
      text(64, y + 176, PD[g_ed_phase], 21, p.sub);
      break;
    }
    default: break;
  }
  const double val = g_ed_trig == FT_PHASE ? g_ed_phase : g_ed_val[g_ed_trig];
  std::snprintf(b, sizeof b, "Will fail %s", fail_trig_preview(g_ed_trig, val));
  fit_text(64, 700, b, 26, 20, 1400, p.warn, true);
  const bool on = fail_is(k), armed = fail_trig(k) != FT_NONE;
  if (on) text(64, 740, "This failure is active now: repair it first to arm it again.", 21, p.bad);
  if (button_t(64, 772, 300, 80, armed ? "Arm again" : "Arm", "do:arm", B_ACCENT, !on, 28)) {
    if (fail_arm(k, g_ed_trig, val)) toast(T_OK, "Armed: %s", kFail[k].name);
    g_ed = -1;
  }
  if (button_t(388, 772, 300, 80, "Fail now", "do:now", B_WARN, !on, 28)) { fail_set(k, true); g_ed = -1; }
  if (button_t(712, 772, 300, 80, "Disarm", "do:disarm", B_NORMAL, armed, 28)) { fail_disarm(k); g_ed = -1; }
  if (button_t(1172, 772, 300, 80, "Back", "do:back", B_GHOST, true, 28)) g_ed = -1;
}
static const char *rnd_text() {   // status of the random failure for the status bar / overview
  static char b[160];
  const double at = fail_rnd_at();
  if (at <= 0) { std::snprintf(b, sizeof b, "%s", SET.rnd_fail ? "Random failure: fired or not armed" : "Random failures off (Settings > Realism)"); return b; }
  if (!SET.fail_instr) { std::snprintf(b, sizeof b, "Random failure armed (time hidden)"); return b; }
  const double left = std::fmax(0, at - now());
  const int k = fail_rnd_pick();
  std::snprintf(b, sizeof b, "Random: %s in %d:%02d", k >= 0 ? kFail[k].name : "-", (int)(left / 60), (int)std::fmod(left, 60));
  return b;
}
static void draw_fail_options() {
  const Pal &p = P();
  card(40, 218, 1456, 656);
  text(64, 262, "Random failures and realism", 26, p.text, L, true);
  static const char *const W[4] = {"off", "within 30 min", "within 2 h", "within 10 min"};
  char b[160];
  std::snprintf(b, sizeof b, "Random failure: %s (Settings > Realism > Failures). Groups that may fail at random:", W[SET.rnd_fail & 3]);
  text(64, 304, b, 22, p.sub);
  const float bw = (1408.f - 3 * 12) / 4;
  for (int c = 0; c < kFailCatN; c++) {
    const float x = 64 + (c % 4) * (bw + 12), y = 322 + (c / 4) * 64;
    char tag[40]; std::snprintf(tag, sizeof tag, "rnd:%s", kFailCat[c]);
    const bool on = fail_rnd_cat_on(c);
    if (button_t(x, y, bw, 54, kFailCat[c], tag, on ? B_ON : B_NORMAL, true, 24)) { SET.rnd_excl ^= 1 << c; save_settings(); }
  }
  if (toggle(64, 592, 1408, "Several random failures", SET.rnd_multi != 0)) { SET.rnd_multi = !SET.rnd_multi; save_settings(); }
  if (toggle(64, 662, 1408, "Instructor view (random failure time)", SET.fail_instr != 0)) { SET.fail_instr = !SET.fail_instr; save_settings(); }
  if (toggle(64, 732, 1408, "Ignored cautions escalate", SET.fail_escal != 0)) { SET.fail_escal = !SET.fail_escal; save_settings(); }
  text(64, 820, "Several: each random failure arms the next one. Instructor view: the item and its time on the status bar and overview.", 21, p.sub);
  text(64, 850, "Escalation: #1 / #2 ENG OIL PRESS at power, DC / AC GEN HOT, TRU HOT, HYD FLUID HOT left lit give the follow-on failure.", 21, p.sub);
}
void draw_failures() {
  const Pal &p = P();
  const int nlock = lock_count();
  { static double last = -9; if (now() - last > 1 && nlock) { g_fview = 1; g_fpage = 0; g_ed = -1; } last = now(); }
  // two rows of nine tiles: the 16 ATA groups + the overview (two slots wide)
  const float bw = (1456.f - 8 * 8) / 9, bh = 60;
  for (int c = 0; c <= kFailCatN; c++) {
    const int slot = c < kFailCatN ? c : kFailCatN;
    const float x = 40 + (slot % 9) * (bw + 8), y = 78 + (slot / 9) * (bh + 8);
    int act, arm;
    if (c < kFailCatN) {
      fail_counts(c, &act, &arm);
      char top[24]; std::snprintf(top, sizeof top, "ATA %s", kFailAta[c]);
      if (fail_tile(x, y, bw, bh, top, kFailCat[c], kFailCat[c], g_fview == 0 && c == g_fcat && g_ed < 0, act, arm)) {
        g_fview = 0; g_fcat = c; g_fpage = 0; g_ed = -1;
      }
    } else {
      fail_counts(-1, &act, &arm);
      if (fail_tile(x, y, bw * 2 + 8, bh, "Overview", "Active & armed", "view:active", g_fview == 1 && g_ed < 0, act + nlock, arm)) {
        g_fview = 1; g_fpage = 0; g_ed = -1;
      }
    }
  }
  if (g_ed >= 0 && g_ed < kFailN) draw_fail_editor();
  else if (g_fview == 1) draw_fail_overview();
  else if (g_fview == 2) draw_fail_options();
  else draw_fail_group();
  // status bar
  card(40, 886, 1456, 118);
  char b[128];
  const int act = fail_active(), arm = fail_armed();
  std::snprintf(b, sizeof b, "%d active", act);
  text(64, 934, b, 30, act ? p.bad : p.sub, L, true);
  const float ax = 64 + text_wb(b, 30) + 32;
  std::snprintf(b, sizeof b, "%d armed", arm);
  text(ax, 934, b, 30, arm ? p.warn : p.sub, L, true);
  if (nlock) { const float lx = ax + text_wb(b, 30) + 32; std::snprintf(b, sizeof b, "%d locked", nlock); text(lx, 934, b, 30, p.bad, L, true); }
  {   // the status line, shortened to stay clear of the Options button
    char r[160]; std::snprintf(r, sizeof r, "%s", rnd_text());
    for (int n = (int)std::strlen(r); n > 8 && text_w(r, 22) > 480; ) { r[--n] = 0; r[n - 1] = '.'; r[n - 2] = '.'; }
    text(64, 980, r, 22, fail_rnd_at() > 0 ? p.warn : p.sub);
  }
  if (button_t(560, 903, 216, 84, "Options", "view:options", g_fview == 2 && g_ed < 0 ? B_ON : B_NORMAL, true, 26)) { g_fview = 2; g_ed = -1; }
  if (button(796, 903, 316, 84, "Clear armed", B_NORMAL, arm > 0, 28)) { fail_disarm_all(); toast(T_OK, "All armed failures cleared"); }
  if (button(1136, 903, 340, 84, "Repair all", B_ACCENT, act > 0 || lock_count() > 0, 28)) fail_repair_all();
}

}  // namespace efb
}  // namespace dh8d
