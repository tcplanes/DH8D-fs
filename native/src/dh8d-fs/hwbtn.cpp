#include <cmath>
#include <cstdio>
#include <cstring>
#include "afcs.h"
#include "controls.gen.h"
#include "hwbtn.h"
#include "dh8d.h"
#include "sys.h"
#include "../core/core_int.h"
namespace dh8d {
namespace hwb {
namespace {
enum How : int { PRESS = 0, PRESS_ON, PRESS_OFF, SHOW_LO, SHOW_HI, TURN_UP, TURN_DN, WHEEL_UP, WHEEL_DN, WHEEL_IAS_UP, WHEEL_IAS_DN };
struct Row { const char *ev; Ctl c; How how; };
const Row kRows[] = {
    {"ELEV_TRIM_DN", YOKE_TRIM1, SHOW_LO}, {"ELEV_TRIM_UP", YOKE_TRIM1, SHOW_HI},
    {"RUDDER_TRIM_LEFT", RUD_TRIM, SHOW_LO}, {"RUDDER_TRIM_RIGHT", RUD_TRIM, SHOW_HI},
    {"AILERON_TRIM_LEFT", AIL_TRIM, SHOW_LO}, {"AILERON_TRIM_RIGHT", AIL_TRIM, SHOW_HI},
    {"AP_MASTER", FG_AP, PRESS}, {"AUTOPILOT_ON", FG_AP, PRESS_ON}, {"AUTOPILOT_OFF", AP_DISC1, PRESS},
    {"AUTOPILOT_DISENGAGE_TOGGLE", AP_DISC1, PRESS}, {"AUTOPILOT_DISENGAGE_SET", AP_DISC1, PRESS},
    {"YAW_DAMPER_TOGGLE", FG_YD, PRESS}, {"YAW_DAMPER_ON", FG_YD, PRESS_ON}, {"YAW_DAMPER_OFF", FG_YD, PRESS_OFF},
    {"AUTO_THROTTLE_TO_GA", TOGA1, PRESS},
    {"SYNC_FLIGHT_DIRECTOR_PITCH", TCS1, PRESS},
    {"AP_HDG_HOLD", FG_HDG, PRESS}, {"AP_HDG_HOLD_ON", FG_HDG, PRESS_ON}, {"AP_HDG_HOLD_OFF", FG_HDG, PRESS_OFF},
    {"AP_PANEL_HEADING_HOLD", FG_HDG, PRESS}, {"AP_PANEL_HEADING_ON", FG_HDG, PRESS_ON}, {"AP_PANEL_HEADING_OFF", FG_HDG, PRESS_OFF},
    {"AP_NAV1_HOLD", FG_NAV, PRESS}, {"AP_NAV1_HOLD_ON", FG_NAV, PRESS_ON}, {"AP_NAV1_HOLD_OFF", FG_NAV, PRESS_OFF},
    {"AP_LOC_HOLD", FG_NAV, PRESS}, {"AP_LOC_HOLD_ON", FG_NAV, PRESS_ON}, {"AP_LOC_HOLD_OFF", FG_NAV, PRESS_OFF},
    {"AP_APR_HOLD", FG_APPR, PRESS}, {"AP_APR_HOLD_ON", FG_APPR, PRESS_ON}, {"AP_APR_HOLD_OFF", FG_APPR, PRESS_OFF},
    {"AP_BC_HOLD", FG_BC, PRESS}, {"AP_BC_HOLD_ON", FG_BC, PRESS_ON}, {"AP_BC_HOLD_OFF", FG_BC, PRESS_OFF},
    {"AP_ALT_HOLD", FG_ALT, PRESS}, {"AP_ALT_HOLD_ON", FG_ALT, PRESS_ON}, {"AP_ALT_HOLD_OFF", FG_ALT, PRESS_OFF},
    {"AP_PANEL_ALTITUDE_HOLD", FG_ALT, PRESS}, {"AP_PANEL_ALTITUDE_ON", FG_ALT, PRESS_ON}, {"AP_PANEL_ALTITUDE_OFF", FG_ALT, PRESS_OFF},
    {"AP_VS_HOLD", FG_VS, PRESS}, {"AP_VS_ON", FG_VS, PRESS_ON}, {"AP_VS_OFF", FG_VS, PRESS_OFF},
    {"AP_PANEL_VS_HOLD", FG_VS, PRESS}, {"AP_PANEL_VS_ON", FG_VS, PRESS_ON}, {"AP_PANEL_VS_OFF", FG_VS, PRESS_OFF},
    {"FLIGHT_LEVEL_CHANGE", FG_IAS, PRESS}, {"FLIGHT_LEVEL_CHANGE_ON", FG_IAS, PRESS_ON}, {"FLIGHT_LEVEL_CHANGE_OFF", FG_IAS, PRESS_OFF},
    {"AP_AIRSPEED_HOLD", FG_IAS, PRESS}, {"AP_AIRSPEED_ON", FG_IAS, PRESS_ON}, {"AP_AIRSPEED_OFF", FG_IAS, PRESS_OFF},
    {"AP_PANEL_SPEED_HOLD", FG_IAS, PRESS}, {"AP_PANEL_SPEED_ON", FG_IAS, PRESS_ON}, {"AP_PANEL_SPEED_OFF", FG_IAS, PRESS_OFF},
    {"AP_VS_VAR_INC", PITCH_WHEEL, WHEEL_UP}, {"AP_VS_VAR_DEC", PITCH_WHEEL, WHEEL_DN},
    {"AP_PITCH_REF_INC_UP", PITCH_WHEEL, WHEEL_UP}, {"AP_PITCH_REF_INC_DN", PITCH_WHEEL, WHEEL_DN},
    {"AP_SPD_VAR_INC", PITCH_WHEEL, WHEEL_IAS_UP}, {"AP_SPD_VAR_DEC", PITCH_WHEEL, WHEEL_IAS_DN},
    {"HEADING_BUG_INC", HDG, TURN_UP}, {"HEADING_BUG_DEC", HDG, TURN_DN},
    {"AP_ALT_VAR_INC", ALT_SEL, TURN_UP}, {"AP_ALT_VAR_DEC", ALT_SEL, TURN_DN},
    {"VOR1_OBI_INC", CRS1, TURN_UP}, {"VOR1_OBI_DEC", CRS1, TURN_DN}, {"VOR2_OBI_INC", CRS2, TURN_UP}, {"VOR2_OBI_DEC", CRS2, TURN_DN},
};
const double HOLD = 0.2;        // a hardware press holds the button this long; repeats of a held hardware button extend it
struct Held { Ctl c; double until; };
Held held[8]; int held_n = 0;
double t_own_off = -10, t_ev_master = -10, t_state_master = -10;

void run(const char *fmt, const char *id) { char c[160]; std::snprintf(c, sizeof c, fmt, id, id); dh8::plat::calc(c); }
void stroke(Ctl c, bool down) {
  run(down ? "(E:ABSOLUTE TIME, seconds) (>L:DH8D_P_%s, number)" : "(L:DH8D_P_%s, number) abs -1 * (>L:DH8D_P_%s, number)", kCtl[c].id);
}
bool active(Ctl c) {   // the mode of a mode button is active or armed (events with a fixed ON / OFF sense)
  const Fma &f = FMA;
  switch (c) {
    case FG_AP: return f.ap;
    case FG_YD: return f.yd;
    case FG_HDG: return f.lat == L_HDG_SEL;
    case FG_NAV: return f.lat == L_VOR || f.lat == L_VOR_OS || f.lat == L_LNAV || f.lat == L_LOC || f.lat_arm == L_VOR || f.lat_arm == L_LNAV || f.lat_arm == L_LOC;
    case FG_APPR: return f.vert == V_GS || (f.vert_arm & VA_GS) || f.lat == L_VOR_APP || f.lat == L_VOR_APP_OS || f.lat_arm == L_VOR_APP;
    case FG_BC: return f.lat == L_BC || f.lat_arm == L_BC;
    case FG_ALT: return f.vert == V_ALT;
    case FG_VS: return f.vert == V_VS;
    case FG_IAS: return f.vert == V_IAS;
    default: return false;
  }
}
void press(Ctl c, const char *ev) {
  for (int i = 0; i < held_n; i++) if (held[i].c == c) { held[i].until = now() + HOLD; return; }   // still down: a repeat of the same press
  if (held_n >= (int)(sizeof held / sizeof held[0])) return;
  const int v = lv(kCtl[c].lvar);
  lvs(v, kCtl[c].kind == CK_PB ? (lvg(v) > 0.5 ? 0 : 1) : 1);   // latching: a click toggles; momentary: down until update() lets go
  stroke(c, true);
  held[held_n++] = {c, now() + HOLD};
  dh8::log("dh8d: %s from hardware -> %s pressed", ev, kCtl[c].id);
}
void show(Ctl c, int pos) {   // MSFS moves the trim itself: only the switch in the cockpit follows
  static int v_sw = lv("DH8D_FAIL_ELEV_TRIM_SW"), v_ar = lv("DH8D_FAIL_AIL_TRIM_RUNAWAY"), v_rr = lv("DH8D_FAIL_RUD_TRIM_RUNAWAY");
  // the module's own events (failed switch / runaway) and the clicked cockpit switches raise the same event: no second switch moves
  if (lvg(c == YOKE_TRIM1 ? v_sw : c == AIL_TRIM ? v_ar : v_rr) > 0.5) return;
  static double t_mouse[2] = {-10, -10};
  const int k = c == YOKE_TRIM1 ? 0 : 1;
  const bool mouse = k == 0 ? std::lround(lvg(lv("DH8D_YOKE_TRIM1"))) != 1 || std::lround(lvg(lv("DH8D_YOKE_TRIM2"))) != 1
                            : std::lround(lvg(lv(kCtl[c].lvar))) != 1;
  if (mouse) t_mouse[k] = now();
  if (now() - t_mouse[k] < 0.3) return;
  char s[200];
  if (k == 0)   // a wheel notch on the copilot's switch (its own display time is fresh) is not hardware either
    std::snprintf(s, sizeof s, "(E:ABSOLUTE TIME, seconds) (L:DH8D_P_YOKE_TRIM2, number) - 0.3 > if{ %d (>L:DH8D_V_%s, number) (E:ABSOLUTE TIME, seconds) (>L:DH8D_P_%s, number) }", pos, kCtl[c].id, kCtl[c].id);
  else std::snprintf(s, sizeof s, "%d (>L:DH8D_V_%s, number) (E:ABSOLUTE TIME, seconds) (>L:DH8D_P_%s, number)", pos, kCtl[c].id, kCtl[c].id);
  dh8::plat::calc(s);
}
void turn(Ctl c, int n, bool work) {
  const int v = lv(kCtl[c].aux);
  if (work) lvs(v, lvg(v) + n); else enc_turned(v, n);
}
void key(const char *ev, double d) {
  for (const Row &r : kRows) {
    if (std::strcmp(ev, r.ev)) continue;
    if (r.c == YOKE_TRIM1) SX.trim_key_t = now();
    if (r.c == AP_DISC1) {
      if (!std::strcmp(ev, "AUTOPILOT_OFF") && now() - t_own_off < 1.0) return;
      if (!std::strcmp(ev, "AUTOPILOT_DISENGAGE_SET") && d == 0) return;
    }
    if (r.c == FG_AP) {
      if (now() - t_state_master < 0.5) return;   // already taken from the MSFS state
      t_ev_master = now();
    }
    switch (r.how) {
      case PRESS: press(r.c, ev); break;
      case PRESS_ON: if (!active(r.c)) press(r.c, ev); break;
      case PRESS_OFF: if (active(r.c)) press(r.c, ev); break;
      case SHOW_LO: show(r.c, 0); break;
      case SHOW_HI: show(r.c, 2); break;
      case TURN_UP: turn(r.c, 1, false); break;
      case TURN_DN: turn(r.c, -1, false); break;
      case WHEEL_UP: turn(r.c, -1, true); break;   // wheel back = nose up
      case WHEEL_DN: turn(r.c, 1, true); break;
      case WHEEL_IAS_UP: if (FMA.vert == V_IAS) turn(r.c, 1, true); break;
      case WHEEL_IAS_DN: if (FMA.vert == V_IAS) turn(r.c, -1, true); break;
    }
    return;
  }
}
}  // namespace

void own_off() { t_own_off = now(); }
bool master_edge() {
  if (now() - t_ev_master < 1.0) return false;
  t_state_master = now();
  return true;
}
static void update() {
  for (int i = 0; i < held_n;) {
    if (now() < held[i].until) { i++; continue; }
    const Ctl c = held[i].c;
    if (kCtl[c].kind != CK_PB) lvs(lv(kCtl[c].lvar), 0);
    stroke(c, false);
    held[i] = held[--held_n];
  }
}
static void init() {
#ifdef _MSFS_WASM
  static const dh8::plat::BtnHook h = {key};
  dh8::plat::btn_hook(&h);
#endif
}
}  // namespace hwb
}  // namespace dh8d

DH8D_SYSTEM(hwbtn, ::dh8d::O_INPUT + 8, ::dh8d::hwb::init, ::dh8d::hwb::update)
