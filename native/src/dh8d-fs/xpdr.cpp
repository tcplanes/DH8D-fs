#include "dh8d.h"
#include "keep.h"
#include "dh8d_radio.h"
#include "warn.h"
#include "cb.h"
#include <cmath>

namespace dh8d {

static AV a_xpdr{"TRANSPONDER CODE", "number", 1};
static AV a_xstate{"TRANSPONDER STATE", "number", 1};
static double k_xstate = -1;
static int lv_mode = -1, lv_sel = -1, lv_test = -1, lv_pub[4];
static double ident_t = 0, test_pulse = 0;
static double dead_t = 1e9;            // s without any aircraft power; a new load counts as unpowered
static int knob_last = -1, sel_last = -1;

static unsigned bco16(int code) { unsigned r = 0; for (int i = 0; i < 4; i++) { r |= (unsigned)(code % 10) << (4 * i); code /= 10; } return r; }
static int oct_pair_step(int code, bool first, int n) {
  int d[4] = {code / 1000 % 10, code / 100 % 10, code / 10 % 10, code % 10};
  int &hi = first ? d[0] : d[2], &lo = first ? d[1] : d[3];
  int v = ((hi * 8 + lo + n) % 64 + 64) % 64; hi = v / 8; lo = v % 8;
  return d[0] * 1000 + d[1] * 100 + d[2] * 10 + d[3];
}

void xpdr_tune(int outer, int inner) {
  if (outer) RV.xpdr_sby = oct_pair_step(RV.xpdr_sby, true, outer);
  if (inner) RV.xpdr_sby = oct_pair_step(RV.xpdr_sby, false, inner);
}
void xpdr_swap() {
  const int act = RV.xpdr;
  kev("XPNDR_SET", bco16(RV.xpdr_sby));
  RV.xpdr = RV.xpdr_sby; RV.xpdr_sby = act;
}
void xpdr_toggle_on() { RV.xpdr_on = !RV.xpdr_on; if (RV.xpdr_on && RV.tcas_mode == 0) RV.tcas_mode = 2; }
// one choice of three on the TCAS/ATC page: ATC1 -> SBY -> ATC2 -> ATC1
void xpdr_atc_step() {
  if (!RV.xpdr_on) { RV.atc_unit = 2; xpdr_toggle_on(); }
  else if (RV.atc_unit == 1) xpdr_toggle_on();
  else RV.atc_unit = 1;
}
// ALT1 -> OFF -> ALT2 -> ALT1
void xpdr_alt_step() { RV.alt_src = RV.alt_src == 1 ? 0 : RV.alt_src == 0 ? 2 : 1; }
void xpdr_ident() {
  if (!S.el.dc_any()) return;
  if (!RV.xpdr_on || ident_t > 0) { RV.flash_t[RS_ATC] = 5; return; }
  kev("XPNDR_IDENT_ON"); ident_t = 17;
}

static int combined() { return !RV.xpdr_on ? 0 : RV.alt_src == 0 ? 1 : RV.tcas_mode == 0 ? 2 : RV.tcas_mode == 1 ? 3 : 4; }

namespace efb { int panel_restored(); }   // efb_states.cpp: 2 = the flight was resumed with its saved panel

static void power_up_code(double t) {
  if (!S.el.dc_any()) { if (dead_t < 1e6) dead_t += t; return; }
  if (dead_t > 2) {
    if (!eqp(EQ_XPDR) || now() < 1) return;
    const int code = (int)a_xpdr.get();
    const bool keep = efb::panel_restored() != 0 || (!S.on_ground && (dead_t < 1e6 || (code != 0 && code != 1200)));   // a restored panel brings its own code
    if (!keep) { kev("XPNDR_SET", bco16(2000)); RV.xpdr_sby = 2000; dh8::log("dh8d: transponder powered up - code 2000 (was %04d)", code); }
    dead_t = 0;
  } else if (dead_t <= 2) dead_t = 0;
}

static void init() {
  lv_mode = lv("DH8D_XPDR_MODE"); lv_sel = lv("DH8D_XPDR_SEL"); lv_test = lv("DH8D_TCAS_TEST");
  const char *pub[4] = {"DH8D_TCAS_ABS", "DH8D_TCAS_VERT", "DH8D_XPDR_UNIT", "DH8D_XPDR_ALT_SRC"};
  for (int i = 0; i < 4; i++) lv_pub[i] = lv(pub[i]);
}

static void update() {
  const double t = dt();
  const bool dc = eqp(EQ_XPDR);
  power_up_code(t);
  RV.xpdr = (int)a_xpdr.get();
  // pedestal knobs (0 STBY 1 ON 2 ALT 3 TA 4 TA/RA, 1 / 2): a knob move sets the state, an ARCDU change moves the knob
  const int km = (int)std::lround(ctl(XPDR_MODE)), ks = (int)std::lround(ctl(XPDR_SEL));
  if (knob_last >= 0 && km != knob_last) {
    RV.xpdr_on = km >= 1;
    if (km >= 2) RV.tcas_mode = km >= 4 ? 2 : km == 3 ? 1 : 0;
    if (km >= 2 && RV.alt_src == 0) RV.alt_src = 1;   // ALT / TA / TA-RA: altitude reporting on
  }
  if (sel_last >= 0 && ks != sel_last) RV.atc_unit = ks + 1;
  int cm = combined();
  if (km == 1 && cm == 2) cm = 1;                     // ON and ALT are the same Mode S state here (no ALT-off mode)
  if (cm != km) lvs(lv_mode, cm);
  if (RV.atc_unit - 1 != ks) lvs(lv_sel, RV.atc_unit - 1);
  knob_last = cm; sel_last = RV.atc_unit - 1;
  RV.xpdr_mode = cm;

  { static int l_adct = -1, l_af = -1; if (l_adct < 0) { l_adct = lv("DH8D_ADC_TEST_ON"); l_af = lv("DH8D_XPDR_ALT_FAIL"); }
    const int a = RV.alt_src == 2 ? 1 : 0;
    RV.alt_rep_fail = dc && RV.xpdr_on && RV.alt_src != 0 && WS.raw[a ? W_ALT_FAIL_2 : W_ALT_FAIL_1] && (int)std::lround(lvg(l_adct)) != a + 1;
    lvs(l_af, RV.alt_rep_fail ? 1 : 0); }
  { static int l_x[2] = {-1, -1}; if (l_x[0] < 0) { l_x[0] = lv("DH8D_FAIL_XPDR1"); l_x[1] = lv("DH8D_FAIL_XPDR2"); }
    RV.atc_fail = dc && RV.xpdr_on && lvg(l_x[RV.atc_unit == 2]) > 0.5; }
  // MSFS: TRANSPONDER STATE 1 standby, 3 on, 4 alt
  const double st = !dc ? 0 : RV.xpdr_mode == 0 || RV.atc_fail ? 1 : (RV.xpdr_mode == 1 || RV.alt_rep_fail) ? 3 : 4;
  if (st != k_xstate) { a_xstate.set(st); k_xstate = st; }
  if (edge(XPDR_IDENT)) xpdr_ident();
  if (ident_t > 0) ident_t = std::fmax(0, ident_t - t);
  RV.ident = ident_t > 0;
  lamp(XPDR_IDENT, RV.ident && dc ? 1 : 0);
  RV.tcas_range = (int)std::lround(ctl(TCAS_RANGE));
  // REL / ABS: ABS lapses (arcdu.cpp)
  if (RV.tcas_abs) { RV.tcas_abs_t -= t; if (RV.tcas_abs_t <= 0) RV.tcas_abs = false; }
  if (test_pulse > 0) { test_pulse -= t; if (test_pulse <= 0) lvs(lv_test, 0); }
  // transponder test: OK goes after 5 s, FAIL stays until the next test or a power interruption
  if (!dc) { RV.atc_test_t = RV.atc_ok_t = 0; RV.atc_res[0] = RV.atc_res[1] = 0; }
  if (RV.atc_test_t > 0 && (RV.atc_test_t -= t) <= 0) {
    RV.atc_test_t = 0; RV.atc_ok_t = 5;
    for (int k = 0; k < 2; k++) RV.atc_res[k] = RV.xpdr_on && RV.atc_unit != k + 1 ? 0 : lvg(k ? lv("DH8D_FAIL_XPDR2") : lv("DH8D_FAIL_XPDR1")) > 0.5 ? 2 : 1;
  }
  if (RV.atc_ok_t > 0 && (RV.atc_ok_t -= t) <= 0) { RV.atc_ok_t = 0; for (int &r : RV.atc_res) if (r == 1) r = 0; }
  lvs(lv_pub[0], RV.tcas_abs); lvs(lv_pub[1], RV.tcas_vert); lvs(lv_pub[2], RV.atc_unit); lvs(lv_pub[3], RV.alt_src);
}

// TCAS TEST from the ARCDU (ground only; tcas.cpp runs the test on the 0 -> 1 edge)
void xpdr_tcas_test() {
  if (!S.on_ground) { RV.flash_t[RS_ATC] = 5; return; }
  lvs(lv_test, 1); test_pulse = 0.5;
  RV.atc_test_t = 4; RV.atc_ok_t = 0; RV.atc_res[0] = RV.atc_res[1] = 0;
}

// ---- state slots (keep.h)
DH8D_KEEP(xpdr) { KEEP(dead_t, knob_last, sel_last); }
// ---- end of state slots

}  // namespace dh8d

DH8D_SYSTEM(xpdr, ::dh8d::O_RADIO + 1, ::dh8d::init, ::dh8d::update)
