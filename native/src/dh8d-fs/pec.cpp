// PEC / propeller control: Np governing 850 / 900 / 1020 from the condition lever, feather at START & FEATHER, reduced Np landing, autofeather (SELECT ->
// ARM at torque > 50 % on both -> feather + idle on the failed side), uptrim of the other engine, alternate feather, PEC faults, overspeed governor
// (~1070 rpm), underspeed protection (AUPC), ground tests. Owner of the MSFS propeller lever (PROP_PITCHn_SET).
//
// MSFS mapping: prop lever 0 = feather, 0.01..1 = governor 850..1070 rpm (min_gov_rpm 13600 / reduction 16 = 850,
// rated_N2_rpm 17120 / 16 = 1070 = the overspeed governor setting). Normal governing never goes past 1020; the top of the
// lever range is only used by the overspeed governor after a PEC / PCU fault. A slow integrator trims the lever so the
// governed Np lands on the exact target.
#include "cb.h"
#include "keep.h"
#include "sys.h"
#include "dh8d.h"
#include "pwr.h"
#include "../core/core_int.h"
#include "eng_model.h"
namespace dh8d { double tq_ref_rate[2] = {0, 0}; }   // %/s the torque asked for is rising now (engines.cpp)
namespace dh8d { double np_ramp[2] = {0, 0}; }   // governor target on its way down from 1020 to 850 rpm (also read by fadec.cpp)
namespace dh8d { void lamp2(Ctl c, double v); }   // sys.h: lower legend of a two-legend switchlight

namespace dh8d {
// remembered between frames and stored with a state (end of the file)
static int np_lat_cl[2] = {4, 4};

static int lv_alt[2] = {-1, -1}, lv_rdcnp = -1, lv_pub[5], lv_fail[2] = {-1, -1}, lv_caut[2] = {-1, -1};
static int lv_ovs[2] = {-1, -1}, lv_uft[2] = {-1, -1}, lv_x[5];
// overspeed governor ground test, underspeed-protection latch, autofeather delay
static int lv_osg_sw = -1, lv_osg = -1, lv_aupc[2] = {-1, -1}, lv_af_low = -1;
static double osg_t = 0, osg_ok_t = 0, osg_msg_t = 0, cl_prev_p[2] = {-1, -1};
static bool osg_prev = false;
// L:DH8D_FAIL_OSG1/2 = that propeller's overspeed governor fails the ground test
static int lv_f_osg[2] = {-1, -1}, lv_edm = -1;
static bool osg_pec[2] = {false, false};   // PEC caution after a failed test, until that engine is shut down
// L:DH8D_ED_MSG OSG bits: bit 28 = test in progress, bits 29-30 = result (1 = passed, 2 = abort, 3 = failed); bit 31 stays free
static const unsigned ED_OSG_TEST = 1u << 28, ED_OSG_RES = 3u << 29;
static bool np_up[2];
static const double AF_PL_ARM = 0.56;      // power lever angle of about 60 deg (FLT IDLE 35 deg = 0.20, detent 80 deg = 0.84)
static double trim[2], k_prop[2] = {-1, -1}, prev_alt[2], prev_rdc, rdc_arm_t = -1, alt_run_t[2], af_test_t;
static bool alt_drift[2], prev_af_sel;
static const double NP_GOV_LO = 850, NP_GOV_HI = 1070, NP_OSG = 1070;
static const double NP_LOW = 816, PUMP_T = 30.0;   // 80 % Np (uptrim, underspeed protection); run time of the auxiliary feather pump (s)
static double pump_t[2] = {0, 0}, up_low[2] = {0, 0}, us_t[2] = {0, 0}; static bool us_gov[2] = {false, false}; static double us_pl[2] = {0, 0}, us_hold[2] = {0, 0};
static bool up_arm = false;

static void init() {
  lv_fail[0] = lv("DH8D_FAIL_PEC1"); lv_fail[1] = lv("DH8D_FAIL_PEC2");
  lv_caut[0] = lv("DH8D_CAUT_PEC1"); lv_caut[1] = lv("DH8D_CAUT_PEC2");
  lv_alt[0] = lv("DH8D_ALT_FTHR1"); lv_alt[1] = lv("DH8D_ALT_FTHR2"); lv_rdcnp = lv("DH8D_RDC_NP_LDG");
  const char *pub[5] = {"DH8D_ENG_NP_BUG1", "DH8D_ENG_NP_BUG2", "DH8D_ENG_AF_ARM", "DH8D_ENG_AF_TRIG", "DH8D_ENG_RDC_NP"};
  for (int i = 0; i < 5; i++) lv_pub[i] = lv(pub[i]);
  lv_ovs[0] = lv("DH8D_FAIL_PROP_OVSPD1"); lv_ovs[1] = lv("DH8D_FAIL_PROP_OVSPD2");
  lv_uft[0] = lv("DH8D_FAIL_PROP_FTHR1"); lv_uft[1] = lv("DH8D_FAIL_PROP_FTHR2");
  const char *x[5] = {"DH8D_ENG_AF_TEST", "DH8D_ENG_ALT_FTHR1", "DH8D_ENG_ALT_FTHR2", "DH8D_ENG_PROP_OSG1", "DH8D_ENG_PROP_OSG2"};
  for (int i = 0; i < 5; i++) lv_x[i] = lv(x[i]);
  lv_osg_sw = lv("DH8D_PROP_OSG_TEST"); lv_osg = lv("DH8D_ENG_OSG_TEST"); lv_af_low = lv("DH8D_ENG_AF_DELAY");
  lv_aupc[0] = lv("DH8D_ENG_AUPC1"); lv_aupc[1] = lv("DH8D_ENG_AUPC2");
  lv_f_osg[0] = lv("DH8D_FAIL_OSG1"); lv_f_osg[1] = lv("DH8D_FAIL_OSG2"); lv_edm = lv("DH8D_ED_MSG");
}

// condition lever (0 FUEL OFF, 1 START&FEATHER, 2 MIN/850, 3 900, 4 MAX/1020) -> Np target (0 = feather)
static double np_of_cl(double cl) {
  if (cl < 1.5) return 0;
  if (cl <= 2.0) return 850;
  if (cl <= 3.0) return 850 + (cl - 2.0) * 50;
  return 900 + clamp(cl - 3.0, 0, 1) * 120;
}

static const double RDC_DELAY = 1.0, RDC_WINDOW = 8.0;   // s (reduced Np landing)
static const double RDC_PL_SEL = 0.52, RDC_PL_OFF = 0.627;   // power levers: half way from FLT IDLE to the detent, and 65 deg
static void update() {
  const double t = dt();
  Eng &en = S.en;
  const bool dc = S.el.dc_any();
  // ---------------------------------------------------------------- reduced Np landing (RDC NP LDG)
  {
    const double v = lvg(lv_rdcnp);
    const bool press = v >= 0.5 && prev_rdc < 0.5; prev_rdc = v;
    const bool pl_sel = PW.pl[0] < RDC_PL_SEL && PW.pl[1] < RDC_PL_SEL, pl_low = PW.pl[0] < RDC_PL_OFF && PW.pl[1] < RDC_PL_OFF;
    const bool cl_min = en.cl[0] > 1.5 && en.cl[0] < 2.5 && en.cl[1] > 1.5 && en.cl[1] < 2.5, key = press && dc && !cb_off(CB_ECIU_A, CB_ECIU_B);
    // REDUCED NP LANDING comes on about 1 s after the press; from then on there are 8 s to bring both condition levers to MAX / 1020. Then the mode is active
    // (850 rpm held); otherwise the message goes off again and nothing has happened.
    if (key && (PW.rdc_np_ldg || PW.rdc_np_armed)) PW.rdc_np_ldg = PW.rdc_np_armed = false;
    else if (key && pl_sel && cl_min && !S.on_ground) { rdc_arm_t = RDC_WINDOW + RDC_DELAY; PW.rdc_np_armed = true; }
    if (PW.rdc_np_armed) {
      rdc_arm_t -= t;
      if (rdc_arm_t <= 0 || !pl_low || !dc || S.on_ground) PW.rdc_np_armed = false;
      else if (rdc_arm_t <= RDC_WINDOW && en.cl[0] > 3.5 && en.cl[1] > 3.5) { PW.rdc_np_ldg = true; PW.rdc_np_armed = false; }
    }
    // either power lever at 65 deg or more: 1020 at once. The touchdown does not end the mode, both power levers below FLT IDLE on the ground do, and so do
    // both condition levers back at 850 or below (one alone, or both at 900, keeps it).
    if (PW.rdc_np_ldg && en.cl[0] < 2.5 && en.cl[1] < 2.5) PW.rdc_np_ldg = false;
    if (PW.rdc_np_ldg && (!pl_low || (S.on_ground && PW.zone[0] < Z_FLIGHT && PW.zone[1] < Z_FLIGHT) || !dc)) PW.rdc_np_ldg = false;
    PW.rdc_np_msg = PW.rdc_np_ldg || (PW.rdc_np_armed && rdc_arm_t <= RDC_WINDOW);
  }
  // ---------------------------------------------------------------- autofeather
  // SELECT drops out once a condition lever has been away from MAX / 1020 for 0.7 s. Kept: on the ground with both levers at FUEL OFF / START & FEATHER
  // (the daily test is run there), and after a trigger until the failed engine's lever is at FUEL OFF / START & FEATHER.
  {
    static double away_t = 0;
    // the lever of an engine that was autofeathered does not count: FUEL OFF on it must not take the uptrim off the good one
    const bool max1 = en.cl[0] > 3.6 || PW.af_trig[0], max2 = en.cl[1] > 3.6 || PW.af_trig[1], gnd_test = S.on_ground && en.cl[0] < 1.5 && en.cl[1] < 1.5;
    const bool hold = (PW.af_trig[0] && en.cl[0] >= 1.5) || (PW.af_trig[1] && en.cl[1] >= 1.5);
    const bool away = on(AUTOFEATHER) && dc && !(max1 && max2) && !gnd_test && !hold;
    away_t = away ? away_t + t : 0;
    if (away_t > 0.7) {
      ctl_set(AUTOFEATHER, 0); away_t = 0;
      dh8::log("dh8d: autofeather deselected - condition levers not at MAX 1020 (%.1f / %.1f)", en.cl[0], en.cl[1]);
    }
  }
  // the engine control interface unit (two channels) carries the propeller control panel selections (estimate)
  const bool eciu = !cb_off(CB_ECIU_A, CB_ECIU_B);
  const bool sel_now = on(AUTOFEATHER) && dc && eciu;
  PW.af_select = sel_now && !(PW.pec_fault[0] && PW.pec_fault[1]);
  // ground test: condition levers at FUEL OFF or START & FEATHER, power levers at DISC, AUTOFEATHER selected: twice uptrim with NTOP -> MTOP, A/F ARM,
  // back to NTOP; then PASSED. Moving a lever or losing DC aborts it, a PEC fault fails it. Cycle timing: estimate.
  {
    const bool cond = S.on_ground && en.cl[0] < 1.5 && en.cl[1] < 1.5 && std::fabs(PW.pl[0]) < 0.05 && std::fabs(PW.pl[1]) < 0.05;
    if (sel_now && !prev_af_sel && cond) { PW.af_test = (PW.pec_fault[0] || PW.pec_fault[1]) ? 4 : 1; af_test_t = 0; }
    if (!sel_now) PW.af_test = 0;
    if (PW.af_test == 1) {
      af_test_t += t;
      if (!cond || !dc) PW.af_test = 3;
      else if (af_test_t >= 6.5) PW.af_test = 2;
    }
    if (PW.af_test >= 2 && (!S.on_ground || PW.pl[0] > 0.3 || PW.pl[1] > 0.3)) PW.af_test = 0;   // message clears on the roll
    prev_af_sel = sel_now;
  }
  double af_cyc = -1;   // time into the current test cycle (-1 = between cycles)
  if (PW.af_test == 1)
    for (int k = 0; k < 2; k++) { const double c = af_test_t - (0.5 + 3.0 * k); if (c >= 0 && c < 2.0) af_cyc = c; }
  PW.af_test_up = af_cyc >= 0;
  if (PW.af_test == 1) {
    PW.af_arm = af_cyc >= 0.8 && af_cyc < 1.5;
    PW.af_trig[0] = PW.af_trig[1] = false; PW.af_low_t[0] = PW.af_low_t[1] = 0;
  } else if (!PW.af_select) { PW.af_arm = false; PW.af_trig[0] = PW.af_trig[1] = false; PW.af_low_t[0] = PW.af_low_t[1] = 0; }
  else {
    if (PW.af_test == 3 || PW.af_test == 4) PW.af_arm = false;
    const bool trig_any = PW.af_trig[0] || PW.af_trig[1];
    // ARM: both torques above 50 % with both power levers forward of about 60 deg, no PEC fault. The 3 s delay is published (L:DH8D_ENG_AF_DELAY); closing the
    // levers inside it cancels the trigger.
    const bool pl_hi = PW.pl[0] >= AF_PL_ARM && PW.pl[1] >= AF_PL_ARM;
    if (!PW.af_arm && !trig_any && pl_hi && en.trq[0] > 50 && en.trq[1] > 50 && !PW.pec_fault[0] && !PW.pec_fault[1]) PW.af_arm = true;
    for (int i = 0; i < 2; i++) np_up[i] = PW.af_arm && (np_up[i] || en.np[i] > NP_LOW);
    if (PW.af_arm && en.trq[0] < 25 && en.trq[1] < 25) {
      PW.af_arm = false; PW.af_low_t[0] = PW.af_low_t[1] = 0;
      dh8::log("dh8d: both torques low (%.0f / %.0f %%): autofeather disarmed", en.trq[0], en.trq[1]);
    }
    if (PW.af_arm && !trig_any) {
      for (int i = 0; i < 2; i++) {
        const bool low = (en.trq[i] < 25 || (np_up[i] && en.np[i] < NP_LOW)) && PW.pl[i] >= AF_PL_ARM && !PW.pec_fault[i] && PW.af_low_t[1 - i] <= 0;
        if (low) {
          if (PW.af_low_t[i] <= 0) dh8::log("dh8d: engine %d torque or propeller speed low (%.0f %%, %.0f rpm): autofeather in 3 s", i + 1, en.trq[i], en.np[i]);
          PW.af_low_t[i] += t;
        } else PW.af_low_t[i] = 0;   // recovered or levers closed
        if (PW.af_low_t[i] >= 3.0) {
          PW.af_trig[i] = true; PW.af_arm = false; PW.af_low_t[i] = 0; pump_t[i] = PUMP_T;   // feather + FADEC idle, one autofeather per arming
          if (PW.rating[1 - i] == R_NTOP || PW.rating[1 - i] == R_RTOP) PW.uptrim[1 - i] = true;
          dh8::log("dh8d: autofeather engine %d (TRQ %.0f %%)", i + 1, en.trq[i]);
          break;
        }
      }
      // one power lever back at FLT IDLE: disarmed
      if (PW.af_arm && (PW.pl[0] < PL_FI + 0.01 || PW.pl[1] < PL_FI + 0.01)) { PW.af_arm = false; PW.af_low_t[0] = PW.af_low_t[1] = 0; }
    }
  }
  // ---------------------------------------------------------------- uptrim
  // Works with and without autofeather: both power levers forward of 60 deg and both torques above 50 % arm it; the torque of one engine below 25 % or its Np
  // below 80 % then gives the other one MTOP instead of NTOP, its lever in the RATING detent and MTOP not selected. Only both power levers below the detent
  // take it off again.
  {
    const bool hi = PW.pl[0] >= AF_PL_ARM && PW.pl[1] >= AF_PL_ARM;
    if (!hi || PW.af_test == 1) up_arm = false;
    else if (en.trq[0] > 50 && en.trq[1] > 50 && en.np[0] > NP_LOW && en.np[1] > NP_LOW) up_arm = true;
    for (int i = 0; i < 2; i++) {
      const int j = 1 - i;
      up_low[i] = up_arm && (en.trq[i] < 25 || en.np[i] < NP_LOW) ? up_low[i] + t : 0;   // both torque sensor signals
      if (up_low[i] > 0.2 && en.trq[j] >= 25 && !PW.uptrim[0] && !PW.uptrim[1] && !PW.mtop && PW.zone[j] >= Z_RATING && (PW.rating[j] == R_NTOP || PW.rating[j] == R_RTOP)) {
        PW.uptrim[j] = true;
        dh8::log("dh8d: uptrim engine %d (engine %d: TRQ %.0f %%, Np %.0f)", j + 1, i + 1, en.trq[i], en.np[i]);
      }
    }
    if ((PW.zone[0] < Z_RATING && PW.zone[1] < Z_RATING) || PW.af_test == 1) PW.uptrim[0] = PW.uptrim[1] = false;
  }
  // ---------------------------------------------------------------- overspeed governor ground test
  // PROP O'SPEED GOVERNOR TEST switch held on the ground, power levers at FLT IDLE, condition levers at MAX: test in progress; the levers are then advanced
  // slowly until the governor holds the propellers (passed). Releasing early, leaving the conditions or more than 60 s: abort; a PEC fault fails it. Abort
  // and failure also raise the POWERPLANT advisory (fadec.cpp).
  {
    const bool sw = lvg(lv_osg_sw) >= 0.5 && dc && !cb_off(CB_OSG_TEST);
    const bool levers = en.cl[0] > 3.5 && en.cl[1] > 3.5 && PW.pl[0] > PL_FI - 0.03 && PW.pl[1] > PL_FI - 0.03 && PW.pl[0] < 0.6 && PW.pl[1] < 0.6;
    const bool at_fi = PW.pl[0] < PL_FI + 0.03 && PW.pl[1] < PL_FI + 0.03;
    if (sw && !osg_prev && S.on_ground && levers && at_fi && (en.running[0] || en.running[1])) {
      PW.osg_test = (PW.pec_fault[0] || PW.pec_fault[1]) ? 4 : 1; osg_t = 0; osg_ok_t = 0;
    }
    if (PW.osg_test == 1) {
      osg_t += t;
      bool held = true;                       // every running propeller up on the governor with the lever advanced
      for (int i = 0; i < 2; i++) if (en.running[i] && !(PW.pl[i] > PL_FI + 0.06 && en.np[i] > 700)) held = false;
      osg_ok_t = held ? osg_ok_t + t : 0;
      // a governor that does not hold its propeller when the lever is advanced fails the test (POWERPLANT and the PEC caution of that side)
      bool osg_bad = false;
      for (int i = 0; i < 2; i++)
        if (en.running[i] && lvg(lv_f_osg[i]) > 0.5 && PW.pl[i] > PL_FI + 0.06 && en.np[i] > 700 && osg_ok_t >= 1.0) { osg_bad = true; osg_pec[i] = true; }
      if (osg_bad) dh8::log("dh8d: OSG ground test FAIL (governor %s%s)", osg_pec[0] ? "1 " : "", osg_pec[1] ? "2" : "");
      if (PW.pec_fault[0] || PW.pec_fault[1] || osg_bad) PW.osg_test = 4;
      else if (!sw || !S.on_ground || !levers || osg_t > 60) PW.osg_test = 3;
      else if (osg_ok_t >= 2.0) PW.osg_test = 2;
    }
    // the result stays while the switch is held and 5 s after its release
    static int osg_last = 0;
    if (PW.osg_test >= 2) {
      osg_msg_t = sw || osg_last < 2 ? 5 : osg_msg_t - t;
      if (osg_msg_t <= 0 || !S.on_ground) PW.osg_test = 0;
    }
    osg_last = PW.osg_test;
    osg_prev = sw;
    lvs(lv_osg, PW.osg_test);
    for (int i = 0; i < 2; i++) if (!en.running[i] || lvg(lv_f_osg[i]) < 0.5) osg_pec[i] = false;
    // ED advisory "OSG TEST IN PROG" while the test runs (bit 28 of L:DH8D_ED_MSG; the other bits belong to their writers)
    {
      const double cur = lvg(lv_edm);
      const unsigned e = cur == cur && cur > 0 ? (unsigned)cur : 0u;
      const unsigned res = !dc ? 0u : PW.osg_test == 2 ? 1u : PW.osg_test == 3 ? 2u : PW.osg_test == 4 ? 3u : 0u;
      const unsigned want = (e & ~(ED_OSG_TEST | ED_OSG_RES)) | (PW.osg_test == 1 && dc ? ED_OSG_TEST : 0u) | (res << 29);
      if (want != e) lvs(lv_edm, (double)want);
    }
  }
  // ---------------------------------------------------------------- per propeller
  for (int i = 0; i < 2; i++) {
    // cautionary PEC fault (L:DH8D_FAIL_PEC1/2 = 1) or propeller overspeed (L:DH8D_FAIL_PROP_OVSPD1/2: 1 = the condition lever still feathers, 2 = only ALT
    // FTHR does): the overspeed governor holds ~1070 rpm, no autofeather / RDC NP LDG, no beta, PEC caution. Critical fault (= 2, both supplies out, no DC): the
    // servo valve goes to coarse and the propeller feathers.
    const int ovs = (int)std::lround(lvg(lv_ovs[i]));
    const double f_pec = lvg(lv_fail[i]);
    const bool pec_off = f_pec > 0.5, pec_dead = !dc || f_pec > 1.5 || cb_off(i ? CB_PEC2_A : CB_PEC1_A, i ? CB_PEC2_B : CB_PEC1_B);
    // underspeed protection (AUPC): armed with the power lever at or above FLT IDLE, the condition lever above START & FEATHER, no autofeather and no alternate
    // feather, and once the propeller has been up to speed since then (not while it comes out of the feather); Np below 816 rpm with more than 50 % torque for 1 s (not counted for 6 s after the lever has come back: the MSFS governor lets Np sag while the torque falls) drives the blades fine and the overspeed governor takes over, latched with the PEC caution
    // as long as the arming conditions last
    {
      const double cl = en.cl[i];
      const bool arm = PW.zone[i] >= Z_FLIGHT && cl >= 1.5 && !PW.af_trig[i] && !PW.alt_fthr[i] && en.running[i] && !pec_dead;
      us_gov[i] = arm && (us_gov[i] || en.np[i] > NP_LOW + 5);
      if (PW.pl[i] < us_pl[i] - 0.02) { us_hold[i] = 6; us_pl[i] = PW.pl[i]; } else { us_hold[i] = std::fmax(0, us_hold[i] - t); us_pl[i] = std::fmax(us_pl[i], PW.pl[i]); }
      us_t[i] = us_gov[i] && us_hold[i] <= 0 && en.np[i] < NP_LOW && en.trq[i] > 50 ? us_t[i] + t : 0;
      if (us_t[i] > 1.0 && !PW.aupc[i]) { PW.aupc[i] = true; dh8::log("dh8d: prop %d underspeed (Np %.0f, TRQ %.0f %%): overspeed governor control latched", i + 1, en.np[i], en.trq[i]); }
      if (!arm || repaired() || SX.lock_clr[i]) PW.aupc[i] = false;   // also by "Repair all" and "Clear" on the tablet
      SX.lock_clr[i] = false;
      lvs(lv_aupc[i], PW.aupc[i] ? 1 : 0);
    }
    PW.pec_fault[i] = pec_off || ovs > 0 || pec_dead || PW.aupc[i];
    PW.prop_ovspd[i] = PW.pec_fault[i] && !pec_dead;
    PW.c_pec[i] = dc && (PW.pec_fault[i] || osg_pec[i]);
    lvs(lv_caut[i], PW.c_pec[i]);
    // alternate feather (guarded, latching): with the condition lever at START & FEATHER or FUEL OFF the auxiliary pump runs for 30 s from the SEC bus of the
    // other side and feathers the propeller whatever the PCU does
    const double av = lvg(lv_alt[i]);
    const bool pump_sup = (i ? S.el.v_l_sec : S.el.v_r_sec) > 18 && !cb_off(i ? CB_FTHR_PMP2 : CB_FTHR_PMP1), alt_ok = pump_sup && en.cl[i] < 1.5 && !cb_off(i ? CB_ALT_FTHR2 : CB_ALT_FTHR1);
    if (av >= 0.5 && !PW.alt_fthr[i] && alt_ok && pump_t[i] <= 0) { PW.alt_fthr[i] = true; pump_t[i] = PUMP_T; alt_drift[i] = false; alt_run_t[i] = 0; }
    if (PW.alt_fthr[i] && en.cl[i] >= 1.5) { PW.alt_fthr[i] = false; pump_t[i] = 0; }
    pump_t[i] = pump_sup ? std::fmax(0.0, pump_t[i] - t) : 0;
    if (av < 0.5 && prev_alt[i] >= 0.5) { PW.alt_fthr[i] = false; pump_t[i] = 0; }
    prev_alt[i] = av;
    // an alternate-feathered propeller whose engine is not shut down may unfeather again (ALT FTHR re-select)
    if (PW.alt_fthr[i] && en.running[i]) alt_run_t[i] += t; else alt_run_t[i] = 0;
    if (alt_run_t[i] > 60 && !alt_drift[i]) { alt_drift[i] = true; dh8::log("dh8d: prop %d unfeathering (engine still running after ALT FTHR)", i + 1); }
    const bool alt = PW.alt_fthr[i] && !alt_drift[i];
    double tgt = np_of_cl(en.cl[i]);
    const bool cl_fthr = tgt <= 0;
    if (PW.pec_fault[i] && tgt > 0) tgt = NP_OSG;                     // overspeed governor
    if (PW.rdc_np_ldg && tgt > 0 && !PW.pec_fault[i] && !(S.on_ground && PW.zone[i] < Z_FLIGHT)) tgt = 850;
    else if (PW.rdc_np_armed && tgt > 900 && !PW.pec_fault[i]) tgt = 900;   // on the way to 1020 the propellers do not speed up first
    // power lever past the RATING detent (emergency power): the PEC goes to 1020 rpm whatever the condition lever says and stays there after the lever is
    // back at the detent or below, until the condition lever has been moved to another setting
    int (&lat_cl)[2] = np_lat_cl;
    const int cl_set = (int)std::lround(en.cl[i]);
    if (PW.zone[i] == Z_OVER && tgt > 0 && !PW.pec_fault[i]) { PW.np_lat[i] = cl_set < 4; lat_cl[i] = cl_set; tgt = 1020; }
    else if (PW.np_lat[i] && (cl_set != lat_cl[i] || PW.pec_fault[i] || !en.running[i])) PW.np_lat[i] = false;
    if (PW.np_lat[i]) tgt = 1020;
    const bool below_fi = PW.zone[i] < Z_FLIGHT && en.running[i];
    // uncommanded feathering (L:DH8D_FAIL_PROP_FTHRn): 1 = oil pressure lost, nothing brings it back; 2 = a wrong coarse command, the AUPC overrides it
    const double f_uft = lvg(lv_uft[i]); const bool uft = f_uft > 0.5 && !(f_uft > 1.5 && PW.aupc[i]);
    const bool feather = (cl_fthr && ovs < 2) || pec_dead || PW.af_trig[i] || alt || en.fire_handle[i] || uft ||
                         (PW.prop_ovspd[i] && below_fi);
    PW.feather_cmd[i] = feather;
    PW.unsched[i] = uft && !cl_fthr && !PW.af_trig[i] && !alt && !en.fire_handle[i];
    // the condition levers from MAX to MIN in the climb: Np comes down evenly by 20 rpm/s (1020 -> 850 in 8.7 s);
    // the governor target follows at that rate, the bug goes to the new speed at once.
    // condition levers forward in flight: NP_UP rpm/s. Only for a lever
    // move from a governed speed: uptrim, emergency power, RDC NP LDG cancelled, the overspeed governor, the ground and unfeathering go at once as before.
    double *const tgt_r = np_ramp;
    const double tgt_f = tgt;
    static const double NP_UP = 57.0, NP_A1 = 80.0, NP_A2 = 1.5;
    static double cl_np[2] = {0, 0}; static bool up_r[2] = {false, false}; static double up_t[2] = {0, 0};
    if (np_of_cl(en.cl[i]) > cl_np[i] + 0.01 && cl_np[i] >= 849 && tgt_r[i] >= 849) { up_r[i] = true; up_t[i] = 10; }
    cl_np[i] = np_of_cl(en.cl[i]);
    if (feather || S.on_ground || PW.pec_fault[i] || PW.zone[i] < Z_FLIGHT || PW.zone[i] == Z_OVER || PW.uptrim[i] || PW.rdc_np_ldg) up_t[i] = 0;
    up_t[i] = ER[i].np > tgt - 3 ? 0 : std::fmax(0.0, up_t[i] - t);   // until the propeller is there
    if (up_t[i] <= 0 || tgt <= tgt_r[i]) up_r[i] = false;
    if (!feather && !S.on_ground && !PW.pec_fault[i] && PW.zone[i] >= Z_FLIGHT && tgt > 0 && tgt < tgt_r[i] && tgt_r[i] <= 1020.5 && !PW.uptrim[i]) tgt = tgt_r[i] = std::fmax(tgt, tgt_r[i] - 20.0 * t);
    else if (up_r[i] && tgt > tgt_r[i]) tgt = tgt_r[i] = std::fmin(tgt, tgt_r[i] + NP_UP * t);
    else tgt_r[i] = feather ? 0 : tgt;
    PW.np_tgt[i] = feather ? 0 : tgt;
    // trim integrator: only while really governing (forward flight range, Np near the target)
    // the MSFS propeller (thrust actuator, ER latched) is trimmed onto the target; our Np is the model's
    // only while the blade is off its fine-pitch stop (14 deg) - an underspeed on the stop is not a lever error
    static AV a_pb[2] = {{"PROP BETA", "degrees", 1}, {"PROP BETA", "degrees", 2}};
    static double np_prev[2] = {-1, -1}, dnp[2], np_st[2];
    {
      const double d = np_prev[i] >= 0 && t > 0 ? (ER[i].np - np_prev[i]) / t : 0;
      np_prev[i] = ER[i].np;
      dnp[i] += (d - dnp[i]) * std::fmin(1.0, t / 0.5);
      np_st[i] = std::fabs(dnp[i]) < 6.0 && std::fabs(ER[i].np - tgt) < 30 ? np_st[i] + t : 0;
    }
    const bool gov = !feather && !PW.pec_fault[i] && ER[i].latched && PW.zone[i] >= Z_FLIGHT && np_st[i] > 1.5 && a_pb[i].get() > 15.0;
    if (gov) trim[i] = clamp(trim[i] + 0.0006 * (tgt - ER[i].np) * t, -0.08, 0.08);
    else if (PW.zone[i] < Z_FLIGHT || feather) trim[i] *= std::exp(-t / 2);
    // the MSFS propeller (thrust actuator only) is also feathered while engines.cpp brings its engine up - the
    // combustion-start transient then makes no thrust (otherwise 5000-9200 rpm in beta = a jerk at CL MIN 850)
    const bool msfs_f = feather || PW.msfs_fthr[i];
    // overspeed relief instead - in the flight range an Np more than 20 rpm above the target lowers the lever
    // (half the excess, proportional, no memory: gone once Np is back). The steady-only trim above does not pull the lever
    // down during an overshoot, so it does not hold back the CL 850 -> 1020 change at FL250 (FADEC adding the power for the higher
    // Np).
    const double ovs_np = !feather && !PW.pec_fault[i] && ER[i].latched && PW.zone[i] >= Z_FLIGHT && tgt > 0 ? ER[i].np - tgt - 20 : 0;
    const double relief = ovs_np > 0 && up_t[i] <= 0 ? 0.5 * std::fmin(ovs_np, 80.0) : 0;
    // the governor creeps into its target (1007 -> 1019 rpm in 1.7 s).
    // While the propeller runs up it gets a target 45 rpm ahead of the ramp, further ahead if it trails behind, and at the end up to NP_A1 rpm
    // above the final speed as long as something is missing: no slow tail.
    const double miss = std::fmax(0.0, tgt_f - ER[i].np);
    const double tgt_g = up_t[i] > 0 ? std::fmin(tgt_f + std::fmin(NP_A1, NP_A2 * miss), tgt + 45.0 + clamp(5.0 * (tgt - ER[i].np), 0.0, 170.0)) : tgt;
    // The MSFS governor turns the blade 0.08 deg/s per rpm of error, 0.5 s late, so while the power rises it needs an error of 40 .. 110 rpm. It gets
    // that error through the lever instead of through the propeller speed: the governor speed goes below the target by what the rising torque will need (rpm
    // per %/s, known before the engine answers: tq_ref_rate; TL = lead against the 0.5 s; standing and above ~20 deg the blades are stalled and need
    // far more travel), by the blade rate already there (BR, only from the target up) and by the error left (P, D). It is taken back
    // when Np is, or in LT seconds will be, below the target. Lowest governor speed = 850 rpm: with the condition levers at MIN there is nothing to give.
    static const double NPU_FF = 3.2, NPU_FV = 2.2, NPU_FS = 14.0, NPU_B0 = 19.0, NPU_B1 = 27.0, NPU_TL = 0.4, NPU_FT = 0.1, NPU_BR = 0.5, NPU_BT = 0.45, NPU_BB = 10.0,
                        NPU_P = 1.3, NPU_D = 0.6, NPU_MAX = 170.0, NPU_LT = 1.0, NPU_LB = 45.0;
    static double npu_b[2] = {-1, -1}, npu_r[2], npu_q[2], npu_n[2] = {-1, -1}, npu_d[2];
    const double b_now = a_pb[i].get(), npu_e = ER[i].np - tgt, npu_v = clamp((S.ias - 40.0) / 60.0, 0.0, 1.0);
    npu_r[i] += ((npu_b[i] >= 0 && t > 0 ? clamp((b_now - npu_b[i]) / t, -15.0, 15.0) : 0.0) - npu_r[i]) * std::fmin(1.0, t / NPU_BT);
    npu_q[i] += (tq_ref_rate[i] - npu_q[i]) * std::fmin(1.0, t / NPU_FT);
    npu_d[i] += ((npu_n[i] >= 0 && t > 0 ? clamp((ER[i].np - npu_n[i]) / t, -600.0, 600.0) : 0.0) - npu_d[i]) * std::fmin(1.0, t / 0.1);
    npu_b[i] = b_now; npu_n[i] = ER[i].np;
    double npu = 0;
    if (!feather && !PW.pec_fault[i] && ER[i].latched && PW.zone[i] >= Z_FLIGHT && tgt > 0 && up_t[i] <= 0) {
      const double fs = NPU_FF + (NPU_FS - NPU_FF) * clamp((b_now - NPU_B0) / (NPU_B1 - NPU_B0), 0.0, 1.0), ff = fs + (NPU_FV - fs) * npu_v;
      npu = ff * std::fmax(0.0, npu_q[i] + NPU_TL * (tq_ref_rate[i] - npu_q[i]) / NPU_FT) + NPU_BR * std::fmax(0.0, npu_r[i]) / 0.08 * clamp(0.5 + 0.5 * npu_e / NPU_BB, 0.0, 1.0)
          + NPU_P * std::fmax(0.0, npu_e) + (npu_e > -40 ? NPU_D * npu_d[i] : 0.0);
      npu = clamp(npu * clamp(1.0 + (npu_e + NPU_LT * npu_d[i] + 5.0) / NPU_LB, 0.0, 1.0), 0.0, NPU_MAX);
    }
    double lever = msfs_f ? 0 : PW.pec_fault[i] ? 1.0 : clamp(0.01 + (tgt_g - relief - npu - NP_GOV_LO) / (NP_GOV_HI - NP_GOV_LO) + trim[i], 0.01, 1);
    const double p = std::round(lever * 16383);
    // runway / air spawn with MSFS engines running - the propeller lever is left where MSFS loaded it for the
    // first 3 s (condition levers are still at their cold default until dh8d_core sets them at 2 s; feathering a running
    // MSFS engine makes its propeller race and the engines.cfg ff governor starve it)
    const bool spawn_keep = now() < 3.0 && ER[i].comb;
    static int lv_pas = lv("DH8D_ENG_MSFS_NATIVE");   // 2 = hands off the MSFS engine (sim test)
    static AV a_plv[2] = {{"GENERAL ENG PROPELLER LEVER POSITION", "percent over 100", 1}, {"GENERAL ENG PROPELLER LEVER POSITION", "percent over 100", 2}};
    static bool rb_ok[2];
    static double k_t[2] = {-9, -9}, rb_log_t[2] = {-99, -99};
    static int rb_n[2];
    const double rb = a_plv[i].get(), mine = k_prop[i] / 16383.0;
    if (k_prop[i] >= 0 && std::fabs(rb - mine) < 0.006 && now() - k_t[i] > 0.3) rb_ok[i] = true;
    // the governor now sends small corrections all the time, so "the last value was read back" is rarely true: the read-back is compared with
    // everything sent in the last 0.4 s (it may lag); outside that range something else moved the lever
    static double sv[2][32], st[2][32]; static int sn[2]; static double put_t[2] = {-9, -9};
    double s_lo = mine, s_hi = mine;
    for (int k = 1; k <= 32 && k <= sn[i]; k++) { const int q = (sn[i] - k) & 31; s_lo = std::fmin(s_lo, sv[i][q]); s_hi = std::fmax(s_hi, sv[i][q]); if (now() - st[i][q] > 0.4) break; }
    const bool moved = rb_ok[i] && k_prop[i] >= 0 && (rb > s_hi + 0.015 || rb < s_lo - 0.015) && now() - put_t[i] > 0.25;
    if (lvg(lv_pas) < 1.5 && !spawn_keep && (std::fabs(p - k_prop[i]) >= 8 || (msfs_f && k_prop[i] != 0) || moved)) {
      if (moved) {
        rb_n[i]++; put_t[i] = now();
        if (now() - rb_log_t[i] > 10) {
          rb_log_t[i] = now();
          dh8::log("dh8d: propeller lever %d moved by an outside input (hardware propeller axis?): MSFS %.3f, PEC %.3f (Np %.0f, target %.0f) - "
                    "put back (%d time(s))", i + 1, rb, lever, ER[i].np, PW.np_tgt[i], rb_n[i]);
        }
      }
#ifdef _MSFS_WASM
      dh8::plat::prp_own(i, (int)p);
#endif
      kev(i ? "PROP_PITCH2_SET" : "PROP_PITCH1_SET", p); k_prop[i] = p; k_t[i] = now(); sv[i][sn[i] & 31] = p / 16383.0; st[i][sn[i] & 31] = now(); sn[i]++;
    }
    // PROPELLER GROUND RANGE light: power lever below FLT IDLE with the blade angles below the flight fine stop enabled - not while feathered and not on the
    // overspeed governor. One lens: engine 1 = its "1" half (DH8D_LT_PROP_GND1), engine 2 = its "2" half (DH8D_LT2_PROP_GND1).
    const double pgr = dc && !cb_off(i ? CB_BETA_LTS2 : CB_BETA_LTS1) && PW.zone[i] <= Z_BETA && !feather && !PW.pec_fault[i] && (en.running[i] || en.np[i] > 100) ? 1 : 0;
    if (i) lamp2(PROP_GND1, pgr); else lamp(PROP_GND1, pgr);
    en.np_bug[i] = feather ? 0 : tgt_f;
  }
  // AUTOFEATHER switchlight: one legend, SELECT
  lamp(AUTOFEATHER, PW.af_select ? 1 : 0);
  // ALT FTHR switchlights: FTHR (white) while selected, bar (green) while the auxiliary feather pump gives pressure (alternate feather and autofeather)
  for (int i = 0; i < 2; i++) { const Ctl c = i ? ALT_FTHR2 : ALT_FTHR1; lamp(c, dc && on(c) ? 1 : 0); lamp2(c, dc && pump_t[i] > 0 ? 1 : 0); }
  // RDC NP LDG is a plain pushbutton: this L:var is not drawn, the model lights the key legend with the panel lighting
  lamp(RDC_NP_LDG, dc && (PW.rdc_np_ldg || PW.rdc_np_armed) ? 1 : 0);
  lvs(lv_x[0], PW.af_test);
  lvs(lv_af_low, PW.af_low_t[0] > 0 ? 1 : PW.af_low_t[1] > 0 ? 2 : 0);
  for (int i = 0; i < 2; i++) { lvs(lv_x[1 + i], PW.alt_fthr[i] && !alt_drift[i] && dc); lvs(lv_x[3 + i], PW.prop_ovspd[i]); }
  en.af_select = PW.af_select; en.af_arm = PW.af_arm; en.rdc_np_ldg = PW.rdc_np_ldg;
  lvs(lv_pub[0], PW.np_tgt[0]); lvs(lv_pub[1], PW.np_tgt[1]);
  lvs(lv_pub[2], PW.af_arm); lvs(lv_pub[3], PW.af_trig[0] ? 1 : PW.af_trig[1] ? 2 : 0);
  lvs(lv_pub[4], PW.rdc_np_ldg ? 2 : PW.rdc_np_armed ? 1 : 0);
}

// ---- state slots (keep.h)
DH8D_KEEP(pec) {
  KEEP(np_lat_cl);
  KEEP(PW.np_tgt, PW.pec_fault, PW.rdc_np_ldg, PW.rdc_np_armed, PW.rdc_np_msg, PW.af_select, PW.af_arm, PW.af_trig, PW.alt_fthr, PW.feather_cmd, PW.np_lat, PW.prop_ovspd, PW.unsched, PW.aupc);
  KEEP(osg_pec, trim, prev_alt, prev_rdc, rdc_arm_t, alt_run_t, alt_drift, prev_af_sel, up_low, us_t, us_gov, us_pl, us_hold, up_arm, cl_prev_p, np_up);
}
// ---- end of state slots

}  // namespace dh8d

DH8D_SYSTEM(pec, ::dh8d::O_ENG + 2, ::dh8d::init, ::dh8d::update)
