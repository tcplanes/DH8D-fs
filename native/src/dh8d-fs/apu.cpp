// APU, ground only: APU CONTROL panel on the overhead (PWR / START / GEN / BL AIR / GEN OHT).
//  PWR: powers the ECU (L ESS) and opens the fuel valve (left tank), on the ground only, not with a fire or the fire handle; self test with all lights on.
//  START (momentary): starter on the MAIN feeders, light-off, EGT peak, starter cut-out at 50 %, RUN at 100 %. Disabled for ~7 s after a start attempt.
//  GEN: available 2 s after RUN; WARN while the APU runs and the generator is not on line (elec.cpp: not with AC or DC external power). BL AIR: OPEN only with
//  both engine BLEED switches off. PWR off stops the APU at once. Automatic shutdown with FAIL (until PWR off): in flight, fire, fire handle, GEN overheat,
//  no fuel, DC lost, protective shutdown.
//  Hooks: L:DH8D_FAIL_APU_GEN, _APU_GEN_OHT, _APU_BLEED_HOT, _APU_START (no light-off), _APU_SHUTDOWN, _APU_STARTER (starter stays engaged).
//  Runs after engines.cpp (O_ENG): this module is the authority for S.en.apu_* and the APU lamps. Every step is logged, plus the DC summary (dc_log).
#include <cstdio>
#include <initializer_list>
#include "cb.h"
#include "keep.h"
#include "coldsoak.h"
#include "sys.h"

namespace dh8d {
// remembered between frames and stored with a state (end of the file)
static double fuel_air = 0; static double fuel_surge_t = 0; static double apu_run_t = 0;
double g_ff_apu = 0;   // for the FMS fuel page (fms1.cpp)
int g_fms_apu = 0;     // APU line on FUEL 5/5: option of the tablet (efb_core.cpp), off by default

Apu SA;
static int lv_snd_apu = -1, lv_snd_apu_start = -1, lv_valve = -1, lv_oht = -1, lv_blhot = -1, lv_nostart = -1;
static double start_inhibit = 0;
static int lv_fshut = -1, lv_fstarter = -1;
// starter cranking limits: 60 s on / 5 min off, 60 s, then maintenance and 30 min; ambient limits -54 C .. +30 C or ISA + 25, whichever is lower. Recorded as
// L:DH8D_EXC_APU_STARTER / L:DH8D_EXC_APU_AMBIENT (reset with L:DH8D_EXC_RESET); L:DH8D_APU_STARTER_REST = rest time left (s)
static const double BIT_T = 7.0;
static int lv_exc_st = -1, lv_exc_amb = -1, lv_exc_rst = -1, lv_rest = -1, lv_stuck = -1;
static int apu_tries = 0, lv_surge = -1;
static double apu_rest = 0;
static bool exc_st = false, exc_amb = false, st_stuck = false;

static void init() {
  SA = Apu{};
  S.en.apu_rpm = 0; S.en.apu_egt = 15;
  lv_snd_apu = lv("DH8D_SND_APU_RUN"); lv_snd_apu_start = lv("DH8D_SND_APU_START"); lv_valve = lv("DH8D_APU_FUEL_VALVE");
  lv_fshut = lv("DH8D_FAIL_APU_SHUTDOWN"); lv_fstarter = lv("DH8D_FAIL_APU_STARTER");
  lv_oht = lv("DH8D_FAIL_APU_GEN_OHT"); lv_blhot = lv("DH8D_FAIL_APU_BLEED_HOT"); lv_nostart = lv("DH8D_FAIL_APU_START");
  lv_exc_st = lv("DH8D_EXC_APU_STARTER"); lv_exc_amb = lv("DH8D_EXC_APU_AMBIENT"); lv_exc_rst = lv("DH8D_EXC_RESET");
  lv_rest = lv("DH8D_APU_STARTER_REST"); lv_stuck = lv("DH8D_APU_STARTER_STUCK"); lv_surge = lv("DH8D_APU_SURGE");
  apu_tries = 0; apu_rest = 0; exc_st = exc_amb = st_stuck = false;
}

static const char *const kSt[8] = {"OFF", "BIT", "READY", "STARTING", "RUN", "-", "RUN-DOWN", "?"};
static double rpm_s = 0, egt_s = 15;
static void shutdown_fail(const char *why) {
  if (SA.state != 0 && SA.state != 6)
    dh8::log("dh8d: APU automatic shutdown from %s at %.0f %%: %s (FAIL legend, PWR off resets)", kSt[SA.state], rpm_s, why);
  if (SA.state != 0) { SA.state = 6; SA.fail = true; }
}
static const char *onoff(bool b) { return b ? "ON" : "OFF"; }

// DC summary + switch / ESS change lines (see the header)
static void dc_log() {
  const Elec &e = S.el;
  static AV m_bat{"ELECTRICAL MASTER BATTERY", "bool", 1}, m_avi{"AVIONICS MASTER SWITCH", "bool", 1},
      m_cav{"CIRCUIT ON", "bool", 2}, m_cbv{"CIRCUIT BUS VOLTAGE", "volts", 2}, m_bus{"ELECTRICAL MAIN BUS VOLTAGE", "volts", 2};
  const int sw[5] = {on(BATT_MASTER), on(MAIN_BATT), on(AUX_BATT), on(STBY_BATT), on(DC_EXT)};
  static const char *const swn[5] = {"BATTERY MASTER", "MAIN BATT", "AUX BATT", "STBY BATT", "DC EXT"};
  static int sw_last[5] = {-1, -1, -1, -1, -1}, ess_last = -1;
  static double t_sum = -100;
  const double t = now();
  const auto msfs = [](AV &a, char *b, int n) { const double v = a.get(); if (a.id < 0) std::snprintf(b, n, "n/a"); else std::snprintf(b, n, "%.1f", v); };
  char cbv[16], bus[16]; msfs(m_cbv, cbv, sizeof cbv); msfs(m_bus, bus, sizeof bus);
  for (int k = 0; k < 5; k++) {
    if (sw_last[k] >= 0 && sw[k] != sw_last[k])
      dh8::log("dh8d: DC switch %s -> %s (ESS L/R %.1f/%.1f V, BATT bus %.1f V, MAIN L/R %.1f/%.1f V)", swn[k], onoff(sw[k]),
                e.v_l_ess, e.v_r_ess, e.v_bat_bus, e.v_l_main, e.v_r_main);
    sw_last[k] = sw[k];
  }
  const int ess = e.dc_any() ? 1 : 0;
  const bool chg = ess_last >= 0 && ess != ess_last;
  if (chg)
    dh8::log("dh8d: DC ESS buses %s (L/R %.1f/%.1f V) - switches MASTER %d MAIN %d AUX %d STBY %d DC EXT %d, sources gen %d/%d ext %d apu %d",
              ess ? "POWERED" : "UNPOWERED", e.v_l_ess, e.v_r_ess, sw[0], sw[1], sw[2], sw[3], sw[4], e.dc_gen_on[0], e.dc_gen_on[1],
              e.dc_ext, e.apu_gen_on);
  ess_last = ess;
  if (chg || t - t_sum >= (t < 1200 ? 10 : 60)) {
    t_sum = t;
    const double l_start = (S.en.starting[0] || S.en.starting[1] ? 420 : 0) + SA.a_starter;
    dh8::log("dh8d: DC ESS L/R %.1f/%.1f MAIN %.1f/%.1f SEC %.1f/%.1f STBY %.1f BATT bus %.1f | batt %.1f/%.1f/%.1f V soc %.0f/%.0f/%.0f %% "
              "%.0f/%.0f/%.0f A | sw MASTER %d MAIN %d AUX %d STBY %d EXT %d | gen %d/%d ext %d apu %d tie %d shed %d starters %.0f A | "
              "MSFS batt %.0f avionics %.0f circuit avionics %.0f (%s V) bus2 %s V",
              e.v_l_ess, e.v_r_ess, e.v_l_main, e.v_r_main, e.v_l_sec, e.v_r_sec, e.v_stby, e.v_bat_bus, e.v_hot_main, e.v_hot_aux,
              e.v_hot_stby, e.soc_main * 100, e.soc_aux * 100, e.soc_stby * 100, e.a_main, e.a_aux, e.a_stby, sw[0], sw[1], sw[2], sw[3],
              sw[4], e.dc_gen_on[0], e.dc_gen_on[1], e.dc_ext, e.apu_gen_on, e.tied, e.shed_dc, l_start, m_bat.get(), m_avi.get(),
              m_cav.get(), cbv, bus);
  }
}

static void update() {
  const double t = dt();
  Eng &en = S.en;
  const bool ecu_pwr = cbp(CB_APU_CONT) && cbp(CB_APU_PWR);     // right main bus
  const bool vlv_cb = cb_off(CB_APU_FVLV), ind_cb = cb_off(CB_APU_IND);
  const bool pwr_sw = on(APU_PWR);
  double &rpm = en.apu_rpm;
  rpm = rpm_s; en.apu_egt = egt_s;
  dc_log();
  const int st0 = SA.state;
  static int pwr_last = -1;
  if (pwr_last >= 0 && (pwr_sw ? 1 : 0) != pwr_last)
    dh8::log("dh8d: APU PWR %s (state %s, L ESS %.1f V%s)", onoff(pwr_sw), kSt[SA.state], S.el.v_l_ess,
              pwr_sw && !ecu_pwr ? ": no DC for the ECU - nothing happens until the right MAIN bus is powered" : "");
  pwr_last = pwr_sw ? 1 : 0;
  if (edge(APU_START)) {
    char why[120] = "";
    switch (SA.state) {
      case 0:
        if (!pwr_sw) std::snprintf(why, sizeof why, "APU PWR is off");
        else if (!ecu_pwr) std::snprintf(why, sizeof why, "no DC for the ECU (R MAIN %.1f V)", S.el.v_r_main);
        else if (on(FIRE_APU)) std::snprintf(why, sizeof why, "APU fire handle pulled");
        else if (SA.fail) std::snprintf(why, sizeof why, "FAIL latched (PWR off resets)");
        else std::snprintf(why, sizeof why, "ECU off");
        break;
      case 1: std::snprintf(why, sizeof why, "ECU BIT running (%.1f s left)", std::fmax(0, BIT_T - SA.bit_t)); break;
      case 2:
        if (!pwr_sw || !ecu_pwr) std::snprintf(why, sizeof why, "%s", !pwr_sw ? "APU PWR is off" : "no DC for the ECU");
        else if (!S.on_ground) std::snprintf(why, sizeof why, "airborne (ground start only)");
        else if (start_inhibit > 0) std::snprintf(why, sizeof why, "ECU self test after the last attempt (%.1f s left)", start_inhibit);
        break;
      case 3: std::snprintf(why, sizeof why, "start already running (%.0f %%)", rpm); break;
      case 4: std::snprintf(why, sizeof why, "APU already running"); break;
      default: std::snprintf(why, sizeof why, "APU running down (%.0f %%)", rpm); break;
    }
    if (why[0]) dh8::log("dh8d: APU START pressed - ignored: %s", why);
  }

  if (!pwr_sw) SA.fail = false;
  // state machine
  switch (SA.state) {
    case 0:   // OFF
      if (pwr_sw && ecu_pwr && S.on_ground && !on(FIRE_APU) && !SF.apu_det && !SA.fail) {
        SA.state = 1; SA.bit_t = 0;
        dh8::log("dh8d: APU ECU powered (L ESS %.1f V): %.0f s BIT, START is ignored until it ends", S.el.v_l_ess, BIT_T);
      }
      break;
    case 1:   // BIT
      SA.bit_t += t;
      if (!pwr_sw || !ecu_pwr) {
        SA.state = 0;
        dh8::log("dh8d: APU BIT interrupted: %s", !pwr_sw ? "PWR off" : "ECU lost DC");
      } else if (SA.bit_t >= BIT_T) { SA.state = 2; dh8::log("dh8d: APU READY (BIT passed) - waiting for START"); }
      break;
    case 2:   // READY: waiting for START
      if (!pwr_sw || !ecu_pwr) {
        SA.state = rpm > 1 ? 6 : 0;
        dh8::log("dh8d: APU ECU off from READY: %s", !pwr_sw ? "PWR off" : "ECU lost DC");
      } else if (edge(APU_START) && S.on_ground && start_inhibit <= 0) {
        SA.state = 3; SA.start_t = 0;
        if (apu_rest > 0 && !exc_st) { exc_st = true; dh8::log("dh8d: APU starter engaged %.0f s before its rest time was up (cranking limit exceedance)", apu_rest); }
        dh8::log("dh8d: APU START: starter engaged (L ESS %.1f V, BATT bus %.1f V, left tank %.0f kg, fuel valve %s)", S.el.v_l_ess,
                  S.el.v_bat_bus, S.fu.tank_kg[0], SA.fuel_valve ? "open" : "CLOSED");
      }
      break;
    case 3:   // STARTING
      SA.start_t += t;
      if (!pwr_sw || !ecu_pwr) {
        SA.state = 6; start_inhibit = 7;
        if (!pwr_sw) dh8::log("dh8d: APU start aborted at %.0f %% (%.0f s): PWR switched off", rpm, SA.start_t);
        else dh8::log("dh8d: APU start aborted at %.0f %% (%.0f s): ECU lost DC (L ESS %.1f V, BATTERY MASTER %s) - press START again once READY",
                       rpm, SA.start_t, S.el.v_l_ess, onoff(on(BATT_MASTER)));
        break;
      }
      if (SA.start_t > 60) { shutdown_fail("hung start: no RUN within 60 s"); start_inhibit = 7; break; }   // 60 s cranking limit
      break;
    case 4:   // RUN
      if (!pwr_sw || !ecu_pwr) { SA.state = 6; dh8::log("dh8d: APU shutdown: %s", !ecu_pwr ? "ECU lost DC" : "PWR off"); }
      break;
    case 6:   // RUN-DOWN
      if (rpm < 1) { SA.state = 0; dh8::log("dh8d: APU stopped%s", SA.fail ? " (FAIL latched until PWR off)" : ""); }
      break;
  }
  start_inhibit = std::fmax(0, start_inhibit - t);
  // starter cranking record: a start that ends without RUN is a failed attempt - 5 min rest, after the second
  // 30 min (maintenance); a start that reaches RUN clears the count
  if (st0 == 3 && SA.state != 3) {
    if (SA.state == 4) apu_tries = 0;
    else {
      apu_tries++;
      apu_rest = apu_tries >= 2 ? 1800 : 300;
      dh8::log("dh8d: APU start attempt %d failed: starter rest %.0f min%s", apu_tries, apu_rest / 60, apu_tries >= 2 ? " (maintenance action)" : "");
    }
  }
  if (SA.state != 3) { apu_rest = std::fmax(0, apu_rest - t); if (apu_rest <= 0 && apu_tries >= 2) apu_tries = 0; }
  // Left tank at 454 kg or less: the auxiliary pump in the collector bay is not covered all the time, air gets into the line to the APU, the APU surges
  // and shuts down. The less fuel the sooner (our own values: 2 min with a nearly empty tank, 18 min at 400 kg; it surges for 12 s before it stops).
  double &air_in = fuel_air; double &surge_t = fuel_surge_t;
  if (SA.state != 4) air_in = surge_t = 0;
  else if (S.fu.tank_kg[0] >= 454) { air_in = std::fmax(0, air_in - t / 30); surge_t = 0; }
  else { air_in += t * (454 - S.fu.tank_kg[0]) / 454 / 120; surge_t = air_in >= 1 ? surge_t + t : 0; }
  // automatic shutdowns (ground-only APU, fire, generator overheat, fuel)
  static double air_t = 0; air_t = S.on_ground ? 0 : air_t + t;
  const bool gen_oht = lvg(lv_oht) > 0.5;
  if (SA.state == 3 || SA.state == 4) {
    if (!S.on_ground && air_t > 2) shutdown_fail("airborne");
    if (on(FIRE_APU) || SF.apu_det) shutdown_fail(SF.apu_det ? "APU fire detected" : "APU fire handle pulled");
    if (SF.apu_test_t > 1.0) shutdown_fail("APU FIRE TEST held");   // APU FIRE TEST held with the APU running: alternate shutdown
    if (gen_oht && SA.state != 3) shutdown_fail("APU GEN overheat");
    if (S.fu.tank_kg[0] < 2) shutdown_fail("left tank empty");
    if (surge_t > 12) { shutdown_fail("surging, air in the fuel line: left tank below 454 kg"); air_in = surge_t = 0; }
    if (vlv_cb && SA.state != 3) shutdown_fail("fuel valve shut (APU FUEL SOV breaker)");
    if (lvg(lv_fshut) > 0.5) shutdown_fail("protective shutdown hook L:DH8D_FAIL_APU_SHUTDOWN");   // overspeed / EGT / oil pressure
  }
  SA.pwr = SA.state >= 1 && SA.state <= 5;
  SA.fuel_valve = SA.pwr && !on(FIRE_APU) && !SF.apu_det && !SF.apu_test && !SF.apu_bottle_used && !vlv_cb;

  // the starter hangs on the MAIN feeders (batteries, external power, generators), not on the bus the BATTERY MASTER feeds
  const bool st_pwr = S.el.v_l_main > 10 || S.el.v_r_main > 10;
  // spool model
  double rpm_tgt = 0, egt_tgt = std::fmax(S.oat, -40);
  SA.a_starter = 0;
  static bool lit_logged = false, nolit_logged = false, cut_logged = false;
  static double egt_pk = 0, t_prog = 0;
  if (st0 != 3 && SA.state == 3) { lit_logged = nolit_logged = cut_logged = false; egt_pk = 0; t_prog = 0; }
  if (SA.state == 3) {
    const bool starter = rpm < 50 && st_pwr;
    if (starter) SA.a_starter = 300 * (1 - rpm / 60);
    const bool lit = rpm > 10 && SA.fuel_valve && lvg(lv_nostart) < 0.5;
    if (lit && !lit_logged) { lit_logged = true; dh8::log("dh8d: APU light-off at %.0f %% (%.0f s)", rpm, SA.start_t); }
    if (rpm > 10 && !lit && !nolit_logged) {
      nolit_logged = true;
      dh8::log("dh8d: APU NO light-off at %.0f %%: %s - cranking on at 0.5 %%/s", rpm,
                !SA.fuel_valve ? (on(FIRE_APU) ? "fuel valve shut (fire handle)" : SF.apu_det ? "fuel valve shut (fire)" :
                                  SF.apu_test ? "fuel valve shut (APU FIRE TEST held)" : SF.apu_bottle_used ? "fuel valve shut (bottle discharged)" :
                                  "fuel valve shut") : "failure hook L:DH8D_FAIL_APU_START");
    }
    if (rpm >= 50 && !cut_logged) { cut_logged = true; dh8::log("dh8d: APU starter cut-out at 50 %% (%.0f s), EGT %.0f C", SA.start_t, egt_s); }
    const bool stiff = CSK.apu && rpm >= 30;            // stood below -35 C for over an hour and was not preheated: hangs, the start is given up after 60 s
    const double acc = rpm < 50 && !starter ? (rpm > 0 ? -3.0 : 0.0) : stiff ? 0.0 : rpm < 10 ? 2.0 : rpm < 50 ? (lit ? 3.0 : 0.5) : 4.0;     // %/s
    rpm = std::fmax(0, std::fmin(100, rpm + acc * t));
    egt_tgt = lit ? (rpm < 60 ? 300 + rpm * 9 : 840 - (rpm - 60) * 7) : egt_tgt;  // peak ~840 C at 60 %
    egt_pk = std::fmax(egt_pk, egt_s);
    t_prog += t;
    if (t_prog >= 5) {
      t_prog = 0;
      dh8::log("dh8d: APU start %.0f s | %.0f %% EGT %.0f C starter %.0f A | L ESS %.1f V BATT bus %.1f V | valve %d lit %d", SA.start_t, rpm,
                egt_s, SA.a_starter, S.el.v_l_ess, S.el.v_bat_bus, SA.fuel_valve ? 1 : 0, lit ? 1 : 0);
    }
    if (rpm >= 99.9) {
      dh8::log("dh8d: APU RUN (100 %%) %.0f s after START, EGT peak %.0f C", SA.start_t, egt_pk);
      SA.state = 4; SA.start_t = 0;
    }
  } else if (SA.state == 4) {
    rpm_tgt = surge_t > 0 ? (std::fmod(surge_t, 1.6) < 0.7 ? 91 : 100) : 100;
    rpm = approach(rpm, rpm_tgt, surge_t > 0 ? 14 : 5, t);
    egt_tgt = S.ai.apu_bleed_open ? 677 : 262 + 1.96 * (S.oat - 15) + (S.el.apu_gen_on ? std::fmin(55.0, S.el.a_apu_gen * 0.1) : 0);   // bleed air: at its temperature limit
    if (surge_t > 0) egt_tgt += 120;
    lvs(lv_surge, surge_t > 0 ? 1 : 0);
  } else {
    rpm = approach(rpm, 0, rpm > 40 ? 6 : 3, t);
  }
  if (SA.state != 4) lvs(lv_surge, 0);
  egt_s = lag(egt_s, egt_tgt, SA.state == 3 ? 2.5 : 12, t);
  rpm_s = rpm;
  en.apu_egt = egt_s;
  en.apu_run = SA.state == 4;
  double &run_t = apu_run_t;
  run_t = en.apu_run ? run_t + t : 0;
  SA.gen_avail = en.apu_run && run_t > 2;
  en.apu_gen = S.el.apu_gen_on;
  en.apu_fire = SF.apu_det;
  const bool bl_sel = on(APU_BL);
  const bool eng_bleed_sw = on(BLEED1) || on(BLEED2);
  S.ai.apu_bleed_open = en.apu_run && bl_sel && !eng_bleed_sw && run_t > 20;
  en.apu_bleed = S.ai.apu_bleed_open;
  S.fu.apu_valve = SA.fuel_valve;
  // fuel flow at 100 %: 54 kg/h with the generator, 108 kg/h with bleed air at 15 C, less on a hot day
  const double ap_ff = S.ai.apu_bleed_open ? 108 - 0.42 * (S.oat - 15) : 46 - 0.08 * (S.oat - 15) + (S.el.apu_gen_on ? std::fmin(8.0, S.el.a_apu_gen * 0.0145) : 0);
  S.fu.apu_kg_h = rpm > 10 && SA.fuel_valve ? ap_ff * clamp(0.3 + 0.7 * rpm / 100, 0, 1) : 0;
  g_ff_apu = S.fu.apu_kg_h;
  SX.apu_gen_oht = gen_oht && SA.pwr;
  SX.apu_caut = (SA.fail && pwr_sw) || SX.apu_gen_oht;
  SX.apu_bl_hot = S.ai.apu_bleed_open && lvg(lv_blhot) > 0.5;
  // starter failure: the starter does not cut out at 50 % and stays engaged after the APU stops, while DC reaches it
  if (lvg(lv_fstarter) < 0.5) st_stuck = false;
  else if (SA.state == 3 && rpm >= 50 && !st_stuck) { st_stuck = true; dh8::log("dh8d: APU STARTER FAILURE: the starter stays engaged past 50 %%"); }
  static double stuck_on_t = 0;
  if (st_stuck && st_pwr) SA.a_starter = rpm >= 50 ? 120 : 300 * (1 - rpm / 60);
  stuck_on_t = st_stuck && st_pwr ? stuck_on_t + t : 0;
  if (stuck_on_t > 60 && !exc_st) { exc_st = true; dh8::log("dh8d: APU stuck starter engaged for more than 60 s (cranking limit exceedance)"); }
  // the ambient limits while the APU runs (record)
  if ((SA.state == 3 || SA.state == 4) && !exc_amb) {
    const double hi = std::fmin(30.0, 15 - 1.98 * S.alt / 1000 + 25);   // ISA + 25 at the field
    if (S.oat < -54 || S.oat > hi) { exc_amb = true; dh8::log("dh8d: APU operated outside its ambient limits (OAT %.0f C, limits -54 / %.0f C)", S.oat, hi); }
  }
  if (lvg(lv_exc_rst) > 0.5) exc_st = exc_amb = false;
  lvs(lv_exc_st, exc_st ? 1 : 0); lvs(lv_exc_amb, exc_amb ? 1 : 0); lvs(lv_rest, apu_rest); lvs(lv_stuck, st_stuck ? 1 : 0);
  SX.apu_starter_lt = SA.a_starter > 0;
  SX.apu_fuel_closed = (ecu_pwr || S.el.v_bat_bus > 18) && !SA.fuel_valve && !vlv_cb && !ind_cb;   // valve position light: CLOSED whenever shut
  lvs(lv_valve, SA.fuel_valve ? 1 : 0);
  static int l_rpm = -2, l_egt = -2, l_st = -2;
  if (l_rpm == -2) { l_rpm = lv("DH8D_APU_RPM"); l_egt = lv("DH8D_APU_EGT"); l_st = lv("DH8D_APU_STATE"); }
  lvs(l_rpm, rpm); lvs(l_egt, egt_s); lvs(l_st, SA.state);

  // lamps: every light on during the self test
  if (SA.state == 1) {
    const double f = 1;
    lamp(APU_PWR, f); lamp2(APU_PWR, f); lamp(APU_START, f);
    lamp(APU_GEN, f); lamp2(APU_GEN, f); lamp(APU_BL, f); lamp(APU_GEN_OHT, f);
  } else {
    lamp(APU_PWR, en.apu_run ? 1 : 0);                    // RUN
    lamp2(APU_PWR, SA.fail ? 1 : 0);                      // FAIL
    lamp(APU_START, SA.state == 3 || SA.a_starter > 0 ? 1 : 0);   // STARTER
    lamp(APU_GEN, S.el.apu_gen_on ? 1 : 0);               // ON
    lamp2(APU_GEN, en.apu_run && !S.el.apu_gen_on ? 1 : 0);   // WARN
    lamp(APU_BL, S.ai.apu_bleed_open ? 1 : 0);            // OPEN
    lamp(APU_GEN_OHT, SX.apu_gen_oht ? 1 : 0);            // GEN OHT
  }
  if (ind_cb) { for (Ctl k : {APU_PWR, APU_START, APU_GEN, APU_BL, APU_GEN_OHT}) lamp(k, 0); lamp2(APU_PWR, 0); lamp2(APU_GEN, 0); SX.apu_starter_lt = false; }   // APU IND breaker: the panel is dark
  // sounds: running level 0..1 follows rpm, starter whine during START
  lvs(lv_snd_apu, rpm / 100);
  lvs(lv_snd_apu_start, SA.a_starter > 0 ? 1 : 0);
}

// ---- state slots (keep.h)
DH8D_KEEP(apu) {
  KEEP(fuel_air, fuel_surge_t, apu_run_t);
  KEEP(SA.state, SA.bit_t, SA.start_t, SA.pwr, SA.fuel_valve, SA.gen_avail, SA.fail, SA.a_starter, start_inhibit, apu_tries, apu_rest, exc_st, exc_amb, st_stuck, rpm_s, egt_s);
  KEEP(S.en.apu_rpm, S.en.apu_egt, S.en.apu_run, S.en.apu_gen, S.en.apu_bleed, S.en.apu_fire);
}
// ---- end of state slots

}  // namespace dh8d

DH8D_SYSTEM(apu, ::dh8d::O_FUEL - 1, ::dh8d::init, ::dh8d::update)
