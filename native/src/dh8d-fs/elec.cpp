#include "sys.h"
#include "keep.h"
#include "cb.h"
#include "../core/core_int.h"
#include <algorithm>
#include <cstdio>

namespace dh8d {

static AV a_extav{"EXTERNAL POWER AVAILABLE", "bool", 1};
static double k_bat = -1, k_avi = -1, k_ext = -1;
static double charge_t = 0;
static bool dc_gen_ok[2] = {true, true};
static double dc_rt[2], ac_rt[2], ext_rt, apu_rt, bus_t[2], sec_t[2], v_tru[2] = {28, 28}, lim_t = 0;
static int lv_fail_dcgen[2] = {-1, -1}, lv_fail_acgen[2] = {-1, -1}, lv_hum = -1, lv_fan = -1;
static int lv_dchot[2], lv_achot[2], lv_tru[2], lv_truhot[2], lv_busf[2], lv_acbus[2], lv_bhot[3], lv_reset = -1, lv_gpuv = -1;
static int lv_bt[3], lv_apugen = -1, lv_open[2];
static bool bus_fault[2], bus_lock[2], sec_dead[2], sec_fuse = false, ext_trip = false, bt_init = false;   // bus_fault: short now, bus_lock: isolated after 5 s
static int lv_secf[2], lv_gpu[3], lv_gacv = -1, lv_gach = -1, lv_gacf = -1;
SysFlags SX;

// ---- ground power units: [0] DC, [1] AC. An aircraft that is loaded on a stand with ground power has the DC unit connected. Once it has moved nothing
// connects by itself any more: at the next stand both units only come when they are asked for
static bool g_conn[2], g_hand = false, g_stand = false; static double g_pub[3];
bool gpu_conn(int k) { return g_conn[k]; }
void gpu_set(int k, bool on) {
  if (g_stand && !g_hand) { g_hand = true; g_conn[0] = true; g_conn[1] = false; }   // what the stand supply had connected
  g_conn[k] = on;
}
void gpu_clear() { g_conn[0] = g_conn[1] = g_hand = false; }
static void gpu_update(bool stopped, double t) {
  static int seq = -1; const bool reload = seq != state_load_seq(); if (reload) { seq = state_load_seq(); g_hand = false; }
  static bool loaded = true; static double roll = 0;       // still where it was loaded
  if (reload) { loaded = true; roll = 0; }
  roll = !S.on_ground || S.gs > 2 ? roll + t : 0; if (roll > 1) loaded = false;
  const bool st = loaded && a_extav.get() > 0.5;
  if (st != g_stand) { g_stand = st; g_hand = false; }
  double v = lvg(lv_gpu[2]);
  if (v != g_pub[2]) { gpu_set(0, v > 0.5); gpu_set(1, v > 0.5); }
  for (int k = 0; k < 2; k++) if ((v = lvg(lv_gpu[k])) != g_pub[k]) gpu_set(k, v > 0.5);
  if (!S.on_ground) gpu_clear();
  for (int k = 0; k < 2; k++) SX.gpu[k] = stopped && (g_conn[k] || (k == 0 && g_stand && !g_hand));
  const double o[3] = {SX.gpu[0] ? 1.0 : 0.0, SX.gpu[1] ? 1.0 : 0.0, g_conn[0] || g_conn[1] ? 1.0 : 0.0};
  for (int k = 0; k < 3; k++) lvs(lv_gpu[k], g_pub[k] = o[k]);
}

static void init() {
  S.el.soc_main = S.el.soc_aux = 0.97; S.el.soc_stby = 0.98;
  lv_fail_dcgen[0] = lv("DH8D_FAIL_DC_GEN1"); lv_fail_dcgen[1] = lv("DH8D_FAIL_DC_GEN2");
  lv_fail_acgen[0] = lv("DH8D_FAIL_AC_GEN1"); lv_fail_acgen[1] = lv("DH8D_FAIL_AC_GEN2");
  lv_hum = lv("DH8D_SND_INV_HUM"); lv_fan = lv("DH8D_SND_AVIONICS_FAN");
  lv_dchot[0] = lv("DH8D_FAIL_DC_GEN_HOT1"); lv_dchot[1] = lv("DH8D_FAIL_DC_GEN_HOT2");
  lv_achot[0] = lv("DH8D_FAIL_AC_GEN_HOT1"); lv_achot[1] = lv("DH8D_FAIL_AC_GEN_HOT2");
  lv_tru[0] = lv("DH8D_FAIL_TRU_L"); lv_tru[1] = lv("DH8D_FAIL_TRU_R"); lv_truhot[0] = lv("DH8D_FAIL_TRU_HOT_L"); lv_truhot[1] = lv("DH8D_FAIL_TRU_HOT_R");
  lv_busf[0] = lv("DH8D_FAIL_L_MAIN_BUS"); lv_busf[1] = lv("DH8D_FAIL_R_MAIN_BUS");
  lv_open[0] = lv("DH8D_FAIL_L_MAIN_OPEN"); lv_open[1] = lv("DH8D_FAIL_R_MAIN_OPEN");
  lv_acbus[0] = lv("DH8D_FAIL_L_AC_BUS"); lv_acbus[1] = lv("DH8D_FAIL_R_AC_BUS");
  lv_bhot[0] = lv("DH8D_FAIL_BATT_HOT_MAIN"); lv_bhot[1] = lv("DH8D_FAIL_BATT_HOT_AUX"); lv_bhot[2] = lv("DH8D_FAIL_BATT_HOT_STBY");
  lv_bt[0] = lv("DH8D_BATT_T_MAIN"); lv_bt[1] = lv("DH8D_BATT_T_AUX"); lv_bt[2] = lv("DH8D_BATT_T_STBY");
  lv_apugen = lv("DH8D_FAIL_APU_GEN"); lv_reset = lv("DH8D_BUS_FAULT_RESET"); lv_gpuv = lv("DH8D_GPU_VOLTS");
  lv_secf[0] = lv("DH8D_FAIL_L_SEC_BUS"); lv_secf[1] = lv("DH8D_FAIL_R_SEC_BUS"); lv_gacv = lv("DH8D_GPU_AC_VOLTS"); lv_gach = lv("DH8D_GPU_AC_HZ"); lv_gacf = lv("DH8D_FAIL_GPU_AC");
  lv_gpu[0] = lv("DH8D_GPU_DC"); lv_gpu[1] = lv("DH8D_GPU_AC"); lv_gpu[2] = lv("DH8D_GND_GPU");
}

// 20 NiCd cells: flat plateau 23.3 .. 26.4 V, then the end-of-discharge knee below 15 %, so the ESS buses collapse when the batteries are spent.
// State of charge counts the usable capacity (BATT_USE of the rated one): the three batteries carry the essential services for 60 min.
static double batt_ocv(double soc) {
  soc = clamp(soc, 0, 1);
  return soc >= 0.15 ? 22.8 + 3.6 * soc : 17.0 + (22.8 + 3.6 * 0.15 - 17.0) * soc / 0.15;
}
static double batt_v(double soc, double amps) { return clamp(batt_ocv(soc) - 0.012 * std::fmax(0, amps), 0, 30); }

static bool np_ok[2], np_full[2], gen_seen = false, iso_arm[3], bat_iso[3], main_dead = false, iso_gnd = true; static double np_lo[2];   // generator speed band, batteries off the MAIN feeders
static void update() {
  Elec &e = S.el;
  const double t = dt();
  const bool master = on(BATT_MASTER);
  cb_poll();
  const bool batt_ess = master && cb_in(CB_BATT_SW1);   // BATTERY MASTER: batteries on the essential buses (which of the four switch breakers does what: estimate)
  // MAIN bus short: ties blocked and DC BUS at once; after 5 s the generator is tripped and the batteries of that feeder are locked off
  for (int i = 0; i < 2; i++) {
    const bool sh = lvg(lv_busf[i]) > 0.5;
    bus_t[i] = sh ? bus_t[i] + t : 0;
    if (bus_t[i] > 5 && !bus_lock[i]) { bus_lock[i] = true; dc_gen_ok[i] = false; }
    if (bus_lock[i] && !sh && ((lvg(lv_reset) > 0.5 && cb_in(CB_BUS_RESET)) || repaired())) { bus_lock[i] = false; if (repaired()) dc_gen_ok[i] = true; }   // BUS FAULT RESET
    bus_fault[i] = sh || bus_lock[i];
    // SEC bus short: the breaker of its TRU trips at once; 7 s later the SEC tie closes on the short and its fuse blows
    const bool ss = lvg(lv_secf[i]) > 0.5; const int cbt = i ? CB_TRU_R : CB_TRU_L;
    if (ss && cb_in(cbt)) cb_restore(cbt, 2);
    sec_t[i] = ss ? sec_t[i] + t : 0; sec_dead[i] = ss;
    if (sec_t[i] > 7) sec_fuse = true;
  }
  if (!sec_dead[0] && !sec_dead[1]) sec_fuse = false;     // replaced with the repair of the bus
  // MAIN bus open: no short, so no DC BUS caution and nothing trips. Its consumers are dead and the generator of the side counts as on line but carries
  // nothing; the AUX (left) or MAIN battery (right) supplies the essential bus of that side until the DC GEN switch is OFF and the bus tie closes.
  bool *const open = SX.main_open;
  for (int i = 0; i < 2; i++) open[i] = lvg(lv_open[i]) > 0.5;
  bool c_main = on(MAIN_BATT) && master && !bus_lock[1] && cb_in(CB_MBATT_CONT) && cb_in(CB_BATT_SW3);
  bool c_aux = on(AUX_BATT) && master && !bus_lock[0] && cb_in(CB_ABATT_CONT) && cb_in(CB_BATT_SW4);
  bool c_stby = on(STBY_BATT) && master && !bus_lock[0] && cb_in(CB_SBATT_CONT) && cb_in(CB_BATT_SW2);
  const bool stopped = S.on_ground && S.gs < 2;

  gpu_update(stopped, t);
  const bool dc_av = SX.gpu[0], ac_av = SX.gpu[1];
  double gpu_v = lvg(lv_gpuv); if (gpu_v < 1) gpu_v = 28.0;
  { static int lv_gl = -2; if (lv_gl == -2) lv_gl = lv("DH8D_FAIL_GPU_LOW"); if (lvg(lv_gl) > 0.5) gpu_v = 21.0; }
  if (!on(DC_EXT) || !dc_av) ext_trip = false;
  // DC unit above 31.5 V or below 22 V: taken off line until the switch is cycled
  if (dc_av && on(DC_EXT) && (gpu_v > 31.5 || gpu_v < 22.0)) ext_trip = true;
  const bool ext_ready = dc_av && on(DC_EXT) && !ext_trip && cb_in(CB_EXT_DC);
  // AC unit: accepted within 106 .. 124 V, 370 .. 450 Hz and with the right phase rotation
  double gac_v = lvg(lv_gacv), gac_hz = lvg(lv_gach); if (gac_v < 1) gac_v = 115; if (gac_hz < 1) gac_hz = 400;
  const int gac_f = (int)std::lround(lvg(lv_gacf)); if (gac_f == 1) gac_v = 100;
  SX.ext_ac_rej = ac_av && on(AC_EXT) && (gac_v < 106 || gac_v > 124 || gac_hz < 370 || gac_hz > 450 || gac_f == 2);
  e.ac_ext = ac_av && on(AC_EXT) && !SX.ext_ac_rej;
  if (e.dc_ext && (S.en.starting[0] || S.en.starting[1])) c_stby = false;   // start on DC external power: the standby battery leaves its feeder
  for (int i = 0; i < 2; i++) {
    const bool sw = on(i ? DC_GEN2 : DC_GEN1);
    if (!sw && lvg(lv_fail_dcgen[i]) < 0.5) dc_gen_ok[i] = true;   // cycling the switch resets the GCU after a trip
    if (lvg(lv_fail_dcgen[i]) > 0.5) dc_gen_ok[i] = false;
    // GCU: the line contactor closes 1.5 s after the generator is ready (voltage build-up + checks), opens at once.
    // DC external power keeps the DC generators off line (AC external power does not); a feeder short trips its generator after 5 s.
    const bool dc_ready = sw && dc_gen_ok[i] && cb_in(i ? CB_DCGEN_CONT2 : CB_DCGEN_CONT1) && !ext_ready && !bus_lock[i] && S.en.nh[i] > 50 &&
                          S.en.running[i] && !S.en.starting[i] && !S.en.fire_handle[i];
    // AC generator on line from 485 rpm (lights out 1.5 s later); under-frequency trip below 540 rpm for 3 s or at once below 480, back from 600
    static constexpr double NP_UF = 540, NP_BACK = 600;
    np_lo[i] = S.en.np[i] < NP_UF && np_full[i] ? np_lo[i] + t : 0;
    np_ok[i] = S.en.np[i] >= 485 ? (np_lo[i] < 3 && (np_ok[i] || !np_full[i])) || S.en.np[i] >= NP_BACK : np_ok[i] && S.en.np[i] >= 480 && np_lo[i] < 3;
    np_full[i] = np_full[i] || (np_ok[i] && S.en.np[i] >= NP_BACK);   // kept over a trip
    if (S.en.np[i] < 300) np_full[i] = false;
    const bool ac_ready = on(i ? AC_GEN2 : AC_GEN1) && !e.ac_ext && np_ok[i] && !S.en.feathered[i] && S.en.cl[i] > 1.3 &&
                          !S.en.fire_handle[i] && lvg(lv_fail_acgen[i]) < 0.5 && cb_in(i ? CB_ACGEN_CONT2 : CB_ACGEN_CONT1);
    dc_rt[i] = dc_ready ? dc_rt[i] + t : 0; ac_rt[i] = ac_ready ? ac_rt[i] + t : 0;
    e.dc_gen_on[i] = dc_rt[i] > 1.5;
    e.ac_gen_on[i] = ac_rt[i] > 1.5;
  }
  const bool apu_ready = S.en.apu_run && on(APU_GEN) && !ext_ready && !e.ac_ext && SA.gen_avail && lvg(lv_apugen) < 0.5 && cb_in(CB_APU_GEN_CONT) && S.on_ground;   // ground use only
  ext_rt = ext_ready ? ext_rt + t : 0; apu_rt = apu_ready ? apu_rt + t : 0;
  e.dc_ext = ext_rt > 1.0;
  e.apu_gen_on = apu_rt > 1.0;
  S.en.apu_gen = e.apu_gen_on;
  lamp(DC_EXT_AVAIL, dc_av ? 1 : 0);
  lamp(AC_EXT_AVAIL, ac_av ? 1 : 0);
  SX.ext_dc_low = e.dc_ext && gpu_v < 27.5;
  SX.ext_dc_trip = ext_trip;

  // ---------------------------------------------------------------- AC variable frequency
  const bool acf[2] = {lvg(lv_acbus[0]) > 0.5, lvg(lv_acbus[1]) > 0.5};
  double vacl = e.ac_gen_on[0] ? 115 : 0, vacr = e.ac_gen_on[1] ? 115 : 0;
  e.f_ac_l = e.ac_gen_on[0] ? clamp(S.en.np[0] * 0.4706, 340, 560) : 0;   // 850 rpm -> 400 Hz, 1020 -> 480 Hz
  e.f_ac_r = e.ac_gen_on[1] ? clamp(S.en.np[1] * 0.4706, 340, 560) : 0;
  if (e.ac_ext) { vacl = vacr = gac_v; e.f_ac_l = e.f_ac_r = gac_hz; }
  e.ac_tied = false;
  if (vacl == 0 && vacr > 0 && !acf[0]) { vacl = vacr; e.f_ac_l = e.f_ac_r; e.ac_tied = true; }
  if (vacr == 0 && vacl > 0 && !acf[1]) { vacr = vacl; e.f_ac_r = e.f_ac_l; e.ac_tied = true; }
  if (acf[0]) { vacl = 0; e.f_ac_l = 0; }                            // faulted bus: de-powered, services lost
  if (acf[1]) { vacr = 0; e.f_ac_r = 0; }
  e.v_ac_l = vacl; e.v_ac_r = vacr;
  // AC loads (kVA): prop heaters, windshields, intake heaters, aux / transfer pumps, standby pump, recirc fan, side window
  const double acw = 3 + (S.ic.prop_heat[0] || S.ic.prop_heat[1] ? 18 : 0) + (S.ic.wshld[0] ? 4 : 0) + (S.ic.wshld[1] ? 4 : 0) +
                     (S.ic.intake_htr[0] ? 3 : 0) + (S.ic.intake_htr[1] ? 3 : 0) +
                     (S.fu.aux_pump[0] + S.fu.aux_pump[1] + S.fu.xfer_run) * 1.5 + (S.hy.stby ? 6 : 0) + (S.ai.recirc ? 1.5 : 0) +
                     (S.ic.side_wdo ? 1 : 0);
  const int nac = e.ac_gen_on[0] + e.ac_gen_on[1];
  e.load_ac1 = e.ac_gen_on[0] ? clamp(acw / nac / 45.0, 0, 1.5) : 0;      // 45 kVA generators
  e.load_ac2 = e.ac_gen_on[1] ? clamp(acw / nac / 45.0, 0, 1.5) : 0;
  for (int i = 0; i < 2; i++) e.tru_on[i] = (i ? vacr : vacl) > 100 && lvg(lv_tru[i]) < 0.5 && cb_in(i ? CB_TRU_R : CB_TRU_L);
  // load shedding: the SEC buses are lost with both TRUs and a DC generator off line; on a single AC generator the galley is off
  const int ndc = (e.dc_gen_on[0] ? 1 : 0) + (e.dc_gen_on[1] ? 1 : 0);
  e.shed_dc = !(ndc == 2 || e.dc_ext || (e.apu_gen_on && S.on_ground));
  // Emergency mode: in flight, both DC generators off line and a TRU missing: the batteries leave the MAIN feeders and hold the ESS buses, the MAIN
  // buses are dead. An engine start puts them back for its duration. (Only after a DC generator has been on line.)
  if (ndc > 0) gen_seen = true; else if (S.on_ground && !master) gen_seen = false;
  const bool emer = gen_seen && !S.on_ground && ndc == 0 && !(e.tru_on[0] && e.tru_on[1]) && !e.dc_ext && !e.apu_gen_on &&
                    !S.en.starting[0] && !S.en.starting[1];
  if (emer) c_main = c_aux = c_stby = false;
  static int l_emer = -2; if (l_emer == -2) l_emer = lv("DH8D_ELEC_EMER");
  lvs(l_emer, emer ? 1 : 0);
  bool dead_shed = false;   // on the ground: a single remaining TRU keeps the SEC buses only, as in the air
  {
    bool (&arm)[3] = iso_arm, (&iso)[3] = bat_iso, &dead = main_dead, &p_gnd = iso_gnd;
    static int ls = -1; if (ls != state_load_seq()) { ls = state_load_seq(); dead = false; p_gnd = true; for (int k = 0; k < 3; k++) arm[k] = iso[k] = false; }
    const bool sw[3] = {on(MAIN_BATT), on(AUX_BATT), on(STBY_BATT)};
    const bool back = ndc > 0 || e.dc_ext || e.apu_gen_on || e.ac_ext || S.en.starting[0] || S.en.starting[1];
    const bool nosrc = !back && !(e.tru_on[0] && e.tru_on[1]);
    const bool td = S.on_ground && !p_gnd && gen_seen && ndc == 0;
    if (!S.on_ground || back) dead = false; else if (td) dead = true;
    for (int k = 0; k < 3; k++) {
      if (!S.on_ground) { iso[k] = emer; arm[k] = false; }   // in the air the EPCU decides (emergency mode above)
      else if (td) arm[k] = true;
      if (!master || !sw[k] || back) iso[k] = arm[k] = false;
      if (arm[k] && nosrc) iso[k] = true;
    }
    dead_shed = dead && nosrc;
    if (S.on_ground) { if (iso[0]) c_main = false; if (iso[1]) c_aux = false; if (iso[2]) c_stby = false; }
    static int l_iso = -2, n_log = 0, p_iso = 0; if (l_iso == -2) l_iso = lv("DH8D_ELEC_BATT_ISO");
    const int m = (iso[0] ? 1 : 0) | (iso[1] ? 2 : 0) | (iso[2] ? 4 : 0);
    if (S.on_ground && (m != p_iso || !p_gnd) && (m || p_iso) && n_log < 20) {
      n_log++; dh8::log("dh8d: elec: batteries kept off the MAIN feeders after a landing without a DC generator: MAIN %d AUX %d STBY %d", m & 1, (m >> 1) & 1, (m >> 2) & 1);
    }
    p_iso = m; p_gnd = S.on_ground; lvs(l_iso, m);
  }
  e.shed_ac = !e.ac_ext && (e.ac_gen_on[0] != e.ac_gen_on[1]);

  // ---------------------------------------------------------------- DC network
  // bus loads = the working equipment on each bus (cb.cpp, previous frame's power) + services without a breaker of their own (CB_BASE_*)
  const ElecLoad cl = cb_loads();
  const double l_ess = cl.ess, l_main = CB_BASE_MAIN + cl.main_l + cl.main_r;
  const double l_start = (S.en.starting[0] || S.en.starting[1] ? 420 : 0) + SA.a_starter;
  const bool gl[2] = {e.dc_gen_on[0] && !open[0], e.dc_gen_on[1] && !open[1]};   // generators that really feed something
  const double vg[2] = {gl[0] ? 28.5 : 0, gl[1] ? 28.5 : 0};
  const double vx = e.dc_ext ? gpu_v : 0, va = e.apu_gen_on ? 28.0 : 0;
  const bool auto_tie = e.dc_gen_on[0] != e.dc_gen_on[1] || vx > 0 || va > 0;
  e.tied = (on(MAIN_BUS_TIE) || auto_tie) && !bus_fault[0] && !bus_fault[1] && cb_in(CB_DC_BUS_TIE);
  double lm = std::fmax(vg[0], std::fmax(vx, va)), rm = std::fmax(vg[1], std::fmax(vx, va));
  if (e.tied) { const double m = std::fmax(lm, rm); lm = rm = m; }
  const double tru_v[2] = {e.tru_on[0] ? v_tru[0] : 0, e.tru_on[1] ? v_tru[1] : 0};
  // the contactors between MAIN and SECONDARY of a side (breakers LEFT / RIGHT BUS TIE), between the SECONDARY buses (SEC BUS TIE)
  const bool vtie[2] = {cb_in(CB_LEFT_BUS_TIE), cb_in(CB_RIGHT_BUS_TIE)}, stie = cb_in(CB_SEC_BUS_TIE) && !sec_fuse;
  // SEC: own TRU, else the other one over the SEC tie (which does not close on a shorted bus before the fuse goes)
  double sec_tru[2]; for (int i = 0; i < 2; i++) sec_tru[i] = sec_dead[i] ? 0 : e.tru_on[i] ? tru_v[i] : stie && !sec_dead[1 - i] ? tru_v[1 - i] : 0;
  double tru_main[2]; for (int i = 0; i < 2; i++) tru_main[i] = vtie[i] && !bus_fault[i] && !ndc && !vx && !va && !emer && !dead_shed && sec_tru[i] > 0 ? sec_tru[i] - 0.2 : 0;
  const double src_max = std::fmax(std::fmax(lm, rm), std::fmax(tru_main[0], tru_main[1]));
  // AC external power alone (TRUs, 300 A) cannot carry a starter: that start is made on the batteries
  const bool tru_only = !vg[0] && !vg[1] && !vx && !va;
  // start on generators: their current is limited to 400 A each (also for 15 s after it), the batteries carry the rest
  const bool src_ok = src_max > 26;
  if (S.en.starting[0] || S.en.starting[1]) lim_t = 15; else lim_t = std::fmax(0, lim_t - t);
  const double cap = 400.0 * ((vg[0] > 0) + (vg[1] > 0) + (va > 0)), over = !vx && cap > 0 && lim_t > 0 ? std::fmax(0, l_ess + l_main + l_start - cap) : 0;
  const bool charging = src_ok && over <= 0 && !(tru_only && l_start > 0);
  double i_m = 0, i_a = 0, i_s = 0;
  // open MAIN bus with its generator still counted as on line: this battery carries the essential load of its side (down to a tenth of its charge)
  const bool cut[2] = {open[0] && e.dc_gen_on[0] && !e.tied, open[1] && e.dc_gen_on[1] && !e.tied};
  const bool carry[2] = {charging && cut[0] && batt_ess && cb_feed(CF_ABATT) && e.soc_aux > 0.1, charging && cut[1] && batt_ess && cb_feed(CF_MBATT) && e.soc_main > 0.1};
  if (charging) {
    charge_t += t;
    const double ic = 30 * std::exp(-charge_t / 600.0) + 1.5;      // charge current decays as the batteries fill
    i_m = carry[1] ? CB_BASE_ESS / 2 + cl.ess_r : c_main && !cut[1] ? -ic * clamp((1 - e.soc_main) * 8, 0.15, 1) : 0;
    i_a = carry[0] ? CB_BASE_ESS / 2 + cl.ess_l : c_aux && !cut[0] ? -ic * clamp((1 - e.soc_aux) * 8, 0.15, 1) : 0;
    i_s = c_stby && !cut[0] ? -ic * 0.45 * clamp((1 - e.soc_stby) * 8, 0.15, 1) : 0;
  } else if (over > 0) {
    charge_t = 0;
    const double n = (c_main ? 1 : 0) + (c_aux ? 1 : 0);
    if (n > 0) { i_m = c_main ? over / n : 0; i_a = c_aux ? over / n : 0; }
  } else {
    charge_t = 0;
    // BATTERY MASTER: all three batteries share the ESS loads; the switched batteries also carry the MAIN loads + starters
    const double ess_w = batt_ess ? 1 : 0;
    const double w_m = cb_feed(CF_MBATT) ? 1 : 0, w_a = cb_feed(CF_ABATT) ? 1 : 0, w_s = cb_in(CB_STBY_BATT_R) ? 0.4 : 0, w = w_m + w_a + w_s;
    if (w > 0) { i_m = l_ess * ess_w * w_m / w; i_a = l_ess * ess_w * w_a / w; i_s = l_ess * ess_w * w_s / w; }
    // (the standby battery contactor is one-way: it charges from the L MAIN feeder but never feeds it)
    const double sm = (c_main ? 1 : 0) + (c_aux ? 1 : 0);
    if (sm > 0) {
      const double lmain = (tru_only && src_ok ? 0 : l_main) + l_start;
      i_m += c_main ? lmain * 1 / sm : 0; i_a += c_aux ? lmain * 1 / sm : 0;
    }
  }
  e.a_main = i_m; e.a_aux = i_a; e.a_stby = i_s;
  e.soc_main = clamp(e.soc_main - i_m * t / 3600 / (40 * BATT_USE), 0, 1);
  e.soc_aux = clamp(e.soc_aux - i_a * t / 3600 / (40 * BATT_USE), 0, 1);
  e.soc_stby = clamp(e.soc_stby - i_s * t / 3600 / (17 * BATT_USE), 0, 1);
  e.v_hot_main = charging && c_main && !cut[1] ? src_max - 0.3 : batt_v(e.soc_main, i_m);
  e.v_hot_aux = charging && c_aux && !cut[0] ? src_max - 0.3 : batt_v(e.soc_aux, i_a);
  e.v_hot_stby = charging && c_stby && !cut[0] ? src_max - 0.4 : batt_v(e.soc_stby, i_s);
  // battery temperatures: ambient + charge / discharge heating; runaway hook while the battery stays connected
  {
    double *bt = SX.batt_t; const double ia[3] = {i_m, i_a, i_s}; const bool cn[3] = {c_main, c_aux, c_stby};
    if (!bt_init) { bt_init = true; for (int i = 0; i < 3; i++) bt[i] = S.oat; }
    for (int i = 0; i < 3; i++) {
      const double tgt = S.oat + 5 + std::fabs(ia[i]) * 0.08;
      bt[i] = lag(bt[i], tgt, 900, t);
      if (lvg(lv_bhot[i]) > 0.5) bt[i] += (cn[i] ? 0.25 : 0.01) * t;
      if (bt[i] > 71) SX.batt_hot[i] = true; else if (bt[i] < 70) SX.batt_hot[i] = false;
      lvs(lv_bt[i], bt[i]);
    }
  }
  const double vbm = batt_ess ? e.v_hot_main : 0, vba = batt_ess ? e.v_hot_aux : 0, vbs = batt_ess ? e.v_hot_stby : 0;
  e.v_bat_bus = std::fmax(vbm, std::fmax(vba, vbs));
  if (over > 0) { const double v = std::fmax(c_main ? e.v_hot_main : 0, c_aux ? e.v_hot_aux : 0) + 0.3; if (v > 20) { lm = std::fmin(lm, v); rm = std::fmin(rm, v); } }   // current limit: the voltage sags to the batteries
  const double vb_l = (c_aux ? e.v_hot_aux : 0) - 0.2, vb_r = (c_main ? e.v_hot_main : 0) - 0.2;
  lm = std::fmax(lm, vb_l); rm = std::fmax(rm, vb_r);
  e.v_l_main = std::fmax(lm, tru_main[0]);
  e.v_r_main = std::fmax(rm, tru_main[1]);
  if (e.tied) { const double m = std::fmax(e.v_l_main, e.v_r_main); e.v_l_main = e.v_r_main = m; }
  if (bus_fault[0] || open[0]) e.v_l_main = 0;
  if (bus_fault[1] || open[1]) e.v_r_main = 0;
  if (e.v_l_main < 1 || !cb_feed(CF_L_MAIN)) e.v_l_main = 0;
  if (e.v_r_main < 1 || !cb_feed(CF_R_MAIN)) e.v_r_main = 0;
  e.v_l_sec = std::fmax(sec_tru[0], e.shed_dc || !vtie[0] || sec_dead[0] ? 0 : e.v_l_main - 0.3); if (e.v_l_sec < 1 || !cb_feed(CF_L_SEC)) e.v_l_sec = 0;
  e.v_r_sec = std::fmax(sec_tru[1], e.shed_dc || !vtie[1] || sec_dead[1] ? 0 : e.v_r_main - 0.3); if (e.v_r_sec < 1 || !cb_feed(CF_R_SEC)) e.v_r_sec = 0;
  // essential buses. Left: from the left MAIN bus and the AUX battery; right: from the right MAIN bus and the MAIN and STBY batteries;
  // the ESS BUS TIE breakers join them
  double vbl = (cb_feed(CF_ABATT) ? vba : 0) - 0.6, vbr = std::fmax(cb_feed(CF_MBATT) ? vbm : 0, cb_in(CB_STBY_BATT_R) ? vbs : 0) - 0.6;
  const bool etie = cb_feed(CF_ESS_TIE) > 0;
  if (etie) vbl = vbr = std::fmax(vbl, vbr);
  e.v_l_ess = std::fmax(cb_feed(CF_L_ESS) ? e.v_l_main - 0.8 : 0, vbl);
  e.v_r_ess = std::fmax(cb_feed(CF_R_ESS) ? e.v_r_main - 0.8 : 0, vbr);
  // essential bus fault: the bus is isolated, its services are lost (DC BUS caution)
  static int lv_essf[2] = {-2, -2}; if (lv_essf[0] == -2) { lv_essf[0] = lv("DH8D_FAIL_L_ESS_BUS"); lv_essf[1] = lv("DH8D_FAIL_R_ESS_BUS"); }
  const bool ess_fault[2] = {lvg(lv_essf[0]) > 0.5, lvg(lv_essf[1]) > 0.5};
  if (etie && !ess_fault[0] && !ess_fault[1]) e.v_l_ess = e.v_r_ess = std::fmax(e.v_l_ess, e.v_r_ess);   // a side without its own feeder lives on the other one
  if (carry[0] && !ess_fault[0]) e.v_l_ess = e.v_hot_aux - 0.6;
  if (carry[1] && !ess_fault[1]) e.v_r_ess = e.v_hot_main - 0.6;
  if (ess_fault[0]) e.v_l_ess = 0;
  if (ess_fault[1]) e.v_r_ess = 0;
  if (e.v_l_ess < 1) e.v_l_ess = 0;
  if (e.v_r_ess < 1) e.v_r_ess = 0;
  e.v_stby = std::fmax(vbs, std::fmax(e.v_l_ess, e.v_r_ess) - 0.5); if (e.v_stby < 1) e.v_stby = 0;

  e.v_inv1 = e.v_inv2 = e.v_inv3 = e.v_ac115[0] = e.v_ac115[1] = e.v_ac26 = 0;   // no constant-frequency AC on this aircraft

  const int ngen = gl[0] + gl[1];
  const double chg = charging ? std::fmax(0, -i_m) + std::fmax(0, -i_a) + std::fmax(0, -i_s) : 0;
  const bool main_tru = tru_main[0] > 0 || tru_main[1] > 0;
  double at[2] = {0, 0};
  const double sl[2] = {e.v_l_sec > 0 ? cl.sec_l : 0, e.v_r_sec > 0 ? cl.sec_r : 0};
  double sec_main = 0;      // SEC load carried by the MAIN side
  for (int i = 0; i < 2; i++) { if (sec_tru[i] > 0) at[e.tru_on[i] ? i : 1 - i] += sl[i]; else sec_main += sl[i]; }
  const double carried = (carry[0] ? CB_BASE_ESS / 2 + cl.ess_l : 0) + (carry[1] ? CB_BASE_ESS / 2 + cl.ess_r : 0);   // by the batteries
  if (main_tru) { const double m = l_ess + l_main + chg - carried, n = e.tru_on[0] + e.tru_on[1]; for (int i = 0; i < 2; i++) if (e.tru_on[i]) at[i] += m / n; }
  for (int i = 0; i < 2; i++) {
    e.a_tru[i] = e.tru_on[i] ? std::fmax(4, at[i]) : 0;
    v_tru[i] = lag(v_tru[i], clamp(29 - 3 * e.a_tru[i] / 300, 26, 29), 0.5, t);
  }
  const double side[2] = {(open[0] ? 0 : CB_BASE_MAIN / 2) + CB_BASE_ESS / 2 + cl.main_l + cl.ess_l, (open[1] ? 0 : CB_BASE_MAIN / 2) + CB_BASE_ESS / 2 + cl.main_r + cl.ess_r};
  const double all = side[0] + side[1] + sec_main + l_start + chg - over - carried;
  e.a_ext = e.dc_ext ? all : 0;
  e.a_apu_gen = e.apu_gen_on ? all / (1 + ngen) : 0;
  const double rest = e.dc_ext ? 0 : all - e.a_apu_gen;
  const bool both = ngen == 2 && !e.tied && l_start <= 0 && !e.apu_gen_on;
  const double extra = both ? (sec_main + chg - over) / 2 : 0;
  e.a_gen1 = !gl[0] ? 0 : both ? side[0] + extra : rest / ngen;
  e.a_gen2 = !gl[1] ? 0 : both ? side[1] + extra : rest / ngen;

  const bool essp = e.v_l_ess > 18 || e.v_r_ess > 18;
  SX.batt_caut[0] = essp && !c_main; SX.batt_caut[1] = essp && !c_aux; SX.batt_caut[2] = essp && !c_stby;
  lamp(MAIN_BATT_LT, SX.batt_caut[0] ? 1 : 0);
  lamp(AUX_BATT_LT, SX.batt_caut[1] ? 1 : 0);
  lamp(STBY_BATT_LT, SX.batt_caut[2] ? 1 : 0);
  lamp(MAIN_BUS_TIE, e.tied ? 1 : 0);
  for (int i = 0; i < 2; i++) {
    // start on DC external power: the light goes dark for a moment when the starter cuts out and comes back, so chime and master caution come once
    static bool st_was[2]; static double gen_dark[2];
    if (st_was[i] && !S.en.starting[i] && S.en.nh[i] > 45 && e.dc_ext) gen_dark[i] = 0.12;
    st_was[i] = S.en.starting[i];
    SX.dc_gen_caut[i] = essp && !e.dc_gen_on[i] && gen_dark[i] <= 0;
    if (gen_dark[i] > 0) gen_dark[i] -= t;   // after its use: dark for one frame at least
    SX.ac_gen_caut[i] = essp && !e.ac_gen_on[i];
    SX.dc_gen_hot[i] = essp && lvg(lv_dchot[i]) > 0.5;
    SX.ac_gen_hot[i] = essp && lvg(lv_achot[i]) > 0.5;
    SX.tru_caut[i] = essp && !e.tru_on[i];
    SX.tru_hot[i] = essp && lvg(lv_truhot[i]) > 0.5 && e.tru_on[i];
    SX.main_bus_fault[i] = bus_fault[i];
    // a bus fault, not a bus that is merely dead
    SX.ac_bus_caut[i] = essp && acf[i];
  }
  SX.dc_bus_caut = essp && (bus_fault[0] || bus_fault[1] || ess_fault[0] || ess_fault[1]);

  // ---------------------------------------------------------------- display / avionics power map
  // BATTERY MASTER alone: ED, MFD 1, ARCDU 1 and the standby instrument; PFD 1 is on L MAIN, PFD 2 and MFD 2 on R MAIN, FMS 1 / 2 on L / R MAIN.
  Disp &dd = S.di;
  // each unit through its circuit breaker(s), up above 23 V, down below 18 V (battery sag in a start is ridden through)
  static bool up[16] = {};
  auto pw = [](bool &u, double v) { if (v > 23) u = true; else if (v < 18) u = false; return u; };
  auto cv = [](int cb) { return cb_v(cb); };
  dd.pfd_pwr[0] = pw(up[0], cv(CB_PFD1)); dd.pfd_pwr[1] = pw(up[1], cv(CB_PFD2));
  dd.mfd_pwr[0] = pw(up[2], cv(CB_MFD1_ESS)); dd.mfd_pwr[1] = pw(up[3], cv(CB_MFD2));
  dd.ed_pwr = pw(up[4], std::fmax(cv(CB_ED_L), cv(CB_ED_R)));
  dd.isis_pwr = pw(up[5], cv(CB_ISI));
  dd.cdu_pwr[0] = pw(up[6], cv(CB_FMS1)); dd.cdu_pwr[1] = pw(up[7], cv(CB_FMS2));
  dd.arcdu_pwr[0] = pw(up[8], std::max({cv(CB_ARCDU1), cv(CB_ARCDU1_M), pa_relay() ? cv(CB_PA_EMER) : 0.0})); dd.arcdu_pwr[1] = pw(up[9], std::fmax(cv(CB_ARCDU2), cv(CB_ARCDU2_M)));
  // L:DH8D_PWR_FMS / DH8D_PWR_DISP (tests, EFB) are written after the display failures: dispmsg.cpp du_fail_update()

  // ---------------------------------------------------------------- sounds
  lvs(lv_hum, 0);
  lvs(lv_fan, e.v_l_main > 18 || e.v_r_main > 18 ? 1 : 0);   // avionics cooling fans on the MAIN buses

  // ---------------------------------------------------------------- L:var telemetry (EFB / tests / model)
  static int tl[16] = {-2};
  static const char *tn[16] = {"DH8D_V_L_ESS", "DH8D_V_R_ESS", "DH8D_V_L_MAIN", "DH8D_V_R_MAIN", "DH8D_V_L_SEC", "DH8D_V_R_SEC", "DH8D_V_STBY",
                               "DH8D_V_AC_L", "DH8D_V_AC_R", "DH8D_V_INV1", "DH8D_V_INV2", "DH8D_V_BATT_BUS", "DH8D_A_MAIN_BATT", "DH8D_A_GEN1",
                               "DH8D_A_GEN2", "DH8D_DC_SRC"};
  static int l_shed = -2; if (l_shed == -2) l_shed = lv("DH8D_ELEC_SHED");
  lvs(l_shed, (e.shed_dc ? 1 : 0) + (e.shed_ac ? 2 : 0));
  if (tl[0] == -2) for (int i = 0; i < 16; i++) tl[i] = lv(tn[i]);
  const double tv[16] = {e.v_l_ess, e.v_r_ess, e.v_l_main, e.v_r_main, e.v_l_sec, e.v_r_sec, e.v_stby, e.v_ac_l, e.v_ac_r, e.v_inv1,
                         e.v_inv2, e.v_bat_bus, e.a_main, e.a_gen1, e.a_gen2,
                         (double)(e.dc_gen_on[0] * 1 + e.dc_gen_on[1] * 2 + e.apu_gen_on * 4 + e.dc_ext * 8 + e.tied * 16)};
  for (int i = 0; i < 16; i++) lvs(tl[i], tv[i]);

  // ---------------------------------------------------------------- MSFS side
  const bool dc = e.dc_any();
  kev_once("MASTER_BATTERY_SET", dc ? 1 : 0, k_bat);
  kev_once("AVIONICS_MASTER_SET", dc ? 1 : 0, k_avi);    // MSFS avionics circuits follow our DC power
  static AV c_avi{"CIRCUIT ON", "bool", 2}, c_nav{"CIRCUIT ON", "bool", 6}, a_bv{"ELECTRICAL BATTERY VOLTAGE", "volts", 1}, a_soc{"ELECTRICAL BATTERY ESTIMATED CAPACITY PCT", "percent", 1},
      a_gen{"ELECTRICAL GENERATOR ACTIVE", "bool", 1};
  // generator switch: MSFS 2024 = a settable variable (no event for it), 2020 = ALTERNATOR_SET (param 0 state, 1 index)
  auto gen_sw = [](int on) { for (int i = 1; i <= 2; i++) {
#ifdef DH8_MSFS2020
    kev2("ALTERNATOR_SET", i, on);
#else
    char c[96]; std::snprintf(c, sizeof c, "%d (>A:ELECTRICAL GENERATOR SWITCH:%d, Bool)", on, i); dh8::plat::calc(c);
#endif
  } };
  static double t_wd = 0, t_lg = 0, k_alt = -1; static int dead = 0, hold = 0, was = -1, n_lg = 0;
  if ((dc ? 1.0 : 0.0) != k_alt) { k_alt = dc ? 1 : 0; gen_sw(dc ? 1 : 0); hold = 0; dead = 0; t_wd = 0; }
  if ((t_wd += dt()) >= 5) {
    t_wd = 0;
    const int on = c_avi.get() > 0.5 ? 1 : 0;
    dead = dc && !on ? dead + 1 : 0;
    if (dead >= 2) {
      hold = 1; k_ext = -1; kev("MASTER_BATTERY_SET", 1); kev("AVIONICS_MASTER_SET", 1); gen_sw(1);
    }
    if ((on != was || dead == 2) && n_lg < 60) { n_lg++; dh8::log("dh8d: MSFS electrics: avionics circuit %d (NAV 1 %.0f), battery %.1f V %.0f %%, generator %.0f, our DC %d%s", on, c_nav.get(), a_bv.get(), a_soc.get(), a_gen.get(), dc ? 1 : 0, dead >= 2 ? " - DEAD, sent again + external power held" : ""); }
    was = on;
  }
  if ((t_lg += dt()) >= 300) { t_lg = 0; dh8::log("dh8d: MSFS electrics: avionics circuit %.0f (NAV 1 %.0f), battery %.1f V %.0f %%, generator %.0f", c_avi.get(), c_nav.get(), a_bv.get(), a_soc.get(), a_gen.get()); }
  const double ext = dc && (hold || (S.on_ground && (e.dc_ext || e.ac_ext || e.apu_gen_on))) ? 1 : 0;
  if (ext != k_ext) { kev2("SET_EXTERNAL_POWER", ext, 1); k_ext = ext; }   // "state index": top of stack = param 0 = index

  // circuit breakers (trips) after the buses of this frame; battery state of charge for tests / EFB
  cb_update();
  static int l_soc = -2; if (l_soc == -2) l_soc = lv("DH8D_BATT_SOC");
  lvs(l_soc, std::fmin(e.soc_main, std::fmin(e.soc_aux, e.soc_stby)));
}

// ---- state slots (keep.h)
DH8D_KEEP(elec) {
  Elec &e = S.el;
  KEEP(e.v_l_ess, e.v_r_ess, e.v_l_main, e.v_r_main, e.v_l_sec, e.v_r_sec, e.v_stby, e.v_bat_bus, e.v_ac_l, e.v_ac_r, e.f_ac_l, e.f_ac_r, e.v_inv1, e.v_inv2, e.v_inv3);
  KEEP(e.soc_main, e.soc_aux, e.soc_stby, e.a_main, e.a_aux, e.a_stby, e.a_gen1, e.a_gen2, e.load_ac1, e.load_ac2, e.dc_gen_on, e.ac_gen_on, e.dc_ext, e.ac_ext, e.tied);
  KEEP(e.v_hot_main, e.v_hot_aux, e.v_hot_stby, e.v_ac115, e.v_ac26, e.a_tru, e.a_apu_gen, e.a_ext, e.apu_gen_on, e.tru_on, e.ac_tied, e.shed_dc, e.shed_ac);
  KEEP(charge_t, dc_gen_ok, dc_rt, ac_rt, ext_rt, apu_rt, bus_t, sec_t, v_tru, lim_t, bus_fault, bus_lock, sec_dead, sec_fuse, ext_trip, SX.batt_t);
  KEEP(np_ok, np_full, np_lo, gen_seen, iso_arm, bat_iso, main_dead, iso_gnd);
  if (k.gnd) KEEP(g_conn, g_hand);
}
// ---- end of state slots

}  // namespace dh8d

DH8D_SYSTEM(elec, ::dh8d::O_ELEC, ::dh8d::init, ::dh8d::update)
