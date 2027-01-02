#include <cstdio>
#include "sys.h"
#include "walk.h"
#include "keep.h"
#include "cb.h"
#include "warn.h"

namespace dh8d {
// remembered between frames and stored with a state (end of the file)
static double boot_frz[6]; static double drain_frz[2]; static bool af_homing = false; static int prop_band = 0; static double boot_shed_t = 0;

static AV a_icepct{"STRUCTURAL ICE PCT", "percent over 100", 0};
static AV a_sdeice{"STRUCTURAL DEICE SWITCH", "bool", 0}, a_pdeice{"PROP DEICE SWITCH", "bool", 1};
static double k_pitot = -1, k_ws = -1, k_eai1 = -1, k_eai2 = -1;
static bool no_air[2];
static double af_t = 0, prop_t = 0, wiper_ph[2] = {0, 0}, lowp_t[2], ws_hot_t, door[2];
static int last_sd = -1, last_pd = -1;
static int lv_boot = -1, lv_bpsi = -1, lv_wiper[2] = {-1, -1}, lv_snd_wiper[2] = {-1, -1}, lv_prop_ht[2] = {-1, -1};
static int lv_wspd = -1;
static int lv_wpark = -1, lv_altn = -1, lv_altn_lt = -1;
static int lv_timer = -1, lv_pdf[2] = {-1, -1}, lv_adpt[2] = {-1, -1}, lv_pit[3] = {-1, -1, -1}, lv_wsh = -1, lv_wsc = -1;
static int lv_fafd = -1, lv_fpd = -1;
static int lv_leak[2] = {-1, -1}, lv_lit[2] = {-1, -1}, lv_ptest = -1;
static double ptest_t = -1, ptest_lock = 0;
static bool was_on = true;            // PROP DEICE selector, last frame
static bool ws_hot_latch = false, ptest_prev = false;
static int lv_swh = -1, lv_idf = -1, lv_bpsi2[2] = {-1, -1}, lv_door[2] = {-1, -1};
static AV a_palt_i{"PRESSURE ALTITUDE", "feet", 0}, a_cloud{"AMBIENT IN CLOUD", "bool", 0}, a_precip{"AMBIENT PRECIP STATE", "mask", 0}, a_prate{"AMBIENT PRECIP RATE", "millimeters of water", 0};
static bool falling() { return a_prate.get() > 0.02 && ((int)a_precip.get() & (4 | 8)) != 0; }      // the kind of precipitation is reported also while nothing falls
static bool hp_port[2] = {true, true};
static int lv_blt[2][6], lv_blt_int[2] = {-1, -1}, lv_props_lt[2] = {-1, -1}, lv_closed_lt[2] = {-1, -1}, lv_grn_lo = -1;
static int lv_fwsel = -1, lv_adc_ice[3] = {-1, -1, -1}, lv_aoa_ice[2] = {-1, -1}, lv_shp[2] = {-1, -1};
static double to_t[2] = {1e6, 1e6}, probe_ice[3], vane_ice[2];
static double isa_psi(double ft) { return 29.92 * std::pow(clamp(1 - 6.8756e-6 * ft, 0.05, 1.2), 5.2559) * 0.491154; }
// advisory lamp without a spec row: cwp.cpp rules: ESS power, ADVSY lamp test, DIM 45 %
static double adv_lamp(bool lit) {
  if (!(S.el.v_l_ess > 18 || S.el.v_r_ess > 18)) return 0;
  return lit || WS.test_advsy ? (S.wa.panel_lt == 0 ? 0.45 : 1.0) : 0;
}

// boot inflation lights: not on battery essential services
static double boot_lamp(bool lit) { return (S.el.v_l_main > 18 || S.el.v_r_main > 18) && !cb_off(CB_BOOT_ADV) ? adv_lamp(lit) : 0; }

static void init() {
  lv_boot = lv("DH8D_DEICE_BOOTS"); lv_bpsi = lv("DH8D_DEICE_PSI");
  lv_wiper[0] = lv("DH8D_WIPER_L_POS"); lv_wiper[1] = lv("DH8D_WIPER_R_POS");
  lv_wpark = lv("DH8D_WIPER_PARK");                            // WIPER selector held at PARK
  lv_wspd = lv("DH8D_WIPER_SPEED");                            // WIPER selector 1 = LOW, 2 = HIGH (0 = off / park)
  lv_altn = lv("DH8D_ALTN_PILOT_WIPER"); lv_altn_lt = lv("DH8D_LT_ALTN_PILOT_WIPER");   // ALTN PILOT WIPER pushbutton + ON legend
  lv_snd_wiper[0] = lv("DH8D_SND_WIPER_L"); lv_snd_wiper[1] = lv("DH8D_SND_WIPER_R");
  lv_prop_ht[0] = lv("DH8D_PROP_HEAT1"); lv_prop_ht[1] = lv("DH8D_PROP_HEAT2");
  lv_timer = lv("DH8D_FAIL_DEICE_TIMER"); lv_pdf[0] = lv("DH8D_FAIL_PROP_DEICE1"); lv_pdf[1] = lv("DH8D_FAIL_PROP_DEICE2");
  lv_adpt[0] = lv("DH8D_FAIL_ENG_ADPT1"); lv_adpt[1] = lv("DH8D_FAIL_ENG_ADPT2");
  lv_pit[0] = lv("DH8D_FAIL_PITOT1"); lv_pit[1] = lv("DH8D_FAIL_PITOT2"); lv_pit[2] = lv("DH8D_FAIL_PITOT_STBY");
  lv_wsh = lv("DH8D_FAIL_WSHLD_HOT"); lv_wsc = lv("DH8D_FAIL_WSHLD_CTRL"); lv_swh = lv("DH8D_FAIL_SIDE_WDO_HOT"); lv_idf = lv("DH8D_FAIL_ICE_DET");
  lv_fafd = lv("DH8D_FAIL_AF_DEICE"); lv_fpd = lv("DH8D_FAIL_PROP_DEICE");
  lv_leak[0] = lv("DH8D_FAIL_DEICE_LEAK1"); lv_leak[1] = lv("DH8D_FAIL_DEICE_LEAK2"); lv_ptest = lv("DH8D_PROP_DEICE_TEST");
  lv_lit[0] = lv("DH8D_DEICE_BOOTS_LIT_L"); lv_lit[1] = lv("DH8D_DEICE_BOOTS_LIT_R");
  lv_bpsi2[0] = lv("DH8D_DEICE_PSI1"); lv_bpsi2[1] = lv("DH8D_DEICE_PSI2"); lv_door[0] = lv("DH8D_INTAKE_DOOR1"); lv_door[1] = lv("DH8D_INTAKE_DOOR2");
  for (int s = 0; s < 2; s++) {
    char n[40];
    for (int p = 0; p < 6; p++) { std::snprintf(n, sizeof n, "DH8D_BOOT_LT_%c%d", s ? 'R' : 'L', p + 1); lv_blt[s][p] = lv(n); }
    lv_blt_int[s] = lv(s ? "DH8D_BOOT_LT_INTAKE_R" : "DH8D_BOOT_LT_INTAKE_L");
    lv_props_lt[s] = lv(s ? "DH8D_PROPS_LT2" : "DH8D_PROPS_LT1");
    lv_closed_lt[s] = lv(s ? "DH8D_INTAKE_CLOSED_LT2" : "DH8D_INTAKE_CLOSED_LT1");
    lv_aoa_ice[s] = lv(s ? "DH8D_AOA2_ICE" : "DH8D_AOA1_ICE");
    lv_shp[s] = lv(s ? "DH8D_AC_GEN_SHP2" : "DH8D_AC_GEN_SHP1");
  }
  lv_grn_lo = lv("DH8D_OIL_T_GRN_LO"); lv_fwsel = lv("DH8D_FAIL_WIPER_SEL");
  lv_adc_ice[0] = lv("DH8D_ADC1_ICE"); lv_adc_ice[1] = lv("DH8D_ADC2_ICE"); lv_adc_ice[2] = lv("DH8D_ADC3_ICE");
}

constexpr int N_BOOT = 16;
static unsigned boot_cmd[2];
static double b_inf[N_BOOT], b_ice[N_BOOT], b_shed[N_BOOT];
static bool b_up[N_BOOT];
// wing section / light k (0 = outermost) <-> selector position: on the left side the root boot is position 3 and the one outboard of the nacelle position 4
static int boot_pos(int side, int k) { return side == 0 && (k == 2 || k == 3) ? 5 - k : k; }
static void boots_outside(double t, bool airborne, const double side[2]) {
  static int lv_inf[N_BOOT], lv_ice[N_BOOT], lv_sh[N_BOOT], lv_tst = -1;
  static double out[3][N_BOOT], pct0 = -1;
  static const char *const NM[N_BOOT] = {"L1", "L2", "L3", "L4", "L5", "L6", "L7", "R1", "R2", "R3", "R4", "R5", "R6", "R7", "F1", "F2"};
  if (lv_tst < 0) {
    char n[32]; lv_tst = lv("DH8D_ICE_TEST"); lvs(lv_tst, 0);
    for (int k = 0; k < N_BOOT; k++) {
      std::snprintf(n, sizeof n, "DH8D_BOOT_INF_%s", NM[k]); lv_inf[k] = lv(n); std::snprintf(n, sizeof n, "DH8D_ICE_%s", NM[k]); lv_ice[k] = lv(n);
      std::snprintf(n, sizeof n, "DH8D_ICE_SHED_%s", NM[k]); lv_sh[k] = lv(n); for (auto &o : out) o[k] = -1;
    }
  }
  const double pct = clamp(a_icepct.get(), 0, 1);
  if (pct0 < 0) { pct0 = pct; for (double &x : b_ice) x = pct; }                              // the flight starts with ice on
  const bool wet = a_cloud.get() > 0.5 || falling();
  const double grow = std::fmax(airborne && wet && S.tat <= 0 ? t / 300 : 0, pct - pct0), melt = S.tat > 2 ? t / 45 : wet ? 0 : t / 1500;
  pct0 = pct;
  const double tst = lvg(lv_tst); if (tst > 0) { for (double &x : b_ice) x = clamp(tst, 0, 1); lvs(lv_tst, 0); }
  for (int k = 0; k < N_BOOT; k++) {
    const int s = k < 14 ? k / 7 : 0, p = k % 7;
    double air; bool cmd;
    const double tail = std::fmax(side[0], side[1]);                                         // all tail boots hang on both sides
    if (k < 14) { cmd = boot_cmd[s] >> (p < 6 ? boot_pos(s, p) : 6 + s) & 1u; air = p == 4 || p == 5 ? tail : side[s]; }
    else { const unsigned b = 1u << (19 - k); cmd = (boot_cmd[0] | boot_cmd[1]) & b; air = tail; }   // lower fin with position 6, upper fin with position 5
    const double full = cmd ? clamp((air - 1) / 12, 0, 1) : 0;
    b_inf[k] = b_inf[k] < full ? std::fmin(full, b_inf[k] + full * t / 1.5) : std::fmax(full, b_inf[k] - t / 2.0);
    if (b_inf[k] < 0.05) b_up[k] = false;
    if (b_inf[k] > 0.45 && !b_up[k]) {                                                         // the skin stretches: the ice breaks
      b_up[k] = true;
      if (b_ice[k] > 0.05) { b_shed[k] = 1e-6; b_ice[k] = b_ice[k] < 0.15 ? b_ice[k] * 0.8 : 0.10 + 0.05 * (k % 3) * b_ice[k]; }
    }
    if (b_shed[k] > 0) { b_shed[k] += t; if (b_shed[k] >= 1) b_shed[k] = 0; }
    b_ice[k] = clamp(b_ice[k] + grow * (p == 4 || p == 5 || k >= 14 ? 1.25 : p == 0 ? 1.1 : 1.0) - melt, 0, 1);
    const double v[3] = {b_inf[k], b_ice[k], b_shed[k]}; const int id[3] = {lv_inf[k], lv_ice[k], lv_sh[k]};
    for (int j = 0; j < 3; j++) if (std::fabs(v[j] - out[j][k]) > 0.002 || (v[j] != out[j][k] && (v[j] == 0 || v[j] == full))) lvs(id[j], out[j][k] = v[j]);
  }
}

constexpr int N_WIN = 5; constexpr double WIN_THR = 20;
static double win_t[N_WIN] = {1e9}, win_ice[N_WIN], win_fog[N_WIN], win_e = -1;
static void windows(double t, bool airborne, const Ice &c, bool warm_up) {
  static const char *const NM[N_WIN] = {"WL", "WR", "SLF", "SLA", "SR"};
  static int id[3][N_WIN], lv_set[2] = {-1, -1}; static double out[3][N_WIN], pct0 = 0;
  const double pct = clamp(a_icepct.get(), 0, 1), env = airborne ? S.tat : S.oat, fd = S.ai.fd_t;
  auto e_sat = [](double c) { return 6.112 * std::exp(17.62 * c / (243.12 + c)); };          // hPa
  const bool wet = a_cloud.get() > 0.5 || falling(), flow = S.ai.packs;
  const double e_out = e_sat(S.oat - (wet ? 0.5 : 6)), e_tgt = e_out + (flow || S.wa.doors_open ? 0.5 : 1.5);
  if (lv_set[0] < 0) {
    lv_set[0] = lv("DH8D_WIN_ICE_SET"); lv_set[1] = lv("DH8D_WIN_FOG_SET"); for (int i : lv_set) lvs(i, 0);   // > 0: that much on every pane once (checks)
    const char *const K[3] = {"T", "ICE", "FOG"}; char n[32];
    for (int k = 0; k < 3; k++) for (int i = 0; i < N_WIN; i++) { std::snprintf(n, sizeof n, "DH8D_WIN_%s_%s", K[k], NM[i]); id[k][i] = lv(n); out[k][i] = -1e9; }
    for (int i = 0; i < N_WIN; i++) { win_t[i] = env + 0.15 * (fd - env); win_ice[i] = pct; }
    pct0 = pct; win_e = e_tgt;
  }
  win_e = lag(win_e, e_tgt, flow ? 200 : 900, t);
  const double l = std::log(std::fmax(win_e, 0.01) / 6.112), dew = 243.12 * l / (17.62 - l), grow = std::fmax(0, pct - pct0);
  pct0 = pct;
  const double heat[N_WIN] = {c.wshld[0] ? warm_up ? 62.0 : 80.0 : 0, c.wshld[1] ? warm_up ? 62.0 : 80.0 : 0, c.side_wdo ? 60.0 : 0, 0, 0};
  for (int i = 0; i < N_WIN; i++) {
    const double base = env + 0.15 * (fd - env);
    win_t[i] = lag(win_t[i], heat[i] > 0 ? std::fmax(base, std::fmin(40, base + heat[i])) : base, heat[i] > 0 ? 60 : i < 2 ? 150 : 300, t);
    const double to = env + 0.55 * (win_t[i] - env), ti = win_t[i] + 0.45 * (fd - win_t[i]);   // outer / inner face
    if (to > 1) win_ice[i] -= t / 40 * clamp(to / 6, 0.2, 1);
    else if (wet && to <= 0) win_ice[i] += std::fmax(airborne ? t / 240 * clamp((env + 25) / 20, 0.15, 1) : t / 1200, grow);   // little liquid water left in very cold cloud
    else if (airborne && !wet) win_ice[i] -= t / 1200;                                          // dry air takes it off slowly
    win_ice[i] = clamp(win_ice[i], 0, 1);
    const double f = clamp((dew - ti) / 6, 0, 1);
    win_fog[i] = win_fog[i] < f ? std::fmin(f, win_fog[i] + t / 120) : std::fmax(f, win_fog[i] - t / (flow || heat[i] > 0 ? 40 : 200));
    for (int j = 0; j < 2; j++) { const double s = lvg(lv_set[j]); if (s > 0) (j ? win_fog : win_ice)[i] = clamp(s, 0, 1); }
    const double v[3] = {win_t[i], win_ice[i], win_fog[i]};
    for (int k = 0; k < 3; k++) if (std::fabs(v[k] - out[k][i]) > (k ? 0.003 : 0.2) || (k && v[k] != out[k][i] && (v[k] == 0 || v[k] == 1))) lvs(id[k][i], out[k][i] = v[k]);
  }
  for (int i : lv_set) if (lvg(i) > 0) lvs(i, 0);
}

static double pane_cold_t[2];
static void update() {
  Ice &c = S.ic;
  const double t = dt();
  const bool acs[2] = {S.el.v_ac_l > 100, S.el.v_ac_r > 100};
  const bool ac = acs[0] || acs[1], dc = S.el.dc_any();
  const bool airborne = !S.on_ground;

  double psi_src[2];
  const double pamb = isa_psi(a_palt_i.get()), pin = pamb * std::pow(1 + 0.2 * S.mach * S.mach, 3.5);
  for (int i = 0; i < 2; i++) {
    if (S.en.nh[i] >= 80) hp_port[i] = false; else if (S.en.nh[i] < 77) hp_port[i] = true;
    const double x = clamp((S.en.nh[i] - 45) / 55, 0, 1);
    const double src = S.en.running[i] ? std::fmax(0, pin * (1 + 8.64 * std::pow(x, 1.554)) - pamb) : 0;
    psi_src[i] = std::fmin(src, 18.0 + (hp_port[i] ? 0.9 : 0.0));
  }
  const bool iso = on(BOOT_AIR_ISO);
  { static int lv_isov = -1; if (lv_isov < 0) lv_isov = lv("DH8D_BOOT_ISO_VALVE"); lvs(lv_isov, iso ? 1 : 0); }   // 1 = isolation valve closed
  const bool leak[2] = {lvg(lv_leak[0]) > 0.5 || lvg(lv_fafd) > 0.5, lvg(lv_leak[1]) > 0.5};   // generic boot failure = #1 side leak
  double side[2];
  if (!iso) { const double p = std::fmax(psi_src[0], psi_src[1]) * (leak[0] || leak[1] ? 0.45 : 1.0); side[0] = side[1] = p; }
  else for (int i = 0; i < 2; i++) side[i] = psi_src[i] * (leak[i] ? 0.2 : 1.0);
  double (&frz)[6] = boot_frz; double (&frd)[2] = drain_frz;
  { static const int HT[6] = {CB_BOOT_HTR12, CB_BOOT_HTR34, CB_BOOT_HTR12, CB_BOOT_HTR34, CB_BOOT_HTR5, CB_BOOT_HTR6}, DR[2] = {CB_BOOT_DRN_L, CB_BOOT_DRN_R};
    const bool cold = airborne && S.tat < 0;
    for (int k = 0; k < 6; k++) frz[k] = cold && cb_off(HT[k]) ? std::fmin(1, frz[k] + t / 600) : std::fmax(0, frz[k] - t / 120);
    for (int k = 0; k < 2; k++) { frd[k] = cold && cb_off(DR[k]) ? std::fmin(1, frd[k] + t / 900) : std::fmax(0, frd[k] - t / 120); if (frd[k] >= 1) side[k] = 0; } }
  const bool afc = !cb_off(CB_DEICE_CONT_LM, CB_DEICE_CONT_LE, CB_DEICE_CONT_RM);
  const bool air = side[0] > 1 || side[1] > 1;
  const int mode = (int)std::lround(ctl(AF_MODE));
  const int man = (int)std::lround(ctl(AF_MAN));              // OFF / positions 1..6 (as many as the knob has)
  unsigned mask = 0;
  const bool timer_fail = lvg(lv_timer) > 0.5 || !afc;
  static double man10 = 0; man10 = mode == 3 && dc ? man10 + t : 0;
  if (man10 >= 9.5) for (int i = 0; i < 2; i++) if (std::lround(lvg(lv_leak[i])) == 2) lvs(lv_leak[i], 0);
  const bool man_off = man < 1 || man > 6;
  c.af_on = (mode == 1 || mode == 2) && dc;                   // automatic sequence (SLOW / FAST)
  bool &homing = af_homing;                                 // turned to OFF during the inflations: the timer still finishes the round
  if (dc && !timer_fail && man_off && (c.af_on || (homing && mode == 0))) {
    af_t += t;
    if (c.af_on) af_t = std::fmod(af_t, mode == 2 ? 36.0 + 24 : 36.0 + 144);
    c.af_phase = af_t < 36 ? 1 + (int)(af_t / 6) : 0;
    if (c.af_phase) mask = 1u << (c.af_phase - 1);
    homing = c.af_phase != 0;
  } else {
    af_t = 0; homing = false; c.af_phase = 0;
    if ((mode == 3 || mode == 0) && !man_off && dc && afc && !cb_off(CB_BOOT_MAN)) mask = 1u << (man - 1);   // inflated while the knob rests on the position
  }
  for (int k = 0; k < 6; k++) if (frz[k] >= 1) mask &= ~(1u << k);
  if (mask & 0x10) mask |= 0x40;                              // L engine intake boot with position 5 (inboard tail)
  if (mask & 0x20) mask |= 0x80;                              // R engine intake boot with position 6 (outboard tail)
  if (!air) mask = 0;                                         // boots need compressor air
  c.boot_mask = mask;
  static double flat_t[2]; static bool flat_c[2];
  for (int i = 0; i < 2; i++) SX.deice_psi[i] = lag(SX.deice_psi[i], side[i] * (mask ? 0.95 : 1.0), 0.8, t);   // dial = supply pressure, sags a little while a pair inflates (size estimated)
  const double tail_psi = std::fmax(SX.deice_psi[0], SX.deice_psi[1]);     // the tail boots are cross-connected: either side inflates them
  for (int i = 0; i < 2; i++) {
    lvs(lv_bpsi2[i], cb_off(i ? CB_BOOT_IND2 : CB_BOOT_IND1) ? 0 : SX.deice_psi[i]);
    // supply below 15 psi with an engine feeding this side: caution after 3 s, whatever is selected
    lowp_t[i] = (S.en.running[i] || (!iso && S.en.running[1 - i])) && SX.deice_psi[i] < 15 ? lowp_t[i] + t : 0;
    // engines stopped = no supply either: the light is on (parked on ground power, boots OFF) and goes out when an engine delivers
    // 15 psi. On from the stopped compressor (NH 14, where ENG FUEL PRESS comes on: estimate, so it adds no chime of its own)
    const bool still = !S.en.running[i] && S.en.nh[i] <= 14 && (iso || (!S.en.running[1 - i] && S.en.nh[1 - i] <= 14));
    no_air[i] = side[i] < 15 && (no_air[i] || still);
    // a side's lights: WING 1..4, TAIL 5..6 and its own engine intake boot light; lit by boot pressure (15 psi) on DC
    const unsigned side_bits = i ? 0xBFu : 0x7Fu, tail_bits = 0x30u;
    unsigned lit = !dc ? 0 : mask & side_bits & ((SX.deice_psi[i] >= 15 ? ~tail_bits : 0u) | (tail_psi >= 15 ? tail_bits : 0u));
    boot_cmd[i] = mask & side_bits;
    {
      static int lv_fb[2] = {-1, -1}; if (lv_fb[i] < 0) lv_fb[i] = lv(i ? "DH8D_FAIL_BOOT_R" : "DH8D_FAIL_BOOT_L");
      const int b = (int)std::lround(lvg(lv_fb[i])); const unsigned flat = b >= 1 && b <= 6 ? 1u << (b - 1) : b == 7 ? 1u << (6 + i) : 0;
      // a boot that gets no pressure 3 s after its valve opened: DEICE PRESS until the boots are out of use or the boot works again
      flat_t[i] = boot_cmd[i] & flat ? flat_t[i] + t : 0;
      if (flat_t[i] > 3) flat_c[i] = true;
      if (!flat || (!mask && !c.af_on)) flat_c[i] = false;
      lit &= ~flat; boot_cmd[i] &= ~flat;
    }
    if (WS.test_advsy && dc) lit = side_bits;
    lvs(lv_lit[i], lit);
    for (int p = 0; p < 6; p++) lvs(lv_blt[i][p], boot_lamp(lit >> boot_pos(i, p) & 1u));   // lamps by their place on the panel
    lvs(lv_blt_int[i], boot_lamp(lit >> (6 + i) & 1u));
  }
  c.boot_psi = tail_psi;
  SX.deice_press = dc && (lowp_t[0] > 3 || lowp_t[1] > 3 || no_air[0] || no_air[1] || flat_c[0] || flat_c[1]);
  SX.deice_timer = dc && c.af_on && timer_fail;
  lvs(lv_boot, mask); lvs(lv_bpsi, c.boot_psi);

  // ---------------------------------------------------------------- props (side AC bus, propeller above 400 rpm)
  c.prop_on = on(PROP_DEICE) && ac;
  c.prop_heat[0] = c.prop_heat[1] = false;
  {                                                              // hook value 2 = controller latch-up: one OFF then ON clears it
    static int lv_latch = -1; if (lv_latch < 0) lv_latch = lv("DH8D_FAIL_PROP_DEICE_LATCH");   // EFB failure list
    if (lvg(lv_latch) > 0.5 && lvg(lv_fpd) < 0.5) { lvs(lv_fpd, 2); lvs(lv_latch, 0); }
    if (on(PROP_DEICE) && !was_on && lvg(lv_fpd) > 1.5 && lvg(lv_fpd) < 2.5) lvs(lv_fpd, 0);
    was_on = on(PROP_DEICE);
    // hook value 3 = latch-up that only a reset of both PROP DEICE CONT breakers together clears
    if (dc && !eqp(EQ_PDEICE_CONT) && lvg(lv_fpd) > 2.5) lvs(lv_fpd, 0);
  }
  const bool pd_cont = eqp(EQ_PDEICE_CONT);
  bool prop_fault = on(PROP_DEICE) && (lvg(lv_fpd) > 0.5 || !pd_cont);       // generic failure: timer / controller
  if (on(PROP_DEICE)) for (int i = 0; i < 2; i++) prop_fault |= lvg(lv_pdf[i]) > 0.5 || (airborne && (S.en.np[i] < 400 || !acs[i]));
  // PROPS TEST: #1 then #2 for 5 s each whatever the temperature; the selector released early ends it; 30 s before the next one (blade elements)
  {
    const bool tsw = lvg(lv_ptest) > 0.5;
    ptest_lock = std::fmax(0, ptest_lock - t);
    if (tsw && !ptest_prev && ptest_t < 0 && ptest_lock <= 0 && ac && pd_cont) ptest_t = 0;
    ptest_prev = tsw;
    if (ptest_t >= 0) { ptest_t += t; if (ptest_t >= 10 || !tsw || !ac) { ptest_t = -1; ptest_lock = 30; } }
  }
  if (ptest_t >= 0) {
    const int p = ptest_t < 5 ? 0 : 1;
    if (S.en.np[p] >= 400 && acs[p] && lvg(lv_pdf[p]) < 0.5) c.prop_heat[p] = true;
    prop_t = 0;
  } else if (c.prop_on && S.tat <= 5) {
    // one cycle: propeller 1 for `on` s, propeller 2 for `on` s, pause up to on + off s. The band is chosen by the TAT at the start of each cycle
    struct Band { double above, on, off; };                      // TAT above this (C), heating time, time off of each propeller (s)
    static const Band PB[5] = {{-7, 12, 78}, {-12, 45, 80}, {-17, 74, 76}, {-22, 84, 96}, {-999, 92, 108}};
    int &band = prop_band;
    const double cyc = PB[band].on + PB[band].off;
    if (prop_t <= 0 || prop_t >= cyc) {
      prop_t = prop_t >= cyc ? prop_t - cyc : 0;
      for (band = 0; band < 4 && S.tat <= PB[band].above; ) band++;
    }
    prop_t += t;
    const int p = prop_t < PB[band].on ? 0 : prop_t < 2 * PB[band].on ? 1 : -1;
    if (p >= 0 && S.en.np[p] >= 400 && acs[p] && lvg(lv_pdf[p]) < 0.5 && lvg(lv_fpd) < 0.5 && pd_cont) c.prop_heat[p] = true;
  } else prop_t = 0;
  SX.prop_deice = dc && prop_fault;
  for (int i = 0; i < 2; i++) { lvs(lv_prop_ht[i], c.prop_heat[i] ? 1 : 0); lvs(lv_props_lt[i], adv_lamp(c.prop_heat[i])); }
  // ED oil temperature green arc + OIL TEMP below 65 C with prop de-ice in flight
  {
    const bool prop_sel = on(PROP_DEICE) || lvg(lv_ptest) > 0.5;
    lvs(lv_grn_lo, !prop_sel ? 0 : airborne ? 65 : 55);
    for (int i = 0; i < 2; i++) {
      if (S.on_ground && S.en.pla[i] > 80) to_t[i] = 0; else to_t[i] = std::fmin(to_t[i] + t, 1e6);   // take-off power set
      const double ot = S.en.oil_t[i];
      c.oil_t_low[i] = c.prop_on && airborne && S.en.running[i] && (ot < 55 || (ot < 65 && to_t[i] > 180));
    }
  }

  // ---------------------------------------------------------------- intakes, probes, windows
  for (int i = 0; i < 2; i++) {
    const bool sel = on(i ? INTAKE2 : INTAKE1);
    if (dc && !cb_off(i ? CB_BYPASS2 : CB_BYPASS1)) door[i] = approach(door[i], sel ? 1 : 0, 1.0 / 37.5, t);   // 35..40 s stop to stop
    lvs(lv_door[i], door[i]);
    lvs(lv_closed_lt[i], adv_lamp(dc && door[i] < 0.01));         // CLOSED legend
    // adapter heater: door open, engine oil pressure in its normal range, outside air below +15 C; side AC VAR bus
    const bool want = sel && door[i] > 0.99 && S.en.running[i] && S.en.oil_p[i] >= 44 && S.oat < 15;
    c.intake_htr[i] = want && acs[i] && lvg(lv_adpt[i]) < 0.5;
    SX.intake_open[i] = dc && door[i] > 0.99;
    SX.eng_adpt_heat[i] = dc && want && !c.intake_htr[i];
    lamp(i ? INTAKE2 : INTAKE1, SX.intake_open[i] ? 1 : 0);      // OPN
    lamp2(i ? INTAKE2 : INTAKE1, dc && c.intake_htr[i] ? 1 : 0); // HTR
  }
  for (int i = 0; i < 2; i++) c.pitot_on[i] = on(i ? PITOT2 : PITOT1) && acs[i] && lvg(lv_pit[i]) < 0.5;
  c.pitot_on[2] = on(PITOT_STBY) && S.el.v_r_ess > 18 && lvg(lv_pit[2]) < 0.5;   // right essential bus
  for (int i = 0; i < 3; i++) SX.pitot_heat[i] = dc && !c.pitot_on[i];
  c.aoa_heat = ac;
  // one WINDSHIELD HEAT selector: it heats both panes
  // selector stops in rotation order: 0 OFF, 1 WARM UP, 2 NORM; below wl / wr = 0 OFF, 1 NORM, 2 WARM UP
  const int ws_raw = (int)std::lround(ctl(WSHLD_L));
  const int wl = ws_raw == 1 ? 2 : ws_raw == 2 ? 1 : 0, wr = wl;
  const bool ws_ctrl_fail = lvg(lv_wsc) > 0.5;
  // power (115 V AC) and control breaker of each pane; a controller without power = WSHLD CTRL (estimate)
  const bool wcoff[2] = {cb_off(CB_WSHLD_CONT_L), cb_off(CB_WSHLD_CONT_R)};
  c.wshld[0] = wl > 0 && acs[0] && !ws_ctrl_fail && !wcoff[0] && !cb_off(CB_WSHLD_L);
  c.wshld[1] = wr > 0 && (wr == 2 ? acs[0] : acs[1]) && !ws_ctrl_fail && !wcoff[1] && !cb_off(CB_WSHLD_R);
  ws_hot_t = ((wl == 1 && c.wshld[0]) || (wr == 1 && c.wshld[1])) && S.oat > 20 ? ws_hot_t + t : 0;
  if ((lvg(lv_wsh) > 0.5 || ws_hot_t > 120) && wl == 1 && (c.wshld[0] || c.wshld[1])) ws_hot_latch = true;
  if (wl != 1) ws_hot_latch = false;                                  // left NORM (OFF or WARM UP): overheat sensor resets
  if (ws_hot_latch && wl == 1) c.wshld[0] = c.wshld[1] = false; // overheat cut-out at full power
  SX.wshld_hot = dc && ws_hot_latch;
  // a pane still below its threshold temperature 5 min after the selection is a control fault as well (the overheat cut-out has its own light)
  double (&cold_t)[2] = pane_cold_t; bool cold = false;
  for (int i = 0; i < 2; i++) { cold_t[i] = wl == 0 || ws_hot_latch || win_t[i] >= WIN_THR ? 0 : cold_t[i] + t; cold |= cold_t[i] > 300; }
  SX.wshld_ctrl = dc && (ws_ctrl_fail || wcoff[0] || wcoff[1] || cold) && (wl > 0 || wr > 0);
  c.side_wdo = on(SIDE_WDO) && acs[1] && !cb_off(CB_SIDEWDO_HT) && !cb_off(CB_SIDEWDO_CONT);
  SX.side_wdo_hot = dc && c.side_wdo && lvg(lv_swh) > 0.5;
  { static int lv_swo = -1; if (lv_swo < 0) lv_swo = lv("DH8D_SIDE_WDO_HEAT"); lvs(lv_swo, c.side_wdo ? 1 : 0); }   // heater powered
  { static int lv_wso = -1; if (lv_wso < 0) lv_wso = lv("DH8D_WSHLD_HEAT"); lvs(lv_wso, (c.wshld[0] ? 1 : 0) + (c.wshld[1] ? 2 : 0)); }   // heated panes, 1 left, 2 right
  windows(t, airborne, c, wl == 2);
  c.ref_spd = on(REF_SPD) && dc;

  // ---------------------------------------------------------------- wipers
  // WIPER selector PARK / OFF / LOW / HIGH : OFF stops the blades where they are, PARK (held) drives them on
  // to the parked position at low speed and leaves them there. Crank motion profile, ALTN PILOT WIPER = pilot's
  // wiper in high speed independent of the selector.
  const Ctl wsw[2] = {WIPER_L, WIPER_R};
  const bool wpw[2] = {cbp(CB_WIPER_L), cbp(CB_WIPER_R)};     // each motor on its breaker (secondary buses)
  const bool altn = lvg(lv_altn) > 0.5 && wpw[0];
  const bool sel_ok = lvg(lv_fwsel) < 0.5;                     // WIPER selector failed: the selector drives nothing
  lvs(lv_altn_lt, altn ? 1 : 0);
  for (int i = 0; i < 2; i++) {
    const bool alt_i = i == 0 && altn;
    const bool run = (on(wsw[i]) && wpw[i] && sel_ok) || alt_i;
    const bool park = !run && lvg(lv_wpark) > 0.5 && wpw[i] && sel_ok && wiper_ph[i] > 0.001;
    if (run || park) {
      const double rate = run && (alt_i || lvg(lv_wspd) > 1.5) ? 1.9 : 1.2;   // sweep cycles per second: HIGH / LOW (PARK at LOW)
      wiper_ph[i] += t * rate;
      if (!run && wiper_ph[i] >= 1) wiper_ph[i] = 0;
      else wiper_ph[i] = std::fmod(wiper_ph[i], 1.0);
    }
    c.wiper[i] = 0.5 - 0.5 * std::cos(6.283185307179586 * wiper_ph[i]);   // 0 parked .. 1 top of stroke (crank)
    if (c.wiper[i] < 1e-6) c.wiper[i] = 0;
    lvs(lv_wiper[i], c.wiper[i]);
    lvs(lv_snd_wiper[i], run || park ? 1 : 0);
  }

  // ---------------------------------------------------------------- ice detector
  const bool det_fail = lvg(lv_idf) > 0.5 || !ac;
  SX.ice_det_fail = dc && det_fail;
  c.ice_det = dc && !det_fail && a_icepct.get() > 0.02;
  lamp(ICE_DET, c.ice_det ? 1 : 0);
  lamp(ICE_DET_TEST, 0);
  lamp(REF_SPD, c.ref_spd ? 1 : 0);

  // ---------------------------------------------------------------- probe icing + generator load
  {
    const bool moist = a_cloud.get() > 0.5 || falling() || a_icepct.get() > 0.02;
    const bool icing = airborne && S.oat <= 5 && moist;
    for (int i = 0; i < 3; i++) {
      probe_ice[i] = c.pitot_on[i] ? std::fmax(0, probe_ice[i] - t / 20) : icing ? std::fmin(1, probe_ice[i] + t / 90) : probe_ice[i];
      lvs(lv_adc_ice[i], probe_ice[i]);
      const double shut = clamp((probe_ice[i] - 0.3) / 0.7, 0, 1);
      SX.adc_ias[i] = walk::pitot(i) ? 0 : S.ias * std::sqrt(1 - shut);
    }
    for (int i = 0; i < 2; i++) {
      vane_ice[i] = acs[i] && !cb_off(i ? CB_VANE2_HT : CB_VANE1_HT) ? std::fmax(0, vane_ice[i] - t / 20) : icing ? std::fmin(1, vane_ice[i] + t / 90) : vane_ice[i];
      lvs(lv_aoa_ice[i], vane_ice[i]);
      const double load = i ? S.el.load_ac2 : S.el.load_ac1;
      lvs(lv_shp[i], acs[i] ? clamp(load, 0, 1.5) * 20.0 / 0.746 / 0.85 : 0);
    }
  }

  boots_outside(t, airborne, side);

  double &man_shed_t = boot_shed_t;
  man_shed_t = mask && !c.af_on ? 60 : std::fmax(0, man_shed_t - t);
  const bool boots_work = c.boot_psi >= 12 && ((c.af_on && !timer_fail) || man_shed_t > 0);
  const int sd = boots_work ? 1 : 0, pd = c.prop_on && !prop_fault ? 1 : 0;
  if (sd != last_sd) { if ((a_sdeice.get() > 0.5) != (sd == 1)) kev("TOGGLE_STRUCTURAL_DEICE"); last_sd = sd; }
  if (pd != last_pd) { if ((a_pdeice.get() > 0.5) != (pd == 1)) kev("TOGGLE_PROPELLER_DEICE"); last_pd = pd; }
  kev_once("PITOT_HEAT_SET", c.pitot_on[0] || c.pitot_on[1] ? 1 : 0, k_pitot);
  kev_once("WINDSHIELD_DEICE_SET", c.wshld[0] || c.wshld[1] ? 1 : 0, k_ws);
  kev_once("ANTI_ICE_SET_ENG1", door[0] > 0.5 ? 1 : 0, k_eai1);   // bypass door open = engine ice protection
  kev_once("ANTI_ICE_SET_ENG2", door[1] > 0.5 ? 1 : 0, k_eai2);
}

// ---- state slots (keep.h)
DH8D_KEEP(ice) {
  KEEP(boot_frz, drain_frz, af_homing, prop_band, boot_shed_t);
  KEEP(no_air, af_t, prop_t, wiper_ph, lowp_t, ws_hot_t, door, last_sd, last_pd, ptest_t, ptest_lock, ws_hot_latch, ptest_prev, hp_port, to_t, was_on);
  if (k.here()) { KEEP(probe_ice, vane_ice, boot_cmd, b_inf, b_ice, b_shed, b_up, win_t, win_ice, win_fog, win_e, pane_cold_t); }
}
// ---- end of state slots

}  // namespace dh8d

DH8D_SYSTEM(ice, ::dh8d::O_ICE, ::dh8d::init, ::dh8d::update)
