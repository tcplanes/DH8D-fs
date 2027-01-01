#include "cb.h"
#include "keep.h"
#include "dh8d.h"
#include "sys.h"
#include "afcs.h"
#include "nav.h"
#include "rawin.h"
#include "hwbtn.h"
#include "pwr.h"
#include "warn.h"
#include <cstdio>
#include <cstring>

namespace dh8 { namespace avx { namespace fms { int vnav_alert_flags(int fms); } } }
namespace dh8d {
// remembered between frames and stored with a state (end of the file)
static double alt_still_t = 0; static int alt_phase = 0;
namespace gfx { double vmo_kias(double alt); }   // dh8d_pfd.cpp
double baro_ft(double from, double to);          // airdata.cpp: change of the indicated altitude with the setting, ft

Fma FMA;
ApServo SRV;

static AV a_ap{"AUTOPILOT MASTER", "bool", 0}, a_yd{"AUTOPILOT YAW DAMPER", "bool", 0};
static AV a_hbug{"AUTOPILOT HEADING LOCK DIR", "degrees", 0}, a_altv{"AUTOPILOT ALTITUDE LOCK VAR", "feet", 0};
static AV a_obs[2] = {{"NAV OBS", "degrees", 1}, {"NAV OBS", "degrees", 2}};
static AV a_kohl[2] = {{"KOHLSMAN SETTING MB", "millibars", 1}, {"KOHLSMAN SETTING MB", "millibars", 2}};
static AV a_gpsnav{"GPS DRIVES NAV1", "bool", 0};
static AV a_tas{"AIRSPEED TRUE", "knots", 0}, a_flap{"TRAILING EDGE FLAPS LEFT ANGLE", "degrees", 0};
static AV a_trim{"ELEVATOR TRIM PCT", "percent over 100", 0};

// yoke and power lever buttons (read raw)
static RawKey k_vnav{"DH8D_FG_VNAV"}, k_tcs[2] = {{"DH8D_TCS1"}, {"DH8D_TCS2"}}, k_disc[2] = {{"DH8D_AP_DISC1"}, {"DH8D_AP_DISC2"}};
static RawKey k_toga2{"DH8D_TOGA2"};
// tunables for the sim session (L:vars, default 1): inner loop gains
static RawKey g_pitch{"DH8D_AFCS_GAIN_PITCH", -2, 0, 0, 0, 1}, g_roll{"DH8D_AFCS_GAIN_ROLL", -2, 0, 0, 0, 1};

static int lv_lat = -1, lv_vert = -1, lv_lat_arm = -1, lv_vert_arm = -1, lv_apeng = -1, lv_ydeng = -1, lv_disc = -1;
static int lv_fdp = -1, lv_fdb = -1, lv_snd_disc = -1, lv_snd_alt = -1, lv_altalert = -1;

// ---- guidance state
static int lat = L_NONE, vert = V_NONE, lat_arm = 0, vert_arm = 0;
static bool lat_acq = false, vert_acq = false;
static double hold_hdg = 0, hold_roll = 0, pitch_ref = 0, ias_ref = 180, vs_ref = 0, alt_ref = 0;
static double wl_t = 0, acq_t = 0, vacq_t = 0, dev_int = 0, cap_k = 5;
static double gsdev_prev = 0, dgs = 0;
static double ias_prev = -1, ias_rate = 0;
static double fd_p = 0, fd_b = 0;          // FD command (smoothed)
// In PITCH HOLD the bar goes to the wheel's pitch at once (fd_p); the pitch the servos fly (ap_p) follows it within the load
// factor limit. In every other mode both are the same.
static double ap_p = 0, ap_lag = 0;        // ap_lag: deg the aircraft trails a moving ap_p in the steady state (rate / gain of the pitch loop)
static int vert_was = 0;
static double alpha_f = 2, vs_int = NAN;
enum : unsigned { B_IAS = 1, B_ALT = 2, B_ATT = 4, B_HDG = 8, B_VS = 16, B_CP = 32 };
static unsigned bad = 0;
static bool fgm[2] = {false, false};       // flight guidance module 1 / 2 powered and working
static bool sens_ok = true;                // both air data computers and both AHRS valid and in agreement (AP / YD need it)
static bool gs_seen = false;
static double sig_lost[2] = {0, 0}, gs_lost[2] = {0, 0};   // s without a VOR / LOC / glideslope signal, per receiver
// ---- AP state
static bool ap = false, ap_ms_last = false;
static double aural_t = 0;                 // time left of the disengagement tone (1e9 = until AP DIS)
static double ie = 0, ir = 0;              // inner loop integrators (elevator / aileron)
static double q_dps = 0, p_dps = 0, p_last = NAN, b_last = NAN;
static double trim_set = NAN, trim_t = -10; static int trim_bad = 0;
static double flap_last = NAN, air_t = 0;
static int alt_alert = 0; static double alt_sel_last = NAN;
static double altsel_hold = 0;
// ---- messages
static int dis_msg = 0; static bool dis_flash = false; static double dis_msg_t = 0;   // AP / YD DISENGAGED: flashing until AP DIS, then 5 s steady
static int en_msg = 0; static double en_t = 0;          // AP INHIBIT / YD INHIBIT, 5 s
static int fail_msg = 0; static double fail_t = 0;      // AP/YD FAIL / AP FAIL: from the refused engagement until the failure is gone
static const int FD_ORD[7] = {AM_FD_ATT_INVLD, AM_FD_ADC_INVLD, AM_FD_HDG_INVLD, AM_FD_NAV_INVLD, AM_FD_MODE_INHIBIT, AM_CHECK_NAV_SRC, AM_ALT_OFF};
static double fd_age[7] = {-1, -1, -1, -1, -1, -1, -1}, fd_wt = 0; static int fd_wmsg = 0;
static int du_msg = 0; static double du_t = 0;          // CAT 2 FAIL / DUAL OFF after a cancelled dual FD, until a new mode
static double yd_pos = 0; static bool yd_stuck = false; // yaw damper actuator (deg of rudder), left where it was by an AFCS failure
// mistrim monitor (see the outputs section): servo effort per axis (0 pitch, 1 roll), time over the limit, direction, latched
// message, time since it appeared (flash 5 s), trim position of the previous frame (pitch offload check)
static double mis_ef[2] = {0, 0}, mis_t[2] = {0, 0}, mis_shown_t = 0, mis_trim_last = NAN, mis_ff = 0;   // mis_ff: roll feed-forward
static int mis_dir[2] = {0, 0}, mis_on[2] = {0, 0}, mis_last = 0;
static int gf_last = 0; static double gf_t = 0;
static char fma_key[2][20]; static double fma_new[2] = {0, 0}, fma_pwr_t = 0;
static int lv_msg = -1;   // L:DH8D_AFCS_MSG: AfcsMsg code, negative = flashing
static int lv_f_ctrl = -1, lv_f_vs = -1, lv_f_ydc = -1;
static int lv_trim_inh = -1;   // L:DH8D_PTRIM_INH1 (fcs.cpp): 1 = no elevator trim command reaches the actuator
static int lv_f_afcs = -1, lv_f_aptrim = -1, lv_f_autotrim = -1, lv_f_cat2 = -1, lv_xdev = -1, lv_cat2 = -1;
static bool dual_was = false; static double xdev_t[2] = {0, 0}, mism_t[2] = {0, 0};

static double wrap360(double a) { a = std::fmod(a, 360); return a < 0 ? a + 360 : a; }
static double wrap180(double a) { a = wrap360(a); return a > 180 ? a - 360 : a; }
static bool g_ctrl_inop = false;   // AFCS CONTROLLER INOP: mode keys and pitch wheel of the panel dead (L:DH8D_FAIL_AFCS_CTRL_INOP, no power)
static bool pressed(Ctl c) { return g_ctrl_inop ? false : kCtl[c].kind == CK_PB ? changed(c) : edge(c); }
static bool latching(Ctl c) { return kCtl[c].kind == CK_PB; }

static void init() {
  S.ap.hdg_bug = 0; S.ap.alt_sel = 5000; S.ap.vs_tgt = 0; S.ap.ias_tgt = 180;
  S.di.pfd_fmt[0] = S.di.pfd_fmt[1] = 1; S.di.mfd_fmt[0] = S.di.mfd_fmt[1] = 1;
  S.di.range[0] = S.di.range[1] = 2; S.di.arc[0] = S.di.arc[1] = true; S.di.nd_ils[0] = S.di.nd_ils[1] = false; S.di.wx[0] = S.di.wx[1] = true;
  S.ap.nav_src[0] = 0; S.ap.nav_src[1] = 1;
  lv_lat = lv("DH8D_FMA_LAT"); lv_vert = lv("DH8D_FMA_VERT"); lv_lat_arm = lv("DH8D_FMA_LAT_ARM"); lv_vert_arm = lv("DH8D_FMA_VERT_ARM");
  lv_apeng = lv("DH8D_AP_ENGAGED"); lv_ydeng = lv("DH8D_YD_ENGAGED"); lv_disc = lv("DH8D_AP_DISC_WARN");
  lv_fdp = lv("DH8D_FD_PITCH"); lv_fdb = lv("DH8D_FD_BANK");
  lv_msg = lv("DH8D_AFCS_MSG");
  lv_trim_inh = lv("DH8D_PTRIM_INH1");
  lv_f_afcs = lv("DH8D_FAIL_AFCS_FAIL"); lv_f_aptrim = lv("DH8D_FAIL_AP_PITCH_TRIM_FAIL"); lv_f_autotrim = lv("DH8D_FAIL_AUTO_TRIM_FAIL");
  lv_f_ctrl = lv("DH8D_FAIL_AFCS_CTRL_INOP"); lv_f_vs = lv("DH8D_FAIL_IVSI_FAIL"); lv_f_ydc = lv("DH8D_FAIL_YD_NOT_CENTERED");
  lv_f_cat2 = lv("DH8D_FAIL_CAT2_FAIL"); lv_xdev = lv("DH8D_AFCS_EXCESS_DEV"); lv_cat2 = lv("DH8D_AFCS_CAT2");
  lv_snd_disc = lv("DH8D_SND_AP_DISC"); lv_snd_alt = lv("DH8D_SND_ALT_ALERT"); lv_altalert = lv("DH8D_ALT_ALERT");
}

// ---- BARO SET knob of the index control panel (per side) ---------------------------------------------------------------
// The module owns the setting (S.ap.baro[s], hPa); MSFS altimeter s + 1 is slaved to it with K:KOHLSMAN_SET and a change
// made behind the panel (sim "B" key, hardware binding) is adopted. One click = 1 hPa, or 0.01 inHg when the side shows
// inches (L:DH8D_BARO_INn). Push = standard setting 1013 hPa / 29.92 in, push again = back to the last QNH.
// K:2 events take the top of the RPN stack as parameter 0 (value) and the one below as parameter 1 (altimeter index).
// If the altimeter does not follow within 0.4 s the other order is sent once, so either reading of the K:2 rule works.
static void baro(int s) {
  static double own[2] = {NAN, NAN}, seen[2] = {NAN, NAN}, sent_t[2] = {-10, -10};
  static int tries[2] = {0, 0}, order[2] = {0, 0}, lv_in[2] = {-2, -2}, lv_out[2] = {-2, -2}, lv_stdo[2] = {-2, -2};
  if (lv_in[s] == -2) {
    lv_in[s] = lv(s ? "DH8D_BARO_IN2" : "DH8D_BARO_IN1"); lv_out[s] = lv(s ? "DH8D_BARO_HPA2" : "DH8D_BARO_HPA1");
    lv_stdo[s] = lv(s ? "DH8D_BARO_STD2" : "DH8D_BARO_STD1");
  }
  const Ctl b = s ? BARO2 : BARO1;
  const double mb = a_kohl[s].get(), t = now();
  const bool sim_ok = mb > 800 && mb < 1100;
  static double k_last[2] = {-1, -1};
  // no value from altimeter 2: start with the setting of altimeter 1
  if (!(own[s] == own[s])) { const double m1 = a_kohl[0].get(); own[s] = sim_ok ? mb : m1 > 800 && m1 < 1100 ? m1 : 1013.25; seen[s] = mb; }
  // adopted from the sim when nothing of ours is in flight
  if (sim_ok && t - sent_t[s] > 1.0 && std::fabs(mb - seen[s]) > 0.02) {
    const double tgt0 = S.ap.baro_std[s] ? 1013.25 : own[s];
    // The simulator's own command "altimeter to the local pressure" (a key, a helper program) must not take the panel out of STD: with STD
    // selected a jump is only kept as the QNH the next push goes back to, and altimeter s + 1 is set to standard again below; a single step
    // (KOHLSMAN_INC / _DEC, a hardware knob) leaves STD like the knob of the panel.
    if (std::fabs(mb - tgt0) > 0.04) {
      static AV a_slp{"SEA LEVEL PRESSURE", "millibars", 0};     // a local pressure close to 1013 is a jump too, not a step
      const double dj = std::fabs(mb - tgt0);
      const bool keep = S.ap.baro_std[s] && (dj > 1.1 || (dj > 0.4 && std::fabs(mb - a_slp.get()) < 0.08));
      static double log_t = -100;
      if (t - log_t > 5) { log_t = t; dh8::log("dh8d: altimeter %d set from outside the panel: %.2f -> %.2f hPa%s", s + 1, seen[s], mb, keep ? " (STD stays, kept as QNH)" : ""); }
      own[s] = mb; if (!keep) S.ap.baro_std[s] = false;
    }
  }
  seen[s] = mb;
  int bm = 1;
  const int n = enc_fast(b, 5, 10, &bm);                         // 1 hPa / 0.01 in per notch, fast 5 / 10
  if (enc_push(b)) S.ap.baro_std[s] = !S.ap.baro_std[s];
  if (n) {
    S.ap.baro_std[s] = false;                                   // turning the knob leaves the standard setting
    if (lvg(lv_in[s]) > 0.5) own[s] = enc_snap(std::round(own[s] / 33.8638866667 * 100), 1, n, bm) / 100 * 33.8638866667;
    else own[s] = enc_snap(std::round(own[s]), 1, n, bm);
    own[s] = clamp(own[s], 745, 1100);                          // 22.00 .. 32.48 in
  }
  const double tgt = S.ap.baro_std[s] ? 1013.25 : own[s];
  const double k16 = std::round(tgt * 16);
  // six tries, then altimeter 2 is left alone until the setting changes (it may not exist; the altitude does not need it,
  // airdata.cpp). Altimeter 1 goes on every 5 s.
  if (k16 != k_last[s]) { k_last[s] = k16; tries[s] = 0; }
  if (std::fabs(mb - k16 / 16) > 0.02 && (s == 0 || tries[s] < 6) && t - sent_t[s] > (tries[s] < 6 ? 0.4 : 5.0)) {
    if (tries[s] > 0 && tries[s] < 6 && sim_ok) order[s] ^= 1;  // not followed: use the other parameter order
    if (order[s] == 0) kev2("KOHLSMAN_SET", s + 1, k16); else kev2("KOHLSMAN_SET", k16, s + 1);
    sent_t[s] = t; tries[s]++;
  } else if (std::fabs(mb - k16 / 16) <= 0.02) tries[s] = 0;
  S.ap.baro[s] = tgt;
  lvs(lv_out[s], tgt); lvs(lv_stdo[s], S.ap.baro_std[s] ? 1 : 0);
}

// ---- ESCP system page keys --------------------------------------------------------------------------------------------------
// Each MFD keeps its own page (S.di.mfd_sys[s]: 0 ELEC, 1 ENG, 2 FUEL, 3 DOORS):
//  - an MFD selected to SYS from any other format shows ELEC;
//  - ELEC / ENG / FUEL / DOORS key: every MFD in SYS at that moment shows that page (both, when both are in SYS);
//  - ALL key: every MFD in SYS steps to its next page (ELEC > ENG > DOORS > FUEL > ELEC), one step per push; it still works
//    when the panel has lost its power, the four page keys do not;
//  - an MFD not in SYS is not touched by the keys;
//  - with no MFD in SYS (other formats or unpowered) a page key shows its page on the ED while it is held, ALL the next page of
//    the ED with every push. A key write without a press stamp (binding) shows it for 3 s.
//    S.di.ed_sys = page on the ED + 1 (0 none), test output L:DH8D_ED_SYSPG (-1 none, 0..3 page).
// The five keys are one shared row: a click writes the key index into L:DH8D_MFD1_SYS and L:DH8D_MFD2_SYS and its press stamp
// L:DH8D_P_MFD_SYS_B<k> (press time, negated on release). A push = a new stamp (so the same key twice, ALL again, or a click inside
// one module frame all count), else a write of L:DH8D_MFDn_SYS (bindings / tests).
// Test outputs: L:DH8D_MFD1_SYSPG / L:DH8D_MFD2_SYSPG = the page of each MFD (0..3), L:DH8D_ESCP_SYSKEY = last key (0..4).
static int all_next(int p) { static const int N[4] = {1, 3, 0, 2}; return p < 0 ? 0 : N[p & 3]; }
static void escp_sys(Disp &d) {
  static int lv_b[5] = {-1, -1, -1, -1, -1}, lv_pg[2] = {-1, -1}, lv_key = -1, pg[2] = {0, 0};
  static double stamp[5] = {0, 0, 0, 0, 0}; static bool was[2] = {false, false};
  if (lv_b[0] < 0) {
    char n[32];
    for (int k = 0; k < 5; k++) { std::snprintf(n, sizeof n, "DH8D_P_MFD_SYS_B%d", k); lv_b[k] = lv(n); stamp[k] = std::fabs(lvg(lv_b[k])); }
    lv_pg[0] = lv("DH8D_MFD1_SYSPG"); lv_pg[1] = lv("DH8D_MFD2_SYSPG"); lv_key = lv("DH8D_ESCP_SYSKEY");
  }
  int key = -1, held = -1; bool by_write = false;
  for (int k = 0; k < 5; k++) { const double raw = lvg(lv_b[k]), ps = std::fabs(raw); if (ps > 0 && ps != stamp[k]) key = k; stamp[k] = ps; if (raw > 0) held = k; }
  if (key < 0 && changed(MFD1_SYS)) { key = (int)clamp(std::lround(ctl(MFD1_SYS)), 0, 4); by_write = true; }
  else if (key < 0 && changed(MFD2_SYS)) { key = (int)clamp(std::lround(ctl(MFD2_SYS)), 0, 4); by_write = true; }
  if (cb_off(CB_ESCP)) { if (key < 4) key = -1; if (held < 4) held = -1; }   // panel without power: only ALL is wired straight to the displays
  if (key >= 0) lvs(lv_key, key);
  for (int s = 0; s < 2; s++) {
    const bool sys = d.mfd_fmt[s] == 3;
    if (sys && !was[s]) pg[s] = 0;   // NAV / ENG / PFD -> SYS: ELEC
    was[s] = sys;
    if (sys && key >= 0) pg[s] = key < 4 ? key : all_next(pg[s]);
    d.mfd_sys[s] = pg[s];
    lvs(lv_pg[s], pg[s]);
  }
  // no MFD in SYS: the page on the ED
  { static int lv_ed = -1, ek = -1, all_pg = -1; static double pulse = 0;
    if (lv_ed < 0) lv_ed = lv("DH8D_ED_SYSPG");
    const bool any_sys = (d.mfd_fmt[0] == 3 && d.mfd_pwr[0]) || (d.mfd_fmt[1] == 3 && d.mfd_pwr[1]);
    if (key == 4 && !any_sys) all_pg = all_next(all_pg);
    if (key >= 0 && by_write) { pulse = 3; ek = key; }
    else pulse = std::fmax(0, pulse - dt());
    const int k = held >= 0 ? held : pulse > 0 ? ek : -1;
    if (k < 0) ek = -1;
    const int page = !any_sys && d.ed_pwr && k >= 0 ? (k < 4 ? k : (int)clamp(all_pg, 0, 3)) : -1;
    d.ed_sys = page + 1;
    lvs(lv_ed, page);
  }
}

// ---- EFIS control panels ------------------------------------------------------------------------------------------------
static double no_data_t[2] = {0, 0};
int efcp_data(int s) { return S.di.data[s & 1]; }
double efcp_no_data(int s) { return no_data_t[s & 1]; }
static void efis(int s, double dt) {
  Disp &d = S.di;
  const Ctl rng = s ? EFCP2_RANGE : EFCP1_RANGE, fmt = s ? EFCP2_FORMAT : EFCP1_FORMAT, src = s ? EFCP2_NAVSRC : EFCP1_NAVSRC;
  d.range[s] = (int)clamp(std::lround(ctl(rng)), 0, 5);   // 10 / 20 / 40 / 80 / 160 / 240 NM
  { static double held[2] = {0, 0}, stamp[2] = {-1, -1}; static bool done[2] = {false, false}, pw[2] = {false, false};
    static int seq[2] = {-1, -1}, lv_p[2] = {-1, -1}, lv_ils[2] = {-1, -1};
    if (lv_p[0] < 0) { lv_p[0] = lv("DH8D_P_EFCP1_FORMAT"); lv_p[1] = lv("DH8D_P_EFCP2_FORMAT"); lv_ils[0] = lv("DH8D_MFD1_NDILS"); lv_ils[1] = lv("DH8D_MFD2_NDILS"); }
    if ((d.mfd_pwr[s] && !pw[s]) || state_load_seq() != seq[s]) { d.arc[s] = true; d.nd_ils[s] = false; }
    static int fmt_l[2] = {-1, -1};
    if ((d.mfd_pwr[s] && !pw[s]) || (d.mfd_fmt[s] == 1 && fmt_l[s] != 1 && fmt_l[s] >= 0)) { d.arc[s] = true; d.data[s] = 0; if (!W2.terr_caution && !W2.terr_warning) { d.wx[s] = true; d.terr[s] = d.terr_auto[s] = false; } }
    fmt_l[s] = d.mfd_fmt[s];
    pw[s] = d.mfd_pwr[s]; seq[s] = state_load_seq();
    const double ps = std::fabs(lvg(lv_p[s]));
    if (stamp[s] < 0) stamp[s] = ps;   // first frame: an old stamp (L:vars outlive a module restart) is no click
    if (on(fmt)) {
      held[s] += dt; stamp[s] = ps;
      if (held[s] >= 1.0 && !done[s]) { d.nd_ils[s] = !d.nd_ils[s]; if (d.nd_ils[s]) d.arc[s] = true; done[s] = true; }
    } else {
      const bool missed = held[s] == 0 && ps > 0 && ps != stamp[s] && !cb_off(s ? CB_EFCP2 : CB_EFCP1);
      if ((held[s] > 0 && !done[s]) || missed) d.arc[s] = !d.arc[s];
      stamp[s] = ps; held[s] = 0; done[s] = false;
    }
    lvs(lv_ils[s], d.nd_ils[s] ? 1 : 0); }
  if (int n = enc(src)) {
    static const int C[4] = {2, 0, 1, 3};
    int i = 0; for (int k = 0; k < 4; k++) if (C[k] == S.ap.nav_src[s]) i = k;
    S.ap.nav_src[s] = C[(int)clamp(i + n, 0, 3)];
  }
  { static const int kL[5] = {4, 3, 2, 1, 0}, kR[5] = {0, 1, 2, 3, 4};
    const int p0 = (int)clamp(std::lround(ctl(s ? EFCP2_BRG1 : EFCP1_BRG1)), 0, 4), p1 = (int)clamp(std::lround(ctl(s ? EFCP2_BRG2 : EFCP1_BRG2)), 0, 4);
    d.brg[s][0] = kL[p0]; d.brg[s][1] = kR[p1]; }
  if (edge(s ? EFCP2_WX : EFCP1_WX)) {
    if (d.wx[s]) d.wx[s] = false;
    else if (d.terr[s]) { d.terr[s] = d.terr_auto[s] = false; d.wx[s] = true; }
    else d.terr[s] = true;
  }
  { static bool prev[2] = {false, false};
    const bool al = W2.terr_caution || W2.terr_warning;
    if (al && !prev[s]) { d.terr_auto[s] = !d.terr[s]; d.terr[s] = true; d.wx[s] = false; }
    if (!al) d.terr_auto[s] = false;
    prev[s] = al; }
  // TCAS key: traffic shown all the time <-> automatic mode (only with an advisory). A dead panel sets the automatic mode; every power-up of panel and
  // display and every aircraft state that is loaded start with the traffic shown
  { static bool live[2] = {false, false}; static int sq[2] = {-1, -1}, l_t[2] = {-1, -1};
    if (l_t[0] < 0) { l_t[0] = lv("DH8D_TCAS_ON1"); l_t[1] = lv("DH8D_TCAS_ON2"); }
    const bool p = !cb_off(s ? CB_EFCP2 : CB_EFCP1) && d.mfd_pwr[s], key = edge(s ? EFCP2_TCAS : EFCP1_TCAS);
    if (p && (!live[s] || state_load_seq() != sq[s])) d.tcas[s] = true;
    else if (key) d.tcas[s] = !d.tcas[s];
    if (!p) d.tcas[s] = false;
    live[s] = p; sq[s] = state_load_seq(); lvs(l_t[s], d.tcas[s] ? 1 : 0); }
  // DATA key: nothing -> 10 nearest navaids -> 10 nearest airports -> both -> nothing; held 1 s: nothing. Without a working FMS the
  // selection does not change and NO DATA flashes for 5 s
  { static double held[2] = {0, 0}; static int l_d[2] = {-1, -1}, l_nd[2] = {-1, -1}; const Ctl dk = s ? EFCP2_DATA : EFCP1_DATA;
    if (l_d[0] < 0) { l_d[0] = lv("DH8D_MFD1_DATA"); l_d[1] = lv("DH8D_MFD2_DATA"); l_nd[0] = lv("DH8D_MFD1_NODATA"); l_nd[1] = lv("DH8D_MFD2_NODATA"); }
    const bool fms = FMSVN[s].on;
    if (edge(dk)) { if (fms) d.data[s] = (d.data[s] + 1) % 4; else no_data_t[s] = 5; }
    held[s] = on(dk) ? held[s] + dt : 0;
    if (held[s] >= 1) d.data[s] = 0;
    no_data_t[s] = fms ? 0 : std::fmax(0, no_data_t[s] - dt);
    lvs(l_d[s], d.data[s]); lvs(l_nd[s], no_data_t[s] > 0 ? 1 : 0); }
  d.pfd_fmt[s] = (int)std::lround(ctl(s ? PFD2_FMT : PFD1_FMT));
  // selector stops clockwise: MFD 1 PFD / NAV / SYS / ENG, MFD 2 ENG / NAV / SYS / PFD -> format 0 PFD, 1 NAV, 2 ENG, 3 SYS
  { static const int kFmt[2][4] = {{0, 1, 3, 2}, {2, 1, 3, 0}};
    const int stop = (int)std::lround(ctl(s ? MFD2_FMT : MFD1_FMT));
    d.mfd_fmt[s] = kFmt[s][stop < 0 ? 0 : stop > 3 ? 3 : stop]; }
  if (s == 1) escp_sys(d);   // after both MFD formats of this frame are known
  d.efis_brt[s] = (int)std::lround(ctl(s ? EFIS_BRT2 : EFIS_BRT1));
  d.mfd_brt[s] = (int)std::lround(ctl(s ? MFD_BRT2 : MFD_BRT1));
  d.wx_brt[s] = (int)std::lround(ctl(s ? WX_BRT2 : WX_BRT1));
  baro(s);
}

// ---- mode changes -------------------------------------------------------------------------------------------------------
static bool is_nav(int m) { return m == L_VOR || m == L_VOR_OS || m == L_VOR_APP || m == L_VOR_APP_OS || m == L_LOC || m == L_BC || m == L_LNAV; }
static bool basic_lat() { return lat == L_NONE || lat == L_WINGS_LEVEL || lat == L_ROLL_HOLD || lat == L_HDG_HOLD || lat == L_GA; }
static void lat_basic() {   // lateral basic mode: banked more than 6 deg = ROLL HOLD at that bank, else wings level
  lat_acq = false; wl_t = 0;
  if (std::fabs(S.bank) > 6) { lat = L_ROLL_HOLD; hold_roll = clamp(S.bank, -45, 45); } else lat = vert == V_GA ? L_GA : L_WINGS_LEVEL;
}
static void set_vert(int v) {
  vert = v; vert_acq = false; vs_int = NAN;
  if (v == V_PITCH) pitch_ref = clamp(S.pitch, -20, 20);
  if (v == V_IAS) ias_ref = std::round(S.ias);
  if (v == V_VS) vs_ref = std::round(S.vs / 100) * 100;
  if (v == V_ALT) alt_ref = std::round(S.alt / 100) * 100;   // ALT pushbutton: present altitude to the nearest 100 ft
  fd_p = ap_p = S.pitch;   // bumpless
}
static void vert_basic() { set_vert(V_PITCH); }
static void modes_clear() { lat = L_NONE; vert = V_NONE; lat_arm = 0; vert_arm = 0; lat_acq = vert_acq = false; }
// STBY, HSI SEL, another air data computer or AHRS: every mode goes; with the AP engaged the basic modes fly on
static void revert() { modes_clear(); if (ap) { lat_basic(); vert_basic(); } }
static void arm_lateral(int m) {
  lat_arm = m; dev_int = 0;
  if (lat != L_HDG_SEL) { lat = L_HDG_SEL; lat_acq = false; }
}
static void drop_nav() {   // lateral navigation mode and what hangs on it
  lat_arm = 0; vert_arm &= ~(VA_GS | VA_VNAV);
  if (vert == V_GS || vert == V_VNAV) vert_basic();
  if (is_nav(lat)) lat_basic();
}

// ---- FD abnormal messages -------------------------------------------------------------------------------------------------
static int fd_slot(int m) { for (int i = 0; i < 7; i++) if (FD_ORD[i] == m) return i; return 0; }
static void fd_fault(int m) { double &a = fd_age[fd_slot(m)]; if (a < 0) a = 0; }     // a mode dropped: yellow until the crew acts
static void fd_reject(int m) { fd_wmsg = m; fd_wt = 5; }
static void fd_clear(int m) { fd_age[fd_slot(m)] = -1; }
static void fd_clear_key(bool vertical) {   // the crew selects a mode: NAV DATA goes with a lateral one, ALT OFF with a vertical one
  for (int i = 0; i < 7; i++) if (FD_ORD[i] != (vertical ? AM_FD_NAV_INVLD : AM_ALT_OFF)) fd_age[i] = -1;
  fd_wt = 0; du_msg = 0;
}
static int data_fault() { return (bad & B_ATT) ? AM_FD_ATT_INVLD : (bad & B_IAS) ? AM_FD_ADC_INVLD : 0; }   // no guidance at all without these

// ---- limits ---------------------------------------------------------------------------------------------------------------
struct RollLim { double bank, rate; };
static RollLim roll_lim(int m, bool acq) {   // deg of bank, deg/s of roll rate of the FD command
  switch (m) {
    case L_HDG_HOLD: return {13, 4};
    case L_HDG_SEL: case L_VOR: return {24, 4};
    case L_VOR_OS: return {30, 4};
    case L_VOR_APP: return acq ? RollLim{30, 7} : RollLim{27, 5.5};
    case L_VOR_APP_OS: return {30, 5.5};
    case L_LOC: case L_BC: return acq ? RollLim{30, 7} : RollLim{24, 5.5};
    case L_LNAV: return {30, 4};
  }
  return {45, 5};
}
static double load_lim(int m, bool acq) {    // g the FD pitch command may ask for
  if (m == V_PITCH || m == V_VNAV || (m == V_GS && acq)) return 0.2;
  return 0.1;
}
static double ias_max() { return std::fmin(290.0, std::ceil(gfx::vmo_kias(S.alt)) - 1); }   // whole knots, always below VMO

// ---- AP and YD engagement ---------------------------------------------------------------------------------------------------
static bool tcs = false, man_trim = false, ga_dn = false, dis_dn = false;
static bool g_afcs_fail = false;
static void yd_set(bool on_) { S.ap.yd = on_; kev("YAW_DAMPER_SET", on_ ? 1 : 0); }
// AP and / or YD off. Automatic: message, red lights and tone until AP DIS; by the crew: message 5 s, tone 1.5 s
static void disengage(bool a_off, bool y_off, bool automatic, const char *why, bool internal = false) {
  a_off = a_off && ap; y_off = y_off && S.ap.yd;
  if (!a_off && !y_off) return;
  dh8::log("dh8d afcs: %s%s off, %s (%s)", a_off ? "AP" : "", y_off ? (a_off ? "/YD" : "YD") : "", automatic ? "automatic" : "crew", why);
  if (y_off) { yd_stuck = automatic && internal; yd_set(false); }
  if (a_off) {
    ap = false; aural_t = automatic ? 1e9 : 1.5;
    if ((lat == L_WINGS_LEVEL || lat == L_ROLL_HOLD || lat == L_HDG_HOLD) && vert == V_PITCH) { lat = L_NONE; vert = V_NONE; lat_acq = vert_acq = false; }   // basic modes only: no FD left
  }
  const bool was_ap = dis_msg && dis_flash && dis_msg != AM_YD_DISENG;
  dis_msg = (a_off || was_ap) && y_off ? AM_AP_YD_DISENG : a_off ? AM_AP_DISENG : AM_YD_DISENG;
  dis_flash = automatic || was_ap; dis_msg_t = dis_flash ? 1e9 : 5;
}
static bool warn_active() { return aural_t > 0 || (dis_msg && dis_flash && dis_msg != AM_YD_DISENG); }   // tone or red lights
// why the YD / AP cannot be engaged: 0 nothing, 1 a condition outside the AFCS, 2 AP failure, 3 AP and YD failure
static int yd_block() {
  if (!fgm[0] || !fgm[1] || g_afcs_fail || cb_off(CB_YD) || lvg(lv_f_ydc) > 0.5) return 3;
  return !sens_ok || std::fabs(S.bank) > 45 || dis_msg == AM_YD_DISENG || dis_msg == AM_AP_YD_DISENG ? 1 : 0;
}
static int ap_block() {
  const int y = yd_block();
  if (y == 3) return 3;
  if (cb_off(CB_AP_PITCH) || cb_off(CB_AP_ROLL)) return 2;
  return y || S.on_ground || std::fabs(S.bank) > 45 || std::fabs(S.pitch) > 20 || tcs || dis_dn || ga_dn || man_trim || W2.shaker || W2.pusher ||
         fcs_disconnected() || warn_active() ? 1 : 0;
}
static void refuse(int why, bool ap_key) {
  dh8::log("dh8d afcs: %s not engaged (%s%s%s%s%s%s%s%s%s%s%s)", ap_key ? "AP" : "YD", why == 3 ? "AFCS failure " : why == 2 ? "actuator failure " : "", sens_ok ? "" : "sensors ",
           S.on_ground ? "ground " : "", std::fabs(S.bank) > 45 || std::fabs(S.pitch) > 20 ? "attitude " : "", tcs ? "TCS " : "", dis_dn ? "AP DIS " : "", ga_dn ? "GA " : "",
           man_trim ? "trim switch " : "", W2.shaker || W2.pusher ? "stall " : "", fcs_disconnected() ? "disconnect handle " : "", warn_active() ? "warning active" : "");
  if (why == 1) { en_msg = ap_key ? AM_AP_INHIBIT : AM_YD_INHIBIT; en_t = 5; }
  else { const int m = why == 3 ? AM_AP_YD_FAIL : AM_AP_FAIL; if (fail_msg != m) { fail_msg = m; fail_t = 0; } }
}
static void yd_key() {
  if (S.ap.yd) { disengage(true, true, false, "YD key"); return; }
  if (const int b = yd_block()) { refuse(b, false); return; }
  yd_set(true); yd_stuck = false; dis_msg = 0;
}
static void ap_key() {
  if (ap) { disengage(true, false, false, "AP key"); return; }
  if (const int b = ap_block()) { refuse(b, true); return; }
  ap = true; dis_msg = 0; dis_flash = false; en_msg = 0; fail_msg = 0;
  if (!S.ap.yd) yd_set(true);
  yd_stuck = false;
  if (vert == V_GA) { vert = V_NONE; if (lat == L_GA) lat = L_NONE; }   // the AP ends the go-around mode
  if (vert == V_NONE) vert_basic();
  if (lat == L_NONE || lat == L_GA) lat_basic();
  ie = fcs_surface(0); ir = 0;                                     // bumpless: integrator starts at the current elevator
  dh8::log("dh8d afcs: AP engaged (lat %d vert %d)", lat, vert);
}

// ---- FMA text -------------------------------------------------------------------------------------------------------------
static const char *lat_name(int m) {
  switch (m) {
    case L_WINGS_LEVEL: case L_GA: return "WING LVL";
    case L_ROLL_HOLD: return "ROLL HOLD";
    case L_HDG_HOLD: return "HDG HOLD";
    case L_HDG_SEL: return "HDG SEL";
    case L_VOR: return "VOR";
    case L_VOR_OS: return "VOR OS";
    case L_VOR_APP: return "VOR APP";
    case L_VOR_APP_OS: return "VOR APP OS";
    case L_LOC: return "LOC";
    case L_BC: return "BC";
    case L_LNAV: return FMSV.mode == 2 ? "LNAV HDG SEL" : FMSV.mode == 3 ? "LNAV HDG INT" : FMSV.mode == 0 ? "LNAV ---" : "LNAV";
  }
  return "";
}
static bool vnav_level = false;   // VNAV holds a level piece of the path (update())
static void fma_text() {
  Fma &f = FMA;
  std::snprintf(f.lat_txt, sizeof f.lat_txt, "%s%s", lat_name(lat), lat_acq ? "*" : "");
  std::snprintf(f.lat_arm_txt, sizeof f.lat_arm_txt, "%s", lat_arm ? lat_name(lat_arm) : "");
  switch (vert) {
    case V_PITCH: std::snprintf(f.vert_txt, sizeof f.vert_txt, "PITCH HOLD"); break;
    case V_GA: std::snprintf(f.vert_txt, sizeof f.vert_txt, "GA"); break;
    case V_IAS: if (tcs) std::snprintf(f.vert_txt, sizeof f.vert_txt, "IAS ---"); else std::snprintf(f.vert_txt, sizeof f.vert_txt, "IAS %.0f", ias_ref); break;
    // sign in its own cell, then four cells for the figure
    case V_VS: { const int q = (int)std::lround(vs_ref);
      if (tcs) std::snprintf(f.vert_txt, sizeof f.vert_txt, "VS  ----");
      else std::snprintf(f.vert_txt, sizeof f.vert_txt, "VS  %c%4d", q < 0 ? '-' : q > 0 ? '+' : ' ', std::abs(q)); } break;
    case V_ALT: std::snprintf(f.vert_txt, sizeof f.vert_txt, "ALT"); break;
    case V_ALT_CAP: std::snprintf(f.vert_txt, sizeof f.vert_txt, "ALT*"); break;
    case V_GS: std::snprintf(f.vert_txt, sizeof f.vert_txt, "GS%s", vert_acq ? "*" : ""); break;
    case V_VNAV: std::snprintf(f.vert_txt, sizeof f.vert_txt, "%s", !vnav_level ? "VNAV PATH" : std::fabs(S.vs) > 200 ? "VNAV ALT*" : "VNAV ALT"); break;
    default: f.vert_txt[0] = 0;
  }
  f.vert_arm_txt[0] = 0;
  if (vert_arm & VA_ALTSEL) std::strcat(f.vert_arm_txt, "ALT SEL");
  if (vert_arm & VA_GS) std::strcat(f.vert_arm_txt, f.vert_arm_txt[0] ? " GS" : "GS");
  if (vert_arm & VA_VNAV) std::strcat(f.vert_arm_txt, f.vert_arm_txt[0] ? " VNAV" : "VNAV");
}

// ---- guidance laws --------------------------------------------------------------------------------------------------------
static double bank_for_heading(double tgt, double cur, double lim) { return clamp(1.6 * wrap180(tgt - cur), -lim, lim); }
static double track() { return S.gs > 40 ? S.trk_m : S.hdg_m; }

// VOR / LOC / BC tracking. With a distance (DME) the deviation becomes a cross track (nm) and the desired track is
// course + atan(xtk / L), L = ground distance flown in tau seconds (first-order convergence onto the course); without DME an
// angular law with a fixed distance. + = course lies to the right.
static double nav_dist(const NavSrc &n) { return n.dme_valid && n.dme_nm > 0.2 ? n.dme_nm : (n.kind == NK_LOC ? 8.0 : 15.0); }
static double nav_xtk(const NavSrc &n, int mode) {
  const double dev = mode == L_BC ? -n.dev : n.dev;
  return nav_dist(n) * std::sin(dev * n.full_scale_deg / 57.2958);
}
static double nav_icpt(const NavSrc &n, int mode) {
  const double tau = n.kind == NK_LOC || mode == L_VOR_APP ? 25 : 35;
  const double L = std::fmax(0.4, std::fmax(S.gs, 100) / 3600 * tau);
  return clamp(std::atan2(nav_xtk(n, mode), L) * 57.2958 + dev_int, -45, 45);
}
static double nav_bank(const NavSrc &n, int mode, double lim, double t) {
  const double xtk = nav_xtk(n, mode);
  const double crs = mode == L_BC ? n.crs + 180 : n.crs;
  // stand-off trim, only once the aircraft flies along the course (within 3 deg): not during the closing part of the intercept
  if (std::fabs(xtk) >= 0.3) dev_int *= std::exp(-t / 4);
  else if (std::fabs(wrap180(crs - track())) < 3) dev_int = clamp(dev_int + xtk * t * 2.0, -10, 10);
  return clamp(1.8 * wrap180(crs + nav_icpt(n, mode) - track()), -lim, lim);
}

// pitch for a vertical speed: PI on the flight path angle (base pitch integrates the path error; no alpha estimate in the
// loop, which fed pitch transients back into the command). vs_int = NAN restarts bumplessly from the current FD pitch.
// While the speed changes, the angle of attack for 1 g changes with 1 / V2 (lift curve 0.10 per degree, 679 sq ft): that part goes
// straight into the base pitch.
static AV a_vswt{"TOTAL WEIGHT", "pounds", 0};
static double pitch_for_vs(double vs_cmd, double t) {
  const double tas = std::fmax(80, a_tas.get());
  const double gam_c = std::atan(vs_cmd / (tas * 101.27)) * 57.2958, gam = std::atan(S.vs / (tas * 101.27)) * 57.2958;
  const double e = clamp(gam_c - gam, -6, 6);
  if (!(vs_int == vs_int)) vs_int = fd_p - 0.8 * e;
  const double ahead = vs_int + 0.8 * e - fd_p;   // no integration while the rate limited FD is still on its way
  if (ahead * e < 0 || std::fabs(ahead) < 0.8) vs_int = clamp(vs_int + e * t * 0.25, -20, 20);
  const double v = std::fmax(90.0, S.ias), al = clamp(a_vswt.get() * 295.37 / (v * v * 679 * 0.10), 0.0, 14.0);
  vs_int = clamp(vs_int - 2 * al * clamp(ias_rate, -3.0, 3.0) / v * t, -20, 20);
  return clamp(vs_int + 0.8 * e, -20, 20);
}

// ---- update ---------------------------------------------------------------------------------------------------------------
// The computers fly the sensors of the coupled side, not the simulator's true values: airspeed (iced probe), altitude with that
// side's setting, attitude and heading (airdata.cpp). Put back when update() ends: the other systems read S as before.
struct Sensed {
  const double ias = S.ias, alt = S.alt, pitch = S.pitch, bank = S.bank, hdg = S.hdg_m;
  explicit Sensed(int side) {
    static int last = -1;
    const int ad = adc_unit(side), ah = ahrs_unit(side), k = ad * 2 + ah;
    S.ias = SX.adc_ias[ad]; S.alt = side_alt(side); S.pitch += SX.ahrs_err[ah][0]; S.bank += SX.ahrs_err[ah][1]; S.hdg_m = wrap360(S.hdg_m + SX.ahrs_err[ah][2]);
    if (k != last) { last = k; p_last = NAN; ias_prev = -1; }   // another sensor: no rate from the step
  }
  ~Sensed() { S.ias = ias; S.alt = alt; S.pitch = pitch; S.bank = bank; S.hdg_m = hdg; }
};

static void references() {
  Afcs &a = S.ap;
  // heading bug, courses, selected altitude in MSFS so hardware knobs work too. HDG / CRS 1 deg per notch, a fast turn 5 / 10 deg
  // on multiples of 5 / 10; altitude 100 ft, fast 500 / 1000
  int km = 1, n = 0;
  for (int i = 0; i < 2; i++) { const Ctl c = i ? HDG2 : HDG;                                  // both heading knobs turn the one bug
    n = enc_fast(c, 5, 10, &km); if (n) kev("HEADING_BUG_SET", wrap360(enc_snap(std::round(a_hbug.get()), 1, n, km)));
    if (enc_push(c)) kev("HEADING_BUG_SET", std::round(S.hdg_m));            // push = sync to the current heading
  }
  for (int i = 0; i < 2; i++) {
    const Ctl c = i ? CRS2 : CRS1;
    const int src = a.nav_src[i], r = src == 0 || src == 1 ? src : i;
    n = enc_fast(c, 5, 10, &km); if (n) kev(r ? "VOR2_SET" : "VOR1_SET", wrap360(enc_snap(std::round(a_obs[r].get()), 1, n, km)));
    if (enc_push(c)) {   // push = direct course to the station (VOR) / sync
      const NavSrc &x = RX[r];
      kev(r ? "VOR2_SET" : "VOR1_SET", std::round(x.valid && x.kind == NK_VOR ? wrap360(a_obs[r].get() + x.dev * 10) : S.hdg_m));
    }
  }
  for (int i = 0; i < 2; i++) a.crs[i] = a_obs[i].get();
  static bool alt_coarse = false;
  if (enc_push(ALT_SEL)) alt_coarse = !alt_coarse;
  n = enc_fast(ALT_SEL, alt_coarse ? 1 : 5, alt_coarse ? 1 : 10, &km);   // (pushed = 1000 ft per notch, no acceleration)
  if (n) kev("AP_ALT_VAR_SET_ENGLISH", clamp(enc_snap(std::round(a_altv.get() / 100) * 100, alt_coarse ? 1000 : 100, n, km), 0, 27000));
  a.alt_sel = a_altv.get();
  a.hdg_bug = a_hbug.get();
}

// a receiver on a localizer frequency (also before a signal is there): 108.10 .. 111.95 MHz with an odd first decimal
static bool loc_tuned(const NavSrc &n) {
  if (n.kind == NK_LOC || n.kind == NK_VOR) return n.kind == NK_LOC;
  const int k = (int)std::lround(n.freq_mhz * 100);
  return k >= 10810 && k <= 11199 && (k / 10) % 2 == 1;
}

// red ATT / HDG / IAS / ALT flags of the coupled side's units, the two guidance modules, agreement of the sensors
static void sources(int side, bool pwr) {
  const bool *r = WS.raw;
  const int ah = ahrs_unit(side), ad = adc_unit(side);
  bad = 0;
  fgm[0] = cbp(CB_AFCS1) && !r[W_L_FD_FAIL]; fgm[1] = cbp(CB_AFCS2) && !r[W_R_FD_FAIL];
  g_afcs_fail = lvg(lv_f_afcs) > 0.5 || (pwr && !fgm[0] && !fgm[1]);
  if (!pwr) return;
  if (r[ah ? W_ATT_FAIL_2 : W_ATT_FAIL_1]) bad |= B_ATT;
  if (r[ah ? W_HDG_FAIL_2 : W_HDG_FAIL_1]) bad |= B_HDG;
  if (r[ad ? W_IAS_FAIL_2 : W_IAS_FAIL_1]) bad |= B_IAS;
  if (r[ad ? W_ALT_FAIL_2 : W_ALT_FAIL_1]) bad |= B_ALT;
  if (lvg(lv_f_vs) > 0.5) bad |= B_VS;
  if (!cbp(CB_FGCP1) && !cbp(CB_FGCP2)) bad |= B_CP;
  sens_ok = !(r[W_ATT_FAIL_1] || r[W_ATT_FAIL_2] || r[W_HDG_FAIL_1] || r[W_HDG_FAIL_2] || r[W_IAS_FAIL_1] || r[W_IAS_FAIL_2] || r[W_ALT_FAIL_1] ||
              r[W_ALT_FAIL_2] || r[W_IAS_MISMATCH] || r[W_ALT_MISMATCH] || r[W_PITCH_MISMATCH] || r[W_ROLL_MISMATCH] || r[W_HDG_MISMATCH]);
}

// modes whose data failed go, the other axis flies on; a mode that had to go shows its message in yellow
static void failures(const NavSrc &ns) {
  const bool any = lat != L_NONE || vert != V_NONE || lat_arm || vert_arm;
  const int df = data_fault();
  if (df || g_afcs_fail || (!fgm[0] && !fgm[1])) { if (any && df) fd_fault(df); modes_clear(); return; }
  if ((bad & B_ALT) && (vert == V_ALT || vert == V_ALT_CAP || (vert_arm & VA_ALTSEL))) {
    if (vert == V_ALT || vert == V_ALT_CAP) vert_basic();
    vert_arm &= ~VA_ALTSEL; fd_fault(AM_FD_ADC_INVLD);
  }
  if ((bad & B_VS) && (vert == V_VS || vert == V_ALT || vert == V_ALT_CAP || vert == V_GS || (vert_arm & (VA_ALTSEL | VA_GS)))) {
    if (vert == V_VS || vert == V_ALT || vert == V_ALT_CAP || vert == V_GS) vert_basic();
    vert_arm &= ~(VA_ALTSEL | VA_GS); fd_fault(AM_FD_ATT_INVLD);
  }
  if (bad & B_HDG) {
    const bool l = lat == L_HDG_SEL || lat == L_HDG_HOLD || lat == L_VOR || lat == L_VOR_OS || lat == L_VOR_APP || lat == L_VOR_APP_OS || ((lat == L_LOC || lat == L_BC) && lat_acq);
    if (l || lat_arm) {
      lat_arm = 0; vert_arm &= ~VA_GS;
      if (l) { if (vert == V_GS) vert_basic(); lat_basic(); }
      fd_fault(AM_FD_HDG_INVLD);
    }
  }
  if (bad & B_CP) {   // no targets from the panel
    const bool l = lat == L_HDG_SEL || lat == L_VOR || lat == L_VOR_OS || lat == L_VOR_APP || lat == L_VOR_APP_OS || lat == L_LNAV || ((lat == L_LOC || lat == L_BC) && lat_acq);
    lat_arm = 0; vert_arm = 0;
    if (l) { if (vert == V_GS || vert == V_VNAV) vert_basic(); lat_basic(); }
    if (vert == V_ALT_CAP || vert == V_IAS || vert == V_VS || vert == V_VNAV) vert_basic();
  }
  // receiver signal gone: VOR 30 s, VOR APP / LOC / BC / glideslope 5 s (not while the aircraft crosses the station in VOR APP OS)
  if (ns.rx < 2) {
    const int m = lat_arm ? lat_arm : lat;
    const double lim = m == L_VOR || m == L_VOR_OS ? 30 : 5;
    if (m != L_LNAV && m != L_VOR_APP_OS && is_nav(m) && sig_lost[ns.rx] > lim) { drop_nav(); fd_fault(AM_FD_NAV_INVLD); }
    if (!(vert_arm & VA_GS)) gs_seen = false; else if (ns.gs_valid) gs_seen = true;   // armed outside the beam: waits; lost again after it was received: failure
    if ((vert == V_GS || ((vert_arm & VA_GS) && gs_seen)) && gs_lost[ns.rx] > 5) { vert_arm &= ~VA_GS; if (vert == V_GS) vert_basic(); fd_fault(AM_FD_NAV_INVLD); }
  }
}

static int nav_block(const NavSrc &ns, double lim) {
  if (const int df = data_fault()) return df;
  if (bad & B_HDG) return AM_FD_HDG_INVLD;
  return sig_lost[ns.rx & 1] > lim ? AM_FD_NAV_INVLD : 0;
}
static bool lnav_engage(const NavSrc &ns) {
  const int m = data_fault() ? data_fault() : !ns.valid ? AM_FD_NAV_INVLD : 0;
  if (m) { fd_reject(m); return false; }
  lat = L_LNAV; lat_arm = 0; lat_acq = false; vert_arm &= ~VA_GS; if (vert == V_GS) vert_basic();
  return true;
}
static void lateral_keys(const NavSrc &ns) {
  const bool loc = ns.rx < 2 && loc_tuned(ns), gs_mode = vert == V_GS || (vert_arm & VA_GS);
  if (pressed(FG_HDG)) {
    fd_clear_key(false);
    const int no = data_fault() ? data_fault() : (bad & B_HDG) ? AM_FD_HDG_INVLD : 0;
    if (no) fd_reject(no);
    else {
      const bool off = lat == L_HDG_SEL && !lat_arm;
      lat_arm = 0; vert_arm &= ~(VA_GS | VA_VNAV); if (vert == V_GS || vert == V_VNAV) vert_basic();
      if (off) lat_basic(); else { lat = L_HDG_SEL; lat_acq = false; }
    }
  }
  if (pressed(FG_NAV)) {
    fd_clear_key(false);
    if (lat == L_VOR || lat == L_VOR_OS || lat == L_LOC || lat == L_LNAV) drop_nav();
    else if (lat_arm == L_VOR || lat_arm == L_LOC) { lat_arm = 0; vert_arm &= ~VA_GS; }
    else if (ns.rx >= 2) lnav_engage(ns);
    else if (lat == L_VOR_APP || lat == L_VOR_APP_OS) lat = lat == L_VOR_APP ? L_VOR : L_VOR_OS;
    else if (lat_arm == L_VOR_APP) lat_arm = L_VOR;
    else if (const int no = nav_block(ns, loc ? 5 : 30)) fd_reject(no);
    else arm_lateral(loc ? L_LOC : L_VOR);
  }
  if (pressed(FG_APPR)) {
    fd_clear_key(false);
    if (lat == L_VOR_APP || lat == L_VOR_APP_OS || lat_arm == L_VOR_APP || ((lat == L_LOC || lat_arm == L_LOC) && gs_mode)) drop_nav();
    else if (ns.rx >= 2) fd_reject(AM_CHECK_NAV_SRC);
    else if (lat == L_VOR || lat == L_VOR_OS) lat = lat == L_VOR ? L_VOR_APP : L_VOR_APP_OS;
    else if (lat_arm == L_VOR) lat_arm = L_VOR_APP;
    else if (const int no = nav_block(ns, 5)) fd_reject(no);
    else {
      if (lat != L_LOC && lat_arm != L_LOC) arm_lateral(loc ? L_LOC : L_VOR_APP);
      if (loc) {   // LOC and glideslope together
        if (bad & B_VS) fd_reject(AM_FD_ATT_INVLD); else vert_arm |= VA_GS;
      }
    }
  }
  if (pressed(FG_BC)) {
    fd_clear_key(false);
    if (lat == L_BC || lat_arm == L_BC) drop_nav();
    else if (!loc) fd_reject(AM_CHECK_NAV_SRC);
    else if (const int no = nav_block(ns, 5)) fd_reject(no);
    else { vert_arm &= ~VA_GS; if (vert == V_GS) vert_basic(); arm_lateral(L_BC); }
  }
}
static void vertical_keys(const NavSrc &ns, double t) {
  const int df = data_fault();
  auto take = [&](int v, int no) { fd_clear_key(true); if (vert == v) vert_basic(); else if (df || no) fd_reject(df ? df : no); else set_vert(v); };
  const double r_ias = std::round(S.ias), r_alt = std::round(S.alt / 100) * 100;
  if (pressed(FG_IAS)) take(V_IAS, r_ias < 95 || r_ias > ias_max() ? AM_FD_MODE_INHIBIT : 0);
  if (pressed(FG_VS)) take(V_VS, (bad & B_VS) ? AM_FD_ATT_INVLD : std::fabs(S.vs) > 6050 ? AM_FD_MODE_INHIBIT : 0);
  if (pressed(FG_ALT)) { take(V_ALT, (bad & B_ALT) ? AM_FD_ADC_INVLD : (bad & B_VS) ? AM_FD_ATT_INVLD : r_alt < 0 || r_alt > 27000 ? AM_FD_MODE_INHIBIT : 0); if (vert == V_ALT) vert_arm &= ~VA_ALTSEL; }
  // ALT SEL: press = arm (refused on the glideslope and in ALT while the selected altitude is the one being held), held longer than 1 s = off
  auto arm = [&]() {
    fd_clear_key(true);
    if (df) fd_reject(df); else if (bad & B_ALT) fd_reject(AM_FD_ADC_INVLD); else if (bad & B_VS) fd_reject(AM_FD_ATT_INVLD);
    else if (vert == V_GS || (vert == V_ALT && std::fabs(S.ap.alt_sel - alt_ref) < 50)) fd_reject(AM_FD_MODE_INHIBIT);
    else if (vert != V_ALT_CAP && iop_lost(0) <= 0) vert_arm |= VA_ALTSEL;
  };
  auto off = [&]() { vert_arm &= ~VA_ALTSEL; if (vert == V_ALT_CAP) vert_basic(); };
  if (g_ctrl_inop) altsel_hold = 0;
  else if (latching(FG_ALTSEL)) { if (pressed(FG_ALTSEL)) { if ((vert_arm & VA_ALTSEL) || vert == V_ALT_CAP) off(); else arm(); } }
  else {
    if (edge(FG_ALTSEL)) arm();
    altsel_hold = on(FG_ALTSEL) ? altsel_hold + t : 0;
    if (altsel_hold > 1 && altsel_hold - t <= 1) off();
  }
  if (k_vnav.edge() && !g_ctrl_inop) {
    fd_clear_key(true);
    if (vert == V_VNAV) { vert_basic(); dh8::log("dh8d afcs: VNAV off (key)"); }
    else if (vert_arm & VA_VNAV) { vert_arm &= ~VA_VNAV; dh8::log("dh8d afcs: VNAV disarmed (key)"); }
    else if (ns.rx < 2) fd_reject(AM_CHECK_NAV_SRC);
    else if (lat == L_LNAV || lnav_engage(ns)) {
      if (!FMSV.vnav_valid || FMSV.vs_req > 200) {
        fd_reject(AM_FD_MODE_INHIBIT);
        dh8::log("dh8d afcs: VNAV not armed, FMS %d: %s", ns.rx - 1, !FMSV.vnav_valid ? "no vertical guidance (no vertical plan, or more than 2 min before the descent)" : "the profile climbs");
      } else { vert_arm |= VA_VNAV; dh8::log("dh8d afcs: VNAV armed, FMS %d, %.0f ft %s the path", ns.rx - 1, std::fabs(FMSV.vdev_ft), FMSV.vdev_ft >= 0 ? "above" : "below"); }
    }
  }
}

static void lateral_modes(const NavSrc &ns, double t) {
  if (lat_arm) {
    bool cap = false;
    if (ns.valid && ns.rx < 2 && (lat_arm != L_LOC && lat_arm != L_BC ? ns.kind == NK_VOR : ns.kind == NK_LOC)) {
      // needle alive and the law asks for less intercept than flown now (turn anticipation: radius at the bank limit)
      const double d = std::fabs(ns.dev), crs = lat_arm == L_BC ? ns.crs + 180 : ns.crs;
      const double terr = std::fabs(wrap180(track() - crs));
      const double xtk = std::fabs(nav_xtk(ns, lat_arm));
      const double gs = std::fmax(S.gs, 100), R = gs * gs / (68625.0 * std::tan(std::fmin(27.0, roll_lim(lat_arm, true).bank) / 57.2958));   // turn radius, nm
      const double L = std::fmax(0.4, gs / 3600 * (ns.kind == NK_LOC || lat_arm == L_VOR_APP ? 25 : 35));
      const double need = L * std::tan(std::fmin(terr, 80) / 57.2958) + R * (1 - std::cos(std::fmin(terr, 90) / 57.2958));
      cap = d < 0.95 && (xtk <= need || d < 0.1);
    }
    if (cap) { lat = lat_arm; lat_arm = 0; lat_acq = true; acq_t = 0; dev_int = 0; }
  }
  if (lat == L_VOR || lat == L_VOR_APP || lat == L_LOC || lat == L_BC || lat == L_VOR_OS || lat == L_VOR_APP_OS) {
    if (ns.valid) hold_hdg = track();   // no signal: the present track until it comes back or the mode goes
    // acquisition: "*" until the deviation and track error settle
    if (lat_acq) {
      const double d = std::fabs(ns.dev), te = std::fabs(wrap180((lat == L_BC ? ns.crs + 180 : ns.crs) - track()));
      acq_t = (ns.valid && d < 0.1 && te < 8) ? acq_t + t : 0;
      if (acq_t > 5) lat_acq = false;
    }
    const double hgt = std::fmax(0.0, S.ra) / 6076.0, cone = std::fmax(0.6, hgt * 0.8);
    const bool own_dme = ns.dme_valid && !ns.dme_hold;
    const double gdist = std::sqrt(std::fmax(0.0, ns.dme_nm * ns.dme_nm - hgt * hgt));
    if (ns.kind == NK_VOR && (lat == L_VOR || lat == L_VOR_APP) && own_dme && gdist < cone && !lat_acq) lat = lat == L_VOR_APP ? L_VOR_APP_OS : L_VOR_OS;
    else if ((lat == L_VOR_OS || lat == L_VOR_APP_OS) && ns.valid && (!own_dme || gdist > cone * 1.3)) { lat = lat == L_VOR_APP_OS ? L_VOR_APP : L_VOR; lat_acq = true; acq_t = 0; dev_int = 0; }
  }
  static double ln_t = 0;
  ln_t = lat == L_LNAV && !(ns.rx >= 2 && ns.valid) ? ln_t + t : 0;
  if (ln_t > 0.5) { drop_nav(); fd_fault(AM_FD_NAV_INVLD); ln_t = 0; }
  // basic mode: ROLL HOLD below 6 deg = wings level; wings level with less than 3 deg for 10 s = HDG HOLD (not in the go-around, not without a heading)
  if (lat == L_GA && vert != V_GA) { lat = L_WINGS_LEVEL; wl_t = 0; }
  if (lat == L_ROLL_HOLD && !tcs && std::fabs(S.bank) < 6) { lat = vert == V_GA ? L_GA : L_WINGS_LEVEL; wl_t = 0; }
  if (lat == L_WINGS_LEVEL) {
    wl_t = std::fabs(S.bank) < 3 && !(bad & B_HDG) ? wl_t + t : 0;
    if (wl_t > 10) { lat = L_HDG_HOLD; hold_hdg = S.hdg_m; }
  }
}

static void vertical_modes(const NavSrc &ns, double t) {
  const Afcs &a = S.ap;
  // glideslope: needs LOC* or LOC, a valid signal, needle alive and closing
  if (t > 0) dgs = lag(dgs, (ns.gs_dev - gsdev_prev) / t, 0.5, t);
  gsdev_prev = ns.gs_dev;
  if ((vert_arm & VA_GS) && lat == L_LOC && ns.gs_valid) {
    const double d = ns.gs_dev, closing = -d * dgs, tgo = closing > 1e-4 ? std::fabs(d) / closing : 1e9;
    if (std::fabs(d) < 0.9 && (tgo < 6 || std::fabs(d) < 0.15)) { vert = V_GS; vert_acq = true; vacq_t = 0; vert_arm &= ~(VA_GS | VA_ALTSEL); vs_int = NAN; }
  }
  if (vert == V_GS) {
    if (lat != L_LOC) vert_basic();
    else if (vert_acq) { vacq_t = std::fabs(ns.gs_dev) < 0.1 ? vacq_t + t : 0; if (vacq_t > 3) vert_acq = false; }
  }
  if ((vert_arm & VA_GS) && lat != L_LOC && lat_arm != L_LOC) vert_arm &= ~VA_GS;
  const bool vnav_ok = ns.rx >= 2 && lat == L_LNAV && FMSV.vnav_valid;
  if ((vert_arm & VA_VNAV) && vnav_ok && FMSV.vs_req <= 200 && vert != V_ALT_CAP && vert != V_GS && vert != V_GA) {
    const double v = FMSV.vdev_ft, below = std::fabs(std::fmin(FMSV.vs_req, 0.0)) * 3.0 / 60 + 40;
    const double close_dn = std::fmax(0.0, FMSV.vs_req - S.vs), above = close_dn > 300 ? std::fmin(250.0, close_dn * 3.0 / 60 + 40) : 250;
    if (v >= -below && v <= above) {
      vert = V_VNAV; vert_arm &= ~VA_VNAV; vs_int = NAN; vert_acq = false;
      dh8::log("dh8d afcs: VNAV captured the path (%.0f ft off, path %.0f fpm)", v, FMSV.vs_req);
    }
  }
  { static double lvl_t = 0;   // level piece of the path, 1.5 s either way
    const bool l = std::fabs(FMSV.vs_req) < 100 && std::fabs(FMSV.vdev_ft) < 200;
    if (vert != V_VNAV) { vnav_level = l; lvl_t = 0; }
    else if (l == vnav_level) lvl_t = 0;
    else if ((lvl_t += t) > 1.5) { vnav_level = l; lvl_t = 0; } }
  if (vert_arm & VA_VNAV) {   // the FMS takes the permission back for good (3 s), or LNAV is gone
    static double no_t = 0; no_t = FMSV.vnav_valid ? 0 : no_t + t;
    if (ns.rx < 2 || lat != L_LNAV || no_t > 3) { vert_arm &= ~VA_VNAV; no_t = 0; }
  }
  if (vert == V_VNAV && !vnav_ok) {
    dh8::log("dh8d afcs: VNAV dropped to PITCH HOLD (%s)", ns.rx < 2 ? "NAV SOURCE" : lat != L_LNAV ? "LNAV off" : "no vertical guidance");
    vert_basic();
  }
  { static double climb_t = 0;   // the FMS asks for a climb: VNAV ends in PITCH HOLD, armed again by hand
    climb_t = vert == V_VNAV && FMSV.vs_req > 200 ? climb_t + t : 0;
    if (climb_t > 3) { vert_basic(); climb_t = 0; } }
  // ALT SEL: ALT* when the height left is what the levelling off needs (climb rate / 5 + 50 ft, at least the 0.1 g distance);
  // inside 50 ft at once, whatever the vertical speed
  if (vert == V_ALT_CAP && alt_sel_last == alt_sel_last && std::fabs(a.alt_sel - alt_sel_last) > 1) { vert_basic(); vert_arm |= VA_ALTSEL; }   // another altitude during ALT*: armed again
  else if ((vert_arm & VA_ALTSEL) && vert != V_ALT && vert != V_ALT_CAP && vert != V_GS) {
    const double dist = a.alt_sel - S.alt, vf = S.vs / 60;
    if ((dist * S.vs > 0 && std::fabs(dist) <= std::fmax(std::fabs(S.vs) / 5 + 50, vf * vf / 3.0)) || std::fabs(dist) < 50) {
      vert = V_ALT_CAP; vert_acq = false; alt_ref = a.alt_sel; vs_int = NAN; vert_arm &= ~VA_ALTSEL;
      cap_k = clamp(std::fabs(S.vs) / std::fmax(std::fabs(dist), 50.0), 2.5, 12);   // fpm per ft: exponential flare
    }
  }
  if (vert == V_ALT_CAP) {
    static double cap_ok = 0;
    cap_ok = (std::fabs(alt_ref - S.alt) < 25 && std::fabs(S.vs) < 200) ? cap_ok + t : 0;
    if (cap_ok > 1.5) { vert = V_ALT; cap_ok = 0; }
  }
}

static void update() {
  Afcs &a = S.ap;
  const double t = dt();
  const Sensed sensed(a.cpl_right ? 1 : 0);
  const bool pwr = eqp(EQ_AFCS);   // at least one guidance module has power
  efis(0, t); efis(1, t);
  k_vnav.upd(); k_toga2.upd(); g_pitch.upd(); g_roll.upd();
  for (int i = 0; i < 2; i++) { k_tcs[i].upd(); k_disc[i].upd(); }

  // ---- derived aircraft data
  if (t > 0) {
    if (p_last == p_last) {
      q_dps = lag(q_dps, (S.pitch - p_last) / t, 0.1, t);
      p_dps = lag(p_dps, wrap180(S.bank - b_last) / t, 0.1, t);
    }
    p_last = S.pitch; b_last = S.bank;
    if (ias_prev >= 0) ias_rate = lag(ias_rate, (S.ias - ias_prev) / t, 1.0, t);
    ias_prev = S.ias;
    const double tas = std::fmax(80, a_tas.get());
    const double gam = std::atan(S.vs / (tas * 101.27)) * 57.2958;
    if (!S.on_ground) alpha_f = lag(alpha_f, S.pitch - gam, 3.0, t);
  }
  air_t = S.on_ground ? 0 : std::fmin(air_t + t, 100.0);
  { static double off_t = 100;   // the panel powers up with the left side coupled, VOR/ILS 1 left and VOR/ILS 2 right
    if (cbp(CB_FGCP1) || cbp(CB_FGCP2)) { if (off_t > 1) { a.cpl_right = false; a.nav_src[0] = 0; a.nav_src[1] = 1; } off_t = 0; } else off_t += t; }
  references();

  const bool ms_ap = a_ap.get() > 0.5;
  bool ap_req = false;
  if (ms_ap) { if (!ap_ms_last && hwb::master_edge()) ap_req = true; kev("AUTOPILOT_OFF"); }   // AP_MASTER itself presses FG_AP (hwbtn.cpp)
  ap_ms_last = ms_ap;
  if (a_gpsnav.get() > 0.5 && dh8::frame_sub() == 0) kev("TOGGLE_GPS_DRIVES_NAV1");   // once per simulator frame

  int side = a.cpl_right ? 1 : 0;
  sources(side, pwr);
  for (int r = 0; r < 2; r++) {   // signal timers, new with every frequency
    static double fq[2] = {-1, -1}; if (std::fabs(RX[r].freq_mhz - fq[r]) > 0.004) { fq[r] = RX[r].freq_mhz; sig_lost[r] = gs_lost[r] = 0; }
    sig_lost[r] = RX[r].valid ? 0 : std::fmin(sig_lost[r] + t, 1000.0); gs_lost[r] = RX[r].gs_valid ? 0 : std::fmin(gs_lost[r] + t, 1000.0);
  }
  if (dual_was && (bad || sig_lost[side] > 5 || gs_lost[side] > 5) && sig_lost[1 - side] <= 5 && gs_lost[1 - side] <= 5) {   // dual FD: the side whose data failed hands over to the other one
    const unsigned was = bad;
    sources(1 - side, pwr);
    if (bad) { sources(side, pwr); bad = was; } else { side = 1 - side; a.cpl_right = side == 1; dh8::log("dh8d afcs: dual FD lost, side %d flies on", side + 1); }
  }
  g_ctrl_inop = lvg(lv_f_ctrl) > 0.5 || (bad & B_CP);   // the buttons on the yokes and the power levers are not on this panel and keep working

  // ---- control wheel and power lever buttons
  const bool tcs_was = tcs;
  tcs = pwr && (k_tcs[0].down() || k_tcs[1].down()); a.tcs = tcs;
  dis_dn = k_disc[0].down() || k_disc[1].down(); ga_dn = on(TOGA1) || k_toga2.down();
  man_trim = lvg(lv_trim_inh) < 0.5 && (std::lround(ctl(YOKE_TRIM1)) != 1 || std::lround(ctl(YOKE_TRIM2)) != 1);

  // ---- AP and YD
  { static bool cmd = false; static double diff_t = 0;   // the simulator's yaw damper follows our command; off by itself = failed
    const bool ms = a_yd.get() > 0.5; diff_t = ms != a.yd ? diff_t + t : 0; cmd = a.yd;
    static double ld_t = 0; ld_t -= t;
    if (state_loading()) { if (ms != a.yd && ld_t <= 0) { yd_set(a.yd); ld_t = 0.25; } diff_t = 0; }   // a saved state: it follows ours
    if (diff_t > 0.5) { diff_t = 0; if (cmd) disengage(true, true, true, "YD lost", true); else if (yd_block() == 0) { a.yd = true; yd_stuck = false; } else yd_set(false); } }
  if (pwr && pressed(FG_YD)) yd_key();
  if (pwr && (pressed(FG_AP) || ap_req)) ap_key();
  if (k_disc[0].edge() || k_disc[1].edge()) {
    if (ap) disengage(true, false, false, "AP DIS");
    else if (dis_msg && dis_flash) { dis_flash = false; dis_msg_t = 5; aural_t = 0; }
    else if (aural_t > 0) aural_t = 0;
  }
  { static bool hook = false; const bool h = lvg(lv_f_ydc) > 0.5;
    if (h && !hook) { disengage(true, true, true, "YD actuator", true); yd_stuck = true; yd_pos = 2.5; }
    if (!h && hook) yd_stuck = false;   // repaired: the actuator centres itself
    hook = h; }
  if (ap || a.yd) {
    if (!pwr) disengage(true, true, true, "power", true);
    else if (g_afcs_fail || !fgm[0] || !fgm[1]) disengage(true, true, true, "guidance module", true);
    else if (cb_off(CB_YD)) disengage(true, true, true, "YD actuator", true);
    else if (!sens_ok) disengage(true, true, true, "air data / attitude");
  }
  if (ap) {
    if (cb_off(CB_AP_PITCH) || cb_off(CB_AP_ROLL)) disengage(true, false, true, "AP actuator");
    else if (S.on_ground) disengage(true, false, true, "on ground");
    else if (fcs_disconnected()) disengage(true, false, true, "control disconnect handle");
    else if (W2.pusher || W2.shaker) disengage(true, false, true, "stall warning");
    else if (std::fabs(S.bank) > 50 || std::fabs(S.pitch) > 25) disengage(true, false, true, "attitude");
    else if (!tcs && man_trim) disengage(true, false, true, "pitch trim switch");
    else if (!tcs && (std::fabs(fcs_pilot(0)) > 0.35 || std::fabs(fcs_pilot(1)) > 0.45)) disengage(true, false, true, "control wheel override");
  }
  if (aural_t > 0 && aural_t < 1e8) aural_t = std::fmax(0, aural_t - t);
  if (dis_msg && dis_msg_t < 1e8) { dis_msg_t -= t; if (dis_msg_t <= 0) { dis_msg = 0; dis_flash = false; } }
  // yaw damper actuator: follows the turn while engaged; centred when it goes off, except after a failure inside the AFCS
  if (a.yd) yd_pos = lag(yd_pos, clamp(0.08 * S.bank, -4.5, 4.5), 0.5, t); else if (!yd_stuck) yd_pos = approach(yd_pos, 0, 4.5, t);

  if (pwr && pressed(FG_CPL) && !dual_was) { side = 1 - side; a.cpl_right = side == 1; sources(side, pwr); revert(); for (double &g : fd_age) g = -1; du_msg = 0; }
  { static int adl = -1, ahl = -1, sl = -1; const int ad = adc_unit(side), ah = ahrs_unit(side);
    if (sl == side && adl >= 0 && (ad != adl || ah != ahl)) {
      if (lat != L_NONE || vert != V_NONE || lat_arm || vert_arm) dh8::log("dh8d afcs: %s source changed, modes cleared", ad != adl ? "ADC" : "AHRS");
      revert(); fd_clear(AM_FD_ATT_INVLD); fd_clear(AM_FD_ADC_INVLD); fd_clear(AM_FD_HDG_INVLD);
    }
    adl = ad; ahl = ah; sl = side; }
  const NavSrc &ns = NS[side];
  { static int src_l = -1, sl = -1; static long fq_l = 0;
    const int src = a.nav_src[side]; const long fq = src < 2 ? std::lround(RX[src].freq_mhz * 100) : 0;
    const bool armed_or_on = lat_arm || is_nav(lat);
    if (sl == side && src != src_l) { fd_clear(AM_FD_NAV_INVLD); fd_clear(AM_CHECK_NAV_SRC); if (armed_or_on) { drop_nav(); fd_fault(AM_CHECK_NAV_SRC); } }
    else if (sl == side && src < 2 && fq != fq_l && armed_or_on) {
      const bool loc = loc_tuned(RX[src]), appr = lat == L_LOC || lat == L_BC || lat == L_VOR_APP || lat == L_VOR_APP_OS;
      const bool vor = lat == L_VOR || lat == L_VOR_OS || lat_arm == L_VOR || lat_arm == L_VOR_APP;
      if (appr || (vor && loc) || ((lat_arm == L_LOC || lat_arm == L_BC) && !loc)) { drop_nav(); fd_fault(AM_CHECK_NAV_SRC); }
    }
    src_l = src; fq_l = fq; sl = side; }
  failures(ns);
  // I/O processor 1 off line: ALT SEL goes at once and cannot be armed; 0.6 s later the air data mode drops to PITCH HOLD, the lateral
  // mode stays: the aircraft flies through the selected altitude. Processor 2: no effect here
  { static bool dropped = false; const double il = iop_lost(0);
    if (il > 0) vert_arm &= ~VA_ALTSEL;
    if (il < 0.6) dropped = false;
    else if (!dropped) { dropped = true; if (vert == V_IAS || vert == V_VS || vert == V_ALT || vert == V_ALT_CAP || vert == V_VNAV) vert_basic(); } }

  // ---- mode keys (dead while TCS is held), STBY, go-around
  const bool can = pwr && !g_afcs_fail && !data_fault();
  bool new_mode = false;
  if (pwr && !g_afcs_fail && !tcs) {
    lateral_keys(ns); vertical_keys(ns, t);
    new_mode = pressed(FG_HDG) || pressed(FG_NAV) || pressed(FG_BC) || pressed(FG_IAS) || pressed(FG_VS) || pressed(FG_ALT) || k_vnav.edge();
  }
  if (pwr && pressed(FG_STBY)) { revert(); for (double &g : fd_age) g = -1; fd_wt = 0; du_msg = 0; }
  if (edge(TOGA1) || k_toga2.edge()) {
    disengage(true, false, false, "GA");
    if (can) {   // 10 deg nose up, wings level, nothing armed
      for (double &g : fd_age) g = -1;
      fd_wt = 0; du_msg = 0; new_mode = true;
      vert = V_GA; vert_acq = false; vert_arm = 0; lat_arm = 0; lat = L_GA; lat_acq = false;
      fd_p = ap_p = S.pitch;
      if (ns.rx >= 2 && FMSV.appr == 2) fms_go_around();   // FMS approach active: sequence its missed approach
    } else if (pwr && data_fault()) fd_reject(data_fault());
  }
  // ---- TCS: the pilot flies; on release the basic modes, ALT, IAS and VS take what the aircraft does now, the other modes go on
  if (tcs) { fd_p = ap_p = S.pitch; fd_b = S.bank; vs_int = NAN; ie = fcs_surface(0); ir = 0; }
  if (tcs_was && !tcs) {
    if (lat == L_WINGS_LEVEL || lat == L_ROLL_HOLD || lat == L_HDG_HOLD || lat == L_GA) lat_basic();
    if (vert == V_PITCH) pitch_ref = clamp(S.pitch, -20, 20);
    else if (vert == V_IAS) ias_ref = std::round(clamp(S.ias, 95, ias_max()));
    else if (vert == V_VS) vs_ref = clamp(std::round(S.vs / 100) * 100, -6000, 6000);
    else if (vert == V_ALT) alt_ref = clamp(std::round(S.alt / 100) * 100, 0, 27000);
  }
  // ---- pitch wheel: PITCH HOLD 0.5 deg, IAS 1 kt, VS 100 ft/min per click (wheel forward = nose down), a fast wheel x2 / x5 on multiples
  int km = 1;
  const int n = enc_fast(PITCH_WHEEL, 2, vert == V_PITCH ? 4 : 5, &km);
  if (n && !g_ctrl_inop && !tcs) {
    if (vert == V_VS) vs_ref = clamp(-enc_snap(-vs_ref, 100, n, km), -6000, 6000);
    else if (vert == V_IAS) ias_ref = clamp(enc_snap(ias_ref, 1, n, km), 95, 290);   // nose down = faster
    else if (vert == V_PITCH) pitch_ref = clamp(-enc_snap(-pitch_ref, 0.5, n, km), -20, 20);
    else if (vert == V_ALT || vert == V_ALT_CAP) { vert_basic(); fd_fault(AM_ALT_OFF); }
    else if (vert == V_GS || vert == V_VNAV) vert_basic();
  }
  if (vert == V_IAS) ias_ref = std::fmin(ias_ref, ias_max());
  // an active axis brings the basic mode of the other one, the AP both
  if (can && (ap || lat != L_NONE || vert != V_NONE)) { if (vert == V_NONE) vert_basic(); if (lat == L_NONE) lat_basic(); }
  // another altimeter setting: ALT and ALT* keep the level the aircraft has
  { static double mb_l = 0; static int sl = -1; const int u = adc_unit(side); const double mb = a.baro[u];
    if (sl == u && mb_l > 700 && std::fabs(mb - mb_l) > 0.01 && (vert == V_ALT || vert == V_ALT_CAP)) alt_ref += baro_ft(mb_l, mb);
    mb_l = mb; sl = u; }

  if (can) { lateral_modes(ns, t); vertical_modes(ns, t); if (lat == L_NONE && vert != V_NONE) lat_basic(); }
  if (alt_sel_last == alt_sel_last && std::fabs(a.alt_sel - alt_sel_last) > 1) fd_clear(AM_ALT_OFF);

  // ================================= guidance -> FD command (target bank / pitch)
  const RollLim rl = roll_lim(lat, lat_acq);
  double bank_c = S.bank, pitch_c = S.pitch;
  if (vert_was == V_PITCH && vert != V_PITCH && ap && !tcs) fd_p = ap_p;
  vert_was = vert;
  switch (lat) {
    case L_WINGS_LEVEL: case L_GA: bank_c = 0; break;
    case L_ROLL_HOLD: bank_c = clamp(hold_roll, -45, 45); break;
    case L_HDG_HOLD: bank_c = bank_for_heading(hold_hdg, S.hdg_m, rl.bank); break;
    case L_HDG_SEL: bank_c = bank_for_heading(a.hdg_bug, S.hdg_m, rl.bank); break;
    case L_VOR_OS: case L_VOR_APP_OS: bank_c = bank_for_heading(ns.crs, S.hdg_m, rl.bank); break;
    case L_VOR: case L_VOR_APP: case L_LOC: case L_BC:
      bank_c = ns.valid ? nav_bank(ns, lat, rl.bank, t) : clamp(1.8 * wrap180(hold_hdg - track()), -rl.bank, rl.bank); break;
    case L_LNAV: bank_c = clamp(FMSV.roll_cmd, -rl.bank, rl.bank); break;
    default: break;
  }
  // the pitch rate limit is a load factor limit: rate = n g / V
  const double q_lim = std::fmin(2.0, load_lim(vert, vert_acq) * 32.17 * 57.2958 / (std::fmax(80, a_tas.get()) * 1.68781));
  double vs_cmd = NAN;
  switch (vert) {
    case V_PITCH: pitch_c = pitch_ref; break;
    case V_GA: pitch_c = 10; break;
    case V_IAS: pitch_c = clamp(fd_p + clamp(0.10 * (S.ias - ias_ref) + 0.9 * ias_rate, -q_lim, q_lim) * t, -20, 20); break;   // speed on elevator: too slow -> nose down; the trend term damps the phugoid
    case V_VS: vs_cmd = vs_ref; break;
    case V_ALT: vs_cmd = clamp(4.0 * (alt_ref - S.alt), -1500, 1500); break;
    case V_ALT_CAP: vs_cmd = clamp(cap_k * (alt_ref - S.alt), -6000, 6000); break;
    case V_GS: {
      const double nominal = -S.gs * 101.27 * std::tan(3.0 / 57.2958);
      const double sched = clamp(S.ra / 800.0, 0.35, 1.0);
      vs_cmd = nominal + clamp(ns.gs_valid ? ns.gs_dev * 900 * sched : 0.0, -900, 900);
      break;
    }
    case V_VNAV: {
      // path vertical speed (feed-forward, the FMS anticipates level-offs / descent starts) + 2.5 fpm per ft of deviation.
      // Below a descending path: its rate fades out with the deviation (300 ft below = level, wait for the path). Never
      // climbs: +300 fpm corrections only on a level piece of the path (a constraint altitude held by VNAV).
      const double v = FMSV.vdev_ft, vr = FMSV.vs_req;
      const double ff = v < 0 ? vr * clamp(1 + v / 300, 0.0, 1.0) : vr;
      vs_cmd = std::fmin(ff - clamp(2.5 * v, -1200, 1200), std::fabs(vr) < 100 ? 300.0 : 0.0);
      break;
    }
    default: break;
  }
  if (vs_cmd == vs_cmd) pitch_c = pitch_for_vs(vs_cmd, t);
  pitch_c = vert == V_GS ? clamp(pitch_c, -15, 10) : clamp(pitch_c, -20, 20);
  const bool any_mode = lat != L_NONE || vert != V_NONE;
  if (!any_mode || tcs) { fd_b = S.bank; fd_p = ap_p = S.pitch; }
  else {
    fd_b = lat == L_NONE ? S.bank : approach(fd_b, bank_c, rl.rate, t);
    static const double BAR_RATE = 12.0;   // deg/s in PITCH HOLD: one wheel step (0.5 deg) shows within 0.05 s
    const double p_rate = vert == V_GA ? 2.0 : q_lim;
    fd_p = vert == V_NONE ? S.pitch : approach(fd_p, pitch_c, vert == V_PITCH ? BAR_RATE : p_rate, t);
    // the flown pitch slows down over the last degree (rate = FOLLOW_K x what is left), and the integrator of the pitch loop does not wind up on
    // the lag a moving target always has (ap_lag, below)
    static const double FOLLOW_K = 1.0, FOLLOW_MIN = 0.1;
    const double f_rate = vert == V_PITCH ? std::fmin(p_rate, FOLLOW_MIN + FOLLOW_K * std::fabs(fd_p - ap_p)) : p_rate;
    const double ap_was = ap_p;
    ap_p = vert == V_NONE ? S.pitch : ap ? approach(ap_p, fd_p, f_rate, t) : vert == V_PITCH ? S.pitch : fd_p;
    ap_lag = vert == V_PITCH && ap && t > 0 ? lag(ap_lag, (ap_p - ap_was) / t / 0.9, 1 / 0.9, t) : 0;
  }

  // ================================= AP inner loop (attitude -> surfaces), flown by fcs.cpp
  SRV.on = ap && !tcs;
  if (SRV.on && t > 0) {
    const double gp = clamp(g_pitch.v > 0 ? g_pitch.v : 1, 0.2, 3), gr = clamp(g_roll.v > 0 ? g_roll.v : 1, 0.2, 3);
    const double qs = clamp(S.ias / 200.0, 0.6, 1.6);            // surface effectiveness ~ dynamic pressure
    const double sch = 1.0 / (qs * qs);
    // pitch: pitch-rate command, elevator = integrator (trim point) + rate error
    const double ep = any_mode ? ap_p - S.pitch : 0;
    const double qc = clamp(0.9 * ep, -2.5, 2.5);
    ie = clamp(ie + (0.035 * (ep - ap_lag) + 0.02 * (qc - q_dps)) * t * gp * sch, -0.6, 0.6);
    SRV.elev = clamp(ie + 0.055 * gp * sch * (qc - q_dps), -0.7, 0.7);
    // roll: roll-rate command, aileron = feed-forward + rate error + small integrator
    const double eb = fd_b - S.bank;
    const double pc = clamp(0.7 * eb, -8, 8);
    ir = clamp(ir + 0.004 * eb * t * gr * sch, -0.1, 0.1);
    SRV.ail = clamp((pc / 45.0 + 0.03 * (pc - p_dps)) * gr * sch + ir, -0.5, 0.5);
    mis_ff = pc / 45.0 * gr * sch;   // the part that commands a roll rate (manoeuvre), not a load (mistrim monitor)
  } else { SRV.elev = fcs_surface(0); SRV.ail = fcs_surface(1); mis_ff = 0; }

  // ---- automatic pitch trim: with the AP the elevator load goes into the trim (fast below 180 kt, slow above); without it the flap travel
  // 15 <-> 35 is compensated (airborne for 2 s, below 180 kt, crew not trimming): nose down with extension, nose up with retraction
  {
    double trim = a_trim.get();
    double want = trim;
    const bool ap_trim_ok = lvg(lv_f_aptrim) < 0.5 && !g_afcs_fail;
    const bool auto_trim_ok = ap_trim_ok && lvg(lv_f_autotrim) < 0.5 && fgm[0] && fgm[1];
    if (ap_trim_ok && SRV.on && std::fabs(SRV.elev) > 0.015) { const double r = S.ias < 180 ? 0.02 : 0.01; want = clamp(trim + clamp(SRV.elev * 0.25, -r, r) * t, -1, 1); }
    // The flaps move 0.03 deg per frame, less than two steps of the trim command: the movement is collected to half a degree (or until the
    // flaps stand still) before the trim follows.
    const double fl = a_flap.get();
    static double fl_prev = 0; const bool fl_in = flap_last == flap_last && std::fmin(fl, flap_last) >= 14.9 && std::fmax(fl, flap_last) <= 36;
    const bool fl_ok = air_t >= 2 && S.ias < 180 && !ap && !man_trim;
    const bool fl_wait = fl_in && fl_ok && std::fabs(fl - flap_last) <= 0.5 && std::fabs(fl - fl_prev) > 1e-4;
    fl_prev = fl;
    if (!fl_wait) {
      if (auto_trim_ok && fl_in && fl_ok && std::fabs(fl - flap_last) > 0.01) want = clamp(want - (fl - flap_last) / 20.0 * (2.0 / 12.0), -1, 1);   // 15 -> 35: 2 deg of the 12 deg trim travel
      flap_last = fl;
    }
    if (lvg(lv_trim_inh) > 0.5) want = trim;
    // trim moved by someone else while the AP flies = the crew trims: AP off
    if (ap && !tcs && trim_set == trim_set && now() - trim_t > 0.6 && std::fabs(trim - trim_set) > 0.02) {
      if (++trim_bad > 3) { disengage(true, false, true, "pitch trim"); trim_bad = 0; }
    } else trim_bad = 0;
    if (std::fabs(want - trim) > 1e-4) { kev("ELEVATOR_TRIM_SET", std::round(want * 16383)); trim_set = want; trim_t = now(); SX.afcs_trim_t = trim_t; }
    else if (!(trim_set == trim_set) || now() - trim_t > 0.6 || tcs) trim_set = trim;
  }

  // ---- altitude alert: selected altitude yellow and one tone when 1000 ft are left, cyan again within 230 ft; yellow and one tone again
  // beyond 250 ft until the aircraft is back within 230 ft. A new altitude cancels it and counts after standing for a second: turning the
  // knob makes no sound. On the glideslope or the VNAV path the selected altitude is the one for the go-around: no alert there, and 1000 ft
  // before it again on the way up
  {
    double &still = alt_still_t; int &ph = alt_phase;   // 0 new altitude, 1 more than 1000 ft away, 2 coming, 3 there, 4 gone away again
    if (!(std::fabs(a.alt_sel - alt_sel_last) <= 1)) { alt_sel_last = a.alt_sel; still = 0; ph = 0; }
    still = std::fmin(still + t, 10.0);
    const double d = std::fabs(a.alt_sel - S.alt);
    const auto tone = [&]() { lvs(lv_snd_alt, lvg(lv_snd_alt) + 1); };
    const bool path = (vert == V_GS || vert == V_VNAV) && S.vs < -100;
    if (S.on_ground || (bad & (B_ALT | B_IAS | B_CP))) { ph = 0; still = 0; }
    else if (path && a.alt_sel > S.alt) ph = d > 1000 ? 1 : 5;                      // going down away from it
    else if (ph == 5) ph = d > 230 ? 2 : 3;
    else if (ph == 0) { if (still > 1) ph = d > 1000 ? 1 : d > 230 ? 2 : 3; }
    else if (ph == 1) { if (d <= 1000) { ph = 2; tone(); } }
    else if (ph == 2) { if (d < 230) ph = 3; else if (d > 1100) ph = 1; }
    else if (ph == 3) { if (d > 250) { ph = 4; tone(); } }
    else if (d < 230) ph = 3;
    alt_alert = ph == 2 ? 1 : ph == 4 ? 2 : 0;
  }

  // ---- outputs
  Fma &f = FMA;
  f.lat = lat; f.lat_arm = lat_arm; f.vert = vert; f.vert_arm = vert_arm; f.lat_acq = lat_acq; f.vert_acq = vert_acq;
  f.ap = ap; f.yd = a.yd; f.fd = pwr && any_mode && !tcs; f.tcs = tcs; f.ap_disc = dis_msg && dis_flash && dis_msg != AM_YD_DISENG; f.cpl = side;
  f.alt_sel_ok = !(bad & B_CP);
  // dual FD: LOC and glideslope track below 1200 ft radio altitude, each side on its own receiver, air data computer and AHRS, both on the same
  // localizer and course, both guidance modules
  const bool two_ils = a.nav_src[0] == 0 && a.nav_src[1] == 1 && loc_tuned(RX[0]) && loc_tuned(RX[1]) && std::fabs(RX[0].freq_mhz - RX[1].freq_mhz) < 0.004;
  { const double d0 = two_ils && RX[0].valid && RX[1].valid ? std::fabs(RX[0].dev - RX[1].dev) : 0, d1 = two_ils && RX[0].gs_valid && RX[1].gs_valid ? std::fabs(RX[0].gs_dev - RX[1].gs_dev) : 0;
    mism_t[0] = d0 > 0.1 && pwr ? mism_t[0] + t : 0; mism_t[1] = d1 > 0.2 && pwr ? mism_t[1] + t : 0; }
  const bool ra_ok = !WS.raw[W_RA_FAIL] && S.ra < 1200;
  f.dual_fd = lat == L_LOC && vert == V_GS && (dual_was || (!lat_acq && !vert_acq)) && ra_ok && two_ils && std::fabs(wrap180(a.crs[0] - a.crs[1])) < 1 && !tcs && fgm[0] && fgm[1] &&
              sens_ok && adc_unit(0) == 0 && adc_unit(1) == 1 && ahrs_unit(0) == 0 && ahrs_unit(1) == 1 && !g_afcs_fail && mism_t[0] < 2 && mism_t[1] < 2 &&
              sig_lost[0] <= 5 && sig_lost[1] <= 5 && gs_lost[0] <= 5 && gs_lost[1] <= 5 && iop_lost(0) <= 0 && iop_lost(1) <= 0;
  if (f.dual_fd) du_msg = 0;
  else if (dual_was && !new_mode && !S.on_ground) {   // cancelled: CAT 2 FAIL with a decision height for it (or with none left), else DUAL OFF
    static int l_dh[2] = {-1, -1}; if (l_dh[0] < 0) { l_dh[0] = lv("DH8D_DH1"); l_dh[1] = lv("DH8D_DH2"); }
    double lo = 1e9; int gone = 0;
    for (int i = 0; i < 2; i++) { const double d = lvg(l_dh[i]); if (iop_lost(i) > 1.2) gone++; else if (d > 0) lo = std::fmin(lo, d); }
    du_msg = gone == 2 || (lo > 50 && lo < 200) ? AM_CAT2_FAIL : AM_DUAL_OFF; du_t = 0;
  }
  { static bool hook = false; const bool h = lvg(lv_f_cat2) > 0.5 && lat == L_LOC; if (h) { if (!hook) du_t = 0; du_msg = AM_CAT2_FAIL; f.dual_fd = false; } else if (hook) du_msg = 0; hook = h; }
  dual_was = f.dual_fd;
  du_t = du_msg ? std::fmin(du_t + t, 100.0) : 0;
  f.du_msg = pwr ? du_msg : 0; f.du_flash = f.du_msg && du_t < 5; f.cat2_fail = f.du_msg == AM_CAT2_FAIL;
  f.afcs_fail = g_afcs_fail && (pwr || S.el.dc_any());
  if (f.afcs_fail || data_fault()) f.fd = false;
  f.ap_trim_fail = pwr && lvg(lv_f_aptrim) > 0.5;
  f.auto_trim_fail = pwr && (lvg(lv_f_autotrim) > 0.5 || f.ap_trim_fail || f.afcs_fail);
  // excessive deviation on the ILS between 50 and 500 ft radio altitude: LOC beyond the outer marks of the expanded scale (1/6 of full
  // scale), glideslope beyond one dot, for 2 s
  {
    const bool on_ils = lat == L_LOC && vert == V_GS && S.ra > 50 && S.ra < 500 && pwr && !S.on_ground;
    xdev_t[0] = on_ils && ns.valid && std::fabs(ns.dev) > 1.0 / 6 ? xdev_t[0] + t : 0;
    xdev_t[1] = on_ils && ns.gs_valid && std::fabs(ns.gs_dev) > 0.5 ? xdev_t[1] + t : 0;
    f.excess_dev = (xdev_t[0] > 2 ? 1 : 0) | (xdev_t[1] > 2 ? 2 : 0);
  }
  lvs(lv_xdev, f.excess_dev); lvs(lv_cat2, f.dual_fd ? 1 : 0);
  f.alt_alert = alt_alert;
  f.ias_tgt = ias_ref; f.vs_tgt = vs_ref; f.pitch_ref = pitch_ref; f.alt_ref = alt_ref; f.hdg_hold = hold_hdg; f.roll_ref = hold_roll;
  f.yd_not_centered = !a.yd && (lvg(lv_f_ydc) > 0.5 || (yd_stuck && std::fabs(yd_pos) > 0.2));
  // ---- mistrim: the AP holds a sustained surface load that the trim does not take over.
  // Servo effort = AP surface command (roll: without its roll-rate feed-forward, i.e. the holding part: integrator + rate
  // damping), low-passed over 4 s, x (IAS / 200)^2 (the inner loop's 0.6 .. 1.6 clamp): the load in moment terms, the same
  // at every speed. Mistrim when it stays beyond the limit for 10 s, gone again below the lower one.
  //  Roll (no automatic trim), limit 0.10 / 0.07 (20 % of the AP's aileron authority at 200 kt): symmetric flight needs up to
  //   ~0.04 in MSFS (propeller torque + slipstream), a steady turn ~0.01, a fuel imbalance of 272 kg ~0.025: none of them is
  //   a mistrim. One engine with the rudder untrimmed (~0.2), a gross fuel imbalance or a mis-set aileron trim are.
  //  Pitch, limit 0.08 / 0.06: the auto trim offloads the elevator; while the trim runs the offloading way the time
  //   counts at a quarter (40 s = trim too slow), with the trim stopped in full.
  //  Direction = the way to trim: elevator held nose up = TRIM NOSE UP, aileron held right = TRIM R WING DN.
  {
    static double trim_rate = 0;
    const double trim = a_trim.get();
    if (t > 0 && mis_trim_last == mis_trim_last) trim_rate = lag(trim_rate, (trim - mis_trim_last) / t, 1.0, t);
    mis_trim_last = trim;
    if (SRV.on && t > 0) {
      const double qs = clamp(S.ias / 200.0, 0.6, 1.6), cmd[2] = {SRV.elev, SRV.ail - mis_ff};
      static const double on[2] = {0.08, 0.10}, off[2] = {0.06, 0.07};
      for (int i = 0; i < 2; i++) {
        const double e = mis_ef[i] = lag(mis_ef[i], cmd[i] * qs * qs, 4.0, t);
        const int d = e > on[i] ? 1 : e < -on[i] ? -1 : 0;
        if (d && d != mis_dir[i]) { mis_dir[i] = d; mis_t[i] = 0; }
        mis_t[i] = d ? mis_t[i] + (i == 0 && trim_rate * d > 0.002 ? 0.25 : 1.0) * t : 0;
        if (mis_t[i] > 10) mis_on[i] = d;
        else if (mis_on[i] && e * mis_on[i] < off[i]) mis_on[i] = 0;
      }
    } else if (!SRV.on) { for (int i = 0; i < 2; i++) { mis_ef[i] = mis_t[i] = 0; mis_dir[i] = mis_on[i] = 0; } }
    const int mt = mis_on[0] ? (mis_on[0] > 0 ? AM_TRIM_NOSE_UP : AM_TRIM_NOSE_DN)
                 : mis_on[1] ? (mis_on[1] > 0 ? AM_TRIM_R_WING_DN : AM_TRIM_L_WING_DN) : 0;
    if (mt != mis_last) { mis_last = mt; mis_shown_t = 0; } else mis_shown_t = std::fmin(mis_shown_t + t, 100.0);
    f.mistrim = mt;
  }
  // ---- message fields, one message each, the first that applies. AP / YD status: disengagement, AP/YD FAIL, AP FAIL, mistrim. General failure
  // (middle of the armed row). FD abnormal: white refusal, else the yellow ones in their order. Engagement (white): AP / YD INHIBIT
  {
    { const int b = fail_msg ? yd_block() : 0; if (fail_msg) { const int m = b == 3 ? AM_AP_YD_FAIL : cb_off(CB_AP_PITCH) || cb_off(CB_AP_ROLL) ? AM_AP_FAIL : 0; if (m != fail_msg) { fail_msg = m; fail_t = 0; } else fail_t = std::fmin(fail_t + t, 100.0); } }
    int st = dis_msg; bool st_fl = dis_msg && dis_flash;
    if (!st && fail_msg) { st = fail_msg; st_fl = fail_t < 5; }
    if (!st && f.mistrim) { st = f.mistrim; st_fl = mis_shown_t < 5; }
    const int gf = f.afcs_fail ? AM_AFCS_FAIL : !pwr ? 0 : f.ap_trim_fail && ap ? AM_AP_PITCH_TRIM_FAIL : f.auto_trim_fail && !ap ? AM_AUTO_TRIM_FAIL
                 : f.yd_not_centered ? AM_YD_NOT_CTR : !fgm[0] ? AM_L_FD_FAIL : !fgm[1] ? AM_R_FD_FAIL : g_ctrl_inop ? AM_CTRL_INOP
                 : (f.excess_dev & 2) ? AM_GS_EXCESS : (f.excess_dev & 1) ? AM_LOC_EXCESS : mism_t[1] >= 2 ? AM_GS_MISMATCH : mism_t[0] >= 2 ? AM_LOC_MISMATCH : 0;
    if (gf != gf_last) { gf_last = gf; gf_t = 0; } else gf_t = std::fmin(gf_t + t, 100.0);
    int fd = 0, fd_i = -1;
    for (int i = 0; i < 7; i++) { if (fd_age[i] >= 0) { fd_age[i] = std::fmin(fd_age[i] + t, 100.0); if (fd_i < 0) fd_i = i; } }
    fd_wt = std::fmax(0, fd_wt - t); if (fd_i >= 0) fd = FD_ORD[fd_i];
    f.fd_white = fd_wt > 0; if (f.fd_white) fd = fd_wmsg;
    f.fd_flash = !f.fd_white && fd && fd_age[fd_i] < 5;
    en_t = std::fmax(0, en_t - t); if (en_t <= 0) en_msg = 0;
    if (!pwr) { fd = 0; f.fd_white = f.fd_flash = false; }
    f.st_msg = st; f.st_flash = st_fl; f.gf_msg = gf; f.gf_flash = gf && (gf_t < 5 || gf == AM_GS_EXCESS || gf == AM_LOC_EXCESS); f.fd_msg = fd; f.en_msg = tcs || ap ? 0 : en_msg;
    // test outputs: AfcsMsg code, negative = flashing; the FD field has its state apart (0 none, 1 yellow flashing, 2 yellow, 3 white)
    static int l_fld[6] = {-1, -1, -1, -1, -1, -1};
    if (l_fld[0] < 0) { l_fld[0] = lv("DH8D_AFCS_MSG_ST"); l_fld[1] = lv("DH8D_AFCS_MSG_GF"); l_fld[2] = lv("DH8D_AFCS_MSG_FD"); l_fld[3] = lv("DH8D_AFCS_MSG_FDST"); l_fld[4] = lv("DH8D_AFCS_MSG_EN"); l_fld[5] = lv("DH8D_AFCS_MSG_DU"); }
    lvs(l_fld[0], st_fl ? -st : st); lvs(l_fld[1], f.gf_flash ? -gf : gf); lvs(l_fld[2], fd); lvs(l_fld[3], !fd ? 0 : f.fd_white ? 3 : f.fd_flash ? 1 : 2);
    lvs(l_fld[4], f.en_msg); lvs(l_fld[5], f.du_flash ? -f.du_msg : f.du_msg);
  }
  // single message (L:DH8D_AFCS_MSG, study page of the tablet): the most important one
  const int msg = dis_msg && dis_flash ? dis_msg : f.afcs_fail ? AM_AFCS_FAIL : f.st_msg ? f.st_msg : f.fd_msg ? f.fd_msg : f.gf_msg ? f.gf_msg : f.du_msg;
  f.msg = msg; f.msg_flash = msg && msg == dis_msg && dis_flash;
  std::snprintf(f.msg_txt, sizeof f.msg_txt, "%s", afcs_msg_text(msg));
  fma_text();
  lvs(lv_msg, f.msg_flash ? -msg : msg);
  {
    static int l_new[2] = {-1, -1};
    if (l_new[0] < 0) { l_new[0] = lv("DH8D_FMA_LAT_NEW"); l_new[1] = lv("DH8D_FMA_VERT_NEW"); }
    fma_pwr_t = pwr ? std::fmin(fma_pwr_t + t, 100.0) : 0;
    for (int i = 0; i < 2; i++) {
      char k[20]; size_t j = 0;
      for (const char *p = i ? f.vert_txt : f.lat_txt; *p && j + 1 < sizeof k; p++)
        if ((*p < '0' || *p > '9') && *p != '+' && *p != '-' && *p != ' ') k[j++] = *p;   // blanks too: they stand for missing figures (VS  - 800)
      k[j] = 0;
      if (std::strcmp(k, fma_key[i]) != 0) { std::memcpy(fma_key[i], k, sizeof k); fma_new[i] = k[0] && fma_pwr_t > 8 ? 5 : 0; }
      else fma_new[i] = std::fmax(0.0, fma_new[i] - t);
      lvs(l_new[i], fma_new[i] > 0 ? 1 : 0);
    }
    f.lat_new = fma_new[0]; f.vert_new = fma_new[1];
  }
  // test probes: L:DH8D_FMA_VNAV (1 VNAV PATH, 2 VNAV ALT*, 3 VNAV ALT engaged; + 10 VNAV armed), L:DH8D_FMS_TOD (nm to the top of descent of the coupled FMS, -1 none),
  // L:DH8D_FMS_VALRT (vertical alert of the coupled FMS)
  {
    static int l_vt = -1, l_tod, l_valrt;
    if (l_vt < 0) { l_vt = lv("DH8D_FMA_VNAV"); l_tod = lv("DH8D_FMS_TOD"); l_valrt = lv("DH8D_FMS_VALRT"); }
    lvs(l_vt, (!std::strcmp(f.vert_txt, "VNAV PATH") ? 1 : !std::strcmp(f.vert_txt, "VNAV ALT*") ? 2 : !std::strcmp(f.vert_txt, "VNAV ALT") ? 3 : 0) + (std::strstr(f.vert_arm_txt, "VNAV") ? 10 : 0));
    const int cf = ns.rx >= 2 ? ns.rx - 1 : (a.cpl_right ? 2 : 1);
    lvs(l_tod, FMSV.on && FMSV.tod_nm > 0 ? std::round(FMSV.tod_nm * 10) / 10 : -1);
    lvs(l_valrt, dh8::avx::fms::vnav_alert_flags(cf) & 1);
  }

  a.ap = ap; a.fd = f.fd; a.fd_pitch = fd_p; a.fd_bank = fd_b; a.bank_half = false;
  a.hdg = lat == L_HDG_SEL || lat == L_HDG_HOLD; a.lnav = lat == L_LNAV;
  a.nav = lat == L_VOR || lat == L_VOR_OS || lat == L_LOC || lat == L_LNAV; a.nav_arm = lat_arm == L_VOR || lat_arm == L_LOC;
  a.appr = lat == L_VOR_APP || lat == L_VOR_APP_OS || (lat == L_LOC && (vert == V_GS || (vert_arm & VA_GS))); a.appr_arm = lat_arm == L_VOR_APP || (lat_arm == L_LOC && (vert_arm & VA_GS));
  a.gs = vert == V_GS; a.gs_arm = (vert_arm & VA_GS) != 0; a.bc = lat == L_BC || lat_arm == L_BC;
  a.alt = vert == V_ALT || vert == V_ALT_CAP; a.altsel = (vert_arm & VA_ALTSEL) != 0 || vert == V_ALT_CAP; a.altsel_arm = (vert_arm & VA_ALTSEL) != 0;
  a.vs = vert == V_VS; a.ias = vert == V_IAS; a.vnav = vert == V_VNAV; a.ga = vert == V_GA;
  a.vs_tgt = vs_ref; a.ias_tgt = ias_ref; a.alt_tgt = alt_ref;
  a.ap_disc_warn = f.ap_disc;

  // the mode keys carry no lamp; both pointers beside AP / YD while engaged, the arrow of the coupled side beside HSI SEL, both in the dual FD
  lamp(FG_AP_PTR, pwr && a.ap); lamp(FG_YD_PTR, pwr && a.yd); lamp(FG_HSI_L, pwr && (!a.cpl_right || f.dual_fd)); lamp(FG_HSI_R, pwr && (a.cpl_right || f.dual_fd));
  lvs(lv_lat, lat); lvs(lv_vert, vert); lvs(lv_lat_arm, lat_arm); lvs(lv_vert_arm, vert_arm);
  lvs(lv_apeng, ap); lvs(lv_ydeng, a.yd); lvs(lv_disc, f.ap_disc ? 1 : 0);
  lvs(lv_fdp, std::round(fd_p * 100) / 100); lvs(lv_fdb, std::round(fd_b * 100) / 100);
  lvs(lv_snd_disc, aural_t > 0 ? 1 : 0); lvs(lv_altalert, alt_alert);
  static int lv_src[2] = {-1, -1}, lv_cpl = -1, lv_half = -1, lv_tcs = -1, lv_fd = -1;
  if (lv_cpl < 0) { lv_src[0] = lv("DH8D_NAV_SRC1"); lv_src[1] = lv("DH8D_NAV_SRC2"); lv_cpl = lv("DH8D_AFCS_CPL"); lv_half = lv("DH8D_AFCS_HALF_BANK"); lv_tcs = lv("DH8D_AFCS_TCS"); lv_fd = lv("DH8D_AFCS_FD"); }
  lvs(lv_src[0], a.nav_src[0]); lvs(lv_src[1], a.nav_src[1]); lvs(lv_cpl, side); lvs(lv_half, 0); lvs(lv_tcs, tcs ? 1 : 0); lvs(lv_fd, f.fd ? 1 : 0);
}

// ---- state slots (keep.h)
DH8D_KEEP(afcs) {
  KEEP(alt_still_t, alt_phase);
  Afcs &a = S.ap; Disp &d = S.di;
  KEEP(a.hdg_bug, a.vs_tgt, a.ias_tgt, a.crs, a.baro, a.baro_std, a.nav_src, a.bank_half, a.cpl_right, a.alt_sel);
  KEEP(d.pfd_fmt, d.mfd_fmt, d.mfd_sys, d.range, d.brg, d.efis_brt, d.mfd_brt, d.wx_brt, d.arc, d.wx, d.terr, d.tcas, d.data, d.terr_auto, d.nd_ils, d.ed_sys);
  KEEP(fgm, sens_ok, bad, alt_sel_last, alt_alert, du_msg, du_t, g_afcs_fail, g_ctrl_inop);
  KEEP(a.ap, a.yd, a.fd, a.hdg, a.nav, a.nav_arm, a.appr, a.appr_arm, a.gs, a.gs_arm, a.bc, a.alt, a.altsel, a.altsel_arm, a.vs, a.ias, a.lnav, a.fd_pitch, a.fd_bank, a.vnav, a.ga, a.tcs, a.alt_tgt, a.ap_disc_warn);
  KEEP(lat, vert, lat_arm, vert_arm, lat_acq, vert_acq, hold_hdg, hold_roll, pitch_ref, ias_ref, vs_ref, alt_ref, wl_t, acq_t, vacq_t, dev_int, cap_k, gsdev_prev, dgs);
  KEEP(fd_p, fd_b, ap_p, ap_lag, vert_was, alpha_f, vs_int, gs_seen, ap, ie, ir, trim_set, trim_bad, flap_last, air_t, altsel_hold, yd_pos, vnav_level, dual_was);
  KEEP(yd_stuck, dis_msg, dis_flash, dis_msg_t, aural_t, en_msg, en_t, fail_msg, fail_t);
  if (k.here()) { KEEP(sig_lost, gs_lost); return; }
  if (k.gnd) return;
  // in the air at another place or altitude: the same modes with their pitch, speed and vertical speed; altitude and heading are held where the aircraft is now
  if ((vert == V_ALT || vert == V_ALT_CAP) && std::fabs(alt_ref - S.alt) > 150) { vert = V_ALT; vert_acq = false; alt_ref = clamp(std::round(S.alt / 100) * 100, 0, 27000); a.alt_tgt = alt_ref; }
  if (lat == L_ROLL_HOLD) lat_basic(); else hold_hdg = lat == L_HDG_HOLD ? S.hdg_m : track();
  fd_p = ap_p = S.pitch; fd_b = S.bank; vs_int = NAN;
}
// ---- end of state slots

}  // namespace dh8d

DH8D_SYSTEM(afcs, ::dh8d::O_AFCS, ::dh8d::init, ::dh8d::update)
