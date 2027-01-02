#include "cb.h"
#include "keep.h"
#include "dh8d.h"
#include "pwr.h"
#include "sys.h"
#include "walk.h"

namespace dh8d {
// remembered between frames and stored with a state (end of the file)
static bool vane_lost[2] = {false, false};

Warn2 W2;
static int lv_fspm[2] = {-1, -1}, lv_fpush = -1, lv_ratest = -1, lv_spm = -1;
static double test_t[2] = {0, 0}, test_held = 0;
static bool test_incomplete = false, ac_seen[2] = {false, false};

static AV a_aoa{"INCIDENCE ALPHA", "degrees", 0}, a_flaps{"FLAPS HANDLE INDEX", "number", 0};
static AV a_gpos[3] = {{"GEAR CENTER POSITION", "percent over 100", 0}, {"GEAR LEFT POSITION", "percent over 100", 0}, {"GEAR RIGHT POSITION", "percent over 100", 0}};
static AV a_gear{"GEAR HANDLE POSITION", "bool", 0}, a_park{"BRAKE PARKING POSITION", "bool", 0};
static AV a_etrim{"ELEVATOR TRIM PCT", "percent over 100", 0};
static AV a_prate{"ROTATION VELOCITY BODY X", "degrees per second", 0}, a_nz{"G FORCE", "gforce", 0};
static int lv_shaker = -1, lv_pusher = -1, lv_ovspd = -1, lv_tocfg = -1, lv_stall = -1;
static int lv_to_test = -1, lv_push_off = -1, lv_adc_test = -1, lv_fshk[2] = {-1, -1};
static double vane_aoa[2] = {0, 0};   // what AoA vane 1 / 2 reads (ice makes it stiff, then stuck)
static int lv_vice[2] = {-1, -1};
static double shaker_hold = 0, adc_test_t = 0;

static void init() {
  lv_shaker = lv("DH8D_AUR_SHAKER"); lv_ovspd = lv("DH8D_AUR_OVSPD"); lv_tocfg = lv("DH8D_AUR_TOCFG");
  lv_pusher = lv("DH8D_STALL_PUSHER"); lv_stall = lv("DH8D_STALL_WARN");
  lv_to_test = lv("DH8D_TO_WARN_TEST"); lv_push_off = lv("DH8D_PUSHER_OFF"); lv_adc_test = lv("DH8D_ADC_TEST");
  lv_fspm[0] = lv("DH8D_FAIL_STALL1_SYST_FAIL"); lv_fspm[1] = lv("DH8D_FAIL_STALL2_SYST_FAIL"); lv_fpush = lv("DH8D_FAIL_PUSHER_SYST_FAIL");
  lv_fshk[0] = lv("DH8D_FAIL_SHAKER1"); lv_fshk[1] = lv("DH8D_FAIL_SHAKER2");
  lv_ratest = lv("DH8D_STALL_TEST_RA"); lv_spm = lv("DH8D_SPM");
}

static const double F_DEG[5] = {0, 5, 10, 15, 35};
static const double AOA_SH[5] = {12.5, 12.0, 12.0, 11.2, 9.7};
// the pusher comes after the aerodynamic stall, stays engaged until the AoA is back below the shaker angle and is limited by radio altitude, speed, bank,
// pitch attitude and load factor (angles: estimate)
static const double AOA_PU[5] = {17.5, 17.5, 17.5, 17.0, 16.0};
static const double AOA_ICE = 4.4;
static double by_flap(const double *v, double deg) {
  if (deg <= F_DEG[0]) return v[0];
  for (int i = 1; i < 5; i++) if (deg <= F_DEG[i]) return v[i - 1] + (v[i] - v[i - 1]) * (deg - F_DEG[i - 1]) / (F_DEG[i] - F_DEG[i - 1]);
  return v[4];
}
static AV a_flap_deg{"TRAILING EDGE FLAPS LEFT ANGLE", "degrees", 0};
static const double VFE[5] = {999, 200, 181, 172, 158};   // flap 0 has no VFE (VMO / MMO limit it)
// VMO by pressure altitude: 245 KIAS to 8000 ft, 282 at 10000, 286 at 18000, 275 at 20000, 248 at 25000
static double vmo(double alt) {
  static const double A[6] = {8000, 10000, 18000, 20000, 25000, 99999}, V[6] = {245, 282, 286, 275, 248, 248};
  if (alt <= A[0]) return V[0];
  for (int i = 1; i < 6; i++) if (alt <= A[i]) return V[i - 1] + (V[i] - V[i - 1]) * (alt - A[i - 1]) / (A[i] - A[i - 1]);
  return V[5];
}

static double cfg_spl_t = 0;
static void update() {
  const double t = dt();
  const bool dc = S.el.dc_any();
  const double fl = clamp(a_flaps.get(), 0, 4);
  const int fi = (int)std::lround(fl);
  // ---------------------------------------------------------------- stall warning / shaker / pusher
  const double fdeg = clamp(a_flap_deg.get(), 0, 35);
  const double ice = on(REF_SPD) ? AOA_ICE : 0.0;
  const double th = by_flap(AOA_SH, fdeg) - ice, th_push = by_flap(AOA_PU, fdeg);
  const double aoa = a_aoa.get();
  W2.aoa = aoa; W2.aoa_shaker = th;
  // an iced vane (ice.cpp L:DH8D_AOA1/2_ICE, no vane heat) follows the flow slower from 30 % on and is stuck from 90 % (estimate)
  for (int i = 0; i < 2; i++) {
    if (lv_vice[i] < 0) lv_vice[i] = lv(i ? "DH8D_AOA2_ICE" : "DH8D_AOA1_ICE");
    const double vi = S.on_ground ? 0 : lvg(lv_vice[i]);
    static int lv_vst[2] = {-1, -1}; if (lv_vst[i] < 0) lv_vst[i] = lv(i ? "DH8D_FAIL_AOA_VANE2" : "DH8D_FAIL_AOA_VANE1");   // = 1: the vane is jammed
    if (vi < 0.9 && lvg(lv_vst[i]) < 0.5 && !walk::vane(i)) vane_aoa[i] = lag(vane_aoa[i], aoa, 20 * std::fmax(0, vi - 0.3), t);
    static int lv_va[2] = {-1, -1}; if (lv_va[i] < 0) lv_va[i] = lv(i ? "DH8D_VANE2_AOA" : "DH8D_VANE1_AOA");   // test output, deg
    lvs(lv_va[i], std::round(vane_aoa[i] * 10) / 10);
  }
  const bool air = !S.on_ground && S.ra > 10;
  // two SPMs: power, failure hooks, AoA vane heat (in flight only), each its own shaker
  // SPM 1 / 2 on L / R MAIN through the STALL WARN 1 / 2 breakers
  const bool spm_pwr[2] = {eqp(EQ_STALL1), eqp(EQ_STALL2)};
  bool spm_ok[2], vane_ok[2], sh_ch[2], test[2], shk_ok[2];
  static double gnd_t = 60; gnd_t = S.on_ground ? std::fmin(60, gnd_t + t) : 0;
  const bool tsw[2] = {on(STALL_TEST1), on(STALL_TEST2)};
  for (int i = 0; i < 2; i++) {
    spm_ok[i] = spm_pwr[i] && lvg(lv_fspm[i]) < 0.5;
    // vane heater (AC side bus) monitored by its SPM: a heater lost in flight = vane invalid. The
    // monitor arms once the heater has been powered in this DC power cycle (no heater current seen = not monitored).
    const bool ac = (i ? S.el.v_ac_r : S.el.v_ac_l) > 100 && !cb_off(i ? CB_VANE2_HT : CB_VANE1_HT);
    if (!dc) ac_seen[i] = false; else if (ac) ac_seen[i] = true;
    vane_ok[i] = S.on_ground || ac || !ac_seen[i];
    test[i] = tsw[i] && S.on_ground && spm_ok[i];
    test_t[i] = test[i] ? test_t[i] + t : 0;
    shk_ok[i] = lvg(lv_fshk[i]) < 0.5;
    // faults that do not stop the stall warning (shaker motor, vane heater lost in flight) light #n STALL SYST FAIL only 30 s after the landing
    bool (&vane_f)[2] = vane_lost;
    if (!vane_ok[i]) vane_f[i] = true; else if (!dc || ac || !S.on_ground) vane_f[i] = false;
    W2.spm_fail[i] = dc && (!spm_ok[i] || ((!shk_ok[i] || vane_f[i]) && gnd_t > 30));
  }
  // a single SPM with a cold vane falls back to the other vane for its shaker; both vanes cold = no AoA at all
  const bool aoa_ok = vane_ok[0] || vane_ok[1];
  const double av[2] = {vane_aoa[vane_ok[0] ? 0 : 1], vane_aoa[vane_ok[1] ? 1 : 0]};
  for (int i = 0; i < 2; i++) sh_ch[i] = spm_ok[i] && shk_ok[i] && ((air && aoa_ok && av[i] > th) || test[i]);
  // test sequence: held 10 s = complete; released earlier = incomplete (PUSHER SYST FAIL until a complete test)
  const bool testing = test[0] || test[1];
  if (testing) { test_held = std::fmax(test_t[0], test_t[1]); if (test_held >= 10) test_incomplete = false; }
  else if (test_held > 0) { if (test_held < 10) test_incomplete = true; test_held = 0; }
  if (!dc) test_incomplete = false;                       // SPM power-up clears the test result (estimate)
  // radio altimeter test signal: above 500 ft, then down to 50 ft and held there (timing estimated)
  {
    const double tt = std::fmax(test_t[0], test_t[1]);
    W2.ra_test = !testing ? -1 : tt < 2 ? 600 * tt / 2 : tt < 4.5 ? 600 - (550 * (tt - 2) / 2.5) : 50;
  }
  bool shaker = dc && (sh_ch[0] || sh_ch[1]);
  if (shaker) shaker_hold = 0.5; else if (shaker_hold > 0) { shaker_hold -= t; shaker = dc; }   // no chatter at the edge
  // pusher: AOA_PU (earlier with a fast pitch-up) until the AoA is below the shaker angle
  const double lead = clamp(a_prate.get() * -0.3, 0, 1.5);   // body X rate: nose up is negative in MSFS
  static int lv_adf[2] = {-1, -1}; if (lv_adf[0] < 0) { lv_adf[0] = lv("DH8D_FAIL_IAS_FAIL_1"); lv_adf[1] = lv("DH8D_FAIL_IAS_FAIL_2"); }
  static double dis_t = 0; dis_t = air && vane_ok[0] && vane_ok[1] && std::fabs(vane_aoa[0] - vane_aoa[1]) > 4 ? dis_t + t : 0;
  const bool in_ok = dis_t < 1 && !(lvg(lv_adf[0]) > 0.5 && lvg(lv_adf[1]) > 0.5);
  W2.pusher_avail = dc && in_ok && eqp(EQ_PUSHER) && spm_ok[0] && spm_ok[1] && vane_ok[0] && vane_ok[1] && shk_ok[0] && shk_ok[1] && lvg(lv_fpush) < 0.5 && lvg(lv_push_off) < 0.5;
  // PUSHER SYST FAIL: the pusher lost for a reason other than the SHUT OFF switchlight (warn.cpp adds that one)
  W2.pusher_fail = dc && (!in_ok || (!(spm_ok[0] && spm_ok[1] && vane_ok[0] && vane_ok[1] && shk_ok[0] && shk_ok[1]) || lvg(lv_fpush) > 0.5) || test_incomplete);
  // limits: above 200 ft, below 215 kt; estimates: bank 90 deg, pitch -25 .. +60 deg, load factor 0.5 g
  static bool push_on = false; const double nz = a_nz.get();
  const bool lim = S.ra > 200 && S.ias < 215 && std::fabs(S.bank) < 90 && S.pitch > -25 && S.pitch < 60 && (nz == 0 || nz > 0.5);   // no G data: 1 g
  const double pa = 0.5 * (av[0] + av[1]);   // average of the two vanes
  push_on = W2.pusher_avail && air && lim && sh_ch[0] && sh_ch[1] && (push_on ? pa > th : pa + lead > th_push);
  const bool pusher = push_on;
  W2.shaker = shaker; W2.pusher = pusher; W2.stall_warn = shaker;
  W2.shaker_ch[0] = sh_ch[0]; W2.shaker_ch[1] = sh_ch[1];
  lvs(lv_ratest, W2.ra_test);
  lvs(lv_spm, (spm_ok[0] ? 1 : 0) + (spm_ok[1] ? 2 : 0) + (W2.pusher_avail ? 4 : 0) + (sh_ch[0] ? 8 : 0) + (sh_ch[1] ? 16 : 0));
  // ---------------------------------------------------------------- overspeed (VMO by altitude / MMO 0.60, VFE, VLE 215 / VLO 200)
  const double vfe = VFE[fi];
  // gear limit as on the PFD speed tape: 215 KIAS down and locked (VLE), 200 in transit (VLO), none up and locked
  const double g0 = a_gpos[0].get(), g1 = a_gpos[1].get(), g2 = a_gpos[2].get();
  const bool g_down = g0 > 0.98 && g1 > 0.98 && g2 > 0.98, g_up = g0 < 0.02 && g1 < 0.02 && g2 < 0.02;
  const bool gear_dn = !(g_up && a_gear.get() < 0.5);
  const double vgear = g_down && a_gear.get() > 0.5 ? 215 : 200;   // lever against the legs (doors cycling) = in transit
  bool fast = false;
  for (int s = 0; s < 2; s++) {
    const int u = adc_unit(s);
    const double v = SX.adc_ias[u], m = S.ias > 1 ? S.mach * v / S.ias : 0;
    fast = fast || v > vmo(S.alt + SX.adc_alt_err[u]) + 1 || m > 0.605 || (fi > 0 && v > vfe + 1) || (gear_dn && v > vgear + 1);
  }
  W2.ovspd = dc && !S.on_ground && fast;
  // ADC functional test (L:DH8D_ADC_TEST 1 / 2 held on the ground) sounds the overspeed warning after 5 s
  adc_test_t = dc && S.on_ground && (lvg(lv_adc_test) > 0.5 || std::lround(ctl(ADC_TEST)) != 1) ? adc_test_t + t : 0;   // 1 = OFF
  if (adc_test_t > 5) W2.ovspd = true;
  // ---------------------------------------------------------------- takeoff configuration (power levers advanced on the ground)
  const bool pl_up = PW.pl[0] > 0.6 || PW.pl[1] > 0.6;
  // ELEVATOR TRIM PCT + = nose up, 1.0 = 12 deg. The take-off band runs from 1 deg NU (aft CG) to 5 deg NU (forward CG), a quarter to three quarters of a
  // degree of margin
  const double trim = a_etrim.get();
  const bool bad_trim = trim < 0.25 / 12.0 || trim > 5.75 / 12.0;
  // spoilers: the panels themselves, both wings up = ground position (one wing alone = roll control). The MSFS spoiler handle is no part of this aircraft
  const auto up = [](int l, int r) { return std::fmin(SX.splr[l], SX.splr[r]) > 0.1; };
  double &spl_t = cfg_spl_t;                                                       // the panels need a moment to go down when the power comes up
  spl_t = SX.splr_gnd[0] || SX.splr_gnd[1] || up(0, 3) || up(1, 2) ? spl_t + dt() : 0;
  const bool bad_spl = spl_t > 0.5;
  const bool bad_flap = fi < 1 || fi > 3, bad_cl = S.en.cl[0] < 3.5 || S.en.cl[1] < 3.5, bad_park = a_park.get() > 0.5;
  const bool bad_cfg = bad_flap || bad_park || on(GUST_LOCK) || bad_spl || bad_trim || bad_cl;
  // T/O WARN TEST (L:DH8D_TO_WARN_TEST held, ground): the horn sounds only if the configuration is wrong (test failed)
  const bool to_test = lvg(lv_to_test) > 0.5;
  const bool was_cfg = W2.to_cfg;
  W2.to_cfg = dc && S.on_ground && (pl_up || to_test) && bad_cfg;
  if (W2.to_cfg && !was_cfg)
    dh8::log("dh8d: take-off warning:%s%s%s%s%s%s | trim %.2f deg flap %d levers %.1f %.1f gs %.0f", bad_flap ? " flaps" : "", bad_park ? " parking brake" : "", on(GUST_LOCK) ? " control lock" : "",
          bad_spl ? " spoilers" : "", bad_trim ? " trim" : "", bad_cl ? " condition levers" : "", trim * 12, fi, S.en.cl[0], S.en.cl[1], S.gs);
  // landing configuration: below 1000 ft RA with both power levers back to FLT IDLE and the gear not down (the CWP
  // gear horn in cwp.cpp drives the horn; this flag is for the EGPWS / displays)
  W2.ldg_cfg = dc && !S.on_ground && S.ra < 1000 && !gear_dn && PW.pl[0] < 0.3 && PW.pl[1] < 0.3;
  lvs(lv_shaker, shaker); lvs(lv_pusher, pusher); lvs(lv_stall, shaker);
  lvs(lv_ovspd, W2.ovspd); lvs(lv_tocfg, W2.to_cfg);
}

// ---- state slots (keep.h)
DH8D_KEEP(stall) {
  KEEP(vane_lost);
  KEEP(vane_aoa, shaker_hold, cfg_spl_t); }
// ---- end of state slots

}  // namespace dh8d

DH8D_SYSTEM(stall, ::dh8d::O_CWP - 7, ::dh8d::init, ::dh8d::update)
