#include "sys.h"
#include "keep.h"
#include "cb.h"
#include "cabin.h"
#include "rec.h"
#include "dh8d.h"
#include "efb/efb.h"
#include "sound_mech.gen.h"
#include <cstdio>
#include <cmath>
#ifndef DH8_MSFS2020
#include <MSFS/MSFS_Camera.h>
#endif

namespace dh8d {

double emer_batt();   // lights.cpp: charge of the emergency light power units, 0..1

namespace mech { void click_at(int zone, int kind); }
namespace cabin {
enum Z { CEIL, SIDE, ENT, STEP, GAL, LAV, READL, READR, EMER, FLOOR, BELT, SMOKE, CALLP, CALLF, CALLL, CALLA, OCC, WARD, NIGHT, ACCR, ACCG, ACCB, Z_N };
static const char *const kLv[Z_N] = {"DH8D_CABL_CEIL", "DH8D_CABL_SIDE", "DH8D_CABL_ENT", "DH8D_CABL_STEP", "DH8D_CABL_GAL", "DH8D_CABL_LAV", "DH8D_CABL_READL", "DH8D_CABL_READR", "DH8D_CABL_EMER",
                                     "DH8D_CABL_FLOOR", "DH8D_CABL_BELT", "DH8D_CABL_SMOKE", "DH8D_CABL_CALLP", "DH8D_CABL_CALLF", "DH8D_CABL_CALLL",
                                     "DH8D_CABL_CALLA", "DH8D_CABL_OCC", "DH8D_CABL_WARD", "DH8D_CABL_NIGHT", "DH8D_CABL_ACCR", "DH8D_CABL_ACCG", "DH8D_CABL_ACCB"};
static int id[Z_N]; static double last[Z_N];
static int l_en, l_show, l_always, l_door, l_night, l_aft, l_lav, l_pax, l_call, l_chime, l_belts, l_smoke;
static const double kCabZ0 = -8.6, kCabZ1 = 11.38;   // passenger cabin, m from the datum: aft bulkhead .. flight deck door
static const int kPot0 = 20, kPots = 10;
static double pot[kPots];
static AV a_cam{"CAMERA STATE", "number", 0}, a_vtype{"CAMERA VIEW TYPE AND INDEX", "number", 0}, a_vidx{"CAMERA VIEW TYPE AND INDEX", "number", 1};
static const int kCabinView0 = 8;   // cameras.cfg: instrument views 0..7 = flight deck, from 8 on = cabin

// a tube: strike with two short flickers, then up to its level; led = no flicker, slow fade
struct Tube { double v = 0, t = 0; bool lit = false; };
static Tube lamps[9]; static double strip_charge = 0.5;   // light stored in the floor strips
static double tube(Tube &q, double want, double d, double delay, bool led) {
  if (want < 0.004) { q.lit = false; q.v *= std::exp(-d / (led ? 0.8 : 0.07)); if (q.v < 0.003) q.v = 0; return q.v; }
  if (!q.lit) { q.lit = true; q.t = q.v > 0.05 || led ? 9 : 0; }
  q.t += d;
  const double s = q.t - delay;
  if (s < 0) return q.v = 0;
  if (s < 0.42) return q.v = want * (s < 0.09 ? 0.55 : s < 0.20 ? 0.06 : s < 0.29 ? 0.70 : 0.12);
  q.v += (want - q.v) * (1 - std::exp(-d / (led ? 1.2 : 0.35)));
  return q.v;
}
static void pub(int z, double v) {
  v = std::round(clamp(v, 0, 1) * 500) / 500;
  if (v != last[z]) { last[z] = v; lvs(id[z], v); }
}
// brightness from the voltage behind the breaker: ballasts hold their light down to about 22 V and go out at 18 V
static double k(int cb) { const double v = cbp(cb) ? cb_v(cb) : 0; return v >= 22 ? 1 : v <= 18 ? 0 : 0.4 + 0.15 * (v - 18); }
static double fade(double &x, double to, double rate, double d) { return x = approach(x, to, rate, d); }

// overhead bins (click boxes on the doors, L:DH8D_CAB_BIN_L01.. / R01..): the latch when a door is worked, the stop when it has arrived (100 frames at 45 per second)
constexpr int kBinL = 11, kBinR = 10, kBins = kBinL + kBinR;
static int l_bin[kBins]; static double bin_pos[kBins], bin_t = 0;
static void bins(double d) {
  const bool heard = lvg(l_en) > 0.5;                       // no cabin (tablet): no sound from it
  for (int i = 0; i < kBins; i++) {
    const double want = lvg(l_bin[i]) > 0.5 ? 1 : 0, was = bin_pos[i];
    if (bin_t < 2) { bin_pos[i] = want; continue; }        // the saved state is being loaded: no sound
    if (want == was) continue;
    bin_pos[i] = want > was ? std::fmin(1, was + 0.45 * d) : std::fmax(0, was - 0.45 * d);
    if (!heard) continue;
    if (was == 0 || was == 1) mech::click_at(mech::Z_P, mech::K_HATCH);
    else if (bin_pos[i] == want) mech::click_at(mech::Z_P, want > 0.5 ? mech::K_PULL : mech::K_PUSH);
  }
  if (bin_t < 2) bin_t += d;
}

// ---- attendant's master panel + interphone: keys, lights
enum K { K_CF, K_TEST, K_UP, K_DN, K_OVH, K_DOVH, K_PSUT, K_SIDE, K_DSIDE, K_PSU, K_BOARD, K_LAV, K_STAIR, K_ACC, K_NVS, K_PAUSE, K_MUS, K_ATT, K_CALL, K_PA, K_EMER, K_N };
static const char *const kKey[K_N] = {"DH8D_FAP_TEMP_DISPLAY", "DH8D_FAP_DISPLAY_TEST", "DH8D_FAP_TEMP_UP", "DH8D_FAP_TEMP_DN", "DH8D_FAP_CABIN_OVERHD", "DH8D_FAP_DIM_OVERHD", "DH8D_FAP_PSU_TEST",
                                      "DH8D_FAP_CABIN_SIDEWALL", "DH8D_FAP_DIM_SIDEWALL", "DH8D_FAP_PSU", "DH8D_FAP_BOARDING", "DH8D_FAP_LAVATORY", "DH8D_FAP_AIRSTAIR", "DH8D_FAP_ACCENT", "DH8D_FAP_NVS", "DH8D_FAP_NVS_PAUSE", "DH8D_FAP_BOARDING_MUSIC",
                                      "DH8D_ICU_ATT", "DH8D_ICU_CALL", "DH8D_ICU_PA", "DH8D_ICU_EMER"};
static int l_key[K_N]; static bool k_was[K_N], k_hit[K_N];
struct Out { int id = -1; double v = -1; void set(double x) { if (x != v) lvs(id, v = x); } };   // written when it changes
static Out o_lt[K_N], o_mus[3], o_c, o_f, o_inop, o_fa, o_s10, o_s1, o_temp, o_ton, o_bar, o_act, o_pa, o_fdc, o_ppwr;
static int l_sw[7], l_isf, l_nvs, l_pause, l_fnvs, l_cvr, l_pac[2], l_fdpa, l_latch, l_ward, l_smk, l_srst, l_stest;   // l_sw: CEIL, SIDE, READ, BOARD, LAV_LT, AIRSTAIR, ACCENT
static bool dim[2] = {false, false}, psu_test = false;
static int bias = 0;                                         // warm / cool, -5 .. 5
static bool nvs_inop() { return lvg(l_nvs) > 0.5 && (lvg(l_fnvs) > 0.5 || ((S.en.np[0] > 400 || S.en.np[1] > 400) && S.el.v_ac_l < 100 && S.el.v_ac_r < 100)); }
static int seg(int n) { static const int T7[10] = {63, 6, 91, 79, 102, 109, 125, 7, 127, 111}; return n < 0 ? 0 : T7[n % 10]; }
static void keys() {
  for (int i = 0; i < K_N; i++) { const bool v = lvg(l_key[i]) > 0.5; k_hit[i] = v && !k_was[i]; k_was[i] = v; }
}
static void panel(bool ann) {
  // a lighting key and its light live with the circuit they switch: BOARDING on the battery section, the others with the main buses
  const bool pl[2] = {cbp(CB_CABIN_LTS_SW), cbp(CB_SIDEWALL_CONT)}, psu = cbp(CB_READ_LTS_L) || cbp(CB_READ_LTS_R);
  const bool pk[5] = {psu, cbp(CB_BOARD_LTS), cbp(CB_LAVATORY), cbp(CB_AIRSTAIR_LTS), pl[0]};
  static const Ctl kC[2] = {CAB_CEIL, CAB_SIDE}; static const int kOn[2] = {K_OVH, K_SIDE}, kDim[2] = {K_DOVH, K_DSIDE};
  if (!psu) psu_test = false;
  for (int i = 0; i < 2; i++) {
    double v = ctl(kC[i]);
    if (v > 0.5) dim[i] = v < 1.5;
    if (pl[i] && k_hit[kOn[i]]) lvs(l_sw[i], v = v > 0.5 ? 0 : dim[i] ? 1 : 2);
    if (pl[i] && k_hit[kDim[i]] && v > 0.5) { dim[i] = !dim[i]; lvs(l_sw[i], v = dim[i] ? 1 : 2); }
    o_lt[kOn[i]].set(pl[i] && v > 0.5); o_lt[kDim[i]].set(pl[i] && v > 0.5 && v < 1.5);
  }
  static const Ctl kT[5] = {CAB_READ, CAB_BOARD, CAB_LAV_LT, CAB_AIRSTAIR, CAB_ACCENT}; static const int kK[5] = {K_PSU, K_BOARD, K_LAV, K_STAIR, K_ACC};
  for (int i = 0; i < 5; i++) {
    bool v = on(kT[i]);
    if (pk[i] && k_hit[kK[i]]) lvs(l_sw[2 + i], (v = !v) ? 1 : 0);
    o_lt[kK[i]].set(pk[i] && v);
  }
  if (psu && k_hit[K_PSUT]) psu_test = !psu_test;
  o_lt[K_PSUT].set(psu_test);
  // cabin temperature
  const bool test = ann && k_was[K_TEST];
  if (ann && k_hit[K_CF]) lvs(l_isf, lvg(l_isf) > 0.5 ? 0 : 1);
  if (ann && CA.fa_ctl) bias += k_hit[K_UP] - k_hit[K_DN];
  bias = bias > 5 ? 5 : bias < -5 ? -5 : bias;
  CA.fa_pos = (bias + 5) / 10.0;
  const bool f = lvg(l_isf) > 0.5;
  const int t = (int)std::lround(clamp(f ? S.ai.cab_t * 1.8 + 32 : S.ai.cab_t, -9, 99));
  o_temp.set(t); o_ton.set(ann);
  o_s10.set(!ann ? 0 : test ? 127 : t < 0 ? 64 : t < 10 ? 0 : seg(t / 10)); o_s1.set(!ann ? 0 : test ? 127 : seg(std::abs(t) % 10));
  o_bar.set(!ann ? 0 : test ? 10 : 5 + bias);
  o_c.set(ann && !f); o_f.set(ann && f); o_lt[K_TEST].set(test); o_fa.set(ann && CA.fa_ctl);
  // boarding music: ON, AUTO, OFF and round again; one lamp each
  if (ann && k_hit[K_MUS]) cabaud::mode_set(cabaud::mode() == cabaud::MUS_OFF ? cabaud::MUS_ON : cabaud::mode() - 1);
  for (int i = 0; i < 3; i++) o_mus[i].set(ann && cabaud::mode() == i);
  // noise and vibration suppression
  if (ann && k_hit[K_NVS]) { lvs(l_nvs, lvg(l_nvs) > 0.5 ? 0 : 1); lvs(l_pause, 0); }
  const bool non = lvg(l_nvs) > 0.5;
  if (ann && k_hit[K_PAUSE] && non) lvs(l_pause, lvg(l_pause) > 0.5 ? 0 : 1);
  const bool hold = non && lvg(l_pause) > 0.5, inop = nvs_inop();
  o_lt[K_NVS].set(ann && non); o_lt[K_PAUSE].set(ann && hold); o_inop.set(ann && inop);
  CA.nvs = non && !hold && !inop && (S.el.v_ac_l > 100 || S.el.v_ac_r > 100) && (S.en.np[0] > 400 || S.en.np[1] > 400);
  o_act.set(CA.nvs);                                         // heard in the propeller drone: sound_eng.cpp
}

static void init() {
  for (int i = 0; i < K_N; i++) { l_key[i] = lv(kKey[i]); k_was[i] = k_hit[i] = false; }
  { struct N { Out *o; const char *n; };
    const N n[] = {{&o_lt[K_TEST], "DH8D_FAP_DISPLAY_TEST_LT"}, {&o_lt[K_OVH], "DH8D_FAP_CABIN_OVERHD_LT"}, {&o_lt[K_DOVH], "DH8D_FAP_DIM_OVERHD_LT"}, {&o_lt[K_PSUT], "DH8D_FAP_PSU_TEST_LT"},
      {&o_lt[K_SIDE], "DH8D_FAP_CABIN_SIDEWALL_LT"}, {&o_lt[K_DSIDE], "DH8D_FAP_DIM_SIDEWALL_LT"}, {&o_lt[K_PSU], "DH8D_FAP_PSU_LT"}, {&o_lt[K_BOARD], "DH8D_FAP_BOARDING_LT"}, {&o_lt[K_LAV], "DH8D_FAP_LAVATORY_LT"},
      {&o_lt[K_STAIR], "DH8D_FAP_AIRSTAIR_LT"}, {&o_lt[K_ACC], "DH8D_FAP_ACCENT_LT"}, {&o_lt[K_NVS], "DH8D_FAP_NVS_LT"}, {&o_lt[K_PAUSE], "DH8D_FAP_NVS_PAUSE_LT"}, {&o_mus[0], "DH8D_FAP_MUSIC_OFF_LT"}, {&o_mus[1], "DH8D_FAP_MUSIC_AUTO_LT"}, {&o_mus[2], "DH8D_FAP_MUSIC_ON_LT"}, {&o_lt[K_ATT], "DH8D_ICU_ATT_LT"}, {&o_lt[K_CALL], "DH8D_ICU_CALL_LT"},
      {&o_lt[K_PA], "DH8D_ICU_PA_LT"}, {&o_lt[K_EMER], "DH8D_ICU_EMER_LT"}, {&o_c, "DH8D_FAP_TEMP_DISPLAY_C_LT"}, {&o_f, "DH8D_FAP_TEMP_DISPLAY_F_LT"}, {&o_inop, "DH8D_FAP_NVS_INOP_LT"},
      {&o_fa, "DH8D_FAP_FA_CTL_LT"}, {&o_s10, "DH8D_FAP_SEG10"}, {&o_s1, "DH8D_FAP_SEG1"}, {&o_temp, "DH8D_FAP_TEMP"}, {&o_ton, "DH8D_FAP_TEMP_ON"}, {&o_bar, "DH8D_FAP_BAR"}, {&o_act, "DH8D_NVS_ACT"},
      {&o_pa, "DH8D_CAB_PA"}, {&o_fdc, "DH8D_CAB_CALL_FD"}, {&o_ppwr, "DH8D_CAB_PNL_PWR"}};
    for (const N &x : n) { x.o->id = lv(x.n); x.o->v = -1; } }
  { static const char *const n[7] = {"DH8D_CAB_CEIL", "DH8D_CAB_SIDE", "DH8D_CAB_READ", "DH8D_CAB_BOARD", "DH8D_CAB_LAV_LT", "DH8D_CAB_AIRSTAIR", "DH8D_CAB_ACCENT"}; for (int i = 0; i < 7; i++) l_sw[i] = lv(n[i]); }
  l_isf = lv("DH8D_CAB_TEMP_F"); l_nvs = lv("DH8D_CAB_NVS"); l_pause = lv("DH8D_CAB_NVS_PAUSE"); l_fnvs = lv("DH8D_FAIL_NVS"); l_cvr = lv("DH8D_ICU_EMER_CVR");
  l_pac[0] = lv("DH8D_ARCDU1_PACIS"); l_pac[1] = lv("DH8D_ARCDU2_PACIS"); l_fdpa = lv("DH8D_PA_ACTIVE"); l_latch = lv("DH8D_CAB_LAV_LATCH"); l_ward = lv("DH8D_CAB_WARDDOOR");
  l_smk = lv("DH8D_FAIL_SMOKE_LAV"); l_srst = lv("DH8D_CAB_LAV_SMK_RST"); l_stest = lv("DH8D_CAB_LAV_SMK_TEST");
  lvs(l_nvs, 1); bias = 0; dim[0] = dim[1] = psu_test = false;
  l_en = lv("DH8D_CAB_ENABLE"); lvs(l_en, 1);   // the tablet writes the saved choice
  for (int i = 0; i < kBins; i++) { char n[24]; std::snprintf(n, sizeof n, "DH8D_CAB_BIN_%c%02d", i < kBinL ? 'L' : 'R', i < kBinL ? i + 1 : i - kBinL + 1); l_bin[i] = lv(n); bin_pos[i] = 0; }
  bin_t = 0;
  for (int i = 0; i < Z_N; i++) { id[i] = lv(kLv[i]); last[i] = -1; }
  for (double &p : pot) p = -1;
  l_show = lv("DH8D_CAB_SHOW"); l_always = lv("DH8D_CAB_ALWAYS"); l_door = lv("DH8D_FD_DOOR"); l_night = lv("DH8D_CAB_NIGHT");
  l_aft = lv("DH8D_CAB_CALL_AFT"); l_lav = lv("DH8D_CAB_CALL_LAV"); l_pax = lv("DH8D_CAB_CALL_PAX");
  l_call = lv("DH8D_SND_CABIN_CALL"); l_chime = lv("DH8D_SND_CABIN_CHIME");
  l_belts = lv("DH8D_SIGN_BELTS_ON"); l_smoke = lv("DH8D_SIGN_NOSMOKE_ON");
}

// A cockpit camera can be flown into the cabin, by hand or by a camera program: the view index then stays on the flight deck, only the camera's own position tells.
static bool eye_in_cabin() {
#ifndef DH8_MSFS2020
  FsCameraData c{};                                                  // always answered from the pilot's eye point, whatever is asked for: x + = left, y up, z forward
  if (!fsCameraGet(FS_POSITION_REFERENTIAL_EYEPOINT, &c)) return false;
  c.position.x += 0.44; c.position.y += 0.337; c.position.z += 12.165;   // eye point from the datum
  const bool in = std::fabs(c.position.x) < 1.35 && c.position.y > -1.1 && c.position.y < 1.3 && c.position.z > kCabZ0 && c.position.z < kCabZ1;
  static int was = -1; if (was != in) { was = in; dh8::log("dh8d: camera %s the cabin (x %.2f y %.2f z %.2f)", in ? "in" : "not in", c.position.x, c.position.y, c.position.z); }
  return in;
#else
  return false;
#endif
}
static void update() {
  const double d = dt();
  const bool shed = S.el.shed_dc;
  bins(d);
  const bool ann = (S.el.v_l_main > 18 || S.el.v_r_main > 18 || S.el.v_l_ess > 18 || S.el.v_r_ess > 18) && !cb_off(CB_FA_ANN), hs = (ann && !cb_off(CB_FA_HANDSET)) || pa_relay();   // the handsets also from the battery bus
  keys(); panel(ann);
  static double night = 0; fade(night, lvg(l_night) > 0.5 ? 1 : 0, 0.25, d);
  const bool led = night > 0.02;
  // ---- lamps ----
  Tube (&T)[9] = lamps;
  auto lev = [](Ctl c) { const double p = ctl(c); return p > 1.5 ? 1.0 : p > 0.5 ? 0.28 : 0.0; };
  const double cc = shed || !cbp(CB_CABIN_LTS_SW) ? 0 : lev(CAB_CEIL), cs = shed || !cbp(CB_SIDEWALL_CONT) ? 0 : lev(CAB_SIDE);
  const double ceil = 0.5 * (tube(T[0], cc * k(CB_CABIN_CEIL1), d, 0.10, led) + tube(T[1], cc * k(CB_CABIN_CEIL2), d, 0.27, led));
  const double side = 0.5 * (tube(T[2], cs * k(CB_SIDEWALL1), d, 0.05, led) + tube(T[3], cs * k(CB_SIDEWALL2), d, 0.19, led));
  const double ent = tube(T[4], (on(CAB_BOARD) ? 1.0 : 0.0) * k(CB_BOARD_LTS), d, 0, true);
  const double gal = tube(T[5], (on(CAB_GALLEY_LT) && !shed ? (night > 0.5 ? 0.45 : 1.0) : 0.0) * k(CB_GALLEY_PWR), d, 0.12, led);
  if (on(CAB_LAVDOOR) && lvg(l_latch) > 0.5) lvs(l_latch, 0);                                                // the latch closes with the door shut only
  const bool occ = lvg(l_latch) > 0.5;
  const double lavp = (on(CAB_LAV_LT) && !shed ? 1.0 : 0.0) * k(CB_LAVATORY);
  static double ll = 0, oc = 0, wd = 0;
  const double lav = 0.4 * fade(ll, lavp, 6, d) + 0.6 * tube(T[6], occ ? lavp : 0, d, 0.15, false);         // lamps + tubes
  fade(oc, occ && cbp(CB_FA_SIGNS) ? 1 : 0, 8, d); fade(wd, lvg(l_ward) > 0.5 ? k(CB_BAGG_LTS) : 0, 6, d);
  const double rd = (on(CAB_READ) || psu_test) && !shed ? 1 : 0;
  static double rl = 0, rr = 0, st = 0, em = 0, bl = 0, sm = 0;
  fade(rl, rd * k(CB_READ_LTS_L), 6, d); fade(rr, rd * k(CB_READ_LTS_R), 6, d);
  fade(st, on(CAB_AIRSTAIR) && DOORS.pos[DR_AIRSTAIR] > 0.05 ? k(CB_AIRSTAIR_LTS) : 0, 5, d);
  // ---- emergency lights, exit signs, floor path ----
  const double batt = emer_batt();
  fade(em, S.wa.emer_lt ? 0.35 + 0.65 * clamp(batt / 0.15, 0, 1) : 0, 8, d);   // the power units fade in their last minute and a half
  double &charge = strip_charge;
  const double lightc = std::fmax(ceil, 0.8 * side);
  charge += ((lightc > charge ? lightc : 0) - charge) * (1 - std::exp(-d / (lightc > charge ? 300.0 : 5400.0)));
  const double dark = clamp(1 - 3 * lightc, 0, 1), glow = 0.10 * charge * (0.25 + 0.75 * dark);
  // ---- signs (power and chime: lights.cpp) ----
  fade(bl, lvg(l_belts) > 0.5 ? 1 : 0, 8, d); fade(sm, lvg(l_smoke) > 0.5 ? 1 : 0, 8, d);
  // ---- calls ----
  static bool p = false, f = false, l = false, smk_off = false; static double seen = -1, smk_t = 0; static int mode = 0, fdc = 0;   // mode of the cabin unit: 1 ATT, 2 CALL, 3 PA, 4 EMER
  const double n = lvg(l_call);
  if (seen < 0) seen = n;
  const bool hand = on(CAB_HANDSET);
  const int fp[2] = {(int)std::lround(lvg(l_pac[0])), (int)std::lround(lvg(l_pac[1]))};                      // flight deck units: 1 PA, 2 CALL, 3 EMER
  const bool fd_call = fp[0] == 2 || fp[1] == 2, fd_emer = fp[0] == 3 || fp[1] == 3, fd_pa = lvg(l_fdpa) > 0.5;
  if (n != seen) { seen = n; if (hs) { p = !hand; if (mode == 1) mode = 0; } }                               // flight deck calls (sounded there already); it takes over from ATT
  auto chime = [&] { if (pa_amp()) lvs(l_chime, lvg(l_chime) + 1); };
  auto tone = [&] { lvs(l_call, lvg(l_call) + 1); seen = lvg(l_call); };                                     // two-tone crew call
  auto go = [&](int m) { if (!hs) return; mode = m; if (m == 1) { p = true; tone(); } else if (m == 2 || m == 4) { fdc = m == 4 ? 2 : 1; tone(); } };
  if (changed(CAB_HANDSET)) { p = false; fdc = 0; mode = 0; }                                                // lifted: answered; back in its cradle: ended
  if (hand) for (int m = 1; m <= 4; m++) if (k_hit[K_ATT + m - 1] && (m < 4 || lvg(l_cvr) > 0.5)) { if (mode == m) { mode = 0; p = false; fdc = 0; } else go(m); }
  if (edge(CAB_CALL_AFT) || lvg(l_aft) > 0.5) { lvs(l_aft, 0); go(1); }
  if (edge(CAB_CALL_PLT)) go(2);
  if (lvg(l_pax) > 0.5) { lvs(l_pax, 0); if (ann && !(f = !f)) {} else if (ann) chime(); }                   // the button again: reset
  if (lvg(l_lav) > 0.5) { lvs(l_lav, 0); if (ann && !(l = !l)) {} else if (ann) chime(); }
  if (k_hit[K_PSUT]) f = false;
  if (edge(CAB_CALL_RST)) { p = f = l = false; mode = fdc = 0; }
  if (!ann) p = f = l = false;
  if (!hs) mode = fdc = 0;
  const bool cab_pa = mode == 3 && hand && pa_amp() && !fd_pa;
  o_pa.set(cab_pa ? 1 : 0); o_fdc.set(fdc); o_ppwr.set(ann ? 1 : 0);
  // lavatory smoke detector: red flashing and a repeating chime until it is reset, or the smoke is gone
  const bool det = cbp(CB_SMOKE_DET1), smk = det && lvg(l_smk) > 0.5, stest = det && lvg(l_stest) > 0.5;
  if (!smk) { smk_off = false; smk_t = 0; } else if (lvg(l_srst) > 0.5) smk_off = true;
  if (smk && !smk_off && (smk_t -= d) <= 0) { smk_t = 3; chime(); }
  { static bool was = false; if (stest && !was) chime(); was = stest; }
  const bool fl = std::fmod(now(), 0.8) < 0.45, red = (fd_emer && p) || mode == 4 || (smk && !smk_off);
  // every bus dead with the emergency lights on: the PA and CALL lights of the units come on by themselves
  const bool dead = !ann && S.wa.emer_lt && S.el.v_l_ess < 18 && S.el.v_r_ess < 18;
  o_lt[K_ATT].set(hs && mode == 1); o_lt[K_CALL].set(dead || (hs && (mode == 2 || fd_call))); o_lt[K_PA].set(dead || (hs && (cab_pa || fd_pa))); o_lt[K_EMER].set(hs && (mode == 4 || fd_emer) && fl);

  pub(CEIL, ceil); pub(SIDE, side); pub(ENT, ent); pub(STEP, st); pub(GAL, gal); pub(LAV, lav); pub(READL, rl); pub(READR, rr);
  pub(EMER, std::fmax(em, 0.12 * night * (S.el.v_l_ess > 18 ? 1 : 0))); pub(FLOOR, std::fmax(em, glow)); pub(BELT, bl); pub(SMOKE, sm);
  pub(NIGHT, night);
  // accent light over the windows: three colours of light-emitting diodes, mixed as chosen on the tablet for this livery
  static double ac = 0, mix[3] = {0, 0, 0}; double rgb[3]; cabaud::accent(rgb);
  fade(ac, on(CAB_ACCENT) && !shed && cbp(CB_CABIN_LTS_SW) ? 1 : 0, 1.5, d);
  for (int i = 0; i < 3; i++) { fade(mix[i], rgb[i], 1.5, d); pub(ACCR + i, ac * mix[i]); }
  pub(CALLP, stest || (ann && (red ? fl : p || mode == 2)) ? 1 : 0); pub(CALLF, f || stest ? 1 : 0); pub(CALLL, l || stest ? 1 : 0); pub(CALLA, (ann && (cab_pa || fd_pa)) || stest ? 1 : 0);
  pub(OCC, oc); pub(WARD, wd);

  // ---- drawn? ----
  const double cam = a_cam.get();
  CA.view = cam > 1.5 && cam < 2.5 && ((std::lround(a_vtype.get()) == 2 && a_vidx.get() > kCabinView0 - 0.5) || eye_in_cabin());
  const bool deck = cam < 1.5 || (cam < 2.5 && !CA.view);                                 // no camera yet / flight deck views
  static double hold = 0; static int was = -1;
  if (!deck || lvg(l_door) > 0.01 || lvg(l_always) > 0.5) hold = 3; else hold -= d;       // 3 s more: the door leaf is still closing
  const int show = hold > 0 && lvg(l_en) > 0.5 ? 1 : 0;
  if (show != was) lvs(l_show, was = show);

  static double again = 0; again += d; const bool rep = again > 5; if (rep) again = 0;
  const double warm = night * std::fmax(ceil, 0.8 * side) / 0.28;                          // the warm lamps are made for the dim level
  const double P[kPots] = {ceil * (1 - night), side * (1 - night), warm, ent, gal, lav, rl, rr, em, st};
  for (int i = 0; i < kPots; i++) {
    const double v = show ? clamp(P[i], 0, 1) : i == 9 ? st : 0;                           // the steps are outside: also without the cabin
    if (std::fabs(v - pot[i]) > 0.01 || (v == 0 && pot[i] != 0) || rep) { pot[i] = v; kev2("LIGHT_POTENTIOMETER_SET", v * 100, kPot0 + i); }
  }
}

// ---- state slots (keep.h)
DH8D_KEEP(cabin) { KEEP(dim, psu_test, bias, strip_charge); k.block("lamps", lamps, sizeof lamps); }
// ---- end of state slots

}  // namespace cabin

}  // namespace dh8d

DH8D_SYSTEM(cabin, ::dh8d::O_GEAR + 3, ::dh8d::cabin::init, ::dh8d::cabin::update)
