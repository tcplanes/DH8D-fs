// dh8d-fs caution & warning panel, master WARNING / CAUTION, lamp test, DIM / BRT, fire bell / ENGINE FIRE lights, EGPWS lamps, A/P DISENG
// light (item logic in warn.cpp).
//  - Legends: the panel is 7 rows x 14 (warn.h row / col). Each panel slot is bound by its legend text to a warn.h item (some
//    placeholder legends through an alias table).
//  - Master WARNING (red) latches and flashes when a red CWP legend or an engine fire comes on; master CAUTION (amber) for
//    an amber CWP legend (and the ED ENG HOT caution), but not for FUELING ON. Each new legend chimes (triple chime / single chime; the fire
//    bell replaces the chime for fires). Pressing the master light extinguishes it; a red legend flashes until MASTER WARNING
//    is pressed, then stays steady, amber ones are always steady. A legend that goes out and comes back re-triggers, and so does another
//    fuselage door that opens while FUSELAGE DOORS is on.
//    A master light latched by the APU FIRE TEST alone goes out when the test is released; every real warning / caution keeps its
//    master light on until it is pressed.
//  - CAUT test (CWP TEST held, or L:DH8D_CWP_TEST_SW = 1): every legend on, both masters latch + flash, red legends flash until MASTER WARNING is
//    pressed, except those that are on for a real reason and acknowledged, and ENG OIL PRESS with the engine stopped; A/P DISENG lights flash.
//    ADVSY test (DIM/BRT/TEST switch at TEST, or L:DH8D_CWP_TEST_SW = 2): every advisory / switchlight lamp + A/P DISENG steady, except
//    START / SELECT and the cabin altitude FAULT light.
//  - DIM: 45 % on every lamp. CWP / lamps need the ESS buses; 2 s power-up self test with the legends out.
//  - Fire bell (L:DH8D_SND_FIRE_BELL): silenced by MASTER WARNING or by pressing an ENGINE FIRE light; ENGINE FIRE lights
//    flash while the bell sounds, steady once silenced.
//  - Lamps whose lamp L:var is a warn.cpp output (L:DH8D_A_ / _C_ / _W_<item>, e.g. the fire-panel advisory lamps
//    FADV_*) are left to warn.cpp (0 / 1, ADVSY test included); this pass never writes them. Controls sharing one lamp
//    L:var (A/P DISENG on both glareshields, the two ROLL SPLR faces) get the brightest value of the group.
#include "cb.h"
#include "keep.h"
#include "warn.h"
#include "sys.h"
#include "ahrs.h"
#include "pwr.h"
#include <cstdio>
#include <cstring>
#include <initializer_list>

namespace dh8d {

// ---- second-legend lamps + aural helpers (see sys.h) ----
static double L2[CTL_COUNT];
static int L2V[CTL_COUNT];
static double L3[CTL_COUNT];
static int L3V[CTL_COUNT];
static bool l2_init = false;
static void l2_setup() {
  if (l2_init) return;
  l2_init = true;
  for (int i = 0; i < CTL_COUNT; i++) { L2[i] = -1; L2V[i] = -2; L3[i] = 0; L3V[i] = -2; }
}
void lamp2(Ctl c, double v) { l2_setup(); L2[c] = v; if (L2V[c] == -2) { char n[80]; std::snprintf(n, sizeof n, "DH8D_LT2_%s", kCtl[c].id); L2V[c] = lv(n); } }
void lamp3(Ctl c, double v) { l2_setup(); L3[c] = v; if (L3V[c] == -2) { char n[80]; std::snprintf(n, sizeof n, "DH8D_LT3_%s", kCtl[c].id); L3V[c] = lv(n); } }
double lamp2_raw(Ctl c) { l2_setup(); return L2[c]; }
struct AuralLv { const char *n; int id; };
static AuralLv AU[24]; static int nau = 0;
static int au_id(const char *n) {
  for (int i = 0; i < nau; i++) if (!std::strcmp(AU[i].n, n)) return AU[i].id;
  if (nau < 24) { AU[nau] = {n, lv(n)}; return AU[nau++].id; }
  return lv(n);
}
void aural_pulse(const char *n) { const int id = au_id(n); lvs(id, lvg(id) + 1); }
void aural_state(const char *n, double v) { lvs(au_id(n), v); }

// ---- CWP slot -> warn items (placeholder legends -> real items; "a|b" = OR of items) ---------------
static const char *const kAlias[][2] = {
  {"#1 ENG OIL", "#1 ENG OIL PRESS"}, {"#2 ENG OIL", "#2 ENG OIL PRESS"}, {"#1 ECU", "#1 ENG FADEC"}, {"#2 ECU", "#2 ENG FADEC"},
  {"MAIN BATT", "MAIN BATTERY"}, {"AUX BATT", "AUX BATTERY"}, {"STBY BATT", "STBY BATTERY"},
  {"#1 FUEL FLTR", "#1 FUEL FLTR BYPASS"}, {"#2 FUEL FLTR", "#2 FUEL FLTR BYPASS"},
  {"#1 HYD", "#1 ENG HYD PUMP"}, {"#2 HYD", "#2 ENG HYD PUMP"}, {"#3 HYD", "#3 STBY HYD PUMP"}, {"#3 HYD PUMP", "#3 STBY HYD PUMP"},
  {"PTU", "PTU CNTRL FAIL"}, {"STBY HYD", "#1 STBY HYD PUMP HOT"}, {"PACKS", "CABIN PACK HOT|FLT COMPT PACK HOT"},
  {"DOORS", "FUSELAGE DOORS"}, {"ICE DETECTED", "ICE DETECTED (overhead)"}, {"#1 ENG FIRE", "ENGINE 1 FIRE"},
  {"#2 ENG FIRE", "ENGINE 2 FIRE"}, {"AP DISC", "A/P DISENG"}, {"CONFIG", "T/O WARNING"},
  {"PITOT HEAT", "PITOT HEAT 1|PITOT HEAT 2|PITOT HEAT STBY"}, {"PUSHER SYSTFAIL", "PUSHER SYST FAIL"},
  {"OUTBD ANTISKID", "OUTBD ANTI SKID"}, {"INBD ANTISKID", "INBD ANTI SKID"},
};
static const int NSLOT = CWP_N < 128 ? CWP_N : 128;
static short slot_item[128][3];

static void bind_slots() {
  for (int s = 0; s < NSLOT; s++) {
    slot_item[s][0] = slot_item[s][1] = slot_item[s][2] = -1;
    const char *leg = kCwpLegend[s];
    if (!leg || !*leg) continue;                                     // blank position
    const int k = warn_find(leg);
    if (k >= 0) { slot_item[s][0] = (short)k; continue; }
    for (const auto &a : kAlias) {
      if (std::strcmp(a[0], leg)) continue;
      char buf[96]; std::snprintf(buf, sizeof buf, "%s", a[1]);
      int n = 0;
      for (char *p = buf, *q; p && n < 3; p = q) {
        q = std::strchr(p, '|'); if (q) *q++ = 0;
        const int j = warn_find(p);
        if (j >= 0) slot_item[s][n++] = (short)j;
      }
      break;
    }
    if (slot_item[s][0] < 0) std::printf("dh8d cwp: legend '%s' has no warn item\n", leg);
  }
}

static bool prev[W_COUNT];
static bool mw_latched = false, mc_latched = false, was_pwr = false, test_flash = false, was_test = false;
static bool mw_tst = false, mc_tst = false, mw_real = false, mc_real = false;   // master latched by the APU FIRE TEST / by anything else
static int lv_mw = -1, lv_mc = -1, lv_horn = -1, lv_bell = -1, lv_cwp = -1, lv_row[CWP_ROWS], lv_gh = -1, lv_gh_test = -1;
static int lv_trim = -1, lv_flash = -1, lv_pb[2] = {-1, -1};
static AV a_stall{"STALL WARNING", "bool", 0};
static double final_v[CTL_COUNT], raw_v[CTL_COUNT];
static bool warn_out[CTL_COUNT];     // lamp L:var is published by warn.cpp: not written here
static short lamp_grp[CTL_COUNT];    // first control with the same lamp L:var (itself when unique)
static double glow[3][CTL_COUNT];    // light of the filaments now, 0..1: lamp, second and third legend
static int lv_cmps = -1;
// filaments: 10..90 % in about 60 ms when they heat up, 90 ms when they cool down
static const double kHeat = 0.060 / 2.197, kCool = 0.090 / 2.197;

static void init() {
  l2_setup();
  bind_slots();
  lv_mw = lv("DH8D_MASTER_WARN"); lv_mc = lv("DH8D_MASTER_CAUT"); lv_horn = lv("DH8D_WARN_AURAL"); lv_bell = lv("DH8D_SND_FIRE_BELL");
  lv_cwp = lv("DH8D_CWP_MASK"); lv_gh = lv("DH8D_SND_GEAR_HORN"); lv_gh_test = lv("DH8D_GEAR_HORN_TEST");
  lv_cmps = lv("DH8D_CMPS_LT");
  lv_trim = lv("DH8D_SND_TRIM_WARN"); lv_flash = lv("DH8D_WARN_FLASH"); lv_pb[0] = lv("DH8D_ENG_FIRE_PB1"); lv_pb[1] = lv("DH8D_ENG_FIRE_PB2");
  for (int r = 0; r < CWP_ROWS; r++) { char n[32]; std::snprintf(n, sizeof n, "DH8D_CWP_R%d", r); lv_row[r] = lv(n); }
  for (int i = 0; i < CTL_COUNT; i++) {
    final_v[i] = -2; raw_v[i] = -1; lamp_grp[i] = (short)i; warn_out[i] = false; glow[0][i] = glow[1][i] = glow[2][i] = 0;
    const char *ln = kCtl[i].lamp;
    if (!ln) continue;
    for (const char *pre : {"DH8D_A_", "DH8D_C_", "DH8D_W_"}) {
      const size_t np = std::strlen(pre);
      if (!std::strncmp(ln, pre, np)) for (int k = 0; k < W_COUNT; k++) if (!std::strcmp(ln + np, kWarn[k].id)) { warn_out[i] = true; break; }
    }
    for (int j = 0; j < i; j++) if (kCtl[j].lamp && !std::strcmp(kCtl[j].lamp, ln)) { lamp_grp[i] = (short)j; break; }
  }
}

static void update() {
  const bool pwr = S.el.v_l_ess > 18 || S.el.v_r_ess > 18;
  const bool flash = std::fmod(now(), 0.8) < 0.5;
  // the two master lights flash faster than the legends and ENGINE FIRE: about 2 Hz, on 0.27 s of 0.49 s
  const bool mflash = std::fmod(now(), 0.49) < 0.27;
  // CAUT / WRN LTS 1 + 2 = the lamps of the panel and the masters; ADVSY LTS = the lights in switches and panels; GPWS ANN
  const bool cw_ok = !cb_off(CB_CWP1, CB_CWP2), adv_ok = !cb_off(CB_ADVSY_LTS), gann_ok = !cb_off(CB_GPWS_ANN);
  if (pwr && !was_pwr) for (int i = 0; i < W_COUNT; i++) prev[i] = false;    // re-arm the triggers on power-up
  { static int doors = 0; if (S.wa.doors_open & ~doors) prev[W_FUSELAGE_DOORS] = false; doors = S.wa.doors_open; }   // another door: again

  // ---------------------------------------------------------------- master WARNING / CAUTION triggers
  bool new_w = false, new_c = false;
  for (int i = 0; i < W_COUNT; i++) {
    const WDef &d = kWarn[i];
    bool trig = false;
    if (d.flags & WF_MASTER) trig = (d.flags & WF_CWP) ? WS.raw[i] && WS.live : WS.on[i];
    if (trig && !prev[i]) {
      const bool tst = SF.apu_test && (i == W_APU || i == W_CHECK_FIRE_DET);   // a trigger of the APU FIRE TEST itself
      if (d.kind == WK_W) { if (tst) mw_tst = true; else mw_real = true; } else { if (tst) mc_tst = true; else mc_real = true; }
      if (d.kind == WK_W) { new_w = true; if (d.flags & WF_CWP) WS.flash[i] = true; }
      else new_c = true;
    }
    if (!WS.on[i]) WS.flash[i] = false;
    prev[i] = trig;
  }
  // fire bell + its silencing (fire.cpp sets S.wa.fire_bell)
  const bool fire_pb = edge(ENG1_FIRE_LT) || edge(ENG2_FIRE_LT) || lvg(lv_pb[0]) > 0.5 || lvg(lv_pb[1]) > 0.5;
  const bool mw_press = edge(MW1);   // one MASTER WARNING (captain)
  if (!S.wa.fire_bell) WS.bell_silenced = false;
  if (S.wa.fire_bell && (mw_press || fire_pb)) WS.bell_silenced = true;
  if (new_w) { mw_latched = true; if (!S.wa.fire_bell) aural_pulse("DH8D_SND_WARN_CHIME"); }
  // the single chime follows its light by about 0.4 s
  static double chime_t = -1;
  if (new_c) { mc_latched = true; if (chime_t < 0) chime_t = 0.4; }
  if (chime_t >= 0 && (chime_t -= dt()) < 0) { chime_t = -1; aural_pulse("DH8D_SND_CAUTION_CHIME"); }
  // CAUT lamp test: both masters latch, red legends flash until acknowledged
  if (WS.test_caut && !was_test) { mw_latched = mc_latched = true; test_flash = true; aural_pulse("DH8D_SND_WARN_CHIME"); }
  if (!WS.test_caut) test_flash = false;
  if (WS.test_caut) mw_real = mc_real = true;                                // the CAUT test latches until pressed
  was_test = WS.test_caut;
  if (mw_press) { mw_latched = false; test_flash = false; for (int i = 0; i < W_COUNT; i++) WS.flash[i] = false; }
  if (mw_press) mw_tst = mw_real = false;
  if (edge(MC2)) { mc_latched = false; mc_tst = mc_real = false; }   // one MASTER CAUTION (F/O)
  // a master light latched by the APU FIRE TEST alone goes out when the test is released and its legends are out; a real warning / caution
  // (and the CAUT test) keeps its master light on until pressed
  if (mw_tst && !mw_real && !SF.apu_test && !WS.on[W_CHECK_FIRE_DET]) { mw_latched = false; mw_tst = false; }
  if (mc_tst && !mc_real && !SF.apu_test && !WS.on[W_APU]) { mc_latched = false; mc_tst = false; }
  if (!pwr) { mw_latched = mc_latched = false; for (int i = 0; i < W_COUNT; i++) WS.flash[i] = false; }
  if (!pwr) mw_tst = mc_tst = mw_real = mc_real = false;
  was_pwr = pwr;
  S.wa.master_warn = mw_latched; S.wa.master_caution = mc_latched;
  lvs(lv_mw, mw_latched); lvs(lv_mc, mc_latched);
  lvs(lv_flash, flash ? 1 : 0);

  // ---------------------------------------------------------------- aurals
  lvs(lv_bell, S.wa.fire_bell && !WS.bell_silenced ? 1 : 0);
  lvs(lv_horn, pwr && S.wa.gear_horn ? 1 : 0);   // no MSFS stall warning (stall.cpp owns the stall aurals)
  if (pwr && lvg(lv_gh_test) > 0.5) lvs(lv_gh, 1);                     // gear warning horn TEST (airframe.cpp wrote it already)
  lvs(lv_trim, WS.trim_motion ? 1 : 0);

  // ---------------------------------------------------------------- CWP legends
  // red legends flash until MASTER WARNING is pressed; in the CAUT test those that are on anyway and acknowledged stay steady
  auto red_flash = [&](int k) {
    if (kWarn[k].kind != WK_W || !(kWarn[k].flags & WF_CWP)) return false;
    if (WS.test_caut && WS.raw[k] && (kWarn[k].flags & WF_STEADY)) return false;
    return WS.flash[k] || (WS.test_caut && test_flash && !WS.raw[k]);
  };
  auto item_lamp = [&](int k) -> bool { return k >= 0 && WS.on[k] && (red_flash(k) ? flash : true); };
  double mask = 0;
  for (int s = 0; s < NSLOT; s++) {
    bool lit = false, st = false;
    for (int j = 0; j < 3; j++) { const int k = slot_item[s][j]; if (k >= 0) { lit |= item_lamp(k); st |= WS.on[k]; } }
    if (WS.test_caut && slot_item[s][0] >= 0) {                     // every legend, red ones flashing until acknowledged
      lit = red_flash(slot_item[s][0]) ? flash : true; st = true;
    }
    if (s < 64) S.wa.cwp[s] = st;
    if (s < 40 && st) mask += std::ldexp(1.0, s);
    lamp((Ctl)(CWP_0 + s), pwr && lit ? 1 : 0);
  }
  lvs(lv_cwp, mask);
  // panel bitmasks (bit = column) after flash / test: L:DH8D_CWP_R0..R6 for a panel bound by position
  double rows[CWP_ROWS] = {};
  for (int i = 0; i < W_COUNT; i++)
    if ((kWarn[i].flags & WF_CWP) && item_lamp(i)) rows[kWarn[i].row] += std::ldexp(1.0, kWarn[i].col);
  for (int r = 0; r < CWP_ROWS; r++) lvs(lv_row[r], pwr && cw_ok ? rows[r] : 0);

  // ---------------------------------------------------------------- glareshield / panel lamps owned here
  // ENGINE FIRE (one light per pilot, no engine number): both flash with the bell for either engine, steady once silenced; the PULL
  // FUEL / HYD OFF handle shows which engine
  {
    const bool f = WS.on[W_ENG1_FIRE] || WS.on[W_ENG2_FIRE] || SF.test_eng[0] || SF.test_eng[1];
    for (Ctl c : {ENG1_FIRE_LT, ENG2_FIRE_LT}) lamp(c, pwr && f && (WS.bell_silenced || !S.wa.fire_bell || flash) ? 1 : 0);
  }
  // PULL UP / GPWS TEST: with every alert of the modes 1 .. 4 and a look-ahead warning; its GPWS legend alone with a look-ahead caution
  const bool gc = WS.on[W_GPWS_ALERT], gw = WS.on[W_PULL_UP] || (gc && W2.mode >= 1 && W2.mode <= 4), bgs = WS.on[W_BELOW_GS];
  for (int i = 0; i < 2; i++) {
    const bool tst = W2.gpws_test;
    const Ctl g = i ? WARN_GPWS2 : WARN_GPWS1, b = i ? WARN_BELOW_GS2 : WARN_BELOW_GS1;
    lamp(g, tst || gc || gw ? 1 : 0);                               // upper legend GPWS (amber): any EGPWS alert / test
    lamp2(g, tst || gw ? 1 : 0);                                    // lower legend PULL UP (red): warnings
    lamp(b, tst || bgs ? 1 : 0);
  }
  for (Ctl c : {GPWS_TEST1, GPWS_TEST2, STALL_TEST1, STALL_TEST2}) if (lamp_raw(c) < 0) lamp(c, 0);
  lamp(TERR_INHIBIT1, W2.terr_inhibit ? 1 : 0); lamp(TERR_INHIBIT2, W2.terr_inhibit ? 1 : 0);
  lamp(CWP_TEST, 0);
  lamp(MW1, mw_latched && mflash); lamp(MC2, mc_latched && mflash);

  // SPOILERS ROLL OUTBD / ROLL INBD (glareshield, split lens): advisory of the roll-spoiler ground-mode extension, one half
  // per pair. Ground mode = SPOILERS switch at FLIGHT, both power levers below flight idle + 12 deg, weight on wheels. A pair
  // extends (and its half lights) only with its hydraulic system (inbd #1, outbd #2, as the HYD cautions) and its ground
  // function not failed (ROLL SPLR x GND caution). Upper half = lamp L:DH8D_LT_ROLL_OUTBD, lower = L:DH8D_LT2_ROLL_SPLRn;
  // L:DH8D_LT_ROLL_INBD carries the raw inboard state. ADVSY test / DIM / power in the final pass below.
  {
    static int lv_inbd = -1; if (lv_inbd < 0) lv_inbd = lv("DH8D_LT_ROLL_INBD");
    constexpr double kPlFi12 = PL_FI + 12.0 * (0.88 - PL_FI) / 36.0;   // PL_STOPS: FLT IDLE p 0.20 = +1 deg, p 0.88 = +37 deg
    const bool gnd_mode = ctl(SPLR_FLT_TAXI) > 0.5 && S.hy.wow &&
                          S.en.pla[0] / 100.0 < kPlFi12 && S.en.pla[1] / 100.0 < kPlFi12;
    // the pair really extended in ground mode (fctl.cpp: supply behind the ISO valve, SPLR PUSH OFF)
    const bool ib = gnd_mode && SX.splr_gnd[0] && !WS.on[W_ROLL_SPLR_INBD_GND];
    const bool ob = gnd_mode && SX.splr_gnd[1] && !WS.on[W_ROLL_SPLR_OUTBD_GND];
    lvs(lv_inbd, ib ? 1 : 0);
    for (Ctl c : {ROLL_SPLR1, ROLL_SPLR2}) { lamp(c, ob ? 1 : 0); lamp2(c, ib ? 1 : 0); }
  }

  // ---------------------------------------------------------------- final pass: ADVSY test / DIM / power over every lamp
  const int mode = (int)std::lround(ctl(PANEL_LT_MODE));            // DIM / BRT / TEST
  const double bright = mode == 0 ? 0.45 : 1.0;
  S.wa.test = WS.test_caut || WS.test_advsy;
  S.wa.panel_lt = mode;
  const bool ap_flash = std::fmod(now(), 1.0) < 0.5;                // A/P DISENG: 1 Hz
  const double apd_v = !pwr ? 0 : WS.test_caut ? (ap_flash ? 1 : 0) : WS.test_advsy ? 1 : WS.on[W_AP_DISENG] && ap_flash ? 1 : 0;
  lamp(STICK_PUSH_OFF1, on(STICK_PUSH_OFF1) ? 1 : 0); lamp(STICK_PUSH_OFF2, on(STICK_PUSH_OFF2) ? 1 : 0);   // OFF legend
  lamp(AP_DISENG, apd_v);                                         // L:DH8D_LT_AP_DISENG; dimmed / gated below
  // these advisory lights are dead on battery essential services (MAIN / AUX / STBY BATT switches OFF, no main DC bus; the boot lights: ice.cpp)
  const bool main_dc = S.el.v_l_main > 18 || S.el.v_r_main > 18;
  auto own_sup = [](int i) {             // lights with a supply breaker of their own, not behind ADVSY LTS
  static const Ctl K[] = {GEAR_NOSE, GEAR_LEFT, GEAR_RIGHT, GEAR_NOSE_U, GEAR_LEFT_U, GEAR_RIGHT_U, GEAR_DOOR, GEAR_NDOOR, GEAR_LDOOR, GEAR_RDOOR, LG_HANDLE, GEAR_LOCK_REL,
                          GEAR_VER_N, GEAR_VER_L, GEAR_VER_R, PROP_GND1, APU_FIRE_LT, APU_EXT, EXT1_FWD, EXT1_AFT, EXT2_FWD, EXT2_AFT,
                          AHRS1_DG, AHRS1_ALIGN, AHRS1_SLAVE, AHRS1_BASIC, AHRS2_DG, AHRS2_ALIGN, AHRS2_SLAVE, AHRS2_BASIC};
  for (Ctl k : K) if (i == k) return true;
  return false; };
  auto no_ess = [&](int i) { return i == RUD1_OFF || i == RUD2_OFF || i == WARN_GPWS1 || i == WARN_GPWS2 || i == GPWS_TEST1 || i == GPWS_TEST2 ||
                                    i == WARN_BELOW_GS1 || i == WARN_BELOW_GS2 || i == GPWS_FLAP_OVRD || i == AUX_PUMP1 || i == AUX_PUMP2; };
  // key segments of the radio units: lit and dimmed by the unit itself, not part of the lights test and not on the advisory supply
  auto unit_seg = [](int i) { return i == ARCDU1_PA || i == ARCDU1_CALL || i == ARCDU1_PAEMER || i == ARCDU2_PA || i == ARCDU2_CALL || i == ARCDU2_PAEMER; };
  static double grp_v[CTL_COUNT];
  for (int i = 0; i < CTL_COUNT; i++) {                           // pass 1: raw value per lamp, max per shared L:var
    grp_v[i] = -1;
    if (!kCtl[i].lamp || warn_out[i] || unit_seg(i)) continue;
    double v = lamp_raw((Ctl)i);
    if (v == final_v[i]) v = raw_v[i];                              // owner did not rewrite it this frame: keep its raw value
    raw_v[i] = v;
    if (v < 0) v = 0;
    const bool is_cwp = i >= CWP_0 && i < CWP_0 + NSLOT, is_master = i == MW1 || i == MC2;
    const bool no_test = i == START_PB || i == CWP_TEST || i == PRESS_FAULT;
    const bool self_pwr = i == ELT;                                 // ELT transmit light: the beacon's own battery, no test / dim
    if (WS.test_advsy && !is_cwp && !is_master && !no_test && !self_pwr) v = 1;
    const bool gann = i == WARN_GPWS1 || i == WARN_GPWS2 || i == WARN_BELOW_GS1 || i == WARN_BELOW_GS2 || i == GPWS_FLAP_OVRD;
    // not on the advisory supply: own breakers (gear panel, down-lock verification, propeller ground range, fire panel)
    const bool dedi = i == AP_DISENG || i == ENG1_FIRE_LT || i == ENG2_FIRE_LT || own_sup(i);
    if ((!pwr && !self_pwr) || (!main_dc && no_ess(i))) v = 0;
    if (i >= AHRS1_SLEWL && i <= AHRS2_ALIGN && !AH[i >= AHRS2_SLEWL].panel) v = 0;   // no supply of that control panel: dark in the test too
    if ((is_cwp || is_master || i == ENG1_FIRE_LT || i == ENG2_FIRE_LT) ? !cw_ok : gann ? !gann_ok : i == AP_DISENG ? cb_off(CB_AP_DISC1, CB_AP_DISC2) : !self_pwr && !dedi && !adv_ok) v = 0;
    grp_v[lamp_grp[i]] = std::fmax(grp_v[lamp_grp[i]], v);
  }
  const double kh = 1 - std::exp(-dt() / kHeat), kc = 1 - std::exp(-dt() / kCool);
  auto heat = [&](double &g, double v) { const double d = v - g; g = std::fabs(d) < 0.01 ? v : g + d * (d > 0 ? kh : kc); return g; };   // every lamp follows its supply like a filament
  for (int i = 0; i < CTL_COUNT; i++) {
    if (!kCtl[i].lamp || warn_out[i] || unit_seg(i)) continue;
    const bool no_test = i == START_PB || i == CWP_TEST || i == PRESS_FAULT;
    final_v[i] = heat(glow[0][i], grp_v[lamp_grp[i]] * (i == ELT ? 1.0 : bright));
    lamp((Ctl)i, final_v[i]);
    if (L2V[i] >= 0) {
      double w = L2[i] < 0 ? 0 : L2[i];
      if (WS.test_advsy && !no_test) w = 1;
      if (!pwr || (!main_dc && no_ess(i)) || ((i == WARN_GPWS1 || i == WARN_GPWS2) ? !gann_ok : !adv_ok && !own_sup(i))) w = 0;
      lvs(L2V[i], heat(glow[1][i], w * bright));
    }
    if (L3V[i] >= 0) lvs(L3V[i], heat(glow[2][i], !pwr || (!main_dc && no_ess(i)) || (!adv_ok && !own_sup(i)) ? 0 : (WS.test_advsy && !no_test ? 1 : L3[i]) * bright));
  }
  lvs(lv_cmps, S.el.v_l_ess > 18 && !cb_off(CB_STBY_CMPS) ? bright : 0);   // card light of the standby compass: own breaker, dimmed with the caution lights
}

// ---- state slots (keep.h)
DH8D_KEEP(cwp) {
  KEEP(prev, mw_latched, mc_latched, was_pwr, mw_real, mc_real, WS.raw, WS.on, WS.flash, WS.bell_silenced);
}
// ---- end of state slots

}  // namespace dh8d

DH8D_SYSTEM(cwp, ::dh8d::O_CWP, ::dh8d::init, ::dh8d::update)
