#include <cstdio>
#include <cstring>
#include <cmath>
#include <initializer_list>
#include "cb.h"
#include "keep.h"
#include "sys.h"
#include "pwr.h"

namespace dh8d {
// remembered between frames and stored with a state (end of the file)
static double ecu_test_t = 0;

FuelInd FI;

#include "cb_tab.gen.h"

const char *cb_panel(int cb) {
  static const char *const N[4] = {"LEFT", "RIGHT", "AVIONICS", "115 V AC"};
  const int p = cb >= 0 && cb < CB_COUNT ? CBD[cb].panel : -1;
  return p >= 0 ? N[p] : "NO PANEL";
}

const char *bus_name(int b) {
  static const char *const N[B_COUNT] = {"L ESS", "R ESS", "L MAIN", "R MAIN", "L SEC", "R SEC", "STBY", "BATT", "L AC VAR", "R AC VAR",
                                         "L 115 VAC", "R 115 VAC", "BATT L", "BATT R"};
  return b >= 0 && b < B_COUNT ? N[b] : "";
}
double bus_v(int b) {
  const Elec &e = S.el;
  switch (b) {
    case B_L_ESS: return e.v_l_ess; case B_R_ESS: return e.v_r_ess; case B_L_MAIN: return e.v_l_main; case B_R_MAIN: return e.v_r_main;
    case B_L_SEC: return e.v_l_sec; case B_R_SEC: return e.v_r_sec; case B_STBY: return e.v_stby; case B_BATT: return e.v_bat_bus;
    case B_AC_L: return e.v_ac_l; case B_AC_R: return e.v_ac_r; case B_ACCF_L: return e.v_ac115[0]; case B_ACCF_R: return e.v_ac115[1];
    // battery power section of the left panel: MAIN / AUX BATT switch, and the left essential bus through its own breaker (L J3)
    case B_BATT_L: return std::fmax(on(MAIN_BATT) || on(AUX_BATT) ? std::fmax(on(MAIN_BATT) ? e.v_hot_main : 0, on(AUX_BATT) ? e.v_hot_aux : 0) - 0.6 : 0,
                                    cb_in(CB_LESS_BATT) ? e.v_l_ess - 0.6 : 0);
    case B_BATT_R: return e.v_hot_stby;        // of the right panel: on the standby battery, always live
    default: return 0;
  }
}
static bool is_ac(int b) { return b >= B_AC_L && b <= B_ACCF_R; }
bool bus_live(int b) { return is_ac(b) ? bus_v(b) > 100 : bus_v(b) > 18; }

static int lv_cb[CB_COUNT], lv_fl[CB_COUNT], lv_out = -2, lv_trc = -2;
static bool g_in[CB_COUNT], g_was[CB_COUNT], tripped[CB_COUNT];
static double flt_t[CB_COUNT], g_heat[CB_COUNT], g_amp[CB_COUNT];
static unsigned char g_rst[CB_COUNT];
static double sec_a[B_COUNT][2];          // working current per bus, [1] = its section on the avionics panel
static bool cb_init_done = false;
void cb_poll() {                          // 357 variables: read about 20 times a second, not in every frame
  static double w = 1;
  if ((w += dt()) < 0.045) return;
  w = 0;
  for (int i = 0; i < CB_COUNT; i++) g_in[i] = lvg_raw(lv_cb[i]) < 0.5;
}
static void cb_init() {
  if (cb_init_done) return;
  cb_init_done = true;
  char b[48];
  for (int i = 0; i < CB_COUNT; i++) {
    std::snprintf(b, sizeof b, "DH8D_CB_%s", CBD[i].key); lv_cb[i] = lv(b);
    lv_fl[i] = lv(CBD[i].fail);
  }
  lv_out = lv("DH8D_CB_OUT"); lv_trc = lv("DH8D_CB_TRIPPED");
  for (int i = 0; i < CB_COUNT; i++) g_was[i] = g_in[i] = lvg_raw(lv_cb[i]) < 0.5;
}

bool cb_in(int cb) { cb_init(); return cb >= 0 && cb < CB_COUNT && g_in[cb]; }
bool cb_tripped(int cb) { return cb >= 0 && cb < CB_COUNT && tripped[cb] && !cb_in(cb); }
double cb_amps(int cb) { return cb >= 0 && cb < CB_COUNT ? g_amp[cb] : 0; }
double cb_heat(int cb) { return cb >= 0 && cb < CB_COUNT ? g_heat[cb] : 0; }
int cb_resets(int cb) { return cb >= 0 && cb < CB_COUNT ? g_rst[cb] : 0; }
void cb_set(int cb, bool in) {
  cb_init();
  if (cb < 0 || cb >= CB_COUNT) return;
  lvs(lv_cb[cb], in ? 0 : 1);
  g_in[cb] = in;                            // cb_update() sees the change (hot after a trip: it comes out again)
  dh8::log("dh8d: circuit breaker %s (%s %s) %s", CBD[cb].name, cb_panel(cb), CBD[cb].grid, in ? "pushed in" : "pulled");
}
bool cb_restore(int cb, int st) {
  cb_init();
  if (cb < 0 || cb >= CB_COUNT) return false;
  lvs(lv_cb[cb], st > 0 ? 1 : 0); g_in[cb] = g_was[cb] = st <= 0;
  tripped[cb] = st > 1; g_heat[cb] = 0;
  return true;
}

// ---- feeders: parallel breakers that carry a whole section -----------------------------------------------------------------
static int nin(int a, int b, int c = -1, int d = -1) {
  const int k[4] = {a, b, c, d};
  int n = 0;
  for (int i : k) if (i >= 0 && g_in[i]) n++;
  return n;
}
static int npair(int a1, int a2, int b1, int b2) { return (g_in[a1] && g_in[a2] ? 1 : 0) + (g_in[b1] && g_in[b2] ? 1 : 0); }
int cb_feed(int f) {      // breakers left in of a feeder group; 0 = the section behind it is dead
  cb_init();
  switch (f) {
    case CF_L_MAIN: return nin(CB_LMAIN_IN1, CB_LMAIN_IN2, CB_LMAIN_IN3, CB_LMAIN_IN4);
    case CF_R_MAIN: return nin(CB_RMAIN_IN1, CB_RMAIN_IN2, CB_RMAIN_IN3, CB_RMAIN_IN4);
    case CF_L_SEC: return nin(CB_LSEC_IN1, CB_LSEC_IN2, CB_LSEC_IN3, CB_LSEC_IN4);
    case CF_R_SEC: return nin(CB_RSEC_IN1, CB_RSEC_IN2, CB_RSEC_IN3, CB_RSEC_IN4);
    case CF_L_ESS: return npair(CB_LESS_BUS1, CB_LMAIN_E1, CB_LESS_BUS2, CB_LMAIN_E2);    // two lines, a breaker at each end
    case CF_R_ESS: return npair(CB_RESS_BUS1, CB_RMAIN_E1, CB_RESS_BUS2, CB_RMAIN_E2);
    case CF_ESS_TIE: return g_in[CB_BUS_TIE_L] && g_in[CB_BUS_TIE_R] ? 1 : 0;
    case CF_ABATT: return nin(CB_ABATT_IN1, CB_ABATT_IN2);
    case CF_MBATT: return nin(CB_MBATT_IN1, CB_MBATT_IN2);
    case CF_AV_LM: return nin(CB_AVF_LM1, CB_AVF_LM2, CB_AVF_LM3);
    case CF_AV_LE: return nin(CB_AVF_LE1, CB_AVF_LE2, CB_AVF_LE3);
    case CF_AV_RM: return nin(CB_AVF_RM1, CB_AVF_RM2, CB_AVF_RM3);
    case CF_AV_RE: return nin(CB_AVF_RE1, CB_AVF_RE2);
    default: return 1;
  }
}
static double src_v(int cb) {             // voltage in front of the breaker
  const CbDef &d = CBD[cb];
  if (d.panel == 2) {                     // avionics panel: behind the AVIONIC FEEDERS of the lower panels
    const int f = d.bus == B_L_MAIN ? CF_AV_LM : d.bus == B_L_ESS ? CF_AV_LE : d.bus == B_R_MAIN ? CF_AV_RM : CF_AV_RE;
    if (!cb_feed(f)) return 0;
  }
  return bus_v(d.bus);
}
static bool src_live(int cb) { return src_v(cb) > (is_ac(CBD[cb].bus) ? 100 : 18); }
double cb_v(int cb) { return cb_in(cb) ? src_v(cb) : 0; }
bool cbp(int cb) { return cb_in(cb) && src_live(cb); }
bool cb_off(int a, int b, int c) {
  bool out = false;                          // no supply left and at least one breaker is out (a dead bus with all breakers in: the power checks of the system)
  for (int k : {a, b, c}) {
    if (k < 0) continue;
    if (cbp(k)) return false;
    out = out || !cb_in(k);
  }
  return out;
}

bool eqp(int eq) {
  switch (eq) {
    case EQ_ED: return cbp(CB_ED_L) || cbp(CB_ED_R);
    case EQ_MFD1: return cbp(CB_MFD1_ESS);            // one breaker only (AV B7)
    case EQ_MFD2: return cbp(CB_MFD2);
    case EQ_PFD1: return cbp(CB_PFD1);
    case EQ_PFD2: return cbp(CB_PFD2);
    case EQ_ISI: return cbp(CB_ISI);          // battery-essential
    case EQ_FMS1: return cbp(CB_FMS1);
    case EQ_FMS2: return cbp(CB_FMS2);
    case EQ_ARCDU1: return cbp(CB_ARCDU1) || cbp(CB_ARCDU1_M);
    case EQ_ARCDU2: return cbp(CB_ARCDU2) || cbp(CB_ARCDU2_M);
    case EQ_VHF1: return cbp(CB_VHF1);
    case EQ_VHF2: return cbp(CB_VHF2);
    case EQ_NAV1: return cbp(CB_NAV1);
    case EQ_NAV2: return cbp(CB_NAV2);
    case EQ_XPDR: { static int l = -1; if (l < 0) l = lv("DH8D_XPDR_UNIT"); return cbp(lvg(l) > 1.5 ? CB_XPDR2 : CB_XPDR); }   // the unit in use
    case EQ_TCAS: return cbp(CB_TCAS);
    case EQ_GPWS: return cbp(CB_GPWS);
    case EQ_WXR: return cbp(CB_WXR);
    case EQ_AFCS: return cbp(CB_AFCS1) || cbp(CB_AFCS2);
    case EQ_STALL1: return cbp(CB_STALL1);
    case EQ_STALL2: return cbp(CB_STALL2);
    case EQ_PUSHER: return cbp(CB_PUSHER) && cbp(CB_PUSHER2) && bus_live(B_AC_L) && bus_live(B_AC_R);   // lost with either AC bus
    case EQ_FLAPS_CONT: return cbp(CB_FLAPS_CONT);
    case EQ_HYD_PWR_XFER: return cbp(CB_HYD_PWR_XFER);
    case EQ_DC_BUS_TIE: return cbp(CB_DC_BUS_TIE);
    case EQ_FUEL_QTY1: return cbp(CB_FUEL_QTY1);
    case EQ_FUEL_QTY2: return cbp(CB_FUEL_QTY2);
    case EQ_FUEL_TEMP1: return cbp(CB_FUEL_TEMP1);
    case EQ_FUEL_TEMP2: return cbp(CB_FUEL_TEMP2);
    case EQ_XFER_VLV: return cbp(CB_XFER_VLV);
    case EQ_AUX_PUMP1: return cbp(CB_AUX_PUMP1);
    case EQ_AUX_PUMP2: return cbp(CB_AUX_PUMP2);
    case EQ_TRU_L: return cbp(CB_TRU_L);
    case EQ_TRU_R: return cbp(CB_TRU_R);
    case EQ_POS_LTS: return cbp(CB_POS_LTS);
    case EQ_STORM_LTS: return cbp(CB_STORM_LTS);
    case EQ_SIGNS: return cbp(CB_SIGNS);
    case EQ_CB_LTS: return cbp(CB_CB_LTS);   // copilot's CB panel light (the pilot's is on STORM / PLT CB PNL LTS)
    // a lamp needs its power breaker + its relay's control breaker (LDG CONT 1 left lamps, 2 right lamps: estimate)
    case EQ_LDG_APPR: return cbp(CB_LDG_APPR) && cbp(CB_LDG_CONT1);
    case EQ_LDG_APPR_R: return cbp(CB_LDG_APPR_R) && cbp(CB_LDG_CONT2);
    case EQ_LDG_FLARE: return cbp(CB_LDG_FLARE) && cbp(CB_LDG_CONT1);
    case EQ_LDG_FLARE_R: return cbp(CB_LDG_FLARE_R) && cbp(CB_LDG_CONT2);
    case EQ_TAXI_LTS: return cbp(CB_TAXI_LTS) && cbp(CB_TAXI_CONT);
    case EQ_WING_LTS: return cbp(CB_WING_LTS);
    case EQ_WING_LTS_R: return cbp(CB_WING_LTS_R);
    case EQ_LOGO_LTS: return cbp(CB_LOGO_LTS);
    case EQ_LOGO_LTS_R: return cbp(CB_LOGO_LTS_R);
    case EQ_ACOL_LTS: return cbp(CB_ACOL_LTS);
    case EQ_AIL_TRIM: return cbp(CB_AIL_TRIM);
    case EQ_RUD_TRIM: return cbp(CB_RUD_TRIM);
    case EQ_FCS_ECU: return cbp(CB_FCS_ECU1) || cbp(CB_FCS_ECU2);            // two supplies: a reset needs both out together
    case EQ_PDEICE_CONT: return cbp(CB_PDEICE_CONT1) || cbp(CB_PDEICE_CONT2);
    case EQ_PA_AMP: return cbp(CB_PA_AMP) || pa_relay();
    case EQ_FDR: return cbp(CB_FDR);
    case EQ_AIRSTAIR: return cbp(CB_AIRSTAIR);
    default: return false;
  }
}

// PA amplifier (breaker PA AMP). L:DH8D_FAIL_PA_AMP = 1 failed, 2 = hung up, a breaker reset clears it
bool pa_relay() { return S.wa.emer_lt && cbp(CB_PA_EMER); }
static int lv_paf = -2;
bool pa_amp() { if (lv_paf == -2) lv_paf = lv("DH8D_FAIL_PA_AMP"); return eqp(EQ_PA_AMP) && lvg(lv_paf) < 0.5; }
static void resets() {
  static int lf[4] = {-1, -1, -1, -1};
  double &test_t = ecu_test_t;
  if (lf[0] < 0) { lf[0] = lv("DH8D_FAIL_ROLL_SPLR_INBD_GND"); lf[1] = lv("DH8D_FAIL_ROLL_SPLR_OUTBD_GND"); lf[2] = lv("DH8D_FAIL_RUD1_HYD"); lf[3] = lv("DH8D_FAIL_RUD2_HYD"); }
  if (lv_paf == -2) lv_paf = lv("DH8D_FAIL_PA_AMP");
  if (!cb_in(CB_PA_AMP) && lvg(lv_paf) > 1.5) lvs(lv_paf, 0);
  static int lv_pf = -2; if (lv_pf == -2) lv_pf = lv("DH8D_FAIL_PUSHER_SYST_FAIL");
  if (!cb_in(CB_STALL1) && !cb_in(CB_STALL2) && lvg(lv_pf) > 1.5) lvs(lv_pf, 0);
  const bool ess = bus_live(B_L_ESS) || bus_live(B_R_ESS);
  if (!cb_in(CB_FCS_ECU1) && !cb_in(CB_FCS_ECU2)) test_t = 90;
  else if (test_t > 0 && eqp(EQ_FCS_ECU)) {
    test_t -= dt();
    if (test_t <= 0) for (int i = 0; i < 4; i++) if (lvg(lf[i]) > 1.5) lvs(lf[i], 0);
  }
  SX.fcs_ecu_off = ess && (!eqp(EQ_FCS_ECU) || test_t > 0);
}

// equipment that only draws while it is switched on / working
static bool working(int cb) {
  const Disp &d = S.di;
  static int l_wm[2] = {-2, -2}; if (l_wm[0] == -2) { l_wm[0] = lv("DH8D_SND_WIPER_L"); l_wm[1] = lv("DH8D_SND_WIPER_R"); }
  switch (cb) {
    case CB_ED_L: case CB_ED_R: return d.ed_pwr;
    case CB_ISI: return d.isis_pwr;
    case CB_WIPER_L: return lvg(l_wm[0]) > 0.5;
    case CB_WIPER_R: return lvg(l_wm[1]) > 0.5;
    case CB_PITOT_STBY: return S.ic.pitot_on[2];
    case CB_PITOT1_HT: return S.ic.pitot_on[0];
    case CB_PITOT2_HT: return S.ic.pitot_on[1];
    case CB_BOOT_HTR12: case CB_BOOT_HTR34: case CB_BOOT_HTR5: case CB_BOOT_HTR6: case CB_BOOT_DRN_L: case CB_BOOT_DRN_R:
      return std::lround(ctl(AF_MODE)) == 3 || S.oat < 5;
    case CB_AP_PITCH: case CB_AP_ROLL: return S.ap.ap;
    case CB_YD: return S.ap.yd;
    case CB_AIRSTAIR_LTS: case CB_BOARD_LTS: return S.on_ground;
    case CB_SEAT_HTR_L: case CB_SEAT_HTR_R: case CB_ATT_RDG_LTS: case CB_NVS1: case CB_NVS2: case CB_NVS3: case CB_NVS_CTRL: return !S.el.shed_dc;
    case CB_GALLEY_PWR: return !S.el.shed_dc && !S.el.shed_ac && (on(CAB_GPWR) || on(CAB_GALLEY_LT));   // switches of the attendant panel
    case CB_SIDEWALL1: case CB_SIDEWALL2: return !S.el.shed_dc && on(CAB_SIDE);
    case CB_LAVATORY: return !S.el.shed_dc && on(CAB_LAV_LT);
    case CB_CABIN_CEIL1: case CB_CABIN_CEIL2: return !S.el.shed_dc && on(CAB_CEIL);
    case CB_READ_LTS_L: case CB_READ_LTS_R: return !S.el.shed_dc && on(CAB_READ);
    case CB_OVHD_PNL_LTS: return ctl(LT_PANEL) > 0.5;
    case CB_GLRSHLD_LTS: return ctl(LT_FLOOD) > 0.5;
    case CB_ENGINST_LTS: return ctl(LT_ENGPNL) > 0.5;
    case CB_PED_PNL_LTS: return ctl(LT_PED) > 0.5;
    case CB_PLT_PNL_LTS: return ctl(LT_SIDE1) > 0.5;
    case CB_COPLT_PNL_LTS: return ctl(LT_SIDE2) > 0.5;
    case CB_MAP_LTS_L: return ctl(LT_MAP1) > 0.5 || ctl(LT_UTIL1) > 0.5 || ctl(LT_OBS) > 0.5;
    case CB_MAP_LTS_R: return ctl(LT_MAP2) > 0.5 || ctl(LT_UTIL2) > 0.5;
    case CB_MFD1_ESS: return d.mfd_pwr[0];
    case CB_MFD2: return d.mfd_pwr[1];
    case CB_PFD1: return d.pfd_pwr[0];
    case CB_PFD2: return d.pfd_pwr[1];
    case CB_FMS1: return d.cdu_pwr[0];
    case CB_FMS2: return d.cdu_pwr[1];
    case CB_ARCDU1: return d.arcdu_pwr[0];
    case CB_ARCDU2: return d.arcdu_pwr[1];
    case CB_POS_LTS: return on(LT_NAV);
    case CB_STORM_LTS: return on(LT_STORM);
    case CB_SIGNS: { static AV gl{"GEAR HANDLE POSITION", "bool", 0}; return on(SIGN_BELTS) || on(SIGN_NOSMOKE) || gl.get() > 0.5; }
    case CB_CB_LTS: return on(LT_CB1) || on(LT_CB2);
    case CB_LDG_APPR: case CB_LDG_FLARE: return on(cb == CB_LDG_APPR ? LT_LDG_APPR : LT_LDG_FLARE) && cbp(CB_LDG_CONT1);
    case CB_LDG_APPR_R: case CB_LDG_FLARE_R: return on(cb == CB_LDG_APPR_R ? LT_LDG_APPR : LT_LDG_FLARE) && cbp(CB_LDG_CONT2);
    case CB_TAXI_LTS: return on(LT_TAXI) && cbp(CB_TAXI_CONT);
    case CB_WING_LTS: case CB_WING_LTS_R: return on(LT_WING);
    case CB_LOGO_LTS: case CB_LOGO_LTS_R: return on(LT_LOGO);
    case CB_ACOL_LTS: return ctl(LT_ACOL) > 0.5;
    case CB_WXR: return S.di.wx[0] || S.di.wx[1];
    default: return true;
  }
}

// currents of one frame: the breakers of the consumers, then the feeders with what is behind them
static double g_dt = 0;
static void currents() {
  const Elec &e = S.el;
  std::memset(sec_a, 0, sizeof sec_a);
  for (int i = 0; i < CB_COUNT; i++) {
    g_amp[i] = CBD[i].amps > 0 && cbp(i) && working(i) ? CBD[i].amps : 0;
    sec_a[CBD[i].bus][CBD[i].panel == 2] += g_amp[i];
  }
  // equipment on two supplies: the second one carries it when the first has no voltage
  static const int TWO[][2] = {{CB_FAN1_PRI, CB_FAN1_SEC}, {CB_FAN2_PRI, CB_FAN2_SEC}, {CB_FAN3_PRI, CB_FAN3_SEC}, {CB_AHRS1, CB_AHRS1_M}, {CB_AHRS2, CB_AHRS2_M}, {CB_AHRSCP1, CB_AHRSCP1_M},
                               {CB_AHRSCP2, CB_AHRSCP2_M}, {CB_AUDIO1, CB_AUDIO1_M}, {CB_AUDIO2, CB_AUDIO2_M}, {CB_ARCDU1, CB_ARCDU1_M}, {CB_ARCDU2, CB_ARCDU2_M}};
  for (const auto &w : TWO) if (!cbp(w[0]) && cbp(w[1]) && working(w[0])) { g_amp[w[1]] = CBD[w[0]].amps; sec_a[CBD[w[1]].bus][CBD[w[1]].panel == 2] += g_amp[w[1]]; }
  auto put = [](double a, int c1, int c2 = -1, int c3 = -1, int c4 = -1) {   // a shared by the breakers that are in
    const int k[4] = {c1, c2, c3, c4}; const int n = nin(c1, c2, c3, c4);
    for (int i : k) if (i >= 0) g_amp[i] = n && g_in[i] ? a / n : 0;
  };
  auto line2 = [](double a, int a1, int a2, int b1, int b2) {
    const int n = npair(a1, a2, b1, b2);
    g_amp[a1] = g_amp[a2] = g_in[a1] && g_in[a2] ? a / n : 0; g_amp[b1] = g_amp[b2] = g_in[b1] && g_in[b2] ? a / n : 0;
  };
  auto tot = [](int b) { return sec_a[b][0] + sec_a[b][1]; };
  put(sec_a[B_L_MAIN][1], CB_AVF_LM1, CB_AVF_LM2, CB_AVF_LM3); put(sec_a[B_L_ESS][1], CB_AVF_LE1, CB_AVF_LE2, CB_AVF_LE3);
  put(sec_a[B_R_MAIN][1], CB_AVF_RM1, CB_AVF_RM2, CB_AVF_RM3); put(sec_a[B_R_ESS][1], CB_AVF_RE1, CB_AVF_RE2);
  put(tot(B_L_SEC), CB_LSEC_IN1, CB_LSEC_IN2, CB_LSEC_IN3, CB_LSEC_IN4); put(tot(B_R_SEC), CB_RSEC_IN1, CB_RSEC_IN2, CB_RSEC_IN3, CB_RSEC_IN4);
  const bool main_l = e.v_l_main > e.v_bat_bus - 0.2 && cb_feed(CF_L_ESS), main_r = e.v_r_main > e.v_bat_bus - 0.2 && cb_feed(CF_R_ESS);
  const double el = tot(B_L_ESS) + sec_a[B_BATT_L][0] + CB_BASE_ESS / 2, er = tot(B_R_ESS) + CB_BASE_ESS / 2;
  line2(main_l ? el : 0, CB_LESS_BUS1, CB_LMAIN_E1, CB_LESS_BUS2, CB_LMAIN_E2); line2(main_r ? er : 0, CB_RESS_BUS1, CB_RMAIN_E1, CB_RESS_BUS2, CB_RMAIN_E2);
  put(tot(B_L_MAIN) + (main_l ? el : 0), CB_LMAIN_IN1, CB_LMAIN_IN2, CB_LMAIN_IN3, CB_LMAIN_IN4);
  put(tot(B_R_MAIN) + (main_r ? er : 0), CB_RMAIN_IN1, CB_RMAIN_IN2, CB_RMAIN_IN3, CB_RMAIN_IN4);
  const double bat = e.v_bat_bus > 18 && !main_l && !main_r ? el + er : 0;      // the essential buses on the batteries
  put(bat * 0.4, CB_ABATT_IN1, CB_ABATT_IN2); put(bat * 0.4, CB_MBATT_IN1, CB_MBATT_IN2);
  put(bat * 0.2, CB_STBY_BATT_R);
  const double x = cb_feed(CF_ESS_TIE) && main_l != main_r ? (main_l ? er : el) : 0;
  put(x, CB_BUS_TIE_L); put(x, CB_BUS_TIE_R);
  put(sec_a[B_BATT_L][0], CB_LESS_BATT);
  // 115 V AC, per phase
  auto ac = [](int cb, bool run, double a) { g_amp[cb] = run && cbp(cb) ? a : 0; };
  ac(CB_TRU_L, e.tru_on[0], e.a_tru[0] * 28 / 0.85 / 345); ac(CB_TRU_R, e.tru_on[1], e.a_tru[1] * 28 / 0.85 / 345);
  ac(CB_AUX_PUMP1, S.fu.aux_pump[0], 4); ac(CB_AUX_PUMP2, S.fu.aux_pump[1], 4);
  ac(CB_WSHLD_L, S.ic.wshld[0], 20); ac(CB_WSHLD_R, S.ic.wshld[1], 20); ac(CB_SIDEWDO_HT, S.ic.side_wdo, 8);
  ac(CB_ENG1_ADPT, S.ic.intake_htr[0], 8); ac(CB_ENG2_ADPT, S.ic.intake_htr[1], 8);
}

ElecLoad cb_loads() {
  ElecLoad l{0, 0, 0, 0, 0, 0, 0, 0};
  l.ess_l = sec_a[B_L_ESS][0] + sec_a[B_L_ESS][1] + sec_a[B_BATT_L][0]; l.ess_r = sec_a[B_R_ESS][0] + sec_a[B_R_ESS][1] + sec_a[B_BATT_R][0];
  l.ess = CB_BASE_ESS + l.ess_l + l.ess_r;
  l.main_l = sec_a[B_L_MAIN][0] + sec_a[B_L_MAIN][1]; l.main_r = sec_a[B_R_MAIN][0] + sec_a[B_R_MAIN][1];
  l.sec_l = sec_a[B_L_SEC][0]; l.sec_r = sec_a[B_R_SEC][0]; l.sec = l.sec_l + l.sec_r;
  return l;
}

// ---- functions that end through the failure logic of their system (variable names literal) ------------------------------------
#define FORCE(name, cond) do { static int id = -2; if (id == -2) id = lv("DH8D_FAIL_" name); lv_force(id, (cond) ? 1 : 0); } while (0)
static void forces() {
  const Eng &en = S.en;
  // FADEC: a running engine feeds its FADEC from its own alternators (from about 50 % NH, estimate); without them both channels out = dead
  // (one channel out: the other one governs, ENG FADEC caution only: fadec.cpp)
  FORCE("FADEC_TOTAL1", cb_off(CB_FADEC1_A, CB_FADEC1_B) && en.nh[0] < 50); FORCE("FADEC_TOTAL2", cb_off(CB_FADEC2_A, CB_FADEC2_B) && en.nh[1] < 50);
  FORCE("PEC1", cb_off(CB_PEC1_A, CB_PEC1_B)); FORCE("PEC2", cb_off(CB_PEC2_A, CB_PEC2_B));
  FORCE("PITOT1", cb_off(CB_PITOT1_HT)); FORCE("PITOT2", cb_off(CB_PITOT2_HT)); FORCE("PITOT_STBY", cb_off(CB_PITOT_STBY));
  FORCE("ICE_DET", cb_off(CB_ICE_DET1, CB_ICE_DET2));
  FORCE("ENG_ADPT1", cb_off(CB_ENG1_ADPT)); FORCE("ENG_ADPT2", cb_off(CB_ENG2_ADPT));
  FORCE("DEICE_TIMER", cb_off(CB_BOOT_TIMER));
  FORCE("NWS", cb_off(CB_NWS_CONT1, CB_NWS_CONT2));
  FORCE("INBD_ANTI_SKID", cb_off(CB_ANTISKID_IN)); FORCE("OUTBD_ANTI_SKID", cb_off(CB_ANTISKID_OUT));
  FORCE("FIRE_LOOP1", cb_off(CB_FIRE_DET1)); FORCE("FIRE_LOOP1B", cb_off(CB_FIRE_DET1));
  FORCE("FIRE_LOOP2", cb_off(CB_FIRE_DET2)); FORCE("FIRE_LOOP2B", cb_off(CB_FIRE_DET2));
  FORCE("PITCH_TRIM", cb_off(CB_ETRIM_ACT1, CB_ETRIM_ACT2)); FORCE("ETRIM_IND", cb_off(CB_ETRIM_IND));
  FORCE("ELEVATOR_FEEL", cb_off(CB_FEEL1) || cb_off(CB_FEEL2));
  FORCE("ROLL_SPLR_INBD_GND", cb_off(CB_SPLR_INBD)); FORCE("ROLL_SPLR_OUTBD_GND", cb_off(CB_SPLR_OUTBD));
  FORCE("PRESS_AUTO", cb_off(CB_PRESS_AUTO));
  // three avionics fans, each with a primary and a second supply, one control
  const int nfan = (cb_off(CB_FAN1_PRI, CB_FAN1_SEC) ? 0 : 1) + (cb_off(CB_FAN2_PRI, CB_FAN2_SEC) ? 0 : 1) + (cb_off(CB_FAN3_PRI, CB_FAN3_SEC) ? 0 : 1);
  FORCE("AVIONICS_FANS", nfan == 0 || cb_off(CB_FAN_CONT));
  FORCE("IAS_FAIL_1", cb_off(CB_ADC1) || SX.probe_lost[0]); FORCE("ALT_FAIL_1", cb_off(CB_ADC1) || SX.probe_lost[0]); FORCE("IAS_FAIL_2", cb_off(CB_ADC2) || SX.probe_lost[1]); FORCE("ALT_FAIL_2", cb_off(CB_ADC2) || SX.probe_lost[1]);
  FORCE("ATT_FAIL_1", cb_off(CB_AHRS1, CB_AHRS1_M)); FORCE("HDG_FAIL_1", cb_off(CB_AHRS1, CB_AHRS1_M));
  FORCE("ATT_FAIL_2", cb_off(CB_AHRS2, CB_AHRS2_M)); FORCE("HDG_FAIL_2", cb_off(CB_AHRS2, CB_AHRS2_M));
  FORCE("RA_FAIL", cb_off(CB_RAD_ALT));
  FORCE("IOP1", cb_off(CB_AFCS1)); FORCE("IOM1", cb_off(CB_AFCS1)); FORCE("L_FD_FAIL", cb_off(CB_AFCS1));
  FORCE("IOP2", cb_off(CB_AFCS2)); FORCE("IOM2", cb_off(CB_AFCS2)); FORCE("R_FD_FAIL", cb_off(CB_AFCS2));
  FORCE("AFCS_CTRL_INOP", cb_off(CB_FGCP1, CB_FGCP2));
}
#undef FORCE

// control panels without power: their knobs and keys move, nothing listens
static void panels() {
  struct P { int a, b; Ctl c[9]; int n; };
  static const P PN[] = {
    {CB_EFCP1, -1, {EFCP1_RANGE, EFCP1_FORMAT, EFCP1_NAVSRC, EFCP1_BRG1, EFCP1_BRG2, EFCP1_WX, EFCP1_TCAS, EFCP1_DATA, BARO1}, 9},
    {CB_EFCP2, -1, {EFCP2_RANGE, EFCP2_FORMAT, EFCP2_NAVSRC, EFCP2_BRG1, EFCP2_BRG2, EFCP2_WX, EFCP2_TCAS, EFCP2_DATA, BARO2}, 9},
    {CB_ICP1, -1, {ICP1_SEL, ICP1_SET, ICP1_MINS, ICP1_MINS_SET}, 4}, {CB_ICP2, -1, {ICP2_SEL, ICP2_SET, ICP2_MINS, ICP2_MINS_SET}, 4},
    {CB_ESCP, -1, {MFD1_FMT, MFD2_FMT, MFD1_SYS, MFD2_SYS, ATT_HDG_SRC1, ADC_SRC1, PFD1_FMT, PFD2_FMT}, 8},
    {CB_WXR_CP, -1, {WX_MODE, WX_TILT, WX_GAIN, WX_RCT, WX_TGT, WX_STAB, WX_SECT}, 7},
    {CB_CLOCK1, CB_CLOCK1_B, {CLOCK1_CHR, CLOCK1_ET, CLOCK1_SEL, CLOCK1_MODE, CLOCK1_DIM}, 5},
    {CB_CLOCK2, CB_CLOCK2_B, {CLOCK2_CHR, CLOCK2_ET, CLOCK2_SEL, CLOCK2_MODE, CLOCK2_DIM}, 5}};
  static bool was[sizeof PN / sizeof PN[0]];
  for (int i = 0; i < (int)(sizeof PN / sizeof PN[0]); i++) {
    const bool d = cb_off(PN[i].a, PN[i].b);
    if (d == was[i]) continue;
    was[i] = d;
    for (int k = 0; k < PN[i].n; k++) ctl_dead(PN[i].c[k], d);
  }
}

void cb_update() {
  cb_init();
  const double t = g_dt = dt();
  currents();
  int nout = 0, ntr = 0;
  if (repaired()) for (int i = 0; i < CB_COUNT; i++) { g_rst[i] = 0; g_heat[i] = 0; }
  static double hook_t = 0; hook_t += t;
  const bool hooks = hook_t >= 0.1; static unsigned char hk[CB_COUNT];
  if (hooks) { hook_t = 0; for (int i = 0; i < CB_COUNT; i++) hk[i] = (unsigned char)lvg_raw(lv_fl[i]); }
  const double kh = 1 - std::exp(-t / 50.0);
  for (int i = 0; i < CB_COUNT; i++) {
    bool in = g_in[i];
    if (in && !g_was[i] && tripped[i]) {
      if (g_heat[i] > 1.0) {                                    // still hot: it does not latch
        lvs(lv_cb[i], 1); g_in[i] = in = false;
        dh8::log("dh8d: circuit breaker %s does not hold (hot after the trip)", CBD[i].name);
      } else { tripped[i] = false; if (g_rst[i] < 9) g_rst[i]++; }
    }
    // short in the circuit: the breaker trips once current flows (breaker in, bus live)
    const bool live = in && src_live(i);
    if (live && hk[i] >= 2) g_amp[i] = std::fmax(g_amp[i], 2 * CBD[i].rating);
    const double q = live ? g_amp[i] / CBD[i].rating : 0;
    if (g_heat[i] > 1e-4 || q > 0) g_heat[i] += (q * q - g_heat[i]) * kh;
    bool trip = live && g_heat[i] > 1.32;
    if (live && hk[i] == 1) { flt_t[i] += t; if (flt_t[i] >= 0.2) { trip = true; g_heat[i] = std::fmax(g_heat[i], 1.32); } } else flt_t[i] = 0;
    if (trip) {
      lvs(lv_cb[i], 1); g_in[i] = in = false; tripped[i] = true; flt_t[i] = 0; g_amp[i] = 0;
      dh8::log("dh8d: circuit breaker %s (%s panel %s) TRIPPED", CBD[i].name, cb_panel(i), CBD[i].grid);
    }
    g_was[i] = in;
    if (!in) { nout++; if (tripped[i]) ntr++; }
  }
  static int p_out = -1, p_tr = -1;
  if (nout != p_out) { p_out = nout; lvs(lv_out, nout); }
  if (ntr != p_tr) { p_tr = ntr; lvs(lv_trc, ntr); }
  forces();
  panels();
  resets();
  // equipment power bitmasks (tests / EFB study pages): L:DH8D_EQP_A = Eq 0..23, L:DH8D_EQP_B = Eq 24..47 (bit = Eq - 24)
  static int lv_ea = -2, lv_eb = -2; if (lv_ea == -2) { lv_ea = lv("DH8D_EQP_A"); lv_eb = lv("DH8D_EQP_B"); }
  double a = 0, b = 0;
  for (int q = 0; q < EQ_COUNT; q++) if (eqp(q)) { if (q < 24) a += (double)(1u << q); else b += (double)(1u << (q - 24)); }
  lvs(lv_ea, a); lvs(lv_eb, b);
  { static int l_ld = -2; static double was = -1; if (l_ld == -2) l_ld = lv("DH8D_CB_LOAD");   // current of all consumers behind their breakers, A (tests)
    double s = 0; for (const auto &r : sec_a) s += r[0] + r[1];
    s = std::round(s * 100) / 100; if (s != was) { was = s; lvs(l_ld, s); } }
}

// ---- state slots (keep.h)
DH8D_KEEP(cb) {
  KEEP(ecu_test_t);
  KEEP(g_in, g_was, tripped, flt_t, g_heat, FI.burn_more); }
// ---- end of state slots

}  // namespace dh8d
