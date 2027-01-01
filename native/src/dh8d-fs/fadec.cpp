// FADEC: power lever zones (MAX REV .. DISC .. FLT IDLE .. RATING detent .. over-travel), engine ratings (MCR / MCL / NTOP / reduced TOP / MTOP / MCP)
// from condition lever, engine control panel, uptrim and bleed, FLT IDLE gate in flight, limits and colours for the ED, exceedance record, torque schedule.
// The power lever is the MSFS throttle; engines.cpp follows the torque schedule computed here (PW.trq_tgt).
#include "cb.h"
#include "keep.h"
#include "dh8d.h"
#include "pwr.h"
#include "eng_law.h"
#include "eng_model.h"
#include <cstdio>

namespace dh8d {

Pwr PW;

static AV a_thr[2] = {{"GENERAL ENG THROTTLE LEVER POSITION", "percent over 100", 1}, {"GENERAL ENG THROTTLE LEVER POSITION", "percent over 100", 2}};
static AV a_palt{"PRESSURE ALTITUDE", "feet", 0};
extern double np_ramp[2];   // pec.cpp
static int lv_fail[2] = {-1, -1}, lv_ftot[2] = {-1, -1}, lv_fpp[2] = {-1, -1}, lv_caut[6];
static int lv_mtop = -1, lv_opt_mtop = -1, lv_mcl = -1, lv_mcr = -1, lv_rdc_dec = -1, lv_rdc_rst = -1;
static double prev_btn[6];
static double rdc_hold = 0, rdc_rep = 0;
static int lv_pub[8], lv_lim[25], lv_mcp[2] = {-1, -1}, lv_trig[2] = {-1, -1}, lv_beta_horn = -1;
// exceedance record, L:DH8D_EXC_<name><engine> (names in kExc), peaks / time above the continuous limit
static const char *const kExc[18] = {"TRQ", "ITT", "NH", "NP", "OILP", "OILT", "TO_TIME", "STARTER", "HOT_START", "SHUTDOWN",
                                     "TRQ_PK", "ITT_PK", "NH_PK", "NP_PK", "TRQ_T", "ITT_T", "NH_T", "NP_T"};
struct ExcRec { bool f[10]; double pk[4], tm[4], run[4], oil_t[2]; };
static ExcRec EXR[2];
static int lv_exc[2][18], lv_exc_any = -1, lv_exc_rst = -1;
// ground running against the wind: power above the wind table (L:DH8D_EXC_GND_WIND) and operation in winds above 50 kt (L:DH8D_EXC_GND_WIND_KT = the highest)
static AV a_wspd{"AMBIENT WIND VELOCITY", "knots", 0}, a_wdir{"AMBIENT WIND DIRECTION", "degrees", 0},
    a_hdgt{"PLANE HEADING DEGREES TRUE", "degrees", 0}, a_gs{"GROUND VELOCITY", "knots", 0};
static int lv_gw = -1, lv_gw_kt = -1;
static bool gw_exc = false;
static double gw_kt = 0, gw_t = 0;

// Rating torques, % of the ED scale (100 % = 5071 shp at 1020 rpm): pwr.h ntop_torque .. mcr_torque with altitude, OAT, airspeed and bleed.
// 106 % is the torque limit (red radial; amber arc 100..106), reached only with the levers past the RATING detent in flight, never a bug.
// Maximum reverse 35 %, reduced take-off down to 90 % of NTOP. TQ_MCR: schedule fallback without a rating (condition lever at FUEL OFF).
static const double TQ_NTOP = TQ_NTOP_ISA, TQ_MTOP = TQ_MTOP_ISA, TQ_MCR = 76.0, TQ_FI = 4.0,
                    TQ_MAXREV = 35.0, TQ_RED = 106.0, RDC_MAX = 0.10 * TQ_NTOP, RDC_STEP = 0.02 * TQ_NTOP;
// flight idle torque: TQ_FI_AIR (0.3 %) in the air at every speed, TQ_FI on the ground
static double fi_torque() { return S.on_ground ? TQ_FI : TQ_FI_AIR; }
// limits: ITT 880 C, 920 C in a start and for 20 s; NH / NL 100 %, 101.2 / 102.3 % for 20 s; Np 1020, 1071 continuous overspeed; NTOP red radials vary with OAT
static const double ITT_MAX = 880, ITT_START = 920, NH_TRANS = 101.2, NH_LIM_PULL = NH_TRANS - 0.5, NP_MAX = 1020, NP_OVSPD = 1071, NPT_MAX = 1173, OVT_MAX = 125.0;

// red radials of the normal take-off rating against the outside air temperature (C)
static double itt_ntop(double t) { t = clamp(t, -40, 33); return 836.96 + 64.08 * std::tanh((t - 4) / 50) - 0.7804 * t; }
static double nl_ntop(double t) { t = clamp(t, -50, 50); return 96.873 + 1.788 * std::tanh((t + 2) / 31) - 0.00456 * t; }
static double nh_ntop(double t) { t = clamp(t, -50, 50); return 98.516 + 1.821 * std::tanh((t - 18) / 59) - 0.01172 * t; }
static bool btn(int k, int id) {   // panel pushbutton L:var: rising edge
  const double v = lvg(id);
  const bool e = v >= 0.5 && prev_btn[k] < 0.5;
  prev_btn[k] = v;
  return e;
}

static void init() {
  lv_trig[0] = lv("DH8D_PL1_TRIG"); lv_trig[1] = lv("DH8D_PL2_TRIG"); lv_beta_horn = lv("DH8D_AUR_BETA_HORN");
  lv_mcp[0] = lv("DH8D_ENG_RATING_MCP1"); lv_mcp[1] = lv("DH8D_ENG_RATING_MCP2");
  lv_mtop = lv("DH8D_MTOP"); lv_opt_mtop = lv("DH8D_OPT_MTOP"); lv_mcl = lv("DH8D_MCL"); lv_mcr = lv("DH8D_MCR");
  lv_fail[0] = lv("DH8D_FAIL_FADEC1"); lv_fail[1] = lv("DH8D_FAIL_FADEC2");
  lv_ftot[0] = lv("DH8D_FAIL_FADEC_TOTAL1"); lv_ftot[1] = lv("DH8D_FAIL_FADEC_TOTAL2");
  lv_fpp[0] = lv("DH8D_FAIL_PWRPLANT1"); lv_fpp[1] = lv("DH8D_FAIL_PWRPLANT2");
  const char *cn[6] = {"DH8D_CAUT_ENG_FADEC1", "DH8D_CAUT_ENG_FADEC2", "DH8D_CAUT_ENG_HOT1", "DH8D_CAUT_ENG_HOT2", "DH8D_ENG_LIMITING1", "DH8D_ENG_LIMITING2"};
  for (int k = 0; k < 6; k++) lv_caut[k] = lv(cn[k]);
  lv_rdc_dec = lv("DH8D_RDC_TOP_DEC"); lv_rdc_rst = lv("DH8D_RDC_TOP_RESET");
  const char *pub[8] = {"DH8D_ENG_RATING1", "DH8D_ENG_RATING2", "DH8D_ENG_TRQ_BUG1", "DH8D_ENG_TRQ_BUG2", "DH8D_ENG_UPTRIM1",
                        "DH8D_ENG_UPTRIM2", "DH8D_ENG_RDC_TOP", "DH8D_ENG_FI_GATE"};
  for (int i = 0; i < 8; i++) lv_pub[i] = lv(pub[i]);
  const char *lim[25] = {"DH8D_ENG_ITT_RED1", "DH8D_ENG_ITT_RED2", "DH8D_ENG_NH_RED1", "DH8D_ENG_NH_RED2", "DH8D_ENG_NL_RED1", "DH8D_ENG_NL_RED2",
                         "DH8D_ENG_TRQ_ST1", "DH8D_ENG_TRQ_ST2", "DH8D_ENG_ITT_ST1", "DH8D_ENG_ITT_ST2", "DH8D_ENG_NH_ST1", "DH8D_ENG_NH_ST2",
                         "DH8D_ENG_NP_ST1", "DH8D_ENG_NP_ST2", "DH8D_ENG_OILP_ST1", "DH8D_ENG_OILP_ST2", "DH8D_ENG_OILT_ST1", "DH8D_ENG_OILT_ST2",
                         "DH8D_ENG_TO_TIME1", "DH8D_ENG_TO_TIME2", "DH8D_ENG_RDC_INOP", "DH8D_WARN_ENG_FADEC_FAIL1", "DH8D_WARN_ENG_FADEC_FAIL2",
                         "DH8D_ENG_PWRPLANT_ADV", "DH8D_ENG_MTOP"};
  for (int i = 0; i < 25; i++) lv_lim[i] = lv(lim[i]);
  for (int i = 0; i < 2; i++)
    for (int k = 0; k < 18; k++) { char b[40]; std::snprintf(b, sizeof b, "DH8D_EXC_%s%d", kExc[k], i + 1); lv_exc[i][k] = lv(b); }
  lv_exc_any = lv("DH8D_EXC_ANY"); lv_exc_rst = lv("DH8D_EXC_RESET");
  lv_gw = lv("DH8D_EXC_GND_WIND"); lv_gw_kt = lv("DH8D_EXC_GND_WIND_KT"); gw_exc = false; gw_kt = 0; gw_t = 0;
  for (int i = 0; i < 2; i++) EXR[i] = ExcRec{};
  PW = Pwr{};
  for (int i = 0; i < 2; i++) { PW.mix[i] = 1; PW.np_tgt[i] = 0; }
}

// every power lever write of our own goes through pl_write (logged, stamped); a jump of more than 0.08 in one frame that is not ours is logged with its context
static double pl_own_t[2] = {-9, -9}, pl_prev[2] = {-9, -9}, pl_wlog[2] = {-9, -9}, pl_jlog[2] = {-9, -9};
static const char *pl_wwhy[2] = {"", ""};
#ifdef DH8_MSFS2020
// MSFS 2020 ignores TURB ENG N1 LOSS: the power lever is L:DH8D_PL_LEVER1/2 (cockpit lever, hardware axes, throttle keys - dh8d-fs/thrcal.cpp) and the MSFS throttle
// is the FADEC's actuator (engines.cpp). At the first read the levers take the MSFS throttle the flight was loaded with.
static int lv_pl[2] = {-1, -1};
static void pl_boot() {
  if (lv_pl[0] >= 0) return;
  for (int i = 0; i < 2; i++) { lv_pl[i] = lv(i ? "DH8D_PL_LEVER2" : "DH8D_PL_LEVER1"); lvs(lv_pl[i], clamp(a_thr[i].get(), PL_MAXREV, 1.0)); }
  dh8::log("dh8d: power levers (MSFS 2020) = L:DH8D_PL_LEVER1/2, %.3f / %.3f from the MSFS throttle at load; the MSFS throttle is "
            "the FADEC actuator from now on", lvg(lv_pl[0]), lvg(lv_pl[1]));
}
double pl_get(int i) { pl_boot(); return i == 0 || i == 1 ? lvg(lv_pl[i]) : 0; }
void pl_set(int i, double v) { pl_boot(); if (i == 0 || i == 1) lvs(lv_pl[i], clamp(v, PL_MAXREV, 1.0)); }
#else
double pl_get(int i) { return i == 0 || i == 1 ? a_thr[i].get() : 0; }
// DISC .. full forward through THROTTLEn_SET (0..16383 = 0..1); only the reverse range is written to the A:var
void pl_set(int i, double v) {
  if (i < 0 || i > 1) return;
  v = clamp(v, PL_MAXREV, 1.0);
  if (v >= 0) kev(i ? "THROTTLE2_SET" : "THROTTLE1_SET", std::round(v * 16383));
  else a_thr[i].set(v);
}
#endif
void pl_write(int i, double v, const char *why) {
  static int lv_pas = lv("DH8D_ENG_MSFS_NATIVE");   // 2 = hands off the MSFS engine (sim test)
  if (i < 0 || i > 1 || lvg(lv_pas) > 1.5) return;
  v = clamp(v, PL_MAXREV, 1.0);
  const double was = pl_get(i);
  pl_set(i, v);
  pl_own_t[i] = now(); pl_prev[i] = v;
  if (now() - pl_wlog[i] > 1.0 || why != pl_wwhy[i]) {
    pl_wlog[i] = now(); pl_wwhy[i] = why;
    dh8::log("dh8d: PL%d set %.3f -> %.3f by the module (%s)", i + 1, was, v, why);
  }
}

static int zone_of(double pl) {
  if (pl < -0.15) return Z_REV;
  if (pl < 0.01) return pl < -0.01 ? Z_REV : Z_DISC;
  if (pl < PL_FI - 0.005) return Z_BETA;
  if (pl < PL_DET_LO) return Z_FLIGHT;
  if (pl <= PL_DET_HI) return Z_RATING;
  return Z_OVER;
}

static double rdc_air_t = 0, fi_off_t = 1e9, oil_to_t = 0; static bool rdc_gear_up = false;   // times since the lift-off
static void update() {
  const double t = dt();
  Eng &en = S.en;
  const bool dc = S.el.dc_any();
  // ---------------------------------------------------------------- engine control panel (rating buttons)
  { static bool had = false;                                   // MTOP key: aircraft option; taking it out ends a selection made with it
    const bool key = lvg(lv_opt_mtop) >= 0.5, press = btn(0, lv_mtop);
    if (key && press && dc) PW.mtop = !PW.mtop;
    if (had && !key) PW.mtop = false;
    had = key; }
  if (btn(1, lv_mcl) && dc) { PW.mcl_ovr = true; PW.mcr_ovr = false; }
  if (btn(2, lv_mcr) && dc) { PW.mcr_ovr = true; PW.mcl_ovr = false; }
  const bool cl_max = en.cl[0] > 3.5 && en.cl[1] > 3.5;
  // RDC TOP TRQ DEC: each press (and every 0.5 s while held) takes 2 % of the NTOP power off, down to 90 %. Only on the ground at the NTOP rating with
  // both power levers below the RATING detent. Held longer than 10 s the function is inoperative (NTOP) until RESET.
  {
    const bool held = lvg(lv_rdc_dec) >= 0.5 && dc;
    const bool press = btn(3, lv_rdc_dec);
    const bool can = dc && cl_max && S.on_ground && !PW.rdc_inop && !PW.mtop && pl_get(0) < PL_DET_LO && pl_get(1) < PL_DET_LO;
    if (held) { rdc_hold += t; rdc_rep += t; } else { rdc_hold = 0; rdc_rep = 0; }
    if (can && (press || (rdc_hold > 0.5 && rdc_rep >= 0.5))) { PW.rdc_top = clamp(PW.rdc_top + RDC_STEP, 0, RDC_MAX); rdc_rep = 0; }
    if (rdc_hold > 10 && !PW.rdc_inop) { PW.rdc_inop = true; PW.rdc_top = 0; dh8::log("dh8d: RDC TOP TRQ DEC held > 10 s - reduced power inoperative"); }
    if (btn(4, lv_rdc_rst) && dc) { PW.rdc_top = 0; PW.rdc_inop = false; }
    // The reduction is for this departure only, MAX / 1020 gives NTOP again afterwards (approach, go-around): it ends in the air when the condition lever
    // of a running engine leaves MAX / 1020 (climb power), when the gear lever goes down again or after 10 min, at the latest at the next touchdown.
    static AV a_gearh{"GEAR HANDLE POSITION", "bool", 0};
    double &air_t = rdc_air_t; bool &gear_up = rdc_gear_up;
    const bool gdn = a_gearh.get() > 0.5;
    bool over = false;
    if (S.on_ground) { over = air_t > 30; air_t = 0; gear_up = false; }
    else {
      air_t += t;
      for (int i = 0; i < 2; i++) over |= air_t > 2 && en.running[i] && en.cl[i] < 3.5;
      over |= (gear_up && gdn) || air_t > 600;
      gear_up |= !gdn;
    }
    if (over && PW.rdc_top > 0) { PW.rdc_top = 0; dh8::log("dh8d: reduced takeoff power ended, MAX / 1020 = NTOP"); }
  }
  // overrides are cancelled by moving the condition levers out of the detent they apply to
  static double cl_prev = -1;
  const double clm = std::fmin(en.cl[0], en.cl[1]);
  if (cl_prev >= 0 && std::fabs(clm - cl_prev) > 0.3) { PW.mcl_ovr = PW.mcr_ovr = false; }
  if (cl_prev < 0 || std::fabs(clm - cl_prev) > 0.3) cl_prev = clm;
  if (!cl_max && !PW.af_test_up) PW.mtop = false;    // MTOP needs the condition levers at MAX/1020

  const double palt = a_palt.get();
  static double rias = -1;   // airspeed of the ratings, smoothed: gusts do not move the bug
  rias = rias < 0 ? S.ias : rias + (S.ias - rias) * clamp(dt() / 3.0, 0, 1);

  {   // a bounce after touchdown keeps the FLT IDLE gate open
    double &off_t = fi_off_t;
    off_t = S.on_ground ? 0 : off_t + dt();
    PW.fi_bounce = !S.on_ground && off_t < 1.5 && S.ra < 15;
  }
  bool mcp[2] = {false, false};
  for (int i = 0; i < 2; i++) {
    double pl = pl_get(i);
    // ---- jump watcher (not our own write): hardware axis, cockpit click, MSFS
    if (pl_prev[i] > -5 && std::fabs(pl - pl_prev[i]) > 0.08 && now() - pl_own_t[i] > 0.3 && now() - pl_jlog[i] > 0.5) {
      pl_jlog[i] = now();
      dh8::log("dh8d: PL%d jumped %.3f -> %.3f in one frame (not a module write; control lock %d, MSFS comb %d, on ground %d)",
                i + 1, pl_prev[i], pl, on(GUST_LOCK) ? 1 : 0, ER[i].comb ? 1 : 0, S.on_ground ? 1 : 0);
    }
    // ---- control lock: the levers cannot pass the taxi-range stop - every frame, so a hardware axis held above it is
    // pulled back at once and neither the own model nor the MSFS engine ever sees more (the XML clamp acts at 10 Hz only)
    if (on(GUST_LOCK) && pl > PL_GUST + 0.002) { pl_write(i, PL_GUST, "control lock stop"); pl = PL_GUST; }
    pl_prev[i] = pl;
    const double pl_raw = pl;
    pl = pl_shape(pl);   // DISC detent (pwr.h); from here on the lever the systems see
    // FADEC lost (L:DH8D_FAIL_FADEC_TOTALn): 1 = the engine shuts down (engines.cpp), 2 = it goes to FLT IDLE in the air, DISC on the ground
    const double f_tot = lvg(lv_ftot[i]);
    PW.fadec_fail[i] = f_tot > 0.5; PW.fadec_idle[i] = f_tot > 1.5;
    if (PW.fadec_idle[i]) pl = std::fmin(pl, S.on_ground ? PL_DISC : PL_FI);
    PW.pl[i] = pl;
    // airborne the blade cannot go below flight fine: the zone uses the gated lever position, the raw position still drives the gate write below
    // without its beta solenoid (PROP BETA SOL breaker) the propeller stays above the flight fine stop: no DISC, no reverse
    const bool no_beta = cb_off(i ? CB_BETA_SOL2 : CB_BETA_SOL1);
    if (no_beta && pl < PL_FI) PW.pl[i] = pl = PL_FI;
    int z = zone_of(S.on_ground ? pl : std::fmax(pl, PL_FI));
    // hysteresis at the edges of the DISC detent (axis noise): out beyond +-0.012, back within +-0.006
    if (S.on_ground && std::fabs(pl) < 0.05 && std::fabs(pl) > 0.0) {
      if (PW.zone[i] == Z_DISC && std::fabs(pl) < 0.012) z = Z_DISC;
      else if (PW.zone[i] != Z_DISC && z == Z_DISC && std::fabs(pl) > 0.006) z = pl > 0 ? Z_BETA : Z_REV;
    }
    PW.zone[i] = z;
    const double cl = en.cl[i];
    // ---- rating of the detent: condition lever + panel overrides + uptrim
    int r = R_NONE;
    // dashes at START&FEATHER and FUEL OFF
    if (cl > 3.5) r = PW.rdc_top > 0 ? R_RTOP : R_NTOP;
    else if (cl > 2.5) r = PW.mcr_ovr ? R_MCR : R_MCL;
    else if (cl > 1.5) r = PW.mcl_ovr ? R_MCL : R_MCR;
    // uptrim on a reduced-power takeoff: the reduction stays, applied to the MTOP power, and the ED keeps RDC TOP
    const bool up_rdc = PW.uptrim[i] && r == R_RTOP && !PW.mtop;
    if (cl > 3.5 && (PW.mtop || PW.uptrim[i]) && !up_rdc) r = R_MTOP;
    // the other engine shut down by its condition lever: the detent at MAX / 1020 gives MTOP without key and uptrim (single engine go-around)
    if (r != R_NONE && cl > 3.5 && !S.on_ground && en.cl[1 - i] < 1.5 && !en.running[1 - i]) r = R_MTOP;
    // autofeather ground test: NTOP, MTOP while the test uptrims
    if (PW.af_test == 1) r = PW.af_test_up ? R_MTOP : R_NTOP;
    PW.rating[i] = r;
    // bleed at NORM or MAX makes the MTOP rating MCP; at MIN it stays MTOP, a little less than without bleed
    const bool bl = S.ai.bleed[i];
    mcp[i] = r == R_MTOP && bl && ctl(BLEED_FLOW) > 0.5 && PW.af_test != 1;
    const double q_ntop = ntop_torque(S.oat, palt, bl, rias), q_mtop = mcp[i] ? mcp_torque(S.oat, palt, rias) : mtop_torque(S.oat, palt, bl, rias);
    double bug = r == R_MTOP ? q_mtop : r == R_NTOP ? q_ntop : r == R_RTOP ? (up_rdc ? q_mtop : q_ntop) - PW.rdc_top * q_ntop / TQ_NTOP :
                 r == R_MCL ? mcl_torque(S.oat, palt, cl > 2.5 ? 900 : 850, rias) : r == R_MCR ? mcr_torque(S.oat, palt, cl > 2.5 ? 900 : 850, rias) : 0;
    PW.trq_bug[i] = bug;
    // ---- torque schedule for the lever position
    double tgt;
    if (z == Z_DISC || z == Z_BETA) tgt = -1;                                        // ground beta: no torque governing
    else if (z == Z_REV) tgt = 6 + (TQ_MAXREV - 6) * clamp((PL_DISC - pl) / (PL_DISC - PL_MAXREV), 0, 1);   // 35 % at MAX REV
    else if (z == Z_FLIGHT) tgt = fi_torque() + (bug > 0 ? bug : TQ_MCR) * clamp((pl - PL_FI) / (PL_DET_LO - PL_FI), 0, 1);
    else if (z == Z_RATING) tgt = bug > 0 ? bug : TQ_MCR;
    else {                                                                            // over-travel: straight up to 125 % of the MTOP power
      const double b0 = bug > 0 ? bug : TQ_MCR, hold = S.on_ground ? 103 + 22 * clamp((rias - 20) / 40, 0, 1) : OVT_MAX;   // standing still the propeller takes no more
      const double top = std::fmax(b0, std::fmin(std::fmin(OVT_MAX, hold), 1.25 * mtop_torque(S.oat, palt, false, rias)));
      tgt = b0 + (top - b0) * clamp((pl - PL_DET_HI) / (1 - PL_DET_HI), 0, 1);
    }
    if (z == Z_FLIGHT) tgt = std::fmin(tgt, bug > 0 ? bug : TQ_MCR);
    if (z == Z_OVER) tgt = std::fmax(tgt, bug);
    // cautionary FADEC fault (L:DH8D_FAIL_FADEC1/2): no torque governing and no limiters, the engine follows the throttle law alone: ENG FADEC caution, equal
    // torque may need split levers. One channel without supply: caution, the other one governs.
    PW.ecu_fault[i] = lvg(lv_fail[i]) > 0.5 && en.running[i];
    const bool ch_out = cb_off(i ? CB_FADEC2_A : CB_FADEC1_A) || cb_off(i ? CB_FADEC2_B : CB_FADEC1_B);
    PW.c_fadec[i] = dc && (lvg(lv_fail[i]) > 0.5 || ch_out) && !PW.fadec_fail[i];
    PW.pwrplant_adv[i] = dc && (lvg(lv_fpp[i]) > 0.5 || PW.osg_test >= 3);   // also with OSG TEST cancelled / failed (pec.cpp)
    // the lever asks for power, the torque follows from the propeller speed: below the rated value on the overspeed governor, high (up to the MTOP torque)
    // with a propeller that feathers by itself
    if (tgt > 0 && z >= Z_FLIGHT) {
      const double npc = cl > 3 ? 900 + 120 * clamp(cl - 3, 0, 1) : 850 + 50 * clamp(cl - 2, 0, 1);   // speed the condition lever selects
      if (PW.unsched[i]) tgt = std::fmin(std::fmax(TQ_MTOP, tgt), tgt * npc / clamp(en.np[i], 300, npc));
      else if ((PW.pec_fault[i] || (PW.np_lat[i] && z != Z_OVER)) && en.np[i] > npc) tgt *= npc / std::fmin(en.np[i], 1080.0);
    }
    // while Np comes down from 1020 to 850 the power stays the same: the torque rises as the speed falls
    if (tgt > 0 && z >= Z_FLIGHT && cl < 2.5 && np_ramp[i] > 855 && np_ramp[i] < 1021 && np_ramp[i] == PW.np_tgt[i]) tgt *= 850 / np_ramp[i];
    // limiters: ITT pulls from 865 C, NH from 100.7 %; in the over-travel range both are raised (estimate)
    const double itt_pull = ITT_MAX - 15 + (z == Z_OVER ? 40 : 0), nh_pull = NH_LIM_PULL + (z == Z_OVER ? 2.0 : 0);
    PW.lim_itt[i] = en.itt[i] > itt_pull && tgt >= 0;
    PW.lim_nh[i] = en.nh[i] > nh_pull && tgt >= 0;
    if (PW.lim_itt[i]) tgt = std::fmin(tgt, en.trq[i] - 0.3 * (en.itt[i] - itt_pull));
    if (PW.lim_nh[i]) tgt = std::fmin(tgt, en.trq[i] - 4 * (en.nh[i] - nh_pull));
    if (en.np[i] > NPT_MAX && tgt >= 0) tgt = std::fmin(tgt, en.trq[i] - 0.5 * (en.np[i] - NPT_MAX));   // power turbine overspeed: less fuel
    // autofeathered engine: FADEC brings it to idle
    if (PW.af_trig[i]) tgt = TQ_FI;
    PW.trq_tgt[i] = tgt;
    // no mixture is ever written: MSFS 2024 freezes it at its load value
    PW.mix[i] = 1;
    // ---- FLT IDLE gate: in flight the lever cannot go below FLT IDLE, every frame, until the wheels touch; within 1.5 s of a touchdown and below 15 ft
    // (a bounce) it stays open
    const bool held = !S.on_ground && !PW.fi_bounce;
    PW.fi_gate[i] = held && pl_raw < PL_FI - 0.01;
    if (held && pl_raw < PL_FI - 0.0005) pl_write(i, PL_FI, "FLT IDLE gate in flight");
    const bool ntop = r == R_NTOP || r == R_RTOP;
    PW.itt_start[i] = PW.start_t[i] > 0 || (ER[i].comb && !en.running[i]);   // start limit mark (920 C)
    PW.itt_red[i] = ntop ? itt_ntop(S.oat) : ITT_MAX;
    PW.nh_red[i] = ntop ? nh_ntop(S.oat) : 100.0;
    PW.nl_red[i] = ntop ? nl_ntop(S.oat) : 100.0;
    // torque and Np turn yellow after 3 s above the normal range, oil pressure and temperature after 1 s; red comes at once
    static double y_t[2][4];
    auto yel = [&](int k, bool in, double dly) { y_t[i][k] = in ? y_t[i][k] + t : 0; return y_t[i][k] > dly ? 1 : 0; };
    { const int yt = yel(0, en.trq[i] > TQ_MTOP + 0.5, 3), yp = yel(1, en.np[i] > NP_MAX + 3, 3);
      PW.trq_state[i] = en.trq[i] > TQ_RED ? 2 : yt; PW.np_state[i] = en.np[i] > NP_OVSPD ? 2 : yp; }
    PW.itt_state[i] = en.itt[i] > (PW.itt_start[i] ? ITT_START : PW.itt_red[i]) ? 2 : 0;
    PW.nh_state[i] = en.nh[i] > PW.nh_red[i] + 0.05 ? 2 : 0;
    // oil pressure: 61..72 psi normal, 44..61 yellow (above FLT IDLE below 55 % torque 5 s at most), below 44 red, above 72 yellow, above 100 red
    // (165 while the oil is below 0 C)
    {
      static double lowp_t[2];
      const double p = std::floor(en.oil_p[i] + 0.5), ot = en.oil_t[i];             // judged as it is shown: 61 is normal, 60 is not
      int st = 0;
      if (en.running[i]) {
        if (p < 44) st = 2;
        else if (p < 61) {
          const bool above = z >= Z_FLIGHT && pl > PL_FI + 0.01;
          lowp_t[i] = above ? lowp_t[i] + t : 0;
          st = above && (en.trq[i] >= 55 || lowp_t[i] > 5) ? 2 : 1;
        }
        else if (p > (S.oat < 0 ? 165 : 100)) st = 2;
        else if (p > 72) st = 1;
        if (p >= 61) lowp_t[i] = 0;
      }
      { const int y = yel(2, st == 1, 1); PW.oilp_state[i] = st == 1 ? y : st; }
      // oil temperature: red above 107 C (125 C on the ground with the lever between DISC and FLT IDLE, 107..125 then yellow) and below -40 C;
      // yellow below the green arc: 0 C, with the propeller heat selected 55 C, 65 C from 3 min after take-off
      double &to_t = oil_to_t;
      if (i == 0) to_t = S.on_ground ? 0 : to_t + t;
      static int lv_grn = -2; if (lv_grn == -2) lv_grn = lv("DH8D_OIL_T_GRN_LO");
      const bool gnd_idle = S.on_ground && z <= Z_FLIGHT && z >= Z_DISC && pl < PL_FI + 0.01;
      PW.oilt_max[i] = gnd_idle ? 125 : 107;
      PW.oilt_grn[i] = lvg(lv_grn) < 30 ? 0 : to_t > 180 ? 65 : 55;
      const bool on_ = en.running[i] || PW.start_t[i] > 0;
      const int so = ot > PW.oilt_max[i] || (on_ && ot < -40) ? 2 : on_ && (ot > 107 || ot < PW.oilt_grn[i]) ? 1 : 0;
      const int y = yel(3, so == 1, 1);
      PW.oilt_state[i] = so == 1 ? y : so;
    }
    // takeoff power time: NTOP / RTOP / MTOP with the lever at or above the detent; the 5 min limit counts for MTOP only (not for NTOP, not for the maximum continuous rating)
    if ((ntop || r == R_MTOP) && z >= Z_RATING && en.running[i]) PW.to_time[i] += t;
    else if (z < Z_RATING) PW.to_time[i] = 0;
    PW.mtop_time[i] = r == R_MTOP && !mcp[i] && z >= Z_RATING && en.running[i] ? PW.mtop_time[i] + t : 0;
    PW.trq_exc[i] = PW.trq_state[i] == 2 || (r == R_MTOP && PW.mtop_time[i] > 300 && en.trq[i] > TQ_NTOP + 1);
    PW.itt_exc[i] = PW.itt_state[i] == 2;
    PW.nh_exc[i] = PW.nh_state[i] == 2;
    PW.np_exc[i] = PW.np_state[i] == 2;
    PW.c_eng_hot[i] = dc && en.running[i] && en.itt[i] > ITT_MAX;
    // ---- exceedance record for the crew / maintenance: above the continuous value for more than 20 s or above the transient value at all, oil pressure or
    // temperature red for 5 s, take-off rating past 5 min, start records of engines.cpp. Latched until L:DH8D_EXC_RESET = 1; peaks and times are kept.
    {
      ExcRec &x = EXR[i];
      const bool lit = en.running[i] || PW.start_t[i] > 0;
      const bool st = PW.itt_start[i];
      const double v[4] = {en.trq[i], en.itt[i], en.nh[i], en.np[i]};
      const double cont[4] = {TQ_RED, st ? ITT_START : ITT_MAX, 100.0, NP_OVSPD}, trans[4] = {135.0, ITT_START, NH_TRANS, NPT_MAX};
      for (int k = 0; k < 4; k++) {
        const bool on_ = (k == 1 ? lit : en.running[i]) && v[k] > cont[k] + 0.05;
        x.run[k] = on_ ? x.run[k] + t : 0;
        if (on_) { x.tm[k] += t; x.pk[k] = std::fmax(x.pk[k], v[k]); }
        if (on_ && (v[k] > trans[k] || x.run[k] > 20) && !x.f[k]) {
          x.f[k] = true;
          dh8::log("dh8d: engine %d %s EXCEEDANCE recorded (%.1f, limit %.1f / transient %.1f for 20 s)", i + 1, kExc[k], v[k], cont[k], trans[k]);
        }
      }
      x.oil_t[0] = PW.oilp_state[i] == 2 ? x.oil_t[0] + t : 0;
      x.oil_t[1] = PW.oilt_state[i] == 2 && en.running[i] ? x.oil_t[1] + t : 0;
      if (x.oil_t[0] > 5 && !x.f[4]) { x.f[4] = true; dh8::log("dh8d: engine %d OIL PRESSURE exceedance recorded (%.0f psi)", i + 1, en.oil_p[i]); }
      if (x.oil_t[1] > 5 && !x.f[5]) { x.f[5] = true; dh8::log("dh8d: engine %d OIL TEMPERATURE exceedance recorded (%.0f C)", i + 1, en.oil_t[i]); }
      if (PW.mtop_time[i] > 300 && !x.f[6]) { x.f[6] = true; dh8::log("dh8d: engine %d MTOP rating beyond 5 min", i + 1); }
      static bool pv[2][3];   // engines.cpp records (session flags): taken on their rising edge, so a reset sticks
      const bool rec[3] = {PW.starter_exc[i], PW.hot_start[i], PW.shutdown_early[i]};
      for (int k = 0; k < 3; k++) { if (rec[k] && !pv[i][k]) x.f[7 + k] = true; pv[i][k] = rec[k]; }
    }
    // ---- publish to S.en for the ED
    en.rating[i] = r; en.trq_bug[i] = bug; en.uptrim[i] = PW.uptrim[i];
  }
  en.mtop = PW.mtop || PW.af_test_up;
  lamp(PL_RATING, dc && (PW.zone[0] == Z_RATING || PW.zone[1] == Z_RATING) ? 1 : 0);
  lamp(MTOP, dc && PW.mtop ? 1 : 0);
  lamp(MCL, dc && PW.mcl_ovr ? 1 : 0);
  lamp(MCR, dc && PW.mcr_ovr ? 1 : 0);
  lamp(RDC_TOP_DEC, dc && PW.rdc_top > 0 ? 1 : 0);
  lamp(RDC_TOP_RESET, dc && PW.rdc_inop ? 1 : 0);
  lvs(lv_pub[0], PW.rating[0]); lvs(lv_pub[1], PW.rating[1]);
  lvs(lv_pub[2], PW.trq_bug[0]); lvs(lv_pub[3], PW.trq_bug[1]);
  lvs(lv_pub[4], PW.uptrim[0] || PW.af_test_up); lvs(lv_pub[5], PW.uptrim[1] || PW.af_test_up);
  lvs(lv_pub[6], PW.rdc_top); lvs(lv_pub[7], PW.fi_gate[0] || PW.fi_gate[1]);
  for (int i = 0; i < 2; i++) {
    lvs(lv_caut[i], PW.c_fadec[i]); lvs(lv_caut[2 + i], PW.c_eng_hot[i]); lvs(lv_caut[4 + i], PW.lim_itt[i] || PW.lim_nh[i]);
    lvs(lv_lim[0 + i], PW.itt_red[i]); lvs(lv_lim[2 + i], PW.nh_red[i]); lvs(lv_lim[4 + i], PW.nl_red[i]);
    lvs(lv_lim[6 + i], PW.trq_state[i]); lvs(lv_lim[8 + i], PW.itt_state[i]); lvs(lv_lim[10 + i], PW.nh_state[i]);
    lvs(lv_lim[12 + i], PW.np_state[i]); lvs(lv_lim[14 + i], PW.oilp_state[i]); lvs(lv_lim[16 + i], PW.oilt_state[i]);
    lvs(lv_lim[18 + i], PW.to_time[i]); lvs(lv_lim[21 + i], dc && PW.fadec_fail[i]);
  }
  lvs(lv_lim[20], PW.rdc_inop);
  lvs(lv_lim[23], (PW.pwrplant_adv[0] ? 1 : 0) | (PW.pwrplant_adv[1] ? 2 : 0));
  lvs(lv_lim[24], PW.mtop || PW.af_test_up);
  // beta warning horn: FLT IDLE gate release triggers lifted in flight, not for a hardware lever resting at its idle stop
  // (the gate holds it at FLT IDLE): it would sound through every idle descent. One loop for SND.
  lvs(lv_beta_horn, dc && !S.on_ground && S.ra > 15 && (lvg(lv_trig[0]) > 0.5 || lvg(lv_trig[1]) > 0.5) ? 1 : 0);
  // exceedance record out (+ maintenance reset)
  {
    // the reset stays set for one whole frame (apu.cpp clears its own records after this module), then it is taken back
    static bool rst_seen = false;
    if (lvg(lv_exc_rst) > 0.5) {
      if (!rst_seen) { for (int i = 0; i < 2; i++) EXR[i] = ExcRec{}; gw_exc = false; gw_kt = 0; dh8::log("dh8d: engine exceedance record reset (maintenance)"); rst_seen = true; }
      else { lvs(lv_exc_rst, 0); rst_seen = false; }
    } else rst_seen = false;
    double any = 0;
    for (int i = 0; i < 2; i++) {
      const ExcRec &x = EXR[i];
      for (int k = 0; k < 10; k++) { lvs(lv_exc[i][k], x.f[k] ? 1 : 0); if (x.f[k]) any += (double)(1u << (k + 16 * i)); }
      for (int k = 0; k < 4; k++) { lvs(lv_exc[i][10 + k], x.pk[k]); lvs(lv_exc[i][14 + k], x.tm[k]); }
    }
    lvs(lv_exc_any, any);
    // wind more than 8 kt and more than 30 deg off the nose, an engine running on the ground. Static running: up to
    // 20 kt the levers to ~60 deg (0.56, midway FLT IDLE - detent), 21-35 kt FLT IDLE, 36-50 kt DISC; taxiing: FLT IDLE
    // above 8 kt (momentarily more for acceleration: 10 s allowed, estimate). Above 50 kt: recorded for maintenance.
    const double wk = a_wspd.get(), rel = std::fabs(std::remainder(a_wdir.get() - a_hdgt.get(), 360.0));
    const bool run_gnd = S.on_ground && (en.running[0] || en.running[1]), off_nose = rel > 30 && wk > 8;
    const double plmax = std::fmax(PW.pl[0], PW.pl[1]);
    bool over = false;
    if (run_gnd && off_nose) {
      if (a_gs.get() < 1) over = wk <= 20 ? plmax > 0.58 : wk <= 35 ? plmax > PL_FI + 0.02 : plmax > PL_DISC + 0.02;
      else over = plmax > PL_FI + 0.02;
      if (wk > 50 && wk > gw_kt) { if (gw_kt <= 0) dh8::log("dh8d: ground operation in %.0f kt wind (more than 30 deg off the nose): recorded for maintenance", wk); gw_kt = wk; }
    }
    gw_t = over ? gw_t + t : 0;
    if (gw_t > (a_gs.get() < 1 ? 2.0 : 10.0) && !gw_exc) {
      gw_exc = true;
      dh8::log("dh8d: ground running above the wind table: %.0f kt %.0f deg off the nose, lever %.2f, %s", wk, rel, plmax, a_gs.get() < 1 ? "static" : "taxiing");
    }
    lvs(lv_gw, gw_exc ? 1 : 0); lvs(lv_gw_kt, gw_kt);
  }
  for (int i = 0; i < 2; i++) lvs(lv_mcp[i], mcp[i] ? 1 : 0);
}

// ---- state slots (keep.h)
DH8D_KEEP(fadec) {
  KEEP(PW.rating, PW.zone, PW.pl, PW.trq_bug, PW.trq_tgt, PW.rdc_top, PW.mix, PW.uptrim, PW.mtop, PW.mcl_ovr, PW.mcr_ovr, PW.rdc_inop, PW.fi_gate, PW.fi_bounce, PW.mtop_time, PW.to_time);
  KEEP(PW.ecu_fault, PW.fadec_fail, PW.fadec_idle, PW.starter_exc, PW.shutdown_early);
  KEEP(S.en.rating, S.en.trq_bug, S.en.np_bug, S.en.uptrim, S.en.af_select, S.en.af_arm, S.en.mtop, S.en.rdc_np_ldg);
  KEEP(rdc_air_t, rdc_gear_up, fi_off_t, oil_to_t);
}
// ---- end of state slots

}  // namespace dh8d

DH8D_SYSTEM(fadec, ::dh8d::O_ENG + 1, ::dh8d::init, ::dh8d::update)
