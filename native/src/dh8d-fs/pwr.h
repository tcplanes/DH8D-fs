#pragma once
#include <cmath>
#include "dh8d.h"

namespace dh8d {

// ---- power lever detents (MSFS throttle, -0.20 .. 1.00; engines.cfg min_throttle_limit / min_flight_beta_throttle_pos)
constexpr double PL_MAXREV = -0.20, PL_DISC = 0.0, PL_FI = 0.20, PL_DET_LO = 0.84, PL_DET_HI = 0.92;
// control lock (gust lock) stop - the levers stay in the taxi range (stop angle: estimate, the
// cockpit XML clamp uses the same 0.275)
constexpr double PL_GUST = 0.275;
// fadec.cpp: every power-lever (MSFS throttle) write of our own goes through here (logged, and the jump watcher knows it)
void pl_write(int i, double pl, const char *why);
// the power lever position: MSFS 2024 = the MSFS throttle; MSFS 2020 = L:DH8D_PL_LEVERn (pl_set = its write without the
// pl_write stamp / log - the hardware path, dh8d-fs/thrcal.cpp)
double pl_get(int i);
void pl_set(int i, double pl);
constexpr double PL_DISC_W = 0.04;
inline double pl_shape(double raw) {
  if (raw >= PL_FI) return raw;
  if (raw > PL_DISC_W) return (raw - PL_DISC_W) * PL_FI / (PL_FI - PL_DISC_W);
  if (raw >= -PL_DISC_W) return 0.0;
  return (raw + PL_DISC_W) * PL_MAXREV / (PL_MAXREV + PL_DISC_W);
}

// ---- rating torques shared by the FADEC (fadec.cpp) and the performance page (efb_perf.cpp), % of 5071 shp at 1020 rpm.
// Each rating = the lower of its mechanical limit and what the gas generator gives: exp(quadratic in pressure altitude (1000 ft) and OAT (10 C)),
// with the airspeed (ram) effect and the bleed. NTOP stays flat to about ISA + 22, MTOP to about ISA + 20 at sea level.
constexpr double TQ_NTOP_ISA = 90.3, TQ_MTOP_ISA = 100.0, TQ_UPTRIM_NOM = 10.0;
constexpr double SHP_RATED = 5071, SHP_MCL = 4058, SHP_MCR = 3947;
inline double isa_at(double palt_ft) { return 15 - 1.98 * palt_ft / 1000; }
inline double shp_torque(double shp, double np) { return shp / SHP_RATED * 1020 / np * 100; }   // % at the selected propeller speed
inline double rate_h(double palt_ft) { return (palt_ft < -1000 ? -1000 : palt_ft > 30000 ? 30000 : palt_ft) / 1000; }
inline double rate_t(double oat) { return (oat < -60 ? -60 : oat > 55 ? 55 : oat) / 10; }
inline double rate_fit(const double (&c)[6], double oat, double palt_ft) {
  const double h = rate_h(palt_ft), t = rate_t(oat);
  return std::exp(c[0] + c[1] * h + c[2] * h * h + c[3] * t + c[4] * t * t + c[5] * h * t);
}
// ram pressure / static pressure at an indicated airspeed
inline double rate_ram(double ias, double palt_ft) {
  const double v = (ias < 0 ? 0 : ias > 300 ? 300 : ias) / 661.47, d = std::pow(1 - 6.8756e-3 * rate_h(palt_ft), 5.2559);
  return (std::pow(1 + 0.2 * v * v, 3.5) - 1) / d;
}
inline double rate_cap(double v, double cap) { return v < cap ? v : cap; }
// take-off power of the gas generator, bleed off, without the mechanical limit: NTOP; + about 11 % = MTOP
inline double to_core(double oat, double palt_ft, double ias) {
  static constexpr double C[6] = {4.85389, -0.04246, 0.00021, -0.05029, -0.00905, -0.00078};
  const double v = ias < 0 ? 0 : ias > 200 ? 200 : ias;
  return rate_fit(C, oat, palt_ft) * (1 + 1.25e-6 * (v * v - 14400));
}
inline double to_limit(double oat, double palt_ft, double ias = 0) {
  return to_core(oat, palt_ft, ias) * (1.11254 - 0.00050 * rate_h(palt_ft) - 0.00353 * rate_t(oat));
}
inline double ntop_torque(double oat, double palt_ft, bool bleed_on, double ias = 0) {
  const double b = bleed_on ? 0.99119 - 0.00197 * rate_h(palt_ft) - 0.00627 * rate_t(oat) : 1.0;
  return rate_cap(to_core(oat, palt_ft, ias) * b, TQ_NTOP_ISA);
}
inline double mtop_torque(double oat, double palt_ft, bool bleed_on = false, double ias = 120) {
  double m = to_limit(oat, palt_ft, ias);
  if (bleed_on) {
    m *= 0.96157 - 0.00240 * rate_h(palt_ft) - 0.00687 * rate_t(oat);
    m = rate_cap(m, std::exp(4.71437 - 0.01683 * rate_h(palt_ft) - 0.03689 * rate_t(oat)));
  }
  return rate_cap(m, TQ_MTOP_ISA);
}
// maximum continuous power, bleed on, 1020 rpm
inline double mcp_torque(double oat, double palt_ft, double ias = 150) {
  static constexpr double C[6] = {4.86540, -0.03375, -0.00038, -0.05742, -0.00638, -0.00181};
  const double v = ias < 100 ? 100 : ias > 260 ? 260 : ias;
  return rate_cap(rate_fit(C, oat, palt_ft) * (1 + 0.00116 * (v - 150)), TQ_MTOP_ISA);
}
// climb and cruise ratings, bleed on: torque at the selected propeller speed (900 or 850 rpm)
inline double mcl_torque(double oat, double palt_ft, double np = 900, double ias = 185) {
  static constexpr double C9[6] = {4.80457, -0.02934, -0.00061, -0.06405, -0.01040, -0.00301}, C8[6] = {4.86101, -0.03387, -0.00046, -0.06827, -0.00930, -0.00240};
  const double r = rate_ram(ias, palt_ft), k = np < 850 ? 1 : np > 900 ? 0 : (900 - np) / 50;
  const double q9 = rate_fit(C9, oat, palt_ft) * std::exp(0.50450 * r), q8 = rate_fit(C8, oat, palt_ft) * std::exp(0.73634 * r);
  return rate_cap(k * q8 + (1 - k) * q9, shp_torque(SHP_MCL, np));
}
inline double mcr_torque(double oat, double palt_ft, double np = 850, double ias = 250) {
  static constexpr double C[6] = {4.78561, -0.02938, -0.00060, -0.05242, -0.01326, -0.00422};
  return rate_cap(rate_fit(C, oat, palt_ft) * std::exp(0.58823 * rate_ram(ias, palt_ft)) * 850 / np, shp_torque(SHP_MCR, np));
}

enum Rating : int { R_NONE = 0, R_MCR, R_MCL, R_NTOP, R_RTOP, R_MTOP };
enum PlZone : int { Z_REV = 0, Z_DISC, Z_BETA, Z_FLIGHT, Z_RATING, Z_OVER };

struct Pwr {
  // FADEC
  int rating[2];            // Rating of the rating detent for this engine (what the ED shows)
  int zone[2];              // PlZone of the power lever
  double pl[2];             // power lever -0.2..1, with the DISC detent (pl_shape)
  double trq_bug[2];        // rating torque at the detent, % (ED bug)
  double trq_tgt[2];        // torque the FADEC is governing to right now, %
  double rdc_top;           // reduced takeoff: torque reduction from NTOP, % (0, 2, 4 .. 10)
  double mix[2];            // governor channel output (MSFS mixture 0.5..1.0, 1 = no trim)
  bool uptrim[2], mtop, mcl_ovr, mcr_ovr;
  bool ecu_fault[2], hot_start[2], fi_gate[2];
  bool fi_bounce = false;
  bool flameout[2], relight[2], start_lockout[2];   // flameout in flight / auto-relight active / starter cool-down
  double start_t[2];                                // start elapsed time (s), 0 when no start
  bool lim_itt[2], lim_nh[2];                       // FADEC limiter holding torque below the schedule
  // cautions for the CWP (SYS) / ED: ENG FADEC (ECU fail or off), PEC, ENG HOT (ITT), FADEC limiting
  bool c_fadec[2], c_pec[2], c_eng_hot[2];
  bool trq_exc[2], itt_exc[2], nh_exc[2], np_exc[2];
  // PEC / propeller
  double np_tgt[2];         // governed Np, rpm (0 = feather)
  bool pec_fault[2], rdc_np_ldg, rdc_np_armed, rdc_np_msg;   // _msg: REDUCED NP LANDING is shown on the ED
  bool af_select, af_arm, af_trig[2], alt_fthr[2], feather_cmd[2];
  bool msfs_fthr[2];       // engines.cpp holds the MSFS propeller feathered for its one combustion write
  // limits / procedures layer (fadec.cpp, pec.cpp, engines.cpp)
  int af_test;              // autofeather ground test: 0 none, 1 in progress, 2 pass, 3 abort, 4 fail
  bool af_test_up;          // test phase that shows UPTRIM + MTOP and +10 % bugs
  bool rdc_inop;            // RDC TOP DEC held > 10 s: reduced-power function inoperative until RESET
  bool fadec_fail[2];       // ENG FADEC FAIL warning (both channels lost: engine shut down)
  bool fadec_idle[2];       // ... the kind that leaves the engine running at FLT IDLE / DISC
  bool pwrplant_adv[2];     // POWERPLANT ED advisory (maintenance fault, engine keeps running)
  bool prop_ovspd[2];       // propeller on the overspeed governor (PEC / PCU fault), Np ~1070
  double itt_red[2], nh_red[2], nl_red[2];   // red radials for the current rating (ED)
  bool itt_start[2];         // start limit mark (920 C) shown: during a start
  double oilt_max[2], oilt_grn[2];   // oil temperature: red radial, lower end of the green arc
  int trq_state[2], itt_state[2], nh_state[2], np_state[2], oilp_state[2], oilt_state[2];  // 0 normal, 1 caution, 2 limit exceeded
  double mtop_time[2];      // time at MTOP with the lever at / above the detent, s (5 min limit; NTOP has none)
  double to_time[2];        // time at a takeoff rating with the lever at / above the detent, s
  bool starter_exc[2];      // starter cranking limit (70 s on / 2 min, 2 min, 30 min off) not respected
  double starter_rest[2];   // rest time still required before the next crank, s
  bool shutdown_early[2];   // FUEL OFF with less than 30 s at START&FEATHER after running (ground)
  bool relight_env[2];      // on the ground or inside the airstart envelope (eng_law.h)
  int start_abort[2];       // FADEC automatic start cancel (ground only): 0 none, 1 no light-off in 16 s, 2 ITT over the start limit, 3 NH below 50 % at 70 s
  bool fadec_sd[2];         // FADEC in SHUTDOWN after a fuel cut on the ground: no fuel again until NH is below 5 %
  bool ign_fadec[2];        // igniters as the FADEC schedules them (NH 8..50 % in a start, relight)
  int osg_test;             // overspeed governor ground test: 0 none, 1 in progress, 2 pass, 3 cancelled, 4 fail
  bool np_lat[2];            // emergency power has latched 1020 rpm (until the condition lever goes to another setting)
  bool unsched[2];
  bool aupc[2];             // underspeed protection latched: propeller on the overspeed governor (PEC caution)
  double af_low_t[2];       // time the torque has been below the autofeather threshold, s (feather at 3 s)
};
extern Pwr PW;

// ---- aural voice channel (one voice at a time, priority ordered; SND plays clip L:DH8D_AUR_VOICE on L:DH8D_AUR_VOICE_SEQ change)
enum Aural : int {
  AU_NONE = 0,
  // EGPWS (highest first)
  AU_PULL_UP = 1, AU_TERRAIN_PULL_UP, AU_TERRAIN_TERRAIN, AU_CAUTION_TERRAIN, AU_MINIMUMS, AU_TOO_LOW_TERRAIN,
  AU_CO_2500, AU_CO_1000, AU_CO_500, AU_CO_APPR_MIN, AU_CO_100, AU_CO_50, AU_CO_40, AU_CO_30, AU_CO_20, AU_CO_10,
  AU_TOO_LOW_GEAR, AU_TOO_LOW_FLAPS, AU_SINK_RATE, AU_DONT_SINK, AU_GLIDESLOPE, AU_GLIDESLOPE_SOFT, AU_BANK_ANGLE,
  // TCAS
  AU_CLIMB, AU_CLIMB_CROSSING, AU_DESCEND, AU_DESCEND_CROSSING, AU_INCREASE_CLIMB, AU_INCREASE_DESCENT, AU_CLIMB_NOW,
  AU_DESCEND_NOW, AU_ADJUST_VS, AU_MONITOR_VS, AU_MAINTAIN_VS, AU_MAINTAIN_VS_CROSSING, AU_CLEAR_OF_CONFLICT,
  AU_TRAFFIC, AU_TCAS_TEST_OK, AU_TCAS_TEST_FAIL,
  // tests
  AU_GPWS_TEST,
  AU_CAUTION_OBSTACLE, AU_OBSTACLE_PULL_UP,
  AU_PULL_UP_T,
  AU_CO_400, AU_CO_300, AU_CO_200, AU_CO_ONE_HUNDRED,
  AU_COUNT
};
void aural(int id, double hold = 0.3);

struct Warn2 {
  // EGPWS
  bool gpws_pwr, gpws_warn, gpws_caut, below_gs, below_gs_cancel, terr_inhibit, flap_ovrd, gpws_test;
  bool terr_tst_lbl, terr_tst_pat, terr_tst_fail, gpws_aud;
  int mode;                  // active mode 1..6 (0 none) for maintenance / displays
  int ldg_flap;              // GPWS landing flap selection (10 / 15 / 35)
  bool terr_caution, terr_warning;   // terrain awareness hooks (MFD TERRAIN overlay colours, PFD PULL UP)
  int voice;                 // Aural now playing
  // TCAS
  int tcas_mode;             // 0 STBY / off, 1 TA only, 2 TA/RA
  bool tcas_ta, tcas_ra, tcas_test, tcas_fail, tcas_range10;
  int ra_sense;              // +1 climb, -1 descend, 0 preventive
  double ra_vs_lo, ra_vs_hi; // green band on the VSI (fpm); red outside it during an RA
  // stall / speed / configuration
  bool shaker, pusher, stall_warn, ovspd, to_cfg, ldg_cfg;
  double aoa, aoa_shaker;    // deg
  // stall.cpp: SPM channels, pusher availability, stall-test radio altimeter signal
  bool spm_fail[2];
  bool shaker_ch[2];         // shaker 1 (pilot's column, SPM 1) / shaker 2 (copilot's, SPM 2) commanded
  bool pusher_avail;         // pusher armed: both SPMs, both vanes, no fault, no SHUT OFF
  bool pusher_fail;
  double ra_test;            // STALL WARN TEST radio altimeter signal (ft), -1 = no test (PFD RA readout)
  double terr_rwy_ft;        // elevation of the nearest runway, ft (-1e9 = none known)
  double terr_x;             // distance ahead of the look-ahead conflict, NM (0 = none)
};
extern Warn2 W2;

// TCAS intruders for the MFD (DISP draws these; relative to own aircraft)
struct Intruder { double brg, rng_nm, dz_ft, vs_fpm; int type; };   // type 0 other, 1 proximate, 2 TA, 3 RA
struct TcasList { int n; Intruder t[20]; };
extern TcasList TCL;

}  // namespace dh8d

#include "cb.h"
