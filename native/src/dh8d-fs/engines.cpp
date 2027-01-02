// Powerplant: start / ignition / fuel (condition lever FUEL OFF / START & FEATHER), the engine the crew sees and the MSFS engine as thrust actuator. Owner of
// S.en except the APU / fire fields (apu.cpp, fire.cpp); S.fu.ff_total / used_kg here, the rest of S.fu in fuel.cpp. Power / rating logic is in fadec.cpp,
// propeller governing / feathering / autofeather in pec.cpp (both after this one, same O_ENG slot).
// NH, Np and torque come from the MSFS turboprop (shown values corrected below); ITT, NL, fuel flow, oil pressure and temperature are models of our own. The
// exterior propellers animate from L:DH8D_PROP_ANG / RPM / BETA.
#include <cstdio>
#include "cb.h"
#include "keep.h"
#include "sys.h"
#include "walk.h"
#include "dh8d.h"
#include "pwr.h"
#include "eng_model.h"
#include "eng_law.h"
namespace dh8d { namespace efb { bool state_busy(); } }   // efb_states.cpp
namespace dh8d { void lamp2(Ctl c, double v); }   // sys.h: lower legend of a two-legend switchlight

namespace dh8d {
// remembered between frames and stored with a state (end of the file)
static bool ss_hidden = false;

EngRaw ER[2];

struct EngAV {
  AV n1, np, trq, itt, ff, oilt, oilp, comb, starter, feath, thr, fire;
};
static EngAV EA[2] = {
  {{"TURB ENG N1", "percent", 1}, {"PROP RPM", "rpm", 1}, {"TURB ENG MAX TORQUE PERCENT", "percent", 1}, {"TURB ENG ITT", "celsius", 1},
   {"ENG FUEL FLOW PPH", "pounds per hour", 1}, {"ENG OIL TEMPERATURE", "celsius", 1}, {"ENG OIL PRESSURE", "psi", 1},
   {"GENERAL ENG COMBUSTION", "bool", 1}, {"GENERAL ENG STARTER", "bool", 1}, {"PROP FEATHERED", "bool", 1},
   {"GENERAL ENG THROTTLE LEVER POSITION", "percent", 1}, {"ENG ON FIRE", "bool", 1}},
  {{"TURB ENG N1", "percent", 2}, {"PROP RPM", "rpm", 2}, {"TURB ENG MAX TORQUE PERCENT", "percent", 2}, {"TURB ENG ITT", "celsius", 2},
   {"ENG FUEL FLOW PPH", "pounds per hour", 2}, {"ENG OIL TEMPERATURE", "celsius", 2}, {"ENG OIL PRESSURE", "psi", 2},
   {"GENERAL ENG COMBUSTION", "bool", 2}, {"GENERAL ENG STARTER", "bool", 2}, {"PROP FEATHERED", "bool", 2},
   {"GENERAL ENG THROTTLE LEVER POSITION", "percent", 2}, {"ENG ON FIRE", "bool", 2}},
};
// TURB ENG MAX TORQUE PERCENT (and FREE TURBINE TORQUE) move at
// 10 %/s at most, whatever the engine does - gauge and FADEC loop would read a torque up to 25 % late. ENG TORQUE follows the engine's torque
// table within 0.1 s and equals the slow value once settled (23652 ft-lb = 90.62 %, slow value 90.61 %).
static AV a_etq[2] = {{"ENG TORQUE", "foot pounds", 1}, {"ENG TORQUE", "foot pounds", 2}};
static const double TRQ_FTLB = 261.0;   // 1 % of engines.cfg maximum_torque
static bool trq_fast[2] = {false, false};   // reading in use (the FADEC filter times depend on it)
static double trq_read(int i, double slow, double t) {
  struct St { double prev = 0, still = 0, off = 0; bool bad = false, log = false, seen = false; };
  static St st[2];
  St &s = st[i];
  const double f = a_etq[i].get() / TRQ_FTLB;
  // a simulator that gives no ENG TORQUE, or one that settles beside the slow value, keeps the slow one (logged once)
  s.still = std::fabs(slow - s.prev) < 0.3 * std::fmax(t, 0.001) ? s.still + t : 0; s.prev = slow;
  if (s.still > 2.0) s.off = std::fabs(f - slow) > 4.0 ? s.off + t : 0;
  if (s.off > 3.0) s.bad = true; else if (s.still > 5.0 && std::fabs(f - slow) < 1.0) s.bad = false;
  if (s.bad && !s.log) { s.log = true; dh8::log("dh8d: engine %d ENG TORQUE settles at %.1f %%, MAX TORQUE PERCENT at %.1f %%: the slow reading is used", i + 1, f, slow); }
  if (f > 1) s.seen = true;
  trq_fast[i] = !s.bad && s.seen;
  return std::fmax(S.on_ground ? 0.0 : -16.0, trq_fast[i] ? f : slow);   // below zero in flight = the idling propeller brakes
}
// ---- gauge and shaft torque (eng_law.h): what the FADEC and the crew read contains the blade losses the simulator leaves out
static AV a_dens = {"AMBIENT DENSITY", "slug per cubic feet", 0}, a_tasv = {"AIRSPEED TRUE", "knots", 0};
static PropPt PPT[2];
static void prop_point(int i, double np, double t) {
  PropPt &p = PPT[i]; const int o = 1 - i; const double d = a_dens.get();
  p.np = std::fmax(np, 100.0); p.rho = d > 1e-5 ? d : 0.002377; p.v = std::fmax(0.0, a_tasv.get()) * 1.68781; p.ias = S.ias; p.gnd = S.on_ground;
  p.one = lag(p.one, !S.on_ground && EA[o].np.get() < 300 && EA[o].comb.get() < 0.5 ? 1.0 : 0.0, 4.0, t);   // PROP FEATHERED stays 0 for a propeller that stands
}
static double trq_gauge(int i, double shaft) { return prop_gauge(PPT[i], shaft); }
static double trq_shaft(int i, double gauge) { return prop_shaft(PPT[i], gauge); }
static AV a_efail[2] = {{"GENERAL ENG FAILED", "bool", 1}, {"GENERAL ENG FAILED", "bool", 2}};

struct EngCtl { double k_cond = -1, k_ign = -1, k_start = -1; double start_t = 0, sel_drop_t = -1, sel_t = 0, itt_bias = 0, cool_t = 0, sf_t = 0, st_rel_t = 0; int cranks = 0; int ign_n = 0, ign_ch = 0; double ign_t = 0; bool start_req = false, hot_abort = false, was_running = false;
                double fuel_t = 0; int abort = 0; bool sd_lock = false, os_cut = false, fuel_was_on = false;   // FADEC start supervision
                bool stuck = false, no_pwr_log = false; double stuck_t = 0, crank_t = 0; };   // stuck: starter stays engaged
static EngCtl EC[2];
static int lv_nocut[2] = {-1, -1};
static int lv_dead[2] = {-1, -1}, lv_cmdn1[2] = {-1, -1}, lv_native = -1;   // DH8D_ENG_MSFS_NATIVE (sim A/B test only)
static int lv_spike[2] = {-1, -1};   // DH8D_ENG_MSFS_DEADn / DH8D_ENG_MSFS_CMDN1_n
static int lv_ff_used = -1, lv_eng_x[10], lv_abort[2] = {-1, -1}, lv_sd[2] = {-1, -1}, lv_ignf[2] = {-1, -1}, lv_ign_n[2] = {-1, -1};
static int lv_fp_fail[2] = {-1, -1}, lv_fp_sw[2] = {-1, -1}, lv_fp_p[2] = {-1, -1};   // MSFS fuel pump (pump_to_msfs)
static int lv_sel_eng = -1;   // L:DH8D_START_SEL = engine selected by START SELECT (0 none / 1 / 2)
// failure hooks (tablet, tests) and the published model values
static int lv_f_hot[2] = {-1, -1}, lv_f_hung[2] = {-1, -1}, lv_f_nolight[2] = {-1, -1}, lv_f_flame[2] = {-1, -1};
static int lv_m[2][9];
static int lv_pang[2] = {-1, -1}, lv_prpm[2] = {-1, -1}, lv_pdraw[2] = {-1, -1}, lv_pbeta[2] = {-1, -1};
static AV a_pbeta[2] = {{"PROP BETA", "degrees", 1}, {"PROP BETA", "degrees", 2}};
static double prop_ang[2] = {17, 41};   // the two propellers never park at the same angle
// starter failure + starter supply, oil failure hooks, model outputs
static int lv_f_starter[2] = {-1, -1}, lv_f_oleak[2] = {-1, -1}, lv_f_olow[2] = {-1, -1}, lv_f_ohigh[2] = {-1, -1}, lv_f_ohot[2] = {-1, -1};
static int lv_stv[2] = {-1, -1}, lv_sta[2] = {-1, -1}, lv_stuck[2] = {-1, -1}, lv_seized[2] = {-1, -1}, lv_ittpk[2] = {-1, -1}, lv_oilt[2] = {-1, -1};
static double st_v[2] = {0, 0};   // starter supply (its MAIN feeder) in V, computed in update() before the model step
static AV a_wspd{"AMBIENT WIND VELOCITY", "knots", 0}, a_wdir{"AMBIENT WIND DIRECTION", "degrees", 0}, a_hdgt{"PLANE HEADING DEGREES TRUE", "degrees", 0};

static void init() {
  lv_ff_used = lv("DH8D_FUEL_USED_KG");
  const char *x[10] = {"DH8D_ENG_STARTER_REST1", "DH8D_ENG_STARTER_REST2", "DH8D_ENG_STARTER_EXC1", "DH8D_ENG_STARTER_EXC2", "DH8D_ENG_HOT_START1",
                       "DH8D_ENG_HOT_START2", "DH8D_ENG_SHUTDOWN_EARLY1", "DH8D_ENG_SHUTDOWN_EARLY2", "DH8D_ENG_START_T1", "DH8D_ENG_START_T2"};
  for (int i = 0; i < 10; i++) lv_eng_x[i] = lv(x[i]);
  lv_nocut[0] = lv("DH8D_FAIL_START_NO_CUTOUT1"); lv_nocut[1] = lv("DH8D_FAIL_START_NO_CUTOUT2");
  lv_abort[0] = lv("DH8D_ENG_START_ABORT1"); lv_abort[1] = lv("DH8D_ENG_START_ABORT2");
  lv_sel_eng = lv("DH8D_START_SEL");
  lv_sd[0] = lv("DH8D_ENG_FADEC_SD1"); lv_sd[1] = lv("DH8D_ENG_FADEC_SD2");
  lv_ignf[0] = lv("DH8D_ENG_IGN1"); lv_ignf[1] = lv("DH8D_ENG_IGN2"); lv_ign_n[0] = lv("DH8D_ENG_IGNITERS1"); lv_ign_n[1] = lv("DH8D_ENG_IGNITERS2");
  lv_fp_fail[0] = lv("DH8D_FAIL_ENG_FUEL_PUMP1"); lv_fp_fail[1] = lv("DH8D_FAIL_ENG_FUEL_PUMP2");   // fuel.cpp failure hook
  lv_fp_sw[0] = lv("DH8D_ENG_MSFS_PUMP1"); lv_fp_sw[1] = lv("DH8D_ENG_MSFS_PUMP2");
  lv_fp_p[0] = lv("DH8D_ENG_MSFS_FPRESS1"); lv_fp_p[1] = lv("DH8D_ENG_MSFS_FPRESS2");
  lv_dead[0] = lv("DH8D_ENG_MSFS_DEAD1"); lv_dead[1] = lv("DH8D_ENG_MSFS_DEAD2");
  lv_native = lv("DH8D_ENG_MSFS_NATIVE");   // 1 = no combustion write and no pins (MSFS-native start A/B test)
  lv_spike[0] = lv("DH8D_ENG_MSFS_NPSPIKE1"); lv_spike[1] = lv("DH8D_ENG_MSFS_NPSPIKE2");   // largest MSFS prop rpm above the pin // MSFS thrust actuator lost
  lv_cmdn1[0] = lv("DH8D_ENG_MSFS_CMDN1_1"); lv_cmdn1[1] = lv("DH8D_ENG_MSFS_CMDN1_2");
  const char *mn[9] = {"DH8D_ENG_NH", "DH8D_ENG_NP", "DH8D_ENG_TRQ", "DH8D_ENG_ITT", "DH8D_ENG_OILP", "DH8D_ENG_LIT", "DH8D_ENG_STARTER", "DH8D_ENG_MSFS_LATCH", "DH8D_ENG_FF"};
  for (int i = 0; i < 2; i++) {
    char b[40];
    for (int k = 0; k < 9; k++) { std::snprintf(b, sizeof b, "%s%d", mn[k], i + 1); lv_m[i][k] = lv(b); }
    std::snprintf(b, sizeof b, "DH8D_FAIL_START_HOT%d", i + 1); lv_f_hot[i] = lv(b);
    std::snprintf(b, sizeof b, "DH8D_PROP_ANG%d", i + 1); lv_pang[i] = lv(b);
    std::snprintf(b, sizeof b, "DH8D_PROP_RPM%d", i + 1); lv_prpm[i] = lv(b);
    std::snprintf(b, sizeof b, "DH8D_PROP_DRAW%d", i + 1); lv_pdraw[i] = lv(b);
    std::snprintf(b, sizeof b, "DH8D_PROP_BETA%d", i + 1); lv_pbeta[i] = lv(b);
    std::snprintf(b, sizeof b, "DH8D_FAIL_START_HUNG%d", i + 1); lv_f_hung[i] = lv(b);
    std::snprintf(b, sizeof b, "DH8D_FAIL_START_NOLIGHT%d", i + 1); lv_f_nolight[i] = lv(b);
    std::snprintf(b, sizeof b, "DH8D_FAIL_ENG_FLAMEOUT%d", i + 1); lv_f_flame[i] = lv(b);
    std::snprintf(b, sizeof b, "DH8D_ENG_STARTER_V%d", i + 1); lv_stv[i] = lv(b);
    std::snprintf(b, sizeof b, "DH8D_ENG_STARTER_A%d", i + 1); lv_sta[i] = lv(b);
    std::snprintf(b, sizeof b, "DH8D_ENG_STARTER_STUCK%d", i + 1); lv_stuck[i] = lv(b);
    std::snprintf(b, sizeof b, "DH8D_ENG_SEIZED%d", i + 1); lv_seized[i] = lv(b);
    std::snprintf(b, sizeof b, "DH8D_ENG_ITT_START_PK%d", i + 1); lv_ittpk[i] = lv(b);
    std::snprintf(b, sizeof b, "DH8D_ENG_OIL_T%d", i + 1); lv_oilt[i] = lv(b);
  }
  // failure hooks (EFB / instructor / smokes); the names are literal so smoke_fail.js finds the readers
  lv_f_starter[0] = lv("DH8D_FAIL_STARTER1"); lv_f_starter[1] = lv("DH8D_FAIL_STARTER2");
  lv_f_oleak[0] = lv("DH8D_FAIL_OIL_LEAK1"); lv_f_oleak[1] = lv("DH8D_FAIL_OIL_LEAK2");
  lv_f_olow[0] = lv("DH8D_FAIL_OIL_PRESS_LOW1"); lv_f_olow[1] = lv("DH8D_FAIL_OIL_PRESS_LOW2");
  lv_f_ohigh[0] = lv("DH8D_FAIL_OIL_PRESS_HIGH1"); lv_f_ohigh[1] = lv("DH8D_FAIL_OIL_PRESS_HIGH2");
  lv_f_ohot[0] = lv("DH8D_FAIL_OIL_TEMP_HIGH1"); lv_f_ohot[1] = lv("DH8D_FAIL_OIL_TEMP_HIGH2");
}

// ======================================================================================================================
// ENGINE MODEL. Limits: NH at least 64.2 % on the ground, ITT 920 C in a start; the starter cuts out at NH 50 %.
// ======================================================================================================================
struct Mdl { double nh = 0, np = 0, itt = -999, trq = 0, ff = 0, oilp = 0, oilt = -999, light_t = 0, lit_t = 0, unlit_t = 1e9;
             bool lit = false, fuel = false, adopted = false;
             // start ITT excess of this light-off (C) and the start peak; oil leak time, starvation time, seized
             double st_exc = 0, itt_pk = 0, leak_t = 0, seize_t = 0, nh_air = 0, nh_gnd = 0, ot_q0 = -1, op_q0 = -1, ot_t = 0, op_t = 0; bool seized = false, gi = false;
             double gi_n = 0, gi_t = 0;   // smoothed N1 and the time it has stood still (idle reached without a start: loaded with the engines running)
};
static Mdl MD[2];
static const double NH_FUEL = 8.0, NH_LIGHT = 10.0, NH_CUT = 50.0, NH_GI = 65.5, NH_FI_AIR = 68.0, IGN_DELAY = 2.0;
// NH (%) -> torque (%) at sea level ISA and rated Np: ground idle ~4 %
// (NTOP 90.3 % at ~95 % NH and MTOP at ~97 % at sea level, so the flat rating holds with altitude up to the NH limits)
static const double TQN[16][2] = {{0, 0}, {55, 0}, {60, 1.0}, {64.2, 2.6}, {66, 4.2}, {70, 11}, {75, 22}, {80, 35}, {85, 50},
                                  {90, 67}, {94, 84}, {96, 93}, {97, 98}, {98.5, 106}, {100, 113}, {103, 126}};
static double tq_of(double nh) {
  if (nh <= TQN[0][0]) return 0;
  for (int k = 1; k < 16; k++) if (nh <= TQN[k][0]) return TQN[k - 1][1] + (TQN[k][1] - TQN[k - 1][1]) * (nh - TQN[k - 1][0]) / (TQN[k][0] - TQN[k - 1][0]);
  return TQN[15][1];
}
static double nh_of(double tq) {   // inverse on the rising part (60 % NH upward)
  if (tq <= TQN[2][1]) return TQN[2][0];
  for (int k = 3; k < 16; k++) if (tq <= TQN[k][1]) return TQN[k - 1][0] + (TQN[k][0] - TQN[k - 1][0]) * (tq - TQN[k - 1][1]) / (TQN[k][1] - TQN[k - 1][1]);
  return TQN[15][0];
}
// torque available per % NH: density lapse (~70 % at FL250 ISA at full NH, as pwr.h mcl_torque) and hot days past ISA + 20
static double lapse() {
  const double palt = clamp(S.alt, 0, 36000);
  const double b = 1 - 6.8756e-6 * palt;
  return clamp(std::pow(b, 1.95) * (1 - 0.006 * std::fmax(0, S.oat - isa_at(palt) - 20)), 0.3, 1.1);
}
static double itt_ss(int i, double trq, double np) {
  const double e = trq * clamp(np / 1020, 0, 1.05);                       // shaft power, % of rated torque at 1020 rpm
  // corrected-power form (ITT / theta against P / (delta sqrt theta), ram included) through these points:
  // idle 355 / 400, take-off 81 % 632, FL240 68 % at 850 rpm 708, FL240 64 % 673.
  const double dl = std::pow(1 - 6.8756e-6 * clamp(S.alt, -1000, 36000), 5.2559), v = std::fmax(0.0, S.ias) / 661.47;
  const double qc = std::pow(1 + 0.2 * v * v, 3.5) - 1, dt = dl + qc, th = (S.oat + 273.15) / 288.15 * std::pow(qc / dl + 1, 2.0 / 7);
  const double pc = clamp(e, 0, 120) / (dt * std::sqrt(th));
  return th * (628 + 45 * clamp((np - 210) / 450, 0, 1) + 2.6 * pc + 0.0045 * pc * pc) - 273.15 + EC[i].itt_bias;
}
static double tab2(const double (*tb)[2], int n, double x);
static double n1_ff(double trq);
// what the ED shows against NH during the start
static const double ST_ITT[19][2] = {{10, 139}, {13, 143}, {16.5, 170}, {18, 189}, {20, 217}, {22, 241}, {26, 272}, {28, 292}, {31, 311}, {35, 343}, {38, 361},
                                     {41, 373}, {44, 386}, {47, 398}, {50, 405}, {54, 414}, {57, 420}, {62, 427}, {64, 427}};   // target of a 1 s lag
static const double ST_NP[18][2] = {{19, 0}, {20, 3}, {30, 10}, {35, 12}, {38, 22}, {40, 40}, {41, 50}, {42, 60}, {44, 72}, {46, 86}, {49, 101}, {52, 119},
                                    {54, 130}, {57, 143}, {60, 160}, {62, 175}, {64, 205}, {64.5, 210}};       // below NH 38 the ED shows 0: estimate from the hydraulic lights
static const double ST_TRQ[9][2] = {{33, 0}, {36, 1}, {43, 2}, {46, 3}, {49, 4.5}, {53, 5.5}, {57, 7}, {60, 8.5}, {64.5, 11}};
static const double ST_FF[10][2] = {{8, 70}, {38, 79}, {41, 85}, {46, 100}, {50, 110}, {53, 120}, {57, 145}, {62, 163}, {63.5, 160}, {64.5, 140}};   // kg/h
// NL against NH (start, taxi, take-off, climb; +-1): no reading below NH 27
static const double NLT[18][2] = {{27, 0}, {28, 9}, {31, 11}, {35, 15}, {38, 17}, {41, 20}, {46, 24}, {50, 27}, {53, 30}, {57, 35}, {62, 41}, {64.5, 45}, {68, 51}, {77, 64},
                                  {82, 74}, {84, 79}, {90, 88.5}, {93, 92}};
static double nl_of(double nh) { return nh < 27 ? 0 : nh > 93 ? std::fmin(104.0, 92 + (nh - 93) * 1.1) : tab2(NLT, 18, nh); }
// NH the crew and the systems see. At flight idle the MSFS gas generator is run down to 54..60 % to take the shaft
// torque to zero; the real gas generator idles at 66..68 % in flight (bleed, boot air, DC generator and oil pressure are fitted
// to that, ice.cpp). In the air 54..90 % is therefore shown as 66..90 %; from 90 % up, on the ground, during a start and
// with the engine out it is the MSFS N1 (faded over ~1 s).
static void nh_flight(Mdl &m, double n1, bool start, double t) {
  m.nh_air = lag(m.nh_air, m.lit && !start && !S.on_ground ? 1.0 : 0.0, 1.0, t);
  // NH 77.4 and NL 63 at 11 % torque and 850 rpm; the simulator's gas generator turns at
  // 71.7 there. Shown + 5.7 at that point, no difference from 90 % up
  static const double SH[5][2] = {{45, 0}, {54, 12}, {60, 9}, {71.7, 5.7}, {90, 0}};
  const double sh = n1 <= 45 || n1 >= 90 ? 0.0 : tab2(SH, 5, n1);
  // the same on the ground. At DISC the simulator's flat blade takes so little power that its gas generator runs at 58.5..60 %
  // to hold 660 rpm (CMD_GB); the real one never idles below 64.2 % on the ground. Once a start has
  // reached idle, 56..64.5 % is shown as 64.3..64.5 %.
  // also when the engine already runs at DISC as the aircraft is loaded: it never passes 64 % then, and NH 58.5 would stay there until the levers moved.
  if (std::fabs(n1 - m.gi_n) > 5) m.gi_n = n1;
  m.gi_t = m.lit && !start && n1 > 57.0 && std::fabs(n1 - m.gi_n) < 0.5 ? m.gi_t + t : 0; m.gi_n = lag(m.gi_n, n1, 2.0, t);
  if (!m.lit || start) m.gi = false; else if (n1 > 64.0 || !S.on_ground || m.gi_t > 2.0) m.gi = true;
  m.nh_gnd = lag(m.nh_gnd, m.gi && S.on_ground && n1 > 52 ? 1.0 : 0.0, m.lit ? 1.0 : 0.6, t);
  const double gs = std::fmax(0.0, 64.5 + 0.03 * (n1 - 64.5) - n1);
  m.nh = n1 + std::fmax(m.nh_air * sh, m.nh_gnd * std::fmin(gs, 8.0));
}
static double oilt_ss(double trq) { return clamp(72 + 0.15 * trq + 0.2 * (S.oat - 15), S.oat, 110); }
static double oilp_of(const Mdl &m) {
  const double nhr = clamp(m.nh / 62, 0, 1);
  const double p = m.nh < 2 ? 0 : 64 * std::pow(nhr, 0.85) +   // ENG OIL PRESS out at NH 42 in the start
                   5 * clamp((m.nh - 65) / 35, 0, 1) + (m.oilt < 10 ? (10 - m.oilt) * 1.5 * nhr : 0);
  return clamp(p, 0, 170);
}
// fuel flow: ff_model() (eng_law.h), what the crew, the FMS and the tanks get; the MSFS flow stays as it is (it sets how fast its N1 accelerates) and the
// difference is taken from the tanks (fuel.cpp)
static double tab2(const double (*tb)[2], int n, double x);
double g_ff_k[2] = {1.0, 1.0};   // displayed flow / ENG FUEL FLOW PPH per engine, for the FMS fuel flow sensors (fms1.cpp)
// one model step. fuel_sel: FADEC fuel available (condition lever out of FUEL OFF, no fire handle / abort / ECU loss);
// st: starter engaged; ign: igniters firing; fth: propeller feathered (PEC command)
// The MSFS turboprop is the engine: NH, Np and torque are its values. This module is the FADEC around it and models ITT, oil and fuel flow.
// ITT in a start: at light-off the slow gas generator runs rich, residual heat adds 30 % of the ITT left above OAT, a weak starter supply 10 C per volt below
// 25.3 V. After shut-down it falls toward OAT, faster while the gas generator still turns than standing.
// Np in a ground start: MSFS holds the feathered propeller at 0 and then throws it to ~220 rpm; from the starter until MSFS has the same speed our Np is this
// model, then blended into the MSFS value; the engine control loops keep reading the MSFS Np.
struct Spin { bool on = false, join = false; double np = 0, w = 0; };
static bool np_own[2] = {false, false};   // np_fthr() below has it
static Spin SPN[2];
static double np_spin(int i, const Mdl &m, double rnp, double np_now, bool fth, bool st, double t) {   // np_now = our Np up to now
  Spin &s = SPN[i];
  if (!s.on && S.on_ground && fth && st && rnp < 30) { s = Spin(); s.on = true; s.np = std::fmax(0.0, np_now); }
  if (!s.on) return rnp;
  const double full = rnp > 150 && rnp < 300 ? rnp : 210.0;   // MSFS feathered ground idle once it is there
  const double tgt = m.lit ? full / 210.0 * tab2(ST_NP, 18, m.nh) : 0.0;
  s.np = lag(s.np, tgt, tgt > s.np ? 0.5 : 12.0, t);
  if (!fth || !S.on_ground || (rnp > 150 && std::fabs(rnp - s.np) < 6)) s.join = true;
  if (s.join) s.w = std::fmin(1.0, s.w + t / 3.0);
  const double np = s.np + (rnp - s.np) * s.w;
  if (s.w >= 1 || (!st && !m.lit && s.np < 1 && rnp < 1)) s.on = false;
  return np;
}

static const double FTH_TAU[6][2] = {{0, 4.2}, {15, 3.7}, {55, 2.3}, {120, 1.75}, {300, 1.6}, {465, 1.35}};   // rpm above the end speed, time constant (s)
static const double FTH_END = 194.0, FTH_DLY = 0.4;
static const double NP_DEC[14][2] = {{0, 4.5}, {8, 6}, {15, 8.6}, {26, 11.2}, {38, 13}, {52, 14.4}, {66, 16.4}, {84, 18.8}, {104, 22}, {125, 29}, {192, 64},
                                     {300, 130}, {500, 250}, {660, 330}};   // rpm, rpm/s with the engine out (above 192 rpm: estimate, blade still on its way)
static AV a_vgf{"VELOCITY BODY Z", "knots", 0};
struct Fth { bool on = false, cmd = true, lit = false; double np = 0, w = 0, dly = 0; };
static Fth FTH[2];
static double np_fthr(int i, const Mdl &m, double np, bool fth, double t) {   // np = from np_spin()
  Fth &f = FTH[i];
  const bool slow = S.on_ground && std::fabs(a_vgf.get()) < 40, cmd = fth && !f.cmd, out = f.lit && !m.lit;
  f.cmd = fth; f.lit = m.lit;
  if (SPN[i].on) { np_own[i] = f.on = false; return np; }                                  // a start has it
  if (!f.on) {
    if (!(slow && fth && np > 30 && (cmd || out))) return np;
    np_own[i] = f.on = true; f.w = 0; f.np = np; f.dly = cmd ? FTH_DLY : 0;
  }
  if (cmd && f.w > 0) f.np += (np - f.np) * f.w;                               // feathered again while it was on its way back
  f.w = fth && slow ? 0.0 : std::fmin(1.0, f.w + t / 4.0);                     // unfeathering, or rolling fast: back to the MSFS value
  if (f.w >= 1) { np_own[i] = f.on = false; return np; }
  if (f.dly > 0 && m.lit) { f.dly -= t; return f.np = np; }
  const double end = m.lit ? FTH_END / 210.0 * tab2(ST_NP, 18, m.nh) : 0.0, e = f.np - end;
  if (!m.lit) f.np = std::fmax(0.0, f.np - tab2(NP_DEC, 14, f.np) * t);
  else f.np -= e > 0 ? e * std::fmin(1.0, t / tab2(FTH_TAU, 6, e)) : e * std::fmin(1.0, t / 1.0);
  return f.np + (np - f.np) * f.w;
}

struct RdcNp { bool on = false, was = false; double t = 0, w = 0, s = 0; };            // on, was, t: drive()
static RdcNp RDN[2];
#ifdef DH8_MSFS2020
static const double RL_NPM[7][2] = {{0, 945}, {1.4, 942}, {2.1, 925}, {2.8, 910}, {4.0, 898}, {5.0, 895}, {6.0, 895}};    // MSFS 2020 idles near 900 rpm at DISC
#else
static const double RL_NPM[7][2] = {{0, 945}, {1.4, 942}, {2.1, 918}, {2.8, 875}, {4.0, 750}, {5.0, 668}, {6.0, 660}};
#endif
static double np_rdc(int i, double np, bool fth, double t) {
  RdcNp &q = RDN[i];
  if (!q.on && q.w <= 0) return np;
  const double lim = tab2(RL_NPM, 7, q.t);
  q.s = S.on_ground && std::fabs(a_vgf.get()) < 5 ? q.s + t : 0;               // nearly stopped: over to the MSFS value when that has come down too
  if (fth || (q.s > 0 && np < lim + 15) || q.s > 10) q.on = false;
  if (q.on && PW.zone[i] != Z_REV) q.w = q.t < 0.2 ? 1.0 : std::fmin(1.0, q.w + t / 2.0); else q.w = std::fmax(0.0, q.w - t / 2.5);
  return np + (std::fmin(np, lim) - np) * q.w;
}

static void model(int i, bool fuel_sel, bool st, bool ign, bool fth, double t) {
  (void)ign;
  Mdl &m = MD[i];
  const EngRaw &r = ER[i];
  if (m.itt < -500) { m.itt = S.oat; m.oilt = S.oat; }
  const bool f_hot = lvg(lv_f_hot[i]) > 0.5;
  // start fuel only from NH 8 % (the crew may move the lever at any time); once lit, while selected
  m.fuel = fuel_sel && (m.lit || r.nh >= NH_FUEL);
  const bool lit = r.comb && !r.failed;
  if (lit != m.lit) {
    if (lit) {
      m.lit_t = 0;
      const double resid = clamp(m.itt - S.oat, 0, 450), weak = st ? clamp(25.3 - st_v[i], 0, 10) : 0;
      m.st_exc = 0.30 * std::fmax(0.0, resid - 128) + 10.0 * weak;
      m.itt_pk = m.itt;
      dh8::log("dh8d: engine %d light-off at NH %.1f (MSFS engine): ITT %.0f C, residual %.0f C above OAT, starter supply %.1f V, start excess %.0f C (MSFS ITT %.0f)",
                i + 1, r.nh, m.itt, resid, st ? st_v[i] : 0.0, m.st_exc, EA[i].itt.get());
    } else {
      m.unlit_t = 0;
      dh8::log("dh8d: engine %d combustion out at NH %.1f (%s)", i + 1, r.nh, !m.fuel ? "fuel off" : r.failed ? "engine failed" : "flameout");
    }
    m.lit = lit;
  }
  if (m.lit) m.lit_t += t; else m.unlit_t += t;
  nh_flight(m, r.nh + (r.trq != r.shaft ? clamp(n1_ff(r.trq) - n1_ff(r.shaft), -4.0, 12.0) : 0.0), EC[i].start_req, t);   // NH of the torque shown
  // hung start hook (L:DH8D_FAIL_START_HUNGn): the gas generator stalls near 40 % on the FADEC's NH sensing while the start
  // runs - the starter stays in, the FADEC cancels the start at 70 s (NH below 50 %) and shuts the fuel off
  if (lvg(lv_f_hung[i]) > 0.5 && EC[i].start_req && m.lit) m.nh = std::fmin(r.nh, 38 + 4 * clamp(m.lit_t / 30, 0, 1));
  m.np = np_rdc(i, np_fthr(i, m, np_spin(i, m, r.np, np_own[i] ? m.np : r.np, fth, st, t), fth, t), fth, t);
  // feathered on the ground the ED reads 10-11 % (MSFS 6-7), rising with NH through the start; after the condition lever
  // has left START&FEATHER it stays until Np is near 480 and is at 3-4 % about 1 s later
  static double fw[2] = {0, 0};
  if (!S.on_ground || !m.lit) fw[i] = 0; else if (fth) fw[i] = 1; else if (m.np > 475 || PW.pl[i] > 0.05) fw[i] = lag(fw[i], 0, 0.35, t);
  const double rt = std::fmax(0.0, r.trq), trq_w = fw[i] * tab2(ST_TRQ, 9, m.nh) + (1 - fw[i]) * rt;
  m.trq = lag(m.trq, m.lit ? trq_w : 0.0, 0.04, t);
  // ---- ITT (own, see above); itt_ss carries the bleed extraction bias (BLEED on)
  double itt, tau;
  if (m.lit) {
    static bool st_ph[2] = {false, false};
    if (m.lit_t <= 1.5 * t && m.nh < 60) st_ph[i] = true;
    if (m.nh > 63 || m.lit_t > 120) st_ph[i] = false;
    itt = st_ph[i] ? tab2(ST_ITT, 19, m.nh) + 1.3 * (S.oat - 12) + m.st_exc : itt_ss(i, m.trq, m.np);
    if (f_hot && m.lit_t < 60)   // hot start hook: ITT runs away towards ~980 C (the FADEC cancels at 920 C)
      itt = std::fmax(itt, S.oat + (980 - S.oat) * clamp(m.lit_t / 8, 0, 1) * clamp((60 - m.lit_t) / 20, 0, 1));
    tau = st_ph[i] || (f_hot && m.lit_t < 60) ? 1.0 : itt > m.itt ? 5.0 : 6.0;
  } else {
    itt = S.oat;
    tau = m.nh > 10 ? 50 : 330;
  }
  m.itt = lag(m.itt, itt, tau, t);
  if (m.lit && m.nh < 62 && m.lit_t < 120) m.itt_pk = std::fmax(m.itt_pk, m.itt);
  // ---- fuel flow: in a start and at ground idle by NH, above it from the torque
  {
    static AV a_pa{"PRESSURE ALTITUDE", "feet", 0}, a_ta{"AIRSPEED TRUE", "knots", 0};
    const bool ice = S.ic.af_on || S.ic.prop_on;
    const double w = clamp(S.on_ground ? std::fmax((m.nh - 66) / 10, (m.trq - 8) / 12) : (m.nh - 54) / 6, 0, 1) * (1 - fw[i]);
    const double ff = !m.lit ? (m.fuel ? 70 : 0) : (1 - w) * tab2(ST_FF, 10, m.nh) + w * (ff_model(m.trq, m.np, S.oat, a_pa.get(), a_ta.get()) + (ice ? FF_ICE : 0));
    m.ff = lag(m.ff, ff, 0.4, t);
    if (!m.lit && !m.fuel && m.ff < 0.5) m.ff = 0;
    g_ff_k[i] = m.lit && r.ff > 5 ? clamp(m.ff / r.ff, 0.1, 10) : 1.0;
    FI.burn_more[i] += (m.ff - std::fmax(0.0, r.ff)) / 3600 * t;
  }
  // ---- oil: pressure from the gearbox (NH), cold oil reads high; temperature warms up over minutes.
  // failure hooks (values = estimates):
  //  L:DH8D_FAIL_OIL_LEAKn: oil lost - pressure holds ~60 s, then falls to 0 over ~4 min (ENG OIL PRESS below 44), oil hot;
  //  L:DH8D_FAIL_OIL_PRESS_LOWn: pressure held in the 44..60 psi band (amber, ABNORMAL OIL PRESSURE low);
  //  L:DH8D_FAIL_OIL_PRESS_HIGHn: pressure about 10 psi up at the present torque, rising with it (=1: a 20 % torque reduction brings it back to
  //   72 psi or less; =2: it stays above 72);
  //  L:DH8D_FAIL_OIL_TEMP_HIGHn: oil cooling degraded, the temperature rises with power (=1: past 107 C at the present torque, back
  //   below 107 C within ~10 min after a 20 % torque reduction; =2: past 107 C even at ground idle, past 125 C at power).
  //  No oil pressure (< 15 psi) or oil above 140 C for 45 s with the gas generator running: the engine seizes (fuel cut,
  //  no relight) until the hooks are cleared on the ground.
  const bool rn = m.lit && m.nh > 55, turning = m.nh > 20;
  const double f_leak = lvg(lv_f_oleak[i]), f_lo = lvg(lv_f_olow[i]), f_hi = lvg(lv_f_ohigh[i]), f_ot = lvg(lv_f_ohot[i]);
  if (f_leak > 0.5) { if (turning) m.leak_t += t; } else m.leak_t = 0;
  const double qty = clamp(1 - (m.leak_t - 60) / 240, 0, 1);
  double ot = rn ? oilt_ss(m.trq) : S.oat;
  // oil cooler door without control (ENG OIL CLG breaker): it stays where it is, warmer oil (+18 C on the ground, +8 C in the air: estimate)
  if (rn && cb_off(i ? CB_OIL_CLG2 : CB_OIL_CLG1)) ot += S.on_ground ? 18 : 8;
  // both hooks work from the torque at which the fault began: 0.3 C and 0.5 psi per % of absolute torque would never reach the limits in
  // the cruise (105 C / 67 psi at 80 %), so a failure set there would show nothing and the 20 % torque reduction would have nothing to cure
  // (that torque = the highest one of the first 15 s)
  if (!rn || f_ot < 0.5) { m.ot_q0 = -1; m.ot_t = 0; } else { if (m.ot_t < 15) m.ot_q0 = std::fmax(std::fmax(25.0, m.ot_q0), m.trq); m.ot_t += t; }
  if (!rn || f_hi < 0.5) { m.op_q0 = -1; m.op_t = 0; } else { if (m.op_t < 15) m.op_q0 = std::fmax(std::fmax(25.0, m.op_q0), m.trq); m.op_t += t; }
  if (rn && f_ot > 0.5) ot = std::fmax(ot, f_ot > 1.5 ? 132 + 0.3 * (m.trq - 5 * fw[i] - m.ot_q0) : 114 + 0.55 * (m.trq - m.ot_q0));
  if (turning && f_leak > 0.5) ot += 45 * (1 - qty);
  m.oilt = lag(m.oilt, ot, rn ? (f_ot > 0.5 ? 150 : 300) : 1500, t);
  double p = oilp_of(m);
  if (turning && f_hi > 0.5 && m.op_q0 > 0) p += std::fmax(0.0, 10 + 0.45 * (m.trq - m.op_q0)) + (f_hi > 1.5 ? 15 : 0);
  if (turning && f_lo > 0.5) p = std::fmin(p, 52);
  if (f_leak > 0.5) p *= qty;
  m.oilp = lag(m.oilp, p, 0.8, t);
  const bool starve = m.lit && m.nh > 30 && (m.oilp < 15 || m.oilt > 140);
  m.seize_t = starve ? m.seize_t + t : 0;
  if (m.seize_t > 45 && !m.seized) {
    m.seized = true;
    dh8::log("dh8d: engine %d SEIZED (%s for 45 s at NH %.0f): fuel cut, no relight", i + 1, m.oilp < 15 ? "no oil pressure" : "oil above 140 C", m.nh);
  }
  if (m.seized && f_leak < 0.5 && f_ot < 0.5 && S.on_ground && !m.lit) { m.seized = false; dh8::log("dh8d: engine %d repaired (oil hooks cleared on the ground)", i + 1); }
}

static double starter_supply(int i) {
  const Elec &e = S.el;
  if (SX.main_open[i]) return 0;   // the line of this starter-generator is broken
  // the other DC generator reaches this feeder only through the closed bus tie - with the DC BUS TIE CONT breaker pulled a stuck
  // starter has lost its supply once the batteries are off
  if (e.dc_ext || e.apu_gen_on || (e.dc_gen_on[1 - i] && e.tied)) return i ? e.v_r_main : e.v_l_main;
  const bool master = on(BATT_MASTER), b_l = master && on(AUX_BATT), b_r = master && on(MAIN_BATT);
  double v = 0;
  if (i ? b_r : b_l) v = i ? e.v_hot_main : e.v_hot_aux;
  if (e.tied && (i ? b_l : b_r)) v = std::fmax(v, i ? e.v_hot_aux : e.v_hot_main);
  return v;
}
static const double ST_V_MIN = 14.0;

static void adopt(int i, const char *why) {
  Mdl &m = MD[i];
  const EngRaw &r = ER[i];
  const double f = lapse();
  m.lit = true; m.fuel = true; m.adopted = true; m.lit_t = 100; m.light_t = 0;
  m.nh = clamp(r.nh, S.on_ground ? NH_GI : NH_FI_AIR, 101);
  m.trq = tq_of(m.nh) * f;
  m.np = r.np > 300 ? r.np : (PW.np_tgt[i] > 0 ? PW.np_tgt[i] : 850);
  m.oilt = oilt_ss(m.trq);
  m.itt = itt_ss(i, m.trq, m.np);
  m.oilp = oilp_of(m);
  m.ff = ff_model(m.trq, m.np, S.oat, S.alt, S.ias);
  EC[i].was_running = true; EC[i].start_req = false; EC[i].abort = 0; EC[i].sd_lock = false;
  dh8::log("dh8d: engine %d adopted running (%s): MSFS N1 %.1f prop %.0f -> NH %.1f Np %.0f TRQ %.1f", i + 1, why, r.nh, r.np, m.nh, m.np, m.trq);
}

// ======================================================================================================================
// MSFS ACTUATOR
// ======================================================================================================================
// condition lever -> MSFS fuel path. MSFS ignores CONDITION_LEVER_n_SET unless engines.cfg
// DisableMixtureControls = 1; the fuel cut-off is the engine fuel valve (GENERAL ENG FUEL VALVE, TOGGLE_FUEL_VALVE_ENGn)
// and engines.cfg min_condition_lever_for_combustion = 0. TURB ENG CONDITION LEVER POSITION is also
// written directly (settable, enum 0 cut-off / 2 high idle) with the event, re-sent once per second until it reads back.
// The valve is open only while the MSFS engine is wanted for thrust (our engine running, propeller unfeathered).
static AV a_fvalve[2] = {{"GENERAL ENG FUEL VALVE", "bool", 1}, {"GENERAL ENG FUEL VALVE", "bool", 2}};
static AV a_condpos[2] = {{"TURB ENG CONDITION LEVER POSITION", "enum", 1}, {"TURB ENG CONDITION LEVER POSITION", "enum", 2}};
static double fv_t[2] = {0, 0}, cl_t[2] = {0, 0};
static int cl_miss[2] = {0, 0};
static void cond_to_msfs(int i, bool open) {
  const double cond = open ? (S.on_ground ? 1 : 2) : 0;   // idle select (1 ground idle, 2 flight idle), 0 = fuel off
  const char *ce[2] = {"CONDITION_LEVER_1_SET", "CONDITION_LEVER_2_SET"};
  const double cur = a_condpos[i].get();
  cl_t[i] -= dt();
  if (cond != EC[i].k_cond || (std::fabs(cur - cond) > 0.5 && cl_t[i] <= 0)) {
    if (cond == EC[i].k_cond) {
      if (++cl_miss[i] == 3) dh8::log("dh8d: engine %d MSFS condition lever reads %.0f, wants %.0f (re-sent 3 times)", i + 1, cur, cond);
    } else cl_miss[i] = 0;
    kev(ce[i], cond);
    a_condpos[i].set(cond);
    EC[i].k_cond = cond; cl_t[i] = 1.0;
  }
  const bool is = a_fvalve[i].get() > 0.5;
  fv_t[i] -= dt();
  if (open != is && fv_t[i] <= 0) { kev(i ? "TOGGLE_FUEL_VALVE_ENG2" : "TOGGLE_FUEL_VALVE_ENG1", 0); fv_t[i] = 0.5; }   // toggle, then wait for it
}

// MSFS engine fuel pressure (legacy [FUEL] electric pump stands for every pump that really feeds the engine).
// ELECT_FUEL_PUMPn_SET sent once per second until GENERAL ENG FUEL PUMP SWITCH reads back; after 3 refused sets one
// TOGGLE_ELECT_FUEL_PUMPn. Read-backs go to L:DH8D_ENG_MSFS_PUMPn / DH8D_ENG_MSFS_FPRESSn (psi).
static AV a_fpump[2] = {{"GENERAL ENG FUEL PUMP SWITCH", "bool", 1}, {"GENERAL ENG FUEL PUMP SWITCH", "bool", 2}};
static AV a_fpress[2] = {{"GENERAL ENG FUEL PRESSURE", "psi", 1}, {"GENERAL ENG FUEL PRESSURE", "psi", 2}};
static double fp_t[2] = {0, 0};
static int fp_tries[2] = {0, 0};
static void pump_to_msfs(int i, bool want) {
  const double sw = a_fpump[i].get();
  const bool is = sw > 0.5;
  lvs(lv_fp_sw[i], sw); lvs(lv_fp_p[i], a_fpress[i].get());
  fp_t[i] -= dt();
  if (want == is) { fp_tries[i] = 0; return; }
  if (fp_t[i] > 0) return;
  fp_t[i] = 1.0;
  if (fp_tries[i] == 3) {
    kev(i ? "TOGGLE_ELECT_FUEL_PUMP2" : "TOGGLE_ELECT_FUEL_PUMP1", 0);
    dh8::log("dh8d: engine %d MSFS fuel pump ignored ELECT_FUEL_PUMP%d_SET, toggled", i + 1, i + 1);
  } else {
    kev(i ? "ELECT_FUEL_PUMP2_SET" : "ELECT_FUEL_PUMP1_SET", want ? 1 : 0);
  }
  if (fp_tries[i] < 100) fp_tries[i]++;
}

static AV a_ign_ex1[2] = {{"TURB ENG IGNITION SWITCH EX1", "enum", 1}, {"TURB ENG IGNITION SWITCH EX1", "enum", 2}};
static double sl_n1[2], sl_np[2], sl_beta[2], sl_hold[2]; static bool sl_comb[2], sl_ok[2];   // the engines of a saved state (keep.h)
static double load_hold[2] = {0, 0};   // s: an adopted spawn / state-load engine keeps fuel while the switches settle

static AV a_ovr[2] = {{"TURB ENG COMMANDED N1 OVERRIDE ACTIVE", "bool", 1}, {"TURB ENG COMMANDED N1 OVERRIDE ACTIVE", "bool", 2}};
static AV a_bfa[2] = {{"PROP BETA FORCED ACTIVE", "bool", 1}, {"PROP BETA FORCED ACTIVE", "bool", 2}};
static AV a_bfp[2] = {{"PROP BETA FORCED POSITION", "radians", 1}, {"PROP BETA FORCED POSITION", "radians", 2}};
static const double BETA_FEATHER_RAD = 86.0 * 3.14159265358979 / 180.0;   // engines.cfg beta_feather
struct Act {
  double off_t = 1e9, ign_t = 0, st_t = 0, bf_t = 0, ovr_t = 0, k_ign = -1, log_t = 0, cmd = 0, itg = 0, itq = 0, run_t = 0;
  double dz_i = 0;    // DISC thrust trim integrator (lbf s)
  double vx_p = 0, acc = 0;   // speed of the last frame (kt), acceleration along the nose (kt/s, filtered)
  double cr_i = 0, cr_c = 0, cr_t = 0, dz_td = 0, dz_npl = 0, dz_b = 0, dz_g = 0, pl_p = -1, ldg_t = 0, tq_p = 0, tq_ref = -1, tq_pk = 0, tq_wt = 0, tq_dn = -1, tq_dt = 0, tq_go = -1; bool np_ctl = false, np_held = false;   // DISC: pull integrator (lbf), extra blade (deg), its timer, wanted thrust, Np limiter (deg), blade
  double nh_prev = -1, dnh = 0, lost_t = 0;   // MSFS N1 rate (filtered, %/s); time the commanded N1 has not been followed
  double nt_prev = 0;                         // last PEC Np target
  double uf_b = 0, uf_t = 0, uf_h = 0;                             // blade angle limit while the propeller comes out of feather on the ground (deg)
  bool unf = false; double unf_t = 0;          // on the ground, blades coming out of feather, Np not yet near 660
  bool np_lead = false;                        // the ground Np loop uses the acceleration law (N1 well short)
  bool np_gov = false;                         //          Np has been governed at the current target
  double sent = 0;                             // the commanded N1 sent to MSFS (cmd + spool lead)
  double ofs = 0, n1i = 0, sp_f = 1.5, sp_r = 0, dnp = 0, np_prev = -1, n1_l = 0;
  bool ofs_ok = false;
  // MSFS 2020: the throttle actuator (act2020): throttle set / last written, stop flags, detector timers
  double athr = -1, athr_w = -9, rb_t = 0, law_t = 0, n1l_t = 0;
  double law_o = 0;                           // MSFS 2020 throttle law read-back - its formula (% N1)
  double gb_add = 0; bool fs20 = false, act_on = false, act_hi = false, act_lo = false, rb_log = false, law_log = false, n1l_log = false;
  bool bf_on = false, ovr_on = false, dz_on = false, lost_log = false;
#ifdef DH8_MSFS2020
  int rv_s = 0; double rv_w = 0;   // reverse pulled with the power up: 1 = waiting at DISC for the gas generator, 2 = gone on
  bool rev20 = false; double rv_pl = 0, rv_t = 0;   // reverse: the module holds the blade, the throttle makes the power (act2020)
#endif
};
// DISC thrust: the MSFS propeller has no zero-thrust blade - its static thrust jumps from about +530 to
// -530 lbf per engine across blade 0 (+531 at 0, -538 at -0.5 deg) and is ~300 lbf at the DISC power, so a fixed flat blade
// would make the aircraft creep (0.6 -> 4.5 kt in 32 s, brakes off). At DISC on the ground the PCU blade is held just either side of 0
// (forced, MSFS moves it ~5 deg/s) by the sign of a thrust-error integrator, so the average thrust follows the wanted one
// (wanted 0 = the aircraft comes to rest).
// No forward push at DISC, at a standstill a very slight pull backwards:
//  - standing or creeping: the wanted thrust closes a speed loop on DISC_CREEP_KT. Its integrator finds the pull that overcomes the
//    (unknown) breakaway force by itself; if the near-flat blade has not enough, the blade goes slowly further negative, and comes
//    back once the aircraft moves. Rolling back faster (slope), the same loop pushes against it.
//  - wheel or parking brakes on, not rolling: a fixed blade just below flat, no trim: nothing moves, Np steady
//  - rolling forward: a drag blade by speed; the windmilling flat propeller would overspeed at landing speed, so the blade is
//    coarsened to hold Np near DZ_NPM: the propeller brakes with what it can absorb
//  - just above DISC (lever 0 .. DZ_EDGE_PL) the wanted thrust / blade blends into the ground beta blade of the lever, no step
// deg of blade per % of torque while the power runs down on a slow aircraft
static const double NPFI_KQ = 0.21;
static const double DZG_P = 0.04, DZG_I = 0.06, DZG_D = 0.02;   // propeller governor on the forced blade: deg per rpm, deg/s per rpm, deg per rpm/s
// The wheels of the simulator have about 140 lbf of rolling resistance, so 1 % of slope is enough
// to push the aircraft along:
//  - above 3 kt too the pull found so far is kept: the wanted value while rolling is a deceleration
//    (DZ_DEC): the extra blade goes on from what the creep loop had found, whole below 20 kt, gone at 45 kt
//  - standing: as soon as the aircraft moves forward and does not slow down, the extra blade comes with 2 deg/s at once
//  - Np above 740 (gas generator still running down after reverse or taxi power) held by a coarser blade means forward thrust. At taxi speed the
//    governor stops just on the reverse side of the flat blade; it gets past it only near the overspeed limit (950 .. 1000 rpm)
static const double DZ_DEC = 0.35, DZ_BACK = 8.0;   // kt/s, deg
static const double DISC_CREEP_KT = -1.0;                 // speed at DISC, brakes off, level ground (design value, 0.5..1.5 kt wanted)
static const double DZ_KP = 150, DZ_KI = 12, DZ_PULL = 300, DZ_EDGE_PL = 0.03, DZ_CMAX = 5.0;   // lbf/kt, lbf/kt/s, lbf, lever, deg
static const double DZ_DRAG[5][2] = {{3, -0.6}, {7, -3.0}, {14, -4.5}, {45, -4.5}, {70, -1.0}};                  // kt forward, blade deg
#ifdef DH8_MSFS2020
static const double DZ_NPM[2][2] = {{15, 1010}, {40, 1010}};   // MSFS 2020 idles at NH 63.5 / Np ~900 at DISC: not a windmilling Np
#else
static const double DZ_NPM[2][2] = {{15, 740}, {40, 1018}};   // kt forward, rpm (below the 1020 rpm limit)
#endif
static AV a_btl{"BRAKE LEFT POSITION", "percent over 100", 0}, a_btr{"BRAKE RIGHT POSITION", "percent over 100", 0}, a_bpark{"BRAKE PARKING POSITION", "bool", 0};
static AV a_pthr[2] = {{"PROP THRUST", "pounds", 1}, {"PROP THRUST", "pounds", 2}};
static AV a_vbz{"VELOCITY BODY Z", "knots", 0};
static const double DZ_BLADE_RAD = 0.4 * 3.14159265358979 / 180.0;
static AV a_cn1[2] = {{"TURB ENG COMMANDED N1", "percent", 1}, {"TURB ENG COMMANDED N1", "percent", 2}};
// the throttle law's own N1 command (MSFS 2020: read back by the throttle actuator, act2020)
static AV a_tcn1[2] = {{"TURB ENG THROTTLE COMMANDED N1", "percent", 1}, {"TURB ENG THROTTLE COMMANDED N1", "percent", 2}};
static const double CMD_GI = 64.5, CMD_FI = 60.0, CMD_FI_COR = 57.4, CMD_FI_MIN = 52.0, NH_CMD_MAX = 100.5, NP_GBETA = 660;
static double nh_cmd_max(int i) { return PW.zone[i] == Z_OVER ? 102.0 : NH_CMD_MAX; }   // raised with the power lever past the detent
static double fi_ff() {
  const double th = clamp((S.oat + 273.15) * (1 + 0.2 * S.mach * S.mach) / 288.15, 0.6, 1.3);
  return clamp(CMD_FI_COR * std::sqrt(th), CMD_FI_MIN, CMD_FI);
}
// ground beta: the power lever sets the blade (DISC 0.5 deg.. FLT IDLE 14 deg) and the FADEC
// holds Np 660. The sim's flat blade absorbs less than the real one, so at DISC 660 rpm
// needs less than ground-idle power: the floor drops to CMD_GB there, and the feed-forward follows the blade schedule.
static const double CMD_GB = 58.5, NP_LOOP_SPAN = 12.0;
static const double GBF[5][2] = {{0.00, 60.0}, {0.05, 62.4}, {0.10, 66.0}, {0.15, 69.5}, {0.20, 72.5}};
// feed-forward: the NH whose engines.cfg shaft torque (n1_to_shaft_torque_table x density_on_torque_table x
// RPM_on_TP_torque_table) is the wanted torque; the loop integrator only trims the rest
static const double TQT[11][2] = {{56.6, 0.0231}, {57.4, -0.105}, {58.5, 0.0231}, {61.5, 0.036}, {64.5, 0.0553}, {70, 0.06}, {80, 0.33}, {90, 0.66}, {96, 0.86}, {100, 1.035}, {106, 1.30}};
static const double DNT[4][2] = {{0.000225, 0.1}, {0.00074, 0.75}, {0.0011, 1.10}, {0.002378, 1.1724}};
static double tab2(const double (*tb)[2], int n, double x) {
  if (x <= tb[0][0]) return tb[0][1];
  for (int k = 1; k < n; k++) if (x <= tb[k][0]) return tb[k - 1][1] + (tb[k][1] - tb[k - 1][1]) * (x - tb[k - 1][0]) / (tb[k][0] - tb[k - 1][0]);
  return tb[n - 1][1];
}
// without RPM_on_TP_torque_table (neither simulator applies it: climb, cruise and take-off give the N1 for
// the torque within 0.3 % without it, 1..4 % off with it) and at the corrected N1 (N1 / sqrt(total temperature ratio)) both read
static double n1_ff(double trq) {
  const double d = a_dens.get(), dens = tab2(DNT, 4, d > 0 ? d : 0.002377), f = std::fmax(-4.0, trq) / 100 / dens;
  const double sq = std::sqrt(clamp((S.oat + 273.15) * (1 + 0.2 * S.mach * S.mach) / 288.15, 0.6, 1.3));
  if (f <= TQT[1][1]) return sq * TQT[1][0];
  for (int k = 2; k < 11; k++) if (f <= TQT[k][1]) return sq * (TQT[k - 1][0] + (TQT[k][0] - TQT[k - 1][0]) * (f - TQT[k - 1][1]) / (TQT[k][1] - TQT[k - 1][1]));
  return sq * TQT[10][0];
}
// ---- the MSFS gas generator is no fixed lag.
// Its fuel controller adds ~10.3 pph per % between the commanded and the present N1, and N1 accelerates with ~22 %/s per unit of
// fuel flow over the steady one: 0.69 %/s per % of error at 60 %,
// 0.33 at 76 %, only 0.15 at 92 % (n1_normal_tc 1.0). A command that stops at the wanted N1 therefore creeps in over 5..10 s. The
// FADEC now asks for an acceleration: rate = SPOOL_K x (wanted - present N1) within the schedule spool_up / spool_dn, and sends the
// N1 command that gives this rate (beyond the wanted N1 during a transient, back on it as N1 arrives: no overshoot).
static const double GSP[11][2] = {{50, 1.13}, {54, 0.94}, {58.5, 0.76}, {60.35, 0.69}, {64.6, 0.565}, {71.3, 0.41}, {75.4, 0.336}, {79.8, 0.272}, {83.5, 0.227},
                                  {88.1, 0.183}, {97, 0.12}};
static const double NH_CUTOFF = 108.0;   // % NH, overspeed protection
static const double SPOOL_K = 4.0, SENT_MAX = 108.0, TRQ_J = 0.0625;   // 1/s; highest N1 command in a transient; propeller inertia, % torque per rpm/s
static const double UPS[5][2] = {{66, 20}, {74, 14}, {84, 12}, {92, 11}, {100, 7}}, DNS[3][2] = {{66, 12}, {74, 18}, {100, 18}};   // %/s
// ---- how fast the torque may RISE: steepest 12 % torque per second with a normally moved lever, 25 -> 75 % in 3.3 .. 3.5 s.
// The torque the FADEC asks for follows the lever with TQ_K x (what is missing), at most TQ_UP; a lever moved in one go (more than TQ_E0 .. TQ_E1 %
// missing, remembered for TQ_MEM s) goes up to TQ_SLAM.
// THE place to set the response, both simulators: UPS / DNS / SPOOL_K above only have to be quicker than this.
static const double TQ_K = 1.5, TQ_UP = 11.7, TQ_SLAM = 18.0, TQ_E0 = 45.0, TQ_E1 = 65.0, TQ_MEM = 15.0, TQ_LEAD = 7.0,   // 1/s, %/s, %/s, %, %, s, %
                    TQ_DEAD = 0.30, TQ_SOFT = 0.30;   // s: nothing yet, then the rate comes up. With the lag of the gas generator the torque answers ~0.8 s after the lever
// The fall has its own, quicker law: TD_DEAD s nothing, TD_SOFT s coming in, then TD_K x (what is too much), at most TD_DN (chosen values: 90 % of a
// change done after ~1.7 s for a small one, ~3 s for take-off power to idle). Only with the lever at or above FLIGHT IDLE.
static const double TD_K = 2.0, TD_DN = 36.0, TD_DEAD = 0.15, TD_SOFT = 0.25;   // 1/s, %/s, s, s
extern double tq_ref_rate[2];   // pec.cpp
static double tq_rise(Act &a, double tgt, double gas, bool on, bool np_ctl, bool np_hi, double t) {   // the torque to ask for now
  gas = std::fmax(0.0, gas);
  if (a.tq_ref < 0 || !on) { a.tq_ref = on ? tgt : gas; a.tq_pk = a.tq_wt = a.tq_dt = 0; a.tq_dn = -1; return tgt; }
  if (np_ctl) a.tq_ref = std::fmax(a.tq_ref, std::fmin(gas, tgt));   // the 660 rpm loop has the engine above the lever's torque: go on from there
  if (tgt <= a.tq_ref || (a.tq_dn >= 0 && tgt <= a.tq_dn)) {   // falling or steady; if the lever comes up again: from the torque it has
    a.tq_pk = a.tq_wt = 0;
    const double from = a.tq_dn >= 0 ? a.tq_dn : std::fmin(a.tq_ref, std::fmax(gas, tgt));
    if (np_hi) { a.tq_dn = -1; a.tq_dt = 0; a.tq_ref = std::fmax(tgt, std::fmin(gas, from)); return tgt; }   // the propeller is running past its speed: the power goes at once
    if (from - tgt < 0.1) { a.tq_dn = -1; a.tq_dt = 0; a.tq_ref = tgt; return tgt; }
    a.tq_dt += t;
    a.tq_dn = std::fmax(tgt, from - std::fmin(TD_DN, std::fmax(TD_K * (from - tgt), 0.5)) * clamp((a.tq_dt - TD_DEAD) / TD_SOFT, 0.0, 1.0) * t);
    return a.tq_ref = a.tq_dn;
  }
  a.tq_dn = -1; a.tq_dt = 0;
  if (a.tq_wt <= TQ_DEAD) a.tq_ref = std::fmax(a.tq_ref, std::fmin(gas, tgt));   // LAG: starts from the torque it has (the target may still be small in the first frames)
  const double e = tgt - a.tq_ref;
  a.tq_pk = std::fmax(e, a.tq_pk * std::exp(-t / TQ_MEM));
  const double top = TQ_UP + (TQ_SLAM - TQ_UP) * clamp((a.tq_pk - TQ_E0) / (TQ_E1 - TQ_E0), 0.0, 1.0);
  a.tq_wt += t;
  const double next = a.tq_ref + std::fmin(top, std::fmax(TQ_K * e, 0.5)) * clamp((a.tq_wt - TQ_DEAD) / TQ_SOFT, 0.0, 1.0) * t;
  a.tq_ref = std::fmin(tgt, a.np_held ? std::fmin(next, std::fmax(a.tq_ref, gas + TQ_LEAD)) : next);   // held back by the propeller speed: it waits, no jump afterwards
  return a.tq_ref;
}
static Act AC[2];
static double sl_cov[2] = {0, 0}, sl_cov_t[2] = {0, 0}, sl_age[2] = {0, 0}, sl_pl[2] = {0, 0}; static Mdl sl_md[2]; static bool sl_gnd;
static const double SL_N1 = 72.0, SL_BLADE = 4.0, SL_AGE = 45.0;   // N1 and blade the propeller comes up with, longest time (s)
static bool sl_up(int i) { return sl_cov[i] >= 1 && S.on_ground && ER[i].comb && sl_np[i] > 400 && ER[i].np + 2.5 * std::fmax(0.0, AC[i].dnp) < 0.96 * sl_np[i]; }
static void sl_cover(int i, double t) {
  if (sl_cov[i] <= 0) return;
  Mdl &m = MD[i]; const Mdl &s = sl_md[i]; const EngRaw &r = ER[i];
  const bool there = (sl_np[i] <= 400 || std::fabs(r.np - sl_np[i]) < 0.05 * sl_np[i]) && std::fabs(r.nh - sl_n1[i]) < 4;
  const bool past = sl_gnd && sl_np[i] < 620 && r.np >= sl_np[i] && r.nh > sl_n1[i] - 4;   // saved while the engine was still running up: it goes on from there
  sl_cov_t[i] = there || past ? sl_cov_t[i] + t : 0; sl_age[i] += t;
  if (!m.lit || (S.on_ground != sl_gnd && sl_age[i] > 1) || EC[i].start_req) { sl_cov[i] = 0; return; }
  if (sl_cov[i] < 1 || sl_cov_t[i] > 1.0 || sl_age[i] > SL_AGE || std::fabs(PW.pl[i] - sl_pl[i]) > 0.03) sl_cov[i] = std::fmax(0.0, sl_cov[i] - t / 2.0);
  const double w = sl_cov[i];
  m.nh += (s.nh - m.nh) * w; m.np += (s.np - m.np) * w; m.trq += (s.trq - m.trq) * w; m.itt += (s.itt - m.itt) * w; m.ff += (s.ff - m.ff) * w;
}
#ifdef DH8_MSFS2020
// MSFS 2020 takes neither the commanded-N1 override nor TURB ENG N1 LOSS, so the FADEC drives the MSFS
// throttle itself and the crew's power lever is L:DH8D_PL_LEVERn (fadec.cpp pl_get, dh8d-fs/thrcal.cpp). The 2020 throttle law, read
// back as TURB ENG THROTTLE COMMANDED N1, is idle + (100 - idle) x throttle, idle = low_idle_n1 with the ground idle select and
// high_idle_n1 with the flight one (e.g. 70 + 30 x 0.839 = 95.2; high_n1 does not enter), and
// N1 follows it with the spool lag. While the FADEC governs in the flight range the throttle is set so the law gives the N1
// the torque loop sends (a.sent): a per-frame correction on the law read-back (0.6 x error / law slope; the law answers in
// the next frame), clamped to FLT IDLE 0.20 (below it MSFS puts the blade in beta) .. 1.0, and the torque trim does not
// integrate past an actuator at a stop (a.act_hi / act_lo, drive()). Elsewhere (ground beta / DISC / reverse, start, feathered,
// ECU fault = reversionary) the MSFS throttle follows the power lever, so MSFS beta and reverse thrust work.
// Logged once per engine: the throttle read back is not the one written (the sim does not take the actuator), the law
// read-back does not follow the throttle, the N1 stays off the law.
static const double LOW_IDLE20 = 56.5, HIGH_IDLE20 = 42.0;   // engines.cfg low_idle_n1 / high_idle_n1 (tools/port2020 sets 42). 56.5 as in 2024 (58.5 would leave +2.6 % torque at FLT IDLE in the air: 180 -> 131 kt would take 29 s, not 24)
static const double ACT_LO = PL_FI + 0.001;   // exactly 0.20 already counts as the MSFS beta range (see fi_slow below; recorded in MSFS 2024, not in 2020)
static AV a_thrA[2] = {{"GENERAL ENG THROTTLE LEVER POSITION", "percent over 100", 1}, {"GENERAL ENG THROTTLE LEVER POSITION", "percent over 100", 2}};
// Reverse: with a negative throttle MSFS 2020 only turns the blade, the gas generator stays near idle (sim, parked at MAX REV: N1 70, torque 7 %, Np 470,
// -1060 lbf per engine). So the lever first turns the blade as MSFS does it (10 deg/s); once it is there and the lever rests, the module holds that blade
// and the throttle is free to give the N1 the torque loop asks for (35 % at MAX REV).
static double rev_blade(double pl) { return 0.5 - 17.5 * clamp(-pl / 0.20, 0.0, 1.0); }   // engines.cfg: DISC 0.5 .. minimum_reverse_beta -17 deg
static void act2020(int i, bool gov, bool fth, double t) {
  static int lv_pas = lv("DH8D_ENG_MSFS_NATIVE");   // 2 = hands off the MSFS engine (sim test)
  Act &a = AC[i];
  const EngRaw &r = ER[i];
  const double rb = a_thrA[i].get(), law = a_tcn1[i].get();
  const bool act = gov && PW.zone[i] >= Z_FLIGHT && !fth;
  double w;
  const double plr = pl_shape(pl_get(i));
  bool rev = gov && !fth && S.on_ground && PW.zone[i] == Z_REV && plr < -0.02;
  if (!rev) a.rv_s = 0;
  else if (a.rv_s == 0) { a.rv_s = ((r.nh > 69.0 && r.np > 800) || (a_vbz.get() > 65 && r.np > 900)) && a_pbeta[i].get() > 3.0 ? 1 : 2; a.rv_w = 0; }
  if (a.rv_s == 1) { a.rv_w += t; if ((r.nh < 67.0 && r.np < 900) || a.rv_w > 4.5) a.rv_s = 2; else rev = false; }
  if (std::fabs(plr - a.rv_pl) > 0.006) { a.rv_pl = plr; a.rv_t = 0; } else a.rv_t += t;
  if (!rev) a.rev20 = false;
  else if (!a.rev20) {   
    // Slow propeller: hold the blade from flat pitch on, so that the power comes with it (no sag). Fast propeller (rejected take-off): the quick way first.
    const double b = a_pbeta[i].get(), to = rev_blade(plr);
    a.rev20 = (b < 3.0 && r.np < 800) || (b < to + 1.5 && a.rv_t > 0.15);
  }
  if (act) {
    const double slope = std::fmax(10.0, 100.0 - (S.on_ground ? LOW_IDLE20 : HIGH_IDLE20));   // law N1 per unit throttle
    if (!a.act_on) { a.athr = clamp(rb, ACT_LO, 1.0); a.act_on = true; a.law_t = a.n1l_t = 0; a.law_o = 0; }
    const bool has_law = law > 1;
    const double err = a.sent - (has_law ? law : r.nh);   // + = the law (N1) short of the command
    // the throttle that gives the command straight from the law (the 0.05 per frame correction would need ~0.3 s for a power
    // step); law_o = what the law read-back is off that formula
    if (has_law) {
      a.law_o += (clamp(law - (100.0 - slope + slope * rb), -30.0, 30.0) - a.law_o) * std::fmin(1.0, t / 0.15);
      a.athr = clamp((a.sent - a.law_o - (100.0 - slope)) / slope, ACT_LO, 1.0);
    } else a.athr = clamp(a.athr + clamp(err / slope, -0.05, 0.05) * std::fmin(1.0, t), ACT_LO, 1.0);
    a.act_hi = a.athr >= 1.0 - 1e-6 && err > 0.3;
    a.act_lo = a.athr <= ACT_LO + 1e-6 && err < -0.3;
    w = a.athr;
    a.law_t = has_law && std::fabs(err) > 2.0 && !a.act_hi && !a.act_lo ? a.law_t + t : 0;
    if (a.law_t > 3.0 && !a.law_log) {
      a.law_log = true;
      dh8::log("dh8d: engine %d FADEC (MSFS 2020): the throttle law does not follow the FADEC throttle (law N1 %.1f, wanted %.1f, "
                "throttle %.3f read %.3f, 3 s) - torque governing off the schedule", i + 1, law, a.sent, a.athr, rb);
    }
    a.n1l_t = has_law && std::fabs(a.dnh) < 0.3 && std::fabs(r.nh - law) > 3.0 ? a.n1l_t + t : 0;
    if (a.n1l_t > 10 && !a.n1l_log) {
      a.n1l_log = true;
      dh8::log("dh8d: engine %d FADEC (MSFS 2020): N1 %.1f settles off the throttle law %.1f (throttle %.3f, 10 s)", i + 1, r.nh, law, a.athr);
    }
  } else if (a.rev20) {
    const double slope = 100.0 - LOW_IDLE20;
    if (!a.act_on) { a.athr = clamp(a.gb_add, 0.0, 0.20); a.act_on = true; a.law_o = 0; a.law_t = a.n1l_t = 0; }
    const double lead = clamp(1.2 * (a.sent - r.nh), 0.0, 12.0);   // the MSFS gas generator creeps up to its law: lead while it is short
    const double over = clamp(0.05 * (r.np - 1015.0), 0.0, 8.0);   // less fuel above 1020 rpm: the blade of a part reverse takes little power
    a.athr = clamp(clamp((a.sent + lead - over - LOW_IDLE20) / slope, 0.0, 0.80), a.athr - 1.0 * t, a.athr + 0.6 * t);
    a.act_hi = a.act_lo = false;
    a.gb_add = std::fmin(a.athr, 0.15);   // the levers go back to DISC: the ground idle loop goes on from here
    w = a.athr;
  } else {
    a.act_on = a.act_hi = a.act_lo = false; a.law_t = a.n1l_t = 0;
    w = a.rv_s == 1 ? 0.0 : pl_shape(pl_get(i));   // the DISC detent: an axis resting at 0.024 must not add idle N1
    // the ground idle of MSFS 2020 (N1 58.5) holds only 590 rpm at DISC. While the trim has the blade the throttle moves nothing but
    // the N1 law: it adds the N1 the 660 rpm loop asks for. Above 660 the loop is at its floor and nothing is added.
    const bool up = sl_up(i), gb = gov && (a.dz_on || a.unf || up) && !fth && S.on_ground && (PW.zone[i] == Z_DISC || PW.zone[i] == Z_BETA);
    // Same for the ground idle with the propeller feathered (after a start, levers at START & FEATHER): the FADEC asks for NH 64.5, the simulator alone
    // stops at its low idle of 56.5. The blade stays feathered whatever the throttle says.
    const bool gf = gov && fth && S.on_ground && w < ACT_LO;
    const double add = gb || gf ? clamp((a.sent - LOW_IDLE20) / (100.0 - LOW_IDLE20) - std::fmax(0.0, w), 0.0, gf || a.unf || r.np < 600 ? 0.195 : 0.15) : 0.0;
    a.gb_add += clamp(add - a.gb_add, -0.10 * t, (up ? 0.40 : gf ? 0.10 : 0.05) * t);
    if (!gb && !gf && a.gb_add < 0.001) a.gb_add = 0;
    w += a.gb_add;
  }
  a.rb_t = a.athr_w > -5 && std::fabs(rb - a.athr_w) > 0.02 ? a.rb_t + t : 0;   // read-back of the last write
  if (a.rb_t > 2.0 && !a.rb_log) {
    a.rb_log = true;
    dh8::log("dh8d: engine %d FADEC (MSFS 2020): the simulator does not take the FADEC throttle (wrote %.3f, reads %.3f for 2 s, PL %.3f) "
              "- no torque governing", i + 1, a.athr_w, rb, pl_get(i));
  }
  if (lvg(lv_pas) > 1.5) return;
  if (std::fabs(w - a.athr_w) > 0.0005 || std::fabs(rb - w) > 0.002) { a_thrA[i].set(w); a.athr_w = w; }
}
#endif
static void drive(int i, bool fuel, bool crank, bool ign, bool fth_b, double t) {
  // fth_b = the blades are driven to feather; fth = the FADEC knows it and holds idle. A propeller that feathers by itself
  // (L:DH8D_FAIL_PROP_FTHRn) keeps the power of its lever: its torque rises (torque target: fadec.cpp).
  const bool fth = fth_b && !PW.unsched[i];
  Act &a = AC[i];
  EngCtl &c = EC[i];
  const EngRaw &r = ER[i];
  // ---- FADEC power management: commanded N1 while the engine runs on its own (start complete)
  a.run_t = (r.comb && fuel && !crank && r.nh > (a.run_t > 2.0 ? 45.0 : CMD_GB - 6)) ? a.run_t + t : 0;
  const bool gov = a.run_t > 2.0 && !PW.ecu_fault[i];
  a.ovr_t -= t;
  if (gov) {
    const int z = PW.zone[i];
    const bool beta = (z == Z_DISC || z == Z_BETA) && S.on_ground;
    const double floor_n1 = !S.on_ground ? fi_ff() : (beta && !fth) ? CMD_GB : CMD_GI;
    // in flight the MSFS gas generator settles ~3 % above a command near idle (its fuel controller): the command may go
    // well below the N1 that is wanted
    const double floor_sent = S.on_ground ? floor_n1 : 40.0;
    double tgt_l = PW.trq_tgt[i] < 0 ? 0 : PW.trq_tgt[i];   // of the lever; tgt = what is asked for now (tq_rise)
    // Np loop base: in ground beta the NH that holds 660 at the blade the lever sets; elsewhere on the ground FLT IDLE's
    const double base_np = !S.on_ground ? floor_n1 : beta ? tab2(GBF, 5, PW.pl[i]) : GBF[4][1];
    const double nt = PW.np_tgt[i];
    const bool flt = nt > 0 && !beta && !fth;
    if (!flt || std::fabs(nt - a.nt_prev) > 30) a.np_gov = false;
    a.nt_prev = nt;
    if (flt && std::fabs(r.np - nt) < 30) a.np_gov = true;
    {
      const double d = a.nh_prev >= 0 && t > 0 ? (r.nh - a.nh_prev) / t : 0;
      a.nh_prev = r.nh;
      a.dnh += (d - a.dnh) * std::fmin(1.0, t / 0.3);
      const double dp = a.np_prev >= 0 && t > 0 ? (r.np - a.np_prev) / t : 0;
      a.np_prev = r.np;
      a.dnp += (clamp(dp, -600.0, 600.0) - a.dnp) * std::fmin(1.0, t / 0.12);
    }
    const bool settled = std::fabs(a.dnh) < 0.6;
    if (!a.ovr_on) { a.cmd = clamp(r.nh, floor_n1, NH_CMD_MAX); a.itg = a.cmd - base_np; a.itq = 0; a.sent = a.cmd; a.n1_l = r.nh; a.n1i = 0; a.sp_r = 0; a.ofs_ok = false; }
    // the torque of the gas generator = the shaft reading + the part that speeds the propeller up. What the torque table
    // is off (calibration, inlet Mach, an N1 that settles off its command) shows at once as an N1 offset: it is learned whenever
    // there is torque to read, slowly while N1 moves fast; the wanted N1 follows from it without waiting for the engine to settle.
    const double tq_acc = trq_fast[i] ? 0.0 : TRQ_J * a.dnp;   // ENG TORQUE is the torque of the gas generator itself
    const double tq_gas = r.trq + tq_acc, sh_gas = r.shaft + tq_acc;   // of the gauge (what the lever asks for), of the shaft (what N1 gives)
    const double go_p = a.tq_go;
    // the idling propeller of the real aircraft brakes (blade-element estimate: about -240 lbf per engine without shaft torque
    // at 1020 rpm and 160 kt); the MSFS propeller turns every bit of shaft torque into thrust at ~80 % efficiency and has no such drag. At
    // flight idle the shaft therefore goes far below zero (eng_law.h prop_idle; -1 % at 110 KIAS, so that the flare does not drop through); the crew reads 0.3 %.
    // in reverse the lever asks for torque and nothing else holds the propeller speed (sim without this: 1080.. 1230 rpm, hunting). From 1025 rpm on (looked
    // 0.6 s ahead) the torque asked for goes down, at 1095 rpm to 40 %; the blade angle of -17 deg (engines.cfg) takes the 35 % at about 1020 rpm.
    if (z == Z_REV && S.on_ground && tgt_l > 0) tgt_l *= clamp(1.0 - 0.6 * (r.np + 0.6 * a.dnp - 1025.0) / 70.0, 0.4, 1.0);
    const double tgt_r = tq_rise(a, tgt_l, tq_gas, z >= Z_FLIGHT && !fth && a.ovr_on, a.np_ctl, nt > 0 && r.np + 0.5 * a.dnp > nt + 8, t);
    a.tq_go = a.tq_ref < 0 ? -1 : a.tq_wt > 0 ? a.tq_ref : std::fmax(a.tq_ref, tq_gas);   // for the governor: in steady state the torque the engine really has, if it is more
    const double tgt = fth ? tgt_r : trq_shaft(i, tgt_r);   // from here on shaft torque
    tq_ref_rate[i] = z >= Z_FLIGHT && !fth && go_p >= 0 && t > 0 ? clamp((a.tq_go - go_p) / t, 0.0, 25.0) : 0.0;   // for the propeller governor (pec.cpp)
    a.n1_l += (r.nh - a.n1_l) * std::fmin(1.0, t / (trq_fast[i] ? 0.1 : 0.3));   // the torque reading is ~0.1 s (slow one: 0.3 s and more) behind N1
    if (sh_gas > 9 && r.shaft > 6 && !fth) {
      const double o = clamp(a.n1_l - n1_ff(sh_gas), -12.0, 20.0);   // a weak engine at FL250 needs 14
      if (!a.ofs_ok) { a.ofs = o; a.ofs_ok = true; }
      if (a.tq_dn < 0) a.ofs += (o - a.ofs) * std::fmin(1.0, t / (0.7 + 1.2 * std::fabs(a.dnh)));   // not learned while the power is being taken back (N1 and torque are apart then)
    }
    // two loops, high-selected: Np >= 660 on the ground (ground beta, and underspeed at FLT IDLE) and the torque schedule
    // (flight range, reverse). The loop in control integrates only while the MSFS engine has caught up with the command
    // (spool lag = no wind-up) and the command is not saturated in the error direction. A parked Np loop is held between a
    // little below the current command and the selected command; a parked torque trim bleeds off (its feed-forward
    // jumps with the lever, so a tracked offset would add a step on top).
    // the blades need ~10 s
    // from 86 deg to flat and the propeller hardly speeds up meanwhile; the Np loop would wind up on that error (NH 71) and fling the
    // flat propeller past 660. Until Np first comes near 660 the loop therefore sees at most 60 rpm of error (a controlled
    // climb) and does not integrate.
    // on the overspeed governor (PEC fault) the propeller of the idling engine falls to about 525 rpm on the ground, below what the AC generator needs
    const double np_g = PW.prop_ovspd[i] && S.on_ground ? 525.0 : NP_GBETA;
    if (fth_b && S.on_ground) { a.unf = true; a.unf_t = 0; }
    else if (a.unf) { a.unf_t += t; if (!S.on_ground || r.np > np_g - 25 || a.unf_t > 45) a.unf = false; }
    const bool unf = a.unf && !fth_b;
    const double e_np = unf ? std::fmin(60.0, np_g - r.np) : np_g - r.np, e_tq = tgt - sh_gas;
    // a propeller that falls (lever coming up from DISC) needs the power before it is below 660: up to 0.8 s of its rate ahead (within 60 rpm of it)
    const double np_fall = S.on_ground && !fth && !unf && PW.zone[i] != Z_DISC && PW.zone[i] != Z_REV ? clamp(-0.8 * a.dnp, 0.0, 200.0) * clamp((e_np + 60) / 60, 0.0, 1.0) : 0.0;
    const double p_np = 0.025 * (e_np + np_fall), ff = std::fmax(n1_ff(tgt), S.on_ground ? floor_n1 : fi_ff());
#ifdef DH8_MSFS2020
    static const double N20_I = -1.0;
#else
    static const double N20_I = 0.0;
#endif
    static const double N20_T = 1.5;
    const bool np_soon = S.on_ground && !fth && !unf && PW.zone[i] != Z_DISC && PW.zone[i] != Z_REV && S.ias < 40 && a.dnp < -40 && r.np + N20_T * a.dnp < np_g;
    if (np_soon) a.itg = std::fmax(a.itg, N20_I);
    const double hiw = a.ofs_ok ? clamp((tgt - 5.0) / 5.0, 0.0, 1.0) : 0.0;   // flight idle keeps its own trim (the table is flat there)
    const bool np_on = S.on_ground && !fth_b && (beta || np_soon || r.np < np_g + 60), tq_on = !beta && !fth;   // Np loop = underspeed only
#ifdef DH8_MSFS2020
    const double unf_n1 = unf ? 3.5 : 0.0;   // MSFS 2020: ground idle NH 65 while the propeller comes up (61.5 is not enough there)
#else
    const double unf_n1 = 0.0;
#endif
    const double w_np = base_np + a.itg + p_np + unf_n1, w_tq = ff + hiw * a.ofs + (1.0 - hiw) * (a.itq + 0.04 * e_tq);
    int sel = 0;                                                                        // 0 idle (feathered), 1 Np, 2 torque
    if (np_on && (!tq_on || w_np >= w_tq)) sel = 1;
    else if (tq_on) sel = 2;
    a.np_ctl = sel == 1;
    const double raw = sel == 1 ? w_np : sel == 2 ? w_tq : floor_n1;
    // the ground Np loop never asks for more than taxi power: a prop that does not turn (or a lost Np signal) must not run
    // the gas generator to its limit
    const double top = sel == 1 ? std::fmin(nh_cmd_max(i), base_np + NP_LOOP_SPAN) : nh_cmd_max(i);
    const double want = clamp(raw, floor_n1, top);
    static const double NP_LEAD = 0.5, OVS_0 = 15.0, OVS_1 = 40.0;   // 30 / 60
    const bool pg = PW.np_tgt[i] > 0 && !beta && !fth;
    const double ovs = pg ? r.np - PW.np_tgt[i] : 0, ovp = pg ? ovs + NP_LEAD * std::fmax(0.0, a.dnp) : 0;
    const double hold_up = clamp(1.0 - (ovp - OVS_0) / OVS_1, 0.0, 1.0);
    // the Np loop knows
    // from the lever how much N1 the coarser blade needs, but the gas generator follows a plain command of that N1
    // with a 1.5 s lag at idle. While N1 is well short of the wanted one the Np loop uses the acceleration law too.
    if (sel != 1 || unf || fth || !S.on_ground) a.np_lead = false;
    else if (!a.np_lead) a.np_lead = want - r.nh > 1.2;
    else a.np_lead = want - r.nh > 0.3;
    const bool fast = (sel == 2 && PW.zone[i] >= Z_FLIGHT) || a.np_lead;    // torque governing in the flight range: the spool law
    const double hold_lv = clamp(1.0 - (ovs - 90.0) / 40.0, 0.0, 1.0);
    const double up = 7.0 * t * hold_lv, dn = 6.0 * t;   // elsewhere: plain command rate
#ifdef DH8_MSFS2020
    const bool a_hi = a.act_hi, a_lo = a.act_lo;   // the MSFS 2020 throttle actuator at a stop (last frame)
#else
    const bool a_hi = false, a_lo = false;
#endif
    const bool sat_up = raw > top || (!fast && want - a.cmd > up) || a_hi, sat_dn = raw < floor_n1 || (!fast && want - a.cmd < -dn) || a_lo;
    const bool caught = std::fabs(a.cmd - r.nh) < 2.5;
    if (unf && sel == 1) a.itg = lag(a.itg, 0, 2.0, t);
    else if (sel == 1 && caught && !sl_up(i) && !((e_np > 0 && sat_up) || (e_np < 0 && sat_dn))) a.itg += 0.015 * e_np * t;
    if (sel == 2 && hiw < 0.5 && (settled || std::fabs(a.cmd - r.nh) < 0.8) && !((e_tq > 0 && sat_up) || (e_tq < 0 && sat_dn))) a.itq += 0.12 * e_tq * t;
    auto hold = [](double v, double lo, double hi) { return v < lo ? (lo < hi ? lo : hi) : v > hi ? hi : v; };
    if (sel != 1) a.itg = hold(a.itg, a.cmd - 6.0 - base_np, want - base_np - p_np);
    if (sel != 2 || hiw >= 0.5) a.itq *= std::exp(-t / 4);   // parked torque trim bleeds off (the command itself is rate-limited: no step)
    a.itg = clamp(a.itg, -8.0, 30.0);
    a.itq = clamp(a.itq, -15.0, 15.0);
    if (fast) a.cmd = want;
    else { a.cmd += clamp(want - a.cmd, -dn, up); if (ovs > 130) a.cmd = std::fmax(floor_n1, a.cmd - 0.05 * (ovs - 130) * t); }
    if (!a.ovr_on || a.ovr_t <= 0) { a_ovr[i].set(1); a.ovr_on = true; a.ovr_t = 1.0; }
    {
      const double g = tab2(GSP, 11, r.nh), m = g * clamp(a.sent - r.nh, -60.0, 60.0);
      a.sp_r += (m - a.sp_r) * std::fmin(1.0, t / 0.3);
      if (a.tq_dn < 0 && std::fabs(a.sp_r) > 1.5 && a.dnh * a.sp_r > 0 && r.nh > 62 && a.sent > floor_n1 + 0.5) a.sp_f += (clamp(a.dnh / a.sp_r, 0.3, 4.0) - a.sp_f) * std::fmin(1.0, t / 0.8);
      const double e = a.cmd - r.nh;
      if (fast) {
        const double lim_up = 7.0 * hold_lv + std::fmax(0.0, tab2(UPS, 5, r.nh) - 7.0) * hold_up;   // never below 7 %/s for the prediction
        double rate = clamp(SPOOL_K * e, -tab2(DNS, 3, r.nh), lim_up);
        // standing or rolling slowly the blades are stalled above ~25 deg: they take only ~1.5 % torque per degree, the governor needs a long
        // blade travel and Np runs away with a fast power step (sim: 1013 -> 1116 rpm at 1.9 %/s N1). There the FADEC feeds the
        // power in by the predicted Np (LS_LEAD ahead): full rate up to +LS_0, none at +LS_1, off again beyond. Fades out 50..90 KIAS.
        static const double LS_LEAD = 0.6, LS_0 = 30.0, LS_1 = 75.0, LS_UP = 16.0, LS_DN = 0.12;   // 0.8 s, 60, 125: the last help, after the governor (pec.cpp)
        bool held = pg && hold_up < 0.99;
        const double ls = pg && S.on_ground ? clamp((90.0 - S.ias) / 40.0, 0.0, 1.0) : 0.0;
        if (ls > 0) {
          const double ovl = ovs + LS_LEAD * a.dnp;
          const double r_ls = ovl > LS_1 ? -LS_DN * (ovl - LS_1) : LS_UP * clamp((LS_1 - ovl) / (LS_1 - LS_0), 0.0, 1.0);
          if (rate > r_ls) rate += (std::fmax(r_ls, -8.0) - rate) * ls;
          held = held || r_ls < 0.99 * LS_UP;
        }
        if (ovs > 110) rate = std::fmin(rate, -0.1 * (ovs - 110));
        a.np_held = held;
        // at FLT IDLE n1i goes to its limit (MSFS settles above the command there); kept through a go-around it would leave the torque 2 % short
        // for 20 s. While the torque is being brought up it fades out and starts again from there.
        if (!S.on_ground && a.tq_ref >= 0 && a.tq_ref < tgt_l - 1.0) a.n1i *= std::exp(-t / 0.5);
        else if (std::fabs(e) < 1.5 && !a_hi && !a_lo) a.n1i = clamp(a.n1i + 0.8 * e * t, -8.0, 8.0);
        a.sent = clamp(r.nh + rate / (g * a.sp_f) + a.n1i, floor_sent, SENT_MAX);
      } else { a.np_held = false; a.n1i *= std::exp(-t / 2); a.sent = clamp(a.cmd, floor_n1, nh_cmd_max(i)); }
    }
    if (sl_up(i) && a_pbeta[i].get() < 25) a.sent = std::fmax(a.sent, SL_N1);   // a saved state: the propeller comes up; not with a coarse blade, that would pull the aircraft
    a_cn1[i].set(a.sent);
    // an MSFS that does not take the commanded N1 (the MSFS 2020 SDK has no COMMANDED N1 OVERRIDE ACTIVE: the engine
    // would then stay on the engines.cfg throttle law and nothing governs the torque) is logged once per engine, for the sim
    // check: the N1 settled more than 3 % off the command with the torque more than
    // 3 % off the schedule, for 10 s. (An engine at its own limit with N1 settling off the command looks the same - the line
    // says both.)
    a.lost_t = sel == 2 && settled && std::fabs(a.cmd - r.nh) > 3.0 && std::fabs(e_tq) > 3.0 ? a.lost_t + t : 0;
    if (a.lost_t > 10 && !a.lost_log) {
      a.lost_log = true;
      dh8::log("dh8d: engine %d FADEC: MSFS does not follow the commanded N1 (cmd %.1f, N1 %.1f, TRQ %.1f for %.1f, PL %.3f, "
                "10 s) - no torque governing (engines.cfg throttle law), or the engine at its own limit", i + 1, a.cmd, r.nh, r.shaft, tgt, PW.pl[i]);
    }
  } else {
    a.tq_ref = -1; a.np_ctl = false; a.itg = 0; a.nh_prev = -1; a.dnh = 0; a.lost_t = 0; a.np_gov = false; a.np_prev = -1; a.dnp = 0;
    // not governing (start, shut-down, ECU fault) - and an override left by a saved flight - is released
    if (a.ovr_on || (a.ovr_t <= 0 && a_ovr[i].get() > 0.5)) {
      a_ovr[i].set(0);
      if (a.ovr_on) dh8::log("dh8d: engine %d FADEC power management off (%s)", i + 1, PW.ecu_fault[i] ? "ECU fault: throttle law" : "not running");
      a.ovr_on = false;
    }
    if (a.ovr_t <= 0) a.ovr_t = 1.0;
  }
#ifdef DH8_MSFS2020
  act2020(i, gov, fth, t);   // the MSFS 2020 throttle = FADEC actuator / power lever pass-through
#endif
  // fuel valve + idle select, fuel pump (MSFS fuel pressure) while fuel is wanted or the engine cranks
  cond_to_msfs(i, fuel);
  pump_to_msfs(i, fuel || crank);
  // igniters
  a.ign_t -= t;
  const double w = ign ? 2 : 0;
  if (w != a.k_ign || (a.ign_t <= 0 && std::fabs(a_ign_ex1[i].get() - w) > 0.5)) {
    kev(i ? "TURBINE_IGNITION_SWITCH_SET2" : "TURBINE_IGNITION_SWITCH_SET1", w); a.k_ign = w; a.ign_t = 1.0;
  }
  // starter: held while the FADEC start runs; a starter MSFS holds that we did not ask for (flight load) is released
  const char *se[2] = {"SET_STARTER1_HELD", "SET_STARTER2_HELD"}, *sx[2] = {"STARTER1_SET", "STARTER2_SET"};
  if (crank && c.k_start != 1) { kev(se[i], 1); c.k_start = 1; }
  if (!crank && c.k_start != 0) { kev(sx[i], 0); kev(se[i], 0); c.k_start = 0; }
  a.st_t -= t;
  if (!crank && EA[i].starter.get() > 0.5 && a.st_t <= 0) { kev(se[i], 0); kev(sx[i], 0); a.st_t = 1.0; }
  // PCU feather
  a.bf_t -= t;
  // rolling out after a landing with the lever on its way down: the governor below takes the blade before the lever reaches FLT IDLE, because
  // MSFS drops the blade by itself there (sim log: 17.8 -> 15.6 deg and Np 1028, +105 rpm/s, before the DISC part had begun)
  { const double d = a.pl_p >= 0 && t > 0 ? (PW.pl[i] - a.pl_p) / t : 0; a.pl_p = PW.pl[i];
    a.ldg_t = (S.on_ground || PW.fi_bounce) && PW.zone[i] == Z_FLIGHT && PW.pl[i] < 0.45 && d < -0.15 && a_vbz.get() > 40 && r.np > (PW.rdc_np_ldg ? 800 : 900) ? 0.4 : std::fmax(0.0, a.ldg_t - t); }
  // not only on the ground. In a bounce the wheels
  // are off again with the levers at DISC; a blade let go there would go flat with the lever (1 s in the air: Np 1372, red). Airborne PW.zone
  // is held at FLIGHT (beta light, gate), so the lever itself counts; 0.02 below FLT IDLE, or an axis resting at 0.19 would switch this in cruise.
  const bool low = S.on_ground ? PW.zone[i] == Z_DISC || PW.zone[i] == Z_BETA : PW.pl[i] > -0.01 && PW.pl[i] < PL_FI - (a.dz_on ? 0.005 : 0.02);
  // rolling out with the levers at FLT IDLE: the governor has the blade from the touchdown on, not only two frames after the lever leaves the gate (MSFS
  // drops the blade in them: Np 1025 .. 1032, yellow digits). Its lower stop there is the MSFS one (14 deg).
  // the reduced Np landing mode goes on after the touchdown (pec.cpp): the same from its 850 rpm. RDN on = the levers have left FLT IDLE
  // after such a landing, until they are back there (kept through a bounce); t = time at DISC: our Np then follows np_rdc().
  const bool rdc = PW.rdc_np_ldg && S.on_ground;
  if (S.on_ground && PW.zone[i] < Z_FLIGHT) { if (!RDN[i].on && (PW.rdc_np_ldg || RDN[i].was)) { RDN[i].on = true; RDN[i].t = 0; } }
  else if (RDN[i].on && PW.pl[i] >= PL_FI) RDN[i].on = false;
  RDN[i].was = PW.rdc_np_ldg;
  if (RDN[i].on && S.on_ground) RDN[i].t += t * clamp((PL_FI - PW.pl[i]) / (0.6 * PL_FI), 0.0, 1.0);
  const bool roll = (S.on_ground || PW.fi_bounce) && PW.zone[i] == Z_FLIGHT && PW.pl[i] < PL_FI + 0.02 && a_vbz.get() > 40 && r.np > (rdc ? (a.dz_on ? 700 : 800) : a.dz_on ? 850 : 900);
  // the same standing
  // or taxiing. With its throttle at 0.20 MSFS leaves the governor and runs the blade to 14 deg with beta_range_prop_pitch_rate (torque and Np give
  // ~23 -> 14 deg in 0.8 s from the first frame on), while the gas generator needs 1.5 s to come down to what a 14 deg blade takes at 1020 rpm. The
  // governor below has the blade until the propeller speed falls by itself, at the speed of the condition lever.
  const double np_t = PW.np_tgt[i];
  const bool fi_slow = S.on_ground && PW.zone[i] == Z_FLIGHT && PW.pl[i] < PL_FI + 0.02 && a_vbz.get() <= 40 && np_t > 0 && r.np > np_t - (a.dz_on ? 120 : 60);
#ifdef DH8_MSFS2020
  const bool rvw = a.rv_s == 1;   // reverse waits at DISC (act2020)
#else
  const bool rvw = false;
#endif
  const bool dz = !fth_b && (low || rvw || roll || fi_slow || (a.ldg_t > 0 && PW.zone[i] == Z_FLIGHT)) && r.comb && !PW.ecu_fault[i] && r.np > 300;
  // from the condition lever to 670 rpm the two real propellers took 20 and 22.5 s (first 8 s nearly flat at 210-250 rpm);
  // the MSFS blade alone (5 deg/s) needs 16 s. The forced blade angle is led down at UNF_RATE.
  static const double UNF_RATE = 5.0;
  if (fth_b && S.on_ground) a.uf_b = 86.0;
  else if (fth_b || !S.on_ground || PW.pl[i] > 0.05) a.uf_b = 0;
  else {
#ifdef DH8_MSFS2020
    // With a flat blade MSFS 2020 lets the propeller gain only 9.5 rpm per second, whatever the gas generator gives (48 s to 650 rpm); at 4 deg it climbs
    // with 40 .. 60 rpm/s. The blade therefore waits there until Np is near 660. The two real ones took 20 and 22.5 s.
    static const double UF_HOLD = 4.0, UF_NP = 640.0, UF_WAIT = 20.0;
    if (a.uf_b > UF_HOLD) a.uf_h = UF_WAIT;
    if (a.uf_b > 0 && a.uf_b <= UF_HOLD + 0.01 && r.np < UF_NP && a.uf_h > 0) a.uf_h -= t;
    else a.uf_b = std::fmax(a.uf_b > UF_HOLD ? UF_HOLD : 0.0, a.uf_b - UNF_RATE * t);
#else
    a.uf_b = std::fmax(0.0, a.uf_b - UNF_RATE * t);
#endif
  }
  a.uf_t = a.uf_b > 0.5 ? 25.0 : std::fmax(0.0, a.uf_t - t);   // for 25 s after it: Np back to 660 with a quicker blade (real 4-6 s)
  if (sl_hold[i] > 0 || sl_up(i)) {           // a saved state: the blade is where it was until the propeller turns as fast as then, on the ground where it comes up quickest
    sl_hold[i] -= t;
    a_bfp[i].set((sl_up(i) && r.np < 620 ? SL_BLADE : sl_beta[i]) * 3.14159265358979 / 180.0); a_bfa[i].set(1); a.bf_on = true; a.bf_t = 1.0; a.dz_on = false;
  } else if (fth_b) {
    if (!a.bf_on || a.bf_t <= 0 || a.dz_on) { a_bfp[i].set(BETA_FEATHER_RAD); a_bfa[i].set(1); a.bf_on = true; a.bf_t = 1.0; }
    a.dz_on = false; a.dz_i = 0;
  } else if (dz) {
    const double D2R = 3.14159265358979 / 180.0, vx = a_vbz.get(), pl = std::fmax(0.0, PW.pl[i]), w = clamp(pl / DZ_EDGE_PL, 0.0, 1.0);
    const double lever = 0.5 + 13.5 * clamp(pl / PL_FI, 0.0, 1.0);          // engines.cfg beta range: DISC 0.5 .. FLT IDLE 14 deg
    if (!a.dz_on) { a.dz_i = 0; a.cr_i = 0; a.cr_c = 0; a.cr_t = 0; a.vx_p = vx; a.acc = 0; a.dz_g = clamp(a_pbeta[i].get(), 0.0, 40.0); }
    if (t > 1e-4) { a.acc += ((vx - a.vx_p) / t - a.acc) * (1 - std::exp(-t / 0.6)); a.vx_p = vx; }
    const bool braked = (a_bpark.get() > 0.5 || std::fmax(a_btl.get(), a_btr.get()) > 0.05) && std::fabs(vx) < 2.0;
    double bl;
    if (vx > DZ_DRAG[0][0] || w >= 1.0) {                                   // rolling, or above the DISC edge: blade by speed / lever
      const double low_v = clamp((45 - vx) / 25, 0.0, 1.0);
      a.cr_c = w < 1.0 && low_v > 0 ? clamp(a.cr_c - clamp(3.0 * (a.acc + DZ_DEC), -1.5, 1.5) * t, -DZ_BACK, 0.0) : 0.0;
      bl = (1 - w) * (tab2(DZ_DRAG, 5, vx) + low_v * a.cr_c) + w * lever;
      a.cr_i = a.cr_t = a.dz_i = a.dz_td = 0;
    } else if (braked) {
      bl = (1 - w) * -0.4 + w * lever;
      a.cr_c = clamp(a.cr_c, -4.0, 0.0);                                    // not used now; the place is known when the brakes come off again
      a.cr_i = a.cr_t = a.dz_i = a.dz_td = 0;
    } else {
      const double ev = DISC_CREEP_KT - vx;                                 // < 0: too fast forward / not moving back yet
      a.cr_i = clamp(a.cr_i + DZ_KI * ev * t, -DZ_PULL, DZ_PULL);
      double td = clamp(DZ_KP * ev + a.cr_i, -DZ_PULL, DZ_PULL);
      // the near-flat blade at its end and the speed still off: more blade that way, back when the speed is right
      const double full = td <= -DZ_PULL + 1 && ev < -0.6 ? -1 : td >= DZ_PULL - 1 && ev > 0.3 ? 1 : 0;
      a.cr_t = full != 0 ? a.cr_t + t : 0;
      const double qn = std::fmin(1.0, 660.0 * 660.0 / std::fmax(1.0, r.np * r.np));   // thrust per degree of blade goes with Np squared (MSFS 2020 stands at Np ~970): same loop gain, no wobble
      // moving = the extra blade follows the wanted acceleration (slows down with DZ_DEC, comes to the creep speed without swinging past it)
      const double des = clamp(0.35 * ev, -DZ_DEC, 0.15);
      if (ev > 0.2) a.cr_i = std::fmax(a.cr_i, 0.0);                        // backs up faster than wanted: the wound-up pull goes at once
      if (std::fabs(vx) > 0.1 && a.cr_c <= 0 && (vx > 0 || a.cr_c < 0)) a.cr_c = clamp(a.cr_c - clamp(3.0 * (a.acc - des), -3.0, 2.0) * qn * t, -DZ_BACK, 0.0);
      else if (full != 0 && a.cr_t > (full < 0 ? 2.0 : 0.5)) a.cr_c = clamp(a.cr_c + 0.5 * qn * full * t, std::fmin(a.cr_c, -5.0), DZ_CMAX);   // standing (chocks, uphill): not more than -5 deg
      else if (a.cr_c * ev > -0.3 * std::fabs(a.cr_c) && full == 0 && a.cr_c < 0) a.cr_c = std::fmin(0.0, a.cr_c + 1.5 * qn * t);
      else if (a.cr_c > 0 && ev < 0.0) a.cr_c = std::fmax(0.0, a.cr_c - 0.5 * qn * t);
      td = a.dz_td = (1 - w) * td + w * 285.0;                              // 285 lbf = the MSFS thrust just above blade 0
      a.dz_i = clamp(a.dz_i + (td - a_pthr[i].get()) * t, -150.0, 150.0);
      if (a.cr_c < -0.3) a.dz_i = std::fmin(a.dz_i, -10.0 + 640.0 * w);                 // more pull than the flat blade has is wanted: never over to the pushing side to even it out
      const double half = DZ_BLADE_RAD / D2R, ext = a.cr_c * (1 - w);
      bl = a.dz_i > 0 ? half + std::fmax(0.0, ext) : -half + std::fmin(0.0, ext);
    }
    // Levers closed quickly at landing speed: the propeller governor works on the blade angle itself and the lever (drag) blade is only its lower stop: the
    // blade goes finer no faster than the propeller speed allows. It takes over at the blade it finds.
    // Governed speed: the one of the condition lever above 40 kt, down to DZ_NPM's below 15 kt (a slow aircraft cannot windmill the propeller).
    const double top_np = std::fmin(DZ_NPM[1][1], PW.np_tgt[i] > 0 ? PW.np_tgt[i] - 4.0 : 1e9), lo_np = std::fmin(DZ_NPM[0][1], top_np);
    double npm = lo_np + (top_np - lo_np) * clamp((std::fabs(vx) - DZ_NPM[0][0]) / (DZ_NPM[1][0] - DZ_NPM[0][0]), 0.0, 1.0);
#ifndef DH8_MSFS2020
    if (a.uf_t > 0 && braked && PW.pl[i] < 0.05) npm = std::fmin(npm, NP_GBETA + 3);   // just out of feather: from the peak (700) back to 660
#endif
    // The blade itself moves with 5 deg/s only: the stop is never more than 2 deg finer than the blade really is, or the governor stands at a stop the
    // blade has not reached yet and turns round too late (levers to DISC at 85 kt from Np 920: 1082 rpm).
    if (std::fabs(vx) > 40 || fi_slow) bl = std::fmax(bl, a_pbeta[i].get() - 2.0);
    // a slow or standing aircraft with the power still up (levers from run-up or take-off power to DISC, N1 needs several seconds): governed at the
    // condition lever speed as in the landing roll, and the blade is not let go to flat below (offline: 1149 rpm standing, 0.62 -> DISC in one step).
    const double w_pw = fi_slow ? 1.0 : clamp((r.nh - 70.0) / 4.0, 0.0, 1.0) * clamp((45 - std::fabs(vx)) / 10, 0.0, 1.0);
    npm += (top_np - npm) * w_pw;
#ifdef DH8_MSFS2020
    if (rvw) npm = std::fmin(npm, 870.0);   
#endif
    if (a.dz_on) a.dz_g += NPFI_KQ * w_pw * std::fmin(0.0, r.trq - a.tq_p);   // finer with the falling torque, not only after the propeller has slowed down
    const double ex = r.np - npm, pd = DZG_P * ex + DZG_D * a.dnp, ki = a.uf_t > 0 && ex > 0 ? 0.15 : DZG_I;
    a.dz_g = clamp(a.dz_g + clamp(ki * ex, -5.0, 5.0) * t, -10.0, std::fmin(40.0, a_pbeta[i].get() + 4.0));   // not further ahead than the blade can follow
    if (ex < -60 && ex + a.dnp < -40 && a.dz_g + pd > bl && (fi_slow || w_pw < 0.5)) a.dz_g += (bl - pd - a.dz_g) * (1 - std::exp(-t / 0.15));   // far below its speed: the governor lets go, or the creep trim at standstill gets its blade late
    if (a.dz_g + pd < bl) a.dz_g = clamp(bl - pd, -10.0, 40.0);             // on the lower stop (negative at DISC while rolling): ready to leave it at once
    double gv = a.dz_g + pd;
    if (gv > -0.4 && !(a.uf_t > 0 && braked)) {
      gv += (-0.4 - gv) * (1 - w) * clamp((25 - std::fabs(vx)) / 10, 0.0, 1.0) * (1 - clamp((r.np - 950) / 50, 0.0, 1.0)) * (1 - w_pw);
      a.dz_g = clamp(gv - pd, -10.0, 40.0);
    }
#ifdef DH8_MSFS2020
    // MSFS 2020 idles at NH 63.5, the propeller stands near its governed speed at a taxi. With the blade already on the braking side a deeper blade
    // takes more power (Np falls), so the governor must not hold it near flat: rolling at 15 kt down a 1 % slope the aircraft would never slow down.
    if (gv > bl && w < 1.0 && a_pbeta[i].get() < -0.8) {
      const double k = (1 - w) * clamp((45 - std::fabs(vx)) / 15, 0.0, 1.0) * clamp((1022 - r.np - 0.8 * std::fmax(0.0, a.dnp)) / 12, 0.0, 1.0);   // not deeper than -3.5 deg this way
      gv += (std::fmax(bl, std::fmin(gv, -3.5)) - gv) * k; a.dz_g += (clamp(gv - pd, -10.0, 40.0) - a.dz_g) * k;
    }
#endif
    a.dz_npl = std::fmax(0.0, gv - bl);
    bl = std::fmax(bl, gv);
    a.dz_b = a.uf_b > 0.5 ? std::fmax(bl, a.uf_b) : bl;
    a_bfp[i].set(a.dz_b * D2R);
    if (!a.bf_on || a.bf_t <= 0) { a_bfa[i].set(1); a.bf_on = true; a.bf_t = 1.0; }
    a.dz_on = true;
#ifdef DH8_MSFS2020
  } else if (a.rev20 && !fth_b && r.comb && !PW.ecu_fault[i]) {   // reverse (act2020): the blade of the lever, held while the throttle makes the power
    a_bfp[i].set(rev_blade(pl_shape(pl_get(i))) * 3.14159265358979 / 180.0);
    if (!a.bf_on || a.bf_t <= 0) { a_bfa[i].set(1); a.bf_on = true; a.bf_t = 1.0; }
    a.dz_on = false; a.dz_i = 0;
#endif
  } else if (a.uf_b > 0.5 && r.comb) {   // before the DISC trim takes over (Np below 300)
    a_bfp[i].set(a.uf_b * 3.14159265358979 / 180.0);
    if (!a.bf_on || a.bf_t <= 0) { a_bfa[i].set(1); a.bf_on = true; a.bf_t = 1.0; }
    a.dz_on = false;
#ifdef DH8_MSFS2020
  // On the ground MSFS 2020 lets its governor go down to minimum_on_ground_beta (0.5 deg) from FLT IDLE on, MSFS 2024 only to the flight fine stop (14 deg):
  // pushing the levers out of the beta range took the thrust away and the propeller ran up. Below the governed speed the blade stands on that stop here too.
  } else if ((a.fs20 = S.on_ground && r.comb && !fth_b && !PW.ecu_fault[i] && PW.zone[i] >= Z_FLIGHT && np_t > 0 && r.np > 300 && r.np + 0.4 * std::fmax(0.0, a.dnp) < np_t - (a.fs20 ? 30 : 70))) {
    a_bfp[i].set(14.0 * 3.14159265358979 / 180.0);
    if (!a.bf_on || a.bf_t <= 0) { a_bfa[i].set(1); a.bf_on = true; a.bf_t = 1.0; }
    a.dz_on = false; a.dz_i = 0;
#endif
  } else if (a.bf_on || (a.bf_t <= 0 && a_bfa[i].get() > 0.5)) { a_bfa[i].set(0); a.bf_on = false; a.bf_t = 1.0; a.dz_on = false; a.dz_i = 0; }
  a.tq_p = r.trq;
  a.off_t = r.comb ? 0 : a.off_t + t;
  ER[i].latched = r.comb && !fth;
  PW.msfs_fthr[i] = false;
  lvs(lv_dead[i], 0); lvs(lv_cmdn1[i], a.ovr_on ? a.cmd : 0); lvs(lv_spike[i], 0);   // L:DH8D_ENG_CMDN1 = FADEC commanded N1
  // 1 Hz log while a start runs or the fuel valve disagrees with the FADEC
  a.log_t -= t;
  const bool fv = a_fvalve[i].get() > 0.5;
  if (a.log_t <= 0 && (crank || fv != fuel)) {
    a.log_t = 1.0;
    dh8::log("dh8d: eng%d MSFS N1 %.1f comb %d prop %.0f TRQ %.1f ITT %.0f ff %.0f | fuel %d valve %d cond %.0f ign %.0f starter %.0f blade %.0f cmd %.1f%s",
              i + 1, r.nh, r.comb ? 1 : 0, r.np, r.trq, EA[i].itt.get(), r.ff, fuel ? 1 : 0, fv ? 1 : 0, a_condpos[i].get(),
              a_ign_ex1[i].get(), EA[i].starter.get(), a_pbeta[i].get(), a.ovr_on ? a.cmd : 0.0, a.bf_on ? " (feather)" : "");
  }
}

struct Wm { bool init = false, rd = false; double d = 0, np = 0, bl = 86, ax = 0, cr = 0, g = 0, um = 0, uv = 0, tm = 0, v = 0; };
static Wm WMS[2];
static const double WM_R = 1.54, WM_K = 4.4, WM_KD = 0.25, WM_J = 160;                       // m, Nm / (m/s)^2, Nm / (m/s)^2, kg m^2 with gearbox and power turbine
static const double WM_TS[2] = {7.6, 6.6}, WM_TR[2] = {4.4, 3.7}, WM_DB[2] = {0.15, -0.15};  // break-away, running friction (Nm); blade rigging (deg)
static const double WM_LOOK[2] = {8.4, 7.6}, WM_GTS[2] = {17.5, 16.0}, WM_GTR[2] = {12.5, 11.3}, WM_GJ = 600, WM_SIDE = 0.65, WM_TAIL = 0.7;   // parked: look (see above)
static AV a_wmtas{"AIRSPEED TRUE", "knots", 0}, a_acwz{"AIRCRAFT WIND Z", "knots", 0}, a_acwx{"AIRCRAFT WIND X", "knots", 0};   // the last two: ground log only
static double wm_axial(double ax, double cr) {   // kt along the shaft from the wind along (+ = from ahead) and across the aircraft
  if (ax >= 0) return std::sqrt(ax * ax + WM_SIDE * WM_SIDE * cr * cr);
  const double m2 = ax * ax + cr * cr, s2 = cr * cr / m2;
  return WM_SIDE * std::sqrt(m2) * s2 * s2 * s2 + WM_TAIL * ax;   // still at about 27 deg behind the wing line, backwards from there on
}
static double wm_torque(double u, double wt, double beta) {   // Nm at sea level density
  const double w = std::sqrt(u * u + wt * wt), sb = std::sin(beta), cb = std::cos(beta);
  return w * (WM_K * (u * cb - wt * sb) * sb - WM_KD * wt);
}
static double windmill(int i, double np, bool lit, bool feath, double beta, double t) {   // -> shown propeller speed (rpm, negative = backwards)
  Wm &w = WMS[i];
  if (walk::engine(i)) { w.init = true; w.rd = false; w.np = np; w.d = -np; w.v = 0; w.bl = 86; return 0; }   // tied: stands still, and starts from rest when the tie is off
  const double PI = 3.14159265358979, rel = (a_wdir.get() - a_hdgt.get()) * PI / 180.0;   // wind FROM, relative to the nose
  const double own_v = a_vbz.get(), ax0 = S.on_ground ? a_wspd.get() * std::cos(rel) + own_v : a_wmtas.get(), cr0 = S.on_ground ? a_wspd.get() * std::sin(rel) : 0;
  const double g0 = S.on_ground ? clamp((40 - std::fabs(own_v)) / 35, 0, 1) : 0, u0 = wm_axial(ax0, cr0);   // g: share of the parked look
  if (!w.init) { w.init = true; w.np = np; w.bl = feath ? 86.0 : beta; w.ax = ax0; w.cr = cr0; w.g = g0; w.um = u0; }
  // the wind of the simulator; when it gives a constant one, a slow variation of our own (~ +-15 %, on the ground only)
  w.tm += t; w.ax = lag(w.ax, ax0, 1.5, t); w.cr = lag(w.cr, cr0, 1.5, t); w.g = lag(w.g, g0, 3, t); w.um = lag(w.um, u0, 15, t); w.uv = lag(w.uv, std::fabs(u0 - w.um), 15, t);
  const double x = w.tm + 40.0 * i, own = S.on_ground ? 1 - clamp(w.uv, 0, 1) : 0.0;
  const double gust = 1 + own * (0.07 * std::sin(x * 0.61) + 0.05 * std::sin(x * 0.237 + 1.3) + 0.04 * std::sin(x * 1.13 + 2.1));
  w.bl = feath ? std::fmin(86.0, w.bl + 5.0 * t) : beta;                                 // the PCU / counterweights take ~5 deg/s to feather
  const double dnp = np - w.np; w.np = np;
  if (w.d == 0 && np > 60) { w.rd = !lit && feath && S.on_ground; w.v = np; return np; }                                      // driven: exactly the model's speed
  const double u = wm_axial(w.ax, w.cr) * gust * 0.514444, b = (w.bl + WM_DB[i] - w.g * WM_LOOK[i] * clamp((w.bl - 70) / 16, 0, 1)) * PI / 180.0;
  const double ts = WM_TS[i] + w.g * (WM_GTS[i] - WM_TS[i]), tr = WM_TR[i] + w.g * (WM_GTR[i] - WM_TR[i]), jj = WM_J + w.g * (WM_GJ - WM_J);
  const double rho = std::pow(1 - 6.8756e-6 * clamp(S.alt, 0, 36000), 4.256);
  if (lit || !feath || !S.on_ground) w.rd = false;
  double veq = 0;
  if (w.rd && rho * wm_torque(u, 0, b) > tr) {
    double lo = 0, hi = 60 * PI / 30;
    for (int k = 0; k < 18; k++) { const double x1 = 0.5 * (lo + hi); (rho * wm_torque(u, x1 * WM_R, b) > tr ? lo : hi) = x1; }
    veq = lo;
  }
  const int n = (int)clamp(std::ceil(t / 0.02), 1, 50);
  const double h = t / n;
  double v = (np + w.d) * PI / 30; const double v0 = v;
  for (int k = 0; k < n; k++) {
    if (w.rd) {
      const double e = (v - veq) * 30 / PI, dv = tab2(NP_DEC, 14, std::fmax(0.0, e)) * h;
      if (e > dv) { v -= dv * PI / 30; continue; }
      v = veq; w.rd = false;
    }
    const double q = rho * wm_torque(u, v * WM_R, b);
    if (std::fabs(v) < 1e-4) { if (std::fabs(q) <= ts) { v = 0; continue; } v = q > 0 ? 1.01e-4 : -1.01e-4; }
    const double v1 = v + (q - (v > 0 ? tr : -tr)) / jj * h;
    v = v1 * v < 0 ? 0 : v1;                                                             // comes to rest first, then breaks away again or stays
  }
  const double own_dv = (v - v0) * 30 / PI;
  const double kd = w.d < 0 && lit ? clamp(np / 3, 0, 1) : clamp((np - 30) / 30, 0, 1);   // share of the engine model / MSFS
  w.d += (1 - kd) * (own_dv - dnp) - kd * w.d * (1 - std::exp(-t / 2.5));
  if (std::fabs(w.d) < 1e-3 && np > 60) w.d = 0;
  w.v = np + w.d; if (std::fabs(w.v) < 1e-3) { w.v = 0; w.d = -np; }
  return w.v;
}

static void update() {
  const double t = dt();
  Eng &en = S.en;
  Fuel &fu = S.fu;
  const bool dc = S.el.dc_any();
  const bool boot = now() < 3.0;   // dh8d_core ready_start(): runway / air spawns get their switches 2 s in
  // fire handles (PULL FUEL/HYD OFF) cut the fuel here; detection, bottles, lamps and the APU fire are in fire.cpp (SYS)
  for (int i = 0; i < 2; i++) { en.fire[i] = EA[i].fire.get() > 0.5; en.fire_handle[i] = on(i ? FIRE2 : FIRE1); }

  // ---------------------------------------------------------------- MSFS read-backs (actuator state only)
  for (int i = 0; i < 2; i++) {
    EngRaw &r = ER[i];
    r.nh = EA[i].n1.get(); r.np = EA[i].np.get(); r.shaft = trq_read(i, EA[i].trq.get(), t); prop_point(i, r.np, t); r.trq = trq_gauge(i, r.shaft); r.ff = EA[i].ff.get() * 0.453592;
    r.comb = EA[i].comb.get() > 0.5; r.failed = a_efail[i].get() > 0.5;
    const double pl_stop = on(GUST_LOCK) ? PL_GUST : 1.0;     // control lock: nobody sees a hardware axis beyond the stop, not even for the one frame until fadec.cpp pulls it back
#ifdef DH8_MSFS2020
    en.pla[i] = 100 * pl_shape(std::fmin(pl_get(i), pl_stop));   // the crew's lever (L:DH8D_PL_LEVERn), not the MSFS throttle (the FADEC actuator)
#else
    en.pla[i] = 100 * pl_shape(std::fmin(EA[i].thr.get() / 100, pl_stop));   // with the DISC detent (pwr.h)
#endif
    en.cl[i] = ctl(i ? CL2 : CL1);
  }

  // ---------------------------------------------------------------- start (START SELECT + START, DC starter-generators)
  // START SELECT = 1 (left) / OFF (centre) / 2 (right) lever-lock toggle. Control position
  // ['2', 'OFF', '1'], L:DH8D_START_SEL_POS): 0 = engine 2, 1 = OFF, 2 = engine 1. sel = the selected engine 0 / 1 / 2.
  const int sel_pos = (int)std::lround(ctl(START_SEL));
  int sel = sel_pos == 2 ? 1 : sel_pos == 0 ? 2 : 0;
  // the switch does not hold on an engine that runs already: it springs back to the middle; the other engine can be selected
  if (sel && MD[sel - 1].lit && MD[sel - 1].nh > 55 && !EC[sel - 1].start_req) {
    dh8::log("dh8d: START SELECT: engine %d is running, back to the middle", sel); ctl_set(START_SEL, 1); sel = 0;
  }
  // every START SELECT change and START press logged
  {
    static int log_pos = -99;
    if (sel_pos != log_pos) {
      dh8::log("dh8d: START SELECT -> position %d (%s), raw %.2f", sel_pos, sel == 1 ? "engine 1" : sel == 2 ? "engine 2" : "OFF", ctl(START_SEL));
      log_pos = sel_pos;
    }
    if (edge(START_PB)) {
      const int k = sel - 1;
      dh8::log("dh8d: START pressed: SELECT %s | DC %d (ess %.1f / %.1f V)%s%s%s", sel == 1 ? "engine 1" : sel == 2 ? "engine 2" : "OFF (nothing selected)",
                dc ? 1 : 0, S.el.v_l_ess, S.el.v_r_ess, k >= 0 && MD[k].lit && MD[k].nh > 55 ? " | engine already running" : "",
                k >= 0 && en.fire_handle[k] ? " | FIRE HANDLE PULLED" : "", k >= 0 && EC[k].start_req ? " | start already running" : "");
    }
  }
  for (int i = 0; i < 2; i++) {
    EngCtl &c = EC[i];
    Mdl &m = MD[i];
    const bool running = m.lit && m.nh > 55;
    const bool selected = sel == i + 1;
    st_v[i] = starter_supply(i);
    const bool f_starter = lvg(lv_f_starter[i]) > 0.5;
    // starter cranking limits: 70 s on, 2 min off, 70 s, 2 min off, 70 s, 30 min off. Nothing locks the starter out: cranking past 70 s or before the rest
    // time is up is recorded as an exceedance.
    if (!c.start_req) c.cool_t -= t;
    if (c.cool_t < -1800) { c.cranks = 0; c.cool_t = -1800; }
    PW.start_lockout[i] = c.cool_t > 0;
    PW.starter_rest[i] = c.cool_t > 0 ? c.cool_t : 0;
    if (selected && edge(START_PB) && dc && !running && !en.fire_handle[i] && !cb_off(CB_START_CONT)) {
      if (c.cool_t > 0) { PW.starter_exc[i] = true; dh8::log("dh8d: engine %d starter engaged %.0f s before its rest time was up", i + 1, c.cool_t); }
      c.start_req = true; c.start_t = 0; c.hot_abort = false; c.crank_t = 0;
      dh8::log("dh8d: engine %d start: starter engaged (NH %.1f, OAT %.0f)", i + 1, m.nh, S.oat);
    }
    if (c.start_req) {
      c.start_t += t;
      if (dc && st_v[i] >= ST_V_MIN) c.crank_t += t;   // the starter really turning (a start without feeder power is no crank)
      // L:DH8D_FAIL_START_NO_CUTOUT1/2 - the starter does not cut out (SELECT stays latched)
      const bool no_cut = lvg(lv_nocut[i]) > 0.5;
      // starter cut-out at NH 50 % of a lit engine: SELECT trips back to the centre, the START legend goes out, the SELECT legend 15 s later
      const bool cut = m.nh >= NH_CUT && m.lit && !no_cut;
      if (cut && selected) { ctl_set(START_SEL, 1); sel = 0; c.sel_t = 15.0; dh8::log("dh8d: engine %d starter cut-out at NH %.1f (%.0f s), ITT %.0f", i + 1, m.nh, c.start_t, m.itt); }
      if (c.start_t > 70 && !PW.starter_exc[i]) { PW.starter_exc[i] = true; dh8::log("dh8d: engine %d starter on for more than 70 s", i + 1); }
      if (m.itt > 920 && !c.hot_abort) { c.hot_abort = true; dh8::log("dh8d: engine %d hot start (ITT %.0f C)", i + 1, m.itt); }
      if (st_v[i] < ST_V_MIN && dc && !c.no_pwr_log) {
        c.no_pwr_log = true;
        dh8::log("dh8d: engine %d start: no power on the starter feeder (%.1f V: %s battery / DC source on that side, MAIN BUS TIE %s) - the starter does not turn",
                  i + 1, st_v[i], i ? "MAIN" : "AUX", S.el.tied ? "closed" : "open");
      }
      if (!selected || cut || !dc || cb_off(CB_START_CONT)) {
        if (!cut) dh8::log("dh8d: engine %d start ended without cut-out after %.0f s (%s), NH %.1f", i + 1, c.start_t,
                            !dc ? "no DC on the ESS buses" : cb_off(CB_START_CONT) ? "ENG START breaker" : "START SELECT moved off this engine", m.nh);
        if (no_cut) c.sel_drop_t = 15.0;
        // L:DH8D_FAIL_STARTERn: the start contactor stays closed: SELECT light on, DC GEN off line, starter load on the feeder until the feeder has no power at all
        if (f_starter && !c.stuck) { c.stuck = true; c.stuck_t = 0; dh8::log("dh8d: engine %d STARTER FAILURE: the starter stays engaged (feeder %.1f V)", i + 1, st_v[i]); }
        c.no_pwr_log = false;
        c.start_req = false;
        if (c.crank_t >= 1.0 || m.nh >= NH_CUT) {
          c.cranks = m.nh >= NH_CUT ? 0 : c.cranks + 1;
          c.cool_t = c.cranks == 0 ? 0 : c.cranks >= 3 ? 1800 : 120;
          if (c.cranks >= 3) c.cranks = 0;
        }
      }
    }
    // FADEC start supervision, ground only: no light-off 16 s after fuel-on, ITT past 920 C, or NH below 50 % 70 s after the starter engaged -> fuel stopped,
    // latched until the condition lever is back at FUEL OFF
    {
      const bool fuel_sel = en.cl[i] >= 0.5 && !SF.fuel_cut[i];
      if (c.start_req && m.fuel && !m.lit) c.fuel_t += t; else if (!c.start_req || m.lit || !fuel_sel) c.fuel_t = 0;
      if (S.on_ground && c.start_req && !c.abort && fuel_sel) {
        const int why = c.fuel_t > 16 ? 1 : m.itt > 920 ? 2 : (c.start_t > 70 && m.nh < NH_CUT) ? 3 : 0;
        if (why) {
          c.abort = why;
          dh8::log("dh8d: engine %d start cancelled by the FADEC (%s, NH %.0f, ITT %.0f)", i + 1,
                    why == 1 ? "no light-off 16 s after fuel-on" : why == 2 ? "ITT over the start limit" : "NH below 50 % after 70 s", m.nh, m.itt);
        }
      }
      if (S.on_ground && !c.abort && !c.start_req && m.lit && !running && !c.was_running && m.nh < 60 && m.itt > 920 && fuel_sel) {
        c.abort = 2; dh8::log("dh8d: engine %d start cancelled by the FADEC (ITT over the start limit, NH %.0f)", i + 1, m.nh);
      }
      if (en.cl[i] < 0.5) c.abort = 0;
      // fuel cut on the ground with the gas generator still turning: no fuel again until NH < 5 % (estimate)
      if (S.on_ground && c.fuel_was_on && en.cl[i] < 0.5 && m.nh > 5) c.sd_lock = true;
      if (m.nh < 5 || !S.on_ground) c.sd_lock = false;
      c.fuel_was_on = en.cl[i] >= 0.5 && (m.lit || c.fuel_t > 0);
    }
    if (!f_starter && c.stuck) { c.stuck = false; dh8::log("dh8d: engine %d starter failure cleared", i + 1); }
    const bool stuck_on = c.stuck && st_v[i] > 10;
    if (stuck_on) {
      c.stuck_t += t;
      if (c.stuck_t > 70 && !PW.starter_exc[i]) { PW.starter_exc[i] = true; dh8::log("dh8d: engine %d stuck starter engaged for more than 70 s", i + 1); }
    }
    PW.hot_start[i] = c.hot_abort;
    if (!c.start_req && en.cl[i] < 0.5) c.hot_abort = false;
    if (c.sel_drop_t > 0) c.sel_drop_t -= t;
    if (c.sel_t > 0) c.sel_t -= t;
    // fuel: condition lever + fire handle (PULL FUEL/HYD OFF) + ECU power; ENG FADEC FAIL (both channels) shuts it down
    const bool ecu_ok = (S.el.v_l_ess > 18 || S.el.v_r_ess > 18) && !cb_off(i ? CB_FADEC2_A : CB_FADEC1_A, i ? CB_FADEC2_B : CB_FADEC1_B);
    // gas generator overspeed: the separate protection closes the fuel shut-off until the condition lever is at FUEL OFF
    if (m.lit && m.nh > NH_CUTOFF && !c.os_cut) { c.os_cut = true; dh8::log("dh8d: engine %d NH overspeed (%.1f %%): fuel cut", i + 1, m.nh); }
    if (en.cl[i] < 0.5) c.os_cut = false;
    const bool fuel_ok = !SF.fuel_cut[i] && !c.os_cut && (ecu_ok || running) && fu.tank_kg[i] > 1 && (!PW.fadec_fail[i] || PW.fadec_idle[i]) && !c.abort && !c.sd_lock && !m.seized &&
                         (std::lround(lvg(lv_fp_fail[i])) != 2 || fu.aux_pump[i]);   // hook 2 = no flow from the engine pump: only the aux pump feeds it (fuel.cpp)
    // an engine MSFS already runs while ours is not: runway / in-air spawn (first 3 s, before the switches are set), or
    // later with fuel selected (flight reload, slew, EFB). Not right after our own shutdown / flameout of that engine.
    // A state load (flight reload / slew-to-state / Ctrl+E-style preset / mock) shows up as the MSFS gas generator jumping to
    // a running N1 within one frame: no real spool-up (and not our own combustion write, which needs us lit) does that.
    // Such an engine is adopted at any time and its CL put to MAX (the flight-ready value dh8d_core uses at spawn).
    {
      static double pn1[2] = {0, 0};
      const EngRaw &r = ER[i];
      const bool f_flame = lvg(lv_f_flame[i]) > 0.5;
      const bool load = r.nh - pn1[i] > 25 && AC[i].off_t > 2;
      pn1[i] = r.nh;
      if (!m.lit && r.comb && r.nh > 50 && !r.failed && !f_flame && !SF.fuel_cut[i] &&
          (boot || load || (en.cl[i] >= 0.5 && fuel_ok && m.unlit_t > 5 && AC[i].off_t > 5))) {
        adopt(i, boot ? "spawn" : load ? "MSFS state load" : "MSFS engine running");
        if ((boot || load) && en.cl[i] < 0.5) { ctl_set(i ? CL2 : CL1, 4); en.cl[i] = 4; }
        if (load && !boot) state_load_mark("MSFS engine state load");   // ND defaults etc. (dh8d_core.cpp)
        if (boot || load) load_hold[i] = 3.0;
      }
      load_hold[i] = std::fmax(0.0, load_hold[i] - t);
    }
    PW.start_abort[i] = c.abort; PW.fadec_sd[i] = c.sd_lock;
    lvs(lv_abort[i], c.abort); lvs(lv_sd[i], c.sd_lock ? 1 : 0);
    en.starting[i] = c.start_req || c.stuck;   // a stuck starter keeps its DC GEN off line and loads the feeder (elec.cpp)
    PW.start_t[i] = c.start_req ? c.start_t : 0;
    // flameout / auto-relight: an engine that was running loses combustion with fuel still selected -> with IGNITION
    // NORM the igniters come on by themselves while NH is above 10 % (windmilling) until it is running again
    if (m.lit && m.nh > 55) c.was_running = true;
    if (en.cl[i] < 0.5 || SF.fuel_cut[i]) c.was_running = false;
    PW.flameout[i] = c.was_running && !m.lit && en.cl[i] >= 0.5;
    static AV a_pal{"PRESSURE ALTITUDE", "feet", 0};
    PW.relight_env[i] = S.on_ground || airstart_ok(S.ias, a_pal.get(), S.oat);
    PW.relight[i] = PW.flameout[i] && ctl(i ? IGN2 : IGN1) > 0.5 && m.nh > 10 && dc && PW.relight_env[i];
    // igniters (IGNITION switch NORM): from NH 8 % in a start with the condition lever out of FUEL OFF, off above NH 50 %; on again for a flameout relight. On
    // the ground one igniter fires first, both after 8 s without light-off; in the air both at once.
    {
      const bool sup[2] = {!cb_off(i ? CB_ENG2_IGN_A : CB_ENG1_IGN_A), !cb_off(i ? CB_ENG2_IGN_B : CB_ENG1_IGN_B)};
      const bool want = dc && PW.relight_env[i] && !c.abort && ctl(i ? IGN2 : IGN1) > 0.5 && (PW.relight[i] || (c.start_req && en.cl[i] >= 0.5 && m.nh >= 8 && m.nh < NH_CUT));
      if (!want) { if (c.ign_t > 0) c.ign_ch ^= 1; c.ign_t = 0; } else c.ign_t += t;
      const bool both = !S.on_ground || PW.relight[i] || (c.ign_t > 8 && !m.lit);
      c.ign_n = !want ? 0 : both ? (sup[0] ? 1 : 0) + (sup[1] ? 1 : 0) : sup[c.ign_ch] ? 1 : 0;
      PW.ign_fadec[i] = c.ign_n > 0;
      lvs(lv_ign_n[i], c.ign_n);
    }
    lvs(lv_ignf[i], PW.ign_fadec[i] ? 1 : 0);
    en.ign_on[i] = PW.ign_fadec[i];
    // shutdown: 30 s at START & FEATHER before FUEL OFF; a quicker shutdown on the ground is recorded
    if (running && en.cl[i] >= 0.5 && en.cl[i] < 1.5) c.sf_t += t; else if (en.cl[i] >= 1.5) c.sf_t = 0;
    if (S.on_ground && running && en.cl[i] < 0.5 && m.fuel) { PW.shutdown_early[i] = c.sf_t < 30 && !efb::state_busy(); c.sf_t = 0; }   // a state set from the tablet or at load is no crew shut-down
    // ---- the engine itself. An adopted (spawned) engine stays fuelled and unfeathered for the first 3 s, until the
    // flight-ready switch positions (condition levers MAX) are in.
    const bool spawn_hold = (boot || load_hold[i] > 0) && m.adopted;
    const bool crank = (c.start_req && dc && st_v[i] >= ST_V_MIN) || (stuck_on && !m.lit);   // the starter really turning
    model(i, (fuel_ok && en.cl[i] >= 0.5) || spawn_hold, c.start_req && dc && st_v[i] >= ST_V_MIN, PW.ign_fadec[i], PW.feather_cmd[i] && !spawn_hold, t);
    sl_cover(i, t);
    // ---- MSFS actuator (left alone for the first 3 s: a spawned MSFS engine keeps running until the switches are in)
    // feathered too (the one combustion write is made with the MSFS propeller feathered)
    {
      const bool f_flame = lvg(lv_f_flame[i]) > 0.5, f_nolight = lvg(lv_f_nolight[i]) > 0.5 || walk::engine(i);
      if (!boot && load_hold[i] <= 0)
        drive(i, m.fuel && !f_flame && !ER[i].failed && !m.seized, crank, PW.ign_fadec[i] && !f_nolight, PW.feather_cmd[i] && !spawn_hold, t);
      else ER[i].latched = ER[i].comb;
    }
    // bleed extraction (BLEED on, engine bleed valve open): ~+20 C ITT for the same torque
    c.itt_bias = lag(c.itt_bias, S.ai.bleed[i] ? 45 - 30 * clamp(m.trq / 80, 0, 1) : 0, 4, t);   // +45 C at idle, +15 C at take-off power
  }
  // FADEC / PEC state every 10 s while an engine runs, for checks in both simulators: power lever and the MSFS throttle, FADEC torque target
  // and torque, FADEC command / sent / what MSFS holds as commanded N1 / the throttle law's N1 / MSFS N1, torque trim, the MSFS
  // 2020 throttle actuator (act, + / - at its full / FLT IDLE stop) or N1 LOSS 0 (2024), Np vs PEC target, the propeller lever MSFS holds and the blade
  {
    static double flog_t = 0, gnd_v0 = 0;
    static AV a_plv2[2] = {{"GENERAL ENG PROPELLER LEVER POSITION", "percent over 100", 1}, {"GENERAL ENG PROPELLER LEVER POSITION", "percent over 100", 2}};
    static AV a_thr2[2] = {{"GENERAL ENG THROTTLE LEVER POSITION", "percent over 100", 1}, {"GENERAL ENG THROTTLE LEVER POSITION", "percent over 100", 2}};
    static AV a_fmtas{"AIRSPEED TRUE", "knots", 0}, a_fmalt{"PLANE ALTITUDE", "feet", 0}, a_fmw{"TOTAL WEIGHT", "pounds", 0},
        a_fmfl{"TRAILING EDGE FLAPS LEFT ANGLE", "degrees", 0}, a_fmgr{"GEAR TOTAL PCT EXTENDED", "percent over 100", 0};
    static double fm_t = 0, fm_v0 = 0, fm_h0 = 0;
    if (fm_t <= 0 || S.on_ground) { fm_t = 0; fm_v0 = a_fmtas.get(); fm_h0 = a_fmalt.get(); }
    fm_t += t;
    flog_t += t;
    if (flog_t >= 10 && (ER[0].comb || ER[1].comb)) {
      flog_t = 0;
      char s[2][320];
      for (int i = 0; i < 2; i++)
#ifdef DH8_MSFS2020
        // "thr" = the MSFS throttle (the FADEC actuator), "act" = what the actuator set (+ at its top, - at FLT IDLE)
        std::snprintf(s[i], sizeof s[i], "eng%d PL %.3f thr %.3f tgt %.1f TRQ %.1f | cmd %.1f sent %.1f msfs %.1f law %.1f N1 %.1f trim %.1f act %.3f%s | "
                      "Np %.0f/%.0f lever %.3f blade %.1f spool x%.2f", i + 1, PW.pl[i], a_thr2[i].get(), PW.trq_tgt[i], ER[i].trq, AC[i].ovr_on ? AC[i].cmd : 0.0,
                      AC[i].ovr_on ? AC[i].sent : 0.0, a_cn1[i].get(), a_tcn1[i].get(), ER[i].nh, AC[i].itq + AC[i].ofs, AC[i].act_on ? AC[i].athr : -1.0,
                      AC[i].act_hi ? "+" : AC[i].act_lo ? "-" : "", ER[i].np, PW.np_tgt[i], a_plv2[i].get(), a_pbeta[i].get(), AC[i].sp_f);
#else
        std::snprintf(s[i], sizeof s[i], "eng%d PL %.3f thr %.3f tgt %.1f TRQ %.1f | cmd %.1f sent %.1f msfs %.1f law %.1f N1 %.1f trim %.1f loss %.1f | "
                      "Np %.0f/%.0f lever %.3f blade %.1f spool x%.2f", i + 1, PW.pl[i], a_thr2[i].get(), PW.trq_tgt[i], ER[i].trq, AC[i].ovr_on ? AC[i].cmd : 0.0,
                      AC[i].ovr_on ? AC[i].sent : 0.0, a_cn1[i].get(), a_tcn1[i].get(), ER[i].nh, AC[i].itq + AC[i].ofs, 0.0, ER[i].np, PW.np_tgt[i],
                      a_plv2[i].get(), a_pbeta[i].get(), AC[i].sp_f);
#endif
      dh8::log("dh8d: FADEC %s || %s", s[0], s[1]);
      // on the ground the forces at DISC: speed along the nose, net force from the acceleration of the 10 s (weight x a / g:
      // propellers - rolling resistance - drag - slope), what MSFS calls PROP THRUST, the wanted DISC thrust, blade, extra blade, brakes
      if (S.on_ground && a_fmw.get() > 1000) {
        const double v = a_vbz.get();
        static AV a_gpit{"PLANE PITCH DEGREES", "degrees", 0}, a_gwz{"AIRCRAFT WIND Z", "knots", 0};
        dh8::log("dh8d: GND pitch %.2f wind %.1f kt acc %.2f kt/s", -a_gpit.get(), a_gwz.get(), AC[0].acc);
        dh8::log("dh8d: GND v %.2f kt (10 s ago %.2f) net %.0f lbf PTHR %.0f/%.0f want %.0f/%.0f blade %.2f/%.2f extra %.1f/%.1f Np-lim %.1f/%.1f Np %.0f/%.0f PL raw %.3f/%.3f zone %d/%d brk %d",
                  v, gnd_v0, a_fmw.get() * (v - gnd_v0) * 1.68781 / 32.174 / 10, a_pthr[0].get(), a_pthr[1].get(), AC[0].dz_td, AC[1].dz_td, a_pbeta[0].get(), a_pbeta[1].get(),
                  AC[0].cr_c, AC[1].cr_c, AC[0].dz_npl, AC[1].dz_npl, ER[0].np, ER[1].np, pl_get(0), pl_get(1), PW.zone[0], PW.zone[1],
                  a_bpark.get() > 0.5 ? 2 : std::fmax(a_btl.get(), a_btr.get()) > 0.05 ? 1 : 0);
        gnd_v0 = v;
      }
      // flight-mechanics line for the drag check: T-D = weight x (acceleration / g + climb angle), mean of the 10 s
      if (!S.on_ground && fm_t > 5 && a_fmw.get() > 1000) {
        const double tas = a_fmtas.get(), acc = (tas - fm_v0) / fm_t, vs = (a_fmalt.get() - fm_h0) / fm_t * 60;
        const double w = a_fmw.get(), xs = w * (acc * 1.68781 / 32.174 + vs / 60 / std::fmax(50.0, 1.68781 * 0.5 * (tas + fm_v0)));
        dh8::log("dh8d: FM ias %.0f tas %.0f vs %.0f acc %.2f kt/s TRQ %.1f/%.1f Np %.0f flap %.0f gear %.0f wt %.0f lb T-D %.0f lbf", S.ias, tas, vs,
                  acc, ER[0].trq, ER[1].trq, ER[0].np, a_fmfl.get(), a_fmgr.get() * 100, w, xs);
      }
      fm_t = 0;
    }
  }
  {
    static double ref[2] = {-9, -9}, left = 0, next = 0, t0 = 0; static int count = 0;
    if (ref[0] < -5 || ref[1] < -5) { ref[0] = PW.pl[0]; ref[1] = PW.pl[1]; }
    const bool mv = std::fabs(PW.pl[0] - ref[0]) > 0.15 || std::fabs(PW.pl[1] - ref[1]) > 0.15;
    for (int i = 0; i < 2; i++) ref[i] += (PW.pl[i] - ref[i]) * std::fmin(1.0, t / 0.7);
    if (mv && left <= 0 && count < 20 && (ER[0].comb || ER[1].comb)) { count++; left = 8; next = 0; t0 = now(); }
    if (left > 0) {
      left -= t; next -= t;
      if (next <= 0) {
        next += 0.2;
        char s[2][160];
        for (int i = 0; i < 2; i++) std::snprintf(s[i], sizeof s[i], "PL %.3f tgt %.1f TRQ %.1f cmd %.1f sent %.1f N1 %.1f Np %.0f b %.1f x%.2f", PW.pl[i], PW.trq_tgt[i], ER[i].trq,
                                                  AC[i].cmd, AC[i].sent, ER[i].nh, ER[i].np, a_pbeta[i].get(), AC[i].sp_f);
        dh8::log("dh8d: STEP %d +%.2f | %s | %s", count, now() - t0, s[0], s[1]);
      }
    }
  }
  // ---------------------------------------------------------------- publish the model (ED, CWP, sound, systems)
  double ffsum = 0;
  for (int i = 0; i < 2; i++) {
    const Mdl &m = MD[i];
    en.nh[i] = m.nh;
    en.nl[i] = nl_of(m.nh);
    en.np[i] = walk::engine(i) ? 0 : m.np;                                                 // held by the propeller tie
    en.trq[i] = m.trq;
    en.itt[i] = m.itt;
    en.ff[i] = m.ff;
    if (FI.ff_err[i] != 0) { en.ff[i] *= 1 + FI.ff_err[i]; en.itt[i] += 350 * FI.ff_err[i]; en.nh[i] += 5 * FI.ff_err[i]; }   // fuel.cpp
    {   // L:DH8D_FAIL_HBOV1 / 2: the bleed-off valve of the low pressure compressor stays open. Little torque missing at low power only (4 % below 25 %, none from
        // 45 % on: the engine control makes up for it with a hotter, faster core; our own values)
      static int l_bv[2] = {-1, -1}; static double bv[2] = {0, 0}; if (l_bv[i] < 0) l_bv[i] = lv(i ? "DH8D_FAIL_HBOV2" : "DH8D_FAIL_HBOV1");
      bv[i] = lag(bv[i], m.lit && m.nh > 60 && lvg(l_bv[i]) > 0.5 ? 1 : 0, 1.5, t);
      if (bv[i] > 0.001) { en.trq[i] -= bv[i] * std::fmin(4 * clamp((45 - m.trq) / 20, 0, 1), std::fmax(0, m.trq) * 0.4); en.itt[i] += 14 * bv[i]; en.nh[i] += 0.4 * bv[i]; }
    }
    en.oil_t[i] = m.oilt; en.oil_p[i] = m.oilp;
    en.running[i] = m.lit && m.nh > 55;
    en.feathered[i] = PW.feather_cmd[i] || (m.np < 300 && !m.lit);
    ffsum += m.ff;
    const bool st_turn = (EC[i].start_req && dc && st_v[i] >= ST_V_MIN) || (EC[i].stuck && st_v[i] > 10);
    const double v[9] = {m.nh, en.np[i], m.trq, m.itt, m.oilp, m.lit ? 1.0 : 0.0, st_turn ? 1.0 : 0.0, ER[i].latched ? 1.0 : 0.0, m.ff};
    for (int k = 0; k < 9; k++) lvs(lv_m[i][k], v[k]);
    lvs(lv_stv[i], st_v[i]); lvs(lv_sta[i], st_turn ? (m.lit ? 180.0 : 420.0) : 0.0); lvs(lv_stuck[i], EC[i].stuck ? 1 : 0);
    lvs(lv_seized[i], m.seized ? 1 : 0); lvs(lv_ittpk[i], m.itt_pk); lvs(lv_oilt[i], m.oilt);
    // the shown propeller speed, with the wind (windmill())
    const double shown = windmill(i, m.np, m.lit, en.feathered[i], a_pbeta[i].get(), t);
    prop_ang[i] = std::fmod(prop_ang[i] + clamp(shown * 6.0 * t, -22.0, 22.0) + 3600.0, 360.0);
    lvs(lv_pang[i], prop_ang[i]); lvs(lv_prpm[i], shown);
    // speed that chooses between solid blades, blurred blades and disc: follows with a play of 12 rpm, so a speed that hunts a little never swaps them to and fro
    { static double pd[2] = {0, 0}; const double as = std::fabs(shown); pd[i] = as < 1 ? 0 : clamp(pd[i], as - 12, as + 12); lvs(lv_pdraw[i], pd[i]); }
    lvs(lv_pbeta[i], en.feathered[i] ? 86.0 : a_pbeta[i].get());
  }
  // parked, both engines off: what the propellers see and show, every 30 s (at most 400 lines a flight)
  {
    static double wt = 5; static int wn = 0;
    if (!S.on_ground || MD[0].lit || MD[1].lit || MD[0].np > 60 || MD[1].np > 60) wt = std::fmin(wt, 5.0);
    else if ((wt -= t) <= 0 && wn < 400) {
      wt = 30; wn++;
      const double off = std::remainder(a_wdir.get() - a_hdgt.get(), 360.0);
      dh8::log("dh8d: parked propellers: wind %.1f kt from %.0f deg = %.0f deg %s of the nose (heading %.0f; aircraft axes Z %.1f X %.1f kt), shown %.1f / %.1f rpm",
                a_wspd.get(), a_wdir.get(), std::fabs(off), off < 0 ? "left" : "right", a_hdgt.get(), a_acwz.get(), a_acwx.get(), WMS[0].v, WMS[1].v);
    }
  }
  fu.ff_total = ffsum;
  fu.used_kg += ffsum / 3600 * t;
  lvs(lv_ff_used, fu.used_kg);
  // 1 Hz start log while a start runs: our engine + the FADEC inputs
  {
    static double lt = 0;
    lt -= t;
    if (lt <= 0 && (EC[0].start_req || EC[1].start_req)) {
      lt = 1.0;
      for (int i = 0; i < 2; i++) if (EC[i].start_req)
        dh8::log("dh8d: eng%d start %.0f s CL %.1f | NH %.1f Np %.0f ITT %.0f TRQ %.1f FF %.0f oil %.0f psi | fuel %d ign %d lit %d cancel %d",
                  i + 1, EC[i].start_t, en.cl[i], MD[i].nh, MD[i].np, MD[i].itt, MD[i].trq, MD[i].ff, MD[i].oilp, MD[i].fuel ? 1 : 0,
                  PW.ign_fadec[i] ? 1 : 0, MD[i].lit ? 1 : 0, EC[i].abort);
    }
  }
  // START switchlight: SELECT = lamp, START (start in progress) = lamp2, each at its full brightness
  {
    const bool st = EC[0].start_req || EC[1].start_req || EC[0].sel_drop_t > 0 || EC[1].sel_drop_t > 0;
    // a stuck starter keeps the SELECT legend lit while its feeder has power
    const bool stk = (EC[0].stuck && st_v[0] > 10) || (EC[1].stuck && st_v[1] > 10);
    // L:DH8D_FAIL_START_SELECT: the SELECT light stays on after the starts; BUS FAULT RESET with both ground powers off puts it out: 1 = for good, 2 = it comes
    // back when a DC GEN switch is cycled
    static int lv_ss = -2, lv_bfr = -2; if (lv_ss == -2) { lv_ss = lv("DH8D_FAIL_START_SELECT"); lv_bfr = lv("DH8D_BUS_FAULT_RESET"); }
    bool &ss_hid = ss_hidden;
    const int ssf = (int)std::lround(lvg(lv_ss));
    if (ssf < 1 || (ssf == 2 && (!on(DC_GEN1) || !on(DC_GEN2)))) ss_hid = false;
    else if (lvg(lv_bfr) > 0.5 && !on(DC_EXT) && !on(AC_EXT)) { ss_hid = ssf == 2; if (ssf == 1) lvs(lv_ss, 0); }
    const bool ssl = ssf >= 1 && !ss_hid && (en.running[0] || en.running[1]);
    lamp(START_PB, dc && (st || sel > 0 || stk || ssl || EC[0].sel_t > 0 || EC[1].sel_t > 0) ? 1 : 0);
    lamp2(START_PB, dc && st ? 1 : 0);
    lvs(lv_sel_eng, sel);   // engine number for readers; writers use L:DH8D_START_SEL_POS
  }
  for (int i = 0; i < 2; i++) {
    lvs(lv_eng_x[i], PW.starter_rest[i]); lvs(lv_eng_x[2 + i], PW.starter_exc[i]); lvs(lv_eng_x[4 + i], PW.hot_start[i]);
    lvs(lv_eng_x[6 + i], PW.shutdown_early[i]); lvs(lv_eng_x[8 + i], PW.start_t[i]);
  }
}

// ---- state slots (keep.h)
DH8D_KEEP(engines) {
  KEEP(ss_hidden);
  if (k.save) for (int i = 0; i < 2; i++) { sl_n1[i] = ER[i].nh; sl_np[i] = ER[i].np; sl_beta[i] = a_pbeta[i].get(); sl_comb[i] = ER[i].comb; }
  KEEP(sl_n1, sl_np, sl_beta, sl_comb, prop_ang, trq_fast, np_own, fv_t, cl_t, cl_miss, fp_t, fp_tries);
  for (int i = 0; i < 2; i++) {
    char n[12];
    std::snprintf(n, sizeof n, "model%d", i + 1); k.block(n, &MD[i], sizeof MD[i]);
    std::snprintf(n, sizeof n, "start%d", i + 1); k.block(n, &EC[i], sizeof EC[i]);
    std::snprintf(n, sizeof n, "drive%d", i + 1); k.block(n, &AC[i], sizeof AC[i]);
    std::snprintf(n, sizeof n, "rdnp%d", i + 1); k.block(n, &RDN[i], sizeof RDN[i]);
    std::snprintf(n, sizeof n, "spin%d", i + 1); k.block(n, &SPN[i], sizeof SPN[i]);
    std::snprintf(n, sizeof n, "fthr%d", i + 1); k.block(n, &FTH[i], sizeof FTH[i]);
    std::snprintf(n, sizeof n, "wind%d", i + 1); k.block(n, &WMS[i], sizeof WMS[i]);
    std::snprintf(n, sizeof n, "point%d", i + 1); k.block(n, &PPT[i], sizeof PPT[i]);
  }
  Eng &e = S.en;
  KEEP(e.nh, e.nl, e.np, e.trq, e.itt, e.ff, e.oil_t, e.oil_p, e.running, e.starting, e.feathered);
  if (k.save) return;
  load_hold[0] = load_hold[1] = 0;
  for (int i = 0; i < 2; i++) {                            // the simulator's engine is brought to the same point at once, no start and no run-down
    const double np = EA[i].np.get(); const bool fast = std::fabs(np - sl_np[i]) < 0.08 * std::fmax(500, sl_np[i]);   // (read before anything is written)
    sl_ok[i] = (EA[i].comb.get() > 0.5) == sl_comb[i] && (!sl_comb[i] || k.gnd || (fast && std::fabs(EA[i].n1.get() - sl_n1[i]) < 4));
    EA[i].comb.set(sl_comb[i] ? 1 : 0);
    if (!sl_comb[i]) { EA[i].n1.set(sl_n1[i]); EA[i].np.set(0); sl_cov[i] = 0; }   // it stands at once
    else {
      if (!fast) sl_hold[i] = 0.3;
      sl_md[i] = MD[i]; sl_pl[i] = PW.pl[i]; sl_cov[i] = 1; sl_gnd = k.gnd; sl_cov_t[i] = sl_age[i] = 0;
    }
    AC[i].off_t = sl_comb[i] ? 0 : 1e9;
    AC[i].nh_prev = -1; AC[i].np_prev = -1;
  }
}
bool slot_engines_coming() { return sl_up(0) || sl_up(1); }      // its propellers still run up
bool slot_engines_there() { return sl_ok[0] && sl_ok[1]; }   // the simulator's engines run as they did when the state was saved
// ---- end of state slots

}  // namespace dh8d

DH8D_SYSTEM(engines, ::dh8d::O_ENG, ::dh8d::init, ::dh8d::update)
