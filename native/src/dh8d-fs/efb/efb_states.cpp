#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include "../cb.h"
#include "../coldsoak.h"
#include "../dh8d_radio.h"
#include "../gear_alt.h"
#include "../rec.h"
#include "../sys.h"
#include "efb.h"
#include "../walk.h"
#include "../../core/core_int.h"
#include "../../sys/misc/work_file.h"

namespace dh8d {
namespace efb {

const char *const kStateName[ST_N] = {"Cold & dark", "Turnaround (APU)", "Ready for taxi", "Ready for takeoff"};
const char *const kStateDesc[ST_N] = {
    "Everything off, batteries off, parking brake set, control lock on.",
    "Batteries, APU with generator and bleed, displays and avionics on, engines off, control lock on.",
    "Engines started (2 then 1), CL MIN 850, generators on line, APU off, taxi light, control lock on.",
    "Ready for taxi plus control lock off, flaps, takeoff trim, CL MAX 1020, transponder TA/RA, takeoff lights, data sent."};

enum Op { J_MSG, J_SET, J_PULSE, J_WAIT, J_UNTIL, J_KEV, J_FLAPS_TO, J_COLD_ALL, J_SKIPIF, J_PERF, J_TRIM_TO, J_PERF_LIVE, J_DOORS, J_END_OP };
struct Step { Op op; const char *a; double v; };
#define S_(op, a, v) {op, a, (double)(v)}

// conditions (UNTIL / SKIPIF): a = name
static bool cond(const char *c) {
  if (!std::strcmp(c, "apu")) return S.en.apu_run;
  if (!std::strcmp(c, "nh1")) return S.en.nh[0] > 10;
  if (!std::strcmp(c, "nh2")) return S.en.nh[1] > 10;
  if (!std::strcmp(c, "run1")) return S.en.running[0];
  if (!std::strcmp(c, "run2")) return S.en.running[1];
  if (!std::strcmp(c, "both")) return S.en.running[0] && S.en.running[1];
  return true;
}

static AV a_st_oat{"AMBIENT TEMPERATURE", "celsius", 0}, a_st_alt{"PLANE ALTITUDE", "feet", 0}, a_st_qnh{"SEA LEVEL PRESSURE", "millibars", 0};

static const Step kPower[] = {
  S_(J_MSG, "Batteries and DC power", 0),
  S_(J_TRIM_TO, "", 0),
  S_(J_KEV, "PARKING_BRAKE_SET", 1), S_(J_SET, "DH8D_GUST_LOCK", 1),
  S_(J_SET, "DH8D_BATT_MASTER", 1), S_(J_SET, "DH8D_MAIN_BATT", 1), S_(J_SET, "DH8D_AUX_BATT", 1), S_(J_SET, "DH8D_STBY_BATT", 1), S_(J_WAIT, "", 1),
  S_(J_SET, "DH8D_DC_GEN1", 1), S_(J_SET, "DH8D_DC_GEN2", 1), S_(J_SET, "DH8D_AC_GEN1", 1), S_(J_SET, "DH8D_AC_GEN2", 1),
  S_(J_MSG, "Displays and lighting", 0),
  S_(J_SET, "DH8D_PFD1_FMT", 1), S_(J_SET, "DH8D_PFD2_FMT", 1), S_(J_SET, "DH8D_MFD1_FMT", 1), S_(J_SET, "DH8D_MFD2_FMT", 1),
  S_(J_SET, "DH8D_EFIS_BRT1", 18), S_(J_SET, "DH8D_EFIS_BRT2", 18), S_(J_SET, "DH8D_MFD_BRT1", 18), S_(J_SET, "DH8D_MFD_BRT2", 18), S_(J_SET, "DH8D_ED_BRT", 18), S_(J_SET, "DH8D_LT_PANEL", 12),
  S_(J_SET, "DH8D_LT_NAV", 1), S_(J_SET, "DH8D_SIGN_NOSMOKE", 1), S_(J_SET, "DH8D_LT_EMER", 1), S_(J_SET, "DH8D_ANTI_SKID", 1), S_(J_SET, "DH8D_ANTISKID_OFF", 0),
  S_(J_SET, "DH8D_IGN1", 1), S_(J_SET, "DH8D_IGN2", 1), S_(J_SET, "DH8D_FUEL_XFER", 1), S_(J_SET, "DH8D_PACK", 1), S_(J_SET, "DH8D_BLEED_FLOW", 1),
  S_(J_MSG, "APU start", 0),
  S_(J_SKIPIF, "apu", 4),
  S_(J_SET, "DH8D_APU_PWR", 1), S_(J_WAIT, "", 6), S_(J_PULSE, "DH8D_APU_START", 0), S_(J_UNTIL, "apu", 45),
  S_(J_SET, "DH8D_APU_PWR", 1), S_(J_SET, "DH8D_APU_GEN", 1), S_(J_SET, "DH8D_APU_BL", 1),
  S_(J_END_OP, "", 0)};

static const Step kEngines[] = {
  S_(J_MSG, "Doors closed", 0), S_(J_DOORS, "", 0),
  S_(J_MSG, "Engine 2 start", 0),
  S_(J_SET, "DH8D_LT_ACOL", 1), S_(J_SET, "DH8D_SIGN_BELTS", 1),
  S_(J_SKIPIF, "run2", 6),
  S_(J_SET, "DH8D_START_SEL_POS", 0), S_(J_WAIT, "", 1), S_(J_PULSE, "DH8D_START_PB", 0), S_(J_UNTIL, "nh2", 25), S_(J_SET, "DH8D_CL2", 1), S_(J_UNTIL, "run2", 70),
  S_(J_MSG, "Engine 1 start", 0),
  S_(J_SKIPIF, "run1", 6),
  S_(J_SET, "DH8D_START_SEL_POS", 2), S_(J_WAIT, "", 1), S_(J_PULSE, "DH8D_START_PB", 0), S_(J_UNTIL, "nh1", 25), S_(J_SET, "DH8D_CL1", 1), S_(J_UNTIL, "run1", 70),
  S_(J_SET, "DH8D_START_SEL_POS", 1),
  S_(J_MSG, "After start", 0),
  S_(J_SET, "DH8D_CL1", 2), S_(J_SET, "DH8D_CL2", 2), S_(J_WAIT, "", 2),
  S_(J_SET, "DH8D_DC_EXT", 0), S_(J_SET, "DH8D_AC_EXT", 0), S_(J_SET, "DH8D_GPU_DC", 0), S_(J_SET, "DH8D_GPU_AC", 0), S_(J_SET, "DH8D_GND_AIR", 0),   // the generators carry the aircraft: ground power and ground air off and away
  S_(J_SET, "DH8D_BLEED1", 1), S_(J_SET, "DH8D_BLEED2", 1), S_(J_SET, "DH8D_APU_BL", 0), S_(J_SET, "DH8D_APU_GEN", 0), S_(J_WAIT, "", 3), S_(J_SET, "DH8D_APU_PWR", 0),
  S_(J_SET, "DH8D_PITOT1", 1), S_(J_SET, "DH8D_PITOT2", 1), S_(J_SET, "DH8D_PITOT_STBY", 1),
  S_(J_SET, "DH8D_STBY_HYD", 1), S_(J_SET, "DH8D_PTU_CNTRL", 1),
  S_(J_SET, "DH8D_NWS_ARM", 1), S_(J_SET, "DH8D_LT_TAXI", 1),
  S_(J_END_OP, "", 0)};

static const Step kTakeoff[] = {
  S_(J_MSG, "Before takeoff", 0),
  S_(J_SET, "DH8D_GUST_LOCK", 0),
  S_(J_PERF, "", 0), S_(J_FLAPS_TO, "", 0), S_(J_TRIM_TO, "", 0), S_(J_WAIT, "", 2),
  S_(J_SET, "DH8D_CL1", 4), S_(J_SET, "DH8D_CL2", 4), S_(J_SET, "DH8D_XPDR_MODE", 4),
  S_(J_SET, "DH8D_LT_LDG_APPR", 1), S_(J_SET, "DH8D_LT_LDG_FLARE", 1), S_(J_SET, "DH8D_LT_TAXI", 1), S_(J_SET, "DH8D_LT_ACOL", 2),
  S_(J_SET, "DH8D_LT_LOGO", 1), S_(J_SET, "DH8D_SIGN_BELTS", 1), S_(J_WAIT, "", 1),
  S_(J_SET, "DH8D_AUX_PUMP1", 1), S_(J_SET, "DH8D_AUX_PUMP2", 1), S_(J_SET, "DH8D_AUTOFEATHER", 1), S_(J_SET, "DH8D_STBY_HYD", 1), S_(J_SET, "DH8D_PTU_CNTRL", 1),
  S_(J_SET, "DH8D_BLEED_FLOW", 0), S_(J_SET, "DH8D_SPLR_FLT_TAXI", 1),
  S_(J_END_OP, "", 0)};

// runway start (L:DH8D_SPAWN 3 from dh8d_core.cpp: engines running on a runway, flight-ready switches already set, parking
// brake held): the "Ready for takeoff" part only, with the performance inputs taken from the aircraft
static const Step kRwySpawn[] = {
  S_(J_MSG, "Runway start: takeoff set-up", 0),
  S_(J_SET, "DH8D_GUST_LOCK", 0),
  S_(J_PERF_LIVE, "", 0), S_(J_PERF, "", 0), S_(J_FLAPS_TO, "", 0), S_(J_TRIM_TO, "", 0), S_(J_WAIT, "", 1),
  S_(J_SET, "DH8D_CL1", 4), S_(J_SET, "DH8D_CL2", 4), S_(J_SET, "DH8D_XPDR_MODE", 4),
  S_(J_SET, "DH8D_LT_LDG_APPR", 1), S_(J_SET, "DH8D_LT_LDG_FLARE", 1), S_(J_SET, "DH8D_LT_TAXI", 1), S_(J_SET, "DH8D_LT_ACOL", 2),
  S_(J_SET, "DH8D_LT_LOGO", 1), S_(J_SET, "DH8D_SIGN_BELTS", 1), S_(J_WAIT, "", 1),
  S_(J_SET, "DH8D_AUX_PUMP1", 1), S_(J_SET, "DH8D_AUX_PUMP2", 1), S_(J_SET, "DH8D_AUTOFEATHER", 1), S_(J_SET, "DH8D_STBY_HYD", 1), S_(J_SET, "DH8D_PTU_CNTRL", 1),
  S_(J_SET, "DH8D_BLEED_FLOW", 0), S_(J_SET, "DH8D_SPLR_FLT_TAXI", 1),
  S_(J_END_OP, "", 0)};

static const Step kCold[] = {
  S_(J_MSG, "Shutting everything down", 0),
  S_(J_KEV, "PARKING_BRAKE_SET", 1), S_(J_KEV, "THROTTLE1_SET", 0), S_(J_KEV, "THROTTLE2_SET", 0),
  S_(J_SET, "DH8D_CL1", 0), S_(J_SET, "DH8D_CL2", 0), S_(J_WAIT, "", 2),
  S_(J_COLD_ALL, "", 0), S_(J_SET, "DH8D_LT_EMER", 0), S_(J_SET, "DH8D_ANTI_SKID", 0), S_(J_SET, "DH8D_GUST_LOCK", 1), S_(J_KEV, "FLAPS_UP", 0),
  S_(J_END_OP, "", 0)};

static const Step *const kJob[ST_N][3] = {{kCold, nullptr, nullptr}, {kPower, nullptr, nullptr}, {kPower, kEngines, nullptr}, {kPower, kEngines, kTakeoff}};

// ---- runner -------------------------------------------------------------------------------------------------------------
static const Step *g_steps[128];
static int g_n = 0, g_i = 0, g_kind = -1;
static double g_t = 0;     // time in the current step
static int g_phase = 0;
static char g_msg[96] = "";
static unsigned g_miss = 0;                 // bit 0 APU, 1 engine 1, 2 engine 2
static int g_last = 0, g_last_kind = -1;    // last outcome: 0 none, 1 done, 2 incomplete, 3 cancelled
static double g_last_t = -1e9;
static char g_last_note[96] = "";
static unsigned miss_bit(const char *c) {
  if (!std::strcmp(c, "apu")) return 1;
  if (!std::strcmp(c, "nh1") || !std::strcmp(c, "run1")) return 2;
  if (!std::strcmp(c, "nh2") || !std::strcmp(c, "run2")) return 4;
  if (!std::strcmp(c, "both")) return 6;
  return 0;
}
static double g_ready_t = 0, g_press_t = -1;   // APU wait: time READY, START re-press hold time (-1 none)
static int g_repress = 0;
static const char *apu_state_name() {
  static const char *const kSt[7] = {"OFF", "BIT", "READY", "STARTING", "RUN", "COOLDOWN", "RUN-DOWN"};
  const long v = std::lround(lget("DH8D_APU_STATE"));
  return v >= 0 && v < 7 ? kSt[v] : "?";
}
static void miss_text(unsigned m, char *b, int n) {
  b[0] = 0;
  static const char *const kWhat[3] = {"APU", "engine 2", "engine 1"};   // in job order: APU, engine 2, engine 1
  static const unsigned kBit[3] = {1, 4, 2};
  for (int k = 0; k < 3; k++)
    if (m & kBit[k]) { const int l = (int)std::strlen(b); std::snprintf(b + l, n - l, "%s%s", l ? ", " : "", kWhat[k]); }
}
int state_last(double *t, int *kind) { if (t) *t = g_last_t; if (kind) *kind = g_last_kind; return g_last; }
const char *state_last_note() { return g_last_note; }

static int count(const Step *s) { int n = 0; while (s[n].op != J_END_OP) n++; return n; }

static bool pl_load_block();   // panel restore at load: the load-time state is not applied over it
bool state_can_apply(int which, const char **why) {
  static const char *w;
  if (pl_load_block()) { w = "the saved panel state was restored instead"; if (why) *why = w; return false; }
  if (!stopped_on_ground()) { w = "Only on the ground with the aircraft stopped"; if (why) *why = w; return false; }
  if (which >= ST_TAXI && fuel_now() < 150) { w = "Not enough fuel for an engine start"; if (why) *why = w; return false; }
  if (which < 0 || which >= ST_N) return false;
  return true;
}
void state_apply(int which) {
  const char *why = nullptr;
  if (!state_can_apply(which, &why)) { toast(T_WARN, "%s", why ? why : "Not possible now"); return; }
  g_n = 0;
  if (which == ST_TURN && (S.en.running[0] || S.en.running[1])) for (int i = 0, n = count(kCold); i < n && g_n < 128; i++) g_steps[g_n++] = &kCold[i];
  for (int k = 0; k < 3; k++) {
    const Step *s = kJob[which][k];
    if (!s) break;
    for (int i = 0, n = count(s); i < n && g_n < 128; i++) g_steps[g_n++] = &s[i];
  }
  g_i = 0; g_t = 0; g_phase = 0; g_kind = which; g_miss = 0;
  S.di.tcas[0] = S.di.tcas[1] = true;     // every state starts with the traffic on both navigation displays
  if (which != ST_COLD) { cold_clear(); walk::clear(); }     // these states are an aircraft that has been running
  { int n = 0; for (int i = 0; i < CB_COUNT; i++) if (!cb_in(i)) { cb_set(i, true); n++; } if (n) dh8::log("efb: state job pushed %d circuit breakers in", n); }
  std::snprintf(g_msg, sizeof g_msg, "%s", kStateName[which]);
  dh8::log("efb: state job %s (%d steps)", kStateName[which], g_n);
}
void state_cancel() {
  if (g_kind >= 0) { toast(T_INFO, "Aircraft state job cancelled"); g_last = 3; g_last_kind = g_kind; g_last_t = now(); g_last_note[0] = 0; }
  g_kind = -1; g_n = 0;
}
bool state_busy() { return g_kind >= 0 || slot_running(); }
int state_kind() { return g_kind; }
const char *state_step() { return g_kind >= 0 ? g_msg : ""; }
float state_progress() { return g_n ? (float)g_i / g_n : 0.f; }

static void set_l(const char *name, double v) {
  int id = lvid(name);
  if (id < 0) { dh8::log("efb: state job - no control %s", name); return; }
  dh8::lvar_set(id, v);
}
static void cold_all() {
  for (int i = 0; i < CTL_COUNT; i++) {
    const CtlDef &d = kCtl[i];
    if (d.kind == CK_LAMP || d.kind == CK_ENC || !d.lvar) continue;
    int id = dh8::lvar_id(d.lvar);
    if (id >= 0) dh8::lvar_set(id, i == EMER_BRAKE ? 1 : d.def);
    if (d.kind == CK_GT2 && d.aux) { int c = dh8::lvar_id(d.aux); if (c >= 0) dh8::lvar_set(c, 0); }
  }
}

// ---- take-off trim ---------------------------------------------------------------------------------------------------------
// trim for the live CG, the law of the load sheet (efb_lb.cpp: 1 deg NU at 36 % MAC .. 5 deg at 13.8 %, clamped 0.5..5.5), inside the band of the
// take-off warning (stall.cpp: 0.25..5.75 deg NU); ELEVATOR TRIM PCT 1.0 = 12 deg nose up
static AV a_tt_pct{"ELEVATOR TRIM PCT", "percent over 100", 0}, a_tt_pos{"ELEVATOR TRIM POSITION", "degrees", 0};
static double g_tt_deg = -1, g_tt_t = 0;
static double trim_takeoff() {
  LbLive o; lb_live(o);
  const double cg = o.cg > 5 && o.cg < 60 ? o.cg : 25;
  g_tt_deg = clamp(1.0 + (36 - cg) / 22.2 * 4.0, 0.5, 5.5); g_tt_t = now();
  kev("ELEVATOR_TRIM_SET", std::round(g_tt_deg / 12.0 * 16383));
  dh8::log("efb: takeoff trim %.1f deg NU for CG %.1f %% MAC", g_tt_deg, cg);
  return g_tt_deg;
}
static void trim_takeoff_check() {      // the event is refused while the trim has no power: then the position is written once
  if (g_tt_deg < 0 || now() - g_tt_t < 1.0) return;
  if (S.on_ground && std::fabs(a_tt_pct.get() * 12 - g_tt_deg) > 0.1) a_tt_pos.set(g_tt_deg);
  g_tt_deg = -1;
}

// ---- runway start ----------------------------------------------------------------------------------------------
// dh8d_core.cpp publishes the spawn kind 2 s after boot; 3 s in, a runway start runs kRwySpawn as the "Ready for takeoff" job
// (progress / result on Ground Services > Aircraft state). Once per flight (module instance).
static void spawn_update() {
  static bool done = false;
  if (done || now() < 3.0) return;
  done = true;
  const int sp = (int)std::lround(lget("DH8D_SPAWN"));
  // the simulator starts with the trim at about zero, outside the green band: an aircraft that loads on the ground has the take-off trim set
  { const double td = a_tt_pct.get() * 12; if (S.on_ground && (td < 0.5 || td > 5.5)) trim_takeoff(); }
  if (sp != 3 || !S.on_ground || g_kind >= 0) return;
  g_n = 0;
  for (int i = 0, n = count(kRwySpawn); i < n && g_n < 128; i++) g_steps[g_n++] = &kRwySpawn[i];
  g_i = 0; g_t = 0; g_phase = 0; g_kind = ST_TAKEOFF; g_miss = 0;
  std::snprintf(g_msg, sizeof g_msg, "%s", "Runway start");
  toast(T_INFO, "Runway start: setting up for takeoff (flaps, trim, speeds, transponder) - parking brake stays set");
  dh8::log("efb: runway start - takeoff set-up job (%d steps)", g_n);
}

}  // namespace efb
void ctl_put(Ctl c, double v);   // dh8d_core.cpp: position without a transition
namespace efb {
static const char *const kPanelSav = "dh8d_panel.sav", *const kPanelPark = "dh8d_panel_parked.sav", *const kPanelCfg = "dh8d_panel.cfg";
static AV a_pl_lat{"PLANE LATITUDE", "degrees", 0}, a_pl_lon{"PLANE LONGITUDE", "degrees", 0};
static AV a_pl_fq[2] = {{"FUEL TANK LEFT MAIN QUANTITY", "gallons", 0}, {"FUEL TANK RIGHT MAIN QUANTITY", "gallons", 0}};
static AV a_pl_com_a[2] = {{"COM ACTIVE FREQUENCY", "Hz", 1}, {"COM ACTIVE FREQUENCY", "Hz", 2}};
static AV a_pl_com_s[2] = {{"COM STANDBY FREQUENCY", "Hz", 1}, {"COM STANDBY FREQUENCY", "Hz", 2}};
static AV a_pl_nav_a[2] = {{"NAV ACTIVE FREQUENCY", "Hz", 1}, {"NAV ACTIVE FREQUENCY", "Hz", 2}};
static AV a_pl_nav_s[2] = {{"NAV STANDBY FREQUENCY", "Hz", 1}, {"NAV STANDBY FREQUENCY", "Hz", 2}};
static AV a_pl_adf[2] = {{"ADF ACTIVE FREQUENCY", "Hz", 1}, {"ADF ACTIVE FREQUENCY", "Hz", 2}};
static AV a_pl_xpdr{"TRANSPONDER CODE", "number", 1};
static const double PL_KG_PER_GAL = 3.039;   // efb_ground.cpp
static int g_pl_restore = -1;                 // option, -1 = not read yet
static double g_pl_saved_t = -1, g_pl_restored_t = -1e9;
static int g_pl_restored_kind = 0;            // 1 parked, 2 resume
static char g_pl_last[24576];                 // text of the last write (skip identical writes)
static int g_pl_last_n = 0;
static char g_pl_park_last[24576];
static int g_pl_park_last_n = 0;

static bool pl_saved(const CtlDef &d, int i) {
  if (!d.lvar) return false;
  switch (d.kind) { case CK_T2: case CK_T3: case CK_GT2: case CK_PB: case CK_KNOB: case CK_LEVER: break; default: return false; }
  if (!std::strncmp(d.id, "FG_", 3)) return false;   // FGCP buttons: every change is a press (afcs.cpp)
  return i != EMER_BRAKE && i != ALT_FTHR1 && i != ALT_FTHR2 && i != GEAR_ALT_NOSE_REL && i != OPN_HATCH && i != OPN_HATCH_HDL && i != OPN_ROPE;
}
static int pl_text(char *b, int n) {
  int k = 0;
  auto put_s = [&](const char *f, auto... a) { if (k < n - 1) { const int w = std::snprintf(b + k, n - k, f, a...); if (w > 0) k = k + w < n ? k + w : n - 1; } };
  const bool run = S.en.running[0] || S.en.running[1];
  put_s("dh8dpanel 2\nctx %d %d %d %.6f %.6f %.0f\n", S.on_ground ? 1 : 0, stopped_on_ground() ? 1 : 0, run ? 1 : 0, a_pl_lat.get(), a_pl_lon.get(), S.alt);
  put_s("fuel %.0f\n", (a_pl_fq[0].get() + a_pl_fq[1].get()) * PL_KG_PER_GAL);
  put_s("radio %.0f %.0f %.0f %.0f %.0f %.0f %.0f %.0f %.0f %.0f\n", a_pl_com_a[0].get(), a_pl_com_s[0].get(), a_pl_com_a[1].get(), a_pl_com_s[1].get(),
        a_pl_nav_a[0].get(), a_pl_nav_s[0].get(), a_pl_nav_a[1].get(), a_pl_nav_s[1].get(), a_pl_adf[0].get(), a_pl_adf[1].get());
  put_s("xpdr %.0f\n", a_pl_xpdr.get());
  for (int i = 0; i < CTL_COUNT; i++) {
    const CtlDef &d = kCtl[i];
    if (!pl_saved(d, i)) continue;
    double cv = -1;
    if (d.kind == CK_GT2 && d.aux) cv = dh8::lvar_get(dh8::lvar_id(d.aux));
    put_s("c %s %.6g %.6g\n", d.lvar, i == GEAR_ALT_REL ? 0 : ctl((Ctl)i), cv);   // the release handle goes back by itself, its door is saved
  }
  put_s("ga %d\n", gear_alt_bits());
  for (int f = 0; f < kFailN; f++) if (fail_is(f)) put_s("f %s\n", kFail[f].key);
  for (int i = 0; i < CB_COUNT; i++) if (!cb_in(i)) put_s("b %s %d\n", CBD[i].key, cb_tripped(i) ? 2 : 1);
  put_s("end\n");
  return k;
}
static bool pl_write(const char *name, const char *b, int n) {
  FILE *f = dh8::misc::open_work_file(name, "wb");
  if (!f) return false;
  const bool ok = std::fwrite(b, 1, (size_t)n, f) == (size_t)n;
  std::fclose(f);
  return ok;
}
static int panel_ver(const char *b) {   // "<name>panel N": 1 or 2, 0 = not a panel file (any program name in front)
  const char *k = std::strstr(b, "panel ");
  return k && k - b < 12 && (k[6] == '1' || k[6] == '2') ? k[6] - '0' : 0;
}
static int pl_read(const char *name, char *b, int cap) {
  FILE *f = dh8::misc::open_work_file(name, "rb");
  if (!f) return 0;
  const size_t n = std::fread(b, 1, (size_t)cap - 1, f);
  std::fclose(f);
  b[n] = 0;
  return panel_ver(b) ? (int)n : 0;
}
static void pl_opt_read() {
  g_pl_restore = 0;
  FILE *f = dh8::misc::open_work_file(kPanelCfg, "rb");
  if (!f) return;
  char b[64] = {0};
  const size_t n = std::fread(b, 1, sizeof b - 1, f);
  std::fclose(f);
  b[n] = 0;
  g_pl_restore = std::strstr(b, "restore 1") ? 1 : 0;
}
bool panel_restore_on() { if (g_pl_restore < 0) pl_opt_read(); return g_pl_restore == 1; }
void panel_restore_set(bool on) {
  g_pl_restore = on ? 1 : 0;
  const char *t = on ? "restore 1\n" : "restore 0\n";
  pl_write(kPanelCfg, t, (int)std::strlen(t));
}
struct PlCtx { int gnd = 0, stp = 0, run = 0; double lat = 0, lon = 0, alt = 0, fuel = -1; bool ok = false; };
static PlCtx pl_ctx(const char *b) {
  PlCtx c;
  const char *p = std::strstr(b, "\nctx ");
  if (p && std::sscanf(p + 5, "%d %d %d %lf %lf %lf", &c.gnd, &c.stp, &c.run, &c.lat, &c.lon, &c.alt) == 6) c.ok = true;
  const char *q = std::strstr(b, "\nfuel ");
  if (q) c.fuel = std::atof(q + 6);
  return c;
}
static unsigned pl_bcd(unsigned v) { unsigned r = 0, s = 0; while (v) { r |= (v % 10) << s; v /= 10; s += 4; } return r; }
// apply a snapshot text; fuel only for a parked restore. Returns the number of controls set.
static int pl_apply(char *b, bool fuel) {
  int nc = 0, nf = 0;
  const bool v1 = panel_ver(b) == 1 && !pl_ctx(b).run;   // before the first line is cut below
  for (int k = 0; k < kFailN; k++) fail_set(k, false);
  { const char *g = std::strstr(b, "\nga "); gear_alt_restore(g ? std::atoi(g + 4) : 0); }
  for (int i = 0; i < CB_COUNT; i++) if (!cb_in(i)) cb_restore(i, 0);
  for (char *ln = b, *nx = nullptr; ln && *ln; ln = nx) {
    nx = std::strchr(ln, '\n');
    if (nx) *nx++ = 0;
    if (ln[0] == 'c' && ln[1] == ' ') {
      char name[64]; double v = 0, cv = -1;
      if (std::sscanf(ln + 2, "%63s %lf %lf", name, &v, &cv) < 2) continue;
      for (int i = 0; i < CTL_COUNT; i++) {
        const CtlDef &d = kCtl[i];
        if (!d.lvar || std::strcmp(d.lvar, name) || !pl_saved(d, i)) continue;
        if (v1 && v < 0.5 && (i == DC_GEN1 || i == DC_GEN2 || i == AC_GEN1 || i == AC_GEN2)) break;
        ctl_put((Ctl)i, clamp(v, -1000, 1000));   // the value this control had (continuous knobs keep their fraction)
        if (d.kind == CK_GT2 && d.aux && cv >= 0) dh8::lvar_set(dh8::lvar_id(d.aux), cv);
        nc++;
        break;
      }
    } else if (ln[0] == 'f' && ln[1] == ' ') {
      for (int k = 0; k < kFailN; k++) if (!std::strcmp(kFail[k].key, ln + 2)) { fail_set(k, true); nf++; break; }
    } else if (ln[0] == 'b' && ln[1] == ' ') {
      char name[48]; int st = 0;
      if (std::sscanf(ln + 2, "%47s %d", name, &st) == 2) for (int i = 0; i < CB_COUNT; i++) if (!std::strcmp(CBD[i].key, name)) { cb_restore(i, st); break; }
    } else if (!std::strncmp(ln, "radio ", 6)) {
      double r[10] = {0};
      if (std::sscanf(ln + 6, "%lf %lf %lf %lf %lf %lf %lf %lf %lf %lf", &r[0], &r[1], &r[2], &r[3], &r[4], &r[5], &r[6], &r[7], &r[8], &r[9]) == 10) {
        static const char *const kEv[8] = {"COM_RADIO_SET_HZ", "COM_STBY_RADIO_SET_HZ", "COM2_RADIO_SET_HZ", "COM2_STBY_RADIO_SET_HZ",
                                           "NAV1_RADIO_SET_HZ", "NAV1_STBY_SET_HZ", "NAV2_RADIO_SET_HZ", "NAV2_STBY_SET_HZ"};
        for (int e = 0; e < 8; e++) if (r[e] > 1e5) kev(kEv[e], r[e]);
        rad_set_adf(0, r[8]); rad_set_adf(1, r[9]);
      }
    } else if (!std::strncmp(ln, "xpdr ", 5)) {
      const int x = std::atoi(ln + 5);
      if (x > 0 && x <= 7777) kev("XPNDR_SET", pl_bcd((unsigned)x));   // octal digits written as decimal -> BCO16
    } else if (fuel && !std::strncmp(ln, "fuel ", 5)) {
      const double kg = std::atof(ln + 5);
      if (kg >= 0 && kg < 6000) { a_pl_fq[0].set(kg / 2 / PL_KG_PER_GAL); a_pl_fq[1].set(kg / 2 / PL_KG_PER_GAL); }
    }
  }
  dh8::log("efb: panel restore - %d controls, %d failures%s", nc, nf, fuel ? ", fuel" : "");
  return nc;
}
static char g_pl_buf[24576];
// which snapshot fits the aircraft now: 1 parked, 2 resume, 0 none (why)
static int pl_pick(const char **why) {
  const bool run = S.en.running[0] || S.en.running[1];
  if (S.on_ground && stopped_on_ground() && !run) {
    if (pl_read(kPanelPark, g_pl_buf, sizeof g_pl_buf)) return 1;
    *why = "no parked panel state saved yet (it is saved while parked with the engines off)";
    return 0;
  }
  if (!pl_read(kPanelSav, g_pl_buf, sizeof g_pl_buf)) { *why = "no panel state saved yet"; return 0; }
  const PlCtx c = pl_ctx(g_pl_buf);
  if (!c.ok) { *why = "the saved panel state is unreadable"; return 0; }
  double dl = a_pl_lon.get() - c.lon; dl -= 360 * std::floor((dl + 180) / 360);
  const double la = a_pl_lat.get(), dn = (la - c.lat) * 60, de = dl * 60 * std::cos(la * 0.017453293);
  if (dn * dn + de * de > 4 || std::fabs(S.alt - c.alt) > 1500) { *why = "it was saved at another place"; return 0; }
  if ((c.gnd != 0) != S.on_ground) { *why = c.gnd ? "it was saved on the ground" : "it was saved in flight"; return 0; }
  if ((c.run != 0) != run) { *why = c.run ? "it was saved with the engines running" : "it was saved with the engines off"; return 0; }
  return 2;
}
bool panel_restore_now(const char **why) {
  static const char *w;
  w = nullptr;
  if (state_busy()) { w = "an aircraft state job is running"; if (why) *why = w; return false; }
  const int k = pl_pick(&w);
  if (!k) { if (why) *why = w; return false; }
  pl_apply(g_pl_buf, k == 1);
  g_pl_restored_t = now(); g_pl_restored_kind = k;
  return true;
}
bool panel_save_now() {
  static char b[24576];
  const int n = pl_text(b, sizeof b);
  const bool ok = pl_write(kPanelSav, b, n);
  if (ok) { std::memcpy(g_pl_last, b, (size_t)n); g_pl_last_n = n; g_pl_saved_t = now(); }
  const bool run = S.en.running[0] || S.en.running[1];
  if (ok && S.on_ground && stopped_on_ground() && !run && (g_pl_park_last_n != n || std::memcmp(g_pl_park_last, b, (size_t)n))) {
    if (pl_write(kPanelPark, b, n)) { std::memcpy(g_pl_park_last, b, (size_t)n); g_pl_park_last_n = n; }
  }
  return ok;
}
double panel_saved_ago() { return g_pl_saved_t < 0 ? -1 : now() - g_pl_saved_t; }
int panel_restored() { return now() - g_pl_restored_t < 30 ? g_pl_restored_kind : 0; }
static bool pl_load_block() { return g_pl_restored_kind && now() < 12 && now() - g_pl_restored_t < 3; }
static void panel_update() {
  static bool load_done = false;
  static double next_save = 20;
  if (!load_done && now() >= 3.5) {
    load_done = true;
    if (panel_restore_on() && SET.def_state < LOAD_SLOT) {
      const char *why = nullptr;
      if (state_busy()) toast(T_INFO, "Saved panel state not restored: a takeoff set-up is running");
      else if (panel_restore_now(&why)) toast(T_OK, "Panel state restored (%s)", g_pl_restored_kind == 1 ? "parked: switches, fuel, radios, failures" : "switches, radios, failures");
      else toast(T_INFO, "Saved panel state not restored: %s", why ? why : "-");
    }
  }
  if (now() < next_save || state_busy()) return;
  next_save = now() + 30;
  static char b[24576];
  const int n = pl_text(b, sizeof b);
  const bool run = S.en.running[0] || S.en.running[1];
  const bool parked = S.on_ground && stopped_on_ground() && !run;
  if (n != g_pl_last_n || std::memcmp(b, g_pl_last, (size_t)n)) {
    if (pl_write(kPanelSav, b, n)) { std::memcpy(g_pl_last, b, (size_t)n); g_pl_last_n = n; g_pl_saved_t = now(); }
  }
  if (parked && (n != g_pl_park_last_n || std::memcmp(b, g_pl_park_last, (size_t)n))) {
    if (pl_write(kPanelPark, b, n)) { std::memcpy(g_pl_park_last, b, (size_t)n); g_pl_park_last_n = n; }
  }
}

static void job_update();
void states_update() {
  spawn_update();
  trim_takeoff_check();
  panel_update();
  job_update();
}
static void job_update() {
  if (g_kind < 0) return;
  if (!S.on_ground) {
    toast(T_WARN, "Aircraft state job stopped: airborne");
    g_last = 3; g_last_kind = g_kind; g_last_t = now(); std::snprintf(g_last_note, sizeof g_last_note, "stopped: airborne");
    g_kind = -1; return;
  }
  const double t = dt();
  // up to 8 instant steps per frame (switch sequences look like a crew flow, but quick)
  for (int guard = 0; guard < 8 && g_kind >= 0; guard++) {
    if (g_i >= g_n) {
      SX.lock_clr[2] = true;                                             // flaps set while the pumps were still coming up must not leave the flap control unit locked
      g_last_kind = g_kind; g_last_t = now();
      if (g_miss) {
        char w[64]; miss_text(g_miss, w, sizeof w);
        std::snprintf(g_last_note, sizeof g_last_note, "%s did not come up", w);
        toast(T_WARN, "%s - incomplete: %s", kStateName[g_kind], g_last_note);
        g_last = 2;
      } else {
        toast(T_OK, "%s - done", kStateName[g_kind]);
        lset("DH8D_EFB_STATE", g_kind);
        g_last = 1; g_last_note[0] = 0;
      }
      g_kind = -1;
      return;
    }
    const Step &s = *g_steps[g_i];
    bool next = true;
    switch (s.op) {
      case J_MSG: std::snprintf(g_msg, sizeof g_msg, "%s", s.a); break;
      case J_SET: set_l(s.a, s.v); break;
      case J_DOORS: for (int d = 0; d < DR_N; d++) if (door_wanted(d)) door_request(d, false); chocks_set(false); break;   // nobody taxies with a door open or against the chocks
      case J_KEV: kev(s.a, s.v); break;
      case J_COLD_ALL: cold_all(); break;
      case J_PERF: perf_send_to(); break;
      case J_FLAPS_TO: {
        const int f = PIN.to_flap >= 15 ? 3 : PIN.to_flap >= 10 ? 2 : 1;   // handle 0 / 5 / 10 / 15 / 35 -> index 0..4
        kev("FLAPS_SET", std::round(f * 16383.0 / 4));
        break;
      }
      case J_TRIM_TO: {
        trim_takeoff();
        break;
      }
      case J_PERF_LIVE: {
        LbLive o; lb_live(o);
        if (o.tow > 15000) PIN.tow = std::round(o.tow);
        PIN.oat = std::round(a_st_oat.get()); PIN.qnh = std::round(a_st_qnh.get());
        PIN.elev_ft = std::round(a_st_alt.get() / 10) * 10;
        break;
      }
      case J_SKIPIF: if (cond(s.a)) g_i += (int)s.v; break;
      case J_WAIT: g_t += t; next = g_t >= s.v; break;
      case J_PULSE:
        if (g_phase == 0) { set_l(s.a, 1); g_phase = 1; g_t = 0; next = false; }
        else { g_t += t; next = g_t >= 0.6; if (next) set_l(s.a, 0); }
        break;
      case J_UNTIL:
        g_t += t;
        next = cond(s.a);
        if (!next && !std::strcmp(s.a, "apu")) {
          if (g_phase == 0) { g_ready_t = 0; g_repress = 0; g_press_t = -1; g_phase = 1; }
          if (g_press_t >= 0) { g_press_t += t; if (g_press_t >= 0.6) { set_l("DH8D_APU_START", 0); g_press_t = -1; } }
          else if (std::lround(lget("DH8D_APU_STATE")) == 2) {
            g_ready_t += t;
            if (g_ready_t >= 1.5 && g_repress < 3) {
              g_repress++; g_ready_t = 0; g_press_t = 0; set_l("DH8D_APU_START", 1);
              dh8::log("efb: state job - APU READY but not starting after %.0f s: START pressed again (%d)", g_t, g_repress);
            }
          } else g_ready_t = 0;
        }
        if (!next && g_t >= s.v) {
          if (g_press_t >= 0) { set_l("DH8D_APU_START", 0); g_press_t = -1; }
          dh8::log("efb: state job - %s not reached in %.0f s, continuing (APU state %s, NH %.0f / %.0f %%, running %d / %d)", s.a, s.v,
                    apu_state_name(), S.en.nh[0], S.en.nh[1], S.en.running[0] ? 1 : 0, S.en.running[1] ? 1 : 0);
          g_miss |= miss_bit(s.a); next = true;
        }
        if (next && g_press_t >= 0) { set_l("DH8D_APU_START", 0); g_press_t = -1; }
        break;
      default: break;
    }
    if (!next) return;
    g_i++; g_t = 0; g_phase = 0;
    if (s.op == J_WAIT || s.op == J_PULSE || s.op == J_UNTIL) return;   // timed steps end the frame
  }
}

}  // namespace efb
}  // namespace dh8d
