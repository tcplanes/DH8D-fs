#include <cstdio>
#include "rec.h"
#include "keep.h"
#include "sys.h"
#include "cb.h"
#include "../core/core_int.h"
#include "sound_mech.gen.h"

namespace dh8d {
namespace mech { void door_at(int ev); }

Doors DOORS;

static AV a_ip[3] = {{"INTERACTIVE POINT OPEN", "percent over 100", 0}, {"INTERACTIVE POINT OPEN", "percent over 100", 1},
                     {"INTERACTIVE POINT OPEN", "percent over 100", 2}};
static AV a_ex[3] = {{"EXIT OPEN", "percent over 100", 0}, {"EXIT OPEN", "percent over 100", 1}, {"EXIT OPEN", "percent over 100", 2}};
static AV a_gnd{"SIM ON GROUND", "bool", 0}, a_gs{"GROUND VELOCITY", "knots", 0}, a_wind{"AMBIENT WIND VELOCITY", "knots", 0};
static const char *const kFailLv[DR_N] = {"DH8D_FAIL_FUSELAGE_DOORS", "DH8D_FAIL_DOOR_AFT_PAX", "DH8D_FAIL_DOOR_AFT_BAGG", "DH8D_FAIL_DOOR_FWD_BAGG",
                                          "DH8D_FAIL_DOOR_EMER_EXIT", "DH8D_FAIL_DOOR_SVC_AFT", "DH8D_FAIL_INTERNAL_BAGG_DOOR"};   // 7..10: none
static const char *const kName[DR_N] = {"Forward passenger door (airstair)", "Aft passenger door", "Aft baggage door", "Forward baggage door",
                                        "Forward emergency exit (right)", "Aft service door (right)", "Forward internal baggage door",
                                        "Nose compartment, left upper", "Nose compartment, left lower", "Nose compartment, right upper", "Nose compartment, right lower"};
static const double kTravel = 5.0;   // s, own doors (estimate)
static const double kStairDown = 10.0, kStairUp = 11.0;      // s, the airstair door sinks on its damper and is heavy to pull up (estimate); flight_model.cfg interactive_point.0 runs at the same pace
static const double kWindMax = 65;   // kt: no external door is opened above it
static double seal = 4; static bool stair_shut = true, seal_flat = false; static int lv_seal = -1;   // airstair seal reservoir (closings left)
static int lv_cab = -1, cab_was = -1;      // L:DH8D_CAB_BAGDOOR = the internal baggage door in the cabin (click on the door); follows the tablet and the other way round
static int lv_mask = -1, lv_v[DR_N], lv_fail[DR_N], lv_own[DR_N];
static double tgt[DR_N], msfs_t[3] = {-10, -10, -10};
// MSFS moves its three doors slowly or not at all (battery off, engines running): they have a position of their own like the other doors, L:DH8D_DOOR_P0..2;
// MSFS still gets the toggle, so that its own services know.
static AV a_go[3] = {{"INTERACTIVE POINT GOAL", "percent over 100", 0}, {"INTERACTIVE POINT GOAL", "percent over 100", 1}, {"INTERACTIVE POINT GOAL", "percent over 100", 2}};
static AV a_run[2] = {{"GENERAL ENG COMBUSTION", "bool", 1}, {"GENERAL ENG COMBUSTION", "bool", 2}};
static int ms_was[3] = {-1, -1, -1}, lv_p[3];
static bool ip_was[3], go_ok = false;
static int ms_exp[3];                              // state MSFS was last told or seen to be in: a change to anything else came from outside
// handles
static const int H_N = 6;                          // exits 0..5
static const double kTurn = 1.0, kUnlock = 0.25, kGive = 0.14;    // s for the whole way; share of the way that still holds the door locked; way a held handle gives
static const double kDpMax = 0.25;                 // psi: a door is held in its frame by the cabin pressure
static double hdl[H_N]; static int give[H_N];      // give: 1 out, 2 back
static int lv_h[H_N], lv_low = -1; static bool low_on = true; static double t_up = 0;
static const Ctl kHdlKey[H_N] = {CAB_STAIRHDL, CAB_HDL_LH, CTL_COUNT, CTL_COUNT, CAB_HDL_EX, CAB_HDL_RH};      // no handle inside at the baggage doors
static const int kSnd[H_N] = {mech::DR_F_TURN, mech::DR_A_TURN, mech::DR_C_TURN, mech::DR_R_TURN, mech::DR_X_TURN, mech::DR_B_TURN};
enum { SD_TURN, SD_OPEN, SD_HOME, SD_HELD };       // order of the events of one exit
static void snd(int i, int k) { if (t_up > 2) mech::door_at(kSnd[i] + k); }
static void hold(int i) { if (i < H_N && hdl[i] <= 0 && tgt[i] < 0.5 && !give[i]) { give[i] = 1; snd(i, SD_HELD); } }
static double ip_pos(int i) { return clamp(std::fmax(a_ip[i].get(), a_ex[i].get()), 0, 1); }
static bool ms_open(int i) { const bool g = a_go[i].get() > 0.5; if (g) go_ok = true; return go_ok ? g : ip_pos(i) > 0.5; }

const char *door_name(int i) { return i >= 0 && i < DR_N ? kName[i] : ""; }
bool door_moving(int i) {
  if (i < 0 || i >= DR_N) return false;
  return std::fabs(DOORS.pos[i] - tgt[i]) > 0.001 || (i < H_N && std::fabs(hdl[i] - tgt[i]) > 0.001);
}

static void init() {
  lv_seal = lv("DH8D_AIRSTAIR_SEAL"); seal = 4; stair_shut = true; seal_flat = false;
  lv_mask = lv("DH8D_DOORS_OPEN"); lv_cab = lv("DH8D_CAB_BAGDOOR"); cab_was = -1;
  for (int i = 0; i < H_N; i++) { char n[16]; std::snprintf(n, sizeof n, "DH8D_DOOR_H%d", i); lv_h[i] = lv(n); give[i] = 0; }
  lv_low = lv("DH8D_DOOR_EXIT_LOW"); low_on = true; t_up = 0;
  lv_p[0] = lv("DH8D_DOOR_P0"); lv_p[1] = lv("DH8D_DOOR_P1"); lv_p[2] = lv("DH8D_DOOR_P2");
  static const char *const kNose[4] = {"DH8D_NOSEDOOR_LU", "DH8D_NOSEDOOR_LL", "DH8D_NOSEDOOR_RU", "DH8D_NOSEDOOR_RL"};
  for (int i = DR_NOSE_LU; i < DR_N; i++) { lv_own[i] = lv(kNose[i - DR_NOSE_LU]); lv_v[i] = lv_fail[i] = -1; }
  for (int i = 0; i < DR_NOSE_LU; i++) {
    char n[32]; std::snprintf(n, sizeof n, "DH8D_DOOR_V%d", i);
    lv_v[i] = lv(n); lv_fail[i] = lv(kFailLv[i]); lv_own[i] = -1; tgt[i] = 0;
  }
  lv_own[DR_FWD_BAGG] = lv("DH8D_DOOR_BAGG_FWD"); lv_own[DR_EMER_EXIT] = lv("DH8D_DOOR_SVC_FWD");
  lv_own[DR_SVC_AFT] = lv("DH8D_DOOR_SVC_AFT"); lv_own[DR_INT_BAGG] = lv("DH8D_INT_BAGG_DOOR_OPEN");
  for (int i = DR_FWD_BAGG; i < DR_N; i++) { const double v = lvg(lv_own[i]); DOORS.pos[i] = tgt[i] = v == v ? clamp(v, 0, 1) : 0; }
  for (int i = 0; i < H_N; i++) { hdl[i] = i < 3 || DOORS.pos[i] < 0.02 ? 0 : 1; if (i >= 3) tgt[i] = hdl[i]; }
}

static const char *held(int i, bool open) {
  const bool gnd = a_gnd.get() > 0.5, stopped = gnd && a_gs.get() < 2;
  if (open && !gnd) return "On ground only";
  if (open && !stopped) return "Doors open only on the ground, stopped";
  if (open && i != DR_INT_BAGG && a_wind.get() > kWindMax) return "Wind above 65 kt: external doors stay closed";
  if (open && i < H_N && S.ai.diff > kDpMax) return "Cabin under pressure: the door is held in its frame";
  // L:DH8D_FAIL_AIRSTAIR_SOV = the airstair shut-off valve holds the door while it has power (breaker out or battery master off frees it)
  { static int l_sov = -1; if (l_sov < 0) l_sov = lv("DH8D_FAIL_AIRSTAIR_SOV");
    if (open && i == DR_AIRSTAIR && lvg(l_sov) > 0.5 && eqp(EQ_AIRSTAIR)) return "The airstair door does not open (shut-off valve)"; }
  if (!open && !gnd && i != DR_INT_BAGG) return "Not in flight: an external door is not secured in flight";
  return nullptr;
}

static void ms_toggle(int i, bool open) {
  char c[96];
  std::snprintf(c, sizeof c, "(>K:TOGGLE_AIRCRAFT_EXIT) (>K:SELECT_%d)", i + 1);
  dh8::plat::calc(c); ms_exp[i] = open;
}

bool door_wanted(int i) { return i >= 0 && i < DR_N && tgt[i] > 0.5; }

const char *door_request(int i, bool open) {
  if (i < 0 || i >= DR_N) return "no such door";
  const char *why = held(i, open);
  if (why) { if (open) hold(i); return why; }
  if (!open && DOORS.fail[i]) {                       // inspect and secure the affected door
    lvs(lv_fail[i], 0);
    DOORS.fail[i] = false;
    dh8::log("dh8d: %s secured", kName[i]);
  }
  if (i < 3) {
    if (open != (tgt[i] > 0.5)) {
      ip_was[i] = ip_pos(i) > 0.5;
      if (open != ms_open(i)) ms_toggle(i, open); else ms_exp[i] = open;
      tgt[i] = open ? 1 : 0; msfs_t[i] = now();
    }
  } else {
    tgt[i] = open ? 1 : 0;
  }
  dh8::log("dh8d: %s %s", kName[i], open ? "opening" : "closing");
  return nullptr;
}

static void update() {
  const double t = dt();
  const bool gnd = S.on_ground;
  t_up += t;
  // a click on a handle: the other way from where it is going
  for (int i = 0; i < H_N; i++) if (kHdlKey[i] != CTL_COUNT && edge(kHdlKey[i])) {
    const char *why = door_request(i, tgt[i] < 0.5);
    if (why) dh8::log("dh8d: %s, handle: %s", kName[i], why);
  }
  for (int i = 0; i < 3; i++) {
    const int m = ms_open(i) ? 1 : 0;
    if (ms_was[i] < 0) { ms_exp[i] = m; tgt[i] = m; DOORS.pos[i] = m ? ip_pos(i) : 0; hdl[i] = m; }       // as the flight begins
    else if (m != ms_was[i] && m != ms_exp[i]) {        // moved by MSFS or another program: follow it by the same rules (MSFS closing a door because an engine runs does not count)
      ms_exp[i] = m;
      if (!m) { if (!(a_run[0].get() > 0.5 || a_run[1].get() > 0.5)) { tgt[i] = 0; ip_was[i] = true; } }
      else if (tgt[i] < 0.5) {
        const char *why = held(i, true);
        if (why) { hold(i); ms_toggle(i, false); dh8::log("dh8d: %s: %s", kName[i], why); }
        else { tgt[i] = 1; dh8::log("dh8d: %s opening", kName[i]); }
      }
    }
    ms_was[i] = m;
  }
  for (int i = 0; i < H_N; i++) {
    double &h = hdl[i], &p = DOORS.pos[i]; const double h0 = h, p0 = p; const bool open = tgt[i] > 0.5;
    if (open) { give[i] = 0; h = approach(h, 1, 1 / kTurn, t); }
    else if (p <= 0 && !give[i]) h = approach(h, 0, 1 / kTurn, t);
    else if (give[i] == 1) { h = approach(h, kGive, kGive / 0.15, t); if (h >= kGive) give[i] = 2; }
    else if (give[i] == 2) { h = approach(h, 0, kGive / 0.25, t); if (h <= 0) give[i] = 0; }
    if (open ? h >= 1 : p > 0) {                        // the leaf; MSFS quicker with its own: twice as fast until it has caught up
      const bool quick = (i == 1 || i == 2) && (open ? ip_pos(i) > p + 0.02 : ip_was[i] && ip_pos(i) < p - 0.02);
      p = approach(p, open ? 1 : 0, (quick ? 2 : 1) / (i == DR_AIRSTAIR ? open ? kStairDown : kStairUp : kTravel), t);
    }
    if (i == DR_EMER_EXIT) {
      if (p0 <= 0 && p > 0) low_on = !on(CAB_EXMODE);
      lvs(lv_low, low_on ? clamp((p - 0.3) / 0.7, 0, 1) : 0);     // the upper half is out before the lower one goes down, and the other way round
    }
    if (!give[i] && ((h0 <= 0 && h > 0) || (h0 >= 1 && h < 1))) snd(i, SD_TURN);
    if (h0 < 1 && h >= 1) snd(i, SD_OPEN);
    if (p0 > 0 && p <= 0) snd(i, SD_OPEN);
    if (!give[i] && h0 > 0 && h <= 0 && h0 < kGive * 1.01 + 0.2 && p <= 0) snd(i, SD_HOME);
    lvs(lv_h[i], h); lvs(i < 3 ? lv_p[i] : lv_own[i], p);
  }
  if (tgt[0] > 0.5 || DOORS.pos[0] > 0.02 || hdl[0] > kUnlock) stair_shut = false;
  else if (!stair_shut) {                               // airstair closed and locked: its seal inflates
    stair_shut = true;
    const bool air = std::fmax(SX.deice_psi[0], SX.deice_psi[1]) > 10;
    seal_flat = !air && seal < 1;
    if (!air) seal = std::fmax(0, seal - 1);
  }
  if (std::fmax(SX.deice_psi[0], SX.deice_psi[1]) > 10) { seal = std::fmin(4, seal + t / 5); seal_flat = false; }   // refilled in ~20 s
  lvs(lv_seal, seal / 4);
  {                                                     // inside the cabin: opened and closed by hand at any time; closing it also locks it
    const int m = lvg(lv_cab) > 0.5 ? 1 : 0;
    if (m != cab_was) {
      cab_was = m;
      if (m) { if (tgt[DR_INT_BAGG] < 0.5) dh8::log("dh8d: %s opening", kName[DR_INT_BAGG]); tgt[DR_INT_BAGG] = 1; }
      else if (tgt[DR_INT_BAGG] > 0.5) door_request(DR_INT_BAGG, false);
    } else if (m != (tgt[DR_INT_BAGG] > 0.5 ? 1 : 0)) { cab_was = tgt[DR_INT_BAGG] > 0.5 ? 1 : 0; lvs(lv_cab, cab_was); }
  }
  DOORS.pos[DR_INT_BAGG] = approach(DOORS.pos[DR_INT_BAGG], tgt[DR_INT_BAGG], 1 / 2.2, t);      // as quick as the model (100 frames at 45 per second)
  for (int i = DR_NOSE_LU; i < DR_N; i++) {
    if (!gnd) DOORS.pos[i] = tgt[i] = 0;                // airborne: closed
    else DOORS.pos[i] = approach(DOORS.pos[i], tgt[i], 1 / kTravel, t);
    DOORS.unlk[i] = DOORS.pos[i] > 0.02; DOORS.fail[i] = false;
    lvs(lv_own[i], DOORS.pos[i]);
  }
  int mask = 0;
  for (int i = 0; i < DR_NOSE_LU; i++) {
    DOORS.fail[i] = lvg(lv_fail[i]) > 0.5;
    const bool unlocked = DOORS.fail[i] || (i < H_N && hdl[i] > kUnlock);      // the sensors want the door in its frame and its handle home
    DOORS.unlk[i] = DOORS.pos[i] > 0.02 || unlocked;
    if (i < DR_INT_BAGG && DOORS.unlk[i]) mask |= 1 << i;
    lvs(lv_v[i], unlocked ? 1 : DOORS.pos[i]);
  }
  lvs(lv_own[DR_INT_BAGG], DOORS.unlk[DR_INT_BAGG] ? 1 : 0);
  DOORS.mask = mask;
  DOORS.unlk_air_mask = gnd ? 0 : mask;
  SX.cab_leak_ext = 0.15 * __builtin_popcount((unsigned)DOORS.unlk_air_mask) + (seal_flat ? 0.05 : 0);   // a door not locked in flight or a flat seal leaks
  S.wa.doors_open = mask;
  SX.fuselage_doors = mask != 0 && (S.el.v_l_ess > 18 || S.el.v_r_ess > 18);
  lvs(lv_mask, mask);
  // CABIN DOOR switch (right console): opens / closes the airstair door, same rules as on the tablet
  if (changed(CABIN_DOOR)) {
    const char *why = door_request(DR_AIRSTAIR, on(CABIN_DOOR));
    if (why) dh8::log("dh8d: CABIN DOOR switch: %s", why);
  }
  if (t_up > 2 && on(CABIN_DOOR) != (tgt[0] > 0.5)) ctl_set(CABIN_DOOR, tgt[0]);      // the switch stands where the door goes, whoever moved it
}

// ---- state slots (keep.h)
DH8D_KEEP(doors) {
  if (k.gnd) KEEP(tgt, hdl, DOORS.pos);
}
// ---- end of state slots

}  // namespace dh8d

DH8D_SYSTEM(doors, ::dh8d::O_GEAR + 1, ::dh8d::init, ::dh8d::update)
