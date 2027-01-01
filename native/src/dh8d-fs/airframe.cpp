#include "cb.h"
#include "keep.h"
#include "gear_alt.h"
#include "sys.h"
#include "pwr.h"
#include <algorithm>
#include <cmath>
#include <cstring>

// hardware toe brakes (core/hw_keys.inc -> sim/fns.cpp hw_brake / hw_brake_key): the pedal the pilot holds (0..1, keyboard
// BRAKES = full for 0.25 s per event) and the echo guard for our own AXIS_*_BRAKE_SET. Weak fallbacks (pedal unknown, no
// guard) until sim/fns.cpp provides them.
namespace dh8 {
__attribute__((weak)) double hw_pedal(int) { return -1; }
__attribute__((weak)) void hw_brake_mark(int, double) {}
static bool g_brk_watch = false;
void hw_brake_watch(bool on);
}

namespace dh8d {
// remembered between frames and stored with a state (end of the file)
static bool nws_was = true; static double nws_on_t = 7; static double nws_ctr_t = 0;

static AV a_gear[3] = {{"GEAR CENTER POSITION", "percent over 100", 0}, {"GEAR LEFT POSITION", "percent over 100", 0}, {"GEAR RIGHT POSITION", "percent over 100", 0}};
static AV a_ghandle{"GEAR HANDLE POSITION", "bool", 0}, a_bt_l{"BRAKE LEFT POSITION", "percent over 100", 0}, a_bt_r{"BRAKE RIGHT POSITION", "percent over 100", 0};
static AV a_flaps{"FLAPS HANDLE INDEX", "number", 0}, a_park{"BRAKE PARKING POSITION", "bool", 0};
static AV a_emerh{"GEAR EMERGENCY HANDLE POSITION", "bool", 0};
static int lv_brk_p = -1, lv_brk_t = -1, lv_brk_tr = -1, lv_horn = -1, lv_gear_mot = -1, lv_sync_off = -1, lv_fail_dl = -1;
static int lv_pos[3] = {-1, -1, -1}, lv_door[3] = {-1, -1, -1}, lv_wow = -1, lv_nws = -1, lv_bp[3] = {-1, -1, -1}, lv_seq = -1;
static double brake_temp[2] = {20, 20};
static bool horn_muted = false, alt_rel = false, inited = false;
static int lv_inhibit = -1, lv_fretr = -1, lv_fdoor = -1, lv_fwow = -1, lv_fnws = -1, lv_fas = -1, lv_trwy = -1;
static double dn_sel_t = 0;
static bool touched = false;
static bool dn_lock[3], up_lock[3];
static int lv_find = -1, lv_llock = -1, lv_findl[3] = {-1, -1, -1};
static bool lever_prev = true;
static double bounce_t = 0;
static int lv_lockpos = -1;                            // L:DH8D_GEAR_LOCK_POS 0 up .. 1 slid down (LOCK RELEASE)
static double lock_rel_t = 0, lock_rel_pos = 0;
// two-handle alternate extension, per-leg door lamps, brake output, pedal / tiller steering limit
static int lv_split = -1, lv_fdr = -1, lv_doorlt[3] = {-1, -1, -1}, c_door[3] = {-1, -1, -1}, lv_ped[2] = {-1, -1}, lv_inop_off = -1;
static int lv_fstuck = -1;   // L:DH8D_FAIL_GEAR_STUCK: bits 1 nose, 2 left, 4 right leg does not come out with either system; + 8 = free again after one normal retraction
static int lv_rudf = -1, lv_nwsy = -1, lv_pslip = -1, lv_wlock = -1, lv_fas_pair[2] = {-1, -1};
static double brk_sent[2] = {NAN, NAN}, brk_tx_t = -10, park_cmd = -1, park_prev = -1, park_tx = -10;

// PUSHBACK STATE reads 3 with no tug; a mock / unset variable reads 0 from the first frame on: only a value that was
// seen at 3 before counts as "tug attached"
// how far the control that steers the nose wheel is out of centre: tiller, with the yaw axis as steering axis (tablet option) also the pedals
static double steer_hand() {
  static AV a_t{"STEER INPUT CONTROL", "percent over 100", 0}, a_p{"RUDDER PEDAL POSITION", "position", 0};
  const double k = std::fabs(a_t.get());
  return lvg(lv_nwsy) > 0.5 ? std::fmax(k, std::fabs(a_p.get())) : k;
}
static bool lv_push_seen(double st) { static bool seen3 = false; if (st > 2.5) seen3 = true; return seen3; }

static void init() {
  lv_brk_p = lv("DH8D_BRAKE_PRESS"); lv_brk_t = lv("DH8D_BRAKE_TEMP"); lv_brk_tr = lv("DH8D_BRAKE_TEMP_R");
  lv_horn = lv("DH8D_SND_GEAR_HORN"); lv_gear_mot = lv("DH8D_SND_GEAR_MOVING"); lv_sync_off = lv("DH8D_GEAR_SYNC_OFF");
  lv_fail_dl = lv("DH8D_FAIL_GEAR_DNLOCK");
  const char *pn[3] = {"DH8D_GEAR_POS_N", "DH8D_GEAR_POS_L", "DH8D_GEAR_POS_R"}, *dn[3] = {"DH8D_GEAR_DOOR_N", "DH8D_GEAR_DOOR_L", "DH8D_GEAR_DOOR_R"};
  const char *bn[3] = {"DH8D_BRAKE_P_L", "DH8D_BRAKE_P_R", "DH8D_BRAKE_P_EMER"};
  for (int i = 0; i < 3; i++) { lv_pos[i] = lv(pn[i]); lv_door[i] = lv(dn[i]); lv_bp[i] = lv(bn[i]); }
  lv_wow = lv("DH8D_WOW"); lv_nws = lv("DH8D_NWS_ACTIVE"); lv_seq = lv("DH8D_GEAR_SEQ");
  lv_inhibit = lv("DH8D_GEAR_DN_INHIBIT"); lv_fretr = lv("DH8D_FAIL_GEAR_RETRACT"); lv_fdoor = lv("DH8D_FAIL_GEAR_DOOR");
  lv_find = lv("DH8D_FAIL_GEAR_IND"); lv_findl[0] = lv("DH8D_FAIL_GEAR_IND_N"); lv_findl[1] = lv("DH8D_FAIL_GEAR_IND_L"); lv_findl[2] = lv("DH8D_FAIL_GEAR_IND_R"); lv_llock = lv("DH8D_GEAR_LEVER_LOCK"); lv_lockpos = lv("DH8D_GEAR_LOCK_POS");
  lv_fwow = lv("DH8D_FAIL_WOW"); lv_fnws = lv("DH8D_FAIL_NWS"); lv_fas = lv("DH8D_FAIL_ANTISKID"); lv_trwy = lv("DH8D_TOUCHED_RWY");
  lv_split = lv("DH8D_GEAR_ALT_SPLIT"); lv_fdr = lv("DH8D_GEAR_ALT_EXT_DOOR");
  // two-handle alternate extension (ceiling MAIN release + floor door with the NOSE release and the pump): 1 once the
  // cockpit model has the floor door and the nose handle; 0 = one handle releases all three legs (L:var may override)
  static constexpr double kAltSplitDefault = 1;   // floor door + nose handle are in the model
  lvs(lv_split, kAltSplitDefault);
  // per-leg door lamps: the cockpit lamps GEAR_NDOOR / LDOOR / RDOOR when the control table has them, else the same L:vars raw
  // (not GEAR_DOOR_N...: a control's own L:var DH8D_<id> would collide with the door positions L:DH8D_GEAR_DOOR_N / _L / _R)
  const char *dc[3] = {"GEAR_NDOOR", "GEAR_LDOOR", "GEAR_RDOOR"}, *dl[3] = {"DH8D_LT_GEAR_NDOOR", "DH8D_LT_GEAR_LDOOR", "DH8D_LT_GEAR_RDOOR"};
  for (int i = 0; i < 3; i++) {
    c_door[i] = -1;
    for (int k = 0; k < CTL_COUNT; k++) if (!std::strcmp(kCtl[k].id, dc[i])) { c_door[i] = k; break; }
    lv_doorlt[i] = c_door[i] < 0 ? lv(dl[i]) : -1;
  }
  lv_ped[0] = lv("DH8D_BRAKE_PEDAL_L"); lv_ped[1] = lv("DH8D_BRAKE_PEDAL_R"); lv_inop_off = lv("DH8D_HYD_INOP_OFF");
  lv_fstuck = lv("DH8D_FAIL_GEAR_STUCK");
  lv_rudf = lv("DH8D_RUD_PEDAL_SCALE"); lv_nwsy = lv("DH8D_OPT_NWS_YAW");
  lv_pslip = lv("DH8D_PARK_SLIP"); lv_wlock = lv("DH8D_WHEEL_LOCK");
  lv_fas_pair[0] = lv("DH8D_FAIL_INBD_ANTI_SKID"); lv_fas_pair[1] = lv("DH8D_FAIL_OUTBD_ANTI_SKID");
}

static double as_t = 0, wow_t = 10; static bool as_p0 = false, as_t0 = false, brk_inh = false;   // anti-skid self test; time on the wheels
static void update() {
  const double t = dt();
  Hyd &h = S.hy;
  const bool pwr = S.el.v_l_ess > 18 || S.el.v_r_ess > 18;
  if (!inited) {   // start from the MSFS state (ground spawn = down + locked, air spawn may be up)
    inited = true;
    for (int i = 0; i < 3; i++) { h.gear[i] = a_gear[i].get() > 0.5 ? 1 : 0; dn_lock[i] = h.gear[i] > 0.5; up_lock[i] = !dn_lock[i]; h.door[i] = 0; }
    lever_prev = a_ghandle.get() > 0.5;
  }
  // a .flt without Gear1..3 keys loads the gear UP in 2020, and the model above
  // adopted that. A ground spawn has the gear down: for the first 3 s on the ground the legs are put down and locked, doors
  // closed, and the selector goes DOWN (lever_prev -> the lever lock below sends GEAR_DOWN); the MSFS gear follows (sync write).
  {
    static double t_boot = 0;
    t_boot += t;
    if (t_boot < 3.0 && S.on_ground && !alt_rel && !(dn_lock[0] && dn_lock[1] && dn_lock[2])) {
      dh8::log("dh8d: ground spawn with the gear not down (MSFS C/L/R %.2f/%.2f/%.2f, handle %.0f) - gear put down and locked",
                a_gear[0].get(), a_gear[1].get(), a_gear[2].get(), a_ghandle.get());
      for (int i = 0; i < 3; i++) { h.gear[i] = 1; dn_lock[i] = true; up_lock[i] = false; h.door[i] = 0; }
      lever_prev = true;
    }
  }
  bool handle_dn = a_ghandle.get() > 0.5;
  const bool wow_fail = lvg(lv_fwow) > 0.5;
  // proximity sensor unit: system 1 with the gear lights, system 2 with the gear control, each on two breakers
  const bool psu1 = !cb_off(CB_WOW1_E, CB_WOW1_M), psu2 = !cb_off(CB_WOW2_E, CB_WOW2_M), lt_ok = pwr && psu1;
  h.wow = S.on_ground || wow_fail;
  // selector lever lock: held at DOWN with weight on wheels or without DC, LOCK RELEASE (held) frees it
  // one mouse cannot hold the release and move the lever: a click keeps it down 5 s or until the lever is up
  if (on(GEAR_LOCK_REL)) lock_rel_t = 5.0; else if (lock_rel_t > 0) lock_rel_t = handle_dn ? lock_rel_t - t : 0;
  const bool lock_rel = on(GEAR_LOCK_REL) || lock_rel_t > 0;
  lock_rel_pos += clamp((lock_rel ? 1.0 : 0.0) - lock_rel_pos, -t / 0.12, t / 0.12); lvs(lv_lockpos, lock_rel_pos);
  const bool lever_lock = (h.wow || !S.el.dc_any()) && !lock_rel;
  if (!handle_dn && lever_prev && lever_lock) { kev("GEAR_DOWN"); bounce_t = 1.0; }
  if (bounce_t > 0) { bounce_t = (handle_dn || !lever_lock) ? 0 : bounce_t - t; if (bounce_t > 0) handle_dn = true; }
  lever_prev = handle_dn;
  lvs(lv_llock, lever_lock ? 1 : 0);
  lamp(GEAR_LOCK_REL, lt_ok && (h.wow || wow_fail) && handle_dn ? 1 : 0);
  SX.wow_caut = pwr && ((wow_fail && !S.on_ground) || !psu1 || !psu2);
  lvs(lv_wow, h.wow ? 1 : 0);

  // ---------------------------------------------------------------- alternate extension
  const bool bypass = cover(GEAR_ALT_REL) > 0.5, inhibit = lvg(lv_inhibit) > 0.5, dl_fail = lvg(lv_fail_dl) > 0.5;
  int stuck = (int)std::lround(lvg(lv_fstuck));
  gear_alt_step(t, GA.legs_m, (dn_lock[1] || (stuck & 2)) && (dn_lock[2] || (stuck & 4)));
  if (gear_alt_bits() && !alt_rel && a_emerh.get() < 0.5) kev("GEAR_EMERGENCY_HANDLE_TOGGLE");
  alt_rel = gear_alt_bits() != 0;
  static bool slow_doors = false;   // after a reset the doors take about 15 s to close
  if (slow_doors && ((h.door[0] <= 0 && h.door[1] <= 0 && h.door[2] <= 0) || !handle_dn)) slow_doors = false;
  // reset, on the ground and in the air: the normal system has the gear again
  if (alt_rel && GA.stowed && !bypass && lvg(lv_fdr) < 0.5 && handle_dn && !inhibit && pwr && SX.p_gear > 2000) { gear_alt_reset(); alt_rel = false; slow_doors = true; }
  if (repaired() && h.wow && (alt_rel || bypass)) {   // serviced on the ground: everything back in its place
    static const int lv_put[4] = {lv("DH8D_GEAR_ALT_REL_CVR"), lv("DH8D_GEAR_PUMP_HDL"), lv_fdr, lv_inhibit};
    for (int k : lv_put) lvs(k, 0);
    gear_alt_reset(); alt_rel = false;
    for (int i = 0; i < 3; i++) h.door[i] = 0;
  }
  if ((stuck & 8) && !handle_dn && !alt_rel && up_lock[0] && up_lock[1] && up_lock[2]) { stuck = 0; lvs(lv_fstuck, 0); }

  { static const int lv_nl = lv("DH8D_NOSE_LOCK"), lv_nlp = lv("DH8D_NOSE_LOCK_POS"); static double pos = 0; static bool eng = false;
    const bool req = lvg(lv_nl) > 0.5;
    if (h.wow && S.gs < 2 && dn_lock[0]) eng = req; else if (req != eng) lvs(lv_nl, eng ? 1 : 0);
    pos = approach(pos, eng ? 100 : 0, 65, t); lvs(lv_nlp, pos);
    SX.nose_lock = eng && pos > 90; }
  // ---------------------------------------------------------------- normal sequence
  // #2 pressure behind the ISO valve -> actuator speed; the down-select inhibit isolates #2 pressure from the gear
  // (the selector valve is a battery-essential service: without DC it stays where it was and nothing sequences)
  const double f = (!pwr || !psu2 || inhibit || bypass) ? 0 : clamp((SX.p_gear - 1000) / 1500, 0, 1);
  const bool no_retr = h.wow || lvg(lv_fretr) > 0.5;   // WOW / failure: no retraction
  bool moving = false;
  int seq = 0;
  // normal retraction, s after the selection: DOOR on L 0.96, R 1.23, N 1.35; all three red out 4.38; DOOR out R 5.22, L 5.33, N 5.95. The 0.9 s of
  // door travel before the leg moves is an estimate, the extension times as well.
  static double ret_t[3] = {0, 0, 0};
  static const double RT_DOOR[3] = {1.35, 0.96, 1.23}, RT_LEG[3] = {4.38 - 1.35 - 0.9, 4.38 - 0.96 - 0.9, 4.38 - 1.23 - 0.9}, RT_CLOSE[3] = {1.60, 0.97, 0.86};
  for (int i = 0; i < 3; i++) {
    const bool rel_d = i == 0 ? GA.doors_n : GA.doors_m, rel_l = i == 0 ? GA.legs_n : GA.legs_m;   // released by the alternate system
    const bool held = i == 0 && rel_l && up_lock[0] && !handle_dn && f > 0;     // up pressure still in the lines keeps the nose leg in
    const bool want_dn = handle_dn || (rel_l && !held), retract_inhibit = no_retr && !want_dn;
    const double tgt = want_dn ? 1 : 0;
    const bool at = want_dn ? dn_lock[i] : up_lock[i];
    double &g = h.gear[i], &d = h.door[i];
    if (rel_l && !held) {
      // free fall: up-lock and doors released, the doors fall open and stay open
      up_lock[i] = false;
      d = std::fmin(1, d + t * 1.5);
      if (dn_lock[i]) continue;
      if ((stuck >> i) & 1) continue;                             // doors open, the leg does not come out (red light)
      const bool short_fall = i > 0 && (dl_fail || (S.ias > 185 && !h.wow));
      const double lim = short_fall ? 0.96 + 0.04 * std::min(GA.strokes, kAltStrokes) / kAltStrokes : 1, w = clamp(S.ias / 185, 0, 1.2);
      if (d > 0.5 && g < lim) g = std::fmin(lim, g + t * (g > 0.95 ? 0.1 : i == 0 ? 0.24 + 0.11 * w : 0.27 - 0.06 * w));
      dn_lock[i] = g >= 1;
      moving |= g < lim;
      if (g < 1) seq = 4;
      continue;
    }
    if (i == 0 && SX.nose_lock && dn_lock[0] && !want_dn) continue;   // held down by the ground lock
    if (!at && !retract_inhibit) {
      // unlock, open the door, move the leg, lock
      if (f > 0) { if (want_dn) up_lock[i] = false; else dn_lock[i] = false; }   // the locks open hydraulically (none: bypass / no #2)
      if (want_dn) ret_t[i] = 0; else ret_t[i] += t * f;
      if (!want_dn && d < 0.02 && ret_t[i] < RT_DOOR[i]) { moving |= f > 0; continue; }     // locks open, the door follows
      if (d < 1) { d = std::fmin(1, d + t / 0.9 * f); if (f > 0) seq = std::max(seq, 1); moving |= f > 0; }
      else {
        if (want_dn && ((stuck >> i) & 1) && g < 0.5) continue;     // door open, leg stuck in the bay
        const double rate = (want_dn ? (i == 0 ? 1 / 4.5 : 1 / 5.3) : 1 / RT_LEG[i]) * f;
        g = want_dn ? std::fmin(1, g + rate * t) : std::fmax(0, g - rate * t);
        if (f > 0) { seq = std::max(seq, 2); moving = true; }
        if (g == tgt) { if (want_dn) dn_lock[i] = true; else up_lock[i] = true; }
      }
    } else if (at) {
      const int fd = (int)std::lround(lvg(lv_fdoor));                // door failure: that door hangs ajar, also when it was closed before
      const double dmin = (fd == 1 && i == 1) || (fd == 2 && i == 1 && a_flaps.get() > 0.5) || (fd == 3 && i == 0) ? 0.3 : 0;
      if (d < dmin) d = std::fmin(dmin, d + t * 0.3);
      if (rel_d) d = std::fmin(1, d + t * 1.5);                       // hooks pulled free: the doors hang open
      if (d <= dmin || rel_d) continue;
      ret_t[i] = 0;
      d = std::fmax(dmin, d - t / (want_dn ? slow_doors ? 15.0 : 0.9 : RT_CLOSE[i]) * f);   // close the doors once the leg is locked
      if (f > 0) { seq = std::max(seq, 3); moving = true; }
    }
    if (rel_d) d = std::fmin(1, d + t * 1.5);
  }
  h.gear_seq = seq;
  for (int i = 0; i < 3; i++) { h.gear_locked[i] = dn_lock[i]; lvs(lv_pos[i], h.gear[i]); lvs(lv_door[i], h.door[i]); }
  lvs(lv_seq, seq);
  lvs(lv_gear_mot, moving ? 1 : 0);
  if (lvg(lv_sync_off) < 0.5)
    for (int i = 0; i < 3; i++) {
      const double g = h.gear[i], p = g >= 1 && (h.wow || alt_rel || (seq != 1 && seq != 3)) ? 1 : g + 0.08 * h.door[i] * (1 - 2 * g);
      if (std::fabs(a_gear[i].get() - p) > (p <= 0 || p >= 1 ? 1e-6 : 0.002)) a_gear[i].set(p);   // the end positions exactly: no door left open by a hair
    }

  // ---------------------------------------------------------------- PSEU indication
  const Ctl gl[3] = {GEAR_NOSE, GEAR_LEFT, GEAR_RIGHT}, gu[3] = {GEAR_NOSE_U, GEAR_LEFT_U, GEAR_RIGHT_U};
  //   green = leg down and locked; red = leg neither down- nor up-locked; amber DOOR = that door open;
  //   amber light in the selector lever = a leg is not in the position the lever asks for (also with the leg still locked).
  bool all_down = true, any_door = false, disagree = false;
  for (int i = 0; i < 3; i++) {
    all_down &= dn_lock[i];
    any_door |= h.door[i] > 0.02;
    const bool ind_fail = (int)std::lround(lvg(lv_find)) == i + 1 || lvg(lv_findl[i]) > 0.5;   // (EFB: one L:var per leg, _N / _L / _R)      // primary down-lock sensor of this leg failed
    lamp(gl[i], lt_ok && dn_lock[i] && !ind_fail ? 1 : 0);
    const bool dn_seen = dn_lock[i] && !ind_fail;
    lamp(gu[i], lt_ok && !dn_seen && !up_lock[i] ? 1 : 0);
    disagree |= handle_dn ? !dn_seen : !up_lock[i];
  }
  // Lever light: on at once when the lever moves. On the way
  // up it goes out with the first main door closed, 0.9 s after the last red.
  const bool hl = disagree || (!handle_dn && h.door[1] > 0.02 && h.door[2] > 0.02);
  lamp(LG_HANDLE, lt_ok && hl ? 1 : 0);
  {   // alternate down-lock verification lights (second sensor set, own supply)
    const Ctl gv[3] = {GEAR_VER_N, GEAR_VER_L, GEAR_VER_R};
    const bool ver = on(GEAR_DNLOCK_VERIFY) && GA.fdoor && S.el.dc_any() && !cb_off(CB_ALT_DLK_E, CB_ALT_DLK_M);   // the switch is inside the floor door
    for (int i = 0; i < 3; i++) lamp(gv[i], ver && h.gear[i] >= 0.999 ? 1 : 0);
  }
  lamp(GEAR_DOOR, lt_ok && any_door ? 1 : 0);
  for (int i = 0; i < 3; i++) {   // amber N DOOR / L DOOR / R DOOR
    const double v = lt_ok && h.door[i] > 0.02 ? 1 : 0;
    if (c_door[i] >= 0) lamp((Ctl)c_door[i], v); else lvs(lv_doorlt[i], v);
  }
  dn_sel_t = handle_dn ? dn_sel_t + t : 0;
  SX.ldg_gear_inop = pwr && (inhibit || !psu2 || (handle_dn && !all_down && dn_sel_t > 30));
  SX.gear_alt_ext = alt_rel;

  // ---------------------------------------------------------------- gear warning horn
  // gear not down + locked in flight and
  //  (1) flaps beyond 8.5 deg (lever 10 / 15 / 35), an engine below 50 % torque and both power levers below the rating detent;
  //  (2) both power levers below flight idle + 12 deg, below 156 kt and 1053 ft radio height;
  //  (3) one power lever below flight idle + 12 deg, both below the rating detent, below 156 kt / 1053 ft (one engine
  //      inoperative approach): the only case the MUTE switch silences, until the levers are advanced again.
  const double fl = a_flaps.get();
  const double pl[2] = {S.en.pla[0] / 100.0, S.en.pla[1] / 100.0};
  constexpr double kPlFi12 = PL_FI + 12.0 * (0.88 - PL_FI) / 36.0;
  const bool lo[2] = {pl[0] < kPlFi12, pl[1] < kPlFi12}, below_det[2] = {pl[0] < PL_DET_LO, pl[1] < PL_DET_LO};
  const bool airborne = !h.wow, low_slow = S.ias < 156 && S.ra < 1053;
  const bool horn_flaps = airborne && !all_down && fl >= 1.5 && (S.en.trq[0] < 50 || S.en.trq[1] < 50) && below_det[0] && below_det[1];
  const bool horn_both = airborne && !all_down && lo[0] && lo[1] && low_slow;
  const bool horn_pl = airborne && !all_down && (lo[0] != lo[1]) && below_det[0] && below_det[1] && low_slow;
  if (!horn_pl) horn_muted = false;
  if (edge(GEAR_HORN_MUTE) && horn_pl && !horn_flaps && !horn_both) horn_muted = true;
  S.wa.gear_horn = pwr && (horn_flaps || horn_both || (horn_pl && !horn_muted));
  lvs(lv_horn, S.wa.gear_horn ? 1 : 0);
  lamp(GEAR_HORN_MUTE, pwr && horn_muted ? 1 : 0);

  // ---------------------------------------------------------------- nose-wheel steering
  h.nws = on(NWS_ARM) && SX.p_gear > 1000 && h.wow && dn_lock[0] && pwr && !alt_rel && !bypass && !inhibit && (lvg(lv_fnws) < 0.5 || lvg(lv_fnws) > 2.5);
  if (lvg(lv_fnws) > 1.5 && lvg(lv_fnws) < 2.5 && h.wow) {   // hook 2 = steering out of step, back with the hand control centred
    static double tc = 0, off = 0;
    if (steer_hand() > 0.05) { off = 1; tc = 0; } else tc += t;
    if (tc > 1 && off > 0) { lvs(lv_fnws, 0); tc = off = 0; }
  }
  // STEERING set to ON on the ground: the control unit needs 7 s before it steers again, this also brings back a unit that was out of step.
  // In the air, nose leg down: out of step ends with the hand control centred for 1 s
  {
    bool &was = nws_was; double &t_on = nws_on_t; double &t_c = nws_ctr_t;
    const bool o = on(NWS_ARM), step = std::lround(lvg(lv_fnws)) == 2;
    if (o && !was && h.wow) t_on = 0;
    was = o;
    if (o && t_on < 7) { t_on += t; h.nws = false; if (t_on >= 7 && step) lvs(lv_fnws, 0); }
    t_c = step && !h.wow && dn_lock[0] && steer_hand() < 0.05 ? t_c + t : 0;
    if (t_c > 1) { lvs(lv_fnws, 0); t_c = 0; }
  }
  lvs(lv_nws, h.nws ? 1 : 0);
  // MSFS steers by itself (pedals, tiller axis): without active steering the nose wheel gets no steering angle; the full
  // 70 deg stay free in the air and while the MSFS push-back tug is attached. L:DH8D_NWS_SYNC_OFF = 1 disables the write.
  {
    static AV a_nwmax{"NOSEWHEEL MAX STEERING ANGLE", "degrees", 0}, a_push{"PUSHBACK STATE", "enum", 0};
    static int lv_nsync = -2; if (lv_nsync == -2) lv_nsync = lv("DH8D_NWS_SYNC_OFF");
    static double k_nwl = -1;
    if (lvg(lv_nsync) < 0.5) {
      const bool tug = S.on_ground && a_push.get() < 2.5 && S.gs < 12 && lv_push_seen(a_push.get());
      // hand control (tiller) +-70 deg, rudder pedals +-8 deg. MSFS steers the nose wheel from the
      // rudder and from the tiller axis under one limit: 70 deg while the tiller is out of centre (and 1 s after it came
      // back), otherwise the pedal limit. That one is raised against the flight_model.cfg speed fade (full angle below
      // 10 ft/s, 11.4 % above 40 ft/s: keep in step with [CONTACT_POINTS]) and against the rudder-pedal travel restrictor
      // (L:DH8D_RUD_PEDAL_SCALE, fcs.cpp, intercepted pedals only), so full pedal stays ~8 deg at any taxi speed.
      static AV a_steer{"STEER INPUT CONTROL", "percent over 100", 0};
      static double till_t = 0, lim_s = 70;
      till_t = std::fabs(a_steer.get()) > 0.03 ? 1.0 : std::fmax(0.0, till_t - t);
      const double fts = S.gs * 1.68781, fade = fts <= 10 ? 1 : fts >= 40 ? 0.114 : 1 - (fts - 10) / 30 * (1 - 0.114);
      double rs = lvg(lv_rudf); if (!(rs > 0.2 && rs <= 1)) rs = 1;
      const double ped = clamp(8 / (fade * rs), 8, 70);
      const double tgt = (!S.on_ground || tug) ? 70 : !h.nws ? 0 : till_t > 0 || lvg(lv_nwsy) > 0.5 ? 70 : ped;   // yaw axis selected as steering axis: the whole range for the pedals too
      lim_s = (tgt >= lim_s || tgt == 0) ? tgt : std::fmax(tgt, lim_s - 40 * t);   // tiller let go: the wheel comes back
      const double lim = std::round(lim_s);
      if (lim != k_nwl) { a_nwmax.set(lim); kev("NOSE_WHEEL_STEERING_LIMIT_SET", std::floor(lim / 180 * 16383 + 0.5)); k_nwl = lim; }
    }
  }
  // caution: steering control fault with steering selected (control unit failure hook, or after an alternate extension);
  // switch OFF or simply no #2 pressure at the gate = free castoring without a caution; pressure in the steering with the switch OFF (hook 3) = caution
  SX.nws_caut = pwr && (h.wow || (dn_lock[0] && !alt_rel)) && (on(NWS_ARM) ? alt_rel || (lvg(lv_fnws) > 0.5 && lvg(lv_fnws) < 2.5) : lvg(lv_fnws) > 2.5 && SX.p_gear > 1000);
  lamp(NWS_LT, SX.nws_caut ? 1 : 0);

  // ---------------------------------------------------------------- brakes
  const bool brk_free = lvg(lv_inop_off) > 0.5;      // escape: MSFS brakes on the pedals / parking brake as before
  const double park = a_park.get() > 0.5 ? 1 : 0;
  // EMER / PARK lever <-> MSFS parking brake. A change of the MSFS brake that this module did not command (the MSFS key,
  // a loaded state) moves the lever. The MSFS brake is held only while the park accumulator has pressure (hyd.cpp);
  // depleted, the lever stays
  // ON and brakes nothing.
  if (park_prev < 0 || (park != park_prev && park != park_cmd)) { if (on(EMER_BRAKE) != (park > 0.5)) ctl_set(EMER_BRAKE, park); }
  park_prev = park;
  // holding force ~ accumulator pressure: slips when the engines pull harder than it holds (estimate: 100 % torque
  // held at 3000 psi, proportional below; 0.5 % torque hysteresis)
  static bool slip = false;
  {
    const double trq = std::fmax(S.en.trq[0], S.en.trq[1]), hold = 100.0 * h.park_acc / 3000.0;
    if (!on(EMER_BRAKE) || brk_free || h.park_acc < 50 || !h.wow) slip = false;
    else if (trq > hold + 0.5) slip = true;
    else if (trq < hold - 0.5) slip = false;
    lvs(lv_pslip, slip ? 1 : 0);
  }
  const double park_want = on(EMER_BRAKE) && (h.park_acc >= 50 || brk_free) && !slip ? 1 : 0;
  if (park_want != park_cmd || (park_want != park && now() - park_tx > 1.0)) { kev("PARKING_BRAKE_SET", park_want); park_cmd = park_want; park_tx = now(); }
  // touchdown protection: with the gear up the normal brakes are shut off, and after lift-off they stay off until
  // 5 s after weight on wheels (or wheel spin-up above 35 kt)
  wow_t = h.wow ? wow_t + t : 0;
  if (!h.wow) brk_inh = true; else if (wow_t > 5 || S.gs > 35) brk_inh = false;
  // pedals: from the masked hardware events when msfs_sc.cpp hands them over, else read back from MSFS
  const double hp[2] = {dh8::g_brk_watch ? dh8::hw_pedal(0) : -1, dh8::g_brk_watch ? dh8::hw_pedal(1) : -1};
  const bool hw = hp[0] >= 0 && hp[1] >= 0;
  { static bool warned = false; if (dh8::g_brk_watch && !hw && !warned) { warned = true; dh8::log("dh8d brakes: toe brakes masked but no pedal source (sim/fns.cpp hw_pedal missing)"); } }
  const double b[2] = {clamp(hw ? hp[0] : a_bt_l.get(), 0, 1), clamp(hw ? hp[1] : a_bt_r.get(), 0, 1)};
  // normal brakes: pedal-metered #1 pressure behind the #1 ISO valve (max 3000 psi); #1 lost or its
  // quantity low = wheel brakes + anti-skid lost, emergency braking only
  // The metering valve
  // builds up gently: little pressure in the first half of the pedal travel, full pressure at the stop.
  static const double BRK_CURVE = 1.35;
  for (int i = 0; i < 2; i++) { h.brk_p[i] = brk_inh ? 0 : std::pow(b[i], BRK_CURVE) * clamp(SX.p_brk, 0, 3000); lvs(lv_ped[i], std::round(b[i] * 1000) / 1000); }
  // anti-skid control unit: R MAIN DC bus, no hydraulic condition. Its self test (powered up, switched ON or TEST) lights both cautions for 6 s on the
  // ground, 3 s in the air with the gear down and locked; no test above 17 kt wheel speed or in the air with the gear not down.
  const bool as_pwr = S.el.v_r_main > 18 && ctl(ANTI_SKID) > 0.5, as_tst = as_pwr && ctl(ANTI_SKID) > 1.5;
  if (as_t > 0) as_t -= t;
  if ((as_pwr && !as_p0) || (as_tst && !as_t0)) as_t = h.wow ? (S.gs <= 17 ? 6 : 0) : dn_lock[0] && dn_lock[1] && dn_lock[2] ? 3 : 0;
  as_p0 = as_pwr; as_t0 = as_tst;
  const bool as_ok = as_pwr && as_t <= 0 && lvg(lv_fas) < 0.5;
  // inboard / outboard pairs separate (the caution hooks fail one pair); a pair without anti-skid locks its wheels
  bool as_pair[2], lock[2][2];
  int lockw = 0;
  for (int k = 0; k < 2; k++) { as_pair[k] = as_ok && lvg(lv_fas_pair[k]) < 0.5; SX.antiskid[k] = pwr && !as_pair[k]; }
  for (int i = 0; i < 2; i++)
    for (int k = 0; k < 2; k++) {
      lock[i][k] = !brk_free && !as_pair[k] && h.wow && S.gs > 10 && h.brk_p[i] > 1800;
      if (lock[i][k]) lockw |= 1 << (i * 2 + k);
    }
  lvs(lv_wlock, lockw);
  // the flat propellers at DISC are the main drag of the first part of the landing roll. The MSFS propeller would run away with flat blades at speed;
  // the governor holds it at 1020 rpm with coarser ones, which brake very little. The missing force, about 0.2 of the wing area as drag area, goes
  // through the wheel brakes of MSFS, per side: with the square of the airspeed, running and unfeathered propellers only, not in the pedals,
  // the brake pressure or the brake temperature of the aircraft. L:DH8D_DISC_DRAG > 0 = factor for tests (0.001 = off).
  static int lv_dd = -1; if (lv_dd < 0) lv_dd = lv("DH8D_DISC_DRAG");
  static double dd[2] = {0, 0};
  auto disc_drag = [&](int i, double dt) {
    const double k = lvg(lv_dd) > 0 ? lvg(lv_dd) : 1.0, v = std::fmin(S.ias, 140.0) / 110.0;
    const bool act = h.wow && S.gs > 15 && S.en.np[i] > 500 && (PW.zone[i] == Z_DISC || PW.zone[i] == Z_BETA || PW.zone[i] == Z_REV);
    const double w = act ? 0.15 * k * v * v * clamp((PL_FI - PW.pl[i]) / PL_FI, 0.0, 1.0) * clamp((S.gs - 15) / 15, 0.0, 1.0) : 0.0;
    dd[i] += (w - dd[i]) * (1 - std::exp(-dt / (w > dd[i] ? 0.8 : 0.3)));
    return dd[i] < 0.004 ? 0.0 : dd[i];
  };
  if (hw) {   // MSFS brakes with what the hydraulics deliver; own events are marked so their echo is not taken as a pedal
    for (int i = 0; i < 2; i++) {
      // full MSFS braking from 2700 psi of metered pressure (the system runs 2900-3000 psi), proportionally less below;
      // a locked (skidding) pair brakes at 60 %; a slipping park brake still brakes with the accumulator pressure
      const double skid = 0.5 * (lock[i][0] ? 0.6 : 1) + 0.5 * (lock[i][1] ? 0.6 : 1);
      const double emer = slip ? h.park_acc / 3000 : 0;
      // full metered pressure = BRK_MSFS of the MSFS brake: with DISC a full-pedal stop shall be about 0.40 g in the mean (landing field length
      // 1 268 m at 28 t flap 35 = about 760 m unfactored, 475 m of it on the ground). L:DH8D_BRK_SCALE > 0 = value for tests.
      static const double BRK_MSFS = 0.44;    // the drag of the flat propellers comes on top (above)
      static int lv_bs = -1; if (lv_bs < 0) lv_bs = lv("DH8D_BRK_SCALE");
      const double bs = lvg(lv_bs) > 0.01 ? lvg(lv_bs) : BRK_MSFS;
      const double out = (brk_free ? b[i] : std::max({std::fmin(1.0, h.brk_p[i] / 2700) * bs * skid, emer, SX.emer_pull * h.park_acc / 3000 * bs})) + disc_drag(i, t);
      // MSFS bends AXIS_*_BRAKE_SET (0.25 -> 0.08, 0.5 -> 0.27, 0.75 -> 0.53), but takes the first
      // value after "both released" straight: half pedal gives 0.27 left and 0.095 right. The bend is taken out here, and the value after a
      // release goes out twice, so both sides brake alike.
      static const double BAX[5][2] = {{0, 0}, {0.08, 0.25}, {0.27, 0.5}, {0.53, 0.75}, {1, 1}};   // wanted brake position -> axis
      const double y = clamp(out, 0, 1); double xa = 1;
      for (int k = 1; k < 5; k++) if (y <= BAX[k][0]) { xa = BAX[k - 1][1] + (BAX[k][1] - BAX[k - 1][1]) * (y - BAX[k - 1][0]) / (BAX[k][0] - BAX[k - 1][0]); break; }
      const double ax = std::floor(xa * 32767 - 16383 + 0.5);
      static bool again[2] = {false, false};
      const bool rel = brk_sent[i] <= -16383;
      if (ax != brk_sent[i] || again[i]) { again[i] = ax != brk_sent[i] && rel && ax > -16383; dh8::hw_brake_mark(i, ax); kev(i ? "AXIS_RIGHT_BRAKE_SET" : "AXIS_LEFT_BRAKE_SET", ax); brk_sent[i] = ax; brk_tx_t = now(); }
    }
  } else if (!brk_free && (brk_inh || SX.p_brk < 500)) {   // pedals with MSFS: its brake position is pulled back to 0
    if (b[0] > 0.005) a_bt_l.set(0);
    if (b[1] > 0.005) a_bt_r.set(0);
  }
  // fuselage contact (tail strike) on the main wheels
  // a rotation to 8 deg is normal, so 8.5 on
  // the take-off roll; on landing the struts are compressed: 7.5 for 15 s after the touchdown
  static double tw_gnd_t = 1e9; tw_gnd_t = S.on_ground ? tw_gnd_t + t : 0;
  if (S.on_ground && S.pitch > (tw_gnd_t < 15 ? 7.5 : 8.5)) touched = true;
  if (S.on_ground && !on(BATT_MASTER)) touched = false;
  SX.touched_rwy = pwr && touched;
  lvs(lv_trwy, touched ? 1 : 0);
  h.emer_brk_p = (on(EMER_BRAKE) || park > 0.5) ? h.park_acc : SX.emer_pull * h.park_acc;
  lvs(lv_bp[0], h.brk_p[0]); lvs(lv_bp[1], h.brk_p[1]); lvs(lv_bp[2], h.emer_brk_p);
  // what a hydraulic loss takes away, one word for displays, the EFB and the sim-side links that are still open
  // L:DH8D_HYD_INOP bit 0 normal brakes, 1 flap drive, 2 nose-wheel steering, 3 inboard
  // spoilers, 4 outboard spoilers, 5 lower rudder actuator, 6 upper rudder actuator, 7 emergency / park brake accumulator.
  // L:DH8D_HYD_INOP_OFF = 1 holds the word at 0 (escape for anything that acts on it).
  {
    static int lv_inop = -2, lv_inop_off = -1;
    if (lv_inop == -2) { lv_inop = lv("DH8D_HYD_INOP"); lv_inop_off = lv("DH8D_HYD_INOP_OFF"); }
    int w = 0;
    if (SX.p_brk < 500) w |= 1;
    if (S.hy.p[0] < 2100) w |= 2;
    if (SX.p_gear <= 1000) w |= 4;
    if (SX.p_brk < 1000) w |= 8;
    if (SX.p_gear < 1000) w |= 16;
    if (S.hy.p[0] < 1000) w |= 32;
    if (S.hy.p[1] < 1000) w |= 64;
    if (h.park_acc < 500) w |= 128;
    lvs(lv_inop, lvg(lv_inop_off) > 0.5 ? 0 : w);
  }
  lvs(lv_brk_p, h.park_acc);
  // heat = braking energy (metered pressure share x ground speed: ~28 C/s per side at full braking and 100 kt, from
  // ~0.35 g on ~28 t into ~100 kJ/K of brake + wheel per side, estimate); cooling to OAT with time constants (estimates):
  // ~40 min standing, faster rolling, ~5 min in flight gear down, ~30 min in the wheel wells
  for (int i = 0; i < 2; i++) {
    const double eff = std::fmax(h.brk_p[i] > 500 ? h.brk_p[i] / 2700 : 0, (h.emer_brk_p > 500 ? std::fmin(1.0, h.emer_brk_p / 3000) : 0) * park);
    const double k_cool = h.wow ? 1.0 / 2400 + 0.00003 * S.gs : (h.gear[i + 1] > 0.5 ? 1.0 / 300 : 1.0 / 1800);
    brake_temp[i] += (clamp(eff, 0, 1) * S.gs * 0.28 - (brake_temp[i] - S.oat) * k_cool) * t;
    brake_temp[i] = clamp(brake_temp[i], S.oat, 900);
  }
  lvs(lv_brk_t, brake_temp[0]); lvs(lv_brk_tr, brake_temp[1]);
  lamp(BRK_HOT_L, pwr && brake_temp[0] > 300 ? 1 : 0);
  lamp(BRK_HOT_R, pwr && brake_temp[1] > 300 ? 1 : 0);
}

// ---- state slots (keep.h)
DH8D_KEEP(airframe) {
  KEEP(nws_was, nws_on_t, nws_ctr_t);
  KEEP(brake_temp, horn_muted, alt_rel, dn_sel_t, touched, dn_lock, up_lock, S.hy.gear, S.hy.door, S.hy.gear_locked, S.hy.gear_seq, SX.nose_lock, SX.gear_alt_ext, SX.emer_pull);
  KEEP(as_t, as_p0, as_t0); KEEP(wow_t, brk_inh);
}
// ---- end of state slots

}  // namespace dh8d

DH8D_SYSTEM(airframe, ::dh8d::O_GEAR, ::dh8d::init, ::dh8d::update)

// msfs_sc.cpp: the toe-brake events (AXIS_LEFT / RIGHT_BRAKE_SET, *_LINEAR_SET, BRAKES, BRAKES_LEFT / _RIGHT) are masked
// from now on: this module brakes MSFS (airframe.cpp brakes section)
namespace dh8 {
void hw_brake_watch(bool on) {
  if (on != g_brk_watch) log("dh8d brakes: toe brakes %s", on ? "intercepted (hydraulic brake model drives MSFS)" : "released to MSFS");
  g_brk_watch = on;
  dh8d::brk_sent[0] = dh8d::brk_sent[1] = NAN;
}
}  // namespace dh8
