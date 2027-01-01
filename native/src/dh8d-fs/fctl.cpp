// Flight-control hydraulics: roll / ground spoilers, rudder actuator shut-offs, flap drive.
//  Roll spoilers: an inboard and an outboard panel per wing; the inboard pair on No. 1 hydraulics (behind the No. 1 ISO valve), the outboard pair on No. 2
//   (behind the No. 2 ISO valve); low-pressure switches at 900 psi (ROLL SPLR x HYD; not for the outboard pair while it is locked out).
//   Flight mode: the panels of the down-going wing move in proportion to the roll command; above 170 KIAS the FCECU disables the outboard pair (No. 2
//    unload valve), back in below 165 KIAS. The roll command is the interconnected control wheels = the aileron command (fcs.cpp writes A:AILERON POSITION).
//    ROLL DISC pulled: the pilot's (left) wheel drives the spoilers alone, the copilot's wheel the ailerons (fcs_pilot); CONTROL LOCK holds the wheels.
//   Ground mode: SPOILERS switch at FLIGHT, both power levers below flight idle + 12 deg and weight on wheels: the roll input is cancelled and every powered
//    pair extends fully (lift dump). TAXI keeps them down. The switch is held at TAXI by a solenoid and returns to FLIGHT by itself when both power levers
//    pass flight idle + 12 deg. A pair that does not extend within 5 s, or stays up at TAXI: ROLL SPLR INBD / OUTBD GND.
//   SPLR 1 / SPLR 2 PUSH OFF shut off the inboard / outboard pair (hold-down pressure retracts it, ROLL SPLR x HYD).
//  Rudder: lower actuator on No. 1, upper on No. 2. RUD 1 / RUD 2 PUSH OFF depressurise their actuator (# x RUD HYD). A detected actuator fault lights the
//   PUSH OFF legend until the crew presses it.
//  Published: L:DH8D_SPLR_LO / _LI / _RI / _RO (0..1 = panel position), L:DH8D_SPLR_GND (bit 0 inboard, bit 1 outboard pair in ground mode),
//   L:DH8D_SPLR_OUTBD_LOCK, L:DH8D_RUD_ACT (bit 0 lower, bit 1 upper actuator powered). SX.splr* / rud_off for the cautions and the displays.
//  MSFS: the lift dump is the MSFS spoiler handle (flight_model.cfg spoiler_handle_available = 1, no MSFS auto-spoiler): SPOILERS_SET = the share of the
//   panels extended in ground mode, re-sent while the handle read-back differs. Roll authority of the roll spoilers in the air stays with the MSFS
//   spoilerons on the aileron (flight_model.cfg). L:DH8D_SPLR_SYNC_OFF = 1 disables the handle write.
//  Failure hooks (L:var = 1): DH8D_FAIL_RUD_ACT1 / 2 (actuator fault -> PUSH OFF legend), DH8D_FAIL_SPLR_JAM1 / 2 (pair floating / uncommanded -> SPLR x PUSH
//   OFF legend), DH8D_FAIL_ROLL_SPLR_INBD_GND / _OUTBD_GND (1 = the lift-dump valves of that pair do not open, 2 = they stay open: the pair stays up at TAXI),
//   DH8D_FAIL_SPLR_OUTBD_LOCK (outboard lock-out frozen -> SPLR OUTBD beyond 185 kt / below 150 kt), DH8D_FAIL_FLAP_DRIVE (1 stopped, 2 slow),
//   DH8D_FAIL_FLAP_ASYM (flap block below).
#include "cb.h"
#include "keep.h"
#include "sys.h"
#include "pwr.h"
#include "afcs.h"

namespace dh8d {
// remembered between frames and stored with a state (end of the file)
static bool fcu_latch = false; static bool fcu_had_p = false; static int fcu_ref = -1; static double fcu_test_t = 0;

static int lv_rollk = -1;
static AV a_ail{"AILERON POSITION", "position", 0}, a_hdl{"SPOILERS HANDLE POSITION", "percent over 100", 0};
static int lv_s[4] = {-1, -1, -1, -1}, lv_gnd = -1, lv_lock = -1, lv_rud = -1, lv_sync = -1, lv_sadv = -1;
static int lv_frud[2] = {-1, -1}, lv_fjam[2] = {-1, -1}, lv_fgnd[2] = {-1, -1}, lv_flock = -1;
static double pos[4], k_spl = -1, resync_t = 0, hdl_last = NAN, want_last = -1;
static int retry = 0;
static bool ob_lock = false;
constexpr double kSplrPsi = 900;                   // PCU low-pressure switches
// flaps on No. 1 hydraulics
static AV a_tefl{"TRAILING EDGE FLAPS LEFT PERCENT", "percent over 100", 0}, a_tefr{"TRAILING EDGE FLAPS RIGHT PERCENT", "percent over 100", 0};
static AV a_flh{"FLAPS HANDLE INDEX", "number", 0};
static int lv_inop_off = -1, lv_fdrive = -1, lv_fhold = -1;
static double fl_hold = NAN;
// FLAP DRIVE modes + asymmetry (right drive line)
static int lv_fasym = -1, lv_fasym_deg = -1;
static double fr_hold = NAN;
static bool asym_stop = false;
static int lv_fcable = -1;   // DH8D_FAIL_SPLR_CABLE: the cables from the wheel to the spoilers are broken, both pairs float until pushed off

static void init() {
  lv_inop_off = lv("DH8D_HYD_INOP_OFF"); lv_fdrive = lv("DH8D_FAIL_FLAP_DRIVE"); lv_fhold = lv("DH8D_FLAP_HOLD");
  lv_fasym = lv("DH8D_FAIL_FLAP_ASYM"); lv_fasym_deg = lv("DH8D_FLAP_ASYM_DEG");
  const char *n[4] = {"DH8D_SPLR_LO", "DH8D_SPLR_LI", "DH8D_SPLR_RI", "DH8D_SPLR_RO"};
  for (int i = 0; i < 4; i++) lv_s[i] = lv(n[i]);
  lv_gnd = lv("DH8D_SPLR_GND"); lv_lock = lv("DH8D_SPLR_OUTBD_LOCK"); lv_rud = lv("DH8D_RUD_ACT"); lv_sync = lv("DH8D_SPLR_SYNC_OFF");
  lv_sadv = lv("DH8D_FCS_SPLR_ADV");
  lv_frud[0] = lv("DH8D_FAIL_RUD_ACT1"); lv_frud[1] = lv("DH8D_FAIL_RUD_ACT2");
  lv_fjam[0] = lv("DH8D_FAIL_SPLR_JAM1"); lv_fjam[1] = lv("DH8D_FAIL_SPLR_JAM2");
  lv_fcable = lv("DH8D_FAIL_SPLR_CABLE"); lv_flock = lv("DH8D_FAIL_SPLR_OUTBD_LOCK"); lv_rollk = lv("DH8D_ROLL_AUTH");
  lv_fgnd[0] = lv("DH8D_FAIL_ROLL_SPLR_INBD_GND"); lv_fgnd[1] = lv("DH8D_FAIL_ROLL_SPLR_OUTBD_GND");   // = the WARN caution hooks
}

// roll command of the spoiler quadrant, -1..+1 (+ = right wing down)
static double roll_cmd() {
  if (on(GUST_LOCK)) return 0;                     // CONTROL LOCK: wheels held at neutral
  if (on(ROLL_DISC)) return fcs_pilot(1);          // wheels split: the pilot's (left) wheel = the spoilers
  const double k = lvg(lv_rollk);                  // share of the aileron travel at full wheel (fcs.cpp roll_auth)
  return clamp(a_ail.get() / (k > 0.2 ? k : 1), -1, 1);   // interconnected wheels: with the ailerons (also the AP servo)
}

static void update() {
  const double t = dt();
  const Hyd &h = S.hy;
  const bool pwr = S.el.dc_any();

  // ---------------------------------------------------------------- rudder actuators
  const Ctl rsw[2] = {RUD1_OFF, RUD2_OFF};
  int act = 0;
  // only one RUD PUSH OFF at a time - both pressed re-pressurises both PCUs (PUSH legends on)
  const bool both_off = on(RUD1_OFF) && on(RUD2_OFF);
  for (int i = 0; i < 2; i++) {
    SX.rud_off[i] = on(rsw[i]) && !both_off && !cb_off(CB_RUD_ISOL);
    lamp(rsw[i], pwr && (SX.rud_off[i] || both_off || lvg(lv_frud[i]) > 0.5) ? 1 : 0);
    if (!SX.rud_off[i] && h.p[i] >= 1000 && !SF.hyd_cut[i]) act |= 1 << i;
  }
  lvs(lv_rud, act);

  // ---------------------------------------------------------------- spoilers
  const Ctl ssw[2] = {SPLR1_OFF, SPLR2_OFF};
  const double psup[2] = {SX.p_brk, SX.p_gear};                      // inboard: No. 1, outboard: No. 2 (behind the ISO valves)
  bool ok[2];
  const bool cable = lvg(lv_fcable) > 0.5;
  for (int i = 0; i < 2; i++) {
    SX.splr_off[i] = on(ssw[i]);
    // PUSH OFF legend: pushed off, a jammed pair, or (wheels disconnected) the spoiler wheel far ahead of the ailerons (fcs.cpp)
    lamp(ssw[i], pwr && (SX.splr_off[i] || std::lround(lvg(lv_fjam[i])) == 1 || lvg(lv_sadv) > 0.5) ? 1 : 0);
    ok[i] = !SX.splr_off[i] && psup[i] >= kSplrPsi && !cable;
  }
  // DH8D_FAIL_SPLR_OUTBD_LOCK freezes the lock-out where it is: SPLR OUTBD once the pair is still free above 185 kt or
  // still locked below 150 kt
  if (lvg(lv_flock) < 0.5) { if (S.ias > 170) ob_lock = true; else if (S.ias < 165) ob_lock = false; }
  SX.splr_outbd_lock = ob_lock;
  // pressure switches at the PCUs (behind the push-off); the locked-out outboard pair has its pressure taken away and does not count
  SX.splr_press_lo[0] = psup[0] < kSplrPsi || SX.splr_off[0] || cable;
  SX.splr_press_lo[1] = ((psup[1] < kSplrPsi || cable) && !ob_lock) || SX.splr_off[1];
  // SPLR OUTBD: lock-out not done above 185 / not undone below 150 KIAS, or no pressure for the outboard PCUs at any speed, on the ground as well
  SX.splr_outbd_fault = pwr && (psup[1] < kSplrPsi || SX.splr_off[1] || (!S.on_ground && ((S.ias > 185 && !ob_lock) || (S.ias < 150 && ob_lock))));
  constexpr double kPlFi12 = PL_FI + 12.0 * (0.88 - PL_FI) / 36.0;   // flight idle + 12 deg of lever travel
  const bool pl_lo = S.en.pla[0] / 100.0 < kPlFi12 && S.en.pla[1] / 100.0 < kPlFi12;
  if (ctl(SPLR_FLT_TAXI) < 0.5 && pwr && S.en.pla[0] / 100.0 > kPlFi12 && S.en.pla[1] / 100.0 > kPlFi12) ctl_set(SPLR_FLT_TAXI, 1);
  const bool gnd_mode = pwr && ctl(SPLR_FLT_TAXI) > 0.5 && h.wow && pl_lo;
  static double gnd_t[2] = {0, 0}; static bool gnd_c[2] = {false, false};
  for (int i = 0; i < 2; i++) {
    const int fg = (int)std::lround(lvg(lv_fgnd[i]));   // 1 lift-dump valves do not open, 2 they stay open
    SX.splr_gnd[i] = ok[i] && ((gnd_mode && fg != 1) || (fg == 2 && SX.splr_gnd[i] && h.wow));
    // ROLL SPLR x GND: not extended 5 s after the command, or extended 5 s after TAXI; an unpowered aircraft at the gate does not count
    const bool taxi = ctl(SPLR_FLT_TAXI) < 0.5, up_ = pos[i == 0 ? 1 : 0] > 0.5 && pos[i == 0 ? 2 : 3] > 0.5;
    const bool bad = h.wow && (S.en.running[0] || S.en.running[1]) && (taxi ? up_ : gnd_mode && !up_);
    gnd_t[i] = bad ? gnd_t[i] + t : 0;
    if (gnd_t[i] > 5) gnd_c[i] = true; else if (!h.wow || (taxi ? !up_ : up_)) gnd_c[i] = false;
    SX.splr_gnd_caut[i] = pwr && gnd_c[i];
  }
  // roll: panels of the down-going wing (+ = right wing down -> right panels), in proportion to the aileron, after a
  // small wheel angle; full panel at 70 % of the roll command
  const double ail = roll_cmd();
  const double up[2] = {clamp(-ail * 1.6 - 0.12, 0, 1), clamp(ail * 1.6 - 0.12, 0, 1)};   // left, right
  // panel order LO, LI, RI, RO; pair 0 = inboard, 1 = outboard
  const int pair[4] = {1, 0, 0, 1}, side[4] = {0, 0, 1, 1};
  SX.splr_roll = 0;
  for (int i = 0; i < 4; i++) {
    const int p = pair[i];
    double tgt = 0;
    if (SX.splr_gnd[p]) tgt = 1;
    else if (ok[p] && !gnd_mode && !(p == 1 && ob_lock)) tgt = up[side[i]];
    else if (!ok[p] && !SX.splr_off[p] && lvg(lv_fjam[p]) > 0.5) tgt = 0.4;       // floating panel until pushed off
    else if (cable && !SX.splr_off[p] && !(p == 1 && ob_lock)) tgt = 0.1;
    // uncommanded panel: the aircraft rolls with no wheel input. The left panel of
    // the pair comes up by itself (= 1: PUSH OFF lit, pushing the pair off retracts it; = 2: stuck up, no light). The
    // half extension and its rolling moment are estimates
    const int unc = side[i] == 0 && !S.on_ground ? (int)std::lround(lvg(lv_fjam[p])) : 0;
    if (unc == 2 || (unc == 1 && ok[p] && !(p == 1 && ob_lock))) { tgt = std::fmax(tgt, 0.6); SX.splr_roll -= 0.12 * pos[i]; }
    // powered panels move fast and a pushed-off pair is driven down by its hold-down pressure; a panel without pressure
    // blows down with the airflow (slowly at rest)
    const double rate = ok[p] ? 4.0 : SX.splr_off[p] ? 2.5 : 0.3 + clamp(S.ias / 100, 0, 1.5);
    pos[i] = approach(pos[i], tgt, rate, t);
    SX.splr[i] = pos[i];
    lvs(lv_s[i], std::round(pos[i] * 1000) / 1000);
  }
  lvs(lv_gnd, (SX.splr_gnd[0] ? 1 : 0) + (SX.splr_gnd[1] ? 2 : 0));
  lvs(lv_lock, ob_lock ? 1 : 0);
  // MSFS lift dump = the spoiler handle, half per pair extended in ground mode. Sent on change; while the MSFS handle reads
  // elsewhere it is re-sent every 0.5 s, up to 3 times after a change of the target (event dropped) and again whenever the
  // handle moves away (a hardware spoiler axis / key: the DH8D has no spoiler lever)
  if (lvg(lv_sync) < 0.5) {
    const double want = std::round(((SX.splr_gnd[0] ? 0.5 : 0) + (SX.splr_gnd[1] ? 0.5 : 0)) * 16383);
    kev_once("SPOILERS_SET", want, k_spl);
    const double hdl = a_hdl.get();
    if (want != want_last) { want_last = want; retry = 3; resync_t = 0; }
    if (hdl == hdl && hdl_last == hdl_last && std::fabs(hdl - hdl_last) > 0.005) { if (retry < 2) retry = 2; }
    hdl_last = hdl;
    resync_t = retry > 0 && hdl == hdl && std::fabs(hdl - want / 16383) > 0.02 ? resync_t + t : 0;
    if (resync_t > 0.5) { kev("SPOILERS_SET", want); resync_t = 0; retry--; }
  }

  // ---------------------------------------------------------------- flaps (No. 1 hydraulics)
  // The flap power unit is fed through the No. 1 priority valve:
  // without it the flaps stay where they are while the lever moves on; a FLAP DRIVE fault (hook
  // DH8D_FAIL_FLAP_DRIVE) also stops them. On the standby power unit alone they
  // move slower: half the normal rate (flight_model.cfg extending-time 37 s). MSFS drives its flaps toward the handle by
  // itself, so the trailing-edge position is written back every frame while frozen / slowed. L:DH8D_FLAP_HOLD = 1 frozen,
  // 2 slowed. L:DH8D_HYD_INOP_OFF = 1 leaves the MSFS flaps alone.
  // L:DH8D_FAIL_FLAP_DRIVE = 1 the drive stops, the flaps
  // stay where they are, also between gates ; = 2 drive fault with the flaps still working at reduced
  // performance (half rate, estimate). L:DH8D_FAIL_FLAP_ASYM = 1: right drive line broken, the right flaps stay behind; the FCU stops the drive at
  // 1.5 deg of asymmetry (estimate; the no-backs hold both sides) -> FLAP DRIVE. Both reset themselves when the fault goes. L:DH8D_FLAP_ASYM_DEG = left minus right (deg).
  {
    const double fl = a_tefl.get(), fr = a_tefr.get(), f = 0.5 * (fl + fr);
    static double run_t = 0; run_t = state_loading() ? 5 : run_t + t;   // 5 s grace after loading: MSFS sets the flight's flaps itself; not after a saved state
    const bool esc = lvg(lv_inop_off) > 0.5 || run_t < 5;
    const int drv = (int)std::lround(lvg(lv_fdrive));
    static bool fcu_lock = false;
    const bool asym_f = !esc && lvg(lv_fasym) > 0.5;
    if (!asym_f) { asym_stop = false; fr_hold = NAN; }
    else if (!(fr_hold == fr_hold)) fr_hold = fr;           // the right side stops where the drive line broke
    const double fl_now = fl_hold == fl_hold ? fl_hold : fl;
    if (asym_f && std::fabs(fl_now - fr_hold) * 35 > 1.5) asym_stop = true;
    // FLAP POWER = the flap control unit has locked out: lever moved without No. 1 pressure, or the
    // pressure lost while the flaps were moving. Lever back to the flaps is not enough: FLAPS CONT breaker out and in clears it,
    // then 20 s of self test in flight, 30 s on the ground; a lever movement in that time locks it again.
    {
      bool &latch = fcu_latch; bool &had_p = fcu_had_p; int &ref = fcu_ref; double &test_t = fcu_test_t;
      static const double G[5] = {0, 5, 10, 15, 35};
      const int lever = (int)std::lround(a_flh.get());
      const bool p1 = h.p[0] >= 2100;
      if (esc || repaired() || SX.lock_clr[2]) { latch = false; ref = lever; test_t = 0; SX.lock_clr[2] = false; }
      else if (!eqp(EQ_FLAPS_CONT)) { latch = false; ref = -1; test_t = S.on_ground ? 30 : 20; }
      else {
        if (ref < 0) ref = lever;
        test_t = std::fmax(0, test_t - t);
        if (lever != ref) { if (p1 && test_t <= 0 && !latch) ref = lever; else latch = true; }
        if (had_p && !p1 && lever >= 0 && lever < 5 && std::fabs(f * 35 - G[lever]) > 1.5) latch = true;
      }
      had_p = p1;
      fcu_lock = latch || test_t > 0;
      SX.flap_power = pwr && latch;
    }
    const bool frozen = !esc && (h.p[0] < 2100 || fcu_lock || drv == 1 || drv >= 3 || asym_stop || !eqp(EQ_FLAPS_CONT));   // FLAPS CONT breaker
    const bool slow = !esc && !frozen && ((h.stby && !h.edp[0]) || drv == 2);
    if (frozen) { if (!(fl_hold == fl_hold)) fl_hold = asym_f ? fl : f; }
    else if (slow) { if (!(fl_hold == fl_hold)) fl_hold = f; fl_hold += clamp(f - fl_hold, -t / 74.0, t / 74.0); }
    else fl_hold = NAN;
    const double wl = fl_hold == fl_hold ? fl_hold : fl, wr = fr_hold == fr_hold ? fr_hold : (fl_hold == fl_hold ? fl_hold : fr);
    if (std::fabs(fl - wl) > 0.0005) a_tefl.set(wl);
    if (std::fabs(fr - wr) > 0.0005) a_tefr.set(wr);
    lvs(lv_fhold, frozen ? 1 : slow ? 2 : 0);
    lvs(lv_fasym_deg, std::round((wl - wr) * 35 * 10) / 10);
    SX.flap_drive = pwr && !esc && (drv >= 1 || asym_stop);
  }
}

// ---- state slots (keep.h)
DH8D_KEEP(fctl) {
  KEEP(fcu_latch, fcu_had_p, fcu_ref, fcu_test_t);
  KEEP(pos, fl_hold, fr_hold, asym_stop, ob_lock, SX.splr_off, SX.rud_off); }
// ---- end of state slots

}  // namespace dh8d

DH8D_SYSTEM(fctl, ::dh8d::O_GEAR + 2, ::dh8d::init, ::dh8d::update)
