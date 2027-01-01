// dh8d-fs: control table I/O (L:DH8D_* vars), MSFS A:var / K: event helpers, frame-level edges and the default
// cold & dark switch positions. Runs first (O_INPUT) so every system sees this frame's positions + edges.
#include "dh8d.h"
#include "dh8d_radio.h"
#include "pwr.h"
#include "thrcal.h"
#include "hwbtn.h"
#include "../core/core_int.h"
#include "../gfx/gfx.h"
#include <cmath>
#include <cstdio>
#include <cstring>

namespace dh8d {

DH8D S;

struct CtlIo { int lv = -1, lamp = -1, aux = -1, aux2 = -1, anim = -1; double v = 0, prev = 0, lampv = -1, animv = 0; bool edge = false, chg = false, dead = false, was_dead = false, mchg = false, medge = false; double mv = 0; };
static CtlIo IO[CTL_COUNT];
static double g_dt = 0, g_now = 0;

double ctl(Ctl c) { return IO[c].v; }
void ctl_set(Ctl c, double v) { IO[c].v = v; if (IO[c].lv >= 0) IO[c].mv = v; if (IO[c].lv >= 0) dh8::lvar_set(IO[c].lv, v); }
bool on(Ctl c) { return IO[c].v >= 0.5; }
bool edge(Ctl c) { return IO[c].edge; }
bool changed(Ctl c) { return IO[c].chg; }
bool ctl_moved(Ctl c) { return IO[c].mchg; }
double ctl_raw(Ctl c) { return IO[c].mv; }
bool ctl_rawedge(Ctl c) { return IO[c].medge; }
void ctl_dead(Ctl c, bool dead) { IO[c].dead = dead; }
void lamp(Ctl c, double v) { IO[c].lampv = v; }
double lamp_raw(Ctl c) { return IO[c].lampv; }
double cover(Ctl c) { return IO[c].aux >= 0 ? dh8::lvar_get(IO[c].aux) : 1; }
double rot(Ctl c) { return IO[c].aux >= 0 ? dh8::lvar_get(IO[c].aux) : 1; }
static void enc_turn(CtlIo &io, int n) {
  io.animv += 0.0625 * n;                       // knob turns 1/16 per click
  io.animv -= std::floor(io.animv);
  if (io.anim >= 0) dh8::lvar_set(io.anim, io.animv);
}
int enc(Ctl c) {
  CtlIo &io = IO[c];
  if (io.aux < 0) return 0;
  double v = dh8::lvar_get(io.aux);
  if (v == 0) return 0;
  dh8::lvar_set(io.aux, 0); dh8::g::cache_touch();
  int n = (int)std::lround(v);
  enc_turn(io, n);
  return io.dead ? 0 : n;
}
void enc_turned(int inc_lvar, int n) {
  if (inc_lvar < 0 || !n) return;
  for (int i = 0; i < CTL_COUNT; i++)
    if (IO[i].aux == inc_lvar && kCtl[i].kind == CK_ENC) { enc_turn(IO[i], n); return; }
}
static double g_enc_rate[CTL_COUNT], g_enc_t[CTL_COUNT];
static signed char g_enc_dir[CTL_COUNT];
int enc_fast(Ctl c, int m2, int m3, int *mult) {
  const int n = enc(c);
  int m = 1;
  if (n) {
    const double tn = g_now, TAU = 0.35;
    double r = g_enc_rate[c] * std::exp(-std::fmax(0.0, tn - g_enc_t[c]) / TAU);
    const int d = n > 0 ? 1 : -1;
    if (d != g_enc_dir[c]) r = 0;                               // turned back: fine again (no overshoot past the turn point)
    // the rate of the frames BEFORE this one picks the multiplier: a first batch after a pause is always fine steps.
    // Steady turning: 10 notches / s settles at r 2.96 (x1), ~11.4 / s reaches 3.5 (x m2), ~21 / s reaches 7 (x m3)
    m = r < 3.5 ? 1 : r < 7.0 ? m2 : m3;
    // one frame counts at most 3 notches: MSFS delivers 1..2 per frame even on a fast spin; a big batch is a stalled
    // frame or a scripted turn and must not make the next notches coarse
    g_enc_rate[c] = r + (std::abs(n) < 3 ? std::abs(n) : 3); g_enc_t[c] = tn; g_enc_dir[c] = (signed char)d;
  }
  if (mult) *mult = m;
  return n * m;
}
double enc_snap(double v, double step, int n, int mult) {
  const double t = v + n * step;
  if (mult <= 1 || step <= 0) return t;
  const double q = step * mult;                               // the coarse step (n is already count x mult)
  return n > 0 ? std::floor(t / q + 1e-9) * q : std::ceil(t / q - 1e-9) * q;
}
bool enc_push(Ctl c) {
  CtlIo &io = IO[c];
  if (io.aux2 < 0) return false;
  if (dh8::lvar_get(io.aux2) > 0.5) { dh8::lvar_set(io.aux2, 0); return !io.dead; }
  return false;
}

double AV::get() {
  if (id == -2) { id = dh8::plat::avar_id(name); u = dh8::plat::unit_id(unit); }
  if (id < 0) return 0;
  double v = dh8::plat::avar_get(id, u, idx);
  return v == v ? v : 0;
}
void AV::set(double v) {
  if (id == -2) { id = dh8::plat::avar_id(name); u = dh8::plat::unit_id(unit); }
  if (id >= 0) dh8::plat::avar_set(id, u, idx, v);
}
void kev(const char *ev, double v) {
#ifdef DH8_MSFS2020
  // MSFS 2020 - a throttle event of our own (spawn hold, EFB states) moves the power lever L:var, not the MSFS
  // throttle (the FADEC actuator, engines.cpp); the same handler as the masked hardware keys (dh8d-fs/thrcal.cpp)
  if ((std::strstr(ev, "THROTTLE") == ev || std::strstr(ev, "SET_THROTTLE") == ev || !std::strcmp(ev, "INCREASE_THROTTLE") ||
       !std::strcmp(ev, "DECREASE_THROTTLE")) && thr::key(ev, v)) return;
#endif
  if (!std::strcmp(ev, "AUTOPILOT_OFF")) hwb::own_off();
  char c[160]; std::snprintf(c, sizeof c, "%.10g (>K:%s)", v, ev); dh8::plat::calc(c);
}
void kev2(const char *ev, double a, double b) { char c[160]; std::snprintf(c, sizeof c, "%.10g %.10g (>K:2:%s)", a, b, ev); dh8::plat::calc(c); }
void kev_once(const char *ev, double v, double &last) { if (v != last) { kev(ev, v); last = v; } }
double dt() { return g_dt; }
double now() { return g_now; }
void clock_ahead(double t) { dh8::run_time_ahead(t); if (t > g_now) g_now = t; }
int lv(const char *name) { return dh8::lvar_id(name); }
static unsigned char g_fbit[8192];
static struct { int id; double v; } g_force[96]; static int g_force_n = 0;
double lvg_raw(int id) { return id >= 0 ? dh8::lvar_get(id) : 0; }
double lvg(int id) {
  if (id < 0) return 0;
  const double v = dh8::lvar_get(id);
  if (g_fbit[(id >> 3) & 8191] & (1 << (id & 7))) for (int i = 0; i < g_force_n; i++) if (g_force[i].id == id) return g_force[i].v > v ? g_force[i].v : v;
  return v;
}
void lv_force(int id, double v) {
  if (id < 0) return;
  for (int i = 0; i < g_force_n; i++) if (g_force[i].id == id) { g_force[i].v = v; return; }
  if (v <= 0 || g_force_n >= 96) return;
  g_force[g_force_n].id = id; g_force[g_force_n++].v = v;
  g_fbit[(id >> 3) & 8191] |= (unsigned char)(1 << (id & 7));
}
void lvs(int id, double v) { if (id >= 0) dh8::lvar_set(id, v); }
static int g_load_seq = 0;
void state_load_mark(const char *why) { g_load_seq++; dh8::log("dh8d: state load (%s)", why); }
int state_load_seq() { return g_load_seq; }

// ---- frame -------------------------------------------------------------------------------------------------------------
static AV a_gnd{"SIM ON GROUND", "bool", 0}, a_ias{"AIRSPEED INDICATED", "knots", 0}, a_alt{"INDICATED ALTITUDE", "feet", 0};
static AV a_ra{"RADIO HEIGHT", "feet", 0}, a_cg_h{"STATIC CG TO GROUND", "feet", 0}, a_vs{"VERTICAL SPEED", "feet per minute", 0}, a_gs{"GROUND VELOCITY", "knots", 0};
static AV a_hdg{"PLANE HEADING DEGREES MAGNETIC", "degrees", 0}, a_trk{"GPS GROUND MAGNETIC TRACK", "degrees", 0};
static AV a_pitch{"PLANE PITCH DEGREES", "degrees", 0}, a_bank{"PLANE BANK DEGREES", "degrees", 0};
static const double GEAR_DOWN = 8.61, GEAR_AFT = 4.40;      // ft
static double radio_height() {
  const double h = a_ra.get(), p = clamp(-a_pitch.get(), -20, 20) * 0.0174532925;
  return a_cg_h.get() > 1 ? std::fmax(0, h - GEAR_DOWN * std::cos(p) - GEAR_AFT * std::sin(p)) : h;
}
static AV a_oat{"AMBIENT TEMPERATURE", "celsius", 0}, a_tat{"TOTAL AIR TEMPERATURE", "celsius", 0}, a_mach{"AIRSPEED MACH", "mach", 0};
static AV a_plat{"PLANE LATITUDE", "degrees", 0}, a_plon{"PLANE LONGITUDE", "degrees", 0};
static int lv_ready = -1, lv_state = -1;
static int lv_pn = -1, lv_pk = -1, lv_pe = -1, lv_px = -1, lv_py = -1, lv_own = -1;

enum SpawnKind { SP_NONE = 0, SP_COLD = 1, SP_GND_RUN = 2, SP_RWY = 3, SP_AIR = 4 };
static AV a_comb1{"GENERAL ENG COMBUSTION", "bool", 1}, a_comb2{"GENERAL ENG COMBUSTION", "bool", 2};
static AV a_rwy{"ON ANY RUNWAY", "bool", 0}, a_palt{"PRESSURE ALTITUDE", "feet", 0};
static int lv_flt = -1, lv_spawn = -1;
static int g_air_stage = 0;          // air spawn AFCS / pressurisation sequence (air_seq), 0 idle, 9 done
static double g_air_t = 0;
// a crew press of a latching FGCP / panel push button (CK_PB: every change of the L:var is one press) in this frame: the
// systems after O_INPUT see changed() now, the L:var keeps the new value
static void press(Ctl c) {
  CtlIo &io = IO[c];
  const double nv = io.v >= 0.5 ? 0 : 1;
  io.v = nv; io.chg = true; io.edge = nv >= 0.5;
  if (io.lv >= 0) dh8::lvar_set(io.lv, nv);
}
// a position set without a transition (as the flight-ready switch list below)
static void put(Ctl c, double v) { IO[c].v = IO[c].prev = IO[c].mv = v; if (IO[c].lv >= 0) dh8::lvar_set(IO[c].lv, v); }
void ctl_put(Ctl c, double v) { put(c, v); }   // EFB panel restore (efb_states.cpp)

namespace {
struct Hold {
  bool on = false; double t0 = 0, settle_until = 0, cam = -1; int brk_n = 0, brk_win = 0, win = 0, pl_n = 0;
  double pl_last[2] = {0, 0}, pl_reset_t[2] = {-10, -10};
};
Hold H;
}
static AV a_park{"BRAKE PARKING POSITION", "bool", 0}, a_cam{"CAMERA STATE", "number", 0};
static bool cam_flying(double cs) {
#ifdef DH8_MSFS2020
  return cs >= 2 && cs <= 10;
#else
  return cs >= 2 && cs <= 8;
#endif
}
static void hold_end(const char *why) {
  if (!H.on) return;
  H.on = false;
  dh8::log("dh8d: spawn hold ended - %s (%.0f s; park brake set again %d time(s), power levers put back to DISC %d time(s))", why,
            g_now - H.t0, H.brk_n, H.pl_n);
}
static void hold_start() {
  H = Hold{};
  H.on = true; H.t0 = g_now; H.settle_until = g_now + 25; H.cam = a_cam.get(); H.win = 1;
  for (int i = 0; i < 2; i++) H.pl_last[i] = pl_shape(pl_get(i));
}
static void hold_update() {
  if (!H.on) return;
  const double cs = a_cam.get();
  if (cam_flying(cs) && H.cam >= 0 && !cam_flying(H.cam)) {   // back from a menu / Ready to fly: the simulator applies its state again
    H.settle_until = std::fmax(H.settle_until, g_now + 10); H.win++;
    dh8::log("dh8d: spawn hold - camera state %.0f -> %.0f, settle window until %.0f s", H.cam, cs, H.settle_until);
  }
  H.cam = cs;
  if (g_now - H.t0 < 0.5) { for (int i = 0; i < 2; i++) H.pl_last[i] = pl_shape(pl_get(i)); return; }   // our own set / idle at start
  if (!S.on_ground) { hold_end("airborne"); return; }
  if (S.gs > 30) { hold_end("faster than 30 kt"); return; }
  if (changed(EMER_BRAKE)) { hold_end("EMER / PARK brake lever moved in the cockpit"); return; }
  // park brake
  if (a_park.get() < 0.5) {
    if (g_now >= H.settle_until) { hold_end("park brake released after the settle time (crew / hardware key)"); return; }
    if (H.brk_win == H.win) { hold_end("park brake released twice in one settle window (crew)"); return; }
    H.brk_win = H.win; H.brk_n++;
    kev("PARKING_BRAKE_SET", 1);
    dh8::log("dh8d: spawn hold - park brake released by the simulator %.1f s after boot (camera state %.0f), set again", g_now, cs);
  }
  // power levers
  for (int i = 0; i < 2; i++) {
    const double raw = pl_get(i), pl = pl_shape(raw), was = H.pl_last[i];   // DISC detent; the logs show the raw lever
    H.pl_last[i] = pl;
    if (std::fabs(pl - PL_DISC) < 0.01 || std::fabs(pl - was) < 0.002) continue;   // at DISC / not moved
    const bool from_disc = std::fabs(was - PL_DISC) < 0.01;
    // off DISC already, past FLT IDLE in one step, or a small first step (mouse wheel 0.02, an axis starting to move): the crew
    if (!from_disc || pl > PL_FI + 0.01 || std::fabs(pl - PL_DISC) < 0.03) {
      hold_end(!from_disc || std::fabs(pl - PL_DISC) < 0.03 ? "power lever moved (crew)" : "power lever moved past FLT IDLE"); return;
    }
    if (g_now - H.pl_reset_t[i] < 2.0) {
      dh8::log("dh8d: spawn hold - PL%d back at %.3f within 2 s after DISC was set: a throttle axis (or the crew) holds it there", i + 1, raw);
      hold_end("power lever held off DISC by a throttle axis or the crew"); return;
    }
    pl_write(i, PL_DISC, "spawn hold");
    H.pl_reset_t[i] = g_now; H.pl_n++; H.pl_last[i] = PL_DISC;
    dh8::log("dh8d: spawn hold - PL%d stepped to %.3f in one frame (not a module write), put back to DISC", i + 1, raw);
  }
}
void spawn_done(const char *why) { hold_end(why); if (g_air_stage) g_air_stage = 9; }   // a saved state is loaded: nothing of the start sequence goes on
static void ready_start() {
  static bool done = false;
  if (done || g_now < 2.0) return;
  done = true;
  const int flt = (int)std::lround(lvg(lv_flt));
  lvs(lv_flt, 0);
  const bool air = !S.on_ground && S.ias > 60;
  const bool running = a_comb1.get() > 0.5 || a_comb2.get() > 0.5;
  const bool on_rwy = a_rwy.get() > 0.5;
  const int kind = air ? SP_AIR : !S.on_ground ? SP_NONE : !running ? SP_COLD : flt == 4 || on_rwy ? SP_RWY : SP_GND_RUN;
  lvs(lv_spawn, kind);
  dh8::log("dh8d: spawn kind %d (flt marker %d, on ground %d, GS %.1f kt, IAS %.0f kt, engines running %d, on runway %d)", kind, flt,
            S.on_ground ? 1 : 0, S.gs, S.ias, running ? 1 : 0, on_rwy ? 1 : 0);
  if (flt && S.on_ground) rad_defaults();   
  // ground spawn: hold the aircraft (park brake, power levers at idle, AP off) so it never rolls away on its
  // own; up to 30 kt, so an aircraft that crept before boot is stopped too (the pre-boot hold is in core/msfs.cpp prehold)
  if (S.on_ground && S.gs < 30) {
    kev("PARKING_BRAKE_SET", 1);
    kev("THROTTLE1_SET", 0); kev("THROTTLE2_SET", 0);
    kev("AUTOPILOT_OFF");
    dh8::log("dh8d: ground spawn - park brake set, power levers idle");
    hold_start();
  }
  if (kind == SP_COLD && (flt == 1 || flt == 2)) {
    put(GUST_LOCK, 1); put(LT_EMER, 0); put(ANTI_SKID, 0);
    RV.xpdr_on = false;
    dh8::log("dh8d: cold %s spawn - control lock ON, transponder STBY", flt == 1 ? "hangar" : "apron");
  }
  if (kind == SP_RWY) {   // lined up - lock released, transponder / TCAS on (line-up flow); flaps / trim / bugs: EFB
    put(GUST_LOCK, 0);
    RV.xpdr_on = true; RV.tcas_mode = 2;
  }
  // air spawn - AP with HDG SEL / ALT on the present heading / altitude and a pressurised cabin (air_seq)
  if (kind == SP_AIR) { put(GUST_LOCK, 0); g_air_stage = 1; g_air_t = g_now; }
  if (!air && !running) return;
  static const struct { Ctl c; double v; } R[] = {
    {BATT_MASTER, 1}, {MAIN_BATT, 1}, {AUX_BATT, 1}, {STBY_BATT, 1}, {DC_GEN1, 1}, {DC_GEN2, 1}, {AC_GEN1, 1}, {AC_GEN2, 1},
    {PFD1_FMT, 1}, {PFD2_FMT, 1}, {MFD1_FMT, 1}, {MFD2_FMT, 1}, {EFIS_BRT1, 18}, {EFIS_BRT2, 18}, {MFD_BRT1, 18}, {MFD_BRT2, 18}, {ED_BRT, 18},
    {CL1, 4}, {CL2, 4}, {AUTOFEATHER, 1}, {BLEED1, 1}, {BLEED2, 1}, {PITOT1, 1}, {PITOT2, 1}, {PITOT_STBY, 1},
    {LT_NAV, 1}, {LT_ACOL, 2}, {LT_LOGO, 1}, {LT_PANEL, 12}, {NWS_ARM, 1}, {SIGN_BELTS, 1}, {AUX_PUMP1, 0}, {AUX_PUMP2, 0}};
  for (const auto &r : R) put(r.c, r.v);
  dh8::log("dh8d: %s - flight-ready switch positions applied", air ? "air spawn" : "engines running at spawn");
}

// air spawn, after the flight-ready switches: once the essential buses are up - cabin at the AUTO schedule (air.cpp
// starts the cabin at the aircraft altitude: CABIN PRESS warning and a ~1 h descent at 300 fpm), heading bug + ALT SEL on the
// present values, then AP, HDG and ALT pressed on the FGCP half a second apart (afcs.cpp engages as from the panel)
static double isa_psi(double ft) { return 14.6959 * std::pow(std::fmin(std::fmax(1 - 6.8756e-6 * ft, 0.05), 1.2), 5.2559); }
static double psi_alt(double psi) { return (1 - std::pow(std::fmin(std::fmax(psi / 14.6959, 0.01), 2.0), 1 / 5.2559)) / 6.8756e-6; }
static void cabin_to_schedule() {
  const double pa = a_palt.get();
  double cab = std::fmax(pa * 0.32, psi_alt(isa_psi(pa) + 5.46));   // air.cpp AUTO law: 0.32 x altitude, max diff 5.46 psi
  cab = std::fmin(cab, pa);
  S.ai.cab_alt = cab; S.ai.cab_rate = 0;
}
static void air_seq() {
  if (g_air_stage <= 0 || g_air_stage >= 9) return;
  if (S.on_ground) { g_air_stage = 9; return; }
  const double el = g_now - g_air_t;
  switch (g_air_stage) {
    case 1: {
      if (!S.el.dc_any()) {
        if (el > 15) { dh8::log("dh8d: air spawn - no essential DC power after 15 s, AP not engaged"); g_air_stage = 9; }
        return;
      }
      cabin_to_schedule();
      double h = std::fmod(std::round(S.hdg_m), 360.0); if (h <= 0) h += 360;
      kev("HEADING_BUG_SET", h);
      kev("AP_ALT_VAR_SET_ENGLISH", std::round(S.alt / 100) * 100);
      g_air_stage = 2; g_air_t = g_now; return;
    }
    case 2: if (el < 0.5) return; press(FG_AP); g_air_stage = 3; g_air_t = g_now; return;
    case 3:
      if (el < 0.5) return;
      if (!S.ap.ap) { dh8::log("dh8d: air spawn - AP did not engage (attitude / failure / power)"); g_air_stage = 9; return; }
      if (!S.ap.hdg || S.ap.lnav) press(FG_HDG);
      g_air_stage = 4; g_air_t = g_now; return;
    case 4: if (el < 0.5) return; if (!S.ap.alt) press(FG_ALT); g_air_stage = 5; g_air_t = g_now; return;
    default:
      if (el < 1.0) return;
      cabin_to_schedule();   // again after the packs settled (the AUTO law holds it from here)
      dh8::log("dh8d: air spawn - AP %d HDG %d ALT %d (bug %.0f, ALT SEL %.0f ft), cabin %.0f ft", S.ap.ap ? 1 : 0, S.ap.hdg ? 1 : 0,
                S.ap.alt ? 1 : 0, S.ap.hdg_bug, S.ap.alt_sel, S.ai.cab_alt);
      g_air_stage = 9; return;
  }
}

namespace {
struct KnobHold {
  short r2c[IM_RECT_N > 0 ? IM_RECT_N : 1];   // click rect number -> control row (ENC / KNOB), -1 none
  int rect = 0, ctl = -1, n = 0, dir = 0;
  double seq = 0, t0 = 0, tref = 0, ping = 0, cam = -1, phase = 0;
  bool started = false;
};
KnobHold KH;
const double KH_DELAY = 0.4, KH_MAX = 10.0;
}
static int lv_kh_id = -1, lv_kh_dir = -1, lv_kh_n = -1, lv_kh_seq = -1, lv_kh_ping = -1;
static bool g_enc_even[CTL_COUNT];
void enc_even(Ctl c, bool even) { g_enc_even[c] = even; }
double du_dim(double pos) { return std::pow(0.12, 1 - (clamp(pos, 1, BRT_N) - 1) / (BRT_N - 1)); }
static double kh_rate(bool enc, double t) {   // repeats / s, t = s since the first repeat
  if (!enc) return 5;
  return t < 0.6 ? 6 : std::fmin(24.0, 6 + 12 * (t - 0.6));
}
// steps due this frame from a repeat phase (the first one right at the delay); a stalled frame gives at most 3
static int kh_steps(double &phase, bool &started, double rate) {
  if (!started) { started = true; phase = 1; } else phase += rate * g_dt;
  int n = 0;
  while (phase >= 1 && n < 3) { phase -= 1; n++; }
  if (phase >= 1) phase = 0.999;
  return n;
}
static void kh_init() {
  for (int k = 0; k < IM_RECT_N; k++) {
    KH.r2c[k] = -1;
    if (!kImRect[k]) continue;
    for (int i = 0; i < CTL_COUNT; i++)
      if ((kCtl[i].kind == CK_ENC || kCtl[i].kind == CK_KNOB) && std::strcmp(kCtl[i].id, kImRect[k]) == 0) { KH.r2c[k] = (short)i; break; }
  }
  lv_kh_id = lv("DH8D_IM_KHID"); lv_kh_dir = lv("DH8D_IM_KHDIR"); lv_kh_n = lv("DH8D_IM_KHN"); lv_kh_seq = lv("DH8D_IM_KHSEQ"); lv_kh_ping = lv("DH8D_IM_KHPING");
  lvs(lv_kh_id, 0);                 // (L:vars outlive a flight: no hold carried over)
  KH.seq = lvg(lv_kh_seq);
}
static void kh_end(const char *why) {
  dh8::log("dh8d: knob hold %s ended after %.1f s, %d repeat(s) - %s", kImRect[KH.rect], g_now - KH.t0, KH.n, why);
  if ((int)std::lround(lvg(lv_kh_id)) == KH.rect) lvs(lv_kh_id, 0);
  KH.rect = 0; KH.ctl = -1;
}
// before the controls are read: a potentiometer repeat is this frame's position, an encoder repeat this frame's clicks
static void kh_update() {
  const double seq = lvg(lv_kh_seq);
  const int id = (int)std::lround(lvg(lv_kh_id));
  if (seq != KH.seq) {                                   // a press on a hold knob since the last frame
    KH.seq = seq; KH.rect = 0; KH.ctl = -1;
    if (id > 0 && id < IM_RECT_N && KH.r2c[id] >= 0) {   // (0 = already released again: a click, nothing to repeat)
      KH.rect = id; KH.ctl = KH.r2c[id]; KH.dir = lvg(lv_kh_dir) < 0 ? -1 : 1; KH.n = 0;
      KH.t0 = KH.tref = g_now; KH.ping = lvg(lv_kh_ping); KH.cam = a_cam.get(); KH.phase = 0; KH.started = false;
    }
  }
  if (KH.rect <= 0) return;
  if (id != KH.rect) { KH.rect = 0; KH.ctl = -1; return; }        // released
  const double ping = lvg(lv_kh_ping);
  if (ping != KH.ping) { KH.ping = ping; KH.tref = g_now; }
  if (g_now - KH.tref > KH_MAX) { kh_end("no release seen (timeout)"); return; }
  if (a_cam.get() != KH.cam) { kh_end("camera state changed"); return; }
  const double t = g_now - KH.t0 - KH_DELAY;
  if (t < 0) return;
  const CtlDef &d = kCtl[KH.ctl];
  CtlIo &io = IO[KH.ctl];
  const int n = kh_steps(KH.phase, KH.started, kh_rate(d.kind == CK_ENC && !g_enc_even[KH.ctl], t));
  if (!n) return;
  if (d.kind == CK_ENC) { if (io.aux >= 0) dh8::lvar_set(io.aux, dh8::lvar_get(io.aux) + KH.dir * n); }
  else if (io.lv >= 0) {
    double v = dh8::lvar_get(io.lv); if (v != v) v = 0;
    dh8::lvar_set(io.lv, clamp(std::round(v) + KH.dir * n, 0, d.n > 0 ? d.n - 1 : 0));
  }
  KH.n += n; lvs(lv_kh_n, KH.n);
}

static void init() {
  for (int i = 0; i < CTL_COUNT; i++) {
    const CtlDef &d = kCtl[i];
    CtlIo &io = IO[i];
    io.lv = dh8::lvar_id(d.lvar);
    if (d.lamp) io.lamp = dh8::lvar_id(d.lamp);
    if (d.aux) io.aux = dh8::lvar_id(d.aux);
    if (d.aux2) io.aux2 = dh8::lvar_id(d.aux2);
    if (d.kind == CK_ENC) { char n[80]; std::snprintf(n, sizeof n, "DH8D_ENCANIM_%s", d.id); io.anim = dh8::lvar_id(n); }
    // cold & dark: every control at its spec default (positions survive in MSFS L:vars only for this flight)
    io.v = io.prev = io.mv = d.def;
    if (io.lv >= 0) dh8::lvar_set(io.lv, d.def);
    if (io.aux >= 0 && d.kind != CK_HANDLE) dh8::lvar_set(io.aux, 0);
    if (d.kind == CK_HANDLE && io.aux >= 0) dh8::lvar_set(io.aux, 1);
  }
  lv_ready = lv("DH8D_SYS_READY"); lv_state = lv("DH8D_SYS_FRAMES");
  lv_flt = lv("DH8D_FLT_STATE"); lv_spawn = lv("DH8D_SPAWN");
  lvs(lv_spawn, 0);
  lv_pn = lv("DH8D_IM_PN"); lv_pk = lv("DH8D_IM_PK"); lv_pe = lv("DH8D_IM_PE"); lv_px = lv("DH8D_IM_PX"); lv_py = lv("DH8D_IM_PY"); lv_own = lv("DH8D_IM_OWN");
  kh_init();
  dh8::log("dh8d: %d controls bound", (int)CTL_COUNT);
}

static void update() {
  g_dt = dh8::frame_dt();
  g_now = dh8::run_time();
  kh_update();
  for (int i = 0; i < CTL_COUNT; i++) {
    CtlIo &io = IO[i];
    io.prev = io.v;
    if (io.lv >= 0) io.v = dh8::lvar_get(io.lv);
    if (io.v != io.v) io.v = 0;
    { const double m0 = io.mv; io.mv = io.v; io.mchg = io.mv != m0; io.medge = m0 < 0.5 && io.mv >= 0.5; }
    if (io.dead) { io.v = io.prev; io.was_dead = true; }                  // panel without power: last value held
    io.chg = io.v != io.prev; if (std::fabs(io.v - io.prev) > 0.4) dh8::g::cache_touch();
    io.edge = io.prev < 0.5 && io.v >= 0.5;
    if (io.was_dead && !io.dead) { io.chg = io.edge = false; io.was_dead = false; }   // supply back: the position counts, not a press
  }
  S.on_ground = a_gnd.get() > 0.5;
  S.ias = a_ias.get(); S.alt = a_alt.get(); S.ra = radio_height(); S.vs = a_vs.get(); S.gs = a_gs.get();
  S.hdg_m = a_hdg.get(); S.trk_m = a_trk.get(); S.pitch = -a_pitch.get(); S.bank = -a_bank.get();
  S.oat = a_oat.get(); S.tat = a_tat.get(); S.mach = a_mach.get();
  // state load by position: more than 5 NM inside one frame (no aircraft or slew moves that fast)
  { static bool have = false; static double plat = 0, plon = 0;
    const double la = a_plat.get(), lo = a_plon.get();
    if (have) {
      double dl = lo - plon; dl -= 360 * std::floor((dl + 180) / 360);
      const double dn = (la - plat) * 60, de = dl * 60 * std::cos(la * 0.017453293);
      if (dn * dn + de * de > 25) state_load_mark("position jump");
    }
    have = true; plat = la; plon = lo; }
  // click probe: one line per frame with mouse events on a half-click rect (events = digits in order: 1 click (legacy),
  // 2 lock, 3 unlock (modern); RelativeX / Y of the last one; owner = the rect holding the modern-drag scratch)
  { static double pn_prev = -1; static int lines = 0;
    const double pn = lvg(lv_pn);
    if (pn != pn_prev) {
      if (pn_prev >= 0 && lines < 600) {
        const int k = (int)lvg(lv_pk), o = (int)lvg(lv_own);
        dh8::log("dh8d: click probe %s events %.0f RelativeX %.4f RelativeY %.4f owner %s", k > 0 && k < IM_RECT_N ? kImRect[k] : "?",
                  lvg(lv_pe), lvg(lv_px), lvg(lv_py), o > 0 && o < IM_RECT_N ? kImRect[o] : "none");
        if (++lines == 600) dh8::log("dh8d: click probe - 600 lines, further events not logged");
      }
      pn_prev = pn;
      lvs(lv_pe, 0);
    }
  }
  ready_start();
  hold_update();
  air_seq();
}

// lamp outputs after every system (and the annunciator test / dim by cwp.cpp, which rewrites lampv first)
static void output() {
  static double frames = 0;
  for (int i = 0; i < CTL_COUNT; i++) {
    CtlIo &io = IO[i];
    if (io.lamp < 0 || io.lampv < 0) continue;
    dh8::lvar_set(io.lamp, io.lampv);
  }
  lvs(lv_ready, 1);
  lvs(lv_state, ++frames);
}

}  // namespace dh8d

DH8D_SYSTEM(input, ::dh8d::O_INPUT, ::dh8d::init, ::dh8d::update)
DH8D_SYSTEM(output, ::dh8d::O_OUTPUT, nullptr, ::dh8d::output)
