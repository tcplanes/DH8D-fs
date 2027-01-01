#include <cstdio>
#include "dh8d.h"
#include "cb.h"
#include "sys.h"
#include "../core/core_int.h"
#include "afcs.h"
#include "pwr.h"
#include "keep.h"

namespace dh8d {
// remembered between frames and stored with a state (end of the file)
static double ped_held = 0; static double ped_push_t = 0; static bool ped_was = false; static bool ped_freed = false;

static bool g_watch = false, g_rud_watch = false;
static double g_raw[3] = {0, 0, 0}, g_kbd[3] = {0, 0, 0};
static double g_rud_sent = NAN, g_rud_tx = -10, g_rud_frozen = NAN, g_rud_out = 0;
static double g_act[2] = {NAN, NAN}, g_sent[2] = {NAN, NAN}, g_flt[2] = {0, 0};
static const double kSign[3] = {-1, -1, -1};   // MSFS axis events: + = push / left / left

static double clamp1(double v) { return v > 1 ? 1 : (v < -1 ? -1 : v); }
static double pilot(int a) { return clamp1(kSign[a] * g_raw[a] + g_kbd[a]); }

static AV a_elev{"ELEVATOR POSITION", "position", 0}, a_ail{"AILERON POSITION", "position", 0};
static AV a_yoke_y{"YOKE Y POSITION", "position", 0}, a_yoke_x{"YOKE X POSITION", "position", 0};
static int lv_in[2] = {-1, -1};

// Control disconnects. PITCH DISC pulled: the two columns and their elevators are separated, the
// flying pilot moves one elevator only = half the pitch authority (lighter forces, degraded control). ROLL DISC pulled:
// the left wheel keeps the roll spoilers, the right wheel the ailerons = about half the roll authority. A jammed
// circuit (L:DH8D_FAIL_PITCH_JAM / DH8D_FAIL_ROLL_JAM = 1) freezes the surface where it is until its handle is pulled; after
// that the free half flies around the frozen half. CONTROL LOCK (power quadrant) holds the column and the wheel at
// neutral (the model behaviours also stop the power levers at the taxi range). The autopilot must be out with a handle pulled (afcs.cpp).
// Handle state: L:DH8D_PITCH_DISC / L:DH8D_ROLL_DISC = 1 means pulled out AND turned a quarter turn (latched out); the pull
// and turn gesture itself belongs to the model behaviours.
// Split elevators that differ by more than 4 deg above 185 KIAS, 6 deg below, for 1 s (estimate) raise ELEVATOR ASYMMETRY
// (L:DH8D_FCS_ELEV_ASYM -> warn.cpp). With the wheels split, the left wheel moves the roll spoilers alone: past about 50 deg
// of wheel the spoiler quadrant runs ahead of the ailerons and both SPLR PUSH OFF legends come on (L:DH8D_FCS_SPLR_ADV ->
// fctl.cpp), as with an uncommanded spoiler.
// Rudder jam (L:DH8D_FAIL_RUD_JAM): the pedals stay where they are, nose-wheel steering through them included; = 1 for good, = 2 they break
// free once pushed 80 % of their travel away from the jam for 1 s (estimate).
// Published: L:DH8D_FCS_PITCH_DISC / _ROLL_DISC (0 / 1), L:DH8D_FCS_JAM (bit 0 pitch, bit 1 roll, bit 2 rudder: controls still jammed).
static int lv_jam[2] = {-2, -2}, lv_disc[2] = {-1, -1}, lv_jamst = -1;
static double g_frozen[2] = {NAN, NAN};
static int lv_easym = -1, lv_sadv = -1;
static double g_asym_t = 0;
static bool g_easym = false, g_sadv = false;
bool fcs_disconnected() { return on(PITCH_DISC) || on(ROLL_DISC); }
// pilot demand -> surface demand through the disconnect / jam logic
static double split(int a, double want, double cur) {
  // CONTROL LOCK: wheels + ailerons held at neutral, column free
  if (a == 1 && on(GUST_LOCK)) return 0;
  const bool disc = on(a ? ROLL_DISC : PITCH_DISC), jam = lvg(lv_jam[a]) > 0.5;
  if (!jam) g_frozen[a] = NAN; else if (!(g_frozen[a] == g_frozen[a])) g_frozen[a] = cur;
  if (jam && !disc) return g_frozen[a];
  if (disc) return 0.5 * want + (jam ? 0.5 * g_frozen[a] : 0.0);
  return want;
}

// ---- rudder pass-through, trim shut-off, trim indicators
static int lv_rud_act = -1, lv_rud_in = -1, lv_rud_scale = -1, lv_rud_rsoff = -1, lv_rud_sync = -1, lv_nwsy = -1, lv_frud[2] = {-1, -1};
static int lv_trsync = -1, lv_ailind = -1, lv_rudind = -1;
static int lv_rjam = -1;
static bool g_ped_jam = false;
static AV a_flh{"FLAPS HANDLE INDEX", "number", 0}, a_rped{"RUDDER PEDAL POSITION", "position", 0};
static AV a_trdis{"ELEVATOR TRIM DISABLED", "bool", 0}, a_ailtr{"AILERON TRIM PCT", "percent over 100", 0};
static AV a_rudtr{"RUDDER TRIM PCT", "percent over 100", 0};
// FCECU rudder pressure schedule, pitch trim gates / alert / failures, aileron + rudder trim runaways
static AV a_etr{"ELEVATOR TRIM PCT", "percent over 100", 0};
// quadrant pointer: the painted TO band (-0.111 .. +0.222) is the takeoff range 0.25 .. 5.75 deg NU: forward end = 1 deg NU (CG 36 %), aft end = 5 deg NU
// (CG 13.8 %); full ND / full NU stay at the ends of the scale.
static double etrim_ind(double pct) {
  static const double X[4] = {-1, 1.0 / 12, 5.0 / 12, 1}, Y[4] = {-1, -1.0 / 9, 2.0 / 9, 1};
  if (!(pct > X[0])) return Y[0];
  for (int i = 1; i < 4; i++) if (pct <= X[i]) return Y[i - 1] + (pct - X[i - 1]) / (X[i] - X[i - 1]) * (Y[i] - Y[i - 1]);
  return Y[3];
}
static int lv_spdlim_off = -1, lv_rudctl_f = -1, lv_rudctl_c = -1, lv_ptinh[2] = {-1, -1}, lv_ptf = -1, lv_ptsw = -1, lv_etind = -1;
static int lv_etind_f = -1, lv_ainh = -1, lv_rinh = -1, lv_arun = -1, lv_rrun = -1, lv_rudk = -1;
static double g_rud_k = 1;

// rudder authority factor of the FCECU pressure schedule (estimate: full to 160 KIAS, 50 % at 250 KIAS and above)
static double rud_sched() {
  const bool fault = lvg(lv_rudctl_f) > 0.5 || lvg(lv_rudctl_c) > 0.5;   // RUD CTRL: pressure not controlled = full
  if (fault || lvg(lv_spdlim_off) > 0.5) return 1.0;
  return 1.0 - 0.5 * clamp((S.ias - 160) / 90, 0, 1);
}

// share of the MSFS rudder / aileron travel at speed (see the header)
static int lv_authoff = -1, lv_rollk = -1, lv_rudfull = -1;
static double rud_auth() { return lvg(lv_authoff) > 0.5 ? 1.0 : 1.0 - 0.55 * clamp((S.ias - 50) / 40, 0, 1); }   // full pedal holds the heading with one engine down to ~98 KCAS (= VMCA) and gives ~13 deg of sideslip (30 kt of crosswind at VREF)
// column travel at speed. The pitch feel unit loads the column with dynamic pressure, so the pilot's pull moves the
// elevator less the faster the aircraft flies; a stick without force feedback needs the same as a travel limit: full elevator up to
// 165 KIAS, then falling with the square of the speed. A full pull reaches the stall up to about VA (204 KIAS) and stays near the
// 2.5 g limit above it. Without it 3/4 stick at 207 KIAS gave 25 deg/s, 18 deg of AoA and 3.4 g in 1.5 s. The AP servo is not scaled.
static double pitch_auth(double ias) {
  if (lvg(lv_authoff) > 0.5 || ias < 165) return 1.0;
  return std::fmax(0.3, 165.0 * 165.0 / (ias * ias));
}
static double roll_auth(double t) {
  static double in = 1, out = 1;                       // the two spoiler pairs, eased over ~1 s (lock-out, pressure loss)
  in = approach(in, SX.splr_press_lo[0] ? 0 : 1, 1.0, t);
  out = approach(out, SX.splr_press_lo[1] || SX.splr_outbd_lock ? 0 : 1, 1.0, t);
  if (lvg(lv_authoff) > 0.5) return 1.0;
  const double fast = 1.0 - 0.28 * clamp((S.ias - 170) / 75, 0, 1);
  const double k = (0.48 + 0.16 * in + 0.16 * out) * fast;
  return 1.0 + (k - 1.0) * clamp((S.ias - 40) / 40, 0, 1);
}

static void rudder() {
  // pedal travel restrictor, linked to the flap selector: 12 deg of fore rudder at flap 0, 18 with
  // flap 5 or more
  // #1 and #2 hydraulics both lost -> RUD CTRL. also on the ground
  SX.rud_ctrl = S.el.dc_any() && S.hy.p[0] < 1000 && S.hy.p[1] < 1000;
  g_rud_k = rud_sched();
  lvs(lv_rudfull, g_rud_watch ? std::round(rud_auth() * 1000) / 1000 : 1);
  lvs(lv_rudk, std::round(g_rud_k * 1000) / 1000);
  double rs = (lvg(lv_rud_rsoff) > 0.5 || a_flh.get() >= 0.5) ? 1.0 : 12.0 / 18.0;
  // yaw axis as steering axis (tablet option): MSFS turns the nose wheel with the rudder it is given, so the restrictor stays out of the way at
  // walking pace (10 ft/s) and is back at 40 ft/s, together with the speed fade of the steering
  if (lvg(lv_nwsy) > 0.5 && S.on_ground && S.hy.nws) rs += (1 - rs) * (1 - clamp((S.gs * 1.68781 - 10) / 30, 0, 1));
  double in = pilot(2);                                                          // + = right, like RUDDER PEDAL POSITION
  {
    double &held = ped_held; double &push_t = ped_push_t; bool &was = ped_was; bool &freed = ped_freed;
    const int jf = (int)std::lround(lvg(lv_rjam));
    if (jf <= 0) was = freed = g_ped_jam = false;
    else {
      if (!was) { was = true; held = in; push_t = 0; }
      push_t = jf == 2 && std::fabs(in - held) > 0.8 ? push_t + dt() : 0;
      if (push_t > 1) freed = true;
      g_ped_jam = !freed;
    }
    if (g_ped_jam) in = held;
  }
  lvs(lv_rud_scale, g_rud_watch ? rs : 1);
  lvs(lv_rud_in, std::round(clamp1(g_rud_watch ? in * rs : a_rped.get()) * 1000) / 1000);
  if (!g_rud_watch) return;
  const int act = (int)std::lround(lvg(lv_rud_act));
  double out;
  if (lvg(lv_rud_sync) > 0.5) { out = in; g_rud_frozen = NAN; }
  else {
    // a jammed PCU that is still pressurised holds the fore rudder until it is pushed off
    const bool jam = (lvg(lv_frud[0]) > 0.5 && (act & 1)) || (lvg(lv_frud[1]) > 0.5 && (act & 2));
    if (jam) { if (!(g_rud_frozen == g_rud_frozen)) g_rud_frozen = g_rud_out; out = g_rud_frozen; }
    else { g_rud_frozen = NAN; out = act ? in * rs * g_rud_k * rud_auth() : 0; }   // #1 + #2 lost = no rudder
  }
  g_rud_out = out;
  const double v = kSign[2] * std::round(clamp1(out) * 16383) + 0.0;
  if (v != g_rud_sent) { g_rud_sent = v; g_rud_tx = now(); kev("AXIS_RUDDER_SET", v); }
}

// handling readings for the flight test, one log line per manoeuvre
static AV a_hbeta{"INCIDENCE BETA", "degrees", 0}, a_hbl{"BRAKE LEFT POSITION", "percent over 100", 0}, a_hbr{"BRAKE RIGHT POSITION", "percent over 100", 0}, a_hg{"G FORCE", "gforce", 0};
static void hnd_log(double t) {
  static double b0 = NAN, p0 = NAN, p = 0, q = 0;
  if (t <= 0 || t > 0.5) { b0 = p0 = NAN; return; }
  if (b0 == b0) { double db = S.bank - b0; if (db > 180) db -= 360; if (db < -180) db += 360; p = lag(p, db / t, 0.1, t); q = lag(q, (S.pitch - p0) / t, 0.1, t); }
  b0 = S.bank; p0 = S.pitch;
  const bool air = !S.on_ground, hand = g_watch && !SRV.on;
  // full wheel: roll rate reached (logged when the wheel comes back)
  static double r_t = 0, r_max = 0, r_ias = 0; static int r_s = 0;
  const double w = pilot(1);
  if (air && hand && std::fabs(w) > 0.9) { r_s = w > 0 ? 1 : -1; r_t += t; if (std::fabs(p) > r_max) { r_max = std::fabs(p); r_ias = S.ias; } }
  else if (r_t > 0) { if (r_t > 0.8 && air) dh8::log("dh8d: HND roll %s full wheel %.1f s: %.1f deg/s max at %.0f KIAS (authority %.2f)", r_s > 0 ? "R" : "L", r_t, r_max, r_ias, lvg(lv_rollk)); r_t = r_max = 0; }
  // full pedal in the air: sideslip reached
  static double s_t = 0, s_b = 0, s_ias = 0;
  const double pd = std::fabs(pilot(2));
  if (air && g_rud_watch && pd > 0.9) { s_t += t; const double b = std::fabs(a_hbeta.get()); if (b > s_b) { s_b = b; s_ias = S.ias; } }
  else if (s_t > 0) { if (s_t > 2 && air) dh8::log("dh8d: HND slip full pedal %.1f s: %.1f deg max at %.0f KIAS", s_t, s_b, s_ias); s_t = s_b = 0; }
  // rotation: from the column pull (or the nose rising) to the lift-off
  static double ro_t = 0, ro_ias = 0, ro_q = 0, ro_p0 = 0;
  if (!air && S.ias > 90 && (ro_t > 0 || pilot(0) > 0.15 || q > 1)) { if (ro_t == 0) { ro_ias = S.ias; ro_p0 = S.pitch; } ro_t += t; ro_q = std::fmax(ro_q, q); if (pilot(0) < 0.05 && S.pitch < ro_p0 + 0.5) ro_t = ro_q = 0; }
  else if (ro_t > 0) { if (air) dh8::log("dh8d: HND rotation from %.0f KIAS: lift-off after %.1f s at %.0f KIAS, pitch %.1f, max %.1f deg/s", ro_ias, ro_t, S.ias, S.pitch, ro_q); ro_t = ro_q = 0; }
  // rollout or rejected take-off: 100 -> 40 kt ground speed
  static double l_t = 0, l_x = 0, l_b = 0, l_v = 0;
  if (S.on_ground && l_v > 100 && S.gs <= 100) { l_t = 1e-6; l_x = l_b = 0; }
  if (l_t > 0) {
    l_t += t; l_x += S.gs * 0.51444 * t; l_b += 0.5 * (a_hbl.get() + a_hbr.get()) * t;
    if (!S.on_ground || S.gs > 102 || l_t > 120) l_t = 0;
    else if (S.gs <= 40) { dh8::log("dh8d: HND rollout 100 to 40 kt: %.1f s, %.0f m, mean %.2f g, brakes %.0f %%", l_t, l_x, 60 * 0.51444 / l_t / 9.80665, 100 * l_b / l_t); l_t = 0; }
  }
  l_v = S.gs;
  // landing: at 50 ft, at 20 ft, at the touchdown, the hardest load in the 1.5 s after it, bounces
  static double f50[4] = {0}, tq20 = -1, td = -1, vs0 = 0, gm = 0, tv[6] = {0}, air_t = 0; static int st = 0, bn = 0; static bool wa = false;
  const double tq = 0.5 * (S.en.trq[0] + S.en.trq[1]);
  if (air) {
    air_t += t; vs0 = S.vs;
    if (S.ra > 60) { st = 0; tq20 = -1; }
    if (st == 0 && S.ra <= 50 && S.vs < -100 && air_t > 20) { st = 1; f50[0] = now(); f50[1] = S.ias; f50[2] = S.pitch; f50[3] = tq; bn = 0; }
    if (st == 1 && tq20 < 0 && S.ra <= 20) tq20 = tq;
  } else {
    if (wa && st == 1) { st = 2; td = 0; gm = 0; tv[0] = vs0; tv[1] = S.pitch; tv[2] = S.ias; tv[3] = S.bank; tv[4] = tq; tv[5] = a_hbeta.get(); }
    else if (wa && st == 2) bn++;
    if (S.ias < 60) st = 0;
    air_t = 0;
  }
  if (st == 2) {
    td += t; gm = std::fmax(gm, a_hg.get());
    if (td > 1.5) { st = 3; dh8::log("dh8d: HND landing: touchdown %.0f fpm, pitch %.1f, bank %.1f, slip %.1f deg, %.0f KIAS, TRQ %.0f %%, load %.2f g, %d bounce; %.1f s from 50 ft (%.0f KIAS, pitch %.1f, TRQ %.0f %%, %.0f %% at 20 ft)",
                                      tv[0], tv[1], tv[3], tv[5], tv[2], tv[4], gm, bn, now() - td - f50[0], f50[1], f50[2], f50[3], tq20); }
  }
  wa = air;
}

// flight-test recorder ("dh8d: BST"): short 10 Hz bursts of what identifies the flight model, started by the manoeuvre itself
// and limited per kind and to 600 kB a flight. A burst opens with the last 2 s before its trigger. Three or four samples to a log line, "/" between
// them; columns in the header line written with the first burst. L:DH8D_FM_LOG_OFF = 1: none.
static const int BN = 23, BRING = 20;
static AV b_a[] = {{"INCIDENCE ALPHA", "degrees", 0}, {"ROTATION VELOCITY BODY Z", "degrees per second", 0}, {"ROTATION VELOCITY BODY X", "degrees per second", 0},
    {"ROTATION VELOCITY BODY Y", "degrees per second", 0}, {"G FORCE", "gforce", 0}, {"RUDDER POSITION", "position", 0}, {"SPOILERS LEFT POSITION", "percent over 100", 0},
    {"TRAILING EDGE FLAPS LEFT ANGLE", "degrees", 0}, {"GEAR TOTAL PCT EXTENDED", "percent over 100", 0}, {"TOTAL WEIGHT", "pounds", 0}, {"CG PERCENT", "percent", 0},
    {"AIRSPEED TRUE", "knots", 0}, {"PRESSURE ALTITUDE", "feet", 0}, {"FUEL TOTAL QUANTITY WEIGHT", "pounds", 0}, {"GEAR HANDLE POSITION", "bool", 0},
    {"AMBIENT WIND VELOCITY", "knots", 0}, {"AMBIENT WIND DIRECTION", "degrees", 0}, {"PLANE HEADING DEGREES TRUE", "degrees", 0}};
enum { BA_AOA, BA_P, BA_Q, BA_R, BA_G, BA_RUD, BA_SPL, BA_FLAP, BA_GEAR, BA_WT, BA_CG, BA_TAS, BA_PALT, BA_FUEL, BA_GH, BA_WV, BA_WD, BA_HDG };
enum { BK_ROT, BK_LAND, BK_ENG, BK_TURN, BK_LOAD, BK_AP, BK_CFG, BK_PWR, BK_ROLL, BK_PED, BK_N };
static const char *const bk_name[BK_N] = {"rotation", "landing", "engine", "turn", "load", "autopilot", "flap-gear", "power", "roll", "pedal"};
static const int bk_max[BK_N] = {3, 5, 4, 5, 5, 8, 10, 8, 6, 5};
static AV a_btr{"ELEVATOR TRIM PCT", "percent over 100", 0};
static int lv_logoff = -1;
static void fm_burst(double t) {
  static double ring[BRING][BN], left = 0, acc = 0; static int rn = 0, cnt[BK_N] = {0}, nb = 0; static long bytes = 0; static bool full = false, head = false;
  static char line[500]; static int len = 0, ns = 0;
  if (lv_logoff < 0) lv_logoff = lv("DH8D_FM_LOG_OFF");
  if (t <= 0 || t > 0.5 || full || lvg(lv_logoff) > 0.5) return;
  const bool air = !S.on_ground, hand = g_watch && !SRV.on;
  auto flush = [&]() { if (ns) { dh8::log("dh8d: BST %d %s", nb, line); bytes += len + 28; } len = ns = 0; line[0] = 0; };
  auto put = [&](const double *v) {   // time, IAS, RA, VS, pitch, bank, AoA, slip, p q r, nz, elevator, aileron, rudder, trim, torque 1 2, lever 1, flap, gear, spoiler, on ground
    len += std::snprintf(line + len, sizeof line - len, "%s%.2f %.1f %.1f %.0f %.2f %.1f %.2f %.1f %.1f %.2f %.1f %.2f %.3f %.3f %.3f %.3f %.0f %.0f %.2f %.0f %.1f %.1f %d", ns ? "/" : "", v[0], v[1], v[2], v[3], v[4],
                         v[5], v[6], v[7], v[8], v[9], v[10], v[11], v[12], v[13], v[14], v[15], v[16], v[17], v[18], v[19], v[20], v[21], (int)v[22]);
    if (len > 498) len = 498;
    if (++ns >= 4 || len > 345) flush();   // the log writer takes 512 characters a line
  };
  auto fire = [&](int k, double s) {
    if (cnt[k] >= bk_max[k]) return;
    cnt[k]++;
    if (!head) { head = true; dh8::log("dh8d: BST columns: t ias ra vs pitch bank aoa beta p q r nz elev ail rud trim trq1 trq2 pl1 flap gear spoiler ground"); }
    if (left <= 0) { nb++; }
    else flush();
    dh8::log("dh8d: BST %d start %s: wt %.0f lb cg %.1f %% tas %.0f palt %.0f oat %.1f flap %.0f gear %.0f wind %.0f/%.0f hdg %.0f ap %d", nb, bk_name[k], b_a[BA_WT].get(), b_a[BA_CG].get(), b_a[BA_TAS].get(),
              b_a[BA_PALT].get(), S.oat, b_a[BA_FLAP].get(), b_a[BA_GEAR].get() * 100, b_a[BA_WD].get(), b_a[BA_WV].get(), b_a[BA_HDG].get(), SRV.on ? 1 : 0);
    if (left <= 0) for (int i = 0; i < BRING; i++) { const double *v = ring[(rn + i) % BRING]; if (v[1] > 0) put(v); }
    left = std::fmax(left, s);
  };
  // ---- triggers
  static bool was_air = false, was_ap = false; static double lo_t = 1e9, td_t = 1e9, asy_t = 0, trn_t = 0, wh_t = 0, pd_t = 0, fl0 = -1, gh0 = -1, tq0 = NAN, hv = 0; static bool in_td = false;
  const double flap = b_a[BA_FLAP].get(), nz = b_a[BA_G].get(), tq = 0.5 * (S.en.trq[0] + S.en.trq[1]);
  static bool rot = false;
  if (!air && S.ias > 90 && pilot(0) > 0.15 && b_a[BA_Q].get() == b_a[BA_Q].get() && !rot && td_t > 20) { rot = true; fire(BK_ROT, 12); }
  if (S.ias < 60) rot = false;
  lo_t = air ? (was_air ? lo_t + t : 0) : 1e9;
  if (air && lo_t > 20 && S.ra < 80 && S.vs < -100 && !in_td && b_a[BA_GEAR].get() > 0.5) { in_td = true; fire(BK_LAND, 40); }
  if (in_td && S.ra > 200) in_td = false;
  if (!air) { if (was_air && in_td && left > 0) { left = 10; } td_t = was_air ? 0 : td_t + t; if (S.ias < 60) in_td = false; }
  asy_t = air && std::fabs(S.en.trq[0] - S.en.trq[1]) > 25 ? asy_t + t : 0;
  { static bool done = false; if (asy_t > 0.4 && !done) { done = true; fire(BK_ENG, 20); } if (asy_t == 0) done = false; }
  trn_t = air && hand && std::fabs(S.bank) > 28 ? trn_t + t : 0;
  { static bool done = false; if (trn_t > 1 && !done) { done = true; fire(BK_TURN, 12); } if (std::fabs(S.bank) < 15) done = false; }
  { static bool done = false; hv = air && (nz > 1.45 || (nz < 0.6 && nz > -5 && nz != 0)) && lo_t > 5 ? hv + t : 0; if (hv > 0.15 && !done && !in_td) { done = true; fire(BK_LOAD, 8); } if (hv == 0 && std::fabs(nz - 1) < 0.15) done = false; }
  if (SRV.on && !was_ap && air) fire(BK_AP, 10);
  was_ap = SRV.on;
  { const double fh = a_flh.get(), gh = b_a[BA_GH].get(); if (air && lo_t > 3 && fl0 >= 0 && (std::fabs(fh - fl0) > 0.5 || std::fabs(gh - gh0) > 0.5)) fire(BK_CFG, 14); fl0 = fh; gh0 = gh; }
  if (!(tq0 == tq0)) tq0 = tq;
  tq0 += (tq - tq0) * std::fmin(1.0, t / 2.0);
  { static bool done = false; if (air && lo_t > 5 && std::fabs(tq - tq0) > 15 && !done) { done = true; if (!in_td) fire(BK_PWR, 10); } if (std::fabs(tq - tq0) < 3) done = false; }
  wh_t = air && hand && std::fabs(pilot(1)) > 0.5 ? wh_t + t : 0;
  { static bool done = false; if (wh_t > 0.4 && !done) { done = true; fire(BK_ROLL, 5); } if (wh_t == 0) done = false; }
  pd_t = air && g_rud_watch && std::fabs(pilot(2)) > 0.4 ? pd_t + t : 0;
  { static bool done = false; if (pd_t > 0.4 && !done) { done = true; fire(BK_PED, 10); } if (pd_t == 0) done = false; }
  was_air = air;
  // ---- every 10 s in flight: trim, cruise and fuel readings (steady points for the trim curve, the cruise power and the fuel flow)
  { static double fx = 0; fx = air ? fx + t : 0;
    if (fx >= 10) { fx = 0;
      dh8::log("dh8d: FMX ias %.1f tas %.1f palt %.0f oat %.1f pit %.2f aoa %.2f bank %.1f elev %.3f trim %.3f ail %.3f rud %.3f beta %.1f nz %.2f flap %.0f gear %.0f cg %.1f wt %.0f fuel %.0f NH %.1f/%.1f TRQ %.1f/%.1f FF %.0f/%.0f kg/h ap %d",
                S.ias, b_a[BA_TAS].get(), b_a[BA_PALT].get(), S.oat, S.pitch, b_a[BA_AOA].get(), S.bank, a_elev.get(), a_btr.get(), a_ail.get(), b_a[BA_RUD].get(), a_hbeta.get(), nz, flap, b_a[BA_GEAR].get() * 100,
                b_a[BA_CG].get(), b_a[BA_WT].get(), b_a[BA_FUEL].get(), S.en.nh[0], S.en.nh[1], S.en.trq[0], S.en.trq[1], S.en.ff[0], S.en.ff[1], SRV.on ? 1 : 0); } }
  // ---- samples
  acc += t;
  if (acc < 0.0999) return;
  acc = acc > 0.2 ? 0 : acc - 0.1;
  const double v[BN] = {now(), S.ias, S.ra, S.vs, S.pitch, S.bank, b_a[BA_AOA].get(), a_hbeta.get(), b_a[BA_P].get(), b_a[BA_Q].get(), b_a[BA_R].get(), nz, a_elev.get(), a_ail.get(), b_a[BA_RUD].get(), a_btr.get(),
                        S.en.trq[0], S.en.trq[1], PW.pl[0], flap, b_a[BA_GEAR].get(), b_a[BA_SPL].get(), S.on_ground ? 1.0 : 0.0};
  if (left > 0) { put(v); left -= 0.1; if (left <= 0) flush(); if (bytes > 600000) { full = true; dh8::log("dh8d: BST log budget used, no more bursts"); } }
  for (int i = 0; i < BN; i++) ring[rn][i] = v[i];
  rn = (rn + 1) % BRING;
}

static void trims() {
  // ELEVATOR TRIM SHUT OFF: MSFS elevator trim
  // disabled, so keyboard / hardware / autopilot trim events do nothing. The state is read back: SET first, then TOGGLE
  // if the SET did not take, at most 4 tries per change. L:DH8D_TRIM_SYNC_OFF = 1: no writes.
  static double tx = -10; static int tries = 0, last_want = -1;
  const double t = dt();
  const bool shut = on(ELEV_TRIM_OFF1), fcecu = S.el.dc_any() && !SX.fcs_ecu_off, ptfail = lvg(lv_ptf) > 0.5;
  // PITCH TRIM caution hook = trim inoperative (no actuator control): MSFS trim disabled as with SHUT OFF
  const int want = shut || ptfail ? 1 : 0;
  // yoke switch gates: pilot > copilot > autopilot
  const int sw[2] = {(int)std::lround(ctl(YOKE_TRIM1)), (int)std::lround(ctl(YOKE_TRIM2))};   // 0 NOSE DN, 1 off, 2 NOSE UP
  const bool inop = shut || ptfail || !fcecu;
  lvs(lv_ptinh[0], inop ? 1 : 0);
  lvs(lv_ptinh[1], inop || sw[0] != 1 ? 1 : 0);
  // a yoke trim switch failed closed: trims at the switch rate (8 events / s like the cockpit repeat)
  static double sw_rep = 0;
  const int stuck = (int)std::lround(lvg(lv_ptsw));
  if ((stuck == 1 || stuck == 2) && !inop) {
    sw_rep += t;
    if (sw_rep >= 0.125) { sw_rep -= 0.125; kev(stuck == 1 ? "ELEV_TRIM_UP" : "ELEV_TRIM_DN"); SX.trim_key_t = now(); }
  } else sw_rep = 0;
  static double cmd_t = 0, mov_t = 0, mov_hold = 0, tr_last = NAN;
  const double tr = a_etr.get();
  // trim rate by airspeed: full up to 150 kt, slowest from 250 kt on (half, estimate). MSFS moves the trim by one step per switch event; the part that
  // is too much is taken back at once. An axis or a wheel is a position, not a rate: untouched.
  { static double ref = NAN, want_v = 0, raw = 0, wait = 0;
    const double k = clamp(1 - 0.5 * (S.ias - 150) / 100, 0.5, 1);
    if (wait > 0 && (std::fabs(tr - raw) > 1e-6 || (wait -= t) <= 0)) { wait = 0; ref = want_v; }
    if (wait <= 0) {
      const bool key = now() - SX.trim_key_t < 0.3 && !SRV.on && !S.on_ground && !inop && now() - SX.afcs_trim_t > 0.5;
      if (key && ref == ref && k < 0.995 && std::fabs(tr - ref) > 1e-5) {
        want_v = ref + (tr - ref) * k; raw = tr; wait = 0.3; kev("ELEVATOR_TRIM_SET", std::round(want_v * 16383));
      } else ref = tr;
    } }
  const bool cmd = (sw[0] != 1 || sw[1] != 1 || stuck == 1 || stuck == 2) && !inop;
  cmd_t = cmd ? cmd_t + t : 0;
  // trim events step the trim several times a second: motion = a change within the last 0.2 s
  const bool moved = tr_last == tr_last && std::fabs(tr - tr_last) > 1e-5;
  mov_hold = moved ? 0.2 : std::fmax(0.0, mov_hold - t);
  // the tone and the light belong to the trim switch: the automatic trim of the flap extension 15 -> 35 is not counted
  mov_t = mov_hold > 0 && !SRV.on && now() - SX.afcs_trim_t > 0.5 ? mov_t + t : 0;
  tr_last = tr;
  SX.ptrim_alert = fcecu && !shut && (cmd_t > 3 || mov_t > 3);
  const double psh = SX.ptrim_alert || (fcecu && shut) ? 1 : 0; lamp(ELEV_TRIM_OFF1, psh); lamp(ELEV_TRIM_OFF2, psh);   // the cap shows PUSH + OFF as one legend
  lamp2(ELEV_TRIM_OFF1, fcecu && shut ? 1 : 0); lamp2(ELEV_TRIM_OFF2, fcecu && shut ? 1 : 0);   // OFF legends
  // elevator trim indicator (FCECU): full NU with the trim shut off or failed, off-scale ND with an indicator failure
  if (fcecu) lvs(lv_etind, lvg(lv_etind_f) > 0.5 ? -1.15 : (shut || ptfail) ? 1.0 : std::round(etrim_ind(tr) * 1000) / 1000);
  // aileron / rudder trim actuators on the left essential bus; runaways to the stop unless held the other way
  const bool lessb = S.el.v_l_ess > 18;
  const bool trk[2] = {lessb && eqp(EQ_AIL_TRIM), lessb && eqp(EQ_RUD_TRIM)};   // actuator breakers
  lvs(lv_ainh, trk[0] ? 0 : 1); lvs(lv_rinh, trk[1] ? 0 : 1);
  {
    static double rep[2] = {0, 0};
    const int run[2] = {(int)std::lround(lvg(lv_arun)), (int)std::lround(lvg(lv_rrun))};
    const int pos[2] = {(int)std::lround(ctl(AIL_TRIM)), (int)std::lround(ctl(RUD_TRIM))};   // 0 left, 1 neutral, 2 right
    const double cur[2] = {a_ailtr.get(), a_rudtr.get()};
    const char *ev[2][2] = {{"AILERON_TRIM_LEFT", "AILERON_TRIM_RIGHT"}, {"RUDDER_TRIM_LEFT", "RUDDER_TRIM_RIGHT"}};
    for (int k = 0; k < 2; k++) {
      const bool r = (run[k] == 1 || run[k] == 2) && trk[k];
      const bool against = r && pos[k] == (run[k] == 1 ? 2 : 0);              // crew holds the opposite direction
      const bool at_stop = run[k] == 1 ? cur[k] <= -0.99 : cur[k] >= 0.99;    // limit switch at the full trim
      if (r && !against && !at_stop) { rep[k] += t; if (rep[k] >= 0.125) { rep[k] -= 0.125; kev(ev[k][run[k] - 1]); } }
      else rep[k] = 0;
    }
  }
  if (want != last_want) { last_want = want; tries = 0; tx = -10; }
  const int is = a_trdis.get() > 0.5 ? 1 : 0;
  if (lvg(lv_trsync) < 0.5 && want != is && tries < 4 && now() - tx > 1.5) {
    kev(tries % 2 ? "ELEVATOR_TRIM_DISABLED_TOGGLE" : "ELEVATOR_TRIM_DISABLED_SET", want); tries++; tx = now();
  }
  // aileron / rudder trim indicators (left essential bus, indicator breakers): hold their last reading unpowered
  if (cbp(CB_AIL_TRIM_IND)) lvs(lv_ailind, std::round(clamp1(a_ailtr.get()) * 1000) / 1000);
  if (cbp(CB_RUD_TRIM_IND)) {
    lvs(lv_rudind, std::round(clamp1(a_rudtr.get()) * 1000) / 1000);
  }
}

static void init() {
  lv_in[0] = lv("DH8D_YOKE_IN_Y");
  lv_in[1] = lv("DH8D_YOKE_IN_X");
  lv_jam[0] = lv("DH8D_FAIL_PITCH_JAM"); lv_jam[1] = lv("DH8D_FAIL_ROLL_JAM");
  lv_easym = lv("DH8D_FCS_ELEV_ASYM"); lv_sadv = lv("DH8D_FCS_SPLR_ADV");
  lv_disc[0] = lv("DH8D_FCS_PITCH_DISC"); lv_disc[1] = lv("DH8D_FCS_ROLL_DISC"); lv_jamst = lv("DH8D_FCS_JAM");
  lv_nwsy = lv("DH8D_OPT_NWS_YAW"); lv_rjam = lv("DH8D_FAIL_RUD_JAM"); lv_rud_act = lv("DH8D_RUD_ACT"); lv_rud_in = lv("DH8D_YOKE_IN_Z"); lv_rud_scale = lv("DH8D_RUD_PEDAL_SCALE");
  lv_rud_rsoff = lv("DH8D_RUD_RESTRICT_OFF"); lv_rud_sync = lv("DH8D_RUD_SYNC_OFF");
  lv_frud[0] = lv("DH8D_FAIL_RUD_ACT1"); lv_frud[1] = lv("DH8D_FAIL_RUD_ACT2");
  lv_trsync = lv("DH8D_TRIM_SYNC_OFF"); lv_ailind = lv("DH8D_AIL_TRIM_IND"); lv_rudind = lv("DH8D_RUD_TRIM_IND");
  lv_spdlim_off = lv("DH8D_RUD_SPDLIM_OFF"); lv_rudctl_f = lv("DH8D_FAIL_RUD_CTRL"); lv_rudctl_c = lv("DH8D_C_RUD_CTRL");
  lv_rudk = lv("DH8D_RUD_AUTH");
  lv_authoff = lv("DH8D_FM_AUTH_OFF"); lv_rollk = lv("DH8D_ROLL_AUTH"); lv_rudfull = lv("DH8D_RUD_FULL");
  lv_ptinh[0] = lv("DH8D_PTRIM_INH1"); lv_ptinh[1] = lv("DH8D_PTRIM_INH2"); lv_ptf = lv("DH8D_FAIL_PITCH_TRIM");
  lv_ptsw = lv("DH8D_FAIL_ELEV_TRIM_SW"); lv_etind = lv("DH8D_ETRIM_IND"); lv_etind_f = lv("DH8D_FAIL_ETRIM_IND");
  lv_ainh = lv("DH8D_AIL_TRIM_INH"); lv_rinh = lv("DH8D_RUD_TRIM_INH");
  lv_arun = lv("DH8D_FAIL_AIL_TRIM_RUNAWAY"); lv_rrun = lv("DH8D_FAIL_RUD_TRIM_RUNAWAY");
}

double fcs_pilot(int axis) { return (axis == 0 || axis == 1) && g_watch ? pilot(axis) : 0; }
double fcs_surface(int axis) {
  if (axis < 0 || axis > 1) return 0;
  if (g_act[axis] == g_act[axis]) return g_act[axis];
  return axis ? a_ail.get() : a_elev.get();
}

static bool g_push_was = false;
static void update() {
  const double t = dt();
  AV *pos[2] = {&a_elev, &a_ail};
  const bool ap = SRV.on;
  // yoke animation input: raw hand position, or (AP flying / no intercept) what the sim shows
  double show[2];
  for (int a = 0; a < 2; a++) {
    if (ap) show[a] = g_act[a] == g_act[a] ? g_act[a] : pos[a]->get();
    else if (g_watch) show[a] = (a == 1 && on(GUST_LOCK)) ? 0 : pilot(a) * (a ? 1 : pitch_auth(S.ias));   // locked wheel stays at neutral
    else show[a] = a ? a_yoke_x.get() : a_yoke_y.get();
    // stick shaker = column rattle (one shaker shakes both columns through the torque tube): +-1.2 % of column travel, alternating every frame (estimate)
    if (a == 0 && W2.shaker && S.el.dc_any()) { static int ph = 0; ph ^= 1; show[0] += ph ? 0.012 : -0.012; }
    lvs(lv_in[a], std::round(clamp1(show[a]) * 1000) / 1000);
  }
  rudder();
  trims();
  hnd_log(t);
  fm_burst(t);
  // standby elevator trim: its switch only trims with STBY TRIM armed (guarded switch) and DC available; the model
  // behaviours gate the trim events on this flag
  lvs(lv_disc[0], on(PITCH_DISC) ? 1 : 0); lvs(lv_disc[1], on(ROLL_DISC) ? 1 : 0);
  lvs(lv_jamst, (lvg(lv_jam[0]) > 0.5 && !on(PITCH_DISC) ? 1 : 0) + (lvg(lv_jam[1]) > 0.5 && !on(ROLL_DISC) ? 2 : 0) + (g_ped_jam ? 4 : 0));
  lvs(lv_easym, g_easym ? 1 : 0); lvs(lv_sadv, g_sadv ? 1 : 0);
  if (t <= 0) return;
  if (ap || !g_watch) { g_easym = g_sadv = false; g_asym_t = 0; }
  const double ias = S.ias;
  const double ra = roll_auth(t);                       // roll authority of the wheel
  lvs(lv_rollk, ap || !g_watch ? 1 : std::round(ra * 1000) / 1000);
  // stick pusher (W2.pusher): column driven to 2 deg of nose-down elevator (estimate), against the pilot and the AP
  // servo (afcs disconnects the AP on the same flag); written also without the input intercept. Released when the flag clears: the
  // actuator then rejoins the pilot / servo path from where the pusher left it.
  // the pilot can overpower it (80 lb to break out, 66 lb to hold): more than 3/4 of full back stick held for 1 s gives
  // the elevator back, less a fifth of its travel, until the stick is eased below half.
  const bool push_was = g_push_was; g_push_was = W2.pusher;
  static double over_t = 0;
  if (!W2.pusher || ap || !g_watch) over_t = 0;
  else if (over_t < 1.0) over_t = pilot(0) > 0.75 ? over_t + t : 0;
  else if (pilot(0) < 0.5) over_t = 0;
  if (W2.pusher) {
    const double trim = a_etr.get(), push = clamp((-2.0 - 12.0 * trim) / 22.0, -0.5, 0.0), rl = 2.5 * t;   // surface -2 deg, trim included
    const double kPush = over_t >= 1.0 ? std::fmax(push, pilot(0) * pitch_auth(ias) - 0.2) : push;
    if (!(g_act[0] == g_act[0])) g_act[0] = pos[0]->get();
    g_act[0] += clamp(kPush - g_act[0], -rl, rl);
    const double v = std::round(clamp1(g_act[0]) * 10000) / 10000;
    if (v != g_sent[0]) { pos[0]->set(v); g_sent[0] = v; }
    g_flt[0] = g_act[0];
    if (!ap && !g_watch) return;                        // roll stays with MSFS when nothing intercepts the yoke
    if (!ap) {                                          // pilot keeps roll control while the pusher fires
      g_flt[1] = lag(g_flt[1], pilot(1) * ra, 0.03, t);
      const double d = (clamp1(g_flt[1]) - (g_act[1] == g_act[1] ? g_act[1] : g_flt[1]));
      g_act[1] = (g_act[1] == g_act[1] ? g_act[1] : g_flt[1]) + clamp(d * std::fmin(1.0, 9.0 * t), -4.5 * t, 4.5 * t);
      const double v1 = std::round(clamp1(g_act[1]) * 10000) / 10000;
      if (v1 != g_sent[1]) { pos[1]->set(v1); g_sent[1] = v1; }
      return;
    }
  } else if (push_was && !ap && !g_watch) { g_act[0] = g_act[1] = NAN; return; }
  if (ap) {                                         // AP servo: command through the actuator (also without the intercept)
    const double want[2] = {clamp1(SRV.elev), clamp1(SRV.ail + SX.splr_roll)};   // + an uncommanded spoiler panel
    const double k[2] = {6.0, 6.0}, rate[2] = {0.8, 1.0};   // servo slower than the pilot's boosted input
    for (int a = W2.pusher ? 1 : 0; a < 2; a++) {
      if (!(g_act[a] == g_act[a])) g_act[a] = pos[a]->get();
      const double d = (want[a] - g_act[a]) * std::fmin(1.0, k[a] * t), rl = rate[a] * t;
      g_act[a] += clamp(d, -rl, rl);
      const double v = std::round(clamp1(g_act[a]) * 10000) / 10000;
      if (v != g_sent[a]) { pos[a]->set(v); g_sent[a] = v; }
      g_flt[a] = pilot(a);
    }
    return;
  }
  if (!g_watch) {   // no stick intercept (SimConnect not open): lock + jams written over MSFS's own surface positions
    g_act[0] = g_act[1] = NAN;
    if (on(GUST_LOCK)) pos[1]->set(0);
    for (int a = 0; a < 2; a++) {
      if (lvg(lv_jam[a]) < 0.5 || on(a ? ROLL_DISC : PITCH_DISC)) { if (lvg(lv_jam[a]) < 0.5) g_frozen[a] = NAN; continue; }
      if (!(g_frozen[a] == g_frozen[a])) g_frozen[a] = pos[a]->get();
      if (!(a == 1 && on(GUST_LOCK))) pos[a]->set(g_frozen[a]);
    }
    return;
  }
  const double fade = clamp((ias - 60) / 40, 0, 1);
  // body rates from attitude (deg/s, + nose up / right wing down), lightly filtered
  static double p_last = NAN, b_last = NAN, q_dps = 0, p_dps = 0;
  if (p_last == p_last) {
    q_dps = lag(q_dps, (S.pitch - p_last) / t, 0.08, t);
    double db = S.bank - b_last; if (db > 180) db -= 360; if (db < -180) db += 360;
    p_dps = lag(p_dps, db / t, 0.08, t);
  }
  p_last = S.pitch; b_last = S.bank;
  // pilot input: pitch expo 0.30, 0.03 s noise filter
  const double kExpoP = 0.30, kTau = 0.03;
  const double pin = pilot(0), pin_s = (1 - kExpoP) * pin + kExpoP * pin * pin * pin;
  const double pa = pitch_auth(ias);
  g_flt[0] = lag(g_flt[0], pin_s * pa, kTau + 0.25 * (1 - pa), t);   // heavier column with speed: the hand takes longer as well
  g_flt[1] = lag(g_flt[1], pilot(1) * ra, kTau, t);
  // rate damping: 0.02 / 0.006 per deg/s
  const double damp_p = clamp(0.02 * q_dps * fade, -0.2, 0.2);
  const double damp_r = clamp(0.006 * p_dps * fade, -0.15, 0.15);
  const double cur0 = g_act[0] == g_act[0] ? g_act[0] : pos[0]->get(), cur1 = g_act[1] == g_act[1] ? g_act[1] : pos[1]->get();
  const double want[2] = {split(0, clamp1(g_flt[0] - damp_p), cur0), split(1, clamp1(g_flt[1] - damp_r + (S.on_ground ? 0 : SX.splr_roll)), cur1)};
  {   // split elevators: the flown half against the frozen (jammed) or trailing half
    const double other = g_frozen[0] == g_frozen[0] ? g_frozen[0] : 0.0;
    const bool diff = on(PITCH_DISC) && std::fabs(clamp1(g_flt[0] - damp_p) - other) > (ias > 185 ? 4.0 : 6.0) / 22.0;   // of 22 deg of elevator
    g_asym_t = diff ? g_asym_t + t : 0;
    g_easym = g_asym_t > 1.0;
    g_sadv = on(ROLL_DISC) && !on(GUST_LOCK) && std::fabs(pilot(1)) > 50.0 / 70.0;
  }
  // actuator: k 10 / 9 per s, rate 3.5 / 4.5 per s
  // (ground roll above 60 kt: pitch rate 1.8 per s, so a snatched full pull still lifts the nose progressively)
  const double k[2] = {10.0, 9.0};
  const double rate[2] = {(S.on_ground && ias > 60) ? 1.8 : 3.5, 4.5};
  for (int a = 0; a < 2; a++) {
    if (!(g_act[a] == g_act[a])) g_act[a] = want[a];
    const double d = (want[a] - g_act[a]) * std::fmin(1.0, k[a] * t), rl = rate[a] * t;
    g_act[a] += clamp(d, -rl, rl);
    const double v = std::round(clamp1(g_act[a]) * 10000) / 10000;
    if (v != g_sent[a]) { pos[a]->set(v); g_sent[a] = v; }
  }
}

// ---- state slots (keep.h)
DH8D_KEEP(fcs) {
  KEEP(ped_held, ped_push_t, ped_was, ped_freed);
}
// ---- end of state slots

}  // namespace dh8d

DH8D_SYSTEM(fcs, ::dh8d::O_GEAR + 1, ::dh8d::init, ::dh8d::update)

// ---- hardware entry points (core/hw_keys.inc via msfs_sc.cpp); axis 0 elevator, 1 ailerons, 2 rudder (event value, + = left; only
// while msfs_sc.cpp masks the rudder events and has called hw_rudder_watch(true)) -------------------------------------------
namespace dh8 {
void hw_yoke(int axis, double v) {
  if (axis < 0 || axis > 2) return;
  if (axis == 2) {
    if (!dh8d::g_rud_watch) return;
    // our own AXIS_RUDDER_SET comes back through the watched group: within 2 s of sending it, it is not a pedal input
    if (std::fabs(v * 16383 - dh8d::g_rud_sent) <= 2 && dh8d::now() - dh8d::g_rud_tx < 2) return;
  }
  dh8d::g_raw[axis] = v < -1 ? -1 : (v > 1 ? 1 : v);
  dh8d::g_kbd[axis] = 0;
}
void hw_yoke_step(int axis, double d) {             // keyboard, + = nose up / right
  if (axis < 0 || axis > 2) return;
  double &k = dh8d::g_kbd[axis];
  const double p = dh8d::kSign[axis] * dh8d::g_raw[axis];
  k += d;
  if (p + k > 1) k = 1 - p; else if (p + k < -1) k = -1 - p;
}
void hw_yoke_center(int mask) {
  for (int a = 0; a < 3; a++) if (mask & (1 << a)) { dh8d::g_raw[a] = 0; dh8d::g_kbd[a] = 0; }
}
// msfs_sc.cpp masks the rudder events (AXIS_RUDDER_SET, RUDDER_SET, RUDDER_LEFT / _RIGHT / _CENTER, CENTER_AILER_RUDDER)
// from now on: fcs.cpp passes the pedals on to MSFS after the rudder actuators
void hw_rudder_watch(bool on) {
  if (on != dh8d::g_rud_watch) log("dh8d fcs: rudder pedals %s", on ? "intercepted (rudder actuators applied)" : "released to MSFS");
  dh8d::g_rud_watch = on;
  dh8d::g_rud_sent = NAN;
}
void hw_yoke_watch(bool on) {
  if (on != dh8d::g_watch) log("dh8d fcs: stick axes %s", on ? "intercepted (fcs drives the surfaces)" : "released to MSFS");
  dh8d::g_watch = on;
  for (int a = 0; a < 2; a++) { dh8d::g_act[a] = NAN; dh8d::g_sent[a] = NAN; }
}
}  // namespace dh8
