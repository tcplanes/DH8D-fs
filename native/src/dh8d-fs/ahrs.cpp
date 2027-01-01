#include <cstdio>
#include "ahrs.h"
#include "keep.h"
#include "cb.h"
#include "nav.h"
#include "sys.h"
#include "warn.h"
#include <cmath>

namespace dh8d {

AhrsUnit AH[2];
static AV a_lat{"PLANE LATITUDE", "degrees", 0}, a_var{"MAGVAR", "degrees", 0};
static const double D2R = 0.017453292519943295;
static const double DATA_S = 20, BIT_S = 5;               // s until the data are back; self test at power up
static const double ERECT = 2.5 / 60, BASIC_MAX = 4;      // BASIC: deg / s towards the apparent vertical, largest error
struct Priv { double on_t, bad_t, gyro, free, hold[2]; bool bad, manual, key_dg, key_al; };
static Priv P[2];
static int lv_flux[2], seq = -1;
static double load_t = -100;
static double wr180(double a) { return a - 360 * std::floor((a + 180) / 360); }

static void init() {
  for (int a = 0; a < 2; a++) { AH[a] = AhrsUnit{}; P[a] = Priv{}; P[a].on_t = 1e6; }
  lv_flux[0] = lv("DH8D_FAIL_FLUX_1"); lv_flux[1] = lv("DH8D_FAIL_FLUX_2"); seq = -1;
}

static void update() {
  static const Ctl K_L[2] = {AHRS1_SLEWL, AHRS2_SLEWL}, K_R[2] = {AHRS1_SLEWR, AHRS2_SLEWR}, K_DG[2] = {AHRS1_DG, AHRS2_DG}, K_AL[2] = {AHRS1_ALIGN, AHRS2_ALIGN},
                   L_SL[2] = {AHRS1_SLAVE, AHRS2_SLAVE}, L_BA[2] = {AHRS1_BASIC, AHRS2_BASIC};
  static const int CB_U[2][2] = {{CB_AHRS1, CB_AHRS1_M}, {CB_AHRS2, CB_AHRS2_M}}, CB_P[2][2] = {{CB_AHRSCP1, CB_AHRSCP1_M}, {CB_AHRSCP2, CB_AHRSCP2_M}};
  const double t = dt(), lat = a_lat.get() * D2R;
  const bool load = seq != state_load_seq(); seq = state_load_seq();      // a loaded state starts aligned
  // along the track, g; smoothed
  static double gs0 = 0, ax = 0;
  if (t > 1e-4) ax = load ? 0 : lag(ax, clamp((S.gs - gs0) * 0.5144 / 9.81 / t, -0.6, 0.6), 1.5, t);
  gs0 = S.gs;
  const double full = S.on_ground ? 60 : 90;
  const bool still = S.on_ground ? S.gs < 1 : std::fabs(S.bank) < 7 && std::fabs(S.pitch) < 15 && std::fabs(ax) < 0.20;
  const double fv = 0.25 * clamp(S.bank, -45, 45) * std::cos(S.hdg_m * D2R) * std::sin(std::fabs(lat));   // error of the flux valve, deg
  // turning of the free gyro against the meridian, deg / s: the earth, and the change of longitude
  const double trk = (S.trk_m + a_var.get()) * D2R, dlon = std::fabs(lat) < 1.48 ? S.gs * std::sin(trk) / (60 * std::cos(lat)) : 0;
  const double drift = -(15.041 + dlon) * std::sin(lat) / 3600;
  const bool no_tas = WS.raw[W_IAS_FAIL_1] && WS.raw[W_IAS_FAIL_2];
  for (int a = 0; a < 2; a++) {
    AhrsUnit &u = AH[a]; Priv &p = P[a];
    u.up = cbp(CB_U[a][0]) || cbp(CB_U[a][1]);      // two supplies: the essential bus of its side and the main bus of the other side
    u.panel = cbp(CB_P[a][0]) || cbp(CB_P[a][1]);
    u.flux_fail = lvg(lv_flux[a]) > 0.5;
    const bool k_dg = u.up && u.panel && on(K_DG[a]), k_al = u.up && u.panel && on(K_AL[a]);
    // the buses need a moment after loading: no power yet is not a power cut
    if (load) load_t = now();
    if (load || !u.up) {
      if (!load && p.on_t > full + BIT_S && now() - load_t >= 20) dh8::log("dh8d: AHRS %d: no supply (breakers %d %d), alignment lost", a + 1, cb_in(CB_U[a][0]) ? 1 : 0, cb_in(CB_U[a][1]) ? 1 : 0);
      p = Priv{}; p.on_t = load || now() - load_t < 20 ? 1e6 : 0; p.gyro = fv; p.key_dg = k_dg; p.key_al = k_al;
      u.dg = u.basic = u.no_att = u.no_hdg = u.spoiled = false; u.err[0] = u.err[1] = u.err[2] = 0;
      NAUX.ahrs_align[a] = NAUX.ahrs_slave[a] = 0;
      if (!u.up) { lamp(K_DG[a], 0); lamp(K_AL[a], 0); lamp(L_SL[a], 0); lamp(L_BA[a], 0); continue; }
    }
    // ---- alignment
    if (k_al && !p.key_al) { p.on_t = BIT_S; p.bad_t = 0; p.bad = false; p.manual = true; dh8::log("dh8d: AHRS %d: alignment started with the ALIGN key", a + 1); }
    p.key_al = k_al;
    const bool aligning = p.bad || p.on_t < full + BIT_S;
    if (aligning && !p.bad) { p.on_t += t; p.bad_t = still ? std::fmax(0, p.bad_t - t) : p.bad_t + t; if (p.bad_t > 3) { p.bad = true; dh8::log("dh8d: AHRS %d: moved during the alignment (gs %.1f bank %.1f acc %.2f g), ALIGN needed", a + 1, S.gs, S.bank, ax); } }
    if (!aligning) { p.on_t = 1e6; p.manual = false; p.bad_t = 0; }      // done: a lift-off does not start it again
    const double left = p.bad ? full : clamp(full + BIT_S - p.on_t, 0, full);
    NAUX.ahrs_align[a] = left; u.spoiled = p.bad;
    u.no_att = left > full - DATA_S && (p.manual || p.bad);      // at power up the displays show the flags without a caution
    // ---- heading
    if (k_dg && !p.key_dg) { u.dg = !u.dg; p.gyro = fv; p.free = u.dg ? fv : 0; }
    p.key_dg = k_dg;
    if (left > 0) { p.gyro = fv; p.free = 0; }
    if (u.dg) {
      p.free += drift * t;
      const bool r = u.panel && on(K_R[a]), l = u.panel && on(K_L[a]);
      p.hold[0] = l ? p.hold[0] + t : 0; p.hold[1] = r ? p.hold[1] + t : 0;
      auto rate = [](double h) { return h <= 0 ? 0.0 : h > 3 ? 10.0 : 1.0; };
      p.free = wr180(p.free + (rate(p.hold[0]) - rate(p.hold[1])) * t);   // + turns the dial clockwise: the reading gets smaller
      NAUX.ahrs_slave[a] = 0;
    } else {
      p.free = 0; p.hold[0] = p.hold[1] = 0;
      if (std::fabs(S.bank) < 7 && std::fabs(S.pitch) < 15) p.gyro = approach(p.gyro, fv, 3.0 / 60, t);
      NAUX.ahrs_slave[a] = fv - p.gyro;
    }
    u.no_hdg = u.no_att || (u.flux_fail && !u.dg);
    // ---- vertical
    u.basic = no_tas;
    const bool wander = u.basic && !S.on_ground;
    const double tp = wander ? clamp(std::atan(ax) / D2R, -BASIC_MAX, BASIC_MAX) : 0, tb = wander ? clamp(-S.bank, -BASIC_MAX, BASIC_MAX) : 0;
    u.err[0] = approach(u.err[0], tp, u.basic ? ERECT : 0.5, t); u.err[1] = approach(u.err[1], tb, u.basic ? ERECT : 0.5, t); u.err[2] = u.dg ? p.free : 0;
    // ---- windows and key bars
    lamp(K_DG[a], u.panel && u.dg ? 1 : 0); lamp(K_AL[a], u.panel && left > 0 ? 1 : 0);
    lamp(L_SL[a], u.panel && u.flux_fail ? 1 : 0); lamp(L_BA[a], u.panel && u.basic ? 1 : 0);
  }
}

// ---- state slots (keep.h)
DH8D_KEEP(ahrs) {
  KEEP_T(load_t);
  for (int i = 0; i < 2; i++) {
    AhrsUnit &u = AH[i]; Priv &p = P[i]; char n[8];
    std::snprintf(n, sizeof n, "unit%d", i + 1); k.block(n, &u, sizeof u);
    std::snprintf(n, sizeof n, "gyro%d", i + 1); k.block(n, &p, sizeof p);
  }
  KEEP(NAUX.ahrs_align, NAUX.ahrs_slave);
}
// ---- end of state slots

}  // namespace dh8d

DH8D_SYSTEM(ahrs, ::dh8d::O_ICE - 1, ::dh8d::init, ::dh8d::update)
