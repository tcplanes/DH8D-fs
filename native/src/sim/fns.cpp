#include "../core/core_int.h"
#include "../core/sim_label.h"
#include <cmath>
#include <cstdio>
#include <cstring>

namespace dh8 {
namespace {

const double PI = 3.14159265358979323846;
const double R_EARTH = 6378137.0;
double clampd(double x, double a, double b) { return x < a ? a : (x > b ? b : x); }
double wrap360(double a) { a = std::fmod(a, 360.0); return a < 0 ? a + 360 : a; }
double rad(double d) { return d * PI / 180; }
double deg(double r) { return r * 180 / PI; }

// ---- MSFS variable access (ids resolved once per call site) -------------------------------------------------------
struct AV {
  const char *n, *u;
  int id = -2, uid = -1;
  void res() { if (id == -2) { id = plat::avar_id(n); uid = plat::unit_id(u); } }
  double get(int i = 0) { res(); return id >= 0 ? plat::avar_get(id, uid, i) : 0; }
  void set(double v, int i = 0) { res(); if (id >= 0) plat::avar_set(id, uid, i, v); }
};
struct EV {
  const char *n, *u;
  int id = -2, uid = -1;
  double get() { if (id == -2) { id = plat::evar_id(n); uid = plat::unit_id(u); } return id >= 0 ? plat::evar_get(id, uid) : 0; }
};
struct Sent { double v[16]; Sent() { for (double &x : v) x = NAN; } bool same(int i, double x) { if (v[i & 15] == x) return true; v[i & 15] = x; return false; } void forget(int i) { v[i & 15] = NAN; } };
void kev(const char *ev, double v) { char c[160]; snprintf(c, sizeof c, "%.17g (>K:%s)", v, ev); plat::calc(c); }
void kev2(const char *ev, double v, double idx) { char c[160]; snprintf(c, sizeof c, "%.17g %.17g (>K:2:%s)", idx, v, ev); plat::calc(c); }

AV LAT{"PLANE LATITUDE", "degrees"}, LON{"PLANE LONGITUDE", "degrees"}, ALT{"PLANE ALTITUDE", "meters"};
AV GS_MS{"GROUND VELOCITY", "meters per second"}, GS_KT{"GROUND VELOCITY", "knots"}, VS_MS{"VERTICAL SPEED", "meters per second"};
AV VS_FPM{"VERTICAL SPEED", "feet per minute"};
AV HDG_T{"PLANE HEADING DEGREES TRUE", "degrees"}, HDG_M{"PLANE HEADING DEGREES MAGNETIC", "degrees"}, TRK{"GPS GROUND TRUE TRACK", "degrees"};
EV ZULU{"ZULU TIME", "seconds"}, LOCALT{"LOCAL TIME", "seconds"}, DOY{"ZULU DAY OF YEAR", "number"}, ZYEAR{"ZULU YEAR", "number"};

// ---- local frame (local_x / local_z): flat projection around the first position -------------------------------
struct Ref { bool ok = false; double lat = 0, lon = 0, coslat = 1; } REF;
void ref_init() { if (REF.ok) return; REF.ok = true; REF.lat = LAT.get(); REF.lon = LON.get(); REF.coslat = std::cos(rad(REF.lat)); }
void world_to_local(double lat, double lon, double &x, double &z) {
  ref_init();
  x = rad(lon - REF.lon) * R_EARTH * REF.coslat;
  z = -rad(lat - REF.lat) * R_EARTH;
}

// ---- time ---------------------------------------------------------------------------------------------------------
double f_run_time(int) { return run_time(); }
double f_ping_pong_2(int) { double ph = std::fmod(run_time(), 2.0) / 2.0; return ph < 0.5 ? -1 + 4 * ph : 3 - 4 * ph; }
double f_sin_wave_2(int) { return std::sin(run_time() * 3.14159265358979); }
double f_zulu_sec(int) { return ZULU.get(); }
double f_zulu_hours(int) { return std::fmod(std::floor(ZULU.get() / 3600), 24); }
double f_zulu_minutes(int) { return std::fmod(std::floor(ZULU.get() / 60), 60); }
double f_zulu_seconds(int) { return std::fmod(std::floor(ZULU.get()), 60); }
double f_date_days(int) { return DOY.get() - 1; }
double f_date_year(int) { return ZYEAR.get(); }

// ---- flight path / air ------------------------------------------------------------------------------------------
double f_hpath(int) { return GS_KT.get() < 1 ? HDG_T.get() : TRK.get(); }
AV WIND_DIR{"AMBIENT WIND DIRECTION", "degrees"}, MAGVAR{"MAGVAR", "degrees"}, OAT{"AMBIENT TEMPERATURE", "celsius"};
AV PRECIP{"AMBIENT PRECIP RATE", "millimeters of water"};
double f_wind_dir_mag(int) { return wrap360(WIND_DIR.get() - MAGVAR.get()); }

// ---- sun (MSFS has no sun elevation SimVar; approximation, 1 Hz). Also drives L:DH8_SCREEN_EMI (screen materials)
struct Sun { double t = -9, el = 30, light = 1, emi = -1; int lv = -1; } SUN;
void sun_tick() {
  if (run_time() - SUN.t < 1) return;
  SUN.t = run_time();
  double lat = rad(LAT.get()), lon = LON.get(), doy = DOY.get(), utc = ZULU.get() / 3600;
  if (doy <= 0) doy = 172;
  double g = 2 * PI / 365 * (doy - 1 + (utc - 12) / 24);
  double eqt = 229.18 * (0.000075 + 0.001868 * std::cos(g) - 0.032077 * std::sin(g) - 0.014615 * std::cos(2 * g) - 0.040849 * std::sin(2 * g));
  double decl = 0.006918 - 0.399912 * std::cos(g) + 0.070257 * std::sin(g) - 0.006758 * std::cos(2 * g) + 0.000907 * std::sin(2 * g)
              - 0.002697 * std::cos(3 * g) + 0.00148 * std::sin(3 * g);
  double ha = rad(((utc * 60 + eqt + 4 * lon) / 4) - 180);
  double se = std::sin(lat) * std::sin(decl) + std::cos(lat) * std::cos(decl) * std::cos(ha);
  SUN.el = deg(std::asin(clampd(se, -1, 1)));
  SUN.light = clampd((SUN.el + 8) / 18, 0.02, 1);
  double emi = std::floor((0.45 + 0.55 * clampd((SUN.el + 6) / 12, 0, 1)) * 100 + 0.5) / 100;
  if (emi != SUN.emi) {
    SUN.emi = emi;
    if (SUN.lv < 0) SUN.lv = plat::lvar_id("DH8_SCREEN_EMI");
    plat::lvar_set(SUN.lv, emi);
  }
}
double f_sun_pitch(int) { sun_tick(); return SUN.el; }

// ---- radios -------------------------------------------------------------------------------------------------------
AV MARKER{"MARKER BEACON STATE", "enum"};
AV NAV_RADIAL{"NAV RADIAL", "degrees"}, NAV_LOC{"NAV HAS LOCALIZER", "bool"}, NAV_NAV{"NAV HAS NAV", "bool"};
double nav_bearing(int k) { return wrap360(NAV_RADIAL.get(k) + 180); }
double f_nav_bearing_1(int) { return nav_bearing(1); }
double f_nav_bearing_2(int) { return nav_bearing(2); }
// transponder: mode (0 off 1 stby 2 on 3 alt 4 test 5 gnd 6 TA 7 TA/RA) <-> MSFS TRANSPONDER STATE (0 off 1 stby 2 test 3 on 4 alt 5 gnd)
AV XPDR{"TRANSPONDER STATE", "enum"};
const int XP2MS[8] = {0, 1, 3, 4, 2, 5, 4, 4};
const int MS2XP[6] = {0, 1, 4, 2, 3, 5};
int gXpdr = -1;
double f_xpdr_get(int) {
  int m = (int)std::floor(XPDR.get(1) + 0.5);
  if (gXpdr >= 0 && XP2MS[gXpdr] == m) return gXpdr;
  gXpdr = -1;
  return (m >= 0 && m <= 5) ? MS2XP[m] : 0;
}
void f_xpdr_set(int, double v) {
  int x = (int)std::floor(v + 0.5);
  if (x < 0 || x > 7) return;
  gXpdr = x;
  if ((int)std::floor(XPDR.get(1) + 0.5) != XP2MS[x]) XPDR.set(XP2MS[x], 1);
}

const double THR_IDLE = 0.16;
const double REV_IDLE = 0.141;
AV THR_LEVER{"GENERAL ENG THROTTLE LEVER POSITION", "percent"};
double gHW[3] = {0, 0, 0};
Sent gThrSent;
double f_throttle_hw(int i) { return (i >= 0 && i < 3) ? gHW[i] : 0; }
void f_throttle_hw_set(int i, double v) { if (i >= 0 && i < 3) gHW[i] = clampd(v, 0, 1); }
double f_throttle_all(int) { return (gHW[0] + gHW[1] + gHW[2]) / 3; }
void f_throttle_all_set(int, double v) { for (double &h : gHW) h = clampd(v, 0, 1); }
AV ENG_N1{"TURB ENG N1", "percent"}, ENG_CN1{"TURB ENG CORRECTED N1", "percent"}, MACH{"AIRSPEED MACH", "mach"};
double gN1Ratio[3] = {1, 1, 1}, gN1RatioT[3] = {-1, -1, -1};
double gThrCmd[3] = {-1, -1, -1}, gThrLev[3] = {0, 0, 0};   // last core command and the MSFS lever sent for it
double n1_lapse_lever(int i, double lev) {   // lev 0..1 forward -> MSFS lever 0..1 holding the real N1
  const double t = run_time(), n1 = ENG_N1.get(i + 1), cn1 = ENG_CN1.get(i + 1);
  const double dt = gN1RatioT[i] < 0 ? 0 : clampd(t - gN1RatioT[i], 0, 0.5);
  gN1RatioT[i] = t;
  if (cn1 > 30 && n1 > 15) {
    const double r = clampd(n1 / cn1, 0.7, 1.15);
    gN1Ratio[i] += (r - gN1Ratio[i]) * clampd(dt / 2.0, 0, 1);   // 2 s filter: spool transients do not chase the lever
  } else gN1Ratio[i] = 1;   // engine stopped / starting: plain lever
  const double m = 10 * clampd(MACH.get(), 0, 1);
  const double want = (22 + 78 * lev + m) / gN1Ratio[i];
  return clampd((want - 22 - m) / 78, 0, 1);
}
double f_throttle(int i) {
  double v = THR_LEVER.get(i + 1);
  // the lever this module wrote (lapse-raised) reads back as the command it came from
  if (i >= 0 && i < 3 && gThrCmd[i] >= 0 && std::fabs(v - gThrLev[i]) < 0.6) return gThrCmd[i];
  if (v < 0) return REV_IDLE + (1 - REV_IDLE) * -v / 100;
  return THR_IDLE + (1 - THR_IDLE) * v / 100;
}
void f_throttle_set(int i, double x) {
  if (i < 0 || i > 2) return;
  double pm = sim("sim/flightmodel/engine/ENGN_propmode", i);
  double lever = (pm == 3 && i != 1) ? -100 * clampd((x - REV_IDLE) / (1 - REV_IDLE), 0, 1)
                                     : 100 * n1_lapse_lever(i, clampd((x - THR_IDLE) / (1 - THR_IDLE), 0, 1));
  gThrCmd[i] = x; gThrLev[i] = lever;
  if (!gThrSent.same(i, lever)) THR_LEVER.set(lever, i + 1);
}

bool gRev = false;
void rev_set(bool on, const char *why) {
  if (on == gRev) return;
  gRev = on;
  gHW[0] = gHW[2] = 0;
  gThrSent.forget(0); gThrSent.forget(2);
  sim_set("sim/flightmodel/engine/ENGN_propmode", on ? 3 : 0, 0);
  sim_set("sim/flightmodel/engine/ENGN_propmode", on ? 3 : 0, 2);
  log("reverse: %s -> %s", why, on ? "DEPLOY" : "STOW");
}
// reverser door position 0..1: 1 s travel, open while
// reverse is selected. MSFS REVERSE NOZZLE PERCENT follows the lever (16 % at reverse idle), so the lamps / door
// animation / rudder limit read this instead.
double gRevDoor[3] = {0, 0, 0}, gRevDoorT = -1;
double f_rev_deploy(int i) {
  if (i < 0 || i > 2) return 0;
  const double t = run_time();
  if (gRevDoorT < 0) gRevDoorT = t;
  const double dt = clampd(t - gRevDoorT, 0, 0.5);
  if (dt > 0) {
    gRevDoorT = t;
    for (int e = 0; e < 3; e++) {
      const double tgt = (gRev && e != 1) ? 1 : 0;
      gRevDoor[e] += clampd(tgt - gRevDoor[e], -dt, dt);
    }
  }
  return gRevDoor[i];
}
void f_rev_deploy_set(int, double) {}

// ---- APU / battery ------------------------------------------------------------------------------------------------
AV APU_RPM{"APU PCT RPM", "percent over 100"};
double gApuSw = 0, gBattery = 0;
Sent gApuSent, gBatSent;
double f_apu_switch_get(int) { return gApuSw; }
void f_apu_switch_set(int, double v) {
  gApuSw = v;
  if (v == 2) { if (!gApuSent.same(0, 2)) kev("APU_STARTER", 1); }
  else if (v == 0) { if (!gApuSent.same(0, 0)) kev("APU_OFF_SWITCH", 1); }
  else gApuSent.forget(0);
}
double f_battery_get(int) { return gBattery; }
void f_battery_set(int, double v) { gBattery = v; double b = v != 0 ? 1 : 0; if (!gBatSent.same(0, b)) kev("MASTER_BATTERY_SET", b); }

AV COM_ACT{"COM ACTIVE FREQUENCY", "kHz"}, COM_SBY{"COM STANDBY FREQUENCY", "kHz"};
struct ComPend { double v = 0, t = -9, sent = -9; } gComP[4];
double com_read(int k) { return (k < 2 ? COM_ACT : COM_SBY).get(k % 2 + 1); }
double com_full(int k) { const ComPend &p = gComP[k]; return run_time() - p.t < 0.6 ? p.v : com_read(k); }
double com_mhz_part(double f) { return std::floor(f / 1000 + 1e-6); }
double com_khz_part(double f) { return std::floor(f - com_mhz_part(f) * 1000 + 0.5); }
void com_send(int k, double full) {
  full = std::floor(full + 0.5);
  if (full < 118000 || full > 136995) return;   // "radio off" (0) and out-of-band values are not sent
  ComPend &p = gComP[k];
  const double t = run_time();
  const bool changed = std::fabs(full - p.v) > 0.5;
  p.v = full; p.t = t;
  if (!changed && (t - p.sent < 2 || std::fabs(com_read(k) - full) < 1)) return;
  p.sent = t;
  static const char *const EVN[4] = {"COM_RADIO_SET_HZ", "COM2_RADIO_SET_HZ", "COM_STBY_RADIO_SET_HZ", "COM2_STBY_RADIO_SET_HZ"};
  kev(EVN[k], full * 1000);
}
#define COM_SPLIT(nm, k)   double f_##nm##_mhz(int) { return com_mhz_part(com_full(k)); }   double f_##nm##_khz(int) { return com_khz_part(com_full(k)); }   void f_##nm##_mhz_set(int, double v) { com_send(k, std::floor(v + 1e-6) * 1000 + com_khz_part(com_full(k))); }   void f_##nm##_khz_set(int, double v) { com_send(k, com_mhz_part(com_full(k)) * 1000 + std::floor(v + 0.5)); }
COM_SPLIT(com1, 0) COM_SPLIT(com2, 1) COM_SPLIT(com1s, 2) COM_SPLIT(com2s, 3)
#undef COM_SPLIT

AV COMB{"GENERAL ENG COMBUSTION", "bool"}, N2{"TURB ENG N2", "percent"};
struct EngW { bool want = false, crank = false, ign = false, fromStart = false; double since = 0, litT = -1, reheld = -9, ignT = -9, waitT = -9; } ENGW[3];
AV STARTER_ACT{"GENERAL ENG STARTER ACTIVE", "bool"};
double gEngT = -9;
double f_eng_running(int i) { return COMB.get(i + 1); }
void f_eng_running_set(int i, double v) {
  if (i < 0 || i > 2) return;
  bool lit = COMB.get(i + 1) > 0.5;
  EngW &e = ENGW[i];
  double t = run_time();
  if (v > 0.5 && !lit) { if (!e.want) { e.want = true; e.since = t; e.fromStart = false; } }
  else if (v < 0.5 && lit && e.litT >= 0 && t - e.litT > 3) { e.want = false; COMB.set(0, i + 1); }
}

AV N1A{"TURB ENG N1", "percent"};
struct EngCont { double out = -1, hold = 0, t0 = -9, tl = -9, tlog = -9; };
EngCont gN1C[3], gN2C[3];

// ---- fuel tanks (m_fuel[0..5] kg <-> MSFS legacy tanks, gallons at 6.7 lb) ------------------------------------
const double KG_PER_GAL = 6.7 * 0.45359237;
AV TANK[6] = {{"FUEL TANK CENTER QUANTITY", "gallons"}, {"FUEL TANK CENTER2 QUANTITY", "gallons"}, {"FUEL TANK RIGHT MAIN QUANTITY", "gallons"},
              {"FUEL TANK LEFT MAIN QUANTITY", "gallons"}, {"FUEL TANK RIGHT AUX QUANTITY", "gallons"}, {"FUEL TANK LEFT AUX QUANTITY", "gallons"}};
Sent gTankSent;
double f_fuel_tanks(int i) { return (i >= 0 && i < 6) ? TANK[i].get() * KG_PER_GAL : 0; }
void f_fuel_tanks_set(int i, double v) { if (i >= 0 && i < 6) { double g = std::fmax(0, v) / KG_PER_GAL; if (!gTankSent.same(i, g)) TANK[i].set(g); } }
double f_fuel_tank_1(int) { return f_fuel_tanks(0); }
double f_fuel_tank_2(int) { return f_fuel_tanks(1); }
double f_fuel_tank_3(int) { return f_fuel_tanks(2); }
void f_fuel_tank_1_set(int, double v) { f_fuel_tanks_set(0, v); }
void f_fuel_tank_2_set(int, double v) { f_fuel_tanks_set(1, v); }
void f_fuel_tank_3_set(int, double v) { f_fuel_tanks_set(2, v); }
double f_fuel_total(int) { double t = 0; for (auto &k : TANK) t += k.get(); return t * KG_PER_GAL; }

// ---- payload stations (flight_model.cfg station_load.0..8 = m_stations[0..8], kg <-> lb) -----------------------------
const double LB = 0.45359237;
const double CAP[9] = {3968, 3748, 705, 1984, 1940, 5379, 5820, 5115, 1411};
AV STATION{"PAYLOAD STATION WEIGHT", "pounds"};
Sent gStaSent;
double f_stations(int i) { return (i >= 0 && i < 9) ? STATION.get(i + 1) * LB : 0; }
void f_stations_set(int i, double v) { if (i >= 0 && i < 9) { double lb = std::fmax(0, v) / LB; if (!gStaSent.same(i, lb)) STATION.set(lb, i + 1); } }
double f_payload(int) { double t = 0; for (int i = 1; i <= 9; i++) t += STATION.get(i); return t * LB; }
void f_payload_set(int, double v) {   // m_fixed is spread over the stations by capacity
  double tot = 0; for (double c : CAP) tot += c;
  for (int i = 0; i < 9; i++) { double lb = std::fmax(0, v) / LB * CAP[i] / tot; if (!gStaSent.same(i, lb)) STATION.set(lb, i + 1); }
}
AV CGP{"CG PERCENT", "percent"};

// ---- gear: landing_gears owns acf_gear_deploy; its motion drives the MSFS handle; MSFS gear keys -> commands ---
AV GEARP[3] = {{"GEAR CENTER POSITION", "percent"}, {"GEAR LEFT POSITION", "percent"}, {"GEAR RIGHT POSITION", "percent"}};
AV GEAR_HANDLE{"GEAR HANDLE POSITION", "bool"}, ON_GND{"GEAR IS ON GROUND", "bool"}, STEER{"STEER INPUT CONTROL", "percent over 100"};
struct Gear { double v[3] = {1, 1, 1}; bool set = false; double prev = -1; int want = -1; double t = -9; int req = 0; } GR;
double f_gear_deploy(int i) { if (i < 0 || i > 2) return 0; return GR.set ? GR.v[i] : GEARP[i].get() / 100; }
void f_gear_deploy_set(int i, double v) { if (i >= 0 && i < 3) { GR.v[i] = v; GR.set = true; } }
double f_steer(int i) { return i != 0 ? 0 : STEER.get() * 63; }
void f_steer_set(int, double) {}   // MSFS steers itself
AV NW_MAX{"NOSEWHEEL MAX STEERING ANGLE", "degrees"}, PUSHBACK{"PUSHBACK STATE", "enum"};
double gNwLimit = 63; Sent sNwLimit;
double f_nws_limit(int) { return gNwLimit; }
void f_nws_limit_set(int, double v) {
  gNwLimit = v;
  if (PUSHBACK.get() < 3) v = 63;
  v = std::floor(v * 10 + 0.5) / 10;
  if (sNwLimit.same(0, v)) return;
  NW_MAX.set(v);
  kev("NOSE_WHEEL_STEERING_LIMIT_SET", std::floor(v / 180 * 16383 + 0.5));
}

// ---- flaps / slats / stab: MSFS handle index 0 clean, 1 slats, 2 = 15, 3 = 28, 4 = 36, 5 = 45 --------------------------
AV FLAP_IDX{"FLAPS HANDLE INDEX", "number"}, FLAP_L{"TRAILING EDGE FLAPS LEFT ANGLE", "degrees"}, FLAP_R{"TRAILING EDGE FLAPS RIGHT ANGLE", "degrees"};
AV SLATP{"LEADING EDGE FLAPS LEFT PERCENT", "percent"};
struct Fl { double l = 0, r = 0, slats = 0; int idx = -1; double req = 0; int seen = -1; } FL;
Sent gFlapSent;
void push_flaps() {
  double d = std::fmax(FL.l, FL.r);
  int idx = d < 7.5 ? (FL.slats > 0.5 ? 1 : 0) : d < 21.5 ? 2 : d < 32 ? 3 : d < 40.5 ? 4 : 5;
  FL.idx = idx;
  if (!gFlapSent.same(0, idx)) FLAP_IDX.set(idx);
}
double f_flaps_req(int) {   // a handle change the core did not write (K:FLAPS_INCR/DECR, keys, hardware) steps one detent
  int idx = (int)std::floor(FLAP_IDX.get() + 0.5);
  if (FL.seen < 0 && run_time() < 1.0) return FL.req;   // no sim data yet
  if (FL.seen < 0) {   // exe (re)start: adopt the lever from the flaps already out (in-flight restart must not retract them)
    static const double kReq[6] = {0, 0, 0.25, 0.5, 0.75, 1};
    if (idx >= 0 && idx <= 5) FL.req = kReq[idx];
    FL.idx = idx;
    if (FL.req > 0) log("flaps: start with handle index %d -> lever ratio %.2f", idx, FL.req);
  }
  if (FL.seen >= 0 && idx != FL.seen && idx != FL.idx) {
    int dir = idx > (FL.idx >= 0 ? FL.idx : FL.seen) ? 1 : -1;
    FL.req = clampd(std::floor(FL.req * 4 + 0.5) / 4 + dir * 0.25, 0, 1);
    if (FL.idx >= 0) { gFlapSent.forget(0); gFlapSent.same(0, FL.idx); FLAP_IDX.set(FL.idx); }
  }
  FL.seen = idx;
  return FL.req;
}
void f_flaps_req_set(int, double v) { FL.req = clampd(v, 0, 1); }
double f_flap_deg_l(int) { return FLAP_L.get(); }
double f_flap_deg_r(int) { return FLAP_R.get(); }
void f_flap_deg_l_set(int, double v) { FL.l = v; push_flaps(); }
void f_flap_deg_r_set(int, double v) { FL.r = v; push_flaps(); }
void f_flap2_set(int, double) {}
static bool gSlatsOwn = false;
double f_slats(int) { return gSlatsOwn ? FL.slats : SLATP.get() / 100; }
void f_slats_set(int, double v) { FL.slats = v; gSlatsOwn = true; push_flaps(); }
// the movable stabiliser is driven through elevator_trim (ratio 1 = MSFS nose-up limit 13 deg, down limit 3 deg)
const double TRIM_UP = 13, TRIM_DN = 3;
AV ETRIM{"ELEVATOR TRIM POSITION", "degrees"};
Sent gTrimSent;
double f_elev_trim(int) { return ETRIM.get() / TRIM_UP; }
void f_elev_trim_set(int, double v) { double d = clampd(v, -TRIM_DN / TRIM_UP, 1) * TRIM_UP; if (!gTrimSent.same(0, d)) ETRIM.set(d); }
double f_stab(int) { return -ETRIM.get(); }
void f_stab_set(int, double v) { if (!gTrimSent.same(0, -v)) ETRIM.set(-v); }

// ---- landing lights: switch[4]/[5] -> LIGHT LANDING, [6]/[7] -> TAXI:1, [8]/[9] -> TAXI:2 ---------------------------------
double gLL[16];
Sent gLLSent;
AV LT_LAND{"LIGHT LANDING", "bool"}, LT_TAXI{"LIGHT TAXI", "bool"};
static void ll_push() {
  auto on = [](int a, int b) { return (gLL[a] > 0.5 || gLL[b] > 0.5) ? 1.0 : 0.0; };
  double l = on(4, 5), t1 = on(6, 7), t2 = on(8, 9);
  static int n;
  if (++n % 120 == 0) {
    if ((LT_LAND.get() > 0.5 ? 1.0 : 0.0) != l) gLLSent.forget(0);
    if ((LT_TAXI.get(1) > 0.5 ? 1.0 : 0.0) != t1) gLLSent.forget(1);
    if ((LT_TAXI.get(2) > 0.5 ? 1.0 : 0.0) != t2) gLLSent.forget(2);
  }
  if (!gLLSent.same(0, l)) kev("LANDING_LIGHTS_SET", l);
  if (!gLLSent.same(1, t1)) kev2("TAXI_LIGHTS_SET", t1, 1);
  if (!gLLSent.same(2, t2)) kev2("TAXI_LIGHTS_SET", t2, 2);
}
double f_landing_lights(int i) { if (i == 4) ll_push(); return (i >= 0 && i < 16) ? gLL[i] : 0; }
void f_landing_lights_set(int i, double v) {
  if (i < 0 || i > 15) return;
  gLL[i] = v;
  ll_push();
}

double gGL[16];
Sent gGLSent;
AV LT_LOGO{"LIGHT LOGO", "bool"}, LT_WING{"LIGHT WING", "bool"};
static void gl_push() {
  double logo = gGL[0] > 0.5 ? 1.0 : 0.0, wing = (gGL[1] > 0.5 || gGL[2] > 0.5) ? 1.0 : 0.0;
  static int n;
  if (++n % 120 == 0) {
    if ((LT_LOGO.get() > 0.5 ? 1.0 : 0.0) != logo) gGLSent.forget(0);
    if ((LT_WING.get() > 0.5 ? 1.0 : 0.0) != wing) gGLSent.forget(1);
  }
  if (!gGLSent.same(0, logo)) kev("LOGO_LIGHTS_SET", logo);
  if (!gGLSent.same(1, wing)) kev("WING_LIGHTS_SET", wing);
}
double f_generic_lights(int i) { return (i >= 0 && i < 16) ? gGL[i] : 0; }
void f_generic_lights_set(int i, double v) {
  if (i < 0 || i > 15) return;
  gGL[i] = v;
  gl_push();
}

// ---- TCAS targets (index 0 = own aircraft, 1..19 traffic; local frame; ele m MSL; vs fpm) ------------------------------
struct Tc { int n = 0; double x[20], y[20], z[20], el[20], vs[20]; } TC;
double tc_get(const double *a, int i) { return (i >= 0 && i < TC.n) ? a[i] : 0; }
double f_tcas_x(int i) { return tc_get(TC.x, i); }
double f_tcas_y(int i) { return tc_get(TC.y, i); }
double f_tcas_z(int i) { return tc_get(TC.z, i); }
double f_tcas_vs(int i) { return tc_get(TC.vs, i); }
double f_tcas_threat(int i) { return (i >= 1 && i < TC.n) ? 1 : 0; }

AV COMPR{"CONTACT POINT COMPRESSION", "percent over 100"};
// brake pedals (joystick axes 6 / 7) and the brake system (anti-skid / parking / auto) -> MSFS brake axes
AV BRK_L{"BRAKE LEFT POSITION", "percent over 100"}, BRK_R{"BRAKE RIGHT POSITION", "percent over 100"};
AV BRAKE_PARK{"BRAKE PARKING POSITION", "bool"};
double gBrkAdd[2] = {0, 0};
Sent gBrkSent;
double gPedal[2] = {0, 0}, gBrkSentT[2] = {-10, -10}, gKeyBrkT[2] = {-10, -10}, gBrkSentAx[2] = {-99999, -99999};
double pedal(int s) { return run_time() - gKeyBrkT[s] < 0.25 ? 1.0 : gPedal[s]; }
double f_brake_add_l(int) { return gBrkAdd[0]; }
double f_brake_add_r(int) { return gBrkAdd[1]; }
void brake_add(int s, double v) {
  gBrkAdd[s] = clampd(v, 0, 1);
  static const double K24 = [] { const char *e = getenv("DH8_BRK_K"); return e ? atof(e) : 0.17; }();
  static const double K20 = [] { const char *e = getenv("DH8_BRK_K20"); return e ? atof(e) : 0.18; }();
  const double K = !strcmp(sim_label(), "MSFS 2020") ? K20 : K24;
  double ax = std::floor(gBrkAdd[s] * K * 32767 - 16383 + 0.5);   // AXIS_*_BRAKE_SET: -16383 released .. 16384 full
  if (!gBrkSent.same(s, ax)) { kev(s ? "AXIS_RIGHT_BRAKE_SET" : "AXIS_LEFT_BRAKE_SET", ax); gBrkSentT[s] = run_time(); gBrkSentAx[s] = ax; }
}
void f_brake_add_l_set(int, double v) { brake_add(0, v); }
void f_brake_add_r_set(int, double v) { brake_add(1, v); }
double f_gear_handle(int) { return GEAR_HANDLE.get(); }
void f_gear_handle_set(int, double v) { double h = v > 0.5 ? 1 : 0; if (GEAR_HANDLE.get() != h) kev("GEAR_SET", h); }
bool gCut[3] = {false, false, false};
bool gLit[3] = {false, false, false};

struct Reg {
  Reg() {

    sim_fn("brake_add_l", f_brake_add_l, f_brake_add_l_set); sim_fn("brake_add_r", f_brake_add_r, f_brake_add_r_set);
    sim_fn("gear_handle", f_gear_handle, f_gear_handle_set);

    sim_fn("run_time", f_run_time); sim_fn("ping_pong_2", f_ping_pong_2); sim_fn("sin_wave_2", f_sin_wave_2);
    sim_fn("zulu_sec", f_zulu_sec); sim_fn("zulu_hours", f_zulu_hours);
    sim_fn("zulu_minutes", f_zulu_minutes); sim_fn("zulu_seconds", f_zulu_seconds); sim_fn("date_days", f_date_days); sim_fn("date_year", f_date_year);

    sim_fn("hpath", f_hpath);
    sim_fn("wind_dir_mag", f_wind_dir_mag);
    sim_fn("sun_pitch", f_sun_pitch);

    sim_fn("nav_bearing_1", f_nav_bearing_1); sim_fn("nav_bearing_2", f_nav_bearing_2);

    sim_fn("xpdr_mode", f_xpdr_get, f_xpdr_set);
    sim_fn("throttle_hw", f_throttle_hw, f_throttle_hw_set); sim_fn("throttle_all", f_throttle_all, f_throttle_all_set);
    sim_fn("throttle", f_throttle, f_throttle_set); sim_fn("rev_deploy", f_rev_deploy, f_rev_deploy_set);
    sim_fn("apu_switch", f_apu_switch_get, f_apu_switch_set);
    sim_fn("battery", f_battery_get, f_battery_set);
    sim_fn("eng_running", f_eng_running, f_eng_running_set);
    sim_fn("fuel_tanks", f_fuel_tanks, f_fuel_tanks_set); sim_fn("fuel_total", f_fuel_total);
    sim_fn("fuel_tank_1", f_fuel_tank_1, f_fuel_tank_1_set); sim_fn("fuel_tank_2", f_fuel_tank_2, f_fuel_tank_2_set);
    sim_fn("fuel_tank_3", f_fuel_tank_3, f_fuel_tank_3_set);
    sim_fn("stations", f_stations, f_stations_set); sim_fn("payload", f_payload, f_payload_set);

    sim_fn("gear_deploy", f_gear_deploy, f_gear_deploy_set); sim_fn("steer", f_steer, f_steer_set); sim_fn("nws_limit", f_nws_limit, f_nws_limit_set);
    sim_fn("com1_mhz", f_com1_mhz, f_com1_mhz_set); sim_fn("com1_khz", f_com1_khz, f_com1_khz_set);
    sim_fn("com2_mhz", f_com2_mhz, f_com2_mhz_set); sim_fn("com2_khz", f_com2_khz, f_com2_khz_set);
    sim_fn("com1s_mhz", f_com1s_mhz, f_com1s_mhz_set); sim_fn("com1s_khz", f_com1s_khz, f_com1s_khz_set);
    sim_fn("com2s_mhz", f_com2s_mhz, f_com2s_mhz_set); sim_fn("com2s_khz", f_com2s_khz, f_com2s_khz_set);
    sim_fn("flaps_req", f_flaps_req, f_flaps_req_set);
    sim_fn("flap_deg_l", f_flap_deg_l, f_flap_deg_l_set); sim_fn("flap_deg_r", f_flap_deg_r, f_flap_deg_r_set);
    sim_fn("flap2_deg_l", f_flap_deg_l, f_flap2_set); sim_fn("flap2_deg_r", f_flap_deg_r, f_flap2_set);
    sim_fn("slats", f_slats, f_slats_set); sim_fn("elev_trim", f_elev_trim, f_elev_trim_set); sim_fn("stab", f_stab, f_stab_set);
    sim_fn("landing_lights", f_landing_lights, f_landing_lights_set);
    sim_fn("generic_lights", f_generic_lights, f_generic_lights_set);
    sim_fn("tcas_x", f_tcas_x); sim_fn("tcas_y", f_tcas_y); sim_fn("tcas_z", f_tcas_z);
    sim_fn("tcas_vs", f_tcas_vs); sim_fn("tcas_threat", f_tcas_threat);
  }
} gReg;

}  // namespace

// ---- platform inputs --------------------------------------------------------------------------------------------------
void hw_throttle(int e, double v) {
  static double lastLog = -100, lastV = -1;
  double t = run_time();
  if (std::fabs(v - lastV) > 0.02 && t - lastLog > 1) { lastLog = t; lastV = v; log("hw throttle: engine %d -> %.3f", e + 1, v); }
  for (int i = 0; i < 3; i++) if (e < 0 || e == i) { gHW[i] = clampd(v, 0, 1); gThrSent.forget(i); }
}
void hw_brake(int s, double v) {
  const double sv = v * 32768.0 - 16384.0;
  { static double lt = -10, lv = -9; double t = run_time(); if (std::fabs(v - lv) > 0.05 && t - lt > 0.5) { lt = t; lv = v; log("hw brake: side %d -> %.3f (sent %.0f %.1f s ago)", s, v, gBrkSentAx[s < 0 ? 0 : s], t - gBrkSentT[s < 0 ? 0 : s]); } }
  for (int i = 0; i < 2; i++) if (s < 0 || s == i) {
    if (std::fabs(sv - gBrkSentAx[i]) <= 2 && run_time() - gBrkSentT[i] < 2) continue;
    gPedal[i] = clampd(v, 0, 1);
  }
}
void hw_brake_key(int s) { double t = run_time(); for (int i = 0; i < 2; i++) if (s < 0 || s == i) gKeyBrkT[i] = t; }
// dh8d (dh8d-fs/airframe.cpp): the pedal the pilot holds, and our own AXIS_*_BRAKE_SET marked for the echo guard
double hw_pedal(int s) { return s == 0 || s == 1 ? pedal(s) : 0; }
void hw_brake_mark(int s, double ax) { if (s == 0 || s == 1) { gBrkSentT[s] = run_time(); gBrkSentAx[s] = ax; } }
void hw_park(int v) {   // -1 toggle, else set: the module's parking lever (brake_system park_toggle), not MSFS's own
  bool on = get(D_controll_parking_brake) > 0.5;
  log("hw park: key %d, lever %d%s", v, (int)on, (v < 0 || (v != 0) != on) ? " -> toggle" : "");
  if (v < 0 || (v != 0) != on) run_sim_command("sim/flight_controls/brakes_toggle_max", BEGIN);
}
static bool gThrKey = false;
void hw_throttle_key(int e, double v) { hw_throttle(e, v); gThrKey = true; }
static double gStepT = -1;
void hw_throttle_step(int e, double d) {
  const double now = run_time();
  const bool fresh = gStepT < 0 || now - gStepT > 0.75;
  gStepT = now;
  if (e < 0 && gRev) {   // reversed: the lever is the reverse amount (more reverse = DECR)
    if (d > 0 && gHW[0] <= 0.001 && gHW[2] <= 0.001) {
      if (fresh) rev_set(false, "throttle increase at reverse idle");
      gThrKey = true; return;
    }
    hw_throttle_key(0, gHW[0] - d); hw_throttle_key(2, gHW[2] - d);
    return;
  }
  if (e < 0 && d < 0 && gHW[0] <= 0.001 && gHW[1] <= 0.001 && gHW[2] <= 0.001) {
    if (fresh) rev_set(true, "throttle decrease at idle");
    gThrKey = true; return;
  }
  for (int i = 0; i < 3; i++) if (e < 0 || e == i) hw_throttle_key(i, gHW[i] + d);
}
// MSFS reverse keys: -1 toggle, 0 stow, 1 deploy, 2 hold (deployed: one more reverse step)
void hw_reverse(int v) {
  if (v == 2 && gRev) { hw_throttle_step(-1, -0.05); return; }
  rev_set(v < 0 ? !gRev : v != 0, v < 0 ? "reverse toggle key" : v == 0 ? "reverse off key" : "reverse key");
  gThrKey = true;
}
void hw_throttle_cut() { rev_set(false, "throttle cut"); hw_throttle_key(-1, 0); }
void hw_gear(int req) { GR.req = req; }
void tcas_traffic(const Traffic *t, int n) {
  double ox, oz, oalt = ALT.get();
  world_to_local(LAT.get(), LON.get(), ox, oz);
  TC.x[0] = ox; TC.y[0] = oalt; TC.z[0] = oz; TC.el[0] = oalt; TC.vs[0] = VS_FPM.get();
  int k = 1;
  for (int i = 0; i < n && k < 20; i++) {
    double x, z;
    world_to_local(t[i].lat, t[i].lon, x, z);
    if ((x - ox) * (x - ox) + (z - oz) * (z - oz) < 2500 && std::fabs(t[i].alt_m - oalt) < 30) continue;   // own aircraft
    TC.x[k] = x; TC.y[k] = t[i].alt_m; TC.z[k] = z; TC.el[k] = t[i].alt_m; TC.vs[k] = t[i].vs_fpm; k++;
  }
  TC.n = k;
}
void sim_frame_end() { }

}  // namespace dh8
