#include "dh8d.h"
#include "keep.h"
#include "rec.h"
#include "sys.h"
#include "walk.h"
#include "efb/efb.h"
#include "../core/core_int.h"
#include <cmath>
#include <cstdio>

namespace dh8d {
namespace walk {

static const char *const kKey[N] = {"INT_L", "INT_R", "PIT_L", "PIT_R", "AOA_L", "AOA_R"};
static const char *const kName[N] = {"Engine 1 intake", "Engine 2 intake", "Left pitot probe", "Right pitot probe", "Left stall vane", "Right stall vane"};
static bool fit[N];
static const int kDoor = N + 2 + DR_N - DR_NOSE_LU;      // click codes after the nose compartments: kDoor + number of the door
static int lv_on[N], lv_click = -1, lv_n = -1;
static AV a_gnd{"SIM ON GROUND", "bool", 0}, a_gs{"GROUND VELOCITY", "knots", 0}, a_wv{"AMBIENT WIND VELOCITY", "knots", 0}, a_wd{"AMBIENT WIND DIRECTION", "degrees", 0},
    a_hdg{"PLANE HEADING DEGREES TRUE", "degrees", 0}, a_vz{"VELOCITY BODY Z", "feet per second", 0}, a_vx{"VELOCITY BODY X", "feet per second", 0};

const char *name(int i) { return i >= 0 && i < N ? kName[i] : ""; }
bool on(int i) { return i >= 0 && i < N && fit[i]; }
int fitted() { int n = 0; for (bool f : fit) n += f; return n; }
static bool turning(int i) { const int e = i & 1; return S.en.running[e] || S.en.starting[e] || S.en.np[e] > 30; }
const char *set(int i, bool f) {
  if (i < 0 || i >= N || fit[i] == f) return nullptr;
  if (a_gnd.get() < 0.5 || a_gs.get() >= 2) return "only on the ground, stopped";
  if (i <= INT_R && turning(i)) return "the engine is turning";
  fit[i] = f;
  return nullptr;
}
#ifdef DH8_MSFS2020
static bool on_foot() { return false; }
static void seat_move(int) {}
static void seat_tick(double) {}
#else
// the seat of the simulator acts on two switches, and acts again for as long as one stays on: both go off as soon as the pilot has moved
static AV a_seated{"USER INPUT ENABLED", "bool", 0};
static int seat_dir = 0; static double seat_t = 0;
static bool on_foot() { return a_gnd.get() > 0.5 && a_gs.get() < 2 && a_seated.get() < 0.5; }
static void seat_move(int dir) { dh8::plat::calc(dir > 0 ? "0 (>L:1:EXIT_AIRCRAFT, bool) 1 (>L:1:ENTER_AIRCRAFT, bool)" : "0 (>L:1:ENTER_AIRCRAFT, bool) 1 (>L:1:EXIT_AIRCRAFT, bool)"); seat_dir = dir; seat_t = 0; }
static void seat_tick(double t) {
  if (!seat_dir) return;
  seat_t += t;
  if (seat_t < 0.5 || (on_foot() != (seat_dir < 0) && seat_t < 6)) return;
  dh8::plat::calc("0 (>L:1:EXIT_AIRCRAFT, bool) 0 (>L:1:ENTER_AIRCRAFT, bool)"); seat_dir = 0;
}
#endif
const char *get_out() {
#ifdef DH8_MSFS2020
  return "not in this simulator";
#else
  if (a_gnd.get() < 0.5 || a_gs.get() >= 2) return "only on the ground, stopped";
  seat_move(-1);
  return nullptr;
#endif
}
const char *set_all(bool f) { const char *why = nullptr; for (int i = 0; i < N; i++) if (const char *w = set(i, f)) why = w; return why; }
void clear() { for (bool &f : fit) f = false; }
void cold_covers(bool yes) {
  efb::SET.covers = yes ? 1 : 0;
  if (!turning(0) && !turning(1) && !S.el.dc_any() && !efb::state_busy()) set_all(yes);
}

// ------------------------------------------------------------------------------------------------ cloth in the wind
// Model axes: x left, y up, z forward; metres, seconds.
struct V3 { double x, y, z; };
static V3 operator+(V3 a, V3 b) { return {a.x + b.x, a.y + b.y, a.z + b.z}; }
static V3 operator-(V3 a, V3 b) { return {a.x - b.x, a.y - b.y, a.z - b.z}; }
static V3 operator*(V3 a, double k) { return {a.x * k, a.y * k, a.z * k}; }
static double dot(V3 a, V3 b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
static double len(V3 a) { return std::sqrt(dot(a, a)); }
static V3 unit(V3 a) { const double l = len(a); return l > 1e-9 ? a * (1 / l) : V3{0, -1, 0}; }
static V3 cross(V3 a, V3 b) { return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x}; }

static const double kLen = 0.45, kG = 9.81, kDrag = 1.47;      // streamer: distance of its middle from the knot; gravity; drag per mass of the ribbon (1/m), estimate
static const double kDeg = 57.29577951308232, kMaxWind = 35;   // m/s: nothing moves faster above it
static const V3 kFace[2] = {{0.862, 0.327, 0.386}, {0.995, -0.088, 0.05}};      // skin at the knot, left side: pitot probe, vane
enum { Y, L, T, B1, B5 = B1 + 4, W, NV };
static const char *const kVar[NV] = {"Y", "L", "T", "B1", "B2", "B3", "B4", "B5", "W"};
struct Cloth { V3 d, v, f; double psi, ph, ph2, tw, pv, out[NV]; int id[NV]; bool live; };
static Cloth C[N];
static double gust = 0, veer = 0, fps_dt = 1 / 30.0;
static unsigned seed = 20270101;
static double rnd() { seed = seed * 1664525u + 1013904223u; return (double)(seed >> 8) / 8388608.0 - 1; }        // -1..1
static double noise(double v, double tau, double sig, double t) { const double k = std::exp(-t / tau); return v * k + sig * std::sqrt(3 * (1 - k * k)) * rnd(); }
static bool hangs(int i) { return i <= INT_R; }                     // the streamer of a propeller tie hangs free from the webbing, no skin behind it
static V3 face(int i) { if (hangs(i)) return {0, 0, 1}; const V3 n = unit(kFace[(i - PIT_L) >> 1]); return {i & 1 ? -n.x : n.x, n.y, n.z}; }

// air past the aircraft
static V3 air(double t) {
  const double kt = a_wv.get() * 0.514444;
  gust = noise(gust, 2.2, 0.17, t); veer = noise(veer, 4.0, 8, t);
  const double v = std::fmax(0, kt * (1 + clamp(gust, -0.45, 0.6))), a = (a_wd.get() + clamp(veer, -20, 20) - a_hdg.get()) / kDeg;
  V3 u{v * std::sin(a), 0, -v * std::cos(a)};
  u.z -= a_vz.get() * 0.3048; u.x += a_vx.get() * 0.3048;
  const double m = len(u);
  return m > kMaxWind ? u * (kMaxWind / m) : u;
}

static void streamer(int i, V3 u, double t) {
  Cloth &c = C[i];
  const V3 n = face(i);
  const bool free_ = hangs(i);
  const double lee = free_ ? 0 : clamp(dot(u, n) / std::fmax(len(u), 0.1), 0, 1);
  u = u * (1 - 0.5 * lee);                                     // sheltered by the aircraft
  const double U = len(u);
  if (!c.live) { c.d = unit(V3{0, -1, 0} + n * 0.07); c.v = {0, 0, 0}; c.f = n; c.psi = std::atan2(n.x, n.z); c.ph = 6.28 * rnd(); c.ph2 = 6.28 * rnd(); }
  const int steps = (int)clamp(std::ceil(t / 0.006), 1, 20);
  const double h = t / steps;
  for (int s = 0; s < steps; s++) {
    V3 w = u;                                                                                             // along the skin the air goes with it, past the probe and not through
    if (!free_ && dot(u, n) < 0) { const double near = clamp(1 - (dot(c.d, n) - 0.06) / 0.3, 0, 1); w = u - n * (dot(u, n) * near); w.y *= 1 - 0.5 * near; }
    const V3 r = w - c.v, across = r - c.d * dot(r, c.d);
    const double k = kDrag * (1.1 * len(across) + 0.2 * len(r)), k2 = kDrag * 0.2 * len(r) + 0.9;       // 0.9 1/s: bending of the cloth and the cord
    c.v = (c.v + (V3{0, -kG, 0} + w * k) * h) * (1 / (1 + h * (k + k2 * 0.3)));
    V3 d = c.d * kLen + c.v * h;
    d = unit(d);
    const double eps = 0.06, in = dot(d, n);                                           // lies against the skin, does not go through it
    if (!free_ && in < eps) d = unit(d + n * (eps - in));
    c.v = (d - c.d) * (kLen / h);
    c.v = c.v - d * dot(c.v, d);
    c.d = d;
    c.f = c.f - d * dot(c.f, d); c.f = len(c.f) > 0.05 ? unit(c.f) : unit(cross(d, V3{0.3, 0.1, 1}));
    V3 g = n - d * dot(n, d); if (!free_ && len(g) > 0.1) { g = unit(g); c.f = unit(c.f + g * ((dot(g, c.f) < 0 ? -1.0 : 1.0) * 1.2 * h)); }     // comes to rest flat on the skin
  }
  const double th = std::acos(clamp(-c.d.y, -1, 1));
  if (std::hypot(c.d.x, c.d.z) > 0.01) c.psi = std::atan2(c.d.x, c.d.z);
  const V3 ex{std::cos(c.psi), 0, -std::sin(c.psi)}, ez{std::sin(c.psi) * std::cos(th), std::sin(th), std::cos(c.psi) * std::cos(th)};
  // flutter: a wave that runs down the ribbon and grows towards its end; quicker and wider with the wind
  const double hz = std::fmin(0.9 + 0.55 * U, std::fmin(8, 0.22 / fps_dt)), amp = 14 * clamp((U - 1.2) / 6, 0, 1) * (1 + 0.35 * clamp(gust * 4, -1, 1));
  c.ph += 6.2831853 * hz * t * (1 + 0.15 * rnd()); c.ph2 += 6.2831853 * hz * 0.37 * t;
  if (c.ph > 6283) c.ph -= 6283.1853; if (c.ph2 > 6283) c.ph2 -= 6283.1853;
  c.tw = noise(c.tw, 0.6, 1, t);
  const double tw = c.tw * 16 * clamp((U - 1) / 8, 0, 1), lag_ = clamp(dot(c.v, c.f) / kLen * 7, -12, 12);
  c.out[Y] = c.psi * kDeg;
  c.out[L] = clamp(th * kDeg, 0, 120);
  c.out[T] = std::remainder(std::atan2(dot(c.f, ex), dot(c.f, ez)) * kDeg + tw, 360);
  const double calm = free_ ? 0 : clamp(1 - (dot(c.d, n) - 0.06) / 0.25, 0, 1);                                        // against the skin there is no room to flutter
  for (int k = 0; k < 5; k++) c.out[B1 + k] = clamp((amp * (1 - 0.65 * calm) * (0.45 + 0.17 * k) * (std::sin(c.ph - 0.96 * k) + 0.35 * std::sin(c.ph2 - 0.6 * k))) + lag_ * (0.5 + 0.12 * k), -48, 48);
  // the stiff end of a pitot sleeve, in front of the probe, gives way a little
  if (i == PIT_L || i == PIT_R) { c.pv = noise(c.pv, 0.35, 1, t); c.out[W] = clamp(7 * std::tanh(u.x / 9) + 3 * clamp(U / 8, 0, 1) * (0.6 * std::sin(c.ph * 0.5) + 0.5 * c.pv), -12, 12); }
}

static void init() {
  char b[48];
  for (int i = 0; i < N; i++) {
    std::snprintf(b, sizeof b, "DH8D_CVR_%s", kKey[i]); lv_on[i] = lv(b); lvs(lv_on[i], 0);
    for (int k = 0; k < NV; k++) { std::snprintf(b, sizeof b, "DH8D_CVR%d_%s", i, kVar[k]); C[i].id[k] = k <= B5 || i == PIT_L || i == PIT_R ? lv(b) : -1; }
    C[i].live = false; fit[i] = false;
  }
  lv_click = lv("DH8D_CVR_CLICK"); lv_n = lv("DH8D_CVR_N"); lvs(lv_click, 0);
}

// ------------------------------------------------------------------------------------------------ rules
static int eng_told = 0; static double t_hot[2] = {0, 0}; static bool roll_told = false, load_done = false, in_cold = false; static double load_t = 0, cold_t = -1;
static void fit_cold() { const int n = fitted(); if (!set_all(true) && fitted() > n) efb::toast(efb::T_INFO, "Covers and ties on: remove them before the start"); }
static void list(char *b, int n) { int k = 0; b[0] = 0; for (int i = 0; i < N && k < n; i++) if (fit[i]) k += std::snprintf(b + k, n - k, "%s%s", k ? ", " : "", kName[i]); }
static void update() {
  const double t = dt();
  // parked cold and dark when the aircraft loads (the simulator may also start a stand with the engines running: then the Cold & dark state, below)
  static int lv_sp = -1; if (lv_sp < 0) lv_sp = lv("DH8D_SPAWN");
  const int sp = load_done ? 0 : (int)std::lround(lvg(lv_sp));
  if (sp > 0) {
    load_t += t;
    if (sp > 2 || !efb::SET.covers || load_t > 90 || state_loading() || efb::state_busy()) load_done = true;
    else if (sp == 1 && !turning(0) && !turning(1)) { load_done = true; fit_cold(); }
  }
  // the Cold & dark state has been set: covers and ties as chosen for it, the ties as soon as the propellers stand still
  const bool busy = efb::state_busy();
  if (busy) { in_cold = efb::state_kind() == efb::ST_COLD; cold_t = -1; }
  else if (in_cold) { in_cold = false; int k = -1; const int r = efb::state_last(nullptr, &k); if (k == efb::ST_COLD && (r == 1 || r == 2)) cold_t = 0; }
  if (cold_t >= 0) {
    cold_t += t;
    if (!efb::SET.covers) { clear(); cold_t = -1; }
    else if (cold_t > 120 || S.en.starting[0] || S.en.starting[1]) cold_t = -1;
    else if (!turning(0) && !turning(1)) { cold_t = -1; fit_cold(); }
  }
  seat_tick(t);
  static int lv_airs = -1; if (lv_airs < 0) lv_airs = lv("DH8D_DOOR_P0");
  const int cl = (int)std::lround(lvg(lv_click));
  if (cl) {
    lvs(lv_click, 0);
    if (cl == N + 1) efb::chocks_set(!efb::chocks_on());
    else if (cl == N + 2) { if (on_foot() && lvg(lv_airs) > 0.9) seat_move(1); else efb::door_toggle(0); }     // on foot the open door leads to the seat
    else if (cl > N + 2 && cl <= N + 2 + DR_N - DR_NOSE_LU) efb::door_toggle(DR_NOSE_LU + cl - N - 3);              // nose compartments
    else if (cl > kDoor && cl <= kDoor + DR_SVC_AFT) efb::door_toggle(cl - kDoor);                                // the other doors, by their own number
    else if (cl > 0 && cl <= N) {
      const bool f = !fit[cl - 1]; const char *why = set(cl - 1, f);
      if (why) efb::toast(efb::T_WARN, "%s cover: %s", kName[cl - 1], why); else efb::toast(f ? efb::T_INFO : efb::T_OK, "%s cover%s %s", kName[cl - 1], cl - 1 <= INT_R ? " and propeller tie" : "", f ? "fitted" : "removed");
    }
  }
  const int nf = fitted();
  lvs(lv_n, nf);
  for (int i = 0; i < N; i++) lvs(lv_on[i], fit[i]);
  if (!nf) { for (Cloth &c : C) c.live = false; eng_told = 0; roll_told = false; t_hot[0] = t_hot[1] = 0; return; }
  for (int e = 0; e < 2; e++) {
    const bool st = S.en.starting[e] && engine(e);
    if (st && !(eng_told >> e & 1)) efb::toast(efb::T_WARN, "Engine %d does not light up: intake cover fitted", e + 1);
    eng_told = (eng_told & ~(1 << e)) | (st ? 1 << e : 0);
    t_hot[e] = pitot(e) && S.ic.pitot_on[e] ? t_hot[e] + t : 0;
    if (t_hot[e] > 20 && t_hot[e] - t <= 20) efb::toast(efb::T_WARN, "%s cover fitted with the pitot heat on", kName[PIT_L + e]);
  }
  if (S.gs > 3 && S.on_ground && !efb::TUG.state && !efb::gsx_pushing()) { if (!roll_told) { char b[200]; list(b, sizeof b); efb::toast(efb::T_WARN, "Covers still fitted: %s", b); roll_told = true; } }
  else if (S.gs < 1) roll_told = false;
  if (t <= 0) return;
  fps_dt += (clamp(t, 0.005, 0.2) - fps_dt) * 0.05;
  const double h = std::fmin(t, 0.12);
  const V3 u = air(h);
  for (int i = 0; i < N; i++) {
    if (!fit[i]) { C[i].live = false; continue; }
    streamer(i, u, h); C[i].live = true;
    for (int k = 0; k < NV; k++) if (C[i].id[k] >= 0) lvs(C[i].id[k], C[i].out[k]);
  }
}

// ---- state slots (keep.h)
DH8D_KEEP(walk) {
  if (k.gnd) { if (!k.save) { clear(); load_done = true; } KEEP(fit); }                     // a slot of an older version: no covers
  else if (!k.save) clear();
}
// ---- end of state slots

}  // namespace walk
}  // namespace dh8d

DH8D_SYSTEM(walkaround, ::dh8d::O_GEAR + 4, ::dh8d::walk::init, ::dh8d::walk::update)
