#include "thrcal.h"
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include "pwr.h"
#include "dh8d.h"
#include "../core/core_int.h"

namespace dh8d {
namespace thr {

const double kOut[T_N] = {PL_MAXREV, PL_DISC, PL_FI, 0.88, 1.0};   // 0.88 = the RATING notch (cockpit lever drag snap)
const Cal kDefault = {{0.0, 1.0 / 6, 1.0 / 3, 0.9, 1.0}, {0, 0, 0, 0, 0}, true};

static State S_ = {false, true, {kDefault, kDefault}};
State &st() { return S_; }

// increasing view of a calibration: an inverted axis (full forward below DISC) is mirrored
static bool inverted(const Cal &c) { return c.pt[T_FWD] < c.pt[T_DISC]; }
double map(const Cal &c, double r) {
  double p[T_N];
  const bool inv = inverted(c);
  for (int k = 0; k < T_N; k++) p[k] = inv ? -c.pt[k] : c.pt[k];
  if (inv) r = -r;
  const int k0 = c.rev ? T_AFT : T_DISC;
  if (r <= p[k0] + c.dz[k0]) return kOut[k0];
  for (int k = k0; k < T_FWD; k++) {
    const double a = p[k] + c.dz[k], b = p[k + 1] - c.dz[k + 1];
    if (r < b) return b - a > 1e-9 ? kOut[k] + (kOut[k + 1] - kOut[k]) * (r - a) / (b - a) : kOut[k + 1];
    if (r <= p[k + 1] + c.dz[k + 1]) return kOut[k + 1];
  }
  return kOut[T_FWD];
}
int zone_at(const Cal &c, double r) {
  const bool inv = inverted(c);
  for (int k = c.rev ? T_AFT : T_DISC; k < T_N; k++) {
    const double p = c.pt[k];
    if (std::fabs(r - p) <= c.dz[k] + 1e-9) return k;
    if (k == (c.rev ? T_AFT : T_DISC) && (inv ? r > p : r < p)) return k;   // beyond the aft end
    if (k == T_FWD && (inv ? r < p : r > p)) return k;                       // beyond the forward end
  }
  return -1;
}
bool valid(const Cal &c, const char **why) {
  static const char *const nm[T_N] = {"Full aft", "DISC", "FLT IDLE", "RATING", "Full forward"};
  static char b[120];
  const bool inv = inverted(c);
  const int k0 = c.rev ? T_AFT : T_DISC;
  for (int k = k0; k < T_N; k++) {
    if (!(c.pt[k] >= -1 && c.pt[k] <= 1) || !(c.dz[k] >= 0 && c.dz[k] <= DZ_MAX + 1e-9)) {
      std::snprintf(b, sizeof b, "%s: point or dead zone out of range", nm[k]); if (why) *why = b; return false;
    }
  }
  for (int k = k0; k < T_FWD; k++) {
    const double lo = inv ? -c.pt[k] : c.pt[k], hi = inv ? -c.pt[k + 1] : c.pt[k + 1];
    const double span = (hi - c.dz[k + 1]) - (lo + c.dz[k]);
    if (k == T_AFT && std::fabs(hi - lo) < 0.01) {   // no reverse range on this axis (idle stop = its end)
      if (why) *why = "Full aft and DISC read the same: switch \"Reverse range on the axis\" off if the lever has none";
      return false;
    }
    if (span < SPAN_MIN) {
      std::snprintf(b, sizeof b, "%s and %s overlap: capture them again or make their dead zones smaller", nm[k], nm[k + 1]);
      if (why) *why = b;
      return false;
    }
  }
  if (why) *why = nullptr;
  return true;
}

// ---- live hardware ------------------------------------------------------------------------------------------------------------
static double g_raw[2] = {0, 0}, g_raw_t[2] = {-1e9, -1e9}, g_seen_t = -1e9;
static bool g_has[2] = {false, false}, g_wide[2] = {false, false}, g_new[2] = {false, false}, g_test = false;
static int g_events = 0;
static bool g_pick[2] = {false, false};
static int g_pick_side[2] = {0, 0};
static double g_last_w[2] = {-9, -9};
static bool g_rev[2] = {false, false};   // MSFS 2020: reverse toggled on by a key (the axis then sets the reverse range)

bool seen(int i) { return (i == 0 || i == 1) && g_has[i]; }
double raw(int i) { return seen(i) ? g_raw[i] : 0; }
bool wide(int i) { return seen(i) && g_wide[i]; }
double raw_age(int i) { return i == 0 || i == 1 ? now() - g_raw_t[i] : 1e9; }
int events() { return g_events; }
bool picking(int i) { return (i == 0 || i == 1) && S_.on && g_pick[i]; }
void app_seen() { g_seen_t = now(); }
static bool app_shown() { return now() - g_seen_t < 1.5; }
void test_set(bool on) { g_test = on && S.on_ground; }
bool test_on() { if (g_test && (!app_shown() || !S.on_ground)) g_test = false; return g_test; }
int watch_mode() {
#ifdef DH8_MSFS2020
  return 2;   // the MSFS 2020 throttle is the FADEC actuator - no hardware input may reach it
#endif
  if (S_.on || test_on()) return 2;
  return app_shown() ? 1 : 0;
}
void axis(int lever, double r) {
  r = clamp(r, -1, 1);
  for (int i = 0; i < 2; i++) if (lever < 0 || lever == i) { g_raw[i] = r; g_raw_t[i] = now(); g_has[i] = g_new[i] = true; if (r < -0.001) g_wide[i] = true; }
  if (++g_events <= 3 || g_events % 500 == 0) dh8::log("dh8d: throttle axis %d raw %.3f (calibration %s, event %d)", lever, r, S_.on ? "on" : "off", g_events);
}

const Cal &cal_of(int i) { return S_.cal[S_.link || i < 0 || i > 1 ? 0 : i]; }
void defaults() { S_.on = false; S_.link = true; S_.cal[0] = S_.cal[1] = kDefault; g_pick[0] = g_pick[1] = false; }
void apply(const Cal &c1, const Cal &c2, bool link, bool on) {
  const bool was = S_.on;
  S_.cal[0] = c1; S_.cal[1] = link ? c1 : c2; S_.link = link; S_.on = on;
  // pick-up: with an engine running or in the air a changed mapping must not move a lever by itself
  const bool live = S.en.running[0] || S.en.running[1] || !S.on_ground;
  for (int i = 0; i < 2; i++) { g_pick[i] = on && live; g_pick_side[i] = 0; g_last_w[i] = -9; }
  dh8::log("dh8d: throttle calibration %s%s (%s)", on ? "applied" : "off", on && live ? ", pick-up armed" : "", link ? "levers linked" : "levers separate");
  (void)was;
}

// ---- writes: the fadec.cpp pl_write channel without its own-write stamp ------------------------------------------------------
static void lever_write(int i, double v) {
  static int lv_pas = lv("DH8D_ENG_MSFS_NATIVE");   // 2 = hands off the MSFS engine (sim test), as pl_write
  if (lvg(lv_pas) > 1.5) return;
  pl_set(i, v);   // MSFS 2024: THROTTLEn_SET / reverse A:var; MSFS 2020: L:DH8D_PL_LEVERn
  g_last_w[i] = v;
}
// the fadec.cpp stops, applied before the write: control lock (taxi range only), FLT IDLE gate in flight
static double stops(double v) {
  if (on(GUST_LOCK) && v > PL_GUST) v = PL_GUST;
  if (!S.on_ground && !PW.fi_bounce && v < PL_FI) v = PL_FI;
  return clamp(v, PL_MAXREV, 1.0);
}
bool rev_latched(int i) { return (i == 0 || i == 1) && g_rev[i]; }
// ---- MSFS 2020 throttle keys -----------------------------------------------------------------------------------
// positions as MSFS 2020 applied them to its throttle (0..1 = DISC .. full forward): _SET 0..16383, _10.._90, _FULL, _CUT
// (DISC; FLT IDLE in flight through the gate), _INCR / _DECR 0.02 (the cockpit wheel step), _SMALL 0.005; _DECR on the
// ground goes on below DISC into the reverse range (the F2-held MSFS behaviour). Reverse toggle / hold / set (ground only):
// the lever goes to DISC and an axis then sets DISC .. MAX REV (the MSFS "reverse" axis mode); off: DISC, and the axis has
// to come back to meet it (pick-up). The stops (control lock, FLT IDLE gate) apply as for the axes.
static int g_keys = 0;
bool key(const char *ev, double v) {
  int lev = -1;
  const char *p = ev;
  if (!std::strncmp(p, "SET_THROTTLE", 12) && (p[12] == '1' || p[12] == '2') && !std::strncmp(p + 13, "_REVERSE_THRUST_", 16)) {
    const int i = p[12] - '1';
    const bool on_ = !std::strcmp(p + 29, "ON");
    if (std::strcmp(p + 29, "ON") && std::strcmp(p + 29, "OFF")) return false;
    lev = i;
    if ((!on_ || S.on_ground) && on_ != g_rev[i]) { g_rev[i] = on_; lever_write(i, PL_DISC); g_pick[i] = !on_; g_pick_side[i] = 0; }
    if (++g_keys <= 20) dh8::log("dh8d: throttle key %s (lever %d reverse %d)", ev, lev + 1, g_rev[lev] ? 1 : 0);
    return true;
  }
  if (!std::strcmp(ev, "THROTTLE_REVERSE_THRUST_TOGGLE") || !std::strcmp(ev, "THROTTLE_REVERSE_THRUST_HOLD")) {
    const bool want = !std::strcmp(ev, "THROTTLE_REVERSE_THRUST_HOLD") ? v != 0 : !(g_rev[0] || g_rev[1]);
    for (int k = 0; k < 2; k++) {
      if (want && !S.on_ground) continue;
      if (want != g_rev[k]) { g_rev[k] = want; lever_write(k, PL_DISC); g_pick[k] = !want; g_pick_side[k] = 0; }
    }
    if (++g_keys <= 20) dh8::log("dh8d: throttle key %s %.0f (reverse %d/%d%s)", ev, v, g_rev[0] ? 1 : 0, g_rev[1] ? 1 : 0, want && !S.on_ground ? ", refused in flight" : "");
    return true;
  }
  if (!std::strcmp(ev, "INCREASE_THROTTLE")) ev = "THROTTLE_INCR";
  else if (!std::strcmp(ev, "DECREASE_THROTTLE")) ev = "THROTTLE_DECR";
  if (std::strncmp(ev, "THROTTLE", 8)) return false;
  p = ev + 8;
  if (*p == '1' || *p == '2') { lev = *p - '1'; p++; }
  if (*p++ != '_') return false;
  int kind = 0; double arg = 0;                       // 1 position, 2 step
  if (!std::strcmp(p, "SET")) { kind = 1; arg = clamp(v / 16383.0, 0, 1); }
  else if (!std::strcmp(p, "FULL")) { kind = 1; arg = 1; }
  else if (!std::strcmp(p, "CUT")) { kind = 1; arg = PL_DISC; }
  else if (!std::strcmp(p, "INCR")) { kind = 2; arg = 0.02; }
  else if (!std::strcmp(p, "DECR")) { kind = 2; arg = -0.02; }
  else if (!std::strcmp(p, "INCR_SMALL")) { kind = 2; arg = 0.005; }
  else if (!std::strcmp(p, "DECR_SMALL")) { kind = 2; arg = -0.005; }
  else if (lev < 0 && p[0] >= '1' && p[0] <= '9' && p[1] == '0' && !p[2]) { kind = 1; arg = (p[0] - '0') / 10.0; }
  if (!kind) return false;
  for (int k = 0; k < 2; k++) {
    if (lev >= 0 && k != lev) continue;
    const double cur = pl_get(k);
    double w;
    if (g_rev[k]) w = kind == 2 ? clamp(cur - arg, PL_MAXREV, PL_DISC) : PL_DISC + (PL_MAXREV - PL_DISC) * arg;   // reverse: + = more
    else if (kind == 1) w = arg;
    else w = cur + arg < PL_DISC && cur > PL_DISC + 1e-6 ? PL_DISC : cur + arg;   // _DECR stops at DISC once, then into reverse
    if (!S.on_ground && w < PL_FI) w = PL_FI;
    lever_write(k, stops(w));
    g_pick[k] = false;
  }
  if (++g_keys <= 20 || g_keys % 200 == 0) dh8::log("dh8d: throttle key %s %.0f -> PL %.3f / %.3f (key event %d)", ev, v, pl_get(0), pl_get(1), g_keys);
  return true;
}
static void update() {
#ifdef DH8_MSFS2020
  const bool live = !test_on();   // MSFS 2020: the module always maps the axes (identity without a calibration)
#else
  const bool live = S_.on && !test_on();
#endif
  if (!live) { g_new[0] = g_new[1] = false; return; }
  for (int i = 0; i < 2; i++) {
    if (!g_new[i]) continue;
    g_new[i] = false;
    const double fwd = clamp(g_raw[i], 0, 1);   // without a calibration the lower half of a "0 TO 100%" axis is DISC
    double v = S_.on ? map(cal_of(i), g_raw[i]) : fwd;
    if (g_rev[i] && !S.on_ground) g_rev[i] = false;
    if (g_rev[i]) v = S_.on && cal_of(i).rev ? std::fmin(v, PL_DISC) : PL_DISC + (PL_MAXREV - PL_DISC) * fwd;
    v = stops(v);
    const double cur = pl_get(i);
    if (g_pick[i]) {
      const double d = v - cur;
      const int side = d > 0 ? 1 : -1;
      if (std::fabs(d) > 0.03 && (g_pick_side[i] == 0 || side == g_pick_side[i])) {
        if (g_pick_side[i] == 0) { g_pick_side[i] = side; dh8::log("dh8d: PL%d pick-up: hardware %.3f, lever %.3f - move the lever to meet it", i + 1, v, cur); }
        continue;
      }
      g_pick[i] = false;
      dh8::log("dh8d: PL%d picked up at %.3f", i + 1, v);
    }
    lever_write(i, v);   // every new axis value, at most once a frame per lever (as MSFS applies an axis)
  }
}
static void key_hook(const char *ev, double v) { key(ev, v); }
static void init() {
#ifdef _MSFS_WASM
  static const dh8::plat::ThrHook h = {watch_mode, axis, key_hook};
  dh8::plat::thr_hook(&h);
#endif
}

// ---- dh8d_efb.cfg ---------------------------------------------------------------------------------------------------------------
static int cal_text(char *b, int n, const Cal &c) {
  return std::snprintf(b, n, "%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%d", c.pt[0], c.pt[1], c.pt[2], c.pt[3], c.pt[4], c.dz[0], c.dz[1],
                       c.dz[2], c.dz[3], c.dz[4], c.rev ? 1 : 0);
}
int cfg_text(char *b, int n) {
  if (n <= 0) return 0;
  int k = std::snprintf(b, n, "thr_on=%d\nthr_link=%d\n", S_.on ? 1 : 0, S_.link ? 1 : 0);
  for (int i = 0; i < 2 && k < n; i++) {
    k += std::snprintf(b + k, n - k, "thr%d=", i + 1);
    if (k < n) k += cal_text(b + k, n - k, S_.cal[i]);
    if (k < n) k += std::snprintf(b + k, n - k, "\n");
  }
  return k;
}
static bool cal_parse(const char *s, Cal &c) {
  Cal o = c;
  double v[11];
  int n = 0;
  for (const char *p = s; n < 11;) {
    char *e = nullptr;
    v[n] = std::strtod(p, &e);
    if (e == p) break;
    n++;
    p = e;
    while (*p == ',' || *p == ' ') p++;
  }
  if (n < 11) return false;
  for (int k = 0; k < T_N; k++) { o.pt[k] = clamp(v[k], -1, 1); o.dz[k] = clamp(v[T_N + k], 0, DZ_MAX); }
  o.rev = v[10] != 0;
  if (!valid(o, nullptr)) return false;
  c = o;
  return true;
}
bool cfg_line(const char *key, const char *val) {
  if (!std::strcmp(key, "thr_on")) { S_.on = std::atoi(val) != 0; return true; }
  if (!std::strcmp(key, "thr_link")) { S_.link = std::atoi(val) != 0; return true; }
  if (!std::strcmp(key, "thr1") || !std::strcmp(key, "thr2")) {
    const int i = key[3] - '1';
    if (!cal_parse(val, S_.cal[i])) dh8::log("dh8d: throttle calibration line %s not valid - lever %d keeps its previous points", key, i + 1);
    return true;
  }
  return false;
}

}  // namespace thr
}  // namespace dh8d

DH8D_SYSTEM(thrcal, ::dh8d::O_INPUT + 7, ::dh8d::thr::init, ::dh8d::thr::update)
