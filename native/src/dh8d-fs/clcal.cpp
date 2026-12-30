#include "clcal.h"
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include "dh8d.h"
#include "thrcal.h"
#include "../core/core_int.h"

namespace dh8d {
namespace clv {

const Cal kDefault = {{0.0, 0.25, 0.5, 0.75, 1.0}, true};
static State S_ = {true, true, {kDefault, kDefault}};
State &st() { return S_; }

static bool inverted(const Cal &c) { return c.pt[C_MAX] < c.pt[C_SF]; }
int detent(const Cal &c, double r, int cur) {
  const bool inv = inverted(c);
  double p[C_N];
  for (int k = 0; k < C_N; k++) p[k] = inv ? -c.pt[k] : c.pt[k];
  if (inv) r = -r;
  const int k0 = c.fuel ? C_OFF : C_SF;
  const bool held = cur >= k0 && cur < C_N;
  int k = held ? cur : k0;
  auto hys = [&](int a) { return held ? std::fmin(0.02, 0.2 * (p[a + 1] - p[a])) : 0.0; };
  while (k < C_MAX && r > (p[k] + p[k + 1]) / 2 + hys(k)) k++;
  while (k > k0 && r < (p[k - 1] + p[k]) / 2 - hys(k - 1)) k--;
  return k;
}
void range(const Cal &c, int k, double *lo, double *hi) {
  const int k0 = c.fuel ? C_OFF : C_SF;
  const bool inv = inverted(c);
  const double bot = c.pt[inv ? (int)C_MAX : k0] < 0 ? -1 : 0;   // lowest axis position
  double a = k <= k0 ? (inv ? 1 : bot) : (c.pt[k - 1] + c.pt[k]) / 2, b = k >= C_MAX ? (inv ? bot : 1) : (c.pt[k] + c.pt[k + 1]) / 2;
  *lo = std::fmin(a, b); *hi = std::fmax(a, b);
}
bool valid(const Cal &c, const char **why) {
  static const char *const nm[C_N] = {"FUEL OFF", "START & FEATHER", "MIN 850", "900", "MAX 1020"};
  static char b[120];
  const bool inv = inverted(c);
  const int k0 = c.fuel ? C_OFF : C_SF;
  if (why) *why = nullptr;
  for (int k = k0; k < C_N; k++) if (!(c.pt[k] >= -1 && c.pt[k] <= 1)) {
    std::snprintf(b, sizeof b, "%s: point out of range", nm[k]); if (why) *why = b; return false;
  }
  for (int k = k0; k < C_MAX; k++) if ((inv ? c.pt[k] - c.pt[k + 1] : c.pt[k + 1] - c.pt[k]) < GAP_MIN - 1e-9) {
    std::snprintf(b, sizeof b, "%s and %s are too close or in the wrong order: capture them again", nm[k], nm[k + 1]); if (why) *why = b; return false;
  }
  return true;
}

// ---- live hardware ------------------------------------------------------------------------------------------------------------
// Pick-up: the axis takes a lever only after it has met or passed the lever's present detent. It starts that way at every load and again whenever something
// else (mouse, key, tablet, aircraft state) has moved the lever: a hardware lever parked at the bottom never shuts an engine down by itself.
static double g_raw[2] = {0, 0};
static bool g_has[2], g_wide[2], g_new[2], g_pick[2] = {true, true};
static int g_side[2], g_pos[2] = {-1, -1}, g_last[2] = {-1, -1}, g_events = 0, g_keys = 0;

bool seen(int i) { return (i == 0 || i == 1) && g_has[i]; }
double raw(int i) { return seen(i) ? g_raw[i] : 0; }
bool wide(int i) { return seen(i) && g_wide[i]; }
bool picking(int i) { return (i == 0 || i == 1) && S_.on && g_has[i] && g_pick[i]; }
const Cal &cal_of(int i) { return S_.cal[S_.link || i < 0 || i > 1 ? 0 : i]; }
static void rearm() { for (int i = 0; i < 2; i++) { g_pick[i] = true; g_side[i] = 0; g_pos[i] = -1; } }
void defaults() { S_.on = S_.link = true; S_.cal[0] = S_.cal[1] = kDefault; rearm(); }
void apply(const Cal &c1, const Cal &c2, bool link, bool on) {
  S_.cal[0] = c1; S_.cal[1] = link ? c1 : c2; S_.link = link; S_.on = on;
  rearm();
  dh8::log("dh8d: condition lever axes %s (%s)", on ? "on" : "off", link ? "levers linked" : "levers separate");
}
void axis(int lever, double r) {
  r = clamp(r, -1, 1);
  for (int i = 0; i < 2; i++) if (lever < 0 || lever == i) { g_raw[i] = r; g_has[i] = g_new[i] = true; if (r < -0.001) g_wide[i] = true; }
  if (++g_events <= 3 || g_events % 500 == 0) dh8::log("dh8d: condition lever axis %d raw %.3f (%s, event %d)", lever, r, S_.on ? "on" : "off", g_events);
}
static void put(int i, int k, const char *by) {
  const Ctl c = i ? CL2 : CL1;
  const int was = (int)std::lround(ctl(c));
  g_last[i] = k;
  if (k == was) return;
  ctl_set(c, k);
  dh8::log("dh8d: condition lever %d %d -> %d (%s)", i + 1, was, k, by);
}
void key(int lever, int k) {
  if (!S_.on || thr::test_on()) return;
  static double seen[2] = {-9, -9}, step[2] = {-9, -9};
  for (int i = 0; i < 2; i++) {
    if (lever >= 0 && lever != i) continue;
    const double gap = now() - seen[i];
    seen[i] = now();
    int p = (int)std::lround(ctl(i ? CL2 : CL1));
    if (k == K_HI) p = C_MAX;
    else if (k == K_LO) p = C_MIN;
    else {
      if (now() - step[i] < 0.25) continue;               // a held key repeats: one detent every quarter of a second
      if (k == K_DN && p == C_SF && gap < 0.7) continue;  // FUEL OFF needs a press of its own, a held key stops at START & FEATHER
      p = (int)clamp(p + (k == K_UP ? 1 : -1), C_OFF, C_MAX);
      step[i] = now();
    }
    put(i, p, "key");
    g_pick[i] = true; g_side[i] = 0;
  }
  if (++g_keys <= 20) dh8::log("dh8d: condition lever key %d, lever %d", k, lever);
}
static void update() {
  const bool live = S_.on && !thr::test_on();
  for (int i = 0; i < 2; i++) {
    const int cur = (int)std::lround(ctl(i ? CL2 : CL1));
    if (cur != g_last[i]) { g_last[i] = cur; g_pick[i] = true; g_side[i] = 0; }   // moved by something else
    if (!g_new[i]) continue;
    g_new[i] = false;
    if (!live) continue;
    const int p = g_pos[i] = detent(cal_of(i), g_raw[i], g_pos[i]);
    if (g_pick[i]) {
      const int side = p > cur ? 1 : p < cur ? -1 : 0;
      if (side && (!g_side[i] || side == g_side[i])) {
        if (!g_side[i]) dh8::log("dh8d: condition lever %d pick-up: hardware at %d, lever at %d - move the hardware lever to meet it", i + 1, p, cur);
        g_side[i] = side;
        continue;
      }
      g_pick[i] = false;
      dh8::log("dh8d: condition lever %d picked up at %d", i + 1, p);
    }
    put(i, p, "axis");
  }
}
static void init() {
#ifdef _MSFS_WASM
  static const dh8::plat::PrpHook h = {axis, key};
  dh8::plat::prp_hook(&h);
#endif
}

// ---- dh8d_efb.cfg ---------------------------------------------------------------------------------------------------------------
int cfg_text(char *b, int n) {
  if (n <= 0) return 0;
  int k = std::snprintf(b, n, "cond_on=%d\ncond_link=%d\n", S_.on ? 1 : 0, S_.link ? 1 : 0);
  for (int i = 0; i < 2 && k < n; i++) {
    const Cal &c = S_.cal[i];
    k += std::snprintf(b + k, n - k, "cond%d=%.4f,%.4f,%.4f,%.4f,%.4f,%d\n", i + 1, c.pt[0], c.pt[1], c.pt[2], c.pt[3], c.pt[4], c.fuel ? 1 : 0);
  }
  return k;
}
bool cfg_line(const char *key, const char *val) {
  if (!std::strcmp(key, "cond_on")) { S_.on = std::atoi(val) != 0; return true; }
  if (!std::strcmp(key, "cond_link")) { S_.link = std::atoi(val) != 0; return true; }
  if (std::strcmp(key, "cond1") && std::strcmp(key, "cond2")) return false;
  const int i = key[4] - '1';
  Cal c = kDefault;
  int f = 1;
  if (std::sscanf(val, "%lf,%lf,%lf,%lf,%lf,%d", &c.pt[0], &c.pt[1], &c.pt[2], &c.pt[3], &c.pt[4], &f) == 6) {
    c.fuel = f != 0;
    if (valid(c, nullptr)) { S_.cal[i] = c; return true; }
  }
  dh8::log("dh8d: condition lever line %s not valid - lever %d keeps its previous points", key, i + 1);
  return true;
}

}  // namespace clv
}  // namespace dh8d

DH8D_SYSTEM(clcal, ::dh8d::O_INPUT + 7, ::dh8d::clv::init, ::dh8d::clv::update)
