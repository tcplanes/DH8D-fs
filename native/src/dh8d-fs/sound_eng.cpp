#include "dh8d.h"
#include "cabin.h"
#include "snddbg.h"
#include "pwr.h"
#include <cmath>
#include <cstdio>

namespace dh8d {
namespace snde {

static inline double sm(double e0, double e1, double v) { const double t = clamp((v - e0) / (e1 - e0), 0, 1); return t * t * (3 - 2 * t); }

enum { PHI, PLO, REV, EXH, FAR_, WM, PINT, BETA_INT, TURB, TURB_INT, SPOOL, NH_INT, NL_INT, NL, N };
static const char *const kName[N] = {"PHI", "PLO", "REV", "EXH", "FAR", "WM", "PINT", "BETA_INT", "TURB", "TURB_INT", "SPOOL", "NH_INT", "NL_INT", "NL"};
static const double kUp[N] = {0.12, 0.15, 0.20, 0.35, 0.15, 0.4, 0.12, 0.22, 0.3, 0.35, 0.3, 0.35, 0.35, 0.3};
static const double kDn[N] = {0.18, 0.25, 0.30, 0.60, 0.25, 0.6, 0.18, 0.35, 0.6, 0.70, 0.5, 0.70, 0.70, 0.6};
static double rumble(double nh) {
  static const double k[9][2] = {{8, 0}, {14, .02}, {20, .05}, {27, .11}, {32, .20}, {37, .35}, {42, .62}, {47, .80}, {57, 1}};
  for (int i = 1; i < 9; i++) if (nh < k[i][0]) return nh <= k[0][0] ? 0 : k[i - 1][1] + (k[i][1] - k[i - 1][1]) * (nh - k[i - 1][0]) / (k[i][0] - k[i - 1][0]);
  return 1;
}
static double spin(double nh) {
  static const double k[10][2] = {{3, 0}, {9, .02}, {14, .04}, {17, .06}, {25, .06}, {30, .08}, {35, .11}, {40, .14}, {47, .20}, {58, 0}};
  for (int i = 1; i < 10; i++) if (nh < k[i][0]) return nh <= k[0][0] ? 0 : k[i - 1][1] + (k[i][1] - k[i - 1][1]) * (nh - k[i - 1][0]) / (k[i][0] - k[i - 1][0]);
  return 0;
}
static int id[2][N], id_cut, id_starter, id_light;
static double out[2][N], sync = 0, sync_t = 0, np_f[2] = {0, 0};
static double start_off = -1, light_off = -1;
static bool was_start[2], was_lit[2], first = true;
static double nvs = 1;                                                 // noise and vibration suppression of the cabin: 1 works, 0 off, paused or failed
static AV a_comb[2] = {{"GENERAL ENG COMBUSTION", "bool", 1}, {"GENERAL ENG COMBUSTION", "bool", 2}};

static void init() {
  for (int i = 0; i < 2; i++) for (int k = 0; k < N; k++) {
    char b[40]; std::snprintf(b, sizeof b, "DH8DSND_E%d_%s", i + 1, kName[k]); id[i][k] = lv(b); out[i][k] = 0; }
  id_cut = lv("DH8DSND_CUT_ENG"); id_starter = lv("DH8DSND_E_STARTER"); id_light = lv("DH8DSND_E_LIGHTOFF");
}

// L:vars read by sound.xml, listed for tools/sound/check_sound.js: "DH8DSND_E1_PHI" "DH8DSND_E1_PLO" "DH8DSND_E1_REV" "DH8DSND_E1_EXH" "DH8DSND_E1_FAR" "DH8DSND_E1_WM"
// "DH8DSND_E1_PINT" "DH8DSND_E1_BETA_INT" "DH8DSND_E1_TURB" "DH8DSND_E1_TURB_INT" "DH8DSND_E1_SPOOL" "DH8DSND_E2_PHI" "DH8DSND_E2_PLO" "DH8DSND_E2_REV"
// "DH8DSND_E2_EXH" "DH8DSND_E2_FAR" "DH8DSND_E2_WM" "DH8DSND_E2_PINT" "DH8DSND_E2_BETA_INT" "DH8DSND_E2_TURB" "DH8DSND_E2_TURB_INT" "DH8DSND_E2_SPOOL"
// "DH8DSND_E1_NH_INT" "DH8DSND_E2_NH_INT" "DH8DSND_E1_NL_INT" "DH8DSND_E2_NL_INT" "DH8DSND_E1_NL" "DH8DSND_E2_NL"

static void update() {
  const double t = dt(), kEng = 1 - clamp(lvg(id_cut), 0, 1), tn = now();
  double tone[2];
  // synchrophaser: both governed at the same speed in the air for a while; a power change shakes it loose for a moment
  for (int i = 0; i < 2; i++) np_f[i] = t > 0 ? lag(np_f[i], S.en.np[i], 1.5, t) : np_f[i];
  const bool held = !S.on_ground && S.en.np[0] > 780 && S.en.np[1] > 780 && std::fabs(S.en.np[0] - S.en.np[1]) < 12 &&
                    std::fabs(S.en.np[0] - np_f[0]) < 6 && std::fabs(S.en.np[1] - np_f[1]) < 6;
  sync_t = held ? sync_t + t : 0;
  if (t > 0) sync = lag(sync, sync_t > 8 ? 1.0 : 0.0, sync_t > 8 ? 3.0 : 1.0, t);
  double g[2][N];
  for (int i = 0; i < 2; i++) {
    const double np = S.en.np[i], nh = S.en.nh[i], trq = clamp(S.en.trq[i] / 100.0, 0, 1.3), pla = S.en.pla[i];   // pla: -20 max reverse, 0 DISC, 20 FLT IDLE
    const bool run = S.en.running[i], gnd = S.on_ground;
    const double T = clamp(trq / 0.85, 0, 1.15), nr = std::fmax(0.0, np / 1020);
    // flat blades: 1 at DISC, 0.22 from 7 % of lever on, up to 1.35 in reverse; gone with torque and in the air
    const double fwd = 1 - 0.50 * sm(1.5, 9, pla), back = 1 + 0.35 * sm(-3, -16, pla);
    const double flat = (gnd ? 1.0 : 0.0) * (pla >= 0 ? fwd * (1 - sm(0.10, 0.30, trq)) : back) * sm(230, 560, np) * std::pow(clamp(np / 660, 0, 1.12), 0.8);
    const double low = 0.22;                                        // what is left of the drone without torque
    tone[i] = sm(180, 560, np) * std::pow(nr, 0.3) * (low + (1 - low) * std::pow(T, gnd ? 0.55 : 0.9));                        // taxiing, the blade tone comes up with the first torque
    g[i][PINT] = 0.58 * tone[i];
    g[i][BETA_INT] = 0.74 * flat;
    const double near_idle = (1 - 0.40 * sm(300, 600, np)) * (1 - 0.90 * sm(70, 88, nh)) * (gnd ? 1.0 : 0.55), nl = S.en.nl[i];
    g[i][TURB_INT] = 0.55 * rumble(nh) * near_idle;
    g[i][NH_INT] = 0.19 * sm(6, 48, nh) * near_idle;
    g[i][NL_INT] = 0.076 * sm(6, 40, nl) * near_idle;
    g[i][PHI] = 0.74 * sm(350, 760, np) * std::pow(nr, 0.8) * (0.05 + 0.95 * std::pow(T, 0.75));
    g[i][PLO] = 0.36 * sm(150, 520, np) * (1 - 0.85 * sm(0.10, 0.50, trq));
    g[i][REV] = 0.72 * flat;
    g[i][EXH] = 0.36 * sm(20, 62, nh) * (0.40 + 0.60 * std::pow(T, 0.6));
    g[i][FAR_] = 0.66 * sm(300, 800, np) * (0.22 + 0.78 * std::pow(T, 0.7));
    g[i][TURB] = 0.25 * rumble(nh) * (1 - 0.70 * sm(0.12, 0.7, trq));
    g[i][NL] = 0.20 * sm(4, 30, nl) * (1 - 0.70 * sm(0.12, 0.7, trq));
    g[i][SPOOL] = (S.en.starting[i] || run ? 1.5 : 1.0) * spin(nh);
    g[i][WM] = run ? 0 : 0.4 * sm(40, 350, np);
  }
  const double both = sm(0.35, 0.75, std::fmin(tone[0], tone[1]) / std::fmax(1e-3, std::fmax(tone[0], tone[1])));
  g[0][PINT] *= 1 + (0.14 + 0.16 * sync) * both; g[1][PINT] *= 1 - (0.38 + 0.27 * sync) * both;
  // without the suppression the blade tone comes through the walls: +5 dB in the cabin, a little on the flight deck
  nvs = t > 0 ? lag(nvs, CA.nvs || (S.en.np[0] < 400 && S.en.np[1] < 400) ? 1.0 : 0.0, 1.2, t) : nvs;
  for (int i = 0; i < 2; i++) g[i][PINT] *= 1 + (CA.view ? 0.35 : 0.08) * (1 - nvs);
  // outside the same, with a deeper beat while they run apart; the total power stays
  static const int kOut[3] = {PHI, PLO, FAR_};
  for (int k : kOut) { g[0][k] *= 1 + (0.12 + 0.26 * sync) * both; g[1][k] *= 1 - (0.32 + 0.50 * sync) * both; }
  if (t > 0) for (int i = 0; i < 2; i++) for (int k = 0; k < N; k++) {
    const double a = kEng * clamp(g[i][k], 0, 1);
    out[i][k] = lag(out[i][k], a, a > out[i][k] ? kUp[k] : kDn[k], t);
  }
  for (int i = 0; i < 2; i++) for (int k = 0; k < N; k++) { const double a = out[i][k] < 0.012 ? 0 : out[i][k]; lvs(id[i][k], sdbg::loopv(id[i][k], a > 0 ? std::fmax(a * a, 0.001) : 0)); }
  // one-shots
  for (int i = 0; i < 2; i++) {
    const bool st = S.en.starting[i] && S.en.nh[i] < 30, lit = a_comb[i].get() > 0.5;
    if (!first) {
      if (st && !was_start[i]) { sdbg::shotv(id_starter, i + 1); lvs(id_starter, i + 1); start_off = tn + 0.15; }
      if (lit && !was_lit[i] && S.en.nh[i] < 45 && S.on_ground) { sdbg::shotv(id_light, i + 1); lvs(id_light, i + 1); light_off = tn + 0.15; }
    }
    was_start[i] = st; was_lit[i] = lit;
  }
  first = false;
  if (dh8::frame_sub() == 0) {
    if (start_off >= 0 && tn >= start_off) { start_off = -1; lvs(id_starter, 0); }
    if (light_off >= 0 && tn >= light_off) { light_off = -1; lvs(id_light, 0); }
  }
}

}  // namespace snde
}  // namespace dh8d

DH8D_SYSTEM(sound_eng, ::dh8d::O_CWP + 6, ::dh8d::snde::init, ::dh8d::snde::update)
