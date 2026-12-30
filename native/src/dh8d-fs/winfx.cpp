#include <cstdio>
#include "fx.h"
#include "sys.h"

namespace dh8d {
double sun_sin();   // air.cpp
namespace winfx {

enum { WL, WR, SF, SA, SR, N_P };
struct Pane { double white[4] = {0, 0, 0, 0}, clear[4] = {0, 0, 0, 0}, haze[3] = {0, 0, 0}, mist[2] = {0, 0}, water = 0, frost = 0, loose = 0, T = 1e9; bool own = true; };
static Pane P[N_P];
static double e_in = -1, pct0 = 0, fluid = 0, wip0[2], since = 0; static bool t_ice = false; static int seq = 0;
static const char *const NM[N_P] = {"WL", "WR", "SF", "SA", "SR"}, *const NT[N_P] = {"WL", "WR", "SLF", "SLA", "SR"};
struct Out { const char *n; int id = -1; double v = -1; };
static Out o_[N_P][15]; static int no_[N_P];
static int lv_set[5], lv_hold = -1, lv_deice = -1, lv_gnd = -1, lv_T[N_P], lv_pack = -1;
static AV a_cloud{"AMBIENT IN CLOUD", "bool", 0}, a_precip{"AMBIENT PRECIP STATE", "mask", 0}, a_prate{"AMBIENT PRECIP RATE", "millimeters of water", 0},
    a_vis{"AMBIENT VISIBILITY", "meters", 0}, a_pct{"STRUCTURAL ICE PCT", "percent over 100", 0}, a_tas{"AIRSPEED TRUE", "knots", 0};

static double e_sat(double c) { return 6.112 * std::exp(17.62 * c / (243.12 + c)); }                                             // hPa over water
static double dew_of(double e) { const double l = std::log(std::fmax(e, 1e-3) / 6.112); return 243.12 * l / (17.62 - l); }
static int rings(int p) { return p < 2 ? 4 : 2; }

static void init() {
  static const char *const LW[15] = {"W0", "W1", "W2", "W3", "C0", "C1", "H0", "H1", "H2", "M0", "M1", "R", "O", "A", "I"}, *const LS[9] = {"W0", "W1", "C0", "H0", "H1", "M0", "O", "A", "I"};
  char n[32];
  for (int p = 0; p < N_P; p++) {
    P[p] = Pane{}; no_[p] = p < 2 ? 15 : 9;
    for (int k = 0; k < no_[p]; k++) { o_[p][k].n = p < 2 ? LW[k] : LS[k]; std::snprintf(n, sizeof n, "DH8D_WFX_%s_%s", NM[p], o_[p][k].n); o_[p][k].id = lv(n); o_[p][k].v = -1; }
    std::snprintf(n, sizeof n, "DH8D_WIN_T_%s", NT[p]); lv_T[p] = lv(n);
  }
  static const char *const K[5] = {"ICE", "GLAZE", "FROST", "HAZE", "MIST"};
  for (int k = 0; k < 5; k++) { std::snprintf(n, sizeof n, "DH8D_WFX_SET_%s", K[k]); lv_set[k] = lv(n); lvs(lv_set[k], 0); }
  lv_hold = lv("DH8D_WFX_HOLD"); lv_deice = lv("DH8D_WFX_DEICE"); lv_gnd = lv("FSDT_GSX_DEICING_STATE"); lv_pack = lv("DH8D_PACK_ON_FD");
  e_in = -1; since = 0; fluid = 0; t_ice = false; seq = state_load_seq();
}

static void publish() {
  for (int p = 0; p < N_P; p++) {
    const Pane &q = P[p]; const int nr = rings(p); double v[15]; int k = 0;
    auto aw = [](double h) { return h < 0.004 ? 0 : 0.94 * (1 - std::exp(-h / 0.16)); };                                             // opacity of white / clear ice of that thickness
    auto ac = [](double h) { return h < 0.01 ? 0 : 1 - std::exp(-h / 0.5); };
    double any_w = 0, any_c = q.water, any_h = 0;
    for (int r = 0; r < nr; r++) any_w = std::fmax(any_w, v[k++] = aw(q.white[r]));
    if (p < 2) for (int r = 0; r < 2; r++) any_c = std::fmax(any_c, v[k++] = ac(0.5 * (q.clear[2 * r] + q.clear[2 * r + 1])));
    else any_c = std::fmax(any_c, v[k++] = ac(0.5 * (q.clear[0] + q.clear[1])));
    for (int z = 0; z < (p < 2 ? 3 : 2); z++) any_h = std::fmax(any_h, v[k++] = q.haze[z] < 0.004 ? 0 : q.haze[z]);
    for (int m = 0; m < (p < 2 ? 2 : 1); m++) any_c = std::fmax(any_c, v[k++] = q.mist[m] < 0.004 ? 0 : q.mist[m]);
    if (p < 2) v[k++] = q.water < 0.01 ? 0 : q.water;
    v[k++] = any_w > 0 ? q.frost > 0.5 ? 2 : 1 : 0; v[k++] = any_c > 0.004 ? 1 : 0; v[k++] = any_h > 0.004 ? 1 : 0;
    for (int j = 0; j < k; j++) { Out &o = o_[p][j]; if (std::fabs(v[j] - o.v) >= 0.006 || (v[j] != o.v && (v[j] == 0 || j >= k - 3))) lvs(o.id, o.v = v[j]); }
  }
}

// a night outside: frost on the glass of a cold aircraft (once, when the flight or a new state starts)
static void cold_night(double sun, double rh) {
  if (!S.on_ground || S.en.running[0] || S.en.running[1] || S.gs > 1 || sun > 0.12 || S.oat > 1.5 || (a_prate.get() > 0.02 && ((int)a_precip.get() & 4))) return;
  const double h = 0.28 * clamp((2.5 - S.oat) / 6, 0.2, 1) * clamp((rh - 0.55) / 0.3, 0, 1);
  if (h < 0.01) return;
  for (int p = 0; p < N_P; p++) {
    for (int r = 0; r < rings(p); r++) P[p].white[r] = h * (p < 2 ? 1.0 : 0.6) * (1.25 - 0.15 * r);
    P[p].frost = 1; for (double &z : P[p].haze) z = clamp(0.8 * h, 0, 0.3);
  }
  dh8::log("dh8d: windows: frost after a cold night, %.2f mm (OAT %.0f C)", h, S.oat);
}

static void requests() {
  const double si = lvg(lv_set[0]), sg = lvg(lv_set[1]), sf = lvg(lv_set[2]), sh = lvg(lv_set[3]), sm = lvg(lv_set[4]);
  if (si > 0 || sg > 0 || sf > 0 || sh > 0 || sm > 0) for (Pane &q : P) {
    const int nr = &q < P + 2 ? 4 : 2;
    for (int r = 0; r < nr; r++) {
      const double part = clamp((si > 0 ? si : sg > 0 ? sg : sf) * nr - r, 0, 1);
      if (si > 0) { q.white[r] = 0.5 * part; q.frost = 0; } else if (sf > 0) { q.white[r] = 0.45 * part; q.frost = 1; }
      if (sg > 0) q.clear[r] = 1.5 * part;
    }
    if (sh > 0) for (double &z : q.haze) z = clamp(sh, 0, 1);
    if (sm > 0) for (double &m : q.mist) m = clamp(sm, 0, 1);
  }
  for (int k = 0; k < 5; k++) if (lvg(lv_set[k]) > 0) lvs(lv_set[k], 0);
}

static void update() {
  const double t = std::fmin(dt(), 0.5);
  if (state_load_seq() != seq) { init(); }
  requests();
  if (lvg(lv_hold) > 0.5) { publish(); return; }
  since += t;
  const Ice &c = S.ic; const bool air = !S.on_ground;
  const double sun = clamp(sun_sin(), -1, 1), V = std::fmax(0, air ? a_tas.get() : S.gs) * 0.514444, pct = clamp(a_pct.get(), 0, 1);
  const int pr = (int)a_precip.get(); const bool falls = a_prate.get() > 0.02;                                                         // the kind of precipitation is reported also while nothing falls
  const bool cloud = a_cloud.get() > 0.5, rain = falls && (pr & 4) != 0, snow = falls && (pr & 8) != 0, wet = cloud || rain || snow, damp = cloud || rain;
  const double prate = clamp(a_prate.get() / 4, 0.25, 1.5);
  const double vm = a_vis.get(), vis = vm > 1 ? std::fmax(50, vm) : 20000, night = clamp((0.05 - sun) / 0.2, 0, 1);
  const double rh = wet ? 1.0 : clamp(1.05 - 0.13 * std::log(std::fmax(1, vis / 1000)) + 0.2 * night, 0.35, 0.99);                    // outside air: from visibility and time of day
  const double env0 = air ? S.tat : S.oat, fd = S.ai.fd_t, e_out = rh * e_sat(S.oat), dew_out = dew_of(e_out);
  // glass radiates to a clear night sky and takes up sunlight
  const double sky = wet ? 0 : (air ? 0 : -4.5 * night * clamp(1 - V / 10, 0, 1)) + 6 * std::fmax(0, sun) * (air ? 0.3 : 1);
  const double flow = lvg(lv_pack) > 0.5 ? clamp(S.ai.flow, 0, 1) : 0.15 * clamp(S.ai.flow, 0, 1);
  // moisture of the air in the flight compartment
  const double e_tgt = std::fmin(e_out + (S.wa.doors_open ? 0.3 : 3.0 - 2.5 * flow), 0.98 * e_sat(fd));
  if (since > 1.5 && e_in < 0) { e_in = e_tgt; pct0 = pct; cold_night(sun, rh); }
  if (e_in < 0) return;                                                                                                              // first moments of a flight: the outside values are not there yet
  e_in = lag(e_in, e_tgt, flow > 0.3 ? 220 : 900, t);
  const double dew_in = dew_of(e_in), grew = std::fmax(0, pct - pct0) / std::fmax(t, 1e-3); pct0 = pct;
  // ground de-icing
  const bool spray = !air && V < 1 && (lvg(lv_deice) > 0.5 || std::lround(lvg(lv_gnd)) == 5);
  if (spray) fluid = 1800; else fluid = std::fmax(0, fluid - t * (1 + clamp((V - 35) / 10, 0, 1) * 120));
  // liquid water that meets the glass (g/m3)
  double lwc = cloud ? 0.15 * clamp((env0 + 30) / 22, 0, 1) : rain ? 0.2 : snow && air ? 0.03 * clamp((env0 + 4) / 3, 0, 1) : 0;            // dry snow does not stick
  if (grew > 1e-5) lwc = std::fmax(lwc, 0.15);
  for (int p = 0; p < N_P; p++) t_ice = t_ice || lvg(lv_T[p]) != 0;                                                                   // pane temperatures of the heating model, when there is one
  const double heat[N_P] = {c.wshld[0] ? std::lround(ctl(WSHLD_L)) == 1 ? 62.0 : 80.0 : 0, c.wshld[1] ? std::lround(ctl(WSHLD_L)) == 1 ? 62.0 : 80.0 : 0, c.side_wdo ? 60.0 : 0, 0, 0};
  bool gone = true;
  for (int p = 0; p < N_P; p++) {
    Pane &q = P[p]; const int nr = rings(p); const bool ws = p < 2;
    const double env = env0 + sky * (ws ? 1 : 0.6), base = env + 0.15 * (fd - env);
    // a flight starts with glass that stood outside: the heating model may still carry the glass of the flight before and counts once it is close
    if (t_ice && q.own && (since > 900 || (q.T < 1e8 && std::fabs(lvg(lv_T[p]) - (q.T - 0.85 * (env - env0))) < 1.5))) q.own = false;
    if (t_ice && !q.own) q.T = lvg(lv_T[p]);
    else { const double tg = heat[p] > 0 ? std::fmax(base, std::fmin(40, base + heat[p])) : base; q.T = q.T > 1e8 ? tg : lag(q.T, tg, heat[p] > 0 ? 60 : ws ? 150 : 300, t); }
    static const double KW[4] = {0.35, 0.8, 0.92, 1.0}, KS[2] = {0.45, 1.0}, CW[4] = {1.5, 1.1, 0.85, 0.7}, CS[2] = {0.30, 0.0}, HF[4] = {0.80, 0.92, 0.97, 1.0};   
    static const double RIM = 0.10;                                                                                                  // the air runs along the side windows: only a rim behind the frame, mm
    const bool wiping = ws && std::fabs(c.wiper[p] - wip0[p]) > 1e-5; if (ws) wip0[p] = c.wiper[p];
    double melt = 0;
    const double soak = q.T - (heat[p] > 0 ? 0 : base);                                                                              // cold glass after a descent: its own temperature, not that of the air
    for (int r = 0; r < nr; r++) {
      const double tr = heat[p] > 0 || q.T > base + 8 ? base + (heat[p] > 0 ? HF[ws ? r : 2 * r] : ws ? KW[r] : KS[r]) * (q.T - base) : base + soak;
      const double to = env + (heat[p] > 0 ? 0.62 : 0.55) * (tr - env);                                                                                     // outer face
      double &w = q.white[r], &g = q.clear[r];
      if (spray) { w = std::fmax(0, w - t * (0.05 + 0.12 * w)); g = std::fmax(0, g - t * (0.04 + 0.1 * g)); melt = 1; gone = gone && w + g <= 0; continue; }
      if (to <= 0.3 && fluid <= 0) {
        const double catch_mm = lwc * V * 1e-3 * 0.04 / 0.6 * (ws ? CW[r] : CS[r] * clamp(1 - (w + g) / RIM, 0, 1)) * t, gl = clamp((to + 12) / 9, 0, 1) * clamp(V / 60, 0.3, 1);
        if (catch_mm > 0) { w += catch_mm * (1 - gl); g += catch_mm * gl; if (!q.loose || V > 40) q.frost = std::fmax(0, q.frost - catch_mm / 0.05); }
        const double fr = dew_out - to;                                                                                              // frost from moist air
        if (!wet && fr > 0 && to < -0.3) { const double d = clamp(fr / 3, 0, 1.5) * (air ? 0.0003 : 0.00012) * t; w += d; if (d > 0) q.frost = std::fmin(1, q.frost + d / 0.01); }
        if (snow && !air && V < 15) { const double d = 0.006 * prate * (ws ? 1 : 0.25) * t; w += d; q.loose = std::fmin(1, q.loose + d / 0.3); q.frost = std::fmax(0, q.frost - d / 0.1); }
      } else if (to > 0.3 && w + g > 0) {
        const double d = std::fmin(w + g, (0.0018 * to + (rain ? 0.002 : 0)) * t * (heat[p] > 0 ? 1 : 0.5)), k = d / (w + g);
        w -= k * w; g -= k * g; melt += d / t;
        const double wetted = std::fmin(w, 0.4 * d); w -= wetted; g += wetted;                                                        // rime soaks up its melt water: it turns clear first
        if (V > 45) { const double f = std::exp(-t * 0.05 * clamp((V - 45) / 40, 0, 1.5) * clamp(to / 4, 0, 1)); w *= f; g *= f; }
      }
      if (air && !damp) { w = std::fmax(0, w - 0.0012 * t); g = std::fmax(0, g - 0.0006 * t); }                                                                     // dry air
      if (q.loose > 0 && V > 20) w *= std::exp(-t * q.loose * clamp((V - 20) / 20, 0, 1) * 0.25);
      if (wiping && r >= 2) { w *= std::exp(-t * (q.loose > 0.3 ? 0.9 : q.frost > 0.5 ? 0.03 : 0.12)); g *= std::exp(-t * 0.015); }
      w = clamp(w < 0.0015 && w > 0 && to > 0.3 ? 0 : w, 0, 6); g = clamp(g < 0.004 && to > 0.3 ? 0 : g, 0, 8);
    }
    if (V > 60) q.loose = std::fmax(0, q.loose - t / 20);
    bool any = false; for (int r = 0; r < nr; r++) any = any || q.white[r] > 0; if (!any) q.loose = q.frost = 0;
    if (ws) {
      const double tg = spray ? 0.8 : clamp(melt * 22, 0, 0.7);
      q.water = lag(q.water, tg, tg > q.water ? 3 : V > 40 ? 5 : 25, t); if (wiping) q.water *= std::exp(-t * 0.8); if (q.water < 0.01 && tg == 0) q.water = 0;
    }
    // mist on the outer face
    const double to_c = env + 0.55 * (q.T - env), fm = rain || fluid > 0 || to_c < 0 ? 0 : clamp((dew_out - to_c - 0.5) / 4, 0, 1) * (V > 100 ? 0.6 : 1);
    for (int m = 0; m < (ws ? 2 : 1); m++) {
      double &x = q.mist[m]; x = fm > x ? std::fmin(fm, x + t / 25) : std::fmax(fm, x - t / (rain ? 5 : 14));
      if (m == 1 && wiping) x = std::fmin(x, 0.12);                                                                                  // thin smear between two strokes
    }
    // condensation on the inner face
    for (int z = 0; z < (ws ? 3 : 2); z++) {
      static const double HW[3] = {0.4, 0.9, 1.0};
      const double tr = heat[p] > 0 ? base + (ws ? HW[z] : 0.9) * (q.T - base) : q.T, blow = ws ? 0.25 * flow : flow * (z ? 0.55 : 0.9);
      const double ti = tr + (0.45 + 0.25 * blow) * (fd - tr), breath = 0.12 * clamp((9 - fd) / 9, 0, 1) * (1 - flow);
      const double f = clamp((dew_in - ti) / 5 + breath * (dew_in > ti - 3 ? 1 : 0), 0, 1) * (1 - blow);
      double &x = q.haze[z];
      x = f > x ? std::fmin(f, x + t / 90) : std::fmax(f, x - t * (1.0 / 240 + clamp(ti - dew_in, 0, 15) / 600 + (ws ? flow / 200 : flow / (z ? 70 : 22))));
      if (x < 0.004 && f == 0) x = 0;
    }
  }
  if (spray && gone && lvg(lv_deice) > 0.5) lvs(lv_deice, 0);
  publish();
}
}  // namespace winfx
}  // namespace dh8d

DH8D_SYSTEM(winfx, ::dh8d::O_LIGHTS + 6, ::dh8d::winfx::init, ::dh8d::winfx::update)
