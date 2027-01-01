// Refuelling and defuelling from the panel at the right nacelle.
//  - Access door open with DC = FUELING ON. Three supplies: left and right essential bus and the battery. Door closed or selector at OFF = master valve shut.
//  - Selector REFUEL / PRESELECT REFUEL / OFF / PRESELECT DEFUEL / DEFUEL. By hand each tank runs until its switch goes to CLOSE, the selector to OFF or
//    the tank is full. Preselected: INCR / DECR sets the total (steps of 10, after ten repeats 100), 4 s after the last touch the valves open and shut by
//    themselves at the amount; a touch in between stops it for as long. Refuelling never goes below, defuelling never above the fuel on board.
//  - Switch per tank: OPEN, CLOSE, PRECHECK (held: the high level control unit gets "tank full", the level control valve must shut and open again).
//  - TEST: checkerboard, the opposite one, dark, 2 s each. RESET: stops, ABORT for 5 s, then the present total.
//  - Lights: OFF = MASTER VALVE CLOSED and both REFUEL SHUTOFF; DUMP VALVE OPEN from the first flow until the pressure is gone.
//  - High level sensor through the high level control unit (breaker FUEL HLCU, L:DH8D_FAIL_RFL_HLS1 / 2 = sensor dead): without it a full tank spills from the
//    vent of its wing. L:DH8D_FAIL_RFL_SOV1 / 2 = level control valve stays shut.
//  - 50 psi gives 125 gal / min for both tanks; below 20 psi the valves do not work. Defuelling with the tank pumps on AC, else the truck sucks.
//  - Gravity filling on top of each wing: no panel, no automatic stop. Dipstick below each tank: 100 .. 700 US gal / 400 .. 2700 l, on the ground.
//  Our own values: one tank alone takes 70 % of the flow, valves 1 s, 3.2 kg/s with pumps and 1.6 without, 2 kg/s by gravity, repeats 5 per second.
//  L:DH8D_RFL_*: DOOR, HOSE, PSI, SEL (-2 REFUEL .. 2 DEFUEL), SW1 / SW2 (0 .. 2), INCR (-1 .. 1), TEST (1 TEST, -1 RESET), GRAV are read and written; Q1 / Q2 / PRESEL, LT (bits:
//  1 MASTER VALVE CLOSED, 2 / 4 REFUEL SHUTOFF, 8 / 16 DUMP VALVE OPEN), FLOW1 / 2, SPILL, RUN are outputs.
#include "refuel.h"
#include "keep.h"
#include "cb.h"
#include "sys.h"
#include "units.h"
#include <cmath>
#include <cstdio>
#include <cstring>

namespace dh8d {
// remembered between frames and stored with a state (end of the file)
static double fill_to[2] = {0, 0};

Refuel RFL;
static const double KG_GAL = 3.039, FULL_KG = 2659, FLOW_KG = 125 * KG_GAL / 60;
enum In { I_DOOR, I_HOSE, I_PSI, I_SEL, I_SW1, I_SW2, I_GRAV, I_N };
static int li[I_N], lo_incr = -1, lo_test = -1, lo[9], lo_r[4], lf_hls[2], lf_sov[2], lf_qty[2];
static double shown[I_N];                                      // inputs as last read or written: the newest writer wins
static double k_t[6], k_rep = 0, k_first = 0, pre_t[2]; static int k_n = 0, k_dir = 0, k_last = 0;

static double unit() { return units_lb() ? KG_TO_LB : 1; }
static double total() { return S.fu.tank_kg[0] + S.fu.tank_kg[1]; }
static double tot_ind() { return std::round(total() * unit() / 10) * 10; }

static void init() {
  static const char *const n[I_N] = {"DOOR", "HOSE", "PSI", "SEL", "SW1", "SW2", "GRAV"}, *const m[9] = {"Q1", "Q2", "PRESEL", "LT", "FLOW1", "FLOW2", "SPILL", "RUN", "WAIT"};
  char b[32]; RFL = Refuel{};
  for (int i = 0; i < I_N; i++) { std::snprintf(b, sizeof b, "DH8D_RFL_%s", n[i]); li[i] = lv(b); }
  for (int i = 0; i < 9; i++) { std::snprintf(b, sizeof b, "DH8D_RFL_%s", m[i]); lo[i] = lv(b); }
  for (int i = 0; i < 4; i++) { std::snprintf(b, sizeof b, "DH8D_RFL_R%d", i + 1); lo_r[i] = lv(b); }
  lo_incr = lv("DH8D_RFL_INCR"); lo_test = lv("DH8D_RFL_TEST");
  lf_hls[0] = lv("DH8D_FAIL_RFL_HLS1"); lf_hls[1] = lv("DH8D_FAIL_RFL_HLS2"); lf_sov[0] = lv("DH8D_FAIL_RFL_SOV1"); lf_sov[1] = lv("DH8D_FAIL_RFL_SOV2");
  lf_qty[0] = lv("DH8D_FAIL_FUEL_QTY1"); lf_qty[1] = lv("DH8D_FAIL_FUEL_QTY2");
  const double v[I_N] = {0, 0, 50, 0, 1, 1, 0}; for (int i = 0; i < I_N; i++) { shown[i] = v[i]; lvs(li[i], v[i]); }
  for (double &x : k_t) x = -10;
  pre_t[0] = pre_t[1] = -10; k_dir = k_last = 0;
}

void rfl_key(int k, bool tap) {
  if (k < 0 || k > RK_PRE2) return;
  k_t[k] = now();
  if (tap && (k == RK_PRE1 || k == RK_PRE2)) pre_t[k - RK_PRE1] = now() + 3;      // a short push on the tablet: long enough to see the light
}
void rfl_close() { RFL.sel = RS_OFF; RFL.hose = false; RFL.door = false; RFL.grav = 0; }
int rfl_dip(int tank, bool litres) {
  const double gal = S.fu.tank_kg[tank ? 1 : 0] / KG_GAL;
  if (gal > 700) return -2;
  if (gal < 100) return -1;
  return (int)(litres ? std::round(gal * 3.78541 / 50) * 50 : std::round(gal / 10) * 10);
}

// one step of the INCR / DECR switch, and the repeats while it is held
static void preset(double t) {
  Refuel &r = RFL; const double tn = now();
  const int lk = (int)std::lround(clamp(lvg(lo_incr), -1, 1));
  const int d = lk ? lk : tn - k_t[RK_INCR] < 0.3 ? 1 : tn - k_t[RK_DECR] < 0.3 ? -1 : 0;
  if (!r.on || r.test_t >= 0) { k_dir = d; return; }
  int n = 0;
  if (d && d != k_dir) { k_n = 0; k_first = tn; k_rep = 0; n = 1; }
  else if (d && tn - k_first > 0.6) { k_rep += t; while (k_rep >= 0.2) { k_rep -= 0.2; n++; } }
  k_dir = d;
  const bool def = r.sel > 0; const double top = units_lb() ? 13780 : 5800, ind = tot_ind();
  while (n-- > 0) {
    r.presel += d * (k_n >= 10 ? 100 : 10); k_n++;
    r.presel = def ? clamp(r.presel, 0, std::fmin(ind, top)) : clamp(r.presel, std::fmin(ind, top), top);
    r.armed = true; r.abort_t = 0;
  }
  if (d) { if (r.run) dh8::log("dh8d: refuel panel: INCR / DECR touched, operation stopped"); r.run = false; r.wait = 4; }
}

static void update() {
  Refuel &r = RFL; const double t = dt(), tn = now();
  // ---- controls: an L:var that has changed is taken over, a change made by the tablet is written back
  { double c[I_N] = {(double)r.door, (double)r.hose, r.psi, (double)r.sel, (double)r.sw[0], (double)r.sw[1], (double)r.grav};
    for (int i = 0; i < I_N; i++) {
      const double v = lvg(li[i]);
      if (std::fabs(v - shown[i]) > 1e-6) c[i] = v; else if (std::fabs(c[i] - shown[i]) > 1e-6) lvs(li[i], c[i]);
      shown[i] = c[i];
    }
    r.door = c[I_DOOR] > 0.5; r.hose = c[I_HOSE] > 0.5 && r.door; r.psi = clamp(c[I_PSI], 0, 80); r.sel = (int)std::lround(clamp(c[I_SEL], -2, 2));
    for (int i = 0; i < 2; i++) r.sw[i] = (int)std::lround(clamp(c[I_SW1 + i], 0, 2));
    r.grav = (int)std::lround(clamp(c[I_GRAV], 0, 3)); }
  const bool parked = S.on_ground && S.gs < 3;
  if (!parked && (r.hose || r.grav)) { dh8::log("dh8d: aircraft moved: fuel hose off"); r.hose = false; r.grav = 0; r.run = false; }

  // ---- supply
  const bool dc = cbp(CB_REFUEL_PNL) || cbp(CB_REFUEL_R) || cbp(CB_BATT_REFUEL);
  r.pwr = r.door && dc;
  const bool was = r.on; r.on = r.pwr && r.sel != RS_OFF;
  if (r.on != was || r.sel != k_last) {                         // power on, another mode: the present total stands in PRESEL, nothing runs
    if (r.on) { r.presel = tot_ind(); dh8::log("dh8d: refuel panel: selector %d, %.0f on board", r.sel, r.presel); }
    r.run = r.armed = false; r.wait = -1; r.abort_t = 0; r.test_t = -1; k_last = r.sel;
  }
  r.master = r.on; r.mv_closed = r.pwr && !r.master;

  // ---- keys
  const int lt = (int)std::lround(clamp(lvg(lo_test), -1, 1)); static int lt_was = 0, kt_was = 0;
  const int kt = tn - k_t[RK_TEST] < 0.3 ? 1 : tn - k_t[RK_RESET] < 0.3 ? -1 : 0;
  const int key = lt != lt_was && lt ? lt : kt != kt_was ? kt : 0; lt_was = lt; kt_was = kt;
  if (r.on && key == 1 && r.test_t < 0) r.test_t = 0;
  if (r.on && key == -1) {
    if (r.run || r.wait > 0) { r.abort_t = 5; dh8::log("dh8d: refuel panel: RESET, operation aborted"); }
    r.run = r.armed = false; r.wait = -1; r.presel = tot_ind();
  }
  if (r.test_t >= 0 && (r.test_t += t) >= 6) r.test_t = -1;
  if (r.abort_t > 0) { r.abort_t -= t; r.presel = tot_ind(); }
  preset(t);

  // ---- preselected operation
  const bool pre = r.sel == RS_PRE_REFUEL || r.sel == RS_PRE_DEFUEL, def = r.sel > 0;
  const bool ind[2] = {lvg(lf_qty[0]) < 0.5, lvg(lf_qty[1]) < 0.5};
  double (&tgt)[2] = fill_to;
  if (r.on && pre && r.armed && !r.run && !k_dir && r.wait > 0 && (r.wait -= t) <= 0) {
    r.wait = -1;
    if (ind[0] && ind[1]) {                                    // without both quantities the computer cannot stop at an amount
      const double want = r.presel / unit(), h = want / 2, a = S.fu.tank_kg[0], b = S.fu.tank_kg[1];
      if (!def) { tgt[0] = std::fmax(a, h); tgt[1] = std::fmax(b, h); if (a > h) tgt[1] = std::fmax(b, want - a); else if (b > h) tgt[0] = std::fmax(a, want - b); }
      else { tgt[0] = std::fmin(a, h); tgt[1] = std::fmin(b, h); if (a < h) tgt[1] = std::fmin(b, want - a); else if (b < h) tgt[0] = std::fmin(a, want - b); }
      r.run = std::fabs(r.presel - tot_ind()) > 5;
      if (r.run) dh8::log("dh8d: refuel panel: %s to %.0f", def ? "defuelling" : "refuelling", r.presel);
    }
  }
  if (!(r.on && pre)) r.run = false;

  // ---- valves, lights and flow of each tank
  const bool hlcu = cbp(CB_FUEL_HLCU);
  bool want[2]; int open = 0; const double press = r.hose && parked ? r.psi : 0, flow = !def ? (press >= 20 ? FLOW_KG * std::sqrt(press / 50) : 0) : r.hose && parked ? 1 : 0;
  for (int i = 0; i < 2; i++) {
    const double kg = S.fu.tank_kg[i];
    const bool hls = hlcu && lvg(lf_hls[i]) < 0.5, prechk = r.sw[i] == 2 || tn < pre_t[i] || tn - k_t[RK_PRE1 + i] < 0.3;
    const bool full = hls && (prechk || kg >= FULL_KG - 0.5);
    want[i] = r.on && r.sw[i] != 0 && lvg(lf_sov[i]) < 0.5 && (def || !full) && (pre ? r.run && (def ? kg > tgt[i] + 0.3 : kg < tgt[i] - 0.3) : true);
    if (!def && press < 20 && r.hose) want[i] = false;
    r.lvl[i] = approach(r.lvl[i], want[i] ? 1 : 0, 1, t);
    open += r.lvl[i] > 0.5;
  }
  bool any = false;
  for (int i = 0; i < 2; i++) {
    const double kg = S.fu.tank_kg[i], share = open == 2 ? 0.5 : 0.7;
    const bool ac = eqp(i ? EQ_AUX_PUMP2 : EQ_AUX_PUMP1);
    r.pump[i] = r.on && def && r.hose && parked && r.lvl[i] > 0.5 && ac && kg > 20;
    double f = def ? -flow * (S.fu.aux_pump[i] ? 1.6 : 0.8) : flow * share;
    f *= r.master ? r.lvl[i] : 0;
    if (def && kg < 5) f = 0;
    if (!def && pre && f > 0) f = std::fmin(f, std::fmax(0, tgt[i] - kg) / std::fmax(t, 1e-3));      // the last litres
    r.dump[i] = r.on && !def && press >= 20 && (r.dump[i] || r.lvl[i] > 0.5);      // the fuel pressure opens the vent / dump valve, it stays open as long as it stands
    r.shut[i] = r.pwr && r.lvl[i] < 0.5;                       // these lights work with the selector at OFF too
    if (r.grav & (1 << i)) f += 2;
    r.spill[i] = f > 0 && kg >= FULL_KG - 0.6;
    if (f != 0) fuel_add(i, r.spill[i] ? 0 : f * t);
    r.flow[i] = f; any = any || r.lvl[i] > 0.02 || want[i];
  }
  if (r.run && !want[0] && !want[1] && !any) {                 // both valves shut: at the amount, or stopped by the switches or full tanks
    const bool done = std::fabs(r.presel - tot_ind()) <= 20, off = r.sw[0] == 1 && r.sw[1] == 1;
    if (done || off) { r.run = r.armed = false; dh8::log("dh8d: refuel panel: finished with %.0f, %.0f was set", tot_ind(), r.presel); }
  }

  // ---- indicator
  const double q[3] = {std::round(S.fu.tank_kg[0] * unit() / 10) * 10, std::round(S.fu.tank_kg[1] * unit() / 10) * 10, r.presel};
  for (int i = 0; i < 3; i++) {
    char *b = r.txt[i]; const size_t n = sizeof r.txt[i];
    if (!r.on) b[0] = 0;
    else if (r.test_t >= 0) std::snprintf(b, n, "%s", r.test_t < 2 ? "#" : r.test_t < 4 ? "%" : "");
    else if (i == 2 && r.abort_t > 0) std::snprintf(b, n, "ABORT");
    else if (i < 2 && !ind[i]) std::snprintf(b, n, "----");
    else std::snprintf(b, n, "%.0f", q[i]);
  }
  const auto code = [](char c) { return c >= '0' && c <= '9' ? c - '0' + 1 : c == '-' ? 11 : c == 'A' ? 12 : c == 'B' ? 13 : c == 'R' ? 14 : c == 'T' ? 15 : c == 'O' ? 1 : c == '#' ? 16 : c == '%' ? 17 : 0; };
  for (int i = 0; i < 3; i++) {
    const char *s = r.txt[i]; int v = 0;
    if (*s == '#' || *s == '%') for (int k = 0; k < 5; k++) v = v * 32 + code(*s);
    else for (int k = 0; k < 5 && *s; k++, s++) v = v * 32 + code(*s);
    lvs(lo_r[i], v);
  }
  lvs(lo_r[3], !r.on || r.test_t >= 4 ? 0 : r.test_t >= 2 ? 17 : r.test_t >= 0 ? 16 : units_lb() ? 1 : 2);
  lvs(lo[0], r.on ? q[0] : -1); lvs(lo[1], r.on ? q[1] : -1); lvs(lo[2], r.on ? q[2] : -1);
  lvs(lo[3], (r.mv_closed ? 1 : 0) + (r.shut[0] ? 2 : 0) + (r.shut[1] ? 4 : 0) + (r.dump[0] ? 8 : 0) + (r.dump[1] ? 16 : 0));
  lvs(lo[4], r.flow[0]); lvs(lo[5], r.flow[1]); lvs(lo[6], (r.spill[0] ? 1 : 0) + (r.spill[1] ? 2 : 0)); lvs(lo[7], r.run ? 1 : 0); lvs(lo[8], std::fmax(0, r.wait));
}

// ---- state slots (keep.h)
DH8D_KEEP(refuel) {
  KEEP(fill_to);
  if (!k.gnd) return;
  k.block("panel", &RFL, sizeof RFL); KEEP(shown);
  if (!k.save) for (int i = 0; i < I_N; i++) lvs(li[i], shown[i]);
}
// ---- end of state slots

}  // namespace dh8d

DH8D_SYSTEM(refuel, ::dh8d::O_FUEL + 1, ::dh8d::init, ::dh8d::update)
