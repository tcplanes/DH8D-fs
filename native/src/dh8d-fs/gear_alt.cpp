// Alternate landing gear extension, the parts the crew works with.
//  Ceiling compartment above the co-pilot: door (guard of GEAR_ALT_REL). Fully open it puts the gear lines to return: the normal system neither extends
//   nor retracts. Behind it the MAIN release handle (L:DH8D_GEAR_ALT_REL = pull, 0..1), on a cable, pulled down.
//  Floor compartment beside the co-pilot's seat: door (L:DH8D_GEAR_ALT_EXT_DOOR). Fully open it connects the hand pump to the main gear's own extension
//   actuators. Under it the NOSE release handle (L:DH8D_GEAR_NOSE_REL = pull, 0..1), pulled up, the pump socket and the down-lock lights.
//  A handle follows the pull and stands at each catch until the force has built up: first the door hooks, near the end of the travel the up-lock. The force
//   grows with the air load (18 kg at rest, 41 kg at 185 kt); let go too early, the catch holds and the pull starts again with half of the force. A spring
//   winds the cable in when the handle is let go; what has been released stays released until gear_alt_reset().
//  Hand pump: the handle is kept behind the co-pilot (L:DH8D_GEAR_PUMP_HDL 0 stowed, 1 in the socket). It goes in only through the open floor door, and the
//   door does not close over it. L:DH8D_GEAR_ALT_PUMP rising edge = one stroke; the lever takes 0.6 s for it. Against locked legs, or with the up-locks still
//   closed, it goes stiff after a short way.
//  Drawn positions: L:DH8D_GEAR_CDOOR_POS, DH8D_GEAR_FDOOR_POS (doors), DH8D_GEAR_ALT_REL_POS, DH8D_GEAR_NOSE_POS (handles), DH8D_GEAR_PUMP_POS (lever), all 0..1.
//  Doors 0.7 s, handle travel 0.55 s without load, rewind 0.4 s.
#include "gear_alt.h"
#include "keep.h"
#include <algorithm>
#include <cmath>
#include "sys.h"

namespace dh8d {

GearAlt GA;

namespace {
struct Pull { double x = 0, eff = 0; };
Pull hm, hn;
double cpos = 0, fpos = 0, pump_x = 0, line = 0;
int want = 0; bool down = false, pump_last = false, hdl_last = false, first = true;
int lv_split = -1, lv_nose, lv_fdoor, lv_pump, lv_hdl, lv_cp, lv_fp, lv_mp, lv_np, lv_pp;

double go(double v, double to, double r) { return v < to ? std::fmin(to, v + r) : std::fmax(to, v - r); }

void pull(Pull &p, double cmd, double kg, double x1, bool &free1, double x2, bool &free2, double t) {
  if (cmd < p.x - 1e-6 || cmd < 0.02) { p.x = std::fmax(cmd < 0.02 ? 0 : cmd, p.x - t / 0.4); if (p.eff > 0) p.eff = std::fmax(0, p.eff - t * 1.25); return; }
  double to = std::fmin(cmd, p.x + t / 0.55);
  const double at = !free1 ? x1 : !free2 ? x2 : 2;                       // the next catch on the way
  if (to >= at) {
    p.eff += t / (!free1 ? 0.10 + 0.30 * kg / 41 : 0.25 + 0.75 * kg / 41);
    to = at + 0.03 * std::fmin(1, p.eff);                                // the cable stretches
    if (p.eff >= 1) { (free1 ? free2 : free1) = true; p.eff = 0; }
  }
  p.x = std::fmin(1, to);
}
}  // namespace

void gear_alt_reset() { GA.doors_m = GA.legs_m = GA.doors_n = GA.legs_n = false; GA.strokes = 0; }
int gear_alt_bits() { return (GA.doors_m ? 1 : 0) | (GA.legs_m ? 2 : 0) | (GA.doors_n ? 4 : 0) | (GA.legs_n ? 8 : 0); }
void gear_alt_restore(int b) {
  GA.doors_m = b & 1; GA.legs_m = b & 2; GA.doors_n = b & 4; GA.legs_n = b & 8; GA.strokes = b & 2 ? kAltStrokes : 0;
  if (GA.doors_n) S.hy.door[0] = 1;
  if (GA.doors_m) S.hy.door[1] = S.hy.door[2] = 1;
}

void gear_alt_step(double t, bool mains_free, bool mains_locked) {
  if (lv_split < 0) {
    lv_split = lv("DH8D_GEAR_ALT_SPLIT"); lv_nose = lv("DH8D_GEAR_NOSE_REL"); lv_fdoor = lv("DH8D_GEAR_ALT_EXT_DOOR"); lv_pump = lv("DH8D_GEAR_ALT_PUMP");
    lv_hdl = lv("DH8D_GEAR_PUMP_HDL"); lv_cp = lv("DH8D_GEAR_CDOOR_POS"); lv_fp = lv("DH8D_GEAR_FDOOR_POS"); lv_mp = lv("DH8D_GEAR_ALT_REL_POS");
    lv_np = lv("DH8D_GEAR_NOSE_POS"); lv_pp = lv("DH8D_GEAR_PUMP_POS");
  }
  GA.split = lvg(lv_split) > 0.5;
  bool fopen = lvg(lv_fdoor) > 0.5, hdl = lvg(lv_hdl) > 0.5;
  const bool copen = cover(GEAR_ALT_REL) > 0.5;
  // handle and floor door: one stops the other, whichever moved last goes back
  if (hdl && !fopen) {
    if (!first && hdl_last) { lvs(lv_fdoor, 1); fopen = true; } else { lvs(lv_hdl, 0); hdl = false; }
  }
  hdl_last = hdl;
  if (first) { cpos = copen; fpos = fopen; first = false; }
  cpos = go(cpos, copen, t / 0.7); fpos = go(fpos, fopen, t / 0.7);
  GA.cdoor = cpos > 0.9; GA.fdoor = fpos > 0.9 || !GA.split;
  GA.handle = (hdl && fpos > 0.9) || !GA.split;

  const double q = clamp(S.ias / 185, 0, 1.1), kg = S.hy.wow ? 18 : 18 + 23 * q * q;
  pull(hm, GA.cdoor ? clamp(ctl(GEAR_ALT_REL), 0, 1) : 0, kg, 0.45, GA.doors_m, 0.88, GA.legs_m, t);
  pull(hn, GA.split && GA.fdoor ? clamp(lvg(lv_nose), 0, 1) : 0, kg, 0.39, GA.doors_n, 0.88, GA.legs_n, t);
  if (!GA.split) { GA.doors_n = GA.doors_m; GA.legs_n = GA.legs_m; }
  GA.stowed = hm.x < 0.02 && hn.x < 0.02;

  // hand pump: down 0.35 s, up 0.25 s; the fluid moves the mains only while they are free of their up-locks and not yet locked down
  const bool p = lvg(lv_pump) > 0.5;
  if (p && !pump_last && GA.handle) want = std::min(want + 1, 3);
  pump_last = p;
  if (!GA.handle) { want = 0; down = false; line = 0; }
  const bool open = mains_free && !mains_locked;
  if (want > 0 && !down && pump_x <= 0.02) down = true;
  if (down) {
    const double end = open || line < 1 ? 1 : 0.22;
    pump_x = std::fmin(end, pump_x + t / 0.35);
    if (pump_x >= end) { if (end == 1) { if (open) GA.strokes++; else line = 1; } want--; down = false; }
  } else if (!(p && want == 0)) pump_x = std::fmax(0, pump_x - t / 0.25);            // held down until the button is let go
  if (open) line = 0;
  GA.stiff = GA.handle && line >= 1;

  lvs(lv_cp, cpos); lvs(lv_fp, fpos); lvs(lv_mp, hm.x); lvs(lv_np, hn.x); lvs(lv_pp, pump_x);
}

// ---- state slots (keep.h)
DH8D_KEEP(gear_alt) {
  KEEP(GA.cdoor, GA.fdoor, GA.doors_m, GA.legs_m, GA.doors_n, GA.legs_n, GA.stowed, GA.handle, GA.stiff, GA.strokes);
}
// ---- end of state slots

}  // namespace dh8d
