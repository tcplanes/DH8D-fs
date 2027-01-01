#include <cmath>
#include <cstdio>
#include "efb.h"
#include "../keep.h"
#include "../ahrs.h"
#include "../sys.h"
#include "../rec.h"
#include "../pwr.h"
#include "../refuel.h"
#include "../../core/core_int.h"

namespace dh8d {
namespace efb {

static AV a_fq[2] = {{"FUEL TANK LEFT MAIN QUANTITY", "gallons", 0}, {"FUEL TANK RIGHT MAIN QUANTITY", "gallons", 0}};
static AV a_vz{"VELOCITY BODY Z", "feet per second", 0}, a_vx{"VELOCITY BODY X", "feet per second", 0};
static AV a_ry{"ROTATION VELOCITY BODY Y", "radians per second", 0};
static AV a_park{"BRAKE PARKING POSITION", "bool", 0};
static AV a_rud{"RUDDER PEDAL POSITION", "position", 0}, a_till{"STEER INPUT CONTROL", "percent over 100", 0};
static const double KG_PER_GAL = 3.039;
double FUEL_TGT = 2500;
static bool g_chocks = false, g_refuel = false;
static double g_panel_close_at = -1;          // FUELING ON: refuel panel closes at this time (-1 = not open / open while refuelling)
static bool g_panel_open = false;

double door_pos(int i) { return i >= 0 && i < N_DOORS ? clamp(DOORS.pos[i], 0, 1) : 0; }
bool door_unlocked(int i) { return i >= 0 && i < N_DOORS && DOORS.unlk[i]; }
bool door_failed(int i) { return i >= 0 && i < N_DOORS && DOORS.fail[i]; }
const char *door_label(int i) { return door_name(i); }
bool door_toggle(int i) {
  if (i < 0 || i >= N_DOORS) return false;
  const bool open = !(door_wanted(i) || DOORS.fail[i]);     // an open, opening or unlocked door is closed / secured
  const char *why = door_request(i, open);
  if (why) { toast(T_WARN, "%s: %s", door_name(i), why); return false; }
  return true;
}
bool gpu_on(int k) { return k < 0 ? gpu_on(0) || gpu_on(1) : SX.gpu[k] || gpu_conn(k); }
void gpu_set(int k, bool on) {
  if (on && !stopped_on_ground()) { toast(T_WARN, "Ground power only on the ground, stopped"); return; }
  for (int i = 0; i < 2; i++) if (k < 0 || k == i) dh8d::gpu_set(i, on);
  const char *n = k < 0 ? "Ground power" : k ? "AC ground power" : "DC ground power";
  if (on) toast(T_INFO, "%s connected: select %s EXT PWR on the overhead", n, k < 0 ? "DC and AC" : k ? "AC" : "DC"); else toast(T_INFO, "%s removed", n);
}
bool chocks_on() { return g_chocks; }
void chocks_set(bool on) {
  if (on && !stopped_on_ground()) { toast(T_WARN, "Chocks only on the ground, stopped"); return; }
  g_chocks = on;
}
bool nose_lock_on() { return lget("DH8D_NOSE_LOCK") > 0.5; }
void nose_lock_set(bool on) {
  if (!stopped_on_ground()) { toast(T_WARN, "Nose gear ground lock only on the ground, stopped"); return; }
  lset("DH8D_NOSE_LOCK", on ? 1 : 0);
  toast(on ? T_WARN : T_INFO, on ? "Nose gear ground lock engaged - stow the handle before departure" : "Nose gear ground lock stowed");
}
static void panel_open() { if (!g_panel_open) { g_panel_open = true; lset("DH8D_FUELING_PANEL", 1); } g_panel_close_at = -1; }
double fuel_now() { return (a_fq[0].get() + a_fq[1].get()) * KG_PER_GAL; }
bool refueling() { return g_refuel; }
bool fueling_panel() { return g_panel_open; }
void refuel_start(bool instant) {
  if (!stopped_on_ground()) { toast(T_WARN, "Refuelling only on the ground, stopped"); return; }
  FUEL_TGT = clamp(FUEL_TGT, 0, FUEL_MAX);
  if (RFL.door || RFL.grav) rfl_close();            // this service works on its own: the panel worked by hand is closed first
  if (instant) {
    double cur = fuel_now();
    double tgt = std::fmax(cur, FUEL_TGT);   // never defuels
    a_fq[0].set(tgt / 2 / KG_PER_GAL); a_fq[1].set(tgt / 2 / KG_PER_GAL);
    panel_open(); g_panel_close_at = now() + 10;     // the panel is opened for the fuel figures and closed again (estimate)
    toast(T_OK, "Fuel on board: %s", wfmt(tgt));
    return;
  }
  if (fuel_now() >= FUEL_TGT - 5) { toast(T_INFO, "Fuel already at or above the target"); return; }
  g_refuel = true;
  panel_open();
  toast(T_INFO, "Refuelling to %s", wfmt(FUEL_TGT));
}

// ---- pushback tug -------------------------------------------------------------------------------------------------------
static const double kWheelbase = 13.94 / 0.3048;
static const double kSteerMax = 60;                 // deg nose-wheel angle at full turn (estimate, tow-bar limit)
static const double kSpdNorm = 3.0, kSpdSlow = 1.5; // kt (estimate: walking pace)
static const double kAcc = 0.6;                     // kt/s (estimate)
Tug TUG;
static double g_push_warn_t = -100, g_chock_warn_t = -100, g_last_u = 0;
bool tug_connect(bool on) {
  if (on) {
    if (TUG.state) return true;
    if (!stopped_on_ground()) { toast(T_WARN, "Tug only on the ground, stopped"); return false; }
    if (g_chocks) { toast(T_WARN, "Remove the wheel chocks before pushback"); return false; }
    if (lget("DH8D_EFB_PUSH") > 0.5) { toast(T_WARN, "The MSFS tug is attached - release it first"); return false; }
    TUG.state = 1; TUG.v = 0; TUG.moving = false;
    toast(T_INFO, "Tug connected - release the parking brake, then Start");
    return true;
  }
  if (!TUG.state) return true;
  if (std::fabs(TUG.v) > 0.05) { toast(T_WARN, "Stop the tug before disconnecting"); return false; }
  TUG.state = 0; TUG.moving = false; TUG.v = 0;
  toast(T_OK, "Tug disconnected - tow bar removed");
  return true;
}
void tug_start() {
  if (!TUG.state && !tug_connect(true)) return;
  TUG.moving = true;
  if (a_park.get() > 0.5) { g_push_warn_t = now(); toast(T_WARN, "Parking brake set - the tug cannot move the aircraft"); }
}
void tug_stop() { TUG.moving = false; }
static void tug_update() {
  const double t = dt();
  if (TUG.state && (!S.on_ground || (!TUG.moving && std::fabs(TUG.v) < 0.05 && S.gs > 3))) {   // airborne / taxied away
    TUG.state = 0; TUG.moving = false; TUG.v = 0;
    toast(T_WARN, "Tow bar disconnected - aircraft moving under its own power");
  }
  const bool park = a_park.get() > 0.5;
  double want = 0;
  if (TUG.state && TUG.moving && !park && !g_chocks) want = (TUG.fwd ? 1 : -1) * (TUG.slow ? kSpdSlow : kSpdNorm);
  if (TUG.state && TUG.moving && park && now() - g_push_warn_t > 15) { g_push_warn_t = now(); toast(T_WARN, "Tug stalled: release the parking brake"); }
  TUG.v = approach(TUG.v, want, kAcc, t);
  // steering: tablet setting, or the rudder pedals / tiller when chosen and deflected
  double s = TUG.steer_set;
  if (TUG.pedals) {
    const double p = clamp(a_rud.get(), -1, 1), k = clamp(a_till.get(), -1, 1), j = std::fabs(k) > std::fabs(p) ? k : p;
    if (std::fabs(j) > 0.05) s = j;
  }
  TUG.steer = approach(TUG.steer, clamp(s, -1, 1), 0.25, t);
  if (TUG.state && (std::fabs(TUG.v) > 0.01 || std::fabs(g_last_u) > 0.01)) {
    const double u = TUG.v * 1.68781;                                  // ft/s, + forward
    // nose-wheel angle: tail right while pushing back = wheel right (+); towing forward the same wheel angle turns the nose right
    const double delta = TUG.steer * kSteerMax * 3.14159265358979 / 180;
    a_vz.set(u); a_vx.set(0);
    a_ry.set(u * std::tan(delta) / kWheelbase);
    g_last_u = u;
  }
  lset("DH8D_TUG_STATE", TUG.state ? (std::fabs(TUG.v) > 0.05 ? 2 : 1) : 0);
  lset("DH8D_TUG_SPEED", TUG.v);
  lset("DH8D_TUG_STEER", TUG.steer);
}
void pushback_toggle() {   // the MSFS tug (toolbar pushback, straight back)
  if (TUG.state) { toast(T_WARN, "Own tug connected - disconnect it first"); return; }
  if (gsx_pushing()) { toast(T_WARN, "The ground services tug is connected"); return; }
  if (g_chocks) { toast(T_WARN, "Remove the wheel chocks before pushback"); return; }
  if (!stopped_on_ground() && !lget("DH8D_EFB_PUSH")) { toast(T_WARN, "Pushback only from a stand"); return; }
  kev("TOGGLE_PUSHBACK");
  lset("DH8D_EFB_PUSH", lget("DH8D_EFB_PUSH") > 0.5 ? 0 : 1);
}

// ---- chocks: hold + warning ---------------------------------------------------------------------------------------------
static void chocks_update() {
  bool hold = false;
  if (g_chocks && S.on_ground) {
    if (S.gs > 0.2) { a_vz.set(0); a_vx.set(0); hold = true; }
    const bool power = PW.pl[0] > 0.35 || PW.pl[1] > 0.35;
    if ((power || hold) && a_park.get() < 0.5 && now() - g_chock_warn_t > 20) {
      g_chock_warn_t = now();
      toast(T_WARN, "Wheel chocks in place - remove them before taxi (Ground Services & Panel States)");
    }
  }
  lset("DH8D_GND_CHOCK_HOLD", hold ? 1 : 0);
}

static void battery_note() {
  static int said = 0;
  const Elec &e = S.el;
  const bool fed = e.dc_gen_on[0] || e.dc_gen_on[1] || e.dc_ext || e.ac_ext || e.apu_gen_on;
  const double soc = std::fmin(e.soc_main, e.soc_aux);
  if (fed || !e.dc_any() || !S.on_ground) { if (soc > 0.6 || fed) said = 0; return; }
  const int lv = soc < 0.25 ? 2 : soc < 0.5 ? 1 : 0;
  if (lv <= said) return;
  said = lv;
  toast(T_WARN, "Batteries at %.0f %%: use ground power or the APU before an engine start", soc * 100);
}

// an alignment of the attitude units spoiled by moving off early: one note, the flags on the displays stay until the key is pushed
static void align_note() {
  static bool said = false; const bool a = AH[0].spoiled, b = AH[1].spoiled;
  if ((a || b) && !said) toast(T_WARN, "AHRS%s moved during the alignment: %s, then push ATT/HDG ALIGN", a && b ? "" : a ? " 1" : " 2", S.on_ground ? "stand still" : "fly straight and level");
  said = a || b;
}

void ground_update() {
  battery_note();
  align_note();
  refuel_notes();
  if (!S.on_ground) g_chocks = false;
  if ((gpu_conn(0) || gpu_conn(1)) && S.on_ground && S.gs > 3) { gpu_clear(); toast(T_WARN, "Ground power cable pulled - aircraft moved"); }
  if (GAIR.conn && S.on_ground && S.gs > 3) { GAIR.conn = false; lset("DH8D_GND_AIR", 0); toast(T_WARN, "Air unit hose pulled - aircraft moved"); }
  lset("DH8D_GND_CHOCKS", g_chocks ? 1 : 0);
  chocks_update();
  tug_update();
  if (g_panel_open && g_panel_close_at >= 0 && now() >= g_panel_close_at) { g_panel_open = false; g_panel_close_at = -1; lset("DH8D_FUELING_PANEL", 0); }
  if (!g_refuel) return;
  if (!stopped_on_ground()) { g_refuel = false; g_panel_close_at = now() + 20; return; }
  const double rate = 8.0 * dt();                       // kg per frame (both tanks)
  double l = a_fq[0].get() * KG_PER_GAL, r = a_fq[1].get() * KG_PER_GAL;
  const double half = FUEL_TGT / 2;
  if (l < half) l = std::fmin(half, l + rate / 2);
  if (r < half) r = std::fmin(half, r + rate / 2);
  a_fq[0].set(l / KG_PER_GAL); a_fq[1].set(r / KG_PER_GAL);
  if (l >= half - 0.5 && r >= half - 0.5) {
    g_refuel = false; g_panel_close_at = now() + 20;   // hose off, panel closed by the fueller (estimate)
    toast(T_OK, "Refuelling complete: %s", wfmt(l + r));
  }
}

// ---- state slots (keep.h)
DH8D_KEEP(ground) {
  KEEP(FUEL_TGT);
  if (k.gnd) { KEEP(g_chocks); if (!k.save) { g_refuel = false; g_panel_open = false; g_panel_close_at = -1; } }
}
// ---- end of state slots

}  // namespace efb
}  // namespace dh8d
