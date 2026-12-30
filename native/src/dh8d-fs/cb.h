// dh8d-fs: equipment power + circuit breakers (cb.cpp). Every modelled piece of equipment draws its power
// from ONE bus through ONE circuit breaker (dual-fed units have two), so a bus loss or a pulled / tripped breaker takes out
// exactly that equipment.
//  Buses: battery essential services on L / R ESS, side convention elsewhere (#1 left, #2 right).
//  L:DH8D_CB_<KEY>  0 = in, 1 = out (pulled by the crew / EFB maintenance page, or tripped). Writable by cockpit nodes.
//  L:DH8D_FAIL_CB_<KEY> = 1: short in that circuit -> the breaker trips 0.2 s after it is in and its bus is live (and again
//   after every reset while the fault stays).
//  L:DH8D_CB_OUT = number of breakers out, L:DH8D_CB_TRIPPED = number tripped (tests / EFB).
//  The light breakers follow the left / right circuit-breaker panel layout (grid, rating, bus section):
//   exterior lights are DC only; each lamp pair is split across two buses
//   (approach L on L SEC / R on R MAIN, flare L on L MAIN / R on R SEC), the nose-gear taxi light needs TAXI PWR + TAXI
//   CONT (L MAIN), the landing-light relays LDG CONT 1 (L MAIN, left lamps) / LDG CONT 2 (R MAIN, right lamps;
//   estimate).
//  The whole breaker panels. Table = spec/breakers.json (tools/gen_cb.py -> cb.gen.h, cb_tab.gen.h): 354 breakers on
//   the four panels L, R (lower left / right), AV (avionics, behind the captain) and AC (115 V AC, behind the first officer).
//   Every breaker carries its load on its bus and takes its function with it. Rules here:
//   - avionics panel sections hang on the AVIONIC FEEDERS of the lower panels; the battery power sections on the batteries;
//   - thermal trip: (current / rating)^2 with 50 s time constant, trips at 1.32 (holds 115 %, 200 % about 20 s, 400 % about 4 s);
//     short circuit (L:DH8D_FAIL_CB_<KEY> = 1) after 0.2 s, overload (= 2, twice the rating) by the thermal rule;
//   - a tripped breaker does not hold while it is hot; one reset is allowed, cb_resets() counts them;
//   - functions that end with a breaker through the failure logic of their system: lv_force() (dh8d_core.cpp) on L:DH8D_FAIL_* hooks.
#pragma once
#include "dh8d.h"
#include "cb.gen.h"

namespace dh8d {

enum Bus : int { B_L_ESS, B_R_ESS, B_L_MAIN, B_R_MAIN, B_L_SEC, B_R_SEC, B_STBY, B_BATT, B_AC_L, B_AC_R, B_ACCF_L, B_ACCF_R,
                 B_BATT_L, B_BATT_R, B_COUNT };   // battery power sections of the left / right panel
const char *bus_name(int b);
double bus_v(int b);        // DC V / AC V of a bus
bool bus_live(int b);       // DC > 18 V, AC > 100 V

struct CbDef {
  const char *key;          // L:DH8D_CB_<key>
  const char *name;         // breaker legend
  int bus;                  // Bus
  const char *grid;         // place on the panel ("" = program fuse without a place)
  double amps;              // typical draw while the equipment works (A)
  const char *fail;         // L:DH8D_FAIL_CB_<key> (literal: smoke_fail greps the hook names)
  int panel, col, row;      // 0 L, 1 R, 2 AV, 3 AC, -1 fuse; column from the left; row from the bottom (AC: from the top, 0 based)
  double rating;            // A
  int est;                  // 1 = place or words not proven
  const char *sys;          // what stops when it is out
  const char *leg;          // legend, one line of the panel per line
  int lo;                   // 1 = feeds something this aircraft does not show: it loads its bus and nothing else
};
struct CbPlug { int panel, col, row; const char *name; };   // closed holes with words (options not fitted)
extern const CbDef CBD[CB_COUNT];
extern const CbPlug CBPLUG[];
extern const int CBPLUG_N;
const char *cb_panel(int cb);   // panel name of the breaker's group
bool cb_in(int cb);             // breaker closed (not pulled, not tripped)
bool cb_tripped(int cb);        // out because it tripped (white collar after a trip, EFB shows TRIPPED)
void cb_set(int cb, bool in);   // crew / EFB: push in (true) or pull (false)
bool cbp(int cb);               // breaker in AND its bus live = the equipment has power
// feeder groups (parallel breakers of a section): number still in, 0 = section dead
enum Feed : int { CF_L_MAIN, CF_R_MAIN, CF_L_SEC, CF_R_SEC, CF_L_ESS, CF_R_ESS, CF_ESS_TIE, CF_ABATT, CF_MBATT, CF_AV_LM, CF_AV_LE, CF_AV_RM, CF_AV_RE };
int cb_feed(int f);
double cb_v(int cb);            // voltage behind the breaker (0 = out or bus dead)
// true = the function on these breakers (one supply or two) has no power although a bus of them is live = the breakers did it.
// With every bus dead the rules of the system itself hold.
bool cb_off(int a, int b = -1, int c = -1);
double cb_amps(int cb);         // current through the breaker now, A
double cb_heat(int cb);         // thermal state, 1.32 = trips; above 1.0 a tripped breaker does not hold
int cb_resets(int cb);          // pushed in again after a trip (once)
void cb_poll();                 // elec.cpp at the start of its frame: reads the variables
bool cb_restore(int cb, int st);   // panel state restore: 1 pulled, 2 tripped

// equipment power (one call per consumer; dual-fed units handled here)
enum Eq : int {
  EQ_ED, EQ_MFD1, EQ_MFD2, EQ_PFD1, EQ_PFD2, EQ_ISI, EQ_FMS1, EQ_FMS2, EQ_ARCDU1, EQ_ARCDU2,
  EQ_VHF1, EQ_VHF2, EQ_NAV1, EQ_NAV2, EQ_XPDR, EQ_TCAS, EQ_GPWS, EQ_WXR, EQ_AFCS,
  EQ_STALL1, EQ_STALL2, EQ_PUSHER, EQ_FLAPS_CONT, EQ_HYD_PWR_XFER, EQ_DC_BUS_TIE,
  EQ_FUEL_QTY1, EQ_FUEL_QTY2, EQ_FUEL_TEMP1, EQ_FUEL_TEMP2, EQ_XFER_VLV, EQ_AUX_PUMP1, EQ_AUX_PUMP2, EQ_TRU_L, EQ_TRU_R,
  EQ_POS_LTS, EQ_STORM_LTS, EQ_SIGNS, EQ_CB_LTS, EQ_LDG_APPR, EQ_LDG_FLARE, EQ_TAXI_LTS, EQ_WING_LTS, EQ_LOGO_LTS, EQ_ACOL_LTS,
  // one entry per lamp of a pair (the four above without _R = the left lamp; appended: DH8D_EQP_B bits 20..23)
  EQ_LDG_APPR_R, EQ_LDG_FLARE_R, EQ_WING_LTS_R, EQ_LOGO_LTS_R,
  // the breakers the non-normal checklists name; DH8D_EQP_B bits 24..30
  EQ_AIL_TRIM, EQ_RUD_TRIM, EQ_FCS_ECU, EQ_PDEICE_CONT, EQ_PA_AMP, EQ_FDR, EQ_AIRSTAIR,
  EQ_COUNT
};
bool eqp(int eq);
bool pa_amp();              // passenger address amplifier: PA + cabin chimes (cb.cpp; L:DH8D_FAIL_PA_AMP, breaker reset)
bool pa_relay();            // emergency lights on: PA amplifier, ARCDU 1, pilot's audio channel and the attendants' handsets on the battery bus (breaker PA EMER PWR)

// fuel indications for the displays (fuel.cpp)
struct FuelInd {
  bool qty_valid[2];        // tank quantity indication powered and not failed (L:DH8D_FAIL_FUEL_QTY1 / 2)
  bool balance;             // [BALANCE] advisory on the ED (imbalance > 272 kg, both quantities valid; flashes)
  bool temp_valid[2];       // ED fuel (heater outlet) temperature indication powered
  double htr_t[2];          // fuel heater outlet temperature, C (ED digits: red > 71, yellow < 0)
  double burn_more[2];      // kg the engine model has burnt beyond the MSFS flow, still to be taken from the tanks (engines.cpp adds, fuel.cpp takes)
  double ff_err[2];         // fuel metering error from contamination past a bypassed filter (fraction, engines.cpp applies it)
};
extern FuelInd FI;

// electrical load bookkeeping (cb.cpp sums the working equipment per bus; elec.cpp uses it): A
constexpr double CB_BASE_ESS = 9.5, CB_BASE_MAIN = 6;   // A: contactors, relays, control units without a breaker of their own (estimate)
struct ElecLoad { double ess, main_l, main_r, sec, ess_l, ess_r, sec_l, sec_r; };   // ess: both essential buses + battery sections; sec: L + R SECONDARY (fed from MAIN or the TRUs)
ElecLoad cb_loads();        // ess with the services that have no breaker of their own (CB_BASE_ESS)
void cb_update();           // called by elec.cpp at the end of its frame (trips, L:vars)

}  // namespace dh8d
