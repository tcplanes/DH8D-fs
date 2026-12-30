// dh8d-fs: flight data recorder, cockpit voice recorder, emergency locator transmitter, weather radar
// control panel. State published by recorders.cpp / wxr.cpp for the warning logic and the displays.
#pragma once
#include "dh8d.h"

namespace dh8d {

struct Rec {
  // flight data recorder
  bool fdr_pwr, fdr_run, fdr_fail, fdr_test;
  bool fdr_caut;
  int events;                                  // EVENT markers stored this flight
  // cockpit voice recorder
  bool cvr_run, cvr_test, cvr_test_ok;
  int cvr_erased;                              // bulk erases done
  // emergency locator transmitter (own battery)
  bool elt_tx, elt_auto;                       // transmitting, started by the G switch (until RESET & TEST)
};
extern Rec REC;

// weather radar control panel: state 0 OFF, 1 warm-up (WAIT), 2 SBY, 3 WX, 4 MAP, 5 TST
struct Wxr {
  int state; double warm_t;
  double tilt;                                 // antenna tilt, deg (+ up), -15 .. +15
  double gain;                                 // receiver gain 0..1 (1 = calibrated)
  bool var_gain;                               // gain knob out of the calibrated detent (VAR)
  bool rct, tgt, stab_off, sect;               // functions in effect (after the mode gating)
};
extern Wxr WXR;

// conditions other systems supply to the warning items (dispmsg.cpp)
struct DispMsg { bool pwrplant, af_test_fail, fadec_du, yd_not_centered, elev_asym; };
extern DispMsg DM;

}  // namespace dh8d

namespace dh8d {

// doors (doors.cpp). Index = the MFD DOORS page order.
//  0 forward passenger airstair (left)   1 aft passenger door (left)   2 aft baggage door   (MSFS interactive points 0..2)
//  3 forward baggage door (right)        4 forward right emergency exit (Type II/III)        5 aft right service door
//  6 forward internal baggage door (cabin side of the forward compartment: INTERNAL BAGG DOOR caution, not on the DOORS page)
enum { DR_AIRSTAIR, DR_AFT_PAX, DR_AFT_BAGG, DR_FWD_BAGG, DR_EMER_EXIT, DR_SVC_AFT, DR_INT_BAGG,
       DR_NOSE_LU, DR_NOSE_LL, DR_NOSE_RU, DR_NOSE_RL, DR_N };   // 7..10 nose compartments (left / right, upper / lower): ground crew only, no door sensor, not on the DOORS page
struct Doors {
  double pos[DR_N];      // 0 closed .. 1 open
  bool unlk[DR_N];       // proximity sensors: not closed and locked (open, or a door-unlocked failure)
  bool fail[DR_N];       // door-unlocked failure hook active (L:DH8D_FAIL_FUSELAGE_DOORS / _DOOR_* / _INTERNAL_BAGG_DOOR)
  int mask;              // bit i = unlk[i] for the external doors 0..5 (FUSELAGE DOORS warning, S.wa.doors_open)
  int unlk_air_mask;     // external doors unlocked while airborne (for the pressurisation owner: possible leak)
};
extern Doors DOORS;
const char *door_request(int i, bool open);
bool door_wanted(int i);                // open or on its way there
const char *door_name(int i);
bool door_moving(int i);

}  // namespace dh8d

namespace dh8d {

// exceedance recorder + airframe logbook (exceed.cpp), per airframe (A:ATC ID) in the work
// file dh8d_techlog_<REG>.txt; shown on the EFB Failures & Maintenance > Maintenance tab (efb_maint.cpp).
enum ExcKind { EX_VMO, EX_VFE, EX_VLO, EX_VLE, EX_ALT_GEAR, EX_TYRE, EX_G_POS, EX_G_NEG, EX_HARD_LDG, EX_OVW_LDG, EX_TAIL,
               EX_GEAR_FLAP_ALT, EX_VA, EX_AP_LOW, EX_TRQ, EX_ITT, EX_NH, EX_NP, EX_OIL_P, EX_OIL_T, EX_STARTER,
               EX_TO_TIME, EX_HOT_START, EX_SHUTDOWN, EX_APU_STARTER, EX_APU_AMBIENT,   // appended: saved logs keep their numbers
               EX_KIND_N };
struct TlEntry {
  int seq, kind, eng;          // eng 0 = airframe, 1 / 2 = engine
  double peak, limit, dur;     // worst value, its limit (units per kind: kt, g, fpm, kg, ft, %, C, rpm, psi, s), seconds
  int y, mo, d; double utc;    // UTC date / time of day (s) at the start
  double alt, ias;             // at the start
  bool open;                   // not signed off by maintenance yet
};
struct FlightRec {
  int y, mo, d;                // UTC date of the block-off
  char from[8], to[8];         // OFP airports when known, else "----"
  double out, off, on, in;     // UTC time of day (s)
  double block_s, flight_s;    // durations
  double rate_fpm, ldg_g;      // touchdown sink rate and peak g
  bool oooi_clr;               
};
constexpr int EXC_MAX = 64, FLIGHT_MAX = 200;
struct TechLog {
  char reg[16];                // airframe (A:ATC ID; "DH8D" when the sim gives none)
  bool loaded;
  double air_s, block_s;       // totals: airframe flight time, block time
  int cycles, landings;
  double eng_s[2], apu_s;      // running time
  int eng_starts[2], apu_starts;
  int nexc, nflt, seq;
  TlEntry exc[EXC_MAX];         // oldest first
  FlightRec flt[FLIGHT_MAX];      // oldest first
  int phase;                   // 0 parked, 1 taxi out (block off), 2 airborne, 3 landed (taxi in)
};
extern TechLog TLOG;
const char *exc_name(int kind);    // short name ("VMO", "HARD LANDING" ...)
const char *exc_unit(int kind);      // "" = a record without a value (shown as "recorded")
int exc_open();                    // open (not signed off) entries
void exc_signoff_all();            // maintenance: inspection done, all open entries closed (saved)
void techlog_save();
int oooi_list(const FlightRec **out, int max);   
void oooi_clear();

}  // namespace dh8d
