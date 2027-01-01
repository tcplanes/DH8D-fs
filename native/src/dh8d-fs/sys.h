// dh8d-fs: private state + helpers of the aircraft systems (elec / apu / fire / fuel / hyd / air / ice / lights /
// gear / doors / cwp). Published shared state lives in dh8d.h (Elec, Fuel, Hyd, Air, Ice, Warn); this header holds
// systems-only detail that the displays may also read.
#pragma once
#include "dh8d.h"

namespace dh8d {

// second legend of a two-legend switchlight (spec "legend"[1], e.g. FAIL / LO PRESS / HOT / WARN / FAULT / DISCH /
// STARTING): written to L:DH8D_LT2_<ID> 0..1 by cwp.cpp after the dim / test pass (same rules as lamp()).
void lamp2(Ctl c, double v);
void lamp3(Ctl c, double v);                 // third legend of its own: L:DH8D_LT3_<ID> (PTU CNTRL: green pressure bar)
double lamp2_raw(Ctl c);

// APU (apu.cpp). Also published in S.en.apu_rpm / apu_egt / apu_run / apu_gen / apu_bleed / apu_fire for the displays.
struct Apu {
  int state;            // 0 OFF, 1 BIT (PWR pressed, self test), 2 READY, 3 STARTING, 4 RUN, 6 RUN-DOWN, 7 FAIL
  double bit_t, start_t;
  bool pwr, fuel_valve, gen_avail, fail;
  double a_starter;     // starter current from the DC system (A)
};
extern Apu SA;

// fire protection (fire.cpp): two shared engine bottles (FWD, AFT), one APU bottle
struct Fire {
  bool bottle_used[2], apu_bottle_used, test_fire, test_fault, armed[2], apu_armed;
  bool det[2], apu_det;       // fire detected (engine loops / APU)
  bool test_eng[2];           // FIRE TEST held at ENGINE 1 / ENGINE 2 (that engine's handle + fire lights, FAULT A / B)
  bool apu_test; double apu_test_t;
  bool smoke[2], smoke_test[2];        // detector signal (real smoke) / detector test
  bool bagg_arm[2], bagg_low[2];       // baggage FWD / AFT BTL ARM, FWD / AFT BTL LOW (own high-rate bottle; the shared metered bottle)
  bool bagg_used[2], bagg_lrd;         // high-rate bottle fired; metered bottle empty
  bool bagg_extg[2];                   // SMOKE / EXTG switchlight lit for the compartment
  bool vent_closed;                    // aft baggage VENT INLT / VENT OTLT valves closed
  bool lrd_low;                        // low pressure in the low rate bottle shared by both compartments
  bool fuel_vlv_open[2], hyd_vlv_open[2];
  bool fuel_cut[2], hyd_cut[2];
};
extern Fire SF;

// aural / system sound L:vars. One-shots are counters: SND plays on every increment.
void aural_pulse(const char *lvar);              // one-shot: increments L:<lvar>
void aural_state(const char *lvar, double v);    // loop / running state 0..1

constexpr double BATT_USE = 0.95;   // usable part of the rated battery capacity (40 / 40 / 17 Ah), estimate
struct SysFlags {
  // elec.cpp
  bool batt_caut[3];         // MAIN / AUX / STBY BATTERY: battery off its main feeder (switch OFF, bus fault) or not charging
  bool batt_hot[3];          // MAIN / AUX / STBY BAT HOT (battery temperature > 65 C)
  double batt_t[3];          // battery temperatures (C), MFD ELEC page (also L:DH8D_BATT_T_MAIN / _AUX / _STBY)
  bool dc_gen_caut[2], ac_gen_caut[2];   // #x DC GEN / #x AC GEN: generator off line
  bool dc_gen_hot[2], ac_gen_hot[2];     // #x DC GEN HOT / #x AC GEN HOT
  bool tru_caut[2], tru_hot[2];          // L / R TRU, L / R TRU HOT
  bool dc_bus_caut;          // DC BUS: a MAIN DC bus is faulted (isolated)
  bool main_bus_fault[2];    // L / R MAIN DC bus faulted
  bool main_open[2];         // L / R MAIN DC bus cut off from its generator without a short: services lost, no DC BUS caution
  bool ac_bus_caut[2];
  bool ext_dc_low, ext_dc_trip;   // DC GPU below 27.5 V (crew: batteries OFF) / above 31.5 V (EXT tripped off line)
  // apu.cpp
  bool apu_caut;             // APU caution: APU FAIL (automatic shutdown / start failure) or APU GEN overheat
  bool apu_gen_oht, apu_bl_hot, apu_starter_lt;   // APU GEN OHT advisory, APU bleed overheat, STARTER advisory
  bool apu_fuel_closed;      // APU FUEL VALVE CLOSED advisory (APU PWR on and valve shut)
  // fire.cpp
  bool check_fire_det;       // CHECK FIRE DET warning: detection loop fault or fire-detection test
  bool fault_a[2], fault_b[2];   // engine detection loop FAULT A / FAULT B advisories (lit by the test too)
  bool fuel_vlv_closed[2], hyd_vlv_closed[2];   // FUEL VALVE CLOSED / HYD VALVE CLOSED advisories (fire handle / empty)
  bool apu_btl_low, apu_btl_arm;                // APU BTL LOW / APU BTL ARM advisories
  // fuel.cpp
  bool tank_low[2];          // #x TANK FUEL LOW (< 130 kg in the tank)
  bool fltr_bypass[2];       // #x FUEL FLTR BYPASS
  bool imbalance;            // > 272 kg between the tanks: ED [BALANCE] + amber quantities
  bool fuel_temp_abn[2];     // fuel heater outlet temperature outside 0 .. 71 C
  bool xfer_valve_open, xfer_fail;   // transfer valves (MFD VALVE OPEN / CLOSED), transfer valve failure
  double fuel_htr_t[2];      // fuel heater outlet temperature (C)
  // hyd.cpp
  bool eng_hyd_pump[2];      // #x ENG HYD PUMP: engine-driven pump output below 1500 psi
  bool hyd_iso_vlv[2];       // #x HYD ISO VLV: low quantity, isolation valve closed (#1: brakes + inbd spoilers, #2: gear,
                             //   NWS, outbd spoilers, park brake charging)
  bool hyd_hot[2];           // #1 / #2 HYD FLUID HOT (> 107 C)
  bool stby_pump_hot, hyd3_pump, ptu_fail;     // #1 STBY HYD PUMP HOT, # 3 HYD PUMP, PTU CNTRL FAIL advisory
  double p_stby;             // standby power unit (STBY HYD PRESS) output, psi (also L:DH8D_HYD_P_STBY)
  double p_brk, p_gear;      // #1 brake supply / #2 gear-NWS-park supply behind the isolation valves (psi)
  // air.cpp
  bool pack_hot[2], duct_hot[2];   // CABIN PACK HOT / FLT COMPT PACK HOT, CABIN DUCT HOT / FLT COMPT DUCT HOT
  bool press_fault;          // pressurization FAULT annunciator (auto controller failed: use MAN)
  // ice.cpp
  bool deice_press, deice_timer;          // DEICE PRESS (boot air < 15 psi: engines stopped, or while inflating), DEICE TIMER
  bool prop_deice;           // PROP DEICE (heater / timer fault, or a propeller not turning with PROP selected airborne)
  bool wshld_hot, wshld_ctrl, side_wdo_hot, ice_det_fail;
  bool eng_adpt_heat[2], pitot_heat[3];   // ENG ADPT HEAT x, PITOT HEAT 1 / 2 / STBY (switch off or heater failed)
  bool intake_open[2];       // engine intake bypass door open + heater on (OPN / HTR advisory)
  double deice_psi[2];       // boot air pressure #1 / #2 dial (psi)
  // airframe.cpp
  bool ldg_gear_inop;        // LDG GEAR INOP: down-select inhibited, or gear not locked down 30 s after selection
  bool nws_caut, wow_caut, touched_rwy, antiskid[2], gear_alt_ext;   // NOSEWHEEL STEERING, WT ON WHEELS, TOUCHED RUNWAY,
                             //   INBD / OUTBD ANTI-SKID, gear extended by the alternate system (no retraction, no NWS)
  // lights.cpp / doors.cpp
  bool emer_lts_disarmed, fuselage_doors;
  bool hyd3_auto;            // HYD #3 isolation valve opened automatically (No. 1 / No. 2 pressure lost, both engines out)
  double acc3;               // #3 accumulator pressure (psi, upstream of the isolation valve; also L:DH8D_HYD_ACC3)
  bool rud_off[2];           // lower (#1) / upper (#2) rudder actuator shut off: RUD 1 / RUD 2 PUSH OFF pressed
  bool splr_off[2];          // inboard (SPLR 1) / outboard (SPLR 2) roll spoilers shut off with PUSH OFF
  bool splr_gnd_caut[2];     // ROLL SPLR INBD / OUTBD GND: pair not extended in ground mode, or still up at TAXI
  bool splr_gnd[2];          // inboard / outboard spoilers extended in ground mode (lift dump)
  bool splr_outbd_lock;      // outboard roll spoilers locked out (above 170 kt, back in below 165 kt)
  double splr_roll;          // rolling moment of an uncommanded spoiler panel, as a share of full aileron (+ right wing down), fctl.cpp -> fcs.cpp
  double splr[4];            // roll spoiler panels 0..1: LO, LI, RI, RO (also L:DH8D_SPLR_LO / _LI / _RI / _RO)
  bool splr_outbd_fault;     // SPLR OUTBD: outboard pair not locked out above 185 kt / not back below 150 kt, or no
  bool splr_press_lo[2];
  bool hyd_fsov_hot[2];      // engine hydraulic shut-off valve closed by fluid overheat (135 C)
  bool ptrim_alert;
  double afcs_trim_t;        // time of the last trim command of the AFCS (offload, flap 15 -> 35 compensation): not a trim switch
  bool fcs_ecu_off;          // FCS ECU breakers out / 90 s self test after a reset (cb.cpp)
  bool rud_ctrl;
  bool flap_power;
  bool flap_drive;
  bool fans_fail_cool;       // avionics cooling fans failed (FANS FAIL on the ED)
  bool hot_displays;         // displays above 70 C (HOT DISPLAYS on the ED)
  double adc_ias[3];         // KIAS of air data computer 1 / 2 and of the standby instrument (iced pitot probe ice.cpp, faults airdata.cpp)
  double adc_alt_err[2];     // altitude error of air data computer 1 / 2, ft (airdata.cpp)
  double emer_pull;          // EMERG BRAKE lever pulled part of the way, 0..1 (L:DH8D_EMER_PULL, hyd.cpp); PARK = EMER_BRAKE
  bool probe_lost[3];        // no usable pitot / static pressure for air data computer 1 / 2, standby instrument (airdata.cpp)
  double ahrs_err[2][3];     // pitch / bank / heading error of AHRS 1 / 2, deg (airdata.cpp)
  bool ias_split;            // the two airspeeds more than 17 kt apart: no speed schedule in the flight control computers (airdata.cpp)
  bool sens_mis[5];          // comparators IAS / ALT / PITCH / ROLL / HDG: the two units disagree (airdata.cpp)
  double maint_t;            // time of "Repair all" on the tablet (efb_fail.cpp): faults that wait for a crew reset are gone too, repaired()
  bool ptu_nopress;          // PTU selected for 5 s and No. 2 still without pressure (no failure of the unit itself), hyd.cpp
  bool lock_clr[4];
  bool gpu[2], ext_ac_rej;   // ground power at the receptacles: [0] DC, [1] AC; AC unit out of limits (not accepted)
  double cab_leak_ext;       // extra cabin leak (equivalent outflow-valve opening 0..1) from other systems, 0 = none (air.cpp)
  bool nose_lock;            // nose gear ground lock engaged: handle on the left of the nose pulled out and turned (airframe.cpp)
  double trim_key_t;         // time of the last step of a pitch trim switch, cockpit or hardware (hwbtn.cpp, fcs.cpp)
};
extern SysFlags SX;
// ground power units, 0 = DC (left forward fuselage), 1 = AC (right nacelle): elec.cpp
void gpu_set(int k, bool on);
bool gpu_conn(int k);        // connected by hand (tablet, L:var); SX.gpu[k] = power at the receptacle, the stand supply included
void gpu_clear();
// conditioned air from the ground (air.cpp): enters through a check valve behind the packs and feeds both supply ducts. L:DH8D_GND_AIR = connected
struct GndAir {
  bool conn = false;         // hose connected
  static constexpr double target = 21;   // C, the unit holds the cabin at this
  double supply = 0;         // C, air at the connection
  double flow = 0;           // 0..1, same scale as Air::flow
};
extern GndAir GAIR;
inline bool repaired() { return SX.maint_t > 0 && now() - SX.maint_t < 1; }   // true for 1 s after "Repair all"
int adc_unit(int side);
int ahrs_unit(int side);
double alt_at(double mb), adc_alt(int unit);   // altimeter 1 with another setting; altitude of ADC 1 / 2 (0 / 1) with its panel setting and error, ft (airdata.cpp)
double side_alt(int side);   // indicated altitude, ft

}  // namespace dh8d
