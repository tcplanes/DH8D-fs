// dh8d-fs warnings: trigger logic of every warning / caution / advisory in warn.h. Runs after all systems, the stall / TCAS / EGPWS
// modules and before cwp.cpp.
//  - Each item = its own condition from the aircraft state OR the training failure hook L:DH8D_FAIL_<ID> (= 1).
//  - Published: L:DH8D_W_<ID> / L:DH8D_C_<ID> / L:DH8D_A_<ID> (0 / 1, written on change). The CWP items are gated by the CWP
//    power (ESS buses) + 2 s self test, and lit by the CAUT lamp test; the advisories by the ADVSY lamp test.
//  - Test / maintenance switches also work through L:vars: DH8D_CWP_TEST_SW (1 CAUT / 2 ADVSY), DH8D_ADC_TEST (1 / 2),
//    DH8D_APU_FIRE_TEST, DH8D_SMOKE_TEST_FWD / _AFT, DH8D_ANTISKID_OFF / DH8D_ANTISKID_TEST, DH8D_PUSHER_OFF, DH8D_ELEV_TRIM_OFF,
//    DH8D_GEAR_DN_INHIBIT, DH8D_FUELING_PANEL, DH8D_INT_BAGG_DOOR_OPEN, DH8D_BOOT_AIR_ISO, DH8D_ENG_FIRE_PB1 / 2 (ENGINE FIRE light press).
#include "warn.h"
#include "rec.h"
#include "sys.h"
#include "ahrs.h"
#include "cb.h"
#include "pwr.h"
#include "afcs.h"
#include "refuel.h"
#include "keep.h"
#include <cstdio>
#include <cstring>

namespace dh8d {
// remembered between frames and stored with a state (end of the file)
static bool fans_cold = false;

const WDef kWarn[W_COUNT] = {
#define DH8D_WX_DEF(ID, LEG, K, R, C, F) {#ID, LEG, K, R, C, (unsigned short)(F)},
  DH8D_WARN_ITEMS(DH8D_WX_DEF)
#undef DH8D_WX_DEF
};
WarnState WS;

int warn_find(const char *legend) {
  if (!legend) return -1;
  for (int i = 0; i < W_COUNT; i++) if (!std::strcmp(kWarn[i].legend, legend)) return i;
  return -1;
}

static int lv_out[W_COUNT], lv_fail[W_COUNT];
static double last_out[W_COUNT];
static AV a_flaps{"FLAPS HANDLE INDEX", "number", 0}, a_flap_deg{"TRAILING EDGE FLAPS LEFT ANGLE", "degrees", 0};
static AV a_park{"BRAKE PARKING POSITION", "bool", 0}, a_ghandle{"GEAR HANDLE POSITION", "bool", 0};
static AV a_dh{"DECISION HEIGHT", "feet", 0};

// test / maintenance L:vars + failure hooks of the system files
enum PL { P_TEST_SW, P_ADC_TEST, P_APU_FIRE_TEST, P_SMOKE_TEST_FWD, P_SMOKE_TEST_AFT, P_ASKID_OFF, P_ASKID_TEST, P_PUSHER_OFF,
          P_TRIM_OFF, P_GEAR_DN_INH, P_FUELING, P_INT_BAGG, P_BOOT_ISO, P_FIRE_PB1, P_FIRE_PB2, P_FLTR1, P_FLTR2,
          P_FADEC1, P_FADEC2, P_DUCT_FD, P_DUCT_CAB, P_TCAS_TEST, P_COUNT };
static const char *kPL[P_COUNT] = {"DH8D_CWP_TEST_SW", "DH8D_ADC_TEST", "DH8D_APU_FIRE_TEST", "DH8D_SMOKE_TEST_FWD", "DH8D_SMOKE_TEST_AFT",
  "DH8D_ANTISKID_OFF", "DH8D_ANTISKID_TEST", "DH8D_PUSHER_OFF", "DH8D_ELEV_TRIM_OFF", "DH8D_GEAR_DN_INHIBIT", "DH8D_FUELING_PANEL",
  "DH8D_INT_BAGG_DOOR_OPEN", "DH8D_BOOT_AIR_ISO", "DH8D_ENG_FIRE_PB1", "DH8D_ENG_FIRE_PB2", "DH8D_FAIL_FUEL_FLTR1", "DH8D_FAIL_FUEL_FLTR2",
  "DH8D_FAIL_FADEC1", "DH8D_FAIL_FADEC2", "DH8D_DUCT_T_FD", "DH8D_DUCT_T_CAB", "DH8D_TCAS_TEST"};
static int lp[P_COUNT], lv_tot[2] = {-1, -1};
static double P(int i) { const double v = lvg(lp[i]); return v == v ? v : 0; }

// timers / latches
static double gear_dis_t = 0, adc_t = 0, askid_t = 0, gen_load_t[2], acg_t = -1; static bool acg_was = false;
static double pw_t = 0;
static bool touched = false;

static void init() {
  for (int i = 0; i < W_COUNT; i++) {
    char n[64];
    const char k = kWarn[i].kind == WK_W ? 'W' : kWarn[i].kind == WK_C ? 'C' : 'A';
    std::snprintf(n, sizeof n, "DH8D_%c_%s", k, kWarn[i].id); lv_out[i] = lv(n);
    std::snprintf(n, sizeof n, "DH8D_FAIL_%s", kWarn[i].id); lv_fail[i] = lv(n);
    last_out[i] = -1;
  }
  for (int i = 0; i < P_COUNT; i++) lp[i] = lv(kPL[i]);
  lv_tot[0] = lv("DH8D_FAIL_FADEC_TOTAL1"); lv_tot[1] = lv("DH8D_FAIL_FADEC_TOTAL2");
  WS = WarnState{};
}

static void update() {
  const double t = dt();
  const Elec &e = S.el; const Eng &en = S.en; const Hyd &h = S.hy; const Air &ai = S.ai; const Ice &ic = S.ic; const Fuel &fu = S.fu;
  const bool pwr = e.v_l_ess > 18 || e.v_r_ess > 18;
  pw_t = pwr ? pw_t + t : 0;
  WS.live = pw_t > 2;                                   // CWP self test: legends stay out 2 s after power-up
  const bool gnd = S.on_ground, air = !gnd;
  const bool ac_l = e.v_ac_l > 100, ac_r = e.v_ac_r > 100, ac_any = ac_l || ac_r;
  // 3-position switches (position 0 / 1 = OFF / 2) read directly as well as their mapped L:vars (model behaviours)
  const int pos_tsw = (int)std::lround(ctl(CWP_TEST_SW)), pos_adc = (int)std::lround(ctl(ADC_TEST)), pos_smk = (int)std::lround(ctl(SMOKE_TEST));
  const int tsw = pos_tsw == 2 ? 1 : pos_tsw == 0 ? 2 : (int)std::lround(P(P_TEST_SW)), mode = (int)std::lround(ctl(PANEL_LT_MODE));
  WS.test_caut = pwr && (on(CWP_TEST) || tsw == 1);
  WS.test_advsy = pwr && (mode == 2 || tsw == 2);
  const int adc = pos_adc == 2 ? 1 : pos_adc == 0 ? 2 : (int)std::lround(P(P_ADC_TEST));   // positions: TEST 2 / OFF / TEST 1
  const bool adc_test = pwr && gnd && (adc == 1 || adc == 2);
  adc_t = adc_test ? adc_t + t : 0;
  const bool stall_t1 = on(STALL_TEST1) && gnd && pwr, stall_t2 = on(STALL_TEST2) && gnd && pwr;
  const bool apu_ftest = P(P_APU_FIRE_TEST) > 0.5 && pwr;
  // BAGGAGE AFT TEST 1 / OFF / 2 = AFT compartment in both positions; FWD = its own push button (L:DH8D_SMOKE_TEST_FWD)
  const bool smoke_tf = P(P_SMOKE_TEST_FWD) > 0.5 && pwr, smoke_ta = (P(P_SMOKE_TEST_AFT) > 0.5 || pos_smk == 0 || pos_smk == 2) && pwr;
  const double fl_idx = a_flaps.get();
  bool c[W_COUNT] = {};
  auto F = [&](int i) { return lvg(lv_fail[i]) > 0.5; };

  c[W_DC_GEN1] = SX.dc_gen_caut[0]; c[W_DC_GEN2] = SX.dc_gen_caut[1];
  c[W_AC_GEN1] = SX.ac_gen_caut[0]; c[W_AC_GEN2] = SX.ac_gen_caut[1];
  for (int i = 0; i < 2; i++) {                         // generator overheat: sustained overload (> 110 % for 2 min)
    const double ld = i ? e.load_ac2 : e.load_ac1;
    gen_load_t[i] = ld > 1.1 ? gen_load_t[i] + t : std::fmax(0, gen_load_t[i] - t);
  }
  c[W_AC_GEN1_HOT] = gen_load_t[0] > 120 || SX.ac_gen_hot[0]; c[W_AC_GEN2_HOT] = gen_load_t[1] > 120 || SX.ac_gen_hot[1];
  c[W_DC_GEN1_HOT] = SX.dc_gen_hot[0]; c[W_DC_GEN2_HOT] = SX.dc_gen_hot[1];
  c[W_L_AC_BUS] = SX.ac_bus_caut[0]; c[W_R_AC_BUS] = SX.ac_bus_caut[1];
  c[W_L_TRU] = SX.tru_caut[0]; c[W_R_TRU] = SX.tru_caut[1]; c[W_L_TRU_HOT] = SX.tru_hot[0]; c[W_R_TRU_HOT] = SX.tru_hot[1];
  c[W_EXT_DC_LOW] = SX.ext_dc_low || SX.ext_dc_trip;
  c[W_DC_BUS] = SX.dc_bus_caut;                                  // a MAIN DC bus faulted (not a plain battery power-up)
  c[W_MAIN_BATTERY] = SX.batt_caut[0]; c[W_AUX_BATTERY] = SX.batt_caut[1]; c[W_STBY_BATTERY] = SX.batt_caut[2];
  c[W_MAIN_BAT_HOT] = SX.batt_hot[0]; c[W_AUX_BAT_HOT] = SX.batt_hot[1]; c[W_STBY_BAT_HOT] = SX.batt_hot[2];
  c[W_EMER_LTS_DISARMED] = SX.emer_lts_disarmed;
  c[W_EMER_LT_ON] = S.wa.emer_lt;
  // ------------------------------------------------------------------ engines / propellers
  for (int i = 0; i < 2; i++) {
    // ENG OIL PRESS: below 44 psi, also with the engine stopped
    c[i ? W_ENG2_OIL_PRESS : W_ENG1_OIL_PRESS] = en.oil_p[i] < 44 || (i && cb_off(CB_ENG2_OILP));   // the No. 2 switch has a breaker (ENG 2 MAIN OIL PRESS)
    // ENG FADEC FAIL (total loss, engine shuts down in engines.cpp) supersedes the ENG FADEC caution. The WARN hook
    // L:DH8D_FAIL_ENGn_FADEC_FAIL drives PWR's L:DH8D_FAIL_FADEC_TOTALn so the engine effect follows.
    {
      static bool drove[2];
      const bool hk = F(i ? W_ENG2_FADEC_FAIL : W_ENG1_FADEC_FAIL);
      if (hk || drove[i]) { lvs(lv_tot[i], hk ? 1 : 0); drove[i] = hk; }
    }
    c[i ? W_ENG2_FADEC_FAIL : W_ENG1_FADEC_FAIL] = PW.fadec_fail[i];
    c[i ? W_ENG2_FADEC : W_ENG1_FADEC] = PW.c_fadec[i] && !PW.fadec_fail[i] && !F(i ? W_ENG2_FADEC_FAIL : W_ENG1_FADEC_FAIL);
    c[i ? W_PEC2 : W_PEC1] = PW.c_pec[i];
    c[i ? W_ENG2_HOT : W_ENG1_HOT] = PW.c_eng_hot[i];
    const bool main_pump = en.running[i] || en.nh[i] > 14;   // light out at NH 14-15
    c[i ? W_ENG2_FUEL_PRESS : W_ENG1_FUEL_PRESS] = fu.lo_press[i] || (!main_pump && !fu.aux_pump[i]) || SF.fuel_cut[i];
    c[i ? W_ENG2_FIRE : W_ENG1_FIRE] = en.fire[i];
    c[i ? W_ENG2_HANDLE_LT : W_ENG1_HANDLE_LT] = en.fire[i] || SF.test_eng[i];          // only the tested engine
    c[i ? W_ENG2_VALVES_CLOSED : W_ENG1_VALVES_CLOSED] = SX.fuel_vlv_closed[i] || SX.hyd_vlv_closed[i] || SX.hyd_fsov_hot[i];
    c[i ? W_INTAKE2_HTR : W_INTAKE1_HTR] = ic.intake_htr[i];
    c[i ? W_ENG_ADPT_HEAT_2 : W_ENG_ADPT_HEAT_1] = SX.eng_adpt_heat[i];
  }
  c[W_ENG1_FADEC] = c[W_ENG1_FADEC] || (P(P_FADEC1) > 0.5 && !F(W_ENG1_FADEC_FAIL));
  c[W_ENG2_FADEC] = c[W_ENG2_FADEC] || (P(P_FADEC2) > 0.5 && !F(W_ENG2_FADEC_FAIL));
  c[W_AF_SELECT] = PW.af_select; c[W_AF_ARM] = PW.af_arm; c[W_UPTRIM] = PW.uptrim[0] || PW.uptrim[1];
  c[W_RDC_NP_LDG] = PW.rdc_np_msg;
  c[W_PROP_GND_RANGE] = (PW.zone[0] <= Z_BETA || PW.zone[1] <= Z_BETA) && en.running[0] + en.running[1] > 0;
  // ------------------------------------------------------------------ fire protection
  for (int i = 0; i < 2; i++) {
    const int fa = i ? W_FIRE2_FAULT_A : W_FIRE1_FAULT_A, fb = i ? W_FIRE2_FAULT_B : W_FIRE1_FAULT_B;
    c[fa] = SX.fault_a[i] || SF.test_fault; c[fb] = SX.fault_b[i] || SF.test_fault;   // fire.cpp: tested engine / loop faults
  }
  c[W_BTL_LOW_FWD] = SF.bottle_used[0] && !cb_off(CB_FIRE_BTL_ENG); c[W_BTL_LOW_AFT] = SF.bottle_used[1] && !cb_off(CB_FIRE_BTL_ENG);
  c[W_APU_BTL_LOW] = SX.apu_btl_low;
  // plate valve lamps per engine (handle pulled = FUEL / HYD VALVE CLOSED white on, OPEN green out; pushed in =
  // OPEN green on). FUEL VALVE CLOSED also follows the combined ENGn_VALVES_CLOSED item's other causes for the fuel valve.
  for (int i = 0; i < 2; i++) {
    c[i ? W_ENG2_FUEL_VLV_OPEN : W_ENG1_FUEL_VLV_OPEN] = SF.fuel_vlv_open[i];
    c[i ? W_ENG2_FUEL_VLV_CLOSED : W_ENG1_FUEL_VLV_CLOSED] = SX.fuel_vlv_closed[i];
    c[i ? W_ENG2_HYD_VLV_OPEN : W_ENG1_HYD_VLV_OPEN] = SF.hyd_vlv_open[i] && !SX.hyd_vlv_closed[i];
    c[i ? W_ENG2_HYD_VLV_CLOSED : W_ENG1_HYD_VLV_CLOSED] = SX.hyd_vlv_closed[i] || SX.hyd_fsov_hot[i];
  }
  c[W_FWD_BTL_ARM] = (SF.armed[0] || SF.armed[1]) && !SF.bottle_used[0] && !F(W_BTL_LOW_FWD);   // ARM only for a bottle under pressure
  c[W_AFT_BTL_ARM] = (SF.armed[0] || SF.armed[1]) && !SF.bottle_used[1] && !F(W_BTL_LOW_AFT);
  c[W_APU_FIRE] = SF.apu_det || apu_ftest;
  c[W_APU_FAULT] = apu_ftest;
  c[W_APU_BTL_ARM] = SX.apu_btl_arm || (apu_ftest && !cb_off(CB_FIRE_BTL_APU));   // out once the bottle is fired, also with the fire still burning
  // SMOKE comes from the baggage detectors only: the lavatory detector has no indication on the flight deck (cabin.cpp)
  // detector, bottle and vent valve breakers of the baggage compartments (the same three conditions after the hook pass)
  const bool sdet[2] = {!cb_off(CB_SMOKE_DET1), !cb_off(CB_SMOKE_DET2)}, barm = !cb_off(CB_CARGO_IND) && !cb_off(CB_FIRE_BTL_CGO);
  c[W_SMOKE_FWD] = smoke_tf && sdet[0]; c[W_SMOKE_AFT] = smoke_ta && sdet[1];                       // + DH8D_FAIL_SMOKE_FWD / _AFT hooks below
  c[W_BAGG_VENT] = SF.vent_closed;
  c[W_VENT_INLT_CLSD] = c[W_VENT_OTLT_CLSD] = c[W_BAGG_VENT];
  c[W_BAGG_FWD_BTL_ARM] = SF.bagg_arm[0] || (c[W_SMOKE_FWD] && barm); c[W_BAGG_AFT_BTL_ARM] = SF.bagg_arm[1] || (c[W_SMOKE_AFT] && barm);
  c[W_BAGG_FWD_BTL_LOW] = (SF.bagg_low[0] || SF.lrd_low) && !cb_off(CB_CARGO_IND); c[W_BAGG_AFT_BTL_LOW] = (SF.bagg_low[1] || SF.lrd_low) && !cb_off(CB_CARGO_IND);
  // CHECK FIRE DET: engine fire, detector loop fault, bottle pressure low, APU fire / its test, the detection tests
  // (the fault-loop / smoke items are evaluated with their hooks first, so OR them after the hook pass below)
  // ------------------------------------------------------------------ APU
  c[W_APU_FAIL] = SA.fail || apu_ftest;
  c[W_APU] = SX.apu_caut;
  c[W_APU_GEN_WARN] = en.apu_run && !e.apu_gen_on;          // APU running, its generator not on line (any reason)
  c[W_APU_GEN_OHT] = SX.apu_gen_oht;
  c[W_APU_STARTER] = SA.a_starter > 0 || SX.apu_starter_lt;
  c[W_APU_RUN] = en.apu_run;
  c[W_APU_FUEL_VALVE_OPEN] = SA.fuel_valve && !apu_ftest;
  c[W_APU_FUEL_VALVE_CLOSED] = SX.apu_fuel_closed || apu_ftest || (SA.fail && on(APU_PWR));
  c[W_APU_BL_AIR_OPEN] = ai.apu_bleed_open;
  // ------------------------------------------------------------------ air
  c[W_BLEED1_HOT] = ai.hot[0]; c[W_BLEED2_HOT] = ai.hot[1];
  c[W_FLT_COMPT_DUCT_HOT] = SX.duct_hot[1] || P(P_DUCT_FD) > 88; c[W_CABIN_DUCT_HOT] = SX.duct_hot[0] || P(P_DUCT_CAB) > 88;
  c[W_CABIN_PACK_HOT] = SX.pack_hot[0]; c[W_FLT_COMPT_PACK_HOT] = SX.pack_hot[1];
  c[W_CABIN_PRESS] = ai.pressure_warn;
  c[W_CABIN_ALT_HI] = ai.cab_alt > 10000;
  c[W_FUSELAGE_DOORS] = SX.fuselage_doors || S.wa.doors_open != 0;
  c[W_INTERNAL_BAGG_DOOR] = P(P_INT_BAGG) > 0.5;
  c[W_BAGG_DOOR] = c[W_INTERNAL_BAGG_DOOR];
  // ------------------------------------------------------------------ fuel
  c[W_TANK1_FUEL_LOW] = SX.tank_low[0]; c[W_TANK2_FUEL_LOW] = SX.tank_low[1];          // < 130 kg (fuel.cpp)
  c[W_FUEL_FLTR1_BYPASS] = SX.fltr_bypass[0] || P(P_FLTR1) > 0.5; c[W_FUEL_FLTR2_BYPASS] = SX.fltr_bypass[1] || P(P_FLTR2) > 0.5;
  c[W_FUELING_ON] = P(P_FUELING) > 0.5 || RFL.pwr;                                     // access door of the refuel / defuel panel open with DC at the panel
  c[W_AUX_PUMP1_ON] = fu.aux_pump[0]; c[W_AUX_PUMP2_ON] = fu.aux_pump[1];
  c[W_FUEL_XFER] = fu.xfer;
  c[W_FUEL_IMBALANCE] = SX.imbalance;
  c[W_FUEL_TEMP1] = SX.fuel_temp_abn[0]; c[W_FUEL_TEMP2] = SX.fuel_temp_abn[1]; c[W_XFER_FAIL] = SX.xfer_fail;
  // ------------------------------------------------------------------ hydraulics
  for (int i = 0; i < 2; i++) {
    c[i ? W_ENG2_HYD_PUMP : W_ENG1_HYD_PUMP] = SX.eng_hyd_pump[i];
    c[i ? W_HYD2_ISO_VLV : W_HYD1_ISO_VLV] = SX.hyd_iso_vlv[i];
    c[i ? W_HYD2_FLUID_HOT : W_HYD1_FLUID_HOT] = SX.hyd_hot[i];
    c[i ? W_RUD2_HYD : W_RUD1_HYD] = h.p[i] < 1000 || SF.hyd_cut[i] || SX.rud_off[i];   // + RUD x PUSH OFF (fctl.cpp)
  }
  c[W_HYD3_PUMP] = SX.hyd3_pump;
  c[W_STBY_HYD_PUMP_HOT] = SX.stby_pump_hot;
  c[W_PTU_FAIL] = SX.ptu_fail;
  c[W_STBY_HYD_ON] = h.stby; c[W_HYD3_ISO_OPEN] = h.iso && h.p[2] > 1500;
  // flight controls: spoilers inboard #1, outboard #2; elevator actuators on #1 / #2
  // (pressure at the spoiler actuators: behind the ISO valves and the SPLR 1 / 2 PUSH OFF shut-offs, fctl.cpp)
  c[W_SPLR_OUTBD] = SX.splr_outbd_fault;
  c[W_RUD_CTRL] = SX.rud_ctrl; c[W_FLAP_DRIVE] = SX.flap_drive;   // #1 + #2 hyd lost in flight (fcs.cpp), FCU fault (fctl.cpp)
  // PCU low-pressure switches at 900 psi; the locked-out outboard pair does not count (fctl.cpp)
  c[W_ROLL_SPLR_INBD_HYD] = SX.splr_press_lo[0]; c[W_ROLL_SPLR_OUTBD_HYD] = SX.splr_press_lo[1];
  // ELEVATOR PRESS: all three systems pressurise the elevator actuators at once, i.e. No. 3 pressure while No. 1 and No. 2
  // are normal (HYD #3 ISOL VLV open by hand or failed open); the automatic back-up after a No. 1 / No. 2 loss stays dark
  c[W_ELEVATOR_PRESS] = !SX.hyd3_auto && h.p[2] > 1500 && h.p[0] > 1500 && h.p[1] > 1500;
  // ADC functional test: PITCH TRIM, ELEVATOR FEEL, AVIONICS; IAS / ALT flags on the tested side
  c[W_PITCH_TRIM] = adc_test || std::fabs(ctl(YOKE_TRIM1) - ctl(YOKE_TRIM2)) > 1.5;   // also: the two yoke switches command opposite directions
  c[W_ELEVATOR_FEEL] = adc_test; c[W_AVIONICS] = adc_test;
  c[W_IAS_MISMATCH] = adc_test; const bool adc1_dead = S.el.dc_any() && S.el.v_l_ess < 18;   // ADC 1 is an essential bus service
  c[W_IAS_FAIL_1] = (adc_test && adc == 1) || adc1_dead; c[W_IAS_FAIL_2] = adc_test && adc == 2;
  c[W_ATT_FAIL_1] = c[W_HDG_FAIL_1] = S.el.dc_any() && !AH[0].up;
  c[W_ATT_FAIL_2] = c[W_HDG_FAIL_2] = S.el.dc_any() && !AH[1].up;
  // re-alignment running or spoiled; flux valve failed outside the DG mode (ahrs.cpp)
  if (AH[0].no_att) c[W_ATT_FAIL_1] = true;
  if (AH[1].no_att) c[W_ATT_FAIL_2] = true;
  if (AH[0].no_hdg) c[W_HDG_FAIL_1] = true;
  if (AH[1].no_hdg) c[W_HDG_FAIL_2] = true;
  // comparators of the two air data computers / AHRS (airdata.cpp), e.g. one iced pitot probe
  if (SX.sens_mis[0]) c[W_IAS_MISMATCH] = true;
  c[W_ALT_MISMATCH] = SX.sens_mis[1]; c[W_PITCH_MISMATCH] = SX.sens_mis[2]; c[W_ROLL_MISMATCH] = SX.sens_mis[3]; c[W_HDG_MISMATCH] = SX.sens_mis[4];
  c[W_ALT_FAIL_1] = (adc_test && adc == 1) || adc1_dead; c[W_ALT_FAIL_2] = adc_test && adc == 2;
  c[W_IFC_FAIL] = adc_test;                                                        // WTG 1 / 2 FAIL on the ED
  c[W_FLAP_POWER] = SX.flap_power;                                                 // flap control unit locked out (fctl.cpp)
  // pitch trim in motion (tone) and the AFCS trim messages
  {
    // tone and PUSH OFF light come from the one 3 s monitor of fcs.cpp
    WS.trim_motion = pwr && (F(W_ELEV_TRIM_OFF) || SX.ptrim_alert);
  }
  c[W_MISTRIM] = FMA.mistrim != 0;   // the monitor itself (afcs.cpp), not the message priority
  c[W_AP_DISENG] = S.ap.ap_disc_warn;
  c[W_AFCS_FAIL] = FMA.afcs_fail; c[W_AP_PITCH_TRIM_FAIL] = FMA.ap_trim_fail; c[W_AUTO_TRIM_FAIL] = FMA.auto_trim_fail;
  c[W_CAT2_FAIL] = FMA.cat2_fail; c[W_EXCESS_DEV] = FMA.excess_dev != 0; c[W_CAT2] = FMA.dual_fd;
  c[W_ELEV_TRIM_OFF] = P(P_TRIM_OFF) > 0.5;
  // ------------------------------------------------------------------ ice and rain
  c[W_PITOT_HEAT_1] = SX.pitot_heat[0]; c[W_PITOT_HEAT_2] = SX.pitot_heat[1]; c[W_PITOT_HEAT_STBY] = SX.pitot_heat[2];
  c[W_PROP_DEICE] = SX.prop_deice || (on(PROP_DEICE) && !ic.prop_on);   // a system fault light: not lit just because it is OFF
  c[W_WSHLD_HOT] = SX.wshld_hot; c[W_SIDE_WDO_HOT] = SX.side_wdo_hot; c[W_ICE_DETECT_FAIL] = SX.ice_det_fail; c[W_DEICE_TIMER] = SX.deice_timer;
  c[W_PROPS] = ic.prop_heat[0] || ic.prop_heat[1];
  for (int i = 0; i < 2; i++)
    if (ic.oil_t_low[i]) c[W_OIL_TEMP_LOW_DEICE] = true;   // ice.cpp (65 C in flight, 55 C for 3 min after take-off power)
  c[W_WSHLD_CTRL] = SX.wshld_ctrl;
  c[W_DEICE_BOOTS] = ic.boot_mask != 0;
  c[W_DEICE_PRESS] = SX.deice_press;                                   // BOOT AIR ISO itself is no fault (ice.cpp)
  c[W_ICE_DETECTED] = ic.ice_det;
  c[W_ED_ICE_DETECTED] = ic.ice_det && !ic.ref_spd;
  c[W_ED_ICE_DETECTED_W] = ic.ice_det && ic.ref_spd;                   // white with it
  c[W_INCR_REF_SPEED] = ic.ref_spd;
  // stall protection
  c[W_STALL1_SYST_FAIL] = stall_t1 || W2.spm_fail[0]; c[W_STALL2_SYST_FAIL] = stall_t2 || W2.spm_fail[1];   // SPMs (stall.cpp)
  c[W_PUSHER_SYST_FAIL] = stall_t1 || stall_t2 || P(P_PUSHER_OFF) > 0.5 || W2.pusher_fail;
  // when the last AC generator drops on the ground with no AC external power, both STALL SYST FAIL lights come on for about 1.5 s and PUSHER SYST FAIL
  // for about 2.5 s (estimate), 0.3 s after the AC GEN lights, inside the 0.4 s of their chime: one chime for the whole group. The protection itself
  // is untouched
  {
    const bool acg = e.ac_gen_on[0] || e.ac_gen_on[1];
    if (acg_was && !acg && gnd && pwr && !e.ac_ext) acg_t = 0;
    if (acg || air || !pwr || e.ac_ext) acg_t = -1; else if (acg_t >= 0) acg_t = acg_t > 5 ? -1 : acg_t + t;
    acg_was = acg;
    if (acg_t > 0.3 && acg_t < 1.8) c[W_STALL1_SYST_FAIL] = c[W_STALL2_SYST_FAIL] = true;
    if (acg_t > 0.3 && acg_t < 2.8) c[W_PUSHER_SYST_FAIL] = true;
  }
  c[W_STALL_PUSHER_OFF] = P(P_PUSHER_OFF) > 0.5;
  c[W_STALL] = W2.shaker; c[W_PUSHER] = W2.pusher; c[W_OVERSPEED] = W2.ovspd || (adc_test && adc_t > 5);
  c[W_TO_CONFIG] = W2.to_cfg;
  // ------------------------------------------------------------------ landing gear / brakes
  {
    const bool hdn = a_ghandle.get() > 0.5;
    bool agree = true;
    for (int i = 0; i < 3; i++) agree &= hdn ? h.gear_locked[i] : h.gear[i] < 0.01;
    gear_dis_t = agree ? 0 : gear_dis_t + t;
    c[W_LDG_GEAR_INOP] = SX.ldg_gear_inop || P(P_GEAR_DN_INH) > 0.5;
    c[W_GEAR_FMSAFE] = !agree;
    bool doors = false; for (int i = 0; i < 3; i++) doors |= h.door[i] > 0.02;
    c[W_GEAR_DOOR_OPEN] = doors;
    c[W_GEAR_WARN] = S.wa.gear_horn;
  }
  c[W_NOSE_STEERING] = SX.nws_caut;
  c[W_WT_ON_WHEELS] = SX.wow_caut;
  c[W_STEERING_INOP] = gnd && !h.nws;
  c[W_PARKING_BRAKE] = a_park.get() > 0.5;
  askid_t = P(P_ASKID_TEST) > 0.5 ? (gnd ? 6 : 3) : std::fmax(0, askid_t - t);   // test by L:var; the switch: airframe.cpp
  const bool askid_off = P(P_ASKID_OFF) > 0.5 || ctl(ANTI_SKID) < 0.5;
  c[W_INBD_ANTI_SKID] = SX.antiskid[0] || askid_off || askid_t > 0;
  c[W_OUTBD_ANTI_SKID] = SX.antiskid[1] || askid_off || askid_t > 0;
  c[W_BRAKE_HOT_L] = lamp_raw(BRK_HOT_L) > 0.5; c[W_BRAKE_HOT_R] = lamp_raw(BRK_HOT_R) > 0.5;
  // TOUCHED RUNWAY: fuselage tail contact (pitch beyond the tail-strike angle with the mains on the runway); latched
  if (gnd && S.pitch > 8.5 && S.gs > 20) touched = true;
  if (!pwr) touched = false;
  c[W_TOUCHED_RUNWAY] = touched || SX.touched_rwy;
  // ------------------------------------------------------------------ avionics / recorders / EGPWS / TCAS
  c[W_FLT_DATA_RECORDER] = REC.fdr_caut;
  c[W_PULL_UP] = W2.gpws_warn || W2.terr_warning;
  c[W_GPWS_ALERT] = (W2.gpws_caut || W2.terr_caution) && !c[W_PULL_UP];
  c[W_BELOW_GS] = W2.below_gs || W2.below_gs_cancel;   // on with the alert, and as long as it is cancelled
  c[W_GPWS] = W2.gpws_test || (bus_live(B_L_MAIN) && !cbp(CB_GPWS));      // + EGPWS fault hook; its breaker out
  c[W_TERR_INHIBIT] = W2.terr_inhibit; c[W_GPWS_FLAP_OVRD] = W2.flap_ovrd;
  {
    static int l_gdh = -1; if (l_gdh < 0) l_gdh = lv("DH8D_GPWS_DH");
    const double dh = lvg(l_gdh);   // PFD minimums, not A:DECISION HEIGHT
    c[W_MINIMUMS] = air && dh > 0 && S.ra > 0 && S.ra <= dh;
  }
  c[W_TCAS_TA] = W2.tcas_ta && !W2.tcas_ra; c[W_TCAS_RA] = W2.tcas_ra;
  c[W_TCAS_FAIL] = W2.tcas_fail || (stall_t1 || stall_t2 || adc_test ? std::fmod(now(), 2.0) < 0.3 : false);
  c[W_PRESS_FAULT] = SX.press_fault;
  // display cooling: FANS FAIL on the ED with an engine running while the flight compartment is colder than 5 C (cold
  // soak; clears as it warms), AVIONICS caution on the ground through the rule below
  {
    bool &fans = fans_cold;
    if ((en.running[0] || en.running[1]) && ai.fd_t < 5) fans = true;
    if (ai.fd_t >= 5.5 || !pwr) fans = false;
    c[W_FANS_FAIL] = fans;
  }
  if (SX.fans_fail_cool) c[W_FANS_FAIL] = true;            // avionics cooling fans failed (air.cpp)
  if (SX.hot_displays) c[W_HOT_DISPLAYS] = true;           // displays above 70 C (air.cpp)

  // display / powerplant messages with a condition of their own (dispmsg.cpp); IVSI FAIL follows the air data of a side
  c[W_POWERPLANT] = DM.pwrplant; c[W_AF_TEST_FAIL] = DM.af_test_fail; c[W_FADEC_DU] = DM.fadec_du; c[W_YD_NOT_CENTERED] = DM.yd_not_centered;
  c[W_ELEVATOR_ASYMMETRY] = DM.elev_asym;
  for (int i = 0; i < W_COUNT; i++) if (F(i) && i != W_WSHLD_HOT && i != W_SIDE_WDO_HOT && i != W_DEICE_TIMER && i != W_TCAS_FAIL && i != W_YD_NOT_CENTERED) c[i] = true;
  {  // CHECK PFD / CHECK ED, hook 1 = the display itself: the message goes out while the MFD of that side shows PFD (CHECK ED: MFD 1 on ENG),
     // hook 2 = its data: it stays
    static int l_ck[3] = {-1, -1, -1};
    if (l_ck[0] < 0) { l_ck[0] = lv("DH8D_FAIL_CHECK_PFD1"); l_ck[1] = lv("DH8D_FAIL_CHECK_PFD2"); l_ck[2] = lv("DH8D_FAIL_CHECK_ED"); }
    if (lvg(l_ck[0]) < 1.5 && ctl(MFD1_FMT) < 0.5) c[W_CHECK_PFD1] = false;
    if (lvg(l_ck[1]) < 1.5 && ctl(MFD2_FMT) < 0.5) c[W_CHECK_PFD2] = false;
    if (lvg(l_ck[2]) < 1.5 && std::lround(ctl(MFD1_FMT)) == 3) c[W_CHECK_ED] = false;
  }
  for (int i = 0; i < 2; i++) if (SX.splr_gnd_caut[i]) c[i ? W_ROLL_SPLR_OUTBD_GND : W_ROLL_SPLR_INBD_GND] = true;   // fctl.cpp
  for (int i = 0; i < 2; i++) if (!en.fire[i]) c[i ? W_ENG2_FIRE : W_ENG1_FIRE] = false;   // hook = the fire (fire.cpp detects it)
  if (c[W_ENG1_FADEC_FAIL]) c[W_ENG1_FADEC] = false;
  if (c[W_ENG2_FADEC_FAIL]) c[W_ENG2_FADEC] = false;
  if (c[W_ENG1_FIRE] || c[W_ENG2_FIRE] || c[W_APU_FAULT] || c[W_FIRE1_FAULT_A] || c[W_FIRE1_FAULT_B] || c[W_FIRE2_FAULT_A] || c[W_FIRE2_FAULT_B] ||
      c[W_BTL_LOW_FWD] || c[W_BTL_LOW_AFT] || c[W_APU_BTL_LOW] || c[W_APU_FIRE] || SF.test_fire || SX.check_fire_det) c[W_CHECK_FIRE_DET] = true;
  c[W_BTL_LOW] = c[W_BTL_LOW] || c[W_BTL_LOW_FWD] || c[W_BTL_LOW_AFT];      // ONE engine BTL LOW lamp on the plate
  if (!sdet[0]) c[W_SMOKE_FWD] = false; if (!sdet[1]) c[W_SMOKE_AFT] = false;
  if (c[W_SMOKE_FWD] || c[W_SMOKE_AFT]) { c[W_SMOKE] = true; c[W_SMOKE_EXTG] = true; }
  if (c[W_SMOKE_FWD]) c[W_SMOKE_EXTG_FWD] = true;
  if (c[W_SMOKE_AFT]) c[W_SMOKE_EXTG_AFT] = true;
  if (c[W_SMOKE_FWD] && !SF.bagg_used[0] && barm) c[W_BAGG_FWD_BTL_ARM] = true;
  if (c[W_SMOKE_AFT] && !SF.bagg_used[1] && barm) c[W_BAGG_AFT_BTL_ARM] = true;
  if (c[W_APU_FAIL] || c[W_APU_FIRE] || c[W_APU_GEN_OHT] || c[W_APU_GEN_WARN] || (en.apu_run && !e.apu_gen_on)) c[W_APU] = true;
  if (c[W_GPWS_IF_FAIL]) c[W_GPWS] = true;
  { static int l_dav = -1; if (l_dav < 0) l_dav = lv("DH8D_DISP_AVX");   // ED maintenance advisories (dispmsg.cpp)
    const int dav = (int)lvg(l_dav); if (dav & 2) c[W_IFC_FAIL] = true; if (dav & 1) c[W_AVIONICS] = true; }
  if (c[W_IFC_FAIL] || c[W_HOT_DISPLAYS] || c[W_FANS_FAIL]) c[W_AVIONICS] = true;
  if (!adc_test && (SX.ias_split || F(W_IAS_MISMATCH) || c[W_IAS_FAIL_1] || c[W_IAS_FAIL_2] || c[W_ALT_FAIL_1] || c[W_ALT_FAIL_2]))
    c[W_ELEVATOR_FEEL] = c[W_PITCH_TRIM] = c[W_SPLR_OUTBD] = c[W_RUD_CTRL] = true;
  if (c[W_ATT_FAIL_1] || c[W_ATT_FAIL_2] || c[W_PITCH_MISMATCH] || c[W_ROLL_MISMATCH]) c[W_ELEVATOR_FEEL] = true;
  if (pwr && SX.fcs_ecu_off) c[W_ELEVATOR_FEEL] = c[W_PITCH_TRIM] = c[W_SPLR_OUTBD] = c[W_RUD_CTRL] = true;   // FCS ECU breakers (cb.cpp)
  if (c[W_RA_FAIL]) c[W_GPWS] = true;
  if (c[W_ALT_FAIL_1] || c[W_ALT_FAIL_2] || c[W_ATT_FAIL_1] || c[W_ATT_FAIL_2]) c[W_IVSI_FAIL] = true;
  // ED advisory bits owned here (other writers keep theirs): HOT DISPLAYS (bit 1), FANS FAIL (bit 2)
  {
    static int lv_edmsg = -1; if (lv_edmsg < 0) lv_edmsg = lv("DH8D_ED_MSG");
    const double cur = lvg(lv_edmsg);
    unsigned m = cur == cur && cur > 0 ? (unsigned)cur : 0u;
    const unsigned want = (m & ~6u) | (pwr && c[W_HOT_DISPLAYS] ? 2u : 0u) | (pwr && c[W_FANS_FAIL] ? 4u : 0u);
    if (want != m) lvs(lv_edmsg, (double)want);
  }
  // ------------------------------------------------------------------ inhibits, power, tests, publish
  // lights of the fire protection panel show this value themselves: 10..90 % in 60 ms, back in 90 ms (DIM / BRT: in the
  // behaviours). All other values are plain 0 / 1.
  static const short kPanel[] = {W_ENG1_HANDLE_LT, W_ENG2_HANDLE_LT, W_SMOKE_EXTG_FWD, W_SMOKE_EXTG_AFT, W_APU_BTL_ARM, W_APU_BTL_LOW, W_APU_FAULT, W_APU_FUEL_VALVE_CLOSED, W_APU_FUEL_VALVE_OPEN, W_BAGG_AFT_BTL_ARM, W_BAGG_AFT_BTL_LOW, W_BAGG_FWD_BTL_ARM, W_BAGG_FWD_BTL_LOW,
                                  W_BTL_LOW, W_ENG1_FUEL_VLV_CLOSED, W_ENG1_FUEL_VLV_OPEN, W_ENG1_HYD_VLV_CLOSED, W_ENG1_HYD_VLV_OPEN, W_ENG2_FUEL_VLV_CLOSED, W_ENG2_FUEL_VLV_OPEN, W_ENG2_HYD_VLV_CLOSED, W_ENG2_HYD_VLV_OPEN, W_FIRE1_FAULT_A, W_FIRE1_FAULT_B, W_FIRE2_FAULT_A, W_FIRE2_FAULT_B, W_VENT_INLT_CLSD, W_VENT_OTLT_CLSD};
  static bool panel[W_COUNT] = {};
  if (!panel[kPanel[0]]) for (short k : kPanel) panel[k] = true;
  const double kh = 1 - std::exp(-dt() * 2.197 / 0.060), kc = 1 - std::exp(-dt() * 2.197 / 0.090);
  for (int i = 0; i < W_COUNT; i++) {
    const WDef &d = kWarn[i];
    bool v = c[i];
    if ((d.flags & WF_GND_ONLY) && air) v = false;
    WS.raw[i] = v;
    if (d.flags & WF_CWP) v = (v && WS.live) || WS.test_caut;
    else if (d.kind == WK_A) v = (v && pwr) || (WS.test_advsy && !(d.flags & WF_NO_TEST));
    else v = v && pwr;
    if (!pwr) v = false;
    WS.on[i] = v;
    double o = v ? 1 : 0;
    if (panel[i] && last_out[i] >= 0) {
      const double e = o - last_out[i];
      if (std::fabs(e) >= 0.01) o = last_out[i] + e * (e > 0 ? kh : kc);
    }
    if (last_out[i] != o) { lvs(lv_out[i], o); last_out[i] = o; }
  }
}

// ---- state slots (keep.h)
DH8D_KEEP(warn) {
  KEEP(fans_cold);
  KEEP(pw_t, gear_dis_t, adc_t, askid_t, gen_load_t, acg_t, acg_was); }
// ---- end of state slots

}  // namespace dh8d

DH8D_SYSTEM(warn, ::dh8d::O_CWP - 1, ::dh8d::init, ::dh8d::update)
