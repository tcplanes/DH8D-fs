#include <cstdlib>
#include "sys.h"
#include "keep.h"
#include "cb.h"
#include "refuel.h"

namespace dh8d {

static AV a_fq[2] = {{"FUEL TANK LEFT MAIN QUANTITY", "gallons", 0}, {"FUEL TANK RIGHT MAIN QUANTITY", "gallons", 0}};
static AV a_unl{"UNLIMITED FUEL", "bool", 0};
static AV a_sel[2] = {{"FUEL TANK SELECTOR", "enum", 1}, {"FUEL TANK SELECTOR", "enum", 2}};
static const double KG_PER_GAL = 3.039, TANK_MAX = 2659;
static int lv_snd_pump[2] = {-1, -1}, lv_fltr[2] = {-1, -1}, lv_temp[2] = {-1, -1};
static int lv_mpump[2] = {-1, -1}, lv_xvf = -1, lv_htr[2] = {-1, -1}, lv_imb = -1, lv_xv = -1;

static void init() {

  lv_snd_pump[0] = lv("DH8D_SND_FUEL_PUMP1"); lv_snd_pump[1] = lv("DH8D_SND_FUEL_PUMP2");
  lv_fltr[0] = lv("DH8D_FAIL_FUEL_FLTR1"); lv_fltr[1] = lv("DH8D_FAIL_FUEL_FLTR2");
  lv_temp[0] = lv("DH8D_FUEL_TEMP1"); lv_temp[1] = lv("DH8D_FUEL_TEMP2");
  lv_mpump[0] = lv("DH8D_FAIL_ENG_FUEL_PUMP1"); lv_mpump[1] = lv("DH8D_FAIL_ENG_FUEL_PUMP2"); lv_xvf = lv("DH8D_FAIL_XFER_VALVE");
  lv_htr[0] = lv("DH8D_FUEL_HTR_T1"); lv_htr[1] = lv("DH8D_FUEL_HTR_T2"); lv_imb = lv("DH8D_FUEL_IMBALANCE"); lv_xv = lv("DH8D_FUEL_XFER_VALVE");
  S.fu.temp_c[0] = S.fu.temp_c[1] = 15;
}

static void add_kg(int i, double kg) { S.fu.tank_kg[i] = clamp(S.fu.tank_kg[i] + kg, 0, TANK_MAX + 50); a_fq[i].set(S.fu.tank_kg[i] / KG_PER_GAL); }

void fuel_add(int i, double kg) { if (i == 0 || i == 1) add_kg(i, kg > 0 ? std::fmin(kg, std::fmax(0, TANK_MAX - S.fu.tank_kg[i])) : kg); }   // refuel.cpp

static void update() {
  const double t = dt();
  Fuel &fu = S.fu;
  const Eng &en = S.en;
  const bool dc = S.el.dc_any();
  const bool acl = eqp(EQ_AUX_PUMP1), acr = eqp(EQ_AUX_PUMP2);   // TANK AUX PUMP breakers on the L / R AC VAR buses
  for (int i = 0; i < 2; i++) fu.tank_kg[i] = a_fq[i].get() * KG_PER_GAL;

  // each engine draws from its own wing tank; the aircraft has no selector, but the simulator can start with one of another aircraft or a saved flight
  static double sel_t = 0;
  if ((sel_t -= t) <= 0) {
    sel_t = 1;
    for (int i = 0; i < 2; i++) if (const int v = (int)std::lround(a_sel[i].get()); v != (i ? 3 : 2) && v != (i ? 20 : 19)) kev(i ? "FUEL_SELECTOR_2_RIGHT" : "FUEL_SELECTOR_LEFT");
  }

  // transfer
  const int xk = (int)std::lround(ctl(FUEL_XFER));                 // 0 = 1>2, 1 = OFF, 2 = 2>1
  fu.xfer_dir = xk == 0 ? -1 : xk == 2 ? 1 : 0;
  fu.xfer = fu.xfer_dir != 0 && eqp(EQ_XFER_VLV);
  SX.xfer_valve_open = fu.xfer && lvg(lv_xvf) < 0.5;
  SX.xfer_fail = fu.xfer && !SX.xfer_valve_open;
  lvs(lv_xv, SX.xfer_valve_open ? 1 : 0);
  const int from = fu.xfer_dir < 0 ? 0 : 1, to = 1 - from;
  // the fuel moves only with the pump of the giving tank. L:DH8D_FAIL_AUX_PUMPn = 1 pump failed, 2 = the transfer does not start it, the TANK AUX PUMP
  // switch does
  static int lv_apx[2] = {-2, -2};
  if (lv_apx[0] == -2) { lv_apx[0] = lv("DH8D_FAIL_AUX_PUMP1"); lv_apx[1] = lv("DH8D_FAIL_AUX_PUMP2"); }
  const int apf = (int)std::lround(lvg(lv_apx[from]));
  const bool pump_ok = apf < 1 || (apf == 2 && on(from ? AUX_PUMP2 : AUX_PUMP1));
  fu.xfer_run = SX.xfer_valve_open && pump_ok && (from ? acr : acl) && fu.tank_kg[from] > 20 && (fu.tank_kg[to] < TANK_MAX || cb_off(CB_FUEL_HLCU));
  if (fu.xfer_run) { const double m = std::fmin(1.6 * t, fu.tank_kg[from] - 20); add_kg(from, -m); add_kg(to, std::fmin(m, std::fmax(0, TANK_MAX - fu.tank_kg[to]))); }   // without the high level control unit (FUEL HLCU breaker) the full tank spills through its vent

  // aux pumps + feed pressure
  for (int i = 0; i < 2; i++) {
    const bool sel = on(i ? AUX_PUMP2 : AUX_PUMP1);
    const bool ac = i ? acr : acl;
    const bool auto_xfer = (fu.xfer_run && i == from) || RFL.pump[i];                  // transfer, or defuelling with AC on the bus
    static int lv_apf[2] = {-2, -2}, lv_leakf[2] = {-2, -2};
    if (lv_apf[0] == -2) { lv_apf[0] = lv("DH8D_FAIL_AUX_PUMP1"); lv_apf[1] = lv("DH8D_FAIL_AUX_PUMP2"); lv_leakf[0] = lv("DH8D_FAIL_FUEL_LEAK_L"); lv_leakf[1] = lv("DH8D_FAIL_FUEL_LEAK_R"); }
    fu.aux_pump[i] = (sel || auto_xfer) && ac && fu.tank_kg[i] > 5 && (lvg(lv_apf[i]) < 0.5 || (lvg(lv_apf[i]) > 1.5 && sel));   // hook 1: pump failed, 2: no automatic start
    if (lvg(lv_leakf[i]) > 0.5 && fu.tank_kg[i] > 0) add_kg(i, -std::fmin(fu.tank_kg[i], 0.5 * t));   // wing tank leak, about 30 kg/min
    const bool main_pump = (en.running[i] || en.nh[i] > 14) && lvg(lv_mpump[i]) < 0.5;
    const bool wants = en.cl[i] >= 0.5 && !SF.fuel_cut[i];
    fu.lo_press[i] = wants && !main_pump && (!fu.aux_pump[i] || lvg(lv_mpump[i]) > 2.5);
    lamp(i ? AUX_PUMP2 : AUX_PUMP1, fu.aux_pump[i] ? 1 : 0);                           // ON (also transfer-driven)
    // the switchlight has one legend; no LO PRESS lamp. Low pressure = CWP ENG FUEL PRESS.
    lvs(lv_snd_pump[i], fu.aux_pump[i] ? 1 : 0);
  }

  // engines: the tanks lose the flow of our engine model, MSFS takes its own
  static double own_t = 0; own_t = std::fmax(0, own_t - t);   // a correction of our own is no refuelling
  for (int i = 0; i < 2; i++) if (std::fabs(FI.burn_more[i]) > 0.4) { if (a_unl.get() < 0.5) add_kg(i, -FI.burn_more[i]); FI.burn_more[i] = 0; own_t = 0.5; }
  // APU burn (left tank)
  if (fu.apu_kg_h > 0) add_kg(0, -fu.apu_kg_h / 3600 * t);

  // temperature
  static int lv_hf[2] = {-2, -2}, lv_qf[2] = {-2, -2}, lv_bal = -2, lv_ffe[2] = {-2, -2};
  if (lv_hf[0] == -2) {
    lv_hf[0] = lv("DH8D_FAIL_FUEL_HTR1"); lv_hf[1] = lv("DH8D_FAIL_FUEL_HTR2"); lv_qf[0] = lv("DH8D_FAIL_FUEL_QTY1"); lv_qf[1] = lv("DH8D_FAIL_FUEL_QTY2");
    lv_bal = lv("DH8D_FUEL_BALANCE"); lv_ffe[0] = lv("DH8D_FUEL_FF_ERR1"); lv_ffe[1] = lv("DH8D_FUEL_FF_ERR2");
  }
  for (int i = 0; i < 2; i++) {
    const double tgt = S.tat + (en.running[i] ? 6 : 0);
    fu.temp_c[i] = lag(fu.temp_c[i], tgt, 1800, t);
    lvs(lv_temp[i], fu.temp_c[i]);
    // fuel heater (oil / fuel heat exchanger) outlet: tank fuel + engine oil heat, aux pump flow cools it a little. A heater control fault (hook) lets
    // nearly all the oil heat through: outlet above 71 C with warm oil; the TANK AUX PUMP adds flow through the exchanger and brings it back inside the
    // limit (estimate)
    const bool hf = lvg(lv_hf[i]) > 0.5;
    // the sound heater's control holds the outlet at 62 C (estimate), so a hot day does not light the 71 C limit by itself
    const double k_oil = hf ? 0.97 : 0.60, k_aux = hf ? 12 : 4;
    double ht = fu.temp_c[i] + (en.running[i] ? k_oil * std::fmax(0, en.oil_t[i] - fu.temp_c[i]) : 0);
    if (!hf) ht = std::fmin(ht, std::fmax(62, fu.temp_c[i]));
    if (fu.aux_pump[i]) ht -= k_aux;
    SX.fuel_htr_t[i] = lag(SX.fuel_htr_t[i] == 0 ? fu.temp_c[i] : SX.fuel_htr_t[i], ht, 60, t);
    lvs(lv_htr[i], SX.fuel_htr_t[i]);
    FI.htr_t[i] = SX.fuel_htr_t[i];
    FI.temp_valid[i] = eqp(i ? EQ_FUEL_TEMP2 : EQ_FUEL_TEMP1);
    SX.fuel_temp_abn[i] = dc && en.running[i] && (SX.fuel_htr_t[i] < 0 || SX.fuel_htr_t[i] > 71);
    SX.tank_low[i] = dc && en.running[i] && !on(EMER_BRAKE) && fu.tank_kg[i] < 138;   // 305 lb left, that engine running, parking brake released
    SX.fltr_bypass[i] = dc && lvg(lv_fltr[i]) > 0.5;
    FI.qty_valid[i] = eqp(i ? EQ_FUEL_QTY2 : EQ_FUEL_QTY1) && lvg(lv_qf[i]) < 0.5;
    // contamination passing the bypassed filter (hook value 2) upsets the fuel metering: a slow random fuel-flow
    // error (+-6 %, 0.5 .. 2 s swings) the engine model applies to its fuel flow, so FF / ITT / NH wander
    static double fe_t[2], fe_tgt[2];
    if (lvg(lv_fltr[i]) > 1.5 && en.running[i]) {
      fe_t[i] -= t;
      if (fe_t[i] <= 0) { fe_t[i] = 0.5 + 1.5 * (std::rand() / (double)RAND_MAX); fe_tgt[i] = 0.06 * (2 * (std::rand() / (double)RAND_MAX) - 1); }
      FI.ff_err[i] = lag(FI.ff_err[i], fe_tgt[i], 0.4, t);
    } else FI.ff_err[i] = lag(FI.ff_err[i], 0, 0.4, t);
    lvs(lv_ffe[i], FI.ff_err[i]);
  }
  // imbalance > 272 kg: ED digits / MFD pointers amber, [BALANCE] flashing on the ED; inoperative when a tank quantity indication is
  SX.imbalance = dc && FI.qty_valid[0] && FI.qty_valid[1] && std::fabs(fu.tank_kg[0] - fu.tank_kg[1]) > 272;
  FI.balance = SX.imbalance;
  lvs(lv_imb, SX.imbalance ? 1 : 0);
  lvs(lv_bal, FI.balance ? 1 : 0);
  static int lv_ind = -2; if (lv_ind == -2) lv_ind = lv("DH8D_FUEL_IND");   // 1 / 2 quantity 1 / 2 valid, 4 / 8 temperature 1 / 2 valid
  lvs(lv_ind, (FI.qty_valid[0] ? 1 : 0) + (FI.qty_valid[1] ? 2 : 0) + (FI.temp_valid[0] ? 4 : 0) + (FI.temp_valid[1] ? 8 : 0));

  // FUELING ON: refuel panel in use = quantity rising on the ground, stopped (EFB refuel 8 kg/s, the MSFS fuel truck, a ground-services add-on); the
  // panel closes 60 s after it ends (estimate)
  {
    static int lv_fp = -2; static double prev_kg = -1, rise_t = 0, hold_t = 0; static bool mine = false;
    if (lv_fp == -2) lv_fp = lv("DH8D_FUELING_PANEL");
    const double kg = fu.tank_kg[0] + fu.tank_kg[1];
    const bool stopped = S.on_ground && S.gs < 2;
    // progressive rise only: a jump of more than 50 kg in one frame is a flight / state load or an instant load, not a hose
    static double run_t = 0; run_t += t;
    const double dk = kg - prev_kg;
    if (prev_kg >= 0 && run_t > 10 && own_t <= 0 && stopped && dk > std::fmax(0.3 * t, 0.05) && dk < 50) rise_t = 1.0; else rise_t = std::fmax(0, rise_t - t);
    prev_kg = kg;
    if (RFL.door || RFL.grav) rise_t = hold_t = 0;                                      // the door of the panel itself is the light then (warn.cpp); gravity filling gives none
    if (rise_t > 0) hold_t = 60; else if (hold_t > 0) hold_t = stopped ? hold_t - t : 0;
    const bool fueling = hold_t > 0 && !cb_off(CB_REFUEL_PNL, CB_REFUEL_R, CB_BATT_REFUEL);   // the refuel panel has three supplies
    if (fueling && !mine) { lvs(lv_fp, 1); mine = true; dh8::log("dh8d: FUELING ON - refuel in progress (%.0f kg)", kg); }
    if (!fueling && mine) { lvs(lv_fp, 0); mine = false; }
  }

  lamp(FUEL_XFER_LT, fu.xfer ? 1 : 0);
}

// ---- state slots (keep.h)
DH8D_KEEP(fuel) { KEEP(S.fu.temp_c, S.fu.used_kg, S.fu.lo_press, SX.fuel_htr_t, FI.htr_t); }
// ---- end of state slots

}  // namespace dh8d

DH8D_SYSTEM(fuel, ::dh8d::O_FUEL, ::dh8d::init, ::dh8d::update)
