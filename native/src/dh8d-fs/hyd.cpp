#include "sys.h"
#include "keep.h"
#include "cb.h"
#include <cstdio>

namespace dh8d {

static AV a_flaps{"FLAPS HANDLE INDEX", "number", 0};
static int lv_leak[3] = {-1, -1, -1}, lv_snd_spu = -1, lv_snd_ptu = -1, lv_acc = -1, lv_edpf[2] = {-1, -1}, lv_ptuf = -1;
static int lv_h3f = -1, lv_spuhot = -1, lv_hot[2] = {-1, -1}, lv_pstby = -1;
static double last_park = -1, leak_loss[3], edp_p[2], p_stby, spu_heat;
static bool ptu_lat = false, ptu_f0 = false; static int ptu_seq = -1; static double ptu_seq_t = -100;
static double acc3 = 3000, dcmp_t = 0, ptu_cmd_t = 0, ptu_out = 0;   // #3 accumulator (psi), DC motor pump run time, PTU command time
static bool dcmp = false, fsov_hot[2];
static int lv_acc3 = -1, lv_dcmp = -1, lv_ptu_auto = -1, lv_spu_auto = -1;
// actuator demand from last frame's motion, PTU differential latch
static AV a_flap_pct{"TRAILING EDGE FLAPS LEFT PERCENT", "percent over 100", 0};
static double gear_last[3] = {-1, -1, -1}, door_last[3] = {-1, -1, -1}, flap_last = -1, splr_last[4] = {-1, -1, -1, -1}, dem_f[2];
static bool ptu_run = false;
static int lv_dem[2] = {-1, -1};
static AV a_elev3{"ELEVATOR POSITION", "position", 0};
static double trap3 = 0, elev_ref = 0;                 // #3 pressure trapped behind the closed isolation valve (psi), elevator position at the closing

static void init() {
  for (int i = 0; i < 3; i++) { char n[32]; std::snprintf(n, sizeof n, "DH8D_FAIL_HYD%d_LEAK", i + 1); lv_leak[i] = lv(n); S.hy.qty[i] = 0.92; }
  lv_snd_spu = lv("DH8D_SND_HYD_STBY_PUMP"); lv_snd_ptu = lv("DH8D_SND_PTU"); lv_acc = lv("DH8D_PARK_ACC_PSI");
  lv_edpf[0] = lv("DH8D_FAIL_EDP1"); lv_edpf[1] = lv("DH8D_FAIL_EDP2"); lv_ptuf = lv("DH8D_FAIL_PTU"); lv_h3f = lv("DH8D_FAIL_HYD3_PUMP");
  lv_spuhot = lv("DH8D_FAIL_STBY_PUMP_HOT"); lv_hot[0] = lv("DH8D_FAIL_HYD1_HOT"); lv_hot[1] = lv("DH8D_FAIL_HYD2_HOT");
  lv_pstby = lv("DH8D_HYD_P_STBY");
  lv_acc3 = lv("DH8D_HYD_ACC3"); lv_dcmp = lv("DH8D_HYD_DCMP"); lv_ptu_auto = lv("DH8D_PTU_AUTO"); lv_spu_auto = lv("DH8D_SPU_AUTO");
  lv_dem[0] = lv("DH8D_HYD_DEMAND1"); lv_dem[1] = lv("DH8D_HYD_DEMAND2");
  S.hy.park_acc = 2600;
}

static void update() {
  Hyd &h = S.hy;
  const double t = dt();
  const bool dc = S.el.dc_any();
  const bool flaps_out = a_flaps.get() > 0.5;
  // "park brake selected" = the EMER / PARK lever (it may be ON with the accumulator empty and the MSFS brake released)
  const bool park_set = on(EMER_BRAKE), airborne = !S.on_ground;
  double tgt[3] = {0, 0, 0};
  // engine-driven pumps
  for (int i = 0; i < 2; i++) {
    const double np = S.en.np[i];
    // firewall shut-off valve: fire handle, empty reservoir, or fluid overheat (closes at 135 C, re-opens once cooled)
    if (h.temp[i] > 135) fsov_hot[i] = true; else if (h.temp[i] < 100) fsov_hot[i] = false;
    SX.hyd_fsov_hot[i] = fsov_hot[i];
    const bool sov = !SF.hyd_cut[i] && h.qty[i] > 0.02 && !fsov_hot[i];
    const bool dep = on(i ? EDP_DEPRESS2 : EDP_DEPRESS1);
    // pressure from the first turns of the propeller while the engine is being started or runs; a propeller turned by the wind alone needs 150 rpm
    const bool turning = np > 150 || (np > 1.5 && S.en.nh[i] > 15);
    h.edp[i] = sov && !dep && turning && lvg(lv_edpf[i]) < 0.5;
    // full pressure from the feathered idle speed on (Np about 200): the HYD PUMP caution is out at START & FEATHER; the flow (cap below) still grows with Np
    double e = h.edp[i] ? std::fmin(3000.0, 900 + 70 * np) : 0;
    if (dep && sov && np > 150) e = 300;                               // depressurised: low standby pressure
    edp_p[i] = lag(edp_p[i], e, e > edp_p[i] ? 0.7 : 3.0, t);
    tgt[i] = e;
  }
  // standby power unit (#1 back-up, R AC VAR)
  const bool acr = S.el.v_ac_r > 100 && !cb_off(CB_STBY_PMP_CONT);
  const bool sysc = !cb_off(CB_HYD_SYS_CONT);           // HYD SYS CONT = automatic pump / transfer unit logic and the quantity isolation valves
  const bool spu_auto = sysc && ((flaps_out && (airborne || !park_set)) || (airborne && !S.en.running[0]));
  h.stby_auto = spu_auto && !on(STBY_HYD);
  h.stby = (on(STBY_HYD) || spu_auto) && acr && h.qty[0] > 0.05;
  p_stby = lag(p_stby, h.stby ? 2900 : 0, h.stby ? 0.8 : 3.0, t);
  tgt[0] = std::fmax(tgt[0], h.stby ? 2900 : 0);
  // PTU (#1 EDP drives, #2 receives)
  const bool ptu_fail = lvg(lv_ptuf) > 0.5;
  // Commanded by the switchlight, or by itself: on the ground with the flaps out of 0 and the parking brake released, in flight with the flaps out
  // of 0, No. 2 pressure lost or No. 2 engine oil pressure low. It needs normal No. 1 pressure and fluid in No. 2.
  const bool ptu_auto = sysc && ((S.on_ground && flaps_out && !park_set) ||
                                 (airborne && (flaps_out || edp_p[1] < 1500 || S.en.oil_p[1] < 44)));
  // FAIL locks the unit out: no normal pressure 5 s after it was commanded. It stays so until its breaker HYD PWR XFER has been out and in (or its
  // bus was dead), a repair or the "Clear" of the tablet; the check then starts again. PTU_LATCH = false: FAIL goes out as soon as there is pressure.
  static const bool PTU_LATCH = true;
  if (ptu_seq != state_load_seq()) { ptu_seq = state_load_seq(); ptu_seq_t = now(); ptu_lat = false; ptu_cmd_t = 0; }
  if (!cbp(CB_HYD_PWR_XFER) || repaired() || SX.lock_clr[3] || (ptu_f0 && !ptu_fail)) { ptu_lat = false; ptu_cmd_t = 0; }
  ptu_f0 = ptu_fail;
  const bool ptu_ask = (on(PTU_CNTRL) || ptu_auto) && dc && eqp(EQ_HYD_PWR_XFER);   // HYD PWR XFER breaker
  const bool ptu_cmd = ptu_ask && !ptu_lat;
  const bool prio_open = h.p[0] > 2100;
  // drive pressure: the engine pump; on the ground with the switch pushed in the standby pump as well
  const double ptu_src = std::fmax(edp_p[0], S.on_ground && on(PTU_CNTRL) && h.stby ? p_stby : 0);
  // pressure-difference drive: No. 2 EDP short, or No. 2 drooping under demand; stops once No. 2 is back up
  if (edp_p[1] < 2600 || h.p[1] < 2600) ptu_run = true; else if (h.p[1] > 2850) ptu_run = false;
  h.ptu = ptu_cmd && !ptu_fail && prio_open && ptu_src > 2400 && ptu_run && h.qty[1] > 0.05;
  if (h.ptu) tgt[1] = std::fmax(tgt[1], 2900);
  // pressure at the PTU outlet: there as soon as it is commanded and driven, also while the No. 2 pump holds the system up
  const bool ptu_drv = ptu_cmd && !ptu_fail && prio_open && ptu_src > 2400 && h.qty[1] > 0.05;
  ptu_out = ptu_drv ? std::fmin(1.0, ptu_out + t / 1.2) : std::fmax(0.0, ptu_out - t / 0.8);
  // PTU CNTRL FAIL: commanded for 5 s and No. 2 still without pressure, or the unit itself gives none
  if (!ptu_lat) ptu_cmd_t = ptu_cmd && (h.p[1] < 1500 || ptu_fail) ? ptu_cmd_t + t : 0;
  if (SX.lock_clr[3]) { ctl_set(PTU_CNTRL, 0); ptu_cmd_t = 0; SX.lock_clr[3] = false; }     // "Clear" on the tablet: switched off, the check starts again
  if (PTU_LATCH && ptu_cmd_t > 5 && now() - ptu_seq_t > 20) ptu_lat = true;                 // a loaded flight needs a moment for its pressures
  SX.ptu_nopress = dc && !ptu_fail && ptu_cmd_t > 5;
  // #3: gas-charged accumulator kept at 2600 .. 3250 psi by the DC motor pump (supplied by the standby battery itself), held in standby by the
  // isolation valve. The valve opens with the HYD #3 ISOL VLV switchlight (OPEN legend) or automatically in flight when No. 1
  // or No. 2 pressure is lost or both engines have failed. The indicated No. 3 pressure is taken downstream of the valve.
  const bool h3_cb = cb_off(CB_HYD3_CONT), h3_fail = lvg(lv_h3f) > 0.5 || h3_cb;   // HYD SYS 3 CONT = pump and isolation valve
  const bool h3_auto = airborne && (h.p[0] < 1500 || h.p[1] < 1500 || (!S.en.running[0] && !S.en.running[1]));
  h.iso = dc && !h3_cb && (on(HYD3_ISO) || h3_auto);
  SX.hyd3_auto = h.iso && !on(HYD3_ISO);
  if (acc3 < 2600) dcmp = true; else if (acc3 >= 3250) dcmp = false;
  const bool dcmp_run = dcmp && S.el.v_hot_stby > 18 && !h3_fail && h.qty[2] > 0.05;
  acc3 += (dcmp_run ? 80.0 : 0) * t - (h.iso ? 6.0 : 0.02) * t - (h.qty[2] < 0.05 ? 60.0 * t : 0);
  acc3 = clamp(acc3, 0, 3300);
  dcmp_t = dcmp_run ? dcmp_t + t : 0;
  // the valve closes on a pressurised line: on the ground the pressure stays until a small elevator movement uses it up (in flight they always move);
  // slow internal leak (estimate)
  if (h.iso) { trap3 = h.p[2]; elev_ref = a_elev3.get(); } else trap3 = std::fmax(0, trap3 - 5 * t);
  if (!h.iso && (airborne || std::fabs(a_elev3.get() - elev_ref) > 0.03 || h.qty[2] < 0.05)) trap3 = 0;
  tgt[2] = h.iso ? std::fmin(acc3, 3050) : trap3;
  // actuator flow demand, fraction of one EDP's delivery: flaps (full travel ~37 s) + inboard spoilers on No. 1;
  // gear legs (full rate = all three legs moving) + doors + outboard spoilers on No. 2. From last frame's motion.
  {
    double dem[2] = {0, 0};
    const bool dt_ok = t > 1e-4;
    const double fp = a_flap_pct.get();
    if (dt_ok && flap_last >= 0) dem[0] += 0.3 * clamp(std::fabs(fp - flap_last) / t / 0.027, 0, 1);
    flap_last = fp;
    double legs = 0, doors = 0;
    for (int k = 0; k < 3; k++) {
      if (dt_ok && gear_last[k] >= 0) { legs += std::fabs(h.gear[k] - gear_last[k]) / t; doors += std::fabs(h.door[k] - door_last[k]) / t; }
      gear_last[k] = h.gear[k]; door_last[k] = h.door[k];
    }
    dem[1] += 1.1 * clamp(legs / (1 / 4.5 + 2 / 5.3), 0, 1.2) + 0.2 * clamp(doors, 0, 1);
    for (int k = 0; k < 4; k++) {
      if (dt_ok && splr_last[k] >= 0) dem[k == 1 || k == 2 ? 0 : 1] += 0.12 * clamp(std::fabs(SX.splr[k] - splr_last[k]) / t, 0, 1);
      splr_last[k] = SX.splr[k];
    }
    for (int i = 0; i < 2; i++) { dem_f[i] = lag(dem_f[i], dem[i], 0.3, t); lvs(lv_dem[i], dem_f[i]); }
  }
  // supply capacity and droop: within capacity ~150 psi, beyond it the pressure sags (at most 750 psi)
  const double cap[2] = {(h.edp[0] ? clamp((S.en.np[0] - 150) / 350, 0, 1) : 0) + (h.stby ? 0.35 : 0),
                         (h.edp[1] ? clamp((S.en.np[1] - 150) / 350, 0, 1) : 0) + (h.ptu ? 0.45 : 0)};
  double droop[2] = {0, 0};
  for (int i = 0; i < 2; i++) {
    if (tgt[i] < 1000 || cap[i] < 0.01 || dem_f[i] < 0.005) continue;
    const double r = dem_f[i] / cap[i];
    droop[i] = r <= 1 ? 150 * r : std::fmin(750.0, 150 + 1800 * (r - 1));
    tgt[i] -= droop[i];
  }
  for (int i = 0; i < 3; i++) {
    if (h.qty[i] < 0.05) tgt[i] = 0;
    h.p[i] = lag(h.p[i], tgt[i], tgt[i] > h.p[i] ? 0.7 : (i < 2 ? droop[i] > 1 ? 0.6 : 5.0 : 0.8), t);
  }
  // reservoir quantity (fraction): actuator volume follows gear (#2) and flap (#1) positions; leaks drain it
  const double gavg = (h.gear[0] + h.gear[1] + h.gear[2]) / 3, fpos = clamp(a_flaps.get() / 4.0, 0, 1);
  // a repaired leak includes filling the system up again
  for (int i = 0; i < 3; i++) leak_loss[i] = lvg(lv_leak[i]) > 0.5 ? leak_loss[i] + 0.01 * t : std::fmax(0.0, leak_loss[i] - 0.05 * t);
  h.qty[0] = clamp(0.92 - fpos * 0.03 - leak_loss[0], 0, 1);
  h.qty[1] = clamp(0.92 - (1 - gavg) * 0.06 - leak_loss[1], 0, 1);
  h.qty[2] = clamp(0.95 - leak_loss[2], 0, 1);
  // quantity isolation valves (#1 / #2)
  const bool iso_cl[2] = {sysc && h.qty[0] < 0.30, sysc && h.qty[1] < 0.30};
  SX.p_brk = iso_cl[0] ? 0 : h.p[0];
  SX.p_gear = iso_cl[1] ? 0 : h.p[1];
  // fluid temperature: pump work heats, the heat exchangers / air cool
  for (int i = 0; i < 3; i++) {
    const bool pumping = i < 2 ? h.edp[i] || (i == 0 && h.stby) : h.iso;
    // failure hook: 1 = overheat to about 120 C (caution), 2 = runaway to 150 C (the shut-off valve closes at 135 C)
    const double hk = i < 2 ? lvg(lv_hot[i]) : 0;
    double tt = S.oat + (pumping ? 25 + h.p[i] / 3000 * 15 + (i == 1 && h.gear_seq ? 5 : 0) : 0);
    if (hk > 1.5) tt = std::fmax(tt, 150); else if (hk > 0.5) tt = std::fmax(tt, 120);
    if (h.temp[i] == 0) h.temp[i] = S.oat;
    h.temp[i] = lag(h.temp[i], tt, i < 2 && lvg(lv_hot[i]) > 0.5 ? 60 : 600, t);
  }
  // park / emergency brake accumulator: charged by #2 above 2000 psi, 450 psi per application of the lever (a full one: about 6). Counted on the lever,
  // not on the MSFS brake; no charge in the first 2 s, while the lever takes over the loaded MSFS brake state
  static double hyd_run_t = 0; hyd_run_t += t;
  const double park = park_set ? 1 : 0;
  // lever pulled part of the way (L:DH8D_EMER_PULL): brake pressure in proportion. The travel uses the fluid, PARK is its end: a pull all
  // the way costs one application, going back costs nothing
  static const int lv_pull = lv("DH8D_EMER_PULL");
  SX.emer_pull = on(EMER_BRAKE) ? 0 : clamp(lvg(lv_pull), 0, 1);
  const double travel = std::fmax(park, SX.emer_pull);
  if (last_park >= 0 && travel > last_park && hyd_run_t > 2) h.park_acc = std::fmax(0, h.park_acc - 450 * (travel - last_park));
  last_park = travel;
  if (SX.p_gear > 2000 && SX.p_gear > h.park_acc) h.park_acc = approach(h.park_acc, std::fmin(3000, SX.p_gear), 150, t);   // check valve: never back into the system
  else h.park_acc = std::fmax(0, h.park_acc - 0.05 * t);
  lvs(lv_acc, h.park_acc);
  spu_heat = lvg(lv_spuhot) > 0.5 && h.stby ? 1 : (lvg(lv_spuhot) > 0.5 ? spu_heat : 0);
  for (int i = 0; i < 2; i++) {
    SX.eng_hyd_pump[i] = dc && edp_p[i] < 1500;
    SX.hyd_iso_vlv[i] = dc && (iso_cl[i] || h.p[i] < 1250);   // also lit without pressure
    SX.hyd_hot[i] = dc && h.temp[i] > 107;
  }
  SX.stby_pump_hot = dc && spu_heat > 0.5;
  // #3 HYD PUMP: pump failed, accumulator below 900 psi, or the pump running over 60 s on the ground
  SX.hyd3_pump = dc && (h3_fail || acc3 < 900 || (S.on_ground && dcmp_t > 60));
  SX.ptu_fail = dc && ptu_cmd_t > 5;
  SX.acc3 = acc3;
  lvs(lv_acc3, acc3); lvs(lv_dcmp, dcmp_run ? 1 : 0); lvs(lv_ptu_auto, ptu_auto ? 1 : 0); lvs(lv_spu_auto, spu_auto ? 1 : 0);
  SX.p_stby = p_stby;
  lvs(lv_pstby, p_stby);

  static int lp[3] = {-2};
  if (lp[0] == -2) { lp[0] = lv("DH8D_HYD_P1"); lp[1] = lv("DH8D_HYD_P2"); lp[2] = lv("DH8D_HYD_P3"); }
  for (int i = 0; i < 3; i++) lvs(lp[i], h.p[i]);
  static int lq[6] = {-2};
  if (lq[0] == -2) { const char *n[6] = {"DH8D_HYD_QTY1", "DH8D_HYD_QTY2", "DH8D_HYD_QTY3", "DH8D_HYD_T1", "DH8D_HYD_T2", "DH8D_HYD_T3"}; for (int i = 0; i < 6; i++) lq[i] = lv(n[i]); }
  for (int i = 0; i < 3; i++) { lvs(lq[i], h.qty[i]); lvs(lq[3 + i], h.temp[i]); }
  lamp(STBY_HYD, h.stby && on(STBY_HYD) ? 1 : 0);
  lamp(PTU_CNTRL, on(PTU_CNTRL) && dc ? 1 : 0);
  lamp2(PTU_CNTRL, SX.ptu_fail ? 1 : 0);                             // FAIL (amber)
  lamp3(PTU_CNTRL, dc && ptu_out > 0.6 ? 1 : 0);                     // green bar: the PTU delivers pressure, by hand or automatically
  lamp(HYD3_ISO, h.iso && on(HYD3_ISO) && h.p[2] > 1500 ? 1 : 0);
  lvs(lv_snd_spu, h.stby ? 1 : 0);
  lvs(lv_snd_ptu, h.ptu && (h.p[1] < 2650 || dem_f[1] > 0.05) ? 1 : 0);   // audible while it delivers flow
}

// ---- state slots (keep.h)
DH8D_KEEP(hyd) {
  Hyd &h = S.hy;
  KEEP(h.p, h.qty, h.ptu, h.stby, h.iso, h.park_acc, h.edp, h.stby_auto, h.temp, h.brk_p, h.emer_brk_p);
  KEEP(last_park, leak_loss, edp_p, p_stby, spu_heat, acc3, dcmp_t, ptu_cmd_t, ptu_out, ptu_lat, ptu_f0, dcmp, fsov_hot, gear_last, door_last, flap_last, splr_last, dem_f, ptu_run, trap3, elev_ref);
}
// ---- end of state slots

}  // namespace dh8d

DH8D_SYSTEM(hyd, ::dh8d::O_HYD, ::dh8d::init, ::dh8d::update)
