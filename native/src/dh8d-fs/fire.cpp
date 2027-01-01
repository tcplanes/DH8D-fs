#include "cb.h"
#include "keep.h"
#include "sys.h"
#include "fx.h"

namespace dh8d {
// remembered between frames and stored with a state (end of the file)
static double hyd_vlv_t[2] = {0, 0}; static bool fmu_shut[2] = {false, false};

Fire SF; FxIn FXI;
static AV a_fire[2] = {{"ENG ON FIRE", "bool", 1}, {"ENG ON FIRE", "bool", 2}};
static int lv_fail_eng[2] = {-1, -1}, lv_fail_apu = -1, lv_bell = -1, lv_loop[2] = {-1, -1}, lv_vlv[4] = {-1, -1, -1, -1};
static double ext_t[2] = {-1, -1}, apu_ext_t = -1, apu_auto_t = 0, vlv_t[2];
static bool fire_out[2], apu_out;
static int lv_persist[2] = {-1, -1};
static int shots[2];
static int lv_smoke[2] = {-1, -1}, lv_sx[2] = {-1, -1}, lv_stest[2] = {-1, -1};
static double bagg_t[2] = {-1, -1}, smoke_clr_t[2] = {-1, -1};
static bool sx_prev[2], bagg_hi[2], bagg_lo_started[2];
static int lv_loopb[2] = {-1, -1}, lv_fhook[2][2] = {{-1, -1}, {-1, -1}}, lv_leak[3] = {-1, -1, -1}, lv_service = -1;
static int lv_lrd = -1, lv_smk_air = -1, lv_smk_elec = -1, lv_smk_out[2] = {-1, -1}, lv_smk_src = -1, lv_pack_on[2] = {-1, -1}, lv_fwd_pos = -1;
static double smk[2];         // smoke density [0] flight deck, [1] cabin (0..1)
static int smk_src = 0;

static void init() {
  SF = Fire{};
  lv_fail_eng[0] = lv("DH8D_FAIL_ENG1_FIRE"); lv_fail_eng[1] = lv("DH8D_FAIL_ENG2_FIRE"); lv_fail_apu = lv("DH8D_FAIL_APU_FIRE");
  lv_bell = lv("DH8D_SND_FIRE_BELL"); lv_loop[0] = lv("DH8D_FAIL_FIRE_LOOP1"); lv_loop[1] = lv("DH8D_FAIL_FIRE_LOOP2");
  lv_vlv[0] = lv("DH8D_FUEL_VALVE_CLOSED1"); lv_vlv[1] = lv("DH8D_FUEL_VALVE_CLOSED2");
  lv_smoke[0] = lv("DH8D_FAIL_SMOKE_FWD"); lv_smoke[1] = lv("DH8D_FAIL_SMOKE_AFT");
  lv_sx[0] = lv("DH8D_SMOKE_EXTG_FWD"); lv_sx[1] = lv("DH8D_SMOKE_EXTG_AFT");
  lv_stest[0] = lv("DH8D_SMOKE_TEST_FWD"); lv_stest[1] = lv("DH8D_SMOKE_TEST_AFT");
  for (int i = 0; i < 2; i++) { bagg_t[i] = smoke_clr_t[i] = -1; sx_prev[i] = bagg_hi[i] = bagg_lo_started[i] = false; }
  lv_vlv[2] = lv("DH8D_HYD_VALVE_CLOSED1"); lv_vlv[3] = lv("DH8D_HYD_VALVE_CLOSED2");
  lv_loopb[0] = lv("DH8D_FAIL_FIRE_LOOP1B"); lv_loopb[1] = lv("DH8D_FAIL_FIRE_LOOP2B");
  lv_fhook[0][0] = lv("DH8D_FAIL_FIRE1_FAULT_A"); lv_fhook[0][1] = lv("DH8D_FAIL_FIRE1_FAULT_B");
  lv_fhook[1][0] = lv("DH8D_FAIL_FIRE2_FAULT_A"); lv_fhook[1][1] = lv("DH8D_FAIL_FIRE2_FAULT_B");
  lv_leak[0] = lv("DH8D_FAIL_BTL_LOW_FWD"); lv_leak[1] = lv("DH8D_FAIL_BTL_LOW_AFT"); lv_leak[2] = lv("DH8D_FAIL_APU_BTL_LOW");
  lv_service = lv("DH8D_FIRE_BTL_SERVICE"); lv_lrd = lv("DH8D_FAIL_BTL_LOW_LRD");
  lv_smk_air = lv("DH8D_FAIL_SMOKE_AIRCOND"); lv_smk_elec = lv("DH8D_FAIL_SMOKE_ELEC");
  lv_smk_out[0] = lv("DH8D_SMOKE_FD"); lv_smk_out[1] = lv("DH8D_SMOKE_CAB"); lv_smk_src = lv("DH8D_SMOKE_SRC");
  lv_pack_on[0] = lv("DH8D_PACK_ON_FD"); lv_pack_on[1] = lv("DH8D_PACK_ON_CAB"); lv_fwd_pos = lv("DH8D_FWD_OUTFLOW_POS");
  smk[0] = smk[1] = 0; smk_src = 0;
}

static void update() {
  const double t = dt();
  Eng &en = S.en;
  // fire detection + extinguishing run on the battery bus: any ESS / battery power
  const bool pwr = S.el.v_l_ess > 18 || S.el.v_r_ess > 18 || S.el.v_bat_bus > 18;
  const int tst = (int)std::lround(ctl(FIRE_TEST));             // 0 ENGINE 1, 1 OFF, 2 ENGINE 2
  const bool test_eng[2] = {pwr && tst == 0, pwr && tst == 2};
  SF.test_fire = test_eng[0] || test_eng[1];
  SF.test_fault = false;
  const Ctl handles[2] = {FIRE1, FIRE2}, bfwd[2] = {EXT1_FWD, EXT2_FWD}, baft[2] = {EXT1_AFT, EXT2_AFT};
  const bool leak[2] = {lvg(lv_leak[0]) > 0.5, lvg(lv_leak[1]) > 0.5}, apu_leak = lvg(lv_leak[2]) > 0.5;
  // bottle service on the ground
  if (lvg(lv_service) > 0.5) {
    if (S.on_ground && !en.running[0] && !en.running[1] && !en.apu_run) {
      SF.bottle_used[0] = SF.bottle_used[1] = SF.apu_bottle_used = false;
      for (int i = 0; i < 2; i++) { SF.bagg_low[i] = SF.bagg_used[i] = bagg_hi[i] = false; bagg_t[i] = -1; }
      SF.bagg_lrd = false;
    }
    lvs(lv_service, 0);
  }
  bool bell = false, loop_fault = false;
  for (int i = 0; i < 2; i++) {
    if (lv_persist[i] < 0) lv_persist[i] = lv(i ? "DH8D_FAIL_ENG2_FIRE_PERSIST" : "DH8D_FAIL_ENG1_FIRE_PERSIST");   // EFB failure list
    const bool persist = lvg(lv_persist[i]) > 0.5;
    const bool msfs_fire = a_fire[i].get() > 0.5, fail = lvg(lv_fail_eng[i]) > 0.5 || persist;
    if (!fail && !msfs_fire) { fire_out[i] = false; shots[i] = 0; }
    const bool stubborn = lvg(lv_fail_eng[i]) > 1.5 || persist;            // hook value 2: the first bottle does not put it out
    // detection loops A / B: AND logic, a faulted loop drops out, both faulted = no detection on this engine
    const bool fa = pwr && (lvg(lv_loop[i]) > 0.5 || lvg(lv_fhook[i][0]) > 0.5);
    const bool fb = pwr && (lvg(lv_loopb[i]) > 0.5 || lvg(lv_fhook[i][1]) > 0.5);
    const bool can_detect = !(fa && fb);
    const bool burning = (msfs_fire || fail) && !fire_out[i];
    SF.det[i] = burning && can_detect;
    FXI.burn[i] = burning; FXI.agent[i] = ext_t[i] >= 0; FXI.shots[i] = shots[i];   // seen from outside (firefx.cpp)
    SF.test_eng[i] = test_eng[i] && can_detect;                          // the test's fire warning needs a serviceable loop
    en.fire[i] = SF.det[i];
    en.fire_handle[i] = on(handles[i]);
    SF.armed[i] = en.fire_handle[i] && pwr && !cb_off(CB_FIRE_BTL_ENG);
    for (int b = 0; b < 2; b++) {
      const Ctl pb = b ? baft[i] : bfwd[i];
      if (SF.armed[i] && edge(pb) && !SF.bottle_used[b]) {
        SF.bottle_used[b] = true;                                        // squib fired: ARM out
        if (!leak[b]) {
          shots[i]++;
          if (burning && (!stubborn || shots[i] >= 2)) ext_t[i] = 3.0;
          kev("EXTINGUISH_ENGINE_FIRE", i + 1);
        }
      }
    }
    if (ext_t[i] >= 0) { ext_t[i] -= t; if (ext_t[i] < 0) { fire_out[i] = true; if (fail) { lvs(lv_fail_eng[i], 0); lvs(lv_persist[i], 0); } } }
    bell |= pwr && (SF.det[i] || SF.test_eng[i]);
    for (int b = 0; b < 2; b++) {
      const Ctl pb = b ? baft[i] : bfwd[i];
      lamp(pb, SF.armed[i] && !SF.bottle_used[b] && !leak[b] ? 1 : 0);  // ARM: squib ready and the bottle under pressure
      lamp2(pb, pwr && !cb_off(CB_FIRE_BTL_ENG) && (SF.bottle_used[b] || leak[b]) ? 1 : 0);         // DISCH (bottle low)
    }
    // detection loop faults + test
    loop_fault |= fa || fb;
    SX.fault_a[i] = test_eng[i] || fa;
    SX.fault_b[i] = test_eng[i] || fb;
    // shut-off valves (~1 s travel): fire handle, or the hydraulic valve on an empty reservoir
    // motor valves with a breaker each: without power a valve stays where it is. The fuel is also shut at the fuel metering unit
    if (!cb_off(i ? CB_ENG2_FSOV : CB_ENG1_FSOV)) vlv_t[i] = en.fire_handle[i] ? std::fmin(1.0, vlv_t[i] + t) : 0;
    double (&vlh_t)[2] = hyd_vlv_t; bool (&fmu_cl)[2] = fmu_shut;
    if (!cb_off(i ? CB_ENG2_HSOV : CB_ENG1_HSOV)) vlh_t[i] = en.fire_handle[i] ? std::fmin(1.0, vlh_t[i] + t) : 0;
    if (!cb_off(i ? CB_FMU2 : CB_FMU1)) fmu_cl[i] = en.fire_handle[i];
    SF.fuel_cut[i] = (pwr ? vlv_t[i] > 0 : en.fire_handle[i]) || fmu_cl[i]; SF.hyd_cut[i] = pwr ? vlh_t[i] > 0 : en.fire_handle[i];
    const bool vind = pwr && !cb_off(i ? CB_FIRE_VLV2 : CB_FIRE_VLV1);     // the four valve lights of the engine on the fire panel
    SX.fuel_vlv_closed[i] = vind && vlv_t[i] >= 1.0;
    SX.hyd_vlv_closed[i] = vind && (vlh_t[i] >= 1.0 || S.hy.qty[i] < 0.02);
    // OPEN (green) lamps = valve fully open (handle in, no travel); during the ~1 s travel neither lamp is lit
    SF.fuel_vlv_open[i] = vind && vlv_t[i] <= 0.0;
    SF.hyd_vlv_open[i] = vind && vlh_t[i] <= 0.0 && S.hy.qty[i] >= 0.02;
    lvs(lv_vlv[i], SX.fuel_vlv_closed[i] ? 1 : 0); lvs(lv_vlv[2 + i], SX.hyd_vlv_closed[i] ? 1 : 0);
  }
  const bool apu_fail = lvg(lv_fail_apu) > 0.5;
  if (!apu_fail) apu_out = false;
  const bool apu_was = SF.apu_det;
  const bool adet = pwr && !cb_off(CB_APU_FIRE_DET), abtl = pwr && !cb_off(CB_FIRE_BTL_APU);
  SF.apu_det = apu_fail && !apu_out && !cb_off(CB_APU_FIRE_DET);
  if (SF.apu_det && !apu_was) apu_auto_t = 0;
  en.apu_fire = SF.apu_det;
  FXI.apu_burn = apu_fail && !apu_out; FXI.apu_agent = apu_ext_t >= 0;
  SF.apu_armed = abtl && (on(FIRE_APU) || SF.apu_det);
  bool discharge = false;
  if (SF.apu_det && abtl && !SF.apu_bottle_used) { apu_auto_t += t; if (apu_auto_t > 7.0 && lvg(lv_fail_apu) < 1.5) discharge = true; }   // hook 2: the bottle does not fire by itself
  if (SF.apu_armed && edge(APU_EXT) && !SF.apu_bottle_used) discharge = true;
  if (discharge) { SF.apu_bottle_used = true; if (SF.apu_det && !apu_leak) apu_ext_t = 1.5; }
  SF.apu_test = adet && on(APU_FIRE_TEST);
  SF.apu_test_t = SF.apu_test ? SF.apu_test_t + t : 0;
  if (apu_ext_t >= 0) { apu_ext_t -= t; if (apu_ext_t < 0) { apu_out = true; lvs(lv_fail_apu, 0); } }
  lamp(APU_FIRE_LT, pwr && (SF.apu_det || SF.apu_test) ? 1 : 0);
  SX.apu_btl_arm = SF.apu_armed && !SF.apu_bottle_used && !apu_leak;
  SX.apu_btl_low = abtl && (SF.apu_bottle_used || apu_leak);
  lamp(APU_EXT, SX.apu_btl_arm || SF.apu_test ? 1 : 0);                    // EXTG (bottle armed, or the test)
  // ---- baggage compartment smoke detection + extinguishing ([0] FWD, [1] AFT)
  {
    // BAGGAGE AFT TEST switch 1 / OFF / 2 tests the AFT compartment (two detectors) in both positions; the FWD compartment
    // has its own BAGGAGE FWD TEST push button (L:DH8D_SMOKE_TEST_FWD)
    const int pos = (int)std::lround(ctl(SMOKE_TEST));           // spring-loaded test switch, centre = OFF
    for (int i = 0; i < 2; i++) {
      const bool sdet = pwr && !cb_off(i ? CB_SMOKE_DET2 : CB_SMOKE_DET1);
      SF.smoke_test[i] = sdet && (lvg(lv_stest[i]) > 0.5 || (i == 1 && (pos == 0 || pos == 2)));
      SF.smoke[i] = sdet && lvg(lv_smoke[i]) > 0.5;
      const bool sx = lvg(lv_sx[i]) > 0.5, press = sx && !sx_prev[i];
      sx_prev[i] = sx;
      if (press && SF.smoke[i] && pwr && !cb_off(CB_FIRE_BTL_CGO) && !cb_off(CB_FIRE_BTL_APU) && !bagg_hi[i]) {
        bagg_hi[i] = SF.bagg_used[i] = true;                     // high-rate bottle into this compartment
        if (!SF.bagg_lrd && bagg_t[1 - i] < 0) bagg_t[i] = 0;    // then the metered bottle, one for both compartments
        smoke_clr_t[i] = 25;
      }
      if (bagg_t[i] >= 0) {                                     // metered bottle empty (FWD time: estimate)
        bagg_t[i] += t;
        if (bagg_t[i] > (i ? 420 : 120)) { SF.bagg_lrd = true; bagg_t[i] = -1; }
      }
      if (smoke_clr_t[i] >= 0) { smoke_clr_t[i] -= t; if (smoke_clr_t[i] < 0) lvs(lv_smoke[i], 0); }
      const bool det = SF.smoke[i] || SF.smoke_test[i];
      SF.bagg_arm[i] = det && !bagg_hi[i] && !cb_off(CB_CARGO_IND) && !cb_off(CB_FIRE_BTL_CGO);
      SF.bagg_extg[i] = det;
    }
    SF.lrd_low = lvg(lv_lrd) > 0.5;                              // low pressure in the shared low rate bottle: both LOW lights
    // LOW lights: with smoke in one compartment its light is its high-rate bottle and the other light the metered bottle; else each light is its own
    // high-rate bottle and both come on with the metered bottle empty (also in the tests)
    const bool one = SF.smoke[0] != SF.smoke[1];
    for (int i = 0; i < 2; i++) SF.bagg_low[i] = one ? (SF.smoke[i] ? bagg_hi[i] : SF.bagg_lrd) : bagg_hi[i] || SF.bagg_lrd;
    static double vent_t = 0;                                    // the vent valves follow the SMOKE light by 0.1 s
    const bool vcl = SF.smoke[1] || SF.smoke_test[1] || (pwr && bagg_hi[1]);
    vent_t = vcl ? vent_t + t : 0;
    if (!cb_off(CB_BAGG_VENT)) SF.vent_closed = vcl && vent_t > 0.1;
  }
  {
    const double req_v = lvg(lv_smk_air);
    const int req = req_v > 0.5 ? (int)std::lround(req_v) : 0;
    if (req == 0) smk_src = 0;
    else if (req >= 2 && req <= 6) smk_src = req;
    else if (smk_src == 0) smk_src = 2 + (int)std::fmod(std::floor(now() * 7.31), 5.0);
    const Air &ai = S.ai; const Elec &el = S.el;
    const bool pk_fd = lvg(lv_pack_on[0]) > 0.5, pk_cab = lvg(lv_pack_on[1]) > 0.5;
    double gen[2] = {0, 0};
    switch (smk_src) {
      case 2: case 3:                                            // bleed air: reaches the zones through any running pack
        if (ai.bleed[smk_src - 2] && (pk_fd || pk_cab)) { gen[0] += pk_fd ? 0.45 : 0.25; gen[1] += pk_cab ? 0.55 : 0.35; }
        break;
      case 4: if (pk_fd) { gen[0] += 0.75; gen[1] += 0.25; } break;      // flight compartment pack
      case 5: if (pk_cab) { gen[0] += 0.25; gen[1] += 0.75; } break;     // cabin pack
      case 6: if (ai.recirc) { gen[0] += 0.3; gen[1] += 0.7; } break;    // recirculation fan
      default: break;
    }
    // electrical: equipment on a main DC or an AC variable-frequency bus (gone with generators + batteries OFF)
    const bool elec_src = lvg(lv_smk_elec) > 0.5 && (el.v_l_main > 18 || el.v_r_main > 18 || el.v_ac_l > 100 || el.v_ac_r > 100);
    if (elec_src) { gen[0] += 0.8; gen[1] += 0.2; }
    // ventilation: fuselage leakage, fresh air from the packs, FWD outflow valve (exhausts forward), DUMP, open doors
    const double fwd = clamp(lvg(lv_fwd_pos), 0, 1), doors = S.wa.doors_open != 0 ? 1.0 / 60 : 0;
    const double vent[2] = {1.0 / 900 + ai.flow / 150 + fwd / 45 + (ai.dump ? 1.0 / 90 : 0) + doors,
                            1.0 / 900 + ai.flow / 150 + fwd / 150 + (ai.dump ? 1.0 / 30 : 0) + doors};
    for (int z = 0; z < 2; z++) {
      smk[z] += (0.02 * gen[z] * (1 - smk[z]) - vent[z] * smk[z]) * t;
      smk[z] = clamp(smk[z], 0, 1);
      if (smk[z] < 1e-4) smk[z] = 0;
      lvs(lv_smk_out[z], smk[z]);
    }
    lvs(lv_smk_src, elec_src ? 7 : smk_src);
  }
  SX.check_fire_det = SF.test_fire || loop_fault;
  S.wa.fire_bell = bell;
  lvs(lv_bell, bell ? 1 : 0);
}

// ---- state slots (keep.h)
DH8D_KEEP(fire) {
  KEEP(hyd_vlv_t, fmu_shut);
  KEEP(SF.bottle_used, SF.apu_bottle_used, SF.armed, SF.apu_armed, SF.det, SF.apu_det, SF.smoke, SF.bagg_arm, SF.bagg_low, SF.bagg_used, SF.bagg_lrd, SF.bagg_extg, SF.vent_closed, SF.lrd_low);
  KEEP(SF.fuel_vlv_open, SF.hyd_vlv_open, SF.fuel_cut, SF.hyd_cut, ext_t, apu_ext_t, apu_auto_t, vlv_t, fire_out, apu_out, shots, bagg_t, smoke_clr_t, sx_prev, bagg_hi, bagg_lo_started, smk, smk_src);
}
// ---- end of state slots

}  // namespace dh8d

DH8D_SYSTEM(fire, ::dh8d::O_FUEL - 2, ::dh8d::init, ::dh8d::update)
