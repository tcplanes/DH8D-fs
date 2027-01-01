// dh8d-fs air conditioning, bleed air, pressurization, avionics cooling and crew oxygen.
//  Control unit: each side has a digital and an analog channel on different main buses (left digital + right analog = L MAIN, right
//   digital + left analog = R MAIN). Digital: port switching, flow, both ports. Analog alone: the high pressure port stays shut, so only
//   low pressure air flows, little of it at low power. With both digital channels dead the pack valve closes: no pack at all.
//  Bleed: BLEED 1 / 2 open the engine bleed valves with the engine running and a channel of that side powered. FLOW MIN / NORM / MAX sets
//   the pack flow while both engines deliver; with one bleed only (switch, engine, BLEED HOT) the flow is that of MIN. APU bleed (apu.cpp)
//   only with both engine bleeds OFF, with its own flow: ground conditioning, cannot pressurise.
//  Packs: PACK = flight compartment pack, PACK2 = cabin pack, each OFF / AUTO / MAN. AUTO holds the zone at 15..27 C with a duct of
//   2.8..71 C, MAN sets the duct temperature 2.8..71 C straight from the selector (overshoots in a cold aircraft). One pack: 70 % of the
//   flow, the zone of the other one follows without its own control. PACK HOT and DUCT HOT (88 C) shut the pack down; the light goes out
//   when the overheat is gone and the pack switch is OFF. TEMP_CAB position 0 = F/A: the cabin attendant's panel sets the temperature.
//   Recirculation fan (AC): starts slow, then fast; slow with one pack only. Distribution damper: warm air low, cold air high.
//  Pressurization: aft outflow valve, aft safety valve, forward safety valve (FWD OUTFLOW knob / side-console lever: no power needed).
//   AUTO on the ground: valves open with the power levers below 60 deg. Above: take-off mode, 400 ft below the field at 300 ft/min; it
//   holds after lift-off until the schedule is above it (field above 8000 ft: until 5000 ft above the field), 10 minutes at most.
//   Flight: proportional schedule, 8000 ft cabin at 25 000 ft = 5.46 psi, the LDG ALT field in the descent. Landed with pressure: the
//   programmed rate for one minute, then the valves open. MAN: MAN DIFF drives the aft valve (50 s full travel). DUMP: valve fully open.
//   Forward valve open in AUTO: the aft valve closes to make up for it until it has no travel left. Relief 5.8 psi, aft valve; L:DH8D_FAIL_AFT_SAFETY = it is stuck shut: the forward one relieves at 6.25,
//   -0.5 psi. CABIN PRESS above 9800 ft. FAULT: controller failed or without power (AUTO freezes the valve), and in its power-up test.
//  CABIN indicator: L:DH8D_CAB_IND_ON, _DIFF (0.1 psi), _ALT (100 ft), _RATE (100 fpm); zero when failed. Raw: DH8D_CAB_DIFF / _ALT / _RATE.
//  Cabin barometric correction L:DH8D_CAB_BARO (in Hg), clicks L:DH8D_CAB_BARO_INC (0.01 each, consumed): turns LDG ALT into a pressure.
//  Ground connection L:DH8D_GND_AIR: conditioned air of a ground unit through a check valve into the supply duct behind the packs, then to both
//   zones with one temperature, 2.8..71 C. No bleed air, pack, control unit or power needed; the temperature selectors do not act on it, it
//   cannot pressurise. A running pack holds the check valve shut. Flow (that of the APU supply) and the regulation of the unit: estimates.
//  Heat load (estimates): outside air, sun, people, equipment; an open door mixes outside air in; ram ventilation L:DH8D_RAM_VENT 0..1.3 with
//   the bleeds off, unpressurised, forward valve open, best above 150 KIAS.
//  Avionics cooling: fans 1 and 2 on main power, fan 3 stands by for either. Batteries only: fan 1 (or 2) slow, no fan 3. On the ground the
//   fans rest below 5 C and run slow to 30 C. Two failed = FANS FAIL. Display temperature L:DH8D_DISP_T (estimate): HOT DISPLAYS above 70 C,
//   thermal shut-down above 85 C (L:DH8D_DU_OVHT_OFF), back below 75 C.
//  Crew oxygen: one cylinder (L:DH8D_OXY_PSI, follows the temperature), masks 1 / 2 and the observer's 3: L:DH8D_OXY_FLOWn, supply line
//   indicator L:DH8D_OXY_LINEn (1 green, 0 red), L:DH8D_OXY_MODEn 0 NORM (diluter), 1 100 %, 2 EMER. L:DH8D_OXY_LOW below the two-crew dispatch
//   pressure. L:DH8D_OXY_DISC 0 = overboard discharge disc gone.
//  Cracked windshield: L:DH8D_WSHLD_CRACK 1 outer ply, 2 inner ply too (flown above 3 psi for minutes, sooner above 210 KIAS): cabin leak.
//  Failure hooks: L:DH8D_FAIL_BLEED1_HOT / _BLEED2_HOT, _PACK_HOT_CAB / _FD, _PACK (cabin pack), _DUCT_HOT_CAB / _FD, _DEPRESS, _PRESS_AUTO (= _PRESS),
//   _CAB_IND, _APU_BLEED_HOT (apu.cpp), _AVIONICS_FANS (all), _AVX_FAN1 / 2 / 3, _OXY_LEAK, _OXY_VALVE (cylinder shut), _OXY_OVERPRESS, _WSHLD_CRACK.
#include "cb.h"
#include "keep.h"
#include "cabin.h"
#include "sys.h"
#include "../core/core_int.h"

namespace dh8d {

CabAir CA{false, 0.5};
GndAir GAIR;

static double isa_psi(double ft) { double p = 29.92 * std::pow(clamp(1 - 6.8756e-6 * ft, 0.05, 1.2), 5.2559); return p * 0.491154; }
static double psi_alt(double psi) { double r = psi / 0.491154 / 29.92; return (1 - std::pow(clamp(r, 0.01, 2), 1 / 5.2559)) / 6.8756e-6; }
constexpr double T_LO = 15, T_HI = 27, DUCT_LO = 2.8, DUCT_HI = 71, DUCT_HOT = 88;   // zone in AUTO, duct limits, overheat (C)
constexpr double PLA60 = 57.8;                                                       // power lever 60 deg on the scale of S.en.pla
constexpr double DIFF_MAX = 5.46, RELIEF_AFT = 5.8, RELIEF_FWD = 6.25, OXY_FULL = 1850;
static AV a_palt{"PRESSURE ALTITUDE", "feet", 0};
static AV a_slp{"SEA LEVEL PRESSURE", "inHg", 0}, a_cloud{"AMBIENT IN CLOUD", "bool", 0};
static AV a_lat{"PLANE LATITUDE", "degrees", 0}, a_lon{"PLANE LONGITUDE", "degrees", 0};
static AV a_pay[4] = {{"PAYLOAD STATION WEIGHT", "pounds", 3}, {"PAYLOAD STATION WEIGHT", "pounds", 4},
                      {"PAYLOAD STATION WEIGHT", "pounds", 5}, {"PAYLOAD STATION WEIGHT", "pounds", 6}};
static int damper = 0;                                           // distribution damper
static bool press_init = false, hot_l[2], pack_l[2], duct_l[2];   // latches: BLEED HOT by side, PACK HOT / DUCT HOT [0] flight compartment, [1] cabin
static double duct_sel_t[2], recirc_t = 0, pc_pwr_t = 0;
static double oxy_psi = OXY_FULL, cab_baro = 0, baro_out = -1, disp_t = -100, crack_stress = 0;
static bool du_off = false, crack_fail = false, disc_blown = false;
static bool to_on = false, was_air = false;                    // take-off mode of the pressure controller
static double to_alt = 0, to_t = 0, ldg_t = 0;
static int lv_fail_hot[2], lv_cab_alt, lv_cab_rate, lv_diff, lv_outflow, lv_snd_pack, lv_snd_fan, lv_duct[2], lv_cabt, lv_fdt, lv_packhot[2], lv_ducthot[2], lv_pauto,
    lv_fwd_lever, lv_fwd_pos, lv_oxy, lv_oxy_flow[3], lv_oxy_line[3], lv_oxy_mode[3], lv_mask3, lv_oxy_low, lv_oxy_leak, lv_oxy_valve, lv_pk[2], lv_to_mode, lv_fdep, lv_tind, lv_ldgsel,
    lv_fpack, lv_fpress, lv_find, lv_ind_on, lv_ind_diff, lv_ind_alt, lv_ind_rate, lv_baro, lv_baro_inc, lv_baro_hpa, lv_ram, lv_dispt, lv_duoff, lv_ffans, lv_ffan[3], lv_fan[3],
    lv_fovp, lv_disc, lv_fcrack, lv_crack, lv_lt_day, lv_recirc, lv_damper, lv_aft_sv, lv_faft, lv_ga, lv_ga_flow, lv_ga_t;
double sun_sin() {   // sine of the sun elevation (zulu time, day of year, aircraft position)
  static int zt = -2, zd = -2, us = -1, un = -1;
  if (zt == -2) { zt = dh8::plat::evar_id("ZULU TIME"); zd = dh8::plat::evar_id("ZULU DAY OF YEAR");
                  us = dh8::plat::unit_id("seconds"); un = dh8::plat::unit_id("number"); }
  const double h = (zt >= 0 ? dh8::plat::evar_get(zt, us) : 0) / 3600.0, doy = zd >= 0 ? dh8::plat::evar_get(zd, un) : 0;
  const double d2r = 3.14159265358979 / 180, lat = a_lat.get() * d2r;
  const double decl = 23.44 * d2r * std::sin(2 * 3.14159265358979 * (284 + doy) / 365.0);
  const double ha = (h + a_lon.get() / 15.0 - 12) * 15 * d2r;
  return std::sin(lat) * std::sin(decl) + std::cos(lat) * std::cos(decl) * std::cos(ha);
}

static void init() {
  struct L { int *id; const char *n; };
  const L k[] = {{&lv_fail_hot[0], "DH8D_FAIL_BLEED1_HOT"}, {&lv_fail_hot[1], "DH8D_FAIL_BLEED2_HOT"}, {&lv_cab_alt, "DH8D_CAB_ALT"}, {&lv_cab_rate, "DH8D_CAB_RATE"}, {&lv_diff, "DH8D_CAB_DIFF"},
    {&lv_outflow, "DH8D_OUTFLOW"}, {&lv_snd_pack, "DH8D_SND_PACK"}, {&lv_snd_fan, "DH8D_SND_RECIRC_FAN"}, {&lv_duct[0], "DH8D_DUCT_T_FD"}, {&lv_duct[1], "DH8D_DUCT_T_CAB"}, {&lv_cabt, "DH8D_CAB_T"},
    {&lv_fdt, "DH8D_FD_T"}, {&lv_packhot[0], "DH8D_FAIL_PACK_HOT_FD"}, {&lv_packhot[1], "DH8D_FAIL_PACK_HOT_CAB"}, {&lv_ducthot[0], "DH8D_FAIL_DUCT_HOT_FD"}, {&lv_ducthot[1], "DH8D_FAIL_DUCT_HOT_CAB"},
    {&lv_pauto, "DH8D_FAIL_PRESS_AUTO"}, {&lv_fwd_lever, "DH8D_FWD_OUTFLOW_LEVER"}, {&lv_fwd_pos, "DH8D_FWD_OUTFLOW_POS"}, {&lv_fdep, "DH8D_FAIL_DEPRESS"}, {&lv_tind, "DH8D_TEMP_IND"},
    {&lv_ldgsel, "DH8D_LDG_ALT_SEL"}, {&lv_fpack, "DH8D_FAIL_PACK"}, {&lv_fpress, "DH8D_FAIL_PRESS"}, {&lv_find, "DH8D_FAIL_CAB_IND"}, {&lv_oxy, "DH8D_OXY_PSI"}, {&lv_oxy_flow[0], "DH8D_OXY_FLOW1"},
    {&lv_oxy_flow[1], "DH8D_OXY_FLOW2"}, {&lv_oxy_flow[2], "DH8D_OXY_FLOW3"}, {&lv_oxy_line[0], "DH8D_OXY_LINE1"}, {&lv_oxy_line[1], "DH8D_OXY_LINE2"}, {&lv_oxy_line[2], "DH8D_OXY_LINE3"},
    {&lv_oxy_mode[0], "DH8D_OXY_MODE1"}, {&lv_oxy_mode[1], "DH8D_OXY_MODE2"}, {&lv_oxy_mode[2], "DH8D_OXY_MODE3"}, {&lv_mask3, "DH8D_OXY_MASK3"}, {&lv_oxy_low, "DH8D_OXY_LOW"},
    {&lv_oxy_leak, "DH8D_FAIL_OXY_LEAK"}, {&lv_oxy_valve, "DH8D_FAIL_OXY_VALVE"}, {&lv_pk[0], "DH8D_PACK_ON_FD"}, {&lv_pk[1], "DH8D_PACK_ON_CAB"}, {&lv_to_mode, "DH8D_PRESS_TO_MODE"},
    {&lv_ind_on, "DH8D_CAB_IND_ON"}, {&lv_ind_diff, "DH8D_CAB_IND_DIFF"}, {&lv_ind_alt, "DH8D_CAB_IND_ALT"}, {&lv_ind_rate, "DH8D_CAB_IND_RATE"}, {&lv_baro, "DH8D_CAB_BARO"},
    {&lv_baro_inc, "DH8D_CAB_BARO_INC"}, {&lv_baro_hpa, "DH8D_CAB_BARO_HPA"}, {&lv_ram, "DH8D_RAM_VENT"}, {&lv_dispt, "DH8D_DISP_T"}, {&lv_duoff, "DH8D_DU_OVHT_OFF"},
    {&lv_ffans, "DH8D_FAIL_AVIONICS_FANS"}, {&lv_ffan[0], "DH8D_FAIL_AVX_FAN1"}, {&lv_ffan[1], "DH8D_FAIL_AVX_FAN2"}, {&lv_ffan[2], "DH8D_FAIL_AVX_FAN3"}, {&lv_fan[0], "DH8D_AVX_FAN1"},
    {&lv_fan[1], "DH8D_AVX_FAN2"}, {&lv_fan[2], "DH8D_AVX_FAN3"}, {&lv_fovp, "DH8D_FAIL_OXY_OVERPRESS"}, {&lv_disc, "DH8D_OXY_DISC"}, {&lv_fcrack, "DH8D_FAIL_WSHLD_CRACK"},
    {&lv_crack, "DH8D_WSHLD_CRACK"}, {&lv_lt_day, "DH8D_LT_DAY"}, {&lv_recirc, "DH8D_RECIRC_SPD"}, {&lv_damper, "DH8D_DIST_DAMPER"}, {&lv_aft_sv, "DH8D_AFT_SAFETY_POS"}, {&lv_faft, "DH8D_FAIL_AFT_SAFETY"},
    {&lv_ga, "DH8D_GND_AIR"}, {&lv_ga_flow, "DH8D_GND_AIR_FLOW"}, {&lv_ga_t, "DH8D_GND_AIR_T"}};
  for (const L &x : k) *x.id = lv(x.n);
  S.ai.ldg_alt = 0; S.ai.outflow = 1;
}

static void update() {
  Air &a = S.ai;
  const double t = dt();
  const bool dc = S.el.dc_any();
  {
    const double x = clamp((std::asin(clamp(sun_sin(), -1, 1)) * 57.29577951 + 4) / 12, 0, 1);
    lvs(lv_lt_day, 0.375 + 0.625 * x * x * (3 - 2 * x));
  }
  const bool ac = S.el.v_ac_l > 100 || S.el.v_ac_r > 100;
  // ---------------------------------------------------------------- control unit channels, bleed
  const bool dig[2] = {cbp(CB_BLEED_L_AUTO), cbp(CB_BLEED_R_AUTO)}, ana[2] = {cbp(CB_BLEED_L_MAN), cbp(CB_BLEED_R_MAN)};
  double sup[2];                                                 // what each engine can deliver, 0..1
  for (int i = 0; i < 2; i++) {
    const Ctl sw = i ? BLEED2 : BLEED1;
    const bool fail_hot = lvg(lv_fail_hot[i]) > 0.5, ch = dig[i] || ana[i];
    a.bleed[i] = on(sw) && S.en.running[i] && ch && !S.en.fire_handle[i] && !hot_l[i];
    sup[i] = !a.bleed[i] ? 0 : dig[i] || S.en.nh[i] > 80 ? 1 : 0.4;                    // analog alone: low pressure air only
    const double bleed_t = 140 + S.en.trq[i] * 0.6 + (fail_hot ? 160 : 0);
    a.duct_t[i] = lag(a.duct_t[i] == 0 ? S.oat : a.duct_t[i], on(sw) && S.en.running[i] ? bleed_t : S.oat, 6, t);
    if (ch && (a.duct_t[i] > 260 || (fail_hot && S.en.running[i]))) hot_l[i] = true;   // the sensors work with the switch OFF as well
    if (hot_l[i] && a.duct_t[i] < 200 && !on(sw) && !fail_hot) hot_l[i] = false;       // cooled down and the switch cycled
    static double port_t[2]; static int lv_nui[2] = {-1, -1}; if (lv_nui[i] < 0) lv_nui[i] = lv(i ? "DH8D_FAIL_BLEED2_HOT_LT" : "DH8D_FAIL_BLEED1_HOT_LT");   // the light only, for moments, while the high pressure port is open
    const bool port = lvg(lv_nui[i]) > 0.5 && !S.on_ground && a.bleed[i] && dig[i] && S.en.nh[i] < 80;       // at low power in flight; 8 s in every 60 s (estimate)
    port_t[i] = port ? port_t[i] + t : 0;
    a.hot[i] = (hot_l[i] && ch) || (port && std::fmod(port_t[i], 60) > 3 && std::fmod(port_t[i], 60) < 11);   // both channels dead: no caution
    lamp(sw, dc && !on(sw) ? 1 : 0);
    lamp2(sw, a.hot[i] ? 1 : 0);
  }
  const int nb = a.bleed[0] + a.bleed[1];
  const int pm[2] = {(int)std::lround(ctl(PACK)), (int)std::lround(ctl(PACK2))};       // [0] flight compartment, [1] cabin
  const bool src = nb > 0 || a.apu_bleed_open, ecu = dig[0] || dig[1];
  bool pw[2], pk[2], warm_run[2];
  for (int z = 0; z < 2; z++) {   // AUTO works on the digital, MAN on the analog channel of the side; left = flight compartment, right = cabin
    pw[z] = ecu && (pm[z] == 2 ? ana[z] : dig[z]);
    if (!ecu) pack_l[z] = duct_l[z] = false;
    warm_run[z] = src && pm[z] > 0 && pw[z];                                           // selected, air and control there
    pk[z] = warm_run[z] && !pack_l[z] && !duct_l[z];
  }
  const int npk = pk[0] + pk[1];
  a.pack_mode = pm[0] > pm[1] ? pm[0] : pm[1];
  a.man = (pk[0] && pm[0] == 2) || (pk[1] && pm[1] == 2);
  a.packs = npk > 0;
  const int sel_f = nb == 2 ? (int)std::lround(ctl(BLEED_FLOW)) : 0;                   // one bleed: MIN level whatever is selected
  a.flow = !a.packs ? 0 : (!nb ? 0.8 : (sel_f == 0 ? 0.6 : sel_f == 1 ? 0.85 : 1.0) * std::fmax(sup[0], sup[1])) * (npk == 2 ? 1.0 : 0.7);
  lvs(lv_pk[0], pk[0] ? 1 : 0); lvs(lv_pk[1], pk[1] ? 1 : 0);
  a.recirc = on(RECIRC) && ac;
  recirc_t = a.recirc ? recirc_t + t : 0;
  const int rspd = !a.recirc ? 0 : recirc_t < 5 || npk == 1 ? 1 : 2;
  lamp(RECIRC, a.recirc ? 1 : 0);
  lvs(lv_recirc, rspd);
  lvs(lv_snd_fan, rspd * 0.5);

  // ---------------------------------------------------------------- temperature control
  const double kc = ctl(TEMP_CAB);
  const bool fa_sel = kc < 0.5;                                  // F/A detent
  CA.fa_ctl = fa_sel && dig[1];
  const double warmth[2] = {clamp(ctl(TEMP_FD) / 6, 0, 1), fa_sel ? clamp(CA.fa_pos, 0, 1) : clamp((kc - 1) / 5, 0, 1)};   // 0 full cool .. 1 full warm
  const double sel[2] = {T_LO + (T_HI - T_LO) * warmth[0], T_LO + (T_HI - T_LO) * warmth[1]};
  // a flight that starts in the air or with an engine running is not cold-soaked
  if (a.cab_t == 0 && a.fd_t == 0) { const bool warm = !S.on_ground || S.en.running[0] || S.en.running[1]; a.cab_t = warm ? sel[1] : S.oat; a.fd_t = warm ? sel[0] : S.oat; }
  double *comp[2] = {&a.fd_t, &a.cab_t};
  const double tat_c = (S.oat + 273.15) * (1 + 0.18 * S.mach * S.mach) - 273.15;       // ram recovery temperature
  const double sun = std::fmax(0, sun_sin()) * (a_cloud.get() > 0.5 ? 0.3 : 1.0);
  double pay_lb = 0; for (auto &p : a_pay) pay_lb += std::fmax(0, p.get());
  const double npax = clamp(pay_lb / 185.0, 0, 90);
  const double outside = S.on_ground ? S.oat + 10 * sun : tat_c + 12 + 5 * sun;
  const double env_z[2] = {outside + 7.5, outside + 4 + 0.08 * npax};                  // [0] flight compartment (avionics + crew), [1] cabin
  const bool door_open = S.on_ground && S.wa.doors_open != 0;
  const double fwd = lvg(lv_fwd_lever) > 0.5 ? 1.0 : clamp(ctl(FWD_OUTFLOW) / 4.0, 0, 1);   // forward safety valve
  const double ram = !S.on_ground && nb == 0 && a.diff < 0.5 ? fwd * clamp((S.ias - 60) / 90, 0, 1.3) : 0;
  lvs(lv_ram, ram);
  {                                                              // ground connection
    static double pub = 0; static int seq = state_load_seq();
    const double v = lvg(lv_ga);
    if (v != pub) GAIR.conn = v > 0.5;                             // written from outside (state, panel)
    if (!S.on_ground || seq != state_load_seq()) GAIR.conn = false;
    seq = state_load_seq();
    lvs(lv_ga, pub = GAIR.conn ? 1 : 0);
    const bool blow = GAIR.conn && !a.packs;                       // the air of a pack holds the check valve shut
    const double want = (GAIR.target - 0.4 * env_z[1]) / 0.6 + (GAIR.target - a.cab_t) * 1.5;
    if (!GAIR.conn) GAIR.supply = S.oat; else GAIR.supply = lag(GAIR.supply, clamp(want, DUCT_LO, DUCT_HI), 25, t);
    GAIR.flow = lag(GAIR.flow, blow ? 0.8 : 0, 3, t);
    if (!blow && GAIR.flow < 0.01) GAIR.flow = 0;
    lvs(lv_ga_flow, GAIR.flow); lvs(lv_ga_t, GAIR.supply);
  }
  const bool gair = GAIR.conn && !a.packs && GAIR.flow > 0.2;
  lvs(lv_snd_pack, std::fmax(a.flow, GAIR.flow));                  // air from the outlets
  for (int z = 0; z < 2; z++) {
    const int k = z ? 0 : 1;                                     // SX index 0 = cabin, 1 = flight compartment
    const bool zman = pm[z] == 2;
    // overheat of the supply duct: the hot air keeps coming until the pack switch is OFF
    const bool dh = warm_run[z] && (lvg(lv_ducthot[z]) > 0.5 || SX.apu_bl_hot);
    double duct = *comp[z];
    if (dh) duct = 95;
    else if (gair) duct = GAIR.supply;
    else if (pk[z] && !zman) duct = clamp(sel[z] + (sel[z] - *comp[z]) * 3, DUCT_LO, DUCT_HI);
    else if (pk[z]) duct = DUCT_LO + (DUCT_HI - DUCT_LO) * warmth[z] + clamp((15 - *comp[z]) * 1.5, 0, 30) * warmth[z];   // no feedback from the zone: runs past the limit in a cold aircraft
    duct_sel_t[z] = lag(duct_sel_t[z] == 0 ? *comp[z] : duct_sel_t[z], duct, dh ? 15 : 20, t);
    const double env = env_z[z];
    // zone: AUTO settles on the selector, MAN on a duct / heat-load mix; its pack off but the other running: shared air
    // without own control; both off -> drifts to the environment
    const double other = duct_sel_t[1 - z];
    double settle = pk[z] ? (!zman ? sel[z] : duct_sel_t[z] * 0.6 + env * 0.4) : gair ? duct_sel_t[z] * 0.6 + env * 0.4 : a.packs ? other * 0.5 + env * 0.5 : env;
    double tc = pk[z] ? 150 / std::fmax(a.flow, 0.3) : gair ? 150 / std::fmax(GAIR.flow, 0.3) : a.packs ? 500 : 1200;
    if (door_open) { const double q = pk[z] || gair ? (z ? 0.3 : 0.15) : (z ? 0.7 : 0.4); settle += (S.oat - settle) * q; tc = std::fmin(tc, 400); }
    if (ram > 0.05) { const double q = 0.8 * std::fmin(ram, 1.0); settle = settle * (1 - q) + tat_c * q; tc = std::fmin(tc, 300 / ram); }
    *comp[z] = lag(*comp[z], settle, tc, t);
    if (pk[z] && (lvg(lv_packhot[z]) > 0.5 || SX.apu_bl_hot || (z == 1 && lvg(lv_fpack) > 0.5))) pack_l[z] = true;
    if (ecu && duct_sel_t[z] > DUCT_HOT) duct_l[z] = true;
    if (pm[z] == 0) { pack_l[z] = false; if (duct_sel_t[z] <= DUCT_HOT) duct_l[z] = false; }
    SX.pack_hot[k] = ecu && pack_l[z];
    SX.duct_hot[k] = ecu && duct_l[z];
    lvs(lv_duct[z], duct_sel_t[z]);
  }
  lvs(lv_cabt, a.cab_t); lvs(lv_fdt, a.fd_t);
  {                                                              // distribution damper: -1 warm air low, 0 middle, 1 cold air high; stays put without the right digital channel
    if (dig[1] && (pk[1] || gair)) damper = duct_sel_t[1] > (damper < 0 ? 26 : 30) ? -1 : duct_sel_t[1] < (damper > 0 ? 18 : 14) ? 1 : 0;
    lvs(lv_damper, damper);
  }
  {                                                              // temperature indicator: CABIN / CAB DUCT / FC DUCT selector
    const int ds = (int)std::lround(ctl(DUCT_SEL));
    static int lv_terr = -2; if (lv_terr == -2) lv_terr = lv("DH8D_FAIL_CAB_T_IND");       // the reading of the cabin 9 C too high, the attendant's panel and the regulation are right
    lvs(lv_tind, !dc || cb_off(CB_DUCT_TEMP) ? 0 : ds == 0 ? a.cab_t + (lvg(lv_terr) > 0.5 ? 9 : 0) : ds == 1 ? duct_sel_t[1] : duct_sel_t[0]);
  }

  // ---------------------------------------------------------------- pressurization
  const int n = enc(LDG_ALT);
  if (n && dc) a.ldg_alt = clamp(a.ldg_alt + n * 100, -2000, 14000);
  lvs(lv_ldgsel, a.ldg_alt);
  {                                                              // cabin barometric correction
    if (cab_baro <= 0) { const double q = a_slp.get(); cab_baro = q > 27 && q < 32 ? std::round(q * 100) / 100 : 29.92; }
    const double ext = lvg(lv_baro);
    if (baro_out >= 0 && ext != baro_out && ext > 27 && ext < 32) cab_baro = ext;      // written from outside (state, EFB)
    const double clk = lvg(lv_baro_inc);
    if (clk != 0) { lvs(lv_baro_inc, 0); cab_baro = clamp(cab_baro + std::lround(clk) * 0.01, 27.5, 31.5); }
    lvs(lv_baro, cab_baro); baro_out = cab_baro; lvs(lv_baro_hpa, cab_baro * 33.8639);
  }
  const double alt = a_palt.get(), pamb = isa_psi(alt);
  // a flight loaded in the air has a pressurised cabin (starts in the air: dh8d_core.cpp air_seq too), one loaded on the ground the field pressure
  { static double alt_prev = 0; static int seq = 0;
    const bool load = state_load_seq() != seq; seq = state_load_seq();                 // dh8d_core.cpp: more than 5 NM in one frame
    if (!press_init || (load && std::fabs(alt - alt_prev) > 1500)) {
      a.cab_alt = S.on_ground ? alt : std::fmin(alt, std::fmax(alt * 0.32, psi_alt(pamb + DIFF_MAX))); a.cab_rate = 0; press_init = true;
      to_on = was_air = false; ldg_t = 0;
      if (!S.on_ground) { a.cab_t = std::fmax(a.cab_t, sel[1]); a.fd_t = std::fmax(a.fd_t, sel[0]); }
    }
    alt_prev = alt; }
  const bool cpc_pwr = cbp(CB_PRESS_AUTO), man_pwr = cbp(CB_PRESS_MAN);
  const bool man = on(PRESS_MODE);
  a.dump = on(PRESS_DUMP) && cover(PRESS_DUMP) > 0.5 && (cpc_pwr || man_pwr);
  const bool auto_fail = lvg(lv_pauto) > 0.5 || lvg(lv_fpress) > 0.5 || !cpc_pwr;
  pc_pwr_t = cpc_pwr ? pc_pwr_t + t : 0;
  SX.press_fault = dc && (auto_fail || pc_pwr_t < 2);            // controller failed or without power, or its power-up test
  lamp(PRESS_FAULT, SX.press_fault ? 1 : 0);
  lvs(lv_fwd_pos, fwd);
  // cracked windshield: stress builds above 3.0 psi (+0.05 tolerance; faster above 210 KIAS); the inner ply fails at
  // 300 (5 min at 5.46 psi, ~8 min at 4 psi)
  const bool crack = lvg(lv_fcrack) > 0.5;
  if (!crack) { crack_stress = 0; crack_fail = false; }
  else if (!S.on_ground) crack_stress += ((a.diff > 3.05 ? 0.25 + 0.75 * (a.diff - 3.0) / 2.46 : 0) + (a.diff > 3.05 && S.ias > 210 ? 0.5 : 0)) * t;
  if (crack_stress > 300) crack_fail = true;
  lvs(lv_crack, !crack ? 0 : crack_fail ? 2 : 1);
  // openings the controller cannot close: the forward valve, a structural leak (rapid depressurization: 40000 fpm, a lost window ply or a
  // door 15000 fpm, estimates), a leak fed by another system (SX.cab_leak_ext)
  const double leak_ext = clamp(SX.cab_leak_ext, 0, 1);
  const bool dep = lvg(lv_fdep) > 0.5, hull = dep || crack_fail || leak_ext > 0.5;
  const double hull_fpm = dep ? 40000 : 15000;
  const double xo = fwd * 0.9 + (dep ? 1.0 : crack_fail ? 0.6 : 0.0) + leak_ext;
  const bool pressurising = a.packs && nb > 0;                   // APU bleed cannot pressurise
  // take-off mode: from 60 deg power lever on the ground; after lift-off until the schedule takes over or 10 minutes
  const double sched = alt * 0.32;
  if (S.on_ground) {
    to_on = S.en.pla[0] > PLA60 && S.en.pla[1] > PLA60;
    if (to_on) { to_alt = alt; to_t = 0; }
    if (was_air) ldg_t = a.diff > 0.02 ? 60 : 0;                 // landed with pressure: one minute at the programmed rate
    ldg_t = std::fmax(0, ldg_t - t);
  } else {
    ldg_t = 0; to_t += t;
    if (to_t > 600 || (to_alt > 8000 ? alt > to_alt + 5000 : sched >= to_alt - 400)) to_on = false;
  }
  was_air = !S.on_ground;
  if (man || auto_fail || a.dump) to_on = false;
  lvs(lv_to_mode, to_on ? 1 : 0);
  // aft safety valve: held open on the ground with an engine or the APU running, shut in the take-off mode; relieves above its limit
  const bool aft_shut = lvg(lv_faft) > 0.5;
  const double rel = aft_shut ? RELIEF_FWD : RELIEF_AFT;
  const bool asv = !aft_shut && S.on_ground && !to_on && ldg_t <= 0 && cpc_pwr && (S.en.running[0] || S.en.running[1] || S.en.apu_run);
  // MAN DIFF: the spring-loaded DECR / INCR toggle (PRESS_MAN_SW); the 2D-panel knob PRESS_MAN does the same
  const int msw_t = (int)std::lround(ctl(PRESS_MAN_SW));
  const int msw = !man_pwr ? 1 : msw_t != 1 ? msw_t : (int)std::lround(ctl(PRESS_MAN));   // 0 DECR, 1 hold, 2 INCR (electric actuator)
  // what the inflow can hold against a given total valve opening (psi): one law for AUTO and MAN, so that changing the mode does not
  // move the cabin. One bleed on one pack still holds the full differential
  const double cap = 13.5 * a.flow;
  auto hold_psi = [&](double open) { return std::fmin(cap * std::pow(1 - clamp(open, 0, 1), 1.5), rel + 0.2); };
  auto open_for = [&](double d) { return 1 - std::pow(clamp(d / std::fmax(cap, 0.1), 0, 1), 2.0 / 3); };
  double rate_tgt, of_tgt;
  if (a.dump) {
    of_tgt = 1;
    rate_tgt = clamp((alt - a.cab_alt) * 2, -3000, 3000);
  } else if (!pressurising) {
    // no inflow: fuselage leakage, faster through any open valve. AUTO drives the aft valve shut in flight and in the take-off mode;
    // MAN leaves it to the MAN DIFF switch
    of_tgt = man ? clamp(a.outflow - (msw - 1) * 0.02 * t, 0, 1) : auto_fail ? a.outflow : S.on_ground && !to_on ? 1 : 0;
    const double open = clamp(a.outflow + xo + (asv ? 1 : 0), 0, 1);
    rate_tgt = clamp((alt - a.cab_alt) * (0.25 + 1.25 * open), -(400 + 1600 * open), 400 + 1600 * open);
  } else if (man || auto_fail) {
    // MAN: the switch drives the aft valve (about 50 s stop to stop). AUTO failed: the valve stays where it was
    of_tgt = man ? clamp(a.outflow - (msw - 1) * 0.02 * t, 0, 1) : a.outflow;
    rate_tgt = clamp(psi_alt(pamb + hold_psi(a.outflow + xo + (asv ? 1 : 0))) - a.cab_alt, hull ? -hull_fpm : -2500, hull ? hull_fpm : 2500);
  } else if (S.on_ground) {
    // take-off mode: 400 ft below the field at 300 ft/min; else the valves are open, after a landing with pressure one minute at the programmed rate
    const double lim = to_on || ldg_t > 0 ? 300 : 2000;
    rate_tgt = clamp(((to_on ? alt - 400 : alt) - a.cab_alt) * (lim > 300 ? 6 : 2), -lim, lim);
    of_tgt = to_on || ldg_t > 0 ? clamp(open_for(std::fmax(isa_psi(a.cab_alt + rate_tgt) - pamb, 0)) - xo, 0, 1) : 1;
  } else {
    // AUTO: proportional schedule (8000 ft cabin at 25 000 ft), landing field during descent
    const double cab_min = psi_alt(pamb + DIFF_MAX);
    double tgt = std::fmax(sched, cab_min);
    // landing field as a pressure altitude: the selected elevation with the cabin barometric correction
    const double ldg = psi_alt(cab_baro * 0.491154 * std::pow(clamp(1 - 6.8756e-6 * a.ldg_alt, 0.05, 1.2), 5.2559));
    if (S.vs < -300) tgt = std::fmax(std::fmin(tgt, std::fmax(ldg, cab_min)), ldg - 200);
    tgt = to_on ? std::fmax(to_alt - 400, cab_min) : std::fmax(tgt, std::fmin(ldg - 200, alt));
    // the cabin stays on the proportional schedule when the aircraft climbs or descends fast (rates: estimate)
    const double up = clamp(0.32 * S.vs, 500, 900);
    const double dn = S.vs < -300 && alt > ldg + 300 ? clamp(-S.vs * (a.cab_alt - ldg) / (alt - ldg), 300, 900) : 300;
    rate_tgt = clamp((tgt - a.cab_alt) * 1.0, -dn, up);
    if (a.cab_alt < cab_min) rate_tgt = std::fmax(rate_tgt, std::fmin((cab_min - a.cab_alt) * 6, 2500));   // limit first
    if (a.cab_alt > alt - 50) rate_tgt = std::fmin(rate_tgt, clamp((alt - a.cab_alt) * 6, -2500, 0));       // valves open: the cabin follows
    // aft valve position the controller needs; the forward valve takes part of the outflow, and once the aft valve is
    // shut the controller has lost authority: the differential bleeds off through the forward valve
    of_tgt = clamp(open_for(std::fmax(isa_psi(a.cab_alt + rate_tgt) - pamb, 0)) - xo, 0, 1);
    const double floor_alt = psi_alt(pamb + hold_psi(xo));       // more differential than the inflow can hold: cabin climbs to it
    if (a.cab_alt < floor_alt - 20) rate_tgt = clamp((floor_alt - a.cab_alt) * (hull ? 4 : 1), rate_tgt, hull ? hull_fpm : 2500);
  }
  a.outflow = man && !a.dump ? of_tgt : lag(a.outflow, of_tgt, 2, t);
  a.cab_rate = lag(a.cab_rate, rate_tgt, hull ? 1 : 3, t);
  a.cab_alt += a.cab_rate / 60 * t;
  a.diff = isa_psi(a.cab_alt) - pamb;
  const bool relief = a.diff >= rel;
  if (relief) { a.diff = std::fmax(rel, a.diff - 0.2 * t); a.cab_alt = psi_alt(pamb + a.diff); }   // the aft valve freed above its own limit: down at 0.2 psi/s
  if (a.diff < -0.5) { a.cab_alt = psi_alt(pamb - 0.5); a.diff = -0.5; }
  lvs(lv_aft_sv, asv ? 1 : relief && !aft_shut ? 0.2 : 0);
  if (relief && aft_shut) lvs(lv_fwd_pos, std::fmax(fwd, 0.2));
  a.pressure_warn = dc && a.cab_alt > 9800;
  lamp(CAB_PRESS_LT, a.pressure_warn ? 1 : 0);
  // the cabin altitude / rate / differential indicators are electric: all three read zero without power or when failed
  const bool ind = dc && lvg(lv_find) < 0.5;
  lvs(lv_cab_alt, ind ? a.cab_alt : 0); lvs(lv_cab_rate, ind ? a.cab_rate : 0); lvs(lv_diff, ind ? a.diff : 0); lvs(lv_outflow, a.outflow);
  lvs(lv_ind_on, dc ? 1 : 0);
  lvs(lv_ind_diff, ind ? std::round(a.diff * 10) / 10 : 0);
  lvs(lv_ind_alt, ind ? std::round(a.cab_alt / 100) * 100 : 0);
  lvs(lv_ind_rate, ind ? std::round(clamp(a.cab_rate, -9900, 9900) / 100) * 100 : 0);  // two digits on the CABIN display

  // ---------------------------------------------------------------- avionics / display cooling
  {
    const bool all = lvg(lv_ffans) > 0.5, cont = !cb_off(CB_FAN_CONT), gen = S.el.dc_gen_on[0] || S.el.dc_gen_on[1] || S.el.dc_ext || S.el.apu_gen_on || S.el.tru_on[0] || S.el.tru_on[1],
               main = gen && (S.el.v_l_main > 18 || S.el.v_r_main > 18);   // more than the batteries
    const bool ok[3] = {!all && cont && !cb_off(CB_FAN1_PRI, CB_FAN1_SEC) && lvg(lv_ffan[0]) < 0.5, !all && cont && !cb_off(CB_FAN2_PRI, CB_FAN2_SEC) && lvg(lv_ffan[1]) < 0.5,
                        !all && cont && !cb_off(CB_FAN3_PRI, CB_FAN3_SEC) && lvg(lv_ffan[2]) < 0.5};
    static bool rest = false, slow = false;                      // thermal switches, on the ground only
    if (!S.on_ground) rest = slow = false;
    else { rest = a.fd_t < (rest ? 6 : 5); slow = a.fd_t < (slow ? 31 : 30); }
    int spd[3] = {0, 0, 0};                                      // 0 off, 1 slow, 2 fast
    if (dc && !main) { if (ok[0]) spd[0] = 1; else if (ok[1]) spd[1] = 1; }
    else if (dc && !rest) {
      const int s = slow ? 1 : 2;
      spd[0] = ok[0] ? s : 0; spd[1] = ok[1] ? s : 0; spd[2] = ok[2] && !(ok[0] && ok[1]) ? s : 0;
    }
    int air = 0; for (int i = 0; i < 3; i++) { air += spd[i]; lvs(lv_fan[i], spd[i]); }
    const bool failed = !main ? !ok[0] && !ok[1] : ok[0] + ok[1] + ok[2] < 2;
    const double rise = !dc ? 0 : rest || air >= 2 ? 15 : air == 1 ? 25 : 62;
    if (disp_t < -99) disp_t = a.fd_t + (dc ? 15 : 0);
    disp_t = lag(disp_t, a.fd_t + rise, 600, t);
    if (disp_t > 85) du_off = true; else if (disp_t < 75) du_off = false;
    SX.fans_fail_cool = dc && failed;
    SX.hot_displays = dc && disp_t > 70;
    lvs(lv_dispt, disp_t); lvs(lv_duoff, dc && du_off ? 1 : 0);
  }

  // ---------------------------------------------------------------- crew oxygen
  {
    const bool open = lvg(lv_oxy_valve) < 0.5;                   // cylinder valve
    const double thin = isa_psi(clamp(a.cab_alt, -2000, 40000)) / isa_psi(0);          // a breath holds less gas in thin air
    double use = 0;
    for (int i = 0; i < 3; i++) {
      const bool mask = i == 0 ? on(OXY_MASK1) : i == 1 ? on(OXY_MASK2) : lvg(lv_mask3) > 0.5, line = open && oxy_psi > 40, flow = mask && line;
      const int md = (int)std::lround(lvg(lv_oxy_mode[i]));
      // NORM: oxygen share by cabin altitude, two crew on the dispatch pressure for two hours at 14 000 ft
      const double share = md == 2 ? 1.5 : md == 1 ? 1.0 : clamp(0.3 + a.cab_alt / 52000.0, 0.3, 1.0);
      if (flow) use += 14.0 * share * thin;                      // psi per minute per mask at 100 %, sea level
      lvs(lv_oxy_flow[i], flow ? 1 : 0); lvs(lv_oxy_line[i], line ? 1 : 0);
    }
    { static bool leak = false; const bool lk = lvg(lv_oxy_leak) > 0.5; if (leak && !lk) oxy_psi = OXY_FULL; leak = lk; if (lk) use += 220; }   // repaired = cylinder changed
    // overpressure: the burst disc goes, the cylinder vents overboard; cleared hook = serviced
    if (lvg(lv_fovp) > 0.5) disc_blown = true;
    else if (disc_blown) { disc_blown = false; oxy_psi = OXY_FULL; }
    if (disc_blown) use += 6000;
    lvs(lv_disc, disc_blown ? 0 : 1);
    oxy_psi = std::fmax(0, oxy_psi - use / 60 * t);
    const double gauge = oxy_psi * (273.15 + clamp(a.fd_t, -40, 50)) / 294.15;   // the cylinder: also with its valve shut, then only the line indicators turn red
    lvs(lv_oxy, gauge);
    lvs(lv_oxy_low, gauge < 1300 ? 1 : 0);
  }
}

// ---- state slots (keep.h)
DH8D_KEEP(air) {
  Air &a = S.ai;
  KEEP(a.ldg_alt, a.duct_t, a.cab_t, a.fd_t, a.bleed, a.packs, a.recirc, a.hot, a.outflow, a.flow, a.apu_bleed_open, a.dump, a.man, a.pack_mode);
  KEEP(hot_l, pack_l, duct_l, duct_sel_t, recirc_t, pc_pwr_t, damper, oxy_psi, crack_stress, du_off, crack_fail, disc_blown, CA.fa_pos);
  if (k.here()) KEEP(a.cab_alt, a.cab_rate, a.diff, cab_baro, press_init, to_on, was_air, to_alt, to_t, ldg_t);
  if (k.gnd) KEEP(GAIR.conn, GAIR.supply, GAIR.flow);
}
// ---- end of state slots

}  // namespace dh8d

DH8D_SYSTEM(air, ::dh8d::O_AIR, ::dh8d::init, ::dh8d::update)
