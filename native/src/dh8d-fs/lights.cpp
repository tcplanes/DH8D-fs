#include "sys.h"
#include "keep.h"
#include "cb.h"
#include "fx.h"
#include <cstdio>

namespace dh8d {

struct LtOut { const char *ev; double last = -1; };
static LtOut L_LDG{"LANDING_LIGHTS_SET"}, L_TAXI{"TAXI_LIGHTS_SET"}, L_WING{"WING_LIGHTS_SET"}, L_LOGO{"LOGO_LIGHTS_SET"},
             L_NAV{"NAV_LIGHTS_SET"}, L_BCN{"BEACON_LIGHTS_SET"}, L_STROBE{"STROBES_SET"}, L_CABIN{"CABIN_LIGHTS_SET"},
             L_GLARE{"GLARESHIELD_LIGHTS_SET"}, L_PANEL{"PANEL_LIGHTS_SET"};
static int lv_panel = -1, lv_flood = -1, lv_dome = -1, lv_storm = -1, lv_belts = -1, lv_nosmoke = -1, lv_land_l = -1, lv_land_r = -1;
static int lv_taxi = -1, lv_to = -1, lv_emer = -1, lv_chime = -1;
static int lv_card = -1, lv_engpnl = -1, lv_ped = -1, lv_side[2] = {-1, -1}, lv_map[2] = {-1, -1}, lv_cb[2] = {-1, -1}, lv_iceinsp = -1;
double sun_sin();   // air.cpp
static const int kPotN = 16;
static double k_pot[kPotN] = {-1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1};
static const int kXp0 = 50, kXpN = 13;
static double k_xp[kXpN] = {-1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1};
// 17 / 18 pilots' utility lights, 19 observer's utility light, 44 secondary position lights in the wing tips and the tail
static const int kXtN = 4, kXtPot[kXtN] = {17, 18, 19, 44};
static double k_xt[kXtN] = {-1, -1, -1, -1};
static int lv_util[3] = {-1, -1, -1};
static bool emer_armed_ok = false;
static double epsu = 1.0;                                // charge of the emergency light packs (0..1), read by cabin.cpp
double emer_batt() { return epsu; }
static int n_pot_w = 0;   // potentiometer writes since the last 10 s lights log line
static AV a_glever{"GEAR HANDLE POSITION", "bool", 0};
// Anti-collision flash, 0 red, 1 white: the lamp's potentiometer goes on and off here. The lamp body in the model is shown with the same potentiometer and the light
// effect itself is steady, so both flash together (an effect that flashes by itself leaves the body lit all the time). Every flash lasts one frame at least.
static bool flash(int i, bool on) {
  static const double kT[2] = {1.11, 1.32}, kOn[2] = {0.15, 0.10};   // period and flash, s (own estimate)
  static double t[2] = {-1, -1};
  if (!on) { t[i] = -1; return false; }
  bool first = t[i] < 0;
  t[i] = first ? 0 : t[i] + dt();
  if (t[i] >= kT[i]) { t[i] = std::fmod(t[i], kT[i]); first = true; }
  return first || t[i] < kOn[i];
}
static void lt(LtOut &o, bool v) { kev_once(o.ev, v ? 1 : 0, o.last); }
struct Rb { AV av; const char *what; int grp; bool agreed = false; int tries = 0, undo = 0, seen = 0; double undo_t = 0, off_t = 0, wait_t = 0; };
enum { X_LDG, X_TAXI, X_WING, X_LOGO, X_NAV, X_BCN, X_STROBE, X_N };
static Rb RB[X_N] = {{{"LIGHT LANDING", "bool", 1}, "landing", 0},
                     {{"LIGHT TAXI", "bool", 1}, "taxi", 1}, {{"LIGHT WING", "bool", 0}, "wing", 2}, {{"LIGHT LOGO", "bool", 0}, "logo", 3},
                     {{"LIGHT NAV", "bool", 0}, "nav", 4}, {{"LIGHT BEACON", "bool", 0}, "beacon", 5}, {{"LIGHT STROBE", "bool", 0}, "strobe", 5}};
static double *const RB_LAST[X_N] = {&L_LDG.last, &L_TAXI.last, &L_WING.last, &L_LOGO.last, &L_NAV.last, &L_BCN.last, &L_STROBE.last};
static int n_rb_log = 0;
static double rb_seen[X_N] = {-1, -1, -1, -1, -1, -1, -1}, rb_quiet = 0, rb_diff = 0, rb_boot = 0;
static int rb_took[X_N] = {-1, -1, -1, -1, -1, -1, -1};
static void rb_send(int i) {
  const double s = *RB_LAST[i];
  static const LtOut *const O[X_N] = {&L_LDG, &L_TAXI, &L_WING, &L_LOGO, &L_NAV, &L_BCN, &L_STROBE};
  kev(O[i]->ev, s);
}
static void rb_switch(int i, bool s) {
  switch (i) {
    case X_LDG: ctl_set(LT_LDG_APPR, s); ctl_set(LT_LDG_FLARE, s); break;   // one MSFS state for both switches
    case X_TAXI: ctl_set(LT_TAXI, s); break;
    case X_WING: ctl_set(LT_WING, s); break;
    case X_LOGO: ctl_set(LT_LOGO, s); break;
    case X_NAV: ctl_set(LT_NAV, s); break;
    case X_BCN: if (ctl(LT_ACOL) < 1.5) ctl_set(LT_ACOL, s ? 1 : 0); break;
    case X_STROBE: if (s) ctl_set(LT_ACOL, 2); else if (ctl(LT_ACOL) > 1.5) ctl_set(LT_ACOL, 1); break;
  }
}
// before the lamps are computed: takes outside inputs over into the switches
static void outside() {
  const double t = dt();
  static int ls = -1; static bool pdc = false;
  if (ls != state_load_seq()) { ls = state_load_seq(); rb_boot = 0; }
  rb_boot += t; rb_quiet += t;
  bool own = false;                                       // our own events of the last frame, or our DC power changed
  for (int i = 0; i < X_N; i++) if (*RB_LAST[i] != rb_seen[i]) { rb_seen[i] = *RB_LAST[i]; RB[i].tries = 0; own = true; }
  const bool dc = S.el.dc_any(); if (dc != pdc) { pdc = dc; own = true; }
  if (own) { rb_quiet = 0; rb_diff = 0; for (Rb &r : RB) r.agreed = false; }
  if (rb_quiet < 1.0) return;
  bool st[X_N], any = false; int grps = 0;
  for (int i = 0; i < X_N; i++) {
    Rb &r = RB[i];
    st[i] = r.av.get() > 0.5;
    r.off_t = std::fmax(0, r.off_t - t); r.undo_t += t; r.wait_t += t;
    if (r.undo_t > 10) r.undo = 0;
    if ((*RB_LAST[i] > 0.5) == st[i]) { r.agreed = true; r.tries = 0; r.seen |= st[i] ? 2 : 1; } else if (r.agreed && r.off_t <= 0) { any = true; grps |= 1 << r.grp; }
  }
  rb_diff = any ? rb_diff + t : 0;
  if (rb_diff >= 0.2) {
    rb_diff = 0;
    int ng = 0; for (int g = grps; g; g >>= 1) ng += g & 1;
    const bool take = ng < 3 && rb_boot > 10;
    for (int i = 0; i < X_N; i++) {
      Rb &r = RB[i];
      if (!r.agreed || r.off_t > 0 || (*RB_LAST[i] > 0.5) == st[i]) continue;
      if (n_rb_log < 40) { n_rb_log++; dh8::log("dh8d: lights: MSFS %s light switched %s from outside - %s", r.what, st[i] ? "ON" : "OFF", take ? "cockpit switch follows" : "not a single input, put back"); }
      if (!take) { r.agreed = false; rb_quiet = 2.0; continue; }
      rb_switch(i, st[i]); rb_took[i] = st[i];
      *RB_LAST[i] = rb_seen[i] = st[i] ? 1 : 0;           // the MSFS state as it is: update() sends only if the lamp differs
    }
  }
  if (rb_quiet >= 2.0) {
    bool sent = false;
    for (int i = 0; i < X_N; i++) {
      Rb &r = RB[i];
      if (r.agreed || r.off_t > 0 || (r.tries >= 3 && (r.wait_t < 30 || r.seen != 3)) || *RB_LAST[i] < 0 || (*RB_LAST[i] > 0.5) == st[i]) continue;
      r.tries++; r.wait_t = 0; sent = true; rb_send(i);
      if (n_rb_log < 40) { n_rb_log++; dh8::log("dh8d: lights: MSFS %s light %s, ours %s - re-sent", r.what, st[i] ? "ON" : "OFF", st[i] ? "OFF" : "ON"); }
    }
    if (sent) { rb_quiet = 0; for (Rb &r : RB) r.agreed = false; }
  }
}
// after the lamps: an outside change that had to be undone counts towards the 30 s pause
static void outside_undo() {
  for (int i = 0; i < X_N; i++) {
    if (rb_took[i] < 0) continue;
    Rb &r = RB[i];
    if ((*RB_LAST[i] > 0.5) != (rb_took[i] == 1)) {
      if (!r.undo) r.undo_t = 0;
      if (++r.undo > 3) { r.undo = 0; r.off_t = 30; if (n_rb_log < 40) { n_rb_log++; dh8::log("dh8d: lights: MSFS %s light keeps being switched from outside without power - left alone for 30 s", r.what); } }
    }
    rb_took[i] = -1;
  }
}
static int lv_side_lt[8] = {-1, -1, -1, -1, -1, -1, -1, -1};   // appr L / R, flare L / R, wing L / R, logo L / R

static void init() {
  lv_panel = lv("DH8D_PANEL_LT"); lv_flood = lv("DH8D_FLOOD_LT"); lv_dome = lv("DH8D_DOME_LT"); lv_storm = lv("DH8D_STORM_LT");
  lv_belts = lv("DH8D_SIGN_BELTS_ON"); lv_nosmoke = lv("DH8D_SIGN_NOSMOKE_ON"); lv_land_l = lv("DH8D_LDG_LT_L"); lv_land_r = lv("DH8D_LDG_LT_R");
  lv_taxi = lv("DH8D_TAXI_LT"); lv_to = lv("DH8D_TO_LT"); lv_emer = lv("DH8D_EMER_LT"); lv_chime = lv("DH8D_SND_PAX_CHIME");
  lv_engpnl = lv("DH8D_ENGPNL_LT"); lv_card = lv("DH8D_OPT_SPDCARD"); lv_ped = lv("DH8D_PED_LT"); lv_side[0] = lv("DH8D_SIDE_LT1"); lv_side[1] = lv("DH8D_SIDE_LT2");
  lv_util[0] = lv("DH8D_UTIL_LT1"); lv_util[1] = lv("DH8D_UTIL_LT2"); lv_util[2] = lv("DH8D_UTIL_LT3");
  lv_map[0] = lv("DH8D_MAP_LT1"); lv_map[1] = lv("DH8D_MAP_LT2"); lv_cb[0] = lv("DH8D_CB_LT1"); lv_cb[1] = lv("DH8D_CB_LT2");
  lv_iceinsp = lv("DH8D_ICE_INSP_LT");
  static const char *const kSide[8] = {"DH8D_LDG_APPR_L", "DH8D_LDG_APPR_R", "DH8D_LDG_FLARE_L", "DH8D_LDG_FLARE_R", "DH8D_WING_LT_L", "DH8D_WING_LT_R",
                                       "DH8D_LOGO_LT_L", "DH8D_LOGO_LT_R"};
  for (int i = 0; i < 8; i++) lv_side_lt[i] = lv(kSide[i]);
}

static void update() {
  const Elec &e = S.el;
  const bool ess = e.v_l_ess > 18 || e.v_r_ess > 18;
  const bool lmain = e.v_l_main > 18, rmain = e.v_r_main > 18, mainp = lmain || rmain;
  const bool nose_dn = S.hy.gear_locked[0];
  outside();
  const bool lc1 = !cb_off(CB_LDG_CONT1), lc2 = !cb_off(CB_LDG_CONT2), tc = !cb_off(CB_TAXI_CONT);   // control breakers (left / right pair)
  // each lamp on its own bus (cb.cpp); one MSFS state per light type = on while any lamp of it is lit
  const bool lamp[8] = {on(LT_LDG_APPR) && eqp(EQ_LDG_APPR) && lc1, on(LT_LDG_APPR) && eqp(EQ_LDG_APPR_R) && lc2,
                        on(LT_LDG_FLARE) && eqp(EQ_LDG_FLARE) && lc1, on(LT_LDG_FLARE) && eqp(EQ_LDG_FLARE_R) && lc2,
                        on(LT_WING) && eqp(EQ_WING_LTS), on(LT_WING) && eqp(EQ_WING_LTS_R),
                        on(LT_LOGO) && eqp(EQ_LOGO_LTS), on(LT_LOGO) && eqp(EQ_LOGO_LTS_R)};
  const bool appr = lamp[0] || lamp[1], flare = lamp[2] || lamp[3];
  const bool taxi = on(LT_TAXI) && eqp(EQ_TAXI_LTS) && tc && nose_dn;
  lt(L_LDG, appr || flare || hal_hot(0));
  lt(L_TAXI, taxi || hal_hot(1));
  lt(L_WING, lamp[4] || lamp[5]);
  lt(L_LOGO, lamp[6] || lamp[7]);
  const bool nav = on(LT_NAV) && eqp(EQ_POS_LTS);
  lt(L_NAV, nav);
  const int acol = (int)std::lround(ctl(LT_ACOL));
  const bool bcn = acol == 1 && eqp(EQ_ACOL_LTS), stb = acol == 2 && eqp(EQ_ACOL_LTS);
  lt(L_BCN, bcn);
  lt(L_STROBE, stb);
  outside_undo();
  // everything below is sent again every 5 s
  static double t_again = 0; static int again_seq = -1;
  bool again = (t_again += dt()) >= 5;
  if (again_seq != state_load_seq()) { again_seq = state_load_seq(); again = true; }
  if (again) t_again = 0;
  // position lights: both lamps of a pair come on, after about 1 s only the selected one stays (L:DH8D_OPT_POS_SEC: 0 primary, 1 secondary)
  static double t_nav = 0; t_nav = nav ? t_nav + dt() : 0;
  static int lv_pos2 = -1; if (lv_pos2 < 0) lv_pos2 = lv("DH8D_OPT_POS_SEC");
  const bool pos2 = lvg(lv_pos2) > 0.5, nav1 = nav && (!pos2 || t_nav < 1.0), nav2 = nav && (pos2 || t_nav < 1.0);
  {
    const bool xp[kXpN] = {bcn, stb, nav1, lamp[0], lamp[1], lamp[2], lamp[3], taxi, lamp[4], lamp[5], lamp[6], lamp[7], false};
    int mask = 0; static int mask0 = 0;
    for (int i = 0; i < kXpN; i++) {
      const double v = i < 2 ? (flash(i, xp[i]) ? 100 : 0) : !hal_lamp(i - 3, xp[i]) && xp[i] ? 100 : 0;   // landing / taxi lamp with a halogen bulb: lampfx.cpp
      mask |= ((i == 2 ? nav : xp[i]) ? 1 : 0) << i;
      static AV a_fl[2] = {{"LIGHT POTENTIOMETER", "percent", 50}, {"LIGHT POTENTIOMETER", "percent", 51}};
      const bool kept = i < 2 && std::fabs(a_fl[i].get() - v) < 1;   // the flashing lamps are sent with every flash anyway
      if (v != k_xp[i] || (again && !kept)) { kev2("LIGHT_POTENTIOMETER_SET", v, kXp0 + i); k_xp[i] = v; }
    }
    static int n_x = 0; const bool chg = mask != mask0; mask0 = mask;
    if (chg && n_x < 60) { n_x++; dh8::log("dh8d: lights: outside lamps now%s%s%s%s%s%s%s%s", mask & 1 ? " BEACON" : "", mask & 2 ? " STROBE" : "", mask & 4 ? " NAV" : "", mask & 0x18 ? " APPR" : "", mask & 0x60 ? " FLARE" : "", mask & 0x80 ? " TAXI" : "", mask & 0x300 ? " WING" : "", mask & 0xC00 ? " LOGO" : ""); }
  }
  lvs(lv_land_l, appr ? 1 : 0); lvs(lv_land_r, flare ? 1 : 0); lvs(lv_taxi, taxi ? 1 : 0); lvs(lv_to, 0);
  for (int i = 0; i < 8; i++) lvs(lv_side_lt[i], lamp[i] ? 1 : 0);

  // flight deck
  const bool hot = e.v_hot_main > 18 || e.v_hot_aux > 18;     // MSFS cabin / panel light states: with any battery fitted
  // integral lighting: non-essential (MAIN buses); the load-shed relays leave it alone (flight compartment service)
  // brightness factor from the feeding bus voltage
  auto vf = [](double v) { return v >= 23 ? 1.0 : v <= 18 ? 0.0 : 0.3 + 0.7 * (v - 18) / 5; };
  const double km = vf(std::fmax(e.v_l_main, e.v_r_main)), kl = vf(e.v_l_main), kr = vf(e.v_r_main);
  // each group on its breaker (dark when it is out)
  // lettering dimmers in even steps for the eye (0 = off, then 4 % .. 100 % light)
  auto leg = [](Ctl c) { const double n = ctl(c); return n < 0.5 ? 0.0 : std::pow(0.04, (BRT_N - clamp(n, 1, BRT_N)) / (BRT_N - 1)); };
  const double pnl = mainp && !cb_off(CB_OVHD_PNL_LTS) ? leg(LT_PANEL) * km : 0, flood = mainp && !cb_off(CB_GLRSHLD_LTS) ? leg(LT_FLOOD) * km : 0;
  const double engpnl = mainp && !cb_off(CB_ENGINST_LTS) ? leg(LT_ENGPNL) * km : 0, ped = mainp && !cb_off(CB_PED_PNL_LTS) ? leg(LT_PED) * km : 0;
  const double side[2] = {lmain && !cb_off(CB_PLT_PNL_LTS) ? leg(LT_SIDE1) * kl : 0, rmain && !cb_off(CB_COPLT_PNL_LTS) ? leg(LT_SIDE2) * kr : 0};
  const double map[2] = {lmain && !cb_off(CB_MAP_LTS_L) ? ctl(LT_MAP1) / BRT_N * kl : 0, rmain && !cb_off(CB_MAP_LTS_R) ? ctl(LT_MAP2) / BRT_N * kr : 0};
  // utility lights in the ceiling, a knob beside each: the pilots' on the breakers of their map lights, the observer's with the left one
  const bool ul = lmain && !cb_off(CB_MAP_LTS_L), ur = rmain && !cb_off(CB_MAP_LTS_R);
  const double util[3] = {ul ? ctl(LT_UTIL1) / BRT_N * kl : 0, ur ? ctl(LT_UTIL2) / BRT_N * kr : 0, ul ? ctl(LT_OBS) / BRT_N * kl : 0};
  const double xt[kXtN] = {util[0], util[1], util[2], nav2 ? 1.0 : 0.0};
  for (int i = 0; i < kXtN; i++)
    if (again || std::fabs(xt[i] - k_xt[i]) > 0.01 || (xt[i] <= 0 && k_xt[i] > 0)) { kev2("LIGHT_POTENTIOMETER_SET", xt[i] * 100, kXtPot[i]); k_xt[i] = xt[i]; n_pot_w++; }
  for (int i = 0; i < 3; i++) lvs(lv_util[i], util[i]);
  const double kcb = vf(bus_v(CBD[CB_CB_LTS].bus)), kst = vf(bus_v(CBD[CB_STORM_LTS].bus));   // copilot's / pilot's (+ storm)
  // dome lamps: DOME switch from the battery bus, STORM / DOME switch from the left secondary bus
  const bool dome_b = on(LT_DOME) && cbp(CB_DOME_LTS), dome_s = ctl(LT_STORM) > 1.5 && cbp(CB_DOME_LTS_L), dome = dome_b || dome_s;
  const double kdome = std::fmax(dome_b ? vf(bus_v(CBD[CB_DOME_LTS].bus)) : 0, dome_s ? vf(bus_v(CBD[CB_DOME_LTS_L].bus)) : 0);
  const double cb[2] = {on(LT_CB1) && eqp(EQ_STORM_LTS) ? kst : 0.0, on(LT_CB2) && eqp(EQ_CB_LTS) ? kcb : 0.0};
  const double iceinsp = on(ICE_INSP_LT1) && mainp ? km : 0.0;       // momentary: lit while the button is held
  const bool storm = on(LT_STORM) && eqp(EQ_STORM_LTS);
  lvs(lv_panel, pnl); lvs(lv_flood, flood); lvs(lv_dome, dome ? kdome : 0); lvs(lv_storm, storm ? kst : 0);
  lvs(lv_engpnl, engpnl); lvs(lv_ped, ped); lvs(lv_iceinsp, iceinsp);
  for (int i = 0; i < 2; i++) { lvs(lv_side[i], side[i]); lvs(lv_map[i], map[i]); lvs(lv_cb[i], cb[i]); }
  // cabin light circuits; L:DH8D_CABIN_LT = share of the lights that burn (0..1): ceiling 0.5, side walls 0.3, reading 0.1, boarding (battery bus) and lavatory 0.1
  const double cab = 0.05 * cbp(CB_BOARD_LTS) + (e.shed_dc ? 0 : (cbp(CB_CABIN_LTS_SW) ? 0.25 * cbp(CB_CABIN_CEIL1) + 0.25 * cbp(CB_CABIN_CEIL2) : 0) + (cbp(CB_SIDEWALL_CONT) ? 0.15 * cbp(CB_SIDEWALL1) + 0.15 * cbp(CB_SIDEWALL2) : 0) +
                     0.05 * cbp(CB_READ_LTS_L) + 0.05 * cbp(CB_READ_LTS_R) + 0.05 * cbp(CB_LAVATORY));
  static int lv_cabl = -2; if (lv_cabl == -2) lv_cabl = lv("DH8D_CABIN_LT");
  lvs(lv_cabl, cab);
  lt(L_CABIN, dome || storm || cb[0] > 0 || cb[1] > 0 || cab > 0.11);       // passenger cabin lights are shed
  // the type-4 (glareshield) spill lightdefs (flood / side / pedestal / map / display glow / CB / ice inspection)
  // also need MSFS's GLARESHIELD light state. On with DC power, so their level
  // comes from the potentiometers alone (0 = dark).
  lt(L_GLARE, ess || mainp || hot);
  lt(L_PANEL, ess || mainp || hot);                       // the cockpit lamps are type 4 = MSFS's PANEL state
  if (again) { kev(L_CABIN.ev, L_CABIN.last); kev(L_GLARE.ev, L_GLARE.last); kev(L_PANEL.ev, L_PANEL.last); }
  // pot 2 = the six lamps under the lip, on with STORM (the
  // FLOOD control is the glareshield legend dimmer and lights no lamp); pot 4 = their faint light in the room; pot 14 = speed card lamp.
  // MSFS light potentiometers (systems.cfg): 1 panel, 2 flood, 3 dome, 4 storm, 5 / 6 map, 7 centre console, 8 / 9 side
  // panels, 11 / 12 CB panel lights, 13 wiper ice detection lights (10 = display glow, model behaviours). "value index (>K:2:...)"
  // pot 10 (display glow) is driven here from our own last value only (a comparison with the read-back would rewrite it every update); the glow
  // of the displays in the cockpit follows the light they give
  auto gl = [](Ctl c) { return ctl(c) < 0.3 ? 0.0 : std::pow(du_dim(ctl(c)), 2.2); };
  const double glow = ess ? 0.5 * (gl(EFIS_BRT1) + gl(EFIS_BRT2)) : 0.0;
  // in a view from outside the simulator lets hardly any daylight into the
  // cockpit (pale seats 1/30 of the white nose). Pot 15 = two soft lamps at the pilots' heads that stand for the light through the six windows: interior
  // model only, outside views only, with the height of the sun; 0 in the cockpit camera and at night
  static AV a_cam{"CAMERA STATE", "number", 0};
  const double cam = a_cam.get(), sun = clamp(sun_sin(), -1, 1), sx = clamp((sun + 0.03) / 0.10, 0, 1);
  const double fill = cam > 2.5 && cam < 10.5 ? sx * sx * (3 - 2 * sx) * (0.25 + 0.75 * std::fmax(0, sun)) : 0.0;
  const double pots[kPotN] = {pnl, storm ? kst : 0.0, dome ? kdome : 0.0, storm ? kst : 0.0, map[0], map[1], ped, side[0], side[1], std::fmin(1.0, glow), cb[0], cb[1], iceinsp, lvg(lv_card) > 0 ? engpnl : 0.0, fill,
                              on(ICE_INSP_LT2) && mainp ? km : 0.0};   // the card lamp goes with its holder (tablet > speed card)
  for (int i = 0; i < kPotN; i++)
    if (pots[i] >= 0 && (again || std::fabs(pots[i] - k_pot[i]) > 0.01)) { kev2("LIGHT_POTENTIOMETER_SET", pots[i] * 100, i + 1); k_pot[i] = pots[i]; n_pot_w++; }

  // tuning in the simulator (tools/simtest/storm.js): L:DH8D_DBG_POT = 1000 * potentiometer + percent, 0 = off
  { static int lv_dbg = -1; static double last = 0; if (lv_dbg < 0) lv_dbg = lv("DH8D_DBG_POT");
    const double d = lvg(lv_dbg); if (d != last) { last = d; if (d >= 1000) kev2("LIGHT_POTENTIOMETER_SET", std::fmod(d, 1000.0), std::floor(d / 1000)); } }
  // the cockpit spill lightdefs (flood / side / pedestal /
  // display glow / CB, systems.cfg types 4 / 10) hang on MSFS's own circuits Lt_Glare (circuit.23) and Lt_Cabin (circuit.24),
  // i.e. on MSFS's battery model, not on ours. Evidence: how
  // often those circuits drop, the lowest MSFS ESS bus voltage and the potentiometers MSFS holds, logged every 10 s
  // (first 20 min) and on every circuit change while a panel light is on.
  {
    static AV c_glare{"CIRCUIT ON", "bool", 23}, c_cabin{"CIRCUIT ON", "bool", 24}, l_panel{"LIGHT PANEL", "bool", 0}, p_storm{"LIGHT POTENTIOMETER", "percent", 4}, p_nav{"LIGHT POTENTIOMETER", "percent", 52},
        p_glow{"LIGHT POTENTIOMETER", "percent", 10}, l_glare{"LIGHT GLARESHIELD", "bool", 0}, l_cabin{"LIGHT CABIN", "bool", 0},
        p_pnl{"LIGHT POTENTIOMETER", "percent", 1}, p_flood{"LIGHT POTENTIOMETER", "percent", 2};
    static int last_g = -1, last_c = -1, last_p = -1, tog_g = 0, tog_c = 0, tog_p = 0, n_logged = 0; static double t_log = 0;
    const bool any = pnl > 0 || flood > 0 || ped > 0 || side[0] > 0 || side[1] > 0;
    const int g = c_glare.get() > 0.5 ? 1 : 0, c = c_cabin.get() > 0.5 ? 1 : 0, p = l_panel.get() > 0.5 ? 1 : 0;
    if (last_g >= 0 && g != last_g) tog_g++;
    if (last_c >= 0 && c != last_c) tog_c++;
    if (last_p >= 0 && p != last_p) tog_p++;
    if (any && (g != last_g || c != last_c || p != last_p) && last_g >= 0 && n_logged < 40) {
      n_logged++; dh8::log("dh8d: lights MSFS circuit change glare %d cabin %d panel %d (panel pot %.0f %% flood %.0f %%)", g, c, p, p_pnl.get(), p_flood.get());
    }
    last_g = g; last_c = c; last_p = p;
    const double t = now();
    if (t - t_log >= 10 && t < 1200) {
      t_log = t;
      dh8::log("dh8d: lights panel %.2f flood %.2f ped %.2f side %.2f/%.2f | MSFS glare %d cabin %d panel %d toggles %d/%d/%d storm %.0f %% position %.0f %% pots %.0f/%.0f %% glow %.0f %% (MSFS %.0f) light glare/cabin %.0f/%.0f pot writes %d",
                pnl, flood, ped, side[0], side[1], g, c, p, tog_g, tog_c, tog_p, p_storm.get(), p_nav.get(), p_pnl.get(), p_flood.get(),
                k_pot[9] * 100, p_glow.get(), l_glare.get(), l_cabin.get(), n_pot_w);
      n_pot_w = 0;
    }
  }

  // signs + passenger chime
  const bool signs = eqp(EQ_SIGNS);
  const bool nosmoke_dem = on(SIGN_NOSMOKE) || a_glever.get() > 0.5;      // also with the landing gear lever DN
  const bool belts = on(SIGN_BELTS) && signs, nosmoke = nosmoke_dem && signs;
  {   // low chime when a switch (or the gear lever) puts a sign on or off, not when power comes back or a state is loaded
    static bool pb = false, pn = false; static int seq = -1;
    const bool db = on(SIGN_BELTS), dn = nosmoke_dem;
    if (seq != state_load_seq()) seq = state_load_seq();
    else if ((db != pb || dn != pn) && signs && pa_amp()) lvs(lv_chime, lvg(lv_chime) + 1);
    pb = db; pn = dn;
  }
  lvs(lv_belts, belts ? 1 : 0); lvs(lv_nosmoke, nosmoke ? 1 : 0);

  // emergency lights
  const int em = (int)std::lround(ctl(LT_EMER));                // OFF / ARM / ON
  // ARM is effective once the L MAIN bus has been live or the crew has moved the switch to ARM; an aircraft loaded dark stays dark
  const bool rly = cbp(CB_EMER_LTS_RLY);                        // relay held by the L MAIN bus
  static int em_p = -1;
  if (rly || (em == 1 && em_p >= 0 && em_p != 1 && rb_boot > 10)) emer_armed_ok = true; else if (em != 1 || rb_boot < 10) emer_armed_ok = false;
  em_p = em;
  // the attendant switch at ON overrides the flight deck switch; the packs feed the lights, the L ESS bus only charges them (~1 h) while they are out
  const bool want = em == 2 || on(CAB_EMER) || (em == 1 && emer_armed_ok && !rly);
  if (want) epsu = std::fmax(0, epsu - dt() / 600); else if (cbp(CB_EMER_LTS)) epsu = std::fmin(1, epsu + dt() / 3600);
  S.wa.emer_lt = want && epsu > 0;
  SX.emer_lts_disarmed = ess && em == 0;
  lvs(lv_emer, S.wa.emer_lt ? 1 : 0);
}

// ---- state slots (keep.h)
DH8D_KEEP(lights) { KEEP(emer_armed_ok, epsu); }
// ---- end of state slots

}  // namespace dh8d

DH8D_SYSTEM(lights, ::dh8d::O_LIGHTS, ::dh8d::init, ::dh8d::update)
