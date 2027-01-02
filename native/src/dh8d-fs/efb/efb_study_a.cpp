// dh8d-fs EFB Systems study: ELECTRICAL, FUEL, HYDRAULIC pages (live from S.el / S.fu / S.hy + SysFlags SX).
#include <cstdio>
#include <cstring>
#include "efb_study.h"
#include <cmath>
#include "../sys.h"
#include "../pwr.h"

namespace dh8d {
namespace efb {
namespace st {
static double step10(double v) { return std::round(v / 10) * 10; }

static int fl(bool src_on, double amps = 1) { return src_on ? (std::fabs(amps) > 2 ? F_FLOW : F_PRESS) : F_DEAD; }

// ===================================================================================================== ELECTRICAL
void page_elec() {
  const Elec &e = S.el;
  box(X0, Y0, X1 - X0, Y1 - Y0, "ELECTRICAL  -  AC VARIABLE FREQUENCY, DC, BATTERIES", K.dc,
      fm("load AC %.0f / %.0f %%", e.load_ac1 * 100, e.load_ac2 * 100));
  const bool acL = e.v_ac_l > 90, acR = e.v_ac_r > 90;
  const bool dcLM = e.v_l_main > 18, dcRM = e.v_r_main > 18, dcLE = e.v_l_ess > 18, dcRE = e.v_r_ess > 18;
  const bool dcLS = e.v_l_sec > 18, dcRS = e.v_r_sec > 18;
  // ---- AC generators / external
  for (int i = 0; i < 2; i++) {
    const float x = i ? 936.f : 130.f;
    const bool run = S.en.np[i] > 600;
    const int st = SX.ac_gen_hot[i] ? 3 : e.ac_gen_on[i] ? 1 : run && SX.ac_gen_caut[i] ? 2 : 0;
    pump(x, 210, 30, st, nullptr, K.ac);
    T(x + (i ? -40.f : 40.f), 204, i ? "AC GEN 2" : "AC GEN 1", 15, e.ac_gen_on[i] ? K.txt : K.dim, i ? ui::R : ui::L, true);
    T(x + (i ? -40.f : 40.f), 223, e.ac_gen_on[i] ? fm("%.0f V %.0f Hz", i ? e.v_ac_r : e.v_ac_l, i ? e.f_ac_r : e.f_ac_l) : run ? "off line" : "prop stopped",
      14, st == 1 ? K.ac : st ? K.amber : K.dim, i ? ui::R : ui::L);
    seg(x, 240, x, 278, fl(e.ac_gen_on[i], (i ? e.load_ac2 : e.load_ac1) * 100), K.ac);
  }
  unit(478, 176, 110, 52, "AC EXT", e.ac_ext ? "on line" : SX.ext_ac_rej ? "REJECTED" : SX.gpu[1] ? "avail" : "off", SX.ext_ac_rej ? 3 : e.ac_ext ? 1 : 0, K.ac);
  seg(533, 228, 533, 268, fl(e.ac_ext, 10), K.ac);
  bus(40, 498, 285, acL, K.ac, "L AC VAR", fm("%.0f V", e.v_ac_l));
  bus(568, 1026, 285, acR, K.ac, "R AC VAR", fm("%.0f V", e.v_ac_r));
  valve(533, 285, 18, e.ac_tied, true, K.ac, nullptr);
  T(533, 320, e.ac_tied ? "AC TIE closed" : "AC TIE open", 14, e.ac_tied ? K.ac : K.dim, ui::C);
  // ---- TRUs -> SEC buses
  for (int i = 0; i < 2; i++) {
    const float x = i ? 826.f : 180.f;
    seg(x + 60, 292, x + 60, 330, fl(i ? acR : acL, 5), K.ac, 4);
    unit(x, 330, 120, 50, i ? "R TRU" : "L TRU", fm("%.0f A", e.a_tru[i]), SX.tru_hot[i] ? 3 : e.tru_on[i] ? 1 : SX.tru_caut[i] ? 2 : 0, K.dc);
    seg(x + 60, 380, x + 60, 413, fl(e.tru_on[i], e.a_tru[i]), K.dc);
  }
  bus(40, 498, 420, dcLS, K.dc, "L SEC DC", fm("%.1f V", e.v_l_sec));
  bus(568, 1026, 420, dcRS, K.dc, "R SEC DC", fm("%.1f V", e.v_r_sec));
  // MAIN -> SEC backing (no TRU)
  seg(58, 603, 58, 427, (!e.tru_on[0] && dcLS && dcLM) ? F_FLOW : F_DEAD, K.dc, 3);
  seg(1008, 603, 1008, 427, (!e.tru_on[1] && dcRS && dcRM) ? F_FLOW : F_DEAD, K.dc, 3);
  for (int i = 0; i < 2; i++) {
    const float x = i ? 956.f : 110.f;
    const bool run = S.en.nh[i] > 50;
    const int st = SX.dc_gen_hot[i] ? 3 : e.dc_gen_on[i] ? 1 : run && SX.dc_gen_caut[i] ? 2 : 0;
    pump(x, 500, 30, st, nullptr, K.dc);
    T(x + (i ? -40.f : 40.f), 492, i ? "DC GEN 2" : "DC GEN 1", 15, e.dc_gen_on[i] ? K.txt : K.dim, i ? ui::R : ui::L, true);
    T(x + (i ? -40.f : 40.f), 511, e.dc_gen_on[i] ? fm("%.0f A", i ? e.a_gen2 : e.a_gen1) : run ? "off line" : "engine off", 14, st == 1 ? K.dc : st ? K.amber : K.dim, i ? ui::R : ui::L);
    seg(x, 530, x, 603, fl(e.dc_gen_on[i], i ? e.a_gen2 : e.a_gen1), K.dc);
  }
  unit(330, 472, 110, 52, "APU GEN", e.apu_gen_on ? fm("%.0f A", e.a_apu_gen) : S.en.apu_run ? "avail" : "off", e.apu_gen_on ? 1 : 0, K.dc);
  unit(626, 472, 110, 52, "DC EXT", e.dc_ext ? fm("%.0f A", e.a_ext) : SX.ext_dc_trip ? "TRIPPED" : SX.gpu[0] ? "avail" : "off", SX.ext_dc_trip ? 3 : SX.ext_dc_low ? 2 : e.dc_ext ? 1 : 0, K.dc);
  const bool feed = e.apu_gen_on || e.dc_ext;
  { const float a[6] = {385, 524, 385, 560, 533, 560}; pipe(a, 3, fl(e.apu_gen_on, e.a_apu_gen), K.dc); }
  { const float a[6] = {681, 524, 681, 560, 533, 560}; pipe(a, 3, fl(e.dc_ext, e.a_ext), K.dc); }
  { const float a[8] = {533, 560, 533, 575, 440, 575, 440, 603}; pipe(a, 4, fl(feed, 10), K.dc); }
  { const float a[6] = {533, 575, 680, 575, 680, 603}; pipe(a, 3, fl(feed, 10), K.dc); }
  // ---- MAIN buses + tie
  bus(40, 510, 610, dcLM, K.dc, "L MAIN DC", fm("%.1f V", e.v_l_main), SX.main_bus_fault[0] || SX.main_open[0]);
  bus(556, 1026, 610, dcRM, K.dc, "R MAIN DC", fm("%.1f V", e.v_r_main), SX.main_bus_fault[1] || SX.main_open[1]);
  valve(533, 610, 17, e.tied, true, K.dc);
  T(533, 645, e.tied ? "MAIN BUS TIE" : "tie open", 14, e.tied ? K.dc : K.dim, ui::C);
  // ---- ESS buses + batteries
  bus(40, 380, 720, dcLE, K.dc, "L ESS", fm("%.1f V", e.v_l_ess));
  bus(700, 1026, 720, dcRE, K.dc, "R ESS", fm("%.1f V", e.v_r_ess));
  bus(410, 630, 720, e.v_stby > 18, K.dc, "STBY / BAT BUS", fm("%.1f V", e.v_stby > e.v_bat_bus ? e.v_stby : e.v_bat_bus));
  struct B { const char *n; float x; double soc, a, t, hot_v; int k; } BT[3] = {
    {"STBY BATT", 110, e.soc_stby, e.a_stby, SX.batt_t[2], e.v_hot_stby, 2}, {"AUX BATT", 250, e.soc_aux, e.a_aux, SX.batt_t[1], e.v_hot_aux, 1},
    {"MAIN BATT", 720, e.soc_main, e.a_main, SX.batt_t[0], e.v_hot_main, 0}};
  const bool master = on(BATT_MASTER);
  for (const B &b : BT) {
    const bool sw = on(b.k == 0 ? MAIN_BATT : b.k == 1 ? AUX_BATT : STBY_BATT);
    const int st = SX.batt_hot[b.k] ? 3 : SX.batt_caut[b.k] ? 2 : sw ? 1 : 0;
    ui::rrect(b.x, 780, 110, 74, 8, K.panel2);
    ui::rframe(b.x, 780, 110, 74, 8, st == 3 ? K.red : st == 2 ? K.amber : st ? K.dc : K.edge, 2.5f);
    T(b.x + 55, 800, b.n, 15, K.txt, ui::C, true);
    hbar(b.x + 10, 810, 90, 10, b.soc, b.soc < 0.3 ? K.amber : K.dc, K.off);
    T(b.x + 55, 840, fm("%s %.0f A  %.0f C", b.a > 0.5 ? "dis" : b.a < -0.5 ? "chg" : "", std::fabs(b.a), b.t), 14, b.a > 1 ? K.amber : K.dim, ui::C);
    T(b.x + 55, 872, fm("hot bus %.1f V", b.hot_v), 13, K.faint, ui::C);
    // battery master diode path to the ESS buses
    if (b.k == 0) seg(775, 780, 775, 727, fl(master && b.soc > 0.02, b.a), K.dc, 4);
    else seg(b.x + 55, 780, b.x + 55, 727, fl(master && b.soc > 0.02, b.a), K.dc, 4);
  }
  { const float a[6] = {360, 806, 395, 806, 395, 617}; pipe(a, 3, fl(on(AUX_BATT) || on(STBY_BATT), e.a_aux + e.a_stby), K.dc, 4); }
  { const float a[6] = {720, 806, 650, 806, 650, 617}; pipe(a, 3, fl(on(MAIN_BATT), e.a_main), K.dc, 4); }
  if (e.shed_dc || e.shed_ac) chip(40, 976, e.shed_dc ? "EPCU LOAD SHED (DC)" : "LOAD SHED (AC)", K.amber, true, 15);

  // ---- panel
  key("DC gens", fm("%s / %s", e.dc_gen_on[0] ? "ON" : "off", e.dc_gen_on[1] ? "ON" : "off"), e.dc_gen_on[0] && e.dc_gen_on[1] ? K.green : K.amber);
  key("AC gens", fm("%s / %s", e.ac_gen_on[0] ? "ON" : "off", e.ac_gen_on[1] ? "ON" : "off"), e.ac_gen_on[0] && e.ac_gen_on[1] ? K.green : K.amber);
  key("ESS L / R", fm("%.1f / %.1f V", e.v_l_ess, e.v_r_ess), dcLE && dcRE ? K.green : K.red);
  key("MAIN L / R", fm("%.1f / %.1f V", e.v_l_main, e.v_r_main), dcLM && dcRM ? K.green : K.amber);
  key("Gen load DC", fm("%.0f / %.0f A", e.a_gen1, e.a_gen2), K.txt);
  key("Batt main / aux / stby", fm("%.0f / %.0f / %.0f %%", e.soc_main * 100, e.soc_aux * 100, e.soc_stby * 100), K.txt);
  auto bt = [](int k) { return SX.batt_t[k] != 0 ? fm("%.0f", SX.batt_t[k]) : "--"; };   // 0 = not computed yet
  key("Batt temp", fm("%s / %s / %s C", bt(0), bt(1), bt(2)), SX.batt_hot[0] || SX.batt_hot[1] || SX.batt_hot[2] ? K.red : K.txt);
  if (!e.dc_any()) { say(0, "Aircraft dark: no DC on the essential buses. BATTERY MASTER connects all three batteries to the L and R ESS buses through diodes."); return; }
  int src = e.dc_gen_on[0] + e.dc_gen_on[1] + e.apu_gen_on + e.dc_ext;
  if (!src) {
    const double a = e.a_main + e.a_aux + e.a_stby;
    say(2, "Batteries only: no DC generator, APU generator or ground power on line. The batteries are discharging at %.0f A in total.", a);
    if (a > 5) say(2, "At this load the batteries last roughly %.0f minutes.", (e.soc_main * 40 + e.soc_aux * 40 + e.soc_stby * 17) * BATT_USE / a * 60);
  } else
  {
    const char *nm[4] = {"DC GEN 1", "DC GEN 2", "APU GEN", "DC EXT"};
    const bool onl[4] = {e.dc_gen_on[0], e.dc_gen_on[1], e.apu_gen_on, e.dc_ext};
    char b[96] = ""; int n = 0;
    for (int k = 0; k < 4; k++)
      if (onl[k]) std::snprintf(b + std::strlen(b), sizeof b - std::strlen(b), "%s%s", n++ ? ", " : "", nm[k]);
    say(1, "DC sources on line: %s.", b);
  }
  if (e.dc_ext) say(0, "DC ground power feeds both MAIN feeders; the DC generators and the APU generator stay off line while it is connected.");
  if (e.ac_ext) say(0, "AC ground power feeds both AC buses and, through the TRUs, every DC bus; the AC generators stay off line.");
  if (e.apu_gen_on) say(0, "The APU starter-generator feeds both MAIN DC feeders (%.0f A).", e.a_apu_gen);
  if (e.tied) say(0, "MAIN BUS TIE is closed: the left and right MAIN feeders share their sources.");
  if (e.ac_gen_on[0] || e.ac_gen_on[1])
    say(1, "AC variable-frequency generators are driven by the propeller gearboxes: frequency follows NP (%.0f / %.0f Hz).", e.f_ac_l, e.f_ac_r);
  else if (e.ac_ext) say(0, "AC ground power feeds both AC VAR buses and disconnects the AC generators.");
  else say(0, "No AC variable-frequency power: the TRUs, fuel aux pumps, standby hydraulic pump, pitot 1 / 2 and windshield heat have no supply.");
  if (e.ac_tied) say(2, "Only one AC generator on line: it feeds both AC VAR buses through the AC tie and loads are shed.");
  for (int i = 0; i < 2; i++) {
    if (SX.dc_gen_caut[i] && S.en.running[i]) say(2, "#%d DC GEN is off line with its engine running: cycle the generator switch once, then OFF if it does not reset.", i + 1);
    if (SX.ac_gen_caut[i] && S.en.np[i] > 600) say(2, "#%d AC GEN is off line with the propeller turning.", i + 1);
    if (SX.tru_caut[i]) say(2, "%s TRU has no output; the other TRU backs its SEC bus.", i ? "R" : "L");
    if (SX.main_bus_fault[i]) say(3, "%s MAIN DC bus is faulted and isolated. BUS FAULT RESET only once the fault is cleared.", i ? "R" : "L");
    else if (SX.main_open[i]) say(3, "%s MAIN DC bus has lost its feed without a short: DC GEN %d carries no load. DC GEN %d OFF.", i ? "R" : "L", i + 1, i + 1);
    if (SX.ac_bus_caut[i]) say(2, "%s AC BUS: bus fault, the bus has a source but no voltage.", i ? "R" : "L");
  }
  for (int k = 0; k < 3; k++) if (SX.batt_hot[k]) say(3, "%s battery above 71 C: switch that battery OFF and land at the nearest suitable airport.", k == 0 ? "MAIN" : k == 1 ? "AUX" : "STBY");
  if (SX.ext_dc_low) say(2, "DC ground power below 27.5 V: batteries should be switched off to protect them.");
  if (SX.ext_dc_trip) say(3, "DC ground power above 31.5 V tripped off line.");
  if (e.shed_dc) say(2, "EPCU load shedding: on batteries or a single DC source the SEC buses are shed.");
}

// ===================================================================================================== FUEL
void page_fuel() {
  const Fuel &f = S.fu;
  const double tot = f.tank_kg[0] + f.tank_kg[1];
  box(X0, Y0, X1 - X0, Y1 - Y0, "FUEL  -  WING TANKS, PUMPS, TRANSFER, CROSS-FEED", K.fuel, fm("total %.0f %s   flow %.0f %s/h", wdisp(tot), wunit(), step10(wdisp(f.ff_total)), wunit()));
  const float tx[2] = {60, 676}, tw = 330, ty = 200, th = 190;
  for (int i = 0; i < 2; i++) {
    tank(tx[i], ty, tw, th, f.tank_kg[i] / 2659, K.fuel, i ? "TANK 2 (RIGHT WING)" : "TANK 1 (LEFT WING)", fm("%.0f %s", wdisp(f.tank_kg[i]), wunit()),
         fm("%.1f C  heater out %.0f C", f.temp_c[i], SX.fuel_htr_t[i]), SX.tank_low[i] || SX.imbalance);
  }
  // transfer gallery between the tanks
  const bool xr = f.xfer_run;
  { const float a[4] = {390, 300, 676, 300};
    float b[4] = {a[0], a[1], a[2], a[3]};
    if (xr && f.xfer_dir > 0) { b[0] = 676; b[2] = 390; }   // 2 -> 1 flows right to left
    pipe(b, 2, SX.xfer_fail ? F_FAULT : xr ? F_FLOW : SX.xfer_valve_open ? F_PRESS : F_DEAD, K.fuel, 5); }
  valve(470, 300, 17, SX.xfer_valve_open, true, K.fuel, "XFER VLV", SX.xfer_fail);
  valve(596, 300, 17, SX.xfer_valve_open, true, K.fuel, "XFER VLV", SX.xfer_fail);
  T(533, 340, xr ? (f.xfer_dir < 0 ? "transfer 1 > 2" : "transfer 2 > 1") : f.xfer ? "XFER selected" : "no transfer", 16, xr ? K.fuel : K.dim, ui::C, true);
  // pumps and feed lines
  const float ex[2] = {225, 841};
  for (int i = 0; i < 2; i++) {
    const float x = ex[i];
    const bool feeding = f.ff_total > 1 && S.en.ff[i] > 1;
    const bool main_pump = S.en.nh[i] > 40;
    pump(x - 70, 450, 24, f.aux_pump[i] ? (f.lo_press[i] ? 2 : 1) : (f.lo_press[i] ? 3 : 0), "AUX (AC)", K.fuel, f.aux_pump[i] ? "ON" : nullptr);
    { const float a[6] = {x - 70, 390, x - 70, 426, x - 70, 426}; pipe(a, 2, f.aux_pump[i] ? F_FLOW : F_DEAD, K.fuel, 4); }
    { const float a[6] = {x - 70, 474, x - 70, 520, x, 520}; pipe(a, 3, f.aux_pump[i] ? F_FLOW : F_DEAD, K.fuel, 4); }
    // engine feed
    const bool vlv = !SX.fuel_vlv_closed[i];
    { const float a[4] = {x, 390, x, 640}; pipe(a, 2, f.lo_press[i] ? F_FAULT : feeding ? F_FLOW : f.tank_kg[i] > 5 ? F_PRESS : F_DEAD, K.fuel); }
    valve(x, 600, 17, vlv, false, K.fuel, nullptr, false);
    T(x + 26, 606, vlv ? "SOV open" : "SOV CLOSED", 14, vlv ? K.dim : K.amber);
    pump(x, 690, 28, main_pump ? (f.lo_press[i] ? 3 : 1) : 0, "ENG-DRIVEN PUMP", K.fuel);
    seg(x, 718 + 26, x, 790, feeding ? F_FLOW : F_DEAD, K.fuel);
    lamp(x - 150, 676, 70, 28, "FLTR", SX.fltr_bypass[i], K.amber, 14);
    lamp(x + 80, 676, 70, 28, "LO PR", f.lo_press[i], K.amber, 14);
    unit(x - 75, 790, 150, 64, i ? "ENGINE 2" : "ENGINE 1", fm("%.0f %s/h", step10(wdisp(S.en.ff[i])), wunit()), S.en.running[i] ? 1 : 0, K.fuel);
  }
  // APU feed from the left side
  { const float a[8] = {225, 630, 420, 630, 420, 840, 468, 840}; pipe(a, 4, f.apu_valve && S.en.apu_run ? F_FLOW : f.apu_valve ? F_PRESS : F_DEAD, K.fuel, 4); }
  valve(420, 740, 16, f.apu_valve, false, K.fuel);
  T(444, 746, f.apu_valve ? "APU FUEL VALVE open" : "APU fuel valve closed", 14, f.apu_valve ? K.fuel : K.dim);
  unit(468, 812, 130, 56, "APU", S.en.apu_run ? fm("%.0f %s/h", wdisp(f.apu_kg_h), wunit()) : "off", S.en.apu_run ? 1 : 0, K.fuel);
  // balance bar
  const double d = f.tank_kg[0] - f.tank_kg[1];
  T(60, 975, "Balance  1 - 2", 16, K.dim);
  cbar(200, 965, 260, 14, d / 600, SX.imbalance ? K.amber : K.fuel);
  T(475, 977, fm("%+.0f %s (limit %.0f)", wdisp(d), wunit(), wdisp(272)), 16, SX.imbalance ? K.amber : K.txt);
  T(780, 977, fm("used %.0f %s", wdisp(f.used_kg), wunit()), 16, K.dim);

  key("Total", fm("%.0f %s", wdisp(tot), wunit()), tot < 400 ? K.amber : K.txt);
  key("Tank 1 / 2", fm("%.0f / %.0f %s", wdisp(f.tank_kg[0]), wdisp(f.tank_kg[1]), wunit()), SX.imbalance ? K.amber : K.txt);
  key("Fuel flow", fm("%.0f + %.0f %s/h", step10(wdisp(S.en.ff[0])), step10(wdisp(S.en.ff[1])), wunit()), K.txt);
  if (f.ff_total > 30) { const double h = tot / f.ff_total; key("Endurance", fm("%d h %02d min", (int)h, (int)(std::fmod(h, 1) * 60)), K.txt); }
  key("Fuel temp", fm("%.0f / %.0f C", f.temp_c[0], f.temp_c[1]), SX.fuel_temp_abn[0] || SX.fuel_temp_abn[1] ? K.amber : K.txt);
  key("Used", fm("%.0f %s", wdisp(f.used_kg), wunit()), K.txt);
  say(0, "Each engine normally burns from its own wing tank through its engine-driven pump. The AC aux pumps are for starting, transfer and backup.");
  for (int i = 0; i < 2; i++) {
    if (f.lo_press[i]) say(2, "#%d ENG FUEL PRESS: the engine feed has no pump pressure. Switch the #%d tank aux pump on.", i + 1, i + 1);
    if (SX.tank_low[i]) say(2, "#%d tank below %.0f %s.", i + 1, wdisp(130), wunit());
    if (SX.fltr_bypass[i]) say(2, "#%d fuel filter is bypassing: possible contamination or icing of the filter.", i + 1);
    if (SX.fuel_temp_abn[i]) say(2, "#%d fuel heater outlet temperature is outside 0 to 71 C.", i + 1);
    if (SX.fuel_vlv_closed[i]) say(2, "#%d fuel shut-off valve is closed (fire handle pulled).", i + 1);
  }
  if (xr) say(1, "Fuel transfer running %s at about %.1f %s/s: both transfer valves open and the source tank aux pump runs by itself.", f.xfer_dir < 0 ? "from tank 1 to tank 2" : "from tank 2 to tank 1", wdisp(1.6), wunit());
  else if (f.xfer) say(0, "Transfer is selected but not running (source empty or destination full).");
  if (SX.xfer_fail) say(2, "A transfer valve failed closed: no transfer possible.");
  if (SX.imbalance) say(2, "Imbalance %.0f %s exceeds %.0f %s: balance with TANK XFER, watch it stop.", wdisp(std::fabs(d)), wunit(), wdisp(272), wunit());
  if (f.apu_valve && S.en.apu_run) say(0, "The APU burns about %.0f %s/h from the left feed line.", wdisp(f.apu_kg_h), wunit());
}

// ===================================================================================================== HYDRAULIC
void page_hyd() {
  const Hyd &h = S.hy;
  box(X0, Y0, X1 - X0, Y1 - Y0, "HYDRAULIC  -  SYSTEMS #1 / #2 / #3, PTU, STANDBY POWER UNIT", K.hyd1, "3000 psi nominal");
  const Col hc[3] = {K.hyd1, K.hyd2, K.hyd3};
  const float cx[3] = {200, 640, 935};
  auto pst = [](double p) { return p > 2600 ? F_FLOW : p > 1500 ? F_PRESS : p > 200 ? F_FAULT : F_DEAD; };
  static const Band bands[3] = {{0, 1500, {1.0f, 0.35f, 0.3f, 1}}, {1500, 2900, {1.0f, 0.71f, 0.28f, 1}}, {2900, 3200, {0.29f, 0.87f, 0.5f, 1}}};
  for (int i = 0; i < 3; i++) {
    const float x = cx[i];
    T(x, 210, fm("SYSTEM #%d", i + 1), 20, hc[i], ui::C, true);
    tank(x - 60, 226, 120, 96, h.qty[i], hc[i], nullptr, fm("%.0f %%", h.qty[i] * 100), h.temp[i] != 0 ? fm("%.0f C", h.temp[i]) : "-- C", h.qty[i] < 0.3);
    dial(x + (i == 2 ? 78.f : 150.f), i == 2 ? 500.f : 274.f, i == 2 ? 38.f : 46.f, h.p[i], 0, 3500, bands, 3, "psi", fm("%.0f", h.p[i]), hc[i]);
  }
  // #1 / #2 engine-driven pumps (+ hyd shut-off valves)
  for (int i = 0; i < 2; i++) {
    const float x = cx[i];
    seg(x, 322, x, 354, h.qty[i] > 0.02 ? F_PRESS : F_DEAD, hc[i], 4);
    valve(x, 370, 15, !SX.hyd_vlv_closed[i], false, hc[i]);
    T(x - 24, 376, "SOV", 13, K.dim, ui::R);
    pump(x, 430, 26, h.edp[i] ? 1 : SX.eng_hyd_pump[i] && S.en.running[i] ? 3 : 0, nullptr, hc[i]);
    T(x - 38, 426, fm("EDP %d", i + 1), 16, h.edp[i] ? K.txt : K.dim, ui::R, true);
    T(x - 38, 444, i ? "R gearbox" : "L gearbox", 13, K.faint, ui::R);
    seg(x, 456, x, 520, pst(h.p[i]), hc[i]);
  }
  // standby power unit (AC motor) -> #1
  pump(80, 490, 24, h.stby ? 1 : SX.stby_pump_hot ? 3 : 0, "STBY PWR UNIT", K.hyd1, h.stby ? (h.stby_auto ? "AUTO (flaps)" : "ON") : nullptr);
  { const float a[6] = {104, 490, 150, 490, 200, 505}; pipe(a, 3, h.stby ? F_FLOW : F_DEAD, K.hyd1, 4); }
  // PTU: #1 pressure drives a pump on #2
  unit(370, 470, 120, 56, "PTU", h.ptu ? "driving #2" : on(PTU_CNTRL) ? "armed" : "off", SX.ptu_fail ? 3 : h.ptu ? 1 : on(PTU_CNTRL) ? 2 : 0, K.hyd2);
  { const float a[4] = {200, 498, 370, 498}; pipe(a, 2, h.ptu ? F_FLOW : F_DEAD, K.hyd1, 4); }
  { const float a[4] = {490, 498, 640, 498}; pipe(a, 2, h.ptu ? F_FLOW : F_DEAD, K.hyd2, 4); }
  // #3: DC pump + isolation valve
  seg(935, 322, 935, 348, h.qty[2] > 0.02 ? F_PRESS : F_DEAD, K.hyd3, 4);
  pump(935, 372, 24, SX.hyd3_pump ? 3 : h.p[2] > 1000 ? 1 : 0, "DC PUMP", K.hyd3);
  seg(935, 416, 935, 440, h.p[2] > 1000 ? F_FLOW : F_DEAD, K.hyd3, 5);
  valve(935, 456, 16, on(HYD3_ISO), false, K.hyd3);
  T(910, 462, on(HYD3_ISO) ? "ISO OPEN" : "ISO closed", 14, on(HYD3_ISO) ? K.hyd3 : K.dim, ui::R);
  // manifolds and consumers
  auto cons = [&](float x, float y, const char *n, int st, Col c) { unit(x, y, 186, 44, n, nullptr, st, c); };
  const int s1 = pst(h.p[0]), s2 = pst(h.p[1]), s3 = pst(h.p[2]);
  const bool iso1 = !SX.hyd_iso_vlv[0], iso2 = !SX.hyd_iso_vlv[1];
  { const float a[4] = {200, 520, 200, 900}; pipe(a, 2, s1, K.hyd1, 5); }
  { const float a[4] = {640, 520, 640, 900}; pipe(a, 2, s2, K.hyd2, 5); }
  { const float a[4] = {935, 472, 935, 620}; pipe(a, 2, s3, K.hyd3, 5); }
  auto up = [](int s) { return s == F_FLOW || s == F_PRESS ? 1 : s == F_FAULT ? 2 : 0; };
  const char *n1[4] = {"FLAPS", "ELEVATOR", "LOWER RUDDER", "ROLL SPLR INBD"};
  for (int k = 0; k < 4; k++) { seg(200, 560 + k * 54, 250, 560 + k * 54, s1 == F_FLOW ? F_PRESS : s1, K.hyd1, 3); cons(250, 538 + k * 54, n1[k], up(s1), K.hyd1); }
  valve(200, 790, 15, iso1, false, K.hyd1);
  T(176, 796, "#1 ISO", 13, iso1 ? K.dim : K.amber, ui::R);
  seg(200, 830, 250, 830, iso1 ? (s1 == F_FLOW ? F_PRESS : s1) : F_DEAD, K.hyd1, 3);
  cons(250, 808, "BRAKES / ANTI-SKID", iso1 ? up(s1) : 2, K.hyd1);
  T(335, 878, fm("brake %.0f / %.0f psi", h.brk_p[0], h.brk_p[1]), 14, K.dim, ui::C);
  const char *n2[2] = {"UPPER RUDDER", "ROLL SPLR OUTBD"};
  for (int k = 0; k < 2; k++) { seg(640, 560 + k * 54, 690, 560 + k * 54, s2 == F_FLOW ? F_PRESS : s2, K.hyd2, 3); cons(690, 538 + k * 54, n2[k], up(s2), K.hyd2); }
  valve(640, 690, 15, iso2, false, K.hyd2);
  T(616, 696, "#2 ISO", 13, iso2 ? K.dim : K.amber, ui::R);
  const char *n2b[3] = {"LANDING GEAR", "NOSE STEERING", "PARK / EMER BRAKE"};
  for (int k = 0; k < 3; k++) { seg(640, 740 + k * 54, 690, 740 + k * 54, iso2 ? (s2 == F_FLOW ? F_PRESS : s2) : F_DEAD, K.hyd2, 3); cons(690, 718 + k * 54, n2b[k], iso2 ? up(s2) : 2, K.hyd2); }
  T(775, 900, fm("accumulator %.0f psi", h.park_acc), 14, h.park_acc < 500 ? K.amber : K.dim, ui::C);
  seg(935, 620, 935, 650, s3, K.hyd3, 3);
  cons(850, 650, "INBD ELEVATOR", up(s3), K.hyd3);

  key("Pressure #1 / #2 / #3", fm("%.0f / %.0f / %.0f", h.p[0], h.p[1], h.p[2]), h.p[0] > 2600 && h.p[1] > 2600 ? K.green : K.amber);
  key("Quantity #1 / #2 / #3", fm("%.0f / %.0f / %.0f %%", h.qty[0] * 100, h.qty[1] * 100, h.qty[2] * 100), K.txt);
  auto ht = [&](int k) { return h.temp[k] != 0 ? fm("%.0f", h.temp[k]) : "--"; };
  key("Fluid temp", fm("%s / %s / %s C", ht(0), ht(1), ht(2)), SX.hyd_hot[0] || SX.hyd_hot[1] ? K.amber : K.txt);
  key("Standby unit", fm("%.0f psi", SX.p_stby), h.stby ? K.green : K.dim);
  key("Park accumulator", fm("%.0f psi", h.park_acc), h.park_acc < 500 ? K.amber : K.txt);
  key("Emer brake", fm("%.0f psi", h.emer_brk_p), K.txt);
  if (!h.edp[0] && !h.edp[1] && !h.stby && h.p[2] < 1000) say(0, "No hydraulic power: the engine-driven pumps need a turning, unfeathered propeller. Only the park brake accumulator holds pressure.");
  for (int i = 0; i < 2; i++) {
    if (h.edp[i]) say(1, "EDP %d on the %s propeller gearbox is delivering %.0f psi to system #%d.", i + 1, i ? "right" : "left", h.p[i], i + 1);
    // the caution watches the pump's own output; the system can still read normal pressure from the PTU or the other side
    if (SX.eng_hyd_pump[i] && S.en.running[i])
      say(2, h.p[i] < 1500 ? "#%d ENG HYD PUMP: engine-driven pump output below 1500 psi; system #%d reads %.0f psi." :
                              "#%d ENG HYD PUMP: the engine-driven pump itself is weak; system #%d still holds %.0f psi from another source (PTU).",
          i + 1, i + 1, h.p[i]);
    if (SX.hyd_iso_vlv[i]) say(2, "#%d isolation valve closed on low quantity: %s lost.", i + 1, i ? "gear retraction, nose-wheel steering, outboard spoilers and park brake charging" : "normal brakes, anti-skid and the inboard roll spoilers");
    if (SX.hyd_hot[i]) say(2, "#%d hydraulic fluid above 107 C.", i + 1);
    if (SX.hyd_vlv_closed[i]) say(2, "#%d hydraulic shut-off valve closed (fire handle or empty reservoir).", i + 1);
  }
  if (h.stby) say(1, "Standby power unit running%s: an AC motor pump on the right AC bus backs system #1 for flaps and rudder.", h.stby_auto ? " automatically because the flaps are out of 0" : "");
  if (h.ptu) say(1, "PTU active: system #1 pressure drives a pump that keeps system #2 up (gear, steering, outboard spoilers).");
  else if (on(PTU_CNTRL)) say(0, "PTU armed: it cuts in when #2 drops below 2600 psi with #1 above 2000 psi.");
  if (SX.ptu_fail) say(2, "PTU CNTRL FAIL: the power transfer unit control has failed.");
  if (on(HYD3_ISO)) say(h.p[2] > 2400 ? 1 : 2, "#3 isolation valve open: the DC pump powers the inboard elevator actuators (%.0f psi).", h.p[2]);
  if (SX.hyd3_pump) say(2, "#3 STBY HYD PUMP caution: the #3 DC pump has failed.");
  if (h.park_acc < 500) say(2, "Park brake accumulator below 500 psi: not enough for dispatch, recharge with #2 or the PTU.");
}

}  // namespace st
}  // namespace efb
}  // namespace dh8d
