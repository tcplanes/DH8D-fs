// dh8d-fs EFB Systems study: ENGINES / FADEC, PROPELLERS, BLEED / AIR CONDITIONING / PRESSURISATION, ICE & RAIN pages.
#include "efb_study.h"
#include <cmath>
#include "../sys.h"
#include "../pwr.h"

namespace dh8d {
namespace efb {
namespace st {
static double step10(double v) { return std::round(v / 10) * 10; }

static const char *const kRating[6] = {"-", "MCR", "MCL", "NTOP", "RDC TOP", "MTOP"};
static const char *const kZone[6] = {"REVERSE", "DISC", "BETA (ground)", "FLIGHT", "RATING DETENT", "OVER TRAVEL"};
static const char *cl_name(double cl) {
  return cl < 0.5 ? "FUEL OFF" : cl < 1.5 ? "START & FEATHER" : cl < 2.5 ? "MIN 850" : cl < 3.5 ? "900" : "MAX 1020";
}

// ===================================================================================================== ENGINES / FADEC
void page_eng() {
  const Eng &e = S.en;
  box(X0, Y0, X1 - X0, Y1 - Y0, "ENGINES  -  TURBOPROPS, FADEC, START, IGNITION", K.hot, fm("OAT %.0f C   rating %s / %s", S.oat, kRating[PW.rating[0]], kRating[PW.rating[1]]));
  for (int i = 0; i < 2; i++) {
    const float x0 = i ? 548.f : 30.f, w = 492;
    const bool run = e.running[i];
    T(x0 + 8, 214, i ? "ENGINE 2" : "ENGINE 1", 22, run ? K.txt : K.dim, ui::L, true);
    if (e.fire[i]) chip(x0 + 130, 194, "FIRE", K.red, true, 16);
    else if (PW.fadec_fail[i]) chip(x0 + 130, 194, "FADEC FAIL", K.red, true, 16);
    else if (e.starting[i]) chip(x0 + 130, 194, "STARTING", K.amber, true, 16);
    else if (run) chip(x0 + 130, 194, "RUNNING", K.green, true, 16);
    else chip(x0 + 130, 194, "SHUT DOWN", K.dim, false, 16);
    // gas path: intake, LP / HP compressors, combustor, HP / LP turbines, power turbine, gearbox, propeller
    const char *st[8] = {"INLET", "LPC", "HPC", "COMB", "HPT", "LPT", "PT", "RGB"};
    const float sx = x0 + 6, sw = (w - 12) / 8.f, sy = 236;
    const bool flame = run || (e.starting[i] && e.itt[i] > 200);
    for (int k = 0; k < 8; k++) {
      const bool hot = k >= 3 && k <= 6;
      const Col c = k == 3 && flame ? K.hot : hot ? mix(K.hot, K.panel2, flame ? 0.55f : 0.85f) : mix(K.air, K.panel2, e.nh[i] > 5 ? 0.6f : 0.88f);
      ui::rrect(sx + k * sw + 2, sy, sw - 4, 52, 6, c);
      T(sx + k * sw + sw / 2, sy + 32, st[k], 14, K.txt, ui::C, true);
    }
    if (flame) {   // flicker in the combustor
      const float fx = sx + 3 * sw + sw / 2, f = (float)(0.6 + 0.4 * std::sin(t_now * 23 + i));
      ui::circle(fx, sy + 44, 5 + 3 * f, A(K.amber, 0.8f));
    }
    { const float a[4] = {sx, sy + 70, sx + 8 * sw, sy + 70}; pipe(a, 2, e.nh[i] > 8 ? F_FLOW : F_DEAD, flame ? K.hot : K.air, 5); }
    T(sx + 1.5f * sw, sy + 94, fm("NL %.0f %%", e.nl[i]), 15, K.dim, ui::C);
    T(sx + 3.5f * sw, sy + 94, fm("NH %.1f %%", e.nh[i]), 15, K.txt, ui::C, true);
    T(sx + 7.0f * sw, sy + 94, fm("NP %.0f", step10(e.np[i])), 15, K.dim, ui::C);
    // dials
    static const Band btq[2] = {{100, 106, {1, 0.71f, 0.28f, 1}}, {106, 130, {1, 0.35f, 0.3f, 1}}};
    const Band bitt[2] = {{(float)PW.itt_red[i] - 80, (float)PW.itt_red[i], {1, 0.71f, 0.28f, 1}}, {(float)PW.itt_red[i], 1200, {1, 0.35f, 0.3f, 1}}};
    static const Band bnh[1] = {{104, 120, {1, 0.35f, 0.3f, 1}}};
    static const Band bnp[2] = {{1020, 1060, {1, 0.71f, 0.28f, 1}}, {1060, 1200, {1, 0.35f, 0.3f, 1}}};
    const float dy = 412, dx = x0 + 62, dsp = 122;
    auto sc = [](int s) { return s >= 2 ? K.red : s == 1 ? K.amber : K.green; };
    dial(dx, dy, 46, e.trq[i], 0, 130, btq, 2, "TORQUE %", fm("%.1f", e.trq[i]), sc(PW.trq_state[i]), PW.trq_bug[i]);
    dial(dx + dsp, dy, 46, e.itt[i], 0, 1200, bitt, 2, "ITT C", fm("%.0f", e.itt[i]), sc(PW.itt_state[i]));
    dial(dx + 2 * dsp, dy, 46, e.nh[i], 0, 120, bnh, 1, "NH %", fm("%.1f", e.nh[i]), sc(PW.nh_state[i]));
    dial(dx + 3 * dsp, dy, 46, e.np[i], 0, 1200, bnp, 2, "NP rpm", fm("%.0f", step10(e.np[i])), sc(PW.np_state[i]), PW.np_tgt[i]);
    // FADEC block
    float y = 486;
    ui::rrect(x0, y, w, 184, 10, K.panel2);
    T(x0 + 12, y + 26, "FADEC", 17, K.lime, ui::L, true);
    chip(x0 + 90, y + 8, PW.rating[i] > 0 && PW.rating[i] < 6 ? kRating[PW.rating[i]] : "NO RATING", PW.rating[i] >= 3 ? K.amber : K.lime, PW.rating[i] > 0, 15);
    chip(x0 + 210, y + 8, kZone[PW.zone[i] >= 0 && PW.zone[i] < 6 ? PW.zone[i] : 1], K.cyan, false, 15);
    if (PW.uptrim[i]) chip(x0 + 380, y + 8, "UPTRIM", K.amber, true, 15);
    y += 56;
    y = kvr(x0 + 12, y, w - 24, "Power lever / torque target", fm("%.2f  /  %.1f %%", PW.pl[i], PW.trq_tgt[i]), K.txt, 17);
    y = kvr(x0 + 12, y, w - 24, "Rating torque (bug)", fm("%.0f %%", PW.trq_bug[i]), K.cyan, 17);
    y = kvr(x0 + 12, y, w - 24, "Fuel flow / oil", fm("%.0f %s/h   %.0f psi  %.0f C", step10(wdisp(e.ff[i])), wunit(), e.oil_p[i], e.oil_t[i]),
            PW.oilp_state[i] || PW.oilt_state[i] ? K.amber : K.txt, 17);
    y = kvr(x0 + 12, y, w - 24, "Limiters", PW.lim_itt[i] ? "ITT limiting" : PW.lim_nh[i] ? "NH limiting" : "none", PW.lim_itt[i] || PW.lim_nh[i] ? K.amber : K.dim, 17);
    // ignition / ECU lamps
    y = 688;
    lamp(x0, y, 92, 30, "IGN", e.ign_on[i], K.green, 15);
    lamp(x0 + 100, y, 92, 30, "ECU FLT", PW.ecu_fault[i] || PW.c_fadec[i], K.amber, 15);
    lamp(x0 + 200, y, 92, 30, "PEC", PW.c_pec[i], K.amber, 15);
    lamp(x0 + 300, y, 92, 30, "HOT", PW.c_eng_hot[i] || PW.hot_start[i], K.red, 15);
    lamp(x0 + 400, y, 92, 30, "BLEED", S.ai.bleed[i], K.air, 15);
    // start sequence ladder
    y = 744;
    T(x0 + 8, y, "START SEQUENCE", 16, K.lime, ui::L, true);
    const int sel_pos = (int)std::lround(ctl(START_SEL));   // STARTSEL: position 0 = 2 (right), 1 = OFF, 2 = 1 (left)
    const int sel = sel_pos == 2 ? 1 : sel_pos == 0 ? 2 : 0;
    const bool sel_me = sel == (i ? 2 : 1);
    const char *steps[7] = {"START selected", "starter cranks NH", "condition lever START & FEATHER", "ignition on", "light-up (ITT rises)", "starter cut-out at 50 % NH", "stabilised at idle"};
    bool done[7] = {sel_me || e.starting[i] || run, e.nh[i] > 5, e.cl[i] >= 0.5, e.ign_on[i] || (run && e.nh[i] > 50), e.itt[i] > 200, e.nh[i] >= 50, run && !e.starting[i]};
    int cur = 0; while (cur < 7 && done[cur]) cur++;
    for (int k = 0; k < 7; k++) {
      const float yy = y + 14 + k * 30;
      const bool active = e.starting[i] && k == cur;
      ui::circle(x0 + 20, yy + 10, 9, done[k] ? K.green : active ? (std::fmod(t_now, 0.8) < 0.4 ? K.amber : K.panel2) : K.off);
      if (k < 6) ui::line(x0 + 20, yy + 19, x0 + 20, yy + 31, done[k] ? K.green : K.off, 2);
      T(x0 + 40, yy + 16, steps[k], 16, done[k] ? K.txt : active ? K.amber : K.faint);
    }
    if (PW.start_t[i] > 0) T(x0 + w - 8, y, fm("%.0f s", PW.start_t[i]), 16, PW.start_t[i] > 70 ? K.amber : K.dim, ui::R);
    if (PW.starter_rest[i] > 0) T(x0 + w - 8, y + 22, fm("starter rest %.0f s", PW.starter_rest[i]), 14, K.amber, ui::R);
  }
  ui::line(539, 196, 539, 1000, K.edge, 1.5f);

  for (int i = 0; i < 2; i++) {
    key(fm("ENG %d  TQ / ITT", i + 1), fm("%.1f %% / %.0f C", e.trq[i], e.itt[i]), PW.trq_state[i] || PW.itt_state[i] ? K.amber : K.txt);
    key(fm("ENG %d  NH / NP", i + 1), fm("%.1f %% / %.0f", e.nh[i], step10(e.np[i])), K.txt);
  }
  key("Rating", fm("%s / %s", kRating[PW.rating[0]], kRating[PW.rating[1]]), K.lime);
  if (PW.rdc_top > 0) key("Reduced takeoff", fm("-%.0f %% from NTOP", PW.rdc_top), K.cyan);
  if (PW.to_time[0] > 0 || PW.to_time[1] > 0) { const double mt = std::fmax(PW.mtop_time[0], PW.mtop_time[1]);
    key(mt > 0 ? "MTOP time (5 min)" : "Takeoff power time", fm("%.0f s", mt > 0 ? mt : std::fmax(PW.to_time[0], PW.to_time[1])), mt > 300 ? K.amber : K.txt); }
  say(0, "The FADEC schedules torque from the power lever: below FLIGHT IDLE the lever sets blade angle (beta) directly, in the rating detent the torque follows the selected rating bug (MCR / MCL / NTOP / MTOP).");
  for (int i = 0; i < 2; i++) {
    if (e.starting[i]) say(2, "Engine %d start in progress (%.0f s): watch ITT for a hot start, starter cuts out at 50 %% NH.", i + 1, PW.start_t[i]);
    if (PW.hot_start[i]) say(3, "Engine %d hot start: ITT exceeded the start limit, condition lever to FUEL OFF.", i + 1);
    if (PW.flameout[i]) say(3, "Engine %d flamed out%s.", i + 1, PW.relight[i] ? ": the igniters are attempting an auto-relight" : "");
    if (PW.fadec_fail[i]) say(3, "Engine %d FADEC FAIL: both channels lost, the engine is shut down.", i + 1);
    else if (PW.c_fadec[i]) say(2, "Engine %d FADEC caution: a FADEC channel or the ECU has failed.", i + 1);
    if (PW.lim_itt[i] || PW.lim_nh[i]) say(2, "Engine %d: the FADEC is holding torque below the schedule to protect %s.", i + 1, PW.lim_itt[i] ? "ITT" : "NH");
    if (PW.uptrim[i]) say(2, "Engine %d UPTRIM: the other engine lost its torque or its propeller speed, this one goes to the MTOP torque.", i + 1);
    if (PW.c_eng_hot[i]) say(3, "Engine %d ITT is above its limit for the current rating.", i + 1);
    if (PW.starter_exc[i]) say(2, "Engine %d starter cranking limit not respected: rest the starter.", i + 1);
  }
  if (PW.mtop) say(1, "MTOP selected: maximum takeoff power available on both engines.");
  if (!e.running[0] && !e.running[1] && !e.starting[0] && !e.starting[1]) say(0, "Both engines shut down. Start: START select the engine, press START, condition lever to START & FEATHER at 10 %% NH (light-up), starter drops out at 50 %% NH.");
}

// ===================================================================================================== PROPELLERS
void page_prop() {
  const Eng &e = S.en;
  box(X0, Y0, X1 - X0, Y1 - Y0, "PROPELLERS  -  PEC, GOVERNING, FEATHER, AUTOFEATHER", K.lime, nullptr);
  static double ang[2];
  static double last = 0;
  const double dt_ = clamp(t_now - last, 0, 0.2); last = t_now;
  for (int i = 0; i < 2; i++) {
    const float cx = i ? 800.f : 280.f, cy = 340, r = 150;
    // visual rotation: slowed so the six blades stay readable (stroboscopic look avoided)
    ang[i] += dt_ * e.np[i] * 0.012;
    const bool fth = e.feathered[i];
    ui::circle(cx, cy, r + 10, A(K.lime, e.np[i] > 300 ? 0.07f : 0.02f));
    ui::circle(cx, cy, r, K.edge, false, 1.5f);
    const float bw = fth ? 6.f : 16.f;   // feathered blades seen edge-on
    for (int k = 0; k < 6; k++) {
      const float a = (float)ang[i] + k * 1.0472f;
      const float ca = std::cos(a), sa = std::sin(a);
      const float px = -sa, py = ca;
      const float r0 = 28, r1 = r - 6;
      const float q[8] = {cx + ca * r0 - px * bw, cy + sa * r0 - py * bw, cx + ca * r1 - px * bw * 0.5f, cy + sa * r1 - py * bw * 0.5f,
                          cx + ca * r1 + px * bw * 0.4f, cy + sa * r1 + py * bw * 0.4f, cx + ca * r0 + px * bw * 0.7f, cy + sa * r0 + py * bw * 0.7f};
      const Col bc = S.ic.prop_heat[i] ? K.hot : fth ? K.dim : K.txt;
      tri(q[0], q[1], q[2], q[3], q[4], q[5], bc);
      tri(q[0], q[1], q[4], q[5], q[6], q[7], bc);
    }
    ui::circle(cx, cy, 30, K.panel2);
    ui::circle(cx, cy, 30, K.edge, false, 2);
    T(cx, cy + 7, fm("%d", i + 1), 22, K.txt, ui::C, true);
    // governing card
    float y = 520;
    const float x = cx - 230, w = 460;
    ui::rrect(x, y, w, 250, 10, K.panel2);
    T(x + 14, y + 30, fm("PROPELLER %d", i + 1), 18, K.lime, ui::L, true);
    const char *mode = e.np[i] < 60 && !PW.prop_ovspd[i] ? (fth ? "FEATHERED, STOPPED" : "STOPPED") : PW.prop_ovspd[i] ? "OVERSPEED GOVERNOR" : PW.pec_fault[i] ? "PEC FAULT (pitch held)" : fth ? "FEATHERED" :
                       PW.zone[i] <= Z_BETA ? "BETA - lever sets pitch" : "CONSTANT SPEED";
    chip(x + 170, y + 10, mode, PW.prop_ovspd[i] || PW.pec_fault[i] ? K.amber : fth ? K.dim : K.green, true, 15);
    y += 62;
    y = kvr(x + 14, y, w - 28, "NP actual / governed", fm("%.0f / %.0f rpm", step10(e.np[i]), PW.np_tgt[i]), std::fabs(e.np[i] - PW.np_tgt[i]) > 30 && !fth ? K.amber : K.txt, 18);
    y = kvr(x + 14, y, w - 28, "Condition lever", cl_name(e.cl[i]), K.cyan, 18);
    y = kvr(x + 14, y, w - 28, "Power lever zone", kZone[PW.zone[i] >= 0 && PW.zone[i] < 6 ? PW.zone[i] : 1], K.txt, 18);
    y = kvr(x + 14, y, w - 28, "Alternate feather", PW.alt_fthr[i] ? "SELECTED" : "off", PW.alt_fthr[i] ? K.amber : K.dim, 18);
    y = kvr(x + 14, y, w - 28, "Feather command", PW.feather_cmd[i] ? "FEATHER" : "none", PW.feather_cmd[i] ? K.amber : K.dim, 18);
    y = kvr(x + 14, y, w - 28, "Blade de-ice", S.ic.prop_heat[i] ? "HEATING" : S.ic.prop_on ? "standby" : "off", S.ic.prop_heat[i] ? K.hot : K.dim, 18);
    y = kvr(x + 14, y, w - 28, "AC generator (NP driven)", S.el.ac_gen_on[i] ? fm("%.0f Hz", i ? S.el.f_ac_r : S.el.f_ac_l) : "off line", S.el.ac_gen_on[i] ? K.ac : K.dim, 18);
    (void)y;
  }
  // autofeather chain
  const float y = 790;
  ui::rrect(30, y, 1020, 200, 10, K.panel2);
  T(44, y + 30, "AUTOFEATHER", 18, K.lime, ui::L, true);
  const bool trig = PW.af_trig[0] || PW.af_trig[1];
  const bool dly = PW.af_low_t[0] > 0 || PW.af_low_t[1] > 0;
  const char *nodes[4] = {"SELECT", "ARM (both TQ > 50 %)", trig ? (PW.af_trig[0] ? "ENG 1 TQ / NP lost" : "ENG 2 TQ / NP lost") : dly ? "TQ / NP LOW: 3 s DELAY" : "TQ < 25 % / NP < 80 %", "FEATHER + UPTRIM"};
  const bool act[4] = {PW.af_select, PW.af_arm || trig, trig || dly, trig};
  for (int k = 0; k < 4; k++) {
    const float nx = 60 + k * 250;
    unit(nx, y + 56, 220, 60, nodes[k], nullptr, act[k] ? (k >= 2 ? 2 : 1) : 0, K.lime);
    if (k < 3) seg(nx + 220, y + 86, nx + 250, y + 86, act[k + 1] ? F_FLOW : act[k] ? F_PRESS : F_DEAD, K.lime, 4);
  }
  static const char *const tst[5] = {"", "TEST in progress", "TEST passed", "TEST aborted", "TEST FAILED"};
  if (PW.af_test) T(60, y + 152, fm("Ground test: %s", tst[PW.af_test < 5 ? PW.af_test : 0]), 17, PW.af_test >= 3 ? K.amber : K.green, ui::L, true);
  T(60, y + 180, "One autofeather per arming, none if both torques are low. The failed side feathers, its FADEC idles; the live engine uptrims to MTOP.", 15, K.dim);
  if (PW.rdc_np_msg) chip(820, y + 140, "REDUCED NP LANDING", K.cyan, true, 15);

  key("NP 1 / 2", fm("%.0f / %.0f rpm", step10(e.np[0]), step10(e.np[1])), K.txt);
  key("Governed 1 / 2", fm("%.0f / %.0f rpm", PW.np_tgt[0], PW.np_tgt[1]), K.cyan);
  key("Condition levers", fm("%s / %s", cl_name(e.cl[0]), cl_name(e.cl[1])), K.txt);
  key("Autofeather", PW.af_select ? (PW.af_arm ? "ARMED" : trig ? "TRIGGERED" : "SELECT") : "off", PW.af_arm ? K.green : trig ? K.amber : K.dim);
  say(0, "The PEC governs NP by blade pitch: the condition lever selects 850, 900 or 1020 rpm (MAX for takeoff and landing). In the beta range below flight idle the power lever schedules pitch directly, through ground idle to reverse.");

  for (int i = 0; i < 2; i++) {
    if (e.feathered[i] && e.running[i]) say(0, "Propeller %d feathered with its engine running (START & FEATHER or feather selected).", i + 1);
    if (PW.prop_ovspd[i]) say(3, "Propeller %d on the overspeed governor near 1070 rpm: PEC or pitch control fault, no autofeather or beta on that side.", i + 1);
    if (PW.pec_fault[i] && (S.el.v_l_ess > 18 || S.el.v_r_ess > 18)) say(2, "#%d PEC caution: the propeller electronic control has failed, pitch is held, synchrophasing and beta indication are lost.", i + 1);
    if (PW.alt_fthr[i]) say(2, "Alternate feather selected on propeller %d: the feather solenoid is driven directly.", i + 1);
  }
  if (dly) say(2, "Engine %d torque below 25 %% or propeller below 80 %%: the autofeather triggers after 3 s unless it recovers or the power levers come back.", PW.af_low_t[0] > 0 ? 1 : 2);
  else if (PW.af_arm) say(1, "Autofeather armed (A/F ARM on the ED): if the torque of one engine stays below 25 %% or its propeller below 80 %% for 3 s, that propeller feathers by itself and the other engine uptrims.");
  else if (PW.af_select) say(0, "Autofeather selected (SELECT lit on the PROPELLER CONTROL panel, A/F SELECT on the ED); it arms once both torques pass 50 %% at take-off power.");
  if (trig) say(2, "Autofeather has triggered on engine %d: propeller feathered, live engine uptrimmed.", PW.af_trig[0] ? 1 : 2);
}

// ===================================================================================================== BLEED / AIR / PRESSURISATION
void page_air() {
  const Air &a = S.ai;
  box(X0, Y0, X1 - X0, Y1 - Y0, "BLEED AIR, AIR CONDITIONING, PRESSURISATION", K.air, fm("pack %s   flow %.0f %%", a.pack_mode == 0 ? "OFF" : a.pack_mode == 1 ? "AUTO" : "MAN", a.flow * 100));
  const bool pk = a.packs && a.flow > 0.05;
  for (int i = 0; i < 2; i++) {
    const float y = i ? 400.f : 200.f;
    unit(40, y, 140, 60, i ? "ENGINE 2" : "ENGINE 1", S.en.running[i] ? fm("NH %.0f %%", S.en.nh[i]) : "off", S.en.running[i] ? 1 : 0, K.air);
    const bool v = a.bleed[i];
    seg(180, y + 30, 320, y + 30, a.hot[i] ? F_FAULT : v ? (pk ? F_FLOW : F_PRESS) : F_DEAD, K.air);
    valve(250, y + 30, 17, v, true, K.air, fm("BLEED %d", i + 1), a.hot[i]);
    T(250, y + 70, S.en.nh[i] < 80 && v ? "HP port" : "LP port", 13, K.faint, ui::C);
  }
  unit(40, 600, 140, 60, "APU", S.en.apu_run ? "running" : "off", S.en.apu_run ? 1 : 0, K.air);
  seg(180, 630, 320, 630, a.apu_bleed_open ? (pk ? F_FLOW : F_PRESS) : F_DEAD, K.air);
  valve(250, 630, 17, a.apu_bleed_open, true, K.air, "APU BL AIR");
  const bool man_on = a.bleed[0] || a.bleed[1] || a.apu_bleed_open;
  seg(320, 230, 320, 630, man_on ? (pk ? F_FLOW : F_PRESS) : F_DEAD, K.air);
  T(330, 300, "bleed manifold", 13, K.faint);
  // packs
  struct P { const char *n; float y; int k; } PK[2] = {{"CABIN PACK", 300, 0}, {"FLT COMPT PACK", 470, 1}};
  for (const P &p : PK) {
    seg(320, p.y + 30, 400, p.y + 30, man_on && pk ? F_FLOW : F_DEAD, K.air);
    unit(400, p.y, 160, 60, p.n, pk ? fm("duct %.0f C", a.duct_t[p.k]) : "off", SX.pack_hot[p.k] || SX.duct_hot[p.k] ? 3 : pk ? 1 : 0, K.air);
  }
  // fuselage (nose right): cabin and flight compartment zones
  const float fx0 = 620, fx1 = 1040, fy0 = 230, fy1 = 520;
  ui::rrect(fx0, fy0, fx1 - fx0, fy1 - fy0, 90, mix(K.air, K.panel, 0.9f));
  ui::rframe(fx0, fy0, fx1 - fx0, fy1 - fy0, 90, K.edge, 2);
  ui::line(930, fy0 + 10, 930, fy1 - 10, K.edge, 2);
  T(775, 330, "CABIN", 20, K.txt, ui::C, true);
  T(775, 360, fm("%.1f C", a.cab_t), 22, K.air, ui::C, true);
  T(985, 330, "FLT DECK", 16, K.txt, ui::C, true);
  T(985, 358, fm("%.1f C", a.fd_t), 20, K.air, ui::C, true);
  const bool ga = GAIR.conn && !pk && GAIR.flow > 0.2;               // ground connection: check valve, then the same ducts
  unit(400, 600, 160, 60, "GROUND AIR", GAIR.conn ? fm("%.0f C", GAIR.supply) : "not connected", GAIR.conn ? 1 : 0, K.air);
  { const float d[6] = {560, 630, 605, 630, 605, 420}; pipe(d, 3, ga ? F_FLOW : GAIR.conn ? F_PRESS : F_DEAD, K.air, 4); }
  valve(584, 630, 13, ga, false, K.air, nullptr);
  T(400, 680, "check valve: shut while a pack runs", 13, K.faint);
  { const float d[8] = {560, 330, 600, 330, 600, 420, 700, 420}; pipe(d, 4, pk || ga ? F_FLOW : F_DEAD, K.air, 5); }
  { const float d[8] = {560, 500, 610, 500, 610, 460, 960, 460}; pipe(d, 4, pk || ga ? F_FLOW : F_DEAD, K.air, 5); }
  if (a.recirc) { const float r[6] = {880, 270, 700, 270, 700, 400}; pipe(r, 3, F_FLOW, K.dim, 3); T(790, 262, "recirc fan", 13, K.dim, ui::C); }
  // outflow valve aft
  const bool dump = a.dump;
  valve(640, 560, 20, a.outflow > 0.05, false, K.air, nullptr, false, (float)a.outflow);
  T(668, 566, fm("OUTFLOW %.0f %%%s", a.outflow * 100, dump ? "  DUMP" : ""), 15, dump ? K.amber : K.dim);
  seg(640, 520, 640, 540, a.diff > 0.05 ? F_FLOW : F_DEAD, K.air, 4);
  seg(640, 580, 640, 620, a.outflow > 0.05 && a.diff > 0.05 ? F_FLOW : F_DEAD, K.air, 4);
  // pressurisation
  const float py = 690;
  ui::rrect(30, py, 1020, 300, 10, K.panel2);
  T(44, py + 30, "PRESSURISATION", 18, K.lime, ui::L, true);
  chip(250, py + 10, a.man ? "MAN" : "AUTO", a.man ? K.amber : K.green, true, 15);
  if (SX.press_fault) chip(330, py + 10, "FAULT", K.amber, true, 15);
  static const Band bd[2] = {{5.46f, 5.95f, {1, 0.71f, 0.28f, 1}}, {5.95f, 7, {1, 0.35f, 0.3f, 1}}};
  dial(140, py + 150, 62, a.diff, -1, 7, bd, 2, "DIFF psi", fm("%.2f", a.diff), a.diff > 5.95 ? K.red : K.air);
  static const Band bc[1] = {{10000, 15000, {1, 0.35f, 0.3f, 1}}};
  dial(330, py + 150, 62, a.cab_alt, 0, 15000, bc, 1, "CABIN ALT ft", fm("%.0f", a.cab_alt), a.cab_alt > 10000 ? K.red : K.air);
  T(470, py + 80, "Cabin rate", 16, K.dim);
  cbar(470, py + 92, 260, 16, a.cab_rate / 2000, std::fabs(a.cab_rate) > 700 ? K.amber : K.air);
  T(740, py + 106, fm("%+.0f fpm", a.cab_rate), 18, K.txt, ui::L, true);
  T(470, py + 146, "Outflow valve", 16, K.dim);
  hbar(470, py + 156, 260, 14, a.outflow, K.air, K.off);
  float y = py + 214;
  y = kvr(470, y, 520, "Landing altitude selected", fm("%.0f ft", a.ldg_alt), K.cyan, 18);
  y = kvr(470, y, 520, "Aircraft altitude / cabin", fm("%.0f / %.0f ft", S.alt, a.cab_alt), K.txt, 18);
  (void)y;

  key("Cabin altitude", fm("%.0f ft", a.cab_alt), a.cab_alt > 10000 ? K.red : K.txt);
  key("Differential", fm("%.2f psi", a.diff), a.diff > 5.46 ? K.amber : K.txt);
  key("Cabin rate", fm("%+.0f fpm", a.cab_rate), K.txt);
  key("Duct cabin / deck", a.packs || a.duct_t[0] != 0 ? fm("%.0f / %.0f C", a.duct_t[0], a.duct_t[1]) : "-- / -- C", SX.duct_hot[0] || SX.duct_hot[1] ? K.amber : K.txt);
  key("Bleed 1 / 2 / APU", fm("%s / %s / %s", a.bleed[0] ? "ON" : "off", a.bleed[1] ? "ON" : "off", a.apu_bleed_open ? "OPEN" : "shut"), K.txt);
  if (GAIR.conn && pk) say(2, "Ground air is connected, but a running pack holds the check valve shut: PACKS off to let it in.");
  else if (ga) say(0, "Ground air enters behind the packs and feeds both supply ducts, without bleed air or power. It cannot pressurise.");
  if (!man_on) say(0, "No bleed air: packs and pressurisation are inactive. On the ground the APU bleed can condition the cabin with both engine bleeds OFF.");
  else if (a.apu_bleed_open) say(1, "APU bleed supplies the packs for ground conditioning; it cannot pressurise the aircraft.");
  else say(1, "Engine bleed air feeds the cabin and flight compartment packs (flow %.0f %%). The bleed valves switch from the LP to the HP port at low power.", a.flow * 100);
  if (a.packs) say(0, "Packs in %s: %s", a.pack_mode == 2 ? "MAN" : "AUTO", a.pack_mode == 2 ? "the selectors drive the duct temperature directly." : "each pack holds the selected compartment temperature.");
  for (int i = 0; i < 2; i++) {
    if (a.hot[i]) say(2, "#%d BLEED HOT: leak or overheat in the bleed duct. Select that bleed OFF.", i + 1);
    if (SX.pack_hot[i]) say(2, "%s PACK HOT.", i ? "FLT COMPT" : "CABIN");
    if (SX.duct_hot[i]) say(2, "%s DUCT HOT: supply duct above 88 C.", i ? "FLT COMPT" : "CABIN");
  }
  if (S.on_ground) say(0, "On the ground the controller keeps the cabin at field pressure (diff within 0.5 psi).");
  else if (!a.man) say(0, "AUTO schedule: the cabin climbs in proportion to the aircraft, up to 5.46 psi differential; on descent it heads for the selected landing altitude.");
  if (a.man) say(2, "Manual pressurisation: the crew drives the outflow valve (cabin climbs, holds or descends at about 500 fpm).");
  if (SX.press_fault) say(2, "Automatic pressurisation controller failed: AUTO holds the outflow valve, use MAN.");
  if (a.dump) say(2, "DUMP: the outflow valve is fully open and the cabin goes to the pressure outside.");
  if (a.cab_alt > 10000) say(3, "Cabin altitude above 10 000 ft: oxygen masks on, emergency descent.");
  if (lget("DH8D_FAIL_AFT_SAFETY") > 0.5) say(a.diff > 5.8 ? 3 : 2, "Aft safety valve stuck shut: nothing opens at 5.8 psi, the forward safety valve holds the cabin at 6.25 psi.");
  if (a.diff > 5.95) say(3, "Differential above the 5.95 psi structural limit: open the FWD OUTFLOW valve or the outflow valve (MAN, DECR).");
}

// ===================================================================================================== ICE & RAIN
void page_ice() {
  const Ice &c = S.ic;
  box(X0, Y0, X1 - X0, Y1 - Y0, "ICE & RAIN PROTECTION  -  BOOTS, PROPS, HEATERS, WIPERS", K.cyan, c.ice_det ? "ICE DETECTED" : nullptr);
  // aircraft top view (nose up)
  const float cx = 380;
  const Col body = mix(K.panel2, K.edge, 0.3f);
  ui::rrect(cx - 34, 170, 68, 720, 34, body);                    // fuselage
  // straight, tapered high wing (top view): leading edge almost square, trailing edge tapers forward to the tips
  { const float w[8] = {cx - 34, 470, 60, 480, 60, 515, cx - 34, 540}; tri(w[0], w[1], w[2], w[3], w[4], w[5], body); tri(w[0], w[1], w[4], w[5], w[6], w[7], body); }
  { const float w[8] = {cx + 34, 470, 700, 480, 700, 515, cx + 34, 540}; tri(w[0], w[1], w[2], w[3], w[4], w[5], body); tri(w[0], w[1], w[4], w[5], w[6], w[7], body); }
  { tri(cx - 30, 830, cx - 170, 870, cx - 170, 888, body); tri(cx - 30, 830, cx - 170, 888, cx - 30, 862, body);
    tri(cx + 30, 830, cx + 170, 870, cx + 170, 888, body); tri(cx + 30, 830, cx + 170, 888, cx + 30, 862, body); }
  ui::rect(cx - 4, 760, 8, 130, mix(body, K.edge, 0.5f));          // fin seen from above
  // leading-edge boot groups: 1 outer wing, 2 mid wing, 3 left wing root + right inner wing, 4 left inner wing + right wing root, 5 inboard tailplane +
  // upper fin + left intake lip, 6 outboard tailplane + lower fin + right intake lip
  const bool pulse = std::fmod(t_now * 2, 1.0) < 0.5;
  auto boot = [&](int g, float x1, float y1, float x2, float y2) {
    const bool inf = c.boot_mask >> (g - 1) & 1u;
    ui::line(x1, y1, x2, y2, inf ? (pulse ? K.white : K.cyan) : c.af_on ? mix(K.cyan, K.panel, 0.55f) : K.off, inf ? 9 : 6);
  };
  auto wy = [](float x) { return 470 + (x < 380 ? (346 - x) : (x - 414)) * 10.f / 286.f; };
  const float WX[2][5] = {{60, 130, 200, 270, 346}, {700, 630, 560, 490, 414}};
  for (int s = 0; s < 2; s++)
    for (int g = 0; g < 4; g++) boot(s == 0 && g > 1 ? 6 - g : g + 1, WX[s][g], wy(WX[s][g]) - 3, WX[s][g + 1], wy(WX[s][g + 1]) - 3);
  for (int s = -1; s < 2; s += 2) { boot(5, cx + s * 30, 828, cx + s * 98, 847); boot(6, cx + s * 102, 849, cx + s * 170, 868); }
  boot(5, cx, 756, cx, 777); boot(6, cx, 780, cx, 800);
  for (int g = 1; g <= 6; g++) {
    const bool inf = c.boot_mask >> (g - 1) & 1u;
    const float bx = 60 + (g - 1) * 48;
    ui::circle(bx, 960, 16, inf ? K.cyan : K.panel2);
    ui::circle(bx, 960, 16, K.edge, false, 1.5f);
    T(bx, 966, fm("%d", g), 16, inf ? K.black : K.dim, ui::C, true);
  }
  T(360, 966, c.af_on ? (c.af_phase ? fm("inflating position %d", c.af_phase) : "dwell") : "AIRFRAME DE-ICE off", 16, c.af_on ? K.cyan : K.dim);
  // nacelles + props + intake doors
  for (int i = 0; i < 2; i++) {
    const float nx = i ? 540.f : 220.f;
    ui::rrect(nx - 18, 430, 36, 150, 14, mix(body, K.edge, 0.4f));
    const bool ph = c.prop_heat[i];
    ui::line(nx - 70, 428, nx + 70, 428, ph ? K.hot : K.dim, 7);
    if (ph) ui::line(nx - 70, 428, nx + 70, 428, A(K.amber, 0.35f + 0.25f * (float)std::sin(t_now * 6)), 15);
    T(nx, 412, ph ? "BLADE HEAT" : "prop", 13, ph ? K.hot : K.faint, ui::C, true);
    const bool door = SX.intake_open[i], htr = c.intake_htr[i];
    ui::rect(nx - 10, 450, 20, 18, door ? K.amber : K.off);
    T(nx + (i ? 24.f : -24.f), 466, door ? (htr ? "INTAKE OPN / HTR" : "INTAKE OPN") : "intake closed", 12, door ? K.amber : K.faint, i ? ui::L : ui::R);
  }
  // nose: windshields, pitots, AoA
  lamp(cx - 66, 182, 62, 24, "WS L", c.wshld[0], K.hot, 13);
  lamp(cx + 4, 182, 62, 24, "WS R", c.wshld[1], K.hot, 13);
  lamp(cx - 66, 212, 132, 24, "SIDE WDO", c.side_wdo, K.hot, 13);
  for (int k = 0; k < 3; k++) {
    const float px = cx - 56 + k * 56;
    ui::circle(px, 250, 8, c.pitot_on[k] ? K.hot : K.off);
    T(px, 276, k == 2 ? "STBY" : fm("P%d", k + 1), 12, SX.pitot_heat[k] ? K.amber : K.dim, ui::C);
  }
  T(cx, 300, c.aoa_heat ? "AoA vanes heated" : "AoA heat off", 12, c.aoa_heat ? K.hot : K.faint, ui::C);
  // right column: instruments
  const float rx = 760;
  ui::rrect(rx, 170, 290, 820, 10, K.panel2);
  static const Band bb[2] = {{0, 15, {1, 0.71f, 0.28f, 1}}, {15, 21, {0.29f, 0.87f, 0.5f, 1}}};
  dial(rx + 75, 260, 50, SX.deice_psi[0], 0, 25, bb, 2, "BOOT AIR 1", fm("%.0f", SX.deice_psi[0]), K.cyan);
  dial(rx + 215, 260, 50, SX.deice_psi[1], 0, 25, bb, 2, "BOOT AIR 2", fm("%.0f", SX.deice_psi[1]), K.cyan);
  float y = 360;
  lamp(rx + 14, y, 128, 32, "ICE DETECTED", c.ice_det, K.amber, 14);
  lamp(rx + 148, y, 128, 32, "INCR REF SPD", c.ref_spd, K.amber, 14);
  y += 42;
  lamp(rx + 14, y, 128, 32, "DEICE PRESS", SX.deice_press, K.amber, 14);
  lamp(rx + 148, y, 128, 32, "DEICE TIMER", SX.deice_timer, K.amber, 14);
  y += 42;
  lamp(rx + 14, y, 128, 32, "PROP DEICE", SX.prop_deice, K.amber, 14);
  lamp(rx + 148, y, 128, 32, "WSHLD HOT", SX.wshld_hot, K.amber, 14);
  y += 42;
  lamp(rx + 14, y, 128, 32, "ADPT HEAT 1", SX.eng_adpt_heat[0], K.amber, 14);
  lamp(rx + 148, y, 128, 32, "ADPT HEAT 2", SX.eng_adpt_heat[1], K.amber, 14);
  y += 62;
  const int mode = (int)std::lround(ctl(AF_MODE));
  y = kvr(rx + 14, y, 262, "Airframe mode", mode == 3 ? "MANUAL" : mode == 2 ? "FAST" : mode == 1 ? "SLOW" : "OFF", mode ? K.cyan : K.dim, 17);
  y = kvr(rx + 14, y, 262, "Cycle", mode == 3 ? "manual" : mode == 2 ? "1 min" : mode == 1 ? "3 min" : "-", K.txt, 17);
  y = kvr(rx + 14, y, 262, "Props", c.prop_on ? "ON" : "off", c.prop_on ? K.cyan : K.dim, 17);
  y = kvr(rx + 14, y, 262, "SAT / TAT", fm("%.0f / %.0f C", S.oat, S.tat), K.txt, 17);
  // wipers
  y += 30;
  T(rx + 14, y, "WIPERS", 16, K.lime, ui::L, true);
  for (int i = 0; i < 2; i++) {
    const float wx = rx + 75 + i * 140, wyy = y + 110;
    arc(wx, wyy, 70, 200, 140, K.off, 2);
    const float a = (200 + 140 * (float)clamp(c.wiper[i], 0, 1)) * 0.0174533f;
    ui::line(wx, wyy, wx + std::cos(a) * 70, wyy + std::sin(a) * 70, c.wiper[i] > 0.02 ? K.txt : K.dim, 4);
    T(wx, wyy + 24, i ? "R" : "L", 14, K.dim, ui::C);
  }

  key("Ice detected", c.ice_det ? "YES" : "no", c.ice_det ? K.amber : K.dim);
  key("Boot air 1 / 2", fm("%.0f / %.0f psi", SX.deice_psi[0], SX.deice_psi[1]), K.txt);
  key("Boots", c.af_on ? (c.af_phase ? fm("position %d", c.af_phase) : "dwell") : "off", c.af_on ? K.cyan : K.dim);
  key("Prop heat 1 / 2", fm("%s / %s", c.prop_heat[0] ? "ON" : "-", c.prop_heat[1] ? "ON" : "-"), K.txt);
  say(0, "Wing, tailplane, fin and engine intake boots inflate with engine compressor air (18 psi) in six positions of 6 s each, then dwell: SLOW repeats every 3 min, FAST every minute.");
  if (c.ice_det) say(2, "Icing detected: airframe and prop de-ice, intakes open, and INCR REF SPEED on (higher speeds, stall warning earlier).");
  if (c.af_on && c.af_phase) say(1, "Boots of position %d are inflating now.", c.af_phase);
  if (c.prop_on) say(1, "Propeller blade heaters alternate between the propellers, %s on-time, only when airborne.", S.oat <= -10 ? "20 s" : "10 s");
  else if (on(PROP_DEICE)) say(0, "PROP de-ice selected but no blade heating (on the ground, standby above +5 C, or no AC).");
  if (SX.deice_press) say(2, "DEICE PRESS: boot air below 15 psi.");
  if (SX.deice_timer) say(2, "DEICE TIMER failed: the boot sequence has stopped, use the manual selector.");
  if (SX.prop_deice) say(2, "PROP DEICE fault: heater or timer failure, or a propeller not turning with PROP selected.");
  for (int k = 0; k < 3; k++) if (SX.pitot_heat[k]) say(2, "PITOT HEAT %s: switch off or heater not powered.", k == 2 ? "STBY" : k ? "2" : "1");
  if (c.ref_spd) say(2, "INCR REF SPEED is on: use the icing speeds and the earlier stall warning thresholds.");
  if (SX.ice_det_fail) say(2, "ICE DETECT FAIL: both ice detector probes have failed or lost power; watch for ice visually.");
}

}  // namespace st
}  // namespace efb
}  // namespace dh8d
