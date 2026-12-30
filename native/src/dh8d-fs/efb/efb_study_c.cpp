// dh8d-fs EFB Systems study: GEAR / BRAKES / STEERING, FLIGHT CONTROLS, AFCS, FIRE PROTECTION, WARNING (CWP) pages.
#include "efb_study.h"
#include <cmath>
#include <cstdio>
#include <cstring>
#include "../sys.h"
#include "../pwr.h"
#include "../afcs.h"
#include "../warn.h"

namespace dh8d {
namespace efb {
namespace st {

static AV a_ghandle{"GEAR HANDLE POSITION", "bool", 0}, a_park{"BRAKE PARKING POSITION", "bool", 0};
// the pedals themselves: the brake position of MSFS also holds the drag of the flat propellers in the landing roll (airframe.cpp)
static double ped_pos(int i) { static int l[2] = {-1, -1}; if (l[i] < 0) l[i] = lv(i ? "DH8D_BRAKE_PEDAL_R" : "DH8D_BRAKE_PEDAL_L"); return lvg(l[i]); }
static AV a_elev{"ELEVATOR POSITION", "position", 0}, a_ail{"AILERON POSITION", "position", 0}, a_rud{"RUDDER POSITION", "position", 0};
static AV a_etrim{"ELEVATOR TRIM PCT", "percent over 100", 0}, a_atrim{"AILERON TRIM PCT", "percent over 100", 0}, a_rtrim{"RUDDER TRIM PCT", "percent over 100", 0};
static AV a_flap{"TRAILING EDGE FLAPS LEFT ANGLE", "degrees", 0}, a_fidx{"FLAPS HANDLE INDEX", "number", 0};
static AV a_spl{"SPOILERS LEFT POSITION", "percent over 100", 0}, a_spr{"SPOILERS RIGHT POSITION", "percent over 100", 0};

static bool won(int id) { return id >= 0 && id < W_COUNT && WS.on[id]; }

// ===================================================================================================== GEAR / BRAKES / STEERING
void page_gear() {
  const Hyd &h = S.hy;
  const bool dn_sel = a_ghandle.get() > 0.5;
  static const char *const kSeq[5] = {"idle", "doors opening", "legs moving", "doors closing", "ALTERNATE free-fall"};
  box(X0, Y0, X1 - X0, Y1 - Y0, "LANDING GEAR, BRAKES, NOSE-WHEEL STEERING", K.hyd2, fm("handle %s   sequence: %s", dn_sel ? "DOWN" : "UP", kSeq[h.gear_seq >= 0 && h.gear_seq < 5 ? h.gear_seq : 0]));
  // three legs, side view: door then leg swinging from up (horizontal) to down (vertical)
  struct G { const char *n; float x; int k; } GL[3] = {{"LEFT MAIN", 190, 1}, {"NOSE", 533, 0}, {"RIGHT MAIN", 876, 2}};
  for (const G &g : GL) {
    const float px = g.x - 80, py = 226;   // leg pivot at the front of the bay, the leg folds forward-up into it
    const double pos = clamp(h.gear[g.k], 0, 1), door = clamp(h.door[g.k], 0, 1);
    ui::rrect(px - 24, py - 34, 210, 62, 14, mix(K.panel2, K.edge, 0.35f));        // bay
    // bay doors on the bay floor, hinged at the outer edges, swinging down when open
    const float da = (float)door * 1.35f, dl = 88;
    const Col dc = door > 0.05 ? K.amber : K.dim;
    ui::line(px - 20, py + 28, px - 20 + std::cos(da) * dl, py + 28 + std::sin(da) * dl, dc, 5);
    ui::line(px + 182, py + 28, px + 182 - std::cos(da) * dl, py + 28 + std::sin(da) * dl, dc, 5);
    const float a = (float)(1 - pos) * 1.5708f;                    // 0 = vertical down, pi/2 = stowed in the bay
    const float lx = px + 10 + std::sin(a) * 140, ly = py + std::cos(a) * 140;
    const bool locked = h.gear_locked[g.k];
    const Col lc = locked && pos > 0.95 ? K.green : pos < 0.05 ? K.dim : K.amber;
    ui::line(px + 10, py, lx, ly, lc, 10);
    ui::circle(px + 10, py, 8, K.txt);
    const float wr = g.k == 0 ? 22.f : 27.f;
    ui::circle(lx, ly, wr, K.bg);
    ui::circle(lx, ly, wr, lc, false, 6);
    if (h.wow && pos > 0.95) ui::line(px - 60, ly + wr + 4, px + 200, ly + wr + 4, K.faint, 3);
    const float qx = g.x;
    T(qx, 470, g.n, 18, K.txt, ui::C, true);
    lamp(qx - 115, 486, 110, 34, locked && pos > 0.95 ? "DOWN LOCK" : pos > 0.05 ? "IN TRANSIT" : "UP", true,
         locked && pos > 0.95 ? K.green : pos > 0.05 ? K.amber : K.off, 14);
    lamp(qx + 5, 486, 110, 34, door > 0.05 ? "DOOR OPEN" : "door shut", door > 0.05, K.amber, 14);
    T(qx, 548, fm("leg %.0f %%  door %.0f %%", pos * 100, door * 100), 14, K.dim, ui::C);
  }
  // hydraulic supply and sequence
  float y = 580;
  ui::rrect(30, y, 500, 200, 10, K.panel2);
  T(44, y + 30, "ACTUATION", 18, K.lime, ui::L, true);
  y += 60;
  y = kvr(44, y, 470, "#2 hydraulic (gear, NWS)", fm("%.0f psi", SX.p_gear), SX.p_gear > 2000 ? K.green : K.amber, 18);
  y = kvr(44, y, 470, "Weight on wheels", h.wow ? "ON GROUND" : "airborne", h.wow ? K.cyan : K.txt, 18);
  y = kvr(44, y, 470, "Alternate extension", SX.gear_alt_ext ? "USED (no retraction)" : "stowed", SX.gear_alt_ext ? K.amber : K.dim, 18);
  y = kvr(44, y, 470, "LDG GEAR INOP", SX.ldg_gear_inop ? "ON" : "off", SX.ldg_gear_inop ? K.amber : K.dim, 18);
  // brakes
  y = 580;
  ui::rrect(546, y, 504, 410, 10, K.panel2);
  T(560, y + 30, "BRAKES", 18, K.lime, ui::L, true);
  const double bt[2] = {lget("DH8D_BRAKE_TEMP"), lget("DH8D_BRAKE_TEMP_R")};
  for (int i = 0; i < 2; i++) {
    const float bx = 600 + i * 220;
    static const Band bb[2] = {{150, 300, {1, 0.71f, 0.28f, 1}}, {300, 500, {1, 0.35f, 0.3f, 1}}};
    dial(bx + 50, y + 120, 48, bt[i], 0, 500, bb, 2, i ? "R brake C" : "L brake C", fm("%.0f", bt[i]), bt[i] > 300 ? K.red : bt[i] > 150 ? K.amber : K.green);
    T(bx + 50, y + 220, fm("%.0f psi  pedal %.0f %%", h.brk_p[i], ped_pos(i) * 100), 15, K.dim, ui::C);
  }
  y += 246;
  y = kvr(560, y, 476, "Anti-skid inbd / outbd", fm("%s / %s", SX.antiskid[0] ? "FAIL" : "ok", SX.antiskid[1] ? "FAIL" : "ok"), SX.antiskid[0] || SX.antiskid[1] ? K.amber : K.green, 18);
  y = kvr(560, y, 476, "Parking brake", a_park.get() > 0.5 ? "SET" : "off", a_park.get() > 0.5 ? K.amber : K.dim, 18);
  y = kvr(560, y, 476, "Park / emer accumulator", fm("%.0f / %.0f psi", h.park_acc, h.emer_brk_p), h.park_acc < 500 ? K.amber : K.txt, 18);
  y = kvr(560, y, 476, "Touched runway", SX.touched_rwy ? "WARNING" : "no", SX.touched_rwy ? K.red : K.dim, 18);
  // steering
  y = 800;
  ui::rrect(30, y, 500, 190, 10, K.panel2);
  T(44, y + 30, "NOSE-WHEEL STEERING", 18, K.lime, ui::L, true);
  lamp(44, y + 50, 150, 34, "NWS ACTIVE", h.nws, K.green, 15);
  lamp(204, y + 50, 150, 34, "NOSE STEERING", SX.nws_caut, K.amber, 15);
  lamp(364, y + 50, 150, 34, "STEER INOP", won(W_STEERING_INOP), K.amber, 15);
  para(44, y + 120, 470, SET.nws_yaw ? "Yaw axis selected in the settings: the pedals steer 70 deg either side at walking pace, 8 deg from 24 kt on. Steering needs #2 hydraulic pressure, the switch armed and weight on the nose wheel."
                                     : "The tiller steers 70 deg either side, the rudder pedals 8 deg. Steering needs #2 hydraulic pressure, the switch armed and weight on the nose wheel.", 15, K.dim, 21);

  key("Gear handle", dn_sel ? "DOWN" : "UP", K.txt);
  key("Legs N / L / R", fm("%.0f / %.0f / %.0f %%", h.gear[0] * 100, h.gear[1] * 100, h.gear[2] * 100), h.gear_locked[0] && h.gear_locked[1] && h.gear_locked[2] ? K.green : K.amber);
  key("Brake temp L / R", fm("%.0f / %.0f C", bt[0], bt[1]), bt[0] > 150 || bt[1] > 150 ? K.amber : K.txt);
  key("Brake press L / R", fm("%.0f / %.0f psi", h.brk_p[0], h.brk_p[1]), K.txt);
  if (h.gear_seq == 1) say(1, "Gear in sequence: the doors open first, powered by #2 hydraulics.");
  else if (h.gear_seq == 2) say(1, "Gear legs moving %s.", dn_sel ? "down" : "up");
  else if (h.gear_seq == 3) say(1, "Legs locked; the main gear doors are closing.");
  else if (h.gear_seq == 4) say(2, "Alternate extension: uplocks released, the legs free-fall and the hand pump helps the mains into the downlocks.");
  else say(0, "Gear %s and locked. The doors close again after every cycle.", dn_sel ? "down" : "up");
  if (SX.ldg_gear_inop) say(2, "LDG GEAR INOP: gear not down and locked 30 s after selecting down, or the down selection is inhibited.");
  if (SX.gear_alt_ext) say(2, "Extended by the alternate system: no retraction, no nose-wheel steering.");
  if (SX.antiskid[0] || SX.antiskid[1])
    say(2, "Anti-skid failed (%s): brake gently, landing distance grows a lot.", SX.antiskid[0] && SX.antiskid[1] ? "inboard and outboard" : SX.antiskid[0] ? "inboard" : "outboard");
  if (bt[0] > 150 || bt[1] > 150) say(2, "Brakes hot: allow cooling before the next takeoff.");
  if (h.park_acc < 500) say(2, "Park brake accumulator low (%.0f psi).", h.park_acc);
  if (SX.wow_caut) say(2, "WT ON WHEELS caution: weight-on-wheels system disagreement.");
  if (SX.touched_rwy) say(3, "TOUCHED RUNWAY: the tail or nose touched during takeoff or landing.");
}

// ===================================================================================================== FLIGHT CONTROLS
void page_fctl() {
  const double el = a_elev.get(), ai = a_ail.get(), ru = a_rud.get();
  const double et = a_etrim.get(), at = a_atrim.get(), rt = a_rtrim.get(), flap = a_flap.get();
  const double spl = a_spl.get(), spr = a_spr.get();
  const int fidx = (int)std::lround(a_fidx.get());
  static const int kFlap[5] = {0, 5, 10, 15, 35};
  box(X0, Y0, X1 - X0, Y1 - Y0, "FLIGHT CONTROLS  -  SURFACES, TRIM, SPOILERS, STALL PROTECTION", K.hyd1, fm("flap handle %d", kFlap[fidx >= 0 && fidx < 5 ? fidx : 0]));
  const bool p1 = S.hy.p[0] > 1500, p2 = S.hy.p[1] > 1500, p3 = S.hy.p[2] > 1500;
  // top view
  const float cx = 380;
  const Col body = mix(K.panel2, K.edge, 0.3f);
  ui::rrect(cx - 30, 170, 60, 640, 30, body);
  tri(cx - 30, 430, 70, 440, 70, 478, body); tri(cx - 30, 430, 70, 478, cx - 30, 500, body);
  tri(cx + 30, 430, 690, 440, 690, 478, body); tri(cx + 30, 430, 690, 478, cx + 30, 500, body);
  tri(cx - 26, 760, cx - 160, 790, cx - 160, 806, body); tri(cx - 26, 760, cx - 160, 806, cx - 26, 800, body);
  tri(cx + 26, 760, cx + 160, 790, cx + 160, 806, body); tri(cx + 26, 760, cx + 160, 806, cx + 26, 800, body);
  // surfaces drawn on the trailing edges with a deflection-coloured fill
  // unpowered surfaces: grey on the ground (normal with the engines stopped), red in flight
  auto surf = [&](float x1, float y1, float x2, float y2, double v, bool pw, const char *lab) {
    const Col c = !pw ? (S.on_ground ? K.dim : K.red) : std::fabs(v) > 0.05 ? K.lime : K.green;
    const float off = (float)clamp(v, -1, 1) * 14;
    ui::line(x1, y1 + 8, x2, y2 + 8, K.off, 10);
    ui::line(x1, y1 + 8 + off, x2, y2 + 8 + off, c, 8);
    if (lab) T((x1 + x2) / 2, (y1 + y2) / 2 + 40, lab, 13, K.dim, ui::C);
  };
  surf(80, 478, 190, 485, -ai, true, "AIL");
  surf(570, 485, 680, 478, ai, true, "AIL");
  surf(200, 486, 340, 494, flap / 35, p1, fm("FLAP %.0f", flap));
  surf(420, 494, 560, 486, flap / 35, p1, fm("FLAP %.0f", flap));
  // roll spoilers (on top of the wing ahead of the flaps): inboard on #1, outboard on #2
  ui::rect(220, 470, 50, 10, spl > 0.02 ? K.amber : K.off); ui::rect(280, 470, 50, 10, spl > 0.02 ? K.amber : K.off);
  ui::rect(430, 470, 50, 10, spr > 0.02 ? K.amber : K.off); ui::rect(490, 470, 50, 10, spr > 0.02 ? K.amber : K.off);
  T(275, 462, "SPLR OUT / IN", 12, K.faint, ui::C); T(485, 462, "SPLR IN / OUT", 12, K.faint, ui::C);
  surf(cx - 160, 806, cx - 30, 800, el, p1 || p2 || p3, "ELEV");
  surf(cx + 30, 800, cx + 160, 806, el, p1 || p2 || p3, "ELEV");
  // rudder (top view: a line swinging at the tail)
  const float ra = (float)clamp(ru, -1, 1) * 0.5f;
  ui::line(cx, 800, cx + std::sin(ra) * 40, 800 + std::cos(ra) * 40, p1 || p2 ? K.lime : S.on_ground ? K.dim : K.red, 8);
  T(cx + 24, 830, "RUDDER", 13, K.dim);
  // table
  const float tx = 740;
  ui::rrect(tx, 170, 310, 640, 10, K.panel2);
  T(tx + 14, 200, "SURFACE", 15, K.dim); T(tx + 296, 200, "POWER", 15, K.dim, ui::R);
  struct R { const char *n; double v; const char *val; const char *pw; bool ok; bool uni; } rows[8] = {
    {"Aileron", ai, fm("%+.0f %%", ai * 100), "cables, no boost", true, false},
    {"Roll spoilers L/R", spl - spr, fm("%.0f / %.0f %%", spl * 100, spr * 100), "#1 inbd, #2 outbd", p1 && p2, false},
    {"Elevator", el, fm("%+.0f %%", el * 100), "#1 #2 + #3 inbd", p1 || p2 || p3, false},
    {"Rudder", ru, fm("%+.0f %%", ru * 100), "#1 lower, #2 upper", p1 || p2, false},
    {"Flaps", flap / 35, fm("%.1f deg", flap), "#1 (+ STBY unit)", p1, true},
    {"Pitch trim", et, fm("%+.0f %%", et * 100), "electric", true, false},
    {"Aileron trim", at, fm("%+.0f %%", at * 100), "electric", true, false},
    {"Rudder trim", rt, fm("%+.0f %%", rt * 100), "electric", true, false}};
  float y = 240;
  for (const R &r : rows) {
    T(tx + 14, y, r.n, 16, K.txt, ui::L, true);
    T(tx + 296, y, r.val, 15, K.lime, ui::R, true);
    const Col rc = r.ok ? K.lime : S.on_ground ? K.dim : K.red;
    if (r.uni) hbar(tx + 14, y + 12, 160, 10, r.v, rc, K.off); else cbar(tx + 14, y + 12, 160, 10, r.v, rc);
    T(tx + 296, y + 24, r.pw, 12, r.ok ? K.dim : rc, ui::R);
    y += 70;
  }
  // stall protection
  const float sy = 830;
  ui::rrect(30, sy, 1020, 160, 10, K.panel2);
  T(44, sy + 30, "STALL PROTECTION", 18, K.lime, ui::L, true);
  T(44, sy + 70, "AoA", 16, K.dim);
  hbar(100, sy + 58, 400, 16, (W2.aoa + 5) / 25, W2.aoa > W2.aoa_shaker ? K.red : K.lime, K.off);
  { const float sx = 100 + (float)clamp((W2.aoa_shaker + 5) / 25, 0, 1) * 400; ui::line(sx, sy + 50, sx, sy + 82, K.amber, 3); }
  T(510, sy + 72, fm("%.1f deg (shaker %.1f)", W2.aoa, W2.aoa_shaker), 16, K.txt);
  lamp(44, sy + 100, 130, 34, "SHAKER", W2.shaker, K.amber, 15);
  lamp(184, sy + 100, 130, 34, "PUSHER", W2.pusher, K.red, 15);
  lamp(324, sy + 100, 130, 34, "PUSHER OFF", won(W_STALL_PUSHER_OFF), K.amber, 15);
  lamp(464, sy + 100, 130, 34, "STALL 1 FAIL", won(W_STALL1_SYST_FAIL), K.amber, 15);
  lamp(604, sy + 100, 130, 34, "STALL 2 FAIL", won(W_STALL2_SYST_FAIL), K.amber, 15);
  lamp(744, sy + 100, 130, 34, "OVERSPEED", W2.ovspd, K.red, 15);
  lamp(884, sy + 100, 150, 34, "T/O CONFIG", W2.to_cfg, K.red, 15);

  key("Flaps", fm("%.1f deg (handle %d)", flap, kFlap[fidx >= 0 && fidx < 5 ? fidx : 0]), K.txt);
  key("Pitch trim", fm("%+.0f %%", et * 100), K.txt);
  key("AoA / shaker", fm("%.1f / %.1f deg", W2.aoa, W2.aoa_shaker), W2.shaker ? K.red : K.txt);
  key("Hyd #1 / #2 / #3", fm("%.0f / %.0f / %.0f", S.hy.p[0], S.hy.p[1], S.hy.p[2]), K.txt);
  say(0, "Ailerons are cable-driven with no hydraulic boost; roll is assisted by hydraulic roll spoilers on the up-going wing (inboard on #1, outboard on #2). Elevators and rudder are hydraulically powered.");
  if (!p1 && !p2) say(3, "No #1 or #2 hydraulic pressure: rudder and roll spoilers unpowered, flaps fixed.");
  else if (!p1) say(2, "#1 hydraulics lost: flaps (unless the standby unit runs), lower rudder and inboard spoilers affected.");
  else if (!p2) say(2, "#2 hydraulics lost: upper rudder and outboard spoilers affected.");
  if (W2.shaker) say(3, "Stick shaker active: angle of attack above the shaker threshold for flap %d.", kFlap[fidx >= 0 && fidx < 5 ? fidx : 0]);
  if (W2.pusher) say(3, "Stick pusher firing: forward push to recover from the stall.");
  if (W2.ovspd) say(3, "Overspeed: above VMO / MMO or the flap limit speed.");
  if (W2.to_cfg) say(3, "Takeoff warning: configuration not set for takeoff (flaps, trim, spoilers or park brake).");
  if (won(W_SPLR_OUTBD) || won(W_ROLL_SPLR_INBD_HYD) || won(W_ROLL_SPLR_OUTBD_HYD)) say(2, "Roll spoiler caution: a spoiler pair has lost hydraulics or is not stowed.");
  if (won(W_FLAP_DRIVE) || won(W_FLAP_POWER)) say(2, "Flap caution: the flap drive or its power has failed; the flaps stay where they are.");
  if (won(W_ELEVATOR_FEEL) || won(W_ELEVATOR_PRESS) || won(W_ELEVATOR_ASYMMETRY)) say(2, "Elevator caution: feel, pressure or asymmetry problem in the elevator system.");
  if (won(W_RUD_CTRL) || won(W_RUD1_HYD) || won(W_RUD2_HYD)) say(2, "Rudder caution: a rudder actuator lost pressure or the rudder control is degraded.");
}

// ===================================================================================================== AFCS
void page_afcs() {
  const Afcs &p = S.ap;
  box(X0, Y0, X1 - X0, Y1 - Y0, "AFCS  -  FLIGHT GUIDANCE, FLIGHT DIRECTOR, AUTOPILOT, YAW DAMPER", K.lime, FMA.ap ? "AP engaged" : FMA.fd ? "FD only" : "off");
  // FMA replica
  ui::rrect(30, 186, 1020, 100, 10, K.black);
  ui::rframe(30, 186, 1020, 100, 10, K.edge, 2);
  const float cw = 1020 / 3.f;
  ui::line(30 + cw, 196, 30 + cw, 276, K.edge, 1.5f); ui::line(30 + 2 * cw, 196, 30 + 2 * cw, 276, K.edge, 1.5f);
  T(30 + cw / 2, 226, FMA.lat_txt[0] ? FMA.lat_txt : "-", 26, K.green, ui::C, true);
  T(30 + cw / 2, 264, FMA.lat_arm_txt, 20, K.white, ui::C);
  T(30 + cw * 1.5f, 226, FMA.ap ? (FMA.cpl ? "AP  >" : "<  AP") : "", 26, K.green, ui::C, true);
  T(30 + cw * 1.5f, 264, FMA.yd ? "YD" : "", 22, K.green, ui::C, true);
  if (FMA.ap_disc) T(30 + cw * 1.5f, 226, "AP DISC", 26, std::fmod(t_now, 0.6) < 0.3 ? K.red : K.black, ui::C, true);
  T(30 + cw * 2.5f, 226, FMA.vert_txt[0] ? FMA.vert_txt : "-", 26, K.green, ui::C, true);
  T(30 + cw * 2.5f, 264, FMA.vert_arm_txt, 20, K.white, ui::C);
  if (FMA.msg) chip(40, 296, FMA.msg_txt, FMA.msg_flash && std::fmod(t_now, 0.6) < 0.3 ? K.red : K.amber, true, 16);
  // signal chain
  const float cy = 360;
  struct N { const char *n; const char *s; bool on; } NN[5] = {
    {"SENSORS", "ADC  AHRS  NAV", true}, {"FGM", "mode logic", FMA.fd || FMA.ap}, {"FLIGHT DIR", fm("P %+.1f  R %+.1f", p.fd_pitch, p.fd_bank), FMA.fd},
    {"AP SERVOS", SRV.on ? "flying" : p.tcs ? "TCS held" : "off", SRV.on}, {"SURFACES", "elev  ail  rud", true}};
  for (int k = 0; k < 5; k++) {
    const float nx = 40 + k * 204;
    unit(nx, cy, 180, 66, NN[k].n, NN[k].s, NN[k].on ? 1 : 0, K.lime);
    if (k < 4) seg(nx + 180, cy + 33, nx + 204, cy + 33, NN[k + 1].on && NN[k].on ? F_FLOW : F_DEAD, K.lime, 4);
  }
  // yaw damper path
  seg(450, cy + 66, 450, cy + 100, FMA.yd ? F_FLOW : F_DEAD, K.lime, 3);
  { const float a[6] = {450, cy + 100, 950, cy + 100, 950, cy + 66}; pipe(a, 3, FMA.yd ? F_FLOW : F_DEAD, K.lime, 3); }
  T(700, cy + 92, FMA.yd ? "yaw damper -> rudder" : "yaw damper off", 14, FMA.yd ? K.lime : K.faint, ui::C);
  // mini ADI with FD bars
  const float ax = 187, ay = 690, r = 120;
  ui::clip(ax - r, ay - r, 2 * r, 2 * r);
  const float pp = (float)S.pitch * 5, bk = (float)S.bank * 0.0174533f;
  const float hx = std::cos(bk), hy = std::sin(bk);
  {
    const float ox = ax - hy * pp, oy = ay + hx * pp;
    ui::rect(ax - r, ay - r, 2 * r, 2 * r, ui::rgb(0x2F6FA8));
    const float L = 400;
    tri(ox - hx * L, oy - hy * L, ox + hx * L, oy + hy * L, ox + hx * L - hy * L, oy + hy * L + hx * L, ui::rgb(0x8A5A2B));
    tri(ox - hx * L, oy - hy * L, ox + hx * L - hy * L, oy + hy * L + hx * L, ox - hx * L - hy * L, oy - hy * L + hx * L, ui::rgb(0x8A5A2B));
    ui::line(ox - hx * L, oy - hy * L, ox + hx * L, oy + hy * L, K.white, 2);
  }
  ui::unclip();
  ui::circle(ax, ay, r * 1.21f, K.panel, false, r * 0.44f);   // round the square clip off
  ui::circle(ax, ay, r, K.edge, false, 3);
  ui::line(ax - 70, ay, ax - 20, ay, K.amber, 6); ui::line(ax + 20, ay, ax + 70, ay, K.amber, 6); ui::circle(ax, ay, 5, K.amber);
  if (FMA.fd) {   // command bars: the difference between FD command and actual attitude
    const float dp = (float)(p.fd_pitch - S.pitch) * 5, db = (float)(p.fd_bank - S.bank) * 2;
    ui::line(ax - 90, ay - dp, ax + 90, ay - dp, ui::rgb(0xFF4FD8), 5);
    ui::line(ax + db, ay - 90, ax + db, ay + 90, ui::rgb(0xFF4FD8), 5);
  }
  T(ax, ay + r + 26, fm("pitch %+.1f  bank %+.1f", S.pitch, S.bank), 15, K.dim, ui::C);
  // targets / servo
  float y = 540;
  const float tx = 360, tw = 330;
  ui::rrect(tx, y, tw, 450, 10, K.panel2);
  T(tx + 14, y + 30, "TARGETS", 18, K.lime, ui::L, true);
  y += 66;
  y = kvr(tx + 14, y, tw - 28, "Heading bug", fm("%03.0f", p.hdg_bug), K.cyan, 18);
  y = kvr(tx + 14, y, tw - 28, "Altitude preselect", fm("%.0f ft", p.alt_sel), K.cyan, 18);
  y = kvr(tx + 14, y, tw - 28, "Altitude hold", FMA.vert == V_ALT || FMA.vert == V_ALT_CAP ? fm("%.0f ft", p.alt_tgt) : "-", K.txt, 18);
  y = kvr(tx + 14, y, tw - 28, "IAS target", FMA.vert == V_IAS ? fm("%.0f kt", FMA.ias_tgt) : "-", K.txt, 18);
  y = kvr(tx + 14, y, tw - 28, "VS target", FMA.vert == V_VS ? fm("%+.0f fpm", FMA.vs_tgt) : "-", K.txt, 18);
  y = kvr(tx + 14, y, tw - 28, "Course 1 / 2", fm("%03.0f / %03.0f", p.crs[0], p.crs[1]), K.txt, 18);
  static const char *const src[4] = {"VOR/ILS 1", "VOR/ILS 2", "FMS 1", "FMS 2"};
  y = kvr(tx + 14, y, tw - 28, "Nav source L / R", fm("%s / %s", src[p.nav_src[0] >= 0 && p.nav_src[0] < 4 ? p.nav_src[0] : 0], src[p.nav_src[1] >= 0 && p.nav_src[1] < 4 ? p.nav_src[1] : 0]), K.txt, 18);
  y = kvr(tx + 14, y, tw - 28, "Coupled side", FMA.cpl ? "RIGHT" : "LEFT", K.txt, 18);
  y = kvr(tx + 14, y, tw - 28, "Bank limit", p.bank_half ? "HALF (15 deg)" : "normal", p.bank_half ? K.cyan : K.dim, 18);
  y = kvr(tx + 14, y, tw - 28, "Altitude alerter", FMA.alt_alert == 1 ? "approaching" : FMA.alt_alert == 2 ? "DEVIATION" : "-", FMA.alt_alert == 2 ? K.amber : K.txt, 18);
  (void)y;
  // servo commands vs pilot
  y = 540;
  const float sx = 706, sw = 344;
  ui::rrect(sx, y, sw, 450, 10, K.panel2);
  T(sx + 14, y + 30, "SERVOS", 18, K.lime, ui::L, true);
  const char *ax_n[2] = {"Pitch", "Roll"};
  const double cmd[2] = {SRV.elev, SRV.ail};
  for (int k = 0; k < 2; k++) {
    float yy = y + 70 + k * 140;
    T(sx + 14, yy, ax_n[k], 17, K.txt, ui::L, true);
    T(sx + 14, yy + 30, "AP command", 14, K.dim); cbar(sx + 120, yy + 20, 200, 12, SRV.on ? cmd[k] : 0, SRV.on ? K.lime : K.off);
    T(sx + 14, yy + 60, "pilot", 14, K.dim); cbar(sx + 120, yy + 50, 200, 12, fcs_pilot(k), K.cyan);
    T(sx + 14, yy + 90, "surface", 14, K.dim); cbar(sx + 120, yy + 80, 200, 12, fcs_surface(k), K.txt);
  }
  lamp(sx + 14, y + 380, 100, 32, "AP", FMA.ap, K.green, 15);
  lamp(sx + 122, y + 380, 100, 32, "YD", FMA.yd, K.green, 15);
  lamp(sx + 230, y + 380, 100, 32, "TCS", p.tcs, K.cyan, 15);

  key("Lateral", FMA.lat_txt[0] ? fm("%s %s", FMA.lat_txt, FMA.lat_arm_txt) : "-", K.green);
  key("Vertical", FMA.vert_txt[0] ? fm("%s %s", FMA.vert_txt, FMA.vert_arm_txt) : "-", K.green);
  key("AP / YD / FD", fm("%s / %s / %s", FMA.ap ? "ON" : "off", FMA.yd ? "ON" : "off", FMA.fd ? "ON" : "off"), K.txt);
  key("FD command", fm("P %+.1f  R %+.1f", p.fd_pitch, p.fd_bank), K.txt);
  say(0, "The flight guidance module turns the FGCP mode selections into pitch and bank commands. Those drive the flight director bars; with the AP engaged the same commands go to the pitch and roll servos.");
  if (!FMA.fd && !FMA.ap) say(0, "No mode selected: flight director bars out of view. Pressing a mode button brings the FD in view.");
  if (FMA.ap && !FMA.yd) say(2, "AP engaged without the yaw damper: not a normal configuration.");
  if (FMA.ap) say(1, "Autopilot engaged and coupled to the %s side: it follows the %s flight director.", FMA.cpl ? "right" : "left", FMA.cpl ? "right" : "left");
  if (p.tcs) say(0, "TCS held: the servos are released, the pilot flies and the references resync on release.");
  if (FMA.lat_arm) say(0, "Lateral mode armed: %s will capture when the course is intercepted.", FMA.lat_arm_txt);
  if (FMA.vert_arm & VA_ALTSEL) say(0, "ALT SEL armed: the aircraft levels at %.0f ft.", p.alt_sel);
  if (FMA.vert_arm & VA_GS) say(0, "Glideslope armed: GS captures from below the beam.");
  if (FMA.lat_acq || FMA.vert_acq) say(1, "Capture in progress (marked * on the FMA).");
  if (FMA.ap_disc) say(3, "Autopilot disconnected: the warning stays until acknowledged with the AP DISC button.");
  if (FMA.afcs_fail) say(3, "AFCS FAIL: the autopilot and flight directors are not available.");
  if (FMA.ap_trim_fail || FMA.auto_trim_fail) say(2, "Pitch trim failure: hold the yoke firmly before disconnecting the autopilot.");
  if (FMA.excess_dev) say(2, "Excessive %s deviation on the approach.", FMA.excess_dev & 1 ? "localizer" : "glideslope");
}

// ===================================================================================================== FIRE PROTECTION
void page_fire() {
  box(X0, Y0, X1 - X0, Y1 - Y0, "FIRE PROTECTION  -  DETECTION, BOTTLES, HANDLES, APU, BAGGAGE SMOKE", K.red, SF.test_fire || SF.test_eng[0] || SF.test_eng[1] ? "TEST" : nullptr);
  const bool blink = std::fmod(t_now, 0.5) < 0.25;
  for (int i = 0; i < 2; i++) {
    const float nx = i ? 720.f : 160.f, ny = 190;
    const bool fire = S.en.fire[i], test = SF.test_eng[i];
    // nacelle with two detection loops
    ui::rrect(nx, ny, 200, 280, 40, fire ? mix(K.red, K.panel2, blink ? 0.4f : 0.7f) : K.panel2);
    ui::rframe(nx, ny, 200, 280, 40, fire ? K.red : K.edge, 2.5f);
    ui::rframe(nx + 14, ny + 14, 172, 252, 30, SX.fault_a[i] ? K.amber : test ? K.cyan : mix(K.red, K.panel2, 0.5f), 2);
    ui::rframe(nx + 26, ny + 26, 148, 228, 24, SX.fault_b[i] ? K.amber : test ? K.cyan : mix(K.red, K.panel2, 0.5f), 2);
    T(nx + 100, ny + 120, fm("ENGINE %d", i + 1), 20, K.txt, ui::C, true);
    T(nx + 100, ny + 150, "loops A + B", 14, K.dim, ui::C);
    if (fire) T(nx + 100, ny + 190, "FIRE", 26, blink ? K.white : K.red, ui::C, true);
    lamp(nx, ny + 296, 96, 30, "FAULT A", SX.fault_a[i], K.amber, 14);
    lamp(nx + 104, ny + 296, 96, 30, "FAULT B", SX.fault_b[i], K.amber, 14);
    lamp(nx, ny + 334, 200, 34, S.en.fire_handle[i] ? "HANDLE PULLED" : "PULL FUEL/HYD OFF", S.en.fire_handle[i] || fire, fire ? K.red : K.amber, 14);
    lamp(nx, ny + 376, 96, 30, "FUEL VLV", SX.fuel_vlv_closed[i], K.amber, 13);
    lamp(nx + 104, ny + 376, 96, 30, "HYD VLV", SX.hyd_vlv_closed[i], K.amber, 13);
  }
  // shared bottles (FWD, AFT) with lines to both nacelles
  const char *bn[2] = {"FWD BOTTLE", "AFT BOTTLE"};
  for (int b = 0; b < 2; b++) {
    const float bx = 470, by = 220 + b * 150;
    const bool used = SF.bottle_used[b], armed = SF.armed[0] || SF.armed[1];
    tank(bx, by, 130, 90, used ? 0 : 1, K.red, bn[b], used ? "DISCH" : "full", armed ? "ARMED" : nullptr, used);
    const int stL = used && S.en.fire_handle[0] ? F_FLOW : SF.armed[0] ? F_PRESS : F_DEAD;
    const int stR = used && S.en.fire_handle[1] ? F_FLOW : SF.armed[1] ? F_PRESS : F_DEAD;
    { const float a[6] = {bx, by + 45, 400, by + 45, 362, by + 45}; pipe(a, 3, stL, K.red, 4); }
    { const float a[6] = {bx + 130, by + 45, 680, by + 45, 718, by + 45}; pipe(a, 3, stR, K.red, 4); }
  }
  // APU
  const float ay = 640;
  ui::rrect(30, ay, 500, 340, 10, K.panel2);
  T(44, ay + 30, "APU", 18, K.lime, ui::L, true);
  ui::rrect(60, ay + 60, 200, 120, 20, S.en.apu_fire ? mix(K.red, K.panel2, blink ? 0.4f : 0.7f) : K.panel);
  ui::rframe(60, ay + 60, 200, 120, 20, S.en.apu_fire ? K.red : K.edge, 2);
  T(160, ay + 128, S.en.apu_run ? "APU running" : "APU off", 17, K.txt, ui::C, true);
  tank(320, ay + 74, 110, 90, SF.apu_bottle_used ? 0 : 1, K.red, "APU BOTTLE", SF.apu_bottle_used ? "DISCH" : "full", SF.apu_armed ? "ARMED" : nullptr, SF.apu_bottle_used);
  seg(320, ay + 119, 260, ay + 119, SF.apu_bottle_used ? F_FLOW : SF.apu_armed ? F_PRESS : F_DEAD, K.red, 4);
  lamp(60, ay + 200, 150, 32, "APU FIRE", S.en.apu_fire, K.red, 14);
  lamp(220, ay + 200, 150, 32, "BTL ARM", SX.apu_btl_arm, K.amber, 14);
  lamp(60, ay + 240, 150, 32, "BTL LOW", SX.apu_btl_low, K.amber, 14);
  lamp(220, ay + 240, 150, 32, "DET FAULT", won(W_APU_FAULT), K.amber, 14);
  // baggage smoke + detection
  ui::rrect(546, ay, 504, 340, 10, K.panel2);
  T(560, ay + 30, "SMOKE DETECTION", 18, K.lime, ui::L, true);
  lamp(560, ay + 60, 230, 36, "FWD BAGGAGE SMOKE", won(W_SMOKE_FWD), K.red, 14);
  lamp(800, ay + 60, 230, 36, "AFT BAGGAGE SMOKE", won(W_SMOKE_AFT), K.red, 14);
  lamp(560, ay + 106, 230, 36, "SMOKE (CWP)", won(W_SMOKE), K.red, 14);
  lamp(800, ay + 106, 230, 36, "CHECK FIRE DET", SX.check_fire_det, K.red, 14);
  lamp(560, ay + 152, 230, 36, "FIRE BELL", S.wa.fire_bell, K.red, 14);
  lamp(800, ay + 152, 230, 36, "VENT INLT/OTLT", won(W_BAGG_VENT), K.amber, 14);
  para(560, ay + 230, 476, "Two extinguisher bottles are shared by both engines: pulling a handle closes that engine's fuel and hydraulic shut-off valves and arms both bottles towards it. The APU bottle discharges by itself about 2 s after an APU fire shutdown.", 15, K.dim, 21);

  key("Engine fire 1 / 2", fm("%s / %s", S.en.fire[0] ? "FIRE" : "-", S.en.fire[1] ? "FIRE" : "-"), S.en.fire[0] || S.en.fire[1] ? K.red : K.dim);
  key("Bottles FWD / AFT", fm("%s / %s", SF.bottle_used[0] ? "used" : "full", SF.bottle_used[1] ? "used" : "full"), K.txt);
  key("APU bottle", SF.apu_bottle_used ? "used" : "full", K.txt);
  for (int i = 0; i < 2; i++) {
    if (S.en.fire[i]) say(3, "Engine %d fire: power lever flight idle, condition lever FUEL OFF, pull the fire handle, discharge the FWD bottle; the AFT bottle 30 s later if the fire persists.", i + 1);
    if (S.en.fire_handle[i]) say(2, "Engine %d fire handle pulled: fuel and hydraulic valves closed, both bottles armed for that side.", i + 1);
    if (SF.test_eng[i]) say(0, "Fire test on engine %d: handle and fire lights, FAULT A / B, CHECK FIRE DET and the bell should all come on.", i + 1);
  }
  if (S.en.apu_fire) say(3, "APU fire: the APU shuts down and its bottle discharges automatically; press EXTG if it did not.");
  if (SX.check_fire_det) say(2, "CHECK FIRE DET: a detection loop has failed (or the test is running). The other loop still detects.");
  if (won(W_SMOKE)) say(3, "Smoke detected: carry out the smoke or fumes procedure.");
  if (!S.en.fire[0] && !S.en.fire[1] && !S.en.apu_fire && !SX.check_fire_det) say(1, "No fire or detection fault. Engine loops, APU detector and baggage smoke detectors are monitoring.");
}

// ===================================================================================================== WARNING (CWP)
static const char *reason(int id) {
  switch (id) {
    case W_PITCH_TRIM: return "pitch trim runaway or trim system fault";
    case W_L_AC_BUS: case W_R_AC_BUS: return "that AC variable-frequency bus has no power";
    case W_PITOT_HEAT_STBY: case W_PITOT_HEAT_1: case W_PITOT_HEAT_2: return "pitot heater off, unpowered or failed";
    case W_ICE_DETECT_FAIL: return "both ice detector probes failed or unpowered";
    case W_FLT_COMPT_DUCT_HOT: case W_CABIN_DUCT_HOT: return "supply duct above 88 C";
    case W_HYD1_ISO_VLV: case W_HYD2_ISO_VLV: return "low quantity: the isolation valve closed to save the essential users";
    case W_PEC1: case W_PEC2: return "propeller electronic control fault";
    case W_ENG1_FUEL_PRESS: case W_ENG2_FUEL_PRESS: return "no fuel pump pressure on that engine feed";
    case W_ROLL_SPLR_INBD_GND: case W_ROLL_SPLR_OUTBD_GND: return "ground spoiler function of that pair inoperative";
    case W_STALL1_SYST_FAIL: case W_STALL2_SYST_FAIL: return "stall warning computer channel failed";
    case W_FLT_DATA_RECORDER: return "flight data recorder not recording";
    case W_ELEVATOR_FEEL: return "elevator feel system fault";
    case W_BLEED1_HOT: case W_BLEED2_HOT: return "bleed duct leak or overheat";
    case W_ENG1_HYD_PUMP: case W_ENG2_HYD_PUMP: return "engine-driven pump below 1500 psi";
    case W_STBY_HYD_PUMP_HOT: return "standby power unit overheated";
    case W_SPLR_OUTBD: return "outboard roll spoilers not stowed or unpowered";
    case W_GPWS: return "GPWS computer or input fault";
    case W_ELEVATOR_ASYMMETRY: return "left and right elevators disagree";
    case W_DC_BUS: return "a MAIN DC bus is faulted and isolated";
    case W_ENG_ADPT_HEAT_1: case W_ENG_ADPT_HEAT_2: return "engine intake adapter heater failed or unpowered";
    case W_CABIN_PACK_HOT: case W_FLT_COMPT_PACK_HOT: return "pack outlet overheat";
    case W_STBY_BATTERY: case W_MAIN_BATTERY: case W_AUX_BATTERY: return "battery off its feeder or not charging";
    case W_DC_GEN1_HOT: case W_DC_GEN2_HOT: case W_AC_GEN1_HOT: case W_AC_GEN2_HOT: return "generator overheat";
    case W_DC_GEN1: case W_DC_GEN2: case W_AC_GEN1: case W_AC_GEN2: return "generator off line";
    case W_ROLL_SPLR_INBD_HYD: case W_ROLL_SPLR_OUTBD_HYD: return "no hydraulic pressure for that spoiler pair";
    case W_PUSHER_SYST_FAIL: return "stick pusher inoperative";
    case W_PARKING_BRAKE: return "parking brake set";
    case W_ELEVATOR_PRESS: return "low elevator actuator pressure";
    case W_L_TRU: case W_R_TRU: return "transformer-rectifier has no output";
    case W_WSHLD_CTRL: return "windshield heat controller failed";
    case W_WSHLD_HOT: return "windshield overheated";
    case W_PROP_DEICE: return "prop heater or timer fault";
    case W_RUD1_HYD: case W_RUD2_HYD: return "rudder actuator without pressure";
    case W_INBD_ANTI_SKID: case W_OUTBD_ANTI_SKID: return "anti-skid channel failed";
    case W_HYD3_PUMP: return "#3 DC pump failed";
    case W_DEICE_TIMER: return "boot sequence timer failed";
    case W_L_TRU_HOT: case W_R_TRU_HOT: return "TRU overheat";
    case W_HYD1_FLUID_HOT: case W_HYD2_FLUID_HOT: return "hydraulic fluid above 107 C";
    case W_ENG1_FADEC: case W_ENG2_FADEC: return "FADEC channel or ECU fault";
    case W_RUD_CTRL: return "rudder control degraded";
    case W_FLAP_DRIVE: return "flap drive fault";
    case W_FLAP_POWER: return "flap power lost";
    case W_LDG_GEAR_INOP: return "gear not locked down in time, or down selection inhibited";
    case W_WT_ON_WHEELS: return "weight-on-wheels disagreement";
    case W_EMER_LTS_DISARMED: return "emergency lights not armed";
    case W_INTERNAL_BAGG_DOOR: return "internal baggage door open";
    case W_SIDE_WDO_HOT: return "side window heater overheat";
    case W_DEICE_PRESS: return "boot air below 15 psi";
    case W_AVIONICS: return "IFC / display unit fault (ground only)";
    case W_FUEL_FLTR1_BYPASS: case W_FUEL_FLTR2_BYPASS: return "fuel filter bypassing";
    case W_TANK1_FUEL_LOW: case W_TANK2_FUEL_LOW: return SET.units_lb ? "tank below 287 lb" : "tank below 130 kg";
    case W_APU: return "APU failure or APU generator overheat";
    case W_NOSE_STEERING: return "steering fault or disagreement";
    case W_FUELING_ON: return "refuelling panel door open";
    case W_CABIN_PRESS: return "cabin altitude or differential out of limits";
    case W_CHECK_FIRE_DET: return "detection loop fault or test";
    case W_SMOKE: return "smoke in a baggage compartment or avionics bay";
    case W_TOUCHED_RUNWAY: return "tail or nose struck the runway";
    case W_ENG1_OIL_PRESS: case W_ENG2_OIL_PRESS: return "oil pressure below the minimum";
    case W_ENG1_FADEC_FAIL: case W_ENG2_FADEC_FAIL: return "both FADEC channels lost";
    case W_STBY_BAT_HOT: case W_AUX_BAT_HOT: case W_MAIN_BAT_HOT: return "battery above 65 C";
    case W_FUSELAGE_DOORS: return "a door is not closed and locked";
    default: return "";
  }
}
void page_cwp() {
  int nw = 0, nc = 0, na = 0;
  for (int i = 0; i < W_COUNT; i++) if (WS.on[i]) { if (kWarn[i].kind == WK_W) nw++; else if (kWarn[i].kind == WK_C) nc++; else na++; }
  box(X0, Y0, X1 - X0, Y1 - Y0, "CAUTION & WARNING PANEL  -  LIVE", nw ? K.red : nc ? K.amber : K.lime, fm("%d warnings  %d cautions  %d advisories", nw, nc, na));
  // the 7 x 14 panel
  const float gx = 30, gy = 188, cw = 72.5f, ch = 38;
  ui::rrect(gx - 6, gy - 6, CWP_COLS * cw + 12, CWP_ROWS * ch + 12, 8, K.black);
  for (int i = 0; i < W_COUNT; i++) {
    const WDef &d = kWarn[i];
    if (d.row < 0) continue;
    const float x = gx + d.col * cw, y = gy + d.row * ch;
    const bool lit = WS.on[i] && (!WS.flash[i] || std::fmod(t_now, 0.5) < 0.3);
    const Col c = d.kind == WK_W ? K.red : K.amber;
    ui::rrect(x + 2, y + 2, cw - 4, ch - 4, 4, lit ? c : ui::rgb(0x161A18));
    // legend in two lines when long
    const char *s = d.legend;
    const int n = (int)std::strlen(s);
    int cut = -1;
    if (n > 9) for (int k = n / 2, j = 0; j < n / 2; j++) { if (s[k + j] == ' ') { cut = k + j; break; } if (k - j > 0 && s[k - j] == ' ') { cut = k - j; break; } }
    const Col tc = lit ? K.black : ui::rgb(0x3A403C);
    if (cut > 0) {
      T(x + cw / 2, y + 17, fm("%.*s", cut, s), 10, tc, ui::C, true);
      T(x + cw / 2, y + 31, s + cut + 1, 10, tc, ui::C, true);
    } else T(x + cw / 2, y + 25, s, 10, tc, ui::C, true);
  }
  lamp(gx, 470, 200, 34, "MASTER WARNING", S.wa.master_warn, K.red, 15);
  lamp(gx + 210, 470, 200, 34, "MASTER CAUTION", S.wa.master_caution, K.amber, 15);
  lamp(gx + 420, 470, 120, 34, "TEST", WS.test_caut || WS.test_advsy, K.cyan, 15);
  T(gx + 560, 493, WS.live ? "CWP powered" : "CWP not powered / self test", 16, WS.live ? K.dim : K.amber);
  // active list with reasons: two columns, warnings first, then cautions, then advisories; wheel scrolls
  static int first = 0;
  ui::rrect(30, 516, 1020, 476, 10, K.panel2);
  int total = 0;
  for (int i = 0; i < W_COUNT; i++) total += WS.on[i];
  first -= ui::wheel(30, 516, 1020, 476) * 2;
  const int per = 20;
  if (first > total - per) first = total - per;
  if (first < 0) first = 0;
  T(44, 546, "ACTIVE ITEMS AND WHY", 18, K.lime, ui::L, true);
  if (total > per) T(1036, 546, fm("%d - %d of %d (scroll)", first + 1, first + per < total ? first + per : total, total), 15, K.dim, ui::R);
  int idx = 0, shown = 0;
  for (int pass = 0; pass < 3; pass++)
    for (int i = 0; i < W_COUNT; i++) {
      if (!WS.on[i] || kWarn[i].kind != pass) continue;
      if (idx++ < first || shown >= per) continue;
      const float x = 44 + (shown / 10) * 500, y = 582 + (shown % 10) * 40;
      const Col c = pass == WK_W ? K.red : pass == WK_C ? K.amber : K.cyan;
      chip(x, y - 17, pass == WK_W ? "W" : pass == WK_C ? "C" : "A", c, true, 12);
      T(x + 36, y, kWarn[i].legend, 15, K.txt, ui::L, true);
      T(x + 36, y + 17, reason(i)[0] ? reason(i) : "advisory / status message", 13, K.dim);
      shown++;
    }
  if (!total) T(44, 590, "Nothing active.", 17, K.dim);

  key("Warnings", fm("%d", nw), nw ? K.red : K.dim);
  key("Cautions", fm("%d", nc), nc ? K.amber : K.dim);
  key("Advisories", fm("%d", na), K.txt);
  say(0, "Red legends are warnings (MASTER WARNING, flashing until acknowledged), amber are cautions (MASTER CAUTION). Each legend comes from the system that owns the condition; the list below the panel names the cause.");
  if (!WS.live) say(2, "The caution and warning panel is unpowered or running its 2 s power-up test.");
  if (WS.test_caut || WS.test_advsy) say(0, "Lamp test running: every legend should be lit.");
  for (int i = 0, n = 0; i < W_COUNT && n < 6; i++)
    if (WS.on[i] && kWarn[i].kind == WK_W) { say(3, "%s: %s.", kWarn[i].legend, reason(i)[0] ? reason(i) : "warning active"); n++; }
  if (nc) {
    char b[220] = ""; int n = 0;
    for (int i = 0; i < W_COUNT && n < 6; i++)
      if (WS.on[i] && kWarn[i].kind == WK_C && kWarn[i].row >= 0) { std::snprintf(b + std::strlen(b), sizeof b - std::strlen(b), "%s%s", n ? ", " : "", kWarn[i].legend); n++; }
    say(2, "%d caution%s active%s%s%s. The causes are listed under the panel.", nc, nc > 1 ? "s" : "", n ? ", e.g. " : "", b, nc > n ? " and more" : "");
  }
  if (!nw && !nc) say(1, "No warning or caution active.");
}

}  // namespace st
}  // namespace efb
}  // namespace dh8d
