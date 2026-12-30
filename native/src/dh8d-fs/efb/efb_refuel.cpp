// Tablet page Ground Services > Refuel panel: the refuel / defuel panel of the right nacelle with its indicator, lights and switches, the fuel truck,
// gravity filling and the magnetic dipsticks. Logic: ../refuel.cpp. Spring loaded switches act as long as they are held.
#include <cmath>
#include <cstdio>
#include <cstring>
#include "efb.h"
#include "../coldsoak.h"
#include "../rec.h"
#include "../refuel.h"
#include "../sys.h"

namespace dh8d {
namespace efb {
using namespace ui;

static const Col PLATE = {0.20f, 0.21f, 0.22f, 1}, EDGE = {0.33f, 0.34f, 0.35f, 1}, INK = {0.90f, 0.90f, 0.88f, 1}, HOLE = {0.05f, 0.05f, 0.05f, 1},
                 LCD = {0.55f, 0.90f, 0.62f, 1}, AMB = {1.0f, 0.62f, 0.08f, 1}, WHT = {0.97f, 0.97f, 0.94f, 1}, OFFL = {0.13f, 0.13f, 0.13f, 1};

static void lamp_(float x, float y, const char *a, const char *b, bool on, Col c) {   // round light, legend in two lines above it
  text(x, y - 48, a, 16, INK, C, true); text(x, y - 30, b, 16, INK, C, true);
  circle(x, y, 21, EDGE); circle(x, y, 17, on ? c : OFFL); if (on) circle(x, y, 9, WHT);
}
static void screw(float x, float y) { circle(x, y, 8, EDGE); line(x - 5, y - 3, x + 5, y + 3, PLATE, 2.5f); }
// spring loaded or fixed position of a toggle switch: an area of the panel; k = key of the panel that acts as long as the area is held
static bool spot(float x, float y, float w, float h, const char *tag, int k = -1) {
  const bool down = k >= 0 && pressing(x, y, w, h), t = hit(x, y, w, h, tag);
  if (k >= 0 && t) rfl_key(k, true); else if (down) rfl_key(k, false);
  return t || down;
}
static void bat(float x, float y, int pos) {                     // toggle: nut, collar and lever; pos 1 up, 0 middle, -1 down
  circle(x, y, 23, EDGE); circle(x, y, 17, HOLE); line(x, y, x, y - pos * 34.f, INK, 13); circle(x, y - pos * 34.f, 10, WHT);
}

void draw_refuel() {
  const Pal &p = P(); Refuel &r = RFL; const bool gnd = stopped_on_ground(); char b[128];
  // ---- the panel
  rrect(24, 80, 960, 530, 8, PLATE); rframe(24, 80, 960, 530, 8, EDGE, 3);
  for (int i = 0; i < 4; i++) { screw(145 + i * 240.f, 98); screw(145 + i * 240.f, 592); if (i < 3) { screw(44, 170 + i * 175.f); screw(964, 170 + i * 175.f); } }
  // indicator with its two switches
  rframe(88, 170, 272, 300, 14, EDGE, 3); text(224, 200, "FUEL QTY", 18, INK, C, true);
  rrect(166, 212, 184, 124, 5, HOLE); static const char *const WN[3] = {"TANK 1", "TANK 2", "PRESEL"};
  for (int i = 0; i < 3; i++) text(160, 247 + i * 38.f, WN[i], 15, INK, R, true);
  if (r.txt[0][0] == '#' || r.txt[0][0] == '%') {                // display test: checkerboard and the opposite one
    for (int i = 0; i < 12; i++) for (int k = 0; k < 8; k++) if (((i + k) & 1) == (r.txt[0][0] == '%')) rect(170 + i * 14.6f, 216 + k * 14.5f, 14.6f, 14.5f, LCD);
  } else {
    for (int i = 0; i < 3; i++) mono(296, 250 + i * 38.f, r.txt[i], 33, LCD, R);
    if (r.txt[2][0]) mono(344, 326, wunit()[0] == 'l' ? "LB" : "KG", 20, LCD, R);
  }
  rframe(98, 348, 252, 112, 12, EDGE, 2); const bool ts = r.on;
  { const bool a = spot(102, 350, 118, 54, "rfl:test", RK_TEST), c = spot(102, 406, 118, 54, "rfl:reset", RK_RESET), d = spot(228, 350, 118, 54, "rfl:incr", RK_INCR), e = spot(228, 406, 118, 54, "rfl:decr", RK_DECR);
    text(161, 368, "TEST", 16, INK, C, true); text(161, 455, "RESET", 16, INK, C, true); text(287, 368, "INCR", 16, INK, C, true); text(287, 455, "DECR", 16, INK, C, true);
    circle(161, 405, 23, EDGE); circle(161, 405 - (a ? 12.f : c ? -12.f : 0), 11, INK); circle(287, 405, 23, EDGE); circle(287, 405 - (d ? 12.f : e ? -12.f : 0), 11, INK); (void)ts; }
  circle(118, 528, 21, HOLE); circle(118, 528, 21, EDGE, false, 5); text(152, 522, "GROUND CREW", 15, INK, L, true); text(152, 541, "JACK", 15, INK, L, true);
  // lights
  lamp_(504, 192, "MASTER VALVE", "CLOSED", r.mv_closed, AMB);
  lamp_(701, 192, "DUMP VALVE OPEN", "TANK 1", r.dump[0], AMB); lamp_(872, 192, "DUMP VALVE OPEN", "TANK 2", r.dump[1], AMB);
  lamp_(701, 322, "REFUEL SHUTOFF", "TANK 1", r.shut[0], WHT); lamp_(872, 322, "REFUEL SHUTOFF", "TANK 2", r.shut[1], WHT);
  // selector
  { static const struct { int s; const char *a, *b; float x, y, w, h; } PZ[5] = {{RS_REFUEL, "REFUEL", nullptr, 366, 376, 82, 56}, {RS_PRE_REFUEL, "PRESELECT", "REFUEL", 366, 300, 104, 62},
      {RS_OFF, "OFF", nullptr, 474, 268, 60, 62}, {RS_PRE_DEFUEL, "PRESELECT", "DEFUEL", 538, 300, 104, 62}, {RS_DEFUEL, "DEFUEL", nullptr, 560, 376, 82, 56}};
    const float cx = 504, cy = 404, a = (-90 + r.sel * 45) * 3.14159265f / 180, ux = std::cos(a), uy = std::sin(a);
    for (int k = 0; k < 5; k++) {
      const float aa = (-90 + PZ[k].s * 45) * 3.14159265f / 180; line(cx + 46 * std::cos(aa), cy + 46 * std::sin(aa), cx + 56 * std::cos(aa), cy + 56 * std::sin(aa), INK, 3);
      const float x = PZ[k].x, y = PZ[k].y, w = PZ[k].w, h = PZ[k].h;
      if (PZ[k].b) { text(x + w / 2, y + 28, PZ[k].a, 15, INK, C, true); text(x + w / 2, y + 46, PZ[k].b, 15, INK, C, true); } else text(x + w / 2, y + h / 2 + 6, PZ[k].a, 15, INK, C, true);
      char tag[24]; std::snprintf(tag, sizeof tag, "rfl:sel:%d", PZ[k].s); if (hit(x, y, w, h, tag)) r.sel = PZ[k].s;
    }
    circle(cx, cy, 40, HOLE); line(cx - ux * 58, cy - uy * 58, cx + ux * 30, cy + uy * 30, EDGE, 30); line(cx + ux * 6, cy + uy * 6, cx + ux * 38, cy + uy * 38, WHT, 5); }
  // valve switches
  for (int i = 0; i < 2; i++) {
    const float x = i ? 872 : 701; char tag[24]; std::snprintf(tag, sizeof tag, "rfl:%d:PRECHECK", i + 1);
    const bool pc = spot(x - 58, 368, 104, 66, tag, RK_PRE1 + i); std::snprintf(tag, sizeof tag, "rfl:%d:OPEN", i + 1); if (hit(x - 58, 436, 104, 48, tag)) r.sw[i] = 1;
    std::snprintf(tag, sizeof tag, "rfl:%d:CLOSE", i + 1); if (hit(x - 58, 486, 104, 66, tag)) r.sw[i] = 0;
    bat(x, 460, pc || r.sw[i] == 2 ? 1 : r.sw[i] == 1 ? 0 : -1);
    if (i) text(x + 34, 466, "TANK 2", 15, INK, L, true); else text(x - 34, 466, "TANK 1", 15, INK, R, true);
  }
  { const float y[3] = {404, 465, 531}; static const char *const SN[3] = {"PRECHECK", "OPEN", "CLOSE"};
    for (int k = 0; k < 3; k++) { text(786, y[k], SN[k], 15, INK, C, true); const float hw = k ? 32 : 46; line(735, y[k] - 5, 786 - hw, y[k] - 5, INK, 2); line(786 + hw, y[k] - 5, 838, y[k] - 5, INK, 2); } }
  // what goes on, in words
  const double f = r.flow[0] + r.flow[1]; const char *s; Col sc = p.text;
  if (r.spill[0] || r.spill[1]) { s = r.spill[0] ? r.spill[1] ? "Fuel runs out of the vents of both wings: stop" : "Fuel runs out of the vent of the left wing: stop" : "Fuel runs out of the vent of the right wing: stop"; sc = p.bad; }
  else if (r.door && !r.pwr) s = "No DC power at the panel";
  else if (!r.on) s = r.door ? "Selector at OFF: master valve closed" : "";
  else if (r.test_t >= 0) s = "Display test";
  else if (r.wait > 0) { std::snprintf(b, sizeof b, "Starts in %.0f s", std::ceil(r.wait)); s = b; }
  else if (std::fabs(f) > 0.05) { std::snprintf(b, sizeof b, "%s %s a minute", f > 0 ? "Into the tanks:" : "Out of the tanks:", wfmt(std::fabs(f) * 60)); s = b; }
  else if (!r.hose) s = "Couple the hose of the truck";
  else if (r.sel < 0 && r.psi < 20) s = "Pressure too low: the valves need 20 psi";
  else if (r.sel == RS_PRE_REFUEL || r.sel == RS_PRE_DEFUEL) s = r.run ? "Waiting: valve switches at CLOSE, or tank full" : "Set the total with INCR or DECR";
  else s = "Valves shut";
  card(24, 626, 960, 378, "What is going on");
  text(48, 712, *s ? s : "Panel closed", 28, sc, L, true);
  static const char *const TN[2] = {"Tank 1", "Tank 2"};
  for (int i = 0; i < 2; i++) {
    const float x = 48 + i * 464.f; const double kg = S.fu.tank_kg[i]; std::snprintf(b, sizeof b, "%s   %s", TN[i], wfmt(kg)); text(x, 768, b, 23, p.text);
    rrect(x, 782, 448, 24, 5, p.line); rrect(x + 3, 785, (float)std::fmax(6, 442 * clamp(kg / 2659, 0, 1)), 18, 3, p.accent);
  }
  std::snprintf(b, sizeof b, "Total %s", wfmt(S.fu.tank_kg[0] + S.fu.tank_kg[1])); text(48, 850, b, 23, p.text, L, true);
  text(48, 896, "Preselect: turn the selector, set the total with INCR or DECR, wait 4 s. It stops by itself.", 20, p.sub);
  text(48, 926, "By hand: REFUEL or DEFUEL runs until CLOSE, OFF or a full tank.", 20, p.sub);
  text(48, 956, "PRECHECK, INCR / DECR and TEST / RESET spring back: hold them.", 20, p.sub);
  text(48, 986, "The panel is below the rear end of the right nacelle, behind a flush door.", 20, p.sub);
  if (!r.door) {
    rrect(24, 80, 960, 530, 8, Col{0.42f, 0.43f, 0.44f, 0.80f}); rrect(264, 281, 480, 128, 16, Col{0.10f, 0.12f, 0.11f, 0.96f});
    text(504, 333, "Access door closed", 32, WHT, C, true); text(504, 373, "tap to open", 24, Col{0.75f, 0.76f, 0.72f, 1}, C);
    if (hit(24, 80, 960, 530, "rfl:door:cover")) { if (gnd) r.door = true; else toast(T_WARN, "Refuelling only on the ground, stopped"); }
  }

  // ---- door and truck
  card(1008, 80, 504, 330, "Door and fuel truck");
  if (button_t(1032, 136, 222, 56, r.door ? "Close the door" : "Open the door", "rfl:door", r.door ? B_ON : B_NORMAL, gnd || r.door, 23)) { r.door = !r.door; if (!r.door) { r.hose = false; r.sel = RS_OFF; } }
  if (button_t(1266, 136, 222, 56, r.hose ? "Hose off" : "Couple hose", "rfl:hose", r.hose ? B_ON : B_NORMAL, r.door && gnd, 23)) r.hose = !r.hose;
  int d = 0; std::snprintf(b, sizeof b, "%.0f psi", r.psi);
  if (stepper(1032, 206, 456, "Pressure", b, &d)) r.psi = clamp(r.psi + 5 * (d > 0 ? 1 : -1), 0, 80);
  text(1032, 300, r.psi > 50 ? "Over the limit of 50 psi" : r.psi < 20 ? "Below 20 psi the valves do not work" : "20 to 50 psi", 21, r.psi > 50 || r.psi < 20 ? p.warn : p.sub, L, r.psi > 50);
  text(1032, 334, "Door open = FUELING ON in the flight deck", 20, p.sub);
  if (button_t(1032, 348, 456, 48, "All done: hose off, door closed", "rfl:done", B_ACCENT, r.door || r.hose || r.grav, 22)) rfl_close();

  // ---- gravity filling
  card(1008, 426, 504, 226, "Gravity filling");
  for (int i = 0; i < 2; i++) {
    char tag[16]; std::snprintf(tag, sizeof tag, "rfl:grav:%d", i + 1);
    if (button_t(1032.f + i * 234, 482, 222, 56, i ? "Right wing" : "Left wing", tag, r.grav & (1 << i) ? B_ON : B_NORMAL, gnd, 23)) r.grav ^= 1 << i;
  }
  text(1032, 574, r.grav ? "Filler cap open, nozzle in: fuel flows" : "Filler cap on top of each wing", 21, r.grav ? p.warn : p.sub, L, r.grav != 0);
  text(1032, 604, S.en.apu_run ? "APU running: not allowed, switch it off" : "Not with the APU running. No automatic stop.", 20, S.en.apu_run ? p.bad : p.sub, L, S.en.apu_run);

  // ---- dipsticks
  static int dip[2] = {-9, -9}; static bool litres = true;
  card(1008, 668, 504, 336, "Magnetic dipsticks");
  if (button_t(1378, 680, 110, 40, litres ? "litres" : "US gal", "rfl:dip:unit", B_NORMAL, true, 20)) litres = !litres;
  for (int i = 0; i < 2; i++) {
    const float y = 736 + i * 104.f; char tag[16]; std::snprintf(tag, sizeof tag, "rfl:dip:%d", i + 1);
    if (button_t(1032, y, 222, 56, i ? "Drop right" : "Drop left", tag, B_NORMAL, gnd, 23)) { dip[i] = 1; }
    if (dip[i] != -9 && !gnd) dip[i] = -9;
    const int v = dip[i] == -9 ? -9 : rfl_dip(i, litres);
    if (v == -9) std::snprintf(b, sizeof b, "stowed"); else if (v == -2) std::snprintf(b, sizeof b, "FULL"); else if (v == -1) std::snprintf(b, sizeof b, "EMPTY"); else std::snprintf(b, sizeof b, litres ? "%d l" : "%d US gal", v);
    text(1488, y + 40, b, 30, v == -9 ? p.sub : p.text, R, true);
    if (v == -2 || v == -1) text(1032, y + 84, v == -2 ? (litres ? "more than 2700 l" : "more than 700 US gal") : (litres ? "less than 400 l" : "less than 100 US gal"), 20, p.sub);
    else if (v > 0) { std::snprintf(b, sizeof b, "about %s", wfmt((litres ? v / 3.78541 : v) * 3.039)); text(1032, y + 84, b, 20, p.sub); }
  }
  if (dip[0] != -9 || dip[1] != -9) { if (button_t(1032, 948, 456, 44, "Push the sticks up again", "rfl:dip:up", B_GHOST, true, 21)) dip[0] = dip[1] = -9; }
  else text(1032, 976, "One below each tank, no electric power needed.", 20, p.sub);
}

void refuel_notes() {
  static int said = 0; int now_ = 0; const Refuel &r = RFL; const bool flow = std::fabs(r.flow[0]) + std::fabs(r.flow[1]) > 0.05 || refueling();
  if (r.grav && S.en.apu_run) now_ |= 1;
  if (flow && (WXR.state == 3 || WXR.state == 4)) now_ |= 2;
  if (r.spill[0] || r.spill[1]) now_ |= 4;
  if (r.hose && r.psi > 50) now_ |= 8;
  const int n = now_ & ~said; said = now_;
  if (n & 1) toast(T_WARN, "Gravity filling with the APU running: switch the APU off");
  if (n & 2) toast(T_WARN, "Weather radar on while refuelling: set it to SBY or OFF");
  if (n & 4) toast(T_WARN, "Fuel runs out of the wing vent: tank full");
  if (n & 8) toast(T_WARN, "Refuel pressure above 50 psi");
  static bool cold = false; const bool c = cold_left() > 0 && S.el.dc_any();
  if (c && !cold) toast(T_INFO, "Cold night: the displays need about %.0f s to warm up", cold_left());
  cold = c;
  static double h = 0; if (h > 0 && CSK.heat <= 0 && S.on_ground) toast(T_OK, "Aircraft preheated"); h = CSK.heat;
}

}  // namespace efb
}  // namespace dh8d
