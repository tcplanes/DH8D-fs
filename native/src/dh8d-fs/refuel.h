// Refuel / defuel panel below the rear end of the right nacelle, fuel truck, gravity filling and magnetic dipsticks (refuel.cpp).
#pragma once
namespace dh8d {
enum RflSel { RS_REFUEL = -2, RS_PRE_REFUEL = -1, RS_OFF = 0, RS_PRE_DEFUEL = 1, RS_DEFUEL = 2 };   // left to right on the panel
struct Refuel {
  // set from outside (tablet, L:vars)
  bool door = false, hose = false;      // access door open; hose of the truck coupled
  int sel = 0;                          // RflSel
  int sw[2] = {1, 1};                   // 0 CLOSE, 1 OPEN, 2 PRECHECK (springs back)
  double psi = 50;                      // pressure of the truck
  int grav = 0;                         // gravity filling: bit 1 tank 1, bit 2 tank 2 (filler caps open)
  // state
  bool pwr = false, on = false;         // DC at the panel; indicator and controls live (selector not at OFF)
  double presel = 0;                    // in the unit of the indicator
  bool run = false, armed = false;      // preselected operation running; a new amount was set after power on, RESET or the last one
  double wait = -1, abort_t = 0, test_t = -1;   // s until it starts; ABORT shown; display test 0 .. 6 s
  double lvl[2] = {0, 0};               // level control valve 0 shut .. 1 open
  bool master = false, shut[2] = {true, true}, dump[2] = {false, false}, mv_closed = false;   // master valve; lights REFUEL SHUTOFF, DUMP VALVE OPEN, MASTER VALVE CLOSED
  double flow[2] = {0, 0};              // kg/s into the tank, - = out
  bool spill[2] = {false, false};       // runs out of the vents of that wing
  bool pump[2] = {false, false};        // the tank pump helps defuelling (fuel.cpp runs it)
  char txt[3][8] = {"", "", ""};        // indicator windows TANK 1, TANK 2, PRESEL; "#" = checkerboard, "%" = the opposite one
};
extern Refuel RFL;
enum RflKey { RK_INCR, RK_DECR, RK_TEST, RK_RESET, RK_PRE1, RK_PRE2 };
void rfl_key(int k, bool tap);          // a spring loaded switch of the panel: tap = pushed now, false = still held
void rfl_close();                       // selector OFF, hose off, door and filler caps closed
int rfl_dip(int tank, bool litres);     // reading of the dipstick: quantity, -1 = EMPTY (below the scale), -2 = FULL (above it)
void fuel_add(int i, double kg);        // fuel.cpp: into tank 0 / 1, never over the full tank
}  // namespace dh8d
