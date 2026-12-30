// Alternate landing gear extension: ceiling and floor compartments, pull handles, hand pump. gear_alt.cpp
#pragma once
namespace dh8d {
struct GearAlt {
  bool split = true;                       // false (L:DH8D_GEAR_ALT_SPLIT = 0): one handle releases all three legs
  bool cdoor = false, fdoor = false;       // compartment door fully open: ceiling (bypass valve open), floor (hand pump selector valve open)
  bool doors_m = false, legs_m = false;    // main gear: door hooks / up-locks pulled free, until the system is reset
  bool doors_n = false, legs_n = false;    // nose gear, the same
  bool stowed = true;                      // both handles in their stowage
  bool handle = false, stiff = false;      // pump handle in its socket; the lever does not go down any more
  int strokes = 0;                         // pump strokes that moved the main gear
};
extern GearAlt GA;
constexpr int kAltStrokes = 6;             // strokes that push the main gear from its free-fall end into the down-locks (estimate)
void gear_alt_step(double t, bool mains_free, bool mains_locked);
void gear_alt_reset();                     // hooks and up-locks can catch again
int gear_alt_bits();                       // panel state: 1 main doors, 2 main legs, 4 nose doors, 8 nose leg
void gear_alt_restore(int bits);
}  // namespace dh8d
