// Covers of a parked aircraft (walkaround.cpp): plugs of the engine intakes with the ties of the propellers, sleeves of the pitot probes, covers of the stall vanes, each with a REMOVE BEFORE FLIGHT streamer.
#pragma once

namespace dh8d {
namespace walk {
enum { INT_L, INT_R, PIT_L, PIT_R, AOA_L, AOA_R, N };
const char *name(int i);
bool on(int i);
int fitted();                        // how many are fitted
const char *set(int i, bool fit);    // nullptr = done, otherwise why not
const char *set_all(bool fit);
const char *get_out();               // the pilot leaves the seat and stands beside the aircraft (MSFS 2024); nullptr = done
void cold_covers(bool yes);          // covers and ties of the Cold & dark state; an aircraft that stands cold and dark now follows at once
void clear();                        // all off at once: the aircraft is put into another state
inline bool engine(int e) { return on(e ? INT_R : INT_L); }   // no air through the engine: no light-up; the propeller is tied and stands still
inline bool pitot(int k) { return k < 2 && on(k ? PIT_R : PIT_L); }
inline bool vane(int k) { return on(k ? AOA_R : AOA_L); }
}  // namespace walk
}  // namespace dh8d
