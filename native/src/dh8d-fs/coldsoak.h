// Aircraft parked in the cold: warm-up of the displays, radio units, standby VHF panel and FMS, and the APU that has to be preheated (coldsoak.cpp).
#pragma once
namespace dh8d {
enum ColdUnit { CU_PFD1, CU_PFD2, CU_MFD1, CU_MFD2, CU_ED, CU_ARCDU1, CU_ARCDU2, CU_SCOM, CU_FMS1, CU_FMS2, CU_N };
struct ColdSoak {
  double h_du, h_apu;      // hours in the cold: dark aircraft below -15 C, APU off below -35 C
  double left[CU_N];       // s of warm-up a unit still needs; counts down while it has power
  double heat;             // ground heater: s left, 0 = not connected
  bool apu;                // no start before preheating
};
extern ColdSoak CSK;
void cold_update();                          // once per frame, before the power map of the displays is used (dispmsg.cpp)
inline bool cold_dark(int u) { return CSK.left[u] > 0; }
double cold_left();                          // longest warm-up of a unit that has power, s
void cold_clear();                           // warm aircraft (heater finished, aircraft state from the tablet)
void cold_heat(bool on);                     // ground heater connected / taken away
}  // namespace dh8d
