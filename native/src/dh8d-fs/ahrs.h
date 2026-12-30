#pragma once
#include "dh8d.h"

namespace dh8d {

struct AhrsUnit {
  bool up;            // unit has power
  bool panel;         // control panel has power
  bool dg;            // directional gyro mode: heading of the free gyro, corrected by hand with the slew keys
  bool flux_fail;     // flux valve failed (SLAVE window red)
  bool basic;
  bool no_att;        // re-alignment running or spoiled: no attitude, altitude and vertical speed data yet
  bool spoiled;       // moved or manoeuvred during the alignment: it has to be started again with the ALIGN key
  bool no_hdg;        // no heading data: as no_att, or flux valve failed and not in DG mode
  double err[3];      // error of the modes added to pitch / bank / heading, deg
};
extern AhrsUnit AH[2];

}  // namespace dh8d
