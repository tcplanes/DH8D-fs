#pragma once
#include "gfx.h"

namespace dh8 {
namespace wx_disp {

// scan sector to each side of the nose (deg); the ND draws its dashed sweep-limit lines from the same two numbers
const double SCAN_HALF = 45, SCAN_HALF_SECT = 30;

struct In {
  double lat = 0, lon = 0, alt_ft = 0, hdg_true = 0, pitch = 0, bank = 0;   // pitch + up, bank + right wing down (deg)
  double range_nm = 40;
  int mode = 3;            // 3 WX, 4 MAP, 5 TST
  bool sect = false, stab = true;
  double tilt = 0;         // deg, + up
  double gain = 1;         // linear receiver gain (1 = calibrated)
  double now = 0;
  int src = 0;             // data texture (mapview::wxr), 0 = none (rain not shown)
  double src_range_nm = 0; // data texture: apex at its centre, src_range = half its height
};
void frame(int s, const In &in);
// draw unit s: aircraft symbol at (cx, cy), radius R panel units (ARC, heading up), y-up panel space
// bright = the WX/TERR BRT knob (1 = full); bg = the shade of the display without radar: "no rain" has exactly this shade
void draw(int s, float cx, float cy, float R, float bright = 1, g::Col bg = {0, 0, 0, 1});
void kill(NVGcontext *vg);
void reset(int s);
int ground_level(double p_db);
double sweep_angle(int s);   // current antenna azimuth (deg, + right), for tests

}  // namespace wx_disp
}  // namespace dh8
