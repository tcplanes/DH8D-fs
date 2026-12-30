#pragma once
#include "gfx.h"

namespace dh8 {
namespace mapview {

struct WxCfg {
  double range_nm = 40;   // display range (rain is rendered out to 250 km at most)
  double tilt_deg = 0;    // antenna tilt, + up
  double gain = 1;        // 1 = calibrated; > 1 lowers the rain-rate thresholds
  bool stab = true;       // pitch / bank stabilisation
  float cone_deg = 120;   // scan sector
  bool map_mode = false;  // ground-map palette
};
// terrain, 2D ALTITUDE mode relative to the aircraft (EGPWS colours), north up, aircraft at the centre of a square
// texture, radius = half the texture width
struct TerrCfg {
  double range_nm = 40;
  double acf_ft = -1e9;   // aircraft altitude ft MSL; -1e9 = read PLANE ALTITUDE here (bands are absolute, centred on it)
};

int wxr(const WxCfg &c, int unit = 0);
int terr(const TerrCfg &c);
void end_frame(int slot, NVGcontext *vg);     // hides the views no screen asked for this frame (they cost GPU while visible)
unsigned watch(bool on);
void keep(unsigned views);
void kill_slot(int slot, NVGcontext *vg);     // the gauge context is going away: delete its views

void draw(int id, float cx, float cy, float w, float h, float rot_deg, g::Col c = g::WHITE);

}  // namespace mapview
}  // namespace dh8
