#pragma once
#include "gfx.h"

namespace dh8 {
namespace terr_disp {

enum Cls { C_NONE = 0, C_G16, C_G50, C_GSOL, C_Y25, C_Y50, C_R50, C_YSOL, C_RSOL, C_M16, C_C16, C_TMAG, C_TBLU, C_COUNT };

struct In {
  double lat = 0, lon = 0;      // aircraft position
  double alt_ft = 0;            // aircraft altitude ft MSL (geometric)
  double vs_fpm = 0, gs_kt = 0, trk_true = 0;
  double up_true = 0;           // direction of the display's up, deg true (ARC: true heading; FULL: magnetic north)
  double range_nm = 10;
  bool arc = true;
  double arc_half_deg = 45;
  bool gear_down = false;
  int alert = 0;                // 0 none, 1 terrain caution, 2 terrain warning
  double alert_x = 0;           // distance ahead of the conflict, NM (0 = unknown)
  bool test = false;
  bool peaks = true;            // Peaks display enabled (program pin)
  double rwy_elev_ft = -1e9;    // nearest runway elevation (-1e9 = unknown: no runway floor)
  double now = 0;               // s
};
struct Out {
  int img = 0;
  float ex0 = -1, ex1 = 1, ey0 = -1, ey1 = 1;
  bool peaks_on = false;        // elevation bands in use (well above all terrain in view)
  int hi_100ft = 0, lo_100ft = 0;
  Cls hi_cls = C_NONE, lo_cls = C_NONE;   // band colour of each number
  bool hi_valid = false, lo_valid = false;
};

struct Bands { double ref_ft, low_ft, rwy_ft; bool pk_on; double pk_top, pk_s; bool pk_en; };
Cls classify(const Bands &b, double elev_ft, bool water, bool nodata);
// cell look of class c: tint (whole cell), dot colour, dot size (0 small, 1 medium, 2 large), solid (one colour, no dot)
struct Style { unsigned char tint[3], dot[3]; unsigned char size; bool solid; };
const Style &style(Cls c);
struct ArcShape { float xs, yc, xb; };
ArcShape arc_shape(double half_deg);

Out frame(int s, const In &in);
void draw(const Out &o, float cx, float cy, float R, float alpha = 1);
void kill(NVGcontext *vg);
void reset(int s);

}  // namespace terr_disp
}  // namespace dh8
