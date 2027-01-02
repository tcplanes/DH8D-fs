#pragma once
#include <cstdint>
#include "fms_view.h"

namespace dh8 {
namespace avx {

// ================================ TCAS ==========================
struct TcasTarget {
  double x, y, z;            // [1] right (m), [2] forward (m), [3] altitude (target elevation, m)
  double mark;               // [4] threat level (sim/cockpit2/tcas/targets/threat), 0 = hide
  double rate;               // [5] -1 descending / 0 / +1 climbing
  char text[12];             // [6] altitude label
  bool threat;               // [7]
};
struct TcasGauge {
  bool tcas_power, vvi_power;
  double brightness;         // (vsi_brt ^ 0.8) * vvi_power; the night overlay alpha is 1 - brightness
  double vvi_ang_act;        // needle angle, deg
  double vvi_ms;
  int mode_show;             // min(2 + 2 * (1 - tcas_fail), mode_set)
  int range_show, level, ra_mode, ta_select;
  char fl_text[12];          // fl_text_draw
};
struct TcasScreen {
  TcasTarget targets[20];
  TcasGauge gau[2];
  bool so72_code_pwr;
  char so72_code_show[8];    // "d1d2d3d4"
};
const TcasScreen &tcas_screen();

namespace fms { int msg_picture(int unit, int &cat, int &cols, int &rows); void msg_picture_seen(int unit); void msg_picture_off(int unit); }   // MSG pressed again and again (fms_pages.cpp)
const fms::View &fms_cdu_view(int unit);
int fms_cdu_serial(int unit);   // ++ when the view content changed (GFX may skip identical frames)

struct MfdNavaid { char id[8]; double lat, lon, d, freq; };   // d = NM from the aircraft (sorted ascending)
enum { MFD_TNX = 48, MFD_TNY = 36, MFD_TC = 16 };              // terrain cells (16 px, row 0 = bottom, as the y)
struct MfdLeg { int k; int p0, n; };                         // route leg ending at FPL item k (1-based): pts[p0 .. p0+n) lat/lon pairs
enum { MFD_MAX_LEGS = 160, MFD_MAX_PTS = 6000 };
struct MfdScreen {
  bool fms_ok;                       // mfd_fms_ok(): FMS data on the ARINC bus (else red crosses)
  int range_nm;                      // MFD_RANGES[D_mfd_range]
  // navaids (nm_refresh, every 2 s or on a range / page change): max 45 APT, 40 VOR, 40 NDB
  int n_apt, n_vor, n_ndb; MfdNavaid apt[45], vor[40], ndb[40];
  int nav_serial;
  // terrain (EGPWS buckets, rwy_elev suppression applied): 0 none, 1 green sparse, 2 green dense,
  // 3 yellow sparse, 4 yellow dense, 5 red, 7 water (never: the MSFS probe has no wet flag). i = row * MFD_TNX + col.
  uint8_t terr[MFD_TNX * MFD_TNY];
  bool terr_valid; double terr_hi_ft, terr_lo_ft;   // TR.hi / TR.lo (NaN when no cell)
  // PLAN page centre waypoint (MFD.plan_k, 1-based FPL index, 0 = nil -> TO waypoint)
  int plan_k;
  // route geometry (route_legs_cached, 1 s / on change): fly-by arcs, LNAV turn at the FROM fix, RF arcs
  int n_legs; MfdLeg legs[MFD_MAX_LEGS]; int n_pts; double pts[MFD_MAX_PTS * 2];
  bool has_to_entry; double to_entry[2];
  int route_serial;
  struct Df { char lab[8], val[16], unit[4], extra[8]; } df[8];
  double isa_dev;
};
const MfdScreen &mfd_screen();

struct FmsScreen {
  const fms::View *cdu[2];
  int cdu_serial[2];
  const MfdScreen *mfd;
  int mfd_src;
  int nav_src;
};
const FmsScreen &fms_screen();

}  // namespace avx
}  // namespace dh8
