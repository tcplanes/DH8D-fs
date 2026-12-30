#pragma once

namespace dh8d {

enum NavKind : int { NK_NONE = 0, NK_VOR = 1, NK_LOC = 2, NK_FMS = 3 };
struct NavSrc {
  int kind;            // NavKind of the received signal (VOR/ILS receiver tuned to a LOC -> NK_LOC)
  int rx;              // 0 / 1 = VOR/ILS receiver 1 / 2, 2 / 3 = FMS 1 / 2
  bool valid;          // signal received (VOR / LOC flag out of view, FMS LNAV valid)
  double dev;          // lateral deviation, -1..+1 of full scale, + = needle right (course lies to the right)
  double crs;          // selected course (VOR/LOC: CRS knob, FMS: desired track), deg magnetic
  int tofrom;          // 0 none, 1 TO, 2 FROM
  bool gs_valid; double gs_dev;   // glideslope, -1..+1 of full scale, + = needle up (aircraft below the path)
  bool dme_valid; double dme_nm; bool dme_hold;   // DME distance (FMS: distance to the TO waypoint), H = DME HOLD
  double freq_mhz;     // VOR/ILS frequency (0 for FMS)
  double full_scale_deg;   // angular full scale (VOR 10, LOC 2.5)
};

struct FmsView {
  bool on;                 // FMS powered and position valid
  bool lnav_valid;         // active leg + steering
  double roll_cmd;         // FMS roll steering command (deg, + right)
  double xtk_nm, dtk, dist_nm, fs_nm;   // cross track (+ = right of course), desired track (mag), distance to go, full scale
  double hsi_xtk_nm, hsi_dtk;   // the same two for the HSI: in a turn those of the new leg (fms_lnav.cpp leg_display)
  int mode;                // 0 none, 1 FPL/DTO leg, 2 HDG (FHDG), 3 HDG intercept armed, 4 holding, 5 PVOR
  int appr;                // 0 none, 1 approach armed, 2 approach active (LNAV APPR)
  bool wpt_alert;
  char to_id[8];           // TO waypoint ident
  bool vnav_valid;         // VNAV path / VTO computed
  double vdev_ft, vs_req;  // vertical deviation (+ = above path), required vertical speed (fpm)
  double tod_nm;
  double vnav_tgt;
  double ete_min;   // time to go to the TO waypoint (min), 0 without LNAV
  double offs_nm;
};

enum FmsMapFlag : unsigned {
  FMF_TO = 1, FMF_FROM = 2, FMF_GAP_BEFORE = 4, FMF_APPR = 8, FMF_MISSED = 16, FMF_OVERFLY = 32, FMF_FAF = 64, FMF_MAP = 128,
  FMF_ARC = 256, FMF_HOLD = 512,
  FMF_BYP = 2048,
  FMF_DTO = 1024
};
struct FmsMapPt {
  double lat, lon; char id[8]; unsigned flags;
  char alt_kind; double alt_ft;            // constraint: 0 none, else the FMS symbol ('+' at or above, '-' at or below, '@' at ...)
  double arc_lat, arc_lon, arc_r_nm; char arc_dir;   // FMF_ARC: the leg INTO this point is an arc about this centre ('L' / 'R')
};
struct FmsMap {
  int n; FmsMapPt pt[160];
  int to_idx;                              // index of the TO waypoint, -1 none
  bool hold, hold_active;                  // holding pattern defined / being flown
  double hold_lat, hold_lon, hold_inbd_true, hold_len_nm, hold_r_nm; char hold_turn;
  bool tod_valid; double tod_nm;           // top of descent: distance ahead along the route (nm)
  bool vnav; double vdev_ft;               // VNAV path computed, deviation (+ = above)
  int appr; bool missed;                   // 0 none, 1 approach armed, 2 active; missed approach sequenced
  int n_turn; double turn[2 * 64];
};
extern FmsMap FMSM;

// automatic direction finders, marker receivers, DME HOLD
struct NavAux {
  bool adf_valid[2]; double adf_rel[2];   // relative bearing (deg), invalid in ANT mode / no signal
  int adf_mode[2];                        // 0 ADF, 1 ANT
  bool adf_bfo[2], adf_half_khz[2], adf_test[2];
  int marker;                             // 0 none, 1 outer, 2 middle, 3 inner (incl. MKR TEST sequence)
  bool mkr_hi;                            // MKR SENSE HI
  double mkr_test_t;                      // > 0: MKR TEST running (s left)
  bool dme_hold[2]; double dme_hold_mhz[2];   // DME HOLD per receiver + the held frequency
  double ahrs_slave[2];                   // slaving error of AHRS 1 / 2, deg: + = the gyro has to turn right (ahrs.cpp)
  double ahrs_align[2];                   // alignment of AHRS 1 / 2 running: s left (60 s on the ground, 90 s in the air), 0 = aligned (ahrs.cpp)
};

extern NavSrc NS[2];
extern NavSrc NDS[2];
extern NavSrc RX[4];
extern FmsView FMSV;
// The coupled one equals FMSV / FMSM.
extern FmsView FMSVN[2];
extern FmsMap FMSMN[2];
extern NavAux NAUX;

struct NdPlanRef { int k, how; double lat, lon; char id[8]; };
extern NdPlanRef NDPR[2];

void fms_go_around();   // bridge.cpp: GA pressed with the coupled FMS approach active -> its missed approach
void nav_dme_hold_toggle(int rx);
void nav_mkr_test();
void nav_mkr_sense(bool hi);

}  // namespace dh8d
