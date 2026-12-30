#pragma once

namespace dh8d {
namespace disp {

// traffic relative to own aircraft
struct TcasTgt {
  double brg_rel;      // deg, relative to the nose, + right
  double dist_nm;
  double rel_alt_ft;   // + above
  double vs_fpm;       // target vertical speed (trend arrow beyond +-500)
  int level;           // 0 other, 1 proximate, 2 TA, 3 RA
};
struct TcasState {
  int mode;            // 0 STBY, 1 TA ONLY, 2 TA/RA, 3 TEST
  bool ta, ra;         // advisory active
  double ra_min_fpm, ra_max_fpm;   // RA green band (fly-to); red outside, used when ra
  bool abs_alt;        // ABS altitude tags (else REL)
};
// fill up to max targets, return the count; `st` gets the system state
using TcasSource = int (*)(TcasTgt *out, int max, TcasState *st);
void set_tcas_source(TcasSource f);

// deviation (ft, + above path) and RNP / alert flags
struct FmsExtra { bool vnav; double vdev_ft; bool wpt_alert, vert_alert; const char *rnp; const char *to_wpt; };
using FmsSource = bool (*)(FmsExtra *out);
void set_fms_source(FmsSource f);

struct GpwsState { bool pull_up, terrain_warn, gs_warn; bool peaks; };
using GpwsSource = bool (*)(GpwsState *out);
void set_gpws_source(GpwsSource f);

enum PfdMsg : int {
  PM_ATT_FAIL = 1 << 0,  PM_HDG_FAIL = 1 << 1,  PM_IAS_FAIL = 1 << 2,  PM_ALT_FAIL = 1 << 3,    // red flags on the instrument
  PM_ROLL_MIS = 1 << 4,  PM_PITCH_MIS = 1 << 5, PM_IAS_MIS = 1 << 6,   PM_ALT_MIS = 1 << 7,     // amber comparator messages
  PM_HDG_MIS = 1 << 8,   PM_CHECK_PFD = 1 << 9, PM_AFCS_FAIL = 1 << 10, PM_AFCS_CTRL = 1 << 11,  // AFCS CONTROLLER INOP
  PM_FD_FAIL = 1 << 12,  PM_AP_TRIM_FAIL = 1 << 13, PM_AUTO_TRIM_FAIL = 1 << 14, PM_YD_NOT_CTR = 1 << 15,
  PM_TCAS_FAIL = 1 << 16, PM_RA_FAIL = 1 << 17,
  PM_IVSI_FAIL = 1 << 18
};
enum EdMsg : int {
  EM_CHECK_ED = 1 << 0,  EM_HOT_DISPLAYS = 1 << 1, EM_FANS_FAIL = 1 << 2, EM_ED_MON_FAIL = 1 << 3,
  EM_PFD1_MON_FAIL = 1 << 4, EM_PFD2_MON_FAIL = 1 << 5, EM_HOT_PFD1 = 1 << 6, EM_HOT_PFD2 = 1 << 7,
  EM_HOT_MFD1 = 1 << 8,  EM_HOT_MFD2 = 1 << 9, EM_HOT_ED = 1 << 10, EM_DU_BAD_CONF = 1 << 11,
  EM_IOP1_FAIL = 1 << 12, EM_IOP2_FAIL = 1 << 13, EM_IOM1_FAIL = 1 << 14, EM_IOM2_FAIL = 1 << 15,
  EM_WTG1_FAIL = 1 << 16, EM_WTG2_FAIL = 1 << 17, EM_WOW_IOP1 = 1 << 18, EM_WOW_IOP2 = 1 << 19, EM_IOP_BAD_CONF = 1 << 20,
  EM_GPWS_IF_FAIL = 1 << 21, EM_RA1_FAIL = 1 << 22, EM_RA2_FAIL = 1 << 23,
  EM_PFD1_LINK = 1 << 24, EM_PFD2_LINK = 1 << 25, EM_MFD1_LINK = 1 << 26, EM_MFD2_LINK = 1 << 27,
  EM_OSG_TEST = 1 << 28   // OSG TEST IN PROG
};

}  // namespace disp
}  // namespace dh8d
