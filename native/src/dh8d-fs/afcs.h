// dh8d-fs AFCS: flight guidance (FGM) mode state + flight director + AP servo commands.
// Owner: afcs.cpp. Readers: gfx (PFD FMA, FD bars, AP/YD/CPL annunciation, altitude alerter), fcs.cpp (servo commands).
#pragma once

namespace dh8d {

// lateral / vertical active modes
enum LatMode : int {
  L_NONE = 0, L_WINGS_LEVEL, L_ROLL_HOLD, L_HDG_HOLD, L_HDG_SEL,
  L_VOR, L_VOR_OS, L_VOR_APP, L_LOC, L_BC, L_LNAV, L_GA, L_VOR_APP_OS   // _OS: over the station
};
enum VertMode : int { V_NONE = 0, V_PITCH, V_GA, V_IAS, V_VS, V_ALT, V_ALT_CAP, V_GS, V_VNAV };
// armed lateral: one of L_VOR / L_VOR_APP / L_LOC / L_BC (0 = none); armed vertical: bit mask
enum VertArm : int { VA_ALTSEL = 1, VA_GS = 2, VA_VNAV = 4 };

double iop_lost(int i);   // dispmsg.cpp: seconds since I/O processor 1 / 2 went off line, 0 = working
bool oilp_ind(int i);     // dispmsg.cpp: false = only the reading of the oil pressure of engine 1 / 2 is lost, the engine and its low pressure light are well

struct Fma {
  int lat, lat_arm, vert, vert_arm;
  bool lat_acq, vert_acq;                 // acquisition phase: "*" after the mode name
  char lat_txt[20], lat_arm_txt[20];      // green active / white armed (e.g. "HDG SEL", "LOC*", "LNAV HDG INT")
  char vert_txt[20], vert_arm_txt[20];    // e.g. "PITCH HOLD", "IAS 180", "VS -1500", "ALT*"; armed "ALT SEL GS"
  bool ap, yd, fd;                        // AP / YD engaged, FD bars in view (not while TCS is held)
  bool ap_disc;                           // automatic AP disengagement not yet acknowledged
  int cpl;                                // coupled side 0 left / 1 right (arrow on the FMA)
  bool dual_fd;                           // ILS Dual FD (CAT II) submode
  int alt_alert;                          // altitude alerter: 0 none, 1 approaching the selected altitude, 2 deviation
  double ias_tgt, vs_tgt, pitch_ref, alt_ref, hdg_hold, roll_ref;
  // highest-priority AFCS message (AfcsMsg code + text); flash = drawn flashing
  int msg; bool msg_flash; char msg_txt[28];
  // failure states (hooks L:DH8D_FAIL_AFCS_FAIL / _AP_PITCH_TRIM_FAIL / _AUTO_TRIM_FAIL / _CAT2_FAIL), CAT 2 monitor,
  // excessive ILS deviation (bit 1 LOC, bit 2 GS; flashing amber on the PFD)
  bool afcs_fail, ap_trim_fail, auto_trim_fail, cat2_fail; int excess_dev;
  int st_msg, gf_msg, fd_msg; bool st_flash, gf_flash;
  int mistrim;                            // AM_TRIM_* of a detected mistrim (also while a disengagement message shows), 0 none
  double lat_new, vert_new;
  bool fd_flash, fd_white; int en_msg, du_msg; bool du_flash;
  bool tcs;                               // TCS held: white TCS in the AP field, FD bars out of view, IAS / VS target dashed
  int yd_not_centered;                    // YD off and its actuator not in the middle (automatic disengagement by an AFCS failure)
  bool alt_sel_ok;                        // the selected altitude comes from the panel (false: dashes)
};
// PFD AFCS messages
enum AfcsMsg : int {
  AM_NONE = 0, AM_AP_YD_DISENG, AM_AP_DISENG, AM_YD_DISENG, AM_TRIM_NOSE_UP, AM_TRIM_NOSE_DN, AM_TRIM_L_WING_DN,
  AM_TRIM_R_WING_DN, AM_FD_NAV_INVLD, AM_FD_ADC_INVLD, AM_AFCS_FAIL, AM_AP_PITCH_TRIM_FAIL, AM_AUTO_TRIM_FAIL, AM_CAT2_FAIL,
  AM_AP_YD_FAIL, AM_AP_FAIL, AM_DUAL_OFF, AM_CHECK_NAV_SRC, AM_FD_MODE_INHIBIT, AM_FD_HDG_INVLD, AM_FD_ATT_INVLD, AM_ALT_OFF,
  AM_AP_INHIBIT, AM_YD_INHIBIT, AM_YD_NOT_CTR, AM_L_FD_FAIL, AM_R_FD_FAIL, AM_CTRL_INOP, AM_LOC_MISMATCH, AM_GS_MISMATCH, AM_LOC_EXCESS,
  AM_GS_EXCESS, AM_N
};
inline const char *afcs_msg_text(int m) {   // PFD text of an AfcsMsg code ("" for none / unknown)
  static const char *const MT[] = {"", "AP/YD DISENGAGED", "AP DISENGAGED", "YD DISENGAGED", "MISTRIM [TRIM NOSE UP]", "MISTRIM [TRIM NOSE DN]",
                                   "MISTRIM [TRIM L WING DN]", "MISTRIM [TRIM R WING DN]", "FD NAV DATA INVLD", "FD ADC DATA INVLD",
                                   "AFCS FAIL", "AP PITCH TRIM FAIL", "AUTO TRIM FAIL", "CAT 2 FAIL",
                                   "AP/YD FAIL", "AP FAIL", "DUAL OFF", "CHECK NAV SOURCE", "FD MODE INHIBIT", "FD HDG DATA INVLD", "FD ATT DATA INVLD", "ALT OFF",
                                   "AP INHIBIT", "YD INHIBIT", "YD NOT CENTERED", "L FD FAIL", "R FD FAIL", "AFCS CONTROLLER INOP", "LOC MISMATCH", "GS MISMATCH", "LOC EXCESS DEV", "GS EXCESS DEV"};
  return m > 0 && m < AM_N ? MT[m] : "";
}
extern Fma FMA;

// DATA key of the EFIS control panel: what the navigation page shows (S.di.data[s]: 0 none, 1 navaids, 2 airports, 3 both) and
// the time left (s) of the white flashing NO DATA (key pressed without a working FMS)
int efcp_data(int s);
double efcp_no_data(int s);

// AP servo commands for fcs.cpp (surface position, MSFS units -1..+1, + = nose up / roll right)
struct ApServo {
  bool on;          // AP flying the surfaces (engaged and TCS not held)
  double elev, ail; // commanded surface positions
};
extern ApServo SRV;

// fcs.cpp -> afcs.cpp: pilot's yoke input (-1..+1, + nose up / right) and the surface actually set
double fcs_pilot(int axis);
double fcs_surface(int axis);
bool fcs_disconnected();   // PITCH DISC or ROLL DISC handle pulled (fcs.cpp): no autopilot

}  // namespace dh8d
