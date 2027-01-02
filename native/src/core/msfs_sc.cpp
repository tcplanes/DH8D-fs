#ifdef _MSFS_WASM
#include <MSFS/MSFS.h>
#include <MSFS/MSFS_Network.h>
#ifndef DH8_MSFS2020
#include <MSFS/MSFS_Events.h>
#endif
#include <MSFS/Legacy/gauges.h>
#include <MSFS/MSFS_WindowsTypes.h>
#include <MSFS/Types/MSFS_EventsEnum.h>
#include <SimConnect.h>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <vector>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <unordered_map>
#include "core_int.h"
#include "sc_wasm.h"
#include "../sys/avx/avx.h"
#include "hw_keys.inc"

namespace dh8 {
void hw_yoke_watch(bool on);   // absu_servo.cpp
void hw_brake_watch(bool on);  // dh8d-fs/airframe.cpp: toe brakes -> hydraulic brake model
void hw_rudder_watch(bool on); // dh8d-fs/fcs.cpp: rudder pedals -> rudder actuators
namespace {
struct KeyName { int id; const char *name; };
const KeyName kAllKeys[] = {
#include "../../bridge/sc_keynames.inc"
};
const char *const kWatch[] = {"AXIS_ELEVATOR_SET", "ELEVATOR_SET", "AXIS_AILERONS_SET", "AILERON_SET", "ELEV_UP",
                              "ELEVATOR_UP", "ELEV_DOWN", "ELEVATOR_DOWN", "AILERONS_LEFT", "AILERON_LEFT",
                              "AILERONS_RIGHT", "AILERON_RIGHT", "AILERON_CENTER",
                              // dh8d toe brakes (dh8d-fs/airframe.cpp hydraulic brakes) and rudder pedals (dh8d-fs/fcs.cpp actuators)
                              "AXIS_LEFT_BRAKE_SET", "AXIS_RIGHT_BRAKE_SET", "AXIS_LEFT_BRAKE_LINEAR_SET",
                              "AXIS_RIGHT_BRAKE_LINEAR_SET", "BRAKES", "BRAKES_LEFT", "BRAKES_RIGHT",
                              "AXIS_RUDDER_SET", "RUDDER_SET", "RUDDER_LEFT", "RUDDER_RIGHT", "RUDDER_CENTER",
                              "CENTER_AILER_RUDDER"};
const int kNk = (int)(sizeof kWatch / sizeof kWatch[0]);
enum : DWORD { EV_PAUSE = 10, EV_SIMSTART = 11, EV_SIMSTOP = 12, EV_WATCH0 = 100 };
long g_unknownEv = 0, g_apiKeys = 0;
enum : DWORD { GRP_KEYS = 1, GRP_SPY = 2, EV_SPY0 = 700 };
// Throttle events get new client ids each time the watch changes: MSFS 2024 forgets an id that is taken out of its group, adding it again fails (exception 3).
enum : DWORD { GRP_THR = 3, EV_THRB = 10000, THR_STEP = 64 };
DWORD g_thrEv = EV_THRB;   // id of the first throttle event at present
// Throttle axes as the MSFS controls page offers them: "THROTTLE (n) AXIS (-100 TO 100%)" = AXIS_THROTTLEn_SET and "THROTTLE (n) AXIS" = THROTTLEn_AXIS_SET_EX1,
// both -16384..16384, and "THROTTLE (n) AXIS (0 TO 100%)" = THROTTLEn_SET: the lever's whole travel is -16384..16384 there as well, below 0 = the reverse
// half (raw -1..0). The throttle keys follow.
const char *const kThr[] = {"AXIS_THROTTLE_SET", "THROTTLE_AXIS_SET_EX1", "AXIS_THROTTLE1_SET", "THROTTLE1_AXIS_SET_EX1",
                            "AXIS_THROTTLE2_SET", "THROTTLE2_AXIS_SET_EX1",
                            "THROTTLE_SET", "THROTTLE1_SET", "THROTTLE2_SET", "THROTTLE_FULL", "THROTTLE_CUT", "THROTTLE_INCR",
                            "THROTTLE_DECR", "THROTTLE_INCR_SMALL", "THROTTLE_DECR_SMALL", "INCREASE_THROTTLE", "DECREASE_THROTTLE",
                            "THROTTLE1_FULL", "THROTTLE1_CUT", "THROTTLE1_INCR", "THROTTLE1_DECR", "THROTTLE1_INCR_SMALL",
                            "THROTTLE1_DECR_SMALL", "THROTTLE2_FULL", "THROTTLE2_CUT", "THROTTLE2_INCR", "THROTTLE2_DECR",
                            "THROTTLE2_INCR_SMALL", "THROTTLE2_DECR_SMALL", "THROTTLE_10", "THROTTLE_20", "THROTTLE_30",
                            "THROTTLE_40", "THROTTLE_50", "THROTTLE_60", "THROTTLE_70", "THROTTLE_80", "THROTTLE_90",
                            "THROTTLE_REVERSE_THRUST_TOGGLE", "THROTTLE_REVERSE_THRUST_HOLD", "SET_THROTTLE1_REVERSE_THRUST_ON",
                            "SET_THROTTLE1_REVERSE_THRUST_OFF", "SET_THROTTLE2_REVERSE_THRUST_ON", "SET_THROTTLE2_REVERSE_THRUST_OFF"};
const int kThrLever[] = {-1, -1, 0, 0, 1, 1, -1, 0, 1};
const int kThrCtrN = 6, kThrAxN = 9;   // centred axes, all axes
#ifdef DH8_MSFS2020
const int kThrN = (int)(sizeof kThr / sizeof kThr[0]);
#else
const int kThrN = kThrAxN;   // MSFS 2024: the axes only (calibration), throttle keys stay with MSFS
#endif
const plat::ThrHook *g_thr = nullptr;
enum : DWORD { GRP_BTN = 4, GRP_BTS = 5, EV_BTN0 = 900 };
const char *const kBtn[] = {"AP_MASTER", "AUTOPILOT_ON", "AUTOPILOT_DISENGAGE_TOGGLE", "AUTOPILOT_DISENGAGE_SET", "YAW_DAMPER_TOGGLE",
                            "YAW_DAMPER_ON", "YAW_DAMPER_OFF", "AUTO_THROTTLE_TO_GA", "SYNC_FLIGHT_DIRECTOR_PITCH",
                            "AP_HDG_HOLD", "AP_HDG_HOLD_ON", "AP_HDG_HOLD_OFF", "AP_PANEL_HEADING_HOLD", "AP_PANEL_HEADING_ON",
                            "AP_PANEL_HEADING_OFF", "AP_NAV1_HOLD", "AP_NAV1_HOLD_ON", "AP_NAV1_HOLD_OFF", "AP_LOC_HOLD",
                            "AP_LOC_HOLD_ON", "AP_LOC_HOLD_OFF", "AP_APR_HOLD", "AP_APR_HOLD_ON", "AP_APR_HOLD_OFF", "AP_BC_HOLD",
                            "AP_BC_HOLD_ON", "AP_BC_HOLD_OFF", "AP_ALT_HOLD", "AP_ALT_HOLD_ON", "AP_ALT_HOLD_OFF",
                            "AP_PANEL_ALTITUDE_HOLD", "AP_PANEL_ALTITUDE_ON", "AP_PANEL_ALTITUDE_OFF", "AP_VS_HOLD", "AP_VS_ON",
                            "AP_VS_OFF", "AP_PANEL_VS_HOLD", "AP_PANEL_VS_ON", "AP_PANEL_VS_OFF", "FLIGHT_LEVEL_CHANGE",
                            "FLIGHT_LEVEL_CHANGE_ON", "FLIGHT_LEVEL_CHANGE_OFF", "AP_AIRSPEED_HOLD", "AP_AIRSPEED_ON",
                            "AP_AIRSPEED_OFF", "AP_PANEL_SPEED_HOLD", "AP_PANEL_SPEED_ON", "AP_PANEL_SPEED_OFF", "AP_VS_VAR_INC",
                            "AP_VS_VAR_DEC", "AP_PITCH_REF_INC_UP", "AP_PITCH_REF_INC_DN", "AP_SPD_VAR_INC", "AP_SPD_VAR_DEC",
                            // passed on to MSFS
                            "ELEV_TRIM_UP", "ELEV_TRIM_DN", "RUDDER_TRIM_LEFT", "RUDDER_TRIM_RIGHT", "AILERON_TRIM_LEFT",
                            "AILERON_TRIM_RIGHT", "AUTOPILOT_OFF", "HEADING_BUG_INC", "HEADING_BUG_DEC", "AP_ALT_VAR_INC",
                            "AP_ALT_VAR_DEC", "VOR1_OBI_INC", "VOR1_OBI_DEC", "VOR2_OBI_INC", "VOR2_OBI_DEC"};
const int kBtnN = (int)(sizeof kBtn / sizeof kBtn[0]), kBtnMaskN = kBtnN - 15;
const plat::BtnHook *g_btn = nullptr;
bool btn_event(DWORD id, int32_t v) {
  if (id < EV_BTN0 || id >= EV_BTN0 + (DWORD)kBtnN) return false;
  if (g_btn && g_btn->key) g_btn->key(kBtn[id - EV_BTN0], (double)v);
  return true;
}
// Propeller, mixture and condition lever inputs from outside never reach the simulator: the MSFS propeller lever belongs to the PEC (dh8d-fs/pec.cpp), and
// a jittering propeller axis would pull a propeller governed to 1020 rpm down to 890. The propeller and condition lever inputs move the cockpit
// condition levers instead (dh8d-fs/clcal.cpp); mixture inputs and the relative axes are dropped.
enum : DWORD { GRP_PRP = 6, GRP_PRS = 7, EV_PRP0 = 1100 };
const char *const kPrp[] = {"AXIS_PROPELLER_SET", "AXIS_PROPELLER1_SET", "AXIS_PROPELLER2_SET", "PROP_PITCH_AXIS_SET_EX1", "PROP_PITCH1_AXIS_SET_EX1",
                            "PROP_PITCH2_AXIS_SET_EX1", "PROPELLER_RELATIVE_AXIS", "PROP_PITCH_SET", "PROP_PITCH_INCR", "PROP_PITCH_DECR",
                            "PROP_PITCH_INCR_SMALL", "PROP_PITCH_DECR_SMALL", "PROP_PITCH_HI", "PROP_PITCH_LO", "PROP_PITCH1_INCR", "PROP_PITCH1_DECR",
                            "PROP_PITCH1_INCR_SMALL", "PROP_PITCH1_DECR_SMALL", "PROP_PITCH1_HI", "PROP_PITCH1_LO", "PROP_PITCH2_INCR", "PROP_PITCH2_DECR",
                            "PROP_PITCH2_INCR_SMALL", "PROP_PITCH2_DECR_SMALL", "PROP_PITCH2_HI", "PROP_PITCH2_LO",
                            "PROP_PITCH_INCREASE_EX1", "PROP_PITCH_DECREASE_EX1", "PROP_PITCH_INCREASE_SMALL_EX1", "PROP_PITCH_DECREASE_SMALL_EX1",
                            "PROP_PITCH_HI_EX1", "PROP_PITCH_LO_EX1", "PROP_PITCH1_INCREASE_EX1", "PROP_PITCH1_DECREASE_EX1", "PROP_PITCH1_INCREASE_SMALL_EX1",
                            "PROP_PITCH1_DECREASE_SMALL_EX1", "PROP_PITCH1_HI_EX1", "PROP_PITCH1_LO_EX1", "PROP_PITCH2_INCREASE_EX1", "PROP_PITCH2_DECREASE_EX1",
                            "PROP_PITCH2_INCREASE_SMALL_EX1", "PROP_PITCH2_DECREASE_SMALL_EX1", "PROP_PITCH2_HI_EX1", "PROP_PITCH2_LO_EX1",
                            "AXIS_MIXTURE_SET", "AXIS_MIXTURE1_SET", "AXIS_MIXTURE2_SET", "MIXTURE_RELATIVE_AXIS",
                            "AXIS_CONDITION_LEVER_SET", "AXIS_CONDITION_LEVER_1_SET", "AXIS_CONDITION_LEVER_2_SET",
                            // watched only: the PEC's own command as well; what the PEC did not send is a hardware axis (0 .. 16383)
                            "PROP_PITCH1_SET", "PROP_PITCH2_SET"};
const int kPrpN = (int)(sizeof kPrp / sizeof kPrp[0]), kPrpMaskN = kPrpN - 2;
const plat::PrpHook *g_prp = nullptr;
int g_prpOwn[2][512], g_prpOwnN[2] = {0, 0};
bool prp_is_own(int e, int v) {
  for (int k = 1; k <= 512 && k <= g_prpOwnN[e]; k++) if (g_prpOwn[e][(g_prpOwnN[e] - k) & 511] == v) return true;
  return false;
}
bool prp_event(DWORD id, const int32_t d[5]) {
  if (id < EV_PRP0 || id >= EV_PRP0 + (DWORD)kPrpN) return false;
  const int k = (int)(id - EV_PRP0);
  const char *n = kPrp[k];
  if (k >= kPrpMaskN && prp_is_own(k - kPrpMaskN, d[0])) return true;
  static bool seen[kPrpN];
  if (!seen[k]) { seen[k] = true; log("native: propeller input %s (%ld %ld) from outside", n, (long)d[0], (long)d[1]); }
  if (!g_prp || strstr(n, "MIXTURE") || strstr(n, "RELATIVE")) return true;
  int lever = strstr(n, "PROPELLER1") || strstr(n, "PITCH1") || strstr(n, "LEVER_1") ? 0 : strstr(n, "PROPELLER2") || strstr(n, "PITCH2") || strstr(n, "LEVER_2") ? 1 : -1;
  if (strstr(n, "AXIS") || !strcmp(n + strlen(n) - 4, "_SET")) {
    const bool ctr = strstr(n, "AXIS") != nullptr;   // raw 0..1; else ("0 TO 100%") raw -1..1, the lower half of the lever below 0
    int32_t v = d[0];
    if (ctr && lever < 0 && d[0] >= 0 && d[0] <= 4 && d[1] != 0) {   // all-engine form [engine, value], engine 0 = all
      if (d[0] > 2) return true;
      v = d[1]; lever = d[0] - 1;
    }
    g_prp->axis(lever, ctr ? ((double)v + 16384.0) / 32768.0 : (double)v / 16383.0);
    return true;
  }
  if (lever < 0 && strstr(n, "_EX1") && (d[0] == 1 || d[0] == 2)) lever = d[0] - 1;
  g_prp->key(lever, strstr(n, "_INCR") ? 0 : strstr(n, "_DECR") ? 1 : strstr(n, "_HI") ? 2 : 3);
  return true;
}
int g_thrMode = 0;
long g_thrIn = 0;
const char *const kSpy[] = {"STARTER1_SET", "STARTER2_SET", "STARTER3_SET", "SET_STARTER1_HELD", "SET_STARTER2_HELD",
                            "SET_STARTER3_HELD", "TOGGLE_STARTER1", "TOGGLE_STARTER2", "TOGGLE_STARTER3"};
const int kSpyN = (int)(sizeof kSpy / sizeof kSpy[0]);
int g_spyN = 0;
enum : DWORD { DEF_TRAFFIC = 1, REQ_TRAFFIC = 1 };
HANDLE g_h = 0;
bool g_tried = false, g_paused = false;
int g_kid[256];                                // KEY_* id of kNames[i]
std::unordered_map<std::string, int> g_kidx;   // watched event name -> index in kNames
double g_trReq = -1e9;
Traffic g_trn[20];
int g_trc = 0;
long g_keysIn = 0, g_keysTx = 0;
void thr_event(DWORD id, const int32_t d[5]) {
  const int k = (int)((id - EV_THRB) % THR_STEP);
  if (k >= kThrN) return;
  int32_t v = d[0];
  if (k >= kThrAxN) {   // MSFS 2020 throttle key event
    g_thrIn++;
    if (g_thr && g_thr->key) g_thr->key(kThr[k], (double)v);
    return;
  }
  int lever = kThrLever[k];
  const bool ctr = k < kThrCtrN;
  if (ctr && lever < 0 && d[0] >= 0 && d[0] <= 4 && d[1] != 0) {   // all-engine form [engine, value], engine 0 = all
    v = d[1];
    if (d[0] > 2) return;
    lever = d[0] - 1;
  }
  g_thrIn++;
  static bool seen[kThrAxN];
  if (!seen[k]) { seen[k] = true; log("native: throttle axis event %s (%ld)", kThr[k], (long)v); }
  if (g_thr && g_thr->axis) g_thr->axis(lever, ctr ? ((double)v + 16384.0) / 32768.0 : (double)v / 16383.0);
}
void thr_sync() {
  const int m = g_thr && g_thr->mode ? g_thr->mode() : 0;
  if (m == g_thrMode || !g_h) return;
  static_assert(sizeof kThr / sizeof kThr[0] <= THR_STEP);
  if (g_thrMode) {
    for (int k = 0; k < kThrN; k++) SimConnect_RemoveClientEvent(g_h, GRP_THR, g_thrEv + k);
    g_thrEv += THR_STEP;
  }
  for (int k = 0; k < kThrN && m; k++) {
    SimConnect_MapClientEventToSimEvent(g_h, g_thrEv + k, kThr[k]);
    SimConnect_AddClientEventToNotificationGroup(g_h, GRP_THR, g_thrEv + k, m == 2 ? TRUE : FALSE);
  }
  if (m) SimConnect_SetNotificationGroupPriority(g_h, GRP_THR, SIMCONNECT_GROUP_PRIORITY_HIGHEST_MASKABLE);
  log("native: throttle axes%s %s (was %d, %ld axis events so far)", kThrN > kThrAxN ? " and keys" : "", m == 2 ? (kThrN > kThrAxN ? "watched and masked (MSFS 2020: power lever L:var, the throttle is the FADEC actuator)" : "watched and masked (calibration)") : m == 1 ? "watched, not masked" : "back with MSFS", g_thrMode, g_thrIn);
  g_thrMode = m;
}

#ifndef DH8_MSFS2020   // MSFS 2024 event API probe (no fsEvents in 2020)
void api_key(FsEventId id, FsVarParamArray *, void *) {
  for (int i = 0; i < kNk; i++) if (g_kid[i] == (int)id) { g_apiKeys++; return; }
}
#endif
bool open_sc() {
  if (g_tried) return g_h != 0;
  g_tried = true;
  if (FAILED(SimConnect_Open(&g_h, "DH8D-fs", nullptr, 0, 0, 0))) { g_h = 0; log("native: SimConnect open failed - no hardware keys, TCAS or nav data"); return false; }
  int unknown = 0;
  for (int i = 0; i < kNk && i < 256; i++) {
    g_kid[i] = -1;
    for (const KeyName &k : kAllKeys) if (!strcmp(k.name, kWatch[i])) { g_kid[i] = k.id; break; }
    if (g_kid[i] < 0) unknown++;
    g_kidx[kWatch[i]] = i;
    SimConnect_MapClientEventToSimEvent(g_h, EV_WATCH0 + i, kWatch[i]);
    SimConnect_AddClientEventToNotificationGroup(g_h, GRP_KEYS, EV_WATCH0 + i, TRUE);
  }
  SimConnect_SetNotificationGroupPriority(g_h, GRP_KEYS, SIMCONNECT_GROUP_PRIORITY_HIGHEST_MASKABLE);
  for (int i = 0; i < kSpyN; i++) {
    SimConnect_MapClientEventToSimEvent(g_h, EV_SPY0 + i, kSpy[i]);
    SimConnect_AddClientEventToNotificationGroup(g_h, GRP_SPY, EV_SPY0 + i, FALSE);
  }
  SimConnect_SetNotificationGroupPriority(g_h, GRP_SPY, SIMCONNECT_GROUP_PRIORITY_LOWEST);
  for (int i = 0; i < kBtnN; i++) {   // HWBTN
    SimConnect_MapClientEventToSimEvent(g_h, EV_BTN0 + i, kBtn[i]);
    SimConnect_AddClientEventToNotificationGroup(g_h, i < kBtnMaskN ? GRP_BTN : GRP_BTS, EV_BTN0 + i, i < kBtnMaskN ? TRUE : FALSE);
  }
  SimConnect_SetNotificationGroupPriority(g_h, GRP_BTN, SIMCONNECT_GROUP_PRIORITY_HIGHEST_MASKABLE);
  SimConnect_SetNotificationGroupPriority(g_h, GRP_BTS, SIMCONNECT_GROUP_PRIORITY_HIGHEST);
  for (int i = 0; i < kPrpN; i++) {
    SimConnect_MapClientEventToSimEvent(g_h, EV_PRP0 + i, kPrp[i]);
    SimConnect_AddClientEventToNotificationGroup(g_h, i < kPrpMaskN ? GRP_PRP : GRP_PRS, EV_PRP0 + i, i < kPrpMaskN ? TRUE : FALSE);
  }
  SimConnect_SetNotificationGroupPriority(g_h, GRP_PRS, SIMCONNECT_GROUP_PRIORITY_HIGHEST);
  SimConnect_SetNotificationGroupPriority(g_h, GRP_PRP, SIMCONNECT_GROUP_PRIORITY_HIGHEST_MASKABLE);
  SimConnect_SubscribeToSystemEvent(g_h, EV_PAUSE, "Pause_EX1");
  SimConnect_SubscribeToSystemEvent(g_h, EV_SIMSTART, "SimStart");
  SimConnect_SubscribeToSystemEvent(g_h, EV_SIMSTOP, "SimStop");
  SimConnect_AddToDataDefinition(g_h, DEF_TRAFFIC, "PLANE LATITUDE", "degrees", SIMCONNECT_DATATYPE_FLOAT64);
  SimConnect_AddToDataDefinition(g_h, DEF_TRAFFIC, "PLANE LONGITUDE", "degrees", SIMCONNECT_DATATYPE_FLOAT64);
  SimConnect_AddToDataDefinition(g_h, DEF_TRAFFIC, "PLANE ALTITUDE", "meters", SIMCONNECT_DATATYPE_FLOAT64);
  SimConnect_AddToDataDefinition(g_h, DEF_TRAFFIC, "VERTICAL SPEED", "feet per minute", SIMCONNECT_DATATYPE_FLOAT64);
#ifndef DH8_MSFS2020
  fsEventsRegisterKeyEventHandler(api_key, nullptr);
#endif
    // diagnosis only: does MSFS raise the hardware key events at all?
  hw_yoke_watch(true);   // DH8D: fcs.cpp owns pitch / roll from now on
  hw_brake_watch(true);  // DH8D: toe brakes through the hydraulic brake model (airframe.cpp)
  hw_rudder_watch(true); // DH8D: rudder pedals through the rudder actuators (fcs.cpp)
  log("native: SimConnect open - %d hardware key events watched and masked (%d without an SDK id), TCAS, nav data", kNk, unknown);
  if (!plat::flag("nonav")) wsc::nav_init(); else log("native: nav data OFF (bisect flag)");
  return true;
}

void on_key(DWORD id, const int32_t d[5]) {
  if (id < EV_WATCH0 || id >= EV_WATCH0 + (DWORD)kNk) return;
  int i = (int)(id - EV_WATCH0);
  if (g_kid[i] < 0) return;
  g_keysIn++;
  hw_key((ID32)g_kid[i], (UINT32)d[0], (UINT32)d[1], (UINT32)d[2], (UINT32)d[3], (UINT32)d[4], nullptr);
}

void dispatch() {
  SIMCONNECT_RECV *p = nullptr;
  DWORD cb = 0;
  const double t0 = wsc::now_ms();
  for (int guard = 0; guard < 4000 && SUCCEEDED(SimConnect_GetNextDispatch(g_h, &p, &cb)) && p; guard++) {
    { static unsigned nm = 0; if (++nm <= 400) crumb("sc msg %lu size %lu", (unsigned long)p->dwID, (unsigned long)cb); }
    switch (p->dwID) {
      case SIMCONNECT_RECV_ID_EVENT: {
        auto *e = (SIMCONNECT_RECV_EVENT *)p;
        if (e->uEventID == EV_PAUSE) {
          bool ps = e->dwData != 0;
          if (ps != g_paused) log("native: sim %s (pause flags %lu)", ps ? "paused" : "resumed", (unsigned long)e->dwData);
          g_paused = ps;
        } else if (e->uEventID == EV_SIMSTART) log("native: sim start");
        else if (e->uEventID >= EV_THRB) { int32_t d[5] = {(int32_t)e->dwData, 0, 0, 0, 0}; thr_event(e->uEventID, d); }
        else if (e->uEventID == EV_SIMSTOP) log("native: sim stop");
        else if (btn_event(e->uEventID, (int32_t)e->dwData)) {}
        else if (e->uEventID >= EV_PRP0 && e->uEventID < EV_PRP0 + (DWORD)kPrpN) { const int32_t d[5] = {(int32_t)e->dwData, 0, 0, 0, 0}; prp_event(e->uEventID, d); }
        else if (e->uEventID >= EV_SPY0 && e->uEventID < EV_SPY0 + (DWORD)kSpyN) {
          if (++g_spyN <= 40 || g_spyN % 100 == 0) log("native: starter event %s %ld (group %lu, #%d)", kSpy[e->uEventID - EV_SPY0], (long)(int32_t)e->dwData, (unsigned long)e->uGroupID, g_spyN);
        }
        else { if (e->uEventID < EV_WATCH0 || e->uEventID >= EV_WATCH0 + (DWORD)kNk) { if (++g_unknownEv <= 10) log("native: event with an unhandled id %lu (data %ld)", (unsigned long)e->uEventID, (long)(int32_t)e->dwData); }
               int32_t d[5] = {(int32_t)e->dwData, 0, 0, 0, 0}; on_key(e->uEventID, d); }
        break;
      }
      case SIMCONNECT_RECV_ID_EVENT_EX1: {
        auto *e = (SIMCONNECT_RECV_EVENT_EX1 *)p;
        if (btn_event(e->uEventID, (int32_t)e->dwData0)) break;
        if (e->uEventID >= EV_SPY0 && e->uEventID < EV_SPY0 + (DWORD)kSpyN) {
          if (++g_spyN <= 40 || g_spyN % 100 == 0) log("native: starter event %s %ld (group %lu, #%d)", kSpy[e->uEventID - EV_SPY0], (long)(int32_t)e->dwData0, (unsigned long)e->uGroupID, g_spyN);
          break;
        }
        int32_t d[5] = {(int32_t)e->dwData0, (int32_t)e->dwData1, (int32_t)e->dwData2, (int32_t)e->dwData3, (int32_t)e->dwData4};
        if (prp_event(e->uEventID, d)) break;
        if (e->uEventID >= EV_THRB) { thr_event(e->uEventID, d); break; }
        if (e->uEventID < EV_WATCH0 || e->uEventID >= EV_WATCH0 + (DWORD)kNk) { if (++g_unknownEv <= 10) log("native: EX1 event with an unhandled id %lu (data %ld)", (unsigned long)e->uEventID, (long)d[0]); }
        on_key(e->uEventID, d);
        break;
      }
      case SIMCONNECT_RECV_ID_SIMOBJECT_DATA_BYTYPE: {
        auto *d = (SIMCONNECT_RECV_SIMOBJECT_DATA_BYTYPE *)p;
        if (d->dwRequestID != REQ_TRAFFIC || cb < sizeof(SIMCONNECT_RECV_SIMOBJECT_DATA_BYTYPE) - sizeof(DWORD) + sizeof(Traffic)) break;
        if (d->dwentrynumber <= 1) g_trc = 0;
        if (g_trc < 20) memcpy(&g_trn[g_trc++], &d->dwData, sizeof(Traffic));
        if (d->dwentrynumber >= d->dwoutof) tcas_traffic(g_trn, g_trc);
        break;
      }
      case SIMCONNECT_RECV_ID_QUIT: log("native: SimConnect quit"); break;
      default: wsc::nav_recv(p, cb); break;   // facility lists / data / exceptions
    }
    p = nullptr;
    if (wsc::now_ms() - t0 > 6.0) break;   // never hold the sim frame: the rest comes next update
  }
}

struct HttpCtx { avx::HttpDone done; void *ud; long long id; double t0; bool log; char what[112]; };
int g_netReq[3] = {0, 0, 0}, g_netFail = 0;
double net_now_ms() { return std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now().time_since_epoch()).count(); }
void url_redact(const char *url, char *o, int n) {
  const char *p = strstr(url, "://"); p = p ? p + 3 : url;
  const char *q = strchr(p, '?');
  int k = snprintf(o, n, "%.*s", (int)(q ? q - p : (long)strlen(p)), p);
  if (!q || k >= n - 1) return;
  k += snprintf(o + k, n - k, " ?");
  for (const char *a = q + 1; *a && k < n - 1;) {
    const char *amp = strchr(a, '&'); const char *end = amp ? amp : a + strlen(a);
    const char *eq = (const char *)memchr(a, '=', end - a);
    if (eq) k += snprintf(o + k, n - k, "%s%.*s(%d)", a == q + 1 ? "" : " ", (int)(eq - a) > 24 ? 24 : (int)(eq - a), a, (int)(end - eq - 1));
    else k += snprintf(o + k, n - k, "%s%.*s", a == q + 1 ? "" : " ", (int)(end - a) > 24 ? 24 : (int)(end - a), a);
    if (!amp) break;
    a = amp + 1;
  }
}
void http_cb(FsNetworkRequestId id, int err, void *ud) {
  HttpCtx *c = (HttpCtx *)ud;
  unsigned char *data = fsNetworkHttpRequestGetData(id);
  unsigned long n = data ? fsNetworkHttpRequestGetDataSize(id) : 0;
  int code = fsNetworkHttpRequestGetErrorCode(id);
  const int st = err ? err : code;
  const bool st_ok = st == 0 || (st >= 200 && st < 300);
  bool ok = st_ok && data && n > 0;
  char e[64] = "";
  if (!ok) {
    if (st_ok) snprintf(e, sizeof e, "no data (HTTP %d)", st);
    else snprintf(e, sizeof e, (st >= 100 && st < 600) ? "HTTP %d" : "network error %d", st);
  }
  if (c && (c->log || (!ok && (++g_netFail <= 100 || g_netFail % 50 == 0))))
    log("net: #%lld answer err %d code %d bytes %lu -> %s in %.0f ms (%s)", (long long)id, err, code, n, ok ? "ok" : e,
        net_now_ms() - c->t0, c->what);
  std::string body(data ? (const char *)data : "", (size_t)n);
  if (data) free(data);
  if (!c) return;
  c->done(ok, body.c_str(), (unsigned)body.size(), ok ? nullptr : e, c->ud);
  delete c;
}
bool http_get(const char *url, const char *post, avx::HttpDone done, void *ud) {
  if (!url || !done) return false;
  HttpCtx *c = new HttpCtx{done, ud, 0, net_now_ms(), false, ""};
  url_redact(url, c->what, sizeof c->what);
  const int cls = strstr(url, "simbrief.com") ? 0 : strstr(url, "hoppie.nl") ? 1 : 2;
  const int k = ++g_netReq[cls];
  c->log = k <= 30 || k % 20 == 0;
  FsNetworkHttpRequestParam prm;
  memset(&prm, 0, sizeof prm);
  FsNetworkRequestId rq;
  if (post) {
    static char ctype[] = "Content-Type: application/x-www-form-urlencoded";
    static char *hdrs[] = {ctype};
    prm.postField = (char *)post;   // form-urlencoded body
    prm.headerOptions = hdrs;
    prm.headerOptionsSize = 1;
    rq = fsNetworkHttpRequestPost(url, &prm, http_cb, c);
  } else rq = fsNetworkHttpRequestGet(url, &prm, http_cb, c);
  c->id = (long long)rq;
  if (c->log || !rq) log("net: #%lld %s %s%s (request %d of this host)", (long long)rq, post ? "POST" : "GET", c->what, rq ? "" : " -> NOT SENT (fsNetwork refused)", k);
  if (!rq) { delete c; return false; }
  return true;
}
}  // namespace

namespace wsc {
HANDLE handle() { return g_h; }
double now_ms() { return std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now().time_since_epoch()).count(); }
bool paused() { return g_paused; }
bool calc_intercept(const char *code) {
  if (!g_h || !code) return false;
  struct W { double v; std::string name; };
  W ws[16]; int n = 0;
  const char *p = code;
  for (;;) {
    while (*p == 32) p++;
    if (!*p) break;
    if (n >= 16) return false;
    char *e = nullptr;
    double v = strtod(p, &e);
    if (e == p) return false;
    p = e;
    while (*p == 32) p++;
    if (strncmp(p, "(>K:", 4)) return false;
    p += 4;
    const char *q = strchr(p, 41);
    if (!q || q - p > 63) return false;
    ws[n].v = v; ws[n].name.assign(p, q - p); n++;
    p = q + 1;
  }
  // the module's own THROTTLEn_SET while the throttle axes are watched: sent below that group too, so it reaches the simulator and is not read back as an axis
  auto thr_own = [](const std::string &nm) { for (int k = kThrCtrN; g_thrMode && k < kThrAxN; k++) if (nm == kThr[k]) return k; return -1; };
  bool any = false;
  for (int i = 0; i < n; i++) if (g_kidx.count(ws[i].name) || thr_own(ws[i].name) >= 0) any = true;
  if (!any) return false;   // nothing watched: the calculator runs the whole code
  for (int i = 0; i < n; i++) {
    auto it = g_kidx.find(ws[i].name);
    const int tk = thr_own(ws[i].name);
    if (it != g_kidx.end() || tk >= 0) {
      g_keysTx++;
#ifdef DH8_MSFS2020
      const DWORD prio = SIMCONNECT_GROUP_PRIORITY_STANDARD;
#else
      const DWORD prio = SIMCONNECT_GROUP_PRIORITY_DEFAULT;
#endif
      SimConnect_TransmitClientEvent_EX1(g_h, SIMCONNECT_OBJECT_ID_USER, tk >= 0 ? g_thrEv + tk : EV_WATCH0 + it->second, prio,
                                         SIMCONNECT_EVENT_FLAG_GROUPID_IS_PRIORITY, (DWORD)(int32_t)std::lround(ws[i].v), 0, 0, 0, 0);
    } else {
      char c[96];
      snprintf(c, sizeof c, "%.17g (>K:%s)", ws[i].v, ws[i].name.c_str());
      FLOAT64 f = 0; SINT32 iv = 0; PCSTRINGZ sv = nullptr;
      execute_calculator_code(c, &f, &iv, &sv);
    }
  }
  return true;
}
}  // namespace wsc

namespace plat {
void thr_hook(const ThrHook *h) { g_thr = h; }
void btn_hook(const BtnHook *h) { g_btn = h; }
void prp_hook(const PrpHook *h) { g_prp = h; }
void prp_own(int e, int v) { g_prpOwn[e & 1][g_prpOwnN[e & 1]++ & 511] = v; }
void files_poll();   // msfs_io.cpp
void io_init() {
  static bool done = false;
  if (done) return;
  done = true;
  avx::set_http(http_get);
  if (!flag("nosc")) open_sc(); else log("native: SimConnect OFF (bisect flag)");
}
struct TestCmd { std::string name; double end; };
std::vector<TestCmd> g_tcmd;
std::vector<std::string> g_watch;
double g_tlast = -1, g_wlast = -1;
double tread(const std::string &spec) {
  std::string n = spec; int idx = -1;
  size_t c = n.find(':'); if (c != std::string::npos) { idx = atoi(n.c_str() + c + 1); n = n.substr(0, c); }
  if (n.compare(0, 4, "sim/") == 0) return sim(n.c_str(), idx);
  return *slot_of(n.c_str(), idx);
}
std::vector<std::string> words(const std::string &line) {
  std::vector<std::string> w; size_t p = 0;
  while (p < line.size()) {
    size_t b = line.find_first_not_of(" \t", p); if (b == std::string::npos) break;
    size_t e = line.find_first_of(" \t", b); if (e == std::string::npos) e = line.size();
    w.push_back(line.substr(b, e - b)); p = e;
  }
  return w;
}
void test_poll(double now) {
  for (size_t i = 0; i < g_tcmd.size();) {
    if (now >= g_tcmd[i].end) { cmd_run_name(g_tcmd[i].name.c_str(), END); g_tcmd.erase(g_tcmd.begin() + i); } else i++;
  }
  if (!g_watch.empty() && now - g_wlast >= 1) {
    g_wlast = now; std::string o = "test watch:"; char b[96];
    for (auto &w : g_watch) { snprintf(b, sizeof b, " %s=%.5g", w.c_str(), tread(w)); o += b; }
    log("%s", o.c_str());
  }
  if (now - g_tlast < 1) return;
  g_tlast = now;
  FILE *f = fopen("\\work\\native_cmd.txt", "rb");
  if (!f) return;
  std::string all; char buf[1024]; size_t n;
  while ((n = fread(buf, 1, sizeof buf, f)) > 0) all.append(buf, n);
  fclose(f);
  if (all.empty()) return;
  f = fopen("\\work\\native_cmd.txt", "wb"); if (f) fclose(f);
  size_t pos = 0;
  while (pos < all.size()) {
    size_t e = all.find_first_of("\r\n", pos); if (e == std::string::npos) e = all.size();
    std::string line = all.substr(pos, e - pos); pos = e + 1;
    std::vector<std::string> w = words(line);
    if (w.empty()) continue;
    const std::string &op = w[0];
    if (op == "set" && w.size() >= 3) {
      int idx = -1; double v = atof(w[2].c_str()); if (w.size() >= 4) { idx = atoi(w[2].c_str()); v = atof(w[3].c_str()); }
      if (!w[1].compare(0, 4, "sim/")) sim_set(w[1].c_str(), v, idx); else *slot_of(w[1].c_str(), idx) = v;
      log("test set %s[%d] = %g", w[1].c_str(), idx, v);
    } else if (op == "cmd" && w.size() >= 2) {
      if (!cmd_known(w[1].c_str())) { log("test cmd %s: unknown", w[1].c_str()); continue; }
      cmd_run_name(w[1].c_str(), BEGIN); g_tcmd.push_back({w[1], now + (w.size() >= 3 ? atof(w[2].c_str()) : 0.3)});
      log("test cmd %s", w[1].c_str());
    } else if (op == "get") {
      std::string o = "test get:"; char b[160];
      for (size_t i = 1; i < w.size(); i++) { snprintf(b, sizeof b, " %s=%.6g", w[i].c_str(), tread(w[i])); o += b; }
      log("%s", o.c_str());
    } else if (op == "watch") {
      g_watch.assign(w.begin() + 1, w.end());
      log("test watch %d values", (int)g_watch.size());
    } else if (op == "calc" && line.size() > 5) {
      std::string code = line.substr(line.find("calc") + 5); FLOAT64 fv = 0; SINT32 iv = 0; PCSTRINGZ sv = nullptr;
      execute_calculator_code(code.c_str(), &fv, &iv, &sv);
      log("test calc %s -> %.8g", code.c_str(), (double)fv);
    } else log("test: bad line '%s'", line.c_str());
  }
}

void io_poll() {
  test_poll(wsc::now_ms() / 1000);
  static unsigned ic = 0; const bool cr = ++ic <= 600;
  if (cr) crumb("io files");
  files_poll();
  if (!g_h) return;
  if (cr) crumb("io dispatch");
  dispatch();
  thr_sync();
  double now = run_time();
  static const bool notcas = flag("notcas");
  if (!notcas && now - g_trReq >= 1.0) {
    g_trReq = now;
    crumb("io traffic request");
    SimConnect_RequestDataOnSimObjectType(g_h, REQ_TRAFFIC, DEF_TRAFFIC, 74080, SIMCONNECT_SIMOBJECT_TYPE_AIRCRAFT);
  }
  if (cr) crumb("io nav");
  wsc::nav_poll();
  if (cr) crumb("io end");
  static double lastEng = 0;
  if (now - lastEng >= 10 && now < 600) {
    lastEng = now;
    auto av = [](const char *v, int i) { char c[96]; snprintf(c, sizeof c, "(A:%s:%d, number)", v, i); FLOAT64 f = 0; SINT32 n = 0; PCSTRINGZ s = nullptr; execute_calculator_code(c, &f, &n, &s); return f; };
    log("native: MSFS engines thr %.3f/%.3f/%.3f mix %.2f/%.2f/%.2f starter %.0f/%.0f/%.0f comb %.0f/%.0f/%.0f n2 %.1f/%.1f/%.1f",
        av("GENERAL ENG THROTTLE LEVER POSITION", 1), av("GENERAL ENG THROTTLE LEVER POSITION", 2), av("GENERAL ENG THROTTLE LEVER POSITION", 3),
        av("GENERAL ENG MIXTURE LEVER POSITION", 1), av("GENERAL ENG MIXTURE LEVER POSITION", 2), av("GENERAL ENG MIXTURE LEVER POSITION", 3),
        av("GENERAL ENG STARTER", 1), av("GENERAL ENG STARTER", 2), av("GENERAL ENG STARTER", 3),
        av("GENERAL ENG COMBUSTION", 1), av("GENERAL ENG COMBUSTION", 2), av("GENERAL ENG COMBUSTION", 3),
        av("TURB ENG N2", 1) * 100, av("TURB ENG N2", 2) * 100, av("TURB ENG N2", 3) * 100);
    auto au = [](const char *v, int i, const char *u) { char c[96]; snprintf(c, sizeof c, "(A:%s:%d, %s)", v, i, u); FLOAT64 f = 0; SINT32 n = 0; PCSTRINGZ s = nullptr; execute_calculator_code(c, &f, &n, &s); return f; };
    log("native: MSFS radios com %.3f/%.3f avail %.0f/%.0f status %.0f/%.0f spacing %.0f/%.0f nav %.2f/%.2f avail %.0f/%.0f dme %.1f/%.1f bus %.1f V avionics %.0f",
        au("COM ACTIVE FREQUENCY", 1, "MHz"), au("COM ACTIVE FREQUENCY", 2, "MHz"), au("COM AVAILABLE", 1, "bool"), au("COM AVAILABLE", 2, "bool"),
        au("COM STATUS", 1, "enum"), au("COM STATUS", 2, "enum"), au("COM SPACING MODE", 1, "enum"), au("COM SPACING MODE", 2, "enum"),
        au("NAV ACTIVE FREQUENCY", 1, "MHz"), au("NAV ACTIVE FREQUENCY", 2, "MHz"), au("NAV AVAILABLE", 1, "bool"), au("NAV AVAILABLE", 2, "bool"),
        au("NAV DME", 1, "nautical miles"), au("NAV DME", 2, "nautical miles"), au("ELECTRICAL MAIN BUS VOLTAGE", 1, "volts"), au("AVIONICS MASTER SWITCH", 1, "bool"));
    {
      static const char *const kU[] = {"kHz", "KHz", "kilohertz", "MHz", "megahertz", "enum", "Enum"};
      const int av = plat::avar_id("COM ACTIVE FREQUENCY"), sp = plat::avar_id("COM SPACING MODE");
      char b[400]; int o = 0;
      for (const char *u : kU) { const int id = plat::unit_id(u); o += snprintf(b + o, sizeof b - o, " %s=%d:%.3f", u, id, plat::avar_get(u[0] == 'e' || u[0] == 'E' ? sp : av, id, 1)); }
      log("native: unit probe (COM1 freq / spacing)%s", b);
    }
    log("native: module radios com %.0f/%.0f kHz nav %.0f/%.0f (10 kHz) power com %g/%g nav %g/%g",
        sim("sim/cockpit2/radios/actuators/com1_frequency_hz_833"), sim("sim/cockpit2/radios/actuators/com2_frequency_hz_833"),
        sim("sim/cockpit2/radios/actuators/nav1_frequency_hz"), sim("sim/cockpit2/radios/actuators/nav2_frequency_hz"),
        sim("sim/cockpit2/radios/actuators/com1_power"), sim("sim/cockpit2/radios/actuators/com2_power"),
        sim("sim/cockpit2/radios/actuators/nav1_power"), sim("sim/cockpit2/radios/actuators/nav2_power"));
    auto tk = [](const char *v) { char c[96]; snprintf(c, sizeof c, "(A:FUEL TANK %s QUANTITY, gallons)", v); FLOAT64 f = 0; SINT32 n = 0; PCSTRINGZ s = nullptr; execute_calculator_code(c, &f, &n, &s); return f * 6.7 * 0.45359237; };
    log("native: MSFS tanks kg C %.0f C2 %.0f RM %.0f LM %.0f RA %.0f LA %.0f",
        tk("CENTER"), tk("CENTER2"), tk("RIGHT MAIN"), tk("LEFT MAIN"), tk("RIGHT AUX"), tk("LEFT AUX"));
  }
  static double lastStat = 0;
  if (now - lastStat >= 60) { lastStat = now; log("native: keys %ld in, %ld own transmits, %ld watched keys raised (Event API), %ld unhandled-id events (last minute)", g_keysIn, g_keysTx, g_apiKeys, g_unknownEv); g_keysIn = g_keysTx = g_apiKeys = 0; }
}
}  // namespace plat
}  // namespace dh8
#endif
