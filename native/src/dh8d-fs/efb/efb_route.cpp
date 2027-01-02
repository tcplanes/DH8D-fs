// Route: the simulator flight planner route (MSFS 2024 Planned Route API).
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include "efb.h"
#include "../../sys/avx/fms_ctx.h"
#ifndef DH8_MSFS2020
#include <MSFS/MSFS_PlannedRoute.h>
#endif

namespace dh8d {
namespace efb {

static dh8::avx::fms::PlanRoute g_route;
static bool g_have = false;
static char g_msg[160] = "";
#ifndef DH8_MSFS2020
static bool g_reg = false;
#endif

static void copy_id(char *out, int n, const char *in) {
  std::snprintf(out, n, "%s", in ? in : "");
}

#ifndef DH8_MSFS2020
static char rwy_des(FsRunwayIdentifierDesignator d) {
  switch (d) {
    case FsRunwayIdentifierDesignator_Left: return 'L';
    case FsRunwayIdentifierDesignator_Right: return 'R';
    case FsRunwayIdentifierDesignator_Center: return 'C';
    case FsRunwayIdentifierDesignator_Water: return 'W';
    case FsRunwayIdentifierDesignator_A: return 'A';
    case FsRunwayIdentifierDesignator_B: return 'B';
    case FsRunwayIdentifierDesignator_None: return 0;
    default: return 0;
  }
}

static void rwy_text(const FsRunwayIdentifier &rw, char *out, int n) {
  out[0] = 0;
  const int num = (int)rw.number;
  if (num < 1 || num > 36) return;
  const char des = rwy_des(rw.designator);
  if (des) std::snprintf(out, n, "RW%02d%c", num, des);
  else std::snprintf(out, n, "RW%02d", num);
}

static void copy_route(const FsPlannedRoute *src, dh8::avx::fms::PlanRoute *dst) {
  *dst = dh8::avx::fms::PlanRoute();
  if (!src) return;
  copy_id(dst->orig, sizeof dst->orig, src->departureAirport.ident);
  copy_id(dst->dest, sizeof dst->dest, src->destinationAirport.ident);
  rwy_text(src->departureRunway, dst->dep_rwy, sizeof dst->dep_rwy);
  rwy_text(src->destinationRunway, dst->dest_rwy, sizeof dst->dest_rwy);
  if (!dst->dest_rwy[0]) rwy_text(src->approach.runway, dst->dest_rwy, sizeof dst->dest_rwy);
  copy_id(dst->sid, sizeof dst->sid, src->departure);
  copy_id(dst->sid_trans, sizeof dst->sid_trans, src->departureTransition);
  copy_id(dst->star, sizeof dst->star, src->arrival);
  copy_id(dst->star_trans, sizeof dst->star_trans, src->arrivalTransition);
  copy_id(dst->app_trans, sizeof dst->app_trans, src->approachTransition);
  dst->app_type = (int)src->approach.type;
  dst->app_rwy_num = (int)src->approach.runway.number;
  dst->app_rwy_des = rwy_des(src->approach.runway.designator);
  copy_id(dst->app_suf, sizeof dst->app_suf, src->approach.suffix);
  dst->dep_pat = src->departureVisualPattern.pattern;
  dst->arr_pat = src->approachVisualPattern.pattern;
  if (src->cruiseAltitude.type == FsFlightAltitudeType_Feet) dst->crz_ft = src->cruiseAltitude.altitude;
  else if (src->cruiseAltitude.type == FsFlightAltitudeType_FlightLevel) dst->crz_ft = src->cruiseAltitude.altitude * 100.0;
  const int n = src->numEnrouteLegs < 0 ? 0 : src->numEnrouteLegs;
  dst->n = n > 80 ? 80 : n;
  for (int i = 0; i < dst->n; i++) {
    const FsEnrouteLeg &L = src->enrouteLegs[i];
    dh8::avx::fms::PlanLeg &o = dst->legs[i];
    o.type = L.type == FsEnrouteLegType_LatLon ? dh8::avx::fms::PLAN_LEG_LL
           : L.type == FsEnrouteLegType_PointBearingDistance ? dh8::avx::fms::PLAN_LEG_PBD
           : dh8::avx::fms::PLAN_LEG_FIX;
    copy_id(o.ident, sizeof o.ident, L.fixIcao.ident);
    copy_id(o.region, sizeof o.region, L.fixIcao.region);
    copy_id(o.via, sizeof o.via, L.via);
    copy_id(o.name, sizeof o.name, L.name);
    copy_id(o.ref, sizeof o.ref, L.pbdReferenceIcao.ident);
    copy_id(o.ref_region, sizeof o.ref_region, L.pbdReferenceIcao.region);
    o.lat = L.lat; o.lon = L.lon; o.bearing = L.bearing; o.distance = L.distance;
  }
}

static void free_route(FsPlannedRoute *route) {
  if (!route) return;
  for (int i = 0; i < route->numEnrouteLegs; i++) {
    if (route->enrouteLegs && route->enrouteLegs[i].name) std::free(route->enrouteLegs[i].name);
  }
  if (route->enrouteLegs) std::free(route->enrouteLegs);
  std::free(route);
}

static void on_broadcast(const FsPlannedRoute *route, void *) {
  if (!route) return;
  copy_route(route, &g_route);
  g_have = g_route.orig[0] && g_route.dest[0];
  std::snprintf(g_msg, sizeof g_msg, g_have ? "Route received from Send to Avionics" : "Send to Avionics had no airports");
}
#endif

void route_listen() {
#ifndef DH8_MSFS2020
  if (g_reg) return;
  g_reg = fsPlannedRouteRegisterForBroadcast(on_broadcast, nullptr);
#endif
}

static bool import_route(bool tell) {
#ifdef DH8_MSFS2020
  std::snprintf(g_msg, sizeof g_msg, "The simulator flight planner is not available on MSFS 2020");
  if (tell) toast(T_WARN, "%s", g_msg);
  return false;
#else
  route_listen();
  FsPlannedRoute *src = fsPlannedRouteGetEfbRoute();
  if (!src) {
    std::snprintf(g_msg, sizeof g_msg, "No route in the flight planner");
    if (tell) toast(T_WARN, "%s", g_msg);
    return false;
  }
  copy_route(src, &g_route);
  free_route(src);
  g_have = g_route.orig[0] && g_route.dest[0];
  if (!g_have) {
    std::snprintf(g_msg, sizeof g_msg, "The planner route has no airports");
    if (tell) toast(T_WARN, "%s", g_msg);
    return false;
  }
  std::snprintf(g_msg, sizeof g_msg, "Imported %s to %s", g_route.orig, g_route.dest);
  if (tell) toast(T_OK, "%s", g_msg);
  return true;
#endif
}

bool route_import() { return import_route(true); }

bool route_have() { return g_have; }
const dh8::avx::fms::PlanRoute &route_plan() { return g_route; }
const char *route_status() { return g_msg; }

bool plan_sim() {
#ifdef DH8_MSFS2020
  return false;
#else
  return SET.fp_src == 0;
#endif
}

static int g_atc = 0;          // 0 idle, 1 waiting to load
static int g_atc_fms = 1;
static double g_atc_t = 0;
static char g_atc_note[160] = "";

static bool g_dsp_ready = false;
static char g_dsp_st[24] = "READY";
static char g_dsp_detail[40] = "";
static int g_dsp_load = 0;     // 0 idle, 1 waiting to load
static int g_dsp_fms = 1;
static double g_dsp_t = 0;
static char g_dsp_note[160] = "";

static bool loading_err(const char *err) {
  return err && (!std::strcmp(err, "NAV DATA LOADING") || !std::strcmp(err, "PROCEDURES LOADING") || !std::strcmp(err, "AIRWAYS LOADING"));
}

bool route_pull() { return import_route(false); }

void route_atc_begin(int fms) {
  g_atc = 1;
  g_atc_fms = fms == 2 ? 2 : 1;
  g_atc_t = now();
}

void route_atc_update() {
  if (g_atc != 1) return;
  const char *err = nullptr;
  const int was = dh8::avx::fms::FMS_ID;
  dh8::avx::fms::fms_enter(g_atc_fms);
  const bool loaded = dh8::avx::fms::planner_load(g_route, g_atc_note, sizeof g_atc_note, &err);
  if (!loaded && loading_err(err) && now() - g_atc_t < 30) {
    dh8::avx::fms::fms_enter(was);
    return;
  }
  if (loaded) {
    dh8::avx::fms::flash("PLANNER RTE LOADED");
    if (g_atc_note[0]) dh8::log("efb: planner ATC RTE not loaded: %s", g_atc_note);
  } else {
    dh8::avx::fms::flash(err ? err : "PLANNER RTE FAILED");
  }
  dh8::avx::fms::fms_enter(was);
  g_atc = 0;
}

static void dispatch_set(const char *st, const char *detail) {
  std::snprintf(g_dsp_st, sizeof g_dsp_st, "%s", st ? st : "");
  std::snprintf(g_dsp_detail, sizeof g_dsp_detail, "%s", detail ? detail : "");
}

static void dispatch_finish_load(bool loaded, const char *err) {
  const int was = dh8::avx::fms::FMS_ID;
  dh8::avx::fms::fms_enter(g_dsp_fms);
  if (loaded) {
    dh8::avx::fms::flash("FPL LOADED - SEL DEP/ARR");
    dh8::avx::fms::goto_page("FPL");
    if (g_dsp_note[0]) dh8::log("efb: dispatch planner route not loaded: %s", g_dsp_note);
  } else {
    dh8::avx::fms::flash(err ? err : "LOAD FAILED");
  }
  dh8::avx::fms::fms_enter(was);
  g_dsp_load = 0;
}

void dispatch_update() {
  if (g_dsp_load != 1) return;
  const char *err = nullptr;
  const int was = dh8::avx::fms::FMS_ID;
  dh8::avx::fms::fms_enter(g_dsp_fms);
  const bool loaded = dh8::avx::fms::planner_load(g_route, g_dsp_note, sizeof g_dsp_note, &err);
  dh8::avx::fms::fms_enter(was);
  if (!loaded && loading_err(err) && now() - g_dsp_t < 30) return;
  dispatch_finish_load(loaded, err);
}

}  // namespace efb
}  // namespace dh8d

void dh8::avx::fms::atc_rte_request() {
#ifdef DH8_MSFS2020
  flash("SIM RTE NOT ON MSFS 2020");
#else
  if (!dh8d::efb::route_pull()) {
    flash(dh8d::efb::route_status()[0] ? dh8d::efb::route_status() : "NO PLANNER ROUTE");
    return;
  }
  dh8d::efb::route_atc_begin(FMS_ID);
  flash("LOADING PLANNER RTE");
#endif
}

bool dh8::avx::fms::dispatch_sim() { return dh8d::efb::plan_sim(); }

void dh8::avx::fms::dispatch_request() {
  dh8d::efb::g_dsp_ready = false;
#ifdef DH8_MSFS2020
  dh8d::efb::dispatch_set("NO PLANNER RTE", "MSFS 2020");
#else
  if (!dh8d::efb::import_route(false)) {
    const char *msg = dh8d::efb::route_status();
    if (msg && !std::strcmp(msg, "The planner route has no airports")) dh8d::efb::dispatch_set("NO AIRPORTS", "ROUTE HAS NO AIRPORTS");
    else dh8d::efb::dispatch_set("NO PLANNER RTE", "NO ROUTE IN PLANNER");
    return;
  }
  dh8d::efb::g_dsp_ready = true;
  dh8d::efb::dispatch_set("RECEIVED", "");
#endif
}

bool dh8::avx::fms::dispatch_ready() { return dh8d::efb::g_dsp_ready && dh8d::efb::g_have; }
const dh8::avx::fms::PlanRoute &dh8::avx::fms::dispatch_route() { return dh8d::efb::g_route; }
const char *dh8::avx::fms::dispatch_status() { return dh8d::efb::g_dsp_st; }
const char *dh8::avx::fms::dispatch_detail() { return dh8d::efb::g_dsp_detail; }

void dh8::avx::fms::dispatch_load_begin() {
  if (!dh8::avx::fms::dispatch_ready()) { flash("NO PLANNER RTE"); return; }
  if (dh8d::efb::g_dsp_load == 1) { flash("LOADING PLANNER RTE"); return; }
  dh8d::efb::g_dsp_load = 1;
  dh8d::efb::g_dsp_fms = FMS_ID == 2 ? 2 : 1;
  dh8d::efb::g_dsp_t = dh8d::now();
  dh8d::efb::g_dsp_note[0] = 0;
  const char *err = nullptr;
  const bool loaded = planner_load(dh8d::efb::g_route, dh8d::efb::g_dsp_note, sizeof dh8d::efb::g_dsp_note, &err);
  if (!loaded && dh8d::efb::loading_err(err)) { flash("LOADING PLANNER RTE"); return; }
  dh8d::efb::dispatch_finish_load(loaded, err);
}
