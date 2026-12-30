#include <cmath>
#include "efb.h"
#include "../rec.h"
#include "../../core/core_int.h"

namespace dh8d {
namespace efb {
namespace glink {

enum { BOARD, DEBOARD, REFUEL, DEPART, HOSE, FROZEN, BYPASS, PAX_B, PAX_B_TOT, PAX_D, PAX_D_TOT, CARGO_B, CARGO_D, T_EXIT1, T_SERV1, T_CARGO1, N_RD,
       W_NUMPAX = N_RD, W_PILOTS, W_CREW, W_PROG_REFUEL, W_DETECT_REFUEL, W_PARK, N_LV };
static const char *const kName[N_LV] = {
  "FSDT_GSX_BOARDING_STATE", "FSDT_GSX_DEBOARDING_STATE", "FSDT_GSX_REFUELING_STATE", "FSDT_GSX_DEPARTURE_STATE",
  "FSDT_GSX_FUELHOSE_CONNECTED", "FSDT_VAR_Frozen", "FSDT_GSX_BYPASS_PIN",
  "FSDT_GSX_NUMPASSENGERS_BOARDING", "FSDT_GSX_NUMPASSENGERS_BOARDING_TOTAL", "FSDT_GSX_NUMPASSENGERS_DEBOARDING", "FSDT_GSX_NUMPASSENGERS_DEBOARDING_TOTAL",
  "FSDT_GSX_BOARDING_CARGO_PERCENT", "FSDT_GSX_DEBOARDING_CARGO_PERCENT",
  "FSDT_GSX_AIRCRAFT_EXIT_1_TOGGLE", "FSDT_GSX_AIRCRAFT_SERVICE_1_TOGGLE", "FSDT_GSX_AIRCRAFT_CARGO_1_TOGGLE",
  "FSDT_GSX_NUMPASSENGERS", "FSDT_GSX_NUMPILOTS", "FSDT_GSX_NUMCREW", "FSDT_GSX_SET_PROGRESS_REFUEL", "FSDT_GSX_SET_DETECT_CUST_REFUEL", "DH8D_GND_PARK"};
static int id[N_LV];
static double v[N_RD];
enum { S_REQ = 4, S_RUN = 5, S_DONE = 6 };

// profile: exit1 = airstair door, service1 = aft service door, cargo1 = aft baggage door
static const int kTog[3] = {T_EXIT1, T_SERV1, T_CARGO1}, kDoor[3] = {DR_AIRSTAIR, DR_SVC_AFT, DR_AFT_BAGG};

static AV a_park{"BRAKE PARKING POSITION", "bool", 0};
static double tog_last[3], last_board, last_deboard, last_hose, park_last, t_set, fp_last, fc_last;
static double plan_fuel_seen, tgt_seen;
static bool active, board_done, use_tgt;

static void init() {
  for (int i = 0; i < N_LV; i++) id[i] = lv(kName[i]);
  for (double &x : v) x = 0;
  for (double &x : tog_last) x = 0;
  last_board = last_deboard = last_hose = 0; park_last = -1; t_set = 10; fp_last = fc_last = -1;
  plan_fuel_seen = PLAN.fuel; tgt_seen = FUEL_TGT;
  active = board_done = use_tgt = false;
}

static void boarding(double st) {
  if (st == S_RUN && last_board != S_RUN) {
    lb_own_stop();
    lb_plan_aboard(0, 0); fp_last = fc_last = 0;
    toast(T_INFO, "Ground services: boarding %d passengers", PLAN.pax);
    dh8::log("ground link: boarding %d passengers (load plan)", PLAN.pax);
  }
  if (st == S_RUN) {
    const double n = std::fmax(v[PAX_B_TOT], v[PAX_B]);
    const double fp = PLAN.pax > 0 ? clamp(n / PLAN.pax, 0, 1) : 1, fc = clamp(v[CARGO_B] / 100, 0, 1);
    if (std::fabs(fp - fp_last) > 1e-3 || std::fabs(fc - fc_last) > 1e-3) { lb_plan_aboard(fp, fc); fp_last = fp; fc_last = fc; }
  }
  if (st == S_DONE && last_board != S_DONE && last_board == S_RUN) {
    lb_plan_aboard(1, 1); board_done = true;
    toast(T_OK, "Ground services: boarding complete, %d passengers", PLAN.pax);
    dh8::log("ground link: boarding complete, planned load aboard");
  }
  last_board = st;
}

static void deboarding(double st) {
  static double pax0 = 0, fl = -1, cl = -1;
  if (st == S_RUN && last_deboard != S_RUN) {
    lb_own_stop();
    LbLive l; lb_live(l); pax0 = l.pax; fl = cl = -1;
    lb_unload_begin();
    dh8::log("ground link: deboarding %.0f passengers", pax0);
  }
  if (st == S_RUN) {
    const double f = pax0 > 0 ? clamp(1 - std::fmax(v[PAX_D_TOT], v[PAX_D]) / pax0, 0, 1) : 0, c = clamp(1 - v[CARGO_D] / 100, 0, 1);
    if (std::fabs(f - fl) > 1e-3 || std::fabs(c - cl) > 1e-3) { lb_unload(f, c); fl = f; cl = c; }
  }
  if (st == S_DONE && last_deboard == S_RUN) {
    lb_unload(0, 0); board_done = false;
    toast(T_OK, "Ground services: everyone has left the aircraft");
    dh8::log("ground link: deboarding complete, cabin and holds empty");
  }
  last_deboard = st;
}

static void doors() {
  for (int k = 0; k < 3; k++) {
    const double t = v[kTog[k]];
    if (t > 0.5 && tog_last[k] <= 0.5) {
      const bool open = !(DOORS.pos[kDoor[k]] > 0.5);
      const char *why = door_request(kDoor[k], open);
      if (why) { toast(T_WARN, "%s: %s", door_name(kDoor[k]), why); dh8::log("ground link: door request refused: %s", why); }
    }
    tog_last[k] = t;
  }
}

static void update() {
  for (int i = 0; i < N_RD; i++) { const double x = lvg(id[i]); v[i] = x == x ? x : 0; }
  const double park = (a_park.get() > 0.5 || chocks_on()) ? 1 : 0;
  if (park != park_last) { park_last = park; lvs(id[W_PARK], park); }
  // block fuel: the load plan or the refuel target of the Ground Services page, whichever was set last
  if (PLAN.fuel != plan_fuel_seen) { plan_fuel_seen = PLAN.fuel; use_tgt = false; }
  if (FUEL_TGT != tgt_seen) { tgt_seen = FUEL_TGT; use_tgt = std::fabs(FUEL_TGT - PLAN.fuel) > 1; }

  const bool was = active;
  active = v[BOARD] != 0 || v[DEBOARD] != 0 || v[REFUEL] != 0 || v[DEPART] != 0;
  if (active && !was) { t_set = 10; dh8::log("ground link: ground-services add-on detected (boarding %.0f, departure %.0f)", v[BOARD], v[DEPART]); }
  if (!active) return;

  // settings it forgets whenever its engine restarts: the aircraft takes the fuel itself, the passenger count is ours
  LbLive l;
  t_set += dt();
  if (t_set > 5) {
    t_set = 0;
    lb_live(l);
    lvs(id[W_PROG_REFUEL], -1); lvs(id[W_DETECT_REFUEL], 1);
    lvs(id[W_PILOTS], 2); lvs(id[W_CREW], 2);
    if (!S.on_ground && l.pax > 0) board_done = true;
    lvs(id[W_NUMPAX], std::fmax(1, board_done ? l.pax : PLAN.pax));
  }
  if (!S.on_ground) { last_board = v[BOARD]; last_deboard = v[DEBOARD]; return; }

  doors();
  boarding(v[BOARD]);
  deboarding(v[DEBOARD]);

  const double hose = v[HOSE] > 0.5 ? 1 : 0;
  if (hose > 0.5 && last_hose < 0.5) {
    if (!use_tgt) FUEL_TGT = tgt_seen = PLAN.fuel;
    dh8::log("ground link: hose connected, block fuel %.0f kg", FUEL_TGT);
    refuel_start(false);
  }
  last_hose = hose;

  if (gsx_pushing()) {
    if (chocks_on()) { chocks_set(false); toast(T_INFO, "Wheel chocks removed for the pushback"); dh8::log("ground link: chocks removed for the pushback"); }
    if (TUG.state && std::fabs(TUG.v) < 0.05) tug_connect(false);
  }
}
}  // namespace glink

bool gsx_active() { return glink::active; }
int gsx_state(int k) { return k >= 0 && k < 4 ? (int)glink::v[k] : 0; }   // 0 boarding, 1 deboarding, 2 refuelling, 3 departure
bool gsx_pushing() { return glink::active && (glink::v[glink::DEPART] == glink::S_RUN || glink::v[glink::FROZEN] > 0.5 || glink::v[glink::BYPASS] > 0.5); }

}  // namespace efb
}  // namespace dh8d

DH8D_SYSTEM(efb_ground_link, ::dh8d::efb::O_EFB + 1, ::dh8d::efb::glink::init, ::dh8d::efb::glink::update)
