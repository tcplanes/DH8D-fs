#include <cmath>
#include "efb.h"
#include "../keep.h"

namespace dh8d {
namespace efb {

const int kZoneSeats[Z_N] = {22, 32, 24};                                   // rows 1-6 (row 1: 2 seats), 7-14, 15-20
const char *const kZoneName[Z_N] = {"Rows 1-6", "Rows 7-14", "Rows 15-20"};
static const double kArmZone[Z_N] = {24.0, 3.0, -17.0}, ARM_CREW = 40.7, ARM_FWD = 33.0, ARM_AFT = -33.0, ARM_FUEL = -1.0;
static const double MAC_FT = 7.55, ARM_EMPTY = -0.60, CREW_KG = 86, LB = 0.45359237;
static const double KG_PER_GAL = 3.039;
Plan PLAN = {60, 300, 2500, 1200};

const WtVar kWtVar[kWtVarN] = {{"Basic", 28077, 27987, 27442, 25174}, {"Intermediate", 29089, 28998, 28009, 25855},
                         {"High", 29347, 29257, 28009, 25855}, {"Enhanced high", 29665, 29574, 28123, 26308},
                               {"Low", 26082, 25991, 25991, 25174}};
const WtVar &wtv() { return kWtVar[SET.wt_var >= 0 && SET.wt_var < kWtVarN ? SET.wt_var : 2]; }

double cg_fwd_limit(double kg) {
  static const double W[5] = {24040, 27987, 28998, 29257, 29574}, F[5] = {13.8, 16.6, 17.3, 17.4, 17.7};
  if (kg <= W[0]) return F[0];
  for (int i = 1; i < 5; i++) if (kg <= W[i]) return F[i - 1] + (kg - W[i - 1]) * (F[i] - F[i - 1]) / (W[i] - W[i - 1]);
  return F[4];
}

double cg_aft_limit() { return lget("DH8D_FAIL_STALL1_SYST_FAIL") > 0.5 || lget("DH8D_FAIL_STALL2_SYST_FAIL") > 0.5 || lget("DH8D_FAIL_PUSHER_SYST_FAIL") > 0.5 ? 20 : 36; }
double lb_cg_pct(double arm_ft) { return 25.0 - arm_ft / MAC_FT * 100.0; }

static AV a_empty{"EMPTY WEIGHT", "pounds", 0}, a_total{"TOTAL WEIGHT", "pounds", 0}, a_cg{"CG PERCENT", "percent over 100", 0};
static AV a_fuelw{"FUEL TOTAL QUANTITY WEIGHT", "pounds", 0};
static AV a_st[7] = {{"PAYLOAD STATION WEIGHT", "pounds", 1}, {"PAYLOAD STATION WEIGHT", "pounds", 2}, {"PAYLOAD STATION WEIGHT", "pounds", 3},
                     {"PAYLOAD STATION WEIGHT", "pounds", 4}, {"PAYLOAD STATION WEIGHT", "pounds", 5}, {"PAYLOAD STATION WEIGHT", "pounds", 6},
                     {"PAYLOAD STATION WEIGHT", "pounds", 7}};
static AV a_fq[2] = {{"FUEL TANK LEFT MAIN QUANTITY", "gallons", 0}, {"FUEL TANK RIGHT MAIN QUANTITY", "gallons", 0}};

static double oew() { double e = a_empty.get() * LB; return e > 10000 ? e : 17819; }

// passengers to zones: fill evenly by seat share (balanced cabin), remainder from the middle
static void split_pax(int pax, int z[Z_N]) {
  pax = (int)clamp(pax, 0, PAX_MAX);
  int rest = pax;
  for (int k = 0; k < Z_N; k++) { z[k] = pax * kZoneSeats[k] / (int)PAX_MAX; rest -= z[k]; }
  for (int k = 1; rest > 0; k = (k + 1) % Z_N) if (z[k] < kZoneSeats[k]) { z[k]++; rest--; }
}
// holds: bags first aft (the larger hold), then cargo forward up to the limit, the rest aft
static void split_holds(double bags, double cargo, double &fwd, double &aft) {
  const double tot = bags + cargo;
  fwd = clamp(tot * 0.25, 0, HOLD_FWD);
  aft = tot - fwd;
  if (aft > HOLD_AFT) { fwd = std::fmin(HOLD_FWD, fwd + aft - HOLD_AFT); aft = tot - fwd; }
}

void lb_compute(const Plan &p, LbOut &o) {
  o.oew = oew();
  o.crew = 2 * CREW_KG;
  split_pax(p.pax, o.zone);
  o.pax_kg = p.pax * (double)SET.pax_kg;
  o.bags = p.pax * (double)SET.bag_kg;
  split_holds(o.bags, p.cargo, o.hold_fwd, o.hold_aft);
  double m = o.oew * ARM_EMPTY + o.crew * ARM_CREW + o.hold_fwd * ARM_FWD + o.hold_aft * ARM_AFT;
  for (int k = 0; k < Z_N; k++) m += o.zone[k] * SET.pax_kg * kArmZone[k];
  o.zfw = o.oew + o.crew + o.pax_kg + o.hold_fwd + o.hold_aft;
  o.fuel = clamp(p.fuel, 0, FUEL_MAX);
  const double taxi = 80;
  o.tow = o.zfw + std::fmax(0, o.fuel - taxi);
  o.lw = o.tow - clamp(p.trip, 0, o.fuel);
  o.cg_zfw = lb_cg_pct(m / o.zfw);
  o.cg_tow = lb_cg_pct((m + (o.tow - o.zfw) * ARM_FUEL) / o.tow);
  o.cg_lw = lb_cg_pct((m + (o.lw - o.zfw) * ARM_FUEL) / o.lw);
  // takeoff trim (planning aid): nose-up trim grows as the CG moves forward, 1.0 deg NU at 36 % .. 5.0 deg NU at 13.8 %
  o.trim = clamp(1.0 + (36 - o.cg_tow) / 22.2 * 4.0, 0.5, 5.5);
  o.over_mtow = o.tow > MTOW(); o.over_mzfw = o.zfw > MZFW(); o.over_mlw = o.lw > MLW(); o.over_mrw = o.zfw + o.fuel > MRW();
  o.cg_fwd_zfw = cg_fwd_limit(o.zfw); o.cg_fwd_tow = cg_fwd_limit(o.tow); o.cg_fwd_lw = cg_fwd_limit(o.lw);
  const double aft = cg_aft_limit();
  o.cg_bad = o.cg_zfw < o.cg_fwd_zfw || o.cg_zfw > aft || o.cg_tow < o.cg_fwd_tow || o.cg_tow > aft || o.cg_lw < o.cg_fwd_lw || o.cg_lw > aft;
  o.hold_over = o.hold_fwd > HOLD_FWD + 0.5 || o.hold_aft > HOLD_AFT + 0.5;
}

void lb_live(LbLive &o) {
  o.tow = a_total.get() * LB;
  o.fuel = a_fuelw.get() * LB;
  o.zfw = o.tow - o.fuel;
  o.payload = 0;
  for (int i = 2; i < 7; i++) o.payload += a_st[i].get() * LB;
  o.cg = a_cg.get() * 100;
  double pax = 0;
  for (int i = 2; i < 5; i++) pax += a_st[i].get() * LB;
  o.pax = (int)std::lround(pax / (SET.pax_kg > 0 ? SET.pax_kg : 84));
}

int lb_zone_live(int k) { return k >= 0 && k < Z_N ? (int)std::lround(a_st[2 + k].get() * LB / (SET.pax_kg > 0 ? SET.pax_kg : 84)) : 0; }
double lb_hold_live(int k) { return a_st[k ? 6 : 5].get() * LB; }

// ---- apply ---------------------------------------------------------------------------------------------------------------
static void set_stations(const LbOut &o, double frac_pax, double frac_cargo) {
  a_st[0].set(CREW_KG / LB); a_st[1].set(CREW_KG / LB);
  for (int k = 0; k < Z_N; k++) a_st[2 + k].set(std::floor(o.zone[k] * frac_pax + 1e-6) * SET.pax_kg / LB);
  a_st[5].set(o.hold_fwd * frac_cargo / LB);
  a_st[6].set(o.hold_aft * frac_cargo / LB);
}
static void set_fuel(double kg) {
  kg = clamp(kg, 0, FUEL_MAX);
  a_fq[0].set(kg / 2 / KG_PER_GAL);
  a_fq[1].set(kg / 2 / KG_PER_GAL);
}
void lb_load_now() {
  LbOut o; lb_compute(PLAN, o);
  if (!stopped_on_ground()) { toast(T_WARN, "Loading is possible only on the ground, stopped"); return; }
  set_stations(o, 1, 1);
  set_fuel(o.fuel);
  FUEL_TGT = o.fuel;
  toast(T_OK, "Loaded: %d pax, ZFW %s, fuel %s, CG %.1f %% MAC", PLAN.pax, wfmt(o.zfw), wfmt(o.fuel), o.cg_tow);
}

static int g_board = 0;             // 1 boarding, 2 deboarding
static double g_prog = 0;           // 0..1
static LbOut g_bo;
void lb_board_start() {
  if (!stopped_on_ground()) { toast(T_WARN, "Boarding is possible only on the ground, stopped"); return; }
  lb_compute(PLAN, g_bo);
  g_board = 1; g_prog = 0;
  set_stations(g_bo, 0, 0);
  FUEL_TGT = g_bo.fuel;
  refuel_start(false);
  toast(T_INFO, "Boarding %d passengers, refuelling to %s", PLAN.pax, wfmt(g_bo.fuel));
}
void lb_deboard_start() {
  if (!stopped_on_ground()) { toast(T_WARN, "Deboarding is possible only on the ground, stopped"); return; }
  LbLive l; lb_live(l);
  Plan p = PLAN; p.pax = l.pax;
  lb_compute(p, g_bo);
  g_board = 2; g_prog = 0;
  toast(T_INFO, "Deboarding %d passengers", l.pax);
}
int lb_boarding() { return g_board; }
void lb_own_stop() { g_board = 0; }
void lb_plan_aboard(double frac_pax, double frac_cargo) { LbOut o; lb_compute(PLAN, o); set_stations(o, clamp(frac_pax, 0, 1), clamp(frac_cargo, 0, 1)); }
static double g_un[7];
void lb_unload_begin() { for (int i = 0; i < 7; i++) g_un[i] = a_st[i].get(); }
void lb_unload(double frac_pax, double frac_cargo) {
  const double one = SET.pax_kg / LB;
  for (int k = 2; k < 5; k++) a_st[k].set(frac_pax <= 0 ? 0 : std::floor(g_un[k] / one * clamp(frac_pax, 0, 1) + 0.5) * one);
  for (int k = 5; k < 7; k++) a_st[k].set(g_un[k] * clamp(frac_cargo, 0, 1));
}
double lb_board_progress() { return g_prog; }
void lb_update() {
  if (!g_board) return;
  if (!stopped_on_ground()) { g_board = 0; return; }
  const int n = g_board == 1 ? PLAN.pax : g_bo.zone[0] + g_bo.zone[1] + g_bo.zone[2];
  const double dur = std::fmax(20, n * 2.0);      // one passenger every 2 s through the forward airstair
  g_prog = std::fmin(1, g_prog + dt() / dur);
  const double f = g_board == 1 ? g_prog : 1 - g_prog;
  set_stations(g_bo, f, f);
  if (g_prog >= 1) {
    toast(T_OK, g_board == 1 ? "Boarding complete" : "Deboarding complete");
    g_board = 0;
  }
}

// ---- state slots (keep.h)
DH8D_KEEP(loading) {
  KEEP(PLAN.pax, PLAN.cargo, PLAN.fuel, PLAN.trip);
  if (!k.save) g_board = 0;
}
// ---- end of state slots

}  // namespace efb
}  // namespace dh8d
