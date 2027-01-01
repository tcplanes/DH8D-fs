// dh8d-fs EFB: take-off and landing data for the DH8D-fs: speeds, torque, runway limits, non-normal landing configurations.
// The laws are in ../perf_law.h (speeds, distances, masses) and ../pwr.h (torque), shared with the speed card and the FADEC.
// Published to L:vars for the PFD / ED bugs:
//   L:DH8D_PERF_V1 / VR / V2 / VFRI / VCLB (kt), L:DH8D_PERF_TO_FLAP, L:DH8D_PERF_TQ_TO / TQ_MTOP / TQ_MCL (% torque),
//   L:DH8D_PERF_TO_TRIM (deg NU), L:DH8D_PERF_TO_SET (1 = takeoff data sent), L:DH8D_PERF_VREF / VAPP / VGA (kt),
//   L:DH8D_PERF_LDG_FLAP, L:DH8D_PERF_LDG_SET (1 = landing data sent). Values stay 0 until the crew sends them.
#include <cmath>
#include <cstdarg>
#include <cstdio>
#include <cstring>
#include "efb.h"
#include "../keep.h"
#include "../perf_law.h"
#include "../eng_law.h"
#include "../../sys/avx/avx.h"
#include "../../sys/avx/fms_ctx.h"

namespace dh8d {
namespace efb {

PerfIn PIN = {26000, 0, 15, 1013, 0, 5, false, false, true, 24500, 0, 15, 0, 0, 35, false, 0, 0, RC_DRY, RC_DRY, false, 0};
PerfOut POUT;
bool PERF_TO_SENT = false, PERF_LDG_SENT = false;
static PerfOut SENT;
static PerfIn SENT_IN;

const char *const kRwyCond[RC_N] = {"Dry", "Wet", "Contam <=3 mm", "Contam <=6 mm", "Contam <=9 mm", "Contam <=12 mm", "Contam <=15 mm", "Compact snow", "Wet ice"};
static const double kXwMax[RC_N] = {32, 32, 14, 14, 14, 14, 14, 20, 0};       // crosswind limits (kt); wet ice / poor braking: not permitted

#define FL(a, b, c, d, e) ((a) | (b) << 1 | (c) << 2 | (d) << 3 | (e) << 4)
const LdgCfg kLdgCfg[] = {
  {"Normal", FL(0, 0, 1, 1, 1), {0, 0, 0, 0, 0}, {25, 20, 20, 20, 15}, {1, 1, 1, 1, 1}, {1, 1, 1.25f, 1.25f, 1.20f}},
  {"One engine inoperative", FL(0, 0, 1, 1, 1), {0, 0, 0, 0, 0}, {25, 20, 20, 20, 15}, {1, 1, 1.40f, 1.40f, 1.50f}, {1, 1, 1.75f, 1.75f, 1.80f}},
  {"PEC / prop overspeed / ground range", FL(0, 0, 1, 1, 1), {0, 0, 0, 0, 0}, {25, 20, 20, 20, 15}, {1, 1, 1.35f, 1.35f, 1.35f}, {1, 1, 1.69f, 1.69f, 1.62f}},
  {"Roll spoiler pushed off / GND", FL(0, 0, 1, 1, 1), {0, 0, 0, 0, 0}, {25, 20, 20, 20, 15}, {1, 1, 1.35f, 1.35f, 1.35f}, {1, 1, 1.69f, 1.69f, 1.62f}},
  {"Roll spoiler stuck up (1.3 VSR)", FL(0, 0, 1, 1, 1), {0, 0, 6, 6, 6}, {25, 20, 26, 26, 21}, {1, 1, 1.50f, 1.50f, 1.50f}, {1, 1, 1.89f, 1.89f, 1.80f}},
  {"Roll spoiler hydraulics", FL(0, 0, 1, 1, 1), {0, 0, 10, 10, 10}, {25, 20, 20, 20, 25}, {1, 1, 1.50f, 1.50f, 1.50f}, {1, 1, 1.69f, 1.69f, 1.80f}},
  {"Roll jam / spoiler cable", FL(0, 0, 1, 1, 0), {0, 0, 0, 0, 0}, {25, 20, 20, 20, 15}, {1, 1, 1.40f, 1.40f, 1}, {1, 1, 1.75f, 1.75f, 1}},
  {"Pitch jam", FL(0, 0, 1, 1, 0), {0, 0, 0, 0, 0}, {25, 20, 20, 20, 15}, {1, 1, 1.35f, 1.35f, 1}, {1, 1, 1.69f, 1.69f, 1}},
  {"Rudder jam", FL(0, 0, 1, 1, 1), {0, 0, 0, 0, 0}, {25, 20, 20, 20, 15}, {1, 1, 1.40f, 1.40f, 1.40f}, {1, 1, 1.40f, 1.40f, 1.40f}},
  {"Air data lost / pitot isolation", FL(0, 0, 0, 1, 0), {0, 0, 0, 5, 0}, {25, 20, 20, 25, 15}, {1, 1, 1, 1.45f, 1}, {1, 1, 1, 1.80f, 1}},
  {"Flaps stuck at 0 or 5", FL(1, 1, 0, 0, 0), {0, 0, 0, 0, 0}, {25, 20, 20, 20, 15}, {2.0f, 2.0f, 1, 1, 1}, {2.5f, 2.5f, 1, 1, 1}},
  {"No. 1 + No. 2 or No. 1 hydraulics lost", FL(1, 1, 1, 1, 1), {10, 10, 10, 10, 10}, {25, 25, 20, 20, 25}, {2.65f, 2.65f, 1.85f, 1.85f, 1.85f}, {2.90f, 2.90f, 2.10f, 2.10f, 2.20f}},
  {"No. 2 hydraulics lost / low quantity", FL(0, 0, 1, 1, 1), {0, 0, 10, 10, 10}, {25, 20, 20, 20, 25}, {1, 1, 1.85f, 1.85f, 1.85f}, {1, 1, 2.10f, 2.10f, 2.20f}},
  {"Anti-skid caution", FL(0, 0, 1, 1, 1), {0, 0, 0, 0, 0}, {25, 20, 20, 20, 15}, {1, 1, 1.70f, 1.70f, 1.70f}, {1, 1, 2.10f, 2.10f, 2.0f}},
  {"De-ice pressure (boots)", FL(0, 0, 1, 1, 0), {0, 30, 30, 25, 0}, {0, 30, 30, 25, 0}, {1, 1, 1.80f, 1.80f, 1}, {1, 1, 1.80f, 1.80f, 1}},
};
#undef FL
const int kLdgCfgN = (int)(sizeof kLdgCfg / sizeof kLdgCfg[0]);
int flap_idx(int flap) { return flap >= 35 ? 4 : flap >= 15 ? 3 : flap >= 10 ? 2 : flap >= 5 ? 1 : 0; }

static double press_alt(double elev, double qnh) { return elev + (1013.25 - (qnh > 900 ? qnh : 1013.25)) * 27; }
static void warn(char (*w)[72], int &n, const char *fmt, ...) __attribute__((format(printf, 3, 4)));
static void warn(char (*w)[72], int &n, const char *fmt, ...) {
  if (n >= 10) return;
  va_list a; va_start(a, fmt); std::vsnprintf(w[n++], 72, fmt, a); va_end(a);
}

// ---- conditions ---------------------------------------------------------------------------------------------
const Contam kContam[kContamN] = {{"By class", 0, 0}, {"Loose snow", .20, .35}, {"Wet snow", .35, .50}, {"Slush", .35, .85}, {"Wet slush", .85, 1}, {"Standing water", 1, 1}};
static double wed_of(const PerfCond &c, int s) {
  if (c.kind[s] <= 0 || c.kind[s] >= kContamN) return 0;
  const Contam &k = kContam[c.kind[s]];
  return law::wed_mm(std::fmax(c.depth[s], 0), c.sg[s] > 0 ? clamp(c.sg[s], k.lo, k.hi) : k.hi, s == 0);   // gravity not reported: the highest of the kind
}
int perf_rwy_cond(const PerfIn &in, int s) {
  if (in.c.kind[s] <= 0) return s ? in.l_rwy : in.to_rwy;
  return RC_CONT3 + (int)clamp(std::ceil(wed_of(in.c, s) / 3 - 1e-6) - 1, 0, 4);
}
void perf_cond_default(int s, int kind) {
  PIN.c.kind[s] = kind; PIN.c.depth[s] = kind ? PIN.c.depth[s] > 0 ? PIN.c.depth[s] : 3 : 0; PIN.c.sg[s] = kind ? kContam[kind].hi : 0;
}
void perf_cond_text(int s, char *b, int n, float maxw) {
  const PerfCond &c = PIN.c;
  char it[16][40]; int k = 0, rest = 0;
  const auto add = [&](bool on, const char *t) { if (on && k < 16) std::snprintf(it[k++], sizeof it[0], "%s", t); };
  if (s == 0) add(c.line != 0, c.line == 2 ? "180 deg line-up" : "90 deg line-up");
  else add(c.appr != AP_NORMAL, c.appr == AP_NP850 ? "850 rpm landing" : c.appr == AP_STEEP ? "Steep approach" : c.appr == AP_CAT2 ? "CAT II" : "CAT II by hand");
  add(c.surf[s] != 0, c.surf[s] == SF_RESTR ? "Unpaved, restricted" : "Unpaved");
  if (c.kind[s]) { char t[40]; std::snprintf(t, sizeof t, "%s %.1f mm WED", kContam[c.kind[s]].name, wed_of(c, s)); add(true, t); }
  if (c.slope[s]) { char t[40]; std::snprintf(t, sizeof t, "Slope %+.1f %%", c.slope[s]); add(true, t); }
  add(s == 0 && c.maxp, "Uptrim off");
  add(c.mel & MEL_NWS, "NWS inop"); add(c.mel & MEL_SPLR, "Spoilers inop"); add(c.mel & MEL_ASKID, "Anti-skid inop"); add(c.mel & MEL_GEAR, "Gear down");
  add(c.tw20, "Tailwind to 20 kt"); add(c.fair != 0, "Gear fairings"); add(c.cdl & CDL_BOOT, "De-ice boot"); add(c.cdl & CDL_NDOOR, "Nose gear door");
  add(c.cdl & CDL_SEAL, "Flap seal"); add(c.cdl & CDL_STAIR, "Aft stair");
  b[0] = 0;
  for (int i = 0; i < k; i++) {
    char t[200]; std::snprintf(t, sizeof t, "%s%s%s", b, i ? ", " : "", it[i]);
    if ((int)std::strlen(t) >= n - 6 || ui::text_w(t, 22) > maxw - 40) { rest = k - i; break; }
    std::snprintf(b, n, "%s", t);
  }
  if (rest) { const int l = (int)std::strlen(b); std::snprintf(b + l, n - l, ", +%d", rest); }
}
// operating limits: what is not permitted under the chosen conditions. They come before the other messages.
static void limits_to(const PerfIn &in, double pa, PerfOut &o) {
  const PerfCond &c = in.c;
  const auto no = [&](bool b, const char *fmt, auto... a) { if (b && o.nwarn_to < 10) { warn(o.warn_to, o.nwarn_to, fmt, a...); o.nhard_to++; } };
  const int r = in.to_rwy, fi = flap_idx(in.to_flap), s = c.surf[0];
  const bool contam = r >= RC_CONT3, loose = contam && r <= RC_CONT15;
  const double isa = 15 - 2 * std::fmax(0, pa) / 1000, tail = -in.wind_hw, across = std::fabs(in.xw);
  no(pa > 10000, "Airport above 10 000 ft pressure altitude");
  no(loose && pa > 6000, "Contaminated runway above 6000 ft");
  no(o.wed[0] > 0 && c.depth[0] > 60, "Contaminant %.0f mm deep, limit 60 mm", c.depth[0]);
  no(o.wed[0] > 15.05, "Water equivalent %.1f mm, limit 15 mm", o.wed[0]);
  no(across > kXwMax[r], r == RC_ICE ? "Wet ice: no crosswind permitted" : "Crosswind above %.0f kt", kXwMax[r]);
  if (tail > 10 && c.tw20) {
    const char *why = fi < 2 ? "flap 10 or 15 only" : contam ? "not on a contaminated runway" : s ? "not on an unpaved runway" : c.mel & MEL_BRK ? "not with inoperative systems" : in.to_reduced ? "no reduced power" :
      !in.bleeds_off ? "bleeds off only" : in.to_ice == 2 ? "no icing below 1000 ft" : nullptr;
    no(why, "Tailwind above 10 kt: %s", why);
    no(!why && tail > 20, "Tailwind above 20 kt");
  } else no(tail > (r == RC_ICE ? 0 : 10), "Tailwind above %.0f kt", r == RC_ICE ? 0.0 : 10.0);
  if (c.mel & MEL_GEAR) {
    no(contam, "Gear down: no contaminated runway");
    no(in.to_ice, "Gear down: no icing conditions");
    no(!in.bleeds_off, "Gear down: bleeds off only");
    no(in.to_reduced, "Gear down: no reduced power");
    no(c.maxp, "Gear down: uptrim must work");
    no(c.fair || c.cdl & CDL_NDOOR, "Gear down: all gear doors and fairings needed");
  }
  no(in.oat > std::fmin(50, isa + 35) || in.oat < -54, "OAT outside -54 C .. +50 C / ISA+35");
  no(std::fabs(in.slope) > 2.05, "Runway slope above 2 %%");
  no(!in.bleeds_off && in.oat + 11 > std::fmin(50, isa + 35), "Bleed-on takeoff: OAT + 11 above +50 C / ISA+35");
  no(in.to_reduced && !in.bleeds_off, "Reduced power: bleeds off only");
  no(in.to_reduced && contam, "No reduced power on a contaminated runway");
  no(c.maxp && in.to_reduced, "Uptrim off: no reduced power");
  no(c.maxp && !in.bleeds_off, "Uptrim off: bleeds off only");
  no(c.mel & MEL_NWS && r != RC_DRY, "Nose wheel steering inop: dry runway only");
  no(c.mel & MEL_NWS && across > 25, "Nose wheel steering inop: crosswind above 25 kt");
  no(c.mel & MEL_NWS && c.mel & MEL_ASKID, "Nose wheel steering and anti-skid both inop");
  no(c.mel & MEL_SPLR && contam, "Flight spoilers inop: no contaminated runway");
  no(c.mel & MEL_ASKID && r != RC_DRY, "Anti-skid inop: dry runway only");
  no(c.mel & MEL_ASKID && in.to_reduced, "Anti-skid inop: no reduced power");
  if (s) {
    no(fi != 3, "Unpaved runway: takeoff with flap 15 only");
    no(contam, "Unpaved runway: not when contaminated");
    no(c.mel & MEL_BRK, "Unpaved runway: not with inoperative systems");
    no(in.to_reduced, "Unpaved runway: no reduced power");
    no(!in.bleeds_off, "Unpaved runway: bleeds off only");
    no(in.oat > isa + 25, "Unpaved runway: OAT above ISA+25");
    no(s == SF_RESTR && pa > 5000, "Restricted unpaved runway above 5000 ft");
    no(s == SF_RESTR && std::fabs(in.slope) > 0.5, "Restricted unpaved runway: slope above 0.5 %%");
    no(s == SF_RESTR && tail > 0, "Restricted unpaved runway: no tailwind");
  }
  no(c.cdl & CDL_BOOT && in.to_ice, "De-ice boot missing: no icing conditions");
}
static void limits_ldg(const PerfIn &in, double pa, PerfOut &o) {
  const PerfCond &c = in.c;
  const auto no = [&](bool b, const char *fmt, auto... a) { if (b && o.nwarn_ldg < 10) { warn(o.warn_ldg, o.nwarn_ldg, fmt, a...); o.nhard_ldg++; } };
  const int r = in.l_rwy, fi = flap_idx(in.ldg_flap), s = c.surf[1];
  const bool contam = r >= RC_CONT3, loose = contam && r <= RC_CONT15, steep = c.appr == AP_STEEP, cat2 = c.appr == AP_CAT2 || c.appr == AP_CAT2_MAN;
  const double isa = 15 - 2 * pa / 1000, tail = -in.l_wind, across = std::fabs(in.l_xw), cx = c.appr == AP_CAT2 ? 18 : 10, xm = std::fmin(kXwMax[r], cat2 ? cx : in.l_cfg ? 20 : 32);
  no(pa > 10000, "Airport above 10 000 ft");
  no(loose && pa > 6000, "Contaminated runway above 6000 ft");
  no(o.wed[1] > 0 && c.depth[1] > 60, "Contaminant %.0f mm deep, limit 60 mm", c.depth[1]);
  no(o.wed[1] > 15.05, "Water equivalent %.1f mm, limit 15 mm", o.wed[1]);
  no(across > xm, r == RC_ICE ? "Wet ice: no crosswind permitted" : cat2 ? "CAT II: crosswind above %.0f kt" : "Crosswind above %.0f kt", xm);
  no(c.appr == AP_CAT2 && in.l_wind > 24, "CAT II: headwind above 24 kt");
  no(c.appr == AP_CAT2_MAN && in.l_wind > 10, "CAT II by hand: headwind above 10 kt");
  no(cat2 && fi != 2 && fi != 3, "CAT II: flap 10 or 15 only");
  if (tail > 10 && c.tw20 && !steep) {
    const char *why = c.appr == AP_NP850 ? "not with 850 rpm" : fi != 4 ? "flap 35 only" : contam ? "not on a contaminated runway" : s ? "not on an unpaved runway" : c.mel & MEL_BRK ? "not with inoperative systems" : cat2 ? "not for CAT II" : nullptr;
    no(why, "Tailwind above 10 kt: %s", why);
    no(!why && tail > 20, "Tailwind above 20 kt");
  } else no(tail > (r == RC_ICE ? 0 : steep ? 5 : 10), "Tailwind above %.0f kt", r == RC_ICE ? 0.0 : steep ? 5.0 : 10.0);
  no(in.l_oat > std::fmin(50, isa + 35) || in.l_oat < -54, "Landing OAT outside -54 C .. +50 C / ISA+35");
  no(std::fabs(in.l_slope) > 2.05, "Runway slope above 2 %%");
  if (steep) {
    no(fi != 4, "Steep approach: flap 35 only");
    no(in.lw > 26308, "Steep approach: landing weight above %s", wfmt(26308));
    no(pa > 5000, "Steep approach: airport above 5000 ft");
    no(std::fabs(in.l_slope) > 0.5, "Steep approach: runway slope above 0.5 %%");
    no(contam, "Steep approach: no contaminated runway");
    no(s, "Steep approach: no unpaved runway");
    no(c.mel & (MEL_SPLR | MEL_ASKID), "Steep approach: spoilers and anti-skid must work");
    no(in.l_cfg == 1, "Steep approach: not with one engine");
  }
  if (c.appr == AP_NP850) {
    no(contam, "850 rpm: no contaminated runway");
    no(s, "850 rpm: no unpaved runway");
    no(c.mel & (MEL_SPLR | MEL_ASKID), "850 rpm: spoilers and anti-skid must work");
    no(c.mel & MEL_GEAR, "850 rpm: not with the gear down all the way");
  }
  if (c.mel & MEL_GEAR) {
    no(in.ldg_ice, "Gear down: no icing conditions");
    no(c.fair || c.cdl & CDL_NDOOR, "Gear down: all gear doors and fairings needed");
  }
  no(c.mel & MEL_NWS && r != RC_DRY, "Nose wheel steering inop: dry runway only");
  no(c.mel & MEL_NWS && across > 25, "Nose wheel steering inop: crosswind above 25 kt");
  no(c.mel & MEL_NWS && c.mel & MEL_ASKID, "Nose wheel steering and anti-skid both inop");
  no(c.mel & MEL_SPLR && contam, "Flight spoilers inop: no contaminated runway");
  no(c.mel & MEL_ASKID && r != RC_DRY, "Anti-skid inop: dry runway only");
  if (s) {
    no(fi != 4, "Unpaved runway: landing with flap 35 only");
    no(contam, "Unpaved runway: not when contaminated");
    no(c.mel & MEL_BRK, "Unpaved runway: not with inoperative systems");
    no(in.l_oat > isa + 25, "Unpaved runway: OAT above ISA+25");
    no(s == SF_RESTR && pa > 5000, "Restricted unpaved runway above 5000 ft");
    no(s == SF_RESTR && std::fabs(in.l_slope) > 0.5, "Restricted unpaved runway: slope above 0.5 %%");
    no(s == SF_RESTR && tail > 0, "Restricted unpaved runway: no tailwind");
  }
  no(c.cdl & CDL_BOOT && in.ldg_ice, "De-ice boot missing: no icing conditions");
}
// the distances end here: steep runway, inoperative brakes or spoilers on such a runway, too much water, snow or slush
static bool no_figures(const PerfCond &c, int s, int rwy, double wed, double slope) {
  return std::fabs(slope) > 2.05 || (c.mel & MEL_ASKID && rwy != RC_DRY) || (c.mel & MEL_SPLR && rwy >= RC_CONT3) || wed > 15.05 || (c.kind[s] && c.depth[s] > 60);
}
// what the missing parts ask of the crew
static void notes(const PerfCond &c, int s, char (*w)[72], int &n) {
  if (c.mel & MEL_GEAR) warn(w, n, s ? "Gear down: bleeds off for the landing" : "Gear down: 215 KIAS and 20 000 ft at most");
  if (c.surf[s]) warn(w, n, "Unpaved runway: no reverse, bypass doors open");
  if (c.cdl & CDL_NDOOR) warn(w, n, "Nose gear door missing: 190 KIAS maximum");
  if (c.cdl & CDL_SEAL) warn(w, n, "Flap seal missing: at least 1.23 VSR, two days at most");
  if (c.cdl & CDL_STAIR) warn(w, n, "Aft stair missing: empty weight %s less", wfmt(28.6));
}

// ---- runways ------------------------------------------------------------------------------------------------
PerfRwy PRW[2] = {{"", "", -1, 0, false, NAN, NAN, NAN, NAN, 0}, {"", "", -1, 0, false, NAN, NAN, NAN, NAN, 0}};
namespace fms = dh8::avx::fms;
static char g_plan_rw[2][16] = {"", ""};   // airport + runway the plan asked for last: a new one is taken over, a runway chosen here stays
static void wind_apply(int s) {
  PerfRwy &r = PRW[s];
  if (r.k < 0 || r.manual || std::isnan(r.hdg) || std::isnan(r.wspd) || r.wspd < 0) return;
  double hw = 0, xw = r.wspd;                                                       // variable wind: no headwind, all of it across
  if (!std::isnan(r.wdir)) { const double a = (r.wdir - r.hdg) * 0.017453292519943295; hw = r.wspd * std::cos(a); xw = std::fabs(r.wspd * std::sin(a)); }
  hw = std::round(hw); xw = std::round(xw);
  if (s == 0) { PIN.wind_hw = clamp(hw, -20, 50); PIN.xw = clamp(xw, 0, 40); } else { PIN.l_wind = clamp(hw, -20, 60); PIN.l_xw = clamp(xw, 0, 40); }
}
void perf_wind(int s, double wdir, double wspd) { PRW[s].wdir = wdir; PRW[s].wspd = wspd; wind_apply(s); }
static bool rwy_take(int s, int k) {
  PerfRwy &r = PRW[s];
  const char *id[48]; const int n = fms::runway_list(r.icao, id, 48);
  r.n = n;
  if (k < 0 || k >= n) return false;
  char rw[8]; std::snprintf(rw, sizeof rw, "%s", id[k]);
  dh8::avx::navdb::CifpRwy *q = nullptr;
  if (!fms::get_runway(r.icao, rw, &q) || !q) return false;
  std::snprintf(r.id, sizeof r.id, "%s", !std::strncmp(rw, "RW", 2) ? rw + 2 : rw);
  if (k != r.k) PIN.c.slope[s] = 0;                                                 // the slope by hand belongs to the runway left
  r.k = k; r.len = q->len; r.hdg = q->hdg; r.elev = q->elev; r.slope = 0;
  // slope: elevation of the opposite threshold
  int num = 0; char side = 0;
  if (!std::isnan(r.elev) && r.elev > -1500 && r.len > 300 && std::sscanf(r.id, "%d%c", &num, &side) >= 1) {
    char opp[8]; std::snprintf(opp, sizeof opp, "RW%02d%c", num > 18 ? num - 18 : num + 18, side == 'L' ? 'R' : side == 'R' ? 'L' : side);
    dh8::avx::navdb::CifpRwy *o = nullptr;
    if ((fms::get_runway(r.icao, opp, &o) || fms::get_runway(r.icao, opp + 2, &o)) && o && !std::isnan(o->elev) && o->elev > -1500)
      r.slope = clamp((o->elev - r.elev) * 0.3048 / r.len * 100, -5, 5);
  }
  (s ? PIN.l_slope : PIN.slope) = r.slope;
  if (!s) PIN.ob_h = PIN.ob_d = 0;                                                  // the obstacle belongs to the runway left
  if (!std::isnan(r.elev) && r.elev > -1500) (s ? PIN.l_elev_ft : PIN.elev_ft) = r.elev;
  wind_apply(s);
  return true;
}
void perf_rwy_step(int s, int d) {
  PerfRwy &r = PRW[s];
  if (r.n < 1) return;
  r.manual = false;
  rwy_take(s, r.k < 0 ? 0 : (r.k + d + r.n) % r.n);
}
void perf_rwy_update() {
  const fms::Fpl &f = fms::fms_inst(1).fpl;
  for (int s = 0; s < 2; s++) {
    PerfRwy &r = PRW[s];
    char ap[8] = "", rw[8] = "";
    const bool has = s ? f.has_dest : f.has_orig;
    if (has) { std::snprintf(ap, sizeof ap, "%s", (s ? f.dest : f.orig).id.c()); std::snprintf(rw, sizeof rw, "%s", (s ? f.arr.rwy : f.dep.rwy).c()); }
    else if (OFP_ok) std::snprintf(ap, sizeof ap, "%s", s ? OFP.dest : OFP.orig);
    if (!rw[0] && OFP_ok && !std::strcmp(ap, s ? OFP.dest : OFP.orig)) std::snprintf(rw, sizeof rw, "%s", s ? OFP.dest_rwy : OFP.orig_rwy);
    if (!ap[0]) continue;                                                            // no plan (any more): keep what is on the page
    const char *rn = !std::strncmp(rw, "RW", 2) ? rw + 2 : rw;
    char key[16]; std::snprintf(key, sizeof key, "%s/%s", ap, rn);
    if (std::strcmp(ap, r.icao)) { std::snprintf(r.icao, sizeof r.icao, "%s", ap); r.k = -1; r.n = 0; r.id[0] = 0; r.len = r.hdg = r.elev = NAN; r.manual = false; r.wdir = NAN; r.wspd = NAN; g_plan_rw[s][0] = 0; }
    if (r.k >= 0 && !std::strcmp(key, g_plan_rw[s])) continue;
    const char *id[48]; const int n = fms::runway_list(r.icao, id, 48);              // 0 while the airport file is being read
    r.n = n;
    if (n < 1) continue;
    int k = -1;
    for (int i = 0; i < n && k < 0; i++) if (rn[0] && !std::strcmp(!std::strncmp(id[i], "RW", 2) ? id[i] + 2 : id[i], rn)) k = i;
    if (k < 0 && r.k < 0) k = 0;                                                     // no runway in the plan yet: the first one, to choose from
    if (k >= 0) rwy_take(s, k);
    std::snprintf(g_plan_rw[s], sizeof g_plan_rw[s], "%s", key);
  }
}

static double to_need(const PerfIn &in, int fi, double W, double oat, double pa, double q, double kf, double *asd = nullptr, double *ref = nullptr) {
  const double short_v1 = in.to_rwy == RC_WET ? law::v1_min(fi) - (law::vr(fi, W, in.oat, pa) - (in.wind_hw >= 0 ? 8 - 0.1 * in.wind_hw : 8 - 0.3 * in.wind_hw)) : 0;
  const double a = kf * law::runway_m(1, fi, law::field_m(1, fi, W, oat, pa, q), in.wind_hw, in.slope, in.to_rwy, short_v1);
  const double t = kf * law::runway_m(0, fi, law::field_m(0, fi, W, oat, pa, q), in.wind_hw, in.slope, in.to_rwy);
  const PerfCond &c = in.c;
  const double brk = (c.mel & MEL_SPLR ? fi <= 1 ? 0.97 : fi == 2 ? 0.96 : 0.95 : 1) * (c.mel & MEL_ASKID ? 0.74 : 1), nws = c.mel & MEL_NWS ? 61 : 0;
  const double as = a / brk + nws + (c.line ? law::lineup_m(c.line == 2, c.steer, true) : 0), lt = nws + (c.line ? law::lineup_m(c.line == 2, c.steer, false) : 0);
  if (asd) *asd = as;
  if (ref) *ref = std::fmax(a, t) + lt;
  return std::fmax(as, t + lt);
}
static double mel_ldf(int mel, int li) { return (mel & MEL_SPLR ? li <= 2 ? 1.08 : li == 3 ? 1.15 : 1.20 : 1) * (mel & MEL_ASKID ? 1.65 : 1); }
// landing: *act = distance without operational factor, returns the runway needed
static double ldg_need(const PerfIn &in, const LdgCfg &cf, int li, double W, double pa, double wed, double *act = nullptr) {
  const double base = law::landing_m(li < 2 ? 4 : li, W, pa), d = law::landing_ws(base, in.l_wind, in.l_slope);   // flap 0 / 5: flap 35 distance x its factor
  double f = in.ldg_ice ? cf.ldfi[li] : cf.ldf[li];
  if (in.l_cfg != 0) {                                                          // failure: factor of the configuration, of the higher VREF and of a wet runway
    f *= (in.l_rwy == RC_DRY ? 1.0 : 1.5) + (in.ldg_ice ? 0 : 0.02 * std::fmin(cf.add[li], 15));
    if (act) *act = d * f;
    return d * f;
  }
  // flight spoilers or anti-skid inoperative: longer actual distance, smaller share of the runway for the dispatch
  const int k = li <= 2 ? 0 : li == 3 ? 1 : 2;
  static const double kSplr[3] = {0.92, 0.86, 0.83};
  const double fd = f / ((in.c.mel & MEL_SPLR ? kSplr[k] : 1) * (in.c.mel & MEL_ASKID ? 0.60 : 1));
  f *= mel_ldf(in.c.mel, li);
  const double sum = d * f + law::landing_add(li, d * f, in.l_rwy, 0, wed > 0 ? wed : -1);
  if (act) *act = sum;
  return std::fmax(sum * 1.15, law::dispatch_m(base * fd, in.l_wind, in.l_slope, in.l_rwy != RC_DRY));
}
template <class F> static double mass_for(double len, F need) {                 // largest mass (kg) for a runway length
  double lo = 14, hi = 31;
  if (need(lo) > len) return 0;
  for (int i = 0; i < 14; i++) { const double m = (lo + hi) / 2; (need(m) <= len ? lo : hi) = m; }
  return lo * 1000;
}

void perf_compute(const PerfIn &in0, PerfOut &o) {
  const bool own = &in0 == &PIN;
  PerfIn in = in0;
  in.to_rwy = perf_rwy_cond(in0, 0); in.l_rwy = perf_rwy_cond(in0, 1);
  if (in.c.slope[0]) in.slope = in.c.slope[0]; else if (own && PRW[0].manual) in.slope = 0;
  if (in.c.slope[1]) in.l_slope = in.c.slope[1]; else if (own && PRW[1].manual) in.l_slope = 0;
  o.wed[0] = wed_of(in.c, 0); o.wed[1] = wed_of(in.c, 1);
  o.nwarn_to = o.nwarn_ldg = o.nhard_to = o.nhard_ldg = 0;
  static const double kFair[4] = {0, 160, 340, 450};
  const double pen = kFair[in.c.fair & 3], kg = pen / 1000;                       // missing gear fairings: performance as if that much heavier
  static const double kGearTo[4] = {5215, 5215, 4080, 3400}, kGearLdg[4] = {4310, 4310, 3855, 3400}, kGearGr[4] = {2.3, 2.3, 2.1, 2.0};   // landing gear down: by take-off / approach flap
  const bool gear = in.c.mel & MEL_GEAR;
  // ---- takeoff
  const double wt = clamp(in.tow, 14000, 31000) / 1000.0;
  const double pa = press_alt(in.elev_ft, in.qnh);
  const int fi = flap_idx(in.to_flap);
  static const double kVFE[5] = {245, 200, 181, 172, 158};
  double vr = law::vr(fi, wt, in.oat, pa), v2 = std::fmax(law::v2(fi, wt, in.oat, pa), vr), v1 = vr;   // V1 = VR on a dry runway
  if (in.to_rwy == RC_WET) v1 = std::fmax(v1 - (in.wind_hw >= 0 ? 8 - 0.1 * in.wind_hw : 8 - 0.3 * in.wind_hw), law::v1_min(fi));   // wet: lower V1
  if (in.to_deiced) {                                                           // de-/anti-icing fluid: +7 / +5 / +2 kt by weight
    const double lo = fi == 1 ? 22680 : 23360, hi = fi == 1 ? 27443 : 28577;
    const double add = in.tow < lo ? 7 : in.tow <= hi ? 5 : 2;
    v1 += add; vr += add; v2 += add;
  }
  o.v1 = std::round(std::fmin(v1, vr)); o.vr = std::round(vr); o.v2 = std::round(v2);
  o.vfri = std::round(std::fmax(law::vfr(fi, wt), v2));
  o.vclb = std::round(law::vfto(wt) + (in.to_ice ? 20 : 0));                      // flap 0; icing: + 20 kt
  // torque: the ratings of the FADEC (pwr.h). Reduced power = the allowed minimum, 90 % of NTOP, bleeds off and runway not contaminated only
  const double ntop = ntop_torque(in.oat, pa, !in.bleeds_off);
  const bool contam = in.to_rwy >= RC_CONT3;
  const bool reduced = in.to_reduced && !contam && in.bleeds_off;
  o.tq_to = std::round((reduced ? ntop * 0.9 : ntop) * 10) / 10;
  o.tq_mtop = std::round(mtop_torque(in.oat, pa, !in.bleeds_off) * 10) / 10;
  o.tq_mcl = std::round(mcl_torque(in.oat, pa) * 10) / 10;
  LbOut lb; lb_compute(PLAN, lb);
  o.trim = std::round(lb.trim * 10) / 10;
  // distances and climb limits: a bleed-on take-off counts as OAT + 11 C, reduced power by its torque; fluid + 15 / 10 / 5 %
  const double oat_p = in.bleeds_off ? in.oat : std::fmin(in.oat + 11, 50), q = law::ln_ntop(oat_p, pa) + (reduced ? std::log(0.9) : 0);
  const double wp = wt + kg, kf = !in.to_deiced ? 1 : in.tow < (fi == 1 ? 22680 : 23360) ? 1.15 : in.tow <= (fi == 1 ? 27443 : 28577) ? 1.10 : 1.05;
  double asd = 0, ref = 0;
  o.tod_m = std::ceil(to_need(in, fi, wp, oat_p, pa, q, kf, &asd, &ref) / 5) * 5; o.asd_m = std::ceil(asd / 5) * 5;
  const bool nd = -in.wind_hw > 10 || in.c.surf[0] || in.c.maxp || no_figures(in.c, 0, in.to_rwy, o.wed[0], in.slope);   // no distances above 10 kt tailwind, on unpaved runways and with the uptrim off
  if (nd) o.tod_m = o.asd_m = 0;
  static const double kIceHi[4] = {1.540, 1.540, 0.590, 0.790};                   // icing below 1000 ft: further reduction (t) at a high airport
  const double low = law::wat_ice(fi, oat_p, pa) - (pa > (fi == 3 ? 5500 : 7500) ? kIceHi[fi] : 0);
  o.mto_clb = std::round((in.to_ice == 2 ? low : law::wat_to(fi, oat_p, pa, in.to_ice != 0)) * 100) * 10 - pen - (gear ? kGearTo[fi & 3] : 0);
  o.gr_to = law::grad_to(fi, wp, oat_p, pa) - (in.to_ice == 2 && fi > 1 ? 0.4 : in.to_ice ? 0.3 : 0) - (gear ? kGearGr[fi & 3] : 0);
  o.mto_rwy = own && !nd && PRW[0].k >= 0 && !PRW[0].manual && PRW[0].len > 0 ? mass_for(PRW[0].len, [&](double W) { return to_need(in, fi, W + kg, oat_p, pa, q, kf); }) : 0;
  // obstacle: distance from the end of the take-off distance (no runway known: the entered distance counts from there); icing: 300 ft higher
  // when the acceleration height is above 400 ft
  const double left = own && !nd && PRW[0].k >= 0 && !PRW[0].manual && PRW[0].len > 0 ? PRW[0].len - std::ceil(ref / 5) * 5 : 0, ob = in.ob_h > 0 && in.to_ice && in.ob_h > 365 ? in.ob_h + 300 : in.ob_h;
  o.gr_obs = law::grad_need(fi, ob, in.ob_d + left);
  o.mto_obs = 0;
  if (in.ob_h > 0) {
    double lo = 14, hi = 31;
    for (int i = 0; i < 14; i++) { const double m = (lo + hi) / 2; (law::grad_to(fi, m + kg, oat_p, pa) - (law::grad_to(fi, wp, oat_p, pa) - o.gr_to) >= o.gr_obs ? lo : hi) = m; }
    o.mto_obs = lo > 14 ? std::round(lo * 100) * 10 : 0;
  }
  const double be = law::brake_ws(0, law::brake_e(0, fi, wp, in.oat, std::fmax(pa, 0)), in.wind_hw, in.slope) * (kf > 1.12 ? 1.10 : kf > 1.07 ? 1.05 : kf > 1 ? 1.03 : 1);
  o.be_to = nd ? 0 : be / law::kBrakeMax[0] * 100;
  // takeoff limits
  limits_to(in, pa, o);
  if (own && PRW[0].k >= 0 && !PRW[0].manual && o.tod_m > PRW[0].len) warn(o.warn_to, o.nwarn_to, "Runway too short: %.0f m missing", o.tod_m - PRW[0].len);
  if (in.tow > o.mto_clb + 1) warn(o.warn_to, o.nwarn_to, "TOW above the climb limit %s", wfmt(o.mto_clb));
  if (o.be_to > 100) warn(o.warn_to, o.nwarn_to, "Brake energy of a stop %.0f %% of the limit", o.be_to);
  if (in.ob_h > 0 && o.gr_to < o.gr_obs) warn(o.warn_to, o.nwarn_to, "Obstacle: %.1f %% needed, one engine %.1f %%", o.gr_obs, o.gr_to);
  if (in.ob_h > 0 && in.wind_hw < 0) warn(o.warn_to, o.nwarn_to, "Obstacle limit not valid with a tailwind");
  if (in.tow > MTOW()) warn(o.warn_to, o.nwarn_to, "TOW above max %s (%s)", wfmt(MTOW()), wtv().name);
  if (in.to_ice) warn(o.warn_to, o.nwarn_to, in.to_ice == 2 ? "Icing: at 1000 ft flaps up, or V2 + 20 for a longer climb" : "Icing above 400 ft: V2 / VFRI + 20 until flaps up");
  if (in.to_rwy > RC_CONT3 && in.to_rwy <= RC_CONT15) warn(o.warn_to, o.nwarn_to, "WED above 3 mm: no power levers aft of DISC");
  if (in.c.maxp && in.oat > 40 - 2 * std::fmax(0, pa) / 1000) warn(o.warn_to, o.nwarn_to, "Uptrim off above ISA+25: bypass doors closed");
  notes(in.c, 0, o.warn_to, o.nwarn_to);
  // ---- landing
  const LdgCfg &cf = kLdgCfg[in.l_cfg >= 0 && in.l_cfg < kLdgCfgN ? in.l_cfg : 0];
  const double wl = clamp(in.lw, 14000, 31000) / 1000.0, wq = wl + kg;
  const int li = flap_idx(in.ldg_flap);
  double vref = law::vref(li, wl);
  vref += in.ldg_ice ? cf.addi[li] : cf.add[li];
  o.vref = std::round(std::fmin(vref, kVFE[li] - 5));
  const double add = clamp(in.l_wind / 2 + in.l_gust, 5, 20);                     // half the steady headwind + the full gust
  o.vapp = std::round(std::fmin(o.vref + add, kVFE[li] - 3));
  // go-around at the approach flap: 5 / 10 / 15 for landing flap 10 / 15 / 35. Non-normal configurations keep VGA at or above the raised VREF
  const bool cat2 = in.c.appr == AP_CAT2 || in.c.appr == AP_CAT2_MAN;              // CAT II: approach with the landing flap
  o.vga = std::round(law::vgo(cat2 ? li : law::appr_flap(li), wl) + (in.ldg_ice ? 20 : 0));
  if (in.l_cfg != 0) o.vga = std::fmax(o.vga, o.vref);
  o.ldf = (in.ldg_ice ? cf.ldfi[li] : cf.ldf[li]) * (in.l_cfg == 0 ? mel_ldf(in.c.mel, li) : 1);
  const double lpa = std::fmax(0, in.l_elev_ft);
  double act = 0;
  o.ldr_m = std::ceil(ldg_need(in, cf, li, wq, lpa, o.wed[1], &act) / 5) * 5; o.lda_m = std::ceil(act / 5) * 5;
  const bool fail_nd = in.l_cfg != 0 && (in.l_rwy > RC_WET || in.c.mel), ndl = -in.l_wind > 10 || in.c.surf[1] || in.c.appr == AP_STEEP || in.c.appr == AP_NP850 || fail_nd || no_figures(in.c, 1, in.l_rwy, o.wed[1], in.l_slope);   // no distances for these
  if (ndl) o.ldr_m = o.lda_m = 0;
  const double gpen = gear ? kGearLdg[(cat2 ? li : law::appr_flap(li)) & 3] : 0;   // climb as if that much heavier
  o.mld_clb = std::round((cat2 ? law::wat_cat2(li, in.l_oat, lpa, in.ldg_ice) : law::wat_ldg(li, in.l_oat, lpa, in.ldg_ice)) * 100) * 10 - pen - gpen;
  o.gr_ga = law::grad_ga(cat2 ? li < 3 ? 3 : 4 : li, wq + gpen / 1000, in.l_oat, lpa) - (in.ldg_ice ? li == 2 ? 1.1 : 1.0 : 0);
  o.mld_rwy = own && !ndl && PRW[1].k >= 0 && !PRW[1].manual && PRW[1].len > 0 ? mass_for(PRW[1].len, [&](double W) { return ldg_need(in, cf, li, W + kg, lpa, o.wed[1]); }) : 0;
  // brake energy: normal landing flaps; icing + 27 / 27 / 23 %
  const double bl = in.l_cfg == 0 && li >= 2 && !ndl ? law::brake_ws(1, law::brake_e(1, li, wq, in.l_oat, lpa), in.l_wind, in.l_slope) * (!in.ldg_ice ? 1 : li == 4 ? 1.23 : 1.27) : 0;
  o.be_ldg = bl / law::kBrakeMax[1] * 100;
  o.turn_min = bl > 0 && !nd && o.be_ldg <= 100 && o.be_to <= 100 ? law::brake_turn(bl, be) : 0;
  limits_ldg(in, lpa, o);
  if (own && PRW[1].k >= 0 && !PRW[1].manual && o.ldr_m > PRW[1].len) warn(o.warn_ldg, o.nwarn_ldg, "Runway too short: %.0f m missing", o.ldr_m - PRW[1].len);
  if (!(cf.flaps >> li & 1)) warn(o.warn_ldg, o.nwarn_ldg, "Flap %d not approved for this configuration", in.ldg_flap);
  if (in.l_cfg == 0 && in.lw > o.mld_clb + 1) warn(o.warn_ldg, o.nwarn_ldg, "Landing weight above the go-around limit %s", wfmt(o.mld_clb));
  if (o.be_ldg > 100) warn(o.warn_ldg, o.nwarn_ldg, "Brake energy %.0f %% of the limit", o.be_ldg);
  if (fail_nd) warn(o.warn_ldg, o.nwarn_ldg, in.l_rwy > RC_WET ? "No data: failure on a contaminated runway" : "No data: failure and inoperative systems together");
  if (in.lw > MLW()) warn(o.warn_ldg, o.nwarn_ldg, "Overweight landing (max %s)", wfmt(MLW()));
  if (SET.steep && in.c.appr != AP_STEEP && in.l_cfg == 0 && in.ldg_flap == 35 && -in.l_wind > 5 && -in.l_wind <= 10) warn(o.warn_ldg, o.nwarn_ldg, "Steep approach: tailwind above 5 kt");
  if (in.l_rwy > RC_CONT3 && in.l_rwy <= RC_CONT15) warn(o.warn_ldg, o.nwarn_ldg, "WED above 3 mm: no power levers aft of DISC");
  if (in.c.appr == AP_STEEP) warn(o.warn_ldg, o.nwarn_ldg, "Steep approach: condition levers MAX, 5.5 deg at most");
  if (in.c.appr == AP_NP850) warn(o.warn_ldg, o.nwarn_ldg, "850 rpm landing: no landing distances");
  if (cat2) warn(o.warn_ldg, o.nwarn_ldg, "CAT II: glide path 3.5 deg at most");
  notes(in.c, 1, o.warn_ldg, o.nwarn_ldg);
}

// ---- fuel and cruise level check
void fuel_check(FuelPlan &o, double trip, double altn, double taxi, double block, double tow, double lw, double nm, double dt, double fl_plan, bool gear) {
  o = FuelPlan(); o.gear = gear; o.nm = nm > 0 ? nm : 0; o.dt = dt; o.fl_plan = fl_plan > 0 ? fl_plan : 0;
  o.trip = trip; o.cont = 0.05 * trip; o.altn = altn > 0 ? altn : 400; o.hold = law::hold30_kg(clamp(lw, 14000, 31000) / 1000); o.taxi = taxi > 0 ? taxi : 50;
  o.need = o.trip + o.cont + o.altn + o.hold + o.taxi; o.extra = block - o.need;
  const double W = clamp(tow, 14000, 31000) / 1000;
  o.fl = std::fmin(law::level_mass(W, dt), o.nm > 0 ? law::level_dist(o.nm, dt) : 250);
  if (gear) o.fl = std::fmin(o.fl, 200);
  if (o.nm < 100) return;                                                         // shorter: no usual figures
  if (gear) { o.kg_lo = o.kg_hi = law::trip_gear_kg(o.nm, o.fl, W, dt); o.min_lo = o.min_hi = law::trip_gear_min(o.nm, o.fl); return; }
  o.kg_lo = law::trip_kg(0, o.nm, dt); o.kg_hi = law::trip_kg(1, o.nm, dt); o.min_lo = law::trip_min(0, o.nm, dt); o.min_hi = law::trip_min(1, o.nm, dt);
}
void fuel_check_plan(FuelPlan &o, const LbOut &w) {
  const fms::Fpl &f = fms::fms_inst(1).fpl;
  const auto pos = [](double v) { return std::isnan(v) ? 0.0 : v; };
  double nm = OFP_ok ? pos(OFP.dist_nm) : 0, crz = OFP_ok ? pos(OFP.crz_ft) / 100 : 0;
  if (nm <= 0 && f.has_orig && f.has_dest) nm = 1.05 * fms::gc_dist(f.orig.lat, f.orig.lon, f.dest.lat, f.dest.lon);
  fuel_check(o, PLAN.trip, OFP_ok ? pos(OFP.f_altn) : 0, OFP_ok ? pos(OFP.f_taxi) : 0, PLAN.fuel, w.tow, w.lw, nm, PIN.oat - (15 - 1.98 * PIN.elev_ft / 1000), crz, PIN.c.mel & MEL_GEAR);
}

static const char *const kBug[5] = {"DH8D_BUG_V1", "DH8D_BUG_VR", "DH8D_BUG_V2", "DH8D_BUG_REF1", "DH8D_BUG_REF2"};
static int BUG_KIND = 0;                 // data set the bugs were last sent from: 0 none, 1 takeoff, 2 landing
static double BUG_SENT[5] = {-1, -1, -1, -1, -1};   // -1 = not written by that send
int perf_bug_state(int kind) {
  if (BUG_KIND != kind) return 0;
  for (int i = 0; i < 5; i++) if (BUG_SENT[i] >= 0 && std::lround(lget(kBug[i])) != std::lround(BUG_SENT[i])) return 2;
  return 1;
}
double perf_bug(int i) { return i >= 0 && i < 5 ? lget(kBug[i]) : 0; }
static void bugs_write(int kind, const double *v) {
  for (int i = 0; i < 5; i++) { BUG_SENT[i] = v[i]; if (v[i] >= 0) lset(kBug[i], v[i]); }
  BUG_KIND = kind;
  // the speeds arrive
  // confirmed: both index panels go to NO SELECTION (5), nothing boxed on either PFD; the next SEL press starts at V1 (ground) / #1 (air)
  lset("DH8D_ICP1_BUGSEL", 5); lset("DH8D_ICP2_BUGSEL", 5);
}
void perf_send_to() {
  perf_compute(PIN, POUT);
  SENT.v1 = POUT.v1; SENT.vr = POUT.vr; SENT.v2 = POUT.v2; SENT.vfri = POUT.vfri; SENT.vclb = POUT.vclb;
  SENT.tq_to = POUT.tq_to; SENT.tq_mtop = POUT.tq_mtop; SENT.tq_mcl = POUT.tq_mcl; SENT.trim = POUT.trim;
  SENT_IN.to_flap = PIN.to_flap;
  PERF_TO_SENT = true;
  if (S.on_ground) {
    const double v[5] = {SENT.v1, SENT.vr, SENT.v2, SENT.vfri, SENT.vclb};
    bugs_write(1, v);
    toast(T_OK, "Sent to avionics: V1 %.0f VR %.0f V2 %.0f VFRI %.0f VCLB %.0f", SENT.v1, SENT.vr, SENT.v2, SENT.vfri, SENT.vclb);
  } else {
    const double v[5] = {-1, -1, -1, SENT.vfri, SENT.vclb};
    bugs_write(1, v);
    toast(T_WARN, "In flight: V1 / VR / V2 kept, sent VFRI %.0f VCLB %.0f", SENT.vfri, SENT.vclb);
  }
}
void perf_ref_follow() {
  static int was = -1; const int r = ctl(REF_SPD) > 0.5;
  if (r != was) { was = r; PIN.ldg_ice = r != 0; }
}
void perf_send_ldg() {
  perf_compute(PIN, POUT);
  SENT.vref = POUT.vref; SENT.vapp = POUT.vapp; SENT.vga = POUT.vga;
  SENT_IN.ldg_flap = PIN.ldg_flap;
  PERF_LDG_SENT = true;
  const double to = S.on_ground ? -1 : 0;   // in flight the take-off speeds go
  const double v[5] = {to, to, to, SENT.vref, SENT.vga};
  bugs_write(2, v);
  if ((ctl(REF_SPD) > 0.5) != PIN.ldg_ice) {
    toast(T_WARN, PIN.ldg_ice ? "Sent VREF %.0f with icing additive: set REF SPEEDS to INCR" : "Sent VREF %.0f without icing additive, but REF SPEEDS is at INCR", SENT.vref);
    return;
  }
  toast(T_OK, "Sent to avionics: VREF %.0f (solid) VGA %.0f (outline), VAPP %.0f", SENT.vref, SENT.vga, SENT.vapp);
}
void perf_publish() {
  static int seq = state_load_seq();                                              // a new flight starts without special conditions
  if (seq != state_load_seq()) { seq = state_load_seq(); PIN.c = PerfCond(); PIN.ob_h = PIN.ob_d = 0; }
  const bool t = PERF_TO_SENT, l = PERF_LDG_SENT;
  lset("DH8D_PERF_V1", t ? SENT.v1 : 0); lset("DH8D_PERF_VR", t ? SENT.vr : 0); lset("DH8D_PERF_V2", t ? SENT.v2 : 0);
  lset("DH8D_PERF_VFRI", t ? SENT.vfri : 0); lset("DH8D_PERF_VCLB", t ? SENT.vclb : 0);
  lset("DH8D_PERF_TO_FLAP", t ? SENT_IN.to_flap : 0);
  lset("DH8D_PERF_TQ_TO", t ? SENT.tq_to : 0); lset("DH8D_PERF_TQ_MTOP", t ? SENT.tq_mtop : 0); lset("DH8D_PERF_TQ_MCL", t ? SENT.tq_mcl : 0);
  lset("DH8D_PERF_TO_TRIM", t ? SENT.trim : 0); lset("DH8D_PERF_TO_SET", t ? 1 : 0);
  lset("DH8D_PERF_VREF", l ? SENT.vref : 0); lset("DH8D_PERF_VAPP", l ? SENT.vapp : 0); lset("DH8D_PERF_VGA", l ? SENT.vga : 0);
  lset("DH8D_PERF_LDG_FLAP", l ? SENT_IN.ldg_flap : 0); lset("DH8D_PERF_LDG_SET", l ? 1 : 0);
}

// ---- state slots (keep.h)
DH8D_KEEP(perf) {
  k.block("in", &PIN, sizeof PIN); k.block("sent", &SENT, sizeof SENT); k.block("sent_in", &SENT_IN, sizeof SENT_IN); k.block("runways", PRW, sizeof PRW);
  KEEP(PERF_TO_SENT, PERF_LDG_SENT, BUG_KIND, BUG_SENT);
}
// ---- end of state slots

}  // namespace efb
}  // namespace dh8d
#ifdef DH8D_EFB_SMOKE
// test access: io[0] = function, io[1..] = inputs, results from io[0]
static double g_io[64];
static char g_msg[1024];
extern "C" {
__attribute__((visibility("default"), export_name("dh8dperf_smoke_io"))) double *dh8dperf_smoke_io() { return g_io; }
__attribute__((visibility("default"), export_name("dh8dperf_smoke_msg"))) const char *dh8dperf_smoke_msg() { return g_msg; }
__attribute__((visibility("default"), export_name("dh8dperf_smoke"))) void dh8dperf_smoke() {
  using namespace dh8d; using namespace dh8d::efb;
  double *a = g_io;
  const int f = (int)a[0];
  if (f == 0) {   // whole page: tow, elev, oat, wind, flap, rwy, bleeds off, ice, reduced, de-iced, slope | lw, elev, oat, wind, flap, rwy, ice, configuration, slope
    PerfIn in = PIN;
    in.tow = a[1]; in.elev_ft = a[2]; in.oat = a[3]; in.qnh = 1013.25; in.wind_hw = a[4]; in.to_flap = (int)a[5]; in.to_rwy = (int)a[6]; in.bleeds_off = a[7] > 0; in.to_ice = (int)a[8];
    in.to_reduced = a[9] > 0; in.to_deiced = a[10] > 0; in.slope = a[11]; in.lw = a[12]; in.l_elev_ft = a[13]; in.l_oat = a[14]; in.l_wind = a[15]; in.l_gust = 0; in.ldg_flap = (int)a[16];
    in.l_rwy = (int)a[17]; in.ldg_ice = a[18] > 0; in.l_cfg = (int)a[19]; in.l_slope = a[20]; in.ob_h = a[21]; in.ob_d = a[22];
    // from a[32]: crosswinds, line-up, angle, surfaces, contaminant kind / depth / gravity of both, approach, inoperative, missing, fairings, tailwind approval, uptrim off, slopes by hand
    in.xw = a[32]; in.l_xw = a[33];
    PerfCond &c = in.c; c = PerfCond(); c.line = (int)a[34]; if (a[35] > 0) c.steer = (int)a[35];
    for (int s = 0; s < 2; s++) { c.surf[s] = (int)a[36 + s]; c.kind[s] = (int)a[38 + s]; c.depth[s] = a[40 + s]; c.sg[s] = a[42 + s]; }
    c.appr = (int)a[44]; c.mel = (int)a[45]; c.cdl = (int)a[46]; c.fair = (int)a[47]; c.tw20 = a[48] > 0; c.maxp = a[49] > 0; c.slope[0] = a[50]; c.slope[1] = a[51];
    PerfOut o; perf_compute(in, o);
    const double r[] = {o.v1, o.vr, o.v2, o.vfri, o.vclb, o.tq_to, o.tq_mtop, o.tq_mcl, o.tod_m, o.asd_m, o.mto_clb, o.gr_to, o.vref, o.vapp, o.vga, o.ldr_m, o.lda_m, o.mld_clb, o.gr_ga, o.ldf, o.gr_obs, o.mto_obs, o.be_to, o.be_ldg, o.turn_min, (double)o.nhard_to, (double)o.nhard_ldg, o.wed[0], o.wed[1]};
    for (int i = 0; i < 29; i++) a[i] = r[i];
    int n = 0; g_msg[0] = 0;                                                      // the messages of both sides, "T!" / "L!" = not permitted
    for (int s = 0; s < 2; s++) for (int i = 0; i < (s ? o.nwarn_ldg : o.nwarn_to) && n < 900; i++)
      n += std::snprintf(g_msg + n, sizeof g_msg - n, "%c%c%s\n", s ? 'L' : 'T', i < (s ? o.nhard_ldg : o.nhard_to) ? '!' : ' ', s ? o.warn_ldg[i] : o.warn_to[i]);
    return;
  }
  if (f == 9) {   // the choices of the page
    const PerfCond &c = PIN.c;
    const double r[] = {(double)c.line, (double)c.steer, (double)c.surf[0], (double)c.surf[1], (double)c.kind[0], (double)c.kind[1], c.depth[0], c.depth[1], c.sg[0], c.sg[1], (double)c.appr, (double)c.mel, (double)c.cdl, (double)c.fair, (double)c.tw20, PIN.ob_h, PIN.ob_d, (double)c.maxp, c.slope[0], c.slope[1]};
    for (int i = 0; i < 20; i++) a[i] = r[i];
    return;
  }
  const int k = (int)a[1];
  const double x = a[2], y = a[3], z = a[4], u = a[5], v = a[6], w = a[7];
  switch (f) {
    case 1: a[0] = law::vr(k, x, y, z); break;                                   // flap index, mass t, oat, altitude
    case 2: a[0] = law::v2(k, x, y, z); break;
    case 3: a[0] = law::vfr(k, x); break;
    case 4: a[0] = law::vfto(x); break;
    case 5: a[0] = law::vref(k, x); break;
    case 6: a[0] = law::vgo(k, x); break;
    case 7: a[0] = law::vsr(k, x); break;
    case 8: a[0] = law::vsr123(k, x); break;
    case 10: case 11: a[0] = law::field_m(f - 10, k, x, y, z, law::ln_ntop(y, z)); break;
    case 12: a[0] = law::runway_m(k, (int)x, y, z, u, (int)v, w); break;         // what, flap index, distance, wind, slope, runway, V1 short
    case 13: a[0] = law::landing_m(k, x, y); break;
    case 14: a[0] = law::landing_ws(x, y, z); break;
    case 15: a[0] = law::landing_add(k, x, (int)y, z, u - 1); break;
    case 16: a[0] = law::dispatch_m(x, y, z, k != 0); break;
    case 17: a[0] = z > 1 ? law::wat_ice(k, x, y) : law::wat_to(k, x, y, z > 0); break;
    case 18: a[0] = law::wat_ldg(k, x, y, z > 0); break;
    case 19: a[0] = law::wat_t(k, x, y); break;
    case 20: a[0] = law::grad(k, x, y, z); break;
    case 21: a[0] = law::grad_need(k, x, y); break;
    case 22: case 23: a[0] = law::brake_e(f - 22, k, x, y, z); break;            // flap index, mass t, oat, altitude
    case 24: case 25: a[0] = law::brake_ws(f - 24, x, y, z); break;              // -, energy, wind, slope
    case 26: a[0] = law::brake_turn(x, y); break;
    case 28: a[0] = law::lineup_m(k == 2, x, y > 0); break;                      // 1 entry / 2 turn, nose wheel angle, stop
    case 29: a[0] = law::wed_mm(x, y, k == 0); break;                            // side, depth, specific gravity
    case 40: { const WtVar &q = kWtVar[k]; a[0] = x < 1 ? q.ramp : x < 2 ? q.tow : x < 3 ? q.ldw : q.zfw; break; }   // weight variant, which mass
    case 41: a[0] = k ? cg_aft_limit() : cg_fwd_limit(x); break;                 // balance limits: forward by mass, aft
    case 27: a[0] = law::stby_alt_err(x, y, z); break;                           // -, flap angle, airspeed, altitude
    case 30: a[0] = ntop_torque(x, y, k != 0, z); break;                         // bleed, oat, altitude, IAS
    case 31: a[0] = mtop_torque(x, y, k != 0, z); break;
    case 32: a[0] = mcp_torque(x, y, z); break;
    case 33: a[0] = mcl_torque(x, y, k, z); break;
    case 34: a[0] = mcr_torque(x, y, k, z); break;
    case 35: case 36: { const PropPt p{x, y, z, u, v, (k & 1) != 0, (k & 2) != 0}; a[0] = f == 35 ? prop_gauge(p, w) : prop_shaft(p, w); break; }   // 1 on the ground + 2 law of MSFS 2020, rpm, density, ft/s, KIAS, other propeller stopped, torque
    case 38: { FuelPlan p; fuel_check(p, a[1], a[2], a[3], a[4], a[5], a[6], a[7], a[8], a[9], a[10] > 0);   // trip, alternate, taxi, block, tow, lw, nm, ISA deviation, level of the plan, gear down
      const double r[] = {p.trip, p.cont, p.altn, p.hold, p.taxi, p.need, p.extra, p.nm, p.kg_lo, p.kg_hi, p.min_lo, p.min_hi, p.fl, p.fl_plan}; for (int i = 0; i < 14; i++) a[i] = r[i]; break; }
    case 39: a[0] = k ? law::level_mass(x, y) : law::level_dist(x, y); break;    // by mass / distance, ISA deviation
    case 37: a[0] = ff_model(x, y, z, u, v); break;                              // -, torque, rpm, oat, altitude, KTAS
    default: a[0] = NAN;
  }
}
}
#endif
