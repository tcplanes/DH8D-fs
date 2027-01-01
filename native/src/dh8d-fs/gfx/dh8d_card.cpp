#include <algorithm>
#include <cmath>
#include <cstdarg>
#include <cstdio>
#include <cstdlib>
#include "../dh8d.h"
#include "../efb/efb.h"
#include "../keep.h"

namespace dh8d {
namespace card {

constexpr int NW = 14, NP = 1 + 2 * NW;                   // masses per booklet, pages per booklet
constexpr double LB = 0.45359237;
// page masses in the booklet unit: METRIC 17.0 .. 29.0 t every 1 000 kg + 29.6 t (29 574 kg = the highest structural
// take-off mass, efb_lb.cpp kWtVar "Enhanced high"); lb 40 000 .. 64 000 every 2 000 lb + 65 200 lb (29 574 kg)
static const double kMass[2][NW] = {
  {17000, 18000, 19000, 20000, 21000, 22000, 23000, 24000, 25000, 26000, 27000, 28000, 29000, 29600},
  {40000, 42000, 44000, 46000, 48000, 50000, 52000, 54000, 56000, 58000, 60000, 62000, 64000, 65200}};
inline double page_kg(int u, int i) { return i == NW - 1 ? 29574.0 : u ? kMass[1][i] * LB : kMass[0][i]; }
// AIRSPEED LIMITATIONS placard (glareshield close-outs, card.py): the overspeed law of stall.cpp (VFE[] flap 5 / 10 / 15 /
// 35, gear VLO / VLE as the PFD tape); printed into the same atlas
static const int kVfe[4] = {200, 181, 172, 158}, kVfeFlap[4] = {5, 10, 15, 35}, kVlo = 200, kVle = 215;

static int lv_page = -1, lv_show = -1, lv_kind = -1, lv_mass = -1, lv_units = -1;
static const char *const kPerfTo[] = {"DH8D_PERF_TO_SET", "DH8D_PERF_V1", "DH8D_PERF_VR", "DH8D_PERF_V2", "DH8D_PERF_VFRI", "DH8D_PERF_VCLB", "DH8D_PERF_TO_FLAP"};
static const char *const kPerfLd[] = {"DH8D_PERF_LDG_SET", "DH8D_PERF_VREF", "DH8D_PERF_VAPP", "DH8D_PERF_VGA", "DH8D_PERF_LDG_FLAP"};
static int lv_to[7], lv_ld[5];
static double sig_to[7], sig_ld[5];
static int g_page = 0, g_unit = 0, g_load_seq = -1;
static double g_boot_t = -1;                              // time of the power-up / load (-1: not yet)
static bool g_sig_init = false, g_crew = false;
static AV a_wt{"TOTAL WEIGHT", "pounds", 0};

// page of a kind (1 take-off, 2 landing) for a mass (kg): the lightest page not lighter than the mass (1 kg tolerance),
// the last page above the heaviest page mass
static int page_for(int u, int kind, double kg) {
  int i = 0;
  while (i < NW - 1 && page_kg(u, i) < kg - 1) i++;
  return (kind == 2 ? NW : 0) + 1 + i;
}
static int kind_of(int p) { return p <= 0 ? 0 : p <= NW ? 1 : 2; }
static double mass_of(int u, int p) { return p <= 0 ? 0 : kMass[u][(p - 1) % NW]; }

static void publish() {
  lvs(lv_page, g_page); lvs(lv_show, efb::SET.card_hide ? -1 : 100 * g_unit + g_page);   // -1 = booklet taken out (EFB option)
  lvs(lv_kind, kind_of(g_page)); lvs(lv_mass, mass_of(g_unit, g_page));
}
static void open_page(int p, const char *why, double kg) {
  p = std::max(0, std::min(NP - 1, p));
  if (p != g_page)
    dh8::log("card: %s %.0f kg -> page %d (%s %.0f %s)", why, kg, p, kind_of(p) == 1 ? "take-off" : kind_of(p) == 2 ? "landing" : "cover",
              mass_of(g_unit, p), g_unit ? "lb" : "kg");
  g_page = p;
}

static void init() {
  lv_page = lv("DH8D_SPDCARD_PAGE"); lv_show = lv("DH8D_SPDCARD_SHOW"); lv_kind = lv("DH8D_SPDCARD_KIND"); lv_mass = lv("DH8D_SPDCARD_MASS");
  lv_units = lv("DH8D_UNITS_LB");
  for (int i = 0; i < 7; i++) lv_to[i] = lv(kPerfTo[i]);
  for (int i = 0; i < 5; i++) lv_ld[i] = lv(kPerfLd[i]);
  g_page = 0; g_unit = 0; g_load_seq = -1; g_boot_t = -1; g_sig_init = false; g_crew = false;
  publish();
}

static bool sig_changed(const int *ids, double *sig, int n) {
  bool c = false;
  for (int i = 0; i < n; i++) { const double v = lvg(ids[i]); if (v != sig[i]) { c = true; sig[i] = v; } }
  return c;
}

static void update() {
  const double t = now();
  // the aircraft's weight unit: the other booklet, open at the same kind of page and mass
  const int u = lvg(lv_units) > 0.5 ? 1 : 0;
  if (u != g_unit) {
    const int k = kind_of(g_page);
    const int p = k ? page_for(u, k, page_kg(g_unit, (g_page - 1) % NW)) : 0;
    g_unit = u;
    g_page = p;
  }
  // power-up / flight (re)load: the page for the gross weight, re-picked while the EFB loads the aircraft
  if (state_load_seq() != g_load_seq) { g_load_seq = state_load_seq(); g_boot_t = t; g_crew = false; }
  if (g_boot_t >= 0 && !g_crew && t - g_boot_t > 1.0 && t - g_boot_t < 12.0) {
    const double kg = a_wt.get() * LB;
    if (kg > 5000) {
      if (S.on_ground) open_page(page_for(g_unit, 1, kg - 80), "power-up on the ground: gross weight - taxi fuel", kg - 80);
      else open_page(page_for(g_unit, 2, kg), "power-up in flight: gross weight", kg);
    }
  }
  // EFB SEND TO AVIONICS: the published take-off / landing data changed -> the page for the mass sent
  const bool to = sig_changed(lv_to, sig_to, 7), ld = sig_changed(lv_ld, sig_ld, 5);
  if (g_sig_init) {
    if (to && sig_to[0] > 0.5) { open_page(page_for(g_unit, 1, efb::PIN.tow), "EFB take-off data sent: TOW", efb::PIN.tow); g_crew = true; }
    if (ld && sig_ld[0] > 0.5) { open_page(page_for(g_unit, 2, efb::PIN.lw), "EFB landing data sent: LW", efb::PIN.lw); g_crew = true; }
  }
  g_sig_init = true;
  // crew: one page per click / wheel notch
  const int n = enc(SPDCARD);
  if (n && !efb::SET.card_hide) { g_page = std::max(0, std::min(NP - 1, g_page + n)); g_crew = true; }
  publish();
}

// ---- state slots (keep.h)
DH8D_KEEP(card) {
  KEEP(g_page, g_unit, g_crew, sig_to, sig_ld, g_sig_init);
  if (!k.save) { g_load_seq = state_load_seq(); g_boot_t = -1; }   // the page stays as saved
}
// ---- end of state slots

#if defined(DH8D_CARD_SMOKE) || defined(DH8D_EFB_SMOKE)
// ---- page data for the printed atlas + smoke hooks (never in the shipped module) ---------------------------------------
static char *g_js = nullptr;
static int g_jn = 0, g_jcap = 0;
static void js(const char *f, ...) __attribute__((format(printf, 1, 2)));
static void js(const char *f, ...) {
  if (g_jcap - g_jn < 512) {
    const int nc = g_jcap ? g_jcap * 2 : 1 << 16;
    char *b = (char *)std::realloc(g_js, nc);
    if (!b) return;
    g_js = b; g_jcap = nc;
  }
  va_list a; va_start(a, f);
  const int k = std::vsnprintf(g_js + g_jn, g_jcap - g_jn, f, a);
  va_end(a);
  if (k > 0 && k < g_jcap - g_jn) g_jn += k;
}
// booklet conditions: sea level ISA (1013.25 hPa, 15 C), no wind, dry runway, no de-icing fluid, normal configuration
static efb::PerfOut perf(double kg, int to_flap, int ldg_flap, bool ice) {
  efb::PerfIn in = efb::PIN;
  in.tow = kg; in.elev_ft = 0; in.oat = 15; in.qnh = 1013.25; in.wind_hw = 0; in.to_flap = to_flap; in.to_ice = ice;
  in.to_reduced = false; in.bleeds_off = true;
  in.lw = kg; in.l_elev_ft = 0; in.l_oat = 15; in.l_wind = 0; in.l_gust = 0; in.ldg_flap = ldg_flap; in.ldg_ice = ice;
  in.xw = 0; in.l_xw = 0; in.to_rwy = efb::RC_DRY; in.l_rwy = efb::RC_DRY; in.to_deiced = false; in.l_cfg = 0; in.c = efb::PerfCond();
  efb::PerfOut o;
  efb::perf_compute(in, o);
  return o;
}
static void arr(const char *name, const double *v, int n) {
  js("\"%s\": [", name);
  for (int i = 0; i < n; i++) js("%s%.0f", i ? ", " : "", v[i]);
  js("], ");
}
static void pages_json() {
  g_jn = 0;
  static const int TOF[3] = {5, 10, 15}, LDF[5] = {35, 15, 10, 5, 0}, GAF[3] = {15, 10, 5};
  js("{\"generator\": \"native/src/dh8d-fs/gfx/dh8d_card.cpp dh8dcard_pages_json (efb_perf.cpp perf_compute)\",\n");
  js(" \"conditions\": \"sea level ISA, no wind, dry runway, no de-icing fluid, normal configuration\",\n");
  js(" \"placard\": {\"vlo\": %d, \"vle\": %d, \"vfe_flap\": [%d, %d, %d, %d], \"vfe\": [%d, %d, %d, %d]},\n", kVlo, kVle,
     kVfeFlap[0], kVfeFlap[1], kVfeFlap[2], kVfeFlap[3], kVfe[0], kVfe[1], kVfe[2], kVfe[3]);
  js(" \"booklets\": [\n");
  for (int u = 0; u < 2; u++) {
    js("  {\"unit\": \"%s\", \"pages\": [\n   {\"page\": 0, \"kind\": \"cover\"}", u ? "lb" : "kg");
    for (int k = 1; k <= 2; k++)
      for (int i = 0; i < NW; i++) {
        const double kg = page_kg(u, i);
        js(",\n   {\"page\": %d, \"kind\": \"%s\", \"mass\": %.0f, \"kg\": %.0f, ", (k - 1) * NW + 1 + i, k == 1 ? "to" : "ldg", kMass[u][i], kg);
        if (k == 1) {
          // take-off: V1 VR V2 VFRI per take-off flap, VCLIMB; icing block: V2 / VFRI / VCLIMB + 20 kt
          double v1[3], vr[3], v2[3], vf[3], v2i[3], vfi[3], clb = 0, clbi = 0;
          for (int c = 0; c < 3; c++) {
            const efb::PerfOut o = perf(kg, TOF[c], 35, false), oi = perf(kg, TOF[c], 35, true);
            v1[c] = o.v1; vr[c] = o.vr; v2[c] = o.v2; vf[c] = o.vfri; clb = o.vclb; clbi = oi.vclb;
            v2i[c] = o.v2 + 20; vfi[c] = o.vfri + 20;
          }
          js("\"flaps\": [5, 10, 15], ");
          arr("v1", v1, 3); arr("vr", vr, 3); arr("v2", v2, 3); arr("vfri", vf, 3);
          js("\"vclb\": %.0f, ", clb);
          arr("v2_ice", v2i, 3); arr("vfri_ice", vfi, 3);
          js("\"vclb_ice\": %.0f}", clbi);
        } else {
          // landing: VREF per flap, go-around block per go-around flap 15 / 10 / 5 (landing flap 35 / 15 / 10): VGA, VFRI, VCLIMB;
          // icing block with the additives of the tablet; LDR ICE = the landing distance increment in icing
          double vref[5], vrefi[5], vga[3], vgai[3], vf[3], vfi[3], ldf[5], clb = 0, clbi = 0;
          for (int c = 0; c < 5; c++) {
            const efb::PerfOut o = perf(kg, 15, LDF[c], false), oi = perf(kg, 15, LDF[c], true);
            vref[c] = o.vref; vrefi[c] = oi.vref;
            ldf[c] = oi.ldf > 0 && o.ldf > 0 ? std::round((oi.ldf / o.ldf - 1) * 100) : 0;   // icing landing distance increment (%)
          }
          for (int c = 0; c < 3; c++) {
            const int lf = c == 0 ? 35 : c == 1 ? 15 : 10;
            const efb::PerfOut g = perf(kg, GAF[c], lf, false), gi = perf(kg, GAF[c], lf, true);
            vga[c] = g.vga; vgai[c] = gi.vga; vf[c] = g.vfri; clb = g.vclb; clbi = gi.vclb;
            vfi[c] = g.vfri + 20;                                  // icing: + 20 kt
          }
          js("\"flaps\": [35, 15, 10, 5, 0], ");
          arr("vref", vref, 5); arr("vref_ice", vrefi, 5); arr("ldr_ice_pct", ldf, 5);
          js("\"ga_flaps\": [15, 10, 5], ");
          arr("vga", vga, 3); arr("vga_ice", vgai, 3); arr("vfri", vf, 3); arr("vfri_ice", vfi, 3);
          js("\"vclb\": %.0f, \"vclb_ice\": %.0f}", clb, clbi);
        }
      }
    js("\n  ]}%s\n", u ? "" : ",");
  }
  js(" ]\n}\n");
}
#endif

}  // namespace card
}  // namespace dh8d

DH8D_SYSTEM(card, ::dh8d::O_OUTPUT - 5, ::dh8d::card::init, ::dh8d::card::update)

#if defined(DH8D_CARD_SMOKE) || defined(DH8D_EFB_SMOKE)
extern "C" {
__attribute__((visibility("default"), export_name("dh8dcard_pages_json"))) const char *dh8dcard_pages_json() { dh8d::card::pages_json(); return dh8d::card::g_js; }
__attribute__((visibility("default"), export_name("dh8dcard_pages_len"))) int dh8dcard_pages_len() { return dh8d::card::g_jn; }
// EFB SEND TO AVIONICS with a mass (kind 1 take-off: PIN.tow, 2 landing: PIN.lw), as the PERF page buttons
__attribute__((visibility("default"), export_name("dh8dcard_smoke_send"))) void dh8dcard_smoke_send(int kind, double kg) {
  if (kind == 1) { dh8d::efb::PIN.tow = kg; dh8d::efb::perf_send_to(); }
  else { dh8d::efb::PIN.lw = kg; dh8d::efb::perf_send_ldg(); }
}
}
#endif
