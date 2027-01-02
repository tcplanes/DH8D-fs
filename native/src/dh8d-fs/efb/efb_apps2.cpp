#include <cmath>
#include <cstdio>
#include <cstring>
#include "efb.h"
#include "../../sys/avx/fms_ctx.h"

namespace dh8d {
namespace efb {
const dh8::avx::fms::PlanRoute &route_plan();
using namespace ui;

static Col lime() { const Pal &p = P(); return SET.dark ? p.accent : p.mid; }
static const char *fm(const char *f, double v) {
  static char b[16][48]; static int k = 0;
  char *o = b[k++ & 15];
  std::snprintf(o, 48, f, v);
  return o;
}
static void stepv(float x, float y, float w, const char *label, const char *val, double *v, double small, double big, double lo, double hi) {
  int d;
  if (stepper(x, y, w, label, val, &d, true)) *v = clamp(*v + (d == 1 || d == -1 ? d * small : d / 10 * big), lo, hi);
}

// ================================================================ Calculations
static AV a_alt{"PLANE ALTITUDE", "feet", 0}, a_gs{"GROUND VELOCITY", "knots", 0}, a_slp{"SEA LEVEL PRESSURE", "millibars", 0},
    a_hdg{"PLANE HEADING DEGREES MAGNETIC", "degrees", 0}, a_wdir{"AMBIENT WIND DIRECTION", "degrees", 0}, a_wspd{"AMBIENT WIND VELOCITY", "knots", 0},
    a_gnd{"SIM ON GROUND", "bool", 0};
struct CalcIn { double alt_from, alt_to, gs, path, qnh, elev, rwy, wdir, wspd, kg, litres, degc; };
static CalcIn CI = {25000, 3000, 280, 3.0, 1013, 0, 270, 300, 15, 1000, 1000, 15};

void draw_calc() {
  const Pal &p = P();
  char b[96];
  // ---- descent planning
  card(40, 84, 720, 470, "Descent planning");
  float y = 136;
  stepv(64, y, 672, "From", fm("%.0f ft", CI.alt_from), &CI.alt_from, 100, 1000, 0, 27000); y += 70;
  stepv(64, y, 672, "To", fm("%.0f ft", CI.alt_to), &CI.alt_to, 100, 1000, 0, 27000); y += 70;
  stepv(64, y, 672, "Ground speed", fm("%.0f kt", CI.gs), &CI.gs, 5, 50, 60, 400); y += 70;
  stepv(64, y, 672, "Path", fm("%.1f deg", CI.path), &CI.path, 0.1, 1.0, 1.0, 6.0); y += 76;
  {
    const double dh = fmax(0, CI.alt_from - CI.alt_to), tn = std::tan(CI.path * 0.0174533);
    const double nm = dh / (tn * 6076.12), rod = CI.gs * 101.27 * tn, mins = CI.gs > 0 ? nm / CI.gs * 60 : 0;
    std::snprintf(b, sizeof b, "%.0f nm", nm); kv(64, y + 30, 330, "Distance", b, lime(), 30);
    std::snprintf(b, sizeof b, "%.0f fpm", rod); kv(420, y + 30, 316, "Rate", b, lime(), 30);
    std::snprintf(b, sizeof b, "%.0f min", mins); kv(64, y + 70, 330, "Time", b, p.text, 26);
  }
  if (button(420, y + 44, 316, 56, "From aircraft", B_GHOST, true, 22)) { CI.alt_from = std::round(a_alt.get() / 100) * 100; if (a_gs.get() > 60) CI.gs = std::round(a_gs.get() / 5) * 5; }

  // ---- altimeter
  card(800, 84, 696, 470, "Altimeter");
  y = 136;
  stepv(824, y, 648, "QNH", fm("%.0f hPa", CI.qnh), &CI.qnh, 1, 10, 900, 1080); y += 70;
  stepv(824, y, 648, "Elevation", fm("%.0f ft", CI.elev), &CI.elev, 10, 100, -1500, 15000); y += 86;
  {
    const double inhg = CI.qnh / 33.8639, h_m = CI.elev * 0.3048;
    const double qfe = CI.qnh * std::pow(1 - 2.25577e-5 * h_m, 5.25588);
    const double pa = CI.elev + (1013.25 - CI.qnh) * 27.0;
    kv(824, y, 648, "QNH in inches", fm("%.2f inHg", inhg), p.text, 28); y += 44;
    std::snprintf(b, sizeof b, "%.0f hPa  /  %.2f inHg", qfe, qfe / 33.8639);
    kv(824, y, 648, "QFE", b, lime(), 28); y += 44;
    kv(824, y, 648, "Pressure altitude", fm("%.0f ft", pa), p.text, 28); y += 44;
    kv(824, y, 648, "Standard (1013.25 hPa)", "29.92 inHg", p.sub, 24); y += 24;
  }
  if (button(824, 474, 300, 56, "Live wx", B_GHOST, true, 22)) { CI.qnh = std::round(a_slp.get()); if (a_gnd.get() > 0.5) CI.elev = std::round(a_alt.get() / 10) * 10; }

  // ---- wind components
  card(40, 574, 720, 430, "Wind components");
  y = 626;
  stepv(64, y, 672, "Runway", fm("%03.0f deg", CI.rwy), &CI.rwy, 1, 10, 0, 359); y += 70;
  stepv(64, y, 672, "Wind from", fm("%03.0f deg", CI.wdir), &CI.wdir, 1, 10, 0, 359); y += 70;
  stepv(64, y, 672, "Wind speed", fm("%.0f kt", CI.wspd), &CI.wspd, 1, 10, 0, 99); y += 84;
  {
    const double a = (CI.wdir - CI.rwy) * 0.0174533, hw = CI.wspd * std::cos(a), xw = CI.wspd * std::sin(a);
    std::snprintf(b, sizeof b, "%.0f kt %s", std::fabs(hw), hw >= 0 ? "head" : "TAIL");
    kv(64, y, 400, "Along", b, hw >= 0 ? p.text : p.warn, 28); y += 44;
    std::snprintf(b, sizeof b, "%.0f kt from the %s", std::fabs(xw), xw >= 0 ? "right" : "left");
    kv(64, y, 400, "Across", b, std::fabs(xw) > 32 ? p.bad : p.text, 28);
    const float cx = 640, cy = 900, r = 70;
    circle(cx, cy, r, p.line, false, 3);
    const double rr = CI.rwy * 0.0174533, wr = CI.wdir * 0.0174533;
    const float rx = (float)std::sin(rr), ry = (float)-std::cos(rr);
    line(cx - rx * r * 0.85f, cy - ry * r * 0.85f, cx + rx * r * 0.85f, cy + ry * r * 0.85f, p.sub, 14);
    const float wx = (float)std::sin(wr), wy = (float)-std::cos(wr);
    line(cx + wx * r * 1.25f, cy + wy * r * 1.25f, cx + wx * r * 0.35f, cy + wy * r * 0.35f, lime(), 5);
    tri(cx + wx * r * 0.2f, cy + wy * r * 0.2f, cx + wx * r * 0.5f - wy * 12, cy + wy * r * 0.5f + wx * 12, cx + wx * r * 0.5f + wy * 12, cy + wy * r * 0.5f - wx * 12, lime());
  }
  if (button(64, 948, 300, 48, "Live wind / heading", B_GHOST, true, 20)) {
    CI.wdir = std::fmod(std::round(a_wdir.get()) + 360, 360); CI.wspd = std::round(a_wspd.get()); CI.rwy = std::fmod(std::round(a_hdg.get()) + 360, 360);
  }

  // ---- unit converter
  card(800, 574, 696, 430, "Unit converter");
  y = 626;
  stepv(824, y, 648, "Mass", fm("%.0f kg", CI.kg), &CI.kg, 10, 100, 0, 40000); y += 62;
  kv(824, y + 22, 648, "=", fm("%.0f lb", CI.kg / 0.45359237), lime(), 28); y += 56;
  stepv(824, y, 648, "Fuel", fm("%.0f L", CI.litres), &CI.litres, 10, 100, 0, 7000); y += 62;
  std::snprintf(b, sizeof b, "%.0f kg  /  %.0f US gal", CI.litres * 0.80, CI.litres / 3.78541);
  kv(824, y + 22, 648, "= (Jet A-1 0.80 kg/L)", b, lime(), 26); y += 56;
  stepv(824, y, 648, "Temp.", fm("%+.0f C", CI.degc), &CI.degc, 1, 10, -70, 60); y += 62;
  kv(824, y + 22, 648, "=", fm("%+.0f F", CI.degc * 9 / 5 + 32), lime(), 28);
}

// ================================================================ Kneeboard (printed sheets)
static int g_doc = 0, g_pg[2] = {1, 1};
static const float KX = 248, KW = 1040, KY = 150, LH = 27;
static float KH = 850;                                                            // higher on the upright tablet
static int OFP_LINES = 29;
static int ofp_pages() {
  int n = 0;
  for (const char *c = OFP_text; *c; c++) if (*c == '\n') n++;
  return n / OFP_LINES + 1;
}
static void paper(int pg, int np) {
  const Col paper{0.93f, 0.925f, 0.90f, 1};
  shadow(KX, KY, KW, KH, 2, SET.dark ? 2.5f : 1.2f);
  rect(KX, KY, KW, KH, paper);
  rect(KX, KY, KW, 4, Col{0.86f, 0.85f, 0.82f, 1}); rect(KX, KY + KH - 4, KW, 4, Col{0.88f, 0.87f, 0.84f, 1});
  char b[32]; std::snprintf(b, sizeof b, "- %d / %d -", pg, np);
  text(KX + KW / 2, KY + KH - 18, b, 20, Col{0.35f, 0.35f, 0.37f, 1}, C);
}
static void sheet_summary() {
  const Col ink{0.13f, 0.13f, 0.15f, 1}, dim{0.38f, 0.38f, 0.40f, 1};
  paper(1, 1);
  const float x = KX + 40, xr = KX + KW - 40;
  text(x, KY + 52, "FLIGHT SUMMARY", 26, ink, L, true);
  char b[160];
  if (plan_sim()) {
    if (route_have()) { const auto &r = route_plan(); std::snprintf(b, sizeof b, "%s - %s", r.orig, r.dest); }
    else std::snprintf(b, sizeof b, "DH8D-fs");
  } else if (OFP_ok) std::snprintf(b, sizeof b, "%s  %s - %s", OFP.callsign, OFP.orig, OFP.dest);
  else std::snprintf(b, sizeof b, "DH8D-fs");
  text(xr, KY + 52, b, 26, ink, R, true);
  rect(x, KY + 68, xr - x, 2, ink);
  LbOut o; lb_compute(PLAN, o);
  PerfOut po; perf_compute(PIN, po);
  float y = KY + 110;
  auto head = [&](const char *t) { text(x, y, t, 21, dim, L, true); rect(x, y + 8, xr - x, 1, dim); y += LH + 12; };
  auto row = [&](const char *a, const char *bb) { mono(x + 10, y, a, 22, ink); mono(x + 420, y, bb, 22, ink); y += LH; };
  head("LOAD SHEET  (Load & balance)");
  std::snprintf(b, sizeof b, "%d / 78   bags %s", PLAN.pax, wfmt(o.bags)); row("Passengers", b);
  std::snprintf(b, sizeof b, "%s   CG %.1f %% MAC%s", wfmt(o.zfw), o.cg_zfw, o.over_mzfw ? "  OVER MZFW" : ""); row("Zero fuel weight", b);
  std::snprintf(b, sizeof b, "%s   (trip %s)", wfmt(PLAN.fuel), wfmt(PLAN.trip)); row("Block fuel", b);
  std::snprintf(b, sizeof b, "%s   CG %.1f %% MAC%s", wfmt(o.tow), o.cg_tow, o.over_mtow ? "  OVER MTOW" : ""); row("Takeoff weight", b);
  std::snprintf(b, sizeof b, "%s   CG %.1f %% MAC%s", wfmt(o.lw), o.cg_lw, o.over_mlw ? "  OVER MLW" : ""); row("Landing weight", b);
  std::snprintf(b, sizeof b, "%.1f deg NU   limits: %s", o.trim, wtv().name); row("Takeoff trim", b);
  y += 10;
  head("TAKEOFF  (Performance)");
  std::snprintf(b, sizeof b, "Flap %d   %s   OAT %+.0f C   QNH %.0f", PIN.to_flap, kRwyCond[perf_rwy_cond(PIN, 0)], PIN.oat, PIN.qnh); row("Conditions", b);
  int extra = 0; perf_cond_text(0, b, 46, 9999); if (b[0]) { row("", b); extra++; }
  std::snprintf(b, sizeof b, "V1 %.0f   VR %.0f   V2 %.0f", po.v1, po.vr, po.v2); row("Speeds", b);
  std::snprintf(b, sizeof b, "VFRI %.0f   VCLB %.0f", po.vfri, po.vclb); row("", b);
  std::snprintf(b, sizeof b, "TO %.1f %%   MTOP %.1f %%   MCL %.1f %%", po.tq_to, po.tq_mtop, po.tq_mcl); row("Torque", b);
  if (po.tod_m <= 0) std::snprintf(b, sizeof b, "no data"); else if (PRW[0].k >= 0) std::snprintf(b, sizeof b, "%.0f m   (%s %s: %.0f m)", po.tod_m, PRW[0].icao, PRW[0].id, PRW[0].len); else std::snprintf(b, sizeof b, "%.0f m", po.tod_m);
  row("Takeoff distance", b);
  y += extra ? 0 : 10;                                                            // the paper has no room left for more lines
  head("LANDING  (Performance)");
  std::snprintf(b, sizeof b, "Flap %d   %s   %s", PIN.ldg_flap, kRwyCond[perf_rwy_cond(PIN, 1)], kLdgCfg[PIN.l_cfg].name); row("Conditions", b);
  perf_cond_text(1, b, 46, 9999); if (b[0]) { row("", b); extra++; }
  std::snprintf(b, sizeof b, "VREF %.0f   VAPP %.0f   VGA %.0f", po.vref, po.vapp, po.vga); row("Speeds", b);
  if (po.ldr_m <= 0) std::snprintf(b, sizeof b, "no data"); else if (PRW[1].k >= 0) std::snprintf(b, sizeof b, "%.0f m   (%s %s: %.0f m)", po.ldr_m, PRW[1].icao, PRW[1].id, PRW[1].len); else std::snprintf(b, sizeof b, "%.0f m", po.ldr_m);
  row("Landing distance", b);
  y += extra ? 0 : 10;
  head("CLEARANCE");
  static const char *const F[4] = {"Cleared to", "Route / SID", "Climb / squawk", "ATIS / QNH"};
  for (int i = 0; i < 4; i++) { text(x + 10, y, F[i], 21, dim); rect(x + 220, y + 6, xr - x - 230, 1, dim); y += LH + 6 - extra * 3; }
}
static void sheet_ofp(int pg) {
  const Col ink{0.13f, 0.13f, 0.15f, 1};
  const int np = ofp_pages();
  paper(pg, np);
  const float x = KX + 40;
  text(x, KY + 52, "SIMBRIEF OFP", 26, ink, L, true);
  if (OFP_ok) { char b[96]; std::snprintf(b, sizeof b, "%s  %s - %s", OFP.callsign, OFP.orig, OFP.dest); text(KX + KW - 40, KY + 52, b, 26, ink, R, true); }
  rect(x, KY + 68, KW - 80, 2, ink);
  if (!OFP_text[0]) { text(KX + KW / 2, KY + KH / 2, "No OFP loaded - fetch one in the Route & OFP app.", 26, Col{0.45f, 0.45f, 0.47f, 1}, C); return; }
  const char *c = OFP_text;
  for (int i = 0; i < (pg - 1) * OFP_LINES && *c; c++) if (*c == '\n') i++;
  float y = KY + 104;
  for (int i = 0; i < OFP_LINES && *c; i++) {
    const char *e = std::strchr(c, '\n');
    const int n = e ? (int)(e - c) : (int)std::strlen(c);
    char l[112]; std::snprintf(l, sizeof l, "%.*s", n < 80 ? n : 80, c);
    mono(x, y, l, 20, ink);
    y += 24.5f;
    c = e ? e + 1 : c + n;
  }
}
void draw_kneeboard() {
  const Pal &p = P();
  const bool up = upright();                                                        // upright: the sheet over the whole width, the page buttons below it
  KH = app_bottom() - KY - (up ? 104 : 24);
  OFP_LINES = (int)((KH - 139) / 24.5f);
  text(KX + KW, 118, "Printed sheets - refreshed from the other apps", 22, p.sub, R);
  static const char *const DOC[2] = {"Flight summary", "SimBrief OFP"};
  const int nd = plan_sim() ? 1 : 2;
  if (plan_sim()) g_doc = 0;
  for (int i = 0; i < nd; i++) if (button(KX + i * 270, 80, 260, 56, DOC[i], g_doc == i ? B_ON : B_NORMAL, true, 24)) g_doc = i;
  const int np = g_doc == 1 ? ofp_pages() : 1;
  int &pg = g_pg[g_doc];
  if (pg > np) pg = np;
  if (pg < 1) pg = 1;
  if (g_doc == 0) sheet_summary(); else sheet_ofp(pg);
  if (button(up ? KX : KX - 190, up ? KY + KH + 16 : KY + KH / 2 - 60, up ? 260 : 150, up ? 64 : 120, "Prev page", B_NORMAL, pg > 1, 24)) pg--;
  if (button(up ? KX + KW - 260 : KX + KW + 40, up ? KY + KH + 16 : KY + KH / 2 - 60, up ? 260 : 150, up ? 64 : 120, "Next page", B_NORMAL, pg < np, 24)) pg++;
  const int w = wheel(KX, KY, KW, KH);
  if (w) pg = (int)clamp(pg - w, 1, np);
}

}  // namespace efb
}  // namespace dh8d
