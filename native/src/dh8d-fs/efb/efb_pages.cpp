// dh8d-fs EFB pages 1: SimBrief, OFP viewer, load & balance, performance.
#include <cmath>
#include <cstdio>
#include <cstring>
#include "efb.h"
#include "../../sys/avx/avx.h"
#include "../../sys/avx/fms_ctx.h"

namespace dh8d {
namespace efb {
const dh8::avx::fms::PlanRoute &route_plan();
using namespace ui;

static const char *F(const char *fmt, double v) {
  static char b[16][48]; static int k = 0;
  char *o = b[k++ & 15];
  if (std::isnan(v)) std::snprintf(o, 48, "---"); else std::snprintf(o, 48, fmt, v);
  return o;
}
static Col lime() { const Pal &p = P(); return SET.dark ? p.accent : p.mid; }

// ================================================================ SimBrief
static void draw_plan_route() {
  const Pal &p = P();
  card(40, 90, 700, 380, "Flight planner");
  text(64, 170, "Simulator route", 26, p.sub);
  text(64, 220, route_have() ? route_status() : "Import the route from the flight planner.", 26, p.sub);
  if (button(64, 270, 652, 84, "Import Route", B_ACCENT, true)) route_import();
  text(64, 400, "The planner route has no fuel, weights, winds, or alternate.", 24, p.sub);

  card(40, 500, 700, 500, "Use the plan");
  const bool ok = route_have();
  if (dh8::avx::fms::SETTINGS.dual_sync) { if (button(64, 570, 652, 80, "Send the route to the FMS", B_NORMAL, ok)) fms_uplink(); }
  else {
    if (button(64, 570, 318, 80, "Route to FMS 1", B_NORMAL, ok)) fms_uplink(1);
    if (button(398, 570, 318, 80, "Route to FMS 2", B_NORMAL, ok)) fms_uplink(2);
  }
  text(64, 690, fms_status()[0] ? fms_status() : "Send to FMS loads the imported route.", 24, p.sub);

  card(780, 90, 716, 910, "Flight");
  if (!ok) { text(804, 180, "No planner route imported.", 30, p.sub); return; }
  const auto &r = route_plan();
  float y = 170;
  char b[160];
  std::snprintf(b, sizeof b, "%s %s  ->  %s %s", r.orig, r.dep_rwy, r.dest, r.dest_rwy);
  text(804, y, b, 32, lime(), L, true); y += 56;
  const float w = 668, x = 804;
  kv(x, y, w, "SID", r.sid[0] ? r.sid : "none", p.text); y += 44;
  kv(x, y, w, "SID transition", r.sid_trans[0] ? r.sid_trans : "none", p.text); y += 44;
  kv(x, y, w, "STAR", r.star[0] ? r.star : "none", p.text); y += 44;
  kv(x, y, w, "STAR transition", r.star_trans[0] ? r.star_trans : "none", p.text); y += 44;
  if (r.app_type) std::snprintf(b, sizeof b, "type %d%s%s", r.app_type, r.app_suf[0] ? " " : "", r.app_suf);
  else std::snprintf(b, sizeof b, "none");
  kv(x, y, w, "Approach", b, p.text); y += 44;
  kv(x, y, w, "Approach transition", r.app_trans[0] ? r.app_trans : "none", p.text); y += 44;
  if (r.crz_ft > 0) std::snprintf(b, sizeof b, "%.0f ft", r.crz_ft); else std::snprintf(b, sizeof b, "none");
  kv(x, y, w, "Cruise", b, p.text); y += 56;
  text(x, y, "Enroute", 26, p.sub); y += 36;
  int shown = 0;
  for (int i = 0; i < r.n && shown < 12; i++) {
    const auto &leg = r.legs[i];
    if (leg.via[0]) std::snprintf(b, sizeof b, "%s  %s", leg.via, leg.ident[0] ? leg.ident : leg.name);
    else std::snprintf(b, sizeof b, "%s", leg.ident[0] ? leg.ident : leg.name);
    mono(x, y, b, 24, p.text); y += 32;
    shown++;
  }
  if (r.n > shown) { std::snprintf(b, sizeof b, "%d more", r.n - shown); text(x, y, b, 24, p.sub); }
}

void draw_simbrief() {
  const Pal &p = P();
  if (plan_sim()) { draw_plan_route(); return; }
  card(40, 90, 700, 380, "SimBrief account");
  text(64, 170, "User name or pilot ID", 26, p.sub);
  rrect(64, 186, 452, 72, 12, p.bg);
  const bool sb_mask = SET.sb_hide && SET.sb_id[0];
  text(84, 234, !SET.sb_id[0] ? "not set" : sb_mask ? "********" : SET.sb_id, 34, SET.sb_id[0] ? p.text : p.sub, L, true);
  if (!SET.sb_id[0]) {
    if (button(532, 186, 184, 72, "Edit")) keyboard_open(SET.sb_id, sizeof SET.sb_id, "SimBrief user name or pilot ID");
  } else if (sb_mask) {
    if (button(532, 186, 184, 72, "Show")) { SET.sb_hide = 0; save_settings(); }
  } else {
    if (button(532, 186, 88, 72, "Hide")) { SET.sb_hide = 1; save_settings(); }
    if (button(628, 186, 88, 72, "Edit")) keyboard_open(SET.sb_id, sizeof SET.sb_id, "SimBrief user name or pilot ID");
  }
  if (button(64, 290, 652, 84, OFP_busy ? "Fetching ..." : "Fetch latest OFP", B_ACCENT, !OFP_busy)) ofp_fetch();
  text(64, 420, OFP_err[0] ? OFP_err : OFP_ok ? "OFP ready" : "Plan your flight on simbrief.com, then fetch it here.", 26, OFP_err[0] ? p.warn : p.sub);

  card(40, 500, 700, 500, "Use the plan");
  const bool ok = OFP_ok;
  if (button(64, 570, 420, 80, "Load pax, cargo, fuel", B_NORMAL, ok)) ofp_load_now();
  if (button(500, 570, 216, 80, "Plan only", B_GHOST, ok)) ofp_to_load();
  if (button(64, 670, 652, 80, "Weights and weather -> Performance", B_NORMAL, ok)) { ofp_to_perf(); }
  if (dh8::avx::fms::SETTINGS.dual_sync) { if (button(64, 770, 652, 80, "Send the route to the FMS", B_NORMAL, ok && SET.sb_id[0])) fms_uplink(); }
  else {   // independent units: each one gets its own route
    if (button(64, 770, 318, 80, "Route to FMS 1", B_NORMAL, ok && SET.sb_id[0])) fms_uplink(1);
    if (button(398, 770, 318, 80, "Route to FMS 2", B_NORMAL, ok && SET.sb_id[0])) fms_uplink(2);
  }
  if (button(64, 870, 652, 80, "Read the full OFP", B_GHOST, ok && OFP_text[0])) go(P_OFP);
  text(64, 985, fms_status(), 24, p.sub);

  card(780, 90, 716, 910, "Flight");
  if (!ok) { text(804, 180, "No OFP loaded.", 30, p.sub); return; }
  float y = 170;
  char b[160];
  std::snprintf(b, sizeof b, "%s  %s", OFP.callsign, OFP.flt);
  text(804, y, b, 40, p.text, L, true); y += 56;
  std::snprintf(b, sizeof b, "%s %s  ->  %s %s%s%s", OFP.orig, OFP.orig_rwy, OFP.dest, OFP.dest_rwy, OFP.altn[0] ? "   altn " : "", OFP.altn);
  text(804, y, b, 32, lime(), L, true); y += 50;
  const float w = 668, x = 804;
  kv(x, y, w, "Aircraft", OFP.ac, p.text); y += 44;
  kv(x, y, w, "Distance / cruise", (std::snprintf(b, sizeof b, "%.0f nm  /  FL%03.0f", OFP.dist_nm, OFP.crz_ft / 100), b), p.text); y += 44;
  kv(x, y, w, "Time en route", (std::snprintf(b, sizeof b, "%d:%02d", (int)(OFP.ete_s / 3600), (int)std::fmod(OFP.ete_s / 60, 60)), b), p.text); y += 44;
  kv(x, y, w, "Passengers / cargo", (std::snprintf(b, sizeof b, "%s  /  %s", F("%.0f", OFP.pax), wfmt(OFP.cargo)), b), p.text); y += 56;
  kv(x, y, w, "ZFW", wfmt(OFP.zfw), OFP.zfw > MZFW() ? p.bad : p.text); y += 44;
  kv(x, y, w, "TOW", wfmt(OFP.tow), OFP.tow > MTOW() ? p.bad : p.text); y += 44;
  kv(x, y, w, "LDW", wfmt(OFP.ldw), OFP.ldw > MLW() ? p.bad : p.text); y += 56;
  kv(x, y, w, "Block fuel", wfmt(OFP.f_block), OFP.f_block > FUEL_MAX ? p.bad : p.text); y += 44;
  kv(x, y, w, "Trip / taxi", (std::snprintf(b, sizeof b, "%s  /  %s", wfmt(OFP.f_trip), wfmt(OFP.f_taxi)), b), p.text); y += 44;
  kv(x, y, w, "Contingency / alternate", (std::snprintf(b, sizeof b, "%s  /  %s", wfmt(OFP.f_cont), wfmt(OFP.f_altn)), b), p.text); y += 44;
  kv(x, y, w, "Final reserve / extra", (std::snprintf(b, sizeof b, "%s  /  %s", wfmt(OFP.f_res), wfmt(OFP.f_extra)), b), p.text); y += 56;
  text(x, y, "Route", 26, p.sub); y += 36;
  // route: wrapped by words, 3 lines max
  const char *r = OFP.route;
  for (int line = 0; line < 3 && *r; line++) {
    char l[80]; int n = 0, last_sp = -1;
    while (r[n] && n < 52) { if (r[n] == ' ') last_sp = n; n++; }
    if (r[n] && last_sp > 0) n = last_sp;
    std::snprintf(l, sizeof l, "%.*s", n, r);
    mono(x, y, l, 24, p.text); y += 32;
    r += n; while (*r == ' ') r++;
  }
}

// ================================================================ OFP text
void draw_ofp() {
  const Pal &p = P();
  static int scroll = 0;
  const float bot = app_bottom();
  card(40, 84, FW - 80, bot - 104);
  const int per = 30 + (int)((bot - FH) / 29);
  int total = 0;
  for (const char *c = OFP_text; *c; c++) if (*c == '\n') total++;
  scroll += -wheel(40, 84, FW - 80, bot - 104) * 5;
  if (button(FW - 220, 100, 160, 70, "Up")) scroll -= per - 2;
  if (button(FW - 220, bot - 104, 160, 70, "Down")) scroll += per - 2;
  if (button(FW - 220, 190, 160, 70, "Top", B_GHOST)) scroll = 0;
  scroll = (int)clamp(scroll, 0, total > per ? total - per : 0);
  const char *c = OFP_text;
  for (int i = 0; i < scroll && *c; c++) if (*c == '\n') i++;
  float y = 126;
  for (int i = 0; i < per && *c; i++) {
    const char *e = std::strchr(c, '\n');
    int n = e ? (int)(e - c) : (int)std::strlen(c);
    char l[112]; std::snprintf(l, sizeof l, "%.*s", n < 100 ? n : 100, c);
    mono(64, y, l, 24, p.text);
    y += 29;
    c = e ? e + 1 : c + n;
  }
  if (!OFP_text[0]) text(64, 140, "No OFP text.", 30, p.sub);
  textf(FW - 140, 300, 22, p.sub, C, "%d / %d", scroll + 1, total + 1);
}

void draw_load_sheet() {
  const Pal &p = P();
  card(40, 84, FW - 80, 920, "Load sheet (OFP)");
  if (!OFP_ok) { text(64, 180, "No OFP loaded. Fetch it on the Flight tab.", 30, p.sub); return; }
  char b[96];
  std::snprintf(b, sizeof b, "%s %s   %s -> %s   %s", OFP.callsign, OFP.flt, OFP.orig, OFP.dest, OFP.ac);
  text(64, 170, b, 32, lime(), L, true);
  const float xl = 64, xr = 800, w = 660;
  float y = 240;
  text(xl, y, "Payload", 28, p.text, L, true); y += 46;
  kv(xl, y, w, "Passengers", F("%.0f", OFP.pax), p.text); y += 44;
  kv(xl, y, w, "Bags", wfmt(OFP.bags), p.text); y += 44;
  kv(xl, y, w, "Cargo", wfmt(OFP.cargo), p.text); y += 44;
  kv(xl, y, w, "Payload", wfmt(OFP.payload), p.text); y += 70;
  text(xl, y, "Fuel", 28, p.text, L, true); y += 46;
  kv(xl, y, w, "Block fuel", wfmt(OFP.f_block), OFP.f_block > FUEL_MAX ? p.bad : p.text); y += 44;
  kv(xl, y, w, "Taxi", wfmt(OFP.f_taxi), p.text); y += 44;
  kv(xl, y, w, "Take-off fuel", wfmt(OFP.f_to), p.text); y += 44;
  kv(xl, y, w, "Trip", wfmt(OFP.f_trip), p.text); y += 44;
  kv(xl, y, w, "Landing fuel", wfmt(OFP.f_ldg), p.text);
  y = 240;
  text(xr, y, "Weights and limits", 28, p.text, L, true); y += 46;
  struct Wl { const char *k; double v, lim; };
  const Wl rows[3] = {{"ZFW", OFP.zfw, MZFW()}, {"TOW", OFP.tow, MTOW()}, {"LDW", OFP.ldw, MLW()}};
  for (const Wl &r : rows) {
    kv(xr, y, w, r.k, wfmt(r.v), r.v > r.lim ? p.bad : p.text); y += 40;
    std::snprintf(b, sizeof b, "limit %s, margin %s", wfmt(r.lim), wfmt(r.lim - r.v));
    text(xr + w, y, b, 22, r.v > r.lim ? p.bad : p.sub, R); y += 52;
  }
  std::snprintf(b, sizeof b, "Certified weight variant: %s", wtv().name);
  text(xr, y + 10, b, 24, p.sub);
  text(xr, y + 44, "(Settings > Units & Weights)", 22, p.sub);
}

// ================================================================ Load & balance
static void stepf(float x, float y, float w, const char *label, const char *val, double *v, double small, double big, double lo, double hi) {
  int d;
  if (stepper(x, y, w, label, val, &d, true)) *v = clamp(*v + (d == 1 || d == -1 ? d * small : d / 10 * big), lo, hi);
}
void draw_load() {
  const Pal &p = P();
  LbOut o; lb_compute(PLAN, o);
  card(40, 84, 720, 920, "Plan");
  double pax = PLAN.pax;
  float y = 130;
  char b[96];
  std::snprintf(b, sizeof b, "%d / 78", PLAN.pax);
  stepf(64, y, 672, "Passengers", b, &pax, 1, 10, 0, PAX_MAX); PLAN.pax = (int)pax; y += 76;
  stepf(64, y, 672, "Extra cargo", wfmt(PLAN.cargo), &PLAN.cargo, 10, 100, 0, HOLD_FWD + HOLD_AFT); y += 76;
  stepf(64, y, 672, "Block fuel", wfmt(PLAN.fuel), &PLAN.fuel, 50, 500, 0, FUEL_MAX); y += 76;
  stepf(64, y, 672, "Trip fuel", wfmt(PLAN.trip), &PLAN.trip, 50, 500, 0, FUEL_MAX); y += 90;
  for (int k = 0; k < Z_N; k++) { std::snprintf(b, sizeof b, "%d / %d", o.zone[k], kZoneSeats[k]); kv(64, y, 672, kZoneName[k], b, p.text, 26); y += 38; }
  kv(64, y, 672, "Bags (holds)", (std::snprintf(b, sizeof b, "%s  (fwd %s / aft %s)", wfmt(o.bags), wfmt(o.hold_fwd), wfmt(o.hold_aft)), b), o.hold_over ? p.bad : p.text, 26);
  y += 56;
  const bool ofp = !plan_sim();
  if (button(64, y, 320, 80, "From OFP", B_NORMAL, ofp && OFP_ok)) ofp_to_load();
  if (button(416, y, 320, 80, "Fuel target -> Ground", B_GHOST, true, 26)) { FUEL_TGT = PLAN.fuel; toast(T_INFO, "Refuel target %s", wfmt(FUEL_TGT)); }
  y += 100;
  const bool gnd = stopped_on_ground();
  if (button(64, y, 320, 90, "Load now", B_ACCENT, gnd && !lb_boarding())) lb_load_now();
  if (button(416, y, 320, 90, lb_boarding() == 1 ? "Boarding ..." : "Board", B_NORMAL, gnd && !lb_boarding())) lb_board_start();
  y += 110;
  if (lb_boarding()) bar(64, y, 672, 16, lb_board_progress(), p.ok);
  else if (!gnd) text(64, y + 16, "Loading only on the ground, stopped.", 24, p.warn);
  {   // fuel and cruise level of the plan
    FuelPlan f; fuel_check_plan(f, o); y = 880;
    if (PLAN.trip > 0) {
      kv(64, y, 672, "Minimum block fuel", wfmt(f.need), p.text, 24); y += 26;
      std::snprintf(b, sizeof b, "trip %s + 5 %%, alternate %s, 30 min %s, taxi %s", wfmt(f.trip), wfmt(f.altn), wfmt(f.hold), wfmt(f.taxi)); text(64, y, b, 20, p.sub); y += 32;
      kv(64, y, 672, f.extra >= -0.5 ? "Extra fuel" : "Block fuel too low by", wfmt(std::fabs(f.extra)), f.extra >= -0.5 ? p.ok : p.bad, 24); y += 32;
    } else { text(64, y, "Minimum block fuel: enter the trip fuel", 24, p.sub); y += 58; }
    if (f.kg_lo > 0) {
      const auto hm = [](double m) { static char t[4][12]; static int k = 0; char *q = t[k++ & 3]; const int v = (int)std::lround(m); std::snprintf(q, 12, "%d:%02d", v / 60, v % 60); return q; };
      if (f.gear) std::snprintf(b, sizeof b, "Usual trip, gear down, %.0f nm: %s, %s", f.nm, wfmt(f.kg_lo), hm(f.min_lo));
      else std::snprintf(b, sizeof b, "Usual trip, %.0f nm: %s, %s to %s, %s", f.nm, wfmt(f.kg_lo), hm(f.min_lo), wfmt(f.kg_hi), hm(f.min_hi));
      text(64, y, b, 20, PLAN.trip > 0 && (PLAN.trip < f.kg_lo * 0.8 || PLAN.trip > f.kg_hi * 1.25) ? p.warn : p.sub); y += 28;
    }
    if (f.fl_plan > f.fl) std::snprintf(b, sizeof b, "Cruise level FL%03.0f planned, FL%03.0f at most (ISA %+.0f)", f.fl_plan, f.fl, f.dt);
    else std::snprintf(b, sizeof b, "First cruise level: FL%03.0f at most (ISA %+.0f)", f.fl, f.dt);
    text(64, y, b, 20, f.fl_plan > f.fl ? p.warn : p.sub);
  }

  card(800, 84, 696, 600, "Weights");
  y = 170;   // clear of the card title
  const float x = 824, w = 648;
  kv(x, y, w, "Operating empty weight", wfmt(o.oew), p.text); y += 44;
  kv(x, y, w, "Crew (2)", wfmt(o.crew), p.text); y += 44;
  kv(x, y, w, (std::snprintf(b, sizeof b, "Passengers (%d x %s)", PLAN.pax, wfmt(SET.pax_kg)), b), wfmt(o.pax_kg), p.text); y += 44;
  kv(x, y, w, "Bags + cargo", wfmt(o.hold_fwd + o.hold_aft), p.text); y += 54;
  kv(x, y, w, "Zero fuel weight", wfmt(o.zfw), o.over_mzfw ? p.bad : p.text, 32); y += 30;
  text(x + w, y, (std::snprintf(b, sizeof b, "max %s", wfmt(MZFW())), b), 22, p.sub, R); y += 48;
  kv(x, y, w, "Takeoff weight", wfmt(o.tow), o.over_mtow ? p.bad : p.text, 32); y += 30;
  text(x + w, y, (std::snprintf(b, sizeof b, "max %s", wfmt(MTOW())), b), 22, p.sub, R); y += 48;
  kv(x, y, w, "Landing weight", wfmt(o.lw), o.over_mlw ? p.bad : p.text, 32); y += 30;
  text(x + w, y, (std::snprintf(b, sizeof b, "max %s", wfmt(MLW())), b), 22, p.sub, R); y += 52;
  kv(x, y, w, "Takeoff trim (approx.)", F("%.1f deg NU", o.trim), lime());

  card(800, 704, 696, 300, "Balance  (% MAC)");
  const float gx = 840, gw = 616, gy = 772, gh = 126;   // plot x 884..1456, weights 18..30 t
  const float px = gx + 44, pw = gw - 44;
  auto X = [&](double pct) { return (float)(px + (clamp(pct, 10, 40) - 10) / 30 * pw); };
  auto Y = [&](double kg) { return (float)(gy + gh - clamp((kg - 18000) / 12000, 0, 1) * gh); };
  rect(px, gy, pw, gh, p.card2);
  const double aft = cg_aft_limit();
  { const double top = MTOW(); const int N = 24;            // the allowed area, in strips: forward limit = function of the weight
    for (int i = 0; i < N; i++) { const double a = 18000 + (top - 18000) * i / N, c = 18000 + (top - 18000) * (i + 1) / N; const float x0 = X(cg_fwd_limit((a + c) / 2));
      rect(x0, Y(c), X(aft) - x0, Y(a) - Y(c) + 0.5f, Col{p.ok.r, p.ok.g, p.ok.b, 0.30f}); }
    line(X(13.8), Y(18000), X(13.8), Y(24040), p.ok, 3); line(X(13.8), Y(24040), X(cg_fwd_limit(top)), Y(top), p.ok, 3);
    line(X(cg_fwd_limit(top)), Y(top), X(aft), Y(top), p.ok, 3); line(X(aft), Y(top), X(aft), Y(18000), p.ok, 3); }
  for (int k = 10; k <= 40; k += 5) { line(X(k), gy + gh, X(k), gy + gh + 7, p.sub, 2); textf(X(k), gy + gh + 25, 18, p.sub, C, "%d", k); }
  for (int t = 18; t <= 30; t += 4) textf(px - 8, Y(t * 1000.0) + 6, 18, p.sub, R, SET.units_lb ? "%.0fk" : "%.0f t", SET.units_lb ? t * 2.20462 : (double)t);
  const struct { double v, kg; const char *n; Col c; } M[3] = {{o.cg_zfw, o.zfw, "ZFW", p.text}, {o.cg_tow, o.tow, "TOW", lime()}, {o.cg_lw, o.lw, "LW", p.sub}};
  line(X(M[0].v), Y(M[0].kg), X(M[1].v), Y(M[1].kg), p.sub, 2);
  for (auto &m : M) { const bool bad = m.v < cg_fwd_limit(m.kg) || m.v > aft; circle(X(m.v), Y(m.kg), 7, bad ? p.bad : m.c); }
  textf(X(M[1].v) + 14, Y(M[1].kg) + 6, 18, p.text, L, "TOW"); textf(X(M[0].v) - 14, Y(M[0].kg) + 6, 18, p.text, R, "ZFW");
  y = 952;
  std::snprintf(b, sizeof b, "ZFW %.1f %%   TOW %.1f %%   LW %.1f %%", o.cg_zfw, o.cg_tow, o.cg_lw);
  text(gx, y, b, 24, o.cg_bad ? p.bad : p.text, L, true);
  textf(gx + gw, 738, 20, aft < 36 ? p.bad : p.sub, R, aft < 36 ? "Stall system inop: fwd %.1f %%, aft %.0f %%" : "Limits: fwd %.1f %% at TOW, aft %.0f %%", o.cg_fwd_tow, aft);
  LbLive l; lb_live(l);
  std::snprintf(b, sizeof b, "Aircraft now: %s, fuel %s, CG %.1f %%, %d pax", wfmt(l.tow), wfmt(l.fuel), l.cg, l.pax);
  text(gx, y + 30, b, 20, p.sub);
}

// ================================================================ Performance
static void flapsel(float x, float y, const int *opts, int n, int *v) {
  for (int i = 0; i < n; i++) {
    char b[16]; std::snprintf(b, sizeof b, "Flap %d", opts[i]);
    if (button(x + i * 158, y, 148, 64, b, *v == opts[i] ? B_ON : B_NORMAL, true, 26)) *v = opts[i];
  }
}
static void big(float x, float y, const char *k, double v, Col c) {
  const Pal &p = P();
  text(x, y, k, 24, p.sub);
  text(x, y + 50, F("%.0f", v), 48, c, L, true);
}
static AV a_oat{"AMBIENT TEMPERATURE", "celsius", 0}, a_alt{"PLANE ALTITUDE", "feet", 0}, a_qnh{"SEA LEVEL PRESSURE", "millibars", 0},
    a_wdir{"AMBIENT WIND DIRECTION", "degrees", 0}, a_wspd{"AMBIENT WIND VELOCITY", "knots", 0};
static void cyc(float x, float y, float w, const char *lab, int *v, int n, int dir_tag) {
  char t[64]; std::snprintf(t, sizeof t, "%s", lab);
  if (button(x, y, w, 60, t, *v ? B_ON : B_NORMAL, true, 22)) *v = (*v + 1) % n;
  (void)dir_tag;
}
// messages of one side, operating limits (the first hard ones) in red; right of the last line: how many did not fit
static void warns(float x, float y, float w, char (*m)[72], int n, int hard, int fit = 3) {
  const Pal &p = P();
  for (int i = 0; i < n && i < fit; i++) text(x, y + i * 26, m[i], 22, i < hard ? p.bad : p.warn);
  if (n > fit) textf(x + w, y + (fit - 1) * 26, 22, p.sub, R, "+%d", n - fit);
}
// the runway condition key; a contaminant from the conditions panel shows as its class and goes when a class is chosen here
static void rwycond(float x, float y, float w, int s) {
  char b[64]; const int was = perf_rwy_cond(PIN, s); int v = was;
  std::snprintf(b, sizeof b, "Rwy: %s", kRwyCond[v]);
  cyc(x, y, w, b, &v, RC_N, s);
  if (v != was) { perf_cond_default(s, 0); (s ? PIN.l_rwy : PIN.to_rwy) = v; }
}
// the elevation line becomes the runway line as soon as the airport is known: "<" ">" = other runways of the airport,
// "Elev" = back to an elevation set by hand, "Rwy" = the runways again. Returns the height used.
static float rwyline(float x, float y, float w, int s, double *elev) {
  PerfRwy &r = PRW[s];
  const float vx = x + w - 4 * 72 - 200;
  char b[64];
  if (r.k < 0 || r.manual) {
    stepf(x, y, w, "Elevation", F("%.0f ft", *elev), elev, 50, 500, -1000, 14000);
    if (r.k >= 0 && button_t(x + 132, y + 4, 84, 54, "Rwy", s ? "Rwy (landing)" : "Rwy (takeoff)", B_NORMAL, true, 20)) perf_rwy_step(s, 0);
    return 62;
  }
  std::snprintf(b, sizeof b, "%s %s", r.icao, r.id); text(x, y + 40, b, 28, P().text, L, true);
  if (std::isnan(r.len)) std::snprintf(b, sizeof b, "%.0f ft", r.elev); else std::snprintf(b, sizeof b, "%.0f m   %.0f ft", r.len, r.elev);
  text(vx + 190, y + 41, b, 24, P().sub, R);
  if (button_t(vx + 208, y + 4, 64, 54, "<", s ? "< landing runway" : "< takeoff runway", B_NORMAL, r.n > 1, 26)) perf_rwy_step(s, -1);
  if (button_t(vx + 280, y + 4, 64, 54, ">", s ? "> landing runway" : "> takeoff runway", B_NORMAL, r.n > 1, 26)) perf_rwy_step(s, 1);
  if (button_t(vx + 352, y + 4, 136, 54, "Elev", s ? "Elev (landing)" : "Elev (takeoff)", B_NORMAL, true, 22)) r.manual = true;
  return 62;
}
static void rwydist(float x, float y, const char *what, double need, int s) {
  const PerfRwy &r = PRW[s];
  char b[96];
  if (need <= 0) { std::snprintf(b, sizeof b, "%s: no data", what); text(x, y, b, 25, P().bad, L, true); return; }
  if (r.k < 0 || r.manual || std::isnan(r.len)) { std::snprintf(b, sizeof b, "%s %.0f m", what, need); text(x, y, b, 25, P().text, L, true); return; }
  const double left = r.len - need;
  std::snprintf(b, sizeof b, "%s %.0f m, %s %.0f m", what, need, left < 0 ? "missing" : "margin", std::fabs(left));
  text(x, y, b, 25, left < 0 ? P().bad : P().text, L, true);
}
// ---- the conditions panel: line-up, surface, contaminant, approach, inoperative and missing parts
static bool g_cond = false;
static void seg(float x, float y, float w, const char *lab, const char *const *o, int n, int *v, const char *side, float lw = 158) {
  text(x, y + 40, lab, 26, P().sub);
  const float bx = x + lw, bw = (w - lw - (n - 1) * 8) / n;
  for (int i = 0; i < n; i++) {
    char t[64]; std::snprintf(t, sizeof t, "%s %s%s", lab, o[i], side);
    if (button_t(bx + i * (bw + 8), y, bw, 60, o[i], t, *v == i ? B_ON : B_NORMAL, true, 22)) *v = i;
  }
}
static void bits(float x, float y, float w, const char *const *o, const int *bit, int n, int *v) {
  const float bw = (w - (n - 1) * 8) / n;
  for (int i = 0; i < n; i++) if (button(x + i * (bw + 8), y, bw, 60, o[i], *v & bit[i] ? B_ON : B_NORMAL, true, 22)) *v ^= bit[i];
}
static float contam(float x, float y, float w, int s, const char *side) {
  const Pal &p = P();
  PerfCond &c = PIN.c;
  const int k = c.kind[s];
  char t[96];
  text(x, y + 40, "Runway", 26, p.sub);
  const float bx = x + 158, bw = w - 158;
  std::snprintf(t, sizeof t, "< contaminant%s", side); if (button_t(bx, y, 64, 60, "<", t, B_NORMAL, true, 28)) perf_cond_default(s, (k + kContamN - 1) % kContamN);
  rrect(bx + 72, y, bw - 144, 60, 14, k ? p.mid : p.card2);
  if (k) std::snprintf(t, sizeof t, "%s", kContam[k].name); else std::snprintf(t, sizeof t, "By class: %s", kRwyCond[s ? PIN.l_rwy : PIN.to_rwy]);
  text(bx + bw / 2, y + 39, t, 22, k ? rgb(0xFFFFFF) : p.text, C, true);
  std::snprintf(t, sizeof t, "> contaminant%s", side); if (button_t(bx + bw - 64, y, 64, 60, ">", t, B_NORMAL, true, 28)) perf_cond_default(s, (k + 1) % kContamN);
  y += 66;
  if (c.kind[s]) {
    const Contam &q = kContam[c.kind[s]];
    stepf(x, y, w, "Depth", F("%.0f mm", c.depth[s]), &c.depth[s], 1, 10, 1, 80); y += 62;
    stepf(x, y, w, "Specific gravity", F("%.2f", c.sg[s]), &c.sg[s], 0.05, 0.1, q.lo, q.hi); y += 62;
    std::snprintf(t, sizeof t, "Water equivalent %.1f mm: %s", POUT.wed[s], kRwyCond[perf_rwy_cond(PIN, s)]); text(x, y + 26, t, 22, POUT.wed[s] > 15.05 ? p.bad : p.text, L, true);
  } else text(x, y + 40, "Depth and gravity: choose the kind of contaminant", 22, p.sub);
  return 66 + 62 * 2 + 44;
}
// slope by hand, uphill positive; it goes with the runway
static void slope(float x, float y, float w, int s) {
  double &v = PIN.c.slope[s];
  stepf(x, y, w, "Slope (uphill +)", F(v ? "%+.1f %%" : "%.1f %%", v), &v, 0.1, 0.5, -3, 3);
  v = std::round(v * 10) / 10 + 0.0;
}
static void draw_cond() {
  const Pal &p = P();
  PerfCond &c = PIN.c;
  static const char *const LINE[3] = {"None", "90 deg", "180 deg"}, *const SURF[SF_N] = {"Paved", "Unpaved", "Restricted"}, *const APPR[AP_N] = {"Normal", "CAT II AP", "CAT II FD", "Steep", "850 rpm"},
    *const FAIR[4] = {"All there", "Upper off", "Lower off", "All off"}, *const M1[4] = {"Steering inop", "Spoilers inop", "Anti-skid inop", "Gear down"},
    *const PART[4] = {"De-ice boot", "Nose door", "Flap seal", "Aft stair"};
  static const int B1[4] = {MEL_NWS, MEL_SPLR, MEL_ASKID, MEL_GEAR}, BP[4] = {CDL_BOOT, CDL_NDOOR, CDL_SEAL, CDL_STAIR};
  card(40, 84, 720, 920, "Conditions: takeoff");
  float y = 146; const float x = 64, w = 672;
  seg(x, y, w, "Line-up", LINE, 3, &c.line, ""); y += 66;
  { double st = c.steer; if (c.line) stepf(x, y, w, "Nose wheel angle", F("%.0f deg", st), &st, 5, 10, 30, 70); else text(x, y + 40, "No runway lost while lining up", 22, p.sub); c.steer = (int)st; } y += 66;
  slope(x, y, w, 0); y += 66;
  seg(x, y, w, "Surface", SURF, SF_N, &c.surf[0], ""); y += 66;
  y += contam(x, y, w, 0, "");
  text(x, y + 28, "Aircraft, takeoff and landing", 26, p.text, L, true); y += 44;
  bits(x, y, w, M1, B1, 4, &c.mel); y += 66;
  if (button(x, y, 332, 60, "Max power, uptrim off", c.maxp ? B_ON : B_NORMAL, true, 22)) c.maxp = !c.maxp;
  if (button(x + 340, y, 332, 60, "Tailwind to 20 kt approved", c.tw20 ? B_ON : B_NORMAL, true, 22)) c.tw20 = !c.tw20;
  y += 96;
  warns(x, y, w, POUT.warn_to, POUT.nwarn_to, POUT.nhard_to);
  if (button(x, 924, 672, 68, "Back to the speeds", B_ACCENT, true, 28)) g_cond = false;

  card(780, 84, 716, 920, "Conditions: landing");
  y = 146; const float lx = 804, lw = 668;
  seg(lx, y, lw, "Approach", APPR, AP_N, &c.appr, "", 122); y += 66;
  stepf(lx, y, lw, "Landing OAT", F("%+.0f C", PIN.l_oat), &PIN.l_oat, 1, 10, -54, 50); y += 66;
  slope(lx, y, lw, 1); y += 66;
  seg(lx, y, lw, "Surface", SURF, SF_N, &c.surf[1], " (landing)"); y += 66;
  y += contam(lx, y, lw, 1, " (landing)");
  text(lx, y + 28, "Missing parts", 26, p.text, L, true);
  if (c.fair) { static const double KG[4] = {0, 160, 340, 450}; textf(lx + lw, y + 28, 22, p.sub, R, "Limited weights less %s", wfmt(KG[c.fair])); }
  y += 44;
  seg(lx, y, lw, "Fairings", FAIR, 4, &c.fair, ""); y += 66;
  bits(lx, y, lw, PART, BP, 4, &c.cdl); y += 96;
  warns(lx, y, lw, POUT.warn_ldg, POUT.nwarn_ldg, POUT.nhard_ldg);
  if (button(lx, 924, 668, 68, "Clear all conditions", B_NORMAL, true, 28)) c = PerfCond();
}
// what is active, right of a card title
static void active(float xr, int s, float maxw) {
  char b[200]; perf_cond_text(s, b, sizeof b, maxw);
  if (b[0]) text(xr, 119, b, 22, P().warn, R);
}
void draw_perf() {
  const Pal &p = P();
  { static double t = -10; if (now() - t > 1 || now() < t) { t = now(); perf_rwy_update(); } }
  perf_compute(PIN, POUT);
  if (g_cond) { draw_cond(); return; }
  char b[96];
  // ---- takeoff
  card(40, 84, 720, 920, "Takeoff"); active(736, 0, 540);
  float y = 128;   // below the card title
  const float x = 64, w = 672;
  stepf(x, y, w, "Takeoff weight", wfmt(PIN.tow), &PIN.tow, 100, 1000, 14000, 31000); y += 62;
  stepf(x, y, w, "OAT", F("%+.0f C", PIN.oat), &PIN.oat, 1, 10, -54, 50); y += 62;
  y += rwyline(x, y, w, 0, &PIN.elev_ft);
  stepf(x, y, w, "QNH", F("%.0f hPa", PIN.qnh), &PIN.qnh, 1, 10, 940, 1060); y += 62;
  static bool obst = false;   // the two wind lines give way to the obstacle while it is entered
  if (obst) { stepf(x, y, w, "Obstacle height", PIN.ob_h > 0 ? F("%.0f ft", PIN.ob_h) : "none", &PIN.ob_h, 10, 100, 0, 1500); y += 62; }
  else { stepf(x, y, w, "Head(+)/tailwind", F("%+.0f kt", PIN.wind_hw), &PIN.wind_hw, 1, 10, -20, 50); y += 62; }
  if (obst) { stepf(x, y, w, "From runway end", F("%.0f m", PIN.ob_d), &PIN.ob_d, 100, 1000, 0, 10000); y += 66; }
  else { stepf(x, y, w, "Crosswind", F("%.0f kt", PIN.xw), &PIN.xw, 1, 10, 0, 40); y += 66; }
  static const int tof[3] = {5, 10, 15};
  flapsel(x, y, tof, 3, &PIN.to_flap);
  if (button(x + 3 * 158 + 10, y, 188, 64, PIN.to_ice == 2 ? "Ice <1000 ft" : "Icing", PIN.to_ice ? B_ON : B_NORMAL, true, 26)) PIN.to_ice = (PIN.to_ice + 1) % 3;
  y += 70;
  rwycond(x, y, 250, 0);
  if (button(x + 258, y, 136, 60, "De-iced", PIN.to_deiced ? B_ON : B_NORMAL, true, 22)) PIN.to_deiced = !PIN.to_deiced;
  if (button(x + 402, y, 132, 60, "Reduced", PIN.to_reduced ? B_ON : B_NORMAL, true, 22)) PIN.to_reduced = !PIN.to_reduced;
  if (button(x + 542, y, 130, 60, "Bleeds off", PIN.bleeds_off ? B_ON : B_NORMAL, true, 22)) PIN.bleeds_off = !PIN.bleeds_off;
  y += 66;
  if (button(x, y, 124, 56, "Live wx", B_GHOST, true, 22)) {
    PIN.oat = std::round(a_oat.get()); PIN.qnh = std::round(a_qnh.get());
    if (S.on_ground) {
      if (PRW[0].k < 0 || PRW[0].manual) PIN.elev_ft = std::round(a_alt.get() / 10) * 10;
      perf_wind(0, a_wdir.get(), a_wspd.get());
    }
  }
  if (button(x + 132, y, 222, 56, "TOW from load plan", B_GHOST, true, 22)) { LbOut o; lb_compute(PLAN, o); PIN.tow = o.tow; PIN.lw = o.lw; }
  if (button(x + 362, y, 124, 56, "From OFP", B_GHOST, !plan_sim() && OFP_ok, 22)) ofp_to_perf();
  std::snprintf(b, sizeof b, obst ? "Wind" : PIN.ob_h > 0 ? "Obst %.0f ft" : "Obstacle", PIN.ob_h);
  if (button_t(x + 494, y, 178, 56, b, "Obstacle", obst || PIN.ob_h > 0 ? B_ON : B_GHOST, true, 22)) obst = !obst;
  y += 76;
  big(x, y, "V1", POUT.v1, lime()); big(x + 136, y, "VR", POUT.vr, lime()); big(x + 272, y, "V2", POUT.v2, lime());
  big(x + 408, y, "VFRI", POUT.vfri, p.text); big(x + 544, y, "VCLB", POUT.vclb, p.text);
  y += 86;
  std::snprintf(b, sizeof b, "Torque TO %.1f %%  MTOP %.1f %%  MCL %.1f %%", POUT.tq_to, POUT.tq_mtop, POUT.tq_mcl);
  text(x, y, b, 22, p.text, L, true); textf(x + w, y, 22, p.text, R, "Trim %.1f NU", POUT.trim); y += 28;
  rwydist(x, y, "Takeoff distance", POUT.tod_m, 0); y += 26;
  if (POUT.nwarn_to < 3) {
    const bool ob = PIN.ob_h > 0;
    int n = std::snprintf(b, sizeof b, ob ? "Climb %s" : "Limits: climb %s", wfmt(POUT.mto_clb));
    if (POUT.mto_rwy > 0) n += std::snprintf(b + n, sizeof b - n, "   runway %s", wfmt(POUT.mto_rwy));
    if (ob) std::snprintf(b + n, sizeof b - n, "   obst %s", POUT.mto_obs > 0 ? wfmt(POUT.mto_obs) : "none");
    text(x, y, b, 22, p.sub);
    if (ob) textf(x + w, y, 22, p.sub, R, "%+.1f / %.1f %%", POUT.gr_to, POUT.gr_obs); else textf(x + w, y, 22, p.sub, R, "One engine %+.1f %%", POUT.gr_to);
    y += 26;
  }
  warns(x, y, w, POUT.warn_to, POUT.nwarn_to, POUT.nhard_to);
  {   // SEND TO AVIONICS: PFD speed bugs (V1 / VR / V2, solid = VFRI, outline = VCLIMB) + ED torque; the label reads the bugs back
    const int bs = perf_bug_state(1);
    if (bs == 1) std::snprintf(b, sizeof b, "ON PFD: V1 %.0f VR %.0f V2 %.0f VFRI %.0f VCLB %.0f", perf_bug(0), perf_bug(1), perf_bug(2), perf_bug(3), perf_bug(4));
    else std::snprintf(b, sizeof b, "%s", bs == 2 ? "BUGS CHANGED - SEND TO AVIONICS (takeoff)" : POUT.nhard_to ? "NOT PERMITTED - SEND ANYWAY (takeoff)" : "SEND TO AVIONICS (takeoff)");
    if (button(x, 924, 672, 68, b, bs == 1 ? B_ON : POUT.nhard_to ? B_WARN : B_ACCENT, true, bs == 1 ? 26 : 28)) perf_send_to();
  }

  // ---- landing
  card(780, 84, 716, 920, "Landing"); active(1472, 1, 540);
  y = 128;
  const float lx = 804, lw = 668;
  stepf(lx, y, lw, "Landing weight", wfmt(PIN.lw), &PIN.lw, 100, 1000, 14000, 31000); y += 62;
  y += rwyline(lx, y, lw, 1, &PIN.l_elev_ft);
  stepf(lx, y, lw, "Head(+)/tailwind", F("%+.0f kt", PIN.l_wind), &PIN.l_wind, 1, 10, -20, 60); y += 62;
  stepf(lx, y, lw, "Gust", F("%.0f kt", PIN.l_gust), &PIN.l_gust, 1, 10, 0, 40);
  if (button_t(lx + 92, y + 4, 124, 54, metar_live_busy() ? "..." : "Live wx", "Live wx (landing)", B_GHOST, !metar_live_busy(), 22)) metar_live();
  y += 62;
  stepf(lx, y, lw, "Crosswind", F("%.0f kt", PIN.l_xw), &PIN.l_xw, 1, 10, 0, 40); y += 66;
  static const int ldf[5] = {0, 5, 10, 15, 35};
  const LdgCfg &cf = kLdgCfg[PIN.l_cfg];
  for (int i = 0; i < 5; i++) {
    char fb[16]; std::snprintf(fb, sizeof fb, "Flap %d", ldf[i]);
    const bool ok = cf.flaps >> i & 1;
    if (button(lx + i * 134, y, 126, 60, fb, PIN.ldg_flap == ldf[i] ? B_ON : B_NORMAL, ok, 22)) PIN.ldg_flap = ldf[i];
  }
  if (!(cf.flaps >> flap_idx(PIN.ldg_flap) & 1)) for (int i = 4; i >= 0; i--) if (cf.flaps >> i & 1) { PIN.ldg_flap = ldf[i]; break; }
  y += 68;
  rwycond(lx, y, 256, 1);
  if (button(lx + 264, y, 260, 60, "Icing (REF SPEEDS INCR)", PIN.ldg_ice ? B_ON : B_NORMAL, true, 22)) PIN.ldg_ice = !PIN.ldg_ice;
  { char t[8]; perf_cond_text(0, t, sizeof t, 40); const bool on = t[0] != 0; perf_cond_text(1, t, sizeof t, 40); if (button(lx + 532, y, 136, 60, "Conditions", on || t[0] ? B_ON : B_GHOST, true, 22)) g_cond = true; }
  y += 68;
  if (button(lx, y, 70, 60, "<", B_NORMAL, true, 28)) PIN.l_cfg = (PIN.l_cfg + kLdgCfgN - 1) % kLdgCfgN;
  rrect(lx + 78, y, 512, 60, 14, PIN.l_cfg ? P().bad : P().card2);
  text(lx + 78 + 256, y + 39, kLdgCfg[PIN.l_cfg].name, 22, PIN.l_cfg ? rgb(0xFFFFFF) : p.text, C, true);
  if (button(lx + 598, y, 70, 60, ">", B_NORMAL, true, 28)) PIN.l_cfg = (PIN.l_cfg + 1) % kLdgCfgN;
  y += 90;
  big(lx, y, "VREF", POUT.vref, lime()); big(lx + 170, y, "VAPP", POUT.vapp, lime()); big(lx + 340, y, "VGA", POUT.vga, p.text);
  big(lx + 510, y, "LDF", POUT.ldf * 100, p.text);
  text(lx + 600, y + 50, "%", 26, p.sub);
  y += 90;
  rwydist(lx, y, "Landing distance", POUT.ldr_m, 1); y += 28;
  if (POUT.lda_m > 0) std::snprintf(b, sizeof b, "Unfactored %.0f m   go-around limit", POUT.lda_m); else std::snprintf(b, sizeof b, "Go-around limit");
  textf(lx, y, 22, p.sub, L, "%s %s   one engine %+.1f %%", b, wfmt(POUT.mld_clb), POUT.gr_ga); y += 28;
  if (POUT.nwarn_ldg < 3 && POUT.be_ldg > 0) {
    int n = std::snprintf(b, sizeof b, "Brake limit: landing %.0f %%, stop at V1 %.0f %%", POUT.be_ldg, POUT.be_to);
    if (POUT.turn_min > 0) std::snprintf(b + n, sizeof b - n, ", turn-around %.0f min", std::ceil(POUT.turn_min / 5) * 5);
    text(lx, y, b, 22, p.sub); y += 28;
  }
  text(lx, y, "For simulation only, not for real flight planning.", 22, p.sub); y += 28;
  warns(lx, y, lw, POUT.warn_ldg, POUT.nwarn_ldg, POUT.nhard_ldg);
  {   // SEND TO AVIONICS: solid bug = VREF, outline bug = VGA
    const int bs = perf_bug_state(2);
    if (bs == 1) std::snprintf(b, sizeof b, "ON PFD: VREF %.0f (solid) VGA %.0f (outline)", perf_bug(3), perf_bug(4));
    else std::snprintf(b, sizeof b, "%s", bs == 2 ? "BUGS CHANGED - SEND TO AVIONICS (landing)" : POUT.nhard_ldg ? "NOT PERMITTED - SEND ANYWAY (landing)" : "SEND TO AVIONICS (landing)");
    if (button(lx, 924, 668, 68, b, bs == 1 ? B_ON : POUT.nhard_ldg ? B_WARN : B_ACCENT, true, bs == 1 ? 26 : 28)) perf_send_ldg();
  }
}

}  // namespace efb
}  // namespace dh8d
