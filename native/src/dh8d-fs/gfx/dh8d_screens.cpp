// dh8d-fs displays: display units on the DH8D_PANEL atlas, power / self test / brightness / reversion per unit, the per-frame sensor
// snapshot, shared helpers and the display-side logic (ESID baro, clock ET + CHR, SYS "ALL" page cycling). PFD1 + ED on L ESS, PFD2
// on R ESS, MFD1 L MAIN, MFD2 R MAIN (elec.cpp S.di.*_pwr), ESID standby bus. PFD knob OFF / NORM / MFD (OFF or a failed PFD
// reverts the same-side MFD to the PFD format), MFD knob PFD / NAV / ENG / SYS, SYS PAGE knob ELEC / ENG / FUEL / DOORS / ALL (ALL
// steps through every page). Original symbology for this project.
#include <cctype>
#include <cstring>
#include <string>
#include "../cb.h"
#include "../keep.h"
#include "dh8d_disp.h"
#include "../sys.h"
#include "disp_api.h"
#include "../dh8d_radio.h"
#include "../pwr.h"
#include "../perf_law.h"
#include "../coldsoak.h"
#include "../cb.h"
#include "../../core/core_int.h"
#include <MSFS/Render/nanovg.h>

namespace dh8d {
double sun_sin();   // air.cpp

namespace disp {
static TcasSource g_tcas = nullptr;
static FmsSource g_fms = nullptr;
static GpwsSource g_gpws = nullptr;
void set_tcas_source(TcasSource f) { g_tcas = f; }
void set_fms_source(FmsSource f) { g_fms = f; }
void set_gpws_source(GpwsSource f) { g_gpws = f; }
static int tcl_source(TcasTgt *out, int max, TcasState *st) {
  st->mode = W2.tcas_test ? 3 : W2.tcas_mode;
  st->ta = W2.tcas_ta; st->ra = W2.tcas_ra;
  st->ra_min_fpm = W2.ra_vs_lo; st->ra_max_fpm = W2.ra_vs_hi;
  st->abs_alt = RV.tcas_abs;
  int n = 0;
  for (int i = 0; i < TCL.n && n < max; i++) {
    const Intruder &t = TCL.t[i];
    out[n++] = {t.brg, t.rng_nm, t.dz_ft, t.vs_fpm, t.type};
  }
  return n;
}
TcasSource tcas_source() { return g_tcas ? g_tcas : tcl_source; }
FmsSource fms_source() { return g_fms; }
GpwsSource gpws_source() { return g_gpws; }
}  // namespace disp

namespace gfx {
using namespace dh8;

int F = 0;
FD D;
UnitState U[U_COUNT];
DispLogic L;

void no_neg_zero(char *s, bool plus) {
  for (char *p = s; *p; p++) {
    if (*p != '-' || (p > s && (std::isalnum((unsigned char)p[-1]) || p[-1] == '.'))) continue;   // a sign, not a dash in a word / range
    const char *q = p + 1; bool dig = false, zero = true;
    while (*q && (std::isdigit((unsigned char)*q) || *q == '.')) { if (*q != '.') { dig = true; if (*q != '0') zero = false; } q++; }
    if (!dig || !zero) continue;
    if (plus) *p = '+'; else std::memmove(p, p + 1, std::strlen(p + 1) + 1);
  }
}
// smoke probe (native/build/smoke_disp2.js): one value through the readout formatting
extern "C" __attribute__((export_name("dh8d_fmt_probe"))) const char *dh8d_fmt_probe(const char *fmt, double v) {
  static char b[64]; std::snprintf(b, sizeof b, fmt, v); no_neg_zero(b, std::strstr(fmt, "%+") != nullptr); return b;
}
void TF(float x, float y, float sz, Col c, int al, const char *fmt, ...) {
  char b[96]; va_list ap; va_start(ap, fmt); std::vsnprintf(b, sizeof b, fmt, ap); va_end(ap); no_neg_zero(b, std::strstr(fmt, "%+") != nullptr); T(x, y, b, sz, c, al);
}
float TXW = 1;
float tw(const char *s, float sz) { return g::text_w(F, s, sz) * TX_SQ * TXW; }
static int g_txt_n = 0;
#ifdef DH8D_EFB_SMOKE
// text record of every display unit for the offline tests: one line per text "x|y|size|align|colour|text", symbols "x|y|0|0|colour|#name"
static std::string g_log[U_COUNT + 1]; static int g_lu = -1;
static const char *col_name(Col c) {
  static const struct { Col c; const char *n; } K[] = {{WHT, "WHT"}, {GRN, "GRN"}, {CYN, "CYN"}, {MAG, "MAG"}, {AMB, "AMB"}, {YEL, "YEL"}, {RED, "RED"}, {BLK, "BLK"},
    {UBL, "UBL"}, {PURE_W, "WHT"}, {GRY, "GRY"}, {BG, "BG"}, {GND, "GND"}};
  for (const auto &k : K) if (std::fabs(k.c.r - c.r) + std::fabs(k.c.g - c.g) + std::fabs(k.c.b - c.b) < 0.01f) return k.n;
  return "OTHER";
}
static void log_add(float x, float y, float sz, int al, Col c, const char *p, const char *s) {
  if (g_lu < 0) return;
  char b[200]; std::snprintf(b, sizeof b, "%.0f|%.0f|%.1f|%d|%s|%s%s\n", x, y, sz, al, col_name(c), p, s); g_log[g_lu] += b;
}
void mark(const char *name, float x, float y, Col c) { log_add(x, y, 0, 0, c, "#", name); }
void text_rec(float x, float y, const char *s, float sz, Col c, int al) { log_add(x, y, sz, al, c, "", s); }
extern "C" __attribute__((export_name("dh8d_disp_texts"))) const char *dh8d_disp_texts(int u) { return u >= 0 && u <= U_COUNT ? g_log[u].c_str() : ""; }
struct LogUnit { explicit LogUnit(int u) { g_lu = u; g_log[u].clear(); } ~LogUnit() { g_lu = -1; } };
#else
struct LogUnit { explicit LogUnit(int) {} };
#endif
void T(float x, float y, const char *s, float sz, Col c, int al) {
  g_txt_n++;
#ifdef DH8D_EFB_SMOKE
  log_add(x, y, sz, al, c, "", s);
#endif
  const float k = TX_SQ * TXW;
  if (k <= 1.001f) { g::save(); g::translate(x, y); g::scale(k, 1); g::text(F, 0, 0, s, sz, c, al); g::restore(); return; }
  // Each glyph drawn at its own width in the middle of its cell.
  const float wt = g::text_w(F, s, sz) * k;
  float cx = al == g::CENTER ? x - wt / 2 : al == g::RIGHT ? x - wt : x;
  char ch[8];
  for (const char *p = s; *p;) {
    int n = 1; const unsigned char u = (unsigned char)*p;
    if (u >= 0xF0) n = 4; else if (u >= 0xE0) n = 3; else if (u >= 0xC0) n = 2;
    int i = 0; for (; i < n && p[i]; i++) ch[i] = p[i];
    ch[i] = 0; p += i;
    const float cw = g::text_w(F, ch, sz) * k;
    g::text(F, cx + cw / 2, y, ch, sz, c, g::CENTER);
    cx += cw;
  }
}
void title_box(float cx, float y, const char *s, float sz, Col c, bool inv) {
  const float w = tw(s, sz) + sz * 0.6f, h = sz * 1.15f;
  if (inv) g::rect(cx - w / 2, y - sz * 0.28f, w, h, c);
  box(cx - w / 2, y - sz * 0.28f, w, h, c, 2.5f);
  T(cx, y, s, sz, inv ? BLK : c, g::CENTER);
}
void black_box(float x, float y, float w, float h, Col edge, float lw) { g::rect(x, y, w, h, BLK); box(x, y, w, h, edge, lw); }
bool blink(double period, double duty) { return std::fmod(scr::now(), period) < period * duty; }

// ---- sensors -------------------------------------------------------------------------------------------------------
static AV a_ias{"AIRSPEED INDICATED", "knots", 0}, a_tas{"AIRSPEED TRUE", "knots", 0}, a_gs{"GROUND VELOCITY", "knots", 0};
static AV a_mach{"AIRSPEED MACH", "mach", 0}, a_vs{"VERTICAL SPEED", "feet per minute", 0};
static AV a_pitch{"PLANE PITCH DEGREES", "degrees", 0}, a_bank{"PLANE BANK DEGREES", "degrees", 0};
static AV a_hdg{"PLANE HEADING DEGREES MAGNETIC", "degrees", 0}, a_trk{"GPS GROUND MAGNETIC TRACK", "degrees", 0};
static AV a_slip{"TURN COORDINATOR BALL", "position", 0}, a_accel{"ACCELERATION BODY Z", "feet per second squared", 0};
static AV a_fdp{"AUTOPILOT FLIGHT DIRECTOR PITCH", "degrees", 0}, a_fdb{"AUTOPILOT FLIGHT DIRECTOR BANK", "degrees", 0};
static AV a_fdon{"AUTOPILOT FLIGHT DIRECTOR ACTIVE", "bool", 1};
static AV a_wdir{"AMBIENT WIND DIRECTION", "degrees", 0}, a_wvel{"AMBIENT WIND VELOCITY", "knots", 0}, a_magvar{"MAGVAR", "degrees", 0};
static AV a_lat{"PLANE LATITUDE", "degrees", 0}, a_lon{"PLANE LONGITUDE", "degrees", 0};
static AV a_flaps{"TRAILING EDGE FLAPS LEFT ANGLE", "degrees", 0}, a_flaph{"FLAPS HANDLE INDEX", "number", 0};
static AV a_gear[3] = {{"GEAR CENTER POSITION", "percent over 100", 0}, {"GEAR LEFT POSITION", "percent over 100", 0},
                       {"GEAR RIGHT POSITION", "percent over 100", 0}};
static AV a_gearh{"GEAR HANDLE POSITION", "bool", 0};
static AV a_spl[2] = {{"SPOILERS LEFT POSITION", "percent over 100", 0}, {"SPOILERS RIGHT POSITION", "percent over 100", 0}};
static AV a_ail[2] = {{"AILERON LEFT DEFLECTION PCT", "percent over 100", 0}, {"AILERON RIGHT DEFLECTION PCT", "percent over 100", 0}};
static AV a_elev{"ELEVATOR DEFLECTION PCT", "percent over 100", 0}, a_rud{"RUDDER DEFLECTION PCT", "percent over 100", 0};
static AV a_wt{"TOTAL WEIGHT", "kilograms", 0}, a_sat{"AMBIENT TEMPERATURE", "celsius", 0}, a_tat{"TOTAL AIR TEMPERATURE", "celsius", 0};
static AV a_aoa{"INCIDENCE ALPHA", "degrees", 0};
static AV a_stall{"STALL WARNING", "bool", 0}, a_ovs{"OVERSPEED WARNING", "bool", 0}, a_gnd{"SIM ON GROUND", "bool", 0};
static AV a_hasnav[2] = {{"NAV HAS NAV", "bool", 1}, {"NAV HAS NAV", "bool", 2}};
static AV a_hasloc[2] = {{"NAV HAS LOCALIZER", "bool", 1}, {"NAV HAS LOCALIZER", "bool", 2}};
static AV a_hasgs[2] = {{"NAV HAS GLIDE SLOPE", "bool", 1}, {"NAV HAS GLIDE SLOPE", "bool", 2}};
static AV a_hasdme[2] = {{"NAV HAS DME", "bool", 1}, {"NAV HAS DME", "bool", 2}};
static AV a_cdi[2] = {{"NAV CDI", "number", 1}, {"NAV CDI", "number", 2}}, a_gsi[2] = {{"NAV GSI", "number", 1}, {"NAV GSI", "number", 2}};
static AV a_dme[2] = {{"NAV DME", "nautical miles", 1}, {"NAV DME", "nautical miles", 2}};
static AV a_radial[2] = {{"NAV RADIAL", "degrees", 1}, {"NAV RADIAL", "degrees", 2}};
static AV a_obs[2] = {{"NAV OBS", "degrees", 1}, {"NAV OBS", "degrees", 2}};
static AV a_tofrom[2] = {{"NAV TOFROM", "enum", 1}, {"NAV TOFROM", "enum", 2}};
static AV a_navf[2] = {{"NAV ACTIVE FREQUENCY", "megahertz", 1}, {"NAV ACTIVE FREQUENCY", "megahertz", 2}};
static AV a_adfr[2] = {{"ADF RADIAL", "degrees", 1}, {"ADF RADIAL", "degrees", 2}};
static AV a_adfs[2] = {{"ADF SIGNAL", "number", 1}, {"ADF SIGNAL", "number", 2}};
static AV a_adff[2] = {{"ADF ACTIVE FREQUENCY", "kilohertz", 1}, {"ADF ACTIVE FREQUENCY", "kilohertz", 2}};
static AV a_mk{"MARKER BEACON STATE", "enum", 0};
static AV a_exit[6] = {{"EXIT OPEN", "percent over 100", 0}, {"EXIT OPEN", "percent over 100", 1}, {"EXIT OPEN", "percent over 100", 2},
                       {"EXIT OPEN", "percent over 100", 3}, {"EXIT OPEN", "percent over 100", 4}, {"EXIT OPEN", "percent over 100", 5}};
static int lv_brk_p = -1, lv_brk_t = -1, zid = -2, zu = -1;

// shown from 4 kt, gone below 1 kt.
static void ias_trend(double acc) {
  static double t0 = -1, a1 = 0, v = 0, b = 0, out = 0; static bool on = false;
  const double t = dh8d::now(), d = t - t0;
  if (t0 < 0 || d < 0 || d > 1 || std::fabs(D.ias - v) > 25) { v = D.ias; a1 = acc; b = -acc; out = 0; on = false; t0 = t; D.accel = 0; D.trend_on = false; return; }
  t0 = t;
  if (d > 0) {
    a1 += (clamp(acc, -12, 12) - a1) * (1 - std::exp(-d / 0.8));
    const double e = D.ias - v;
    v += (a1 + b + 0.6 * e) * d; b += 0.09 * e * d;
    out += (a1 + b - out) * (1 - std::exp(-d / 1.2));
  }
  const double tr = std::fabs(out) * 10;
  on = on ? tr > 1 : tr > 4;
  D.accel = out; D.trend_on = on;
  { static int l_t = -2; if (l_t == -2) l_t = lv("DH8D_PFD_TREND"); lvs(l_t, on ? out * 10 : 0); }   // kt in 10 s, 0 = no arrow
}

static void snapshot() {
  D.ias = std::fmax(a_ias.get(), 0); for (int i = 0; i < 3; i++) D.iasn[i] = S.ias > 1 ? clamp(D.ias * SX.adc_ias[i] / S.ias, 0.0, D.ias) : D.ias;
  D.tas = a_tas.get(); D.gs = a_gs.get(); D.mach = a_mach.get(); D.vs = a_vs.get();
  D.pitch = -a_pitch.get(); D.bank = -a_bank.get(); D.hdg = wrap360(a_hdg.get()); D.trk = wrap360(a_trk.get());
  D.ra = S.ra;
  if (W2.ra_test > 0) D.ra = W2.ra_test;
  // altitudes and settings: altimeter 1 of the simulator and the two BARO SET knobs (S.ap.baro, afcs.cpp), see airdata.cpp
  for (int i = 0; i < 2; i++) { D.alt[i] = adc_alt(i); D.baro_mb[i] = S.ap.baro[i] > 700 ? S.ap.baro[i] : 1013.25; }
  D.baro_mb[2] = L.esid_std ? 1013.25 : L.esid_baro;
  D.alt[2] = alt_at(D.baro_mb[2]); D.alt[2] += law::stby_alt_err(a_flaps.get(), D.iasn[2], D.alt[2]);
  D.slip = a_slip.get(); ias_trend(a_accel.get() * 0.5925);      // body axis acceleration in kt / s -> D.accel, D.trend_on
  D.fdp = -a_fdp.get(); D.fdb = -a_fdb.get(); D.fd_on = a_fdon.get() > 0.5;
  D.wdir = a_wdir.get(); D.wvel = a_wvel.get(); D.magvar = a_magvar.get(); D.lat = a_lat.get(); D.lon = a_lon.get();
  D.flaps_deg = a_flaps.get(); D.flap_handle = a_flaph.get();
  for (int i = 0; i < 3; i++) D.gear[i] = a_gear[i].get();
  D.gear_handle = a_gearh.get();
  for (int i = 0; i < 2; i++) { D.spl[i] = a_spl[i].get(); D.ail[i] = a_ail[i].get(); }
  D.elev = a_elev.get(); { static int lk = -1; if (lk < 0) lk = lv("DH8D_RUD_FULL"); const double k = lvg(lk); D.rud = a_rud.get() / (k > 0.2 ? k : 1); }
   D.weight_kg = a_wt.get(); D.sat = a_sat.get(); D.tat = a_tat.get(); D.aoa = a_aoa.get();
  D.stall = a_stall.get() > 0.5; D.ovs = a_ovs.get() > 0.5; D.on_ground = a_gnd.get() > 0.5;
  for (int i = 0; i < 2; i++) {
    NavRx &n = D.nav[i];
    n.nav = a_hasnav[i].get() > 0.5; n.loc = a_hasloc[i].get() > 0.5; n.gs = a_hasgs[i].get() > 0.5; n.dme = a_hasdme[i].get() > 0.5;
    n.cdi = a_cdi[i].get() / 127.0; n.gsi = -a_gsi[i].get() / 119.0; n.dme_nm = a_dme[i].get(); n.radial = a_radial[i].get();
    n.obs = a_obs[i].get(); n.tofrom = (int)a_tofrom[i].get(); n.freq = a_navf[i].get();
    n.ils = ils_freq(n.freq * 1e6);
    { static int li[2] = {-2, -2}; if (li[i] == -2) li[i] = lv(i ? "DH8D_NAV2_IS_ILS" : "DH8D_NAV1_IS_ILS"); lvs(li[i], n.ils ? 1 : 0); }
    D.adf[i].valid = a_adfs[i].get() > 0; D.adf[i].rel = a_adfr[i].get(); D.adf[i].freq = a_adff[i].get();
  }
  D.marker = (int)a_mk.get();
  if (zid == -2) { zid = plat::evar_id("ZULU TIME"); zu = plat::unit_id("seconds"); }
  D.zulu_s = zid >= 0 ? plat::evar_get(zid, zu) : 0;
  { static int lid = -2; if (lid == -2) lid = plat::evar_id("LOCAL TIME"); D.local_s = lid >= 0 ? plat::evar_get(lid, zu) : D.zulu_s; }   // clock SEL
  static int zd = -2, zm = -2, zy = -2, un = -2;
  if (zd == -2) { zd = plat::evar_id("ZULU DAY OF MONTH"); zm = plat::evar_id("ZULU MONTH OF YEAR"); zy = plat::evar_id("ZULU YEAR"); un = plat::unit_id("number"); }
  D.zday = zd >= 0 ? (int)plat::evar_get(zd, un) : 0; D.zmon = zm >= 0 ? (int)plat::evar_get(zm, un) : 0; D.zyear = zy >= 0 ? (int)plat::evar_get(zy, un) : 0;
  { static int ldv[6] = {-2, -2, -2, -2, -2, -2};
    for (int i = 0; i < 6; i++) { if (ldv[i] == -2) { char n[16]; std::snprintf(n, sizeof n, "DH8D_DOOR_V%d", i); ldv[i] = lv(n); }
      D.door_v[i] = std::fmax(a_exit[i].get(), lvg(ldv[i])); D.door[i] = D.door_v[i] > 0.05; } }
  D.brake_psi = lvg(lv_brk_p); D.brake_c = lvg(lv_brk_t);
}

int adc_of(int s) { const int k = (int)std::lround(ctl(ADC_SRC1)); return k == 1 ? s : k == 0 ? 0 : 1; }
SideAhrs::SideAhrs(int u) : p(D.pitch), b(D.bank), h(D.hdg) { D.pitch += SX.ahrs_err[u][0]; D.bank += SX.ahrs_err[u][1]; D.hdg = wrap360(D.hdg + (D.hdg_err = SX.ahrs_err[u][2])); }
int att_of(int s) { const int k = (int)std::lround(ctl(ATT_HDG_SRC1)); return k == 1 ? s : k == 0 ? 0 : 1; }
bool adc_one() { return std::lround(ctl(ADC_SRC1)) != 1; }
bool att_one() { return std::lround(ctl(ATT_HDG_SRC1)) != 1; }

static int lv_vb[5] = {-1, -1, -1, -1, -1}, lv_vb2[5] = {-1, -1, -1, -1, -1}, lv_dh[2] = {-1, -1}, lv_mda[2] = {-1, -1};
static double vb_seen[5] = {-1, -1, -1, -1, -1};   // captain set as left by the panels last frame
static bool vb_passed[2][3];
static bool vb_v1r_off = false, vb_flown = false;
static int lv_sel[2], lv_set[2], lv_mins[2], lv_minsinc[2], lv_bugsel[2], lv_minsel[2], lv_aural = -1;
static double sel_prev[2];
static void bind_icp() {
  static const char *VB[5] = {"DH8D_BUG_V1", "DH8D_BUG_VR", "DH8D_BUG_V2", "DH8D_BUG_REF1", "DH8D_BUG_REF2"};
  static const char *VB2[5] = {"DH8D_BUG2_V1", "DH8D_BUG2_VR", "DH8D_BUG2_V2", "DH8D_BUG2_REF1", "DH8D_BUG2_REF2"};
  for (int i = 0; i < 5; i++) { lv_vb[i] = lv(VB[i]); lv_vb2[i] = lv(VB2[i]); }
  lv_dh[0] = lv("DH8D_DH1"); lv_dh[1] = lv("DH8D_DH2"); lv_mda[0] = lv("DH8D_MDA1"); lv_mda[1] = lv("DH8D_MDA2");
  for (int s = 0; s < 2; s++) {
    char n[40];
    std::snprintf(n, sizeof n, "DH8D_ICP%d_SEL", s + 1); lv_sel[s] = lv(n);
    std::snprintf(n, sizeof n, "DH8D_ICP%d_SET_INC", s + 1); lv_set[s] = lv(n);
    std::snprintf(n, sizeof n, "DH8D_ICP%d_MINS", s + 1); lv_mins[s] = lv(n);
    std::snprintf(n, sizeof n, "DH8D_ICP%d_MINS_INC", s + 1); lv_minsinc[s] = lv(n);
    std::snprintf(n, sizeof n, "DH8D_ICP%d_BUGSEL", s + 1); lv_bugsel[s] = lv(n);
    std::snprintf(n, sizeof n, "DH8D_ICP%d_MINSEL", s + 1); lv_minsel[s] = lv(n);
  }
  lv_aural = lv("DH8D_MINIMUMS_AURAL");
}
// yellow with the BLEED FLOW selector at NORM, white at MIN. MAX takes more air than NORM, so it is yellow as well. Test output
// L:DH8D_BLEED_LGD1 / 2.
int bleed_legend(int i) {
  static int l_b[2] = {-1, -1};
  if (l_b[0] < 0) { l_b[0] = lv("DH8D_BLEED_LGD1"); l_b[1] = lv("DH8D_BLEED_LGD2"); }
  i &= 1;
  const bool on = S.ai.bleed[i] && (PW.rdc_np_ldg || ((PW.rating[i] == R_NTOP || PW.rating[i] == R_RTOP || PW.rating[i] == R_MTOP) && PW.np_tgt[i] >= 1015));
  const int c = !on ? 0 : (int)std::lround(ctl(BLEED_FLOW)) <= 0 ? 1 : 2;
  lvs(l_b[i], c);
  return c;
}
int bug_sel(int s) { return (int)lvg(lv_bugsel[s & 1]); }
static void icp_update() {
  bleed_legend(0); bleed_legend(1);   // L:DH8D_BLEED_LGD1 / 2 every frame, also with the ED off
  static double aural_t = -1, prev_ra = 1e9, prev_alt = 1e9, air_t = 1.0;
  const double t = now();
  air_t = S.hy.wow ? 0 : air_t + dt();
  const bool gnd = air_t < 1.0;
  // a skip on the take-off roll brings them back, after a real lift-off (1 s) they stay off until SEL is pressed on the ground
  bool &flown = vb_flown;
  static double sel_t[2] = {0, 0};
  const bool vset = gnd && S.ias < 50;   // V1 / VR / V2 can be selected
  if (!gnd) flown = true;
  // captain set changed from outside the panels (EFB SEND TO AVIONICS, a loaded state): the F/O PFD gets it as well
  for (int i = 0; i < 5; i++) { const double v = lvg(lv_vb[i]); if (v != vb_seen[i]) { lvs(lv_vb2[i], v); if (vset && i < 3) flown = false; } }
  for (int s = 0; s < 2; s++) {
    const int *vbl = s ? lv_vb2 : lv_vb;
    for (int i = 0; i < 3; i++) {
      const double v = lvg(vbl[i]);
      if (!flown) vb_passed[s][i] = false;
      else if (!gnd && v > 0 && S.ias >= v + (i == 2 ? 40 : 0)) vb_passed[s][i] = true;
    }
  }
  for (int s = 0; s < 2; s++) {
    const int *vbl = s ? lv_vb2 : lv_vb;
    const bool pwr = U[s ? U_PFD2 : U_PFD1].pwr || U[s ? U_MFD2 : U_MFD1].pwr;
    const double sv = lvg(lv_sel[s]);
    int sel = (int)lvg(lv_bugsel[s]);
    { static bool first[2] = {true, true};
      if (first[s]) { first[s] = false; if (sel == 0 && S.on_ground && lvg(vbl[0]) <= 0) { sel = 5; lvs(lv_bugsel[s], sel); } } }
    // Ground below 50 kt V1 > VR > V2 > #1 > #2 > none, else #1 > #2 > none
    { static int sel_was[2] = {-1, -1}; if (sel != sel_was[s]) { sel_was[s] = sel; sel_t[s] = t; } }   // also when selected from outside the panel
    if (sel < 0 || sel > 5 || (sel < 3 && !vset)) { sel = 5; lvs(lv_bugsel[s], sel); }
    if (pwr && sv >= 0.5 && sel_prev[s] < 0.5) {
      sel = sel >= 5 ? (vset ? 0 : 3) : sel + 1; lvs(lv_bugsel[s], sel); sel_t[s] = t;
      if (vset) flown = false;
    }
    sel_prev[s] = sv;
    int im = 1;
    const int n = enc_fast(s ? ICP2_SET : ICP1_SET, 2, 5, &im);   // consumes L:DH8D_ICPn_SET_INC and turns the knob (L:DH8D_ENCANIM_*)
    if (n && pwr && sel <= 4) {   // 5 = no selection
      sel_t[s] = t;
      double v = lvg(vbl[sel]);
      if (v <= 0) v = n < 0 ? 0 : sel >= 3 ? std::fmax(std::round(S.ias), 100) : 100;   // first click: start value (estimate)
      else v = enc_snap(v, 1, n, im);
      v = v <= 0 || (v < 51 && n < 0) ? 0 : clamp(v, 51, 400);   // turned below 51 kt: out of view
      if (sel < 3) { lvs(lv_vb[sel], v); lvs(lv_vb2[sel], v); } else lvs(vbl[sel], v);
    }
    if (sel < 5 && t - sel_t[s] > 5) { sel = 5; lvs(lv_bugsel[s], sel); }
    const int mins = (int)std::lround(ctl(s ? ICP2_MINS : ICP1_MINS));
    lvs(lv_minsel[s], mins);
    int mm = 1;
    const int m = enc_fast(s ? ICP2_MINS_SET : ICP1_MINS_SET, 5, 10, &mm);   // L:DH8D_ICPn_MINS_INC, knob animation
    if (m) {
      if (pwr) {
        const int l = mins ? lv_mda[s] : lv_dh[s];
        lvs(l, clamp(enc_snap(lvg(l), mins ? 10 : 1, m, mm), 0, mins ? 20000 : 990));   // DH in 1 ft steps, faster turning = larger steps
      }
    }
  }
  for (int i = 0; i < 5; i++) vb_seen[i] = lvg(lv_vb[i]);
  vb_v1r_off = flown || (!S.hy.wow && S.ias >= 60);
  // minimums aural: the higher decision height, above 50 ft; without one the captain's MDA
  const double dhm = std::fmax(lvg(lv_dh[0]), lvg(lv_dh[1])), dh = dhm > 50 ? dhm : 0, mda = dhm > 0 ? 0 : lvg(lv_mda[0]);
  if (!S.on_ground && S.vs < 0) {
    if (dh > 0 && prev_ra >= dh && S.ra < dh) aural_t = t;
    else if (dh <= 0 && mda > 0 && prev_alt >= mda && S.alt < mda) aural_t = t;
  }
  prev_ra = S.ra; prev_alt = S.alt;
  lvs(lv_aural, aural_t >= 0 && t - aural_t < 1.0 ? 1 : 0);
}
int vbug(int i) { return i < 0 || i > 4 ? 0 : (int)std::lround(lvg(lv_vb[i])); }   // captain set
int vbug_side(int s, int i) { return i < 0 || i > 4 ? 0 : (int)std::lround(lvg((s & 1) ? lv_vb2[i] : lv_vb[i])); }
bool vbug_dropped(int s, int i) { return i >= 0 && i < 3 && (vb_passed[s & 1][i] || (i < 2 && vb_v1r_off)); }   // V1 / VR / V2 flown past in the air
bool vbug_v1r_off() { return vb_v1r_off; }   // V1 and VR: nothing left of them on the PFD
double dh_ft(int s) { return iop_lost(s & 1) > 1.2 ? 0 : lvg(lv_dh[s & 1]); }
double mda_ft(int s) { return iop_lost(s & 1) > 1.2 ? 0 : lvg(lv_mda[s & 1]); }

// ---- units: power, self test ---------------------------------------------------------------------------------------
static bool unit_power(int u) {
  const Disp &d = S.di;
  static int l_hot = -1; if (l_hot < 0) l_hot = lv("DH8D_DU_OVHT_OFF");
  if (u <= U_ED && lvg(l_hot) > 0.5) return false;
  switch (u) {
    case U_PFD1: return d.pfd_pwr[0];
    case U_PFD2: return d.pfd_pwr[1];
    case U_MFD1: return d.mfd_pwr[0];
    case U_MFD2: return d.mfd_pwr[1];
    case U_ED: return d.ed_pwr;
    case U_ESID: return d.isis_pwr;
    case U_ARCDU1: return d.arcdu_pwr[0];
    case U_ARCDU2: return d.arcdu_pwr[1];
    case U_CLK1: return cbp(CB_CLOCK1) || cbp(CB_CLOCK1_B);
    case U_CLK2: return cbp(CB_CLOCK2) || cbp(CB_CLOCK2_B);
    default: return S.el.v_stby > 18 || S.el.dc_any();
  }
}
static const double TEST_S[U_COUNT] = {4, 4, 4, 4, 4, 3, 1.5, 1.5, 0.6, 0.6};
int boot_phase(Unit u) {
  const UnitState &st = U[u];
  if (!st.pwr) return 0;
  const double e = scr::now() - st.on_t;
  return e < 0.8 ? 0 : e < 0.8 + TEST_S[u] ? 1 : 2;
}
// w is the 4:3 active strip (in_du), the glass is w / DU_ACT wide (0.930, all five units). - ARCDU: dark screen, white TEST / IN /
// PROGRESS on three rows in its own lettering (dh8d_arcdu.cpp arcdu_selftest). - ESID and clocks: dark screen during their test time
// (ESID: then its ALIGNING phase, dh8d_misc.cpp esid()). its 30 s is the wait per display in that reset procedure, not the length of
// the normal power-up test.
void arcdu_selftest(float w, float h);   // dh8d_arcdu.cpp
void ed_sys_page(int pg);   // dh8d_mfd.cpp
void draw_selftest(Unit u, float w, float h) {
  static int l_mask = -1, l_txt = -1, mask = 0, txt = 0; static double ft = -1;
  if (l_mask < 0) { l_mask = lv("DH8D_SELFTEST_MASK"); l_txt = lv("DH8D_SELFTEST_TXT"); }
  if (scr::now() != ft) { ft = scr::now(); mask = 0; txt = 0; }
  const int n0 = g_txt_n;
  g::rect(0, 0, w, h, BG);
  if (u <= U_ED) {
    const float gw = w / 0.930f, t = 0.017f * gw, cx = w * 0.5f, bw = 0.37f * gw;
    const float ytop = h * (1 - 0.29f), yfoot = h * (1 - 0.66f);
    g::rect(cx - bw / 2, ytop - t, bw, t, GRN);            // crossbar
    g::rect(cx - t / 2, yfoot, t, ytop - t - yfoot, GRN);  // stem
  } else if (u == U_ARCDU1 || u == U_ARCDU2) arcdu_selftest(w, h);
  mask |= 1 << u; txt += g_txt_n - n0;
  lvs(l_mask, mask); lvs(l_txt, txt);
}

// ---- shared nav pieces -------------------------------------------------------------------------------------------
void hsi_rose(float cx, float cy, float R, double hdg, bool arc, float arc_half, Col tick) {
  g::save(); g::translate(cx, cy);
  // every tick in one stroked path
  NVGcontext *vg = g::vg();
  nvgBeginPath(vg);
  for (int d = 0; d < 360; d += 5) {
    const double rel = wrap180(d - hdg);
    if (arc && std::fabs(rel) > arc_half) continue;
    const float a = rad(90 - (float)rel);
    const float r1 = R > 120 ? R - (d % 10 == 0 ? R * 0.112f : R * 0.062f) : R - (d % 10 == 0 ? std::fmin(R * 0.12f, 21.f) : std::fmin(R * 0.065f, 11.f));
    nvgMoveTo(vg, std::cos(a) * R, std::sin(a) * R); nvgLineTo(vg, std::cos(a) * r1, std::sin(a) * r1);
  }
  nvgStrokeWidth(vg, R > 120 ? 4.2f : 2.4f); nvgStrokeColor(vg, nvgRGBAf(tick.r, tick.g, tick.b, tick.a)); nvgStroke(vg);
  for (int d = 0; d < 360; d += 30) {
    const double rel = wrap180(d - hdg);
    if (arc && std::fabs(rel) > arc_half) continue;
    const float a = rad(90 - (float)rel);
    char b[4]; std::snprintf(b, sizeof b, "%d", d / 10);
    if (d == 0) std::strcpy(b, "N"); else if (d == 90) std::strcpy(b, "E"); else if (d == 180) std::strcpy(b, "S"); else if (d == 270) std::strcpy(b, "W");
    const float sz = R > 120 ? R * 0.165f : std::fmin(R * 0.21f, 35.f), rl = R > 120 ? R * 0.823f : R - std::fmin(R * 0.12f, 21.f) - sz * 0.72f;
    g::save(); g::translate(std::cos(a) * rl, std::sin(a) * rl); g::rotate((float)rel);
    g::text(F, 0, -sz * 0.36f, b, sz, tick, g::CENTER, R > 120);
    g::restore();
  }
  g::restore();
}

bool nav_src_ils(const NavSrc &n) { return n.rx < 2 && (n.kind == NK_LOC || D.nav[n.rx & 1].ils); }
int nav_src_col(const NavSrc &n) { return n.rx >= 2 ? 3 : 1; }
Col nav_col(const NavSrc &n) { return n.rx >= 2 ? MAG : CYN; }
int nav_lbl_col(int, int s, const NavSrc &n) { return (n.rx & 1) != (s & 1) || (NS[0].rx == NS[1].rx && n.rx == NS[0].rx) ? 2 : 1; }
bool nav_no_data(const NavSrc &n) { return n.rx >= 2 ? !S.di.cdu_pwr[n.rx & 1] : !eqp(n.rx ? EQ_NAV2 : EQ_NAV1); }
static const char *src_name(const NavSrc &n, int s, int u, Col &c) {
  static char b[2][2][8];
  char *o = b[u & 1][s & 1];
  c = nav_lbl_col(u, s, n) == 2 ? YEL : WHT;
  if (n.rx >= 2) { std::snprintf(o, 8, "FMS%d", n.rx - 1); return o; }
  const bool ils = nav_src_ils(n);
  std::snprintf(o, 8, "%s%d", ils ? "ILS" : "VOR", n.rx + 1);
  return o;
}
const char *nav_src_name(int s, Col &c) { return src_name(NS[s & 1], s, 0, c); }
const char *nd_src_name(int s, Col &c) { return src_name(NDS[s & 1], s, 1, c); }

void navsrc_probe(int unit, int s, int src, double crs, double dev, bool cdi) {
  static int id[2][2][7]; static bool init = false;
  if (!init) {
    init = true; static const char *const SUF[7] = {"SRC", "SRC_COL", "SRC_KIND", "SRC_CRS", "SRC_DEV", "SRC_CDI", "SRC_LBL"};
    for (int u = 0; u < 2; u++) for (int k = 0; k < 2; k++) for (int j = 0; j < 7; j++) {
      char b[40]; std::snprintf(b, sizeof b, "DH8D_%s%d_%s", u ? "MFD" : "PFD", k + 1, SUF[j]); id[u][k][j] = lv(b); }
  }
  const int u = unit & 1, k = s & 1;
  const NavSrc &n = u ? NDS[k] : NS[k];
  Col c; const char *nm = u ? nd_src_name(k, c) : nav_src_name(k, c);
  lvs(id[u][k][0], src);
  lvs(id[u][k][1], src <= 0 ? 0 : nav_src_col(n));
  lvs(id[u][k][2], nm[0] == 'F' ? 2 : nm[0] == 'I' ? 1 : 0);
  lvs(id[u][k][3], wrap360(std::round(crs)));
  lvs(id[u][k][4], dev);
  lvs(id[u][k][5], cdi ? 1 : 0);
  lvs(id[u][k][6], src <= 0 ? 0 : nav_lbl_col(u, k, n));
}

BrgSrc brg_src(int s, int p) {
  BrgSrc o{};
  p &= 1;
  o.sel = cbp(s & 1 ? CB_EFCP2 : CB_EFCP1) ? S.di.brg[s & 1][p] : p == (s & 1) ? 2 : 1;   // control panel without power: ADF 1 + VOR 2 left, VOR 1 + ADF 2 right
  switch (o.sel) {
    case 1:   // VOR p + 1
      o.label = true;
      if (RX[p].valid && RX[p].kind == NK_VOR) { o.valid = true; o.rel = wrap180(D.nav[p].radial + 180 - D.hdg); }
      break;
    case 2:   // ADF p + 1 (supplied with the VHF NAV receiver p + 1, as nav.cpp)
      o.label = true; o.adf = true;
      if (!eqp(p ? EQ_NAV2 : EQ_NAV1)) break;
      o.valid = true;
      if (NAUX.adf_valid[p] && !NAUX.adf_test[p]) o.rel = wrap180(NAUX.adf_rel[p]);
      else { o.parked = true; o.rel = 90; }
      break;
    case 3: {   // FMS p + 1 (FMS 1 on L MAIN, FMS 2 on R MAIN: S.di.cdu_pwr), its own TO waypoint (bridge.cpp FMSMN)
      o.label = true;
      const FmsMap &M = FMSMN[p];
      if (!S.di.cdu_pwr[p] || !FMSVN[p].on || M.to_idx < 0 || M.to_idx >= M.n) break;
      const double k = 3.14159265358979 / 180, p1 = D.lat * k, p2 = M.pt[M.to_idx].lat * k, dl = (M.pt[M.to_idx].lon - D.lon) * k;
      const double brg_t = std::atan2(std::sin(dl) * std::cos(p2), std::cos(p1) * std::sin(p2) - std::sin(p1) * std::cos(p2) * std::cos(dl)) / k;
      o.valid = true; o.rel = wrap180(brg_t - D.magvar - D.hdg);   // true -> magnetic (MAGVAR east +), then relative
      break; }
    default: break;   // OFF, AUX
  }
  return o;
}

// pointer head, along +y from r0 inwards: #1 stem + hollow circle (r 11.5); #2 stem + open diamond (26 wide, 16.5 deep) + two legs
// from its side vertices towards the centre
static void brg_head(int p, float r0, float stem, Col c, float lw) {
  const float y1 = r0 - stem;
  g::line(0, r0, 0, y1, c, lw);
  if (!p) { g::circle(0, y1 - 11.5f, 11.5f, false, c, lw); return; }
  const float w = 13, h = 8.25f, leg = 22;
  float dm[8] = {0, y1, w, y1 - h, 0, y1 - 2 * h, -w, y1 - h}; g::polyline(dm, 4, c, lw, true);
  g::line(-w, y1 - h, -w, y1 - h - leg, c, lw); g::line(w, y1 - h, w, y1 - h - leg, c, lw);
}

// probes for the offline tests: L:DH8D_<PFD|MFD>n_BRGA1 / _BRGA2 = relative bearing drawn (0 .. 359.9, -1 = no pointer),
// _BRGL = designators shown (bit 0 #1, bit 1 #2); MFD _BRGH = pointer heads drawn inside the ARC (bit 0 / 1)
enum { BP_A1, BP_A2, BP_L, BP_H };
static void brg_probe(int unit, int s, int j, double v) {
  static int id[2][2][4];
  static bool init = false;
  if (!init) {
    static const char *SUF[4] = {"BRGA1", "BRGA2", "BRGL", "BRGH"};
    for (int u = 0; u < 2; u++) for (int k = 0; k < 2; k++) for (int i = 0; i < 4; i++) {
      char b[32]; std::snprintf(b, sizeof b, "DH8D_%s%d_%s", u ? "MFD" : "PFD", k + 1, SUF[i]); id[u][k][i] = lv(b); }
    init = true;
  }
  lvs(id[unit & 1][s & 1][j & 3], v);
}
static double brg_out(const BrgSrc &b) { return b.valid ? std::round(wrap360(b.rel) * 10) / 10 : -1; }

int pfd_ptr_bits[2];   // HSI pointers drawn (bit 0 #1, bit 1 #2), L:DH8D_PFDn_BRGV for tests (pfd())
int hsi_bearing_ptrs(int s, float cx, float cy, float R, bool hdg_ok) {
  int bits = 0;
  for (int p = 0; p < 2; p++) {
    BrgSrc b = brg_src(s, p);
    if (!hdg_ok && !b.adf) b.valid = false;
    brg_probe(0, s, p ? BP_A2 : BP_A1, brg_out(b));
    if (!b.valid) continue;
    bits |= 1 << p;
    const Col c = p ? GRN : WHT;
    const float lw = 2.6f;
    g::save(); g::translate(cx, cy); g::rotate((float)b.rel);
    brg_head(p, R * 0.91f, p ? R * 0.16f : R * 0.275f, c, lw);
    if (!p) g::line(0, -R * 0.60f, 0, -R * 0.97f, c, lw);
    else {
      const float w = R * 0.077f, y0 = -R * 0.60f, y1 = -R * 0.785f, ya = -R * 0.735f;
      float tl[10] = {-w, y0, -w, y1, 0, ya, w, y1, w, y0}; g::polyline(tl, 5, c, lw, false);
      g::line(0, ya, 0, -R * 0.89f, c, lw);
    }
    g::restore();
  }
  return bits;
}

// MFD ARC (heading up, half = half the arc in deg): only the heads, riding on the inside of the arc. Returns the pointers with a
// bearing (bit 0 #1, bit 1 #2, L:DH8D_MFDn_BRGV).
int nd_bearing_ptrs(int s, float cx, float cy, float R, float half, bool hdg_ok) {
  int bits = 0, heads = 0;
  for (int p = 0; p < 2; p++) {
    BrgSrc b = brg_src(s, p);
    if (!hdg_ok && !b.adf) b.valid = false;
    brg_probe(1, s, p ? BP_A2 : BP_A1, brg_out(b));
    if (!b.valid) continue;
    bits |= 1 << p;
    if (std::fabs(b.rel) > half - 1.5) continue;
    heads |= 1 << p;
    g::save(); g::translate(cx, cy); g::rotate((float)b.rel);
    brg_head(p, R - 2, p ? 26.f : 32.f, p ? GRN : WHT, 2.6f);
    g::restore();
  }
  brg_probe(1, s, BP_H, heads);
  return bits;
}

// designators (PFD under the HSI, MFD above the DME row): "o- VOR1" bottom left, "=<>- ADF2" bottom right (text right-aligned at
// xr), symbol in the pointer colour, both names white. Shown for VOR / ADF / FMS with or without a valid bearing; OFF and AUX (not
// installed) remove them. yc = vertical centre of the line.
void brg_legends(int unit, int s, float yc, float xl, float xr, float sz) {
  static const char *BS[4] = {"", "VOR", "ADF", "FMS"};
  int bits = 0;
  const float h = sz * 0.36f, lw = sz > 23.5f ? 2.5f : 2.4f, ty = yc - sz * 0.33f;
  for (int p = 0; p < 2; p++) {
    const BrgSrc b = brg_src(s, p);
    if (!b.label || b.sel < 1 || b.sel > 3) continue;
    bits |= 1 << p;
    char t[8]; std::snprintf(t, sizeof t, "%s%d", BS[b.sel], p + 1);
    if (!p) {
      g::circle(xl + h, yc, h, false, WHT, lw); g::line(xl + 2 * h, yc, xl + 4 * h, yc, WHT, lw);
      T(xl + 4.9f * h, ty, t, sz, WHT);
    } else {
      const float x = xr - tw(t, sz) - 5.2f * h;   // legs x .. x + 1.8h, diamond x + 0.8h .. x + 2.8h, stem to x + 4.3h
      g::line(x, yc + h, x + 1.8f * h, yc + h, GRN, lw); g::line(x, yc - h, x + 1.8f * h, yc - h, GRN, lw);
      float dm[8] = {x + 1.8f * h, yc + h, x + 2.8f * h, yc, x + 1.8f * h, yc - h, x + 0.8f * h, yc}; g::polyline(dm, 4, GRN, lw, true);
      g::line(x + 2.8f * h, yc, x + 4.3f * h, yc, GRN, lw);
      T(xr, ty, t, sz, WHT, g::RIGHT);
    }
  }
  brg_probe(unit, s, BP_L, bits);
}

// ---- atlas placement ------------------------------------------------------------------------------------------------
struct Box { float x, y, w, h; };
static const Box B_PFD1 = {1536, 1536, 760, 960}, B_MFD1 = {2304, 1536, 760, 960}, B_ED = {3072, 1536, 760, 960},
                 B_MFD2 = {1536, 560, 760, 960}, B_PFD2 = {2304, 560, 760, 960}, B_ESID = {3072, 1024, 480, 480},
                 B_ARC1 = {0, 1100, 720, 460}, B_ARC2 = {736, 1100, 720, 460}, B_CLK1 = {3072, 60, 480, 316},
                 B_CLK2 = {3584, 60, 480, 316}, B_SCOM = {3072, 560, 400, 130};

// the five large displays: brightness from the knob; on battery power only one fan cools them, slowly, and they run at reduced
// brightness (amount = estimate), never below the lowest knob step. Test output L:DH8D_DU_DIM: factor now in percent
// Light sensors on their front faces take the brightness back in a dark flight deck, on top of the knob: full from a low sun on, 80 % at night,
// 90 % at night under the dome or storm lights (amounts = estimate). Test output L:DH8D_DU_AMB in percent
static double g_low = 1, g_amb = 1;
static float du_b(double knob) { const double v = du_dim(knob); return (float)std::fmin(v, std::fmax(0.12, v * g_low * (std::round(g_amb * 100) / 100))); }
static float brt(int s) { return du_b(S.di.efis_brt[s]); }
static float brt_mfd(int s) { return du_b(S.di.mfd_brt[s]); }   // its own knob
static float isi_b() { return (float)std::pow(L.isi_brt / 10, 1.6); }   // standby instrument: + and - keys
static void du_low() {
  const Elec &e = S.el; const bool more = e.dc_gen_on[0] || e.dc_gen_on[1] || e.dc_ext || e.apu_gen_on || e.tru_on[0] || e.tru_on[1];   // more than the batteries
  const double to = more && (e.v_l_main > 18 || e.v_r_main > 18) ? 1 : 0.8, d = dt() * 0.2;
  g_low += clamp(to - g_low, -d, d); static int l = -1; if (l < 0) l = lv("DH8D_DU_DIM"); lvs(l, std::round(g_low * 100));
  static int la = -2, ld = -1, ls = -1, seq = -1; if (la == -2) { la = lv("DH8D_DU_AMB"); ld = lv("DH8D_DOME_LT"); ls = lv("DH8D_STORM_LT"); }
  const double x = clamp((sun_sin() + 0.1) / 0.2, 0, 1), day = x * x * (3 - 2 * x), a = 0.8 + 0.2 * std::fmax(day, 0.5 * std::fmax(lvg(ld), lvg(ls)));
  if (seq != state_load_seq()) { seq = state_load_seq(); g_amb = a; } else g_amb += clamp(a - g_amb, -0.05 * dt(), 0.05 * dt());
  lvs(la, std::round(g_amb * 100));
}

template <class Fn> static void in_box(const Box &b, Unit u, float bright, Fn fn) {
  g::save(); g::translate(b.x, b.y); g::clip(0, 0, b.w, b.h);
  g::rect(0, 0, b.w, b.h, BLK);
  const LogUnit lg(u);
  const int ph = boot_phase(u);
  if (ph == 1) draw_selftest(u, b.w, b.h);
  else if (ph == 2) { g::rect(0, 0, b.w, b.h, BG); fn(); }
  if (ph == 2 && bright < 0.99f) g::rect(0, 0, b.w, b.h, g::rgba(0, 0, 0, 1 - bright));
  g::unclip(); g::restore();
}

// ---- 6 x 8 in display units: 4:3 active area between black side masks -----------------
static const float DU_UX = 1.0f;   // horizontal page unit -> box px about the box centre (1 = glass-fraction layouts)
static const float DU_ACT_PFD1 = 0.930f, DU_ACT_MFD1 = 0.930f, DU_ACT_ED = 0.930f, DU_ACT_MFD2 = 0.930f, DU_ACT_PFD2 = 0.930f;
template <class Fn> static void in_du(const Box &b, Unit u, float act, float bright, Fn fn) {
  const float aw = b.w * act, ax = (b.w - aw) * 0.5f;
  const LogUnit lg(u);
  g::save(); g::translate(b.x, b.y); g::clip(0, 0, b.w, b.h);
  g::rect(0, 0, b.w, b.h, BLK);
  const int ph = boot_phase(u);
  g::save(); g::clip(ax, 0, aw, b.h);
  if (ph == 1) { g::save(); g::translate(ax, 0); draw_selftest(u, aw, b.h); g::restore(); }
  else if (ph == 2) {
    g::rect(ax, 0, aw, b.h, BG);
    g::save(); g::translate(b.w * 0.5f, 0); g::scale(DU_UX, 1); g::translate(-b.w * 0.5f, 0); fn(); g::restore();
  }
  if (ph == 2 && bright < 0.99f) { g::clip(ax, 0, aw, b.h); g::rect(ax, 0, aw, b.h, g::rgba(0, 0, 0, 1 - bright)); }
  g::restore();
  // side masks last: a page that resets the clip cannot draw into them
  g::clip(0, 0, b.w, b.h);
  g::rect(0, 0, ax, b.h, BLK); g::rect(ax + aw, 0, b.w - ax - aw, b.h, BLK);
  g::unclip(); g::restore();
}

// what each MFD shows: 0 PFD, 1 NAV, 2 ENG, 3 SYS
static bool ed_rev = false;
static int mfd_format(int s) {
  // a dark PFD: the crew selects PFD on the MFD selector. The engine display comes up on MFD 1 by itself (ed_reversion)
  if (!s && ed_rev) return 2;
  return (int)clamp(S.di.mfd_fmt[s], 0, 3);
}
int mfd_shown(int s) { return mfd_format(s & 1); }
// engine display off or failed for more than 1 s, MFD 1 selector at NAV or SYS, airspeed of ADC 1 above 50 kt or invalid: the engine
// page comes up on MFD 1 and stays there, also with the engine display back, until the MFD 1 selector is moved. L:DH8D_ED_REV
int pfd_msg_bits(int s);
static void ed_reversion() {
  static double off_t = 0; static int sel0 = -1, lv_r = -1, lv_f = -1;
  if (lv_r < 0) { lv_r = lv("DH8D_ED_REV"); lv_f = lv("DH8D_FAIL_IAS_FAIL_1"); }
  const int sel = S.di.mfd_fmt[0];
  if (sel != sel0) { ed_rev = false; sel0 = sel; }
  off_t = U[U_ED].pwr || !U[U_MFD1].pwr ? 0 : off_t + dt();
  if (off_t > 1 && (sel == 1 || sel == 3) && (SX.adc_ias[0] > 50 || lvg(lv_f) > 0.5 || cb_off(CB_ADC1))) ed_rev = true;
  if (!U[U_MFD1].pwr) ed_rev = false;
  lvs(lv_r, ed_rev ? 1 : 0);
}
double nd_shown_at[2] = {-9, -9};
static void draw_mfd_unit(int s) {
  const int fmt = mfd_format(s);
  { static int last[2] = {-1, -1}; if (fmt == 1 && last[s & 1] >= 0 && last[s & 1] != 1) nd_shown_at[s & 1] = scr::now(); last[s & 1] = fmt; }
  if (fmt == 0) { pfd(s); return; }
  if (fmt == 2) { ed(true); return; }
  mfd(s);
}

static void init() {
  F = g::font("fonts/DH8DEFIS.ttf", g::ASSETS);
  lv_brk_p = lv("DH8D_BRAKE_PRESS"); lv_brk_t = lv("DH8D_BRAKE_TEMP");
  bind_icp();
}

// The PFDs move with the attitude: every frame. A switch, key or knob moved lately = the others follow every frame too, for half a
// second.
enum { C_MFD1 = 0, C_MFD2, C_ED, C_ESID, C_ARC1, C_ARC2, C_CLK1, C_CLK2, C_SCOM, C_READ, C_BRK, C_PFD1, C_PFD2 };
template <class Fn> static void slow(int id, Unit u, float bright, double period, Fn fn) {
  const int ph = u < U_COUNT ? boot_phase(u) : 2;
  const uint64_t key = (uint64_t)ph | (uint64_t)(u < U_COUNT && U[u].pwr) << 2 | (uint64_t)(clamp(bright, 0, 1) * 1000) << 8;
  g::cached(id, ph == 1 ? 0 : ph == 0 ? 0.5 : g::cache_touched(0.5) ? 0 : period, key, fn);
}
static void draw() {
  snapshot();
  const Disp &d = S.di;
  // PFD: knob OFF blanks it; MFD position shows the same-side MFD format
  for (int s = 0; s < 2; s++) {
    const Unit u = s ? U_PFD2 : U_PFD1;
    if (d.pfd_fmt[s] == 0 || !U[u].pwr) { g::cached(C_PFD1 + s, 0.5, 1, [&] { const Box &b = s ? B_PFD2 : B_PFD1; g::rect(b.x, b.y, b.w, b.h, BLK); }); continue; }
    const bool av = mfd_format(s) == 0 && U[s ? U_MFD2 : U_MFD1].pwr;
    { static int l_av[2] = {-1, -1}; if (l_av[s] < 0) l_av[s] = lv(s ? "DH8D_PFD2_AVAIL" : "DH8D_PFD1_AVAIL"); lvs(l_av[s], av ? 1 : 0); }
    g::cached(C_PFD1 + s, 0, 0, [&] { in_du(s ? B_PFD2 : B_PFD1, u, s ? DU_ACT_PFD2 : DU_ACT_PFD1, brt(s), [&] {
      if (av) T(380, 462, "AVAIL", 32, WHT, g::CENTER); else if (d.pfd_fmt[s] == 2) mfd(s); else pfd(s); }); });
  }
  for (int s = 0; s < 2; s++) { const Unit u = s ? U_MFD2 : U_MFD1; const int f = mfd_format(s);
    slow(C_MFD1 + s, u, brt_mfd(s), f == 0 ? 0 : f == 1 ? 0.045 : 0.09, [&] { in_du(s ? B_MFD2 : B_MFD1, u, s ? DU_ACT_MFD2 : DU_ACT_MFD1, brt_mfd(s), [&] { draw_mfd_unit(s); }); }); }
  slow(C_ED, U_ED, du_b(ctl(ED_BRT)), 0.09, [] { in_du(B_ED, U_ED, DU_ACT_ED, du_b(ctl(ED_BRT)), [] {
    const bool on_mfd = (mfd_format(0) == 2 && U[U_MFD1].pwr) || (mfd_format(1) == 2 && U[U_MFD2].pwr);
    static int l_av = -1; if (l_av < 0) l_av = lv("DH8D_ED_AVAIL"); lvs(l_av, on_mfd && S.di.ed_sys <= 0);
    if (S.di.ed_sys > 0) ed_sys_page(S.di.ed_sys - 1); else if (on_mfd) { g::rect(0, 0, 760, 960, BG); T(380, 462, "AVAIL", 32, WHT, g::CENTER); } else ed(false); }); });
  slow(C_ESID, U_ESID, isi_b(), 0.045, [] { in_box(B_ESID, U_ESID, isi_b(), [] { esid(); }); });
  slow(C_ARC1, U_ARCDU1, arcdu_brt(0), 0.25, [] { in_box(B_ARC1, U_ARCDU1, arcdu_brt(0), [] { arcdu(0); }); });
  slow(C_ARC2, U_ARCDU2, arcdu_brt(1), 0.25, [] { in_box(B_ARC2, U_ARCDU2, arcdu_brt(1), [] { arcdu(1); }); });
  slow(C_CLK1, U_CLK1, 1, 0.2, [] { in_box(B_CLK1, U_CLK1, 1, [] { clock(0); }); });
  slow(C_CLK2, U_CLK2, 1, 0.2, [] { in_box(B_CLK2, U_CLK2, 1, [] { clock(1); }); });
  slow(C_SCOM, U_COUNT, 1, 0.2, [] {
  if (RV.scom_mode > 0 && (S.el.v_stby > 18 || S.el.dc_any())) { g::save(); g::translate(B_SCOM.x, B_SCOM.y); g::clip(0, 0, B_SCOM.w, B_SCOM.h); scom_disp(); g::unclip(); g::restore(); }
  else g::rect(B_SCOM.x, B_SCOM.y, B_SCOM.w, B_SCOM.h, BLK); });
  slow(C_READ, U_COUNT, 1, 0.045, [] { readouts(); });
  slow(C_BRK, U_COUNT, 1, 0.09, [] { brake_gauge(); });
}

// ---- display logic (runs with the systems, after the CWP) ----------------------------------------------------------
// ---- digital clocks: own time = time of the simulator + what the crew has set. Setting one field never carries into the next one
static long days_of(int y, int m, int d) {   // days since 1970-01-01
  y -= m <= 2; const int era = y / 400, yoe = y - era * 400, doy = (153 * (m + (m > 2 ? -3 : 9)) + 2) / 5 + d - 1;
  return era * 146097L + yoe * 365 + yoe / 4 - yoe / 100 + doy - 719468;
}
static ClkTime civil(double sec) {
  const long dn = (long)std::floor(sec / 86400), z = dn + 719468, era = z / 146097, doe = z - era * 146097, yoe = (doe - doe / 1460 + doe / 36524 - doe / 146096) / 365;
  const long doy = doe - (365 * yoe + yoe / 4 - yoe / 100), mp = (5 * doy + 2) / 153; const int t = (int)(sec - dn * 86400.0);
  ClkTime c; c.d = (int)(doy - (153 * mp + 2) / 5 + 1); c.mo = (int)(mp < 10 ? mp + 3 : mp - 9); c.y = (int)(yoe + era * 400 + (c.mo <= 2));
  c.h = t / 3600 % 24; c.mi = t / 60 % 60; c.s = t % 60; return c;
}
static double secs(const ClkTime &c) { return days_of(c.y, c.mo, c.d) * 86400.0 + c.h * 3600 + c.mi * 60 + c.s; }
static double sim_utc() { return days_of(D.zyear > 1970 ? D.zyear : 2000, D.zmon > 0 ? D.zmon : 1, D.zday > 0 ? D.zday : 1) * 86400.0 + std::floor(D.zulu_s); }
ClkTime clk_time(int s, bool lt) { return civil(lt ? 86400.0 + std::fmod(std::floor(D.local_s) + L.clk_loff[s], 86400.0) : sim_utc() + L.clk_off[s]); }
static void clk_step(int s, int d) {
  const int f = L.clk_set[s]; const bool lt = f >= CLK_LMIN;
  ClkTime c = clk_time(s, lt); const double was = secs(c);
  auto turn = [&](int &v, int lo, int n) { v = lo + (v - lo + d + n) % n; };
  if (f == CLK_MIN || f == CLK_LMIN) turn(c.mi, 0, 60);
  else if (f == CLK_HOUR || f == CLK_LHOUR) turn(c.h, 0, 24);
  else if (f == CLK_YEAR) turn(c.y, 2000, 100);
  else if (f == CLK_MONTH) turn(c.mo, 1, 12);
  const int dim = (int)(days_of(c.mo == 12 ? c.y + 1 : c.y, c.mo == 12 ? 1 : c.mo + 1, 1) - days_of(c.y, c.mo, 1));
  if (f == CLK_DAY) turn(c.d, 1, dim); else if (c.d > dim) c.d = dim;
  (lt ? L.clk_loff : L.clk_off)[s] += secs(c) - was;
}

// time from the satellite receivers of the FMS: one of the two has power, is warm and has found its satellites (40 s, estimate; at once in a loaded state)
static double gps_on = -1e9, gps_load = -1e9, isi_load = -1e9, isi_on = -1; static int gps_seq = -1, isi_seq = -1;   // -1e9 = no power / no load
static bool gps_time() {
  static int lf = -2; double &on_t = gps_on, &load_t = gps_load; int &seq = gps_seq; if (lf == -2) lf = lv("DH8D_FAIL_CLK_GPS");
  const double t = now(); const bool p = (cbp(CB_FMS1) && !cold_dark(CU_FMS1)) || (cbp(CB_FMS2) && !cold_dark(CU_FMS2));
  if (seq != state_load_seq() || t < load_t) { seq = state_load_seq(); load_t = t; }
  if (!p) on_t = -1e9; else if (on_t < -1e8 || on_t > t) on_t = t;
  if (p && t - load_t < 5) on_t = t - 60;
  return p && t - on_t > 40 && lvg(lf) < 0.5;
}

static void logic_init() { bind_icp(); }
static void logic_update() {
  const double t = now();
  for (int u = 0; u < U_COUNT; u++) {
    bool p = unit_power(u);
    if (u == U_PFD1 || u == U_PFD2) p = p && S.di.pfd_fmt[u == U_PFD2] > 0;
    if (p && !U[u].pwr) U[u].on_t = t;
    U[u].pwr = p;
  }
  icp_update();
  ed_reversion();
  // standby instrument: 90 s of alignment after power-up, none after a loaded state; setting knob 740 .. 1100 hPa, STD sets 1013 hPa,
  // + and - keys: brightness (L:DH8D_ISIS_BRT 1 .. 10). L:DH8D_ISIS_BARO_UP / _DN: the setting for hardware panels, 1 hPa each
  { static int l_al = -1; int &seq = isi_seq; double &load_t = isi_load, &on0 = isi_on; if (l_al < 0) l_al = lv("DH8D_ISI_ALIGN");
    if (seq != state_load_seq() || t < load_t) { seq = state_load_seq(); load_t = t; }
    if (U[U_ESID].on_t != on0) { on0 = U[U_ESID].on_t; L.isi_end = on0 + 90; }
    if (t - load_t < 5) L.isi_end = 0;
    lvs(l_al, U[U_ESID].pwr && t < L.isi_end ? 1 : 0); }
  if (U[U_ESID].pwr) {
    if (edge(ISIS_STD)) { L.esid_std = true; L.esid_baro = 1013.25; }
    static const int hw[2] = {lv("DH8D_ISIS_BARO_UP"), lv("DH8D_ISIS_BARO_DN")}; static bool was[2] = {false, false};
    double d = enc_fast(ISIS_BARO, 2, 5);
    for (int i = 0; i < 2; i++) { const bool h = lvg(hw[i]) > 0.5; if (h && !was[i]) d += i ? -1 : 1; was[i] = h; }
    if (d != 0) { L.esid_std = false; L.esid_baro = clamp(std::round(L.esid_baro) + d, 740, 1100); }
    static const int lb = lv("DH8D_ISIS_BRT");
    if (edge(ISIS_BRT_UP)) L.isi_brt = std::fmin(10, L.isi_brt + 1);
    if (edge(ISIS_BRT_DN)) L.isi_brt = std::fmax(1, L.isi_brt - 1);
    lvs(lb, L.isi_brt);
  }
  // clocks: all five buttons work. ET the same, held 1.5 s = RST at any time; SEL shows it; MODE: upper row INT (UTC) - LT - DT (date);
  // small button brightness in three steps. MODE held for more than 2 s: setting of the mode shown. Every short MODE press then takes the next
  // field (INT minutes, hours, year, month, day, LT minutes, hours, end), ET + 1, SEL - 1; held again: end. A clock without power keeps its time.
  // GPS stands in place of INT while the satellite time is received: date and time come from there. MODE held in GPS = own time (INT) and its setting,
  // held in DT = back to GPS. No satellite time 90 s after power-up: the minutes flash and can be set at once
  const bool gt = gps_time();
  for (int s = 0; s < 2; s++) {
    if (!U[s ? U_CLK2 : U_CLK1].pwr) { L.et_t0[s] = -1; L.et_acc[s] = 0; L.et_press[s] = -1; L.chr_state[s] = 0; L.clk_set[s] = L.clk_mode[s] = L.clk_row[s] = 0; L.clk_mt[s] = -1; L.clk_gps[s] = L.clk_int[s] = L.clk_seen[s] = false; L.clk_up[s] = t; continue; }
    const Ctl et = s ? CLOCK2_ET : CLOCK1_ET, md = s ? CLOCK2_MODE : CLOCK1_MODE;
    if (edge(md)) L.clk_mt[s] = t;
    if (L.clk_mt[s] >= 0) {
      const bool held = t - L.clk_mt[s] > 2; int &f = L.clk_set[s];
      if (held || ctl(md) < 0.5) {
        if (held && !f && gt && L.clk_mode[s] == 2) L.clk_int[s] = false, L.clk_mode[s] = 0;
        else if (held) { f = f ? CLK_RUN : L.clk_mode[s] == 1 ? CLK_LMIN : L.clk_mode[s] == 2 ? CLK_YEAR : CLK_MIN; if (gt && f == CLK_MIN) L.clk_int[s] = true; }
        else if (f) f = f + 1 == CLK_END ? CLK_RUN : f + 1;
        else L.clk_mode[s] = (L.clk_mode[s] + 1) % 3;
        if (f) L.clk_mode[s] = f >= CLK_LMIN ? 1 : f >= CLK_YEAR ? 2 : 0;
        L.clk_mt[s] = -1;
      }
    }
    L.clk_gps[s] = gt && !L.clk_int[s];
    if (L.clk_gps[s]) { L.clk_seen[s] = true; L.clk_off[s] = 0; if (L.clk_set[s] && L.clk_set[s] < CLK_LMIN) L.clk_set[s] = CLK_RUN; }
    else if (!L.clk_seen[s] && !L.clk_int[s] && L.clk_up[s] >= 0 && t - L.clk_up[s] > 90) { L.clk_seen[s] = true; if (!L.clk_set[s] && !L.clk_mode[s]) L.clk_set[s] = CLK_MIN; }
    if (L.clk_set[s]) {
      const bool up = edge(et), dn = edge(s ? CLOCK2_SEL : CLOCK1_SEL);
      if (up != dn) clk_step(s, up ? 1 : -1);
    } else if (edge(et)) {
      if (L.et_t0[s] < 0 && L.et_acc[s] > 0) { if (L.clk_row[s] == 1) L.et_acc[s] = 0; }
      else if (L.et_t0[s] < 0) L.et_t0[s] = t; else { L.et_acc[s] += t - L.et_t0[s]; L.et_t0[s] = -1; }
      L.et_press[s] = t; L.clk_row[s] = 1;
    }
    if (ctl(et) < 0.5) L.et_press[s] = -1;
    if (L.et_press[s] >= 0 && t - L.et_press[s] > 1.5) { L.et_t0[s] = -1; L.et_acc[s] = 0; L.et_press[s] = -1; }
    if (!L.clk_set[s] && edge(s ? CLOCK2_SEL : CLOCK1_SEL)) L.clk_row[s] = 1;
    if (edge(s ? CLOCK2_DIM : CLOCK1_DIM)) L.clk_dim[s] = (L.clk_dim[s] + 1) % 3;
    if (edge(s ? CLOCK2_CHR : CLOCK1_CHR)) {
      L.clk_row[s] = 0;
      if (L.chr_state[s] == 0) { L.chr_state[s] = 1; L.chr_t0[s] = t; }
      else if (L.chr_state[s] == 1) { L.chr_state[s] = 2; L.chr_hold[s] = t - L.chr_t0[s]; }
      else L.chr_state[s] = 0;
    }
  }
  {   // clock state for the tests / hardware panels: L:DH8D_CLKn_ROW (0 CHR, 1 ET), _MODE (0 INT, 1 LT, 2 DT), _LT (local time), _DIM (step), _ET / _CHR (seconds)
    static int id[2][6] = {{-2}};
    if (id[0][0] == -2) for (int s = 0; s < 2; s++) { static const char *K[6] = {"ROW", "LT", "DIM", "ET", "CHR", "MODE"};
      for (int k = 0; k < 6; k++) { char b[24]; std::snprintf(b, sizeof b, "DH8D_CLK%d_%s", s + 1, K[k]); id[s][k] = lv(b); } }
    for (int s = 0; s < 2; s++) {
      lvs(id[s][0], L.clk_row[s]); lvs(id[s][1], L.clk_mode[s] == 1 ? 1 : 0); lvs(id[s][2], L.clk_dim[s]); lvs(id[s][5], L.clk_mode[s]);
      lvs(id[s][3], std::floor(L.et_acc[s] + (L.et_t0[s] >= 0 ? t - L.et_t0[s] : 0)));
      lvs(id[s][4], std::floor(L.chr_state[s] == 1 ? t - L.chr_t0[s] : L.chr_state[s] == 2 ? L.chr_hold[s] : 0));
    }
    // L:DH8D_CLKn_SET (field being set), _HHMM / _DATE (its UTC, yymmdd), _LHHMM (its local time), _GPS (satellite time shown)
    static int is[2][5] = {{-2}};
    if (is[0][0] == -2) for (int s = 0; s < 2; s++) { static const char *K[5] = {"SET", "HHMM", "DATE", "LHHMM", "GPS"};
      for (int k = 0; k < 5; k++) { char b[24]; std::snprintf(b, sizeof b, "DH8D_CLK%d_%s", s + 1, K[k]); is[s][k] = lv(b); } }
    for (int s = 0; s < 2; s++) { const ClkTime a = clk_time(s, false), l = clk_time(s, true);
      lvs(is[s][4], L.clk_gps[s] ? 1 : 0); lvs(is[s][0], L.clk_set[s]); lvs(is[s][1], a.h * 100 + a.mi); lvs(is[s][2], a.y % 100 * 10000 + a.mo * 100 + a.d); lvs(is[s][3], l.h * 100 + l.mi); }
  }
  // SYS page of each MFD: afcs.cpp escp_sys
  for (int s = 0; s < 2; s++) L.sys_page[s] = (int)clamp(S.di.mfd_sys[s], 0, 3);
  // fuel temperature fallback: tanks follow the wing skin (SAT + ram rise) slowly
  static bool ft_init = false;
  if (!ft_init && t > 2) { ft_init = true; L.fuel_temp[0] = L.fuel_temp[1] = S.tat; }
  for (int i = 0; i < 2; i++) L.fuel_temp[i] = lag(L.fuel_temp[i], S.tat, 900, dt());
  du_low();
}

// ---- state slots (keep.h)
DH8D_KEEP(screens) {
  static const char *const B1[5] = {"v1", "vr", "v2", "ref1", "ref2"}, *const B2[5] = {"v1_fo", "vr_fo", "v2_fo", "ref1_fo", "ref2_fo"};
  for (int i = 0; i < 5; i++) { k.lvar(B1[i], lv_vb[i]); k.lvar(B2[i], lv_vb2[i]); if (!k.save) vb_seen[i] = lvg(lv_vb[i]); }
  k.lvar("dh1", lv_dh[0]); k.lvar("dh2", lv_dh[1]); k.lvar("mda1", lv_mda[0]); k.lvar("mda2", lv_mda[1]);
  k.lvar("bugsel1", lv_bugsel[0]); k.lvar("bugsel2", lv_bugsel[1]);
  KEEP(vb_passed, vb_v1r_off, vb_flown);
  KEEP_T(gps_on);
  for (int i = 0; i < U_COUNT; i++) { char n[12]; std::snprintf(n, sizeof n, "unit%d", i); double v[2] = {U[i].pwr ? 1.0 : 0.0, U[i].on_t < 0 ? 0 : now() - U[i].on_t}; if (k.num(n, v, 2) && !k.save) { U[i].pwr = v[0] > 0.5; U[i].on_t = now() - v[1]; } }
  double al = std::fmax(0, L.isi_end - now()), cr[2], et[2], er[2];
  for (int s = 0; s < 2; s++) {                             // the clocks go on counting from where they stood
    cr[s] = L.chr_state[s] == 1 ? now() - L.chr_t0[s] : 0; er[s] = L.et_t0[s] >= 0; et[s] = L.et_acc[s] + (er[s] > 0.5 ? now() - L.et_t0[s] : 0);
  }
  KEEP(L.esid_baro, L.esid_std, al, L.isi_brt, L.chr_state, cr, L.chr_hold, et, er, L.clk_row, L.clk_dim, L.clk_mode, L.clk_off, L.clk_loff, L.clk_gps, L.clk_int, L.clk_seen, L.all_page, L.sys_page, L.fuel_temp);
  if (k.save) return;
  L.isi_end = now() + al; isi_seq = gps_seq = state_load_seq(); isi_load = gps_load = -1e9; isi_on = U[U_ESID].on_t;
  for (int s = 0; s < 2; s++) { L.chr_t0[s] = now() - cr[s]; L.et_acc[s] = et[s]; L.et_t0[s] = er[s] > 0.5 ? now() : -1; L.clk_set[s] = 0; L.clk_mt[s] = L.et_press[s] = -1; }
}
// ---- end of state slots

}  // namespace gfx
}  // namespace dh8d

DH8_SCREEN(dh8d_displays, ::dh8::scr::PANEL, 200, ::dh8d::gfx::init, ::dh8d::gfx::draw)
DH8_SYSTEM(dh8d_disp_logic, 700, ::dh8d::gfx::logic_init, ::dh8d::gfx::logic_update)
