#include "dh8d.h"
#include "keep.h"
#include "dh8d_radio.h"
#include "sys.h"
#include "rec.h"
#include <cmath>
#include <cstdio>
#include <cstring>

namespace dh8d {

enum Pg : signed char { P_MAIN, P_AVX, P_OTHER, P_DATA, P_PWR,                       // menus + data
                        P_RADIO, P_DISP, P_IFC, P_AIRDATA, P_AFCS, P_SURV,           // avionics
                        P_FADEC, P_EXC, P_ELEC, P_HYD, P_FCTL, P_ICE, P_GEAR, P_FUEL, P_AIRC, P_N };
static const char *const TITLE[P_N] = {"CDS MAIN MENU", "AVIONICS", "OTHER SYSTEMS", "AVIONIC DATA", "POWERPLANT", "RADIOS", "DISPLAYS",
  "INTEGRATED FLT CABINETS", "AIR DATA / ATT / HDG", "AFCS", "SURVEILLANCE", "FADEC / PEC", "EXCEEDANCES", "ELECTRICAL", "HYDRAULICS", "FLIGHT CONTROLS",
  "ICE PROTECTION", "LANDING GEAR", "FUEL", "AIR COND / PRESS"};
struct Mi { signed char pg, key, to; const char *t; };   // menu item: page, line key 0..7, target
static const Mi MENU[] = {
  {P_MAIN, 0, P_AVX, "AVIONICS"}, {P_MAIN, 1, P_OTHER, "OTHER SYSTEMS"}, {P_MAIN, 2, P_DATA, "AVIONIC DATA"},
  {P_AVX, 0, P_RADIO, "RADIOS"}, {P_AVX, 1, P_DISP, "DISPLAYS"}, {P_AVX, 2, P_IFC, "IFC"},
  {P_AVX, 4, P_AIRDATA, "AIR DATA"}, {P_AVX, 5, P_AFCS, "AFCS"}, {P_AVX, 6, P_SURV, "SURVEIL"},
  {P_OTHER, 0, P_PWR, "POWERPLANT"}, {P_OTHER, 1, P_ELEC, "ELECTRICAL"}, {P_OTHER, 2, P_HYD, "HYDRAULICS"}, {P_OTHER, 3, P_FCTL, "FLT CTRL"},
  {P_OTHER, 4, P_ICE, "ICE PROT"}, {P_OTHER, 5, P_GEAR, "LDG GEAR"}, {P_OTHER, 6, P_FUEL, "FUEL"}, {P_OTHER, 7, P_AIRC, "AIR COND"},
  {P_PWR, 0, P_FADEC, "FADEC / PEC"}, {P_PWR, 1, P_EXC, "EXCEEDANCES"}};
struct Un { signed char pg; const char *t, *hook; int sec; };   // unit of a system page: failure hook, or a radio section
static const Un UNITS[] = {
  {P_RADIO, "VHF COMM 1", nullptr, RS_VHF1}, {P_RADIO, "VHF COMM 2", nullptr, RS_VHF2}, {P_RADIO, "VHF COMM 3", nullptr, RS_VHF3},
  {P_RADIO, "VOR/ILS 1", nullptr, RS_VOR1}, {P_RADIO, "VOR/ILS 2", nullptr, RS_VOR2}, {P_RADIO, "ADF 1", nullptr, RS_ADF1}, {P_RADIO, "ADF 2", nullptr, RS_ADF2},
  {P_RADIO, "ATC 1", "DH8D_FAIL_XPDR1", -1}, {P_RADIO, "ATC 2", "DH8D_FAIL_XPDR2", -1},
  {P_DISP, "PFD 1", "DH8D_FAIL_PFD1", -1}, {P_DISP, "MFD 1", "DH8D_FAIL_MFD1", -1}, {P_DISP, "ED", "DH8D_FAIL_ED", -1}, {P_DISP, "MFD 2", "DH8D_FAIL_MFD2", -1},
  {P_DISP, "PFD 2", "DH8D_FAIL_PFD2", -1}, {P_DISP, "ARCDU 1", "DH8D_FAIL_ARCDU1", -1}, {P_DISP, "ARCDU 2", "DH8D_FAIL_ARCDU2", -1}, {P_DISP, "STBY INSTRUMENT", "DH8D_FAIL_ESID", -1},
  {P_IFC, "IOP 1", "DH8D_FAIL_IOP1", -1}, {P_IFC, "IOP 2", "DH8D_FAIL_IOP2", -1}, {P_IFC, "IOM 1", "DH8D_FAIL_IOM1", -1}, {P_IFC, "IOM 2", "DH8D_FAIL_IOM2", -1},
  {P_IFC, "WTG 1", "DH8D_FAIL_WTG1", -1}, {P_IFC, "WTG 2", "DH8D_FAIL_WTG2", -1}, {P_IFC, "COOLING FANS", "DH8D_FAIL_AVIONICS_FANS", -1},
  {P_IFC, "COOLING FAN 1", "DH8D_FAIL_AVX_FAN1", -1}, {P_IFC, "COOLING FAN 2", "DH8D_FAIL_AVX_FAN2", -1}, {P_IFC, "COOLING FAN 3", "DH8D_FAIL_AVX_FAN3", -1},
  {P_AIRDATA, "ADC 1 AIRSPEED", "DH8D_FAIL_IAS_FAIL_1", -1}, {P_AIRDATA, "ADC 1 ALTITUDE", "DH8D_FAIL_ALT_FAIL_1", -1},
  {P_AIRDATA, "ADC 2 AIRSPEED", "DH8D_FAIL_IAS_FAIL_2", -1}, {P_AIRDATA, "ADC 2 ALTITUDE", "DH8D_FAIL_ALT_FAIL_2", -1},
  {P_AIRDATA, "AHRS 1 ATTITUDE", "DH8D_FAIL_ATT_FAIL_1", -1}, {P_AIRDATA, "AHRS 1 HEADING", "DH8D_FAIL_HDG_FAIL_1", -1},
  {P_AIRDATA, "AHRS 2 ATTITUDE", "DH8D_FAIL_ATT_FAIL_2", -1}, {P_AIRDATA, "AHRS 2 HEADING", "DH8D_FAIL_HDG_FAIL_2", -1},
  {P_AIRDATA, "FLUX VALVE 1", "DH8D_FAIL_FLUX_1", -1}, {P_AIRDATA, "FLUX VALVE 2", "DH8D_FAIL_FLUX_2", -1},
  {P_AFCS, "AFCS COMPUTER", "DH8D_FAIL_AFCS_FAIL", -1}, {P_AFCS, "AFCS CONTROLLER", "DH8D_FAIL_AFCS_CTRL_INOP", -1}, {P_AFCS, "FLT DIRECTOR L", "DH8D_FAIL_L_FD_FAIL", -1},
  {P_AFCS, "FLT DIRECTOR R", "DH8D_FAIL_R_FD_FAIL", -1}, {P_AFCS, "AP PITCH TRIM", "DH8D_FAIL_AP_PITCH_TRIM_FAIL", -1}, {P_AFCS, "AUTO TRIM", "DH8D_FAIL_AUTO_TRIM_FAIL", -1},
  {P_SURV, "TCAS", "DH8D_FAIL_TCAS_FAIL", -1}, {P_SURV, "GPWS", "DH8D_FAIL_GPWS", -1}, {P_SURV, "RADIO ALTIMETER", "DH8D_FAIL_RA_FAIL", -1}, {P_SURV, "FDR", "DH8D_FAIL_FDR", -1},
  {P_FADEC, "ENG 1 FADEC", "DH8D_FAIL_FADEC1", -1}, {P_FADEC, "ENG 2 FADEC", "DH8D_FAIL_FADEC2", -1}, {P_FADEC, "ENG 1 FADEC A + B", "DH8D_FAIL_FADEC_TOTAL1", -1},
  {P_FADEC, "ENG 2 FADEC A + B", "DH8D_FAIL_FADEC_TOTAL2", -1}, {P_FADEC, "PROP 1 PEC", "DH8D_FAIL_PEC1", -1}, {P_FADEC, "PROP 2 PEC", "DH8D_FAIL_PEC2", -1},
  {P_ELEC, "DC GEN 1", "DH8D_FAIL_DC_GEN1", -1}, {P_ELEC, "DC GEN 2", "DH8D_FAIL_DC_GEN2", -1}, {P_ELEC, "AC GEN 1", "DH8D_FAIL_AC_GEN1", -1}, {P_ELEC, "AC GEN 2", "DH8D_FAIL_AC_GEN2", -1},
  {P_ELEC, "L TRU", "DH8D_FAIL_TRU_L", -1}, {P_ELEC, "R TRU", "DH8D_FAIL_TRU_R", -1}, {P_ELEC, "APU GEN", "DH8D_FAIL_APU_GEN", -1}, {P_ELEC, "L MAIN DC BUS", "DH8D_FAIL_L_MAIN_BUS", -1},
  {P_ELEC, "R MAIN DC BUS", "DH8D_FAIL_R_MAIN_BUS", -1}, {P_ELEC, "L AC BUS", "DH8D_FAIL_L_AC_BUS", -1}, {P_ELEC, "R AC BUS", "DH8D_FAIL_R_AC_BUS", -1},
  {P_HYD, "ENG 1 HYD PUMP", "DH8D_FAIL_EDP1", -1}, {P_HYD, "ENG 2 HYD PUMP", "DH8D_FAIL_EDP2", -1}, {P_HYD, "NO. 3 HYD PUMP", "DH8D_FAIL_HYD3_PUMP", -1},
  {P_HYD, "STBY PUMP HOT", "DH8D_FAIL_STBY_PUMP_HOT", -1}, {P_HYD, "PTU", "DH8D_FAIL_PTU", -1},
  {P_FCTL, "RUDDER ACT 1", "DH8D_FAIL_RUD_ACT1", -1}, {P_FCTL, "RUDDER ACT 2", "DH8D_FAIL_RUD_ACT2", -1}, {P_FCTL, "RUDDER CONTROL", "DH8D_FAIL_RUD_CTRL", -1},
  {P_FCTL, "FLAP DRIVE", "DH8D_FAIL_FLAP_DRIVE", -1}, {P_FCTL, "PITCH TRIM", "DH8D_FAIL_PITCH_TRIM", -1}, {P_FCTL, "ELEVATOR FEEL", "DH8D_FAIL_ELEVATOR_FEEL", -1},
  {P_FCTL, "STALL SYSTEM 1", "DH8D_FAIL_STALL1_SYST_FAIL", -1}, {P_FCTL, "STALL SYSTEM 2", "DH8D_FAIL_STALL2_SYST_FAIL", -1}, {P_FCTL, "STICK PUSHER", "DH8D_FAIL_PUSHER_SYST_FAIL", -1},
  {P_ICE, "ICE DETECTOR", "DH8D_FAIL_ICE_DET", -1}, {P_ICE, "DEICE TIMER", "DH8D_FAIL_DEICE_TIMER", -1}, {P_ICE, "PROP DEICE CTRL", "DH8D_FAIL_PROP_DEICE", -1},
  {P_ICE, "PROP 1 HEATER", "DH8D_FAIL_PROP_DEICE1", -1}, {P_ICE, "PROP 2 HEATER", "DH8D_FAIL_PROP_DEICE2", -1}, {P_ICE, "ENG 1 ADAPTER HTR", "DH8D_FAIL_ENG_ADPT1", -1},
  {P_ICE, "ENG 2 ADAPTER HTR", "DH8D_FAIL_ENG_ADPT2", -1}, {P_ICE, "PITOT HEAT 1", "DH8D_FAIL_PITOT1", -1}, {P_ICE, "PITOT HEAT 2", "DH8D_FAIL_PITOT2", -1},
  {P_ICE, "PITOT HEAT STBY", "DH8D_FAIL_PITOT_STBY", -1}, {P_ICE, "WINDSHIELD CTRL", "DH8D_FAIL_WSHLD_CTRL", -1},
  {P_GEAR, "NOSE GEAR SENSOR", "DH8D_FAIL_GEAR_IND_N", -1}, {P_GEAR, "LEFT GEAR SENSOR", "DH8D_FAIL_GEAR_IND_L", -1}, {P_GEAR, "RIGHT GEAR SENSOR", "DH8D_FAIL_GEAR_IND_R", -1},
  {P_GEAR, "GEAR DOOR", "DH8D_FAIL_GEAR_DOOR", -1}, {P_GEAR, "WEIGHT ON WHEELS", "DH8D_FAIL_WOW", -1}, {P_GEAR, "NOSE STEERING", "DH8D_FAIL_NWS", -1},
  {P_GEAR, "ANTISKID INBD", "DH8D_FAIL_INBD_ANTI_SKID", -1}, {P_GEAR, "ANTISKID OUTBD", "DH8D_FAIL_OUTBD_ANTI_SKID", -1},
  {P_FUEL, "TANK 1 AUX PUMP", "DH8D_FAIL_AUX_PUMP1", -1}, {P_FUEL, "TANK 2 AUX PUMP", "DH8D_FAIL_AUX_PUMP2", -1}, {P_FUEL, "TANK 1 QUANTITY", "DH8D_FAIL_FUEL_QTY1", -1},
  {P_FUEL, "TANK 2 QUANTITY", "DH8D_FAIL_FUEL_QTY2", -1}, {P_FUEL, "FUEL HEATER 1", "DH8D_FAIL_FUEL_HTR1", -1}, {P_FUEL, "FUEL HEATER 2", "DH8D_FAIL_FUEL_HTR2", -1},
  {P_FUEL, "TRANSFER VALVE", "DH8D_FAIL_XFER_VALVE", -1},
  {P_AIRC, "CABIN PRESS CTRL", "DH8D_FAIL_PRESS", -1}, {P_AIRC, "CABIN PRESS IND", "DH8D_FAIL_CAB_IND", -1}, {P_AIRC, "CABIN PACK HOT", "DH8D_FAIL_PACK_HOT_CAB", -1},
  {P_AIRC, "FLT COMPT PACK HOT", "DH8D_FAIL_PACK_HOT_FD", -1}, {P_AIRC, "BLEED 1 HOT", "DH8D_FAIL_BLEED1_HOT", -1}, {P_AIRC, "BLEED 2 HOT", "DH8D_FAIL_BLEED2_HOT", -1}};
constexpr int UN_N = (int)(sizeof UNITS / sizeof *UNITS), PER_PAGE = 8;

static int l_hook[UN_N], l_mnt = -1, l_pub[2] = {-1, -1};
static double act_t[UN_N];
static bool logged[UN_N];
static int cur[2], page[2];
static CdsView V[2];
static AV a_park{"BRAKE PARKING POSITION", "bool", 0};

static bool failed(int i) {
  const Un &n = UNITS[i];
  return n.sec >= 0 ? !RV.rad_ok[n.sec] : l_hook[i] >= 0 && lvg(l_hook[i]) > 0.5;
}
static bool is_menu(int p) { return p == P_MAIN || p == P_AVX || p == P_OTHER || p == P_PWR; }
static int count(int p) {
  if (p == P_EXC) return TLOG.nexc;
  if (p == P_DATA) return 9;
  int n = 0; for (const Un &x : UNITS) n += x.pg == p;
  return n;
}
static int pages(int p) { const int n = count(p); return is_menu(p) || n < 1 ? 1 : (n + PER_PAGE - 1) / PER_PAGE; }

bool cds_allowed() {
  if (!S.on_ground) return false;
  return (l_mnt >= 0 && lvg(l_mnt) > 0.5) || (S.gs < 1 && a_park.get() > 0.5);
}
void cds_open(int u) { cur[u] = P_MAIN; page[u] = 0; }
void cds_line(int u, int k) {
  for (const Mi &m : MENU) if (m.pg == cur[u] && m.key == k) { cur[u] = m.to; page[u] = 0; return; }
}
void cds_prev(int u) { if (page[u] > 0) page[u]--; else cur[u] = P_MAIN; }
void cds_next(int u) { if (page[u] + 1 < pages(cur[u])) page[u]++; }

static void put(CdsView &v, const char *l, const char *r, int st) {
  if (v.n >= 10) return;
  CdsLine &o = v.ln[v.n++];
  std::snprintf(o.l, sizeof o.l, "%s", l); std::snprintf(o.r, sizeof o.r, "%s", r); o.st = (signed char)st;
}
static void putf(CdsView &v, const char *l, const char *unit, double x, bool ok = true) {
  char b[12]; if (ok) std::snprintf(b, sizeof b, "%.0f%s", std::fabs(x) < 0.5 ? 0.0 : x, unit); else std::snprintf(b, sizeof b, "FAIL");
  put(v, l, b, ok ? CS_DATA : CS_ACTIVE);
}
const CdsView &cds_view(int u) {
  CdsView &v = V[u];
  const int p = cur[u];
  v = CdsView{};
  std::snprintf(v.title, sizeof v.title, "%s", TITLE[p]);
  v.menu = is_menu(p); v.pages = pages(p);
  if (page[u] >= v.pages) page[u] = v.pages - 1;
  v.page = page[u];
  if (v.menu) {
    v.n = 8;
    for (const Mi &m : MENU) if (m.pg == p) std::snprintf(v.ln[m.key].l, sizeof v.ln[m.key].l, "%s", m.t);
    return v;
  }
  const int a = v.page * PER_PAGE;
  if (p == P_DATA) {
    static int h[6] = {-2, -2, -2, -2, -2, -2};
    static const char *const HN[6] = {"DH8D_FAIL_IAS_FAIL_1", "DH8D_FAIL_IAS_FAIL_2", "DH8D_FAIL_ALT_FAIL_1", "DH8D_FAIL_ALT_FAIL_2", "DH8D_FAIL_HDG_FAIL_1", "DH8D_FAIL_HDG_FAIL_2"};
    bool ok[6]; for (int i = 0; i < 6; i++) { if (h[i] == -2) h[i] = lv(HN[i]); ok[i] = lvg(h[i]) < 0.5; }
    auto hdg = [](int i) { double x = std::fmod(S.hdg_m + SX.ahrs_err[i][2] + 720, 360); x = std::round(x); return x < 0.5 ? 360.0 : x; };
    CdsView all{};
    putf(all, "ADC 1 AIRSPEED", " KT", SX.adc_ias[0], ok[0]); putf(all, "ADC 2 AIRSPEED", " KT", SX.adc_ias[1], ok[1]);
    putf(all, "ADC 1 ALTITUDE", " FT", adc_alt(0), ok[2]); putf(all, "ADC 2 ALTITUDE", " FT", adc_alt(1), ok[3]);
    putf(all, "AHRS 1 HEADING", "", hdg(0), ok[4]); putf(all, "AHRS 2 HEADING", "", hdg(1), ok[5]);
    putf(all, "RADIO ALTITUDE", " FT", S.ra); putf(all, "STATIC AIR TEMP", " C", S.oat);
    put(all, "WEIGHT ON WHEELS", S.on_ground ? "GROUND" : "AIR", CS_DATA);
    for (int i = a; i < all.n && i < a + PER_PAGE; i++) v.ln[v.n++] = all.ln[i];
    return v;
  }
  if (p == P_EXC) {   // newest first, value and unit as the airframe log has them
    for (int i = a; i < TLOG.nexc && i < a + PER_PAGE; i++) {
      const TlEntry &e = TLOG.exc[TLOG.nexc - 1 - i];
      char l[40], r[12]; const char *un = exc_unit(e.kind);
      if (e.eng) std::snprintf(l, sizeof l, "ENG%d %s", e.eng, exc_name(e.kind)); else std::snprintf(l, sizeof l, "%s", exc_name(e.kind));
      l[19] = 0;
      if (!*un) std::snprintf(r, sizeof r, "LOGGED"); else std::snprintf(r, sizeof r, std::fabs(e.peak) < 10 ? "%.1f %s" : "%.0f %s", e.peak, un);
      for (char *q = r; *q; q++) if (*q >= 'a' && *q <= 'z') *q = (char)(*q - 32);
      put(v, l, r, e.open ? CS_LOGGED : CS_DATA);
    }
    if (!TLOG.nexc) put(v, "NO EXCEEDANCE", "", CS_TEXT);
    return v;
  }
  int k = 0;
  for (int i = 0; i < UN_N; i++) {
    if (UNITS[i].pg != p) continue;
    if (k >= a && k < a + PER_PAGE) { const bool f = failed(i); put(v, UNITS[i].t, f ? "FAIL" : logged[i] ? "LOGGED" : "OK", f ? CS_ACTIVE : logged[i] ? CS_LOGGED : CS_OK); }
    k++;
  }
  return v;
}

static void init() {
  for (int i = 0; i < UN_N; i++) { l_hook[i] = UNITS[i].hook ? lv(UNITS[i].hook) : -1; act_t[i] = 0; logged[i] = false; }
  l_mnt = lv("DH8D_CDS_GND_MAINT"); l_pub[0] = lv("DH8D_CDS_PG1"); l_pub[1] = lv("DH8D_CDS_PG2");
}
static void update() {
  const bool pw = S.el.dc_any() && now() > 5;
  for (int i = 0; i < UN_N; i++) {
    act_t[i] = pw && failed(i) ? act_t[i] + dt() : 0;
    if (act_t[i] > 2) logged[i] = true;
  }
  for (int u = 0; u < 2; u++) lvs(l_pub[u], RV.u[u].pg == PG_CDS ? cur[u] * 10 + page[u] : -1);   // test output: page shown
}

// ---- state slots (keep.h)
DH8D_KEEP(cds) { KEEP(cur, page); }
// ---- end of state slots

}  // namespace dh8d

DH8D_SYSTEM(cds, ::dh8d::O_CWP + 1, ::dh8d::init, ::dh8d::update)
