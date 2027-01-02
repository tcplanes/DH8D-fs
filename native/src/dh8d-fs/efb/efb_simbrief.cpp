#include <cctype>
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <string>
#include <vector>
#include "efb.h"
#include "../../sys/avx/avx.h"
#include "../../sys/avx/fms_ctx.h"

namespace dh8d {
namespace efb {
const dh8::avx::fms::PlanRoute &route_plan();

Ofp OFP;
bool OFP_ok = false, OFP_busy = false;
char OFP_err[120] = "";
static std::string gText;
const char *OFP_text = "";

// ---- JSON (DOM in a node vector) -----------------------------------------------------------------------------------------
struct JNode { char t; std::string s; double n; std::vector<std::pair<std::string, int>> kv; std::vector<int> arr; };
struct JParser {
  const char *s; size_t i, n; std::vector<JNode> nodes; bool bad = false;
  void ws() { while (i < n && (s[i] == ' ' || s[i] == '\t' || s[i] == '\r' || s[i] == '\n')) i++; }
  static void utf8(std::string &o, unsigned cp) {
    if (cp < 0x80) o += (char)cp;
    else if (cp < 0x800) { o += (char)(0xC0 | (cp >> 6)); o += (char)(0x80 | (cp & 63)); }
    else { o += (char)(0xE0 | ((cp >> 12) & 15)); o += (char)(0x80 | ((cp >> 6) & 63)); o += (char)(0x80 | (cp & 63)); }
  }
  bool str(std::string &o) {
    if (i >= n || s[i] != '"') return false;
    i++;
    while (i < n && s[i] != '"') {
      char c = s[i++];
      if (c != '\\') { o += c; continue; }
      if (i >= n) return false;
      char e = s[i++];
      switch (e) {
        case 'n': o += '\n'; break; case 't': o += '\t'; break; case 'r': o += '\r'; break; case 'b': case 'f': break;
        case 'u': { unsigned cp = i + 4 <= n ? (unsigned)std::strtoul(std::string(s + i, 4).c_str(), nullptr, 16) : 63; i += 4; utf8(o, cp); break; }
        default: o += e;
      }
    }
    i++;
    return true;
  }
  int value(int depth = 0) {
    ws();
    if (i >= n || depth > 64) { bad = true; return -1; }
    int id = (int)nodes.size();
    nodes.push_back(JNode{});
    char c = s[i];
    if (c == '{') {
      nodes[id].t = 'o'; i++; ws();
      if (i < n && s[i] == '}') { i++; return id; }
      while (i < n) {
        ws(); std::string k; if (!str(k)) { bad = true; return id; }
        ws(); if (i >= n || s[i] != ':') { bad = true; return id; } i++;
        int v = value(depth + 1); if (bad) return id;
        nodes[id].kv.emplace_back(k, v);
        ws(); if (i >= n) { bad = true; return id; }
        char d = s[i++];
        if (d == '}') return id;
        if (d != ',') { bad = true; return id; }
      }
    } else if (c == '[') {
      nodes[id].t = 'a'; i++; ws();
      if (i < n && s[i] == ']') { i++; return id; }
      while (i < n) {
        int v = value(depth + 1); if (bad) return id;
        nodes[id].arr.push_back(v);
        ws(); if (i >= n) { bad = true; return id; }
        char d = s[i++];
        if (d == ']') return id;
        if (d != ',') { bad = true; return id; }
      }
    } else if (c == '"') { nodes[id].t = 's'; std::string o; if (!str(o)) bad = true; nodes[id].s = o; }
    else if (!std::strncmp(s + i, "true", 4)) { nodes[id].t = 'b'; nodes[id].n = 1; i += 4; }
    else if (!std::strncmp(s + i, "false", 5)) { nodes[id].t = 'b'; nodes[id].n = 0; i += 5; }
    else if (!std::strncmp(s + i, "null", 4)) { nodes[id].t = 'z'; i += 4; }
    else { char *e; nodes[id].t = 'n'; nodes[id].n = std::strtod(s + i, &e); if (e == s + i) bad = true; i = e - s; }
    return id;
  }
  int get(int o, const char *k) const {
    if (o < 0 || nodes[o].t != 'o') return -1;
    for (auto &p : nodes[o].kv) if (p.first == k) return p.second;
    return -1;
  }
  int first(int o) const { return (o >= 0 && nodes[o].t == 'a') ? (nodes[o].arr.empty() ? -1 : nodes[o].arr[0]) : o; }
  double num(int o) const {
    if (o < 0) return NAN;
    if (nodes[o].t == 'n') return nodes[o].n;
    if (nodes[o].t == 's') { char *e; const char *p = nodes[o].s.c_str(); double v = std::strtod(p, &e); while (*e == ' ') e++; return (e != p && !*e) ? v : NAN; }
    return NAN;
  }
  std::string text(int o) const {
    if (o < 0) return "";
    if (nodes[o].t == 's') return nodes[o].s;
    if (nodes[o].t == 'n') { char b[32]; std::snprintf(b, sizeof b, "%.14g", nodes[o].n); return b; }
    return "";
  }
};

static void cp(char *d, size_t n, const std::string &s) { std::snprintf(d, n, "%s", s.c_str()); }
static void replace_all(std::string &s, const char *a, const char *b) {
  size_t la = std::strlen(a), lb = std::strlen(b), p = 0;
  while ((p = s.find(a, p)) != std::string::npos) { s.replace(p, la, b); p += lb; }
}
static std::string strip_html(const std::string &h) {
  std::string o; o.reserve(h.size());
  for (size_t i = 0; i < h.size(); i++) {
    if (h[i] == '\r') continue;
    if (h[i] == '<') {
      size_t e = h.find('>', i);
      if (e == std::string::npos) break;
      std::string tag = h.substr(i + 1, e - i - 1);
      for (auto &c : tag) c = (char)std::tolower((unsigned char)c);
      if (!tag.compare(0, 2, "br") || tag == "/p" || tag == "/tr" || tag == "/div" || tag == "/h1" || tag == "/h2" || tag == "/h3") o += '\n';
      i = e;
      continue;
    }
    o += h[i];
  }
  replace_all(o, "&nbsp;", " "); replace_all(o, "&lt;", "<"); replace_all(o, "&gt;", ">");
  replace_all(o, "&quot;", "\""); replace_all(o, "&#39;", "'"); replace_all(o, "&amp;", "&");
  while (o.find("\n\n\n") != std::string::npos) replace_all(o, "\n\n\n", "\n\n");
  return o;
}

static void parse(JParser &J, int d) {
  Ofp &o = OFP;
  std::memset(&o, 0, sizeof o);
  int p = J.get(d, "params");
  std::string units = J.text(J.get(p, "units"));
  for (auto &c : units) c = (char)std::tolower((unsigned char)c);
  const double kg = units.find("lb") != std::string::npos ? 0.45359237 : 1;
  int g = J.get(d, "general"), org = J.get(d, "origin"), dst = J.get(d, "destination"), alt = J.first(J.get(d, "alternate"));
  int w = J.get(d, "weights"), f = J.get(d, "fuel"), tm = J.get(d, "times"), wx = J.get(d, "weather"), atc = J.get(d, "atc"), ac = J.get(d, "aircraft");
  auto T = [&](int o_, const char *k) { int x = J.get(o_, k); return x >= 0 && J.nodes[x].t != 'z' ? J.text(x) : std::string(); };
  cp(o.orig, sizeof o.orig, T(org, "icao_code")); cp(o.dest, sizeof o.dest, T(dst, "icao_code"));
  cp(o.altn, sizeof o.altn, alt >= 0 && J.nodes[alt].t == 'o' ? T(alt, "icao_code") : "");
  cp(o.orig_rwy, sizeof o.orig_rwy, T(org, "plan_rwy")); cp(o.dest_rwy, sizeof o.dest_rwy, T(dst, "plan_rwy"));
  std::string flt = T(g, "icao_airline") + T(g, "flight_number");
  cp(o.flt, sizeof o.flt, flt);
  std::string cs = T(atc, "callsign");
  cp(o.callsign, sizeof o.callsign, cs.empty() ? flt : cs);
  std::string acs = T(ac, "icaocode"), reg = T(ac, "reg");
  if (!reg.empty()) acs += "  " + reg;
  cp(o.ac, sizeof o.ac, acs);
  cp(o.route, sizeof o.route, T(g, "route"));
  o.dist_nm = J.num(J.get(g, "route_distance")); if (std::isnan(o.dist_nm)) o.dist_nm = J.num(J.get(g, "air_distance"));
  o.crz_ft = J.num(J.get(g, "initial_altitude"));
  o.ci = J.num(J.get(g, "costindex"));
  o.ete_s = J.num(J.get(tm, "est_time_enroute"));
  auto W = [&](int o_, const char *k) { double v = J.num(J.get(o_, k)); return std::isnan(v) ? NAN : kg == 1 ? std::floor(v + 0.5) : v * kg; };
  o.pax = J.num(J.get(w, "pax_count_actual")); if (std::isnan(o.pax)) o.pax = J.num(J.get(w, "pax_count"));
  o.bags = W(w, "bag_weight");
  o.cargo = W(w, "freight_added"); if (std::isnan(o.cargo)) o.cargo = W(w, "cargo");
  o.payload = W(w, "payload"); o.zfw = W(w, "est_zfw"); o.tow = W(w, "est_tow"); o.ldw = W(w, "est_ldw");
  o.f_taxi = W(f, "taxi"); o.f_trip = W(f, "enroute_burn"); o.f_cont = W(f, "contingency"); o.f_altn = W(f, "alternate_burn");
  o.f_res = W(f, "reserve"); o.f_extra = W(f, "extra"); o.f_to = W(f, "plan_takeoff"); o.f_block = W(f, "plan_ramp"); o.f_ldg = W(f, "plan_landing");
  cp(o.metar_o, sizeof o.metar_o, T(wx, "orig_metar")); cp(o.metar_d, sizeof o.metar_d, T(wx, "dest_metar"));
  o.orig_elev = J.num(J.get(org, "elevation")); o.dest_elev = J.num(J.get(dst, "elevation"));
  gText = strip_html(J.text(J.get(J.get(d, "text"), "plan_html")));
  OFP_text = gText.c_str();
}

static void status_text(const std::string &s, char *o, int n) {
  int j = 0;
  for (unsigned char c : s) { if (j >= n - 1 || j >= 72) break; o[j++] = (c >= 32 && c < 127) ? (char)c : ' '; }
  o[j] = 0;
  const char *id = SET.sb_id;
  while (*id == ' ') id++;
  int m = (int)std::strlen(id);
  while (m && id[m - 1] == ' ') m--;
  if (m < 3) return;
  for (int i = 0; i + m <= j; i++) {
    int k = 0;
    while (k < m && std::tolower((unsigned char)o[i + k]) == std::tolower((unsigned char)id[k])) k++;
    if (k == m) { std::memset(o + i, '*', m); i += m - 1; }
  }
}
static void on_reply(bool ok, const char *body, unsigned len, const char *err, void *) {
  OFP_busy = false;
  JParser J; J.s = body ? body : ""; J.i = 0; J.n = body ? len : 0;
  int d = -1;
  if (J.n) {
    J.nodes.reserve(J.n / 12 + 16);
    d = J.value();
    if (J.bad || d < 0 || J.nodes[d].t != 'o') d = -1;
  }
  char st[80] = "";
  if (d >= 0) { const int s = J.get(J.get(d, "fetch"), "status"); if (s >= 0) status_text(J.text(s), st, sizeof st); }
  if (!ok || !J.n) {
    if (st[0]) std::snprintf(OFP_err, sizeof OFP_err, "SimBrief: %s (%s)", st, err ? err : "no data");
    else std::snprintf(OFP_err, sizeof OFP_err, "No answer from SimBrief (%s)", err ? err : ok ? "no data" : "network");
    toast(T_WARN, "%s", OFP_err);
    return;
  }
  if (d < 0) { std::snprintf(OFP_err, sizeof OFP_err, "SimBrief answer could not be read"); toast(T_WARN, "%s", OFP_err); return; }
  if (st[0] && std::strcmp(st, "Success")) { std::snprintf(OFP_err, sizeof OFP_err, "SimBrief: %s", st); toast(T_WARN, "%s", OFP_err); return; }
  parse(J, d);
  OFP_ok = true;
  OFP_err[0] = 0;
  toast(T_OK, "OFP loaded: %s  %s - %s", OFP.callsign, OFP.orig, OFP.dest);
}

bool ofp_fetch() {
  if (plan_sim()) return false;
  char id[48];
  const char *s = SET.sb_id;
  while (*s == ' ') s++;
  std::snprintf(id, sizeof id, "%s", s);
  for (int k = (int)std::strlen(id) - 1; k >= 0 && id[k] == ' '; k--) id[k] = 0;
  if (!id[0]) { toast(T_WARN, "Enter your SimBrief user name or pilot ID first"); return false; }
  if (OFP_busy) return false;
  bool digits = true;
  for (char *p = id; *p; p++) if (*p < '0' || *p > '9') digits = false;
  static char url[256];
  int n = std::snprintf(url, sizeof url, "https://www.simbrief.com/api/xml.fetcher.php?client=DH8D-fs&json=1&%s=", digits ? "userid" : "username");
  for (unsigned char *p = (unsigned char *)id; *p && n < (int)sizeof url - 4; p++) {
    if (std::isalnum(*p) || *p == '-' || *p == '.' || *p == '_' || *p == '~') url[n++] = (char)*p;
    else n += std::snprintf(url + n, sizeof url - n, "%%%02X", *p);
  }
  url[n] = 0;
  OFP_busy = true; OFP_err[0] = 0;
  if (!dh8::avx::http_request(url, nullptr, on_reply, nullptr)) {
    OFP_busy = false;
    std::snprintf(OFP_err, sizeof OFP_err, "No network access in this session");
    toast(T_WARN, "%s", OFP_err);
    return false;
  }
  return true;
}

// ---- OFP -> load planner / performance ----------------------------------------------------------------------------------
void ofp_to_load(bool quiet) {
  if (plan_sim() || !OFP_ok) return;
  PLAN.pax = (int)clamp(std::isnan(OFP.pax) ? 0 : OFP.pax, 0, PAX_MAX);
  double cargo = std::isnan(OFP.cargo) ? 0 : OFP.cargo;
  PLAN.cargo = clamp(cargo, 0, HOLD_FWD + HOLD_AFT);
  if (!std::isnan(OFP.f_block) && OFP.f_block > 0) PLAN.fuel = clamp(OFP.f_block, 0, FUEL_MAX);
  if (!std::isnan(OFP.f_trip)) PLAN.trip = OFP.f_trip;
  if (!quiet) toast(T_OK, "Plan only, not loaded yet: %d passengers, cargo %s, fuel %s", PLAN.pax, wfmt(PLAN.cargo), wfmt(PLAN.fuel));
}
void ofp_load_now() {
  if (plan_sim() || !OFP_ok) return;
  if (lb_boarding()) { toast(T_WARN, "Boarding is running: wait for it or stop it first"); return; }
  ofp_to_load(true);
  lb_load_now();
}

bool metar_parse(const char *m, double *oat, double *qnh, double *wdir, double *wspd, double *gust) {
  if (!m || !*m) return false;
  bool any = false;
  char tok[32];
  const char *p = m;
  while (*p) {
    while (*p == ' ') p++;
    int k = 0;
    while (*p && *p != ' ' && k < 31) tok[k++] = *p++;
    tok[k] = 0;
    while (*p && *p != ' ') p++;
    if (!k) continue;
    if (!std::strcmp(tok, "TEMPO") || !std::strcmp(tok, "BECMG") || !std::strcmp(tok, "RMK")) break;   
    // wind dddssKT / dddssGggKT / the same in MPS
    const int L = (int)std::strlen(tok);
    const bool mps = L >= 8 && !std::strcmp(tok + L - 3, "MPS");
    if (L >= 7 && (mps || !std::strcmp(tok + L - 2, "KT")) && std::isdigit((unsigned char)tok[3])) {
      const double q = mps ? 1.94384 : 1;
      if (std::isdigit((unsigned char)tok[0])) *wdir = std::atoi(std::string(tok, 3).c_str()); else *wdir = NAN;
      *wspd = std::round(std::atoi(tok + 3) * q);
      const char *gp = std::strchr(tok, 'G');
      *gust = gp ? std::round(std::atoi(gp + 1) * q) : 0;
      any = true;
    } else if ((tok[0] == 'Q' || tok[0] == 'A') && L == 5 && std::isdigit((unsigned char)tok[1])) {
      double v = std::atoi(tok + 1);
      *qnh = tok[0] == 'Q' ? v : v / 100.0 * 33.8639;
      any = true;
    } else if (std::strchr(tok, '/') && (std::isdigit((unsigned char)tok[0]) || tok[0] == 'M') && L <= 7) {
      const char *a = tok;
      bool neg = *a == 'M'; if (neg) a++;
      if (std::isdigit((unsigned char)a[0]) && std::isdigit((unsigned char)a[1]) && a[2] == '/') { *oat = (neg ? -1 : 1) * std::atoi(std::string(a, 2).c_str()); any = true; }
    }
  }
  return any;
}

static bool metar_to_ldg(const char *m) {
  double oat = NAN, qnh = NAN, wd = NAN, ws = NAN, gu = 0;
  if (!metar_parse(m, &oat, &qnh, &wd, &ws, &gu)) return false;
  if (!std::isnan(oat)) PIN.l_oat = oat;
  if (!std::isnan(ws)) {
    PIN.l_wind = ws; PIN.l_gust = gu > ws ? gu - ws : 0;   // runway not known: the whole wind
    perf_wind(1, wd, ws);
  }
  return true;
}
static int wx_seq = 0; static double wx_t = -1e9; static char wx_icao[8] = "";
bool metar_live_busy() { return wx_icao[0] && now() - wx_t < 12; }
static void metar_got(const char *, const char *d, size_t len, void *ud) {
  if ((int)(intptr_t)ud != wx_seq || !wx_icao[0]) return;
  char ic[8]; std::snprintf(ic, sizeof ic, "%s", wx_icao); wx_icao[0] = 0;
  if (std::strcmp(ic, PRW[1].icao)) return;                // another destination meanwhile
  if (!d || !len || !metar_to_ldg(d)) { toast(T_WARN, "No weather report for %s", ic); return; }
  toast(T_OK, "%.110s", d);
}
void metar_live() {
  if (metar_live_busy()) return;
  if (!PRW[1].icao[0]) { toast(T_WARN, "No landing airport: enter the route in the FMS or load an OFP first"); return; }
  std::snprintf(wx_icao, sizeof wx_icao, "%s", PRW[1].icao); wx_t = now();
  char f[24]; std::snprintf(f, sizeof f, "cov/wx/%s", wx_icao);
  dh8::read_file(f, metar_got, (void *)(intptr_t)++wx_seq);
}

static AV a_hdg{"PLANE HEADING DEGREES MAGNETIC", "degrees", 0};
void ofp_to_perf() {
  if (plan_sim() || !OFP_ok) return;
  if (!std::isnan(OFP.tow) && OFP.tow > 0) PIN.tow = OFP.tow;
  if (!std::isnan(OFP.ldw) && OFP.ldw > 0) PIN.lw = OFP.ldw;
  perf_rwy_update();                                                         // a runway of the plan brings its own elevation
  if (!std::isnan(OFP.orig_elev) && (PRW[0].k < 0 || PRW[0].manual)) PIN.elev_ft = OFP.orig_elev;
  if (!std::isnan(OFP.dest_elev) && (PRW[1].k < 0 || PRW[1].manual)) PIN.l_elev_ft = OFP.dest_elev;
  double oat = NAN, qnh = NAN, wd = NAN, ws = 0, gu = 0;
  if (metar_parse(OFP.metar_o, &oat, &qnh, &wd, &ws, &gu)) {
    if (!std::isnan(oat)) PIN.oat = oat;
    if (!std::isnan(qnh)) PIN.qnh = qnh;
    perf_wind(0, wd, ws);
  }
  metar_to_ldg(OFP.metar_d);
  toast(T_OK, "Performance inputs taken from the OFP");
}

// ---- FMS flight plan: the FMS fetches the same OFP itself (DATALINK SIMBRIEF) and loads it as its FPL ----------------------
namespace fms = dh8::avx::fms;
static int g_up_unit = 1;
static int g_up = 0;            // 0 idle, 1 waiting for the FMS fetch, 2 done, 3 failed
static bool g_up_plan = false;  // true: load the imported planner route, not a SimBrief fetch
static double g_up_t = 0;
static char g_up_msg[200] = "";
static char g_up_note[160] = "";
bool fms_uplink(int unit) {
  g_up_unit = unit == 2 ? 2 : 1;
  if (plan_sim()) {
    if (!route_have()) { toast(T_WARN, "Import a route from the flight planner first"); return false; }
    g_up_plan = true;
    g_up = 1; g_up_t = now();
    std::snprintf(g_up_msg, sizeof g_up_msg, "Sending the route to the FMS ...");
    return true;
  }
  g_up_plan = false;
  char id[48];
  std::snprintf(id, sizeof id, "%s", SET.sb_id);
  if (!id[0]) { toast(T_WARN, "Enter your SimBrief user name or pilot ID first"); return false; }
  if (std::strlen(id) > 15) { toast(T_WARN, "The FMS takes SimBrief IDs up to 15 characters - use the numeric pilot ID"); return false; }
  for (char *p = id; *p; p++) *p = (char)std::toupper((unsigned char)*p);
  fms::SETTINGS.simbrief_id = id;
  if (!fms::sb_fetch()) { std::snprintf(g_up_msg, sizeof g_up_msg, "FMS request failed"); g_up = 3; toast(T_WARN, "%s", g_up_msg); return false; }
  g_up = 1; g_up_t = now();
  std::snprintf(g_up_msg, sizeof g_up_msg, "Sending the route to the FMS ...");
  return true;
}
const char *fms_status() { return g_up ? g_up_msg : ""; }
#ifdef DH8D_EFB_SMOKE
void smoke_reply(bool ok, const char *body, unsigned len, int http) {
  char e[24];
  std::snprintf(e, sizeof e, "HTTP %d", http);
  OFP_busy = true;
  on_reply(ok, body, len, ok ? nullptr : e, nullptr);
}
#endif
void simbrief_update() {
  if (g_up != 1) return;
  if (g_up_plan) {
    const char *err = nullptr;
    const int was = fms::FMS_ID;
    fms::fms_enter(g_up_unit);
    const bool loaded = fms::planner_load(route_plan(), g_up_note, sizeof g_up_note, &err);
    fms::fms_enter(was);
    if (!loaded && err && (!std::strcmp(err, "NAV DATA LOADING") || !std::strcmp(err, "PROCEDURES LOADING") || !std::strcmp(err, "AIRWAYS LOADING")) && now() - g_up_t < 30) return;
    if (loaded) {
      g_up = 2;
      if (g_up_note[0]) std::snprintf(g_up_msg, sizeof g_up_msg, "Route %s - %s loaded in %s. Not loaded: %s", route_plan().orig, route_plan().dest,
                                      fms::SETTINGS.dual_sync ? "the FMS" : g_up_unit == 2 ? "FMS 2" : "FMS 1", g_up_note);
      else std::snprintf(g_up_msg, sizeof g_up_msg, "Route %s - %s loaded in %s", route_plan().orig, route_plan().dest,
                         fms::SETTINGS.dual_sync ? "the FMS" : g_up_unit == 2 ? "FMS 2" : "FMS 1");
      toast(g_up_note[0] ? T_WARN : T_OK, "%s", g_up_msg);
    } else {
      g_up = 3;
      std::snprintf(g_up_msg, sizeof g_up_msg, "FMS: %s", err ? err : "load failed");
      toast(T_WARN, "%s", g_up_msg);
    }
    return;
  }
  if (fms::SB.busy && now() - g_up_t < 30) return;
  if (!fms::SB.has_ofp) {
    g_up = 3;
    std::snprintf(g_up_msg, sizeof g_up_msg, "FMS: %s", fms::SB.err.empty() ? "no route received" : fms::SB.err.c());
    toast(T_WARN, "%s", g_up_msg);
    return;
  }
  const char *err = nullptr;
  const int was = fms::FMS_ID;
  fms::fms_enter(g_up_unit);
  const bool loaded = fms::sb_load(&err);
  fms::fms_enter(was);
  if (loaded) {
    g_up = 2;
    std::snprintf(g_up_msg, sizeof g_up_msg, "Route %s - %s loaded in %s: select DEP / ARR there", fms::SB.ofp.orig.c(), fms::SB.ofp.dest.c(),
                  fms::SETTINGS.dual_sync ? "the FMS" : g_up_unit == 2 ? "FMS 2" : "FMS 1");
    toast(T_OK, "%s", g_up_msg);
  } else {
    g_up = 3;
    std::snprintf(g_up_msg, sizeof g_up_msg, "FMS: %s", err ? err : "load failed");
    toast(T_WARN, "%s", g_up_msg);
  }
}

}  // namespace efb
}  // namespace dh8d
