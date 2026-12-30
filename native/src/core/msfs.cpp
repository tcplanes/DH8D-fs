#include <MSFS/MSFS.h>
#ifndef DH8_MSFS2020
#include <MSFS/MSFS_Vars.h>
#endif
#include <MSFS/Legacy/gauges.h>
#include <cstdio>
#include <cstdint>
#include <cstring>
#include <cctype>
#include <string>
#include <vector>
#include "core_int.h"
#ifdef _MSFS_WASM
#include "sc_wasm.h"
extern "C" char *getenv(const char *) { return nullptr; }
#endif

namespace dh8 {
namespace plat {
template <class F> static long unit_lookup(const char *u, F look) {
  long r = (long)look(u);
  if (r >= 0) return r;
  static const char *const kAlias[][2] = {{"kHz", "kilohertz"}, {"khz", "kilohertz"}, {"KHz", "kilohertz"}, {"MHz", "megahertz"},
    {"mhz", "megahertz"}, {"Hz", "hertz"}, {"enum", "Enum"}, {"bool", "Bool"}, {"number", "Number"}, {"percent", "Percent"}};
  for (auto &a : kAlias) if (!strcmp(u, a[0])) { r = (long)look(a[1]); if (r >= 0) return r; }
  std::string v(u);
  for (char &c : v) c = (char)tolower((unsigned char)c);
  r = (long)look(v.c_str()); if (r >= 0) return r;
  v[0] = (char)toupper((unsigned char)v[0]);
  r = (long)look(v.c_str()); if (r >= 0) return r;
  dh8::log("native: unit '%s' unknown to the simulator - reads / writes in it give 0", u);
  return r;
}
#ifdef DH8_MSFS2020
static std::vector<std::string> g_aname, g_uname, g_ename;
static int intern(std::vector<std::string> &v, const char *s) {
  for (size_t i = 0; i < v.size(); i++) if (v[i] == s) return (int)i;
  v.push_back(s); return (int)v.size() - 1;
}
struct AV { ENUM var = -1; ENUM unit = -1; };
static std::vector<AV> g_av;       // index = avar id
static std::vector<ENUM> g_uenum;  // index = unit id
int lvar_id(const char *name) { return (int)register_named_variable(name); }
double lvar_get(int id) { return id >= 0 ? get_named_variable_value((ID)id) : 0; }
void lvar_set(int id, double v) { if (id >= 0) set_named_variable_value((ID)id, v); }
int avar_id(const char *name) {
  int i = intern(g_aname, name);
  if ((int)g_av.size() <= i) g_av.resize(i + 1);
  g_av[i].var = get_aircraft_var_enum(name);
  return i;
}
int unit_id(const char *unit) {
  int i = intern(g_uname, unit ? unit : "number");
  if ((int)g_uenum.size() <= i) g_uenum.resize(i + 1, -1);
  g_uenum[i] = (ENUM)unit_lookup(g_uname[i].c_str(), [](const char *n) { return get_units_enum(n); });
  return i;
}
double avar_get(int id, int unit, int index) {
  if (id < 0 || id >= (int)g_av.size() || unit < 0 || unit >= (int)g_uenum.size()) return 0;
  if (g_av[id].var >= 0) return aircraft_varget(g_av[id].var, g_uenum[unit], (SINT32)index);
  char c[200]; snprintf(c, sizeof c, index ? "(A:%s:%d, %s)" : "(A:%s, %s)", g_aname[id].c_str(), index, g_uname[unit].c_str());
  if (!index) snprintf(c, sizeof c, "(A:%s, %s)", g_aname[id].c_str(), g_uname[unit].c_str());
  FLOAT64 f = 0; execute_calculator_code(c, &f, nullptr, nullptr); return f;
}
void avar_set(int id, int unit, int index, double v) {
  if (id < 0 || id >= (int)g_aname.size() || unit < 0 || unit >= (int)g_uname.size()) return;
  char c[220];
  if (index) snprintf(c, sizeof c, "%.10g (>A:%s:%d, %s)", v, g_aname[id].c_str(), index, g_uname[unit].c_str());
  else snprintf(c, sizeof c, "%.10g (>A:%s, %s)", v, g_aname[id].c_str(), g_uname[unit].c_str());
  FLOAT64 f = 0; execute_calculator_code(c, &f, nullptr, nullptr);
}
#else
static FsUnitId g_num = -1;
static FsUnitId num() { if (g_num < 0) g_num = fsVarsGetUnitId("number"); return g_num; }
int lvar_id(const char *name) { return (int)fsVarsRegisterLVar(name); }
double lvar_get(int id) { double v = 0; if (id >= 0) fsVarsLVarGet((FsLVarId)id, num(), &v); return v; }
void lvar_set(int id, double v) { if (id >= 0) fsVarsLVarSet((FsLVarId)id, num(), v); }
int avar_id(const char *name) { return (int)fsVarsGetAVarId(name); }
int unit_id(const char *unit) { return unit ? (int)unit_lookup(unit, [](const char *n) { return fsVarsGetUnitId(n); }) : (int)num(); }
static FsVarParamArray params(int index, FsVarParamVariant &p) {
  p.type = FsVarParamTypeInteger;
  p.intValue = (unsigned)index;
  FsVarParamArray a;
  a.size = index ? 1 : 0;
  a.array = index ? &p : nullptr;
  return a;
}
double avar_get(int id, int unit, int index) {
  double v = 0;
  if (id < 0) return 0;
  FsVarParamVariant p;
  const FsVarError e = fsVarsAVarGet((FsAVarId)id, (FsUnitId)unit, params(index, p), &v);
  if (e != 0) {
    static int n = 0;
    if (n < 12) { ++n; dh8::log("native: A:var read rejected (id %d unit %d index %d, error %u)", id, unit, index, (unsigned)e); }
  }
  return v;
}
void avar_set(int id, int unit, int index, double v) {
  if (id < 0) return;
  FsVarParamVariant p;
  fsVarsAVarSet((FsAVarId)id, (FsUnitId)unit, params(index, p), v);
}
#endif
void calc(const char *code) {
#ifdef _MSFS_WASM
  if (dh8::wsc::calc_intercept(code)) return;   // watched key event: sent below the masking group (msfs_sc.cpp)
#endif
  FLOAT64 f = 0; SINT32 i = 0; PCSTRINGZ s = nullptr; execute_calculator_code(code, &f, &i, &s); }
const char *calc_str(const char *code) { FLOAT64 f = 0; SINT32 i = 0; PCSTRINGZ s = nullptr; execute_calculator_code(code, &f, &i, &s); return s ? s : ""; }
#ifdef _MSFS_WASM
static FILE *g_logf = nullptr, *g_crf = nullptr;
static std::string g_prelog;
static const int CR_N = 64, CR_W = 128, CR_HDR = 128;
static unsigned g_crseq = 0;
static void copy_file(const char *from, const char *to) {
  FILE *i = fopen(from, "rb");
  if (!i) return;
  FILE *o = fopen(to, "wb");
  if (o) { char b[4096]; size_t n; while ((n = fread(b, 1, sizeof b, i)) > 0) fwrite(b, 1, n, o); fclose(o); }
  fclose(i);
}
bool flag(const char *name) {
#ifdef _MSFS_WASM
  static std::string fl; static bool rd = false;
  if (!rd) {
    rd = true;
    FILE *f = fopen("\\work\\native_flags.txt", "rb");
    const bool got = f != nullptr;
    if (f) { char b[512]; size_t n = fread(b, 1, sizeof b - 1, f); b[n] = 0; fl = b; fclose(f); }
    dh8::log("native: bisect flags file %s: '%s'", got ? "read" : "absent", fl.c_str());
  }
  return fl.find(name) != std::string::npos;
#else
  (void)name; return false;
#endif
}
void diag_start() {
  if (g_logf) return;
  copy_file("\\work\\native_log.txt", "\\work\\native_log_prev.txt");
  copy_file("\\work\\native_crumb.txt", "\\work\\native_crumb_prev.txt");
  g_logf = fopen("\\work\\native_log.txt", "wb");
  if (g_logf) { fwrite(g_prelog.data(), 1, g_prelog.size(), g_logf); fflush(g_logf); }
  std::string().swap(g_prelog);
  g_crf = fopen("\\work\\native_crumb.txt", "wb");
  if (g_crf) {
    char h[CR_HDR + 1];
    snprintf(h, sizeof h, "%-*s", CR_HDR - 1, "DH8N crash trail: ring of the last 64 steps, sort by the first column (sequence)");
    h[CR_HDR - 1] = '\n';
    fwrite(h, 1, CR_HDR, g_crf);
    std::string blank(CR_W - 1, ' '); blank += '\n';
    for (int i = 0; i < CR_N; i++) fwrite(blank.data(), 1, CR_W, g_crf);
    fflush(g_crf);
  }
}
#endif
#ifdef DH8_BRIDGE
}  // namespace plat
namespace bridge { void host_log(const char *tag, const char *msg); void host_crumb(const char *msg); }
namespace plat {
#endif
void logmsg(const char *msg) {
#ifdef DH8_BRIDGE
  dh8::bridge::host_log("DH8N", msg);                 // exe: console + systems.log, timestamped (host_main.cpp)
  return;
#endif
  fprintf(stderr, "[DH8N] %s\n", msg);
#ifdef _MSFS_WASM
  if (g_logf) { fprintf(g_logf, "%9.3f %s\n", dh8::run_time(), msg); fflush(g_logf); }
  else if (g_prelog.size() < 65536) { g_prelog += msg; g_prelog += '\n'; }
#endif
}
bool crumbs_on() {
#if defined(DH8_BRIDGE)
  return true;                                          // exe: in-memory ring, written to the log on a crash
#elif defined(_MSFS_WASM)
  static const bool off = flag("nocrumb");
  return g_crf != nullptr && !off;
#else
  return false;
#endif
}
void crumbmsg(const char *msg) {
#ifdef DH8_BRIDGE
  dh8::bridge::host_crumb(msg);
  return;
#endif
#ifdef _MSFS_WASM
  if (!g_crf) return;
  char line[CR_W + 1];
  unsigned seq = ++g_crseq;
  int n = snprintf(line, sizeof line, "%08u %9.3f %s", seq, dh8::run_time(), msg);
  if (n < 0) n = 0;
  if (n > CR_W - 1) n = CR_W - 1;
  memset(line + n, ' ', CR_W - 1 - n);
  line[CR_W - 1] = '\n';
  fseek(g_crf, CR_HDR + (long)((seq - 1) % CR_N) * CR_W, SEEK_SET);
  fwrite(line, 1, CR_W, g_crf);
  fflush(g_crf);
#else
  (void)msg;
#endif
}
#ifdef DH8_MSFS2020
int evar_id(const char *name) { return intern(g_ename, name); }
double evar_get(int id, int unit) {
  if (id < 0 || id >= (int)g_ename.size() || unit < 0 || unit >= (int)g_uname.size()) return 0;
  char c[200]; snprintf(c, sizeof c, "(E:%s, %s)", g_ename[id].c_str(), g_uname[unit].c_str());
  FLOAT64 f = 0; execute_calculator_code(c, &f, nullptr, nullptr); return f;
}
double camera_state() {
  static ENUM cam = -2, en = -1;
  if (cam == -2) { cam = get_aircraft_var_enum("CAMERA STATE"); en = get_units_enum("Enum"); }
  return cam >= 0 ? aircraft_varget(cam, en, 0) : 0;
}
#else
int evar_id(const char *name) { return (int)fsVarsGetEVarId(name); }
double evar_get(int id, int unit) { double v = 0; if (id >= 0) fsVarsEVarGet((FsEVarId)id, (FsUnitId)unit, &v); return v; }
double camera_state() {
  static FsAVarId cam = -2; static FsUnitId en = -1;
  if (cam == -2) { cam = fsVarsGetAVarId("CAMERA STATE"); en = fsVarsGetUnitId("Enum"); }
  double cs = 0;
  if (cam >= 0) { FsVarParamArray none; none.size = 0; none.array = nullptr; fsVarsAVarGet(cam, en, none, &cs); }
  return cs;
}
#endif
}  // namespace plat
}  // namespace dh8

// ---- gauges (names unchanged: panel.cfg only swaps wasm_module=) ---------------------------------------------------
namespace {
int g_fly = 0;
bool g_booted = false;
int g_busy = 0;
int g_hold_fr = 0, g_hold_n = 0;
void prehold(double cs) {
#ifdef DH8_MSFS2020
  const bool flying = cs >= 2 && cs <= 10;
#else
  const bool flying = cs >= 2 && cs <= 8;
#endif
  if (flying || ++g_hold_fr < 60) return;
  g_hold_fr = 0;
#ifdef _MSFS_WASM
  static const bool off = dh8::plat::flag("nohold");
  if (off) return;
#endif
  static int gnd = -2, gsv = -1, park = -1, ub = -1, ukt = -1;
  if (gnd == -2) {
    gnd = dh8::plat::avar_id("SIM ON GROUND"); gsv = dh8::plat::avar_id("GROUND VELOCITY"); park = dh8::plat::avar_id("BRAKE PARKING POSITION");
    ub = dh8::plat::unit_id("bool"); ukt = dh8::plat::unit_id("knots");
  }
  if (gnd < 0 || gsv < 0 || park < 0) return;
  const double g = dh8::plat::avar_get(gnd, ub, 0), v = dh8::plat::avar_get(gsv, ukt, 0), p = dh8::plat::avar_get(park, ub, 0);
  if (g > 0.5 && v < 30 && p < 0.5) {
    dh8::plat::calc("1 (>K:PARKING_BRAKE_SET)");
    if (++g_hold_n <= 20) dh8::log("native: pre-boot ground hold - parking brake set (camera state %.0f, GS %.1f kt)", cs, v);
  }
}
#ifdef _MSFS_WASM
int perf_off() { static int l = -1; if (l < 0) l = dh8::plat::lvar_id("DH8D_PERF_OFF"); return (int)dh8::plat::lvar_get(l); }
#endif
void tick(float dt) {
  if (g_busy) return;          // never re-enter (draw / update overlap)
  g_busy = 1;
  if (!g_booted) {
    double cs = dh8::plat::camera_state();
    prehold(cs);
    g_fly = (cs >= 2 && cs <= 10) ? g_fly + 1 : 0;
    if (g_fly >= 90) {
#ifdef _MSFS_WASM
      dh8::plat::diag_start();
#endif
      dh8::crumb("boot begin"); dh8::core_boot(); g_booted = true; dh8::crumb("boot end");
#if defined(_MSFS_WASM) || defined(DH8_BRIDGE)
      dh8::plat::io_init();
#endif
 dh8::log("native: boot (camera state %.0f)", cs);
      if (g_hold_n) dh8::log("native: pre-boot ground hold set the parking brake %d time(s) before boot", g_hold_n); }
  } else {
#if defined(_MSFS_WASM) || defined(DH8_BRIDGE)
    dh8::plat::io_poll();
#endif
    static unsigned fr = 0;
    if (++fr <= 600 || fr % 60 == 0) dh8::crumb("update %u begin", fr);
#ifdef _MSFS_WASM
    if (!(perf_off() & 8))
#endif
    dh8::core_frame(dt);
    if (fr <= 600) dh8::crumb("update %u end", fr);
  }
  int lv = dh8::plat::lvar_id("DH8N_STATE");
  dh8::plat::lvar_set(lv, g_booted ? 2 : 1);
  g_busy = 0;
}
}  // namespace

namespace {
const int GAUGE_N = 4;
bool g_gfx_init[GAUGE_N];
void gfx_draw(int g, FsContext c, sGaugeDrawData *d) {
  const dh8::GfxHooks *h = dh8::gfx_hooks();
  if (!h || !g_booted || g_busy) return;
#ifdef _MSFS_WASM
  static const bool nodraw = dh8::plat::flag("nodraw");
  if (nodraw || perf_off() & (1 << g)) return;
#endif
  g_busy = 1;
  if (!g_gfx_init[g]) { g_gfx_init[g] = true; dh8::log("gauge %d: gfx init (ctx %llu)", g, (unsigned long long)c); if (h->init) h->init(g, (dh8::GfxCtx)c); }
  static unsigned dn[GAUGE_N];
  bool cr = ++dn[g] <= 600 || dn[g] % 60 == 0;
  if (cr) dh8::crumb("draw%d %u begin %dx%d", g, dn[g], d ? d->winWidth : 0, d ? d->winHeight : 0);
  if (h->draw) h->draw(g, (dh8::GfxCtx)c, d);
  if (cr) dh8::crumb("draw%d %u end", g, dn[g]);
  g_busy = 0;
}
void gfx_kill(int g, FsContext c) {
  const dh8::GfxHooks *h = dh8::gfx_hooks();
  dh8::log("gauge %d: kill (gfx %s)", g, g_gfx_init[g] ? "live" : "none"); dh8::crumb("gauge %d kill", g);
  if (h && g_gfx_init[g]) { g_gfx_init[g] = false; if (h->kill) h->kill(g, (dh8::GfxCtx)c); }
}
void gfx_mouse(int g, FsContext c, float x, float y, unsigned f) {
  const dh8::GfxHooks *h = dh8::gfx_hooks();
  if (h && h->mouse && g_booted && !g_busy) h->mouse(g, (dh8::GfxCtx)c, x, y, f);
}
}  // namespace

extern "C" {
MSFS_CALLBACK bool dh8d_panel_gauge_init(FsContext, sGaugeInstallData *) { dh8::log("gauge 0: init"); dh8::crumb("gauge 0 init"); return true; }
MSFS_CALLBACK bool dh8d_panel_gauge_update(FsContext, float dt) {
#ifdef _MSFS_WASM
  if (dh8::wsc::paused()) dt = 0;   // as the exe: a paused sim runs the systems with dt 0
#endif
  tick(dt);
  return true;
}
MSFS_CALLBACK bool dh8d_panel_gauge_draw(FsContext c, sGaugeDrawData *d) { gfx_draw(0, c, d); return true; }
MSFS_CALLBACK bool dh8d_panel_gauge_kill(FsContext c) { gfx_kill(0, c); return true; }
#ifndef DH8_MSFS2020
MSFS_CALLBACK void dh8d_panel_mouse_callback(FsContext c, float x, float y, unsigned int f) { gfx_mouse(0, c, x, y, f); }
#endif
MSFS_CALLBACK bool dh8d_efb_gauge_init(FsContext, sGaugeInstallData *) { dh8::log("gauge 1: init"); dh8::crumb("gauge 1 init"); return true; }
MSFS_CALLBACK bool dh8d_efb_gauge_update(FsContext, float) { return true; }
MSFS_CALLBACK bool dh8d_efb_gauge_draw(FsContext c, sGaugeDrawData *d) { gfx_draw(1, c, d); return true; }
MSFS_CALLBACK bool dh8d_efb_gauge_kill(FsContext c) { gfx_kill(1, c); return true; }
#ifndef DH8_MSFS2020
MSFS_CALLBACK void dh8d_efb_mouse_callback(FsContext c, float x, float y, unsigned int f) { gfx_mouse(1, c, x, y, f); }
#endif
MSFS_CALLBACK bool dh8d_reg_gauge_init(FsContext, sGaugeInstallData *) { dh8::log("gauge 2: init"); dh8::crumb("gauge 2 init"); return true; }
MSFS_CALLBACK bool dh8d_reg_gauge_update(FsContext, float) { return true; }
MSFS_CALLBACK bool dh8d_reg_gauge_draw(FsContext c, sGaugeDrawData *d) { gfx_draw(2, c, d); return true; }
MSFS_CALLBACK bool dh8d_reg_gauge_kill(FsContext c) { gfx_kill(2, c); return true; }
MSFS_CALLBACK bool dh8d_cover_gauge_init(FsContext, sGaugeInstallData *) { dh8::log("gauge 3: init"); dh8::crumb("gauge 3 init"); return true; }
MSFS_CALLBACK bool dh8d_cover_gauge_update(FsContext, float) { return true; }
MSFS_CALLBACK bool dh8d_cover_gauge_draw(FsContext c, sGaugeDrawData *d) { gfx_draw(3, c, d); return true; }
MSFS_CALLBACK bool dh8d_cover_gauge_kill(FsContext c) { gfx_kill(3, c); return true; }
#ifdef DH8_MSFS2020
static FsContext g_ctx2020[GAUGE_N];
static float dt2020() {
  static int e = -1, u = -1; static double last = -1;
  if (e < 0) { e = dh8::plat::evar_id("SIMULATION TIME"); u = dh8::plat::unit_id("seconds"); }
  double t = dh8::plat::evar_get(e, u), d = last < 0 ? 0 : t - last;
  last = t;
  return (float)(d < 0 ? 0 : d > 1 ? 1 : d);
}
static bool gauge2020(int g, FsContext c, int service, void *data) {
  g_ctx2020[g] = c;
  switch (service) {
  case PANEL_SERVICE_PRE_INSTALL: return g == 3 ? dh8d_cover_gauge_init(c, (sGaugeInstallData *)data) : g == 2 ? dh8d_reg_gauge_init(c, (sGaugeInstallData *)data) : g ? dh8d_efb_gauge_init(c, (sGaugeInstallData *)data) : dh8d_panel_gauge_init(c, (sGaugeInstallData *)data);
  case PANEL_SERVICE_PRE_UPDATE: if (!g) tick(dt2020()); return true;
  case PANEL_SERVICE_PRE_DRAW: gfx_draw(g, c, (sGaugeDrawData *)data); return true;
  case PANEL_SERVICE_PRE_KILL: gfx_kill(g, c); return true;
  }
  return false;
}
MSFS_CALLBACK bool dh8d_panel_gauge_callback(FsContext c, int service, void *data) { return gauge2020(0, c, service, data); }
MSFS_CALLBACK bool dh8d_efb_gauge_callback(FsContext c, int service, void *data) { return gauge2020(1, c, service, data); }
MSFS_CALLBACK bool dh8d_reg_gauge_callback(FsContext c, int service, void *data) { return gauge2020(2, c, service, data); }
MSFS_CALLBACK bool dh8d_cover_gauge_callback(FsContext c, int service, void *data) { return gauge2020(3, c, service, data); }
MSFS_CALLBACK void dh8d_panel_mouse_callback(float x, float y, unsigned int f) { gfx_mouse(0, g_ctx2020[0], x, y, f); }
MSFS_CALLBACK void dh8d_efb_mouse_callback(float x, float y, unsigned int f) { gfx_mouse(1, g_ctx2020[1], x, y, f); }
#endif
#if defined(_MSFS_WASM) && !defined(DH8_MSFS2020)
// MSFS 2024 mouse handlers (SDK update-callbacks): exporting these makes the sim ignore the legacy XXX_mouse_callback,
// whose MSFS signature is (float, float, unsigned) WITHOUT a context - ours above took a ctx first (exe emulation only).
static void gauge_mouse(int g, FsContext c, float x, float y, int f) {
  static const bool off = dh8::plat::flag("nogaugemouse");
  static int n = 0;
  if (!(f & (1 << 22)) && ++n <= 60) dh8::log("mouse: gauge %d flags 0x%x at %.0f,%.0f%s", g, (unsigned)f, x, y, off ? " (ignored: nogaugemouse)" : "");   // moves (bit 22) not logged
  if (!off) gfx_mouse(g, c, x, y, (unsigned)f);
}
MSFS_CALLBACK void dh8d_panel_gauge_mouse_handler(FsContext c, float x, float y, int f) { gauge_mouse(0, c, x, y, f); }
MSFS_CALLBACK void dh8d_efb_gauge_mouse_handler(FsContext c, float x, float y, int f) { gauge_mouse(1, c, x, y, f); }
#endif
}
