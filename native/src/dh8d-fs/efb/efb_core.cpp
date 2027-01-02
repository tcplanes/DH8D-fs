#include <cmath>
#include <cstdarg>
#include <cstdlib>
#include <cstring>
#include "efb.h"
#include "../clcal.h"
#include "../thrcal.h"
#include "../cabin.h"
#include "../../core/core_int.h"
#include "../../sys/misc/work_file.h"
#include "../../sys/avx/fms_ctx.h"

namespace dh8d {
extern int g_fms_apu;   // apu.cpp
namespace efb {

static const Settings kSetDefaults = {"", 0, -1, 0, 1.0, 84, 13, 0, 2, 0, {0, 0}, 1, 5, 2, 1.0, 1.0, 1.0, 0, 0};
Settings SET = kSetDefaults;
void settings_defaults() {
  SET = kSetDefaults;
  static const int kTask[] = {P_SET, P_THR, P_FAIL, P_SYS, P_CALC, P_GROUND, P_SB, P_LOAD, P_PERF, P_KNEE, P_CLIST, P_CHARTS, 0};
  for (int i = 0; i < TASK_SLOT_N; i++) SET.task_slot[i] = kTask[i];
  thr::defaults(); clv::defaults();
}
void sb_publish() { dh8::avx::fms::sb_set_efb_id(SET.sb_id); }
int PAGE = P_HOME;
bool SCREEN_ON = true;

const char *page_title(int p) {
  static const char *const T[P_COUNT] = {"Home", "Route & OFP", "Briefing (OFP)", "Load and Balance", "Take-off and Landing Speeds",
                                         "Ground Services & Panel States", "Aircraft state", "Failures & Maintenance", "Settings",
                                         "System study", "Calculations", "Kneeboard", "Charts", "Throttle calibration", "Checklist"};
  return p >= 0 && p < P_COUNT ? T[p] : "";
}
void go(int p) { if (p > P_HOME && p < P_COUNT) win_open(p); }   // an app = a window of the shell (P_OFP / P_STATES: their tab)

// ---- L:vars by name (id cached per distinct name pointer) ---------------------------------------------------------------
int lvid(const char *name) {
  static const char *keys[256]; static int ids[256]; static int n = 0;
  for (int i = 0; i < n; i++) if (keys[i] == name) return ids[i];
  int id = dh8::lvar_id(name);
  if (n < 256) { keys[n] = name; ids[n] = id; n++; }
  return id;
}
double lget(const char *name) { int id = lvid(name); return id >= 0 ? dh8::lvar_get(id) : 0; }
void lset(const char *name, double v) { int id = lvid(name); if (id >= 0) dh8::lvar_set(id, v); }

static AV a_gnd{"SIM ON GROUND", "bool", 0}, a_gs{"GROUND VELOCITY", "knots", 0};
bool stopped_on_ground() { return a_gnd.get() > 0.5 && a_gs.get() < 2; }
double utc_sec() { return dh8::sim("sim/time/zulu_time_sec"); }

// ---- units ---------------------------------------------------------------------------------------------------------------
double wdisp(double kg) { return SET.units_lb ? kg / 0.45359237 : kg; }
const char *wunit() { return SET.units_lb ? "lb" : "kg"; }
const char *wfmt(double kg) {
  static char buf[8][32]; static int k = 0;
  char *o = buf[k++ & 7];
  if (std::isnan(kg)) { std::snprintf(o, 32, "---"); return o; }
  long v = std::lround(wdisp(kg));
  char t[24]; std::snprintf(t, sizeof t, "%ld", v < 0 ? -v : v);
  int len = (int)std::strlen(t), j = 0;
  if (v < 0) o[j++] = '-';
  for (int i = 0; i < len; i++) { o[j++] = t[i]; int left = len - 1 - i; if (left > 0 && left % 3 == 0) o[j++] = ','; }
  std::snprintf(o + j, 32 - j, " %s", wunit());
  return o;
}

// ---- toasts (drawn by efb_ui.cpp) ---------------------------------------------------------------------------------------
struct Toast { char msg[160]; int kind; double t; };
Toast TOASTS[3];
int TOAST_N = 0;
static Toast g_toast_last;
static bool g_toast_any = false;
void toast(ToastKind k, const char *fmt, ...) {
  if (TOAST_N == 3) { TOASTS[0] = TOASTS[1]; TOASTS[1] = TOASTS[2]; TOAST_N = 2; }
  Toast &t = TOASTS[TOAST_N++];
  va_list a; va_start(a, fmt); std::vsnprintf(t.msg, sizeof t.msg, fmt, a); va_end(a);
  t.kind = k; t.t = now();
  dh8::log("efb: %s", t.msg);
  g_toast_last = t; g_toast_any = true;
}
static bool wd(char c) { return c >= '0' && c <= '9'; }
static int wnum_start(const char *s, int e) {   // start of the number ending at e (digits, '.', 3-digit groups after a space)
  int b = e;
  while (b > 0 && (wd(s[b - 1]) || s[b - 1] == '.')) b--;
  for (;;) {
    int g = b; while (wd(s[g])) g++;
    if (g - b != 3 || b < 2 || s[b - 1] != ' ' || !wd(s[b - 2])) break;
    int b2 = b - 1; while (b2 > 0 && wd(s[b2 - 1])) b2--;
    if (b - 1 - b2 > 3 || (b2 > 0 && (s[b2 - 1] == '.' || s[b2 - 1] == ','))) break;
    b = b2;
  }
  return b;
}
const char *wtx(const char *s) {
  if (!s || !SET.units_lb || !std::strstr(s, " kg")) return s;
  static char bufs[4][320];
  static int bi = 0;
  char *o = bufs[bi = (bi + 1) & 3];
  const int n = (int)std::strlen(s);
  int sb[16], se[16], ns = 0, kp[8], nk = 0;
  for (int p = 1; p + 2 < n + 1 && nk < 8; p++) {
    if (s[p] != ' ' || s[p + 1] != 'k' || s[p + 2] != 'g' || !wd(s[p - 1])) continue;
    const char a = s[p + 3];
    if ((a >= 'a' && a <= 'z') || (a >= 'A' && a <= 'Z') || a == '/') continue;
    kp[nk++] = p + 1;
    for (int e = p; ns < 16;) {
      const int b = wnum_start(s, e);
      sb[ns] = b; se[ns] = e; ns++;
      if (b >= 4 && s[b - 1] == ' ' && s[b - 2] == '/' && s[b - 3] == ' ' && wd(s[b - 4])) e = b - 3; else break;
    }
  }
  if (!nk) return s;
  int w = 0;
  for (int i = 0; i < n && w < 300;) {
    int sp = -1;
    for (int k = 0; k < ns; k++) if (sb[k] == i) { sp = k; break; }
    if (sp >= 0) {
      char num[32]; int m = 0; bool grp = false;
      for (int j = sb[sp]; j < se[sp] && m < 31; j++) { if (s[j] == ' ') grp = true; else num[m++] = s[j]; }
      num[m] = 0;
      const double kg = std::atof(num), lb = kg * 2.20462262;
      char t[32];
      if (lb < 10 && std::strchr(num, '.')) std::snprintf(t, sizeof t, "%.1f", lb);
      else {
        const long v = std::lround(lb);
        if (grp && v >= 1000) std::snprintf(t, sizeof t, "%ld %03ld", v / 1000, v % 1000); else std::snprintf(t, sizeof t, "%ld", v);
      }
      for (const char *q = t; *q && w < 300; q++) o[w++] = *q;
      i = se[sp];
      continue;
    }
    bool kgat = false;
    for (int k = 0; k < nk; k++) if (kp[k] == i) kgat = true;
    if (kgat) { o[w++] = 'l'; o[w++] = 'b'; i += 2; continue; }
    o[w++] = s[i++];
  }
  o[w] = 0;
  return o;
}

bool toast_recall() {
  if (!g_toast_any) return false;
  if (TOAST_N == 3) { TOASTS[0] = TOASTS[1]; TOASTS[1] = TOASTS[2]; TOAST_N = 2; }
  TOASTS[TOAST_N] = g_toast_last; TOASTS[TOAST_N].t = now(); TOAST_N++;
  dh8::log("efb: (again) %s", g_toast_last.msg);
  return true;
}
void toasts_expire() {
  while (TOAST_N > 0 && now() - TOASTS[0].t > 5) { for (int i = 1; i < TOAST_N; i++) TOASTS[i - 1] = TOASTS[i]; TOAST_N--; }
}

// ---- settings file --------------------------------------------------------------------------------------------------------
static const char *kCfg = "dh8d_efb.cfg";
int settings_text(char *b, int n) {
  const int k = std::snprintf(b, n, "sb_id=%s\nunits_lb=%d\nload_state=%d\ndark=%d\nbright=%.2f\npax_kg=%d\nbag_kg=%d\nrnd_fail=%d\nwt_var=%d\nbaro_in=%d\n"
                       "yoke_hide1=%d\nyoke_hide2=%d\nbright_auto=%d\nwall=%d\naccent=%d\nvol_all=%.2f\nvol_eng=%.2f\nvol_env=%.2f\n"
                       "sync_baro=%d\nsync_lights=%d\nrnd_excl=%d\nrnd_multi=%d\nfail_instr=%d\nfail_escal=%d\nfd_single=%d\nbright_sel=%d\nsteep=%d\nplate=%d\nhood_placard=%d\nspd_card=%d\nsync_mins=%d\nyoke_wear=%d\ncab_always=%d\ncab_enable=%d\ncab_cover=%d\ncab_pack=%s\nmtop=%d\ncharts_night=%d\nsb_hide=%d\n",
                       SET.sb_id, SET.units_lb, SET.def_state, SET.dark, SET.bright, SET.pax_kg, SET.bag_kg, SET.rnd_fail, SET.wt_var, SET.baro_in,
                       SET.yoke_hide[0], SET.yoke_hide[1], SET.bright_auto, SET.wallpaper, SET.accent, SET.vol_all, SET.vol_eng, SET.vol_env,
                       SET.sync_baro, SET.sync_lights, SET.rnd_excl, SET.rnd_multi, SET.fail_instr, SET.fail_escal, SET.fd_single, SET.bright_auto, SET.steep, SET.plate, SET.spd_hide ? 0 : 1, SET.card_hide ? 0 : 1, SET.sync_mins, SET.yoke_wear, SET.cab_always, SET.cab_enable, SET.cab_cover, SET.cab_pack, SET.mtop, SET.charts_night, SET.sb_hide);
  if (k < 0 || k >= n) return k;
  const int p = k + std::snprintf(b + k, n - k, "fp_src=%d\n", SET.fp_src);
  if (p >= n) return p;
  const int m = p + std::snprintf(b + p, n - p, "ext_halogen=%d\npos_lts=%d\ngnd_stby=%d\ncab_warm=%d\ncab_acc_lvl=%.2f\ncab_mus_auto=%d\ncab_music=%d\ncab_mus_vol=%.2f\nnws_yaw=%d\nyoke_clip=%d\nyoke_hub=%d\nfms_apu=%d\ncovers=%d\ntab_hide=%d\ntab_up=%d\ncab_accent=%s\n", SET.ext_hal, SET.pos_sec, SET.gnd_stby,
                                  SET.cab_warm, SET.cab_acc_lvl, SET.cab_mus_auto, SET.cab_mus, SET.cab_mus_vol, SET.nws_yaw, SET.clip_hide ? 0 : 1, SET.hub_blk, SET.fms_apu, SET.covers, SET.tab_hide, SET.tab_up, SET.cab_accent);
  if (m >= n) return m;
  const int q = m + thr::cfg_text(b + m, n - m);
  if (q < 0 || q >= n) return q;
  int r = q + clv::cfg_text(b + q, n - q);
  for (int i = 0; i < TASK_SLOT_N && r > 0 && r < n; i++) r += std::snprintf(b + r, n - r, "task%d=%d\n", i + 1, SET.task_slot[i]);
  if (r > 0 && r < n) r += std::snprintf(b + r, n - r, "chk_prov=%s\n", SET.chk_prov);
  return r;
}
void save_settings() {
  char b[3072];
  const int k = settings_text(b, sizeof b);
  sb_publish();   // also when the file cannot be written
  FILE *f = dh8::misc::open_work_file(kCfg, "wb");
  if (!f) return;
  if (k > 0) std::fwrite(b, 1, k < (int)sizeof b ? k : (int)sizeof b - 1, f);
  std::fclose(f);
}
static char *trim_ws(char *s) {
  while (*s == ' ' || *s == '\t') s++;
  char *z = s + std::strlen(s);
  while (z > s && (z[-1] == ' ' || z[-1] == '\t' || z[-1] == '\r' || z[-1] == '\n')) *--z = 0;
  return s;
}
int settings_line(char *l) {
  if ((unsigned char)l[0] == 0xEF && (unsigned char)l[1] == 0xBB && (unsigned char)l[2] == 0xBF) l += 3;
  char *e = std::strchr(l, '=');
  if (!e) return 0;
  *e++ = 0;
  l = trim_ws(l);
  e = trim_ws(e);
  for (char *p = l; *p; p++) if (*p >= 'A' && *p <= 'Z') *p = (char)(*p + 32);
  int r = 1;
  {
    if (!std::strcmp(l, "sb_id")) { std::snprintf(SET.sb_id, sizeof SET.sb_id, "%s", e); r = 2; }
    else if (!std::strcmp(l, "units_lb")) SET.units_lb = std::atoi(e) ? 1 : 0;
    else if (!std::strcmp(l, "load_state")) { const int v = std::atoi(e); SET.def_state = v >= LOAD_SLOT && v < LOAD_SLOT + SLOT_N ? v : (int)clamp(v, -1, 2); }
    else if (!std::strcmp(l, "def_state")) { const int v = clamp(std::atoi(e), 0, 2); SET.def_state = v > 0 ? v : -1; }   // older file
    else if (!std::strcmp(l, "dark")) SET.dark = std::atoi(e) ? 1 : 0;
    else if (!std::strcmp(l, "bright")) SET.bright = clamp(std::atof(e), 0.05, 1);
    else if (!std::strcmp(l, "pax_kg")) SET.pax_kg = clamp(std::atoi(e), 60, 110);
    else if (!std::strcmp(l, "bag_kg")) SET.bag_kg = clamp(std::atoi(e), 0, 30);
    else if (!std::strcmp(l, "rnd_fail")) SET.rnd_fail = clamp(std::atoi(e), 0, 3);
    else if (!std::strcmp(l, "wt_var")) SET.wt_var = clamp(std::atoi(e), 0, kWtVarN - 1);
    else if (!std::strcmp(l, "baro_in")) SET.baro_in = std::atoi(e) ? 1 : 0;
    else if (!std::strcmp(l, "yoke_hide1")) SET.yoke_hide[0] = std::atoi(e) ? 1 : 0;
    else if (!std::strcmp(l, "yoke_hide2")) SET.yoke_hide[1] = std::atoi(e) ? 1 : 0;
    else if (!std::strcmp(l, "bright_auto")) SET.bright_auto = std::atoi(e) || SET.bright >= 0.995 ? 1 : 0;
    else if (!std::strcmp(l, "bright_sel")) SET.bright_auto = std::atoi(e) ? 1 : 0;
    else if (!std::strcmp(l, "wall")) SET.wallpaper = clamp(std::atoi(e), 1, 5);
    else if (!std::strcmp(l, "wallpaper")) { const int w = clamp(std::atoi(e), 1, 4); SET.wallpaper = w == 1 ? 5 : w; }   // older file: 1 was the default, not a choice
    else if (!std::strcmp(l, "accent")) SET.accent = clamp(std::atoi(e), 1, 6);
    else if (!std::strcmp(l, "vol_all")) SET.vol_all = clamp(std::atof(e), 0, 1);
    else if (!std::strcmp(l, "vol_eng")) SET.vol_eng = clamp(std::atof(e), 0, 1);
    else if (!std::strcmp(l, "vol_env")) SET.vol_env = clamp(std::atof(e), 0, 1);
    else if (!std::strcmp(l, "sync_baro")) SET.sync_baro = clamp(std::atoi(e), 0, 2);
    else if (!std::strcmp(l, "sync_mins")) SET.sync_mins = clamp(std::atoi(e), 0, 2);
    else if (!std::strcmp(l, "sync_lights")) SET.sync_lights = clamp(std::atoi(e), 0, 2);
    else if (!std::strcmp(l, "fd_single")) SET.fd_single = std::atoi(e) ? 1 : 0;
    else if (!std::strcmp(l, "mtop")) SET.mtop = std::atoi(e) ? 1 : 0;
    else if (!std::strcmp(l, "fms_apu")) SET.fms_apu = std::atoi(e) ? 1 : 0;
    else if (!std::strcmp(l, "pos_lts")) SET.pos_sec = std::atoi(e) ? 1 : 0;
    else if (!std::strcmp(l, "nws_yaw")) SET.nws_yaw = std::atoi(e) ? 1 : 0;
    else if (!std::strcmp(l, "charts_src")) {}   // older file: Charts is LIDO only
    else if (!std::strcmp(l, "charts_night")) SET.charts_night = std::atoi(e) ? 1 : 0;
    else if (!std::strcmp(l, "sb_hide")) SET.sb_hide = std::atoi(e) ? 1 : 0;
    else if (!std::strcmp(l, "fp_src")) SET.fp_src = std::atoi(e) ? 1 : 0;
    else if (l[0] == 't' && l[1] == 'a' && l[2] == 's' && l[3] == 'k' && l[4] >= '1' && l[4] <= '9') {
      const int i = std::atoi(l + 4) - 1;
      if (i >= 0 && i < TASK_SLOT_N) {
        const int v = std::atoi(e);
        SET.task_slot[i] = (v == 0 || (v > P_HOME && v < P_COUNT && v != P_OFP && v != P_STATES)) ? v : 0;
      } else r = 0;
    }
    else if (!std::strcmp(l, "steep")) SET.steep = std::atoi(e) ? 1 : 0;
    else if (!std::strcmp(l, "plate")) { SET.plate = std::atoi(e); if (SET.plate < 0 || SET.plate > 2) SET.plate = 0; }
    else if (!std::strcmp(l, "hood_placard")) SET.spd_hide = std::atoi(e) ? 0 : 1;
    else if (!std::strcmp(l, "spd_placard")) {}   // older file: shown was the default there, not a choice
    else if (!std::strcmp(l, "spd_card")) SET.card_hide = std::atoi(e) ? 0 : 1;
    else if (!std::strcmp(l, "cab_enable")) SET.cab_enable = std::atoi(e) ? 1 : 0;
    else if (!std::strcmp(l, "cab_cover")) { const int v = std::atoi(e); SET.cab_cover = v < 0 || v > 10 ? 0 : v; }
    else if (!std::strcmp(l, "cab_pack")) std::snprintf(SET.cab_pack, sizeof SET.cab_pack, "%s", e);
    else if (!std::strcmp(l, "cab_always")) SET.cab_always = std::atoi(e) ? 1 : 0;
    else if (!std::strcmp(l, "ext_halogen") || !std::strcmp(l, "ldg_halogen")) SET.ext_hal = std::atoi(e) ? 1 : 0;      // ldg_halogen: files from before the two lamps shared one choice
    else if (!std::strcmp(l, "cab_warm")) SET.cab_warm = std::atoi(e) ? 1 : 0;
    else if (!std::strcmp(l, "cab_acc_lvl")) SET.cab_acc_lvl = clamp(std::atof(e), 0.1, 1);
    else if (!std::strcmp(l, "cab_mus_auto")) SET.cab_mus_auto = std::atoi(e) ? 1 : 0;
    else if (!std::strcmp(l, "cab_music")) { const int v = std::atoi(e); SET.cab_mus = v < 0 || v > cabaud::pieces() ? 1 : v; }
    else if (!std::strcmp(l, "cab_mus_vol")) SET.cab_mus_vol = clamp(std::atof(e), 0, 1);
    else if (!std::strcmp(l, "cab_accent")) std::snprintf(SET.cab_accent, sizeof SET.cab_accent, "%s", e);
    else if (!std::strcmp(l, "gnd_stby")) SET.gnd_stby = std::atoi(e) ? 1 : 0;
    else if (!std::strcmp(l, "tab_hide")) SET.tab_hide = std::atoi(e) ? 1 : 0;
    else if (!std::strcmp(l, "tab_up")) SET.tab_up = std::atoi(e) ? 1 : 0;
    else if (!std::strcmp(l, "yoke_clip")) SET.clip_hide = std::atoi(e) ? 0 : 1;
    else if (!std::strcmp(l, "covers")) SET.covers = std::atoi(e) ? 1 : 0;
    else if (!std::strcmp(l, "yoke_hub")) SET.hub_blk = std::atoi(e) ? 1 : 0;
    else if (!std::strcmp(l, "yoke_wear")) { const int v = std::atoi(e); SET.yoke_wear = v < 0 ? 0 : v > 2 ? 2 : v; }
    else if (!std::strcmp(l, "rnd_excl")) SET.rnd_excl = std::atoi(e) & 0xFFFF;
    else if (!std::strcmp(l, "rnd_multi")) SET.rnd_multi = std::atoi(e) ? 1 : 0;
    else if (!std::strcmp(l, "fail_instr")) SET.fail_instr = std::atoi(e) ? 1 : 0;
    else if (!std::strcmp(l, "fail_escal")) SET.fail_escal = std::atoi(e) ? 1 : 0;
    else if (thr::cfg_line(l, e)) {}   // thr_on, thr_link, thr1, thr2
    else if (clv::cfg_line(l, e)) {}   // cond_on, cond_link, cond1, cond2
    else if (!std::strcmp(l, "chk_prov")) std::snprintf(SET.chk_prov, sizeof SET.chk_prov, "%s", e);
    else r = 0;
  }
  return r;
}
// the dh8d_efb.cfg text (n bytes; t = nullptr: no file) -> SET, the SimBrief ID to the FMS, the load log lines (no ID in them).
// UTF-16 LE (Notepad "Unicode") is read as ASCII; lines longer than 255 characters are cut.
void settings_boot(const char *t, int n) {
  if (!t) {
    dh8::log("efb: no settings file (%s) - defaults", kCfg);
  } else {
    static char a[4096];
    if (n >= 2 && (unsigned char)t[0] == 0xFF && (unsigned char)t[1] == 0xFE) {
      int j = 0;
      for (int i = 2; i + 1 < n && j < (int)sizeof a - 1; i += 2) a[j++] = t[i + 1] ? '?' : t[i];
      t = a; n = j;
    }
    int known = 0, odd = 0, sb = 0, k = 0;
    char l[256];
    for (int i = 0; i <= n; i++) {
      const char c = i < n ? t[i] : '\n';
      if (c != '\n') { if (k < (int)sizeof l - 1) l[k++] = c; continue; }
      l[k] = 0;
      bool blank = true;
      for (int j = 0; j < k; j++) if ((unsigned char)l[j] > ' ') blank = false;
      k = 0;
      if (blank) continue;
      const int r = settings_line(l);
      if (r) known++; else odd++;
      if (r == 2) sb = SET.sb_id[0] ? 2 : 1;
    }
    char o[40] = "";
    if (odd) std::snprintf(o, sizeof o, ", %d line%s not understood", odd, odd > 1 ? "s" : "");
    dh8::log("efb: settings loaded (%d settings%s; SimBrief ID %s)", known, o, sb == 2 ? "set" : sb ? "empty" : "not in the file");
  }
  sb_publish();
  dh8::log("efb: DH8D EFB ready (%s)", SET.sb_id[0] ? "SimBrief ID set" : "no SimBrief ID");
}
static void load_settings() {
  FILE *f = dh8::misc::open_work_file(kCfg, "rb");
  if (!f) { settings_boot(nullptr, 0); return; }
  static char t[4096];
  const size_t n = std::fread(t, 1, sizeof t - 1, f);
  std::fclose(f);
  t[n] = 0;
  settings_boot(t, (int)n);
}

static const char *const kYokeLv[2] = {"XMLVAR_YokeHidden1", "XMLVAR_YokeHidden2"};
static int g_yk_phase = 0;
void yokes_restart() { g_yk_phase = 0; }
static void tablet_turn() {                
  static double pos = -1, t0 = 0, pub = -1;
  const double t = now(), to = SET.tab_up ? 1 : 0, d = clamp(t - t0, 0, 0.1) / 1.6;
  t0 = t;
  pos = pos < 0 ? to : to > pos ? std::fmin(to, pos + d) : std::fmax(to, pos - d);   // in the first frame as it was left
  screen_turn(pos > (to > 0.5 ? 0.55 : 0.45));
  if (pos != pub) lset("DH8D_EFB_TURN", pub = pos);
}
static void tablet_update() {              // hidden or shown: the setting leads at the start and when it changes, after that the click on the base of the mount
  static int pub = -1;
  if (pub != SET.tab_hide) { pub = SET.tab_hide; lset("DH8D_EFB_HIDE", pub); return; }
  const int v = lget("DH8D_EFB_HIDE") > 0.5 ? 1 : 0;
  if (v != pub) { pub = SET.tab_hide = v; touch_clear(); save_settings(); }
}

static void yokes_update() {
  if (g_yk_phase == 0 || (g_yk_phase == 1 && now() > 3)) {
    for (int i = 0; i < 2; i++) lset(kYokeLv[i], SET.yoke_hide[i]);
    g_yk_phase++;
    return;
  }
  if (g_yk_phase < 2) return;
  bool ch = false;
  for (int i = 0; i < 2; i++) {
    const int v = lget(kYokeLv[i]) > 0.5 ? 1 : 0;
    if (v != SET.yoke_hide[i]) { SET.yoke_hide[i] = v; ch = true; }
  }
  if (ch) save_settings();
}

static double g_bright_auto = 1;
double bright_eff() { return SET.bright_auto ? g_bright_auto : SET.bright; }
static void bright_update() {
  const double amb = clamp((dh8::sim("sim/graphics/scenery/sun_pitch_degrees") + 6) / 18, 0, 1);
  const double tg = 0.35 + 0.65 * std::pow(amb, 0.6);
  g_bright_auto += (tg - g_bright_auto) * std::fmin(1, dt() / 2.5);
}
// Sound > Volume / Engine sounds / Environment sounds -> the sound volume groups of sound.cpp (L:DH8DSND_CUT_*, 0 = full)
static void volume_update() {
  static double last[3] = {-1, -1, -1};
  if (last[0] == SET.vol_all && last[1] == SET.vol_eng && last[2] == SET.vol_env) return;
  last[0] = SET.vol_all; last[1] = SET.vol_eng; last[2] = SET.vol_env;
  const double a = clamp(SET.vol_all, 0, 1);
  lset("DH8DSND_CUT_SYS", 1 - a); lset("DH8DSND_CUT_CLICK", 1 - a); lset("DH8DSND_CUT_WARN", 1 - a); lset("DH8DSND_CUT_VOICE", 1 - a);
  lset("DH8DSND_CUT_ENG", 1 - a * clamp(SET.vol_eng, 0, 1)); lset("DH8DSND_CUT_ENV", 1 - a * clamp(SET.vol_env, 0, 1));
}
// Avionics > Altimeters sync: the other side's BARO knob is turned / pushed (L:DH8D_BAROn_INC clicks, _PUSH = STD) through the
// panel logic (afcs.cpp baro), as a crew member would; one action per 0.25 s and only after the last one was taken.
static void baro_sync() {
  if (!SET.sync_baro) return;
  static double t_last = -10;
  if (now() - t_last < 0.25) return;
  const int src = SET.sync_baro == 1 ? 0 : 1, dst = 1 - src;
  const char *inc = dst ? "DH8D_BARO2_INC" : "DH8D_BARO1_INC", *push = dst ? "DH8D_BARO2_PUSH" : "DH8D_BARO1_PUSH";
  if (lget(inc) != 0 || lget(push) > 0.5) return;
  if (S.ap.baro_std[src] != S.ap.baro_std[dst]) { lset(push, 1); t_last = now(); return; }
  if (S.ap.baro_std[src]) return;
  const double k = lget(dst ? "DH8D_BARO_IN2" : "DH8D_BARO_IN1") > 0.5 ? 100 / 33.8638866667 : 1;   // clicks: 0.01 inHg or 1 hPa
  const int n = (int)std::lround(S.ap.baro[src] * k) - (int)std::lround(S.ap.baro[dst] * k);
  if (n) { lset(inc, clamp(n, -50, 50)); t_last = now(); }
}
static void minima_sync() {
  if (!SET.sync_mins) return;
  static const char *const DH[2] = {"DH8D_DH1", "DH8D_DH2"}, *const MDA[2] = {"DH8D_MDA1", "DH8D_MDA2"};
  const int src = SET.sync_mins == 1 ? 0 : 1, dst = 1 - src;
  const Ctl s = src ? ICP2_MINS : ICP1_MINS, d = src ? ICP1_MINS : ICP2_MINS;
  if (ctl(s) != ctl(d)) ctl_set(d, ctl(s));
  if (lget(DH[src]) != lget(DH[dst])) lset(DH[dst], lget(DH[src]));
  if (lget(MDA[src]) != lget(MDA[dst])) lset(MDA[dst], lget(MDA[src]));
}
// Avionics > Cockpit light sync: the selected pilot's side panel and map light knobs also set the other side's
static void lights_sync() {
  if (!SET.sync_lights) return;
  const Ctl pr[2][2] = {{LT_SIDE1, LT_SIDE2}, {LT_MAP1, LT_MAP2}};
  for (int k = 0; k < 2; k++) {
    const Ctl s = SET.sync_lights == 1 ? pr[k][0] : pr[k][1], d = SET.sync_lights == 1 ? pr[k][1] : pr[k][0];
    if (ctl(s) != ctl(d)) ctl_set(d, ctl(s));
  }
}

static struct { double cnt = 0, wup = 0, wdn = 0; bool init = false, held = false; } TCH;
static void touch_poll() {
  const double cnt = lget("DH8D_EFB_TOUCH_CNT"), wup = lget("DH8D_EFB_TOUCH_WUP"), wdn = lget("DH8D_EFB_TOUCH_WDN");
  const bool held = lget("DH8D_EFB_TOUCH_HELD") > 0.5;
  const double rx = lget("DH8D_EFB_TOUCH_X"), ry = lget("DH8D_EFB_TOUCH_Y");
  const bool px = rx > 1.5 || ry > 1.5;
  float x, y; screen_xy((float)(px ? clamp(rx, 0, FW) : clamp(rx, 0, 1) * FW), (float)(px ? clamp(ry, 0, FH) : clamp(ry, 0, 1) * FH), x, y);
  if (!TCH.init) { TCH.init = true; TCH.cnt = cnt; TCH.wup = wup; TCH.wdn = wdn; return; }
  if (cnt != TCH.cnt) { TCH.cnt = cnt; push_tap(x, y); }
  if (held || TCH.held) set_held(held, x, y);
  TCH.held = held;
  if (wup != TCH.wup) { push_wheel(x, y, (int)std::lround(wup - TCH.wup)); TCH.wup = wup; }
  if (wdn != TCH.wdn) { push_wheel(x, y, -(int)std::lround(wdn - TCH.wdn)); TCH.wdn = wdn; }
}

// ---- system ------------------------------------------------------------------------------------------------------------------
static bool g_spawn_done = false;
static double g_spawn_at = 4;
void spawn_rearm() { g_spawn_done = false; g_spawn_at = now() + 4; }   // smoke: a new flight (dh8defb_smoke_cfg 1 / 2)
static AV a_comb1{"GENERAL ENG COMBUSTION", "bool", 1}, a_comb2{"GENERAL ENG COMBUSTION", "bool", 2};
static void init() {
  load_settings();   // logs "efb: DH8D EFB ready (...)"
  lset("DH8D_UNITS_LB", SET.units_lb);   // the aircraft weight unit from the first frame (dh8d-fs/units.h)
  lset("DH8D_EFB_PRESENT", 1);
}
static void update() {
  touch_poll();
  toasts_expire();
  states_update();
  simbrief_update();
  route_listen();
  route_atc_update();
  dispatch_update();
  lb_update();
  ground_update();
  fail_update();
  maint_update();
  checklist_update();
  perf_publish();
  { static int fc = -1; if (fc != SET.fd_single) { fc = SET.fd_single; lset("DH8D_FD_SINGLE_CUE", fc); } }   // FD_CUE: PFD FD type, on change
  g_fms_apu = SET.fms_apu;
  { static int st = -1; if (st != SET.mtop) { st = SET.mtop; lset("DH8D_OPT_MTOP", st); } }   // MTOP key fitted
  { static int ny = -1; if (ny != SET.nws_yaw) { ny = SET.nws_yaw; lset("DH8D_OPT_NWS_YAW", ny); } }   // axis of the nose-wheel steering
  { static int st = -1; if (st != SET.steep) { st = SET.steep; lset("DH8D_OPT_STEEP", st); } }   // FLAP 35 APPROACH switchlight installed
  { static int sp = -1; if (sp != SET.spd_hide) { sp = SET.spd_hide; lset("DH8D_OPT_SPDPLAC", sp ? 0 : 1); } }   // AIRSPEED LIMITATIONS placards on the hood
  { static int sc = -1; if (sc != SET.card_hide) { sc = SET.card_hide; lset("DH8D_OPT_SPDCARD", sc ? 0 : 1); } }   // speed booklet in its holder
  { static int ce = -1; if (ce != SET.cab_enable) { ce = SET.cab_enable; lset("DH8D_CAB_ENABLE", ce); } }   // passenger cabin on / off
  { static int cc = -1; if (cc != SET.cab_cover) { cc = SET.cab_cover; lset("DH8D_CAB_COVER", cc); } }   // head rest covers
  { static int cw = -1; if (cw != SET.cab_warm) { cw = SET.cab_warm; lset("DH8D_CAB_NIGHT", cw); } }   // white or warm cabin light
  { static int ca = -1; if (ca != SET.cab_always) { ca = SET.cab_always; lset("DH8D_CAB_ALWAYS", ca); } }   // passenger cabin
  { static int ps = -1; if (ps != SET.pos_sec) { ps = SET.pos_sec; lset("DH8D_OPT_POS_SEC", ps); } }
  { static int eh = -1; if (eh != SET.ext_hal) { eh = SET.ext_hal; lset("DH8D_OPT_LDG_HAL", eh); lset("DH8D_OPT_TAXI_HAL", eh); } }
  { static int gs = -1; if (gs != SET.gnd_stby) { gs = SET.gnd_stby; lset("DH8D_OPT_GND_STBY", gs); } }
  { static int yc = -1; if (yc != SET.clip_hide) { yc = SET.clip_hide; lset("DH8D_OPT_YOKECLIP", yc ? 0 : 1); } }   // clipboards on the control wheels
  { static int yh = -1; if (yh != SET.hub_blk) { yh = SET.hub_blk; lset("DH8D_OPT_YOKEHUB", yh); } }   // covers on the hubs of the control wheels
  { static int yw = -1; if (yw != SET.yoke_wear) { yw = SET.yoke_wear; lset("DH8D_YOKE_WEAR", yw); } }   // traces of use on the control wheels
  yokes_update();
  tablet_update();
  tablet_turn();
  bright_update();
  volume_update();
  baro_sync();
  minima_sync();
  perf_ref_follow();
  lights_sync();
  { static int bu = -1; if (bu != SET.baro_in) { bu = SET.baro_in; lset("DH8D_BARO_IN1", bu); lset("DH8D_BARO_IN2", bu); } }   // PFD baro unit, on change
  { static int ul = -1; if (ul != SET.units_lb) { ul = SET.units_lb; lset("DH8D_UNITS_LB", ul); } }
  lset("DH8D_EFB_PAGE", PAGE);
  if (!g_spawn_done && now() > g_spawn_at) {
    g_spawn_done = true;
    const char *why = nullptr;
    if (SET.def_state >= LOAD_SLOT) {
      const int n = SET.def_state - LOAD_SLOT;
      const bool rwy = (a_comb1.get() > 0.5 || a_comb2.get() > 0.5) && std::lround(lget("DH8D_SPAWN")) == 3;
      if (slot_info(n).pos && state_busy()) state_cancel();                       // the aircraft goes to its own place: no take-off set-up here
      if (rwy && !slot_info(n).pos) toast(T_INFO, "%s not loaded: runway start, the aircraft stays ready for takeoff", slot_name(n));
      else if (slot_can_load(n, &why)) { toast(T_INFO, "Aircraft loaded: %s", slot_name(n)); slot_load(n); }
      else toast(T_INFO, "%s not loaded: %s", slot_name(n), why ? why : "not possible now");
    }
    if (SET.def_state >= 0 && SET.def_state < ST_N) {
      const bool rwy = (a_comb1.get() > 0.5 || a_comb2.get() > 0.5) && std::lround(lget("DH8D_SPAWN")) == 3;
      if (!rwy && state_can_apply(SET.def_state, &why)) {
        toast(T_INFO, "Aircraft loaded: preparing %s (Ground Services & Panel States > Aircraft state)", kStateName[SET.def_state]);
        state_apply(SET.def_state);
      } else toast(T_INFO, "Aircraft state at load not applied: %s", why ? why : "runway start, the aircraft stays ready for takeoff");
    }
  }
}

}  // namespace efb
}  // namespace dh8d

DH8D_SYSTEM(efb, ::dh8d::efb::O_EFB, ::dh8d::efb::init, ::dh8d::efb::update)
