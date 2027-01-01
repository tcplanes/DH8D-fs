// Saved aircraft states: SLOT_N slots on the tablet (Ground Services & Panel States > Aircraft state). A slot holds the whole aircraft - every switch, knob and
// lever, what the systems remember (keep.h), breakers and failures, radios, fuel and loading, trims, engines, displays and both FMS - and the place it was
// saved at. With its position on, the aircraft is moved there; without, everything but the place is put back: it stands where it stands, or flies on from where
// it is with its present altitude, heading and speed.
// One text file per slot (dh8d_slot1.sav ..) and a second copy (.bak) that is read when the first one is damaged; the last line is a checksum.
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include "../cb.h"
#include "../dh8d_radio.h"
#include "../keep.h"
#include "../pwr.h"
#include "../rec.h"
#include "../sys.h"
#include "efb.h"
#include "../../core/core_int.h"
#include "../../sys/avx/fms_slot.h"
#include "../../sys/misc/work_file.h"

namespace dh8d {
void ctl_put(Ctl c, double v);       // dh8d_core.cpp: position without a transition
void spawn_done(const char *why);
void clock_ahead(double t);
bool slot_engines_there(); bool slot_engines_coming();   // engines.cpp
const char *near_airport(double *nm);  // gpws.cpp
namespace efb {
namespace fms = dh8::avx::fms;

static SlotInfo SI[SLOT_N];
static bool g_scanned = false;
static TextOut T_;                    // the slot being written or read

// ---- simulator variables that belong to the state: written directly or with their event
enum { AW, EV, BCD, ADF };   // simulator variable, event, event with BCD digits, ADF receiver (radios.cpp)
struct Sv { const char *key; AV v; int how; const char *ev; double k, tol; };
static Sv SV[] = {
  {"fuel_l", {"FUEL TANK LEFT MAIN QUANTITY", "gallons", 0}, AW, nullptr, 1, 0.5}, {"fuel_r", {"FUEL TANK RIGHT MAIN QUANTITY", "gallons", 0}, AW, nullptr, 1, 0.5},
  {"load1", {"PAYLOAD STATION WEIGHT", "pounds", 1}, AW, nullptr, 1, 0.5}, {"load2", {"PAYLOAD STATION WEIGHT", "pounds", 2}, AW, nullptr, 1, 0.5},
  {"load3", {"PAYLOAD STATION WEIGHT", "pounds", 3}, AW, nullptr, 1, 0.5}, {"load4", {"PAYLOAD STATION WEIGHT", "pounds", 4}, AW, nullptr, 1, 0.5},
  {"load5", {"PAYLOAD STATION WEIGHT", "pounds", 5}, AW, nullptr, 1, 0.5}, {"load6", {"PAYLOAD STATION WEIGHT", "pounds", 6}, AW, nullptr, 1, 0.5},
  {"load7", {"PAYLOAD STATION WEIGHT", "pounds", 7}, AW, nullptr, 1, 0.5},
  {"trim_e", {"ELEVATOR TRIM POSITION", "degrees", 0}, AW, nullptr, 1, 0.05}, {"trim_a", {"AILERON TRIM PCT", "percent over 100", 0}, AW, nullptr, 1, 0.005},
  {"trim_r", {"RUDDER TRIM PCT", "percent over 100", 0}, AW, nullptr, 1, 0.005},
  {"gear", {"GEAR HANDLE POSITION", "bool", 0}, EV, "GEAR_SET", 1, 0.5}, {"flaps", {"FLAPS HANDLE INDEX", "number", 0}, EV, "FLAPS_SET", 16383.0 / 4, 0.5},
  {"park", {"BRAKE PARKING POSITION", "bool", 0}, EV, "PARKING_BRAKE_SET", 1, 0.5},
  {"hdg_bug", {"AUTOPILOT HEADING LOCK DIR", "degrees", 0}, EV, "HEADING_BUG_SET", 1, 0.6}, {"alt_sel", {"AUTOPILOT ALTITUDE LOCK VAR", "feet", 0}, EV, "AP_ALT_VAR_SET_ENGLISH", 1, 5},
  {"crs1", {"NAV OBS", "degrees", 1}, EV, "VOR1_SET", 1, 0.6}, {"crs2", {"NAV OBS", "degrees", 2}, EV, "VOR2_SET", 1, 0.6},
  {"com1", {"COM ACTIVE FREQUENCY", "Hz", 1}, EV, "COM_RADIO_SET_HZ", 1, 400}, {"com1s", {"COM STANDBY FREQUENCY", "Hz", 1}, EV, "COM_STBY_RADIO_SET_HZ", 1, 400},
  {"com2", {"COM ACTIVE FREQUENCY", "Hz", 2}, EV, "COM2_RADIO_SET_HZ", 1, 400}, {"com2s", {"COM STANDBY FREQUENCY", "Hz", 2}, EV, "COM2_STBY_RADIO_SET_HZ", 1, 400},
  {"nav1", {"NAV ACTIVE FREQUENCY", "Hz", 1}, EV, "NAV1_RADIO_SET_HZ", 1, 400}, {"nav1s", {"NAV STANDBY FREQUENCY", "Hz", 1}, EV, "NAV1_STBY_SET_HZ", 1, 400},
  {"nav2", {"NAV ACTIVE FREQUENCY", "Hz", 2}, EV, "NAV2_RADIO_SET_HZ", 1, 400}, {"nav2s", {"NAV STANDBY FREQUENCY", "Hz", 2}, EV, "NAV2_STBY_SET_HZ", 1, 400},
  {"adf1", {"ADF ACTIVE FREQUENCY", "Hz", 1}, ADF, nullptr, 0, 60}, {"adf2", {"ADF ACTIVE FREQUENCY", "Hz", 2}, ADF, nullptr, 1, 60},
  {"xpdr", {"TRANSPONDER CODE", "number", 1}, BCD, "XPNDR_SET", 1, 0.5},
  {"flap_l", {"TRAILING EDGE FLAPS LEFT PERCENT", "percent over 100", 0}, AW, nullptr, 1, 0.01}, {"flap_r", {"TRAILING EDGE FLAPS RIGHT PERCENT", "percent over 100", 0}, AW, nullptr, 1, 0.01},
  {"gear_c", {"GEAR CENTER POSITION", "percent over 100", 0}, AW, nullptr, 1, 0.02}, {"gear_l", {"GEAR LEFT POSITION", "percent over 100", 0}, AW, nullptr, 1, 0.02},
  {"gear_r", {"GEAR RIGHT POSITION", "percent over 100", 0}, AW, nullptr, 1, 0.02},
};
constexpr int SV_N = (int)(sizeof SV / sizeof *SV), SV_MOVE = SV_N - 5;   // from here on: flaps and gear, they go on to where their levers are
static double sv_want[SV_N]; static bool sv_have[SV_N];

// ---- the place
static AV a_lat{"PLANE LATITUDE", "degrees", 0}, a_lon{"PLANE LONGITUDE", "degrees", 0}, a_alt{"PLANE ALTITUDE", "feet", 0}, a_gnd{"GROUND ALTITUDE", "feet", 0};
static AV a_pit{"PLANE PITCH DEGREES", "degrees", 0}, a_bnk{"PLANE BANK DEGREES", "degrees", 0}, a_hdt{"PLANE HEADING DEGREES TRUE", "degrees", 0};
static AV a_vel[3] = {{"VELOCITY BODY X", "feet per second", 0}, {"VELOCITY BODY Y", "feet per second", 0}, {"VELOCITY BODY Z", "feet per second", 0}};
static AV a_rot[3] = {{"ROTATION VELOCITY BODY X", "radians per second", 0}, {"ROTATION VELOCITY BODY Y", "radians per second", 0}, {"ROTATION VELOCITY BODY Z", "radians per second", 0}};
static AV a_en1[2] = {{"TURB ENG N1", "percent", 1}, {"TURB ENG N1", "percent", 2}};
struct Place { bool ok, gnd; double clock, lat, lon, alt, galt, hdg, pitch, bank, v[3], pl[2], n1[2]; };
static Place PL;
struct CtlVal { bool have; double v, aux; };
static CtlVal CV[CTL_COUNT];
static unsigned char g_brk[CB_COUNT]; static bool g_flt[512];

static unsigned fnv(const char *s, int n) { unsigned h = 2166136261u; for (int i = 0; i < n; i++) h = (h ^ (unsigned char)s[i]) * 16777619u; return h; }
static unsigned bcd(unsigned v) { unsigned r = 0, s = 0; while (v) { r |= (v % 10) << s; v /= 10; s += 4; } return r; }
static bool kept(int i) {
  const CtlDef &d = kCtl[i];
  if (!d.lvar) return false;
  switch (d.kind) { case CK_T2: case CK_T3: case CK_GT2: case CK_PB: case CK_KNOB: case CK_LEVER: case CK_HANDLE: break; default: return false; }
  return i != GEAR_ALT_REL && i != GEAR_ALT_NOSE_REL && i != OPN_ROPE;       // pulled and let go: their effect is in the systems
}
static double aux_get(const CtlDef &d) { return (d.kind == CK_GT2 || d.kind == CK_HANDLE) && d.aux ? dh8::lvar_get(dh8::lvar_id(d.aux)) : -1; }
static double nm_from(double la, double lo) {
  const double dn = (a_lat.get() - la) * 60, de = std::remainder(a_lon.get() - lo, 360.0) * 60 * std::cos(la * 0.017453293);
  return std::sqrt(dn * dn + de * de);
}

// ---- files
static const char *file_of(int n, bool bak) { static char b[40]; std::snprintf(b, sizeof b, "dh8d_slot%d.%s", n + 1, bak ? "bak" : "sav"); return b; }
static bool write_text(const char *name, const char *p, int n) {
  FILE *f = dh8::misc::open_work_file(name, "wb");
  if (!f) return false;
  int k = 0;
  while (k < n) { const int m = n - k < 65536 ? n - k : 65536; if (std::fwrite(p + k, 1, (size_t)m, f) != (size_t)m) break; k += m; }
  const bool ok = std::fflush(f) == 0 && k == n;
  std::fclose(f);
  return ok;
}
static bool read_text(const char *name, int most) {
  T_.n = 0; T_.bad = false;
  FILE *f = dh8::misc::open_work_file(name, "rb");
  if (!f) return false;
  static char b[32768];
  for (;;) { const size_t k = std::fread(b, 1, sizeof b, f); if (!k) break; T_.add(b, (int)k); if (T_.n >= most) break; }
  std::fclose(f);
  return T_.n > 0 && !T_.bad;
}
static bool whole() {                 // the checksum of the last line fits everything before it
  if (T_.n < 40 || std::strncmp(T_.p, "dh8dslot 1\n", 11)) return false;
  int e = T_.n - 1; while (e > 0 && T_.p[e - 1] != '\n') e--;
  unsigned c = 0;
  return !std::strncmp(T_.p + e, "end ", 4) && std::sscanf(T_.p + e + 4, "%8x", &c) == 1 && c == fnv(T_.p, e);
}
static bool read_slot(int n) {
  if (read_text(file_of(n, false), 1 << 24) && whole()) return true;
  if (!read_text(file_of(n, true), 1 << 24) || !whole()) return false;
  dh8::log("slot %d: the file is damaged or missing, the second copy is used", n + 1);
  return true;
}
static const char *line_of(const char *key) {   // value of "<key> ..." among the first lines
  static char b[256];
  char k[24]; std::snprintf(k, sizeof k, "\n%s ", key);
  const char *p = T_.p ? std::strstr(T_.p, k) : nullptr;
  if (!p || p - T_.p > 2000) return "";
  p += std::strlen(k); int i = 0;
  while (p[i] && p[i] != '\n' && i < (int)sizeof b - 1) { b[i] = p[i]; i++; }
  b[i] = 0;
  return b;
}
static void info_from_text(int n) {
  SlotInfo &s = SI[n]; s = SlotInfo{};
  if (T_.n < 40 || std::strncmp(T_.p, "dh8dslot 1\n", 11)) return;
  std::snprintf(s.name, sizeof s.name, "%s", line_of("name"));
  s.pos = std::atoi(line_of("pos")) != 0;
  std::snprintf(s.apt, sizeof s.apt, "%s", line_of("near"));
  int g = 0, e1 = 0, e2 = 0, apu = 0, gdc = 0, gac = 0, ch = 0, bat = 0;
  s.used = std::sscanf(line_of("info"), "%d %d %d %d %d %d %d %d %lf %d %lf %lf %lf %lf %d", &g, &e1, &e2, &apu, &gdc, &gac, &ch, &bat, &s.fuel, &s.pax, &s.ias, &s.alt, &s.lat, &s.lon, &s.flaps) == 15;
  s.gnd = g != 0; s.eng = (e1 ? 1 : 0) + (e2 ? 1 : 0); s.apu = apu != 0; s.gpu = (gdc ? 1 : 0) | (gac ? 2 : 0); s.chocks = ch != 0; s.bat = bat != 0;
}
static bool put_files(int n) {        // both copies, the first one read again and compared
  const unsigned c = fnv(T_.p, T_.n); const int len = T_.n;
  bool ok = write_text(file_of(n, false), T_.p, T_.n);
  ok = write_text(file_of(n, true), T_.p, T_.n) && ok;
  if (ok) ok = read_text(file_of(n, false), 1 << 24) && T_.n == len && fnv(T_.p, T_.n) == c;
  return ok;
}
static void seal() { const unsigned c = fnv(T_.p, T_.n); T_.f("end %08x\n", c); }
static void clean(const char *a, char *o, int cap) { int k = 0; for (; *a && k < cap - 1; a++) { const char c = *a == '_' ? ' ' : *a >= 'a' && *a <= 'z' ? (char)(*a - 32) : *a; if (c >= ' ' && c < 127 && (k || c != ' ')) o[k++] = c; } while (k && o[k - 1] == ' ') k--; o[k] = 0; }

const SlotInfo &slot_info(int n) {
  static const SlotInfo none = SlotInfo();
  if (!g_scanned) {
    g_scanned = true; int m = 0;
    for (int i = 0; i < SLOT_N; i++) {
      if (read_text(file_of(i, false), 4096)) info_from_text(i);
      if (!SI[i].used && read_text(file_of(i, true), 4096)) info_from_text(i);
      if (SI[i].used) m++;
    }
    dh8::log("slots: %d of %d in use", m, SLOT_N);
  }
  return n >= 0 && n < SLOT_N ? SI[n] : none;
}
const char *slot_name(int n) {
  static char b[4][40]; static int k = 0; char *o = b[k++ & 3];
  const SlotInfo &s = slot_info(n);
  if (s.used && s.name[0]) std::snprintf(o, 40, "%s", s.name); else std::snprintf(o, 40, "Slot %d", n + 1);
  return o;
}

// ---- saving
bool slot_can_save(const char **why) {
  static const char *w; w = nullptr;
  if (state_busy()) w = "Another job is running";
  else if (S.on_ground && !stopped_on_ground()) w = "Stop the aircraft first, or save in flight";
  else if (now() < 6) w = "The aircraft is still loading";
  if (why) *why = w;
  return !w;
}
bool slot_save(int n, const char *name) {
  const char *why = nullptr;
  if (n < 0 || n >= SLOT_N) return false;
  if (!slot_can_save(&why)) { toast(T_WARN, "Not saved: %s", why); return false; }
  const SlotInfo old = slot_info(n);
  double nm = 1e9; const char *ap = near_airport(&nm); if (nm > (S.on_ground ? 5 : 40)) ap = "";
  LbLive l; lb_live(l);
  char nam[SLOT_NAME] = "";
  if (name && name[0]) clean(name, nam, sizeof nam);
  else if (old.used && old.name[0]) std::snprintf(nam, sizeof nam, "%s", old.name);
  else if (S.on_ground) std::snprintf(nam, sizeof nam, "%s%s%s", ap, ap[0] ? " " : "", S.en.running[0] || S.en.running[1] ? "ENGINES RUNNING" : "PARKED");
  else std::snprintf(nam, sizeof nam, "%s%sIN FLIGHT %d FT", ap, ap[0] ? " " : "", (int)std::lround(S.alt / 100) * 100);
  T_.n = 0; T_.bad = false;
  T_.f("dh8dslot 1\nname %s\npos %d\nnear %s\n", nam, old.used ? (old.pos ? 1 : 0) : 0, ap);
  T_.f("info %d %d %d %d %d %d %d %d %.1f %d %.1f %.1f %.7f %.7f %d\n", S.on_ground ? 1 : 0, S.en.running[0] ? 1 : 0, S.en.running[1] ? 1 : 0, S.en.apu_run ? 1 : 0, gpu_on(0) ? 1 : 0, gpu_on(1) ? 1 : 0,
       chocks_on() ? 1 : 0, S.el.dc_any() ? 1 : 0, fuel_now(), l.pax, S.ias, S.alt, a_lat.get(), a_lon.get(), (int)std::lround(SV[13].v.get()));
  T_.f("place %d %.17g %.17g %.17g %.17g %.17g %.17g %.17g", S.on_ground ? 1 : 0, a_lat.get(), a_lon.get(), a_alt.get(), a_gnd.get(), a_hdt.get(), a_pit.get(), a_bnk.get());
  for (int i = 0; i < 3; i++) T_.f(" %.17g", S.on_ground ? 0.0 : a_vel[i].get());
  for (int i = 0; i < 2; i++) T_.f(" %.17g", pl_get(i));
  for (int i = 0; i < 2; i++) T_.f(" %.17g", a_en1[i].get());
  T_.f("\nclock %.17g\n", now());
  for (auto &v : SV) T_.f("v %s %.17g\n", v.key, v.v.get());
  for (int i = 0; i < CTL_COUNT; i++) if (kept(i)) T_.f("c %s %.17g %.17g\n", kCtl[i].lvar, ctl_raw((Ctl)i), aux_get(kCtl[i]));
  for (int f = 0; f < kFailN; f++) if (fail_is(f)) T_.f("f %s\n", kFail[f].key);
  for (int i = 0; i < CB_COUNT; i++) if (!cb_in(i)) T_.f("b %s %d\n", CBD[i].key, cb_tripped(i) ? 2 : 1);
  keep_save(T_, S.on_ground);
  fms::slot_save(T_);
  seal();
  const int bytes = T_.n;
  if (T_.bad || !put_files(n)) {
    toast(T_WARN, "%s could not be saved: the work folder is not writable", nam);
    dh8::log("slot %d: NOT saved (%d bytes)", n + 1, bytes);
    if (read_slot(n)) info_from_text(n); else SI[n] = SlotInfo{};
    return false;
  }
  info_from_text(n);
  dh8::log("slot %d: saved, %d bytes, %s, engines %d, position %s", n + 1, bytes, SI[n].gnd ? "on the ground" : "in flight", SI[n].eng, SI[n].pos ? "on" : "off");
  toast(T_OK, "Saved: %s", slot_name(n));
  return true;
}
// the name or the position option of a saved slot
static bool rewrite(int n, const char *name, int pos) {
  if (n < 0 || n >= SLOT_N || !slot_info(n).used || state_busy() || !read_slot(n)) return false;
  TextOut o; int at = 0; bool dn = false, dp = false;
  while (at < T_.n) {
    const char *e = (const char *)std::memchr(T_.p + at, '\n', (size_t)(T_.n - at)); const int len = e ? (int)(e - (T_.p + at)) + 1 : T_.n - at;
    const char *l = T_.p + at;
    if (!dn && !std::strncmp(l, "name ", 5) && name) { char c[SLOT_NAME]; clean(name, c, sizeof c); o.f("name %s\n", c); dn = true; }
    else if (!dp && !std::strncmp(l, "pos ", 4) && pos >= 0) { o.f("pos %d\n", pos); dp = true; }
    else if (!std::strncmp(l, "place ", 6)) { o.add(l, T_.n - at); at = T_.n; break; }
    else o.add(l, len);
    at += len;
  }
  if (o.bad) { std::free(o.p); return false; }
  while (o.n > 0 && o.p[o.n - 1] == '\n') o.n--;
  while (o.n > 0 && o.p[o.n - 1] != '\n') o.n--;       // the old checksum
  T_.n = 0; T_.add(o.p, o.n); std::free(o.p); seal();
  const bool ok = !T_.bad && put_files(n);
  if (read_slot(n)) info_from_text(n);
  return ok;
}
void slot_rename(int n, const char *name) { if (!rewrite(n, name, -1)) toast(T_WARN, "The name could not be saved"); }
void slot_pos_set(int n, bool on) {
  if (!rewrite(n, nullptr, on ? 1 : 0)) { toast(T_WARN, "The position option could not be saved"); return; }
  toast(T_INFO, on ? "%s: loading moves the aircraft to the saved position" : "%s: loading leaves the aircraft where it is", slot_name(n));
}
void slot_clear(int n) {
  if (n < 0 || n >= SLOT_N || state_busy()) return;
  char nam[40]; std::snprintf(nam, sizeof nam, "%s", slot_name(n));
  static const char none[] = "empty\n";
  write_text(file_of(n, false), none, (int)sizeof none - 1); write_text(file_of(n, true), none, (int)sizeof none - 1);
  SI[n] = SlotInfo{};
  if (SET.def_state == LOAD_SLOT + n) { SET.def_state = -1; save_settings(); }
  dh8::log("slot %d: cleared", n + 1);
  toast(T_INFO, "Cleared: %s", nam);
}

// ---- loading
struct Run { bool on = false; int phase = 0, slot = 0, n_ctl = 0; bool place = false, stay = false, here = false, near = false, gnd = true, clk = false, late = false; double t = 0, all = 0, up_t = 0, tick = 0, g_prev = 0, g_t = 0; };
static Run RN;
static double g_done_t = -1e9; static char g_note[120] = "";
bool slot_running() { return RN.on; }
int slot_run_n() { return RN.on ? RN.slot : -1; }
float slot_progress() { return !RN.on ? 0 : RN.phase >= 3 ? 0.95f : (float)clamp(RN.t / (RN.place ? 6 : 2.5), 0.05, 0.9); }
const char *slot_note(double *ago) { if (ago) *ago = now() - g_done_t; return g_note; }
bool slot_can_load(int n, const char **why) {
  static const char *w; w = nullptr;
  const SlotInfo &s = slot_info(n);
  if (!s.used) w = "Nothing is saved here";
  else if (state_busy()) w = "Another job is running";
  else if (!s.pos && s.gnd && !stopped_on_ground()) w = "Saved on the ground: stop there first, or switch Position on";
  else if (!s.pos && !s.gnd && S.on_ground) w = "Saved in flight: take off first, or switch Position on";
  if (why) *why = w;
  return !w;
}
static bool parse() {
  PL = Place{}; std::memset(CV, 0, sizeof CV); std::memset(g_brk, 0, sizeof g_brk); std::memset(g_flt, 0, sizeof g_flt); std::memset(sv_have, 0, sizeof sv_have);
  keep_clear(); fms::slot_begin();
  int bad = 0;
  for (int at = 0; at < T_.n;) {
    char *l = T_.p + at; char *e = (char *)std::memchr(l, '\n', (size_t)(T_.n - at));
    const int len = e ? (int)(e - l) : T_.n - at;
    at += len + 1;
    if (len < 3) continue;
    const char keep_c = l[len]; l[len] = 0;                       // the text ends with a 0 of its own
    if (l[1] == ' ') {
      if (l[0] == 'k' || l[0] == 'B') { if (!keep_line(l, len)) bad++; }
      else if (l[0] == 'F') { if (!fms::slot_line(l, len)) bad++; }
      else if (l[0] == 'c') {
        char name[64]; double v = 0, a = -1; int i = 0;
        if (std::sscanf(l + 2, "%63s %lf %lf", name, &v, &a) < 2) { bad++; }
        else { for (; i < CTL_COUNT; i++) if (kCtl[i].lvar && !std::strcmp(kCtl[i].lvar, name)) break; if (i < CTL_COUNT && kept(i)) CV[i] = {true, v, a}; }
      } else if (l[0] == 'v') {
        char name[24]; double v = 0;
        if (std::sscanf(l + 2, "%23s %lf", name, &v) == 2) for (int i = 0; i < SV_N; i++) if (!std::strcmp(SV[i].key, name)) { sv_want[i] = v; sv_have[i] = v == v; }
      } else if (l[0] == 'f') { for (int f = 0; f < kFailN && f < 512; f++) if (!std::strcmp(kFail[f].key, l + 2)) g_flt[f] = true; }
      else if (l[0] == 'b') { char name[48]; int st = 0; if (std::sscanf(l + 2, "%47s %d", name, &st) == 2) for (int i = 0; i < CB_COUNT; i++) if (!std::strcmp(CBD[i].key, name)) g_brk[i] = (unsigned char)st; }
    } else if (!std::strncmp(l, "place ", 6)) {
      int g = 0; Place &p = PL;
      p.ok = std::sscanf(l + 6, "%d %lf %lf %lf %lf %lf %lf %lf %lf %lf %lf %lf %lf %lf %lf", &g, &p.lat, &p.lon, &p.alt, &p.galt, &p.hdg, &p.pitch, &p.bank, &p.v[0], &p.v[1], &p.v[2], &p.pl[0], &p.pl[1], &p.n1[0], &p.n1[1]) == 15;
      p.gnd = g != 0;
    } else if (!std::strncmp(l, "clock ", 6)) PL.clock = std::strtod(l + 6, nullptr);
    l[len] = keep_c;
  }
  if (bad) dh8::log("slot: %d lines not understood", bad);
  return PL.ok;
}
static void sv_send(int i) {
  Sv &v = SV[i];
  if (v.how == AW) v.v.set(sv_want[i]);
  else if (v.how == ADF) rad_set_adf((int)v.k, sv_want[i]);
  else if (v.how == EV) kev(v.ev, v.k > 1 ? std::round(sv_want[i]) * v.k : std::round(sv_want[i]));
  else kev(v.ev, bcd((unsigned)std::lround(sv_want[i])));
}
static bool sv_wanted(int i) { return sv_have[i] && !(SV[i].how != AW && SV[i].tol >= 60 && sv_want[i] < 1e5); }
static bool sv_off(int i) { return std::fabs(SV[i].v.get() - sv_want[i]) > SV[i].tol; }
static void freeze(bool on) { kev("FREEZE_LATITUDE_LONGITUDE_SET", on ? 1 : 0); kev("FREEZE_ALTITUDE_SET", on ? 1 : 0); kev("FREEZE_ATTITUDE_SET", on ? 1 : 0); }
static void put_place(double alt) {
  a_lat.set(PL.lat); a_lon.set(PL.lon); a_alt.set(alt); a_hdt.set(PL.hdg); a_pit.set(PL.pitch); a_bnk.set(PL.bank);
}
static void put_speed() { for (int i = 0; i < 3; i++) { a_vel[i].set(PL.gnd ? 0.0 : PL.v[i]); a_rot[i].set(0); } }   // on the ground it stands: out of a flight the simulator would keep the speed
static void put_controls() {
  int n = 0;
  for (int i = 0; i < CTL_COUNT; i++) {
    if (!CV[i].have) continue;
    ctl_put((Ctl)i, CV[i].v); n++;
    const CtlDef &d = kCtl[i];
    if ((d.kind == CK_GT2 || d.kind == CK_HANDLE) && d.aux && CV[i].aux >= 0) dh8::lvar_set(dh8::lvar_id(d.aux), CV[i].aux);
  }
  RN.n_ctl = n;
}
static void put_faults() {
  for (int f = 0; f < kFailN && f < 512; f++) if (fail_is(f) != g_flt[f]) fail_set(f, g_flt[f]);
  for (int i = 0; i < CB_COUNT; i++) if ((cb_in(i) ? 0 : cb_tripped(i) ? 2 : 1) != g_brk[i]) cb_restore(i, g_brk[i]);
}
static void put_levers() { for (int i = 0; i < 2; i++) if (std::fabs(pl_get(i) - PL.pl[i]) > 0.004) pl_set(i, PL.pl[i]); }
static void put_systems(bool first) { keep_apply(RN.here, RN.gnd, first); fms::slot_apply(RN.here || RN.near, first); }

bool slot_load(int n) {
  const char *why = nullptr;
  if (!slot_can_load(n, &why)) { toast(T_WARN, "%s: %s", slot_name(n), why); return false; }
  if (!read_slot(n)) { toast(T_WARN, "%s cannot be read: both copies are damaged", slot_name(n)); dh8::log("slot %d: unreadable", n + 1); return false; }
  info_from_text(n);
  if (!parse()) { toast(T_WARN, "%s cannot be read", slot_name(n)); return false; }
  RN = Run{}; RN.on = true; RN.slot = n; RN.gnd = PL.gnd; RN.place = SI[n].pos;
  const double nm = nm_from(PL.lat, PL.lon);
  RN.near = !PL.gnd && nm < 20;                                   // the same flight, a little later: the FMS goes on with the leg it flew
  RN.here = RN.place || (PL.gnd ? nm < 3 && std::fabs(a_gnd.get() - PL.galt) < 200 : RN.near && std::fabs(a_alt.get() - PL.alt) < 300);
  RN.stay = !RN.place && !PL.gnd;
  g_note[0] = 0; g_done_t = now();
  dh8::log("slot %d: loading, %s, position %s, same place %d, FMS data %d", n + 1, PL.gnd ? "on the ground" : "in flight", RN.place ? "on" : "off", RN.here ? 1 : 0, fms::slot_complete() ? 1 : 0);
  return true;
}
static void finish() {
  int off = 0; char first[80] = "";
  auto note = [&](const char *nm) { off++; const int l = (int)std::strlen(first); std::snprintf(first + l, sizeof first - l, "%s%s", l ? ", " : "", nm); };
  for (int i = 0; i < CTL_COUNT; i++) if (CV[i].have && std::fabs(dh8::lvar_get(dh8::lvar_id(kCtl[i].lvar)) - CV[i].v) > 0.01) note(kCtl[i].id);
  for (int i = 0; i < SV_N; i++) if (sv_wanted(i) && sv_off(i) && i > 1 && i < SV_MOVE && !(S.ap.ap && !std::strncmp(SV[i].key, "trim_", 5))) note(SV[i].key);   // the autopilot trims on
  char miss[200]; const int m = keep_missing(miss, sizeof miss);
  dh8::log("slot %d: loaded in %.1f s, %d controls, %d not as saved (%s), %d values not in the slot (%s)", RN.slot + 1, RN.all, RN.n_ctl, off, first, m, miss);
  g_done_t = now();
  std::snprintf(g_note, sizeof g_note, "%s", "");
  const bool lever = std::fabs(pl_get(0) - PL.pl[0]) > 0.05 || std::fabs(pl_get(1) - PL.pl[1]) > 0.05;
  if (lever) { std::snprintf(g_note, sizeof g_note, "power levers saved at %.0f %%, your hardware holds them at %.0f %%", PL.pl[0] * 100, pl_get(0) * 100); toast(T_WARN, "Loaded: %s. The %s", slot_name(RN.slot), g_note); }
  else toast(T_OK, "Loaded: %s", slot_name(RN.slot));
  if (!fms::slot_complete()) toast(T_WARN, "The FMS data of this slot are from another version: the FMS stays as it was");
  RN.on = false;
}
// before the systems of the frame: while a slot is being put back they start every frame from its values, so nothing that reacts to a change sees one
static bool g_held;   // saved without parking brake and chocks: the aircraft is held until its propellers have run up
static void frame() {
  if (g_held && !(S.on_ground && slot_engines_coming())) { g_held = false; freeze(false); }
  if (!RN.on) return;
  Run &r = RN; const double t = dh8::frame_dt();
  r.t += t; r.all += t; r.tick -= t;
  switch (r.phase) {
    case 0:
      if (!r.clk) {
        r.clk = true;
        if (TUG.state) { tug_stop(); tug_connect(false); }
        spawn_done("a saved state is loaded");
        clock_ahead(PL.clock);                                    // the other systems see the new time first
        return;
      }
      state_load_mark("saved state");
      if (r.stay) {                                               // in flight without position: held where it is, as it flies, until the engines run as saved
        PL.lat = a_lat.get(); PL.lon = a_lon.get(); PL.alt = a_alt.get(); PL.hdg = a_hdt.get(); PL.pitch = a_pit.get(); PL.bank = a_bnk.get();
        for (int i = 0; i < 3; i++) PL.v[i] = a_vel[i].get();
        r.place = true;
      }
      if (r.place || r.gnd) freeze(true);                         // on the ground it stands still while its propellers come up
      if (r.place) { put_place(PL.alt); put_speed(); }
      put_controls(); put_faults(); put_levers();
      for (int i = 0; i < SV_N; i++) if (sv_wanted(i)) sv_send(i);
      put_systems(true);
      r.phase = 1; r.t = 0; r.tick = 0.25; r.g_prev = a_gnd.get();
      return;
    case 1: {
      if (r.place && r.t < 0.4) { freeze(true); put_place(PL.alt); }
      if (r.place) put_speed();
      if (r.tick <= 0) { r.tick = 0.25; for (int i = 0; i < SV_N; i++) if (sv_wanted(i) && sv_off(i)) sv_send(i); put_levers(); }
      put_controls(); put_systems(false);
      r.up_t = slot_engines_there() ? r.up_t + t : 0;
      const bool up = r.up_t > 0.5;                               // the engines run as saved
      if (r.place && PL.gnd) {                                    // the ground there is loaded when its height stands still
        const double g = a_gnd.get();
        if (std::fabs(g - r.g_prev) > 0.3) { r.g_prev = g; r.g_t = 0; } else r.g_t += t;
        if ((r.t < 3 || r.g_t < 1.5 || !up) && r.t < 25) return;
        put_place(g + (PL.alt - PL.galt));
      } else if (r.place) {
        if (r.t < (r.stay ? 1 : 3) || (!up && r.t < 20)) return;
      } else if (r.t < 1.5 || (!up && r.t < 20)) return;
      if (!up) dh8::log("slot: the simulator's engines did not follow in %.0f s (N1 %.0f %.0f, saved %.0f %.0f)", r.t, a_en1[0].get(), a_en1[1].get(), PL.n1[0], PL.n1[1]);
      { static AV park{"BRAKE PARKING POSITION", "bool", 0}; g_held = r.gnd && !chocks_on() && park.get() < 0.5 && slot_engines_coming(); }
      if ((r.place || r.gnd) && !g_held) freeze(false);
      if (r.place) put_speed();
      r.phase = 3; r.t = 0; r.tick = 0.25;
      return; }
    default:
      if (r.place && r.t < (PL.gnd ? 0.5 : 0.1)) put_speed();
      if ((r.place || r.gnd) && r.t < 0.3 && !g_held) freeze(false);
      if (r.tick <= 0 && r.t < 1.6) { r.tick = 0.5; for (int i = 2; i < SV_N; i++) if (sv_wanted(i) && sv_off(i) && (PL.gnd || i < 9 || i > 11)) sv_send(i); }
      if (r.t > 2) finish();
  }
}
static void init() { RN = Run{}; g_held = false; g_scanned = false; g_note[0] = 0; g_done_t = -1e9; for (auto &s : SI) s = SlotInfo{}; }

// ---- the texts of a slot
const char *slot_text(int n) {
  static char b[220];
  const SlotInfo &s = slot_info(n);
  if (!s.used) return "Empty. Save the aircraft as it is now: switches, systems, displays, FMS, load and engines.";
  static const char *const FL[5] = {"0", "5", "10", "15", "35"};
  const char *fl = FL[s.flaps < 0 ? 0 : s.flaps > 4 ? 4 : s.flaps];
  char at[40]; if (s.apt[0]) std::snprintf(at, sizeof at, "%s %s", s.gnd ? "at" : "near", s.apt); else std::snprintf(at, sizeof at, "at %.2f%c %.2f%c", std::fabs(s.lat), s.lat < 0 ? 'S' : 'N', std::fabs(s.lon), s.lon < 0 ? 'W' : 'E');
  if (!s.gnd) std::snprintf(b, sizeof b, "In flight %s, %.0f ft, %.0f kt, flaps %s, %d engine%s running, fuel %s, %d passengers.", at, std::round(s.alt / 10) * 10, s.ias, fl, s.eng, s.eng == 1 ? "" : "s", wfmt(s.fuel), s.pax);
  else std::snprintf(b, sizeof b, "On the ground %s, %s%s%s%s, flaps %s, fuel %s, %d passengers.", at, s.eng == 2 ? "engines running" : s.eng ? "one engine running" : s.bat ? "engines off, power on" : "engines off, no power",
                     s.apu ? ", APU running" : "", s.gpu == 3 ? ", DC and AC ground power" : s.gpu == 1 ? ", DC ground power" : s.gpu == 2 ? ", AC ground power" : "", s.chocks ? ", chocks on" : "", fl, wfmt(s.fuel), s.pax);
  return b;
}

}  // namespace efb
bool state_loading() { return efb::RN.on && efb::RN.phase < 3; }
}  // namespace dh8d

DH8D_SYSTEM(slots, ::dh8d::O_INPUT - 1, ::dh8d::efb::init, ::dh8d::efb::frame)
