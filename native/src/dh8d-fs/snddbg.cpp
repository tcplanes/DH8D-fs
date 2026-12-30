#include "dh8d.h"
#include "snddbg.h"
#include "sound_dbg.gen.h"
#include "../sys/misc/work_file.h"
#include <cmath>
#include <cstdio>
#include <cstring>
#include <vector>

namespace dh8d {
namespace sdbg {

static const char *const kFile = "dh8d_sound.cfg";
static const int EV_N = 64;
struct St { double gain = 1, lvl = 0, heard = -1e9, test_end = -1; bool mute = false; };
struct Ch { int id = -1, vid = -1, cut = -1; short def[EV_N]; short last = -1, any = -1; double off = -1; int off_f = 0; double v = -1, g = 1; };
struct Sim { int vid, def, cut; };
static St ST[kDefN];
static std::vector<Ch> CH;
static std::vector<Sim> SM;
static std::vector<short> LOOP, CHAN;        // L:var id -> entry / channel, -1 none
static bool on = false, ready = false, dirty = false;
static int frame_n = 0;
struct Req { int def; };
static std::vector<Req> REQ;

static void put(std::vector<short> &t, int id, int v) { if (id < 0) return; if ((int)t.size() <= id) t.resize(id + 1, -1); t[id] = (short)v; }
static int get(const std::vector<short> &t, int id) { return id >= 0 && id < (int)t.size() ? t[id] : -1; }
static int id_dbg = -1, id_test = -1, id_solo = -1, solo = 0, last_test = -1;   // bench (tools/simtest): L:DH8D_SND_DEBUG mode, L:DH8D_SND_TEST index + 1 = play, L:DH8D_SND_MUTE_ALL only the sound under test
static double fac(int d) { return !on || d < 0 ? 1 : solo && d != last_test && ST[d].test_end <= now() ? 0 : ST[d].mute ? 0 : ST[d].gain; }

static void load() {
  FILE *f = dh8::misc::open_work_file(kFile, "rb");
  if (!f) return;
  char l[160]; int base = 1;
  while (std::fgets(l, sizeof l, f)) {
    char k[64]; double g; int m;
    if (std::sscanf(l, "base %d", &base) == 1) continue;
    if (std::sscanf(l, "mode %d", &m) == 1) { on = m != 0; continue; }
    if (std::sscanf(l, "%63s %lf %d", k, &g, &m) == 3 && (base >= 2 || std::strcmp(k, "AW_ALT"))) for (int i = 0; i < kDefN; i++) if (!std::strcmp(kDef[i].key, k)) { ST[i].gain = clamp(g, 0, 1); ST[i].mute = m != 0; }
  }
  std::fclose(f);
  if (on) dh8::log("dh8d: sound debug mode on (%d sounds changed)", changed());
}
void save() {
  dirty = false;
  FILE *f = dh8::misc::open_work_file(kFile, "wb");
  if (!f) return;
  std::fprintf(f, "base 2\nmode %d\n", on ? 1 : 0);
  for (int i = 0; i < kDefN; i++) if (ST[i].mute || ST[i].gain < 0.995) std::fprintf(f, "%s %.2f %d\n", kDef[i].key, ST[i].gain, ST[i].mute ? 1 : 0);
  std::fclose(f);
}
static void init() {
  if (ready) return;
  ready = true;
  for (int m = 0; m < kMapN; m++) {
    const Map &p = kMap[m]; const Def &d = kDef[p.def];
    if (d.kind == D_SIM) { SM.push_back({lv(p.lv), p.def, lv(d.cut)}); continue; }
    const int id = lv(p.lv);
    if (d.kind == D_LOOP) { put(LOOP, id, p.def); continue; }
    int c = get(CHAN, id);
    if (c < 0) {
      Ch h; h.id = id; char v[64]; std::snprintf(v, sizeof v, "%s_V", p.lv); h.vid = lv(v); h.cut = lv(d.cut);
      for (short &x : h.def) x = -1;
      c = (int)CH.size(); CH.push_back(h); put(CHAN, id, c);
    }
    if (p.ev >= 0 && p.ev < EV_N) CH[c].def[p.ev] = p.def;
    if (CH[c].any < 0) CH[c].any = p.def;
  }
  load();
}

double loopv(int id, double v) {
  init();
  const int d = get(LOOP, id);
  if (d < 0) return v;
  St &s = ST[d];
  double r = v * fac(d);
  if (s.test_end > now()) r = std::fmax(r, on ? fac(d) : 1);
  if (r > 0.0005) { s.lvl = std::fmax(s.lvl, r); s.heard = now(); }
  return r > 0 ? std::fmax(r, 0.001) * (r < 0.0005 ? 0 : 1) : 0;
}
static void vol(Ch &h) {
  const int d = h.last >= 0 ? h.last : h.any;
  const double cut = clamp(lvg(h.cut), 0, 1), v = clamp(1 - (1 - (cut == cut ? cut : 0)) * fac(d) * h.g, 0, 1);
  if (v != h.v) { h.v = v; lvs(h.vid, v); }
}
void shotv(int id, int ev, double g) {
  init();
  const int c = get(CHAN, id);
  if (c < 0) return;
  Ch &h = CH[c]; h.g = g;
  h.last = ev >= 0 && ev < EV_N ? h.def[ev] : -1;
  if (h.last >= 0) ST[h.last].heard = now();
  vol(h);
}

static void tick() {                             // after the drivers
  init(); frame_n++;
  if (id_dbg < 0) { id_dbg = lv("DH8D_SND_DEBUG"); id_test = lv("DH8D_SND_TEST"); id_solo = lv("DH8D_SND_MUTE_ALL"); lvs(id_dbg, on ? 1 : 0); lvs(id_test, 0); lvs(id_solo, 0); }
  { static int shown = on ? 1 : 0; const int d = lvg(id_dbg) > 0.5 ? 1 : 0; if (d != shown) set_mode(d != 0); shown = on ? 1 : 0; if (d != shown) lvs(id_dbg, shown); }
  solo = on && lvg(id_solo) > 0.5 ? 1 : 0;
  if (const int k = (int)lvg(id_test)) { lvs(id_test, 0); if (on && k > 0 && k <= kDefN) { last_test = k - 1; play(k - 1); } }
  const double tn = now();
  for (Ch &h : CH) {
    if (h.off >= 0 && tn >= h.off && frame_n >= h.off_f) { h.off = -1; lvs(h.id, 0); }
    vol(h);
  }
  for (const Sim &s : SM) lvs(s.vid, clamp(1 - (1 - clamp(lvg(s.cut), 0, 1)) * fac(s.def), 0, 1));
  for (const Req &r : REQ) {                     // test play of a one-shot: on the first channel that has it and is free
    const Def &d = kDef[r.def];
    for (int m = 0, k = -1; m < kMapN; m++) if (kMap[m].def == r.def) {
      const int c = get(CHAN, lv(kMap[m].lv)); if (c < 0) continue;
      if (d.kind == D_COUNT) { shotv(CH[c].id, 0); lvs(CH[c].id, lvg(CH[c].id) + 1); break; }
      if (lvg(CH[c].id) != 0 && k < 0) { k = c; continue; }
      shotv(CH[c].id, kMap[m].ev); lvs(CH[c].id, kMap[m].ev); CH[c].off = tn + 0.12; CH[c].off_f = frame_n + 2; break;
    }
  }
  REQ.clear();
  if (dh8::frame_sub() == 0) for (int i = 0; i < kDefN; i++) if (kDef[i].kind == D_LOOP && tn - ST[i].heard > 0.2) ST[i].lvl = 0;
  if (dirty) save();
}

int count() { return kDefN; }
int cats() { return kCatN; }
const char *cat_name(int c) { return c >= 0 && c < kCatN ? kCat[c] : ""; }
const char *key(int i) { return kDef[i].key; }
const char *name(int i) { return kDef[i].name; }
const char *file(int i) { return kDef[i].file; }
int cat(int i) { return kDef[i].cat; }
int view(int i) { return kDef[i].view; }
bool can_play(int i) { return kDef[i].kind != D_SIM; }
bool is_loop(int i) { return kDef[i].kind == D_LOOP; }
double level(int i) { const double a = now() - ST[i].heard; return is_loop(i) ? (a < 0.3 ? ST[i].lvl : 0) : a < 1.5 ? 1 : 0; }
double heard_ago(int i) { return ST[i].heard < -1e8 ? 1e9 : now() - ST[i].heard; }
bool mode() { init(); return on; }
void set_mode(bool o) { init(); if (o == on) return; on = o; dirty = true; for (St &s : ST) s.test_end = -1; dh8::log("dh8d: sound debug mode %s (%d sounds changed)", on ? "on" : "off", changed()); }
double gain(int i) { return ST[i].gain; }
void set_gain(int i, double g) { ST[i].gain = clamp(g, 0, 1); dirty = true; ST[i].lvl = 0; }
bool muted(int i) { return ST[i].mute; }
void set_mute(int i, bool m) { if (ST[i].mute == m) return; ST[i].mute = m; dirty = true; ST[i].lvl = 0; dh8::log("dh8d: sound %s (%s) %s", kDef[i].key, kDef[i].name, m ? "muted" : "on again"); }
void play(int i) {
  if (!can_play(i)) return;
  if (is_loop(i)) ST[i].test_end = ST[i].test_end > now() ? -1 : now() + 5; else REQ.push_back({i});
}
bool playing_test(int i) { return ST[i].test_end > now(); }
void reset() { for (St &s : ST) { s.gain = 1; s.mute = false; s.lvl = 0; } dirty = true; dh8::log("dh8d: sound debug: all sounds back to 100 %%"); }
int changed() { int n = 0; for (const St &s : ST) n += s.mute || s.gain < 0.995; return n; }

}  // namespace sdbg
}  // namespace dh8d

DH8D_SYSTEM(sound_dbg, ::dh8d::O_CWP + 8, ::dh8d::sdbg::init, ::dh8d::sdbg::tick)
